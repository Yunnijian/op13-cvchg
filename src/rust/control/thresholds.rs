// SPDX-License-Identifier: GPL-2.0-only
// Effective voltage/temp thresholds, warm_stat 15-col parser, KernelSafetyVote shadow parser,
// relative Timer Reset / full-charge termination trackers & ladder_hook gating.

use std::collections::VecDeque;
use std::fs;
use std::os::unix::fs::MetadataExt;
use std::path::Path;

use crate::config::Config;
use crate::control::proto::FastProto;
use crate::device::DevicePolicy;
use crate::sys::{
    parse_i64_strict, parse_votable_status_line, read_full, read_trimmed, SysEnv, VotableStatusLine,
};
use crate::units::{BusMa, CellMa, CellMv, CellSeries, Temp01C};

/// Reference OP13 baseline third-party PPS DT last level is 4500mV; without ladder_hook clamp safely to 4480mV.
#[cfg(test)]
pub const PPS_SAFE_CLAMP_NO_LADDER_MV: i64 = 4480;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EffThresholds {
    pub setpoint: i64,
    pub warn: i64,
    pub stop: i64,
    pub volt_max: i64,
    pub hard_red: i64,
    pub vbat_cv_only: i64,
    pub ladder_mv: i64,
}

impl EffThresholds {
    pub const fn setpoint_mv(&self) -> CellMv {
        CellMv(self.setpoint)
    }

    /// Apply a session-scoped protective voltage backoff (e.g. 20mV after a 1st FAILSAFE recovery)
    /// while preserving strict monotonic threshold ordering (`warn < stop < setpoint <= volt_max < hard_red`).
    pub const fn with_backoff(self, backoff_mv: i64) -> Self {
        if backoff_mv <= 0 {
            return self;
        }
        let sp = if self.setpoint - backoff_mv < 4300 {
            4300
        } else {
            self.setpoint - backoff_mv
        };
        let delta = self.setpoint - sp;
        let warn = if self.warn - delta < 4200 { 4200 } else { self.warn - delta };
        let stop_raw = self.stop - delta;
        let stop = if stop_raw <= warn { warn + 1 } else { stop_raw };
        let vmax = if self.volt_max - delta < sp { sp } else { self.volt_max - delta };
        let hred_raw = self.hard_red - delta;
        let hred = if hred_raw <= vmax { vmax + 1 } else { hred_raw };
        let vcv = if self.vbat_cv_only > sp { sp } else { self.vbat_cv_only };
        Self {
            setpoint: sp,
            warn,
            stop,
            volt_max: vmax,
            hard_red: hred,
            vbat_cv_only: vcv,
            ladder_mv: self.ladder_mv,
        }
    }
}

pub fn compute_eff_thresholds_full(
    cfg: &Config,
    chgtype: i64,
    ladder_available: bool,
    pps_no_ladder_clamp_mv: i64,
) -> EffThresholds {
    let (sp, warn, stop, vmax, hred, vcv) = if chgtype == 8 {
        let mut sp = cfg.pps_setpoint.min(cfg.setpoint);
        if !ladder_available && sp > pps_no_ladder_clamp_mv {
            sp = pps_no_ladder_clamp_mv;
        }
        let warn = (sp - 55).min(cfg.warn_zone).max(4200);
        let stop = (sp - 20).min(cfg.stop_zone).max(warn + 1);
        let vmax = (sp + 5).min(cfg.volt_max);
        let hred = (sp + 10).min(cfg.hard_red);
        let vcv = cfg.vbat_cv_only.min(sp);
        (sp, warn, stop, vmax, hred, vcv)
    } else {
        (
            cfg.setpoint,
            cfg.warn_zone,
            cfg.stop_zone,
            cfg.volt_max,
            cfg.hard_red,
            cfg.vbat_cv_only,
        )
    };

    let mut ladder_mv = sp + cfg.ladder_mv_margin;
    let fs_guard = cfg.failsafe - 5;
    if ladder_mv > fs_guard {
        ladder_mv = if fs_guard >= sp { fs_guard } else { sp };
    }
    ladder_mv = ladder_mv.clamp(4400, 4590);

    EffThresholds {
        setpoint: sp,
        warn,
        stop,
        volt_max: vmax,
        hard_red: hred,
        vbat_cv_only: vcv,
        ladder_mv,
    }
}

#[cfg(test)]
pub fn compute_eff_thresholds_with_ladder(
    cfg: &Config,
    chgtype: i64,
    ladder_available: bool,
) -> EffThresholds {
    compute_eff_thresholds_full(cfg, chgtype, ladder_available, PPS_SAFE_CLAMP_NO_LADDER_MV)
}

#[cfg(test)]
pub fn compute_eff_thresholds(cfg: &Config, chgtype: i64) -> EffThresholds {
    compute_eff_thresholds_with_ladder(cfg, chgtype, true)
}

/// Returns true when the active protocol's effective setpoint exceeds the device's stock
/// no-ladder safe clamp (eliminates the legacy `>= 4500mV` hardcode that blocked 12 low-FV SKUs).
/// SVOOC(14) bypasses `puc_strategy` (`ladder_hook`) because un-stepping is handled directly via `svooc_ibus_ma`.
pub const fn need_ladder_hook(eff_setpoint: CellMv, policy: &DevicePolicy, chgtype: i64) -> bool {
    if matches!(FastProto::from_chgtype(chgtype), Some(FastProto::Svooc)) {
        return false;
    }
    eff_setpoint.0 > policy.no_ladder_clamp_for_proto(chgtype).0
}

/// Convert cell-side charging current (`ibat_ma`, or its single-frame delta) into the
/// 11V bus-current (IBUS) scale used by `UFCS_CURR` / `PPS_CURR` votables.
pub const fn ibat_to_ibus_ma(ibat_ma: i64, cell_series: u8, v_high_ok: bool) -> i64 {
    let series = match CellSeries::from_u8(cell_series) {
        Some(s) => s,
        None => CellSeries::S2,
    };
    series.cell_to_bus(CellMa(ibat_ma), v_high_ok).0
}

/// Parsed kernel `/sys/module/cvchg/parameters/warm_stat` (15-col extended or legacy 11-col).
/// Format: `u_ok u_cap u_act u_orig p_ok p_cap p_act p_orig calls patched skipped [u_tgt u_hi p_tgt p_hi]`
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WarmStat {
    pub u_ok: bool,
    pub u_cap: bool,
    pub u_act: bool,
    pub u_orig: Temp01C,
    pub p_ok: bool,
    pub p_cap: bool,
    pub p_act: bool,
    pub p_orig: Temp01C,
    pub calls: i64,
    pub patched: i64,
    pub skipped: i64,
    pub u_tgt: Temp01C,
    pub u_hi: Temp01C,
    pub p_tgt: Temp01C,
    pub p_hi: Temp01C,
}

impl WarmStat {
    /// Return kernel-authoritative captured `warm_hook` target temperature if present in 15-col `warm_stat`.
    /// Returns `None` on legacy 11-col `warm_stat` (where `u_tgt`/`p_tgt` are 0) or before capture.
    pub fn captured_target_temp(&self, chgtype: Option<i64>) -> Option<Temp01C> {
        let valid_t = |cap: bool, t: Temp01C| -> Option<Temp01C> {
            if cap && (400..=550).contains(&t.0) {
                Some(t)
            } else {
                None
            }
        };
        let u = valid_t(self.u_cap, self.u_tgt);
        let p = valid_t(self.p_cap, self.p_tgt);
        match chgtype {
            Some(15) => u.or(p),
            Some(8) => p.or(u),
            _ => match (u, p) {
                (Some(a), Some(b)) => Some(Temp01C(a.0.min(b.0))),
                (Some(a), None) => Some(a),
                (None, Some(b)) => Some(b),
                (None, None) => None,
            },
        }
    }

    /// Return kernel-authoritative captured stock OVER_HIGH temperature if present in 15-col `warm_stat`.
    /// Returns `None` on legacy 11-col `warm_stat` (where `u_hi`/`p_hi` are 0) or before capture.
    pub fn captured_over_high_temp(&self, chgtype: Option<i64>) -> Option<Temp01C> {
        let valid_hi = |cap: bool, t: Temp01C| -> Option<Temp01C> {
            if cap && (450..=580).contains(&t.0) {
                Some(t)
            } else {
                None
            }
        };
        let u = valid_hi(self.u_cap, self.u_hi);
        let p = valid_hi(self.p_cap, self.p_hi);
        match chgtype {
            Some(15) => u.or(p),
            Some(8) => p.or(u),
            _ => match (u, p) {
                (Some(a), Some(b)) => Some(Temp01C(a.0.min(b.0))),
                (Some(a), None) => Some(a),
                (None, Some(b)) => Some(b),
                (None, None) => None,
            },
        }
    }
}

pub fn parse_warm_stat(raw: &str) -> Option<WarmStat> {
    let parts: Vec<&str> = raw.split_whitespace().collect();
    if parts.len() < 11 {
        return None;
    }
    let num = |i: usize| -> Option<i64> { parse_i64_strict(parts.get(i).copied()?) };
    let (u_tgt, u_hi, p_tgt, p_hi) = if parts.len() >= 15 {
        (num(11)?, num(12)?, num(13)?, num(14)?)
    } else {
        (0, 0, 0, 0)
    };
    Some(WarmStat {
        u_ok: num(0)? != 0,
        u_cap: num(1)? != 0,
        u_act: num(2)? != 0,
        u_orig: Temp01C(num(3)?),
        p_ok: num(4)? != 0,
        p_cap: num(5)? != 0,
        p_act: num(6)? != 0,
        p_orig: Temp01C(num(7)?),
        calls: num(8)?,
        patched: num(9)?,
        skipped: num(10)?,
        u_tgt: Temp01C(u_tgt),
        u_hi: Temp01C(u_hi),
        p_tgt: Temp01C(p_tgt),
        p_hi: Temp01C(p_hi),
    })
}

pub fn read_warm_stat(env: &SysEnv) -> Option<WarmStat> {
    let raw = read_trimmed(&env.cvchg_param_dir.join("warm_stat"))?;
    parse_warm_stat(&raw)
}

/// Parsed kernel `/sys/module/cvchg/parameters/svooc_stat` (19-col extended, 16-col, or legacy 13-col).
/// Format: `curr_ok full_ok warm_ok ap_seen req_lvl cp_fault curr_patched full_blocked warm_cap warm_act warm_orig warm_tgt warm_hi [ap_fast pcc_bypass vphy_warm_act [txbuff_ok init_orig init_sent]]`
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SvoocStat {
    pub curr_ok: bool,
    pub full_ok: bool,
    pub warm_ok: bool,
    pub ap_seen: i64,
    pub req_lvl: i64,
    pub cp_fault: i64,
    pub curr_patched: i64,
    pub full_blocked: i64,
    pub warm_cap: bool,
    pub warm_act: bool,
    pub warm_orig: Temp01C,
    pub warm_tgt: Temp01C,
    pub warm_hi: Temp01C,
    /// True when kernel accelerated `ap_event` timer period from 2000ms to 500ms.
    pub ap_fast: bool,
    /// True when kernel suppressed `pcc_support` on a PCC-enabled SKU.
    pub pcc_bypass: bool,
    /// True when `oplus_voocphy` side 44.0°C WARM slot (`WARM_SLOT_VPHY`) is also active.
    pub vphy_warm_act: bool,
    /// True when `oplus_voocphy_set_txbuff` first-handshake unlock probe is registered.
    pub txbuff_ok: bool,
    /// Original 7-bit `ASK_CURRENT_LEVEL` current level seen at initial handshake (0 if none).
    pub init_orig: i64,
    /// True when `svooc_txbuff_pre` raised the first `ASK_CURRENT_LEVEL` ceiling this session.
    pub init_sent: bool,
}

impl SvoocStat {
    /// Minimum required kernel hooks for safe AP-VOOCPHY SVOOC takeover.
    pub const fn hooks_ready(&self) -> bool {
        self.curr_ok && self.full_ok
    }

    /// Slave-CP / IBUS fault hardware clamp (30 -> 3000 mA IBUS), if latched by kernel.
    pub const fn cp_fault_cap_ma(&self) -> Option<BusMa> {
        if self.cp_fault > 0 {
            Some(BusMa(self.cp_fault * 100))
        } else {
            None
        }
    }

    /// Kernel-authoritative SVOOC WARM target temperature (typically 495 = 49.5°C below 50.0°C vooc_high_temp).
    pub const fn captured_warm_target(&self) -> Option<Temp01C> {
        if self.warm_cap && self.warm_tgt.0 >= 400 && self.warm_tgt.0 <= 550 {
            Some(self.warm_tgt)
        } else {
            None
        }
    }

    /// Kernel-authoritative SVOOC `vooc_high_temp` ceiling (typically 500 = 50.0°C).
    pub const fn captured_warm_hi(&self) -> Option<Temp01C> {
        if self.warm_cap && self.warm_hi.0 >= 450 && self.warm_hi.0 <= 580 {
            Some(self.warm_hi)
        } else {
            None
        }
    }
}

pub fn parse_svooc_stat(raw: &str) -> Option<SvoocStat> {
    let parts: Vec<&str> = raw.split_whitespace().collect();
    if parts.len() < 13 {
        return None;
    }
    let num = |i: usize| -> Option<i64> { parse_i64_strict(parts.get(i).copied()?) };
    let (ap_fast, pcc_bypass, vphy_warm_act) = if parts.len() >= 16 {
        (num(13)? != 0, num(14)? != 0, num(15)? != 0)
    } else {
        (false, false, false)
    };
    let (txbuff_ok, init_orig, init_sent) = if parts.len() >= 19 {
        (num(16)? != 0, num(17)?, num(18)? != 0)
    } else {
        (false, 0, false)
    };
    Some(SvoocStat {
        curr_ok: num(0)? != 0,
        full_ok: num(1)? != 0,
        warm_ok: num(2)? != 0,
        ap_seen: num(3)?,
        req_lvl: num(4)?,
        cp_fault: num(5)?,
        curr_patched: num(6)?,
        full_blocked: num(7)?,
        warm_cap: num(8)? != 0,
        warm_act: num(9)? != 0,
        warm_orig: Temp01C(num(10)?),
        warm_tgt: Temp01C(num(11)?),
        warm_hi: Temp01C(num(12)?),
        ap_fast,
        pcc_bypass,
        vphy_warm_act,
        txbuff_ok,
        init_orig,
        init_sent,
    })
}

pub fn read_svooc_stat(env: &SysEnv) -> Option<SvoocStat> {
    let raw = read_trimmed(&env.cvchg_param_dir.join("svooc_stat"))?;
    parse_svooc_stat(&raw)
}

/// Read-only battery protection-board fuel-gauge die temperature (`T_FG`) reported by `cvchg.ko`.
/// Format: `ok temp01 seq` (`temp01` in 0.1°C, e.g. `750` = 75.0°C; OEM `TFG_VOTER` hard-cuts at 80.0°C).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TfgStat {
    pub ok: bool,
    pub temp_01c: Temp01C,
    pub seq: u32,
}

pub fn parse_tfg_stat(raw: &str) -> Option<TfgStat> {
    let mut it = raw.split_whitespace();
    let ok = parse_i64_strict(it.next()?)? != 0;
    let temp = parse_i64_strict(it.next()?)?;
    let seq = parse_i64_strict(it.next()?)?;
    if !(-400..=1500).contains(&temp) || seq < 0 {
        return None;
    }
    Some(TfgStat {
        ok,
        temp_01c: Temp01C(temp),
        seq: seq as u32,
    })
}

pub fn read_tfg_stat(env: &SysEnv) -> Option<TfgStat> {
    let raw = read_trimmed(&env.cvchg_param_dir.join("tfg_stat"))?;
    parse_tfg_stat(&raw)
}

/// Read-only raw UFCS adapter PDO/PIE capability snapshot reported by `cvchg.ko`.
/// Format: `ok vbus_mv pdo_imax pie_imax raw_imax seq`.
/// Captures the adapter's real current limit before Oplus CPA clamps `ADAPTER_IMAX_VOTER`
/// to the phone's stock DTBO power tier (e.g. 150W adapter clamped to 9100 mA on OP13).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct UfcsRawStat {
    pub ok: bool,
    pub vbus_mv: i64,
    pub pdo_imax_ma: i64,
    pub pie_imax_ma: i64,
    pub raw_imax_ma: i64,
    pub seq: u32,
}

impl UfcsRawStat {
    /// Returns the adapter's verified 11V-bus raw current ceiling (`mA`) only when the
    /// read-only hook is healthy, has sampled at least once, and the negotiated UFCS bus
    /// voltage is in the 11V tier (`9000..=12500 mV`).
    pub fn valid_11v_raw_imax(&self) -> i64 {
        if self.ok
            && self.seq > 0
            && (9000..=12500).contains(&self.vbus_mv)
            && (500..=20000).contains(&self.raw_imax_ma)
        {
            self.raw_imax_ma
        } else {
            0
        }
    }
}

pub fn parse_ufcs_raw_stat(raw: &str) -> Option<UfcsRawStat> {
    let mut it = raw.split_whitespace();
    let ok = parse_i64_strict(it.next()?)? != 0;
    let vbus_mv = parse_i64_strict(it.next()?)?;
    let pdo_imax_ma = parse_i64_strict(it.next()?)?;
    let pie_imax_ma = parse_i64_strict(it.next()?)?;
    let raw_imax_ma = parse_i64_strict(it.next()?)?;
    let seq = parse_i64_strict(it.next()?)?;
    if !(0..=35000).contains(&vbus_mv)
        || !(0..=20000).contains(&pdo_imax_ma)
        || !(0..=20000).contains(&pie_imax_ma)
        || !(0..=20000).contains(&raw_imax_ma)
        || seq < 0
    {
        return None;
    }
    Some(UfcsRawStat {
        ok,
        vbus_mv,
        pdo_imax_ma,
        pie_imax_ma,
        raw_imax_ma,
        seq: seq as u32,
    })
}

pub fn read_ufcs_raw_stat(env: &SysEnv) -> Option<UfcsRawStat> {
    let raw = read_trimmed(&env.cvchg_param_dir.join("ufcs_raw_stat"))?;
    parse_ufcs_raw_stat(&raw)
}

/// Unified high-temperature handover & hook ceiling bounds (single source of truth across
/// `control/`, `service.rs`, and `webui.rs`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TempBounds {
    pub engage_max: Temp01C,
    pub engage_resume: Temp01C,
    pub full_hook_max: Temp01C,
}

pub fn effective_temp_bounds_with_svooc(
    cfg: &Config,
    policy: &DevicePolicy,
    warm_stat: Option<&WarmStat>,
    svooc_stat: Option<&SvoocStat>,
    chgtype: Option<i64>,
) -> TempBounds {
    let is_svooc = chgtype.and_then(FastProto::from_chgtype) == Some(FastProto::Svooc)
        || (chgtype.is_none() && svooc_stat.is_some_and(|s| s.warm_act));
    let warm_or_policy = if is_svooc {
        svooc_stat
            .and_then(SvoocStat::captured_warm_target)
            .unwrap_or_else(|| policy.default_engage_max_temp_01c())
    } else {
        warm_stat
            .and_then(|w| w.captured_target_temp(chgtype))
            .unwrap_or_else(|| policy.default_engage_max_temp_01c())
    };
    let engage_max = cfg
        .engage_max_temp
        .min(warm_or_policy.0)
        .clamp(350, crate::device::MAX_SAFE_TEMP_01C);
    let full_hook_max = cfg.full_hook_max_temp.min(engage_max).max(300);
    let engage_resume = cfg.engage_resume_temp.min(engage_max - 10).max(300);
    TempBounds {
        engage_max: Temp01C(engage_max),
        engage_resume: Temp01C(engage_resume),
        full_hook_max: Temp01C(full_hook_max),
    }
}

#[cfg(test)]
pub fn effective_temp_bounds_for_proto(
    cfg: &Config,
    policy: &DevicePolicy,
    warm_stat: Option<&WarmStat>,
    chgtype: Option<i64>,
) -> TempBounds {
    effective_temp_bounds_with_svooc(cfg, policy, warm_stat, None, chgtype)
}

#[cfg(test)]
pub fn effective_temp_bounds(
    cfg: &Config,
    policy: &DevicePolicy,
    warm_stat: Option<&WarmStat>,
) -> TempBounds {
    effective_temp_bounds_for_proto(cfg, policy, warm_stat, None)
}

pub fn read_effective_temp_bounds(
    env: &SysEnv,
    cfg: &Config,
    policy: &DevicePolicy,
    chgtype: Option<i64>,
) -> TempBounds {
    let ws = read_warm_stat(env);
    let svs = read_svooc_stat(env);
    effective_temp_bounds_with_svooc(cfg, policy, ws.as_ref(), svs.as_ref(), chgtype)
}

/// Active OEM hardware/connector safety vote extracted from `*_CURR/status`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KernelSafetyVote {
    pub voter: String,
    pub limit: BusMa,
    pub hard_stop: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct KernelSafetyParseResult {
    pub vote: Option<KernelSafetyVote>,
    pub malformed_lines: usize,
    pub node_missing: bool,
}

fn is_kernel_safety_voter(client: &str) -> bool {
    matches!(
        client,
        "BTB_TEMP_OVER_VOTER"
            | "USBTEMP_VOTER"
            | "VERITY_VOTER"
            | "CABLE_MAX_VOTER"
            | "BAD_SUBBOARD_VOTER"
    ) || client.contains("SUB_BTB")
}

/// Parse OEM hardware/connector thermal safety voters from `<UFCS|PPS>_CURR/status`.
/// - Skips `effective=` summary lines, `DEBUG_FORCE_CLIENT`, and `ADAPTER_IMAX_VOTER` (handled by `power.rs`).
/// - Ignores non-safety voters (`COOL_DOWN`, `SKIN`, `STEP`, `STRATEGY`, etc.) and `en=0` votes.
/// - Treats `en=1 && v == 0` as a hard stop (`limit = BusMa(0)`, `hard_stop = true`).
/// - Fails open on malformed lines (counts `malformed_lines` without freezing charging).
pub fn parse_kernel_safety_votes(content: &str) -> KernelSafetyParseResult {
    let mut res = KernelSafetyParseResult::default();
    let mut best: Option<KernelSafetyVote> = None;

    for raw in content.lines() {
        match parse_votable_status_line(raw) {
            VotableStatusLine::Empty | VotableStatusLine::Summary => {}
            VotableStatusLine::Malformed => {
                res.malformed_lines += 1;
            }
            VotableStatusLine::Vote {
                client,
                enabled,
                val,
            } => {
                if client == "DEBUG_FORCE_CLIENT" || client == "ADAPTER_IMAX_VOTER" {
                    continue;
                }
                if !is_kernel_safety_voter(client) {
                    continue;
                }
                if !enabled {
                    continue;
                }
                if val < 0 {
                    res.malformed_lines += 1;
                    continue;
                }
                let cand = KernelSafetyVote {
                    voter: client.to_string(),
                    limit: BusMa(val),
                    hard_stop: val == 0,
                };
                let replace = match &best {
                    None => true,
                    Some(cur) => cand.limit.0 < cur.limit.0,
                };
                if replace {
                    best = Some(cand);
                }
            }
        }
    }

    res.vote = best;
    res
}

pub fn read_kernel_safety(env: &SysEnv, chgtype: i64) -> KernelSafetyParseResult {
    let Some(proto) = FastProto::from_chgtype(chgtype) else {
        return KernelSafetyParseResult {
            vote: None,
            malformed_lines: 0,
            node_missing: true,
        };
    };
    let path = env.vot_dir.join(proto.votable_node()).join("status");
    match read_full(&path) {
        Some(content) => parse_kernel_safety_votes(&content),
        None => KernelSafetyParseResult {
            vote: None,
            malformed_lines: 0,
            node_missing: true,
        },
    }
}

/// Deduplicates active `KERNEL_SAFETY_ACTIVE` and one-shot parse-malformed warning logs.
#[derive(Clone, Debug, Default)]
pub struct KernelSafetyShadowTracker {
    last_sig: String,
    malformed_warned: bool,
    missing_warned: bool,
}

impl KernelSafetyShadowTracker {
    /// Observe one OEM safety voter sample; returns deduplicated log lines to emit.
    pub fn observe(
        &mut self,
        chgtype: i64,
        res: &KernelSafetyParseResult,
        active_target: BusMa,
    ) -> Vec<String> {
        let mut logs = Vec::new();
        if res.node_missing {
            if !self.missing_warned {
                self.missing_warned = true;
                logs.push(format!(
                    "KERNEL_SAFETY_ACTIVE WARN status node missing proto={} (fail-open)",
                    chgtype
                ));
            }
            return logs;
        }
        self.missing_warned = false;

        if res.malformed_lines > 0 && !self.malformed_warned {
            self.malformed_warned = true;
            logs.push(format!(
                "KERNEL_SAFETY_ACTIVE WARN malformed_lines={} proto={} (fail-open)",
                res.malformed_lines, chgtype
            ));
        }

        match &res.vote {
            Some(v) => {
                let sig = format!("{}|{}|{}|{}", chgtype, v.voter, v.limit.0, v.hard_stop);
                if sig != self.last_sig {
                    self.last_sig = sig;
                    logs.push(format!(
                        "KERNEL_SAFETY_ACTIVE proto={} voter={} limit={}mA hard_stop={} cur_target={}mA",
                        chgtype,
                        v.voter,
                        v.limit.0,
                        u8::from(v.hard_stop),
                        active_target.0
                    ));
                }
            }
            None => {
                if !self.last_sig.is_empty() {
                    self.last_sig.clear();
                    logs.push(format!(
                        "KERNEL_SAFETY_ACTIVE proto={} cleared (no active OEM safety voter)",
                        chgtype
                    ));
                }
            }
        }
        logs
    }
}

/// Approved relative Timer Reset entry floor (`(cap * 55 / 100).clamp(4500, 5800)`).
/// Covers 80W/100W/120W/150W adapters while blocking 33W/44W false triggers.
pub const fn timer_reset_floor(cap: BusMa) -> BusMa {
    let raw = cap.0 * 55 / 100;
    let clamped = if raw < 4500 {
        4500
    } else if raw > 5800 {
        5800
    } else {
        raw
    };
    BusMa(clamped)
}

/// Approved relative Timer Reset drop threshold from sustained peak:
/// `(adapter_peak_ibus * 12 / 100).clamp(900, 1200)`.
pub const fn timer_reset_peak_drop_req(adapter_peak_ibus: BusMa) -> i64 {
    let raw = adapter_peak_ibus.0 * 12 / 100;
    if raw < 900 {
        900
    } else if raw > 1200 {
        1200
    } else {
        raw
    }
}

/// Evaluate single-tick adapter throttle condition for on-demand UFCS Timer Reset.
/// Removes the legacy `peak >= target - 800` deadlock (which broke 120W GT7 Pro cap=10909 / peak~9100).
pub const fn eval_timer_reset_throttle(
    cap: BusMa,
    target: BusMa,
    ceiling: BusMa,
    adapter_peak_ibus: BusMa,
    cur_ibus: BusMa,
) -> bool {
    let floor = timer_reset_floor(cap).0;
    let peak_drop = timer_reset_peak_drop_req(adapter_peak_ibus);
    target.0 >= floor
        && ceiling.0 >= floor
        && adapter_peak_ibus.0 >= floor
        && cur_ibus.0 >= 2000
        && target.0 - cur_ibus.0 >= 1000
        && adapter_peak_ibus.0 - cur_ibus.0 >= peak_drop
}

/// Minimum continuous duration a bus current level must be sustained before updating
/// `SustainedPeakTracker::peak_ibus` (20s). Rejects 7–15s startup/replug bursts (e.g. 120W
/// adapters bursting 10.8A for ~7–15s before settling onto an 8.8–9.0A steady plateau)
/// while accurately latching genuine 100W/120W sustained plateaus (~150–180s before throttle).
pub const SUSTAINED_PEAK_WINDOW_MS: u64 = 20_000;

/// Decide whether `TIMER_RESET` post-pulse renegotiation polling should break out as a true
/// cable unplug when `wired_online == 0`.
///
/// During adapter hard resets, `battery_log` `wired_online` can momentarily dip to `0` (`vbus=1mV`)
/// while `/sys/class/power_supply/usb/online` stays `1` before UFCS re-handshakes 1–2s later.
/// Breaking immediately on a single `wired_online == 0` prematurely clears `VOOC_DISABLE=1` and
/// drops to `renego=0`. Require `usb_online == Some(false)` for 2 consecutive polls (or 3 polls
/// when `usb_online` is unavailable) before treating it as a real unplug.
pub fn timer_reset_poll_should_break(
    usb_onl: Option<bool>,
    wired_onl: i64,
    offline_hits: &mut u32,
) -> bool {
    if wired_onl != 0 {
        *offline_hits = 0;
        return false;
    }
    *offline_hits = offline_hits.saturating_add(1);
    match usb_onl {
        Some(false) => *offline_hits >= 2,
        Some(true) => false,
        None => *offline_hits >= 3,
    }
}

/// Time-window sustained peak tracker: updates `peak_ibus` only with the minimum bus current
/// continuously held across at least `SUSTAINED_PEAK_WINDOW_MS` (20s), rejecting both single-tick
/// glitches and 7–15s post-plug/post-reset bursts.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SustainedPeakTracker {
    pub window: VecDeque<(u64, BusMa)>,
    pub peak_ibus: BusMa,
}

impl SustainedPeakTracker {
    pub fn reset(&mut self) {
        self.window.clear();
        self.peak_ibus = BusMa(0);
    }

    pub fn observe(&mut self, cur_ibus: BusMa, now_ms: u64) -> BusMa {
        if let Some(&(last_ts, _)) = self.window.back() {
            if now_ms < last_ts {
                self.window.clear();
            }
        }
        self.window.push_back((now_ms, cur_ibus));
        while self.window.len() > 1 {
            let next_ts = self.window[1].0;
            if now_ms.saturating_sub(next_ts) >= SUSTAINED_PEAK_WINDOW_MS {
                self.window.pop_front();
            } else {
                break;
            }
        }
        if let Some(&(oldest_ts, _)) = self.window.front() {
            if self.window.len() >= 2
                && now_ms.saturating_sub(oldest_ts) >= SUSTAINED_PEAK_WINDOW_MS
            {
                let sustained_min = self
                    .window
                    .iter()
                    .map(|&(_, ma)| ma.0)
                    .min()
                    .unwrap_or(0);
                if sustained_min > self.peak_ibus.0 {
                    self.peak_ibus = BusMa(sustained_min);
                }
            }
        }
        self.peak_ibus
    }
}

/// Outcome of dual-condition gentle full-charge termination evaluation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FullTermOutcome {
    None,
    /// Primary cutoff: `ui_soc >= term_soc && !discharging && ibat_ibus <= term_curr` for `term_count` ticks.
    Primary,
    /// Fallback anti-hang tail handover: `cv_only && ui_soc >= 98 && !discharging && vbat >= setpoint - 15 && ibat_ibus <= 350` for >=30s.
    TailFallback { duration_ms: u64 },
}

/// Strongly typed single-tick sample for `FullTermTracker::step`.
#[derive(Clone, Copy, Debug)]
pub struct FullTermSample {
    pub cv_only: bool,
    pub ui_soc: i64,
    pub discharging: bool,
    pub vbat: CellMv,
    pub ibat_ibus: BusMa,
    pub now_ms: u64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FullTermTracker {
    pub primary_hits: i64,
    pub tail_since_ms: u64,
}

impl FullTermTracker {
    pub const TAIL_HOLD_MS: u64 = 30_000;
    pub const TAIL_MAX_IBUS_MA: i64 = 350;
    pub const TAIL_MIN_SOC: i64 = 98;
    pub const TAIL_VBAT_MARGIN_MV: i64 = 15;

    pub fn step(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        s: FullTermSample,
    ) -> FullTermOutcome {
        // 1. Primary termination (Scheme A: unified 11V bus-equivalent current `ibat_ibus <= cfg.term_curr`)
        if s.ui_soc >= cfg.term_soc && !s.discharging && s.ibat_ibus.0 <= cfg.term_curr {
            self.primary_hits += 1;
            if self.primary_hits >= cfg.term_count {
                return FullTermOutcome::Primary;
            }
        } else {
            self.primary_hits = 0;
        }

        // 2. Fallback anti-hang tail handover to stock 5V Buck trickle
        if s.cv_only
            && s.ui_soc >= Self::TAIL_MIN_SOC
            && !s.discharging
            && s.vbat.0 >= eff.setpoint - Self::TAIL_VBAT_MARGIN_MV
            && s.ibat_ibus.0 <= Self::TAIL_MAX_IBUS_MA
        {
            if self.tail_since_ms == 0 {
                self.tail_since_ms = s.now_ms;
            } else {
                let dur = s.now_ms.saturating_sub(self.tail_since_ms);
                if dur >= Self::TAIL_HOLD_MS {
                    return FullTermOutcome::TailFallback { duration_ms: dur };
                }
            }
        } else {
            self.tail_since_ms = 0;
        }

        FullTermOutcome::None
    }
}

/// High-risk ENGAGE gate: clear gauge freshness when starting at high voltage/SOC or zero/negative current.
pub fn should_conservative_engage(
    eff: &EffThresholds,
    vbat_mv: i64,
    ibat_ma: i64,
    soc: i64,
    discharging: bool,
) -> bool {
    ibat_ma <= 0 || discharging || vbat_mv >= eff.setpoint - 220 || soc >= 75
}

/// File metadata fingerprint `(mtime_sec, mtime_nsec, size)` for zero-cost config hot-reload.
pub fn file_meta_sig(path: &Path) -> Option<(i64, i64, u64)> {
    let m = fs::metadata(path).ok()?;
    Some((m.mtime(), m.mtime_nsec(), m.len()))
}
