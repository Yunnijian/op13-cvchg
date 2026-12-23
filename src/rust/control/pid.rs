// SPDX-License-Identifier: GPL-2.0-only
// Protocol-agnostic voltage regulator core:
// - `GaugeTracker`: fuel-gauge freshness & single-tick IBUS delta tracker
// - `DcirMonitor`: online single-cell internal resistance monitor (impulse + monotonic ramp)
// - `SoftRatchet`: tiered overvolt raise ceiling with repeat-HARD_RED session lock
// - `PidState`: Stage A PID / CV deadband candidate generator + Stage B arbitration

use crate::config::Config;
use crate::control::arbiter::{
    CandidateKind, StageACandidate, StageBVotes, TwoStageArbiter, VoteSource,
};
use crate::control::proto::{
    FastProto, PpsHoldGuard, PPS_PRE_WARN_HIGH_R_MARGIN_MV, PPS_PRE_WARN_MARGIN_MV,
};
use crate::control::thresholds::{ibat_to_ibus_ma, EffThresholds};
use crate::units::{BusMa, CellMa, CellMv, CellSeries};

const INTEGRAL_CLAMP: i64 = 200;
pub const CV_DEADBAND_MV: i64 = 5;
pub const LOW_TEMP_HOLD_01C: i64 = 150;
pub const LOW_TEMP_RESUME_01C: i64 = 170;
pub const COOL_TEMP_MAX_01C: i64 = 220;

pub const HIGH_R_MOHM_THRESH: i64 = 100;
pub const HIGH_R_CLEAR_MOHM: i64 = 85;
pub const HIGH_R_MIN_DI_MA: i64 = 500;
pub const HIGH_R_MIN_VBAT_MV: i64 = 4200;
pub const HIGH_R_MAX_DT_MS: u64 = 2500;
pub const HIGH_R_HIT_WINDOW_MS: u64 = 15_000;
pub const HIGH_R_CONSEC_HITS: u8 = 2;
pub const HIGH_R_COARSE_CAP_MA: i64 = 150;

pub const WIDE_R_MIN_ANCHOR_IBAT_MA: i64 = 300;
pub const WIDE_R_MIN_DI_MA: i64 = 1500;
pub const WIDE_R_MIN_SPAN_MS: u64 = 2000;
pub const WIDE_R_MAX_SPAN_MS: u64 = 15_000;
pub const WIDE_R_MIN_VBAT_MV: i64 = 4250;
pub const WIDE_R_MOHM_THRESH: i64 = 90;

pub const HARD_RED_REPEAT_WINDOW_MS: u64 = 120_000;
pub const HARD_RED_LOCK_EPISODES: u8 = 2;
pub const HIGH_SOC_GENTLE_COARSE_CAP_MA: i64 = 100;
pub const SLOPE_BRAKE_DV_MV: i64 = 30;
/// Near-warn / high-SOC coarse-step safety bounds (prevents blind multi-step overshoot on
/// unchanged gauge frames, post-warn load-shunt dips, or lagged adapter ramp-ups, especially 1S).
pub const COARSE_NEAR_WARN_MARGIN_MV: i64 = 120;
pub const COARSE_POST_WARN_MARGIN_MV: i64 = 80;
pub const COARSE_HIGH_SOC_THRESH: i64 = 65;
pub const COARSE_MAX_LEAD_1S_MA: i64 = 350;
pub const COARSE_MAX_LEAD_2S_MA: i64 = 600;

/// 11V-bus direct-charge CP VBUS headroom guardrails (universal across 1S/2S & UFCS/PPS/SVOOC).
/// Keeps external high-resistance path drop (BTB/PCB/aging pack) safely below 10.0V/10.5V CP VBUS_OVP
/// without touching healthy sessions (typically <= 9.42V) or future 20V architectures (>= 13V).
pub const CP_VBUS_VALID_MIN_MV: i64 = 6500;
pub const CP_VBUS_VALID_MAX_MV: i64 = 10_400;
pub const CP_VBUS_WARN_EXCESS_MV: i64 = 680;
pub const CP_VBUS_SOFT_MAX_EXCESS_MV: i64 = 750;
pub const CP_VBUS_WARN_ABS_MAX_MV: i64 = 9780;
pub const CP_VBUS_SOFT_MAX_ABS_MAX_MV: i64 = 9850;
pub const CP_VBUS_FAST_POLL_MARGIN_MV: i64 = 180;
pub const CP_VBUS_RECOVER_HYST_MV: i64 = 120;
pub const CP_VBUS_CUT_MIN_INTERVAL_MS: u64 = 1000;
pub const CP_VBUS_CUT_PCT: i64 = 4;

/// Universal hardware-trip collapse detector thresholds (11V open-circuit rail spike or direct 0V drop).
pub const HW_TRIP_SPIKE_MIN_MV: i64 = 10_450;
pub const HW_TRIP_SPIKE_MAX_MV: i64 = 12_500;
pub const HW_TRIP_COLLAPSE_WINDOW_MS: u64 = 4500;
pub const HW_TRIP_ZERO_VBUS_MAX_MV: i64 = 1000;
pub const HW_TRIP_MIN_PRE_IBUS_MA: i64 = 1500;
pub const HW_TRIP_DIRECT_MIN_VBUS_MV: i64 = 9500;
pub const HW_TRIP_DERATE_PCT: i64 = 85;

/// True when `vbus_mv` sits inside the active 11V direct-charge operating band (6.5V..10.4V).
/// Automatically ignores 0V/5V buck, missing telemetry (`0`), open-circuit 11V spikes, and 20V rails.
pub const fn is_cp_vbus_in_11v_band(vbus_mv: i64) -> bool {
    vbus_mv >= CP_VBUS_VALID_MIN_MV && vbus_mv < CP_VBUS_VALID_MAX_MV
}

/// Compute `(vbus_warn_mv, vbus_soft_max_mv)` for 11V direct-charge CP headroom protection.
/// Scales with `eff_setpoint_mv` (4470mV -> 9620/9690mV; 4550/4560mV -> 9780/9850mV).
pub const fn cp_vbus_headroom_bounds(eff_setpoint_mv: i64) -> (i64, i64) {
    let raw_warn = eff_setpoint_mv * 2 + CP_VBUS_WARN_EXCESS_MV;
    let warn = if raw_warn > CP_VBUS_WARN_ABS_MAX_MV {
        CP_VBUS_WARN_ABS_MAX_MV
    } else {
        raw_warn
    };
    let raw_max = eff_setpoint_mv * 2 + CP_VBUS_SOFT_MAX_EXCESS_MV;
    let soft_max = if raw_max > CP_VBUS_SOFT_MAX_ABS_MAX_MV {
        CP_VBUS_SOFT_MAX_ABS_MAX_MV
    } else {
        raw_max
    };
    (warn, soft_max)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HwTripKind {
    VbusSpikeCollapse,
    DirectVbusZero,
}

impl HwTripKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::VbusSpikeCollapse => "vbus_spike_collapse",
            Self::DirectVbusZero => "direct_vbus_zero",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HwTripEvent {
    pub kind: HwTripKind,
    pub pre_ibus: BusMa,
    pub pre_vbus_mv: i64,
    pub spike_vbus_mv: i64,
}

/// Protocol-agnostic hardware CP/adapter trip collapse detector.
/// Captures two universal hardware-trip signatures during active 11V high-load charging:
/// 1) Open-circuit 11V rail spike (`10.45..=12.50V`) followed within 4.5s by VBUS collapse or current/voltage crash;
/// 2) Direct VBUS collapse to `< 1.0V` immediately after high-VBUS (`>= 9.5V`) or near-warn high-load charging.
#[derive(Clone, Debug, Default)]
pub struct HwTripDetector {
    last_good_vbus_mv: i64,
    last_good_vbat_mv: i64,
    last_good_ibus_ma: i64,
    last_good_ms: u64,
    spike_armed_ms: u64,
    spike_vbus_mv: i64,
    pre_trip_ibus_ma: i64,
    pre_trip_vbus_mv: i64,
    pre_trip_vbat_mv: i64,
}

impl HwTripDetector {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub const fn is_armed(&self) -> bool {
        self.spike_armed_ms > 0
    }

    #[allow(clippy::too_many_arguments)]
    pub fn observe(
        &mut self,
        eff: &EffThresholds,
        vbus_mv: i64,
        vbat_mv: i64,
        ibat_ibus: BusMa,
        discharging: bool,
        v_high_ok: bool,
        saw_high_v: bool,
        now_ms: u64,
    ) -> Option<HwTripEvent> {
        if self.spike_armed_ms > 0 {
            if now_ms.saturating_sub(self.spike_armed_ms) > HW_TRIP_COLLAPSE_WINDOW_MS {
                self.spike_armed_ms = 0;
            } else {
                let low_curr =
                    discharging || ibat_ibus.0 <= (self.pre_trip_ibus_ma / 4).max(300);
                let vbus_collapsed = vbus_mv < 5500;
                let curr_collapsed = low_curr
                    && (vbus_mv < self.spike_vbus_mv - 500
                        || vbat_mv <= self.pre_trip_vbat_mv - 150);
                if vbus_collapsed || curr_collapsed {
                    let ev = HwTripEvent {
                        kind: HwTripKind::VbusSpikeCollapse,
                        pre_ibus: BusMa(self.pre_trip_ibus_ma),
                        pre_vbus_mv: self.pre_trip_vbus_mv,
                        spike_vbus_mv: self.spike_vbus_mv,
                    };
                    self.spike_armed_ms = 0;
                    self.last_good_ms = 0;
                    return Some(ev);
                }
                if is_cp_vbus_in_11v_band(vbus_mv)
                    && vbus_mv < 10_300
                    && !low_curr
                    && vbat_mv >= self.pre_trip_vbat_mv - 100
                {
                    self.spike_armed_ms = 0;
                }
            }
        }

        if self.spike_armed_ms == 0
            && saw_high_v
            && self.last_good_ms > 0
            && now_ms.saturating_sub(self.last_good_ms) <= 3000
            && self.last_good_ibus_ma >= HW_TRIP_MIN_PRE_IBUS_MA
        {
            if (HW_TRIP_SPIKE_MIN_MV..=HW_TRIP_SPIKE_MAX_MV).contains(&vbus_mv) {
                self.spike_armed_ms = now_ms;
                self.spike_vbus_mv = vbus_mv;
                self.pre_trip_ibus_ma = self.last_good_ibus_ma;
                self.pre_trip_vbus_mv = self.last_good_vbus_mv;
                self.pre_trip_vbat_mv = self.last_good_vbat_mv;
                return None;
            }
            if vbus_mv < HW_TRIP_ZERO_VBUS_MAX_MV
                && (self.last_good_vbus_mv >= HW_TRIP_DIRECT_MIN_VBUS_MV
                    || self.last_good_vbat_mv >= eff.warn - 60)
            {
                let ev = HwTripEvent {
                    kind: HwTripKind::DirectVbusZero,
                    pre_ibus: BusMa(self.last_good_ibus_ma),
                    pre_vbus_mv: self.last_good_vbus_mv,
                    spike_vbus_mv: vbus_mv,
                };
                self.last_good_ms = 0;
                return Some(ev);
            }
        }

        if self.spike_armed_ms == 0
            && v_high_ok
            && !discharging
            && is_cp_vbus_in_11v_band(vbus_mv)
            && ibat_ibus.0 >= 500
        {
            self.last_good_vbus_mv = vbus_mv;
            self.last_good_vbat_mv = vbat_mv;
            self.last_good_ibus_ma = ibat_ibus.0;
            self.last_good_ms = now_ms;
        }
        None
    }
}

#[derive(Clone, Debug, Default)]
pub struct GaugeTracker {
    pub last_vbat: i64,
    pub last_ibat: i64,
    pub last_ibus: BusMa,
    pub change_ms: u64,
    pub dv_mv: i64,
    pub di_ma: i64,
    pub di_ibus: i64,
    pub has_ibus_sample: bool,
    pub dt_ms: u64,
    pub fresh: bool,
    pub seen_fresh: bool,
    pub stale: bool,
    pub slow_mode: bool,
    pub rearm_ms: u64,
    pub engage_ms: u64,
}

impl GaugeTracker {
    pub fn reset(&mut self) {
        *self = Self {
            last_ibat: -1,
            dt_ms: 1000,
            ..Self::default()
        };
    }

    pub fn resync_baseline_sample(
        &mut self,
        vbat: CellMv,
        ibat: CellMa,
        series: CellSeries,
        v_high_ok: bool,
        now_t: u64,
    ) {
        self.last_vbat = vbat.0;
        self.last_ibat = ibat.0;
        self.last_ibus = series.cell_to_bus(ibat, v_high_ok);
        self.has_ibus_sample = true;
        self.change_ms = now_t;
        self.dv_mv = 0;
        self.di_ma = 0;
        self.di_ibus = 0;
        self.dt_ms = 1000;
        self.fresh = false;
        self.stale = false;
    }

    pub fn update_sample(
        &mut self,
        vbat: CellMv,
        ibat: CellMa,
        series: CellSeries,
        v_high_ok: bool,
        now_t: u64,
    ) {
        let cur_ibus = series.cell_to_bus(ibat, v_high_ok);
        if self.change_ms == 0 {
            self.resync_baseline_sample(vbat, ibat, series, v_high_ok, now_t);
            self.seen_fresh = false;
            self.slow_mode = false;
            return;
        }
        if vbat.0 != self.last_vbat || ibat.0 != self.last_ibat {
            let dt = now_t.saturating_sub(self.change_ms).clamp(100, 60_000);
            self.dv_mv = vbat.0 - self.last_vbat;
            self.di_ma = ibat.0 - self.last_ibat;
            self.di_ibus = cur_ibus.0 - self.last_ibus.0;
            self.dt_ms = dt;
            self.last_vbat = vbat.0;
            self.last_ibat = ibat.0;
            self.last_ibus = cur_ibus;
            self.has_ibus_sample = true;
            self.change_ms = now_t;
            self.fresh = true;
            self.seen_fresh = true;
            self.stale = false;
            if self.engage_ms == 0 || now_t.saturating_sub(self.engage_ms) >= 6000 {
                if dt >= 3500 {
                    self.slow_mode = true;
                } else if dt <= 2200 {
                    self.slow_mode = false;
                }
            }
        } else {
            self.fresh = false;
            self.stale = now_t.saturating_sub(self.change_ms) >= 2500;
        }
    }

    pub const fn effective_di_ibus(&self, series: CellSeries, v_high_ok: bool) -> i64 {
        if self.has_ibus_sample {
            self.di_ibus
        } else {
            ibat_to_ibus_ma(self.di_ma, series.as_u8(), v_high_ok)
        }
    }
}

/// Unified single-cell impedance estimator (short-impulse + monotonic ramp -> continuous `r_est_mohm`).
/// Drives both Ohm's-law voltage-headroom coarse feedforward and continuous PPS buffer widening.
#[derive(Clone, Debug, Default)]
pub struct DcirMonitor {
    pub high_r_mode: bool,
    pub hits: u8,
    pub last_hit_ms: u64,
    pub last_r_mohm: i64,
    /// Exponentially smoothed single-cell DCIR estimate (mΩ; 0 = not yet observed).
    pub r_est_mohm: i64,
    last_impulse_obs_ms: u64,
    wide_anchor: (i64, i64, u64), // (vbat, ibat, ms)
    last_wide_obs_ms: u64,
}

impl DcirMonitor {
    pub fn reset_windows(&mut self) {
        self.last_hit_ms = 0;
        self.last_impulse_obs_ms = 0;
        self.wide_anchor = (0, 0, 0);
        self.last_wide_obs_ms = 0;
    }

    fn record_r_sample(&mut self, r_mohm: i64) {
        self.last_r_mohm = r_mohm;
        if (15..=400).contains(&r_mohm) {
            self.r_est_mohm = if self.r_est_mohm == 0 {
                r_mohm
            } else {
                (self.r_est_mohm * 3 + r_mohm) / 4
            };
        }
    }

    /// Effective single-cell resistance (mΩ) used for Ohm's-law feedforward & PPS buffer scaling.
    pub const fn effective_r_mohm(&self, cool_mode: bool) -> i64 {
        let floor = if cool_mode || self.high_r_mode { 100 } else { 45 };
        if self.r_est_mohm > floor { self.r_est_mohm } else { floor }
    }

    /// Continuous impedance-aware PPS pre-warn buffer margin (`60..=120 mV`):
    /// healthy 40-50mΩ -> 60mV; borderline 80mΩ -> 96mV; high-R / >=100mΩ -> 120mV.
    pub const fn pps_pre_warn_margin_mv(&self, cool_mode: bool) -> i64 {
        if self.high_r_mode {
            return PPS_PRE_WARN_HIGH_R_MARGIN_MV;
        }
        let raw = self.effective_r_mohm(cool_mode) * 12 / 10;
        if raw < PPS_PRE_WARN_MARGIN_MV {
            PPS_PRE_WARN_MARGIN_MV
        } else if raw > PPS_PRE_WARN_HIGH_R_MARGIN_MV {
            PPS_PRE_WARN_HIGH_R_MARGIN_MV
        } else {
            raw
        }
    }

    /// Ohm's-law voltage-headroom feedforward cap (bus mA) for coarse raise steps:
    /// limits single-step predicted voltage rise `ΔI_bus * k_cp * R_eff` to `max(20mV, 65% of headroom)`.
    pub const fn ohms_coarse_cap_ma(
        &self,
        eff: &EffThresholds,
        vbat: CellMv,
        series: CellSeries,
        v_high_ok: bool,
        cool_mode: bool,
    ) -> i64 {
        let headroom = eff.warn - vbat.0;
        let scaled = if headroom > 0 { headroom * 65 / 100 } else { 0 };
        let max_dv_mv = if scaled > 20 { scaled } else { 20 };
        let cp_mult = match (series, v_high_ok) {
            (CellSeries::S1, true) => 2,
            _ => 1,
        };
        let r_bus = self.effective_r_mohm(cool_mode) * cp_mult;
        let cap = (max_dv_mv * 1000) / r_bus;
        if cap < 100 { 100 } else { cap }
    }

    pub fn observe(&mut self, g: &GaugeTracker, vbat: CellMv, v_high_ok: bool) {
        if !g.fresh {
            return;
        }
        // Short-impulse single-frame DCIR
        if v_high_ok
            && vbat.0 >= HIGH_R_MIN_VBAT_MV
            && g.change_ms != self.last_impulse_obs_ms
            && g.dt_ms <= HIGH_R_MAX_DT_MS
            && g.di_ma.abs() >= HIGH_R_MIN_DI_MA
            && g.dv_mv.signum() == g.di_ma.signum()
            && g.dv_mv != 0
        {
            self.last_impulse_obs_ms = g.change_ms;
            let r = (g.dv_mv.abs() * 1000) / g.di_ma.abs();
            self.record_r_sample(r);
            if r >= HIGH_R_MOHM_THRESH {
                let in_win = self.hits > 0
                    && self.last_hit_ms > 0
                    && g.change_ms.saturating_sub(self.last_hit_ms) <= HIGH_R_HIT_WINDOW_MS;
                self.hits = if in_win { self.hits.saturating_add(1) } else { 1 };
                self.last_hit_ms = g.change_ms;
                if self.hits >= HIGH_R_CONSEC_HITS {
                    self.high_r_mode = true;
                }
            } else if r < HIGH_R_CLEAR_MOHM {
                self.hits = 0;
                self.last_hit_ms = 0;
            }
        }

        // Monotonic wide-window cross-frame DCIR
        if g.change_ms != self.last_wide_obs_ms {
            self.last_wide_obs_ms = g.change_ms;
            let cur_ib = g.last_ibat;
            let (av, ai, at) = self.wide_anchor;
            if !v_high_ok || cur_ib < WIDE_R_MIN_ANCHOR_IBAT_MA {
                self.wide_anchor = (0, 0, 0);
            } else if at == 0
                || g.di_ma < 0
                || cur_ib < ai
                || g.change_ms.saturating_sub(at) > WIDE_R_MAX_SPAN_MS
            {
                self.wide_anchor = (vbat.0, cur_ib, g.change_ms);
            } else {
                let (di, dv, span) = (cur_ib - ai, vbat.0 - av, g.change_ms.saturating_sub(at));
                if di >= WIDE_R_MIN_DI_MA
                    && span >= WIDE_R_MIN_SPAN_MS
                    && vbat.0 >= WIDE_R_MIN_VBAT_MV
                    && dv > 0
                {
                    let r = (dv * 1000) / di;
                    self.record_r_sample(r);
                    if r >= WIDE_R_MOHM_THRESH {
                        self.high_r_mode = true;
                    }
                    self.wide_anchor = (vbat.0, cur_ib, g.change_ms);
                }
            }
        }
    }
}

/// Tiered overvolt soft ratchet with repeat-HARD_RED session lock.
#[derive(Clone, Debug, Default)]
pub struct SoftRatchet {
    pub cap: Option<BusMa>,
    pub locked: bool,
    pub episodes: u8,
    pub in_episode: bool,
    last_episode_ms: u64,
    stable_hits: u8,
}

impl SoftRatchet {
    pub fn rearm_if_recovered(&mut self, vbat: CellMv, eff: &EffThresholds, fresh: bool) {
        if vbat.0 < eff.warn && fresh {
            self.in_episode = false;
        }
    }

    pub fn clear_unlocked(&mut self) {
        if !self.locked {
            self.cap = None;
        }
        self.stable_hits = 0;
    }

    pub fn reset_after_timer_reset(&mut self) {
        self.clear_unlocked();
        self.in_episode = false;
    }

    pub fn latch_emerg(&mut self, cut_target: BusMa, permanent_cv: bool) {
        if permanent_cv && !self.locked {
            self.cap = None;
            self.stable_hits = 0;
            return;
        }
        self.cap = Some(self.cap.map_or(cut_target, |p| BusMa(p.0.min(cut_target.0))));
        self.stable_hits = 0;
    }

    pub fn latch_hard_red(&mut self, cut_target: BusMa, permanent_cv: bool, now_t: u64) -> bool {
        let was_locked = self.locked;
        if !self.in_episode {
            self.in_episode = true;
            let in_win = self.episodes > 0
                && self.last_episode_ms > 0
                && now_t.saturating_sub(self.last_episode_ms) <= HARD_RED_REPEAT_WINDOW_MS;
            self.episodes = if in_win { self.episodes.saturating_add(1) } else { 1 };
            if self.episodes >= HARD_RED_LOCK_EPISODES {
                self.locked = true;
            }
        }
        if now_t > 0 {
            self.last_episode_ms = now_t;
        }
        self.latch_emerg(cut_target, permanent_cv);
        !was_locked && self.locked
    }

    pub fn step_recovery(
        &mut self,
        inp: &RegInput<'_>,
        permanent_cv: bool,
        ir_drop_hold: bool,
        vbus_recover_blocked: bool,
    ) {
        let Some(cur_sc) = self.cap else { return };
        if self.locked || inp.cv_only || inp.vbat.0 >= inp.eff.stop {
            if permanent_cv && !self.locked {
                self.cap = None;
            }
            self.stable_hits = 0;
            return;
        }
        if ir_drop_hold || vbus_recover_blocked {
            self.stable_hits = 0;
            return;
        }
        if inp.vbat.0 < inp.eff.warn && inp.v_high_ok && !inp.discharging && inp.gauge.fresh {
            self.stable_hits = self.stable_hits.saturating_add(1);
            if self.stable_hits >= 2 {
                let next = cur_sc.0.saturating_add((inp.cap.0 * 5 / 100).clamp(150, 400));
                if inp.cap.0 <= 0 || next >= inp.cap.0 {
                    self.cap = None;
                    self.stable_hits = 0;
                } else {
                    self.cap = Some(BusMa(next));
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RegInput<'a> {
    pub cfg: &'a Config,
    pub eff: &'a EffThresholds,
    pub gauge: &'a GaugeTracker,
    pub proto: FastProto,
    pub series: CellSeries,
    pub vbat: CellMv,
    pub vbus_mv: i64,
    pub ibat_ibus: BusMa,
    pub soc: i64,
    pub discharging: bool,
    pub v_high_ok: bool,
    pub cv_only: bool,
    pub cap: BusMa,
    pub tfg_protect: Option<BusMa>,
    pub thermal_ceil: BusMa,
    pub pps_env: Option<BusMa>,
    pub kernel_safety: Option<BusMa>,
    pub dt_ms: i64,
    pub target: BusMa,
    pub last_written: BusMa,
    pub cool_mode: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PidOutput {
    pub adjust: i64,
    pub should_write: bool,
    pub force_write: bool,
    pub target_current: BusMa,
    pub win_voter: VoteSource,
}

#[derive(Clone, Debug, Default)]
pub struct PidState {
    pub integral: i64,
    pub last_error: i64,
    pub last_ms: u64,
    pub warn_tick: i64,
    pub freeze_raise: bool,
    pub seen_warn_vbat: bool,
    pub ir_drop_hold: bool,
    pub last_vbus_cut_ms: u64,
    pub ratchet: SoftRatchet,
    pub dcir: DcirMonitor,
    pub hw_trip: HwTripDetector,
    pub pps_hold: PpsHoldGuard,
}

impl PidState {
    pub fn reset_for_proto_switch(&mut self, now_t: u64) {
        *self = Self {
            last_ms: now_t,
            ..Self::default()
        };
    }

    pub fn reset_after_timer_reset(&mut self, eff: &EffThresholds, vbat: CellMv, now_t: u64) {
        self.integral = 0;
        self.last_error = eff.setpoint - vbat.0;
        self.last_ms = now_t;
        self.seen_warn_vbat = vbat.0 >= eff.warn;
        self.ir_drop_hold = false;
        self.last_vbus_cut_ms = 0;
        self.ratchet.reset_after_timer_reset();
        self.dcir.reset_windows();
        self.hw_trip.reset();
        self.pps_hold.clear();
    }

    pub fn observe_dynamics(
        &mut self,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        series: CellSeries,
        vbat: CellMv,
        v_high_ok: bool,
        led_on: bool,
    ) {
        let di_ibus = gauge.effective_di_ibus(series, v_high_ok);
        if vbat.0 >= eff.warn {
            self.seen_warn_vbat = true;
            self.ir_drop_hold = false;
        } else if self.seen_warn_vbat
            && (!v_high_ok || (!led_on && gauge.fresh && gauge.dv_mv <= -60 && di_ibus <= -400))
        {
            self.ir_drop_hold = true;
        }
        self.ratchet.rearm_if_recovered(vbat, eff, gauge.fresh);
        self.dcir.observe(gauge, vbat, v_high_ok);
    }

    pub fn latch_overvolt_soft_cap(&mut self, cut_target: BusMa, permanent_cv: bool) {
        self.integral = 0;
        self.freeze_raise = true;
        self.ratchet.latch_emerg(cut_target, permanent_cv);
    }

    pub fn latch_hard_red_soft_cap(
        &mut self,
        cut_target: BusMa,
        permanent_cv: bool,
        now_t: u64,
    ) -> bool {
        self.integral = 0;
        self.freeze_raise = true;
        self.ratchet.latch_hard_red(cut_target, permanent_cv, now_t)
    }

    /// Generate the Stage A stateful candidate for this tick.
    /// Callers must invoke `observe_dynamics()` exactly once per tick before calling this method.
    pub fn generate_stage_a_candidate(&mut self, inp: &RegInput<'_>) -> StageACandidate {
        let dt_ms = inp.dt_ms.max(1);
        let (vbat, target, eff, g) = (inp.vbat.0, inp.target.0, inp.eff, inp.gauge);
        let pps_env = inp.pps_env.map(|v| v.0).unwrap_or(0);
        let error = eff.setpoint - vbat;

        let (vbus_warn, _) = cp_vbus_headroom_bounds(eff.setpoint);
        let vbus_in_band = inp.v_high_ok
            && !inp.discharging
            && inp.ibat_ibus.0 >= 500
            && is_cp_vbus_in_11v_band(inp.vbus_mv);
        let vbus_hold_raise =
            self.hw_trip.is_armed() || (vbus_in_band && inp.vbus_mv >= vbus_warn);
        let vbus_near_warn =
            vbus_in_band && inp.vbus_mv >= vbus_warn - CP_VBUS_FAST_POLL_MARGIN_MV;
        let vbus_recover_blocked = self.hw_trip.is_armed()
            || (vbus_in_band && inp.vbus_mv >= vbus_warn - CP_VBUS_RECOVER_HYST_MV);

        self.ratchet.step_recovery(
            inp,
            inp.cv_only && inp.soc >= inp.cfg.soc_cv_only,
            self.ir_drop_hold,
            vbus_recover_blocked,
        );

        let pps_db = inp.proto == FastProto::Pps
            && !inp.discharging
            && inp.v_high_ok
            && g.seen_fresh
            && vbat < eff.stop
            && target < inp.ibat_ibus.0 + 220
            && (!g.slow_mode || vbat < eff.warn);

        if error > 0
            && !self.freeze_raise
            && !vbus_hold_raise
            && inp.v_high_ok
            && (!g.stale || pps_db)
        {
            self.integral += error * dt_ms / 1000;
        } else if error < 0 {
            if self.integral > 0 {
                self.integral /= 4;
            }
            self.integral += (error * dt_ms / 1000).min(-1);
        } else if error == 0 {
            self.integral = self.integral * 3 / 4;
        }
        self.integral = self.integral.clamp(-INTEGRAL_CLAMP, INTEGRAL_CLAMP);

        let deriv_dt = if g.fresh {
            dt_ms.max((g.dt_ms as i64).min(10_000))
        } else {
            dt_ms
        };
        let deriv = (error - self.last_error) * 10_000 / deriv_dt;
        self.last_error = error;

        let slope_brake = g.fresh && g.dv_mv >= SLOPE_BRAKE_DV_MV && vbat + g.dv_mv >= eff.warn;
        let suppress_neg_d = !self.ir_drop_hold
            && !inp.cool_mode
            && !self.dcir.high_r_mode
            && !slope_brake
            && vbat < eff.warn
            && vbat + g.dv_mv.max(0) < eff.warn;
        let eff_d = if suppress_neg_d && deriv < 0 { 0 } else { deriv };

        let mut adjust = (inp.cfg.kp * error + inp.cfg.ki * self.integral + inp.cfg.kd * eff_d).signum();
        if vbat > eff.setpoint && adjust > 0 {
            adjust = 0;
        }
        if vbat < eff.setpoint
            && adjust < 0
            && (vbat < eff.stop || !g.fresh || g.dv_mv < 8 || vbat + g.dv_mv < eff.setpoint)
        {
            adjust = 0;
        }
        if adjust > 0 {
            let blocked = !inp.v_high_ok
                || vbat >= eff.setpoint - CV_DEADBAND_MV
                || vbat >= eff.stop
                || (g.stale && !pps_db)
                || self.freeze_raise
                || vbus_hold_raise
                || inp.cv_only;
            if blocked {
                adjust = 0;
            } else if vbat >= eff.warn {
                self.warn_tick = (self.warn_tick + 1) % 2;
                if self.warn_tick == 1 {
                    adjust = 0;
                }
            }
        }

        if inp.cv_only && target < 300 && vbat < eff.setpoint && adjust == 0 {
            self.pps_hold.clear();
            return StageACandidate {
                kind: CandidateKind::PidStep,
                target: BusMa(300),
                adjust,
                wants_write: true,
                force_write: false,
            };
        }

        if let Some(force_write) = self.pps_hold.should_hold(inp, adjust, dt_ms, self.ir_drop_hold) {
            return StageACandidate {
                kind: CandidateKind::PpsHold,
                target: BusMa(target.max(0)),
                adjust,
                wants_write: true,
                force_write,
            };
        }

        if adjust != 0 {
            let near_warn_or_hi_soc =
                vbat >= eff.warn - COARSE_NEAR_WARN_MARGIN_MV || inp.soc >= COARSE_HIGH_SOC_THRESH;
            let post_warn_near =
                self.seen_warn_vbat && vbat >= eff.warn - COARSE_POST_WARN_MARGIN_MV;
            let coarse_fresh_ok = g.fresh
                || inp.proto == FastProto::Pps
                || (!near_warn_or_hi_soc && !self.seen_warn_vbat);
            let max_lead_ma = if inp.series == CellSeries::S1 && inp.v_high_ok {
                COARSE_MAX_LEAD_1S_MA
            } else {
                COARSE_MAX_LEAD_2S_MA
            };
            let lead_headroom_ma = if inp.proto != FastProto::Pps
                && near_warn_or_hi_soc
                && !inp.discharging
                && inp.ibat_ibus.0 > 0
            {
                Some((inp.ibat_ibus.0 + max_lead_ma - target).max(0))
            } else {
                None
            };
            let coarse = (adjust > 0
                && inp.cfg.ramp_coarse_ma > 0
                && !self.ir_drop_hold
                && !slope_brake
                && !post_warn_near
                && self.ratchet.cap.is_none()
                && g.seen_fresh
                && coarse_fresh_ok
                && !g.stale
                && inp.cap.0 > 0
                && target < inp.cap.0 * inp.cfg.ramp_coarse_below_pct / 100
                && lead_headroom_ma != Some(0))
                .then(|| {
                    let ohms_cap = self.dcir.ohms_coarse_cap_ma(
                        eff,
                        inp.vbat,
                        inp.series,
                        inp.v_high_ok,
                        inp.cool_mode,
                    );
                    let step_cap = lead_headroom_ma.map_or(ohms_cap, |h| ohms_cap.min(h));
                    inp.proto.coarse_raise_step(
                        inp,
                        inp.cool_mode || self.dcir.high_r_mode || vbus_near_warn,
                        step_cap,
                    )
                })
                .flatten();

            let mut next = coarse.map_or(target * (100 + adjust) / 100, |s| target + s);
            if adjust > 0 && next <= target {
                next = target + 1;
            }
            if adjust < 0 && next >= target && target > 0 {
                next = target - 1;
            }
            if adjust > 0 {
                if let Some(sc) = self.ratchet.cap {
                    next = next.min(sc.0.max(target));
                }
            }
            if !inp.cv_only && next < 500 {
                next = 500;
            } else if inp.cv_only && next < 300 && vbat < eff.setpoint {
                next = 300;
            }
            if adjust > 0 {
                self.pps_hold.arm_after_raise(inp, next, self.ir_drop_hold);
            }
            return StageACandidate {
                kind: CandidateKind::PidStep,
                target: BusMa(next.max(0)),
                adjust,
                wants_write: true,
                force_write: false,
            };
        }

        let hyst = PpsHoldGuard::hyst_ma(inp, self.ir_drop_hold);
        if pps_env > 0 && target > pps_env + hyst {
            return StageACandidate {
                kind: CandidateKind::PidStep,
                target: BusMa(pps_env.max(0)),
                adjust,
                wants_write: true,
                force_write: false,
            };
        }
        if inp.last_written.0 < 0 {
            return StageACandidate {
                kind: CandidateKind::PidStep,
                target: BusMa(target.max(0)),
                adjust,
                wants_write: true,
                force_write: true,
            };
        }
        StageACandidate {
            kind: if pps_env > 0 { CandidateKind::PpsHold } else { CandidateKind::PidStep },
            target: BusMa(target.max(0)),
            adjust,
            wants_write: false,
            force_write: false,
        }
    }

    pub fn step(&mut self, inp: &RegInput<'_>) -> PidOutput {
        let cand = self.generate_stage_a_candidate(inp);
        let votes = StageBVotes {
            cap: Some(inp.cap),
            tfg_protect: inp.tfg_protect,
            thermal: Some(inp.thermal_ceil),
            pps_env: inp.pps_env,
            kernel_safety: inp.kernel_safety,
        };
        let dec = TwoStageArbiter::arbitrate(cand, votes, inp.last_written);
        PidOutput {
            adjust: dec.adjust,
            should_write: dec.should_write,
            force_write: dec.force_write,
            target_current: dec.target,
            win_voter: dec.win_voter,
        }
    }
}
