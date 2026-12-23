// SPDX-License-Identifier: GPL-2.0-only
// Pure, deterministic charging state machine (`ControlEngine::step_tick`).
// Models all operating modes as a mutually exclusive algebraic state machine (`ChargePhase`)
// and outputs a declarative `DesiredHw` snapshot reconciled idempotently by the thin I/O shell.

use crate::config::Config;
use crate::control::arbiter::{
    CandidateKind, StageACandidate, StageBVotes, TwoStageArbiter, VoteSource, MAX_STEP_EMERG_PCT,
};
use crate::control::pid::{
    cp_vbus_headroom_bounds, is_cp_vbus_in_11v_band, GaugeTracker, PidState, RegInput,
    COOL_TEMP_MAX_01C, CP_VBUS_CUT_MIN_INTERVAL_MS, CP_VBUS_CUT_PCT, CP_VBUS_FAST_POLL_MARGIN_MV,
    HW_TRIP_DERATE_PCT, LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C,
};
use crate::control::proto::{compute_pps_envelope, FastProto, PpsEnvContext, PpsEnvInput};
use crate::control::thermal::{TfgGuardState, ThermalInput, ThermalState};
use crate::control::thresholds::{
    compute_eff_thresholds_full, effective_temp_bounds_with_svooc, eval_timer_reset_throttle,
    need_ladder_hook, should_conservative_engage, EffThresholds, FullTermOutcome, FullTermSample,
    FullTermTracker, KernelSafetyParseResult, KernelSafetyShadowTracker, SustainedPeakTracker,
    SvoocStat, TempBounds, TfgStat, UfcsRawStat, WarmStat,
};
use crate::device::{DevicePolicy, PlatformCaps};
use crate::power::cap_for_proto_full;
use crate::sys::{is_valid_cell_vbat_mv, BatteryLog, MODULE_VERSION};
use crate::units::{BusMa, CellMa, CellMv, Temp01C};

pub const FAILSAFE_MAX_TRIPS: u8 = 2;
pub const FAILSAFE_RECOVER_DERATE_PCT: i64 = 80;
/// Adaptive session CV voltage backoff (mV) applied after a 1st FAILSAFE recovery
/// to widen headroom below `failsafe` on marginal/aging cells without affecting healthy sessions.
pub const FAILSAFE_RECOVER_SETPOINT_BACKOFF_MV: i64 = 20;
/// Quiescent high-SOC FAILSAFE_HOLD recovery: when `CHG_DISABLE=1` has held zero-current rest
/// (`ibat <= 50mA`) below `cfg.warn_zone - 150mV` for >= 5s, allow derated re-engage even when
/// high-SOC resting OCV stays above fixed `FAILSAFE_RECOVER_MV` (4200mV).
pub const FAILSAFE_CALM_RECOVER_MARGIN_MV: i64 = 150;
pub const FAILSAFE_CALM_RECOVER_MS: u64 = 5000;
pub const FAILSAFE_CALM_MAX_IBAT_MA: i64 = 50;
/// SOC threshold at which `oplus_vooc_fastchg_work` enables its monotonic `pre_ret_info` ratchet.
pub const ADSP_VOOC_RATCHET_SOC: i64 = 76;

pub fn compute_failsafe_derate_cap(
    trip_ibus: i64,
    target_current: i64,
    derate_floor_ma: i64,
    cap_current: i64,
    prev_ovp_cap: Option<BusMa>,
) -> BusMa {
    let base = if trip_ibus > 0 { trip_ibus } else { target_current };
    let mut next = (base * FAILSAFE_RECOVER_DERATE_PCT / 100).max(derate_floor_ma.max(500));
    if cap_current > 0 {
        next = next.min(cap_current);
    }
    if let Some(prev) = prev_ovp_cap {
        next = next.min(prev.0);
    }
    BusMa(next.max(300))
}

pub fn post_timer_reset_target(
    prev_target: BusMa,
    post_ibus: BusMa,
    discharging: bool,
    ramp_coarse_ma: i64,
    cap_current: BusMa,
    ceiling: BusMa,
) -> BusMa {
    let reclamp = if !discharging && post_ibus.0 > 0 {
        (post_ibus.0 + ramp_coarse_ma.max(500)).max(2000)
    } else {
        2000
    };
    let mut t = prev_target.0.min(reclamp);
    if cap_current.0 > 0 {
        t = t.min(cap_current.0);
    }
    if ceiling.0 > 0 {
        t = t.min(ceiling.0);
    }
    let floor = if cap_current.0 > 0 { 500.min(cap_current.0) } else { 500 };
    BusMa(t.max(floor).max(0))
}

pub const fn is_ht_hold_active(
    ht_hold_exists: bool,
    temp: Option<i64>,
    max_t: i64,
    res_t: i64,
) -> bool {
    match temp {
        Some(tv) => tv >= max_t || (ht_hold_exists && tv > res_t),
        None => ht_hold_exists,
    }
}

// ============================================================================
// Pure Observation Inputs & Declarative Desired-Hardware Outputs
// ============================================================================

#[derive(Clone, Debug, Default)]
pub struct StartupObs {
    pub now_ms: u64,
    pub dry_run: bool,
    pub cvchg_loaded: bool,
    pub init_temp: Option<i64>,
    pub ht_hold_exists: bool,
    pub plc_on: bool,
    pub plc_status: String,
    pub warm_stat: Option<WarmStat>,
    pub svooc_stat: Option<SvoocStat>,
}

#[derive(Clone, Debug, Default)]
pub struct HealthSample {
    pub puc_stat: Option<String>,
    pub warm_stat_raw: Option<String>,
    pub pdo_stat: Option<String>,
    pub svooc_stat_raw: Option<String>,
    pub ladder_hook_on: bool,
    pub full_hook_on: bool,
    pub warm_hook_on: bool,
    pub pdo_hook_on: bool,
    pub svooc_full_on: bool,
    pub svooc_warm_on: bool,
    pub svooc_init_cap_ma: i64,
    pub shell_inject_on: bool,
}

#[derive(Clone, Debug)]
pub struct TickObs {
    pub now_ms: u64,
    pub usb_online: Option<bool>,
    pub batt: Option<BatteryLog>,
    pub adapter_power: i64,
    pub cpa_power: i64,
    pub adapter_imax: i64,
    pub ufcs_raw_stat: Option<UfcsRawStat>,
    pub warm_stat: Option<WarmStat>,
    pub svooc_stat: Option<SvoocStat>,
    pub tfg_stat: Option<TfgStat>,
    pub cvchg_loaded: bool,
    pub plc_on: bool,
    pub plc_status: String,
    pub ht_hold_exists: bool,
    pub kernel_safety: KernelSafetyParseResult,
    pub health: Option<HealthSample>,
}

impl Default for TickObs {
    fn default() -> Self {
        Self {
            now_ms: 0,
            usb_online: Some(true),
            batt: None,
            adapter_power: 0,
            cpa_power: 0,
            adapter_imax: 0,
            ufcs_raw_stat: None,
            warm_stat: None,
            svooc_stat: None,
            tfg_stat: None,
            cvchg_loaded: true,
            plc_on: false,
            plc_status: String::new(),
            ht_hold_exists: false,
            kernel_safety: KernelSafetyParseResult::default(),
            health: None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CsvRowData {
    pub soc: i64,
    pub vbat_mv: i64,
    pub ibat_ma: i64,
    pub temp01: i64,
    pub vbus_mv: i64,
    pub chgtype: i64,
    pub target_ma: i64,
    pub note: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControlOut {
    Released { clear_proto_disables: bool },
    Active { proto: FastProto, bus_ma: i64, force_write: bool },
    /// ADSP SVOOC AP-side thermal/warm assist: drives only `VOOC_CURR` + `COOL_DOWN=0` (with
    /// optional `svooc_warm_hook` 49.5°C & `shell_back` injection; never touches `FV_MAX`,
    /// `GAUGE_UPDATE`, or `full`/`ladder`/`pdo`/`svooc_full`).
    AdspAssist { vooc_curr_ma: i64 },
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DesiredHooks {
    pub full: bool,
    pub ladder: bool,
    pub ladder_mv: i64,
    pub warm: bool,
    pub pdo: bool,
    pub svooc_full: bool,
    pub svooc_warm: bool,
    /// Pre-armed first-handshake SVOOC unlock cap (`svooc_init_cap_ma`, 0 = off).
    pub svooc_init_cap_ma: i64,
    pub shell_inject_val: Option<i64>,
}

impl DesiredHooks {
    #[cfg(test)]
    pub const fn any_kernel_hook(self) -> bool {
        self.full
            || self.ladder
            || self.warm
            || self.pdo
            || self.svooc_full
            || self.svooc_warm
            || self.svooc_init_cap_ma > 0
    }
}

/// Declarative desired hardware actuator state, reconciled idempotently by the I/O shell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DesiredHw {
    pub control: ControlOut,
    pub chg_disable: bool,
    pub apply_proto_switches: bool,
    pub ht_hold: bool,
    pub fv_target: i64,
    pub gauge_rate: i64,
    pub hooks: DesiredHooks,
}

/// Rare edge-triggered side effects alongside declarative `DesiredHw`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TickEvent {
    Log(String),
    Csv(CsvRowData),
    RearmGauge(i64),
    TimerReset(&'static str),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TickOutput {
    pub hw: DesiredHw,
    pub events: Vec<TickEvent>,
    pub sleep_ms: u64,
    pub exit_code: Option<i32>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StateSnapshot {
    pub phase: &'static str,
    pub engaged: bool,
    pub cv_only: bool,
    pub target_ma: i64,
    pub ceiling_ma: i64,
    pub thermal_pred: i64,
    pub timer_count: i64,
    pub drop_count: i64,
    pub proto_replug_mask: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ThermalSnapshot {
    pub temp01: i64,
    pub pred: i64,
    pub ith_cur: i64,
    pub ceil: i64,
}

// ============================================================================
// Mutually Exclusive Algebraic State Machine
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CvStage {
    Ramp,
    HighSocGentleRamp,
    CvOnly { unlock_hits: u8 },
}

impl CvStage {
    pub const fn is_cv_only(self) -> bool {
        matches!(self, Self::CvOnly { .. })
    }
    pub const fn is_high_soc_ramp(self) -> bool {
        matches!(self, Self::HighSocGentleRamp)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoldState {
    FailsafeLatch { calm_since_ms: u64 },
    FailsafeBreaker,
    HighTemp,
    LowTemp,
    PlcBypass { clear_hits: u8, timeout_hits: u8 },
    DoneFull,
    DropLatched,
}

/// State that exists ONLY during active fast-charge control (dropped automatically on exit).
#[derive(Clone, Debug)]
pub struct ActiveSession {
    pub proto: FastProto,
    pub target: BusMa,
    pub ceiling: BusMa,
    pub last_written: BusMa,
    pub last_win_voter: Option<VoteSource>,
    pub cv_stage: CvStage,
    pub pid: PidState,
    pub gauge: GaugeTracker,
    pub full_term: FullTermTracker,
    pub peak_tracker: SustainedPeakTracker,
    pub safety_shadow: KernelSafetyShadowTracker,
    pub saw_high_v: bool,
    pub throttle_hits: i64,
    pub renegotiate_until_ms: u64,
    pub drop_lo_since_ms: u64,
    pub gate_log_ms: u64,
    pub last_timer_reset_ms: u64,
    pub failsafe_hits: i64,
    pub failsafe_since_ms: u64,
    pub failsafe_last_hit_ms: u64,
    pub failsafe_trip_ibus: i64,
    pub zero_ibat_hits: i64,
    pub ladder_dead: bool,
}

impl ActiveSession {
    fn new(proto: FastProto, now_ms: u64) -> Self {
        let mut pid = PidState::default();
        pid.reset_for_proto_switch(now_ms);
        let mut gauge = GaugeTracker::default();
        gauge.reset();
        gauge.engage_ms = now_ms;
        Self {
            proto,
            target: BusMa(0),
            ceiling: BusMa(0),
            last_written: BusMa(-1),
            last_win_voter: None,
            cv_stage: CvStage::Ramp,
            pid,
            gauge,
            full_term: FullTermTracker::default(),
            peak_tracker: SustainedPeakTracker::default(),
            safety_shadow: KernelSafetyShadowTracker::default(),
            saw_high_v: false,
            throttle_hits: 0,
            renegotiate_until_ms: 0,
            drop_lo_since_ms: 0,
            gate_log_ms: 0,
            last_timer_reset_ms: now_ms,
            failsafe_hits: 0,
            failsafe_since_ms: 0,
            failsafe_last_hit_ms: 0,
            failsafe_trip_ibus: 0,
            zero_ibat_hits: 0,
            ladder_dead: false,
        }
    }
}

/// Pure-userspace thermal-assist state for Qualcomm ADSP SVOOC (no PID, no kernel hooks).
#[derive(Clone, Debug)]
pub struct AdspAssistSession {
    pub vooc_curr_ma: BusMa,
    pub ceiling: BusMa,
    pub safety_shadow: KernelSafetyShadowTracker,
}

#[derive(Clone, Debug)]
pub enum ChargePhase {
    Idle,
    Hold(HoldState),
    Active(Box<ActiveSession>),
    AdspVoocAssist(Box<AdspAssistSession>),
}

/// Hysteresis battery-temperature gate for `shell_back/emul_temp` injection (0.1°C).
/// UFCS/PPS: arms at >=37.0°C and releases at <=35.0°C (preserves real skin temp during cold charging).
/// SVOOC (`SVOOC_CV_ENABLE=1`): arms at >=33.0°C (above kernel 32.1°C `oplus_comm_check_shell_temp`
/// cutoff, ahead of OEM 38.0°C SVOOC shell derate) and releases at <=31.5°C.
pub const SHELL_GATE_ON_01C: i64 = 370;
pub const SHELL_GATE_OFF_01C: i64 = 350;
pub const SHELL_GATE_SVOOC_ON_01C: i64 = 330;
pub const SHELL_GATE_SVOOC_OFF_01C: i64 = 315;

/// Plug-in session memory surviving across `Active -> Hold/Idle -> Active`.
#[derive(Clone, Debug, Default)]
pub struct SessionMemory {
    pub thermal: ThermalState,
    pub tfg_guard: TfgGuardState,
    pub shell_gate_active: bool,
    pub dropped_to_5v: bool,
    pub drop_count: i64,
    pub last_drop_ms: u64,
    pub drop_soc_ref: i64,
    pub drop_temp_ref: i64,
    pub timer_reset_count: i64,
    pub proto_lost_hits: i64,
    pub failsafe_trip_count: u8,
    pub ovp_cap_ma: Option<BusMa>,
    pub ovp_backoff_mv: i64,
    pub conservative_cell: bool,
}

pub struct ControlEngine {
    pub(crate) cfg: Config,
    pub(crate) policy: DevicePolicy,
    pub(crate) caps: PlatformCaps,
    pub(crate) eff: EffThresholds,
    pub(crate) phase: ChargePhase,
    pub(crate) session: SessionMemory,
    pub(crate) batt: BatteryLog,
    boot_proto: (u8, u8, u8),
    cell_series_cfg_last: u8,
    proto_safety_logged: bool,
    tick: u64,
    cap_current: i64,
    cap_valid: bool,
    cap_logged: i64,
    fetch_fail: i64,
    pub(crate) last_chgtype: i64,
    ladder_health_ms: u64,
    pub(crate) write_fail: bool,
    pub(crate) preserve_chg_disable: bool,
    pub(crate) clean_unplug_exit: bool,
}

impl ControlEngine {
    pub fn new(
        mut cfg: Config,
        policy: DevicePolicy,
        caps: PlatformCaps,
        cvchg_loaded: bool,
    ) -> (Self, Vec<String>) {
        let mut logs = Vec::new();
        if let Some(w) = cfg.above_device_fv_warning(&policy) {
            logs.push(w);
        }
        let proto_safety_logged = if !cfg.enforce_protocol_safety() {
            logs.push("ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1".to_string());
            true
        } else {
            false
        };
        let eff = compute_eff_thresholds_full(
            &cfg,
            15,
            cvchg_loaded && cfg.ladder_hook_enable == 1,
            policy.pps_no_ladder_clamp.0,
        );
        let boot_proto = (cfg.ufcs_enable, cfg.vooc_enable, cfg.pps_enable);
        let cell_series_cfg_last = cfg.cell_series;
        let engine = Self {
            cfg,
            policy,
            caps,
            eff,
            phase: ChargePhase::Idle,
            session: SessionMemory::default(),
            batt: BatteryLog::default(),
            boot_proto,
            cell_series_cfg_last,
            proto_safety_logged,
            tick: 0,
            cap_current: 0,
            cap_valid: false,
            cap_logged: 0,
            fetch_fail: 0,
            last_chgtype: 0,
            ladder_health_ms: 0,
            write_fail: false,
            preserve_chg_disable: false,
            clean_unplug_exit: false,
        };
        (engine, logs)
    }

    // ---- Queries & Snapshots ----

    pub fn active(&self) -> Option<&ActiveSession> {
        match &self.phase {
            ChargePhase::Active(a) => Some(a),
            _ => None,
        }
    }

    pub fn active_mut(&mut self) -> Option<&mut ActiveSession> {
        match &mut self.phase {
            ChargePhase::Active(a) => Some(a),
            _ => None,
        }
    }

    pub fn is_engaged(&self) -> bool {
        matches!(self.phase, ChargePhase::Active(_))
    }

    pub fn is_adsp_assist(&self) -> bool {
        matches!(self.phase, ChargePhase::AdspVoocAssist(_))
    }

    pub fn is_failsafe_latched(&self) -> bool {
        matches!(self.phase, ChargePhase::Hold(HoldState::FailsafeLatch { .. }))
    }

    pub fn is_high_temp_hold(&self) -> bool {
        matches!(self.phase, ChargePhase::Hold(HoldState::HighTemp))
    }

    pub fn target_ma(&self) -> i64 {
        match &self.phase {
            ChargePhase::Active(a) => a.target.0,
            ChargePhase::AdspVoocAssist(adsp) => adsp.vooc_curr_ma.0,
            _ => 0,
        }
    }

    pub fn phase_name(&self) -> &'static str {
        match &self.phase {
            ChargePhase::Hold(HoldState::FailsafeLatch { .. }) => "failsafe",
            ChargePhase::Hold(HoldState::FailsafeBreaker) => "failsafe_latched",
            ChargePhase::Hold(HoldState::HighTemp) => "high_temp",
            ChargePhase::Hold(HoldState::LowTemp) => "low_temp",
            ChargePhase::Hold(HoldState::PlcBypass { .. }) => "bypass",
            ChargePhase::Hold(HoldState::DoneFull) => "done_full",
            ChargePhase::Hold(HoldState::DropLatched) => "drop_latched",
            ChargePhase::Active(a) if a.cv_stage.is_cv_only() => "cv_only",
            ChargePhase::Active(_) => "engaged",
            ChargePhase::AdspVoocAssist(_) => "adsp_assist",
            ChargePhase::Idle if self.session.failsafe_trip_count >= FAILSAFE_MAX_TRIPS => {
                "failsafe_latched"
            }
            ChargePhase::Idle
                if self.session.drop_count > 0
                    && self.session.drop_count >= self.cfg.max_reengage =>
            {
                "drop_latched"
            }
            ChargePhase::Idle => "idle",
        }
    }

    pub fn state_snapshot(&self) -> StateSnapshot {
        let (engaged, cv_only, target_ma, ceiling_ma, thermal_pred) = match &self.phase {
            ChargePhase::Active(a) => (
                true,
                a.cv_stage.is_cv_only(),
                a.target.0,
                if a.ceiling.0 > 0 { a.ceiling.0 } else { self.session.thermal.ceil },
                if self.session.thermal.init { self.session.thermal.pred } else { self.batt.batt_temp },
            ),
            ChargePhase::AdspVoocAssist(adsp) => (
                false,
                false,
                0,
                adsp.vooc_curr_ma.0,
                if self.session.thermal.init { self.session.thermal.pred } else { self.batt.batt_temp },
            ),
            _ => (false, false, 0, 0, 0),
        };
        let mask = u8::from(self.cfg.ufcs_enable != self.boot_proto.0)
            | (u8::from(self.cfg.vooc_enable != self.boot_proto.1) << 1)
            | (u8::from(self.cfg.pps_enable != self.boot_proto.2) << 2);
        StateSnapshot {
            phase: self.phase_name(),
            engaged,
            cv_only,
            target_ma,
            ceiling_ma,
            thermal_pred,
            timer_count: self.session.timer_reset_count,
            drop_count: self.session.drop_count,
            proto_replug_mask: mask,
        }
    }

    pub fn thermal_snapshot(&self) -> ThermalSnapshot {
        ThermalSnapshot {
            temp01: self.batt.batt_temp,
            pred: if self.session.thermal.init { self.session.thermal.pred } else { self.batt.batt_temp },
            ith_cur: self.session.thermal.ith_cur,
            ceil: self.session.thermal.ceil,
        }
    }

    pub fn needs_health_check(&self, now_ms: u64) -> bool {
        now_ms.saturating_sub(self.ladder_health_ms) >= 60_000
    }

    pub fn mark_write_fail(&mut self) {
        self.write_fail = true;
    }

    pub fn on_clear_chg_disable_failed(&mut self) {
        self.phase = ChargePhase::Hold(HoldState::FailsafeLatch { calm_since_ms: 0 });
        self.write_fail = true;
    }

    pub fn v_high_ok(&self) -> bool {
        let th = FastProto::from_chgtype(self.batt.charge_type)
            .map_or(5000, FastProto::high_v_mv);
        self.batt.wired_vbus_mv > th
    }

    pub fn ibat_ibus(&self) -> BusMa {
        self.policy
            .cell_series
            .cell_to_bus(CellMa(self.batt.ibat_ma), self.v_high_ok())
    }

    pub fn effective_cap_ma(&self) -> i64 {
        match self.session.ovp_cap_ma {
            Some(ovp) if self.cap_current > 0 => self.cap_current.min(ovp.0),
            Some(ovp) => ovp.0,
            None => self.cap_current,
        }
    }

    pub fn temp_bounds(
        &self,
        warm_stat: Option<&WarmStat>,
        svooc_stat: Option<&SvoocStat>,
    ) -> TempBounds {
        let proto = FastProto::from_chgtype(self.batt.charge_type).map(FastProto::chgtype);
        effective_temp_bounds_with_svooc(&self.cfg, &self.policy, warm_stat, svooc_stat, proto)
    }

    /// Authoritative protocol eligibility gate: UFCS/PPS require votable support;
    /// SVOOC(14) additionally requires `VOOC_ENABLE=1`, explicit `SVOOC_CV_ENABLE=1`,
    /// AP VOOCPHY hardware (DT 2/3, or runtime `ap_seen > 0` when DT is absent — never when DT=1 ADSP),
    /// loaded `cvchg.ko`, and verified kernel `svooc_stat` hooks.
    pub fn proto_eligible(
        &self,
        proto: FastProto,
        cvchg_loaded: bool,
        svooc_stat: Option<&SvoocStat>,
    ) -> bool {
        match proto {
            FastProto::Ufcs => self.caps.has_ufcs_curr,
            FastProto::Pps => self.caps.has_pps_curr,
            FastProto::Svooc => {
                let ap_ok = self.caps.has_ap_voocphy
                    || (!self.caps.ap_voocphy_known_adsp
                        && svooc_stat.is_some_and(|s| s.hooks_ready() && s.ap_seen > 0));
                self.cfg.vooc_enable == 1
                    && self.cfg.svooc_cv_enable == 1
                    && ap_ok
                    && cvchg_loaded
                    && svooc_stat.is_some_and(SvoocStat::hooks_ready)
            }
        }
    }

    /// Unified OEM safety ceiling combining `*_CURR/status` safety voters and SVOOC slave-CP fault latch.
    fn effective_kernel_safety(proto: FastProto, obs: &TickObs) -> Option<BusMa> {
        let vot_ks = obs
            .kernel_safety
            .vote
            .as_ref()
            .map(|v| BusMa(v.limit.0.max(0)));
        let cp_ks = if proto == FastProto::Svooc {
            obs.svooc_stat.as_ref().and_then(SvoocStat::cp_fault_cap_ma)
        } else {
            None
        };
        match (vot_ks, cp_ks) {
            (Some(v), Some(c)) => Some(BusMa(v.0.min(c.0))),
            (Some(v), None) => Some(v),
            (None, Some(c)) => Some(c),
            (None, None) => None,
        }
    }

    pub fn refresh_eff(&mut self, cvchg_loaded: bool) {
        let ct = FastProto::from_chgtype(self.batt.charge_type).map_or(15, FastProto::chgtype);
        let ladder_avail = cvchg_loaded
            && self.cfg.ladder_hook_enable == 1
            && !self.active().is_some_and(|a| a.ladder_dead);
        let base = compute_eff_thresholds_full(
            &self.cfg,
            ct,
            ladder_avail,
            self.policy.pps_no_ladder_clamp.0,
        );
        self.eff = base.with_backoff(self.session.ovp_backoff_mv);
    }

    /// Derive the complete declarative desired hardware state directly from `self.phase`.
    pub fn desired_hw(
        &mut self,
        warm_stat: Option<&WarmStat>,
        svooc_stat: Option<&SvoocStat>,
        cvchg_loaded: bool,
        force_write: bool,
    ) -> DesiredHw {
        let tb = self.temp_bounds(warm_stat, svooc_stat);
        let ht = self.is_high_temp_hold();
        let fs = self.is_failsafe_latched();
        let eff_cap = self.effective_cap_ma();

        let (control, svooc_hard_stopped) = match &self.phase {
            ChargePhase::Active(a) => {
                let q_cap = if a.last_win_voter == Some(VoteSource::KernelSafety) {
                    if eff_cap > 0 {
                        eff_cap.min(a.target.0.max(0))
                    } else {
                        a.target.0.max(0)
                    }
                } else {
                    eff_cap
                };
                let bus_ma =
                    a.proto
                        .quantize_current(a.target.0, a.cv_stage.is_cv_only(), q_cap);
                // Fail-closed semantic guard for SVOOC: `svooc_ibus_ma=0` means passthrough release
                // and `1..299` returns `-EINVAL`. When safety arbitration drives SVOOC below its
                // representable minimum (e.g. OEM hard-stop `v == 0` or `v < 300`), release to stock
                // so OEM `VOOC_CURR` / `VOOC_DISABLE` protection executes unimpeded.
                if a.target.0 < a.proto.min_active_bus_ma() || bus_ma < a.proto.min_active_bus_ma()
                {
                    (
                        ControlOut::Released {
                            clear_proto_disables: ht,
                        },
                        true,
                    )
                } else {
                    (
                        ControlOut::Active {
                            proto: a.proto,
                            bus_ma,
                            force_write,
                        },
                        false,
                    )
                }
            }
            ChargePhase::AdspVoocAssist(adsp) => (
                ControlOut::AdspAssist {
                    vooc_curr_ma: adsp.vooc_curr_ma.0,
                },
                false,
            ),
            _ => (
                ControlOut::Released {
                    clear_proto_disables: ht,
                },
                false,
            ),
        };

        let active_proto = self.active().map(|a| a.proto);
        let cur_proto = FastProto::from_chgtype(self.batt.charge_type);
        let adsp_svooc_ready = self.cfg.vooc_enable == 1
            && self.cfg.svooc_cv_enable == 1
            && self.caps.supports_adsp_vooc_assist();
        let svooc_or_preneg = !matches!(cur_proto, Some(FastProto::Ufcs | FastProto::Pps));
        let temp_ok_for_hooks =
            self.batt.batt_temp >= LOW_TEMP_HOLD_01C && self.batt.batt_temp < tb.full_hook_max.0;
        let allow_ufcs_pps = matches!(active_proto, Some(FastProto::Ufcs | FastProto::Pps))
            && temp_ok_for_hooks
            && self.caps.supports_proto(self.batt.charge_type);
        let allow_svooc = active_proto == Some(FastProto::Svooc)
            && !svooc_hard_stopped
            && temp_ok_for_hooks
            && self.proto_eligible(FastProto::Svooc, cvchg_loaded, svooc_stat);

        let warm_allow = self.batt.wired_online == 1
            && !matches!(self.phase, ChargePhase::Hold(_))
            && cur_proto != Some(FastProto::Svooc)
            && self.batt.batt_temp >= LOW_TEMP_HOLD_01C
            && self.batt.batt_temp < tb.engage_max.0
            && self.batt.batt_temp < tb.full_hook_max.0;
        let svooc_warm_allow = self.batt.wired_online == 1
            && !matches!(self.phase, ChargePhase::Hold(_))
            && !svooc_hard_stopped
            && svooc_or_preneg
            && (self.proto_eligible(FastProto::Svooc, cvchg_loaded, svooc_stat)
                || (adsp_svooc_ready && cvchg_loaded))
            && self.batt.batt_temp >= LOW_TEMP_HOLD_01C
            && self.batt.batt_temp < tb.engage_max.0
            && self.batt.batt_temp < tb.full_hook_max.0;
        let adsp_shell_allow = adsp_svooc_ready
            && svooc_or_preneg
            && self.batt.wired_online == 1
            && !matches!(self.phase, ChargePhase::Hold(_))
            && self.batt.batt_temp >= LOW_TEMP_HOLD_01C
            && self.batt.batt_temp < tb.engage_max.0;
        let ladder_dead = self.active().is_some_and(|a| a.ladder_dead);
        let want_ladder = allow_ufcs_pps
            && cvchg_loaded
            && self.cfg.ladder_hook_enable == 1
            && !ladder_dead
            && need_ladder_hook(self.eff.setpoint_mv(), &self.policy, self.batt.charge_type);

        let shell_eligible = (warm_allow || svooc_warm_allow || adsp_shell_allow)
            && self.cfg.shell_temp_inject == 1
            && self.caps.has_shell_back_tz;
        let shell_inject_val = if !shell_eligible {
            self.session.shell_gate_active = false;
            None
        } else {
            let (on_t, off_t) = if svooc_warm_allow || adsp_shell_allow {
                (SHELL_GATE_SVOOC_ON_01C, SHELL_GATE_SVOOC_OFF_01C)
            } else {
                (SHELL_GATE_ON_01C, SHELL_GATE_OFF_01C)
            };
            if self.batt.batt_temp >= on_t {
                self.session.shell_gate_active = true;
            } else if self.batt.batt_temp <= off_t {
                self.session.shell_gate_active = false;
            }
            self.session
                .shell_gate_active
                .then_some(self.cfg.shell_temp_inject_val)
        };

        let svooc_init_temp_ok = if self.batt.wired_online == 1 {
            self.batt.batt_temp >= LOW_TEMP_HOLD_01C
                && self.batt.batt_temp < tb.engage_max.0
                && self.batt.batt_temp < tb.full_hook_max.0
        } else {
            // Startup pre-sample (`init_session`) or brief `PROTO_LOST` (`usb_online=1`,
            // `wired_online=0`) waiting for SVOOC re-handshake: stay armed unless exiting
            // or last known battery temp was outside safe bounds.
            !self.clean_unplug_exit
                && (self.batt.batt_temp == 0
                    || (self.batt.batt_temp >= LOW_TEMP_HOLD_01C
                        && self.batt.batt_temp < tb.engage_max.0
                        && self.batt.batt_temp < tb.full_hook_max.0))
        };
        let svooc_init_cap_ma = if cvchg_loaded
            && !matches!(self.phase, ChargePhase::Hold(_))
            && !svooc_hard_stopped
            && svooc_init_temp_ok
        {
            crate::power::desired_svooc_init_cap_ma(
                self.cfg.svooc_cv_enable,
                self.cfg.vooc_enable,
                self.caps.has_ap_voocphy,
                self.cfg.svooc_cap_max,
                self.policy.svooc_cap_max().0,
            )
        } else {
            0
        };

        DesiredHw {
            control,
            chg_disable: fs,
            apply_proto_switches: !ht,
            ht_hold: ht,
            fv_target: self.cfg.fv_target,
            gauge_rate: self.cfg.gauge_rate,
            hooks: DesiredHooks {
                full: allow_ufcs_pps && self.cfg.full_hook_enable == 1,
                ladder: want_ladder,
                ladder_mv: self.eff.ladder_mv,
                warm: warm_allow,
                pdo: allow_ufcs_pps && self.batt.charge_type == 15,
                svooc_full: allow_svooc && self.cfg.full_hook_enable == 1,
                svooc_warm: svooc_warm_allow,
                svooc_init_cap_ma,
                shell_inject_val,
            },
        }
    }

    // ---- Internal Helpers ----

    fn log(ev: &mut Vec<TickEvent>, msg: String) {
        ev.push(TickEvent::Log(msg));
    }

    fn csv(&self, ev: &mut Vec<TickEvent>, note: &str) {
        ev.push(TickEvent::Csv(CsvRowData {
            soc: self.batt.ui_soc,
            vbat_mv: self.batt.vbat_mv,
            ibat_ma: self.batt.ibat_ma,
            temp01: self.batt.batt_temp,
            vbus_mv: self.batt.wired_vbus_mv,
            chgtype: self.batt.charge_type,
            target_ma: self.target_ma(),
            note: note.to_string(),
        }));
    }

    fn finish_tick(
        &mut self,
        obs: &TickObs,
        events: Vec<TickEvent>,
        sleep_ms: u64,
        force_write: bool,
    ) -> TickOutput {
        let hw = self.desired_hw(
            obs.warm_stat.as_ref(),
            obs.svooc_stat.as_ref(),
            obs.cvchg_loaded,
            force_write,
        );
        let has_timer_reset = events
            .iter()
            .any(|e| matches!(e, TickEvent::TimerReset(_)));
        if !has_timer_reset {
            if let (ChargePhase::Active(a), ControlOut::Active { bus_ma, .. }) =
                (&mut self.phase, &hw.control)
            {
                if force_write || a.last_written.0 < 0 || *bus_ma != a.last_written.0 {
                    a.last_written = BusMa(*bus_ma);
                }
            }
        }
        TickOutput {
            hw,
            events,
            sleep_ms,
            exit_code: None,
        }
    }

    fn enter_phase(&mut self, next: ChargePhase, keep_thermal: bool) {
        self.phase = next;
        self.write_fail = false;
        self.last_chgtype = 0;
        self.session.thermal.hist.clear();
        self.session.thermal.hist_last_ms = 0;
        self.session.thermal.pred = 0;
        if keep_thermal {
            self.session.dropped_to_5v = true;
        } else {
            self.session.thermal.clear_all();
            self.session.tfg_guard.reset();
            self.session.dropped_to_5v = false;
        }
    }

    fn note_win_voter(&mut self, ev: &mut Vec<TickEvent>, voter: VoteSource, tgt: BusMa, wrote: bool) {
        let changed = self.active_mut().is_some_and(|a| {
            let c = a.last_win_voter != Some(voter);
            a.last_win_voter = Some(voter);
            c
        });
        if changed && wrote {
            let ceil = self.active().map_or(0, |a| a.ceiling.0);
            Self::log(
                ev,
                format!("ARBITER win={} target={}mA cap={} ceiling={}", voter.as_str(), tgt.0, self.cap_current, ceil),
            );
        }
    }

    fn run_thermal(&mut self, now_ms: u64) -> BusMa {
        let v_high = self.v_high_ok();
        let ibus = self.ibat_ibus();
        let (cv_only, bypass) = self.active().map_or((false, false), |a| {
            let shunt_active = self.batt.led_on
                || self.batt.discharging
                || (v_high && self.batt.vbat_mv < self.eff.warn - 80 && ibus.0 < a.target.0 / 2);
            (
                a.cv_stage.is_cv_only(),
                shunt_active && a.last_win_voter == Some(VoteSource::Thermal),
            )
        });
        self.session.thermal.step(ThermalInput {
            temp: Temp01C(self.batt.batt_temp),
            cap: BusMa(self.effective_cap_ma()),
            floor: BusMa(self.cfg.derate_floor_ma),
            target: Temp01C(self.cfg.thermal_target),
            now_ms,
            cv_only,
            discharging: self.batt.discharging,
            v_high_ok: v_high,
            ibat_ibus: ibus,
            bypass_anti_windup: bypass,
        })
    }

    fn update_cap(&mut self, ev: &mut Vec<TickEvent>, obs: &TickObs) {
        let (aimax, raw_imax) = if self.batt.charge_type == 15 {
            (
                obs.adapter_imax,
                obs.ufcs_raw_stat.map_or(0, |st| st.valid_11v_raw_imax()),
            )
        } else {
            (0, 0)
        };
        match cap_for_proto_full(
            self.batt.charge_type,
            obs.adapter_power,
            obs.cpa_power,
            self.cfg.cap_max,
            self.cfg.pps_cap_max,
            self.cfg.svooc_cap_max,
            aimax,
            raw_imax,
        ) {
            Some(pc) => {
                self.cap_current = pc.cap_ma;
                if self.cap_current != self.cap_logged {
                    if raw_imax > 9100 && self.batt.charge_type == 15 && self.cap_current > 9100 {
                        Self::log(
                            ev,
                            format!(
                                "CAP proto={} power={} mW raw_imax={} mA -> {} mA (cap_max={} pps_cap={} svooc_cap={})",
                                self.batt.charge_type, pc.power_mw, raw_imax, self.cap_current, self.cfg.cap_max, self.cfg.pps_cap_max, self.cfg.svooc_cap_max
                            ),
                        );
                    } else {
                        Self::log(
                            ev,
                            format!(
                                "CAP proto={} power={} mW -> {} mA (cap_max={} pps_cap={} svooc_cap={})",
                                self.batt.charge_type, pc.power_mw, self.cap_current, self.cfg.cap_max, self.cfg.pps_cap_max, self.cfg.svooc_cap_max
                            ),
                        );
                    }
                    self.cap_logged = self.cap_current;
                }
                self.cap_valid = true;
            }
            None => {
                self.cap_current = 0;
                self.cap_valid = false;
            }
        }
    }

    fn update_cv_stage(&mut self, ev: &mut Vec<TickEvent>, initial_engage: bool) {
        let Some(stage) = self.active().map(|a| a.cv_stage) else { return };
        let (vbat, soc) = (self.batt.vbat_mv, self.batt.ui_soc);

        match stage {
            CvStage::CvOnly { mut unlock_hits } => {
                if soc < self.cfg.soc_cv_only && vbat < self.eff.setpoint - 30 {
                    unlock_hits = unlock_hits.saturating_add(1);
                    if unlock_hits >= 10 {
                        if let Some(a) = self.active_mut() {
                            a.cv_stage = CvStage::Ramp;
                        }
                        Self::log(
                            ev,
                            format!(
                                "CV_UNLATCH soc={} < {} vbat={} < {} -> resume raise",
                                soc, self.cfg.soc_cv_only, vbat, self.eff.setpoint - 30
                            ),
                        );
                        return;
                    }
                } else {
                    unlock_hits = 0;
                }
                if let Some(a) = self.active_mut() {
                    a.cv_stage = CvStage::CvOnly { unlock_hits };
                }
            }
            CvStage::Ramp | CvStage::HighSocGentleRamp => {
                let enter_cv = if vbat >= self.eff.vbat_cv_only {
                    true
                } else if soc >= self.cfg.soc_cv_only {
                    if initial_engage && vbat < self.eff.stop {
                        if let Some(a) = self.active_mut() {
                            a.cv_stage = CvStage::HighSocGentleRamp;
                        }
                        Self::log(
                            ev,
                            format!(
                                "HIGH_SOC_GENTLE_RAMP soc={} vbat={} < stop={} -> defer CV_ONLY until stop zone",
                                soc, vbat, self.eff.stop
                            ),
                        );
                        return;
                    }
                    !(stage.is_high_soc_ramp() && vbat < self.eff.stop)
                } else {
                    if let Some(a) = self.active_mut() {
                        a.cv_stage = CvStage::Ramp;
                    }
                    false
                };
                if !enter_cv {
                    return;
                }

                let ibat_ibus = self.ibat_ibus().0;
                let eff_cap = self.effective_cap_ma();
                let new_tgt = {
                    let ChargePhase::Active(a) = &mut self.phase else { unreachable!() };
                    a.cv_stage = CvStage::CvOnly { unlock_hits: 0 };
                    if soc >= self.cfg.soc_cv_only {
                        a.pid.ratchet.clear_unlocked();
                    }
                    if !initial_engage {
                        // Pure voltage-margin rule (decoupled from `led_on`): only clamp target down
                        // to `ibat_ibus` when cell voltage has genuinely entered `eff.warn`; below
                        // `eff.warn`, freezing raises prevents overshoot without slashing under load.
                        if vbat >= self.eff.warn
                            && !self.batt.discharging
                            && ibat_ibus > 0
                            && a.target.0 > ibat_ibus
                        {
                            a.target = BusMa(ibat_ibus);
                        }
                        if eff_cap > 0 && a.target.0 > eff_cap {
                            a.target = BusMa(eff_cap);
                        }
                        if a.target.0 < 300 && vbat < self.eff.setpoint {
                            a.target = BusMa(300);
                        }
                    }
                    a.target.0
                };
                Self::log(
                    ev,
                    if initial_engage {
                        format!("CV_ONLY soc={} vbat={} (no raise; initial target follows)", soc, vbat)
                    } else {
                        format!("CV_ONLY soc={} vbat={} target={} (no raise)", soc, vbat, new_tgt)
                    },
                );
                self.csv(ev, "CV_ONLY");
            }
        }
    }

    fn compute_initial_target(
        &mut self,
        proto: FastProto,
        cv_stage: CvStage,
        now_ms: u64,
        ks_limit: Option<BusMa>,
    ) -> (BusMa, BusMa) {
        let ceil = self.run_thermal(now_ms);
        let ibus = self.ibat_ibus();
        let mut tgt = if self.v_high_ok() && !self.batt.discharging && ibus.0 > 0 { ibus.0 } else { 0 };
        match cv_stage {
            CvStage::HighSocGentleRamp => tgt = tgt.max(1200),
            CvStage::Ramp => {
                tgt = tgt.max(proto.initial_ramp_floor(
                    &self.eff,
                    CellMv(self.batt.vbat_mv),
                    ibus,
                    self.batt.ui_soc,
                ));
            }
            CvStage::CvOnly { .. } if tgt < 300 && self.batt.vbat_mv < self.eff.setpoint => tgt = 300,
            CvStage::CvOnly { .. } => {}
        }
        if let Some(ks) = ks_limit {
            tgt = tgt.min(ks.0.max(0));
        }
        (BusMa(tgt.min(self.effective_cap_ma()).min(ceil.0).max(0)), ceil)
    }

    // ---- Public Lifecycle Entry Points ----

    pub fn apply_ladder_health(&mut self, puc_stat: &str, ladder_hook_on: bool) -> Vec<TickEvent> {
        let mut ev = Vec::new();
        let parts: Vec<&str> = puc_stat.split_whitespace().collect();
        if parts.len() < 4 {
            return ev;
        }
        if parts[2] == "1" && parts[3] == "0" {
            if let Some(a) = self.active_mut() {
                a.ladder_dead = false;
            }
            return ev;
        }
        if !ladder_hook_on {
            return ev;
        }
        let (reason, tag) = if parts[2] == "0" {
            ("kprobe_ok=0", "LADDER_NOHOOK")
        } else if parts[3] == "1" {
            ("poisoned=1", "LADDER_DEAD")
        } else {
            return ev;
        };
        Self::log(&mut ev, format!("LADDER_HOOK_DEAD {} puc_stat=[{}] -> off", reason, puc_stat));
        self.csv(&mut ev, tag);
        if let Some(a) = self.active_mut() {
            a.ladder_dead = true;
        }
        ev
    }

    pub fn apply_config_update(
        &mut self,
        cfg: Config,
        new_policy: DevicePolicy,
        now_ms: u64,
        cvchg_loaded: bool,
    ) -> Vec<TickEvent> {
        let mut ev = Vec::new();
        let series_changed = cfg.cell_series != self.cell_series_cfg_last
            || new_policy.cell_series != self.policy.cell_series;
        self.cfg = cfg;
        if series_changed {
            self.cell_series_cfg_last = self.cfg.cell_series;
            self.policy = new_policy;
            let (vbat, ibat, series, v_high) = (
                self.batt.vbat_mv,
                self.batt.ibat_ma,
                self.policy.cell_series,
                self.v_high_ok(),
            );
            if let Some(a) = self.active_mut() {
                a.peak_tracker.reset();
                if vbat > 0 {
                    a.gauge.resync_baseline_sample(CellMv(vbat), CellMa(ibat), series, v_high, now_ms);
                }
            }
            Self::log(
                &mut ev,
                format!(
                    "CELL_SERIES hot-reloaded cfg={} -> {} (source={})",
                    self.cfg.cell_series,
                    self.policy.cell_series.as_str(),
                    self.policy.cell_series_source
                ),
            );
        }
        if let Some(w) = self.cfg.above_device_fv_warning(&self.policy) {
            Self::log(&mut ev, w);
        }
        if !self.cfg.enforce_protocol_safety() {
            if !self.proto_safety_logged {
                Self::log(&mut ev, "ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1".to_string());
                self.proto_safety_logged = true;
            }
        } else {
            self.proto_safety_logged = false;
        }
        self.refresh_eff(cvchg_loaded);
        ev
    }

    pub fn init_session(&mut self, obs: &StartupObs) -> (DesiredHw, Vec<TickEvent>) {
        let mut ev = Vec::new();
        let tb = self.temp_bounds(obs.warm_stat.as_ref(), obs.svooc_stat.as_ref());
        Self::log(
            &mut ev,
            format!(
                "cvchg {} (Rust / {} {} soc={} kmi={} profile={}) start DRY_RUN={} thermal_tgt={} floor={} setpoint={} pps_sp={} pps_clamp={} fv={} red={} failsafe={} hold={} max_temp={} resume_temp={} cv_soc={} cv_vbat={} ufcs={} vooc={} pps={} svooc_cv={}(ap={}) bypass_buck={} ladder={}/+{}mv full_hook={} cap_max={} pps_cap={} svooc_cap={} div={}",
                MODULE_VERSION, self.policy.model, self.policy.cell_series.as_str(),
                self.policy.soc_vendor.as_str(), self.policy.kmi_key, self.policy.profile_label,
                u8::from(obs.dry_run), self.cfg.thermal_target, self.cfg.derate_floor_ma,
                self.cfg.setpoint, self.cfg.pps_setpoint, self.policy.pps_no_ladder_clamp.0,
                self.cfg.fv_target, self.cfg.hard_red, self.cfg.failsafe,
                self.cfg.failsafe_hold_ticks, tb.engage_max.0, tb.engage_resume.0,
                self.cfg.soc_cv_only, self.cfg.vbat_cv_only, self.cfg.ufcs_enable,
                self.cfg.vooc_enable, self.cfg.pps_enable, self.cfg.svooc_cv_enable,
                u8::from(self.caps.has_ap_voocphy), self.cfg.bypass_force_buck,
                self.cfg.ladder_hook_enable, self.cfg.ladder_mv_margin, self.cfg.full_hook_enable,
                self.cfg.cap_max, self.cfg.pps_cap_max, self.cfg.svooc_cap_max, self.cfg.votable_div
            ),
        );
        Self::log(&mut ev, "STARTUP_CLEANUP stale forces".to_string());

        let ht_active =
            is_ht_hold_active(obs.ht_hold_exists, obs.init_temp, tb.engage_max.0, tb.engage_resume.0);
        if ht_active {
            self.enter_phase(ChargePhase::Hold(HoldState::HighTemp), false);
            Self::log(
                &mut ev,
                format!(
                    "STARTUP_HIGH_TEMP_HOLD temp={} max={} resume={} -> stock (protocol switches deferred)",
                    obs.init_temp.map_or_else(|| "NA".into(), |v| v.to_string()),
                    tb.engage_max.0, tb.engage_resume.0
                ),
            );
        } else {
            let next = if obs.plc_on {
                Self::log(
                    &mut ev,
                    format!(
                        "STARTUP_PLC_BYPASS_HOLD status={} -> defer engage to stock",
                        if obs.plc_status.is_empty() { "NA" } else { &obs.plc_status }
                    ),
                );
                ChargePhase::Hold(HoldState::PlcBypass { clear_hits: 0, timeout_hits: 0 })
            } else {
                ChargePhase::Idle
            };
            self.enter_phase(next, false);
            Self::log(
                &mut ev,
                if obs.ht_hold_exists {
                    format!(
                        "HIGH_TEMP_RESUME_STARTUP temp={} <= {} ufcs={} vooc={} pps={}",
                        obs.init_temp.map_or_else(|| "NA".into(), |v| v.to_string()),
                        tb.engage_resume.0, self.cfg.ufcs_enable, self.cfg.vooc_enable, self.cfg.pps_enable
                    )
                } else {
                    format!(
                        "PROTO_SWITCHES ufcs={} vooc={} pps={} bypass_buck={} (replug required after proto change)",
                        self.cfg.ufcs_enable, self.cfg.vooc_enable, self.cfg.pps_enable, self.cfg.bypass_force_buck
                    )
                },
            );
        }
        self.ladder_health_ms = obs.now_ms;
        self.session.last_drop_ms = obs.now_ms;
        let mut hw =
            self.desired_hw(obs.warm_stat.as_ref(), obs.svooc_stat.as_ref(), obs.cvchg_loaded, false);
        if obs.init_temp.is_some_and(|t| t < LOW_TEMP_HOLD_01C || t >= tb.full_hook_max.0) {
            hw.hooks.svooc_init_cap_ma = 0;
        }
        (hw, ev)
    }

    pub fn finish_timer_reset(
        &mut self,
        post_batt: Option<BatteryLog>,
        post_now_ms: u64,
        renego_ok: bool,
        pulse_ms: u64,
        poll: u32,
        cvchg_loaded: bool,
    ) -> Vec<TickEvent> {
        let mut ev = Vec::new();
        if let Some(b) = post_batt {
            self.batt = b;
            self.refresh_eff(cvchg_loaded);
        }
        self.session.timer_reset_count += 1;
        self.session.thermal.reset_window(self.batt.batt_temp, post_now_ms);
        let (v_high, post_ibus, eff_cap) = (self.v_high_ok(), self.ibat_ibus(), BusMa(self.effective_cap_ma()));
        let (series, ramp, eff) = (self.policy.cell_series, self.cfg.ramp_coarse_ma, self.eff);
        let (vbat, ibat, dis, onl, ct) = (
            CellMv(self.batt.vbat_mv),
            CellMa(self.batt.ibat_ma),
            self.batt.discharging,
            self.batt.wired_online,
            self.batt.charge_type,
        );
        if let Some(a) = self.active_mut() {
            a.saw_high_v = renego_ok;
            a.renegotiate_until_ms = if !renego_ok && onl == 1 && ct != 14 {
                post_now_ms.saturating_add(8000)
            } else {
                0
            };
            a.last_timer_reset_ms = post_now_ms;
            a.last_written = BusMa(-1);
            a.peak_tracker.reset();
            a.throttle_hits = 0;
            a.gauge.resync_baseline_sample(vbat, ibat, series, v_high, post_now_ms);
            a.pid.reset_after_timer_reset(&eff, vbat, post_now_ms);
            a.target = post_timer_reset_target(a.target, post_ibus, dis, ramp, eff_cap, a.ceiling);
        }
        let ramp_tag = if renego_ok && self.batt.wired_vbus_mv < 8000 { " (ramping)" } else { "" };
        Self::log(
            &mut ev,
            format!(
                "TIMER_RESET done pulse={:.3}s poll={}s renego={} count={} vbus={} ibat={} post_tgt={} type={}{}",
                pulse_ms as f64 / 1000.0, poll, u8::from(renego_ok), self.session.timer_reset_count,
                self.batt.wired_vbus_mv, self.batt.ibat_ma, self.target_ma(), ct, ramp_tag
            ),
        );
        self.csv(&mut ev, "TIMER_DONE");
        ev
    }

    // ========================================================================
    // Core Deterministic Tick Pipeline
    // ========================================================================

    pub fn step_tick(&mut self, obs: &TickObs) -> TickOutput {
        let mut ev = Vec::new();
        self.tick += 1;
        let tlog = self.tick <= 5 || self.tick % 10 == 0;
        let usb_str = match obs.usb_online {
            Some(true) => "1",
            Some(false) => "0",
            None => "NA",
        };
        if tlog {
            Self::log(&mut ev, format!("TICK {} phase=loop_enter online={}", self.tick, usb_str));
        }

        if let Some(early) = self.step_ingest(obs, tlog, &mut ev) {
            return early;
        }
        if self.batt.wired_online != 1 {
            return self.step_offline(obs, usb_str, ev);
        }
        if let Some(early) = self.step_failsafe(obs, &mut ev) {
            return early;
        }
        let tb = self.temp_bounds(obs.warm_stat.as_ref(), obs.svooc_stat.as_ref());
        if let Some(early) = self.step_holds(obs, tb, &mut ev) {
            return early;
        }
        if let Some(early) = self.step_engage_gates(obs, &mut ev) {
            return early;
        }
        self.step_active(obs, tb, ev)
    }

    fn step_ingest(&mut self, obs: &TickObs, tlog: bool, ev: &mut Vec<TickEvent>) -> Option<TickOutput> {
        let valid = obs.batt.as_ref().filter(|b| {
            is_valid_cell_vbat_mv(b.vbat_mv)
                && (-200..=800).contains(&b.batt_temp)
                && (0..=100).contains(&b.ui_soc)
                && (b.wired_online == 0 || b.wired_online == 1)
        });
        let Some(b) = valid else {
            self.fetch_fail += 1;
            Self::log(ev, format!("FETCH_FAIL x{}", self.fetch_fail));
            if self.fetch_fail >= 3 {
                return Some(self.exit_fatal(obs, ev, "FETCH_FAIL x3"));
            }
            return Some(self.finish_tick(obs, std::mem::take(ev), 2000, false));
        };
        self.fetch_fail = 0;
        self.batt = b.clone();
        if tlog {
            Self::log(
                ev,
                format!(
                    "TICK {} phase=fetched type={} temp={} soc={} ibat={} vbat={}",
                    self.tick, b.charge_type, b.batt_temp, b.ui_soc, b.ibat_ma, b.vbat_mv
                ),
            );
        }

        self.update_cap(ev, obs);
        self.refresh_eff(obs.cvchg_loaded);
        if self.write_fail {
            return Some(self.exit_fatal(obs, ev, "WRITE_FAIL"));
        }

        let now = obs.now_ms;
        let v_high = self.v_high_ok();
        let (series, vbat, ibat) = (self.policy.cell_series, CellMv(b.vbat_mv), CellMa(b.ibat_ma));
        let (has_gu, sup, rate, onl) = (
            self.caps.has_gauge_update,
            self.caps.supports_proto(b.charge_type),
            self.cfg.gauge_rate,
            b.wired_online == 1,
        );
        if let Some(a) = self.active_mut() {
            a.gauge.update_sample(vbat, ibat, series, v_high, now);
            if has_gu
                && onl
                && sup
                && a.gauge.slow_mode
                && (a.gauge.engage_ms == 0 || now.saturating_sub(a.gauge.engage_ms) >= 6000)
                && (a.gauge.rearm_ms == 0 || now.saturating_sub(a.gauge.rearm_ms) >= 15_000)
            {
                ev.push(TickEvent::RearmGauge(rate));
                a.gauge.rearm_ms = now;
                Self::log(
                    ev,
                    format!(
                        "GAUGE_REARM age={}ms dt={}ms slow=1 -> GAUGE_UPDATE={}",
                        now.saturating_sub(a.gauge.change_ms), a.gauge.dt_ms, rate
                    ),
                );
            }
        }

        if now.saturating_sub(self.ladder_health_ms) >= 60_000 {
            self.ladder_health_ms = now;
            if let Some(ref hs) = obs.health {
                Self::log(
                    ev,
                    format!(
                        "HEALTH tick hook_on={} full_on={} warm_on={} pdo_on={} sv_full={} sv_warm={} sv_init={} sh_inj={} plc={} type={} temp={} soc={} puc_stat=[{}] warm_stat=[{}] pdo_stat=[{}] svooc_stat=[{}]",
                        u8::from(hs.ladder_hook_on), u8::from(hs.full_hook_on), u8::from(hs.warm_hook_on),
                        u8::from(hs.pdo_hook_on), u8::from(hs.svooc_full_on), u8::from(hs.svooc_warm_on),
                        hs.svooc_init_cap_ma, u8::from(hs.shell_inject_on),
                        u8::from(matches!(self.phase, ChargePhase::Hold(HoldState::PlcBypass { .. }))),
                        b.charge_type, b.batt_temp, b.ui_soc,
                        hs.puc_stat.as_deref().unwrap_or(""),
                        hs.warm_stat_raw.as_deref().unwrap_or(""),
                        hs.pdo_stat.as_deref().unwrap_or(""),
                        hs.svooc_stat_raw.as_deref().unwrap_or("")
                    ),
                );
                if let Some(ref ps) = hs.puc_stat {
                    ev.extend(self.apply_ladder_health(ps, hs.ladder_hook_on));
                }
            }
        }
        None
    }

    fn exit_fatal(&mut self, obs: &TickObs, ev: &mut Vec<TickEvent>, reason: &str) -> TickOutput {
        if self.is_failsafe_latched() && obs.usb_online == Some(true) {
            Self::log(ev, format!("{} (failsafe_latched=1 online=1) -> release keep_chg_disable & exit", reason));
            self.preserve_chg_disable = true;
            self.enter_phase(ChargePhase::Hold(HoldState::FailsafeLatch { calm_since_ms: 0 }), false);
        } else {
            Self::log(ev, format!("{} -> release all & exit", reason));
            self.enter_phase(ChargePhase::Idle, false);
        }
        let mut hw =
            self.desired_hw(obs.warm_stat.as_ref(), obs.svooc_stat.as_ref(), obs.cvchg_loaded, false);
        hw.hooks.svooc_init_cap_ma = 0;
        TickOutput {
            hw,
            events: std::mem::take(ev),
            sleep_ms: 0,
            exit_code: Some(1),
        }
    }

    fn step_offline(&mut self, obs: &TickObs, usb_str: &str, mut ev: Vec<TickEvent>) -> TickOutput {
        if obs.usb_online != Some(true) {
            self.clean_unplug_exit = true;
            if self.is_engaged() || self.is_adsp_assist() {
                self.enter_phase(ChargePhase::Idle, false);
            }
            Self::log(&mut ev, format!("unplugged (usb_online={}), exit", usb_str));
            return TickOutput {
                hw: self.desired_hw(obs.warm_stat.as_ref(), obs.svooc_stat.as_ref(), obs.cvchg_loaded, false),
                events: ev,
                sleep_ms: 0,
                exit_code: Some(0),
            };
        }
        if self.is_failsafe_latched() {
            self.csv(&mut ev, "FAILSAFE_HOLD");
            return self.finish_tick(obs, ev, 1000, false);
        }
        if obs.plc_on {
            if !matches!(self.phase, ChargePhase::Hold(HoldState::PlcBypass { .. })) {
                Self::log(
                    &mut ev,
                    format!(
                        "PLC_BYPASS_HOLD status={} online=0 type={} -> release to stock",
                        if obs.plc_status.is_empty() { "NA" } else { &obs.plc_status },
                        self.batt.charge_type
                    ),
                );
                self.csv(&mut ev, "PLC_BYPASS");
                self.enter_phase(ChargePhase::Hold(HoldState::PlcBypass { clear_hits: 0, timeout_hits: 0 }), false);
            }
            return self.finish_tick(obs, ev, 2000, false);
        }
        if self.is_engaged() || self.is_adsp_assist() {
            self.enter_phase(ChargePhase::Idle, false);
            self.session.proto_lost_hits += 1;
            Self::log(
                &mut ev,
                format!(
                    "PROTO_LOST type={} vbat={} ibat={} usb_online=1 hits={} -> wait re-negotiate (not exit)",
                    self.batt.charge_type, self.batt.vbat_mv, self.batt.ibat_ma, self.session.proto_lost_hits
                ),
            );
            self.csv(&mut ev, "PROTO_LOST");
        }
        self.finish_tick(obs, ev, 2000, false)
    }

    fn step_failsafe(&mut self, obs: &TickObs, ev: &mut Vec<TickEvent>) -> Option<TickOutput> {
        let now = obs.now_ms;
        if let ChargePhase::Hold(HoldState::FailsafeLatch { mut calm_since_ms }) = self.phase {
            let calm_vbat_max = (self.cfg.warn_zone - FAILSAFE_CALM_RECOVER_MARGIN_MV)
                .max(self.cfg.failsafe_recover_mv);
            let calm_ok = (self.batt.discharging || self.batt.ibat_ma <= FAILSAFE_CALM_MAX_IBAT_MA)
                && self.batt.vbat_mv <= calm_vbat_max;
            let calm_ready = if calm_ok {
                if calm_since_ms == 0 {
                    calm_since_ms = now;
                    false
                } else {
                    now.saturating_sub(calm_since_ms) >= FAILSAFE_CALM_RECOVER_MS
                }
            } else {
                calm_since_ms = 0;
                false
            };
            self.phase = ChargePhase::Hold(HoldState::FailsafeLatch { calm_since_ms });

            if self.batt.vbat_mv < self.cfg.failsafe_recover_mv || calm_ready {
                let breaker = self.session.failsafe_trip_count >= FAILSAFE_MAX_TRIPS;
                let recover_tag = if self.batt.vbat_mv < self.cfg.failsafe_recover_mv {
                    "low_vbat"
                } else {
                    "calm_ocv"
                };
                Self::log(
                    ev,
                    format!(
                        "FAILSAFE recover ({}) vbat={} ibat={} trip={}/{} next_cap={}mA -> {}",
                        recover_tag,
                        self.batt.vbat_mv,
                        self.batt.ibat_ma,
                        self.session.failsafe_trip_count,
                        FAILSAFE_MAX_TRIPS,
                        self.session.ovp_cap_ma.map_or(0, |c| c.0),
                        if breaker { "handover to stock (breaker)" } else { "release & re-engage with derated cap" }
                    ),
                );
                self.csv(ev, "FAILSAFE_RECOVER");
                if breaker {
                    Self::log(
                        ev,
                        format!(
                            "FAILSAFE_BREAKER trips={} >= {} -> stock handover until unplug",
                            self.session.failsafe_trip_count, FAILSAFE_MAX_TRIPS
                        ),
                    );
                    self.csv(ev, "FAILSAFE_BREAKER");
                    self.enter_phase(ChargePhase::Hold(HoldState::FailsafeBreaker), false);
                } else {
                    self.enter_phase(ChargePhase::Idle, false);
                }
                return Some(self.finish_tick(obs, std::mem::take(ev), 2000, false));
            }
            self.csv(ev, "FAILSAFE_HOLD");
            return Some(self.finish_tick(obs, std::mem::take(ev), 1000, false));
        }

        if self.batt.vbat_mv < self.cfg.failsafe {
            if let Some(a) = self.active_mut() {
                a.failsafe_hits = 0;
                a.failsafe_since_ms = 0;
                a.failsafe_last_hit_ms = 0;
                a.failsafe_trip_ibus = 0;
            }
            return None;
        }

        let (ibus, eff_cap) = (self.ibat_ibus().0, self.effective_cap_ma());
        let (fs_mv, hold_ticks, floor, soc_cv, g_rate) = (
            self.cfg.failsafe,
            self.cfg.failsafe_hold_ticks,
            self.cfg.derate_floor_ma,
            self.cfg.soc_cv_only,
            self.cfg.gauge_rate,
        );
        let (dis, vbat, soc) = (self.batt.discharging, self.batt.vbat_mv, self.batt.ui_soc);

        let a = self.active_mut()?;
        if a.failsafe_hits == 0 {
            a.failsafe_trip_ibus = if !dis && ibus > 0 { ibus } else { a.target.0 };
        }
        let mut new_tgt = a.proto.failsafe_cut_target(
            a.target.0,
            ibus,
            dis,
            floor,
            a.failsafe_hits == 0 || a.gauge.fresh,
        );
        if eff_cap > 0 {
            new_tgt = new_tgt.min(eff_cap);
        }
        a.target = BusMa(new_tgt);
        let perm_cv = a.cv_stage.is_cv_only() && soc >= soc_cv;
        a.cv_stage = CvStage::CvOnly { unlock_hits: 0 };
        let locked_now = a.pid.latch_hard_red_soft_cap(a.target, perm_cv, now);
        let (soft_cap, episodes) = (a.pid.ratchet.cap.map_or(new_tgt, |c| c.0), a.pid.ratchet.episodes);

        let fs_instant = (fs_mv + 25).min(4610);
        let mut counted = false;
        if vbat >= fs_instant {
            a.failsafe_hits = hold_ticks;
            if a.failsafe_since_ms == 0 {
                a.failsafe_since_ms = now;
            }
            a.failsafe_last_hit_ms = now;
            counted = true;
        } else if a.failsafe_hits == 0 {
            a.failsafe_hits = 1;
            a.failsafe_since_ms = now;
            a.failsafe_last_hit_ms = now;
            counted = true;
        } else {
            let step_ms = now.saturating_sub(a.failsafe_last_hit_ms);
            let elapsed = now.saturating_sub(a.failsafe_since_ms);
            if (a.gauge.fresh && step_ms >= 500) || (step_ms >= (g_rate as u64).max(800) && elapsed >= 1500) {
                a.failsafe_hits += 1;
                a.failsafe_last_hit_ms = now;
                counted = true;
            }
        }
        let (hits, fresh, trip_ibus) = (a.failsafe_hits, a.gauge.fresh, a.failsafe_trip_ibus);

        if locked_now {
            Self::log(ev, format!("SOFT_CAP_LOCKED cap={}mA episodes={} (via FAILSAFE) -> hold platform", soft_cap, episodes));
            self.csv(ev, "SOFT_CAP_LOCK");
        }
        if counted {
            Self::log(ev, format!("FAILSAFE vbat={} hits={}/{} fresh={} target={}", vbat, hits, hold_ticks, u8::from(fresh), new_tgt));
            self.csv(ev, "FAILSAFE");
        }
        if hits >= hold_ticks {
            self.session.failsafe_trip_count = self.session.failsafe_trip_count.saturating_add(1);
            let next_cap = compute_failsafe_derate_cap(trip_ibus, new_tgt, floor, self.cap_current, self.session.ovp_cap_ma);
            self.session.ovp_cap_ma = Some(next_cap);
            self.session.ovp_backoff_mv = FAILSAFE_RECOVER_SETPOINT_BACKOFF_MV;
            self.session.conservative_cell = true;
            self.enter_phase(ChargePhase::Hold(HoldState::FailsafeLatch { calm_since_ms: 0 }), false);
            Self::log(
                ev,
                format!(
                    "FAILSAFE latch {} >= {} (trip={}/{} next_cap={}mA backoff=-{}mV) -> CHG_DISABLE (control forces released, CHG_DISABLE kept)",
                    hits, hold_ticks, self.session.failsafe_trip_count, FAILSAFE_MAX_TRIPS, next_cap.0, self.session.ovp_backoff_mv
                ),
            );
            return Some(self.finish_tick(obs, std::mem::take(ev), 500, false));
        }
        Some(self.finish_tick(obs, std::mem::take(ev), 500, true))
    }

    fn step_holds(&mut self, obs: &TickObs, tb: TempBounds, ev: &mut Vec<TickEvent>) -> Option<TickOutput> {
        let temp = self.batt.batt_temp;

        // 1. High-temp hold (>= engage_max -> resume <= engage_resume)
        if temp >= tb.engage_max.0 {
            let in_ht = self.is_high_temp_hold();
            if let Some(a) = self.active() {
                Self::log(ev, format!("HIGH_TEMP_RELEASE temp={} >= {} (proto={}) -> stock", temp, tb.engage_max.0, a.proto.chgtype()));
                self.csv(ev, "HIGH_TEMP_RELEASE");
            } else if self.is_adsp_assist() {
                Self::log(ev, format!("HIGH_TEMP_RELEASE temp={} >= {} (adsp_vooc_assist) -> stock", temp, tb.engage_max.0));
                self.csv(ev, "HIGH_TEMP_RELEASE");
            }
            if !in_ht || !obs.ht_hold_exists {
                if !self.is_engaged() {
                    let tag = if in_ht { " (re-hold)" } else { "" };
                    Self::log(ev, format!("HIGH_TEMP_HOLD temp={} >= {} -> wait <= {}{}", temp, tb.engage_max.0, tb.engage_resume.0, tag));
                    self.csv(ev, "HIGH_TEMP_HOLD");
                }
                self.enter_phase(ChargePhase::Hold(HoldState::HighTemp), false);
            }
            return Some(self.finish_tick(obs, std::mem::take(ev), 5000, false));
        } else if self.is_high_temp_hold() {
            if temp <= tb.engage_resume.0 {
                self.phase = ChargePhase::Idle;
                Self::log(
                    ev,
                    format!(
                        "HIGH_TEMP_RESUME temp={} <= {} ufcs={} vooc={} pps={}",
                        temp, tb.engage_resume.0, self.cfg.ufcs_enable, self.cfg.vooc_enable, self.cfg.pps_enable
                    ),
                );
            } else {
                return Some(self.finish_tick(obs, std::mem::take(ev), 5000, false));
            }
        }

        // 2. Low-temp hold (< 15.0C -> resume >= 17.0C)
        if temp < LOW_TEMP_HOLD_01C {
            let in_lt = matches!(self.phase, ChargePhase::Hold(HoldState::LowTemp));
            if let Some(a) = self.active() {
                Self::log(ev, format!("LOW_TEMP_RELEASE temp={} < {} (proto={}) -> stock", temp, LOW_TEMP_HOLD_01C, a.proto.chgtype()));
                self.csv(ev, "LOW_TEMP_RELEASE");
            }
            if !in_lt {
                if !self.is_engaged() {
                    Self::log(ev, format!("LOW_TEMP_HOLD temp={} < {} -> wait >= {}", temp, LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C));
                    self.csv(ev, "LOW_TEMP_HOLD");
                }
                self.enter_phase(ChargePhase::Hold(HoldState::LowTemp), false);
            }
            return Some(self.finish_tick(obs, std::mem::take(ev), 5000, false));
        } else if matches!(self.phase, ChargePhase::Hold(HoldState::LowTemp)) {
            if temp >= LOW_TEMP_RESUME_01C {
                self.phase = ChargePhase::Idle;
                Self::log(ev, format!("LOW_TEMP_RESUME temp={} >= {} -> re-allow engage", temp, LOW_TEMP_RESUME_01C));
                self.csv(ev, "LOW_TEMP_RESUME");
            } else {
                return Some(self.finish_tick(obs, std::mem::take(ev), 5000, false));
            }
        }

        // 3. ColorOS PLC bypass hold & debounced resume
        if obs.plc_on {
            if !matches!(self.phase, ChargePhase::Hold(HoldState::PlcBypass { .. })) {
                Self::log(
                    ev,
                    format!(
                        "PLC_BYPASS_HOLD status={} type={} soc={} temp={} vbat={} -> release to stock",
                        if obs.plc_status.is_empty() { "NA" } else { &obs.plc_status },
                        self.batt.charge_type, self.batt.ui_soc, temp, self.batt.vbat_mv
                    ),
                );
                self.csv(ev, "PLC_BYPASS");
                self.enter_phase(ChargePhase::Hold(HoldState::PlcBypass { clear_hits: 0, timeout_hits: 0 }), false);
            } else if let ChargePhase::Hold(HoldState::PlcBypass { clear_hits, timeout_hits }) = &mut self.phase {
                *clear_hits = 0;
                *timeout_hits = 0;
            }
            return Some(self.finish_tick(obs, std::mem::take(ev), 2000, false));
        } else if let ChargePhase::Hold(HoldState::PlcBypass { clear_hits, timeout_hits }) = &mut self.phase {
            let (ready, msg) = if obs.plc_status == "5" {
                *clear_hits = 0;
                *timeout_hits = timeout_hits.saturating_add(1);
                (*timeout_hits >= 4, "PLC_BYPASS_RESUME status=5(timeout_expired) -> re-allow engage".to_string())
            } else {
                *timeout_hits = 0;
                *clear_hits = clear_hits.saturating_add(1);
                (
                    *clear_hits >= 2,
                    format!("PLC_BYPASS_RESUME status={} -> re-allow engage", if obs.plc_status.is_empty() { "NA" } else { &obs.plc_status }),
                )
            };
            if !ready {
                return Some(self.finish_tick(obs, std::mem::take(ev), 2000, false));
            }
            self.phase = ChargePhase::Idle;
            Self::log(ev, msg);
            self.csv(ev, "PLC_RESUME");
        }
        None
    }

    fn step_engage_gates(
        &mut self,
        obs: &TickObs,
        ev: &mut Vec<TickEvent>,
    ) -> Option<TickOutput> {
        let now = obs.now_ms;

        // DoneFull auto-resume
        if matches!(self.phase, ChargePhase::Hold(HoldState::DoneFull)) {
            let res_soc = self.cfg.term_soc - 5;
            if self.batt.ui_soc < res_soc {
                self.phase = ChargePhase::Idle;
                Self::log(ev, format!("DONE_FULL_RESUME soc={} < {} (TERM_SOC={}) -> re-allow engage", self.batt.ui_soc, res_soc, self.cfg.term_soc));
            } else {
                return Some(self.finish_tick(obs, std::mem::take(ev), 5000, false));
            }
        }

        // Post-TIMER_RESET renegotiation grace window
        let renego_ready = FastProto::from_chgtype(self.batt.charge_type).is_some_and(|p| {
            self.proto_eligible(p, obs.cvchg_loaded, obs.svooc_stat.as_ref()) && self.cap_valid
        });
        if let ChargePhase::Active(a) = &mut self.phase {
            if a.renegotiate_until_ms != 0 {
                if now >= a.renegotiate_until_ms || self.batt.charge_type == FastProto::Svooc.chgtype() {
                    a.renegotiate_until_ms = 0;
                } else if !renego_ready {
                    return Some(self.finish_tick(obs, std::mem::take(ev), 1000, false));
                }
            }
        }

        // Direct protocol switch (drops old ActiveSession automatically)
        if self.last_chgtype == 0 {
            self.last_chgtype = self.batt.charge_type;
        } else if self.batt.charge_type != self.last_chgtype {
            let (prev, next) = (self.last_chgtype, self.batt.charge_type);
            Self::log(ev, format!("PROTO_SWITCH {} -> {}; old CURR cleared & protocol state reset", prev, next));
            self.last_chgtype = next;
            self.session.ovp_cap_ma = None;
            self.session.ovp_backoff_mv = 0;
            self.session.conservative_cell = false;
            if self.is_engaged() {
                if let Some(np) = FastProto::from_chgtype(next).filter(|&p| {
                    self.proto_eligible(p, obs.cvchg_loaded, obs.svooc_stat.as_ref())
                        && self.cap_valid
                }) {
                    let ks_limit = Self::effective_kernel_safety(np, obs);
                    let mut fresh = ActiveSession::new(np, now);
                    fresh.gauge.resync_baseline_sample(
                        CellMv(self.batt.vbat_mv), CellMa(self.batt.ibat_ma), self.policy.cell_series, self.v_high_ok(), now,
                    );
                    self.phase = ChargePhase::Active(Box::new(fresh));
                    self.refresh_eff(obs.cvchg_loaded);
                    let (tgt, ceil) = self.compute_initial_target(np, CvStage::Ramp, now, ks_limit);
                    if let Some(a) = self.active_mut() {
                        a.target = tgt;
                        a.ceiling = ceil;
                    }
                }
            }
        }

        // drop_count recovery / 5-min decay
        if self.session.drop_count > 0 {
            if self.session.drop_temp_ref - self.batt.batt_temp >= 30 || self.batt.ui_soc - self.session.drop_soc_ref >= 10 {
                Self::log(
                    ev,
                    format!(
                        "DROP_RECOVERY reset drop_count={}->0 (temp {}->{}, soc {}->{})",
                        self.session.drop_count, self.session.drop_temp_ref, self.batt.batt_temp, self.session.drop_soc_ref, self.batt.ui_soc
                    ),
                );
                self.session.drop_count = 0;
                self.session.drop_soc_ref = self.batt.ui_soc;
                self.session.drop_temp_ref = self.batt.batt_temp;
                self.session.last_drop_ms = now;
                if matches!(self.phase, ChargePhase::Hold(HoldState::DropLatched)) {
                    self.phase = ChargePhase::Idle;
                }
            } else if now.saturating_sub(self.session.last_drop_ms) >= 300_000 {
                self.session.drop_count -= 1;
                self.session.last_drop_ms = now;
                if matches!(self.phase, ChargePhase::Hold(HoldState::DropLatched))
                    && self.session.drop_count < self.cfg.max_reengage
                {
                    self.phase = ChargePhase::Idle;
                }
                Self::log(ev, format!("DROP_DECAY drop_count={} (no drop for 5min)", self.session.drop_count));
            }
        } else {
            self.session.drop_soc_ref = self.batt.ui_soc;
            self.session.drop_temp_ref = self.batt.batt_temp;
        }

        // Supported protocol & cap validity filters
        let proto = FastProto::from_chgtype(self.batt.charge_type)
            .filter(|&p| self.proto_eligible(p, obs.cvchg_loaded, obs.svooc_stat.as_ref()));
        let Some(proto) = proto else {
            if self.batt.charge_type == FastProto::Svooc.chgtype()
                && self.cfg.vooc_enable == 1
                && self.cfg.svooc_cv_enable == 1
                && self.caps.supports_adsp_vooc_assist()
            {
                return Some(self.step_adsp_vooc_assist(obs, std::mem::take(ev)));
            }
            if self.is_engaged() || self.is_adsp_assist() {
                Self::log(ev, format!("unsupported protocol type={} -> release", self.batt.charge_type));
                self.enter_phase(ChargePhase::Idle, false);
            }
            return Some(self.finish_tick(obs, std::mem::take(ev), 5000, false));
        };
        if self.is_adsp_assist() {
            self.enter_phase(ChargePhase::Idle, false);
        }
        if !self.cap_valid {
            if self.is_engaged() {
                Self::log(ev, "cap invalid -> release".to_string());
                self.enter_phase(ChargePhase::Idle, false);
            }
            return Some(self.finish_tick(obs, std::mem::take(ev), 1000, false));
        }

        if self.is_engaged() {
            return None;
        }

        // Pre-engage session circuit-breaker / high-VBUS / drop-limit gates
        if self.session.failsafe_trip_count >= FAILSAFE_MAX_TRIPS {
            if !matches!(self.phase, ChargePhase::Hold(HoldState::FailsafeBreaker)) {
                Self::log(ev, format!("FAILSAFE_BREAKER trips={} >= {} -> stock handover until unplug", self.session.failsafe_trip_count, FAILSAFE_MAX_TRIPS));
                self.csv(ev, "FAILSAFE_BREAKER");
                self.phase = ChargePhase::Hold(HoldState::FailsafeBreaker);
            }
            return Some(self.finish_tick(obs, std::mem::take(ev), 5000, false));
        }
        if !self.v_high_ok() {
            return Some(self.finish_tick(obs, std::mem::take(ev), 2000, false));
        }
        if self.session.drop_count > 0 && self.session.drop_count >= self.cfg.max_reengage {
            if !matches!(self.phase, ChargePhase::Hold(HoldState::DropLatched)) {
                Self::log(ev, format!("drop limit reached {} >= {}, no engage", self.session.drop_count, self.cfg.max_reengage));
                self.phase = ChargePhase::Hold(HoldState::DropLatched);
            }
            return Some(self.finish_tick(obs, std::mem::take(ev), 5000, false));
        }

        // ENGAGE transition
        let mut active = ActiveSession::new(proto, now);
        if self.session.conservative_cell {
            active.pid.dcir.high_r_mode = true;
        }
        active.gauge.resync_baseline_sample(
            CellMv(self.batt.vbat_mv), CellMa(self.batt.ibat_ma), self.policy.cell_series, self.v_high_ok(), now,
        );
        active.gauge.seen_fresh = !should_conservative_engage(
            &self.eff, self.batt.vbat_mv, self.batt.ibat_ma, self.batt.ui_soc, self.batt.discharging,
        );
        self.phase = ChargePhase::Active(Box::new(active));

        self.update_cv_stage(ev, true);
        let cv_stage = self.active().map_or(CvStage::Ramp, |a| a.cv_stage);
        let ks_limit = Self::effective_kernel_safety(proto, obs);
        let (init_tgt, init_ceil) = self.compute_initial_target(proto, cv_stage, now, ks_limit);
        let eff_cap = self.effective_cap_ma();
        if let Some(a) = self.active_mut() {
            a.target = init_tgt;
            a.ceiling = init_ceil;
        }

        if self.session.dropped_to_5v {
            self.session.dropped_to_5v = false;
            self.session.thermal.reset_window(self.batt.batt_temp, now);
            Self::log(
                ev,
                format!(
                    "RE-ENGAGE drop={} max={} type={} soc={} vbat={} ith={} target={}",
                    self.session.drop_count, self.cfg.max_reengage, proto.chgtype(),
                    self.batt.ui_soc, self.batt.vbat_mv, self.session.thermal.ith_cur, init_tgt.0
                ),
            );
            self.csv(ev, "REENGAGE");
        } else {
            Self::log(
                ev,
                format!(
                    "ENGAGE type={} soc={} vbat={} ibat={} cap={} sp={} cv={} target={}{}",
                    proto.chgtype(), self.batt.ui_soc, self.batt.vbat_mv, self.batt.ibat_ma,
                    eff_cap, self.eff.setpoint, u8::from(cv_stage.is_cv_only()), init_tgt.0,
                    if self.session.ovp_cap_ma.is_some() { " (ovp_derated)" } else { "" }
                ),
            );
        }
        None
    }

    fn step_active(&mut self, obs: &TickObs, tb: TempBounds, mut ev: Vec<TickEvent>) -> TickOutput {
        let now = obs.now_ms;
        let v_high = self.v_high_ok();
        let ibat_ibus = self.ibat_ibus();
        let eff_cap = self.effective_cap_ma();

        let kernel_safety = {
            let a = self.active_mut().expect("active");
            for line in a.safety_shadow.observe(a.proto.chgtype(), &obs.kernel_safety, a.target) {
                Self::log(&mut ev, line);
            }
            Self::effective_kernel_safety(a.proto, obs)
        };

        self.update_cv_stage(&mut ev, false);

        // Active housekeeping & UFCS Timer Reset check
        let (proto, cv_only, target_now, tr_reason) = {
            let ChargePhase::Active(a) = &mut self.phase else { unreachable!() };
            if self.batt.vbat_mv >= self.eff.warn {
                a.pid.seen_warn_vbat = true;
            }
            if a.cv_stage.is_cv_only() && self.batt.ibat_ma <= 10 {
                a.zero_ibat_hits += 1;
                if a.zero_ibat_hits >= 10 {
                    Self::log(&mut ev, format!("CV_ZERO ibat={} vbat={} target={}", self.batt.ibat_ma, self.batt.vbat_mv, a.target.0));
                    a.zero_ibat_hits = 0;
                }
            } else {
                a.zero_ibat_hits = 0;
            }
            if a.proto == FastProto::Ufcs && !self.batt.discharging && v_high {
                a.peak_tracker.observe(ibat_ibus, now);
            }
            let mut tr = None;
            let tr_ok = self.cfg.timer_reset_enable == 1
                && a.proto == FastProto::Ufcs
                && !a.cv_stage.is_cv_only()
                && !self.batt.discharging
                && v_high
                && self.batt.vbat_mv <= self.eff.setpoint - self.cfg.timer_reset_vbat_margin
                && self.batt.ui_soc < self.cfg.timer_reset_soc
                && self.session.timer_reset_count < self.cfg.timer_reset_max
                && self.batt.batt_temp < tb.engage_max.0 - 20
                && (self.session.thermal.drop_ms == 0 || now.saturating_sub(self.session.thermal.drop_ms) >= 30_000);
            if tr_ok {
                let elapsed = now.saturating_sub(a.last_timer_reset_ms);
                let min_ms = ((self.cfg.timer_reset_interval as u64) * 850).max(30_000);
                if elapsed >= 10_800_000 {
                    tr = Some("timeout180m");
                } else if elapsed >= min_ms
                    && eval_timer_reset_throttle(BusMa(eff_cap), a.target, a.ceiling, a.peak_tracker.peak_ibus, ibat_ibus)
                {
                    a.throttle_hits += 1;
                    if a.throttle_hits >= 3 {
                        tr = Some("adapter_throttle");
                    }
                } else {
                    a.throttle_hits = 0;
                }
            } else {
                a.throttle_hits = 0;
            }
            if v_high {
                a.saw_high_v = true;
            }
            (a.proto, a.cv_stage.is_cv_only(), a.target, tr)
        };
        if let Some(reason) = tr_reason {
            ev.push(TickEvent::TimerReset(reason));
            return self.finish_tick(obs, ev, 0, false);
        }

        // Thermal ceiling, read-only T_FG soft-derate guard & HARD_RED check
        let ceiling = self.run_thermal(now);
        let was_tfg = self.session.tfg_guard.active;
        let tfg_protect = self.session.tfg_guard.step(
            obs.tfg_stat,
            BusMa(eff_cap),
            BusMa(self.cfg.derate_floor_ma),
            now,
        );
        if !was_tfg && self.session.tfg_guard.active {
            Self::log(
                &mut ev,
                format!(
                    "TFG_PROTECT on tfg={} pred={} ceil={}mA (OEM TFG_VOTER 80.0C intact)",
                    self.session.tfg_guard.last_temp,
                    self.session.tfg_guard.pred_temp,
                    tfg_protect.map_or(eff_cap, |c| c.0)
                ),
            );
            self.csv(&mut ev, "TFG_PROTECT");
        } else if was_tfg && !self.session.tfg_guard.active {
            Self::log(
                &mut ev,
                format!(
                    "TFG_PROTECT cleared tfg={}",
                    self.session.tfg_guard.last_temp
                ),
            );
        }
        let eff_thermal_ceil = match tfg_protect {
            Some(tc) => BusMa(ceiling.0.min(tc.0)),
            None => ceiling,
        };
        if let Some(a) = self.active_mut() {
            a.ceiling = eff_thermal_ceil;
        }
        if self.batt.vbat_mv >= self.eff.hard_red {
            return self.step_overvolt(obs, ev, ibat_ibus, kernel_safety, tfg_protect, true);
        }
        if let ChargePhase::Active(a) = &mut self.phase {
            if a.pid.freeze_raise && self.batt.vbat_mv < self.eff.warn {
                a.pid.freeze_raise = false;
                Self::log(&mut ev, format!("unfreeze raise, vbat={}", self.batt.vbat_mv));
            }
        }

        // Debounced BUS_DROP (>= 3500ms at 5V)
        let drop_now = {
            let ChargePhase::Active(a) = &mut self.phase else { unreachable!() };
            if a.renegotiate_until_ms == 0 || now >= a.renegotiate_until_ms {
                a.renegotiate_until_ms = 0;
                let check = (!cv_only && target_now.0 > 1200) || (cv_only && target_now.0 > 2000);
                if check && proto.is_bus_drop_vbus(self.batt.wired_vbus_mv, a.saw_high_v) {
                    if a.drop_lo_since_ms == 0 {
                        a.drop_lo_since_ms = now;
                        false
                    } else {
                        now.saturating_sub(a.drop_lo_since_ms) >= 3500
                    }
                } else {
                    a.drop_lo_since_ms = 0;
                    false
                }
            } else {
                a.drop_lo_since_ms = 0;
                if a.gate_log_ms == 0 || now.saturating_sub(a.gate_log_ms) >= 60_000 {
                    a.gate_log_ms = now;
                    Self::log(&mut ev, format!("DROP_GATE closed now={} until={} vbus={}", now, a.renegotiate_until_ms, self.batt.wired_vbus_mv));
                }
                false
            }
        };
        if drop_now && !self.session.dropped_to_5v {
            if let Some(a) = self.active() {
                if a.pid.ratchet.episodes > 0 {
                    if let Some(sc) = a.pid.ratchet.cap {
                        self.session.ovp_cap_ma = Some(
                            self.session
                                .ovp_cap_ma
                                .map_or(sc, |prev| BusMa(prev.0.min(sc.0))),
                        );
                    }
                }
            }
            self.session.drop_count += 1;
            self.session.last_drop_ms = now;
            self.session.drop_soc_ref = self.batt.ui_soc;
            self.session.drop_temp_ref = self.batt.batt_temp;
            Self::log(
                &mut ev,
                format!(
                    "BUS_DROP high->5V at type={} soc={} temp={} vbus={} count={} -> RELEASE_ALL(keep_thermal)",
                    proto.chgtype(), self.batt.ui_soc, self.batt.batt_temp, self.batt.wired_vbus_mv, self.session.drop_count
                ),
            );
            self.csv(&mut ev, "BUS_DROP");
            self.enter_phase(ChargePhase::Idle, true);
            return self.finish_tick(obs, ev, 2000, false);
        }

        // Full-charge termination
        let term = {
            let ChargePhase::Active(a) = &mut self.phase else { unreachable!() };
            a.full_term.step(
                &self.cfg,
                &self.eff,
                FullTermSample {
                    cv_only,
                    ui_soc: self.batt.ui_soc,
                    discharging: self.batt.discharging,
                    vbat: CellMv(self.batt.vbat_mv),
                    ibat_ibus,
                    now_ms: now,
                },
            )
        };
        match term {
            FullTermOutcome::Primary => {
                Self::log(&mut ev, format!("TERMINATE soc={} ibat={} ibat_ibus={} term_curr={} -> release to stock", self.batt.ui_soc, self.batt.ibat_ma, ibat_ibus.0, self.cfg.term_curr));
                self.enter_phase(ChargePhase::Hold(HoldState::DoneFull), false);
                return self.finish_tick(obs, ev, 0, false);
            }
            FullTermOutcome::TailFallback { duration_ms } => {
                Self::log(&mut ev, format!("TERMINATE_TAIL soc={} vbat={} ibat_ibus={} dur={}ms -> gentle handover to stock buck", self.batt.ui_soc, self.batt.vbat_mv, ibat_ibus.0, duration_ms));
                self.enter_phase(ChargePhase::Hold(HoldState::DoneFull), false);
                return self.finish_tick(obs, ev, 0, false);
            }
            FullTermOutcome::None => {}
        }

        // Pre-clamp `a.target` against Stage B upper bounds before `EMERG` / Stage A so overvolt
        // cutback and PID step start from the active safety/thermal ceiling rather than a stale peak.
        let mut bound = ceiling;
        let mut bound_voter = VoteSource::Thermal;
        if let Some(tc) = tfg_protect.filter(|tc| tc.0 <= bound.0) {
            bound = tc;
            bound_voter = VoteSource::TfgProtect;
        }
        if let Some(ks) = kernel_safety.filter(|ks| ks.0 <= bound.0) {
            bound = ks;
            bound_voter = VoteSource::KernelSafety;
        }
        if self.active().expect("active").target.0 > bound.0 {
            if let Some(a) = self.active_mut() {
                a.target = bound;
            }
            self.note_win_voter(&mut ev, bound_voter, bound, true);
            if bound_voter == VoteSource::Thermal {
                Self::log(
                    &mut ev,
                    format!(
                        "THERMAL t={} pred={} tgt={} ith={} ceiling={} target={}",
                        self.batt.batt_temp, self.session.thermal.pred, self.cfg.thermal_target,
                        self.session.thermal.ith_cur, ceiling.0, bound.0
                    ),
                );
            }
        }

        // EMERG over-volt_max step-down
        let dt_ms = {
            let a = self.active_mut().expect("active");
            let dt = now.saturating_sub(a.pid.last_ms).max(1) as i64;
            a.pid.last_ms = now;
            dt
        };
        if self.batt.vbat_mv > self.eff.volt_max {
            return self.step_overvolt(obs, ev, ibat_ibus, kernel_safety, tfg_protect, false);
        }

        // Universal hardware-trip collapse detector (11V open-circuit spike + collapse or
        // direct high-VBUS/high-load 0V collapse) -> immediate 85% derate via SoftRatchet.
        let hw_trip_ev = {
            let ChargePhase::Active(a) = &mut self.phase else { unreachable!() };
            if a.renegotiate_until_ms == 0 {
                a.pid.hw_trip.observe(
                    &self.eff,
                    self.batt.wired_vbus_mv,
                    self.batt.vbat_mv,
                    ibat_ibus,
                    self.batt.discharging,
                    v_high,
                    a.saw_high_v,
                    now,
                )
            } else {
                None
            }
        };
        if let Some(trip) = hw_trip_ev {
            let (target_cur, last_wr) = {
                let a = self.active().expect("active");
                (a.target, a.last_written)
            };
            let base = if target_cur.0 > 0 {
                trip.pre_ibus.0.min(target_cur.0)
            } else {
                trip.pre_ibus.0
            };
            let floor = self.cfg.derate_floor_ma.clamp(300, eff_cap.max(300));
            let min_keep = floor.max(500).min(eff_cap.max(300));
            let raw_cut = (base * HW_TRIP_DERATE_PCT / 100).max(min_keep);
            let cand = StageACandidate {
                kind: CandidateKind::OverVoltCut,
                target: BusMa(raw_cut.max(300)),
                adjust: -1,
                wants_write: true,
                force_write: true,
            };
            let dec = TwoStageArbiter::arbitrate(
                cand,
                StageBVotes {
                    cap: Some(BusMa(eff_cap.max(300))),
                    tfg_protect,
                    thermal: Some(BusMa(ceiling.0.max(300))),
                    pps_env: None,
                    kernel_safety,
                },
                last_wr,
            );
            let new_tgt = if dec.win_voter == VoteSource::KernelSafety {
                BusMa(dec.target.0.max(0))
            } else {
                BusMa(dec.target.0.max(300).min(eff_cap.max(300)))
            };
            let perm_cv = cv_only && self.batt.ui_soc >= self.cfg.soc_cv_only;
            let (locked_now, episodes, locked, soft_cap) = {
                let a = self.active_mut().expect("active");
                a.target = new_tgt;
                a.pid.ir_drop_hold = true;
                a.pid.seen_warn_vbat = true;
                let l = a.pid.latch_hard_red_soft_cap(new_tgt, perm_cv, now);
                (
                    l,
                    a.pid.ratchet.episodes,
                    a.pid.ratchet.locked,
                    a.pid.ratchet.cap.map_or(new_tgt.0, |c| c.0),
                )
            };
            if locked_now {
                let cap_lock = BusMa(soft_cap);
                self.session.ovp_cap_ma = Some(
                    self.session
                        .ovp_cap_ma
                        .map_or(cap_lock, |p| BusMa(p.0.min(cap_lock.0))),
                );
                self.session.conservative_cell = true;
            }
            self.note_win_voter(&mut ev, dec.win_voter, new_tgt, true);
            Self::log(
                &mut ev,
                format!(
                    "HW_TRIP_DERATE kind={} pre_ibus={}mA pre_vbus={}mV spike_vbus={}mV -> target={}mA win={} ep={} lock={}",
                    trip.kind.as_str(),
                    trip.pre_ibus.0,
                    trip.pre_vbus_mv,
                    trip.spike_vbus_mv,
                    new_tgt.0,
                    dec.win_voter.as_str(),
                    episodes,
                    u8::from(locked)
                ),
            );
            self.csv(&mut ev, "HW_TRIP");
            if locked_now {
                Self::log(
                    &mut ev,
                    format!(
                        "SOFT_CAP_LOCKED cap={}mA episodes={} (via HW_TRIP) -> hold platform until unplug/proto_switch",
                        soft_cap, episodes
                    ),
                );
                self.csv(&mut ev, "SOFT_CAP_LOCK");
            }
            return self.finish_tick(obs, ev, 500, true);
        }

        // Universal 11V direct-charge CP VBUS headroom soft-max step-down (proactive guard
        // preventing high external path resistance from tripping 10.0V/10.5V CP VBUS_OVP).
        let (vbus_warn, vbus_soft_max) = cp_vbus_headroom_bounds(self.eff.setpoint);
        if v_high
            && !self.batt.discharging
            && ibat_ibus.0 >= 500
            && is_cp_vbus_in_11v_band(self.batt.wired_vbus_mv)
            && self.batt.wired_vbus_mv >= vbus_soft_max
        {
            let (cooldown_ok, target_cur, last_wr) = {
                let a = self.active().expect("active");
                (
                    now.saturating_sub(a.pid.last_vbus_cut_ms) >= CP_VBUS_CUT_MIN_INTERVAL_MS,
                    a.target,
                    a.last_written,
                )
            };
            if cooldown_ok {
                let base = ibat_ibus.0.min(target_cur.0).max(300);
                let min_step = match proto {
                    FastProto::Ufcs => 50,
                    FastProto::Svooc | FastProto::Pps => 100,
                };
                let floor = self.cfg.derate_floor_ma.clamp(300, eff_cap.max(300));
                let min_keep = floor.max(500).min(eff_cap.max(300));
                let raw_cut = (base * (100 - CP_VBUS_CUT_PCT) / 100)
                    .min(base - min_step)
                    .max(min_keep);
                let cand = StageACandidate {
                    kind: CandidateKind::OverVoltCut,
                    target: BusMa(raw_cut.max(300)),
                    adjust: -1,
                    wants_write: true,
                    force_write: true,
                };
                let dec = TwoStageArbiter::arbitrate(
                    cand,
                    StageBVotes {
                        cap: Some(BusMa(eff_cap.max(300))),
                        tfg_protect,
                        thermal: Some(BusMa(ceiling.0.max(300))),
                        pps_env: None,
                        kernel_safety,
                    },
                    last_wr,
                );
                let new_tgt = if dec.win_voter == VoteSource::KernelSafety {
                    BusMa(dec.target.0.max(0))
                } else {
                    BusMa(dec.target.0.max(300).min(eff_cap.max(300)))
                };
                let perm_cv = cv_only && self.batt.ui_soc >= self.cfg.soc_cv_only;
                if let Some(a) = self.active_mut() {
                    a.target = new_tgt;
                    a.pid.last_vbus_cut_ms = now;
                    a.pid.integral = 0;
                    a.pid.ratchet.latch_emerg(new_tgt, perm_cv);
                }
                self.note_win_voter(&mut ev, dec.win_voter, new_tgt, true);
                Self::log(
                    &mut ev,
                    format!(
                        "CP_HEADROOM vbus={} >= {} vbat={} ibat={} -> target={}mA win={}",
                        self.batt.wired_vbus_mv,
                        vbus_soft_max,
                        self.batt.vbat_mv,
                        self.batt.ibat_ma,
                        new_tgt.0,
                        dec.win_voter.as_str()
                    ),
                );
                self.csv(&mut ev, "CP_HEADROOM");
                return self.finish_tick(obs, ev, 500, true);
            }
        }

        // Stage A PID / PPS envelope + Stage B Min-Vote arbitration
        let (error, cool_mode, series, vbat) = (
            self.eff.setpoint - self.batt.vbat_mv,
            self.batt.batt_temp < COOL_TEMP_MAX_01C,
            self.policy.cell_series,
            CellMv(self.batt.vbat_mv),
        );
        let (out, new_ir, new_hr, r_mohm, dv, di, di_ibus, integral, trip_armed) = {
            let ChargePhase::Active(a) = &mut self.phase else { unreachable!() };
            let (was_ir, was_hr) = (a.pid.ir_drop_hold, a.pid.dcir.high_r_mode);
            a.pid.observe_dynamics(&self.eff, &a.gauge, series, vbat, v_high, self.batt.led_on);
            let pps_env = compute_pps_envelope(PpsEnvInput {
                eff: &self.eff,
                gauge: &a.gauge,
                proto,
                vbat,
                ibat_ibus,
                soc: self.batt.ui_soc,
                discharging: self.batt.discharging,
                v_high_ok: v_high,
                ctx: PpsEnvContext {
                    led_on: self.batt.led_on,
                    cool_mode,
                    high_r_mode: a.pid.dcir.high_r_mode,
                    ir_drop_hold: a.pid.ir_drop_hold,
                    target_current: a.target.0,
                    pre_warn_margin_mv: a.pid.dcir.pps_pre_warn_margin_mv(cool_mode),
                },
            });
            let out = a.pid.step(&RegInput {
                cfg: &self.cfg,
                eff: &self.eff,
                gauge: &a.gauge,
                proto,
                series,
                vbat,
                vbus_mv: self.batt.wired_vbus_mv,
                ibat_ibus,
                soc: self.batt.ui_soc,
                discharging: self.batt.discharging,
                v_high_ok: v_high,
                cv_only,
                cap: BusMa(eff_cap),
                tfg_protect,
                thermal_ceil: ceiling,
                pps_env,
                kernel_safety,
                dt_ms,
                target: a.target,
                last_written: a.last_written,
                cool_mode,
            });
            a.target = out.target_current;
            (
                out,
                !was_ir && a.pid.ir_drop_hold,
                !was_hr && a.pid.dcir.high_r_mode,
                a.pid.dcir.last_r_mohm,
                a.gauge.dv_mv,
                a.gauge.di_ma,
                a.gauge.effective_di_ibus(series, v_high),
                a.pid.integral,
                a.pid.hw_trip.is_armed(),
            )
        };

        if new_ir {
            Self::log(&mut ev, format!("IR_DROP_HOLD vbat={} dv={} ibat={} di_ibus={} vbus={} -> coarse paused until >= {}", self.batt.vbat_mv, dv, self.batt.ibat_ma, di_ibus, self.batt.wired_vbus_mv, self.eff.warn));
        }
        if new_hr {
            Self::log(&mut ev, format!("HIGH_R_MODE r_mohm={} vbat={} dv={} di_cell={} temp={} -> conservative ramp & early PPS buffer", r_mohm, self.batt.vbat_mv, dv, di, self.batt.batt_temp));
            self.csv(&mut ev, "HIGH_R_MODE");
        }
        self.note_win_voter(&mut ev, out.win_voter, out.target_current, out.should_write);
        self.csv(&mut ev, &format!("adj={} err={} int={}", out.adjust, error, integral));

        let mut sleep_ms = proto.cv_poll_ms(self.batt.vbat_mv, &self.eff);
        if trip_armed
            || (v_high
                && !self.batt.discharging
                && ibat_ibus.0 >= 500
                && is_cp_vbus_in_11v_band(self.batt.wired_vbus_mv)
                && self.batt.wired_vbus_mv >= vbus_warn - CP_VBUS_FAST_POLL_MARGIN_MV)
        {
            sleep_ms = sleep_ms.min(500);
        }
        self.finish_tick(obs, ev, sleep_ms, out.force_write)
    }

    /// AP-side thermal-ceiling & 49.5°C warm assist for Qualcomm ADSP SVOOC flagships.
    /// Leaves ADSP firmware's internal battery voltage curve & full-charge termination untouched;
    /// drives `VOOC_CURR` via `ThermalState` (with anti-windup anchored near live `ibat_ibus` and
    /// non-increasing ratchet protection at `SOC >= 76%`), sets `COOL_DOWN=0`, enables `svooc_warm_hook`
    /// (49.5°C) + optional `shell_back` injection, and releases everything back to stock at `>= 49.5°C`
    /// (handled uniformly by `step_holds`) or upon 5V drop / `KernelSafety` hard-stop.
    fn step_adsp_vooc_assist(
        &mut self,
        obs: &TickObs,
        mut ev: Vec<TickEvent>,
    ) -> TickOutput {
        let now = obs.now_ms;
        let temp = self.batt.batt_temp;

        if !self.v_high_ok() || !self.cap_valid || self.cap_current < 500 {
            if self.is_adsp_assist() {
                Self::log(
                    &mut ev,
                    format!(
                        "ADSP_VOOC_ASSIST release (vbus={} cap_valid={} cap={})",
                        self.batt.wired_vbus_mv, self.cap_valid, self.cap_current
                    ),
                );
                self.enter_phase(ChargePhase::Idle, false);
            }
            return self.finish_tick(obs, ev, 2000, false);
        }

        let ks_limit = Self::effective_kernel_safety(FastProto::Svooc, obs);
        if ks_limit.is_some_and(|v| v.0 < 500) {
            if self.is_adsp_assist() {
                Self::log(
                    &mut ev,
                    format!(
                        "ADSP_VOOC_ASSIST safety release (VOOC_CURR safety={:?})",
                        ks_limit
                    ),
                );
                self.enter_phase(ChargePhase::Idle, false);
            }
            return self.finish_tick(obs, ev, 2000, false);
        }

        let cap = self.effective_cap_ma();
        let ibat_ibus = self.ibat_ibus();
        let floor = self.cfg.derate_floor_ma.clamp(500, cap);
        // Anti-windup headroom anchor: if ADSP's voltage curve already pulled live current well
        // below `ith_cur`, pull `ith_cur` down near `ibat_ibus + 600mA` when approaching target temp
        // so downward thermal control takes effect in seconds instead of chewing dead headroom.
        if self.session.thermal.init
            && !self.batt.discharging
            && ibat_ibus.0 > 0
            && temp >= self.cfg.thermal_target - 8
            && self.session.thermal.ith_cur > ibat_ibus.0 + 600
        {
            self.session.thermal.ith_cur = (ibat_ibus.0 + 600).clamp(floor, cap);
        }
        // At SOC >= 76%, stock `oplus_vooc_fastchg_work` enforces a monotonic `pre_ret_info` ratchet
        // (lower-only), so set `cv_only = true` to suppress useless upward ceiling creep.
        let thermal_ceil = self.session.thermal.step(ThermalInput {
            temp: Temp01C(temp),
            cap: BusMa(cap),
            floor: BusMa(floor),
            target: Temp01C(self.cfg.thermal_target),
            now_ms: now,
            cv_only: self.batt.ui_soc >= ADSP_VOOC_RATCHET_SOC,
            discharging: self.batt.discharging,
            v_high_ok: true,
            ibat_ibus,
            bypass_anti_windup: false,
        });
        let mut vooc_ma = thermal_ceil.0.min(cap);
        if let Some(ks) = ks_limit {
            vooc_ma = vooc_ma.min(ks.0);
        }
        vooc_ma = ((vooc_ma / 100) * 100).max(500).min(cap);

        if !self.is_adsp_assist() {
            if self.is_engaged() {
                self.enter_phase(ChargePhase::Idle, false);
            }
            self.phase = ChargePhase::AdspVoocAssist(Box::new(AdspAssistSession {
                vooc_curr_ma: BusMa(vooc_ma),
                ceiling: thermal_ceil,
                safety_shadow: KernelSafetyShadowTracker::default(),
            }));
            Self::log(
                &mut ev,
                format!(
                    "ADSP_VOOC_ASSIST on temp={} tgt={} soc={} cap={} vooc_curr={}mA",
                    temp, self.cfg.thermal_target, self.batt.ui_soc, cap, vooc_ma
                ),
            );
        } else if let ChargePhase::AdspVoocAssist(adsp) = &mut self.phase {
            for line in adsp.safety_shadow.observe(14, &obs.kernel_safety, BusMa(vooc_ma)) {
                Self::log(&mut ev, line);
            }
            adsp.vooc_curr_ma = BusMa(vooc_ma);
            adsp.ceiling = thermal_ceil;
        }
        self.csv(&mut ev, &format!("adsp_assist ceil={}", thermal_ceil.0));
        self.finish_tick(obs, ev, 1000, false)
    }

    fn step_overvolt(
        &mut self,
        obs: &TickObs,
        mut ev: Vec<TickEvent>,
        ibat_ibus: BusMa,
        kernel_safety: Option<BusMa>,
        tfg_protect: Option<BusMa>,
        is_hard_red: bool,
    ) -> TickOutput {
        let eff_cap = self.effective_cap_ma();
        let (proto, ceiling, target, last_wr, cv_only) = {
            let a = self.active().expect("active");
            (a.proto, a.ceiling, a.target, a.last_written, a.cv_stage.is_cv_only())
        };
        let exceed = self.batt.vbat_mv - self.eff.volt_max;
        let (step_pct, cand) = if is_hard_red {
            (MAX_STEP_EMERG_PCT, TwoStageArbiter::build_hard_red_cut(proto, self.batt.discharging, ibat_ibus, target, last_wr))
        } else {
            TwoStageArbiter::build_emerg_cut(proto, self.batt.discharging, exceed, ibat_ibus, target, last_wr)
        };
        let dec = TwoStageArbiter::arbitrate(
            cand,
            StageBVotes {
                cap: Some(BusMa(eff_cap.max(300))),
                tfg_protect,
                thermal: Some(BusMa(ceiling.0.max(300))),
                pps_env: None,
                kernel_safety,
            },
            last_wr,
        );
        let new_tgt = if dec.win_voter == VoteSource::KernelSafety {
            BusMa(dec.target.0.max(0))
        } else if is_hard_red {
            BusMa(dec.target.0.max(300).min(eff_cap.max(300)))
        } else {
            BusMa(dec.target.0.max(300))
        };
        let perm_cv = cv_only && self.batt.ui_soc >= self.cfg.soc_cv_only;
        let (locked_now, episodes, locked, soft_cap) = {
            let a = self.active_mut().expect("active");
            a.target = new_tgt;
            let l = if is_hard_red {
                a.pid.latch_hard_red_soft_cap(new_tgt, perm_cv, obs.now_ms)
            } else {
                a.pid.latch_overvolt_soft_cap(new_tgt, perm_cv);
                false
            };
            (l, a.pid.ratchet.episodes, a.pid.ratchet.locked, a.pid.ratchet.cap.map_or(new_tgt.0, |c| c.0))
        };

        self.note_win_voter(&mut ev, dec.win_voter, new_tgt, true);
        if is_hard_red {
            Self::log(
                &mut ev,
                format!(
                    "HARD_RED vbat={} red={} ibat={} -> target={} win={} ep={} lock={} (raise frozen)",
                    self.batt.vbat_mv, self.eff.hard_red, self.batt.ibat_ma, new_tgt.0, dec.win_voter.as_str(), episodes, u8::from(locked)
                ),
            );
            self.csv(&mut ev, "HARD_RED");
            if locked_now {
                Self::log(&mut ev, format!("SOFT_CAP_LOCKED cap={}mA episodes={} -> hold platform until unplug/proto_switch", soft_cap, episodes));
                self.csv(&mut ev, "SOFT_CAP_LOCK");
            }
        } else {
            Self::log(
                &mut ev,
                format!(
                    "EMERG vbat={} vmax={} exceed={} mV step={} percent -> {} win={}",
                    self.batt.vbat_mv, self.eff.volt_max, exceed, step_pct, new_tgt.0, dec.win_voter.as_str()
                ),
            );
            self.csv(&mut ev, "EMERG");
        }
        self.finish_tick(obs, ev, 500, true)
    }
}
