// SPDX-License-Identifier: GPL-2.0-only
// First-class fast-charging protocol strategy (`FastProto::Pps` / `FastProto::Ufcs` / `FastProto::Svooc`).
// Owns every protocol-specific rule: current actuator channel, VBUS thresholds, hardware quantization,
// polling cadence, coarse ramp curve, overvolt pullback floor, and PPS ±40mV/500ms step-aware envelope.

use crate::control::pid::{
    GaugeTracker, RegInput, HIGH_R_COARSE_CAP_MA, HIGH_SOC_GENTLE_COARSE_CAP_MA,
};
use crate::control::thresholds::EffThresholds;
use crate::units::{BusMa, CellMv};

/// Scheme C+ PPS voltage-margin layering below `eff.warn` and bounded hold timers.
pub const PPS_PRE_WARN_MARGIN_MV: i64 = 60;
pub const PPS_PRE_WARN_HIGH_R_MARGIN_MV: i64 = 120;
pub const PPS_PRE_WARN_TIGHT_MARGIN_MV: i64 = 30;
pub const PPS_HOLD_MAX_MS: u64 = 2500;
pub const PPS_RAMP_SETTLE_MS: u64 = 2000;

/// Hardware current-control channel for an active fast-charging protocol.
/// Decouples `HwReconciler` from protocol-specific branching (`Votable` vs kernel module param).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurrentActuator {
    /// `/proc/oplus-votable/<node>/force_{val,active}` (`UFCS_CURR` / `PPS_CURR`).
    Votable(&'static str),
    /// `/sys/module/cvchg/parameters/<param>` (`svooc_ibus_ma`, 0=passthrough, 300..=12700 mA).
    KernelParam(&'static str),
}

impl CurrentActuator {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Votable(n) | Self::KernelParam(n) => n,
        }
    }
}

/// Supported direct high-voltage fast-charging protocols managed by `cvchg`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FastProto {
    Pps,
    Ufcs,
    Svooc,
}

impl FastProto {
    pub const fn from_chgtype(chgtype: i64) -> Option<Self> {
        match chgtype {
            8 => Some(Self::Pps),
            14 => Some(Self::Svooc),
            15 => Some(Self::Ufcs),
            _ => None,
        }
    }

    pub const fn chgtype(self) -> i64 {
        match self {
            Self::Pps => 8,
            Self::Svooc => 14,
            Self::Ufcs => 15,
        }
    }

    /// Votable node hosting OEM safety voters (`BTB_TEMP_OVER`, `BAD_SUBBOARD`, etc.).
    pub const fn votable_node(self) -> &'static str {
        match self {
            Self::Pps => "PPS_CURR",
            Self::Svooc => "VOOC_CURR",
            Self::Ufcs => "UFCS_CURR",
        }
    }

    /// Authoritative current write channel used by `HwReconciler`.
    pub const fn current_actuator(self) -> CurrentActuator {
        match self {
            Self::Pps => CurrentActuator::Votable("PPS_CURR"),
            Self::Ufcs => CurrentActuator::Votable("UFCS_CURR"),
            Self::Svooc => CurrentActuator::KernelParam("svooc_ibus_ma"),
        }
    }

    /// Minimum bus current (mA) representable while remaining `Active`.
    /// For SVOOC `svooc_ibus_ma`, `0` means passthrough release and `1..299` returns `-EINVAL`,
    /// so any target below `300` (e.g. `KernelSafety` hard-stop `0`) must release to stock.
    pub const fn min_active_bus_ma(self) -> i64 {
        match self {
            Self::Svooc => 300,
            Self::Pps | Self::Ufcs => 0,
        }
    }

    /// Protocol-aware control loop polling cadence (ms).
    /// AP VOOCPHY dispatches `svooc_ibus_ma` on the accelerated 500ms `ap_event` cadence, so polling
    /// faster than 500ms in CV adds wakeups without hardware effect.
    pub const fn cv_poll_ms(self, vbat_mv: i64, eff: &EffThresholds) -> u64 {
        match self {
            Self::Svooc => {
                if vbat_mv >= eff.warn {
                    500
                } else {
                    1000
                }
            }
            Self::Pps | Self::Ufcs => {
                if vbat_mv >= eff.stop {
                    200
                } else if vbat_mv >= eff.warn {
                    500
                } else {
                    1000
                }
            }
        }
    }

    pub const fn high_v_mv(self) -> i64 {
        match self {
            Self::Pps => 5500,
            Self::Ufcs | Self::Svooc => 6500,
        }
    }

    pub const fn is_bus_drop_vbus(self, vbus_mv: i64, saw_high_v: bool) -> bool {
        match self {
            Self::Pps => vbus_mv < 5500,
            Self::Ufcs | Self::Svooc => vbus_mv < 6000 && saw_high_v,
        }
    }

    /// Quantize bus current to protocol hardware granularity (UFCS: 50mA; SVOOC: 100mA; PPS: 1mA).
    pub const fn quantize_current(
        self,
        raw_ma: i64,
        cv_only: bool,
        eff_cap: i64,
    ) -> i64 {
        let mut ma = if raw_ma < 0 { 0 } else { raw_ma };
        if eff_cap > 0 && ma > eff_cap {
            ma = eff_cap;
        }
        match self {
            Self::Pps => ma,
            Self::Ufcs if ma > 0 => {
                let mut min_u = if cv_only { 300 } else { 500 };
                if eff_cap > 0 && min_u > eff_cap {
                    min_u = (eff_cap / 50) * 50;
                }
                ma = (ma / 50) * 50;
                if ma < min_u { min_u } else { ma }
            }
            Self::Svooc if ma > 0 => {
                let mut min_u = if cv_only { 300 } else { 500 };
                if eff_cap > 0 && min_u > eff_cap {
                    min_u = (eff_cap / 100) * 100;
                }
                ma = (ma / 100) * 100;
                if ma < min_u { min_u } else { ma }
            }
            Self::Ufcs | Self::Svooc => 0,
        }
    }

    /// Initial ramp floor (mA) on fresh ENGAGE when not in `CvOnly` or `HighSocGentleRamp`.
    pub fn initial_ramp_floor(
        self,
        eff: &EffThresholds,
        vbat: CellMv,
        ibat_ibus: BusMa,
        soc: i64,
    ) -> i64 {
        match self {
            Self::Pps if vbat.0 >= eff.setpoint - 250 || soc >= 75 => {
                (ibat_ibus.0 + 500).clamp(1200, 2000)
            }
            Self::Pps => 1500,
            Self::Ufcs | Self::Svooc => 2000,
        }
    }

    /// Live FAILSAFE step-down target when `vbat >= cfg.failsafe`.
    pub fn failsafe_cut_target(
        self,
        cur_target: i64,
        ibat_ibus: i64,
        discharging: bool,
        derate_floor_ma: i64,
        first_or_fresh: bool,
    ) -> i64 {
        match self {
            Self::Pps => {
                if !first_or_fresh {
                    return cur_target;
                }
                let cut = if !discharging && ibat_ibus > 0 {
                    (ibat_ibus - 600).max(300)
                } else {
                    derate_floor_ma.max(300)
                };
                cur_target.min(cut)
            }
            Self::Ufcs | Self::Svooc => {
                let mut cut = derate_floor_ma;
                if !discharging && ibat_ibus > 600 {
                    cut = cut.min(ibat_ibus - 600);
                }
                cur_target.min(cut.max(300))
            }
        }
    }

    /// Protocol-specific extra pullback cap for `HARD_RED` and `EMERG`.
    pub fn overvolt_pullback(
        self,
        next_curr: i64,
        discharging: bool,
        ibat_ibus: BusMa,
        last_written: BusMa,
        apply_pps_extra: bool,
    ) -> i64 {
        match self {
            Self::Pps if apply_pps_extra && !discharging && ibat_ibus.0 > 550 => {
                next_curr.min(ibat_ibus.0 - 250)
            }
            Self::Ufcs if last_written.0 >= 350 => next_curr.min(last_written.0 - 50),
            Self::Svooc if last_written.0 >= 400 => next_curr.min(last_written.0 - 100),
            _ => next_curr,
        }
    }

    /// Optional coarse raise step (mA) below `eff.warn`, bounded by Ohm's-law voltage-headroom feedforward.
    pub fn coarse_raise_step(
        self,
        inp: &RegInput<'_>,
        conservative_cell: bool,
        ohms_cap_ma: i64,
    ) -> Option<i64> {
        let base = inp.cfg.ramp_coarse_ma;
        let vbat = inp.vbat.0;
        let mut step = match self {
            Self::Pps => {
                if inp.gauge.slow_mode {
                    if inp.gauge.fresh && vbat < inp.eff.warn {
                        base.min(150)
                    } else {
                        return None;
                    }
                } else if vbat < inp.eff.setpoint - 220 && inp.soc < 75 {
                    (base * 2).min(1000)
                } else if vbat < inp.eff.warn {
                    base.min(250)
                } else {
                    return None;
                }
            }
            Self::Ufcs | Self::Svooc => {
                if vbat < inp.eff.setpoint - 120 {
                    base
                } else if vbat < inp.eff.warn {
                    (base / 2).max(100)
                } else {
                    return None;
                }
            }
        };
        step = step.min(ohms_cap_ma);
        if conservative_cell {
            step = step.min(HIGH_R_COARSE_CAP_MA);
        }
        if inp.soc >= inp.cfg.soc_cv_only {
            step = step.min(HIGH_SOC_GENTLE_COARSE_CAP_MA);
        }
        Some(step)
    }
}

/// PPS-only bounded hold-window controller protecting the kernel `now_curr == target_curr`
/// `+40mV/500ms` VBUS stepper without allowing screen-on load shunt deadlocks.
#[derive(Clone, Copy, Debug, Default)]
pub struct PpsHoldGuard {
    pub env_hold_elapsed_ms: u64,
    pub ramp_settle_ms: u64,
}

impl PpsHoldGuard {
    pub fn clear(&mut self) {
        self.env_hold_elapsed_ms = 0;
        self.ramp_settle_ms = 0;
    }

    /// PPS hysteresis band (mA) below `eff.warn` in normal room-temp conditions.
    pub fn hyst_ma(inp: &RegInput<'_>, ir_drop_hold: bool) -> i64 {
        if inp.proto == FastProto::Pps
            && inp.vbat.0 < inp.eff.warn
            && !inp.gauge.slow_mode
            && !ir_drop_hold
        {
            150
        } else {
            0
        }
    }

    /// Evaluate whether PPS should hold steady this tick instead of overwriting `PPS_CURR`.
    /// Returns `Some(force_write)` when holding.
    pub fn should_hold(
        &mut self,
        inp: &RegInput<'_>,
        adjust: i64,
        dt_ms: i64,
        ir_drop_hold: bool,
    ) -> Option<bool> {
        if inp.proto != FastProto::Pps {
            self.clear();
            return None;
        }
        let pps_env = inp.pps_env.map(|v| v.0).unwrap_or(0);
        let vbat = inp.vbat.0;
        let ibus = inp.ibat_ibus.0;
        let target = inp.target.0;
        let hyst = Self::hyst_ma(inp, ir_drop_hold);

        let low_v_fast = !inp.discharging
            && !inp.cv_only
            && inp.cfg.ramp_coarse_ma > 0
            && !inp.gauge.slow_mode
            && vbat < inp.eff.setpoint - 220
            && inp.soc < 75;
        let mid_v_hold = !inp.discharging
            && !inp.cv_only
            && inp.cfg.ramp_coarse_ma > 0
            && !inp.gauge.slow_mode
            && !low_v_fast
            && vbat < inp.eff.warn;
        let hold_floor = if low_v_fast {
            ibus + 450
        } else if mid_v_hold {
            ibus + 250
        } else {
            i64::MAX
        };
        let raw_env_hold = adjust > 0
            && pps_env > 0
            && target <= pps_env + hyst
            && (((low_v_fast || mid_v_hold) && target >= hold_floor)
                || (hyst > 0 && target >= pps_env));

        if raw_env_hold {
            self.ramp_settle_ms = 0;
            if self.env_hold_elapsed_ms < PPS_HOLD_MAX_MS {
                self.env_hold_elapsed_ms = self.env_hold_elapsed_ms.saturating_add(dt_ms as u64);
                return Some(inp.last_written.0 < 0);
            }
            self.env_hold_elapsed_ms = 0;
            return None;
        }
        self.env_hold_elapsed_ms = 0;

        let zone1_settle = pps_env == 0
            && !inp.discharging
            && !inp.cv_only
            && !inp.gauge.slow_mode
            && !ir_drop_hold
            && vbat < inp.eff.warn
            && adjust > 0
            && inp.last_written.0 >= 0
            && target == inp.last_written.0;
        if zone1_settle && self.ramp_settle_ms > 0 {
            let next = self.ramp_settle_ms.saturating_add(dt_ms as u64);
            if next < PPS_RAMP_SETTLE_MS {
                self.ramp_settle_ms = next;
                return Some(false);
            }
            self.ramp_settle_ms = 0;
        } else if adjust <= 0 || vbat >= inp.eff.warn || pps_env > 0 {
            self.ramp_settle_ms = 0;
        }
        None
    }

    /// Arm Zone-1 open-CC settle window right after an upward PPS raise step.
    pub fn arm_after_raise(&mut self, inp: &RegInput<'_>, next_curr: i64, ir_drop_hold: bool) {
        if inp.proto == FastProto::Pps
            && inp.pps_env.is_none()
            && next_curr > inp.target.0
            && (inp.cap.0 <= 0 || inp.target.0 < inp.cap.0)
            && !inp.discharging
            && !inp.cv_only
            && !inp.gauge.slow_mode
            && !ir_drop_hold
            && inp.vbat.0 < inp.eff.warn
        {
            self.ramp_settle_ms = 1;
        }
    }
}

/// Runtime context for voltage-margin & impedance-aware PPS envelope evaluation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PpsEnvContext {
    pub led_on: bool,
    pub cool_mode: bool,
    pub high_r_mode: bool,
    pub ir_drop_hold: bool,
    pub target_current: i64,
    /// Optional impedance-scaled pre-warn buffer margin (mV); 0 defaults to 60mV / 120mV(high_r).
    pub pre_warn_margin_mv: i64,
}

#[derive(Clone, Copy, Debug)]
pub struct PpsEnvInput<'a> {
    pub eff: &'a EffThresholds,
    pub gauge: &'a GaugeTracker,
    pub proto: FastProto,
    pub vbat: CellMv,
    pub ibat_ibus: BusMa,
    pub soc: i64,
    pub discharging: bool,
    pub v_high_ok: bool,
    pub ctx: PpsEnvContext,
}

/// Scheme C+ PPS current envelope with voltage-margin layering.
pub fn compute_pps_envelope(inp: PpsEnvInput<'_>) -> Option<BusMa> {
    if inp.proto != FastProto::Pps || inp.discharging || !inp.v_high_ok {
        return None;
    }
    let (vbat, ibus, eff, g) = (inp.vbat.0, inp.ibat_ibus.0, inp.eff, inp.gauge);
    if vbat >= eff.stop && ibus >= 300 && g.fresh && g.dv_mv >= 10 && vbat + g.dv_mv >= eff.setpoint
    {
        return Some(BusMa((ibus - 250).max(500)));
    }
    if g.slow_mode && vbat >= eff.warn {
        return (ibus >= 300).then_some(BusMa(ibus + 100));
    }
    if vbat >= eff.stop {
        return (ibus >= 300).then_some(BusMa((ibus + 100).max(500)));
    }
    if vbat >= eff.warn {
        return (ibus >= 300).then_some(BusMa(ibus + 250));
    }

    let min_floor = if vbat >= eff.setpoint - 250 || inp.soc >= 75 { 1200 } else { 1500 };
    if g.slow_mode {
        return Some(BusMa((ibus + 300).max(min_floor)));
    }
    if inp.ctx.cool_mode {
        return Some(BusMa((ibus + 500).max(min_floor)));
    }

    let base_env = (ibus + 500).max(min_floor);
    let rising_fast =
        g.fresh && (g.dv_mv >= 25 || (g.dv_mv >= 15 && vbat + g.dv_mv >= eff.warn));
    let near_warn_tight = !inp.ctx.led_on && vbat >= eff.warn - PPS_PRE_WARN_TIGHT_MARGIN_MV;
    if inp.ctx.ir_drop_hold {
        // Physics-first IR-drop envelope (decoupled from fragile `led_on`-only slashing):
        // clamp immediately on upward rebound (`rising_fast`) or within 30mV of `eff.warn` (screen-off),
        // while freezing safely at `target_current` whenever voltage is well below warn and not rebounding
        // (eliminates 10W deadlock even during screen-off background load).
        return Some(BusMa(if rising_fast || near_warn_tight {
            base_env
        } else {
            inp.ctx.target_current.max(base_env)
        }));
    }

    let margin = if inp.ctx.pre_warn_margin_mv > 0 {
        inp.ctx.pre_warn_margin_mv
    } else if inp.ctx.high_r_mode {
        PPS_PRE_WARN_HIGH_R_MARGIN_MV
    } else {
        PPS_PRE_WARN_MARGIN_MV
    };
    if vbat < eff.warn - margin {
        return None;
    }
    if inp.ctx.high_r_mode || rising_fast || near_warn_tight {
        return Some(BusMa(base_env));
    }
    Some(BusMa(inp.ctx.target_current.max(base_env)))
}
