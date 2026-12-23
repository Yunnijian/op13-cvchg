// SPDX-License-Identifier: GPL-2.0-only
// High-fidelity closed-loop physical simulator for `ControlEngine::step_tick()` + `finish_timer_reset()`.
// Models:
// - 2nd-order Thevenin (2RC) battery electrochemistry (ohmic R0 + fast RC1 + slow diffusion RC2)
// - Arrhenius temperature + SOC-dependent nonlinear cell impedance
// - 2-node Core-NTC thermal RC network with 2:1 charge-pump loss & 0.1°C NTC quantization
// - Protocol-specific adapter dynamics (transport dead-time, asymmetric slew, overshoot, PDO VBUS
//   quantization, cable IR drop & natural CP UVLO 5V fallback)
// - Deterministic fuel-gauge noise & staggered vbat/ibat register update skew

use std::collections::VecDeque;

use crate::config::Config;
use crate::control::arbiter::VoteSource;
use crate::control::engine::{
    ControlEngine, ControlOut, StartupObs, TickEvent, TickObs, FAILSAFE_MAX_TRIPS,
};
use crate::control::proto::FastProto;
use crate::control::thresholds::{
    KernelSafetyParseResult, KernelSafetyVote, SvoocStat, TfgStat, WarmStat,
};
use crate::device::{lookup_profile, DevicePolicy, PlatformCaps};
use crate::sys::BatteryLog;
use crate::units::{BusMa, CellSeries, Temp01C};

/// Realistic 4.55V/4.56V silicon-carbon single-cell OCV(SOC) curve (mV).
fn ocv_curve_mv(soc_pct: f64, ocv_offset_mv: f64) -> f64 {
    const TABLE: &[(f64, f64)] = &[
        (0.0, 3400.0),
        (10.0, 3650.0),
        (20.0, 3730.0),
        (40.0, 3870.0),
        (60.0, 4030.0),
        (70.0, 4135.0),
        (80.0, 4245.0),
        (85.0, 4310.0),
        (90.0, 4380.0),
        (95.0, 4450.0),
        (98.0, 4492.0),
        (100.0, 4520.0),
    ];
    let s = soc_pct.clamp(0.0, 100.0);
    for win in TABLE.windows(2) {
        let (s0, v0) = win[0];
        let (s1, v1) = win[1];
        if s >= s0 && s <= s1 {
            let t = (s - s0) / (s1 - s0);
            return v0 + (v1 - v0) * t + ocv_offset_mv;
        }
    }
    4520.0 + ocv_offset_mv
}

/// Second-order Thevenin (2RC) single-cell impedance parameters:
/// ohmic `r0` + fast charge-transfer (`r1`, `tau1_s`) + slow solid-phase diffusion (`r2`, `tau2_s`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Rc2Params {
    pub r0_mohm: f64,
    pub r1_mohm: f64,
    pub tau1_s: f64,
    pub r2_mohm: f64,
    pub tau2_s: f64,
}

impl Rc2Params {
    /// Partition nominal effective 10s-pulse DCIR into 2RC branches (`R0 + R1 + R2 ≈ 1.05 * r_eff`).
    pub(crate) fn from_effective_dcir(r_eff_mohm: f64, r2_frac: f64, tau2_s: f64) -> Self {
        let r2_f = r2_frac.clamp(0.05, 0.38);
        let r1_f = 0.20;
        let r0_f = (1.05 - r1_f - r2_f).clamp(0.45, 0.80);
        Self {
            r0_mohm: r_eff_mohm * r0_f,
            r1_mohm: r_eff_mohm * r1_f,
            tau1_s: 2.0,
            r2_mohm: r_eff_mohm * r2_f,
            tau2_s: tau2_s.max(8.0),
        }
    }

    pub(crate) fn total_dc_mohm(self) -> f64 {
        self.r0_mohm + self.r1_mohm + self.r2_mohm
    }
}

/// Exact exponential-integrator state for a 2RC impedance network (unconditionally stable for any `dt_s`).
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Rc2State {
    pub v1_mv: f64,
    pub v2_mv: f64,
}

impl Rc2State {
    /// Advance 2RC polarization voltages by `dt_s` under `current_ma` and return total `V0 + V1 + V2` (mV).
    pub(crate) fn step(&mut self, p: Rc2Params, current_ma: f64, dt_s: f64) -> f64 {
        if dt_s > 0.0 {
            let a1 = 1.0 - (-dt_s / p.tau1_s.max(0.1)).exp();
            let a2 = 1.0 - (-dt_s / p.tau2_s.max(1.0)).exp();
            self.v1_mv += (current_ma * p.r1_mohm / 1000.0 - self.v1_mv) * a1;
            self.v2_mv += (current_ma * p.r2_mohm / 1000.0 - self.v2_mv) * a2;
        }
        current_ma * p.r0_mohm / 1000.0 + self.v1_mv + self.v2_mv
    }
}

/// Arrhenius temperature + SOC nonlinear cell impedance multiplier (referenced to 32.0°C / 50% SOC).
pub(crate) fn arrhenius_soc_r_mohm(base_r_mohm: f64, temp_01c: f64, soc_pct: f64) -> f64 {
    let t_k = (temp_01c / 10.0 + 273.15).clamp(253.15, 343.15);
    let arrhenius = (3100.0 * (1.0 / t_k - 1.0 / 305.15)).exp().clamp(0.68, 3.2);
    let hi_soc = ((soc_pct - 80.0).max(0.0) / 20.0).powi(2);
    let lo_soc = ((20.0 - soc_pct).max(0.0) / 20.0).powi(2);
    let soc_mult = 1.0 + 0.16 * hi_soc + 0.10 * lo_soc;
    base_r_mohm * arrhenius * soc_mult
}

/// Lightweight deterministic xorshift64 PRNG for zero-dep reproducible sensor noise.
fn xorshift64_next(state: &mut u64) -> u64 {
    let mut x = *state;
    if x == 0 {
        x = 0x9e37_79b9_7f4a_7c15;
    }
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *state = x;
    x
}

/// Zero-mean triangular noise in `[-1.0, 1.0]` (bounded, quasi-Gaussian).
fn triangular_noise(state: &mut u64) -> f64 {
    let u1 = (xorshift64_next(state) >> 11) as f64 / ((1u64 << 53) as f64);
    let u2 = (xorshift64_next(state) >> 11) as f64 / ((1u64 << 53) as f64);
    u1 - u2
}

/// Build a calibrated `DevicePolicy` + default `Config` + full `PlatformCaps` for any built-in SKU.
pub(crate) fn policy_and_config_for_model(model: &str) -> (DevicePolicy, Config, PlatformCaps) {
    let p = lookup_profile(model).unwrap_or_else(|| panic!("missing builtin profile {}", model));
    let policy = DevicePolicy::from_profile(p, "6.6-android15-8-4k");
    let cfg = Config::default_for(&policy);
    let is_adsp = matches!(
        model,
        "PJZ110" | "PJD110" | "PHY110" | "PLK110" | "RMX3888" | "RMX5010"
    );
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        has_vooc_curr: true,
        has_ap_voocphy: !is_adsp,
        ap_voocphy_known_adsp: is_adsp,
        has_ufcs_disable: true,
        has_vooc_disable: true,
        has_pps_disable: true,
        has_fv_max: true,
        has_cool_down: true,
        has_gauge_update: true,
        has_chg_disable: true,
        has_plc_force_buck: true,
        has_shell_back_tz: true,
    };
    (policy, cfg, caps)
}

/// Adapter electro-mechanical dynamics & cable profile.
#[derive(Clone, Copy, Debug)]
struct AdapterProfile {
    /// Periodic kernel sample-and-hold dispatch period (ms; 0 = immediate votable callback,
    /// 500 = accelerated AP VOOCPHY `ap_event`, 2000 = stock unaccelerated `ap_event` ZOH).
    zoh_period_ms: u64,
    /// Command-to-adapter transport dead-time (ms).
    transport_lag_ms: u64,
    /// Upward bus-current slew rate (mA/s) when ramping.
    rise_slew_ma_s: f64,
    /// Downward bus-current pullback slew rate (mA/s).
    fall_slew_ma_s: f64,
    /// Short underdamped overshoot fraction on upward current steps (`0.0` = critically damped).
    overshoot_frac: f64,
    /// PDO VBUS quantization step (mV, e.g. 20mV for PPS, 10mV for UFCS).
    vbus_step_mv: f64,
    /// Adapter maximum output voltage ceiling (mV).
    vbus_max_mv: f64,
    /// Cable + connector series resistance (mΩ).
    cable_r_mohm: f64,
    /// When true, excessive cable IR drop below CP headroom triggers physics-based 5V UVLO fallback.
    natural_uvlo_drop: bool,
}

impl AdapterProfile {
    fn standard(proto: i64) -> Self {
        if proto == 8 {
            Self {
                zoh_period_ms: 0,
                transport_lag_ms: 100,
                rise_slew_ma_s: 700.0,
                fall_slew_ma_s: 1400.0,
                overshoot_frac: 0.0,
                vbus_step_mv: 20.0,
                vbus_max_mv: 11_000.0,
                cable_r_mohm: 120.0,
                natural_uvlo_drop: false,
            }
        } else if proto == 14 {
            // AP VOOCPHY accelerated 500ms `ap_event` ZOH + 150ms adapter TX communication lag
            Self {
                zoh_period_ms: 500,
                transport_lag_ms: 150,
                rise_slew_ma_s: 1600.0,
                fall_slew_ma_s: 2400.0,
                overshoot_frac: 0.0,
                vbus_step_mv: 20.0,
                vbus_max_mv: 11_000.0,
                cable_r_mohm: 100.0,
                natural_uvlo_drop: false,
            }
        } else {
            Self {
                zoh_period_ms: 0,
                transport_lag_ms: 50,
                rise_slew_ma_s: 1800.0,
                fall_slew_ma_s: 2700.0,
                overshoot_frac: 0.0,
                vbus_step_mv: 10.0,
                vbus_max_mv: 11_000.0,
                cable_r_mohm: 100.0,
                natural_uvlo_drop: false,
            }
        }
    }

    /// Degraded AP VOOCPHY without 500ms timer acceleration (stock 2000ms `ap_event` ZOH + 200ms TX lag).
    fn svooc_degraded_zoh_2s() -> Self {
        Self {
            zoh_period_ms: 2000,
            transport_lag_ms: 200,
            ..Self::standard(14)
        }
    }

    /// Laggy third-party PPS adapter (450ms loop dead-time, sluggish pullback, 8% upward overshoot).
    fn laggy_third_party_pps() -> Self {
        Self {
            zoh_period_ms: 0,
            transport_lag_ms: 450,
            rise_slew_ma_s: 650.0,
            fall_slew_ma_s: 480.0,
            overshoot_frac: 0.08,
            vbus_step_mv: 20.0,
            vbus_max_mv: 11_000.0,
            cable_r_mohm: 160.0,
            natural_uvlo_drop: false,
        }
    }

    /// Poor high-resistance cable + 9.6V-capped adapter causing natural CP UVLO drop under high load.
    fn poor_cable_pps() -> Self {
        Self {
            zoh_period_ms: 0,
            transport_lag_ms: 150,
            rise_slew_ma_s: 700.0,
            fall_slew_ma_s: 1400.0,
            overshoot_frac: 0.0,
            vbus_step_mv: 20.0,
            vbus_max_mv: 9600.0,
            cable_r_mohm: 420.0,
            natural_uvlo_drop: true,
        }
    }
}

/// Two-node Core-NTC thermal RC network parameters.
#[derive(Clone, Copy, Debug)]
struct ThermalPlantConfig {
    /// Thermal lag time constant between battery core and NTC thermistor (s).
    tau_core_ntc_s: f64,
    /// Passive skin/chassis cooling time constant to ambient (s).
    tau_amb_s: f64,
    /// 2:1 charge-pump conversion loss fraction (e.g. 0.025 = 2.5% of bus power).
    cp_loss_frac: f64,
}

impl Default for ThermalPlantConfig {
    fn default() -> Self {
        Self {
            tau_core_ntc_s: 12.0,
            tau_amb_s: 420.0,
            cp_loss_frac: 0.025,
        }
    }
}

/// Deterministic fuel-gauge ADC noise & asynchronous register update skew.
#[derive(Clone, Copy, Debug, Default)]
struct GaugeNoiseConfig {
    /// Deterministic PRNG seed (`0` = noiseless).
    seed: u64,
    /// Voltage measurement half-amplitude noise (mV).
    vbat_noise_mv: f64,
    /// Current measurement half-amplitude noise (mA).
    ibat_noise_ma: f64,
    /// Asynchronous phase offset between `vbat` and `ibat` gauge register refreshes (ms).
    ibat_phase_skew_ms: u64,
}

#[derive(Clone, Debug)]
struct SimDisturbance {
    start_s: f64,
    end_s: f64,
    kind: DisturbanceKind,
}

#[derive(Clone, Debug)]
enum DisturbanceKind {
    /// Screen-on/off system load shunt (mA drawn at cell side before battery).
    ScreenLoad { i_sys_cell_ma: f64, led_on: bool },
    /// Force VBUS collapse to 5V (e.g. heavy load or unstable cable).
    ForceVbus5v,
    /// Transient `cpa_power = 0` drop (simulates OEM CPA drop).
    CpaPowerZero,
    /// OEM `KernelSafety` voter injection (`limit_ma == 0` is hard stop).
    KernelSafety { voter: &'static str, limit_ma: i64 },
    /// ColorOS PLC bypass charging active.
    PlcBypass,
    /// Adapter thermal throttle capping actual bus current until `TIMER_RESET`.
    AdapterThrottle { cap_bus_ma: f64 },
    /// External thermal ramp (e.g. heavy gaming or cold outdoor recovery).
    ExternalHeatRate { d_temp_01c_per_s: f64 },
    /// Protocol switch (e.g. UFCS 15 -> PPS 8).
    SwitchProto { proto: i64, power_mw: i64 },
    /// Hardware runaway OVP fault (adds voltage surge whenever charging current > 400mA).
    OvpSurge { extra_mv: f64 },
    /// Simulated CP/adapter open-circuit 11V rail spike (first 1.0s) + brief collapse without 5V drop
    /// (models GT7Pro 2S UFCS row 959..965 where VBUS jumps to 10.945V then drops to ~7V & ~0A).
    CpSpikeTransient { spike_vbus_mv: f64, collapse_vbus_mv: f64 },
    /// Physical USB unplug.
    Unplug,
}

#[derive(Clone, Debug)]
struct SimScenario {
    model: &'static str,
    proto: i64,
    power_mw: i64,
    start_soc: f64,
    start_temp_01c: f64,
    ambient_temp_01c: f64,
    base_r_mohm: f64,
    /// External bus-referred path resistance between VBUS/CP and fuel-gauge VBAT (mΩ; e.g. 140mΩ on aging 1S).
    cp_ext_r_mohm: f64,
    /// Optional CP hardware VBUS_OVP trip threshold (mV; 0 = disabled). When reached, models 1s 10.98V
    /// open-circuit rail spike followed by 2s 0V/5V adapter reset and re-handshake.
    cp_vbus_ovp_mv: f64,
    /// Slow solid-phase diffusion resistance fraction of `r_eff` (default `0.20`).
    r2_frac: f64,
    /// Slow solid-phase diffusion time constant (s, default `35.0`).
    tau2_s: f64,
    cell_capacity_mah: f64,
    gauge_period_ms: u64,
    duration_s: f64,
    cvchg_loaded: bool,
    warm_stat: Option<WarmStat>,
    svooc_stat: Option<SvoocStat>,
    /// When true, simulates battery protection-board `T_FG` I²R self-heating & read-only `tfg_stat`.
    tfg_model: bool,
    cfg_override: Option<Config>,
    adapter: AdapterProfile,
    thermal_cfg: ThermalPlantConfig,
    gauge_noise: GaugeNoiseConfig,
    disturbances: Vec<SimDisturbance>,
}

impl SimScenario {
    fn base_op13(proto: i64, power_mw: i64) -> Self {
        Self {
            model: "PJZ110",
            proto,
            power_mw,
            start_soc: 45.0,
            start_temp_01c: 320.0,
            ambient_temp_01c: 260.0,
            base_r_mohm: 44.0,
            cp_ext_r_mohm: 0.0,
            cp_vbus_ovp_mv: 0.0,
            r2_frac: 0.20,
            tau2_s: 35.0,
            cell_capacity_mah: 3000.0, // 2S 6000mAh pack -> 3000mAh per cell
            gauge_period_ms: 1000,
            duration_s: 600.0,
            cvchg_loaded: true,
            warm_stat: None,
            svooc_stat: None,
            tfg_model: false,
            cfg_override: None,
            adapter: AdapterProfile::standard(proto),
            thermal_cfg: ThermalPlantConfig::default(),
            gauge_noise: GaugeNoiseConfig::default(),
            disturbances: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, Default)]
struct SimReport {
    ticks: usize,
    sim_secs: f64,
    start_soc: i64,
    end_soc: i64,
    max_vbat_mv: i64,
    min_vbat_mv: i64,
    max_temp_01c: i64,
    max_core_temp_01c: i64,
    max_tfg_01c: i64,
    tfg_protect_events: usize,
    tfg_over_80c_ticks: usize,
    peak_bus_ma: i64,
    min_engaged_target_ma: i64,
    ramp_to_80pct_cap_s: Option<f64>,
    engage_count: usize,
    reengage_count: usize,
    failsafe_events: usize,
    failsafe_latches: usize,
    failsafe_breaker: bool,
    hard_red_events: usize,
    emerg_events: usize,
    cp_headroom_events: usize,
    hw_trip_events: usize,
    cp_ovp_trips: usize,
    bus_drop_events: usize,
    timer_reset_events: usize,
    high_temp_releases: usize,
    high_temp_resumes: usize,
    low_temp_holds: usize,
    low_temp_resumes: usize,
    plc_holds: usize,
    plc_resumes: usize,
    proto_switches: usize,
    terminated: bool,
    high_r_latched: bool,
    soft_cap_locked: bool,
    saw_ladder_hook_on: bool,
    saw_kernel_safety_win: bool,
    saw_svooc_safety_release: bool,
    saw_cap_invalid_release: bool,
    natural_uvlo_trips: usize,
    final_phase: &'static str,
    exit_code: Option<i32>,
}

struct SimPlant {
    series: CellSeries,
    fv_default_mv: f64,
    ocv_offset_mv: f64,
    capacity_mah: f64,
    soc_pct: f64,
    core_temp_01c: f64,
    ntc_temp_01c: f64,
    tfg_temp_01c: f64,
    tfg_seq: u32,
    ambient_01c: f64,
    base_r_mohm: f64,
    rc2: Rc2State,

    proto: i64,
    power_mw: i64,
    cmd_bus_ma: f64,
    zoh_latched_bus_ma: f64,
    next_zoh_sample_ms: u64,
    effective_cmd_bus_ma: f64,
    cmd_queue: VecDeque<(u64, f64)>,
    cmd_overshoot_ma: f64,
    cmd_changed_ms: u64,
    actual_bus_ma: f64,
    actual_vbus_mv: f64,
    uvlo_until_ms: u64,
    uvlo_trips: usize,
    cp_ovp_spike_until_ms: u64,
    cp_ovp_drop_until_ms: u64,
    cp_ovp_trips: usize,
    chg_disabled: bool,
    forces_active: bool,
    throttle_cleared_at_s: f64,

    gauge_period_ms: u64,
    last_vbat_gauge_ms: u64,
    last_ibat_gauge_ms: u64,
    sampled_vbat_mv: i64,
    sampled_ibat_ma: i64,
    sampled_discharging: bool,
    rng_state: u64,
}

impl SimPlant {
    fn new(sc: &SimScenario, policy: &DevicePolicy) -> Self {
        let ocv_offset_mv = (policy.fv_default.0 - 4560) as f64;
        let init_bus = (sc.power_mw / 11).min(1800) as f64;
        let series = policy.cell_series;
        let i_cell = if series == CellSeries::S1 {
            init_bus * 2.0
        } else {
            init_bus
        };
        let r_eff = arrhenius_soc_r_mohm(sc.base_r_mohm, sc.start_temp_01c, sc.start_soc);
        let p_rc = Rc2Params::from_effective_dcir(r_eff, sc.r2_frac, sc.tau2_s);
        let rc2 = Rc2State {
            v1_mv: i_cell * p_rc.r1_mohm / 1000.0,
            v2_mv: i_cell * p_rc.r2_mohm * 0.35 / 1000.0,
        };
        let v0 = ocv_curve_mv(sc.start_soc, ocv_offset_mv)
            + i_cell * p_rc.r0_mohm / 1000.0
            + rc2.v1_mv
            + rc2.v2_mv;
        let vbus0 = (2.0 * v0 + 150.0).clamp(8000.0, 9400.0);
        Self {
            series,
            fv_default_mv: policy.fv_default.0 as f64,
            ocv_offset_mv,
            capacity_mah: sc.cell_capacity_mah,
            soc_pct: sc.start_soc,
            core_temp_01c: sc.start_temp_01c,
            ntc_temp_01c: sc.start_temp_01c,
            tfg_temp_01c: sc.start_temp_01c + 60.0,
            tfg_seq: 0,
            ambient_01c: sc.ambient_temp_01c,
            base_r_mohm: sc.base_r_mohm,
            rc2,
            proto: sc.proto,
            power_mw: sc.power_mw,
            cmd_bus_ma: init_bus,
            zoh_latched_bus_ma: init_bus,
            next_zoh_sample_ms: 10_000u64.saturating_add(sc.adapter.zoh_period_ms),
            effective_cmd_bus_ma: init_bus,
            cmd_queue: VecDeque::new(),
            cmd_overshoot_ma: 0.0,
            cmd_changed_ms: 0,
            actual_bus_ma: init_bus,
            actual_vbus_mv: vbus0,
            uvlo_until_ms: 0,
            uvlo_trips: 0,
            cp_ovp_spike_until_ms: 0,
            cp_ovp_drop_until_ms: 0,
            cp_ovp_trips: 0,
            chg_disabled: false,
            forces_active: false,
            throttle_cleared_at_s: -1.0,
            gauge_period_ms: sc.gauge_period_ms.max(200),
            last_vbat_gauge_ms: 0,
            last_ibat_gauge_ms: 0,
            sampled_vbat_mv: v0.round() as i64,
            sampled_ibat_ma: i_cell.round() as i64,
            sampled_discharging: false,
            rng_state: sc.gauge_noise.seed,
        }
    }

    fn enqueue_cmd(&mut self, now_ms: u64, bus_ma: f64, sc: &SimScenario) {
        if (bus_ma - self.cmd_bus_ma).abs() > 0.5 {
            self.cmd_changed_ms = now_ms;
            self.cmd_bus_ma = bus_ma;
            if sc.adapter.zoh_period_ms > 0 {
                // Zero-order hold: command sits in kernel param until next `ap_event` tick.
                return;
            }
            if sc.adapter.transport_lag_ms == 0 {
                let delta = bus_ma - self.effective_cmd_bus_ma;
                if delta > 0.0 && sc.adapter.overshoot_frac > 0.0 {
                    self.cmd_overshoot_ma = (self.cmd_overshoot_ma + delta * sc.adapter.overshoot_frac).min(350.0);
                } else if delta < 0.0 {
                    self.cmd_overshoot_ma = 0.0;
                }
                self.effective_cmd_bus_ma = bus_ma;
            } else {
                let apply_at = now_ms.saturating_add(sc.adapter.transport_lag_ms);
                self.cmd_queue.push_back((apply_at, bus_ma));
            }
        }
    }

    fn flush_cmd_queue(&mut self, sub_now_ms: u64, sc: &SimScenario) {
        if sc.adapter.zoh_period_ms > 0 && sub_now_ms >= self.next_zoh_sample_ms {
            while self.next_zoh_sample_ms <= sub_now_ms {
                self.next_zoh_sample_ms =
                    self.next_zoh_sample_ms.saturating_add(sc.adapter.zoh_period_ms);
            }
            if self.forces_active && (self.cmd_bus_ma - self.zoh_latched_bus_ma).abs() > 0.5 {
                self.zoh_latched_bus_ma = self.cmd_bus_ma;
                let apply_at = sub_now_ms.saturating_add(sc.adapter.transport_lag_ms);
                self.cmd_queue.push_back((apply_at, self.cmd_bus_ma));
            }
        }
        while let Some(&(apply_at, bus_ma)) = self.cmd_queue.front() {
            if apply_at > sub_now_ms {
                break;
            }
            self.cmd_queue.pop_front();
            let delta = bus_ma - self.effective_cmd_bus_ma;
            if delta > 0.0 && sc.adapter.overshoot_frac > 0.0 {
                self.cmd_overshoot_ma = (self.cmd_overshoot_ma + delta * sc.adapter.overshoot_frac).min(350.0);
            } else if delta < 0.0 {
                self.cmd_overshoot_ma *= 0.5;
            }
            self.effective_cmd_bus_ma = bus_ma;
        }
    }

    fn step_physics(
        &mut self,
        dt_ms: u64,
        now_ms: u64,
        sim_s: f64,
        sc: &SimScenario,
    ) -> (BatteryLog, i64, i64, bool, String, KernelSafetyParseResult, bool) {
        // Substep in <=200ms slices for accurate transport lag, 2RC exponential integration,
        // 2-node thermal inertia, and staggered fuel-gauge sampling.
        let total_ms = dt_ms.max(1);
        let start_ms = now_ms.saturating_sub(total_ms);
        let n_sub = total_ms.div_ceil(200).max(1);
        let mut rem_ms = total_ms;
        let mut cur_ms = start_ms;

        let mut last_led_on = false;
        let mut last_cpa_zero = false;
        let mut last_plc_on = false;
        let mut last_ks = KernelSafetyParseResult::default();
        let mut last_unplugged = false;
        let mut last_i_sys = 120.0;

        for step_idx in 0..n_sub {
            let sub_ms = if step_idx + 1 == n_sub {
                rem_ms
            } else {
                rem_ms.min(200)
            };
            rem_ms = rem_ms.saturating_sub(sub_ms);
            cur_ms = cur_ms.saturating_add(sub_ms);
            let sub_s = sim_s - (now_ms.saturating_sub(cur_ms) as f64) / 1000.0;
            let dt_s = (sub_ms as f64) / 1000.0;

            self.flush_cmd_queue(cur_ms, sc);
            if self.cmd_overshoot_ma.abs() > 0.5 {
                self.cmd_overshoot_ma *= (-dt_s / 0.6).exp();
            } else {
                self.cmd_overshoot_ma = 0.0;
            }

            // Evaluate active disturbances
            let mut i_sys_cell_ma = 120.0;
            let mut led_on = false;
            let mut force_vbus_5v = false;
            let mut cpa_zero = false;
            let mut plc_on = false;
            let mut throttle_cap: Option<f64> = None;
            let mut ext_heat_rate = 0.0;
            let mut ovp_surge_mv = 0.0;
            let mut cp_spike_override: Option<(f64, bool)> = None;
            let mut unplugged = false;
            let mut ks = KernelSafetyParseResult::default();

            for d in &sc.disturbances {
                if sub_s >= d.start_s && sub_s <= d.end_s {
                    match d.kind {
                        DisturbanceKind::ScreenLoad {
                            i_sys_cell_ma: load,
                            led_on: lon,
                        } => {
                            i_sys_cell_ma = load;
                            led_on = lon;
                        }
                        DisturbanceKind::ForceVbus5v => force_vbus_5v = true,
                        DisturbanceKind::CpaPowerZero => cpa_zero = true,
                        DisturbanceKind::KernelSafety { voter, limit_ma } => {
                            ks.vote = Some(KernelSafetyVote {
                                voter: voter.to_string(),
                                limit: BusMa(limit_ma),
                                hard_stop: limit_ma == 0,
                            });
                        }
                        DisturbanceKind::PlcBypass => plc_on = true,
                        DisturbanceKind::AdapterThrottle { cap_bus_ma } => {
                            if self.throttle_cleared_at_s < d.start_s {
                                throttle_cap = Some(cap_bus_ma);
                            }
                        }
                        DisturbanceKind::ExternalHeatRate { d_temp_01c_per_s } => {
                            ext_heat_rate += d_temp_01c_per_s;
                        }
                        DisturbanceKind::SwitchProto { proto, power_mw } => {
                            self.proto = proto;
                            self.power_mw = power_mw;
                        }
                        DisturbanceKind::OvpSurge { extra_mv } => ovp_surge_mv += extra_mv,
                        DisturbanceKind::CpSpikeTransient {
                            spike_vbus_mv,
                            collapse_vbus_mv,
                        } => {
                            if sub_s < d.start_s + 1.0 {
                                cp_spike_override = Some((spike_vbus_mv, true));
                            } else {
                                cp_spike_override = Some((collapse_vbus_mv, false));
                            }
                        }
                        DisturbanceKind::Unplug => unplugged = true,
                    }
                }
            }

            last_led_on = led_on;
            last_cpa_zero = cpa_zero;
            last_plc_on = plc_on;
            last_ks = ks;
            last_unplugged = unplugged;
            last_i_sys = i_sys_cell_ma;

            if unplugged {
                continue;
            }

            let r_eff = arrhenius_soc_r_mohm(self.base_r_mohm, self.core_temp_01c, self.soc_pct);
            let p_rc = Rc2Params::from_effective_dcir(r_eff, sc.r2_frac, sc.tau2_s);
            let ocv_now = ocv_curve_mv(self.soc_pct, self.ocv_offset_mv);
            let adapter_max_bus = (self.power_mw / 11) as f64;
            let uvlo_active = cur_ms < self.uvlo_until_ms;

            let desired_bus = if self.chg_disabled || plc_on {
                0.0
            } else if !self.forces_active {
                if self.soc_pct >= 99.9 {
                    0.0
                } else {
                    let stock_cc: f64 = if force_vbus_5v || uvlo_active { 1500.0 } else { 2000.0 };
                    let stock_cv = ((self.fv_default_mv - ocv_now).max(0.0) * 1000.0 / p_rc.total_dc_mohm())
                        / (if self.series == CellSeries::S1 && !(force_vbus_5v || uvlo_active) {
                            2.0
                        } else {
                            1.0
                        });
                    stock_cc.min(stock_cv).min(adapter_max_bus)
                }
            } else {
                let mut target = (self.effective_cmd_bus_ma + self.cmd_overshoot_ma).min(adapter_max_bus);
                if let Some(tc) = throttle_cap {
                    target = target.min(tc);
                }
                target.max(0.0)
            };

            // Charger current & VBUS dynamics with cable IR drop, external CP path resistance & OVP/UVLO
            let cp_ovp_spike = cur_ms < self.cp_ovp_spike_until_ms;
            let cp_ovp_drop = !cp_ovp_spike && cur_ms < self.cp_ovp_drop_until_ms;
            let mut high_v = !force_vbus_5v
                && !uvlo_active
                && !cp_ovp_spike
                && !cp_ovp_drop
                && !self.chg_disabled
                && !plc_on;
            if let Some((ov_vbus, is_spike)) = cp_spike_override {
                self.actual_vbus_mv = ov_vbus;
                self.actual_bus_ma = if is_spike { 0.0 } else { 50.0 };
                high_v = ov_vbus >= 6500.0;
            } else if cp_ovp_spike {
                self.actual_vbus_mv = 10_980.0;
                self.actual_bus_ma = 0.0;
            } else if cp_ovp_drop {
                let rem_drop = self.cp_ovp_drop_until_ms.saturating_sub(cur_ms);
                self.actual_vbus_mv = if rem_drop > 1000 { 60.0 } else { 5150.0 };
                self.actual_bus_ma = 0.0;
            } else if !high_v {
                self.actual_vbus_mv = 5000.0;
                let cap_5v = if self.chg_disabled || plc_on { 0.0 } else { 1500.0 };
                let alpha_5v = 1.0 - (-dt_s / 0.35).exp();
                self.actual_bus_ma += (desired_bus.min(cap_5v) - self.actual_bus_ma) * alpha_5v;
            } else if self.proto == 8 {
                // PPS plant: honors kernel `now_curr == target_curr` +40mV/500ms VBUS step gate
                let quiet_ms = cur_ms.saturating_sub(self.cmd_changed_ms);
                if desired_bus < self.actual_bus_ma {
                    let max_drop = sc.adapter.fall_slew_ma_s * dt_s;
                    self.actual_bus_ma = (self.actual_bus_ma - max_drop).max(desired_bus);
                } else if quiet_ms >= 450 || desired_bus <= self.actual_bus_ma + 50.0 {
                    let max_rise = sc.adapter.rise_slew_ma_s * dt_s;
                    self.actual_bus_ma = (self.actual_bus_ma + max_rise).min(desired_bus);
                }
                let i_cell_est =
                    self.actual_bus_ma * (if self.series == CellSeries::S1 { 2.0 } else { 1.0 });
                let vbat_est = ocv_now + i_cell_est * r_eff / 1000.0;
                let cp_ext_drop = self.actual_bus_ma * sc.cp_ext_r_mohm / 1000.0;
                let cable_drop = self.actual_bus_ma * sc.adapter.cable_r_mohm / 1000.0;
                let v_src_target =
                    (2.0 * vbat_est + 0.03 * self.actual_bus_ma + cp_ext_drop + cable_drop)
                        .clamp(8000.0, sc.adapter.vbus_max_mv);
                let target_vbus = (v_src_target - cable_drop).max(5000.0);
                let max_dv = 80.0 * dt_s; // 40mV / 500ms
                let diff = target_vbus - self.actual_vbus_mv;
                self.actual_vbus_mv += diff.clamp(-max_dv * 2.5, max_dv);
                if sc.adapter.vbus_step_mv > 0.0 {
                    self.actual_vbus_mv =
                        (self.actual_vbus_mv / sc.adapter.vbus_step_mv).round() * sc.adapter.vbus_step_mv;
                }
                if sc.adapter.natural_uvlo_drop
                    && self.actual_bus_ma > 2000.0
                    && self.actual_vbus_mv < 2.0 * vbat_est - 250.0
                {
                    self.uvlo_until_ms = cur_ms.saturating_add(7500);
                    self.uvlo_trips += 1;
                    self.actual_vbus_mv = 5000.0;
                    high_v = false;
                } else if sc.cp_vbus_ovp_mv > 0.0 && self.actual_vbus_mv >= sc.cp_vbus_ovp_mv {
                    self.cp_ovp_spike_until_ms = cur_ms.saturating_add(1000);
                    self.cp_ovp_drop_until_ms = cur_ms.saturating_add(3000);
                    self.cp_ovp_trips += 1;
                    self.actual_vbus_mv = 10_980.0;
                    self.actual_bus_ma = 0.0;
                    high_v = false;
                }
            } else {
                // UFCS / AP-SVOOC plant
                let diff = desired_bus - self.actual_bus_ma;
                let max_step = if diff < 0.0 {
                    sc.adapter.fall_slew_ma_s * dt_s
                } else {
                    sc.adapter.rise_slew_ma_s * dt_s
                };
                self.actual_bus_ma += diff.clamp(-max_step, max_step);
                let i_cell_est =
                    self.actual_bus_ma * (if self.series == CellSeries::S1 { 2.0 } else { 1.0 });
                let vbat_est = ocv_now + i_cell_est * r_eff / 1000.0;
                let cp_ext_drop = self.actual_bus_ma * sc.cp_ext_r_mohm / 1000.0;
                let cable_drop = self.actual_bus_ma * sc.adapter.cable_r_mohm / 1000.0;
                let v_src = (2.0 * vbat_est + 120.0 + cp_ext_drop + cable_drop)
                    .clamp(7800.0, sc.adapter.vbus_max_mv);
                self.actual_vbus_mv = (v_src - cable_drop).clamp(5000.0, sc.adapter.vbus_max_mv);
                if sc.adapter.vbus_step_mv > 0.0 {
                    self.actual_vbus_mv =
                        (self.actual_vbus_mv / sc.adapter.vbus_step_mv).round() * sc.adapter.vbus_step_mv;
                }
                if sc.cp_vbus_ovp_mv > 0.0 && self.actual_vbus_mv >= sc.cp_vbus_ovp_mv {
                    self.cp_ovp_spike_until_ms = cur_ms.saturating_add(1000);
                    self.cp_ovp_drop_until_ms = cur_ms.saturating_add(3000);
                    self.cp_ovp_trips += 1;
                    self.actual_vbus_mv = 10_980.0;
                    self.actual_bus_ma = 0.0;
                    high_v = false;
                }
            }

            // Cell-side current (1S 2:1 charge pump doubles bus current into cell when high_v)
            let cp_ratio = if self.series == CellSeries::S1 && high_v {
                2.0
            } else {
                1.0
            };
            let i_chg_cell = self.actual_bus_ma * cp_ratio;
            let net_cell_ma = i_chg_cell - i_sys_cell_ma;
            let discharging = net_cell_ma < 0.0;
            let ibat_abs_ma = net_cell_ma.abs();

            // Integrate SOC
            let d_soc = (net_cell_ma / self.capacity_mah) * (dt_s / 3600.0) * 100.0;
            self.soc_pct = (self.soc_pct + d_soc).clamp(0.0, 100.0);

            // 2RC electrochemistry (ohmic + fast RC1 + slow diffusion RC2)
            let overpot_mv = self.rc2.step(p_rc, net_cell_ma, dt_s);
            let surge = if i_chg_cell > 400.0 { ovp_surge_mv } else { 0.0 };
            let vbat_true_mv = (ocv_curve_mv(self.soc_pct, self.ocv_offset_mv) + overpot_mv + surge)
                .clamp(3000.0, 4750.0);

            // 2-node thermal RC network (Core -> NTC) + 2:1 charge-pump conversion loss
            let i_a = net_cell_ma.max(0.0) / 1000.0;
            let joule_w = i_a * i_a * (p_rc.total_dc_mohm() / 1000.0) * (self.series as i64 as f64);
            let cp_w = if high_v && !self.chg_disabled {
                (self.actual_vbus_mv * self.actual_bus_ma * 1e-6) * sc.thermal_cfg.cp_loss_frac
            } else {
                0.0
            };
            let load_w = (i_sys_cell_ma / 1000.0) * 4.0 * 0.35;
            let core_heat_01c_s = (joule_w + cp_w + load_w) * 0.045 + ext_heat_rate;
            let tau_cn = sc.thermal_cfg.tau_core_ntc_s.max(1.0);
            let tau_amb = sc.thermal_cfg.tau_amb_s.max(30.0);
            let d_core = (core_heat_01c_s
                - (self.core_temp_01c - self.ntc_temp_01c) / tau_cn
                - (self.core_temp_01c - self.ambient_01c) / (tau_amb * 1.8))
                * dt_s;
            let d_ntc = ((self.core_temp_01c - self.ntc_temp_01c) / tau_cn
                - (self.ntc_temp_01c - self.ambient_01c) / tau_amb
                + ext_heat_rate)
                * dt_s;
            self.core_temp_01c = (self.core_temp_01c + d_core).clamp(0.0, 620.0);
            self.ntc_temp_01c = (self.ntc_temp_01c + d_ntc).clamp(0.0, 600.0);

            if sc.tfg_model {
                // Protection-board MOSFET/sense-resistor I²R heating (0.1°C/s):
                // ~13.6A (150W) would climb past 80°C in ~25-30s; ~9.5A stabilizes near 74°C.
                let ibus_a = self.actual_bus_ma.max(0.0) / 1000.0;
                let d_tfg = (ibus_a * ibus_a * 0.155
                    - (self.tfg_temp_01c - self.ntc_temp_01c) / 22.0)
                    * dt_s;
                self.tfg_temp_01c = (self.tfg_temp_01c + d_tfg).clamp(0.0, 1200.0);
            }

            // Fuel-gauge sample-and-hold cadence with optional deterministic noise & async register skew
            let vbat_due = self.last_vbat_gauge_ms == 0
                || cur_ms.saturating_sub(self.last_vbat_gauge_ms) >= self.gauge_period_ms;
            if vbat_due {
                self.last_vbat_gauge_ms = cur_ms;
                let v_noise = if sc.gauge_noise.seed != 0 && sc.gauge_noise.vbat_noise_mv > 0.0 {
                    triangular_noise(&mut self.rng_state) * sc.gauge_noise.vbat_noise_mv
                } else {
                    0.0
                };
                self.sampled_vbat_mv = (vbat_true_mv + v_noise).round().clamp(3000.0, 4750.0) as i64;
            }

            let skew = sc.gauge_noise.ibat_phase_skew_ms.min(self.gauge_period_ms / 2);
            let ibat_due = if skew == 0 {
                vbat_due
            } else if self.last_ibat_gauge_ms == 0 {
                cur_ms >= start_ms.saturating_add(skew)
            } else {
                cur_ms.saturating_sub(self.last_ibat_gauge_ms) >= self.gauge_period_ms
            };
            if ibat_due {
                self.last_ibat_gauge_ms = cur_ms;
                let i_noise = if sc.gauge_noise.seed != 0 && sc.gauge_noise.ibat_noise_ma > 0.0 {
                    triangular_noise(&mut self.rng_state) * sc.gauge_noise.ibat_noise_ma
                } else {
                    0.0
                };
                self.sampled_ibat_ma = (ibat_abs_ma + i_noise).round().max(0.0) as i64;
                self.sampled_discharging = discharging;
            }
        }

        if last_unplugged {
            let b = BatteryLog {
                vbat_mv: ocv_curve_mv(self.soc_pct, self.ocv_offset_mv).round() as i64,
                ibat_ma: last_i_sys.round() as i64,
                discharging: true,
                ui_soc: self.soc_pct.round().clamp(0.0, 100.0) as i64,
                batt_temp: self.ntc_temp_01c.round() as i64,
                wired_online: 0,
                charge_type: 0,
                wired_vbus_mv: 0,
                led_on: last_led_on,
                ..Default::default()
            };
            return (b, 0, 0, false, String::new(), last_ks, false);
        }

        let b = BatteryLog {
            vbat_mv: self.sampled_vbat_mv,
            ibat_ma: self.sampled_ibat_ma,
            discharging: self.sampled_discharging,
            ui_soc: self.soc_pct.round().clamp(0.0, 100.0) as i64,
            batt_temp: self.ntc_temp_01c.round() as i64,
            wired_online: 1,
            charge_type: self.proto,
            wired_vbus_mv: self.actual_vbus_mv.round() as i64,
            led_on: last_led_on,
            ..Default::default()
        };
        let adp_mw = if last_cpa_zero { 0 } else { self.power_mw };
        let cpa_mw = if last_cpa_zero { 0 } else { self.power_mw };
        let plc_st = if last_plc_on { "2".to_string() } else { "0".to_string() };
        (b, adp_mw, cpa_mw, last_plc_on, plc_st, last_ks, true)
    }
}

fn run_closed_loop_sim(sc: &SimScenario) -> SimReport {
    let (policy, default_cfg, caps) = policy_and_config_for_model(sc.model);
    let cfg = sc.cfg_override.clone().unwrap_or(default_cfg);
    let (mut engine, _logs) = ControlEngine::new(cfg, policy.clone(), caps, sc.cvchg_loaded);
    let mut plant = SimPlant::new(sc, &policy);

    let mut now_ms: u64 = 10_000;
    let (init_hw, _) = engine.init_session(&StartupObs {
        now_ms,
        dry_run: false,
        cvchg_loaded: sc.cvchg_loaded,
        init_temp: Some(sc.start_temp_01c.round() as i64),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: sc.warm_stat,
        svooc_stat: sc.svooc_stat,
    });
    plant.forces_active = matches!(init_hw.control, ControlOut::Active { .. });
    plant.chg_disabled = init_hw.chg_disable;

    let mut rep = SimReport {
        start_soc: sc.start_soc.round() as i64,
        min_vbat_mv: i64::MAX,
        min_engaged_target_ma: i64::MAX,
        ..Default::default()
    };

    let mut ht_hold_file = false;
    let mut engage_start_s: Option<f64> = None;
    let mut zero_sleep_streak = 0u32;
    let end_ms = now_ms + (sc.duration_s * 1000.0) as u64;
    let mut prev_dt_ms = 500u64;

    while now_ms <= end_ms {
        let sim_s = (now_ms - 10_000) as f64 / 1000.0;
        let (batt, adp_mw, cpa_mw, plc_on, plc_st, ks, usb_on) =
            plant.step_physics(prev_dt_ms, now_ms, sim_s, sc);

        rep.max_vbat_mv = rep.max_vbat_mv.max(batt.vbat_mv);
        rep.min_vbat_mv = rep.min_vbat_mv.min(batt.vbat_mv);
        rep.max_temp_01c = rep.max_temp_01c.max(batt.batt_temp);
        rep.max_core_temp_01c = rep.max_core_temp_01c.max(plant.core_temp_01c.round() as i64);
        rep.end_soc = batt.ui_soc;

        let tfg_stat = if sc.tfg_model {
            plant.tfg_seq = plant.tfg_seq.saturating_add(1);
            let t = plant.tfg_temp_01c.round() as i64;
            rep.max_tfg_01c = rep.max_tfg_01c.max(t);
            if t >= 800 {
                rep.tfg_over_80c_ticks += 1;
            }
            Some(TfgStat {
                ok: true,
                temp_01c: Temp01C(t),
                seq: plant.tfg_seq,
            })
        } else {
            None
        };

        let obs = TickObs {
            now_ms,
            usb_online: Some(usb_on),
            batt: Some(batt),
            adapter_power: adp_mw,
            cpa_power: cpa_mw,
            adapter_imax: 0,
            ufcs_raw_stat: None,
            warm_stat: sc.warm_stat,
            svooc_stat: sc.svooc_stat,
            tfg_stat,
            cvchg_loaded: sc.cvchg_loaded,
            plc_on,
            plc_status: plc_st,
            ht_hold_exists: ht_hold_file,
            kernel_safety: ks,
            health: None,
        };

        let pre_eff_cap = engine.effective_cap_ma();
        let out = engine.step_tick(&obs);
        rep.ticks += 1;
        rep.sim_secs = sim_s;

        // Universal declarative hardware invariants checked on EVERY tick
        let snap = engine.state_snapshot();
        if !snap.engaged {
            assert_eq!(snap.target_ma, 0, "disengaged state must report TARGET_MA=0");
        }
        let eff_cap = pre_eff_cap.max(engine.effective_cap_ma());

        // Apply declarative DesiredHw directly to the physical plant
        plant.chg_disabled = out.hw.chg_disable;
        ht_hold_file = out.hw.ht_hold;
        if out.hw.hooks.ladder {
            rep.saw_ladder_hook_on = true;
        }
        if engine.is_failsafe_latched() {
            assert!(out.hw.chg_disable, "failsafe_latched must assert CHG_DISABLE");
            assert!(
                !out.hw.hooks.any_kernel_hook(),
                "all kernel hooks must be disabled during failsafe_latched"
            );
        }
        match out.hw.control {
            ControlOut::Released { .. } => {
                plant.forces_active = false;
                if engine.active().is_some_and(|a| a.proto == FastProto::Svooc)
                    && obs.kernel_safety.vote.as_ref().is_some_and(|v| v.hard_stop)
                {
                    assert!(
                        !out.hw.hooks.svooc_full && !out.hw.hooks.svooc_warm,
                        "SVOOC KernelSafety hard-stop release must disable svooc hooks: {:?}",
                        out.hw.hooks
                    );
                    rep.saw_svooc_safety_release = true;
                }
            }
            ControlOut::AdspAssist { .. } => {
                plant.forces_active = false;
            }
            ControlOut::Active { proto, bus_ma, .. } => {
                assert!(bus_ma >= 0, "Active bus_ma must never be negative: {}", bus_ma);
                if proto == FastProto::Svooc {
                    assert!(
                        bus_ma >= 300,
                        "SVOOC Active bus_ma {} must never drop below 300mA hardware minimum",
                        bus_ma
                    );
                    assert_eq!(
                        bus_ma % 100,
                        0,
                        "SVOOC bus_ma {} must be quantized to 100mA wire steps",
                        bus_ma
                    );
                    assert!(
                        !out.hw.hooks.full && !out.hw.hooks.ladder && !out.hw.hooks.pdo && !out.hw.hooks.warm,
                        "SVOOC active must keep UFCS/PPS hooks off: {:?}",
                        out.hw.hooks
                    );
                    assert!(
                        out.hw.hooks.svooc_full && out.hw.hooks.svooc_warm,
                        "SVOOC active must enable svooc_full & svooc_warm hooks: {:?}",
                        out.hw.hooks
                    );
                }
                if eff_cap > 0 {
                    assert!(
                        bus_ma <= eff_cap,
                        "Active bus_ma {} exceeds effective_cap {}",
                        bus_ma,
                        eff_cap
                    );
                }
                plant.forces_active = true;
                plant.enqueue_cmd(now_ms, bus_ma as f64, sc);
            }
        }

        let mut triggered_tr = false;
        for ev in &out.events {
            match ev {
                TickEvent::Csv(row) => match row.note.as_str() {
                    "FAILSAFE" => rep.failsafe_events += 1,
                    "FAILSAFE_BREAKER" => rep.failsafe_breaker = true,
                    "HARD_RED" => rep.hard_red_events += 1,
                    "EMERG" => rep.emerg_events += 1,
                    "CP_HEADROOM" => rep.cp_headroom_events += 1,
                    "HW_TRIP" => rep.hw_trip_events += 1,
                    "BUS_DROP" => rep.bus_drop_events += 1,
                    "REENGAGE" => rep.reengage_count += 1,
                    "HIGH_TEMP_RELEASE" => rep.high_temp_releases += 1,
                    "LOW_TEMP_HOLD" | "LOW_TEMP_RELEASE" => rep.low_temp_holds += 1,
                    "LOW_TEMP_RESUME" => rep.low_temp_resumes += 1,
                    "PLC_BYPASS" => rep.plc_holds += 1,
                    "PLC_RESUME" => rep.plc_resumes += 1,
                    "SOFT_CAP_LOCK" => rep.soft_cap_locked = true,
                    "HIGH_R_MODE" => rep.high_r_latched = true,
                    "TFG_PROTECT" => rep.tfg_protect_events += 1,
                    _ => {}
                },
                TickEvent::Log(msg) => {
                    if msg.starts_with("ENGAGE ") {
                        rep.engage_count += 1;
                        if engage_start_s.is_none() {
                            engage_start_s = Some(sim_s);
                        }
                    } else if msg.starts_with("FAILSAFE latch ") {
                        rep.failsafe_latches += 1;
                    } else if msg.starts_with("HIGH_TEMP_RESUME ") {
                        rep.high_temp_resumes += 1;
                    } else if msg.starts_with("PROTO_SWITCH ") {
                        rep.proto_switches += 1;
                    } else if msg.starts_with("TERMINATE") {
                        rep.terminated = true;
                    } else if msg.contains("cap invalid -> release") {
                        rep.saw_cap_invalid_release = true;
                    }
                }
                TickEvent::TimerReset(_) => {
                    triggered_tr = true;
                    rep.timer_reset_events += 1;
                }
                TickEvent::RearmGauge(_) => {}
            }
        }

        if let Some(a) = engine.active() {
            if a.last_win_voter == Some(VoteSource::KernelSafety) {
                rep.saw_kernel_safety_win = true;
            }
            if a.pid.dcir.high_r_mode {
                rep.high_r_latched = true;
            }
            if a.pid.ratchet.locked {
                rep.soft_cap_locked = true;
            }
            let ibus = engine.ibat_ibus().0;
            rep.peak_bus_ma = rep.peak_bus_ma.max(ibus);
            rep.min_engaged_target_ma = rep.min_engaged_target_ma.min(a.target.0);
            if rep.ramp_to_80pct_cap_s.is_none() && eff_cap > 0 {
                if let Some(t0) = engage_start_s {
                    if ibus >= eff_cap * 80 / 100 {
                        rep.ramp_to_80pct_cap_s = Some(sim_s - t0);
                    }
                }
            }
        }

        if triggered_tr {
            // Simulate 2s MMI disconnect + 3s UFCS renegotiation clearing adapter throttle
            plant.throttle_cleared_at_s = sim_s;
            plant.actual_bus_ma = 800.0;
            plant.cmd_queue.clear();
            plant.cmd_overshoot_ma = 0.0;
            now_ms += 5000;
            let (post_batt, _, _, _, _, _, _) =
                plant.step_physics(5000, now_ms, (now_ms - 10_000) as f64 / 1000.0, sc);
            let _ = engine.finish_timer_reset(Some(post_batt), now_ms, true, 2000, 3, sc.cvchg_loaded);
            prev_dt_ms = 500;
            zero_sleep_streak = 0;
            continue;
        }

        if let Some(code) = out.exit_code {
            rep.exit_code = Some(code);
            break;
        }

        if out.sleep_ms == 0 {
            zero_sleep_streak += 1;
            assert!(
                zero_sleep_streak <= 4,
                "infinite zero-sleep spin detected in step_tick at sim_s={:.1}",
                sim_s
            );
            prev_dt_ms = 200;
            now_ms += 200;
        } else {
            zero_sleep_streak = 0;
            prev_dt_ms = out.sleep_ms;
            now_ms += out.sleep_ms;
        }
    }

    rep.natural_uvlo_trips = plant.uvlo_trips;
    rep.cp_ovp_trips = plant.cp_ovp_trips;
    rep.final_phase = engine.phase_name();
    rep
}

#[test]
fn sim_01_op13_100w_ufcs_ramp_throttle_timer_reset_and_terminate() {
    let mut sc = SimScenario::base_op13(15, 100_000);
    sc.start_soc = 45.0;
    sc.start_temp_01c = 340.0;
    sc.duration_s = 1500.0;
    // Adapter throttles from 9100mA down to 7100mA at t=150s -> should trigger TIMER_RESET and recover!
    sc.disturbances.push(SimDisturbance {
        start_s: 150.0,
        end_s: 400.0,
        kind: DisturbanceKind::AdapterThrottle { cap_bus_ma: 7100.0 },
    });

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 1);
    assert!(
        rep.ramp_to_80pct_cap_s.is_some_and(|s| s <= 30.0),
        "100W UFCS must ramp to >=80% cap within 30s, got {:?}",
        rep.ramp_to_80pct_cap_s
    );
    assert!(
        rep.timer_reset_events >= 1,
        "100W UFCS adapter throttle must trigger TIMER_RESET, rep={:?}",
        rep
    );
    assert_eq!(rep.failsafe_events, 0, "healthy 100W UFCS must have 0 FAILSAFE");
    assert!(!rep.high_r_latched, "healthy 44mOhm cell must not latch high_r_mode");
    assert!(rep.max_vbat_mv <= 4575, "max_vbat={}mV exceeded safe envelope", rep.max_vbat_mv);
    assert!(rep.end_soc > rep.start_soc, "100W UFCS must gain SOC");
    assert!(rep.terminated, "must cleanly terminate full charge, rep={:?}", rep);
    assert_eq!(rep.final_phase, "done_full");
}

#[test]
fn sim_02_op13_55w_pps_healthy_ramp_and_cv_stability() {
    let mut sc = SimScenario::base_op13(8, 55_000);
    sc.start_soc = 55.0;
    sc.duration_s = 600.0;

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 1);
    assert!(
        rep.ramp_to_80pct_cap_s.is_some_and(|s| s <= 40.0),
        "55W PPS must ramp to >=80% cap within 40s (no PPS stepper stall), got {:?}",
        rep.ramp_to_80pct_cap_s
    );
    assert_eq!(rep.failsafe_events, 0, "healthy 55W PPS must have 0 FAILSAFE");
    assert!(!rep.high_r_latched, "healthy cell must not latch high_r_mode");
    assert!(rep.saw_ladder_hook_on, "55W PPS 4550mV must activate ladder_hook");
    assert!(rep.max_vbat_mv <= 4570, "max_vbat={}mV too high on 55W PPS", rep.max_vbat_mv);
    assert!(rep.end_soc > 75, "55W PPS should make strong SOC progress, got {}", rep.end_soc);
}

#[test]
fn sim_03_op13_33w_ufcs_relative_thresholds_no_spurious_tr() {
    let mut sc = SimScenario::base_op13(15, 33_000);
    sc.start_soc = 50.0;
    sc.duration_s = 400.0;

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 1);
    assert!(rep.peak_bus_ma >= 2800, "33W UFCS should reach ~3000mA, got {}", rep.peak_bus_ma);
    assert_eq!(rep.timer_reset_events, 0, "33W UFCS must never falsely trigger TIMER_RESET");
    assert_eq!(rep.failsafe_events, 0);
}

#[test]
fn sim_04_pkx110_1s_2to1_cp_55w_pps_scaling_and_zero_fp() {
    let mut sc = SimScenario::base_op13(8, 55_000);
    sc.model = "PKX110"; // 1S 2:1 CP, fv=4550, pps_sp=4540
    sc.cell_capacity_mah = 6260.0; // 1S pack capacity
    sc.base_r_mohm = 32.0; // healthy 1S cell DCIR (~64mOhm bus-equivalent)
    sc.start_soc = 55.0;
    sc.duration_s = 500.0;

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 1);
    assert!(rep.peak_bus_ma >= 4200, "1S 55W PPS should reach >=4200mA bus, got {}", rep.peak_bus_ma);
    assert_eq!(rep.failsafe_events, 0, "1S 55W PPS must have 0 FAILSAFE");
    assert!(!rep.high_r_latched, "healthy 1S cell must not false-positive high_r_mode");
    assert!(rep.max_vbat_mv <= 4560, "1S PKX110 max_vbat={}mV exceeded guard", rep.max_vbat_mv);
}

#[test]
fn sim_05_pjd110_low_fv_4470_and_plg110_mt6993_495_temp_boundary() {
    // 1. PJD110 (4470mV low-FV SKU): PPS setpoint=4460 < 4500mV must STILL enable ladder_hook
    //    and strictly respect its 4470mV ceiling.
    let mut sc_pjd = SimScenario::base_op13(8, 33_000);
    sc_pjd.model = "PJD110";
    sc_pjd.start_soc = 75.0;
    sc_pjd.duration_s = 400.0;
    let rep_pjd = run_closed_loop_sim(&sc_pjd);
    assert!(rep_pjd.saw_ladder_hook_on, "PJD110 low-FV PPS must activate ladder_hook");
    assert_eq!(rep_pjd.failsafe_events, 0);
    assert!(rep_pjd.max_vbat_mv <= 4480, "PJD110 max_vbat={}mV must respect 4470mV policy", rep_pjd.max_vbat_mv);

    // 2. PLG110 (MT6993 OVER_HIGH=500 -> warm_target=495): must release at 49.5°C before kernel 50.0°C kill
    //    and resume cleanly once cooled <= 47.5°C.
    let mut sc_mtk = SimScenario::base_op13(15, 80_000);
    sc_mtk.model = "PLG110";
    sc_mtk.cell_capacity_mah = 6000.0;
    sc_mtk.start_soc = 40.0;
    sc_mtk.start_temp_01c = 460.0;
    sc_mtk.ambient_temp_01c = 300.0;
    sc_mtk.duration_s = 260.0;
    sc_mtk.warm_stat = Some(WarmStat {
        u_ok: true,
        u_cap: true,
        u_act: true,
        u_orig: Temp01C(440),
        u_tgt: Temp01C(495),
        u_hi: Temp01C(500),
        ..Default::default()
    });
    sc_mtk.disturbances.push(SimDisturbance {
        start_s: 20.0,
        end_s: 85.0,
        kind: DisturbanceKind::ExternalHeatRate { d_temp_01c_per_s: 1.15 }, // heats past 49.5°C
    });
    sc_mtk.disturbances.push(SimDisturbance {
        start_s: 90.0,
        end_s: 230.0,
        kind: DisturbanceKind::ExternalHeatRate { d_temp_01c_per_s: -0.6 }, // cools below 47.5°C
    });
    let rep_mtk = run_closed_loop_sim(&sc_mtk);
    assert!(
        rep_mtk.high_temp_releases >= 1,
        "MT6993 must hand over to stock at 49.5°C, rep={:?}",
        rep_mtk
    );
    assert!(
        rep_mtk.high_temp_resumes >= 1,
        "MT6993 must resume after cooling <= 47.5°C, rep={:?}",
        rep_mtk
    );
}

#[test]
fn sim_06_op13_55w_pps_screen_on_heavy_shunt_no_10w_deadlock_and_bus_drop_recovery() {
    // Part A: Screen-on 15W shunt (~1800mA cell load) in Zone 1/2 must NOT deadlock target at 1200mA!
    let mut sc = SimScenario::base_op13(8, 55_000);
    sc.start_soc = 52.0;
    sc.duration_s = 220.0;
    sc.disturbances.push(SimDisturbance {
        start_s: 20.0,
        end_s: 120.0,
        kind: DisturbanceKind::ScreenLoad {
            i_sys_cell_ma: 1800.0,
            led_on: true,
        },
    });
    let rep = run_closed_loop_sim(&sc);
    assert!(
        rep.min_engaged_target_ma >= 1500,
        "screen-on heavy shunt must not deadlock target down to ~10W (1000-1200mA), got min_target={}mA",
        rep.min_engaged_target_ma
    );
    assert_eq!(rep.failsafe_events, 0);

    // Part B: Heavy load triggers VBUS collapse to 5V for 8s -> clean BUS_DROP + REENGAGE (no crash/lockout).
    let mut sc_drop = SimScenario::base_op13(8, 55_000);
    sc_drop.start_soc = 55.0;
    sc_drop.duration_s = 160.0;
    sc_drop.disturbances.push(SimDisturbance {
        start_s: 40.0,
        end_s: 52.0,
        kind: DisturbanceKind::ForceVbus5v,
    });
    let rep_drop = run_closed_loop_sim(&sc_drop);
    assert_eq!(rep_drop.bus_drop_events, 1, "5V VBUS collapse >=3.5s must emit BUS_DROP");
    assert!(rep_drop.reengage_count >= 1, "must cleanly RE-ENGAGE after VBUS returns");
    assert_eq!(rep_drop.failsafe_events, 0);
}

#[test]
fn sim_07_cold_battery_cool_mode_and_low_temp_hold_resume() {
    // 1. 17.5°C cool battery (Arrhenius cold DCIR ~1.66x -> ~100mOhm): cool_mode conservative ramp prevents OVP!
    let mut sc_cool = SimScenario::base_op13(15, 100_000);
    sc_cool.model = "RMX5010"; // GT7 Pro
    sc_cool.start_soc = 65.0;
    sc_cool.start_temp_01c = 175.0;
    sc_cool.ambient_temp_01c = 170.0;
    sc_cool.base_r_mohm = 60.0;
    sc_cool.duration_s = 250.0;
    let rep_cool = run_closed_loop_sim(&sc_cool);
    assert_eq!(
        rep_cool.failsafe_latches, 0,
        "17.5°C cool_mode must prevent FAILSAFE latch, rep={:?}",
        rep_cool
    );

    // 2. 13.0°C freezing battery: LOW_TEMP_HOLD until warmed >= 17.0°C, then engage cleanly!
    let mut sc_cold = SimScenario::base_op13(8, 55_000);
    sc_cold.start_soc = 50.0;
    sc_cold.start_temp_01c = 130.0;
    sc_cold.ambient_temp_01c = 180.0;
    sc_cold.duration_s = 200.0;
    sc_cold.disturbances.push(SimDisturbance {
        start_s: 15.0,
        end_s: 100.0,
        kind: DisturbanceKind::ExternalHeatRate { d_temp_01c_per_s: 0.8 },
    });
    let rep_cold = run_closed_loop_sim(&sc_cold);
    assert!(rep_cold.low_temp_holds >= 1, "temp < 15.0°C must enter LOW_TEMP_HOLD");
    assert!(rep_cold.low_temp_resumes >= 1, "temp >= 17.0°C must trigger LOW_TEMP_RESUME");
    assert!(rep_cold.engage_count >= 1, "must engage after low-temp resume");
}

#[test]
fn sim_08_aging_high_r_cell_and_two_trip_failsafe_breaker_handover() {
    // 1. Aging 115mOhm cell on 100W UFCS: 2RC DCIR detector latches HIGH_R_MODE early and prevents latch!
    let mut sc_aging = SimScenario::base_op13(15, 100_000);
    sc_aging.start_soc = 64.0;
    sc_aging.base_r_mohm = 115.0;
    sc_aging.duration_s = 300.0;
    let rep_aging = run_closed_loop_sim(&sc_aging);
    assert!(
        rep_aging.high_r_latched,
        "aging 115mOhm cell must latch HIGH_R_MODE via DCIR detector, rep={:?}",
        rep_aging
    );
    assert_eq!(
        rep_aging.failsafe_latches, 0,
        "aging cell protected by HIGH_R_MODE should avoid FAILSAFE latch, rep={:?}",
        rep_aging
    );

    // 2. Hardware runaway OVP fault (e.g. defective PMIC/cell pushing +380mV whenever charging):
    //    must trip FAILSAFE twice and permanently latch `failsafe_latched` circuit breaker to stock!
    let mut sc_fault = SimScenario::base_op13(8, 55_000);
    sc_fault.start_soc = 72.0;
    sc_fault.base_r_mohm = 80.0;
    sc_fault.duration_s = 120.0;
    sc_fault.disturbances.push(SimDisturbance {
        start_s: 5.0,
        end_s: 110.0,
        kind: DisturbanceKind::OvpSurge { extra_mv: 380.0 },
    });
    let rep_fault = run_closed_loop_sim(&sc_fault);
    assert_eq!(
        rep_fault.failsafe_latches, FAILSAFE_MAX_TRIPS as usize,
        "runaway OVP fault must latch exactly {} times then stop re-engaging, rep={:?}",
        FAILSAFE_MAX_TRIPS, rep_fault
    );
    assert!(rep_fault.failsafe_breaker, "must emit FAILSAFE_BREAKER event");
    assert_eq!(rep_fault.final_phase, "failsafe_latched");
}

#[test]
fn sim_09_plc_bypass_kernel_safety_cpa_drop_proto_switch_and_unplug() {
    let mut sc = SimScenario::base_op13(15, 100_000);
    sc.start_soc = 50.0;
    sc.duration_s = 260.0;
    sc.disturbances.push(SimDisturbance {
        start_s: 25.0,
        end_s: 40.0,
        kind: DisturbanceKind::KernelSafety {
            voter: "BTB_TEMP_OVER_VOTER",
            limit_ma: 2500,
        },
    });
    sc.disturbances.push(SimDisturbance {
        start_s: 55.0,
        end_s: 70.0,
        kind: DisturbanceKind::PlcBypass,
    });
    sc.disturbances.push(SimDisturbance {
        start_s: 95.0,
        end_s: 105.0,
        kind: DisturbanceKind::CpaPowerZero,
    });
    sc.disturbances.push(SimDisturbance {
        start_s: 130.0,
        end_s: 210.0,
        kind: DisturbanceKind::SwitchProto {
            proto: 8,
            power_mw: 55_000,
        },
    });
    sc.disturbances.push(SimDisturbance {
        start_s: 220.0,
        end_s: 260.0,
        kind: DisturbanceKind::Unplug,
    });

    let rep = run_closed_loop_sim(&sc);
    assert!(rep.saw_kernel_safety_win, "KernelSafety BTB voter must win Stage B arbitration");
    assert!(rep.plc_holds >= 1 && rep.plc_resumes >= 1, "PLC bypass must hold & resume");
    assert!(rep.saw_cap_invalid_release, "cpa_power=0 must trigger cap invalid -> release");
    assert!(rep.proto_switches >= 1, "direct 15->8 switch must be handled");
    assert_eq!(rep.exit_code, Some(0), "physical unplug must exit cleanly with code 0");
}

#[test]
fn sim_10_slow_gauge_4s_refresh_pps_safety_without_overvolt() {
    let mut sc = SimScenario::base_op13(8, 55_000);
    sc.start_soc = 76.0;
    sc.gauge_period_ms = 4000;
    sc.duration_s = 320.0;

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 1);
    assert_eq!(
        rep.failsafe_latches, 0,
        "4s slow_mode gauge must not cause FAILSAFE latch, rep={:?}",
        rep
    );
    assert!(
        rep.max_vbat_mv <= 4575,
        "4s slow_mode max_vbat={}mV exceeded safe envelope",
        rep.max_vbat_mv
    );
}

#[test]
fn sim_11_screen_off_heavy_background_load_no_10w_deadlock() {
    let mut sc = SimScenario::base_op13(8, 55_000);
    sc.start_soc = 78.0;
    sc.duration_s = 240.0;
    sc.disturbances.push(SimDisturbance {
        start_s: 45.0,
        end_s: 120.0,
        kind: DisturbanceKind::ScreenLoad {
            i_sys_cell_ma: 1800.0,
            led_on: false,
        },
    });
    let rep = run_closed_loop_sim(&sc);
    assert!(
        rep.min_engaged_target_ma >= 1800,
        "screen-off heavy background load must NOT deadlock PPS at 10W (1200mA), got min_target={}mA",
        rep.min_engaged_target_ma
    );
    assert_eq!(rep.failsafe_latches, 0, "load release rebound must not latch FAILSAFE");
    assert!(
        rep.max_vbat_mv <= 4575,
        "rebound max_vbat={}mV exceeded safe guard",
        rep.max_vbat_mv
    );
}

#[test]
fn sim_12_borderline_aging_82mohm_ohms_law_feedforward_smooth_glide() {
    let mut sc = SimScenario::base_op13(8, 55_000);
    sc.start_soc = 64.0;
    sc.base_r_mohm = 82.0;
    sc.duration_s = 320.0;
    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.failsafe_events, 0, "borderline 82mOhm cell must have 0 FAILSAFE");
    assert_eq!(rep.hard_red_events, 0, "borderline 82mOhm cell must glide smoothly with 0 HARD_RED");
    assert!(
        rep.max_vbat_mv <= 4565,
        "borderline 82mOhm max_vbat={}mV exceeded smooth CV bound",
        rep.max_vbat_mv
    );
}

#[test]
fn sim_13_post_failsafe_20mv_backoff_stabilizes_marginal_charger() {
    let mut sc = SimScenario::base_op13(8, 55_000);
    sc.start_soc = 70.0;
    sc.base_r_mohm = 95.0;
    sc.duration_s = 260.0;
    sc.disturbances.push(SimDisturbance {
        start_s: 15.0,
        end_s: 22.0,
        kind: DisturbanceKind::OvpSurge { extra_mv: 220.0 },
    });
    sc.disturbances.push(SimDisturbance {
        start_s: 23.0,
        end_s: 260.0,
        kind: DisturbanceKind::OvpSurge { extra_mv: 20.0 },
    });
    let rep = run_closed_loop_sim(&sc);
    assert_eq!(
        rep.failsafe_latches, 1,
        "post-FAILSAFE 20mV backoff + 80% cap must prevent 2nd FAILSAFE latch, rep={:?}",
        rep
    );
    assert!(!rep.failsafe_breaker, "stabilized session must not trip 2nd breaker");
    assert!(rep.end_soc > 74, "stabilized session must continue charging cleanly, got {}", rep.end_soc);
}

#[test]
fn sim_14_two_rc_slow_diffusion_cv_relaxation_and_clean_termination() {
    // High-SOC 100W UFCS with pronounced slow solid-phase diffusion (r2_frac=0.28, tau2=45s):
    // accumulated slow polarization must taper smoothly in CV without FAILSAFE and terminate cleanly.
    let mut sc = SimScenario::base_op13(15, 100_000);
    sc.start_soc = 72.0;
    sc.base_r_mohm = 56.0;
    sc.r2_frac = 0.28;
    sc.tau2_s = 45.0;
    sc.duration_s = 1200.0;

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.failsafe_events, 0, "slow-diffusion CV entry must have 0 FAILSAFE, rep={:?}", rep);
    assert!(
        rep.max_vbat_mv <= 4575,
        "slow-diffusion max_vbat={}mV exceeded safe CV envelope",
        rep.max_vbat_mv
    );
    assert!(rep.terminated, "slow-diffusion 2RC pack must cleanly terminate, rep={:?}", rep);
    assert_eq!(rep.final_phase, "done_full");
}

#[test]
fn sim_15_laggy_third_party_pps_adapter_transport_delay_stabilizes() {
    // Laggy 3rd-party 55W PPS (450ms transport lag, 480mA/s sluggish pullback, 8% overshoot)
    // paired with a 92mOhm aging pack: must stabilize without hitting the 2-trip circuit breaker.
    let mut sc = SimScenario::base_op13(8, 55_000);
    sc.start_soc = 68.0;
    sc.base_r_mohm = 92.0;
    sc.adapter = AdapterProfile::laggy_third_party_pps();
    sc.duration_s = 360.0;

    let rep = run_closed_loop_sim(&sc);
    assert!(
        !rep.failsafe_breaker,
        "laggy 3rd-party PPS on 92mOhm cell must stabilize before 2nd breaker, rep={:?}",
        rep
    );
    assert!(
        rep.failsafe_latches <= 1,
        "laggy PPS must have <=1 FAILSAFE latch, got {}",
        rep.failsafe_latches
    );
    assert!(rep.end_soc >= 75, "laggy PPS must continue charging cleanly, got {}", rep.end_soc);
}

#[test]
fn sim_16_core_ntc_thermal_lag_overshoot_damped_by_velocity_pi() {
    // Heavy 100W UFCS starting at 41.5°C with 16s Core-NTC lag and 2.5% CP loss:
    // ThermalState velocity-PI must anticipate core-driven NTC rise and avoid hitting 49.0°C release.
    let mut sc = SimScenario::base_op13(15, 100_000);
    sc.start_soc = 35.0;
    sc.start_temp_01c = 415.0;
    sc.ambient_temp_01c = 320.0;
    sc.thermal_cfg = ThermalPlantConfig {
        tau_core_ntc_s: 16.0,
        tau_amb_s: 450.0,
        cp_loss_frac: 0.03,
    };
    sc.duration_s = 420.0;

    let rep = run_closed_loop_sim(&sc);
    assert!(
        rep.max_core_temp_01c > rep.max_temp_01c,
        "2-node thermal model must exhibit core > NTC temperature gradient (core={}, ntc={})",
        rep.max_core_temp_01c,
        rep.max_temp_01c
    );
    assert_eq!(
        rep.high_temp_releases, 0,
        "velocity-PI must damp Core-NTC overshoot before high-temp release, rep={:?}",
        rep
    );
    assert_eq!(rep.failsafe_events, 0);
    assert!(
        rep.max_temp_01c <= 468,
        "NTC thermal overshoot {} (0.1C) exceeded damped bound around 45.0C target",
        rep.max_temp_01c
    );
}

#[test]
fn sim_17_noisy_async_fuel_gauge_no_false_high_r_on_healthy_cell() {
    // Healthy 44mOhm cell on 55W PPS with ±3mV / ±25mA triangular ADC noise
    // and 300ms async vbat/ibat register skew: must NOT false-positive HIGH_R_MODE or FAILSAFE.
    let mut sc = SimScenario::base_op13(8, 55_000);
    sc.start_soc = 56.0;
    sc.base_r_mohm = 44.0;
    sc.gauge_noise = GaugeNoiseConfig {
        seed: 0x51a7_c0de_1911,
        vbat_noise_mv: 3.0,
        ibat_noise_ma: 25.0,
        ibat_phase_skew_ms: 300,
    };
    sc.duration_s = 360.0;

    let rep = run_closed_loop_sim(&sc);
    assert!(!rep.high_r_latched, "noisy/async gauge on healthy 44mOhm cell must NOT false-positive HIGH_R_MODE");
    assert_eq!(rep.failsafe_events, 0, "noisy/async gauge must have 0 FAILSAFE, rep={:?}", rep);
    assert!(
        rep.ramp_to_80pct_cap_s.is_some_and(|s| s <= 45.0),
        "noisy/async gauge must still ramp fast, got {:?}",
        rep.ramp_to_80pct_cap_s
    );
}

#[test]
fn sim_18_cable_ir_drop_natural_uvlo_bus_drop_and_recovery() {
    // Poor high-resistance cable (420mOhm) + 9.6V-capped PPS adapter:
    // high current naturally drags phone-side VBUS below CP headroom -> physics-driven 5V UVLO ->
    // BUS_DROP + clean RE-ENGAGE without FAILSAFE.
    let mut sc = SimScenario::base_op13(8, 55_000);
    sc.start_soc = 60.0;
    sc.adapter = AdapterProfile::poor_cable_pps();
    sc.duration_s = 220.0;

    let rep = run_closed_loop_sim(&sc);
    assert!(
        rep.natural_uvlo_trips >= 1,
        "420mOhm poor cable at high PPS current must trigger physics-based UVLO, rep={:?}",
        rep
    );
    assert!(
        rep.bus_drop_events >= 1,
        "natural 5V UVLO >=3.5s must trigger debounced BUS_DROP, rep={:?}",
        rep
    );
    assert!(
        rep.reengage_count >= 1,
        "must cleanly RE-ENGAGE after UVLO clears, rep={:?}",
        rep
    );
    assert_eq!(rep.failsafe_events, 0);
}

#[test]
fn sim_19_pkb110_1s_80w_svooc_ap_unstep_100ma_and_cv_stability() {
    // OPPO Find X8 (PKB110): 1S 2:1 CP, stock UFCS only 44W (4000mA) vs 80W SVOOC (7300mA).
    // With SVOOC_CV_ENABLE=1 + AP VOOCPHY hooks ready, SVOOC(14) must unlock 7300mA IBUS
    // (14.6A IBAT), quantize strictly in 100mA steps, keep UFCS/PPS hooks off, and glide into CV cleanly.
    let (_pol, mut cfg, _caps) = policy_and_config_for_model("PKB110");
    cfg.svooc_cv_enable = 1;
    let mut sc = SimScenario::base_op13(14, 80_000);
    sc.model = "PKB110";
    sc.cell_capacity_mah = 5520.0;
    sc.base_r_mohm = 20.0;
    sc.start_soc = 55.0;
    sc.start_temp_01c = 320.0;
    sc.duration_s = 360.0;
    sc.cfg_override = Some(cfg);
    sc.svooc_stat = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 12,
        req_lvl: 0,
        cp_fault: 0,
        curr_patched: 0,
        full_blocked: 0,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        ap_fast: true,
        pcc_bypass: false,
        vphy_warm_act: true,
        ..Default::default()
    });

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 1, "PKB110 AP VOOCPHY must engage SVOOC(14), rep={:?}", rep);
    assert!(
        rep.peak_bus_ma >= 6800 && rep.peak_bus_ma <= 7300,
        "PKB110 80W SVOOC must exceed 44W UFCS (4000mA) and reach ~7300mA IBUS, peak={}",
        rep.peak_bus_ma
    );
    assert_eq!(rep.failsafe_events, 0, "100mA SVOOC CV must not trigger FAILSAFE, rep={:?}", rep);
    assert_eq!(rep.bus_drop_events, 0);
    assert!(rep.end_soc > rep.start_soc + 10);
}

#[test]
fn sim_20_phz110_2s_100w_svooc_cp_fault_clamp_and_495_ht_handover() {
    // OPPO Find X7 (PHZ110): 2S 1:1, 33W UFCS (3000mA) vs 100W SVOOC (9100mA).
    // Part A: Verify 100W SVOOC ramps past 8000mA and hands over cleanly at 49.5°C (vooc_high_temp=500 -> 495).
    let (_pol, mut cfg, _caps) = policy_and_config_for_model("PHZ110");
    cfg.svooc_cv_enable = 1;
    let mut sc = SimScenario::base_op13(14, 100_000);
    sc.model = "PHZ110";
    sc.cell_capacity_mah = 2500.0;
    sc.base_r_mohm = 36.0;
    sc.start_soc = 30.0;
    sc.start_temp_01c = 380.0;
    sc.duration_s = 140.0;
    sc.cfg_override = Some(cfg.clone());
    sc.svooc_stat = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 25,
        req_lvl: 0,
        cp_fault: 0,
        curr_patched: 0,
        full_blocked: 0,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        ap_fast: true,
        pcc_bypass: false,
        vphy_warm_act: true,
        ..Default::default()
    });
    sc.disturbances.push(SimDisturbance {
        start_s: 40.0,
        end_s: 110.0,
        kind: DisturbanceKind::ExternalHeatRate { d_temp_01c_per_s: 2.4 },
    });

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 1);
    assert!(
        rep.peak_bus_ma >= 8000 && rep.peak_bus_ma <= 9100,
        "PHZ110 100W SVOOC must exceed 33W UFCS (3000mA) and reach >=8000mA IBUS, peak={}",
        rep.peak_bus_ma
    );
    assert!(
        rep.high_temp_releases >= 1,
        "SVOOC must cleanly release at 49.5°C before 50.0°C vooc_high_temp, rep={:?}",
        rep
    );
    assert_eq!(rep.failsafe_events, 0);

    // Part B: Slave CP fault (cp_fault=30 -> 3000mA) must cap SVOOC output <= 3000mA immediately.
    let mut sc_fault = SimScenario::base_op13(14, 100_000);
    sc_fault.model = "PHZ110";
    sc_fault.cell_capacity_mah = 2500.0;
    sc_fault.start_soc = 35.0;
    sc_fault.duration_s = 60.0;
    sc_fault.cfg_override = Some(cfg);
    sc_fault.svooc_stat = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 25,
        req_lvl: 30,
        cp_fault: 30,
        curr_patched: 5,
        full_blocked: 0,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        ap_fast: true,
        pcc_bypass: false,
        vphy_warm_act: true,
        ..Default::default()
    });
    let rep_f = run_closed_loop_sim(&sc_fault);
    assert_eq!(rep_f.engage_count, 1);
    assert!(
        rep_f.peak_bus_ma <= 3000,
        "slave CP fault (cp_fault=30) must hard-clamp SVOOC IBUS <= 3000mA, got {}",
        rep_f.peak_bus_ma
    );
}

#[test]
fn sim_21_op13_adsp_svooc_fail_closed_ap_and_adsp_assist() {
    // OnePlus 13 (PJZ110) uses Qualcomm ADSP VOOCPHY (`has_ap_voocphy == false`, `ap_voocphy_known_adsp == true`).
    // Part A: With SVOOC_CV_ENABLE=0 (default), must remain stock bypass (`idle`).
    let (_pol, cfg_off, _caps) = policy_and_config_for_model("PJZ110");
    let mut sc_off = SimScenario::base_op13(14, 100_000);
    sc_off.duration_s = 30.0;
    sc_off.cfg_override = Some(cfg_off.clone());
    let rep_off = run_closed_loop_sim(&sc_off);
    assert_eq!(rep_off.engage_count, 0);
    assert_eq!(rep_off.final_phase, "idle");

    // Part B: With SVOOC_CV_ENABLE=1 and svooc_stat ap_seen > 0, ADSP PJZ110 must STILL NEVER engage AP
    // `Active(Svooc)` (0 engage_count, 0 svooc_ibus_ma/FV_MAX override), and instead route cleanly into
    // `AdspVoocAssist` (`adsp_assist`) thermal/warm assist!
    let mut cfg = cfg_off;
    cfg.svooc_cv_enable = 1;
    let mut sc = SimScenario::base_op13(14, 100_000);
    sc.duration_s = 60.0;
    sc.cfg_override = Some(cfg);
    sc.svooc_stat = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 5,
        req_lvl: 0,
        cp_fault: 0,
        curr_patched: 0,
        full_blocked: 0,
        warm_cap: false,
        warm_act: false,
        warm_orig: Temp01C(0),
        warm_tgt: Temp01C(0),
        warm_hi: Temp01C(0),
        ap_fast: false,
        pcc_bypass: false,
        vphy_warm_act: false,
        ..Default::default()
    });
    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 0, "ADSP PJZ110 must never enter AP Active(Svooc), rep={:?}", rep);
    assert_eq!(rep.final_phase, "adsp_assist");
}

#[test]
fn sim_22_svooc_zoh_500ms_2000ms_and_kernel_safety_hard_stop() {
    // Part A: Accelerated 500ms ZOH + 150ms adapter TX lag on PCC flagship (PLG110, 1S 80W SVOOC)
    // must maintain smooth CV without FAILSAFE, and release cleanly on KernelSafety hard-stop (0mA).
    let (_pol, mut cfg, _caps) = policy_and_config_for_model("PLG110");
    cfg.svooc_cv_enable = 1;
    let mut sc = SimScenario::base_op13(14, 80_000);
    sc.model = "PLG110";
    sc.cell_capacity_mah = 6500.0;
    sc.base_r_mohm = 20.0;
    sc.start_soc = 78.0;
    sc.start_temp_01c = 340.0;
    sc.duration_s = 220.0;
    sc.cfg_override = Some(cfg.clone());
    sc.svooc_stat = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 20,
        req_lvl: 73,
        cp_fault: 0,
        curr_patched: 4,
        full_blocked: 0,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        ap_fast: true,
        pcc_bypass: true,
        vphy_warm_act: true,
        ..Default::default()
    });
    sc.disturbances.push(SimDisturbance {
        start_s: 80.0,
        end_s: 95.0,
        kind: DisturbanceKind::KernelSafety {
            voter: "BTB_TEMP_OVER_VOTER",
            limit_ma: 0,
        },
    });

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 1, "PLG110 PCC AP-VOOCPHY must engage SVOOC, rep={:?}", rep);
    assert!(
        rep.saw_kernel_safety_win,
        "BTB_TEMP_OVER_VOTER=0 must win Stage B arbitration, rep={:?}",
        rep
    );
    assert!(
        rep.saw_svooc_safety_release,
        "SVOOC hard-stop (0mA) must emit ControlOut::Released with hooks off, rep={:?}",
        rep
    );
    assert_eq!(rep.failsafe_events, 0, "500ms ZOH SVOOC CV must not trip FAILSAFE, rep={:?}", rep);
    assert_eq!(rep.failsafe_latches, 0);

    // Part B: Degraded 2000ms ZOH (stock unaccelerated `ap_event`, ap_fast=false) must still stay
    // bounded without failsafe latch or breaker trip.
    let mut sc_deg = SimScenario::base_op13(14, 80_000);
    sc_deg.model = "PLG110";
    sc_deg.cell_capacity_mah = 6500.0;
    sc_deg.base_r_mohm = 20.0;
    sc_deg.start_soc = 75.0;
    sc_deg.start_temp_01c = 340.0;
    sc_deg.duration_s = 180.0;
    sc_deg.adapter = AdapterProfile::svooc_degraded_zoh_2s();
    sc_deg.cfg_override = Some(cfg);
    sc_deg.svooc_stat = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 20,
        req_lvl: 73,
        cp_fault: 0,
        curr_patched: 4,
        full_blocked: 0,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        ap_fast: false,
        pcc_bypass: true,
        vphy_warm_act: true,
        ..Default::default()
    });
    let rep_deg = run_closed_loop_sim(&sc_deg);
    assert_eq!(rep_deg.engage_count, 1);
    assert_eq!(
        rep_deg.failsafe_latches, 0,
        "even degraded 2000ms ZOH SVOOC must not latch FAILSAFE, rep={:?}",
        rep_deg
    );
    assert!(!rep_deg.failsafe_breaker);
}

#[test]
fn sim_23_150w_ufcs_tfg_readonly_soft_derate_prevents_80c_cutoff() {
    // OnePlus 13 (PJZ110) + 150W UFCS (13636mA): simulates the real protection-board T_FG I²R spike
    // while batt_temp stays ~38-43°C. Read-only T_FG monitoring must smoothly pull back around
    // 74-76°C so T_FG never hits OEM's 80.0°C TFG_VOTER 6-tick hard-disconnect cutoff.
    let (_pol, mut cfg, _caps) = policy_and_config_for_model("PJZ110");
    cfg.cap_max = 13_700;
    cfg.thermal_target = 480; // high batt_temp target so only T_FG protects the protection board
    let mut sc = SimScenario::base_op13(15, 150_000);
    sc.start_soc = 35.0;
    sc.start_temp_01c = 370.0;
    sc.duration_s = 180.0;
    sc.tfg_model = true;
    sc.cfg_override = Some(cfg);

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 1);
    assert!(
        rep.peak_bus_ma >= 11_000,
        "150W UFCS must initially ramp past 11A before T_FG climbs, peak={}",
        rep.peak_bus_ma
    );
    assert!(
        rep.tfg_protect_events >= 1,
        "read-only T_FG guard must engage around 72-75°C, rep={:?}",
        rep
    );
    assert!(
        rep.max_tfg_01c < 800,
        "proactive T_FG smooth derate must hold strictly below 80.0°C TFG_VOTER cutoff, max_tfg={}",
        rep.max_tfg_01c
    );
    assert_eq!(rep.tfg_over_80c_ticks, 0);
    assert_eq!(rep.failsafe_events, 0);
    assert_eq!(rep.bus_drop_events, 0);
    assert!(rep.end_soc > rep.start_soc + 15);
}

#[test]
fn sim_24_1s_aging_high_path_r_svooc_cp_headroom_and_hw_trip_convergence() {
    // Part A: PKG110 (OnePlus Ace 5, 1S 2:1 CP) aging pack (SOH 80%, 4065mAh, R_cell=44mOhm,
    // high external bus-referred path R=130mOhm, stock 10.0V CP VBUS_OVP).
    // Proactive CP_HEADROOM must hold VBUS smoothly below 9.85V with 0 CP OVP trips & 0 FAILSAFE!
    let (_pol, mut cfg, _caps) = policy_and_config_for_model("PKG110");
    cfg.svooc_cv_enable = 1;
    let sv_ok = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 20,
        req_lvl: 73,
        cp_fault: 0,
        curr_patched: 10,
        full_blocked: 0,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        ap_fast: true,
        pcc_bypass: false,
        vphy_warm_act: true,
        txbuff_ok: true,
        ..Default::default()
    });
    let mut sc_a = SimScenario::base_op13(14, 80_000);
    sc_a.model = "PKG110";
    sc_a.cell_capacity_mah = 4065.0;
    sc_a.base_r_mohm = 44.0;
    sc_a.cp_ext_r_mohm = 130.0;
    sc_a.cp_vbus_ovp_mv = 9950.0;
    sc_a.start_soc = 28.0;
    sc_a.start_temp_01c = 385.0;
    sc_a.duration_s = 240.0;
    sc_a.cfg_override = Some(cfg.clone());
    sc_a.svooc_stat = sv_ok;

    let rep_a = run_closed_loop_sim(&sc_a);
    assert_eq!(rep_a.engage_count, 1, "aging 1S SVOOC must engage cleanly, rep={:?}", rep_a);
    assert!(
        rep_a.cp_headroom_events >= 1,
        "high external path R must trigger proactive CP_HEADROOM before 9.95V CP OVP, rep={:?}",
        rep_a
    );
    assert_eq!(
        rep_a.cp_ovp_trips, 0,
        "proactive CP_HEADROOM must prevent 9.95V CP VBUS_OVP oscillation, rep={:?}",
        rep_a
    );
    assert_eq!(rep_a.hw_trip_events, 0);
    assert_eq!(rep_a.failsafe_events, 0);
    assert!(rep_a.end_soc >= 42, "must sustain smooth ~50W charging, got {}%", rep_a.end_soc);

    // Part B: Unknown / tighter CP hardware OVP at 9.65V (below proactive 9.85V vbus_soft_max).
    // HwTripDetector must catch the 11V rail spike + 0V collapse, derate immediately via SoftRatchet,
    // and converge cleanly within <= 2 hardware trips instead of oscillating 24 times!
    let mut sc_b = sc_a;
    sc_b.cp_vbus_ovp_mv = 9650.0;
    let rep_b = run_closed_loop_sim(&sc_b);
    assert!(
        rep_b.hw_trip_events >= 1 && rep_b.hw_trip_events <= 2,
        "tighter 9.65V CP OVP must converge in 1..=2 HwTrip events, rep={:?}",
        rep_b
    );
    assert!(
        rep_b.cp_ovp_trips <= 2,
        "must stop oscillating within <=2 hardware trips, rep={:?}",
        rep_b
    );
    assert_eq!(rep_b.failsafe_events, 0);
    assert!(rep_b.end_soc >= 38, "must continue stable derated charging, got {}%", rep_b.end_soc);
}

#[test]
fn sim_25_2s_ufcs_11v_spike_collapse_derates_without_secondary_failsafe() {
    // Models GT7Pro 2S UFCS cold/high-R 11V open-circuit rail spike + partial collapse (~7V, ~0A):
    // HwTripDetector must catch the spike+collapse, derate immediately, and keep ir_drop_hold active
    // so recovery does not blindly overshoot into FAILSAFE.
    let mut sc = SimScenario::base_op13(15, 100_000);
    sc.start_soc = 56.0;
    sc.start_temp_01c = 200.0;
    sc.base_r_mohm = 72.0;
    sc.duration_s = 120.0;
    sc.disturbances.push(SimDisturbance {
        start_s: 35.0,
        end_s: 37.5,
        kind: DisturbanceKind::CpSpikeTransient {
            spike_vbus_mv: 10_945.0,
            collapse_vbus_mv: 6965.0,
        },
    });

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(
        rep.hw_trip_events, 1,
        "2S UFCS 11V rail spike + collapse to ~7V/0A must trigger HwTripDetector once, rep={:?}",
        rep
    );
    assert_eq!(
        rep.failsafe_events, 0,
        "HwTrip derate + ir_drop_hold must prevent secondary FAILSAFE overshoot, rep={:?}",
        rep
    );
    assert_eq!(rep.failsafe_latches, 0);
    assert!(rep.end_soc > rep.start_soc + 3);
}

#[test]
fn sim_26_pkx110_1s_high_soc_ufcs_no_coarse_overshoot_and_calm_ocv_recover() {
    // Part A: OnePlus 13T (PKX110, 1S 2:1 CP) 80W UFCS plugged in at 70% SOC with realistic
    // 55mOhm cell + transient load shunt pulling vbat briefly below eff.warn at 40..44s:
    // near-warn/high-SOC coarse guards (freshness + 1S lead cap + post-warn coarse pause)
    // must keep 0 FAILSAFE and 0 HARD_RED while maintaining smooth charging.
    let (_pol, cfg, _caps) = policy_and_config_for_model("PKX110");
    let mut sc = SimScenario::base_op13(15, 80_000);
    sc.model = "PKX110";
    sc.cell_capacity_mah = 5600.0;
    sc.base_r_mohm = 55.0;
    sc.start_soc = 70.0;
    sc.start_temp_01c = 365.0;
    sc.duration_s = 120.0;
    sc.adapter.transport_lag_ms = 250;
    sc.adapter.rise_slew_ma_s = 1200.0;
    sc.cfg_override = Some(cfg.clone());
    sc.disturbances.push(SimDisturbance {
        start_s: 40.0,
        end_s: 44.0,
        kind: DisturbanceKind::ScreenLoad {
            i_sys_cell_ma: 1400.0,
            led_on: true,
        },
    });

    let rep = run_closed_loop_sim(&sc);
    assert_eq!(rep.engage_count, 1, "PKX110 70% UFCS must engage cleanly, rep={:?}", rep);
    assert_eq!(
        rep.failsafe_events, 0,
        "1S high-SOC UFCS + shunt dip must not overshoot into FAILSAFE, rep={:?}",
        rep
    );
    assert_eq!(
        rep.hard_red_events, 0,
        "1S high-SOC UFCS + shunt dip must not hit HARD_RED, rep={:?}",
        rep
    );
    assert!(rep.end_soc >= 74, "must continue charging smoothly past 74%, got {}%", rep.end_soc);

    // Part B: Even under an external 180mV OVP surge forcing a FAILSAFE latch at 75% SOC
    // (where resting OCV ~4235mV > fixed 4200mV FAILSAFE_RECOVER_MV), calm-OCV recovery
    // must automatically unlock after 5s zero-current rest and resume derated charging.
    let mut sc_b = sc;
    sc_b.start_soc = 75.0;
    sc_b.disturbances.clear();
    sc_b.disturbances.push(SimDisturbance {
        start_s: 10.0,
        end_s: 16.0,
        kind: DisturbanceKind::OvpSurge { extra_mv: 180.0 },
    });
    let rep_b = run_closed_loop_sim(&sc_b);
    assert_eq!(rep_b.failsafe_latches, 1, "transient OVP surge should trigger 1 latch, rep={:?}", rep_b);
    assert!(
        rep_b.engage_count >= 2,
        "high-SOC calm-OCV recovery must re-engage after 5s zero-current rest instead of wedging, rep={:?}",
        rep_b
    );
    assert!(!rep_b.failsafe_breaker);
    assert_ne!(rep_b.final_phase, "failsafe");
}
