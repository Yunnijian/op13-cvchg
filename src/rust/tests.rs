// SPDX-License-Identifier: GPL-2.0-only
// Unit & integration test suite for cvchg (compiled only under `#[cfg(test)]`).

use crate::config::{
    check_conf_file, conf_update_keys, conf_write_default, conf_write_default_for_policy,
    load_config_and_policy, render_default_conf_for_policy, Config,
};
use crate::control::{
    compute_eff_thresholds, compute_eff_thresholds_full, compute_eff_thresholds_with_ladder,
    compute_failsafe_derate_cap, compute_pps_envelope as compute_pps_env_new,
    effective_temp_bounds, effective_temp_bounds_for_proto, eval_timer_reset_throttle,
    file_meta_sig, ibat_to_ibus_ma, need_ladder_hook, parse_kernel_safety_votes,
    parse_warm_stat, post_timer_reset_target, should_conservative_engage,
    thermal_anti_windup_margin, timer_reset_floor, timer_reset_peak_drop_req,
    timer_reset_poll_should_break, CandidateKind, ChargePhase, Controller, CvStage, EffThresholds,
    FastProto, FullTermOutcome, FullTermSample, FullTermTracker, GaugeTracker,
    KernelSafetyShadowTracker, PidState, PpsEnvContext, PpsEnvInput, RegInput, StageACandidate,
    StageBVotes, SustainedPeakTracker, ThermalInput, ThermalState, TickObs, TwoStageArbiter,
    VoteSource, COOL_TEMP_MAX_01C, FAILSAFE_MAX_TRIPS, HARD_RED_LOCK_EPISODES,
    HARD_RED_REPEAT_WINDOW_MS, HIGH_R_COARSE_CAP_MA, HIGH_SOC_GENTLE_COARSE_CAP_MA,
    LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C, PPS_HOLD_MAX_MS, PPS_PRE_WARN_HIGH_R_MARGIN_MV,
    PPS_PRE_WARN_MARGIN_MV, PPS_RAMP_SETTLE_MS, PPS_SAFE_CLAMP_NO_LADDER_MV, SHELL_GATE_OFF_01C,
    SHELL_GATE_ON_01C, SHELL_GATE_SVOOC_OFF_01C, SHELL_GATE_SVOOC_ON_01C,
    SUSTAINED_PEAK_WINDOW_MS, WIDE_R_MIN_DI_MA, WIDE_R_MOHM_THRESH,
};
use crate::device::{
    check_platform_support, find_elf64_defined_symbols, lookup_profile, parse_kmi_key,
    parse_ko_modversions, probe_cell_series_from_dt, probe_cell_series_from_ps, run_recon,
    select_ko_for_kernel, DevicePolicy, KoSelection, PlatformCaps, ProtoDisableMode, SocVendor,
};
use crate::netlink::uevent_is_power_supply;
use crate::power::{cap_for_proto_with_imax, cap_from_power};
use crate::service::{
    cgroup_needs_detach, ko_guard_signature, plan_ko_load, should_skip_insmod,
    wait_child_interruptible, KoLoadPlan,
};
use crate::sys::{
    classify_module_argv, clear_all_forces, clear_control_forces, find_shell_back_tz,
    get_device_model, has_other_service_in_tree, is_valid_cell_vbat_mv, normalize_dir,
    parse_tz_offset_hhmm, plc_bypass_status, read_adapter_imax, read_battery_log,
    set_disable_node, sync_protocol_disables, unix_to_civil_with_offset, BatteryLog, SysEnv,
    SysEnvOverrides, CONTROL_VOT_NODES, EXPECTED_KO_ABI, PROTO_DISABLE_NODES, VOT_NODES,
};
use crate::units::{BusMa, CellMa, CellMv, CellSeries, Temp01C};
use crate::webui::{dispatch_webui, read_ht_active_fast, validate_csv_name};
use std::collections::HashMap;
use std::fs;

#[derive(Clone, Copy, Default)]
struct PidStepContext {
    led_on: bool,
    cool_mode: bool,
    kernel_safety: Option<BusMa>,
}

#[derive(Clone, Copy, Debug)]
struct LegacyPidOut {
    adjust: i64,
    should_write: bool,
    target_current: i64,
    win_voter: VoteSource,
}

#[allow(clippy::too_many_arguments)]
fn compute_pps_envelope_with_ctx(
    eff: &EffThresholds,
    gauge: &GaugeTracker,
    chgtype: i64,
    vbat_mv: i64,
    ibat_ibus_ma: i64,
    soc: i64,
    discharging: bool,
    v_high_ok: bool,
    ctx: PpsEnvContext,
) -> i64 {
    let Some(proto) = FastProto::from_chgtype(chgtype) else {
        return 0;
    };
    compute_pps_env_new(PpsEnvInput {
        eff,
        gauge,
        proto,
        vbat: CellMv(vbat_mv),
        ibat_ibus: BusMa(ibat_ibus_ma),
        soc,
        discharging,
        v_high_ok,
        ctx,
    })
    .map(|v| v.0)
    .unwrap_or(0)
}

#[allow(clippy::too_many_arguments)]
fn compute_pps_envelope(
    eff: &EffThresholds,
    gauge: &GaugeTracker,
    chgtype: i64,
    vbat_mv: i64,
    ibat_ibus_ma: i64,
    soc: i64,
    discharging: bool,
    v_high_ok: bool,
) -> i64 {
    compute_pps_envelope_with_ctx(
        eff,
        gauge,
        chgtype,
        vbat_mv,
        ibat_ibus_ma,
        soc,
        discharging,
        v_high_ok,
        PpsEnvContext::default(),
    )
}

trait GaugeTestExt {
    fn update(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64);
    fn resync_baseline(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64);
}

impl GaugeTestExt for GaugeTracker {
    fn update(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64) {
        self.update_sample(CellMv(vbat_mv), CellMa(ibat_ma), CellSeries::S2, true, now_t);
        self.has_ibus_sample = false;
    }
    fn resync_baseline(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64) {
        self.resync_baseline_sample(CellMv(vbat_mv), CellMa(ibat_ma), CellSeries::S2, true, now_t);
        self.has_ibus_sample = false;
    }
}

trait PidTestExt {
    #[allow(clippy::too_many_arguments)]
    fn t_step_ctx_raw(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
        ctx: PidStepContext,
    ) -> LegacyPidOut;
    #[allow(clippy::too_many_arguments)]
    fn t_step_ctx(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
        ctx: PidStepContext,
    ) -> LegacyPidOut;
    #[allow(clippy::too_many_arguments)]
    fn t_step(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
    ) -> LegacyPidOut;
}

impl PidTestExt for PidState {
    #[allow(clippy::too_many_arguments)]
    fn t_step_ctx_raw(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
        ctx: PidStepContext,
    ) -> LegacyPidOut {
        let series = CellSeries::from_u8(cell_series).unwrap_or(CellSeries::S2);
        let out = self.step(&RegInput {
            cfg,
            eff,
            gauge,
            proto: FastProto::from_chgtype(chgtype).unwrap_or(FastProto::Ufcs),
            series,
            vbat: CellMv(vbat_mv),
            vbus_mv: if v_high_ok { 9000 } else { 5000 },
            ibat_ibus: BusMa(ibat_ibus_ma),
            soc,
            discharging,
            v_high_ok,
            cv_only,
            cap: BusMa(cap_current),
            tfg_protect: None,
            thermal_ceil: BusMa(ceiling),
            pps_env: (pps_env > 0).then_some(BusMa(pps_env)),
            kernel_safety: ctx.kernel_safety,
            dt_ms,
            target: BusMa(target_current),
            last_written: BusMa(last_written_ma),
            cool_mode: ctx.cool_mode,
        });
        LegacyPidOut {
            adjust: out.adjust,
            should_write: out.should_write,
            target_current: out.target_current.0,
            win_voter: out.win_voter,
        }
    }
    #[allow(clippy::too_many_arguments)]
    fn t_step_ctx(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
        ctx: PidStepContext,
    ) -> LegacyPidOut {
        let series = CellSeries::from_u8(cell_series).unwrap_or(CellSeries::S2);
        self.observe_dynamics(eff, gauge, series, CellMv(vbat_mv), v_high_ok, ctx.led_on);
        self.t_step_ctx_raw(
            cfg, eff, gauge, chgtype, cell_series, vbat_mv, ibat_ibus_ma, soc, discharging,
            v_high_ok, cv_only, cap_current, ceiling, dt_ms, pps_env, target_current,
            last_written_ma, ctx,
        )
    }
    #[allow(clippy::too_many_arguments)]
    fn t_step(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
    ) -> LegacyPidOut {
        self.t_step_ctx(
            cfg, eff, gauge, chgtype, cell_series, vbat_mv, ibat_ibus_ma, soc, discharging,
            v_high_ok, cv_only, cap_current, ceiling, dt_ms, pps_env, target_current,
            last_written_ma, PidStepContext::default(),
        )
    }
}
use std::os::unix::fs::PermissionsExt;
use std::path::PathBuf;

fn make_temp_env(name: &str) -> (PathBuf, SysEnv) {
    let base = std::env::temp_dir().join(format!(
        "cvchg_op13_test_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&base);
    let mod_dir = base.join("mod");
    let log_dir = mod_dir.join("logs");
    let vot_dir = base.join("vot");
    let batt_dir = base.join("batt");
    let common_dir = base.join("common");
    let param_dir = base.join("params");
    let thermal_dir = base.join("thermal");
    let export_dir = base.join("export");
    let ps_batt_dir = base.join("ps_batt");
    let dt_root = base.join("dt");
    let osrelease_file = base.join("osrelease");
    fs::create_dir_all(&log_dir).unwrap();
    fs::create_dir_all(&batt_dir).unwrap();
    fs::create_dir_all(&common_dir).unwrap();
    fs::create_dir_all(&param_dir).unwrap();
    fs::create_dir_all(thermal_dir.join("thermal_zone42")).unwrap();
    fs::create_dir_all(&export_dir).unwrap();
    fs::create_dir_all(&ps_batt_dir).unwrap();
    fs::create_dir_all(&dt_root).unwrap();
    fs::write(ps_batt_dir.join("voltage_max_design"), "9000000\n").unwrap();
    fs::write(
        &osrelease_file,
        "6.6.118-android15-8-gb1422e39c313-abogki552867473-4k\n",
    )
    .unwrap();
    fs::write(log_dir.join(".device_model"), "PJZ110\n").unwrap();

    for &v in VOT_NODES
        .iter()
        .chain(["PLC_FORCE_BUCK", "WIRED_CHARGING_DISABLE"].iter())
    {
        let vd = vot_dir.join(v);
        fs::create_dir_all(&vd).unwrap();
        fs::write(vd.join("force_active"), "0\n").unwrap();
        fs::write(vd.join("force_val"), "0\n").unwrap();
        fs::write(vd.join("status"), format!("{}: effective=0\n", v)).unwrap();
    }
    fs::write(
        vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER: en=1, v=9100\nUFCS_CURR: effective=9100\n",
    )
    .unwrap();
    fs::write(batt_dir.join("mmi_charging_enable"), "1\n").unwrap();
    fs::write(
        batt_dir.join("battery_log_head"),
        ",batt_temp,shell_temp,vbat_mv,vbat_min_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,notify_code,wired_ibus_ma,wired_vbus_mv,smooth_soc,led_on,fv_mv,fcc_ma,wired_icl_ma,mmi_chg,batt_soh,batt_rm,batt_fcc\n",
    )
    .unwrap();
    fs::write(
        batt_dir.join("battery_log_content"),
        ",385,372,4420,4418,-6800,62,64,1,15,0,3400,10800,64,1,4560,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    fs::write(common_dir.join("adapter_power"), "100000\n").unwrap();
    fs::write(common_dir.join("cpa_power"), "100000\n").unwrap();
    fs::write(common_dir.join("plc"), "status=2\n").unwrap();
    fs::write(common_dir.join("usb_online"), "1\n").unwrap();
    fs::write(thermal_dir.join("thermal_zone42/type"), "shell_back\n").unwrap();
    fs::write(thermal_dir.join("thermal_zone42/emul_temp"), "0\n").unwrap();
    fs::write(thermal_dir.join("thermal_zone42/temp"), "37200\n").unwrap();
    fs::write(base.join("modules"), "cvchg 45056 0 - Live 0x0\n").unwrap();
    fs::write(param_dir.join("full_hook"), "N\n").unwrap();
    fs::write(param_dir.join("ladder_hook"), "N\n").unwrap();
    fs::write(param_dir.join("warm_hook"), "0\n").unwrap();
    fs::write(param_dir.join("pdo_hook"), "N\n").unwrap();
    fs::write(param_dir.join("puc_stat"), "10 2 1 0 1 888 0 0\n").unwrap();
    fs::write(param_dir.join("full_stat"), "50 3 1\n").unwrap();
    fs::write(param_dir.join("warm_stat"), "1 1 1 440 1 0 0 0 20 2 0\n").unwrap();
    fs::write(param_dir.join("pdo_stat"), "1 456 24 0 10880 1 0 0 0\n").unwrap();
    fs::write(
        mod_dir.join("module.prop"),
        "id=cvchg\nversion=v2.1.0\nversionCode=110\n",
    )
    .unwrap();

    let env = SysEnv {
        conf_path: mod_dir.join("cvchg.conf"),
        mod_dir,
        log_dir,
        vot_dir,
        batt_dir: batt_dir.clone(),
        adp_file: common_dir.join("adapter_power"),
        cpa_file: common_dir.join("cpa_power"),
        mmi_file: batt_dir.join("mmi_charging_enable"),
        head_file: batt_dir.join("battery_log_head"),
        content_file: batt_dir.join("battery_log_content"),
        cvchg_param_dir: param_dir,
        usb_online_file: common_dir.join("usb_online"),
        plc_file: common_dir.join("plc"),
        thermal_root: thermal_dir,
        proc_modules: base.join("modules"),
        export_dir,
        ps_batt_dir,
        dt_root,
        osrelease_file,
        dry_run: false,
        env_overrides: SysEnvOverrides::all(),
    };
    assert!(conf_write_default(&env, false));
    (base, env)
}

#[test]
fn test_local_timezone_parser_and_civil_conversion() {
    assert_eq!(parse_tz_offset_hhmm("+0800"), Some(28800));
    assert_eq!(parse_tz_offset_hhmm("-0530"), Some(-19800));
    assert_eq!(parse_tz_offset_hhmm("+0000"), Some(0));
    assert_eq!(parse_tz_offset_hhmm("UTC"), None);
    assert_eq!(parse_tz_offset_hhmm("+1500"), None);
    assert_eq!(parse_tz_offset_hhmm("+0860"), None);

    // 2026-01-01 00:30:00 UTC -> 2026-01-01 08:30:00 UTC+8
    let ts = 1767227400u64;
    assert_eq!(unix_to_civil_with_offset(ts, 0), (2026, 1, 1, 0, 30, 0));
    assert_eq!(
        unix_to_civil_with_offset(ts, 28800),
        (2026, 1, 1, 8, 30, 0)
    );
    // 2026-01-01 00:30:00 UTC -> 2025-12-31 19:30:00 UTC-5
    assert_eq!(
        unix_to_civil_with_offset(ts, -18000),
        (2025, 12, 31, 19, 30, 0)
    );
}

#[test]
fn test_op13_power_cap_100w_150w_ufcs_and_55w_pps() {
    assert_eq!(cap_from_power(100_000), 9100);
    assert_eq!(cap_from_power(120_000), 10909);
    assert_eq!(cap_from_power(150_000), 13636);
    assert_eq!(cap_from_power(55_000), 5000);

    let ufcs_100 = cap_for_proto_with_imax(15, 100_000, 100_000, 13700, 5000, 9100).unwrap();
    assert_eq!(ufcs_100.cap_ma, 9100);
    // >100W head with stale 9100 DT cap: ignored so 150W isn't pinned at 9100
    let ufcs_150 = cap_for_proto_with_imax(15, 150_000, 150_000, 13700, 5000, 9100).unwrap();
    assert_eq!(ufcs_150.cap_ma, 13636);
    // 55W PPS capped by PPS_CAP_MAX=5000
    let pps = cap_for_proto_with_imax(8, 65_000, 55_000, 13700, 5000, 0).unwrap();
    assert_eq!(pps.cap_ma, 5000);
    // Low-UFCS / high-PPS devices (e.g. PKG110 CAP_MAX=3000, Find X8 CAP_MAX=4000):
    // PPS_CAP_MAX must NOT be clamped down by UFCS CAP_MAX
    let pps_pkg = cap_for_proto_with_imax(8, 55_000, 55_000, 3000, 5000, 0).unwrap();
    assert_eq!(pps_pkg.cap_ma, 5000);
    let pps_fx8 = cap_for_proto_with_imax(8, 55_000, 55_000, 4000, 5000, 0).unwrap();
    assert_eq!(pps_fx8.cap_ma, 5000);
    // Explicit PPS_CAP_MAX=3000 still caps PPS; pps_cap_max<=0 falls back to cap_max.min(5000)
    let pps_3k = cap_for_proto_with_imax(8, 55_000, 55_000, 9100, 3000, 0).unwrap();
    assert_eq!(pps_3k.cap_ma, 3000);
    let pps_fb = cap_for_proto_with_imax(8, 55_000, 55_000, 3000, 0, 0).unwrap();
    assert_eq!(pps_fb.cap_ma, 3000);
}

#[test]
fn test_op13_defaults_and_comment_preserving_update() {
    let (base, env) = make_temp_env("cfg");
    let cfg = Config::parse_file(&env.conf_path);
    assert!(cfg.validate().is_ok());
    // OnePlus 13 defaults: full_hook enabled by default
    assert_eq!(cfg.full_hook_enable, 1);
    assert_eq!(cfg.ladder_hook_enable, 1);

    // All protocols disabled rejected
    let mut bad = cfg.clone();
    bad.ufcs_enable = 0;
    bad.vooc_enable = 0;
    bad.pps_enable = 0;
    assert_eq!(bad.validate().unwrap_err().code, "all_protocols_disabled");
    assert!(!bad.enforce_protocol_safety());
    assert_eq!(bad.pps_enable, 1);

    // PPS setpoint > 4490 without ladder hook rejected; sanitize clamps to 4480mV on OP13
    let mut bad2 = cfg.clone();
    bad2.ladder_hook_enable = 0;
    bad2.pps_setpoint = 4550;
    assert_eq!(bad2.validate().unwrap_err().code, "pps_sp_needs_ladder");
    bad2.sanitize();
    assert_eq!(bad2.pps_setpoint, 4480);

    // Comment-preserving in-place update
    assert!(conf_update_keys(
        &env,
        &[
            "THERMAL_TARGET=435".to_string(),
            "BYPASS_FORCE_BUCK=1".to_string()
        ],
        false
    ));
    let txt = fs::read_to_string(&env.conf_path).unwrap();
    assert!(txt.contains("THERMAL_TARGET=435\n"));
    assert!(txt.contains("BYPASS_FORCE_BUCK=1\n"));
    assert!(txt.contains("# ---- 智能温控"));
    let reparsed = Config::parse_file(&env.conf_path);
    assert_eq!(reparsed.thermal_target, 435);
    assert_eq!(reparsed.bypass_force_buck, 1);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_conf_meta_sig_detects_change() {
    let (base, env) = make_temp_env("meta");
    let sig1 = file_meta_sig(&env.conf_path);
    assert!(sig1.is_some());
    assert!(conf_update_keys(
        &env,
        &["THERMAL_TARGET=430".to_string(), "CAP_MAX=9100".to_string()],
        false
    ));
    let sig2 = file_meta_sig(&env.conf_path);
    assert!(sig2.is_some());
    assert_ne!(sig1, sig2);
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_votable_idempotent_no_blind_write_storm() {
    let (base, env) = make_temp_env("idemp");
    let fa = env.vot_dir.join("UFCS_DISABLE/force_active");
    let fv = env.vot_dir.join("UFCS_DISABLE/force_val");
    // Set read-only 0444; since values are already 0/0, set_disable_node(0) must skip write & chmod
    fs::set_permissions(&fa, fs::Permissions::from_mode(0o444)).unwrap();
    fs::set_permissions(&fv, fs::Permissions::from_mode(0o444)).unwrap();
    assert!(set_disable_node(&env, "UFCS_DISABLE", 0));

    // Transition 0 -> 1 writes and leaves 0444
    assert!(set_disable_node(&env, "UFCS_DISABLE", 1));
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&fv).unwrap().trim(), "1");
    assert_eq!(fs::metadata(&fa).unwrap().permissions().mode() & 0o777, 0o444);

    // clear_all_forces resets UFCS_DISABLE back to 0/0 while respecting keep_chg_disable
    assert!(set_disable_node(&env, "CHG_DISABLE", 1));
    clear_all_forces(&env, true);
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "0");
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active"))
            .unwrap()
            .trim(),
        "1"
    );
    clear_all_forces(&env, false);
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active"))
            .unwrap()
            .trim(),
        "0"
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_shell_back_tz_cache_and_invalidation() {
    let (base, env) = make_temp_env("tzcache");
    let tz1 = find_shell_back_tz(&env).unwrap();
    assert!(tz1.ends_with("thermal_zone42"));
    assert!(env.shell_back_cache_file().is_file());

    // Second lookup uses cache and validates type
    let tz2 = find_shell_back_tz(&env).unwrap();
    assert_eq!(tz1, tz2);

    // Invalidate zone42 type and add zone99 -> cache self-heals
    fs::write(tz1.join("type"), "other_zone\n").unwrap();
    let z99 = env.thermal_root.join("thermal_zone99");
    fs::create_dir_all(&z99).unwrap();
    fs::write(z99.join("type"), "shell_back\n").unwrap();
    fs::write(z99.join("emul_temp"), "0\n").unwrap();
    let tz3 = find_shell_back_tz(&env).unwrap();
    assert!(tz3.ends_with("thermal_zone99"));
    assert_eq!(
        fs::read_to_string(env.shell_back_cache_file())
            .unwrap()
            .trim(),
        tz3.to_string_lossy()
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_insmod_crash_loop_guard() {
    let (base, env) = make_temp_env("koguard");
    let ko = env.mod_dir.join("bin/cvchg.ko");
    fs::create_dir_all(ko.parent().unwrap()).unwrap();
    fs::write(&ko, b"fake-ko-v1").unwrap();
    let guard = env.ko_guard_file();

    let sig1 = ko_guard_signature(&ko, "6.6.118-op13");
    assert!(!should_skip_insmod(&guard, &sig1));

    // Simulate panic before insmod returned
    fs::write(&guard, format!("{}\n", sig1)).unwrap();
    assert!(should_skip_insmod(&guard, &sig1));

    // After kernel OTA or module update, signature changes -> retries insmod
    let sig_new_kernel = ko_guard_signature(&ko, "6.6.119-op13");
    assert!(!should_skip_insmod(&guard, &sig_new_kernel));
    fs::write(&ko, b"fake-ko-v2-longer").unwrap();
    let sig_new_ko = ko_guard_signature(&ko, "6.6.118-op13");
    assert!(!should_skip_insmod(&guard, &sig_new_ko));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_plc_bypass_detection_sysfs_and_voter_fallback() {
    let (base, env) = make_temp_env("plc");
    assert_eq!(plc_bypass_status(&env), (false, "2".to_string()));
    fs::write(&env.plc_file, "status=3\n").unwrap();
    assert_eq!(plc_bypass_status(&env), (true, "3".to_string()));
    fs::write(&env.plc_file, "status=4\n").unwrap();
    assert_eq!(plc_bypass_status(&env), (true, "4".to_string()));
    fs::remove_file(&env.plc_file).unwrap();
    fs::write(
        env.vot_dir.join("WIRED_CHARGING_DISABLE/status"),
        "WIRED_CHARGING_DISABLE: PLC_VOTER: en=1, v=1\n",
    )
    .unwrap();
    assert_eq!(plc_bypass_status(&env), (true, "voter".to_string()));
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_thermal_velocity_pi_control() {
    let mut th = ThermalState::default();
    let mk = |temp: i64, now_ms: u64| ThermalInput {
        temp: Temp01C(temp),
        cap: BusMa(9100),
        floor: BusMa(910),
        target: Temp01C(450),
        now_ms,
        cv_only: false,
        discharging: false,
        v_high_ok: true,
        ibat_ibus: BusMa(6000),
        bypass_anti_windup: false,
    };
    let c1 = th.step(mk(380, 10_000));
    assert_eq!(c1, BusMa(9100));
    for step in 1..=5 {
        let ts = 10_000 + step * 5000;
        let temp = 380 + (step as i64) * 17; // 397..465
        th.step(mk(temp, ts));
    }
    assert!(th.ceil < 9100, "thermal ceiling must derate on overheat");
    assert!(th.pred >= 465, "predicted temp must extrapolate upward only");
}

#[test]
fn test_pid_and_pps_envelope_and_thresholds() {
    let cfg = Config::default();
    let eff_pps = compute_eff_thresholds(&cfg, 8);
    assert_eq!(eff_pps.setpoint, 4550);
    assert_eq!(eff_pps.ladder_mv, 4565);

    let eff_ufcs = compute_eff_thresholds(&cfg, 15);
    assert_eq!(eff_ufcs.setpoint, 4560);
    assert_eq!(eff_ufcs.ladder_mv, 4570);

    let mut g = GaugeTracker::default();
    g.update(4535, 3200, 1000);
    g.update(4548, 3200, 2000); // fresh, dv=+13 >= 10, 4548+13 >= 4550 -> pre-brake
    let env_ma = compute_pps_envelope(&eff_pps, &g, 8, 4548, 3200, 80, false, true);
    assert_eq!(env_ma, 2950);

    let mut pid = PidState::default();
    let out = pid.t_step(
        &cfg, &eff_pps, &g, 8, 2, 4548, 3200, 80, false, true, false, 5000, 5000, 1000,
        env_ma, 3500, 3500,
    );
    assert!(out.target_current <= env_ma);
    assert!(out.should_write);
}

#[test]
fn test_netlink_uevent_matcher_and_csv_validator() {
    let pkt = b"change@/devices/platform/usb\0ACTION=change\0SUBSYSTEM=power_supply\0POWER_SUPPLY_ONLINE=1\0";
    assert!(uevent_is_power_supply(pkt));
    let other = b"change@/devices/virtual/thermal\0SUBSYSTEM=thermal\0";
    assert!(!uevent_is_power_supply(other));

    assert!(validate_csv_name("cvchg-run-1700000000.csv"));
    assert!(validate_csv_name("cvchg-run-1700000000.csv.gz"));
    assert!(!validate_csv_name("../cvchg-run-1.csv"));
    assert!(!validate_csv_name("cvchg-run-abc.csv"));
}

#[test]
fn test_webui_end_to_end_all_commands() {
    let (base, env) = make_temp_env("webui");
    let blog = read_battery_log(&env).unwrap();
    assert_eq!(blog.vbat_mv, 4420);
    assert_eq!(blog.ibat_ma, 6800);
    assert!(!blog.discharging);
    assert_eq!(blog.charge_type, 15);
    assert_eq!(blog.batt_fcc, 5900);

    // status
    let (rc, out) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("RESULT=ok\n"));
    assert!(out.contains("DYN_CAP=9100\n"));
    assert!(out.contains("PACK_MW=60112\n"));
    assert!(out.contains("CFG_FULL_HOOK_ENABLE=1\n"));
    assert!(out.contains("PDO_STAT=1 456 24 0 10880 1 0 0 0\n"));

    // nodes & diag & logs
    let (rc, nodes) = dispatch_webui(&env, &["nodes".into()]);
    assert_eq!(rc, 0);
    assert!(nodes.contains("MMI=1\n"));
    assert!(nodes.contains("FAV=UFCS_CURR|0|0\n"));

    let (rc, logs) = dispatch_webui(&env, &["logs".into(), "50".into()]);
    assert_eq!(rc, 0);
    assert!(logs.contains("(暂无日志)"));

    // set_conf (protocol + bypass buck atomically synced under conf_lock)
    let (rc, out) = dispatch_webui(
        &env,
        &[
            "set_conf".into(),
            "THERMAL_TARGET=440".into(),
            "PPS_ENABLE=0".into(),
            "BYPASS_FORCE_BUCK=1".into(),
        ],
    );
    assert_eq!(rc, 0);
    assert!(out.contains("RESULT=ok\n"));
    assert!(out.contains("REPLUG_REQUIRED=1\n"));
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("PPS_DISABLE/force_val"))
            .unwrap()
            .trim(),
        "1"
    );
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("PLC_FORCE_BUCK/force_active"))
            .unwrap()
            .trim(),
        "1"
    );

    // set_hook rejects direct enable (=1), allows emergency disable (=0) & reset (=1)
    let (rc, out) = dispatch_webui(&env, &["set_hook".into(), "full".into(), "1".into()]);
    assert_eq!(rc, 1);
    assert!(out.contains("CODE=use_set_conf"));
    let (rc, _) = dispatch_webui(&env, &["set_hook".into(), "full".into(), "0".into()]);
    assert_eq!(rc, 0);

    // Write a 200-row CSV and verify diag, csv_read downsampling, export, csv_delete
    let csv_name = "cvchg-run-1735000000.csv";
    let mut csv_buf =
        String::from("epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n");
    for i in 0..200 {
        let ts = 1735000000 + i * 5;
        let soc = 20 + (i * 60 / 200);
        let vbat = 4200 + i;
        let ibat = 8000 - i * 20;
        let note = if i == 100 {
            "CV_ONLY"
        } else {
            "adj=1 err=20 int=5"
        };
        csv_buf.push_str(&format!(
            "{}.000000000,{},{},{},{},10800,15,{},{}\n",
            ts,
            soc,
            vbat,
            ibat,
            380 + (i / 10),
            ibat,
            note
        ));
    }
    fs::write(env.log_dir.join(csv_name), &csv_buf).unwrap();

    let (rc, diag) = dispatch_webui(&env, &["diag".into()]);
    assert_eq!(rc, 0);
    assert!(diag.contains(&format!("CSV={}|200\n", csv_name)));

    let (rc, out) = dispatch_webui(&env, &["csv_read".into(), csv_name.into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("ROWS=200\n"));
    assert!(out.contains("CV_ONLY_SOC=50\n"));
    let body = out.split("---BEGIN---\n").nth(1).unwrap();
    assert_eq!(body.lines().count(), 160);

    let (rc, exp) = dispatch_webui(&env, &["export".into(), "csv".into(), csv_name.into()]);
    assert_eq!(rc, 0);
    assert!(exp.contains("RESULT=ok\n"));
    assert!(env.export_dir.join(csv_name).is_file());

    let (rc, out) = dispatch_webui(&env, &["csv_delete".into(), csv_name.into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("RESULT=ok\n"));
    assert!(!env.log_dir.join(csv_name).exists());

    // Write a 1-row unengaged CSV and a 3-row valid CSV; csv_prune_empty only deletes the 1-row file
    let empty_csv = "cvchg-run-1735000001.csv";
    let valid_csv = "cvchg-run-1735000002.csv";
    fs::write(
        env.log_dir.join(empty_csv),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n1735000001.0,init,,,,,,,,start\n",
    )
    .unwrap();
    fs::write(
        env.log_dir.join(valid_csv),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n1735000002.0,init,,,,,,,,start\n1735000007.0,50,4200,3000,360,9000,15,3000,\n1735000012.0,50,4205,3000,361,9000,15,3000,\n",
    )
    .unwrap();
    let (rc, out) = dispatch_webui(&env, &["csv_prune_empty".into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("DELETED=1\n"));
    assert!(!env.log_dir.join(empty_csv).exists());
    assert!(env.log_dir.join(valid_csv).is_file());
    let _ = fs::remove_file(env.log_dir.join(valid_csv));

    // reset_conf restores defaults & releases protocol disables
    let (rc, out) = dispatch_webui(&env, &["reset_conf".into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("RESULT=ok\n"));
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("PPS_DISABLE/force_active"))
            .unwrap()
            .trim(),
        "0"
    );

    // clear_forces & unknown_cmd
    let (rc, _) = dispatch_webui(&env, &["clear_forces".into()]);
    assert_eq!(rc, 0);
    let (rc, out) = dispatch_webui(&env, &["nonexistent".into()]);
    assert_eq!(rc, 1);
    assert!(out.contains("CODE=unknown_cmd"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_other_service_excludes_ancestors_and_descendants() {
    let mut ppid = HashMap::new();
    ppid.insert(100, 1);
    ppid.insert(200, 100);
    ppid.insert(300, 200);
    assert!(!has_other_service_in_tree(300, &[200], &ppid));
    ppid.insert(301, 300);
    assert!(!has_other_service_in_tree(300, &[200, 301], &ppid));
    ppid.insert(400, 1);
    assert!(has_other_service_in_tree(300, &[200, 400], &ppid));
}

#[test]
fn test_classify_module_argv_and_trailing_slash() {
    assert_eq!(
        normalize_dir(PathBuf::from("/data/adb/modules/cvchg/")),
        PathBuf::from("/data/adb/modules/cvchg")
    );
    assert_eq!(normalize_dir(PathBuf::from("/")), PathBuf::from("/"));

    let md = "/data/adb/modules/cvchg/";
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "/data/adb/modules/cvchg/bin/cvchg".into(),
                "service".into()
            ]
        ),
        Some("service")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &["/data/adb/modules/cvchg/bin/cvchg".into(), "run".into()]
        ),
        Some("run")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &["/data/adb/modules/cvchg/bin/cvchg".into(), "wait".into()]
        ),
        Some("wait")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "/data/adb/modules/cvchg/bin/cvchg".into(),
                "service-daemon".into()
            ]
        ),
        None
    );
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "/data/adb/modules/cvchg/bin/cvchg".into(),
                "webui".into(),
                "status".into()
            ]
        ),
        None
    );
    assert_eq!(
        classify_module_argv(
            md,
            &["sh".into(), "/data/adb/modules/cvchg/service.sh".into()]
        ),
        Some("service")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "sh".into(),
                "-c".into(),
                "ps | grep /data/adb/modules/cvchg/service.sh".into()
            ]
        ),
        None
    );
}

#[test]
fn test_vbat_sanity_guard_and_op13_pps_no_ko_clamp() {
    assert!(is_valid_cell_vbat_mv(4420));
    assert!(!is_valid_cell_vbat_mv(8840));
    assert!(!is_valid_cell_vbat_mv(4420000));
    assert!(!is_valid_cell_vbat_mv(0));

    let cfg = Config::default(); // PPS_SETPOINT=4550
    let with_ko = compute_eff_thresholds_with_ladder(&cfg, 8, true);
    assert_eq!(with_ko.setpoint, 4550);
    let without_ko = compute_eff_thresholds_with_ladder(&cfg, 8, false);
    assert_eq!(without_ko.setpoint, PPS_SAFE_CLAMP_NO_LADDER_MV);
    assert_eq!(without_ko.setpoint, 4480);
    // UFCS stays untouched at 4560mV
    let ufcs_without_ko = compute_eff_thresholds_with_ladder(&cfg, 15, false);
    assert_eq!(ufcs_without_ko.setpoint, 4560);
}

#[test]
fn test_kmi_key_parsing_all_gki_generations() {
    assert_eq!(
        parse_kmi_key("6.6.118-android15-8-gb1422e39c313-abogki552867473-4k").as_deref(),
        Some("6.6-android15-8-4k")
    );
    assert_eq!(
        parse_kmi_key("6.12.69-android16-6-o-gd49c9d7602d2-4k").as_deref(),
        Some("6.12-android16-6-4k")
    );
    assert_eq!(
        parse_kmi_key("6.12.38-android16-5-ga8f88ad96df3-ab13929693-4k").as_deref(),
        Some("6.12-android16-5-4k")
    );
    assert_eq!(
        parse_kmi_key("6.1.141-android14-11-o-g46428f7c0bc7").as_deref(),
        Some("6.1-android14-11-4k")
    );
    assert_eq!(
        parse_kmi_key("6.18.21-android17-5-gf957accaf563-ab15926176-4k").as_deref(),
        Some("6.18-android17-5-4k")
    );
    assert_eq!(
        parse_kmi_key("6.12.69-android16-6-g12345-16k").as_deref(),
        Some("6.12-android16-6-16k")
    );
    assert_eq!(parse_kmi_key("6.6.118-custom-kernel"), None);
}

#[test]
fn test_multi_kmi_ko_routing_and_cross_major_guard() {
    let (base, env) = make_temp_env("ko_routing");
    let ko_dir = env.mod_dir.join("bin/ko");
    fs::create_dir_all(&ko_dir).unwrap();

    let k66 = ko_dir.join("6.6-android15-8-4k.ko");
    let k612 = ko_dir.join("6.12-android16-6-4k.ko");
    fs::write(&k66, b"dummy66").unwrap();
    fs::write(&k612, b"dummy612").unwrap();

    assert_eq!(
        select_ko_for_kernel(&env.mod_dir, "6.6.118-android15-8-gabc-4k"),
        KoSelection::MatchedKmi {
            path: k66,
            kmi: "6.6-android15-8-4k".into()
        }
    );
    assert_eq!(
        select_ko_for_kernel(&env.mod_dir, "6.12.69-android16-6-gdef-4k"),
        KoSelection::MatchedKmi {
            path: k612,
            kmi: "6.12-android16-6-4k".into()
        }
    );
    assert_eq!(
        select_ko_for_kernel(&env.mod_dir, "6.12.38-android16-5-gxyz-4k"),
        KoSelection::NoneAvailable {
            kmi: Some("6.12-android16-5-4k".into())
        }
    );

    // If real built 6.6 cvchg.ko is present in repo, verify cross-major rejection on 6.12
    let repo_ko = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("产物/cvchg/bin/cvchg.ko");
    if repo_ko.is_file() {
        fs::copy(&repo_ko, env.mod_dir.join("bin/cvchg.ko")).unwrap();
        let sel = select_ko_for_kernel(&env.mod_dir, "6.12.69-android16-5-gdef-4k");
        assert!(
            matches!(
                sel,
                KoSelection::MajorMismatch {
                    ref ko_ver,
                    ref kernel_ver,
                    ..
                } if ko_ver == "6.6" && kernel_ver == "6.12"
            ),
            "expected MajorMismatch, got {:?}",
            sel
        );
        let crcs = parse_ko_modversions(&fs::read(&repo_ko).unwrap());
        assert!(
            crcs.iter().any(|(n, c)| n == "module_layout" && *c != 0),
            "expected module_layout CRC from real cvchg.ko"
        );
        assert!(
            crcs.iter().any(|(n, c)| n == "register_kprobe" && *c != 0),
            "expected register_kprobe CRC from real cvchg.ko"
        );
        let syms = find_elf64_defined_symbols(
            &fs::read(&repo_ko).unwrap(),
            &["init_module", "cleanup_module", "nonexistent_symbol_xyz"],
        );
        assert_eq!(
            syms,
            vec![
                ("init_module", true),
                ("cleanup_module", true),
                ("nonexistent_symbol_xyz", false),
            ]
        );
    }
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_device_topology_fv_calibration_and_platform_gate() {
    let (base, env) = make_temp_env("device_topo");

    // 1. Calibrated 2S OnePlus 13
    assert_eq!(lookup_profile("PJZ110").unwrap().cell_series, 2);
    let d_op13 = DevicePolicy::resolve(&env, 0);
    assert_eq!(d_op13.cell_series, CellSeries::S2);
    assert_eq!(d_op13.soc_vendor, SocVendor::Qcom);
    assert_eq!(d_op13.kmi_key, "6.6-android15-8-4k");
    assert!(check_platform_support(&env).is_ok());

    // 2. Unknown 2S Oplus device whose power_supply/battery/voltage_max is live single-cell 4466mV,
    //    but Device Tree `oplus,batt_num` is big-endian 2 -> MUST resolve as 2S via DT!
    fs::write(env.device_model_cache_file(), "UNKNOWN2S\n").unwrap();
    let _ = fs::remove_file(env.ps_batt_dir.join("voltage_max_design"));
    fs::write(env.ps_batt_dir.join("voltage_max"), "4466000\n").unwrap();
    let dt_chg = env
        .dt_root
        .join("soc/qcom,pmic_glink/qcom,battery_charger");
    fs::create_dir_all(&dt_chg).unwrap();
    fs::write(dt_chg.join("oplus,batt_num"), [0u8, 0, 0, 2]).unwrap();
    assert_eq!(probe_cell_series_from_ps(&env.ps_batt_dir), None);
    assert_eq!(probe_cell_series_from_dt(&env).map(|(n, _)| n), Some(2));
    let d_dt2s = DevicePolicy::resolve(&env, 0);
    assert_eq!(d_dt2s.cell_series, CellSeries::S2);
    assert_eq!(d_dt2s.cell_series_source, "dt");

    // Verify DTBO-calibrated profiles (Qualcomm + MediaTek Dimensity 9300–9600)
    let p_op12 = lookup_profile("PJD110").unwrap();
    assert_eq!((p_op12.cell_series, p_op12.setpoint_mv, p_op12.pps_cap_max_ma), (2, 4470, 3000));
    let p_15t = lookup_profile("PLZ110").unwrap();
    assert_eq!((p_15t.cell_series, p_15t.setpoint_mv, p_15t.pps_no_ladder_clamp_mv), (1, 4550, 4530));
    let p_pad = lookup_profile("OPD2409").unwrap();
    assert_eq!((p_pad.cell_series, p_pad.setpoint_mv), (1, 4485));
    let p_pyb = lookup_profile("PYB110").unwrap();
    assert_eq!((p_pyb.cell_series, p_pyb.setpoint_mv), (2, 4560));

    // MediaTek Dimensity 9300 / 9400 / 9500 / 9600 spot checks
    let p_fx7 = lookup_profile("PHZ110").unwrap();
    assert_eq!((p_fx7.soc_vendor, p_fx7.cell_series, p_fx7.setpoint_mv, p_fx7.pps_cap_max_ma), (SocVendor::Mtk, 2, 4470, 3000));
    let p_ace5u = lookup_profile("PLC110").unwrap();
    assert_eq!((p_ace5u.soc_vendor, p_ace5u.cell_series, p_ace5u.setpoint_mv, p_ace5u.pps_cap_max_ma), (SocVendor::Mtk, 2, 4560, 3000));
    let p_gt7 = lookup_profile("RMX6688").unwrap();
    assert_eq!((p_gt7.soc_vendor, p_gt7.cell_series, p_gt7.setpoint_mv, p_gt7.calibrated), (SocVendor::Mtk, 1, 4550, true));
    let p_fx9p = lookup_profile("PLG110").unwrap();
    assert_eq!((p_fx9p.soc_vendor, p_fx9p.cell_series, p_fx9p.setpoint_mv), (SocVendor::Mtk, 1, 4550));
    let p_ace6u = lookup_profile("PMB110").unwrap();
    assert_eq!((p_ace6u.soc_vendor, p_ace6u.cell_series, p_ace6u.setpoint_mv, p_ace6u.pps_no_ladder_clamp_mv), (SocVendor::Mtk, 2, 4560, 4550));
    let p_fx10pm = lookup_profile("PMX110").unwrap();
    assert_eq!((p_fx10pm.soc_vendor, p_fx10pm.cell_series, p_fx10pm.setpoint_mv, p_fx10pm.pps_no_ladder_clamp_mv), (SocVendor::Mtk, 1, 4550, 4530));

    // Global invariants across all 59 BUILTIN_PROFILES (no duplicate models, valid voltage hierarchy)
    let mut seen_models = std::collections::HashSet::new();
    for p in crate::device::BUILTIN_PROFILES {
        assert!(seen_models.insert(p.model), "duplicate model in BUILTIN_PROFILES: {}", p.model);
        assert!(p.cell_series == 1 || p.cell_series == 2);
        assert!(p.setpoint_mv <= p.volt_max_mv && p.volt_max_mv < p.hard_red_mv && p.hard_red_mv < p.failsafe_mv);
        assert!(p.pps_no_ladder_clamp_mv <= p.pps_setpoint_mv && p.pps_setpoint_mv <= p.setpoint_mv);
        assert!(p.pps_cap_max_ma == 3000 || p.pps_cap_max_ma == 5000);
        assert!(p.calibrated, "all built-in profiles must be DTBO-calibrated: {}", p.model);
    }

    // 3. Unknown 1S Si/C device with DT oplus,batt_num=1 and 4480 mV factory FV
    let _ = fs::remove_file(env.batt_num_cache_file());
    fs::write(env.device_model_cache_file(), "UNKNOWN1S\n").unwrap();
    fs::write(dt_chg.join("oplus,batt_num"), [0u8, 0, 0, 1]).unwrap();
    fs::write(
        &env.content_file,
        ",385,372,4420,4418,-6800,62,64,1,15,0,3400,10800,64,1,4480,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let d_1s = DevicePolicy::resolve(&env, 0);
    assert_eq!(d_1s.cell_series, CellSeries::S1);
    assert_eq!(d_1s.cell_series_source, "dt");
    assert_eq!(d_1s.factory_fv, Some(CellMv(4480)));
    assert_eq!(d_1s.pps_no_ladder_clamp, CellMv(4460));

    let conf_1s = render_default_conf_for_policy(&d_1s);
    assert!(conf_1s.contains("SETPOINT=4480\n"));
    assert!(conf_1s.contains("FAILSAFE=4495\n"));

    // Explicit conf override forces 2S
    let d_ov = DevicePolicy::resolve(&env, 2);
    assert_eq!(d_ov.cell_series, CellSeries::S2);
    assert_eq!(d_ov.cell_series_source, "conf");

    // 4. Recon output & WebUI 1S status power calculation
    let (rc, status_out) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(status_out.contains("CELL_SERIES=1\n"));
    // 1S power = 1 * 4420 * 6800 / 1000 = 30056 mW
    assert!(status_out.contains("PACK_MW=30056\n"));

    let recon_out = run_recon(&env);
    assert!(recon_out.contains("[IDENTITY]"));
    assert!(recon_out.contains("cell_series=1 (source=dt)"));
    assert!(recon_out.contains("dt_oplus_batt_num=1"));
    assert!(recon_out.contains("[GKI_SYMBOL_CRCS]"));

    // 5. Fail-closed when core votables missing
    fs::remove_dir_all(env.vot_dir.join("FV_MAX")).unwrap();
    assert!(check_platform_support(&env).is_err());

    // 6. Android app cgroup detach detection
    assert!(!cgroup_needs_detach("4:freezer:/\n0::/\n"));
    assert!(cgroup_needs_detach(
        "4:freezer:/\n0::/uid_10321/pid_19200\n"
    ));
    assert!(cgroup_needs_detach("4:freezer:/apps/uid_10321\n0::/\n"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_ufcs_ramp_suppresses_low_v_kd_and_mid_coarse() {
    let cfg = Config::default();
    assert_eq!(cfg.ramp_coarse_below_pct, 100);
    let eff = compute_eff_thresholds(&cfg, 15);
    assert_eq!(eff.setpoint, 4560);
    assert_eq!(eff.warn, 4500);

    // 100W UFCS: normal IR voltage jump (+43mV at 4065 -> 4108mV) must NOT be killed to adj=0.
    let mut g = GaugeTracker::default();
    g.update(4065, 2059, 1000);
    g.update(4108, 2793, 2006);
    let mut pid = PidState {
        integral: 200,
        last_error: eff.setpoint - 4065,
        ..PidState::default()
    };
    let out = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4108, 2793, 48, false, true, false, 9100, 9100, 1006, 0, 3108,
        3108,
    );
    assert_eq!(out.adjust, 1);
    assert_eq!(out.target_current, 3608);
    assert!(out.should_write);

    // UFCS mid-coarse zone (eff.setpoint - 120 <= vbat < eff.warn): steps by half coarse_ma (+250mA)
    // even when target >= 85% cap (e.g. 8108 -> 8358mA) under normal steady voltage rise (4448 -> 4454mV).
    g.update(4448, 7900, 2500);
    g.update(4454, 8124, 3006);
    pid.last_error = eff.setpoint - 4448;
    let out_mid = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4454, 8124, 49, false, true, false, 9100, 9100, 1000, 0, 8108,
        8108,
    );
    assert_eq!(out_mid.adjust, 1);
    assert_eq!(out_mid.target_current, 8358);
    assert!(out_mid.should_write);

    // Near WARN_ZONE: sharp upward jump whose extrapolation crosses eff.warn (4460 + 45 >= 4500)
    // MUST re-enable full KD braking so overshoot is still prevented.
    g.update(4460, 8400, 4006);
    g.dv_mv = 45;
    pid.last_error = eff.setpoint - 4415;
    let out_brake = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4460, 8400, 50, false, true, false, 9100, 9100, 1000, 0, 8600,
        8600,
    );
    assert_eq!(out_brake.adjust, 0);
    assert_eq!(out_brake.target_current, 8600);

    // 33W UFCS (cap=3000): default 100% coarse threshold lets 2476 -> 2976 -> 3000 in 2 ticks.
    let mut g33 = GaugeTracker::default();
    g33.update(3901, 0, 1000);
    g33.update(4079, 2476, 3000);
    let mut pid33 = PidState::default();
    let o1 = pid33.t_step(
        &cfg, &eff, &g33, 15, 2, 4079, 2476, 47, false, true, false, 3000, 3000, 1000, 0, 2476,
        2476,
    );
    assert_eq!(o1.target_current, 2976);
    let o2 = pid33.t_step(
        &cfg, &eff, &g33, 15, 2, 4082, 2600, 47, false, true, false, 3000, 3000, 1000, 0,
        o1.target_current, o1.target_current,
    );
    assert_eq!(o2.target_current, 3000);
}

#[test]
fn test_pps_low_v_lookahead_hold_and_jitter_immunity() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 8);
    let mut g = GaugeTracker::default();
    g.update(3925, 171, 1000);
    g.update(3978, 1376, 3000);
    let mut pid = PidState::default();

    // Scheme C+ Zone 1 (< pre_warn = 4435mV, room-temp, non-slow): open CC ramp (pps_env == 0)
    // so screen-on load shunt can never pull PPS_CURR back; coarse step raises 1500 -> 2500mA.
    let env1 = compute_pps_envelope(&eff, &g, 8, 3978, 1376, 43, false, true);
    assert_eq!(env1, 0);
    let o1 = pid.t_step(
        &cfg, &eff, &g, 8, 2, 3978, 1376, 43, false, true, false, 5000, 5000, 1000, env1, 1500,
        1500,
    );
    assert_eq!(o1.target_current, 2500);
    assert!(o1.should_write);

    // Next 1s tick (within PPS_RAMP_SETTLE_MS=2000ms) with minor ibat downward jitter:
    // MUST hold 2500mA with no write so the kernel now_curr==target_curr VBUS stepper settles.
    g.update(3978, 1340, 4000);
    let env_jit = compute_pps_envelope(&eff, &g, 8, 3978, 1340, 43, false, true);
    assert_eq!(env_jit, 0);
    let o_jit = pid.t_step(
        &cfg, &eff, &g, 8, 2, 3978, 1340, 43, false, true, false, 5000, 5000, 1000, env_jit,
        2500, 2500,
    );
    assert_eq!(o_jit.target_current, 2500);
    assert!(!o_jit.should_write);

    // After settle window expires (2s elapsed): raises cleanly by +1000mA -> 3500mA even if
    // ibat is still lagging behind target_current (breaks screen-on shunt deadlock).
    g.update(4015, 1850, 5000);
    let env_climb = compute_pps_envelope(&eff, &g, 8, 4015, 1850, 44, false, true);
    assert_eq!(env_climb, 0);
    let o_next = pid.t_step(
        &cfg, &eff, &g, 8, 2, 4015, 1850, 44, false, true, false, 5000, 5000, 1000, env_climb,
        2500, 2500,
    );
    assert_eq!(o_next.target_current, 3500);
    assert!(o_next.should_write);

    // Thermal ceiling drop during settle hold MUST immediately clamp and write (never delayed by hold).
    g.update(4026, 1950, 6000);
    let o_th = pid.t_step(
        &cfg, &eff, &g, 8, 2, 4026, 1950, 44, false, true, false, 5000, 2200, 1000, 0, 3500,
        3500,
    );
    assert_eq!(o_th.target_current, 2200);
    assert!(o_th.should_write);
    assert_eq!(o_th.win_voter, VoteSource::Thermal);
}

#[test]
fn test_pps_high_soc_slow_mode_and_warn_safety_regression() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 8);

    // ENGAGE freshness policy: low-V/low-SOC positive current keeps freshness; high-V/high-SOC/0mA clears.
    assert!(!should_conservative_engage(&eff, 3978, 1376, 43, false));
    assert!(should_conservative_engage(&eff, 4224, 0, 80, false));
    assert!(should_conservative_engage(&eff, 4340, 1500, 50, false));
    assert!(should_conservative_engage(&eff, 4100, 1500, 75, false));
    assert!(should_conservative_engage(&eff, 4100, 1500, 40, true));

    // Entering WARN_ZONE (4495mV): ZERO hysteresis, immediately pulls target down to ibat + 250.
    let mut g = GaugeTracker::default();
    g.update(4490, 2700, 1000);
    g.update(4498, 2700, 2000);
    let env_warn = compute_pps_envelope(&eff, &g, 8, 4498, 2700, 70, false, true);
    assert_eq!(env_warn, 2950);
    let mut pid = PidState::default();
    let o_warn = pid.t_step(
        &cfg, &eff, &g, 8, 2, 4498, 2700, 70, false, true, false, 5000, 5000, 1000, env_warn,
        3050, 3050,
    );
    assert_eq!(o_warn.target_current, 2950);
    assert!(o_warn.should_write);

    // Slow-mode (5s gauge): tight +300mA low-V envelope with zero hysteresis.
    g.slow_mode = true;
    let env_slow = compute_pps_envelope(&eff, &g, 8, 4100, 2000, 45, false, true);
    assert_eq!(env_slow, 2300);
    let o_slow = pid.t_step(
        &cfg, &eff, &g, 8, 2, 4100, 2000, 45, false, true, false, 5000, 5000, 1000, env_slow,
        2400, 2400,
    );
    assert_eq!(o_slow.target_current, 2300);
    assert!(o_slow.should_write);
}

#[test]
fn test_v_high_gate_and_ir_drop_collapse_guard() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500

    // Case 1 (GT7 Pro #1): Steady at 4554mV (>= warn), then transient 5V sag + 0mA drop.
    let mut g = GaugeTracker::default();
    g.update(4554, 2766, 1000);
    g.update(4554, 2780, 2000);
    let mut pid = PidState {
        integral: 200,
        last_error: eff.setpoint - 4554,
        ..PidState::default()
    };
    let o0 = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4554, 2780, 57, false, true, false, 10909, 10909, 200, 0, 2955,
        2955,
    );
    assert!(pid.seen_warn_vbat);
    assert!(!pid.ir_drop_hold);
    assert_eq!(o0.target_current, 2955);

    // VBUS drops to 5173mV (v_high_ok=false), vbat=4242, ibat=0: MUST NOT raise and MUST latch ir_drop_hold.
    g.update(4242, 0, 2200);
    assert_eq!(g.dv_mv, -312);
    assert_eq!(g.di_ma, -2780);
    let o1 = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4242, 0, 57, false, false, false, 10909, 10909, 200, 0, 2955,
        2955,
    );
    assert_eq!(o1.adjust, 0);
    assert_eq!(o1.target_current, 2955);
    assert!(pid.ir_drop_hold);

    // Next tick: VBUS back > 6500mV (v_high_ok=true), vbat=4157, ibat=296: coarse +500mA MUST be paused (only +1%).
    g.update(4157, 296, 3200);
    let o2 = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4157, 296, 57, false, true, false, 10909, 10909, 1000, 0, 2955,
        2955,
    );
    assert_eq!(o2.adjust, 1);
    assert_eq!(o2.target_current, 2984);
    assert!(pid.ir_drop_hold);

    // Recovery rebound: vbat jumps 4157 -> 4285 (+128mV) while ir_drop_hold=true: KD braking MUST hold adj=0.
    g.update(4285, 680, 4200);
    let o3 = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4285, 680, 57, false, true, false, 10909, 10909, 1000, 0,
        o2.target_current, o2.target_current,
    );
    assert_eq!(o3.adjust, 0);
    assert_eq!(o3.target_current, 2984);

    // Once vbat climbs back to >= eff.warn (4528mV), ir_drop_hold MUST clear cleanly.
    g.update(4528, 2550, 5200);
    let _ = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4528, 2550, 57, false, true, false, 10909, 10909, 1000, 0,
        o3.target_current, o3.target_current,
    );
    assert!(!pid.ir_drop_hold);

    // Case 2 (OP13 / GT7 Pro #2): High-VBUS IR collapse without VBUS sag (4544 -> 4395, 2661 -> 1709).
    let mut g2 = GaugeTracker::default();
    g2.update(4544, 2661, 1000);
    g2.update(4544, 2661, 1200);
    let mut pid2 = PidState {
        integral: 200,
        last_error: eff.setpoint - 4544,
        seen_warn_vbat: true,
        ..PidState::default()
    };
    g2.update(4395, 1709, 1400);
    assert_eq!(g2.dv_mv, -149);
    assert_eq!(g2.di_ma, -952);
    let r1 = pid2.t_step(
        &cfg, &eff, &g2, 15, 2, 4395, 1709, 70, false, true, false, 9100, 9100, 200, 0, 2833,
        2833,
    );
    assert!(pid2.ir_drop_hold);
    assert_eq!(r1.target_current, 2861); // +1%, NOT +500mA (3333)
    // Same-frame tick 1s later: still held out of coarse mode.
    g2.update(4395, 1709, 2400);
    let r2 = pid2.t_step(
        &cfg, &eff, &g2, 15, 2, 4395, 1709, 70, false, true, false, 9100, 9100, 1000, 0,
        r1.target_current, r1.target_current,
    );
    assert!(pid2.ir_drop_hold);
    assert_eq!(r2.target_current, 2889); // +1%, NOT +500mA (3833)

    // Case 3 (Cold-plug regression check): Never reached eff.warn yet -> even if vbat dips, coarse stays intact.
    let mut g3 = GaugeTracker::default();
    g3.update(4180, 3500, 1000);
    g3.update(4110, 2800, 2000); // dv=-70, di=-700, but seen_warn_vbat=false!
    let mut pid3 = PidState {
        integral: 200,
        last_error: eff.setpoint - 4180,
        ..PidState::default()
    };
    let c1 = pid3.t_step(
        &cfg, &eff, &g3, 15, 2, 4110, 2800, 45, false, true, false, 9100, 9100, 1000, 0, 3500,
        3500,
    );
    assert!(!pid3.seen_warn_vbat);
    assert!(!pid3.ir_drop_hold);
    assert_eq!(c1.target_current, 4000); // full +500mA coarse ramp preserved
}

#[test]
fn test_timer_reset_clears_ir_drop_and_resyncs_gauge() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500

    // Session already touched eff.warn (4505mV), then throttled to 4450mV/7200mA and ran TIMER_RESET.
    let mut g = GaugeTracker {
        engage_ms: 1000,
        ..GaugeTracker::default()
    };
    g.update(4505, 9000, 10_000);
    g.update(4450, 7200, 11_000);
    assert!(g.seen_fresh);
    assert!(!g.slow_mode);

    let mut pid = PidState {
        integral: 200,
        last_error: eff.setpoint - 4450,
        seen_warn_vbat: true,
        ir_drop_hold: true,
        ..PidState::default()
    };

    // 6s later, TIMER_RESET finishes at vbat=4005mV, ibat=0mA (re-negotiated to 8.16V).
    let now_end = 17_000;
    g.resync_baseline(4005, 0, now_end);
    pid.reset_after_timer_reset(&eff, CellMv(4005), now_end);

    assert!(g.seen_fresh);
    assert!(!g.stale);
    assert!(!g.slow_mode);
    assert!(!pid.seen_warn_vbat);
    assert!(!pid.ir_drop_hold);
    assert_eq!(pid.last_error, eff.setpoint - 4005);

    // Next loop tick (1s later): vbat climbs 4005 -> 4042, ibat 0 -> 1279.
    // Must NOT trigger false slow_mode or false ir_drop_hold, and coarse ramp remains available.
    g.update(4042, 1279, now_end + 1000);
    assert!(!g.slow_mode);
    assert_eq!(g.dv_mv, 37);
    assert_eq!(g.di_ma, 1279);
    let out = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4042, 1279, 54, false, true, false, 9100, 9100, 1000, 0, 6500,
        -1,
    );
    assert!(!pid.ir_drop_hold);
    assert_eq!(out.adjust, 1);
    assert_eq!(out.target_current, 7000); // full +500mA coarse ramp intact
    assert!(out.should_write);
}

#[test]
fn test_1s_ibat_to_ibus_scaling_and_guardrails() {
    // 1S high-V 2:1 CP halves cell current; 1S low-V 5V buck and all 2S keep 1:1.
    assert_eq!(ibat_to_ibus_ma(14600, 1, true), 7300);
    assert_eq!(ibat_to_ibus_ma(2100, 1, false), 2100);
    assert_eq!(ibat_to_ibus_ma(9100, 2, true), 9100);
    assert_eq!(ibat_to_ibus_ma(2100, 2, false), 2100);
    assert_eq!(ibat_to_ibus_ma(-900, 1, true), -450);
    assert_eq!(ibat_to_ibus_ma(-500, 1, true), -250);

    // 1S PPS envelope uses IBUS-scaled current (6000mA cell = 3000mA IBUS -> warn env = 3250mA, not 6250mA).
    let cfg = Config::default();
    let eff_pps = compute_eff_thresholds(&cfg, 8);
    let mut g_pps = GaugeTracker::default();
    g_pps.update(4490, 6000, 1000);
    g_pps.update(4498, 6000, 2000);
    let ibus = ibat_to_ibus_ma(6000, 1, true);
    assert_eq!(ibus, 3000);
    let env_1s = compute_pps_envelope(&eff_pps, &g_pps, 8, 4498, ibus, 70, false, true);
    assert_eq!(env_1s, 3250);

    // 1S UFCS IR-drop threshold scales with 2:1 CP:
    // -500mA cell drop (-250mA IBUS) does NOT latch ir_drop_hold; -900mA cell drop (-450mA IBUS) DOES latch.
    let eff_ufcs = compute_eff_thresholds(&cfg, 15);
    let mut g1 = GaugeTracker::default();
    g1.update(4540, 14000, 1000);
    g1.update(4470, 13500, 2000); // dv=-70, cell di=-500 -> di_ibus=-250 (> -400)
    let mut pid1 = PidState {
        integral: 200,
        last_error: eff_ufcs.setpoint - 4540,
        seen_warn_vbat: true,
        ..PidState::default()
    };
    let _ = pid1.t_step(
        &cfg,
        &eff_ufcs,
        &g1,
        15,
        1,
        4470,
        ibat_to_ibus_ma(13500, 1, true),
        65,
        false,
        true,
        false,
        7300,
        7300,
        1000,
        0,
        7000,
        7000,
    );
    assert!(!pid1.ir_drop_hold);

    g1.update(4540, 14000, 3000);
    g1.update(4450, 13100, 4000); // dv=-90, cell di=-900 -> di_ibus=-450 (<= -400)
    let r_1s = pid1.t_step(
        &cfg,
        &eff_ufcs,
        &g1,
        15,
        1,
        4450,
        ibat_to_ibus_ma(13100, 1, true),
        65,
        false,
        true,
        false,
        7300,
        7300,
        1000,
        0,
        7000,
        7000,
    );
    assert!(pid1.ir_drop_hold);
    assert_eq!(r_1s.target_current, 7070); // +1%, coarse paused
}

#[test]
fn test_units_strong_types_and_cell_series_math() {
    assert_eq!(std::mem::size_of::<CellMv>(), std::mem::size_of::<i64>());
    assert_eq!(std::mem::size_of::<CellMa>(), std::mem::size_of::<i64>());
    assert_eq!(std::mem::size_of::<BusMa>(), std::mem::size_of::<i64>());
    assert_eq!(std::mem::size_of::<Temp01C>(), std::mem::size_of::<i64>());

    assert_eq!(CellSeries::from_u8(1), Some(CellSeries::S1));
    assert_eq!(CellSeries::from_u8(2), Some(CellSeries::S2));
    assert_eq!(CellSeries::from_u8(0), None);
    assert_eq!(CellSeries::S1.as_u8(), 1);
    assert_eq!(CellSeries::S2.as_u8(), 2);
    assert_eq!(CellSeries::S1.as_str(), "1S");
    assert_eq!(CellSeries::S2.as_str(), "2S");

    // 1S high-V 2:1 CP halves cell current; 1S 5V buck and all 2S keep 1:1.
    assert_eq!(
        CellSeries::S1.cell_to_bus(CellMa(14600), true),
        BusMa(7300)
    );
    assert_eq!(
        CellSeries::S1.cell_to_bus(CellMa(2100), false),
        BusMa(2100)
    );
    assert_eq!(
        CellSeries::S2.cell_to_bus(CellMa(9100), true),
        BusMa(9100)
    );
    assert_eq!(
        CellSeries::S1.cell_to_bus(CellMa(-900), true),
        BusMa(-450)
    );

    // Pack power: 2S = 60112 mW, 1S = 30056 mW
    assert_eq!(
        CellSeries::S2.pack_mw(CellMv(4420), CellMa(6800)),
        60112
    );
    assert_eq!(
        CellSeries::S1.pack_mw(CellMv(4420), CellMa(6800)),
        30056
    );
}

#[test]
fn test_platform_caps_and_missing_disable_degradation() {
    let (base, env) = make_temp_env("caps");

    let full = PlatformCaps::probe(&env);
    assert!(full.is_supported());
    assert!(full.has_ufcs_curr && full.has_pps_curr);
    assert!(full.has_ufcs_disable && full.has_vooc_disable && full.has_pps_disable);
    assert!(full.has_fv_max && full.has_cool_down && full.has_gauge_update && full.has_chg_disable);
    assert!(full.has_plc_force_buck && full.has_shell_back_tz);
    assert!(full.supports_proto(15));
    assert!(full.supports_proto(8));
    assert!(!full.supports_proto(14));
    assert_eq!(
        full.disable_mode_for("UFCS_DISABLE"),
        ProtoDisableMode::Controllable
    );
    assert_eq!(
        full.disable_mode_for("VOOC_DISABLE"),
        ProtoDisableMode::Controllable
    );
    assert_eq!(
        full.disable_mode_for("PPS_DISABLE"),
        ProtoDisableMode::Controllable
    );

    // Single-protocol trimmed device: PPS-only, missing UFCS_CURR/UFCS_DISABLE/PLC_FORCE_BUCK/shell_back
    fs::remove_dir_all(env.vot_dir.join("UFCS_CURR")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("UFCS_DISABLE")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("PLC_FORCE_BUCK")).unwrap();
    fs::remove_dir_all(env.thermal_root.join("thermal_zone42")).unwrap();
    let _ = fs::remove_file(env.shell_back_cache_file());
    let trimmed = PlatformCaps::probe(&env);
    assert!(trimmed.is_supported());
    assert!(!trimmed.supports_proto(15));
    assert!(trimmed.supports_proto(8));
    assert_eq!(
        trimmed.disable_mode_for("UFCS_DISABLE"),
        ProtoDisableMode::StockOnlySkip
    );
    assert_eq!(
        trimmed.disable_mode_for("PPS_DISABLE"),
        ProtoDisableMode::Controllable
    );
    assert!(!trimmed.has_plc_force_buck);
    assert!(!trimmed.has_shell_back_tz);

    // Fail-closed: missing CHG_DISABLE must reject platform support (required for FAILSAFE latch).
    fs::remove_dir_all(env.vot_dir.join("CHG_DISABLE")).unwrap();
    let no_chg_dis = PlatformCaps::probe(&env);
    assert!(!no_chg_dis.is_supported());
    assert!(check_platform_support(&env).is_err());

    // Restore CHG_DISABLE, remove PPS_CURR as well -> no supported protocol -> unsupported.
    fs::create_dir_all(env.vot_dir.join("CHG_DISABLE")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
    assert!(!PlatformCaps::probe(&env).is_supported());

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_device_policy_invariants_and_lookup_boundaries() {
    // 1. Controlled profile lookup boundaries (reject unbounded alphanumeric prefix collisions).
    assert_eq!(lookup_profile("PJZ110").map(|p| p.model), Some("PJZ110"));
    assert_eq!(lookup_profile("pjz110").map(|p| p.model), Some("PJZ110"));
    assert_eq!(lookup_profile("PJZ110-CN").map(|p| p.model), Some("PJZ110"));
    assert_eq!(lookup_profile("CPH2653_EEA").map(|p| p.model), Some("CPH2653"));
    assert_eq!(lookup_profile("PJZ110 (CN)").map(|p| p.model), Some("PJZ110"));
    assert_eq!(lookup_profile("PJZ1100"), None);
    assert_eq!(lookup_profile("PJZ110A"), None);
    assert_eq!(lookup_profile("UNKNOWN"), None);
    assert_eq!(lookup_profile(""), None);

    // 2. Global invariants across all 59 BUILTIN_PROFILES -> DevicePolicy
    let mt6993_500 = ["PLG110", "PLG120", "PLJ110", "PME110", "PMB110"];
    for p in crate::device::BUILTIN_PROFILES {
        let (base, env) = make_temp_env(&format!("pol_{}", p.model));
        fs::write(env.device_model_cache_file(), format!("{}\n", p.model)).unwrap();
        let pol = DevicePolicy::resolve(&env, 0);
        assert!(
            pol.is_valid_voltage_hierarchy(),
            "invalid voltage hierarchy for {}",
            p.model
        );
        assert_eq!(pol.cell_series.as_u8(), p.cell_series);
        assert_eq!(pol.fv_default, CellMv(p.fv_default_mv));
        assert_eq!(pol.pps_no_ladder_clamp, CellMv(p.pps_no_ladder_clamp_mv));
        assert_eq!(pol.ufcs_no_ladder_clamp, CellMv(p.ufcs_no_ladder_clamp_mv));
        if mt6993_500.contains(&p.model) {
            assert_eq!(pol.over_high_temp, Temp01C(500), "model={}", p.model);
            assert_eq!(pol.warm_target_temp, Temp01C(495), "model={}", p.model);
            assert_eq!(
                pol.default_engage_max_temp_01c(),
                Temp01C(495),
                "model={}",
                p.model
            );
            assert_eq!(
                pol.default_engage_resume_temp_01c(),
                Temp01C(475),
                "model={}",
                p.model
            );
        } else {
            assert_eq!(pol.over_high_temp, Temp01C(510), "model={}", p.model);
            assert_eq!(pol.warm_target_temp, Temp01C(495), "model={}", p.model);
            assert_eq!(
                pol.default_engage_max_temp_01c(),
                Temp01C(495),
                "model={}",
                p.model
            );
            assert_eq!(
                pol.default_engage_resume_temp_01c(),
                Temp01C(475),
                "model={}",
                p.model
            );
        }
        let _ = fs::remove_dir_all(&base);
    }

    // 3. Unknown device without cache/env/factory_fv: returns "UNKNOWN", writes NO dirty cache,
    //    and derives conservative 4450mV policy (never blindly assumes 4560mV).
    let (base, env) = make_temp_env("pol_unknown");
    let _ = fs::remove_file(env.device_model_cache_file());
    let _ = fs::remove_file(&env.content_file);
    let _ = fs::remove_file(env.ps_batt_dir.join("voltage_max_design"));
    if std::env::var("CVCHG_DEVICE_MODEL").is_err()
        && !std::path::Path::new("/system/bin/getprop").exists()
    {
        assert_eq!(get_device_model(&env), "UNKNOWN");
        assert!(
            !env.device_model_cache_file().exists(),
            "UNKNOWN fallback must never poison .device_model cache"
        );
    }
    let pol_unk = DevicePolicy::resolve(&env, 0);
    assert!(pol_unk.profile.is_none());
    assert_eq!(pol_unk.fv_default, CellMv(4450));
    assert_eq!(pol_unk.setpoint, CellMv(4450));
    assert_eq!(pol_unk.pps_setpoint, CellMv(4440));
    assert_eq!(pol_unk.pps_no_ladder_clamp, CellMv(4430));
    assert!(pol_unk.is_valid_voltage_hierarchy());
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_sysenv_reprobe_candidates_respects_overrides() {
    let (base, mut env) = make_temp_env("reprobe");
    let batt0 = base.join("late_batt0");
    let batt1 = base.join("late_batt1");
    let adp0 = base.join("late_adp0");
    let adp1 = base.join("late_adp1");
    let cpa0 = base.join("late_cpa0");
    let cpa1 = base.join("late_cpa1");
    let usb0 = base.join("late_usb0");
    let usb1 = base.join("late_usb1");
    let plc0 = base.join("late_plc0");
    let plc1 = base.join("late_plc1");
    let dt0 = base.join("late_dt0");
    let dt1 = base.join("late_dt1");

    // Simulate early boot: none of the late candidate paths exist yet; fields start at cand0.
    env.batt_dir = batt0.clone();
    env.mmi_file = batt0.join("mmi_charging_enable");
    env.head_file = batt0.join("battery_log_head");
    env.content_file = batt0.join("battery_log_content");
    env.adp_file = adp0.clone();
    env.cpa_file = cpa0.clone();
    env.usb_online_file = usb0.clone();
    env.plc_file = plc0.clone();
    env.dt_root = dt0.clone();

    // Mark ONLY adp_file and mmi_file as explicitly overridden by env vars.
    env.env_overrides = SysEnvOverrides {
        adp_file: true,
        mmi_file: true,
        ..SysEnvOverrides::default()
    };
    let pinned_mmi = base.join("explicit_mmi");
    env.mmi_file = pinned_mmi.clone();

    // Drivers come online on candidate[1] paths.
    fs::create_dir_all(&batt1).unwrap();
    fs::write(&adp1, "100000\n").unwrap();
    fs::write(&cpa1, "100000\n").unwrap();
    fs::write(&usb1, "1\n").unwrap();
    fs::write(&plc1, "status=2\n").unwrap();
    fs::create_dir_all(&dt1).unwrap();

    env.reprobe_candidates_from(
        &[&batt0, &batt1],
        &[&adp0, &adp1],
        &[&cpa0, &cpa1],
        &[&usb0, &usb1],
        &[&plc0, &plc1],
        &[&dt0, &dt1],
    );

    // Non-overridden fields switch to cand1 and cascade batt_dir -> head/content.
    assert_eq!(env.batt_dir, batt1);
    assert_eq!(env.head_file, batt1.join("battery_log_head"));
    assert_eq!(env.content_file, batt1.join("battery_log_content"));
    assert_eq!(env.cpa_file, cpa1);
    assert_eq!(env.usb_online_file, usb1);
    assert_eq!(env.plc_file, plc1);
    assert_eq!(env.dt_root, dt1);

    // Explicitly overridden fields MUST stay pinned.
    assert_eq!(env.adp_file, adp0);
    assert_eq!(env.mmi_file, pinned_mmi);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_op13_pjz110_snapshot_zero_regression() {
    let (base, env) = make_temp_env("op13_snapshot");

    // 1. Policy snapshot for OnePlus 13 (PJZ110)
    let pol = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol.model, "PJZ110");
    assert_eq!(pol.soc_vendor, SocVendor::Qcom);
    assert_eq!(pol.cell_series, CellSeries::S2);
    assert_eq!(pol.cell_series_source, "profile");
    assert_eq!(pol.kmi_key, "6.6-android15-8-4k");
    assert_eq!(pol.profile_label, "PJZ110 (calibrated)");
    assert_eq!(pol.fv_default, CellMv(4560));
    assert_eq!(pol.setpoint, CellMv(4560));
    assert_eq!(pol.pps_setpoint, CellMv(4550));
    assert_eq!(pol.pps_no_ladder_clamp, CellMv(4480));
    assert_eq!(pol.ufcs_no_ladder_clamp, CellMv(4480));
    assert_eq!(pol.warn_zone, CellMv(4500));
    assert_eq!(pol.stop_zone, CellMv(4530));
    assert_eq!(pol.volt_max, CellMv(4565));
    assert_eq!(pol.hard_red, CellMv(4570));
    assert_eq!(pol.failsafe, CellMv(4575));
    assert_eq!(pol.failsafe_recover, CellMv(4200));
    assert_eq!(pol.cap_max, BusMa(9100));
    assert_eq!(pol.pps_cap_max, BusMa(5000));
    assert_eq!(pol.vooc_max_w, 100);
    assert!(!pol.ufcs_below_svooc());
    assert_eq!(pol.over_high_temp, Temp01C(510));
    assert_eq!(pol.warm_target_temp, Temp01C(495));
    assert_eq!(pol.default_engage_max_temp_01c(), Temp01C(495));
    assert_eq!(pol.default_engage_resume_temp_01c(), Temp01C(475));
    assert!(pol.is_valid_voltage_hierarchy());

    // 2. Config default & validation snapshot for OnePlus 13 (PJZ110)
    let cfg = Config::parse_file(&env.conf_path);
    assert_eq!(cfg, Config::default());
    assert!(cfg.validate().is_ok());
    assert_eq!(
        cfg.emit_cfg_kv(),
        concat!(
            "CFG_THERMAL_TARGET=450\n",
            "CFG_DERATE_FLOOR_MA=910\n",
            "CFG_SHELL_TEMP_INJECT=1\n",
            "CFG_SHELL_TEMP_INJECT_VAL=360\n",
            "CFG_BYPASS_FORCE_BUCK=0\n",
            "CFG_ENGAGE_MAX_TEMP=495\n",
            "CFG_ENGAGE_RESUME_TEMP=475\n",
            "CFG_UFCS_ENABLE=1\n",
            "CFG_VOOC_ENABLE=1\n",
            "CFG_PPS_ENABLE=1\n",
            "CFG_SVOOC_CV_ENABLE=0\n",
            "CFG_FULL_HOOK_ENABLE=1\n",
            "CFG_LADDER_HOOK_ENABLE=1\n",
            "CFG_CAP_MAX=9100\n",
            "CFG_PPS_CAP_MAX=5000\n",
            "CFG_SVOOC_CAP_MAX=9100\n",
            "CFG_SOC_CV_ONLY=85\n",
            "CFG_VBAT_CV_ONLY=4560\n",
            "CFG_SETPOINT=4560\n",
            "CFG_PPS_SETPOINT=4550\n",
            "CFG_VOLT_MAX=4565\n",
            "CFG_WARN_ZONE=4500\n",
            "CFG_STOP_ZONE=4530\n",
            "CFG_HARD_RED=4570\n",
            "CFG_FAILSAFE=4575\n",
            "CFG_FAILSAFE_HOLD_TICKS=3\n",
            "CFG_FAILSAFE_RECOVER_MV=4200\n",
            "CFG_FV_TARGET=4560\n",
            "CFG_TIMER_RESET_ENABLE=1\n",
            "CFG_TIMER_RESET_INTERVAL=180\n",
            "CFG_TIMER_RESET_SOC=80\n",
            "CFG_TIMER_RESET_MAX=8\n",
            "CFG_TIMER_RESET_PULSE_MS=2000\n",
            "CFG_TIMER_RESET_VBAT_MARGIN=25\n",
            "CFG_MAX_REENGAGE=3\n",
            "CFG_KP=2\n",
            "CFG_KI=1\n",
            "CFG_KD=6\n",
            "CFG_TERM_CURR=1100\n",
            "CFG_TERM_SOC=100\n",
            "CFG_TERM_COUNT=3\n",
            "CFG_FULL_HOOK_MAX_TEMP=495\n",
            "CFG_LADDER_MV_MARGIN=15\n",
            "CFG_RAMP_COARSE_MA=500\n",
            "CFG_RAMP_COARSE_BELOW_PCT=100\n",
            "CFG_GAUGE_RATE=1000\n",
            "CFG_VOTABLE_DIV=1\n",
            "CFG_CELL_SERIES=0\n",
        )
    );

    let mut bad_fv = cfg.clone();
    bad_fv.fv_target = 4550;
    assert_eq!(bad_fv.validate().unwrap_err().code, "fv_lt_setpoint");

    let mut bad_temp = cfg.clone();
    bad_temp.engage_resume_temp = 500;
    assert_eq!(bad_temp.validate().unwrap_err().code, "invalid_temp_bounds");

    // 3. Exact `webui status` snapshot for OnePlus 13 (PJZ110)
    let (rc, status) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    let expected_prefix = concat!(
        "RESULT=ok\n",
        "MOD_VERSION=v2.1.0\n",
        "DEVICE_MODEL=PJZ110\n",
        "CELL_SERIES=2\n",
        "SOC_VENDOR=qcom\n",
        "KMI_KEY=6.6-android15-8-4k\n",
        "PROFILE_MATCH=PJZ110 (calibrated)\n",
        "BATT_LOG_OK=1\n",
        "MOD_DISABLED=0\n",
        "SVC_PID=0\n",
        "ZW_PID=0\n",
        "CW_PID=0\n",
        "CTL_PHASE=stopped\n",
        "HT_HOLD=0\n",
        "PLC_BYPASS=0\n",
        "PLC_STATUS=2\n",
        "HOOK_LOADED=1\n",
        "FULL_HOOK=0\n",
        "LADDER_HOOK=0\n",
        "WARM_HOOK=0\n",
        "PDO_HOOK=0\n",
        "SVOOC_FULL_HOOK=0\n",
        "SVOOC_WARM_HOOK=0\n",
        "SVOOC_IBUS_MA=0\n",
        "SVOOC_INIT_CAP_MA=0\n",
        "PUC_STAT=10 2 1 0 1 888 0 0\n",
        "FULL_STAT=50 3 1\n",
        "WARM_STAT=1 1 1 440 1 0 0 0 20 2 0\n",
        "PDO_STAT=1 456 24 0 10880 1 0 0 0\n",
        "SVOOC_STAT=\n",
        "TFG_STAT=\n",
        "UFCS_RAW_STAT=\n",
        "PUC_PATCHED=2\n",
        "PUC_SKIPPED=0\n",
        "VBAT_MV=4420\n",
        "IBAT_MA=-6800\n",
        "PACK_MW=60112\n",
        "UI_SOC=64\n",
        "BATT_SOC=62\n",
        "BATT_TEMP=385\n",
        "SHELL_TEMP=372\n",
        "WIRED_ONLINE=1\n",
        "CHARGE_TYPE=15\n",
        "VBUS_MV=10800\n",
        "BATT_RM=3800\n",
        "BATT_FCC=5900\n",
        "BATT_SOH=98\n",
        "ADAPTER_POWER=100000\n",
        "DYN_CAP=9100\n",
        "DYN_CEILING=\n",
        "THERMAL_PRED=\n",
        "UFCS_DIS_ACTIVE=0\n",
        "UFCS_DIS_VAL=0\n",
        "VOOC_DIS_ACTIVE=0\n",
        "VOOC_DIS_VAL=0\n",
        "PPS_DIS_ACTIVE=0\n",
        "PPS_DIS_VAL=0\n",
        "LAST_TARGET_MA=0\n",
        "TIMER_COUNT=0\n",
        "DROP_COUNT=0\n",
        "PROTO_REPLUG_MASK=0\n",
        "SHELL_INJECT_NODE_OK=1\n",
        "SHELL_INJECT_ACTIVE=0\n",
        "PLC_FORCE_BUCK_NODE_OK=1\n",
        "PLC_FORCE_BUCK_ACTIVE=0\n",
    );
    let expected_suffix = concat!(
        "POLICY_FV_DEFAULT=4560\n",
        "POLICY_PPS_CLAMP_MV=4480\n",
        "POLICY_PPS_VALIDATE_MAX_MV=4490\n",
        "POLICY_CAP_MAX=9100\n",
        "POLICY_UFCS_MAX_W=100\n",
        "POLICY_SVOOC_MAX_W=100\n",
        "POLICY_UFCS_LT_SVOOC=0\n",
        "POLICY_PPS_CAP_MAX=5000\n",
        "POLICY_SVOOC_CAP_MAX=9100\n",
        "POLICY_WARM_TARGET=495\n",
        "POLICY_OVER_HIGH=510\n",
        "POLICY_ENGAGE_MAX_TEMP=495\n",
        "POLICY_TERM_CURR_SCOPE=bus_11v\n",
        "CAPS_UFCS=1\n",
        "CAPS_PPS=1\n",
        "CAPS_VOOC_CURR=0\n",
        "CAPS_AP_VOOCPHY=0\n",
        "CAPS_ADSP_VOOC_ASSIST=0\n",
        "CAPS_UFCS_DISABLE=1\n",
        "CAPS_VOOC_DISABLE=1\n",
        "CAPS_PPS_DISABLE=1\n",
        "CAPS_SHELL_INJECT=1\n",
        "CAPS_PLC_BUCK=1\n",
    );
    let expected_full = format!("{}{}{}", expected_prefix, cfg.emit_cfg_kv(), expected_suffix);
    assert_eq!(status, expected_full);

    // 4. Unified template & check-conf pass cleanly on OP13
    let raw_conf = fs::read_to_string(&env.conf_path).unwrap();
    assert!(raw_conf.contains("# ---- 智能温控"));
    assert!(raw_conf.contains("FULL_HOOK_ENABLE=1\n"));
    assert!(raw_conf.contains("LADDER_HOOK_ENABLE=1\n"));
    let (chk_rc, chk_out) = check_conf_file(&env);
    assert_eq!(chk_rc, 0, "expected clean OP13 check-conf, got: {}", chk_out);
    assert!(chk_out.contains("check-conf ok: model=PJZ110 series=2S"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase1b_seven_virtual_device_simulation_matrix() {
    // --------------------------------------------------------------------
    // Class 1: OnePlus 13 (PJZ110) — 2S / 4560mV / Qcom / 5A PPS / OVER_HIGH=510
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev1_pjz110");
        let (cfg, pol) = load_config_and_policy(&env);
        assert_eq!(pol.cell_series, CellSeries::S2);
        assert_eq!(cfg, Config::default());
        assert_eq!(Config::pps_no_ladder_validate_max(&pol), 4490);
        assert!(cfg.validate_for(&pol).is_ok());

        // Validate tolerance (+10mV => 4490) vs strict sanitize clamp (exact 4480)
        let mut tol_ok = cfg.clone();
        tol_ok.ladder_hook_enable = 0;
        tol_ok.pps_setpoint = 4490;
        assert!(tol_ok.validate_for(&pol).is_ok());
        tol_ok.sanitize_for(&pol);
        assert_eq!(tol_ok.pps_setpoint, 4490);

        let mut tol_over = cfg.clone();
        tol_over.ladder_hook_enable = 0;
        tol_over.pps_setpoint = 4491;
        assert_eq!(
            tol_over.validate_for(&pol).unwrap_err().code,
            "pps_sp_needs_ladder"
        );
        tol_over.sanitize_for(&pol);
        assert_eq!(tol_over.pps_setpoint, 4480);

        let (rc, out) = check_conf_file(&env);
        assert_eq!(rc, 0, "{}", out);
        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 2: OnePlus 12 / Find X7 (PJD110 / PHZ110) — 2S / 4470mV / 3A PPS / pps_clamp=4450
    // --------------------------------------------------------------------
    for model in ["PJD110", "PHZ110"] {
        let (base, env) = make_temp_env(&format!("vdev2_{}", model));
        fs::write(env.device_model_cache_file(), format!("{}\n", model)).unwrap();
        let pol = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol.cell_series, CellSeries::S2);
        assert_eq!(pol.fv_default, CellMv(4470));
        assert_eq!(pol.pps_no_ladder_clamp, CellMv(4450));
        assert_eq!(pol.pps_cap_max, BusMa(3000));
        assert_eq!(Config::pps_no_ladder_validate_max(&pol), 4460);

        assert!(conf_write_default_for_policy(&env, &pol, false));
        let rendered = fs::read_to_string(&env.conf_path).unwrap();
        // Unified template: full commented sections + explicit hook switches + calibrated 4470mV
        assert!(rendered.contains("# ---- 智能温控"));
        assert!(rendered.contains("FULL_HOOK_ENABLE=1\n"));
        assert!(rendered.contains("LADDER_HOOK_ENABLE=1\n"));
        assert!(rendered.contains("SETPOINT=4470\n"));
        assert!(rendered.contains("PPS_CAP_MAX=3000\n"));
        assert!(rendered.contains("FAILSAFE=4490\n"));

        let (cfg, _) = load_config_and_policy(&env);
        assert_eq!(cfg.setpoint, 4470);
        assert_eq!(cfg.pps_setpoint, 4460);
        assert_eq!(cfg.pps_cap_max, 3000);
        assert!(cfg.validate_for(&pol).is_ok());
        assert_eq!(check_conf_file(&env).0, 0);

        // 3A PPS hardware guard via validate_for & WebUI set_conf
        let (rc_cap, out_cap) = dispatch_webui(&env, &["set_conf".into(), "PPS_CAP_MAX=5000".into()]);
        assert_eq!(rc_cap, 1);
        assert!(out_cap.contains("DETAIL=PPS_CAP_MAX"));

        // Without ladder_hook, out-of-range PPS_SETPOINT rejected & strictly clamped to exact 4450 (not 4460)
        let mut no_lad = cfg.clone();
        no_lad.ladder_hook_enable = 0;
        no_lad.pps_setpoint = 4461;
        assert_eq!(
            no_lad.validate_for(&pol).unwrap_err().code,
            "pps_sp_needs_ladder"
        );
        no_lad.sanitize_for(&pol);
        assert_eq!(no_lad.pps_setpoint, 4450);

        // Migrated OP13 4560mV conf onto 4470mV device MUST trigger CONF_ABOVE_DEVICE_FV & check-conf warn
        let op13_text = render_default_conf_for_policy(&DevicePolicy::op13_baseline());
        fs::write(&env.conf_path, &op13_text).unwrap();
        let (chk_rc, chk_out) = check_conf_file(&env);
        assert_eq!(chk_rc, 1, "expected warn on OP13 conf migrated to {}", model);
        assert!(chk_out.contains("CONF_ABOVE_DEVICE_FV"));
        assert!(chk_out.contains("PPS_CAP_MAX"));

        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 3: OPPO Find X8s (PKT110) — 1S / 4540mV / MTK MT6991 / OVER_HIGH=510
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev3_pkt110");
        fs::write(env.device_model_cache_file(), "PKT110\n").unwrap();
        let pol = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol.soc_vendor, SocVendor::Mtk);
        assert_eq!(pol.cell_series, CellSeries::S1);
        assert_eq!(pol.fv_default, CellMv(4540));
        assert_eq!(pol.pps_no_ladder_clamp, CellMv(4480));
        assert_eq!(pol.over_high_temp, Temp01C(510));
        assert_eq!(pol.default_engage_max_temp_01c(), Temp01C(495));

        assert!(conf_write_default(&env, false));
        let txt = fs::read_to_string(&env.conf_path).unwrap();
        assert!(txt.contains("PKT110 / 1S"));
        assert!(txt.contains("SETPOINT=4540\n"));
        assert!(txt.contains("PPS_SETPOINT=4530\n"));
        let (cfg, _) = load_config_and_policy(&env);
        assert_eq!(cfg.setpoint, 4540);
        assert_eq!(cfg.engage_max_temp, 495);
        assert_eq!(check_conf_file(&env).0, 0);
        assert_eq!(pol.cell_series.cell_to_bus(CellMa(12000), true), BusMa(6000));
        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 4: OPPO Find X9 Pro (PLG110) — 1S / 4550mV / MTK MT6993 / OVER_HIGH=500
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev4_plg110");
        fs::write(env.device_model_cache_file(), "PLG110\n").unwrap();
        let pol = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol.soc_vendor, SocVendor::Mtk);
        assert_eq!(pol.cell_series, CellSeries::S1);
        assert_eq!(pol.over_high_temp, Temp01C(500));
        assert_eq!(pol.warm_target_temp, Temp01C(495));
        assert_eq!(pol.default_engage_max_temp_01c(), Temp01C(495));

        assert!(conf_write_default(&env, false));
        let (cfg, _) = load_config_and_policy(&env);
        assert_eq!(cfg.setpoint, 4550);
        assert_eq!(cfg.engage_max_temp, 495);
        assert_eq!(cfg.engage_resume_temp, 475);
        assert_eq!(cfg.full_hook_max_temp, 495);
        assert_eq!(check_conf_file(&env).0, 0);

        // Setting ENGAGE_MAX_TEMP=500 on MT6993 OVER_HIGH=500 MUST be rejected to prevent 49.5-50.0C conflict
        let (rc_t, out_t) =
            dispatch_webui(&env, &["set_conf".into(), "ENGAGE_MAX_TEMP=500".into()]);
        assert_eq!(rc_t, 1);
        assert!(out_t.contains("CODE=invalid_temp_bounds"));

        let mut over_t = cfg.clone();
        over_t.engage_max_temp = 500;
        over_t.full_hook_max_temp = 500;
        over_t.sanitize_for(&pol);
        assert_eq!(over_t.engage_max_temp, 495);
        assert_eq!(over_t.full_hook_max_temp, 495);

        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 5: OnePlus Ace 6 Ultra (PMB110) — 2S / 4560mV / MTK MT6993 / OVER_HIGH=500 / pps_clamp=4550
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev5_pmb110");
        fs::write(env.device_model_cache_file(), "PMB110\n").unwrap();
        let pol = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol.cell_series, CellSeries::S2);
        assert_eq!(pol.over_high_temp, Temp01C(500));
        assert_eq!(pol.pps_no_ladder_clamp, CellMv(4550));
        assert_eq!(Config::pps_no_ladder_validate_max(&pol), 4550);

        assert!(conf_write_default(&env, false));
        // Disabling ladder_hook with PPS_SETPOINT=4550 MUST succeed on PMB110 (not falsely blocked by 4490)
        let (rc_ok, out_ok) = dispatch_webui(
            &env,
            &[
                "set_conf".into(),
                "LADDER_HOOK_ENABLE=0".into(),
                "PPS_SETPOINT=4550".into(),
            ],
        );
        assert_eq!(rc_ok, 0, "PMB110 should allow PPS_SETPOINT=4550 without ladder: {}", out_ok);
        assert_eq!(check_conf_file(&env).0, 0);

        // Above 4550 without ladder MUST still be rejected & clamped to 4550
        let (mut cfg_hi, _) = load_config_and_policy(&env);
        cfg_hi.ladder_hook_enable = 0;
        cfg_hi.pps_setpoint = 4555;
        assert_eq!(
            cfg_hi.validate_for(&pol).unwrap_err().code,
            "pps_sp_needs_ladder"
        );
        cfg_hi.sanitize_for(&pol);
        assert_eq!(cfg_hi.pps_setpoint, 4550);

        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 6: Trimmed heterogeneous Oplus device (PJX110 / UFCS-only, missing optional nodes)
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev6_pjx110_trimmed");
        fs::write(env.device_model_cache_file(), "PJX110\n").unwrap();
        fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
        fs::remove_dir_all(env.vot_dir.join("PPS_DISABLE")).unwrap();
        fs::remove_dir_all(env.vot_dir.join("PLC_FORCE_BUCK")).unwrap();
        fs::remove_dir_all(env.thermal_root.join("thermal_zone42")).unwrap();
        let _ = fs::remove_file(env.shell_back_cache_file());

        let caps = PlatformCaps::probe(&env);
        assert!(caps.is_supported());
        assert!(caps.supports_proto(15));
        assert!(!caps.supports_proto(8));
        assert_eq!(caps.disable_mode_for("PPS_DISABLE"), ProtoDisableMode::StockOnlySkip);
        assert!(!caps.has_plc_force_buck);
        assert!(!caps.has_shell_back_tz);

        assert!(conf_write_default(&env, false));
        let (cfg, pol) = load_config_and_policy(&env);
        assert_eq!(pol.fv_default, CellMv(4540));
        assert_eq!(pol.pps_cap_max, BusMa(3000));
        assert_eq!(cfg.setpoint, 4540);
        assert_eq!(cfg.pps_cap_max, 3000);
        assert_eq!(check_conf_file(&env).0, 0);

        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 7: Unknown userspace-only device (no .ko, DT batt_num=1, factory_fv=4480 + low-FV/missing-FV edges)
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev7_unknown_userspace");
        let _ = fs::remove_file(env.device_model_cache_file());
        let _ = fs::remove_file(env.ps_batt_dir.join("voltage_max_design"));
        fs::write(env.ps_batt_dir.join("voltage_max"), "4466000\n").unwrap();
        let dt_chg = env.dt_root.join("soc/oplus_chg");
        fs::create_dir_all(&dt_chg).unwrap();
        fs::write(dt_chg.join("oplus,batt_num"), [0u8, 0, 0, 1]).unwrap();
        fs::write(
            &env.content_file,
            ",385,372,4420,4418,-6800,62,64,1,8,0,3400,10800,64,1,4480,6000,3000,1,98,3800,5900\n",
        )
        .unwrap();
        // No matching KMI .ko -> pure userspace degradation
        assert!(matches!(
            select_ko_for_kernel(&env.mod_dir, "6.12.38-android16-5-gxyz-4k"),
            KoSelection::NoneAvailable { .. }
        ));

        assert!(conf_write_default(&env, false));
        let (cfg, pol) = load_config_and_policy(&env);
        assert!(pol.profile.is_none());
        assert_eq!(pol.cell_series, CellSeries::S1);
        assert_eq!(pol.cell_series_source, "dt");
        assert_eq!(pol.fv_default, CellMv(4480));
        assert_eq!(pol.pps_no_ladder_clamp, CellMv(4460));
        assert_eq!(cfg.setpoint, 4480);
        assert_eq!(cfg.fv_target, 4480);
        assert_eq!(cfg.failsafe, 4495);
        assert!(pol.is_valid_voltage_hierarchy());
        assert_eq!(check_conf_file(&env).0, 0);

        // Without .ko ladder_hook, runtime PPS clamp respects policy 4460mV
        let eff_no_ko = compute_eff_thresholds_full(&cfg, 8, false, pol.pps_no_ladder_clamp.0);
        assert_eq!(eff_no_ko.setpoint, 4460);

        // Low factory_fv (4350mV) verifies relaxed lower bound (4300..4480) => pps_clamp=4330 (not clamped up to 4350)
        fs::write(
            &env.content_file,
            ",385,372,4200,4198,-3000,50,50,1,8,0,1500,10800,50,1,4350,4000,2000,1,98,2500,5000\n",
        )
        .unwrap();
        let pol_low = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol_low.fv_default, CellMv(4350));
        assert_eq!(pol_low.pps_setpoint, CellMv(4340));
        assert_eq!(pol_low.pps_no_ladder_clamp, CellMv(4330));
        assert!(pol_low.is_valid_voltage_hierarchy());

        // Missing config file -> check-conf returns exit code 2
        fs::remove_file(&env.conf_path).unwrap();
        assert_eq!(check_conf_file(&env).0, 2);

        let _ = fs::remove_dir_all(&base);
    }
}

#[test]
fn test_phase2_hal_node_groups_no_glitch_and_missing_disable_skip() {
    let (base, env) = make_temp_env("hal_groups");

    // 1. Node group partition covers all 9 VOT_NODES with zero overlap
    assert_eq!(CONTROL_VOT_NODES.len() + PROTO_DISABLE_NODES.len(), VOT_NODES.len());
    for &n in CONTROL_VOT_NODES {
        assert!(VOT_NODES.contains(&n));
        assert!(!PROTO_DISABLE_NODES.contains(&n));
    }
    for &n in PROTO_DISABLE_NODES {
        assert!(VOT_NODES.contains(&n));
        assert!(!CONTROL_VOT_NODES.contains(&n));
    }

    // 2. Routine release (`clear_control_forces`) clears CONTROL_VOT_NODES without glitching PROTO_DISABLE_NODES
    assert!(set_disable_node(&env, "UFCS_CURR", 1));
    assert!(set_disable_node(&env, "COOL_DOWN", 1));
    assert!(set_disable_node(&env, "VOOC_DISABLE", 1));
    assert!(set_disable_node(&env, "PPS_DISABLE", 1));
    assert!(set_disable_node(&env, "CHG_DISABLE", 1));

    // Lock VOOC_DISABLE files as 0444 and record mtime/mode: clear_control_forces + idempotent sync
    // MUST NOT touch VOOC_DISABLE or PPS_DISABLE at all (zero 1 -> 0 -> 1 glitch).
    let vooc_fa = env.vot_dir.join("VOOC_DISABLE/force_active");
    let vooc_fv = env.vot_dir.join("VOOC_DISABLE/force_val");
    let pps_fa = env.vot_dir.join("PPS_DISABLE/force_active");
    let ufcs_fa = env.vot_dir.join("UFCS_CURR/force_active");
    let chg_fa = env.vot_dir.join("CHG_DISABLE/force_active");

    clear_control_forces(&env, true);
    assert_eq!(fs::read_to_string(&ufcs_fa).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(&chg_fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&vooc_fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&vooc_fv).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "1");

    // Idempotent sync_protocol_disables keeps 1/1 without failing on 0444 files
    assert!(sync_protocol_disables(&env, 1, 0, 0));
    assert_eq!(fs::read_to_string(&vooc_fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "1");

    // Full release (`clear_all_forces`) clears BOTH control and protocol-disable nodes
    clear_all_forces(&env, false);
    assert_eq!(fs::read_to_string(&chg_fa).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(&vooc_fa).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "0");

    // 3. Missing *_DISABLE nodes degrade gracefully via PlatformCaps (StockOnlySkip) without error
    fs::remove_dir_all(env.vot_dir.join("UFCS_DISABLE")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("VOOC_DISABLE")).unwrap();
    let caps = PlatformCaps::probe_votables(&env);
    assert_eq!(caps.disable_mode_for("UFCS_DISABLE"), ProtoDisableMode::StockOnlySkip);
    assert_eq!(caps.disable_mode_for("VOOC_DISABLE"), ProtoDisableMode::StockOnlySkip);
    assert_eq!(caps.disable_mode_for("PPS_DISABLE"), ProtoDisableMode::Controllable);

    assert!(
        sync_protocol_disables(&env, 0, 0, 0),
        "missing UFCS_DISABLE/VOOC_DISABLE must be skipped cleanly without returning false"
    );
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "1");
    assert!(sync_protocol_disables(&env, 1, 1, 1));
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "0");

    // 4. `webui nodes` still enumerates all 9 VOT_NODES in original order
    let (rc, nodes_out) = dispatch_webui(&env, &["nodes".into()]);
    assert_eq!(rc, 0);
    assert!(nodes_out.contains("FAV=UFCS_CURR|0|0\n"));
    assert!(nodes_out.contains("FAV=PPS_DISABLE|0|0\n"));
    assert!(nodes_out.contains("FAV=CHG_DISABLE|0|0\n"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase2_service_wait_child_interruptible_sigterm() {
    use std::process::{Command, Stdio};
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    let stop = Arc::new(AtomicBool::new(false));
    let mut child = Command::new("/bin/sleep")
        .arg("30")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("spawn sleep");

    let stop_bg = Arc::clone(&stop);
    let handle = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(120));
        stop_bg.store(true, Ordering::SeqCst);
    });

    let t0 = Instant::now();
    let rc = wait_child_interruptible(&mut child, &stop);
    let elapsed = t0.elapsed();
    handle.join().unwrap();

    assert!(
        elapsed < Duration::from_secs(3),
        "wait_child_interruptible hung on SIGTERM stop ({:?})",
        elapsed
    );
    // Killed by SIGTERM -> exit code is None -> mapped to -1
    assert_eq!(rc, -1);
}

#[test]
fn test_phase3_two_stage_arbiter_priority_and_op13_differential_replay() {
    // 1. Stage B tie-break priority: KernelSafety > Cap > Thermal > PpsEnv > OverVoltCut > Candidate
    let cand_pid = StageACandidate {
        kind: CandidateKind::PidStep,
        target: BusMa(5000),
        adjust: 1,
        wants_write: true,
        force_write: false,
    };
    let d_ks = TwoStageArbiter::arbitrate(
        cand_pid,
        StageBVotes {
            cap: Some(BusMa(5000)),
            tfg_protect: None,
            thermal: Some(BusMa(5000)),
            pps_env: Some(BusMa(5000)),
            kernel_safety: Some(BusMa(5000)),
        },
        BusMa(4500),
    );
    assert_eq!((d_ks.target, d_ks.win_voter, d_ks.should_write), (BusMa(5000), VoteSource::KernelSafety, true));

    let d_cap = TwoStageArbiter::arbitrate(
        cand_pid,
        StageBVotes {
            cap: Some(BusMa(5000)),
            tfg_protect: None,
            thermal: Some(BusMa(5000)),
            pps_env: Some(BusMa(5000)),
            kernel_safety: None,
        },
        BusMa(4500),
    );
    assert_eq!(d_cap.win_voter, VoteSource::Cap);

    let d_th = TwoStageArbiter::arbitrate(
        cand_pid,
        StageBVotes {
            cap: Some(BusMa(6000)),
            tfg_protect: None,
            thermal: Some(BusMa(5000)),
            pps_env: Some(BusMa(5000)),
            kernel_safety: None,
        },
        BusMa(4500),
    );
    assert_eq!(d_th.win_voter, VoteSource::Thermal);

    let d_env = TwoStageArbiter::arbitrate(
        cand_pid,
        StageBVotes {
            cap: Some(BusMa(6000)),
            tfg_protect: None,
            thermal: Some(BusMa(6000)),
            pps_env: Some(BusMa(5000)),
            kernel_safety: None,
        },
        BusMa(4500),
    );
    assert_eq!(d_env.win_voter, VoteSource::PpsEnv);

    let cand_ov = StageACandidate {
        kind: CandidateKind::OverVoltCut,
        target: BusMa(4200),
        adjust: -1,
        wants_write: true,
        force_write: true,
    };
    let d_ov = TwoStageArbiter::arbitrate(
        cand_ov,
        StageBVotes {
            cap: Some(BusMa(5000)),
            tfg_protect: None,
            thermal: Some(BusMa(5000)),
            pps_env: Some(BusMa(3000)), // ignored for OverVoltCut
            kernel_safety: None,
        },
        BusMa(4500),
    );
    assert_eq!((d_ov.target, d_ov.win_voter), (BusMa(4200), VoteSource::OverVoltCut));

    // PpsHold ignores PpsEnv hysteresis pullback while immediately obeying Thermal drop
    let cand_hold = StageACandidate {
        kind: CandidateKind::PpsHold,
        target: BusMa(2376),
        adjust: 1,
        wants_write: true,
        force_write: false,
    };
    let d_hold_ok = TwoStageArbiter::arbitrate(
        cand_hold,
        StageBVotes {
            cap: Some(BusMa(5000)),
            tfg_protect: None,
            thermal: Some(BusMa(5000)),
            pps_env: Some(BusMa(2340)),
            kernel_safety: None,
        },
        BusMa(2376),
    );
    assert_eq!((d_hold_ok.target, d_hold_ok.should_write), (BusMa(2376), false));
    let d_hold_th = TwoStageArbiter::arbitrate(
        cand_hold,
        StageBVotes {
            cap: Some(BusMa(5000)),
            tfg_protect: None,
            thermal: Some(BusMa(2200)),
            pps_env: Some(BusMa(2340)),
            kernel_safety: None,
        },
        BusMa(2376),
    );
    assert_eq!(
        (d_hold_th.target, d_hold_th.should_write, d_hold_th.win_voter),
        (BusMa(2200), true, VoteSource::Thermal)
    );

    // 2. Differential replay gate: pre-Phase-3 legacy OP13 decision stream vs new Two-Stage Arbiter
    //    across 100W UFCS, 55W PPS, and 33W UFCS sequences (asserting 0 unexpected target deviations).
    #[derive(Clone, Default)]
    struct LegacyPid {
        integral: i64,
        last_error: i64,
        warn_tick: i64,
        seen_warn_vbat: bool,
        ir_drop_hold: bool,
    }
    #[allow(clippy::too_many_arguments)]
    fn legacy_step(
        st: &mut LegacyPid,
        cfg: &Config,
        eff: &EffThresholds,
        g: &GaugeTracker,
        chgtype: i64,
        vbat: i64,
        ibat: i64,
        soc: i64,
        cv_only: bool,
        cap: i64,
        ceil: i64,
        dt_ms: i64,
        pps_env: i64,
        mut tgt: i64,
        last_wr: i64,
    ) -> (i64, bool, i64) {
        let err = eff.setpoint - vbat;
        if vbat >= eff.warn {
            st.seen_warn_vbat = true;
            st.ir_drop_hold = false;
        } else if st.seen_warn_vbat && g.fresh && g.dv_mv <= -60 && g.di_ma <= -400 {
            st.ir_drop_hold = true;
        }
        let pps_db = chgtype == 8
            && g.seen_fresh
            && vbat < eff.stop
            && tgt < ibat + 220
            && (!g.slow_mode || vbat < eff.warn);
        if err > 0 && (!g.stale || pps_db) {
            st.integral += err * dt_ms / 1000;
        } else if err < 0 {
            if st.integral > 0 {
                st.integral /= 4;
            }
            let mut s = err * dt_ms / 1000;
            if s == 0 {
                s = -1;
            }
            st.integral += s;
        } else if err == 0 {
            st.integral = st.integral * 3 / 4;
        }
        st.integral = st.integral.clamp(-200, 200);
        let mut ddt = dt_ms;
        if g.fresh && (g.dt_ms as i64) > ddt {
            ddt = (g.dt_ms as i64).min(10_000);
        }
        let deriv = (err - st.last_error) * 10_000 / ddt;
        st.last_error = err;
        let sup = !st.ir_drop_hold && vbat < eff.warn && vbat + g.dv_mv.max(0) < eff.warn;
        let ed = if sup && deriv < 0 { 0 } else { deriv };
        let p = cfg.kp * err + cfg.ki * st.integral + cfg.kd * ed;
        let mut adj = if p > 0 { 1 } else if p < 0 { -1 } else { 0 };
        if vbat > eff.setpoint && adj > 0 {
            adj = 0;
        }
        if vbat < eff.setpoint
            && adj < 0
            && (vbat < eff.stop || !g.fresh || g.dv_mv < 8 || vbat + g.dv_mv < eff.setpoint)
        {
            adj = 0;
        }
        if adj > 0 {
            if vbat >= eff.stop {
                adj = 0;
            }
            if vbat >= eff.warn {
                st.warn_tick = (st.warn_tick + 1) % 2;
                if st.warn_tick == 1 {
                    adj = 0;
                }
            }
            if g.stale && !pps_db {
                adj = 0;
            }
            if cv_only {
                adj = 0;
            }
        }
        let clamp_t = |mut t: i64| -> i64 {
            t = t.min(ceil).min(cap);
            if pps_env > 0 {
                t = t.min(pps_env);
            }
            t.max(0)
        };
        let low_f = chgtype == 8 && !cv_only && cfg.ramp_coarse_ma > 0 && !g.slow_mode && vbat < eff.setpoint - 220 && soc < 75;
        let mid_h = chgtype == 8 && !cv_only && cfg.ramp_coarse_ma > 0 && !g.slow_mode && !low_f && vbat < eff.warn;
        let hyst = if chgtype == 8 && vbat < eff.warn && !g.slow_mode && !st.ir_drop_hold { 150 } else { 0 };
        let floor = if low_f { ibat + 450 } else if mid_h { ibat + 250 } else { i64::MAX };
        let hold = adj > 0 && pps_env > 0 && tgt <= pps_env + hyst && (((low_f || mid_h) && tgt >= floor) || (hyst > 0 && tgt >= pps_env));
        let mut sw = false;
        if cv_only && tgt < 300 && vbat < eff.setpoint && adj == 0 {
            tgt = clamp_t(300);
            sw = tgt != last_wr;
        } else if hold {
            tgt = tgt.min(ceil).min(cap).max(0);
            sw = last_wr < 0 || tgt != last_wr;
        } else if adj != 0 {
            let mut cok = false;
            let mut cstep = cfg.ramp_coarse_ma;
            if adj > 0 && cstep > 0 && !st.ir_drop_hold && g.seen_fresh && !g.stale && cap > 0 && tgt < cap * cfg.ramp_coarse_below_pct / 100 {
                if chgtype == 8 {
                    if g.slow_mode {
                        if g.fresh && vbat < eff.warn { cstep = cstep.min(150); cok = true; }
                    } else if vbat < eff.setpoint - 220 && soc < 75 {
                        cstep = (cstep * 2).min(1000); cok = true;
                    } else if vbat < eff.warn {
                        cstep = cstep.min(250); cok = true;
                    }
                } else if vbat < eff.setpoint - 120 {
                    cok = true;
                } else if vbat < eff.warn {
                    cstep = (cstep / 2).max(100); cok = true;
                }
            }
            let mut nxt = if cok { tgt + cstep } else { tgt * (100 + adj) / 100 };
            if adj > 0 && nxt <= tgt { nxt = tgt + 1; }
            if adj < 0 && nxt >= tgt && tgt > 0 { nxt = tgt - 1; }
            tgt = nxt;
            if !cv_only && tgt < 500 { tgt = 500; } else if cv_only && tgt < 300 && vbat < eff.setpoint { tgt = 300; }
            tgt = clamp_t(tgt);
            sw = tgt != last_wr;
        } else if pps_env > 0 && tgt > pps_env + hyst {
            tgt = clamp_t(pps_env);
            sw = tgt != last_wr;
        } else if last_wr < 0 {
            tgt = clamp_t(tgt);
            sw = true;
        }
        (adj, sw, tgt)
    }

    let cfg = Config::default();

    // Replay A: 100W UFCS (cap=9100) full ramp -> warn -> stop -> CV -> thermal derate
    let eff15 = compute_eff_thresholds(&cfg, 15);
    let frames_100w: &[(i64, i64, i64, bool, i64)] = &[
        (4060, 2100, 30, false, 9100),
        (4110, 2800, 31, false, 9100),
        (4190, 4200, 33, false, 9100),
        (4310, 6200, 40, false, 9100),
        (4455, 8100, 50, false, 9100),
        (4495, 8600, 55, false, 9100),
        (4510, 8800, 60, false, 9100),
        (4535, 8800, 70, false, 9100),
        (4558, 7200, 82, false, 9100),
        (4562, 6500, 86, true, 9100),
        (4550, 5200, 88, true, 4800),
    ];
    let mut g_l = GaugeTracker::default();
    let mut g_n = GaugeTracker::default();
    let mut leg = LegacyPid::default();
    let mut newp = PidState::default();
    let mut tgt_l = 2100;
    let mut tgt_n = 2100;
    let mut wr_l = 2100;
    let mut wr_n = 2100;
    g_l.update(4020, 1800, 1000);
    g_n.update_sample(CellMv(4020), CellMa(1800), CellSeries::S2, true, 1000);
    for (i, &(vbat, ibat, soc, cv, ceil)) in frames_100w.iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g_l.update(vbat, ibat, ts);
        g_n.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        let (al, swl, tl) = legacy_step(&mut leg, &cfg, &eff15, &g_l, 15, vbat, ibat, soc, cv, 9100, ceil, 1000, 0, tgt_l, wr_l);
        let out = newp.t_step(&cfg, &eff15, &g_n, 15, 2, vbat, ibat, soc, false, true, cv, 9100, ceil, 1000, 0, tgt_n, wr_n);
        // Note: on thermal drop with adj=0 (frame 10), new arbiter also directly clamps to ceiling (4800)
        // whereas old control.rs did `if target > ceiling { target = ceiling; }` right before pid.step.
        let expected_t = tl.min(ceil);
        assert_eq!(out.target_current, expected_t, "100W UFCS mismatch at tick {}", i);
        assert_eq!(out.adjust, al, "100W UFCS adjust mismatch at tick {}", i);
        if tl <= ceil {
            assert_eq!(out.should_write, swl, "100W UFCS write mismatch at tick {}", i);
        }
        tgt_l = expected_t;
        tgt_n = out.target_current;
        if swl || tl > ceil { wr_l = expected_t; }
        if out.should_write { wr_n = out.target_current; }
    }

    // Replay B: 55W PPS (cap=5000) Scheme C+ Zone 1 open-CC + settle hold -> Zone 3 warn -> pre-brake -> thermal drop
    let eff8 = compute_eff_thresholds(&cfg, 8);
    let frames_55w: &[(i64, i64, i64, bool, i64, i64, bool)] = &[
        // (vbat, ibat, soc, cv, ceil, expected_target, expected_write)
        (3978, 1376, 43, false, 5000, 2500, true),  // Zone 1 coarse +1000mA, arms 2s settle hold
        (3978, 1340, 43, false, 5000, 2500, false), // 1s settle hold (immune to ibat jitter)
        (4015, 1850, 44, false, 5000, 3500, true),  // 2s elapsed -> coarse +1000mA
        (4026, 1950, 44, false, 5000, 3500, false), // 1s settle hold
        (4498, 2700, 70, false, 5000, 2950, true),  // Zone 3 eff.warn -> immediate ibat+250 pullback
        (4548, 3200, 80, false, 5000, 2920, true),  // Zone 3 eff.stop pre-brake: adjust=-1 -> 2920 <= env 2950
        (4540, 2900, 82, false, 2400, 2400, true),  // Stage B thermal ceiling immediate clamp
    ];
    let mut g_n = GaugeTracker::default();
    let mut newp = PidState::default();
    let mut tgt_n = 1500;
    let mut wr_n = 1500;
    g_n.update_sample(CellMv(3925), CellMa(171), CellSeries::S2, true, 1000);
    for (i, &(vbat, ibat, soc, cv, ceil, exp_t, exp_w)) in frames_55w.iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g_n.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        let env_n = compute_pps_envelope_with_ctx(
            &eff8,
            &g_n,
            8,
            vbat,
            ibat,
            soc,
            false,
            true,
            PpsEnvContext {
                target_current: tgt_n,
                ..PpsEnvContext::default()
            },
        );
        let out = newp.t_step(
            &cfg, &eff8, &g_n, 8, 2, vbat, ibat, soc, false, true, cv, 5000, ceil, 1000, env_n,
            tgt_n, wr_n,
        );
        assert_eq!(out.target_current, exp_t, "55W PPS Scheme C+ mismatch at tick {}", i);
        assert_eq!(out.should_write, exp_w, "55W PPS Scheme C+ write mismatch at tick {}", i);
        tgt_n = out.target_current;
        if out.should_write {
            wr_n = out.target_current;
        }
    }

    // Replay C: 33W UFCS (cap=3000) 2-tick coarse ramp -> steady cap
    let mut g_l = GaugeTracker::default();
    let mut g_n = GaugeTracker::default();
    let mut leg = LegacyPid::default();
    let mut newp = PidState::default();
    g_l.update(3901, 0, 1000);
    g_n.update_sample(CellMv(3901), CellMa(0), CellSeries::S2, true, 1000);
    let mut tgt_l = 2476;
    let mut tgt_n = 2476;
    let mut wr_l = 2476;
    let mut wr_n = 2476;
    for (i, &(vbat, ibat)) in [(4079, 2476), (4082, 2600), (4120, 2980)].iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g_l.update(vbat, ibat, ts);
        g_n.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        let (al, swl, tl) = legacy_step(&mut leg, &cfg, &eff15, &g_l, 15, vbat, ibat, 47, false, 3000, 3000, 1000, 0, tgt_l, wr_l);
        let out = newp.t_step(&cfg, &eff15, &g_n, 15, 2, vbat, ibat, 47, false, true, false, 3000, 3000, 1000, 0, tgt_n, wr_n);
        assert_eq!((out.adjust, out.should_write, out.target_current), (al, swl, tl), "33W UFCS mismatch at tick {}", i);
        tgt_l = tl;
        tgt_n = out.target_current;
        if swl { wr_l = tl; }
        if out.should_write { wr_n = out.target_current; }
    }
    assert_eq!(tgt_n, 3000);
}

#[test]
fn test_phase3_warm_stat_15col_and_unified_temp_bounds_mt6993() {
    // 1. Parse 15-col extended warm_stat & legacy 11-col warm_stat
    let ws15 = parse_warm_stat("1 1 1 440 1 1 1 440 50 2 0 495 500 495 500").unwrap();
    assert_eq!(ws15.u_tgt, Temp01C(495));
    assert_eq!(ws15.u_hi, Temp01C(500));
    assert_eq!(ws15.p_tgt, Temp01C(495));
    assert_eq!(ws15.p_hi, Temp01C(500));
    assert_eq!(ws15.captured_target_temp(Some(15)), Some(Temp01C(495)));
    assert_eq!(ws15.captured_target_temp(Some(8)), Some(Temp01C(495)));

    let ws11 = parse_warm_stat("1 1 1 440 1 0 0 0 20 2 0").unwrap();
    assert_eq!(ws11.u_tgt, Temp01C(0));
    assert_eq!(ws11.captured_target_temp(Some(15)), None);
    assert!(parse_warm_stat("short 1 2").is_none());

    // 2. MT6993 (PLG110, OVER_HIGH=500) eliminates 49.5-50.0C conflict band even if raw cfg=500
    let (base, env) = make_temp_env("mt6993_temp");
    fs::write(env.device_model_cache_file(), "PLG110\n").unwrap();
    let pol_plg = DevicePolicy::resolve(&env, 0);
    let cfg_high = Config {
        engage_max_temp: 500,
        engage_resume_temp: 490,
        full_hook_max_temp: 500,
        ..Config::default()
    };

    let tb_no_ws = effective_temp_bounds(&cfg_high, &pol_plg, None);
    assert_eq!(tb_no_ws.engage_max, Temp01C(495));
    assert_eq!(tb_no_ws.full_hook_max, Temp01C(495));
    assert_eq!(tb_no_ws.engage_resume, Temp01C(485)); // clamped to engage_max - 10

    let tb_15 = effective_temp_bounds_for_proto(&cfg_high, &pol_plg, Some(&ws15), Some(15));
    assert_eq!(tb_15.engage_max, Temp01C(495));
    assert_eq!(tb_15.full_hook_max, Temp01C(495));

    // 3. Unknown device (unified policy default=495) honors kernel-captured warm_stat target=495
    let _ = fs::remove_file(env.device_model_cache_file());
    fs::write(env.device_model_cache_file(), "UNKNOWN_MTK\n").unwrap();
    let pol_unk = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_unk.default_engage_max_temp_01c(), Temp01C(495));
    let tb_unk_from_ko = effective_temp_bounds(&cfg_high, &pol_unk, Some(&ws15));
    assert_eq!(tb_unk_from_ko.engage_max, Temp01C(495));

    // 4. WebUI status uses unified effective_temp_bounds: at batt_temp=495, HT_HOLD=1
    fs::write(
        env.cvchg_param_dir.join("warm_stat"),
        "1 1 1 440 1 1 1 440 50 2 0 495 500 495 500\n",
    )
    .unwrap();
    fs::write(
        &env.content_file,
        ",495,480,4420,4418,-6800,62,64,1,15,0,3400,10800,64,1,4550,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("HT_HOLD=1\n"), "expected HT_HOLD=1 at 49.5C on warm_stat target=495");

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase3_low_fv_ladder_hook_and_single_proto_caps() {
    let (base, env) = make_temp_env("low_fv_ladder");

    // Low-FV 4470mV device (PJD110): PPS setpoint=4460 > clamp=4450 -> MUST enable ladder_hook!
    fs::write(env.device_model_cache_file(), "PJD110\n").unwrap();
    let pol_op12 = DevicePolicy::resolve(&env, 0);
    let cfg_op12 = Config::default_for(&pol_op12);
    let eff_pps = compute_eff_thresholds_full(&cfg_op12, 8, true, pol_op12.pps_no_ladder_clamp.0);
    assert_eq!(eff_pps.setpoint, 4460);
    assert!(need_ladder_hook(eff_pps.setpoint_mv(), &pol_op12, 8));
    let eff_ufcs = compute_eff_thresholds_full(&cfg_op12, 15, true, pol_op12.pps_no_ladder_clamp.0);
    assert_eq!(eff_ufcs.setpoint, 4470);
    assert!(need_ladder_hook(eff_ufcs.setpoint_mv(), &pol_op12, 15));

    // High-clamp device (PMB110, pps_clamp=4550): PPS 4550 needs NO ladder_hook, UFCS 4560 DOES.
    fs::write(env.device_model_cache_file(), "PMB110\n").unwrap();
    let pol_pmb = DevicePolicy::resolve(&env, 0);
    assert!(!need_ladder_hook(CellMv(4550), &pol_pmb, 8));
    assert!(need_ladder_hook(CellMv(4560), &pol_pmb, 15));

    // Single-protocol trimmed caps
    fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
    let caps = PlatformCaps::probe(&env);
    assert!(caps.is_supported());
    assert!(caps.supports_proto(15));
    assert!(!caps.supports_proto(8));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase3_timer_reset_relative_thresholds_and_anti_glitch_peak() {
    // 1. Floor & peak-drop scaling
    assert_eq!(timer_reset_floor(BusMa(10909)), BusMa(5800)); // 120W GT7 Pro
    assert_eq!(timer_reset_floor(BusMa(9100)), BusMa(5005));  // 100W
    assert_eq!(timer_reset_floor(BusMa(7300)), BusMa(4500));  // 80W
    assert_eq!(timer_reset_floor(BusMa(3000)), BusMa(4500));  // 33W blocked
    assert_eq!(timer_reset_peak_drop_req(BusMa(9100)), 1092);
    assert_eq!(timer_reset_peak_drop_req(BusMa(10500)), 1200);
    assert_eq!(timer_reset_peak_drop_req(BusMa(7000)), 900);

    // 2. GT7 Pro 120W (cap=10909, peak=9100, target=10909): previously deadlocked by peak >= target - 800!
    assert!(eval_timer_reset_throttle(
        BusMa(10909),
        BusMa(10909),
        BusMa(10909),
        BusMa(9100),
        BusMa(7800), // drop=1300 >= 1092, tgt-cur=3109 >= 1000
    ));
    assert!(!eval_timer_reset_throttle(
        BusMa(10909),
        BusMa(10909),
        BusMa(10909),
        BusMa(9100),
        BusMa(8100), // drop=1000 < 1092 -> no trigger
    ));

    // 3. 80W UFCS triggers cleanly when adapter throttles from 7000 -> 5800
    assert!(eval_timer_reset_throttle(
        BusMa(7300),
        BusMa(7300),
        BusMa(7300),
        BusMa(7000),
        BusMa(5800),
    ));

    // 4. 33W and 44W adapters NEVER trigger Timer Reset
    assert!(!eval_timer_reset_throttle(
        BusMa(3000),
        BusMa(3000),
        BusMa(3000),
        BusMa(3000),
        BusMa(1800),
    ));
    assert!(!eval_timer_reset_throttle(
        BusMa(4000),
        BusMa(4000),
        BusMa(4000),
        BusMa(4000),
        BusMa(2500),
    ));

    // 5. Time-window sustained peak tracker rejects 1-tick spikes and <20s bursts
    let mut pt = SustainedPeakTracker::default();
    assert_eq!(pt.observe(BusMa(7000), 0), BusMa(0));
    assert_eq!(pt.observe(BusMa(12_000), 1000), BusMa(0)); // 1-tick glitch does NOT pollute peak!
    for s in 2..=19u64 {
        assert_eq!(pt.observe(BusMa(7100), s * 1000), BusMa(0));
    }
    assert_eq!(pt.observe(BusMa(7100), SUSTAINED_PEAK_WINDOW_MS), BusMa(7000));
    assert_eq!(pt.observe(BusMa(7100), SUSTAINED_PEAK_WINDOW_MS + 1000), BusMa(7100));
    // 15s burst at 10800mA followed by 8900mA plateau must NOT latch 10800mA!
    let base_t = 30_000u64;
    for s in 0..15u64 {
        pt.observe(BusMa(10_800), base_t + s * 1000);
    }
    for s in 15..=40u64 {
        pt.observe(BusMa(8900), base_t + s * 1000);
    }
    assert_eq!(pt.peak_ibus, BusMa(8900), "15s burst must not pollute sustained peak");
    // Genuine 20s sustained plateau at 9100mA DOES update peak to 9100mA
    let plat_t = 80_000u64;
    for s in 0..=20u64 {
        pt.observe(BusMa(9100), plat_t + s * 1000);
    }
    assert_eq!(pt.peak_ibus, BusMa(9100));

    // 6. Post-TIMER_RESET target re-clamp prevents tick-1 surge back to pre-pulse high current
    assert_eq!(
        post_timer_reset_target(BusMa(9100), BusMa(0), false, 500, BusMa(9100), BusMa(9100)),
        BusMa(2000)
    );
    assert_eq!(
        post_timer_reset_target(BusMa(9100), BusMa(4200), false, 500, BusMa(9100), BusMa(9100)),
        BusMa(4700)
    );
}

#[test]
fn test_phase3_kernel_safety_vote_parser_and_adapter_imax_en1() {
    // Real kernel tab format + summary + DEBUG_FORCE_CLIENT + ADAPTER_IMAX + non-safety voters
    let status_norm = "\
UFCS_CURR: DEBUG_FORCE_CLIENT:\t\t\ten=1 v=9100\n\
UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=9100\n\
UFCS_CURR: COOL_DOWN_VOTER:\t\t\ten=1 v=3000\n\
UFCS_CURR: SKIN_VOTER:\t\t\ten=1 v=2500\n\
UFCS_CURR: BTB_TEMP_OVER_VOTER:\t\t\ten=0 v=1000\n\
UFCS_CURR: effective=DEBUG_FORCE_CLIENT type=MIN v=9100\n";
    let r0 = parse_kernel_safety_votes(status_norm);
    assert_eq!(r0.vote, None);
    assert_eq!(r0.malformed_lines, 0);

    // Active OEM hardware safety voters: lowest positive wins; SUB_BTB matched; en=1 v=0 is hard_stop
    let status_active = "\
UFCS_CURR: CABLE_MAX_VOTER:\t\t\ten=1 v=5000\n\
UFCS_CURR: SUB_BTB_TEMP_VOTER: en=1, v=3200\n\
UFCS_CURR: USBTEMP_VOTER:\t\t\ten=0 v=0\n\
UFCS_CURR: effective=SUB_BTB_TEMP_VOTER type=MIN v=3200\n";
    let r1 = parse_kernel_safety_votes(status_active);
    let v1 = r1.vote.as_ref().unwrap();
    assert_eq!(v1.voter, "SUB_BTB_TEMP_VOTER");
    assert_eq!(v1.limit, BusMa(3200));
    assert!(!v1.hard_stop);

    let status_stop = "\
PPS_CURR: VERITY_VOTER:\t\t\ten=1 v=4000\n\
PPS_CURR: BTB_TEMP_OVER_VOTER:\t\t\ten=1 v=0\n";
    let r2 = parse_kernel_safety_votes(status_stop);
    let v2 = r2.vote.as_ref().unwrap();
    assert_eq!(v2.voter, "BTB_TEMP_OVER_VOTER");
    assert_eq!(v2.limit, BusMa(0));
    assert!(v2.hard_stop);

    // Malformed lines fail-open (count malformed, never freeze charging)
    let r_bad = parse_kernel_safety_votes("GARBAGE LINE\nUFCS_CURR: BTB_TEMP_OVER_VOTER: en=2 v=abc\n");
    assert_eq!(r_bad.vote, None);
    assert_eq!(r_bad.malformed_lines, 2);

    // Active tracker deduplicates identical observations & logs KERNEL_SAFETY_ACTIVE
    let mut tracker = KernelSafetyShadowTracker::default();
    let l1 = tracker.observe(15, &r1, BusMa(8000));
    assert_eq!(l1.len(), 1);
    assert!(l1[0].contains("KERNEL_SAFETY_ACTIVE") && l1[0].contains("SUB_BTB_TEMP_VOTER"));
    assert!(tracker.observe(15, &r1, BusMa(7500)).is_empty());
    let l_clr = tracker.observe(15, &r0, BusMa(7500));
    assert_eq!(l_clr.len(), 1);
    assert!(l_clr[0].contains("cleared"));

    // Promoted Stage B integration: active KernelSafety vote caps PID output & enforces hard_stop=0
    let cfg = Config::default();
    let eff15 = compute_eff_thresholds(&cfg, 15);
    let mut g_ks = GaugeTracker::default();
    g_ks.update_sample(CellMv(4000), CellMa(3000), CellSeries::S2, true, 1000);
    g_ks.update_sample(CellMv(4050), CellMa(5000), CellSeries::S2, true, 2000);
    let mut pid_ks = PidState::default();
    let out_cap = pid_ks.t_step_ctx(
        &cfg,
        &eff15,
        &g_ks,
        15,
        2,
        4050,
        5000,
        50,
        false,
        true,
        false,
        9100,
        9100,
        1000,
        0,
        5000,
        5000,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: Some(BusMa(3200)),
        },
    );
    assert_eq!(out_cap.target_current, 3200);
    assert!(out_cap.should_write);
    assert_eq!(out_cap.win_voter, VoteSource::KernelSafety);

    let out_stop = pid_ks.t_step_ctx(
        &cfg,
        &eff15,
        &g_ks,
        15,
        2,
        4050,
        3200,
        50,
        false,
        true,
        false,
        9100,
        9100,
        1000,
        0,
        3200,
        3200,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: Some(BusMa(0)),
        },
    );
    assert_eq!(out_stop.target_current, 0);
    assert!(out_stop.should_write);
    assert_eq!(out_stop.win_voter, VoteSource::KernelSafety);

    // Normal high CABLE_MAX_VOTER=12000mA never interferes with 9100mA CAP
    let out_cable = pid_ks.t_step_ctx(
        &cfg,
        &eff15,
        &g_ks,
        15,
        2,
        4050,
        8800,
        50,
        false,
        true,
        false,
        9100,
        9100,
        1000,
        0,
        8800,
        8800,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: Some(BusMa(12000)),
        },
    );
    assert_eq!(out_cable.target_current, 9100);
    assert_eq!(out_cable.win_voter, VoteSource::Cap);

    // read_adapter_imax enforces en=1 check
    let (base, env) = make_temp_env("imax_en1");
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=0 v=9100\n",
    )
    .unwrap();
    assert_eq!(read_adapter_imax(&env), 0);
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=9100\n",
    )
    .unwrap();
    assert_eq!(read_adapter_imax(&env), 9100);
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase3_cv_deadband_soft_ratchet_dual_term_and_1s_di_ibus() {
    // 1. CV steady-state deadband [setpoint - 5, setpoint] suppresses +1% raise even if stop_zone is tight
    let cfg = Config {
        stop_zone: 4558, // tight stop_zone to verify explicit CV deadband
        ..Config::default()
    };
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, deadband=[4555, 4560]
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4550), CellMa(3000), CellSeries::S2, true, 1000);
    g.update_sample(CellMv(4556), CellMa(3000), CellSeries::S2, true, 2000);
    let mut pid = PidState {
        integral: 100,
        last_error: 10,
        ..PidState::default()
    };
    let out_db = pid.t_step(&cfg, &eff, &g, 15, 2, 4556, 3000, 70, false, true, false, 9100, 9100, 1000, 0, 3000, 3000);
    assert_eq!(out_db.adjust, 0);
    assert_eq!(out_db.target_current, 3000);
    assert!(!out_db.should_write);

    // Above setpoint still steps down normally
    g.update_sample(CellMv(4562), CellMa(3000), CellSeries::S2, true, 3000);
    let out_dn = pid.t_step(&cfg, &eff, &g, 15, 2, 4562, 3000, 70, false, true, false, 9100, 9100, 1000, 0, 3000, 3000);
    assert_eq!(out_dn.adjust, -1);
    assert!(out_dn.target_current < 3000);

    // 2. Tiered soft ratchet on low/mid-SOC overvolt: caps raise, then smoothly releases below eff.warn
    let cfg_std = Config::default();
    let eff_std = compute_eff_thresholds(&cfg_std, 15);
    let mut pid_r = PidState::default();
    pid_r.latch_overvolt_soft_cap(BusMa(4500), false);
    assert_eq!(pid_r.ratchet.cap, Some(BusMa(4500)));
    pid_r.freeze_raise = false;
    let mut gr = GaugeTracker::default();
    gr.update_sample(CellMv(4440), CellMa(4200), CellSeries::S2, true, 1000);
    // Frame 1 below warn: soft_cap stays at 4500, coarse ramp paused -> capped <= 4500
    gr.update_sample(CellMv(4450), CellMa(4250), CellSeries::S2, true, 2000);
    let r1 = pid_r.t_step(&cfg_std, &eff_std, &gr, 15, 2, 4450, 4250, 50, false, true, false, 9100, 9100, 1000, 0, 4480, 4480);
    assert!(r1.target_current <= 4500);
    // Frame 2 below warn (2nd fresh stable hit): soft_cap gently lifts by 400mA -> 4900
    gr.update_sample(CellMv(4455), CellMa(4300), CellSeries::S2, true, 3000);
    let _ = pid_r.t_step(&cfg_std, &eff_std, &gr, 15, 2, 4455, 4300, 50, false, true, false, 9100, 9100, 1000, 0, r1.target_current, r1.target_current);
    assert_eq!(pid_r.ratchet.cap, Some(BusMa(4900)));

    // 3. Dual-condition full-charge termination (Scheme A unified ibat_ibus + 30s CV tail fallback)
    let mut ft = FullTermTracker::default();
    // 1S cell 2600mA -> ibat_ibus=1300 > 1100 -> no primary cutoff
    assert_eq!(
        ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1300), now_ms: 1000 }),
        FullTermOutcome::None
    );
    // 1S cell 2000mA -> ibat_ibus=1000 <= 1100 -> Primary after 3 ticks
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1000), now_ms: 2000 }), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1000), now_ms: 3000 }), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1000), now_ms: 4000 }), FullTermOutcome::Primary);

    // Tail fallback at SOC=98, cv_only=true, vbat >= setpoint - 15, ibat_ibus <= 350 for 30s
    ft = FullTermTracker::default();
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 98, discharging: false, vbat: CellMv(4545), ibat_ibus: BusMa(340), now_ms: 10_000 }), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 98, discharging: false, vbat: CellMv(4548), ibat_ibus: BusMa(320), now_ms: 39_000 }), FullTermOutcome::None);
    assert_eq!(
        ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 98, discharging: false, vbat: CellMv(4550), ibat_ibus: BusMa(310), now_ms: 40_000 }),
        FullTermOutcome::TailFallback { duration_ms: 30_000 }
    );

    // 4. 1S GaugeTracker cross-regime 5V <-> 11V transition produces exact di_ibus=0
    let mut g1s = GaugeTracker::default();
    g1s.update_sample(CellMv(4100), CellMa(2000), CellSeries::S1, false, 1000); // 5V buck: ibus=2000
    assert_eq!(g1s.last_ibus, BusMa(2000));
    g1s.update_sample(CellMv(4150), CellMa(4000), CellSeries::S1, true, 2000);  // 11V 2:1 CP: ibus=2000
    assert_eq!(g1s.last_ibus, BusMa(2000));
    assert_eq!(g1s.di_ma, 2000);
    assert_eq!(g1s.di_ibus, 0);

    // 5. Relative thermal anti-windup margin
    assert_eq!(thermal_anti_windup_margin(BusMa(9100)), 600);
    assert_eq!(thermal_anti_windup_margin(BusMa(5000)), 600);
    assert_eq!(thermal_anti_windup_margin(BusMa(3000)), 360);
    assert_eq!(thermal_anti_windup_margin(BusMa(2000)), 300);
}

#[test]
fn test_phase3_proto_switch_and_cell_series_hot_reload() {
    let (base, env) = make_temp_env("p3_state_trans");
    let mut ctl = Controller::new(env.clone());
    assert_eq!(ctl.engine.policy.cell_series, CellSeries::S2);

    // Engage UFCS 15 via step_tick first so ActiveSession owns gauge/pid/target cleanly
    let out_eng = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            vbat_mv: 4300,
            ibat_ma: 6000,
            wired_vbus_mv: 10_000,
            ui_soc: 50,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl.apply_tick_output(out_eng);
    assert_eq!(ctl.engine.active().unwrap().gauge.last_ibus, BusMa(6000));

    // 1. Hot-reload CELL_SERIES=0 -> CELL_SERIES=1 updates policy, eff, resets peak & resyncs gauge
    std::thread::sleep(std::time::Duration::from_millis(15));
    assert!(conf_update_keys(&env, &["CELL_SERIES=1".to_string()], false));
    ctl.reload_conf_if_changed();
    assert_eq!(ctl.engine.policy.cell_series, CellSeries::S1);
    assert_eq!(ctl.engine.policy.cell_series_source, "conf");
    assert_eq!(ctl.engine.active().unwrap().gauge.last_ibus, BusMa(3000));
    assert_eq!(ctl.engine.active().unwrap().gauge.di_ibus, 0);

    // 2. Direct PROTO_SWITCH (UFCS 15 -> PPS 8) clears UFCS_CURR, drops old ActiveSession & re-initializes PPS
    assert!(set_disable_node(&env, "UFCS_CURR", 1));
    {
        let a = ctl.engine.active_mut().unwrap();
        a.pid.integral = 180;
        a.pid.seen_warn_vbat = true;
        a.pid.ir_drop_hold = true;
        a.pid.ratchet.cap = Some(BusMa(4000));
        a.gauge.slow_mode = true;
    }
    let out_sw = ctl.engine.step_tick(&TickObs {
        now_ms: 50_000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            vbat_mv: 4320,
            ibat_ma: 2400, // 1S high-V => ibat_ibus=1200 => init=(1200+500)=1700
            wired_vbus_mv: 9000,
            ui_soc: 50,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl.apply_tick_output(out_sw);
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active"))
            .unwrap()
            .trim(),
        "0"
    );
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("PPS_CURR/force_active"))
            .unwrap()
            .trim(),
        "1"
    );
    assert_eq!(ctl.engine.eff.setpoint, 4550);
    let a = ctl.engine.active().unwrap();
    assert_eq!(a.proto, FastProto::Pps);
    assert!(!a.pid.seen_warn_vbat);
    assert!(!a.pid.ir_drop_hold);
    assert_eq!(a.pid.ratchet.cap, None);
    assert!(!a.gauge.slow_mode);
    assert!(a.target.0 >= 1700);

    ctl.disarm_cleanup_for_test();
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase4_status_policy_caps_mt6993_3a_and_trimmed() {
    let (base, env) = make_temp_env("p4_policy_caps");

    // 1. MT6993 (PLG110, OVER_HIGH=500, 1S, 4550mV) with 15-col warm_stat
    fs::write(env.device_model_cache_file(), "PLG110\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("warm_stat"),
        "1 1 1 440 1 1 1 440 50 2 0 495 500 495 500\n",
    )
    .unwrap();
    // Lower user ENGAGE_MAX_TEMP to 460 -> POLICY_ENGAGE_MAX_TEMP must still expose device/kernel ceiling 495
    let (rc_set, set_out) = dispatch_webui(
        &env,
        &[
            "set_conf".into(),
            "ENGAGE_MAX_TEMP=460".into(),
            "ENGAGE_RESUME_TEMP=440".into(),
            "FULL_HOOK_MAX_TEMP=460".into(),
        ],
    );
    assert_eq!(rc_set, 0, "{}", set_out);
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("POLICY_FV_DEFAULT=4550\n"));
    assert!(st.contains("POLICY_WARM_TARGET=495\n"));
    assert!(st.contains("POLICY_OVER_HIGH=500\n"));
    assert!(st.contains("POLICY_ENGAGE_MAX_TEMP=495\n"));
    assert!(st.contains("POLICY_TERM_CURR_SCOPE=bus_11v\n"));
    assert!(st.contains("CFG_ENGAGE_MAX_TEMP=460\n"));

    // 2. 3A low-FV device (PJD110: 4470mV, PPS clamp=4450, validate_max=4460, pps_cap=3000)
    fs::write(env.device_model_cache_file(), "PJD110\n").unwrap();
    let _ = fs::remove_file(&env.conf_path);
    fs::write(
        env.cvchg_param_dir.join("warm_stat"),
        "1 1 1 440 1 0 0 0 20 2 0\n",
    )
    .unwrap();
    let (rc2, st2) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc2, 0);
    assert!(st2.contains("POLICY_FV_DEFAULT=4470\n"));
    assert!(st2.contains("POLICY_PPS_CLAMP_MV=4450\n"));
    assert!(st2.contains("POLICY_PPS_VALIDATE_MAX_MV=4460\n"));
    assert!(st2.contains("POLICY_PPS_CAP_MAX=3000\n"));
    assert!(st2.contains("POLICY_WARM_TARGET=495\n"));
    assert!(st2.contains("POLICY_OVER_HIGH=510\n"));
    assert!(st2.contains("POLICY_ENGAGE_MAX_TEMP=495\n"));

    // 3. Trimmed device missing PPS_CURR, VOOC_DISABLE, shell_back, PLC_FORCE_BUCK
    fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("VOOC_DISABLE")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("PLC_FORCE_BUCK")).unwrap();
    fs::remove_dir_all(env.thermal_root.join("thermal_zone42")).unwrap();
    let _ = fs::remove_file(env.shell_back_cache_file());
    let (rc3, st3) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc3, 0);
    assert!(st3.contains("CAPS_UFCS=1\n"));
    assert!(st3.contains("CAPS_PPS=0\n"));
    assert!(st3.contains("CAPS_UFCS_DISABLE=1\n"));
    assert!(st3.contains("CAPS_VOOC_DISABLE=0\n"));
    assert!(st3.contains("CAPS_PPS_DISABLE=1\n"));
    assert!(st3.contains("CAPS_SHELL_INJECT=0\n"));
    assert!(st3.contains("CAPS_PLC_BUCK=0\n"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase4_state_ht_fast_path_and_cell_series_webui() {
    let (base, env) = make_temp_env("p4_state_cs");

    // 1. read_ht_active_fast prefers .state over cvchg.log
    fs::write(env.log_file(), "[12:00:00] HIGH_TEMP_HOLD temp=500\n").unwrap();
    fs::write(env.state_file(), "PHASE=engaged\nENGAGED=1\n").unwrap();
    assert!(!read_ht_active_fast(&env, 99999));

    fs::write(env.log_file(), "[12:00:00] ENGAGE type=15\n").unwrap();
    fs::write(env.state_file(), "PHASE=high_temp\nENGAGED=0\n").unwrap();
    assert!(read_ht_active_fast(&env, 99999));
    assert!(!read_ht_active_fast(&env, 0));

    // Missing .state falls back to cvchg.log
    fs::remove_file(env.state_file()).unwrap();
    fs::write(env.log_file(), "[12:00:00] HIGH_TEMP_RELEASE temp=500\n").unwrap();
    assert!(read_ht_active_fast(&env, 99999));

    // 2. CELL_SERIES read/write via webui set_conf
    let (rc_set1, out1) = dispatch_webui(&env, &["set_conf".into(), "CELL_SERIES=1".into()]);
    assert_eq!(rc_set1, 0, "{}", out1);
    let (rc_st1, st1) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc_st1, 0);
    assert!(st1.contains("CELL_SERIES=1\n"));
    assert!(st1.contains("CFG_CELL_SERIES=1\n"));

    let (rc_bad, out_bad) = dispatch_webui(&env, &["set_conf".into(), "CELL_SERIES=3".into()]);
    assert_ne!(rc_bad, 0);
    assert!(out_bad.contains("CODE=invalid_value\n"));

    let (rc_set0, _) = dispatch_webui(&env, &["set_conf".into(), "CELL_SERIES=0".into()]);
    assert_eq!(rc_set0, 0);
    let (rc_st0, st0) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc_st0, 0);
    assert!(st0.contains("CELL_SERIES=2\n"));
    assert!(st0.contains("CFG_CELL_SERIES=0\n"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase4_csv_series_metadata_and_prune_cache_reuse() {
    use std::os::unix::fs::MetadataExt;
    let (base, env) = make_temp_env("p4_csv_meta_cache");

    // Host is PJZ110 (2S). Write a 1S session CSV with `start series=1S` and a legacy CSV without `series=`.
    let csv_1s = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
1700000000,init,,,,,,,start series=1S\n\
1700000001,50,4000,-5000,350,10000,15,2500,adj=0 err=0 int=0\n\
1700000061,51,4000,-5000,352,10000,15,2500,adj=0 err=0 int=0\n";
    fs::write(env.log_dir.join("cvchg-run-1700000000.csv"), csv_1s).unwrap();

    let csv_legacy = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
1700001000,init,,,,,,,,start\n\
1700001001,50,4000,-5000,350,10000,15,5000,adj=0 err=0 int=0\n\
1700001061,51,4000,-5000,352,10000,15,5000,adj=0 err=0 int=0\n";
    fs::write(env.log_dir.join("cvchg-run-1700001000.csv"), csv_legacy).unwrap();

    // 1S CSV computes 1S power (4V * 5A = 20.0W, 60s => 0.33Wh) even on a 2S host
    let (rc1, out1) = dispatch_webui(&env, &["csv_read".into(), "cvchg-run-1700000000.csv".into()]);
    assert_eq!(rc1, 0, "{}", out1);
    assert!(out1.contains("CELL_SERIES=1\n"), "{}", out1);
    assert!(out1.contains("PEAK_W=20.0\n"), "{}", out1);
    assert!(out1.contains("CHARGE_WH=0.33\n"), "{}", out1);

    // Legacy CSV without `series=` falls back to host 2S policy (2 * 4V * 5A = 40.0W, 60s => 0.67Wh)
    let (rc2, out2) = dispatch_webui(&env, &["csv_read".into(), "cvchg-run-1700001000.csv".into()]);
    assert_eq!(rc2, 0, "{}", out2);
    assert!(out2.contains("CELL_SERIES=2\n"), "{}", out2);
    assert!(out2.contains("PEAK_W=40.0\n"), "{}", out2);
    assert!(out2.contains("CHARGE_WH=0.67\n"), "{}", out2);

    // cmd_csv_prune_empty reuses .csv_rows.cache for .csv.gz without forking gzip -dc:
    // Create two non-gzip dummy .csv.gz files; if gzip -dc were invoked, count_csv_rows would return 0
    // and delete BOTH. With cache hit (`rows=50` vs `rows=1`), only the cached 1-row file is deleted!
    let gz_keep = env.log_dir.join("cvchg-run-1700002000.csv.gz");
    let gz_drop = env.log_dir.join("cvchg-run-1700003000.csv.gz");
    fs::write(&gz_keep, b"not_valid_gzip_keep").unwrap();
    fs::write(&gz_drop, b"not_valid_gzip_drop").unwrap();
    let m_keep = fs::metadata(&gz_keep).unwrap();
    let m_drop = fs::metadata(&gz_drop).unwrap();
    let cache_body = format!(
        "cvchg-run-1700002000.csv.gz|{}|{}|50\ncvchg-run-1700003000.csv.gz|{}|{}|1\n",
        m_keep.len(),
        m_keep.mtime(),
        m_drop.len(),
        m_drop.mtime()
    );
    fs::write(env.csv_cache_file(), cache_body).unwrap();

    let (rc_pr, out_pr) = dispatch_webui(&env, &["csv_prune_empty".into()]);
    assert_eq!(rc_pr, 0, "{}", out_pr);
    assert!(out_pr.contains("DELETED=1\n"), "{}", out_pr);
    assert!(gz_keep.is_file(), "cached 50-row gz must be kept without gzip -dc");
    assert!(!gz_drop.exists(), "cached 1-row gz must be pruned");
    let updated_cache = fs::read_to_string(env.csv_cache_file()).unwrap();
    assert!(updated_cache.contains("cvchg-run-1700002000.csv.gz|"));
    assert!(!updated_cache.contains("cvchg-run-1700003000.csv.gz|"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_scheme_c_plus_issue2_pps_screen_on_shunt_and_zone2_transitions() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 8); // OP13 PPS: sp=4550, warn=4495, stop=4530, pre_warn=4435

    // 1. Issue #2 replay: OP13 55W PPS screen-on (led_on=true), vbat=4000..4350mV,
    // heavy load shunting ibat down to 49..1200mA + transient discharge spike.
    // Target MUST NOT collapse to 1200-1500mA and MUST climb smoothly to 5000mA.
    let mut g = GaugeTracker::default();
    let mut pid = PidState::default();
    g.update_sample(CellMv(4171), CellMa(3760), CellSeries::S2, true, 1000);
    let mut tgt = 4090;
    let mut wr = 4090;
    let issue2_ticks: &[(i64, i64, i64, bool)] = &[
        (4058, 900, 45, false),
        (4020, 49, 45, false),
        (4000, 0, 45, true), // transient discharging spike
        (4018, 197, 45, false),
        (4045, 650, 46, false),
        (4310, 480, 76, false), // vbat >= 4300 && soc >= 75: previously slammed to 1200mA!
        (4350, 320, 78, false),
    ];
    for (i, &(vbat, ibat, soc, disch)) in issue2_ticks.iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        pid.observe_dynamics(&eff, &g, CellSeries::S2, CellMv(vbat), true, true);
        let env = compute_pps_envelope_with_ctx(
            &eff,
            &g,
            8,
            vbat,
            ibat,
            soc,
            disch,
            true,
            PpsEnvContext {
                led_on: true,
                cool_mode: false,
                high_r_mode: pid.dcir.high_r_mode,
                ir_drop_hold: pid.ir_drop_hold,
                target_current: tgt,
                            ..PpsEnvContext::default()
        },
        );
        assert_eq!(env, 0, "Zone 1 open-CC must not cap by ibat at tick {}", i);
        let out = pid.t_step_ctx_raw(
            &cfg,
            &eff,
            &g,
            8,
            2,
            vbat,
            ibat,
            soc,
            disch,
            true,
            false,
            5000,
            5000,
            1000,
            env,
            tgt,
            wr,
            PidStepContext {
                led_on: true,
                cool_mode: false,
                kernel_safety: None,
            },
        );
        assert!(
            out.target_current >= 4090,
            "Issue #2 regression: target dropped to {} at tick {}",
            out.target_current,
            i
        );
        tgt = out.target_current;
        if out.should_write {
            wr = out.target_current;
        }
    }
    assert_eq!(tgt, 5000, "screen-on 55W PPS must still ramp cleanly to 5000mA cap");

    // 2. Zone 2 (4435 <= vbat < 4495) under screen-on load:
    //    - Small +8mV jitter at 4450mV freezes target at 4500mA (no pullback, no further raise).
    let mut g2 = GaugeTracker::default();
    let mut pid2 = PidState::default();
    g2.update_sample(CellMv(4442), CellMa(1780), CellSeries::S2, true, 1000);
    g2.update_sample(CellMv(4450), CellMa(1800), CellSeries::S2, true, 2000);
    let env_z2 = compute_pps_envelope_with_ctx(
        &eff,
        &g2,
        8,
        4450,
        1800,
        78,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            target_current: 4500,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_z2, 4500, "Zone 2 screen-on must freeze without pulling back to 2300mA");
    let o_z2 = pid2.t_step_ctx(
        &cfg,
        &eff,
        &g2,
        8,
        2,
        4450,
        1800,
        78,
        false,
        true,
        false,
        5000,
        5000,
        1000,
        env_z2,
        4500,
        4500,
        PidStepContext {
            led_on: true,
            cool_mode: false,
            kernel_safety: None,
        },
    );
    assert_eq!(o_z2.target_current, 4500);
    assert!(!o_z2.should_write);

    //    - Sudden screen-off load relief pushing vbat 4450 -> 4480 (+30mV, >= 25mV & projects >= eff.warn):
    //      Zone 2 rising_fast immediately engages base_env = ibat + 500 even before crossing 4495mV.
    g2.update_sample(CellMv(4480), CellMa(3100), CellSeries::S2, true, 3000);
    let env_relief = compute_pps_envelope_with_ctx(
        &eff,
        &g2,
        8,
        4480,
        3100,
        78,
        false,
        true,
        PpsEnvContext {
            led_on: false,
            target_current: 4500,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_relief, 3600);

    //    - Screen-off in tight Zone 2 (4470mV >= eff.warn - 30 = 4465mV) smoothly pulls down to ibat+500.
    g2.update_sample(CellMv(4470), CellMa(2600), CellSeries::S2, true, 4000);
    let env_tight = compute_pps_envelope_with_ctx(
        &eff,
        &g2,
        8,
        4470,
        2600,
        78,
        false,
        true,
        PpsEnvContext {
            led_on: false,
            target_current: 4500,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_tight, 3100);

    //    - Entering Zone 3 (vbat >= 4495mV): hard overvoltage envelope ibat + 250 regardless of led_on.
    g2.update_sample(CellMv(4498), CellMa(3200), CellSeries::S2, true, 5000);
    let env_z3 = compute_pps_envelope_with_ctx(
        &eff,
        &g2,
        8,
        4498,
        3200,
        78,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            target_current: 4500,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_z3, 3450);

    // 3. Bounded envelope-band PpsHold (PPS_HOLD_MAX_MS = 2500ms) releases after 3 ticks under cool_mode
    //    so heavy shunt cannot freeze PpsHold indefinitely.
    let mut g_b = GaugeTracker::default();
    let mut pid_b = PidState::default();
    g_b.update_sample(CellMv(4000), CellMa(1000), CellSeries::S2, true, 1000);
    g_b.update_sample(CellMv(4005), CellMa(1000), CellSeries::S2, true, 2000);
    let mut released = false;
    for step_i in 0..4 {
        let out_b = pid_b.t_step_ctx(
            &cfg,
            &eff,
            &g_b,
            8,
            2,
            4005,
            1000,
            45,
            false,
            true,
            false,
            5000,
            5000,
            1000,
            1700, // pps_env slightly above target_current=1600, target >= ibat+450=1450 -> raw_pps_hold
            1600,
            1600,
            PidStepContext {
                led_on: true,
                cool_mode: true,
                kernel_safety: None,
            },
        );
        if step_i < 3 {
            assert_eq!(out_b.target_current, 1600);
            assert!(!out_b.should_write);
        } else {
            assert_eq!(out_b.target_current, 1700);
            assert!(out_b.should_write);
            released = true;
        }
    }
    assert!(released);
    assert_eq!(PPS_HOLD_MAX_MS, 2500);
    assert_eq!(PPS_RAMP_SETTLE_MS, 2000);
    assert_eq!(PPS_PRE_WARN_MARGIN_MV, 60);
    assert_eq!(PPS_PRE_WARN_HIGH_R_MARGIN_MV, 120);

    // 4. ThermalState anti-windup bypass when screen-on shunt depresses ibat while Thermal is limiting.
    let mut th_norm = ThermalState::default();
    let mut th_byp = ThermalState::default();
    th_norm.init = true;
    th_norm.ith_cur = 3000;
    th_norm.reset_window(450, 1000);
    th_byp.init = true;
    th_byp.ith_cur = 3000;
    th_byp.reset_window(450, 1000);
    // After 20s cooling to 42.0C (err = -30, slope < 0) with low ibat=800 (< 3000-600):
    let c_norm = th_norm.step(ThermalInput {
        temp: Temp01C(420),
        cap: BusMa(5000),
        floor: BusMa(910),
        target: Temp01C(450),
        now_ms: 21_000,
        cv_only: false,
        discharging: false,
        v_high_ok: true,
        ibat_ibus: BusMa(800),
        bypass_anti_windup: false,
    });
    let c_byp = th_byp.step(ThermalInput {
        temp: Temp01C(420),
        cap: BusMa(5000),
        floor: BusMa(910),
        target: Temp01C(450),
        now_ms: 21_000,
        cv_only: false,
        discharging: false,
        v_high_ok: true,
        ibat_ibus: BusMa(800),
        bypass_anti_windup: true,
    });
    assert_eq!(c_norm.0, 3000, "screen-off anti-windup must hold ceiling when ibat << ith_cur");
    assert!(c_byp.0 > 3000, "screen-on Thermal-limited bypass must allow ceiling recovery");

    // 5. BatteryLog led_on parsing + screen-on low-V CV_ONLY protection via real step_tick.
    let (base, env) = make_temp_env("scheme_c_cv_led");
    let blog = read_battery_log(&env).unwrap();
    assert!(blog.led_on, "fixture led_on=1 must parse as true");

    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    // Engage at SOC=84 with target ramped up to 4200, then cross SOC=86 while led_on=true at 4250mV
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 84,
            vbat_mv: 4240,
            ibat_ma: 4200,
            batt_temp: 350,
            led_on: true,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl.engine.active_mut().unwrap().target = BusMa(4200);
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 86,
            vbat_mv: 4250,
            ibat_ma: 900,
            batt_temp: 350,
            led_on: true,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    let a = ctl.engine.active().unwrap();
    assert!(a.cv_stage.is_cv_only());
    assert_eq!(
        a.target.0, 4200,
        "screen-on CV_ONLY at low vbat must freeze raise without slashing target to ibat=900"
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_scheme_c_plus_low_temp_cool_mode_and_online_high_r_replays() {
    assert_eq!(LOW_TEMP_HOLD_01C, 150);
    assert_eq!(LOW_TEMP_RESUME_01C, 170);
    assert_eq!(COOL_TEMP_MAX_01C, 220);
    assert_eq!(HIGH_R_COARSE_CAP_MA, 150);

    let cfg = Config::default();
    let eff15 = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495

    // 1. WebUI phase recognizes `low_temp` state cleanly.
    let (base, env) = make_temp_env("scheme_c_low_temp");
    fs::write(env.state_file(), "PHASE=low_temp\nENGAGED=0\n").unwrap();
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    // Service/ctl pids are 0 in mock env unless ctl is alive; verify state_file phase mapping doesn't break status
    assert!(st.contains("BATT_TEMP="));
    let _ = fs::remove_dir_all(&base);

    // 2. Community replay A: Realme GT7 Pro 17C cool UFCS high-IR log (cvchg-run-1797560864 rows 240..243)
    //    High resistance (167 mOhm + 102 mOhm at vbat >= 4200mV, |di| >= 500mA within 15s) latches high_r_mode;
    //    cool_mode (<22.0C) caps coarse step to <=150mA and engages slope_brake.
    let mut g_gt = GaugeTracker::default();
    let mut pid_gt = PidState::default();
    g_gt.update_sample(CellMv(4285), CellMa(680), CellSeries::S2, true, 1000);
    g_gt.update_sample(CellMv(4397), CellMa(1348), CellSeries::S2, true, 2000); // dv=+112, di=+668 -> 167 mOhm (hit 1)
    pid_gt.observe_dynamics(&eff15, &g_gt, CellSeries::S2, CellMv(4397), true, false);
    assert!(!pid_gt.dcir.high_r_mode);
    assert_eq!(pid_gt.dcir.hits, 1);

    // Next tick: 4397 -> 4492 (+95mV), 1348 -> 2272 (+924mA) -> 102 mOhm (hit 2 within 15s => high_r_mode latched!)
    // Also 4492 + 95 = 4587 >= eff.warn (4500) => slope_brake pauses coarse AND re-enables full KD braking!
    g_gt.update_sample(CellMv(4492), CellMa(2272), CellSeries::S2, true, 3000);
    let o_gt = pid_gt.t_step_ctx(
        &cfg,
        &eff15,
        &g_gt,
        15,
        2,
        4492,
        2272,
        57,
        false,
        true,
        false,
        10909,
        10909,
        1000,
        0,
        2500,
        2500,
        PidStepContext {
            led_on: false,
            cool_mode: true,
            kernel_safety: None,
        },
    );
    assert!(pid_gt.dcir.high_r_mode, "GT7Pro 17C high-IR must latch high_r_mode");
    assert!(
        o_gt.target_current <= 2525,
        "slope_brake + KD must prevent +500mA jump at 4492mV (+95mV), got {}",
        o_gt.target_current
    );

    // Even at low voltage (4100mV) with steady dv=0, cool_mode / high_r_mode caps UFCS coarse step to 150mA.
    g_gt.update_sample(CellMv(4100), CellMa(1200), CellSeries::S2, true, 4000);
    pid_gt.last_error = eff15.setpoint - 4100;
    let o_cool_step = pid_gt.t_step_ctx(
        &cfg,
        &eff15,
        &g_gt,
        15,
        2,
        4100,
        1200,
        55,
        false,
        true,
        false,
        10909,
        10909,
        1000,
        0,
        2500,
        2500,
        PidStepContext {
            led_on: false,
            cool_mode: true,
            kernel_safety: None,
        },
    );
    assert_eq!(o_cool_step.target_current, 2650, "coarse must be capped at +150mA");

    // 2b. Real-device 33W UFCS false-positive guard (OP13 34.8C low-V load jitter at 3870/3933mV, 23s apart)
    //     plus >15s hit-window decay at high voltage MUST NOT falsely latch high_r_mode.
    let mut g_33 = GaugeTracker::default();
    let mut pid_33 = PidState::default();
    g_33.update_sample(CellMv(3931), CellMa(2907), CellSeries::S2, true, 1000);
    g_33.update_sample(CellMv(3870), CellMa(2376), CellSeries::S2, true, 2000); // vbat < 4200 -> ignored
    pid_33.observe_dynamics(&eff15, &g_33, CellSeries::S2, CellMv(3870), true, false);
    g_33.update_sample(CellMv(3893), CellMa(2225), CellSeries::S2, true, 24_000);
    g_33.update_sample(CellMv(3933), CellMa(2650), CellSeries::S2, true, 25_000); // vbat < 4200, |di|<500, r=94 -> ignored
    pid_33.observe_dynamics(&eff15, &g_33, CellSeries::S2, CellMv(3933), true, false);
    assert!(!pid_33.dcir.high_r_mode);
    assert_eq!(pid_33.dcir.hits, 0);

    // Even at high-V >= 4200mV, two isolated spikes > 15s apart decay hit counter back to 1 (no latch).
    g_33.update_sample(CellMv(4250), CellMa(2000), CellSeries::S2, true, 30_000);
    g_33.update_sample(CellMv(4310), CellMa(2550), CellSeries::S2, true, 31_000); // dv=+60, di=+550 -> 109 mOhm (hit 1)
    pid_33.observe_dynamics(&eff15, &g_33, CellSeries::S2, CellMv(4310), true, false);
    assert_eq!(pid_33.dcir.hits, 1);
    g_33.update_sample(CellMv(4260), CellMa(2000), CellSeries::S2, true, 50_000);
    g_33.update_sample(CellMv(4320), CellMa(2550), CellSeries::S2, true, 51_000); // 20s later (>15s) -> resets to hit 1
    pid_33.observe_dynamics(&eff15, &g_33, CellSeries::S2, CellMv(4320), true, false);
    assert!(!pid_33.dcir.high_r_mode);
    assert_eq!(pid_33.dcir.hits, 1);

    // Timer Reset default vbat margin is 25mV (4560 - 25 = 4535mV covers 100W 180s throttle plateau at 4510..4535mV)
    assert_eq!(cfg.timer_reset_vbat_margin, 25);
    assert!(4511 <= eff15.setpoint - cfg.timer_reset_vbat_margin);
    assert!(4535 <= eff15.setpoint - cfg.timer_reset_vbat_margin);

    // 3. Community replay B: OP13 700-cycle aging battery at 27.7C (cool_mode=false, r ~ 156 mOhm)
    //    Proves online high_r_mode latches at room temp, shifts PPS pre_warn to eff.warn-120 (4375mV),
    //    persists across TIMER_RESET, and clears on PROTO_SWITCH.
    let mut g_age = GaugeTracker::default();
    let mut pid_age = PidState::default();
    g_age.update_sample(CellMv(4544), CellMa(2661), CellSeries::S2, true, 1000);
    g_age.update_sample(CellMv(4395), CellMa(1709), CellSeries::S2, true, 2000); // dv=-149, di=-952 -> 156 mOhm (hit 1)
    pid_age.observe_dynamics(&eff15, &g_age, CellSeries::S2, CellMv(4395), true, false);
    g_age.update_sample(CellMv(4475), CellMa(2220), CellSeries::S2, true, 3000); // dv=+80, di=+511 -> 156 mOhm (hit 2)
    pid_age.observe_dynamics(&eff15, &g_age, CellSeries::S2, CellMv(4475), true, false);
    assert!(pid_age.dcir.high_r_mode);
    assert!(pid_age.dcir.last_r_mohm >= 150);

    // Under high_r_mode, PPS pre_warn shifts to 4495 - 120 = 4375mV, so at 4390mV it returns base_env (not 0).
    let env_hr = compute_pps_envelope_with_ctx(
        &eff8,
        &g_age,
        8,
        4390,
        1800,
        65,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            cool_mode: false,
            high_r_mode: pid_age.dcir.high_r_mode,
            ir_drop_hold: false,
            target_current: 4000,
                        ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_hr, 2300, "high_r_mode must apply early PPS buffer at eff.warn-120mV");

    // Persists across TIMER_RESET, resets on PROTO_SWITCH.
    pid_age.reset_after_timer_reset(&eff15, CellMv(4100), 4000);
    assert!(pid_age.dcir.high_r_mode);
    pid_age.reset_for_proto_switch(5000);
    assert!(!pid_age.dcir.high_r_mode);
    assert_eq!(pid_age.dcir.hits, 0);

    // 4. Healthy room-temp battery (30-50 mOhm, both 2S and 1S) NEVER falsely latches high_r_mode.
    let mut g_ok = GaugeTracker::default();
    let mut pid_ok = PidState::default();
    g_ok.update_sample(CellMv(4000), CellMa(1500), CellSeries::S2, true, 1000);
    g_ok.update_sample(CellMv(4045), CellMa(2500), CellSeries::S2, true, 2000); // 45 mOhm
    pid_ok.observe_dynamics(&eff15, &g_ok, CellSeries::S2, CellMv(4045), true, false);
    g_ok.update_sample(CellMv(4085), CellMa(3500), CellSeries::S2, true, 3000); // 40 mOhm
    pid_ok.observe_dynamics(&eff15, &g_ok, CellSeries::S2, CellMv(4085), true, false);
    assert!(!pid_ok.dcir.high_r_mode);

    let mut g_1s = GaugeTracker::default();
    let mut pid_1s = PidState::default();
    g_1s.update_sample(CellMv(4000), CellMa(4000), CellSeries::S1, true, 1000);
    g_1s.update_sample(CellMv(4060), CellMa(6000), CellSeries::S1, true, 2000); // 60mV / 2000mA cell = 30 mOhm
    pid_1s.observe_dynamics(&eff15, &g_1s, CellSeries::S1, CellMv(4060), true, false);
    g_1s.update_sample(CellMv(4120), CellMa(8000), CellSeries::S1, true, 3000); // 30 mOhm
    pid_1s.observe_dynamics(&eff15, &g_1s, CellSeries::S1, CellMv(4120), true, false);
    assert!(!pid_1s.dcir.high_r_mode);
}

#[test]
fn test_dtbo_ufcs_cap_calibration_platform_gate_svooc_warn_and_idle_target_clear() {
    use crate::device::BUILTIN_PROFILES;

    // 1. All 59 DTBO-calibrated profiles have valid UFCS cap_max (3000..=10950) & SVOOC rating (>=67W)
    assert_eq!(BUILTIN_PROFILES.len(), 59);
    let mut low_ufcs_count = 0usize;
    for p in BUILTIN_PROFILES {
        assert!(
            (3000..=10950).contains(&p.cap_max_ma),
            "model={} cap_max_ma={} out of DTBO range",
            p.model,
            p.cap_max_ma
        );
        assert!(
            (67..=120).contains(&p.vooc_max_w),
            "model={} vooc_max_w={} out of range",
            p.model,
            p.vooc_max_w
        );
        let pol = DevicePolicy::from_profile(p, "6.6-android15-8-4k");
        if pol.ufcs_below_svooc() {
            low_ufcs_count += 1;
        }
    }
    assert_eq!(low_ufcs_count, 17, "expected 17 SKUs with UFCS < SVOOC");

    // Spot-check representative models
    let op13 = lookup_profile("PJZ110").unwrap();
    assert_eq!((op13.cap_max_ma, op13.vooc_max_w), (9100, 100));
    let op15 = lookup_profile("PLK110").unwrap();
    assert_eq!((op15.cap_max_ma, op15.vooc_max_w), (10900, 120));
    let op12 = lookup_profile("PJD110").unwrap();
    assert_eq!((op12.cap_max_ma, op12.vooc_max_w), (3000, 100));
    let fx8 = lookup_profile("PKB110").unwrap();
    assert_eq!((fx8.cap_max_ma, fx8.vooc_max_w), (4000, 80));
    let neo7 = lookup_profile("RMX5060").unwrap();
    assert_eq!((neo7.cap_max_ma, neo7.vooc_max_w), (4000, 80));

    // 2. Manual CAP_MAX=13700 overclocking still validates & saves cleanly on OP13 (default=9100)
    let (base, env) = make_temp_env("dtbo_cap_svooc");
    let pol_op13 = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_op13.cap_max, BusMa(9100));
    assert!(!pol_op13.ufcs_below_svooc());
    let (rc_oc, out_oc) = dispatch_webui(&env, &["set_conf".into(), "CAP_MAX=13700".into()]);
    assert_eq!(rc_oc, 0, "manual 13700mA must still be allowed: {}", out_oc);
    let (rc_too_hi, out_hi) = dispatch_webui(&env, &["set_conf".into(), "CAP_MAX=13701".into()]);
    assert_ne!(rc_too_hi, 0);
    assert!(out_hi.contains("DETAIL=CAP_MAX"));

    // 3. Low-UFCS device (PJD110: UFCS 33W vs SVOOC 100W) emits POLICY_UFCS_LT_SVOOC=1 in webui status
    fs::write(env.device_model_cache_file(), "PJD110\n").unwrap();
    let (rc_st, st_op12) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc_st, 0);
    assert!(st_op12.contains("POLICY_CAP_MAX=3000\n"), "{}", st_op12);
    assert!(st_op12.contains("POLICY_UFCS_MAX_W=33\n"), "{}", st_op12);
    assert!(st_op12.contains("POLICY_SVOOC_MAX_W=100\n"), "{}", st_op12);
    assert!(st_op12.contains("POLICY_UFCS_LT_SVOOC=1\n"), "{}", st_op12);

    // 4. Unknown Oplus device dynamically derives cap_max & vooc_max_w from UFCS_CURR:MAX_VOTER + device_power
    fs::write(env.device_model_cache_file(), "UNKNOWN_OPLUS_X\n").unwrap();
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: MAX_VOTER:\t\t\ten=1 v=4000\nUFCS_CURR: effective=MAX_VOTER type=Min v=4000\n",
    )
    .unwrap();
    fs::write(env.adp_file.parent().unwrap().join("device_power"), "80000\n").unwrap();
    let pol_unk = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_unk.cap_max, BusMa(4000));
    assert_eq!(pol_unk.vooc_max_w, 80);
    assert_eq!(pol_unk.ufcs_max_w(), 44);
    assert!(pol_unk.ufcs_below_svooc());

    // 5. Non-Oplus device (missing vot_dir) fails check_platform_support cleanly
    let mut non_oplus_env = env.clone();
    non_oplus_env.vot_dir = base.join("nonexistent_vot_dir");
    assert!(check_platform_support(&non_oplus_env).is_err());
    assert!(check_platform_support(&env).is_ok());

    // 6. write_state_file clears TARGET_MA=0 when not engaged (Idle phase automatically drops ActiveSession)
    fs::write(env.device_model_cache_file(), "PJZ110\n").unwrap();
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    ctl.engine.phase = ChargePhase::Idle;
    ctl.write_state_file();
    let state_txt = fs::read_to_string(env.state_file()).unwrap();
    assert!(state_txt.contains("PHASE=idle\n"), "{}", state_txt);
    assert!(
        state_txt.contains("TARGET_MA=0\n"),
        "idle/BUS_DROP state must not leak stale TARGET_MA: {}",
        state_txt
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_v230_real_device_replays_3dmark_ir_drop_high_soc_ramp_and_100w_tr_plateau() {
    let cfg = Config::default();
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495, stop=4530
    let eff15 = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500, stop=4530

    // ---- Replay #1: 3DMark SNL heavy GPU shunt at 83% PPS (cvchg-run-1797779940, 23:25:02..23:25:46) ----
    // Session previously reached 4550mV (`seen_warn_vbat=true`), then GPU load pulls ibat 1923->1138 (-785mA)
    // and vbat 4494->4430 (-64mV) while screen is ON (`led_on=true`).
    let mut g_3d = GaugeTracker::default();
    let mut pid_3d = PidState {
        seen_warn_vbat: true,
        integral: 200,
        last_error: eff8.setpoint - 4494,
        ..PidState::default()
    };
    g_3d.update_sample(CellMv(4494), CellMa(1923), CellSeries::S2, true, 1000);
    g_3d.update_sample(CellMv(4430), CellMa(1138), CellSeries::S2, true, 2000); // dv=-64, di=-785
    pid_3d.observe_dynamics(&eff8, &g_3d, CellSeries::S2, CellMv(4430), true, true);
    assert!(
        !pid_3d.ir_drop_hold,
        "screen-on GPU load shunt at high VBUS must NOT latch ir_drop_hold"
    );

    let mut tgt = 2619;
    let mut wr = 2619;
    let snl_ticks: &[(i64, i64)] = &[
        (4430, 1138),
        (4423, 522),
        (4414, 565),
        (4405, 552),
        (4370, 48),
    ];
    for (idx, &(vbat, ibat)) in snl_ticks.iter().enumerate() {
        g_3d.update_sample(
            CellMv(vbat),
            CellMa(ibat),
            CellSeries::S2,
            true,
            3000 + (idx as u64) * 1000,
        );
        pid_3d.observe_dynamics(&eff8, &g_3d, CellSeries::S2, CellMv(vbat), true, true);
        let env = compute_pps_envelope_with_ctx(
            &eff8,
            &g_3d,
            8,
            vbat,
            ibat,
            83,
            false,
            true,
            PpsEnvContext {
                led_on: true,
                cool_mode: false,
                high_r_mode: pid_3d.dcir.high_r_mode,
                ir_drop_hold: pid_3d.ir_drop_hold,
                target_current: tgt,
                            ..PpsEnvContext::default()
        },
        );
        let out = pid_3d.t_step_ctx_raw(
            &cfg,
            &eff8,
            &g_3d,
            8,
            2,
            vbat,
            ibat,
            83,
            false,
            true,
            false,
            5000,
            4986,
            1000,
            env,
            tgt,
            wr,
            PidStepContext {
                led_on: true,
                cool_mode: false,
                kernel_safety: None,
            },
        );
        assert!(
            out.target_current >= 2619,
            "3DMark SNL heavy load must NOT slash PPS target to 1200mA at tick {}: got {}",
            idx,
            out.target_current
        );
        tgt = out.target_current;
        if out.should_write {
            wr = out.target_current;
        }
    }

    // Even if ir_drop_hold IS latched (e.g. brief bus sag), screen-on non-rebound freezes without slashing,
    // whereas screen-off or fast rebound still enforces tight `base_env`.
    let env_ir_on = compute_pps_envelope_with_ctx(
        &eff8,
        &g_3d,
        8,
        4410,
        520,
        83,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            cool_mode: false,
            high_r_mode: false,
            ir_drop_hold: true,
            target_current: 2619,
                        ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_ir_on, 2619);
    // Low-V falling/steady ir_drop_hold freezes safely even with led_on=false (prevents
    // screen-off background-load 10W deadlock), while tight-zone (>= eff.warn - 30mV) or
    // fast upward rebound immediately clamps back to tight `base_env` (1200mA).
    let env_ir_off_low = compute_pps_envelope_with_ctx(
        &eff8,
        &g_3d,
        8,
        4410,
        520,
        83,
        false,
        true,
        PpsEnvContext {
            led_on: false,
            cool_mode: false,
            high_r_mode: false,
            ir_drop_hold: true,
            target_current: 2619,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_ir_off_low, 2619);
    let env_ir_off_tight = compute_pps_envelope_with_ctx(
        &eff8,
        &g_3d,
        8,
        4470,
        520,
        83,
        false,
        true,
        PpsEnvContext {
            led_on: false,
            cool_mode: false,
            high_r_mode: false,
            ir_drop_hold: true,
            target_current: 2619,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_ir_off_tight, 1200);
    let mut g_reb = GaugeTracker::default();
    g_reb.update_sample(CellMv(4380), CellMa(520), CellSeries::S2, true, 1000);
    g_reb.update_sample(CellMv(4410), CellMa(800), CellSeries::S2, true, 2000); // dv=+30 -> rising_fast!
    let env_ir_rebound = compute_pps_envelope_with_ctx(
        &eff8,
        &g_reb,
        8,
        4410,
        520,
        83,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            cool_mode: false,
            high_r_mode: false,
            ir_drop_hold: true,
            target_current: 2619,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_ir_rebound, 1200);

    // Screen-off genuine IR collapse still latches ir_drop_hold cleanly.
    let mut pid_off = PidState {
        seen_warn_vbat: true,
        ..PidState::default()
    };
    let mut g_off = GaugeTracker::default();
    g_off.update_sample(CellMv(4540), CellMa(2600), CellSeries::S2, true, 1000);
    g_off.update_sample(CellMv(4440), CellMa(1700), CellSeries::S2, true, 2000);
    pid_off.observe_dynamics(&eff8, &g_off, CellSeries::S2, CellMv(4440), true, false);
    assert!(pid_off.ir_drop_hold);

    // ---- Replay #2: 89% high-SOC low-vbat plug-in gentle ramp (via real step_tick) ----
    assert_eq!(HIGH_SOC_GENTLE_COARSE_CAP_MA, 100);
    let (base, env) = make_temp_env("v230_high_soc_ramp");
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 8953,
            ui_soc: 89,
            vbat_mv: 4482,
            ibat_ma: 1201,
            batt_temp: 431,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert_eq!(ctl.engine.active().unwrap().cv_stage, CvStage::HighSocGentleRamp);
    assert_eq!(ctl.engine.target_ma(), 1213, "initial 1201mA + 1% fine step on conservative engage tick");

    // Next fresh frame below eff.warn (4482mV): coarse step capped at +100mA (1213 -> 1313)
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 8960,
            ui_soc: 89,
            vbat_mv: 4484,
            ibat_ma: 1205,
            batt_temp: 431,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert_eq!(ctl.engine.target_ma(), 1313, "high-SOC deferred ramp must step gently by +100mA");

    // Reaching eff.stop (4530mV) latches CvOnly and clears HighSocGentleRamp
    ctl.engine.active_mut().unwrap().target = BusMa(2350);
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 3000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9050,
            ui_soc: 89,
            vbat_mv: 4530,
            ibat_ma: 2300,
            batt_temp: 431,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(ctl.engine.active().unwrap().cv_stage.is_cv_only());
    assert!(ctl.engine.target_ma() <= 2300, "CV_ONLY at stop must clamp <= ibat=2300, got {}", ctl.engine.target_ma());

    // Guard A: fresh plug-in at soc=89 with vbat >= eff.stop (4535mV) latches CvOnly immediately
    let mut ctl_hi = Controller::new(env.clone());
    ctl_hi.disarm_cleanup_for_test();
    let _ = ctl_hi.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9050,
            ui_soc: 89,
            vbat_mv: 4535,
            ibat_ma: 1500,
            batt_temp: 380,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(ctl_hi.engine.active().unwrap().cv_stage.is_cv_only());

    // Guard B: already-engaged session crossing soc=85 at low vbat (4482mV) latches CvOnly immediately
    let mut ctl_eng = Controller::new(env.clone());
    ctl_eng.disarm_cleanup_for_test();
    let _ = ctl_eng.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9050,
            ui_soc: 84,
            vbat_mv: 4470,
            ibat_ma: 2600,
            batt_temp: 380,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    let _ = ctl_eng.engine.step_tick(&TickObs {
        now_ms: 2000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9050,
            ui_soc: 85,
            vbat_mv: 4482,
            ibat_ma: 2600,
            batt_temp: 380,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(ctl_eng.engine.active().unwrap().cv_stage.is_cv_only());
    let _ = fs::remove_dir_all(&base);

    // ---- Replay #3: OP13 100W 180s throttle plateau at 4510..4535mV (cvchg-run-1797763407) ----
    // Previously missed all 75s because `vbat < 4560 - 50 (4510)` missed `4510..4535mV` by 1mV.
    let mut pk = SustainedPeakTracker::default();
    for s in 0..=20u64 {
        pk.observe(BusMa(9100), s * 1000);
    }
    assert_eq!(pk.peak_ibus, BusMa(9100));
    let mut tr_hits = 0u32;
    for &vbat in &[4510_i64, 4511, 4521, 4535] {
        let vbat_ok = vbat <= eff15.setpoint - cfg.timer_reset_vbat_margin;
        let throttle_ok = eval_timer_reset_throttle(
            BusMa(9100),
            BusMa(9100),
            BusMa(9100),
            pk.peak_ibus,
            BusMa(7312),
        );
        assert!(vbat_ok && throttle_ok, "must qualify for TIMER_RESET at vbat={}", vbat);
        tr_hits += 1;
    }
    assert!(tr_hits >= 3, "3-tick debounce must trigger on 4510..4535mV plateau");
    // Above 4535mV (close to natural CV setpoint 4560mV), Timer Reset stays suppressed.
    assert!(
        !(4536 <= eff15.setpoint - cfg.timer_reset_vbat_margin),
        "4536mV must remain suppressed to protect CV tail"
    );
}

#[test]
fn test_wide_r_25se_slow_ramp_and_healthy_regressions() {
    assert_eq!(WIDE_R_MIN_DI_MA, 1500);
    assert_eq!(WIDE_R_MOHM_THRESH, 90);

    let cfg = Config::default();
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495

    // 1. Aging OP13 2S + CUKTECH 25SE slow PPS ramp (~250mA/s, 100 mOhm).
    //    Every single-frame |di|=250mA < 500mA, so single-frame DCIR stays at 0 hits,
    //    yet wide-window DCIR latches `high_r_mode` once di>=1500mA, span>=2s, vbat>=4250mV.
    let mut g_25se = GaugeTracker::default();
    let mut pid_25se = PidState::default();
    let ramp_25se: &[(i64, i64, u64)] = &[
        (4075, 750, 500),   // init sample (fresh=false)
        (4100, 1000, 1000), // wide_r anchor
        (4125, 1250, 2000),
        (4150, 1500, 3000),
        (4175, 1750, 4000),
        (4200, 2000, 5000),
        (4225, 2250, 6000),
        (4250, 2500, 7000), // di=1500, dv=150, span=6000ms, vbat=4250 -> 100 mOhm => latch!
    ];
    for &(vbat, ibat, t) in ramp_25se {
        g_25se.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, t);
        pid_25se.observe_dynamics(&eff8, &g_25se, CellSeries::S2, CellMv(vbat), true, false);
    }
    assert_eq!(pid_25se.dcir.hits, 0, "single-frame |di|=250mA must bypass single-frame detector");
    assert!(pid_25se.dcir.high_r_mode, "wide-window DCIR must latch aging 100mOhm slow ramp");
    assert_eq!(pid_25se.dcir.last_r_mohm, 100);

    // Once latched, PPS pre_warn shifts to eff.warn - 120 (4375mV), capping at base_env (not 0).
    let env_early = compute_pps_envelope_with_ctx(
        &eff8,
        &g_25se,
        8,
        4385,
        2500,
        72,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            cool_mode: false,
            high_r_mode: pid_25se.dcir.high_r_mode,
            ir_drop_hold: false,
            target_current: 4200,
                        ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_early, 3000);

    // 2. Boundary guards: below 4250mV, span < 2000ms, !v_high_ok, and non-monotonic dip must NOT latch.
    let mut g_lo = GaugeTracker::default();
    let mut pid_lo = PidState::default();
    g_lo.update_sample(CellMv(3975), CellMa(800), CellSeries::S2, true, 500);
    g_lo.update_sample(CellMv(4000), CellMa(1000), CellSeries::S2, true, 1000);
    pid_lo.observe_dynamics(&eff8, &g_lo, CellSeries::S2, CellMv(4000), true, false);
    g_lo.update_sample(CellMv(4180), CellMa(2600), CellSeries::S2, true, 5000); // vbat=4180 < 4250, di=1600, r=112
    pid_lo.observe_dynamics(&eff8, &g_lo, CellSeries::S2, CellMv(4180), true, false);
    assert!(!pid_lo.dcir.high_r_mode, "vbat < 4250mV must not trigger wide-window latch");

    let mut g_fast = GaugeTracker::default();
    let mut pid_fast = PidState::default();
    g_fast.update_sample(CellMv(4120), CellMa(800), CellSeries::S2, true, 500);
    g_fast.update_sample(CellMv(4150), CellMa(1000), CellSeries::S2, true, 1000);
    pid_fast.observe_dynamics(&eff8, &g_fast, CellSeries::S2, CellMv(4150), true, false);
    g_fast.update_sample(CellMv(4320), CellMa(2600), CellSeries::S2, true, 2500); // span=1500ms < 2000ms
    pid_fast.observe_dynamics(&eff8, &g_fast, CellSeries::S2, CellMv(4320), true, false);
    assert!(!pid_fast.dcir.high_r_mode, "span < 2000ms must not trigger wide-window latch");

    let mut g_dip = GaugeTracker::default();
    let mut pid_dip = PidState::default();
    // Keep single-frame |di| <= 400mA (<500mA) so this strictly verifies wide-window anchor reset.
    let dip_seq: &[(i64, i64, u64)] = &[
        (4080, 800, 500),
        (4100, 1000, 1000), // anchor 1000@4100
        (4140, 1400, 2000),
        (4180, 1800, 3000),
        (4220, 2200, 4000),
        (4200, 2000, 5000), // dip resets anchor to 2000@4200
        (4240, 2400, 6000),
        (4280, 2800, 7000), // di vs new anchor = 800 < 1500 (would be 1800 without reset)
    ];
    for &(v, ib, t) in dip_seq {
        g_dip.update_sample(CellMv(v), CellMa(ib), CellSeries::S2, true, t);
        pid_dip.observe_dynamics(&eff8, &g_dip, CellSeries::S2, CellMv(v), true, false);
    }
    assert_eq!(pid_dip.dcir.hits, 0);
    assert!(!pid_dip.dcir.high_r_mode, "non-monotonic current dip must reset wide-window anchor");

    let mut g_5v = GaugeTracker::default();
    let mut pid_5v = PidState::default();
    g_5v.update_sample(CellMv(4080), CellMa(800), CellSeries::S2, false, 500);
    g_5v.update_sample(CellMv(4100), CellMa(1000), CellSeries::S2, false, 1000);
    pid_5v.observe_dynamics(&eff8, &g_5v, CellSeries::S2, CellMv(4100), false, false);
    g_5v.update_sample(CellMv(4300), CellMa(2600), CellSeries::S2, false, 5000);
    pid_5v.observe_dynamics(&eff8, &g_5v, CellSeries::S2, CellMv(4300), false, false);
    assert!(!pid_5v.dcir.high_r_mode, "5V buck (!v_high_ok) must not trigger wide-window latch");

    // 3. Healthy 2S OP13 slow ramp (~44 mOhm, crossing vbat >= 4250mV) MUST evaluate DCIR and NOT latch.
    let mut g_ok2 = GaugeTracker::default();
    let mut pid_ok2 = PidState::default();
    for i in 0..=8 {
        let v = 4200 + i * 11; // 4200..4288mV, ~44 mOhm
        let ib = 1000 + i * 250; // 1000..3000mA
        let t = 1000 + (i as u64) * 1000;
        g_ok2.update_sample(CellMv(v), CellMa(ib), CellSeries::S2, true, t);
        pid_ok2.observe_dynamics(&eff8, &g_ok2, CellSeries::S2, CellMv(v), true, false);
    }
    assert_eq!(pid_ok2.dcir.last_r_mohm, 44, "healthy 2S wide-window test must actually evaluate DCIR");
    assert!(!pid_ok2.dcir.high_r_mode, "healthy 2S (~44mOhm) must not latch high_r_mode");
}

#[test]
fn test_failsafe_memory_derate_and_two_trip_breaker() {
    assert_eq!(FAILSAFE_MAX_TRIPS, 2);

    // 1. Pure helper edge cases.
    assert_eq!(compute_failsafe_derate_cap(4602, 4500, 910, 5000, None), BusMa(3681));
    assert_eq!(compute_failsafe_derate_cap(0, 3588, 910, 5000, None), BusMa(2870));
    assert_eq!(compute_failsafe_derate_cap(600, 600, 910, 5000, None), BusMa(910));
    assert_eq!(compute_failsafe_derate_cap(600, 600, 910, 700, None), BusMa(700));
    // Monotonic tightening: never rises above prev_ovp_cap.
    assert_eq!(
        compute_failsafe_derate_cap(4800, 4800, 910, 5000, Some(BusMa(3681))),
        BusMa(3681)
    );
    assert_eq!(
        compute_failsafe_derate_cap(3500, 3500, 910, 5000, Some(BusMa(3681))),
        BusMa(2800)
    );

    // 2. Real step_tick lifecycle: 1st FAILSAFE -> derate & conservative PPS survive recover;
    //    2nd FAILSAFE -> session breaker latches `PHASE=failsafe_latched`.
    let (base, env) = make_temp_env("fs_memory_breaker");
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64| TickObs {
        now_ms,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 72,
            vbat_mv,
            ibat_ma,
            batt_temp: 235,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    // Engage normally at 4300mV, then hit instant FAILSAFE (>= 4610mV) at 4602mA
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4300, 4602));
    let _ = ctl.engine.step_tick(&mk_obs(2000, 4610, 4602));
    assert!(ctl.engine.is_failsafe_latched());
    assert_eq!(ctl.engine.session.ovp_cap_ma, Some(BusMa(3681)));
    // Recover below failsafe_recover_mv (4200mV)
    let _ = ctl.engine.step_tick(&mk_obs(4000, 4180, 0));
    assert_eq!(ctl.engine.session.failsafe_trip_count, 1);
    assert!(ctl.engine.session.conservative_cell);
    assert_eq!(ctl.engine.effective_cap_ma(), 3681);

    ctl.write_state_file();
    let st1 = fs::read_to_string(env.state_file()).unwrap();
    assert!(!st1.contains("PHASE=failsafe_latched\n"));

    // Re-engage respects derated cap (<= 3681mA)
    let _ = ctl.engine.step_tick(&mk_obs(6000, 4180, 4200));
    assert!(
        ctl.engine.target_ma() <= 3681,
        "re-engage after 1st FAILSAFE must respect derated cap 3681mA, got {}",
        ctl.engine.target_ma()
    );

    // 2nd FAILSAFE latch -> circuit breaker trips on recovery
    let _ = ctl.engine.step_tick(&mk_obs(7000, 4610, 3500));
    assert!(ctl.engine.is_failsafe_latched());
    let _ = ctl.engine.step_tick(&mk_obs(9000, 4180, 0));
    assert_eq!(ctl.engine.session.failsafe_trip_count, 2);
    assert_eq!(ctl.engine.session.ovp_cap_ma, Some(BusMa(2800)));

    ctl.write_state_file();
    let st2 = fs::read_to_string(env.state_file()).unwrap();
    assert!(
        st2.contains("PHASE=failsafe_latched\n"),
        "2nd FAILSAFE recovery must report PHASE=failsafe_latched, got:\n{}",
        st2
    );

    // WebUI CSV summary counts FAILSAFE_BREAKER under PROTECT_HITS.
    let csv_name = "cvchg-run-1799999999.csv";
    let csv_body = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
1799999999.0,init,,,,,,,start series=2S\n\
1799999999.5,72,4605,4602,235,9200,8,4000,FAILSAFE\n\
1799999999.9,72,4180,0,235,4930,8,0,FAILSAFE_BREAKER\n";
    fs::create_dir_all(&env.log_dir).unwrap();
    fs::write(env.log_dir.join(csv_name), csv_body).unwrap();
    let (rc, out) = dispatch_webui(&env, &["csv_read".into(), csv_name.into()]);
    assert_eq!(rc, 0, "{}", out);
    assert!(out.contains("PROTECT_HITS=2\n"), "expected PROTECT_HITS=2, got:\n{}", out);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_repeat_hard_red_locks_soft_cap_across_cv_only_and_unlatch() {
    assert_eq!(HARD_RED_LOCK_EPISODES, 2);
    assert_eq!(HARD_RED_REPEAT_WINDOW_MS, 120_000);

    let cfg = Config::default();
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495, stop=4530

    // 1. Mid-SOC (71% < 85%) Episode 1: two consecutive 500ms HARD_RED ticks count as ONE episode.
    let mut pid = PidState::default();
    let mut g = GaugeTracker::default();
    assert!(!pid.latch_hard_red_soft_cap(BusMa(3800), false, 10_000));
    assert!(!pid.latch_hard_red_soft_cap(BusMa(3496), false, 10_500));
    assert_eq!(pid.ratchet.episodes, 1);
    assert!(!pid.ratchet.locked);
    assert_eq!(pid.ratchet.cap, Some(BusMa(3496)));

    // Controller mid-SOC CV_ONLY must preserve soft_cap (via real step_tick).
    let (base, env) = make_temp_env("hr_lock_cv");
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9100,
            ui_soc: 71,
            vbat_mv: 4400,
            ibat_ma: 3600,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl.engine.active_mut().unwrap().pid.ratchet.cap = Some(BusMa(3496));
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9100,
            ui_soc: 71,
            vbat_mv: 4555,
            ibat_ma: 3600,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(ctl.engine.active().unwrap().cv_stage.is_cv_only());
    assert_eq!(
        ctl.engine.active().unwrap().pid.ratchet.cap,
        Some(BusMa(3496)),
        "mid-SOC CV_ONLY must not wipe soft_cap_ma"
    );
    let _ = fs::remove_dir_all(&base);

    // Drop below eff.warn (4495mV) with fresh frame -> re-arms episode detector.
    g.update_sample(CellMv(4540), CellMa(3500), CellSeries::S2, true, 20_000);
    g.update_sample(CellMv(4440), CellMa(2900), CellSeries::S2, true, 21_000);
    pid.observe_dynamics(&eff8, &g, CellSeries::S2, CellMv(4440), true, false);
    assert!(!pid.ratchet.in_episode);

    // 2. Episode 2 within 120s locks `soft_cap_ma` for the session.
    let locked_now = pid.latch_hard_red_soft_cap(BusMa(3200), false, 45_000);
    assert!(locked_now);
    assert!(pid.ratchet.locked);
    assert_eq!(pid.ratchet.episodes, 2);
    assert_eq!(pid.ratchet.cap, Some(BusMa(3200)));

    // Simulate CV_UNLATCH + 5 consecutive fresh frames below eff.warn: cap stays strictly locked at 3200.
    pid.freeze_raise = false;
    for i in 0..5_u64 {
        let v = 4420 + (i as i64) * 5;
        let ib = 2800 + (i as i64) * 50;
        g.update_sample(CellMv(v), CellMa(ib), CellSeries::S2, true, 50_000 + i * 1000);
        let out = pid.t_step_ctx(
            &cfg,
            &eff8,
            &g,
            8,
            2,
            v,
            ib,
            71,
            false,
            true,
            false,
            5000,
            5000,
            1000,
            0,
            3200,
            3200,
            PidStepContext::default(),
        );
        assert_eq!(pid.ratchet.cap, Some(BusMa(3200)));
        assert!(out.target_current <= 3200);
    }

    // Even under permanent_cv (high SOC), locked cap is preserved and monotonically tightened.
    pid.latch_overvolt_soft_cap(BusMa(2900), true);
    assert_eq!(pid.ratchet.cap, Some(BusMa(2900)));
    pid.reset_after_timer_reset(&eff8, CellMv(4300), 60_000);
    assert_eq!(pid.ratchet.cap, Some(BusMa(2900)));
    assert!(pid.ratchet.locked);

    // Full protocol switch clears the lock cleanly.
    pid.reset_for_proto_switch(61_000);
    assert!(!pid.ratchet.locked);
    assert_eq!(pid.ratchet.episodes, 0);
    assert_eq!(pid.ratchet.cap, None);

    // 3. Window expiry: isolated 2nd episode > 120s later resets counter to 1 without locking.
    let mut pid_exp = PidState::default();
    assert!(!pid_exp.latch_hard_red_soft_cap(BusMa(3800), false, 10_000));
    pid_exp.ratchet.in_episode = false;
    assert!(!pid_exp.latch_hard_red_soft_cap(BusMa(3600), false, 150_000));
    assert_eq!(pid_exp.ratchet.episodes, 1);
    assert!(!pid_exp.ratchet.locked);
}

#[test]
fn test_pkx110_1s_pps_ibus_guard_and_wide_r_zero_fp() {
    let cfg = Config::default();
    let dev = lookup_profile("PKX110").expect("PKX110 profile must exist");
    assert_eq!(dev.cell_series, 1);

    let mut cfg_pkx = cfg.clone();
    cfg_pkx.setpoint = dev.setpoint_mv;
    cfg_pkx.pps_setpoint = dev.pps_setpoint_mv;
    cfg_pkx.volt_max = dev.volt_max_mv;
    cfg_pkx.hard_red = dev.hard_red_mv;
    cfg_pkx.failsafe = dev.failsafe_mv;
    let eff_pkx = compute_eff_thresholds(&cfg_pkx, 8); // sp=4540, warn=4485, stop=4520

    // 1. Replay actual PKX110 + Lenovo MC-688 ramp (02:09:20..02:09:58): ~51..68 mOhm -> MUST NOT latch high_r_mode.
    let mut g = GaugeTracker::default();
    let mut pid = PidState::default();
    let pkx_ramp: &[(i64, i64, u64)] = &[
        (4248, 3479, 20_000),
        (4285, 4024, 31_000),
        (4372, 5532, 41_000),
        (4470, 7171, 51_000),
        (4529, 8395, 55_000),
        (4539, 8533, 57_000),
        (4551, 8761, 58_000),
    ];
    for &(vbat, ibat, t) in pkx_ramp {
        g.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S1, true, t);
        pid.observe_dynamics(&eff_pkx, &g, CellSeries::S1, CellMv(vbat), true, false);
    }
    assert!(!pid.dcir.high_r_mode, "healthy PKX110 1S MC-688 ramp must not latch high_r_mode");

    // 2. Verify 1S 2:1 CP scaling restores tight PPS envelope & HARD_RED cutback (fixing v2.2.0 bug).
    let ibus_0958 = CellSeries::S1.cell_to_bus(CellMa(8761), true);
    let ibus_1631 = CellSeries::S1.cell_to_bus(CellMa(6395), true);
    assert_eq!(ibus_0958, BusMa(4380));
    assert_eq!(ibus_1631, BusMa(3197));

    let env_stop = compute_pps_envelope_with_ctx(
        &eff_pkx,
        &g,
        8,
        4551,
        ibus_0958.0,
        67,
        false,
        true,
        PpsEnvContext::default(),
    );
    assert_eq!(env_stop, 4130, "1S STOP_ZONE fast-rise must clamp to ibus-250 (4130mA), not 8511mA");

    let cut = TwoStageArbiter::build_hard_red_cut(FastProto::Pps, false, ibus_1631, BusMa(4464), BusMa(4464));
    assert!(
        cut.target.0 <= ibus_1631.0 - 250,
        "1S HARD_RED must cut below ibus-250 ({}), got {}",
        ibus_1631.0 - 250,
        cut.target.0
    );
}

#[test]
fn test_diag_bundle_pure_rust_zip_crc32_and_dmesg_whitelist() {
    use crate::bundle::{crc32_ieee, filter_dmesg_charging_lines};

    // 1. Standard IEEE 802.3 CRC-32 test vector
    assert_eq!(crc32_ieee(b"123456789"), 0xcbf4_3926);
    assert_eq!(crc32_ieee(b""), 0);

    // 2. dmesg whitelist strictly keeps charging-driver lines & drops unrelated / cmdline lines
    let sample_dmesg = "\
[    0.000000] Kernel command line: androidboot.serialno=SECRET123 oplus_chg.debug=1\n\
[   10.100000] wlan0: connected to SSID_PRIVATE\n\
[  100.200000] [oplus_chg][INFO]: state_keep_update_cpa_power: cpa_power=55000\n\
[  101.300000] cvchg: warm_hook armed target=500\n\
[  102.400000] binder: 1234:5678 transaction failed\n\
[  103.500000] [oplus_pps]: wired_online=1 chg_type=8\n";
    let (filtered, count) = filter_dmesg_charging_lines(sample_dmesg, 2);
    assert_eq!(count, 2, "must cap at max_lines=2: {}", filtered);
    assert!(!filtered.contains("SECRET123"), "boot cmdline serialno must be excluded");
    assert!(!filtered.contains("SSID_PRIVATE"), "non-charging wlan line must be excluded");
    assert!(!filtered.contains("binder:"), "non-charging binder line must be excluded");
    assert!(filtered.contains("warm_hook armed"));
    assert!(filtered.contains("wired_online=1"));

    // 3. End-to-end WebUI `export bundle` builds valid PKZIP with verified CRC-32 & empty-CSV skip
    let (base, env) = make_temp_env("diag_bundle");
    fs::create_dir_all(&env.log_dir).unwrap();
    fs::write(env.log_file(), "[12:00:00] ENGAGE type=15 soc=50\n").unwrap();
    fs::write(env.state_file(), "PHASE=engaged\nENGAGED=1\n").unwrap();
    // 1-row empty CSV must be skipped; valid 3-row CSV must be included
    fs::write(
        env.log_dir.join("cvchg-run-1700000001.csv"),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n1700000001.0,init,,,,,,,start series=2S\n",
    )
    .unwrap();
    fs::write(
        env.log_dir.join("cvchg-run-1700000002.csv"),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
         1700000002.0,init,,,,,,,start series=2S\n\
         1700000003.0,50,4100,3000,320,8600,15,3000,adj=1 err=460 int=0\n\
         1700000004.0,50,4120,3500,321,8700,15,3500,adj=1 err=440 int=100\n",
    )
    .unwrap();

    let (rc, out) = dispatch_webui(&env, &["export".into(), "bundle".into(), "dmesg=0".into()]);
    assert_eq!(rc, 0, "export bundle failed: {}", out);
    assert!(out.contains("RESULT=ok\n"), "{}", out);
    assert!(out.contains("CSV_COUNT=1\n"), "must skip 1-row empty CSV: {}", out);
    assert!(out.contains("DMESG_LINES=0\n"), "dmesg=0 must skip dmesg: {}", out);

    let zip_path = out
        .lines()
        .find_map(|l| l.strip_prefix("PATH="))
        .expect("PATH line missing");
    let raw = fs::read(zip_path).expect("zip file must exist");
    assert!(raw.len() > 100);
    // Verify PKZIP local header magic & EOCD signature
    assert_eq!(&raw[0..4], b"PK\x03\x04");
    assert_eq!(&raw[raw.len() - 22..raw.len() - 18], b"PK\x05\x06");

    // Walk all local file headers, verifying CRC-32 and collecting archive filenames
    let mut off = 0usize;
    let mut names = Vec::new();
    while off + 30 <= raw.len() && &raw[off..off + 4] == b"PK\x03\x04" {
        let method = u16::from_le_bytes([raw[off + 8], raw[off + 9]]);
        let crc = u32::from_le_bytes([raw[off + 14], raw[off + 15], raw[off + 16], raw[off + 17]]);
        let sz = u32::from_le_bytes([raw[off + 18], raw[off + 19], raw[off + 20], raw[off + 21]]) as usize;
        let nlen = u16::from_le_bytes([raw[off + 26], raw[off + 27]]) as usize;
        let elen = u16::from_le_bytes([raw[off + 28], raw[off + 29]]) as usize;
        assert_eq!(method, 0, "expected STORE method");
        let name = std::str::from_utf8(&raw[off + 30..off + 30 + nlen]).unwrap().to_string();
        let payload_start = off + 30 + nlen + elen;
        let payload = &raw[payload_start..payload_start + sz];
        assert_eq!(crc32_ieee(payload), crc, "CRC-32 mismatch for {}", name);
        names.push(name);
        off = payload_start + sz;
    }
    assert!(names.contains(&"manifest.txt".to_string()));
    assert!(names.contains(&"recon.txt".to_string()));
    assert!(names.contains(&"nodes.txt".to_string()));
    assert!(names.contains(&"cvchg.conf".to_string()));
    assert!(names.contains(&"state.txt".to_string()));
    assert!(names.contains(&"logs/cvchg.log".to_string()));
    assert!(names.contains(&"csv/cvchg-run-1700000002.csv".to_string()));
    assert!(!names.contains(&"csv/cvchg-run-1700000001.csv".to_string()));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_audit_fixes_failsafe_failclosed_last_written_and_single_observe() {
    use crate::control::{ControlOut, PidState, RegInput, TickEvent};

    // 1a. FAILSAFE latch (Option 1A): uses enter_phase(), releases control forces while keeping CHG_DISABLE=1
    {
        let (base, env) = make_temp_env("audit_fs_latch_1a");
        let mut ctl = Controller::new(env.clone());
        ctl.disarm_cleanup_for_test();
        let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64| TickObs {
            now_ms,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            batt: Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 50,
                vbat_mv,
                ibat_ma,
                batt_temp: 330,
                ..Default::default()
            }),
            ..TickObs::default()
        };
        let out1 = ctl.engine.step_tick(&mk_obs(1000, 4200, 3000));
        ctl.apply_tick_output(out1);
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active")).unwrap().trim(),
            "1"
        );
        assert_eq!(ctl.engine.last_chgtype, 15);
        assert!(!ctl.engine.session.thermal.hist.is_empty());

        // Instant FAILSAFE (>= 4610mV) latches immediately
        let out2 = ctl.engine.step_tick(&mk_obs(2000, 4610, 3000));
        assert!(ctl.engine.is_failsafe_latched());
        assert_eq!(ctl.engine.last_chgtype, 0, "latch must run enter_phase() and clear last_chgtype");
        assert!(ctl.engine.session.thermal.hist.is_empty(), "latch must clear thermal history");
        let logs: Vec<&str> = out2
            .events
            .iter()
            .filter_map(|e| match e {
                TickEvent::Log(s) => Some(s.as_str()),
                _ => None,
            })
            .collect();
        assert!(
            logs.iter().any(|l| l.contains("control forces released, CHG_DISABLE kept")),
            "latch log must match Option 1A behavior: {:?}",
            logs
        );
        assert!(!logs.iter().any(|l| l.contains("(no release)")));

        ctl.apply_tick_output(out2);
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active")).unwrap().trim(),
            "1"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_val")).unwrap().trim(),
            "1"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active")).unwrap().trim(),
            "0"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("FV_MAX/force_active")).unwrap().trim(),
            "0"
        );
        let _ = fs::remove_dir_all(&base);
    }

    // 1b. FAILSAFE fail-closed: if CHG_DISABLE write fails, must NOT release *_CURR / FV_MAX
    {
        let (base, env) = make_temp_env("audit_fs_failclosed");
        let mut ctl = Controller::new(env.clone());
        ctl.disarm_cleanup_for_test();
        let mk_obs = |now_ms: u64, vbat_mv: i64| TickObs {
            now_ms,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            batt: Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 50,
                vbat_mv,
                ibat_ma: 3000,
                batt_temp: 330,
                ..Default::default()
            }),
            ..TickObs::default()
        };
        let out1 = ctl.engine.step_tick(&mk_obs(1000, 4200));
        ctl.apply_tick_output(out1);
        for hk in ["full_hook", "warm_hook", "pdo_hook"] {
            assert_eq!(
                fs::read_to_string(env.cvchg_param_dir.join(hk)).unwrap().trim(),
                "1",
                "{} should be active after engage",
                hk
            );
        }
        // Force CHG_DISABLE/force_val write to fail regardless of UID (directory cannot be written as file)
        let fv = env.vot_dir.join("CHG_DISABLE/force_val");
        let _ = fs::remove_file(&fv);
        fs::create_dir(&fv).unwrap();

        let out2 = ctl.engine.step_tick(&mk_obs(2000, 4610));
        ctl.apply_tick_output(out2);
        assert!(ctl.engine.write_fail, "CHG_DISABLE write failure must mark write_fail");
        for hk in ["full_hook", "warm_hook", "pdo_hook"] {
            assert_eq!(
                fs::read_to_string(env.cvchg_param_dir.join(hk)).unwrap().trim(),
                "0",
                "fail-closed: {} must be cleared when CHG_DISABLE failed",
                hk
            );
        }
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active")).unwrap().trim(),
            "1",
            "fail-closed: must NOT release UFCS_CURR when CHG_DISABLE failed"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("FV_MAX/force_active")).unwrap().trim(),
            "1"
        );
        let _ = fs::remove_dir_all(&base);
    }

    // 2. Pre-latch FAILSAFE syncs a.last_written so next-tick light EMERG steps down a full 50mA UFCS quantum,
    //    and finish_timer_reset(-1) propagates force_write=true through PidOutput into ControlOut::Active.
    {
        let (base, env) = make_temp_env("audit_last_written_sync");
        let mut ctl = Controller::new(env.clone());
        ctl.disarm_cleanup_for_test();
        let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64| TickObs {
            now_ms,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            batt: Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 50,
                vbat_mv,
                ibat_ma,
                batt_temp: 330,
                ..Default::default()
            }),
            ..TickObs::default()
        };
        // Engage at 4200mV / 4000mA
        let _ = ctl.engine.step_tick(&mk_obs(1000, 4200, 4000));
        let lw_before = ctl.engine.active().unwrap().last_written;
        assert!(lw_before.0 >= 3000, "initial last_written should be synced: {:?}", lw_before);

        // Hit 1/3 FAILSAFE (exactly cfg.failsafe, below fs_instant) -> cuts target to derate_floor_ma (910 -> quantized 900)
        let fs_mv = ctl.engine.cfg.failsafe;
        let out_fs = ctl.engine.step_tick(&mk_obs(2000, fs_mv, 4000));
        assert!(!ctl.engine.is_failsafe_latched());
        assert_eq!(
            out_fs.hw.control,
            ControlOut::Active { proto: FastProto::Ufcs, bus_ma: 900, force_write: true }
        );
        assert_eq!(
            ctl.engine.active().unwrap().last_written,
            BusMa(900),
            "pre-latch FAILSAFE must sync a.last_written to quantized 900mA"
        );

        // Next tick drops slightly to light EMERG (volt_max + 2mV -> step_pct = 1 + 2/3 = 1%,
        // base = min(target=910, ibat_ibus=910) = 910 -> 910 * 99 / 100 = 900; without synced
        // last_written=900 pullback, UFCS stays stuck at target=900 / bus_ma=900!).
        let emerg_mv = ctl.engine.eff.volt_max + 2;
        let out_em = ctl.engine.step_tick(&mk_obs(3000, emerg_mv, 910));
        assert_eq!(
            ctl.engine.active().unwrap().target,
            BusMa(850),
            "UFCS EMERG overvolt_pullback must step target down from synced last_written (900 - 50 = 850)"
        );
        assert_eq!(
            out_em.hw.control,
            ControlOut::Active { proto: FastProto::Ufcs, bus_ma: 850, force_write: true },
            "UFCS EMERG overvolt_pullback must step bus_ma down to 850"
        );
        assert_eq!(ctl.engine.active().unwrap().last_written, BusMa(850));

        // Simulate post-TIMER_RESET where only engine.active.last_written is -1 (without relying on rec.last_hw_ma)
        ctl.engine.active_mut().unwrap().last_written = BusMa(-1);
        let sp_mv = ctl.engine.eff.setpoint;
        let out_fw = ctl.engine.step_tick(&mk_obs(4000, sp_mv, 850));
        match out_fw.hw.control {
            ControlOut::Active { force_write, bus_ma, .. } => {
                assert!(force_write, "PidOutput must propagate force_write=true when last_written < 0");
                assert_eq!(ctl.engine.active().unwrap().last_written, BusMa(bus_ma));
            }
            other => panic!("expected Active control output, got {:?}", other),
        }
        let _ = fs::remove_dir_all(&base);
    }

    // 3. PidState::step() does NOT redundantly call observe_dynamics() internally
    {
        let cfg = Config::default();
        let eff = compute_eff_thresholds(&cfg, 8);
        let mut g = GaugeTracker::default();
        g.update_sample(CellMv(4200), CellMa(1000), CellSeries::S2, true, 1000);
        g.update_sample(CellMv(4380), CellMa(2000), CellSeries::S2, true, 2000); // 180mOhm >= HIGH_R_MIN_VBAT_MV

        let mut pid = PidState::default();
        let _ = pid.step(&RegInput {
            cfg: &cfg,
            eff: &eff,
            gauge: &g,
            proto: FastProto::Pps,
            series: CellSeries::S2,
            vbat: CellMv(4380),
            vbus_mv: 9000,
            ibat_ibus: BusMa(2000),
            soc: 50,
            discharging: false,
            v_high_ok: true,
            cv_only: false,
            cap: BusMa(5000),
            tfg_protect: None,
            thermal_ceil: BusMa(5000),
            pps_env: None,
            kernel_safety: None,
            dt_ms: 1000,
            target: BusMa(2000),
            last_written: BusMa(2000),
            cool_mode: false,
        });
        assert!(
            pid.dcir.last_r_mohm == 0 && pid.dcir.r_est_mohm == 0,
            "PidState::step() must not call observe_dynamics() internally"
        );

        pid.observe_dynamics(&eff, &g, CellSeries::S2, CellMv(4380), true, false);
        assert_eq!(
            pid.dcir.last_r_mohm, 180,
            "explicit observe_dynamics() must compute 180mOhm cell DCIR"
        );
        assert!(pid.dcir.r_est_mohm > 0);
    }
}

#[test]
fn test_svooc_ap_unit_gates_quantization_cap_and_cleanup() {
    use crate::control::{parse_svooc_stat, read_kernel_safety};
    use crate::device::detect_ap_voocphy;
    use crate::power::cap_for_proto_full;
    use crate::sys::{clear_kernel_hooks, read_trimmed};

    // 1. 13-col svooc_stat parser + cp_fault & warm target extraction
    let st = parse_svooc_stat("1 1 1 42 73 30 120 4 1 1 440 495 500").unwrap();
    assert!(st.hooks_ready());
    assert_eq!(st.ap_seen, 42);
    assert_eq!(st.cp_fault_cap_ma(), Some(BusMa(3000)));
    assert_eq!(st.captured_warm_target(), Some(Temp01C(495)));
    assert!(parse_svooc_stat("1 1 1 short").is_none());

    // 2. FastProto::Svooc 100mA quantization & overvolt pullback
    assert_eq!(FastProto::from_chgtype(14), Some(FastProto::Svooc));
    assert_eq!(FastProto::Svooc.quantize_current(7380, false, 7300), 7300);
    assert_eq!(FastProto::Svooc.quantize_current(4190, false, 7300), 4100);
    assert_eq!(FastProto::Svooc.quantize_current(450, false, 7300), 500);
    assert_eq!(FastProto::Svooc.quantize_current(250, true, 7300), 300);
    assert_eq!(
        FastProto::Svooc.overvolt_pullback(5000, false, BusMa(5000), BusMa(5000), false),
        4900
    );

    // 3. SVOOC cap decoupled from low-UFCS cap_max (Find X8: 44W UFCS=4000mA, 80W SVOOC=7300mA)
    let pc = cap_for_proto_full(14, 80_000, 80_000, 4000, 5000, 7300, 0, 0).unwrap();
    assert_eq!(pc.cap_ma, 7300);
    let pc_hi = cap_for_proto_full(14, 150_000, 150_000, 9100, 5000, 12700, 0, 0).unwrap();
    assert_eq!(pc_hi.cap_ma, 12700);

    // 4. DT big-endian oplus,voocphy_support detection (1=ADSP false, 2/3=AP true) + cleanup
    let (base, env) = make_temp_env("svooc_ap_unit");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();

    // ADSP (1) -> false even if svooc_stat has ap_seen > 0
    fs::write(vooc_dt.join("oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_stat"), "1 1 1 10 0 0 0 0 0 0 0 0 0\n").unwrap();
    assert!(!detect_ap_voocphy(&env));

    // AP dual-CP (3) -> true (clear cache first)
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    assert!(detect_ap_voocphy(&env));

    // VOOC_CURR KernelSafety parser catches BAD_SUBBOARD_VOTER
    let vooc_curr_dir = env.vot_dir.join("VOOC_CURR");
    fs::create_dir_all(&vooc_curr_dir).unwrap();
    fs::write(
        vooc_curr_dir.join("status"),
        "VOOC_CURR: DEF_VOTER:\t\ten=1 v=9500\nVOOC_CURR: BAD_SUBBOARD_VOTER:\t\ten=1 v=2500\nVOOC_CURR: effective=BAD_SUBBOARD_VOTER type=Min v=2500\n",
    )
    .unwrap();
    let ks = read_kernel_safety(&env, 14);
    assert_eq!(ks.vote.as_ref().map(|v| v.voter.as_str()), Some("BAD_SUBBOARD_VOTER"));
    assert_eq!(ks.vote.as_ref().map(|v| v.limit), Some(BusMa(2500)));

    // clear_kernel_hooks resets svooc_ibus_ma / svooc_init_cap_ma / svooc_full_hook / svooc_warm_hook to 0
    fs::write(env.cvchg_param_dir.join("svooc_ibus_ma"), "7300\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_init_cap_ma"), "7300\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_full_hook"), "1\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_warm_hook"), "1\n").unwrap();
    clear_kernel_hooks(&env);
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_ibus_ma")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_init_cap_ma")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_full_hook")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_warm_hook")).as_deref(), Some("0"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_txbuff_stat_19col_and_init_cap_sync() {
    use crate::config::Config;
    use crate::control::parse_svooc_stat;
    use crate::device::{lookup_profile, DevicePolicy};
    use crate::service::sync_svooc_init_cap_for;
    use crate::sys::read_trimmed;

    // 1. 19-col svooc_stat parsing + backward compat with 16-col & 13-col
    let st19 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500 1 0 1 1 25 1").unwrap();
    assert!(st19.txbuff_ok);
    assert_eq!(st19.init_orig, 25);
    assert!(st19.init_sent);
    let st16 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500 1 0 1").unwrap();
    assert!(!st16.txbuff_ok && st16.init_orig == 0 && !st16.init_sent);
    let st13 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500").unwrap();
    assert!(!st13.txbuff_ok && st13.init_orig == 0 && !st13.init_sent);

    // 2. sync_svooc_init_cap_for gates: AP vs ADSP, enable/vooc switches, cap fallback & clamp
    let (base, env) = make_temp_env("svooc_init_cap_sync");
    let param = env.cvchg_param_dir.join("svooc_init_cap_ma");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(&param, "0\n").unwrap();
    let policy = DevicePolicy::from_profile(lookup_profile("PKG110").unwrap(), "6.1-android14-11-4k");
    let mut cfg = Config::default_for(&policy);

    // AP dual-CP (3) + default SVOOC_CV_ENABLE=0 -> stays 0
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("0"));

    // AP dual-CP (3) + SVOOC_CV_ENABLE=1 -> writes configured 6000
    cfg.svooc_cv_enable = 1;
    cfg.vooc_enable = 1;
    cfg.svooc_cap_max = 6000;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("6000"));

    // SVOOC_CAP_MAX=0 falls back to policy.svooc_cap_max() (7300 for PKG110)
    cfg.svooc_cap_max = 0;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("7300"));

    // SVOOC_CAP_MAX > 12700 clamps to 12700; non-100mA step quantizes down cleanly
    cfg.svooc_cap_max = 6050;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("6000"));
    cfg.svooc_cap_max = 15000;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("12700"));

    // VOOC_ENABLE=0 -> clears to 0
    cfg.vooc_enable = 0;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("0"));

    // ADSP (1) -> always 0 even when enabled
    cfg.vooc_enable = 1;
    cfg.svooc_cap_max = 7300;
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(vooc_dt.join("oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("0"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_init_cap_lifecycle_startup_protolost_hold_and_status() {
    use crate::control::thresholds::SvoocStat;
    use crate::control::{StartupObs, TickObs, TickOutput};
    use crate::sys::{read_trimmed, BatteryLog};
    use crate::webui::dispatch_webui;

    let (base, env) = make_temp_env("svooc_init_cap_lifecycle");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::write(env.device_model_cache_file(), "PKG110\n").unwrap();
    fs::write(&env.proc_modules, "cvchg 145808 0 - Live 0x0\n").unwrap();
    fs::write(&env.conf_path, "SVOOC_CV_ENABLE=1\nVOOC_ENABLE=1\nSVOOC_CAP_MAX=7300\n").unwrap();

    let init_param = env.cvchg_param_dir.join("svooc_init_cap_ma");
    let ibus_param = env.cvchg_param_dir.join("svooc_ibus_ma");
    // Distinct whitespace sentinel ("7300 \n") verifies startup reconcile silently syncs shadow
    // without issuing a redundant sysfs write when service.rs already pre-armed 7300.
    fs::write(&init_param, "7300 \n").unwrap();
    fs::write(&ibus_param, "0\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 12 73 0 5 0 1 1 440 495 500 1 0 1 1 25 1\n",
    )
    .unwrap();

    // 1. P1 regression: Controller startup `init_session` + first `reconcile(Released)` MUST NOT
    //    wipe pre-armed `svooc_init_cap_ma` back to 0 when AP VOOCPHY + SVOOC_CV_ENABLE=1,
    //    and MUST silently adopt matching pre-armed value without redundant sysfs write.
    let mut ctl = Controller::new(env.clone());
    let (init_hw, init_ev) = ctl.engine.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(320),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    assert_eq!(init_hw.hooks.svooc_init_cap_ma, 7300);
    ctl.apply_tick_output(TickOutput {
        hw: init_hw,
        events: init_ev,
        sleep_ms: 0,
        exit_code: None,
    });
    assert_eq!(
        fs::read_to_string(&init_param).unwrap(),
        "7300 \n",
        "startup reconcile must silently adopt matching pre-armed svooc_init_cap_ma without redundant write"
    );

    // 2. WebUI status exposes SVOOC_INIT_CAP_MA for diagnostics
    let (rc, st_out) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(
        st_out.contains("SVOOC_INIT_CAP_MA=7300\n"),
        "status must report SVOOC_INIT_CAP_MA=7300:\n{}",
        st_out
    );

    // 3. Engage AP SVOOC, then drop to PROTO_LOST (usb_online=1, wired_online=0):
    //    svooc_init_cap_ma must remain armed for mid-session SVOOC re-handshake.
    let sv_ok = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 12,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let out_eng = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4200,
            ibat_ma: 4800,
            ui_soc: 60,
            batt_temp: 340,
            wired_online: 1,
            charge_type: 14,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        ..Default::default()
    });
    ctl.apply_tick_output(out_eng);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("7300"));

    let out_lost = ctl.engine.step_tick(&TickObs {
        now_ms: 4000,
        usb_online: Some(true),
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4180,
            ibat_ma: 0,
            ui_soc: 60,
            batt_temp: 340,
            wired_online: 0,
            charge_type: 0,
            wired_vbus_mv: 5000,
            ..Default::default()
        }),
        ..Default::default()
    });
    assert_eq!(out_lost.hw.hooks.svooc_init_cap_ma, 7300);
    ctl.apply_tick_output(out_lost);
    assert_eq!(
        read_trimmed(&init_param).as_deref(),
        Some("7300"),
        "PROTO_LOST release must keep svooc_init_cap_ma armed for re-handshake"
    );

    // 4. Hot-config update SVOOC_CAP_MAX=6500 updates live param; HighTemp Hold clears to 0
    let mut cfg2 = ctl.engine.cfg.clone();
    cfg2.svooc_cap_max = 6500;
    let pol2 = ctl.engine.policy.clone();
    let _ = ctl.engine.apply_config_update(cfg2, pol2, 5000, true);
    let out_cfg = ctl.engine.step_tick(&TickObs {
        now_ms: 5500,
        usb_online: Some(true),
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4200,
            ibat_ma: 4800,
            ui_soc: 60,
            batt_temp: 340,
            wired_online: 1,
            charge_type: 14,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        ..Default::default()
    });
    assert_eq!(out_cfg.hw.hooks.svooc_init_cap_ma, 6500);
    ctl.apply_tick_output(out_cfg);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("6500"));

    // High-temp handover (>= 495) must clear svooc_init_cap_ma to 0
    let out_ht = ctl.engine.step_tick(&TickObs {
        now_ms: 7000,
        usb_online: Some(true),
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4200,
            ibat_ma: 4800,
            ui_soc: 60,
            batt_temp: 496,
            wired_online: 1,
            charge_type: 14,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        ..Default::default()
    });
    assert_eq!(out_ht.hw.hooks.svooc_init_cap_ma, 0);
    assert!(!out_ht.hw.hooks.any_kernel_hook());
    ctl.apply_tick_output(out_ht);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("0"));

    // 5. Controller Drop cleanup clears svooc_init_cap_ma to 0
    fs::write(&init_param, "7300\n").unwrap();
    drop(ctl);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("0"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_p0_p1_p2_audit_fixes() {
    use crate::control::thresholds::{KernelSafetyParseResult, KernelSafetyVote, SvoocStat};
    use crate::control::{
        parse_svooc_stat, read_effective_temp_bounds, ControlOut, CurrentActuator,
    };
    use crate::device::detect_voocphy_mode;

    // 1. 16-col & legacy 13-col svooc_stat parsing (ap_fast, pcc_bypass, vphy_warm_act, warm_hi)
    let st16 = parse_svooc_stat("1 1 1 42 73 30 120 4 1 1 440 495 500 1 1 1").unwrap();
    assert!(st16.hooks_ready() && st16.ap_fast && st16.pcc_bypass && st16.vphy_warm_act);
    assert_eq!(st16.captured_warm_target(), Some(Temp01C(495)));
    assert_eq!(st16.captured_warm_hi(), Some(Temp01C(500)));

    let st13 = parse_svooc_stat("1 1 1 42 73 0 10 0 1 1 440 495 500").unwrap();
    assert!(!st13.ap_fast && !st13.pcc_bypass && !st13.vphy_warm_act);
    assert_eq!(st13.captured_warm_hi(), Some(Temp01C(500)));

    // 2. First-class CurrentActuator & min_active_bus_ma decoupling
    assert_eq!(FastProto::Ufcs.current_actuator(), CurrentActuator::Votable("UFCS_CURR"));
    assert_eq!(FastProto::Pps.current_actuator(), CurrentActuator::Votable("PPS_CURR"));
    assert_eq!(
        FastProto::Svooc.current_actuator(),
        CurrentActuator::KernelParam("svooc_ibus_ma")
    );
    assert_eq!(FastProto::Svooc.min_active_bus_ma(), 300);
    assert_eq!(FastProto::Ufcs.min_active_bus_ma(), 0);

    // 3. Config validation & sanitization: VOOC_ENABLE=0 forbids SVOOC_CV_ENABLE=1
    let pol = DevicePolicy::op13_baseline();
    let mut cfg = Config::default_for(&pol);
    cfg.vooc_enable = 0;
    cfg.svooc_cv_enable = 1;
    let err = cfg.validate_for(&pol).unwrap_err();
    assert_eq!(err.code, "svooc_cv_needs_vooc");
    cfg.sanitize_for(&pol);
    assert_eq!(cfg.svooc_cv_enable, 0, "sanitize_for must auto-clear SVOOC_CV_ENABLE when VOOC_ENABLE=0");

    // 4. Recursive DT probe skips 0-byte boolean flags (like qcom,battery_charger) & finds nested 4-byte u32
    let (base, env) = make_temp_env("svooc_p0_p1_p2");
    fs::create_dir_all(env.dt_root.join("soc/qcom,battery_charger")).unwrap();
    fs::write(env.dt_root.join("soc/qcom,battery_charger/oplus,voocphy_support"), []).unwrap();
    fs::create_dir_all(env.dt_root.join("vendor_custom/nested_vooc")).unwrap();
    fs::write(
        env.dt_root.join("vendor_custom/nested_vooc/oplus,voocphy_support"),
        2u32.to_be_bytes(),
    )
    .unwrap();
    assert_eq!(detect_voocphy_mode(&env), (true, false));

    // DT=1 (ADSP) explicitly sets known_adsp=true even when svooc_stat reports ap_seen>0
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    let _ = fs::remove_dir_all(env.dt_root.join("vendor_custom"));
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 50 0 0 0 0 1 1 440 495 500 1 0 1\n",
    )
    .unwrap();
    assert_eq!(detect_voocphy_mode(&env), (false, true));

    // DT absent + svooc_stat ap_seen>0 -> runtime fallback detects (true, false)
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    let _ = fs::remove_dir_all(env.dt_root.join("soc/oplus,vooc"));
    assert_eq!(detect_voocphy_mode(&env), (true, false));

    // DT absent + ap_seen=0 -> (false, false), leaving runtime ap_seen>0 fallback unblocked in proto_eligible
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 0 0 0 0 0 0 0 0 0 0 0 0 0\n",
    )
    .unwrap();
    assert_eq!(detect_voocphy_mode(&env), (false, false));

    // 5. Controller::check_nodes succeeds on AP-VOOCPHY-only device (no UFCS_CURR / PPS_CURR)
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::remove_dir_all(env.vot_dir.join("UFCS_CURR")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
    let mut ctl_ap = Controller::new(env.clone());
    ctl_ap.disarm_cleanup_for_test();
    assert!(
        ctl_ap.check_nodes(),
        "AP-VOOCPHY-only device must pass check_nodes() without UFCS_CURR/PPS_CURR"
    );

    // 6. read_effective_temp_bounds honors svooc_stat 49.5C & WebUI status reports HT_HOLD=1 at 495
    fs::write(env.device_model_cache_file(), "PKB110\n").unwrap();
    fs::write(&env.conf_path, "SVOOC_CV_ENABLE=1\nVOOC_ENABLE=1\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 20 73 0 10 0 1 1 440 495 500 1 1 1\n",
    )
    .unwrap();
    let (cfg_pkb, pol_pkb) = load_config_and_policy(&env);
    let tb_sv = read_effective_temp_bounds(&env, &cfg_pkb, &pol_pkb, Some(14));
    assert_eq!(tb_sv.engage_max, Temp01C(495));
    assert_eq!(tb_sv.full_hook_max, Temp01C(495));

    fs::write(
        &env.content_file,
        ",495,480,4350,4348,-8000,55,55,1,14,0,4000,9200,55,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (rc, st_out) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st_out.contains("HT_HOLD=1\n"), "SVOOC at 49.5C must report HT_HOLD=1:\n{}", st_out);
    assert!(st_out.contains("POLICY_WARM_TARGET=495\n"), "SVOOC takeover must report 495 warm target:\n{}", st_out);

    // 7. ENGAGE merges cp_fault_cap_ma on tick 1; KernelSafety 0mA / 200mA releases SVOOC; 400mA does NOT round up to 500mA
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let sv_fault = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 10,
        req_lvl: 30,
        cp_fault: 30,
        curr_patched: 1,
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
    let mk_sv_obs = |now_ms: u64, sv: Option<SvoocStat>, ks: Option<i64>| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv,
        kernel_safety: KernelSafetyParseResult {
            vote: ks.map(|ma| KernelSafetyVote {
                voter: "BTB_TEMP_OVER_VOTER".to_string(),
                limit: BusMa(ma),
                hard_stop: ma == 0,
            }),
            malformed_lines: 0,
            node_missing: false,
        },
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4150,
            ibat_ma: 9000,
            batt_temp: 330,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // Tick 1 ENGAGE with cp_fault=30 (3000mA) while ibat=9000mA (4500mA bus on 1S) -> initial target must be <= 3000mA!
    let out1 = ctl.engine.step_tick(&mk_sv_obs(1000, sv_fault, None));
    match out1.hw.control {
        ControlOut::Active { proto: FastProto::Svooc, bus_ma, .. } => {
            assert!(
                (300..=3000).contains(&bus_ma),
                "ENGAGE tick 1 must apply cp_fault_cap_ma (<=3000mA), got {}",
                bus_ma
            );
        }
        other => panic!("expected Active SVOOC on ENGAGE, got {:?}", other),
    }

    // KernelSafety = 400mA in CC must write 400mA (NOT round up to 500mA!)
    let out400 = ctl.engine.step_tick(&mk_sv_obs(2000, sv_fault, Some(400)));
    assert_eq!(
        out400.hw.control,
        ControlOut::Active { proto: FastProto::Svooc, bus_ma: 400, force_write: false }
    );

    // KernelSafety = 200mA (< 300mA SVOOC wire min) must release to stock & turn off SVOOC hooks
    let out200 = ctl.engine.step_tick(&mk_sv_obs(3000, sv_fault, Some(200)));
    assert!(
        matches!(out200.hw.control, ControlOut::Released { .. }),
        "SVOOC KernelSafety=200mA must release to stock, got {:?}",
        out200.hw.control
    );
    assert!(!out200.hw.hooks.svooc_full && !out200.hw.hooks.svooc_warm);

    // KernelSafety = 0mA hard stop must also release to stock & turn off SVOOC hooks
    let out0 = ctl.engine.step_tick(&mk_sv_obs(4000, sv_fault, Some(0)));
    assert!(matches!(out0.hw.control, ControlOut::Released { .. }));
    assert!(!out0.hw.hooks.svooc_full && !out0.hw.hooks.svooc_warm);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_tfg_guard_adsp_assist_and_unified_495_temp_bounds() {
    use crate::control::thresholds::{KernelSafetyParseResult, KernelSafetyVote, TfgStat};
    use crate::control::{parse_tfg_stat, ControlOut, TfgGuardState, ADSP_VOOC_RATCHET_SOC};

    // 1. parse_tfg_stat + TfgGuardState smooth derate, hysteresis release & staleness guard
    let st = parse_tfg_stat("1 752 14").unwrap();
    assert!(st.ok && st.temp_01c == Temp01C(752) && st.seq == 14);
    assert!(parse_tfg_stat("1 2000 1").is_none());
    assert!(parse_tfg_stat("1 500 -1").is_none());

    let mut tg = TfgGuardState::default();
    assert_eq!(
        tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(650), seq: 1 }), BusMa(13_600), BusMa(910), 1000),
        None
    );
    let _ = tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(725), seq: 2 }), BusMa(13_600), BusMa(910), 3000);
    assert!(tg.active);
    let c1 = tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(760), seq: 3 }), BusMa(13_600), BusMa(910), 5000).unwrap();
    assert!(c1.0 < 13_600, "T_FG=76.0°C must cut ceiling below 13600mA, got {}", c1.0);
    let c2 = tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(780), seq: 4 }), BusMa(13_600), BusMa(910), 7000).unwrap();
    assert!(c2.0 <= c1.0 - 1000, "T_FG=78.0°C must rapidly pull back, c1={} c2={}", c1.0, c2.0);
    assert_eq!(
        tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(780), seq: 4 }), BusMa(13_600), BusMa(910), 25_000),
        None
    );
    assert!(!tg.active);

    // 2. Unified 49.5°C (495) ceiling across BOTH OP13 (OVER_HIGH=510) and MT6993 (OVER_HIGH=500)
    for model in ["PJZ110", "PLG110"] {
        let pol = DevicePolicy::from_profile(lookup_profile(model).unwrap(), "6.6-android15-8-4k");
        let mut cfg = Config::default_for(&pol);
        assert_eq!(cfg.engage_max_temp, 495);
        assert_eq!(cfg.engage_resume_temp, 475);
        assert_eq!(cfg.full_hook_max_temp, 495);
        cfg.thermal_target = 500;
        assert_eq!(cfg.validate_for(&pol).unwrap_err().detail, "THERMAL_TARGET");
        cfg.thermal_target = 495;
        assert!(cfg.validate_for(&pol).is_ok());
        // Legacy v2.3.0 config migration: 500 auto-clamps cleanly to 495 on sanitize_for
        cfg.thermal_target = 500;
        cfg.engage_max_temp = 500;
        cfg.full_hook_max_temp = 500;
        cfg.sanitize_for(&pol);
        assert_eq!(cfg.thermal_target, 450);
        assert_eq!(cfg.engage_max_temp, 495);
        assert_eq!(cfg.full_hook_max_temp, 495);
    }

    // 3. Unified SVOOC_CV_ENABLE=1 on ADSP PJZ110:
    //    - Enters AdspVoocAssist (VOOC_CURR + COOL_DOWN=0 + svooc_warm=49.5C + shell_back), NEVER touches FV_MAX or svooc_full
    //    - Anti-windup anchors ith_cur near live ibat_ibus when warming toward THERMAL_TARGET
    //    - At SOC >= 76%, ceiling is strictly non-increasing (matching stock pre_ret_info ratchet)
    //    - Releases ALL cleanly at 49.5°C (495) and resumes at <= 47.5°C (475)
    let (base, env) = make_temp_env("adsp_vooc_unified_495");
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_val"), "0\n").unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_active"), "0\n").unwrap();
    fs::write(
        &env.conf_path,
        "THERMAL_TARGET=460\nVOOC_ENABLE=1\nSVOOC_CV_ENABLE=1\nSHELL_TEMP_INJECT=1\nSHELL_TEMP_INJECT_VAL=360\n",
    )
    .unwrap();

    fs::write(env.cvchg_param_dir.join("tfg_stat"), "1 695 8\n").unwrap();
    let (rc, st_txt) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st_txt.contains("CAPS_ADSP_VOOC_ASSIST=1\n"), "{}", st_txt);
    assert!(st_txt.contains("TFG_STAT=1 695 8\n"), "{}", st_txt);
    assert!(st_txt.contains("POLICY_ENGAGE_MAX_TEMP=495\n"), "{}", st_txt);

    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    assert!(ctl.engine.caps.supports_adsp_vooc_assist());

    let mk_obs = |now_ms: u64, soc: i64, temp: i64, ibat: i64, ks: Option<i64>| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        kernel_safety: KernelSafetyParseResult {
            vote: ks.map(|ma| KernelSafetyVote {
                voter: "BAD_SUBBOARD_VOTER".to_string(),
                limit: BusMa(ma),
                hard_stop: ma == 0,
            }),
            malformed_lines: 0,
            node_missing: false,
        },
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: soc,
            vbat_mv: 4200,
            ibat_ma: ibat,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // Cold plug-in at 45.5°C while still at 5V (both pre-negotiation DCP type=4 and SVOOC 5V type=14)
    // MUST proactively arm svooc_warm_hook + shell_back BEFORE v_high_ok so OEM 44°C WARM never blocks handshake.
    let mut cold_dcp = mk_obs(500, 50, 455, 0, None);
    cold_dcp.batt.as_mut().unwrap().charge_type = 4;
    cold_dcp.batt.as_mut().unwrap().wired_vbus_mv = 5150;
    let out_cold_dcp = ctl.engine.step_tick(&cold_dcp);
    assert!(!ctl.engine.is_adsp_assist());
    assert!(out_cold_dcp.hw.hooks.svooc_warm, "45.5°C 5V pre-negotiation must pre-arm svooc_warm_hook");
    assert_eq!(out_cold_dcp.hw.hooks.shell_inject_val, Some(360));

    let mut cold_sv5v = mk_obs(750, 50, 455, 0, None);
    cold_sv5v.batt.as_mut().unwrap().wired_vbus_mv = 5170;
    let out_cold_sv5v = ctl.engine.step_tick(&cold_sv5v);
    assert!(!ctl.engine.is_adsp_assist());
    assert!(out_cold_sv5v.hw.hooks.svooc_warm, "45.5°C SVOOC 5V must pre-arm svooc_warm_hook");
    assert_eq!(out_cold_sv5v.hw.hooks.shell_inject_val, Some(360));

    // At 45.0°C on SVOOC(14) (above old 43.8°C cap, below unified 49.5°C): active AdspVoocAssist + svooc_warm + shell_inject + CSV row!
    let out1 = ctl.engine.step_tick(&mk_obs(1000, 50, 450, 6000, None));
    assert!(ctl.engine.is_adsp_assist());
    assert!(out1.hw.hooks.svooc_warm, "ADSP assist must arm svooc_warm_hook (49.5°C)");
    assert!(!out1.hw.hooks.svooc_full && !out1.hw.hooks.full && !out1.hw.hooks.ladder);
    assert_eq!(out1.hw.hooks.shell_inject_val, Some(360));
    let csv_row = out1.events.iter().find_map(|e| match e {
        crate::control::TickEvent::Csv(r) => Some(r),
        _ => None,
    }).expect("AdspVoocAssist must emit CSV curve point each tick");
    assert_eq!(csv_row.chgtype, 14);
    assert!(csv_row.target_ma >= 8000 && csv_row.note.starts_with("adsp_assist"));
    match out1.hw.control {
        ControlOut::AdspAssist { vooc_curr_ma } => assert!(vooc_curr_ma >= 8000),
        other => panic!("expected AdspAssist, got {:?}", other),
    }
    ctl.apply_tick_output(out1);
    assert_eq!(fs::read_to_string(env.vot_dir.join("VOOC_CURR/force_active")).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(env.vot_dir.join("COOL_DOWN/force_active")).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(env.vot_dir.join("FV_MAX/force_active")).unwrap().trim(), "0");

    // Anti-windup anchor: when live ibat drops to 4000mA (ADSP curve) and temp approaches 46.0°C, ith_cur anchors near 4600mA
    let out_aw = ctl.engine.step_tick(&mk_obs(2000, 70, 456, 4000, None));
    match out_aw.hw.control {
        ControlOut::AdspAssist { vooc_curr_ma } => {
            assert!(
                vooc_curr_ma <= 4600,
                "anti-windup must anchor ADSP VOOC_CURR near ibat+600 (<=4600mA), got {}",
                vooc_curr_ma
            );
        }
        other => panic!("expected AdspAssist, got {:?}", other),
    }

    // At SOC >= 76% (ratchet zone), cooling down does NOT raise VOOC_CURR ceiling back up
    let mut prev_ma = match out_aw.hw.control {
        ControlOut::AdspAssist { vooc_curr_ma } => vooc_curr_ma,
        _ => unreachable!(),
    };
    for step in 1..=25u64 {
        let out_r = ctl.engine.step_tick(&mk_obs(2000 + step * 1000, ADSP_VOOC_RATCHET_SOC + 4, 410, prev_ma, None));
        if let ControlOut::AdspAssist { vooc_curr_ma } = out_r.hw.control {
            assert!(
                vooc_curr_ma <= prev_ma,
                "at SOC>=76% ADSP thermal ceiling must never creep up ({} -> {})",
                prev_ma,
                vooc_curr_ma
            );
            prev_ma = vooc_curr_ma;
        }
    }

    // VOOC_CURR KernelSafety=2500mA clamps vooc_curr_ma <= 2500
    let out_ks = ctl.engine.step_tick(&mk_obs(30_000, 60, 430, 4000, Some(2500)));
    assert_eq!(out_ks.hw.control, ControlOut::AdspAssist { vooc_curr_ma: 2500 });

    // At 49.5°C (495): global step_holds releases ALL (VOOC_CURR, COOL_DOWN, svooc_warm, shell_back) to stock ADSP
    let out_ht = ctl.engine.step_tick(&mk_obs(31_000, 60, 495, 4000, None));
    assert!(ctl.engine.is_high_temp_hold());
    assert!(matches!(out_ht.hw.control, ControlOut::Released { .. }));
    assert!(!out_ht.hw.hooks.svooc_warm);
    assert!(out_ht.hw.hooks.shell_inject_val.is_none());
    ctl.apply_tick_output(out_ht);
    assert_eq!(fs::read_to_string(env.vot_dir.join("VOOC_CURR/force_active")).unwrap().trim(), "0");

    // Resumes cleanly once cooled <= 47.5°C (475)
    let out_res = ctl.engine.step_tick(&mk_obs(36_000, 60, 475, 4000, None));
    assert!(ctl.engine.is_adsp_assist());
    assert!(matches!(out_res.hw.control, ControlOut::AdspAssist { .. }));

    // Regression: wired_online=0 while usb_online=true (protocol drop/re-negotiation) MUST release AdspVoocAssist!
    let mut offline_obs = mk_obs(37_000, 60, 460, 0, None);
    offline_obs.batt.as_mut().unwrap().wired_online = 0;
    let out_drop = ctl.engine.step_tick(&offline_obs);
    assert!(
        !ctl.engine.is_adsp_assist(),
        "step_offline must release AdspVoocAssist on wired_online=0 && usb_online=true"
    );
    assert!(matches!(out_drop.hw.control, ControlOut::Released { .. }));
    assert!(!out_drop.hw.hooks.svooc_warm && out_drop.hw.hooks.shell_inject_val.is_none());
    ctl.apply_tick_output(out_drop);
    assert_eq!(fs::read_to_string(env.vot_dir.join("VOOC_CURR/force_active")).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(env.vot_dir.join("COOL_DOWN/force_active")).unwrap().trim(), "0");

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_shell_temp_default_gate_hysteresis_ufcs_and_svooc() {
    // 1. Default config now enables SHELL_TEMP_INJECT=1 with batt_temp hysteresis gate
    let (base, env) = make_temp_env("shell_gate_hysteresis");
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_val"), "0\n").unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_active"), "0\n").unwrap();
    fs::write(&env.conf_path, "THERMAL_TARGET=450\nSVOOC_CV_ENABLE=1\n").unwrap();

    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    assert_eq!(ctl.engine.cfg.shell_temp_inject, 1);

    let mk = |now_ms: u64, ct: i64, temp: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: ct,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 30,
            vbat_mv: 4100,
            ibat_ma: 6000,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // UFCS: cold 30.0°C -> real skin temp (no inject); 36.9°C -> still off
    let o1 = ctl.engine.step_tick(&mk(1000, 15, 300));
    assert_eq!(o1.hw.hooks.shell_inject_val, None);
    let o2 = ctl.engine.step_tick(&mk(2000, 15, SHELL_GATE_ON_01C - 1));
    assert_eq!(o2.hw.hooks.shell_inject_val, None);
    // UFCS hits 37.0°C -> arms 36.0°C inject; stays armed inside hysteresis band (36.0°C)
    let o3 = ctl.engine.step_tick(&mk(3000, 15, SHELL_GATE_ON_01C));
    assert_eq!(o3.hw.hooks.shell_inject_val, Some(360));
    let o4 = ctl.engine.step_tick(&mk(4000, 15, 360));
    assert_eq!(o4.hw.hooks.shell_inject_val, Some(360));
    // UFCS cools to <=35.0°C -> releases inject
    let o5 = ctl.engine.step_tick(&mk(5000, 15, SHELL_GATE_OFF_01C));
    assert_eq!(o5.hw.hooks.shell_inject_val, None);

    // SVOOC (SVOOC_CV_ENABLE=1): 32.9°C -> off; 33.0°C -> on; 32.0°C -> stays on; 31.5°C -> off
    let s1 = ctl.engine.step_tick(&mk(6000, 14, SHELL_GATE_SVOOC_ON_01C - 1));
    assert_eq!(s1.hw.hooks.shell_inject_val, None);
    let s2 = ctl.engine.step_tick(&mk(7000, 14, SHELL_GATE_SVOOC_ON_01C));
    assert_eq!(s2.hw.hooks.shell_inject_val, Some(360));
    let s3 = ctl.engine.step_tick(&mk(8000, 14, 320));
    assert_eq!(s3.hw.hooks.shell_inject_val, Some(360));
    let s4 = ctl.engine.step_tick(&mk(9000, 14, SHELL_GATE_SVOOC_OFF_01C));
    assert_eq!(s4.hw.hooks.shell_inject_val, None);

    // Explicit SHELL_TEMP_INJECT=0 disables injection even at 43.5°C
    ctl.engine.cfg.shell_temp_inject = 0;
    let off = ctl.engine.step_tick(&mk(10_000, 15, 435));
    assert_eq!(off.hw.hooks.shell_inject_val, None);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_timer_reset_poll_debounce_and_plk110_burst_rejection() {
    // 1. Transient wired_online=0 while usb/online=1 (PLK110 TIMER_RESET #3 vbus=1mV) must NOT break
    let mut hits = 0u32;
    for _ in 0..6 {
        assert!(!timer_reset_poll_should_break(Some(true), 0, &mut hits));
    }
    assert!(hits >= 6);
    // Recovering wired_online=1 clears offline_hits
    assert!(!timer_reset_poll_should_break(Some(true), 1, &mut hits));
    assert_eq!(hits, 0);
    // True unplug (usb_online=Some(false) && wired_online=0) breaks on 2nd consecutive poll
    assert!(!timer_reset_poll_should_break(Some(false), 0, &mut hits));
    assert!(timer_reset_poll_should_break(Some(false), 0, &mut hits));
    // Missing usb_online node breaks conservatively on 3rd consecutive poll
    hits = 0;
    assert!(!timer_reset_poll_should_break(None, 0, &mut hits));
    assert!(!timer_reset_poll_should_break(None, 0, &mut hits));
    assert!(timer_reset_poll_should_break(None, 0, &mut hits));

    // 2. PLK110 120W replay pattern: 15s burst at 10.75A followed by 8.85A plateau must NOT trigger throttle
    let mut pt = SustainedPeakTracker::default();
    for s in 0..15u64 {
        pt.observe(BusMa(10_750), s * 1000);
    }
    for s in 15..=160u64 {
        pt.observe(BusMa(8850), s * 1000);
    }
    assert_eq!(pt.peak_ibus, BusMa(8850));
    assert!(!eval_timer_reset_throttle(
        BusMa(10_900),
        BusMa(10_900),
        BusMa(10_900),
        pt.peak_ibus,
        BusMa(8850),
    ));
}

#[test]
fn test_stale_ko_hot_replace_plan_gates() {
    let (base, env) = make_temp_env("stale_ko_hot_replace");
    let osrel = "6.1.141-android14-11-o-g41d58e50fc53";
    let ko_dir = env.mod_dir.join("bin/ko");
    fs::create_dir_all(&ko_dir).unwrap();
    let ko_path = ko_dir.join("6.1-android14-11-4k.ko");
    fs::write(&ko_path, b"fake-ko-payload").unwrap();

    // 1. Module not loaded -> FreshLoad
    fs::write(&env.proc_modules, "oplus_chg_v2 100000 0 - Live 0x0\n").unwrap();
    assert!(matches!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::FreshLoad(KoSelection::MatchedKmi { .. })
    ));

    // 2. Module loaded with matching ko_abi -> AlreadyCurrent
    fs::write(&env.proc_modules, "cvchg 65536 0 - Live 0x0\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("ko_abi"),
        format!("{}\n", EXPECTED_KO_ABI),
    )
    .unwrap();
    assert_eq!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::AlreadyCurrent(EXPECTED_KO_ABI)
    );

    // 3. Stale module (missing ko_abi, e.g. v2.2.0 / v2.4.0-beta.1) -> HotReplace
    let _ = fs::remove_file(env.cvchg_param_dir.join("ko_abi"));
    assert!(matches!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::HotReplace {
            loaded_abi: None,
            selection: KoSelection::MatchedKmi { .. }
        }
    ));

    // 4. Stale module with older numeric ko_abi=1 -> HotReplace
    fs::write(env.cvchg_param_dir.join("ko_abi"), "1\n").unwrap();
    assert!(matches!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::HotReplace {
            loaded_abi: Some(1),
            selection: KoSelection::MatchedKmi { .. }
        }
    ));

    // 5. Controller actively running -> KeepStale (never rmmod underneath live controller)
    assert_eq!(
        plan_ko_load(&env, osrel, true),
        KoLoadPlan::KeepStale {
            loaded_abi: Some(1),
            reason: "controller_running",
        }
    );

    // 6. Crash-loop guard blocks replacement candidate -> KeepStale
    let sig = ko_guard_signature(&ko_path, osrel);
    fs::write(env.ko_guard_file(), format!("{}\n", sig)).unwrap();
    assert_eq!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::KeepStale {
            loaded_abi: Some(1),
            reason: "insmod_guard",
        }
    );
    let _ = fs::remove_file(env.ko_guard_file());

    // 7. No matching ko on disk -> KeepStale (never unload working old ko with nothing to load)
    let _ = fs::remove_file(&ko_path);
    assert_eq!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::KeepStale {
            loaded_abi: Some(1),
            reason: "no_replacement_ko",
        }
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_kernel_param_watchdog_compares_committed_last_hw_ma() {
    use crate::control::kernel_param_integrity_ok;

    // Uncommitted / cleared actuator (<=0) never triggers false FORCE_REARM
    assert!(kernel_param_integrity_ok(-1, Some("0")));
    assert!(kernel_param_integrity_ok(0, None));
    // Matches previously committed value even when new tick steps target up/down
    assert!(kernel_param_integrity_ok(3500, Some("3500")));
    // External overwrite / reset / missing sysfs param is caught
    assert!(!kernel_param_integrity_ok(3500, Some("0")));
    assert!(!kernel_param_integrity_ok(3500, Some("2500")));
    assert!(!kernel_param_integrity_ok(3500, None));
}

#[test]
fn test_ufcs_raw_stat_and_150w_safe_unlock() {
    use crate::control::thresholds::{KernelSafetyParseResult, KernelSafetyVote, UfcsRawStat};
    use crate::control::{parse_ufcs_raw_stat, ControlOut, TickEvent};
    use crate::power::cap_for_proto_full;

    // 1. Parser & 11V tier guardrails
    let st = parse_ufcs_raw_stat("1 11000 3000 13600 13600 4").unwrap();
    assert_eq!(
        st,
        UfcsRawStat {
            ok: true,
            vbus_mv: 11000,
            pdo_imax_ma: 3000,
            pie_imax_ma: 13600,
            raw_imax_ma: 13600,
            seq: 4,
        }
    );
    assert_eq!(st.valid_11v_raw_imax(), 13600);
    // Hook not ready, seq==0, 20V tier, or 5V tier must NEVER unlock
    assert_eq!(parse_ufcs_raw_stat("0 11000 3000 13600 13600 4").unwrap().valid_11v_raw_imax(), 0);
    assert_eq!(parse_ufcs_raw_stat("1 11000 3000 13600 13600 0").unwrap().valid_11v_raw_imax(), 0);
    assert_eq!(parse_ufcs_raw_stat("1 20000 3000 13600 13600 4").unwrap().valid_11v_raw_imax(), 0);
    assert_eq!(parse_ufcs_raw_stat("1 5000 3000 13600 13600 4").unwrap().valid_11v_raw_imax(), 0);
    assert!(parse_ufcs_raw_stat("1 11000 3000 short").is_none());
    assert!(parse_ufcs_raw_stat("1 40000 3000 13600 13600 1").is_none());
    assert!(parse_ufcs_raw_stat("1 11000 3000 13600 13600 -1").is_none());

    // 2. cap_for_proto_full safety matrix for OP13 (100W DTBO -> adp=cpa=100_000, adapter_imax=9100)
    // Default CAP_MAX=9100 + 150W head -> stays 9100 (explicit user opt-in required)
    let def_op13 = cap_for_proto_full(15, 100_000, 100_000, 9100, 5000, 9100, 9100, 13600).unwrap();
    assert_eq!(def_op13.cap_ma, 9100);
    // Upgraded legacy CAP_MAX=13700 + stock 100W head (raw_imax=9100) -> stays 9100 (no over-request)
    let legacy_100w = cap_for_proto_full(15, 100_000, 100_000, 13700, 5000, 9100, 9100, 9100).unwrap();
    assert_eq!(legacy_100w.cap_ma, 9100);
    // Opt-in CAP_MAX=13700 + verified 150W head (raw_imax=13600) -> unlocks to 13600
    let unlock_150w = cap_for_proto_full(15, 100_000, 100_000, 13700, 5000, 9100, 9100, 13600).unwrap();
    assert_eq!(unlock_150w.cap_ma, 13600);
    // User intermediate CAP_MAX=12000 + 150W head -> respects user CAP_MAX=12000
    let mid_cap = cap_for_proto_full(15, 100_000, 100_000, 12000, 5000, 9100, 9100, 13600).unwrap();
    assert_eq!(mid_cap.cap_ma, 12000);
    // Raw > UFCS_CAP_MAX (14000) -> hard-capped at 13700
    let hard_cap = cap_for_proto_full(15, 100_000, 100_000, 13700, 5000, 9100, 9100, 14000).unwrap();
    assert_eq!(hard_cap.cap_ma, 13700);
    // Low-UFCS device (<100W power_mw) NEVER unlocks even if raw_imax > 9100
    let low_ufcs = cap_for_proto_full(15, 33_000, 33_000, 13700, 5000, 7300, 3000, 13600).unwrap();
    assert_eq!(low_ufcs.cap_ma, 3000);
    // 100W adapter with lower adapter_imax (8000) & raw_imax=9100 stays clamped at 8000
    let imax_8k = cap_for_proto_full(15, 100_000, 100_000, 13700, 5000, 9100, 8000, 9100).unwrap();
    assert_eq!(imax_8k.cap_ma, 8000);

    // 3. End-to-end WebUI status + ControlEngine + CABLE_MAX_VOTER safety integration
    let (base, env) = make_temp_env("ufcs_raw_150w");
    fs::write(&env.conf_path, "CAP_MAX=13700\n").unwrap();
    fs::write(&env.adp_file, "100000\n").unwrap();
    fs::write(&env.cpa_file, "100000\n").unwrap();
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=9100\nUFCS_CURR: effective=9100\n",
    )
    .unwrap();
    fs::write(
        env.cvchg_param_dir.join("ufcs_raw_stat"),
        "1 11000 3000 13600 13600 5\n",
    )
    .unwrap();

    let (rc, st_txt) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st_txt.contains("UFCS_RAW_STAT=1 11000 3000 13600 13600 5\n"), "{}", st_txt);
    assert!(st_txt.contains("DYN_CAP=13600\n"), "{}", st_txt);

    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let mut saw_raw_log = false;
    let mut max_bus = 0i64;
    for step in 0..30u64 {
        let obs = TickObs {
            now_ms: 1000 + step * 1000,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            adapter_imax: 9100,
            ufcs_raw_stat: Some(st),
            cvchg_loaded: true,
            kernel_safety: KernelSafetyParseResult {
                vote: Some(KernelSafetyVote {
                    voter: "CABLE_MAX_VOTER".to_string(),
                    limit: BusMa(10_000),
                    hard_stop: false,
                }),
                malformed_lines: 0,
                node_missing: false,
            },
            batt: Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 10_800,
                ui_soc: 25,
                vbat_mv: 4050,
                ibat_ma: 9000,
                batt_temp: 330,
                ..Default::default()
            }),
            ..TickObs::default()
        };
        let out = ctl.engine.step_tick(&obs);
        for e in &out.events {
            if let TickEvent::Log(m) = e {
                if m.contains("raw_imax=13600 mA -> 13600 mA") {
                    saw_raw_log = true;
                }
            }
        }
        if let ControlOut::Active { bus_ma, .. } = out.hw.control {
            max_bus = max_bus.max(bus_ma);
            assert!(
                bus_ma <= 10_000,
                "CABLE_MAX_VOTER=10000 must constrain unlocked 13600mA cap, got {}",
                bus_ma
            );
        }
    }
    assert!(saw_raw_log, "engine should log raw_imax unlock");
    assert!(
        max_bus > 9100 && max_bus <= 10_000,
        "150W head with 10A cable should exceed 9100mA yet stay <= 10000mA, got {}",
        max_bus
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_universal_cp_vbus_headroom_and_hw_trip_protection() {
    use crate::control::{
        cp_vbus_headroom_bounds, is_cp_vbus_in_11v_band, ControlOut, HwTripDetector, HwTripKind,
        PidState, RegInput, TickEvent,
    };
    use crate::webui::dispatch_webui;

    // 1. VBUS headroom bounds scale with setpoint and cap at 9780/9850mV; 20V & 0V/5V/spike are out of band
    assert_eq!(cp_vbus_headroom_bounds(4470), (9620, 9690));
    assert_eq!(cp_vbus_headroom_bounds(4550), (9780, 9850));
    assert_eq!(cp_vbus_headroom_bounds(4560), (9780, 9850));
    assert!(!is_cp_vbus_in_11v_band(0));
    assert!(!is_cp_vbus_in_11v_band(5150));
    assert!(is_cp_vbus_in_11v_band(6500));
    assert!(is_cp_vbus_in_11v_band(9850));
    assert!(!is_cp_vbus_in_11v_band(10_400));
    assert!(!is_cp_vbus_in_11v_band(10_980));
    assert!(!is_cp_vbus_in_11v_band(20_000));

    // 2. HwTripDetector: 11V rail spike + collapse (0V & GT7Pro partial collapse), direct 0V drop, & zero-FP gates
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 14);
    let mut det = HwTripDetector::default();
    // Startup ibat=0 spike must NEVER fire
    assert!(det.observe(&eff, 8200, 3800, BusMa(0), false, true, true, 1000).is_none());
    assert!(det.observe(&eff, 10_980, 3800, BusMa(0), false, true, true, 2000).is_none());
    assert!(det.observe(&eff, 50, 3800, BusMa(0), false, false, true, 3000).is_none());

    // GT8Pro mid-VBUS/mid-VBAT protocol switch drop (8535mV, 4197mV -> 8mV) must NEVER fire
    assert!(det.observe(&eff, 8535, 4197, BusMa(6784), false, true, true, 10_000).is_none());
    assert!(det.observe(&eff, 8, 4198, BusMa(6799), false, false, true, 11_000).is_none());

    // PKG110 11V rail spike (9935 -> 10991 -> 54mV) MUST fire VbusSpikeCollapse
    assert!(det.observe(&eff, 9935, 4504, BusMa(7229), false, true, true, 20_000).is_none());
    assert!(det.observe(&eff, 10_991, 4504, BusMa(7224), false, true, true, 21_000).is_none());
    assert!(det.is_armed());
    let ev1 = det
        .observe(&eff, 54, 3889, BusMa(0), false, false, true, 22_000)
        .expect("11V spike + 0V drop must fire VbusSpikeCollapse");
    assert_eq!(ev1.kind, HwTripKind::VbusSpikeCollapse);
    assert_eq!(ev1.pre_ibus, BusMa(7229));

    // GT7Pro 2S UFCS partial collapse (9113 -> 10945 -> 6965mV & 45mA) MUST also fire VbusSpikeCollapse
    assert!(det.observe(&eff, 9113, 4546, BusMa(2646), false, true, true, 30_000).is_none());
    assert!(det.observe(&eff, 10_945, 4548, BusMa(2403), false, true, true, 31_000).is_none());
    let ev2 = det
        .observe(&eff, 6965, 4249, BusMa(45), false, true, true, 32_500)
        .expect("11V spike + 7V/45mA collapse must fire VbusSpikeCollapse");
    assert_eq!(ev2.kind, HwTripKind::VbusSpikeCollapse);
    assert_eq!(ev2.pre_ibus, BusMa(2646));

    // Direct 0V drop immediately after high VBUS (>=9500mV) MUST fire DirectVbusZero
    assert!(det.observe(&eff, 9620, 4450, BusMa(5800), false, true, true, 40_000).is_none());
    let ev3 = det
        .observe(&eff, 80, 3920, BusMa(0), false, false, true, 41_000)
        .expect("high-VBUS direct 0V drop must fire DirectVbusZero");
    assert_eq!(ev3.kind, HwTripKind::DirectVbusZero);

    // 3. SoftRatchet recovery MUST pause during `ir_drop_hold` and when `vbus >= vbus_warn - 120mV`
    let mut pid = PidState::default();
    pid.latch_overvolt_soft_cap(BusMa(5500), false);
    pid.freeze_raise = false;
    pid.ir_drop_hold = true;
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4350), CellMa(4500), CellSeries::S2, true, 1000);
    g.update_sample(CellMv(4360), CellMa(4550), CellSeries::S2, true, 2000);
    let step_at_vbus = |pid: &mut PidState, vbus: i64, gg: &GaugeTracker| {
        pid.step(&RegInput {
            cfg: &cfg,
            eff: &eff,
            gauge: gg,
            proto: FastProto::Svooc,
            series: CellSeries::S2,
            vbat: CellMv(4360),
            vbus_mv: vbus,
            ibat_ibus: BusMa(4550),
            soc: 40,
            discharging: false,
            v_high_ok: true,
            cv_only: false,
            cap: BusMa(7300),
            tfg_protect: None,
            thermal_ceil: BusMa(7300),
            pps_env: None,
            kernel_safety: None,
            dt_ms: 1000,
            target: BusMa(5500),
            last_written: BusMa(5500),
            cool_mode: false,
        })
    };
    let _ = step_at_vbus(&mut pid, 9000, &g);
    g.update_sample(CellMv(4365), CellMa(4560), CellSeries::S2, true, 3000);
    let _ = step_at_vbus(&mut pid, 9000, &g);
    assert_eq!(
        pid.ratchet.cap,
        Some(BusMa(5500)),
        "ir_drop_hold must pause SoftRatchet recovery"
    );

    pid.ir_drop_hold = false;
    // vbus=9790 >= vbus_warn(9780) blocks both upward raise and ratchet recovery
    g.update_sample(CellMv(4370), CellMa(4570), CellSeries::S2, true, 4000);
    let out_warn = step_at_vbus(&mut pid, 9790, &g);
    assert_eq!(out_warn.adjust, 0, "vbus >= vbus_warn must freeze upward raise");
    g.update_sample(CellMv(4375), CellMa(4580), CellSeries::S2, true, 5000);
    let _ = step_at_vbus(&mut pid, 9790, &g);
    assert_eq!(
        pid.ratchet.cap,
        Some(BusMa(5500)),
        "vbus near warn must pause SoftRatchet recovery"
    );

    // reset_after_timer_reset clears HwTripDetector armed state
    let _ = pid.hw_trip.observe(&eff, 9600, 4450, BusMa(4000), false, true, true, 6000);
    let _ = pid.hw_trip.observe(&eff, 10_980, 4450, BusMa(4000), false, true, true, 7000);
    assert!(pid.hw_trip.is_armed());
    pid.reset_after_timer_reset(&eff, CellMv(4100), 8000);
    assert!(!pid.hw_trip.is_armed());

    // 4. ControlEngine end-to-end: 20V immune, CP_HEADROOM step-down + 500ms fast poll,
    //    and 2x HW_TRIP locks SOFT_CAP_LOCKED & persists ovp_cap_ma across BUS_DROP.
    let (base, env) = make_temp_env("cp_headroom_hw_trip");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::write(env.device_model_cache_file(), "PKG110\n").unwrap();
    fs::write(&env.proc_modules, "cvchg 145808 0 - Live 0x0\n").unwrap();
    fs::write(&env.conf_path, "SVOOC_CV_ENABLE=1\nVOOC_ENABLE=1\nSVOOC_CAP_MAX=7300\n").unwrap();

    let sv_ok = Some(crate::control::thresholds::SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 10,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64, vbus_mv: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: vbus_mv,
            ui_soc: 30,
            vbat_mv,
            ibat_ma,
            batt_temp: 390,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // Engage and verify 20V rail never triggers CP_HEADROOM
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4050, 8000, 9000));
    let out_20v = ctl.engine.step_tick(&mk_obs(2000, 4100, 12_000, 20_000));
    assert!(
        !out_20v
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Csv(r) if r.note == "CP_HEADROOM" || r.note == "HW_TRIP")),
        "20V rail must not trigger 11V CP_HEADROOM or HW_TRIP"
    );

    // Fast polling (500ms) when vbus >= vbus_warn - 180 (9600mV) even while vbat < warn
    let out_fast = ctl.engine.step_tick(&mk_obs(3000, 4350, 11_000, 9650));
    assert_eq!(out_fast.sleep_ms, 500, "near-warn VBUS must accelerate poll to 500ms");

    // Proactive CP_HEADROOM step-down at vbus=9860 >= 9850mV
    let out_cp = ctl.engine.step_tick(&mk_obs(4000, 4440, 12_000, 9860));
    assert!(
        out_cp
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Csv(r) if r.note == "CP_HEADROOM")),
        "vbus=9860mV must trigger proactive CP_HEADROOM step-down"
    );
    assert!(matches!(out_cp.hw.control, ControlOut::Active { bus_ma, .. } if bus_ma < 6000));

    // Episode 1 & 2 HW_TRIP within 120s -> SOFT_CAP_LOCKED + persisted ovp_cap_ma
    let _ = ctl.engine.step_tick(&mk_obs(6000, 4460, 11_000, 9750));
    let _ = ctl.engine.step_tick(&mk_obs(7000, 4460, 11_000, 10_990));
    let out_t1 = ctl.engine.step_tick(&mk_obs(8000, 3900, 0, 54));
    assert!(out_t1.events.iter().any(|e| matches!(e, TickEvent::Csv(r) if r.note == "HW_TRIP")));
    assert!(ctl.engine.target_ma() <= 4700, "1st HW_TRIP must derate to ~85% of 5500mA, got {}", ctl.engine.target_ma());

    let _ = ctl.engine.step_tick(&mk_obs(15_000, 4420, 9000, 9600));
    let _ = ctl.engine.step_tick(&mk_obs(16_000, 4420, 9000, 10_985));
    let out_t2 = ctl.engine.step_tick(&mk_obs(17_000, 3910, 0, 62));
    assert!(
        out_t2.events.iter().any(|e| matches!(e, TickEvent::Csv(r) if r.note == "SOFT_CAP_LOCK")),
        "2nd HW_TRIP within 120s must lock SOFT_CAP_LOCKED"
    );
    assert!(
        ctl.engine.session.ovp_cap_ma.is_some_and(|c| c.0 <= 3900),
        "2nd HW_TRIP must persist locked cap into SessionMemory.ovp_cap_ma, got {:?}",
        ctl.engine.session.ovp_cap_ma
    );
    assert!(ctl.engine.session.conservative_cell);

    // WebUI csv_read counts HW_TRIP under PROTECT_HITS
    let csv_name = "cvchg-run-1799999998.csv";
    let csv_body = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
1799999998.0,init,,,,,,,start series=1S\n\
1799999998.5,35,4460,11000,390,9860,14,5600,CP_HEADROOM\n\
1799999999.0,35,3900,0,390,54,14,4700,HW_TRIP\n";
    fs::create_dir_all(&env.log_dir).unwrap();
    fs::write(env.log_dir.join(csv_name), csv_body).unwrap();
    let (rc, wout) = dispatch_webui(&env, &["csv_read".into(), csv_name.into()]);
    assert_eq!(rc, 0, "{}", wout);
    assert!(wout.contains("PROTECT_HITS=1\n"), "HW_TRIP must count in PROTECT_HITS:\n{}", wout);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_high_soc_coarse_lead_guards_and_calm_ocv_failsafe_recover() {
    use crate::control::{ControlOut, PidState, RegInput, TickEvent};

    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500, stop=4530

    let step_pid = |pid: &mut PidState,
                    g: &GaugeTracker,
                    proto: FastProto,
                    series: CellSeries,
                    vbat: i64,
                    ibat_ibus: i64,
                    soc: i64,
                    target: i64| {
        pid.step(&RegInput {
            cfg: &cfg,
            eff: &eff,
            gauge: g,
            proto,
            series,
            vbat: CellMv(vbat),
            vbus_mv: 9200,
            ibat_ibus: BusMa(ibat_ibus),
            soc,
            discharging: false,
            v_high_ok: true,
            cv_only: false,
            cap: BusMa(7300),
            tfg_protect: None,
            thermal_ceil: BusMa(7300),
            pps_env: None,
            kernel_safety: None,
            dt_ms: 1000,
            target: BusMa(target),
            last_written: BusMa(target),
            cool_mode: false,
        })
    };

    // 1. Unchanged gauge frame (`!g.fresh`) near warn / high SOC must NOT take coarse step on UFCS
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4440), CellMa(3500), CellSeries::S1, true, 1000);
    g.update_sample(CellMv(4465), CellMa(3600), CellSeries::S1, true, 2000);
    g.update_sample(CellMv(4465), CellMa(3600), CellSeries::S1, true, 3000); // !fresh, !stale
    assert!(!g.fresh && !g.stale && g.seen_fresh);
    let mut pid = PidState::default();
    let out_unfresh = step_pid(&mut pid, &g, FastProto::Ufcs, CellSeries::S1, 4465, 1800, 70, 2000);
    assert_eq!(
        out_unfresh.target_current,
        BusMa(2020),
        "unchanged gauge frame near warn/high SOC must take +1% fine step instead of coarse"
    );

    // 2. Post-warn near-warn dip (`seen_warn_vbat=true`, vbat in `[warn-80, warn)`) must pause coarse
    g.update_sample(CellMv(4473), CellMa(3576), CellSeries::S1, true, 4000); // fresh
    let mut pid_pw = PidState {
        seen_warn_vbat: true,
        integral: 200,
        last_error: eff.setpoint - 4473,
        ..PidState::default()
    };
    let out_pw = step_pid(&mut pid_pw, &g, FastProto::Ufcs, CellSeries::S1, 4473, 1788, 70, 2700);
    assert_eq!(
        out_pw.target_current,
        BusMa(2727),
        "post-warn near-warn dip must step +1% fine rather than +200mA coarse"
    );

    // 3. 1S high-SOC UFCS lead headroom cap (max +350mA bus over ibat_ibus) prevents runaway pre-command
    g.update_sample(CellMv(4390), CellMa(3800), CellSeries::S1, true, 5000);
    let mut pid_lead = PidState {
        integral: 200,
        last_error: eff.setpoint - 4390,
        ..PidState::default()
    };
    // ibat_ibus=1900, target=2100 -> remaining lead = 1900 + 350 - 2100 = 150mA (not +500mA)
    let out_lead = step_pid(&mut pid_lead, &g, FastProto::Ufcs, CellSeries::S1, 4390, 1900, 71, 2100);
    assert_eq!(
        out_lead.target_current,
        BusMa(2250),
        "1S high-SOC UFCS coarse step must respect +350mA bus lead cap"
    );
    // When target already exceeds ibat_ibus + 350mA, coarse is suppressed to +1% fine step
    let out_over = step_pid(&mut pid_lead, &g, FastProto::Ufcs, CellSeries::S1, 4390, 1900, 71, 2500);
    assert_eq!(
        out_over.target_current,
        BusMa(2525),
        "target already ahead of 1S lead cap must fall back to +1% fine step"
    );

    // 4. High-SOC FAILSAFE_HOLD calm-OCV recovery: resting OCV 4235mV (> 4200mV) recovers after 5s zero current
    let (base, env) = make_temp_env("calm_ocv_recover");
    fs::write(env.device_model_cache_file(), "PKX110\n").unwrap();
    let _ = fs::remove_file(&env.conf_path);
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64, vbus_mv: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: vbus_mv,
            ui_soc: 72,
            vbat_mv,
            ibat_ma,
            batt_temp: 365,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4350, 4500, 9200));
    let _ = ctl.engine.step_tick(&mk_obs(2000, 4595, 5800, 9450)); // instant failsafe latch
    assert!(ctl.engine.is_failsafe_latched());

    // Active current (ibat=1400 > 50) at 4235mV must NOT start calm timer
    let _ = ctl.engine.step_tick(&mk_obs(3000, 4235, 1400, 5200));
    assert!(ctl.engine.is_failsafe_latched());

    // Zero current at 4360mV (> warn 4490 - 150 = 4340mV) must NOT recover
    let _ = ctl.engine.step_tick(&mk_obs(4000, 4360, 0, 5000));
    let _ = ctl.engine.step_tick(&mk_obs(10_000, 4360, 0, 5000));
    assert!(ctl.engine.is_failsafe_latched());

    // Zero current at 4235mV (<= 4340mV): stays latched at +4s, recovers cleanly at +5s
    let _ = ctl.engine.step_tick(&mk_obs(11_000, 4235, 0, 5000));
    let _ = ctl.engine.step_tick(&mk_obs(15_000, 4235, 0, 5000));
    assert!(ctl.engine.is_failsafe_latched(), "must wait full 5s calm window");
    let out_rec = ctl.engine.step_tick(&mk_obs(16_000, 4235, 0, 5000));
    assert!(!ctl.engine.is_failsafe_latched(), "calm-OCV must recover after 5s zero-current rest");
    assert!(
        out_rec.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("calm_ocv"))),
        "recovery log must report calm_ocv"
    );
    assert!(matches!(out_rec.hw.control, ControlOut::Released { .. }));

    let _ = fs::remove_dir_all(&base);
}
