// SPDX-License-Identifier: GPL-2.0-only
// WebUI backend CLI (100% protocol-compatible replacement for legacy bin/webui.sh).
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

use std::collections::{BTreeSet, HashMap};
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::os::unix::fs::MetadataExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::thread;
use std::time::Duration;

use crate::config::{conf_update_keys, conf_write_default, load_config_and_policy, Config};
use crate::control::{
    effective_temp_bounds_with_svooc, parse_svooc_stat, parse_warm_stat, read_effective_temp_bounds,
};
use crate::device::{DevicePolicy, PlatformCaps};
use crate::power::cap_for_proto;
use crate::sys::{
    clear_all_forces, clear_control_forces, clear_kernel_hooks, cvchg_loaded, find_cmd,
    find_module_pids, find_module_pids_fast, format_compact_ts, format_ymd_hms, ht_hold_clear,
    ht_hold_is_active, kill_module_procs, parse_i64_strict, parse_kernel_bool, parse_u64_strict,
    plc_bypass_status, plc_force_buck_active, read_battery_log, read_full, read_num_val,
    read_trimmed, shell_temp_inject_active, shell_temp_inject_clear, sync_plc_force_buck,
    sync_plc_force_buck_unlocked, sync_protocol_disables_unlocked, write_atomic, write_raw_line,
    DirLock, SysEnv, MODULE_VERSION, VOT_NODES,
};
use crate::units::{CellMa, CellMv};

pub fn validate_csv_name(bn: &str) -> bool {
    let stem = if let Some(rest) = bn.strip_prefix("cvchg-run-") {
        if let Some(s) = rest.strip_suffix(".csv.gz") {
            s
        } else if let Some(s) = rest.strip_suffix(".csv") {
            s
        } else {
            return false;
        }
    } else {
        return false;
    };
    !stem.is_empty() && stem.len() <= 20 && stem.bytes().all(|b| b.is_ascii_digit())
}

pub(crate) fn list_csv_files_sorted(log_dir: &Path, plain_only: bool) -> Vec<(String, PathBuf, u64, i64)> {
    let mut out = Vec::new();
    let entries = match fs::read_dir(log_dir) {
        Ok(e) => e,
        Err(_) => return out,
    };
    for entry in entries.flatten() {
        let p = entry.path();
        if !p.is_file() {
            continue;
        }
        let bn = match p.file_name().and_then(|s| s.to_str()) {
            Some(s) => s.to_string(),
            None => continue,
        };
        if !validate_csv_name(&bn) {
            continue;
        }
        if plain_only && bn.ends_with(".gz") {
            continue;
        }
        if let Ok(meta) = fs::metadata(&p) {
            out.push((bn, p, meta.len(), meta.mtime()));
        }
    }
    // Sort by mtime descending, tie-break by filename descending
    out.sort_by(|a, b| b.3.cmp(&a.3).then_with(|| b.0.cmp(&a.0)));
    out
}

fn read_csv_text(path: &Path) -> Option<String> {
    let name = path.file_name().and_then(|s| s.to_str()).unwrap_or("");
    if name.ends_with(".gz") {
        let out = Command::new(find_cmd("gzip"))
            .arg("-dc")
            .arg(path)
            .output()
            .ok()?;
        if !out.status.success() {
            return None;
        }
        Some(String::from_utf8_lossy(&out.stdout).into_owned())
    } else {
        fs::read_to_string(path).ok()
    }
}

pub(crate) fn count_csv_rows(path: &Path) -> usize {
    match read_csv_text(path) {
        Some(text) => text.lines().count().saturating_sub(1),
        None => 0,
    }
}

fn read_log_phase_flags(log_file: &Path) -> (bool, bool) {
    let mut term = false;
    let mut ht = false;
    if let Some(content) = read_full(log_file) {
        for line in content.lines() {
            if line.contains("start cvchg")
                || line.contains("STARTUP_CLEANUP")
                || line.contains("STOP_AND_CLEAR")
                || (line.contains("cvchg ") && line.contains(" start"))
            {
                term = false;
                ht = false;
            }
            if line.contains("HIGH_TEMP_RELEASE")
                || line.contains("HIGH_TEMP_HOLD")
                || line.contains("HIGH_TEMP_BOOT_HOLD")
            {
                ht = true;
            }
            if line.contains("HIGH_TEMP_RESUME") || line.contains("ENGAGE ") {
                ht = false;
            }
            if line.contains("DONE_FULL_RESUME") {
                term = false;
            }
            if line.contains("TERMINATE ") {
                term = true;
            }
        }
    }
    (term, ht)
}

/// Prefer lightweight `.state` file to check controller high-temp phase (avoids scanning
/// up to 512 KB `cvchg.log` on `set_conf` / `reset_conf`), falling back to log scan only if `.state` is absent.
pub(crate) fn read_ht_active_fast(env: &SysEnv, ctl_pid: u32) -> bool {
    if ctl_pid == 0 {
        return false;
    }
    if let Some(st_text) = read_full(&env.state_file()) {
        for line in st_text.lines() {
            if let Some((k, v)) = line.split_once('=') {
                if k.trim() == "PHASE" {
                    return v.trim() == "high_temp";
                }
            }
        }
        return false;
    }
    read_log_phase_flags(&env.log_file()).1
}

fn read_module_version(env: &SysEnv) -> String {
    if let Some(content) = read_full(&env.prop_file()) {
        for line in content.lines() {
            if let Some(v) = line.strip_prefix("version=") {
                let t = v.trim();
                if !t.is_empty() {
                    return t.to_string();
                }
            }
        }
    }
    MODULE_VERSION.to_string()
}

fn ht_hold_status(
    env: &SysEnv,
    cfg: &Config,
    policy: &DevicePolicy,
    temp: Option<i64>,
    chgtype: Option<i64>,
    ctl_pid: u32,
    ht_active: bool,
) -> bool {
    let batt_fallback = if temp.is_none() || chgtype.is_none() {
        read_battery_log(env)
    } else {
        None
    };
    let t = temp.or_else(|| batt_fallback.as_ref().map(|b| b.batt_temp));
    let ct = chgtype
        .or_else(|| batt_fallback.as_ref().map(|b| b.charge_type))
        .filter(|&c| c > 0);
    let tb = read_effective_temp_bounds(env, cfg, policy, ct);
    if let Some(tv) = t {
        if tv >= tb.engage_max.0 {
            return true;
        }
        if tv <= tb.engage_resume.0 {
            return false;
        }
        if ht_hold_is_active(env, Some(tv), tb.engage_max.0, tb.engage_resume.0) {
            return true;
        }
        return ctl_pid != 0 && ht_active;
    }
    if ht_hold_is_active(env, None, tb.engage_max.0, tb.engage_resume.0) {
        return true;
    }
    ctl_pid != 0 && ht_active
}

fn err_out(code: &str, detail: Option<&str>) -> String {
    let mut s = format!("RESULT=err\nCODE={}\nERR={}\n", code, code);
    if let Some(d) = detail {
        s.push_str("DETAIL=");
        s.push_str(d);
        s.push('\n');
    }
    s
}

pub fn cmd_status(env: &SysEnv) -> String {
    let mod_ver = read_module_version(env);
    let (cfg, policy) = load_config_and_policy(env);
    let device_model = policy.model.clone();
    let mod_dis = u8::from(env.mod_dir.join("disable").is_file());
    let pids = find_module_pids_fast(env);

    let hook_ld = u8::from(cvchg_loaded(env));
    let read_hook = |name: &str| -> u8 {
        u8::from(parse_kernel_bool(
            &read_trimmed(&env.cvchg_param_dir.join(name)).unwrap_or_default(),
        ))
    };
    let hook_full = read_hook("full_hook");
    let hook_ladder = read_hook("ladder_hook");
    let hook_warm = read_hook("warm_hook");
    let hook_pdo = read_hook("pdo_hook");
    let hook_svooc_full = read_hook("svooc_full_hook");
    let hook_svooc_warm = read_hook("svooc_warm_hook");
    let svooc_ibus_ma = read_num_val(&env.cvchg_param_dir.join("svooc_ibus_ma"));
    let svooc_init_cap_ma = read_num_val(&env.cvchg_param_dir.join("svooc_init_cap_ma"));
    let puc_stat = read_trimmed(&env.cvchg_param_dir.join("puc_stat")).unwrap_or_default();
    let full_stat = read_trimmed(&env.cvchg_param_dir.join("full_stat")).unwrap_or_default();
    let warm_stat = read_trimmed(&env.cvchg_param_dir.join("warm_stat")).unwrap_or_default();
    let pdo_stat = read_trimmed(&env.cvchg_param_dir.join("pdo_stat")).unwrap_or_default();
    let svooc_stat = read_trimmed(&env.cvchg_param_dir.join("svooc_stat")).unwrap_or_default();
    let tfg_stat = read_trimmed(&env.cvchg_param_dir.join("tfg_stat")).unwrap_or_default();
    let ufcs_raw_stat = read_trimmed(&env.cvchg_param_dir.join("ufcs_raw_stat")).unwrap_or_default();

    let mut puc_patched: u64 = 0;
    let mut puc_skipped: u64 = 0;
    {
        let parts: Vec<&str> = puc_stat.split_whitespace().collect();
        if parts.len() >= 2 {
            puc_patched = parse_u64_strict(parts[1]).unwrap_or(0);
        }
        if parts.len() >= 7 {
            puc_skipped = parse_u64_strict(parts[6]).unwrap_or(0);
        }
    }

    let batt_opt = read_battery_log(env);
    let batt_log_ok = u8::from(batt_opt.is_some());
    let (
        vbat_mv,
        ibat_raw,
        ui_soc,
        batt_soc,
        batt_temp,
        shell_temp,
        online,
        chgtype,
        vbus_mv,
        batt_rm,
        batt_fcc,
        batt_soh,
    ) = match &batt_opt {
        Some(b) => (
            b.vbat_mv,
            b.ibat_raw,
            b.ui_soc,
            b.batt_soc,
            b.batt_temp,
            b.shell_temp,
            b.wired_online,
            b.charge_type,
            b.wired_vbus_mv,
            b.batt_rm,
            b.batt_fcc,
            b.batt_soh,
        ),
        None => (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
    };

    let adp_pw = read_num_val(&env.adp_file);
    let cpa_pw = read_num_val(&env.cpa_file);
    let dyn_cap = cap_for_proto(
        env,
        chgtype,
        adp_pw,
        cpa_pw,
        cfg.cap_max,
        cfg.pps_cap_max,
        cfg.svooc_cap_max,
    )
    .map(|p| p.cap_ma)
    .unwrap_or(0);

    let mut st_loaded = false;
    let mut st_phase = String::new();
    let mut st_engaged = false;
    let mut st_cv_only = false;
    let mut st_drop_count: i64 = 0;
    let mut st_proto_replug_mask: u8 = 0;
    let mut dyn_ceil = String::new();
    let mut th_pred = String::new();
    let mut last_target: i64 = 0;
    let mut timer_count: i64 = 0;
    let mut term_active = false;
    let mut ht_active = false;
    let mut last_note = String::new();

    if pids.ctl_pid != 0 {
        if let Some(st_text) = read_full(&env.state_file()) {
            st_loaded = true;
            let mut st_ceiling_ma = String::new();
            let mut st_thermal_pred = String::new();
            for line in st_text.lines() {
                if let Some((k, v)) = line.split_once('=') {
                    let v = v.trim();
                    match k.trim() {
                        "PHASE" => st_phase = v.to_string(),
                        "ENGAGED" => st_engaged = v == "1",
                        "CV_ONLY" => st_cv_only = v == "1",
                        "TARGET_MA" => {
                            if let Some(n) = parse_u64_strict(v) {
                                last_target = n as i64;
                            }
                        }
                        "CEILING_MA" => st_ceiling_ma = v.to_string(),
                        "THERMAL_PRED" => st_thermal_pred = v.to_string(),
                        "TIMER_COUNT" => {
                            if let Some(n) = parse_u64_strict(v) {
                                timer_count = n as i64;
                            }
                        }
                        "DROP_COUNT" => {
                            if let Some(n) = parse_u64_strict(v) {
                                st_drop_count = n as i64;
                            }
                        }
                        "PROTO_REPLUG_MASK" => {
                            if let Some(n) = parse_u64_strict(v) {
                                st_proto_replug_mask = n as u8;
                            }
                        }
                        _ => {}
                    }
                }
            }
            if let Some(th_line) = read_trimmed(&env.thermal_file()) {
                let parts: Vec<&str> = th_line.split_whitespace().collect();
                if parts.len() >= 4 {
                    if parse_i64_strict(parts[1]).is_some() {
                        th_pred = parts[1].to_string();
                    }
                    if parse_u64_strict(parts[3]).is_some() {
                        dyn_ceil = parts[3].to_string();
                    }
                }
            }
            if dyn_ceil.is_empty() {
                if let Some(c) = parse_u64_strict(&st_ceiling_ma) {
                    if c > 0 {
                        dyn_ceil = st_ceiling_ma;
                    }
                }
            }
            if th_pred.is_empty() {
                if let Some(p) = parse_i64_strict(&st_thermal_pred) {
                    if st_engaged || p != 0 {
                        th_pred = st_thermal_pred;
                    }
                }
            }
            if st_phase == "high_temp" {
                ht_active = true;
            }
            if st_phase == "done_full" {
                term_active = true;
            }
        } else {
            if let Some(th_line) = read_trimmed(&env.thermal_file()) {
                let parts: Vec<&str> = th_line.split_whitespace().collect();
                if parts.len() >= 4 {
                    if parse_i64_strict(parts[1]).is_some() {
                        th_pred = parts[1].to_string();
                    }
                    if parse_u64_strict(parts[3]).is_some() {
                        dyn_ceil = parts[3].to_string();
                    }
                }
            }
            if let Some((_, p, _, _)) = list_csv_files_sorted(&env.log_dir, true).first() {
                if let Some(txt) = read_csv_text(p) {
                    for (idx, line) in txt.lines().enumerate() {
                        if idx == 0 {
                            continue;
                        }
                        let cols: Vec<&str> = line.trim_end_matches('\r').split(',').collect();
                        if cols.len() >= 9 {
                            if let Some(t) = parse_u64_strict(cols[7].trim()) {
                                last_target = t as i64;
                            }
                            last_note = cols[8].trim().to_string();
                            if last_note == "TIMER_DONE" {
                                timer_count += 1;
                            }
                        }
                    }
                }
            }
            let (ta, ha) = read_log_phase_flags(&env.log_file());
            term_active = ta;
            ht_active = ha;
        }
    }

    let ibat_abs = ibat_raw.unsigned_abs() as i64;
    let pack_mw = if vbat_mv > 0 && vbat_mv < 10_000 && ibat_abs < 100_000 {
        policy
            .cell_series
            .pack_mw(CellMv(vbat_mv), CellMa(ibat_abs))
    } else {
        0
    };

    let read_vot = |node: &str, field: &str| -> String {
        read_trimmed(&env.vot_dir.join(node).join(field)).unwrap_or_else(|| "0".to_string())
    };
    let ufcs_dis_act = read_vot("UFCS_DISABLE", "force_active");
    let ufcs_dis_val = read_vot("UFCS_DISABLE", "force_val");
    let vooc_dis_act = read_vot("VOOC_DISABLE", "force_active");
    let vooc_dis_val = read_vot("VOOC_DISABLE", "force_val");
    let pps_dis_act = read_vot("PPS_DISABLE", "force_active");
    let pps_dis_val = read_vot("PPS_DISABLE", "force_val");

    let caps = PlatformCaps::probe(env);
    let active_ct = (chgtype > 0).then_some(chgtype);
    let svooc_active_policy = chgtype == 14
        && cfg.vooc_enable == 1
        && cfg.svooc_cv_enable == 1
        && (caps.has_ap_voocphy || caps.supports_adsp_vooc_assist());

    let ht_hold = ht_hold_status(
        env,
        &cfg,
        &policy,
        batt_opt.as_ref().map(|b| b.batt_temp),
        active_ct,
        pids.ctl_pid,
        ht_active,
    );
    let (plc_active, plc_status) = plc_bypass_status(env);

    let proto_managed = chgtype == 8 || chgtype == 15 || svooc_active_policy;
    let ctl_phase: String = if pids.svc_pid == 0 && pids.ctl_pid == 0 {
        "stopped".into()
    } else if pids.wait_pid != 0 && pids.ctl_pid == 0 {
        "waiting_plug".into()
    } else if pids.ctl_pid != 0 {
        if st_loaded {
            match st_phase.as_str() {
                "failsafe" => "failsafe".into(),
                "failsafe_latched" => "failsafe_latched".into(),
                "high_temp" => "high_temp".into(),
                "low_temp" => "low_temp".into(),
                "bypass" => "bypass".into(),
                "done_full" => "terminated".into(),
                "drop_latched" => "drop_latched".into(),
                "cv_only" => "cv_only".into(),
                "adsp_assist" => "adsp_assist".into(),
                "engaged" => {
                    if st_cv_only {
                        "cv_only".into()
                    } else {
                        "engaged".into()
                    }
                }
                "hard_red" | "emerg" | "bus_drop" | "terminated" | "unsupported" | "no_cap" => {
                    st_phase.clone()
                }
                _ => {
                    if ht_hold {
                        "high_temp".into()
                    } else if plc_active {
                        "bypass".into()
                    } else if proto_managed {
                        if dyn_cap > 0 {
                            "idle".into()
                        } else {
                            "no_cap".into()
                        }
                    } else {
                        "unsupported".into()
                    }
                }
            }
        } else {
            let mut ph = if last_note.starts_with("FAILSAFE") {
                "failsafe".to_string()
            } else if ht_active || ht_hold {
                "high_temp".to_string()
            } else if plc_active {
                "bypass".to_string()
            } else if last_note.starts_with("HARD_RED") {
                "hard_red".to_string()
            } else if last_note.starts_with("EMERG") {
                "emerg".to_string()
            } else if last_note.starts_with("CV_ONLY") {
                "cv_only".to_string()
            } else if last_note.starts_with("BUS_DROP") {
                "bus_drop".to_string()
            } else if proto_managed {
                if dyn_cap > 0 {
                    "engaged".to_string()
                } else {
                    "no_cap".to_string()
                }
            } else {
                "unsupported".to_string()
            };
            if term_active {
                ph = "terminated".to_string();
            }
            ph
        }
    } else {
        "boot_delay".into()
    };

    let sh_inj_ok = u8::from(caps.has_shell_back_tz);
    let sh_inj_act = u8::from(shell_temp_inject_active(env));
    let plc_buck_ok = u8::from(
        caps.has_plc_force_buck
            && env.vot_dir.join("PLC_FORCE_BUCK/force_active").exists()
            && env.vot_dir.join("PLC_FORCE_BUCK/force_val").exists(),
    );
    let plc_buck_act = u8::from(plc_force_buck_active(env));

    let ws_parsed = parse_warm_stat(&warm_stat);
    let svs_parsed = parse_svooc_stat(&svooc_stat);
    let policy_warm_target = if svooc_active_policy {
        svs_parsed
            .as_ref()
            .and_then(crate::control::thresholds::SvoocStat::captured_warm_target)
            .unwrap_or_else(|| crate::units::Temp01C(policy.warm_target_temp.0.min(495)))
    } else {
        ws_parsed
            .as_ref()
            .and_then(|w| w.captured_target_temp(None))
            .unwrap_or(policy.warm_target_temp)
    };
    let policy_over_high = if svooc_active_policy {
        svs_parsed
            .as_ref()
            .and_then(crate::control::thresholds::SvoocStat::captured_warm_hi)
            .unwrap_or_else(|| crate::units::Temp01C(policy.over_high_temp.0.min(500)))
    } else {
        ws_parsed
            .as_ref()
            .and_then(|w| w.captured_over_high_temp(None))
            .unwrap_or(policy.over_high_temp)
    };
    // Unified safe temperature ceiling (`495` = 49.5°C across all devices & protocols).
    let policy_engage_max = effective_temp_bounds_with_svooc(
        &Config::default_for(&policy),
        &policy,
        ws_parsed.as_ref(),
        None,
        None,
    )
    .engage_max;
    let pps_validate_max = Config::pps_no_ladder_validate_max(&policy);

    let mut out = String::with_capacity(2400);
    out.push_str("RESULT=ok\n");
    out.push_str(&format!("MOD_VERSION={}\n", mod_ver));
    out.push_str(&format!("DEVICE_MODEL={}\n", device_model));
    out.push_str(&format!("CELL_SERIES={}\n", policy.cell_series.as_u8()));
    out.push_str(&format!("SOC_VENDOR={}\n", policy.soc_vendor.as_str()));
    out.push_str(&format!("KMI_KEY={}\n", policy.kmi_key));
    out.push_str(&format!("PROFILE_MATCH={}\n", policy.profile_label));
    out.push_str(&format!("BATT_LOG_OK={}\n", batt_log_ok));
    out.push_str(&format!("MOD_DISABLED={}\n", mod_dis));
    out.push_str(&format!("SVC_PID={}\n", pids.svc_pid));
    out.push_str(&format!("ZW_PID={}\n", pids.ctl_pid));
    out.push_str(&format!("CW_PID={}\n", pids.wait_pid));
    out.push_str(&format!("CTL_PHASE={}\n", ctl_phase));
    out.push_str(&format!("HT_HOLD={}\n", u8::from(ht_hold)));
    out.push_str(&format!("PLC_BYPASS={}\n", u8::from(plc_active)));
    out.push_str(&format!("PLC_STATUS={}\n", plc_status));
    out.push_str(&format!("HOOK_LOADED={}\n", hook_ld));
    out.push_str(&format!("FULL_HOOK={}\n", hook_full));
    out.push_str(&format!("LADDER_HOOK={}\n", hook_ladder));
    out.push_str(&format!("WARM_HOOK={}\n", hook_warm));
    out.push_str(&format!("PDO_HOOK={}\n", hook_pdo));
    out.push_str(&format!("SVOOC_FULL_HOOK={}\n", hook_svooc_full));
    out.push_str(&format!("SVOOC_WARM_HOOK={}\n", hook_svooc_warm));
    out.push_str(&format!("SVOOC_IBUS_MA={}\n", svooc_ibus_ma));
    out.push_str(&format!("SVOOC_INIT_CAP_MA={}\n", svooc_init_cap_ma));
    out.push_str(&format!("PUC_STAT={}\n", puc_stat));
    out.push_str(&format!("FULL_STAT={}\n", full_stat));
    out.push_str(&format!("WARM_STAT={}\n", warm_stat));
    out.push_str(&format!("PDO_STAT={}\n", pdo_stat));
    out.push_str(&format!("SVOOC_STAT={}\n", svooc_stat));
    out.push_str(&format!("TFG_STAT={}\n", tfg_stat));
    out.push_str(&format!("UFCS_RAW_STAT={}\n", ufcs_raw_stat));
    out.push_str(&format!("PUC_PATCHED={}\n", puc_patched));
    out.push_str(&format!("PUC_SKIPPED={}\n", puc_skipped));
    out.push_str(&format!("VBAT_MV={}\n", vbat_mv));
    out.push_str(&format!("IBAT_MA={}\n", ibat_raw));
    out.push_str(&format!("PACK_MW={}\n", pack_mw));
    out.push_str(&format!("UI_SOC={}\n", ui_soc));
    out.push_str(&format!("BATT_SOC={}\n", batt_soc));
    out.push_str(&format!("BATT_TEMP={}\n", batt_temp));
    out.push_str(&format!("SHELL_TEMP={}\n", shell_temp));
    out.push_str(&format!("WIRED_ONLINE={}\n", online));
    out.push_str(&format!("CHARGE_TYPE={}\n", chgtype));
    out.push_str(&format!("VBUS_MV={}\n", vbus_mv));
    out.push_str(&format!("BATT_RM={}\n", batt_rm));
    out.push_str(&format!("BATT_FCC={}\n", batt_fcc));
    out.push_str(&format!("BATT_SOH={}\n", batt_soh));
    out.push_str(&format!("ADAPTER_POWER={}\n", adp_pw));
    out.push_str(&format!("DYN_CAP={}\n", dyn_cap));
    out.push_str(&format!("DYN_CEILING={}\n", dyn_ceil));
    out.push_str(&format!("THERMAL_PRED={}\n", th_pred));
    out.push_str(&format!("UFCS_DIS_ACTIVE={}\n", ufcs_dis_act));
    out.push_str(&format!("UFCS_DIS_VAL={}\n", ufcs_dis_val));
    out.push_str(&format!("VOOC_DIS_ACTIVE={}\n", vooc_dis_act));
    out.push_str(&format!("VOOC_DIS_VAL={}\n", vooc_dis_val));
    out.push_str(&format!("PPS_DIS_ACTIVE={}\n", pps_dis_act));
    out.push_str(&format!("PPS_DIS_VAL={}\n", pps_dis_val));
    out.push_str(&format!("LAST_TARGET_MA={}\n", last_target));
    out.push_str(&format!("TIMER_COUNT={}\n", timer_count));
    out.push_str(&format!("DROP_COUNT={}\n", st_drop_count));
    out.push_str(&format!("PROTO_REPLUG_MASK={}\n", st_proto_replug_mask));
    out.push_str(&format!("SHELL_INJECT_NODE_OK={}\n", sh_inj_ok));
    out.push_str(&format!("SHELL_INJECT_ACTIVE={}\n", sh_inj_act));
    out.push_str(&format!("PLC_FORCE_BUCK_NODE_OK={}\n", plc_buck_ok));
    out.push_str(&format!("PLC_FORCE_BUCK_ACTIVE={}\n", plc_buck_act));
    out.push_str(&cfg.emit_cfg_kv());
    out.push_str(&format!("POLICY_FV_DEFAULT={}\n", policy.fv_default.0));
    out.push_str(&format!(
        "POLICY_PPS_CLAMP_MV={}\n",
        policy.pps_no_ladder_clamp.0
    ));
    out.push_str(&format!("POLICY_PPS_VALIDATE_MAX_MV={}\n", pps_validate_max));
    out.push_str(&format!("POLICY_CAP_MAX={}\n", policy.cap_max.0));
    out.push_str(&format!("POLICY_UFCS_MAX_W={}\n", policy.ufcs_max_w()));
    out.push_str(&format!("POLICY_SVOOC_MAX_W={}\n", policy.vooc_max_w));
    out.push_str(&format!(
        "POLICY_UFCS_LT_SVOOC={}\n",
        u8::from(policy.ufcs_below_svooc())
    ));
    out.push_str(&format!("POLICY_PPS_CAP_MAX={}\n", policy.pps_cap_max.0));
    out.push_str(&format!(
        "POLICY_SVOOC_CAP_MAX={}\n",
        policy.svooc_cap_max().0
    ));
    out.push_str(&format!("POLICY_WARM_TARGET={}\n", policy_warm_target.0));
    out.push_str(&format!("POLICY_OVER_HIGH={}\n", policy_over_high.0));
    out.push_str(&format!(
        "POLICY_ENGAGE_MAX_TEMP={}\n",
        policy_engage_max.0
    ));
    out.push_str("POLICY_TERM_CURR_SCOPE=bus_11v\n");
    out.push_str(&format!("CAPS_UFCS={}\n", u8::from(caps.has_ufcs_curr)));
    out.push_str(&format!("CAPS_PPS={}\n", u8::from(caps.has_pps_curr)));
    out.push_str(&format!("CAPS_VOOC_CURR={}\n", u8::from(caps.has_vooc_curr)));
    out.push_str(&format!(
        "CAPS_AP_VOOCPHY={}\n",
        u8::from(caps.has_ap_voocphy)
    ));
    out.push_str(&format!(
        "CAPS_ADSP_VOOC_ASSIST={}\n",
        u8::from(caps.supports_adsp_vooc_assist())
    ));
    out.push_str(&format!(
        "CAPS_UFCS_DISABLE={}\n",
        u8::from(caps.has_ufcs_disable)
    ));
    out.push_str(&format!(
        "CAPS_VOOC_DISABLE={}\n",
        u8::from(caps.has_vooc_disable)
    ));
    out.push_str(&format!(
        "CAPS_PPS_DISABLE={}\n",
        u8::from(caps.has_pps_disable)
    ));
    out.push_str(&format!("CAPS_SHELL_INJECT={}\n", sh_inj_ok));
    out.push_str(&format!("CAPS_PLC_BUCK={}\n", plc_buck_ok));
    out
}

fn emit_nodes_body(env: &SysEnv) -> String {
    let mut out = String::new();
    let mmi = read_trimmed(&env.mmi_file).unwrap_or_else(|| "NA".into());
    out.push_str(&format!("MMI={}\n", if mmi.is_empty() { "NA" } else { &mmi }));
    let mut eff_lines = Vec::new();
    for &v in VOT_NODES {
        let fa = read_trimmed(&env.vot_dir.join(v).join("force_active"))
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "NA".into());
        let fv = read_trimmed(&env.vot_dir.join(v).join("force_val"))
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "NA".into());
        out.push_str(&format!("FAV={}|{}|{}\n", v, fa, fv));
        if let Some(st) = read_full(&env.vot_dir.join(v).join("status")) {
            for line in st.lines() {
                if let Some(pos) = line.find("effective=") {
                    let name = line.split(':').next().unwrap_or(v).trim();
                    let eff = line[pos + "effective=".len()..].trim();
                    eff_lines.push(format!("EFF={}|{}\n", name, eff));
                }
            }
        }
    }
    for e in eff_lines {
        out.push_str(&e);
    }
    out
}

pub(crate) fn load_csv_row_cache(cache_path: &Path) -> (HashMap<String, (u64, i64, usize)>, usize) {
    let mut cache = HashMap::new();
    let mut lines = 0usize;
    if let Some(c_text) = read_full(cache_path) {
        for line in c_text.lines() {
            lines += 1;
            let p: Vec<&str> = line.split('|').collect();
            if p.len() >= 4 {
                if let (Ok(sz), Ok(mt), Ok(rows)) = (
                    p[1].parse::<u64>(),
                    p[2].parse::<i64>(),
                    p[3].parse::<usize>(),
                ) {
                    cache.insert(p[0].to_string(), (sz, mt, rows));
                }
            }
        }
    }
    (cache, lines)
}

fn save_csv_row_cache(cache_path: &Path, body: &str) {
    if body.is_empty() {
        let _ = fs::remove_file(cache_path);
    } else {
        let _ = write_atomic(cache_path, body, 0o644, false);
    }
}

fn emit_csv_list_body(env: &SysEnv) -> String {
    let files = list_csv_files_sorted(&env.log_dir, false);
    let cache_path = env.csv_cache_file();
    if files.is_empty() {
        let _ = fs::remove_file(&cache_path);
        return String::new();
    }

    let (cache, cache_lines) = load_csv_row_cache(&cache_path);

    let mut out = String::new();
    let mut new_cache = String::new();
    let mut hit_gz = 0usize;
    let mut dirty = false;

    for (bn, path, sz, mt) in &files {
        let rows = if bn.ends_with(".csv.gz") {
            if let Some(&(c_sz, c_mt, c_rows)) = cache.get(bn) {
                if c_sz == *sz && c_mt == *mt {
                    hit_gz += 1;
                    new_cache.push_str(&format!("{}|{}|{}|{}\n", bn, sz, mt, c_rows));
                    c_rows
                } else {
                    let r = count_csv_rows(path);
                    dirty = true;
                    new_cache.push_str(&format!("{}|{}|{}|{}\n", bn, sz, mt, r));
                    r
                }
            } else {
                let r = count_csv_rows(path);
                dirty = true;
                new_cache.push_str(&format!("{}|{}|{}|{}\n", bn, sz, mt, r));
                r
            }
        } else {
            count_csv_rows(path)
        };
        out.push_str(&format!("CSV={}|{}\n", bn, rows));
    }

    if cache_lines != hit_gz {
        dirty = true;
    }
    if dirty {
        save_csv_row_cache(&cache_path, &new_cache);
    }
    out
}

fn tail_lines(path: &Path, n: usize) -> String {
    match read_full(path) {
        Some(text) => {
            let lines: Vec<&str> = text.lines().collect();
            let start = lines.len().saturating_sub(n);
            let mut out = lines[start..].join("\n");
            out.push('\n');
            out
        }
        None => "(暂无日志)\n".to_string(),
    }
}

pub fn cmd_nodes(env: &SysEnv) -> String {
    format!("RESULT=ok\n{}", emit_nodes_body(env))
}

pub fn cmd_diag(env: &SysEnv) -> String {
    format!(
        "RESULT=ok\n{}{}---BEGIN---\n{}",
        emit_nodes_body(env),
        emit_csv_list_body(env),
        tail_lines(&env.log_file(), 120)
    )
}

pub fn cmd_set_conf(env: &SysEnv, args: &[String]) -> (i32, String) {
    if args.is_empty() {
        return (1, err_out("invalid_arg", Some("empty_args")));
    }
    let _lock = match DirLock::acquire(env.conf_lock_dir(), 40) {
        Some(l) => l,
        None => return (1, err_out("lock_busy", None)),
    };

    let (mut cfg, mut policy) = load_config_and_policy(env);
    let old_ufcs = cfg.ufcs_enable;
    let old_vooc = cfg.vooc_enable;
    let old_pps = cfg.pps_enable;
    let old_svooc_cv = cfg.svooc_cv_enable;
    let old_svooc_cap = cfg.svooc_cap_max;
    let old_bypass_buck = cfg.bypass_force_buck;
    let old_cell_series = cfg.cell_series;

    for arg in args {
        let Some((k, v)) = arg.split_once('=') else {
            return (1, err_out("invalid_arg", Some(arg)));
        };
        if let Err(e) = cfg.set_var(k, v) {
            return (1, err_out(e.code, Some(&e.detail)));
        }
    }

    if cfg.cell_series != old_cell_series {
        policy = DevicePolicy::resolve(env, cfg.cell_series);
    }

    if let Err(e) = cfg.validate_for(&policy) {
        return (1, err_out(e.code, Some(&e.detail)));
    }

    if !conf_update_keys(env, args, true) {
        return (1, err_out("write_failed", None));
    }

    let pids = find_module_pids_fast(env);
    let ht_active = read_ht_active_fast(env, pids.ctl_pid);
    let ht_hold = ht_hold_status(env, &cfg, &policy, None, None, pids.ctl_pid, ht_active);

    let mut replug = 0u8;
    let mut deferred_ht = 0u8;

    // Keep conf_lock held across protocol/PLC node sync via *_unlocked to prevent race window.
    if cfg.ufcs_enable != old_ufcs || cfg.vooc_enable != old_vooc || cfg.pps_enable != old_pps {
        if ht_hold {
            deferred_ht = 1;
        } else if pids.ctl_pid == 0 {
            let _ = sync_protocol_disables_unlocked(
                env,
                cfg.ufcs_enable,
                cfg.vooc_enable,
                cfg.pps_enable,
            );
        }
        if read_trimmed(&env.usb_online_file).as_deref() == Some("1") {
            replug = 1;
        }
    }

    if cfg.bypass_force_buck != old_bypass_buck {
        if ht_hold {
            deferred_ht = 1;
        } else if pids.ctl_pid == 0 {
            let _ = sync_plc_force_buck_unlocked(env, cfg.bypass_force_buck == 1);
        }
    }

    if cfg.svooc_cv_enable != old_svooc_cv
        || cfg.svooc_cap_max != old_svooc_cap
        || cfg.vooc_enable != old_vooc
    {
        if ht_hold {
            deferred_ht = 1;
        } else if pids.ctl_pid == 0 {
            let _ = crate::service::sync_svooc_init_cap_for(env, &cfg, &policy);
        }
    }

    if cfg.shell_temp_inject == 0 && pids.ctl_pid == 0 {
        shell_temp_inject_clear(env);
    }

    (
        0,
        format!(
            "RESULT=ok\nCODE=ok\nREPLUG_REQUIRED={}\nDEFERRED_HIGH_TEMP={}\n",
            replug, deferred_ht
        ),
    )
}

pub fn cmd_reset_conf(env: &SysEnv) -> (i32, String) {
    let _lock = match DirLock::acquire(env.conf_lock_dir(), 40) {
        Some(l) => l,
        None => return (1, err_out("lock_busy", None)),
    };
    let (old, _) = load_config_and_policy(env);
    if !conf_write_default(env, true) {
        return (1, err_out("write_failed", None));
    }
    let (cfg, policy) = load_config_and_policy(env);
    let pids = find_module_pids_fast(env);
    let ht_active = read_ht_active_fast(env, pids.ctl_pid);
    let ht_hold = ht_hold_status(env, &cfg, &policy, None, None, pids.ctl_pid, ht_active);

    let mut deferred_ht = 0u8;
    if ht_hold {
        deferred_ht = 1;
    } else if pids.ctl_pid == 0 {
        let _ = sync_protocol_disables_unlocked(env, 1, 1, 1);
        let _ = sync_plc_force_buck_unlocked(env, false);
    }
    if pids.ctl_pid == 0 {
        clear_kernel_hooks(env);
        shell_temp_inject_clear(env);
    }
    let replug = if (old.ufcs_enable != 1 || old.vooc_enable != 1 || old.pps_enable != 1)
        && read_trimmed(&env.usb_online_file).as_deref() == Some("1")
    {
        1
    } else {
        0
    };
    (
        0,
        format!(
            "RESULT=ok\nCODE=ok\nREPLUG_REQUIRED={}\nDEFERRED_HIGH_TEMP={}\n",
            replug, deferred_ht
        ),
    )
}

pub fn cmd_stop_and_clear(env: &SysEnv) -> String {
    kill_module_procs(env, true);
    clear_all_forces(env, false);
    let _ = sync_plc_force_buck(env, false);
    clear_kernel_hooks(env);
    shell_temp_inject_clear(env);
    ht_hold_clear(env);
    let _ = fs::remove_file(env.thermal_file());
    let _ = fs::remove_file(env.state_file());
    let _ = fs::remove_file(env.wait_pid_file());
    if env.log_file().is_file() {
        if let Ok(mut f) = OpenOptions::new().append(true).open(env.log_file()) {
            let _ = writeln!(f, "[{}] STOP_AND_CLEAR", format_ymd_hms());
        }
    }
    "RESULT=ok\nCODE=ok\n".to_string()
}

pub fn cmd_clear_forces(env: &SysEnv) -> (i32, String) {
    let pids = find_module_pids_fast(env);
    if pids.ctl_pid != 0 {
        return (1, err_out("controller_running", None));
    }
    clear_all_forces(env, false);
    let _ = sync_plc_force_buck(env, false);
    (0, "RESULT=ok\nCODE=ok\n".to_string())
}

pub fn cmd_restart_service(env: &SysEnv) -> (i32, String) {
    kill_module_procs(env, true);
    clear_control_forces(env, false);
    let _ = sync_plc_force_buck(env, false);
    clear_kernel_hooks(env);
    shell_temp_inject_clear(env);
    let _ = fs::remove_file(env.thermal_file());
    let _ = fs::remove_file(env.state_file());
    let _ = fs::remove_file(env.wait_pid_file());
    let _ = fs::remove_dir_all(env.service_lock_dir());

    let self_exe = std::env::current_exe().unwrap_or_else(|_| env.mod_dir.join("bin/cvchg"));
    let spawn_ok = Command::new(&self_exe)
        .arg("service-daemon")
        .env("MODDIR", &env.mod_dir)
        .env("LOG_DIR", &env.log_dir)
        .env("CONF", &env.conf_path)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map(|s| s.success())
        .unwrap_or(false);

    if !spawn_ok {
        return (1, err_out("service_start_failed", Some("spawn")));
    }

    for _ in 0..10 {
        let pids = find_module_pids(env);
        if pids.svc_pid != 0 {
            return (0, format!("RESULT=ok\nCODE=ok\nSVC_PID={}\n", pids.svc_pid));
        }
        thread::sleep(Duration::from_millis(200));
    }

    (1, err_out("service_start_failed", Some("no_svc_pid")))
}

pub fn cmd_set_hook(env: &SysEnv, param: &str, val: &str) -> (i32, String) {
    let node = match param {
        "full" => {
            if val != "0" && val != "1" {
                return (1, err_out("invalid_value", None));
            }
            "full_hook"
        }
        "ladder" => {
            if val != "0" && val != "1" {
                return (1, err_out("invalid_value", None));
            }
            "ladder_hook"
        }
        "warm" => {
            if val != "0" && val != "1" {
                return (1, err_out("invalid_value", None));
            }
            "warm_hook"
        }
        "pdo" => {
            if val != "0" && val != "1" {
                return (1, err_out("invalid_value", None));
            }
            "pdo_hook"
        }
        "reset" => {
            if val != "1" {
                return (1, err_out("invalid_value", None));
            }
            "ladder_reset"
        }
        _ => return (1, err_out("invalid_arg", None)),
    };
    if !cvchg_loaded(env) {
        return (1, err_out("cvchg_not_loaded", None));
    }
    if param != "reset" && val == "1" {
        return (1, err_out("use_set_conf", None));
    }
    if write_raw_line(&env.cvchg_param_dir.join(node), val).is_err() {
        return (1, err_out("write_failed", None));
    }
    (0, "RESULT=ok\nCODE=ok\n".to_string())
}

pub fn cmd_logs(env: &SysEnv, n_arg: Option<&str>) -> String {
    let n = n_arg
        .and_then(parse_u64_strict)
        .filter(|&v| v <= 99999)
        .map(|v| (v as usize).clamp(10, 300))
        .unwrap_or(120);
    format!(
        "RESULT=ok\nLOG_PATH={}\n---BEGIN---\n{}",
        env.log_file().display(),
        tail_lines(&env.log_file(), n)
    )
}

fn is_plain_pid_note(note: &str) -> bool {
    if note.is_empty() {
        return true;
    }
    if let Some(rest) = note.strip_prefix("err=") {
        return parse_i64_strict(rest).is_some();
    }
    if let Some(rest) = note.strip_prefix("adj=") {
        let mut parts = rest.split_whitespace();
        let Some(a) = parts.next() else { return false };
        if parse_i64_strict(a).is_none() {
            return false;
        }
        for p in parts {
            if let Some(v) = p.strip_prefix("err=").or_else(|| p.strip_prefix("int=")) {
                if parse_i64_strict(v).is_none() {
                    return false;
                }
            } else {
                return false;
            }
        }
        return true;
    }
    false
}

fn parse_csv_init_series(note: &str) -> Option<u8> {
    for tok in note.split_whitespace() {
        if let Some(v) = tok.strip_prefix("series=") {
            if v.eq_ignore_ascii_case("1S") || v == "1" {
                return Some(1);
            }
            if v.eq_ignore_ascii_case("2S") || v == "2" {
                return Some(2);
            }
        }
    }
    None
}

pub fn cmd_csv_read(env: &SysEnv, bn: &str) -> (i32, String) {
    if !validate_csv_name(bn) {
        return (1, err_out("invalid_filename", None));
    }
    let path = env.log_dir.join(bn);
    if !path.is_file() {
        return (1, err_out("not_found", None));
    }
    let text = match read_csv_text(&path) {
        Some(t) => t,
        None => return (1, err_out("not_found", None)),
    };
    let (_cfg, policy) = load_config_and_policy(env);
    let mut series_u8 = policy.cell_series.as_u8();
    let mut series_f = f64::from(series_u8);

    let mut rows: Vec<String> = Vec::new();
    let mut bad: usize = 0;
    let mut started = false;
    let mut prev_raw: f64 = 0.0;

    let mut start_ts_s = "0".to_string();
    let mut end_ts_s = "0".to_string();
    let mut start_ts: f64 = 0.0;
    let mut end_ts: f64 = 0.0;
    let mut start_soc: f64 = 0.0;
    let mut end_soc: f64 = 0.0;

    let mut maxp = 0.0f64;
    let mut minp = 0.0f64;
    let mut maxi = 0.0f64;
    let mut mini = 0.0f64;
    let mut maxt = 0.0f64;
    let mut mint = 0.0f64;
    let mut minv = 0.0f64;
    let mut maxv = 0.0f64;
    let mut maxvbus = 0.0f64;

    let mut idx_maxp = 0usize;
    let mut idx_minp = 0usize;
    let mut idx_maxi = 0usize;
    let mut idx_mini = 0usize;
    let mut idx_maxv = 0usize;
    let mut idx_minv = 0usize;
    let mut idx_maxt = 0usize;
    let mut idx_mint = 0usize;

    let mut ah = 0.0f64;
    let mut wh = 0.0f64;
    let mut prev_ts = 0.0f64;
    let mut prev_i = 0.0f64;
    let mut prev_pw = 0.0f64;

    let mut evt_idx: Vec<usize> = Vec::new();
    let mut prev_evt_note = String::new();
    let mut tr = 0usize;
    let mut prot = 0usize;
    let mut cv_soc: i64 = -1;
    let mut proto = String::new();

    for (line_no, raw_line) in text.lines().enumerate() {
        if line_no == 0 {
            continue;
        }
        let line = raw_line.strip_suffix('\r').unwrap_or(raw_line);
        let cols: Vec<&str> = line.split(',').collect();
        let c0 = cols.first().map(|s| s.trim()).unwrap_or("");
        let c1 = cols.get(1).map(|s| s.trim()).unwrap_or("");
        if c0 == "init" || c1 == "init" || c0.is_empty() || c1.is_empty() {
            if !started && (c0 == "init" || c1 == "init") {
                for cell in cols.iter().skip(2) {
                    if let Some(s) = parse_csv_init_series(cell.trim()) {
                        series_u8 = s;
                        series_f = f64::from(s);
                        break;
                    }
                }
            }
            continue;
        }
        if cols.len() < 9 {
            bad += 1;
            continue;
        }
        let ts = match c0.parse::<f64>() {
            Ok(v) if v.is_finite() && v >= 0.0 => v,
            _ => {
                bad += 1;
                continue;
            }
        };
        let soc = match parse_u64_strict(c1) {
            Some(v) => v as f64,
            None => {
                bad += 1;
                continue;
            }
        };
        let v = match parse_u64_strict(cols[2].trim()) {
            Some(v) if v > 0 => v as f64,
            _ => {
                bad += 1;
                continue;
            }
        };
        if started && ts <= prev_raw {
            bad += 1;
            continue;
        }
        prev_raw = ts;
        started = true;

        let i = cols[3].trim().parse::<f64>().unwrap_or(0.0).abs();
        let tp = cols[4].trim().parse::<f64>().unwrap_or(0.0);
        let vbus = cols[5].trim().parse::<f64>().unwrap_or(0.0);
        let chgtype_s = cols[6].trim();
        let note = cols[8].trim();
        let pw = (series_f * v * i) / 1_000_000.0;

        let idx = rows.len();
        rows.push(line.to_string());

        if idx == 0 {
            start_ts_s = c0.to_string();
            start_ts = ts;
            start_soc = soc;
            maxp = pw;
            minp = pw;
            idx_maxp = 0;
            idx_minp = 0;
            maxi = i;
            mini = i;
            idx_maxi = 0;
            idx_mini = 0;
            maxt = tp;
            mint = tp;
            idx_maxt = 0;
            idx_mint = 0;
            minv = v;
            maxv = v;
            idx_minv = 0;
            idx_maxv = 0;
            maxvbus = vbus;
        } else {
            if pw > maxp {
                maxp = pw;
                idx_maxp = idx;
            }
            if pw < minp {
                minp = pw;
                idx_minp = idx;
            }
            if i > maxi {
                maxi = i;
                idx_maxi = idx;
            }
            if i < mini {
                mini = i;
                idx_mini = idx;
            }
            if tp > maxt {
                maxt = tp;
                idx_maxt = idx;
            }
            if tp < mint {
                mint = tp;
                idx_mint = idx;
            }
            if v < minv {
                minv = v;
                idx_minv = idx;
            }
            if v > maxv {
                maxv = v;
                idx_maxv = idx;
            }
            if vbus > maxvbus {
                maxvbus = vbus;
            }
            if prev_ts > 0.0 && ts > 0.0 {
                let dt = ts - prev_ts;
                if dt > 0.0 && dt <= 60.0 {
                    ah += ((i + prev_i) * 0.5) * dt / 3_600_000.0;
                    wh += ((pw + prev_pw) * 0.5) * dt / 3600.0;
                }
            }
        }
        end_ts_s = c0.to_string();
        end_ts = ts;
        end_soc = soc;
        prev_ts = ts;
        prev_i = i;
        prev_pw = pw;

        if !is_plain_pid_note(note) {
            if note != prev_evt_note {
                if evt_idx.len() < 40 {
                    evt_idx.push(idx);
                }
                prev_evt_note = note.to_string();
            }
        } else {
            prev_evt_note.clear();
        }
        if note == "TIMER_DONE" {
            tr += 1;
        }
        if matches!(
            note,
            "FAILSAFE"
                | "FAILSAFE_BREAKER"
                | "HARD_RED"
                | "EMERG"
                | "HW_TRIP"
                | "HIGH_TEMP_RELEASE"
                | "BUS_DROP"
        ) {
            prot += 1;
        }
        if cv_soc < 0 && note == "CV_ONLY" {
            cv_soc = (soc + 0.5) as i64;
        }
        if !chgtype_s.is_empty() && chgtype_s != "0" {
            proto = chgtype_s.to_string();
        }
    }

    let n = rows.len();
    let dur = if n > 0 && end_ts > start_ts {
        (end_ts - start_ts + 0.5) as i64
    } else {
        0
    };
    let dsoc = end_soc - start_soc;
    let fcc = if n >= 20 && dsoc >= 20.0 && ah > 0.0 {
        format!("{:.2}", ah * 100.0 / dsoc)
    } else {
        "NA".to_string()
    };
    let cv_s = if cv_soc >= 0 {
        cv_soc.to_string()
    } else {
        "NA".to_string()
    };

    let mut out = String::with_capacity(8192);
    out.push_str("RESULT=ok\n");
    out.push_str(&format!("FILE={}\nCELL_SERIES={}\n", bn, series_u8));
    out.push_str(&format!(
        "ROWS={}\nSTART_TS={}\nEND_TS={}\nDURATION_S={}\nSTART_SOC={}\nEND_SOC={}\n",
        n,
        start_ts_s,
        end_ts_s,
        dur,
        (start_soc + 0.5) as i64,
        (end_soc + 0.5) as i64
    ));
    out.push_str(&format!(
        "PEAK_W={:.1}\nMIN_W={:.1}\nPEAK_MA={}\nMIN_MA={}\nPEAK_T={:.1}\nMIN_T={:.1}\n",
        maxp,
        minp,
        (maxi + 0.5) as i64,
        (mini + 0.5) as i64,
        maxt / 10.0,
        mint / 10.0
    ));
    out.push_str(&format!(
        "MIN_VBAT_MV={}\nMAX_VBAT_MV={}\nPEAK_VBUS_MV={}\n",
        (minv + 0.5) as i64,
        (maxv + 0.5) as i64,
        (maxvbus + 0.5) as i64
    ));
    out.push_str(&format!(
        "CHARGE_AH={:.3}\nCHARGE_WH={:.2}\nEST_FCC_AH={}\nPROTECT_HITS={}\nCV_ONLY_SOC={}\n",
        ah, wh, fcc, prot, cv_s
    ));
    out.push_str(&format!(
        "TIMER_DONE={}\nPROTO={}\nBAD_ROWS={}\n---BEGIN---\n",
        tr, proto, bad
    ));

    if n <= 160 {
        for r in &rows {
            out.push_str(r);
            out.push('\n');
        }
    } else {
        let mut keep: BTreeSet<usize> = BTreeSet::new();
        keep.insert(0);
        keep.insert(n - 1);
        for idx in [
            idx_maxp, idx_minp, idx_maxi, idx_mini, idx_maxv, idx_minv, idx_maxt, idx_mint,
        ] {
            keep.insert(idx);
        }
        for &e in &evt_idx {
            keep.insert(e);
        }
        let need = 160usize.saturating_sub(keep.len());
        for m in 0..need {
            let idx = if need == 1 {
                n / 2
            } else {
                ((m as f64) * ((n - 1) as f64) / ((need - 1) as f64) + 0.5) as usize
            }
            .min(n - 1);
            if !keep.insert(idx) {
                for d in 1..=n {
                    if idx + d < n && keep.insert(idx + d) {
                        break;
                    }
                    if idx >= d && keep.insert(idx - d) {
                        break;
                    }
                }
            }
        }
        for idx in keep {
            out.push_str(&rows[idx]);
            out.push('\n');
        }
    }

    (0, out)
}

fn prune_csv_cache_entry(env: &SysEnv, bn: &str) {
    let cache_path = env.csv_cache_file();
    let Some(content) = read_full(&cache_path) else {
        return;
    };
    let filtered: String = content
        .lines()
        .filter(|l| l.split('|').next().unwrap_or("") != bn)
        .map(|l| format!("{}\n", l))
        .collect();
    if filtered.is_empty() {
        let _ = fs::remove_file(&cache_path);
    } else {
        let _ = write_atomic(&cache_path, &filtered, 0o644, false);
    }
}

fn resolve_active_csv_name(env: &SysEnv) -> String {
    let pids = find_module_pids_fast(env);
    if pids.ctl_pid == 0 {
        return String::new();
    }
    if let Some(st) = read_full(&env.state_file()) {
        for line in st.lines() {
            if let Some(v) = line.strip_prefix("CSV_FILE=") {
                let cand = Path::new(v.trim())
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("");
                if validate_csv_name(cand) {
                    return cand.to_string();
                }
            }
        }
    }
    list_csv_files_sorted(&env.log_dir, true)
        .first()
        .map(|(latest, _, _, _)| latest.clone())
        .unwrap_or_default()
}

pub fn cmd_csv_delete(env: &SysEnv, bn: &str) -> (i32, String) {
    if !validate_csv_name(bn) {
        return (1, err_out("invalid_filename", None));
    }
    let path = env.log_dir.join(bn);
    if !path.is_file() {
        return (1, err_out("not_found", None));
    }
    let active_csv = resolve_active_csv_name(env);
    if !active_csv.is_empty() && active_csv == bn {
        return (1, err_out("csv_in_use", None));
    }

    if fs::remove_file(&path).is_err() || path.exists() {
        return (1, err_out("delete_failed", None));
    }
    if bn.ends_with(".gz") {
        prune_csv_cache_entry(env, bn);
    }
    (0, format!("RESULT=ok\nCODE=ok\nFILE={}\n", bn))
}

/// Remove inactive CSV / CSV.GZ files containing at most 1 data row (unengaged sessions).
/// Reuses `.csv_rows.cache` for `.csv.gz` files so cleanup never forks `gzip -dc` redundantly.
pub fn cmd_csv_prune_empty(env: &SysEnv) -> (i32, String) {
    let active_csv = resolve_active_csv_name(env);
    let files = list_csv_files_sorted(&env.log_dir, false);
    let cache_path = env.csv_cache_file();
    if files.is_empty() {
        let _ = fs::remove_file(&cache_path);
        return (0, "RESULT=ok\nCODE=ok\nDELETED=0\nSKIPPED=0\n".to_string());
    }

    let (cache, cache_lines) = load_csv_row_cache(&cache_path);
    let mut new_cache = String::new();
    let mut hit_gz = 0usize;
    let mut cache_dirty = false;
    let mut deleted = 0usize;
    let mut skipped = 0usize;

    for (bn, path, sz, mt) in &files {
        let is_gz = bn.ends_with(".csv.gz");
        let rows = if is_gz {
            if let Some(&(c_sz, c_mt, c_rows)) = cache.get(bn) {
                if c_sz == *sz && c_mt == *mt {
                    hit_gz += 1;
                    c_rows
                } else {
                    cache_dirty = true;
                    count_csv_rows(path)
                }
            } else {
                cache_dirty = true;
                count_csv_rows(path)
            }
        } else {
            count_csv_rows(path)
        };

        if rows <= 1 {
            if !active_csv.is_empty() && active_csv == *bn {
                skipped += 1;
                if is_gz {
                    new_cache.push_str(&format!("{}|{}|{}|{}\n", bn, sz, mt, rows));
                }
                continue;
            }
            if fs::remove_file(path).is_ok() && !path.exists() {
                deleted += 1;
                if is_gz {
                    cache_dirty = true;
                }
                continue;
            }
        }

        if is_gz {
            new_cache.push_str(&format!("{}|{}|{}|{}\n", bn, sz, mt, rows));
        }
    }

    if cache_lines != hit_gz {
        cache_dirty = true;
    }
    if cache_dirty {
        save_csv_row_cache(&cache_path, &new_cache);
    }

    (
        0,
        format!(
            "RESULT=ok\nCODE=ok\nDELETED={}\nSKIPPED={}\n",
            deleted, skipped
        ),
    )
}

pub fn cmd_export(env: &SysEnv, kind: &str, args: &[String]) -> (i32, String) {
    if fs::create_dir_all(&env.export_dir).is_err() {
        return (1, err_out("mkdir_failed", None));
    }
    match kind {
        "log" => {
            let src = env.log_file();
            if !src.is_file() {
                return (1, err_out("not_found", None));
            }
            let out = env
                .export_dir
                .join(format!("cvchg-{}.log", format_compact_ts()));
            if fs::copy(&src, &out).is_err() {
                return (1, err_out("copy_failed", None));
            }
            (0, format!("RESULT=ok\nPATH={}\n", out.display()))
        }
        "csv" => {
            let bn = args.first().map(|s| s.as_str()).unwrap_or("");
            if !validate_csv_name(bn) {
                return (1, err_out("invalid_filename", None));
            }
            let src = env.log_dir.join(bn);
            if !src.is_file() {
                return (1, err_out("not_found", None));
            }
            let out = env.export_dir.join(bn);
            if fs::copy(&src, &out).is_err() {
                return (1, err_out("copy_failed", None));
            }
            (0, format!("RESULT=ok\nPATH={}\n", out.display()))
        }
        "bundle" => {
            let mut selected_csv: Option<&str> = None;
            let mut include_dmesg = true;
            for raw in args {
                if let Some(v) = raw.strip_prefix("dmesg=") {
                    include_dmesg = v != "0" && !v.eq_ignore_ascii_case("false");
                } else if let Some(v) = raw.strip_prefix("csv=") {
                    if !v.is_empty() {
                        selected_csv = Some(v);
                    }
                } else if validate_csv_name(raw) {
                    selected_csv = Some(raw.as_str());
                }
            }
            match crate::bundle::export_diag_bundle(env, selected_csv, include_dmesg) {
                Ok(rep) => (
                    0,
                    format!(
                        "RESULT=ok\nCODE=ok\nPATH={}\nBYTES={}\nFILES={}\nCSV_COUNT={}\nDMESG_LINES={}\n",
                        rep.path.display(),
                        rep.bytes,
                        rep.files,
                        rep.csv_count,
                        rep.dmesg_lines
                    ),
                ),
                Err(code) => (1, err_out(code, None)),
            }
        }
        _ => (1, err_out("invalid_arg", None)),
    }
}

pub fn dispatch_webui(env: &SysEnv, args: &[String]) -> (i32, String) {
    let sub = args.first().map(|s| s.as_str()).unwrap_or("");
    let rest = if args.len() > 1 { &args[1..] } else { &[] };
    match sub {
        "status" => (0, cmd_status(env)),
        "nodes" => (0, cmd_nodes(env)),
        "diag" => (0, cmd_diag(env)),
        "set_conf" => cmd_set_conf(env, rest),
        "reset_conf" => cmd_reset_conf(env),
        "stop_and_clear" => (0, cmd_stop_and_clear(env)),
        "clear_forces" => cmd_clear_forces(env),
        "restart_service" => cmd_restart_service(env),
        "set_hook" => cmd_set_hook(
            env,
            rest.first().map(|s| s.as_str()).unwrap_or(""),
            rest.get(1).map(|s| s.as_str()).unwrap_or(""),
        ),
        "logs" => (0, cmd_logs(env, rest.first().map(|s| s.as_str()))),
        "csv_read" => cmd_csv_read(env, rest.first().map(|s| s.as_str()).unwrap_or("")),
        "csv_delete" => cmd_csv_delete(env, rest.first().map(|s| s.as_str()).unwrap_or("")),
        "csv_prune_empty" => cmd_csv_prune_empty(env),
        "export" => cmd_export(
            env,
            rest.first().map(|s| s.as_str()).unwrap_or(""),
            if rest.len() > 1 { &rest[1..] } else { &[] },
        ),
        _ => (1, err_out("unknown_cmd", Some(sub))),
    }
}
