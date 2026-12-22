// SPDX-License-Identifier: GPL-2.0-only
// Boot-time daemon service, post-fs-data cleanup, insmod crash-loop guard & uninstall lifecycle.
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, UNIX_EPOCH};

use crate::config::{conf_write_default_for_policy, load_config_and_policy, Config};
use crate::control::read_effective_temp_bounds;
use crate::device::{select_ko_for_kernel, DevicePolicy, KoSelection, PlatformCaps};
use crate::netlink::wait_for_charger;
use crate::sys::{
    classify_module_argv, clear_all_forces, clear_control_forces, clear_kernel_hooks, cvchg_loaded,
    find_cmd, find_module_pids, format_ymd_hms, ht_hold_clear, ht_hold_exists, ht_hold_is_active,
    ht_hold_set, kill_module_procs, loaded_ko_abi, other_service_running, pid_alive,
    read_battery_log, read_proc_argv, read_trimmed, refresh_local_tz_offset, send_signal,
    shell_temp_inject_clear, sync_plc_force_buck, sync_protocol_disables, write_atomic, SysEnv,
    EXPECTED_KO_ABI, SVOOC_CAP_MAX_LIMIT,
};

const KEEP_LOG: usize = 2;
const LOG_MAX_BYTES: u64 = 524_288;

static SVC_STOP: AtomicBool = AtomicBool::new(false);

#[cfg(target_os = "linux")]
const SIG_IGN: usize = 1;
#[cfg(target_os = "linux")]
const SIGHUP: i32 = 1;
#[cfg(target_os = "linux")]
const SIGINT: i32 = 2;
#[cfg(target_os = "linux")]
const SIGPIPE: i32 = 13;
#[cfg(target_os = "linux")]
const SIGTERM: i32 = 15;

#[cfg(target_os = "linux")]
extern "C" {
    fn signal(sig: i32, handler: usize) -> usize;
    fn setsid() -> i32;
}

#[cfg(target_os = "linux")]
extern "C" fn handle_svc_signal(_sig: i32) {
    SVC_STOP.store(true, Ordering::SeqCst);
}

#[cfg(target_os = "linux")]
fn init_service_process(create_new_session: bool) {
    SVC_STOP.store(false, Ordering::SeqCst);
    unsafe {
        if create_new_session {
            let _ = setsid();
        }
        signal(SIGHUP, SIG_IGN);
        signal(SIGPIPE, SIG_IGN);
        signal(SIGINT, handle_svc_signal as *const () as usize);
        signal(SIGTERM, handle_svc_signal as *const () as usize);
    }
}

#[cfg(not(target_os = "linux"))]
fn init_service_process(_create_new_session: bool) {
    SVC_STOP.store(false, Ordering::SeqCst);
}

fn sleep_stop_aware(ms: u64) {
    let mut rem = ms;
    while rem > 0 && !SVC_STOP.load(Ordering::Relaxed) {
        let step = rem.min(200);
        thread::sleep(Duration::from_millis(step));
        rem -= step;
    }
}

/// Wait for a spawned child process (such as `cvchg wait`) while polling `stop_flag` every 200ms.
/// When `stop_flag` trips (e.g. `SIGTERM` to service), immediately forwards `SIGTERM` to the child
/// and reaps it cleanly (with `SIGKILL` fallback after 2s) so daemon shutdown never hangs.
pub fn wait_child_interruptible(child: &mut std::process::Child, stop_flag: &AtomicBool) -> i32 {
    loop {
        match child.try_wait() {
            Ok(Some(status)) => return status.code().unwrap_or(-1),
            Ok(None) => {}
            Err(_) => return -1,
        }
        if stop_flag.load(Ordering::Relaxed) {
            let pid = child.id();
            #[cfg(target_os = "linux")]
            let _ = send_signal(pid, SIGTERM);
            #[cfg(not(target_os = "linux"))]
            {
                let _ = pid;
                let _ = child.kill();
            }

            for _ in 0..20 {
                match child.try_wait() {
                    Ok(Some(status)) => return status.code().unwrap_or(-1),
                    Ok(None) => thread::sleep(Duration::from_millis(100)),
                    Err(_) => return -1,
                }
            }
            let _ = child.kill();
            return child.wait().map(|s| s.code().unwrap_or(-1)).unwrap_or(-1);
        }
        thread::sleep(Duration::from_millis(200));
    }
}

fn append_log(log_path: &Path, msg: &str) {
    if let Some(p) = log_path.parent() {
        let _ = fs::create_dir_all(p);
    }
    if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(log_path) {
        let _ = writeln!(f, "[{}] {}", format_ymd_hms(), msg);
    }
}

fn rotate_log(log_path: &Path) {
    let prev_legacy = PathBuf::from(format!("{}.prev", log_path.display()));
    let _ = fs::remove_file(prev_legacy);
    if log_path.is_file() {
        for idx in (2..=KEEP_LOG).rev() {
            let src = PathBuf::from(format!("{}.{}", log_path.display(), idx - 1));
            let dst = PathBuf::from(format!("{}.{}", log_path.display(), idx));
            if src.is_file() {
                let _ = fs::rename(&src, &dst);
            }
        }
        let dst1 = PathBuf::from(format!("{}.1", log_path.display()));
        let _ = fs::rename(log_path, dst1);
    }
}

fn rotate_log_if_large(log_path: &Path) {
    if let Ok(meta) = fs::metadata(log_path) {
        if meta.len() >= LOG_MAX_BYTES {
            let sz = meta.len();
            rotate_log(log_path);
            append_log(
                log_path,
                &format!(
                    "log rotated (size={}B >= {}B, keep 3 copies)",
                    sz, LOG_MAX_BYTES
                ),
            );
        }
    }
}

/// Build an insmod crash-guard signature from (ko_size, ko_mtime, kernel_osrelease).
pub fn ko_guard_signature(ko_path: &Path, osrel: &str) -> String {
    let ko_meta = fs::metadata(ko_path).ok();
    let ko_len = ko_meta.as_ref().map(|m| m.len()).unwrap_or(0);
    let ko_mtime = ko_meta
        .as_ref()
        .and_then(|m| m.modified().ok())
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_secs())
        .unwrap_or(0);
    format!("{}:{}:{}", ko_len, ko_mtime, osrel.trim())
}

/// Returns true if a previous boot panicked inside insmod for this exact (ko + kernel) signature.
pub fn should_skip_insmod(guard_file: &Path, sig: &str) -> bool {
    if sig.is_empty() {
        return false;
    }
    read_trimmed(guard_file)
        .map(|prev| !prev.is_empty() && prev == sig)
        .unwrap_or(false)
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum KoLoadPlan {
    AlreadyCurrent(i64),
    HotReplace {
        loaded_abi: Option<i64>,
        selection: KoSelection,
    },
    FreshLoad(KoSelection),
    KeepStale {
        loaded_abi: Option<i64>,
        reason: &'static str,
    },
}

/// Decide whether to keep, hot-replace (`rmmod` + `insmod`), or fresh-load `cvchg.ko`.
/// Hot-replace only runs when an older/ABI-mismatched `.ko` is resident (e.g. after soft reboot),
/// no controller is actively running, a matching `.ko` exists on disk, and the crash-loop guard
/// has not blocked that candidate.
pub(crate) fn plan_ko_load(env: &SysEnv, osrel: &str, ctl_running: bool) -> KoLoadPlan {
    let sel = select_ko_for_kernel(&env.mod_dir, osrel);
    if !cvchg_loaded(env) {
        return KoLoadPlan::FreshLoad(sel);
    }
    let loaded = loaded_ko_abi(env);
    if loaded == Some(EXPECTED_KO_ABI) {
        return KoLoadPlan::AlreadyCurrent(EXPECTED_KO_ABI);
    }
    if ctl_running {
        return KoLoadPlan::KeepStale {
            loaded_abi: loaded,
            reason: "controller_running",
        };
    }
    let ko_path = match &sel {
        KoSelection::MatchedKmi { path, .. } | KoSelection::LegacyFallback { path } => path,
        KoSelection::MajorMismatch { .. } | KoSelection::NoneAvailable { .. } => {
            return KoLoadPlan::KeepStale {
                loaded_abi: loaded,
                reason: "no_replacement_ko",
            };
        }
    };
    let ko_sig = ko_guard_signature(ko_path, osrel);
    if should_skip_insmod(&env.ko_guard_file(), &ko_sig) {
        return KoLoadPlan::KeepStale {
            loaded_abi: loaded,
            reason: "insmod_guard",
        };
    }
    KoLoadPlan::HotReplace {
        loaded_abi: loaded,
        selection: sel,
    }
}

fn try_rmmod_cvchg(env: &SysEnv, log_path: &Path) -> bool {
    let rmmod_cmd = find_cmd("rmmod");
    for attempt in 0..2 {
        let out = Command::new(&rmmod_cmd).arg("cvchg").output();
        match out {
            Ok(o) => {
                let err = String::from_utf8_lossy(&o.stderr);
                if !err.trim().is_empty() {
                    append_log(log_path, &format!("rmmod stderr: {}", err.trim()));
                }
            }
            Err(e) => {
                append_log(log_path, &format!("rmmod exec error: {}", e));
            }
        }
        if !cvchg_loaded(env) {
            return true;
        }
        if attempt == 0 {
            thread::sleep(Duration::from_millis(500));
        }
    }
    !cvchg_loaded(env)
}

fn insmod_selected_ko(env: &SysEnv, log_path: &Path, osrel: &str, sel: KoSelection) {
    let ko_guard = env.ko_guard_file();
    match sel {
        KoSelection::MatchedKmi { path, kmi } => {
            let ko_sig = ko_guard_signature(&path, osrel);
            if should_skip_insmod(&ko_guard, &ko_sig) {
                append_log(
                    log_path,
                    &format!(
                        "skipping insmod {} (kmi={}): previous boot did not return from insmod ({}); running in userspace-only mode",
                        path.display(),
                        kmi,
                        ko_sig
                    ),
                );
            } else {
                if let Ok(mut f) = OpenOptions::new()
                    .create(true)
                    .write(true)
                    .truncate(true)
                    .open(&ko_guard)
                {
                    let _ = writeln!(f, "{}", ko_sig);
                    let _ = f.sync_all();
                }
                let rc = Command::new(find_cmd("insmod"))
                    .arg(&path)
                    .output()
                    .map(|o| {
                        let err = String::from_utf8_lossy(&o.stderr);
                        if !err.trim().is_empty() {
                            append_log(log_path, &format!("insmod stderr: {}", err.trim()));
                        }
                        o.status.code().unwrap_or(-1)
                    })
                    .unwrap_or(-1);
                let _ = fs::remove_file(&ko_guard);
                append_log(
                    log_path,
                    &format!("insmod {} (kmi={}) rc={}", path.display(), kmi, rc),
                );
            }
        }
        KoSelection::LegacyFallback { path } => {
            let ko_sig = ko_guard_signature(&path, osrel);
            if should_skip_insmod(&ko_guard, &ko_sig) {
                append_log(
                    log_path,
                    &format!(
                        "skipping insmod cvchg.ko: previous boot did not return from insmod ({}); running in userspace-only mode (delete {} or update module/kernel to retry)",
                        ko_sig,
                        ko_guard.display()
                    ),
                );
            } else {
                if let Ok(mut f) = OpenOptions::new()
                    .create(true)
                    .write(true)
                    .truncate(true)
                    .open(&ko_guard)
                {
                    let _ = writeln!(f, "{}", ko_sig);
                    let _ = f.sync_all();
                }
                let rc = Command::new(find_cmd("insmod"))
                    .arg(&path)
                    .output()
                    .map(|o| {
                        let err = String::from_utf8_lossy(&o.stderr);
                        if !err.trim().is_empty() {
                            append_log(log_path, &format!("insmod stderr: {}", err.trim()));
                        }
                        o.status.code().unwrap_or(-1)
                    })
                    .unwrap_or(-1);
                let _ = fs::remove_file(&ko_guard);
                append_log(log_path, &format!("insmod cvchg.ko rc={}", rc));
            }
        }
        KoSelection::MajorMismatch {
            path,
            ko_ver,
            kernel_ver,
        } => {
            let _ = fs::remove_file(&ko_guard);
            append_log(
                log_path,
                &format!(
                    "skipping {} due to kernel major.minor mismatch (ko={} vs kernel={}); running in userspace-only mode",
                    path.display(),
                    ko_ver,
                    kernel_ver
                ),
            );
        }
        KoSelection::NoneAvailable { kmi } => {
            let _ = fs::remove_file(&ko_guard);
            append_log(
                log_path,
                &format!(
                    "no matching cvchg ko for kmi={} (osrel={}); userspace-only mode active",
                    kmi.as_deref().unwrap_or("unknown"),
                    osrel
                ),
            );
        }
    }
}

fn service_clear_hooks(env: &SysEnv) {
    clear_kernel_hooks(env);
    shell_temp_inject_clear(env);
}

fn controller_running(env: &SysEnv) -> bool {
    let pids = find_module_pids(env);
    if pids.ctl_pid != 0 && pid_alive(pids.ctl_pid) {
        return true;
    }
    let md = env.mod_dir.to_string_lossy();
    let pid_file = env.cvchg_lock_dir().join("pid");
    if let Some(s) = read_trimmed(&pid_file) {
        if let Ok(p) = s.parse::<u32>() {
            if pid_alive(p) {
                match read_proc_argv(p) {
                    Some(argv) => {
                        if classify_module_argv(&md, &argv) == Some("run") {
                            return true;
                        }
                    }
                    None => return true,
                }
            }
        }
    }
    false
}

fn clean_stale_cvchg_lock(env: &SysEnv) {
    if !controller_running(env) {
        let _ = fs::remove_dir_all(env.cvchg_lock_dir());
    }
}

fn is_failsafe_latched(env: &SysEnv) -> bool {
    read_trimmed(&env.vot_dir.join("CHG_DISABLE/force_active")).as_deref() == Some("1")
        && read_trimmed(&env.vot_dir.join("CHG_DISABLE/force_val")).as_deref() == Some("1")
}

struct ServiceLock {
    dir: PathBuf,
    pid: u32,
}

impl ServiceLock {
    fn acquire(env: &SysEnv) -> Option<Self> {
        let dir = env.service_lock_dir();
        let my_pid = std::process::id();
        if other_service_running(env) {
            return None;
        }
        if let Some(p) = dir.parent() {
            let _ = fs::create_dir_all(p);
        }
        let pid_file = dir.join("pid");
        for _ in 0..3 {
            if fs::create_dir(&dir).is_ok() {
                let _ = fs::write(&pid_file, format!("{}\n", my_pid));
                thread::sleep(Duration::from_millis(200));
                if read_trimmed(&pid_file).as_deref() == Some(&my_pid.to_string())
                    && !other_service_running(env)
                {
                    return Some(Self { dir, pid: my_pid });
                }
                if read_trimmed(&pid_file).as_deref() == Some(&my_pid.to_string()) {
                    let _ = fs::remove_dir_all(&dir);
                }
                return None;
            }
            let mut opid = String::new();
            for _ in 0..4 {
                if let Some(v) = read_trimmed(&pid_file) {
                    if !v.is_empty() {
                        opid = v;
                        break;
                    }
                }
                thread::sleep(Duration::from_millis(200));
            }
            if let Ok(p) = opid.parse::<u32>() {
                if pid_alive(p) {
                    let md = env.mod_dir.to_string_lossy();
                    let argv = read_proc_argv(p)?;
                    if classify_module_argv(&md, &argv) == Some("service") {
                        return None;
                    }
                }
            }
            let stale = PathBuf::from(format!("{}.stale.{}", dir.display(), my_pid));
            if fs::rename(&dir, &stale).is_ok() {
                let _ = fs::remove_dir_all(&stale);
            }
        }
        None
    }
}

impl Drop for ServiceLock {
    fn drop(&mut self) {
        let pid_file = self.dir.join("pid");
        if read_trimmed(&pid_file).as_deref() == Some(&self.pid.to_string()) {
            let _ = fs::remove_dir_all(&self.dir);
        }
    }
}

/// Pre-arm kernel `svooc_init_cap_ma` before USB plug-in so AP VOOCPHY unlocks the
/// first `ASK_CURRENT_LEVEL` handshake ceiling (auto-cleared to 0 on ADSP, disabled, or HT hold).
pub(crate) fn sync_svooc_init_cap_for(env: &SysEnv, cfg: &Config, policy: &DevicePolicy) -> bool {
    if env.dry_run {
        return true;
    }
    let p = env.cvchg_param_dir.join("svooc_init_cap_ma");
    if !p.exists() {
        return true;
    }
    let caps = PlatformCaps::probe(env);
    let target_ma = if cfg.svooc_cv_enable == 1 && cfg.vooc_enable == 1 && caps.has_ap_voocphy {
        let raw = if cfg.svooc_cap_max > 0 {
            cfg.svooc_cap_max
        } else {
            policy.svooc_cap_max().0
        };
        let clamped = raw.min(SVOOC_CAP_MAX_LIMIT);
        if clamped >= 300 {
            clamped
        } else {
            0
        }
    } else {
        0
    };
    crate::sys::cv_set(env, "svooc_init_cap_ma", &target_ma.to_string())
}

fn apply_protocol_modes(env: &SysEnv, log_path: &Path) -> Config {
    let (mut cfg, policy) = load_config_and_policy(env);
    if !cfg.enforce_protocol_safety() {
        append_log(log_path, "ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1");
    }
    let _ = sync_protocol_disables(env, cfg.ufcs_enable, cfg.vooc_enable, cfg.pps_enable);
    let _ = sync_plc_force_buck(env, cfg.bypass_force_buck == 1);
    let _ = sync_svooc_init_cap_for(env, &cfg, &policy);
    cfg
}

fn service_sync_lifecycle(env: &SysEnv, log_path: &Path, force_clear: bool) -> (bool, Config) {
    let (cfg, policy) = load_config_and_policy(env);
    let batt = read_battery_log(env);
    let bt = batt.as_ref().map(|b| b.batt_temp);
    let active_ct = batt.as_ref().map(|b| b.charge_type).filter(|&ct| ct > 0);
    let tb = read_effective_temp_bounds(env, &cfg, &policy, active_ct);
    if ht_hold_is_active(env, bt, tb.engage_max.0, tb.engage_resume.0) {
        if let Some(t) = bt {
            if t >= tb.engage_max.0 {
                if !ht_hold_exists(env) {
                    append_log(
                        log_path,
                        &format!(
                            "HIGH_TEMP_HOLD_SERVICE temp={} >= {} -> stock",
                            t, tb.engage_max.0
                        ),
                    );
                }
                ht_hold_set(env);
            }
        }
        service_clear_hooks(env);
        let _ = sync_plc_force_buck(env, false);
        clear_all_forces(env, false);
        return (false, cfg);
    }
    if ht_hold_exists(env) {
        ht_hold_clear(env);
        append_log(
            log_path,
            &format!(
                "HIGH_TEMP_RESUME_SERVICE temp={} <= {}",
                bt.map(|v| v.to_string()).unwrap_or_else(|| "NA".into()),
                tb.engage_resume.0
            ),
        );
    }
    if force_clear {
        clear_control_forces(env, false);
    }
    let cfg = apply_protocol_modes(env, log_path);
    (true, cfg)
}

pub fn run_service_daemon(env: SysEnv) -> i32 {
    #[cfg(target_os = "linux")]
    unsafe {
        let _ = setsid();
        signal(SIGHUP, SIG_IGN);
        signal(SIGPIPE, SIG_IGN);
    }
    let self_exe = std::env::current_exe().unwrap_or_else(|_| env.mod_dir.join("bin/cvchg"));
    match Command::new(&self_exe)
        .arg("service")
        .env("MODDIR", &env.mod_dir)
        .env("LOG_DIR", &env.log_dir)
        .env("CONF", &env.conf_path)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
    {
        Ok(_) => 0,
        Err(e) => {
            eprintln!("service-daemon spawn failed: {}", e);
            1
        }
    }
}

/// Returns true if `/proc/self/cgroup` shows the process is trapped inside an Android app
/// or non-root cgroup (e.g. `0::/uid_10321/pid_18900`), where closing the Manager/WebUI app
/// triggers `Process.killProcessGroup()` (SIGKILL) or cgroup freezer.
pub fn cgroup_needs_detach(proc_cgroup: &str) -> bool {
    for line in proc_cgroup.lines() {
        let mut parts = line.splitn(3, ':');
        let _id = parts.next();
        let _subsys = parts.next();
        if let Some(path) = parts.next() {
            let p = path.trim();
            if !p.is_empty() && p != "/" {
                return true;
            }
        }
    }
    false
}

/// Escape Android app cgroups (cgroup v2 + v1 freezer/cpu/cpuset/blkio) and reset oom_score_adj
/// so a daemon restarted from WebUI (`ksu.spawn`) survives when the Manager app is swiped away.
fn detach_android_cgroups() -> Option<String> {
    let before = fs::read_to_string("/proc/self/cgroup").ok()?;
    if !cgroup_needs_detach(&before) {
        return None;
    }
    let pid_line = format!("{}\n", std::process::id());
    let mut moved = Vec::new();
    for path in &[
        "/sys/fs/cgroup/cgroup.procs",
        "/dev/freezer/cgroup.procs",
        "/dev/cpuctl/cgroup.procs",
        "/dev/cpuset/cgroup.procs",
        "/dev/blkio/cgroup.procs",
        "/acct/cgroup.procs",
    ] {
        if Path::new(path).exists() && fs::write(path, &pid_line).is_ok() {
            moved.push(*path);
        }
    }
    let _ = fs::write("/proc/self/oom_score_adj", "0\n");
    if moved.is_empty() {
        None
    } else {
        Some(moved.join(","))
    }
}

pub fn run_service(mut env: SysEnv) -> i32 {
    init_service_process(true);
    let detached_cgroups = detach_android_cgroups();
    let _ = fs::create_dir_all(&env.log_dir);
    let log_path = env.log_file();
    let panic_log = log_path.clone();
    std::panic::set_hook(Box::new(move |info| {
        append_log(&panic_log, &format!("PANIC in service: {}", info));
    }));

    let _lock = match ServiceLock::acquire(&env) {
        Some(l) => l,
        None => {
            append_log(&log_path, "service already running (lock held), exit");
            return 0;
        }
    };

    rotate_log(&log_path);
    append_log(
        &log_path,
        &format!(
            "service boot pid={} MODDIR={}",
            std::process::id(),
            env.mod_dir.display()
        ),
    );
    if let Some(cg) = detached_cgroups {
        append_log(
            &log_path,
            &format!("detached from app cgroup -> root ({})", cg),
        );
    }

    // Wait for Android boot completion
    let getprop_cmd = find_cmd("getprop");
    for _ in 0..120 {
        if SVC_STOP.load(Ordering::Relaxed) {
            return 0;
        }
        match Command::new(&getprop_cmd).arg("sys.boot_completed").output() {
            Ok(o) => {
                if String::from_utf8_lossy(&o.stdout).trim() == "1" {
                    break;
                }
                sleep_stop_aware(2000);
            }
            Err(e) => {
                append_log(
                    &log_path,
                    &format!("getprop unavailable ({}), waiting up to 15s for nodes", e),
                );
                for _ in 0..15 {
                    env.reprobe_candidates();
                    if SVC_STOP.load(Ordering::Relaxed)
                        || (PlatformCaps::probe(&env).is_supported()
                            && env.usb_online_file.is_file())
                    {
                        break;
                    }
                    sleep_stop_aware(1000);
                }
                break;
            }
        }
    }

    // Early boot driver stabilization wait (re-probing candidate sysfs paths each round)
    let uptime_s = read_trimmed(Path::new("/proc/uptime"))
        .and_then(|s| s.split('.').next()?.parse::<u64>().ok())
        .unwrap_or(100);
    if uptime_s < 60 {
        for _ in 0..25 {
            env.reprobe_candidates();
            if SVC_STOP.load(Ordering::Relaxed)
                || (PlatformCaps::probe(&env).is_supported() && env.usb_online_file.is_file())
            {
                break;
            }
            sleep_stop_aware(1000);
        }
        sleep_stop_aware(5000);
    } else {
        for _ in 0..10 {
            env.reprobe_candidates();
            if SVC_STOP.load(Ordering::Relaxed)
                || (PlatformCaps::probe(&env).is_supported() && env.usb_online_file.is_file())
            {
                break;
            }
            sleep_stop_aware(1000);
        }
    }
    if SVC_STOP.load(Ordering::Relaxed) {
        return 0;
    }

    // Final candidate re-probe & post-boot timezone refresh before device resolution and platform gate.
    env.reprobe_candidates();
    refresh_local_tz_offset();
    let caps = PlatformCaps::probe(&env);
    let dev = DevicePolicy::resolve(&env, 0);
    append_log(
        &log_path,
        &format!(
            "service start (Rust / {} {} soc={} kmi={} profile={}) pid={} MODDIR={}",
            dev.model,
            dev.cell_series.as_str(),
            dev.soc_vendor.as_str(),
            dev.kmi_key,
            dev.profile_label,
            std::process::id(),
            env.mod_dir.display()
        ),
    );

    // Fail-closed platform support gate: never take over non-Oplus charging stacks.
    if let Err(reason) = caps.check_support(&env.vot_dir) {
        append_log(
            &log_path,
            &format!(
                "UNSUPPORTED_PLATFORM ({}); exiting cleanly without modifying charging nodes",
                reason
            ),
        );
        return 0;
    }

    // Auto-generate device-calibrated cvchg.conf on first boot if missing.
    if !env.conf_path.is_file() {
        let ok = conf_write_default_for_policy(&env, &dev, false);
        append_log(
            &log_path,
            &format!(
                "generated initial cvchg.conf (model={} series={} fv={:?} ok={})",
                dev.model,
                dev.cell_series.as_str(),
                dev.factory_fv.map(|v| v.0),
                ok
            ),
        );
    }

    // Load kernel helper module with multi-KMI routing, stale-ABI hot-replace & crash-loop guard:
    // 1. Prefer `bin/ko/<kmi>.ko` matching running kernel's GKI KMI;
    // 2. Fallback to legacy `bin/cvchg.ko` only if major.minor matches;
    // 3. If an older `cvchg.ko` (missing `ko_abi` or mismatched ABI) survived soft-reboot,
    //    safely clear hooks, `rmmod cvchg`, and `insmod` the new `.ko`;
    // 4. If a previous boot panicked inside insmod for this exact (size:mtime:osrelease),
    //    skip insmod and degrade safely to userspace-only mode.
    let osrel = read_trimmed(&env.osrelease_file).unwrap_or_default();
    let ko_guard = env.ko_guard_file();
    match plan_ko_load(&env, &osrel, controller_running(&env)) {
        KoLoadPlan::AlreadyCurrent(abi) => {
            let _ = fs::remove_file(&ko_guard);
            append_log(&log_path, &format!("cvchg.ko already loaded (abi={})", abi));
        }
        KoLoadPlan::KeepStale { loaded_abi, reason } => {
            append_log(
                &log_path,
                &format!(
                    "stale cvchg.ko kept (loaded_abi={:?} want={} reason={})",
                    loaded_abi, EXPECTED_KO_ABI, reason
                ),
            );
        }
        KoLoadPlan::HotReplace {
            loaded_abi,
            selection,
        } => {
            service_clear_hooks(&env);
            if try_rmmod_cvchg(&env, &log_path) {
                append_log(
                    &log_path,
                    &format!(
                        "stale cvchg.ko unloaded (loaded_abi={:?} -> want={}); hot-loading replacement",
                        loaded_abi, EXPECTED_KO_ABI
                    ),
                );
                insmod_selected_ko(&env, &log_path, &osrel, selection);
            } else {
                append_log(
                    &log_path,
                    &format!(
                        "stale cvchg.ko rmmod failed (loaded_abi={:?} want={}); keeping existing ko (full reboot recommended)",
                        loaded_abi, EXPECTED_KO_ABI
                    ),
                );
            }
        }
        KoLoadPlan::FreshLoad(selection) => {
            insmod_selected_ko(&env, &log_path, &osrel, selection);
        }
    }

    service_clear_hooks(&env);

    let (cfg0, policy0) = load_config_and_policy(&env);
    if let Some(warn) = cfg0.above_device_fv_warning(&policy0) {
        append_log(&log_path, &warn);
    }
    let boot_batt = read_battery_log(&env);
    let boot_bt = boot_batt.as_ref().map(|b| b.batt_temp);
    let boot_ct = boot_batt.as_ref().map(|b| b.charge_type).filter(|&ct| ct > 0);
    let tb0 = read_effective_temp_bounds(&env, &cfg0, &policy0, boot_ct);
    if ht_hold_is_active(&env, boot_bt, tb0.engage_max.0, tb0.engage_resume.0) {
        ht_hold_set(&env);
        let _ = sync_plc_force_buck(&env, false);
        clear_all_forces(&env, false);
        append_log(
            &log_path,
            &format!(
                "HIGH_TEMP_BOOT_HOLD temp={} max={} resume={}",
                boot_bt.map(|v| v.to_string()).unwrap_or_else(|| "NA".into()),
                tb0.engage_max.0,
                tb0.engage_resume.0
            ),
        );
    } else {
        ht_hold_clear(&env);
        if env.cvchg_param_dir.join("puc_stat").is_file()
            && env.cvchg_param_dir.join("full_hook").exists()
        {
            let ps = read_trimmed(&env.cvchg_param_dir.join("puc_stat")).unwrap_or_default();
            let ws =
                read_trimmed(&env.cvchg_param_dir.join("warm_stat")).unwrap_or_else(|| "NA".into());
            let pds =
                read_trimmed(&env.cvchg_param_dir.join("pdo_stat")).unwrap_or_else(|| "NA".into());
            let svs = read_trimmed(&env.cvchg_param_dir.join("svooc_stat"))
                .unwrap_or_else(|| "NA".into());
            append_log(
                &log_path,
                &format!(
                    "hooks ready: puc_stat={} warm_stat={} pdo_stat={} svooc_stat={}",
                    ps, ws, pds, svs
                ),
            );
        }
        if !controller_running(&env) {
            clear_control_forces(&env, false);
            let cfg = apply_protocol_modes(&env, &log_path);
            append_log(
                &log_path,
                &format!(
                    "pre-wait protocol mode applied (UFCS_ENABLE={} VOOC_ENABLE={} PPS_ENABLE={} BYPASS_FORCE_BUCK={})",
                    cfg.ufcs_enable, cfg.vooc_enable, cfg.pps_enable, cfg.bypass_force_buck
                ),
            );
        }
    }

    let self_exe = std::env::current_exe().unwrap_or_else(|_| env.mod_dir.join("bin/cvchg"));

    loop {
        if SVC_STOP.load(Ordering::Relaxed) {
            break;
        }
        if controller_running(&env) {
            append_log(
                &log_path,
                "cvchg already running -> skip wait & pre-start clear",
            );
            sleep_stop_aware(60_000);
            continue;
        }
        let _ = service_sync_lifecycle(&env, &log_path, false);

        if read_trimmed(&env.usb_online_file).as_deref() == Some("1") {
            append_log(&log_path, "usb online, skip netlink wait");
        } else {
            // Run `cvchg wait` as a child process and record .wait.pid so WebUI can observe CW_PID in O(1).
            let wait_err = OpenOptions::new()
                .create(true)
                .append(true)
                .open(&log_path)
                .map(Stdio::from)
                .unwrap_or_else(|_| Stdio::null());
            let wait_pid_file = env.wait_pid_file();
            let wait_rc = match Command::new(&self_exe)
                .arg("wait")
                .env("MODDIR", &env.mod_dir)
                .env("USB_ONLINE_FILE", &env.usb_online_file)
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(wait_err)
                .spawn()
            {
                Ok(mut child) => {
                    let _ = write_atomic(
                        &wait_pid_file,
                        &format!("{}\n", child.id()),
                        0o644,
                        false,
                    );
                    let rc = wait_child_interruptible(&mut child, &SVC_STOP);
                    let _ = fs::remove_file(&wait_pid_file);
                    rc
                }
                Err(_) => {
                    let _ = fs::remove_file(&wait_pid_file);
                    wait_for_charger(&env.usb_online_file, true)
                }
            };
            if SVC_STOP.load(Ordering::Relaxed) {
                break;
            }
            if wait_rc != 0 {
                append_log(
                    &log_path,
                    &format!("charger wait rc={}, fallback 30s", wait_rc),
                );
                sleep_stop_aware(30_000);
                continue;
            }
        }

        sleep_stop_aware(3000);
        if SVC_STOP.load(Ordering::Relaxed) {
            break;
        }
        if controller_running(&env) {
            append_log(
                &log_path,
                "cvchg already running -> skip pre-start clear & launch",
            );
            sleep_stop_aware(60_000);
            continue;
        }

        let (ok_sync, cfg) = service_sync_lifecycle(&env, &log_path, true);
        if ok_sync {
            append_log(
                &log_path,
                &format!(
                    "pre-start clear forces + protocol mode (UFCS_ENABLE={} VOOC_ENABLE={} PPS_ENABLE={} BYPASS_FORCE_BUCK={})",
                    cfg.ufcs_enable, cfg.vooc_enable, cfg.pps_enable, cfg.bypass_force_buck
                ),
            );
        } else {
            append_log(
                &log_path,
                "pre-start high-temp hold -> keep stock (forces released)",
            );
        }

        append_log(&log_path, "charger online -> start cvchg run");
        let log_out = OpenOptions::new().create(true).append(true).open(&log_path);
        let rc = match log_out {
            Ok(f) => {
                let f2 = f.try_clone().ok();
                let mut cmd = Command::new(&self_exe);
                cmd.arg("run")
                    .env("MODDIR", &env.mod_dir)
                    .env("LOG_DIR", &env.log_dir)
                    .env("CONF", &env.conf_path)
                    .stdin(Stdio::null())
                    .stdout(Stdio::from(f));
                if let Some(ferr) = f2 {
                    cmd.stderr(Stdio::from(ferr));
                }
                cmd.status().map(|s| s.code().unwrap_or(1)).unwrap_or(1)
            }
            Err(_) => 1,
        };
        if SVC_STOP.load(Ordering::Relaxed) {
            service_clear_hooks(&env);
            let _ = fs::remove_file(env.thermal_file());
            let _ = fs::remove_file(env.state_file());
            break;
        }

        if rc == 42 || controller_running(&env) {
            append_log(
                &log_path,
                &format!("cvchg already running (rc={}) -> skip post-exit cleanup", rc),
            );
            sleep_stop_aware(60_000);
            continue;
        }

        service_clear_hooks(&env);
        let _ = fs::remove_file(env.thermal_file());
        let _ = fs::remove_file(env.state_file());
        append_log(&log_path, &format!("cvchg exited rc={}", rc));

        // Preserve FAILSAFE CHG_DISABLE=1 latch until unplug if controller exited abnormally.
        if read_trimmed(&env.usb_online_file).as_deref() == Some("1") && is_failsafe_latched(&env) {
            clean_stale_cvchg_lock(&env);
            let _ = fs::remove_file(env.thermal_file());
            let _ = fs::remove_file(env.state_file());
            service_clear_hooks(&env);
            clear_all_forces(&env, true);
            append_log(
                &log_path,
                &format!(
                    "FAILSAFE_LATCH_PRESERVED rc={} -> keep CHG_DISABLE=1 until unplug",
                    rc
                ),
            );
            while !SVC_STOP.load(Ordering::Relaxed)
                && read_trimmed(&env.usb_online_file).as_deref() == Some("1")
                && is_failsafe_latched(&env)
            {
                sleep_stop_aware(5000);
            }
            if SVC_STOP.load(Ordering::Relaxed) {
                break;
            }
            append_log(&log_path, "FAILSAFE_LATCH_ENDED -> release forces");
            let _ = service_sync_lifecycle(&env, &log_path, true);
            rotate_log_if_large(&log_path);
            continue;
        }

        let _ = service_sync_lifecycle(&env, &log_path, true);
        rotate_log_if_large(&log_path);
        if read_trimmed(&env.usb_online_file).as_deref() == Some("1") {
            sleep_stop_aware(60_000);
        }
    }
    let _ = fs::remove_file(env.wait_pid_file());
    append_log(&log_path, "service stopped");
    0
}

pub fn run_post_fs_data(env: SysEnv) -> i32 {
    kill_module_procs(&env, true);
    clear_all_forces(&env, false);
    let _ = sync_plc_force_buck(&env, false);
    clear_kernel_hooks(&env);
    shell_temp_inject_clear(&env);
    ht_hold_clear(&env);
    // NOTE: do NOT delete .ko_insmod_pending here; service.rs checks it after reboot!
    cleanup_transient_files(&env, false);
    0
}

pub fn run_uninstall(env: SysEnv) -> i32 {
    kill_module_procs(&env, true);
    clear_kernel_hooks(&env);
    shell_temp_inject_clear(&env);
    if cvchg_loaded(&env) {
        let rmmod_cmd = find_cmd("rmmod");
        let ok = Command::new(&rmmod_cmd)
            .arg("cvchg")
            .status()
            .map(|s| s.success())
            .unwrap_or(false);
        if !ok {
            thread::sleep(Duration::from_secs(1));
            let ok2 = Command::new(&rmmod_cmd)
                .arg("cvchg")
                .status()
                .map(|s| s.success())
                .unwrap_or(false);
            if !ok2 {
                eprintln!(
                    "cvchg uninstall: WARN rmmod cvchg failed (hooks already cleared to 0)"
                );
            }
        }
    }
    clear_all_forces(&env, false);
    let _ = sync_plc_force_buck(&env, false);
    ht_hold_clear(&env);
    cleanup_transient_files(&env, true);
    0
}

fn cleanup_transient_files(env: &SysEnv, include_ko_guard: bool) {
    let logs = env.mod_dir.join("logs");
    let _ = fs::remove_dir_all(logs.join(".cvchg.lock"));
    let _ = fs::remove_dir_all(logs.join(".service.lock"));
    let _ = fs::remove_dir_all(logs.join(".conf.lock"));
    let _ = fs::remove_file(logs.join(".thermal"));
    let _ = fs::remove_file(logs.join(".state"));
    let _ = fs::remove_file(logs.join(".shell_inject"));
    let _ = fs::remove_file(logs.join(".wait.pid"));
    let _ = fs::remove_file(logs.join(".shell_back_tz"));
    let _ = fs::remove_file(logs.join(".device_model"));
    let _ = fs::remove_file(logs.join(".soc_vendor"));
    let _ = fs::remove_file(logs.join(".batt_num"));
    if include_ko_guard {
        let _ = fs::remove_file(env.ko_guard_file());
    }
    if let Ok(entries) = fs::read_dir(&logs) {
        for e in entries.flatten() {
            let name = e.file_name().to_string_lossy().to_string();
            if name.contains(".lock.stale.")
                || name.contains(".tmp.")
            {
                let p = e.path();
                if p.is_dir() {
                    let _ = fs::remove_dir_all(&p);
                } else {
                    let _ = fs::remove_file(&p);
                }
            }
        }
    }
}
