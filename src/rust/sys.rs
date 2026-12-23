// SPDX-License-Identifier: GPL-2.0-only
// System, procfs, sysfs, votable, battery_log, PLC, shell_back, local timezone & process helpers.
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

use std::collections::{HashMap, HashSet};
use std::fs::{self, File, OpenOptions};
use std::io::{Read, Write};
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crate::device::{PlatformCaps, ProtoDisableMode};

pub const MODULE_VERSION: &str = "v2.4.0-beta.5";
/// Monotonic kernel module ABI version; must match `CVCHG_KO_ABI` in `src/cvchg.c`.
/// Bumped whenever hooks/params change so soft-reboot/in-place upgrades hot-replace stale `cvchg.ko`.
pub const EXPECTED_KO_ABI: i64 = 6;
pub const UFCS_CAP_MAX: i64 = 13700;
/// 7-bit AP VOOCPHY SVOOC wire protocol ceiling (`127 * 100 mA = 12700 mA` IBUS).
pub const SVOOC_CAP_MAX_LIMIT: i64 = 12700;

/// Control-plane votables cleared during routine releases (`PROTO_LOST`, `BUS_DROP`,
/// `PLC_BYPASS`, `DONE_FULL`, pre-start/pre-wait cleanup). Never touches `PROTO_DISABLE_NODES`.
pub const CONTROL_VOT_NODES: &[&str] = &[
    "UFCS_CURR",
    "PPS_CURR",
    "COOL_DOWN",
    "FV_MAX",
    "GAUGE_UPDATE",
    "CHG_DISABLE",
];

/// Protocol-disable votables: only cleared on high-temp handover, `stop_and_clear`,
/// `clear_forces`, `post-fs-data`, and `uninstall`; routine releases use idempotent sync
/// to eliminate `1 -> 0 -> 1` callback glitches.
pub const PROTO_DISABLE_NODES: &[&str] = &["UFCS_DISABLE", "VOOC_DISABLE", "PPS_DISABLE"];

/// Full module votable list (9 nodes, original diagnostic order for `webui nodes` and `recon`).
pub const VOT_NODES: &[&str] = &[
    "UFCS_CURR",
    "PPS_CURR",
    "COOL_DOWN",
    "FV_MAX",
    "GAUGE_UPDATE",
    "UFCS_DISABLE",
    "VOOC_DISABLE",
    "PPS_DISABLE",
    "CHG_DISABLE",
];

/// Legacy/stock SVOOC & wired votables: cleared defensively only on release/handover.
pub const STOCK_HANDOVER_NODES: &[&str] = &["VOOC_CURR", "WIRED_FCC", "WIRED_ICL"];

static TMP_SEQ: AtomicU64 = AtomicU64::new(0);
const TZ_UNSET: i64 = i64::MIN;
const TZ_REPROBE_INTERVAL_MS: u64 = 600_000;
static LOCAL_TZ_OFFSET: AtomicI64 = AtomicI64::new(TZ_UNSET);
static LOCAL_TZ_LOCKED: AtomicBool = AtomicBool::new(false);
static LOCAL_TZ_LAST_PROBE_MS: AtomicU64 = AtomicU64::new(0);

const BATT_DIR_CANDIDATES: &[&str] = &[
    "/sys/devices/virtual/oplus_chg/battery",
    "/sys/class/oplus_chg/battery",
    "/sys/devices/platform/oplus_chg/battery",
];
const ADP_FILE_CANDIDATES: &[&str] = &[
    "/sys/devices/virtual/oplus_chg/common/adapter_power",
    "/sys/class/oplus_chg/common/adapter_power",
];
const CPA_FILE_CANDIDATES: &[&str] = &[
    "/sys/class/oplus_chg/common/cpa_power",
    "/sys/devices/virtual/oplus_chg/common/cpa_power",
];
const USB_ONLINE_CANDIDATES: &[&str] = &[
    "/sys/class/power_supply/usb/online",
    "/sys/class/oplus_chg/usb/online",
];
const PLC_FILE_CANDIDATES: &[&str] = &[
    "/sys/class/oplus_chg/common/plc",
    "/sys/devices/virtual/oplus_chg/common/plc",
];
const DT_ROOT_CANDIDATES: &[&str] = &["/sys/firmware/devicetree/base", "/proc/device-tree"];

/// Tracks which candidate-probed paths were explicitly overridden via environment variables,
/// so `SysEnv::reprobe_candidates()` only re-scans non-overridden fields.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SysEnvOverrides {
    pub batt_dir: bool,
    pub adp_file: bool,
    pub cpa_file: bool,
    pub mmi_file: bool,
    pub head_file: bool,
    pub content_file: bool,
    pub usb_online_file: bool,
    pub plc_file: bool,
    pub dt_root: bool,
}

impl SysEnvOverrides {
    #[cfg(test)]
    pub const fn all() -> Self {
        Self {
            batt_dir: true,
            adp_file: true,
            cpa_file: true,
            mmi_file: true,
            head_file: true,
            content_file: true,
            usb_online_file: true,
            plc_file: true,
            dt_root: true,
        }
    }
}

#[derive(Clone, Debug)]
pub struct SysEnv {
    pub mod_dir: PathBuf,
    pub conf_path: PathBuf,
    pub log_dir: PathBuf,
    pub vot_dir: PathBuf,
    pub batt_dir: PathBuf,
    pub adp_file: PathBuf,
    pub cpa_file: PathBuf,
    pub mmi_file: PathBuf,
    pub head_file: PathBuf,
    pub content_file: PathBuf,
    pub cvchg_param_dir: PathBuf,
    pub usb_online_file: PathBuf,
    pub plc_file: PathBuf,
    pub thermal_root: PathBuf,
    pub proc_modules: PathBuf,
    pub export_dir: PathBuf,
    pub ps_batt_dir: PathBuf,
    pub dt_root: PathBuf,
    pub osrelease_file: PathBuf,
    pub dry_run: bool,
    pub env_overrides: SysEnvOverrides,
}

pub fn normalize_dir(p: PathBuf) -> PathBuf {
    let s = p.to_string_lossy();
    let trimmed = s.trim_end_matches('/');
    if trimmed.is_empty() {
        if s.starts_with('/') {
            PathBuf::from("/")
        } else {
            p
        }
    } else if trimmed.len() != s.len() {
        PathBuf::from(trimmed)
    } else {
        p
    }
}

pub fn find_cmd(name: &str) -> PathBuf {
    if name.contains('/') {
        return PathBuf::from(name);
    }
    for dir in &[
        "/system/bin",
        "/vendor/bin",
        "/data/adb/ksu/bin",
        "/data/adb/magisk",
        "/sbin",
    ] {
        let cand = Path::new(dir).join(name);
        if cand.exists() {
            return cand;
        }
    }
    PathBuf::from(name)
}

impl SysEnv {
    pub fn from_env() -> Self {
        let mod_dir = normalize_dir(
            std::env::var("MODDIR")
                .ok()
                .filter(|s| !s.trim().is_empty())
                .map(PathBuf::from)
                .or_else(Self::detect_mod_dir)
                .unwrap_or_else(|| PathBuf::from("/data/adb/modules/cvchg")),
        );

        let conf_path = std::env::var("CONF")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| mod_dir.join("cvchg.conf"));

        let log_dir = std::env::var("LOG_DIR")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| mod_dir.join("logs"));

        let vot_dir = env_path("VOT", "/proc/oplus-votable");
        let (batt_dir, batt_dir_ov) = env_path_candidates_tracked("BATTDIR", BATT_DIR_CANDIDATES);
        let (adp_file, adp_file_ov) = env_path_candidates_tracked("ADP", ADP_FILE_CANDIDATES);
        let (cpa_file, cpa_file_ov) = env_path_candidates_tracked("CPA", CPA_FILE_CANDIDATES);
        let (mmi_file, mmi_file_ov) =
            env_path_or_default_tracked("MMI", || batt_dir.join("mmi_charging_enable"));
        let (head_file, head_file_ov) =
            env_path_or_default_tracked("HEADFILE", || batt_dir.join("battery_log_head"));
        let (content_file, content_file_ov) =
            env_path_or_default_tracked("CONTENTFILE", || batt_dir.join("battery_log_content"));
        let cvchg_param_dir = env_path("CVCHG_PARAM_DIR", "/sys/module/cvchg/parameters");
        let (usb_online_file, usb_online_ov) =
            env_path_candidates_tracked("USB_ONLINE_FILE", USB_ONLINE_CANDIDATES);
        let (plc_file, plc_file_ov) = env_path_candidates_tracked("PLC_FILE", PLC_FILE_CANDIDATES);
        let thermal_root = env_path("THERMAL_ROOT", "/sys/class/thermal");
        let proc_modules = env_path("PROC_MODULES", "/proc/modules");
        let export_dir = env_path("EXPORT_DIR", "/sdcard/Download/cvchg");
        let ps_batt_dir = env_path("PS_BATT_DIR", "/sys/class/power_supply/battery");
        let (dt_root, dt_root_ov) = env_path_candidates_tracked("DT_ROOT", DT_ROOT_CANDIDATES);
        let osrelease_file = env_path("OSRELEASE_FILE", "/proc/sys/kernel/osrelease");
        let dry_run = std::env::var("DRY_RUN").ok().as_deref() == Some("1");

        let env_overrides = SysEnvOverrides {
            batt_dir: batt_dir_ov,
            adp_file: adp_file_ov,
            cpa_file: cpa_file_ov,
            mmi_file: mmi_file_ov,
            head_file: head_file_ov,
            content_file: content_file_ov,
            usb_online_file: usb_online_ov,
            plc_file: plc_file_ov,
            dt_root: dt_root_ov,
        };

        Self {
            mod_dir,
            conf_path,
            log_dir,
            vot_dir,
            batt_dir,
            adp_file,
            cpa_file,
            mmi_file,
            head_file,
            content_file,
            cvchg_param_dir,
            usb_online_file,
            plc_file,
            thermal_root,
            proc_modules,
            export_dir,
            ps_batt_dir,
            dt_root,
            osrelease_file,
            dry_run,
            env_overrides,
        }
    }

    /// Re-scan candidate sysfs/devicetree paths for fields that were NOT explicitly overridden
    /// via environment variables. Prevents early-boot startup from permanently locking onto
    /// `candidates[0]` before kernel drivers finish creating alternate sysfs paths.
    pub fn reprobe_candidates(&mut self) {
        self.reprobe_candidates_from(
            BATT_DIR_CANDIDATES,
            ADP_FILE_CANDIDATES,
            CPA_FILE_CANDIDATES,
            USB_ONLINE_CANDIDATES,
            PLC_FILE_CANDIDATES,
            DT_ROOT_CANDIDATES,
        );
    }

    pub fn reprobe_candidates_from<P: AsRef<Path>>(
        &mut self,
        batt_cands: &[P],
        adp_cands: &[P],
        cpa_cands: &[P],
        usb_cands: &[P],
        plc_cands: &[P],
        dt_cands: &[P],
    ) {
        if !self.env_overrides.batt_dir {
            if let Some(p) = first_existing_candidate(batt_cands) {
                self.batt_dir = p;
            }
        }
        if !self.env_overrides.mmi_file {
            self.mmi_file = self.batt_dir.join("mmi_charging_enable");
        }
        if !self.env_overrides.head_file {
            self.head_file = self.batt_dir.join("battery_log_head");
        }
        if !self.env_overrides.content_file {
            self.content_file = self.batt_dir.join("battery_log_content");
        }
        if !self.env_overrides.adp_file {
            if let Some(p) = first_existing_candidate(adp_cands) {
                self.adp_file = p;
            }
        }
        if !self.env_overrides.cpa_file {
            if let Some(p) = first_existing_candidate(cpa_cands) {
                self.cpa_file = p;
            }
        }
        if !self.env_overrides.usb_online_file {
            if let Some(p) = first_existing_candidate(usb_cands) {
                self.usb_online_file = p;
            }
        }
        if !self.env_overrides.plc_file {
            if let Some(p) = first_existing_candidate(plc_cands) {
                self.plc_file = p;
            }
        }
        if !self.env_overrides.dt_root {
            if let Some(p) = first_existing_candidate(dt_cands) {
                self.dt_root = p;
            }
        }
    }

    fn detect_mod_dir() -> Option<PathBuf> {
        let exe = std::env::current_exe().ok()?;
        let parent = exe.parent()?;
        if parent.file_name().and_then(|n| n.to_str()) == Some("bin") {
            let grand = parent.parent()?;
            if grand.join("module.prop").is_file() || grand.join("cvchg.conf").is_file() {
                return Some(grand.to_path_buf());
            }
        }
        if parent.join("module.prop").is_file() {
            return Some(parent.to_path_buf());
        }
        None
    }

    pub fn ht_hold_file(&self) -> PathBuf {
        std::env::var("HT_HOLD_FILE")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| self.mod_dir.join("logs/.ht_hold"))
    }

    pub fn shell_inject_file(&self) -> PathBuf {
        std::env::var("SHELL_INJECT_FILE")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| self.mod_dir.join("logs/.shell_inject"))
    }

    pub fn conf_lock_dir(&self) -> PathBuf {
        std::env::var("CONF_LOCK_DIR")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| self.mod_dir.join("logs/.conf.lock"))
    }

    pub fn state_file(&self) -> PathBuf {
        self.mod_dir.join("logs/.state")
    }

    pub fn thermal_file(&self) -> PathBuf {
        self.mod_dir.join("logs/.thermal")
    }

    pub fn log_file(&self) -> PathBuf {
        self.log_dir.join("cvchg.log")
    }

    pub fn csv_cache_file(&self) -> PathBuf {
        self.log_dir.join(".csv_rows.cache")
    }

    pub fn prop_file(&self) -> PathBuf {
        self.mod_dir.join("module.prop")
    }

    pub fn cvchg_lock_dir(&self) -> PathBuf {
        self.mod_dir.join("logs/.cvchg.lock")
    }

    pub fn service_lock_dir(&self) -> PathBuf {
        self.mod_dir.join("logs/.service.lock")
    }

    pub fn wait_pid_file(&self) -> PathBuf {
        self.mod_dir.join("logs/.wait.pid")
    }

    pub fn shell_back_cache_file(&self) -> PathBuf {
        self.mod_dir.join("logs/.shell_back_tz")
    }

    pub fn device_model_cache_file(&self) -> PathBuf {
        self.mod_dir.join("logs/.device_model")
    }

    pub fn soc_vendor_cache_file(&self) -> PathBuf {
        self.mod_dir.join("logs/.soc_vendor")
    }

    pub fn batt_num_cache_file(&self) -> PathBuf {
        self.mod_dir.join("logs/.batt_num")
    }

    pub fn voocphy_support_cache_file(&self) -> PathBuf {
        self.mod_dir.join("logs/.voocphy_support")
    }

    pub fn ko_guard_file(&self) -> PathBuf {
        self.log_dir.join(".ko_insmod_pending")
    }
}

fn first_existing_candidate<P: AsRef<Path>>(candidates: &[P]) -> Option<PathBuf> {
    for cand in candidates {
        let p = cand.as_ref();
        if p.exists() {
            return Some(p.to_path_buf());
        }
    }
    None
}

fn env_path_candidates_tracked(key: &str, candidates: &[&str]) -> (PathBuf, bool) {
    if let Ok(v) = std::env::var(key) {
        let t = v.trim();
        if !t.is_empty() {
            return (PathBuf::from(t), true);
        }
    }
    if let Some(p) = first_existing_candidate(candidates) {
        return (p, false);
    }
    (
        PathBuf::from(candidates.first().copied().unwrap_or("")),
        false,
    )
}

fn env_path_or_default_tracked<F: FnOnce() -> PathBuf>(key: &str, default_fn: F) -> (PathBuf, bool) {
    if let Ok(v) = std::env::var(key) {
        let t = v.trim();
        if !t.is_empty() {
            return (PathBuf::from(t), true);
        }
    }
    (default_fn(), false)
}

fn env_path(key: &str, default: &str) -> PathBuf {
    std::env::var(key)
        .ok()
        .filter(|s| !s.trim().is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(default))
}

#[allow(dead_code)]
#[derive(Clone, Debug, Default)]
pub struct BatteryLog {
    pub vbat_mv: i64,
    pub ibat_raw: i64,
    pub ibat_ma: i64,
    pub discharging: bool,
    pub ui_soc: i64,
    pub batt_soc: i64,
    pub batt_temp: i64,
    pub shell_temp: i64,
    pub wired_online: i64,
    pub charge_type: i64,
    pub wired_vbus_mv: i64,
    pub wired_ibus_ma: i64,
    pub led_on: bool,
    pub fv_mv: i64,
    pub fcc_ma: i64,
    pub wired_icl_ma: i64,
    pub mmi_chg: i64,
    pub batt_rm: i64,
    pub batt_fcc: i64,
    pub batt_soh: i64,
    pub adapter_id: String,
    pub has_batt_rm: bool,
}

#[derive(Clone, Debug, Default)]
pub struct ModulePids {
    pub svc_pid: u32,
    pub ctl_pid: u32,
    pub wait_pid: u32,
}

pub fn read_trimmed(path: &Path) -> Option<String> {
    let mut f = File::open(path).ok()?;
    let mut buf = String::new();
    f.read_to_string(&mut buf).ok()?;
    let line = buf.lines().next().unwrap_or("");
    Some(line.trim().to_string())
}

pub fn read_full(path: &Path) -> Option<String> {
    fs::read_to_string(path).ok()
}

pub fn read_num_val(path: &Path) -> i64 {
    read_trimmed(path)
        .and_then(|s| parse_u64_strict(&s))
        .map(|v| v as i64)
        .unwrap_or(0)
}

pub fn parse_u64_strict(s: &str) -> Option<u64> {
    let t = s.trim();
    if t.is_empty() || t.len() > 15 || !t.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    t.parse::<u64>().ok()
}

pub fn parse_i64_strict(s: &str) -> Option<i64> {
    let t = s.trim();
    if t.is_empty() {
        return None;
    }
    let digits = t.strip_prefix('-').unwrap_or(t);
    if digits.is_empty() || digits.len() > 15 || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    t.parse::<i64>().ok()
}

/// Monotonic milliseconds since boot (reads `/proc/uptime`, falls back to system time).
/// Never returns 0 (0 is reserved as unset sentinel).
pub fn now_ms() -> u64 {
    if let Some(s) = read_trimmed(Path::new("/proc/uptime")) {
        if let Some(tok) = s.split_whitespace().next() {
            let mut parts = tok.split('.');
            let secs = parts.next().and_then(|x| x.parse::<u64>().ok()).unwrap_or(0);
            let frac_raw = parts.next().unwrap_or("0");
            let frac_digits: String = frac_raw
                .chars()
                .take_while(|c| c.is_ascii_digit())
                .collect();
            let ms_part = match frac_digits.len() {
                0 => 0,
                1 => frac_digits.parse::<u64>().unwrap_or(0) * 100,
                2 => frac_digits.parse::<u64>().unwrap_or(0) * 10,
                _ => frac_digits[..3].parse::<u64>().unwrap_or(0),
            };
            let v = secs.saturating_mul(1000).saturating_add(ms_part);
            return if v == 0 { 1 } else { v };
        }
    }
    let v = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(1);
    if v == 0 {
        1
    } else {
        v
    }
}

pub fn epoch_secs() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

pub fn epoch_secs_f64() -> String {
    match SystemTime::now().duration_since(UNIX_EPOCH) {
        Ok(d) => format!("{}.{:09}", d.as_secs(), d.subsec_nanos()),
        Err(_) => "0.000000000".to_string(),
    }
}

/// Parse `date +%z` format (e.g. "+0800", "-0530", "+0000") into seconds east of UTC.
pub fn parse_tz_offset_hhmm(raw: &str) -> Option<i64> {
    let s = raw.trim();
    let bytes = s.as_bytes();
    if bytes.len() != 5 {
        return None;
    }
    let sign = match bytes[0] {
        b'+' => 1i64,
        b'-' => -1i64,
        _ => return None,
    };
    if !bytes[1..].iter().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let hh = s[1..3].parse::<i64>().ok()?;
    let mm = s[3..5].parse::<i64>().ok()?;
    if hh > 14 || mm >= 60 {
        return None;
    }
    Some(sign * (hh * 3600 + mm * 60))
}

#[cfg(target_os = "linux")]
#[repr(C)]
struct LibcTm {
    tm_sec: i32,
    tm_min: i32,
    tm_hour: i32,
    tm_mday: i32,
    tm_mon: i32,
    tm_year: i32,
    tm_wday: i32,
    tm_yday: i32,
    tm_isdst: i32,
    tm_gmtoff: isize,
    tm_zone: *const core::ffi::c_char,
}

#[cfg(target_os = "linux")]
extern "C" {
    fn localtime_r(timep: *const i64, result: *mut LibcTm) -> *mut LibcTm;
}

#[cfg(target_os = "linux")]
fn probe_libc_gmtoff(now_secs: i64) -> Option<i64> {
    let mut tm = LibcTm {
        tm_sec: 0,
        tm_min: 0,
        tm_hour: 0,
        tm_mday: 0,
        tm_mon: 0,
        tm_year: 0,
        tm_wday: 0,
        tm_yday: 0,
        tm_isdst: 0,
        tm_gmtoff: 0,
        tm_zone: core::ptr::null(),
    };
    let ptr = unsafe { localtime_r(&now_secs, &mut tm) };
    if ptr.is_null() {
        None
    } else {
        Some(tm.tm_gmtoff as i64)
    }
}

#[cfg(not(target_os = "linux"))]
fn probe_libc_gmtoff(_now_secs: i64) -> Option<i64> {
    None
}

/// Probe local timezone offset once. Returns `(offset_secs, lock_permanently)`.
/// Does NOT lock permanently when returning `0` without `TZ` or `/etc/localtime` so early-boot
/// Android services that run before `persist.sys.timezone` is ready can refresh after boot.
fn probe_local_tz_offset(now: i64) -> (i64, bool) {
    let has_tz_env = std::env::var("TZ")
        .ok()
        .map(|s| !s.trim().is_empty())
        .unwrap_or(false);
    let has_etc_localtime = Path::new("/etc/localtime").exists();
    if let Some(off) = probe_libc_gmtoff(now) {
        if off != 0 || has_tz_env || has_etc_localtime {
            return (off, true);
        }
    }
    // Android static musl fallback: query system `date +%z`
    if let Ok(out) = Command::new(find_cmd("date")).arg("+%z").output() {
        if out.status.success() {
            if let Some(off) = parse_tz_offset_hhmm(&String::from_utf8_lossy(&out.stdout)) {
                return (off, off != 0 || has_tz_env || has_etc_localtime);
            }
        }
    }
    (0, false)
}

/// Force an immediate timezone re-probe if an earlier boot probe returned unlocked UTC (`0`).
pub fn refresh_local_tz_offset() -> i64 {
    if !LOCAL_TZ_LOCKED.load(Ordering::Acquire) {
        LOCAL_TZ_OFFSET.store(TZ_UNSET, Ordering::Relaxed);
        LOCAL_TZ_LAST_PROBE_MS.store(0, Ordering::Release);
    }
    local_tz_offset_secs()
}

/// Detect local timezone offset in seconds east of UTC (cached per process).
/// On desktop Linux uses `localtime_r`; on Android static musl (no `/etc/localtime`)
/// falls back to `date +%z`. If early boot reads `0` without `TZ`/`/etc/localtime`,
/// allows re-probing after `boot_completed` or every 10 minutes (monotonic `now_ms()`)
/// instead of locking UTC forever or breaking on cold-boot RTC=1970 / wall-clock jumps.
pub fn local_tz_offset_secs() -> i64 {
    if let Ok(v) = std::env::var("CVCHG_TZ_OFFSET_SECS") {
        if let Some(n) = parse_i64_strict(&v) {
            if (-50400..=50400).contains(&n) {
                return n;
            }
        }
    }
    if LOCAL_TZ_LOCKED.load(Ordering::Acquire) {
        return LOCAL_TZ_OFFSET.load(Ordering::Relaxed);
    }
    let mono_ms = now_ms();
    let cached = LOCAL_TZ_OFFSET.load(Ordering::Relaxed);
    let last_probe = LOCAL_TZ_LAST_PROBE_MS.load(Ordering::Acquire);
    if cached != TZ_UNSET
        && last_probe != 0
        && mono_ms.saturating_sub(last_probe) < TZ_REPROBE_INTERVAL_MS
    {
        return cached;
    }
    let (off, lock) = probe_local_tz_offset(epoch_secs() as i64);
    LOCAL_TZ_OFFSET.store(off, Ordering::Relaxed);
    LOCAL_TZ_LAST_PROBE_MS.store(mono_ms, Ordering::Release);
    if lock {
        LOCAL_TZ_LOCKED.store(true, Ordering::Release);
    }
    off
}

pub fn unix_to_civil_with_offset(secs: u64, offset_secs: i64) -> (i64, u32, u32, u32, u32, u32) {
    let shifted = (secs as i64).saturating_add(offset_secs);
    let days = shifted.div_euclid(86400);
    let rem = shifted.rem_euclid(86400) as u32;
    let h = rem / 3600;
    let mi = (rem % 3600) / 60;
    let s = rem % 60;

    // Howard Hinnant civil-from-days algorithm
    let z = days + 719468;
    let era = if z >= 0 { z } else { z - 146096 } / 146097;
    let doe = (z - era * 146097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let mo = (if mp < 10 { mp + 3 } else { mp - 9 }) as u32;
    let y_adj = if mo <= 2 { y + 1 } else { y };
    (y_adj, mo, d, h, mi, s)
}

pub fn format_hms() -> String {
    let (_, _, _, h, m, s) = unix_to_civil_with_offset(epoch_secs(), local_tz_offset_secs());
    format!("{:02}:{:02}:{:02}", h, m, s)
}

pub fn format_ymd_hms() -> String {
    let (y, mo, d, h, mi, s) = unix_to_civil_with_offset(epoch_secs(), local_tz_offset_secs());
    format!("{:04}-{:02}-{:02} {:02}:{:02}:{:02}", y, mo, d, h, mi, s)
}

pub fn format_compact_ts() -> String {
    let (y, mo, d, h, mi, s) = unix_to_civil_with_offset(epoch_secs(), local_tz_offset_secs());
    format!("{:04}{:02}{:02}-{:02}{:02}{:02}", y, mo, d, h, mi, s)
}

pub fn chmod_mode(path: &Path, mode: u32) {
    if let Ok(meta) = fs::metadata(path) {
        let mut perm = meta.permissions();
        perm.set_mode(mode);
        let _ = fs::set_permissions(path, perm);
    }
}

pub fn write_atomic(dst: &Path, content: &str, mode: u32, sync: bool) -> std::io::Result<()> {
    if let Some(parent) = dst.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let pid = std::process::id();
    let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp = PathBuf::from(format!("{}.tmp.{}.{}", dst.display(), pid, seq));
    {
        let mut f = OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .open(&tmp)?;
        f.write_all(content.as_bytes())?;
        let _ = f.flush();
        if sync {
            let _ = f.sync_all();
        }
    }
    chmod_mode(&tmp, mode);
    if let Err(e) = fs::rename(&tmp, dst) {
        let _ = fs::remove_file(&tmp);
        return Err(e);
    }
    Ok(())
}

pub fn write_raw_line(path: &Path, val: &str) -> std::io::Result<()> {
    let mut f = OpenOptions::new().write(true).open(path)?;
    f.write_all(format!("{}\n", val).as_bytes())?;
    let _ = f.flush();
    Ok(())
}

pub fn read_proc_state_and_ppid(pid: u32) -> Option<(char, u32)> {
    let stat = read_trimmed(&Path::new("/proc").join(pid.to_string()).join("stat"))?;
    let rp = stat.rfind(')')?;
    let after = &stat[rp + 1..];
    let mut parts = after.split_whitespace();
    let st = parts.next()?.chars().next()?;
    let ppid = parts.next().and_then(|s| s.parse::<u32>().ok())?;
    Some((st, ppid))
}

pub fn pid_alive(pid: u32) -> bool {
    if pid <= 1 {
        return false;
    }
    if !Path::new(&format!("/proc/{}", pid)).exists() {
        return false;
    }
    match read_proc_state_and_ppid(pid) {
        Some((st, _)) => st != 'Z' && st != 'X',
        None => false,
    }
}

pub fn read_proc_argv(pid: u32) -> Option<Vec<String>> {
    let bytes = fs::read(format!("/proc/{}/cmdline", pid)).ok()?;
    let argv: Vec<String> = bytes
        .split(|&b| b == 0)
        .filter(|s| !s.is_empty())
        .map(|s| String::from_utf8_lossy(s).into_owned())
        .collect();
    if argv.is_empty() {
        None
    } else {
        Some(argv)
    }
}

pub fn classify_module_argv(mod_dir: &str, argv: &[String]) -> Option<&'static str> {
    if argv.is_empty() {
        return None;
    }
    let md = mod_dir.trim_end_matches('/');
    let bin_exact = if md.is_empty() {
        "/bin/cvchg".to_string()
    } else {
        format!("{}/bin/cvchg", md)
    };
    let arg0 = argv[0].trim();
    if arg0 == bin_exact || arg0.ends_with("/cvchg/bin/cvchg") {
        return match argv.get(1).map(|s| s.trim()) {
            Some("service") => Some("service"),
            Some("run") => Some("run"),
            Some("wait") => Some("wait"),
            _ => None,
        };
    }

    // Legacy / wrapper script fallback (skip `sh -c ...` command-string probes).
    if argv.get(1).map(|s| s.trim()) == Some("-c") {
        return None;
    }
    let svc_exact = if md.is_empty() {
        "/service.sh".to_string()
    } else {
        format!("{}/service.sh", md)
    };
    let legacy_ctl = if md.is_empty() {
        "/bin/cvchg.sh".to_string()
    } else {
        format!("{}/bin/cvchg.sh", md)
    };
    let legacy_cw = if md.is_empty() {
        "/bin/charger_wait".to_string()
    } else {
        format!("{}/bin/charger_wait", md)
    };

    if arg0 == legacy_cw || arg0 == "charger_wait" || arg0.ends_with("/cvchg/bin/charger_wait") {
        return Some("wait");
    }
    for a in argv {
        let s = a.trim();
        if s == svc_exact || s.ends_with("/cvchg/service.sh") {
            return Some("service");
        }
        if s == legacy_ctl || s.ends_with("/cvchg/bin/cvchg.sh") {
            return Some("run");
        }
        if s == legacy_cw || s.ends_with("/cvchg/bin/charger_wait") {
            return Some("wait");
        }
    }
    None
}

pub fn is_valid_cell_vbat_mv(vbat_mv: i64) -> bool {
    (2500..=5200).contains(&vbat_mv)
}

#[cfg(target_os = "linux")]
extern "C" {
    fn kill(pid: i32, sig: i32) -> i32;
}

#[cfg(target_os = "linux")]
pub fn send_signal(pid: u32, sig: i32) -> bool {
    if pid <= 1 || pid > i32::MAX as u32 {
        return false;
    }
    unsafe { kill(pid as i32, sig) == 0 }
}

#[cfg(not(target_os = "linux"))]
pub fn send_signal(_pid: u32, _sig: i32) -> bool {
    false
}

/// Acquire a directory-based lock with stale-PID reclaim and RAII Drop release.
pub struct DirLock {
    dir: PathBuf,
    pid: u32,
    acquired: bool,
}

impl DirLock {
    pub fn acquire(dir: PathBuf, max_tries: usize) -> Option<Self> {
        let my_pid = std::process::id();
        if let Some(parent) = dir.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let pid_file = dir.join("pid");
        for i in 0..max_tries {
            if fs::create_dir(&dir).is_ok() {
                let _ = fs::write(&pid_file, format!("{}\n", my_pid));
                return Some(Self {
                    dir,
                    pid: my_pid,
                    acquired: true,
                });
            }
            if i >= 3 {
                let lp = read_trimmed(&pid_file).unwrap_or_default();
                let stale = if !lp.is_empty() {
                    match lp.parse::<u32>() {
                        Ok(p) => !pid_alive(p),
                        Err(_) => true,
                    }
                } else {
                    i >= 15
                };
                if stale {
                    let stale_dir = PathBuf::from(format!("{}.stale.{}", dir.display(), my_pid));
                    if fs::rename(&dir, &stale_dir).is_ok() {
                        let _ = fs::remove_dir_all(&stale_dir);
                        continue;
                    }
                }
            }
            thread::sleep(Duration::from_millis(100));
        }
        None
    }

    pub fn release(&mut self) {
        if !self.acquired {
            return;
        }
        self.acquired = false;
        let pid_file = self.dir.join("pid");
        if read_trimmed(&pid_file).as_deref() == Some(&self.pid.to_string()) {
            let _ = fs::remove_dir_all(&self.dir);
        }
    }
}

impl Drop for DirLock {
    fn drop(&mut self) {
        self.release();
    }
}

/// Normalize kernel bool sysfs readback ("Y"/"y"/"1" -> true, else false).
pub fn parse_kernel_bool(s: &str) -> bool {
    matches!(s.trim(), "Y" | "y" | "1")
}

/// Set a procfs/sysfs node by temporarily chmod 0644, writing, chmod 0444, verifying readback.
pub fn vset(env: &SysEnv, path: &Path, val: &str) -> bool {
    if env.dry_run {
        return true;
    }
    if !path.exists() {
        return false;
    }
    chmod_mode(path, 0o644);
    if write_raw_line(path, val).is_err() {
        chmod_mode(path, 0o444);
        return false;
    }
    chmod_mode(path, 0o444);
    read_trimmed(path).as_deref() == Some(val)
}

/// Idempotent disable/force_buck votable writer (caller MUST already hold conf_lock_dir).
/// Skips kernel write if current (force_active, force_val) already matches desired state
/// to prevent oplus votable callback storms (v1.24.5 fix).
pub fn set_disable_node_unlocked(env: &SysEnv, node: &str, val: u8) -> bool {
    if env.dry_run {
        return true;
    }
    let fa_path = env.vot_dir.join(node).join("force_active");
    let fv_path = env.vot_dir.join(node).join("force_val");
    if !fa_path.exists() || !fv_path.exists() {
        return false;
    }
    let expect_act = if val == 1 { "1" } else { "0" };
    let val_str = if val == 1 { "1" } else { "0" };

    let cur_act = read_trimmed(&fa_path).unwrap_or_default();
    let cur_val = read_trimmed(&fv_path).unwrap_or_default();
    if cur_act == expect_act && cur_val == val_str {
        return true;
    }
    chmod_mode(&fa_path, 0o644);
    chmod_mode(&fv_path, 0o644);
    if expect_act == "1" {
        if cur_act != "0" {
            let _ = write_raw_line(&fa_path, "0");
        }
        let _ = write_raw_line(&fv_path, val_str);
        let _ = write_raw_line(&fa_path, "1");
    } else {
        let _ = write_raw_line(&fa_path, "0");
        let _ = write_raw_line(&fv_path, val_str);
    }
    chmod_mode(&fa_path, 0o444);
    chmod_mode(&fv_path, 0o444);
    let ok_v = read_trimmed(&fv_path).as_deref() == Some(val_str);
    let ok_a = read_trimmed(&fa_path).as_deref() == Some(expect_act);
    ok_v && ok_a
}

pub fn set_disable_node(env: &SysEnv, node: &str, val: u8) -> bool {
    if env.dry_run {
        return true;
    }
    let _lock = match DirLock::acquire(env.conf_lock_dir(), 40) {
        Some(l) => l,
        None => return false,
    };
    set_disable_node_unlocked(env, node, val)
}

pub fn sync_plc_force_buck_unlocked(env: &SysEnv, enable: bool) -> bool {
    if env.dry_run {
        return true;
    }
    let fa = env.vot_dir.join("PLC_FORCE_BUCK/force_active");
    let fv = env.vot_dir.join("PLC_FORCE_BUCK/force_val");
    if !fa.exists() || !fv.exists() {
        return true;
    }
    set_disable_node_unlocked(env, "PLC_FORCE_BUCK", if enable { 1 } else { 0 })
}

pub fn sync_plc_force_buck(env: &SysEnv, enable: bool) -> bool {
    if env.dry_run {
        return true;
    }
    let _lock = match DirLock::acquire(env.conf_lock_dir(), 40) {
        Some(l) => l,
        None => return false,
    };
    sync_plc_force_buck_unlocked(env, enable)
}

pub fn plc_force_buck_active(env: &SysEnv) -> bool {
    let fa = env.vot_dir.join("PLC_FORCE_BUCK/force_active");
    let fv = env.vot_dir.join("PLC_FORCE_BUCK/force_val");
    read_trimmed(&fa).as_deref() == Some("1") && read_trimmed(&fv).as_deref() == Some("1")
}

pub fn mmi_restore(env: &SysEnv) -> bool {
    if env.dry_run {
        return true;
    }
    if !env.mmi_file.exists() {
        return false;
    }
    if read_trimmed(&env.mmi_file).as_deref() == Some("1") {
        chmod_mode(&env.mmi_file, 0o644);
        return true;
    }
    let ok = vset(env, &env.mmi_file, "1");
    chmod_mode(&env.mmi_file, 0o644);
    ok
}

fn clear_votable_nodes_unlocked(env: &SysEnv, nodes: &[&str], keep_chg_disable: bool) {
    for &v in nodes {
        if keep_chg_disable && v == "CHG_DISABLE" {
            continue;
        }
        let fa_path = env.vot_dir.join(v).join("force_active");
        let fv_path = env.vot_dir.join(v).join("force_val");
        if fa_path.exists() || fv_path.exists() {
            let cur_a = read_trimmed(&fa_path).unwrap_or_default();
            let cur_v = read_trimmed(&fv_path).unwrap_or_default();
            if cur_a == "0" && cur_v == "0" {
                continue;
            }
            chmod_mode(&fa_path, 0o644);
            chmod_mode(&fv_path, 0o644);
            if cur_a != "0" {
                let _ = write_raw_line(&fa_path, "0");
            }
            if cur_v != "0" {
                let _ = write_raw_line(&fv_path, "0");
            }
            chmod_mode(&fa_path, 0o444);
            chmod_mode(&fv_path, 0o444);
        }
    }
}

/// Clear only control-plane + stock handover votables while leaving `PROTO_DISABLE_NODES` intact.
/// Used for routine releases (`PROTO_LOST`, `BUS_DROP`, `PLC_BYPASS`, `DONE_FULL`, pre-start cleanup)
/// to eliminate `1 -> 0 -> 1` protocol-disable glitches.
pub fn clear_control_forces(env: &SysEnv, keep_chg_disable: bool) {
    if env.dry_run {
        return;
    }
    let _lock = DirLock::acquire(env.conf_lock_dir(), 40);
    clear_votable_nodes_unlocked(env, CONTROL_VOT_NODES, keep_chg_disable);
    clear_votable_nodes_unlocked(env, STOCK_HANDOVER_NODES, keep_chg_disable);
    drop(_lock);
    let _ = mmi_restore(env);
}

/// Full force release including `PROTO_DISABLE_NODES` (`UFCS_DISABLE`, `VOOC_DISABLE`, `PPS_DISABLE`).
/// Reserved for high-temp handover, `stop_and_clear`, `clear_forces`, `post-fs-data`, `uninstall`,
/// and abnormal exit / failsafe teardown.
pub fn clear_all_forces(env: &SysEnv, keep_chg_disable: bool) {
    if env.dry_run {
        return;
    }
    let _lock = DirLock::acquire(env.conf_lock_dir(), 40);
    clear_votable_nodes_unlocked(env, CONTROL_VOT_NODES, keep_chg_disable);
    clear_votable_nodes_unlocked(env, PROTO_DISABLE_NODES, keep_chg_disable);
    clear_votable_nodes_unlocked(env, STOCK_HANDOVER_NODES, keep_chg_disable);
    drop(_lock);
    let _ = mmi_restore(env);
}

/// Idempotently sync `PROTO_DISABLE_NODES` (caller holds `conf_lock_dir`), respecting `PlatformCaps`:
/// missing `*_DISABLE` nodes (`ProtoDisableMode::StockOnlySkip`) are gracefully skipped without error.
pub fn sync_protocol_disables_with_caps_unlocked(
    env: &SysEnv,
    caps: &PlatformCaps,
    ufcs: u8,
    vooc: u8,
    pps: u8,
) -> bool {
    if env.dry_run {
        return true;
    }
    let mut ok = true;
    for &(node, en) in &[
        ("UFCS_DISABLE", ufcs),
        ("VOOC_DISABLE", vooc),
        ("PPS_DISABLE", pps),
    ] {
        if caps.disable_mode_for(node) == ProtoDisableMode::StockOnlySkip {
            continue;
        }
        let dis = if en == 0 { 1 } else { 0 };
        if !set_disable_node_unlocked(env, node, dis) {
            ok = false;
        }
    }
    ok
}

pub fn sync_protocol_disables_unlocked(env: &SysEnv, ufcs: u8, vooc: u8, pps: u8) -> bool {
    if env.dry_run {
        return true;
    }
    let caps = PlatformCaps::probe_votables(env);
    sync_protocol_disables_with_caps_unlocked(env, &caps, ufcs, vooc, pps)
}

pub fn sync_protocol_disables(env: &SysEnv, ufcs: u8, vooc: u8, pps: u8) -> bool {
    if env.dry_run {
        return true;
    }
    let _lock = match DirLock::acquire(env.conf_lock_dir(), 40) {
        Some(l) => l,
        None => return false,
    };
    sync_protocol_disables_unlocked(env, ufcs, vooc, pps)
}

pub fn cvchg_loaded(env: &SysEnv) -> bool {
    read_full(&env.proc_modules)
        .map(|s| s.lines().any(|l| l.starts_with("cvchg ")))
        .unwrap_or(false)
}

pub fn loaded_ko_abi(env: &SysEnv) -> Option<i64> {
    read_trimmed(&env.cvchg_param_dir.join("ko_abi")).and_then(|s| parse_i64_strict(&s))
}

pub fn cv_set(env: &SysEnv, param: &str, want: &str) -> bool {
    if env.dry_run {
        return true;
    }
    let p = env.cvchg_param_dir.join(param);
    if !p.exists() {
        return false;
    }
    if write_raw_line(&p, want).is_err() {
        return false;
    }
    if let Some(raw) = read_trimmed(&p) {
        let got = match raw.as_str() {
            "Y" | "y" => "1",
            "N" | "n" => "0",
            other => other,
        };
        return got == want;
    }
    true
}

pub fn clear_kernel_hooks_opts(env: &SysEnv, keep_svooc_init: bool) {
    if env.dry_run {
        return;
    }
    for param in &[
        "full_hook",
        "ladder_hook",
        "warm_hook",
        "pdo_hook",
        "svooc_ibus_ma",
        "svooc_init_cap_ma",
        "svooc_full_hook",
        "svooc_warm_hook",
    ] {
        if keep_svooc_init && *param == "svooc_init_cap_ma" {
            continue;
        }
        let p = env.cvchg_param_dir.join(param);
        if p.exists() {
            let _ = write_raw_line(&p, "0");
        }
    }
}

pub fn clear_kernel_hooks(env: &SysEnv) {
    clear_kernel_hooks_opts(env, false);
}

/// Find `shell_back` thermal zone using cached path first (verified via `type` & `emul_temp`),
/// falling back to full `/sys/class/thermal` scan only on cache miss or invalidation.
pub fn find_shell_back_tz(env: &SysEnv) -> Option<PathBuf> {
    let cache = env.shell_back_cache_file();
    if let Some(cached) = read_trimmed(&cache) {
        if !cached.is_empty() {
            let p = PathBuf::from(&cached);
            if p.starts_with(&env.thermal_root)
                && p.is_dir()
                && read_trimmed(&p.join("type")).as_deref() == Some("shell_back")
                && p.join("emul_temp").exists()
            {
                return Some(p);
            }
        }
    }
    let entries = fs::read_dir(&env.thermal_root).ok()?;
    for entry in entries.flatten() {
        let path = entry.path();
        let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
        if !name.starts_with("thermal_zone") || !path.is_dir() {
            continue;
        }
        if read_trimmed(&path.join("type")).as_deref() == Some("shell_back")
            && path.join("emul_temp").exists()
        {
            let _ = write_atomic(&cache, &format!("{}\n", path.display()), 0o644, false);
            return Some(path);
        }
    }
    None
}

pub fn shell_temp_inject_set(env: &SysEnv, val01: i64) -> Option<PathBuf> {
    if env.dry_run {
        return Some(PathBuf::from("dry_run"));
    }
    if !(350..=450).contains(&val01) {
        return None;
    }
    let tz = find_shell_back_tz(env)?;
    let mc = val01 * 100;
    let mc_s = mc.to_string();
    write_raw_line(&tz.join("emul_temp"), &mc_s).ok()?;
    if read_trimmed(&tz.join("temp")).as_deref() != Some(mc_s.as_str()) {
        return None;
    }
    let marker = env.shell_inject_file();
    if let Some(p) = marker.parent() {
        let _ = fs::create_dir_all(p);
    }
    let _ = fs::write(&marker, format!("{}\n", val01));
    Some(tz)
}

pub fn shell_temp_inject_clear(env: &SysEnv) {
    if env.dry_run {
        return;
    }
    if let Some(tz) = find_shell_back_tz(env) {
        let _ = write_raw_line(&tz.join("emul_temp"), "0");
    }
    let _ = fs::remove_file(env.shell_inject_file());
    let _ = fs::remove_file(env.mod_dir.join("logs/.shell_inject"));
}

pub fn shell_temp_inject_active(env: &SysEnv) -> bool {
    let marker = env.shell_inject_file();
    let mval = match read_trimmed(&marker).and_then(|s| parse_u64_strict(&s)) {
        Some(v) => v as i64,
        None => return false,
    };
    if let Some(tz) = find_shell_back_tz(env) {
        let expect = (mval * 100).to_string();
        return read_trimmed(&tz.join("temp")).as_deref() == Some(expect.as_str());
    }
    false
}

/// Read ColorOS bypass charging (PLC) status ("status=<N>" -> Some("<N>")).
/// Kernel enum: 0=not_support 1=not_allow 2=disable 3=enable 4=wait 5=timeout 6=unknown.
pub fn read_plc_status(env: &SysEnv) -> Option<String> {
    let raw = read_trimmed(&env.plc_file)?;
    let v = raw.strip_prefix("status=").unwrap_or(&raw).trim();
    if parse_u64_strict(v).is_some() {
        Some(v.to_string())
    } else {
        None
    }
}

/// Returns (is_bypass_active, status_string).
pub fn plc_bypass_status(env: &SysEnv) -> (bool, String) {
    if let Some(st) = read_plc_status(env) {
        let active = st == "3" || st == "4";
        return (active, st);
    }
    let st_file = env.vot_dir.join("WIRED_CHARGING_DISABLE/status");
    if let Some(content) = read_full(&st_file) {
        for line in content.lines() {
            if line.contains("PLC_VOTER") && line.contains("en=1") {
                return (true, "voter".to_string());
            }
        }
    }
    (false, String::new())
}

/// Parsed line from `/proc/oplus-votable/<VOTABLE>/status`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VotableStatusLine<'a> {
    Empty,
    Summary,
    Vote {
        client: &'a str,
        enabled: bool,
        val: i64,
    },
    Malformed,
}

/// Parse one line from an Oplus votable `status` file.
/// Supports both real kernel format (`<VOT>: <CLIENT>:\t\t\ten=<0|1> v=<int>`)
/// and comma-separated test stub format (`<VOT>: <CLIENT>: en=1, v=9100`),
/// while explicitly skipping summary lines (`<VOT>: effective=...`).
pub fn parse_votable_status_line(raw: &str) -> VotableStatusLine<'_> {
    let line = raw.trim();
    if line.is_empty() {
        return VotableStatusLine::Empty;
    }
    let Some((_, after_vot)) = line.split_once(':') else {
        return VotableStatusLine::Malformed;
    };
    let rest = after_vot.trim();
    if rest.starts_with("effective=") {
        return VotableStatusLine::Summary;
    }
    let Some((client_raw, body)) = rest.split_once(':') else {
        return VotableStatusLine::Malformed;
    };
    let client = client_raw.trim();
    if client.is_empty() {
        return VotableStatusLine::Malformed;
    }

    let mut enabled: Option<bool> = None;
    let mut val: Option<i64> = None;
    for tok in body.split(|c: char| c.is_ascii_whitespace() || c == ',') {
        if tok.is_empty() {
            continue;
        }
        if let Some(en_s) = tok.strip_prefix("en=") {
            match en_s {
                "0" => enabled = Some(false),
                "1" => enabled = Some(true),
                _ => return VotableStatusLine::Malformed,
            }
        } else if let Some(v_s) = tok.strip_prefix("v=") {
            match parse_i64_strict(v_s) {
                Some(v) => val = Some(v),
                None => return VotableStatusLine::Malformed,
            }
        }
    }

    match (enabled, val) {
        (Some(en), Some(v)) => VotableStatusLine::Vote {
            client,
            enabled: en,
            val: v,
        },
        _ => VotableStatusLine::Malformed,
    }
}

pub fn read_adapter_imax(env: &SysEnv) -> i64 {
    read_votable_client_val(env, "UFCS_CURR", "ADAPTER_IMAX_VOTER")
}

/// Read an enabled positive voter value (`en=1 v>0`) for a specific client under `<vot_dir>/<node>/status`.
pub fn read_votable_client_val(env: &SysEnv, node: &str, target_client: &str) -> i64 {
    let path = env.vot_dir.join(node).join("status");
    let content = match read_full(&path) {
        Some(c) => c,
        None => return 0,
    };
    for line in content.lines() {
        if let VotableStatusLine::Vote {
            client,
            enabled,
            val,
        } = parse_votable_status_line(line)
        {
            if client == target_client {
                return if enabled && val > 0 { val } else { 0 };
            }
        }
    }
    0
}

/// Read runtime stock hardware UFCS max current from `UFCS_CURR/status` (`MAX_VOTER`, 11V bus mA).
pub fn read_ufcs_hw_max_ma(env: &SysEnv) -> i64 {
    read_votable_client_val(env, "UFCS_CURR", "MAX_VOTER")
}

/// Read runtime device rated max charging power in Watts from `oplus_chg/common/device_power` (mW -> W).
pub fn read_device_power_w(env: &SysEnv) -> i64 {
    if let Some(common_dir) = env.adp_file.parent() {
        let p = common_dir.join("device_power");
        let mw = read_num_val(&p);
        if (15_000..=300_000).contains(&mw) {
            return (mw + 500) / 1000;
        }
    }
    0
}

pub fn read_battery_log(env: &SysEnv) -> Option<BatteryLog> {
    let head = read_full(&env.head_file)?;
    let content = read_full(&env.content_file)?;
    let head_line = head.lines().find(|l| !l.trim().is_empty())?;
    let data_line = content.lines().find(|l| !l.trim().is_empty())?;

    let mut cols: HashMap<&str, usize> = HashMap::new();
    for (idx, name) in head_line.split(',').enumerate() {
        let k = name.trim();
        if !k.is_empty() {
            cols.insert(k, idx);
        }
    }
    let vals: Vec<&str> = data_line.split(',').map(|s| s.trim()).collect();
    let get = |name: &str| -> &str {
        cols.get(name)
            .and_then(|&i| vals.get(i))
            .copied()
            .unwrap_or("")
    };

    let vbat_mv = parse_i64_strict(get("vbat_mv"))?;
    let ibat_raw = parse_i64_strict(get("ibat_ma"))?;
    let ui_soc = parse_i64_strict(get("ui_soc"))?;
    let batt_soc = parse_i64_strict(get("batt_soc")).unwrap_or(ui_soc);
    let batt_temp = parse_i64_strict(get("batt_temp"))?;
    let shell_temp = parse_i64_strict(get("shell_temp")).unwrap_or(batt_temp);
    let wired_online = parse_i64_strict(get("wired_online"))?;
    let charge_type = parse_i64_strict(get("charge_type"))?;
    let wired_vbus_mv = parse_i64_strict(get("wired_vbus_mv"))?;

    // OPLUS battery_log polarity: ibat_ma < 0 means charging, > 50 means net discharging.
    let (ibat_ma, discharging) = if ibat_raw < 0 {
        (-ibat_raw, false)
    } else if ibat_raw > 50 {
        (0, true)
    } else {
        (0, false)
    };

    let rm_str = get("batt_rm");
    let (batt_rm, has_batt_rm) = match parse_i64_strict(rm_str) {
        Some(v) if v >= 0 => (v, true),
        _ => (0, false),
    };

    Some(BatteryLog {
        vbat_mv,
        ibat_raw,
        ibat_ma,
        discharging,
        ui_soc,
        batt_soc,
        batt_temp,
        shell_temp,
        wired_online,
        charge_type,
        wired_vbus_mv,
        wired_ibus_ma: parse_i64_strict(get("wired_ibus_ma")).unwrap_or(0),
        led_on: parse_i64_strict(get("led_on")).unwrap_or(0) != 0,
        fv_mv: parse_i64_strict(get("fv_mv")).unwrap_or(0),
        fcc_ma: parse_i64_strict(get("fcc_ma")).unwrap_or(0),
        wired_icl_ma: parse_i64_strict(get("wired_icl_ma")).unwrap_or(0),
        mmi_chg: parse_i64_strict(get("mmi_chg")).unwrap_or(1),
        batt_rm,
        batt_fcc: parse_i64_strict(get("batt_fcc")).unwrap_or(0),
        batt_soh: parse_i64_strict(get("batt_soh")).unwrap_or(0),
        adapter_id: get("adapter_id").to_string(),
        has_batt_rm,
    })
}

pub fn ht_hold_set(env: &SysEnv) {
    let p = env.ht_hold_file();
    if let Some(parent) = p.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let _ = fs::write(&p, b"");
}

pub fn ht_hold_clear(env: &SysEnv) {
    let _ = fs::remove_file(env.ht_hold_file());
}

pub fn ht_hold_exists(env: &SysEnv) -> bool {
    env.ht_hold_file().is_file()
}

pub fn ht_hold_is_active(env: &SysEnv, temp: Option<i64>, max_t: i64, res_t: i64) -> bool {
    let t = temp.or_else(|| read_battery_log(env).map(|b| b.batt_temp));
    if let Some(tv) = t {
        if tv >= max_t {
            return true;
        }
        if ht_hold_exists(env) && tv > res_t {
            return true;
        }
        return false;
    }
    ht_hold_exists(env)
}

/// Cached device model lookup (avoids forking `getprop` on every 2.5s WebUI poll).
/// Returns `"UNKNOWN"` on lookup failure and NEVER writes a dirty fallback into `.device_model`.
pub fn get_device_model(env: &SysEnv) -> String {
    if let Ok(m) = std::env::var("CVCHG_DEVICE_MODEL") {
        let t = m.trim();
        if !t.is_empty() {
            return t.to_string();
        }
    }
    let cache = env.device_model_cache_file();
    if let Some(cached) = read_trimmed(&cache) {
        if !cached.is_empty() && cached.len() <= 64 && !cached.eq_ignore_ascii_case("UNKNOWN") {
            return cached;
        }
    }
    if let Ok(out) = Command::new(find_cmd("getprop"))
        .arg("ro.product.model")
        .output()
    {
        if out.status.success() {
            let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
            if !s.is_empty() && s.len() <= 64 && !s.eq_ignore_ascii_case("UNKNOWN") {
                let _ = write_atomic(&cache, &format!("{}\n", s), 0o644, false);
                return s;
            }
        }
    }
    "UNKNOWN".to_string()
}

fn check_pid_file_role(pid_file: &Path, mod_dir: &str, expected_role: &str, my_pid: u32) -> u32 {
    let Some(s) = read_trimmed(pid_file) else {
        return 0;
    };
    let Ok(pid) = s.parse::<u32>() else {
        return 0;
    };
    if pid == my_pid || !pid_alive(pid) {
        return 0;
    }
    let Some(argv) = read_proc_argv(pid) else {
        return 0;
    };
    if classify_module_argv(mod_dir, &argv) == Some(expected_role) {
        pid
    } else {
        0
    }
}

/// Fast O(1) PID probe using lock/pid files first; falls back to full `/proc` scan only when
/// daemon/worker PIDs cannot be confirmed via pid files (e.g. legacy shell processes or stopped state).
pub fn find_module_pids_fast(env: &SysEnv) -> ModulePids {
    let md = env.mod_dir.to_string_lossy();
    let my_pid = std::process::id();
    let svc_pid = check_pid_file_role(&env.service_lock_dir().join("pid"), &md, "service", my_pid);
    let ctl_pid = check_pid_file_role(&env.cvchg_lock_dir().join("pid"), &md, "run", my_pid);
    let wait_pid = check_pid_file_role(&env.wait_pid_file(), &md, "wait", my_pid);

    if svc_pid != 0 && (ctl_pid != 0 || wait_pid != 0) {
        return ModulePids {
            svc_pid,
            ctl_pid,
            wait_pid,
        };
    }
    find_module_pids(env)
}

pub fn find_module_pids(env: &SysEnv) -> ModulePids {
    let mut res = ModulePids::default();
    let md = env.mod_dir.to_string_lossy();
    let my_pid = std::process::id();

    let entries = match fs::read_dir("/proc") {
        Ok(e) => e,
        Err(_) => return res,
    };
    let mut pids: Vec<u32> = entries
        .flatten()
        .filter_map(|e| e.file_name().to_str()?.parse::<u32>().ok())
        .collect();
    pids.sort_unstable();

    for pid in pids {
        if pid == my_pid || !pid_alive(pid) {
            continue;
        }
        let argv = match read_proc_argv(pid) {
            Some(a) => a,
            None => continue,
        };
        match classify_module_argv(&md, &argv) {
            Some("service") if res.svc_pid == 0 => res.svc_pid = pid,
            Some("run") if res.ctl_pid == 0 => res.ctl_pid = pid,
            Some("wait") if res.wait_pid == 0 => res.wait_pid = pid,
            _ => {}
        }
    }
    res
}

pub fn has_other_service_in_tree(
    my_pid: u32,
    candidates: &[u32],
    ppid_map: &HashMap<u32, u32>,
) -> bool {
    let mut ancestors: HashSet<u32> = HashSet::new();
    let mut cur_anc = my_pid;
    for _ in 0..16 {
        ancestors.insert(cur_anc);
        if cur_anc <= 1 {
            break;
        }
        match ppid_map.get(&cur_anc) {
            Some(&p) if p > 0 && p != cur_anc => cur_anc = p,
            _ => break,
        }
    }

    for &cand in candidates {
        if ancestors.contains(&cand) {
            continue;
        }
        let mut cur = cand;
        let mut is_desc = false;
        for _ in 0..16 {
            if cur == my_pid {
                is_desc = true;
                break;
            }
            if cur <= 1 {
                break;
            }
            match ppid_map.get(&cur) {
                Some(&p) if p > 0 && p != cur => cur = p,
                _ => break,
            }
        }
        if !is_desc {
            return true;
        }
    }
    false
}

/// Check if another live instance of the service (excluding self, ancestors, and descendants) exists.
pub fn other_service_running(env: &SysEnv) -> bool {
    let md = env.mod_dir.to_string_lossy();
    let my_pid = std::process::id();

    let mut ppid_map: HashMap<u32, u32> = HashMap::new();
    let mut candidates: Vec<u32> = Vec::new();

    if let Ok(entries) = fs::read_dir("/proc") {
        for entry in entries.flatten() {
            let pid = match entry.file_name().to_str().and_then(|s| s.parse::<u32>().ok()) {
                Some(p) => p,
                None => continue,
            };
            let Some((st, pp)) = read_proc_state_and_ppid(pid) else {
                continue;
            };
            ppid_map.insert(pid, pp);
            if pid == my_pid || st == 'Z' || st == 'X' {
                continue;
            }
            if let Some(argv) = read_proc_argv(pid) {
                if classify_module_argv(&md, &argv) == Some("service") {
                    candidates.push(pid);
                }
            }
        }
    }

    has_other_service_in_tree(my_pid, &candidates, &ppid_map)
}

pub fn kill_module_procs(env: &SysEnv, include_service: bool) {
    let md = env.mod_dir.to_string_lossy();
    let my_pid = std::process::id();

    for &sig in &[15i32, 9i32] {
        let mut ppid_map: HashMap<u32, u32> = HashMap::new();
        let mut raw_pids: Vec<(u32, &'static str)> = Vec::new();
        if let Ok(entries) = fs::read_dir("/proc") {
            for entry in entries.flatten() {
                let pid = match entry.file_name().to_str().and_then(|s| s.parse::<u32>().ok()) {
                    Some(p) if p > 1 => p,
                    _ => continue,
                };
                if let Some((st, pp)) = read_proc_state_and_ppid(pid) {
                    ppid_map.insert(pid, pp);
                    if pid == my_pid || st == 'Z' || st == 'X' {
                        continue;
                    }
                } else {
                    continue;
                }
                if let Some(argv) = read_proc_argv(pid) {
                    if let Some(role) = classify_module_argv(&md, &argv) {
                        if role == "run" || role == "wait" || (include_service && role == "service")
                        {
                            raw_pids.push((pid, role));
                        }
                    }
                }
            }
        }

        let mut ancestors: HashSet<u32> = HashSet::new();
        let mut cur = my_pid;
        for _ in 0..16 {
            ancestors.insert(cur);
            if cur <= 1 {
                break;
            }
            match ppid_map.get(&cur) {
                Some(&p) if p > 0 && p != cur => cur = p,
                _ => break,
            }
        }

        let targets: Vec<u32> = raw_pids
            .into_iter()
            .filter(|(p, _)| !ancestors.contains(p))
            .map(|(p, _)| p)
            .collect();
        if targets.is_empty() {
            return;
        }
        for p in targets {
            let _ = send_signal(p, sig);
        }
        if sig == 9 {
            break;
        }
        for _ in 0..15 {
            let pids = find_module_pids(env);
            let done = if include_service {
                (pids.svc_pid == 0 || ancestors.contains(&pids.svc_pid))
                    && pids.ctl_pid == 0
                    && pids.wait_pid == 0
            } else {
                pids.ctl_pid == 0 && pids.wait_pid == 0
            };
            if done {
                return;
            }
            thread::sleep(Duration::from_millis(200));
        }
    }
}
