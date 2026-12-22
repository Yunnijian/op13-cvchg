// SPDX-License-Identifier: GPL-2.0-only
// Multi-device hardware abstraction: SoC vendor, 1S/2S topology, factory FV guardrail,
// GKI KMI routing, calibrated device profile registry & read-only `cvchg recon` diagnostic tool.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::Command;

use crate::power::cap_from_power;
use crate::sys::{
    cvchg_loaded, find_cmd, find_shell_back_tz, get_device_model, parse_i64_strict,
    read_battery_log, read_device_power_w, read_full, read_trimmed, read_ufcs_hw_max_ma,
    write_atomic, SysEnv, SVOOC_CAP_MAX_LIMIT, VOT_NODES,
};
use crate::units::{BusMa, CellMv, CellSeries, Temp01C};

/// Unified safe temperature ceiling across all devices & protocols (UFCS / PPS / AP-SVOOC / ADSP-SVOOC):
/// `495` = 49.5°C — stays below 50.0°C stock `OVER_HIGH` (MT6993 & SVOOC `vooc_high_temp`) and keeps
/// `35.0°C` shell_back injection strictly inside the kernel `|ΔT| <= 14.9°C` check (`49.5 - 35.0 = 14.5`).
pub const MAX_SAFE_TEMP_01C: i64 = 495;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SocVendor {
    Qcom,
    Mtk,
    Unknown,
}

impl SocVendor {
    pub fn as_str(self) -> &'static str {
        match self {
            SocVendor::Qcom => "qcom",
            SocVendor::Mtk => "mtk",
            SocVendor::Unknown => "unknown",
        }
    }

    pub fn from_str_loose(s: &str) -> Self {
        let low = s.trim().to_ascii_lowercase();
        if low.is_empty() {
            return SocVendor::Unknown;
        }
        if low == "mtk"
            || low.starts_with("mt6")
            || low.starts_with("mt8")
            || low.contains("mediatek")
            || low.contains("dimensity")
        {
            return SocVendor::Mtk;
        }
        if low == "qcom"
            || low.starts_with("sm")
            || low.starts_with("sdm")
            || low.starts_with("qcs")
            || low.contains("qualcomm")
            || matches!(
                low.as_str(),
                "lahaina"
                    | "taro"
                    | "waipio"
                    | "kalama"
                    | "pineapple"
                    | "sun"
                    | "canoe"
                    | "volcano"
                    | "cliffs"
                    | "crow"
                    | "niobe"
                    | "tuna"
                    | "kera"
            )
        {
            return SocVendor::Qcom;
        }
        SocVendor::Unknown
    }
}

/// Degradation contract when a protocol's `*_DISABLE` votable node is absent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProtoDisableMode {
    /// `*_DISABLE` votable exists: module can toggle protocol disable state.
    Controllable,
    /// `*_DISABLE` votable is missing: protocol follows stock kernel only; disable writes are skipped.
    StockOnlySkip,
}

/// Runtime-probed hardware/sysfs capabilities (single source of truth for platform gates & optional nodes).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PlatformCaps {
    pub has_ufcs_curr: bool,
    pub has_pps_curr: bool,
    pub has_vooc_curr: bool,
    pub has_ap_voocphy: bool,
    /// True when DT explicitly reports `oplus,voocphy_support == 1` (Qualcomm ADSP); blocks runtime fallback.
    pub ap_voocphy_known_adsp: bool,
    pub has_ufcs_disable: bool,
    pub has_vooc_disable: bool,
    pub has_pps_disable: bool,
    pub has_fv_max: bool,
    pub has_cool_down: bool,
    pub has_gauge_update: bool,
    pub has_chg_disable: bool,
    pub has_plc_force_buck: bool,
    pub has_shell_back_tz: bool,
}

impl PlatformCaps {
    /// Fast votable-only capability probe (avoids `/sys/class/thermal` scans on hot HAL paths).
    pub fn probe_votables(env: &SysEnv) -> Self {
        let vot_exists = |name: &str| env.vot_dir.join(name).is_dir();
        Self {
            has_ufcs_curr: vot_exists("UFCS_CURR"),
            has_pps_curr: vot_exists("PPS_CURR"),
            has_vooc_curr: vot_exists("VOOC_CURR"),
            has_ap_voocphy: false,
            ap_voocphy_known_adsp: false,
            has_ufcs_disable: vot_exists("UFCS_DISABLE"),
            has_vooc_disable: vot_exists("VOOC_DISABLE"),
            has_pps_disable: vot_exists("PPS_DISABLE"),
            has_fv_max: vot_exists("FV_MAX"),
            has_cool_down: vot_exists("COOL_DOWN"),
            has_gauge_update: vot_exists("GAUGE_UPDATE"),
            has_chg_disable: vot_exists("CHG_DISABLE"),
            has_plc_force_buck: vot_exists("PLC_FORCE_BUCK"),
            has_shell_back_tz: false,
        }
    }

    pub fn probe(env: &SysEnv) -> Self {
        let mut caps = Self::probe_votables(env);
        caps.has_shell_back_tz = find_shell_back_tz(env).is_some();
        let (is_ap, is_adsp) = detect_voocphy_mode(env);
        caps.has_ap_voocphy = is_ap;
        caps.ap_voocphy_known_adsp = is_adsp;
        caps
    }

    /// Core Oplus votables required to safely run (fail-closed: CHG_DISABLE is required for FAILSAFE latch).
    pub const fn is_supported(&self) -> bool {
        (self.has_ufcs_curr || self.has_pps_curr || self.has_ap_voocphy)
            && self.has_fv_max
            && self.has_cool_down
            && self.has_chg_disable
    }

    pub const fn supports_proto(&self, chgtype: i64) -> bool {
        match chgtype {
            15 => self.has_ufcs_curr,
            8 => self.has_pps_curr,
            14 => self.has_ap_voocphy,
            _ => false,
        }
    }

    /// True when this device uses Qualcomm ADSP VOOCPHY and exposes `VOOC_CURR` + `COOL_DOWN`,
    /// enabling optional pure-userspace AP-side soft thermal-ceiling relaxation (no kernel hooks).
    pub const fn supports_adsp_vooc_assist(&self) -> bool {
        self.ap_voocphy_known_adsp && self.has_vooc_curr && self.has_cool_down
    }

    pub fn disable_mode_for(&self, node: &str) -> ProtoDisableMode {
        let avail = match node {
            "UFCS_DISABLE" => self.has_ufcs_disable,
            "VOOC_DISABLE" => self.has_vooc_disable,
            "PPS_DISABLE" => self.has_pps_disable,
            _ => false,
        };
        if avail {
            ProtoDisableMode::Controllable
        } else {
            ProtoDisableMode::StockOnlySkip
        }
    }

    pub fn check_support(&self, vot_dir: &Path) -> Result<(), String> {
        if !vot_dir.is_dir() {
            return Err(format!("oplus votable dir missing: {}", vot_dir.display()));
        }
        if !self.is_supported() {
            return Err(format!(
                "incomplete oplus votables under {} (proto={} fv={} cool={} chg_dis={})",
                vot_dir.display(),
                self.has_ufcs_curr || self.has_pps_curr || self.has_ap_voocphy,
                self.has_fv_max,
                self.has_cool_down,
                self.has_chg_disable
            ));
        }
        Ok(())
    }
}

/// Real-hardware calibrated device profile.
/// Only devices verified on physical hardware belong here; all other Oplus-stack devices
/// automatically fall back to runtime sysfs/battery_log topology + factory FV calibration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceProfile {
    pub model: &'static str,
    pub display_name: &'static str,
    pub soc_vendor: SocVendor,
    pub cell_series: u8,
    pub fv_default_mv: i64,
    pub setpoint_mv: i64,
    pub pps_setpoint_mv: i64,
    pub pps_no_ladder_clamp_mv: i64,
    pub ufcs_no_ladder_clamp_mv: i64,
    pub volt_max_mv: i64,
    pub hard_red_mv: i64,
    pub failsafe_mv: i64,
    pub cap_max_ma: i64,
    pub pps_cap_max_ma: i64,
    /// Stock DTBO SVOOC max power rating (W), used to detect devices whose native UFCS cap is lower than SVOOC.
    pub vooc_max_w: i64,
    /// Stock DTBO OVER_HIGH threshold (0.1°C): `500` on MT6993 (Dimensity 9500), `510` otherwise.
    pub over_high_temp_01c: i64,
    pub calibrated: bool,
}

impl DeviceProfile {
    /// Unified kernel `warm_hook` target temperature (mirrors `cvchg.c`: capped at `495` = 49.5°C).
    pub const fn warm_target_temp_01c(&self) -> i64 {
        let cap = self.over_high_temp_01c - 5;
        if cap < MAX_SAFE_TEMP_01C {
            cap
        } else {
            MAX_SAFE_TEMP_01C
        }
    }

    /// Default userspace high-temp handover threshold (unified `495` = 49.5°C).
    #[allow(dead_code)]
    pub const fn default_engage_max_temp_01c(&self) -> i64 {
        let wt = self.warm_target_temp_01c();
        if wt < MAX_SAFE_TEMP_01C {
            wt
        } else {
            MAX_SAFE_TEMP_01C
        }
    }
}

/// Helper macro to keep DTBO-calibrated profile definitions compact and readable.
macro_rules! dev_profile {
    (
        $model:expr, $name:expr, $soc:expr, $series:expr,
        fv: $fv:expr, sp: $sp:expr, pps_sp: $pps_sp:expr, pps_clamp: $pps_clamp:expr,
        vmax: $vmax:expr, hred: $hred:expr, fs: $fs:expr, ufcs_cap: $ufcs_cap:expr,
        pps_cap: $pps_cap:expr, vooc_w: $vooc_w:expr, cal: $cal:expr
    ) => {
        dev_profile!(
            $model, $name, $soc, $series,
            fv: $fv, sp: $sp, pps_sp: $pps_sp, pps_clamp: $pps_clamp,
            ufcs_clamp: $pps_clamp, vmax: $vmax, hred: $hred, fs: $fs,
            ufcs_cap: $ufcs_cap, pps_cap: $pps_cap, vooc_w: $vooc_w,
            over_high: 510, cal: $cal
        )
    };
    (
        $model:expr, $name:expr, $soc:expr, $series:expr,
        fv: $fv:expr, sp: $sp:expr, pps_sp: $pps_sp:expr, pps_clamp: $pps_clamp:expr,
        vmax: $vmax:expr, hred: $hred:expr, fs: $fs:expr, ufcs_cap: $ufcs_cap:expr,
        pps_cap: $pps_cap:expr, vooc_w: $vooc_w:expr, over_high: $over_high:expr, cal: $cal:expr
    ) => {
        dev_profile!(
            $model, $name, $soc, $series,
            fv: $fv, sp: $sp, pps_sp: $pps_sp, pps_clamp: $pps_clamp,
            ufcs_clamp: $pps_clamp, vmax: $vmax, hred: $hred, fs: $fs,
            ufcs_cap: $ufcs_cap, pps_cap: $pps_cap, vooc_w: $vooc_w,
            over_high: $over_high, cal: $cal
        )
    };
    (
        $model:expr, $name:expr, $soc:expr, $series:expr,
        fv: $fv:expr, sp: $sp:expr, pps_sp: $pps_sp:expr, pps_clamp: $pps_clamp:expr,
        ufcs_clamp: $ufcs_clamp:expr, vmax: $vmax:expr, hred: $hred:expr, fs: $fs:expr,
        ufcs_cap: $ufcs_cap:expr, pps_cap: $pps_cap:expr, vooc_w: $vooc_w:expr,
        over_high: $over_high:expr, cal: $cal:expr
    ) => {
        DeviceProfile {
            model: $model,
            display_name: $name,
            soc_vendor: $soc,
            cell_series: $series,
            fv_default_mv: $fv,
            setpoint_mv: $sp,
            pps_setpoint_mv: $pps_sp,
            pps_no_ladder_clamp_mv: $pps_clamp,
            ufcs_no_ladder_clamp_mv: $ufcs_clamp,
            volt_max_mv: $vmax,
            hard_red_mv: $hred,
            failsafe_mv: $fs,
            cap_max_ma: $ufcs_cap,
            pps_cap_max_ma: $pps_cap,
            vooc_max_w: $vooc_w,
            over_high_temp_01c: $over_high,
            calibrated: $cal,
        }
    };
}

/// Hardware-calibrated Oplus device profiles backed by DTBO (`oplus,batt_num`, `ufcs_full_*`,
/// `pps_full_*`, `pps_charge_third_strategy`, `oplus,curr_max_ma`, `oplus,vooc_power_max_w`) and
/// `oplus_chg_v2.ko` 4-hook verification (32 Qualcomm + 22 MediaTek Dimensity 9300–9600 = 54 audited
/// hardware models, 59 SKUs total). All 54 audited models vote in 11V-bus IBUS mA (1:1).
pub const BUILTIN_PROFILES: &[DeviceProfile] = &[
    // ---- Android 15 / Linux 6.6 — Qualcomm SM8750 (Sun) ----
    dev_profile!("PJZ110",  "OnePlus 13",              SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("CPH2653", "OnePlus 13 (Global)",     SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("CPH2655", "OnePlus 13 (NA)",         SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("PKR110",  "OnePlus Ace 5 Pro",       SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 3000, vooc_w: 100, cal: true),
    dev_profile!("PLQ110",  "OnePlus Ace 6",           SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 10950, pps_cap: 5000, vooc_w: 120, cal: true),
    dev_profile!("PKX110",  "OnePlus 13T",             SocVendor::Qcom, 1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4480, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PKJ110",  "OPPO Find X8 Ultra",      SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("PKU110",  "OPPO Find X8 Ultra Sat",  SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("PKH110",  "OPPO Find N5",            SocVendor::Qcom, 2, fv: 4520, sp: 4520, pps_sp: 4510, pps_clamp: 4500, vmax: 4525, hred: 4530, fs: 4540, ufcs_cap: 3000,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PKH120",  "OPPO Find N5 Sat",        SocVendor::Qcom, 2, fv: 4520, sp: 4520, pps_sp: 4510, pps_clamp: 4500, vmax: 4525, hred: 4530, fs: 4540, ufcs_cap: 3000,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("OPD2409", "OPPO Pad 4 Pro",          SocVendor::Qcom, 1, fv: 4485, sp: 4485, pps_sp: 4475, pps_clamp: 4450, vmax: 4490, hred: 4495, fs: 4505, ufcs_cap: 4000,  pps_cap: 5000, vooc_w: 67,  cal: true),
    dev_profile!("OPD2413", "OnePlus Pad 2 Pro",       SocVendor::Qcom, 1, fv: 4485, sp: 4485, pps_sp: 4475, pps_clamp: 4450, vmax: 4490, hred: 4495, fs: 4505, ufcs_cap: 4000,  pps_cap: 5000, vooc_w: 67,  cal: true),
    dev_profile!("RMX5010", "realme GT7 Pro",          SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 10900, pps_cap: 5000, vooc_w: 120, cal: true),
    dev_profile!("RMX5090", "realme GT7 Pro Racing",   SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 10900, pps_cap: 5000, vooc_w: 120, cal: true),
    dev_profile!("RMX6699", "realme GT8",              SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),

    // ---- Android 15 / Linux 6.6 — MediaTek MT6991 (Dimensity 9400 / 9400+ / 9500s) ----
    dev_profile!("PKB110",  "OPPO Find X8",            SocVendor::Mtk,  1, fv: 4500, sp: 4500, pps_sp: 4490, pps_clamp: 4480, vmax: 4505, hred: 4510, fs: 4520, ufcs_cap: 4000,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PKC110",  "OPPO Find X8 Pro",        SocVendor::Mtk,  1, fv: 4500, sp: 4500, pps_sp: 4490, pps_clamp: 4480, vmax: 4505, hred: 4510, fs: 4520, ufcs_cap: 4000,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PKC130",  "OPPO Find X8 Pro Sat",    SocVendor::Mtk,  1, fv: 4500, sp: 4500, pps_sp: 4490, pps_clamp: 4480, vmax: 4505, hred: 4510, fs: 4520, ufcs_cap: 4000,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PKT110",  "OPPO Find X8s",           SocVendor::Mtk,  1, fv: 4540, sp: 4540, pps_sp: 4530, pps_clamp: 4480, vmax: 4545, hred: 4550, fs: 4560, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PLB110",  "OPPO Find X8s+",          SocVendor::Mtk,  1, fv: 4540, sp: 4540, pps_sp: 4530, pps_clamp: 4480, vmax: 4545, hred: 4550, fs: 4560, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PLC110",  "OnePlus Ace 5 Ultra",     SocVendor::Mtk,  2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 3000, vooc_w: 100, cal: true),
    dev_profile!("RMX6688", "realme GT7",              SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4480, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("OPD2506", "OPPO Pad 5",              SocVendor::Mtk,  1, fv: 4540, sp: 4540, pps_sp: 4530, pps_clamp: 4470, vmax: 4545, hred: 4550, fs: 4560, ufcs_cap: 6100,  pps_cap: 5000, vooc_w: 67,  cal: true),
    dev_profile!("OPD2601", "OPPO Pad 6",              SocVendor::Mtk,  1, fv: 4540, sp: 4540, pps_sp: 4530, pps_clamp: 4470, vmax: 4545, hred: 4550, fs: 4560, ufcs_cap: 6100,  pps_cap: 5000, vooc_w: 67,  cal: true),
    dev_profile!("PMG110",  "OPPO K15 Pro+",           SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4480, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("PMH110",  "OPPO K15 Pro",            SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4480, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PNA110",  "OPPO Find X10 E",         SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4530, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  cal: true),

    // ---- Android 16/17 / Linux 6.12 — Qualcomm SM8850 (Canoe) ----
    dev_profile!("PLK110",  "OnePlus 15",              SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 10900, pps_cap: 5000, vooc_w: 120, cal: true),
    dev_profile!("CPH2745", "OnePlus 15 (Global)",     SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 10900, pps_cap: 5000, vooc_w: 120, cal: true),
    dev_profile!("CPH2747", "OnePlus 15 (NA)",         SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 10900, pps_cap: 5000, vooc_w: 120, cal: true),
    dev_profile!("PLZ110",  "OnePlus 15T",             SocVendor::Qcom, 1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4530, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("PLP110",  "OPPO Find N6",            SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4500, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PLP120",  "OPPO Find N6 Sat",        SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4500, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PMA110",  "OPPO Canoe 1S (PMA110)",  SocVendor::Qcom, 1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4530, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("PMA120",  "OPPO Canoe 1S (PMA120)",  SocVendor::Qcom, 1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4530, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("PMS110",  "Oplus Canoe 9000 (PMS)",  SocVendor::Qcom, 1, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4550, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("PYF110",  "Oplus Canoe 9000 (PYF)",  SocVendor::Qcom, 1, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4550, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("OPD2511", "OPPO Pad 5 Pro",          SocVendor::Qcom, 1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4480, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 6100,  pps_cap: 5000, vooc_w: 67,  cal: true),
    dev_profile!("OPD2513", "OnePlus Pad 3 Pro",       SocVendor::Qcom, 1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4480, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 6100,  pps_cap: 5000, vooc_w: 67,  cal: true),
    dev_profile!("RMX5200", "realme GT8 Pro",          SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4480, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 10900, pps_cap: 5000, vooc_w: 120, cal: true),

    // ---- Android 16/17 / Linux 6.12 — MediaTek MT6993 (Dimensity 9500 / 9500+) ----
    dev_profile!("PLG110",  "OPPO Find X9 Pro",        SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4480, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  over_high: 500, cal: true),
    dev_profile!("PLG120",  "OPPO Find X9 Pro Sat",    SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4480, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  over_high: 500, cal: true),
    dev_profile!("PLJ110",  "OPPO Find X9",            SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4480, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  over_high: 500, cal: true),
    dev_profile!("PME110",  "OPPO Find X9s Pro",       SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4530, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  over_high: 500, cal: true),
    dev_profile!("PMB110",  "OnePlus Ace 6 Ultra",     SocVendor::Mtk,  2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4550, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 10950, pps_cap: 5000, vooc_w: 120, over_high: 500, cal: true),
    dev_profile!("PMW110",  "OPPO Find X10",           SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4530, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  cal: true),

    // ---- Android 17 / Linux 6.18 — Qualcomm Art & MediaTek MT6995 (Dimensity 9600) ----
    dev_profile!("PYB110",  "Oplus Art 2S (PYB110)",   SocVendor::Qcom, 2, fv: 4560, sp: 4560, pps_sp: 4550, pps_clamp: 4550, vmax: 4565, hred: 4570, fs: 4575, ufcs_cap: 9100,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("PMX110",  "OPPO Find X10 Pro Max",   SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4530, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 7300,  pps_cap: 5000, vooc_w: 80,  cal: true),

    // ---- Android 14 / Linux 6.1 — Qualcomm SM8650 (Pineapple) ----
    dev_profile!("PJD110",  "OnePlus 12",              SocVendor::Qcom, 2, fv: 4470, sp: 4470, pps_sp: 4460, pps_clamp: 4450, vmax: 4475, hred: 4480, fs: 4490, ufcs_cap: 3000,  pps_cap: 3000, vooc_w: 100, cal: true),
    dev_profile!("PHY110",  "OPPO Find X7 Ultra",      SocVendor::Qcom, 2, fv: 4470, sp: 4470, pps_sp: 4460, pps_clamp: 4450, vmax: 4475, hred: 4480, fs: 4490, ufcs_cap: 3000,  pps_cap: 3000, vooc_w: 100, cal: true),
    dev_profile!("PJX110",  "OnePlus Ace 3 Pro",       SocVendor::Qcom, 2, fv: 4540, sp: 4540, pps_sp: 4530, pps_clamp: 4450, vmax: 4545, hred: 4550, fs: 4560, ufcs_cap: 3000,  pps_cap: 3000, vooc_w: 100, cal: true),
    dev_profile!("PKG110",  "OnePlus Ace 5",           SocVendor::Qcom, 1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4480, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 3000,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("RMX3800", "realme GT6",              SocVendor::Qcom, 2, fv: 4540, sp: 4540, pps_sp: 4530, pps_clamp: 4450, vmax: 4545, hred: 4550, fs: 4560, ufcs_cap: 3000,  pps_cap: 5000, vooc_w: 120, cal: true),
    dev_profile!("RMX3888", "realme GT5 Pro",          SocVendor::Qcom, 2, fv: 4470, sp: 4470, pps_sp: 4460, pps_clamp: 4450, vmax: 4475, hred: 4480, fs: 4490, ufcs_cap: 3000,  pps_cap: 5000, vooc_w: 100, cal: true),
    dev_profile!("OPD2401", "OnePlus Pad Pro",         SocVendor::Qcom, 1, fv: 4500, sp: 4500, pps_sp: 4490, pps_clamp: 4450, vmax: 4505, hred: 4510, fs: 4520, ufcs_cap: 3000,  pps_cap: 3000, vooc_w: 67,  cal: true),
    dev_profile!("OPD2404", "OPPO Pad 3 Pro",          SocVendor::Qcom, 1, fv: 4500, sp: 4500, pps_sp: 4490, pps_clamp: 4450, vmax: 4505, hred: 4510, fs: 4520, ufcs_cap: 3000,  pps_cap: 3000, vooc_w: 67,  cal: true),

    // ---- Android 14 / Linux 6.1 — MediaTek MT6989 (Dimensity 9300 / 9300+ / 9400e) ----
    dev_profile!("PHZ110",  "OPPO Find X7",            SocVendor::Mtk,  2, fv: 4470, sp: 4470, pps_sp: 4460, pps_clamp: 4450, vmax: 4475, hred: 4480, fs: 4490, ufcs_cap: 3000,  pps_cap: 3000, vooc_w: 100, cal: true),
    dev_profile!("RMX5060", "realme Neo7",             SocVendor::Mtk,  1, fv: 4500, sp: 4500, pps_sp: 4490, pps_clamp: 4470, vmax: 4505, hred: 4510, fs: 4520, ufcs_cap: 4000,  pps_cap: 5000, vooc_w: 80,  cal: true),
    dev_profile!("PLF110",  "OnePlus Ace 5 Racing",    SocVendor::Mtk,  1, fv: 4550, sp: 4550, pps_sp: 4540, pps_clamp: 4470, vmax: 4555, hred: 4560, fs: 4565, ufcs_cap: 7300,  pps_cap: 3000, vooc_w: 80,  cal: true),
];

/// Exact or separator-bounded variant match (e.g. `PJZ110`, `PJZ110-CN`, `CPH2653_EEA`).
/// Rejects unbounded alphanumeric prefix collisions such as `PJZ1100` or `PJZ110A`.
pub fn lookup_profile(model: &str) -> Option<&'static DeviceProfile> {
    let m = model.trim();
    if m.is_empty() {
        return None;
    }
    let up = m.to_ascii_uppercase();
    BUILTIN_PROFILES.iter().find(|p| {
        if up == p.model {
            return true;
        }
        if let Some(rest) = up.strip_prefix(p.model) {
            return matches!(
                rest.as_bytes().first().copied(),
                Some(b'-' | b'_' | b' ' | b'/' | b'(')
            );
        }
        false
    })
}

/// Single source of truth for per-device voltage, current, topology & thermal policy.
/// Derived from `BUILTIN_PROFILES` when matched, or conservative runtime factory FV / DT guardrails
/// for unknown Oplus devices (never blindly assumes 4560 mV).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DevicePolicy {
    pub model: String,
    pub soc_vendor: SocVendor,
    pub cell_series: CellSeries,
    pub cell_series_source: &'static str,
    pub kmi_key: String,
    #[allow(dead_code)]
    pub profile: Option<&'static DeviceProfile>,
    pub profile_label: String,
    #[allow(dead_code)]
    pub factory_fv: Option<CellMv>,
    pub fv_default: CellMv,
    pub setpoint: CellMv,
    pub pps_setpoint: CellMv,
    pub pps_no_ladder_clamp: CellMv,
    pub ufcs_no_ladder_clamp: CellMv,
    pub warn_zone: CellMv,
    pub stop_zone: CellMv,
    pub volt_max: CellMv,
    pub hard_red: CellMv,
    pub failsafe: CellMv,
    pub failsafe_recover: CellMv,
    pub cap_max: BusMa,
    pub pps_cap_max: BusMa,
    pub vooc_max_w: i64,
    pub over_high_temp: Temp01C,
    pub warm_target_temp: Temp01C,
}

impl DevicePolicy {
    /// Build a calibrated `DevicePolicy` directly from a static `DeviceProfile` (zero sysfs I/O).
    pub fn from_profile(p: &'static DeviceProfile, kmi_key: &str) -> Self {
        let sp = p.setpoint_mv;
        let warn = (sp - 60).max(4200);
        let stop = (sp - 30).max(warn + 1);
        let fs_rec = 4200.min(warn);
        let label = if p.calibrated {
            format!("{} (calibrated)", p.model)
        } else {
            format!("{} (conservative)", p.model)
        };
        Self {
            model: p.model.to_string(),
            soc_vendor: p.soc_vendor,
            cell_series: CellSeries::from_u8(p.cell_series).unwrap_or(CellSeries::S2),
            cell_series_source: "profile",
            kmi_key: kmi_key.to_string(),
            profile: Some(p),
            profile_label: label,
            factory_fv: Some(CellMv(p.fv_default_mv)),
            fv_default: CellMv(p.fv_default_mv),
            setpoint: CellMv(sp),
            pps_setpoint: CellMv(p.pps_setpoint_mv),
            pps_no_ladder_clamp: CellMv(p.pps_no_ladder_clamp_mv),
            ufcs_no_ladder_clamp: CellMv(p.ufcs_no_ladder_clamp_mv),
            warn_zone: CellMv(warn),
            stop_zone: CellMv(stop),
            volt_max: CellMv(p.volt_max_mv),
            hard_red: CellMv(p.hard_red_mv),
            failsafe: CellMv(p.failsafe_mv),
            failsafe_recover: CellMv(fs_rec),
            cap_max: BusMa(p.cap_max_ma),
            pps_cap_max: BusMa(p.pps_cap_max_ma),
            vooc_max_w: p.vooc_max_w,
            over_high_temp: Temp01C(p.over_high_temp_01c),
            warm_target_temp: Temp01C(p.warm_target_temp_01c()),
        }
    }

    /// Reference calibrated policy for OnePlus 13 (`PJZ110`).
    pub fn op13_baseline() -> Self {
        Self::from_profile(&BUILTIN_PROFILES[0], "6.6-android15-8-4k")
    }

    /// Resolve active device policy from profile registry, DT `oplus,batt_num`, factory FV & sysfs,
    /// respecting optional `cell_series_override` (1 or 2; 0 = auto).
    pub fn resolve(env: &SysEnv, cell_series_override: u8) -> Self {
        let model = get_device_model(env);
        let profile = lookup_profile(&model);
        let soc_vendor = detect_soc_vendor(env, profile);
        let osrel = read_trimmed(&env.osrelease_file).unwrap_or_default();
        let kmi_key = parse_kmi_key(&osrel).unwrap_or_else(|| "unknown".to_string());
        let factory_fv_mv = probe_factory_fv_mv(env);

        let (series_u8, series_source) =
            if cell_series_override == 1 || cell_series_override == 2 {
                (cell_series_override, "conf")
            } else if let Some(p) = profile {
                (p.cell_series, "profile")
            } else if let Some(s) = cached_dt_cell_series(env) {
                (s, "dt")
            } else if let Some((s, _)) = probe_cell_series_from_ps(&env.ps_batt_dir) {
                (s, "sysfs")
            } else {
                (2, "default")
            };
        let cell_series = CellSeries::from_u8(series_u8).unwrap_or(CellSeries::S2);

        if let Some(p) = profile {
            let mut pol = Self::from_profile(p, &kmi_key);
            pol.model = model;
            pol.soc_vendor = soc_vendor;
            pol.cell_series = cell_series;
            pol.cell_series_source = series_source;
            pol.factory_fv = factory_fv_mv.map(CellMv);
            return pol;
        }

        // Unknown device: conservative fallback (factory FV clamped to 4350..4560, or 4450 mV if absent;
        // UFCS default cap conservative 9100 mA unless runtime UFCS_CURR:MAX_VOTER specifies a tighter ceiling).
        let fv = factory_fv_mv.map(|v| v.clamp(4350, 4560)).unwrap_or(4450);
        let sp = fv;
        let pps_sp = (sp - 10).max(4300);
        let pps_clamp = (fv - 20).clamp(4300, 4480).min(pps_sp);
        let warn = (sp - 60).max(4200);
        let stop = (sp - 30).max(warn + 1);
        let vmax = (sp + 5).min(4585);
        let hred = (sp + 10).min(4595);
        let fs = (sp + 15).min(4600);
        let fs_rec = 4200.min(warn);
        let hw_ufcs = read_ufcs_hw_max_ma(env);
        let cap_max = if (1500..=11_500).contains(&hw_ufcs) {
            hw_ufcs
        } else {
            9100
        };
        let vooc_max_w = read_device_power_w(env).max(0);

        Self {
            model,
            soc_vendor,
            cell_series,
            cell_series_source: series_source,
            kmi_key,
            profile: None,
            profile_label: "auto".to_string(),
            factory_fv: factory_fv_mv.map(CellMv),
            fv_default: CellMv(fv),
            setpoint: CellMv(sp),
            pps_setpoint: CellMv(pps_sp),
            pps_no_ladder_clamp: CellMv(pps_clamp),
            ufcs_no_ladder_clamp: CellMv(pps_clamp),
            warn_zone: CellMv(warn),
            stop_zone: CellMv(stop),
            volt_max: CellMv(vmax),
            hard_red: CellMv(hred),
            failsafe: CellMv(fs),
            failsafe_recover: CellMv(fs_rec),
            cap_max: BusMa(cap_max),
            pps_cap_max: BusMa(5000),
            vooc_max_w,
            over_high_temp: Temp01C(510),
            warm_target_temp: Temp01C(MAX_SAFE_TEMP_01C),
        }
    }

    /// Approximate stock UFCS rated power (W) from 11V-bus `cap_max`.
    pub const fn ufcs_max_w(&self) -> i64 {
        (self.cap_max.0 * 11 + 500) / 1000
    }

    /// True when the device's stock private UFCS rating is meaningfully lower (>=10W) than its SVOOC rating.
    pub const fn ufcs_below_svooc(&self) -> bool {
        self.vooc_max_w > 0 && self.ufcs_max_w() + 10 <= self.vooc_max_w
    }

    /// Calibrated SVOOC 11V-bus current ceiling (mA, 100mA steps) derived from `vooc_max_w`,
    /// decoupled from `cap_max` so low-UFCS / high-SVOOC devices (e.g. 44W UFCS / 80W SVOOC)
    /// unlock full SVOOC power.
    pub fn svooc_cap_max(&self) -> BusMa {
        if self.vooc_max_w > 0 {
            let raw = cap_from_power(self.vooc_max_w * 1000);
            let q = ((raw / 100) * 100).clamp(1500, SVOOC_CAP_MAX_LIMIT);
            BusMa(q)
        } else {
            BusMa(9100)
        }
    }

    /// Default userspace high-temp handover threshold (unified `495` = 49.5°C across all devices/protocols).
    pub const fn default_engage_max_temp_01c(&self) -> Temp01C {
        if self.warm_target_temp.0 < MAX_SAFE_TEMP_01C {
            self.warm_target_temp
        } else {
            Temp01C(MAX_SAFE_TEMP_01C)
        }
    }

    /// Default userspace high-temp resume threshold (2.0°C hysteresis below engage max).
    pub const fn default_engage_resume_temp_01c(&self) -> Temp01C {
        Temp01C(self.default_engage_max_temp_01c().0 - 20)
    }

    pub const fn no_ladder_clamp_for_proto(&self, chgtype: i64) -> CellMv {
        match chgtype {
            15 => self.ufcs_no_ladder_clamp,
            _ => self.pps_no_ladder_clamp,
        }
    }

    /// Verify strict cross-device voltage protection hierarchy:
    /// `FAILSAFE_RECOVER <= WARN_ZONE < STOP_ZONE < SETPOINT <= VOLT_MAX < HARD_RED < FAILSAFE`,
    /// `FV_DEFAULT >= SETPOINT`, and `PPS_NO_LADDER_CLAMP <= PPS_SETPOINT <= SETPOINT`.
    #[cfg(test)]
    pub const fn is_valid_voltage_hierarchy(&self) -> bool {
        self.failsafe_recover.0 <= self.warn_zone.0
            && self.warn_zone.0 < self.stop_zone.0
            && self.stop_zone.0 < self.setpoint.0
            && self.setpoint.0 <= self.volt_max.0
            && self.volt_max.0 < self.hard_red.0
            && self.hard_red.0 < self.failsafe.0
            && self.fv_default.0 >= self.setpoint.0
            && self.pps_no_ladder_clamp.0 <= self.pps_setpoint.0
            && self.pps_setpoint.0 <= self.setpoint.0
            && self.ufcs_no_ladder_clamp.0 <= self.setpoint.0
    }
}

/// Normalize a voltage sysfs reading that may be in uV (>20000) or mV (<=20000) into mV.
pub fn normalize_mv(raw: i64) -> Option<i64> {
    if raw <= 0 {
        return None;
    }
    let mv = if raw > 20_000 { raw / 1000 } else { raw };
    if (2500..=15_000).contains(&mv) {
        Some(mv)
    } else {
        None
    }
}

fn parse_fdt_u32_be(path: &Path) -> Option<u32> {
    let bytes = fs::read(path).ok()?;
    if bytes.len() >= 4 {
        Some(u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    } else {
        None
    }
}

fn find_dt_prop_matching<T, F: Fn(&Path) -> Option<T>>(
    dir: &Path,
    target_name: &str,
    max_depth: usize,
    parse: &F,
) -> Option<T> {
    let direct = dir.join(target_name);
    if direct.is_file() {
        if let Some(v) = parse(&direct) {
            return Some(v);
        }
    }
    if max_depth == 0 {
        return None;
    }
    let entries = fs::read_dir(dir).ok()?;
    for entry in entries.flatten() {
        // Skip symlinks to prevent loops in sysfs/devicetree
        let ft = match entry.file_type() {
            Ok(t) => t,
            Err(_) => continue,
        };
        if ft.is_dir() {
            if let Some(v) = find_dt_prop_matching(&entry.path(), target_name, max_depth - 1, parse)
            {
                return Some(v);
            }
        }
    }
    None
}

/// Probe DT `oplus,voocphy_support` (1=ADSP, 2=AP_SINGLE_CP, 3=AP_DUAL_CP).
/// Ignores 0-byte boolean flags (e.g. `qcom,battery_charger/oplus,voocphy_support`) and falls back
/// to bounded recursive DT scan for non-standard parent/overlay paths.
pub fn probe_voocphy_support_from_dt(env: &SysEnv) -> Option<u32> {
    let parse_mode = |p: &Path| parse_fdt_u32_be(p).filter(|v| (1..=3).contains(v));
    for rel in [
        "soc/oplus,vooc/oplus,voocphy_support",
        "oplus,vooc/oplus,voocphy_support",
    ] {
        if let Some(v) = parse_mode(&env.dt_root.join(rel)) {
            return Some(v);
        }
    }
    if env.dt_root.is_dir() {
        return find_dt_prop_matching(&env.dt_root, "oplus,voocphy_support", 4, &parse_mode);
    }
    None
}

fn cached_dt_voocphy_support(env: &SysEnv) -> Option<u32> {
    let cache = env.voocphy_support_cache_file();
    if let Some(raw) = read_trimmed(&cache) {
        if let Some(v) = parse_i64_strict(&raw) {
            if (1..=3).contains(&v) {
                return Some(v as u32);
            }
        }
    }
    if let Some(v) = probe_voocphy_support_from_dt(env) {
        let _ = write_atomic(&cache, &format!("{}\n", v), 0o644, false);
        return Some(v);
    }
    None
}

/// Classify VOOCPHY architecture as `(is_ap_voocphy, known_adsp)`:
/// - DT `2 | 3` -> `(true, false)`
/// - DT `1`     -> `(false, true)` (fail-closed ADSP; runtime `svooc_stat` cannot override)
/// - DT absent  -> falls back to kernel `svooc_stat` (`curr_ok == 1 && ap_seen > 0`), with `known_adsp = false`.
pub fn detect_voocphy_mode(env: &SysEnv) -> (bool, bool) {
    if let Some(v) = cached_dt_voocphy_support(env) {
        return (v == 2 || v == 3, v == 1);
    }
    if let Some(st) = crate::control::thresholds::read_svooc_stat(env) {
        if st.curr_ok && st.ap_seen > 0 {
            return (true, false);
        }
    }
    (false, false)
}

#[cfg(test)]
pub fn detect_ap_voocphy(env: &SysEnv) -> bool {
    detect_voocphy_mode(env).0
}

/// Probe authoritative 1S/2S cell series count from Device Tree `oplus,batt_num` (big-endian u32),
/// cached in `logs/.batt_num` so hot WebUI polls do 0 directory walks.
pub fn probe_cell_series_from_dt(env: &SysEnv) -> Option<(u8, PathBuf)> {
    let fast_candidates = [
        "soc/qcom,pmic_glink/qcom,battery_charger/oplus,batt_num",
        "soc/oplus_chg/oplus,batt_num",
        "oplus_chg/oplus,batt_num",
    ];
    for rel in &fast_candidates {
        let cand = env.dt_root.join(rel);
        if let Some(v) = parse_fdt_u32_be(&cand) {
            if v == 1 || v == 2 {
                return Some((v as u8, cand));
            }
        }
    }
    if env.dt_root.is_dir() {
        let parse_series = |p: &Path| {
            parse_fdt_u32_be(p)
                .filter(|&v| v == 1 || v == 2)
                .map(|v| (v as u8, p.to_path_buf()))
        };
        return find_dt_prop_matching(&env.dt_root, "oplus,batt_num", 5, &parse_series);
    }
    None
}

fn cached_dt_cell_series(env: &SysEnv) -> Option<u8> {
    let cache = env.batt_num_cache_file();
    if let Some(s) = read_trimmed(&cache) {
        if s == "1" {
            return Some(1);
        }
        if s == "2" {
            return Some(2);
        }
    }
    if let Some((series, _)) = probe_cell_series_from_dt(env) {
        let _ = write_atomic(&cache, &format!("{}\n", series), 0o644, false);
        return Some(series);
    }
    None
}

/// Infer 2S topology from `power_supply/battery/voltage_max_design` ONLY when explicitly >= 6000mV.
/// Note: on Oplus `oplus_chg_v2` devices, `power_supply/battery/voltage_max` mirrors instantaneous
/// single-cell `vbat_max` (~4.4-4.5V even on 2S packs), so it MUST NOT be used to infer 1S.
pub fn probe_cell_series_from_ps(ps_batt_dir: &Path) -> Option<(u8, i64)> {
    if let Some(s) = read_trimmed(&ps_batt_dir.join("voltage_max_design")) {
        if let Some(raw) = parse_i64_strict(&s) {
            if let Some(mv) = normalize_mv(raw) {
                if mv >= 6000 {
                    return Some((2, mv));
                } else if (3500..=5500).contains(&mv) {
                    return Some((1, mv));
                }
            }
        }
    }
    None
}

/// Read factory single-cell CV voltage (mV) from battery_log `fv_mv` or `constant_charge_voltage_max`.
/// Intentionally skips `voltage_max` because Oplus uses it for live single-cell `vbat_max`.
pub fn probe_factory_fv_mv(env: &SysEnv) -> Option<i64> {
    if let Some(blog) = read_battery_log(env) {
        if (4200..=4700).contains(&blog.fv_mv) {
            return Some(blog.fv_mv);
        }
    }
    for name in &["constant_charge_voltage_max", "voltage_max_design"] {
        if let Some(s) = read_trimmed(&env.ps_batt_dir.join(name)) {
            if let Some(raw) = parse_i64_strict(&s) {
                if let Some(mv) = normalize_mv(raw) {
                    let cell_mv = if mv >= 6000 { mv / 2 } else { mv };
                    if (4200..=4700).contains(&cell_mv) {
                        return Some(cell_mv);
                    }
                }
            }
        }
    }
    None
}

fn read_prop(key: &str) -> String {
    Command::new(find_cmd("getprop"))
        .arg(key)
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_default()
}

/// Detect SoC vendor (cached in logs/.soc_vendor so hot WebUI polls do 0 forks).
pub fn detect_soc_vendor(env: &SysEnv, profile: Option<&DeviceProfile>) -> SocVendor {
    if let Ok(v) = std::env::var("CVCHG_SOC_VENDOR") {
        let parsed = SocVendor::from_str_loose(&v);
        if parsed != SocVendor::Unknown {
            return parsed;
        }
    }
    if let Some(p) = profile {
        return p.soc_vendor;
    }
    let cache_file = env.soc_vendor_cache_file();
    if let Some(cached) = read_trimmed(&cache_file) {
        let parsed = SocVendor::from_str_loose(&cached);
        if parsed != SocVendor::Unknown {
            return parsed;
        }
    }
    for prop in &[
        "ro.board.platform",
        "ro.hardware",
        "ro.soc.manufacturer",
        "ro.soc.model",
    ] {
        let val = read_prop(prop);
        let parsed = SocVendor::from_str_loose(&val);
        if parsed != SocVendor::Unknown {
            let _ = write_atomic(&cache_file, &format!("{}\n", parsed.as_str()), 0o644, false);
            return parsed;
        }
    }
    if let Some(fam) = read_trimmed(Path::new("/sys/devices/soc0/family")) {
        let parsed = SocVendor::from_str_loose(&fam);
        if parsed != SocVendor::Unknown {
            let _ = write_atomic(&cache_file, &format!("{}\n", parsed.as_str()), 0o644, false);
            return parsed;
        }
    }
    SocVendor::Unknown
}

/// Parse a canonical GKI KMI key from `/proc/sys/kernel/osrelease` (`uname -r`).
///
/// Examples:
/// - `6.6.118-android15-8-gb1422e39c313-abogki552867473-4k` -> `Some("6.6-android15-8-4k")`
/// - `6.12.69-android16-6-o-gd49c9d7602d2-4k`               -> `Some("6.12-android16-6-4k")`
/// - `6.12.38-android16-5-g...-4k`                          -> `Some("6.12-android16-5-4k")`
/// - `6.1.141-android14-11-o-g...`                          -> `Some("6.1-android14-11-4k")`
/// - `6.18.21-android17-5-gf957accaf563-ab15926176-4k`      -> `Some("6.18-android17-5-4k")`
/// - `6.12.69-android16-6-g...-16k`                         -> `Some("6.12-android16-6-16k")`
pub fn parse_kmi_key(osrelease: &str) -> Option<String> {
    let rel = osrelease.trim();
    if rel.is_empty() {
        return None;
    }
    let parts: Vec<&str> = rel.split('-').collect();
    if parts.is_empty() {
        return None;
    }
    let ver_parts: Vec<&str> = parts[0].split('.').collect();
    if ver_parts.len() < 2 {
        return None;
    }
    let major: u32 = ver_parts[0].parse().ok()?;
    let minor: u32 = ver_parts[1].parse().ok()?;

    let page_suffix = if rel.ends_with("-16k") || rel.contains("-16k-") {
        "16k"
    } else {
        "4k"
    };

    // Find android<N>-<KMI_GEN> tokens
    for i in 1..parts.len() {
        let tok = parts[i];
        if let Some(rest) = tok.strip_prefix("android") {
            if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
                if let Some(gen_tok) = parts.get(i + 1) {
                    if !gen_tok.is_empty() && gen_tok.bytes().all(|b| b.is_ascii_digit()) {
                        return Some(format!(
                            "{}.{}-{}-{}-{}",
                            major, minor, tok, gen_tok, page_suffix
                        ));
                    }
                }
            }
        }
    }
    None
}

/// Extract major.minor (e.g. (6, 6) or (6, 12)) from a kernel release string or vermagic string.
pub fn parse_kernel_major_minor(s: &str) -> Option<(u32, u32)> {
    let first = s.trim().split([' ', '-']).next()?;
    let mut it = first.split('.');
    let maj: u32 = it.next()?.parse().ok()?;
    let min: u32 = it.next()?.parse().ok()?;
    Some((maj, min))
}

/// Read the `vermagic=...` entry from a `.ko` file's `.modinfo` section (pure Rust ELF64, zero unsafe).
pub fn read_ko_vermagic(ko_path: &Path) -> Option<String> {
    let data = fs::read(ko_path).ok()?;
    let sec = find_elf64_section(&data, ".modinfo")?;
    for entry in sec.split(|&b| b == 0) {
        if let Some(rest) = entry.strip_prefix(b"vermagic=") {
            return Some(String::from_utf8_lossy(rest).into_owned());
        }
    }
    None
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum KoSelection {
    MatchedKmi {
        path: PathBuf,
        kmi: String,
    },
    LegacyFallback {
        path: PathBuf,
    },
    MajorMismatch {
        path: PathBuf,
        ko_ver: String,
        kernel_ver: String,
    },
    NoneAvailable {
        kmi: Option<String>,
    },
}

/// Select the safest `.ko` to load for `osrelease`:
/// 1. Prefer `bin/ko/<kmi>.ko` when the kernel's GKI KMI matches exactly;
/// 2. Fall back to legacy `bin/cvchg.ko` ONLY if its major.minor matches the running kernel
///    (prevents cross-major insmod such as 6.6 `.ko` on a 6.12 phone).
pub fn select_ko_for_kernel(mod_dir: &Path, osrelease: &str) -> KoSelection {
    let kmi = parse_kmi_key(osrelease);
    if let Some(ref k) = kmi {
        let cand = mod_dir.join("bin/ko").join(format!("{}.ko", k));
        if cand.is_file() {
            return KoSelection::MatchedKmi {
                path: cand,
                kmi: k.clone(),
            };
        }
    }

    let legacy = mod_dir.join("bin/cvchg.ko");
    if legacy.is_file() {
        if let (Some(ko_vm), Some(kern_mm)) = (
            read_ko_vermagic(&legacy),
            parse_kernel_major_minor(osrelease),
        ) {
            if let Some(ko_mm) = parse_kernel_major_minor(&ko_vm) {
                if ko_mm != kern_mm {
                    return KoSelection::MajorMismatch {
                        path: legacy,
                        ko_ver: format!("{}.{}", ko_mm.0, ko_mm.1),
                        kernel_ver: format!("{}.{}", kern_mm.0, kern_mm.1),
                    };
                }
            }
        }
        return KoSelection::LegacyFallback { path: legacy };
    }

    KoSelection::NoneAvailable { kmi }
}

/// Fail-closed platform check: verify core Oplus votables exist before daemon takes over.
pub fn check_platform_support(env: &SysEnv) -> Result<(), String> {
    PlatformCaps::probe(env).check_support(&env.vot_dir)
}

// ============================================================================
// Pure-Rust ELF64 Inspector (zero unsafe, zero external crates) for `cvchg recon`
// ============================================================================

fn read_u16_le(data: &[u8], off: usize) -> Option<u16> {
    let b: [u8; 2] = data.get(off..off + 2)?.try_into().ok()?;
    Some(u16::from_le_bytes(b))
}

fn read_u32_le(data: &[u8], off: usize) -> Option<u32> {
    let b: [u8; 4] = data.get(off..off + 4)?.try_into().ok()?;
    Some(u32::from_le_bytes(b))
}

fn read_u64_le(data: &[u8], off: usize) -> Option<u64> {
    let b: [u8; 8] = data.get(off..off + 8)?.try_into().ok()?;
    Some(u64::from_le_bytes(b))
}

fn cstr_at(blob: &[u8], off: usize) -> Option<&str> {
    let slice = blob.get(off..)?;
    let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
    std::str::from_utf8(&slice[..end]).ok()
}

/// Locate a named ELF64 little-endian section slice.
pub fn find_elf64_section<'a>(data: &'a [u8], target: &str) -> Option<&'a [u8]> {
    if data.len() < 64 || &data[0..4] != b"\x7fELF" || data[4] != 2 || data[5] != 1 {
        return None;
    }
    let e_shoff = read_u64_le(data, 0x28)? as usize;
    let e_shentsize = read_u16_le(data, 0x3A)? as usize;
    let e_shnum = read_u16_le(data, 0x3C)? as usize;
    let e_shstrndx = read_u16_le(data, 0x3E)? as usize;
    if e_shentsize < 64 || e_shnum == 0 || e_shstrndx >= e_shnum {
        return None;
    }

    let shstr_hdr = e_shoff.checked_add(e_shstrndx.checked_mul(e_shentsize)?)?;
    let shstr_off = read_u64_le(data, shstr_hdr + 0x18)? as usize;
    let shstr_sz = read_u64_le(data, shstr_hdr + 0x20)? as usize;
    let shstr = data.get(shstr_off..shstr_off.checked_add(shstr_sz)?)?;

    for i in 0..e_shnum {
        let hdr = e_shoff.checked_add(i.checked_mul(e_shentsize)?)?;
        let sh_name = read_u32_le(data, hdr)? as usize;
        if cstr_at(shstr, sh_name) == Some(target) {
            let off = read_u64_le(data, hdr + 0x18)? as usize;
            let sz = read_u64_le(data, hdr + 0x20)? as usize;
            return data.get(off..off.checked_add(sz)?);
        }
    }
    None
}

/// Parse classic `__versions` (64-byte records: u64 crc + 56-byte NUL-terminated name)
/// and Linux 6.12+ `__version_ext_crcs` + `__version_ext_names` from an ELF64 `.ko`.
pub fn parse_ko_modversions(data: &[u8]) -> Vec<(String, u32)> {
    let mut out = Vec::new();
    if let Some(sec) = find_elf64_section(data, "__versions") {
        let mut off = 0usize;
        while off + 64 <= sec.len() {
            if let Some(crc64) = read_u64_le(sec, off) {
                let name_bytes = &sec[off + 8..off + 64];
                let end = name_bytes
                    .iter()
                    .position(|&b| b == 0)
                    .unwrap_or(name_bytes.len());
                if let Ok(name) = std::str::from_utf8(&name_bytes[..end]) {
                    if !name.is_empty() && crc64 != 0 {
                        out.push((name.to_string(), (crc64 & 0xffff_ffff) as u32));
                    }
                }
            }
            off += 64;
        }
    }
    // Extended modversions (CONFIG_EXTENDED_MODVERSIONS on Linux 6.12+)
    if let (Some(crcs), Some(names)) = (
        find_elf64_section(data, "__version_ext_crcs"),
        find_elf64_section(data, "__version_ext_names"),
    ) {
        let mut idx = 0usize;
        for name_bytes in names.split(|&b| b == 0) {
            if name_bytes.is_empty() {
                continue;
            }
            if let Some(crc) = read_u32_le(crcs, idx * 4) {
                if let Ok(name) = std::str::from_utf8(name_bytes) {
                    if crc != 0 {
                        out.push((name.to_string(), crc));
                    }
                }
            }
            idx += 1;
        }
    }
    out
}

/// Required GKI symbols imported by `src/cvchg.c`.
pub const REQUIRED_GKI_SYMS: &[&str] = &[
    "module_layout",
    "_printk",
    "memset",
    "memcpy",
    "register_kprobe",
    "unregister_kprobe",
    "__stack_chk_fail",
    "alt_cb_patch_nops",
    "kstrtoint",
    "param_ops_bool",
    "param_ops_int",
];

/// Kprobe target symbols in `oplus_chg_v2.ko`.
pub const OPLUS_CHG_V2_SYMS: &[&str] = &[
    "vote",
    "puc_strategy_get_data",
    "puc2_strategy_register",
    "oplus_ufcs_monitor_work",
    "oplus_pps_monitor_work",
    "oplus_ufcs_gauge_update_work",
    "oplus_pps_charge_allow_check",
    "oplus_chg_adsp_ufcs_pdo_set",
];

fn scan_vendor_gki_crcs(dirs: &[&Path]) -> (BTreeMap<String, u32>, usize, Option<String>) {
    let mut found: BTreeMap<String, u32> = BTreeMap::new();
    let mut scanned = 0usize;
    let mut sample_vermagic: Option<String> = None;

    for dir in dirs {
        let entries = match fs::read_dir(dir) {
            Ok(e) => e,
            Err(_) => continue,
        };
        for entry in entries.flatten() {
            if found.len() >= REQUIRED_GKI_SYMS.len() || scanned >= 200 {
                break;
            }
            let p = entry.path();
            if p.extension().and_then(|s| s.to_str()) != Some("ko") {
                continue;
            }
            // Cap single-file read at 32 MiB to keep recon fast and memory-safe
            let meta = match fs::metadata(&p) {
                Ok(m) if m.is_file() && m.len() <= 32 * 1024 * 1024 => m,
                _ => continue,
            };
            let _ = meta;
            let data = match fs::read(&p) {
                Ok(d) => d,
                Err(_) => continue,
            };
            scanned += 1;
            if sample_vermagic.is_none() {
                if let Some(sec) = find_elf64_section(&data, ".modinfo") {
                    for ent in sec.split(|&b| b == 0) {
                        if let Some(rest) = ent.strip_prefix(b"vermagic=") {
                            sample_vermagic = Some(String::from_utf8_lossy(rest).into_owned());
                            break;
                        }
                    }
                }
            }
            for (sym, crc) in parse_ko_modversions(&data) {
                if REQUIRED_GKI_SYMS.contains(&sym.as_str()) {
                    found.entry(sym).or_insert(crc);
                }
            }
        }
    }

    (found, scanned, sample_vermagic)
}

struct OplusChgV2Inspect {
    path: PathBuf,
    size: u64,
    syms: Vec<(&'static str, bool)>,
}

/// Check whether each target symbol name is defined (`st_shndx != 0`) in an ELF64 `.symtab`.
/// Uses `.symtab` + `.strtab` offsets rather than raw NUL-delimited scans so LLD tail-merged
/// strings (e.g. `oplus_ufcs_set_fcs_icl_vote\0` serving `vote`) are resolved accurately.
pub fn find_elf64_defined_symbols(data: &[u8], targets: &[&'static str]) -> Vec<(&'static str, bool)> {
    let mut found = vec![false; targets.len()];
    if let (Some(symtab), Some(strtab)) = (
        find_elf64_section(data, ".symtab"),
        find_elf64_section(data, ".strtab"),
    ) {
        let mut off = 0usize;
        while off + 24 <= symtab.len() {
            let st_name = read_u32_le(symtab, off).unwrap_or(0) as usize;
            let st_shndx = read_u16_le(symtab, off + 6).unwrap_or(0);
            if st_shndx != 0 && st_name != 0 {
                if let Some(name) = cstr_at(strtab, st_name) {
                    for (idx, &t) in targets.iter().enumerate() {
                        if !found[idx] && name == t {
                            found[idx] = true;
                        }
                    }
                }
            }
            off += 24;
        }
    }
    targets.iter().copied().zip(found).collect()
}

fn inspect_oplus_chg_v2(dirs: &[&Path]) -> Option<OplusChgV2Inspect> {
    for dir in dirs {
        let cand = dir.join("oplus_chg_v2.ko");
        if !cand.is_file() {
            continue;
        }
        let sz = fs::metadata(&cand).map(|m| m.len()).unwrap_or(0);
        let mut buf = Vec::new();
        if let Ok(mut f) = File::open(&cand) {
            if sz <= 32 * 1024 * 1024 && f.read_to_end(&mut buf).is_ok() {
                let results = find_elf64_defined_symbols(&buf, OPLUS_CHG_V2_SYMS);
                return Some(OplusChgV2Inspect {
                    path: cand,
                    size: sz,
                    syms: results,
                });
            }
        }
    }
    None
}

/// Run read-only hardware & kernel reconnaissance (`cvchg recon`), returning a sanitized report.
pub fn run_recon(env: &SysEnv) -> String {
    let dev = DevicePolicy::resolve(env, 0);
    let osrel = read_trimmed(&env.osrelease_file).unwrap_or_else(|| "unknown".into());
    let brand = read_prop("ro.product.brand");
    let device_code = read_prop("ro.product.device");
    let platform = read_prop("ro.board.platform");
    let hardware = read_prop("ro.hardware");
    let android_rel = read_prop("ro.build.version.release");
    let display_id = read_prop("ro.build.display.id");

    let mut out = String::with_capacity(4096);
    out.push_str("# cvchg recon (read-only, sanitized — safe to attach to GitHub issue)\n\n");

    out.push_str("[IDENTITY]\n");
    out.push_str(&format!("model={}\n", dev.model));
    out.push_str(&format!("device={}\n", device_code));
    out.push_str(&format!("brand={}\n", brand));
    out.push_str(&format!("platform={}\n", platform));
    out.push_str(&format!("hardware={}\n", hardware));
    out.push_str(&format!("soc_vendor={}\n", dev.soc_vendor.as_str()));
    out.push_str(&format!("android_release={}\n", android_rel));
    out.push_str(&format!("display_id={}\n", display_id));
    out.push_str(&format!("osrelease={}\n", osrel));
    out.push_str(&format!("kmi_key={}\n", dev.kmi_key));
    out.push_str(&format!("profile_match={}\n", dev.profile_label));
    out.push_str(&format!(
        "platform_support={}\n\n",
        match check_platform_support(env) {
            Ok(()) => "ok".to_string(),
            Err(e) => format!("unsupported ({})", e),
        }
    ));

    out.push_str("[TOPOLOGY_AND_FV]\n");
    out.push_str(&format!(
        "cell_series={} (source={})\n",
        dev.cell_series.as_u8(),
        dev.cell_series_source
    ));
    match probe_cell_series_from_dt(env) {
        Some((n, p)) => out.push_str(&format!("dt_oplus_batt_num={} ({})\n", n, p.display())),
        None => out.push_str("dt_oplus_batt_num=NA\n"),
    }
    for f in &[
        "voltage_max_design",
        "voltage_max",
        "constant_charge_voltage_max",
        "charge_full_design",
        "voltage_now",
        "current_now",
    ] {
        let val = read_trimmed(&env.ps_batt_dir.join(f)).unwrap_or_else(|| "NA".into());
        out.push_str(&format!("ps_battery_{}={}\n", f, val));
    }
    if let Some(b) = read_battery_log(env) {
        out.push_str(&format!(
            "blog_fv_mv={} blog_vbat_mv={} blog_ibat_ma={} blog_temp={} blog_soc={} blog_type={}\n",
            b.fv_mv, b.vbat_mv, b.ibat_ma, b.batt_temp, b.ui_soc, b.charge_type
        ));
    } else {
        out.push_str("blog=unavailable\n");
    }
    out.push_str(&format!(
        "detected_factory_fv_mv={}\n",
        dev.factory_fv
            .map(|v| v.0.to_string())
            .unwrap_or_else(|| "NA".into())
    ));
    out.push_str(&format!(
        "pps_no_ladder_clamp_mv={}\n",
        dev.pps_no_ladder_clamp.0
    ));
    out.push_str(&format!(
        "voocphy_support={}\n",
        probe_voocphy_support_from_dt(env)
            .map_or_else(|| "NA".to_string(), |v| v.to_string())
    ));
    out.push_str(&format!("svooc_cap_max_ma={}\n\n", dev.svooc_cap_max().0));

    out.push_str("[PATHS]\n");
    out.push_str(&format!("vot_dir={}\n", env.vot_dir.display()));
    out.push_str(&format!("batt_dir={}\n", env.batt_dir.display()));
    out.push_str(&format!("adp_file={} (exists={})\n", env.adp_file.display(), env.adp_file.is_file()));
    out.push_str(&format!("cpa_file={} (exists={})\n", env.cpa_file.display(), env.cpa_file.is_file()));
    out.push_str(&format!("plc_file={} (exists={})\n", env.plc_file.display(), env.plc_file.is_file()));
    out.push_str(&format!(
        "usb_online_file={} (exists={})\n",
        env.usb_online_file.display(),
        env.usb_online_file.is_file()
    ));
    out.push_str(&format!(
        "shell_back_tz={}\n",
        find_shell_back_tz(env)
            .map(|p| p.display().to_string())
            .unwrap_or_else(|| "NA".into())
    ));
    if let Some(head) = read_trimmed(&env.head_file) {
        out.push_str(&format!("battery_log_head={}\n", head));
    }
    out.push('\n');

    out.push_str("[VOTABLES]\n");
    for &v in VOT_NODES
        .iter()
        .chain(["PLC_FORCE_BUCK", "WIRED_CHARGING_DISABLE"].iter())
    {
        let dir = env.vot_dir.join(v);
        if dir.is_dir() {
            let eff = read_full(&dir.join("status"))
                .and_then(|s| {
                    s.lines()
                        .find_map(|l| l.split("effective=").nth(1).map(|x| x.trim().to_string()))
                })
                .unwrap_or_else(|| "NA".into());
            out.push_str(&format!("{}=ok effective={}\n", v, eff));
        } else {
            out.push_str(&format!("{}=missing\n", v));
        }
    }
    if let Some(st) = read_full(&env.vot_dir.join("UFCS_CURR/status")) {
        for line in st.lines() {
            if line.contains("ADAPTER_IMAX_VOTER") {
                out.push_str(&format!("ufcs_adapter_imax_line={}\n", line.trim()));
            }
        }
    }
    out.push('\n');

    out.push_str("[KERNEL_HOOKS]\n");
    out.push_str(&format!("cvchg_loaded={}\n", u8::from(cvchg_loaded(env))));
    out.push_str(&format!(
        "selected_ko={:?}\n",
        select_ko_for_kernel(&env.mod_dir, &osrel)
    ));
    for p in &[
        "puc_stat",
        "full_stat",
        "warm_stat",
        "pdo_stat",
        "svooc_stat",
        "tfg_stat",
        "ufcs_raw_stat",
    ] {
        let v = read_trimmed(&env.cvchg_param_dir.join(p)).unwrap_or_else(|| "NA".into());
        out.push_str(&format!("{}={}\n", p, v));
    }
    out.push('\n');

    let ko_dirs = [
        Path::new("/vendor_dlkm/lib/modules"),
        Path::new("/vendor/lib/modules"),
    ];
    let (crcs, scanned, sample_vm) = scan_vendor_gki_crcs(&ko_dirs);
    out.push_str("[GKI_SYMBOL_CRCS]\n");
    out.push_str(&format!(
        "vendor_kos_scanned={} matched={}/{}\n",
        scanned,
        crcs.len(),
        REQUIRED_GKI_SYMS.len()
    ));
    if let Some(vm) = sample_vm {
        out.push_str(&format!("sample_vendor_vermagic={}\n", vm));
    }
    for &sym in REQUIRED_GKI_SYMS {
        if let Some(&crc) = crcs.get(sym) {
            out.push_str(&format!("{:#010x}\t{}\tvmlinux\tEXPORT_SYMBOL\n", crc, sym));
        } else {
            out.push_str(&format!("MISSING\t{}\n", sym));
        }
    }
    out.push('\n');

    out.push_str("[OPLUS_CHG_V2_SYMBOLS]\n");
    if let Some(info) = inspect_oplus_chg_v2(&ko_dirs) {
        out.push_str(&format!(
            "path={} size={}\n",
            info.path.display(),
            info.size
        ));
        for (sym, ok) in info.syms {
            out.push_str(&format!("{}={}\n", sym, if ok { "Y" } else { "N" }));
        }
    } else {
        out.push_str("oplus_chg_v2.ko=not_found\n");
    }

    out
}
