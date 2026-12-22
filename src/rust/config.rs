// SPDX-License-Identifier: GPL-2.0-only
// Configuration parsing, policy-driven validation/sanitization, atomic comment-preserving updates
// & unified multi-device template generation.
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

use std::collections::HashMap;
use std::fs;
#[cfg(test)]
use std::path::Path;

use crate::device::{DevicePolicy, MAX_SAFE_TEMP_01C};
use crate::sys::{
    parse_u64_strict, write_atomic, DirLock, SysEnv, SVOOC_CAP_MAX_LIMIT, UFCS_CAP_MAX,
};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConfError {
    pub code: &'static str,
    pub detail: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Config {
    pub thermal_target: i64,
    pub derate_floor_ma: i64,
    pub shell_temp_inject: u8,
    pub shell_temp_inject_val: i64,
    pub bypass_force_buck: u8,
    pub engage_max_temp: i64,
    pub engage_resume_temp: i64,
    pub ufcs_enable: u8,
    pub vooc_enable: u8,
    pub pps_enable: u8,
    /// SVOOC(14) acceleration switch (0=stock bypass, 1=enabled):
    /// - AP VOOCPHY devices: un-stepping + 100mA CC/CV + 49.5°C WARM + thermal PI + shell inject.
    /// - Qualcomm ADSP devices: pure-userspace `VOOC_CURR` thermal PI (anti-windup, non-increasing at SOC>=76%)
    ///   + `COOL_DOWN=0` + `svooc_warm_hook` 49.5°C + shell inject (preserves ADSP native cell voltage curve).
    pub svooc_cv_enable: u8,
    pub cap_max: i64,
    pub pps_cap_max: i64,
    pub svooc_cap_max: i64,
    pub soc_cv_only: i64,
    pub vbat_cv_only: i64,
    pub setpoint: i64,
    pub pps_setpoint: i64,
    pub volt_max: i64,
    pub warn_zone: i64,
    pub stop_zone: i64,
    pub hard_red: i64,
    pub failsafe: i64,
    pub full_hook_enable: u8,
    pub full_hook_max_temp: i64,
    pub ladder_hook_enable: u8,
    pub ladder_mv_margin: i64,
    pub failsafe_hold_ticks: i64,
    pub failsafe_recover_mv: i64,
    pub fv_target: i64,
    pub timer_reset_enable: u8,
    pub timer_reset_interval: i64,
    pub timer_reset_soc: i64,
    pub timer_reset_max: i64,
    pub timer_reset_pulse_ms: i64,
    pub timer_reset_vbat_margin: i64,
    pub max_reengage: i64,
    pub kp: i64,
    pub ki: i64,
    pub kd: i64,
    pub term_curr: i64,
    pub ramp_coarse_ma: i64,
    pub ramp_coarse_below_pct: i64,
    pub term_soc: i64,
    pub term_count: i64,
    pub gauge_rate: i64,
    pub votable_div: i64,
    /// Optional battery series override: 0 = auto (profile/sysfs), 1 = 1S, 2 = 2S.
    pub cell_series: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self::default_for(&DevicePolicy::op13_baseline())
    }
}

impl Config {
    /// Single source of truth for per-device default configuration derived from `DevicePolicy`.
    pub fn default_for(policy: &DevicePolicy) -> Self {
        let default_div = std::env::var("VOTABLE_DIV")
            .ok()
            .and_then(|s| parse_u64_strict(&s))
            .map(|v| v as i64)
            .filter(|&v| (1..=10).contains(&v))
            .unwrap_or(1);
        let engage_max = policy.default_engage_max_temp_01c().0;
        let engage_resume = policy.default_engage_resume_temp_01c().0;
        Self {
            thermal_target: 450,
            derate_floor_ma: 910,
            shell_temp_inject: 1,
            shell_temp_inject_val: 360,
            bypass_force_buck: 0,
            engage_max_temp: engage_max,
            engage_resume_temp: engage_resume,
            ufcs_enable: 1,
            vooc_enable: 1,
            pps_enable: 1,
            svooc_cv_enable: 0,
            cap_max: policy.cap_max.0,
            pps_cap_max: policy.pps_cap_max.0,
            svooc_cap_max: policy.svooc_cap_max().0,
            soc_cv_only: 85,
            vbat_cv_only: policy.setpoint.0,
            setpoint: policy.setpoint.0,
            pps_setpoint: policy.pps_setpoint.0,
            volt_max: policy.volt_max.0,
            warn_zone: policy.warn_zone.0,
            stop_zone: policy.stop_zone.0,
            hard_red: policy.hard_red.0,
            failsafe: policy.failsafe.0,
            full_hook_enable: 1,
            full_hook_max_temp: engage_max,
            ladder_hook_enable: 1,
            ladder_mv_margin: 15,
            failsafe_hold_ticks: 3,
            failsafe_recover_mv: policy.failsafe_recover.0,
            fv_target: policy.fv_default.0.max(policy.setpoint.0),
            timer_reset_enable: 1,
            timer_reset_interval: 180,
            timer_reset_soc: 80,
            timer_reset_max: 8,
            timer_reset_pulse_ms: 2000,
            timer_reset_vbat_margin: 25,
            max_reengage: 3,
            kp: 2,
            ki: 1,
            kd: 6,
            term_curr: 1100,
            ramp_coarse_ma: 500,
            ramp_coarse_below_pct: 100,
            term_soc: 100,
            term_count: 3,
            gauge_rate: 1000,
            votable_div: default_div,
            cell_series: 0,
        }
    }

    /// Manual validation tolerance upper bound for `PPS_SETPOINT` when `LADDER_HOOK_ENABLE != 1`.
    /// Permits up to +10 mV fine-tuning above `pps_no_ladder_clamp` (still >=10 mV below DTBO last level),
    /// capped by the device's calibrated `pps_setpoint`. Auto-sanitization strictly clamps to
    /// `policy.pps_no_ladder_clamp` without the +10 mV tolerance.
    pub const fn pps_no_ladder_validate_max(policy: &DevicePolicy) -> i64 {
        let tol = policy.pps_no_ladder_clamp.0 + 10;
        if tol < policy.pps_setpoint.0 {
            tol
        } else {
            policy.pps_setpoint.0
        }
    }
    pub fn set_var(&mut self, key: &str, val: &str) -> Result<(), ConfError> {
        let parse_bool = |v: &str| -> Result<u8, ConfError> {
            match v {
                "0" => Ok(0),
                "1" => Ok(1),
                _ => Err(ConfError {
                    code: "invalid_value",
                    detail: key.to_string(),
                }),
            }
        };
        let parse_num = |v: &str| -> Result<i64, ConfError> {
            if v.len() > 9 {
                return Err(ConfError {
                    code: "invalid_value",
                    detail: key.to_string(),
                });
            }
            parse_u64_strict(v)
                .map(|n| n as i64)
                .ok_or_else(|| ConfError {
                    code: "invalid_value",
                    detail: key.to_string(),
                })
        };

        match key {
            "UFCS_ENABLE" => self.ufcs_enable = parse_bool(val)?,
            "VOOC_ENABLE" => self.vooc_enable = parse_bool(val)?,
            "PPS_ENABLE" => self.pps_enable = parse_bool(val)?,
            "SVOOC_CV_ENABLE" => self.svooc_cv_enable = parse_bool(val)?,
            "TIMER_RESET_ENABLE" => self.timer_reset_enable = parse_bool(val)?,
            "FULL_HOOK_ENABLE" => self.full_hook_enable = parse_bool(val)?,
            "LADDER_HOOK_ENABLE" => self.ladder_hook_enable = parse_bool(val)?,
            "SHELL_TEMP_INJECT" => self.shell_temp_inject = parse_bool(val)?,
            "BYPASS_FORCE_BUCK" => self.bypass_force_buck = parse_bool(val)?,
            "THERMAL_TARGET" => self.thermal_target = parse_num(val)?,
            "DERATE_FLOOR_MA" => self.derate_floor_ma = parse_num(val)?,
            "SHELL_TEMP_INJECT_VAL" => self.shell_temp_inject_val = parse_num(val)?,
            "ENGAGE_MAX_TEMP" => self.engage_max_temp = parse_num(val)?,
            "ENGAGE_RESUME_TEMP" => self.engage_resume_temp = parse_num(val)?,
            "CAP_MAX" => self.cap_max = parse_num(val)?,
            "PPS_CAP_MAX" => self.pps_cap_max = parse_num(val)?,
            "SVOOC_CAP_MAX" => self.svooc_cap_max = parse_num(val)?,
            "SOC_CV_ONLY" => self.soc_cv_only = parse_num(val)?,
            "VBAT_CV_ONLY" => self.vbat_cv_only = parse_num(val)?,
            "SETPOINT" => self.setpoint = parse_num(val)?,
            "PPS_SETPOINT" => self.pps_setpoint = parse_num(val)?,
            "VOLT_MAX" => self.volt_max = parse_num(val)?,
            "WARN_ZONE" => self.warn_zone = parse_num(val)?,
            "STOP_ZONE" => self.stop_zone = parse_num(val)?,
            "HARD_RED" => self.hard_red = parse_num(val)?,
            "FAILSAFE" => self.failsafe = parse_num(val)?,
            "FAILSAFE_HOLD_TICKS" => self.failsafe_hold_ticks = parse_num(val)?,
            "FAILSAFE_RECOVER_MV" => self.failsafe_recover_mv = parse_num(val)?,
            "FV_TARGET" => self.fv_target = parse_num(val)?,
            "FULL_HOOK_MAX_TEMP" => self.full_hook_max_temp = parse_num(val)?,
            "LADDER_MV_MARGIN" => self.ladder_mv_margin = parse_num(val)?,
            "TIMER_RESET_INTERVAL" => self.timer_reset_interval = parse_num(val)?,
            "TIMER_RESET_SOC" => self.timer_reset_soc = parse_num(val)?,
            "TIMER_RESET_MAX" => self.timer_reset_max = parse_num(val)?,
            "TIMER_RESET_PULSE_MS" => self.timer_reset_pulse_ms = parse_num(val)?,
            "TIMER_RESET_VBAT_MARGIN" => self.timer_reset_vbat_margin = parse_num(val)?,
            "MAX_REENGAGE" => self.max_reengage = parse_num(val)?,
            "KP" => self.kp = parse_num(val)?,
            "KI" => self.ki = parse_num(val)?,
            "KD" => self.kd = parse_num(val)?,
            "TERM_CURR" => self.term_curr = parse_num(val)?,
            "TERM_SOC" => self.term_soc = parse_num(val)?,
            "RAMP_COARSE_MA" => self.ramp_coarse_ma = parse_num(val)?,
            "RAMP_COARSE_BELOW_PCT" => self.ramp_coarse_below_pct = parse_num(val)?,
            "TERM_COUNT" => self.term_count = parse_num(val)?,
            "GAUGE_RATE" => self.gauge_rate = parse_num(val)?,
            "VOTABLE_DIV" => self.votable_div = parse_num(val)?,
            "CELL_SERIES" => {
                let n = parse_num(val)?;
                if !(0..=2).contains(&n) {
                    return Err(ConfError {
                        code: "invalid_value",
                        detail: key.to_string(),
                    });
                }
                self.cell_series = n as u8;
            }
            _ => {
                return Err(ConfError {
                    code: "unknown_key",
                    detail: key.to_string(),
                });
            }
        }
        Ok(())
    }

    fn apply_raw_str(&mut self, content: &str, mut errors: Option<&mut Vec<String>>) {
        for (idx, raw) in content.lines().enumerate() {
            let line = raw.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            if let Some(eq) = line.find('=') {
                let k = line[..eq].trim();
                let v = line[eq + 1..].trim();
                if !k.is_empty() {
                    if let Err(e) = self.set_var(k, v) {
                        if let Some(ref mut errs) = errors {
                            errs.push(format!("line {} ({}={}): {}", idx + 1, k, v, e.code));
                        }
                    }
                }
            }
        }
    }

    pub fn parse_str_for(content: &str, policy: &DevicePolicy) -> Self {
        let mut cfg = Self::default_for(policy);
        cfg.apply_raw_str(content, None);
        cfg.sanitize_for(policy);
        cfg
    }

    #[cfg(test)]
    pub fn parse_file_for(path: &Path, policy: &DevicePolicy) -> Self {
        let content = fs::read_to_string(path).unwrap_or_default();
        Self::parse_str_for(&content, policy)
    }

    #[cfg(test)]
    pub fn parse_file(path: &Path) -> Self {
        Self::parse_file_for(path, &DevicePolicy::op13_baseline())
    }

    /// Policy-driven fallback clamping for hand-edited or migrated `cvchg.conf`.
    /// Clamps missing/out-of-range values to `policy` (never hardcodes OP13 4560 mV / 4480 mV / 500).
    pub fn sanitize_for(&mut self, policy: &DevicePolicy) {
        let max_engage_t = MAX_SAFE_TEMP_01C;
        let max_cap = policy.cap_max.0;
        let max_pps_cap = policy.pps_cap_max.0;

        if !(300..=max_engage_t).contains(&self.thermal_target) {
            self.thermal_target = 450;
        }
        if !(300..=2000).contains(&self.derate_floor_ma) {
            self.derate_floor_ma = 910;
        }
        if self.shell_temp_inject > 1 {
            self.shell_temp_inject = 1;
        }
        if !(350..=450).contains(&self.shell_temp_inject_val) {
            self.shell_temp_inject_val = 360;
        }
        if self.bypass_force_buck > 1 {
            self.bypass_force_buck = 0;
        }
        if self.engage_max_temp > max_engage_t || self.engage_max_temp < 350 {
            self.engage_max_temp = max_engage_t;
        }
        if self.engage_resume_temp < 300 || self.engage_resume_temp >= self.engage_max_temp {
            self.engage_resume_temp = (self.engage_max_temp - 20).max(300);
        }
        if !(500..=UFCS_CAP_MAX).contains(&self.cap_max) {
            self.cap_max = max_cap.clamp(500, UFCS_CAP_MAX);
        }
        if !(500..=max_pps_cap).contains(&self.pps_cap_max) {
            self.pps_cap_max = max_pps_cap;
        }
        if self.svooc_cv_enable > 1 || self.vooc_enable == 0 {
            self.svooc_cv_enable = 0;
        }
        if !(500..=SVOOC_CAP_MAX_LIMIT).contains(&self.svooc_cap_max) {
            self.svooc_cap_max = policy.svooc_cap_max().0;
        }
        if self.soc_cv_only > 100 {
            self.soc_cv_only = 85;
        }
        if !(4000..=4600).contains(&self.vbat_cv_only) {
            self.vbat_cv_only = policy.setpoint.0;
        }
        if !(4300..=4585).contains(&self.setpoint) {
            self.setpoint = policy.setpoint.0;
        }
        if !(4200..=4590).contains(&self.pps_setpoint) {
            self.pps_setpoint = policy.pps_setpoint.0;
        }
        if self.volt_max < self.setpoint || self.volt_max > 4600 {
            self.volt_max = (self.setpoint + 5).min(4600);
        }
        if self.stop_zone < 4201 || self.stop_zone >= self.setpoint {
            self.stop_zone = self.setpoint - 30;
        }
        if self.warn_zone < 4200 || self.warn_zone >= self.stop_zone {
            self.warn_zone = (self.stop_zone - 30).max(4200);
        }
        if self.failsafe_recover_mv < 3800 || self.failsafe_recover_mv > self.warn_zone {
            self.failsafe_recover_mv = policy.failsafe_recover.0.min(self.warn_zone);
        }
        if self.hard_red <= self.setpoint || self.hard_red > 4595 {
            self.hard_red = (self.setpoint + 10).min(4595);
        }
        if self.failsafe <= self.hard_red || self.failsafe > 4600 {
            self.failsafe = (self.hard_red + 5).min(4600);
        }
        if !(1..=10).contains(&self.failsafe_hold_ticks) {
            self.failsafe_hold_ticks = 3;
        }
        if !(4000..=4600).contains(&self.fv_target) {
            self.fv_target = self.setpoint;
        }
        if !(0..=40).contains(&self.ladder_mv_margin) {
            self.ladder_mv_margin = 15;
        }
        if !(300..=max_engage_t).contains(&self.full_hook_max_temp) {
            self.full_hook_max_temp = max_engage_t;
        }
        if !(0..=2000).contains(&self.ramp_coarse_ma) {
            self.ramp_coarse_ma = 500;
        }
        if !(0..=100).contains(&self.ramp_coarse_below_pct) {
            self.ramp_coarse_below_pct = 100;
        }
        if self.fv_target < self.setpoint {
            self.fv_target = self.setpoint;
        }
        // Without ladder_hook, strictly clamp out-of-range PPS_SETPOINT to exact device pps_no_ladder_clamp (no +10mV).
        let pps_val_max = Self::pps_no_ladder_validate_max(policy);
        if self.ladder_hook_enable != 1 && self.pps_setpoint > pps_val_max {
            self.pps_setpoint = policy.pps_no_ladder_clamp.0;
        }
        if !(30..=3600).contains(&self.timer_reset_interval) {
            self.timer_reset_interval = 180;
        }
        if !(1..=100).contains(&self.timer_reset_soc) {
            self.timer_reset_soc = 80;
        }
        if !(0..=20).contains(&self.timer_reset_max) {
            self.timer_reset_max = 8;
        }
        if !(1000..=5000).contains(&self.timer_reset_pulse_ms) {
            self.timer_reset_pulse_ms = 2000;
        }
        if !(0..=200).contains(&self.timer_reset_vbat_margin) {
            self.timer_reset_vbat_margin = 25;
        }
        if self.max_reengage > 10 {
            self.max_reengage = 3;
        }
        if self.kp > 100 {
            self.kp = 2;
        }
        if self.ki > 100 {
            self.ki = 1;
        }
        if self.kd > 100 {
            self.kd = 6;
        }
        if !(100..=3000).contains(&self.term_curr) {
            self.term_curr = 1100;
        }
        if !(90..=100).contains(&self.term_soc) {
            self.term_soc = 100;
        }
        if !(1..=10).contains(&self.term_count) {
            self.term_count = 3;
        }
        if !(100..=1000).contains(&self.gauge_rate) {
            self.gauge_rate = 1000;
        }
        if !(1..=10).contains(&self.votable_div) {
            self.votable_div = 1;
        }
        if self.cell_series > 2 {
            self.cell_series = 0;
        }
    }

    #[cfg(test)]
    pub fn sanitize(&mut self) {
        self.sanitize_for(&DevicePolicy::op13_baseline());
    }

    /// Fail-closed guard: prevents disabling all 3 fast-charge protocols simultaneously.
    /// Returns true if safe as-is, false if forced PPS_ENABLE=1.
    pub fn enforce_protocol_safety(&mut self) -> bool {
        if self.ufcs_enable == 0 && self.vooc_enable == 0 && self.pps_enable == 0 {
            self.pps_enable = 1;
            return false;
        }
        true
    }

    /// Warn if configured `SETPOINT` or `FV_TARGET` exceeds the device's FV baseline by >20 mV
    /// (e.g., an OP13 4560 mV config copied onto a 4470 mV phone).
    pub fn above_device_fv_warning(&self, policy: &DevicePolicy) -> Option<String> {
        let limit = policy.fv_default.0 + 20;
        if self.setpoint > limit || self.fv_target > limit {
            Some(format!(
                "CONF_ABOVE_DEVICE_FV model={} setpoint={} fv_target={} device_fv={} limit={}",
                policy.model, self.setpoint, self.fv_target, policy.fv_default.0, limit
            ))
        } else {
            None
        }
    }

    /// Strict policy-driven validation without mutating (used by WebUI `set_conf` and `check-conf`).
    pub fn validate_for(&self, policy: &DevicePolicy) -> Result<(), ConfError> {
        let err = |code: &'static str, detail: &str| {
            Err(ConfError {
                code,
                detail: detail.to_string(),
            })
        };
        let max_engage_t = MAX_SAFE_TEMP_01C;
        let max_pps_cap = policy.pps_cap_max.0;
        let pps_val_max = Self::pps_no_ladder_validate_max(policy);

        if self.ufcs_enable > 1 {
            return err("invalid_value", "UFCS_ENABLE");
        }
        if self.vooc_enable > 1 {
            return err("invalid_value", "VOOC_ENABLE");
        }
        if self.pps_enable > 1 {
            return err("invalid_value", "PPS_ENABLE");
        }
        if self.svooc_cv_enable > 1 {
            return err("invalid_value", "SVOOC_CV_ENABLE");
        }
        if self.vooc_enable == 0 && self.svooc_cv_enable == 1 {
            return err("svooc_cv_needs_vooc", "SVOOC_CV_ENABLE");
        }
        if self.ufcs_enable == 0 && self.vooc_enable == 0 && self.pps_enable == 0 {
            return err(
                "all_protocols_disabled",
                "UFCS_ENABLE,VOOC_ENABLE,PPS_ENABLE",
            );
        }
        if self.timer_reset_enable > 1 {
            return err("invalid_value", "TIMER_RESET_ENABLE");
        }
        if self.full_hook_enable > 1 {
            return err("invalid_value", "FULL_HOOK_ENABLE");
        }
        if self.ladder_hook_enable > 1 {
            return err("invalid_value", "LADDER_HOOK_ENABLE");
        }
        if self.shell_temp_inject > 1 {
            return err("invalid_value", "SHELL_TEMP_INJECT");
        }
        if self.bypass_force_buck > 1 {
            return err("invalid_value", "BYPASS_FORCE_BUCK");
        }
        if !(300..=max_engage_t).contains(&self.thermal_target) {
            return err("invalid_value", "THERMAL_TARGET");
        }
        if !(300..=2000).contains(&self.derate_floor_ma) {
            return err("invalid_value", "DERATE_FLOOR_MA");
        }
        if !(350..=450).contains(&self.shell_temp_inject_val) {
            return err("invalid_value", "SHELL_TEMP_INJECT_VAL");
        }
        if !(350..=max_engage_t).contains(&self.engage_max_temp)
            || self.engage_resume_temp < 300
            || self.engage_resume_temp >= self.engage_max_temp
        {
            return err("invalid_temp_bounds", "ENGAGE_TEMP");
        }
        if !(300..=max_engage_t).contains(&self.full_hook_max_temp) {
            return err("invalid_value", "FULL_HOOK_MAX_TEMP");
        }
        if !(500..=UFCS_CAP_MAX).contains(&self.cap_max) {
            return err("invalid_value", "CAP_MAX");
        }
        if !(500..=max_pps_cap).contains(&self.pps_cap_max) {
            return err("invalid_value", "PPS_CAP_MAX");
        }
        if !(500..=SVOOC_CAP_MAX_LIMIT).contains(&self.svooc_cap_max) {
            return err("invalid_value", "SVOOC_CAP_MAX");
        }
        if self.soc_cv_only > 100 || !(4000..=4600).contains(&self.vbat_cv_only) {
            return err("invalid_value", "CV_ONLY");
        }
        if !(4300..=4585).contains(&self.setpoint) {
            return err("invalid_value", "SETPOINT");
        }
        if !(4200..=4590).contains(&self.pps_setpoint) {
            return err("invalid_value", "PPS_SETPOINT");
        }
        if self.ladder_hook_enable != 1 && self.pps_setpoint > pps_val_max {
            return err("pps_sp_needs_ladder", "PPS_SETPOINT");
        }
        if self.volt_max < self.setpoint || self.volt_max > 4600 {
            return err("invalid_value", "VOLT_MAX");
        }
        if self.stop_zone < 4201 || self.stop_zone >= self.setpoint {
            return err("invalid_value", "STOP_ZONE");
        }
        if self.warn_zone < 4200 || self.warn_zone >= self.stop_zone {
            return err("invalid_value", "WARN_ZONE");
        }
        if self.hard_red <= self.setpoint || self.hard_red > 4595 {
            return err("invalid_value", "HARD_RED");
        }
        if self.failsafe <= self.hard_red || self.failsafe > 4600 {
            return err("invalid_value", "FAILSAFE");
        }
        if !(1..=10).contains(&self.failsafe_hold_ticks) {
            return err("invalid_value", "FAILSAFE_HOLD_TICKS");
        }
        if self.failsafe_recover_mv < 3800 || self.failsafe_recover_mv > self.warn_zone {
            return err("invalid_value", "FAILSAFE_RECOVER_MV");
        }
        if !(0..=40).contains(&self.ladder_mv_margin) {
            return err("invalid_value", "LADDER_MV_MARGIN");
        }
        if !(4000..=4600).contains(&self.fv_target) {
            return err("invalid_value", "FV_TARGET");
        }
        if self.fv_target < self.setpoint {
            return err("fv_lt_setpoint", "FV_TARGET");
        }
        if !(30..=3600).contains(&self.timer_reset_interval)
            || !(1..=100).contains(&self.timer_reset_soc)
            || !(0..=20).contains(&self.timer_reset_max)
            || !(1000..=5000).contains(&self.timer_reset_pulse_ms)
            || !(0..=200).contains(&self.timer_reset_vbat_margin)
        {
            return err("invalid_value", "TIMER_RESET");
        }
        if self.max_reengage > 10 {
            return err("invalid_value", "MAX_REENGAGE");
        }
        if self.kp > 100 || self.ki > 100 || self.kd > 100 {
            return err("invalid_value", "PID");
        }
        if !(100..=3000).contains(&self.term_curr)
            || !(90..=100).contains(&self.term_soc)
            || !(1..=10).contains(&self.term_count)
        {
            return err("invalid_value", "TERM");
        }
        if !(0..=2000).contains(&self.ramp_coarse_ma) {
            return err("invalid_value", "RAMP_COARSE_MA");
        }
        if !(0..=100).contains(&self.ramp_coarse_below_pct) {
            return err("invalid_value", "RAMP_COARSE_BELOW_PCT");
        }
        if !(100..=1000).contains(&self.gauge_rate) || !(1..=10).contains(&self.votable_div) {
            return err("invalid_value", "LOWLEVEL");
        }
        if self.cell_series > 2 {
            return err("invalid_value", "CELL_SERIES");
        }
        Ok(())
    }

    #[cfg(test)]
    pub fn validate(&self) -> Result<(), ConfError> {
        self.validate_for(&DevicePolicy::op13_baseline())
    }

    pub fn emit_cfg_kv(&self) -> String {
        let mut s = String::with_capacity(1152);
        let pairs: [(&str, i64); 48] = [
            ("CFG_THERMAL_TARGET", self.thermal_target),
            ("CFG_DERATE_FLOOR_MA", self.derate_floor_ma),
            ("CFG_SHELL_TEMP_INJECT", self.shell_temp_inject as i64),
            ("CFG_SHELL_TEMP_INJECT_VAL", self.shell_temp_inject_val),
            ("CFG_BYPASS_FORCE_BUCK", self.bypass_force_buck as i64),
            ("CFG_ENGAGE_MAX_TEMP", self.engage_max_temp),
            ("CFG_ENGAGE_RESUME_TEMP", self.engage_resume_temp),
            ("CFG_UFCS_ENABLE", self.ufcs_enable as i64),
            ("CFG_VOOC_ENABLE", self.vooc_enable as i64),
            ("CFG_PPS_ENABLE", self.pps_enable as i64),
            ("CFG_SVOOC_CV_ENABLE", self.svooc_cv_enable as i64),
            ("CFG_FULL_HOOK_ENABLE", self.full_hook_enable as i64),
            ("CFG_LADDER_HOOK_ENABLE", self.ladder_hook_enable as i64),
            ("CFG_CAP_MAX", self.cap_max),
            ("CFG_PPS_CAP_MAX", self.pps_cap_max),
            ("CFG_SVOOC_CAP_MAX", self.svooc_cap_max),
            ("CFG_SOC_CV_ONLY", self.soc_cv_only),
            ("CFG_VBAT_CV_ONLY", self.vbat_cv_only),
            ("CFG_SETPOINT", self.setpoint),
            ("CFG_PPS_SETPOINT", self.pps_setpoint),
            ("CFG_VOLT_MAX", self.volt_max),
            ("CFG_WARN_ZONE", self.warn_zone),
            ("CFG_STOP_ZONE", self.stop_zone),
            ("CFG_HARD_RED", self.hard_red),
            ("CFG_FAILSAFE", self.failsafe),
            ("CFG_FAILSAFE_HOLD_TICKS", self.failsafe_hold_ticks),
            ("CFG_FAILSAFE_RECOVER_MV", self.failsafe_recover_mv),
            ("CFG_FV_TARGET", self.fv_target),
            ("CFG_TIMER_RESET_ENABLE", self.timer_reset_enable as i64),
            ("CFG_TIMER_RESET_INTERVAL", self.timer_reset_interval),
            ("CFG_TIMER_RESET_SOC", self.timer_reset_soc),
            ("CFG_TIMER_RESET_MAX", self.timer_reset_max),
            ("CFG_TIMER_RESET_PULSE_MS", self.timer_reset_pulse_ms),
            ("CFG_TIMER_RESET_VBAT_MARGIN", self.timer_reset_vbat_margin),
            ("CFG_MAX_REENGAGE", self.max_reengage),
            ("CFG_KP", self.kp),
            ("CFG_KI", self.ki),
            ("CFG_KD", self.kd),
            ("CFG_TERM_CURR", self.term_curr),
            ("CFG_TERM_SOC", self.term_soc),
            ("CFG_TERM_COUNT", self.term_count),
            ("CFG_FULL_HOOK_MAX_TEMP", self.full_hook_max_temp),
            ("CFG_LADDER_MV_MARGIN", self.ladder_mv_margin),
            ("CFG_RAMP_COARSE_MA", self.ramp_coarse_ma),
            ("CFG_RAMP_COARSE_BELOW_PCT", self.ramp_coarse_below_pct),
            ("CFG_GAUGE_RATE", self.gauge_rate),
            ("CFG_VOTABLE_DIV", self.votable_div),
            ("CFG_CELL_SERIES", self.cell_series as i64),
        ];
        for (k, v) in pairs {
            s.push_str(k);
            s.push('=');
            s.push_str(&v.to_string());
            s.push('\n');
        }
        s
    }
}

fn is_upper_ident(s: &str) -> bool {
    let mut chars = s.chars();
    match chars.next() {
        Some(c) if c.is_ascii_uppercase() => {}
        _ => return false,
    }
    chars.all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_')
}

/// Atomic synced comment-preserving in-place updater for cvchg.conf.
/// Caller holds or acquires conf_lock; if `already_locked` is false, acquires lock internally.
pub fn conf_update_keys(env: &SysEnv, pairs: &[String], already_locked: bool) -> bool {
    if pairs.is_empty() {
        return true;
    }
    let _lock = if already_locked {
        None
    } else {
        match DirLock::acquire(env.conf_lock_dir(), 40) {
            Some(l) => Some(l),
            None => return false,
        }
    };

    let mut order: Vec<String> = Vec::new();
    let mut upd: HashMap<String, String> = HashMap::new();
    let mut cmt: HashMap<String, String> = HashMap::new();

    for arg in pairs {
        if let Some(spec) = arg.strip_prefix('!') {
            if let Some(eq) = spec.find('=') {
                let k = spec[..eq].to_string();
                let v = spec[eq + 1..].to_string();
                upd.remove(&k);
                cmt.insert(k, v);
            }
        } else if let Some(eq) = arg.find('=') {
            let k = arg[..eq].to_string();
            let v = arg[eq + 1..].to_string();
            if !upd.contains_key(&k) {
                order.push(k.clone());
            }
            cmt.remove(&k);
            upd.insert(k, v);
        }
    }

    let existing = fs::read_to_string(&env.conf_path).unwrap_or_default();
    let lines: Vec<String> = existing
        .lines()
        .map(|l| l.strip_suffix('\r').unwrap_or(l).to_string())
        .collect();

    let mut line_key: Vec<Option<String>> = vec![None; lines.len()];
    let mut line_act: Vec<bool> = vec![false; lines.len()];
    let mut act_idx: HashMap<String, usize> = HashMap::new();
    let mut cmt_idx: HashMap<String, usize> = HashMap::new();

    for (i, raw) in lines.iter().enumerate() {
        let s = raw.trim_start();
        if let Some(after_hash) = s.strip_prefix('#') {
            let rest = after_hash.trim_start();
            if let Some(eq) = rest.find('=') {
                let k = rest[..eq].trim();
                if is_upper_ident(k) {
                    line_key[i] = Some(k.to_string());
                    line_act[i] = false;
                    cmt_idx.entry(k.to_string()).or_insert(i);
                }
            }
        } else if let Some(eq) = s.find('=') {
            let k = s[..eq].trim();
            if is_upper_ident(k) {
                line_key[i] = Some(k.to_string());
                line_act[i] = true;
                act_idx.insert(k.to_string(), i);
            }
        }
    }

    let mut target: HashMap<String, usize> = HashMap::new();
    for k in upd.keys().chain(cmt.keys()) {
        if let Some(&idx) = act_idx.get(k) {
            target.insert(k.clone(), idx);
        } else if let Some(&idx) = cmt_idx.get(k) {
            target.insert(k.clone(), idx);
        }
    }

    let mut out = String::with_capacity(existing.len() + 256);
    let mut emitted: HashMap<String, bool> = HashMap::new();
    for (i, raw) in lines.iter().enumerate() {
        if let Some(ref k) = line_key[i] {
            if let Some(val) = upd.get(k) {
                if target.get(k).copied() == Some(i) {
                    out.push_str(k);
                    out.push('=');
                    out.push_str(val);
                    out.push('\n');
                    emitted.insert(k.clone(), true);
                } else if line_act[i] {
                    out.push_str("# ");
                    out.push_str(raw);
                    out.push('\n');
                } else {
                    out.push_str(raw);
                    out.push('\n');
                }
                continue;
            }
            if let Some(val) = cmt.get(k) {
                if target.get(k).copied() == Some(i) || line_act[i] {
                    out.push_str("# ");
                    out.push_str(k);
                    out.push('=');
                    out.push_str(val);
                    out.push('\n');
                } else {
                    out.push_str(raw);
                    out.push('\n');
                }
                continue;
            }
        }
        out.push_str(raw);
        out.push('\n');
    }

    for k in &order {
        if let Some(val) = upd.get(k) {
            if !emitted.contains_key(k) {
                out.push_str(k);
                out.push('=');
                out.push_str(val);
                out.push('\n');
            }
        }
    }

    if out.is_empty() {
        return false;
    }
    write_atomic(&env.conf_path, &out, 0o644, true).is_ok()
}

fn parse_cell_series_from_str(content: &str) -> u8 {
    let mut series = 0u8;
    for raw in content.lines() {
        let line = raw.split('#').next().unwrap_or("").trim();
        if let Some((k, v)) = line.split_once('=') {
            if k.trim() == "CELL_SERIES" {
                if let Some(n) = parse_u64_strict(v.trim()) {
                    if n <= 2 {
                        series = n as u8;
                    }
                }
            }
        }
    }
    series
}

/// Load `cvchg.conf` and resolve `DevicePolicy` in one coherent pass (respecting `CELL_SERIES` override).
pub fn load_config_and_policy(env: &SysEnv) -> (Config, DevicePolicy) {
    let raw = fs::read_to_string(&env.conf_path).unwrap_or_default();
    let series_ov = parse_cell_series_from_str(&raw);
    let policy = DevicePolicy::resolve(env, series_ov);
    let cfg = Config::parse_str_for(&raw, &policy);
    (cfg, policy)
}

/// Read-only safety validation for `cvchg check-conf` (never modifies `cvchg.conf`).
/// Returns `(0, ok_line)` when clean, `(1, warnings)` when validation/FV safety issues are found,
/// or `(2, error)` if the config file is missing/unreadable.
pub fn check_conf_file(env: &SysEnv) -> (i32, String) {
    if !env.conf_path.is_file() {
        return (
            2,
            format!("check-conf error: missing {}\n", env.conf_path.display()),
        );
    }
    let raw = match fs::read_to_string(&env.conf_path) {
        Ok(s) => s,
        Err(e) => {
            return (
                2,
                format!(
                    "check-conf error: cannot read {} ({})\n",
                    env.conf_path.display(),
                    e
                ),
            );
        }
    };

    let series_ov = parse_cell_series_from_str(&raw);
    let policy = DevicePolicy::resolve(env, series_ov);
    let mut cfg = Config::default_for(&policy);
    let mut parse_errors: Vec<String> = Vec::new();
    cfg.apply_raw_str(&raw, Some(&mut parse_errors));

    let val_err = cfg.validate_for(&policy).err();
    let fv_warn = cfg.above_device_fv_warning(&policy);

    if parse_errors.is_empty() && val_err.is_none() && fv_warn.is_none() {
        return (
            0,
            format!(
                "check-conf ok: model={} series={} profile={} setpoint={}mV pps_setpoint={}mV device_fv={}mV max_temp={}\n",
                policy.model,
                policy.cell_series.as_str(),
                policy.profile_label,
                cfg.setpoint,
                cfg.pps_setpoint,
                policy.fv_default.0,
                cfg.engage_max_temp
            ),
        );
    }

    let mut out = String::new();
    for pe in &parse_errors {
        out.push_str(&format!("WARN parse: {}\n", pe));
    }
    if let Some(e) = val_err {
        out.push_str(&format!(
            "WARN validate: code={} detail={} (model={} device_fv={}mV pps_clamp={}mV pps_cap_max={}mA max_temp={})\n",
            e.code,
            e.detail,
            policy.model,
            policy.fv_default.0,
            policy.pps_no_ladder_clamp.0,
            policy.pps_cap_max.0,
            policy.default_engage_max_temp_01c().0
        ));
    }
    if let Some(w) = fv_warn {
        out.push_str(&format!("WARN {}\n", w));
    }
    (1, out)
}

/// Unified single-template renderer for ALL devices (calibrated or unknown auto-detected).
/// Emits complete commented sections and explicit hook switches strictly derived from `DevicePolicy`.
pub fn render_default_conf_for_policy(policy: &DevicePolicy) -> String {
    let cfg = Config::default_for(policy);
    let pps_val_max = Config::pps_no_ladder_validate_max(policy);
    let series_str = policy.cell_series.as_str();
    let over_high = policy.over_high_temp.0;
    let max_t = policy.default_engage_max_temp_01c().0;

    format!(
        "# cvchg 配置（{} / {} / profile={} / 标定 FV={}mV — Rust 统一多机型恒压充电控制器）\n\
         # 说明：默认接管 UFCS(15) 与 PPS(8) 恒压/闭环温控调流；SVOOC(14) 默认旁路交还原厂，\n\
         #       AP VOOCPHY 机型（非高通 ADSP）可按需启用下方实验开关 SVOOC_CV_ENABLE=1。\n\
         # 修改后通常 1~2s 热重载生效（通过 WebUI 保存自动同步）；\n\
         # 协议开关（UFCS_ENABLE / VOOC_ENABLE / PPS_ENABLE）切换后需物理重新拔插充电器生效，三者不可全关。\n\
         \n\
         # ---- 智能温控（闭环）：将充电中的电池温度稳定在 THERMAL_TARGET ----\n\
         # 按滑动窗口归一化温升速率计算预测温度，温和提前收放电流上限（不交出控制权）。\n\
         # THERMAL_TARGET: 目标温度（0.1°C；450=45.0°C；本机范围 300..{max_t}）\n\
         THERMAL_TARGET={thermal_target}\n\
         # DERATE_FLOOR_MA={derate_floor_ma}  # 温控允许的最低电流上限（mA；范围 300..2000）\n\
         \n\
         # ---- 协议使能开关（三者不可全关；切换后需重新拔插充电器生效）----\n\
         UFCS_ENABLE={ufcs_enable}\n\
         VOOC_ENABLE={vooc_enable}\n\
         PPS_ENABLE={pps_enable}\n\
         # SVOOC(14) 加速开关（默认 0 旁路原厂；AP 机型=去阶梯+100mA恒压+49.5°C温区；ADSP 机型=VOOC_CURR闭环温控+49.5°C温区+壳温协同）\n\
         # SVOOC_CV_ENABLE={svooc_cv_enable}\n\
         \n\
         # ---- 壳温注入（默认开启 + 温控门控；仅写 shell_back/emul_temp，高温/拔线/退出自动写 0 还原）----\n\
         # UFCS/PPS 电芯 >=37.0°C 自动介入（<=35.0°C 释放），SVOOC >=33.0°C 介入（<=31.5°C 释放），\n\
         # 规避高功率升温期壳温正偏撞破系统温区掉 5V；下限 350 满足内核 |壳温-电芯温|<=14.9°C 校验。\n\
         # SHELL_TEMP_INJECT={shell_temp_inject}\n\
         # SHELL_TEMP_INJECT_VAL={shell_temp_inject_val}  # 注入壳温（0.1°C；360=36.0°C；范围 350..450）\n\
         \n\
         # ---- 系统旁路供电增强（可选，默认关闭；仅影响 ColorOS 旁路充电，不影响正常快充）----\n\
         # 1=向 PLC_FORCE_BUCK 投票强制旁路走 5V Buck 0W 真断充（避免三方 UFCS/PPS 在 <=95% 电量走 CP 策略继续慢充）；\n\
         # 代价：旁路期间输入功率上限约 5V/2A(10W)，高负载游戏可能小幅掉电。\n\
         # BYPASS_FORCE_BUCK={bypass_force_buck}\n\
         \n\
         # ---- 高温退回原厂（滞回窗口；单位 0.1°C；本机原厂 OVER_HIGH={over_high}，安全上限 {max_t}）----\n\
         ENGAGE_MAX_TEMP={engage_max_temp}\n\
         ENGAGE_RESUME_TEMP={engage_resume_temp}\n\
         \n\
         # ---- 协议电流上限 & 重接管（UFCS<=CAP_MAX，PPS<=PPS_CAP_MAX，SVOOC<=SVOOC_CAP_MAX，三者独立）----\n\
         # UFCS 依 ADAPTER_IMAX_VOTER 与实测功率动态封顶（11V 总线 IBUS 口径，本机 DTBO 默认 {cap_max}）。\n\
         CAP_MAX={cap_max}\n\
         PPS_CAP_MAX={pps_cap_max}\n\
         # SVOOC_CAP_MAX={svooc_cap_max}  # AP VOOCPHY SVOOC 11V 总线 IBUS 上限（500..12700，与低 UFCS 机型的 CAP_MAX 解耦）\n\
         # MAX_REENGAGE={max_reengage}\n\
         \n\
         # ---- 恒压目标与过压保护（单芯 mV；本机拓扑 {series_str}，标定 FV={fv_def}mV，无钩子 PPS 安全钳位={pps_clamp}mV）----\n\
         SOC_CV_ONLY={soc_cv_only}\n\
         VBAT_CV_ONLY={vbat_cv_only}\n\
         SETPOINT={setpoint}\n\
         # 三方 PPS 目标（开启 LADDER_HOOK_ENABLE=1 时可达 {pps_setpoint}mV；关闭时校验上限 <={pps_val_max}mV，自动清洗钳位 {pps_clamp}mV）\n\
         PPS_SETPOINT={pps_setpoint}\n\
         VOLT_MAX={volt_max}\n\
         WARN_ZONE={warn_zone}\n\
         STOP_ZONE={stop_zone}\n\
         HARD_RED={hard_red}\n\
         FAILSAFE={failsafe}\n\
         FAILSAFE_HOLD_TICKS={failsafe_hold_ticks}\n\
         FAILSAFE_RECOVER_MV={failsafe_recover_mv}\n\
         # FV_MAX 写入值（必须 >= SETPOINT）\n\
         FV_TARGET={fv_target}\n\
         \n\
         # ---- 内核钩子（需加载 cvchg.ko；仅 ENGAGE 接管期、非高温、非 failsafe 时由控制器热同步置 1）----\n\
         # 1=接管期拦截内核 CHG_FULL_VOTER/CHG_FULL_COOL_VOTER/CHG_FULL_WARM_VOTER 满充票\n\
         FULL_HOOK_ENABLE={full_hook_enable}\n\
         # 钩子温度安全阀（0.1°C；>=此值立即关钩子，范围 300..{max_t}）\n\
         FULL_HOOK_MAX_TEMP={full_hook_max_temp}\n\
         # 1=接管期改写三方 PPS/UFCS 阶梯曲线末档 target_vbat\n\
         LADDER_HOOK_ENABLE={ladder_hook_enable}\n\
         # LADDER_MV_MARGIN={ladder_mv_margin}    # 阶梯末档 = min(eff_setpoint + margin, FAILSAFE-5)（钳在 4400..4590）\n\
         \n\
         # ---- Timer Reset 按需伪插拔（仅 UFCS 有效，禁止对 PPS 触发）----\n\
         # 触发前先撤 UFCS_CURR 并临时置 VOOC_DISABLE=1（结束后恢复），防双协议头切 SVOOC。\n\
         # TIMER_RESET_ENABLE={timer_reset_enable}\n\
         # TIMER_RESET_INTERVAL={timer_reset_interval}\n\
         # TIMER_RESET_SOC={timer_reset_soc}\n\
         # TIMER_RESET_MAX={timer_reset_max}\n\
         # TIMER_RESET_PULSE_MS={timer_reset_pulse_ms}\n\
         # TIMER_RESET_VBAT_MARGIN={timer_reset_vbat_margin}\n\
         \n\
         # ---- 起始粗调爬升 ----\n\
         # 目标电流低于 cap 的 RAMP_COARSE_BELOW_PCT% 且端压低于预警区时走粗调爬升（远低压全速 RAMP_COARSE_MA，接近预警区自动收半步）。\n\
         # RAMP_COARSE_MA={ramp_coarse_ma}\n\
         # RAMP_COARSE_BELOW_PCT={ramp_coarse_below_pct}\n\
         \n\
         # ---- 进阶控制参数（PID / 满充终止 / 底层频率 / 拓扑）----\n\
         # KP={kp}\n\
         # KI={ki}\n\
         # KD={kd}\n\
         # TERM_CURR={term_curr}\n\
         # TERM_SOC={term_soc}\n\
         # TERM_COUNT={term_count}\n\
         # GAUGE_RATE={gauge_rate}\n\
         # VOTABLE_DIV={votable_div}\n\
         # 0=自动探测(推荐), 1=单电芯(1S), 2=双电芯(2S)\n\
         CELL_SERIES={cell_series}\n",
        policy.model,
        series_str,
        policy.profile_label,
        policy.fv_default.0,
        thermal_target = cfg.thermal_target,
        derate_floor_ma = cfg.derate_floor_ma,
        ufcs_enable = cfg.ufcs_enable,
        vooc_enable = cfg.vooc_enable,
        pps_enable = cfg.pps_enable,
        svooc_cv_enable = cfg.svooc_cv_enable,
        shell_temp_inject = cfg.shell_temp_inject,
        shell_temp_inject_val = cfg.shell_temp_inject_val,
        bypass_force_buck = cfg.bypass_force_buck,
        over_high = over_high,
        max_t = max_t,
        engage_max_temp = cfg.engage_max_temp,
        engage_resume_temp = cfg.engage_resume_temp,
        cap_max = cfg.cap_max,
        pps_cap_max = cfg.pps_cap_max,
        svooc_cap_max = cfg.svooc_cap_max,
        max_reengage = cfg.max_reengage,
        series_str = series_str,
        fv_def = policy.fv_default.0,
        pps_clamp = policy.pps_no_ladder_clamp.0,
        soc_cv_only = cfg.soc_cv_only,
        vbat_cv_only = cfg.vbat_cv_only,
        setpoint = cfg.setpoint,
        pps_setpoint = cfg.pps_setpoint,
        pps_val_max = pps_val_max,
        volt_max = cfg.volt_max,
        warn_zone = cfg.warn_zone,
        stop_zone = cfg.stop_zone,
        hard_red = cfg.hard_red,
        failsafe = cfg.failsafe,
        failsafe_hold_ticks = cfg.failsafe_hold_ticks,
        failsafe_recover_mv = cfg.failsafe_recover_mv,
        fv_target = cfg.fv_target,
        full_hook_enable = cfg.full_hook_enable,
        full_hook_max_temp = cfg.full_hook_max_temp,
        ladder_hook_enable = cfg.ladder_hook_enable,
        ladder_mv_margin = cfg.ladder_mv_margin,
        timer_reset_enable = cfg.timer_reset_enable,
        timer_reset_interval = cfg.timer_reset_interval,
        timer_reset_soc = cfg.timer_reset_soc,
        timer_reset_max = cfg.timer_reset_max,
        timer_reset_pulse_ms = cfg.timer_reset_pulse_ms,
        timer_reset_vbat_margin = cfg.timer_reset_vbat_margin,
        ramp_coarse_ma = cfg.ramp_coarse_ma,
        ramp_coarse_below_pct = cfg.ramp_coarse_below_pct,
        kp = cfg.kp,
        ki = cfg.ki,
        kd = cfg.kd,
        term_curr = cfg.term_curr,
        term_soc = cfg.term_soc,
        term_count = cfg.term_count,
        gauge_rate = cfg.gauge_rate,
        votable_div = cfg.votable_div,
        cell_series = cfg.cell_series,
    )
}

pub fn conf_write_default_for_policy(
    env: &SysEnv,
    policy: &DevicePolicy,
    already_locked: bool,
) -> bool {
    let _lock = if already_locked {
        None
    } else {
        match DirLock::acquire(env.conf_lock_dir(), 40) {
            Some(l) => Some(l),
            None => return false,
        }
    };
    let content = render_default_conf_for_policy(policy);
    write_atomic(&env.conf_path, &content, 0o644, true).is_ok()
}

pub fn conf_write_default(env: &SysEnv, already_locked: bool) -> bool {
    let policy = DevicePolicy::resolve(env, 0);
    conf_write_default_for_policy(env, &policy, already_locked)
}
