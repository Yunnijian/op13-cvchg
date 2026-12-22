// SPDX-License-Identifier: GPL-2.0-only
// Power-to-current cap calculation for UFCS(15), PPS(8), and AP-VOOCPHY SVOOC(14).
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

use crate::control::thresholds::read_ufcs_raw_stat;
use crate::sys::{read_adapter_imax, SysEnv, SVOOC_CAP_MAX_LIMIT, UFCS_CAP_MAX};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProtoCap {
    pub max_cap_ma: i64,
    pub power_mw: i64,
    pub cap_ma: i64,
}

/// Strictly monotonic 11V-bus current lookup table from adapter power (mW).
pub fn cap_from_power(mw: i64) -> i64 {
    if mw <= 0 {
        return 0;
    }
    let w = (mw + 500) / 1000;
    match w {
        18 => 1636,
        20 => 1818,
        25 => 2272,
        30 => 2727,
        33 => 3000,
        40 => 3636,
        44 => 4000,
        45 => 4090,
        50 => 4545,
        55 => 5000,
        65 => 5909,
        67 => 6090,
        75 => 6818,
        80 => 7300,
        88 => 8000,
        100 => 9100,
        120 => 10909,
        150 => 13636,
        _ => mw / 11,
    }
}

pub fn proto_max_cap_full(
    chgtype: i64,
    cap_max: i64,
    pps_cap_max: i64,
    svooc_cap_max: i64,
) -> i64 {
    let mut m = if cap_max > 0 { cap_max } else { UFCS_CAP_MAX };
    match chgtype {
        8 => {
            let pps_m = if pps_cap_max > 0 {
                pps_cap_max
            } else {
                m.min(5000)
            };
            m = pps_m.min(5000);
        }
        15 => {
            m = m.min(UFCS_CAP_MAX);
        }
        14 => {
            let sv_m = if svooc_cap_max > 0 {
                svooc_cap_max
            } else {
                m
            };
            m = sv_m.min(SVOOC_CAP_MAX_LIMIT);
        }
        _ => {}
    }
    m
}

/// Desired kernel `svooc_init_cap_ma` (0 = disabled; 300..=12700 mA quantized to 100 mA wire steps).
/// Single source of truth shared by `service.rs` pre-arming and `control/engine.rs` live reconciliation.
pub const fn desired_svooc_init_cap_ma(
    svooc_cv_enable: u8,
    vooc_enable: u8,
    has_ap_voocphy: bool,
    svooc_cap_max: i64,
    policy_svooc_cap_ma: i64,
) -> i64 {
    if svooc_cv_enable == 1 && vooc_enable == 1 && has_ap_voocphy {
        let raw = if svooc_cap_max > 0 {
            svooc_cap_max
        } else {
            policy_svooc_cap_ma
        };
        let clamped = if raw > SVOOC_CAP_MAX_LIMIT {
            SVOOC_CAP_MAX_LIMIT
        } else {
            raw
        };
        if clamped >= 300 {
            (clamped / 100) * 100
        } else {
            0
        }
    } else {
        0
    }
}

/// Compute effective 11V-bus current cap for the active protocol (UFCS/PPS/SVOOC).
/// Guardrail for UFCS(15): clamps by ADAPTER_IMAX_VOTER (<=100W: any positive vote;
/// above 100W: votes >9100 mA to avoid stale 100W DT caps pinning 120W/150W adapters),
/// safely unlocks >9100 mA on 100W-DTBO devices (e.g. OP13 + 150W adapter) ONLY when
/// `power_mw >= 100_000`, read-only `ufcs_raw_imax > 9100`, and user raised `CAP_MAX`,
/// and hard-caps at UFCS_CAP_MAX (13700 mA).
/// Guardrail for PPS(8): uses `pps_cap_max` (decoupled from low-UFCS `cap_max`),
/// hard-caps at 5000 mA (falling back to `cap_max.min(5000)` only when `pps_cap_max <= 0`).
/// Guardrail for SVOOC(14): uses `svooc_cap_max` (decoupled from low-UFCS `cap_max`),
/// hard-caps at SVOOC_CAP_MAX_LIMIT (12700 mA), and quantizes to 100 mA wire steps.
#[allow(clippy::too_many_arguments)]
pub fn cap_for_proto_full(
    chgtype: i64,
    adp_mw: i64,
    cpa_mw: i64,
    cap_max: i64,
    pps_cap_max: i64,
    svooc_cap_max: i64,
    adapter_imax: i64,
    ufcs_raw_imax: i64,
) -> Option<ProtoCap> {
    let max_cap_ma = proto_max_cap_full(chgtype, cap_max, pps_cap_max, svooc_cap_max);
    if adp_mw <= 0 || cpa_mw <= 0 {
        return None;
    }
    let power_mw = adp_mw.min(cpa_mw);
    let mut cap = cap_from_power(power_mw);
    if cap > max_cap_ma {
        cap = max_cap_ma;
    }
    if chgtype == 15 {
        if power_mw <= 100_000 {
            if adapter_imax > 0 && cap > adapter_imax {
                cap = adapter_imax;
            }
            if power_mw >= 100_000
                && ufcs_raw_imax > 9100
                && ufcs_raw_imax > cap
                && max_cap_ma > cap
            {
                cap = ufcs_raw_imax.min(max_cap_ma);
            }
        } else if adapter_imax > 9100 && cap > adapter_imax {
            cap = adapter_imax;
        }
        if cap > UFCS_CAP_MAX {
            cap = UFCS_CAP_MAX;
        }
    } else if chgtype == 14 {
        if cap > SVOOC_CAP_MAX_LIMIT {
            cap = SVOOC_CAP_MAX_LIMIT;
        }
        if cap >= 300 {
            cap = (cap / 100) * 100;
        }
    }
    if cap > 0 {
        Some(ProtoCap {
            max_cap_ma,
            power_mw,
            cap_ma: cap,
        })
    } else {
        None
    }
}

#[cfg(test)]
pub fn cap_for_proto_with_imax(
    chgtype: i64,
    adp_mw: i64,
    cpa_mw: i64,
    cap_max: i64,
    pps_cap_max: i64,
    adapter_imax: i64,
) -> Option<ProtoCap> {
    cap_for_proto_full(
        chgtype,
        adp_mw,
        cpa_mw,
        cap_max,
        pps_cap_max,
        0,
        adapter_imax,
        0,
    )
}

pub fn cap_for_proto(
    env: &SysEnv,
    chgtype: i64,
    adp_mw: i64,
    cpa_mw: i64,
    cap_max: i64,
    pps_cap_max: i64,
    svooc_cap_max: i64,
) -> Option<ProtoCap> {
    let (aimax, raw_imax) = if chgtype == 15 {
        (
            read_adapter_imax(env),
            read_ufcs_raw_stat(env).map_or(0, |st| st.valid_11v_raw_imax()),
        )
    } else {
        (0, 0)
    };
    cap_for_proto_full(
        chgtype,
        adp_mw,
        cpa_mw,
        cap_max,
        pps_cap_max,
        svooc_cap_max,
        aimax,
        raw_imax,
    )
}
