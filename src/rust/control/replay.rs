// SPDX-License-Identifier: GPL-2.0-only
// Real-device CSV offline replay & delta-response counterfactual replay harness for `ControlEngine`.
// - Open-loop replay checks exact tick-by-tick parity and invariants on historical recordings.
// - Pure-Rust 2RC System-ID + Delta-Response Counterfactual Replay identifies each session's
//   (R0, R1, R2) impedance from real (t, Vbat, Ibat) transitions and feeds current deltas
//   ΔI = I_sim - I_csv through H_2RC(ΔI) so V_sim = V_csv + ΔV_2RC preserves real OCV, background
//   system load, and sensor noise while reflecting closed-loop voltage & thermal consequences.
// - In-repo sanitized traces run in CI; local `.local/issue/**/*.csv(.gz)` corpus runs automatically
//   when present on the maintainer's workstation.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use crate::control::engine::{ControlEngine, ControlOut, StartupObs, TickEvent, TickObs};
use crate::control::sim::{policy_and_config_for_model, Rc2Params, Rc2State};
use crate::control::thresholds::SvoocStat;
use crate::sys::BatteryLog;
use crate::units::{CellMa, CellSeries, Temp01C};

#[derive(Clone, Debug)]
struct CsvRecord {
    epoch_s: f64,
    soc: i64,
    vbat_mv: i64,
    ibat_ma: i64,
    temp01: i64,
    vbus_mv: i64,
    chgtype: i64,
    recorded_target_ma: i64,
    note: String,
}

#[derive(Clone, Debug)]
struct ParsedCsv {
    series_hint: Option<u8>,
    rows: Vec<CsvRecord>,
}

fn read_csv_text(path: &Path) -> Option<String> {
    if path.extension().and_then(|e| e.to_str()) == Some("gz") {
        let out = Command::new("gzip").arg("-dc").arg(path).output().ok()?;
        if !out.status.success() {
            return None;
        }
        Some(String::from_utf8_lossy(&out.stdout).into_owned())
    } else {
        fs::read_to_string(path).ok()
    }
}

fn parse_csv_str(content: &str) -> ParsedCsv {
    let mut series_hint = None;
    let mut rows = Vec::new();
    for (idx, raw) in content.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() || (idx == 0 && line.starts_with("epoch,")) {
            continue;
        }
        if line.contains(",init,") {
            if line.contains("series=1S") {
                series_hint = Some(1);
            } else if line.contains("series=2S") {
                series_hint = Some(2);
            }
            continue;
        }
        let cols: Vec<&str> = line.splitn(9, ',').collect();
        if cols.len() < 9 {
            continue;
        }
        let Ok(epoch_s) = cols[0].parse::<f64>() else {
            continue;
        };
        let (Ok(soc), Ok(vbat_mv), Ok(ibat_ma), Ok(temp01), Ok(vbus_mv), Ok(chgtype), Ok(rec_tgt)) = (
            cols[1].parse::<i64>(),
            cols[2].parse::<i64>(),
            cols[3].parse::<i64>(),
            cols[4].parse::<i64>(),
            cols[5].parse::<i64>(),
            cols[6].parse::<i64>(),
            cols[7].parse::<i64>(),
        ) else {
            continue;
        };
        rows.push(CsvRecord {
            epoch_s,
            soc,
            vbat_mv,
            ibat_ma,
            temp01,
            vbus_mv,
            chgtype,
            recorded_target_ma: rec_tgt,
            note: cols[8].to_string(),
        });
    }
    ParsedCsv { series_hint, rows }
}

/// Companion-log metadata extracted (from same dir or sibling `../logs/` & `../manifest.txt`).
#[derive(Clone, Debug, Default)]
struct CompanionMeta {
    model: Option<String>,
    thermal_target: Option<i64>,
    ufcs_power_mw: Option<i64>,
    pps_power_mw: Option<i64>,
    svooc_power_mw: Option<i64>,
}

fn parse_kv_i64(line: &str, key: &str) -> Option<i64> {
    let pos = line.find(key)?;
    let rest = &line[pos + key.len()..];
    let tok = rest.split_whitespace().next()?;
    tok.parse::<i64>().ok()
}

fn scan_companion_logs(csv_path: &Path) -> CompanionMeta {
    let mut meta = CompanionMeta::default();
    let Some(dir) = csv_path.parent() else {
        return meta;
    };
    let mut log_candidates = vec![dir.join("cvchg.log"), dir.join("cvchg.log.1")];
    if dir.file_name().and_then(|n| n.to_str()) == Some("csv") {
        if let Some(bundle_root) = dir.parent() {
            log_candidates.push(bundle_root.join("logs/cvchg.log"));
            log_candidates.push(bundle_root.join("logs/cvchg.log.1"));
            if let Ok(mf) = fs::read_to_string(bundle_root.join("manifest.txt")) {
                for line in mf.lines() {
                    if meta.model.is_none() {
                        if let Some(v) = line
                            .strip_prefix("model=")
                            .or_else(|| line.strip_prefix("DEVICE_MODEL="))
                        {
                            let m = v.trim();
                            if !m.is_empty() {
                                meta.model = Some(m.to_string());
                            }
                        }
                    }
                    if meta.thermal_target.is_none() {
                        if let Some(v) = line.strip_prefix("CFG_THERMAL_TARGET=") {
                            meta.thermal_target = v.trim().parse::<i64>().ok();
                        }
                    }
                }
            }
        }
    }
    for lp in log_candidates {
        let Ok(txt) = fs::read_to_string(&lp) else {
            continue;
        };
        for line in txt.lines() {
            if meta.model.is_none() && line.contains("profile=") {
                if let Some(pos) = line.find("profile=") {
                    let rest = &line[pos + 8..];
                    let model_tok = rest.split([' ', ')']).next().unwrap_or("");
                    if !model_tok.is_empty() {
                        meta.model = Some(model_tok.to_string());
                    }
                }
            }
            if meta.thermal_target.is_none() && line.contains("thermal_tgt=") {
                meta.thermal_target = parse_kv_i64(line, "thermal_tgt=");
            }
            if line.contains("CAP proto=15 power=") && meta.ufcs_power_mw.is_none() {
                meta.ufcs_power_mw = parse_kv_i64(line, "power=");
            }
            if line.contains("CAP proto=8 power=") && meta.pps_power_mw.is_none() {
                meta.pps_power_mw = parse_kv_i64(line, "power=");
            }
            if line.contains("CAP proto=14 power=") && meta.svooc_power_mw.is_none() {
                meta.svooc_power_mw = parse_kv_i64(line, "power=");
            }
        }
    }
    meta
}

fn infer_power_mw(rows: &[CsvRecord], proto: i64, meta: &CompanionMeta, cap_max_ma: i64) -> i64 {
    let max_ma = rows
        .iter()
        .filter(|r| r.chgtype == proto)
        .map(|r| r.recorded_target_ma.max(r.ibat_ma))
        .max()
        .unwrap_or(5000);
    if proto == 8 {
        if let Some(mw) = meta.pps_power_mw {
            if mw / 11 + 500 >= max_ma {
                return mw;
            }
        }
        return 55_000;
    }
    if proto == 14 {
        if let Some(mw) = meta.svooc_power_mw {
            return mw;
        }
        return (cap_max_ma * 11).max(65_000);
    }
    if proto == 15 {
        if let Some(mw) = meta.ufcs_power_mw {
            // Only reuse companion log CAP when it matches this CSV's recorded current envelope
            // (a single cvchg.log may span both 33W and 100W UFCS sessions in the same directory).
            if mw / 11 + 500 >= max_ma {
                return mw;
            }
        }
        let est_w = (max_ma * 11 + 999) / 1000;
        let tier_w = if est_w <= 35 {
            33
        } else if est_w <= 46 {
            44
        } else if est_w <= 60 {
            55
        } else if est_w <= 85 {
            80
        } else if est_w <= 105 {
            100
        } else if est_w <= 125 {
            120
        } else {
            150
        };
        return (tier_w * 1000).min((cap_max_ma * 11).max(33_000));
    }
    0
}

// ============================================================================
// Pure-Rust Lightweight 2RC System Identification (Median Prior + 3x3 Ridge)
// ============================================================================

#[derive(Clone, Copy, Debug)]
struct IdentifiedCellModel {
    rc2: Rc2Params,
    excitation_samples: usize,
    fit_rmse_mv: f64,
    identified: bool,
}

fn solve_3x3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let mut pivot = col;
        for row in (col + 1)..3 {
            if a[row][col].abs() > a[pivot][col].abs() {
                pivot = row;
            }
        }
        if a[pivot][col].abs() < 1e-12 {
            return None;
        }
        if pivot != col {
            a.swap(col, pivot);
            b.swap(col, pivot);
        }
        let diag = a[col][col];
        for row in (col + 1)..3 {
            let f = a[row][col] / diag;
            for k in col..3 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; 3];
    for i in (0..3).rev() {
        let mut s = b[i];
        for j in (i + 1)..3 {
            s -= a[i][j] * x[j];
        }
        x[i] = s / a[i][i];
    }
    Some(x)
}

fn median_f64(vals: &mut [f64]) -> Option<f64> {
    if vals.is_empty() {
        return None;
    }
    vals.sort_by(|a, b| a.total_cmp(b));
    let mid = vals.len() / 2;
    if vals.len() % 2 == 1 {
        Some(vals[mid])
    } else {
        Some(0.5 * (vals[mid - 1] + vals[mid]))
    }
}

/// Identify single-cell 2RC parameters (`r0`, `r1` @ 2s, `r2` @ 35s) directly from a real CSV trace
/// using outlier-resistant median impulse/ramp prior + 3x3 ridge-regularized linear regression.
fn identify_cell_rc2_from_csv(rows: &[CsvRecord]) -> IdentifiedCellModel {
    const TAU1_S: f64 = 2.0;
    const TAU2_S: f64 = 35.0;

    let mut prior_ratios = Vec::new();
    let mut win_anchor: Option<(f64, i64, i64)> = None;

    for w in rows.windows(2) {
        let (r0, r1) = (&w[0], &w[1]);
        let dt_s = r1.epoch_s - r0.epoch_s;
        let active = r0.vbus_mv > 5500
            && r1.vbus_mv > 5500
            && r0.ibat_ma > 0
            && r1.ibat_ma > 0
            && (0.15..=4.5).contains(&dt_s);
        if !active {
            win_anchor = None;
            continue;
        }
        let dv = (r1.vbat_mv - r0.vbat_mv) as f64;
        let di = (r1.ibat_ma - r0.ibat_ma) as f64;
        if di.abs() >= 250.0 && dv != 0.0 && dv.signum() == di.signum() {
            let r = (dv / di) * 1000.0;
            if (15.0..=300.0).contains(&r) {
                prior_ratios.push(r);
            }
        }
        match win_anchor {
            None => win_anchor = Some((r1.epoch_s, r1.vbat_mv, r1.ibat_ma)),
            Some((t_a, v_a, i_a)) => {
                let span = r1.epoch_s - t_a;
                if span > 12.0 || (r1.ibat_ma - i_a).signum() != (r1.vbat_mv - v_a).signum() {
                    win_anchor = Some((r1.epoch_s, r1.vbat_mv, r1.ibat_ma));
                } else if span >= 2.0 && (r1.ibat_ma - i_a).abs() >= 600 {
                    let r = ((r1.vbat_mv - v_a) as f64 / (r1.ibat_ma - i_a) as f64) * 1000.0;
                    if (15.0..=300.0).contains(&r) {
                        prior_ratios.push(r);
                    }
                    win_anchor = Some((r1.epoch_s, r1.vbat_mv, r1.ibat_ma));
                }
            }
        }
    }

    let r_prior = median_f64(&mut prior_ratios).unwrap_or(50.0).clamp(25.0, 220.0);
    let prior_theta = [r_prior * 0.68, r_prior * 0.18, r_prior * 0.18];

    // Pass 2: causal 2RC basis filtering & 3x3 ridge normal equations
    let mut ata = [[0.0f64; 3]; 3];
    let mut atb = [0.0f64; 3];
    let mut samples: Vec<([f64; 3], f64)> = Vec::new();
    let mut z1 = rows.first().map_or(0.0, |r| r.ibat_ma as f64 / 1000.0);
    let mut z2 = z1;

    for w in rows.windows(2) {
        let (r0, r1) = (&w[0], &w[1]);
        let dt_s = r1.epoch_s - r0.epoch_s;
        let i0_a = r0.ibat_ma as f64 / 1000.0;
        let i1_a = r1.ibat_ma as f64 / 1000.0;
        if !(0.15..=4.5).contains(&dt_s) || r0.vbus_mv <= 5500 || r1.vbus_mv <= 5500 || r1.ibat_ma <= 0 {
            z1 = i1_a;
            z2 = i1_a;
            continue;
        }
        let a1 = 1.0 - (-dt_s / TAU1_S).exp();
        let a2 = 1.0 - (-dt_s / TAU2_S).exp();
        let z1_next = z1 + (i1_a - z1) * a1;
        let z2_next = z2 + (i1_a - z2) * a2;
        let x = [i1_a - i0_a, z1_next - z1, z2_next - z2];
        let y = (r1.vbat_mv - r0.vbat_mv) as f64;
        z1 = z1_next;
        z2 = z2_next;

        if y.abs() > 220.0 {
            continue;
        }
        if x[0].abs() >= 0.15 || x[1].abs() >= 0.08 || x[2].abs() >= 0.03 {
            // Mild Huber downweighting on large jump residuals
            let weight = if y.abs() > 80.0 { 80.0 / y.abs() } else { 1.0 };
            for i in 0..3 {
                atb[i] += weight * x[i] * y;
                for j in 0..3 {
                    ata[i][j] += weight * x[i] * x[j];
                }
            }
            samples.push((x, y));
        }
    }

    if samples.len() < 4 {
        return IdentifiedCellModel {
            rc2: Rc2Params {
                r0_mohm: prior_theta[0],
                r1_mohm: prior_theta[1],
                tau1_s: TAU1_S,
                r2_mohm: prior_theta[2],
                tau2_s: TAU2_S,
            },
            excitation_samples: samples.len(),
            fit_rmse_mv: 0.0,
            identified: false,
        };
    }

    // Diagonal ridge anchored to outlier-resistant median prior
    let lambda = [2.0, 4.0, 8.0];
    for i in 0..3 {
        ata[i][i] += lambda[i];
        atb[i] += lambda[i] * prior_theta[i];
    }

    let theta = solve_3x3(ata, atb).unwrap_or(prior_theta);
    let rc2 = Rc2Params {
        r0_mohm: theta[0].clamp(15.0, 240.0),
        r1_mohm: theta[1].clamp(3.0, 85.0),
        tau1_s: TAU1_S,
        r2_mohm: theta[2].clamp(3.0, 95.0),
        tau2_s: TAU2_S,
    };

    let sq_err: f64 = samples
        .iter()
        .map(|(x, y)| {
            let pred = rc2.r0_mohm * x[0] + rc2.r1_mohm * x[1] + rc2.r2_mohm * x[2];
            (y - pred).powi(2)
        })
        .sum();
    let fit_rmse_mv = (sq_err / samples.len() as f64).sqrt();

    IdentifiedCellModel {
        rc2,
        excitation_samples: samples.len(),
        fit_rmse_mv,
        identified: true,
    }
}

// ============================================================================
// Open-Loop Replay & Delta-Response Counterfactual Replay
// ============================================================================

#[derive(Clone, Debug, Default)]
struct ReplaySummary {
    rows: usize,
    engaged_rows: usize,
    max_target_ma: i64,
    max_vbat_mv: i64,
    failsafe_events: usize,
    failsafe_latches: usize,
    failsafe_breaker: bool,
    hard_red_events: usize,
    emerg_events: usize,
    cp_headroom_events: usize,
    hw_trip_events: usize,
    timer_resets: usize,
    high_r_latched: bool,
    soft_cap_locked: bool,
    terminated: bool,
    high_temp_releases: usize,
    low_temp_holds: usize,
    mean_abs_target_diff_ma: Option<i64>,
    final_phase: &'static str,
}

#[derive(Clone, Debug)]
struct CounterfactualSummary {
    replay: ReplaySummary,
    model: IdentifiedCellModel,
    max_abs_delta_v_mv: f64,
    mean_delta_i_ma: f64,
    max_abs_delta_t_01c: f64,
}

fn replay_csv_records(
    parsed: &ParsedCsv,
    model: &str,
    meta: &CompanionMeta,
    led_on_override: bool,
) -> ReplaySummary {
    let (policy, mut cfg, caps) = policy_and_config_for_model(model);
    if let Some(tt) = meta.thermal_target {
        cfg.thermal_target = tt;
    }
    if let Some(s) = parsed.series_hint {
        cfg.cell_series = s;
    }
    let has_svooc = parsed.rows.iter().any(|r| r.chgtype == 14);
    if has_svooc && caps.has_ap_voocphy {
        cfg.svooc_cv_enable = 1;
    }
    let svooc_stat = (has_svooc && caps.has_ap_voocphy).then_some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 20,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let (mut engine, _) = ControlEngine::new(cfg, policy.clone(), caps, true);

    let mut sum = ReplaySummary {
        rows: parsed.rows.len(),
        ..Default::default()
    };
    if parsed.rows.is_empty() {
        sum.final_phase = engine.phase_name();
        return sum;
    }

    let first_epoch = parsed.rows[0].epoch_s;
    let _ = engine.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: false,
        init_temp: Some(parsed.rows[0].temp01),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat,
    });

    let ufcs_mw = infer_power_mw(&parsed.rows, 15, meta, policy.cap_max.0);
    let pps_mw = infer_power_mw(&parsed.rows, 8, meta, policy.pps_cap_max.0);
    let svooc_mw = infer_power_mw(&parsed.rows, 14, meta, policy.svooc_cap_max().0);

    let mut last_now_ms: u64 = 1000;
    let mut diff_sum: i64 = 0;
    let mut diff_cnt: i64 = 0;

    for (idx, row) in parsed.rows.iter().enumerate() {
        let rel_ms = ((row.epoch_s - first_epoch).max(0.0) * 1000.0).round() as u64 + 1000;
        let now_ms = if idx == 0 {
            rel_ms
        } else {
            rel_ms.max(last_now_ms + 100)
        };
        last_now_ms = now_ms;
        sum.max_vbat_mv = sum.max_vbat_mv.max(row.vbat_mv);

        let wired_online = if row.note == "PROTO_LOST" || (row.chgtype == 0 && row.vbus_mv < 2000) {
            0
        } else {
            1
        };
        let batt = BatteryLog {
            vbat_mv: row.vbat_mv,
            ibat_ma: row.ibat_ma,
            discharging: row.ibat_ma == 0 && row.vbus_mv < 5500,
            ui_soc: row.soc,
            batt_temp: row.temp01,
            wired_online,
            charge_type: row.chgtype,
            wired_vbus_mv: row.vbus_mv,
            led_on: led_on_override,
            ..Default::default()
        };
        let power_mw = match row.chgtype {
            15 => ufcs_mw,
            14 => svooc_mw,
            8 => pps_mw,
            _ => 0,
        };
        let obs = TickObs {
            now_ms,
            usb_online: Some(true),
            batt: Some(batt),
            adapter_power: power_mw,
            cpa_power: power_mw,
            adapter_imax: 0,
            ufcs_raw_stat: None,
            warm_stat: None,
            svooc_stat,
            tfg_stat: None,
            cvchg_loaded: true,
            plc_on: row.note == "PLC_BYPASS",
            plc_status: if row.note == "PLC_BYPASS" {
                "2".to_string()
            } else {
                "0".to_string()
            },
            ht_hold_exists: engine.is_high_temp_hold(),
            kernel_safety: Default::default(),
            health: None,
        };

        let pre_eff_cap = engine.effective_cap_ma();
        let out = engine.step_tick(&obs);
        let eff_cap = pre_eff_cap.max(engine.effective_cap_ma());
        if let ControlOut::Active { bus_ma, .. } = out.hw.control {
            assert!(bus_ma >= 0, "negative target in replay: {}", bus_ma);
            if eff_cap > 0 {
                assert!(
                    bus_ma <= eff_cap,
                    "replay target {} exceeded effective_cap {}",
                    bus_ma,
                    eff_cap
                );
            }
        }
        let mut need_finish_tr = false;

        for ev in &out.events {
            match ev {
                TickEvent::Csv(r) => match r.note.as_str() {
                    "FAILSAFE" => sum.failsafe_events += 1,
                    "FAILSAFE_BREAKER" => sum.failsafe_breaker = true,
                    "HARD_RED" => sum.hard_red_events += 1,
                    "EMERG" => sum.emerg_events += 1,
                    "CP_HEADROOM" => sum.cp_headroom_events += 1,
                    "HW_TRIP" => sum.hw_trip_events += 1,
                    "HIGH_TEMP_RELEASE" => sum.high_temp_releases += 1,
                    "LOW_TEMP_HOLD" | "LOW_TEMP_RELEASE" => sum.low_temp_holds += 1,
                    "SOFT_CAP_LOCK" => sum.soft_cap_locked = true,
                    "HIGH_R_MODE" => sum.high_r_latched = true,
                    _ => {}
                },
                TickEvent::Log(msg) => {
                    if msg.starts_with("FAILSAFE latch ") {
                        sum.failsafe_latches += 1;
                    } else if msg.starts_with("TERMINATE") {
                        sum.terminated = true;
                    }
                }
                TickEvent::TimerReset(_) => {
                    sum.timer_resets += 1;
                    need_finish_tr = true;
                }
                TickEvent::RearmGauge(_) => {}
            }
        }

        if need_finish_tr {
            let next_row = parsed.rows.get(idx + 1).unwrap_or(row);
            let post_b = BatteryLog {
                vbat_mv: next_row.vbat_mv,
                ibat_ma: next_row.ibat_ma,
                discharging: false,
                ui_soc: next_row.soc,
                batt_temp: next_row.temp01,
                wired_online: 1,
                charge_type: next_row.chgtype,
                wired_vbus_mv: next_row.vbus_mv,
                led_on: led_on_override,
                ..Default::default()
            };
            let _ = engine.finish_timer_reset(Some(post_b), now_ms + 3000, true, 2000, 3, true);
        }

        if let Some(a) = engine.active() {
            sum.engaged_rows += 1;
            sum.max_target_ma = sum.max_target_ma.max(a.target.0);
            if row.recorded_target_ma > 0 && row.note.starts_with("adj=") {
                diff_sum += (a.target.0 - row.recorded_target_ma).abs();
                diff_cnt += 1;
            }
            if a.pid.dcir.high_r_mode {
                sum.high_r_latched = true;
            }
            if a.pid.ratchet.locked {
                sum.soft_cap_locked = true;
            }
        }
    }

    if diff_cnt > 0 {
        sum.mean_abs_target_diff_ma = Some(diff_sum / diff_cnt);
    }
    sum.final_phase = engine.phase_name();
    sum
}

/// Delta-response semi-closed-loop counterfactual replay:
/// `V_sim(t) = V_csv(t) + H_2RC(I_sim - I_csv)(t)` and incremental Joule `ΔT(t)`.
/// Preserves exact real OCV, unknown background load, and sensor noise (zero drift when `ΔI == 0`)
/// while closing the electro-thermal feedback loop whenever the current controller diverges from history.
fn replay_csv_counterfactual(
    parsed: &ParsedCsv,
    model: &str,
    meta: &CompanionMeta,
    led_on_override: bool,
) -> CounterfactualSummary {
    let cell_model = identify_cell_rc2_from_csv(&parsed.rows);
    let (mut policy, mut cfg, caps) = policy_and_config_for_model(model);
    if let Some(tt) = meta.thermal_target {
        cfg.thermal_target = tt;
    }
    if let Some(s) = parsed.series_hint {
        cfg.cell_series = s;
        policy.cell_series = CellSeries::from_u8(s).unwrap_or(policy.cell_series);
    }
    let series = policy.cell_series;
    let has_svooc = parsed.rows.iter().any(|r| r.chgtype == 14);
    if has_svooc && caps.has_ap_voocphy {
        cfg.svooc_cv_enable = 1;
    }
    let svooc_stat = (has_svooc && caps.has_ap_voocphy).then_some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 20,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let (mut engine, _) = ControlEngine::new(cfg, policy.clone(), caps, true);

    let mut sum = ReplaySummary {
        rows: parsed.rows.len(),
        ..Default::default()
    };
    if parsed.rows.is_empty() {
        sum.final_phase = engine.phase_name();
        return CounterfactualSummary {
            replay: sum,
            model: cell_model,
            max_abs_delta_v_mv: 0.0,
            mean_delta_i_ma: 0.0,
            max_abs_delta_t_01c: 0.0,
        };
    }

    let first_epoch = parsed.rows[0].epoch_s;
    let (init_hw, _) = engine.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: false,
        init_temp: Some(parsed.rows[0].temp01),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat,
    });

    let ufcs_mw = infer_power_mw(&parsed.rows, 15, meta, policy.cap_max.0);
    let pps_mw = infer_power_mw(&parsed.rows, 8, meta, policy.pps_cap_max.0);
    let svooc_mw = infer_power_mw(&parsed.rows, 14, meta, policy.svooc_cap_max().0);

    let mut rc2_delta = Rc2State::default();
    let mut delta_temp_01c = 0.0f64;
    let mut sim_delta_bus_ma = 0.0f64;
    let mut sim_chg_disabled = init_hw.chg_disable;
    let mut sim_forces_active = matches!(init_hw.control, ControlOut::Active { .. });
    let mut sim_cmd_bus_ma = 0.0f64;
    let mut prev_rec_target_ma = 0i64;

    let mut last_now_ms: u64 = 1000;
    let mut diff_sum: i64 = 0;
    let mut diff_cnt: i64 = 0;
    let mut delta_i_sum = 0.0f64;
    let mut delta_i_cnt = 0usize;
    let mut max_abs_delta_v_mv = 0.0f64;
    let mut max_abs_delta_t_01c = 0.0f64;

    for (idx, row) in parsed.rows.iter().enumerate() {
        let rel_ms = ((row.epoch_s - first_epoch).max(0.0) * 1000.0).round() as u64 + 1000;
        let now_ms = if idx == 0 {
            rel_ms
        } else {
            rel_ms.max(last_now_ms + 100)
        };
        let dt_s = if idx == 0 {
            0.0
        } else {
            ((now_ms.saturating_sub(last_now_ms)) as f64 / 1000.0).clamp(0.1, 10.0)
        };
        last_now_ms = now_ms;

        let wired_online = if row.note == "PROTO_LOST" || (row.chgtype == 0 && row.vbus_mv < 2000) {
            0
        } else {
            1
        };
        let v_high = row.vbus_mv > if row.chgtype == 8 { 5500 } else { 6500 };
        let power_mw = match row.chgtype {
            15 => ufcs_mw,
            14 => svooc_mw,
            8 => pps_mw,
            _ => 0,
        };
        let ibus_csv = series.cell_to_bus(CellMa(row.ibat_ma), v_high).0 as f64;

        // Compute target counterfactual bus current perturbation ΔI_bus = I_sim_bus - I_csv_bus.
        // Causally align previous tick's command `u_sim[k-1]` against `u_csv[k-1]` (`prev_rec_target_ma`).
        let desired_delta_bus = if wired_online == 0 || !v_high {
            0.0
        } else if sim_chg_disabled {
            -ibus_csv
        } else if !sim_forces_active {
            0.0
        } else if prev_rec_target_ma > 0 {
            let rec_t = prev_rec_target_ma as f64;
            if (sim_cmd_bus_ma - rec_t).abs() < 1.0 {
                0.0
            } else if sim_cmd_bus_ma < ibus_csv {
                sim_cmd_bus_ma - ibus_csv
            } else if sim_cmd_bus_ma < rec_t {
                (sim_cmd_bus_ma - rec_t).max(-ibus_csv)
            } else {
                let hist_tracking = ibus_csv >= (rec_t - 600.0).max(0.0);
                if hist_tracking {
                    let max_bus = (power_mw / 11).max(0) as f64;
                    (sim_cmd_bus_ma.min(max_bus) - rec_t).max(0.0)
                } else {
                    0.0
                }
            }
        } else {
            0.0
        };

        // Slew-rate limit ΔI_bus with realistic PPS/UFCS adapter dynamics
        if dt_s > 0.0 {
            let (rise_slew, fall_slew) = if row.chgtype == 8 {
                (700.0, 1400.0)
            } else {
                (1800.0, 2400.0)
            };
            let diff = desired_delta_bus - sim_delta_bus_ma;
            let max_step = if diff < 0.0 {
                fall_slew * dt_s
            } else {
                rise_slew * dt_s
            };
            sim_delta_bus_ma += diff.clamp(-max_step, max_step);
            if desired_delta_bus == 0.0 && sim_delta_bus_ma.abs() < 1.0 {
                sim_delta_bus_ma = 0.0;
            }
        } else {
            sim_delta_bus_ma = 0.0;
        }

        let cp_ratio = if series == CellSeries::S1 && v_high {
            2.0
        } else {
            1.0
        };
        let i_sim_cell = (row.ibat_ma as f64 + sim_delta_bus_ma * cp_ratio).max(0.0);
        let eff_delta_i_cell = i_sim_cell - row.ibat_ma as f64;

        // 2RC delta-voltage response: V_sim = V_csv + H_2RC(ΔI_cell)
        let delta_v_mv = rc2_delta.step(cell_model.rc2, eff_delta_i_cell, dt_s);
        max_abs_delta_v_mv = max_abs_delta_v_mv.max(delta_v_mv.abs());
        let v_sim_mv = (row.vbat_mv as f64 + delta_v_mv).round().clamp(3000.0, 4750.0) as i64;

        // Incremental Joule heating delta (0.45°C/W steady gain, 180s thermal time constant)
        if dt_s > 0.0 {
            let i_sim_a = i_sim_cell / 1000.0;
            let i_csv_a = (row.ibat_ma as f64) / 1000.0;
            let delta_joule_w = (i_sim_a * i_sim_a - i_csv_a * i_csv_a)
                * (cell_model.rc2.total_dc_mohm() / 1000.0)
                * (series.as_u8() as f64);
            let alpha_th = 1.0 - (-dt_s / 180.0).exp();
            delta_temp_01c += (delta_joule_w * 4.5 - delta_temp_01c) * alpha_th;
            max_abs_delta_t_01c = max_abs_delta_t_01c.max(delta_temp_01c.abs());
        }
        let t_sim_01c = (row.temp01 as f64 + delta_temp_01c)
            .round()
            .clamp(-100.0, 650.0) as i64;

        delta_i_sum += eff_delta_i_cell;
        delta_i_cnt += 1;
        sum.max_vbat_mv = sum.max_vbat_mv.max(v_sim_mv);

        let batt = BatteryLog {
            vbat_mv: v_sim_mv,
            ibat_ma: i_sim_cell.round() as i64,
            discharging: (i_sim_cell < 1.0) && (row.vbus_mv < 5500 || sim_chg_disabled),
            ui_soc: row.soc,
            batt_temp: t_sim_01c,
            wired_online,
            charge_type: row.chgtype,
            wired_vbus_mv: row.vbus_mv,
            led_on: led_on_override,
            ..Default::default()
        };
        let obs = TickObs {
            now_ms,
            usb_online: Some(true),
            batt: Some(batt),
            adapter_power: power_mw,
            cpa_power: power_mw,
            adapter_imax: 0,
            ufcs_raw_stat: None,
            warm_stat: None,
            svooc_stat,
            tfg_stat: None,
            cvchg_loaded: true,
            plc_on: row.note == "PLC_BYPASS",
            plc_status: if row.note == "PLC_BYPASS" {
                "2".to_string()
            } else {
                "0".to_string()
            },
            ht_hold_exists: engine.is_high_temp_hold(),
            kernel_safety: Default::default(),
            health: None,
        };

        let pre_eff_cap = engine.effective_cap_ma();
        let out = engine.step_tick(&obs);
        let eff_cap = pre_eff_cap.max(engine.effective_cap_ma());

        sim_chg_disabled = out.hw.chg_disable;
        match out.hw.control {
            ControlOut::Released { .. } | ControlOut::AdspAssist { .. } => {
                sim_forces_active = false;
            }
            ControlOut::Active { bus_ma, .. } => {
                assert!(bus_ma >= 0, "negative target in counterfactual replay: {}", bus_ma);
                if eff_cap > 0 {
                    assert!(
                        bus_ma <= eff_cap,
                        "counterfactual target {} exceeded effective_cap {}",
                        bus_ma,
                        eff_cap
                    );
                }
                sim_forces_active = true;
                sim_cmd_bus_ma = bus_ma as f64;
            }
        }
        prev_rec_target_ma = if row.chgtype == 15 && row.recorded_target_ma > 0 {
            (row.recorded_target_ma / 50) * 50
        } else {
            row.recorded_target_ma
        };

        let mut need_finish_tr = false;
        for ev in &out.events {
            match ev {
                TickEvent::Csv(r) => match r.note.as_str() {
                    "FAILSAFE" => sum.failsafe_events += 1,
                    "FAILSAFE_BREAKER" => sum.failsafe_breaker = true,
                    "HARD_RED" => sum.hard_red_events += 1,
                    "EMERG" => sum.emerg_events += 1,
                    "CP_HEADROOM" => sum.cp_headroom_events += 1,
                    "HW_TRIP" => sum.hw_trip_events += 1,
                    "HIGH_TEMP_RELEASE" => sum.high_temp_releases += 1,
                    "LOW_TEMP_HOLD" | "LOW_TEMP_RELEASE" => sum.low_temp_holds += 1,
                    "SOFT_CAP_LOCK" => sum.soft_cap_locked = true,
                    "HIGH_R_MODE" => sum.high_r_latched = true,
                    _ => {}
                },
                TickEvent::Log(msg) => {
                    if msg.starts_with("FAILSAFE latch ") {
                        sum.failsafe_latches += 1;
                    } else if msg.starts_with("TERMINATE") {
                        sum.terminated = true;
                    }
                }
                TickEvent::TimerReset(_) => {
                    sum.timer_resets += 1;
                    need_finish_tr = true;
                }
                TickEvent::RearmGauge(_) => {}
            }
        }

        if need_finish_tr {
            let next_row = parsed.rows.get(idx + 1).unwrap_or(row);
            let post_b = BatteryLog {
                vbat_mv: next_row.vbat_mv,
                ibat_ma: next_row.ibat_ma,
                discharging: false,
                ui_soc: next_row.soc,
                batt_temp: next_row.temp01,
                wired_online: 1,
                charge_type: next_row.chgtype,
                wired_vbus_mv: next_row.vbus_mv,
                led_on: led_on_override,
                ..Default::default()
            };
            let _ = engine.finish_timer_reset(Some(post_b), now_ms + 3000, true, 2000, 3, true);
            sim_delta_bus_ma = 0.0;
        }

        if let Some(a) = engine.active() {
            sum.engaged_rows += 1;
            sum.max_target_ma = sum.max_target_ma.max(a.target.0);
            if row.recorded_target_ma > 0 && row.note.starts_with("adj=") {
                diff_sum += (a.target.0 - row.recorded_target_ma).abs();
                diff_cnt += 1;
            }
            if a.pid.dcir.high_r_mode {
                sum.high_r_latched = true;
            }
            if a.pid.ratchet.locked {
                sum.soft_cap_locked = true;
            }
        }
    }

    if diff_cnt > 0 {
        sum.mean_abs_target_diff_ma = Some(diff_sum / diff_cnt);
    }
    sum.final_phase = engine.phase_name();
    CounterfactualSummary {
        replay: sum,
        model: cell_model,
        max_abs_delta_v_mv,
        mean_delta_i_ma: if delta_i_cnt > 0 {
            delta_i_sum / delta_i_cnt as f64
        } else {
            0.0
        },
        max_abs_delta_t_01c,
    }
}

fn collect_csv_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    let mut paths: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
    paths.sort();
    for p in paths {
        if p.is_dir() {
            collect_csv_files(&p, out);
        } else if let Some(name) = p.file_name().and_then(|n| n.to_str()) {
            if name.ends_with(".csv") || name.ends_with(".csv.gz") {
                out.push(p);
            }
        }
    }
}

/// Deterministic in-repo synthetic CSV replay test (runs in CI without `.local/issue/`).
#[test]
fn replay_synthetic_csv_trace_end_to_end() {
    let csv = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note
1700000000.0,init,,,,,,,start series=2S
1700000001.0,60,4150,1800,340,8600,15,2000,adj=1 err=410 int=0
1700000002.0,60,4180,2400,341,8700,15,2500,adj=1 err=380 int=100
1700000003.0,60,4220,3000,342,8800,15,3000,adj=1 err=340 int=200
1700000004.0,61,4260,3600,343,8900,15,3500,adj=1 err=300 int=200
1700000005.0,61,4300,4200,344,9000,15,4000,adj=1 err=260 int=200
1700000006.0,62,4555,2200,350,9100,15,2200,adj=0 err=5 int=0
1700000007.0,99,4558,1050,350,9100,15,1500,adj=0 err=2 int=0
1700000008.0,100,4559,1020,350,9100,15,1500,adj=0 err=1 int=0
1700000009.0,100,4559,1000,350,9100,15,1500,adj=0 err=1 int=0
1700000010.0,100,4559,980,350,9100,15,1500,adj=0 err=1 int=0
1700000011.0,100,4559,960,350,9100,15,1500,adj=0 err=1 int=0
1700000012.0,100,4559,950,350,9100,15,1500,adj=0 err=1 int=0
";
    let parsed = parse_csv_str(csv);
    assert_eq!(parsed.series_hint, Some(2));
    assert_eq!(parsed.rows.len(), 12);
    let meta = CompanionMeta {
        model: Some("PJZ110".to_string()),
        thermal_target: Some(450),
        ufcs_power_mw: Some(100_000),
        pps_power_mw: None,
        ..Default::default()
    };
    let rep = replay_csv_records(&parsed, "PJZ110", &meta, false);
    assert!(rep.engaged_rows >= 6, "expected engaged rows, got {:?}", rep);
    assert_eq!(rep.failsafe_events, 0);
    assert!(rep.terminated, "100% low-current tail must trigger TERMINATE, got {:?}", rep);
    assert_eq!(rep.final_phase, "done_full");
}

/// Verifies pure-Rust 2RC System-ID accuracy and counterfactual voltage reduction on a synthetic
/// high-resistance overvoltage fault trace (runs in CI without external files).
#[test]
fn replay_system_id_and_delta_response_counterfactual_mitigates_ovp() {
    // Generate a clean synthetic 2RC aging-cell trace (true R0=85mOhm, R1=25mOhm, R2=20mOhm)
    // where a legacy controller pushed 3800mA into 78% SOC and suffered sustained OVP (>=4580mV).
    let true_p = Rc2Params {
        r0_mohm: 85.0,
        r1_mohm: 25.0,
        tau1_s: 2.0,
        r2_mohm: 20.0,
        tau2_s: 35.0,
    };
    let mut rc = Rc2State::default();
    let mut rows = Vec::new();
    let profile_ma: [i64; 18] = [
        1500, 2000, 2600, 3200, 3800, 3800, 3800, 3800, 3800,
        3800, 3800, 3200, 2600, 3400, 3800, 3800, 3800, 3800,
    ];
    for (idx, &ibat) in profile_ma.iter().enumerate() {
        let dt_s = if idx == 0 { 0.0 } else { 1.0 };
        let ocv = 4180.0 + (idx as f64) * 1.2;
        let dv = rc.step(true_p, ibat as f64, dt_s);
        let vbat = (ocv + dv).round() as i64;
        rows.push(CsvRecord {
            epoch_s: 1_700_000_000.0 + idx as f64,
            soc: 78,
            vbat_mv: vbat,
            ibat_ma: ibat,
            temp01: 340,
            vbus_mv: 9000,
            chgtype: 8,
            recorded_target_ma: ibat,
            note: "adj=0 err=0 int=0".to_string(),
        });
    }
    let parsed = ParsedCsv {
        series_hint: Some(2),
        rows,
    };
    let id = identify_cell_rc2_from_csv(&parsed.rows);
    assert!(id.identified && id.excitation_samples >= 6, "system-id must identify from rich current steps");
    assert!(
        (id.rc2.total_dc_mohm() - true_p.total_dc_mohm()).abs() < 35.0,
        "identified total DCIR {:.1}mOhm diverged from true {:.1}mOhm (id={:?})",
        id.rc2.total_dc_mohm(),
        true_p.total_dc_mohm(),
        id
    );
    assert!(
        id.fit_rmse_mv < 12.0,
        "2RC 1-step fit RMSE {:.2}mV too high",
        id.fit_rmse_mv
    );

    let meta = CompanionMeta {
        model: Some("PJZ110".to_string()),
        thermal_target: Some(450),
        ufcs_power_mw: None,
        pps_power_mw: Some(55_000),
        ..Default::default()
    };
    let ol = replay_csv_records(&parsed, "PJZ110", &meta, false);
    let cf = replay_csv_counterfactual(&parsed, "PJZ110", &meta, false);
    assert!(
        cf.max_abs_delta_v_mv >= 25.0,
        "counterfactual pullback must produce meaningful ΔV feedback, got {:.1}mV",
        cf.max_abs_delta_v_mv
    );
    assert!(
        cf.replay.max_vbat_mv < ol.max_vbat_mv,
        "counterfactual replay must lower peak voltage vs open-loop ({}mV vs {}mV)",
        cf.replay.max_vbat_mv,
        ol.max_vbat_mv
    );
    assert!(
        cf.replay.failsafe_events <= ol.failsafe_events,
        "counterfactual replay must not worsen failsafe count ({} vs {})",
        cf.replay.failsafe_events,
        ol.failsafe_events
    );
}

/// Automatically replays every real-device `.csv`/`.csv.gz` under `.local/issue/` when present locally,
/// running BOTH open-loop parity replay and 2RC delta-response counterfactual replay.
/// Gracefully no-ops in CI where `.local/` is gitignored and absent.
#[test]
fn replay_local_issue_corpus_when_present() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(".local/issue");
    if !root.is_dir() {
        return;
    }
    let mut csv_files = Vec::new();
    collect_csv_files(&root, &mut csv_files);
    assert!(
        !csv_files.is_empty(),
        "expected real CSV files under {}",
        root.display()
    );

    let mut replayed_count = 0usize;
    let mut total_rows = 0usize;
    let mut identified_count = 0usize;
    let mut ol_total_fs = 0usize;
    let mut cf_total_fs = 0usize;

    for path in &csv_files {
        let Some(text) = read_csv_text(path) else {
            continue;
        };
        let parsed = parse_csv_str(&text);
        if parsed.rows.is_empty() {
            continue;
        }
        let meta = scan_companion_logs(path);
        let model = meta.model.as_deref().unwrap_or("PJZ110");
        let rep = replay_csv_records(&parsed, model, &meta, false);
        let cf = replay_csv_counterfactual(&parsed, model, &meta, false);

        replayed_count += 1;
        total_rows += rep.rows;
        if cf.model.identified {
            identified_count += 1;
        }
        ol_total_fs += rep.failsafe_events;
        cf_total_fs += cf.replay.failsafe_events;

        let rel = path
            .strip_prefix(&root)
            .unwrap_or(path)
            .display()
            .to_string();
        eprintln!(
            "[REPLAY] {:<48} model={:<7} rows={:4} OL(fs={}/{} hr={:4} em={:4} cp={:2} hwt={:2} lock={} vmax={}) CF(fs={}/{} hr={:4} em={:4} cp={:2} hwt={:2} lock={} vmax={} R={:.0}/{:.0}/{:.0}mO n={} rmse={:.1} dI={:+.0} max|dV|={:.0} max|dT|={:.1})",
            rel.chars().take(48).collect::<String>(),
            model,
            rep.rows,
            rep.failsafe_events,
            rep.failsafe_latches,
            rep.hard_red_events,
            rep.emerg_events,
            rep.cp_headroom_events,
            rep.hw_trip_events,
            u8::from(rep.soft_cap_locked),
            rep.max_vbat_mv,
            cf.replay.failsafe_events,
            cf.replay.failsafe_latches,
            cf.replay.hard_red_events,
            cf.replay.emerg_events,
            cf.replay.cp_headroom_events,
            cf.replay.hw_trip_events,
            u8::from(cf.replay.soft_cap_locked),
            cf.replay.max_vbat_mv,
            cf.model.rc2.r0_mohm,
            cf.model.rc2.r1_mohm,
            cf.model.rc2.r2_mohm,
            cf.model.excitation_samples,
            cf.model.fit_rmse_mv,
            cf.mean_delta_i_ma,
            cf.max_abs_delta_v_mv,
            cf.max_abs_delta_t_01c
        );

        // Tier-1 PJZ110 real-device baseline parity checks (both open-loop and counterfactual):
        // zero FAILSAFE, zero false HIGH_R_MODE on healthy OP13 pack!
        if rel.starts_with("pjz110_tier1_baseline_20261221/")
            || rel.starts_with("pjz110_step3_verify_20261221/")
        {
            assert_eq!(
                rep.failsafe_events, 0,
                "Tier-1 healthy baseline {} must have 0 FAILSAFE in open-loop replay",
                rel
            );
            assert_eq!(
                cf.replay.failsafe_events, 0,
                "Tier-1 healthy baseline {} must have 0 FAILSAFE in counterfactual replay",
                rel
            );
            assert!(
                !rep.high_r_latched && !cf.replay.high_r_latched,
                "Tier-1 healthy OP13 baseline {} must not false-positive HIGH_R_MODE",
                rel
            );
            assert_eq!(
                rep.cp_headroom_events + rep.hw_trip_events,
                0,
                "Tier-1 healthy OP13 baseline {} must not false-positive CP_HEADROOM/HW_TRIP",
                rel
            );
            assert!(
                rep.engaged_rows > 0 && cf.replay.engaged_rows > 0,
                "Tier-1 baseline {} must engage during replay",
                rel
            );
            // Verify near-zero drift on identical-target sessions (step3_verify traces)
            if rep.mean_abs_target_diff_ma == Some(0) {
                assert!(
                    cf.max_abs_delta_v_mv < 15.0,
                    "zero-diff baseline {} should have near-zero counterfactual ΔV, got {:.1}mV",
                    rel,
                    cf.max_abs_delta_v_mv
                );
            }
            // Verify high-load 55W PPS screen-on replay (`led_on=true`) avoids 1200mA stall!
            if rel.ends_with("cvchg-run-1797779940.csv.gz") {
                let rep_screen = replay_csv_records(&parsed, model, &meta, true);
                let cf_screen = replay_csv_counterfactual(&parsed, model, &meta, true);
                assert_eq!(rep_screen.failsafe_events, 0);
                assert_eq!(cf_screen.replay.failsafe_events, 0);
                assert!(rep_screen.max_target_ma >= 4500);
                assert!(cf_screen.replay.max_target_ma >= 4500);
            }
        }
    }

    assert!(replayed_count >= 1, "must replay at least one real CSV");
    assert!(total_rows > 1000, "expected substantial real corpus ticks, got {}", total_rows);
    eprintln!(
        "[REPLAY SUMMARY] replayed={} real CSV sessions (2RC identified={}), total_ticks={}, total FAILSAFE events: open-loop={} -> counterfactual={}",
        replayed_count, identified_count, total_rows, ol_total_fs, cf_total_fs
    );
}
