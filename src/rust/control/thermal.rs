// SPDX-License-Identifier: GPL-2.0-only
// Critically damped Velocity-PI thermal closed-loop outer controller.

use std::collections::VecDeque;

use crate::control::thresholds::TfgStat;
use crate::units::{BusMa, Temp01C};

/// Battery protection-board Fuel Gauge IC (`T_FG`) soft-derate protection thresholds (0.1°C).
/// Strictly below OEM's 80.0°C (`800`) `TFG_VOTER` hard-disconnect cutoff; never masks `TFG_VOTER`.
pub const TFG_SOFT_START_01C: i64 = 720;
pub const TFG_TARGET_01C: i64 = 750;
pub const TFG_HARD_BACKOFF_01C: i64 = 775;
pub const TFG_RELEASE_01C: i64 = 700;
pub const TFG_STALE_MS: u64 = 15_000;

/// Evict samples older than `window_ms` from a sliding temperature history queue.
fn prune_temp_hist(hist: &mut VecDeque<(u64, i64)>, now_ms: u64, window_ms: u64) {
    while let Some(&(ts, _)) = hist.front() {
        if now_ms.saturating_sub(ts) > window_ms {
            hist.pop_front();
        } else {
            break;
        }
    }
}

/// Compute normalized temperature slope (0.1°C per `period_ms`) across `hist`, returning `(span_ms, slope)`.
fn temp_hist_slope(
    hist: &VecDeque<(u64, i64)>,
    now_ms: u64,
    temp: i64,
    period_ms: i64,
    min_span_ms: u64,
    min_denom_ms: u64,
    clamp: (i64, i64),
) -> (u64, i64) {
    let Some(&(ref_ts, ref_t)) = hist.front() else {
        return (0, 0);
    };
    let span_ms = now_ms.saturating_sub(ref_ts);
    if span_ms >= min_span_ms {
        let denom = span_ms.max(min_denom_ms) as i64;
        (
            span_ms,
            ((temp - ref_t) * period_ms / denom).clamp(clamp.0, clamp.1),
        )
    } else {
        (span_ms, 0)
    }
}

/// Relative anti-windup margin: `(cap * 12 / 100).clamp(300, 600)`.
/// Keeps 600mA on 100W/55W chargers while scaling down to 360mA on 3A PPS / 33W adapters.
pub const fn thermal_anti_windup_margin(cap: BusMa) -> i64 {
    let raw = cap.0 * 12 / 100;
    if raw < 300 {
        300
    } else if raw > 600 {
        600
    } else {
        raw
    }
}

/// Strongly typed single-tick input to `ThermalState::step`.
#[derive(Clone, Copy, Debug)]
pub struct ThermalInput {
    pub temp: Temp01C,
    pub cap: BusMa,
    pub floor: BusMa,
    pub target: Temp01C,
    pub now_ms: u64,
    pub cv_only: bool,
    pub discharging: bool,
    pub v_high_ok: bool,
    pub ibat_ibus: BusMa,
    pub bypass_anti_windup: bool,
}

/// Critically damped Velocity-PI thermal closed-loop outer controller.
#[derive(Clone, Debug, Default)]
pub struct ThermalState {
    pub init: bool,
    pub ith_cur: i64,
    pub ceil: i64,
    pub pred: i64,
    pub hist: VecDeque<(u64, i64)>,
    pub hist_last_ms: u64,
    pub last_ms: u64,
    pub drop_ms: u64,
}

impl ThermalState {
    pub fn reset_window(&mut self, temp: i64, now_t: u64) {
        self.last_ms = now_t;
        self.hist.clear();
        self.hist.push_back((now_t, temp));
        self.hist_last_ms = now_t;
        self.pred = temp;
    }

    pub fn clear_all(&mut self) {
        *self = Self::default();
    }

    pub fn step(&mut self, inp: ThermalInput) -> BusMa {
        let t = inp.temp.0;
        let cap = inp.cap.0;
        let floor = inp.floor.0;
        let target = inp.target.0;
        let now_t = inp.now_ms;

        if cap <= 0 {
            self.ceil = 0;
            self.pred = t;
            return BusMa(0);
        }
        if cap < floor {
            self.ceil = cap;
            self.pred = t;
            return BusMa(cap);
        }

        if !self.init {
            self.ith_cur = cap;
            self.reset_window(t, now_t);
            self.init = true;
        } else if self.hist.is_empty() {
            self.reset_window(t, now_t);
        }

        // 30s sliding window sampled every 5s
        if now_t.saturating_sub(self.hist_last_ms) >= 5000 {
            self.hist.push_back((now_t, t));
            self.hist_last_ms = now_t;
        }
        prune_temp_hist(&mut self.hist, now_t, 30_000);
        if self.hist.is_empty() {
            self.hist.push_back((now_t, t));
        }

        let (span_ms, slope60) =
            temp_hist_slope(&self.hist, now_t, t, 60_000, 15_000, 20_000, (-30, 40));

        self.pred = t + (slope60 * 25 / 60).clamp(0, 8);

        let dt_ms = now_t.saturating_sub(self.last_ms).min(5000) as i64;
        self.last_ms = now_t;

        const UP_MAX_S: i64 = 22;
        const DN_MAX_S: i64 = 120;
        let anti_windup_margin = thermal_anti_windup_margin(inp.cap);

        if dt_ms > 0 {
            let err = t - target;
            let rate_ma_s = if err >= -8 || self.ith_cur < cap {
                let eff_err = if err >= 2 {
                    err - 1
                } else if err <= -5 {
                    err + 4
                } else {
                    0
                };
                let slope_term = if slope60 > 0 {
                    if err < -6 {
                        0
                    } else if err < -2 {
                        5 * slope60 / 2
                    } else {
                        5 * slope60
                    }
                } else {
                    10 * slope60
                };
                let scale10 = (self.ith_cur * 10 / 5000).clamp(5, 18);
                let mut raw_rate = -(slope_term + 2 * eff_err) * scale10 / 10;

                if raw_rate > 0
                    && (err > -3
                        || span_ms < 15_000
                        || slope60 > 0
                        || inp.cv_only
                        || inp.discharging
                        || !inp.v_high_ok
                        || (!inp.bypass_anti_windup
                            && inp.ibat_ibus.0 < self.ith_cur - anti_windup_margin))
                {
                    raw_rate = 0;
                }
                if err >= 15 && slope60 >= 0 && raw_rate > -80 {
                    raw_rate = -80;
                }
                raw_rate.clamp(-DN_MAX_S, UP_MAX_S)
            } else {
                0
            };

            let delta = rate_ma_s * dt_ms / 1000;
            if delta < 0 {
                self.drop_ms = now_t;
            }
            self.ith_cur += delta;
        }

        self.ith_cur = self.ith_cur.clamp(floor, cap);
        self.ceil = self.ith_cur;
        BusMa(self.ceil)
    }
}

/// Read-only `T_FG` (battery protection-board Fuel Gauge IC temperature) soft-derate guard.
/// Smoothly pulls back bus current ceiling around 74–76°C to prevent 150W sessions from slamming
/// into OEM's 80.0°C `TFG_VOTER` hard disconnect while leaving `TFG_VOTER` completely intact.
#[derive(Clone, Debug, Default)]
pub struct TfgGuardState {
    pub active: bool,
    pub ceil_ma: i64,
    pub last_seq: u32,
    pub last_fresh_ms: u64,
    pub last_temp: i64,
    pub pred_temp: i64,
    pub last_step_ms: u64,
    pub hist: VecDeque<(u64, i64)>,
}

impl TfgGuardState {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn step(
        &mut self,
        tfg: Option<TfgStat>,
        cap: BusMa,
        floor: BusMa,
        now_ms: u64,
    ) -> Option<BusMa> {
        let cap_ma = cap.0;
        let floor_ma = floor.0.max(300).min(cap_ma.max(300));
        let Some(st) = tfg.filter(|s| s.ok && s.seq > 0) else {
            if self.active {
                self.active = false;
            }
            return None;
        };

        if st.seq != self.last_seq {
            self.last_seq = st.seq;
            self.last_fresh_ms = now_ms;
            self.last_temp = st.temp_01c.0;
            self.hist.push_back((now_ms, st.temp_01c.0));
            prune_temp_hist(&mut self.hist, now_ms, 10_000);
        } else if self.last_fresh_ms == 0 || now_ms.saturating_sub(self.last_fresh_ms) > TFG_STALE_MS
        {
            self.active = false;
            return None;
        }

        if cap_ma <= 0 {
            return None;
        }

        let temp = self.last_temp;
        let (_, slope10) =
            temp_hist_slope(&self.hist, now_ms, temp, 10_000, 2000, 2000, (-80, 160));
        let pred = temp + (slope10 * 3 / 10).clamp(0, 30);
        self.pred_temp = pred;

        if !self.active {
            if temp >= TFG_SOFT_START_01C || pred >= TFG_TARGET_01C - 10 {
                self.active = true;
                self.ceil_ma = cap_ma;
                self.last_step_ms = now_ms;
            } else {
                return None;
            }
        }

        let dt_ms = now_ms.saturating_sub(self.last_step_ms).min(5000) as i64;
        self.last_step_ms = now_ms;
        if self.ceil_ma > cap_ma {
            self.ceil_ma = cap_ma;
        }

        if dt_ms > 0 {
            let rate_ma_s = if temp >= TFG_HARD_BACKOFF_01C {
                -600
            } else if temp >= TFG_TARGET_01C || pred >= TFG_TARGET_01C {
                let err = (pred - TFG_TARGET_01C).max(0);
                let sp = slope10.max(0);
                -(60 + err * 12 + sp * 4).min(450)
            } else if temp >= TFG_TARGET_01C - 10 {
                if slope10 > 0 { -60 } else { 0 }
            } else if slope10 <= 0 {
                80
            } else {
                0
            };
            self.ceil_ma = (self.ceil_ma + rate_ma_s * dt_ms / 1000).clamp(floor_ma, cap_ma);
        }

        if temp <= TFG_RELEASE_01C && slope10 <= 0 && self.ceil_ma >= cap_ma {
            self.active = false;
            return None;
        }

        Some(BusMa(self.ceil_ma))
    }
}
