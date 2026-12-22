// SPDX-License-Identifier: GPL-2.0-only
// Two-stage multi-constraint Min-Vote arbiter inspired by Oplus Votable MIN aggregation.
//
// Stage A (stateful candidate generator): OverVoltCut (HARD_RED / EMERG) > PpsHold > PidStep
// Stage B (stateless upper-bound arbiter): min(Candidate, Cap, Thermal, PpsEnv?, KernelSafety?)
// Tie-break attribution: KernelSafety > Cap > Thermal > PpsEnv > OverVoltCut > Candidate

use crate::control::proto::FastProto;
use crate::units::BusMa;

pub const MAX_STEP_EMERG_PCT: i64 = 8;

/// Deterministic tie-break attribution order (highest to lowest).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VoteSource {
    KernelSafety,
    Cap,
    TfgProtect,
    Thermal,
    PpsEnv,
    OverVoltCut,
    Candidate,
}

impl VoteSource {
    pub const fn as_str(self) -> &'static str {
        match self {
            VoteSource::KernelSafety => "KERNEL_SAFETY",
            VoteSource::Cap => "CAP",
            VoteSource::TfgProtect => "TFG_PROTECT",
            VoteSource::Thermal => "THERMAL",
            VoteSource::PpsEnv => "PPS_ENV",
            VoteSource::OverVoltCut => "OVERVOLT_CUT",
            VoteSource::Candidate => "CANDIDATE",
        }
    }
}

/// Stage A candidate origin, ranked by strict priority: `OverVoltCut > PpsHold > PidStep`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CandidateKind {
    OverVoltCut,
    PpsHold,
    PidStep,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StageACandidate {
    pub kind: CandidateKind,
    pub target: BusMa,
    pub adjust: i64,
    pub wants_write: bool,
    pub force_write: bool,
}

/// Stateless upper-bound constraint votes evaluated in Stage B.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StageBVotes {
    pub cap: Option<BusMa>,
    /// Read-only `T_FG` protection-board soft-derate ceiling (keeps 150W safely below 80.0°C `TFG_VOTER`).
    pub tfg_protect: Option<BusMa>,
    pub thermal: Option<BusMa>,
    pub pps_env: Option<BusMa>,
    /// Active OEM hardware/connector safety upper bound enforced in Stage B (highest priority).
    pub kernel_safety: Option<BusMa>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ArbiterDecision {
    pub target: BusMa,
    pub adjust: i64,
    pub should_write: bool,
    pub force_write: bool,
    pub win_voter: VoteSource,
}

pub struct TwoStageArbiter;

impl TwoStageArbiter {
    /// Combine a Stage A stateful candidate with Stage B stateless upper-bound votes.
    ///
    /// When `candidate.kind` is `PpsHold` or `OverVoltCut`, `votes.pps_env` is excluded so PPS
    /// hysteresis hold windows and emergency cutbacks are not pulled backward by the envelope,
    /// while `Cap`, `TfgProtect`, `Thermal`, and `KernelSafety` remain strictly enforced.
    pub fn arbitrate(
        candidate: StageACandidate,
        votes: StageBVotes,
        last_written: BusMa,
    ) -> ArbiterDecision {
        let apply_pps_env = candidate.kind == CandidateKind::PidStep;
        let mut min_val = candidate.target.0.max(0);
        for v in [
            votes.cap,
            votes.tfg_protect,
            votes.thermal,
            apply_pps_env.then_some(votes.pps_env).flatten(),
            votes.kernel_safety,
        ]
        .into_iter()
        .flatten()
        {
            min_val = min_val.min(v.0.max(0));
        }

        let win_voter = if votes.kernel_safety.is_some_and(|v| v.0.max(0) == min_val) {
            VoteSource::KernelSafety
        } else if votes.cap.is_some_and(|v| v.0.max(0) == min_val) {
            VoteSource::Cap
        } else if votes.tfg_protect.is_some_and(|v| v.0.max(0) == min_val) {
            VoteSource::TfgProtect
        } else if votes.thermal.is_some_and(|v| v.0.max(0) == min_val) {
            VoteSource::Thermal
        } else if apply_pps_env && votes.pps_env.is_some_and(|v| v.0.max(0) == min_val) {
            VoteSource::PpsEnv
        } else if candidate.kind == CandidateKind::OverVoltCut {
            VoteSource::OverVoltCut
        } else {
            VoteSource::Candidate
        };

        let force_write = candidate.force_write || last_written.0 < 0;
        let should_write = if force_write {
            true
        } else if min_val != last_written.0 {
            candidate.wants_write || min_val < last_written.0
        } else {
            false
        };

        ArbiterDecision {
            target: BusMa(min_val),
            adjust: candidate.adjust,
            should_write,
            force_write,
            win_voter,
        }
    }

    fn build_overvolt_cut(
        proto: FastProto,
        step_pct: i64,
        apply_pps_extra: bool,
        discharging: bool,
        ibat_ibus: BusMa,
        target: BusMa,
        last_written: BusMa,
    ) -> StageACandidate {
        let base = if !discharging && ibat_ibus.0 > 0 && target.0 > ibat_ibus.0 {
            ibat_ibus.0
        } else {
            target.0
        };
        let mut next = base * (100 - step_pct) / 100;
        next = proto.overvolt_pullback(next, discharging, ibat_ibus, last_written, apply_pps_extra);
        if next >= target.0 && target.0 > 0 {
            next = target.0 - 1;
        }
        StageACandidate {
            kind: CandidateKind::OverVoltCut,
            target: BusMa(next.max(300)),
            adjust: -1,
            wants_write: true,
            force_write: true,
        }
    }

    /// Stage A OverVoltCut generator for `HARD_RED` (`vbat >= eff.hard_red`).
    pub fn build_hard_red_cut(
        proto: FastProto,
        discharging: bool,
        ibat_ibus: BusMa,
        target: BusMa,
        last_written: BusMa,
    ) -> StageACandidate {
        Self::build_overvolt_cut(
            proto,
            MAX_STEP_EMERG_PCT,
            true,
            discharging,
            ibat_ibus,
            target,
            last_written,
        )
    }

    /// Stage A OverVoltCut generator for `EMERG` (`vbat > eff.volt_max`).
    pub fn build_emerg_cut(
        proto: FastProto,
        discharging: bool,
        exceed_mv: i64,
        ibat_ibus: BusMa,
        target: BusMa,
        last_written: BusMa,
    ) -> (i64, StageACandidate) {
        let step_pct = (1 + exceed_mv / 3).clamp(1, MAX_STEP_EMERG_PCT);
        let cand = Self::build_overvolt_cut(
            proto,
            step_pct,
            exceed_mv >= 3,
            discharging,
            ibat_ibus,
            target,
            last_written,
        );
        (step_pct, cand)
    }
}
