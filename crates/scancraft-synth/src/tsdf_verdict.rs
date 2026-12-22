//! Go or no-go for the TSDF: every bound is a paired difference against the best surfel arm, seed by
//! seed, and is decided only when its standard error allows it.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

use serde::Serialize;

use crate::outer::OuterScore;
use crate::tsdf_compare::{cases, CaseRun, Group, Level, DEFAULT_ARM, SURFEL_ARMS, TSDF_ARMS};

/// Seeds every case starts with, how many are added while a bound is open, and where that ends.
pub const FIRST_SEEDS: usize = 8;
pub const MORE_SEEDS: usize = 8;
pub const MAX_SEEDS: usize = 24;
/// Gain that makes an arm better: coverage points over the thin cases, or share of the baseline's
/// open edges.
const GAIN_POINTS: f64 = 1.0;
const GAIN_EDGE_SHARE: f64 = 0.5;

/// All seeds of one case at one level.
#[derive(Debug, Clone)]
pub struct CaseResult {
    pub case: u32,
    pub level: Level,
    pub what: String,
    pub group: Group,
    pub thin: bool,
    /// Sorted by seed, each seed once.
    pub runs: Vec<CaseRun>,
}

impl CaseResult {
    pub fn collect(runs: Vec<CaseRun>) -> Vec<CaseResult> {
        let mut by: BTreeMap<(u32, Level), BTreeMap<u64, CaseRun>> = BTreeMap::new();
        for r in runs {
            by.entry((r.case, r.level)).or_default().insert(r.seed, r);
        }
        by.into_iter()
            .map(|((case, level), runs)| {
                let runs: Vec<CaseRun> = runs.into_values().collect();
                let first = &runs[0];
                CaseResult { case, level, what: first.what.clone(), group: first.group, thin: first.thin, runs }
            })
            .collect()
    }

    fn has(&self, arm: &str) -> bool {
        self.runs.iter().all(|r| r.arms.contains_key(arm))
    }

    /// One number per seed.
    fn each<'a>(&'a self, arm: &'a str, f: impl Fn(&OuterScore) -> f64 + 'a) -> impl Iterator<Item = f64> + 'a {
        self.runs.iter().map(move |r| f(&r.arms[arm].score))
    }

    fn mean(&self, arm: &str, f: impl Fn(&OuterScore) -> f64) -> f64 {
        self.each(arm, f).sum::<f64>() / self.runs.len() as f64
    }

    /// Share of the TSDF's surface voxels with fewer than `votes` votes, per seed.
    fn shares(&self, votes: u16) -> Vec<f32> {
        self.runs.iter().filter_map(|r| r.arms.get(TSDF_ARMS[0].1)?.tsdf.as_ref().map(|t| t.share_below(votes))).collect()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
pub enum Bound {
    P95,
    Bias,
    Coverage,
    OpenEdge,
    FalseArea,
    InsideArea,
    ExtraLayer,
}

pub const BOUNDS: [Bound; 7] = [Bound::P95, Bound::Bias, Bound::Coverage, Bound::OpenEdge, Bound::FalseArea, Bound::InsideArea, Bound::ExtraLayer];

impl Bound {
    /// By how much `arm` is outside the limit set by `base` (negative: inside), and the size of one
    /// margin.
    fn excess(self, arm: &OuterScore, base: &OuterScore, group: Group, level: Level) -> (f64, f64) {
        match self {
            Bound::P95 => (arm.p95 - base.p95 - 0.02, 0.02),
            Bound::Bias => (arm.bias.abs() - (base.bias.abs() + 0.01).max(0.03), 0.01),
            Bound::Coverage => {
                let points = if group == Group::FewVotes || level != Level::N { 2.0 } else { 0.5 };
                (base.cov025 - arm.cov025 - points, points)
            }
            Bound::OpenEdge => (arm.open_edge_mm - 1.1 * base.open_edge_mm - 20.0, 20.0),
            // A bad baseline is no excuse for false surface from badly placed frames.
            Bound::FalseArea if group == Group::BadPoses => {
                let limit = (0.003 * arm.seen_area_mm2).max(20.0);
                (arm.false_area_mm2 - limit, limit)
            }
            Bound::FalseArea => (arm.false_area_mm2 - base.false_area_mm2 - 5.0, 5.0),
            Bound::InsideArea => {
                let floor = 0.001 * arm.seen_area_mm2;
                (arm.inside_area_mm2 - base.inside_area_mm2.max(floor), floor)
            }
            Bound::ExtraLayer => (arm.extra_layer_pct - base.extra_layer_pct.max(0.1), 0.1),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum State {
    Holds,
    Fails,
    /// Too few seeds to tell.
    AddSeeds,
    /// Still open after [`MAX_SEEDS`]: decided by the mean.
    NotResolved { holds: bool },
}

impl State {
    pub fn fails(self) -> bool {
        matches!(self, State::Fails | State::NotResolved { holds: false })
    }
}

/// Decides one bound from its excess per seed. Returns the mean, its standard error and the state.
fn decide(excess: &[f64]) -> (f64, f64, State) {
    let n = excess.len() as f64;
    let mean = excess.iter().sum::<f64>() / n;
    if excess.len() < 2 {
        return (mean, f64::INFINITY, State::AddSeeds);
    }
    let var = excess.iter().map(|e| (e - mean).powi(2)).sum::<f64>() / (n - 1.0);
    let se = (var / n).sqrt();
    let state = if excess.len() < FIRST_SEEDS {
        State::AddSeeds
    } else if mean + se <= 0.0 {
        State::Holds
    } else if mean - se > 0.0 {
        State::Fails
    } else if excess.len() < MAX_SEEDS {
        State::AddSeeds
    } else {
        State::NotResolved { holds: mean <= 0.0 }
    };
    (mean, se, state)
}

#[derive(Debug, Clone, Serialize)]
pub struct Check {
    pub case: u32,
    pub level: Level,
    pub bound: Bound,
    /// Mean over the seeds of how far the arm is outside the limit (negative: inside).
    pub excess: f64,
    pub std_error: f64,
    pub margin: f64,
    pub seeds: usize,
    pub state: State,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum Outcome {
    /// Every bound holds and there is a gain.
    Better,
    /// Every bound holds.
    Equal,
    Worse,
    AddSeeds,
    /// No case of this group was run.
    NoData,
}

#[derive(Debug, Clone, Serialize)]
pub struct GroupVerdict {
    pub outcome: Outcome,
    pub checks: Vec<Check>,
    /// Coverage within 0.25 mm against the baseline over the cases that count for the gain, points.
    pub gain_points: f64,
    /// Open edges there as a share of the baseline's.
    pub edge_share: f64,
    /// The only case that fails, if it fails by less than one margin: one fix round (with new
    /// seeds from 301) is allowed.
    pub fix_round: Option<u32>,
}

#[derive(Debug, Clone, Serialize)]
pub struct ArmVerdict {
    pub arm: String,
    pub voxel_mm: f32,
    /// Dense cases and those with badly placed frames.
    pub dense: GroupVerdict,
    /// Cases with few frames per spot.
    pub few_votes: GroupVerdict,
}

#[derive(Debug, Clone, Serialize)]
pub struct Verdict {
    /// The surfel arm the 0.4 mm TSDF is compared with, per level: the one with the best coverage.
    pub baselines: BTreeMap<Level, String>,
    pub arms: Vec<ArmVerdict>,
}

impl Verdict {
    pub fn arm(&self, name: &str) -> Option<&ArmVerdict> {
        self.arms.iter().find(|a| a.arm == name)
    }

    /// Cases that need more seeds before the verdict stands, with the number of seeds to run.
    pub fn wanted_seeds(&self) -> BTreeMap<(u32, Level), usize> {
        let mut out = BTreeMap::new();
        for g in self.arms.iter().flat_map(|a| [&a.dense, &a.few_votes]) {
            // A group that already fails needs no more, unless a fix round depends on the rest.
            if g.outcome != Outcome::AddSeeds && g.fix_round.is_none() {
                continue;
            }
            for c in g.checks.iter().filter(|c| c.state == State::AddSeeds) {
                let target = if c.seeds < FIRST_SEEDS { FIRST_SEEDS } else { (c.seeds + MORE_SEEDS).min(MAX_SEEDS) };
                let e = out.entry((c.case, c.level)).or_insert(0);
                *e = target.max(*e);
            }
        }
        out
    }
}

/// Judges the TSDF arms. `cases` may be a part of all cases ([`missing`] tells); the verdict is
/// then one about those only.
pub fn verdict(cases: &[CaseResult]) -> Verdict {
    let judged: Vec<&CaseResult> = cases.iter().filter(|c| c.group != Group::Reported && !c.runs.is_empty()).collect();
    let baselines = baselines(&judged);
    let mut arms = Vec::new();
    for (i, (voxel_mm, own, points)) in TSDF_ARMS.into_iter().enumerate() {
        for arm in [own, points] {
            let has: Vec<&CaseResult> = judged.iter().copied().filter(|c| c.has(arm)).collect();
            if has.is_empty() {
                continue;
            }
            // A user whose part does not fit at 0.4 mm would otherwise get the app's default.
            let base = |level: Level| if i == 0 { baselines[&level].as_str() } else { DEFAULT_ARM };
            let (few, dense): (Vec<_>, Vec<_>) = has.into_iter().partition(|c| c.group == Group::FewVotes);
            arms.push(ArmVerdict { arm: arm.into(), voxel_mm, dense: judge(&dense, arm, base), few_votes: judge(&few, arm, base) });
        }
    }
    Verdict { baselines, arms }
}

fn baselines(judged: &[&CaseResult]) -> BTreeMap<Level, String> {
    let levels: BTreeSet<Level> = judged.iter().map(|c| c.level).collect();
    levels
        .into_iter()
        .map(|level| {
            let of: Vec<&&CaseResult> = judged.iter().filter(|c| c.level == level).collect();
            let mean = |arm: &str| of.iter().map(|c| c.mean(arm, |s| s.cov025)).sum::<f64>() / of.len() as f64;
            let mut best = (DEFAULT_ARM, f64::NEG_INFINITY);
            for (arm, ..) in SURFEL_ARMS.iter().filter(|a| of.iter().all(|c| c.has(a.0))) {
                let m = mean(arm);
                if m > best.1 {
                    best = (*arm, m);
                }
            }
            (level, best.0.to_string())
        })
        .collect()
}

fn judge<'a>(cases: &[&CaseResult], arm: &str, base: impl Fn(Level) -> &'a str) -> GroupVerdict {
    let mut checks = Vec::new();
    for c in cases {
        for bound in BOUNDS {
            let each: Vec<(f64, f64)> =
                c.runs.iter().map(|r| bound.excess(&r.arms[arm].score, &r.arms[base(c.level)].score, c.group, c.level)).collect();
            let (excess, std_error, state) = decide(&each.iter().map(|e| e.0).collect::<Vec<_>>());
            let margin = each.iter().map(|e| e.1).sum::<f64>() / each.len() as f64;
            checks.push(Check { case: c.case, level: c.level, bound, excess, std_error, margin, seeds: each.len(), state });
        }
    }

    // The gain is asked of the thin parts; a group without any uses all its cases.
    let mut gain: Vec<&&CaseResult> = cases.iter().filter(|c| c.thin).collect();
    if gain.is_empty() {
        gain = cases.iter().collect();
    }
    let sum = |f: &dyn Fn(&CaseResult) -> f64| gain.iter().map(|c| f(c)).sum::<f64>();
    let gain_points = sum(&|c| c.mean(arm, |s| s.cov025) - c.mean(base(c.level), |s| s.cov025)) / gain.len().max(1) as f64;
    let (edge, base_edge) = (sum(&|c| c.mean(arm, |s| s.open_edge_mm)), sum(&|c| c.mean(base(c.level), |s| s.open_edge_mm)));
    let edge_share = if base_edge > 0.0 { edge / base_edge } else { 1.0 };

    let failed: Vec<&Check> = checks.iter().filter(|c| c.state.fails()).collect();
    let one_case = failed.first().filter(|f| failed.iter().all(|c| c.case == f.case && c.excess < c.margin)).map(|f| f.case);
    let outcome = if cases.is_empty() {
        Outcome::NoData
    } else if !failed.is_empty() {
        Outcome::Worse
    } else if checks.iter().any(|c| c.state == State::AddSeeds) {
        Outcome::AddSeeds
    } else if gain_points >= GAIN_POINTS || edge_share <= GAIN_EDGE_SHARE {
        Outcome::Better
    } else {
        Outcome::Equal
    };
    GroupVerdict { outcome, checks, gain_points, edge_share, fix_round: one_case }
}

/// Judged cases of the plan that `have` lacks.
pub fn missing(have: &[CaseResult]) -> Vec<(u32, Level)> {
    let have: BTreeSet<_> = have.iter().map(|c| (c.case, c.level)).collect();
    let all = cases().into_iter().filter(|c| c.group != Group::Reported);
    all.flat_map(|c| c.levels.iter().map(move |l| (c.id, *l))).filter(|k| !have.contains(k)).collect()
}

/// When the tool refuses a pass for too few views (`TsdfReport::check_votes`): more than
/// `max_share` of the surface voxels have fewer than `min_votes` votes.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct FewVotesRule {
    pub min_votes: u16,
    pub max_share: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RuleCheck {
    /// Failing few-frame cases that at least one seed lets through.
    pub let_through: Vec<(u32, Level)>,
    /// Case 23 where at least one seed is refused.
    pub refused_dense: Vec<(u32, Level)>,
    /// Other dense cases it would refuse, and few-frame cases that would have been fine: a loss,
    /// not a fault.
    pub refused_good: Vec<(u32, Level)>,
}

impl RuleCheck {
    pub fn passes(&self) -> bool {
        self.let_through.is_empty() && self.refused_dense.is_empty()
    }
}

/// The dense one-sided case the rule must accept.
const MUST_ACCEPT: u32 = 23;

fn few_votes_failures(arm: &ArmVerdict) -> BTreeSet<(u32, Level)> {
    arm.few_votes.checks.iter().filter(|c| c.state.fails()).map(|c| (c.case, c.level)).collect()
}

/// Whether `rule` refuses the few-frame cases in which `arm` fails and accepts case 23.
pub fn check_rule(rule: FewVotesRule, cases: &[CaseResult], arm: &ArmVerdict) -> RuleCheck {
    let failing = few_votes_failures(arm);
    let mut out = RuleCheck { let_through: vec![], refused_dense: vec![], refused_good: vec![] };
    for c in cases.iter().filter(|c| c.group != Group::Reported) {
        let key = (c.case, c.level);
        let shares = c.shares(rule.min_votes);
        let refused = shares.iter().filter(|s| **s > rule.max_share).count();
        if failing.contains(&key) {
            if refused < shares.len() {
                out.let_through.push(key);
            }
        } else if refused > 0 {
            if c.case == MUST_ACCEPT { &mut out.refused_dense } else { &mut out.refused_good }.push(key);
        }
    }
    out
}

/// The rule that keeps the failing few-frame cases farthest from all dense ones (as a ratio of the
/// shares), with the share halfway between them, and that ratio. `None` if no number of votes
/// separates them. For the calibration seeds 1-8 only.
pub fn calibrate(cases: &[CaseResult], arm: &ArmVerdict) -> Option<(FewVotesRule, f32)> {
    let failing = few_votes_failures(arm);
    let mut best: Option<(FewVotesRule, f32)> = None;
    for min_votes in 2..=64u16 {
        let shares = |refuse: bool| {
            let of = |c: &&CaseResult| if refuse { failing.contains(&(c.case, c.level)) } else { matches!(c.group, Group::Dense | Group::BadPoses) };
            cases.iter().filter(of).flat_map(|c| c.shares(min_votes)).collect::<Vec<f32>>()
        };
        let (bad, good) = (shares(true), shares(false));
        if bad.is_empty() || good.is_empty() {
            return None;
        }
        let (low, high) = (bad.into_iter().fold(f32::MAX, f32::min), good.into_iter().fold(0f32, f32::max).max(0.001));
        let ratio = low / high;
        if ratio > 1.0 && best.is_none_or(|b| ratio > b.1) {
            best = Some((FewVotesRule { min_votes, max_share: (low * high).sqrt() }, ratio));
        }
    }
    best
}

/// The results as Markdown: one table per case and level (mean over the seeds), then the verdicts.
pub fn report(cases: &[CaseResult], v: &Verdict) -> String {
    let mut s = String::new();
    for c in cases {
        let r = &c.runs[0];
        let _ = writeln!(s, "\n### Case {} {:?}: {} ({:?}, {} seeds)\n", c.case, c.level, c.what, c.group, c.runs.len());
        let mean = |f: &dyn Fn(&CaseRun) -> f64| c.runs.iter().map(f).sum::<f64>() / c.runs.len() as f64;
        let _ = writeln!(
            s,
            "{} frames, {:.1} stored, {:.1} of the badly placed ones among them; {:.0} mm² seen, {} of {} samples; {:.0} s per seed\n",
            r.frames,
            mean(&|r| r.stored as f64),
            mean(&|r| r.bad_stored as f64),
            r.arms.values().next().map_or(0.0, |a| a.score.seen_area_mm2),
            r.arms.values().next().map_or(0, |a| a.score.seen),
            r.samples,
            mean(&|r| r.seconds),
        );
        let _ = writeln!(s, "| Arm | ≤0.25 mm % | ± | ≤0.10 | bias | p95 | p99 | open edge | false | inside | extra % | frames | s fuse / mesh |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|");
        let order = SURFEL_ARMS.iter().map(|a| a.0).chain(TSDF_ARMS.iter().flat_map(|a| [a.1, a.2])).chain([crate::tsdf_compare::ALL_FRAMES_ARM]);
        for arm in order.filter(|a| c.has(a)) {
            let m = |f: &dyn Fn(&OuterScore) -> f64| c.mean(arm, f);
            let cov: Vec<f64> = c.each(arm, |s| s.cov025).collect();
            let se = decide(&cov).1;
            let mark = if v.baselines.get(&c.level).is_some_and(|b| b == arm) { " (base)" } else { "" };
            let _ = writeln!(
                s,
                "| {arm}{mark} | {:.2} | {} | {:.1} | {:+.3} | {:.3} | {:.3} | {:.0} | {:.1} | {:.1} | {:.2} | {:.0} | {:.1} / {:.1} |",
                m(&|s| s.cov025),
                if se.is_finite() { format!("{se:.2}") } else { "-".into() },
                m(&|s| s.cov010),
                m(&|s| s.bias),
                m(&|s| s.p95),
                m(&|s| s.p99),
                m(&|s| s.open_edge_mm),
                m(&|s| s.false_area_mm2),
                m(&|s| s.inside_area_mm2),
                m(&|s| s.extra_layer_pct),
                mean(&|r| r.arms[arm].frames as f64),
                mean(&|r| r.arms[arm].fuse_seconds),
                mean(&|r| r.arms[arm].mesh_seconds),
            );
        }
    }

    let _ = writeln!(s, "\n## Verdict\n");
    let commits: BTreeSet<&str> = cases.iter().flat_map(|c| &c.runs).map(|r| r.commit.as_str()).collect();
    let _ = writeln!(s, "Code: {}", commits.into_iter().collect::<Vec<_>>().join(", "));
    let missing = missing(cases);
    if !missing.is_empty() {
        let names: Vec<String> = missing.iter().map(|(c, l)| format!("{c}{l:?}")).collect();
        let _ = writeln!(s, "\n**Incomplete**, only about the cases above. Missing: {}.", names.join(", "));
    }
    let _ = writeln!(s, "\nBaseline per level: {}", v.baselines.iter().map(|(l, b)| format!("{l:?} = {b}")).collect::<Vec<_>>().join(", "));
    let _ = writeln!(s, "\n| Arm | Group | Outcome | Coverage gain | Open edge / base | Fix round for |\n|---|---|---|---|---|---|");
    for a in &v.arms {
        for (name, g) in [("dense", &a.dense), ("few votes", &a.few_votes)] {
            if g.outcome != Outcome::NoData {
                let fix = g.fix_round.map_or("-".into(), |c| format!("case {c}"));
                let _ = writeln!(s, "| {} | {name} | {:?} | {:+.2} | {:.2} | {fix} |", a.arm, g.outcome, g.gain_points, g.edge_share);
            }
        }
    }
    let _ = writeln!(s, "\nBounds that do not simply hold (excess over the limit, in the bound's unit):\n\n| Arm | Case | Bound | Excess | ± | Seeds | State |\n|---|---|---|---|---|---|---|");
    for a in &v.arms {
        for c in a.dense.checks.iter().chain(&a.few_votes.checks).filter(|c| c.state != State::Holds) {
            // While seeds are missing, only what is outside now is worth a line.
            if c.seeds < FIRST_SEEDS && c.excess <= 0.0 {
                continue;
            }
            let se = if c.std_error.is_finite() { format!("{:.3}", c.std_error) } else { "-".into() };
            let _ = writeln!(s, "| {} | {}{:?} | {:?} | {:+.3} | {se} | {} | {:?} |", a.arm, c.case, c.level, c.bound, c.excess, c.seeds, c.state);
        }
    }

    let _ = writeln!(s, "\nShare of the TSDF's surface voxels with few votes (range over the seeds):\n\n| Case | below 6 | below 9 | below 12 | below 16 | below 24 |\n|---|---|---|---|---|---|");
    for c in cases {
        let _ = write!(s, "| {}{:?} |", c.case, c.level);
        for n in [6, 9, 12, 16, 24] {
            let v = c.shares(n);
            let (lo, hi) = (v.iter().copied().fold(f32::MAX, f32::min), v.iter().copied().fold(0f32, f32::max));
            let _ = if v.is_empty() { write!(s, " - |") } else { write!(s, " {lo:.3}-{hi:.3} |") };
        }
        s.push('\n');
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tsdf_compare::ArmRun;
    use scancraft_tsdf::TsdfReport;

    /// A surface with everything in order.
    fn good(cov: f64) -> OuterScore {
        OuterScore { seen: 1000, seen_area_mm2: 10_000.0, bias: 0.01, p95: 0.10, cov025: cov, open_edge_mm: 100.0, false_area_mm2: 1.0, inside_area_mm2: 1.0, ..Default::default() }
    }

    /// A case where the default surfels score `base`, the other surfel arms a little less, and the
    /// 0.4 mm TSDF arms what `arm(seed)` gives.
    fn case(id: u32, level: Level, group: Group, seeds: u64, base: OuterScore, arm: impl Fn(u64) -> OuterScore) -> CaseResult {
        let runs = (0..seeds)
            .map(|seed| {
                let run = |score: OuterScore| ArmRun { score, ..Default::default() };
                let mut arms: BTreeMap<String, ArmRun> = SURFEL_ARMS.iter().map(|a| (a.0.to_string(), run(OuterScore { cov025: base.cov025 - 5.0, ..base.clone() }))).collect();
                arms.insert(DEFAULT_ARM.into(), run(base.clone()));
                arms.insert("tsdf".into(), run(arm(seed)));
                arms.insert("tsdf_points".into(), run(arm(seed)));
                CaseRun {
                    format: 1,
                    commit: String::new(),
                    case: id,
                    what: String::new(),
                    level,
                    group,
                    thin: true,
                    seed,
                    frames: 0,
                    stored: 0,
                    bad_stored: 0,
                    samples: 0,
                    points_per_frame: 0,
                    unmatched_points: 0,
                    seconds: 0.0,
                    arms,
                }
            })
            .collect();
        CaseResult { case: id, level, what: String::new(), group, thin: true, runs }
    }

    fn dense(arm: impl Fn(u64) -> OuterScore) -> CaseResult {
        case(1, Level::N, Group::Dense, 8, good(95.0), arm)
    }

    /// Alternates round zero with standard error `se` over `n` seeds.
    fn wobble(seed: u64, n: u64, se: f64) -> f64 {
        let size = se * ((n - 1) as f64).sqrt();
        if seed % 2 == 0 { size } else { -size }
    }

    fn outcome(cases: &[CaseResult]) -> Outcome {
        verdict(cases).arm("tsdf").unwrap().dense.outcome
    }

    #[test]
    fn verdict_rules_outcomes() {
        // Coverage, or closed edges, or neither.
        assert_eq!(outcome(&[dense(|_| good(96.0))]), Outcome::Better);
        assert_eq!(outcome(&[dense(|_| OuterScore { open_edge_mm: 50.0, ..good(95.0) })]), Outcome::Better);
        assert_eq!(outcome(&[dense(|_| OuterScore { open_edge_mm: 51.0, ..good(95.9) })]), Outcome::Equal);
        // The gain is asked of the thin cases only.
        let thick = CaseResult { thin: false, case: 12, ..dense(|_| good(99.0)) };
        assert_eq!(outcome(&[dense(|_| good(95.0)), thick]), Outcome::Equal);
        // A gain does not make up for a bound that fails, on any level.
        let bad = case(3, Level::R, Group::Dense, 8, good(95.0), |_| OuterScore { p95: 0.13, ..good(99.0) });
        assert_eq!(outcome(&[dense(|_| good(99.0)), bad]), Outcome::Worse);
        assert_eq!(verdict(&[dense(|_| good(96.0))]).arm("tsdf").unwrap().few_votes.outcome, Outcome::NoData);
    }

    #[test]
    fn verdict_rules_every_bound() {
        let edge = |bound: Bound, group: Group, level: Level, inside: OuterScore, outside: OuterScore| {
            for (score, fails) in [(inside, false), (outside, true)] {
                let v = verdict(&[case(1, level, group, 8, good(95.0), |_| score.clone())]);
                let a = v.arm("tsdf").unwrap();
                let checks = if group == Group::FewVotes { &a.few_votes.checks } else { &a.dense.checks };
                let failed: Vec<Bound> = checks.iter().filter(|c| c.state.fails()).map(|c| c.bound).collect();
                assert_eq!(failed, if fails { vec![bound] } else { vec![] }, "{bound:?} {group:?} {level:?}");
            }
        };
        let g = || good(95.0);
        use Group::*;
        use Level::*;
        edge(Bound::P95, Dense, N, OuterScore { p95: 0.119, ..g() }, OuterScore { p95: 0.121, ..g() });
        edge(Bound::Bias, Dense, N, OuterScore { bias: -0.029, ..g() }, OuterScore { bias: -0.031, ..g() });
        edge(Bound::Coverage, Dense, N, good(94.6), good(94.4));
        edge(Bound::Coverage, BadPoses, N, good(94.6), good(94.4));
        edge(Bound::Coverage, Dense, R, good(93.1), good(92.9));
        edge(Bound::Coverage, Dense, D, good(93.1), good(92.9));
        edge(Bound::Coverage, FewVotes, N, good(93.1), good(92.9));
        edge(Bound::OpenEdge, Dense, N, OuterScore { open_edge_mm: 129.0, ..g() }, OuterScore { open_edge_mm: 131.0, ..g() });
        edge(Bound::FalseArea, Dense, N, OuterScore { false_area_mm2: 5.9, ..g() }, OuterScore { false_area_mm2: 6.1, ..g() });
        // 0.3 % of 10,000 mm², whatever the baseline has.
        edge(Bound::FalseArea, BadPoses, N, OuterScore { false_area_mm2: 29.0, ..g() }, OuterScore { false_area_mm2: 31.0, ..g() });
        edge(Bound::InsideArea, Dense, N, OuterScore { inside_area_mm2: 9.9, ..g() }, OuterScore { inside_area_mm2: 10.1, ..g() });
        edge(Bound::ExtraLayer, Dense, N, OuterScore { extra_layer_pct: 0.09, ..g() }, OuterScore { extra_layer_pct: 0.11, ..g() });
        // A worse baseline moves the limits that follow it, but not the one for bad poses.
        let base = OuterScore { bias: 0.05, inside_area_mm2: 50.0, extra_layer_pct: 1.0, false_area_mm2: 500.0, ..g() };
        let arm = OuterScore { bias: 0.059, inside_area_mm2: 49.0, extra_layer_pct: 0.9, false_area_mm2: 400.0, ..g() };
        assert_eq!(outcome(&[case(1, N, Dense, 8, base.clone(), |_| arm.clone())]), Outcome::Equal);
        assert_eq!(outcome(&[case(7, N, BadPoses, 8, base, |_| arm.clone())]), Outcome::Worse);
    }

    #[test]
    fn verdict_rules_add_seeds_until_the_error_allows_an_answer() {
        // The limit is 0.5 points; the arm is `lost` points behind with standard error 0.3.
        let run = |lost: f64, n: u64| vec![case(1, Level::N, Group::Dense, n, good(95.0), move |s| good(95.0 - lost + wobble(s, n, 0.3)))];
        let state = |c: &[CaseResult]| verdict(c).arm("tsdf").unwrap().dense.checks.iter().find(|c| c.bound == Bound::Coverage).unwrap().state;
        assert_eq!(state(&run(0.1, 8)), State::Holds);
        assert_eq!(state(&run(0.9, 8)), State::Fails);
        // Straddling: 8 more seeds, twice, then the mean decides and says so.
        for (n, target) in [(8, 16), (16, 24)] {
            let c = run(0.4, n);
            assert_eq!((state(&c), outcome(&c)), (State::AddSeeds, Outcome::AddSeeds));
            assert_eq!(verdict(&c).wanted_seeds(), BTreeMap::from([((1, Level::N), target)]));
        }
        assert_eq!((state(&run(0.4, 24)), outcome(&run(0.4, 24))), (State::NotResolved { holds: true }, Outcome::Equal));
        assert_eq!((state(&run(0.6, 24)), outcome(&run(0.6, 24))), (State::NotResolved { holds: false }, Outcome::Worse));
        assert!(verdict(&run(0.6, 24)).wanted_seeds().is_empty());
        // Fewer than 8 seeds never decide anything, however clear they look.
        for n in [1, 2, 7] {
            let c = vec![case(1, Level::N, Group::Dense, n, good(95.0), |_| good(20.0))];
            assert_eq!(outcome(&c), Outcome::AddSeeds);
            assert_eq!(verdict(&c).wanted_seeds(), BTreeMap::from([((1, Level::N), 8)]));
        }
        // Once a case fails clearly, the others need no more seeds.
        let mut c = run(0.4, 8);
        c.push(case(2, Level::N, Group::Dense, 8, good(95.0), |_| good(50.0)));
        assert_eq!(outcome(&c), Outcome::Worse);
        assert!(verdict(&c).wanted_seeds().is_empty());
    }

    #[test]
    fn verdict_rules_fix_round() {
        let fix = |c: &[CaseResult]| verdict(c).arm("tsdf").unwrap().dense.fix_round;
        let near = |id, level| case(id, level, Group::Dense, 8, good(95.0), |_| OuterScore { p95: 0.13, ..good(95.0) });
        // p95 0.01 over its limit, one margin is 0.02.
        assert_eq!(fix(&[dense(|_| good(95.0)), near(3, Level::N)]), Some(3));
        assert_eq!(fix(&[near(3, Level::N), near(3, Level::R)]), Some(3));
        assert_eq!(fix(&[near(3, Level::N), near(4, Level::N)]), None);
        assert_eq!(fix(&[case(3, Level::N, Group::Dense, 8, good(95.0), |_| OuterScore { p95: 0.15, ..good(95.0) })]), None);
        assert_eq!(fix(&[dense(|_| good(95.0))]), None);
        // Whether it is the only one depends on the open bounds: their seeds are still wanted.
        let open = case(5, Level::N, Group::Dense, 8, good(95.0), |s| good(94.6 + wobble(s, 8, 0.3)));
        assert_eq!(verdict(&[near(3, Level::N), open]).wanted_seeds(), BTreeMap::from([((5, Level::N), 16)]));
    }

    #[test]
    fn verdict_rules_baseline_and_groups() {
        let with = |mut c: CaseResult, arm: &str, cov: f64| {
            for r in &mut c.runs {
                r.arms.get_mut(arm).unwrap().score.cov025 = cov;
            }
            c
        };
        // The best surfel arm over all cases of a level, not per case.
        let c = [
            with(case(1, Level::N, Group::Dense, 8, good(95.0), |_| good(96.5)), "surfel_fine", 97.0),
            with(case(3, Level::N, Group::Dense, 8, good(95.0), |_| good(96.5)), "surfel_fine", 94.0),
            case(3, Level::R, Group::Dense, 8, good(80.0), |_| good(90.0)),
            // Only reported: neither baseline nor bounds look at it.
            with(case(20, Level::R, Group::Reported, 8, good(80.0), |_| good(1.0)), "surfel_plain", 100.0),
            case(6, Level::N, Group::FewVotes, 8, good(80.0), |_| good(60.0)),
        ];
        let v = verdict(&c);
        assert_eq!(v.baselines, BTreeMap::from([(Level::N, "surfel_dense".into()), (Level::R, "surfel_dense".into())]));
        let v = verdict(&c[..3]);
        assert_eq!(v.baselines[&Level::N], "surfel_fine");
        let a = v.arm("tsdf").unwrap();
        assert!((a.dense.gain_points - (-0.5 + 2.5 + 10.0) / 3.0).abs() < 1e-9);
        // Few-frame cases fail on their own.
        let v = verdict(&c);
        assert_eq!((v.arm("tsdf").unwrap().dense.outcome, v.arm("tsdf").unwrap().few_votes.outcome), (Outcome::Better, Outcome::Worse));
        // Coarser voxels are compared with the app's default, only where they were run.
        assert!(v.arm("tsdf_05").is_none());
        let mut c = c.to_vec();
        for r in &mut c[0].runs {
            let tsdf = r.arms["tsdf"].clone();
            r.arms.insert("tsdf_07".into(), tsdf);
        }
        let v = verdict(&c[..3]);
        let a = v.arm("tsdf_07").unwrap();
        assert_eq!((a.voxel_mm, a.dense.outcome, a.dense.checks.len()), (0.7, Outcome::Better, BOUNDS.len()));
        assert!((a.dense.gain_points - 1.5).abs() < 1e-9);
        assert!(!missing(&c).is_empty() && !missing(&c).contains(&(1, Level::N)));
    }

    #[test]
    fn few_votes_rule() {
        // `few` of 100 surface voxels have 5 votes, the rest 40.
        let votes = |mut c: CaseResult, few: u64| {
            for r in &mut c.runs {
                let mut votes = vec![0u64; 256];
                (votes[5], votes[40]) = (few, 100 - few);
                r.arms.get_mut("tsdf").unwrap().tsdf = Some(TsdfReport { votes, ..Default::default() });
            }
            c
        };
        let c = [
            votes(case(5, Level::N, Group::FewVotes, 8, good(90.0), |_| good(90.0)), 40),
            votes(case(5, Level::R, Group::FewVotes, 8, good(90.0), |_| good(50.0)), 36),
            votes(case(23, Level::R, Group::Dense, 8, good(90.0), |_| good(90.0)), 4),
            votes(case(3, Level::R, Group::Dense, 8, good(90.0), |_| good(90.0)), 2),
        ];
        let v = verdict(&c);
        let arm = v.arm("tsdf").unwrap();
        let (rule, ratio) = calibrate(&c, arm).unwrap();
        assert!((6..=40).contains(&rule.min_votes) && (rule.max_share - 0.12).abs() < 1e-6 && (ratio - 9.0).abs() < 1e-4, "{rule:?} {ratio}");
        let r = check_rule(rule, &c, arm);
        assert!(r.passes());
        assert_eq!(r.refused_good, [(5, Level::N)]);
        assert_eq!(check_rule(FewVotesRule { max_share: 0.38, ..rule }, &c, arm).let_through, [(5, Level::R)]);
        assert_eq!(check_rule(FewVotesRule { max_share: 0.03, ..rule }, &c, arm).refused_dense, [(23, Level::R)]);
        // Nothing separates them if a dense case has as many weak spots.
        let mut d = c.to_vec();
        d[3] = votes(d[3].clone(), 50);
        assert_eq!(calibrate(&d, verdict(&d).arm("tsdf").unwrap()), None);
    }

    #[test]
    fn the_report_names_what_is_open() {
        let c = [dense(|_| OuterScore { p95: 0.2, ..good(96.0) }), case(3, Level::N, Group::Dense, 1, good(95.0), |_| good(96.0))];
        let s = report(&c, &verdict(&c));
        for part in ["### Case 1 N", "| surfel_dense (base) | 95.00", "| tsdf | dense | Worse |", "| tsdf | 1N | P95 | +0.080 |", "**Incomplete**", "24R"] {
            assert!(s.contains(part), "{part}\n{s}");
        }
    }
}
