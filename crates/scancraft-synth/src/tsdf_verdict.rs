//! Go or no-go for the TSDF. Every bound is a paired difference, seed by seed, against two surfel
//! arms: the one with the best coverage and the app's default. It is decided only when its standard
//! error allows it.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

use serde::Serialize;

use crate::outer::OuterScore;
use crate::tsdf_compare::{cases, CaseRun, Group, Level, DEFAULT_ARM, RESULT_FORMAT, SURFEL_ARMS, TSDF_ARMS};

/// Seeds every case starts with, how many are added while a bound is open, and where that ends.
pub const FIRST_SEEDS: usize = 8;
pub const MORE_SEEDS: usize = 8;
pub const MAX_SEEDS: usize = 24;
/// The gate's seeds start here. 1-8 are for calibration, 101-104 were used while designing.
pub const GATE_SEEDS_FROM: u64 = 201;
/// Gain that makes an arm better: coverage points over the thin cases, or share of the reference's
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
    pub fn holds(self) -> bool {
        matches!(self, State::Holds | State::NotResolved { holds: true })
    }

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
    /// The surfel arm that sets the limit.
    pub against: String,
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
    /// Nothing fails so far, but cases of the plan are missing.
    Incomplete,
    /// No case of this group was run.
    NoData,
}

/// What an arm gains on the thin parts (all parts of a group without thin ones) at one level, against
/// one surfel arm: means over the seeds all those cases have, with standard errors.
#[derive(Debug, Clone, Serialize)]
pub struct Gain {
    pub level: Level,
    pub against: String,
    pub seeds: usize,
    /// Coverage within 0.25 mm, points.
    pub points: f64,
    pub points_error: f64,
    pub open_edge_mm: f64,
    pub open_edge_against_mm: f64,
    /// Whether there are at least [`GAIN_POINTS`] more, or at most [`GAIN_EDGE_SHARE`] of the open
    /// edges left.
    pub state: State,
}

#[derive(Debug, Clone, Serialize)]
pub struct GroupVerdict {
    pub outcome: Outcome,
    /// Cases of the plan without results of this arm.
    pub missing: Vec<(u32, Level)>,
    pub checks: Vec<Check>,
    /// Level N (or the lowest level there is) decides; the others are information.
    pub gains: Vec<Gain>,
    /// The only case that fails, if it fails by less than one margin: one fix round (with new
    /// seeds from 301) is allowed.
    pub fix_round: Option<u32>,
    /// The outcome with each surfel arm alone as the reference.
    pub by_reference: BTreeMap<String, Outcome>,
    /// Seeds to run in all before the outcome stands.
    pub wanted: Vec<(u32, Level, usize)>,
}

impl GroupVerdict {
    /// Whether the choice of the surfel arm to compare with changes the answer: then the outcome is
    /// not a safe one, whatever it says. Arms that still need seeds say nothing yet.
    pub fn depends_on_reference(&self) -> bool {
        let all: Vec<Outcome> = self.by_reference.values().copied().chain([self.outcome]).collect();
        let has = |o: Outcome| all.contains(&o);
        has(Outcome::Worse) && (has(Outcome::Better) || has(Outcome::Equal) || has(Outcome::Incomplete)) || has(Outcome::Better) && has(Outcome::Equal)
    }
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

/// A case and level the verdict wants results of.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Planned {
    pub case: u32,
    pub level: Level,
    pub group: Group,
    pub coarse: bool,
}

/// Every judged case and level of [`cases`].
pub fn planned() -> Vec<Planned> {
    let all = cases().into_iter().filter(|c| c.group != Group::Reported);
    all.flat_map(|c| c.levels.iter().map(move |&level| Planned { case: c.id, level, group: c.group, coarse: c.coarse })).collect()
}

#[derive(Debug, Clone, Serialize)]
pub struct Verdict {
    pub format: u32,
    /// The code and commits the results came from: more than one means they are mixed.
    pub code: Vec<String>,
    pub commits: Vec<String>,
    pub seeds: Vec<u64>,
    /// Cases of the plan without any result.
    pub missing: Vec<(u32, Level)>,
    /// The surfel arm with the best coverage, per level, over the dense and bad-pose cases and over
    /// the few-frame cases. The 0.4 mm TSDF is compared with it and with the app's default.
    pub baselines: BTreeMap<Level, String>,
    pub few_votes_baselines: BTreeMap<Level, String>,
    pub arms: Vec<ArmVerdict>,
}

impl Verdict {
    pub fn arm(&self, name: &str) -> Option<&ArmVerdict> {
        self.arms.iter().find(|a| a.arm == name)
    }

    /// Cases that need more seeds before the verdict stands, with the number of seeds to run.
    pub fn wanted_seeds(&self) -> BTreeMap<(u32, Level), usize> {
        let mut out = BTreeMap::new();
        for &(case, level, seeds) in self.arms.iter().flat_map(|a| a.dense.wanted.iter().chain(&a.few_votes.wanted)) {
            let e = out.entry((case, level)).or_insert(0);
            *e = seeds.max(*e);
        }
        out
    }
}

/// Judges the TSDF arms on `cases`. Without results for all of `plan`, an arm that does not fail is
/// [`Outcome::Incomplete`].
pub fn verdict(cases: &[CaseResult], plan: &[Planned]) -> Verdict {
    let judged: Vec<&CaseResult> = cases.iter().filter(|c| c.group != Group::Reported && !c.runs.is_empty()).collect();
    let (few, dense): (Vec<&CaseResult>, Vec<&CaseResult>) = judged.into_iter().partition(|c| c.group == Group::FewVotes);
    let (dense_best, few_best) = (baselines(&dense), baselines(&few));
    let mut arms = Vec::new();
    for (i, (voxel_mm, own, points)) in TSDF_ARMS.into_iter().enumerate() {
        for arm in [own, points] {
            if !dense.iter().chain(&few).any(|c| c.has(arm)) {
                continue;
            }
            let group = |all: &[&CaseResult], best: &BTreeMap<Level, String>, few: bool| {
                let have: Vec<&CaseResult> = all.iter().copied().filter(|c| c.has(arm)).collect();
                let wanted = plan.iter().filter(|p| (p.group == Group::FewVotes) == few && (i == 0 || p.coarse));
                let missing = wanted.map(|p| (p.case, p.level)).filter(|k| !have.iter().any(|c| (c.case, c.level) == *k)).collect();
                // A user whose part does not fit at 0.4 mm would otherwise get the app's default.
                let references = |level: Level| {
                    let best = best[&level].as_str();
                    if i == 0 && best != DEFAULT_ARM { vec![best, DEFAULT_ARM] } else { vec![DEFAULT_ARM] }
                };
                let mut g = judge(&have, arm, &references, missing);
                let alone = |r: &'static str| (r.to_string(), judge(&have, arm, &|_| vec![r], g.missing.clone()).outcome);
                g.by_reference = SURFEL_ARMS.iter().map(|a| alone(a.0)).collect();
                g
            };
            arms.push(ArmVerdict { arm: arm.into(), voxel_mm, dense: group(&dense, &dense_best, false), few_votes: group(&few, &few_best, true) });
        }
    }
    let runs = || cases.iter().flat_map(|c| &c.runs);
    let names = |f: &dyn Fn(&CaseRun) -> &String| runs().map(|r| f(r).clone()).collect::<BTreeSet<_>>().into_iter().collect();
    Verdict {
        format: RESULT_FORMAT,
        code: names(&|r| &r.code),
        commits: names(&|r| &r.commit),
        seeds: runs().map(|r| r.seed).collect::<BTreeSet<_>>().into_iter().collect(),
        missing: plan.iter().map(|p| (p.case, p.level)).filter(|k| !cases.iter().any(|c| (c.case, c.level) == *k)).collect(),
        baselines: dense_best,
        few_votes_baselines: few_best,
        arms,
    }
}

fn baselines(judged: &[&CaseResult]) -> BTreeMap<Level, String> {
    let levels: BTreeSet<Level> = judged.iter().map(|c| c.level).collect();
    levels
        .into_iter()
        .map(|level| {
            let of: Vec<&&CaseResult> = judged.iter().filter(|c| c.level == level).collect();
            let mean = |arm: &str| of.iter().map(|c| c.mean(arm, |s| s.cov025)).sum::<f64>() / of.len() as f64;
            let mut best = (DEFAULT_ARM, f64::NEG_INFINITY);
            for (arm, ..) in SURFEL_ARMS {
                let m = mean(arm);
                if m > best.1 {
                    best = (arm, m);
                }
            }
            (level, best.0.to_string())
        })
        .collect()
}

/// Seeds to go to from `n`.
fn next_seeds(n: usize) -> usize {
    if n < FIRST_SEEDS { FIRST_SEEDS } else { (n + MORE_SEEDS).min(MAX_SEEDS) }
}

fn judge<'a>(cases: &[&CaseResult], arm: &str, references: &dyn Fn(Level) -> Vec<&'a str>, missing: Vec<(u32, Level)>) -> GroupVerdict {
    let mut checks = Vec::new();
    for c in cases {
        for against in references(c.level) {
            for bound in BOUNDS {
                let each: Vec<(f64, f64)> =
                    c.runs.iter().map(|r| bound.excess(&r.arms[arm].score, &r.arms[against].score, c.group, c.level)).collect();
                let (excess, std_error, state) = decide(&each.iter().map(|e| e.0).collect::<Vec<_>>());
                let margin = each.iter().map(|e| e.1).sum::<f64>() / each.len() as f64;
                checks.push(Check { case: c.case, level: c.level, bound, against: against.into(), excess, std_error, margin, seeds: each.len(), state });
            }
        }
    }

    // The gain is asked of the thin parts; a group without any uses all its cases.
    let thin = cases.iter().any(|c| c.thin);
    let of_level = |level: Level| cases.iter().copied().filter(move |c| c.level == level && (c.thin || !thin));
    let levels: BTreeSet<Level> = cases.iter().filter(|c| c.thin || !thin).map(|c| c.level).collect();
    let gains: Vec<Gain> = levels.iter().flat_map(|&l| references(l).into_iter().map(move |r| (l, r))).map(|(l, r)| gain(&of_level(l).collect::<Vec<_>>(), arm, r, l)).collect();
    // Larger pose errors and drift would drown what happens at the level where finer surfels compete.
    let deciding = || gains.iter().filter(|g| Some(&g.level) == levels.first());
    let gained = deciding().all(|g| g.state.holds());
    let gain_open = !gained && !deciding().any(|g| g.state.fails());

    let failed: Vec<&Check> = checks.iter().filter(|c| c.state.fails()).collect();
    let one_case = failed.first().filter(|f| failed.iter().all(|c| c.case == f.case && c.excess < c.margin)).map(|f| f.case);
    let bound_open = checks.iter().any(|c| c.state == State::AddSeeds);
    let outcome = if cases.is_empty() {
        Outcome::NoData
    } else if !failed.is_empty() {
        Outcome::Worse
    } else if bound_open || gain_open {
        Outcome::AddSeeds
    } else if !missing.is_empty() {
        Outcome::Incomplete
    } else if gained {
        Outcome::Better
    } else {
        Outcome::Equal
    };

    // A group that already fails needs no more, unless a fix round depends on the rest.
    let mut wanted: BTreeMap<(u32, Level), usize> = BTreeMap::new();
    if outcome == Outcome::AddSeeds || one_case.is_some() {
        for c in checks.iter().filter(|c| c.state == State::AddSeeds) {
            wanted.insert((c.case, c.level), next_seeds(c.seeds));
        }
    }
    if outcome == Outcome::AddSeeds && gain_open {
        for g in deciding().filter(|g| g.state == State::AddSeeds) {
            for c in of_level(g.level).filter(|c| c.runs.len() < next_seeds(g.seeds)) {
                let e = wanted.entry((c.case, c.level)).or_insert(0);
                *e = next_seeds(g.seeds).max(*e);
            }
        }
    }
    let wanted = wanted.into_iter().map(|((c, l), n)| (c, l, n)).collect();
    GroupVerdict { outcome, missing, checks, gains, fix_round: one_case, by_reference: BTreeMap::new(), wanted }
}

/// Seeds give the same pose errors in every case, so the cases of a seed are averaged first and the
/// error comes from the seeds they share.
fn gain(cases: &[&CaseResult], arm: &str, against: &str, level: Level) -> Gain {
    let shared: Vec<u64> = cases[0].runs.iter().map(|r| r.seed).filter(|s| cases.iter().all(|c| c.runs.iter().any(|r| r.seed == *s))).collect();
    let each = |f: &dyn Fn(&CaseRun) -> f64| -> Vec<f64> {
        let of_seed = |s: &u64| cases.iter().map(|c| f(c.runs.iter().find(|r| r.seed == *s).expect("a shared seed"))).sum::<f64>();
        shared.iter().map(of_seed).collect()
    };
    let n = cases.len() as f64;
    let missing_points: Vec<f64> = each(&|r| r.arms[arm].score.cov025 - r.arms[against].score.cov025).iter().map(|g| GAIN_POINTS - g / n).collect();
    let (points, points_error, by_points) = decide(&missing_points);
    let (edge, base) = (each(&|r| r.arms[arm].score.open_edge_mm), each(&|r| r.arms[against].score.open_edge_mm));
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
    let too_long: Vec<f64> = edge.iter().zip(&base).map(|(e, b)| e - GAIN_EDGE_SHARE * b).collect();
    // Without open edges there is nothing to close.
    let by_edge = if mean(&base) > 0.0 { decide(&too_long).2 } else { State::Fails };
    let state = if by_points.holds() {
        by_points
    } else if by_edge.holds() || by_points.fails() {
        by_edge
    } else {
        by_points
    };
    Gain { level, against: against.into(), seeds: shared.len(), points: GAIN_POINTS - points, points_error, open_edge_mm: mean(&edge), open_edge_against_mm: mean(&base), state }
}

/// Refuses results that must not be judged together: made with different or uncommitted code
/// (unless `any_code`), or without all arms of their case.
pub fn check_sources(runs: &[CaseRun], any_code: bool) -> Result<(), String> {
    let all = cases();
    for r in runs {
        let case = all.iter().find(|c| c.id == r.case).ok_or(format!("no case {}", r.case))?;
        if let Some(arm) = case.arms().into_iter().find(|a| !r.arms.contains_key(*a)) {
            return Err(format!("case {} {:?} seed {} has no result for {arm}: delete the file and run it again", r.case, r.level, r.seed));
        }
    }
    if any_code {
        return Ok(());
    }
    let code: BTreeSet<&str> = runs.iter().map(|r| r.code.as_str()).collect();
    if code.len() > 1 {
        return Err(format!("results of different code in one folder ({}): use one folder per state of the code", code.into_iter().collect::<Vec<_>>().join(", ")));
    }
    match code.first() {
        Some(c) if !c.chars().all(|c| c.is_ascii_hexdigit()) => Err(format!("the results were made with code that is not committed ({c})")),
        _ => Ok(()),
    }
}

/// The seeds of `asked`, and with `gate` those the gate may add after them.
pub fn judged_seeds(asked: &[u64], gate: bool) -> Result<BTreeSet<u64>, String> {
    let mut out: BTreeSet<u64> = asked.iter().copied().collect();
    let (Some(&first), Some(&last)) = (out.first(), out.last()) else { return Err("no seeds".into()) };
    if gate {
        if first < GATE_SEEDS_FROM {
            return Err(format!("seed {first} is spent: 1-8 are for calibration, 101-104 were used while designing. A gate starts at {GATE_SEEDS_FROM}"));
        }
        out.extend((last + 1..).take(MAX_SEEDS.saturating_sub(out.len())));
    }
    Ok(out)
}

/// When the tool refuses a pass for too few views (`TsdfReport::check_votes`): more than
/// `max_share` of the surface voxels have fewer than `min_votes` votes.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct FewVotesRule {
    pub min_votes: u16,
    pub max_share: f32,
}

impl FewVotesRule {
    /// The calibrated rule (`docs/reports/2026-12-22-tsdf-stage1.md`).
    pub const FROZEN: FewVotesRule = FewVotesRule { min_votes: scancraft_tsdf::FEW_VOTES, max_share: scancraft_tsdf::MAX_FEW_VOTES_SHARE };
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RuleCheck {
    /// Cases to refuse ([`cases_to_refuse`]) that at least one seed lets through.
    pub let_through: Vec<(u32, Level)>,
    /// Case 23 where at least one seed is refused.
    pub refused_dense: Vec<(u32, Level)>,
    /// Other cases of which at least one seed is refused although nothing calls for it: a loss, not a
    /// fault.
    pub refused_good: Vec<(u32, Level)>,
}

impl RuleCheck {
    pub fn passes(&self) -> bool {
        self.let_through.is_empty() && self.refused_dense.is_empty()
    }
}

/// The dense one-sided case the rule must accept.
const MUST_ACCEPT: u32 = 23;
/// The cases with too few frames that the plan wants refused, whether a bound fails in them or not.
const MUST_REFUSE: [u32; 3] = [5, 6, 15];
/// Smallest ratio between the shares of refused and accepted cases that counts as a separation.
const MIN_GAP: f32 = 1.15;

/// Few-frame cases in which a bound fails at some level. The tool does not know the pose error of a
/// pass, so a case that fails at one level has to be refused at all. A bound that is still open after
/// the first seeds counts by its mean: the calibration has no more seeds, and refusing is the safe
/// side.
pub fn few_votes_failures(arm: &ArmVerdict) -> BTreeSet<u32> {
    let fails = |c: &&Check| c.state.fails() || c.state == State::AddSeeds && c.seeds >= FIRST_SEEDS && c.excess > 0.0;
    arm.few_votes.checks.iter().filter(fails).map(|c| c.case).collect()
}

/// The plan's cases 5, 6 and 15, and every other few-frame case in which `arm` fails.
pub fn cases_to_refuse(arm: &ArmVerdict) -> BTreeSet<u32> {
    few_votes_failures(arm).into_iter().chain(MUST_REFUSE).collect()
}

/// Whether `rule` refuses the cases it has to refuse for `arm` and accepts case 23.
pub fn check_rule(rule: FewVotesRule, cases: &[CaseResult], arm: &ArmVerdict) -> RuleCheck {
    let refuse = cases_to_refuse(arm);
    let mut out = RuleCheck { let_through: vec![], refused_dense: vec![], refused_good: vec![] };
    for c in cases.iter().filter(|c| c.group != Group::Reported) {
        let key = (c.case, c.level);
        let shares = c.shares(rule.min_votes);
        let refused = shares.iter().filter(|s| **s > rule.max_share).count();
        if refuse.contains(&c.case) {
            if refused < shares.len() {
                out.let_through.push(key);
            }
        } else if refused > 0 {
            if c.case == MUST_ACCEPT { &mut out.refused_dense } else { &mut out.refused_good }.push(key);
        }
    }
    out
}

/// The rule that refuses the cases it has to, accepts case 23 and refuses the fewest others, with the
/// shares on both sides of the limit at least [`MIN_GAP`] apart (among equals the widest gap). Also
/// returns that ratio; the limit lies halfway. `None` if there is no such rule. For the calibration
/// seeds 1-8 only.
pub fn calibrate(cases: &[CaseResult], arm: &ArmVerdict) -> Option<(FewVotesRule, f32)> {
    let to_refuse = cases_to_refuse(arm);
    let mut best: Option<(usize, f32, FewVotesRule)> = None;
    for min_votes in 2..=64u16 {
        let (mut low, mut others) = (f32::MAX, vec![]);
        for c in cases.iter().filter(|c| c.group != Group::Reported) {
            let shares = c.shares(min_votes);
            if to_refuse.contains(&c.case) {
                low = shares.into_iter().fold(low, f32::min);
            } else if let Some(high) = shares.into_iter().reduce(f32::max) {
                others.push((c.case, high));
            }
        }
        let refused = others.iter().filter(|o| o.1 >= low).count();
        let accepted = others.iter().filter(|o| o.1 < low);
        if low == f32::MAX || refused == others.len() || others.iter().any(|o| o.0 == MUST_ACCEPT && o.1 >= low) {
            continue;
        }
        let high = accepted.map(|o| o.1).fold(0.001, f32::max);
        let ratio = low / high;
        if ratio >= MIN_GAP && best.is_none_or(|b| (refused, -ratio) < (b.0, -b.1)) {
            best = Some((refused, ratio, FewVotesRule { min_votes, max_share: (low * high).sqrt() }));
        }
    }
    best.map(|(_, ratio, rule)| (rule, ratio))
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
            let best = if c.group == Group::FewVotes { &v.few_votes_baselines } else { &v.baselines };
            let mark = if best.get(&c.level).is_some_and(|b| b == arm) { " (base)" } else { "" };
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
    let seeds: Vec<String> = v.seeds.iter().map(u64::to_string).collect();
    let _ = writeln!(s, "Code {} (commit {}), seeds {}", v.code.join(", "), v.commits.join(", "), seeds.join(", "));
    if v.code.len() > 1 {
        let _ = writeln!(s, "\n**Mixed results** of different code.");
    }
    let names = |m: &[(u32, Level)]| m.iter().map(|(c, l)| format!("{c}{l:?}")).collect::<Vec<_>>().join(", ");
    if !v.missing.is_empty() {
        let _ = writeln!(s, "\n**Incomplete**, only about the cases above. Missing: {}.", names(&v.missing));
    }
    let best = |b: &BTreeMap<Level, String>| b.iter().map(|(l, b)| format!("{l:?} = {b}")).collect::<Vec<_>>().join(", ");
    let _ = writeln!(s, "\nBest surfel arm per level: {} (few frames: {}). Every bound must hold against it and against {DEFAULT_ARM}.", best(&v.baselines), best(&v.few_votes_baselines));
    let _ = writeln!(s, "\n| Arm | Group | Outcome | Fix round for | With each surfel arm alone |\n|---|---|---|---|---|");
    let groups = || v.arms.iter().flat_map(|a| [(a, "dense", &a.dense), (a, "few votes", &a.few_votes)]).filter(|g| g.2.outcome != Outcome::NoData);
    for (a, name, g) in groups() {
        let fix = g.fix_round.map_or("-".into(), |c| format!("case {c}"));
        let alone: Vec<String> = SURFEL_ARMS.iter().map(|a| format!("{} {:?}", a.0, g.by_reference[a.0])).collect();
        let warn = if g.depends_on_reference() { ", **not resolved: depends on the surfel arm**" } else { "" };
        let _ = writeln!(s, "| {} | {name} | {:?}{warn} | {fix} | {} |", a.arm, g.outcome, alone.join(", "));
    }
    let _ = writeln!(s, "\nGain (thin parts; the first level of a group decides):\n\n| Arm | Group | Level | Against | Coverage | ± | Open edge / its | Seeds | State |\n|---|---|---|---|---|---|---|---|---|");
    for (a, name, g) in groups() {
        for x in &g.gains {
            let se = if x.points_error.is_finite() { format!("{:.2}", x.points_error) } else { "-".into() };
            let _ = writeln!(s, "| {} | {name} | {:?} | {} | {:+.2} | {se} | {:.0} / {:.0} mm | {} | {:?} |", a.arm, x.level, x.against, x.points, x.open_edge_mm, x.open_edge_against_mm, x.seeds, x.state);
        }
    }
    let _ = writeln!(s, "\nBounds that do not simply hold (excess over the limit, in the bound's unit):\n\n| Arm | Case | Bound | Against | Excess | ± | Seeds | State |\n|---|---|---|---|---|---|---|---|");
    for a in &v.arms {
        for c in a.dense.checks.iter().chain(&a.few_votes.checks).filter(|c| c.state != State::Holds) {
            // While seeds are missing, only what is outside now is worth a line.
            if c.seeds < FIRST_SEEDS && c.excess <= 0.0 {
                continue;
            }
            let se = if c.std_error.is_finite() { format!("{:.3}", c.std_error) } else { "-".into() };
            let _ = writeln!(s, "| {} | {}{:?} | {:?} | {} | {:+.3} | {se} | {} | {:?} |", a.arm, c.case, c.level, c.bound, c.against, c.excess, c.seeds, c.state);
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
                    format: RESULT_FORMAT,
                    commit: "c0de".into(),
                    code: "abc123".into(),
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
                    in_view: 0,
                    points_per_frame: 0,
                    unmatched_points: 0,
                    seconds: 0.0,
                    arms,
                }
            })
            .collect();
        CaseResult { case: id, level, what: String::new(), group, thin: true, runs }
    }

    /// The verdict with `cases` as the whole plan.
    fn verdict(cases: &[CaseResult]) -> Verdict {
        super::verdict(cases, &plan(cases))
    }

    fn plan(cases: &[CaseResult]) -> Vec<Planned> {
        cases.iter().filter(|c| c.group != Group::Reported).map(|c| Planned { case: c.case, level: c.level, group: c.group, coarse: false }).collect()
    }

    fn with(mut c: CaseResult, arm: &str, change: impl Fn(u64, &mut OuterScore)) -> CaseResult {
        for r in &mut c.runs {
            change(r.seed, &mut r.arms.get_mut(arm).unwrap().score);
        }
        c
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
        let with = |c: CaseResult, arm: &str, cov: f64| with(c, arm, |_, s| s.cov025 = cov);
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
        assert_eq!(v.baselines, BTreeMap::from([(Level::N, "surfel_fine".into()), (Level::R, "surfel_dense".into())]));
        assert_eq!(v.few_votes_baselines, BTreeMap::from([(Level::N, "surfel_dense".into())]));
        let v = verdict(&c[..3]);
        assert_eq!(v.baselines[&Level::N], "surfel_fine");
        let a = v.arm("tsdf").unwrap();
        let gains: Vec<(Level, &str, f64)> = a.dense.gains.iter().map(|g| (g.level, g.against.as_str(), (g.points * 1e6).round() / 1e6)).collect();
        assert_eq!(gains, [(Level::N, "surfel_fine", 1.0), (Level::N, "surfel_dense", 1.5), (Level::R, "surfel_dense", 10.0)]);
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
        let mut coarse = plan(&c[..3]);
        coarse[0].coarse = true;
        let v = super::verdict(&c[..3], &coarse);
        let a = v.arm("tsdf_07").unwrap();
        assert_eq!((a.voxel_mm, a.dense.outcome, a.dense.checks.len()), (0.7, Outcome::Better, BOUNDS.len()));
        assert_eq!((a.dense.gains[0].against.as_str(), a.dense.gains[0].points), ("surfel_dense", 1.5));
    }

    #[test]
    fn verdict_rules_both_references_count() {
        // The fine surfels cover 1 point more on average but keep twice the open edge: with them as
        // the only reference the arm would pass, although it is worse than what users have today.
        let c = [with(dense(|_| OuterScore { open_edge_mm: 200.0, ..good(96.9) }), "surfel_fine", |_, s| *s = OuterScore { open_edge_mm: 200.0, ..good(96.0) })];
        let v = verdict(&c);
        assert_eq!(v.baselines[&Level::N], "surfel_fine");
        let g = &v.arm("tsdf").unwrap().dense;
        assert_eq!(g.outcome, Outcome::Worse);
        let failed: Vec<(Bound, &str)> = g.checks.iter().filter(|c| c.state.fails()).map(|c| (c.bound, c.against.as_str())).collect();
        assert_eq!(failed, [(Bound::OpenEdge, "surfel_dense")]);
        // The other way round: good against the default, too little coverage against the best one.
        let c = [with(dense(|_| good(96.4)), "surfel_fine", |_, s| *s = good(97.0))];
        assert_eq!(outcome(&c), Outcome::Worse);
        // Few-frame cases do not choose the reference of the dense ones.
        let few = |cov: f64| with(case(5, Level::N, Group::FewVotes, 8, good(60.0), |_| good(70.0)), "surfel_fine", move |_, s| s.cov025 = cov);
        for cov in [10.0, 90.0] {
            let v = verdict(&[dense(|_| good(96.5)), few(cov)]);
            assert_eq!((v.baselines[&Level::N].as_str(), v.arm("tsdf").unwrap().dense.outcome), ("surfel_dense", Outcome::Better));
            assert_eq!(v.few_votes_baselines[&Level::N], if cov > 60.0 { "surfel_fine" } else { "surfel_dense" });
        }
    }

    #[test]
    fn verdict_rules_say_when_the_reference_decides() {
        assert!(!verdict(&[dense(|_| good(98.0))]).arm("tsdf").unwrap().dense.depends_on_reference());
        // An arm nobody chose has less false surface than the TSDF.
        let c = [with(dense(|_| OuterScore { false_area_mm2: 9.0, ..good(98.0) }), "surfel_cell04", |_, s| s.false_area_mm2 = 0.0)];
        let c = [with(with(c[0].clone(), DEFAULT_ARM, |_, s| s.false_area_mm2 = 9.0), "surfel_plain", |_, s| s.false_area_mm2 = 9.0)];
        let v = verdict(&c);
        let g = &v.arm("tsdf").unwrap().dense;
        assert_eq!((g.outcome, g.by_reference["surfel_cell04"], g.by_reference["surfel_plain"]), (Outcome::Better, Outcome::Worse, Outcome::Better));
        assert!(g.depends_on_reference());
        // An arm that only needs more seeds is no contradiction.
        let mut g = g.clone();
        g.by_reference.values_mut().filter(|o| **o == Outcome::Worse).for_each(|o| *o = Outcome::AddSeeds);
        assert!(!g.depends_on_reference());
        assert!(report(&c, &v).contains("| Better, **not resolved: depends on the surfel arm** |"));
    }

    #[test]
    fn verdict_rules_the_gain_needs_its_error_too() {
        // 1.2 points more: enough with a standard error of 0.1, open with 0.5, then the mean decides.
        let run = |gain: f64, se: f64, n: u64| case(1, Level::N, Group::Dense, n, good(95.0), move |s| good(95.0 + gain + wobble(s, n, se)));
        assert_eq!(outcome(&[run(1.2, 0.1, 8)]), Outcome::Better);
        assert_eq!(outcome(&[run(1.2, 0.5, 8)]), Outcome::AddSeeds);
        assert_eq!(verdict(&[run(1.2, 0.5, 8)]).wanted_seeds(), BTreeMap::from([((1, Level::N), 16)]));
        assert_eq!(outcome(&[run(1.2, 0.5, 24)]), Outcome::Better);
        assert_eq!(outcome(&[run(0.7, 0.5, 24)]), Outcome::Equal);
        assert_eq!(outcome(&[run(0.2, 0.1, 8)]), Outcome::Equal);
        // Cases share the errors of a seed: only common seeds count, and only thin cases get more.
        let mut c = vec![run(1.2, 0.5, 16), CaseResult { case: 2, ..run(1.2, 0.5, 8) }, CaseResult { case: 12, thin: false, ..run(0.0, 0.0, 8) }];
        let v = verdict(&c);
        assert_eq!(v.arm("tsdf").unwrap().dense.gains[0].seeds, 8);
        assert_eq!(v.wanted_seeds(), BTreeMap::from([((2, Level::N), 16)]));
        // One large difference at another level is no gain.
        c = vec![run(0.0, 0.0, 8), CaseResult { case: 2, level: Level::R, ..run(4.9, 0.0, 8) }];
        assert_eq!(outcome(&c), Outcome::Equal);
        // Neither is a surface where nobody has open edges.
        let closed = |s: f64| OuterScore { open_edge_mm: 0.0, ..good(s) };
        let mut c = case(1, Level::N, Group::Dense, 8, closed(95.0), |_| closed(95.0));
        c = with(c, "surfel_fine", |_, s| s.open_edge_mm = 0.0);
        assert_eq!(outcome(&[c]), Outcome::Equal);
    }

    #[test]
    fn verdict_rules_missing_cases() {
        let c = [dense(|_| good(99.0))];
        let v = super::verdict(&c, &planned());
        let g = &v.arm("tsdf").unwrap().dense;
        assert_eq!((g.outcome, v.missing.len(), g.missing.len()), (Outcome::Incomplete, 30, 23));
        assert!(!v.missing.contains(&(1, Level::N)) && !v.missing.iter().any(|m| m.0 == 20));
        let json = serde_json::to_string(&v).unwrap();
        assert!(json.contains("\"outcome\":\"Incomplete\"") && json.contains("\"missing\":[[2,\"N\"]") && json.contains("\"code\":[\"abc123\"]"));
        // What fails, fails; and what needs seeds gets them.
        assert_eq!(super::verdict(&[dense(|_| good(50.0))], &planned()).arm("tsdf").unwrap().dense.outcome, Outcome::Worse);
        // A case in which one seed lacks an arm counts as missing for that arm.
        let mut c = [dense(|_| good(99.0)), case(3, Level::N, Group::Dense, 8, good(95.0), |_| good(99.0))];
        c[1].runs[4].arms.remove("tsdf");
        let v = verdict(&c);
        let g = |arm: &str| (v.arm(arm).unwrap().dense.outcome, v.arm(arm).unwrap().dense.missing.clone());
        assert_eq!((g("tsdf"), g("tsdf_points")), ((Outcome::Incomplete, vec![(3, Level::N)]), (Outcome::Better, vec![])));
    }

    #[test]
    fn results_of_different_code_are_not_judged_together() {
        let runs = |code: &str| {
            let mut r = dense(|_| good(96.0)).runs;
            let any = r[0].arms["tsdf"].clone();
            r.iter_mut().for_each(|r| {
                r.code = code.into();
                r.arms.insert(crate::tsdf_compare::ALL_FRAMES_ARM.into(), any.clone());
            });
            r
        };
        let mixed: Vec<CaseRun> = runs("abc123").into_iter().chain(runs("def456")).collect();
        assert_eq!(check_sources(&runs("abc123"), false), Ok(()));
        assert!(check_sources(&mixed, false).unwrap_err().contains("abc123, def456"));
        assert!(check_sources(&runs("abc123 with changes"), false).is_err());
        assert_eq!((check_sources(&mixed, true), check_sources(&runs("abc123 with changes"), true)), (Ok(()), Ok(())));
        assert!(check_sources(&dense(|_| good(96.0)).runs, true).unwrap_err().contains("tsdf_all_frames"));
    }

    #[test]
    fn a_gate_uses_its_own_seeds() {
        let seeds = |a: &[u64], gate| judged_seeds(a, gate).map(|s| s.into_iter().collect::<Vec<_>>());
        assert_eq!(seeds(&[1, 2], false), Ok(vec![1, 2]));
        assert_eq!(seeds(&(201..=208).collect::<Vec<_>>(), true), Ok((201..=224).collect()));
        assert_eq!(seeds(&(301..=308).collect::<Vec<_>>(), true), Ok((301..=324).collect()));
        for spent in [1, 8, 101, 104, 200] {
            assert!(seeds(&[spent, 201], true).is_err(), "{spent}");
        }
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
            // Nothing wrong with the surface, but the plan wants it refused.
            votes(case(6, Level::R, Group::FewVotes, 8, good(90.0), |_| good(90.0)), 38),
            votes(case(5, Level::R, Group::FewVotes, 8, good(90.0), |_| good(50.0)), 36),
            votes(case(23, Level::R, Group::Dense, 8, good(90.0), |_| good(90.0)), 4),
            votes(case(19, Level::N, Group::FewVotes, 8, good(90.0), |_| good(90.0)), 3),
            votes(case(3, Level::R, Group::Dense, 8, good(90.0), |_| good(90.0)), 2),
        ];
        let v = verdict(&c);
        let arm = v.arm("tsdf").unwrap();
        let (rule, ratio) = calibrate(&c, arm).unwrap();
        assert!((6..=40).contains(&rule.min_votes) && (rule.max_share - 0.12).abs() < 1e-6 && (ratio - 9.0).abs() < 1e-4, "{rule:?} {ratio}");
        let r = check_rule(rule, &c, arm);
        assert_eq!((r.passes(), r.refused_good), (true, vec![]));
        assert_eq!(few_votes_failures(arm), [5].into());
        assert_eq!(check_rule(FewVotesRule { max_share: 0.025, ..rule }, &c, arm).refused_good, [(19, Level::N)]);
        assert_eq!(check_rule(FewVotesRule { max_share: 0.37, ..rule }, &c, arm).let_through, [(5, Level::R)]);
        assert_eq!(check_rule(FewVotesRule { max_share: 0.39, ..rule }, &c, arm).let_through, [(6, Level::R), (5, Level::R)]);
        assert_eq!(check_rule(FewVotesRule { max_share: 0.03, ..rule }, &c, arm).refused_dense, [(23, Level::R)]);
        // A good case with as many weak spots is lost, but case 23 must not be, and a hair's breadth is
        // no separation.
        let with = |i: usize, few: u64| {
            let mut d = c.to_vec();
            d[i] = votes(d[i].clone(), few);
            let v = verdict(&d);
            let arm = v.arm("tsdf").unwrap();
            calibrate(&d, arm).map(|(rule, _)| check_rule(rule, &d, arm))
        };
        let lost = with(5, 50).unwrap();
        assert_eq!((lost.passes(), lost.refused_good), (true, vec![(3, Level::R)]));
        assert_eq!((with(3, 50), with(5, 35)), (None, None));
    }

    #[test]
    fn the_report_names_what_is_open() {
        let c = [dense(|_| OuterScore { p95: 0.2, ..good(96.0) }), case(3, Level::N, Group::Dense, 1, good(95.0), |_| good(96.0))];
        let s = report(&c, &super::verdict(&c, &planned()));
        for part in ["### Case 1 N", "| surfel_dense (base) | 95.00", "| tsdf | dense | Worse |", "| tsdf | 1N | P95 | surfel_dense | +0.080 |", "**Incomplete**", "24R"] {
            assert!(s.contains(part), "{part}\n{s}");
        }
    }
}
