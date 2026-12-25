//! The work behind the Align stage's jobs, without any app state: Align All (every pass against
//! every other, `scancraft_align::align_all`, then a shell-aware joint refinement), Refine All as
//! a before/after comparison, and the per-pass quality read-outs.
//!
//! Passes come in as [`PassInput`]s in their own frames with their current project <- pass
//! transforms; results come back keyed by pass id.

use scancraft_align::quality::QualityConfig;
use scancraft_align::{compose, evaluate, refit_weak_placements, Agreement, Candidate, Consistency, EdgeState, GraphConfig, PassCloud, Quality, RefineConfig, RefineInput, Rejection, RobustAlignment, RobustConfig, Verdict, WeakInput};
use scancraft_core::Transform;

use crate::model::{AlignAmbiguity, AlignCheck, AlignOption};

/// Grid the before/after and per-pass qualities are measured on, mm.
const MEASURE_SAMPLE_MM: f32 = 1.5;

/// Huber threshold of the joint refinement's pose graph, mm.
const REFINE_HUBER_MM: f32 = 1.0;

/// The verdict shown for an automatic alignment: Poor when the fit seen from the other pass
/// contradicts the data, at most Uncertain when aligning the other way round finds a different
/// fit.
pub fn checked_verdict(quality: &Quality, check: Option<&AlignCheck>) -> Verdict {
    let verdict = quality.verdict();
    match check {
        Some(c) if c.reverse.contradicted() => Verdict::Poor,
        Some(c) if c.agreement.is_some() && !c.consistent && verdict == Verdict::Good => Verdict::Fair,
        // Another placement fits almost as well: whichever is shown is a guess, never "Good".
        Some(c) if c.ambiguity.is_some() && verdict == Verdict::Good => Verdict::Fair,
        _ => verdict,
    }
}

/// The verdict of placement `index` of a result: an alternative (index > 0) is a guess however
/// good it looks, so it is at most Fair, whether or not the search flagged an ambiguity.
pub fn placement_verdict(quality: &Quality, check: Option<&AlignCheck>, index: usize) -> Verdict {
    match checked_verdict(quality, check) {
        Verdict::Good if index > 0 => Verdict::Fair,
        v => v,
    }
}

/// The verdict shown for a pass that Align All placed: its own, but never Good when it was placed
/// through an ambiguous pair (another placement fits almost as well, so it is a guess; the rule of
/// [`checked_verdict`], which has no [`AlignCheck`] to read here).
pub fn placed_verdict(quality: &Quality, ambiguous: bool) -> Verdict {
    match quality.verdict() {
        Verdict::Good if ambiguous => Verdict::Fair,
        v => v,
    }
}

/// Whether `model` alone holds the pass `source` at `pose` as a Good fit: by surface that faces the same
/// way, or also `through_a_wall`. Two faces of a wall that nobody measured do not say how far apart they are.
pub fn holds(model: &PassCloud, source: &PassCloud, pose: &Transform, through_a_wall: bool) -> bool {
    let config = QualityConfig::for_sample(MEASURE_SAMPLE_MM);
    let config = if through_a_wall { config } else { QualityConfig { shell_range_mm: 0.0, ..config } };
    evaluate(source, model, pose, config).verdict() == Verdict::Good
}

/// Most placements the preview offers to step through.
pub const MAX_PLACEMENTS: usize = 8;

/// Two placements closer than this (degrees, mm RMS) are one placement in the list.
const SAME_PLACEMENT: (f32, f32) = (1.5, 2.0);

/// The placements of a [`RobustAlignment`] to step through: the best first, then the feature
/// runs and symmetric alternatives that are not Poor and lie at another pose, best score first (at
/// most [`MAX_PLACEMENTS`]). Each carries its own check: its reverse view, how many feature runs
/// agree with *it* (the library's `agreeing` counts them for the best only), the agreement with the
/// closest result found the other way round, and the result's [`AlignAmbiguity`].
pub fn placements(r: &RobustAlignment, source: &[scancraft_align::Oriented], object_only: bool) -> Vec<AlignOption> {
    let limits = RobustConfig::default();
    let probe = scancraft_align::probe(source, 1000);
    let all: Vec<&Candidate> = r.candidates.iter().chain(&r.alternatives).collect();
    let within = |a: &Agreement| a.within(limits.max_rotation_deg, limits.max_offset_mm);
    let between = |a: &Candidate, b: &Candidate| Agreement::between(&a.alignment.transform, &b.alignment.transform, &probe);
    let ambiguity = r.ambiguity.map(|a| AlignAmbiguity { ratio: a.ratio, rival: a.rival.alignment, agreement: a.agreement, before: false });
    let best_score = r.best.score().max(1e-6);
    let mut kept: Vec<&Candidate> = vec![&r.best];
    let mut others: Vec<&Candidate> = all.iter().copied().filter(|c| c.verdict() != Verdict::Poor).collect();
    others.sort_by(|a, b| b.score().total_cmp(&a.score()));
    for c in others {
        if kept.len() >= MAX_PLACEMENTS {
            break;
        }
        if kept.iter().all(|k| !between(k, c).within(SAME_PLACEMENT.0, SAME_PLACEMENT.1)) {
            kept.push(c);
        }
    }
    kept.into_iter()
        .enumerate()
        .map(|(i, c)| {
            // The library's own numbers for the best, the same measures for the others.
            let (agreement, consistent, agreeing) = if i == 0 {
                (r.agreement, r.consistent, r.agreeing)
            } else {
                let agreement = all.iter().filter(|o| o.reversed != c.reversed).map(|o| between(c, o)).min_by(|a, b| a.offset_mm.total_cmp(&b.offset_mm));
                let agreeing = r.candidates.iter().filter(|o| within(&between(c, o))).count();
                (agreement, agreement.as_ref().is_some_and(within), agreeing)
            };
            // Only the best carries the library's direction check; the others were compared with
            // the opposite direction's runs the same way the unseeded check does.
            let (consistency, reverse_check) = if i == 0 {
                (r.consistency, r.reverse_check)
            } else {
                let consistency = match agreement {
                    Some(_) if consistent => Consistency::BothDirections,
                    Some(_) => Consistency::Unconfirmed,
                    None => Consistency::NotChecked,
                };
                (consistency, None)
            };
            let check = AlignCheck { reverse: c.reverse, agreement, consistency, reverse_check, consistent, runs: r.candidates.len(), agreeing, object_only, ambiguity, through_wall: c.through_wall, on_guess: false };
            AlignOption { alignment: c.alignment, check, score_ratio: c.score() / best_score, symmetry: c.symmetry }
        })
        .collect()
}

/// A few words on how a placement was found, for the card's tooltip.
pub fn placement_how(symmetry: Option<scancraft_align::Symmetry>, through_wall: Option<&scancraft_align::ThroughWall>) -> String {
    if let Some(w) = through_wall {
        return format!("found through the wall: the other side of a {}", crate::wall_field::wall_words(w));
    }
    placement_how_symmetry(symmetry).to_string()
}

fn placement_how_symmetry(symmetry: Option<scancraft_align::Symmetry>) -> &'static str {
    use scancraft_align::Symmetry;
    match symmetry {
        None => "found by matching surface features",
        Some(Symmetry::Spin { .. }) => "the pass spun about the surface normal",
        Some(Symmetry::Flip { .. }) => "the pass turned over about an axis in its surface",
        Some(Symmetry::SecondAxis) => "the pass turned half way round about the part's second axis",
        Some(Symmetry::Slide) => "the pass slid along the surface to where the fine detail agrees",
        Some(Symmetry::SpinSlide { .. }) => "the pass spun, then slid along the surface",
    }
}

/// One pass handed to a job.
pub struct PassInput {
    pub id: u32,
    /// project <- pass.
    pub pose: Transform,
    /// In the project frame already (reference or aligned).
    pub placed: bool,
    pub reference: bool,
    /// The pass in its own frame (its object only, unless the whole scene is used).
    pub cloud: PassCloud,
}

/// The settings both jobs use for the joint refinement: robust, and pairing the two faces of a
/// wall so inside and outside scans of a shell part hold each other. `hold_walls`: a pass was placed
/// through a wall, whose thickness was settled then (or given by the user) and must not drift.
pub fn refine_config(hold_walls: bool) -> RefineConfig {
    RefineConfig { huber_mm: Some(REFINE_HUBER_MM), shell: true, hold_walls, ..RefineConfig::default() }
}

/// One number for how well a pair fits, mm: the same-side RMS where the two overlap, else the
/// spread of the wall between an inside and an outside scan (IQR / 1.349 = sigma for a normal
/// distribution). Infinite when neither can be measured.
pub fn fit_error(q: &Quality) -> f32 {
    if q.inliers >= 100 && q.rmse_mm.is_finite() {
        return q.rmse_mm;
    }
    match q.wall() {
        Some(w) => w.iqr_mm / 1.349,
        None => q.rmse_mm,
    }
}

/// Median of the finite values (`None` without any).
pub fn median(values: impl Iterator<Item = f32>) -> Option<f32> {
    let mut v: Vec<f32> = values.filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return None;
    }
    v.sort_by(f32::total_cmp);
    let n = v.len();
    Some(if n % 2 == 1 { v[n / 2] } else { 0.5 * (v[n / 2 - 1] + v[n / 2]) })
}

/// A linked pair before and after refinement.
#[derive(Debug, Clone)]
pub struct EdgeChange {
    pub a: u32,
    pub b: u32,
    /// `a` moved onto `b`, at the old and at the new poses.
    pub before: Quality,
    pub after: Quality,
    /// Wall thickness between the two, when they are an inside and an outside scan, mm.
    pub thickness_mm: Option<f32>,
}

impl EdgeChange {
    pub fn error_before(&self) -> f32 {
        fit_error(&self.before)
    }

    pub fn error_after(&self) -> f32 {
        fit_error(&self.after)
    }

    /// The pair's verdict dropped, or it newly contradicts the data.
    pub fn worse(&self) -> bool {
        let rank = |q: &Quality| match q.verdict() {
            Verdict::Good => 0,
            Verdict::Fair => 1,
            Verdict::Poor => 2,
        };
        rank(&self.after) > rank(&self.before) || (self.after.contradicted() && !self.before.contradicted())
    }
}

/// A joint refinement, to preview before it is accepted.
#[derive(Debug, Clone)]
pub struct RefineOutcome {
    /// New project <- pass transforms of the passes that moved.
    pub poses: Vec<(u32, Transform)>,
    pub edges: Vec<EdgeChange>,
    /// Each moved pass against the others at the new poses.
    pub qualities: Vec<(u32, Quality)>,
    pub seconds: f32,
}

impl RefineOutcome {
    pub fn median_before(&self) -> Option<f32> {
        median(self.edges.iter().map(EdgeChange::error_before))
    }

    pub fn median_after(&self) -> Option<f32> {
        median(self.edges.iter().map(EdgeChange::error_after))
    }

    /// The refinement made things worse and is rejected: the median pair error rose, or one pair
    /// got a worse verdict or now contradicts the data (pierces the other pass, lies below its
    /// table). The median alone lets a wall pair that got worse hide behind same-side pairs that
    /// got slightly better.
    pub fn worse(&self) -> bool {
        let median_rose = match (self.median_before(), self.median_after()) {
            (Some(b), Some(a)) => a > b * 1.01 + 0.005,
            (None, Some(_)) => false,
            (_, None) => true,
        };
        median_rose || self.edges.iter().any(EdgeChange::worse)
    }
}

/// Refines the placed passes jointly (the reference held) and measures every linked pair before
/// and after. `None` when no two passes overlap enough to be linked. `hold_walls`: see [`refine_config`].
pub fn refine_passes(inputs: &[PassInput], hold_walls: bool) -> Option<RefineOutcome> {
    let t0 = std::time::Instant::now();
    let placed: Vec<&PassInput> = inputs.iter().filter(|p| p.placed).collect();
    // Placed passes are all in the project frame: without the reference, holding the first one
    // fixes the frame (otherwise the pose graph could drift as a whole).
    let has_reference = placed.iter().any(|p| p.reference);
    let refine: Vec<RefineInput> = placed.iter().enumerate().map(|(k, p)| RefineInput { cloud: &p.cloud, pose: p.pose, fixed: p.reference || (!has_reference && k == 0) }).collect();
    let result = scancraft_align::refine_global(&refine, &refine_config(hold_walls));
    if result.edges.is_empty() {
        return None;
    }
    let old: Vec<Transform> = placed.iter().map(|p| p.pose).collect();
    let edges = result
        .edges
        .iter()
        .map(|e| EdgeChange {
            a: placed[e.a].id,
            b: placed[e.b].id,
            before: pair_quality(&placed[e.a].cloud, &placed[e.b].cloud, &old[e.a], &old[e.b]),
            after: pair_quality(&placed[e.a].cloud, &placed[e.b].cloud, &result.poses[e.a], &result.poses[e.b]),
            thickness_mm: e.thickness_mm,
        })
        .collect();
    let poses: Vec<(u32, Transform)> = placed.iter().zip(&refine).zip(&result.poses).filter(|((_, r), _)| !r.fixed).map(|((p, _), t)| (p.id, *t)).collect();
    let clouds: Vec<(u32, &PassCloud, Option<Transform>)> = placed.iter().zip(&result.poses).map(|(p, t)| (p.id, &p.cloud, Some(*t))).collect();
    let qualities = pass_qualities(&clouds).into_iter().filter(|(id, _)| poses.iter().any(|(p, _)| p == id)).collect();
    Some(RefineOutcome { poses, edges, qualities, seconds: t0.elapsed().as_secs_f32() })
}

/// Whether the passes `ids` show the same surface as the others where the refinement put them
/// ([`scancraft_align::Quality::faces`]), for those that were in doubt before it: `refine_passes` does
/// not measure that, and without it they would read Good.
pub fn measure_faces(inputs: &[PassInput], outcome: &mut RefineOutcome, ids: &[u32]) {
    let pose = |p: &PassInput| outcome.poses.iter().find(|(id, _)| *id == p.id).map_or(p.pose, |(_, t)| *t);
    let measured: Vec<(u32, Option<scancraft_align::FaceDoubt>)> = inputs
        .iter()
        .filter(|p| p.placed && ids.contains(&p.id))
        .map(|p| {
            let others: Vec<PassCloud> = inputs.iter().filter(|o| o.placed && o.id != p.id).map(|o| scancraft_align::quality::moved(&o.cloud, &pose(o))).collect();
            (p.id, scancraft_align::faces_at(&p.cloud, &others, &pose(p)))
        })
        .collect();
    for (id, faces) in measured {
        if let Some((_, q)) = outcome.qualities.iter_mut().find(|(q, _)| *q == id) {
            q.faces = faces;
        }
    }
}

/// `a` moved onto `b`, both placed in the project frame by their poses.
fn pair_quality(a: &PassCloud, b: &PassCloud, pose_a: &Transform, pose_b: &Transform) -> Quality {
    let relative = compose(&pose_b.inverse(), pose_a);
    evaluate(a, b, &relative, QualityConfig::for_sample(MEASURE_SAMPLE_MM))
}

/// Each placed pass (pose `Some`) against the union of the other placed ones, in the project
/// frame, on the app's measuring grid (`scancraft_align::pass_qualities`).
pub fn pass_qualities(passes: &[(u32, &PassCloud, Option<Transform>)]) -> Vec<(u32, Quality)> {
    scancraft_align::pass_qualities(passes, MEASURE_SAMPLE_MM)
}

/// What became of one pair in Align All.
#[derive(Debug, Clone, PartialEq)]
pub enum EdgeKind {
    /// Measured directly and used to place a pass.
    Placed,
    /// Measured directly; kept, and it agrees with the placement.
    Confirmed,
    /// Measured, but not used.
    Rejected(String),
    /// Not measured usefully; follows from the placements through `via`.
    Composed { via: Vec<u32> },
}

/// One pair in the Align All report.
#[derive(Debug, Clone)]
pub struct EdgeReport {
    pub from: u32,
    pub to: u32,
    pub kind: EdgeKind,
    /// `from` moved onto `to`; `None` when nothing was found or a composed pair was not scored.
    pub quality: Option<Quality>,
    pub verdict: Option<Verdict>,
    /// Aligning the pair the other way round, against the result.
    pub agreement: Option<Agreement>,
    /// How the direction check was decided. On a [`Consistency::ReverseIcp`] edge `agreement`
    /// holds the *unseeded* runs, which by definition disagree: the numbers to show are
    /// [`EdgeReport::reverse_check`] then, not `agreement`.
    pub consistency: Consistency,
    /// What a seeded reverse ICP found, when one decided a [`Consistency::ReverseIcp`] edge.
    pub reverse_check: Option<Agreement>,
    /// Another placement of the pair fits almost as well: the pair's own, or for a composed pair
    /// the strongest on the way.
    pub ambiguity: Option<PairAmbiguity>,
    /// The pair was placed through a wall ([`scancraft_align::ThroughWall`]).
    pub through_wall: Option<scancraft_align::ThroughWall>,
}

/// How ambiguous a pair, or the placement of a pass, is.
#[derive(Debug, Clone, Copy)]
pub struct PairAmbiguity {
    /// The rival's score over the best placement's (0.7 and up is ambiguous).
    pub ratio: f32,
    /// How far the rival lies from the placement (`None` for a composed pair).
    pub agreement: Option<Agreement>,
    /// The pair (pass ids) the rival belongs to: for a placement, the pair it was placed through.
    pub pair: (u32, u32),
}

impl EdgeReport {
    /// The verdict to show: never Good for a guess.
    pub fn shown_verdict(&self) -> Option<Verdict> {
        self.verdict.map(|v| if v == Verdict::Good && self.is_guess() { Verdict::Fair } else { v })
    }

    /// Another placement fits almost as well, or the pair lies on the two sides of a wall on weak
    /// evidence or of an open thickness.
    pub fn is_guess(&self) -> bool {
        self.ambiguity.is_some() || self.through_wall.is_some_and(|w| !w.settled())
    }
}

/// Where Align All puts one pass.
#[derive(Debug, Clone)]
pub struct Placement {
    pub id: u32,
    /// project <- pass; `None` when it could not be connected to the reference.
    pub pose: Option<Transform>,
    /// Against the other placed passes at the final poses.
    pub quality: Option<Quality>,
    /// The pass it was placed from.
    pub parent: Option<u32>,
    pub reference: bool,
    /// The pass was placed through a pair with a rival (its own pair with the parent, or one
    /// further up the tree): its place is a guess between them, however well it fits.
    pub ambiguity: Option<PairAmbiguity>,
    /// Where the graph (and the joint refinement) put the pass; `pose` differs once a rival
    /// placement is shown for it or a pass it hangs from.
    pub measured_pose: Option<Transform>,
    /// The strongest rival of the pass's own pair with its parent (`None` when that pair is clear,
    /// or the ambiguity comes from further up the tree).
    pub rival: Option<Rival>,
    /// The pass's overlap held it weakly: a re-fit against the union of the other placed passes
    /// moved it this far (mm), over `scancraft_align::SLID_LIMIT_MM`, and fits at least as well.
    /// The pose shown is the re-fit's. Never Good.
    pub weak: Option<f32>,
    /// The pass was placed as the other face of a thin wall that shares no surface with its
    /// parent ([`scancraft_align::ThroughWall`], from the pair it was placed through).
    pub through_wall: Option<scancraft_align::ThroughWall>,
    /// Another pair of scans says this pass lies elsewhere: a Good, confirmed pair rejected as
    /// a broken cycle contradicts where the tree put it ([`scancraft_align::GraphResult::contested`],
    /// inherited down the tree there). Never Good.
    pub contested: bool,
    /// The pass was placed through a pair whose own verdict was not Good
    /// ([`scancraft_align::GraphResult::uncertain`], which counts the pass's own pair only): the
    /// pair did not hold it surely, so the placement is a guess however well the union fits it.
    /// Never Good.
    pub through_uncertain: bool,
}

/// The rival placement of a pass against its parent, to step to ([`AlignAllOutcome::switch`]).
#[derive(Debug, Clone, Copy)]
pub struct Rival {
    /// parent <- pass, as the rival has it.
    pub relative: Transform,
    /// The rival's score over the best placement's.
    pub ratio: f32,
    /// The rival is shown instead of the best placement.
    pub chosen: bool,
}

impl Placement {
    /// The verdict to show for the pass: its quality's, never Good when it is ambiguous,
    /// weakly held or contested by another pair.
    pub fn shown_verdict(&self) -> Option<Verdict> {
        if self.moved_from_measured() {
            return None;
        }
        let verdict = self.quality.map(|q| placed_verdict(&q, self.ambiguity.is_some()))?;
        // The surfaces did not hold the pass where it was (it slid along a rim-only overlap): a
        // point in a flat valley is a measured placement only as far as the other passes agree.
        // Another pair of scans says it lies elsewhere: never a confident result either.
        Some(if (self.weak.is_some() || self.contested || self.through_uncertain) && verdict == Verdict::Good { Verdict::Fair } else { verdict })
    }

    /// A rival placement of this pass or of a pass it hangs from is shown: nothing measured the
    /// pass where it is now.
    pub fn moved_from_measured(&self) -> bool {
        self.pose != self.measured_pose
    }

    /// The wall the pass's shown placement was found through: none once its rival is shown (the
    /// rival is an ordinary pose, the wall belongs to the best placement).
    pub fn shown_wall(&self) -> Option<scancraft_align::ThroughWall> {
        if self.rival.is_some_and(|r| r.chosen) {
            None
        } else {
            self.through_wall
        }
    }
}

/// The result of Align All, to preview before it is accepted.
#[derive(Debug, Clone)]
pub struct AlignAllOutcome {
    pub placements: Vec<Placement>,
    pub edges: Vec<EdgeReport>,
    /// The joint refinement after the graph: kept, or dropped because it made things worse.
    pub refine: Option<RefineSummary>,
    pub seconds: f32,
}

/// How the joint refinement inside Align All went.
#[derive(Debug, Clone, Copy)]
pub struct RefineSummary {
    pub before_mm: Option<f32>,
    pub after_mm: Option<f32>,
    pub kept: bool,
}

impl AlignAllOutcome {
    /// Passes that get a (new) place: connected and not the reference.
    pub fn moved(&self) -> impl Iterator<Item = &Placement> {
        self.placements.iter().filter(|p| p.pose.is_some() && !p.reference)
    }

    pub fn unconnected(&self) -> impl Iterator<Item = &Placement> {
        self.placements.iter().filter(|p| p.pose.is_none())
    }

    /// Shows the other placement of pass `id` against its parent: the rival when the best is
    /// shown, the best again after it. The pass and every pass that hangs from it move together;
    /// the rest keep their places. A pass that moved is no longer measured (`quality` is stale and
    /// the verdict is withheld, see [`Placement::shown_verdict`]). Returns the passes that moved
    /// with their new poses, or `None` when `id` has no rival.
    pub fn switch(&mut self, id: u32) -> Option<Vec<(u32, Transform)>> {
        let at = self.placements.iter().position(|p| p.id == id && p.rival.is_some() && p.measured_pose.is_some() && p.parent.is_some())?;
        if let Some(r) = self.placements[at].rival.as_mut() {
            r.chosen = !r.chosen;
        }
        let before: Vec<Option<Transform>> = self.placements.iter().map(|p| p.pose).collect();
        self.reposition();
        let moved: Vec<(u32, Transform)> = self.placements.iter().zip(&before).filter_map(|(p, old)| (p.pose != *old).then(|| p.pose.map(|t| (p.id, t))).flatten()).collect();
        Some(moved)
    }

    /// The poses from the measured ones and the placements shown: a pass with its rival shown is
    /// its parent's pose composed with the rival's, every other pass keeps its measured pose
    /// relative to its parent.
    fn reposition(&mut self) {
        let n = self.placements.len();
        let parents: Vec<Option<usize>> = self.placements.iter().map(|p| p.parent.and_then(|id| self.placements.iter().position(|q| q.id == id))).collect();
        // Parents first: by depth in the tree.
        let depth = |mut k: usize| {
            let mut d = 0;
            while let Some(parent) = parents[k] {
                k = parent;
                d += 1;
                if d > n {
                    break;
                }
            }
            d
        };
        let mut order: Vec<usize> = (0..n).collect();
        order.sort_by_key(|&k| depth(k));
        // A pass has moved when its own rival is shown or a pass it hangs from has moved.
        let mut moved = vec![false; n];
        for k in order {
            let (Some(measured), Some(parent)) = (self.placements[k].measured_pose, parents[k]) else { continue };
            let (Some(parent_measured), Some(parent_pose)) = (self.placements[parent].measured_pose, self.placements[parent].pose) else { continue };
            let own = self.placements[k].rival.filter(|r| r.chosen);
            moved[k] = own.is_some() || moved[parent];
            let pose = match own {
                Some(r) => compose(&parent_pose, &r.relative),
                // As measured relative to the parent, carried along if the parent moved.
                None if moved[parent] => compose(&parent_pose, &compose(&parent_measured.inverse(), &measured)),
                None => measured,
            };
            self.placements[k].pose = Some(pose);
        }
    }

    /// Placed passes whose place is a guess between rivals.
    pub fn ambiguous(&self) -> impl Iterator<Item = &Placement> {
        self.moved().filter(|p| p.ambiguity.is_some())
    }

    /// The pass was placed through a wall on weak evidence or of an open thickness, or it hangs from a
    /// pass that was: a guess, though nothing else fits as well. (Like an ambiguity, the doubt is
    /// inherited down the tree.)
    pub fn rests_on_wall_guess(&self, p: &Placement) -> bool {
        let mut at = Some(p);
        for _ in 0..=self.placements.len() {
            let Some(q) = at else { break };
            if q.shown_wall().is_some_and(|w| !w.settled() || q.quality.is_some_and(|x| x.verdict() != Verdict::Good)) {
                return true;
            }
            at = q.parent.and_then(|id| self.placements.iter().find(|x| x.id == id));
        }
        false
    }

    /// The verdict to show for a pass: [`Placement::shown_verdict`], and never Good for one that rests on
    /// a guess about a wall or on a placement another pair of scans contradicts.
    pub fn verdict_of(&self, p: &Placement) -> Option<Verdict> {
        p.shown_verdict().map(|v| if v == Verdict::Good && (self.rests_on_wall_guess(p) || self.rests_on_contested(p)) { Verdict::Fair } else { v })
    }

    /// The pass was placed through a pair that was not Good itself. Only the pass's own pair
    /// counts (the library flag is own-edge only): the doubt names the pair that placed this
    /// pass, and a pass whose own pair was Good keeps its verdict even hanging on a guess.
    pub fn rests_on_through_uncertain(&self, p: &Placement) -> bool {
        p.through_uncertain
    }

    /// The pass is contested by another pair of scans, or hangs on a pass that is (like an
    /// ambiguity, the doubt is inherited down the tree).
    pub fn rests_on_contested(&self, p: &Placement) -> bool {
        let mut at = Some(p);
        for _ in 0..=self.placements.len() {
            let Some(q) = at else { break };
            if q.contested {
                return true;
            }
            at = q.parent.and_then(|id| self.placements.iter().find(|x| x.id == id));
        }
        false
    }
}

/// One Align All run's weakly held placements and the placed passes' qualities after the re-fits.
struct WeakRefit {
    /// Per input index: how far the re-fit moved a weakly held pass (mm), `None` when held.
    weak: Vec<Option<f32>>,
    /// Every placed pass against the others at the final poses, a weakly held one marked.
    qualities: Vec<(u32, Quality)>,
}

/// Align All's last step: re-fit every free placed pass alone against the union of the other
/// placed passes, those held (`scancraft_align::refit_weak_placements`, shared with the real-data
/// harness, so both run the same rule: two rounds, the same exclusion). A pass that the union
/// moves further than `SLID_LIMIT_MM`, and whose re-fit fits the union at least as well, was held
/// weakly: its pose is replaced, its measured quality is marked `weak` (so the verdict never reads
/// Good after the outcome is accepted) and it stays flagged however well the union then fits. A
/// re-fit that fits worse is no evidence of a weak hold and changes nothing. `ambiguous[k]`
/// marks a pass whose place is a guess between rivals. Such a pass, and one that is Poor against
/// the others, is not evidence of where the other passes belong and is left out of their unions
/// (it is still re-fitted itself); the reference stays whatever its fit, as it defines the frame.
fn refit_weak_passes(inputs: &[PassInput], poses: &mut [Option<Transform>], ambiguous: &[bool], hold_walls: bool) -> WeakRefit {
    let weak_inputs: Vec<WeakInput> = inputs.iter().enumerate().map(|(k, p)| WeakInput { cloud: &p.cloud, reference: p.reference, ambiguous: ambiguous.get(k).copied().unwrap_or(false) }).collect();
    let weak = refit_weak_placements(&weak_inputs, poses, MEASURE_SAMPLE_MM, &refine_config(hold_walls));
    let scored: Vec<(u32, &PassCloud, Option<Transform>)> = inputs.iter().zip(&*poses).map(|(p, t)| (p.id, &p.cloud, *t)).collect();
    let mut qualities = pass_qualities(&scored);
    for (k, weak) in weak.iter().enumerate() {
        if weak.is_some() {
            if let Some((_, q)) = qualities.iter_mut().find(|(id, _)| *id == inputs[k].id) {
                q.weak = true;
            }
        }
    }
    WeakRefit { weak, qualities }
}

/// Aligns all passes at once: every pair measured, a spanning tree from the reference, missing
/// pairs composed and cycles checked, then a joint shell-aware refinement that is kept only when
/// it lowers the median pair error. Passes need not be placed beforehand; the reference's current
/// pose is kept.
///
/// Without the reference among `inputs` nothing is placed: placing the passes in the frame of
/// another one would mark them aligned in a frame that is not the project's.
pub fn align_all_passes(inputs: &[PassInput], config: &GraphConfig) -> AlignAllOutcome {
    let t0 = std::time::Instant::now();
    let Some(reference) = inputs.iter().position(|p| p.reference) else {
        log::warn!("align all: the reference pass is not among the {} inputs", inputs.len());
        let placements = inputs.iter().map(|p| Placement { id: p.id, pose: None, quality: None, parent: None, reference: false, ambiguity: None, measured_pose: None, rival: None, weak: None, through_wall: None, contested: false, through_uncertain: false }).collect();
        return AlignAllOutcome { placements, edges: Vec::new(), refine: None, seconds: t0.elapsed().as_secs_f32() };
    };
    let clouds: Vec<PassCloud> = inputs.iter().map(|p| p.cloud.clone()).collect();
    let graph = scancraft_align::align_all(&clouds, reference, config);
    let base = inputs.get(reference).map(|p| p.pose).unwrap_or_default();
    let mut poses: Vec<Option<Transform>> = graph.poses.iter().map(|p| p.map(|t| compose(&base, &t))).collect();
    let id = |k: usize| inputs[k].id;
    let hold_walls = graph.edges.iter().any(|e| e.accepted() && e.through_wall.is_some());

    // Joint refinement of the connected passes; kept when it helps.
    let refine = {
        let connected: Vec<PassInput> = inputs
            .iter()
            .zip(&poses)
            .filter_map(|(p, t)| t.map(|t| PassInput { id: p.id, pose: t, placed: true, reference: p.reference, cloud: p.cloud.clone() }))
            .collect();
        refine_passes(&connected, hold_walls).map(|r| {
            let kept = !r.worse();
            if kept {
                for (pid, t) in &r.poses {
                    if let Some(k) = inputs.iter().position(|p| p.id == *pid) {
                        poses[k] = Some(*t);
                    }
                }
            }
            RefineSummary { before_mm: r.median_before(), after_mm: r.median_after(), kept }
        })
    };

    // A pass whose overlap holds it weakly (a rim-only contact) sits in a flat valley: the same
    // surfaces fit as well millimetres away, so its graph pose is a point in that valley rather
    // than a measured one. Re-fit each free pass alone against the union of the other placed
    // passes (those held): a held pass stays, a slid one moves. The re-fit's pose is taken when it
    // fits at least as well, and the pass stays flagged however well the union then fits.
    let ambiguous: Vec<bool> = (0..inputs.len()).map(|k| graph.ambiguous.get(k).is_some_and(|a| a.is_some())).collect();
    let WeakRefit { weak, qualities } = refit_weak_passes(inputs, &mut poses, &ambiguous, hold_walls);
    let placements = inputs
        .iter()
        .enumerate()
        .map(|(k, p)| Placement {
            id: p.id,
            pose: poses[k],
            quality: qualities.iter().find(|(q, _)| *q == p.id).map(|(_, q)| *q),
            parent: graph.parents[k].map(id),
            reference: k == reference,
            ambiguity: graph.ambiguous[k].map(|a| {
                let e = &graph.edges[a.edge];
                PairAmbiguity { ratio: a.ratio, agreement: e.ambiguity.map(|x| x.agreement), pair: (id(e.from), id(e.to)) }
            }),
            measured_pose: poses[k],
            weak: weak[k],
            contested: graph.is_contested(k),
            through_uncertain: graph.is_uncertain(k),
            through_wall: graph.parents[k].and_then(|parent| graph.edges.iter().find(|e| e.joins(k, parent) && e.state == EdgeState::Tree)?.through_wall),
            // The rival of the pass's own pair with its parent, as parent <- pass.
            rival: graph.parents[k].and_then(|parent| {
                let e = graph.edges.iter().find(|e| e.joins(k, parent) && e.state == EdgeState::Tree)?;
                let a = e.ambiguity?;
                let rival = a.rival.alignment.transform;
                Some(Rival { relative: if e.from == k { rival } else { rival.inverse() }, ratio: a.ratio, chosen: false })
            }),
        })
        .collect();
    let mut edges: Vec<EdgeReport> = graph
        .edges
        .iter()
        .map(|e| {
            let kind = match &e.state {
                EdgeState::Tree => EdgeKind::Placed,
                EdgeState::Kept => EdgeKind::Confirmed,
                EdgeState::Unreached => EdgeKind::Rejected("not connected to the reference".into()),
                EdgeState::Rejected(r) => EdgeKind::Rejected(rejection_label(r)),
            };
            let found = e.transform.is_some();
            let ambiguity = e.ambiguity.map(|a| PairAmbiguity { ratio: a.ratio, agreement: Some(a.agreement), pair: (id(e.from), id(e.to)) });
            EdgeReport { from: id(e.from), to: id(e.to), kind, quality: found.then_some(e.quality), verdict: found.then_some(e.verdict), agreement: e.agreement, consistency: e.consistency, reverse_check: e.reverse_check, ambiguity, through_wall: e.through_wall }
        })
        .collect();
    for c in &graph.composed {
        let via = c.path.iter().map(|&k| id(k)).collect();
        let ambiguity = c.ambiguity.map(|a| {
            let e = &graph.edges[a.edge];
            PairAmbiguity { ratio: a.ratio, agreement: None, pair: (id(e.from), id(e.to)) }
        });
        let report = EdgeReport {
            from: id(c.from),
            to: id(c.to),
            kind: EdgeKind::Composed { via },
            quality: c.quality,
            verdict: c.quality.map(|q| q.verdict()),
            agreement: None,
            consistency: Consistency::NotChecked,
            reverse_check: None,
            ambiguity,
            through_wall: None,
        };
        // A composed pair replaces the report of its rejected direct measurement.
        match edges.iter_mut().find(|e| (e.from, e.to) == (report.from, report.to) || (e.from, e.to) == (report.to, report.from)) {
            Some(e) if matches!(e.kind, EdgeKind::Rejected(_)) => {
                let reason = match &e.kind {
                    EdgeKind::Rejected(r) => r.clone(),
                    _ => String::new(),
                };
                log::info!("align all: pair {}-{} {reason}; composed instead", e.from, e.to);
                *e = report;
            }
            Some(_) => {}
            None => edges.push(report),
        }
    }
    AlignAllOutcome { placements, edges, refine, seconds: t0.elapsed().as_secs_f32() }
}

/// Why an edge was not used, for the report.
pub fn rejection_label(r: &Rejection) -> String {
    match r {
        Rejection::Failed(e) => format!("no fit found ({e})"),
        Rejection::Poor => "poor fit".into(),
        Rejection::Inconsistent => "the two directions disagree".into(),
        Rejection::Cycle => "breaks a loop of passes".into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_align::synthetic;

    #[test]
    fn median_and_fit_error() {
        assert_eq!(median([3.0, 1.0, f32::INFINITY, 2.0].into_iter()), Some(2.0));
        assert_eq!(median([4.0, 1.0].into_iter()), Some(2.5));
        assert_eq!(median(std::iter::empty()), None);
        let q = Quality { overlap: 0.4, rmse_mm: 0.3, visibility_conflict: 0.0, inliers: 500, ..Quality::NONE };
        assert_eq!(fit_error(&q), 0.3);
        assert!(fit_error(&Quality::NONE).is_infinite());
    }

    #[test]
    fn the_reverse_view_and_disagreement_lower_the_verdict() {
        let good = Quality { overlap: 0.4, rmse_mm: 0.3, visibility_conflict: 0.01, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        assert_eq!(good.verdict(), Verdict::Good);
        let check = |reverse: Quality, consistent: bool| AlignCheck {
            reverse,
            agreement: Some(Agreement { rotation_deg: if consistent { 0.2 } else { 40.0 }, offset_mm: 1.0 }),
            consistency: if consistent { Consistency::BothDirections } else { Consistency::Unconfirmed },
            reverse_check: None,
            consistent,
            runs: 6,
            agreeing: 3,
            object_only: true,
            ambiguity: None,
            through_wall: None,
            on_guess: false,
        };
        assert_eq!(checked_verdict(&good, None), Verdict::Good);
        assert_eq!(checked_verdict(&good, Some(&check(good, true))), Verdict::Good);
        assert_eq!(checked_verdict(&good, Some(&check(good, false))), Verdict::Fair);
        let under_table = Quality { below_support: 0.3, ..good };
        assert_eq!(checked_verdict(&good, Some(&check(under_table, true))), Verdict::Poor);
        // An alternative placement is a guess even when nothing flagged an ambiguity.
        assert_eq!(placement_verdict(&good, Some(&check(good, true)), 0), Verdict::Good);
        assert_eq!(placement_verdict(&good, Some(&check(good, true)), 1), Verdict::Fair);
        assert_eq!(placement_verdict(&under_table, Some(&check(under_table, true)), 1), Verdict::Poor);
    }

    #[test]
    fn a_reverse_icp_result_carries_the_seeded_check_into_its_placement() {
        // The library reports ReverseIcp with `agreement` holding the disagreeing unseeded runs
        // and the seeded check in `reverse_check`: the placement (what the card shows) must carry
        // both, or the card could only show the numbers that contradict its "Yes".
        let q = Quality { overlap: 0.4, rmse_mm: 0.3, visibility_conflict: 0.01, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        let candidate = Candidate {
            alignment: scancraft_align::Alignment { transform: scancraft_core::Transform::default(), quality: q },
            reverse: q,
            voxel_mm: 1.0,
            reversed: false,
            fine: scancraft_align::FineMatch::NONE,
            reverse_fine: scancraft_align::FineMatch::NONE,
            fine_grazing: scancraft_align::FineMatch::NONE,
            reverse_fine_grazing: scancraft_align::FineMatch::NONE,
            symmetry: None,
            outline: None,
            through_wall: None,
        };
        let agreement = Agreement { rotation_deg: 178.0, offset_mm: 41.3 };
        let reverse_check = Agreement { rotation_deg: 0.34, offset_mm: 2.07 };
        let r = RobustAlignment {
            best: candidate,
            candidates: vec![candidate],
            alternatives: Vec::new(),
            agreement: Some(agreement),
            consistency: Consistency::ReverseIcp,
            reverse_check: Some(reverse_check),
            consistent: true,
            agreeing: 1,
            ambiguity: None,
            wall_search: None,
        };
        let source: Vec<scancraft_align::Oriented> = (0..150).map(|i| (glam::Vec3::new(i as f32, 0.0, 0.0), glam::Vec3::Z)).collect();
        let options = placements(&r, &source, true);
        assert_eq!(options.len(), 1);
        let check = options[0].check;
        assert_eq!(check.consistency, Consistency::ReverseIcp);
        assert_eq!(check.reverse_check, Some(reverse_check));
        assert_eq!(check.agreement, Some(agreement), "the library's own fields are passed through unchanged");
    }

    #[test]
    fn a_worse_refinement_is_flagged() {
        let q = |rmse: f32| Quality { overlap: 0.4, rmse_mm: rmse, visibility_conflict: 0.0, inliers: 500, ..Quality::NONE };
        let edge = |before, after| EdgeChange { a: 1, b: 2, before: q(before), after: q(after), thickness_mm: None };
        let outcome = |edges| RefineOutcome { poses: Vec::new(), edges, qualities: Vec::new(), seconds: 0.0 };
        assert!(!outcome(vec![edge(0.5, 0.3), edge(0.4, 0.35), edge(0.2, 0.25)]).worse());
        assert!(outcome(vec![edge(0.3, 0.5), edge(0.3, 0.4), edge(0.3, 0.2)]).worse());
    }

    #[test]
    fn a_refinement_that_breaks_one_wall_pair_is_flagged() {
        let same = |rmse: f32| Quality { overlap: 0.4, rmse_mm: rmse, visibility_conflict: 0.0, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        let edge = |before: Quality, after: Quality| EdgeChange { a: 1, b: 2, before, after, thickness_mm: None };
        let outcome = |edges| RefineOutcome { poses: Vec::new(), edges, qualities: Vec::new(), seconds: 0.0 };
        // An inside / outside pair meeting only at the lip (at least 100 inliers, so its error
        // is the lip's RMS): after the refinement 4 % of it pierces the other pass.
        let wall = |piercing: f32| Quality {
            overlap: 0.02,
            rmse_mm: 0.1,
            inliers: 150,
            shell: Some(scancraft_align::Shell { pairs: 20_000, fraction: 0.8, offset_mm: -3.0, iqr_mm: 0.3, piercing }),
            ..same(0.1)
        };
        let (before, after) = (wall(0.0), wall(0.04));
        assert_ne!(before.verdict(), Verdict::Poor, "{before:?}");
        assert!(after.contradicted(), "{after:?}");
        let refined = outcome(vec![edge(same(0.4), same(0.3)), edge(same(0.4), same(0.3)), edge(before, after)]);
        assert!(refined.median_after() < refined.median_before(), "the median alone looks better");
        assert!(refined.worse());
        assert!(!outcome(vec![edge(same(0.4), same(0.3)), edge(before, before)]).worse());
    }

    #[test]
    fn a_weakly_held_placement_is_never_shown_as_good() {
        let good = Quality { overlap: 0.4, rmse_mm: 0.3, visibility_conflict: 0.01, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        assert_eq!(placed_verdict(&good, false), Verdict::Good);
        let placement = |weak: Option<f32>| Placement {
            id: 2,
            pose: Some(Transform::default()),
            quality: Some(good),
            parent: Some(1),
            reference: false,
            ambiguity: None,
            measured_pose: Some(Transform::default()),
            rival: None,
            weak,
            through_wall: None,
            contested: false,
            through_uncertain: false,
        };
        assert_eq!(placement(None).shown_verdict(), Some(Verdict::Good));
        // The overlap let the pass slide: the union still fits it, but the surfaces did not hold it.
        assert_eq!(placement(Some(2.4)).shown_verdict(), Some(Verdict::Fair));
        assert!(!placement(Some(2.4)).quality.unwrap().weakly_held(), "the flag is the placement's, not the measurement's");
    }

    #[test]
    fn align_all_without_the_reference_places_nothing() {
        let (passes, _) = synthetic::cover_passes(3.0);
        let inputs: Vec<PassInput> =
            passes.into_iter().enumerate().map(|(k, cloud)| PassInput { id: k as u32 + 1, pose: Transform::default(), placed: false, reference: false, cloud }).collect();
        let outcome = align_all_passes(&inputs, &GraphConfig::default());
        assert_eq!(outcome.moved().count(), 0);
        assert_eq!(outcome.unconnected().count(), inputs.len());
    }

    #[test]
    fn pass_qualities_score_each_pass_against_the_others() {
        let (passes, object_poses) = synthetic::cover_passes(3.0);
        // project (= pass 0's frame) <- pass k.
        let poses: Vec<Transform> = object_poses.iter().map(|p| compose(&object_poses[0], &p.inverse())).collect();
        let scored: Vec<(u32, &PassCloud, Option<Transform>)> = passes.iter().zip(&poses).enumerate().map(|(k, (c, t))| (k as u32 + 1, c, Some(*t))).collect();
        let q = pass_qualities(&scored);
        assert_eq!(q.len(), 3);
        assert!(q.iter().all(|(_, q)| q.verdict() != Verdict::Poor), "{q:?}");
    }

    #[test]
    fn a_rim_slid_placement_is_flagged_and_re_fitted_by_align_all() {
        // Align All's last step on the app's own path: the outside scan is shifted 2 mm along the
        // rim, where its only contact with the inside scans is; the re-fit against the union finds
        // the right place, the flag says the surfaces did not hold it, and the quality is marked.
        let (passes, poses) = synthetic::cover_passes(3.0);
        let truth: Vec<Transform> = poses.iter().map(|p| p.inverse()).collect();
        let drifted = compose(&scancraft_align::rigid(glam::Quat::IDENTITY, glam::Vec3::new(2.0, 0.0, 0.0)), &truth[0]);
        let inputs: Vec<PassInput> = passes
            .iter()
            .enumerate()
            .map(|(k, cloud)| PassInput { id: k as u32 + 1, pose: truth[k], placed: true, reference: k == 1, cloud: cloud.clone() })
            .collect();
        let mut out = vec![Some(drifted), Some(truth[1]), Some(truth[2])];
        let refit = refit_weak_passes(&inputs, &mut out, &[false; 3], false);
        let slid = refit.weak[0].expect("the rim-only contact lets the outside pass slide");
        let probe: Vec<glam::Vec3> = inputs[0].cloud.points.iter().step_by(20).map(|p| p.0).collect();
        let error = |t: &Transform| scancraft_align::displacement_on(t, &truth[0], &probe);
        eprintln!("app rim re-fit: slid {slid:.2} mm, error {:.2} -> {:.2} mm", error(&drifted), error(&out[0].unwrap()));
        assert!(slid > scancraft_align::SLID_LIMIT_MM, "a 2 mm slide is flagged ({slid:.2} mm)");
        assert!(error(&out[0].unwrap()) < 1.0, "the re-fit's pose is taken: {:.2} mm from the truth", error(&out[0].unwrap()));
        assert!(refit.weak[1].is_none() && refit.weak[2].is_none(), "the held passes are not flagged: {:?}", refit.weak);
        let q = refit.qualities.iter().find(|(id, _)| *id == 1).expect("pass 1 scored").1;
        assert!(q.weak, "the measured quality is marked, so Accept keeps the verdict off Good");
        assert_ne!(q.verdict(), Verdict::Good);
    }

    #[test]
    fn a_poor_member_is_left_out_of_the_other_passes_unions_in_align_all() {
        // The app's path (`refit_weak_passes`): the second inside scan is placed 8 mm off, which
        // scores Poor against the others, so the app leaves it out of the outside pass's union
        // (and the outside pass, 2 mm slid, finds the truth). Included, it would hold the outside
        // pass 0.4 mm from the truth. The wrong member is re-fitted itself.
        let (passes, poses) = synthetic::cover_passes(3.0);
        let truth: Vec<Transform> = poses.iter().map(|p| p.inverse()).collect();
        let drifted = compose(&scancraft_align::rigid(glam::Quat::IDENTITY, glam::Vec3::new(2.0, 0.0, 0.0)), &truth[0]);
        let wrong = compose(&scancraft_align::rigid(glam::Quat::IDENTITY, glam::Vec3::new(8.0, 0.0, 0.0)), &truth[2]);
        let inputs: Vec<PassInput> = passes
            .iter()
            .enumerate()
            .map(|(k, cloud)| PassInput { id: k as u32 + 1, pose: truth[k], placed: true, reference: k == 1, cloud: cloud.clone() })
            .collect();
        let probe: Vec<glam::Vec3> = inputs[0].cloud.points.iter().step_by(20).map(|p| p.0).collect();
        let error = |t: &Transform| scancraft_align::displacement_on(t, &truth[0], &probe);
        let mut out = vec![Some(drifted), Some(truth[1]), Some(wrong)];
        let refit = refit_weak_passes(&inputs, &mut out, &[false; 3], false);
        eprintln!("poor member: pass 1 error {:.2} -> {:.2} mm, weak {:?}", error(&drifted), error(&out[0].unwrap()), refit.weak);
        assert!(refit.weak[0].is_some(), "the slid pass is flagged: {:?}", refit.weak);
        assert!(error(&out[0].unwrap()) < 0.2, "the Poor member does not hold the slid pass: {:.2} mm", error(&out[0].unwrap()));
        // The wrong member is itself re-fitted (against the passes that are right): it is brought
        // back, flagged, and its quality is marked weak, so it is never shown as good.
        let probe2: Vec<glam::Vec3> = inputs[2].cloud.points.iter().step_by(20).map(|p| p.0).collect();
        assert!(refit.weak[2].is_some_and(|mm| mm > 5.0), "the wrong member is re-fitted and flagged: {:?}", refit.weak);
        assert!(scancraft_align::displacement_on(&out[2].unwrap(), &truth[2], &probe2) < 0.5, "the wrong member is brought back to the truth");
        let q3 = refit.qualities.iter().find(|(id, _)| *id == 3).expect("pass 3 scored").1;
        assert!(q3.weak && q3.verdict() != Verdict::Good, "{q3:?}");
    }

    /// False-positive check of the weak flag on the app's own Align All, over every generated
    /// synthetic scene with two or more passes (`tools/eval/run.sh` writes them): a pass that
    /// lands within the evaluation's "right" limit (0.5 deg / 0.5 mm of its true pose) must not be
    /// flagged weak. A pass is flagged exactly when the re-fit's pose was taken, so "flagged" is
    /// also "moved by the re-fit". The second count, "differs from the graph", compares with the
    /// alignment graph's own pose and so also includes what the joint refinement changed; it is
    /// reported for information and not asserted.
    ///
    /// Needs the generated scenes: `SCANCRAFT_SYNTH_DATA` (default `$HOME/synth` is not assumed).
    #[test]
    #[ignore = "needs the generated synthetic scenes (SCANCRAFT_SYNTH_DATA)"]
    fn no_correct_synthetic_placement_is_flagged_weak() {
        use std::path::PathBuf;
        use scancraft_synth::app_pipeline::{self, Placed};
        use scancraft_synth::eval::reference_relative;
        let Some(root) = std::env::var_os("SCANCRAFT_SYNTH_DATA").map(PathBuf::from) else {
            eprintln!("SCANCRAFT_SYNTH_DATA is not set; skipping");
            return;
        };
        let cloud = |p: &Placed| PassCloud { points: p.surfels.iter().map(|s| (s.0, s.1)).collect(), views: Vec::new(), support: p.support };
        let mut scenes: Vec<PathBuf> = std::fs::read_dir(&root).expect("read SCANCRAFT_SYNTH_DATA").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
        scenes.sort();
        let (mut correct, mut wrong, mut flagged, mut differs_from_graph) = (0, 0, 0, 0);
        for dir in &scenes {
            let truth = match scancraft_synth::Truth::load(dir) {
                Ok(t) => t,
                Err(_) => continue,
            };
            if truth.passes.len() < 2 {
                continue;
            }
            let passes = app_pipeline::load_passes(dir, &truth).expect("load passes");
            let isolations: Vec<app_pipeline::Isolation> = passes.iter().map(|p| app_pipeline::isolate(&p.points)).collect();
            let true_rel = reference_relative(&passes.iter().map(|p| p.pass_to_part).collect::<Vec<_>>());
            let truth_poses: Vec<Transform> = true_rel.iter().map(app_pipeline::to_transform).collect();
            let placed = app_pipeline::place(&passes, &isolations, &truth_poses, false);
            let inputs: Vec<PassInput> = placed.iter().enumerate().map(|(k, p)| PassInput { id: k as u32 + 1, pose: Transform::default(), placed: k == 0, reference: k == 0, cloud: cloud(p) }).collect();
            let outcome = align_all_passes(&inputs, &GraphConfig::default());
            // The graph's own poses (before the joint refinement and the re-fit), for information.
            let graph = scancraft_align::align_all(&inputs.iter().map(|p| p.cloud.clone()).collect::<Vec<_>>(), 0, &GraphConfig::default());
            for (k, p) in outcome.placements.iter().enumerate() {
                let (Some(pose), false) = (p.pose, p.reference) else { continue };
                let points: Vec<glam::Vec3> = placed[k].surfels.iter().map(|s| s.0).collect();
                let rot = scancraft_align::rotation_angle(pose.rotation, truth_poses[k].rotation).to_degrees();
                let mm = scancraft_align::displacement_on(&pose, &truth_poses[k], &points);
                let right = rot <= 0.5 && mm <= 0.5;
                if right {
                    correct += 1;
                    if p.weak.is_some() {
                        flagged += 1;
                    }
                    if graph.poses.get(k).copied().flatten().is_some_and(|g| g != pose) {
                        differs_from_graph += 1;
                    }
                } else {
                    wrong += 1;
                }
                if p.weak.is_some() {
                    eprintln!("{}: pass {} flagged weak ({:?} mm), {rot:.2} deg / {mm:.2} mm from the truth", dir.file_name().unwrap().to_string_lossy(), p.id, p.weak);
                }
            }
        }
        eprintln!("synthetic Align All: {correct} correct placements ({flagged} flagged weak and moved by the re-fit, {differs_from_graph} differ from the graph's pose), {wrong} wrong placements");
        assert_eq!(flagged, 0, "a correct placement must not be flagged weak ({correct} correct, {wrong} wrong)");
    }

    /// The synthetic shell cover: an outside scan and two inside scans, none placed yet.
    #[test]
    fn align_all_places_inside_and_outside_scans_of_a_shell() {
        let (passes, object_poses) = synthetic::cover_passes(3.0);
        let inputs: Vec<PassInput> = passes
            .into_iter()
            .enumerate()
            .map(|(k, cloud)| PassInput { id: k as u32 + 1, pose: Transform::default(), placed: k == 0, reference: k == 0, cloud })
            .collect();
        let outcome = align_all_passes(&inputs, &GraphConfig::default());
        assert_eq!(outcome.moved().count(), 2, "{:?}", outcome.edges);
        assert_eq!(outcome.unconnected().count(), 0);
        for p in outcome.moved() {
            // project <- pass k = (pass 0 <- part) (pass k <- part)^-1; pass 0's frame is the part's.
            let truth = object_poses[p.id as usize - 1].inverse();
            let pose = p.pose.unwrap();
            let probe = scancraft_align::probe(&inputs[p.id as usize - 1].cloud.points, 500);
            let a = Agreement::between(&pose, &truth, &probe);
            assert!(a.within(0.5, 1.0), "pass {}: {a:?}", p.id);
            let q = p.quality.expect("quality");
            assert_ne!(q.verdict(), Verdict::Poor, "pass {}: {q:?}", p.id);
        }
        // Every pair is reported once.
        assert_eq!(outcome.edges.len(), 3, "{:?}", outcome.edges);
        assert!(outcome.edges.iter().any(|e| matches!(e.kind, EdgeKind::Placed)));
    }
}
