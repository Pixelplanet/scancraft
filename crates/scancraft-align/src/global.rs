//! Global registration without an initial guess: FPFH features matched between the passes,
//! RANSAC over feature correspondences (3-point samples with an edge-length consistency test),
//! the best hypotheses refined by point-to-plane ICP and ranked by overlap and visibility.
//! [`align_robust`] repeats this on several feature grids and in both directions, because one
//! grid or one direction alone is often unlucky on real scans.

use glam::Vec3;
use rayon::prelude::*;
use scancraft_core::Transform;
use scancraft_slam::kabsch::kabsch_align;
use scancraft_slam::point_to_plane::{align, PlaneTarget};

use crate::cloud::{downsample, downsample_to, extent, Index, Rng};
use crate::features::{correspondences, fpfh};
use crate::outline::{outline_match, silhouette_match, OutlineConfig, OutlineMatch, Silhouette};
use crate::quality::{dominant_direction, estimated_conflict, evaluate_sampled, fine_match_both, FineMatch, QualityConfig};
use crate::symmetry::{alternates, near_target, on_the_edge, rested, settle_band, turn_between, turned_and_moved, turned_over, Symmetry};
use crate::thin_wall::{self, ThinWallConfig, ThroughWall};
use crate::wall_thickness::{ThicknessRange, WallPair};
use crate::{rigid, Agreement, AlignError, Alignment, Oriented, PassCloud, Quality, Verdict};

#[derive(Debug, Clone)]
pub struct GlobalConfig {
    /// Feature grid; `None` picks it from the object size (about 1/60 of the diagonal).
    pub voxel_mm: Option<f32>,
    /// Upper bound on the points features are computed for, per pass.
    pub max_feature_points: usize,
    pub ransac_iterations: usize,
    /// Hypotheses refined by ICP and scored.
    pub candidates: usize,
    /// Grid of the final ICP refinement.
    pub fine_voxel_mm: f32,
    pub seed: u64,
}

impl Default for GlobalConfig {
    fn default() -> Self {
        GlobalConfig { voxel_mm: None, max_feature_points: 5000, ransac_iterations: 60_000, candidates: 8, fine_voxel_mm: 1.0, seed: 7 }
    }
}

/// Picks the feature grid for two passes from their size.
pub fn auto_voxel(a: &[Oriented], b: &[Oriented]) -> f32 {
    (extent(a).min(extent(b)) / 60.0).clamp(1.5, 8.0)
}

/// Both passes resampled on one grid, starting at `voxel_mm` and coarsened until neither has
/// more than `max_points`. Returns (source, target, grid used).
pub fn shared_grid(source: &[Oriented], target: &[Oriented], voxel_mm: f32, max_points: usize) -> (Vec<Oriented>, Vec<Oriented>, f32) {
    let mut voxel = voxel_mm;
    loop {
        let (src, tgt) = (downsample(source, voxel), downsample(target, voxel));
        let most = src.len().max(tgt.len());
        if most <= max_points || voxel > 1000.0 {
            return (src, tgt, voxel);
        }
        voxel *= (most as f32 / max_points as f32).sqrt().max(1.1);
    }
}

/// Aligns `source` to `target` (both in their own frames) with no initial guess.
pub fn align_global(source: &PassCloud, target: &PassCloud, config: &GlobalConfig) -> Result<Alignment, AlignError> {
    if source.points.len() < 100 {
        return Err(AlignError::TooFewPoints("moving pass"));
    }
    if target.points.len() < 100 {
        return Err(AlignError::TooFewPoints("reference model"));
    }
    let voxel = config.voxel_mm.unwrap_or_else(|| auto_voxel(&source.points, &target.points));
    let (src, tgt, voxel) = shared_grid(&source.points, &target.points, voxel, config.max_feature_points);
    if src.len() < 30 || tgt.len() < 30 {
        return Err(AlignError::TooFewPoints("after subsampling"));
    }
    let src_index = Index::new(src.iter().map(|p| p.0).collect());
    let tgt_index = Index::new(tgt.iter().map(|p| p.0).collect());
    // One feature radius for both passes: features only compare when measured at one scale.
    let radius = 5.0 * voxel;
    let fs = fpfh(&src, &src_index, radius);
    let ft = fpfh(&tgt, &tgt_index, radius);
    let corr = correspondences(&fs, &ft, 60);
    if corr.len() < 3 {
        return Err(AlignError::NotFound);
    }
    let hypotheses = ransac(&src, &tgt, &corr, voxel, config);
    if hypotheses.is_empty() {
        return Err(AlignError::NotFound);
    }

    // Refine each hypothesis on the feature grid and score it.
    let target_plane = PlaneTarget::new(tgt.iter().map(|p| p.0).collect(), tgt.iter().map(|p| p.1).collect());
    let qconfig = QualityConfig::for_sample(voxel);
    let gates = [3.0 * voxel, 2.0 * voxel, 1.2 * voxel];
    let mut ranked: Vec<(Transform, Quality)> = hypotheses
        .par_iter()
        .map(|h| {
            let r = align(&src, &target_plane, *h, &gates, 8);
            let pose = if r.inliers > 0 { r.pose } else { *h };
            (pose, evaluate_sampled(&src, &tgt, &tgt_index, source, target, &pose, qconfig))
        })
        .collect();
    ranked.sort_by(|a, b| b.1.score().total_cmp(&a.1.score()));
    let (coarse, coarse_quality) = ranked[0];
    log::debug!("global alignment: voxel {voxel:.2} mm, {} correspondences, best coarse {:?}", corr.len(), coarse_quality);
    if coarse_quality.inliers == 0 {
        return Err(AlignError::NotFound);
    }
    // Starts that score about the same on the feature grid can end in different fine optima, so
    // every start close to the best one goes through the fine stage and the best fine result wins.
    // (S3 onto S1 of the Revo shell, coarsest grid: starts scoring 0.117 and 0.115 ended 1.9 mm and
    // 0.6 mm from the marker fit, fine scores 0.65 and 0.70; refining only the first lost the second.)
    let fine_mm = config.fine_voxel_mm.min(voxel);
    let floor = FINE_START_SHARE * coarse_quality.score();
    let starts: Vec<Transform> = ranked.iter().take(MAX_FINE_STARTS).filter(|(_, q)| q.inliers > 0 && q.score() >= floor).map(|(t, _)| *t).collect();
    let refined: Vec<Alignment> = starts.par_iter().map(|t| refine_fine(source, target, *t, fine_mm)).collect();
    Ok(refined.into_iter().reduce(|best, a| if a.quality.score() > best.quality.score() { a } else { best }).unwrap_or_else(|| refine_fine(source, target, coarse, fine_mm)))
}

/// Coarse results scoring at least this share of the best one are refined too ([`align_global`]).
const FINE_START_SHARE: f32 = 0.5;
/// At most this many coarse results are refined ([`align_global`]).
const MAX_FINE_STARTS: usize = 3;

/// Fine point-to-plane ICP from `guess` (target <- source) and the final score.
pub fn refine_fine(source: &PassCloud, target: &PassCloud, guess: Transform, fine_mm: f32) -> Alignment {
    let (src, fine) = downsample_to(&source.points, fine_mm, 60_000);
    let tgt = downsample(&target.points, fine);
    let plane = PlaneTarget::new(tgt.iter().map(|p| p.0).collect(), tgt.iter().map(|p| p.1).collect());
    let gates = [6.0 * fine, 3.0 * fine, 2.0 * fine, 1.2 * fine];
    let r = align(&src, &plane, guess, &gates, 10);
    let transform = if r.inliers > 0 { r.pose } else { guess };
    let index = Index::new(tgt.iter().map(|p| p.0).collect());
    let quality = evaluate_sampled(&src, &tgt, &index, source, target, &transform, QualityConfig::for_sample(fine.max(1.0)));
    Alignment { transform, quality }
}

/// Settings for [`align_robust`].
#[derive(Debug, Clone)]
pub struct RobustConfig {
    /// Settings of each [`align_global`] run; its `voxel_mm` is the base grid (`None`:
    /// [`auto_voxel`]).
    pub global: GlobalConfig,
    /// Feature grids tried, as factors of the base grid.
    pub voxel_factors: Vec<f32>,
    /// Also align the target to the source and invert the results.
    pub both_directions: bool,
    /// Forward and inverse results agree when their rotations differ by at most this...
    pub max_rotation_deg: f32,
    /// ...and they put the source's points at most this far apart (RMS), mm.
    pub max_offset_mm: f32,
    /// Also propose and score the best result's symmetric alternatives ([`crate::symmetry`]), so
    /// that a flat or symmetric part is not placed half way round on a tie, and report
    /// [`RobustAlignment::ambiguity`].
    pub symmetry: bool,
    /// A distinct placement scoring at least this fraction of the best one's makes the result
    /// ambiguous. A better outline or a tie on the shared surface can also
    /// raise a doubt below this ratio.
    pub ambiguity_ratio: f32,
    /// When the ordinary search finds no Good, consistent placement, also try the passes as the
    /// two faces of a thin wall that share no surface ([`crate::thin_wall`]). `None`: never.
    pub thin_wall: Option<ThinWallConfig>,
    /// Also try turned placements moved along the part when the outlines say that an end may be
    /// missing from a pass (`symmetry::turned_and_moved`). Off by default: it proposes
    /// the right placement far more often, but on parts that are nearly symmetric it also finds a
    /// wrong one that fits almost as well as a right best result, which is then no longer Good
    /// (`docs/reports/2026-12-31-align-missing-end.md`). Needs [`RobustConfig::symmetry`].
    pub moved_turns: bool,
}

impl Default for RobustConfig {
    fn default() -> Self {
        RobustConfig { global: GlobalConfig::default(), voxel_factors: vec![0.65, 1.0, 1.5], both_directions: true, max_rotation_deg: 3.0, max_offset_mm: 5.0, symmetry: true, ambiguity_ratio: 0.7, thin_wall: Some(ThinWallConfig::default()), moved_turns: false }
    }
}

/// A placement that pairs at least this share of the pass as the two faces of a wall is taken for one
/// of a pair seen from both sides. Less can be a few side walls that happen to lie close.
const WALL_PAIR_FRACTION: f32 = 0.3;

/// [`Candidate::agrees_in_detail`]: at least this many overlapping sample pairs...
const CLEAN_MIN_PAIRS: usize = 1000;
/// ...of which at most this share is in conflict.
const CLEAN_MAX_CONFLICT: f32 = 0.02;

/// One result of [`align_robust`].
#[derive(Debug, Clone, Copy)]
pub struct Candidate {
    /// target <- source, with its quality measured on the shared fine grid (source moved).
    pub alignment: Alignment,
    /// The same fit judged the other way round (target moved onto the source by the inverse).
    pub reverse: Quality,
    /// Feature grid requested for the run, mm.
    pub voxel_mm: f32,
    /// Found by aligning the target to the source (then inverted).
    pub reversed: bool,
    /// How finely the fit agrees where both passes are measured (source moved).
    pub fine: FineMatch,
    /// The same, target moved onto the source by the inverse.
    pub reverse_fine: FineMatch,
    /// [`Candidate::fine`] judged at the grazing-aware tolerance ([`crate::quality::fine_match_grazing`]).
    pub fine_grazing: FineMatch,
    /// The same, target moved onto the source by the inverse.
    pub reverse_fine_grazing: FineMatch,
    /// Proposed as a symmetric alternative of the best result instead of found by features.
    pub symmetry: Option<Symmetry>,
    /// How the moved pass's through-openings line up with the target's
    /// ([`crate::outline::outline_match`]); `None` unless the pair is two faces of a thin wall
    /// (some result pairs them as a 1-6 mm wall over a good part of the pass), where a placement
    /// can fold one measured face onto the other and miss the holes and slots both faces show.
    pub outline: Option<OutlineMatch>,
    /// Found by moving the source inwards by the wall thickness ([`crate::thin_wall`]): the two
    /// passes see the two faces of a thin wall and share no surface. The placement puts the real
    /// faces this far apart.
    pub through_wall: Option<ThroughWall>,
}

impl Candidate {
    /// The same result with every fine match judged at `tolerance_mm` (see [`FineMatch::at`]).
    pub fn at_tolerance(mut self, tolerance_mm: f32) -> Candidate {
        self.fine = self.fine.at(tolerance_mm);
        self.reverse_fine = self.reverse_fine.at(tolerance_mm);
        self.fine_grazing = self.fine_grazing.at(tolerance_mm);
        self.reverse_fine_grazing = self.reverse_fine_grazing.at(tolerance_mm);
        self
    }

    /// Ranking score: geometric mean of the forward and reverse scores, so a fit that only looks
    /// right from one side ranks low, times the [`FineMatch::factor`] of both sides: a placement
    /// that overlaps more but disagrees with the other pass in the fine detail (the stickers of one
    /// pass on bare surface of the other) ranks below one that overlaps less and agrees.
    pub fn score(&self) -> f32 {
        (self.alignment.quality.score().max(0.0) * self.reverse.score().max(0.0)).sqrt() * (self.fine.factor() * self.reverse_fine.factor()).sqrt()
    }

    /// [`Candidate::score`] with the fine match judged at the grazing-aware tolerance
    /// ([`crate::quality::fine_match_grazing`]): walls seen at a grazing angle scatter more between
    /// two scans, so they count as conflicts less readily. Used by the ambiguity test only; the
    /// ranking stays on `score`.
    pub fn score_grazing(&self) -> f32 {
        (self.alignment.quality.score().max(0.0) * self.reverse.score().max(0.0)).sqrt() * (self.fine_grazing.factor() * self.reverse_fine_grazing.factor()).sqrt()
    }

    /// The placement agrees with the other pass in fine detail over a large part of both, without
    /// conflicts (judged at the grazing-aware tolerance): the stickers, screws and ribs that both
    /// passes saw lie on each other. Nothing else can then be a rival that the stickers do not
    /// rule out.
    pub fn agrees_in_detail(&self) -> bool {
        [&self.fine_grazing, &self.reverse_fine_grazing].iter().all(|f| f.pairs >= CLEAN_MIN_PAIRS && f.conflict <= CLEAN_MAX_CONFLICT)
    }

    /// The forward verdict, Poor when the reverse view contradicts the data.
    pub fn verdict(&self) -> Verdict {
        if self.reverse.contradicted() { Verdict::Poor } else { self.alignment.quality.verdict() }
    }
}

/// How the check that both directions agree ([`RobustAlignment::consistent`]) was decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Consistency {
    /// Only one direction was run: nothing was checked.
    NotChecked,
    /// The unseeded feature runs of both directions found the same fit.
    BothDirections,
    /// The unseeded search the other way round found a different fit, but a fine ICP of the
    /// target onto the source, seeded from the best pose's inverse, settled back on the best pose
    /// and its fit is Good seen from both sides: the best pose is a local minimum of both
    /// directions, not just of the one whose feature search was lucky.
    ///
    /// This is a local check, so it is only used when the rival check ran too
    /// ([`RobustConfig::symmetry`]): a symmetric part can be a minimum of both directions at a
    /// pose that a rival explains nearly as well, and only [`RobustAlignment::ambiguity`] rules
    /// that out.
    ReverseIcp,
    /// The other direction disagrees (or found nothing) and a seeded reverse ICP did not confirm
    /// the best pose.
    Unconfirmed,
}

/// Whether the seeded reverse ICP may confirm the best pose. It is a *local* check, so it only
/// counts when the evidence the decision rests on is there: an unseeded result the other way
/// round to compare with, the rival check actually run (`symmetry`) and reporting no rival, and a
/// best pose that is Good on its own.
fn reverse_icp_may_confirm(config: &RobustConfig, agreement: Option<&Agreement>, ambiguity: Option<&Ambiguity>, verdict: Verdict) -> bool {
    config.symmetry && agreement.is_some() && ambiguity.is_none() && verdict == Verdict::Good
}

/// The result of [`align_robust`].
#[derive(Debug, Clone)]
pub struct RobustAlignment {
    /// The best result of `candidates` and `alternatives` together: `candidates[0]`, or the first
    /// of `alternatives` when a symmetric alternative scores better than every feature result.
    pub best: Candidate,
    /// Every feature run's result, best first (non-Poor before Poor, then by [`Candidate::score`]).
    pub candidates: Vec<Candidate>,
    /// The symmetric alternatives of the best feature result that do not contradict the data
    /// ([`crate::symmetry`]), each forward and once the other way round, best first.
    pub alternatives: Vec<Candidate>,
    /// The best candidate against the closest one found in the other direction; `None` when no
    /// run in the other direction succeeded.
    pub agreement: Option<Agreement>,
    /// How the direction check was decided ([`Consistency`]).
    pub consistency: Consistency,
    /// What the reverse fine ICP seeded from the best pose found: how far its result lies from
    /// the best pose. `None` when it was not run (`NotChecked`, or both directions agreed).
    pub reverse_check: Option<Agreement>,
    /// `consistency` confirmed the fit: either the unseeded feature runs of both directions agree,
    /// or a seeded reverse ICP settled on the best pose with both views Good.
    pub consistent: bool,
    /// Feature results (`candidates`) within the limits of the best one.
    pub agreeing: usize,
    /// Another placement that explains the data nearly as well, or has the better outline, or fits
    /// the surface it shares as closely (its ratio is then below
    /// [`RobustConfig::ambiguity_ratio`], from 0.3): the best result is a guess between them, however
    /// good it looks. `None`: no such rival, or symmetry was not probed. Below the ratio only the
    /// strongest rival is compared.
    pub ambiguity: Option<Ambiguity>,
    /// What the thin-wall search did ([`crate::thin_wall`]); `None` when it was not run (disabled,
    /// or the ordinary placement was settled).
    pub wall_search: Option<WallSearch>,
}

/// What one thin-wall search found and how much of it was refined: a diagnostic of the cost
/// (the refinement is the expensive step) and of the evidence.
#[derive(Debug, Clone, Default)]
pub struct WallSearch {
    /// The poses the coarse search found for the offset source (every thickness and direction).
    pub poses: Vec<crate::thin_wall::WallPose>,
    /// Those of them that pair as two faces of a wall over enough of both passes.
    pub walls: usize,
    /// Distinct poses among them (one per pose and direction): each is refined once.
    pub distinct: usize,
    /// How many were refined ([`thin_wall::settle`]).
    pub polished: usize,
    /// The poses of the refined placements that were kept (every wall placement offered is one of them).
    pub refined: Vec<Transform>,
    /// The points the supporting thicknesses of a placement are counted on ([`thin_wall::supporters`]).
    pub probe: Vec<Vec3>,
}

/// The strongest rival of the best result.
#[derive(Debug, Clone, Copy)]
pub struct Ambiguity {
    /// The rival (a distinct pose, not Poor).
    pub rival: Candidate,
    /// Its score over the best result's.
    pub ratio: f32,
    /// How far the rival lies from the best result.
    pub agreement: Agreement,
}

impl RobustAlignment {
    pub fn transform(&self) -> Transform {
        self.best.alignment.transform
    }

    pub fn verdict(&self) -> Verdict {
        self.best.verdict()
    }

    /// Another placement could be the right one as well ([`Self::ambiguity`]).
    pub fn ambiguous(&self) -> bool {
        self.ambiguity.is_some()
    }
}

/// How strong a rival `c` is against the `best` result: its score over the best one's, and when
/// the best result's fine detail does not agree with the other pass (so that nothing rules the
/// rival out), also its [`Candidate::score_grazing`] over the best's (at most 1). A plate turned
/// over onto its other face has only walls seen at a grazing angle in common with the other pass:
/// the plain ranking holds their scatter against it, which is no reason to dismiss it as a rival.
/// The ranking itself is not changed by this.
pub fn rival_ratio(best: &Candidate, c: &Candidate) -> f32 {
    let plain = c.score() / best.score().max(1e-6);
    if best.agrees_in_detail() {
        return plain;
    }
    plain.max((c.score_grazing() / best.score_grazing().max(1e-6)).min(1.0))
}

/// Of the results `candidates` (already ranked), the index of a placement that shows the wall
/// the pair really is seen through and keeps its through-openings agreeing much better than the
/// current best, which folds one measured face through the wall onto the other. `None` when the
/// best already shows the wall, or when no wall placement disagrees with the openings less.
///
/// The comparison is relative on purpose: a scan has its own one-sided gaps (an uncovered patch,
/// a shadow round a sticker) that no placement can remove, so the test is that the fold leaves
/// markedly more unmatched opening area than a placement that places the passes on either side of
/// the wall, at a plausible score.
fn better_through_wall(candidates: &[Candidate]) -> Option<usize> {
    let best = candidates.first()?;
    // The best already places the passes on either side of the wall: nothing to correct.
    if best.alignment.quality.wall().is_some() {
        return None;
    }
    let best_mm2 = best.outline?.unmatched_mm2;
    if best_mm2 < 6.0 {
        return None;
    }
    candidates
        .iter()
        .enumerate()
        .skip(1)
        .filter(|(_, c)| c.alignment.quality.wall().is_some_and(|w| w.fraction >= WALL_PAIR_FRACTION) && c.verdict() != Verdict::Poor)
        .filter(|(_, c)| c.score() >= 0.05 * best.score().max(1e-6))
        .filter(|(_, c)| {
            c.outline.is_some_and(|o| {
                o.comparable >= 500
                    && o.matched >= 1
                    && o.target_openings + o.source_openings >= 2
                    && o.unmatched_mm2 * 1.2 + 1.0 <= best_mm2
                    && o.unmatched_mm2 + 8.0 <= best_mm2
            })
        })
        .min_by(|(_, a), (_, b)| {
            let (oa, ob) = (a.outline.unwrap(), b.outline.unwrap());
            oa.unmatched_mm2.total_cmp(&ob.unmatched_mm2).then(b.score().total_cmp(&a.score()))
        })
        .map(|(i, _)| i)
}

/// Whether the through-opening comparison rules `rival` out as a competitor of `best`: the best
/// placement matches through-openings and the rival leaves markedly more opening area unmatched.
/// The area margin is the same one [`better_through_wall`] demands before it promotes a placement
/// (20 % and 8 mm²): a smaller one would clear the ambiguity flag on a difference of a few mm² that a
/// scan's own one-sided gaps (an uncovered patch, a shadow round a sticker) can produce on their own,
/// and both outlines must cover enough shared area to be judged at all.
/// Between two turns of one face (`unfolds` is false) the best also has to match more openings: with
/// equal matches one large scan gap could decide the turn. Two faces of a wall against a fold is the
/// question [`better_through_wall`] answers, by area alone.
fn openings_rule_out(best: &OutlineMatch, rival: &OutlineMatch, unfolds: bool) -> bool {
    best.comparable >= 500
        && best.matched >= 1
        && (unfolds || best.matched > rival.matched)
        && rival.comparable >= 500
        && rival.unmatched_mm2 >= best.unmatched_mm2 * 1.2 + 1.0
        && rival.unmatched_mm2 >= best.unmatched_mm2 + 8.0
}

/// A rival whose silhouettes agree clearly better makes the result ambiguous from this
/// [`rival_ratio`] on; it replaces the best result from [`RobustConfig::ambiguity_ratio`] on.
const SILHOUETTE_DOUBT_RATIO: f32 = 0.3;

/// Share of the pass a turned-over start has to bring into contact to be worth settling.
const MIN_BAND_CONTACT: f32 = 0.02;

/// A placement's fine conflict may be this much above another's and still count as no worse
/// ([`detail_no_worse`]).
const DETAIL_SLACK: f32 = 0.005;

/// Whether the fine detail of `a` agrees with the other pass at least as well as that of `b`.
fn detail_no_worse(a: &Candidate, b: &Candidate) -> bool {
    let conflict = |c: &Candidate| c.fine_grazing.conflict.max(c.reverse_fine_grazing.conflict);
    conflict(a) <= conflict(b) + DETAIL_SLACK
}

/// A half turn can line up two cuts at opposite ends of a part. It then wins on
/// overlap alone. Compare the fit where both scans have data, taking the worse
/// direction of each measure. A narrow strip cannot challenge a whole surface, and
/// neither can a rival that is not Good itself: a flat patch that could slide along
/// the other one fits there by chance (a plate half a turn round, a cup with its
/// handle on the wrong side). Nor can one that puts more surface where the other scanner looked
/// through, through the other face or below the table: that is why it scored lower.
fn tied_on_shared_surface(best: &Candidate, rival: &Candidate) -> bool {
    let overlap = |c: &Candidate| c.alignment.quality.overlap.min(c.reverse.overlap);
    let rms = |c: &Candidate| c.alignment.quality.rmse_mm.max(c.reverse.rmse_mm);
    let conflict = |c: &Candidate| c.fine.conflict.max(c.reverse_fine.conflict);
    let against = |c: &Candidate, share: fn(&Quality) -> f32| share(&c.alignment.quality).max(share(&c.reverse));
    let no_worse = |share: fn(&Quality) -> f32| against(rival, share) <= against(best, share) + DETAIL_SLACK;
    rival.verdict() == Verdict::Good
        && overlap(best) >= 0.8
        && overlap(rival) >= 0.3
        && rms(rival) <= 1.05 * rms(best)
        && conflict(rival) <= conflict(best) + DETAIL_SLACK
        && no_worse(|q| q.visibility_conflict)
        && no_worse(|q| q.below_support)
        && no_worse(|q| q.shell.map_or(0.0, |s| s.piercing))
}

/// The placement lays the two faces of a wall against each other. A smaller share of wall pairs
/// ([`Quality::wall`] takes 5 %) can come from a few ribs or side walls that happen to lie close.
fn two_faces(c: &Candidate) -> bool {
    c.alignment.quality.wall().is_some_and(|w| w.fraction >= WALL_PAIR_FRACTION)
}

/// What the outer silhouettes say about the best of several results ([`silhouette_says`]).
#[derive(Debug, Clone, Copy, PartialEq)]
enum SilhouetteSays {
    /// Nothing against the best result.
    Nothing,
    /// The result at this index scores about as well, agrees no worse in fine detail, and its outlines
    /// agree while the best one's contradict each other.
    Promote(usize),
    /// The outlines are for the result at this index, the score or the fine detail is not: ask.
    Doubt(usize),
}

/// Whether the outer silhouettes speak against the best of `candidates` (already ranked, the best
/// first). `silhouettes` has the measure of every result that is a distinct rival of the best (and
/// of the best itself), `None` for the others. Two placements of one whole part that score about the
/// same often differ in nothing but the outline: a notch or an off-centre blade is a small share of
/// the surface, which the score hardly sees.
fn silhouette_says(candidates: &[Candidate], silhouettes: &[Option<Silhouette>], promote_ratio: f32) -> SilhouetteSays {
    let (Some(best), Some(Some(seen))) = (candidates.first(), silhouettes.first()) else { return SilhouetteSays::Nothing };
    let better = |least: f32, promote: bool| {
        candidates
            .iter()
            .enumerate()
            .skip(1)
            .filter(|(_, c)| c.verdict() != Verdict::Poor && rival_ratio(best, c) >= least && (!promote || detail_no_worse(c, best)))
            .filter_map(|(i, _)| silhouettes[i].filter(|s| s.beats(seen)).map(|s| (i, s)))
            .min_by(|a, b| a.1.contradicting_mm2.total_cmp(&b.1.contradicting_mm2))
            .map(|(i, _)| i)
    };
    if let Some(i) = better(promote_ratio, true) {
        SilhouetteSays::Promote(i)
    } else if let Some(i) = better(SILHOUETTE_DOUBT_RATIO, false) {
        SilhouetteSays::Doubt(i)
    } else {
        SilhouetteSays::Nothing
    }
}

/// Second through-wall signal, for bores too small for the coarse closing: a placement that puts
/// the passes on either side of a perforated wall shows compact openings *both* passes leave empty
/// (a hole seen from both faces), while a fold of one measured face onto the other does not. Only
/// used when [`better_through_wall`] cannot decide, and only to prefer a wall placement that shows
/// clearly more shared opening area than the best.
fn better_shared_openings(candidates: &[Candidate], source: &[Oriented], target: &[Oriented]) -> Option<usize> {
    let best = candidates.first()?;
    if best.alignment.quality.wall().is_some() {
        return None;
    }
    // Cheap filters first: only a result that could be the wall (a plausible wall over enough of
    // the pass, not Poor, not negligible in the score) is rasterised at all.
    let plausible: Vec<usize> = candidates
        .iter()
        .enumerate()
        .skip(1)
        .filter(|(_, c)| c.alignment.quality.wall().is_some_and(|w| w.fraction >= WALL_PAIR_FRACTION) && c.verdict() != Verdict::Poor)
        .filter(|(_, c)| c.score() >= 0.05 * best.score().max(1e-6))
        .map(|(i, _)| i)
        .collect();
    if plausible.is_empty() {
        return None;
    }
    // A finer raster than the default: a 2.5 mm bore survives a 1 mm closing, while sampling gaps
    // and sticker shadows do not (compactness and fill filter them out). At 0.5 mm cells a large
    // part needs several times the memory of the coarse call, so the fine raster is capped
    // tighter; a pair that would exceed it is not judged by this signal.
    let fine = OutlineConfig { cell_mm: 0.5, close_mm: 1.0, margin_mm: 2.0, min_opening_mm2: 1.2, min_fill: 0.6, min_dim_cells: 3, max_cells: 8_000_000, ..OutlineConfig::default() };
    // The best and every plausible candidate are rasterised in parallel: one call each, and the
    // coarse pass's `par_iter_mut` has already shown the cores are free here.
    let measured: Vec<(usize, OutlineMatch)> = std::iter::once(0)
        .chain(plausible.iter().copied())
        .collect::<Vec<usize>>()
        .par_iter()
        .map(|&i| (i, outline_match(source, target, &candidates[i].alignment.transform, &fine)))
        .collect();
    let best_shared = measured.iter().find(|(i, _)| *i == 0).map(|(_, o)| o.shared_mm2)?;
    measured
        .into_iter()
        .filter(|(i, _)| *i != 0)
        .filter(|(_, o)| o.comparable >= 300 && o.shared_mm2 >= best_shared + 3.0 && o.shared_mm2 >= 6.0)
        .max_by(|a, b| a.1.shared_mm2.total_cmp(&b.1.shared_mm2).then(candidates[b.0].score().total_cmp(&candidates[a.0].score())))
        .map(|(i, _)| i)
}

/// The best result is Good, the other direction found it too, and each pass lies on the other
/// with nearly all of itself and agrees with it in fine detail: nothing of the part is missing
/// that a turn could be moved by.
fn covers_the_part(candidates: &[Candidate], probe: &[Vec3], config: &RobustConfig) -> bool {
    let best = &candidates[0];
    best.verdict() == Verdict::Good
        && best.agrees_in_detail()
        && best.alignment.quality.overlap.min(best.reverse.overlap) >= COVERS_THE_PART
        && candidates.iter().any(|c| c.reversed != best.reversed && Agreement::between(&best.alignment.transform, &c.alignment.transform, probe).within(config.max_rotation_deg, config.max_offset_mm))
}

/// Overlap of both passes from which the ordinary result covers the part.
const COVERS_THE_PART: f32 = 0.9;

/// [`align_global`] for every feature grid of `config` in both directions (in parallel), every
/// result scored on one shared fine grid both ways and ranked; reports whether the best result
/// is also found the other way round (or, when that unseeded search fails on a narrow overlap,
/// whether a reverse fine ICP seeded from the best pose confirms it — [`Consistency`]).
///
/// With [`RobustConfig::thin_wall`] set, the result of that search ([`align_walls`]) replaces the
/// ordinary one where the passes may be the two faces of a thin wall.
pub fn align_robust(source: &PassCloud, target: &PassCloud, config: &RobustConfig) -> Result<RobustAlignment, AlignError> {
    let ordinary = align_ordinary(source, target, config);
    if config.thin_wall.is_none() {
        return ordinary;
    }
    align_walls(source, target, config, ordinary)
}

/// [`align_robust`] without the thin-wall search, whatever `config.thin_wall` says: the feature
/// runs of every grid in both directions, the symmetric alternatives and the through-opening
/// check. [`align_walls`] continues from its result.
pub fn align_ordinary(source: &PassCloud, target: &PassCloud, config: &RobustConfig) -> Result<RobustAlignment, AlignError> {
    robust_impl(source, target, config, None)
}

/// The thin-wall step of [`align_robust`] on the `ordinary` result of the same pair
/// ([`align_ordinary`]), which it reuses (its candidates, outline checks and fine matches are not
/// computed again): the passes may be the two faces of a wall and share no surface
/// ([`crate::thin_wall`]). It returns `ordinary` as it is unless [`thin_wall::wanted`] finds a
/// reason to look and a Good placement through a wall clearly beats it. An `ordinary` error does
/// not end it: smooth opposite faces give the feature search nothing to find.
pub fn align_walls(source: &PassCloud, target: &PassCloud, config: &RobustConfig, ordinary: Result<RobustAlignment, AlignError>) -> Result<RobustAlignment, AlignError> {
    let Some(wall_config) = &config.thin_wall else { return ordinary };
    if let Ok(o) = &ordinary {
        if !thin_wall::wanted(source, target, &without_estimated_conflict(source, target, o), wall_config) {
            return ordinary;
        }
    }
    let plain = ordinary.as_ref().map(|o| without_estimated_conflict(source, target, o)).map_err(Clone::clone);
    let mut found = robust_impl(source, target, config, Some(plain));
    // Nothing through a wall was found: the ordinary placement is judged as before.
    if let (Ok(f), Ok(o)) = (&mut found, &ordinary) {
        if f.best.through_wall.is_none() {
            f.best = o.best;
        }
    }
    found
}

/// The `ordinary` result as it would be without the conflict that is only estimated, for passes
/// without views ([`crate::quality`]). That conflict mostly means that something moved between the
/// scans, such as the part on a turntable that was left on them. This is no sign of a thin wall, and
/// the wall search on two scans with a whole turntable takes a minute.
fn without_estimated_conflict(source: &PassCloud, target: &PassCloud, ordinary: &RobustAlignment) -> RobustAlignment {
    let mut o = ordinary.clone();
    if source.views.is_empty() && target.views.is_empty() {
        o.best.alignment.quality.visibility_conflict = 0.0;
        o.best.reverse.visibility_conflict = 0.0;
    }
    o
}

/// The search of [`align_ordinary`] (`prior` is `None`) or the thin-wall step of [`align_walls`]
/// (`prior` is the ordinary result).
fn robust_impl(source: &PassCloud, target: &PassCloud, config: &RobustConfig, prior: Option<Result<RobustAlignment, AlignError>>) -> Result<RobustAlignment, AlignError> {
    let walls_mode = prior.is_some();
    if source.points.len() < 100 {
        return Err(AlignError::TooFewPoints("moving pass"));
    }
    if target.points.len() < 100 {
        return Err(AlignError::TooFewPoints("reference model"));
    }
    let base = config.global.voxel_mm.unwrap_or_else(|| auto_voxel(&source.points, &target.points));
    let directions: &[bool] = if config.both_directions { &[false, true] } else { &[false] };
    let jobs: Vec<(f32, bool)> = config.voxel_factors.iter().flat_map(|&f| directions.iter().map(move |&r| (base * f, r))).collect();
    let runs: Vec<(f32, bool, Result<Alignment, AlignError>)> = jobs
        .par_iter()
        .filter(|_| !walls_mode)
        .map(|&(voxel, reversed)| {
            let global = GlobalConfig { voxel_mm: Some(voxel), ..config.global.clone() };
            let found = if reversed { align_global(target, source, &global).map(|a| Alignment { transform: a.transform.inverse(), ..a }) } else { align_global(source, target, &global) };
            (voxel, reversed, found)
        })
        .collect();
    let mut first_error = None;
    let found: Vec<(f32, bool, Transform)> = runs
        .into_iter()
        .filter_map(|(voxel, reversed, r)| match r {
            Ok(a) => Some((voxel, reversed, a.transform)),
            Err(e) => {
                log::debug!("robust alignment: voxel {voxel:.2} mm, reversed {reversed}: {e}");
                first_error.get_or_insert(e);
                None
            }
        })
        .collect();
    if found.is_empty() && !walls_mode {
        return Err(first_error.unwrap_or(AlignError::NotFound));
    }

    // Score every result the same way, in both directions.
    let (src, tgt, grid) = shared_grid(&source.points, &target.points, config.global.fine_voxel_mm, 60_000);
    let src_index = Index::new(src.iter().map(|p| p.0).collect());
    let tgt_index = Index::new(tgt.iter().map(|p| p.0).collect());
    let qconfig = QualityConfig::for_sample(grid.max(1.0));
    // The direction each pass mostly faces: walls seen at a grazing angle scatter more.
    let (src_view, tgt_view) = (dominant_direction(&src), dominant_direction(&tgt));
    let forward_quality = |transform: &Transform| evaluate_sampled(&src, &tgt, &tgt_index, source, target, transform, qconfig);
    let reverse_quality = |transform: &Transform| evaluate_sampled(&tgt, &src, &src_index, target, source, &transform.inverse(), qconfig);
    let make_candidate = |transform: Transform, voxel_mm: f32, reversed: bool| -> Candidate {
        let (forward, reverse) = (forward_quality(&transform), reverse_quality(&transform));
        let (fine, fine_grazing) = fine_match_both(&src, &tgt, &tgt_index, &transform, qconfig.gate_mm, tgt_view);
        let (reverse_fine, reverse_fine_grazing) = fine_match_both(&tgt, &src, &src_index, &transform.inverse(), qconfig.gate_mm, src_view);
        Candidate { alignment: Alignment { transform, quality: forward }, reverse, voxel_mm, reversed, fine, reverse_fine, fine_grazing, reverse_fine_grazing, symmetry: None, outline: None, through_wall: None }
    };
    // The thin-wall step starts from the ordinary result's candidates (already settled, with their
    // outline checks); the ordinary search from its own runs.
    let (ordinary, first_error) = match prior {
        Some(Ok(o)) => (Some(o), None),
        Some(Err(e)) => (None, Some(e)),
        None => (None, first_error),
    };
    let mut candidates: Vec<Candidate> = match &ordinary {
        Some(o) => o.candidates.iter().chain(&o.alternatives).copied().collect(),
        None => found.par_iter().map(|&(voxel_mm, reversed, transform)| make_candidate(transform, voxel_mm, reversed)).collect(),
    };
    // One fine tolerance for all results of this pair (placements that fit worse than the best
    // one show it as conflicts instead of widening their own tolerance), set by the feature
    // results alone so that a lucky alternative over a thin strip cannot tighten it for the rest;
    // then the ranking.
    let tolerance = FineMatch::shared_tolerance(candidates.iter().filter(|c| c.symmetry.is_none()).map(|c| &c.fine));
    let settle = |c: &mut Vec<Candidate>, tolerance: f32| {
        for k in c.iter_mut() {
            *k = k.at_tolerance(tolerance);
        }
        c.sort_by(|a, b| (b.verdict() != Verdict::Poor).cmp(&(a.verdict() != Verdict::Poor)).then(b.score().total_cmp(&a.score())));
    };
    if !walls_mode {
        settle(&mut candidates, tolerance);
    }

    // The best result's symmetric alternatives, refined and scored like any other result.
    // Only a result that could be one of several is worth probing: a pass lying (almost) wholly on
    // the other, one that leaves fine disagreement, a flat overlap that lets it slide, or one that is
    // not clearly Good, or one that another feature run disputes with a placement of its own. A clean
    // partial overlap with every feature run agreeing is not.
    let suspicious = !candidates.is_empty() && {
        let best = &candidates[0];
        let q = &best.alignment.quality;
        let probe = crate::probe(&src, 500);
        let elsewhere = |c: &Candidate| !Agreement::between(&best.alignment.transform, &c.alignment.transform, &probe).within(config.max_rotation_deg, config.max_offset_mm);
        best.fine.conflict >= 0.015 || q.overlap >= 0.9 || q.sliding() || best.verdict() != Verdict::Good || candidates.iter().any(|c| c.verdict() != Verdict::Poor && elsewhere(c)) || candidates.iter().filter(|c| elsewhere(c)).count() * 2 > candidates.len()
    };
    // The part turned over between the passes, which no turn about the overlap reaches. A fold onto the
    // wrong face can look clean, so these are looked for whatever the best result looks like.
    let over = if config.symmetry && !walls_mode && !candidates.is_empty() { turned_over(source, target, &src, &tgt, &tgt_index, qconfig.gate_mm) } else { Vec::new() };
    // A part with an end missing in one pass: the turned placements also moved along it
    // ([`RobustConfig::moved_turns`]). Not for a result that is Good, found from both sides and
    // covers both passes.
    let moved_along = if config.moved_turns && config.symmetry && !walls_mode && !candidates.is_empty() && !covers_the_part(&candidates, &crate::probe(&src, 500), config) {
        let up = target.support.map(|s| s.normal).or(tgt_view).unwrap_or(Vec3::Z);
        turned_and_moved(source, target, &src, &tgt, &candidates[0].alignment.transform, &over, up)
    } else {
        Vec::new()
    };
    if config.symmetry && !walls_mode && (suspicious || !over.is_empty() || !moved_along.is_empty()) {
        // The same placement, as far as a result list is concerned.
        let same = |a: &Transform, b: &Transform, probe: &[Vec3]| Agreement::between(a, b, probe).within(1.5, 2.0);
        let probe = crate::probe(&src, 2000);
        let target_plane = PlaneTarget::new(tgt.iter().map(|p| p.0).collect(), tgt.iter().map(|p| p.1).collect());
        let gates = [3.0 * grid, 2.0 * grid, 1.2 * grid];
        let base_pose = candidates[0].alignment.transform;
        let turns = if suspicious { alternates(&src, &tgt, &tgt_index, &base_pose, qconfig.gate_mm) } else { Vec::new() };
        let mut proposals: Vec<(Transform, Symmetry, bool)> = turns.into_iter().map(|(t, what)| (t, what, false)).collect();
        // A part turned over meets the other pass in a narrow band only, and is settled as such.
        let facing = tgt_view.unwrap_or(Vec3::Z);
        let edges = if over.is_empty() { (Vec::new(), Vec::new()) } else { rayon::join(|| on_the_edge(&src, &src_index, 2.5 * grid), || on_the_edge(&tgt, &tgt_index, 2.5 * grid)) };
        proposals.extend(over.into_iter().map(|t| (t, turn_between(&base_pose, &t, facing), true)));
        // Last, so that where one of them settles like a turn above, that turn keeps its name.
        proposals.extend(moved_along.into_iter().map(|t| {
            let what = match turn_between(&base_pose, &t, facing) {
                Symmetry::Spin { degrees } => Symmetry::SpinSlide { degrees },
                other => other,
            };
            (t, what, false)
        }));
        let source_plane = PlaneTarget::new(src.iter().map(|p| p.0).collect(), src.iter().map(|p| p.1).collect());
        // The refinement of each proposal needs far fewer points than the scoring.
        let thin = |pts: &[Oriented]| -> Vec<Oriented> { pts.iter().step_by((pts.len() / 12_000).max(1)).copied().collect() };
        let (src_thin, tgt_thin) = (thin(&src), thin(&tgt));
        // A proposal that leaves (almost) nothing of the moved pass near the target is not refined.
        let near_sq = (4.0 * grid).powi(2);
        let probe_pts: Vec<Vec3> = src_thin.iter().step_by((src_thin.len() / 1500).max(1)).map(|p| p.0).collect();
        let refined: Vec<(Transform, Symmetry, bool)> = proposals
            .par_iter()
            .filter(|(start, _, _)| {
                let m = start.to_mat4();
                let near = probe_pts.iter().filter(|p| tgt_index.nearest(m.transform_point3(**p)).is_some_and(|(d, _)| d <= near_sq)).count();
                near as f32 >= 0.05 * probe_pts.len() as f32
            })
            .filter_map(|&(start, what, band)| {
                // A part turned over lies next to the target with most of its points, and looking up
                // points far from it is what takes the time. They never come within the gate.
                let near = band.then(|| near_target(&src_thin, &tgt_index, &start, 4.0 * gates[0]));
                let r = align(near.as_deref().unwrap_or(&src_thin), &target_plane, start, &gates, 8);
                let pose = if r.inliers > 0 { r.pose } else { start };
                if !band {
                    return Some((pose, what, band));
                }
                // Less than 0.05 of the pass in contact is Poor; settling adds a little, not this much.
                (r.inliers as f32 >= MIN_BAND_CONTACT * src_thin.len() as f32).then(|| (settle_band(&src, &tgt, &tgt_index, &edges.1, pose, grid), what, band))
            })
            .collect::<Vec<_>>()
            .into_iter()
            // Several proposals settle in the same place: keep one, and none that is already a result.
            .fold(Vec::<(Transform, Symmetry, bool)>::new(), |mut kept, (t, what, band)| {
                if kept.iter().all(|(k, _, _)| !same(k, &t, &probe)) && candidates.iter().all(|c| !same(&c.alignment.transform, &t, &probe)) {
                    kept.push((t, what, band));
                }
                kept
            });
        let score = |transform: Transform, forward: Quality, what: Symmetry, reversed: bool| -> Candidate {
            let reverse = reverse_quality(&transform);
            let (fine, fine_grazing) = fine_match_both(&src, &tgt, &tgt_index, &transform, qconfig.gate_mm, tgt_view);
            let (reverse_fine, reverse_fine_grazing) = fine_match_both(&tgt, &src, &src_index, &transform.inverse(), qconfig.gate_mm, src_view);
            Candidate { alignment: Alignment { transform, quality: forward }, reverse, voxel_mm: grid, reversed, fine, reverse_fine, fine_grazing, reverse_fine_grazing, symmetry: Some(what), outline: None, through_wall: None }
        };
        let evaluate = |transform: Transform, what: Symmetry, reversed: bool| score(transform, forward_quality(&transform), what, reversed);
        // A part turned over rests on the table of the other pass, unless the scans fit clearly worse there.
        let settle_down = |c: Candidate, band: bool| -> Candidate {
            let down = band.then(|| rested(&c.alignment.transform, source, target, &src, &tgt)).flatten().map(|t| evaluate(t, c.symmetry.unwrap_or(Symmetry::Slide), c.reversed));
            down.filter(|d| d.verdict() != Verdict::Poor && d.at_tolerance(tolerance).score() >= 0.9 * c.at_tolerance(tolerance).score()).unwrap_or(c)
        };
        // Alternatives that contradict the data are of no interest. Most show it from this side
        // alone, and the rest of their score, which takes most of the time, is not needed; only a
        // table may still move such a one to a better place.
        let has_table = source.support.is_some() || target.support.is_some();
        let forward: Vec<(Candidate, bool)> = refined
            .par_iter()
            .filter_map(|&(t, what, band)| {
                let seen = forward_quality(&t);
                (seen.verdict() != Verdict::Poor || band && has_table).then(|| (settle_down(score(t, seen, what, false), band), band))
            })
            .filter(|(c, _)| c.verdict() != Verdict::Poor)
            .collect();
        // Each survivor once more the other way round (target moved onto the source, then
        // inverted), so that it can be checked the way feature results are.
        let twins: Vec<Candidate> = forward
            .par_iter()
            .filter(|_| config.both_directions)
            .map(|(c, band)| {
                let back = align(&tgt_thin, &source_plane, c.alignment.transform.inverse(), &gates, 8);
                let back = if back.inliers > 0 { back.pose } else { c.alignment.transform.inverse() };
                let twin = if *band { settle_band(&tgt, &src, &src_index, &edges.0, back, grid) } else { back }.inverse();
                settle_down(evaluate(twin, c.symmetry.unwrap_or(Symmetry::Slide), true), *band)
            })
            .filter(|c| c.verdict() != Verdict::Poor)
            .collect::<Vec<_>>()
            .into_iter()
            .fold(Vec::<Candidate>::new(), |mut kept, c| {
                if kept.iter().all(|k| !same(&k.alignment.transform, &c.alignment.transform, &probe)) {
                    kept.push(c);
                }
                kept
            });
        let extra: Vec<Candidate> = forward.into_iter().map(|(c, _)| c).chain(twins).collect();
        candidates.extend(extra);
        settle(&mut candidates, tolerance);
    }

    // Through-openings. When some result pairs the two passes as the two faces of a thin wall, the
    // pair really is seen from both sides, and a placement that folds one measured face onto the
    // other shows it: the overlap is nearly perfect, yet a through-slot or a screw hole of one
    // face lands on solid surface of the other. Measure that for every result and prefer a
    // placement that does show the wall and keeps the openings agreeing over one that does not.
    let finish = |mut candidates: Vec<Candidate>| -> RobustAlignment {
    let mut decided_by_openings = false;
    let two_sided = candidates.iter().any(|c| c.alignment.quality.wall().is_some_and(|w| w.fraction >= WALL_PAIR_FRACTION));
    if two_sided {
        let outline = OutlineConfig::default();
        // The full clouds, not the ICP's thinned grids: at this raster a thinned cloud has holes
        // of its own, which would read as openings the other pass lacks.
        candidates.par_iter_mut().filter(|c| c.outline.is_none()).for_each(|c| {
            c.outline = Some(outline_match(&source.points, &target.points, &c.alignment.transform, &outline));
        });
        if let Some(i) = better_through_wall(&candidates).or_else(|| better_shared_openings(&candidates, &source.points, &target.points)) {
            let promoted = candidates.remove(i);
            candidates.insert(0, promoted);
            decided_by_openings = true;
        }
    }

    // The outer silhouettes of the results that could be the right one instead of the best.
    let probe = crate::probe(&src, 2000);
    let mut doubt = None;
    let mut silhouettes: Vec<Option<Silhouette>> = vec![None; candidates.len()];
    if config.symmetry {
        let best = candidates[0];
        let rivals: Vec<bool> = candidates
            .iter()
            .map(|c| c.verdict() != Verdict::Poor && rival_ratio(&best, c) >= SILHOUETTE_DOUBT_RATIO && !Agreement::between(&best.alignment.transform, &c.alignment.transform, &probe).within(config.max_rotation_deg, config.max_offset_mm))
            .collect();
        if rivals.contains(&true) {
            silhouettes = candidates.par_iter().enumerate().map(|(i, c)| (i == 0 || rivals[i]).then(|| silhouette_match(&source.points, &target.points, &c.alignment.transform))).collect();
        }
        for (c, s) in candidates.iter().zip(&silhouettes) {
            if let Some(s) = s {
                log::debug!("silhouettes: {:.0} mm² contradicting of {:.0} unshared, coverage {:.3} ({} cells) at ratio {:.2}", s.contradicting_mm2, s.unshared_mm2, s.coverage, s.cells, rival_ratio(&best, c));
            }
        }
        match silhouette_says(&candidates, &silhouettes, config.ambiguity_ratio) {
            _ if decided_by_openings => {}
            SilhouetteSays::Nothing => {}
            SilhouetteSays::Promote(i) => {
                let (promoted, seen) = (candidates.remove(i), silhouettes.remove(i));
                candidates.insert(0, promoted);
                silhouettes.insert(0, seen);
            }
            SilhouetteSays::Doubt(i) => doubt = Some(candidates[i]),
        }
    }

    let best = candidates[0];
    let agreement_with = |c: &Candidate| Agreement::between(&best.alignment.transform, &c.alignment.transform, &probe);
    let agreement = candidates.iter().filter(|c| c.reversed != best.reversed).map(agreement_with).min_by(|a, b| a.offset_mm.total_cmp(&b.offset_mm));
    let within = |a: &Agreement| a.within(config.max_rotation_deg, config.max_offset_mm);
    let agreeing = candidates.iter().filter(|c| c.symmetry.is_none() && within(&agreement_with(c))).count();
    // The strongest rival: a distinct pose of a result that is not Poor. A placement that the
    // through-opening check rules out (it demonstrably moves holes and slots off the other
    // face's, by the same margin a promotion needs) is no rival to a placement that keeps them
    // agreeing: the fine detail decided it. The same goes for one whose outer silhouettes contradict
    // each other while the best one's do not, if the best result itself agrees in fine detail. One that does
    // not may be wrong too, whatever its outline: a plate turned over looks the same in outline as
    // its two faces laid onto each other, and only the stickers disagree there.
    let agrees_in_detail = best.agrees_in_detail();
    let worse_outline = |seen: &Option<Silhouette>| matches!((silhouettes[0], seen), (Some(b), Some(o)) if b.beats(o));
    let ruled_out = |c: &Candidate, seen: &Option<Silhouette>| {
        let unfolds = two_faces(&best) && !two_faces(c);
        let openings = matches!((best.outline, c.outline), (Some(b), Some(o)) if openings_rule_out(&b, &o, unfolds));
        openings || agrees_in_detail && detail_no_worse(&best, c) && worse_outline(seen)
    };
    let asks = |c: &Candidate, ratio: f32| Ambiguity { rival: *c, ratio, agreement: agreement_with(c) };
    let strongest = candidates
        .iter()
        .zip(&silhouettes)
        .filter(|(c, seen)| config.symmetry && c.verdict() != Verdict::Poor && !within(&agreement_with(c)) && !ruled_out(c, seen))
        .map(|(c, seen)| (c, rival_ratio(&best, c), seen))
        .max_by(|a, b| a.1.total_cmp(&b.1));
    let near = strongest.filter(|(_, ratio, _)| *ratio >= config.ambiguity_ratio).map(|(c, ratio, _)| asks(c, ratio));
    let rival = near.or_else(|| doubt.as_ref().filter(|_| config.symmetry).map(|c| asks(c, rival_ratio(&best, c))));
    // Below the ratio only the strongest rival can raise a doubt, and only if it is seen to keep to the
    // ends of the part that both passes have seen: a smaller patch can fit by chance.
    let tied = strongest.filter(|(c, ratio, seen)| {
        let keeps_to_the_ends = matches!((silhouettes[0], seen), (Some(b), Some(o)) if b.measured() && o.measured() && !b.keeps_ends_better(o));
        *ratio >= SILHOUETTE_DOUBT_RATIO && keeps_to_the_ends && tied_on_shared_surface(&best, c)
    });
    // Whether aligning the other way round confirms the best pose. The unseeded feature search is
    // fragile where the two passes meet in a narrow band only (a rim, a stripe): it can settle a
    // few millimetres off although the best pose is exact, which is no reason to reject it. Then a
    // fine ICP of the target onto the source, seeded from the best pose's inverse, checks the same
    // pose the way the symmetry twins are checked; it has to settle back on it, and the result has
    // to be Good from both sides. An ambiguous pair is not confirmed this way: a rival that
    // explains the data nearly as well stays a reason not to place the pass on this edge. Nor is
    // any pair when the rival check itself did not run (`symmetry` off): the seeded ICP is local,
    // and without rivals it cannot tell a distinct symmetric placement from the right one. A tie on the
    // shared surface alone is a doubt to show, not a reason to leave the pass out.
    let mut reverse_check = None;
    let consistency = if !config.both_directions {
        Consistency::NotChecked
    } else if agreement.as_ref().is_some_and(within) {
        Consistency::BothDirections
    } else if reverse_icp_may_confirm(config, agreement.as_ref(), rival.as_ref(), best.verdict()) {
        let checked = (|| -> (Agreement, bool) {
            let thin = |pts: &[Oriented]| -> Vec<Oriented> { pts.iter().step_by((pts.len() / 12_000).max(1)).copied().collect() };
            let source_plane = PlaneTarget::new(src.iter().map(|p| p.0).collect(), src.iter().map(|p| p.1).collect());
            let gates = [3.0 * grid, 2.0 * grid, 1.2 * grid];
            let back = align(&thin(&tgt), &source_plane, best.alignment.transform.inverse(), &gates, 10);
            if back.inliers == 0 {
                return (Agreement { rotation_deg: f32::INFINITY, offset_mm: f32::INFINITY }, false);
            }
            let twin = back.pose.inverse();
            let a = Agreement::between(&best.alignment.transform, &twin, &probe);
            if !within(&a) {
                return (a, false);
            }
            let forward = evaluate_sampled(&src, &tgt, &tgt_index, source, target, &twin, qconfig);
            let reverse = evaluate_sampled(&tgt, &src, &src_index, target, source, &twin.inverse(), qconfig);
            (a, forward.verdict() == Verdict::Good && reverse.verdict() == Verdict::Good)
        })();
        reverse_check = checked.0.rotation_deg.is_finite().then_some(checked.0);
        if checked.1 {
            Consistency::ReverseIcp
        } else {
            Consistency::Unconfirmed
        }
    } else {
        Consistency::Unconfirmed
    };
    let consistent = matches!(consistency, Consistency::BothDirections | Consistency::ReverseIcp);
    let ambiguity = rival.or_else(|| tied.map(|(c, ratio, _)| asks(c, ratio)));
    log::debug!(
        "robust alignment: {} results, best {:?} (voxel {:.2}, reversed {}), agreement {agreement:?}, consistency {consistency:?} (reverse check {:?})",
        candidates.len(),
        best.verdict(),
        best.voxel_mm,
        best.reversed,
        reverse_check
    );
    // Scans without views cannot say what they would have seen; their surfaces can, to a degree. That
    // is good enough to doubt the result, but not to choose between placements: it comes last, and
    // changes neither the ranking nor the flags. The side a pass was scanned from is where its surfaces
    // face, not where its table plane does: that plane is a guess on cleaned clouds, and one of the
    // shell scans has it upside down. Two faces of a wall were scanned from opposite sides of it:
    // neither scan can say what the other one would have seen.
    let mut best = best;
    if source.views.is_empty() && target.views.is_empty() && !best.alignment.quality.wall().is_some_and(|w| w.fraction >= WALL_PAIR_FRACTION) {
        let conflict = estimated_conflict(&src, &tgt, &best.alignment.transform, (src_view, tgt_view), qconfig.depth_tolerance_mm);
        best.alignment.quality.visibility_conflict = conflict;
        best.reverse.visibility_conflict = conflict;
    }
    let (alternatives, candidates): (Vec<Candidate>, Vec<Candidate>) = candidates.into_iter().partition(|c| c.symmetry.is_some());
    RobustAlignment { best, candidates, alternatives, agreement, consistency, reverse_check, consistent, agreeing, ambiguity, wall_search: None }
    };

    if !walls_mode {
        return Ok(finish(candidates));
    }
    let Some(wall_config) = &config.thin_wall else { return ordinary.ok_or_else(|| first_error.unwrap_or(AlignError::NotFound)) };
    // A Good, consistent ordinary placement: a placement through the wall has to cover most of both
    // passes to replace it (two bent flanks that lie on each other's planes are also Good and
    // consistent over a third of the pass; a wall placement explains all of it).
    let settled = ordinary.as_ref().is_some_and(|o| o.verdict() == Verdict::Good && o.consistent);
    let ordinary_score = ordinary.as_ref().map_or(0.0, |o| o.best.score());
    // The tolerance of the walls' fine match: the ordinary results', else their own.
    let no_ordinary = candidates.is_empty();
    let wall_tolerance = move |walls: &[Candidate]| if no_ordinary { FineMatch::shared_tolerance(walls.iter().map(|c| &c.fine)) } else { tolerance };

    // Thin-wall hypotheses: the passes may be the two faces of a wall and share no surface.
    let wall_poses = thin_wall::find_poses(source, target, base, &config.global, config.both_directions, wall_config);
    let wall_probe = crate::probe(&src, 1000);
    let mut walls: Vec<Candidate> = wall_poses
        .par_iter()
        .map(|w| (w, make_candidate(w.transform, w.voxel_mm, w.reversed)))
        .filter_map(|(w, mut c)| {
            let (forward, reverse) = (c.alignment.quality.wall()?, c.reverse.wall()?);
            if forward.fraction < wall_config.min_wall_fraction || reverse.fraction < wall_config.min_wall_fraction {
                return None;
            }
            let supporting = thin_wall::supporters(&w.transform, &wall_poses, &wall_probe, wall_config);
            c.through_wall = Some(ThroughWall { thickness_mm: forward.thickness_mm(), spread_mm: forward.iqr_mm, fraction: forward.fraction, reverse_fraction: reverse.fraction, supporting, tried: wall_config.thicknesses_mm.len().max(1), range_mm: None, given_mm: None, between_mm: None, sideways_mm: None });
            Some(c)
        })
        .collect();
    let tol = wall_tolerance(&walls);
    for c in walls.iter_mut() {
        *c = c.at_tolerance(tol);
    }
    walls.sort_by(|a, b| b.score().total_cmp(&a.score()));
    log::debug!("thin wall: {} poses, {} walls, best {:?}", wall_poses.len(), walls.len(), walls.first().map(|c| (c.score(), c.through_wall)));
    let mut search = WallSearch { poses: wall_poses.clone(), walls: walls.len(), probe: wall_probe.clone(), ..WallSearch::default() };
    // The refinement is the expensive step: the thicknesses find one pose several times (the pose
    // and the thickness trade off by a few millimetres along a fold, so the copies are not
    // identical), and the refinement fits the thickness itself, so it ends at the same place from
    // any of them. Poses that agree (the supporters' limits) are one hypothesis, refined once
    // from the best of its copies.
    let walls = distinct_poses(walls, |c| (c.reversed, c.alignment.transform), &wall_probe, wall_config.agree_rotation_deg, wall_config.agree_offset_mm);
    search.distinct = walls.len();
    // Settle each: the thickness all of the evidence speaks for (or the known one), the pose with that
    // thickness held, and along any fold it can slide along where the outlines put it. Poses that only
    // differed in where they stopped sliding end up as one.
    let pair = WallPair::new(source, target);
    let known = wall_config.known();
    let as_wall = |pose: Transform, held_mm: f32, range: ThicknessRange, c: &Candidate| -> Option<Candidate> {
        let mut next = make_candidate(pose, c.voxel_mm, c.reversed).at_tolerance(tol);
        let (f, r) = (next.alignment.quality.wall()?, next.reverse.wall()?);
        // Still a wall over enough of both passes: a refinement that sinks into the other face
        // or slides off the overlap does not stay on the list.
        if f.fraction < wall_config.min_wall_fraction || r.fraction < wall_config.min_wall_fraction {
            return None;
        }
        // The median gap of the paired faces has to be the thickness the pose was fitted with.
        // Where it is not (the pose drifted along the surface normal) nothing holds this placement.
        if (f.thickness_mm() - held_mm).abs() > 0.6 {
            return None;
        }
        // The thicknesses that found this pose are counted at the pose it ended at (a slide of
        // millimetres may have left the ones that found the start behind).
        let supporting = thin_wall::supporters(&pose, &wall_poses, &wall_probe, wall_config);
        let sideways_mm = pair.sideways(&pose, held_mm);
        next.through_wall = Some(ThroughWall { thickness_mm: f.thickness_mm(), spread_mm: f.iqr_mm, fraction: f.fraction, reverse_fraction: r.fraction, supporting, tried: wall_config.thicknesses_mm.len().max(1), range_mm: Some((range.low_mm, range.high_mm)), given_mm: known, between_mm: None, sideways_mm });
        Some(next)
    };
    let polish = |c: &Candidate| -> Option<(Candidate, ThicknessRange)> {
        let near_mm = c.through_wall.expect("set above").thickness_mm;
        let limits = wall_config.range_mm;
        let (pose, held_mm, range) = thin_wall::settle(&pair, c.alignment.transform, near_mm, |evidence| {
            let range = evidence.map_or(ThicknessRange::unknown(limits), |e| e.within(limits));
            (known.unwrap_or(range.value_mm), range)
        });
        let next = as_wall(pose, held_mm, range, c)?;
        // Not much worse than where it started, unless the user said how thick it is.
        (known.is_some() || next.score() >= 0.9 * c.score()).then_some((next, range))
    };
    let mut polished: Vec<(Candidate, ThicknessRange)> = Vec::new();
    for c in walls.iter().take(wall_config.polish) {
        search.polished += 1;
        let Some(c) = polish(c) else { continue };
        polished.push(c);
    }
    // One result per pose and direction: the two directions finding the same pose is the evidence
    // that it is right. (Refinement can bring two starts to one pose.)
    let mut polished = distinct_poses(polished, |c| (c.0.reversed, c.0.alignment.transform), &wall_probe, 1.5, 2.0);
    // The others slid along the same fold to somewhere else: not rivals of the polished best. What
    // stays of its family is the best itself and the closest result of the other direction (the
    // evidence that both directions find it). Placements beyond `polish` were never refined and
    // are not offered.
    polished.sort_by(|a, b| b.0.score().total_cmp(&a.0.score()));
    if let Some((best, best_range)) = polished.first().copied() {
        let from_best = |c: &Candidate| Agreement::between(&best.alignment.transform, &c.alignment.transform, &wall_probe);
        let family = |c: &Candidate| from_best(c).within(6.0, 10.0);
        let twin = polished.iter().enumerate().filter(|(_, (c, _))| c.reversed != best.reversed && family(c)).min_by(|a, b| from_best(&a.1 .0).offset_mm.total_cmp(&from_best(&b.1 .0).offset_mm)).map(|(k, _)| k);
        // Both directions saw one wall: one thickness for both, and where they do not agree on it, the
        // range says so.
        if let Some(k) = twin {
            let range = best_range.joined(&polished[k].1);
            let held_mm = known.unwrap_or(range.value_mm);
            for i in [0, k] {
                let (c, own) = polished[i];
                let moved = known.is_none() && (held_mm - own.value_mm).abs() > 0.02;
                let pose = if moved { pair.hold(&c.alignment.transform, held_mm) } else { c.alignment.transform };
                if let Some(next) = as_wall(pose, held_mm, range, &c) {
                    polished[i] = (next, range);
                } else if let Some(w) = polished[i].0.through_wall.as_mut() {
                    w.range_mm = Some((range.low_mm, range.high_mm));
                }
            }
        }
        polished = polished.into_iter().enumerate().filter(|(k, (c, _))| *k == 0 || Some(*k) == twin || !family(c)).map(|(_, c)| c).collect();
    }
    search.refined = polished.iter().map(|c| c.0.alignment.transform).collect();
    let mut walls: Vec<Candidate> = polished.into_iter().map(|c| c.0).collect();
    walls.sort_by(|a, b| b.score().total_cmp(&a.score()));
    let floor = wall_config.clearly_better * ordinary_score.max(1e-3);
    // A placement through a wall is only offered when it is Good (an Uncertain one would replace a
    // correct but weak overlap, as on a same-side pair with a regular hole pattern) over enough of
    // both passes; against a Good, consistent ordinary placement it also has to cover most of both.
    //
    // And something has to confirm it ([`ThroughWall::confirmed`]), or the user says it is there.
    let found: Vec<(bool, Transform)> = walls.iter().map(|c| (c.reversed, c.alignment.transform)).collect();
    walls.retain(|c| {
        let tw = c.through_wall.expect("set above");
        let both_ways = || found.iter().any(|(reversed, t)| *reversed != c.reversed && Agreement::between(t, &c.alignment.transform, &wall_probe).within(config.max_rotation_deg, config.max_offset_mm));
        if known.is_none() && !tw.confirmed(both_ways) {
            return false;
        }
        let covered = tw.fraction.min(tw.reverse_fraction);
        let strong = !settled || covered >= wall_config.settled_contact;
        // Who says how thick the wall is says that it is one: then a placement that fits less well than
        // it might (the typed thickness is off) is shown for what it is instead of being withheld.
        let good = c.verdict() == Verdict::Good || (known.is_some() && c.verdict() != Verdict::Poor);
        good && (c.score() >= floor || known.is_some()) && covered >= wall_config.min_wall_fraction && strong
    });
    if walls.is_empty() {
        return match ordinary {
            Some(mut o) => {
                o.wall_search = Some(search);
                Ok(o)
            }
            None => Err(first_error.unwrap_or(AlignError::NotFound)),
        };
    }
    let tol = wall_tolerance(&walls);
    candidates.extend(walls);
    settle(&mut candidates, tol);
    let mut result = finish(candidates);
    result.wall_search = Some(search);
    match ordinary {
        _ if result.best.through_wall.is_some() => Ok(result),
        Some(mut o) => {
            o.wall_search = result.wall_search.take();
            Ok(o)
        }
        None => Err(first_error.unwrap_or(AlignError::NotFound)),
    }
}

/// `items` with one of every pose and direction kept (the first, so sort best first): a later item
/// of the same direction within `rotation_deg` and `offset_mm` of a kept pose is dropped.
fn distinct_poses<T>(items: Vec<T>, key: impl Fn(&T) -> (bool, Transform), probe: &[Vec3], rotation_deg: f32, offset_mm: f32) -> Vec<T> {
    let mut kept: Vec<(bool, Transform)> = Vec::new();
    items
        .into_iter()
        .filter(|item| {
            let (reversed, pose) = key(item);
            if kept.iter().any(|(r, k)| *r == reversed && Agreement::between(k, &pose, probe).within(rotation_deg, offset_mm)) {
                return false;
            }
            kept.push((reversed, pose));
            true
        })
        .collect()
}

/// RANSAC over feature correspondences; returns the best distinct hypotheses, best first.
fn ransac(src: &[Oriented], tgt: &[Oriented], corr: &[(usize, usize)], voxel: f32, config: &GlobalConfig) -> Vec<Transform> {
    let inlier_sq = (2.0 * voxel) * (2.0 * voxel);
    let min_edge = 3.0 * voxel;
    let chunks = 16usize;
    let per_chunk = config.ransac_iterations.div_ceil(chunks);
    let found: Vec<(usize, Transform)> = (0..chunks)
        .into_par_iter()
        .flat_map_iter(|c| {
            let mut rng = Rng::new(config.seed.wrapping_add(c as u64 * 7919));
            let mut out: Vec<(usize, Transform)> = Vec::new();
            for _ in 0..per_chunk {
                let pick = [rng.below(corr.len()), rng.below(corr.len()), rng.below(corr.len())];
                if pick[0] == pick[1] || pick[1] == pick[2] || pick[0] == pick[2] {
                    continue;
                }
                let s: Vec<Vec3> = pick.iter().map(|&k| src[corr[k].0].0).collect();
                let t: Vec<Vec3> = pick.iter().map(|&k| tgt[corr[k].1].0).collect();
                // Rigid motions keep distances: reject samples whose triangles differ.
                let consistent = [(0, 1), (1, 2), (0, 2)].iter().all(|&(a, b)| {
                    let (ds, dt) = ((s[a] - s[b]).length(), (t[a] - t[b]).length());
                    ds > min_edge && dt > min_edge && ds.min(dt) / ds.max(dt) > 0.9
                });
                if !consistent {
                    continue;
                }
                let Some((rot, trans)) = kabsch_align(&s, &t) else { continue };
                let pose = rigid(rot, trans);
                let m = pose.to_mat4();
                let inliers = corr.iter().filter(|&&(i, j)| m.transform_point3(src[i].0).distance_squared(tgt[j].0) <= inlier_sq).count();
                if inliers >= 3 {
                    out.push((inliers, pose));
                }
            }
            out
        })
        .collect();
    let mut found = found;
    found.sort_by_key(|f| std::cmp::Reverse(f.0));
    // Re-fit each kept hypothesis on its inliers; keep distinct ones.
    let mut kept: Vec<Transform> = Vec::new();
    for (_, pose) in found {
        if kept.len() >= config.candidates {
            break;
        }
        let m = pose.to_mat4();
        let (s, t): (Vec<Vec3>, Vec<Vec3>) = corr.iter().filter(|&&(i, j)| m.transform_point3(src[i].0).distance_squared(tgt[j].0) <= inlier_sq).map(|&(i, j)| (src[i].0, tgt[j].0)).unzip();
        let pose = kabsch_align(&s, &t).map(|(r, t)| rigid(r, t)).unwrap_or(pose);
        let distinct = kept.iter().all(|k| k.rotation.angle_between(pose.rotation) > 0.17 || (k.translation - pose.translation).length() > 4.0 * voxel);
        if distinct {
            kept.push(pose);
        }
    }
    kept
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic;
    use glam::Quat;

    /// A result whose scores are `quality`'s, with the plain and the grazing-aware fine matches
    /// given as (pairs, conflict).
    fn candidate(plain: (usize, f32), grazing: (usize, f32)) -> Candidate {
        let q = Quality { overlap: 0.5, rmse_mm: 0.1, visibility_conflict: 0.0, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        let fine = |(pairs, conflict): (usize, f32)| FineMatch { pairs, conflict, ..FineMatch::NONE };
        Candidate {
            alignment: Alignment { transform: Transform::default(), quality: q },
            reverse: q,
            voxel_mm: 1.0,
            reversed: false,
            fine: fine(plain),
            reverse_fine: fine(plain),
            fine_grazing: fine(grazing),
            reverse_fine_grazing: fine(grazing),
            symmetry: None,
            outline: None,
            through_wall: None,
        }
    }

    /// The plain ranking holds the scatter of walls seen at a grazing angle against a rival; when
    /// the best result does not agree with the other pass in fine detail, the rival is also
    /// judged without that, and then it counts. A best result that agrees (the stickers lie on
    /// each other) is not rivalled by it.
    #[test]
    fn a_rival_the_grazing_tolerance_clears_counts_unless_the_best_agrees_in_detail() {
        let rival = candidate((2000, 0.13), (2000, 0.01));
        // The best has stickers that do not agree (6 % conflicts either way).
        let uncertain_best = candidate((10_000, 0.06), (10_000, 0.06));
        assert!(!uncertain_best.agrees_in_detail());
        let plain = rival.score() / uncertain_best.score();
        assert!(plain < 0.5, "the premise: the plain ranking dismisses the rival ({plain:.2})");
        assert!(rival_ratio(&uncertain_best, &rival) >= RobustConfig::default().ambiguity_ratio, "{}", rival_ratio(&uncertain_best, &rival));
        // The best agrees: the rival stays dismissed.
        let clean_best = candidate((10_000, 0.004), (10_000, 0.004));
        assert!(clean_best.agrees_in_detail());
        assert_eq!(rival_ratio(&clean_best, &rival), rival.score() / clean_best.score());
        assert!(rival_ratio(&clean_best, &rival) < 0.5);
        // Too few pairs to call anything agreement.
        assert!(!candidate((300, 0.0), (300, 0.0)).agrees_in_detail());
    }

    /// A result with a `wall` and the given unmatched opening area (mm²), matched count and
    /// opening counts.
    fn wall_candidate(fraction: f32, unmatched_mm2: f32, matched: usize) -> Candidate {
        let mut c = candidate((2000, 0.01), (2000, 0.01));
        c.alignment.quality.shell = Some(crate::quality::Shell { pairs: 4000, fraction, offset_mm: -2.5, iqr_mm: 0.2, piercing: 0.0 });
        c.reverse.shell = c.alignment.quality.shell;
        c.outline = Some(OutlineMatch { comparable: 4000, target_openings: 6, source_openings: 6, matched, unmatched: 12 - matched, unmatched_mm2, shared_openings: 0, shared_mm2: 0.0, verdict: if unmatched_mm2 > 3.0 { crate::outline::OutlineVerdict::Disagrees } else { crate::outline::OutlineVerdict::Agrees } });
        c
    }

    #[test]
    fn a_fold_through_the_wall_is_replaced_by_a_wall_placement_that_keeps_the_openings() {
        // The best result folds the two faces of the wall onto each other (no wall, openings
        // plainly disagreeing); a lower-scoring placement puts them on either side of the wall and
        // keeps the through-openings.
        let fold = candidate((2000, 0.05), (2000, 0.05));
        let mut fold = fold;
        fold.outline = Some(OutlineMatch { comparable: 4000, target_openings: 5, source_openings: 5, matched: 0, unmatched: 10, unmatched_mm2: 120.0, shared_openings: 0, shared_mm2: 0.0, verdict: crate::outline::OutlineVerdict::Disagrees });
        let wall = wall_candidate(0.7, 12.0, 8);
        let candidates = vec![fold, wall];
        assert_eq!(better_through_wall(&candidates), Some(1));
        // A best result that already shows the wall is kept.
        let candidates = vec![wall, fold];
        assert_eq!(better_through_wall(&candidates), None);
        // The wall placement does not explain the openings better: no promotion.
        let similar = wall_candidate(0.7, 118.0, 2);
        let candidates = vec![fold, similar];
        assert_eq!(better_through_wall(&candidates), None);
        // Too little evidence either way: no promotion.
        let mut none = wall_candidate(0.7, 0.0, 0);
        none.outline = Some(OutlineMatch::NONE);
        let candidates = vec![fold, none];
        assert_eq!(better_through_wall(&candidates), None);
    }

    /// The ambiguity flag is only cleared for a rival that leaves clearly more opening area
    /// unmatched - the promotion margin (20 % and 8 mm²), not a few mm² that one-sided scan gaps
    /// produce on their own.
    #[test]
    fn a_rival_is_only_ruled_out_by_the_promotion_margin() {
        let outline = |matched: usize, unmatched_mm2: f32| OutlineMatch {
            comparable: 4000,
            target_openings: 4,
            source_openings: 4,
            matched,
            unmatched: 4 - matched.min(4),
            unmatched_mm2,
            shared_openings: 0,
            shared_mm2: 0.0,
            verdict: if unmatched_mm2 > 3.0 { crate::outline::OutlineVerdict::Disagrees } else { crate::outline::OutlineVerdict::Agrees },
        };
        let best = outline(3, 2.0);
        // 5 and 9 mm² more than the best: within the one-sided-gap noise, the rival stays.
        assert!(!openings_rule_out(&best, &outline(1, 5.0), false));
        assert!(!openings_rule_out(&best, &outline(1, 9.0), false));
        // The best matching nothing is no evidence that its openings agree.
        let silent = outline(0, 0.0);
        assert!(!openings_rule_out(&silent, &outline(0, 40.0), false));
        // Both turns of a shell match the same number of openings. The size
        // of the remaining gaps alone cannot decide which turn is right.
        assert!(!openings_rule_out(&outline(2, 368.0), &outline(2, 609.0), false));
        // Two faces of a wall against a fold is another question: there the area decides, as in the promotion.
        assert!(openings_rule_out(&outline(2, 20.0), &outline(4, 400.0), true));
        assert!(!openings_rule_out(&outline(2, 20.0), &outline(4, 400.0), false));
        // The rival must have enough shared area itself.
        let mut small = outline(1, 40.0);
        small.comparable = 200;
        assert!(!openings_rule_out(&best, &small, false));
        // 8 mm² more (and >= 20 %) clears it.
        assert!(openings_rule_out(&best, &outline(1, 10.0), false));
        // A big best needs the relative margin too: 100 -> 115 mm² is not enough, 125 is.
        let big = outline(3, 100.0);
        assert!(!openings_rule_out(&big, &outline(1, 115.0), false));
        assert!(openings_rule_out(&big, &outline(1, 125.0), false));
    }

    /// The tie on the shared surface: an equal fit over a third of the part asks, a worse fit or a strip does not.
    #[test]
    fn a_rival_that_fits_the_shared_surface_as_well_is_a_tie() {
        // `sharing(1.0)` covers half of the part.
        let best = sharing(1.8);
        assert!(tied_on_shared_surface(&best, &sharing(1.0)));
        assert!(!tied_on_shared_surface(&best, &sharing(0.4)), "a strip");
        let mut rough = sharing(1.0);
        rough.reverse.rmse_mm = 1.1 * best.reverse.rmse_mm.max(best.alignment.quality.rmse_mm);
        assert!(!tied_on_shared_surface(&best, &rough), "a worse fit");
        let mut detail = sharing(1.0);
        detail.reverse_fine.conflict = best.fine.conflict.max(best.reverse_fine.conflict) + 0.01;
        assert!(!tied_on_shared_surface(&best, &detail), "worse in detail");
        let mut loose = sharing(1.0);
        loose.alignment.quality.slide_mm = 20.0;
        assert!(!tied_on_shared_surface(&best, &loose), "nothing holds it in place");
        assert!(!tied_on_shared_surface(&sharing(1.4), &sharing(1.0)), "the best itself covers little");
        // Evidence that lowered its score, though each alone still reads Good.
        let mut through = sharing(1.0);
        through.reverse.visibility_conflict = 0.05;
        let mut below = sharing(1.0);
        below.alignment.quality.below_support = 0.015;
        for rival in [through, below] {
            assert_eq!(rival.verdict(), Verdict::Good);
            assert!(!tied_on_shared_surface(&best, &rival), "{rival:?}");
        }
    }

    /// A few wall pairs beside a rib do not make a placement the two faces of a wall.
    #[test]
    fn a_few_wall_pairs_are_not_two_faces() {
        let with = |fraction: f32| {
            let mut c = sharing(1.0);
            c.alignment.quality.shell = Some(crate::quality::Shell { offset_mm: -2.0, iqr_mm: 0.1, piercing: 0.0, fraction, pairs: 5000 });
            c
        };
        assert!(with(0.06).alignment.quality.wall().is_some());
        assert!(!two_faces(&with(0.06)));
        assert!(two_faces(&with(0.6)));
    }

    /// A result as good as `share` of a clear one, by its overlap.
    fn sharing(share: f32) -> Candidate {
        let mut c = candidate((2000, 0.01), (2000, 0.01));
        c.alignment.quality.overlap *= share;
        c.reverse.overlap *= share;
        c
    }

    fn outlines(contradicting_mm2: f32) -> Option<Silhouette> {
        Some(Silhouette { contradicting_mm2, unshared_mm2: contradicting_mm2, coverage: 0.95, cells: 4000 })
    }

    #[test]
    fn a_rival_with_better_silhouettes_is_promoted_or_makes_the_result_doubtful() {
        let says = |rival: &Candidate, best: Option<Silhouette>, other: Option<Silhouette>| silhouette_says(&[candidate((2000, 0.01), (2000, 0.01)), *rival], &[best, other], 0.7);
        let (close, weaker, weak) = (sharing(0.9), sharing(0.6), sharing(0.25));
        for (c, range) in [(&close, 0.7..1.0), (&weaker, 0.3..0.7), (&weak, 0.0..0.3)] {
            assert!(range.contains(&rival_ratio(&candidate((2000, 0.01), (2000, 0.01)), c)), "{}", c.score());
        }
        assert_eq!(says(&close, outlines(137.0), outlines(2.0)), SilhouetteSays::Promote(1));
        assert_eq!(says(&weaker, outlines(137.0), outlines(2.0)), SilhouetteSays::Doubt(1));
        assert_eq!(says(&weak, outlines(137.0), outlines(2.0)), SilhouetteSays::Nothing);
        // Not by less than the margin, nor by outlines the passes do not both show.
        assert_eq!(says(&close, outlines(9.0), outlines(2.0)), SilhouetteSays::Nothing);
        assert_eq!(says(&close, outlines(2.0), outlines(137.0)), SilhouetteSays::Nothing);
        let half = Some(Silhouette { coverage: 0.5, ..outlines(0.0).unwrap() });
        assert_eq!(says(&close, outlines(137.0), half), SilhouetteSays::Nothing);
        assert_eq!(says(&close, outlines(137.0), None), SilhouetteSays::Nothing);
        // Two outlines that are both contradicted decide nothing.
        assert_eq!(says(&close, outlines(137.0), outlines(20.0)), SilhouetteSays::Nothing);
        // A rival that disagrees more in fine detail is not promoted, however good its outline: ask.
        let mut rough = close;
        (rough.fine_grazing.conflict, rough.reverse_fine_grazing.conflict) = (0.03, 0.03);
        assert_eq!(says(&rough, outlines(137.0), outlines(2.0)), SilhouetteSays::Doubt(1));
        // A Poor result contradicts the data, whatever its outline.
        let mut poor = close;
        poor.alignment.quality = Quality::NONE;
        poor.reverse = Quality::NONE;
        assert_eq!(poor.verdict(), Verdict::Poor);
        assert_eq!(says(&poor, outlines(137.0), outlines(2.0)), SilhouetteSays::Nothing);
    }

    /// A bar 10 mm thick with one notched corner, seen from the same side twice: only the notch tells its
    /// place from half way round. It decides, and the through-opening rules stay switched off. That holds
    /// for parts thicker than a wall can be (8 mm): on a thinner one, half way round can pair the side
    /// walls as the two faces of a wall, and the opening rules then judge the pair too.
    #[test]
    fn a_notch_decides_without_the_through_opening_rules() {
        let bar = |seed: u64| -> Vec<Oriented> {
            let mut rng = Rng::new(seed);
            let mut points = Vec::new();
            while points.len() < 6000 {
                let (x, y) = (rng.unit() * 70.0 - 35.0, rng.unit() * 24.0 - 12.0);
                if !(x > 25.0 && y > 6.0) {
                    points.push((Vec3::new(x, y, 0.03 * rng.normal()), Vec3::Z));
                }
            }
            let corners = [(-35.0, -12.0), (35.0, -12.0), (35.0, 6.0), (25.0, 6.0), (25.0, 12.0), (-35.0, 12.0)];
            for (k, &(x, y)) in corners.iter().enumerate() {
                let next = corners[(k + 1) % corners.len()];
                let (from, along) = (Vec3::new(x, y, 0.0), Vec3::new(next.0 - x, next.1 - y, 0.0));
                let out = along.cross(Vec3::Z).normalize();
                points.extend((0..(along.length() * 28.0) as usize).map(|_| (from + along * rng.unit() - Vec3::Z * 10.0 * rng.unit() + out * 0.03 * rng.normal(), out)));
            }
            points
        };
        let own = object_pose(Quat::from_rotation_z(2.0) * Quat::from_rotation_x(0.2), Vec3::new(35.0, -20.0, 8.0));
        let source = PassCloud { points: bar(1).into_iter().map(|(p, n)| (own.transform_point3(p), own.rotation * n)).collect(), ..Default::default() };
        let target = PassCloud { points: bar(2), ..Default::default() };
        let found = align_robust(&source, &target, &RobustConfig::default()).expect("aligned");
        let (rot, disp) = errors(&found.transform(), &own.inverse(), &source.points.iter().map(|p| p.0).collect::<Vec<_>>());
        assert!(rot < 1.0 && disp < 1.0, "rot {rot:.2} deg, disp {disp:.2} mm");
        assert!(!found.ambiguous(), "{:?}", found.ambiguity);
        assert!(found.candidates.iter().chain(&found.alternatives).all(|c| c.outline.is_none()));
    }

    /// A one-sided plate at z = 0 with a square through-opening over `hole`, on a 0.4 mm grid.
    fn bore_plate(hole: Option<(f32, f32, f32, f32)>) -> Vec<Oriented> {
        let mut v = Vec::new();
        let mut x = -20.0f32;
        while x <= 20.0 {
            let mut y = -15.0f32;
            while y <= 15.0 {
                let in_hole = hole.is_some_and(|(x0, x1, y0, y1)| x > x0 && x < x1 && y > y0 && y < y1);
                if !in_hole {
                    v.push((Vec3::new(x, y, 0.0), Vec3::Z));
                }
                y += 0.4;
            }
            x += 0.4;
        }
        v
    }

    /// The fine fallback prefers a wall placement only when it shows clearly more shared opening
    /// area (a bore both faces leave empty); a fold that moves the bore has none, and without a
    /// through-opening nothing is promoted.
    #[test]
    fn a_wall_placement_with_shared_openings_is_preferred() {
        // A 1.6 x 10 mm slot on the -x side: narrow enough for the fine closing to fill, so it
        // is a shared opening when the two faces line up.
        let plate = bore_plate(Some((-9.0, -1.0, -0.8, 0.8)));
        // A half turn about z moves the slot to the +x side: a fold of one face onto the other,
        // which leaves no shared opening.
        let moves_the_bore = rigid(Quat::from_rotation_z(std::f32::consts::PI), Vec3::ZERO);
        let mut best = candidate((2000, 0.05), (2000, 0.05));
        best.alignment.transform = moves_the_bore;
        let mut wall = candidate((2000, 0.01), (2000, 0.01));
        wall.alignment.quality.shell = Some(crate::quality::Shell { pairs: 4000, fraction: 0.7, offset_mm: -2.5, iqr_mm: 0.2, piercing: 0.0 });
        let mut fold = wall.clone();
        fold.alignment.transform = moves_the_bore;
        // The wall placement keeps the bore; the fold moves it, so it has no shared area.
        assert_eq!(better_shared_openings(&[best.clone(), fold.clone(), wall.clone()], &plate, &plate), Some(2));
        // The fold as the only wall candidate is not promoted.
        assert_eq!(better_shared_openings(&[best.clone(), fold], &plate, &plate), None);
        // Two plain sheets have no shared opening to go by.
        let plain = bore_plate(None);
        assert_eq!(better_shared_openings(&[best, wall], &plain, &plain), None);
    }

    /// The seeded reverse ICP only confirms when there is something to compare with, the rival
    /// check ran and found no rival, and the best pose is Good on its own.
    #[test]
    fn the_seeded_reverse_icp_needs_evidence_to_confirm() {
        let agreement = Agreement { rotation_deg: 0.2, offset_mm: 0.4 };
        let rival = Ambiguity { rival: candidate((2000, 0.0), (2000, 0.0)), ratio: 0.9, agreement };
        let on = |symmetry| RobustConfig { symmetry, ..RobustConfig::default() };
        assert!(reverse_icp_may_confirm(&on(true), Some(&agreement), None, Verdict::Good));
        assert!(!reverse_icp_may_confirm(&on(false), Some(&agreement), None, Verdict::Good), "the rival check did not run");
        assert!(!reverse_icp_may_confirm(&on(true), None, None, Verdict::Good), "nothing found the other way round");
        assert!(!reverse_icp_may_confirm(&on(true), Some(&agreement), Some(&rival), Verdict::Good), "a rival exists");
        assert!(!reverse_icp_may_confirm(&on(true), Some(&agreement), None, Verdict::Fair), "the pose is not Good");
    }

    fn object_pose(rot: Quat, t: Vec3) -> Transform {
        rigid(rot, t)
    }

    /// (rotation error in degrees, largest point displacement on the object in mm).
    fn errors(found: &Transform, truth: &Transform, probe: &[Vec3]) -> (f32, f32) {
        (crate::rotation_angle(found.rotation, truth.rotation).to_degrees(), crate::displacement_on(found, truth, probe))
    }

    #[test]
    fn aligns_a_flipped_pass_without_a_guess() {
        let obj = synthetic::object(1.0);
        // Pass A: object upright at the origin, seen from all around, from above.
        let a_pose = Transform::default();
        let a = synthetic::pass(&obj, &a_pose, &synthetic::ring(Vec3::ZERO, 0.6, 0.0, 6.0, 10, 260.0), 0.1, 0.8, 1);
        // Pass B: flipped upside down and moved; seen from above again (so sees the bottom).
        let b_pose = object_pose(Quat::from_rotation_x(std::f32::consts::PI) * Quat::from_rotation_z(0.8), Vec3::new(140.0, -60.0, 25.0));
        let b = synthetic::pass(&obj, &b_pose, &synthetic::ring(Vec3::new(140.0, -60.0, 25.0), 0.6, 0.3, 6.3, 10, 260.0), 0.1, 0.8, 2);
        // Truth: A <- B = A_pose * B_pose^-1.
        let truth = crate::compose(&a_pose, &b_pose.inverse());
        let start = std::time::Instant::now();
        let found = align_global(&b, &a, &GlobalConfig::default()).expect("aligned");
        let elapsed = start.elapsed();
        let (rot, disp) = errors(&found.transform, &truth, &b.points.iter().map(|p| p.0).collect::<Vec<_>>());
        eprintln!("flipped: rotation error {rot:.3} deg, max displacement {disp:.3} mm, {:?}, quality {:?}", elapsed, found.quality);
        assert!(rot < 0.3, "rotation error {rot:.3} deg");
        assert!(disp < 0.6, "displacement {disp:.3} mm");
        assert_eq!(found.quality.verdict(), crate::Verdict::Good, "{:?}", found.quality);
    }

    /// Several random placements with sensor-like noise (0.25 mm) and fewer views: success rate,
    /// accuracy and time.
    #[test]
    fn aligns_from_random_placements_with_noise() {
        let obj = synthetic::object(1.0);
        let a = synthetic::pass(&obj, &Transform::default(), &synthetic::ring(Vec3::ZERO, 0.7, 0.0, 6.0, 8, 280.0), 0.25, 0.8, 30);
        let mut rng = crate::cloud::Rng::new(77);
        let (mut worst_rot, mut worst_disp, mut slowest) = (0.0f32, 0.0f32, std::time::Duration::ZERO);
        for k in 0..5 {
            let axis = Vec3::new(rng.normal(), rng.normal(), rng.normal()).normalize();
            let pose = object_pose(Quat::from_axis_angle(axis, 0.8 + 2.3 * rng.unit()), Vec3::new(rng.normal(), rng.normal(), rng.normal()) * 80.0);
            let centre = pose.transform_point3(Vec3::ZERO);
            let b = synthetic::pass(&obj, &pose, &synthetic::ring(centre, 0.7, rng.unit() * 6.0, rng.unit() * 6.0 + 4.0, 6, 280.0), 0.25, 0.8, 31 + k);
            let t0 = std::time::Instant::now();
            let found = align_global(&b, &a, &GlobalConfig::default()).expect("aligned");
            slowest = slowest.max(t0.elapsed());
            let (rot, disp) = errors(&found.transform, &pose.inverse(), &b.points.iter().map(|p| p.0).collect::<Vec<_>>());
            eprintln!("placement {k}: rotation error {rot:.3} deg, max displacement {disp:.3} mm, {:?}", found.quality);
            worst_rot = worst_rot.max(rot);
            worst_disp = worst_disp.max(disp);
        }
        eprintln!("random placements: worst rotation {worst_rot:.3} deg, worst displacement {worst_disp:.3} mm, slowest {slowest:?}");
        assert!(worst_rot < 0.5 && worst_disp < 1.0, "worst rot {worst_rot:.3} deg, disp {worst_disp:.3} mm");
    }

    #[test]
    fn aligns_partially_overlapping_passes() {
        let obj = synthetic::object(1.0);
        // Same object orientation, but each pass covers only half the way round.
        let a = synthetic::pass(&obj, &Transform::default(), &synthetic::ring(Vec3::ZERO, 0.5, -0.3, 1.5, 5, 260.0), 0.12, 0.8, 3);
        let b_pose = object_pose(Quat::from_euler(glam::EulerRot::ZXY, 2.2, 0.4, -0.3), Vec3::new(-30.0, 80.0, 10.0));
        let centre = b_pose.transform_point3(Vec3::ZERO);
        // Object-relative azimuths about 2.0..3.8 (the object is turned by 2.2 about Z).
        let b = synthetic::pass(&obj, &b_pose, &synthetic::ring(centre, 0.5, 4.2, 6.0, 5, 260.0), 0.12, 0.8, 4);
        let truth = b_pose.inverse();
        let found = align_global(&b, &a, &GlobalConfig::default()).expect("aligned");
        let (rot, disp) = errors(&found.transform, &truth, &b.points.iter().map(|p| p.0).collect::<Vec<_>>());
        eprintln!("partial: rotation error {rot:.3} deg, max displacement {disp:.3} mm, quality {:?}", found.quality);
        assert!(rot < 0.4 && disp < 0.8, "rot {rot:.3} deg, disp {disp:.3} mm");
        assert!(found.quality.overlap > 0.1 && found.quality.overlap < 0.8, "{:?}", found.quality);
    }

    #[test]
    fn robust_alignment_agrees_both_ways() {
        let obj = synthetic::object(1.0);
        let a = synthetic::pass(&obj, &Transform::default(), &synthetic::ring(Vec3::ZERO, 0.6, 0.0, 6.0, 10, 260.0), 0.1, 0.8, 1);
        let b_pose = object_pose(Quat::from_rotation_x(std::f32::consts::PI) * Quat::from_rotation_z(0.8), Vec3::new(140.0, -60.0, 25.0));
        let b = synthetic::pass(&obj, &b_pose, &synthetic::ring(Vec3::new(140.0, -60.0, 25.0), 0.6, 0.3, 6.3, 10, 260.0), 0.1, 0.8, 2);
        let truth = b_pose.inverse();
        let t0 = std::time::Instant::now();
        let found = align_robust(&b, &a, &RobustConfig::default()).expect("aligned");
        for c in &found.candidates {
            eprintln!("voxel {:.2}, reversed {}: score {:.3}, {:?}, {:?}", c.voxel_mm, c.reversed, c.score(), c.verdict(), errors(&c.alignment.transform, &truth, &[Vec3::ZERO]));
        }
        eprintln!("robust: {:?}, agreement {:?}, {} agreeing", t0.elapsed(), found.agreement, found.agreeing);
        let (rot, disp) = errors(&found.transform(), &truth, &b.points.iter().map(|p| p.0).collect::<Vec<_>>());
        assert!(rot < 0.3 && disp < 0.6, "rot {rot:.3} deg, disp {disp:.3} mm");
        assert_eq!(found.candidates.len(), 6);
        assert!(found.consistent && found.agreeing >= 4, "{:?}, {} agreeing", found.agreement, found.agreeing);
        assert_eq!(found.verdict(), crate::Verdict::Good);
        // Ranked: scores fall along the list (within one verdict class).
        assert!(found.candidates.windows(2).all(|w| w[0].verdict() == crate::Verdict::Poor || w[1].verdict() == crate::Verdict::Poor || w[0].score() >= w[1].score()));
    }

    #[test]
    fn robust_alignment_needs_points() {
        let tiny = PassCloud { points: synthetic::object(1.0).into_iter().take(50).collect(), ..Default::default() };
        let full = PassCloud { points: synthetic::object(1.0), ..Default::default() };
        assert_eq!(align_robust(&tiny, &full, &RobustConfig::default()).err(), Some(AlignError::TooFewPoints("moving pass")));
    }

    #[test]
    fn both_passes_share_one_feature_grid() {
        let obj = synthetic::object(1.0);
        let sparse: Vec<Oriented> = obj.iter().step_by(5).copied().collect();
        // The dense pass sets the grid; the sparse one is resampled on the same grid.
        let (s, t, voxel) = shared_grid(&obj, &sparse, 1.5, 3000);
        assert!(voxel > 1.5 && s.len() <= 3000 && t.len() <= 3000, "voxel {voxel}, {} / {}", s.len(), t.len());
        assert_eq!(s.len(), downsample(&obj, voxel).len());
        assert_eq!(t.len(), downsample(&sparse, voxel).len());
        // Already small enough: the requested grid stays.
        assert_eq!(shared_grid(&sparse, &sparse, 4.0, 100_000).2, 4.0);
    }

    #[test]
    fn wrong_alignment_scores_poorly() {
        let obj = synthetic::object(1.0);
        let a = synthetic::pass(&obj, &Transform::default(), &synthetic::ring(Vec3::ZERO, 0.6, 0.0, 6.0, 8, 260.0), 0.1, 0.8, 5);
        let b = synthetic::pass(&obj, &Transform::default(), &synthetic::ring(Vec3::ZERO, 0.6, 0.4, 6.4, 8, 260.0), 0.1, 0.8, 6);
        let q = QualityConfig::for_sample(2.0);
        let right = crate::evaluate(&b, &a, &Transform::default(), q);
        // Upside down in place: much of it lands inside or in front of measured surface.
        let wrong = crate::evaluate(&b, &a, &rigid(Quat::from_rotation_x(std::f32::consts::PI), Vec3::ZERO), q);
        eprintln!("right {right:?}\nwrong {wrong:?}");
        assert_eq!(right.verdict(), crate::Verdict::Good);
        assert!(wrong.visibility_conflict > 0.08, "{wrong:?}");
        assert_ne!(wrong.verdict(), crate::Verdict::Good);
        assert!(wrong.score() < right.score() * 0.3);
    }
}
