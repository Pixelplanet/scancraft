//! Placing a pass by hand: the user says roughly where it goes, the surfaces are fitted from there.
//!
//! The automatic search ([`crate::align_robust`]) can settle on a wrong placement that explains
//! the data as well as the right one or better, most often half a turn off: on a plate scanned
//! from both sides it folds one measured face onto the other. The user sees that at once. Here are
//! the pieces for saying so:
//!
//! - [`pass_axes`]: the three axes of a pass's own box, to flip it about;
//! - [`half_turn`]: the pass turned by 180 degrees about one of them;
//! - [`nudge`]: the pass moved and turned by numbers, along the project's axes;
//! - [`fit_from`]: the surfaces fitted from such a placement. A fit that leaves the placement (it
//!   slides back to where the pass was, or far away) is dropped: the user's placement wins;
//! - [`align_two_sides`]: the user says that two passes are the two sides of a wall about so many
//!   millimetres thick, and only that is searched ([`crate::thin_wall`]).
//!
//! All transforms are `target <- source` in mm.

use glam::{DQuat, DVec3, Quat, Vec3};
use rayon::prelude::*;
use scancraft_core::Transform;
use scancraft_slam::point_to_plane::{align, PlaneTarget};

use crate::cloud::{downsample, downsample_to, Index};
use crate::global::{auto_voxel, refine_fine, shared_grid, Ambiguity, Candidate, GlobalConfig};
use crate::quality::{dominant_direction, evaluate_sampled, fine_match_both, FineMatch, QualityConfig, WALL_MAX_MM, WALL_MIN_MM};
use crate::refine::{refine_shell, ShellConfig};
use crate::thin_wall::{self, ThinWallConfig, ThroughWall};
use crate::{compose, rigid, Agreement, AlignError, Alignment, Oriented, PassCloud, Verdict};

// ------------------------------------------------------------------ the pass's own axes

/// The box a pass fills, in the pass's own frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PassAxes {
    /// Middle of the box. Not the centroid: a pass sees mostly one side of the part, which pulls
    /// the centroid towards that side.
    pub centre: Vec3,
    /// Unit axes of the box: the longest side, the middle one, the thinnest.
    pub axes: [Vec3; 3],
    /// Length of the box along each of `axes`, mm.
    pub size_mm: [f32; 3],
}

impl PassAxes {
    /// Much thinner than wide: a plate or one face of one.
    pub fn flat(&self) -> bool {
        self.size_mm[2] < 0.25 * self.size_mm[1]
    }
}

/// Points in cells that touch (also at a corner) are one piece; the cells are this many point
/// spacings wide, at least [`PIECE_CELL_MM`]. (With 3 mm cells the blocks 6 mm beside a plate hung
/// on it through a few points of the table's edge.)
const PIECE_CELL_SPACINGS: f32 = 2.2;
const PIECE_CELL_MM: f32 = 1.0;
/// A piece with at least this share of the largest one's cells counts as part of the object
/// wherever it lies (a part can be scanned in two halves).
const PIECE_SHARE: f32 = 0.5;
/// A small piece may stick out of the box this far, mm.
const PIECE_MARGIN_MM: f32 = 3.0;

/// The median distance from a point to its nearest neighbour, mm.
fn spacing(points: &[Oriented]) -> f32 {
    let finite: Vec<Vec3> = points.iter().map(|p| p.0).filter(|p| p.is_finite()).collect();
    if finite.len() < 10 {
        return 0.0;
    }
    let sample: Vec<Vec3> = finite.iter().step_by((finite.len() / 1000).max(1)).copied().collect();
    let index = Index::new(finite);
    let mut d: Vec<f32> = sample.iter().filter_map(|p| index.nearest_n(*p, 2).last().map(|n| n.0.sqrt())).collect();
    d.sort_by(f32::total_cmp);
    d.get(d.len() / 2).copied().unwrap_or(0.0)
}

/// The part of a pass without the loose pieces beside it. The object isolation can leave a fifth
/// of a pass as clutter from the table (marker blocks, a stray tool); it moved with neither
/// the part nor its box, so it bends the box and pulls a fit with little overlap away from the part.
///
/// Kept are the largest connected piece, every piece at least half as large, and the small ones
/// that lie within the box of those. A pass that is one piece comes back unchanged.
fn main_piece(points: &[Oriented]) -> Vec<Oriented> {
    use std::collections::HashMap;
    let cell_mm = (PIECE_CELL_SPACINGS * spacing(points)).max(PIECE_CELL_MM);
    let cell = |p: Vec3| (p / cell_mm).floor().as_ivec3();
    let mut piece: HashMap<glam::IVec3, usize> = points.iter().filter(|p| p.0.is_finite()).map(|p| (cell(p.0), usize::MAX)).collect();
    let mut cells: Vec<glam::IVec3> = piece.keys().copied().collect();
    cells.sort_unstable_by_key(|c| c.to_array());
    let mut sizes: Vec<usize> = Vec::new();
    let mut open = Vec::new();
    for c in cells {
        if piece[&c] != usize::MAX {
            continue;
        }
        let id = sizes.len();
        sizes.push(0);
        piece.insert(c, id);
        open.push(c);
        while let Some(c) = open.pop() {
            sizes[id] += 1;
            for (x, y, z) in (0..27).map(|i| (i % 3 - 1, i / 3 % 3 - 1, i / 9 - 1)) {
                let n = c + glam::IVec3::new(x, y, z);
                if let Some(p) = piece.get_mut(&n).filter(|p| **p == usize::MAX) {
                    *p = id;
                    open.push(n);
                }
            }
        }
    }
    let largest = sizes.iter().copied().max().unwrap_or(0);
    let mut keep: Vec<bool> = sizes.iter().map(|s| *s as f32 >= PIECE_SHARE * largest as f32).collect();
    if keep.iter().all(|k| *k) {
        return points.to_vec();
    }
    let of = |p: &Oriented| piece.get(&cell(p.0)).copied().unwrap_or(usize::MAX);
    let taken = |keep: &[bool]| -> Vec<Oriented> { points.iter().filter(|p| keep.get(of(p)).copied().unwrap_or(false)).copied().collect() };
    if let Some(b) = box_axes(&taken(&keep)) {
        // Small pieces inside the box (an island of the part behind a gap in the scan) belong to it.
        let mut inside = vec![(0usize, 0usize); sizes.len()];
        for p in points {
            if let Some(n) = inside.get_mut(of(p)) {
                let d = p.0 - b.centre;
                n.0 += usize::from((0..3).all(|k| d.dot(b.axes[k]).abs() <= 0.5 * b.size_mm[k] + PIECE_MARGIN_MM));
                n.1 += 1;
            }
        }
        for (k, (within, all)) in keep.iter_mut().zip(inside) {
            *k |= within * 10 >= all * 9 && all > 0;
        }
    }
    taken(&keep)
}

/// Points the box is measured on.
const AXES_POINTS: usize = 8000;
/// The box is measured between this share of the points and its complement, so leftover clutter
/// does not move it.
const AXES_TAIL: f32 = 0.01;
/// Boxes whose volume is within this share of the smallest are equally good: between the
/// percentiles a flat edge gives a flat minimum about 2 degrees wide, whose middle is the edge.
const AXES_FLAT: f32 = 0.004;

/// The smallest box round a pass and its axes; `None` with too few (finite) points.
///
/// Starts from the principal axes. On a square plate the two in-plane ones are arbitrary, so
/// each principal axis is also taken as the box's normal while the box is turned about it, and the
/// box with the smallest volume wins.
///
/// Loose pieces beside the part (clutter the isolation left) do not count.
pub fn pass_axes(points: &[Oriented]) -> Option<PassAxes> {
    box_axes(&main_piece(points))
}

fn box_axes(points: &[Oriented]) -> Option<PassAxes> {
    let finite: Vec<Oriented> = points.iter().filter(|p| p.0.is_finite()).copied().collect();
    if finite.len() < 10 {
        return None;
    }
    // An even sample: the scanner sees some places many times, which would weigh in the axes.
    let (sample, _) = downsample_to(&finite, 0.5, AXES_POINTS);
    let sample: Vec<Vec3> = if sample.len() >= 10 { sample.iter().map(|p| p.0).collect() } else { finite.iter().map(|p| p.0).collect() };
    let mean = (sample.iter().map(|p| p.as_dvec3()).sum::<DVec3>() / sample.len() as f64).as_vec3();
    let mut c = [[0.0f64; 3]; 3];
    for p in &sample {
        let d = (*p - mean).as_dvec3().to_array();
        for (i, row) in c.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += d[i] * d[j];
            }
        }
    }
    let (_, vectors) = crate::eigen::eigen3(c);
    let principal: Vec<Vec3> = (0..3).map(|k| crate::eigen::vec3_of(&vectors, k)).collect();
    // Lower and upper end of the points along `axis`, from `mean`.
    let ends = |axis: Vec3| -> (f32, f32) {
        let mut v: Vec<f32> = sample.iter().map(|p| (*p - mean).dot(axis)).collect();
        let k = ((v.len() as f32 * AXES_TAIL) as usize).min((v.len() - 1) / 2);
        let last = v.len() - 1 - k;
        let hi = *v.select_nth_unstable_by(last, f32::total_cmp).1;
        let lo = *v.select_nth_unstable_by(k, f32::total_cmp).1;
        (lo, hi)
    };
    let length = |axis: Vec3| -> f32 {
        let (lo, hi) = ends(axis);
        (hi - lo).max(1e-3)
    };
    // The box about `normal` turned by `deg` from `u`.
    let turned = |normal: Vec3, u: Vec3, deg: f32| -> [Vec3; 3] {
        let a = (Quat::from_axis_angle(normal, deg.to_radians()) * u).normalize();
        [normal, a, normal.cross(a).normalize()]
    };
    let mut best: Option<(f32, [Vec3; 3])> = None;
    for (k, &normal) in principal.iter().enumerate() {
        if normal == Vec3::ZERO {
            continue;
        }
        let u = principal[(k + 1) % 3];
        let u = (u - normal * u.dot(normal)).try_normalize().unwrap_or_else(|| normal.any_orthonormal_vector());
        let area = |deg: f32| -> f32 {
            let b = turned(normal, u, deg);
            length(b[1]) * length(b[2])
        };
        // Quarter-degree steps: the middle of the flat bottom round the smallest one.
        const STEPS: i32 = 360;
        let areas: Vec<f32> = (0..STEPS).into_par_iter().map(|i| area(i as f32 * 0.25)).collect();
        let at = (0..STEPS as usize).min_by(|&a, &b| areas[a].total_cmp(&areas[b])).unwrap_or(0) as i32;
        let limit = areas[at as usize] * (1.0 + AXES_FLAT);
        let reach = |step: i32| -> i32 { (1..=20).take_while(|n| areas[(at + step * n).rem_euclid(STEPS) as usize] <= limit).last().unwrap_or(0) };
        let middle = at as f32 + 0.5 * (reach(1) - reach(-1)) as f32;
        let frame = turned(normal, u, middle * 0.25);
        let volume = length(normal) * length(frame[1]) * length(frame[2]);
        if best.as_ref().is_none_or(|(v, _)| volume < *v) {
            best = Some((volume, frame));
        }
    }
    let (_, frame) = best?;
    let mut sides: Vec<(Vec3, f32, f32)> = frame.iter().map(|&a| { let (lo, hi) = ends(a); (a, lo, hi) }).collect();
    sides.sort_by(|a, b| (b.2 - b.1).total_cmp(&(a.2 - a.1)));
    let centre = mean + sides.iter().map(|(a, lo, hi)| *a * (0.5 * (lo + hi))).sum::<Vec3>();
    Some(PassAxes { centre, axes: [sides[0].0, sides[1].0, sides[2].0], size_mm: [sides[0].2 - sides[0].1, sides[1].2 - sides[1].1, sides[2].2 - sides[2].1] })
}

// ------------------------------------------------------------------ hand placements

/// `pose` with the pass first turned by 180 degrees about `axis` through `centre` (both in the
/// pass's own frame). Applying it twice gives `pose` back.
pub fn half_turn(pose: &Transform, axis: Vec3, centre: Vec3) -> Transform {
    let a = axis.normalize();
    // H(x) = 2 a (a . x) - x + 2 (c - a (a . c))
    let turn = rigid(Quat::from_xyzw(a.x, a.y, a.z, 0.0), 2.0 * (centre - a * a.dot(centre)));
    compose(pose, &turn)
}

/// `start` turned by `turn_deg` about the target's axes (X first, then Y, then Z) through the
/// pass's `centre` (pass frame), and moved by `move_mm` along the target's axes. The numbers are the
/// whole state: the pose always comes from `start` and them, so zeros give `start` back.
pub fn nudge(start: &Transform, centre: Vec3, move_mm: Vec3, turn_deg: Vec3) -> Transform {
    if move_mm == Vec3::ZERO && turn_deg == Vec3::ZERO {
        return *start;
    }
    let r = turn_deg.as_dvec3() * std::f64::consts::PI / 180.0;
    let turn = DQuat::from_rotation_z(r.z) * DQuat::from_rotation_y(r.y) * DQuat::from_rotation_x(r.x);
    let cp = start.transform_point3(centre).as_dvec3();
    let translation = turn * (start.translation.as_dvec3() - cp) + cp + move_mm.as_dvec3();
    rigid((turn * start.rotation.as_dquat()).normalize().as_quat(), translation.as_vec3())
}

// ------------------------------------------------------------------ fitting from a hand placement

/// Settings of [`fit_from`].
#[derive(Debug, Clone, Copy)]
pub struct HandFitConfig {
    /// Grid of the final ICP, mm.
    pub fine_mm: f32,
    /// Grid every result is measured on, mm.
    pub measure_mm: f32,
    /// How far a result may be from the hand placement.
    pub limits: HandLimits,
    /// A result needs at least this share of the pass paired with the target (same side or
    /// through a wall) to count as held at all.
    pub min_contact: f32,
}

/// How far a fit may take the pass from where the user put it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HandLimits {
    /// Rotation, degrees.
    pub turn_deg: f32,
    /// RMS displacement of the pass, mm.
    pub move_mm: f32,
    /// A flat pass may first be turned this far about its thinnest axis through its middle,
    /// degrees; the two limits above count from there.
    pub spin_deg: f32,
}

impl HandLimits {
    /// Move / Turn: the user puts the pass where it goes.
    pub const MOVED: HandLimits = HandLimits { turn_deg: 20.0, move_mm: 25.0, spin_deg: 0.0 };
    /// Flip: the middle of the pass's box is only a guess at the point the part was turned about.
    pub const FLIPPED: HandLimits = HandLimits { turn_deg: 20.0, move_mm: 60.0, spin_deg: 60.0 };
}

impl HandFitConfig {
    pub fn moved() -> Self {
        HandFitConfig { fine_mm: 1.0, measure_mm: 1.5, limits: HandLimits::MOVED, min_contact: 0.05 }
    }

    pub fn flipped() -> Self {
        HandFitConfig { limits: HandLimits::FLIPPED, ..HandFitConfig::moved() }
    }
}

/// Why a fit does not count as a fit of the hand placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeftBecause {
    /// It turned back towards where the pass was before the flip.
    SlidBack,
    /// It is too far from where the user put the pass.
    TooFar,
}

/// What became of a fit from a hand placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HandOutcome {
    /// The surfaces hold the pass near the hand placement (how well is the fit's own verdict).
    Fitted,
    /// Fits were found, but all of them left the hand placement.
    LeftPlacement(LeftBecause),
    /// Nowhere near the hand placement does enough of the pass meet the target.
    NothingToHold,
}

/// The result of [`fit_from`].
#[derive(Debug, Clone)]
pub struct HandFit {
    /// The hand placement itself, measured.
    pub hand: Candidate,
    /// The best fit that stayed near it; `None` unless `outcome` is [`HandOutcome::Fitted`].
    pub fitted: Option<Candidate>,
    /// How far the fit moved the pass from the hand placement.
    pub moved: Option<Agreement>,
    pub outcome: HandOutcome,
    /// Every fit that found enough surface, best first, whether or not it stayed near the hand
    /// placement (a diagnostic; [`HandFit::unlimited`]).
    pub tried: Vec<Candidate>,
}

impl HandFit {
    /// The best fit whether or not it stayed near the hand placement.
    pub fn unlimited(&self) -> Option<&Candidate> {
        self.tried.first()
    }
}

/// Whether the fit `result` left the hand placement `start`, and how. `before` is where the pass was
/// before a flip (`None` for Move / Turn, which has no placement to slide back to). `own` are the
/// pass's axes, for [`HandLimits::spin_deg`].
pub fn left_placement(start: &Transform, before: Option<&Transform>, result: &Transform, probe: &[Vec3], own: Option<&PassAxes>, limits: HandLimits) -> Option<LeftBecause> {
    let start = match own.filter(|a| a.flat() && limits.spin_deg > 0.0) {
        Some(own) => {
            // The part of the turn from start to result that is about the thinnest axis.
            let turn = (start.rotation.inverse() * result.rotation).normalize();
            let along = turn.xyz().dot(own.axes[2]);
            let deg = (2.0 * along.atan2(turn.w)).to_degrees();
            let deg = if deg > 180.0 { deg - 360.0 } else if deg < -180.0 { deg + 360.0 } else { deg };
            &spun(start, own, deg.clamp(-limits.spin_deg, limits.spin_deg))
        }
        None => start,
    };
    let moved = Agreement::between(start, result, probe);
    if before.is_some_and(|b| crate::rotation_angle(b.rotation, result.rotation).to_degrees() < moved.rotation_deg) {
        return Some(LeftBecause::SlidBack);
    }
    (!moved.within(limits.turn_deg, limits.move_mm)).then_some(LeftBecause::TooFar)
}

/// `pose` with the pass first turned by `deg` about its thinnest axis through its middle.
fn spun(pose: &Transform, own: &PassAxes, deg: f32) -> Transform {
    let turn = Quat::from_axis_angle(own.axes[2], deg.to_radians());
    compose(pose, &rigid(turn, own.centre - turn * own.centre))
}

/// Both passes sampled on one grid, with what [`Candidate`]s are measured with.
/// (`global.rs`, `robust_impl`: the same measures, made there from its own locals.)
struct Bench<'a> {
    source: &'a PassCloud,
    target: &'a PassCloud,
    src: Vec<Oriented>,
    tgt: Vec<Oriented>,
    src_index: Index,
    tgt_index: Index,
    quality: QualityConfig,
    src_view: Option<Vec3>,
    tgt_view: Option<Vec3>,
}

impl<'a> Bench<'a> {
    fn new(source: &'a PassCloud, target: &'a PassCloud, grid_mm: f32) -> Self {
        let (src, tgt, grid) = shared_grid(&source.points, &target.points, grid_mm, 60_000);
        let index = |p: &[Oriented]| Index::new(p.iter().map(|p| p.0).collect());
        Bench { source, target, src_index: index(&src), tgt_index: index(&tgt), quality: QualityConfig::for_sample(grid.max(1.0)), src_view: dominant_direction(&src), tgt_view: dominant_direction(&tgt), src, tgt }
    }

    /// `global.rs`, `robust_impl`, `make_candidate`.
    fn candidate(&self, transform: Transform, voxel_mm: f32, reversed: bool) -> Candidate {
        let back = transform.inverse();
        let quality = evaluate_sampled(&self.src, &self.tgt, &self.tgt_index, self.source, self.target, &transform, self.quality);
        let reverse = evaluate_sampled(&self.tgt, &self.src, &self.src_index, self.target, self.source, &back, self.quality);
        let (fine, fine_grazing) = fine_match_both(&self.src, &self.tgt, &self.tgt_index, &transform, self.quality.gate_mm, self.tgt_view);
        let (reverse_fine, reverse_fine_grazing) = fine_match_both(&self.tgt, &self.src, &self.src_index, &back, self.quality.gate_mm, self.src_view);
        Candidate { alignment: Alignment { transform, quality }, reverse, voxel_mm, reversed, fine, reverse_fine, fine_grazing, reverse_fine_grazing, symmetry: None, outline: None, through_wall: None }
    }
}

/// Scores below this do not tell one placement from another.
const NO_SCORE: f32 = 0.002;

/// One fine tolerance for all `candidates`, then best first: not Poor before Poor, then by score
/// (`global.rs`, `robust_impl`, `settle`). Where the score says nothing (about 0 for all of them: what
/// is left of the table under one pass contradicts the other one), the one with the most surface that
/// matches in fine detail.
fn rank(candidates: &mut [Candidate]) {
    let tolerance = FineMatch::shared_tolerance(candidates.iter().map(|c| &c.fine));
    for c in candidates.iter_mut() {
        *c = c.at_tolerance(tolerance);
    }
    let score = |c: &Candidate| if c.score() < NO_SCORE { 0.0 } else { c.score() };
    let detail = |c: &Candidate| c.alignment.quality.contact() * c.fine.factor();
    candidates.sort_by(|a, b| (b.verdict() != Verdict::Poor).cmp(&(a.verdict() != Verdict::Poor)).then(score(b).total_cmp(&score(a))).then(detail(b).total_cmp(&detail(a))));
}

/// `items` with one of every pose (and direction) kept, the first (`global.rs`, `distinct_poses`).
fn distinct<T>(items: Vec<T>, key: impl Fn(&T) -> (bool, Transform), probe: &[Vec3], rotation_deg: f32, offset_mm: f32) -> Vec<T> {
    let mut kept: Vec<(bool, Transform)> = Vec::new();
    items
        .into_iter()
        .filter(|item| {
            let (reversed, pose) = key(item);
            let new = !kept.iter().any(|(r, k)| *r == reversed && Agreement::between(k, &pose, probe).within(rotation_deg, offset_mm));
            if new {
                kept.push((reversed, pose));
            }
            new
        })
        .collect()
}

/// Shifts along the pass's thinnest axis tried after a flip, mm: the middle of the box of a pass
/// that saw one face of a plate is up to a plate's thickness off the plate's middle.
const FLIP_SHIFTS_MM: [f32; 7] = [0.0, 2.0, -2.0, 4.0, -4.0, 8.0, -8.0];

/// The placements the fit starts from: the hand placement, and after a flip a few with the pivot
/// elsewhere.
fn starts(own: Option<&PassAxes>, target: &PassCloud, start: &Transform, before: Option<&Transform>) -> Vec<Transform> {
    let mut out = vec![*start];
    let Some(before) = before else { return out };
    let (Some(own), Some(other)) = (own, box_axes(&target.points)) else { return out };
    let shifted = |by: Vec3| Transform { translation: start.translation + by, ..*start };
    let thin = start.rotation * own.axes[2];
    out.extend(FLIP_SHIFTS_MM[1..].iter().map(|s| shifted(thin * *s)));
    // The same half turn (in the target frame: start after before) taken through the middle of the
    // target's box: its rotation and the box's middle say it all.
    let turn = (start.rotation * before.rotation.inverse()).normalize();
    out.push(rigid(start.rotation, turn * (before.translation - other.centre) + other.centre));
    // The two boxes on each other.
    out.push(shifted(other.centre - start.transform_point3(own.centre)));
    // A flip says which face is up, not how a plate lies in its plane: a search that folded one
    // face onto the other also turned it there. So also with the long sides of the two boxes parallel.
    let long = other.axes[0] - thin * other.axes[0].dot(thin);
    if let Some(long) = long.try_normalize().filter(|_| own.flat() && other.flat() && thin.dot(other.axes[2]).abs() > 0.9) {
        let at = start.rotation * own.axes[0];
        let long = if at.dot(long) < 0.0 { -long } else { long };
        let deg = at.cross(long).dot(thin).atan2(at.dot(long)).to_degrees();
        let lined_up = spun(start, own, deg);
        let onto = lined_up.translation + other.centre - lined_up.transform_point3(own.centre);
        out.extend(FLIP_SHIFTS_MM.iter().map(|s| Transform { translation: onto + thin * *s, ..lined_up }));
    }
    out
}

/// Fits `source` to `target` from the hand placement `start`. `before` is where the pass was before
/// a flip, `None` for Move / Turn.
///
/// Every start goes through the coarse ICP of [`crate::align_point_pairs`], then both through the
/// fine ICP (surfaces facing the same way) and through [`refine_shell`], which also lets a thin
/// part be held by its two faces. The results are ranked as `align_robust` ranks its own, and
/// those that left the hand placement ([`left_placement`]) are dropped.
pub fn fit_from(source: &PassCloud, target: &PassCloud, start: &Transform, before: Option<&Transform>, config: &HandFitConfig) -> Result<HandFit, AlignError> {
    if source.points.len() < 100 {
        return Err(AlignError::TooFewPoints("moving pass"));
    }
    if target.points.len() < 100 {
        return Err(AlignError::TooFewPoints("reference model"));
    }
    // Fitted and measured without the loose pieces beside the part.
    let part = |c: &PassCloud| PassCloud { points: main_piece(&c.points), views: c.views.clone(), support: c.support };
    let (source, target) = (&part(source), &part(target));
    let bench = Bench::new(source, target, config.measure_mm);
    let probe = crate::probe(&bench.src, 2000);
    // The coarse ICP of `pairs.rs`, `align_point_pairs`.
    let coarse_mm = 3.0f32.max(config.fine_mm);
    let src = downsample(&source.points, coarse_mm);
    let tgt = downsample(&target.points, coarse_mm);
    let plane = PlaneTarget::new(tgt.iter().map(|p| p.0).collect(), tgt.iter().map(|p| p.1).collect());
    // Also with narrow gates only: a wide one pulls a good start towards whatever else lies
    // around the part (clutter both passes kept).
    const GATES: [&[f32]; 2] = [&[24.0, 12.0, 6.0, 3.0], &[6.0, 3.0]];
    let own = box_axes(&source.points);
    let coarse: Vec<Transform> = starts(own.as_ref(), target, start, before)
        .into_par_iter()
        .flat_map(|s| GATES.into_par_iter().map(move |g| (s, g)))
        .map(|(s, gates)| {
            let r = align(&src, &plane, s, gates, 8);
            if r.inliers > 0 { r.pose } else { s }
        })
        .collect();
    // Starts that came to the same place are fitted once.
    let coarse = distinct(coarse, |t| (false, *t), &probe, 0.3, 0.3);
    // The fine fits need the points of their own grid only (the grid's own points stay put when
    // they are sampled again), and no views: they are scored on the bench.
    let (src, fine_mm) = downsample_to(&source.points, config.fine_mm, 60_000);
    let src = PassCloud { points: src, ..Default::default() };
    let tgt = PassCloud { points: downsample(&target.points, fine_mm), ..Default::default() };
    let shell = ShellConfig { sample_mm: fine_mm, ..ShellConfig::default() };
    let fitted: Vec<Transform> = coarse
        .par_iter()
        .flat_map(|&t| [false, true].into_par_iter().map(move |both_faces| (t, both_faces)))
        .map(|(t, both_faces)| if both_faces { refine_shell(&src, &tgt, t, &shell).alignment.transform } else { refine_fine(&src, &tgt, t, fine_mm).transform })
        .collect();
    // The hand placement ranks with the others for the shared tolerance only.
    let mut measured: Vec<Candidate> = fitted.par_iter().map(|t| bench.candidate(*t, fine_mm, false)).collect();
    rank(&mut measured);
    let measured = distinct(measured, |c| (false, c.alignment.transform), &probe, 1.5, 2.0);
    let mut hand = bench.candidate(*start, fine_mm, false);
    if let Some(c) = measured.first() {
        hand = hand.at_tolerance(c.fine.tolerance_mm);
    }
    let held: Vec<Candidate> = measured.into_iter().filter(|c| { let q = &c.alignment.quality; q.contact() >= config.min_contact && q.inliers + q.wall().map_or(0, |w| w.pairs) >= 100 }).collect();
    let left: Vec<Option<LeftBecause>> = held.iter().map(|c| left_placement(start, before, &c.alignment.transform, &probe, own.as_ref(), config.limits)).collect();
    let fitted = held.iter().zip(&left).find(|(_, l)| l.is_none()).map(|(c, _)| *c);
    let outcome = match (&fitted, left.first()) {
        (Some(_), _) => HandOutcome::Fitted,
        (None, Some(Some(why))) => HandOutcome::LeftPlacement(*why),
        _ => HandOutcome::NothingToHold,
    };
    let moved = fitted.map(|c| Agreement::between(start, &c.alignment.transform, &probe));
    Ok(HandFit { hand, fitted, moved, outcome, tried: held })
}

/// How `source` fits `target` exactly at `transform`, measured as [`fit_from`] measures: for a
/// placement that is taken as it is.
pub fn measure_placement(source: &PassCloud, target: &PassCloud, transform: &Transform, config: &HandFitConfig) -> Result<Candidate, AlignError> {
    if source.points.len() < 100 {
        return Err(AlignError::TooFewPoints("moving pass"));
    }
    if target.points.len() < 100 {
        return Err(AlignError::TooFewPoints("reference model"));
    }
    let part = |c: &PassCloud| PassCloud { points: main_piece(&c.points), views: c.views.clone(), support: c.support };
    let c = Bench::new(&part(source), &part(target), config.measure_mm).candidate(*transform, config.measure_mm, false);
    Ok(c.at_tolerance(FineMatch::shared_tolerance(std::iter::once(&c.fine))))
}

// ------------------------------------------------------------------ the two sides of a wall

/// The wall thickness the user typed, mm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WallThickness {
    About(f32),
    Between(f32, f32),
}

/// How far the wall may be from a single typed thickness, mm.
const TYPED_SLACK_MM: f32 = 0.8;
/// Two independent measures of one thickness agree within this, mm (`global.rs`, `robust_impl`).
const THICKNESS_AGREES_MM: f32 = 0.6;
/// A fitted thickness this close to the end of the typed range sits at the end, mm.
const AT_END_MM: f32 = 0.05;
/// Another placement scoring this share of the best one's makes it ambiguous
/// ([`crate::RobustConfig::ambiguity_ratio`]).
const RIVAL_RATIO: f32 = 0.7;

impl WallThickness {
    /// The thicknesses the search starts from and the range the fit may take, within
    /// [`WALL_MIN_MM`]..[`WALL_MAX_MM`]. There are always at least two starts, at least 0.4 mm apart
    /// ([`ThroughWall::solid`] asks for two that agree), so a narrow range is widened.
    pub fn search(self) -> (Vec<f32>, (f32, f32)) {
        let clamp = |t: f32| if t.is_finite() { t.clamp(WALL_MIN_MM, WALL_MAX_MM) } else { WALL_MIN_MM };
        let (lo, middle, hi) = match self {
            WallThickness::About(t) => (clamp(t - TYPED_SLACK_MM), clamp(t), clamp(t + TYPED_SLACK_MM)),
            WallThickness::Between(a, b) => (clamp(a.min(b)), clamp(0.5 * (a + b)), clamp(a.max(b))),
        };
        if hi - lo < TYPED_SLACK_MM - 1e-3 {
            let lo = (0.5 * (lo + hi) - 0.5 * TYPED_SLACK_MM).clamp(WALL_MIN_MM, WALL_MAX_MM - TYPED_SLACK_MM);
            let hi = lo + TYPED_SLACK_MM;
            return (vec![lo, 0.5 * (lo + hi), hi], (lo, hi));
        }
        let mut starts = vec![lo, middle, hi];
        starts.dedup_by(|a, b| (*a - *b).abs() < 1e-3);
        (starts, (lo, hi))
    }
}

/// Settings of [`align_two_sides`].
#[derive(Debug, Clone, Default)]
pub struct TwoSidesConfig {
    pub global: GlobalConfig,
    /// The limits of the automatic wall search that apply here too (its thicknesses, range and the
    /// rules that decide whether the automatic result is replaced are not used).
    pub wall: ThinWallConfig,
}

/// Why no placement through a wall is offered.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum TwoSidesError {
    #[error(transparent)]
    Align(#[from] AlignError),
    #[error("no placement puts them on the two sides of a wall {0:.1} to {1:.1} mm thick")]
    NoWall(f32, f32),
    #[error("the passes contradict each other in every placement through a wall {0:.1} to {1:.1} mm thick")]
    Poor(f32, f32),
}

/// The result of [`align_two_sides`].
#[derive(Debug, Clone)]
pub struct TwoSides {
    /// The placement; its `through_wall` is set.
    pub best: Candidate,
    /// The thickness the pose was fitted with, mm.
    pub fitted_mm: f32,
    /// The thickness that fits best from the same placement when all of 0.8 to 8 mm is allowed.
    pub free_mm: f32,
    /// The fitted thickness sits at the end of the typed range: the range cut it off.
    pub at_range_end: bool,
    /// Another placement through a wall scores nearly as well.
    pub ambiguity: Option<Ambiguity>,
}

impl TwoSides {
    pub fn wall(&self) -> ThroughWall {
        self.best.through_wall.expect("a two-sides result is placed through a wall")
    }

    /// The scans fit another thickness than the one typed: that thickness, mm.
    pub fn better_thickness(&self) -> Option<f32> {
        ((self.free_mm - self.fitted_mm).abs() > THICKNESS_AGREES_MM || self.at_range_end).then_some(self.free_mm)
    }

    /// The placement is a guess, whatever the fit looks like: little evidence for the wall, a
    /// fit that is not Good, or a typed thickness the scans do not confirm.
    pub fn weak(&self) -> bool {
        !self.wall().solid() || self.best.verdict() != Verdict::Good || self.better_thickness().is_some()
    }
}

/// Places `source` as the other side of a wall of `target`, about `thickness` thick: the wall search
/// of [`crate::align_walls`] with the user's thicknesses, without its rules for when to look for a
/// wall and when a wall beats the ordinary result (the user has decided both).
pub fn align_two_sides(source: &PassCloud, target: &PassCloud, thickness: WallThickness, config: &TwoSidesConfig) -> Result<TwoSides, TwoSidesError> {
    if source.points.len() < 100 {
        return Err(AlignError::TooFewPoints("moving pass").into());
    }
    if target.points.len() < 100 {
        return Err(AlignError::TooFewPoints("reference model").into());
    }
    let (thicknesses_mm, range) = thickness.search();
    let wall_config = ThinWallConfig { thicknesses_mm, range_mm: range, ..config.wall.clone() };
    let base = auto_voxel(&source.points, &target.points);
    let bench = Bench::new(source, target, config.global.fine_voxel_mm);
    let probe = crate::probe(&bench.src, 1000);
    // From here on as `global.rs`, `robust_impl`, does it.
    let poses = thin_wall::find_poses(source, target, base, &config.global, true, &wall_config);
    let as_wall = |mut c: Candidate, supporting: usize| -> Option<Candidate> {
        let (f, r) = (c.alignment.quality.wall()?, c.reverse.wall()?);
        if f.fraction.min(r.fraction) < wall_config.min_wall_fraction {
            return None;
        }
        c.through_wall = Some(ThroughWall { thickness_mm: f.thickness_mm(), spread_mm: f.iqr_mm, fraction: f.fraction, reverse_fraction: r.fraction, supporting, tried: wall_config.thicknesses_mm.len() });
        Some(c)
    };
    let supporters = |t: &Transform| thin_wall::supporters(t, &poses, &probe, &wall_config);
    let mut walls: Vec<Candidate> = poses.par_iter().filter_map(|w| as_wall(bench.candidate(w.transform, w.voxel_mm, w.reversed), supporters(&w.transform))).collect();
    let tolerance = FineMatch::shared_tolerance(walls.iter().map(|c| &c.fine));
    for c in walls.iter_mut() {
        *c = c.at_tolerance(tolerance);
    }
    walls.sort_by(|a, b| b.score().total_cmp(&a.score()));
    let walls = distinct(walls, |c| (c.reversed, c.alignment.transform), &probe, wall_config.agree_rotation_deg, wall_config.agree_offset_mm);
    let polish = |c: &Candidate| -> Option<(Candidate, f32)> {
        let again = |pose: Transform, from: &Candidate| as_wall(bench.candidate(pose, from.voxel_mm, from.reversed).at_tolerance(tolerance), 0).filter(|n| n.score() >= 0.98 * from.score());
        let thick = |c: &Candidate| c.through_wall.map_or(0.0, |w| w.thickness_mm);
        let mut best = *c;
        // The profile tries its start thickness whatever the range says.
        let (pose, fitted_mm, _) = thin_wall::profile_thickness(source, target, best.alignment.transform, thick(c).clamp(range.0, range.1), range);
        if let Some(next) = again(pose, &best) {
            best = next;
        }
        if let Some(next) = again(thin_wall::settle_slide(source, target, best.alignment.transform, 8.0), &best).filter(|n| (thick(n) - thick(&best)).abs() <= THICKNESS_AGREES_MM) {
            best = next;
        }
        if (thick(&best) - fitted_mm).abs() > THICKNESS_AGREES_MM {
            return None;
        }
        let supporting = supporters(&best.alignment.transform);
        best.through_wall = best.through_wall.map(|w| ThroughWall { supporting, ..w });
        Some((best, fitted_mm))
    };
    let mut polished: Vec<(Candidate, f32)> = walls.iter().take(wall_config.polish).filter_map(polish).collect();
    if polished.is_empty() {
        return Err(TwoSidesError::NoWall(range.0, range.1));
    }
    polished.sort_by(|a, b| b.0.score().total_cmp(&a.0.score()));
    let polished = distinct(polished, |c| (c.0.reversed, c.0.alignment.transform), &probe, 1.5, 2.0);
    let polished: Vec<(Candidate, f32)> = polished.into_iter().filter(|(c, _)| c.verdict() != Verdict::Poor).collect();
    let Some(&(best, fitted_mm)) = polished.first() else { return Err(TwoSidesError::Poor(range.0, range.1)) };
    // Results that slid along the same fold are one family, not rivals.
    let from_best = |c: &Candidate| Agreement::between(&best.alignment.transform, &c.alignment.transform, &probe);
    let ambiguity = polished
        .iter()
        .skip(1)
        .map(|(c, _)| (c, from_best(c), c.score() / best.score().max(1e-6)))
        .filter(|(_, a, ratio)| !a.within(6.0, 10.0) && *ratio >= RIVAL_RATIO)
        .max_by(|a, b| a.2.total_cmp(&b.2))
        .map(|(c, agreement, ratio)| Ambiguity { rival: *c, ratio, agreement });
    // Starts 0.8 mm apart agree almost by themselves, so they say little about the thickness. Let
    // it go over the whole range from here and see whether it stays.
    let (_, free_mm, _) = thin_wall::profile_thickness(source, target, best.alignment.transform, fitted_mm.clamp(WALL_MIN_MM, WALL_MAX_MM), (WALL_MIN_MM, WALL_MAX_MM));
    let at_range_end = fitted_mm <= range.0 + AT_END_MM || fitted_mm >= range.1 - AT_END_MM;
    Ok(TwoSides { best, fitted_mm, free_mm, at_range_end, ambiguity })
}
