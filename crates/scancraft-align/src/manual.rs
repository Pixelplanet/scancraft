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
use crate::global::{auto_voxel, refine_fine, rival_ratio, shared_grid, Ambiguity, Candidate, GlobalConfig};
use crate::quality::{dominant_direction, evaluate_sampled, fine_match, fine_match_both, own_noise, same_surface_limit, FaceDoubt, FineMatch, Quality, QualityConfig, Shell, FINE_MIN_PAIRS, WALL_MAX_MM, WALL_MIN_MM};
use crate::refine::{refine_shell, ShellConfig};
use crate::wall_thickness::{ThicknessEvidence, ThicknessRange, WallPair};
use crate::symmetry::{alternates, Symmetry};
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
/// The spacing is the distance to the nearest neighbour that this share of the points keeps: a
/// scan is denser in some places than in others, and the median breaks up the sparser ones.
const PIECE_SPACING_SHARE: f32 = 0.95;
/// A piece with at least this share of the largest one's cells counts as part of the object
/// wherever it lies (a part can be scanned in two halves).
const PIECE_SHARE: f32 = 0.5;
/// A small piece may stick out of the box this far, mm.
const PIECE_MARGIN_MM: f32 = 3.0;
/// A piece that comes this near to the pass's table (or below it) stands on it, mm.
const PIECE_ON_TABLE_MM: f32 = 3.0;

/// The distance from a point to its nearest neighbour, mm ([`PIECE_SPACING_SHARE`]).
fn spacing(points: &[Oriented]) -> f32 {
    let finite: Vec<Vec3> = points.iter().map(|p| p.0).filter(|p| p.is_finite()).collect();
    if finite.len() < 10 {
        return 0.0;
    }
    let sample: Vec<Vec3> = finite.iter().step_by((finite.len() / 1000).max(1)).copied().collect();
    let index = Index::new(finite);
    let mut d: Vec<f32> = sample.iter().filter_map(|p| index.nearest_n(*p, 2).last().map(|n| n.0.sqrt())).collect();
    d.sort_by(f32::total_cmp);
    d.get((d.len() as f32 * PIECE_SPACING_SHARE) as usize).copied().unwrap_or(0.0)
}

/// A pass without the things that stood on the table beside the part, and the share of its points
/// that leaves out. The object isolation can leave a fifth of a pass as such clutter (marker blocks,
/// a stray tool); it moved with neither the part nor its box, so it bends the box and pulls a fit
/// with little overlap away from the part.
///
/// Left out is a loose piece only when it **stands on the pass's table**. A piece that hangs in the
/// air belongs to the part, however loose it looks: the rim and the bosses of a shell seen from
/// inside are a fifth of a real scan and what stops it from sliding. Kept in any case are the
/// largest connected piece, every piece at least half as large, and the small ones that lie within
/// the box of those. A pass whose table is not known comes back unchanged.
fn without_clutter(pass: &PassCloud) -> (PassCloud, f32) {
    let whole = || (pass.clone(), 0.0);
    let Some(table) = pass.support else { return whole() };
    let points = &pass.points;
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
        return whole();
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
    let mut lowest = vec![f32::INFINITY; sizes.len()];
    for p in points {
        if let Some(l) = lowest.get_mut(of(p)) {
            *l = l.min(table.normal.dot(p.0) + table.d);
        }
    }
    for (k, lowest) in keep.iter_mut().zip(lowest) {
        *k |= lowest > PIECE_ON_TABLE_MM;
    }
    let part = taken(&keep);
    let left_out = 1.0 - part.len() as f32 / points.len().max(1) as f32;
    (PassCloud { points: part, views: pass.views.clone(), support: pass.support }, left_out)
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
/// Things that stood on the table beside the part (clutter the isolation left) do not count.
pub fn pass_axes(pass: &PassCloud) -> Option<PassAxes> {
    box_axes(&without_clutter(pass).0.points)
}

/// [`pass_axes`] of several placed passes as one model, in the frame they share.
pub fn model_axes(passes: &[PassCloud]) -> Option<PassAxes> {
    box_axes(&joined(passes).points)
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
    /// The thickness of the wall between the pass and the others, when the user measured it, mm: a fit
    /// that ends through a wall is held at it ([`ThinWallConfig::known_mm`]).
    pub known_mm: Option<f32>,
    /// The pass was turned over (a flip): a fit of a flipped pass may turn it about its other
    /// axes and take its starts from the old placement, while a typed pose is meant as typed.
    /// ([`HandFitConfig::moved`] and [`HandFitConfig::flipped`].)
    pub flip: bool,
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
        HandFitConfig { fine_mm: 1.0, measure_mm: 1.5, limits: HandLimits::MOVED, min_contact: 0.05, known_mm: None, flip: false }
    }

    pub fn flipped() -> Self {
        HandFitConfig { limits: HandLimits::FLIPPED, flip: true, ..HandFitConfig::moved() }
    }
}

/// Why a fit does not count as a fit of the hand placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeftBecause {
    /// It turned back towards where the pass was before the flip.
    SlidBack,
    /// It is too far from where the user put the pass.
    TooFar,
    /// It went somewhere else, and the scans match worse there than where the user put the pass.
    Worse,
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
    /// Another placement that fits almost as well as `fitted` (or better): the strongest of
    /// [`HandFit::rivals`].
    pub ambiguity: Option<Ambiguity>,
    /// Every placement that scores at least 70 % of `fitted`, best first: a quarter turn or one
    /// feature further along, and after a flip the half turns about the pass's other two axes (the
    /// user may have taken the wrong one) and the place the pass came from (it may have been right).
    pub rivals: Vec<Rival>,
    /// Share of the moving pass's points left out as things that stood on the table beside the part.
    pub left_out: f32,
    /// Every fit that found enough surface, best first, whether or not it stayed near the hand
    /// placement (a diagnostic; [`HandFit::unlimited`]).
    pub tried: Vec<Candidate>,
}

/// A placement that fits almost as well as the one shown.
#[derive(Debug, Clone, Copy)]
pub struct Rival {
    pub found: Ambiguity,
    /// It is where the pass was before the flip, or before a half turn typed in Move / Turn.
    pub before: bool,
}

impl HandFit {
    /// The strongest rival is the place the pass came from.
    pub fn rival_is_before(&self) -> bool {
        self.rivals.first().is_some_and(|r| r.before)
    }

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
    /// Two scans of one surface scatter no more than this about each other ([`same_surface_limit`]).
    same_surface_mm: f32,
    /// The user turned the pass over: which face lies on which is the question.
    turned_over: bool,
}

impl<'a> Bench<'a> {
    fn new(source: &'a PassCloud, target: &'a PassCloud, grid_mm: f32, turned_over: bool) -> Self {
        let (src, tgt, grid) = shared_grid(&source.points, &target.points, grid_mm, 60_000);
        let index = |p: &[Oriented]| Index::new(p.iter().map(|p| p.0).collect());
        let (src_index, tgt_index) = (index(&src), index(&tgt));
        let same_surface_mm = same_surface_limit(own_noise(&src, &src_index, grid), own_noise(&tgt, &tgt_index, grid));
        Bench { source, target, src_index, tgt_index, quality: QualityConfig::for_sample(grid.max(1.0)), src_view: dominant_direction(&src), tgt_view: dominant_direction(&tgt), src, tgt, same_surface_mm, turned_over }
    }

    /// Whether the overlap shows that both scans measured the same surface.
    ///
    /// A pass held through a wall touches the other scan only along the rim, where scans are at their
    /// worst: that scatter says nothing about the hold. After a flip it is in doubt all the same: the two
    /// faces of a wall fit each other in more than one of the half turns, and a rim does not say which.
    fn faces(&self, quality: &Quality, fine: &FineMatch, reverse: &FineMatch) -> Option<FaceDoubt> {
        let few = |f: &FineMatch| f.pairs < FINE_MIN_PAIRS;
        let through_wall = quality.wall().is_some_and(|w| w.pairs > fine.pairs);
        if through_wall && !self.turned_over {
            return None;
        }
        let scatter = [fine, reverse].into_iter().filter(|f| !few(f)).map(|f| f.noise_mm).fold(0.0, f32::max);
        if scatter > self.same_surface_mm {
            return Some(FaceDoubt::Differ(scatter));
        }
        (self.turned_over && (through_wall || few(fine) || few(reverse))).then_some(FaceDoubt::TooLittle)
    }

    /// `global.rs`, `robust_impl`, `make_candidate`.
    fn candidate(&self, transform: Transform, voxel_mm: f32, reversed: bool) -> Candidate {
        let back = transform.inverse();
        let mut quality = evaluate_sampled(&self.src, &self.tgt, &self.tgt_index, self.source, self.target, &transform, self.quality);
        let reverse = evaluate_sampled(&self.tgt, &self.src, &self.src_index, self.target, self.source, &back, self.quality);
        let (fine, fine_grazing) = fine_match_both(&self.src, &self.tgt, &self.tgt_index, &transform, self.quality.gate_mm, self.tgt_view);
        let (reverse_fine, reverse_fine_grazing) = fine_match_both(&self.tgt, &self.src, &self.src_index, &back, self.quality.gate_mm, self.src_view);
        quality.faces = self.faces(&quality, &fine, &reverse_fine);
        Candidate { alignment: Alignment { transform, quality }, reverse, voxel_mm, reversed, fine, reverse_fine, fine_grazing, reverse_fine_grazing, symmetry: None, outline: None, through_wall: None }
    }

    /// The fit `c` when a wall holds it, else `None`: what the scans say of the thickness, and the pass
    /// held at it, or at `known_mm`. No search ran, so the place is the user's word (`tried` 0). Where the
    /// pass does not stay on the wall at that thickness, the fit stays as it was, its thickness unread.
    fn on_the_wall(&self, c: &Candidate, known_mm: Option<f32>) -> Option<Candidate> {
        let near = held_by_wall(&c.alignment.quality, &c.fine)?;
        let limits = (WALL_MIN_MM, WALL_MAX_MM);
        let known = ThinWallConfig { known_mm, ..ThinWallConfig::default() }.known();
        let pair = WallPair::new(self.source, self.target);
        let wall = |c: &Candidate, read: Option<ThicknessRange>, given_mm: Option<f32>| -> Option<Candidate> {
            let (f, r) = (c.alignment.quality.wall()?, c.reverse.wall());
            Some(Candidate { through_wall: Some(ThroughWall { thickness_mm: f.thickness_mm(), spread_mm: f.iqr_mm, fraction: f.fraction, reverse_fraction: r.map_or(0.0, |r| r.fraction), supporting: 0, tried: 0, range_mm: read.map(|r| (r.low_mm, r.high_mm)), given_mm, between_mm: None, sideways_mm: pair.sideways(&c.alignment.transform, f.thickness_mm()) }), ..*c })
        };
        let (pose, held_mm, range) = thin_wall::settle_here(&pair, c.alignment.transform, near.thickness_mm(), |evidence| {
            let range = evidence.map_or(ThicknessRange::unknown(limits), |e| e.within(limits));
            (known.unwrap_or(range.value_mm), range)
        });
        let next = self.candidate(pose, c.voxel_mm, c.reversed).at_tolerance(c.fine.tolerance_mm);
        let there = held_by_wall(&next.alignment.quality, &next.fine).is_some_and(|w| (w.thickness_mm() - held_mm).abs() <= THICKNESS_AGREES_MM);
        if there { wall(&next, Some(range), known) } else { wall(c, None, None) }
    }
}

/// The wall that alone holds a placement: more of the pass has the other face of a wall behind it than lies
/// on surface that faces the same way, and that surface by itself would be no placement. Where it is one it
/// also says how thick the wall is, better than the faces do.
fn held_by_wall(quality: &Quality, fine: &FineMatch) -> Option<Shell> {
    let ordinary = Quality { shell: None, ..*quality };
    quality.wall().filter(|w| w.pairs > fine.pairs && ordinary.verdict() == Verdict::Poor)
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

/// Starts fitted for each of the two axes the user did not take, the best after the coarse fit.
const OTHER_AXIS_FITS: usize = 3;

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

/// The passes a placement is fitted against, as one model, each without its clutter (which only the
/// pass's own table tells from the part: judged on the joined model, a small placed pass that does not
/// touch the others would go as clutter). It keeps a table only when it is a single pass.
fn joined(targets: &[PassCloud]) -> PassCloud {
    let mut model = PassCloud::default();
    for t in targets {
        let (part, _) = without_clutter(t);
        model.points.extend(part.points);
        model.views.extend(part.views);
        model.support = if targets.len() == 1 { part.support } else { None };
    }
    model
}

/// Two results closer than this are one placement.
const SAME_DEG: f32 = 1.5;
const SAME_MM: f32 = 2.0;

/// How far from the hand placement [`places_near`] looks, mm.
const NEAR_MM: i32 = 10;
/// How many of the places it finds are fitted.
const NEAR_PLACES: usize = 6;
/// Two surfaces this far apart disagree there, mm.
const NEAR_TOLERANCE_MM: f32 = 0.3;

/// The places within [`NEAR_MM`] of the hand placement where the detail of both passes agrees, for
/// a pass that a fit has already turned right (`fitted`) but may have slid along a row of holes or
/// ribs: the fitted pose with the pass's `centre` put back at `at` along the main surface, moved
/// over a grid of 1 mm there, scored by how much of the pass lies on the other one and how
/// little of that disagrees. The local maxima, best first.
fn places_near(src: &[Oriented], tgt: &[Oriented], fitted: &Transform, at: Vec3, centre: Vec3) -> Vec<Transform> {
    let Some(n) = dominant_direction(tgt) else { return Vec::new() };
    let src: Vec<Oriented> = src.iter().step_by((src.len() / 4000).max(1)).copied().collect();
    let index = Index::new(tgt.iter().map(|p| p.0).collect());
    let back = at - fitted.transform_point3(centre);
    let back = back - n * back.dot(n);
    let (e1, e2) = n.any_orthonormal_pair();
    let side = 2 * NEAR_MM + 1;
    let pose = |k: i32| {
        let (i, j) = (k % side - NEAR_MM, k / side - NEAR_MM);
        Transform { translation: fitted.translation + back + e1 * i as f32 + e2 * j as f32, ..*fitted }
    };
    let scores: Vec<f32> = (0..side * side)
        .into_par_iter()
        .map(|k| {
            let m = fine_match(&src, tgt, &index, &pose(k), 1.5).at(NEAR_TOLERANCE_MM);
            if m.pairs < 100 { 0.0 } else { m.pairs as f32 / src.len() as f32 * m.factor() }
        })
        .collect();
    let score = |i: i32, j: i32| if (0..side).contains(&i) && (0..side).contains(&j) { scores[(j * side + i) as usize] } else { 0.0 };
    let mut peaks: Vec<(f32, i32)> = (0..side * side)
        .filter(|k| {
            let (i, j, s) = (k % side, k / side, scores[*k as usize]);
            s > 0.0 && (-1..=1).all(|a| (-1..=1).all(|b| score(i + a, j + b) <= s))
        })
        .map(|k| (scores[k as usize], k))
        .collect();
    peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
    peaks.into_iter().take(NEAR_PLACES).map(|(_, k)| pose(k)).collect()
}

/// Fits `source` to the placed passes `targets` (all in the target frame) from the hand placement
/// `start`. `before` is where the pass was before it was turned over or half turned by numbers;
/// `config.flip` says which (only a flip gets a flip's starts and the half turns about the pass's
/// other axes).
///
/// Every start goes through the coarse ICP of [`crate::align_point_pairs`], then both through the
/// fine ICP (surfaces facing the same way) and through [`refine_shell`], which also lets a thin
/// part be held by its two faces; the hand placement also goes there directly, because on repeating
/// holes the coarse ICP jumps along them even from the right place. The best result is then tried
/// slid along its main surface (and after a flip in quarter turns), which finds the places one
/// feature further along. The results are ranked as `align_robust` ranks its own. Those that left the
/// hand placement ([`left_placement`]) are dropped, and so are those that went elsewhere and
/// match worse there than the hand placement itself does.
pub fn fit_from(source: &PassCloud, targets: &[PassCloud], start: &Transform, before: Option<&Transform>, config: &HandFitConfig) -> Result<HandFit, AlignError> {
    let ((source, left_out), target) = (without_clutter(source), joined(targets));
    let (source, target) = (&source, &target);
    if source.points.len() < 100 {
        return Err(AlignError::TooFewPoints("moving pass"));
    }
    if target.points.len() < 100 {
        return Err(AlignError::TooFewPoints("reference model"));
    }
    let bench = Bench::new(source, target, config.measure_mm, before.is_some());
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
    let coarse = |starts: Vec<Transform>, gates: &'static [&'static [f32]]| -> Vec<Transform> {
        starts
            .into_par_iter()
            .flat_map(|s| gates.into_par_iter().map(move |g| (s, g)))
            .map(|(s, gates)| {
                let r = align(&src, &plane, s, gates, 8);
                if r.inliers > 0 { r.pose } else { s }
            })
            .collect()
    };
    // The fine fits need the points of their own grid only (the grid's own points stay put when
    // they are sampled again), and no views: they are scored on the bench.
    let (fine_src, fine_mm) = downsample_to(&source.points, config.fine_mm, 60_000);
    let fine_src = PassCloud { points: fine_src, ..Default::default() };
    let fine_tgt = PassCloud { points: downsample(&target.points, fine_mm), ..Default::default() };
    let shell = ShellConfig { sample_mm: fine_mm, ..ShellConfig::default() };
    let fine = |poses: &[Transform]| -> Vec<Candidate> {
        poses
            .par_iter()
            .flat_map(|&t| [false, true].into_par_iter().map(move |both_faces| (t, both_faces)))
            .map(|(t, both_faces)| if both_faces { refine_shell(&fine_src, &fine_tgt, t, &shell).alignment.transform } else { refine_fine(&fine_src, &fine_tgt, t, fine_mm).transform })
            .map(|t| bench.candidate(t, fine_mm, false))
            .collect()
    };
    let enough = |c: &Candidate| { let q = &c.alignment.quality; q.contact() >= config.min_contact && q.inliers + q.wall().map_or(0, |w| w.pairs) >= 100 };
    let settle = |mut measured: Vec<Candidate>| -> Vec<Candidate> {
        rank(&mut measured);
        distinct(measured, |c| (false, c.alignment.transform), &probe, SAME_DEG, SAME_MM).into_iter().filter(enough).collect()
    };
    let from_start = |c: &Candidate| Agreement::between(start, &c.alignment.transform, &probe);
    let hand = bench.candidate(*start, fine_mm, false);
    // Why a result does not count.
    let left = |c: &Candidate, hand: &Candidate| -> Option<LeftBecause> {
        left_placement(start, before, &c.alignment.transform, &probe, own.as_ref(), config.limits)
            .or_else(|| (hand.score() >= NO_SCORE && hand.score() > c.score() && !from_start(c).within(SAME_DEG, SAME_MM)).then_some(LeftBecause::Worse))
    };
    // The first that counts, unless one nearer to the hand placement scores better: the ranking puts
    // a Poor fit last whatever its score, and on a plate full of holes the right one is Poor (the
    // walls of the holes face each other), one row of holes further along it is not.
    let choose = |held: &[Candidate], hand: &Candidate| -> Option<Candidate> {
        // One that scores nothing counts only while nothing else scores either: with the right place
        // out of reach, whatever lies within the limits is no fit.
        let scored = held.iter().any(|c| c.score() >= NO_SCORE);
        let mut counting = held.iter().filter(|c| (c.score() >= NO_SCORE || !scored) && left(c, hand).is_none());
        let first = *counting.next()?;
        let far = from_start(&first).offset_mm;
        Some(counting.filter(|c| c.score() > first.score().max(NO_SCORE) && from_start(c).offset_mm < far).max_by(|a, b| a.score().total_cmp(&b.score())).copied().unwrap_or(first))
    };
    let at = |held: &[Candidate]| held.first().map_or(hand, |c| hand.at_tolerance(c.fine.tolerance_mm));
    // The extra starts a flip brings (the old placement, the boxes on each other) are for a flip
    // only: a pose typed into Move / Turn is meant as typed.
    let start_before = if config.flip { before } else { None };
    // Starts that came to the same place are fitted once.
    let from = std::iter::once(*start).chain(coarse(starts(own.as_ref(), target, start, start_before), &GATES)).collect();
    let mut held = settle(fine(&distinct(from, |t| (false, *t), &probe, 0.3, 0.3)));
    // The places the best result could be mistaken for.
    if let Some(best) = choose(&held, &at(&held)) {
        let turned = before.is_some();
        let mut proposals: Vec<Transform> = alternates(&bench.src, &bench.tgt, &bench.tgt_index, &best.alignment.transform, bench.quality.gate_mm)
            .into_iter()
            .filter(|(_, what)| match what {
                Symmetry::Slide => true,
                Symmetry::Spin { .. } | Symmetry::SpinSlide { .. } => turned,
                _ => false,
            })
            .map(|(t, _)| t)
            .collect();
        proposals = coarse(proposals, &GATES[1..]);
        // The slide check runs for every fit that is not a flip (a typed half turn must not lose
        // the check for sliding along rows of holes); after a flip the quarter-turn proposals
        // take its place.
        if let Some(own) = own.as_ref().filter(|_| !config.flip) {
            proposals.extend(places_near(&fine_src.points, &fine_tgt.points, &best.alignment.transform, start.transform_point3(own.centre), own.centre));
        }
        let more = distinct(proposals, |t| (false, *t), &probe, SAME_DEG, SAME_MM);
        let more: Vec<Transform> = more.into_iter().filter(|t| held.iter().all(|c| !Agreement::between(&c.alignment.transform, t, &probe).within(SAME_DEG, SAME_MM))).collect();
        held.extend(fine(&more));
        held = settle(held);
    }
    let hand = at(&held);
    let why: Vec<Option<LeftBecause>> = held.iter().map(|c| left(c, &hand)).collect();
    let fitted = choose(&held, &hand);
    let outcome = match (&fitted, why.first()) {
        (Some(_), _) => HandOutcome::Fitted,
        (None, Some(Some(why))) => HandOutcome::LeftPlacement(*why),
        _ => HandOutcome::NothingToHold,
    };
    // Through a wall the surfaces hold the thickness no better than in the search for one: read, and held.
    let shown = fitted.map(|c| bench.on_the_wall(&c, config.known_mm).unwrap_or(c));
    let moved = shown.map(|c| from_start(&c));
    // The user may have flipped about the wrong axis: the half turns about the other two are rivals
    // too (a flip only; a typed pose is meant as typed).
    let other_axes: Vec<Candidate> = match (&fitted, before.filter(|_| config.flip), &own) {
        (Some(_), Some(before), Some(own)) => own
            .axes
            .iter()
            .map(|axis| half_turn(before, *axis, own.centre))
            .filter(|t| Agreement::between(start, t, &probe).rotation_deg > 90.0)
            .flat_map(|t| {
                let from = std::iter::once(t).chain(coarse(starts(Some(own), target, &t, Some(before)), &GATES)).collect();
                let near = |c: &Candidate| left_placement(&t, Some(before), &c.alignment.transform, &probe, Some(own), config.limits).is_none();
                let mut from: Vec<Candidate> = distinct(from, |p| (false, *p), &probe, SAME_DEG, SAME_MM).par_iter().map(|p| bench.candidate(*p, fine_mm, false)).filter(near).collect();
                rank(&mut from);
                let from: Vec<Transform> = from.iter().take(OTHER_AXIS_FITS).map(|c| c.alignment.transform).collect();
                fine(&from).into_iter().filter(|c| enough(c) && near(c)).collect::<Vec<_>>()
            })
            .collect(),
        _ => Vec::new(),
    };
    // And so is the place the pass came from, as it stood and fitted there: it may have been right, and
    // the flip a mistake.
    let came_from: Vec<Candidate> = match (&fitted, before) {
        (Some(_), Some(before)) => std::iter::once(bench.candidate(*before, fine_mm, false)).chain(fine(std::slice::from_ref(before))).filter(enough).collect(),
        _ => Vec::new(),
    };
    let mut rivals: Vec<Rival> = fitted.map_or_else(Vec::new, |best| {
        held.iter()
            .zip(&why)
            // After a flip a quarter turn further is a rival though it is too far to be the fit.
            .filter(|(c, why)| why.is_none() || (before.is_some() && **why == Some(LeftBecause::TooFar) && same_side_up(&best, c, own.as_ref())))
            .map(|(c, _)| (*c, rival_ratio(&best, c)))
            .chain(other_axes.iter().chain(&came_from).map(|c| {
                let tolerance = FineMatch::shared_tolerance([&best.fine, &c.fine].into_iter());
                let c = c.at_tolerance(tolerance);
                (c, rival_ratio(&best.at_tolerance(tolerance), &c))
            }))
            .filter(|(c, _)| c.verdict() != Verdict::Poor)
            .map(|(c, ratio)| (c, ratio, Agreement::between(&best.alignment.transform, &c.alignment.transform, &probe)))
            .filter(|(_, ratio, a)| *ratio >= RIVAL_RATIO && !a.within(RIVAL_DEG, RIVAL_MM))
            .map(|(c, ratio, agreement)| Rival {
                found: Ambiguity { rival: c, ratio, agreement },
                before: before.is_some_and(|b| Agreement::between(b, &c.alignment.transform, &probe).within(HandLimits::MOVED.turn_deg, HandLimits::MOVED.move_mm)),
            })
            .collect()
    });
    rivals.sort_by(|a, b| b.found.ratio.total_cmp(&a.found.ratio));
    // Several starts end at one place: it counts once.
    let mut kept: Vec<Rival> = Vec::new();
    for r in rivals {
        let same = |k: &Rival| Agreement::between(&k.found.rival.alignment.transform, &r.found.rival.alignment.transform, &probe).within(SAME_DEG, SAME_MM);
        if !kept.iter().any(same) {
            kept.push(r);
        }
    }
    let rivals = kept;
    Ok(HandFit { hand, fitted: shown, moved, outcome, ambiguity: rivals.first().map(|r| r.found), rivals, left_out, tried: held })
}

/// Both placements have the same end of the pass's thinnest axis up.
fn same_side_up(a: &Candidate, b: &Candidate, own: Option<&PassAxes>) -> bool {
    own.is_none_or(|own| (a.alignment.transform.rotation * own.axes[2]).dot(b.alignment.transform.rotation * own.axes[2]) > 0.7)
}

/// How `source` fits `targets` exactly at `transform`, measured as [`fit_from`] measures: for a
/// placement that is taken as it is.
pub fn measure_placement(source: &PassCloud, targets: &[PassCloud], transform: &Transform, config: &HandFitConfig) -> Result<Candidate, AlignError> {
    let (source, target) = (without_clutter(source).0, joined(targets));
    if source.points.len() < 100 {
        return Err(AlignError::TooFewPoints("moving pass"));
    }
    if target.points.len() < 100 {
        return Err(AlignError::TooFewPoints("reference model"));
    }
    Ok(measure_pair(&source, &target, transform, config.measure_mm))
}

/// A placement the user made (from point pairs, say) that a wall holds: what the scans say of its
/// thickness, and the pass held at that or at the one the user measured (`known_mm`), as [`fit_from`] does
/// it. `None` when ordinary overlap holds the pass, also if more of it lies on the other side of a wall.
pub fn settle_on_wall(source: &PassCloud, target: &PassCloud, transform: &Transform, known_mm: Option<f32>) -> Option<Candidate> {
    let config = HandFitConfig::moved();
    if source.points.len() < 100 || target.points.len() < 100 {
        return None;
    }
    let bench = Bench::new(source, target, config.measure_mm, false);
    let c = bench.candidate(*transform, config.measure_mm, false);
    bench.on_the_wall(&c.at_tolerance(FineMatch::shared_tolerance(std::iter::once(&c.fine))), known_mm)
}

/// How `source` fits `target` at `transform`, on a grid of `measure_mm`, both as they are.
pub(crate) fn measure_pair(source: &PassCloud, target: &PassCloud, transform: &Transform, measure_mm: f32) -> Candidate {
    let c = Bench::new(source, target, measure_mm, false).candidate(*transform, measure_mm, false);
    c.at_tolerance(FineMatch::shared_tolerance(std::iter::once(&c.fine)))
}

/// [`Quality::faces`] of `source` at `transform`, for a placement whose fit had that doubt and that has
/// been moved since (Refine All): `None` when the scans show there that they measured the same surface.
/// As strict as after a flip.
pub fn faces_at(source: &PassCloud, targets: &[PassCloud], transform: &Transform) -> Option<FaceDoubt> {
    let config = HandFitConfig::moved();
    let (source, target) = (without_clutter(source).0, joined(targets));
    if source.points.len() < FINE_MIN_PAIRS || target.points.len() < FINE_MIN_PAIRS {
        return Some(FaceDoubt::TooLittle);
    }
    Bench::new(&source, &target, config.measure_mm, true).candidate(*transform, config.measure_mm, false).alignment.quality.faces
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
/// Results of a hand fit closer than this are no rivals ([`crate::RobustConfig::max_rotation_deg`]
/// and `max_offset_mm`).
const RIVAL_DEG: f32 = 3.0;
const RIVAL_MM: f32 = 5.0;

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
    /// The thickness the scans speak for by themselves, all of 0.8 to 8 mm allowed.
    pub free_mm: f32,
    /// The fitted thickness is not a likely one by what the scans say ([`ThicknessRange::likely`]).
    pub refused: bool,
    /// The fitted thickness sits at the end of the typed range: the range cut it off.
    pub at_range_end: bool,
    /// Another placement through a wall scores nearly as well.
    pub ambiguity: Option<Ambiguity>,
}

impl TwoSides {
    pub fn wall(&self) -> ThroughWall {
        self.best.through_wall.expect("a two-sides result is placed through a wall")
    }

    /// The scans do not speak for the thickness typed: the one they speak for, mm.
    pub fn better_thickness(&self) -> Option<f32> {
        (self.refused || self.at_range_end).then_some(self.free_mm)
    }

    /// The placement is a guess, whatever the fit looks like: little evidence for the wall, a
    /// fit that is not Good, or a typed thickness the scans do not confirm (or say nothing about).
    pub fn weak(&self) -> bool {
        !self.wall().solid() || self.wall().range_mm.is_none() || self.best.verdict() != Verdict::Good || self.better_thickness().is_some()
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
    let bench = Bench::new(source, target, config.global.fine_voxel_mm, false);
    let probe = crate::probe(&bench.src, 1000);
    let between_mm = match thickness {
        WallThickness::Between(a, b) => Some((a.min(b), a.max(b))),
        WallThickness::About(_) => None,
    };
    // From here on as `global.rs`, `robust_impl`, does it.
    let poses = thin_wall::find_poses(source, target, base, &config.global, true, &wall_config);
    let as_wall = |mut c: Candidate, supporting: usize, range_mm: Option<(f32, f32)>, given_mm: Option<f32>, sideways_mm: Option<f32>| -> Option<Candidate> {
        let (f, r) = (c.alignment.quality.wall()?, c.reverse.wall()?);
        if f.fraction.min(r.fraction) < wall_config.min_wall_fraction {
            return None;
        }
        c.through_wall = Some(ThroughWall { thickness_mm: f.thickness_mm(), spread_mm: f.iqr_mm, fraction: f.fraction, reverse_fraction: r.fraction, supporting, tried: wall_config.thicknesses_mm.len(), range_mm, given_mm, between_mm, sideways_mm });
        Some(c)
    };
    let supporters = |t: &Transform| thin_wall::supporters(t, &poses, &probe, &wall_config);
    let mut walls: Vec<Candidate> = poses.par_iter().filter_map(|w| as_wall(bench.candidate(w.transform, w.voxel_mm, w.reversed), supporters(&w.transform), None, None, None)).collect();
    let tolerance = FineMatch::shared_tolerance(walls.iter().map(|c| &c.fine));
    for c in walls.iter_mut() {
        *c = c.at_tolerance(tolerance);
    }
    walls.sort_by(|a, b| b.score().total_cmp(&a.score()));
    let walls = distinct(walls, |c| (c.reversed, c.alignment.transform), &probe, wall_config.agree_rotation_deg, wall_config.agree_offset_mm);
    let pair = WallPair::new(source, target);
    let polish = |c: &Candidate| -> Option<(Candidate, Fitted)> {
        let near_mm = c.through_wall.map_or(0.0, |w| w.thickness_mm).clamp(range.0, range.1);
        let (pose, held_mm, fitted) = thin_wall::settle(&pair, c.alignment.transform, near_mm, |evidence| Fitted::new(evidence, thickness, range));
        let next = as_wall(bench.candidate(pose, c.voxel_mm, c.reversed).at_tolerance(tolerance), supporters(&pose), fitted.read.then_some((fitted.range.low_mm, fitted.range.high_mm)), fitted.given_mm, pair.sideways(&pose, held_mm))?;
        let apart = (next.through_wall.map_or(0.0, |w| w.thickness_mm) - held_mm).abs();
        (apart <= THICKNESS_AGREES_MM).then_some((next, fitted))
    };
    let mut polished: Vec<(Candidate, Fitted)> = walls.iter().take(wall_config.polish).filter_map(polish).collect();
    if polished.is_empty() {
        return Err(TwoSidesError::NoWall(range.0, range.1));
    }
    polished.sort_by(|a, b| b.0.score().total_cmp(&a.0.score()));
    let polished = distinct(polished, |c| (c.0.reversed, c.0.alignment.transform), &probe, 1.5, 2.0);
    let polished: Vec<(Candidate, Fitted)> = polished.into_iter().filter(|(c, _)| c.verdict() != Verdict::Poor).collect();
    let Some(&(best, fitted)) = polished.first() else { return Err(TwoSidesError::Poor(range.0, range.1)) };
    // Results that slid along the same fold are one family, not rivals.
    let from_best = |c: &Candidate| Agreement::between(&best.alignment.transform, &c.alignment.transform, &probe);
    let ambiguity = polished
        .iter()
        .skip(1)
        .map(|(c, _)| (c, from_best(c), c.score() / best.score().max(1e-6)))
        .filter(|(_, a, ratio)| !a.within(6.0, 10.0) && *ratio >= RIVAL_RATIO)
        .max_by(|a, b| a.2.total_cmp(&b.2))
        .map(|(c, agreement, ratio)| Ambiguity { rival: *c, ratio, agreement });
    Ok(TwoSides { best, fitted_mm: fitted.held_mm, free_mm: fitted.free.value_mm, refused: fitted.read && !fitted.free.likely(fitted.held_mm), at_range_end: fitted.at_range_end, ambiguity })
}

/// The thickness of a Two Sides placement: what the user typed and what the scans say, together.
#[derive(Debug, Clone, Copy)]
struct Fitted {
    held_mm: f32,
    /// The scans say anything about the thickness at all.
    read: bool,
    /// What the scans say by themselves, all of [`WALL_MIN_MM`]..[`WALL_MAX_MM`] allowed.
    free: ThicknessRange,
    /// What is possible by both.
    range: ThicknessRange,
    /// The typed thickness was held because the scans leave it open.
    given_mm: Option<f32>,
    at_range_end: bool,
}

impl Fitted {
    /// "About t" is held at `t`, unless the scans know better: then it is their thickness, if it is
    /// about `t`. "Between a and b" is the best thickness in there.
    fn new(evidence: Option<&ThicknessEvidence>, typed: WallThickness, limits_mm: (f32, f32)) -> (f32, Fitted) {
        const ALL: (f32, f32) = (WALL_MIN_MM, WALL_MAX_MM);
        let within = |limits: (f32, f32)| evidence.map_or(ThicknessRange::unknown(limits), |e| e.within(limits));
        let free = within(ALL);
        let (held_mm, range, given_mm) = match typed {
            WallThickness::About(_) if free.decided() && (limits_mm.0..=limits_mm.1).contains(&free.value_mm) => (free.value_mm, free, None),
            WallThickness::About(t) => {
                let t = if t.is_finite() { t.clamp(ALL.0, ALL.1) } else { ALL.0 };
                (t, free, Some(t))
            }
            WallThickness::Between(..) => {
                let range = within(limits_mm);
                (range.value_mm, range, None)
            }
        };
        let at_range_end = given_mm.is_none() && (held_mm <= limits_mm.0 + AT_END_MM || held_mm >= limits_mm.1 - AT_END_MM);
        (held_mm, Fitted { held_mm, read: evidence.is_some(), free, range, given_mm, at_range_end })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Quality;

    /// Each of the two rules by itself: the scans do not allow the thickness, and the fit sits at the end
    /// of the range.
    #[test]
    fn a_thickness_the_scans_do_not_confirm_is_told() {
        let sides = |fitted_mm: f32, free_mm: f32, refused: bool, at_range_end: bool| {
            let q = Quality { overlap: 0.0, inliers: 0, visibility_conflict: 0.0, shell: Some(crate::quality::Shell { pairs: 5000, fraction: 0.9, offset_mm: -fitted_mm, iqr_mm: 0.1, piercing: 0.0 }), ..Quality::NONE };
            let wall = ThroughWall { thickness_mm: fitted_mm, spread_mm: 0.1, fraction: 0.9, reverse_fraction: 0.9, supporting: 3, tried: 3, range_mm: Some((free_mm - 0.4, free_mm + 0.4)), given_mm: Some(fitted_mm), between_mm: None, sideways_mm: None };
            let best = Candidate { alignment: Alignment { transform: Transform::default(), quality: q }, reverse: q, voxel_mm: 1.0, reversed: false, fine: FineMatch::NONE, reverse_fine: FineMatch::NONE, fine_grazing: FineMatch::NONE, reverse_fine_grazing: FineMatch::NONE, symmetry: None, outline: None, through_wall: Some(wall) };
            TwoSides { best, fitted_mm, free_mm, refused, at_range_end, ambiguity: None }
        };
        let right = sides(3.0, 3.2, false, false);
        assert!(right.better_thickness().is_none() && !right.weak(), "premise: solid and Good");
        // In the middle of a wide range, but the scans allow only another thickness.
        let free = sides(3.0, 3.8, true, false);
        assert_eq!(free.better_thickness(), Some(3.8));
        assert!(free.weak());
        // Cut off by the range, though the scans' own value lies near it.
        let end = sides(3.0, 3.1, false, true);
        assert_eq!(end.better_thickness(), Some(3.1));
        assert!(end.weak());
        // Nothing could be read: a guess, and no other thickness is named.
        let mut unread = right;
        unread.best.through_wall = Some(ThroughWall { range_mm: None, ..unread.wall() });
        assert!(unread.better_thickness().is_none() && unread.weak());
    }

    fn evidence(fitted_mm: f32, reach: f32) -> ThicknessEvidence {
        ThicknessEvidence::from_parts(fitted_mm, reach, 0.04)
    }

    /// What is typed is held where the scans leave the thickness open; where they decide it, their own
    /// number is used, if it is about what was typed.
    #[test]
    fn a_typed_thickness_is_held_unless_the_scans_know_better() {
        let about = |t: f32, e: &ThicknessEvidence| Fitted::new(Some(e), WallThickness::About(t), WallThickness::About(t).search().1).1;
        let open = about(3.7, &evidence(1.0, 55.0));
        assert!(!open.free.decided(), "premise: {:?}", open.free);
        assert_eq!((open.held_mm, open.given_mm), (3.7, Some(3.7)));
        assert!(open.free.likely(3.7));
        let sharp = about(3.0, &evidence(2.8, 8.0));
        assert!(sharp.free.decided() && sharp.given_mm.is_none(), "{sharp:?}");
        assert!((sharp.held_mm - 2.8).abs() < 0.05, "{sharp:?}");
        // They decide it, but not for what was typed: held as typed, and refused.
        let wrong = about(6.5, &evidence(2.8, 8.0));
        assert_eq!(wrong.held_mm, 6.5);
        assert!(!wrong.free.likely(6.5));
        // Nothing read: held as typed, and not taken for confirmed.
        let unread = Fitted::new(None, WallThickness::About(6.4), WallThickness::About(6.4).search().1).1;
        assert!(unread.held_mm == 6.4 && !unread.read);
        // Not even where they leave it open: too far from what they speak for.
        let far = about(6.5, &evidence(2.0, 60.0));
        assert!(far.free.allows(6.5) && !far.free.likely(6.5), "{far:?}");
        // Between two numbers: the best in there.
        let between = Fitted::new(Some(&evidence(1.0, 55.0)), WallThickness::Between(2.5, 4.0), (2.5, 4.0)).1;
        assert!(between.held_mm > 2.5 && between.held_mm < 4.0 && between.given_mm.is_none(), "{between:?}");
        assert!(between.range.low_mm >= 2.5 && between.range.high_mm <= 4.0);
    }
}
