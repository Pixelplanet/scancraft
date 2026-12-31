//! What stands still in front of the scanner while the part turns on a turntable
//! (`docs/reports/2026-12-30-still-crop.md`).
//!
//! The pass is tracked on the part, so a thing beside or behind the turntable lands somewhere else in
//! the part's frame with every frame: a smeared ring. But it keeps its place in front of the scanner,
//! and the part never reaches as far out as a still thing at the same height: they would collide. So
//! the nearest still thing at each height limits the part.
//!
//! This only says which points of the fused surface are shown ([`SurfaceModel`](crate::surface::SurfaceModel)):
//! nothing is thrown away and tracking knows nothing of it. It reads the stored frames in their order,
//! so a rebuilt pass gives the same answer as the live one.
//!
//! - The **axis** comes from the poses (least squares against the first frame). A scanner moved by more than
//!   8 mm across or along the axis, or tilted by more than 3 degrees, starts a new stand.
//! - The frames of the last 40 degrees are sorted into **cells** round it, 5 mm x 5 mm x 5 degrees, in front of
//!   the scanner. Once a full 40-degree window fills at least 7 of its 8 five-degree bins, a cell that holds a
//!   point in four fifths of them (where a turning thing would have moved 30 mm) and whose mean normal turns by
//!   at most 8 degrees between the first and second half of the window is **steady**: something stands there, or
//!   a round part turns in itself. It must be so in two stretches that do not overlap in the part's own angle
//!   (modulo 360 degrees) and whose mean normals agree within 20 degrees.
//! - A **round** surface has no normal that points along its turn; a wall, a box or a post has them nearly
//!   everywhere. So steady cells whose normals point along the turn by at least `max(0.2, 1.25 * 5 / (r * 0.44))`
//!   stand still, and so do those whose normals do not turn with their angle (a wall square to the axis). They
//!   must not go round the axis in one piece either: the ribs of a round part have such normals too.
//! - What is seen turning in front of the axis belongs to the part and pushes the limit out, and nothing still
//!   can stand nearer to the axis than that.
//!
//! All of this is what the scanner sees in front of itself. The poses only give the axis, so a pass that drifts over
//! several turns or slips for a while may look worse, but loses nothing of the part by this rule. It says nothing
//! before two thirds of a turn: until then it may not have seen how far the part reaches.

use glam::{DMat3, DVec3, Vec3, Vec4};
use scancraft_core::Transform;
use std::collections::{BTreeMap, HashMap};

const CELL_MM: f32 = 5.0;
const CELL_DEG: f32 = 5.0;
/// Cells of radius, of height (the scanner's own height is cell [`SCANNER_HEIGHT`]) and of angle.
const RADII: usize = 80;
const HEIGHTS: usize = 160;
const ANGLES: usize = (360.0 / CELL_DEG) as usize;
const SCANNER_HEIGHT: f32 = 100.0;

/// Turn one window looks at, how often there is a new one, and the least turn that says anything, degrees.
const WINDOW_DEG: f32 = 40.0;
const NEXT_WINDOW_DEG: f32 = 20.0;
const LEAST_TURN_DEG: f32 = 15.0;
/// The turn before the axis is worked out, and after which it is known well enough, degrees.
const AXIS_FROM_DEG: f32 = 10.0;
const AXIS_UNTIL_DEG: f32 = 360.0;
/// Frames are looked at this far apart, degrees or mm, and at most so many points of each; at most
/// [`MAX_FRAMES`] are kept in a stand.
const FRAME_STEP_DEG: f32 = 1.2;
const FRAME_STEP_MM: f32 = 5.0;
const FRAME_POINTS: usize = 12_000;
const MAX_FRAMES: usize = 64;
/// The poses that tell how steady the axis is are this far apart, degrees.
const AXIS_STEP_DEG: f32 = 2.4;
/// A turning thing would have moved this far, mm.
const MOVED_MM: f32 = 30.0;
/// The turn before there is a limit, degrees.
const LIMIT_FROM_DEG: f32 = 240.0;
/// So many steady cells next to each other are looked at together.
const TOGETHER: u32 = 3;
/// From this share of a normal along the turn on, the surface is not round about the axis. What turns and
/// stays in a cell of 5 mm for four fifths of a 40-degree window in 5-degree bins can span as little as
/// 25 degrees (0.44 rad), so its share along the turn can reach `CELL_MM / (r * 0.44)`. With a quarter of
/// margin that is [`along_turn`]: ~0.32 at 45 mm, ~0.24 at 60 mm, and 0.2 from 71 mm on.
const ALONG_TURN: f32 = 0.2;
/// Minimum span (radians) that four fifths of a 40-degree window in 5-degree bins can cover (~25 degrees).
const MIN_STEADY_SPAN_RAD: f32 = 0.44;
/// Mean normals of two stretches of the same steady cell must agree within this, degrees.
const SAME_NORMAL_DEG: f32 = 20.0;
/// A cell whose mean normal turns by more than this between the first and second half of a 40-degree
/// window is turning, not still, degrees. (Measured on still things in the tests: p99 < 1 degree; a
/// turning flat face turns by ~16 to 24 degrees.)
const MAX_NORMAL_TURN_DEG: f32 = 8.0;
/// Steady cells spread over this many degrees (rms), about a quarter of what they cover, show whether they are of a flat
/// thing: 1 is flat, 0 round.
const FLAT_FROM_DEG: f32 = 4.0;
const FLAT_SLOPE: f32 = 0.5;
/// Steady cells that go round the axis for this long in one piece may be a round part with ribs, degrees. (A flat wall
/// 100 mm from the axis fills one radius for 50.)
const ROUND_DEG: f32 = 60.0;
/// The part reaches as far out as something came and went at so many angles.
const PASSES: u32 = 3;
/// Further round than this from the direction away from the scanner a thing is in front of the axis, degrees.
const IN_FRONT_DEG: f32 = 100.0;
/// The part ends this far before a still thing, mm.
const CLEARANCE_MM: f32 = 5.0;
/// A still thing also limits the heights this many cells above and below it, where the part was not seen to reach
/// within so many mm of it. (Its far end may turn over a low thing and be out of the picture in front.)
const HEIGHT_REACH: usize = 2;
const OVER_IT_MM: f32 = 30.0;
/// The scanner stands still while the axis stays within this in front of it, mm and degrees.
const AXIS_MOVED_MM: f32 = 8.0;
const AXIS_TILTED_DEG: f32 = 3.0;

/// The part must stick out of the depth window by more than this before the pass says so, mm (its reach is counted in
/// whole cells), and by its cells that something was seen turning through at so many angles: the badly seen edge of a
/// still thing flickers at a few. A wrong word about a good scan is worse than none.
const WINDOW_MARGIN_MM: f32 = 8.0;
const HINT_ANGLES: u32 = 12;

/// A line: a point on it and its direction.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Axis {
    at: Vec3,
    up: Vec3,
}

impl Axis {
    fn moved(self, by: &Transform) -> Self {
        Self { at: by.transform_point3(self.at), up: by.rotation * self.up }
    }

    fn mean(all: impl Iterator<Item = Self>) -> Self {
        let (at, up, n) = all.fold((Vec3::ZERO, Vec3::ZERO, 0.0), |(at, up, n), a| (at + a.at, up + a.up, n + 1.0));
        Self { at: at / n, up: up.normalize_or(Vec3::Z) }
    }

    /// (radius, height over `at`) of a point.
    fn place(&self, p: Vec3) -> (f32, f32) {
        let d = p - self.at;
        let h = d.dot(self.up);
        ((d - self.up * h).length(), h)
    }
}

/// One stand's radius limit per height, in the pass's frame.
#[derive(Debug, Clone, PartialEq)]
struct Bound {
    axis: Axis,
    radius_mm: Vec<f32>,
}

impl Bound {
    fn keeps(&self, p: Vec3) -> bool {
        let (r, h) = self.axis.place(p);
        height_cell(h).is_none_or(|h| r <= self.radius_mm[h])
    }

    fn nearest(&self) -> f32 {
        self.radius_mm.iter().copied().fold(f32::INFINITY, f32::min)
    }

    fn is_like(&self, other: &Bound) -> bool {
        let level = |h: f32| self.axis.at + self.axis.up * h;
        [-300.0, 0.0].iter().all(|&h| other.axis.place(level(h)).0 < 1.5)
            && self.radius_mm.iter().zip(&other.radius_mm).all(|(a, b)| a == b || (a - b).abs() < 2.0)
    }
}

/// How far out the part reaches at each height, in the pass's frame
/// ([`Tracker::set_leave_out_still`](crate::Tracker::set_leave_out_still)).
///
/// When several limits arrive between two polls of a live view, they are combined with
/// [`and`](Self::and) so that applying the combined limit before appending new points drops every
/// point hidden by any intermediate limit (even if a later limit widened and re-emitted it),
/// keeping no duplicates and losing no tighter bound.
#[derive(Debug, Clone, PartialEq)]
pub struct StillLimit {
    bounds: Vec<Bound>,
}

impl StillLimit {
    fn one(axis: Axis, radius_mm: Vec<f32>) -> Self {
        Self { bounds: vec![Bound { axis, radius_mm }] }
    }

    /// Whether `p` may be on the part.
    pub fn keeps(&self, p: Vec3) -> bool {
        self.bounds.iter().all(|b| b.keeps(p))
    }

    /// Combines two consecutive limits so that only points kept by both stay.
    pub fn and(mut self, other: Self) -> Self {
        self.bounds.extend(other.bounds);
        self
    }

    fn nearest(&self) -> f32 {
        self.bounds.iter().map(Bound::nearest).fold(f32::INFINITY, f32::min)
    }

    /// Whether `other` says about the same (what is shown is not worked out again for less).
    fn is_like(&self, other: &StillLimit) -> bool {
        self.bounds.len() == 1 && other.bounds.len() == 1 && self.bounds[0].is_like(&other.bounds[0])
    }
}

fn height_cell(h: f32) -> Option<usize> {
    let h = h / CELL_MM + SCANNER_HEIGHT;
    (h >= 0.0 && h < HEIGHTS as f32).then_some(h as usize)
}

/// How near and how far the part comes in front of the scanner while it turns: distances along the view, as the depth
/// window has them. Its near side counts even where it was too near to be measured, because it was seen when it stood beside
/// the axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PartWindow {
    pub near_mm: f32,
    pub far_mm: f32,
    /// How wrong they may be, as far as the axis goes.
    pub doubt_mm: f32,
}

/// What becomes of what stands still around the part, for the scanner's present place.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StillOut {
    /// It is in the pass: not known yet from here, or nobody asked to leave it out.
    #[default]
    Stays,
    /// It is left out, also of the points handed out while the pass runs.
    LeftOut,
    /// It is left out of the fused surface, but not of the points handed out so far: the scanner was moved in the pass,
    /// so no single limit holds for them.
    LeftOutAtTheEnd,
}

/// What to do about the depth window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WindowVerdict {
    /// Nothing.
    Fits,
    /// Part of the object is too near to measure: the scanner should go back this far.
    MoveBack { cm: u32 },
    /// Part of the object is too far to measure: the scanner should come nearer this far.
    MoveNearer { cm: u32 },
    /// No distance shows all of it.
    TooLarge,
}

impl PartWindow {
    pub fn verdict(&self, near_mm: f32, far_mm: f32) -> WindowVerdict {
        let margin = WINDOW_MARGIN_MM + self.doubt_mm;
        let (too_near, too_far) = (near_mm - self.near_mm, self.far_mm - far_mm);
        // (A part about as deep as the window goes to its middle: further would only change the side it sticks out on.)
        let to_middle = 0.5 * ((near_mm + far_mm) - (self.near_mm + self.far_mm)).abs();
        let whole_cm = |mm: f32| ((mm + margin) / 10.0).ceil().min((to_middle / 10.0).round()).max(1.0) as u32;
        if too_near <= margin && too_far <= margin {
            WindowVerdict::Fits
        } else if self.far_mm - self.near_mm > far_mm - near_mm + 2.0 * margin - 10.0 {
            // (Less than that fits after a move of whole centimetres.)
            WindowVerdict::TooLarge
        } else if too_near > margin {
            WindowVerdict::MoveBack { cm: whole_cm(too_near) }
        } else {
            WindowVerdict::MoveNearer { cm: whole_cm(too_far) }
        }
    }
}

/// One frame of the last windows. Sensor frame.
#[derive(Debug, Clone)]
struct Frame {
    pose: Transform,
    points: Vec<(Vec3, Vec3)>,
    turn_deg: f32,
}

/// A cell that held a point nearly all the time.
#[derive(Debug, Clone)]
struct Steady {
    /// Mean of its points and of their normals, sensor frame.
    at: Vec3,
    normal: Vec3,
    /// The window `(lo, hi)` in `turn_deg` it was found in, and whether it held the same surface in a
    /// non-overlapping stretch (modulo 360 degrees).
    window: (f32, f32),
    again: bool,
}

#[derive(Debug, Clone, Default)]
struct Sum {
    at: Vec3,
    normal: Vec3,
    n: f32,
    /// Mean normal sums in the lower and upper halves of the window's angular span.
    first_normal: Vec3,
    second_normal: Vec3,
}

/// A stretch of the pass in which the scanner stood in one place.
#[derive(Debug, Clone)]
struct Stand {
    first: Option<Transform>,
    /// Least squares for the axis over the frames: sums of `(1 - R)^T (1 - R)`, `(1 - R)^T t` and of the turns.
    lhs: DMat3,
    rhs: DVec3,
    ups: Vec3,
    /// The axis in front of the scanner.
    axis: Option<Axis>,
    turn_deg: f32,
    /// The angles the poses went through.
    turned: (f32, f32),
    asked_at: f32,
    had_full: bool,
    frames: Vec<Frame>,
    /// Poses some way apart: where the axis is on the part in each.
    poses: Vec<Transform>,
    /// Deterministic order: `set_limit` sums floats over these cells, so a rebuilt pass must visit them identically.
    steady: BTreeMap<[i32; 3], Steady>,
    /// The cells in front of the axis where something came and went: for each radius and height the
    /// angles, one bit each.
    came: Vec<u64>,
    /// Where something was there all the time in one window and gone in a later one, the same way: a face wider than
    /// a window's turn. Only [`PartWindow`] asks for it.
    gone: Vec<u64>,
    /// Where something was there all the time far enough out to have moved, had it turned: a desk (or a round part). Only
    /// [`PartWindow`] asks for it.
    through: Vec<u64>,
    limit: Option<StillLimit>,
    windows: u32,
    part_window: Option<PartWindow>,
}

/// See the [module docs](self).
#[derive(Debug, Clone, Default)]
pub(crate) struct StillThings {
    stands: Vec<Stand>,
}

impl StillThings {
    /// Takes the next stored frame. Returns the number of the stand it was made from, and whether
    /// the answer of [`keeps`](Self::keeps) changed.
    pub fn observe(&mut self, pose: &Transform, points: [&[(Vec3, Vec3)]; 2]) -> (u8, bool) {
        // The newest stand it fits; else one whose axis is not known yet. (So a frame placed wrong starts one
        // of its own, and the next goes back to where it belongs.)
        let n = self.stands.len();
        let newest = |which: &dyn Fn(&Stand) -> bool| (n.saturating_sub(3)..n).rev().find(|&i| which(&self.stands[i]));
        let known = newest(&|s| s.axis.is_some() && s.fits(pose)).or_else(|| newest(&|s| s.axis.is_none()));
        let i = known.unwrap_or(n);
        // Number 0 is for points that are always shown: also those of a scanner that never stands still.
        let Ok(tag) = u8::try_from(i + 1) else { return (0, false) };
        if i == n {
            self.stands.push(Stand::new());
            // (Only the limit of the older ones is needed any more.)
            if let Some(old) = n.checked_sub(3).map(|old| &mut self.stands[old]) {
                *old = Stand::retired(old.axis, old.limit.take());
            }
        }
        let changed = self.stands[i].observe(pose, points);
        (tag, changed)
    }

    pub fn keeps(&self, tag: u8, p: Vec3) -> bool {
        self.limit(tag).is_none_or(|l| l.keeps(p))
    }

    pub fn any(&self) -> bool {
        !self.stands.is_empty()
    }

    pub fn limit(&self, tag: u8) -> Option<&StillLimit> {
        self.stands.get((tag as usize).wrapping_sub(1))?.limit.as_ref()
    }

    /// How near and how far the part comes in front of that stand, once two windows have looked at it.
    pub fn part_window(&self, tag: u8) -> Option<PartWindow> {
        self.stands.get((tag as usize).wrapping_sub(1))?.part_window
    }
}

/// The turn between two poses, degrees.
fn angle_deg(a: &Transform, b: &Transform) -> f32 {
    a.rotation.angle_between(b.rotation).to_degrees()
}

impl Stand {
    fn new() -> Self {
        Self { came: vec![0; RADII * HEIGHTS], gone: vec![0; RADII * HEIGHTS], through: vec![0; RADII * HEIGHTS], ..Self::retired(None, None) }
    }

    fn retired(axis: Option<Axis>, limit: Option<StillLimit>) -> Self {
        Self {
            first: None,
            // (The default of a matrix is 1, not 0.)
            lhs: DMat3::ZERO,
            rhs: DVec3::ZERO,
            ups: Vec3::ZERO,
            axis,
            turn_deg: 0.0,
            turned: (0.0, 0.0),
            asked_at: 0.0,
            had_full: false,
            frames: Vec::new(),
            poses: Vec::new(),
            steady: BTreeMap::new(),
            came: Vec::new(),
            gone: Vec::new(),
            through: Vec::new(),
            limit,
            windows: 0,
            part_window: None,
        }
    }

    /// Whether the axis is in front of the scanner where it was in the last frames (across it and along it:
    /// a turntable never moves the part along its axis). (On the part it is where those have it: the poses
    /// drift a little over a turn.)
    fn fits(&self, pose: &Transform) -> bool {
        let Some(axis) = self.axis else { return true };
        let now = Axis::mean(self.frames.iter().map(|f| axis.moved(&f.pose))).moved(&pose.inverse());
        let (across, along) = now.place(axis.at);
        across < AXIS_MOVED_MM && along.abs() < AXIS_MOVED_MM && now.up.angle_between(axis.up).to_degrees() < AXIS_TILTED_DEG
    }

    fn observe(&mut self, pose: &Transform, points: [&[(Vec3, Vec3)]; 2]) -> bool {
        let first = *self.first.get_or_insert(*pose);
        if self.frames.last().is_some_and(|f| angle_deg(&f.pose, pose) < FRAME_STEP_DEG && f.pose.translation.distance(pose.translation) < FRAME_STEP_MM) {
            return false;
        }
        let was_known = self.axis.is_some();
        self.learn_axis(&first, pose);
        let step = (points[0].len() + points[1].len()).div_ceil(FRAME_POINTS).max(1);
        self.frames.push(Frame { pose: *pose, points: points[0].iter().chain(points[1]).step_by(step).copied().collect(), turn_deg: 0.0 });
        if let Some(axis) = self.axis {
            // (Once the axis is known, the frames before it have their turn too.)
            for i in if was_known { self.frames.len() - 1 } else { 1 }..self.frames.len() {
                self.turn_deg += turn_about(axis.up, &self.frames[i - 1].pose, &self.frames[i].pose);
                self.frames[i].turn_deg = self.turn_deg;
                self.turned = (self.turned.0.min(self.turn_deg), self.turned.1.max(self.turn_deg));
            }
        }
        if self.poses.last().is_none_or(|p| angle_deg(p, pose) >= AXIS_STEP_DEG) {
            self.poses.push(*pose);
        }
        // Keep the buffer bounded even while the axis is not known yet.
        if self.frames.len() > MAX_FRAMES {
            let excess = self.frames.len() - MAX_FRAMES;
            self.frames.drain(..excess);
        }
        let Some(axis) = self.axis else { return false };
        // Only the last window's points are needed again.
        let from = self.frames.iter().rposition(|f| (f.turn_deg - self.turn_deg).abs() > WINDOW_DEG).map_or(0, |i| i + 1);
        self.frames.drain(..from);
        let span = |frames: &[Frame]| {
            let turns = frames.iter().map(|f| f.turn_deg);
            turns.clone().fold(f32::MIN, f32::max) - turns.fold(f32::MAX, f32::min)
        };
        let turned = span(&self.frames);
        // (Run the first full 40-degree window as soon as we reach it instead of waiting another 20 degrees.)
        let full_turn = self.turned.1 - self.turned.0 >= WINDOW_DEG;
        let next = if !full_turn { CELL_DEG } else if !self.had_full { 0.0 } else { NEXT_WINDOW_DEG };
        if turned < LEAST_TURN_DEG || (self.turn_deg - self.asked_at).abs() < next {
            return false;
        }
        self.asked_at = self.turn_deg;
        // A scanner that is moved while the axis is still being learned gives one that does not hold.
        if !self.frames.iter().all(|f| self.fits(&f.pose)) {
            *self = Stand { limit: self.limit.take(), ..Stand::new() };
            return false;
        }
        self.window(axis, turned);
        self.windows += 1;
        if self.windows >= 2 {
            self.part_window = self.reach_in_view(axis);
        }
        self.set_limit(axis)
    }

    fn reach_in_view(&self, axis: Axis) -> Option<PartWindow> {
        let away = (axis.at - axis.up * axis.at.dot(axis.up)).normalize_or(Vec3::Y);
        let (mut near_mm, mut far_mm) = (f32::INFINITY, f32::NEG_INFINITY);
        for h in 0..HEIGHTS {
            let seen = |r: usize, h: usize| self.came[r * HEIGHTS + h] | self.gone[r * HEIGHTS + h];
            let around = |r: usize| (r.saturating_sub(1)..(r + 2).min(RADII)).flat_map(|r| (h.saturating_sub(1)..(h + 2).min(HEIGHTS)).map(move |h| (r, h))).fold(0, |all, (r, h)| all | seen(r, h));
            let Some(r) = (0..RADII).rev().find(|&r| seen(r, h) != 0 && around(r).count_ones() >= HINT_ANGLES) else { continue };
            // (A desk that goes on outwards from there is no edge of the part: near the axis it cannot be told from one in
            // the first, short windows.)
            let on = (r + 1..(r + 4).min(RADII)).flat_map(|r| (h.saturating_sub(1)..(h + 2).min(HEIGHTS)).map(move |h| r * HEIGHTS + h)).fold(0, |all, c| all | self.through[c]);
            if on.count_ones() >= HINT_ANGLES {
                continue;
            }
            let middle = axis.at + axis.up * ((h as f32 + 0.5 - SCANNER_HEIGHT) * CELL_MM);
            let out = away * ((r + 1) as f32 * CELL_MM);
            (near_mm, far_mm) = (near_mm.min((middle - out).y), far_mm.max((middle + out).y));
        }
        let axes: Vec<Axis> = self.poses.iter().map(|w| axis.moved(w)).collect();
        let mean = Axis::mean(axes.iter().copied());
        let spread = (axes.iter().map(|a| mean.place(a.at).0.powi(2)).sum::<f32>() / axes.len().max(1) as f32).sqrt();
        let turned = self.turned.1 - self.turned.0;
        let doubt_mm = 2.0 * spread + 0.5 / (0.5 * turned.min(180.0).to_radians()).sin();
        (near_mm < far_mm).then_some(PartWindow { near_mm, far_mm, doubt_mm })
    }

    fn learn_axis(&mut self, first: &Transform, pose: &Transform) {
        let turn = angle_deg(first, pose);
        if turn < AXIS_FROM_DEG || self.turned.1 - self.turned.0 > AXIS_UNTIL_DEG {
            return;
        }
        // Where a point fixed to the part goes in front of the scanner: x -> r x + t.
        let r = (pose.rotation.inverse() * first.rotation).normalize();
        let r = if r.w < 0.0 { -r } else { r };
        let t = pose.rotation.inverse() * (first.translation - pose.translation);
        let up = r.xyz();
        self.ups += if up.dot(if self.ups == Vec3::ZERO { Vec3::Z } else { self.ups }) < 0.0 { -up } else { up };
        let left = DMat3::IDENTITY - DMat3::from_quat(r.as_dquat());
        self.lhs += left.transpose() * left;
        self.rhs += left.transpose() * t.as_dvec3();
        let up = self.ups.normalize_or(Vec3::Z);
        // (Along the axis any point will do: the one at the scanner's height.)
        let along = DMat3::from_cols(up.as_dvec3() * up.x as f64, up.as_dvec3() * up.y as f64, up.as_dvec3() * up.z as f64);
        let at = (self.lhs + along * self.lhs.to_cols_array().iter().step_by(4).sum::<f64>()).inverse() * self.rhs;
        self.axis = at.is_finite().then(|| Axis { at: at.as_vec3(), up });
    }

    /// Finds the cells that held a point nearly all the time in the last frames, and those in front of the axis
    /// where something came and went.
    fn window(&mut self, axis: Axis, turned_deg: f32) {
        // Angles are counted from the direction away from the scanner.
        let away = (axis.at - axis.up * axis.at.dot(axis.up)).normalize_or(Vec3::Y);
        let across = axis.up.cross(away);
        let cell = |p: Vec3| -> Option<(usize, usize, usize)> {
            let d = p - axis.at;
            let (h, x, y) = (d.dot(axis.up), d.dot(away), d.dot(across));
            let r = (x * x + y * y).sqrt() / CELL_MM;
            let angle = (y.atan2(x).to_degrees() / CELL_DEG).rem_euclid(ANGLES as f32);
            (r < RADII as f32).then_some((r as usize, height_cell(h)?, (angle as usize).min(ANGLES - 1)))
        };
        // Which parts of the turn each cell held a point in, one bit each.
        let start = self.frames.iter().map(|f| f.turn_deg).fold(f32::MAX, f32::min);
        let end = self.frames.iter().map(|f| f.turn_deg).fold(f32::MIN, f32::max);
        let mid = 0.5 * (start + end);
        let part = |f: &Frame| 1u16 << (((f.turn_deg - start) / CELL_DEG) as u32).min(15);
        let mut held = vec![0u16; RADII * HEIGHTS * ANGLES];
        let cells: Vec<Vec<u32>> = self.frames.iter().map(|f| f.points.iter().map(|&(p, _)| cell(p).map_or(u32::MAX, |(r, h, a)| ((r * HEIGHTS + h) * ANGLES + a) as u32)).collect()).collect();
        for (f, cells) in self.frames.iter().zip(&cells) {
            for &c in cells.iter().filter(|c| **c != u32::MAX) {
                held[c as usize] |= part(f);
            }
        }
        let seen = self.frames.iter().fold(0u16, |all, f| all | part(f)).count_ones();
        let enough = (0.8 * seen as f32).ceil() as u32;
        // (radius at which a turning thing has moved far enough)
        let r_min = (MOVED_MM / turned_deg.to_radians() / CELL_MM).ceil() as usize;
        let steady = |c: usize| held[c].count_ones() >= enough;
        // A real 40-degree window fills at least 7 of its 8 five-degree bins: a pose slip or tracking
        // loss that jumps across half the window must not pose as a full turn.
        let min_bins = (WINDOW_DEG / CELL_DEG) as u32 - 1;
        let full_window = self.turned.1 - self.turned.0 >= WINDOW_DEG && turned_deg >= WINDOW_DEG - CELL_DEG && seen >= min_bins;
        let mut sums: HashMap<u32, Sum> = HashMap::new();
        for (f, cells) in self.frames.iter().zip(&cells) {
            let first_half = f.turn_deg < mid;
            for (&(p, normal), &c) in f.points.iter().zip(cells).filter(|(_, c)| **c != u32::MAX) {
                let (c, r) = (c as usize, c as usize / ANGLES / HEIGHTS);
                if r >= r_min && steady(c) {
                    if facing(c) {
                        self.through[c / ANGLES] |= 1 << (c % ANGLES - ANGLES / 4);
                    }
                    if full_window {
                        let sum = sums.entry(c as u32).or_default();
                        sum.at += p;
                        sum.normal += normal;
                        sum.n += 1.0;
                        if first_half {
                            sum.first_normal += normal;
                        } else {
                            sum.second_normal += normal;
                        }
                    }
                } else if facing(c) && (r < r_min || !beside(c).any(|c| held[c].count_ones() * 2 >= seen)) {
                    // (The edge of a still thing flickers.)
                    self.came[c / ANGLES] |= 1 << (c % ANGLES - ANGLES / 4);
                }
            }
        }
        if !full_window {
            return;
        }
        self.had_full = true;
        // A still thing keeps its normal across the window; a turning flat face turns it by ~20 degrees.
        let cos_still = MAX_NORMAL_TURN_DEG.to_radians().cos();
        sums.retain(|&c, sum| {
            let (a, b) = (sum.first_normal.normalize_or_zero(), sum.second_normal.normalize_or_zero());
            let ok = a != Vec3::ZERO && b != Vec3::ZERO && a.dot(b) >= cos_still;
            if !ok && facing(c as usize) {
                self.came[c as usize / ANGLES] |= 1 << (c as usize % ANGLES - ANGLES / 4);
            }
            ok
        });
        // Poses that slip let a window believe in a turn that was not there: once. The second stretch must
        // not overlap the first in the part's angle (modulo 360 degrees) and must show the same surface.
        let win = (start, end);
        let cos_same = SAME_NORMAL_DEG.to_radians().cos();
        let agrees = |s: &Steady, c: usize| {
            sums.get(&(c as u32)).is_some_and(|sum| s.normal.normalize_or_zero().dot(sum.normal.normalize_or_zero()) >= cos_same)
        };
        for s in self.steady.values_mut().filter(|s| !s.again && disjoint_mod_360(s.window, win)) {
            s.again = cell(s.at).is_some_and(|(r, h, a)| {
                let c = (r * HEIGHTS + h) * ANGLES + a;
                agrees(s, c) || beside(c).any(|b| agrees(s, b))
            });
        }
        // (In a fixed order: a rebuilt pass must give the same.)
        let mut sums: Vec<_> = sums.into_iter().collect();
        sums.sort_unstable_by_key(|(c, _)| *c);
        for (_, Sum { at, normal, n, .. }) in sums {
            let at = at / n;
            self.steady.entry((at / CELL_MM).floor().as_ivec3().to_array()).or_insert(Steady { at, normal: normal / n, window: win, again: false });
        }
        // (What only shifts with the poses is still there beside it.)
        for s in self.steady.values() {
            let Some((r, h, a)) = cell(s.at) else { continue };
            let row = r * HEIGHTS + h;
            if facing(a) && [ANGLES - 1, 0, 1].iter().all(|d| held[row * ANGLES + (a + d) % ANGLES] == 0) {
                self.gone[row] |= 1 << (a - ANGLES / 4);
            }
        }
    }

    /// Works out the limit; returns whether it changed.
    ///
    /// Only what the scanner saw in front of itself counts here: poses that drift or slip make a pass worse, but must
    /// not take away a part of it.
    fn set_limit(&mut self, axis: Axis) -> bool {
        let turned = self.turned.1 - self.turned.0;
        if turned < LIMIT_FROM_DEG {
            return false;
        }
        // The poses are not perfect: neither is the axis they give, nor do they all have it in one place.
        let axes: Vec<Axis> = self.poses.iter().map(|w| axis.moved(w)).collect();
        let mean = Axis::mean(axes.iter().copied());
        let spread = (axes.iter().map(|a| mean.place(a.at).0.powi(2)).sum::<f32>() / axes.len() as f32).sqrt();
        let away = (axis.at - axis.up * axis.at.dot(axis.up)).normalize_or(Vec3::Y);
        let across = axis.up.cross(away);
        // How far out the part was seen at each height: what came and went in front of the axis, at many angles (the
        // badly seen edge of a still thing does so where that stands), and what was there all the time (it is round).
        let mut reach: Vec<f32> = (0..HEIGHTS).map(|h| {
            let at = |r: usize| (r.saturating_sub(1)..(r + 2).min(RADII)).flat_map(|r| (h.saturating_sub(1)..(h + 2).min(HEIGHTS)).map(move |h| r * HEIGHTS + h)).fold(0, |all, c| all | self.came[c]);
            let furthest = (0..RADII).rev().find(|&r| self.came[r * HEIGHTS + h] != 0 && at(r).count_ones() >= PASSES);
            furthest.map_or(0.0, |r| (r + 1) as f32 * CELL_MM)
        }).collect();
        // The steady cells behind the axis and beside it by radius and height.
        let mut bands = vec![Band::default(); RADII * HEIGHTS];
        for s in self.steady.values() {
            let (r, h) = axis.place(s.at);
            let (Some(h), d) = (height_cell(h), s.at - axis.at) else { continue };
            let deg = d.dot(across).atan2(d.dot(away)).to_degrees();
            if deg.abs() > IN_FRONT_DEG {
                reach[h] = reach[h].max(r + CELL_MM);
                continue;
            }
            let Some(band) = bands.get_mut((r / CELL_MM) as usize * HEIGHTS + h).filter(|_| s.again) else { continue };
            // A round thing about the axis has no normal that points along its turn.
            let along = s.normal.dot(axis.up.cross(d).normalize_or_zero());
            band.cells += 1;
            band.not_round += (along.abs() >= along_turn(r)) as u32;
            band.line += Vec4::new(deg.to_radians(), along, deg.to_radians() * along, deg.to_radians().powi(2));
            band.angles |= 1 << ((deg + 180.0) / CELL_DEG) as u32;
            band.nearest = band.nearest.min(r);
        }
        let mut nearest = vec![f32::INFINITY; HEIGHTS];
        for r in 0..RADII {
            for h in 0..HEIGHTS {
                // (Nothing still stands where the part was seen, nor nearer to the axis than that.)
                if bands[r * HEIGHTS + h].cells == 0 || bands[r * HEIGHTS + h].nearest < reach[h] {
                    continue;
                }
                let around = (r.saturating_sub(1)..(r + 2).min(RADII)).flat_map(|r| (h.saturating_sub(2)..(h + 3).min(HEIGHTS)).map(move |h| r * HEIGHTS + h));
                let all = around.fold(Band::default(), |a, c| a.with(&bands[c]));
                if all.cells >= TOGETHER && (all.not_round * 2 >= all.cells || all.is_flat()) && longest_run(all.angles) as f32 * CELL_DEG < ROUND_DEG {
                    nearest[h] = nearest[h].min(bands[r * HEIGHTS + h].nearest);
                }
            }
        }
        let doubt = 2.0 * spread + 0.5 / (0.5 * turned.min(180.0).to_radians()).sin();
        let radius_mm: Vec<f32> = (0..HEIGHTS)
            .map(|h| {
                let beside = nearest[h.saturating_sub(HEIGHT_REACH)..(h + HEIGHT_REACH + 1).min(HEIGHTS)].iter().copied().fold(f32::INFINITY, f32::min);
                let limit = if reach[h] + OVER_IT_MM < beside { beside } else { nearest[h] };
                (limit - CLEARANCE_MM).max(reach[h]) + doubt
            })
            .collect();
        let limit = StillLimit::one(mean, radius_mm);
        let before = self.limit.as_ref().map_or(f32::INFINITY, StillLimit::nearest);
        if limit.nearest().min(before) == f32::INFINITY || self.limit.as_ref().is_some_and(|l| l.is_like(&limit)) {
            return false;
        }
        self.limit = Some(limit);
        true
    }
}

/// The steady cells of a radius and height.
#[derive(Debug, Clone, Copy)]
struct Band {
    cells: u32,
    not_round: u32,
    /// Where they are, one bit for each [`CELL_DEG`].
    angles: u128,
    nearest: f32,
    /// Sums over the cells for a line through (angle, share of the normal along the turn): x, y, x y and x x.
    line: Vec4,
}

impl Default for Band {
    fn default() -> Self {
        Self { cells: 0, not_round: 0, angles: 0, nearest: f32::INFINITY, line: Vec4::ZERO }
    }
}

impl Band {
    fn with(self, other: &Self) -> Self {
        Self {
            cells: self.cells + other.cells,
            not_round: self.not_round + other.not_round,
            angles: self.angles | other.angles,
            nearest: self.nearest.min(other.nearest),
            line: self.line + other.line,
        }
    }

    /// Whether the cells are of one surface that does not bend round the axis: on a round one the normals turn with
    /// the angle and none has a share along the turn, on a flat one the share grows as fast as the angle.
    fn is_flat(&self) -> bool {
        let (n, [x, y, xy, xx]) = (self.cells as f32, self.line.to_array());
        let spread = xx / n - (x / n).powi(2);
        spread.sqrt() >= FLAT_FROM_DEG.to_radians() && (xy / n - x * y / (n * n)) / spread >= FLAT_SLOPE
    }
}

/// Minimum share of a normal along the turn for a surface at radius `r` (mm) to count as not round.
fn along_turn(r: f32) -> f32 {
    ALONG_TURN.max(1.25 * CELL_MM / (r.max(1.0) * MIN_STEADY_SPAN_RAD))
}

/// Whether two angular intervals `(lo, hi)` (degrees, each at most `WINDOW_DEG` wide) do not overlap
/// modulo 360 degrees.
fn disjoint_mod_360(a: (f32, f32), b: (f32, f32)) -> bool {
    let d = (0.5 * (a.0 + a.1) - 0.5 * (b.0 + b.1)).rem_euclid(360.0);
    d.min(360.0 - d) + 1e-2 >= 0.5 * ((a.1 - a.0) + (b.1 - b.0))
}

/// The most bits next to each other, a single missing one between them ignored.
fn longest_run(bits: u128) -> u32 {
    let mut bits = bits | (bits << 1 & bits >> 1);
    let mut n = 0;
    while bits != 0 {
        bits &= bits << 1;
        n += 1;
    }
    n
}

/// Whether a cell (its place in the lists of all) is in front of the axis, and the cells next to it.
fn facing(cell: usize) -> bool {
    (ANGLES / 4..ANGLES * 3 / 4).contains(&(cell % ANGLES))
}

fn beside(cell: usize) -> impl Iterator<Item = usize> {
    let (r, h, a) = (cell / ANGLES / HEIGHTS, cell / ANGLES % HEIGHTS, cell % ANGLES);
    (0..27).map(move |n| (r + n / 9, h + n / 3 % 3, (a + ANGLES + n % 3 - 1) % ANGLES))
        .filter(|&(r, h, _)| r > 0 && h > 0 && r <= RADII && h <= HEIGHTS)
        .map(|(r, h, a)| ((r - 1) * HEIGHTS + h - 1) * ANGLES + a)
}

/// The turn from `a` to `b` about `up` (sensor frame), degrees, signed.
fn turn_about(up: Vec3, a: &Transform, b: &Transform) -> f32 {
    let q = b.rotation.inverse() * a.rotation;
    let deg = (2.0 * q.xyz().dot(up).atan2(q.w)).to_degrees();
    (deg + 180.0).rem_euclid(360.0) - 180.0
}

#[cfg(test)]
#[path = "still_tests.rs"]
mod tests;
