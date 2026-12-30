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
//! - The **axis** comes from the poses (least squares against the first frame).
//! - The frames of the last 40 degrees are sorted into **cells** round it, 5 mm x 5 mm x 5 degrees. A cell
//!   that holds a point in four fifths of that turn, where a turning thing would have moved 30 mm, may
//!   be still. A round part looks like that too.
//! - So it takes **proof**: had the cell's surface turned with the part, it would stand somewhere else in
//!   another frame. Where that frame looks through that place at something behind it, the surface is
//!   not there and the cell is still. A place that gives no depth, or is hidden, proves nothing: a black
//!   mug that is white inside shows a steady wall behind the axis and never anything in front of it.
//! - Often there is nothing behind such a place at all. After most of a whole turn a steady thing is still
//!   without that proof if it stands further out than all that was ever seen turning and is not round.
//! - What is seen turning in front of the axis pushes the limit out again.

use crate::carve::FreeSpaceView;
use glam::{DMat3, DVec3, IVec3, Mat4, Vec3};
use scancraft_core::Transform;
use std::collections::{HashMap, HashSet};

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
/// Frames are looked at this far apart, degrees or mm, and at most so many points of each.
const FRAME_STEP_DEG: f32 = 1.2;
const FRAME_STEP_MM: f32 = 5.0;
const FRAME_POINTS: usize = 12_000;
/// Frames whose view is asked are this far apart, degrees; as many as two turns give are kept.
const VIEW_STEP_DEG: f32 = 2.4;
const MOST_VIEWS: usize = 300;
/// A turning thing would have moved this far, mm.
const MOVED_MM: f32 = 30.0;
/// How far off the poses may put a place in another frame, mm, within one window's turn and later: they
/// drift by a few mm in a turn, not from one frame to the next. Only what is further behind the place,
/// there and beside it, shows that nothing stands there.
const OFF_SOON_MM: f32 = 5.0;
/// A surface seen where it should be says that it turns only after this much of a turn: a flat board lies
/// on itself longer.
const THERE_DEG: f32 = 40.0;
const OFF_LATER_MM: f32 = 15.0;
/// Views that must look through a cell's places, and cells side by side that make a still thing.
const PROOFS: u32 = 3;
const TOGETHER: usize = 3;
const TOGETHER_MM: f32 = 12.0;
/// Without that proof ([`Stand::outside`]): this much further out than anything that turns, mm, and with
/// normals so far off the direction to the axis (sine).
const OUTSIDE_MM: f32 = 10.0;
const NOT_ROUND: f32 = 0.35;
/// How uneven a round thing may look: the scanner's cameras and projector stand beside each other, degrees.
const EVEN_DEG: f32 = 15.0;
/// In a whole turn what turns with the part comes by at so many of the 36 angles in front of the axis.
const PASSES: u32 = 12;
/// The part ends this far before a still thing, mm.
const CLEARANCE_MM: f32 = 5.0;
/// A still thing also limits the heights this many cells above and below it.
const HEIGHT_REACH: usize = 2;
/// The scanner stands still while the axis stays within this in front of it, mm and degrees.
const AXIS_MOVED_MM: f32 = 8.0;
const AXIS_TILTED_DEG: f32 = 3.0;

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

/// How far out the part reaches at each height, in the pass's frame
/// ([`Tracker::set_leave_out_still`](crate::Tracker::set_leave_out_still)).
#[derive(Debug, Clone, PartialEq)]
pub struct StillLimit {
    axis: Axis,
    radius_mm: Vec<f32>,
}

impl StillLimit {
    /// Whether `p` may be on the part.
    pub fn keeps(&self, p: Vec3) -> bool {
        let (r, h) = self.axis.place(p);
        height_cell(h).is_none_or(|h| r <= self.radius_mm[h])
    }

    fn nearest(&self) -> f32 {
        self.radius_mm.iter().copied().fold(f32::INFINITY, f32::min)
    }

    /// Whether `other` says about the same (what is shown is not worked out again for less).
    fn is_like(&self, other: &StillLimit) -> bool {
        let level = |h: f32| self.axis.at + self.axis.up * h;
        [-300.0, 0.0].iter().all(|&h| other.axis.place(level(h)).0 < 1.5)
            && self.radius_mm.iter().zip(&other.radius_mm).all(|(a, b)| a == b || (a - b).abs() < 2.0)
    }
}

fn height_cell(h: f32) -> Option<usize> {
    let h = h / CELL_MM + SCANNER_HEIGHT;
    (h >= 0.0 && h < HEIGHTS as f32).then_some(h as usize)
}

/// One frame of the last windows. Sensor frame.
#[derive(Debug, Clone)]
struct Frame {
    pose: Transform,
    points: Vec<(Vec3, Vec3)>,
    turn_deg: f32,
}

/// What one frame saw, kept through the pass.
#[derive(Debug, Clone)]
struct Witness {
    pose: Transform,
    to_sensor: Mat4,
    view: FreeSpaceView,
}

/// A cell that held a point nearly all the time.
#[derive(Debug, Clone)]
struct Steady {
    /// Mean of its points and of their normals, sensor frame.
    at: Vec3,
    normal: Vec3,
    /// Where one of the first and of the last frame that hit it is on the part (pass frame), and that pose.
    on_part: [(Vec3, Transform); 2],
    /// Views that looked through the places where they should be, and that saw a surface there.
    through: u32,
    there: u32,
    /// Views that should have it in front of the axis.
    asked: u32,
}

impl Steady {
    /// `axis_y`: how far in front of the scanner the axis is.
    fn ask(&mut self, w: &Witness, axis_y: f32) {
        for (x, seen_from) in &self.on_part {
            let p = w.to_sensor.transform_point3(*x);
            let moved = p.distance(self.at);
            let off = if angle_deg(seen_from, &w.pose) <= WINDOW_DEG { OFF_SOON_MM } else { OFF_LATER_MM };
            if moved < 2.0 * off {
                continue;
            }
            let far = angle_deg(seen_from, &w.pose) >= THERE_DEG;
            self.asked += (far && p.y < axis_y) as u32;
            let side = Vec3::X * off;
            if [p, p - side, p + side].iter().all(|&q| w.view.sees_through(q, off)) {
                self.through += 1;
            } else if far && w.view.depth_at(p).is_some_and(|d| (d - p.y).abs() < OFF_SOON_MM) {
                self.there += 1;
            }
        }
    }

    fn is_still(&self) -> bool {
        self.through >= PROOFS && self.through * 4 >= self.there
    }

    /// Seen where a turning surface should be, again and again: in half of the views it should face at least.
    fn turns(&self) -> bool {
        self.there >= PROOFS && self.through * 5 <= self.there && self.asked <= self.there * 2
    }
}

/// The points of one cell in one window: sums, and the frame and place of the first and the last of them.
#[derive(Debug, Clone, Default)]
struct Sum {
    at: Vec3,
    normal: Vec3,
    n: f32,
    ends: [(usize, Vec3); 2],
}

impl Sum {
    fn add(&mut self, frame: usize, p: Vec3, normal: Vec3) {
        self.at += p;
        self.normal += normal;
        self.n += 1.0;
        self.ends[1] = (frame, p);
    }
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
    frames: Vec<Frame>,
    witnesses: Vec<Witness>,
    /// The pose of the last view asked.
    asked_with: Option<Transform>,
    steady: HashMap<[i32; 3], Steady>,
    /// The parts of a turn ([`NEXT_WINDOW_DEG`] each) the windows saw, one bit each.
    turns_seen: u32,
    /// The cells in front of the axis where something came and went: for each radius and height the
    /// angles, one bit each.
    came: Vec<u64>,
    limit: Option<StillLimit>,
}

/// See the [module docs](self).
#[derive(Debug, Clone, Default)]
pub(crate) struct StillThings {
    stands: Vec<Stand>,
}

impl StillThings {
    /// Takes the next stored frame. Returns the number of the stand it was made from, and from which
    /// radius on ([`beyond`](Self::beyond)) the answer of [`keeps`](Self::keeps) may have changed.
    pub fn observe(&mut self, pose: &Transform, points: &[(Vec3, Vec3)], view: Option<&FreeSpaceView>) -> (u8, Option<f32>) {
        // The newest stand first; one frame placed wrong must not end it for good.
        let n = self.stands.len();
        let known = (n.saturating_sub(3)..n).rev().find(|&i| self.stands[i].axis.is_none() || self.stands[i].fits(pose));
        let i = known.unwrap_or(n);
        // Number 0 is for points that are always shown: also those of a scanner that never stands still.
        let Ok(tag) = u8::try_from(i + 1) else { return (0, None) };
        if i == n {
            self.stands.push(Stand::new());
            // (Only the limit of the older ones is needed any more.)
            if let Some(old) = n.checked_sub(3).map(|old| &mut self.stands[old]) {
                *old = Stand { axis: old.axis, limit: old.limit.take(), ..Stand::new() };
            }
        }
        let changed = self.stands[i].observe(pose, points, view);
        (tag, changed)
    }

    pub fn keeps(&self, tag: u8, p: Vec3) -> bool {
        self.limit(tag).is_none_or(|l| l.keeps(p))
    }

    /// Whether `p` lies further from the axis of stand `tag` than `radius`.
    pub fn beyond(&self, tag: u8, p: Vec3, radius: f32) -> bool {
        self.limit(tag).is_some_and(|l| l.axis.place(p).0 > radius)
    }

    pub fn limit(&self, tag: u8) -> Option<&StillLimit> {
        self.stands.get((tag as usize).wrapping_sub(1))?.limit.as_ref()
    }
}

/// The turn between two poses, degrees.
fn angle_deg(a: &Transform, b: &Transform) -> f32 {
    a.rotation.angle_between(b.rotation).to_degrees()
}

impl Stand {
    fn new() -> Self {
        Self {
            first: None,
            // (The default of a matrix is 1, not 0.)
            lhs: DMat3::ZERO,
            rhs: DVec3::ZERO,
            ups: Vec3::ZERO,
            axis: None,
            turn_deg: 0.0,
            turned: (0.0, 0.0),
            asked_at: 0.0,
            frames: Vec::new(),
            witnesses: Vec::new(),
            asked_with: None,
            steady: HashMap::new(),
            turns_seen: 0,
            came: vec![0; RADII * HEIGHTS],
            limit: None,
        }
    }

    /// Whether the axis is in front of the scanner where it was in the last frames. (On the part it is
    /// where those have it: the poses drift a little over a turn.)
    fn fits(&self, pose: &Transform) -> bool {
        let Some(axis) = self.axis else { return true };
        let now = Axis::mean(self.frames.iter().map(|f| axis.moved(&f.pose))).moved(&pose.inverse());
        now.place(axis.at).0 < AXIS_MOVED_MM && now.up.angle_between(axis.up).to_degrees() < AXIS_TILTED_DEG
    }

    fn observe(&mut self, pose: &Transform, points: &[(Vec3, Vec3)], view: Option<&FreeSpaceView>) -> Option<f32> {
        let first = *self.first.get_or_insert(*pose);
        if self.frames.last().is_some_and(|f| angle_deg(&f.pose, pose) < FRAME_STEP_DEG && f.pose.translation.distance(pose.translation) < FRAME_STEP_MM) {
            return None;
        }
        let was_known = self.axis.is_some();
        self.learn_axis(&first, pose);
        let step = points.len().div_ceil(FRAME_POINTS).max(1);
        self.frames.push(Frame { pose: *pose, points: points.iter().step_by(step).copied().collect(), turn_deg: 0.0 });
        if let Some(axis) = self.axis {
            // (Once the axis is known, the frames before it have their turn too.)
            for i in if was_known { self.frames.len() - 1 } else { 1 }..self.frames.len() {
                self.turn_deg += turn_about(axis.up, &self.frames[i - 1].pose, &self.frames[i].pose);
                self.frames[i].turn_deg = self.turn_deg;
                self.turned = (self.turned.0.min(self.turn_deg), self.turned.1.max(self.turn_deg));
            }
        }
        if let Some(view) = view {
            if self.asked_with.is_none_or(|p| angle_deg(&p, pose) >= VIEW_STEP_DEG) {
                self.asked_with = Some(*pose);
                let w = Witness { pose: *pose, to_sensor: pose.inverse().to_mat4(), view: view.clone() };
                if let Some(axis) = self.axis {
                    self.steady.values_mut().for_each(|s| s.ask(&w, axis.at.y));
                }
                if self.witnesses.len() < MOST_VIEWS {
                    self.witnesses.push(w);
                }
            }
        }
        let axis = self.axis?;
        // Only the last window's points are needed again.
        let from = self.frames.iter().rposition(|f| (f.turn_deg - self.turn_deg).abs() > WINDOW_DEG).map_or(0, |i| i + 1).max(self.frames.len().saturating_sub(64));
        self.frames.drain(..from);
        let span = |frames: &[Frame]| {
            let turns = frames.iter().map(|f| f.turn_deg);
            turns.clone().fold(f32::MIN, f32::max) - turns.fold(f32::MAX, f32::min)
        };
        let turned = span(&self.frames);
        let next = if self.turned.1 - self.turned.0 < WINDOW_DEG { CELL_DEG } else { NEXT_WINDOW_DEG };
        if turned < LEAST_TURN_DEG || (self.turn_deg - self.asked_at).abs() < next {
            return None;
        }
        self.asked_at = self.turn_deg;
        // A scanner that is moved while the axis is still being learned gives one that does not hold.
        if !self.frames.iter().all(|f| self.fits(&f.pose)) {
            *self = Stand { limit: self.limit.take(), ..Stand::new() };
            return None;
        }
        self.window(axis, turned);
        self.set_limit(axis)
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

    /// Finds the cells that held a point nearly all the time in the last frames, and asks every view about
    /// the new ones.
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
        self.turns_seen = self.frames.iter().fold(self.turns_seen, |all, f| all | 1 << (f.turn_deg.rem_euclid(360.0) / NEXT_WINDOW_DEG) as u32);
        let mut sums: HashMap<u32, Sum> = HashMap::new();
        for (i, (f, cells)) in self.frames.iter().zip(&cells).enumerate() {
            for (&(p, normal), &c) in f.points.iter().zip(cells).filter(|(_, c)| **c != u32::MAX) {
                let (c, r) = (c as usize, c as usize / ANGLES / HEIGHTS);
                if r >= r_min && steady(c) {
                    sums.entry(c as u32).or_insert_with(|| Sum { ends: [(i, p); 2], ..Default::default() }).add(i, p, normal);
                } else if facing(c) && (r < r_min || !beside(c).any(|c| held[c].count_ones() * 2 >= seen)) {
                    // (The edge of a still thing flickers.)
                    self.came[c / ANGLES] |= 1 << (c % ANGLES - ANGLES / 4);
                }
            }
        }
        // (In a fixed order: a rebuilt pass must give the same.)
        let mut sums: Vec<_> = sums.into_iter().collect();
        sums.sort_unstable_by_key(|(c, _)| *c);
        for (_, Sum { at, normal, n, ends }) in sums {
            let at = at / n;
            let key = (at / CELL_MM).floor().as_ivec3().to_array();
            if self.steady.contains_key(&key) {
                continue;
            }
            let mut s = Steady { at, normal: normal / n, on_part: ends.map(|(i, p)| (self.frames[i].pose.transform_point3(p), self.frames[i].pose)), through: 0, there: 0, asked: 0 };
            self.witnesses.iter().for_each(|w| s.ask(w, axis.at.y));
            self.steady.insert(key, s);
        }
    }

    fn whole_turn(&self) -> bool {
        self.turns_seen.count_ones() >= (360.0 / NEXT_WINDOW_DEG) as u32 - 1
    }

    /// Steady cells that no view could look through, because there is nothing behind them: they are still
    /// as well when they stand further out than all that was ever seen turning (`turning_mm`) and are no
    /// round thing. That one faces the axis all around, and what is seen of it, or of a piece of it in a
    /// whole turn, lies evenly to both sides of the direction away from the scanner.
    fn outside(&self, axis: &Axis, turning_mm: f32) -> Vec<Vec3> {
        if turning_mm == 0.0 || !self.whole_turn() {
            return Vec::new();
        }
        let mut blocks: HashMap<IVec3, Vec<&Steady>> = HashMap::new();
        for s in self.steady.values().filter(|s| axis.place(s.at).0 > turning_mm + OUTSIDE_MM) {
            blocks.entry(block(s.at)).or_default().push(s);
        }
        let away = (axis.at - axis.up * axis.at.dot(axis.up)).normalize_or(Vec3::Y);
        let across = axis.up.cross(away);
        let mut found = Vec::new();
        while let Some(&start) = blocks.keys().next() {
            let (mut next, mut thing) = (vec![start], Vec::new());
            while let Some(b) = next.pop() {
                if let Some(cells) = blocks.remove(&b) {
                    thing.extend(cells);
                    next.extend(around(b));
                }
            }
            let to_side = |s: &Steady| s.normal.dot(axis.up.cross(s.at - axis.at).normalize_or_zero()).abs() >= NOT_ROUND;
            // At each height: the angles from the direction away from the scanner it is seen between.
            let angle = |p: Vec3| (p - axis.at).dot(across).atan2((p - axis.at).dot(away)).to_degrees();
            let row = |s: &Steady| (axis.place(s.at).1 / CELL_MM / 2.0).floor() as i32;
            let mut ends: HashMap<i32, (f32, f32, Vec3)> = HashMap::new();
            for s in &thing {
                let a = angle(s.at);
                let e = ends.entry(row(s)).or_insert((a, a, s.at));
                *e = (e.0.min(a), e.1.max(a), if a.abs() > angle(e.2).abs() { s.at } else { e.2 });
            }
            let uneven: HashSet<i32> = ends.into_iter().filter(|(_, (from, to, end))| {
                let mirrored = *end - 2.0 * across * (*end - axis.at).dot(across);
                (from + to).abs() > 2.0 * EVEN_DEG && self.witnesses.iter().filter(|w| w.view.is_open(mirrored, OFF_LATER_MM)).count() >= PROOFS as usize
            }).map(|(row, _)| row).collect();
            let round = |s: &&&Steady| !s.is_still() && !to_side(s) && !uneven.contains(&row(s));
            let odd = thing.len() - thing.iter().filter(round).count();
            if odd >= TOGETHER && odd * 4 >= thing.len() {
                found.extend(thing.iter().map(|s| s.at));
            }
        }
        found
    }

    /// Works out the limit; says from which radius on it is another one.
    fn set_limit(&mut self, axis: Axis) -> Option<f32> {
        let mut still: HashMap<IVec3, usize> = HashMap::new();
        for s in self.steady.values().filter(|s| s.is_still()) {
            *still.entry(block(s.at)).or_default() += 1;
        }
        let together = |s: &Steady| around(block(s.at)).filter_map(|b| still.get(&b)).sum::<usize>();
        let mut nearest = vec![f32::INFINITY; HEIGHTS];
        let mut turning = vec![0.0f32; HEIGHTS];
        let away = axis.at - axis.up * axis.at.dot(axis.up);
        for s in self.steady.values() {
            let (r, h) = axis.place(s.at);
            let Some(h) = height_cell(h) else { continue };
            // (Only in front of the axis: behind it a flat board looks round where it is nearest.)
            if s.turns() && (s.at - axis.at).dot(away) < 0.0 {
                turning[h] = turning[h].max(r + CELL_MM);
            } else if s.is_still() && together(s) >= TOGETHER {
                nearest[h] = nearest[h].min(r);
            }
        }
        // The furthest thing in front of the axis that came and went, at each height. What turns does so at
        // many angles; the badly seen edge of a still thing only where that stands.
        let passing: Vec<f32> = (0..HEIGHTS).map(|h| {
            let at = |r: usize| (r.saturating_sub(1)..(r + 2).min(RADII)).flat_map(|r| (h.saturating_sub(1)..(h + 2).min(HEIGHTS)).map(move |h| r * HEIGHTS + h)).fold(0, |all, c| all | self.came[c]);
            let furthest = (0..RADII).rev().find(|&r| self.came[r * HEIGHTS + h] != 0 && (!self.whole_turn() || at(r).count_ones() >= PASSES));
            furthest.map_or(0.0, |r| (r + 1) as f32 * CELL_MM)
        }).collect();
        for at in self.outside(&axis, turning.iter().chain(&passing).copied().fold(0.0, f32::max)) {
            let (r, h) = axis.place(at);
            if let Some(h) = height_cell(h) {
                nearest[h] = nearest[h].min(r);
            }
        }
        // The poses are not perfect: neither is the axis they give, nor do they all have it in one place.
        let axes: Vec<Axis> = self.witnesses.iter().map(|w| axis.moved(&w.pose)).collect();
        if axes.is_empty() {
            return None;
        }
        let mean = Axis::mean(axes.iter().copied());
        let spread = (axes.iter().map(|a| mean.place(a.at).0.powi(2)).sum::<f32>() / axes.len() as f32).sqrt();
        let turned = (self.turned.1 - self.turned.0).min(180.0).to_radians();
        let doubt = spread + 0.5 / (0.5 * turned).sin();
        let radius_mm: Vec<f32> = (0..HEIGHTS)
            .map(|h| {
                let near = h.saturating_sub(HEIGHT_REACH)..(h + HEIGHT_REACH + 1).min(HEIGHTS);
                let limit = nearest[near].iter().copied().fold(f32::INFINITY, f32::min) - CLEARANCE_MM;
                // What was seen turning belongs to the part, and what comes and goes may.
                limit.max(turning[h]).max(passing[h]) + doubt
            })
            .collect();
        let limit = StillLimit { axis: mean, radius_mm };
        let before = self.limit.as_ref().map_or(f32::INFINITY, StillLimit::nearest);
        let from = limit.nearest().min(before);
        if from == f32::INFINITY || self.limit.as_ref().is_some_and(|l| l.is_like(&limit)) {
            return None;
        }
        self.limit = Some(limit);
        Some(from)
    }
}

/// The block of [`TOGETHER_MM`] a place is in, and the blocks around one. (Cells far from the axis are
/// some 12 mm wide.)
fn block(p: Vec3) -> IVec3 {
    (p / TOGETHER_MM).floor().as_ivec3()
}

fn around(b: IVec3) -> impl Iterator<Item = IVec3> {
    (0..27).map(move |n| b + IVec3::new(n / 9, n / 3 % 3, n % 3) - 1)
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
