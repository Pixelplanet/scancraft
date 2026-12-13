//! Static scenery in a turntable pass (docs/reports/2026-12-12-codex-feedback.md, round 4).
//!
//! With the scanner held still the table, a wall or a box beside the turntable stay where they are
//! while the turntable turns. A point of the model that does not move with the turntable but stays
//! in the table frame while the turntable turns on is static: fused into the object frame it
//! smears into rings and ghost layers. [`Watch`] keeps, for every voxel of the table frame, the
//! turntable angles (bins of 10 degrees) at which stripe points fell into it. A point is static when
//!
//! * its voxel was hit at three or more angles, one of them at least 30 degrees away from the
//!   point's own (a part passing through a voxel stays a few degrees only), and at 60 % of all the
//!   angles the turn has visited (and at seven at least; nine, 80 degrees, must have been seen): scenery is there whenever the stripe looks at it,
//!   while a copy of a symmetric or wide part arrives in the voxel at a few angles only, and
//! * the turn, seen at the point's distance from the axis, moved it at least 8 mm (a point at the
//!   axis sweeps nothing, there is no evidence), and
//! * it lies outside the circle that holds the turning markers (the platter and the part are
//!   inside it; a part that is a surface of revolution about the axis cannot be told from scenery
//!   by motion and is kept).
//!
//! Nothing here cuts by the position of the markers: that circle only ever exempts. Points are
//! held back (a turn of 40 degrees, and at least nine angles seen; at most [`HOLD_MAX_FRAMES`] frames) so that the first frames
//! meet the evidence of the later ones before they are fused; undecided points are kept.

use scancraft_core::{Point3D, PointCloud, Transform};
use glam::{Vec2, Vec3};
use std::collections::{HashMap, VecDeque};
use std::hash::{BuildHasherDefault, Hasher};

const BINS: u32 = 36;
const BIN_RAD: f32 = std::f32::consts::TAU / BINS as f32;
const VOXEL_MM: f32 = 4.0;
/// Angular distance (bins) the evidence must span: 4 bins are at least 30 degrees.
const FAR_BINS: u32 = 4;
const MIN_BINS: u32 = 3;
const MIN_SWEEP_MM: f32 = 8.0;
/// Scenery is there whenever the stripe looks at it, at every angle the turn has visited (a wall
/// the part hides for a while still passes); a part, or a copy of it that arrives after a half or
/// quarter turn (a bar, a box, a wide flat face), is in a voxel at a few angles only. The voxel must
/// have been hit at this share of the visited angles (an unoccluded wall: all of them) ...
const MIN_SHARE: f32 = 0.6;
/// ... and at this many angles at least (70 degrees: a flat face 80 mm wide at 100 mm from the
/// axis stays in a voxel over 6 angles; with the share alone it looked static while few angles had
/// been visited), ...
const MIN_HITS: u32 = 7;
/// ... and nothing is judged before this many angles (80 degrees) were visited.
const MIN_VISITED: usize = 9;
/// Stickers sit inside the surface they are on: this much further out is still the platter or the part.
const EXEMPT_MARGIN_MM: f32 = 15.0;
/// A frame is held until the turntable has turned this much since it (radians, more than the evidence's
/// 30 degrees), ...
const HOLD_TURN_RAD: f32 = 40.0 * std::f32::consts::PI / 180.0;
/// ... or this many frames or points are held (a turntable that stands still or turns very slowly;
/// a USB laser pass runs at 100 frames a second, so the limit is generous, 800 000 points are 38 MB).
pub(crate) const HOLD_MAX_FRAMES: usize = 600;
const HOLD_MAX_POINTS: usize = 800_000;
/// Evidence cells kept at most (about 40 MB); more start the evidence again.
const MAX_CELLS: usize = 1_500_000;

#[derive(Default)]
pub(crate) struct CellHasher(u64);

impl Hasher for CellHasher {
    fn finish(&self) -> u64 {
        // splitmix64: the packed voxel coordinates differ in few bits.
        let mut z = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn write(&mut self, bytes: &[u8]) {
        for b in bytes {
            self.0 = (self.0 << 8) ^ *b as u64;
        }
    }

    fn write_u64(&mut self, x: u64) {
        self.0 = x;
    }
}

type Cells = HashMap<u64, u64, BuildHasherDefault<CellHasher>>;

fn key(c: [i32; 3]) -> u64 {
    const M: u64 = (1 << 21) - 1;
    (c[0] as u64 & M) | (c[1] as u64 & M) << 21 | (c[2] as u64 & M) << 42
}

/// Wraps an angle to (-pi, pi].
fn wrap(a: f32) -> f32 {
    let t = std::f32::consts::TAU;
    let w = a.rem_euclid(t);
    if w > std::f32::consts::PI { w - t } else { w }
}

/// Stripe points of one frame that passed the judgement: to be fused at the frame's own pose.
#[derive(Debug, Clone)]
pub struct HeldLines {
    /// The frame's points, in its sensor frame.
    pub cloud: PointCloud,
    /// Marker world <- sensor of that frame.
    pub pose: Transform,
    /// The frame's index.
    pub frame: u64,
}

/// Points of one frame, waiting for the evidence of the frames that follow.
struct Held {
    points: Vec<Point3D>,
    /// The same points in the table frame.
    table: Vec<Vec3>,
    pose: Transform,
    frame: u64,
    bin: u32,
    phi: f32,
}

pub(crate) struct Watch {
    cells: Cells,
    /// Table <- object frame at the first frame, inverted.
    anchor_inv: Transform,
    /// Turntable axis direction in the table frame (the plane's normal until the turn shows it).
    normal: Vec3,
    dir_sum: Vec3,
    /// Turn since the first frame (radians, wrapped).
    phi: f32,
    bin: u32,
    /// A point of the axis (the one nearest the origin), once the turn measured it.
    axis: Option<Vec3>,
    axis_weight: f32,
    /// Largest distance of a turning marker from the axis, plus a margin.
    exempt: f32,
    /// Table <- object frame at the first frame seen at each turntable angle (a measurement).
    bin_poses: [Option<Transform>; BINS as usize],
    anchor: Transform,
    held: VecDeque<Held>,
    held_points: usize,
}

impl Watch {
    /// `anchor`: table <- object frame at the first fixed frame; `normal`: the turntable's axis.
    pub(crate) fn new(anchor: Transform, normal: Vec3) -> Self {
        let normal = normal.normalize_or(Vec3::Z);
        Self {
            cells: Cells::default(),
            anchor_inv: anchor.inverse(),
            normal,
            dir_sum: Vec3::ZERO,
            phi: 0.0,
            bin: 0,
            axis: None,
            axis_weight: 0.0,
            exempt: 0.0,
            bin_poses: [None; BINS as usize],
            anchor,
            held: VecDeque::new(),
            held_points: 0,
        }
    }

    /// A new fixed frame: `to_table` is table <- object now, `markers` the turning markers (object frame).
    pub(crate) fn begin_frame(&mut self, to_table: &Transform, markers: impl Iterator<Item = Vec3>) {
        let m = crate::compose(to_table, &self.anchor_inv);
        let q = if m.rotation.w < 0.0 { -m.rotation } else { m.rotation };
        let vec = Vec3::new(q.x, q.y, q.z);
        let half = vec.length();
        // The axis is the axis of the turn so far, once it is large enough to tell (the plane's
        // normal, which the first guess uses, can be off by tens of degrees for a few stripes).
        if half > 0.1 {
            let a = vec / half;
            let a = if self.dir_sum == Vec3::ZERO || a.dot(self.dir_sum) >= 0.0 { a } else { -a };
            self.dir_sum += a * half * half;
            self.normal = self.dir_sum.normalize();
        }
        let theta = wrap(2.0 * f32::atan2(vec.dot(self.normal), q.w));
        self.phi = theta;
        self.bin = ((theta.rem_euclid(std::f32::consts::TAU) / BIN_RAD) as u32).min(BINS - 1);
        self.bin_poses[self.bin as usize].get_or_insert(*to_table);
        // A point of the axis: the fixed point of the turn, (I - R) x = t across the axis.
        let (s, c) = theta.sin_cos();
        let det = 2.0 - 2.0 * c;
        if det > 0.06 {
            let u = self.normal.any_orthonormal_vector();
            let v = self.normal.cross(u);
            let t = Vec2::new(m.translation.dot(u), m.translation.dot(v));
            let x = Vec2::new((1.0 - c) * t.x - s * t.y, s * t.x + (1.0 - c) * t.y) / det;
            let x = u * x.x + v * x.y;
            let total = self.axis_weight + det;
            self.axis = Some(self.axis.map_or(x, |a| (a * self.axis_weight + x * det) / total));
            self.axis_weight = total;
        }
        if self.axis.is_some() {
            let far = markers.map(|p| self.radial_of(to_table.transform_point3(p))).fold(0.0f32, f32::max);
            self.exempt = far + EXEMPT_MARGIN_MM;
        }
    }

    fn radial_of(&self, t: Vec3) -> f32 {
        let d = t - self.axis.unwrap_or_default();
        (d - self.normal * d.dot(self.normal)).length()
    }

    /// Distance of a table-frame point from the turntable axis, once it is known.
    pub(crate) fn radial(&self, t: Vec3) -> Option<f32> {
        self.axis.map(|_| self.radial_of(t))
    }

    /// Distinct turntable angles (bins) seen so far.
    fn visited(&self) -> usize {
        self.bin_poses.iter().flatten().count()
    }

    pub(crate) fn bin(&self) -> u32 {
        self.bin
    }

    fn cell(t: Vec3) -> [i32; 3] {
        [(t.x / VOXEL_MM).floor() as i32, (t.y / VOXEL_MM).floor() as i32, (t.z / VOXEL_MM).floor() as i32]
    }

    pub(crate) fn insert(&mut self, t: Vec3, bin: u32) {
        if self.cells.len() >= MAX_CELLS {
            log::warn!("scenery evidence: {MAX_CELLS} cells reached, the evidence starts again");
            self.cells.clear();
        }
        *self.cells.entry(key(Self::cell(t))).or_default() |= 1 << bin;
    }

    /// The angles at which the eight voxels around `t` were hit.
    fn mask_near(&self, t: Vec3) -> u64 {
        let f = t / VOXEL_MM - Vec3::splat(0.5);
        let base = [f.x.floor() as i32, f.y.floor() as i32, f.z.floor() as i32];
        let mut mask = 0;
        for i in 0..8 {
            let c = [base[0] + (i & 1), base[1] + (i >> 1 & 1), base[2] + (i >> 2 & 1)];
            if let Some(m) = self.cells.get(&key(c)) {
                mask |= m;
            }
        }
        mask
    }

    /// True if the point of the table frame `t`, hit at turntable angle `bin`, stays where it is
    /// while the turntable turns (see the module docs). Undecided is false.
    pub(crate) fn is_static(&self, t: Vec3, bin: u32) -> bool {
        let Some(r) = self.radial(t) else { return false };
        if r <= self.exempt {
            return false;
        }
        let mask = self.mask_near(t);
        let visited = self.visited();
        let hits = mask.count_ones();
        if hits < MIN_BINS.max(MIN_HITS) || visited < MIN_VISITED || (hits as f32) < MIN_SHARE * visited as f32 {
            return false;
        }
        let far = (0..BINS).filter(|b| mask >> b & 1 == 1).map(|b| {
            let d = b.abs_diff(bin);
            d.min(BINS - d)
        }).max().unwrap_or(0);
        far >= FAR_BINS && r * (far - 1) as f32 * BIN_RAD >= MIN_SWEEP_MM
    }

    /// Takes a frame's points (object-frame positions, table-frame positions) into the evidence
    /// and holds them back.
    pub(crate) fn hold(&mut self, points: Vec<Point3D>, table: Vec<Vec3>, pose: Transform, frame: u64) {
        let bin = self.bin;
        for t in &table {
            self.insert(*t, bin);
        }
        self.held_points += points.len();
        self.held.push_back(Held { points, table, pose, frame, bin, phi: self.phi });
    }

    /// Takes the evidence of a frame without holding it (a frame that will not be fused).
    pub(crate) fn observe_only(&mut self, table: &[Vec3]) {
        let bin = self.bin;
        for t in table {
            self.insert(*t, bin);
        }
    }

    /// The held frames that have waited long enough (all of them with `all`), cut by `keep`
    /// (the plane and safety bounds) and by the motion test.
    pub(crate) fn release(&mut self, all: bool, keep: impl Fn(Vec3, Option<f32>) -> bool) -> Vec<HeldLines> {
        let mut out = Vec::new();
        while let Some(front) = self.held.front() {
            // Held until the turn since the frame is long enough and the evidence spans enough angles
            // to judge at all (the first frames of a pass wait longer), or the limits are reached.
            let waited = (wrap(self.phi - front.phi).abs() >= HOLD_TURN_RAD && self.visited() >= MIN_VISITED) || self.held.len() > HOLD_MAX_FRAMES || self.held_points > HOLD_MAX_POINTS;
            if !(all || waited) {
                break;
            }
            let h = self.held.pop_front().expect("checked");
            self.held_points -= h.points.len();
            let points: Vec<Point3D> = h.points.iter().zip(&h.table)
                .filter(|(_, t)| keep(**t, self.radial(**t)) && !self.is_static(**t, h.bin)).map(|(p, _)| *p).collect();
            out.push(HeldLines { cloud: PointCloud::from_points(points), pose: h.pose, frame: h.frame });
        }
        out
    }

    /// A measurement of fused object-frame points (see [`SceneryReport`]); `plane` is the table
    /// plane (normal, offset) in the table frame.
    pub(crate) fn report(&self, points: &[Vec3], plane: (Vec3, f32)) -> SceneryReport {
        // Height above the table plane in the object frame: n . (A0 q) - offset.
        let n = plane.0;
        let n_o = self.anchor.rotation.inverse() * n;
        let base = n.dot(self.anchor.translation) - plane.1;
        let below = points.iter().filter(|q| n_o.dot(**q) + base < 0.0).count();
        let poses: Vec<(u32, Transform)> = self.bin_poses.iter().enumerate().filter_map(|(b, p)| p.map(|p| (b as u32, p))).collect();
        let is_static = |q: Vec3| poses.iter().any(|(bin, a)| self.is_static(a.transform_point3(q), *bin));
        SceneryReport {
            points: points.len(),
            below_table: below,
            static_in_table_frame: points.iter().filter(|q| is_static(**q)).count(),
            turn_deg: self.phi.to_degrees(),
            angles_seen: poses.len(),
            axis_known: self.axis.is_some(),
        }
    }
}

/// What a finished (or replayed) turntable laser pass holds that it should not
/// ([`crate::PassPipeline::scenery_report`]).
#[derive(Debug, Clone, PartialEq)]
pub struct SceneryReport {
    /// Points measured.
    pub points: usize,
    /// Points under the table plane (no margin).
    pub below_table: usize,
    /// Points that, at some turntable angle of the pass, lie where the evidence says something
    /// static is (what the crop would have dropped there): scenery fused into the object frame.
    pub static_in_table_frame: usize,
    /// The last turn angle measured, degrees.
    pub turn_deg: f32,
    /// Distinct 10-degree turntable angles the pass visited.
    pub angles_seen: usize,
    pub axis_known: bool,
}
