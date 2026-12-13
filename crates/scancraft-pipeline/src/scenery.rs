//! Static scenery in a turntable pass (docs/reports/2026-12-12-codex-feedback.md, rounds 4 and 5).
//!
//! The turntable turns, the table, a wall or a box beside it do not. Fused into the object frame a
//! static surface smears into rings and ghost layers; the part and the platter must never be cut
//! ("when in doubt, keep"). [`Watch`] judges every stripe point from **its own observations**, in
//! two frames:
//!
//! * the **table frame** (the sensor frame at region time, through the table stickers' motion):
//!   a 4 mm voxel map holds, per voxel, the turntable angles (bins of 10 degrees) at which stripe
//!   points hit it (`hit`) and those at which a ray passed through it to something farther
//!   (`free`, carved from the camera to every third point, not within [`CARVE_MARGIN_MM`] of the
//!   hit);
//! * the **object frame** (the fused model's frame, each frame's own marker pose): a second map of
//!   hit angles. A point of the part lands in the same object voxel whenever it is seen again (a
//!   moving scanner sees it from many angles), a static point lands in a new one each time.
//!
//! A point is **static** only if all of these hold:
//!
//! 1. its table voxel was hit at three or more angles, one at least [`MIN_FAR_BINS`] (80 degrees)
//!    from the point's own, and the turn moved it at least 8 mm (`r * (far - 1) * 10 degrees`: points
//!    at the axis sweep nothing and are kept);
//! 2. it is **not consistent in the object frame**: its object voxel was not hit at three or more
//!    angles spread over 40 degrees or more (a part seen from several sides, a surface of
//!    revolution seen by a moving stripe);
//! 3. it is **persistent**: the voxel was seen empty (a ray went through it) at no more than a
//!    quarter as many angles as it was hit. A part that turns through the voxel leaves it empty
//!    again, scenery never does (this replaces the 60 % share of all visited angles of round 4: a
//!    wall the part hides for most of the turn is persistent too, it is just not seen);
//! 4. **the surface is not confirmed to be one of revolution**: a disc, a flange, a cylinder wall,
//!    the platter and the table top are surfaces of revolution about the axis: fused into the
//!    object frame they come out right, and one stripe cannot tell them from a wall. The ring a
//!    point sweeps (same distance from the axis and height, 4 mm buckets) is looked at: hits on it
//!    in [`RING_MIN_RUNS`] or more separate places (12 degree sectors) say the surface goes round, and
//!    the point is kept. A plane wall meets a ring in two places at most (a mirror pair).
//!
//! Everything else is kept; points with too little evidence (fewer than three angles, or none
//! 80 degrees away) or that scenery and a surface of revolution share are **undecided**: kept and
//! counted ([`SceneryCounts`]), never dropped.
//!
//! Frames are held back until the turntable has turned [`HOLD_TURN_RAD`] since them and the evidence
//! reaches [`MIN_FAR_BINS`] from their angle (or [`HOLD_MAX_FRAMES`] / [`HOLD_MAX_POINTS`] are
//! held), then judged by all the evidence collected so far and fused at their own pose.

use glam::{Vec2, Vec3};
use scancraft_core::{Point3D, PointCloud, Transform};
use std::collections::{HashMap, VecDeque};
use std::hash::{BuildHasherDefault, Hasher};

#[doc(hidden)]
pub static DEBUG_STATIC: std::sync::Mutex<Vec<(Vec3, u32, u32, u32, u32)>> = std::sync::Mutex::new(Vec::new());

const BINS: u32 = 36;
const BIN_RAD: f32 = std::f32::consts::TAU / BINS as f32;
const VOXEL_MM: f32 = 4.0;
const MIN_BINS: u32 = 3;
/// Evidence must reach this many bins (120 degrees) from the point's own angle to judge it: a part
/// that is wide near the axis stays in a voxel for 80 degrees and more, and until it has left, the
/// voxel looks as persistent as scenery.
const MIN_FAR_BINS: u32 = 12;
/// Points this close to the axis are never judged: they sweep little, the top of a part standing
/// on the axis is a small disc a fixed stripe cannot confirm, and the object frame cannot tell them
/// from the part either.
const AXIS_KEEP_MM: f32 = 30.0;
const MIN_SWEEP_MM: f32 = 8.0;
/// Object-frame evidence that makes a point part of the object: hits at three separate runs of
/// angles (a wall's mirror image in the object frame is one more, never two), 40 degrees apart.
const OBJECT_FAR_BINS: u32 = 4;
const OBJECT_MIN_RUNS: u32 = 3;
/// ... or a point that stays in one object-frame voxel over this many consecutive angles (a plane
/// wall crosses a voxel of the object frame in a few degrees, never in 90).
const OBJECT_LONG_RUN: u32 = 9;
/// A voxel is persistent if it was seen empty at no more than 1 / `FREE_RATIO` as many angles as it
/// was hit.
const FREE_RATIO: u32 = 4;
/// Free space is carved along the ray from the camera, not nearer than this to the hit (a surface
/// seen at 20 degrees or more is clear of the ray's voxels by then; nearer the hit, voxels of the
/// surface itself would be marked empty; a part low over the platter has air only this close to it): ...
const CARVE_MARGIN_MM: f32 = 12.0;
/// ... and over this length, ...
const CARVE_LEN_MM: f32 = 160.0;
/// ... for every third point of a frame (neighbours share their voxels).
const CARVE_EVERY: usize = 3;
/// Azimuth sectors of the ring index (12 degrees each).
const RING_SECTORS: usize = 30;
/// A ring is one of revolution when hits on it (one bucket each way) lie in this many separate
/// runs of sectors (a plane wall gives two at most, a mirror pair) ...
const RING_MIN_RUNS: u32 = 3;
/// ... in this many sectors altogether.
const RING_MIN_SECTORS: u32 = 3;
/// The ring index is rebuilt from the voxel map every this many frames (the axis moves while the
/// turn is short).
const RING_REBUILD_FRAMES: u64 = 25;
/// Safety circle: nothing inside the turning markers' farthest distance from the axis plus this
/// margin is judged static. A part that is round about the axis (a box, a ring of pegs) is in a
/// voxel for most of the turn, is seen empty only where the surface behind it is within a few
/// millimetres, and one stripe cannot confirm its ring: the round-5 tests with a box part and with
/// the platter top lost 5 points of coverage and 6 000 platter points without it. Scenery inside
/// the circle is kept (the Clean tools remove it); beyond it only what the evidence proves static
/// goes.
const EXEMPT_MARGIN_MM: f32 = 15.0;
/// A frame is held until the turntable has turned this much since it (radians), ...
const HOLD_TURN_RAD: f32 = 40.0 * std::f32::consts::PI / 180.0;
/// ... or this many frames or points are held (a turntable that stands still or turns very slowly;
/// a USB laser pass runs at 100 frames a second, so the limit is generous, 800 000 points are 38 MB).
/// Frames released by a limit are judged by the evidence there is, not skipped.
pub(crate) const HOLD_MAX_FRAMES: usize = 600;
const HOLD_MAX_POINTS: usize = 800_000;
/// Evidence cells kept at most in each of the two maps (about 25 MB each); more start the evidence
/// again from the frames that are held.
const MAX_CELLS: usize = 1_000_000;
/// Points a [`SceneryReport`] judges at most (it is a measurement, not a hot path).
const REPORT_SAMPLE: usize = 20_000;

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

/// Angles at which a table voxel was hit and at which it was seen empty.
#[derive(Clone, Copy, Default)]
struct Cell {
    hit: u64,
    free: u64,
}

type Cells = HashMap<u64, Cell, BuildHasherDefault<CellHasher>>;
type Masks = HashMap<u64, u64, BuildHasherDefault<CellHasher>>;

fn key(c: [i32; 3]) -> u64 {
    const M: u64 = (1 << 21) - 1;
    (c[0] as u64 & M) | (c[1] as u64 & M) << 21 | (c[2] as u64 & M) << 42
}

/// The voxel of a [`key`].
fn unkey(k: u64) -> [i32; 3] {
    const M: u64 = (1 << 21) - 1;
    let f = |v: u64| if v >= 1 << 20 { v as i64 - (1 << 21) } else { v as i64 } as i32;
    [f(k & M), f(k >> 21 & M), f(k >> 42 & M)]
}

/// Wraps an angle to (-pi, pi].
fn wrap(a: f32) -> f32 {
    let t = std::f32::consts::TAU;
    let w = a.rem_euclid(t);
    if w > std::f32::consts::PI { w - t } else { w }
}

/// Largest circular distance (bins) of a bin in `mask` from `bin`.
fn far_of(mask: u64, bin: u32) -> u32 {
    (0..BINS).filter(|b| mask >> b & 1 == 1).map(|b| {
        let d = b.abs_diff(bin);
        d.min(BINS - d)
    }).max().unwrap_or(0)
}

/// Number of runs of consecutive set bits in the `n` low bits of `mask`, read round the circle.
fn runs(mask: u64, n: u32) -> u32 {
    let full = if n >= 64 { u64::MAX } else { (1u64 << n) - 1 };
    let mask = mask & full;
    if mask == full {
        return 1;
    }
    // A run starts at every set bit whose predecessor (round the circle) is clear.
    let prev = (mask << 1 | mask >> (n - 1)) & full;
    (mask & !prev).count_ones()
}

/// Length of the longest run of consecutive set bits in the `n` low bits of `mask`, round the circle.
fn longest_run(mask: u64, n: u32) -> u32 {
    let full = if n >= 64 { u64::MAX } else { (1u64 << n) - 1 };
    let mut m = mask & full;
    if m == full {
        return n;
    }
    let mut best = 0;
    while m != 0 {
        // Erode until nothing is left: the number of rounds is the longest run.
        m &= (m << 1 | m >> (n - 1)) & full;
        best += 1;
    }
    best
}

fn cell_of(t: Vec3) -> [i32; 3] {
    [(t.x / VOXEL_MM).floor() as i32, (t.y / VOXEL_MM).floor() as i32, (t.z / VOXEL_MM).floor() as i32]
}

/// The eight voxels around `t` (the 2x2x2 whose centres are nearest).
fn near_cells(t: Vec3) -> [[i32; 3]; 8] {
    let f = t / VOXEL_MM - Vec3::splat(0.5);
    let base = [f.x.floor() as i32, f.y.floor() as i32, f.z.floor() as i32];
    std::array::from_fn(|i| [base[0] + (i & 1) as i32, base[1] + (i >> 1 & 1) as i32, base[2] + (i >> 2 & 1) as i32])
}

/// What the evidence says about one stripe point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Verdict {
    /// Stays where it is while the turntable turns, and cannot be part of the turning surface.
    Static,
    /// Kept: evidence that it turns, or nothing to judge by (at the axis).
    Keep(KeepWhy),
    /// Kept for lack of evidence (too few angles, or scenery and a surface of revolution cannot be
    /// told apart): counted, never dropped.
    Undecided(UndecidedWhy),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum KeepWhy {
    /// At the axis the turn sweeps less than 8 mm.
    AtAxis,
    /// Its object-frame voxel was hit at several angles.
    ObjectFrame,
    /// Inside the turning markers' reach (see [`EXEMPT_MARGIN_MM`]).
    MarkerReach,
    /// Its table voxel was seen empty at times: something turns through it.
    NotPersistent,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum UndecidedWhy {
    /// Axis unknown, fewer than three angles, or none 80 degrees away.
    Evidence,
    /// Persistent and static-looking, but the ring says it may be a surface of revolution.
    Revolution,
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

/// How the stripe points of a pass were judged ([`crate::PassPipeline::scenery_counts`]).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SceneryCounts {
    /// Points dropped as static scenery.
    pub dropped_static: u64,
    /// Points kept although nothing proved them part of the turning object: too little evidence
    /// (a pause or stop early in the turn, a limit that released frames early, a step turntable
    /// with big steps) or a surface that scenery and a surface of revolution share.
    pub kept_undecided: u64,
    /// Points kept with evidence that they turn (`kept_object`, `kept_not_persistent`) or that
    /// nothing could be judged (`kept_at_axis`).
    pub kept_judged: u64,
    /// Of the undecided points: too little evidence ...
    pub undecided_evidence: u64,
    /// ... and a surface that may be one of revolution (a disc, a cylinder, the table top).
    pub undecided_revolution: u64,
    /// Of the judged ones: kept for their object-frame hits, because something turns through their
    /// table voxel, and at the axis.
    pub kept_object: u64,
    pub kept_not_persistent: u64,
    /// ... inside the turning markers' reach (the safety circle).
    pub kept_marker_reach: u64,
    pub kept_at_axis: u64,
    /// Times the evidence was started again at its size limit.
    pub evidence_resets: u32,
}

/// Points of one frame, waiting for the evidence of the frames that follow.
struct Held {
    points: Vec<Point3D>,
    /// The same points in the table frame.
    table: Vec<Vec3>,
    pose: Transform,
    to_table: Transform,
    frame: u64,
    bin: u32,
    phi: f32,
}

pub(crate) struct Watch {
    cells: Cells,
    /// Object-frame voxels, with the angles at which a point was put into them.
    obj: Masks,
    /// Azimuth sectors of the table-frame hits, by (distance from the axis, height along it) in 4 mm buckets.
    ring: HashMap<(i32, i32), u32>,
    ring_axis: Option<(Vec3, Vec3)>,
    frames: u64,
    ring_frame: u64,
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
    /// Table <- object frame at the first frame seen at each turntable angle (a measurement).
    bin_poses: [Option<Transform>; BINS as usize],
    anchor: Transform,
    held: VecDeque<Held>,
    held_points: usize,
    counts: SceneryCounts,
    /// How far from the axis the turning markers reach, plus the margin.
    marker_reach: f32,
    dbg: [u64; 8],
}

impl Drop for Watch {
    fn drop(&mut self) {
        if std::env::var_os("SCENERY_DEBUG").is_some() {
            eprintln!("  outer points (r>140): static {} | evidence {} revolution {} | axis {} object {} notpersist {} | other {}", self.dbg[0], self.dbg[1], self.dbg[2], self.dbg[3], self.dbg[4], self.dbg[5], self.dbg[6]);
        }
    }
}

impl Watch {
    /// `anchor`: table <- object frame at the first fixed frame; `normal`: the turntable's axis.
    pub(crate) fn new(anchor: Transform, normal: Vec3) -> Self {
        let normal = normal.normalize_or(Vec3::Z);
        Self {
            cells: Cells::default(),
            obj: Masks::default(),
            ring: HashMap::new(),
            ring_axis: None,
            frames: 0,
            ring_frame: 0,
            anchor_inv: anchor.inverse(),
            normal,
            dir_sum: Vec3::ZERO,
            phi: 0.0,
            bin: 0,
            axis: None,
            axis_weight: 0.0,
            bin_poses: [None; BINS as usize],
            anchor,
            held: VecDeque::new(),
            held_points: 0,
            counts: SceneryCounts::default(),
            marker_reach: 0.0,
            dbg: [0; 8],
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
            let reach = markers.map(|m| self.radial_of(to_table.transform_point3(m))).fold(0.0f32, f32::max);
            self.marker_reach = reach + EXEMPT_MARGIN_MM;
        }
        self.frames += 1;
        self.refresh_ring();
    }

    fn radial_of(&self, t: Vec3) -> f32 {
        let d = t - self.axis.unwrap_or_default();
        (d - self.normal * d.dot(self.normal)).length()
    }

    /// Distance of a table-frame point from the turntable axis, once it is known.
    pub(crate) fn radial(&self, t: Vec3) -> Option<f32> {
        self.axis.map(|_| self.radial_of(t))
    }

    pub(crate) fn bin(&self) -> u32 {
        self.bin
    }

    pub(crate) fn counts(&self) -> SceneryCounts {
        self.counts
    }

    /// Frames waiting for their evidence, and their points.
    pub(crate) fn held(&self) -> (usize, usize) {
        (self.held.len(), self.held_points)
    }

    fn ring_bucket(&self, t: Vec3) -> (i32, i32) {
        ((self.radial_of(t) / VOXEL_MM).floor() as i32, (t.dot(self.normal) / VOXEL_MM).floor() as i32)
    }

    /// The azimuth sector of `t` about the axis.
    fn sector(&self, t: Vec3) -> u32 {
        let u = self.normal.any_orthonormal_vector();
        let v = self.normal.cross(u);
        let d = t - self.axis.unwrap_or_default();
        let a = d.dot(v).atan2(d.dot(u)).rem_euclid(std::f32::consts::TAU);
        ((a / std::f32::consts::TAU * RING_SECTORS as f32) as usize).min(RING_SECTORS - 1) as u32
    }

    /// Rebuilds the ring index from the voxel map now and then: the axis estimate moves while the
    /// turn is short.
    fn refresh_ring(&mut self) {
        let Some(axis) = self.axis else { return };
        let moved = self.ring_axis.is_none_or(|(a, n)| a.distance(axis) > 2.0 || n.dot(self.normal) < 0.9995);
        if !moved && self.frames - self.ring_frame < RING_REBUILD_FRAMES {
            return;
        }
        self.ring_axis = Some((axis, self.normal));
        self.ring_frame = self.frames;
        let mut ring = std::mem::take(&mut self.ring);
        ring.clear();
        for (k, c) in &self.cells {
            if c.hit != 0 {
                let [x, y, z] = unkey(*k);
                let centre = (Vec3::new(x as f32, y as f32, z as f32) + Vec3::splat(0.5)) * VOXEL_MM;
                *ring.entry(self.ring_bucket(centre)).or_default() |= 1 << self.sector(centre);
            }
        }
        self.ring = ring;
    }

    /// True if hits on the ring of `t` (same distance from the axis and height, any azimuth) say the
    /// surface goes round the axis: a surface of revolution, fused right whether it turns or not.
    fn ring_goes_round(&self, t: Vec3) -> bool {
        let (r, z) = self.ring_bucket(t);
        let mut mask = 0u32;
        for dr in -1..=1 {
            for dz in -1..=1 {
                mask |= self.ring.get(&(r + dr, z + dz)).copied().unwrap_or(0);
            }
        }
        // A plane wall meets a ring in two places at most (one near its foot point): hits in
        // three separate places are a surface that goes round.
        runs(mask as u64, RING_SECTORS as u32) >= RING_MIN_RUNS && mask.count_ones() >= RING_MIN_SECTORS
    }

    fn mask_near(&self, t: Vec3) -> u64 {
        near_cells(t).iter().filter_map(|c| self.cells.get(&key(*c))).fold(0, |m, c| m | c.hit)
    }

    fn obj_mask_near(&self, o: Vec3) -> u64 {
        near_cells(o).iter().filter_map(|c| self.obj.get(&key(*c))).fold(0, |m, c| m | c)
    }

    fn insert(&mut self, t: Vec3, o: Vec3, bin: u32) {
        self.cells.entry(key(cell_of(t))).or_default().hit |= 1 << bin;
        *self.obj.entry(key(cell_of(o))).or_default() |= 1 << bin;
        if self.axis.is_some() {
            let bucket = self.ring_bucket(t);
            *self.ring.entry(bucket).or_default() |= 1 << self.sector(t);
        }
    }

    /// Marks the voxels between the camera `cam` and the hits as seen empty at `bin`. Only voxels
    /// that exist (that were hit) are touched, so the map does not grow.
    fn carve(&mut self, table: &[Vec3], cam: Vec3, bin: u32) {
        let bit = 1u64 << bin;
        let step = VOXEL_MM * 0.75;
        for t in table.iter().step_by(CARVE_EVERY) {
            let d = cam - *t;
            let len = d.length();
            if len <= CARVE_MARGIN_MM + VOXEL_MM {
                continue;
            }
            let dir = d / len;
            let end = len.min(CARVE_MARGIN_MM + CARVE_LEN_MM);
            let mut s = CARVE_MARGIN_MM;
            while s < end {
                if let Some(c) = self.cells.get_mut(&key(cell_of(*t + dir * s))) {
                    c.free |= bit;
                }
                s += step;
            }
        }
    }

    /// The evidence starts again when a map is full: from the frames that are held (their own
    /// angles), so nothing that depends on the old evidence (the poses per angle, the ring index)
    /// outlives it.
    fn reset_evidence(&mut self) {
        log::warn!("scenery evidence: {MAX_CELLS} cells reached, the evidence starts again from the {} frames held", self.held.len());
        self.counts.evidence_resets += 1;
        self.cells.clear();
        self.obj.clear();
        self.ring.clear();
        self.ring_axis = None;
        self.bin_poses = [None; BINS as usize];
        let held = std::mem::take(&mut self.held);
        for h in &held {
            self.bin_poses[h.bin as usize].get_or_insert(h.to_table);
            for (p, t) in h.points.iter().zip(&h.table) {
                let o = h.pose.transform_point3(Vec3::from(p.position));
                self.cells.entry(key(cell_of(*t))).or_default().hit |= 1 << h.bin;
                *self.obj.entry(key(cell_of(o))).or_default() |= 1 << h.bin;
            }
        }
        self.held = held;
    }

    /// The verdict on the point `t` of the table frame (`o` in the object frame when its pose is
    /// known) hit at turntable angle `bin` (see the module docs).
    pub(crate) fn verdict(&self, t: Vec3, o: Option<Vec3>, bin: u32) -> Verdict {
        let Some(r) = self.radial(t) else { return Verdict::Undecided(UndecidedWhy::Evidence) };
        let mask = self.mask_near(t);
        let far = far_of(mask, bin);
        let hits = mask.count_ones();
        if hits < MIN_BINS || far < MIN_FAR_BINS {
            return Verdict::Undecided(UndecidedWhy::Evidence);
        }
        // A point at the axis sweeps nothing: there is no evidence either way.
        if r < AXIS_KEEP_MM || r * (far - 1) as f32 * BIN_RAD < MIN_SWEEP_MM {
            return Verdict::Keep(KeepWhy::AtAxis);
        }
        if r <= self.marker_reach {
            return Verdict::Keep(KeepWhy::MarkerReach);
        }
        if let Some(o) = o {
            let mo = self.obj_mask_near(o);
            if (runs(mo, BINS) >= OBJECT_MIN_RUNS || longest_run(mo, BINS) >= OBJECT_LONG_RUN) && far_of(mo, bin) >= OBJECT_FAR_BINS {
                return Verdict::Keep(KeepWhy::ObjectFrame);
            }
        }
        let free = self.cells.get(&key(cell_of(t))).map_or(0, |c| c.free.count_ones());
        if free * FREE_RATIO > hits {
            return Verdict::Keep(KeepWhy::NotPersistent);
        }
        if self.ring_goes_round(t) { Verdict::Undecided(UndecidedWhy::Revolution) } else { Verdict::Static }
    }

    /// True if the evidence shows the point is part of what turns, and not of a surface that goes
    /// round the axis (the platter top, the circle round the markers, points at the axis): what a
    /// frame without a marker pose may use to find its pose. A disc cannot fix the turn, and what
    /// nothing was proved about (undecided), scenery least of all, never finds it.
    pub(crate) fn is_turning(&self, t: Vec3, o: Option<Vec3>, bin: u32) -> bool {
        matches!(self.verdict(t, o, bin), Verdict::Keep(KeepWhy::ObjectFrame | KeepWhy::NotPersistent))
    }

    /// True if the point is static (see [`verdict`](Self::verdict)).
    pub(crate) fn is_static(&self, t: Vec3, o: Option<Vec3>, bin: u32) -> bool {
        self.verdict(t, o, bin) == Verdict::Static
    }

    /// Takes a frame's points into the evidence and holds them back. `table`: their table-frame
    /// positions, `pose`: marker world <- sensor (object-frame positions), `cam`: the sensor's
    /// position in the table frame.
    pub(crate) fn hold(&mut self, points: Vec<Point3D>, table: Vec<Vec3>, pose: Transform, to_table: Transform, cam: Vec3, frame: u64) {
        self.observe(&points, &table, &pose, cam);
        self.held_points += points.len();
        self.held.push_back(Held { points, table, pose, to_table, frame, bin: self.bin, phi: self.phi });
    }

    /// Takes the evidence of a frame without holding it (a frame that will not be fused).
    pub(crate) fn observe(&mut self, points: &[Point3D], table: &[Vec3], pose: &Transform, cam: Vec3) {
        if self.cells.len() >= MAX_CELLS || self.obj.len() >= MAX_CELLS {
            self.reset_evidence();
        }
        let bin = self.bin;
        for (p, t) in points.iter().zip(table) {
            self.insert(*t, pose.transform_point3(Vec3::from(p.position)), bin);
        }
        self.carve(table, cam, bin);
    }

    /// True if the front held frame has waited long enough.
    fn front_ready(&self) -> bool {
        let Some(front) = self.held.front() else { return false };
        let reach = (0..BINS).filter(|b| self.bin_poses[*b as usize].is_some()).map(|b| {
            let d = b.abs_diff(front.bin);
            d.min(BINS - d)
        }).max().unwrap_or(0);
        wrap(self.phi - front.phi).abs() >= HOLD_TURN_RAD && reach >= MIN_FAR_BINS
    }

    /// The held frames that have waited long enough (all of them with `all`, at most `max` frames),
    /// cut by `keep` (the plane and safety bounds) and by the motion test. Frames released by a
    /// limit or `all` are judged by the evidence there is.
    pub(crate) fn release(&mut self, all: bool, max: usize, keep: impl Fn(Vec3, Option<f32>) -> bool) -> Vec<HeldLines> {
        let mut out = Vec::new();
        while out.len() < max {
            let waited = self.front_ready() || self.held.len() > HOLD_MAX_FRAMES || self.held_points > HOLD_MAX_POINTS;
            if self.held.is_empty() || !(all || waited) {
                break;
            }
            let h = self.held.pop_front().expect("checked");
            self.held_points -= h.points.len();
            let mut points = Vec::with_capacity(h.points.len());
            for (p, t) in h.points.iter().zip(&h.table) {
                if !keep(*t, self.radial(*t)) {
                    continue;
                }
                let v = self.verdict(*t, Some(h.pose.transform_point3(Vec3::from(p.position))), h.bin);
                if self.radial(*t).is_some_and(|r| r > 140.0) {
                    let i = match v { Verdict::Static => 0, Verdict::Undecided(UndecidedWhy::Evidence) => 1, Verdict::Undecided(UndecidedWhy::Revolution) => 2, Verdict::Keep(KeepWhy::AtAxis) => 3, Verdict::Keep(KeepWhy::ObjectFrame) => 4, Verdict::Keep(KeepWhy::NotPersistent) => 5, Verdict::Keep(KeepWhy::MarkerReach) => 6 };
                    self.dbg[i] += 1;
                }
                if v == Verdict::Static && std::env::var_os("SCENERY_DEBUG").is_some() {
                    let o = h.pose.transform_point3(Vec3::from(p.position));
                    let mask = self.mask_near(*t);
                    DEBUG_STATIC.lock().unwrap().push((o, h.bin, mask.count_ones(), far_of(mask, h.bin), self.cells.get(&key(cell_of(*t))).map_or(0, |c| c.free.count_ones())));
                }
                match v {
                    Verdict::Static => self.counts.dropped_static += 1,
                    Verdict::Undecided(why) => {
                        self.counts.kept_undecided += 1;
                        match why {
                            UndecidedWhy::Evidence => self.counts.undecided_evidence += 1,
                            UndecidedWhy::Revolution => self.counts.undecided_revolution += 1,
                        }
                        points.push(*p);
                    }
                    Verdict::Keep(why) => {
                        self.counts.kept_judged += 1;
                        match why {
                            KeepWhy::AtAxis => self.counts.kept_at_axis += 1,
                            KeepWhy::ObjectFrame => self.counts.kept_object += 1,
                            KeepWhy::MarkerReach => self.counts.kept_marker_reach += 1,
                            KeepWhy::NotPersistent => self.counts.kept_not_persistent += 1,
                        }
                        points.push(*p);
                    }
                }
            }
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
        let is_static = |q: Vec3| poses.iter().any(|(bin, a)| self.is_static(a.transform_point3(q), Some(q), *bin));
        // A sample is enough for a share (a replay of a long pass has hundreds of thousands).
        let step = (points.len() / REPORT_SAMPLE).max(1);
        let sampled = points.iter().step_by(step).filter(|q| is_static(**q)).count();
        SceneryReport {
            points: points.len(),
            below_table: below,
            static_in_table_frame: sampled * step,
            turn_deg: self.phi.to_degrees(),
            angles_seen: poses.len(),
            axis_known: self.axis.is_some(),
            counts: self.counts,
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
    /// How the pass's stripe points were judged.
    pub counts: SceneryCounts,
}
