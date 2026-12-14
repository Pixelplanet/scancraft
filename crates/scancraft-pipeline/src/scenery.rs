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
//! A point is **static** only if all of these hold (checked in this order, [`Watch::verdict`]):
//!
//! 1. it is **beyond the safety circle**: the turning markers' farthest distance from the axis +
//!    15 mm, and not at the axis (30 mm). Inside, nothing is judged static: a part round about the
//!    axis (a box, a ring of pegs, a disc) fills a voxel for most of the turn and one stripe cannot
//!    confirm it; the platter top (which a fixed stripe sees as static) is in it. It costs only
//!    scenery inside the ring of stickers, which the Clean tools remove;
//! 2. its table voxel was hit at three or more angles, one at least [`BEYOND_FAR_BINS`] (40
//!    degrees) from the point's own: less is **undecided** (too little evidence: an early stop, a
//!    step turntable before its third step, a pass that has not turned far). Such a point is
//!    **parked**, not fused, until the evidence is there or the pass ends ([`PARK_TURN_RAD`]);
//! 3. it is **not consistent in the object frame**: its object voxel was hit at three or more
//!    separate runs of angles, or in one run of nine bins (90 degrees) or more (a part seen again
//!    after turns, or all along; a plane wall's mirror image in the object frame gives two runs
//!    and a few degrees at most);
//! 4. it is **persistent**: the voxel was seen empty (a ray went through it to something farther,
//!    at an angle where the voxel was not hit itself) at no more than a quarter as many angles as
//!    it was hit. A part that turns through the voxel leaves it empty again, scenery never does;
//! 5. it was **hidden** at [`MIN_OCCLUDED_BINS`] angles or more by a nearer return on the same ray
//!    (the part, or anything else that turns, standing in front of it). This is the second
//!    witness: a fixed stripe meets a plane wall and the wall of a can or flange (a surface of
//!    revolution) in one place alike, and only the first is ever hidden. Without it the point is
//!    kept as **undecided** (counted, fused: the Clean tools remove what is not the part);
//! 6. **the surface is not confirmed to be one of revolution**: hits on the point's ring (same
//!    distance from the axis and height, 4 mm buckets) in [`RING_MIN_RUNS`] or more separate
//!    places (12 degree sectors) say the surface goes round: **undecided**.
//!
//! Rule 5 means static scenery that nothing ever hides (a wall beside a small part, the table far
//! from the part) is kept, not dropped, and so is a static wall seen by one stripe only: the price
//! of "a crop never costs part surface", measured in the report's round 5 review. The plane cut
//! (table stickers) and the Clean tools take the table.
//!
//! Everything else is kept; undecided points are kept and counted ([`SceneryCounts`]), never
//! dropped. `is_turning` (a frame without a marker pose, which may help a weak pose) accepts only
//! what the free-space or object-frame evidence proves turning.
//!
//! Frames are held back until the turntable has turned [`HOLD_TURN_RAD`] since them and the evidence
//! reaches [`FRONT_REACH_BINS`] (60 degrees) from their angle (or [`HOLD_MAX_FRAMES`] / [`HOLD_MAX_POINTS`] are
//! held: the caps judge by the evidence there is, they do not skip the judgement), then judged by
//! all the evidence collected so far and fused at their own pose. The points of such a frame that
//! are still undecided (beyond the safety circle only: too little evidence, or not yet hidden by
//! anything, which a wall seen from the first angles is not) are **parked** and judged again as
//! the evidence grows; what is still undecided after a turn of [`PARK_TURN_RAD`], when the parked
//! points would exceed [`PARK_MAX_POINTS`], or when the pass ends is kept and counted. A stop or
//! pause drains the rest the same way, in chunks. The maps are bounded ([`MAX_CELLS`] voxels; at
//! the limit all of them, the ring index and the angle poses are rebuilt from the held frames).

use glam::{Vec2, Vec3};
use scancraft_core::{Point3D, PointCloud, Transform};
use std::collections::{HashMap, VecDeque};
use std::hash::{BuildHasherDefault, Hasher};

const BINS: u32 = 36;
const BIN_RAD: f32 = std::f32::consts::TAU / BINS as f32;
const VOXEL_MM: f32 = 4.0;
const MIN_BINS: u32 = 3;
/// A held frame is released once the angles seen reach this far from its own (60 degrees): what
/// lacks the evidence beyond the safety circle is parked, what is inside it is kept at once, so
/// the model starts after about 60 degrees of turn (it needed 120 before the parking).
const FRONT_REACH_BINS: u32 = 6;
/// Beyond the markers' reach a part rarely stays in one voxel for long (a chord of width W at
/// radius r takes W / r of the turn), and a wall the part hides for most of the turn is seen over
/// a window of angles only: 40 degrees of spread suffice there, because beyond the reach a point
/// is dropped only if a nearer return hid it at some angle as well ([`MIN_OCCLUDED_BINS`]).
const BEYOND_FAR_BINS: u32 = 4;
/// A static point beyond the markers' reach must have been **hidden** at this many angles by a
/// nearer return on the same ray (the part standing in front of a wall or box). A surface of
/// revolution (a flange or can wall wider than the sticker ring, a disc top) is never hidden by
/// itself, and a fixed stripe sees it exactly as a plane wall: without this second witness it is
/// kept, never dropped (the user's rule: a crop must never cost part surface).
const MIN_OCCLUDED_BINS: u32 = 2;
/// Points this close to the axis are never judged: they sweep little, the top of a part standing
/// on the axis is a small disc a fixed stripe cannot confirm, and the object frame cannot tell them
/// from the part either.
const AXIS_KEEP_MM: f32 = 30.0;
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
/// The voxels behind a return, from this far behind it on the ray (a surface seen at 20 degrees or
/// more is clear of the ray's voxels by then), over this length, are marked hidden.
const OCC_MARGIN_MM: f32 = 12.0;
const OCC_LEN_MM: f32 = 250.0;
/// ... for every this many carved points (the shadow of a part is wide).
const OCC_EVERY: usize = 2;
/// Free space is carved along the ray from the camera, not nearer than this to the hit (a surface
/// seen at 20 degrees or more is clear of the ray's voxels by then; nearer the hit, voxels of the
/// surface itself would be marked empty; a part low over the platter has air only this close to it): ...
const CARVE_MARGIN_MM: f32 = 12.0;
/// ... and over this length, ...
const CARVE_LEN_MM: f32 = 160.0;
/// ... for every third point of a frame (neighbours share their voxels).
const CARVE_EVERY: usize = 3;
/// Points parked for lack of evidence wait for it at most this long: one turn and a bit.
const PARK_TURN_RAD: f32 = 400.0 * std::f32::consts::PI / 180.0;
/// Most points parked at once (a point is 48 bytes with its table position); more are kept
/// undecided, oldest first.
const PARK_MAX_POINTS: usize = 150_000;
/// Parked points judged again per processed frame (the rest wait for the next one).
const PARK_JUDGE_POINTS: usize = 6_000;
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
/// A map of at most this many voxels has its ring index rebuilt whenever the axis moves.
const RING_SMALL_MAP: usize = 20_000;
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
/// 800 000 points are 38 MB). Frames released by a limit are judged by the evidence there is, not
/// skipped; what lacks it beyond the safety circle is parked ([`PARK_MAX_POINTS`]), so a fast
/// stream (100 frames a second) does not fuse scenery before its evidence is in.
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

/// Angles at which a table voxel was hit, seen empty and hidden behind a nearer return.
#[derive(Clone, Copy, Default)]
struct Cell {
    hit: u64,
    free: u64,
    /// Angles at which a return nearer than the voxel lay on a camera ray through it.
    occ: u64,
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
    /// Axis unknown, fewer than three angles, or none 120 degrees away.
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
    /// Part of a frame whose other points were released at another time (points parked for lack
    /// of evidence): fused even when it is tiny.
    pub fragment: bool,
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
    /// Points fused at once without a verdict because they lie inside the capture volume
    /// estimated at the start (the part's cylinder above the turntable top): they start the model
    /// and carry ICP through frames the markers cannot place.
    pub kept_capture_volume: u64,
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
    /// Unwrapped turn (radians) when the frame was taken.
    turn: f32,
    /// The sensor's place in the table frame.
    cam: Vec3,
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
    /// Points of released frames that are still undecided (beyond the safety circle),
    /// waiting for it; only the points that wait are in `points` / `table`.
    parked: VecDeque<Held>,
    parked_points: usize,
    /// Unwrapped turn since the first frame (radians, signed).
    turn: f32,
    /// Table <- object frame of the latest frame.
    to_table_now: Transform,
    counts: SceneryCounts,
    /// Static needs the second witness (rule 5): the point was hidden by a nearer return at some
    /// angles ([`TurntableConfig::drop_unhidden_scenery`] `false`).
    require_hiding: bool,
    /// How far from the axis the turning markers reach, plus the margin.
    marker_reach: f32,
}

impl Watch {
    /// `anchor`: table <- object frame at the first fixed frame; `normal`: the turntable's axis.
    pub(crate) fn new(anchor: Transform, normal: Vec3, require_hiding: bool) -> Self {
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
            parked: VecDeque::new(),
            parked_points: 0,
            turn: 0.0,
            to_table_now: anchor,
            counts: SceneryCounts::default(),
            require_hiding,
            marker_reach: 0.0,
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
        self.turn += wrap(theta - self.phi);
        self.phi = theta;
        self.to_table_now = *to_table;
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

    /// Counts points fused at once inside the capture volume ([`SceneryCounts::kept_capture_volume`]).
    pub(crate) fn count_capture_volume(&mut self, n: usize) {
        self.counts.kept_capture_volume += n as u64;
    }

    pub(crate) fn counts(&self) -> SceneryCounts {
        self.counts
    }

    /// Frames waiting for their evidence (and parked ones), and their points.
    pub(crate) fn held(&self) -> (usize, usize) {
        (self.held.len() + self.parked.len(), self.held_points + self.parked_points)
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

    /// Rebuilds the ring index from the voxel map when the axis estimate has moved (it moves while
    /// the turn is short). [`insert`](Self::insert) keeps it up to date otherwise; a map of more than
    /// [`RING_SMALL_MAP`] cells is rebuilt at most every [`RING_REBUILD_FRAMES`] frames (a pass over
    /// every cell).
    fn refresh_ring(&mut self) {
        let Some(axis) = self.axis else { return };
        let moved = self.ring_axis.is_none_or(|(a, n)| a.distance(axis) > 2.0 || n.dot(self.normal) < 0.9995);
        if !moved || (self.cells.len() > RING_SMALL_MAP && self.frames - self.ring_frame < RING_REBUILD_FRAMES) {
            return;
        }
        self.rebuild_ring();
    }

    fn rebuild_ring(&mut self) {
        let Some(axis) = self.axis else { return };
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

    /// Marks the voxels between the camera `cam` and the hits as seen empty at `bin`, and the
    /// voxels behind the hits as hidden. Only voxels that exist (that were hit) are touched, so
    /// the map does not grow.
    fn carve(&mut self, table: &[Vec3], cam: Vec3, bin: u32) {
        let bit = 1u64 << bin;
        let step = VOXEL_MM * 0.75;
        for (i, t) in table.iter().step_by(CARVE_EVERY).enumerate() {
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
            if i % OCC_EVERY != 0 {
                continue;
            }
            let mut s = OCC_MARGIN_MM;
            while s < OCC_LEN_MM {
                if let Some(c) = self.cells.get_mut(&key(cell_of(*t - dir * s))) {
                    c.occ |= bit;
                }
                s += step;
            }
        }
    }

    /// The evidence starts again when a map is full: from the frames that are held and parked
    /// (their own angles, hits, free space and hidden voxels), the ring index from the result, and
    /// the angle poses from those frames and the current one, so nothing that depends on the old
    /// evidence outlives it and nothing is judged against a half-empty map.
    fn reset_evidence(&mut self) {
        log::warn!("scenery evidence: {MAX_CELLS} cells reached, the evidence starts again from the {} frames held", self.held.len() + self.parked.len());
        self.counts.evidence_resets += 1;
        self.cells.clear();
        self.obj.clear();
        self.ring.clear();
        self.ring_axis = None;
        self.bin_poses = [None; BINS as usize];
        self.bin_poses[self.bin as usize] = Some(self.to_table_now);
        let held = std::mem::take(&mut self.held);
        let parked = std::mem::take(&mut self.parked);
        for h in parked.iter().chain(&held) {
            self.bin_poses[h.bin as usize].get_or_insert(h.to_table);
            for (p, t) in h.points.iter().zip(&h.table) {
                let o = h.pose.transform_point3(Vec3::from(p.position));
                self.cells.entry(key(cell_of(*t))).or_default().hit |= 1 << h.bin;
                *self.obj.entry(key(cell_of(o))).or_default() |= 1 << h.bin;
            }
        }
        for h in parked.iter().chain(&held) {
            self.carve(&h.table, h.cam, h.bin);
        }
        self.held = held;
        self.parked = parked;
        self.rebuild_ring();
    }

    /// The verdict on the point `t` of the table frame (`o` in the object frame when its pose is
    /// known) hit at turntable angle `bin` (see the module docs).
    pub(crate) fn verdict(&self, t: Vec3, o: Option<Vec3>, bin: u32) -> Verdict {
        let Some(r) = self.radial(t) else { return Verdict::Undecided(UndecidedWhy::Evidence) };
        // A point at the axis sweeps nothing, one inside the markers' reach is never judged static.
        if r < AXIS_KEEP_MM {
            return Verdict::Keep(KeepWhy::AtAxis);
        }
        if r <= self.marker_reach {
            return Verdict::Keep(KeepWhy::MarkerReach);
        }
        let (mut mask, mut hidden) = (0u64, 0u64);
        for c in near_cells(t).iter().filter_map(|c| self.cells.get(&key(*c))) {
            mask |= c.hit;
            hidden |= c.occ & !c.hit;
        }
        let far = far_of(mask, bin);
        let hits = mask.count_ones();
        if hits < MIN_BINS || far < BEYOND_FAR_BINS {
            return Verdict::Undecided(UndecidedWhy::Evidence);
        }
        if let Some(o) = o {
            let mo = self.obj_mask_near(o);
            if (runs(mo, BINS) >= OBJECT_MIN_RUNS || longest_run(mo, BINS) >= OBJECT_LONG_RUN) && far_of(mo, bin) >= OBJECT_FAR_BINS {
                return Verdict::Keep(KeepWhy::ObjectFrame);
            }
        }
        // Seen empty only at angles where the voxel was not hit itself: a ray that grazes the
        // voxel of a static edge and goes on to the background is not "empty".
        let free = self.cells.get(&key(cell_of(t))).map_or(0, |c| (c.free & !c.hit).count_ones());
        if free * FREE_RATIO > hits {
            return Verdict::Keep(KeepWhy::NotPersistent);
        }
        let hiding_missing = self.require_hiding && hidden.count_ones() < MIN_OCCLUDED_BINS;
        if hiding_missing || self.ring_goes_round(t) {
            return Verdict::Undecided(UndecidedWhy::Revolution);
        }
        Verdict::Static
    }

    /// True if the evidence shows the point is part of what turns, and not of a surface that goes
    /// round the axis (the platter top, the circle round the markers, points at the axis): what a
    /// frame without a marker pose may use to find its pose. A disc cannot fix the turn, and what
    /// nothing was proved about (undecided), scenery least of all, never finds it.
    pub(crate) fn is_turning(&self, t: Vec3, o: Option<Vec3>, bin: u32) -> bool {
        matches!(self.verdict(t, o, bin), Verdict::Keep(KeepWhy::ObjectFrame | KeepWhy::NotPersistent))
    }

    /// True if the point lies on a surface that goes round the axis (the platter top, a disc): it
    /// cannot fix the turn, so ICP of a frame without a marker pose leaves it out.
    pub(crate) fn goes_round(&self, t: Vec3) -> bool {
        self.radial(t).is_some() && self.ring_goes_round(t)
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
        self.held.push_back(Held { points, table, pose, to_table, frame, bin: self.bin, phi: self.phi, turn: self.turn, cam });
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
        wrap(self.phi - front.phi).abs() >= HOLD_TURN_RAD && reach >= FRONT_REACH_BINS
    }

    /// Counts a kept point by its verdict.
    fn count_kept(&mut self, v: Verdict) {
        match v {
            Verdict::Static => {}
            Verdict::Undecided(why) => {
                self.counts.kept_undecided += 1;
                match why {
                    UndecidedWhy::Evidence => self.counts.undecided_evidence += 1,
                    UndecidedWhy::Revolution => self.counts.undecided_revolution += 1,
                }
            }
            Verdict::Keep(why) => {
                self.counts.kept_judged += 1;
                match why {
                    KeepWhy::AtAxis => self.counts.kept_at_axis += 1,
                    KeepWhy::ObjectFrame => self.counts.kept_object += 1,
                    KeepWhy::MarkerReach => self.counts.kept_marker_reach += 1,
                    KeepWhy::NotPersistent => self.counts.kept_not_persistent += 1,
                }
            }
        }
    }

    /// The held frames that have waited long enough (all of them with `all`, at most `max` frames),
    /// cut by `keep` (the plane and safety bounds) and by the motion test. Frames released by a
    /// limit or `all` are judged by the evidence there is; the points that lack it beyond the
    /// safety circle are parked and judged again later (`all` fuses them undecided).
    pub(crate) fn release(&mut self, all: bool, max: usize, keep: impl Fn(Vec3, Option<f32>) -> bool) -> Vec<HeldLines> {
        let mut out = Vec::new();
        self.settle_parked(all, max, &keep, &mut out);
        while out.len() < max {
            let waited = self.front_ready() || self.held.len() > HOLD_MAX_FRAMES || self.held_points > HOLD_MAX_POINTS;
            if self.held.is_empty() || !(all || waited) {
                break;
            }
            let h = self.held.pop_front().expect("checked");
            self.held_points -= h.points.len();
            let may_park = !all && self.axis.is_some();
            let mut points = Vec::with_capacity(h.points.len());
            let (mut park_points, mut park_table) = (Vec::new(), Vec::new());
            for (p, t) in h.points.iter().zip(&h.table) {
                if !keep(*t, self.radial(*t)) {
                    continue;
                }
                let v = self.verdict(*t, Some(h.pose.transform_point3(Vec3::from(p.position))), h.bin);
                match v {
                    Verdict::Static => self.counts.dropped_static += 1,
                    Verdict::Undecided(_) if may_park => {
                        park_points.push(*p);
                        park_table.push(*t);
                    }
                    v => {
                        self.count_kept(v);
                        points.push(*p);
                    }
                }
            }
            let split = !park_points.is_empty();
            if split {
                self.parked_points += park_points.len();
                self.parked.push_back(Held { points: park_points, table: park_table, pose: h.pose, to_table: h.to_table, frame: h.frame, bin: h.bin, phi: h.phi, turn: h.turn, cam: h.cam });
            }
            out.push(HeldLines { cloud: PointCloud::from_points(points), pose: h.pose, frame: h.frame, fragment: split });
        }
        out
    }

    /// Judges parked points again (a share of them per call, all with `all`): decided ones are
    /// fused (or dropped), the rest wait until the turn since their frame reaches
    /// [`PARK_TURN_RAD`], the parked points exceed [`PARK_MAX_POINTS`], or the pass ends, and are
    /// then kept undecided.
    fn settle_parked(&mut self, all: bool, max: usize, keep: &impl Fn(Vec3, Option<f32>) -> bool, out: &mut Vec<HeldLines>) {
        let mut budget = if all { usize::MAX } else { PARK_JUDGE_POINTS };
        for _ in 0..self.parked.len() {
            if out.len() >= max || budget == 0 {
                break;
            }
            let h = self.parked.pop_front().expect("counted");
            self.parked_points -= h.points.len();
            budget = budget.saturating_sub(h.points.len());
            let expired = all || (self.turn - h.turn).abs() >= PARK_TURN_RAD;
            let mut points = Vec::with_capacity(h.points.len());
            let (mut park_points, mut park_table) = (Vec::new(), Vec::new());
            for (p, t) in h.points.iter().zip(&h.table) {
                if !keep(*t, self.radial(*t)) {
                    continue;
                }
                let v = self.verdict(*t, Some(h.pose.transform_point3(Vec3::from(p.position))), h.bin);
                match v {
                    Verdict::Static => self.counts.dropped_static += 1,
                    Verdict::Undecided(_) if !expired => {
                        park_points.push(*p);
                        park_table.push(*t);
                    }
                    v => {
                        self.count_kept(v);
                        points.push(*p);
                    }
                }
            }
            if !park_points.is_empty() {
                self.parked_points += park_points.len();
                self.parked.push_back(Held { points: park_points, table: park_table, ..h });
            }
            if !points.is_empty() {
                out.push(HeldLines { cloud: PointCloud::from_points(points), pose: h.pose, frame: h.frame, fragment: true });
            }
        }
        // Over the budget: the oldest wait no longer.
        while self.parked_points > PARK_MAX_POINTS && out.len() < max {
            let Some(h) = self.parked.pop_front() else { break };
            self.parked_points -= h.points.len();
            for _ in 0..h.points.len() {
                self.count_kept(Verdict::Undecided(UndecidedWhy::Evidence));
            }
            out.push(HeldLines { cloud: PointCloud::from_points(h.points), pose: h.pose, frame: h.frame, fragment: true });
        }
    }

    /// Test hook: puts `n` far-away dummy cells into both maps (a full map).
    #[cfg(test)]
    pub(crate) fn fill_cells_for_test(&mut self, n: usize) {
        for i in 0..n as i32 {
            self.cells.insert(key([100_000 + i % 1000, i / 1000, 5_000]), Cell { hit: 1, ..Cell::default() });
            self.obj.insert(key([100_000 + i % 1000, i / 1000, 5_000]), 0);
        }
    }

    /// Test hook: rebuilds the ring index now and says how many frames ago it was last rebuilt.
    #[cfg(test)]
    pub(crate) fn rebuild_ring_for_test(&mut self) -> u64 {
        let ago = self.frames - self.ring_frame;
        self.rebuild_ring();
        ago
    }

    /// Test hook: frame count at the last ring rebuild.
    #[cfg(test)]
    pub(crate) fn ring_frame_for_test(&self) -> u64 {
        self.ring_frame
    }

    /// Test hook: the ring index and the angle poses exist and the current angle has its pose.
    #[cfg(test)]
    pub(crate) fn rebuilt_state_for_test(&self) -> bool {
        !self.ring.is_empty() && self.ring_axis.is_some() && self.bin_poses[self.bin as usize].is_some()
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
