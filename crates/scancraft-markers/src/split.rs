//! Two rigid marker sets in one view: markers on a turntable (they turn with the object) and
//! markers on the static table around it (they do not). A turntable pass tracks the object, so
//! only the first set may carry its pose or enter its map; the second set is the static scene.
//!
//! Before 2026-12-12 every visible marker went into one map: the first frame mapped the table's
//! markers with the turntable's, the near search found the still set first, and with more table
//! markers in view than turntable markers (or a turntable turned in steps, or a held scanner) the
//! pass stayed at "no motion" (`docs/reports/2026-12-12-turntable-markers.md`).
//!
//! [`SceneSplit`] keeps the static set apart, inside [`crate::MarkerTracker`] (only when
//! [`crate::MarkerTracker::enable_turntable_split`] was called, i.e. in turntable passes):
//!
//! 1. **The static scene first.** Its markers live in a scene map in the *table frame*: the
//!    sensor frame of the split's first frame. Each frame they are registered near the last scene
//!    pose (a tripod: none; a held scanner: the hand's motion) and taken out before the object is
//!    searched, so the still set can neither give a "no motion" pose nor complete a false global
//!    match.
//! 2. **Geometry seeds the labels** ([`CarrierRegion`], from the turntable region the depth found):
//!    markers clearly below the turntable top are static, markers on or above it inside the
//!    region are the object's; the rest waits. A top taken from two marker layers
//!    ([`marker_layers`], before the depth has a region) may be a sticker-carrying face of the
//!    object (a box top) instead of the turntable's top: the static seeds it gives are marked, and
//!    when the depth's region arrives it replaces the markers' one and the marked scene markers
//!    it puts on or above the turntable top leave the scene map (review, 2026-12-12). Without a
//!    depth region (laser lines, where it often fails) they stay: markers alone cannot tell a
//!    tripod over a turning turntable whose top was taken for the table from a held scanner
//!    swaying over a still one (both are one rigid set moving in the sensor frame), and letting
//!    motion overturn these seeds put table markers into the object's map in held laser passes.
//!    The depth can take the round foot of a part for the turntable's top; then the turntable
//!    itself lies below it, and its stickers turn. A region says how far down that is possible
//!    ([`CarrierRegion::base_mm`]); the markers there are kept out of the object *and* followed as
//!    if they were the table's until their motion shows which they are ([`BaseLayer`], 2026-12-23).
//! 3. **Motion over a long baseline decides and can overturn a seed.** A marker that is in neither
//!    map is followed in both frames (object world and table) from its first sighting; once one of
//!    the two positions has moved at least [`DECIDE_BASELINE_MM`] while the other stayed put, it
//!    is labelled. Per-frame motion is no use at the real turntable speed (0.1-0.45 mm a frame,
//!    within the triangulation noise), the baseline is.
//! 4. **Two rigid sets in the object map** (a static set mapped by a wrong seed, or without a
//!    region): the set whose pose keeps the object still relative to the table is the static one;
//!    its markers move to the scene map ([`crate::MarkerTracker`] does this, `two_sets`).
//!
//! The scene's motion (`table <- sensor`) is also what a held scanner needs to keep the turntable
//! region on the turntable ([`SceneSplit::scene_motion`]).

use crate::constellation::{compose, register_global, register_near_min, rotation_delta, MatchConfig};
use glam::Vec3;
use scancraft_core::Transform;

/// A marker's two positions (object world, table) must have drifted apart by this much before
/// motion labels it, mm. About four times the triangulation noise of a far table marker.
pub const DECIDE_BASELINE_MM: f32 = 3.0;

/// The position that "stayed put" may have moved at most this much, mm (or a quarter of the other).
pub const DECIDE_STILL_MM: f32 = 1.2;

/// Votes one way (frames past the baseline, each consistent) a label needs.
pub const DECIDE_VOTES: u32 = 2;

/// A followed marker not seen for this many frames is forgotten.
const CANDIDATE_GAP_FRAMES: u64 = 30;

/// Sightings a static-by-geometry marker needs before it enters the scene map.
const SCENE_SIGHTINGS: u32 = 2;

/// The scanner counts as moved when the scene pose is this far from the start ...
const MOVED_MM: f32 = 3.0;
const MOVED_DEG: f32 = 1.0;
/// ... in this many frames in a row (far table markers are noisy: one frame says nothing) ...
const MOVED_FRAMES: u32 = 5;
/// ... and as still again only when back within this of the start, as many frames in a row
/// (hysteresis: a held scanner swaying about the 3 mm limit must not flicker).
const STILL_MM: f32 = 1.0;
const STILL_DEG: f32 = 0.3;

/// The turntable as the depth saw it, in the table frame (the sensor frame of the split's first
/// frame; for a tripod the sensor frame of every frame).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarrierRegion {
    /// Unit normal of the turntable top, pointing up (object side).
    pub normal: Vec3,
    /// The top is `normal . p = offset`.
    pub offset: f32,
    /// Where the turntable axis meets the top.
    pub center: Vec3,
    /// Radius of the capture cylinder (the object's, with margin), mm.
    pub radius_mm: f32,
    /// Height of the capture cylinder above the top, mm.
    pub height_mm: f32,
    /// Markers within this of the top lie on it, mm.
    pub plane_tol_mm: f32,
    /// How far the body under the top reaches down, mm, if the top may be the foot of a part instead
    /// of the turntable's; 0 if everything below the top is known to stand still.
    pub base_mm: f32,
}

/// Where a marker lies relative to the turntable ([`CarrierRegion::zone`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Zone {
    /// On the turntable top or above it, inside the capture cylinder: turns with the object.
    Object,
    /// Clearly below the turntable top: the table it stands on.
    Static,
    /// Below the top, but not below the body under it ([`CarrierRegion::base_mm`]): on the still
    /// table if the top is the turntable's, on the turntable if it is a part's foot. Motion decides.
    Below,
    /// Level with the top (within the plane tolerance) but outside the cylinder: most likely a
    /// big turntable's rim (the cylinder is the object's, not the turntable's). Kept out of the
    /// first map unless the cylinder holds too few markers for a pose; motion decides.
    Rim,
    /// Above the top's plane and outside the cylinder: something standing on the table, or a tall
    /// object's far side. Motion decides.
    Unclear,
    /// No turntable region known.
    Unknown,
}

impl CarrierRegion {
    pub fn zone(&self, p: Vec3) -> Zone {
        let h = self.normal.dot(p) - self.offset;
        if h < -self.plane_tol_mm {
            let under_the_foot = self.base_mm > self.plane_tol_mm && -h <= self.base_mm + self.plane_tol_mm;
            return if under_the_foot { Zone::Below } else { Zone::Static };
        }
        let radial = (p - self.center) - self.normal * self.normal.dot(p - self.center);
        if radial.length() <= self.radius_mm && h <= self.height_mm.max(self.plane_tol_mm) {
            Zone::Object
        } else if h <= self.plane_tol_mm {
            Zone::Rim
        } else {
            Zone::Unclear
        }
    }

    /// The region moved by `t` (e.g. from one sensor frame into another).
    pub fn transformed(&self, t: &Transform) -> Self {
        let normal = (t.rotation * self.normal).normalize();
        let center = t.transform_point3(self.center);
        Self { normal, offset: normal.dot(center), center, ..*self }
    }
}

/// What motion says about a followed marker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Label {
    Object,
    Static,
}

/// A marker in neither map, followed in both frames from its first sighting.
#[derive(Debug, Clone)]
struct Candidate {
    world0: Vec3,
    table0: Vec3,
    /// Running means.
    world: Vec3,
    table: Vec3,
    sightings: u32,
    last_frame: u64,
    votes_object: u32,
    votes_static: u32,
    label: Option<Label>,
    /// Static by geometry: enters the scene map after [`SCENE_SIGHTINGS`].
    geometry_static: bool,
    /// ... by the geometry of a top taken from the markers' layers (re-judged by a depth region).
    from_layers: bool,
    /// ... as long as nothing shows that it turns ([`Zone::Below`]).
    provisional: bool,
}

#[derive(Debug, Clone, Copy)]
struct SceneMarker {
    position: Vec3,
    observations: u32,
    /// Seeded static by a top taken from the markers' layers.
    from_layers: bool,
    /// Lies below the turntable top where the turntable itself may be ([`BaseLayer`]).
    provisional: bool,
}

/// What motion says about the markers between the region's top and the bottom of the body under it
/// ([`Zone::Below`]). Two cases look the same in one frame: a turntable on a still table with
/// stickers, and a part's round foot on a turntable with stickers. Four or more such markers are
/// followed as one rigid set in the scene map (a held scanner needs the table's from the first
/// frames).
///
/// - They stand still if the markers on the top move against them.
/// - In a frame in which the top's markers rest where they were in the set, both are one rigid
///   body, whichever of them stands still in the room: the set may then give the object's pose
///   ([`SceneSplit::set_pose`]).
/// - They turn with the object if that stays so over [`BASE_TURN_DEG`]. Less is no proof: a scanner
///   held in the hand moves around a turntable that has not started yet by 30 degrees (simulator).
///   Further is none either if the scanner's motion against them is no clean turn about one fixed
///   axis: a hand walking round a still turntable keeps neither its height nor its lean. (One that
///   does cannot be told from a turn by the markers alone.)
#[derive(Debug, Clone, Default)]
struct BaseLayer {
    /// Markers down to this far below the top turn with the object, mm.
    turns_to_mm: f32,
    /// Markers from this far below the top on stand still, mm.
    still_from_mm: Option<f32>,
    /// The scene pose when the set was first measured, and the top's markers then or since (table frame).
    start: Option<Transform>,
    top: Vec<Vec3>,
    frames: u32,
    /// Frames in a row that did not find the set.
    missed: u32,
    /// Frames in a row that show the top's markers neither at rest nor moving.
    unsure: u32,
    /// The turn alone: the scene pose it is measured from, the frames since, the axis it turns
    /// about (from [`BASE_AXIS_DEG`] on) and the frames in a row that turn otherwise.
    turn_start: Option<Transform>,
    turn_frames: u32,
    turn_axis: Option<Vec3>,
    impure: u32,
    votes_turns: u32,
    votes_still: u32,
    /// world <- table frame, from each frame that measured both the object and the set: constant for
    /// a set that turns with the object.
    ties: Vec<Transform>,
    /// The top's markers rest in the set in this frame.
    at_rest: bool,
    /// The set's markers (world) once they are known to turn, until the tracker takes them.
    joining: Vec<Vec3>,
}

/// The set below the top must have turned this far about the turntable's axis against the sensor,
/// degrees, ...
const BASE_TURN_DEG: f32 = 90.0;
/// ... over at least this many frames, with the top's markers at rest in it.
const BASE_FRAMES: u32 = 15;
/// Frames in a row that must agree.
const BASE_VOTES: u32 = 3;
/// From this turn on, degrees, the scanner's motion against the set must be a turn about one fixed
/// axis ...
const BASE_AXIS_DEG: f32 = 45.0;
/// ... within this of the first such axis, degrees, ...
const BASE_AXIS_TOL_DEG: f32 = 2.0;
/// ... with no more than this along it, mm.
const BASE_SLIDE_MM: f32 = 5.0;
/// Markers on the top that must be at rest against the set.
const TOP_MARKERS: usize = 2;
/// Markers a rigid set needs for a pose of its own.
const SET_MARKERS: usize = 4;
/// An undecided set not found for this many frames starts again with the markers in view.
const SET_MISSES: u32 = 3;
/// The set gives the object's pose, or joins its map, if this many frames placed both, ...
const TIE_FRAMES: usize = 3;
/// ... each of them within this of their mean, mm.
const TIE_SPREAD_MM: f32 = 2.5;

/// The split's view of the last frame, for the app and logs.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SplitReport {
    /// Markers of this frame taken as the static scene's (table markers).
    pub static_markers: usize,
    /// Markers left for the object (turntable markers and those not decided yet).
    pub object_markers: usize,
    /// Markers in the scene map.
    pub scene_size: usize,
    /// The scene's markers say the scanner moved since the start (filtered over frames).
    pub scanner_moved: bool,
    /// Still waiting for the turntable region before the first frame is used.
    pub waiting_for_region: bool,
    /// The turntable region is known (geometry seeds the labels).
    pub region: bool,
    /// Markers moved from the object map to the scene map by motion so far in the pass.
    pub relabelled: usize,
    /// How far the table's markers moved in the sensor frame since the start (mean, mm), and the
    /// scene pose's turn (degrees): the scanner's motion.
    pub scene_shift_mm: f32,
    pub scene_turn_deg: f32,
}

/// The static scene of a turntable pass (module docs).
#[derive(Debug, Clone, Default)]
pub struct SceneSplit {
    scene: Vec<SceneMarker>,
    /// table <- sensor, this frame.
    pose: Transform,
    previous: Option<Transform>,
    started: bool,
    /// The scene pose was measured this frame (at least four scene markers), not predicted.
    measured: bool,
    region: Option<CarrierRegion>,
    /// `region` came from the markers' two layers ([`marker_layers`]), not from the depth: its
    /// static seeds are marked (`from_layers`) and a depth region replaces it.
    region_from_markers: bool,
    /// The markers' region, kept to fall back to when a depth region that replaced it fails the
    /// check below.
    marker_region: Option<CarrierRegion>,
    /// The depth region that failed the check and was dropped. It is not taken again; a corrected
    /// one is, and must pass the check too.
    dropped_region: Option<CarrierRegion>,
    /// The depth's region in hand is the dropped one.
    region_refused: bool,
    /// The region was checked against the markers: at least three lie on its top inside it.
    region_checked: bool,
    /// Frames the region failed that check.
    region_misses: u32,
    candidates: Vec<Candidate>,
    /// Measured frames in a row beyond `MOVED_*` (while still) or within `STILL_*` (while moved).
    moved_frames: u32,
    /// The scene's markers say the scanner moved (with hysteresis, see `STILL_MM`).
    moved: bool,
    /// The scene pose was measured at least once: from then on it moves the turntable region.
    measured_once: bool,
    frames_without_region: u32,
    /// The markers between the region's top and the bottom of the body under it.
    base: BaseLayer,
    /// The scene pose "still" is judged against: identity, or where the scene started again.
    anchor: Transform,
    /// The object's map is given (a stored one, or the set-up's): it says which markers turn.
    object_known: bool,
    /// The tracker's pose is old: it has no object map yet, or waits for the verdict on the set below.
    object_waits: bool,
    /// world <- table at the first object pose: a set whose pose keeps this is the static one.
    world_from_table: Option<Transform>,
    report: SplitReport,
}

/// Frames the split waits for the turntable region before it starts without one.
pub const REGION_WAIT_FRAMES: u32 = 12;

/// Frames in which the region may fail to explain the markers before it is dropped: its top must
/// carry at least three of them. Sparse laser lines can fit a plane through the object instead of
/// the turntable (the Cross Lines stand-in of the simulator did, tilted 47 degrees); the markers'
/// zones then come from motion alone.
pub const REGION_CHECK_FRAMES: u32 = 5;

impl SceneSplit {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn report(&self) -> &SplitReport {
        &self.report
    }

    /// sensor_start <- sensor_now as measured by the static markers (at least four, fit within
    /// 1 mm RMS), from the first frame it was measured on; the last measured pose while fewer are
    /// in view. `None` before that. It is applied however small: a held scanner swaying by
    /// 1-3 mm moves the table as far as the turntable region's 3 mm plane margin, and before
    /// 2026-12-12 (review) motion below a 3 mm / 1 degree limit was never compensated and the
    /// compensation switched off after one quiet frame. A tripod's fit noise (well below a
    /// millimetre at the markers) does not matter against that margin.
    pub fn scene_motion(&self) -> Option<Transform> {
        (self.started && self.measured_once).then_some(self.pose)
    }

    /// The table frame's pose of the sensor this frame (table <- sensor).
    pub fn pose(&self) -> Transform {
        self.pose
    }

    pub fn world_from_table(&self) -> Option<Transform> {
        self.world_from_table
    }

    /// Sets the turntable region the depth found, in the depth source's sensor frame: where the
    /// scanner stood in the first frames, i.e. the table frame (a held scanner is close to it).
    /// It replaces a region taken from the markers' layers (which may have been a face of the
    /// object) and is checked against the markers again; one that fails the check is dropped, and
    /// the markers' region (if any) comes back. The depth source is told
    /// ([`region_refused`](Self::region_refused)) and may come with a corrected one.
    pub fn set_region(&mut self, region: Option<CarrierRegion>) {
        let Some(new) = region else { return };
        // (The depth widens its region as more of the object comes into view: the plane counts.)
        if self.dropped_region.is_some_and(|d| d.normal == new.normal && d.offset == new.offset) {
            return;
        }
        self.region_refused = false;
        // A corrected plane replaces the one it came from.
        let corrected = !self.region_from_markers && self.region.is_some_and(|r| r.normal != new.normal || r.offset != new.offset);
        if self.region.is_none() || self.region_from_markers || corrected {
            if self.region_from_markers {
                log::info!("marker tracking: the depth's turntable region replaces the one from the markers' layers");
            }
            self.region = region;
            self.region_from_markers = false;
            self.region_checked = false;
            self.base = BaseLayer::default();
            self.region_misses = 0;
        }
    }

    /// What the tracker knows of the object before a frame: `known`, its map was given; `waits`, its
    /// pose is old (no map yet, or no pose while [`base_undecided`](Self::base_undecided)).
    pub fn set_object(&mut self, known: bool, waits: bool) {
        self.object_known = known;
        self.object_waits = waits;
    }

    /// Markers that may lie on the turntable or on the still table are kept out of the object's pose,
    /// and their motion has not told yet. Until then a frame without a sure pose must not be placed by
    /// its shape: a round foot slides around.
    pub fn base_undecided(&self) -> bool {
        self.scene.iter().any(|m| m.provisional) || self.candidates.iter().any(|c| c.provisional)
    }

    /// Motion showed that markers below the region's top turn with the object: the top is a face of
    /// the part, not the turntable.
    pub fn base_turns(&self) -> bool {
        self.base.turns_to_mm > 0.0
    }

    /// world <- sensor of this frame for a tracker that starts only now, after markers below the top
    /// turned out to turn with it: the turntable's region stays where the first frame had it.
    pub fn starting_pose(&self) -> Option<Transform> {
        self.world_from_table.filter(|_| self.base_turns()).map(|w| compose(&w, &self.pose))
    }

    /// The depth's region was dropped: its top carries none of the markers.
    pub fn region_refused(&self) -> bool {
        self.region_refused
    }

    /// Whether the tracker should hold off building its map from this frame (sensor frame
    /// positions of its markers): no turntable region yet, and the markers do not settle it
    /// themselves. Two parallel marker layers give the region at once ([`marker_layers`]); markers
    /// all on one plane need none (the turntable's stickers alone, or a turntable as thin as a
    /// sticker, where only motion tells the sets apart). At most `REGION_WAIT_FRAMES` frames.
    /// (Waiting for the depth's region regardless cost a turntable turned in steps its first two
    /// steps, and the map then came from one frame.)
    pub fn wait_for_region(&mut self, markers: &[Vec3]) -> bool {
        if self.started || self.region.is_some() || self.frames_without_region >= REGION_WAIT_FRAMES {
            self.report.waiting_for_region = false;
            return false;
        }
        let table: Vec<Vec3> = markers.iter().map(|p| self.pose.transform_point3(*p)).collect();
        if let Some(r) = marker_layers(&table) {
            log::info!("marker tracking: turntable top taken from the markers' two layers");
            self.region = Some(r);
            self.region_from_markers = true;
            self.marker_region = Some(r);
            self.region_checked = true;
            self.report.waiting_for_region = false;
            return false;
        }
        if one_layer(&table) {
            self.report.waiting_for_region = false;
            return false;
        }
        self.frames_without_region += 1;
        self.report.waiting_for_region = true;
        true
    }

    /// Positions of the scene map (table frame).
    pub fn scene_positions(&self) -> Vec<Vec3> {
        self.scene.iter().map(|m| m.position).collect()
    }

    /// Takes the static scene's markers out of a frame (sensor frame positions). Returns each
    /// marker's zone, [`Zone::Static`] for the scene's (matched to the scene map, or below the
    /// turntable top).
    ///
    /// `object_guess` (world <- sensor, the last object pose; `None` while the tracker has not
    /// located itself in a seeded or stored map) places the markers in the object's world, where
    /// the zones are judged: the turntable's top and axis stay put there however the turntable
    /// turns, and a held scanner's motion is in the guess. (Judged in the sensor frame, a
    /// held scanner's sway put far turntable stickers below the top and out of the object.)
    pub fn separate(&mut self, markers: &[Vec3], matching: &MatchConfig, frame_no: u64, object_guess: Option<&Transform>) -> Vec<Zone> {
        if !self.started {
            self.started = true;
            self.pose = Transform::default();
        }
        let predicted = match self.previous {
            Some(prev) => compose(&compose(&self.pose, &prev.inverse()), &self.pose),
            None => self.pose,
        };
        let mut zones = vec![Zone::Unknown; markers.len()];
        let mut is_scene = vec![false; markers.len()];
        self.measured = false;
        let scene: Vec<Vec3> = self.scene_positions();
        let fit = (scene.len() >= 3)
            // Four at least: three far table markers with a millimetre of depth noise tilted the
            // fit by 2.5 degrees, 20 mm at the sensor (simulator, 470 mm away).
            .then(|| register_near_min(markers, &scene, matching, &predicted, 4, matching.guess_gate_mm))
            .flatten()
            // A held scanner that moved on while too few scene markers were in view is beyond the
            // near search's gate when they come back: located again in the whole scene map (a few
            // tens of markers). Without this the scene pose froze for good in a held run at the
            // real turntable speed (simulator held-13, Global Marker step 2: 3.5 % of the fused
            // points table). The same for an undecided set below the top: it may turn, and further in
            // its first step than that gate.
            .or_else(|| ((self.moved || self.base_undecided()) && scene.len() >= 4).then(|| register_global(markers, &scene, matching)).flatten().filter(|m| m.inliers() >= 4))
            // Far table markers triangulate less precisely than near ones: a looser fit limit
            // than the object's, the inliers are within `inlier_mm` anyway.
            .filter(|m| m.rms_mm <= 1.0);
        match fit {
            Some(m) => {
                self.previous = Some(self.pose);
                self.pose = m.transform;
                self.measured = true;
                for &(s, t) in &m.pairs {
                    is_scene[s] = true;
                    let sm = &mut self.scene[t];
                    let n = sm.observations.min(50) as f32;
                    sm.position = (sm.position * n + m.transform.transform_point3(markers[s])) / (n + 1.0);
                    sm.observations += 1;
                }
            }
            None => {
                // Fewer than three scene markers in view: the ones there are recognised at the
                // predicted pose; the pose itself stays (a tripod does not move).
                self.previous = Some(self.pose);
                for (s, p) in markers.iter().enumerate() {
                    let t = predicted.transform_point3(*p);
                    if scene.iter().any(|q| q.distance(t) <= matching.inlier_mm) {
                        is_scene[s] = true;
                    }
                }
            }
        }
        // "Scanner moved": the table's markers away from where they were at the start, in the
        // sensor frame, in several frames in a row (judged at the markers, not at the sensor: a
        // small tilt of the fit is a large shift there).
        if self.measured {
            self.measured_once = true;
            let still = self.anchor;
            let shift = markers.iter().zip(&is_scene).filter(|(_, s)| **s).map(|(p, _)| self.pose.transform_point3(*p).distance(still.transform_point3(*p))).sum::<f32>()
                / is_scene.iter().filter(|s| **s).count().max(1) as f32;
            let turn = rotation_delta(&self.pose, &still).to_degrees();
            // Entering "moved" takes MOVED_FRAMES frames beyond 3 mm / 1 degree, leaving it as many
            // frames back within 1 mm / 0.3 degrees.
            let flips = if self.moved { shift < STILL_MM && turn < STILL_DEG } else { shift > MOVED_MM || turn > MOVED_DEG };
            self.moved_frames = if flips { self.moved_frames + 1 } else { 0 };
            if self.moved_frames >= MOVED_FRAMES {
                self.moved = !self.moved;
                self.moved_frames = 0;
            }
            self.report.scene_shift_mm = shift;
        }
        if let (None, Some(g)) = (self.world_from_table, object_guess) {
            // The first frame: the world is where the object pose puts it, the table frame is this
            // sensor frame (moved by the scene pose, identity so far).
            self.world_from_table = Some(compose(g, &self.pose.inverse()));
        }
        // A tracker that waits still has the pose of an earlier frame. The scene has moved on, and whether
        // it stands still or turns, the turntable's top and axis stay in place in it.
        let waiting_guess = self.world_from_table.filter(|_| self.object_waits && self.measured).map(|w| compose(&w, &self.pose));
        let object_guess = waiting_guess.as_ref().or(object_guess);
        // The region in the object's world, and the markers there.
        let world_region = self.region.zip(self.world_from_table).map(|(r, w)| r.transformed(&w));
        let world: Option<Vec<Vec3>> = object_guess.map(|g| markers.iter().map(|p| g.transform_point3(*p)).collect());
        if let (Some(r), Some(world), false) = (world_region, world.as_ref(), self.region_checked) {
            let on_top = world
                .iter()
                .filter(|q| {
                    let q = **q;
                    let radial = (q - r.center) - r.normal * r.normal.dot(q - r.center);
                    (r.normal.dot(q) - r.offset).abs() <= r.plane_tol_mm && radial.length() <= r.radius_mm
                })
                .count();
            if on_top >= 3 {
                self.region_checked = true;
                if !self.region_from_markers {
                    if let Some(w) = self.world_from_table {
                        self.rejudge_layer_seeds(&r, &w);
                        // This frame's markers of the dropped scene markers are not the scene's.
                        let scene = self.scene_positions();
                        for (s, p) in markers.iter().enumerate() {
                            let t = self.pose.transform_point3(*p);
                            is_scene[s] = is_scene[s] && scene.iter().any(|q| q.distance(t) <= matching.inlier_mm.max(DECIDE_STILL_MM));
                        }
                    }
                }
            } else {
                self.region_misses += 1;
                if self.region_misses >= REGION_CHECK_FRAMES {
                    // Only a depth region is ever unchecked (the markers' one is checked by
                    // construction): drop it, and fall back to the markers' region if there was one.
                    self.dropped_region = self.region;
                    self.region_refused = true;
                    self.region = self.marker_region;
                    self.region_from_markers = self.marker_region.is_some();
                    self.region_checked = self.marker_region.is_some();
                    if self.region.is_none() {
                        log::warn!("marker tracking: the turntable region carries no markers on its top; telling table from turntable markers by motion only");
                    } else {
                        log::warn!("marker tracking: the depth's turntable region carries no markers on its top; back to the markers' layers");
                    }
                }
            }
        }
        // The region the zones come from (the check may have swapped it): a checked one; while a
        // depth region that replaced the markers' one is not checked yet, still the markers' one.
        let (effective, from_layers) = match (self.region, self.region_checked) {
            (Some(r), true) => (Some(r), self.region_from_markers),
            _ => (self.marker_region, true),
        };
        let region = effective.zip(self.world_from_table).map(|(r, w)| r.transformed(&w));
        self.report.region = region.is_some();
        if let (Some(r), Some(w), Some(guess)) = (&region, world.as_ref(), object_guess) {
            self.judge_base(markers, &mut is_scene, r, w, guess, matching);
        }
        for s in 0..markers.len() {
            zones[s] = if is_scene[s] {
                Zone::Static
            } else {
                match (&region, world.as_ref()) {
                    (Some(r), Some(w)) => self.zone_in(r, w[s]),
                    _ => Zone::Unknown,
                }
            };
        }
        // Static by geometry and not in the scene map yet: followed until seen often enough.
        // Not while the scene pose is stale (a moved scanner, fewer than four scene markers this
        // frame): their table positions would be wrong, and a held scanner then filled the scene
        // map with copies of the same stickers (40 scene markers for 13 stickers, simulator).
        let fresh_pose = self.table_frame_valid();
        for (_, p) in markers.iter().enumerate().filter(|(s, _)| fresh_pose && !is_scene[*s] && zones[*s] == Zone::Static) {
            let t = self.pose.transform_point3(*p);
            self.follow(None, t, frame_no, true, from_layers, false);
        }
        self.base.missed = if self.base_undecided() && !self.measured { self.base.missed + 1 } else { 0 };
        // Undecided ones below the top: enough of them are a rigid set of their own and wait in the
        // scene map for the verdict. A few, or with the table's own markers to measure against, are
        // told apart one by one ([`classify`](Self::classify)); so are those a given object map may hold.
        let below: Vec<usize> = (0..markers.len()).filter(|&s| zones[s] == Zone::Below).collect();
        let mut waiting = self.scene.iter().filter(|m| m.provisional).count();
        if self.base.missed >= SET_MISSES && below.len() >= SET_MARKERS {
            // Its markers turned out of view before others had joined it: nothing can join a set
            // without a pose, so it would stay undecided for good.
            self.scene.retain(|m| !m.provisional);
            self.candidates.retain(|c| !c.provisional);
            self.base = BaseLayer::default();
            let here = self.world_from_table.map(|w| compose(&w, &self.pose));
            self.restart_scene(if self.object_waits { here.as_ref() } else { object_guess });
            waiting = 0;
        }
        let fresh_pose = self.table_frame_valid();
        let as_a_set = !self.object_known && self.scene.len() - waiting < SET_MARKERS && waiting + below.len() >= SET_MARKERS;
        if as_a_set {
            if waiting == 0 && fresh_pose && below.len() >= SET_MARKERS {
                // The whole set at its first sighting: on a fast turntable its outer markers move
                // further in one frame than a second sighting is searched for, the set as one is found.
                self.candidates.retain(|c| !c.provisional);
                let seeds: Vec<Vec3> = below.iter().map(|&s| self.pose.transform_point3(markers[s])).collect();
                self.add_scene_seeded(&seeds, 5.0, false, true);
            }
            for s in below {
                if fresh_pose {
                    self.follow(None, self.pose.transform_point3(markers[s]), frame_no, true, false, true);
                }
                zones[s] = Zone::Static;
            }
        }
        self.promote_static();
        self.forget_old(frame_no);
        self.report.static_markers = zones.iter().filter(|z| **z == Zone::Static).count();
        self.report.object_markers = markers.len() - self.report.static_markers;
        self.report.scene_size = self.scene.len();
        self.report.scanner_moved = self.moved && !self.base_undecided();
        self.report.scene_turn_deg = rotation_delta(&self.pose, &self.anchor).to_degrees();
        zones
    }

    /// [`CarrierRegion::zone`] with what motion has shown about the markers below the top.
    fn zone_in(&self, region: &CarrierRegion, p: Vec3) -> Zone {
        let zone = region.zone(p);
        let depth = region.offset - region.normal.dot(p);
        if zone != Zone::Below {
            zone
        } else if self.base_turns() && depth <= self.base.turns_to_mm + region.plane_tol_mm {
            Zone::Object
        } else if self.base.still_from_mm.is_some_and(|from| depth >= from - region.plane_tol_mm) {
            Zone::Static
        } else {
            Zone::Below
        }
    }

    /// Decides whether the set of markers below the top stands still or turns with the object
    /// ([`BaseLayer`]). `world`, `region`: in the object's world, `guess` world <- sensor.
    fn judge_base(&mut self, markers: &[Vec3], is_scene: &mut [bool], region: &CarrierRegion, world: &[Vec3], guess: &Transform, matching: &MatchConfig) {
        self.base.at_rest = false;
        if !self.measured || !self.base_undecided() {
            return;
        }
        let on_object = |s: &usize| !is_scene[*s] && matches!(region.zone(world[*s]), Zone::Object | Zone::Rim);
        let top: Vec<Vec3> = (0..markers.len()).filter(on_object).map(|s| self.pose.transform_point3(markers[s])).collect();
        let base = &mut self.base;
        let Some(start) = base.start else {
            if top.len() >= TOP_MARKERS {
                base.start = Some(self.pose);
                base.top = top;
                (base.turn_start, base.turn_frames, base.turn_axis, base.impure) = (Some(self.pose), 0, None, 0);
            }
            return;
        };
        base.frames += 1;
        base.turn_frames += 1;
        let nearest = |p: &Vec3| base.top.iter().map(|q| q.distance(*p)).fold(f32::INFINITY, f32::min);
        let still = top.iter().filter(|p| nearest(p) <= DECIDE_STILL_MM).count();
        let moved = top.iter().filter(|p| nearest(p) >= DECIDE_BASELINE_MM).count();
        let new = top.iter().filter(|p| nearest(p) >= 2.0 * DECIDE_BASELINE_MM).count();
        base.at_rest = still >= 1 && still + new == top.len() && new <= still;
        // The turn about the turntable's axis alone: a tilt of the scanner says nothing.
        let axis = self.pose.rotation * (guess.rotation.conjugate() * region.normal);
        let from = base.turn_start.unwrap_or(start);
        let turn = self.pose.rotation * from.rotation.conjugate();
        let angle = turn_about(axis, turn).to_degrees();
        let mut clean = true;
        if angle >= BASE_AXIS_DEG {
            let mut own = turn.xyz().normalize_or_zero();
            let first = *base.turn_axis.get_or_insert(own);
            if own.dot(first) < 0.0 {
                own = -own;
            }
            clean = own.angle_between(first).to_degrees() <= BASE_AXIS_TOL_DEG && own.dot(self.pose.translation - from.translation).abs() <= BASE_SLIDE_MM;
        }
        base.impure = if clean { 0 } else { base.impure + 1 };
        let turned = clean && angle >= BASE_TURN_DEG && base.turn_frames >= BASE_FRAMES;
        if base.impure >= BASE_VOTES {
            // The turn is measured anew from here; the set stays undecided.
            (base.turn_start, base.turn_frames, base.turn_axis, base.impure) = (Some(self.pose), 0, None, 0);
        }
        // At rest against the top's markers: new ones that come into view belong to it as well.
        let at_rest = still >= TOP_MARKERS && moved < still;
        base.votes_turns = if at_rest && turned { base.votes_turns + 1 } else { 0 };
        base.votes_still = if moved >= 3 && still <= 1 { base.votes_still + 1 } else { 0 };
        if at_rest {
            let new: Vec<Vec3> = top.iter().copied().filter(|p| nearest(p) >= 2.0 * DECIDE_BASELINE_MM).collect();
            base.top.extend(new);
        }
        base.unsure = if at_rest || base.votes_still > 0 || top.is_empty() { 0 } else { base.unsure + 1 };
        if base.unsure >= BASE_FRAMES {
            // Other markers are in view on the top than at the start: compare with those from here on.
            (base.start, base.frames, base.unsure) = (None, 0, 0);
            (base.turn_start, base.turn_frames, base.turn_axis, base.impure) = (None, 0, None, 0);
            return;
        }
        if base.votes_turns < BASE_VOTES && base.votes_still < BASE_VOTES {
            return;
        }
        let turns = base.votes_turns >= BASE_VOTES;
        // How deep the markers lie that this holds for: those of the set seen in this frame.
        let set: Vec<Vec3> = self.scene.iter().filter(|m| m.provisional).map(|m| m.position).collect();
        let of_the_set = |s: usize| set.iter().any(|q| q.distance(self.pose.transform_point3(markers[s])) <= matching.inlier_mm);
        let depths = (0..markers.len()).filter(|&s| is_scene[s] && of_the_set(s)).map(|s| region.offset - region.normal.dot(world[s]));
        if turns {
            self.base.turns_to_mm = depths.fold(0.0, f32::max);
            // (A marker seen only once or twice more than its seeding may be a false dot.)
            let seen: Vec<Vec3> = self.scene.iter().filter(|m| m.provisional && m.observations >= SCENE_SIGHTINGS + 3).map(|m| m.position).collect();
            self.base.joining = placed_by(&self.base.ties, &seen);
            log::warn!("marker tracking: the markers {:.0} mm below the turntable top turn with the object: that top is a face of the part", self.base.turns_to_mm);
            (0..markers.len()).filter(|&s| of_the_set(s)).collect::<Vec<_>>().into_iter().for_each(|s| is_scene[s] = false);
            self.scene.retain(|m| !m.provisional);
            self.candidates.retain(|c| !c.provisional);
            self.restart_scene(Some(guess));
        } else {
            self.base.still_from_mm = depths.reduce(f32::min);
            self.scene.iter_mut().for_each(|m| m.provisional = false);
            self.candidates.iter_mut().for_each(|c| c.provisional = false);
        }
    }

    /// The scene map lost its markers: the next ones define the scene pose again. `guess` (world <-
    /// sensor) keeps the turntable's region in its place for a scanner that has moved since the start.
    fn restart_scene(&mut self, guess: Option<&Transform>) {
        self.pose = guess.zip(self.world_from_table).map_or_else(Transform::default, |(g, w)| compose(&w.inverse(), g));
        self.anchor = self.pose;
        self.previous = None;
        self.moved = false;
        self.moved_frames = 0;
        self.measured = false;
        self.measured_once = false;
        self.report.scene_size = self.scene.len();
    }

    /// Notes the object pose of a frame (world <- sensor) the first time one is known: the
    /// relation of the object world to the table at the start.
    pub fn note_object_pose(&mut self, object_pose: &Transform) {
        if self.world_from_table.is_none() {
            self.world_from_table = Some(compose(object_pose, &self.pose.inverse()));
        }
    }

    /// A good fit of the object's map (world <- sensor), sure or not. It places the set below the top at
    /// some spot in the object's world; fits that agree on the spot confirm each other.
    pub fn note_fit(&mut self, object_pose: &Transform) {
        if self.base.at_rest {
            self.base.ties.push(compose(object_pose, &self.pose.inverse()));
        }
    }

    /// world <- sensor of this frame from the markers below the top, if the top's rest in them in this
    /// very frame and earlier frames have placed both ([`BaseLayer`]).
    pub fn set_pose(&self) -> Option<Transform> {
        if !self.base.at_rest || !self.base_undecided() {
            return None;
        }
        let set: Vec<Vec3> = self.scene.iter().filter(|m| m.provisional).map(|m| m.position).collect();
        let placed = placed_by(&self.base.ties, &set);
        let first = self.base.ties.first().filter(|_| !placed.is_empty())?;
        let turn = self.base.ties.iter().fold(glam::Quat::from_xyzw(0.0, 0.0, 0.0, 0.0), |sum, t| {
            sum + if t.rotation.dot(first.rotation) < 0.0 { -t.rotation } else { t.rotation }
        });
        let turn = turn.normalize();
        let mean = |points: &[Vec3]| points.iter().sum::<Vec3>() / points.len() as f32;
        let tie = Transform::from_rotation_translation(turn, mean(&placed) - turn * mean(&set));
        Some(compose(&tie, &self.pose))
    }

    /// Markers (world) that lay below the top and turned out to turn with the object, once.
    pub fn take_joining(&mut self) -> Vec<Vec3> {
        std::mem::take(&mut self.base.joining)
    }

    /// True if a pose of the object (world <- sensor) keeps the object where it was relative to
    /// the table at the start: what a pose from static markers looks like.
    pub fn keeps_table_still(&self, object_pose: &Transform, tol_mm: f32, tol_deg: f32) -> Option<bool> {
        let start = self.world_from_table?;
        let now = compose(object_pose, &self.pose.inverse());
        Some(now.translation.distance(start.translation) <= tol_mm && rotation_delta(&now, &start).to_degrees() <= tol_deg)
    }

    /// How far the object at `object_pose` (world <- sensor) has turned against the scene's markers
    /// since the start, degrees; `None` while they do not give a pose. About 0 if the "scene" turns
    /// with the object.
    pub fn turned_against_scene(&self, object_pose: &Transform) -> Option<f32> {
        let start = self.world_from_table.filter(|_| self.measured)?;
        Some(rotation_delta(&compose(object_pose, &self.pose.inverse()), &start).to_degrees())
    }

    /// Adds markers to the scene map (table frame), e.g. markers found to be static in the object
    /// map. Skips those within `merge_mm` of a scene marker.
    pub fn add_scene(&mut self, positions: &[Vec3], merge_mm: f32) {
        self.add_scene_seeded(positions, merge_mm, false, false);
    }

    /// Markers (sensor frame) below the top that a stored object map does not hold: they are the
    /// table's.
    pub fn note_not_on_object(&mut self, sensor: &[Vec3], frame_no: u64) {
        if self.table_frame_valid() {
            for p in sensor {
                self.follow(None, self.pose.transform_point3(*p), frame_no, true, false, false);
            }
        }
    }

    fn add_scene_seeded(&mut self, positions: &[Vec3], merge_mm: f32, from_layers: bool, provisional: bool) {
        for p in positions {
            if !self.scene.iter().any(|m| m.position.distance(*p) <= merge_mm) {
                self.scene.push(SceneMarker { position: *p, observations: SCENE_SIGHTINGS, from_layers, provisional });
            }
        }
        self.report.scene_size = self.scene.len();
    }

    /// A depth region has just been confirmed: the scene markers and candidates that a top taken
    /// from the markers' layers had seeded static, and that this region puts on or above the
    /// turntable top, are not the table's (the layers' "top" was a face of the object). They
    /// leave the scene; their markers are judged by this region from now on. With fewer than four
    /// scene markers left the scene pose starts again from the sensor (it may have followed them).
    /// `world_region`: the region in the object's world, `world_from_table` the relation.
    fn rejudge_layer_seeds(&mut self, world_region: &CarrierRegion, world_from_table: &Transform) {
        let zone = |p: Vec3| world_region.zone(world_from_table.transform_point3(p));
        let before = self.scene.len();
        // Those that may lie on the turntable under a part's foot wait for their motion.
        for m in self.scene.iter_mut().filter(|m| m.from_layers) {
            m.provisional = zone(m.position) == Zone::Below;
        }
        for c in self.candidates.iter_mut().filter(|c| c.from_layers) {
            c.provisional = zone(c.table) == Zone::Below;
        }
        let keep = |p: Vec3| matches!(zone(p), Zone::Static | Zone::Below);
        self.scene.retain(|m| !m.from_layers || keep(m.position));
        self.candidates.retain(|c| !c.from_layers || keep(c.table));
        let dropped = before - self.scene.len();
        if dropped > 0 {
            log::warn!("marker tracking: {dropped} markers taken for the table from the markers' layers lie on the turntable: back to the object");
            if self.scene.len() < SET_MARKERS {
                self.restart_scene(None);
            }
            self.report.scene_size = self.scene.len();
        }
    }

    pub fn count_relabelled(&mut self, n: usize) {
        self.report.relabelled += n;
    }

    /// Follows the markers of a frame that are in neither map (`object_pose`: world <- sensor of
    /// this frame, from the object's markers; `sensor` positions). Returns, per marker, what
    /// motion says, and the world positions of markers it found static (the caller drops object
    /// map markers there: they were mapped by mistake).
    pub fn classify(&mut self, sensor: &[Vec3], object_pose: &Transform, frame_no: u64) -> (Vec<Option<Label>>, Vec<Vec3>) {
        let mut labels = Vec::with_capacity(sensor.len());
        let mut found_static = Vec::new();
        // A stale table frame says nothing about motion (see `table_frame_valid`).
        let fresh_pose = self.table_frame_valid();
        for p in sensor {
            if !fresh_pose {
                labels.push(self.label_of(object_pose.transform_point3(*p)));
                continue;
            }
            let w = object_pose.transform_point3(*p);
            let t = self.pose.transform_point3(*p);
            if self.scene.iter().any(|m| m.position.distance(t) <= DECIDE_STILL_MM) {
                // On a scene marker already (seen at a pose the scene fit did not take).
                labels.push(Some(Label::Static));
                continue;
            }
            let i = self.follow(Some(w), t, frame_no, false, false, false);
            let label = i.and_then(|i| self.candidates[i].label);
            if let (Some(i), Some(Label::Static)) = (i, label) {
                let c = self.candidates.swap_remove(i);
                found_static.push(c.world0);
                self.add_scene(&[c.table], 5.0);
            }
            labels.push(label);
        }
        (labels, found_static)
    }

    /// The table frame of this frame is known: the scene pose was measured this frame, or the
    /// scanner has not been seen to move (a tripod; or no scene yet, when the table frame is the
    /// first sensor frame by definition).
    fn table_frame_valid(&self) -> bool {
        self.measured || !self.moved
    }

    /// The label motion gave a followed marker near `world` (object world), without following it.
    fn label_of(&self, world: Vec3) -> Option<Label> {
        self.candidates.iter().find(|c| !c.geometry_static && c.world.distance(world) <= 5.0).and_then(|c| c.label)
    }

    /// Updates (or starts) the candidate for one sighting; returns its index. `world` is `None`
    /// for a static-by-geometry marker (followed in the table frame only).
    fn follow(&mut self, world: Option<Vec3>, table: Vec3, frame_no: u64, geometry_static: bool, from_layers: bool, provisional: bool) -> Option<usize> {
        const MERGE_MM: f32 = 5.0;
        let near = self
            .candidates
            .iter()
            .enumerate()
            .filter(|(_, c)| c.last_frame != frame_no)
            .filter_map(|(i, c)| {
                let dt = c.table.distance(table);
                let dw = world.map_or(f32::MAX, |w| if c.geometry_static { f32::MAX } else { c.world.distance(w) });
                let d = dt.min(dw);
                (d <= MERGE_MM).then_some((i, d))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| i);
        let i = match near {
            Some(i) => {
                let c = &mut self.candidates[i];
                let k = c.sightings.min(30) as f32;
                c.table = (c.table * k + table) / (k + 1.0);
                if let Some(w) = world {
                    if c.geometry_static && !geometry_static {
                        // First seen as static by geometry, now in the object's list: start the
                        // world track here.
                        c.geometry_static = false;
                        c.from_layers = false;
                        c.provisional = false;
                        c.world0 = w;
                        c.world = w;
                        c.table0 = table;
                    } else {
                        c.world = (c.world * k + w) / (k + 1.0);
                    }
                    let (dw, dt) = (w.distance(c.world0), table.distance(c.table0));
                    if dw.max(dt) >= DECIDE_BASELINE_MM {
                        if dw <= DECIDE_STILL_MM.max(dt / 4.0) {
                            c.votes_object += 1;
                        } else if dt <= DECIDE_STILL_MM.max(dw / 4.0) {
                            c.votes_static += 1;
                        }
                    }
                    if c.votes_object >= DECIDE_VOTES && c.votes_object > 2 * c.votes_static {
                        c.label = Some(Label::Object);
                    } else if c.votes_static >= DECIDE_VOTES && c.votes_static > 2 * c.votes_object {
                        c.label = Some(Label::Static);
                    }
                }
                c.sightings += 1;
                c.last_frame = frame_no;
                i
            }
            None => {
                let w = world.unwrap_or(Vec3::ZERO);
                self.candidates.push(Candidate {
                    world0: w,
                    table0: table,
                    world: w,
                    table,
                    sightings: 1,
                    last_frame: frame_no,
                    votes_object: 0,
                    votes_static: 0,
                    label: None,
                    geometry_static,
                    from_layers,
                    provisional,
                });
                self.candidates.len() - 1
            }
        };
        Some(i)
    }

    fn promote_static(&mut self) {
        let mut i = 0;
        while i < self.candidates.len() {
            let c = &self.candidates[i];
            if c.geometry_static && c.sightings >= SCENE_SIGHTINGS {
                let (p, from_layers, provisional) = (c.table, c.from_layers, c.provisional);
                self.candidates.swap_remove(i);
                self.add_scene_seeded(&[p], 5.0, from_layers, provisional);
            } else {
                i += 1;
            }
        }
    }

    fn forget_old(&mut self, frame_no: u64) {
        self.candidates.retain(|c| frame_no.saturating_sub(c.last_frame) <= CANDIDATE_GAP_FRAMES);
    }
}

/// The part of `turn` that is about the unit vector `axis`, radians.
fn turn_about(axis: Vec3, turn: glam::Quat) -> f32 {
    let half = axis.dot(turn.xyz()).atan2(turn.w).abs();
    2.0 * half.min(std::f32::consts::PI - half)
}

/// `points` moved by the mean of `ties`; none if there are too few or they do not agree.
fn placed_by(ties: &[Transform], points: &[Vec3]) -> Vec<Vec3> {
    if ties.len() < TIE_FRAMES {
        return Vec::new();
    }
    let mean = |p: &Vec3| ties.iter().map(|t| t.transform_point3(*p)).sum::<Vec3>() / ties.len() as f32;
    let placed: Vec<Vec3> = points.iter().map(mean).collect();
    let agree = points.iter().zip(&placed).all(|(p, q)| ties.iter().filter(|t| t.transform_point3(*p).distance(*q) > TIE_SPREAD_MM).count() * 5 <= ties.len());
    if agree { placed } else { Vec::new() }
}

/// The turntable top from the markers alone (table frame, the sensor at the origin): two parallel
/// planes of at least three markers each, at least 5 mm apart; the one nearer the sensor along
/// their normal is the turntable's top (the scanner looks down at it). `None` with one layer
/// (turntable or table markers only, or a turntable as thin as a sticker: motion decides then).
pub fn marker_layers(points: &[Vec3]) -> Option<CarrierRegion> {
    let n = points.len();
    if !(6..=MAX_LAYER_MARKERS).contains(&n) {
        return None;
    }
    let best_plane = |idx: &[usize], parallel_to: Option<Vec3>| best_plane(points, idx, parallel_to);
    let all: Vec<usize> = (0..n).collect();
    let (n1, _, in1) = best_plane(&all, None)?;
    let rest: Vec<usize> = all.iter().copied().filter(|i| !in1.contains(i)).collect();
    let (n2, _, in2) = best_plane(&rest, Some(n1))?;
    // Both offsets along one normal.
    let normal = (n1 + n2).normalize();
    let centroid = |idx: &[usize]| idx.iter().map(|&i| points[i]).sum::<Vec3>() / idx.len() as f32;
    let (c1, c2) = (centroid(&in1), centroid(&in2));
    let gap = (normal.dot(c1) - normal.dot(c2)).abs();
    if gap < MIN_GAP_MM {
        return None;
    }
    let top = if normal.dot(c1) > normal.dot(c2) { c1 } else { c2 };
    // The cylinder is wide: the height says turntable or table, motion the rest.
    Some(CarrierRegion { normal, offset: normal.dot(top), center: top, radius_mm: 1000.0, height_mm: 1000.0, plane_tol_mm: (gap / 2.5).min(3.0), base_mm: 0.0 })
}

const LAYER_INLIER_MM: f32 = 1.0;
const MIN_GAP_MM: f32 = 5.0;
const MAX_LAYER_MARKERS: usize = 60;

/// Whether the markers lie on one plane (all but one of them, at least four): nothing for the
/// geometry to tell apart.
pub fn one_layer(points: &[Vec3]) -> bool {
    let n = points.len();
    if !(4..=MAX_LAYER_MARKERS).contains(&n) {
        return n < 4;
    }
    let all: Vec<usize> = (0..n).collect();
    best_plane(points, &all, None).is_some_and(|b| b.2.len() + 1 >= n)
}

/// The plane through three of `idx` with the most inliers among them (normal towards the sensor
/// at the origin), optionally within 8 degrees of `parallel_to`; at least three inliers.
fn best_plane(points: &[Vec3], idx: &[usize], parallel_to: Option<Vec3>) -> Option<(Vec3, f32, Vec<usize>)> {
    let mut best: Option<(Vec3, f32, Vec<usize>)> = None;
    for a in 0..idx.len() {
        for b in a + 1..idx.len() {
            for c in b + 1..idx.len() {
                let (pa, pb, pc) = (points[idx[a]], points[idx[b]], points[idx[c]]);
                let cross = (pb - pa).cross(pc - pa);
                if cross.length() < 100.0 {
                    continue; // nearly collinear (or a tiny triangle)
                }
                let mut normal = cross.normalize();
                if normal.dot(-pa) < 0.0 {
                    normal = -normal;
                }
                if parallel_to.is_some_and(|q| normal.dot(q) < 8f32.to_radians().cos()) {
                    continue;
                }
                let offset = normal.dot(pa);
                let inliers: Vec<usize> = idx.iter().copied().filter(|&i| (normal.dot(points[i]) - offset).abs() <= LAYER_INLIER_MM).collect();
                if best.as_ref().is_none_or(|b| inliers.len() > b.2.len()) {
                    best = Some((normal, offset, inliers));
                }
            }
        }
    }
    best.filter(|b| b.2.len() >= 3)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn region() -> CarrierRegion {
        CarrierRegion { normal: Vec3::Z, offset: 0.0, center: Vec3::ZERO, radius_mm: 110.0, height_mm: 150.0, plane_tol_mm: 3.0, base_mm: 0.0 }
    }

    #[test]
    fn zones_follow_the_turntable_top_and_the_cylinder() {
        let r = region();
        assert_eq!(r.zone(Vec3::new(90.0, 0.0, 0.3)), Zone::Object, "a sticker on the top");
        assert_eq!(r.zone(Vec3::new(10.0, 20.0, 40.0)), Zone::Object, "a sticker on the object");
        assert_eq!(r.zone(Vec3::new(140.0, 0.0, -8.0)), Zone::Static, "the table, 8 mm lower");
        assert_eq!(r.zone(Vec3::new(40.0, 0.0, -8.0)), Zone::Static, "below the top even inside");
        let foot = CarrierRegion { base_mm: 12.0, ..r };
        assert_eq!(foot.zone(Vec3::new(140.0, 0.0, -12.5)), Zone::Below, "on the turntable, if the top is a foot's");
        assert_eq!(foot.zone(Vec3::new(140.0, 0.0, -20.0)), Zone::Static, "below the foot: the table in any case");
        assert_eq!(r.zone(Vec3::new(150.0, 0.0, 0.5)), Zone::Rim, "level with the top, outside the cylinder: a big turntable's rim");
        assert_eq!(r.zone(Vec3::new(150.0, 0.0, 20.0)), Zone::Unclear, "above the top, outside the cylinder");
        let moved = r.transformed(&Transform::from_rotation_translation(glam::Quat::from_rotation_x(0.3), Vec3::new(5.0, 6.0, 7.0)));
        let p = Transform::from_rotation_translation(glam::Quat::from_rotation_x(0.3), Vec3::new(5.0, 6.0, 7.0)).transform_point3(Vec3::new(140.0, 0.0, -8.0));
        assert_eq!(moved.zone(p), Zone::Static, "a moved region keeps its zones");
    }

    /// Six stickers on a round top (world z = 0) and seven 12 mm below it, further out, seen by a scanner
    /// 300 mm above. In each frame: how far the top, the low ones and the scanner have turned about
    /// the axis, degrees.
    struct Layers {
        split: SceneSplit,
        frame: u64,
    }

    impl Layers {
        fn top() -> Vec<Vec3> {
            [(70.0, 0.1), (95.0, 1.2), (80.0, 2.1), (100.0, 3.3), (75.0, 4.4), (90.0, 5.4)].iter().map(|&(r, a): &(f32, f32)| Vec3::new(r * a.cos(), r * a.sin(), 0.0)).collect()
        }

        fn low() -> Vec<Vec3> {
            [(130.0, 0.4), (155.0, 1.1), (142.0, 2.3), (170.0, 2.9), (136.0, 4.0), (150.0, 4.9), (163.0, 5.9)].iter().map(|&(r, a): &(f32, f32)| Vec3::new(r * a.cos(), r * a.sin(), -12.0)).collect()
        }

        fn new() -> Self {
            let mut split = SceneSplit::new();
            split.set_region(Some(CarrierRegion { base_mm: 12.0, offset: -300.0, center: Vec3::new(0.0, 0.0, -300.0), ..region() }));
            Self { split, frame: 0 }
        }

        /// The zones of the top's and of the low stickers, and the true world <- sensor.
        fn see(&mut self, top: f32, low: f32, scanner: f32) -> (Vec<Zone>, Vec<Zone>, Transform) {
            self.see_held(top, low, scanner, 0.0, 0.0)
        }

        /// [`see`](Self::see) with a scanner held in the hand: `lift` mm higher and leant by `lean`
        /// degrees.
        fn see_held(&mut self, top: f32, low: f32, scanner: f32, lift: f32, lean: f32) -> (Vec<Zone>, Vec<Zone>, Transform) {
            self.frame += 1;
            let turn = |deg: f32| glam::Quat::from_rotation_z(deg.to_radians());
            let room = Transform::from_rotation_translation(turn(scanner) * glam::Quat::from_rotation_x(lean.to_radians()), Vec3::Z * (300.0 + lift));
            let seen = |points: Vec<Vec3>, deg: f32| points.into_iter().map(move |p| room.inverse().transform_point3(turn(deg) * p)).collect::<Vec<_>>();
            let truth = compose(&Transform::from_rotation_translation(turn(-top), Vec3::ZERO), &room);
            let markers = [seen(Self::top(), top), seen(Self::low(), low)].concat();
            let zones = self.split.separate(&markers, &MatchConfig::default(), self.frame, Some(&truth));
            self.split.note_object_pose(&truth);
            self.split.note_fit(&truth);
            (zones[..6].to_vec(), zones[6..].to_vec(), truth)
        }
    }

    /// Review of 2026-12-23: the plane lay on a part's round foot, and the stickers on the turntable
    /// below it were taken for the still table's for the whole pass.
    #[test]
    fn markers_below_a_foot_wait_until_a_long_turn_shows_that_they_turn() {
        let mut layers = Layers::new();
        for k in 0..29 {
            let deg = 3.0 * k as f32;
            let (top, low, truth) = layers.see(deg, deg, 0.0);
            assert!(top.iter().all(|z| *z == Zone::Object), "{deg} deg: {top:?}");
            assert!(low.iter().all(|z| *z == Zone::Static), "{deg} deg, kept out of the object: {low:?}");
            assert!(layers.split.base_undecided() && !layers.split.base_turns());
            if k > 5 {
                // At rest against the top's: they place the object all the same.
                let pose = layers.split.set_pose().expect("a pose from the set");
                assert!(pose.translation.distance(truth.translation) < 0.2 && rotation_delta(&pose, &truth).to_degrees() < 0.1, "{deg} deg: {pose:?}");
            }
        }
        for k in 29..36 {
            let undecided = layers.split.base_undecided();
            layers.see(3.0 * k as f32, 3.0 * k as f32, 0.0);
            if undecided && !layers.split.base_undecided() {
                println!("the verdict falls at frame {k}");
            }
        }
        assert!(layers.split.base_turns() && !layers.split.base_undecided());
        let joining = layers.split.take_joining();
        assert_eq!(joining.len(), 7);
        assert!(Layers::low().iter().all(|p| joining.iter().any(|q| q.distance(*p) < 0.3)), "{joining:?}");
        let (_, low, _) = layers.see(108.0, 108.0, 0.0);
        assert!(low.iter().all(|z| *z == Zone::Object), "{low:?}");
    }

    #[test]
    fn markers_on_the_still_table_never_belong_to_a_disc_above_them() {
        let mut layers = Layers::new();
        for k in 0..60 {
            let deg = 2.0 * k as f32;
            let (top, low, _) = layers.see(deg, 0.0, 0.0);
            assert!(top.iter().all(|z| *z == Zone::Object) && low.iter().all(|z| *z == Zone::Static), "{deg} deg: {top:?} {low:?}");
            assert!(layers.split.set_pose().is_none() || deg == 0.0, "{deg} deg: the still table must not place the object");
        }
        assert!(!layers.split.base_undecided() && !layers.split.base_turns());
        assert_eq!(layers.split.scene_positions().len(), 7);
    }

    /// A turntable that has not started yet, and a scanner held in the hand that moves around it by
    /// 40 degrees: against the sensor everything turns.
    #[test]
    fn a_scanner_moving_around_a_turntable_at_rest_proves_nothing() {
        let mut layers = Layers::new();
        for k in 0..80 {
            let scanner = 20.0 * (k as f32 * 0.1).sin();
            let (_, low, truth) = layers.see(0.0, 0.0, scanner);
            assert!(low.iter().all(|z| *z == Zone::Static), "frame {k}: {low:?}");
            if let Some(pose) = layers.split.set_pose() {
                assert!(rotation_delta(&pose, &truth).to_degrees() < 0.1);
            }
        }
        assert!(layers.split.base_undecided() && !layers.split.base_turns(), "nothing is decided yet");
        for k in 1..40 {
            let (_, low, truth) = layers.see(2.0 * k as f32, 0.0, 20.0 * (8.0 + k as f32 * 0.1).sin());
            assert!(low.iter().all(|z| *z == Zone::Static), "frame {k} of the turn: {low:?}");
            if let Some(pose) = layers.split.set_pose() {
                assert!(rotation_delta(&pose, &truth).to_degrees() < 1.0, "frame {k} of the turn");
            }
        }
        assert!(!layers.split.base_undecided() && !layers.split.base_turns(), "the table's");
    }

    /// Review markers-3: the turntable has not started, and the user walks 120 degrees round it.
    /// Against the scanner everything turns, but a hand keeps neither its height nor its lean over
    /// 90 degrees, so it is no turn about one fixed axis and decides nothing. (A walk at exactly one
    /// height and lean looks like a turn, from the markers alone.)
    #[test]
    fn walking_round_a_turntable_at_rest_is_no_turn() {
        let mut layers = Layers::new();
        let held = |k: i32| {
            let a = k as f32 * std::f32::consts::TAU / 30.0;
            (20.0 * a.sin(), 4.0 * (2.0 * a).sin())
        };
        for k in 0..=60 {
            let (lift, lean) = held(k);
            let (_, low, _) = layers.see_held(0.0, 0.0, 2.0 * k as f32, lift, lean);
            assert!(low.iter().all(|z| *z == Zone::Static), "frame {k} of the walk: {low:?}");
            assert!(!layers.split.base_turns(), "frame {k} of the walk: walking was taken for turning");
        }
        assert!(layers.split.take_joining().is_empty());
        // Now the turntable starts.
        let (lift, lean) = held(60);
        for k in 1..60 {
            let (_, low, truth) = layers.see_held(2.0 * k as f32, 0.0, 120.0, lift, lean);
            assert!(low.iter().all(|z| *z == Zone::Static), "frame {k} of the turn: {low:?}");
            if let Some(pose) = layers.split.set_pose() {
                assert!(rotation_delta(&pose, &truth).to_degrees() < 1.0, "frame {k} of the turn");
            }
        }
        assert!(!layers.split.base_undecided() && !layers.split.base_turns(), "the table's");
    }

    #[test]
    fn two_marker_layers_give_the_turntable_top() {
        // The sensor 300 mm above, looking down -Z in this frame: turntable stickers at z = -300,
        // table stickers 8 mm lower and further out.
        let mut points: Vec<Vec3> = (0..8).map(|k| {
            let a = k as f32 * 0.8;
            Vec3::new(90.0 * a.cos(), 90.0 * a.sin(), -300.0 + 0.2 * (k % 3) as f32)
        }).collect();
        points.extend((0..6).map(|k| {
            let a = k as f32 * 1.1 + 0.3;
            Vec3::new(150.0 * a.cos(), 150.0 * a.sin(), -308.0)
        }));
        let r = marker_layers(&points).expect("two layers");
        for (k, p) in points.iter().enumerate() {
            assert_eq!(r.zone(*p), if k < 8 { Zone::Object } else { Zone::Static }, "marker {k}");
        }
        // One layer: nothing to tell apart, and nothing to wait for.
        assert!(marker_layers(&points[..8]).is_none());
        assert!(one_layer(&points[..8]) && !one_layer(&points));
    }

    #[test]
    fn motion_over_a_long_baseline_labels_a_marker_and_small_steps_do_not() {
        let mut split = SceneSplit::new();
        let _ = split.separate(&[], &MatchConfig::default(), 1, None);
        // A marker 100 mm from the axis on the turntable; the object pose turns 0.15 deg a frame
        // (real USB speed); the sensor and the table stand still.
        let mut label = None;
        let mut decided_at = 0;
        for k in 0..200u64 {
            let angle = (0.15f32 * k as f32).to_radians();
            let object = Transform::from_rotation_translation(glam::Quat::from_rotation_z(-angle), Vec3::ZERO);
            // Sensor position of a point fixed on the turntable at (100, 0, 0) in the world.
            let sensor = object.inverse().transform_point3(Vec3::new(100.0, 0.0, 0.0));
            let noise = Vec3::new(((k * 7) % 5) as f32 * 0.08, ((k * 3) % 4) as f32 * 0.08, 0.0);
            let (labels, _) = split.classify(&[sensor + noise], &object, k + 2);
            if labels[0].is_some() && label.is_none() {
                label = labels[0];
                decided_at = k;
            }
        }
        assert_eq!(label, Some(Label::Object));
        // 3 mm at 100 mm is 1.7 deg: not before ~12 frames at 0.15 deg a frame.
        assert!(decided_at >= 10, "decided after {decided_at} frames");

        // A static marker under the same turning object pose: static.
        let mut split = SceneSplit::new();
        let _ = split.separate(&[], &MatchConfig::default(), 1, None);
        let mut found = Vec::new();
        for k in 0..200u64 {
            let angle = (0.15f32 * k as f32).to_radians();
            let object = Transform::from_rotation_translation(glam::Quat::from_rotation_z(-angle), Vec3::ZERO);
            let (_, statics) = split.classify(&[Vec3::new(140.0, 0.0, -8.0)], &object, k + 2);
            found.extend(statics);
        }
        assert_eq!(found.len(), 1, "labelled static once, then in the scene map");
        assert_eq!(split.scene_positions().len(), 1);
        // From then on it is taken out of the frame before the object is searched.
        let zones = split.separate(&[Vec3::new(140.0, 0.0, -8.0)], &MatchConfig::default(), 300, None);
        assert_eq!(zones, vec![Zone::Static]);
    }

    /// Markers on two parallel layers facing the sensor (normal -Y, the sensor at the origin):
    /// `upper` at y = 250, `lower` at y = 300.
    fn layers(upper: usize, lower: usize) -> Vec<Vec3> {
        let mut p: Vec<Vec3> = (0..upper).map(|k| Vec3::new(40.0 + 17.0 * k as f32, 250.0, -20.0 + 13.0 * (k % 3) as f32)).collect();
        p.extend((0..lower).map(|k| Vec3::new(10.0 + 23.0 * k as f32, 300.0, 30.0 - 11.0 * (k % 4) as f32)));
        p
    }

    #[test]
    fn layer_seeds_on_a_box_top_leave_the_scene_when_the_depth_region_comes() {
        // A box top with 4 stickers 50 mm above a turntable with 6: the markers' layers take the
        // box top for the turntable top (review 2026-12-12), and the turntable's stickers are
        // seeded static and enter the scene map.
        let markers = layers(4, 6);
        let mut split = SceneSplit::new();
        assert!(!split.wait_for_region(&markers), "two layers settle the region at once");
        let cfg = MatchConfig::default();
        for f in 1..=3 {
            let zones = split.separate(&markers, &cfg, f, Some(&Transform::default()));
            assert!(zones[..4].iter().all(|z| *z == Zone::Object) && zones[4..].iter().all(|z| *z == Zone::Static), "frame {f}: {zones:?}");
        }
        assert_eq!(split.scene_positions().len(), 6);

        // The depth finds the real turntable top (y = 300): it replaces the markers' region, and
        // once its top carries three markers the layer-seeded scene markers on it leave the scene.
        let depth = CarrierRegion { normal: -Vec3::Y, offset: -300.0, center: Vec3::new(60.0, 300.0, 0.0), radius_mm: 150.0, height_mm: 120.0, plane_tol_mm: 3.0, base_mm: 0.0 };
        split.set_region(Some(depth));
        let zones = split.separate(&markers, &cfg, 4, Some(&Transform::default()));
        assert!(zones.iter().all(|z| *z == Zone::Object), "turntable and box top are the object's: {zones:?}");
        assert!(split.scene_positions().is_empty() && split.scene_motion().is_none(), "the scene starts again");
        assert!(split.report().region);

        // A real table layer 10 mm below the turntable stays in the scene through the same switch.
        let table: Vec<Vec3> = (0..5).map(|k| {
            let a = 0.3 + 1.2 * k as f32;
            Vec3::new(60.0 + 130.0 * a.cos(), 310.0, 130.0 * a.sin())
        }).collect();
        let turntable_and_table: Vec<Vec3> = markers[4..].iter().chain(&table).copied().collect();
        let mut split = SceneSplit::new();
        assert!(!split.wait_for_region(&turntable_and_table));
        for f in 1..=3 {
            split.separate(&turntable_and_table, &cfg, f, Some(&Transform::default()));
        }
        assert_eq!(split.scene_positions().len(), 5, "the table layer");
        split.set_region(Some(depth));
        let zones = split.separate(&turntable_and_table, &cfg, 4, Some(&Transform::default()));
        assert_eq!(split.scene_positions().len(), 5, "kept: below the depth's top too");
        assert!(zones[..6].iter().all(|z| *z == Zone::Object) && zones[6..].iter().all(|z| *z == Zone::Static), "{zones:?}");

        // A depth region that carries no markers on its top is dropped after REGION_CHECK_FRAMES;
        // the markers' region stays in use meanwhile and comes back.
        let mut split = SceneSplit::new();
        assert!(!split.wait_for_region(&turntable_and_table));
        let wrong = CarrierRegion { offset: -400.0, center: Vec3::new(60.0, 400.0, 0.0), ..depth };
        for f in 1..=REGION_CHECK_FRAMES as u64 + 2 {
            split.set_region(Some(wrong));
            let zones = split.separate(&turntable_and_table, &cfg, f, Some(&Transform::default()));
            assert!(zones[..6].iter().all(|z| *z == Zone::Object) && zones[6..].iter().all(|z| *z == Zone::Static), "frame {f}: {zones:?}");
        }
        assert!(split.report().region);
        assert_eq!(split.scene_positions().len(), 5);
        assert!(split.region_refused(), "the depth source is told");

        // The same region again changes nothing, wider or not; a corrected one is taken and
        // checked anew.
        split.set_region(Some(wrong));
        split.set_region(Some(CarrierRegion { radius_mm: wrong.radius_mm + 10.0, ..wrong }));
        assert!(split.region_refused() && split.region_from_markers);
        split.set_region(Some(depth));
        assert!(!split.region_refused());
        let zones = split.separate(&turntable_and_table, &cfg, 20, Some(&Transform::default()));
        assert!(!split.region_from_markers && split.region_checked && !split.region_refused());
        assert!(zones[..6].iter().all(|z| *z == Zone::Object) && zones[6..].iter().all(|z| *z == Zone::Static), "{zones:?}");
    }

    #[test]
    fn scene_motion_is_applied_however_small_and_the_moved_flag_has_hysteresis() {
        // Six table markers at a hard (depth) region's table level: they enter the scene map
        // after two sightings; then the scanner shifts 2 mm (below the old 3 mm limit) and
        // later 5 mm.
        // (Irregular, as stickers are: a lattice lets a shifted copy of itself match.)
        let table: Vec<Vec3> = [(-62.0, -41.0), (-27.0, -12.0), (4.0, -37.0), (41.0, 3.0), (77.0, -29.0), (118.0, -8.0)].iter().map(|&(x, z)| Vec3::new(x, 310.0, z)).collect();
        let region = CarrierRegion { normal: -Vec3::Y, offset: -300.0, center: Vec3::new(60.0, 300.0, 0.0), radius_mm: 40.0, height_mm: 120.0, plane_tol_mm: 3.0, base_mm: 0.0 };
        // Three turntable stickers on the top inside the cylinder confirm the region.
        let top = [Vec3::new(50.0, 300.0, 0.0), Vec3::new(75.0, 300.0, 10.0), Vec3::new(60.0, 300.0, -25.0)];
        let cfg = MatchConfig::default();
        let mut split = SceneSplit::new();
        split.set_region(Some(region));
        let frame = |shift: Vec3| -> Vec<Vec3> { table.iter().chain(top.iter()).map(|p| *p - shift).collect() };
        let f = std::cell::Cell::new(0u64);
        let next = || {
            f.set(f.get() + 1);
            f.get()
        };
        let step = |split: &mut SceneSplit, shift: Vec3| split.separate(&frame(shift), &cfg, next(), Some(&Transform::default()));
        for _ in 0..3 {
            step(&mut split, Vec3::ZERO);
        }
        assert_eq!(split.scene_positions().len(), 6, "the table's markers are the scene");
        assert!(split.scene_motion().is_some_and(|m| m.translation.length() < 0.05), "measured: identity on a still scanner");
        // 2 mm: compensated at once, not "moved".
        let shift = Vec3::new(2.0, 0.0, 0.0);
        for _ in 0..8 {
            step(&mut split, shift);
        }
        let m = split.scene_motion().expect("measured");
        assert!(m.transform_point3(table[0] - shift).distance(table[0]) < 0.05, "a 2 mm sway is compensated: {:?}", m.translation);
        assert!(!split.report().scanner_moved);
        // 5 mm for five frames: moved. Then one quiet frame at 2 mm and back to 5: still moved.
        let far = Vec3::new(5.0, 0.0, 0.0);
        for _ in 0..MOVED_FRAMES {
            step(&mut split, far);
        }
        assert!(split.report().scanner_moved);
        step(&mut split, shift);
        assert!(split.report().scanner_moved, "one frame below 3 mm does not switch it off");
        assert!(split.scene_motion().is_some_and(|m| m.transform_point3(table[0] - shift).distance(table[0]) < 0.05), "and is still compensated");
        // Moved, and only two scene markers in view: the scene pose is stale this frame, so a new
        // table sticker in view is not added at a position computed with it (a held scanner
        // filled the scene map with copies of its stickers that way: 40 for 13, and 5.8 % of the
        // fused points were table in held-13-s8).
        let new_sticker = Vec3::new(30.0, 310.0, 70.0);
        for k in 0..4 {
            let shift = Vec3::new(5.0 + k as f32, 0.0, 0.0);
            let view: Vec<Vec3> = table[..2].iter().chain(top.iter()).chain([new_sticker].iter()).map(|p| *p - shift).collect();
            let zones = split.separate(&view, &cfg, next(), Some(&Transform::default()));
            assert_eq!(zones[5], Zone::Static, "still below the top");
        }
        assert_eq!(split.scene_positions().len(), 6, "nothing added with a stale scene pose");
        // The table's markers back in view 25 mm further on (beyond the near search's 8 mm gate
        // from the stale pose): located again in the whole scene map.
        let jump = Vec3::new(30.0, 0.0, 0.0);
        step(&mut split, jump);
        let m = split.scene_motion().expect("measured");
        assert!(m.transform_point3(table[0] - jump).distance(table[0]) < 0.1, "relocated after the jump: {:?}", m.translation);
        for _ in 0..MOVED_FRAMES {
            step(&mut split, Vec3::new(0.3, 0.0, 0.0));
        }
        assert!(!split.report().scanner_moved, "back within 1 mm for five frames: still again");
    }
}
