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
//!    region are the object's; the rest waits.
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

use crate::constellation::{compose, register_near_min, rotation_delta, MatchConfig};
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
/// ... in this many frames in a row (far table markers are noisy: one frame says nothing).
const MOVED_FRAMES: u32 = 5;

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
}

/// Where a marker lies relative to the turntable ([`CarrierRegion::zone`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Zone {
    /// On the turntable top or above it, inside the capture cylinder: turns with the object.
    Object,
    /// Clearly below the turntable top: the table it stands on.
    Static,
    /// On or above the top's plane but outside the cylinder: a big turntable's rim, or something
    /// standing on the table. Motion decides.
    Unclear,
    /// No turntable region known.
    Unknown,
}

impl CarrierRegion {
    pub fn zone(&self, p: Vec3) -> Zone {
        let h = self.normal.dot(p) - self.offset;
        if h < -self.plane_tol_mm {
            return Zone::Static;
        }
        let radial = (p - self.center) - self.normal * self.normal.dot(p - self.center);
        if radial.length() <= self.radius_mm && h <= self.height_mm.max(self.plane_tol_mm) {
            Zone::Object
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
}

#[derive(Debug, Clone, Copy)]
struct SceneMarker {
    position: Vec3,
    observations: u32,
}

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
    /// The scene pose was measured this frame (at least three scene markers), not predicted.
    measured: bool,
    region: Option<CarrierRegion>,
    /// The region was checked against the markers: at least three lie on its top inside it.
    region_checked: bool,
    /// Frames the region failed that check.
    region_misses: u32,
    candidates: Vec<Candidate>,
    moved_frames: u32,
    frames_without_region: u32,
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

    /// sensor_start <- sensor_now as measured by the static markers, once they say the scanner
    /// moved ([`SplitReport::scanner_moved`]); `None` while it stands still (a tripod: the fit's
    /// noise must not move the turntable region).
    pub fn scene_motion(&self) -> Option<Transform> {
        (self.started && self.moved_frames >= MOVED_FRAMES).then_some(self.pose)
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
    pub fn set_region(&mut self, region: Option<CarrierRegion>) {
        if region.is_some() && self.region.is_none() && self.region_misses < REGION_CHECK_FRAMES {
            self.region = region;
        }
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
            let shift = markers.iter().zip(&is_scene).filter(|(_, s)| **s).map(|(p, _)| self.pose.transform_point3(*p).distance(*p)).sum::<f32>()
                / is_scene.iter().filter(|s| **s).count().max(1) as f32;
            let far = shift > MOVED_MM || rotation_delta(&self.pose, &Transform::default()).to_degrees() > MOVED_DEG;
            self.moved_frames = if far { self.moved_frames + 1 } else { 0 };
            self.report.scene_shift_mm = shift;
        }
        if let (None, Some(g)) = (self.world_from_table, object_guess) {
            // The first frame: the world is where the object pose puts it, the table frame is this
            // sensor frame (moved by the scene pose, identity so far).
            self.world_from_table = Some(compose(g, &self.pose.inverse()));
        }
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
            } else {
                self.region_misses += 1;
                if self.region_misses >= REGION_CHECK_FRAMES {
                    log::warn!("marker tracking: the turntable region carries no markers on its top; telling table from turntable markers by motion only");
                    self.region = None;
                }
            }
        }
        let region = world_region.filter(|_| self.region_checked && self.region.is_some());
        self.report.region = region.is_some();
        for s in 0..markers.len() {
            zones[s] = if is_scene[s] {
                Zone::Static
            } else {
                match (&region, world.as_ref()) {
                    (Some(r), Some(w)) => r.zone(w[s]),
                    _ => Zone::Unknown,
                }
            };
        }
        // Static by geometry and not in the scene map yet: followed until seen often enough.
        for (_, p) in markers.iter().enumerate().filter(|(s, _)| !is_scene[*s] && zones[*s] == Zone::Static) {
            let t = self.pose.transform_point3(*p);
            self.follow(None, t, frame_no, true);
        }
        self.promote_static();
        self.forget_old(frame_no);
        self.report.static_markers = zones.iter().filter(|z| **z == Zone::Static).count();
        self.report.object_markers = markers.len() - self.report.static_markers;
        self.report.scene_size = self.scene.len();
        self.report.scanner_moved = self.moved_frames >= MOVED_FRAMES;
        self.report.scene_turn_deg = rotation_delta(&self.pose, &Transform::default()).to_degrees();
        zones
    }

    /// Notes the object pose of a frame (world <- sensor) the first time one is known: the
    /// relation of the object world to the table at the start.
    pub fn note_object_pose(&mut self, object_pose: &Transform) {
        if self.world_from_table.is_none() {
            self.world_from_table = Some(compose(object_pose, &self.pose.inverse()));
        }
    }

    /// True if a pose of the object (world <- sensor) keeps the object where it was relative to
    /// the table at the start: what a pose from static markers looks like.
    pub fn keeps_table_still(&self, object_pose: &Transform, tol_mm: f32, tol_deg: f32) -> Option<bool> {
        let start = self.world_from_table?;
        let now = compose(object_pose, &self.pose.inverse());
        Some(now.translation.distance(start.translation) <= tol_mm && rotation_delta(&now, &start).to_degrees() <= tol_deg)
    }

    /// Adds markers to the scene map (table frame), e.g. markers found to be static in the object
    /// map. Skips those within `merge_mm` of a scene marker.
    pub fn add_scene(&mut self, positions: &[Vec3], merge_mm: f32) {
        for p in positions {
            if !self.scene.iter().any(|m| m.position.distance(*p) <= merge_mm) {
                self.scene.push(SceneMarker { position: *p, observations: SCENE_SIGHTINGS });
            }
        }
        self.report.scene_size = self.scene.len();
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
        for p in sensor {
            let w = object_pose.transform_point3(*p);
            let t = self.pose.transform_point3(*p);
            if self.scene.iter().any(|m| m.position.distance(t) <= DECIDE_STILL_MM) {
                // On a scene marker already (seen at a pose the scene fit did not take).
                labels.push(Some(Label::Static));
                continue;
            }
            let i = self.follow(Some(w), t, frame_no, false);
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

    /// Updates (or starts) the candidate for one sighting; returns its index. `world` is `None`
    /// for a static-by-geometry marker (followed in the table frame only).
    fn follow(&mut self, world: Option<Vec3>, table: Vec3, frame_no: u64, geometry_static: bool) -> Option<usize> {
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
                let p = c.table;
                self.candidates.swap_remove(i);
                self.add_scene(&[p], 5.0);
            } else {
                i += 1;
            }
        }
    }

    fn forget_old(&mut self, frame_no: u64) {
        self.candidates.retain(|c| frame_no.saturating_sub(c.last_frame) <= CANDIDATE_GAP_FRAMES);
    }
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
    Some(CarrierRegion { normal, offset: normal.dot(top), center: top, radius_mm: 1000.0, height_mm: 1000.0, plane_tol_mm: (gap / 2.5).min(3.0) })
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
        CarrierRegion { normal: Vec3::Z, offset: 0.0, center: Vec3::ZERO, radius_mm: 110.0, height_mm: 150.0, plane_tol_mm: 3.0 }
    }

    #[test]
    fn zones_follow_the_turntable_top_and_the_cylinder() {
        let r = region();
        assert_eq!(r.zone(Vec3::new(90.0, 0.0, 0.3)), Zone::Object, "a sticker on the top");
        assert_eq!(r.zone(Vec3::new(10.0, 20.0, 40.0)), Zone::Object, "a sticker on the object");
        assert_eq!(r.zone(Vec3::new(140.0, 0.0, -8.0)), Zone::Static, "the table, 8 mm lower");
        assert_eq!(r.zone(Vec3::new(40.0, 0.0, -8.0)), Zone::Static, "below the top even inside");
        assert_eq!(r.zone(Vec3::new(150.0, 0.0, 0.5)), Zone::Unclear, "level with the top, outside the cylinder");
        let moved = r.transformed(&Transform::from_rotation_translation(glam::Quat::from_rotation_x(0.3), Vec3::new(5.0, 6.0, 7.0)));
        let p = Transform::from_rotation_translation(glam::Quat::from_rotation_x(0.3), Vec3::new(5.0, 6.0, 7.0)).transform_point3(Vec3::new(140.0, 0.0, -8.0));
        assert_eq!(moved.zone(p), Zone::Static, "a moved region keeps its zones");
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
}
