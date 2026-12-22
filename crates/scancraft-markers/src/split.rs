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
}

/// Where a marker lies relative to the turntable ([`CarrierRegion::zone`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Zone {
    /// On the turntable top or above it, inside the capture cylinder: turns with the object.
    Object,
    /// Clearly below the turntable top: the table it stands on.
    Static,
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
            return Zone::Static;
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
}

#[derive(Debug, Clone, Copy)]
struct SceneMarker {
    position: Vec3,
    observations: u32,
    /// Seeded static by a top taken from the markers' layers.
    from_layers: bool,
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
    /// The scene pose was measured this frame (at least four scene markers), not predicted.
    measured: bool,
    region: Option<CarrierRegion>,
    /// `region` came from the markers' two layers ([`marker_layers`]), not from the depth: its
    /// static seeds are marked (`from_layers`) and a depth region replaces it.
    region_from_markers: bool,
    /// The markers' region, kept to fall back to when a depth region that replaced it fails the
    /// check below.
    marker_region: Option<CarrierRegion>,
    /// A depth region failed the check and was dropped: no other depth region is taken.
    depth_region_dropped: bool,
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
    /// object) and is checked against the markers again; one that fails the check is dropped for
    /// good, and the markers' region (if any) comes back.
    pub fn set_region(&mut self, region: Option<CarrierRegion>) {
        if region.is_none() || self.depth_region_dropped {
            return;
        }
        if self.region.is_none() || self.region_from_markers {
            if self.region_from_markers {
                log::info!("marker tracking: the depth's turntable region replaces the one from the markers' layers");
            }
            self.region = region;
            self.region_from_markers = false;
            self.region_checked = false;
            self.region_misses = 0;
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
    /// `suspect` flags the markers the line-piece rules distrust: they
    /// may be *recognised* as scene markers (taken out of the object's frame), but the scene fit
    /// runs on trusted markers only, and a suspect marker never refines a scene position,
    /// creates a scene entry, is followed or votes.
    ///
    /// `object_guess` (world <- sensor, the last object pose; `None` while the tracker has not
    /// located itself in a seeded or stored map) places the markers in the object's world, where
    /// the zones are judged: the turntable's top and axis stay put there however the turntable
    /// turns, and a held scanner's motion is in the guess. (Judged in the sensor frame, a
    /// held scanner's sway put far turntable stickers below the top and out of the object.)
    pub fn separate(&mut self, markers: &[Vec3], suspect: &[bool], matching: &MatchConfig, frame_no: u64, object_guess: Option<&Transform>) -> Vec<Zone> {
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
        // The scene fit runs on the trusted markers.
        let all: Vec<usize> = (0..markers.len()).collect();
        let trusted: Vec<usize> = all.iter().copied().filter(|&s| !suspect[s]).collect();
        let near = |src: &[usize]| {
            let at: Vec<Vec3> = src.iter().map(|&s| markers[s]).collect();
            let m = register_near_min(&at, &scene, matching, &predicted, 4, matching.guess_gate_mm)?;
            Some((m.transform, m.pairs.iter().map(|&(s, t)| (src[s], t)).collect::<Vec<_>>(), m.rms_mm))
        };
        let anywhere = || {
            let at: Vec<Vec3> = trusted.iter().map(|&s| markers[s]).collect();
            let m = register_global(&at, &scene, matching).filter(|m| m.inliers() >= 4)?;
            Some((m.transform, m.pairs.iter().map(|&(s, t)| (trusted[s], t)).collect::<Vec<_>>(), m.rms_mm))
        };
        let fit = (scene.len() >= 3)
            // Four at least: three far table markers with a millimetre of depth noise tilted the
            // fit by 2.5 degrees, 20 mm at the sensor (simulator, 470 mm away).
            .then(|| near(&trusted))
            .flatten()
            // A held scanner that moved on while too few scene markers were in view is beyond the
            // near search's gate when they come back: located again in the whole scene map (a few
            // tens of markers). Without this the scene pose froze for good in a held run at the
            // real turntable speed (simulator held-13, Global Marker step 2: 3.5 % of the fused
            // points table).
            .or_else(|| (self.moved && scene.len() >= 4).then(anywhere).flatten())
            // Far table markers triangulate less precisely than near ones: a looser fit limit
            // than the object's, the inliers are within `inlier_mm` anyway.
            .filter(|m| m.2 <= 1.0)
            // Table stickers crossed by laser lines: the scene map holds only markers that trusted
            // sightings made, so suspect dots may match them, beside at least two trusted ones.
            .or_else(|| {
                (scene.len() >= 4 && trusted.len() < all.len())
                    .then(|| near(&all))
                    .flatten()
                    .filter(|m| m.2 <= 1.0 && m.1.iter().filter(|p| !suspect[p.0]).count() >= 2)
            });
        match fit {
            Some((transform, pairs, _)) => {
                self.previous = Some(self.pose);
                self.pose = transform;
                self.measured = true;
                for (s, t) in pairs {
                    is_scene[s] = true;
                    if suspect[s] {
                        continue;
                    }
                    let sm = &mut self.scene[t];
                    let n = sm.observations.min(50) as f32;
                    sm.position = (sm.position * n + transform.transform_point3(markers[s])) / (n + 1.0);
                    sm.observations += 1;
                }
                // Suspect markers are recognised against the scene map at the fitted pose; they
                // refine nothing.
                for s in 0..markers.len() {
                    if suspect[s] && !is_scene[s] {
                        let t = self.pose.transform_point3(markers[s]);
                        if scene.iter().any(|q| q.distance(t) <= matching.inlier_mm) {
                            is_scene[s] = true;
                        }
                    }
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
        // small tilt of the fit is a large shift there). Suspect dots do not vote.
        if self.measured {
            self.measured_once = true;
            let scene_trusted: Vec<usize> = (0..markers.len()).filter(|&s| is_scene[s] && !suspect[s]).collect();
            let shift = scene_trusted.iter().map(|&s| self.pose.transform_point3(markers[s]).distance(markers[s])).sum::<f32>() / scene_trusted.len().max(1) as f32;
            let turn = rotation_delta(&self.pose, &Transform::default()).to_degrees();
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
        // The region in the object's world, and the markers there.
        let world_region = self.region.zip(self.world_from_table).map(|(r, w)| r.transformed(&w));
        let world: Option<Vec<Vec3>> = object_guess.map(|g| markers.iter().map(|p| g.transform_point3(*p)).collect());
        if let (Some(r), Some(world), false) = (world_region, world.as_ref(), self.region_checked) {
            // Trusted markers only: a suspect marker must not vote on the region either.
            let on_top = world
                .iter()
                .enumerate()
                .filter(|(s, _)| !suspect[*s])
                .filter(|(_, q)| {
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
                    self.depth_region_dropped = true;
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
        // Not while the scene pose is stale (a moved scanner, fewer than four scene markers this
        // frame): their table positions would be wrong, and a held scanner then filled the scene
        // map with copies of the same stickers (40 scene markers for 13 stickers, simulator).
        // Suspect markers are never followed into the scene map.
        let fresh_pose = self.table_frame_valid();
        for (_, p) in markers.iter().enumerate().filter(|(s, _)| fresh_pose && !is_scene[*s] && zones[*s] == Zone::Static && !suspect[*s]) {
            let t = self.pose.transform_point3(*p);
            self.follow(None, t, frame_no, true, from_layers);
        }
        self.promote_static();
        self.forget_old(frame_no);
        self.report.static_markers = zones.iter().filter(|z| **z == Zone::Static).count();
        self.report.object_markers = markers.len() - self.report.static_markers;
        self.report.scene_size = self.scene.len();
        self.report.scanner_moved = self.moved;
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
        self.add_scene_seeded(positions, merge_mm, false);
    }

    fn add_scene_seeded(&mut self, positions: &[Vec3], merge_mm: f32, from_layers: bool) {
        for p in positions {
            if !self.scene.iter().any(|m| m.position.distance(*p) <= merge_mm) {
                self.scene.push(SceneMarker { position: *p, observations: SCENE_SIGHTINGS, from_layers });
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
        let keep = |p: Vec3| world_region.zone(world_from_table.transform_point3(p)) == Zone::Static;
        let before = self.scene.len();
        self.scene.retain(|m| !m.from_layers || keep(m.position));
        self.candidates.retain(|c| !c.from_layers || keep(c.table));
        let dropped = before - self.scene.len();
        if dropped > 0 {
            log::warn!("marker tracking: {dropped} markers taken for the table from the markers' layers lie on the turntable: back to the object");
            if self.scene.len() < 4 {
                self.pose = Transform::default();
                self.previous = None;
                self.moved = false;
                self.moved_frames = 0;
                self.measured_once = false;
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
    ///
    /// `suspect` flags the markers the line-piece rules distrust: a
    /// suspect marker may match a scene marker (labelled static, taken out of the object's
    /// frame), but it is never followed, never labelled by motion and never added to the scene
    /// map.
    pub fn classify(&mut self, sensor: &[Vec3], suspect: &[bool], object_pose: &Transform, frame_no: u64) -> (Vec<Option<Label>>, Vec<Vec3>) {
        let mut labels = Vec::with_capacity(sensor.len());
        let mut found_static = Vec::new();
        // A stale table frame says nothing about motion (see `table_frame_valid`).
        let fresh_pose = self.table_frame_valid();
        for (p, sus) in sensor.iter().zip(suspect.iter()) {
            if *sus {
                let on_scene = fresh_pose && self.scene.iter().any(|m| m.position.distance(self.pose.transform_point3(*p)) <= DECIDE_STILL_MM);
                labels.push(on_scene.then_some(Label::Static));
                continue;
            }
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
            let i = self.follow(Some(w), t, frame_no, false, false);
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
    fn follow(&mut self, world: Option<Vec3>, table: Vec3, frame_no: u64, geometry_static: bool, from_layers: bool) -> Option<usize> {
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
                let (p, from_layers) = (c.table, c.from_layers);
                self.candidates.swap_remove(i);
                self.add_scene_seeded(&[p], 5.0, from_layers);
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
        assert_eq!(r.zone(Vec3::new(150.0, 0.0, 0.5)), Zone::Rim, "level with the top, outside the cylinder: a big turntable's rim");
        assert_eq!(r.zone(Vec3::new(150.0, 0.0, 20.0)), Zone::Unclear, "above the top, outside the cylinder");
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
        let _ = split.separate(&[], &[], &MatchConfig::default(), 1, None);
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
            let (labels, _) = split.classify(&[sensor + noise], &[false], &object, k + 2);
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
        let _ = split.separate(&[], &[], &MatchConfig::default(), 1, None);
        let mut found = Vec::new();
        for k in 0..200u64 {
            let angle = (0.15f32 * k as f32).to_radians();
            let object = Transform::from_rotation_translation(glam::Quat::from_rotation_z(-angle), Vec3::ZERO);
            let (_, statics) = split.classify(&[Vec3::new(140.0, 0.0, -8.0)], &[false], &object, k + 2);
            found.extend(statics);
        }
        assert_eq!(found.len(), 1, "labelled static once, then in the scene map");
        assert_eq!(split.scene_positions().len(), 1);
        // From then on it is taken out of the frame before the object is searched.
        let zones = split.separate(&[Vec3::new(140.0, 0.0, -8.0)], &[false], &MatchConfig::default(), 300, None);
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
            let zones = split.separate(&markers, &vec![false; markers.len()], &cfg, f, Some(&Transform::default()));
            assert!(zones[..4].iter().all(|z| *z == Zone::Object) && zones[4..].iter().all(|z| *z == Zone::Static), "frame {f}: {zones:?}");
        }
        assert_eq!(split.scene_positions().len(), 6);

        // The depth finds the real turntable top (y = 300): it replaces the markers' region, and
        // once its top carries three markers the layer-seeded scene markers on it leave the scene.
        let depth = CarrierRegion { normal: -Vec3::Y, offset: -300.0, center: Vec3::new(60.0, 300.0, 0.0), radius_mm: 150.0, height_mm: 120.0, plane_tol_mm: 3.0 };
        split.set_region(Some(depth));
        let zones = split.separate(&markers, &vec![false; markers.len()], &cfg, 4, Some(&Transform::default()));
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
            split.separate(&turntable_and_table, &vec![false; turntable_and_table.len()], &cfg, f, Some(&Transform::default()));
        }
        assert_eq!(split.scene_positions().len(), 5, "the table layer");
        split.set_region(Some(depth));
        let zones = split.separate(&turntable_and_table, &vec![false; turntable_and_table.len()], &cfg, 4, Some(&Transform::default()));
        assert_eq!(split.scene_positions().len(), 5, "kept: below the depth's top too");
        assert!(zones[..6].iter().all(|z| *z == Zone::Object) && zones[6..].iter().all(|z| *z == Zone::Static), "{zones:?}");

        // A depth region that carries no markers on its top is dropped after REGION_CHECK_FRAMES;
        // the markers' region stays in use meanwhile and comes back.
        let mut split = SceneSplit::new();
        assert!(!split.wait_for_region(&turntable_and_table));
        let wrong = CarrierRegion { offset: -400.0, center: Vec3::new(60.0, 400.0, 0.0), ..depth };
        for f in 1..=REGION_CHECK_FRAMES as u64 + 2 {
            split.set_region(Some(wrong));
            let zones = split.separate(&turntable_and_table, &vec![false; turntable_and_table.len()], &cfg, f, Some(&Transform::default()));
            assert!(zones[..6].iter().all(|z| *z == Zone::Object) && zones[6..].iter().all(|z| *z == Zone::Static), "frame {f}: {zones:?}");
        }
        assert!(split.report().region);
        assert_eq!(split.scene_positions().len(), 5);
    }

    #[test]
    fn scene_motion_is_applied_however_small_and_the_moved_flag_has_hysteresis() {
        // Six table markers at a hard (depth) region's table level: they enter the scene map
        // after two sightings; then the scanner shifts 2 mm (below the old 3 mm limit) and
        // later 5 mm.
        // (Irregular, as stickers are: a lattice lets a shifted copy of itself match.)
        let table: Vec<Vec3> = [(-62.0, -41.0), (-27.0, -12.0), (4.0, -37.0), (41.0, 3.0), (77.0, -29.0), (118.0, -8.0)].iter().map(|&(x, z)| Vec3::new(x, 310.0, z)).collect();
        let region = CarrierRegion { normal: -Vec3::Y, offset: -300.0, center: Vec3::new(60.0, 300.0, 0.0), radius_mm: 40.0, height_mm: 120.0, plane_tol_mm: 3.0 };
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
        let step = |split: &mut SceneSplit, shift: Vec3| {
            let f = frame(shift);
            split.separate(&f, &vec![false; f.len()], &cfg, next(), Some(&Transform::default()))
        };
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
            let zones = split.separate(&view, &vec![false; view.len()], &cfg, next(), Some(&Transform::default()));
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

    /// Review 2026-12-22, M2: markers the line-piece rules distrust must not create scene
    /// entries. Five pieces below the turntable top never enter the scene map when they are
    /// flagged suspect in every frame (control: unflagged, they do). Three trusted stickers on
    /// the top check the depth region first — an unchecked region zones nothing, and suspect
    /// markers must not do the checking either.
    #[test]
    fn suspect_pieces_do_not_create_scene_markers() {
        let region = CarrierRegion { normal: -Vec3::Y, offset: -300.0, center: Vec3::new(60.0, 300.0, 0.0), radius_mm: 40.0, height_mm: 120.0, plane_tol_mm: 3.0 };
        let on_top: Vec<Vec3> = vec![Vec3::new(40.0, 300.0, 0.0), Vec3::new(60.0, 300.0, 10.0), Vec3::new(80.0, 300.0, -10.0)];
        let pieces: Vec<Vec3> = (0..5).map(|k| Vec3::new(20.0 + 30.0 * k as f32, 310.0, 20.0 * (k % 2) as f32)).collect();
        let cfg = MatchConfig::default();
        let run = |suspect: bool| {
            let mut split = SceneSplit::new();
            split.set_region(Some(region));
            let mut view = on_top.clone();
            view.extend(pieces.iter().copied());
            let mut flags = vec![false; on_top.len()];
            flags.extend(vec![suspect; pieces.len()]);
            for f in 1..=4u64 {
                let zones = split.separate(&view, &flags, &cfg, f, Some(&Transform::default()));
                assert!(zones[..on_top.len()].iter().all(|z| *z == Zone::Object), "frame {f}: on the top: {zones:?}");
                assert!(zones[on_top.len()..].iter().all(|z| *z == Zone::Static), "frame {f}: below the top: {zones:?}");
            }
            split.scene_positions().len()
        };
        assert_eq!(run(true), 0, "suspect pieces never enter the scene map");
        assert_eq!(run(false), 5, "control: unflagged pieces below the top do enter the scene map");
    }

    /// A suspect dot beside a hidden table sticker does not pull the scene pose while four trusted
    /// stickers fix it (control: unflagged, it does).
    #[test]
    fn a_suspect_dot_does_not_pull_the_scene_pose() {
        let region = CarrierRegion { normal: -Vec3::Y, offset: -300.0, center: Vec3::new(60.0, 300.0, 0.0), radius_mm: 40.0, height_mm: 120.0, plane_tol_mm: 3.0 };
        let on_top = [Vec3::new(40.0, 300.0, 0.0), Vec3::new(60.0, 300.0, 10.0), Vec3::new(80.0, 300.0, -10.0)];
        let table = [Vec3::new(0.0, 310.0, 50.0), Vec3::new(120.0, 310.0, 50.0), Vec3::new(0.0, 310.0, -50.0), Vec3::new(120.0, 310.0, -50.0), Vec3::new(140.0, 310.0, 0.0)];
        let pulled = |suspect: bool| {
            let mut split = SceneSplit::new();
            split.set_region(Some(region));
            for f in 1..=10u64 {
                let mut view = [&on_top[..], &table].concat();
                let mut flags = vec![false; view.len()];
                if f == 10 {
                    view[7].x += 1.5;
                    flags[7] = suspect;
                }
                split.separate(&view, &flags, &MatchConfig::default(), f, Some(&Transform::default()));
            }
            split.scene_motion().expect("measured").translation.length()
        };
        assert!(pulled(true) < 0.01, "{} mm", pulled(true));
        assert!(pulled(false) > 0.1, "control: {} mm", pulled(false));
    }

    /// Review 2026-12-22, M2: a suspect marker must not be followed, labelled or voted in
    /// `classify` either. A piece that stands still while the object pose turns would be
    /// labelled static and added to the scene map; flagged suspect, it is left alone.
    #[test]
    fn suspect_pieces_do_not_vote_in_classify() {
        let piece = Vec3::new(140.0, 0.0, -8.0);
        let run = |suspect: bool| {
            let mut split = SceneSplit::new();
            let _ = split.separate(&[], &[], &MatchConfig::default(), 1, None);
            let mut labelled = 0usize;
            let mut statics = 0usize;
            for k in 0..200u64 {
                let angle = (0.15f32 * k as f32).to_radians();
                let object = Transform::from_rotation_translation(glam::Quat::from_rotation_z(-angle), Vec3::ZERO);
                let (labels, found) = split.classify(&[piece], &[suspect], &object, k + 2);
                if labels[0].is_some() {
                    labelled += 1;
                }
                statics += found.len();
            }
            (labelled, statics, split.scene_positions().len())
        };
        let (labelled, statics, scene) = run(true);
        assert_eq!((labelled, statics, scene), (0, 0, 0), "a suspect piece is never followed, labelled or added to the scene");
        let (labelled, statics, scene) = run(false);
        assert!(labelled > 0 && statics > 0 && scene > 0, "control: an unflagged still piece is labelled static and added: {labelled} {statics} {scene}");
    }
}
