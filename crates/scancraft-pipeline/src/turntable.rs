//! Turntable capture (docs/architecture/scan-sessions.md section 7).
//!
//! With the scanner fixed and the object turning, the static table and background dominate
//! geometric tracking, which then reports "no motion" and smears the object. [`TurntableFilter`]
//! wraps any [`DepthSource`] and keeps what turns with the turntable out of the static scene.
//!
//! Dense depth (Full-field, Hybrid, VCSEL): from the first frames it fits the table / turntable
//! plane and finds the object standing on it, then passes on only the points inside a cylinder
//! above the plane. The depth image is passed on unchanged: it is still a valid free-space
//! measurement for the tracker's visibility check and carving.
//!
//! Laser lines placed by markers (`defer_lines`): the part is not guessed. Only the stationary
//! table plane is a hard cut, and only when it is fitted from stationary table stickers (or given
//! with [`TurntableFilter::with_region`]): the plane estimated from the stripes can be the platter
//! top or a face of the part and would cost the bottom of the part. Plus generous safety bounds
//! (the user's own dimensions, or [`LINE_MAX_RADIUS_MM`] and [`LINE_MAX_HEIGHT_MM`]). Static
//! scenery above the table is told by motion ([`crate::scenery`]): what stays in the table frame
//! while the turntable turns is dropped, everything that turns with the platter is kept.

pub use crate::scenery::HeldLines;
use crate::scenery::Watch;
use crate::{DepthSource, FrameGeometry};
use glam::{Vec2, Vec3};
use scancraft_core::{PointCloud, SensorFrame};
use scancraft_fusion::{cell_components, ransac_plane, refine_plane, CellComponents, NormalOrientation, PlaneSearch};
use std::collections::HashMap;

#[derive(Debug, Clone, PartialEq)]
pub struct TurntableConfig {
    /// Frames whose points are pooled to find the plane and the object.
    pub init_frames: usize,
    /// Points closer than this to the plane belong to it and are removed.
    pub plane_margin_mm: f32,
    /// Cylinder radius around the turntable axis; `None`: estimated from the object (laser lines
    /// placed by markers: the configured maximum, a safety bound only).
    pub radius_mm: Option<f32>,
    /// Cylinder height above the plane; `None`: estimated from the object (laser lines placed by
    /// markers: a 600 mm safety bound).
    pub height_mm: Option<f32>,
    /// Estimated radius = object extent around its centre * `radius_factor` + `auto_margin_mm`
    /// (the object shows other sides as it turns, and its centre is not exactly on the axis).
    pub radius_factor: f32,
    /// Added to estimated radius and height.
    pub auto_margin_mm: f32,
    /// Upper bound of the estimated radius.
    pub max_radius_mm: f32,
    /// The table normal must have at least this component along the sensor's up axis (+Z), so a
    /// wall facing the scanner is not taken for the table. Lower it for steep top-down views.
    pub min_up: f32,
    /// Deferred laser lines: crop them (table plane, safety bounds, static scenery). `false` passes
    /// every stripe point on, for measurements that compare a crop with the uncropped scene.
    pub line_crop: bool,
    /// Deferred laser lines: drop a persistent static-looking point beyond the markers' reach also
    /// when nothing ever hid it ([`crate::scenery`] rule 5). Off (the default): such a point is
    /// kept as undecided, because a fixed stripe sees the wall of a can or flange wider than the
    /// sticker ring exactly as it sees a plane wall, and a crop must never cost part surface. On
    /// is the round 5 first behaviour: more scenery out, a wide surface of revolution lost.
    pub drop_unhidden_scenery: bool,
}

impl Default for TurntableConfig {
    fn default() -> Self {
        Self {
            init_frames: 3,
            plane_margin_mm: 3.0,
            radius_mm: None,
            height_mm: None,
            radius_factor: 1.5,
            auto_margin_mm: 25.0,
            max_radius_mm: 250.0,
            min_up: 0.3,
            line_crop: true,
            drop_unhidden_scenery: false,
        }
    }
}

/// The capture volume, in the (static) sensor frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurntableRegion {
    /// Unit normal of the turntable plane, pointing to the object side.
    pub normal: Vec3,
    /// The plane is `normal . p = offset`.
    pub offset: f32,
    /// Where the cylinder axis meets the plane.
    pub center: Vec3,
    pub radius_mm: f32,
    pub height_mm: f32,
    /// Plane margin used by [`contains`](Self::contains).
    pub plane_margin_mm: f32,
}

impl TurntableRegion {
    /// Signed height above the plane.
    pub fn height_of(&self, p: Vec3) -> f32 {
        self.normal.dot(p) - self.offset
    }

    pub fn contains(&self, p: Vec3) -> bool {
        let h = self.height_of(p);
        if h <= self.plane_margin_mm || h > self.height_mm {
            return false;
        }
        let radial = (p - self.center) - self.normal * self.normal.dot(p - self.center);
        radial.length_squared() <= self.radius_mm * self.radius_mm
    }
}

/// Proven-turning stripe points a frame without a marker pose needs before ICP tracks on them
/// alone ([`TurntableFilter::unplaced_split`]).
const MIN_PROVEN_ICP_POINTS: usize = 30;

/// Depth source wrapper for turntable capture (see the module docs).
pub struct TurntableFilter {
    inner: Box<dyn DepthSource>,
    config: TurntableConfig,
    region: Option<TurntableRegion>,
    // The region used for marker classification stays as estimated; the laser crop uses its plane
    // (`line_region` replaces it when the table stickers show a different support).
    defer_lines: bool,
    line_region: Option<TurntableRegion>,
    /// Motion evidence of the deferred laser lines (from the first fixed marker pose).
    watch: Option<Watch>,
    /// Frames judged and ready to be fused, taken by the pipeline ([`DepthSource::take_ready_lines`]).
    ready: Vec<HeldLines>,
    /// Stripe points were passed on at a fixed pose: the model exists. Before that a frame
    /// without a marker pose passes nothing, it could only start the model at a guessed pose.
    started: bool,
    /// The plane estimated from the stripes has a turning marker clearly below it, and no table
    /// stickers gave another: no plane cut, only the safety bounds.
    no_table: bool,
    /// Number of table stickers `line_region` was last fitted from.
    table_stickers: usize,
    /// Height above the table plane up to which the laser lines are cut: the plane margin, lowered
    /// to just under the lowest turning marker when the platter stands clear of the table (the
    /// part's foot is at the markers' height, a few tenths of a millimetre under it).
    cut_margin: f32,
    /// The capture volume was given ([`Self::with_region`]), not estimated: its plane may cut.
    region_given: bool,
    pool: Vec<Vec3>,
    pooled_frames: usize,
    /// Held scanner: sensor_then <- sensor_now since the region was found
    /// ([`DepthSource::set_sensor_motion`]); `None`: not measured (no table markers).
    motion: Option<scancraft_core::Transform>,
}

impl TurntableFilter {
    pub fn new(inner: Box<dyn DepthSource>, config: TurntableConfig) -> Self {
        let config_margin = config.plane_margin_mm;
        Self { inner, config, region: None, defer_lines: false, line_region: None, watch: None, ready: Vec::new(), started: false, no_table: false, table_stickers: 0, cut_margin: config_margin, region_given: false, pool: Vec::new(), pooled_frames: 0, motion: None }
    }

    pub fn defer_lines(&mut self) {
        self.defer_lines = true;
    }

    /// The laser lines' hard cuts for `t`, a point of the table frame: the table plane (when its
    /// normal looks up) and the safety bounds. `radial`: its distance from the turntable axis
    /// when the turn measured the axis, else it is taken about the estimated centre.
    fn line_keeps(&self, plane: &TurntableRegion, t: Vec3, radial: Option<f32>) -> bool {
        // A plane that does not look up is a wall or a part's face, not the table: it cuts nothing
        // and measures no height.
        let table = !self.no_table && plane.normal.z >= self.config.min_up;
        if table {
            let h = plane.height_of(t);
            // Only a plane the table stickers (or the caller) gave cuts below: the stripes'
            // estimate raised to the platter top would take the bottom of every part with it.
            let trusted = self.line_region.is_some() || self.region_given;
            if (trusted && h <= self.cut_margin) || h > self.config.height_mm.unwrap_or(LINE_MAX_HEIGHT_MM) {
                return false;
            }
        }
        // Before the turn measured the axis the radius is only a guess about the estimated centre:
        // used for a radius the user set, never for the safety bound.
        let radial = radial.or_else(|| {
            (table && self.config.radius_mm.is_some()).then(|| {
                let d = t - plane.center;
                (d - plane.normal * d.dot(plane.normal)).length()
            })
        });
        radial.is_none_or(|r| r <= self.config.radius_mm.unwrap_or(LINE_MAX_RADIUS_MM))
    }

    /// A stripe point (sensor frame) of a frame without a marker pose that ICP may track on and
    /// the model may take at once: inside the capture volume and the hard cuts, and not on a
    /// surface round the axis. The rest of such
    /// a frame waits for the motion test at the pose ICP finds ([`DepthSource::take_unplaced_rest`]).
    fn unplaced_now(&self, region: &TurntableRegion, plane: &TurntableRegion, p: Vec3) -> bool {
        let t = self.motion.map_or(p, |m| m.transform_point3(p));
        region.contains(t)
            && self.line_keeps(plane, t, self.watch.as_ref().and_then(|w| w.radial(t)))
            // A disc (a raised platter top) holds ICP at "no turn"; it waits with the rest.
            && !self.watch.as_ref().is_some_and(|w| w.goes_round(t))
    }

    /// A frame without a marker pose in a deferred-lines pass, split into what ICP may track on
    /// (and the model take at once) and the rest (held for the motion test at the pose ICP finds;
    /// empty unless `geometry_led`). What the evidence proved turning is the safer ICP input (the
    /// symmetric platter and scenery are not in it); when there is too little of it (early in a
    /// pass the markers cannot carry, before the turn is known) and the markers have been missing
    /// for a while (`geometry_led`), the part inside the capture volume carries ICP instead.
    fn unplaced_split(&self, cloud: &PointCloud, geometry_led: bool) -> (PointCloud, PointCloud) {
        let Some(region) = self.region else { return (PointCloud::new(), PointCloud::new()) };
        let plane = self.line_plane().unwrap_or(region);
        let motion = self.motion.unwrap_or_default();
        let proven: Vec<bool> = cloud.points.iter().map(|p| {
            let t = motion.transform_point3(Vec3::from(p.position));
            let radial = self.watch.as_ref().and_then(|w| w.radial(t));
            self.line_keeps(&plane, t, radial) && self.watch.as_ref().is_some_and(|w| w.is_turning(t, None, w.bin()))
        }).collect();
        let mask = if !geometry_led || proven.iter().filter(|b| **b).count() >= MIN_PROVEN_ICP_POINTS {
            proven
        } else {
            cloud.points.iter().map(|p| self.unplaced_now(&region, &plane, Vec3::from(p.position))).collect()
        };
        let (mut now, mut rest) = (PointCloud::new(), PointCloud::new());
        for (p, m) in cloud.points.iter().zip(&mask) {
            if *m { now.push(*p) } else if geometry_led { rest.push(*p) }
        }
        (now, rest)
    }

    /// The plane the laser lines are cut by: the table stickers' when they gave one.
    fn line_plane(&self) -> Option<TurntableRegion> {
        self.line_region.or(self.region)
    }

    /// Uses a known capture volume instead of estimating one (e.g. adjusted by the user).
    pub fn with_region(mut self, region: TurntableRegion) -> Self {
        self.region = Some(region);
        self.region_given = true;
        self
    }

    /// The capture volume, once estimated.
    pub fn region(&self) -> Option<&TurntableRegion> {
        self.region.as_ref()
    }

    /// The capture volume in the current sensor frame's terms: `contains` for a point of this
    /// frame (the region moved by the sensor's motion since it was found).
    fn keeps(&self, region: &TurntableRegion, p: Vec3) -> bool {
        match &self.motion {
            Some(m) => region.contains(m.transform_point3(p)),
            None => region.contains(p),
        }
    }
}

impl DepthSource for TurntableFilter {
    fn name(&self) -> &'static str {
        "turntable"
    }

    fn sensor_static(&self) -> bool {
        true
    }

    fn set_sensor_motion(&mut self, motion: Option<scancraft_core::Transform>) {
        self.motion = motion;
    }

    fn needs_line_crop(&self) -> bool { self.defer_lines }

    /// A frame without a marker pose: the hard cuts and only the points the evidence shows to turn
    /// with the platter (nothing is learned from it, and it is not held back). It may only help a
    /// weak pose: scenery, and points nothing was proved about, never find it.
    fn crop_unplaced_lines(&self, cloud: &PointCloud, geometry_led: bool) -> PointCloud {
        let Some(region) = self.region else { return PointCloud::new() };
        if !self.defer_lines {
            return PointCloud::from_points(cloud.points.iter().copied()
                .filter(|p| self.keeps(&region, Vec3::from(p.position))).collect());
        }
        if !self.config.line_crop {
            return cloud.clone();
        }
        if !self.started {
            return PointCloud::new();
        }
        self.unplaced_split(cloud, geometry_led).0
    }

    fn take_unplaced_rest(&self, cloud: &PointCloud) -> PointCloud {
        if !(self.region.is_some() && self.defer_lines && self.config.line_crop && self.started) {
            return PointCloud::new();
        }
        self.unplaced_split(cloud, true).1
    }

    fn observe_line_support(&mut self, markers: &scancraft_markers::MarkerTracker) {
        // Fitted again whenever the stickers seen change (the first frames show a few).
        if self.motion.is_some() {
            if let Some(initial) = self.region {
                let scene = markers.scene_markers();
                if scene.len() != self.table_stickers {
                    self.table_stickers = scene.len();
                    // A fit that fails now (a second layer of stickers came into view) leaves no
                    // plane: the earlier fit was of fewer stickers and is stale.
                    self.line_region = table_correction(initial, &scene, &self.config);
                }
            }
        }
    }

    fn crop_lines(&mut self, cloud: &mut PointCloud, markers: &scancraft_markers::MarkerTracker, pose: scancraft_core::Transform, fuse: bool, frame: u64) {
        if !self.defer_lines || !self.config.line_crop {
            return;
        }
        let Some(initial) = self.region else { return };
        let motion = self.motion.unwrap_or_default();
        // Table <- object frame now; the first one anchors the turn.
        let to_table = crate::compose(&motion, &pose.inverse());
        let turning: Vec<Vec3> = {
            let map = markers.map();
            let map = map.lock().unwrap_or_else(|e| e.into_inner());
            map.markers.iter().map(|m| m.pos()).collect()
        };
        // A "table" that a turning marker lies clearly below is a surface above the platter (a box
        // top, a shelf) or a tilted guess: the part's own markers prove it is not the table. A
        // fitted one is dropped (a later change in the stickers fits again and is checked again);
        // when the estimate from the stripes fails the same test no plane cuts at all.
        let refused = |r: &TurntableRegion| turning.iter().any(|m| r.height_of(to_table.transform_point3(*m)) < -TABLE_MARKER_SLACK_MM);
        if self.line_region.is_some_and(|r| refused(&r)) {
            self.line_region = None;
        }
        self.no_table = self.line_region.is_none() && refused(&initial);
        let plane = self.line_region.unwrap_or(initial);
        // The platter may stand clear of the table the stickers are on: the cut stays under the
        // lowest turning marker (they sit on the platter or on the part, never under its foot).
        let clearance = turning.iter().map(|m| plane.height_of(to_table.transform_point3(*m))).fold(f32::INFINITY, f32::min);
        self.cut_margin = if clearance.is_finite() {
            (clearance - MARKER_THICKNESS_MM).clamp(MIN_CUT_MARGIN_MM.min(self.config.plane_margin_mm), self.config.plane_margin_mm)
        } else {
            self.config.plane_margin_mm
        };
        let mut watch = self.watch.take().unwrap_or_else(|| Watch::new(to_table, plane.normal, !self.config.drop_unhidden_scenery));
        watch.begin_frame(&to_table, turning.iter().copied());
        let table: Vec<Vec3> = cloud.points.iter().map(|p| motion.transform_point3(Vec3::from(p.position))).collect();
        // The sensor's place in the table frame: the free space between it and the stripe is carved.
        let cam = motion.translation;
        if fuse {
            // Inside the capture volume estimated at the start (the part's cylinder above the
            // turntable top) the points go on at once: they start the model at the first marker
            // pose and give ICP something to track a frame the markers cannot place (few turning
            // stickers in view: a real pass of 1,064 frames had a marker pose for one). They still
            // count as evidence. Everything else waits for the evidence of the next frames; the
            // pipeline fuses it when it is released, at its own pose ([`Self::take_ready_lines`]).
            let (mut now_pts, mut now_t, mut wait_pts, mut wait_t) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
            for (p, t) in std::mem::take(&mut cloud.points).into_iter().zip(table) {
                if initial.contains(t) && self.line_keeps(&plane, t, watch.radial(t)) {
                    now_pts.push(p);
                    now_t.push(t);
                } else {
                    wait_pts.push(p);
                    wait_t.push(t);
                }
            }
            if !now_pts.is_empty() {
                watch.observe(&now_pts, &now_t, &pose, cam);
                watch.count_capture_volume(now_pts.len());
            }
            watch.hold(wait_pts, wait_t, pose, to_table, cam, frame);
            self.started |= !now_pts.is_empty();
            *cloud = PointCloud::from_points(now_pts);
            // At most so many frames per call: a stationary turntable that starts to turn releases
            // hundreds of frames at once, and the tracker's lock is held while they are judged.
            self.ready.extend(watch.release(false, LIVE_RELEASE_FRAMES, |t, r| self.line_keeps(&plane, t, r)));
        } else {
            // Not fused: judged at once, the evidence still grows.
            watch.observe(&cloud.points, &table, &pose, cam);
            let bin = watch.bin();
            let points = std::mem::take(&mut cloud.points).into_iter().zip(table)
                .filter(|(p, t)| self.line_keeps(&plane, *t, watch.radial(*t)) && !watch.is_static(*t, Some(pose.transform_point3(Vec3::from(p.position))), bin)).map(|(p, _)| p).collect();
            *cloud = PointCloud::from_points(points);
        }
        self.started |= self.ready.iter().any(|r| !r.cloud.is_empty());
        self.watch = Some(watch);
    }

    fn scenery_report(&self, points: &[Vec3]) -> Option<crate::scenery::SceneryReport> {
        let plane = self.line_plane()?;
        Some(self.watch.as_ref()?.report(points, (plane.normal, plane.offset)))
    }

    fn take_ready_lines(&mut self) -> Vec<HeldLines> {
        std::mem::take(&mut self.ready)
    }

    fn drain_lines(&mut self, max_frames: usize) -> (Vec<HeldLines>, bool) {
        let Some(plane) = self.line_plane() else { return (Vec::new(), false) };
        let Some(mut watch) = self.watch.take() else { return (Vec::new(), false) };
        let mut out: Vec<HeldLines> = if self.ready.len() > max_frames { self.ready.drain(..max_frames).collect() } else { std::mem::take(&mut self.ready) };
        let room = max_frames.saturating_sub(out.len());
        if room > 0 {
            out.extend(watch.release(true, room, |t, r| self.line_keeps(&plane, t, r)));
        }
        let more = !self.ready.is_empty() || watch.held().0 > 0;
        self.watch = Some(watch);
        (out, more)
    }

    fn scenery_counts(&self) -> Option<crate::scenery::SceneryCounts> {
        self.watch.as_ref().map(|w| w.counts())
    }

    fn turntable_region(&self) -> Option<TurntableRegion> {
        self.region
    }

    fn laser_planes(&self) -> Option<(&scancraft_laser::PlanesOrigin, Option<&scancraft_laser::planes::LaserPlaneSet>)> {
        self.inner.laser_planes()
    }

    fn pose_led(&self) -> bool {
        self.inner.pose_led()
    }

    fn observe_markers(&mut self, markers: &[scancraft_laser::MarkerHint]) {
        self.inner.observe_markers(markers);
    }

    fn finish(&mut self) {
        self.inner.finish();
    }

    fn calibrating(&self) -> bool {
        self.inner.calibrating()
    }

    fn too_faint(&self) -> bool {
        self.inner.too_faint()
    }

    fn room_light(&self) -> bool {
        self.inner.room_light()
    }

    fn calibration_progress(&self) -> Option<f32> {
        self.inner.calibration_progress()
    }

    fn expect_markers(&mut self) {
        self.inner.expect_markers();
    }

    fn selects_volume(&self) -> bool {
        true
    }

    fn splits_fusion(&self) -> bool {
        self.inner.splits_fusion()
    }

    /// The points of a cut of the depth image that lie in the capture volume (`None` while the
    /// volume is not estimated yet).
    fn cloud_of_depth(&self, depth: &scancraft_core::DepthMap) -> Option<PointCloud> {
        let region = self.region?;
        let cloud = self.inner.cloud_of_depth(depth)?;
        let mut kept = PointCloud::new();
        for p in cloud.points.iter().filter(|p| self.keeps(&region, Vec3::from(p.position))) {
            kept.push(*p);
        }
        Some(kept)
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let geometry = self.inner.process(frame)?;
        self.filter_geometry(geometry)
    }

    fn process_prepared(&mut self, frame: &SensorFrame, work: crate::PreparedGeometry) -> Option<FrameGeometry> {
        let geometry = self.inner.process_prepared(frame, work)?;
        self.filter_geometry(geometry)
    }
}

impl TurntableFilter {
    fn filter_geometry(&mut self, geometry: FrameGeometry) -> Option<FrameGeometry> {
        if self.region.is_none() {
            let step = (geometry.cloud.len() / 6000).max(1);
            self.pool.extend(geometry.cloud.points.iter().step_by(step).map(|p| Vec3::from(p.position)));
            self.pooled_frames += 1;
            if self.pooled_frames < self.config.init_frames.max(1) {
                return None;
            }
            self.region = estimate_region(&self.pool, &self.config);
            self.pool.clear();
            self.pooled_frames = 0;
            match &self.region {
                Some(r) => log::info!(
                    "turntable: plane normal {:.2?}, centre {:.1?}, radius {:.0} mm, height {:.0} mm",
                    r.normal,
                    r.center,
                    r.radius_mm,
                    r.height_mm
                ),
                None => {
                    log::warn!("turntable: no table plane with an object on it found yet");
                    return None;
                }
            }
        }
        if self.defer_lines {
            return Some(geometry);
        }
        Some(FrameGeometry { cloud: self.crop_unplaced_lines(&geometry.cloud, false), depth: geometry.depth })
    }
}

fn median(values: &mut [f32]) -> f32 {
    if values.is_empty() {
        return f32::MAX;
    }
    let mid = values.len() / 2;
    *values.select_nth_unstable_by(mid, f32::total_cmp).1
}

/// Finds the turntable plane and the object on it in pooled sensor-frame points.
pub fn estimate_region(points: &[Vec3], config: &TurntableConfig) -> Option<TurntableRegion> {
    if points.len() < 500 {
        return None;
    }
    // 1. Plane: RANSAC, preferring planes whose normal points up in the sensor frame, oriented
    //    towards the sensor (origin): the object side. Then refined on all inliers.
    // 1 mm, not 2: a turntable disc a few mm above the table, seen at a grazing angle, let a
    // plane tilted by ~2 degrees through both collect more points within 2 mm than either plane
    // (simulator turntable scene, 2026-11-28); the depth noise of a plane is ~0.25 mm RMS.
    const INLIER_MM: f32 = 1.0;
    let sample: Vec<Vec3> = points.iter().step_by((points.len() / 4000).max(1)).copied().collect();
    let search = PlaneSearch {
        iterations: 400,
        inlier_mm: INLIER_MM,
        orientation: NormalOrientation::TowardsPoint(Vec3::ZERO),
        prefer: Some((Vec3::Z, config.min_up)),
        seed: 0x9e37_79b9,
        ..PlaneSearch::default()
    };
    let plane = refine_plane(points, ransac_plane(&sample, None, &search)?.plane, &[INLIER_MM; 2])?;
    let normal = plane.normal;
    let mut offset = -plane.d;

    // 2. Object: points above the plane, clustered on a grid in plane coordinates, starting from
    //    the one nearest the optical axis (the user aims at the object).
    let margin = config.plane_margin_mm;
    let above: Vec<(Vec3, f32)> = points
        .iter()
        .map(|p| (*p, normal.dot(*p) - offset))
        .filter(|(_, h)| *h > margin && *h < 1000.0)
        .collect();
    if above.len() < 100 {
        return None;
    }
    let u_axis = normal.any_orthonormal_vector();
    let v_axis = normal.cross(u_axis);
    let flat = |p: Vec3| Vec2::new(u_axis.dot(p), v_axis.dot(p));
    const CELL_MM: f32 = 5.0;
    let cell = |q: Vec2| [(q.x / CELL_MM).floor() as i32, (q.y / CELL_MM).floor() as i32];
    let mut occupancy: HashMap<[i32; 2], usize> = HashMap::new();
    for (p, _) in &above {
        *occupancy.entry(cell(flat(*p))).or_default() += 1;
    }
    // Connected components of occupied cells. Gaps of up to one empty cell are bridged: parts of
    // one object often do not touch in view (occlusion, dropped silhouette pixels), while the
    // background is usually further away. Cells with a single point are noise and bridge nothing.
    let CellComponents { label: component, sizes } = cell_components(&occupancy, 2, 2);
    // The object: the user aims at it, and it stands in front of any background. Among the
    // sizeable components (at least 5 % of the points above the plane) reaching within 15 degrees
    // of the optical axis, take the nearest one (median distance); failing that, the component
    // closest to the axis.
    let off_axis = |p: Vec3| (p.x * p.x + p.z * p.z).sqrt() / p.y.max(1e-3);
    let mut per_component: Vec<(f32, Vec<f32>)> = vec![(f32::MAX, Vec::new()); sizes.len()];
    for (p, _) in above.iter().filter(|(p, _)| p.y > 1.0) {
        if let Some(&id) = component.get(&cell(flat(*p))) {
            per_component[id].0 = per_component[id].0.min(off_axis(*p));
            per_component[id].1.push(p.length());
        }
    }
    let min_size = above.len() / 20;
    let near_axis = 15f32.to_radians().tan();
    let chosen = (0..sizes.len())
        .filter(|&id| sizes[id] >= min_size.max(20) && per_component[id].0 <= near_axis)
        .min_by(|&a, &b| median(&mut per_component[a].1.clone()).total_cmp(&median(&mut per_component[b].1.clone())))
        .or_else(|| (0..sizes.len()).min_by(|&a, &b| per_component[a].0.total_cmp(&per_component[b].0)))?;
    let mut object: Vec<(Vec3, f32)> =
        above.iter().filter(|(p, _)| component.get(&cell(flat(*p))) == Some(&chosen)).copied().collect();
    if object.len() < 50 {
        return None;
    }

    // 3. A turntable disc standing on the table: a thin, dominant layer of constant height low in
    //    the cluster (curved object surfaces spread over many heights). Raise the plane to it if
    //    enough of the cluster still stands above it.
    let mut heights: Vec<f32> = object.iter().map(|(_, h)| *h).collect();
    heights.sort_by(f32::total_cmp);
    let median = heights[heights.len() / 2];
    let mut bins: HashMap<i32, usize> = HashMap::new();
    for h in heights.iter().filter(|h| **h < median) {
        *bins.entry(h.floor() as i32).or_default() += 1;
    }
    if let Some((&bin, &peak)) = bins.iter().max_by_key(|(b, c)| (**c, -**b)) {
        let centre = bin as f32 + 0.5;
        let layer: Vec<f32> = heights.iter().copied().filter(|h| (h - centre).abs() <= 1.5).collect();
        let top = layer.iter().sum::<f32>() / layer.len() as f32;
        let standing = heights.iter().filter(|h| **h > top + margin).count();
        let n = heights.len();
        if peak * 10 >= n && layer.len() * 4 >= n && standing * 10 >= n * 3 {
            offset += top;
            object = object.into_iter().map(|(p, h)| (p, h - top)).filter(|(_, h)| *h > margin).collect();
        }
    }

    // 4. Cylinder around the object.
    let centre_2d = object.iter().map(|(p, _)| flat(*p)).sum::<Vec2>() / object.len() as f32;
    let mut radii: Vec<f32> = object.iter().map(|(p, _)| (flat(*p) - centre_2d).length()).collect();
    radii.sort_by(f32::total_cmp);
    let extent = radii[(radii.len() * 98 / 100).min(radii.len() - 1)];
    let mut tops: Vec<f32> = object.iter().map(|(_, h)| *h).collect();
    tops.sort_by(f32::total_cmp);
    let top = tops[(tops.len() * 98 / 100).min(tops.len() - 1)];
    let radius = config
        .radius_mm
        .unwrap_or_else(|| (extent * config.radius_factor + config.auto_margin_mm).min(config.max_radius_mm));
    let height = config.height_mm.unwrap_or(top + config.auto_margin_mm);
    let center = u_axis * centre_2d.x + v_axis * centre_2d.y + normal * offset;
    Some(TurntableRegion { normal, offset, center, radius_mm: radius, height_mm: height, plane_margin_mm: margin })
}

/// Held stripe frames judged and released per processed frame at most.
const LIVE_RELEASE_FRAMES: usize = 32;

/// Safety bound of the laser lines' height above the table when none is set (the depth window
/// limits the range anyway; a 30 cm vase must not lose its top).
const LINE_MAX_HEIGHT_MM: f32 = 600.0;

/// Safety bound of the laser lines' distance from the turntable axis (once the turn measured it)
/// when the user set none: generous, a long part must keep its ends.
const LINE_MAX_RADIUS_MM: f32 = 400.0;

/// A sticker's own thickness: the part's foot is this far under the markers that stand on it.
const MARKER_THICKNESS_MM: f32 = 0.5;

/// The cut over the table plane never goes below this (noise of the plane, a moving scanner's
/// scatter), whatever the markers say.
const MIN_CUT_MARGIN_MM: f32 = 1.0;

/// A turning marker may lie this far under a fitted table plane (sticker thickness, fit noise).
const TABLE_MARKER_SLACK_MM: f32 = 3.0;

/// Three stickers or more this far under the fitted plane, level with one another, are a second
/// layer (a platter or board round which the table lies lower); the scatter of a moving scanner's
/// marker poses stays below it for single stickers.
const TABLE_SECOND_LAYER_MM: f32 = 2.5;

/// A sticker this far under the fitted plane is a second layer; closer is the scatter of a moving
/// scanner's marker poses (2.5 mm seen with a 25 mm sway).
const TABLE_LAYER_SLACK_MM: f32 = 4.0;

// The stationary table plane for the laser crop. Sparse stripes can fit a face of the part
// instead of the support, and a platter hides the table; a consensus of static table stickers
// is the table itself. Only the plane of `r` is replaced.
fn table_correction(mut r: TurntableRegion, scene: &[Vec3], cfg: &TurntableConfig) -> Option<TurntableRegion> {
    if scene.len() < 4 {
        return None;
    }
    let search = PlaneSearch {
        iterations: 64,
        inlier_mm: 1.0,
        orientation: NormalOrientation::TowardsPoint(Vec3::ZERO),
        ..Default::default()
    };
    let fit = ransac_plane(scene, None, &search)?;
    if fit.inliers < 4 || fit.inliers * 2 <= scene.len() {
        return None;
    }
    let plane = refine_plane(scene, fit.plane, &[1.0])?;
    // No competing layer below it (stickers on two heights say nothing about the table), and a
    // normal that looks up.
    if plane.normal.z < cfg.min_up || !scene.iter().all(|p| plane.normal.dot(*p) + plane.d >= -TABLE_LAYER_SLACK_MM) {
        return None;
    }
    // A coherent layer a little lower (three or more stickers, as many as the upper layer's fifth)
    // is the real table under a raised one: the plane of the upper layer would cut a few
    // millimetres of the part's foot. A lone sticker or two is the scatter of a moving scanner.
    let lower: Vec<f32> = scene.iter().map(|p| plane.normal.dot(*p) + plane.d).filter(|h| *h < -TABLE_SECOND_LAYER_MM).collect();
    if lower.len() >= 3 && lower.len() * 5 >= scene.len() {
        let mean = lower.iter().sum::<f32>() / lower.len() as f32;
        if lower.iter().all(|h| (h - mean).abs() <= 1.5) {
            return None;
        }
    }
    // A row of stickers constrains a line, not a plane. Require inliers
    // spanning at least 10 mm transverse to a long chord of the layout.
    let inliers: Vec<_> = scene.iter().copied().filter(|p| (plane.normal.dot(*p) + plane.d).abs() <= 1.).collect();
    let origin = *inliers.first()?;
    let chord = inliers.iter().map(|p| *p - origin).max_by(|a,b| a.length_squared().total_cmp(&b.length_squared()))?.normalize_or_zero();
    if !inliers.iter().any(|p| chord.cross(*p - origin).length() >= 10.) {
        return None;
    }
    r.normal = plane.normal;
    r.offset = -plane.d;
    r.center -= r.normal * r.height_of(r.center);
    Some(r)
}

#[cfg(test)]
mod tests {
    use super::*;

    impl TurntableFilter {
        /// `crop_lines` for the unit tests of the motion judgement: the points fused at once
        /// (inside the capture volume) are handed over with the released frames, at the frame's pose.
        fn crop_lines_t(&mut self, cloud: &mut PointCloud, markers: &scancraft_markers::MarkerTracker, pose: scancraft_core::Transform, fuse: bool, frame: u64) {
            self.crop_lines(cloud, markers, pose, fuse, frame);
            if fuse && !cloud.is_empty() && self.defer_lines && self.config.line_crop {
                self.ready.push(HeldLines { cloud: std::mem::take(cloud), pose, frame, fragment: true });
            }
        }
    }

    use crate::OnDeviceDepth;
    use glam::{Mat3, Quat};
    use scancraft_core::{DepthMap, PinholeIntrinsics, Transform};
    use super::HeldLines;
    use scancraft_slam::{Tracker, TrackingState};

    const W: usize = 160;
    const H: usize = 128;
    const DISC_R: f32 = 100.0;
    const DISC_TOP: f32 = 15.0;

    /// Spheres (object frame: turntable axis = z, disc top at z = 15) making up the object.
    fn object() -> [(Vec3, f32); 3] {
        [
            (Vec3::new(24.0, 6.0, DISC_TOP + 24.0), 24.0),
            (Vec3::new(-12.0, -12.0, DISC_TOP + 17.0), 17.0),
            (Vec3::new(2.0, 26.0, DISC_TOP + 12.0), 12.0),
        ]
    }

    fn intrinsics() -> PinholeIntrinsics {
        PinholeIntrinsics { fx: 185.0, fy: 185.0, cx: 79.5, cy: 63.5 }
    }

    /// Sensor pose in the world (world <- sensor): 300 mm from the axis, looking 35 degrees down.
    fn sensor_pose() -> Transform {
        let target = Vec3::new(0.0, 0.0, 35.0);
        let elevation = 35f32.to_radians();
        let position = target + Vec3::new(0.0, -elevation.cos(), elevation.sin()) * 300.0;
        let forward = (target - position).normalize();
        let right = forward.cross(Vec3::Z).normalize();
        let up = right.cross(forward);
        Transform { rotation: Quat::from_mat3(&Mat3::from_cols(right, forward, up)), translation: position, scale: Vec3::ONE }
    }

    fn ray_sphere(o: Vec3, d: Vec3, c: Vec3, r: f32) -> Option<f32> {
        let oc = o - c;
        let (a, b, cc) = (d.dot(d), 2.0 * oc.dot(d), oc.dot(oc) - r * r);
        let disc = b * b - 4.0 * a * cc;
        (disc >= 0.0).then(|| (-b - disc.sqrt()) / (2.0 * a)).filter(|t| *t > 0.0)
    }

    /// Depth image of the scene with the turntable turned by `angle` (radians): table (z = 0), a
    /// back wall (y = 180), the disc and the object on it.
    fn render(angle: f32) -> DepthMap {
        let k = intrinsics();
        let pose = sensor_pose();
        let o = pose.translation;
        let to_object = Quat::from_rotation_z(-angle);
        let mut data = vec![0u16; W * H];
        for v in 0..H {
            for u in 0..W {
                // Unnormalised ray with unit forward component: the ray parameter is the depth.
                let d_sensor = Vec3::new((u as f32 - k.cx) / k.fx, 1.0, -(v as f32 - k.cy) / k.fy);
                let d = pose.rotation * d_sensor;
                let mut t = f32::MAX;
                if d.z < 0.0 {
                    t = t.min(-o.z / d.z); // table
                }
                if d.y > 0.0 {
                    t = t.min((180.0 - o.y) / d.y); // wall
                }
                // Disc top.
                if d.z < 0.0 {
                    let td = (DISC_TOP - o.z) / d.z;
                    let p = o + d * td;
                    if p.truncate().length() <= DISC_R {
                        t = t.min(td);
                    }
                }
                // Disc side (cylinder r = 100, 0 <= z <= 15).
                let (a, b, c) = (d.x * d.x + d.y * d.y, 2.0 * (o.x * d.x + o.y * d.y), o.x * o.x + o.y * o.y - DISC_R * DISC_R);
                let disc = b * b - 4.0 * a * c;
                if disc >= 0.0 {
                    let ts = (-b - disc.sqrt()) / (2.0 * a);
                    let z = o.z + d.z * ts;
                    if ts > 0.0 && (0.0..=DISC_TOP).contains(&z) {
                        t = t.min(ts);
                    }
                }
                let (oo, dd) = (to_object * o, to_object * d);
                for (c, r) in object() {
                    if let Some(ts) = ray_sphere(oo, dd, c, r) {
                        t = t.min(ts);
                    }
                }
                if t < 600.0 {
                    data[v * W + u] = (t * 100.0).round() as u16;
                }
            }
        }
        DepthMap::new(W as u32, H as u32, 0.01, data).with_intrinsics(k)
    }

    fn frame(i: u64, angle: f32) -> SensorFrame {
        let mut f = SensorFrame::new(i, i * 66);
        f.depth = Some(render(angle));
        f
    }

    const STEP: f32 = 0.035; // 2 degrees per frame

    // ---- deferred laser lines: hard cuts and motion ------------------------------------------

    use scancraft_core::Point3D;

    const AXIS: Vec3 = Vec3::new(0., 300., 0.);

    fn line_region() -> TurntableRegion {
        TurntableRegion { normal: Vec3::Z, offset: 0., center: AXIS, radius_mm: 40., height_mm: 60., plane_margin_mm: 3. }
    }

    /// Marker world <- sensor when the turntable has turned by `phi` about the axis through `AXIS`.
    fn pose_at(phi: f32) -> Transform {
        let q = Quat::from_rotation_z(-phi);
        Transform::from_rotation_translation(q, AXIS - q * AXIS)
    }

    /// The sensor-frame position of an object-frame point when the turntable has turned by `phi`.
    fn turned(o: Vec3, phi: f32) -> Vec3 {
        AXIS + Quat::from_rotation_z(phi) * (o - AXIS)
    }

    fn tracker_with_ring(radius: f32) -> scancraft_markers::MarkerTracker {
        let mut map = scancraft_markers::MarkerMap::new();
        for k in 0..8 {
            let a = k as f32 * std::f32::consts::TAU / 8.;
            map.add(AXIS + Vec3::new(a.cos(), a.sin(), 0.) * radius, 6.);
        }
        scancraft_markers::MarkerTracker::with_fixed_map(Default::default(), map)
    }

    fn laser_filter(config: TurntableConfig) -> TurntableFilter {
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150., 600.)), config).with_region(line_region());
        filter.defer_lines();
        filter
    }

    /// A dense wall 160 mm behind the axis, 80 mm wide and 40 mm high, as seen from the sensor at the origin.
    fn wall_points() -> Vec<Vec3> {
        (0..40).flat_map(|i| (0..11).map(move |j| AXIS + Vec3::new(-40. + 2. * i as f32, 160., 5. + 4. * j as f32))).collect()
    }

    /// A panel through the axis, 90 mm wide and 40 mm high: a part that hides the wall as it turns.
    fn panel_points() -> Vec<Vec3> {
        (0..=30).flat_map(|i| (0..11).map(move |j| AXIS + Vec3::new(-45. + 3. * i as f32, 0., 5. + 4. * j as f32))).collect()
    }

    /// True if a stripe point of the wall lies behind one of `blockers` as seen from the sensor
    /// (the origin): a part standing in front of it hides it.
    fn hidden_by(w: Vec3, blockers: &[Vec3]) -> bool {
        let d = w.normalize();
        blockers.iter().any(|b| {
            let along = b.dot(d);
            along < w.length() - 10. && (*b - d * along).length() < 3.0
        })
    }

    /// Part (a ring of pegs 20-45 mm from the axis, turning, and with `panel` a panel that hides
    /// the wall) and a static wall 160 mm from the axis, seen only where nothing stands in front;
    /// frames of 2 degrees. Returns (part points, wall points, points sent) fused after `frames`
    /// frames and a drain.
    fn run_scene(filter: &mut TurntableFilter, tracker: &scancraft_markers::MarkerTracker, frames: usize, wall: bool) -> (usize, usize, usize) {
        run_scene_with(filter, tracker, frames, wall, true)
    }

    fn run_scene_with(filter: &mut TurntableFilter, tracker: &scancraft_markers::MarkerTracker, frames: usize, wall: bool, panel: bool) -> (usize, usize, usize) {
        let mut part: Vec<Vec3> = (0..40).map(|i| {
            let a = i as f32 * 0.37;
            AXIS + Vec3::new(a.cos() * (20. + (i % 5) as f32 * 5.), a.sin() * (20. + (i % 5) as f32 * 5.), 5. + (i % 7) as f32 * 4.)
        }).collect();
        if panel {
            part.extend(panel_points());
        }
        let wall_pts = wall_points();
        let (mut got_part, mut got_wall, mut sent) = (0, 0, 0);
        let take = |lines: Vec<HeldLines>, got_part: &mut usize, got_wall: &mut usize| {
            for held in lines {
                let to_sensor = held.pose;
                for p in &held.cloud.points {
                    // Back to the turntable's frame at its start: the wall would smear there.
                    let o = to_sensor.transform_point3(Vec3::from(p.position));
                    if (o - AXIS).truncate().length() > 100. { *got_wall += 1 } else { *got_part += 1 }
                }
            }
        };
        for k in 0..frames {
            let phi = k as f32 * 0.035;
            let mut cloud = PointCloud::new();
            let turning: Vec<Vec3> = part.iter().map(|o| turned(*o, phi)).collect();
            for t in &turning {
                cloud.push(Point3D::new(t.to_array()));
            }
            if wall {
                for w in wall_pts.iter().filter(|w| !hidden_by(**w, &turning)) {
                    cloud.push(Point3D::new(w.to_array()));
                }
            }
            sent += part.len();
            filter.crop_lines_t(&mut cloud, tracker, pose_at(phi), true, k as u64);
            assert!(cloud.is_empty(), "a fused frame is held, not passed on at once");
            take(filter.take_ready_lines(), &mut got_part, &mut got_wall);
        }
        take(filter.drain_lines(usize::MAX).0, &mut got_part, &mut got_wall);
        (got_part, got_wall, sent)
    }

    #[test]
    fn a_wall_that_stays_in_the_table_frame_is_dropped_and_the_turning_part_is_kept() {
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let (part, wall, sent) = run_scene(&mut filter, &tracker, 200, true);
        assert!(wall < 440 * 200 / 50, "static wall points were passed on: {wall} of {}", 440 * 200);
        assert_eq!(part, sent, "part points lost");
        // The control: nothing cropped lets the wall through.
        let mut open = laser_filter(TurntableConfig { line_crop: false, ..Default::default() });
        let mut cloud = PointCloud::new();
        cloud.push(Point3D::new([0., 460., 20.]));
        open.crop_lines(&mut cloud, &tracker, pose_at(0.), true, 0);
        assert_eq!(cloud.len(), 1);
    }

    #[test]
    fn a_surface_above_the_turning_markers_is_not_the_table() {
        // Stickers on a static shelf 40 mm over the platter fit a plane; the part's own markers
        // lie under it, so it is no table and cuts nothing of the part (review of round 4, finding 2).
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        filter.line_region = Some(TurntableRegion { offset: 40., ..line_region() });
        let (part, wall, sent) = run_scene(&mut filter, &tracker, 200, true);
        assert_eq!(part, sent, "part points lost to a plane above the markers");
        assert!(wall < 440 * 200 / 50, "{wall} wall points");
        assert!(filter.line_region.is_none(), "the shelf plane stayed");
    }

    /// Turns `points` (sensor frame at the start) through `frames` frames of 2 degrees and returns how
    /// many of every frame's points are fused.
    fn fused_share(points: &[Vec3], frames: usize) -> f32 {
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let mut got = 0;
        for k in 0..frames {
            let phi = k as f32 * STEP;
            let mut cloud = PointCloud::new();
            for o in points {
                cloud.push(Point3D::new(turned(*o, phi).to_array()));
            }
            filter.crop_lines_t(&mut cloud, &tracker, pose_at(phi), true, k as u64);
            got += filter.take_ready_lines().iter().map(|h| h.cloud.len()).sum::<usize>();
        }
        got += filter.drain_lines(usize::MAX).0.iter().map(|h| h.cloud.len()).sum::<usize>();
        got as f32 / (points.len() * frames) as f32
    }

    #[test]
    fn a_two_fold_part_and_a_wide_face_are_kept_through_a_full_turn() {
        // A bar 140 mm either side of the axis meets its other end in every voxel after a half
        // turn; a flat plate 100-180 mm out and 80 mm wide passes through voxels twice. Neither is
        // static: scenery is there at every angle, a part at a few (review of round 4, finding 1).
        let bar: Vec<Vec3> = (0..60).map(|i| AXIS + Vec3::new(-140. + 280. * i as f32 / 59., (i % 3) as f32 * 3., 8.)).collect();
        let bar_share = fused_share(&bar, 180);
        assert!(bar_share > 0.999, "bar {bar_share}");
        let plate: Vec<Vec3> = (0..400).map(|i| AXIS + Vec3::new(100. + 4.5 * (i % 20) as f32, -40. + 4.2 * (i / 20) as f32, 8.)).collect();
        let share = fused_share(&plate, 180);
        assert!(share > 0.999, "plate {share}");
        // The control: the same points left standing are scenery.
        let wall: Vec<Vec3> = (0..60).map(|i| AXIS + Vec3::new(-40. + 2. * i as f32, 160., 5.)).collect();
        let mut filter = laser_filter(TurntableConfig::default());
        let tracker = tracker_with_ring(60.);
        let mut got = 0;
        for k in 0..180 {
            let mut cloud = PointCloud::new();
            for w in &wall {
                cloud.push(Point3D::new(w.to_array()));
            }
            filter.crop_lines_t(&mut cloud, &tracker, pose_at(k as f32 * STEP), true, k);
            got += filter.take_ready_lines().iter().map(|h| h.cloud.len()).sum::<usize>();
        }
        got += filter.drain_lines(usize::MAX).0.iter().map(|h| h.cloud.len()).sum::<usize>();
        // Nothing turns in front of this row: a fixed stripe sees it as it sees the wall of a can
        // wider than the ring of stickers, so it is kept (counted as undecided), not dropped.
        let counts = filter.scenery_counts().expect("counts");
        assert_eq!((got, counts.dropped_static), (60 * 180, 0), "{counts:?}");
        assert_eq!(counts.undecided_revolution, 60 * 180, "{counts:?}");
    }

    #[test]
    fn nothing_is_judged_before_the_turn_has_shown_anything() {
        // A turntable that stands still tells nothing: a wall and a part look alike, and both are kept
        // (after the hold limit, or when the pass ends).
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let mut cloud = PointCloud::new();
        for x in [-30., 0., 30.] {
            cloud.push(Point3D::new([x, 460., 20.]));
        }
        for k in 0..30 {
            let mut c = cloud.clone();
            filter.crop_lines_t(&mut c, &tracker, pose_at(0.), true, k);
            assert!(c.is_empty() && filter.take_ready_lines().is_empty());
        }
        let drained: usize = filter.drain_lines(usize::MAX).0.iter().map(|h| h.cloud.len()).sum();
        assert_eq!(drained, 90);
    }

    #[test]
    fn the_frame_cap_judges_the_oldest_frames_and_counts_what_it_could_not_decide() {
        // A turntable that does not turn: the cap releases frames, judged by the evidence there
        // is (none), so every point is kept and counted as undecided, none dropped silently.
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let (mut released, frames) = (0usize, crate::scenery::HOLD_MAX_FRAMES + 100);
        for k in 0..frames {
            let mut c = PointCloud::new();
            for x in [-30., 0., 30.] {
                c.push(Point3D::new([x, 460., 20.]));
            }
            filter.crop_lines_t(&mut c, &tracker, pose_at(0.), true, k as u64);
            released += filter.take_ready_lines().iter().map(|h| h.cloud.len()).sum::<usize>();
        }
        assert!(released >= 3 * 99, "the cap released only {released} points");
        let counts = filter.scenery_counts().expect("counts");
        assert_eq!((counts.dropped_static, counts.kept_undecided as usize), (0, released), "{counts:?}");
        let rest: usize = filter.drain_lines(usize::MAX).0.iter().map(|h| h.cloud.len()).sum();
        assert_eq!(released + rest, 3 * frames);
    }

    #[test]
    fn what_is_inside_the_ring_of_turning_markers_is_never_judged_static() {
        // A static disc of points 30 mm from the axis looks like a surface of revolution: kept.
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let disc: Vec<Vec3> = (0..24).map(|i| AXIS + Vec3::new((i as f32 * 0.5).cos() * 30., (i as f32 * 0.5).sin() * 30., 10.)).collect();
        let mut sent = 0;
        let mut got = 0;
        for k in 0..80 {
            let mut cloud = PointCloud::new();
            for p in &disc {
                cloud.push(Point3D::new(p.to_array()));
            }
            sent += disc.len();
            filter.crop_lines_t(&mut cloud, &tracker, pose_at(k as f32 * 0.035), true, k);
            got += filter.take_ready_lines().iter().map(|h| h.cloud.len()).sum::<usize>();
        }
        got += filter.drain_lines(usize::MAX).0.iter().map(|h| h.cloud.len()).sum::<usize>();
        assert_eq!(got, sent);
    }

    #[test]
    fn points_at_the_axis_sweep_nothing_and_are_kept_without_markers() {
        // No markers: the exempt circle is the 15 mm margin. A static pole at the axis is kept; one
        // 100 mm away is kept too (nothing hides it), but counted as undecided.
        let tracker = scancraft_markers::MarkerTracker::with_fixed_map(Default::default(), scancraft_markers::MarkerMap::new());
        let mut filter = laser_filter(TurntableConfig::default());
        let (mut near, mut far) = (0, 0);
        for k in 0..200 {
            let mut cloud = PointCloud::new();
            cloud.push(Point3D::new((AXIS + Vec3::new(2., 1., 20.)).to_array()));
            cloud.push(Point3D::new((AXIS + Vec3::new(100., 0., 20.)).to_array()));
            filter.crop_lines_t(&mut cloud, &tracker, pose_at(k as f32 * 0.035), true, k);
            for h in filter.take_ready_lines() {
                near += h.cloud.points.iter().filter(|p| p.position[0] < 50.).count();
                far += h.cloud.points.iter().filter(|p| p.position[0] > 50.).count();
            }
        }
        for h in filter.drain_lines(usize::MAX).0 {
            near += h.cloud.points.iter().filter(|p| p.position[0] < 50.).count();
            far += h.cloud.points.iter().filter(|p| p.position[0] > 50.).count();
        }
        assert_eq!(near, 200);
        assert_eq!(far, 200);
        let counts = filter.scenery_counts().expect("counts");
        assert_eq!((counts.dropped_static, counts.undecided_revolution), (0, 200), "{counts:?}");
    }

    #[test]
    fn the_plane_and_the_dimensions_set_by_the_user_are_the_only_other_cuts() {
        let tracker = tracker_with_ring(60.);
        let spread = |filter: &mut TurntableFilter| {
            let mut cloud = PointCloud::new();
            // below the plane, just above it, in the table frame; 120 mm from the axis; 200 mm high
            for p in [Vec3::new(0., 300., 1.), Vec3::new(0., 300., 10.), Vec3::new(120., 300., 10.), Vec3::new(0., 300., 200.)] {
                cloud.push(Point3D::new(p.to_array()));
            }
            filter.crop_lines_t(&mut cloud, &tracker, pose_at(0.), true, 0);
            filter.drain_lines(usize::MAX).0.iter().flat_map(|h| h.cloud.points.iter().map(|p| p.position[0] as i32 + p.position[2] as i32)).collect::<Vec<_>>()
        };
        // Default: only the plane (3 mm margin) cuts; the region's own radius 40 / height 60 are no bounds.
        assert_eq!(spread(&mut laser_filter(TurntableConfig::default())), [10, 130, 200]);
        // The user's dimensions win.
        let set = TurntableConfig { radius_mm: Some(50.), height_mm: Some(100.), ..Default::default() };
        assert_eq!(spread(&mut laser_filter(set)), [10]);
        // A plane that does not look up is no table: nothing is cut by it.
        let mut wall = laser_filter(TurntableConfig::default());
        wall.region = Some(TurntableRegion { normal: -Vec3::Y, offset: -600., ..line_region() });
        assert_eq!(spread(&mut wall).len(), 4);
    }

    #[test]
    fn the_safety_radius_is_generous_and_a_plane_not_from_table_stickers_cuts_nothing() {
        // A long part (350 mm from the axis) is within the default bound, 450 mm is not.
        let filter = laser_filter(TurntableConfig::default());
        let plane = line_region();
        let up = AXIS + Vec3::Z * 20.;
        assert!(filter.line_keeps(&plane, up, Some(350.)));
        assert!(!filter.line_keeps(&plane, up, Some(450.)));
        // The given plane (`with_region`) is trusted; the stripes' own estimate is not: a point
        // under it passes.
        assert!(!filter.line_keeps(&plane, AXIS - Vec3::Z * 10., Some(100.)));
        let mut estimated = TurntableFilter::new(Box::new(OnDeviceDepth::new(150., 600.)), TurntableConfig::default());
        estimated.region = Some(plane);
        estimated.defer_lines();
        assert!(estimated.line_keeps(&plane, AXIS - Vec3::Z * 10., Some(100.)), "an estimated plane cuts nothing");
        assert!(!estimated.line_keeps(&plane, AXIS + Vec3::Z * 1000., Some(100.)), "the height bound still holds");
    }

    #[test]
    fn a_frame_without_a_marker_pose_passes_nothing_until_the_model_started() {
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        // A point of the part, 100 mm out, in the stripe for 4 frames of every 12.
        let part = AXIS + Vec3::new(100., 0., 20.);
        let mut cloud = PointCloud::new();
        cloud.push(Point3D::new(part.to_array()));
        assert!(filter.crop_unplaced_lines(&cloud, false).is_empty());
        for k in 0..200 {
            let phi = k as f32 * 0.035;
            let mut c = PointCloud::new();
            if k % 12 < 4 {
                c.push(Point3D::new(turned(part, phi).to_array()));
            }
            filter.crop_lines_t(&mut c, &tracker, pose_at(phi), true, k);
            filter.take_ready_lines();
        }
        // Started now: a weak frame (no pose of its own, so no object-frame evidence) keeps only
        // what was seen empty at other angles, a part that comes and goes; a point that was only
        // judged by the safety circle, at the axis, or never seen is left out (a disc cannot fix a
        // turn, and scenery least of all must not find it).
        let phi = 199. * 0.035;
        let mut seen = PointCloud::new();
        seen.push(Point3D::new(turned(part, phi).to_array()));
        assert!(filter.crop_unplaced_lines(&seen, false).is_empty(), "no free-space evidence: not proved");
        assert!(filter.crop_unplaced_lines(&cloud, false).is_empty(), "nothing was ever seen there");
        let mut outside = PointCloud::new();
        outside.push(Point3D::new([0., 300., 1.]));
        assert!(filter.crop_unplaced_lines(&outside, false).is_empty(), "below the plane");
    }

    #[test]
    fn the_table_plane_comes_from_the_table_stickers_even_a_few_millimetres_below_the_platter() {
        let face = TurntableRegion { offset: 0., ..line_region() };
        // Table stickers 8 mm under the platter top, spread over 150 mm.
        let scene: Vec<_> = (0..8).map(|i| Vec3::new((i % 4) as f32 * 50. - 75., 200. + (i / 4) as f32 * 150., -8.)).collect();
        let table = table_correction(face, &scene, &Default::default()).unwrap();
        assert!((table.offset + 8.).abs() < 0.01 && table.normal.dot(Vec3::Z) > 0.999);
        // The extents of the estimate are left alone.
        assert_eq!((table.radius_mm, table.height_mm), (face.radius_mm, face.height_mm));
        // Stickers on two heights, a row, three stickers: no table.
        let mut layered = scene.clone();
        layered.push(Vec3::new(0., 260., -30.));
        assert!(table_correction(face, &layered, &Default::default()).is_none());
        let row: Vec<_> = (0..5).map(|i| Vec3::new(i as f32 * 30., 200., -8.)).collect();
        assert!(table_correction(face, &row, &Default::default()).is_none());
        assert!(table_correction(face, &scene[..3], &Default::default()).is_none());
        // A table plane that looks sideways is none either.
        let wall: Vec<_> = (0..8).map(|i| Vec3::new((i % 4) as f32 * 40., 400., (i / 4) as f32 * 60.)).collect();
        assert!(table_correction(face, &wall, &Default::default()).is_none());
    }

    #[test]
    fn judging_a_frame_costs_little() {
        // 2000 stripe points a frame (a USB laser pass) over a turning part and a static wall.
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let part: Vec<Vec3> = (0..1400).map(|i| AXIS + Vec3::new((i as f32 * 0.31).cos(), (i as f32 * 0.31).sin(), 0.) * (10. + (i % 60) as f32) + Vec3::Z * (4. + (i % 37) as f32)).collect();
        let wall: Vec<Vec3> = (0..600).map(|i| AXIS + Vec3::new(-90. + 0.3 * i as f32, 170., 4. + (i % 53) as f32)).collect();
        let started = std::time::Instant::now();
        let frames = 300;
        for k in 0..frames {
            let phi = k as f32 * 0.025;
            let mut cloud = PointCloud::new();
            for o in &part {
                cloud.push(Point3D::new(turned(*o, phi).to_array()));
            }
            for w in &wall {
                cloud.push(Point3D::new(w.to_array()));
            }
            filter.crop_lines_t(&mut cloud, &tracker, pose_at(phi), true, k);
            filter.take_ready_lines();
        }
        let ms = started.elapsed().as_secs_f32() * 1000. / frames as f32;
        println!("laser crop: {ms:.2} ms a frame of 2000 points (including building the frame)");
        if !cfg!(debug_assertions) {
            assert!(ms < 6., "{ms:.2} ms a frame");
        }
    }


    #[test]
    fn a_coherent_lower_layer_of_stickers_is_no_table_but_a_scattered_one_is_the_scatter_of_the_scanner() {
        let face = TurntableRegion { offset: 0., ..line_region() };
        // Eight stickers on a raised board 1.5 mm under the platter top and four on the real table
        // 5 mm under it: the plane of the board would cut the foot of the part by 3 mm + 3.5.
        let board: Vec<Vec3> = (0..8).map(|i| Vec3::new((i % 4) as f32 * 50. - 75., 200. + (i / 4) as f32 * 150., -1.5)).collect();
        let table: Vec<Vec3> = (0..4).map(|i| Vec3::new(i as f32 * 40. - 60., 300., -5.)).collect();
        let layered: Vec<Vec3> = board.iter().chain(&table).copied().collect();
        assert!(table_correction(face, &layered, &Default::default()).is_none(), "two layers gave a plane");
        // One sticker 3 mm lower (the 2.5 mm scatter of a moving scanner's marker poses): the plane stays.
        let mut scattered = board.clone();
        scattered[3].z -= 3.0;
        assert!(table_correction(face, &scattered, &Default::default()).is_some());
    }

    #[test]
    fn a_fit_that_fails_later_leaves_no_stale_plane() {
        // The stickers seen change (a second layer comes into view): the earlier plane was fitted
        // from fewer of them and must not stay.
        let mut filter = laser_filter(TurntableConfig::default());
        filter.line_region = Some(line_region());
        filter.table_stickers = 8;
        filter.motion = Some(Transform::default());
        let tracker = scancraft_markers::MarkerTracker::with_fixed_map(Default::default(), scancraft_markers::MarkerMap::new());
        // (no scene markers: the count changes from 8 to 0 and the fit fails)
        filter.observe_line_support(&tracker);
        assert!(filter.line_region.is_none(), "the stale plane stayed");
    }

    #[test]
    fn a_static_edge_grazed_by_background_rays_is_not_seen_empty() {
        // The camera is at the origin, the turntable axis 300 mm ahead. Every frame a static edge
        // (1, 462, 21) and the background behind it (3, 522, 24) are returned: the background ray
        // passes through the edge's voxel at the angles where the edge is hit itself. That is no
        // free space; it made the edge "not persistent" and a candidate for the weak-pose ICP.
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        for k in 0..181u64 {
            let mut cloud = PointCloud::new();
            for p in [[1., 462., 21.], [3., 522., 24.], [1.5, 463., 21.], [2., 492., 22.5]] {
                cloud.push(Point3D::new(p));
            }
            filter.crop_lines_t(&mut cloud, &tracker, pose_at(k as f32 * STEP), true, k);
            filter.take_ready_lines();
        }
        let watch = filter.watch.as_ref().expect("a watch");
        let bin = watch.bin();
        let edge = Vec3::new(1., 462., 21.);
        assert!(!watch.is_turning(edge, Some(edge), bin), "{:?}", watch.verdict(edge, Some(edge), bin));
        assert!(!matches!(watch.verdict(edge, Some(edge), bin), crate::scenery::Verdict::Keep(crate::scenery::KeepWhy::NotPersistent)));
    }

    #[test]
    fn a_fast_stream_does_not_fuse_scenery_before_its_evidence_is_in() {
        // 100 stripe frames a second on a turntable of 3.4 degrees a second (0.057 degrees a frame):
        // the 600-frame cap releases frames long before the turn has shown 40 degrees. What is
        // beyond the markers and lacks the evidence is parked, not fused: the wall (hidden by the
        // panel most of the turn) is out also in the first third of the pass, the part is kept.
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let mut part: Vec<Vec3> = (0..20).map(|i| {
            let a = i as f32 * 0.37;
            AXIS + Vec3::new(a.cos() * (20. + (i % 5) as f32 * 5.), a.sin() * (20. + (i % 5) as f32 * 5.), 5. + (i % 7) as f32 * 4.)
        }).collect();
        part.extend(panel_points().into_iter().step_by(2));
        let wall_pts: Vec<Vec3> = wall_points().into_iter().step_by(2).collect();
        let frames = 6000u64;
        let (mut wall_early, mut wall_late, mut part_got, mut part_sent) = (0usize, 0usize, 0usize, 0usize);
        let mut sent_wall_early = 0usize;
        let mut take = |lines: Vec<HeldLines>| {
            for h in lines {
                for p in &h.cloud.points {
                    let o = h.pose.transform_point3(Vec3::from(p.position));
                    if (o - AXIS).truncate().length() > 100. {
                        if h.frame < frames / 3 { wall_early += 1 } else { wall_late += 1 }
                    } else {
                        part_got += 1;
                    }
                }
            }
        };
        for k in 0..frames {
            let phi = k as f32 * 0.001;
            let mut cloud = PointCloud::new();
            let turning: Vec<Vec3> = part.iter().map(|o| turned(*o, phi)).collect();
            for t in &turning {
                cloud.push(Point3D::new(t.to_array()));
            }
            part_sent += turning.len();
            for w in wall_pts.iter().filter(|w| !hidden_by(**w, &turning)) {
                cloud.push(Point3D::new(w.to_array()));
                if k < frames / 3 {
                    sent_wall_early += 1;
                }
            }
            filter.crop_lines_t(&mut cloud, &tracker, pose_at(phi), true, k);
            take(filter.take_ready_lines());
        }
        take(filter.drain_lines(usize::MAX).0);
        let counts = filter.scenery_counts().expect("counts");
        println!("fast stream: wall fused early {wall_early} of {sent_wall_early} sent, late {wall_late}, part {part_got} of {part_sent}; {counts:?}");
        assert!(sent_wall_early > 1000, "the scene shows the wall too little ({sent_wall_early})");
        assert!(wall_early * 20 < sent_wall_early, "{wall_early} of {sent_wall_early} early wall points were fused");
        assert_eq!(part_got, part_sent, "part points lost");
    }

    #[test]
    fn every_stripe_point_is_fused_or_counted_as_dropped() {
        // Nothing disappears silently, whatever was parked, released by a cap or drained at the end.
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let (part, wall, sent) = run_scene(&mut filter, &tracker, 200, true);
        let counts = filter.scenery_counts().expect("counts");
        let wall_sent = sent_wall_in_scene(200);
        assert_eq!(part + wall + counts.dropped_static as usize, sent + wall_sent, "{counts:?}");
        assert_eq!(filter.watch.as_ref().expect("watch").held(), (0, 0), "frames or parked points left");
    }

    /// The wall points `run_scene` sends over `frames` frames (those no turning point hides).
    fn sent_wall_in_scene(frames: usize) -> usize {
        let mut part: Vec<Vec3> = (0..40).map(|i| {
            let a = i as f32 * 0.37;
            AXIS + Vec3::new(a.cos() * (20. + (i % 5) as f32 * 5.), a.sin() * (20. + (i % 5) as f32 * 5.), 5. + (i % 7) as f32 * 4.)
        }).collect();
        part.extend(panel_points());
        let wall = wall_points();
        (0..frames).map(|k| {
            let turning: Vec<Vec3> = part.iter().map(|o| turned(*o, k as f32 * 0.035)).collect();
            wall.iter().filter(|w| !hidden_by(**w, &turning)).count()
        }).sum()
    }

    #[test]
    fn a_stationary_turntable_that_starts_to_turn_releases_a_bounded_number_of_frames_at_a_time() {
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let mut most = 0;
        for k in 0..600u64 {
            let phi = if k < 266 { 0.0 } else { (k - 266) as f32 * 0.0175 };
            let mut cloud = PointCloud::new();
            for x in [-30., 0., 30., 60.] {
                cloud.push(Point3D::new(turned(AXIS + Vec3::new(x, 10., 20.), phi).to_array()));
            }
            filter.crop_lines(&mut cloud, &tracker, pose_at(phi), true, k);
            most = most.max(filter.take_ready_lines().len());
        }
        assert!(most <= LIVE_RELEASE_FRAMES, "{most} frames released at once");
    }

    #[test]
    fn the_evidence_is_rebuilt_from_the_held_frames_when_a_map_is_full() {
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let (mut part, mut sent) = (0usize, 0usize);
        for k in 0..260u64 {
            let phi = k as f32 * 0.035;
            if k == 120 {
                // The evidence maps are full: the next frame resets them.
                let watch = filter.watch.as_mut().expect("a watch");
                watch.fill_cells_for_test(1_000_000);
            }
            let mut cloud = PointCloud::new();
            let turning: Vec<Vec3> = (0..40).map(|i| turned(AXIS + Vec3::new(((i % 8) as f32 - 4.) * 8., ((i / 8) as f32 - 2.) * 8., 10. + (i % 3) as f32 * 10.), phi)).collect();
            for t in &turning {
                cloud.push(Point3D::new(t.to_array()));
            }
            sent += turning.len();
            for w in wall_points().iter().step_by(4).filter(|w| !hidden_by(**w, &turning)) {
                cloud.push(Point3D::new(w.to_array()));
            }
            filter.crop_lines_t(&mut cloud, &tracker, pose_at(phi), true, k);
            for h in filter.take_ready_lines() {
                part += h.cloud.points.iter().filter(|p| (h.pose.transform_point3(Vec3::from(p.position)) - AXIS).truncate().length() < 100.).count();
            }
        }
        for h in filter.drain_lines(usize::MAX).0 {
            part += h.cloud.points.iter().filter(|p| (h.pose.transform_point3(Vec3::from(p.position)) - AXIS).truncate().length() < 100.).count();
        }
        let counts = filter.scenery_counts().expect("counts");
        assert_eq!(counts.evidence_resets, 1, "{counts:?}");
        assert_eq!(part, sent, "part points lost across the reset: {counts:?}");
        let watch = filter.watch.as_ref().expect("a watch");
        assert!(watch.rebuilt_state_for_test(), "the ring or the angle poses were not rebuilt");
    }

    #[test]
    fn a_large_map_is_not_rebuilt_every_frame_and_a_frame_stays_cheap() {
        // 600 000 voxels (a long pass): the ring index is kept up to date by `insert` and rebuilt
        // only when the axis estimate moved, at most every 25 frames; judging a frame (2000 points
        // over the part and a wall) stays within the budget of a 100 frames a second stream.
        let tracker = tracker_with_ring(60.);
        let mut filter = laser_filter(TurntableConfig::default());
        let part: Vec<Vec3> = (0..1400).map(|i| AXIS + Vec3::new((i as f32 * 0.31).cos(), (i as f32 * 0.31).sin(), 0.) * (10. + (i % 60) as f32) + Vec3::Z * (4. + (i % 37) as f32)).collect();
        let wall: Vec<Vec3> = (0..600).map(|i| AXIS + Vec3::new(-90. + 0.3 * i as f32, 170., 4. + (i % 53) as f32)).collect();
        let mut frame = |filter: &mut TurntableFilter, k: u64| {
            let phi = k as f32 * 0.025;
            let mut cloud = PointCloud::new();
            for o in &part {
                cloud.push(Point3D::new(turned(*o, phi).to_array()));
            }
            for w in &wall {
                cloud.push(Point3D::new(w.to_array()));
            }
            filter.crop_lines_t(&mut cloud, &tracker, pose_at(phi), true, k);
            filter.take_ready_lines();
        };
        for k in 0..80 {
            frame(&mut filter, k);
        }
        filter.watch.as_mut().expect("watch").fill_cells_for_test(600_000);
        let started = std::time::Instant::now();
        let rebuilt = filter.watch.as_mut().expect("watch").rebuild_ring_for_test();
        let rebuild_ms = started.elapsed().as_secs_f32() * 1000.;
        let ring_frame = filter.watch.as_ref().expect("watch").ring_frame_for_test();
        let started = std::time::Instant::now();
        let frames = 100;
        for k in 80..80 + frames {
            frame(&mut filter, k);
        }
        let ms = started.elapsed().as_secs_f32() * 1000. / frames as f32;
        let after = filter.watch.as_ref().expect("watch").ring_frame_for_test();
        println!("large map: a ring rebuild over 600 000 voxels {rebuild_ms:.0} ms (last one {rebuilt} frames before), {ms:.2} ms a frame of 2000 points, last rebuild at frame {ring_frame}, then {after}");
        if !cfg!(debug_assertions) {
            assert!(ms < 8., "{ms:.2} ms a frame with a large map");
            assert!(rebuild_ms < 500., "a rebuild took {rebuild_ms:.0} ms");
        }
        // The axis is steady by now: not one rebuild in 100 frames (it was one every 25 frames).
        assert_eq!(after, ring_frame, "the ring index was rebuilt although the axis stood still");
    }

    #[test]
    fn region_keeps_only_the_object() {
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default());
        for i in 0..2 {
            assert!(filter.process(&frame(i, 0.0)).is_none(), "still pooling");
        }
        let geometry = filter.process(&frame(2, 0.0)).expect("region found after three frames");
        let region = *filter.region().unwrap();

        // The plane is the disc top (world z = 15), seen from the sensor.
        let to_sensor = sensor_pose().inverse();
        let world_up = to_sensor.rotation * Vec3::Z;
        assert!(region.normal.dot(world_up) > 0.999, "normal {:?} vs up {world_up:?}", region.normal);
        let disc_top = to_sensor.transform_point3(Vec3::new(0.0, 0.0, DISC_TOP));
        assert!(region.height_of(disc_top).abs() < 1.0, "plane at the disc top: {}", region.height_of(disc_top));
        // The axis estimate is near the turntable centre, and the cylinder holds the object.
        let axis_error = (region.center - disc_top).length();
        assert!(axis_error < 25.0, "centre {axis_error:.1} mm off the axis");
        // The object reaches 49 mm from the axis: it must stay inside while turning.
        assert!(region.radius_mm > 49.0 + axis_error && region.radius_mm < 140.0, "radius {}", region.radius_mm);
        assert!(region.height_mm > 48.0 && region.height_mm < 90.0, "height {}", region.height_mm);

        // Only object points pass: everything left lies on a sphere.
        let full = render(0.0).to_point_cloud(150.0, 600.0).len();
        assert!(geometry.cloud.len() > 500 && geometry.cloud.len() < full / 3, "{} of {full}", geometry.cloud.len());
        let to_world = sensor_pose();
        for p in &geometry.cloud.points {
            let w = to_world.transform_point3(Vec3::from(p.position));
            let off_sphere = object().iter().map(|(c, r)| ((w - *c).length() - r).abs()).fold(f32::MAX, f32::min);
            assert!(off_sphere < 1.5, "point {w:?} is {off_sphere:.2} mm off the object");
        }
        assert!(geometry.depth.is_some(), "the depth image is passed on for visibility checks");
    }

    /// Relative rotation angle between two poses.
    fn angle_between(a: &Transform, b: &Transform) -> f32 {
        a.rotation.angle_between(b.rotation)
    }

    #[test]
    fn turntable_mode_tracks_the_object_not_the_background() {
        let mut pipeline = crate::PassPipeline {
            depth: Box::new(TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default())),
            pose: None,
            color: None,
            auto: None, exported_rgb_keyframes: 0,
            withhold_pose: false,
            pose_leads: false,
            timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, line_pose: None, frames_without_fixed: 0, placed_frame: None, deferred_keyframes: Vec::new(),
        };
        let mut tracker = Tracker::new();
        let mut first: Option<(usize, Transform)> = None;
        for i in 0..22usize {
            let Some(status) = pipeline.process(&frame(i as u64, i as f32 * STEP), &mut tracker) else { continue };
            assert_ne!(status.state, TrackingState::Lost, "frame {i}");
            let (i0, p0) = *first.get_or_insert((i, status.current_pose));
            let truth = (i - i0) as f32 * STEP;
            let got = angle_between(&status.current_pose, &p0);
            assert!((got - truth).abs() < 0.6f32.to_radians(), "frame {i}: turned {:.2} deg, truth {:.2} deg", got.to_degrees(), truth.to_degrees());
        }
        let (i0, p0) = first.expect("tracking started");
        assert_eq!(i0, 2, "starts once the region is known");
        // The sensor orbits the object about the turntable axis (world up, in sensor coordinates).
        let step = (tracker.current_pose.rotation * p0.rotation.inverse()).normalize();
        let (axis, _) = step.to_axis_angle();
        let up = sensor_pose().inverse().rotation * Vec3::Z;
        assert!(axis.dot(up).abs() > 0.98, "rotation axis {axis:?} vs turntable axis {up:?}");
    }

    #[test]
    fn without_turntable_mode_the_background_wins() {
        let mut pipeline = crate::PassPipeline { depth: Box::new(OnDeviceDepth::new(150.0, 600.0)), pose: None, color: None, auto: None, exported_rgb_keyframes: 0, withhold_pose: false, pose_leads: false, timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, line_pose: None, frames_without_fixed: 0, placed_frame: None, deferred_keyframes: Vec::new() };
        let mut tracker = Tracker::new();
        let mut poses = Vec::new();
        for i in 0..12usize {
            if let Some(status) = pipeline.process(&frame(i as u64, i as f32 * STEP), &mut tracker) {
                poses.push(status.current_pose);
            }
        }
        // The documented failure: the static scene holds the pose still while the object turns.
        let turned = angle_between(poses.last().unwrap(), &poses[0]);
        assert!(turned < 11.0 * STEP / 4.0, "turned {:.1} deg", turned.to_degrees());
    }
}
