//! Turntable capture (docs/architecture/scan-sessions.md section 7).
//!
//! With the scanner fixed and the object turning, the static table and background dominate
//! geometric tracking, which then reports "no motion" and smears the object. [`TurntableFilter`]
//! wraps any [`DepthSource`]: from the first frames it fits the table / turntable plane and finds
//! the object standing on it, then passes on only the points inside a cylinder above the plane
//! (the object and anything turning with it). The depth image is passed on unchanged: it is still
//! a valid free-space measurement for the tracker's visibility check and carving.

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
    /// Cylinder radius around the turntable axis; `None`: estimated from the object.
    pub radius_mm: Option<f32>,
    /// Cylinder height above the plane; `None`: estimated from the object.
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

/// Depth source wrapper for turntable capture (see the module docs).
pub struct TurntableFilter {
    inner: Box<dyn DepthSource>,
    config: TurntableConfig,
    region: Option<TurntableRegion>,
    // Keep the region used for marker classification stable when correcting the fusion crop.
    defer_lines: bool,
    line_region: Option<TurntableRegion>,
    platter: Vec<Vec3>,
    // Initial cylinder frame <- marker world. A seeded pass need not start at identity.
    line_anchor: Option<scancraft_core::Transform>,
    // Last fixed crop <- table. During a marker gap keep the platter angle
    // and still compensate sensor motion measured from the table stickers.
    crop_from_table: Option<scancraft_core::Transform>,
    pool: Vec<Vec3>,
    pooled_frames: usize,
    /// Held scanner: sensor_then <- sensor_now since the region was found
    /// ([`DepthSource::set_sensor_motion`]); `None`: not measured (no table markers).
    motion: Option<scancraft_core::Transform>,
    /// The capture volume in the tracker (object) frame, anchored when the region was found:
    /// points are tested there with this frame's predicted pose, so the volume stays on the
    /// turntable when the scanner moves without table markers. `None` if the region was found
    /// while the tracker was locating (its poses were not in the object frame then): the
    /// sensor-motion crop above is the fallback, as before.
    object_region: Option<TurntableRegion>,
    /// This frame's predicted pose (world <- sensor) from the tracker
    /// ([`DepthSource::set_predicted_pose`]); `None` while locating or before it is given.
    /// While the tracker is lost this is dead-reckoned (see `last_step`), because the
    /// tracker's own prediction freezes at the last accepted pose.
    predicted_pose: Option<scancraft_core::Transform>,
    /// Frames the tracker has been lost for, fed before every frame
    /// ([`DepthSource::set_tracker_lost`]): the crop widens with it and is dropped entirely
    /// past [`LOST_SKIP_FRAMES`], so re-location keeps seeing the object.
    lost_frames: usize,
    /// The tracker's last tracking step (predicted <- previous predicted), kept for dead
    /// reckoning while lost.
    last_step: Option<scancraft_core::Transform>,
    /// The last predicted pose given while tracking (the step's other end).
    prev_predicted: Option<scancraft_core::Transform>,
    /// Whether `last_step` may no longer be refreshed from `prev_predicted` (a lost spell
    /// intervened): the step across the spell is several frames of motion, not one step.
    step_stale: bool,
    /// Region found while no predicted pose was trusted (locating): anchor it in the
    /// tracker frame at the first predicted pose after the lock (the sensor-then frame the
    /// region stands in is then the pose at the lock, as the sensor-motion fallback already
    /// assumes the scanner stood still between finding and locking).
    pending_anchor: bool,
}

impl TurntableFilter {
    pub fn new(inner: Box<dyn DepthSource>, config: TurntableConfig) -> Self {
        Self { inner, config, region: None, defer_lines: false, line_region: None, platter: Vec::new(), line_anchor: None, crop_from_table: None, pool: Vec::new(), pooled_frames: 0, motion: None, object_region: None, predicted_pose: None, lost_frames: 0, last_step: None, prev_predicted: None, step_stale: true, pending_anchor: false }
    }

    pub fn defer_lines(&mut self) {
        self.defer_lines = true;
    }

    fn line_volume(&self, initial: TurntableRegion, fixed: bool) -> TurntableRegion {
        // Fixed frames: whenever a table correction exists, its base (the table
        // stickers' plane) wins. Markers on the estimated plane must not veto it:
        // they may sit on a broad horizontal face of the part that the stripes took
        // for the support, and keeping that base would cut the part body below the
        // face for the whole pass. On a real raised platter the lower base only
        // admits the rotationally symmetric housing.
        // Unplaced frames feed ICP (`lib.rs`: "ICP may recover a weak pose from the
        // part, never from the uncropped scene"), so they keep the old veto: there
        // the confirmed estimated plane wins and the lowered base (and a tilted
        // correction's max radius/height) stays out, else static points above the
        // rim can win ICP with "no turn" on a symmetric pedestal/housing.
        let on_top = self.platter.iter().filter(|p| initial.height_of(**p).abs() <= 1.).count();
        let confirmed = on_top >= 3 && on_top * 2 >= self.platter.len();
        let correction = if fixed { self.line_region } else { self.line_region.filter(|_| !confirmed) };
        let mut region = correction.unwrap_or(initial);
        // Map positions live in the object frame. Anchor them once in the
        // cylinder frame even when the first successful relocalisation was late.
        // Re-centre only on evidence that surrounds the centre: the circle fit of a
        // rim, or a centroid whose markers cover at least 240 degrees around it
        // (4 evenly spaced markers give ~270 degrees; jitter must not dip a
        // legitimate surround set just under the bar). A one-sided set would
        // shift the crop towards the scanner and cut the far side.
        if let Some(rim) = self.rim_limit(region) {
            region.center = rim.center - region.normal * region.height_of(rim.center);
        } else if let Some(mean) = self.platter_center(region) {
            let candidate = mean - region.normal * region.height_of(mean);
            if angular_coverage_deg(&self.platter, candidate, region.normal, region.radius_mm + self.config.auto_margin_mm) >= 240. - 0.01 {
                region.center = candidate;
            }
        }
        // A handful of stripes only samples the near side. Allow the same margin
        // on the unseen side, and do not infer a ceiling from a partial sweep.
        if self.config.radius_mm.is_none() {
            region.radius_mm = (region.radius_mm + self.config.auto_margin_mm).min(self.config.max_radius_mm);
        }
        // Fixed frames always get the raised ceiling (unless the user set a height):
        // the estimated height comes from a few frames of sparse stripes and misses
        // tall thin features. Non-fixed frames keep the estimated height (plus the
        // gap when the base was lowered, already in the correction).
        if fixed && self.config.height_mm.is_none() {
            region.height_mm = region.height_mm.max(self.config.max_radius_mm);
        }
        region
    }

    fn platter_center(&self, region: TurntableRegion) -> Option<Vec3> {
        let count = self.platter.len();
        if count < 3 {
            return None;
        }
        let mean = self.platter.iter().copied().sum::<Vec3>() / count as f32;
        // A seed can include a remote group from the background. Restrict
        // the centre vote, never the map, when a strict majority is separated
        // from the rest by more than a complete crop diameter in the plane.
        let diameter = 2. * (region.radius_mm + self.config.auto_margin_mm);
        let flat = |d: Vec3| d - region.normal * d.dot(region.normal);
        if self.platter.iter().all(|p| flat(*p - mean).length() <= diameter) {
            return Some(mean);
        }
        let mut sum = Vec3::ZERO;
        let mut votes = 0;
        for &p in &self.platter {
            if self.platter.iter().filter(|q| flat(**q - p).length() <= diameter).count() > count / 2 {
                sum += p;
                votes += 1;
            }
        }
        Some(if votes >= 3 && votes > count / 2 { sum / votes as f32 } else { mean })
    }

    /// A tilted stripe fit tells us nothing about radius. When turning stickers
    /// form a rim, reject scenery beyond that rim independently of the depth
    /// cylinder. A partial arc biases the centroid, so fit its circle in-plane.
    fn rim_limit(&self, region: TurntableRegion) -> Option<TurntableRegion> {
        if self.config.radius_mm.is_some() || self.platter.len() < 6 {
            return None;
        }
        let n = region.normal;
        let u = n.any_orthonormal_vector();
        let v = n.cross(u);
        let h = region.height_of(self.platter[0]);
        let mut lhs = glam::Mat3::ZERO;
        let mut rhs = Vec3::ZERO;
        for &p in &self.platter {
            if (region.height_of(p) - h).abs() > 2. {
                return None;
            }
            let d = p - region.center;
            let row = Vec3::new(d.dot(u), d.dot(v), 1.);
            lhs += glam::Mat3::from_cols(row * row.x, row * row.y, row);
            rhs += row * row.truncate().length_squared();
        }
        if lhs.determinant().abs() < 1e-5 {
            return None;
        }
        let fit = lhs.inverse() * rhs;
        let center = region.center + (u * fit.x + v * fit.y) * 0.5;
        let radius = (fit.z + fit.truncate().length_squared() * 0.25).sqrt();
        // Reject narrow arcs and layouts inconsistent with a rim.
        if !radius.is_finite() || center.distance(region.center) > 0.8 * radius
            || self.platter.iter().any(|p| ((p - center - n * h).length() - radius).abs() > 0.17 * radius) {
            return None;
        }
        Some(TurntableRegion { center, radius_mm: radius + 30., ..region })
    }

    /// Is the fitted sticker ring credibly the platter top, so a rim limit may cut
    /// below it at all? Only with a table correction in hand, and only when the ring
    /// sits at (within 5 mm of) the height the correction lowered from — the
    /// estimated support plane above the corrected base. A ring of stickers on a
    /// part face well above that support (or with no correction at all) is not a
    /// rim: cutting everything at/below it beyond ring+30 mm would remove the part
    /// body under the face for the whole pass. Without a trusted rim the fixed
    /// crop falls back to the region radius alone (keep-more policy).
    fn rim_is_platter_top(&self, region: TurntableRegion) -> bool {
        let (Some(first), Some(initial)) = (self.platter.first(), self.region) else { return false };
        if self.line_region.is_none() {
            return false;
        }
        let gap = region.height_of(initial.center).max(0.);
        let ring_h = region.height_of(*first);
        (-5. ..= gap + 5.).contains(&ring_h)
    }

    fn cropped(&self, cloud: &PointCloud, region: TurntableRegion, to_crop: scancraft_core::Transform, fixed: bool) -> PointCloud {
        let rim = self.rim_limit(region);
        // Fixed frames: the rim limit only cuts where the static housing and table
        // lie — at or below a trusted platter top + 5 mm (see `rim_is_platter_top`).
        // Above that the region radius alone applies, so a part longer than the
        // platter keeps its ends in every frame.
        // Unplaced frames feed ICP, so they keep the full rim at every height (the
        // pre-R1 behaviour): static points above the rim must not reach ICP.
        let rim_top = rim.and_then(|_| self.platter.first().map(|p| region.height_of(*p) + 5.));
        let rim_trusted = fixed && self.rim_is_platter_top(region);
        PointCloud::from_points(cloud.points.iter().copied().filter(|p| {
            let q = to_crop.transform_point3(Vec3::from(p.position));
            if !region.contains(q) {
                return false;
            }
            match rim {
                Some(r) if !fixed => r.contains(q),
                Some(r) if rim_trusted => region.height_of(q) > rim_top.unwrap_or(f32::MAX) || r.contains(q),
                _ => true,
            }
        }).collect())
    }

    /// Uses a known capture volume instead of estimating one (e.g. adjusted by the user).
    pub fn with_region(mut self, region: TurntableRegion) -> Self {
        self.region = Some(region);
        // No tracker pose is known for a preset region: it stands in the sensor frame it was
        // given in, which callers that crop with a pose of their own keep using.
        self.object_region = None;
        self.pending_anchor = false;
        self
    }

    /// The capture volume, once estimated.
    pub fn region(&self) -> Option<&TurntableRegion> {
        self.region.as_ref()
    }

    /// Past this many lost frames no crop at all is trusted (see `lost_frames`).
    const LOST_SKIP_FRAMES: usize = 30;

    /// The object-frame volume, widened while the tracker is lost: the predicted pose (even
    /// dead-reckoned) drifts from the truth the longer the loss lasts.
    fn effective_object_region(&self) -> Option<TurntableRegion> {
        self.object_region.map(|r| self.widened(r))
    }

    fn widened(&self, mut region: TurntableRegion) -> TurntableRegion {
        if self.lost_frames > 0 {
            let w = (self.lost_frames as f32 * 10.0).min(150.0);
            region.radius_mm += w;
            region.height_mm += w;
        }
        region
    }

    fn crop_skipped(&self) -> bool {
        self.lost_frames >= Self::LOST_SKIP_FRAMES
    }

    /// The capture volume in the current sensor frame's terms: `contains` for a point of this
    /// frame (the region moved by the sensor's motion since it was found). Past
    /// [`LOST_SKIP_FRAMES`](Self::LOST_SKIP_FRAMES) lost frames nothing is cropped.
    fn keeps(&self, region: &TurntableRegion, p: Vec3) -> bool {
        if self.crop_skipped() {
            return true;
        }
        // Measured table-marker motion first: it is this pass's own measurement of a held
        // scanner (the sensor-motion crop marker passes always had), not a one-frame
        // constant-velocity guess, and it is in the sensor frame these points are in — the
        // object-frame test below would misplace a depth image of a different frame (deferred
        // placement) or a marker-gap frame. The object frame is for the passes with no such
        // measurement (Feature, Color tracking).
        if let Some(m) = &self.motion {
            return self.widened(*region).contains(m.transform_point3(p));
        }
        // Object frame: the volume is fixed in the tracker frame, this frame's points reach
        // it through the predicted pose (the guess registration starts from, dead-reckoned
        // while lost). The volume is generous (radius/height margins), and the turntable axis
        // does not move in the object frame, so a one-step prediction error costs a few mm
        // of margin, not the part. Never for deferred line crops (`defer_lines`): those are
        // cut by `crop_lines` at the marker pose of their own frame.
        if !self.defer_lines {
            if let (Some(obj), Some(pred)) = (self.effective_object_region(), self.predicted_pose) {
                return obj.contains(pred.transform_point3(p));
            }
        }
        self.widened(*region).contains(p)
    }

    /// The volume in the object frame plus this frame's predicted pose, for pose estimators
    /// that must keep their features on the object (colour, dots).
    fn object_volume(&self) -> Option<(TurntableRegion, scancraft_core::Transform)> {
        // Not while the crop is skipped (lost too long: re-location needs the whole scene),
        // and not for pose-led (laser) sources: their points are cut at their own frame's
        // marker pose (`crop_lines`), and a colour estimator of such a pass (Cross Lines +
        // Color) gets its volume in the dot pair's frame through `DotsPose` instead.
        if self.crop_skipped() || self.defer_lines || self.inner.pose_led() {
            return None;
        }
        Some((self.effective_object_region()?, self.predicted_pose?))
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

    fn set_tracker_lost(&mut self, lost_frames: usize) {
        self.lost_frames = lost_frames;
        if lost_frames > 0 {
            self.step_stale = true;
        }
    }

    fn set_predicted_pose(&mut self, pose: Option<scancraft_core::Transform>) {
        let Some(pose) = pose else {
            // Locating (or a fresh tracker): a pose anchored in the previous tracker frame
            // must not be applied in another one. Re-anchor after the lock instead.
            self.predicted_pose = None;
            self.object_region = None;
            self.pending_anchor = self.region.is_some();
            return;
        };
        if self.lost_frames == 0 {
            if !self.step_stale {
                if let Some(prev) = self.prev_predicted {
                    self.last_step = Some(crate::compose(&pose, &prev.inverse()));
                }
            }
            self.step_stale = false;
            self.prev_predicted = Some(pose);
            self.predicted_pose = Some(pose);
            if self.pending_anchor {
                if let Some(r) = self.region {
                    self.object_region = Some(region_in_frame(r, &pose));
                }
                self.pending_anchor = false;
            }
        } else {
            // Lost: the tracker's prediction is frozen at the last accepted pose. Dead-reckon
            // with the last tracking step so the volume stays on the (turning, scanned-by-a-
            // moving-scanner) object instead of the place the scanner has since left; the
            // widening in `effective_object_region` covers the drift.
            let base = self.predicted_pose.unwrap_or(pose);
            self.predicted_pose = Some(match self.last_step {
                Some(step) => crate::compose(&step, &base),
                None => pose,
            });
        }
    }

    fn turntable_object_volume(&self) -> Option<(TurntableRegion, scancraft_core::Transform)> {
        self.object_volume()
    }

    fn needs_line_crop(&self) -> bool { self.defer_lines }

    fn crop_unplaced_lines(&self, cloud: &PointCloud) -> PointCloud {
        let Some(region) = self.region else { return PointCloud::new() };
        if !self.defer_lines {
            return PointCloud::from_points(cloud.points.iter().copied()
                .filter(|p| self.keeps(&region, Vec3::from(p.position))).collect());
        }
        let region = self.line_volume(region, false);
        let to_crop = crate::compose(&self.crop_from_table.unwrap_or_default(), &self.motion.unwrap_or_default());
        self.cropped(cloud, region, to_crop, false)
    }

    fn observe_line_support(&mut self, markers: &scancraft_markers::MarkerTracker) {
        if self.line_region.is_none() && self.motion.is_some() {
            if let Some(initial) = self.region {
                self.line_region = table_correction(initial, &markers.scene_markers(), &self.config);
            }
        }
    }

    fn crop_lines(&mut self, cloud: &mut PointCloud, markers: &scancraft_markers::MarkerTracker, pose: scancraft_core::Transform) {
        if !self.defer_lines {
            return;
        }
        let Some(initial) = self.region else { return };
        // The object can move relative to the table even when the scanner is still.
        // Use the current fixed marker pose, including when table markers go out of view.
        let anchor = *self.line_anchor.get_or_insert_with(|| crate::compose(&self.motion.unwrap_or_default(), &pose.inverse()));
        let map = markers.map();
        let map = map.lock().unwrap();
        self.platter.clear();
        self.platter.extend(map.markers.iter().map(|p| anchor.transform_point3(p.pos())));
        drop(map);
        let region = self.line_volume(initial, true);
        let to_crop = crate::compose(&anchor, &pose);
        self.crop_from_table = Some(crate::compose(&to_crop, &self.motion.unwrap_or_default().inverse()));
        *cloud = self.cropped(cloud, region, to_crop, true);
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
                Some(r) => {
                    log::info!(
                        "turntable: plane normal {:.2?}, centre {:.1?}, radius {:.0} mm, height {:.0} mm",
                        r.normal,
                        r.center,
                        r.radius_mm,
                        r.height_mm
                    );
                    // Anchor the volume in the object (tracker) frame once, with the pose
                    // predicted for the frame that found it. A fresh tracker stands at
                    // identity here, so it is the pooled sensor frame; while locating no
                    // pose is trusted (`predicted_pose: None`), there is no anchor yet and
                    // `keeps` falls back to the sensor-motion crop until the lock, when
                    // `set_predicted_pose` anchors it (`pending_anchor`).
                    if self.lost_frames == 0 {
                        self.object_region = self.predicted_pose.map(|p| region_in_frame(*r, &p));
                        self.pending_anchor = self.object_region.is_none();
                    } else {
                        self.pending_anchor = true;
                    }
                }
                None => {
                    log::warn!("turntable: no table plane with an object on it found yet");
                    return None;
                }
            }
        }
        if self.defer_lines || self.crop_skipped() {
            // Deferred lines are cut at their own marker pose; a long-lost tracker gets the
            // whole frame back so re-location can find the object again (nothing is fused
            // from a lost frame, and an unconfirmed re-location fuses nothing either). The
            // lost crop up to that point is widened and dead-reckoned (`keeps`).
            return Some(geometry);
        }
        let cloud = self.crop_unplaced_lines(&geometry.cloud);
        // The depth image feeds the tracker's visibility check and colour features: cut it to
        // the same volume, so neither sees the static desk/wall as free space or features.
        let was_cropped = geometry.depth_cropped;
        let (depth, depth_cropped) = match geometry.depth {
            Some(d) => match self.object_volume() {
                Some((region, pred)) => (Some(mask_depth_to_volume(&d, &region, &pred)), true),
                None => (Some(d), was_cropped),
            },
            None => (None, false),
        };
        Some(FrameGeometry { cloud, depth, depth_cropped })
    }
}

/// Angular coverage (degrees, 0..=360) of `points` around `center` in the plane with this
/// normal: 360 minus the largest empty sector. Points farther than `within_mm` from the centre
/// (a remote group excluded from the centroid) and points essentially on it do not vote.
fn angular_coverage_deg(points: &[Vec3], center: Vec3, normal: Vec3, within_mm: f32) -> f32 {
    let u = normal.any_orthonormal_vector();
    let v = normal.cross(u);
    let mut angles: Vec<f32> = points.iter()
        .map(|p| {
            let d = *p - center;
            let d = d - normal * d.dot(normal);
            (d.length(), v.dot(d).atan2(u.dot(d)))
        })
        .filter(|(len, _)| *len > 1. && *len <= within_mm)
        .map(|(_, a)| a)
        .collect();
    if angles.len() < 3 {
        return 0.;
    }
    angles.sort_by(f32::total_cmp);
    let mut max_gap: f32 = 0.;
    for w in angles.windows(2) {
        max_gap = max_gap.max(w[1] - w[0]);
    }
    max_gap = max_gap.max(angles[0] + std::f32::consts::TAU - angles[angles.len() - 1]);
    360. - max_gap.to_degrees()
}

/// The capture volume with its plane/axis moved by `pose` (world <- sensor): plane
/// `n.p = off` becomes `(R n).p = off + (R n).t`, the centre moves rigidly. Radius and
/// height are unchanged.
pub fn region_in_frame(region: TurntableRegion, pose: &scancraft_core::Transform) -> TurntableRegion {
    let normal = (pose.rotation * region.normal).normalize();
    TurntableRegion {
        normal,
        offset: region.offset + normal.dot(pose.translation),
        center: pose.transform_point3(region.center),
        radius_mm: region.radius_mm,
        height_mm: region.height_mm,
        plane_margin_mm: region.plane_margin_mm,
    }
}

/// A copy of `depth` with every pixel outside `region` zeroed: the pixel's sensor-frame point
/// (from its intrinsics) is taken to the object frame with `pose` and tested against the
/// volume. A depth without intrinsics passes through unchanged (there is nothing to test
/// pixels with) — harmless: every consumer of the masked depth needs intrinsics to use it
/// (the tracker's visibility check and carving pair depth with them, the colour tracker
/// needs them for feature depths), so such a depth is no measurement either way. Used for
/// the tracker's visibility check and for colour features, so neither follows the static
/// background on a turntable.
pub fn mask_depth_to_volume(depth: &scancraft_core::DepthMap, region: &TurntableRegion, pose: &scancraft_core::Transform) -> scancraft_core::DepthMap {
    let Some(k) = depth.intrinsics else { return depth.clone() };
    let (w, h) = (depth.width as usize, depth.height as usize);
    let mut out = depth.clone();
    for v in 0..h {
        for u in 0..w {
            let i = v * w + u;
            let raw = depth.data[i];
            if raw == 0 {
                continue;
            }
            let z = raw as f32 * depth.scale_mm;
            let p = Vec3::new((u as f32 - k.cx) * z / k.fx, z, -(v as f32 - k.cy) * z / k.fy);
            if !region.contains(pose.transform_point3(p)) {
                out.data[i] = 0;
            }
        }
    }
    out
}

fn median(values: &mut [f32]) -> f32 {
    if values.is_empty() {
        return f32::MAX;
    }
    let mid = values.len() / 2;
    *values.select_nth_unstable_by(mid, f32::total_cmp).1
}

/// Centre of the turntable disc's rim in plane coordinates: RANSAC over triples of rim-layer
/// points (the disc top itself is a filled annulus, only its rim lies on the circle), then an
/// algebraic refit on the inliers. Accepted only with enough rim points spanning most of the
/// circle, within 60 mm of the object's centroid — a filled plane (no disc found) must not
/// produce a spurious circle.
fn disc_circle_center(layer: &[Vec2], near: Vec2) -> Option<Vec2> {
    if layer.len() < 400 {
        return None;
    }
    // The disc top is a filled disk: only its outermost points per direction lie on the rim
    // circle. Take those (from the object centroid, itself within ~25 mm of the axis), then
    // RANSAC a circle over them — directions where an object occludes the rim give outliers.
    let mut rim: Vec<Vec2> = Vec::new();
    let mut farthest: [Option<(f32, Vec2)>; 72] = [None; 72];
    for &q in layer {
        let d = q - near;
        let a = d.y.atan2(d.x).to_degrees().rem_euclid(360.0);
        let bin = &mut farthest[(a / 5.0) as usize % 72];
        let dist = d.length();
        if bin.is_none_or(|(b, _)| dist > b) {
            *bin = Some((dist, q));
        }
    }
    rim.extend(farthest.iter().flatten().map(|(_, q)| *q));
    if rim.len() < 40 {
        return None;
    }
    let mut state = 0x2545_f491_4f6c_dd1du64;
    let mut rnd = |n: usize| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state % n as u64) as usize
    };
    let circle = |a: Vec2, b: Vec2, c: Vec2| -> Option<(Vec2, f32)> {
        let d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
        if d.abs() < 1e-6 {
            return None;
        }
        let (a2, b2, c2) = (a.length_squared(), b.length_squared(), c.length_squared());
        let centre = Vec2::new(
            (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d,
            (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d,
        );
        Some((centre, centre.distance(a)))
    };
    let mut best: Option<(Vec2, Vec<Vec2>)> = None;
    for _ in 0..400 {
        let Some((centre, radius)) = circle(rim[rnd(rim.len())], rim[rnd(rim.len())], rim[rnd(rim.len())]) else { continue };
        if !(40.0..=400.0).contains(&radius) || centre.distance(near) > 60.0 {
            continue;
        }
        let inliers: Vec<Vec2> = rim.iter().copied().filter(|q| (q.distance(centre) - radius).abs() <= 2.5).collect();
        if best.as_ref().is_none_or(|(_, b)| inliers.len() > b.len()) {
            best = Some((centre, inliers));
        }
    }
    let (mut centre, inliers) = best?;
    if inliers.len() < 36 {
        return None;
    }
    // Angular coverage of the rim inliers around the centre (a short arc cannot fix a centre).
    let mut bins = [false; 72];
    for q in &inliers {
        let a = (*q - centre).y.atan2((*q - centre).x).to_degrees().rem_euclid(360.0);
        bins[(a / 5.0) as usize % 72] = true;
    }
    if bins.iter().filter(|b| **b).count() < 36 {
        return None;
    }
    // Geometric refit of the centre on the inliers (radius is their mean distance).
    for _ in 0..10 {
        let radius = inliers.iter().map(|q| q.distance(centre)).sum::<f32>() / inliers.len() as f32;
        let (mut gx, mut gy) = (0f64, 0f64);
        let (mut h00, mut h01, mut h11) = (0f64, 0f64, 0f64);
        for q in &inliers {
            let (dx, dy) = ((q.x - centre.x) as f64, (q.y - centre.y) as f64);
            let r = (dx * dx + dy * dy).sqrt().max(1e-6);
            let res = r - radius as f64;
            let (jx, jy) = (-dx / r, -dy / r);
            h00 += jx * jx;
            h01 += jx * jy;
            h11 += jy * jy;
            gx += jx * res;
            gy += jy * res;
        }
        let det = h00 * h11 - h01 * h01;
        if det.abs() < 1e-12 {
            break;
        }
        centre.x += ((-h11 * gx + h01 * gy) / det) as f32;
        centre.y += ((h01 * gx - h00 * gy) / det) as f32;
    }
    if centre.distance(near) > 60.0 {
        return None;
    }
    let radius = inliers.iter().map(|q| q.distance(centre)).sum::<f32>() / inliers.len() as f32;
    let rms = (inliers.iter().map(|q| (q.distance(centre) - radius).powi(2)).sum::<f32>() / inliers.len() as f32).sqrt();
    (rms <= 2.0).then_some(centre)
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
    // `<= median`, not `<`: when the disc top dominates the cluster (a single small object
    // on a large disc) its layer sits exactly at the median height, and the strict
    // inequality missed it — the plane stayed on the table below the disc, the cylinder
    // grew to the disc's extent and fused the disc top and a band of wall (simulator
    // single-vase scene: radius 199 mm instead of ~90). The guards below (peak share,
    // layer share, enough standing above) still require a dominant thin layer.
    for h in heights.iter().filter(|h| **h <= median) {
        *bins.entry(h.floor() as i32).or_default() += 1;
    }
    let mut raised_to_disc = false;
    if let Some((&bin, &peak)) = bins.iter().max_by_key(|(b, c)| (**c, -**b)) {
        let centre = bin as f32 + 0.5;
        let layer: Vec<f32> = heights.iter().copied().filter(|h| (h - centre).abs() <= 1.5).collect();
        let top = layer.iter().sum::<f32>() / layer.len() as f32;
        let standing = heights.iter().filter(|h| **h > top + margin).count();
        let n = heights.len();
        // Standing share 25%, not 30%: a single small object on a large disc stands at
        // ~28% of the cluster (simulator single-vase scene) and was refused, leaving the
        // plane on the table under the disc.
        if peak * 10 >= n && layer.len() * 4 >= n && standing * 4 >= n {
            offset += top;
            raised_to_disc = true;
            object = object.into_iter().map(|(p, h)| (p, h - top)).filter(|(_, h)| *h > margin).collect();
        }
    }

    // 4. Cylinder around the object. Its axis is the turntable's: when the disc itself was
    //    found (step 3), fit its rim circle and centre the cylinder there — the object
    //    centroid can sit 10-25 mm off the axis, and an off-axis cylinder, cropped in the
    //    object frame as the part turns, sweeps a band of static background (the wall
    //    behind it) into the volume once per turn. On the true axis the object-frame crop
    //    keeps exactly the points the sensor-frame crop kept (height and radius from the
    //    axis are rotation invariants), and still follows the object when the scanner moves.
    let centroid_2d = object.iter().map(|(p, _)| flat(*p)).sum::<Vec2>() / object.len() as f32;
    let mut centred_on_disc = false;
    let centre_2d = if raised_to_disc {
        let rim: Vec<Vec2> = points
            .iter()
            .map(|p| (*p, normal.dot(*p) - offset))
            .filter(|(_, h)| h.abs() <= 2.0)
            .map(|(p, _)| flat(p))
            .collect();
        match disc_circle_center(&rim, centroid_2d) {
            Some(c) => {
                centred_on_disc = true;
                c
            }
            None => centroid_2d,
        }
    } else {
        centroid_2d
    };
    let mut radii: Vec<f32> = object.iter().map(|(p, _)| (flat(*p) - centre_2d).length()).collect();
    radii.sort_by(f32::total_cmp);
    let extent = radii[(radii.len() * 98 / 100).min(radii.len() - 1)];
    let mut tops: Vec<f32> = object.iter().map(|(_, h)| *h).collect();
    tops.sort_by(f32::total_cmp);
    let top = tops[(tops.len() * 98 / 100).min(tops.len() - 1)];
    // On the disc's true axis the object's radial extent is rotation-invariant, so a tight
    // factor suffices — and it matters: the generous factor's cylinder (extent 115 mm →
    // 198 mm radius in the simulator scene) sweeps the static wall behind the turntable
    // into the crop, whose points then anchor ICP to the static scene and lag the turn
    // until tracking diverges at fast sway (measured: 30°/45-frame sway lost at frame 63
    // with radius 172 mm, tracked throughout at ~123 mm, the wall at 160 mm excluded).
    // Around an unfitted centroid the generous factor still covers the centre offset and
    // the unseen side.
    let radius = config.radius_mm.unwrap_or_else(|| {
        if centred_on_disc {
            (extent * 1.15 + 10.0).min(config.max_radius_mm)
        } else {
            (extent * config.radius_factor + config.auto_margin_mm).min(config.max_radius_mm)
        }
    });
    let height = config.height_mm.unwrap_or(top + config.auto_margin_mm);
    let center = u_axis * centre_2d.x + v_axis * centre_2d.y + normal * offset;
    Some(TurntableRegion { normal, offset, center, radius_mm: radius, height_mm: height, plane_margin_mm: margin })
}

// Sparse laser stripes can fit a face of the part instead of the support. A consensus
// of static table stickers gives a lower bound even when the platter itself is invisible.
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
    // A broad face can be almost parallel to the table. Accept a lower
    // support only with a majority of at least six stickers, no competing
    // layer below it and a substantial gap to the depth cylinder's base.
    let lower = fit.inliers >= 6 && plane.normal.dot(r.center) + plane.d > 10.
        && scene.iter().all(|p| plane.normal.dot(*p) + plane.d >= -2.);
    let tilted = fit.inliers * 3 >= scene.len() * 2 && plane.normal.dot(r.normal) <= 30f32.to_radians().cos();
    if plane.normal.z < cfg.min_up || !(lower || tilted) {
        return None;
    }
    // A row of stickers constrains a line, not a plane. Require inliers
    // spanning at least 10 mm transverse to a long chord of the layout.
    let inliers: Vec<_> = scene.iter().copied().filter(|p| (plane.normal.dot(*p) + plane.d).abs() <= 1.).collect();
    let origin = *inliers.first()?;
    let chord = inliers.iter().map(|p| *p - origin).max_by(|a,b| a.length_squared().total_cmp(&b.length_squared()))?.normalize_or_zero();
    if !inliers.iter().any(|p| chord.cross(*p - origin).length() >= 10.) {
        return None;
    }
    let gap = plane.normal.dot(r.center) + plane.d;
    let inclination = plane.normal.angle_between(r.normal);
    r.normal = plane.normal;
    r.offset = -plane.d;
    r.center -= r.normal * r.height_of(r.center);
    if tilted {
        // Extents measured relative to a rejected wall have no meaning in this frame.
        r.radius_mm = cfg.radius_mm.unwrap_or(cfg.max_radius_mm);
        r.height_mm = cfg.height_mm.unwrap_or(cfg.max_radius_mm);
    } else {
        // A moderately inclined face with only a bare majority of table
        // stickers does not justify the full wall fallback. Preserve the
        // horizontal projection of the estimated cylinder instead. Its top
        // projects sideways by height * sin(angle) at every inclination —
        // at 15 degrees with an 80 mm height that is already ~21 mm — so
        // widen at all angles, not only above 15 degrees. Explicit radii
        // keep their original footprint.
        let old_height = r.height_mm;
        let old_radius = r.radius_mm;
        if cfg.radius_mm.is_none() {
            let extent = old_height * inclination.sin() + old_radius * inclination.cos();
            r.radius_mm = old_radius.max(extent).min(cfg.max_radius_mm);
        }
        // The ceiling must reach the uphill side of the old cylinder, which stands
        // h*cos(t) + r_old*sin(t) above the new base beside the gap — not just gap + h.
        r.height_mm = gap + old_height.max(old_height * inclination.cos() + old_radius * inclination.sin());
    }
    Some(r)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::OnDeviceDepth;
    use glam::{Mat3, Quat};
    use scancraft_core::{DepthMap, PinholeIntrinsics, Transform};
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

    fn simple_region() -> TurntableRegion {
        TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(0., 300., -50.),
            radius_mm: 50., height_mm: 80., plane_margin_mm: 3. }
    }

    fn plain_filter(region: TurntableRegion) -> TurntableFilter {
        TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(region)
    }

    /// Measured table-marker motion beats the object-frame guess in `keeps`: marker passes
    /// keep the sensor-motion crop they always had, and a point the object volume (anchored
    /// 1000 mm away here) would refuse is kept by the motion-compensated sensor volume.
    #[test]
    fn measured_motion_beats_the_object_frame_guess() {
        let region = simple_region();
        let mut filter = plain_filter(region);
        let shifted = Transform::from_rotation_translation(Quat::IDENTITY, Vec3::X * 1000.);
        filter.object_region = Some(region_in_frame(region, &shifted));
        filter.set_tracker_lost(0);
        filter.set_predicted_pose(Some(Transform::default()));
        let p = region.center + Vec3::Z * 40.;
        assert!(!filter.object_region.unwrap().contains(p), "the object volume is somewhere else");
        filter.set_sensor_motion(Some(Transform::default()));
        assert!(filter.keeps(&region, p), "measured motion (identity) keeps the sensor-frame point");
        filter.set_sensor_motion(None);
        assert!(!filter.keeps(&region, p), "without motion the object-frame test applies");
        assert!(filter.object_volume().is_some());
        // Deferred (pose-led laser) filters never hand out an object volume.
        filter.defer_lines();
        assert!(filter.keeps(&region, p), "deferred lines fall back to the sensor volume, not the object guess (which refuses p)");
        filter.set_sensor_motion(Some(Transform::default()));
        assert!(filter.keeps(&region, p));
        assert!(filter.object_volume().is_none());
    }

    /// While lost the crop widens (and dead-reckons), and past 30 lost frames it is skipped.
    #[test]
    fn lost_frames_widen_then_skip_the_crop_and_dead_reckon() {
        let region = simple_region();
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        let rz = |deg: f32| Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO);
        filter.set_tracker_lost(0);
        filter.set_predicted_pose(Some(rz(2.0)));
        filter.set_predicted_pose(Some(rz(4.0)));
        // A point 80 mm off-axis: outside the 50 mm radius, inside the widened one.
        let p = region.center + Vec3::X * 80. + Vec3::Z * 40.;
        assert!(!filter.keeps(&region, p));
        filter.set_tracker_lost(5);
        filter.set_predicted_pose(Some(rz(4.0))); // frozen tracker prediction while lost
        let angle = filter.predicted_pose.unwrap().rotation.to_axis_angle().1.to_degrees();
        assert!((angle - 6.0).abs() < 0.01, "dead-reckoned one more 2 deg step, got {angle}");
        assert!(filter.keeps(&region, p), "radius widened by 5 lost frames");
        filter.set_tracker_lost(40);
        assert!(filter.keeps(&region, Vec3::new(9999.0, 9999.0, 9999.0)), "crop skipped when lost too long");
        assert!(filter.object_volume().is_none());
    }

    /// A volume found while locating gets its object anchor at the lock, and an anchor is
    /// dropped when the predicted pose goes away (a new tracker frame must not inherit it).
    #[test]
    fn a_pending_anchor_is_taken_at_the_lock_and_dropped_without_a_pose() {
        let region = simple_region();
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default());
        filter.region = Some(region);
        filter.set_predicted_pose(None);
        assert!(filter.object_region.is_none() && filter.pending_anchor);
        let lock = Transform::from_rotation_translation(Quat::from_rotation_z(0.3), Vec3::new(10.0, 20.0, 30.0));
        filter.set_tracker_lost(0);
        filter.set_predicted_pose(Some(lock));
        let anchored = filter.object_region.expect("anchored at the lock");
        assert!(anchored.center.distance(lock.transform_point3(region.center)) < 0.01);
        assert!(!filter.pending_anchor);
        filter.set_predicted_pose(None);
        assert!(filter.object_region.is_none(), "stale anchor dropped with the pose");
    }

    #[test]
    fn the_disc_rim_fit_centres_on_the_disc_not_the_centroid() {
        let centre = Vec2::new(12.0, -7.0);
        let mut layer = Vec::new();
        for ix in -40..=40 {
            for iy in -40..=40 {
                let q = Vec2::new(ix as f32 * 3.0, iy as f32 * 3.0);
                if q.distance(centre) <= 100.0 {
                    layer.push(q);
                }
            }
        }
        let near = Vec2::ZERO; // the object centroid, ~14 mm off the axis
        let fit = disc_circle_center(&layer, near).expect("a full disc rim fits");
        assert!(fit.distance(centre) < 2.0, "centre {fit:?} vs {centre:?}");
        // A short arc cannot fix a centre.
        let arc: Vec<Vec2> = layer.iter().copied().filter(|q| {
            let a = (*q - centre).y.atan2(q.x - centre.x).to_degrees();
            (-40.0..=40.0).contains(&a)
        }).collect();
        assert!(disc_circle_center(&arc, near).is_none(), "an 80-degree arc is refused");
        // A disc whose centre is beyond the 60 mm guard is refused, not fitted.
        let far: Vec<Vec2> = layer.iter().map(|q| *q + Vec2::new(68.0, 7.0)).collect();
        assert!(disc_circle_center(&far, near).is_none(), "centre 80 mm from the centroid is refused");
        // Too few points altogether.
        assert!(disc_circle_center(&layer[..100], near).is_none());
    }

    #[test]
    fn marker_lines_keep_the_same_part_when_scanner_and_platter_both_move() {
        let region = TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(0., 300., -50.),
            radius_mm: 50., height_mm: 80., plane_margin_mm: 3. };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(region);
        filter.defer_lines();
        let tracker = scancraft_markers::MarkerTracker::new(Default::default());
        let seed = Transform::from_rotation_translation(Quat::IDENTITY, Vec3::X * 150.);
        let moved = Transform::from_rotation_translation(Quat::from_rotation_z(0.65), Vec3::X * 110.);
        for pose in [seed, crate::compose(&seed, &moved)] {
            let view = crate::compose(&pose.inverse(), &seed);
            let mut cloud = PointCloud::new();
            for p in [region.center, region.center + Vec3::Z * 40.] {
                cloud.push(scancraft_core::Point3D::new(view.transform_point3(p).to_array()));
            }
            let raw = cloud.clone();
            filter.crop_lines(&mut cloud, &tracker, pose);
            let fallback = filter.crop_unplaced_lines(&raw);
            assert_eq!(fallback.len(), 1);
            assert_eq!(fallback.points[0].position, cloud.points[0].position);
            assert_eq!(cloud.len(), 1);
            assert!(Vec3::from(cloud.points[0].position).distance(view.transform_point3(region.center + Vec3::Z * 40.)) < 0.01);
        }
    }

    #[test]
    fn late_fix_centres_manual_radius_on_seeded_platter() {
        let region = TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(45., 300., -50.),
            radius_mm: 50., height_mm: 80., plane_margin_mm: 3. };
        let cfg = TurntableConfig { radius_mm: Some(50.), ..Default::default() };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150., 600.)), cfg).with_region(region);
        filter.defer_lines();
        let pose = Transform::from_rotation_translation(Quat::from_rotation_z(1.6), Vec3::X * 150.);
        let mut map = scancraft_markers::MarkerMap::new();
        for x in [-40., 40.] {
            for y in [260., 340.] {
                map.add(pose.transform_point3(Vec3::new(x, y, -50.)), 6.);
            }
        }
        // Two remote stickers must not pull the projected centre away.
        for x in [220., 245.] {
            map.add(pose.transform_point3(Vec3::new(x, 550., 100.)), 6.);
        }
        let tracker = scancraft_markers::MarkerTracker::with_fixed_map(Default::default(), map);
        let mut cloud = PointCloud::new();
        for x in [-49., 49., 55.] {
            cloud.push(scancraft_core::Point3D::new([x, 300., -10.]));
        }
        let raw = cloud.clone();
        let mut high = PointCloud::new();
        high.push(scancraft_core::Point3D::new([45., 300., 100.]));
        assert!(filter.crop_unplaced_lines(&high).is_empty());
        filter.crop_lines(&mut cloud, &tracker, pose);
        assert_eq!(cloud.points.iter().map(|p| p.position[0]).collect::<Vec<_>>(), [-49., 49.]);
        assert_eq!(filter.crop_unplaced_lines(&raw).len(), 2);
    }

    #[test]
    fn parallel_part_face_does_not_hide_the_lower_surface() {
        let face = TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(0., 300., -50.),
            radius_mm: 80., height_mm: 80., plane_margin_mm: 3. };
        let mut scene: Vec<_> = (0..8).map(|i| Vec3::new((i%4) as f32 * 40., 200. + (i/4) as f32 * 150., -100.)).collect();
        let lower = table_correction(face, &scene, &Default::default()).unwrap();
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150., 600.)), Default::default()).with_region(face);
        filter.line_region = Some(lower);
        filter.platter = scene.iter().map(|p| *p + Vec3::Z * 50.).collect();
        // Fixed frames: markers on the face no longer veto the lowering (R2), and
        // they get the raised ceiling (R3). Unplaced frames feed ICP, so the veto
        // still applies there: the confirmed face plane and its height are kept.
        let volume = filter.line_volume(face, false);
        assert_eq!(volume.offset, face.offset, "unplaced keeps the confirmed plane for ICP");
        assert_eq!(volume.height_mm, face.height_mm);
        let volume = filter.line_volume(face, true);
        assert_eq!(volume.offset, lower.offset);
        assert_eq!(volume.height_mm, TurntableConfig::default().max_radius_mm);
        assert_eq!(lower.radius_mm, face.radius_mm);
        assert!((lower.height_mm - 130.).abs() < 0.01);
        assert!(lower.contains(Vec3::new(10., 300., -70.)));
        assert!(!lower.contains(scene[0]));
        let inclined = TurntableRegion { normal: Quat::from_rotation_x(28f32.to_radians()) * Vec3::Z, ..face };
        let projected = table_correction(inclined, &scene, &Default::default()).unwrap();
        assert!(projected.radius_mm > 105. && projected.radius_mm < 110.);
        let manual = TurntableConfig { radius_mm: Some(face.radius_mm), ..Default::default() };
        assert_eq!(table_correction(inclined, &scene, &manual).unwrap().radius_mm, face.radius_mm);
        scene.push(Vec3::new(0., 300., -130.));
        assert!(table_correction(face, &scene, &Default::default()).is_none());
    }

    #[test]
    fn laser_face_cannot_cut_off_the_object_above_stationary_stickers() {
        let face = TurntableRegion { normal: -Vec3::Y, offset: -200., center: Vec3::new(0., 200., 0.),
            radius_mm: 59., height_mm: 29., plane_margin_mm: 3. };
        let scene = [(-80., 180.), (70., 220.), (80., 350.), (-90., 320.)].map(|(x,y)| Vec3::new(x,y,-50.));
        let part = Vec3::new(40., 290., 50.);
        assert!(!face.contains(part));
        let cfg = TurntableConfig::default();
        assert!(table_correction(face, &scene[..3], &cfg).is_none());
        let row = [(-80., 0.), (-10., 0.1), (10., -0.1), (80., 0.)].map(|(x,y)| Vec3::new(x,200.+y,-50.));
        assert!(table_correction(face, &row, &cfg).is_none());
        let corrected = table_correction(face, &scene, &cfg).unwrap();
        assert!(corrected.contains(part));
        assert!(!corrected.contains(scene[0]));
        assert!(table_correction(corrected, &scene, &cfg).is_none());
    }

    /// A fixed marker map holding `points` (identity pose: map points are crop-frame points).
    fn fixed_tracker(points: &[Vec3]) -> scancraft_markers::MarkerTracker {
        let mut map = scancraft_markers::MarkerMap::new();
        for p in points {
            map.add(*p, 6.);
        }
        scancraft_markers::MarkerTracker::with_fixed_map(Default::default(), map)
    }

    fn cloud_of(points: &[Vec3]) -> PointCloud {
        let mut cloud = PointCloud::new();
        for p in points {
            cloud.push(scancraft_core::Point3D::new(p.to_array()));
        }
        cloud
    }

    fn kept(cloud: &PointCloud) -> Vec<Vec3> {
        cloud.points.iter().map(|p| Vec3::from(p.position)).collect()
    }

    /// R1: the rim limit (sticker ring + 30 mm) must only cut at heights at or below the platter
    /// top + 5 mm. A part reaching past the ring keeps its surface above the platter; static
    /// housing beyond the rim below that height is still cut. This needs a trusted rim: a table
    /// correction lowered the base to the table (z = 0) and the ring sits on the estimated
    /// disc top (z = 8) it lowered from. Unplaced frames keep the full rim at every height.
    #[test]
    fn rim_limit_does_not_cut_part_above_the_platter_top() {
        let region = TurntableRegion { normal: Vec3::Z, offset: 8., center: Vec3::new(0., 0., 8.),
            radius_mm: 180., height_mm: 150., plane_margin_mm: 3. };
        let lowered = TurntableRegion { offset: 0., center: Vec3::ZERO, height_mm: 158., ..region };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(region);
        filter.defer_lines();
        filter.line_region = Some(lowered);
        // Sticker ring: radius 100 mm on the platter top (z = 8).
        let ring: Vec<Vec3> = (0..8).map(|i| {
            let a = i as f32 * std::f32::consts::FRAC_PI_4;
            Vec3::new(100. * a.cos(), 100. * a.sin(), 8.)
        }).collect();
        let tracker = fixed_tracker(&ring);
        // Part surface past the ring (radius 170 > 100 + 30), above the platter top + 5 mm.
        let part = [Vec3::new(170., 0., 50.), Vec3::new(-170., 0., 50.), Vec3::new(0., 170., 60.), Vec3::new(170., 0., 14.)];
        // Static housing / disc beyond the rim at or below platter top + 5 mm: still cut.
        let housing_cut = [Vec3::new(170., 0., 5.), Vec3::new(170., 0., 13.)];
        // Housing inside the rim below the platter top: kept.
        let housing_kept = [Vec3::new(120., 0., 5.), Vec3::new(50., 0., 8.)];
        let mut cloud = cloud_of(&[part.as_slice(), &housing_cut, &housing_kept].concat());
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        let got = kept(&cloud);
        for p in &part {
            assert!(got.contains(p), "part point {p:?} was cut; kept {got:?}");
        }
        for p in &housing_cut {
            assert!(!got.contains(p), "housing point {p:?} beyond the rim was kept");
        }
        for p in &housing_kept {
            assert!(got.contains(p), "housing point {p:?} inside the rim was cut");
        }
        assert_eq!(got.len(), part.len() + housing_kept.len(), "part coverage 100 %, housing unchanged: {got:?}");
        // Unplaced (ICP) path: the full rim applies at every height, so the part
        // point past the rim at height 50 is cut there even though fixed keeps it;
        // a point inside the rim above the disc plane still reaches ICP.
        let unplaced = kept(&filter.crop_unplaced_lines(&cloud_of(&[part[0], Vec3::new(50., 0., 50.)])));
        assert!(!unplaced.contains(&part[0]), "unplaced must not see past the rim: {unplaced:?}");
        assert!(unplaced.contains(&Vec3::new(50., 0., 50.)), "unplaced keeps inside-rim part: {unplaced:?}");
    }

    /// Review finding 2: a sticker ring on a part face is not the platter rim. With no
    /// table correction (or a ring well above the support the correction lowered from),
    /// the rim cut must not remove the part body below the ring plane.
    #[test]
    fn ring_on_a_part_face_does_not_define_the_rim() {
        let body = [Vec3::new(100., 0., 20.), Vec3::new(100., 0., 30.), Vec3::new(100., 0., 54.)];
        let ring: Vec<Vec3> = (0..6).map(|i| {
            let a = i as f32 * std::f32::consts::FRAC_PI_3;
            Vec3::new(40. * a.cos(), 40. * a.sin(), 50.)
        }).collect();
        let tracker = fixed_tracker(&ring);
        // No table correction: ring at z = 50 on a part face over a base at z = 0.
        let region = TurntableRegion { normal: Vec3::Z, offset: 0., center: Vec3::ZERO,
            radius_mm: 180., height_mm: 150., plane_margin_mm: 3. };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(region);
        filter.defer_lines();
        let mut cloud = cloud_of(&body);
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        assert_eq!(kept(&cloud).len(), body.len(), "part body below a face ring kept: {:?}", kept(&cloud));
        // With a correction (disc top z = 8 lowered to table z = 0), a ring at z = 50
        // is still a part face, not the disc rim: the body is kept again.
        let disc = TurntableRegion { offset: 8., center: Vec3::new(0., 0., 8.), ..region };
        let lowered = TurntableRegion { offset: 0., center: Vec3::ZERO, height_mm: 158., ..disc };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(disc);
        filter.defer_lines();
        filter.line_region = Some(lowered);
        let mut cloud = cloud_of(&body);
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        assert_eq!(kept(&cloud).len(), body.len(), "part body below a face ring kept with correction: {:?}", kept(&cloud));
    }

    /// R2: markers on a broad horizontal part face must not veto lowering the base to the table
    /// stickers' plane; the part body below that face belongs to the pass.
    #[test]
    fn lowered_table_base_is_not_vetoed_by_markers_on_a_part_face() {
        // Stripes took the part's top face (z = -50) for the support.
        let face = TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(0., 300., -50.),
            radius_mm: 100., height_mm: 80., plane_margin_mm: 3. };
        // Table stickers on the real table (z = -100), 50 mm below the face.
        let scene: Vec<Vec3> = [(-80., 220.), (80., 220.), (-80., 380.), (80., 380.), (-120., 300.), (120., 300.), (0., 180.), (0., 420.)]
            .iter().map(|(x, y)| Vec3::new(*x, *y, -100.)).collect();
        let lowered = table_correction(face, &scene, &Default::default()).unwrap();
        assert_eq!(lowered.offset, -100.);
        assert!((lowered.height_mm - 130.).abs() < 0.01, "{}", lowered.height_mm);
        // Moving markers sit on the part face (z = -50): the old `confirmed` veto kept the face base.
        let face_markers: Vec<Vec3> = [(-60., 240.), (60., 240.), (-60., 360.), (60., 360.)].iter().map(|(x, y)| Vec3::new(*x, *y, -50.)).collect();
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(face);
        filter.defer_lines();
        filter.line_region = Some(lowered);
        filter.platter = face_markers.clone();
        // Fixed frames: no veto, the base is lowered. Unplaced frames (ICP) keep
        // the veto: markers confirm the face plane, so the estimated base/height
        // stay and static points below the face never reach ICP.
        let volume = filter.line_volume(face, true);
        assert_eq!(volume.offset, -100., "fixed: base lowered to the table plane");
        let volume = filter.line_volume(face, false);
        assert_eq!(volume.offset, -50., "unplaced: confirmed face plane kept for ICP");
        assert!((volume.height_mm - 80.).abs() < 0.01, "unplaced keeps the face height: {}", volume.height_mm);
        // Coverage: the part body below the face (z = -90..-66) is fused by fixed
        // frames, not cut; the unplaced path excludes it (and a static pedestal
        // point below the face at the same heights).
        let tracker = fixed_tracker(&face_markers);
        let body = [Vec3::new(0., 300., -90.), Vec3::new(40., 300., -80.), Vec3::new(-40., 300., -66.), Vec3::new(0., 300., 0.)];
        let mut cloud = cloud_of(&body);
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        assert_eq!(kept(&cloud).len(), body.len(), "part coverage below the face: kept {:?}", kept(&cloud));
        let unplaced = kept(&filter.crop_unplaced_lines(&cloud_of(&body)));
        assert_eq!(unplaced.len(), 1, "unplaced sees only above the confirmed face: {unplaced:?}");
        assert_eq!(unplaced[0], body[3]);
    }

    /// R3: fixed frames always get the raised ceiling (unless the user set a height), even with a
    /// table correction or markers confirming the estimated plane. Non-fixed frames keep the
    /// estimated height (plus the lowering gap).
    #[test]
    fn fixed_frames_always_get_the_raised_ceiling() {
        let face = TurntableRegion { normal: Vec3::Z, offset: 35., center: Vec3::new(0., 0., 35.),
            radius_mm: 100., height_mm: 80., plane_margin_mm: 3. };
        let lowered = TurntableRegion { offset: 0., height_mm: 115., ..face };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(face);
        filter.defer_lines();
        filter.line_region = Some(lowered);
        let fixed = filter.line_volume(face, true);
        assert_eq!(fixed.offset, 0.);
        assert_eq!(fixed.height_mm, TurntableConfig::default().max_radius_mm, "fixed frames get the raised ceiling");
        let unfixed = filter.line_volume(face, false);
        assert!((unfixed.height_mm - 115.).abs() < 0.01, "non-fixed keeps the lowered height: {}", unfixed.height_mm);
        // A userconfigured height wins.
        let mut manual = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)),
            TurntableConfig { height_mm: Some(90.), ..Default::default() }).with_region(face);
        manual.defer_lines();
        manual.line_region = Some(TurntableRegion { offset: 0., height_mm: 90., ..face });
        assert_eq!(manual.line_volume(face, true).height_mm, 90.);
        // Coverage: a tall thin feature far above the lowered ceiling (115) survives a fixed frame.
        let tracker = fixed_tracker(&[]);
        let feature = [Vec3::new(0., 0., 100.), Vec3::new(10., 0., 230.)];
        let mut cloud = cloud_of(&feature);
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        assert_eq!(kept(&cloud).len(), feature.len(), "tall feature kept: {:?}", kept(&cloud));
    }

    /// R4: markers on one side only must not pull the region centre towards the scanner; the
    /// estimated centre stays. Markers surrounding the candidate centre do re-centre it.
    #[test]
    fn one_sided_markers_do_not_pull_the_centre() {
        let region = TurntableRegion { normal: Vec3::Z, offset: 0., center: Vec3::ZERO,
            radius_mm: 100., height_mm: 120., plane_margin_mm: 3. };
        let arc: Vec<Vec3> = [-45f32, -15., 15., 45.].iter().map(|d| {
            let a = d.to_radians();
            Vec3::new(90. * a.cos(), 90. * a.sin(), 8.)
        }).collect();
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(region);
        filter.defer_lines();
        filter.platter = arc.clone();
        let volume = filter.line_volume(region, false);
        assert_eq!(volume.center, Vec3::ZERO, "one-sided markers must not shift the centre: {:?}", volume.center);
        // Coverage: the far side of the part (opposite the markers) stays in the crop.
        let tracker = fixed_tracker(&arc);
        let part = [Vec3::new(-110., 0., 50.), Vec3::new(110., 0., 50.), Vec3::new(-110., 0., 20.)];
        let mut cloud = cloud_of(&part);
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        assert_eq!(kept(&cloud).len(), part.len(), "far-side part kept: {:?}", kept(&cloud));
        // Control: markers surrounding the candidate centre do re-centre an offset estimate.
        let around: Vec<Vec3> = [(-60., -60.), (60., -60.), (-60., 60.), (60., 60.)].iter().map(|(x, y)| Vec3::new(*x, *y, 8.)).collect();
        let offset_region = TurntableRegion { center: Vec3::new(30., 0., 0.), ..region };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(offset_region);
        filter.defer_lines();
        filter.platter = around;
        assert_eq!(filter.line_volume(offset_region, false).center, Vec3::ZERO);
        // Four markers evenly spaced (~270 degrees of coverage, jittered just under)
        // still re-centre: the bar is 240 degrees, not 270.
        let jittered: Vec<Vec3> = [0f32, 95., 185., 275.].iter().map(|d| {
            let a = d.to_radians();
            Vec3::new(85. * a.cos(), 85. * a.sin(), 8.)
        }).collect();
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(offset_region);
        filter.defer_lines();
        filter.platter = jittered;
        let centre = filter.line_volume(offset_region, false).center;
        assert!(centre.truncate().length() < 20., "jittered surround still re-centres: {centre:?}");
    }

    /// R5: on an inclined face the corrected cylinder must still contain the whole old
    /// cylinder — geometrically, every point of the old top rim (and the old side wall)
    /// lies inside the corrected region. This checks the ceiling *and* the lateral
    /// projection at every inclination, not a re-derivation of the formula.
    #[test]
    fn inclined_correction_preserves_the_uphill_ceiling() {
        let face = TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(0., 300., -50.),
            radius_mm: 80., height_mm: 80., plane_margin_mm: 3. };
        let scene: Vec<Vec3> = (0..8).map(|i| Vec3::new((i % 4) as f32 * 40., 200. + (i / 4) as f32 * 150., -100.)).collect();
        for tilt in [5f32, 10., 15., 28.] {
            let t = tilt.to_radians();
            let n = Quat::from_rotation_x(t) * Vec3::Z;
            // The old cylinder's centre lies on its (inclined) plane, as `estimate_region`
            // produces it; sample its top rim and side wall in that frame.
            let inclined = TurntableRegion { normal: n, offset: n.dot(face.center), ..face };
            let c = inclined.center;
            let u = n.any_orthonormal_vector();
            let v = n.cross(u);
            let corrected = table_correction(inclined, &scene, &Default::default()).unwrap();
            for k in 0..24 {
                let a = k as f32 * std::f32::consts::TAU / 24.;
                // 0.999: the exact rim point sits on the corrected boundary by
                // construction (f32 equality there is meaningless).
                let rim_pt = c + (n * inclined.height_mm + (u * a.cos() + v * a.sin()) * inclined.radius_mm) * 0.999;
                assert!(corrected.contains(rim_pt),
                    "tilt {tilt}: old top-rim point {rim_pt:?} outside corrected region (centre {:?} r {} h {}): height {:.1}",
                    corrected.center, corrected.radius_mm, corrected.height_mm, corrected.height_of(rim_pt));
                let wall_pt = c + (n * (inclined.height_mm * 0.5) + (u * a.cos() + v * a.sin()) * inclined.radius_mm) * 0.999;
                assert!(corrected.contains(wall_pt), "tilt {tilt}: old wall point {wall_pt:?} outside corrected region");
            }
            // And the ceiling itself: the formula value is retained as a pin.
            let expected = 50. + 80f32.max(80. * t.cos() + 80. * t.sin());
            assert!((corrected.height_mm - expected).abs() < 0.1,
                "tilt {tilt}: ceiling {} vs uphill {expected} (gap + h alone would be 130)", corrected.height_mm);
        }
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
            timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, deferred_keyframes: Vec::new(),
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
        let mut pipeline = crate::PassPipeline { depth: Box::new(OnDeviceDepth::new(150.0, 600.0)), pose: None, color: None, auto: None, exported_rgb_keyframes: 0, withhold_pose: false, pose_leads: false, timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, deferred_keyframes: Vec::new() };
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
