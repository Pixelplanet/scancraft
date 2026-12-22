//! Colour observations handed from the colour pose estimator to the geometric tracker (stages
//! S3/S4 of the colour-geometry plan, `docs/reports/2026-12-22-colour-geometry-s2.md`): the
//! deduplicated feature matches of one frame, each a world point (from a colour keyframe) with
//! its observed normalised image coordinate, plus the camera they refer to. The joint fit
//! (`point_to_plane::align_joint`) re-selects inliers itself; the tracker also uses them to
//! validate a pose (`support`) and to judge a weak proposal (`confident`).
//!
//! All pose comparisons use the pivot distance ([`crate::pivot_diff`]), never the world-origin
//! translation.

use glam::{Vec2, Vec3};
use scancraft_core::{ColorCamera, Transform};

/// One colour observation: a world point (stored in a colour keyframe) and where it was seen in
/// this frame, in undistorted normalised image coordinates of [`ColourConstraints::camera`].
#[derive(Debug, Clone, Copy)]
pub struct ColourObservation {
    pub world: Vec3,
    pub norm: Vec2,
    /// The feature's own point in this frame (sensor frame), where depth gave one.
    pub sensor: Option<Vec3>,
    /// Id of the colour keyframe the world point came from (diagnostics only).
    pub keyframe: u32,
    /// How far the feature surely moved in the image since that keyframe, full-resolution pixels. One
    /// that did not move ([`STILL_PX`]) says nothing by itself: an object that stands still looks
    /// like this, and so does the static desk behind an object that turns.
    pub moved_px: f32,
}

/// A feature that moved less than this since its keyframe counts as not moved, px (about three
/// times the noise of a match placed by its image patch).
pub const STILL_PX: f32 = 1.0;

impl ColourObservation {
    pub fn is_still(&self) -> bool {
        self.moved_px < STILL_PX
    }
}

/// The colour matches of one frame, for the joint colour+geometry fit.
#[derive(Debug, Clone)]
pub struct ColourConstraints {
    /// ALL deduplicated matches (not only the RANSAC inliers); the joint solve re-selects.
    pub obs: Vec<ColourObservation>,
    /// The (scaled) camera the observations' `norm` and `fx` refer to.
    pub camera: ColorCamera,
    /// The colour tracker's pose proposal (world <- sensor); `None` when the tracker found no
    /// pose (fewer than `min_inliers` RANSAC inliers) but still matched enough features — those
    /// matches still reach the joint fit (stage S4, brief item 1).
    pub proposal: Option<Transform>,
    /// RANSAC inliers of the proposal (0 without one).
    pub proposal_support: usize,
    /// Reprojection RMS of the proposal in pixels; 2.0 (the middle of the sigma clamp range)
    /// without a proposal, where no RMS exists.
    pub proposal_rms_px: f32,
    /// Running median of `proposal_support` over the last 50 handed-over frames of the pass
    /// (kept by the pipeline), so "weak" is relative to what this pass usually gives.
    pub pass_median_support: f32,
}

impl ColourConstraints {
    /// No observations: the joint fit then rests on the surface alone.
    pub fn none() -> Self {
        let k = scancraft_core::PinholeIntrinsics { fx: 1.0, fy: 1.0, cx: 0.0, cy: 0.0 };
        let camera = ColorCamera { width: 1, height: 1, intrinsics: k, distortion: [0.0; 5], rotation: glam::Mat3::IDENTITY, translation: Vec3::ZERO };
        Self { obs: Vec::new(), camera, proposal: None, proposal_support: 0, proposal_rms_px: 2.0, pass_median_support: 0.0 }
    }

    /// The reprojection residual of one observation under `pose` (world <- sensor), in pixels of
    /// `camera`: `fx * (c.xy / c.z - norm)` with `c = camera.sensor_to_color(pose^-1 * world)`.
    /// `None` when the point lies behind the colour camera (c.z <= 1 mm).
    pub fn residual_px(&self, pose: &Transform, o: &ColourObservation) -> Option<Vec2> {
        let sensor = pose.rotation.inverse() * (o.world - pose.translation);
        let c = self.camera.sensor_to_color(sensor);
        if c.z <= 1.0 {
            return None;
        }
        Some((Vec2::new(c.x / c.z, c.y / c.z) - o.norm) * self.camera.intrinsics.fx)
    }

    /// How many observations reproject within `gate_px` of `pose`, and their RMS residual (px).
    pub fn support(&self, pose: &Transform, gate_px: f32) -> (usize, f32) {
        let mut n = 0usize;
        let mut sum_sq = 0.0f64;
        for o in &self.obs {
            if let Some(r) = self.residual_px(pose, o) {
                if r.length() <= gate_px {
                    n += 1;
                    sum_sq += (r.length_squared()) as f64;
                }
            }
        }
        (n, if n > 0 { (sum_sq / n as f64).sqrt() as f32 } else { f32::INFINITY })
    }

    /// The truncated squared reprojection error of all observations under `pose`, px^2. An
    /// observation beyond `gate_px` costs `gate_px^2` under every pose, so of two poses the one
    /// that explains more matches is never the more expensive one for it.
    pub fn cost(&self, pose: &Transform, gate_px: f32) -> f64 {
        let cap = gate_px * gate_px;
        self.obs.iter().map(|o| self.residual_px(pose, o).map_or(cap, |r| r.length_squared().min(cap)) as f64).sum()
    }

    /// Whether the proposal is strong relative to this pass: at least 60 % of the pass median
    /// (and at least 20) inliers, and an RMS of at most 2.5 px. A fixed 25 inliers is met by
    /// almost every live frame, so the comparison is relative. Without a proposal, false.
    pub fn confident(&self) -> bool {
        self.proposal.is_some()
            && self.proposal_support as f32 >= (0.6 * self.pass_median_support).max(20.0)
            && self.proposal_rms_px <= 2.5
    }
}
