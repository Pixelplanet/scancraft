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
    /// Found only by looking close to where the feature was thought to be. When it fits a pose it speaks for
    /// it like any other, but it was the best of the few there, so that it does not fit says nothing.
    pub searched: bool,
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
    /// When the proposal rests mostly on matches that did not move in the image: the pose the
    /// moved ones agree on. A still desk can have more matches than the turning object in front of
    /// it, and then the proposal is the desk's.
    pub moving: Option<Transform>,
    /// RANSAC inliers of the proposal (0 without one).
    pub proposal_support: usize,
    /// Reprojection RMS of the proposal in pixels; 2.0 (the middle of the sigma clamp range)
    /// without a proposal, where no RMS exists.
    pub proposal_rms_px: f32,
    /// The print repeats itself this far apart, mm: the matches fit one pose per repeat alike.
    /// The effective mark: the minimum of the durable and the provisional evidence.
    pub repeat_mm: Option<f32>,
    /// Durable repeat evidence: the one-frame two-place test (the colour tracker's `two_places`,
    /// the slam tracker's `two_place_evidence`) — the moved matches of ONE frame support two
    /// poses. Never disproved by later frames.
    pub repeat_durable: Option<f32>,
    /// Provisional repeat evidence: a keyframe's own self-test (the colour tracker's
    /// `repeat_distance`). Evidence inside one picture only; independent unique measurements can
    /// disprove it (review point 4, run 3: a false self-test mark must not refuse a continued
    /// pass forever).
    pub repeat_provisional: Option<f32>,
}

impl ColourConstraints {
    /// No observations: the joint fit then rests on the surface alone.
    pub fn none() -> Self {
        let k = scancraft_core::PinholeIntrinsics { fx: 1.0, fy: 1.0, cx: 0.0, cy: 0.0 };
        let camera = ColorCamera { width: 1, height: 1, intrinsics: k, distortion: [0.0; 5], rotation: glam::Mat3::IDENTITY, translation: Vec3::ZERO };
        Self { obs: Vec::new(), camera, proposal: None, moving: None, proposal_support: 0, proposal_rms_px: 2.0, repeat_mm: None, repeat_durable: None, repeat_provisional: None }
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
}
