//! Per-pass colour recording: picks RGB keyframes from tracked frames and colours freshly fused
//! points for the live view.

use crate::colorize::{colorize_from_view, colorize_points, ColorizeConfig, ColorizeStats};
use crate::keyframe::{frame_sharpness, KeyframeSelector, RgbKeyframe, SelectorConfig};
use glam::Vec3;
use scancraft_core::{ColorFrame, Point3D, SensorFrame, Transform};
use scancraft_slam::TurnAxis;

/// Records colour for one pass. Feed it every frame the tracker accepted, with its pose.
#[derive(Debug, Default)]
pub struct ColorRecorder {
    selector: KeyframeSelector,
    keyframes: Vec<RgbKeyframe>,
    /// The latest accepted colour frame and its sensor pose.
    last_view: Option<(ColorFrame, Transform)>,
    frames_seen: u64,
    frames_with_color: u64,
}

impl ColorRecorder {
    pub fn new(config: SelectorConfig) -> Self {
        Self { selector: KeyframeSelector::new(config), ..Self::default() }
    }

    /// An accepted frame at `sensor_pose` (world <- scanner frame).
    pub fn observe(&mut self, frame: &SensorFrame, sensor_pose: &Transform) {
        self.frames_seen += 1;
        let Some(color) = frame.color.as_ref() else { return };
        let Some(camera) = color.camera.clone() else { return };
        self.frames_with_color += 1;
        let sharpness = frame_sharpness(color);
        if let Some(kf) = self.selector.offer(color, &camera, *sensor_pose, sharpness, frame.frame_index) {
            log::debug!("RGB keyframe {} (t={} ms, sharpness {:.0})", kf.id, kf.timestamp_ms, kf.sharpness);
            self.keyframes.push(kf);
        }
        self.last_view = Some((color.clone(), *sensor_pose));
    }

    /// Colours points just fused from the latest accepted frame (live preview). Points outside
    /// its colour image keep their colour. Returns how many were coloured.
    pub fn colorize_new_points(&self, points: &mut [Point3D]) -> usize {
        let Some((color, pose)) = &self.last_view else { return 0 };
        let Some(camera) = color.camera.as_deref() else { return 0 };
        colorize_from_view(points, &color.image, camera, &camera.world_from_color(pose))
    }

    /// Final vertex colours from all keyframes (view-angle and sharpness weighted, occlusion-aware).
    pub fn colorize_model(&self, points: &mut [Point3D]) -> ColorizeStats {
        colorize_points(points, &self.keyframes, &ColorizeConfig::default())
    }

    /// The RGB keyframes of this pass, for texturing and Gaussian splatting.
    pub fn keyframes(&self) -> &[RgbKeyframe] {
        &self.keyframes
    }

    pub fn take_keyframes(&mut self) -> Vec<RgbKeyframe> {
        std::mem::take(&mut self.keyframes)
    }

    /// Fraction of accepted frames that carried a colour frame (pairing health).
    pub fn color_frame_ratio(&self) -> f32 {
        if self.frames_seen == 0 {
            0.0
        } else {
            self.frames_with_color as f32 / self.frames_seen as f32
        }
    }

    /// Applies a turntable loop-closure correction to the stored keyframes and the live view.
    /// The tracker has already rotated its own keyframes by the same amounts
    /// ([`Tracker::turntable_loop_closure`](scancraft_slam::Tracker::turntable_loop_closure)).
    pub fn apply_axis_closure(&mut self, axis: &TurnAxis, reference: &Transform, angle_now: f32, correction: f32, first_angle_hint: f32) {
        self.close_segment(axis, reference, angle_now, correction, first_angle_hint, 0.0);
    }

    /// Leave the already closed prefix in place.
    pub fn close_segment(&mut self, axis: &TurnAxis, reference: &Transform, angle_now: f32, correction: f32, first_angle_hint: f32, anchor: f32) {
        repose_segment(&mut self.keyframes, axis, reference, angle_now, correction, first_angle_hint, anchor);
        // The live view is the latest accepted frame, at (within a frame of) `angle_now`: it
        // takes the full correction.
        if let Some((_, pose)) = &mut self.last_view {
            *pose = compose(&axis.rotation_about(-correction), pose);
        }
    }
}

/// `a ∘ b`: apply `b`, then `a` (the same convention as the tracker's poses).
fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform {
        rotation: (a.rotation * b.rotation).normalize(),
        translation: a.rotation * b.translation + a.translation,
        scale: Vec3::ONE,
    }
}

/// Re-poses stored RGB keyframes after a turntable loop closure (review finding M7).
///
/// The closure rotates every tracker keyframe about the axis by
/// `-correction * clamp(angle / angle_now, 0, 1)`, `angle` being the keyframe's unwrapped
/// on-axis angle against `reference`. The RGB keyframes were recorded at their capture poses,
/// so without this the texture would stay up to `|correction|` away from the geometry it
/// belongs to (1.2-3.8 deg of drift per revolution is 6-20 mm at a 300 mm radius). Each
/// keyframe is rotated by the same amount, computed from its own `sensor_pose`; `camera_pose`
/// is the same world-frame transform, so it takes the same rotation.
///
/// `first_angle_hint` is the unwrapped angle at which the pass started fusing (cropping
/// began): the first keyframe's raw angle is unwrapped into `(hint - pi, hint + pi]`, then
/// unwrapping continues in capture order, so keyframes past the +/-pi boundary and past a
/// full turn land on their true angle.
pub fn repose_keyframes_after_closure(
    keyframes: &mut [RgbKeyframe],
    axis: &TurnAxis,
    reference: &Transform,
    angle_now: f32,
    correction: f32,
    first_angle_hint: f32,
) {
    repose_segment(keyframes, axis, reference, angle_now, correction, first_angle_hint, 0.0);
}

fn repose_segment(keyframes: &mut [RgbKeyframe], axis: &TurnAxis, reference: &Transform, angle_now: f32, correction: f32, first_angle_hint: f32, anchor: f32) {
    let mut prev = first_angle_hint;
    for kf in keyframes.iter_mut() {
        let mut a = axis.signed_angle(&kf.sensor_pose, reference);
        while a - prev > std::f32::consts::PI {
            a -= std::f32::consts::TAU;
        }
        while a - prev < -std::f32::consts::PI {
            a += std::f32::consts::TAU;
        }
        prev = a;
        let f = ((a - anchor) / (angle_now - anchor)).clamp(0.0, 1.0);
        if f <= 0.0 {
            continue;
        }
        let r = axis.rotation_about(-correction * f);
        kf.sensor_pose = compose(&r, &kf.sensor_pose);
        kf.camera_pose = compose(&r, &kf.camera_pose);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Mat3, Quat};
    use scancraft_core::{ColorCamera, PinholeIntrinsics};
    use std::sync::Arc;

    /// The z axis through the origin: poses at angle `a` are `rotation_about(a)`.
    fn z_axis() -> TurnAxis {
        TurnAxis { point: Vec3::ZERO, dir: Vec3::Z }
    }

    fn dummy_camera() -> Arc<ColorCamera> {
        Arc::new(ColorCamera {
            width: 4,
            height: 4,
            intrinsics: PinholeIntrinsics { fx: 3.0, fy: 3.0, cx: 2.0, cy: 2.0 },
            distortion: [0.0; 5],
            rotation: Mat3::IDENTITY,
            translation: Vec3::ZERO,
        })
    }

    /// A keyframe whose sensor pose is the reference rotated about `axis` by `angle_deg`,
    /// with the camera pose composed with a fixed offset (so the test can check it follows).
    fn keyframe_at(axis: &TurnAxis, angle_deg: f32) -> RgbKeyframe {
        let sensor_pose = axis.rotation_about(angle_deg.to_radians());
        let offset = Transform::from_rotation_translation(Quat::from_rotation_y(0.3), Vec3::new(10.0, 0.0, 5.0));
        RgbKeyframe {
            id: 0,
            timestamp_ms: 0,
            jpeg: Arc::new(Vec::new()),
            width: 4,
            height: 4,
            camera: dummy_camera(),
            sensor_pose,
            camera_pose: compose(&sensor_pose, &offset),
            sharpness: 0.0,
            depth_frame_index: 0,
        }
    }

    /// Signed difference of two angles in degrees, wrapped to (-180, 180].
    fn angle_diff_deg(a: f32, b: f32) -> f32 {
        let mut d = a - b;
        while d > 180.0 {
            d -= 360.0;
        }
        while d <= -180.0 {
            d += 360.0;
        }
        d
    }

    fn on_axis_angle_deg(axis: &TurnAxis, pose: &Transform) -> f32 {
        axis.signed_angle(pose, &Transform::default()).to_degrees()
    }

    #[test]
    fn second_closure_leaves_the_closed_prefix_alone() {
        let axis = z_axis();
        let mut views = [300., 370., 460., 540., 650., 730.].map(|a| keyframe_at(&axis, a));
        let before = views[0].sensor_pose;
        repose_segment(&mut views, &axis, &Transform::default(), 730f32.to_radians(), 4f32.to_radians(),
            290f32.to_radians(), 370f32.to_radians());
        assert_eq!(views[0].sensor_pose, before);
        assert!((on_axis_angle_deg(&axis, &views[2].sensor_pose) - 99.).abs() < 0.001);
        assert!((on_axis_angle_deg(&axis, &views[5].sensor_pose) - 6.).abs() < 0.001);
    }

    /// Review finding M7: the closure's linear-in-angle distribution, applied to stored RGB
    /// keyframes from their own poses.
    #[test]
    fn closure_repose_distributes_linearly_and_keeps_the_camera_offset() {
        let axis = z_axis();
        let angle_now = 370.0f32;
        let correction = 2.0f32.to_radians();
        // Captured at 30, 200 and 350 deg; cropping (the first capture) began at 25 deg.
        let captured = [30.0f32, 200.0, 350.0];
        let mut kfs: Vec<RgbKeyframe> = captured.iter().map(|&a| keyframe_at(&axis, a)).collect();
        let before: Vec<(Transform, Transform)> = kfs.iter().map(|k| (k.sensor_pose, k.camera_pose)).collect();

        repose_keyframes_after_closure(&mut kfs, &axis, &Transform::default(), angle_now.to_radians(), correction, 25.0f32.to_radians());

        for ((kf, (sensor_before, camera_before)), &a) in kfs.iter().zip(before.iter()).zip(captured.iter()) {
            let f = (a / angle_now).clamp(0.0, 1.0);
            let want = a - 2.0 * f;
            let got = on_axis_angle_deg(&axis, &kf.sensor_pose);
            assert!(
                angle_diff_deg(got, want).abs() < 1e-3,
                "keyframe at {a} deg moved to {got} deg, expected {want} deg (f {f})"
            );
            // The camera pose takes the same world-frame rotation, so the camera's place in
            // the sensor frame (sensor^-1 ∘ camera) is unchanged.
            let rel_before = compose(&sensor_before.inverse(), camera_before);
            let rel_after = compose(&kf.sensor_pose.inverse(), &kf.camera_pose);
            assert!(rel_before.rotation.angle_between(rel_after.rotation) < 1e-4, "the camera offset rotation changed");
            assert!(rel_before.translation.distance(rel_after.translation) < 1e-3, "the camera offset translation changed");
        }
    }

    /// A keyframe past the +/-pi boundary must be unwrapped against the hint, not clamped to
    /// no correction: raw -10 deg with the pass's cropping start at 340 deg is 350 deg.
    #[test]
    fn closure_repose_unwraps_past_the_pi_boundary() {
        let axis = z_axis();
        let mut kfs = vec![keyframe_at(&axis, -10.0)];
        let before = kfs[0].sensor_pose;
        repose_keyframes_after_closure(&mut kfs, &axis, &Transform::default(), 370.0f32.to_radians(), 2.0f32.to_radians(), 340.0f32.to_radians());
        let moved = before.rotation.angle_between(kfs[0].sensor_pose.rotation).to_degrees();
        // 350/370 of the 2 deg correction, not zero (a failed unwrap clamps f to 0).
        assert!((moved - 2.0 * 350.0 / 370.0).abs() < 1e-2, "keyframe moved {moved} deg, expected {:.3}", 2.0 * 350.0 / 370.0);
    }

    /// A keyframe beyond angle_now takes the full correction (f clamps to 1); one before the
    /// pass's first fused frame (unwrapped angle below 0) is left alone (f clamps to 0).
    #[test]
    fn closure_repose_clamps_the_distribution() {
        let axis = z_axis();
        // Captured after cropping began at 390 deg: 400 deg is past angle_now (370).
        let mut late = vec![keyframe_at(&axis, 400.0)];
        let before_late = late[0].sensor_pose;
        repose_keyframes_after_closure(&mut late, &axis, &Transform::default(), 370.0f32.to_radians(), 2.0f32.to_radians(), 390.0f32.to_radians());
        let moved_late = before_late.rotation.angle_between(late[0].sensor_pose.rotation).to_degrees();
        assert!((moved_late - 2.0).abs() < 1e-2, "keyframe past angle_now moved {moved_late} deg, expected 2");
        // Captured before cropping began (hint 25 deg): raw -10 deg unwraps to -10, f < 0.
        let mut early = vec![keyframe_at(&axis, -10.0)];
        let before_early = early[0].sensor_pose;
        repose_keyframes_after_closure(&mut early, &axis, &Transform::default(), 370.0f32.to_radians(), 2.0f32.to_radians(), 25.0f32.to_radians());
        assert!(before_early.rotation.angle_between(early[0].sensor_pose.rotation) < 1e-5, "keyframe before the crop start moved");
        assert!(before_early.translation.distance(early[0].sensor_pose.translation) < 1e-4, "keyframe before the crop start moved");
    }
}
