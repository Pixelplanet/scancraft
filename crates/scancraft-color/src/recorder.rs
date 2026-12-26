//! Per-pass colour recording: picks RGB keyframes from tracked frames and colours freshly fused
//! points for the live view.

use crate::colorize::{colorize_from_view, colorize_points, ColorizeConfig, ColorizeStats};
use crate::keyframe::{frame_sharpness, KeyframeSelector, RgbKeyframe, SelectorConfig};
use scancraft_core::{ColorFrame, Point3D, SensorFrame, Transform};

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
        self.observe_with_tracking(frame, sensor_pose, &[], None);
    }

    /// [`Self::observe`] with feature pixels, sensor points and the one-frame repeat mark kept
    /// for a disk Continue. The ordinary path passes none, so joint-off recording is unchanged.
    /// The mark is refreshed on EVERY saved keyframe, including pictures selected before the
    /// mark was learned; it only refuses ambiguous poses and supplies no geometry.
    pub fn observe_with_tracking(&mut self, frame: &SensorFrame, sensor_pose: &Transform, tracking_points: &[(glam::Vec2, glam::Vec3)], repeat_mm: Option<f32>) {
        self.frames_seen += 1;
        if let Some(mm) = repeat_mm {
            for kf in &mut self.keyframes {
                kf.repeat_mm = Some(kf.repeat_mm.map_or(mm, |old: f32| old.min(mm)));
            }
        }
        let Some(color) = frame.color.as_ref() else { return };
        let Some(camera) = color.camera.clone() else { return };
        self.frames_with_color += 1;
        let sharpness = frame_sharpness(color);
        if let Some(mut kf) = self.selector.offer_with_tracking(color, &camera, *sensor_pose, sharpness, frame.frame_index, tracking_points) {
            kf.repeat_mm = repeat_mm.into_iter().chain(kf.repeat_mm).reduce(f32::min);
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
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_core::{ColorCamera, ColorFrame, PinholeIntrinsics, RgbImage};
    use std::sync::Arc;

    fn frame(index: u64) -> SensorFrame {
        let camera = Arc::new(ColorCamera {
            width: 64,
            height: 48,
            intrinsics: PinholeIntrinsics { fx: 60.0, fy: 60.0, cx: 32.0, cy: 24.0 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: glam::Vec3::new(-24.0, 0.0, 0.0),
        });
        let mut frame = SensorFrame::new(index, index * 80);
        frame.color = Some(ColorFrame {
            image: RgbImage { width: 64, height: 48, channels: 3, data: vec![180; 64 * 48 * 3] },
            jpeg: None,
            timestamp_ms: index * 80,
            camera: Some(camera),
        });
        frame
    }

    #[test]
    fn a_repeat_mark_learned_later_reaches_every_saved_keyframe() {
        let mut recorder = ColorRecorder::new(SelectorConfig::default());
        recorder.observe_with_tracking(&frame(0), &Transform::default(), &[], None);
        assert_eq!(recorder.keyframes().len(), 1, "the first sharp picture is kept");
        assert_eq!(recorder.keyframes()[0].repeat_mm, None);

        // The picture was selected before the evidence existed. A later accepted frame updates
        // the saved picture too; a larger mark never loosens a smaller one, and None never erases.
        recorder.observe_with_tracking(&frame(1), &Transform::default(), &[], Some(20.0));
        assert_eq!(recorder.keyframes()[0].repeat_mm, Some(20.0));
        recorder.observe_with_tracking(&frame(2), &Transform::default(), &[], Some(10.0));
        recorder.observe(&frame(3), &Transform::default());
        assert!(recorder.keyframes().iter().all(|kf| kf.repeat_mm == Some(10.0)));
    }
}
