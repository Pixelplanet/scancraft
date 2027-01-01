//! Per-pass colour recording: picks RGB keyframes from tracked frames and colours freshly fused
//! points for the live view.

use crate::colorize::{colorize_from_view, colorize_points, ColorizeConfig, ColorizeStats};
use crate::keyframe::{frame_sharpness, KeyframeSelector, ObjectArea, RgbKeyframe, SelectorConfig};
use scancraft_core::{ColorFrame, Point3D, SensorFrame, Transform};
use std::sync::Arc;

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

    /// A new world retains the capture version's view spacing.
    pub fn empty_like(&self) -> Self {
        Self::new(self.selector.config.clone())
    }

    /// Where the scanned object is on the frames observed from now on, when only it is scanned.
    pub fn set_object(&mut self, area: Option<Arc<ObjectArea>>) {
        self.selector.object = area;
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

    /// Drops the keyframes of depth frame `first` and later (their poses were wrong), and what was seen since;
    /// returns them as (picture time, depth frame index).
    pub fn forget_from(&mut self, first: u64) -> Vec<(u64, u64)> {
        let (kept, dropped): (Vec<_>, Vec<_>) = std::mem::take(&mut self.keyframes).into_iter().partition(|k| k.depth_frame_index < first);
        self.keyframes = kept;
        self.selector.reset();
        self.last_view = None;
        dropped.iter().map(|k| (k.timestamp_ms, k.depth_frame_index)).collect()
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
    use glam::Vec3;
    use scancraft_core::RgbImage;

    #[test]
    fn pictures_at_wrong_poses_are_forgotten_and_the_next_is_taken_at_once() {
        let camera = crate::keyframe::tests::camera();
        let mut recorder = ColorRecorder::default();
        let see = |r: &mut ColorRecorder, i: u64, x: f32| {
            let image = RgbImage { width: 64, height: 48, channels: 3, data: (0..64 * 48 * 3).map(|k| (k * 37 % 251) as u8).collect() };
            let color = ColorFrame { image, jpeg: None, timestamp_ms: i * 100, camera: Some(camera.clone()) };
            r.observe(&SensorFrame { color: Some(color), ..SensorFrame::new(i, i * 100) }, &Transform::from_translation(Vec3::new(x, 0.0, 0.0)));
        };
        for i in 0..60 {
            see(&mut recorder, i, i as f32 * 10.0);
        }
        let all: Vec<(u64, u64)> = recorder.keyframes().iter().map(|k| (k.timestamp_ms, k.depth_frame_index)).collect();
        assert!(all.len() >= 4, "{all:?}");
        let (kept, wrong) = all.split_at(all.len() / 2);
        assert_eq!(recorder.forget_from(wrong[0].1), wrong);
        assert_eq!(recorder.keyframes().iter().map(|k| (k.timestamp_ms, k.depth_frame_index)).collect::<Vec<_>>(), kept);
        // (Where the last wrong one was: it does not hold back the new one.)
        see(&mut recorder, 60, 590.0);
        assert_eq!(recorder.keyframes().last().unwrap().depth_frame_index, 60);
    }
}
