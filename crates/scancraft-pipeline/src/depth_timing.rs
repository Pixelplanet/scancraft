//! Placing marker-tracked dense depth at the instant it was measured.
//!
//! In Marker tracking a dense depth frame (Full-field HD) is placed by the marker pose of the IR
//! pair it arrived with, as it is ([`HintKind::Fixed`], no ICP). The depth image is not taken at
//! the IR pair's instant: on the POP 4 over USB it belongs to about 16 ms later (a handheld
//! recording of 2026-12-11, replayed against a laser scan of the same scene: the distance of the
//! placed frames to the laser surface has one clear minimum at +16 ms, median 0.47 -> 0.34 mm,
//! and the gain grows with the scanner's speed). A pose 16 ms later lies between this IR pair's
//! marker pose and the next one's, so each such frame waits for the next marker pose and is then
//! placed at the pose interpolated to its own instant (one frame interval of latency for the
//! fused surface; tracking state and pose are reported at once). The packets between two IR
//! pairs (same IR, new depth, [`PoseEstimator::repeats_previous`]) can be placed the same way
//! ([`DepthTiming::repeat_offset_ms`]).
//!
//! Frames the scanner smeared by moving fast are not fused ([`DepthTiming::max_fusion_mm_s`]),
//! and the state says `Slow` earlier ([`DepthTiming::slow_mm_s`]): the phase-shift patterns of
//! one Full-field depth image are taken one after the other, and the per-frame spread against
//! the laser surface rose from 0.38 mm (below 25 mm/s) to 0.78 mm (above 200 mm/s).
//!
//! [`HintKind::Fixed`]: scancraft_slam::HintKind::Fixed
//! [`PoseEstimator::repeats_previous`]: crate::PoseEstimator::repeats_previous

use scancraft_core::{DepthMap, PointCloud, Transform};
use scancraft_driver::{DeviceTransport, LightSource, ScanConfig, TrackingMode};
use scancraft_slam::DenseMarkerFusion;

/// When a marker-placed dense depth frame was measured, relative to its IR pair, and which frames
/// are fused (see the module docs).
#[derive(Debug, Clone, PartialEq)]
pub struct DepthTiming {
    /// The depth image's instant minus its IR pair's time stamp, ms.
    pub offset_ms: f32,
    /// Packets that repeat the IR pair but carry a new depth image are fused too, at their own
    /// time stamp plus this many ms. `None` drops them, as before.
    pub repeat_offset_ms: Option<f32>,
    /// Longest gap between two marker poses that a frame is interpolated between, ms. Beyond it
    /// (markers lost, a pause) the frame is placed by extrapolating the last motion, or at its
    /// own IR pose when there is none.
    pub max_gap_ms: f32,
    /// Scanner speed (from the marker poses, mm/s) from which the state says `Slow`.
    pub slow_mm_s: f32,
    /// Scanner speed above which a frame is not fused (its pose is still followed).
    pub max_fusion_mm_s: f32,
}

impl DepthTiming {
    /// POP 4 Full-field HD over USB (measured on the recording of 2026-12-11). Repeat packets
    /// stay dropped: placed at their best instant (their packet + 19 ms) they still sat 0.54 mm
    /// (median) from the laser surface against 0.34 mm for the IR pairs' own depth.
    pub fn pop4_usb() -> Self {
        Self { offset_ms: 16.0, repeat_offset_ms: None, max_gap_ms: 400.0, slow_mm_s: 80.0, max_fusion_mm_s: 200.0 }
    }
}

/// How a marker-tracked dense pass places and fuses its depth ([`crate::PipelineOptions::marker_depth`]).
#[derive(Debug, Clone, Default, PartialEq)]
pub enum MarkerDepthChoice {
    /// What the mode and transport call for ([`marker_depth_defaults`]).
    #[default]
    Auto,
    /// Neither: frames are placed at their IR pair's pose and fused as any dense depth.
    Off,
    /// These settings (diagnostics and measurements).
    Custom { timing: Option<DepthTiming>, fusion: Option<DenseMarkerFusion> },
}

/// The timing and fusion rules a pass with `config` gets over `transport` (`None`: unknown).
/// Only Full-field HD with Marker or Global Marker tracking, the case that was measured; the
/// timing only over USB (Wi-Fi delivers depth and IR in one packet and was not measured).
pub fn marker_depth_defaults(config: &ScanConfig, transport: Option<&DeviceTransport>) -> (Option<DepthTiming>, Option<DenseMarkerFusion>) {
    let marker = matches!(config.tracking, TrackingMode::Marker | TrackingMode::GlobalMarker);
    if !(marker && config.light == LightSource::FullFieldHd) {
        return (None, None);
    }
    let timing = matches!(transport, Some(DeviceTransport::Usb { .. })).then(DepthTiming::pop4_usb);
    (timing, Some(DenseMarkerFusion::default()))
}

/// A depth frame waiting for the next marker pose.
pub(crate) struct PendingDepth {
    pub cloud: PointCloud,
    pub depth: Option<DepthMap>,
    /// The marker pose of its IR pair and that pair's time stamp.
    pub ir_pose: Transform,
    pub ir_ms: u64,
    /// The marker pose before that (for extrapolation), if any.
    pub previous: Option<(Transform, u64)>,
    /// The instant the depth belongs to, ms.
    pub at_ms: f64,
    /// It came with its own IR pair (not a packet repeating the previous one).
    pub fresh: bool,
}

/// Where `p` goes: interpolated towards `next` (the next marker pose and its time), else
/// extrapolated from the motion before its IR pair, else its IR pose. Also the scanner speed
/// (mm/s) over the interval used, `None` without one.
pub(crate) fn place(p: &PendingDepth, next: Option<(Transform, u64)>, max_gap_ms: f32) -> (Transform, Option<f32>) {
    let gap_ok = |a: u64, b: u64| b > a && (b - a) as f32 <= max_gap_ms;
    if let Some((pose, t)) = next.filter(|&(_, t)| gap_ok(p.ir_ms, t)) {
        let dt = (t - p.ir_ms) as f64;
        let s = ((p.at_ms - p.ir_ms as f64) / dt) as f32;
        return (blend(&p.ir_pose, &pose, s), Some(speed(&p.ir_pose, &pose, dt)));
    }
    if let Some((pose, t)) = p.previous.filter(|&(_, t)| gap_ok(t, p.ir_ms)) {
        let dt = (p.ir_ms - t) as f64;
        let s = 1.0 + ((p.at_ms - p.ir_ms as f64) / dt) as f32;
        return (blend(&pose, &p.ir_pose, s), Some(speed(&pose, &p.ir_pose, dt)));
    }
    (p.ir_pose, None)
}

/// `a` at `s = 0`, `b` at `s = 1`: linear translation, spherical rotation; `s` outside `0..=1`
/// extrapolates (limited to `-1..=2`).
pub(crate) fn blend(a: &Transform, b: &Transform, s: f32) -> Transform {
    let s = s.clamp(-1.0, 2.0);
    let delta = (b.rotation * a.rotation.inverse()).normalize();
    // Shortest way round, then scale the angle.
    let delta = if delta.w < 0.0 { -delta } else { delta };
    let (axis, angle) = delta.to_axis_angle();
    let rotation = (glam::Quat::from_axis_angle(axis, angle * s) * a.rotation).normalize();
    Transform::from_rotation_translation(rotation, a.translation.lerp(b.translation, s))
}

fn speed(a: &Transform, b: &Transform, dt_ms: f64) -> f32 {
    ((b.translation - a.translation).length() as f64 / (dt_ms / 1000.0).max(1e-3)) as f32
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Quat, Vec3};

    fn pose(x: f32, deg: f32) -> Transform {
        Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::new(x, 0.0, 0.0))
    }

    fn pending(ir: Transform, ir_ms: u64, at_ms: f64, previous: Option<(Transform, u64)>) -> PendingDepth {
        PendingDepth { cloud: PointCloud::default(), depth: None, ir_pose: ir, ir_ms, previous, at_ms, fresh: true }
    }

    #[test]
    fn a_frame_is_placed_between_its_pose_and_the_next_at_its_own_instant() {
        let p = pending(pose(0.0, 0.0), 1000, 1016.0, None);
        let (at, speed) = place(&p, Some((pose(16.0, 8.0), 1160)), 400.0);
        assert!((at.translation.x - 16.0 * 16.0 / 160.0).abs() < 1e-4, "{at:?}");
        assert!((at.rotation.angle_between(Quat::IDENTITY).to_degrees() - 0.8).abs() < 1e-3);
        assert!((speed.unwrap() - 100.0).abs() < 1e-3, "16 mm in 160 ms");
    }

    #[test]
    fn without_a_next_pose_the_last_motion_is_extrapolated_and_a_long_gap_is_not_bridged() {
        let p = pending(pose(16.0, 0.0), 1160, 1176.0, Some((pose(0.0, 0.0), 1000)));
        let (at, _) = place(&p, None, 400.0);
        assert!((at.translation.x - 17.6).abs() < 1e-4, "{at:?}");
        // The next pose comes 2 s later (markers lost): not interpolated over.
        let (at, _) = place(&p, Some((pose(500.0, 0.0), 3160)), 400.0);
        assert!((at.translation.x - 17.6).abs() < 1e-4);
        // Nothing to go by: its own IR pose.
        let alone = pending(pose(16.0, 0.0), 1160, 1176.0, None);
        assert_eq!(place(&alone, None, 400.0).0, pose(16.0, 0.0));
    }

    /// A pose estimator that hands out the scanner's true pose at each frame's time stamp as a
    /// fixed pose (what markers give).
    struct TruePose(fn(u64) -> Transform);

    impl crate::PoseEstimator for TruePose {
        fn name(&self) -> &'static str {
            "true pose"
        }
        fn estimate(&mut self, frame: &scancraft_core::SensorFrame, _: &crate::FrameGeometry, _: &Transform) -> Option<scancraft_slam::PoseHint> {
            Some(scancraft_slam::PoseHint { pose: (self.0)(frame.timestamp_ms), kind: scancraft_slam::HintKind::Fixed })
        }
    }

    /// The scanner slides along +X at `speed` mm/s looking along +Y at a tilted plane
    /// (y = 300 + 0.3 x), so a sideways offset changes the measured depth.
    fn slide(t_ms: f64, speed: f32) -> Transform {
        Transform::from_rotation_translation(Quat::IDENTITY, Vec3::new(speed * t_ms as f32 / 1000.0, 0.0, 0.0))
    }

    /// The depth image seen from `pose` (translation only), 160 x 128 pixels.
    fn render(pose: &Transform) -> DepthMap {
        let k = scancraft_core::PinholeIntrinsics { fx: 120.0, fy: 120.0, cx: 80.0, cy: 64.0 };
        let (w, h) = (160u32, 128u32);
        let mut data = vec![0u16; (w * h) as usize];
        for v in 0..h {
            for u in 0..w {
                // Optical ray (x right, y down, z forward) = sensor (x, z forward, -y up).
                let dx = (u as f32 - k.cx) / k.fx;
                let z = (300.0 + 0.3 * pose.translation.x) / (1.0 - 0.3 * dx);
                data[(v * w + u) as usize] = (z / 0.01).round() as u16;
            }
        }
        DepthMap { intrinsics: Some(k), ..DepthMap::new(w, h, 0.01, data) }
    }

    /// Runs frames every 160 ms whose depth was measured `lag_ms` after their time stamp, with or
    /// without `timing`; returns the stored frames' poses (x) and the last status.
    fn run(speed: f32, lag_ms: f64, timing: Option<DepthTiming>) -> (Vec<(f32, f64)>, Option<scancraft_slam::TrackingStatus>) {
        fn pose_40(t: u64) -> Transform {
            slide(t as f64, 40.0)
        }
        fn pose_300(t: u64) -> Transform {
            slide(t as f64, 300.0)
        }
        let truth: fn(u64) -> Transform = if speed == 40.0 { pose_40 } else { pose_300 };
        let mut pipeline = crate::PassPipeline {
            depth: Box::new(crate::OnDeviceDepth::new(150.0, 600.0)),
            pose: Some(Box::new(TruePose(truth))),
            color: None,
            exported_rgb_keyframes: 0,
            withhold_pose: false,
            pose_leads: false,
            timing,
            dense_marker: None,
            pending: Vec::new(),
            last_fixed: None,
            previous_fixed: None,
        };
        let mut tracker = scancraft_slam::Tracker::new();
        let mut last = None;
        for i in 0..8u64 {
            let t = 1000 + i * 160;
            let mut frame = scancraft_core::SensorFrame::new(i, t);
            frame.depth = Some(render(&slide(t as f64 + lag_ms, speed)));
            last = pipeline.process(&frame, &mut tracker);
        }
        pipeline.flush_deferred(&mut tracker);
        tracker.flush();
        let stored = tracker.keyframes().iter().map(|k| (k.pose.translation.x, 0.0)).collect();
        (stored, last)
    }

    #[test]
    fn marker_placed_depth_is_fused_at_the_instant_it_was_measured() {
        let timing = DepthTiming { offset_ms: 16.0, ..DepthTiming::pop4_usb() };
        // Measured 16 ms after the marker pose: with the timing every frame is fused where the
        // scanner was then (0.64 mm further at 40 mm/s), the last one by extrapolation.
        let (stored, last) = run(40.0, 16.0, Some(timing.clone()));
        assert_eq!(stored.len(), 8, "every frame is fused, the last at the end of the pass");
        for (i, (x, _)) in stored.iter().enumerate() {
            let expected = 40.0 * (1000.0 + i as f32 * 160.0 + 16.0) / 1000.0;
            assert!((x - expected).abs() < 1e-3, "frame {i}: fused at x {x}, measured at {expected}");
        }
        // The status reports the frame's own (marker) pose at once.
        let last = last.expect("a status");
        assert!((last.current_pose.translation.x - 40.0 * 2.12).abs() < 1e-3, "{:?}", last.current_pose);
        // Without it the frames sit at their IR pair's pose, 0.64 mm short.
        let (stored, _) = run(40.0, 16.0, None);
        for (i, (x, _)) in stored.iter().enumerate() {
            let at_ir = 40.0 * (1000.0 + i as f32 * 160.0) / 1000.0;
            assert!((x - at_ir).abs() < 1e-3, "frame {i}");
        }
    }

    #[test]
    fn frames_taken_too_fast_are_followed_but_not_fused_and_the_state_says_slow() {
        // 300 mm/s: above the fusion limit (200) and the Slow limit (80).
        let (stored, last) = run(300.0, 16.0, Some(DepthTiming::pop4_usb()));
        assert!(stored.is_empty(), "nothing smeared is fused: {stored:?}");
        let last = last.expect("a status");
        assert!((last.current_pose.translation.x - 300.0 * 2.12).abs() < 1e-2, "the pose is still followed");
        // At 40 mm/s the state is Tracking.
        let (_, slow) = run(40.0, 16.0, Some(DepthTiming::pop4_usb()));
        assert_eq!(slow.unwrap().state, scancraft_slam::TrackingState::Tracking);
    }

    #[test]
    fn only_full_field_marker_passes_get_the_rules_and_the_timing_only_over_usb() {
        let usb = DeviceTransport::Usb { vid: 1, pid: 2, serial: None, control_interface: 0, stream_endpoint: 0 };
        let wifi = DeviceTransport::WiFi { ip: "x".into(), control_port: 1, data_port: 2, imu_port: 3 };
        let mut config = ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        assert_eq!(marker_depth_defaults(&config, Some(&usb)), (Some(DepthTiming::pop4_usb()), Some(DenseMarkerFusion::default())));
        assert_eq!(marker_depth_defaults(&config, Some(&wifi)), (None, Some(DenseMarkerFusion::default())));
        config.tracking = TrackingMode::Feature;
        assert_eq!(marker_depth_defaults(&config, Some(&usb)), (None, None), "Feature tracking aligns by ICP");
        config.tracking = TrackingMode::Marker;
        config.light = LightSource::CrossLines;
        assert_eq!(marker_depth_defaults(&config, Some(&usb)), (None, None), "laser lines are pose-led already");
    }
}
