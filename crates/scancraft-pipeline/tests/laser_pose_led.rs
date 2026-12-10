//! Laser-line passes with marker tracking, on the simulator's turntable scene (marker stickers on
//! a turning turntable, rectified IR pair). The laser lines are replaced by a stand-in that gives a
//! few dozen points (too sparse to align, as a laser frame) and, on chosen frames, nothing at all
//! (the line on a dark patch, no plane, plane calibration running).
//!
//! - Frames without line points still reach the marker tracker and the pose is followed, so the
//!   tracker's frame count stays right and a run of such frames does not throw the marker pose
//!   out of its gates (review 2026-12-06 #9).
//! - A frame without a fixed pose says so: `Idle` before the model exists, `Lost` after (it kept
//!   the previous state, so the app said "Tracking" without pose updates; STATUS B2).
//!
//! `cargo test -p scancraft-pipeline --test laser_pose_led`

use scancraft_core::{SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{DepthSource, FrameGeometry};
use scancraft_slam::{Tracker, TrackingState, TrackingStatus};

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

/// Stand-in for the laser lines: ~30 points of the frame's depth (fewer registration voxels than
/// an alignment needs, enough to be fused at a fixed pose); nothing on the frames in `empty`.
struct SparseLines {
    empty: Vec<u64>,
}

impl DepthSource for SparseLines {
    fn name(&self) -> &'static str {
        "laser lines (sparse stand-in)"
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        if self.empty.contains(&frame.frame_index) {
            return None;
        }
        let all = frame.depth.as_ref()?.to_point_cloud(150.0, 450.0);
        let mut cloud = scancraft_core::PointCloud::new();
        for p in all.points.iter().step_by((all.len() / 30).max(1)) {
            cloud.push(p.clone());
        }
        Some(FrameGeometry { cloud, depth: None })
    }

    fn pose_led(&self) -> bool {
        true
    }
}

/// Turntable scene frames, rendered as a marker pass (IR pair) turning `step_deg` per frame.
fn scene(step_deg: f32) -> (ScanConfig, MockMotion) {
    let render = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, tracking: TrackingMode::Marker, color_texture: false, ..ScanConfig::default() };
    (render, MockMotion { turntable_step_rad: step_deg.to_radians(), ..MockMotion::default() })
}

/// A Cross Lines + Marker pipeline with the stand-in lines.
fn pipeline(empty: &[u64]) -> scancraft_pipeline::PassPipeline {
    let config = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker, turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
    let mut p = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).expect("Cross Lines + Marker pipeline");
    assert_eq!(p.depth.name(), "laser lines");
    assert!(p.depth.pose_led(), "laser lines lead with the pose estimator");
    p.depth = Box::new(SparseLines { empty: empty.to_vec() });
    p
}

/// Pose error of `status` against the simulator's truth, relative to frame `first` (mm, deg).
fn error(status: &TrackingStatus, first: &(Transform, Transform), truth: &Transform) -> (f32, f32) {
    let want = compose(&first.0.inverse(), truth);
    let got = compose(&first.1.inverse(), &status.current_pose);
    ((want.translation - got.translation).length(), want.rotation.angle_between(got.rotation).to_degrees())
}

#[test]
fn frames_without_line_points_still_reach_the_marker_tracker_and_follow_its_pose() {
    let (render, motion) = scene(2.5);
    // Frames 5-8 give no line points: before, the marker tracker never saw them, so after the gap
    // its prediction was four steps behind and the pose fell out of its gates.
    let empty = [5, 6, 7, 8];
    let mut p = pipeline(&empty);
    let mut tracker = Tracker::new();
    let mut first: Option<(Transform, Transform)> = None;
    for i in 1..=12u64 {
        let frame = MockDevice::scan_frame(&render, &motion, i);
        let truth = MockDevice::scan_truth(&render, &motion, i);
        let fused_before = tracker.fused_points().len();
        let status = p.process(&frame, &mut tracker).unwrap_or_else(|| panic!("frame {i}: no status (the frame never reached the tracker)"));
        assert_eq!(status.state, TrackingState::Tracking, "frame {i}: {status:?}");
        let first = *first.get_or_insert((truth, status.current_pose));
        let (mm, deg) = error(&status, &first, &truth);
        assert!(mm < 1.5 && deg < 0.5, "frame {i}: pose off by {mm:.2} mm / {deg:.2} deg");
        if empty.contains(&i) {
            tracker.flush();
            assert_eq!(status.keyframe, None, "frame {i}: nothing to keep");
            assert_eq!(tracker.fused_points().len(), fused_before, "frame {i}: a frame without points fuses nothing");
        }
    }
}

#[test]
fn a_laser_frame_without_a_fixed_pose_says_so() {
    let (render, motion) = scene(1.0);
    let mut p = pipeline(&[]);
    let mut tracker = Tracker::new();
    let blank = |mut f: SensorFrame| {
        // No markers in view: the IR pair is dark.
        if let Some(ir) = f.ir.as_mut() {
            ir.left.data.fill(0);
            if let Some(r) = ir.right.as_mut() {
                r.data.fill(0);
            }
        }
        f
    };
    // Before anything was tracked: waiting, not lost.
    let s = p.process(&blank(MockDevice::scan_frame(&render, &motion, 1)), &mut tracker).expect("status");
    assert_eq!(s.state, TrackingState::Idle, "{s:?}");
    for i in 2..=5u64 {
        let s = p.process(&MockDevice::scan_frame(&render, &motion, i), &mut tracker).expect("status");
        if i >= 4 {
            assert_eq!(s.state, TrackingState::Tracking, "frame {i}: {s:?}");
        }
    }
    let pose = tracker.current_pose;
    // Markers out of view with the model started: the frame has no pose, and says so.
    let s = p.process(&blank(MockDevice::scan_frame(&render, &motion, 6)), &mut tracker).expect("status");
    assert_eq!(s.state, TrackingState::Lost, "a frame without a pose must not report Tracking: {s:?}");
    assert_eq!(s.current_pose, pose, "nothing moved the pose");
    // Markers back: tracking again.
    let s = p.process(&MockDevice::scan_frame(&render, &motion, 7), &mut tracker).expect("status");
    assert_eq!(s.state, TrackingState::Tracking, "{s:?}");
}

#[test]
fn a_placed_laser_frame_without_line_points_waits_for_points_not_for_a_pose() {
    // The first frames have markers in view but no line points (plane calibration running on a
    // scanner's first run, the line on a dark patch or out of range). Before the model exists such
    // a frame cannot start it, but it has a pose: the status must not read as "no pose" (the app
    // said "Waiting for markers" while the markers were tracked; review of 2026-12-06).
    let (render, motion) = scene(1.0);
    let empty = [1, 2, 3];
    let mut p = pipeline(&empty);
    let mut tracker = Tracker::new();
    for i in 1..=3u64 {
        let s = p.process(&MockDevice::scan_frame(&render, &motion, i), &mut tracker).expect("status");
        assert_eq!(s.state, TrackingState::Idle, "frame {i}: no model yet: {s:?}");
        assert!(s.pose_without_points, "frame {i}: markers placed the frame, only the points are missing: {s:?}");
        assert_eq!(s.total_points_fused, 0, "frame {i}: nothing to fuse");
    }
    let s = p.process(&MockDevice::scan_frame(&render, &motion, 4), &mut tracker).expect("status");
    assert_eq!(s.state, TrackingState::Tracking, "line points back: the model starts: {s:?}");
    assert!(!s.pose_without_points, "{s:?}");

    // No markers and no points: that is waiting for a pose, not for points.
    let mut p = pipeline(&[1]);
    let mut tracker = Tracker::new();
    let mut f = MockDevice::scan_frame(&render, &motion, 1);
    if let Some(ir) = f.ir.as_mut() {
        ir.left.data.fill(0);
        if let Some(r) = ir.right.as_mut() {
            r.data.fill(0);
        }
    }
    let s = p.process(&f, &mut tracker).expect("status");
    assert_eq!(s.state, TrackingState::Idle, "{s:?}");
    assert!(!s.pose_without_points, "no markers: no pose: {s:?}");
}

#[test]
fn every_posed_frame_is_fused_after_the_pass_end_and_gets_a_smoothed_pose() {
    // Fixed-lag smoothing holds frames back: the pass end must fuse the last ones (one-sided
    // fits), so no frame is lost, and each frame that was tracked gets its smoothed pose (for
    // tracking.csv) even though the live pose stays the raw marker pose.
    let (render, motion) = scene(2.0);
    let mut p = pipeline(&[]);
    let lag = p.pose_smoothing_lag();
    assert!(lag > 0, "the default pipeline smooths pose-led passes");
    let mut tracker = Tracker::new();
    let mut posed = 0usize;
    for i in 1..=24u64 {
        let frame = MockDevice::scan_frame(&render, &motion, i);
        if let Some(s) = p.process(&frame, &mut tracker) {
            assert_eq!(s.state, TrackingState::Tracking, "frame {i}: {s:?}");
            assert!(s.inliers > 0, "frame {i}: the marker quality of the raw pose is reported");
            posed += 1;
        }
    }
    p.finish(&mut tracker);
    let smoothed = p.take_smoothed_poses();
    assert_eq!(smoothed.len(), posed, "every tracked frame got a smoothed pose");
    assert!(smoothed.iter().any(|e| e.window == 2 * lag + 1), "middle frames use the whole window: {:?}", smoothed.iter().map(|e| e.window).collect::<Vec<_>>());
    assert!(smoothed[0].window <= lag + 1, "the first frame is one-sided");
    tracker.flush();
    // Pose-led passes store every fused frame; with the flush at the end none is missing.
    assert_eq!(tracker.keyframes().len(), posed, "the held frames were fused at the pass end");
}
