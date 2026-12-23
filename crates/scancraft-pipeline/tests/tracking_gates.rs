//! Simulator-scene regression tests for registration support, relocalisation and pose-jump gates.
//!
//! Each test uses 640x512 handheld `MockDevice` scenes through `PassPipeline` and `Tracker`:
//! - (a) a sweep that slides off the object so inliers decay to near zero over 5 frames: no fusion
//!   and no keyframes once support falls below the rule-1 limit (Feature and Color, even when RGB
//!   still yields a strong colour hint);
//! - (b) a sparse view of an earlier pose far from the current pose: relocalisation is refused and
//!   cannot be confirmed or fused;
//! - (c) a genuine full-view return after losing tracking: tentatively relocalises without fusing,
//!   then confirms on the next frame at the same pose as before;
//! - (d) a sudden pose jump (> 60 mm within 200 ms): never accepted directly or fused on its first
//!   frame.

use scancraft_core::{SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

fn handheld_config(tracking: TrackingMode) -> ScanConfig {
    ScanConfig {
        light: LightSource::FullFieldHd,
        tracking,
        turntable_mode: TurntableMode::HandheldFreeform,
        color_texture: tracking == TrackingMode::Color,
        ..ScanConfig::default()
    }
}

fn handheld_motion() -> MockMotion {
    MockMotion {
        orbit_step_rad: 0.015,
        period_ms: 50,
        ..MockMotion::default()
    }
}

/// Zeroes depth pixels past `fraction` of the valid column span to simulate the scene sliding out
/// of view over successive frames while keeping real overlapping geometry in the remaining strip.
fn crop_depth_width(frame: &mut SensorFrame, fraction: f32) {
    let Some(depth) = frame.depth.as_mut() else { return };
    let (w, h) = (depth.width, depth.height);
    let mut min_x = w;
    let mut max_x = 0u32;
    for y in 0..h {
        let row = (y * w) as usize;
        for x in 0..w {
            if depth.data[row + x as usize] != 0 {
                min_x = min_x.min(x);
                max_x = max_x.max(x);
            }
        }
    }
    if min_x >= max_x {
        return;
    }
    let span = (max_x - min_x + 1) as f32;
    let keep_end = min_x + (span * fraction).round().max(1.0) as u32;
    for y in 0..h {
        let row = (y * w) as usize;
        for x in keep_end..w {
            depth.data[row + x as usize] = 0;
        }
    }
}

/// Keeps only a small central depth patch (above `MIN_ALIGN_SURFELS = 50`, below `NATIVE_DEPTH_INLIERS = 300`).
fn keep_center_patch(frame: &mut SensorFrame, half_w: u32, half_h: u32) {
    let Some(depth) = frame.depth.as_mut() else { return };
    let (w, h) = (depth.width, depth.height);
    let (cx, cy) = (w / 2, h / 2);
    let (x0, x1) = (cx.saturating_sub(half_w), (cx + half_w).min(w));
    let (y0, y1) = (cy.saturating_sub(half_h), (cy + half_h).min(h));
    for y in 0..h {
        let row = (y * w) as usize;
        for x in 0..w {
            if x < x0 || x >= x1 || y < y0 || y >= y1 {
                depth.data[row + x as usize] = 0;
            }
        }
    }
}

/// Replaces depth with a flat out-of-model wall at 430 mm (forces Lost without being `no_geometry`).
fn flat_wall_depth(frame: &mut SensorFrame, raw_mm_tenths: u16) {
    if let Some(depth) = frame.depth.as_mut() {
        depth.data.fill(raw_mm_tenths);
    }
    frame.color = None;
}

fn check_sweep_off_object(tracking: TrackingMode) {
    let config = handheld_config(tracking);
    let motion = handheld_motion();
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).expect("pipeline");
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
    tracker.report_fusion_frames(true);

    // Establish a normal tracking baseline (> 8 frames so the rolling 35% relative gate is active).
    let mut good_inliers = Vec::new();
    for i in 1..=14u64 {
        let frame = MockDevice::scan_frame(&config, &motion, i);
        let status = pipeline.process(&frame, &mut tracker).expect("geometry");
        assert_ne!(status.state, TrackingState::Lost, "{tracking:?} baseline frame {i}: {status:?}");
        if i > 1 {
            good_inliers.push(status.inliers);
        }
    }
    good_inliers.sort_unstable();
    let median = good_inliers[good_inliers.len() / 2];
    let expected_limit = ((median * 35).div_ceil(100)).max(300);
    assert!(median > 800, "{tracking:?}: expected healthy baseline inliers, got median {median}");

    tracker.flush();
    let _ = tracker.take_frame_fusion();

    // 5-frame sweep sliding off the object: valid depth width shrinks from 28% down to 3%.
    // Keep the full RGB frame intact so Color tracking is also tested when RGB still has features.
    let fractions = [0.28, 0.18, 0.11, 0.06, 0.03];
    let mut rejected = 0usize;
    let mut rejected_frames = Vec::new();
    for (step, &frac) in fractions.iter().enumerate() {
        let idx = 15 + step as u64;
        let mut frame = MockDevice::scan_frame(&config, &motion, idx);
        crop_depth_width(&mut frame, frac);
        let kf_before = tracker.keyframes().len();
        let status = pipeline.process(&frame, &mut tracker).expect("collapsed frame still produces status");
        assert!(status.inliers < expected_limit || step == 0, "{tracking:?} frame {idx}: expected decaying support, got {} (limit {expected_limit})", status.inliers);
        if status.inliers < expected_limit || status.state == TrackingState::Lost {
            assert_eq!(status.state, TrackingState::Lost, "{tracking:?} collapsed frame {idx} (frac {frac}): {status:?}");
            assert!(status.keyframe.is_none(), "{tracking:?} collapsed frame {idx} stored a keyframe");
            assert_eq!(tracker.keyframes().len(), kf_before, "{tracking:?} collapsed frame {idx} grew keyframes");
            rejected += 1;
            rejected_frames.push(idx);
        }
    }
    assert!(rejected >= 4, "{tracking:?}: expected at least 4 of 5 collapsing frames to be rejected, got {rejected}");

    tracker.flush();
    let merges = tracker.take_frame_fusion();
    for &(frame_idx, count) in &merges {
        assert!(!rejected_frames.contains(&frame_idx), "{tracking:?}: rejected frame {frame_idx} fused {count} points");
    }
}

#[test]
fn feature_sweep_sliding_off_object_stops_fusing_and_storing_keyframes() {
    check_sweep_off_object(TrackingMode::Feature);
}

#[test]
fn color_sweep_sliding_off_object_stops_fusing_and_storing_keyframes() {
    check_sweep_off_object(TrackingMode::Color);
}

fn check_sparse_distant_relocation_refused_and_genuine_relock_accepted(tracking: TrackingMode) {
    check_sparse_distant_relocation_after_lost_frames(tracking, 3);
}

/// `lost` frames of a flat wall (the relative support limit expires after 12), then the sparse
/// distant views, then the genuine return.
fn check_sparse_distant_relocation_after_lost_frames(tracking: TrackingMode, lost: u64) {
    let config = handheld_config(tracking);
    let motion = MockMotion {
        orbit_step_rad: 0.025,
        period_ms: 50,
        ..MockMotion::default()
    };
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).expect("pipeline");
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
    tracker.report_fusion_frames(true);

    // Orbit 30 frames (~43 deg, ~200 mm camera travel) so early keyframes are far from the end pose.
    let mut poses: Vec<Transform> = Vec::new();
    for i in 1..=30u64 {
        let frame = MockDevice::scan_frame(&config, &motion, i);
        let status = pipeline.process(&frame, &mut tracker).expect("geometry");
        assert_ne!(status.state, TrackingState::Lost, "{tracking:?} orbit frame {i}: {status:?}");
        poses.push(status.current_pose);
    }
    let far_dist = poses[0].translation.distance(poses[29].translation);
    assert!(far_dist > 150.0, "expected > 150 mm separation between start and end poses, got {far_dist:.1} mm");

    // Lose tracking on a flat wall so tracker is Lost at the far end of the orbit.
    // Use 3 lost frames so the next frame sits on `lost_frames % 3 == 0` (relocalisation attempt).
    for k in 0..lost {
        let mut lost_frame = MockDevice::scan_frame(&config, &motion, 31 + k);
        flat_wall_depth(&mut lost_frame, 4300);
        let status = pipeline.process(&lost_frame, &mut tracker).expect("lost status");
        assert_eq!(status.state, TrackingState::Lost, "{tracking:?} wall frame {k}: {status:?}");
    }
    tracker.flush();
    let _ = tracker.take_frame_fusion();

    // (b) A sparse subset of the distant frame 1 view (and frame 2 right after):
    // ~90-160 registration surfels (> MIN_ALIGN_SURFELS = 50, < 300 and < 35% of median).
    // On dd0e063 this relocalises > 150 mm away and confirms on the next frame.
    let kf_before = tracker.keyframes().len();
    for (offset, src_idx) in [(0u64, 1u64), (1u64, 2u64)] {
        let mut sparse = MockDevice::scan_frame(&config, &motion, src_idx);
        sparse.frame_index = 31 + lost + offset;
        sparse.timestamp_ms = (31 + lost + offset) * motion.period_ms;
        sparse.color = None;
        keep_center_patch(&mut sparse, 36, 36);
        let status = pipeline.process(&sparse, &mut tracker).expect("sparse distant status");
        assert_eq!(status.state, TrackingState::Lost, "{tracking:?} sparse distant frame {offset}: {status:?}");
        assert!(!status.relocalized, "{tracking:?} sparse distant frame {offset} must not relocalise: {status:?}");
        assert!(!tracker.has_unconfirmed(), "{tracking:?} sparse distant frame {offset} left unconfirmed pose");
        assert!(status.keyframe.is_none());
    }
    assert_eq!(tracker.keyframes().len(), kf_before, "{tracking:?}: sparse distant frames stored a keyframe");
    tracker.flush();
    assert!(tracker.take_frame_fusion().is_empty(), "{tracking:?}: sparse distant frames fused points");

    // Advance lost count to the next relocalisation slot (`lost_frames % 3 == 0`).
    let mut next_idx = 33 + lost;
    while tracker.lost_frames() % 3 != 0 {
        let mut lost_frame = MockDevice::scan_frame(&config, &motion, next_idx);
        flat_wall_depth(&mut lost_frame, 4300);
        let _ = pipeline.process(&lost_frame, &mut tracker);
        next_idx += 1;
    }

    // (c) Genuine full-view return to frame 1 (tentative relocalisation, nothing fused) followed by
    // a changed view. Color keeps its second-frame confirmation. Feature
    // needs a keyframe baseline before releasing a held view.
    let mut ret1 = MockDevice::scan_frame(&config, &motion, 1);
    ret1.frame_index = next_idx;
    // Allow time to physically travel the >150 mm back to the start.
    // The short-loss variant used to teleport the scanner in 350 ms.
    ret1.timestamp_ms = (next_idx * motion.period_ms).max(30 * motion.period_ms + 1100);
    let s1 = pipeline.process(&ret1, &mut tracker).expect("return frame 1");
    assert_eq!(s1.state, TrackingState::Lost, "{tracking:?} tentative relock must still report Lost: {s1:?}");
    assert!(s1.relocalized && tracker.has_unconfirmed(), "{tracking:?} genuine return should tentatively relocalise: {s1:?}");
    assert!(s1.keyframe.is_none(), "{tracking:?} tentative relock must not store a keyframe");
    tracker.flush();
    assert!(tracker.take_frame_fusion().is_empty(), "{tracking:?} tentative relock must fuse nothing");

    let mut ret2 = MockDevice::scan_frame(&config, &motion, 2);
    ret2.frame_index = next_idx + 1;
    ret2.timestamp_ms = ret1.timestamp_ms + motion.period_ms;
    let s2 = pipeline.process(&ret2, &mut tracker).expect("return frame 2");
    let (confirmed, expected) = if tracking == TrackingMode::Feature {
        // The camera orbits about the visible surface. At 1.43 degrees
        // the pivot has barely moved and the angular baseline is below 2°.
        assert_eq!(s2.state, TrackingState::Lost);
        assert!(s2.relocalized && tracker.has_unconfirmed());
        tracker.flush();
        assert!(tracker.take_frame_fusion().is_empty());
        let mut ret3 = MockDevice::scan_frame(&config, &motion, 3);
        ret3.frame_index = next_idx + 2;
        ret3.timestamp_ms = ret2.timestamp_ms + motion.period_ms;
        (pipeline.process(&ret3, &mut tracker).expect("return frame 3"), poses[2])
    } else {
        (s2, poses[1])
    };
    assert_ne!(confirmed.state, TrackingState::Lost, "{tracking:?} changed view should confirm relock: {confirmed:?}");
    assert!(!confirmed.relocalized && !tracker.has_unconfirmed(), "{tracking:?} confirmation clears unconfirmed");
    let pos_err = confirmed.current_pose.translation.distance(expected.translation);
    let rot_err = confirmed.current_pose.rotation.angle_between(expected.rotation).to_degrees();
    assert!(pos_err < 1.5 && rot_err < 0.6, "{tracking:?} relock pose mismatch: {pos_err:.2} mm / {rot_err:.2} deg");
}

/// The relative limit has expired after a long lost streak; a re-location far away with the
/// support of the live failure (73 inliers) must still be refused and the genuine return accepted.
#[test]
fn feature_sparse_distant_relocation_is_refused_after_long_lost_streaks() {
    for lost in [12, 60] {
        check_sparse_distant_relocation_after_lost_frames(TrackingMode::Feature, lost);
    }
}

#[test]
fn color_sparse_distant_relocation_is_refused_after_long_lost_streaks() {
    for lost in [30] {
        check_sparse_distant_relocation_after_lost_frames(TrackingMode::Color, lost);
    }
}

#[test]
fn feature_sparse_distant_relocation_refused_and_genuine_relock_accepted() {
    check_sparse_distant_relocation_refused_and_genuine_relock_accepted(TrackingMode::Feature);
}

#[test]
fn color_sparse_distant_relocation_refused_and_genuine_relock_accepted() {
    check_sparse_distant_relocation_refused_and_genuine_relock_accepted(TrackingMode::Color);
}

#[test]
fn fast_pose_jump_is_refused_on_its_first_frame_in_simulator() {
    let config = handheld_config(TrackingMode::Color);
    let motion = MockMotion {
        orbit_step_rad: 0.025,
        period_ms: 50,
        ..MockMotion::default()
    };
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).expect("pipeline");
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
    tracker.report_fusion_frames(true);

    // Orbit 15 frames (~95 mm travel) so frame 4 is ~70 mm (> 60 mm) from frame 15 while still
    // overlapping recent colour keyframes (on dd0e063, colour places the 70 mm jump in 50 ms
    // immediately and stores a keyframe).
    let mut target_pose = Transform::default();
    let mut end_pose = Transform::default();
    for i in 1..=15u64 {
        let frame = MockDevice::scan_frame(&config, &motion, i);
        let status = pipeline.process(&frame, &mut tracker).expect("geometry");
        assert_ne!(status.state, TrackingState::Lost, "frame {i}: {status:?}");
        if i == 4 {
            target_pose = status.current_pose;
        }
        end_pose = status.current_pose;
    }
    let jump_mm = target_pose.translation.distance(end_pose.translation);
    assert!(jump_mm > 65.0, "expected > 65 mm jump, got {jump_mm:.1} mm");
    tracker.flush();
    let _ = tracker.take_frame_fusion();
    let kf_before = tracker.keyframes().len();

    // Jump straight back to frame 4's view in a single 50 ms frame interval (> 60 mm in <= 200 ms).
    let mut jump = MockDevice::scan_frame(&config, &motion, 4);
    jump.frame_index = 16;
    jump.timestamp_ms = 16 * motion.period_ms;
    let status = pipeline.process(&jump, &mut tracker).expect("jump status");
    assert_eq!(status.state, TrackingState::Lost, "fast jump must not be accepted directly: {status:?}");
    assert!(status.keyframe.is_none());
    assert_eq!(tracker.keyframes().len(), kf_before);
    tracker.flush();
    assert!(tracker.take_frame_fusion().is_empty(), "fast jump frame must not fuse");
}

#[test]
fn color_relocation_is_refused_when_rgb_pose_contradicts_geometry() {
    let config = handheld_config(TrackingMode::Color);
    let motion = MockMotion {
        orbit_step_rad: 0.025,
        period_ms: 50,
        ..MockMotion::default()
    };
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).expect("pipeline");
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
    tracker.report_fusion_frames(true);

    for i in 1..=30u64 {
        let frame = MockDevice::scan_frame(&config, &motion, i);
        let status = pipeline.process(&frame, &mut tracker).expect("geometry");
        assert_ne!(status.state, TrackingState::Lost, "frame {i}: {status:?}");
    }
    // Lose tracking for 3 frames so the next frame tries relocalisation.
    for k in 0..3u64 {
        let mut lost = MockDevice::scan_frame(&config, &motion, 31 + k);
        flat_wall_depth(&mut lost, 4300);
        assert_eq!(pipeline.process(&lost, &mut tracker).expect("lost").state, TrackingState::Lost);
    }
    tracker.flush();
    let _ = tracker.take_frame_fusion();
    let kf_before = tracker.keyframes().len();

    // Depth from frame 1 (a genuine geometric view ~200 mm away), paired with RGB from frame 30
    // (which produces a confident colour estimate at frame 30, contradicting frame 1).
    let mut contradictory = MockDevice::scan_frame(&config, &motion, 1);
    let end_frame = MockDevice::scan_frame(&config, &motion, 30);
    contradictory.color = end_frame.color;
    contradictory.frame_index = 34;
    contradictory.timestamp_ms = 34 * motion.period_ms;
    let status = pipeline.process(&contradictory, &mut tracker).expect("contradictory status");
    assert_eq!(status.state, TrackingState::Lost, "contradictory colour/geometry must stay Lost: {status:?}");
    assert!(!status.relocalized && !tracker.has_unconfirmed(), "contradictory colour must refuse relocalisation: {status:?}");
    assert_eq!(tracker.keyframes().len(), kf_before);
    tracker.flush();
    assert!(tracker.take_frame_fusion().is_empty());
}

/// A small part (or a live AI mask on the object, or a turntable crop) leaves a few hundred
/// valid pixels of the 640 x 512 map: the absolute support floor follows what the frame can give.
fn check_small_masked_part_starts_and_tracks(tracking: TrackingMode) {
    let config = handheld_config(tracking);
    let motion = handheld_motion();
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).expect("pipeline");
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
    tracker.report_fusion_frames(true);
    let mut limits = Vec::new();
    for i in 1..=10u64 {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        frame.color = None;
        keep_center_patch(&mut frame, 36, 36);
        let status = pipeline.process(&frame, &mut tracker).expect("masked part status");
        assert_ne!(status.state, TrackingState::Lost, "{tracking:?} masked frame {i}: {status:?}");
        assert!(tracker.has_model(), "{tracking:?} masked frame {i}: the small part starts the model");
        limits.push(tracker.registration_limit());
    }
    assert!(tracker.keyframes().len() >= 2, "{tracking:?}: the small part was tracked and keyframed");
    assert!(limits.iter().all(|&l| l < 300), "{tracking:?}: the floor follows the valid share, not 300: {limits:?}");
}

#[test]
fn feature_small_masked_part_starts_the_model_and_tracks() {
    check_small_masked_part_starts_and_tracks(TrackingMode::Feature);
}
