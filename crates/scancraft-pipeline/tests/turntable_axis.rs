//! Unsupported turntable passes (`NoSupport`): the platter axis fitted from motion, the crop to
//! the volume that turns about it, the one-angle motion model and loop closure
//! (docs/reports/2026-12-20-turntable-axis.md).
//!
//! End to end through `Pipeline` and `Tracker` on the simulator's turntable scene seen from a
//! steep view (65 deg elevation) that the support-plane search refuses, so the pass runs in
//! `NoSupport`: a fixed scanner, a turning platter with the vase / canister / block on it, and a
//! static desk ring around it. Depth noise grows with distance (0.2 mm at 300 mm, 1 mm at
//! 700 mm). The true pose is never fed to the code under test; assertions are against the
//! simulator's truth.
//!
//! `cargo test --release -p scancraft-pipeline --test turntable_axis -- --nocapture`

use glam::{Quat, Vec3};
use scancraft_core::Transform;
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{AxisPhase, TurntableState};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

/// The view the support search refuses: a steep 65 deg elevation (the table normal's component
/// along the sensor's up axis is cos(65 deg) = 0.42 < 0.5, so no support plane qualifies) over a
/// platter floating `platter_height_mm` above the static table, with no wall behind. The table
/// stays in the depth window (150-700 mm): behind a clear depth gap, so the near-layer split
/// can separate the turning assembly from it — and without the crop it would smear.
const STEEP_ELEVATION_DEG: f32 = 65.0;
const PLATTER_HEIGHT_MM: f32 = 220.0;

fn nosupport_motion(step_deg: f32) -> MockMotion {
    MockMotion {
        turntable_step_rad: step_deg.to_radians(),
        platter_height_mm: PLATTER_HEIGHT_MM,
        view_elevation_deg: Some(STEEP_ELEVATION_DEG),
        static_wall: false,
        ..MockMotion::default()
    }
}

fn nosupport_config(tracking: TrackingMode) -> ScanConfig {
    ScanConfig {
        turntable_mode: TurntableMode::TurntableContinuous,
        tracking,
        color_texture: false,
        ..ScanConfig::default()
    }
}

/// Adds deterministic depth noise that grows with distance (0.2 mm at 300 mm, 1 mm at 700 mm)
/// to a frame's depth image, quantised to the depth scale. Never touches poses. The hash mixes
/// the pixel index and the frame index thoroughly: a weak mix (the frame term carrying into the
/// used bits only every ~1.6 frames) freezes the noise per pixel, so static scenery sees the
/// identical error in every frame and the tracker's pose noise stays far below real temporal
/// noise — which hid the axis estimator's noise sensitivity (review finding H3/M5).
fn add_depth_noise(frame: &mut scancraft_core::SensorFrame, frame_index: u64) {
    add_depth_noise_scaled(frame, frame_index, 1.0);
}

/// [`add_depth_noise`] with the sigma multiplied by `scale` (a frame that must fail
/// registration while still carrying alignable geometry).
fn add_depth_noise_scaled(frame: &mut scancraft_core::SensorFrame, frame_index: u64, scale: f32) {
    let Some(depth) = frame.depth.as_mut() else { return };
    let scale_mm = depth.scale_mm;
    for (i, raw) in depth.data.iter_mut().enumerate() {
        if *raw == 0 {
            continue;
        }
        let z = *raw as f32 * scale_mm;
        let sigma = (0.2 + (z - 300.0).max(0.0) * (0.8 / 400.0)).min(1.0) * scale;
        // Deterministic hash noise in [-1, 1], well mixed over pixel and frame.
        let mut h = (i as u64).wrapping_mul(2654435761).wrapping_add(frame_index.wrapping_mul(2246822519));
        h ^= h >> 13;
        h = h.wrapping_mul(0x5bd1e995);
        h ^= h >> 15;
        let n = ((h >> 16) & 0xffff) as f32 / 32768.0 - 1.0;
        let noisy = z + n * sigma;
        *raw = (noisy / scale_mm).round().clamp(1.0, 60000.0) as u16;
    }
}

struct Run {
    tracked: usize,
    lost: usize,
    /// Frames until the axis was accepted (0-based frame index), and until cropping started.
    axis_frame: Option<u64>,
    crop_frame: Option<u64>,
    closures: usize,
    /// Pose error (relative to the first tracked frame) after cropping started: max and final.
    max_rot_err_deg: f32,
    max_trans_err_mm: f32,
    final_rot_err_deg: f32,
    /// Pose error over every accepted frame once the axis was known (a symmetric re-lock would
    /// show up here), and the first frame after a gap that was accepted again.
    max_rot_after_axis_deg: f32,
    resumed_at: Option<u64>,
    /// Fused points in the turntable frame.
    points: Vec<Vec3>,
    fit: Option<scancraft_pipeline::AxisFit>,
    volume: Option<scancraft_pipeline::AxisVolume>,
    /// (truth axis point, truth axis dir) in the tracker's world frame.
    truth_axis: (Vec3, Vec3),
}

fn run(tracking: TrackingMode, frames: u64, motion: MockMotion, gap: Option<(u64, u64)>) -> Run {
    let config = nosupport_config(tracking);
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 700.0).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let (mut tracked, mut lost) = (0usize, 0usize);
    let mut first: Option<(Transform, Transform)> = None;
    let (mut axis_frame, mut crop_frame) = (None, None);
    let (mut max_rot, mut max_trans, mut final_rot) = (0.0f32, 0.0f32, 0.0f32);
    let (mut max_rot_axis, mut resumed_at) = (0.0f32, None);
    let mut closed_pose = None;
    let (mut in_gap, mut awaiting_resume) = (false, false);
    let mut saw_nosupport = false;
    for i in 1..=frames {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        add_depth_noise(&mut frame, i);
        // A bad frame must reach registration and exercise real loss, not
        // just disappear before the tracker sees it. Keep a tiny valid patch.
        let gap_now = gap.is_some_and(|(a, b)| (a..=b).contains(&i));
        if gap_now {
            let d = frame.depth.as_mut().unwrap();
            let width = d.width as usize;
            let height = d.height as usize;
            for (j, z) in d.data.iter_mut().enumerate() {
                if (j % width).abs_diff(width / 2) > 3 || (j / width).abs_diff(height / 2) > 3 {
                    *z = 0;
                }
            }
        }
        if in_gap && !gap_now {
            awaiting_resume = true;
        }
        in_gap = gap_now;
        let Some(status) = pipeline.process(&frame, &mut tracker) else { assert!(!gap_now); continue };
        if let Some(mode) = pipeline.axis_mode() {
            if mode.closures() == 1 && closed_pose.is_none() {
                let k = tracker.keyframes().len()/2;
                closed_pose = Some((k, tracker.keyframes()[k].pose));
            }
            if mode.closures() >= 2 {
                let (k, pose) = closed_pose.unwrap();
                assert_eq!(tracker.keyframes()[k].pose, pose, "second closure moved the first turn");
            }
        }
        if gap_now { assert_eq!(status.state, TrackingState::Lost); }
        if awaiting_resume && status.state != TrackingState::Lost {
            resumed_at = Some(i);
            awaiting_resume = false;
        }
        if pipeline.turntable_state() == Some(TurntableState::NoSupport) {
            saw_nosupport = true;
        }
        let mode = pipeline.axis_mode().expect("axis mode on an eligible pass");
        if axis_frame.is_none() && mode.fit().is_some() {
            axis_frame = Some(i);
        }
        if crop_frame.is_none() && mode.phase() == AxisPhase::Cropping {
            crop_frame = Some(i);
        }
        if status.state == TrackingState::Lost {
            lost += 1;
            continue;
        }
        tracked += 1;
        let truth = MockDevice::scan_truth(&config, &motion, i);
        let (t0, p0) = *first.get_or_insert((truth, status.current_pose));
        let want = compose(&t0.inverse(), &truth);
        let got = compose(&p0.inverse(), &status.current_pose);
        let err = want.rotation.angle_between(got.rotation).to_degrees();
        if crop_frame.is_some() {
            max_rot = max_rot.max(err);
            max_trans = max_trans.max((want.translation - got.translation).length());
        }
        if axis_frame.is_some() {
            max_rot_axis = max_rot_axis.max(err);
        }
        final_rot = err;
    }
    assert!(saw_nosupport, "the steep view must really run in NoSupport");
    let (t0, p0) = first.expect("tracking started");
    let to_turntable = compose(&t0, &p0.inverse());
    // The simulator's platter axis (turntable frame: the z axis through the origin) in the
    // tracker's world frame.
    let inv = to_turntable.inverse();
    let truth_axis = (inv.transform_point3(Vec3::ZERO), (inv.rotation * Vec3::Z).normalize());
    let points = tracker.fused_points().iter().map(|p| to_turntable.transform_point3(Vec3::from(p.position))).collect();
    let mode = pipeline.axis_mode().unwrap();
    Run {
        tracked,
        lost,
        axis_frame,
        crop_frame,
        closures: mode.closures(),
        max_rot_err_deg: max_rot,
        max_trans_err_mm: max_trans,
        final_rot_err_deg: final_rot,
        max_rot_after_axis_deg: max_rot_axis,
        resumed_at,
        points,
        fit: mode.fit(),
        volume: mode.volume(),
        truth_axis,
    }
}

/// Distance between two (nearly parallel) lines given a point and a unit direction each.
fn line_distance(p0: Vec3, d0: Vec3, p1: Vec3, d1: Vec3) -> f32 {
    let n = d0.cross(d1);
    if n.length_squared() < 1e-12 {
        // Parallel: perpendicular distance between the lines.
        let d = p1 - p0;
        return (d - d0 * d.dot(d0)).length();
    }
    ((p1 - p0).dot(n.normalize())).abs()
}

/// The static desk of the turntable scene (turntable frame): below the platter (its bottom is
/// at z = -8, the desk 220 mm below that). Points of the turning assembly itself — platter top
/// and rim, the objects — are at their true position and legitimate.
fn on_static_desk(p: Vec3) -> bool {
    p.z < -12.0
}

/// The simulator's vase radius at height `z` and angle `angle` (turntable frame; `mock.rs`).
fn vase_radius(z: f32, angle: f32) -> f32 {
    let dz = z - 55.0;
    let contour = 32.0 + 9.0 * (dz * 0.055).cos() - (dz * 0.015).powi(2) * 8.0;
    (contour + 2.5 * (6.0 * angle).sin()).max(14.0)
}

#[test]
fn no_support_pass_fits_the_axis_crops_the_desk_and_fuses_the_object() {
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let motion = nosupport_motion(1.5);
        let frames = 150u64; // 225 deg of turn
        let r = run(tracking, frames, motion, None);
        println!(
            "{tracking:?}: {} tracked, {} lost; axis at frame {:?}, cropping at {:?}; fit {:?}; volume {:?}",
            r.tracked, r.lost, r.axis_frame, r.crop_frame, r.fit, r.volume
        );
        // The axis was fitted from motion and the volume derived from the keyframes. The
        // fitted direction's sign is arbitrary (a rotation about +d by -a is the same motion),
        // so the direction is compared up to sign; the position is a line distance.
        let fit = r.fit.expect("the axis is fitted from the accepted poses");
        let dir_err = fit.axis.dir.angle_between(r.truth_axis.1).to_degrees().min(fit.axis.dir.angle_between(-r.truth_axis.1).to_degrees());
        let pos_err = line_distance(fit.axis.point, fit.axis.dir, r.truth_axis.0, r.truth_axis.1);
        println!("{tracking:?}: axis error {:.3} deg, {:.2} mm; residual {:.2} mm, spread {:.2} deg, turn {:.0} deg over {} pairs", dir_err, pos_err, fit.residual_mm, fit.spread_deg, fit.turn_deg, fit.pairs);
        assert!(dir_err < 1.0, "{tracking:?}: axis direction off by {dir_err:.2} deg");
        assert!(pos_err < 2.0, "{tracking:?}: axis position off by {pos_err:.2} mm");
        let volume = r.volume.expect("the capture volume is derived from the keyframes");
        println!("{tracking:?}: volume radius {:.0} mm, bottom {:.0} mm, top {:.0} mm", volume.radius_mm, volume.bottom_mm, volume.top_mm);
        assert!(volume.contains(r.truth_axis.0 + r.truth_axis.1 * 140.0), "insufficient headroom");
        assert!(!volume.contains(r.truth_axis.0 - r.truth_axis.1 * 25.0), "kept the desk side");
        // Poses after cropping started follow the true turn.
        assert!(r.max_rot_err_deg < 1.0, "{tracking:?}: pose error {:.2} deg after cropping", r.max_rot_err_deg);
        // The translation error is the rotation error at the sensor's lever arm (~450 mm from
        // the axis): 1 deg there is ~8 mm, so the bound follows the rotation bound above.
        let trans_limit = if tracking == TrackingMode::Feature { 3.0 } else { 8.0 };
        assert!(r.max_trans_err_mm < trans_limit, "{tracking:?}: pose translation error {:.2} mm after cropping", r.max_trans_err_mm);
        assert!(r.final_rot_err_deg < 1.0, "{tracking:?}: final pose error {:.2} deg", r.final_rot_err_deg);
        // No scenery smear: nothing of the static desk ring in the fused cloud.
        let desk = r.points.iter().filter(|p| on_static_desk(**p)).count();
        println!("{tracking:?}: {} fused points, {desk} on the static desk", r.points.len());
        assert!(r.points.len() > 5_000, "{tracking:?}: {} fused points", r.points.len());
        assert_eq!(desk, 0, "{tracking:?}: {desk} fused points lie on the static desk");
        // The object surface is fused where it truly is: the vase side on its true profile.
        // (r < 38 keeps the filter clear of the block's nearest corner at r ~ 40 and the
        // canister's at r ~ 46; the vase's widest bulge beyond 38 is simply not checked.)
        let mut off: Vec<f32> = r
            .points
            .iter()
            .filter(|p| (20.0..100.0).contains(&p.z) && (p.x * p.x + p.y * p.y).sqrt() < 38.0)
            .map(|p| ((p.x * p.x + p.y * p.y).sqrt() - vase_radius(p.z, p.y.atan2(p.x))).abs())
            .collect();
        off.sort_by(f32::total_cmp);
        assert!(off.len() > 500, "{tracking:?}: {} vase points", off.len());
        let (median, p95) = (off[off.len() / 2], off[off.len() * 95 / 100]);
        println!("{tracking:?}: vase side {} points, distance to truth median {median:.2} mm, 95 % {p95:.2} mm", off.len());
        // Feature poses are near-exact in the simulator; Color's estimator is noisier (its axis
        // fit spread is ~1 deg against Feature's 0.07), which shows as ~0.5-1 mm of surface
        // noise — noise, not smear: 95 % of the surface stays within 2 mm of the truth.
        let median_limit = if tracking == TrackingMode::Feature { 0.5 } else { 1.0 };
        assert!(median < median_limit && p95 < 2.0, "{tracking:?}: smeared vase, median {median:.2} mm, p95 {p95:.2} mm");
    }
}

#[test]
fn supported_handheld_and_marker_passes_never_enter_the_axis_mode() {
    // Supported turntable (the default scene: platter on the table, wall behind, 30 deg view):
    // the support plane is found, the state is Cropped, and the axis mode must stay inert —
    // no fit, no volume, and fusion from the first frames (nothing deferred).
    let config = ScanConfig {
        turntable_mode: TurntableMode::TurntableContinuous,
        tracking: TrackingMode::Feature,
        color_texture: false,
        ..ScanConfig::default()
    };
    let motion = MockMotion { turntable_step_rad: 1.5f32.to_radians(), ..MockMotion::default() };
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let mut saw_cropped = false;
    let mut fused_early = 0usize;
    for i in 1..=40u64 {
        let frame = MockDevice::scan_frame(&config, &motion, i);
        let Some(status) = pipeline.process(&frame, &mut tracker) else { continue };
        assert_ne!(status.state, TrackingState::Lost, "supported pass lost frame {i}");
        saw_cropped |= pipeline.turntable_state() == Some(TurntableState::Cropped);
        if i <= 5 {
            fused_early = fused_early.max(status.total_points_fused);
        }
        let mode = pipeline.axis_mode().expect("eligible config carries the mode");
        assert_eq!(mode.phase(), AxisPhase::Collecting, "frame {i}: axis mode advanced on a supported pass");
        assert!(mode.fit().is_none() && mode.volume().is_none(), "frame {i}: axis mode fitted on a supported pass");
    }
    assert!(saw_cropped, "the default scene must find its support plane");
    assert!(fused_early > 0, "a supported pass must fuse from the first frames (nothing deferred)");

    // Handheld and marker/laser passes are not eligible at all.
    for (mode, tracking, light) in [
        (TurntableMode::HandheldFreeform, TrackingMode::Feature, scancraft_driver::LightSource::FullFieldHd),
        (TurntableMode::TurntableContinuous, TrackingMode::Marker, scancraft_driver::LightSource::FullFieldHd),
        (TurntableMode::TurntableContinuous, TrackingMode::Color, scancraft_driver::LightSource::CrossLines),
    ] {
        let config = ScanConfig { turntable_mode: mode, tracking, light, color_texture: false, ..ScanConfig::default() };
        let Ok(pipeline) = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0) else { continue };
        assert!(pipeline.axis_mode().is_none(), "{mode:?}/{tracking:?}/{light:?} must not carry the axis mode");
    }
}

/// Case (c): a 2 s dropout mid-pass, then return — the pass re-locks on the axis prediction, not
/// on a symmetric view, and no accepted pose ever jumps.
#[test]
fn dropout_and_return_relocks_on_the_axis_without_a_symmetric_jump() {
    let motion = nosupport_motion(1.5);
    let r = run(TrackingMode::Feature, 150, motion, Some((60, 89)));
    println!(
        "dropout: {} tracked, {} lost, resumed at {:?}, max pose error after axis {:.2} deg, final {:.2} deg",
        r.tracked, r.lost, r.resumed_at, r.max_rot_after_axis_deg, r.final_rot_err_deg
    );
    assert!(r.resumed_at.is_some(), "the pass must resume after the dropout");
    let resumed = r.resumed_at.unwrap();
    assert!(resumed <= 93, "re-lock took until frame {resumed}");
    assert!(r.max_rot_after_axis_deg < 1.0, "pose error {:.2} deg after the axis was known (a symmetric re-lock would show ~180)", r.max_rot_after_axis_deg);
    assert!(r.final_rot_err_deg < 1.0, "final pose error {:.2} deg", r.final_rot_err_deg);
    let desk = r.points.iter().filter(|p| on_static_desk(**p)).count();
    assert_eq!(desk, 0, "{desk} fused points on the static desk");
}

/// Case (d): a slow platter (0.3 deg/frame), a fast one (1 deg/frame), and a 2 s stop with a
/// restart stitched from motion segments.
#[test]
fn slow_fast_and_stop_restart_passes_track_the_turn() {
    // Slow: 0.3 deg/frame over 240 frames = 72 deg — enough to fit the axis (30 deg) and derive
    // the volume (60 deg span).
    let slow = run(TrackingMode::Feature, 240, nosupport_motion(0.3), None);
    println!("slow: {} tracked, {} lost, axis at {:?}, crop at {:?}, max err {:.2} deg", slow.tracked, slow.lost, slow.axis_frame, slow.crop_frame, slow.max_rot_err_deg);
    assert!(slow.fit.is_some(), "slow pass: axis never fitted");
    assert!(slow.crop_frame.is_some(), "slow pass: volume never derived");
    assert!(slow.max_rot_err_deg < 1.0, "slow pass: pose error {:.2} deg", slow.max_rot_err_deg);
    assert_eq!(slow.points.iter().filter(|p| on_static_desk(**p)).count(), 0, "slow pass: desk points fused");

    // Fast: 1 deg/frame.
    let fast = run(TrackingMode::Feature, 150, nosupport_motion(1.0), None);
    println!("fast: {} tracked, {} lost, axis at {:?}, crop at {:?}, max err {:.2} deg", fast.tracked, fast.lost, fast.axis_frame, fast.crop_frame, fast.max_rot_err_deg);
    assert!(fast.fit.is_some() && fast.crop_frame.is_some(), "fast pass: axis/volume missing");
    assert!(fast.max_rot_err_deg < 1.0, "fast pass: pose error {:.2} deg", fast.max_rot_err_deg);
    assert_eq!(fast.points.iter().filter(|p| on_static_desk(**p)).count(), 0, "fast pass: desk points fused");

    // Stop and restart: 1.5 deg/frame for 60 frames, standstill for 30 (2 s), then 1.5 deg/frame
    // again, stitched with angle_offset_rad so the scene angle is continuous.
    let config = nosupport_config(TrackingMode::Feature);
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 700.0).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let step = 1.5f32.to_radians();
    let mut first: Option<(Transform, Transform)> = None;
    let (mut max_err, mut stop_err, mut final_err) = (0.0f32, 0.0f32, 0.0f32);
    let (mut tracked, mut lost) = (0usize, 0usize);
    for i in 1..=150u64 {
        let motion = if i <= 60 {
            MockMotion { turntable_step_rad: step, platter_height_mm: PLATTER_HEIGHT_MM, view_elevation_deg: Some(STEEP_ELEVATION_DEG), static_wall: false, ..MockMotion::default() }
        } else if i <= 90 {
            // Standstill: step 0, the offset holds the scene at frame 60's angle, (60-1)*step.
            MockMotion { turntable_step_rad: 0.0, angle_offset_rad: 59.0 * step, platter_height_mm: PLATTER_HEIGHT_MM, view_elevation_deg: Some(STEEP_ELEVATION_DEG), static_wall: false, ..MockMotion::default() }
        } else {
            // Restart: angle(i) = (i-1)*step + offset continues from the held 59*step.
            MockMotion { turntable_step_rad: step, angle_offset_rad: -30.0 * step, platter_height_mm: PLATTER_HEIGHT_MM, view_elevation_deg: Some(STEEP_ELEVATION_DEG), static_wall: false, ..MockMotion::default() }
        };
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        add_depth_noise(&mut frame, i);
        let Some(status) = pipeline.process(&frame, &mut tracker) else { continue };
        if status.state == TrackingState::Lost {
            lost += 1;
            continue;
        }
        tracked += 1;
        let truth = MockDevice::scan_truth(&config, &motion, i);
        let (t0, p0) = *first.get_or_insert((truth, status.current_pose));
        let err = compose(&t0.inverse(), &truth).rotation.angle_between(compose(&p0.inverse(), &status.current_pose).rotation).to_degrees();
        if i > 90 {
            max_err = max_err.max(err);
            final_err = err;
        } else if (61..=90).contains(&i) {
            stop_err = stop_err.max(err);
        }
    }
    println!("stop/restart: {tracked} tracked, {lost} lost, stop err {stop_err:.2} deg, restart max err {max_err:.2} deg, final {final_err:.2} deg");
    assert!(tracked > 120, "stop/restart: only {tracked} frames tracked");
    assert!(stop_err < 1.0, "stop/restart: pose moved {stop_err:.2} deg during the standstill");
    assert!(max_err < 1.0, "stop/restart: pose error {:.2} deg after the restart", max_err);
    assert!(final_err < 1.0, "stop/restart: final pose error {:.2} deg", final_err);
}

/// Which of the truth samples the simulator's own camera sees WELL in the pass: project each
/// sample into every third rendered depth map and compare the measured depth at its own pixel
/// with the sample's depth along the optical axis (+Y in the sensor frame, the mock's depth
/// convention: its rays are (dx, 1, dz), so t is the y-depth). A sample counts as seen only when
/// the match is tight (1.5 mm) in at least two sampled frames — a patch visible for one grazing
/// instant at the silhouette curve yields a pixel or two that no pipeline can be asked to fuse,
/// and a surface the camera never sees (the canister's axis-facing side, hidden behind the vase
/// whenever it faces the camera) cannot be fused by any pipeline at all. Both are excluded from
/// the coverage assert explicitly, not silently passed over.
fn visibility(config: &ScanConfig, motion: &MockMotion, frames: u64, samples: &[Vec3]) -> Vec<Vec<u64>> {
    let mut seen: Vec<Vec<u64>> = vec![Vec::new(); samples.len()];
    for i in (1..=frames).step_by(3) {
        if seen.iter().all(|s| !s.is_empty()) {
            break;
        }
        let inv = MockDevice::scan_truth(config, motion, i).inverse();
        let frame = MockDevice::scan_frame(config, motion, i);
        let Some(depth) = frame.depth else { continue };
        let Some(k) = depth.intrinsics else { continue };
        for (s, q) in samples.iter().enumerate() {
            if seen[s].len() >= 2 {
                continue;
            }
            let p = inv.transform_point3(*q);
            if p.y <= 1.0 {
                continue;
            }
            let (u, v) = ((k.fx * p.x / p.y + k.cx).round() as i32, (k.cy - k.fy * p.z / p.y).round() as i32);
            if u < 0 || v < 0 || u >= depth.width as i32 || v >= depth.height as i32 {
                continue;
            }
            let raw = depth.data[(v as u32 * depth.width + u as u32) as usize];
            if raw == 0 {
                continue;
            }
            if ((raw as f32 * depth.scale_mm) - p.y).abs() < 1.5 {
                seen[s].push(i);
            }
        }
    }
    seen
}

/// Case (b): the round canister off centre and the box are fused where they truly are, and the
/// poses stay within half a degree of the true angle. Coverage is judged only on truth samples
/// the simulator's camera actually sees (see `visibility`).
#[test]
fn round_object_off_centre_and_box_are_covered_within_half_a_degree() {
    let config = nosupport_config(TrackingMode::Feature);
    let motion = nosupport_motion(1.5);
    let frames = 150u64;
    let r = run(TrackingMode::Feature, frames, motion, None);
    println!("coverage: max pose err {:.2} deg, final {:.2} deg, {} fused points", r.max_rot_err_deg, r.final_rot_err_deg, r.points.len());
    assert!(r.max_rot_err_deg < 0.5, "pose error {:.2} deg after cropping", r.max_rot_err_deg);
    assert!(r.final_rot_err_deg < 0.5, "final pose error {:.2} deg", r.final_rot_err_deg);
    let pts = &r.points;
    let nearest = |q: Vec3| pts.iter().map(|p| (*p - q).length()).fold(f32::INFINITY, f32::min);

    // Truth samples on the canister side (centre (66,14), r 21, z 0..76) and the block top face
    // (centre (-62,-14,48), half extents 18x15, yaw 22 deg).
    let mut samples: Vec<(&str, Vec3)> = Vec::new();
    for zi in [20.0f32, 45.0, 70.0] {
        for a in 0..24 {
            let ang = a as f32 * 15.0f32.to_radians();
            samples.push(("canister", Vec3::new(66.0 + 21.0 * ang.cos(), 14.0 + 21.0 * ang.sin(), zi)));
        }
    }
    let (sn, cs) = (22.0f32.to_radians().sin(), 22.0f32.to_radians().cos());
    for u in [-15.0f32, -7.5, 0.0, 7.5, 15.0] {
        for v in [-12.0f32, -6.0, 0.0, 6.0, 12.0] {
            samples.push(("block-top", Vec3::new(-62.0 + cs * u - sn * v, -14.0 + sn * u + cs * v, 48.0)));
        }
    }
    let qs: Vec<Vec3> = samples.iter().map(|(_, q)| *q).collect();
    let seen = visibility(&config, &motion, frames, &qs);
    let (mut vis, mut hit) = (0usize, 0usize);
    let (mut top_vis, mut top_hit) = (0usize, 0usize);
    let mut never = 0usize;
    for ((name, q), s) in samples.iter().zip(seen.iter()) {
        if s.len() < 2 {
            never += 1;
            println!("  not well visible ({} frames): {name} at ({:.1}, {:.1}, {:.1})", s.len(), q.x, q.y, q.z);
            continue;
        }
        vis += 1;
        let d = nearest(*q);
        if d < 2.0 {
            hit += 1;
        } else {
            println!("  MISSING: {name} at ({:.1}, {:.1}, {:.1}) nearest {d:.2} mm, seen in frames {:?}", q.x, q.y, q.z, s);
        }
        if *name == "block-top" {
            top_vis += 1;
            top_hit += (d < 2.0) as usize;
        }
    }
    println!("coverage: {vis}/{}({never} not well visible) truth samples seen by the camera, {hit} of the visible within 2 mm of a fused point", samples.len());
    assert!(vis * 10 >= samples.len() * 6, "only {vis}/{} samples visible — the scene must show the objects", samples.len());
    // The flat top is seen at good incidence (25 deg from its normal at this elevation): every
    // visible sample of it must be fused. The round side is seen at >= 65 deg incidence everywhere
    // at this elevation and its silhouette arcs miss by 2-5 mm — 90 % of the visible side must be
    // fused, and the misses are printed above rather than hidden.
    assert_eq!(top_hit, top_vis, "block top coverage {top_hit}/{top_vis} of the visible samples within 2 mm");
    assert!(top_vis >= 15, "only {top_vis} block-top samples visible");
    assert!(hit * 10 >= vis * 9, "coverage {hit}/{vis} of the visible truth samples within 2 mm");
    assert_eq!(pts.iter().filter(|p| on_static_desk(**p)).count(), 0, "desk points fused");
}

/// Case (e): two full revolutions — the loop closure fires and the second turn lands on the
/// first (no drift accumulates into the fused surface).
#[test]
fn two_revolutions_close_the_loop_and_land_on_the_first_turn() {
    let r = run(TrackingMode::Feature, 500, nosupport_motion(1.5), None);
    println!(
        "two turns: {} tracked, {} lost, closures {}, crop at {:?}, max err {:.2} deg, final {:.2} deg",
        r.tracked, r.lost, r.closures, r.crop_frame, r.max_rot_err_deg, r.final_rot_err_deg
    );
    assert!(r.closures >= 2, "second revolution did not close");
    assert!(r.final_rot_err_deg < 0.5, "final pose error {:.2} deg after two turns", r.final_rot_err_deg);
    assert!(r.max_rot_err_deg < 1.0, "pose error {:.2} deg", r.max_rot_err_deg);
    assert_eq!(r.points.iter().filter(|p| on_static_desk(**p)).count(), 0, "desk points fused");
    // The second revolution must land on the first: the vase side is still on its true profile.
    let mut off: Vec<f32> = r
        .points
        .iter()
        .filter(|p| (20.0..100.0).contains(&p.z) && (p.x * p.x + p.y * p.y).sqrt() < 38.0)
        .map(|p| ((p.x * p.x + p.y * p.y).sqrt() - vase_radius(p.z, p.y.atan2(p.x))).abs())
        .collect();
    off.sort_by(f32::total_cmp);
    let median = off[off.len() / 2];
    println!("two turns: vase side {} points, median distance to truth {median:.2} mm", off.len());
    assert!(median < 0.5, "vase smeared over two turns: median {median:.2} mm");
}

/// Case (f) cost: milliseconds per frame of `Pipeline::process` (registration, tracking, fusion —
/// the tracker is passed in) at live size: 640x512 depth with ~150-250k measured points per
/// cloud. The simulator's raycast render is NOT counted (it is not part of the live pipeline).
/// Prints median / p95 / max; the max is the one-time model rebuild at the frame the volume is
/// derived. No tight assert — this test reports the cost, and fails only on a pathological
/// regression (> 250 ms median).
#[test]
fn axis_mode_cost_per_frame_at_live_size() {
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let config = nosupport_config(tracking);
        let motion = nosupport_motion(1.5);
        let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 700.0).unwrap();
        let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
        let mut times: Vec<f64> = Vec::new();
        let mut clouds: Vec<usize> = Vec::new();
        let mut rebuild_ms = 0.0f64;
        let mut cropped = false;
        for i in 1..=90u64 {
            let mut frame = MockDevice::scan_frame(&config, &motion, i);
            add_depth_noise(&mut frame, i);
            let cloud = frame.depth.as_ref().map_or(0, |d| d.data.iter().filter(|&&v| v > 0).count());
            let t0 = std::time::Instant::now();
            let status = pipeline.process(&frame, &mut tracker);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            if status.is_none() {
                continue;
            }
            if !cropped && pipeline.axis_mode().is_some_and(|m| m.phase() == AxisPhase::Cropping) {
                cropped = true;
                rebuild_ms = ms;
            } else if cropped {
                times.push(ms);
                clouds.push(cloud);
            }
        }
        times.sort_by(f64::total_cmp);
        clouds.sort_unstable();
        let median = times[times.len() / 2];
        let p95 = times[times.len() * 95 / 100];
        let max = times[times.len() - 1];
        println!(
            "{tracking:?}: {} timed frames after cropping, clouds {}..{}k points (median {}k), process median {median:.1} ms, p95 {p95:.1} ms, max {max:.1} ms; one-time rebuild at derivation {rebuild_ms:.1} ms",
            times.len(),
            clouds[0] / 1000,
            clouds[clouds.len() - 1] / 1000,
            clouds[clouds.len() / 2] / 1000
        );
        assert!(median < 250.0, "{tracking:?}: pathological per-frame cost {median:.1} ms");
    }
}

#[test]
fn pending_clouds_never_enter_a_reopened_or_rebuilt_model() {
    let config = nosupport_config(TrackingMode::Feature);
    let motion = nosupport_motion(1.5);
    let mut pipe = scancraft_pipeline::pipeline_for(&config, 150., 700.).unwrap();
    let mut tracker = Tracker::new();
    for i in 1..=12 {
        pipe.process(&MockDevice::scan_frame(&config, &motion, i), &mut tracker);
    }
    assert!(matches!(pipe.turntable_state(), Some(TurntableState::NoSupport)));
    assert!(tracker.keyframes().len() > 2);
    let restored = Tracker::from_keyframes(TrackerConfig::default(), tracker.keyframes().to_vec());
    assert!(restored.fused_points().is_empty(), "reopened deferred scenery");
    tracker.rebuild();
    assert!(tracker.fused_points().is_empty(), "rebuilt deferred scenery");
}

/// Review finding H1: once the capture volume is derived, the crop must live in the STORED
/// keyframes, not only in the live model — otherwise every rebuild without it (a project
/// reopen through `Tracker::from_keyframes`, a discard, a restore) fuses the deferred
/// keyframes' full clouds and the scenery comes back at the object pose.
#[test]
fn rebuilds_after_the_crop_keep_the_scenery_out() {
    let config = nosupport_config(TrackingMode::Feature);
    let motion = nosupport_motion(1.5);
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 700.0).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let mut first: Option<(Transform, Transform)> = None;
    for i in 1..=150u64 {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        add_depth_noise(&mut frame, i);
        let Some(status) = pipeline.process(&frame, &mut tracker) else { continue };
        if status.state == TrackingState::Lost {
            continue;
        }
        let truth = MockDevice::scan_truth(&config, &motion, i);
        first.get_or_insert((truth, status.current_pose));
    }
    assert_eq!(pipeline.axis_mode().unwrap().phase(), AxisPhase::Cropping, "the pass must reach Cropping");
    let (t0, p0) = first.expect("tracking started");
    let to_turntable = compose(&t0, &p0.inverse());
    let desk_count = |t: &Tracker| {
        t.fused_points()
            .iter()
            .filter(|p| to_turntable.transform_point3(Vec3::from(p.position)).z < -12.0)
            .count()
    };
    let live = tracker.fused_points().len();
    assert_eq!(desk_count(&tracker), 0, "live model has desk points");

    // A project reopen rebuilds the model from the saved keyframes with no crop in hand.
    let cfg = TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() };
    let reopened = Tracker::from_keyframes(cfg, tracker.keyframes().to_vec());
    let reopened_points = reopened.fused_points().len();
    let reopened_desk = desk_count(&reopened);
    println!("reopen: live {live} points, reopened {reopened_points} points, {reopened_desk} on the desk");
    assert_eq!(reopened_desk, 0, "reopened model has {reopened_desk} desk points (the crop was not stored)");
    assert_eq!(reopened_points, live);
    assert!(tracker.take_live_batch().0, "missing replacement after crop");

    // Continue, then stop too early to fit another axis. No earlier
    // session may be cropped again or given another raw first view.
    let mut next = scancraft_pipeline::pipeline_for(&config, 150., 700.).unwrap();
    for i in 151..160 {
        next.process(&MockDevice::scan_frame(&config, &motion, i), &mut tracker);
    }
    next.finish_axis(&mut tracker);
    assert_eq!(tracker.fused_points().len(), live);

    // A discard and a restore rebuild the same way.
    let last_id = tracker.keyframes().last().unwrap().id;
    tracker.discard_from(last_id);
    let discarded_desk = desk_count(&tracker);
    println!("discard_from(last): {} points, {discarded_desk} on the desk", tracker.fused_points().len());
    assert_eq!(discarded_desk, 0, "discard rebuild has {discarded_desk} desk points");
    tracker.set_discarded(last_id, false);
    let restored_desk = desk_count(&tracker);
    println!("restore: {} points, {restored_desk} on the desk", tracker.fused_points().len());
    assert_eq!(restored_desk, 0, "restore rebuild has {restored_desk} desk points");
}

/// Small deterministic RNG for the synthetic estimator inputs (no external crates).
struct Lcg(u64);

impl Lcg {
    /// Uniform in [-1, 1).
    fn next_f32(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 33) as f32) / ((1u64 << 31) as f32) - 1.0
    }
}

/// A pose with independent noise: rotation RMS `rot_deg` about a random axis (uniform
/// [-sqrt(3), sqrt(3)] x rho has RMS rho), translation RMS `trans_mm` in a random direction.
fn noisy_pose(rng: &mut Lcg, base: &Transform, rot_deg: f32, trans_mm: f32) -> Transform {
    let v = Vec3::new(rng.next_f32(), rng.next_f32(), rng.next_f32());
    let q = if v.length_squared() > 1e-6 {
        Quat::from_axis_angle(v.normalize(), rot_deg.to_radians() * 1.7320508 * rng.next_f32())
    } else {
        Quat::IDENTITY
    };
    let t = Vec3::new(rng.next_f32(), rng.next_f32(), rng.next_f32()) * (trans_mm * 1.7320508);
    compose(&Transform::from_rotation_translation(q, t), base)
}

/// Review finding H3: the axis estimator must fit under realistic per-frame pose noise. At the
/// owner's slow platter (~0.27 deg/frame) a consecutive pose pair carries ~0.3 deg of signal
/// against the noise, so the screw direction of a consecutive pair is noise; the estimator must
/// use wider baselines. Synthetic input: exact rotation about a known axis plus independent
/// per-frame pose noise (rotation RMS rho, translation RMS coupled at a 450 mm lever arm).
#[test]
fn axis_estimator_fits_under_realistic_pose_noise() {
    let axis = scancraft_slam::TurnAxis { point: Vec3::new(300.0, -200.0, 0.0), dir: Vec3::Z };
    for (rho, max_frames, max_pos_mm) in [(0.02f32, 200u64, 1.0f32), (0.05, 250, 1.5), (0.1, 400, 2.5)] {
        let mut rng = Lcg(0x12345678);
        let mut est = scancraft_pipeline::turntable_axis::AxisEstimator::new();
        let mut fit_at = None;
        for i in 0..max_frames {
            // Translation noise coupled to the rotation noise at a 450 mm lever arm, plus 0.05 mm.
            let trans = rho * (std::f32::consts::PI / 180.0) * 450.0 + 0.05;
            let pose = noisy_pose(&mut rng, &axis.rotation_about(i as f32 * 0.27f32.to_radians()), rho, trans);
            if est.observe(i * 66, pose).is_some() {
                fit_at = Some(i);
                break;
            }
        }
        let fit = est.fit().unwrap_or_else(|| panic!("rho {rho}: no fit within {max_frames} frames (67 deg of turn)"));
        let dir_err = fit.axis.dir.angle_between(Vec3::Z).to_degrees().min(fit.axis.dir.angle_between(-Vec3::Z).to_degrees());
        let pos_err = line_distance(fit.axis.point, fit.axis.dir, axis.point, axis.dir);
        println!("rho {rho}: fit at frame {:?} ({:.0} deg of turn), dir err {dir_err:.3} deg, pos err {pos_err:.2} mm, residual {:.2} mm, spread {:.2} deg, {} pairs", fit_at, fit.turn_deg, fit.residual_mm, fit.spread_deg, fit.pairs);
        assert!(dir_err < 1.0, "rho {rho}: axis direction off by {dir_err:.2} deg");
        assert!(pos_err < max_pos_mm, "rho {rho}: axis position off by {pos_err:.2} mm");
    }
}

/// Review finding M2: a STATIONARY platter's pose jitter must never produce an axis fit. The old
/// gate summed the unsigned pair angles, so anisotropic jitter (mostly about one axis) accumulated
/// into a bogus accepted fit; the signed turn along the fitted direction cancels instead.
#[test]
fn axis_estimator_refuses_a_stationary_platter() {
    // Rock far enough to enter the screw-pair estimator without any net turn.
    let mut rocking = scancraft_pipeline::turntable_axis::AxisEstimator::new();
    for i in 0..50 {
        let q = Quat::from_rotation_z(((i % 2) as f32 * 6.0).to_radians());
        assert!(rocking.observe(i * 100, Transform::from_rotation_translation(q, Vec3::ZERO)).is_none());
    }
    let mut rng = Lcg(0xdeadbeef);
    let mut est = scancraft_pipeline::turntable_axis::AxisEstimator::new();
    for i in 0..2000u64 {
        // Anisotropic jitter: rotation RMS 0.15 deg about z, 0.02 deg about x/y, 0.1 mm translation.
        let q = Quat::from_axis_angle(Vec3::Z, 0.15f32.to_radians() * 1.7320508 * rng.next_f32())
            * Quat::from_axis_angle(Vec3::X, 0.02f32.to_radians() * 1.7320508 * rng.next_f32())
            * Quat::from_axis_angle(Vec3::Y, 0.02f32.to_radians() * 1.7320508 * rng.next_f32());
        let t = Vec3::new(rng.next_f32(), rng.next_f32(), rng.next_f32()) * (0.1 * 1.7320508);
        let pose = Transform::from_rotation_translation(q, t);
        if est.observe(i * 66, pose).is_some() {
            panic!("stationary platter: bogus axis accepted at frame {i}: {:?}", est.fit());
        }
    }
}

/// Review finding M2 (frozen fit): a fit that keeps refusing the motion it was fitted from is
/// dropped and collection restarts — but only while nothing has been fused yet.
#[test]
fn axis_mode_drops_a_fit_that_keeps_refusing_the_motion() {
    use scancraft_pipeline::turntable_axis::MAX_AXIS_REFUSALS;
    let axis = scancraft_slam::TurnAxis { point: Vec3::new(300.0, -200.0, 0.0), dir: Vec3::Z };
    let mut mode = scancraft_pipeline::turntable_axis::AxisMode::new();
    let mut fitted = false;
    for i in 0..200u64 {
        if mode.observe(i * 66, axis.rotation_about(i as f32 * 0.5f32.to_radians())) {
            fitted = true;
            break;
        }
    }
    assert!(fitted, "no fit from clean synthetic turning poses");
    assert_eq!(mode.phase(), AxisPhase::AxisKnown);
    for n in 1..MAX_AXIS_REFUSALS {
        assert!(!mode.observe_axis_refusal(), "fit dropped early at refusal {n}");
        assert!(mode.fit().is_some(), "fit gone before the refusal limit");
    }
    assert!(mode.observe_axis_refusal(), "fit not dropped at the refusal limit");
    assert!(mode.fit().is_none(), "fit still present after the drop");
    assert_eq!(mode.phase(), AxisPhase::Collecting, "phase after the drop");
    // Collection restarts: a fresh fit can be accepted again from new poses.
    let mut refitted = false;
    for i in 200..400u64 {
        if mode.observe(i * 66, axis.rotation_about(i as f32 * 0.5f32.to_radians())) {
            refitted = true;
            break;
        }
    }
    assert!(refitted, "no refit after the drop");
}

/// An unseparated static wall must never be swept into an arc.
#[test]
fn static_wall_timeout_keeps_only_the_first_measurement() {
    let config = nosupport_config(TrackingMode::Feature);
    let motion = MockMotion { static_wall: true, ..nosupport_motion(1.5) };
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 700.0).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let mut first = Vec::new();
    for i in 1..=125u64 {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        frame.timestamp_ms = if i == 125 { 46_000 } else { i * 60 };
        add_depth_noise(&mut frame, i);
        pipeline.process(&frame, &mut tracker);
        if i == 1 {
            first = tracker.keyframes()[0].axis_samples().collect();
        }
        if i == 124 {
            assert!(tracker.fused_points().is_empty(), "a frame counter abandoned a slow pass");
        }
    }
    assert!(pipeline.axis_snapshot());
    tracker.flush();
    let (replace, points) = tracker.take_live_batch();
    assert!(replace && !points.is_empty());
    let mut stored = tracker.keyframes().iter().filter(|k| !k.sensor_points().is_empty());
    let view = stored.next().unwrap();
    assert_eq!(view.pose, Transform::default());
    assert_eq!(view.axis_samples().collect::<Vec<_>>(), first);
    assert!(stored.next().is_none());
    let live = tracker.fused_points().len();
    tracker.rebuild();
    assert_eq!(tracker.fused_points().len(), live);
}

/// Review finding M7: a loop closure must re-pose the stored RGB keyframes too, not only the
/// tracker's keyframes — otherwise the texture stays at the pre-closure poses while the
/// geometry moved (1.2-3.8 deg of drift per revolution is 6-20 mm at a 300 mm radius).
///
/// The test runs a colour pass over two revolutions and, on the frame the closure fires,
/// compares how far the stored poses moved: the RGB keyframes must move with the tracker
/// keyframes (same per-angle distribution), not stay at their capture poses. Before the fix
/// they did not move at all. No drift is injected: on this near-axisymmetric scene an
/// on-axis pose drift is almost unobservable to the closure's alignment (a drifted keyframe
/// cloud lands back on the same surface), so the natural correction is small but nonzero and
/// deterministic — enough to separate "moved with the geometry" from "did not move". The
/// true pose is never fed to the code under test.
/// Rotation angle between two poses in degrees, numerically stable for small angles:
/// `Quat::angle_between` uses an approximate acos whose error near identical quaternions
/// (~7e-4 rad) is larger than the closure corrections measured here.
fn rot_delta_deg(a: &Transform, b: &Transform) -> f32 {
    let d = a.rotation * b.rotation.inverse();
    2.0 * Vec3::new(d.x, d.y, d.z).length().atan2(d.w.abs()).to_degrees()
}

#[test]
fn loop_closure_reposes_the_stored_rgb_keyframes() {
    let config = ScanConfig { color_texture: true, ..nosupport_config(TrackingMode::Feature) };
    let motion = nosupport_motion(1.5);
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 700.0).unwrap();
    let cfg = TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() };
    let mut tracker = Tracker::with_config(cfg);
    let mut result: Option<(f32, f32, u64, usize)> = None;
    for i in 1..=500u64 {
        // Snapshot the stored poses before this frame is processed.
        let snap_rgb: Vec<Transform> = pipeline.rgb_keyframes().iter().map(|k| k.sensor_pose).collect();
        let snap_kf: Vec<(u64, Transform)> = tracker.keyframes().iter().map(|k| (k.id, k.pose)).collect();
        let closures_before = pipeline.axis_mode().map_or(0, |m| m.closures());

        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        add_depth_noise(&mut frame, i);
        let _ = pipeline.process(&frame, &mut tracker);
        let closures_now = pipeline.axis_mode().map_or(0, |m| m.closures());

        if closures_now > closures_before && result.is_none() {
            // The closure fired on this frame: how far did the stored poses move?
            let moved_rgb = pipeline
                .rgb_keyframes()
                .iter()
                .zip(snap_rgb.iter())
                .map(|(k, b)| rot_delta_deg(b, &k.sensor_pose))
                .fold(0.0f32, f32::max);
            let now_kf: std::collections::HashMap<u64, Transform> = tracker.keyframes().iter().map(|k| (k.id, k.pose)).collect();
            let moved_kf = snap_kf
                .iter()
                .filter_map(|(id, b)| now_kf.get(id).map(|p| rot_delta_deg(b, p)))
                .fold(0.0f32, f32::max);
            result = Some((moved_rgb, moved_kf, i, pipeline.rgb_keyframes().len()));
        }
    }
    let (moved_rgb, moved_kf, frame, n_rgb) = result.expect("no loop closure fired over two revolutions");
    println!("closure at frame {frame}: tracker keyframes moved up to {moved_kf:.4} deg, {n_rgb} RGB keyframes up to {moved_rgb:.4} deg");
    assert!(moved_kf > 0.004, "the closure corrected only {moved_kf:.4} deg (nothing measurable to distribute)");
    assert!(
        moved_rgb >= 0.5 * moved_kf,
        "the RGB keyframes moved {moved_rgb:.4} deg while the tracker keyframes moved {moved_kf:.4} deg (M7: the closure must re-pose them too)"
    );
}

#[test]
fn reverse_spin_preserves_headroom_and_long_loss_rejects_twins() {
    let r = run(TrackingMode::Feature, 95, nosupport_motion(-1.5), None);
    let v = r.volume.unwrap();
    let (origin, up) = r.truth_axis;
    assert!(v.contains(origin + up * 140.0), "missing headroom above the part: {v:?}");
    assert!(!v.contains(origin - up * 25.0));
    assert_eq!(r.lost, 0);
    let mut mode = scancraft_pipeline::turntable_axis::AxisMode::new();
    for i in 1..=100 {
        let q = Quat::from_rotation_z((i as f32).to_radians());
        mode.observe(i*100, Transform::from_rotation_translation(q, Vec3::ZERO));
    }
    let before = mode.angle_rad();
    mode.observe(1, Transform::default());
    assert_eq!(mode.angle_rad(), before);
    assert!(mode.model_for(30_000).unwrap().max_recovery_step_deg < 45.);
}

/// A small piece of the part comes into view after the initial volume.
/// Only the depth renderer knows its pose. The pipeline gets raw pixels.
#[test]
fn newly_visible_surface_extends_the_crop() {
    let config = nosupport_config(TrackingMode::Feature);
    let motion = nosupport_motion(1.5);
    let mut pipe = scancraft_pipeline::pipeline_for(&config, 150., 700.).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
    let target = Vec3::new(0., 0., 166.);
    let first = MockDevice::scan_truth(&config, &motion, 1);
    let world = first.inverse().transform_point3(target);
    for i in 1..=90 {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        if i == 60 {
            assert!(!pipe.axis_mode().unwrap().volume().unwrap().contains(world));
        }
        if i >= 60 {
            let camera = MockDevice::scan_truth(&config, &motion, i).inverse();
            let d = frame.depth.as_mut().unwrap();
            let k = d.intrinsics.unwrap();
            for y in -30..=30 {
                for x in -30..=30 {
                    let p = camera.transform_point3(target + Vec3::new(x as f32, y as f32, 0.) * 0.2);
                    let u = (k.cx + k.fx*p.x/p.y).round() as usize;
                    let v = (k.cy - k.fy*p.z/p.y).round() as usize;
                    if u < d.width as usize && v < d.height as usize {
                        d.data[v*d.width as usize+u] = (p.y/d.scale_mm).round() as u16;
                    }
                }
            }
        }
        pipe.process(&frame, &mut tracker);
    }
    assert!(pipe.axis_mode().unwrap().volume().unwrap().contains(world));
    assert!(tracker.fused_points().iter().any(|p| Vec3::from(p.position).distance(world) < 3.));
}

#[test]
fn late_support_retires_deferred_views_before_a_rebuild() {
    let config = nosupport_config(TrackingMode::Feature);
    let mut pipe = scancraft_pipeline::pipeline_for(&config, 150., 450.).unwrap();
    let mut tracker = Tracker::new();
    let mut frame = scancraft_core::SensorFrame::new(1, 66);
    // Flat patch facing the scanner. No horizontal support is visible yet.
    frame.depth = Some(scancraft_core::DepthMap::new(64, 64, 0.1, vec![3000; 4096])
        .with_intrinsics(scancraft_core::PinholeIntrinsics { fx: 100., fy: 100., cx: 32., cy: 32. }));
    pipe.process(&frame, &mut tracker);
    assert_eq!(pipe.turntable_state(), Some(TurntableState::NoSupport));
    assert!(!tracker.keyframes().is_empty());
    for i in 2..=6 {
        pipe.process(&MockDevice::scan_frame(&config, &MockMotion::default(), i), &mut tracker);
    }
    assert_eq!(pipe.turntable_state(), Some(TurntableState::Cropped));
    assert!(tracker.turn_axis_model().is_none());
    let live = tracker.fused_points().len();
    tracker.rebuild();
    assert_eq!(tracker.fused_points().len(), live, "late support left raw scenery behind");
    assert!(pipe.axis_mode().is_none());
}
