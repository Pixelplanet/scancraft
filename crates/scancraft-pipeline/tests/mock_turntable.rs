//! Turntable capture on the simulator's turntable scene (`scancraft_driver::mock`): a fixed
//! scanner looking down at a turning turntable with three objects and marker stickers, on a static
//! table. A full turn through `pipeline_for` with Feature and with Marker tracking: the object is
//! tracked (poses follow the turn), fused without smearing, the table is removed, and the IMU
//! (which says the scanner stands still) is not used as a motion prior.
//!
//! `cargo test --release -p scancraft-pipeline --test mock_turntable -- --nocapture`

use glam::{Quat, Vec3};
use scancraft_core::Transform;
use scancraft_driver::mock::{MockDevice, MockMotion, MockSway};
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

struct Run {
    tracked: usize,
    lost: usize,
    skipped: usize,
    max_rot_err_deg: f32,
    max_trans_err_mm: f32,
    /// Max error excluding frames where the truth itself jumped >2 deg since the previous
    /// frame (Step mode's jump frames, whose ICP transient is the tracker's, not the crop's).
    settled_rot_err_deg: f32,
    settled_trans_err_mm: f32,
    final_rot_err_deg: f32,
    final_trans_err_mm: f32,
    final_turn_deg: f32,
    points: Vec<Vec3>,
    region_radius: f32,
    colour: Option<scancraft_pipeline::color::ColourEstimatorStats>,
    region: Option<scancraft_pipeline::TurntableRegion>,
}

/// One turntable pass of `frames` frames; errors are of the tracker's relative pose against the
/// simulator's ground truth (sensor in the turntable frame) from the first tracked frame on.
fn run(tracking: TrackingMode, frames: u64, motion: MockMotion) -> Run {
    run_mode(tracking, frames, motion, TurntableMode::TurntableContinuous)
}

fn run_mode(tracking: TrackingMode, frames: u64, motion: MockMotion, turntable_mode: TurntableMode) -> Run {
    run_blank(tracking, frames, motion, turntable_mode, None)
}

fn run_blank(tracking: TrackingMode, frames: u64, motion: MockMotion, turntable_mode: TurntableMode, blank: Option<(u64, u64)>) -> Run {
    let config = ScanConfig { turntable_mode, tracking, color_texture: false, ..ScanConfig::default() };
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).unwrap();
    assert!(pipeline.depth.sensor_static(), "turntable capture keeps the IMU out of tracking");
    // The simulator's IMU reports the scanner's orientation in the world (identity mounting): a
    // prior from it would hold the pose still while the object turns.
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let (mut tracked, mut lost, mut skipped) = (0, 0, 0);
    let mut first: Option<(Transform, Transform)> = None;
    let (mut max_rot, mut max_trans) = (0.0f32, 0.0f32);
    let (mut settled_rot, mut settled_trans) = (0.0f32, 0.0f32);
    let mut prev_want: Option<Transform> = None;
    let mut recovering = 0usize;
    let mut last = Transform::default();
    let (mut final_rot, mut final_trans) = (0.0f32, 0.0f32);
    for i in 1..=frames {
        if blank.is_some_and(|(a, b)| (a..=b).contains(&i)) {
            continue; // dropped frames never reach the pipeline
        }
        let frame = MockDevice::scan_frame(&config, &motion, i);
        assert!(frame.imu.is_some());
        let Some(status) = pipeline.process(&frame, &mut tracker) else {
            skipped += 1;
            continue;
        };
        if status.state == TrackingState::Lost {
            lost += 1;
            continue;
        }
        tracked += 1;
        let truth = MockDevice::scan_truth(&config, &motion, i);
        let (t0, p0) = *first.get_or_insert((truth, status.current_pose));
        // Both relative to the first tracked frame.
        let want = compose(&t0.inverse(), &truth);
        let got = compose(&p0.inverse(), &status.current_pose);
        max_rot = max_rot.max(want.rotation.angle_between(got.rotation).to_degrees());
        max_trans = max_trans.max((want.translation - got.translation).length());
        let jumped = prev_want.as_ref().is_some_and(|p| compose(&p.inverse(), &want).rotation.angle_between(Quat::IDENTITY).to_degrees() > 2.0);
        if jumped {
            recovering = 3; // the jump frame and the two recovery frames after it
        }
        if !jumped && recovering == 0 {
            settled_rot = settled_rot.max(want.rotation.angle_between(got.rotation).to_degrees());
            settled_trans = settled_trans.max((want.translation - got.translation).length());
        }
        recovering = recovering.saturating_sub(1);
        prev_want = Some(want);
        final_rot = want.rotation.angle_between(got.rotation).to_degrees();
        final_trans = (want.translation - got.translation).length();
        last = got;
    }
    // Fused points in the turntable frame.
    let (t0, p0) = first.expect("tracking started");
    let to_turntable = compose(&t0, &p0.inverse());
    let points = tracker.fused_points().iter().map(|p| to_turntable.transform_point3(Vec3::from(p.position))).collect();
    let final_turn_deg = last.rotation.angle_between(Quat::IDENTITY).to_degrees();
    let region_radius = pipeline.turntable_region().map_or(0.0, |r| r.radius_mm);
    let colour = pipeline.colour_estimator_stats();
    let region = pipeline.turntable_region();
    Run { tracked, lost, skipped, max_rot_err_deg: max_rot, max_trans_err_mm: max_trans, settled_rot_err_deg: settled_rot, settled_trans_err_mm: settled_trans, final_rot_err_deg: final_rot, final_trans_err_mm: final_trans, final_turn_deg, points, region_radius, colour, region }
}

/// The simulator's vase radius at height `z` and angle `angle` (turntable frame; `mock.rs`).
fn vase_radius(z: f32, angle: f32) -> f32 {
    let dz = z - 55.0;
    let contour = 32.0 + 9.0 * (dz * 0.055).cos() - (dz * 0.015).powi(2) * 8.0;
    (contour + 2.5 * (6.0 * angle).sin()).max(14.0)
}

/// On or near the canister or the block (turntable frame), which also reach within 47 mm of the
/// vase axis.
fn near_other_object(p: Vec3) -> bool {
    (p.x - 66.0).hypot(p.y - 14.0) < 25.0 || (p.x + 62.0).hypot(p.y + 14.0) < 30.0
}

/// Distance of a turntable-frame point to the simulator's objects (vase approximated by its
/// bounding radius profile is too coarse, so only the table and the outside are checked).
fn on_static_table(p: Vec3) -> bool {
    p.z < -3.0 || (p.x * p.x + p.y * p.y).sqrt() > 107.0
}

fn check(name: &str, r: &Run, frames: u64, motion: &MockMotion) {
    let turn = (frames - 1) as f32 * motion.turntable_step_rad.to_degrees();
    println!(
        "{name}: {} tracked, {} lost, {} without geometry; pose error max {:.2} deg / {:.2} mm over {turn:.0} deg; {} points, region radius {:.0} mm",
        r.tracked,
        r.lost,
        r.skipped,
        r.max_rot_err_deg,
        r.max_trans_err_mm,
        r.points.len(),
        r.region_radius
    );
    assert!(r.skipped <= 3, "{name}: only the frames that find the table carry no geometry ({})", r.skipped);
    assert!(r.lost * 20 <= frames as usize, "{name}: {} of {frames} frames lost", r.lost);
    assert!(r.max_rot_err_deg < 2.5, "{name}: rotation error {:.2} deg", r.max_rot_err_deg);
    assert!(r.max_trans_err_mm < 8.0, "{name}: translation error {:.2} mm", r.max_trans_err_mm);
    let _ = r.final_turn_deg;
    // Not smeared and the table removed: nothing of the static table, and the object's points
    // stay on the turntable.
    let table = r.points.iter().filter(|p| on_static_table(**p)).count();
    assert!(table * 200 < r.points.len(), "{name}: {table} of {} fused points lie on the static table", r.points.len());
    let disc_top = r.points.iter().filter(|p| p.z.abs() < 1.5).count();
    assert!(disc_top * 20 < r.points.len(), "{name}: the turntable top is removed ({disc_top} of {})", r.points.len());
    assert!(r.points.len() > 20_000, "{name}: {} points", r.points.len());
    // Not smeared: the vase's side lies on the simulator's surface (its radius profile).
    let mut off: Vec<f32> = r.points.iter().filter(|p| (15.0..105.0).contains(&p.z) && (p.x * p.x + p.y * p.y).sqrt() < 47.0 && !near_other_object(**p)).map(|p| ((p.x * p.x + p.y * p.y).sqrt() - vase_radius(p.z, p.y.atan2(p.x))).abs()).collect();
    off.sort_by(f32::total_cmp);
    assert!(off.len() > 2_000, "{name}: {} vase points", off.len());
    let (median, p95) = (off[off.len() / 2], off[off.len() * 95 / 100]);
    println!("{name}: vase side {} points, distance to the true surface median {median:.2} mm, 95 % {p95:.2} mm", off.len());
    assert!(median < 0.5 && p95 < 1.5, "{name}: smeared vase, median {median:.2} mm, 95 % {p95:.2} mm");
}

#[test]
fn a_full_turn_is_tracked_and_fused_with_feature_tracking() {
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), ..MockMotion::default() };
    let frames = 181; // 360 degrees
    let r = run(TrackingMode::Feature, frames, motion);
    check("feature", &r, frames, &motion);
}

/// Azimuthal coverage of the vase side: share of 5-degree azimuth bins (over the full turn)
/// that have a fused point. Needs a point in most bins all round.
fn vase_coverage(r: &Run) -> f32 {
    let mut bins = [false; 72];
    for p in &r.points {
        if (15.0..105.0).contains(&p.z) && (p.x * p.x + p.y * p.y).sqrt() < 47.0 && !near_other_object(*p) {
            let a = p.y.atan2(p.x).to_degrees().rem_euclid(360.0);
            bins[(a / 5.0) as usize % 72] = true;
        }
    }
    bins.iter().filter(|b| **b).count() as f32 / 72.0
}

fn check_coverage(name: &str, r: &Run) {
    let cov = vase_coverage(r);
    println!("{name}: vase azimuthal coverage {:.1} %", cov * 100.0);
    assert!(cov > 0.85, "{name}: vase coverage {cov:.2}");
}

/// Case (b): the turntable turns AND the scanner is held and sways (no markers). Feature
/// tracking must still follow the object, not the static desk/wall.
#[test]
fn feature_tracking_follows_the_object_with_a_held_scanner() {
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), sway: Some(MockSway::default()), ..MockMotion::default() };
    let frames = 181;
    let r = run(TrackingMode::Feature, frames, motion);
    check("feature+held", &r, frames, &motion);
    check_coverage("feature+held", &r);
}

/// Case (a): fixed scanner, turning turntable, Color tracking. Colour features must come
/// from the object, not the static desk that fills most of the image.
#[test]
fn color_tracking_follows_the_object_with_a_fixed_scanner() {
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), ..MockMotion::default() };
    let frames = 181;
    let r = run(TrackingMode::Color, frames, motion);
    check("color", &r, frames, &motion);
    check_coverage("color", &r);
}

/// Case (b) with Color tracking: held, swaying scanner and turning turntable.
#[test]
fn color_tracking_follows_the_object_with_a_held_scanner() {
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), sway: Some(MockSway::default()), ..MockMotion::default() };
    let frames = 181;
    let r = run(TrackingMode::Color, frames, motion);
    check("color+held", &r, frames, &motion);
    check_coverage("color+held", &r);
}

/// Fast sway (about 4 deg of yaw a frame at peak, plus the turntable turn): the reviewer's
/// stress case, where the generous crop radius swept the static wall into the volume and
/// ICP lagged until it diverged (lost from frame 63, fused at wrong poses). With the
/// disc-tight radius the wall stays out and the pass tracks throughout; the transient
/// translation error peaks higher than the gentle tests' bound, so recovery asserts use
/// their own limits plus a settled final pose and no static table fused.
fn fast_sway() -> MockMotion {
    MockMotion { turntable_step_rad: 2.0f32.to_radians(), sway: Some(MockSway { yaw_deg: 30.0, elevation_deg: 10.0, distance_mm: 40.0, period_frames: 45.0 }), ..MockMotion::default() }
}

fn check_recovery(name: &str, r: &Run, frames: u64, max_rot_deg: f32, max_trans_mm: f32) {
    println!("{name}: {} tracked, {} lost, {} without geometry; pose error max {:.2} deg / {:.2} mm, final {:.2} deg / {:.2} mm; {} points", r.tracked, r.lost, r.skipped, r.max_rot_err_deg, r.max_trans_err_mm, r.final_rot_err_deg, r.final_trans_err_mm, r.points.len());
    assert!(r.skipped <= 3, "{name}: only the table-finding frames carry no geometry ({})", r.skipped);
    assert!(r.lost * 20 <= frames as usize, "{name}: {} of {frames} frames lost", r.lost);
    assert!(r.max_rot_err_deg < max_rot_deg, "{name}: rotation error {:.2} deg", r.max_rot_err_deg);
    assert!(r.max_trans_err_mm < max_trans_mm, "{name}: translation error {:.2} mm", r.max_trans_err_mm);
    assert!(r.final_rot_err_deg < 2.5 && r.final_trans_err_mm < 8.0, "{name}: final pose error {:.2} deg / {:.2} mm", r.final_rot_err_deg, r.final_trans_err_mm);
    let table = r.points.iter().filter(|p| on_static_table(**p)).count();
    assert!(table * 200 < r.points.len(), "{name}: {table} of {} fused points lie on the static table", r.points.len());
    assert!(r.points.len() > 20_000, "{name}: {} points", r.points.len());
}

#[test]
fn feature_tracking_recovers_from_a_fast_sway() {
    let frames = 121;
    let r = run(TrackingMode::Feature, frames, fast_sway());
    check_recovery("feature+fast-sway", &r, frames, 2.5, 12.0);
}

#[test]
fn color_tracking_recovers_from_a_fast_sway() {
    let frames = 121;
    let r = run(TrackingMode::Color, frames, fast_sway());
    check_recovery("color+fast-sway", &r, frames, 2.5, 12.0);
    let colour = r.colour.expect("colour estimator stats");
    println!("color+fast-sway colour stats: {colour:?}");
    assert!(colour.handed_prior + colour.handed_fixed > 20, "colour poses were handed to the tracker: {colour:?}");
}

/// Nine dropped frames mid-pass (the scanner delivers nothing — a lost stretch, not a
/// disturbance): the first frame back is placed from the velocity guess nine steps stale,
/// and the pass must settle straight back onto true poses with nothing lost for good and
/// no static table fused. (Pre-fix, the generous crop radius made this diverge for good;
/// the base commit failed it too — the wall band in the crop poisoned re-location.)
#[test]
fn feature_tracking_recovers_from_a_blanked_stretch() {
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), sway: Some(MockSway::default()), ..MockMotion::default() };
    let frames = 121;
    let r = run_blank(TrackingMode::Feature, frames, motion, TurntableMode::TurntableContinuous, Some((60, 68)));
    check_recovery("feature+blanked", &r, frames, 10.0, 45.0);
}

/// Step mode: the turntable stands still and jumps 2.5 degrees every 5 frames. Rotation about
/// the platter axis leaves the capture cylinder unchanged, so the object-frame crop needs no
/// prediction to be exact in that direction. The jump frames themselves carry the ICP
/// transient of a 2.5-degree guess error; the settled
/// frames between jumps must be at true poses with nothing lost and no table fused.
#[test]
fn feature_tracking_follows_a_stepping_turntable() {
    let motion = MockMotion { turntable_step_rad: 0.5f32.to_radians(), turn_every: 5, ..MockMotion::default() };
    let frames = 181;
    let r = run_mode(TrackingMode::Feature, frames, motion, TurntableMode::TurntableStep);
    println!("feature+step: {} tracked, {} lost, settled error {:.2} deg / {:.2} mm, {} points", r.tracked, r.lost, r.settled_rot_err_deg, r.settled_trans_err_mm, r.points.len());
    assert!(r.skipped <= 3, "only the table-finding frames carry no geometry ({})", r.skipped);
    assert!(r.lost * 20 <= frames as usize, "{} of {frames} frames lost", r.lost);
    assert!(r.settled_rot_err_deg < 2.5, "settled rotation error {:.2} deg", r.settled_rot_err_deg);
    assert!(r.settled_trans_err_mm < 8.0, "settled translation error {:.2} mm", r.settled_trans_err_mm);
    let table = r.points.iter().filter(|p| on_static_table(**p)).count();
    assert!(table * 200 < r.points.len(), "{table} of {} fused points lie on the static table", r.points.len());
}

/// The case colour tracking exists for: a rotationally symmetric part (no flutes, nothing
/// else on the turntable) whose material texture turns with it. Geometry cannot see the turn
/// about the axis; colour poses must carry it, and the stats must show they were handed over.
/// The colour pass's pose drifts slowly (measured ~6 deg over a half turn: PnP against
/// keyframes anchored at accepted poses has no absolute spin reference either), so the bound
/// is the carry itself — under 10 deg where the same scene under Feature tracking ends up
/// tens of degrees out — plus no lost frames and no static table fused.
#[test]
fn color_tracking_carries_a_symmetric_textured_object() {
    let motion = MockMotion { turntable_step_rad: 1.0f32.to_radians(), smooth_textured_vase: true, ..MockMotion::default() };
    let frames = 181;
    let r = run(TrackingMode::Color, frames, motion);
    println!("smooth: {} tracked, {} lost, error {:.2} deg / {:.2} mm (final {:.2}/{:.2}), colour {:?}, region {:?}", r.tracked, r.lost, r.max_rot_err_deg, r.max_trans_err_mm, r.final_rot_err_deg, r.final_trans_err_mm, r.colour, r.region);
    assert!(r.skipped <= 3, "only the table-finding frames carry no geometry ({})", r.skipped);
    assert!(r.lost * 20 <= frames as usize, "{} of {frames} frames lost", r.lost);
    assert!(r.max_rot_err_deg < 10.0, "rotation error {:.2} deg", r.max_rot_err_deg);
    assert!(r.max_trans_err_mm < 60.0, "translation error {:.2} mm", r.max_trans_err_mm);
    let table = r.points.iter().filter(|p| on_static_table(**p)).count();
    assert!(table * 200 < r.points.len(), "{table} of {} fused points lie on the static table", r.points.len());
    let colour = r.colour.expect("colour estimator stats");
    assert!(colour.estimates >= 80, "colour produced poses: {colour:?}");
    assert!(colour.handed_prior + colour.handed_fixed >= 80, "colour poses carried the pass: {colour:?}");
    // The same scene with Feature tracking: geometry is blind to the turn, so the pose
    // ends up far from the truth — that is what colour carried it past.
    let f = run(TrackingMode::Feature, frames, motion);
    println!("smooth+feature: {} tracked, {} lost, final error {:.2} deg / {:.2} mm", f.tracked, f.lost, f.final_rot_err_deg, f.final_trans_err_mm);
    assert!(f.final_rot_err_deg > 45.0, "geometry alone must lose the turn (final {:.2} deg)", f.final_rot_err_deg);
}

#[test]
fn a_full_turn_is_tracked_and_fused_with_markers_on_the_turntable() {
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), ..MockMotion::default() };
    let frames = 181;
    let r = run(TrackingMode::Marker, frames, motion);
    check("marker", &r, frames, &motion);
}

#[test]
fn without_turntable_mode_the_static_table_holds_the_pose_still() {
    // The documented failure the turntable mode exists for, on the simulator's scene.
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), ..MockMotion::default() };
    let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
    let handheld = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
    let mut pipeline = scancraft_pipeline::pipeline_for(&handheld, 150.0, 450.0).unwrap();
    let mut tracker = Tracker::new();
    let mut poses = Vec::new();
    for i in 1..=16 {
        if let Some(s) = pipeline.process(&MockDevice::scan_frame(&config, &motion, i), &mut tracker) {
            poses.push(s.current_pose);
        }
    }
    let turned = poses.last().unwrap().rotation.angle_between(poses[0].rotation).to_degrees();
    println!("handheld processing of a turntable pass: turned {turned:.1} deg of 30");
    assert!(turned < 15.0, "turned {turned:.1} deg");
}


/// The POP 4 Full-field preset's depth window (250-500 mm), as the app applies it, with a manual
/// turntable's larger steps. (With the scene at 280 mm instead of 330 the near limit cut the
/// objects and the measured turn came out 3.7 % short: keep the object inside the window.)
#[test]
fn the_full_field_depth_window_and_larger_steps_measure_the_turn() {
    for (deg, voxel) in [(2.5f32, 0.5f32)] {
        let motion = MockMotion { turntable_step_rad: deg.to_radians(), ..MockMotion::default() };
        let frames = (120.0 / deg) as u64 + 3;
        let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, color_texture: false, ..ScanConfig::default() };
        let mut pipeline = scancraft_pipeline::pipeline_for(&config, 250.0, 500.0).unwrap();
        let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: voxel, ..TrackerConfig::default() });
        let mut first = None;
        let mut last = (0u64, Transform::default());
        for i in 1..=frames {
            if let Some(s) = pipeline.process(&MockDevice::scan_frame(&config, &motion, i), &mut tracker) {
                if s.state != TrackingState::Lost {
                    first.get_or_insert((i, s.current_pose));
                    last = (i, s.current_pose);
                }
            }
        }
        let (i0, p0) = first.unwrap();
        let turned = p0.rotation.angle_between(last.1.rotation).to_degrees();
        let truth = (last.0 - i0) as f32 * deg;
        println!("step {deg} voxel {voxel}: turned {turned:.2} of {truth:.2}");
        assert!((turned - truth).abs() < 1.0, "turned {turned:.2} of {truth:.2} deg");
    }
}
