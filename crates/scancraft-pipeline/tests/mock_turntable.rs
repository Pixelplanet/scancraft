//! Turntable capture on the simulator's turntable scene (`scancraft_driver::mock`): a fixed
//! scanner looking down at a turning turntable with three objects and marker stickers, on a static
//! table. A full turn through `pipeline_for` with Feature and with Marker tracking: the object is
//! tracked (poses follow the turn), fused without smearing, the table is removed, and the IMU
//! (which says the scanner stands still) is not used as a motion prior.
//!
//! `cargo test --release -p scancraft-pipeline --test mock_turntable -- --nocapture`

use glam::{Quat, Vec2, Vec3};
use scancraft_core::Transform;
use scancraft_driver::mock::{vase_center, MockDevice, MockMotion, MockSway};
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
    /// The simulator's vase centre in the turntable frame ([`vase_center`]).
    vase_centre: Vec2,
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
    let mut bad_fused = Vec::new();
    let mut first_fused_after_gap = None;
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
        assert!(pipeline.depth.sensor_static(), "a confirmed turntable crop keeps the IMU out of tracking");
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
        if blank.is_some() && status.keyframe.is_some() {
            if final_rot >= 2.5 || final_trans >= 8.0 {
                bad_fused.push((i, final_rot, final_trans));
            }
            if blank.is_some_and(|(_, end)| i > end) {
                first_fused_after_gap.get_or_insert(i);
            }
        }
        last = got;
    }
    assert!(bad_fused.is_empty(), "fused frames exceed 2.5 deg / 8 mm: {bad_fused:?}");
    if let Some((_, end)) = blank {
        assert_eq!(first_fused_after_gap, Some(end + 2), "fusion resumes on the next good frame");
    }
    // Fused points in the turntable frame.
    let (t0, p0) = first.expect("tracking started");
    let to_turntable = compose(&t0, &p0.inverse());
    let points = tracker.fused_points().iter().map(|p| to_turntable.transform_point3(Vec3::from(p.position))).collect();
    let final_turn_deg = last.rotation.angle_between(Quat::IDENTITY).to_degrees();
    let region_radius = pipeline.turntable_region().map_or(0.0, |r| r.radius_mm);
    let colour = pipeline.colour_estimator_stats();
    let region = pipeline.turntable_region();
    Run { tracked, lost, skipped, max_rot_err_deg: max_rot, max_trans_err_mm: max_trans, settled_rot_err_deg: settled_rot, settled_trans_err_mm: settled_trans, final_rot_err_deg: final_rot, final_trans_err_mm: final_trans, final_turn_deg, points, region_radius, colour, region, vase_centre: vase_center(&motion) }
}

/// The simulator's vase radius at height `z` and angle `angle` about its own axis
/// (turntable frame; `mock.rs`). The angle is measured about [`vase_center`], so an offset
/// vase is judged about its own axis.
fn vase_radius(z: f32, angle: f32) -> f32 {
    let dz = z - 55.0;
    let contour = 32.0 + 9.0 * (dz * 0.055).cos() - (dz * 0.015).powi(2) * 8.0;
    (contour + 2.5 * (6.0 * angle).sin()).max(14.0)
}

/// Distance of a turntable-frame point from the vase axis and its angle about it. With a zero
/// offset this is bit-identical to the distance and angle about the platter axis.
fn vase_axis(p: Vec3, centre: Vec2) -> (f32, f32) {
    let (dx, dy) = (p.x - centre.x, p.y - centre.y);
    ((dx * dx + dy * dy).sqrt(), dy.atan2(dx))
}

/// On or near the canister or the block, which also reach within 47 mm of the vase axis. They
/// stand at fixed turntable-frame spots and do not move with the vase offset, so this stays in
/// turntable-frame coordinates.
fn near_other_object(p: Vec3) -> bool {
    (p.x - 66.0).hypot(p.y - 14.0) < 25.0 || (p.x + 62.0).hypot(p.y + 14.0) < 30.0
}

/// Distance of a turntable-frame point to the simulator's objects (vase approximated by its
/// bounding radius profile is too coarse, so only the table and the outside are checked).
fn on_static_table(p: Vec3) -> bool {
    p.z < -3.0 || (p.x * p.x + p.y * p.y).sqrt() > 107.0
}

/// On the side of the simulator's turntable disc (radius 105 mm, 8 mm high).
fn on_disc_side(p: Vec3) -> bool {
    (p.x.hypot(p.y) - 105.0).abs() < 2.0 && (-9.0..0.5).contains(&p.z)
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
    // In the marker modes a disc stays in the cloud, side and top (`TurntableRegion::base`): it could
    // be the round foot of a part, and part surface must not be lost (review of 2026-12-23). It turns
    // with the object and is in its place. The other modes still remove it.
    let keeps_disc = r.region.is_some_and(|r| r.base.is_some());
    assert_eq!(keeps_disc, name == "marker", "{name}: {:?}", r.region);
    let side = if keeps_disc { r.points.iter().filter(|p| on_static_table(**p) && on_disc_side(**p)).count() } else { 0 };
    assert!(side * 100 < 3 * r.points.len(), "{name}: {side} of {} fused points lie on the side of the disc", r.points.len());
    let table = r.points.iter().filter(|p| on_static_table(**p)).count() - side;
    assert!(table * 200 < r.points.len(), "{name}: {table} of {} fused points lie on the static table", r.points.len());
    let disc_top = r.points.iter().filter(|p| p.z.abs() < 1.5).count();
    println!("{name}: {disc_top} points on the turntable top, {side} on its side");
    assert!(keeps_disc || disc_top * 20 < r.points.len(), "{name}: the turntable top is removed ({disc_top} of {})", r.points.len());
    assert!(r.points.len() - if keeps_disc { disc_top + side } else { 0 } > 20_000, "{name}: {} points", r.points.len());
    // Not smeared: the vase's side lies on the simulator's surface (its radius profile).
    let mut off: Vec<f32> = r.points.iter().filter(|p| (15.0..105.0).contains(&p.z) && vase_axis(**p, r.vase_centre).0 < 47.0 && !near_other_object(**p)).map(|p| { let (d, a) = vase_axis(*p, r.vase_centre); (d - vase_radius(p.z, a)).abs() }).collect();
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
        let (d, ang) = vase_axis(*p, r.vase_centre);
        if (15.0..105.0).contains(&p.z) && d < 47.0 && !near_other_object(*p) {
            let a = ang.to_degrees().rem_euclid(360.0);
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

#[test]
fn color_tracking_recovers_from_a_blanked_stretch() {
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), sway: Some(MockSway::default()), ..MockMotion::default() };
    let frames = 100;
    let r = run_blank(TrackingMode::Color, frames, motion, TurntableMode::TurntableContinuous, Some((60, 68)));
    check_recovery("color+blanked", &r, frames, 10.0, 45.0);
    let colour = r.colour.unwrap();
    assert!(colour.handed_fixed + colour.handed_prior > 10, "{colour:?}");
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
    println!("smooth: {table} of {} fused points on the static table", r.points.len());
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

/// L1/M2: for 36 frames the depth image is present but unusable (a flat plane at
/// 400 mm filling the window: plenty of points inside the crop, nothing the tracker
/// can align), so it reports Lost and `lost_frames` passes 30 — the widening and
/// dead-reckoning path. When real frames return, recovery must re-locate, confirm
/// and fuse only cropped frames. The fused model is snapshotted a few tracked
/// frames after recovery (later keyframes carve a polluted model clean again, so
/// an end-of-pass check would miss an uncropped confirming frame): settled pose
/// error within the usual limits and no static table in the model at the snapshot.
/// Returns (max lost_frames, lost statuses, settled rotation/translation error,
/// snapshot (fused table, model table, fused total)).
fn run_lost_stretch(motion: MockMotion, settle_frames: usize) -> (usize, usize, f32, f32, (usize, usize, usize)) {
    let stretch_start = 30u64;
    let stretch_end = stretch_start + 36;
    let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, tracking: TrackingMode::Feature, color_texture: false, ..ScanConfig::default() };
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let mut first_pair = None;
    let mut max_lost = 0usize;
    let mut lost_statuses = 0usize;
    let (mut pose_rot, mut pose_trans) = (0.0f32, 0.0f32);
    let mut recovered = 0usize;
    let mut snapshot: Option<(usize, usize, usize)> = None;
    for i in 1..=120u64 {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        if (stretch_start + 1..=stretch_end).contains(&i) {
            // Depth present but unusable: a flat plane filling the image at 400 mm. The
            // crop keeps a dense disc of plane points, but no pose aligns a plane disc to
            // the object model (inlier ratio and visibility conflict both refuse it), so
            // the tracker reports Lost.
            let d = frame.depth.as_mut().unwrap();
            for px in d.data.iter_mut() {
                *px = 4000;
            }
        }
        let Some(status) = pipeline.process(&frame, &mut tracker) else { continue };
        max_lost = max_lost.max(tracker.lost_frames());
        if status.state == TrackingState::Lost {
            lost_statuses += 1;
            continue;
        }
        let truth = MockDevice::scan_truth(&config, &motion, i);
        let (t0, p0) = *first_pair.get_or_insert((truth, status.current_pose));
        let want = compose(&t0.inverse(), &truth);
        let got = compose(&p0.inverse(), &status.current_pose);
        pose_rot = want.rotation.angle_between(got.rotation).to_degrees();
        pose_trans = (want.translation - got.translation).length();
        if i > stretch_end {
            if status.keyframe.is_some() {
                assert!(pose_rot < 2.5 && pose_trans < 8.0,
                    "fused recovery frame {i}: {pose_rot:.2} deg / {pose_trans:.2} mm");
            }
            recovered += 1;
            if recovered == settle_frames {
                // Wait until the background fusion merges land (the fused count stops
                // changing), then snapshot the model as it stands. Condition-based,
                // not a fixed sleep (review L9, run 2).
                let mut last_len = usize::MAX;
                let mut stable = 0;
                for _ in 0..100 {
                    let len = tracker.fused_points().len();
                    if len == last_len && len > 0 {
                        stable += 1;
                        if stable >= 3 {
                            break;
                        }
                    } else {
                        stable = 0;
                        last_len = len;
                    }
                    std::thread::sleep(std::time::Duration::from_millis(50));
                }
                let to_turntable = compose(&t0, &p0.inverse());
                let points: Vec<Vec3> = tracker.fused_points().iter().map(|p| to_turntable.transform_point3(Vec3::from(p.position))).collect();
                let model: Vec<Vec3> = tracker.model_points().iter().map(|(p, _)| to_turntable.transform_point3(*p)).collect();
                snapshot = Some((
                    points.iter().filter(|p| on_static_table(**p)).count(),
                    model.iter().filter(|p| on_static_table(**p)).count(),
                    points.len(),
                ));
                break;
            }
        }
    }
    println!("lost-stretch: max lost_frames {max_lost}, lost statuses {lost_statuses}, pose {pose_rot:.2} deg / {pose_trans:.2} mm, snapshot (fused table, model table, fused) {snapshot:?}");
    (max_lost, lost_statuses, pose_rot, pose_trans, snapshot.expect("recovered and snapshotted"))
}

fn check_lost_stretch(name: &str, r: (usize, usize, f32, f32, (usize, usize, usize))) {
    let (max_lost, lost_statuses, pose_rot, pose_trans, (fused_table, model_table, fused_total)) = r;
    assert!(max_lost >= 30, "{name}: the lost path past 30 frames must be reached, got {max_lost}");
    assert!(lost_statuses >= 30, "{name}: tracker reported Lost for the stretch: {lost_statuses}");
    assert!(pose_rot < 2.5 && pose_trans < 8.0, "{name}: settled pose error {pose_rot:.2} deg / {pose_trans:.2} mm");
    assert!(fused_total > 5_000, "{name}: recovered pass fused the object: {fused_total}");
    assert!(fused_table < 20 && model_table < 20, "{name}: uncropped confirming frame fused the static scene: fused {fused_table}, model {model_table} of {fused_total}");
}

#[test]
fn feature_tracking_recovers_from_a_lost_stretch_with_depth_present() {
    // Fixed scanner at 0.5 deg/frame: dead reckoning is then the exact turntable
    // rotation, and re-location seeds (keyframes up to the stretch) land within a few
    // degrees of the truth — inside the correct flute basin (the vase flutes repeat
    // every 60 deg, so a seed >30 deg out can lock a period off).
    let motion = MockMotion { turntable_step_rad: 0.5f32.to_radians(), ..MockMotion::default() };
    check_lost_stretch("lost-stretch", run_lost_stretch(motion, 8));
}

/// Review M4 (run 2): the same long loss with a moving (swaying, held) scanner —
/// dead reckoning is no longer exact, so the late-loss crop must widen with the
/// reckoned step instead of tightening to a fixed +30 mm, and recovery must still
/// re-locate and fuse only cropped frames.
#[test]
fn feature_tracking_recovers_from_a_lost_stretch_with_a_moving_scanner() {
    // A scanner orbiting at a constant ~0.3 deg/frame (sway period stretched so the
    // sine is effectively linear over the pass, amplitude in degrees = velocity x
    // period / 360): dead reckoning of the crop is then exact for the orbit, but
    // only if the crop follows the reckoned pose and widens with the step.
    let motion = MockMotion { turntable_step_rad: 0.5f32.to_radians(), sway: Some(MockSway { yaw_deg: 172.0, elevation_deg: 0.0, distance_mm: 0.0, period_frames: 3600.0 }), ..MockMotion::default() };
    check_lost_stretch("moving-lost-stretch", run_lost_stretch(motion, 12));
}

#[test]
fn a_full_turn_is_tracked_and_fused_with_markers_on_the_turntable() {
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), ..MockMotion::default() };
    let frames = 181;
    let r = run(TrackingMode::Marker, frames, motion);
    check("marker", &r, frames, &motion);
}

/// The disc stays in the model of a marker pass, and it looks the same at every angle. A frame without
/// a known marker is dropped, not placed by its shape; the next one with markers goes on.
#[test]
fn a_frame_without_markers_is_not_placed_on_the_kept_disc() {
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), ..MockMotion::default() };
    let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, tracking: TrackingMode::Marker, color_texture: false, ..ScanConfig::default() };
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    for i in 1..=40 {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        let blind = i == 30;
        if blind {
            let ir = frame.ir.as_mut().expect("an IR pair");
            ir.left.data.fill(0);
            ir.right.as_mut().expect("the right image").data.fill(0);
        }
        let status = pipeline.process(&frame, &mut tracker);
        if i > 10 {
            assert!(pipeline.turntable_region().is_some_and(|r| r.base.is_some()), "the disc is kept, or this is no test");
            let status = status.expect("a status");
            assert_eq!(status.state == TrackingState::Lost, blind, "frame {i}: {status:?}");
            assert!(!blind || status.keyframe.is_none());
        }
    }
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

#[test]
fn table_free_feature_and_color_follow_the_same_poses_as_handheld() {
    use scancraft_core::{ImuSample, SensorFrame};

    let frames: Vec<_> = (0..12).map(|i| {
        let ts = i * 66;
        let mut view = MockDevice::render_synthetic_frame(320, 256, i as f32 * 0.02, ts);
        // Keep the simulated objects and remove the table and platter from the depth view.
        let k = view.depth.intrinsics.unwrap();
        for (i, raw) in view.depth.data.iter_mut().enumerate() {
            let z = f32::from(*raw) * view.depth.scale_mm;
            let (x, y) = (i as u32 % view.depth.width, i as u32 / view.depth.width);
            let sensor = Vec3::new((x as f32 - k.cx) / k.fx, 1.0, -(y as f32 - k.cy) / k.fy) * z;
            if view.sensor_pose.transform_point3(sensor).z < 3.0 {
                *raw = 0;
            }
        }
        let mut frame = SensorFrame::new(i, ts);
        frame.depth = Some(view.depth);
        frame.color = Some(view.color);
        frame.imu = Some(ImuSample { timestamp_ms: ts, orientation: view.sensor_pose.rotation, ..Default::default() });
        frame
    }).collect();
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let config = ScanConfig { tracking, ..ScanConfig::default() };
        let mut handheld = scancraft_pipeline::pipeline_for(&config, 150.0, 600.0).unwrap();
        let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..config };
        let mut turntable = scancraft_pipeline::pipeline_for(&config, 150.0, 600.0).unwrap();
        // Match the POP 4 firmware, which supplies no active IMU prior.
        let tracker = Tracker::new;
        let (mut h, mut t) = (tracker(), tracker());
        let preparer = turntable.preparer(false).expect("on-device depth preparer");
        let mut tracked = 0;
        for frame in &frames {
            let expected = handheld.process(frame, &mut h).expect("handheld frame");
            let prepared = preparer.prepare(frame).expect("prepared depth");
            let actual = turntable.process_prepared(frame, prepared, &mut t).expect("turntable fallback from the first frame");
            assert!(turntable.turntable_region().is_none(), "{tracking:?}, frame {}", frame.frame_index);
            assert!(!turntable.selects_volume());
            assert_eq!(actual.state, expected.state, "{tracking:?}, frame {}", frame.frame_index);
            assert_eq!(actual.keyframe, expected.keyframe);
            assert!(actual.current_pose.rotation.abs_diff_eq(expected.current_pose.rotation, 1e-6));
            assert!(actual.current_pose.translation.abs_diff_eq(expected.current_pose.translation, 1e-5));
            tracked += usize::from(actual.state != TrackingState::Lost);
        }
        assert!(tracked >= 8, "{tracking:?}: {tracked} tracked frames");
        assert!(h.current_pose.translation.length() > 2.0, "{tracking:?}: expected scanner motion");
    }
}

/// Continue Pass on the default turntable scene (window 250-500 mm, Feature tracking, 150 frames):
/// at places 100, 111, 112 and 113 a fresh platter detection took a plane ~8 mm lower (offset -217
/// instead of -209), cutting the frame differently so no frame was ever placed. Using the pass's
/// own platter (measured from its stored views when not handed in) places every one of them, and
/// once placed keeps the pass's platter height.
#[test]
fn continue_pass_on_turntable_places_frames_where_fresh_detection_picks_the_table() {
    let config = ScanConfig {
        turntable_mode: TurntableMode::TurntableContinuous,
        tracking: TrackingMode::Feature,
        color_texture: false,
        ..ScanConfig::default()
    };
    let motion = MockMotion::default();
    let mut first_pipeline = scancraft_pipeline::pipeline_for(&config, 250.0, 500.0).unwrap();
    let tracker_cfg = TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() };
    let mut first_tracker = Tracker::with_config(tracker_cfg.clone());
    let mut t0 = None;
    for i in 1..=150u64 {
        let frame = MockDevice::scan_frame(&config, &motion, i);
        let status = first_pipeline.process(&frame, &mut first_tracker).expect("frame with depth");
        if status.state != TrackingState::Lost && t0.is_none() {
            t0 = Some((MockDevice::scan_truth(&config, &motion, i), status.current_pose));
        }
    }
    let (truth0, pose0) = t0.expect("first pass tracked");
    let first_region = first_pipeline.turntable_region().expect("first pass found platter");
    let pass_region = first_pipeline.turntable_object_region().expect("first pass anchored platter");
    let stored: Vec<_> = first_tracker.keyframes().iter().map(|k| k.to_data()).collect();

    for known in [true, false] {
        for start in [50u64, 100, 111, 112, 113] {
            let mut tracker = Tracker::from_keyframes(
                tracker_cfg.clone(),
                stored.iter().cloned().map(scancraft_slam::Keyframe::from_data).collect(),
            );
            assert!(tracker.begin_locating());
            let mut options = scancraft_pipeline::PipelineOptions::default();
            if known {
                options.turntable_pass_region = Some(pass_region);
            }
            let mut pipeline = scancraft_pipeline::pipeline_with(&config, 250.0, 500.0, &options).unwrap();
            pipeline.start_locating(&tracker);
            let mut placed = None;
            for step in 0..24u64 {
                let idx = start + step;
                let mut frame = MockDevice::scan_frame(&config, &motion, idx);
                frame.frame_index = step + 1;
                frame.timestamp_ms = (step + 1) * motion.period_ms;
                let Some(status) = pipeline.process(&frame, &mut tracker) else { continue };
                if status.state != TrackingState::Lost {
                    let truth = MockDevice::scan_truth(&config, &motion, idx);
                    let want = compose(&truth0.inverse(), &truth);
                    let got = compose(&pose0.inverse(), &status.current_pose);
                    let rot_err = want.rotation.angle_between(got.rotation).to_degrees();
                    let trans_err = (want.translation - got.translation).length();
                    placed = Some((step, rot_err, trans_err, pipeline.turntable_region()));
                    break;
                }
            }
            let (step, rot_err, trans_err, reg) = placed.unwrap_or_else(|| {
                panic!(
                    "known={known}, place {start}: never placed (region {:?}, loss {:?})",
                    pipeline.turntable_region(),
                    tracker.last_fit().loss_reason,
                )
            });
            assert!(rot_err < 3.0 && trans_err < 10.0, "known={known}, place {start} (step {step}): {rot_err:.2} deg / {trans_err:.2} mm");
            let reg = reg.expect("continued pass has platter region");
            let dh = (reg.offset - first_region.offset).abs();
            assert!(dh < 2.5, "known={known}, place {start}: platter offset {:.1} vs pass {:.1} (diff {dh:.1} mm)", reg.offset, first_region.offset);
        }
    }
}

/// When the scanner or the platter really changed between sessions (different distance, or a
/// different platter height), Continue Pass stays on its own detection and still places frames.
#[test]
fn continue_pass_on_changed_platter_stays_on_own_detection() {
    let config = ScanConfig {
        turntable_mode: TurntableMode::TurntableContinuous,
        tracking: TrackingMode::Feature,
        color_texture: false,
        ..ScanConfig::default()
    };
    let motion = MockMotion::default();
    let mut first_pipeline = scancraft_pipeline::pipeline_for(&config, 250.0, 500.0).unwrap();
    let tracker_cfg = TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() };
    let mut first_tracker = Tracker::with_config(tracker_cfg.clone());
    let mut t0 = None;
    for i in 1..=150u64 {
        let frame = MockDevice::scan_frame(&config, &motion, i);
        let status = first_pipeline.process(&frame, &mut first_tracker).expect("frame with depth");
        if status.state != TrackingState::Lost && t0.is_none() {
            t0 = Some((MockDevice::scan_truth(&config, &motion, i), status.current_pose));
        }
    }
    let (truth0, pose0) = t0.expect("first pass tracked");
    let pass_region = first_pipeline.turntable_object_region().expect("first pass anchored platter");
    let stored: Vec<_> = first_tracker.keyframes().iter().map(|k| k.to_data()).collect();

    // Case 1: scanner moved farther from the turntable (370 mm instead of 330 mm).
    let moved_scanner = MockMotion { camera_distance_mm: Some(370.0), ..motion };
    {
        let mut tracker = Tracker::from_keyframes(
            tracker_cfg.clone(),
            stored.iter().cloned().map(scancraft_slam::Keyframe::from_data).collect(),
        );
        assert!(tracker.begin_locating());
        let options = scancraft_pipeline::PipelineOptions { turntable_pass_region: Some(pass_region), ..Default::default() };
        let mut pipeline = scancraft_pipeline::pipeline_with(&config, 250.0, 500.0, &options).unwrap();
        pipeline.start_locating(&tracker);
        let mut placed = None;
        for step in 0..20u64 {
            let idx = 50 + step;
            let mut frame = MockDevice::scan_frame(&config, &moved_scanner, idx);
            frame.frame_index = step + 1;
            frame.timestamp_ms = (step + 1) * moved_scanner.period_ms;
            let Some(status) = pipeline.process(&frame, &mut tracker) else { continue };
            if status.state != TrackingState::Lost {
                let truth = MockDevice::scan_truth(&config, &moved_scanner, idx);
                let want = compose(&truth0.inverse(), &truth);
                let got = compose(&pose0.inverse(), &status.current_pose);
                placed = Some((want.rotation.angle_between(got.rotation).to_degrees(), (want.translation - got.translation).length()));
                break;
            }
        }
        let (rot_err, trans_err) = placed.expect("moved scanner placed");
        assert!(rot_err < 3.0 && trans_err < 10.0, "moved scanner: {rot_err:.2} deg / {trans_err:.2} mm");
    }

    // Case 2: pass_region claims a platter 20 mm lower than the actual scene (simulating a
    // genuinely raised platter in session 2): own detection wins and stays on the higher platter.
    {
        let mut lower_pass = pass_region;
        lower_pass.offset -= 20.0;
        lower_pass.center -= lower_pass.normal * 20.0;
        let mut tracker = Tracker::from_keyframes(
            tracker_cfg,
            stored.iter().cloned().map(scancraft_slam::Keyframe::from_data).collect(),
        );
        assert!(tracker.begin_locating());
        let options = scancraft_pipeline::PipelineOptions { turntable_pass_region: Some(lower_pass), ..Default::default() };
        let mut pipeline = scancraft_pipeline::pipeline_with(&config, 250.0, 500.0, &options).unwrap();
        pipeline.start_locating(&tracker);
        let mut placed = false;
        for step in 0..20u64 {
            let idx = 50 + step;
            let mut frame = MockDevice::scan_frame(&config, &motion, idx);
            frame.frame_index = step + 1;
            frame.timestamp_ms = (step + 1) * motion.period_ms;
            let Some(status) = pipeline.process(&frame, &mut tracker) else { continue };
            if status.state != TrackingState::Lost {
                placed = true;
                break;
            }
        }
        assert!(placed, "changed platter height placed via own detection");
        let adopted = pipeline.turntable_object_region().expect("anchored");
        let dh = lower_pass.height_of(adopted.center);
        assert!(dh > 15.0, "must stay on own higher platter, not drop 20 mm to stale pass_region (dh={dh:.1} mm)");
    }
}

/// Continue Pass on the simulator: the first frame showing an unknown surface (and every frame
/// while locating) must stay within ~250 ms on 4 cores, and a known side must still lock.
#[test]
fn continue_pass_on_turntable_bounds_work_per_frame() {
    use std::time::Instant;
    // The work a locating frame may cost is bounded in search fits, not in milliseconds (a time
    // assert fails on a loaded computer); the times are only printed.
    const MAX_FITS_PER_FRAME: usize = 150;
    let config = ScanConfig {
        turntable_mode: TurntableMode::TurntableContinuous,
        tracking: TrackingMode::Feature,
        color_texture: false,
        ..ScanConfig::default()
    };
    let motion = MockMotion::default();
    let mut first_pipeline = scancraft_pipeline::pipeline_for(&config, 250.0, 500.0).unwrap();
    let tracker_cfg = TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() };
    let mut first_tracker = Tracker::with_config(tracker_cfg.clone());
    let mut t0 = None;
    for i in 1..=150u64 {
        let frame = MockDevice::scan_frame(&config, &motion, i);
        let status = first_pipeline.process(&frame, &mut first_tracker).expect("frame with depth");
        if status.state != TrackingState::Lost && t0.is_none() {
            t0 = Some((MockDevice::scan_truth(&config, &motion, i), status.current_pose));
        }
    }
    let (truth0, pose0) = t0.expect("first pass tracked");
    let pass_region = first_pipeline.turntable_object_region().expect("first pass region");
    let stored: Vec<_> = first_tracker.keyframes().iter().map(|k| k.to_data()).collect();

    // Unseen side (frames 220..235, ~264..282 deg) then known side (frames 50..74).
    let mut tracker = Tracker::from_keyframes(
        tracker_cfg,
        stored.iter().cloned().map(scancraft_slam::Keyframe::from_data).collect(),
    );
    assert!(tracker.begin_locating());
    let options = scancraft_pipeline::PipelineOptions { turntable_pass_region: Some(pass_region), ..Default::default() };
    let mut pipeline = scancraft_pipeline::pipeline_with(&config, 250.0, 500.0, &options).unwrap();
    pipeline.start_locating(&tracker);

    let mut first_ms = 0.0f64;
    let mut max_unknown_ms = 0.0f64;
    let mut max_unknown_fits = 0usize;
    for step in 0..12u64 {
        let idx = 220 + step;
        let mut frame = MockDevice::scan_frame(&config, &motion, idx);
        frame.frame_index = step + 1;
        frame.timestamp_ms = (step + 1) * motion.period_ms;
        let t0 = Instant::now();
        let status = pipeline.process(&frame, &mut tracker);
        let dt = t0.elapsed().as_secs_f64() * 1000.0;
        let fits = tracker.search_fits();
        eprintln!("[C-mock] unk step {step}: {dt:.1} ms, {fits} search fits");
        assert!(fits <= MAX_FITS_PER_FRAME, "unseen side step {step}: {fits} search fits (limit {MAX_FITS_PER_FRAME})");
        if step == 0 {
            first_ms = dt;
        }
        max_unknown_ms = max_unknown_ms.max(dt);
        max_unknown_fits = max_unknown_fits.max(fits);
        if let Some(s) = status {
            assert_eq!(s.state, TrackingState::Lost, "unseen side step {step} must not fuse");
        }
    }
    eprintln!("[C-mock] unknown 12 frames: first={first_ms:.1} ms, max={max_unknown_ms:.1} ms, max fits={max_unknown_fits}");

    let mut max_known_ms = 0.0f64;
    let mut max_known_fits = 0usize;
    let mut placed = None;
    for step in 0..24u64 {
        let idx = 50 + step;
        let mut frame = MockDevice::scan_frame(&config, &motion, idx);
        frame.frame_index = 20 + step;
        frame.timestamp_ms = (20 + step) * motion.period_ms;
        let t0 = Instant::now();
        let Some(status) = pipeline.process(&frame, &mut tracker) else { continue };
        let dt = t0.elapsed().as_secs_f64() * 1000.0;
        let fits = tracker.search_fits();
        eprintln!("[C-mock] known step {step}: {dt:.1} ms, {fits} search fits");
        assert!(fits <= MAX_FITS_PER_FRAME, "known side step {step}: {fits} search fits (limit {MAX_FITS_PER_FRAME})");
        max_known_ms = max_known_ms.max(dt);
        max_known_fits = max_known_fits.max(fits);
        if status.state != TrackingState::Lost {
            let truth = MockDevice::scan_truth(&config, &motion, idx);
            let want = compose(&truth0.inverse(), &truth);
            let got = compose(&pose0.inverse(), &status.current_pose);
            placed = Some((step, want.rotation.angle_between(got.rotation).to_degrees(), (want.translation - got.translation).length()));
            break;
        }
    }
    eprintln!("[C-mock] known: max={max_known_ms:.1} ms, max fits={max_known_fits}, placed={placed:?}");
    let (step, rot_err, trans_err) = placed.expect("known side after unknown frames must lock");
    assert!(rot_err < 3.0 && trans_err < 10.0, "step {step}: {rot_err:.2} deg / {trans_err:.2} mm");
    let worst_ms = max_unknown_ms.max(max_known_ms);
    let worst_fits = max_unknown_fits.max(max_known_fits);
    eprintln!("[C-mock] worst frame: {worst_ms:.1} ms, {worst_fits} search fits (limit {MAX_FITS_PER_FRAME})");
}
