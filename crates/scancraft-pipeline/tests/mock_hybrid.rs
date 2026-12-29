//! Hybrid HD on the simulator (`scancraft_driver::mock`): the simulated scanner projects a dot
//! pattern and four phase-shifted stripe patterns, and the host works the depth out of the
//! pictures exactly as with the real scanner (`docs/reports/2026-12-29-simulator-hybrid.md`).
//!
//! `cargo test --release -p scancraft-pipeline --test mock_hybrid -- --nocapture`

use scancraft_core::DepthMap;
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_hybrid::{hybrid_depth_moving, HybridParams};

fn hybrid(tracking: TrackingMode, turntable: bool) -> ScanConfig {
    ScanConfig {
        light: LightSource::HybridHd,
        tracking,
        turntable_mode: if turntable { TurntableMode::TurntableContinuous } else { TurntableMode::HandheldFreeform },
        ..Default::default()
    }
}

/// Pixels within `radius` (Chebyshev) of a depth discontinuity over 2 mm or a silhouette.
fn edge_mask(truth: &DepthMap, radius: usize) -> Vec<bool> {
    let (w, h) = (truth.width as usize, truth.height as usize);
    let z = |x: usize, y: usize| -> f32 {
        let v = truth.data[y * w + x];
        if v == 0 { f32::NAN } else { v as f32 * truth.scale_mm }
    };
    let mut disc = vec![false; w * h];
    for y in 0..h {
        for x in 0..w {
            let c = z(x, y);
            for (dx, dy) in [(1usize, 0usize), (0, 1)] {
                let (x2, y2) = (x + dx, y + dy);
                if x2 >= w || y2 >= h {
                    continue;
                }
                let n = z(x2, y2);
                let d = match (c.is_nan(), n.is_nan()) {
                    (true, true) => 0.0,
                    (true, false) | (false, true) => f32::INFINITY,
                    (false, false) => (c - n).abs(),
                };
                if d > 2.0 {
                    disc[y * w + x] = true;
                    disc[y2 * w + x2] = true;
                }
            }
        }
    }
    let mut out = vec![false; w * h];
    for y in 0..h {
        for x in 0..w {
            if !disc[y * w + x] {
                continue;
            }
            for dy in 0..=radius {
                for dx in 0..=radius {
                    for (sx, sy) in [(x + dx, y + dy), (x.wrapping_sub(dx), y.wrapping_sub(dy)), (x + dx, y.wrapping_sub(dy)), (x.wrapping_sub(dx), y + dy)] {
                        if sx < w && sy < h {
                            out[sy * w + sx] = true;
                        }
                    }
                }
            }
        }
    }
    out
}

fn check_quality(name: &str, config: &ScanConfig, motion: &MockMotion, frames: &[u64]) {
    let params = HybridParams::default();
    let (mut judged, mut filled, mut within_015, mut within_06) = (0usize, 0usize, 0usize, 0usize);
    let mut errs = Vec::new();
    for &fi in frames {
        let f = MockDevice::scan_frame(config, motion, fi);
        let truth = f.depth.as_ref().expect("the simulator's own depth");
        let ir = f.ir.as_ref().expect("dot pair");
        let right = ir.right.as_ref().expect("right dot image");
        let rig = ir.rig.as_ref().expect("stereo rig");
        let lit = MockDevice::scan_hybrid_lit(config, motion, fi).expect("lit mask for Hybrid HD");
        let edges = edge_mask(truth, 3);
        let (placed, _, _) = hybrid_depth_moving(&ir.left, right, f.fringes.as_ref(), rig, &params);
        let (w, h) = (truth.width as usize, truth.height as usize);
        for y in 0..h {
            for x in 0..w {
                let i = y * w + x;
                let tz = truth.data[i] as f32 * truth.scale_mm;
                if truth.data[i] == 0 || tz < params.min_mm || tz > params.max_mm || edges[i] || !lit[i] {
                    continue;
                }
                judged += 1;
                let v = placed.data[i];
                if v == 0 {
                    continue;
                }
                filled += 1;
                let e = (v as f32 * placed.scale_mm - tz).abs();
                errs.push(e);
                if e <= 0.15 {
                    within_015 += 1;
                }
                if e <= 0.6 {
                    within_06 += 1;
                }
            }
        }
    }
    errs.sort_by(f32::total_cmp);
    let median = errs[errs.len() / 2];
    let p95 = errs[(errs.len() * 95 / 100).min(errs.len() - 1)];
    let filled_pct = 100.0 * filled as f32 / judged as f32;
    let w15_pct = 100.0 * within_015 as f32 / filled as f32;
    let w60_pct = 100.0 * within_06 as f32 / filled as f32;
    println!(
        "{name}: filled {filled_pct:.1} % of {judged}, median {median:.3} mm, p95 {p95:.3} mm, within 0.15 mm {w15_pct:.1} %, within 0.6 mm {w60_pct:.1} %"
    );
    assert!(filled_pct >= 85.0, "{name}: only {filled_pct:.1} % filled");
    assert!(median <= 0.15, "{name}: median error {median:.3} mm");
    assert!(w15_pct >= 50.0, "{name}: only {w15_pct:.1} % within 0.15 mm");
    assert!(p95 <= 0.6, "{name}: p95 error {p95:.3} mm");
    assert!(w60_pct >= 95.0, "{name}: only {w60_pct:.1} % within 0.6 mm");
}

#[test]
fn depth_from_the_pictures_matches_the_simulators_own_depth() {
    let motion = MockMotion::default();
    check_quality("turntable", &hybrid(TrackingMode::Feature, true), &motion, &[1, 150, 300]);
    check_quality("handheld", &hybrid(TrackingMode::Feature, false), &motion, &[1, 50, 100]);
    let desk = MockMotion {
        turntable_step_rad: 1.0f32.to_radians(),
        period_ms: 60,
        hand_turn: Some((1, 100_000)),
        orbit_step_rad: 0.0,
        smooth_textured_vase: true,
        texture_cell_mm: 7.0,
        texture_contrast: 0.6,
        camera_distance_mm: Some(330.0),
        ..Default::default()
    };
    check_quality("desk", &hybrid(TrackingMode::Feature, false), &desk, &[1, 50, 100]);
}

/// One turntable pass in Hybrid HD; returns (tracked, lost, skipped, measured turn, true turn
/// from the motion, true turn accumulated from the simulator's poses, max pose error deg).
fn turn_pass(tracking: TrackingMode, frames: u64, motion: &MockMotion) -> (usize, usize, usize, f32, f32, f32, f32) {
    use glam::Quat;
    use scancraft_core::Transform;
    use scancraft_slam::{Tracker, TrackerConfig, TrackingState};
    fn compose(a: &Transform, b: &Transform) -> Transform {
        Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
    }
    let config = hybrid(tracking, true);
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 200.0, 600.0).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let (mut tracked, mut lost, mut skipped) = (0usize, 0usize, 0usize);
    let mut first: Option<(Transform, Transform)> = None;
    let mut prev: Option<(Transform, Transform)> = None;
    let (mut want_turn, mut got_turn, mut max_err) = (0.0f32, 0.0f32, 0.0f32);
    for i in 1..=frames {
        let frame = MockDevice::scan_frame(&config, motion, i);
        let Some(status) = pipeline.process(&frame, &mut tracker) else {
            skipped += 1;
            continue;
        };
        if status.state == TrackingState::Lost {
            lost += 1;
            prev = None;
            continue;
        }
        tracked += 1;
        let truth = MockDevice::scan_truth(&config, motion, i);
        let (t0, p0) = *first.get_or_insert((truth, status.current_pose));
        let want = compose(&t0.inverse(), &truth);
        let got = compose(&p0.inverse(), &status.current_pose);
        max_err = max_err.max(want.rotation.angle_between(got.rotation).to_degrees());
        if let Some((pw, pg)) = &prev {
            want_turn += pw.rotation.angle_between(want.rotation).to_degrees();
            got_turn += pg.rotation.angle_between(got.rotation).to_degrees();
        }
        prev = Some((want, got));
    }
    let true_turn = (frames - 1) as f32 * motion.turntable_step_rad.to_degrees();
    (tracked, lost, skipped, got_turn, true_turn, want_turn, max_err)
}

#[test]
fn a_full_turn_in_hybrid_hd_keeps_every_picture_and_the_turn() {
    let motion = MockMotion { turntable_step_rad: 2.0f32.to_radians(), ..MockMotion::default() };
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let (tracked, lost, skipped, got_turn, true_turn, want_turn, max_err) = turn_pass(tracking, 181, &motion);
        println!("{tracking:?}: tracked {tracked}, lost {lost}, skipped {skipped}, turn {got_turn:.1} of {true_turn:.1} deg, max pose error {max_err:.2} deg");
        assert_eq!(lost, 0, "{tracking:?}: {lost} lost pictures");
        assert!(skipped <= 3, "{tracking:?}: {skipped} frames without geometry");
        assert!(tracked >= 178, "{tracking:?}: only {tracked} tracked pictures");
        // The simulator's own poses must agree with the motion's nominal turn.
        assert!((want_turn / true_turn - 1.0).abs() < 0.005, "{tracking:?}: truth poses turn {want_turn:.1} of {true_turn:.1} deg");
        let ratio = got_turn / true_turn;
        assert!((ratio - 1.0).abs() <= 0.01, "{tracking:?}: turn ratio {ratio:.4}");
        assert!(max_err < 3.6, "{tracking:?}: max pose error {max_err:.2} deg");
    }
}

/// All fringe bytes of a frame, left images then right images.
fn fringe_bytes(f: &scancraft_core::SensorFrame) -> Vec<u8> {
    let fr = f.fringes.as_ref().expect("Hybrid HD sends stripes");
    let mut v = Vec::new();
    for img in fr.left.iter().chain(fr.right.iter()) {
        v.extend_from_slice(&img.data);
    }
    v
}

fn ir_bytes(f: &scancraft_core::SensorFrame) -> Vec<u8> {
    let ir = f.ir.as_ref().expect("Hybrid HD sends a dot pair");
    let mut v = ir.left.data.clone();
    v.extend_from_slice(&ir.right.as_ref().expect("right dot image").data);
    v
}

fn mean_diff(a: &[u8], b: &[u8]) -> f32 {
    a.iter().zip(b.iter()).map(|(x, y)| (*x as f32 - *y as f32).abs()).sum::<f32>() / a.len() as f32
}

#[test]
fn the_stripes_can_show_the_scene_before_the_dots() {
    // Handheld orbit, 66 ms per frame: a gap of one period must make frame 30's stripes show
    // what frame 29 saw, while the dots still show frame 30.
    let config = hybrid(TrackingMode::Feature, false);
    let base = MockMotion::default();
    assert_eq!(base.hybrid_fringe_gap_ms, 0, "the gap is off by default");
    let frame = |gap_ms: u64, n: u64| {
        let motion = MockMotion { hybrid_fringe_gap_ms: gap_ms, ..base.clone() };
        MockDevice::scan_frame(&config, &motion, n)
    };
    let f30 = frame(0, 30);
    let f29 = frame(0, 29);
    let f30_gap = frame(66, 30);
    let f30_half = frame(30, 30);
    // The dots do not move with the gap: same frame number, same bytes.
    assert_eq!(ir_bytes(&f30_gap), ir_bytes(&f30), "the dot pair must not depend on the gap");
    assert_eq!(ir_bytes(&f30_half), ir_bytes(&f30));
    // Consecutive frames differ clearly, so the comparisons below can see the motion.
    let step = mean_diff(&fringe_bytes(&f30), &fringe_bytes(&f29));
    assert!(step > 0.5, "consecutive frames must differ (got {step:.3})");
    // One period back: frame 30's stripes match frame 29's up to the light noise ...
    let back = mean_diff(&fringe_bytes(&f30_gap), &fringe_bytes(&f29));
    let ahead = mean_diff(&fringe_bytes(&f30_gap), &fringe_bytes(&f30));
    println!("gap 66 ms: to frame 29 {back:.3}, to same-instant frame 30 {ahead:.3}, one frame step {step:.3}");
    assert!(back < 0.15, "one period back must match the previous frame up to noise (got {back:.3})");
    assert!(ahead > 0.5, "one period back must differ from the same instant (got {ahead:.3})");
    // Half a period back (the real scanner's ~30 ms): between the two instants.
    let half_back = mean_diff(&fringe_bytes(&f30_half), &fringe_bytes(&f29));
    let half_ahead = mean_diff(&fringe_bytes(&f30_half), &fringe_bytes(&f30));
    println!("gap 30 ms: to frame 29 {half_back:.3}, to same-instant frame 30 {half_ahead:.3}");
    assert!(half_back > 0.15 && half_back < 0.75, "half a period back: to frame 29 {half_back:.3}");
    assert!(half_ahead > 0.15 && half_ahead < 0.75, "half a period back: to frame 30 {half_ahead:.3}");
}

#[test]
fn a_gap_shows_up_as_movement_between_the_exposures() {
    // The host's movement measure compares the stripe phases against the dot disparity. It
    // responds to a depth change at a fixed pixel, so the scene needs a motion that changes
    // depth: a held scanner swaying in distance (a pure turn about the turntable axis changes
    // almost no disparity and stays silent, with or without a gap).
    let config = hybrid(TrackingMode::Feature, true);
    let params = HybridParams { follow_movement: true, ..HybridParams::default() };
    let sway = scancraft_driver::mock::MockSway { distance_mm: 60.0, period_frames: 40.0, ..Default::default() };
    let base = MockMotion { turntable_step_rad: 0.0, sway: Some(sway), ..MockMotion::default() };
    let shift = |gap_ms: u64| {
        let motion = MockMotion { hybrid_fringe_gap_ms: gap_ms, ..base.clone() };
        let f = MockDevice::scan_frame(&config, &motion, 60);
        let ir = f.ir.as_ref().unwrap();
        let (_, _, movement) = hybrid_depth_moving(
            &ir.left,
            ir.right.as_ref().unwrap(),
            f.fringes.as_ref(),
            ir.rig.as_ref().unwrap(),
            &params,
        );
        movement.and_then(|m| m.shift_px())
    };
    let same = shift(0).expect("a movement is measured on the swaying scene");
    let earlier = shift(66).expect("a movement is measured with a one-frame gap");
    let earlier2 = shift(132).expect("a movement is measured with a two-frame gap");
    println!("movement shift: same instant {same:.4} px, one frame earlier {earlier:.4} px, two frames {earlier2:.4} px");
    assert!(same.abs() < 0.05, "same instant: shift {same} px");
    assert!(earlier.abs() > 0.2, "one frame earlier: shift {earlier} px");
    assert!(earlier2.abs() > 1.5 * earlier.abs(), "two frames earlier must about double the shift: {earlier} vs {earlier2}");
    assert!(earlier.signum() == earlier2.signum(), "the sign must follow the sway direction: {earlier} vs {earlier2}");
    // A pure turntable turn changes almost no disparity at a fixed pixel: the measure stays
    // silent there, with or without a gap (measured, described in the report).
    let turn = MockMotion { turntable_step_rad: 2.0f32.to_radians(), ..MockMotion::default() };
    let turn_shift = |gap_ms: u64| {
        let motion = MockMotion { hybrid_fringe_gap_ms: gap_ms, ..turn.clone() };
        let f = MockDevice::scan_frame(&config, &motion, 60);
        let ir = f.ir.as_ref().unwrap();
        let (_, _, movement) = hybrid_depth_moving(
            &ir.left,
            ir.right.as_ref().unwrap(),
            f.fringes.as_ref(),
            ir.rig.as_ref().unwrap(),
            &params,
        );
        movement.and_then(|m| m.shift_px())
    };
    println!("pure turn: same instant {:?}, one frame earlier {:?}", turn_shift(0), turn_shift(66));
}

#[test]
fn a_decoded_hybrid_frame_gives_the_same_depth_as_the_live_one() {
    let config = hybrid(TrackingMode::Feature, true);
    let motion = MockMotion::default();
    let cal = serde_json::to_vec(&MockDevice::calibration()).unwrap();
    let mut main = Vec::new();
    let mut live = Vec::new();
    for i in 1..=3u64 {
        let f = MockDevice::scan_frame(&config, &motion, i);
        main.extend(scancraft_driver::mock::encode_main_record(&f));
        live.push(f);
    }
    let mut decoded = Vec::new();
    scancraft_driver::mock::decode_recording(&cal, &main, None, |f| {
        decoded.push(f);
        true
    })
    .unwrap();
    assert_eq!(decoded.len(), 3);
    let params = HybridParams::default();
    for (live, decoded) in live.iter().zip(decoded.iter()) {
        let depth_of = |f: &scancraft_core::SensorFrame| {
            let ir = f.ir.as_ref().unwrap();
            let right = ir.right.as_ref().unwrap();
            let rig = ir.rig.as_ref().unwrap();
            assert!(f.fringes.is_some(), "the recording keeps the stripes");
            hybrid_depth_moving(&ir.left, right, f.fringes.as_ref(), rig, &params).0
        };
        assert_eq!(depth_of(live).data, depth_of(decoded).data, "frame {}: replay must be exact", live.frame_index);
    }
}
