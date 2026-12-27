//! Cross Lines + Feature on the simulator: the laser cross tracked by the shape of the dot
//! pattern alone (no stickers, no colour camera). The mock sends the format-7-like frame (the
//! dot pair in `frame.dots`, see `MockDevice::scan_frame`); the laser lines are a stand-in (the
//! mock cannot draw laser lines), as in `laser_pose_led.rs` and `turntable_table_markers.rs`.
//!
//! The limits are the ones the Color variant meets on the same frames (measured in the tests
//! below, printed with `--nocapture`): the dot path's own envelope on this simulator, not the
//! 2.5 deg / 8 mm of the on-device-depth tests in `mock_turntable.rs`.
//!
//! `cargo test --release -p scancraft-pipeline --test cross_lines_feature -- --nocapture`

use scancraft_core::{DepthMap, SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{pipeline_for, pipeline_with, DepthSource, FrameGeometry, PassPipeline, PipelineOptions, TurntableFilter};
use scancraft_slam::{Tracker, TrackingState};

const MIN_MM: f32 = 250.0;
const MAX_MM: f32 = 500.0;
/// The envelope the Color variant meets on the same simulator frames (measured: 2.91 deg /
/// 11.0 mm handheld); a Feature run must stay inside it.
const ENVELOPE_ROT_DEG: f32 = 3.5;
const ENVELOPE_TRANS_MM: f32 = 12.0;
/// A tracked frame further off than this is "placed wrongly while claiming success".
const WRONG_ROT_DEG: f32 = 10.0;
const WRONG_TRANS_MM: f32 = 20.0;

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

/// Stand-in for laser lines (as in `turntable_table_markers.rs`): the depth image's points on
/// two thin diagonal lines, pose-led like the real laser modes.
struct CrossStandIn;

impl DepthSource for CrossStandIn {
    fn name(&self) -> &'static str {
        "laser lines (cross stand-in)"
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let d = frame.depth.as_ref()?;
        let (w, h) = (d.width as i64, d.height as i64);
        let mut data = vec![0u16; d.data.len()];
        for y in 0..h {
            for x in 0..w {
                let (a, b) = (x - (y * w / h), x - (w - y * w / h));
                if (a.abs() < 2 || b.abs() < 2) && (x + y) % 3 == 0 {
                    data[(y * w + x) as usize] = d.data[(y * w + x) as usize];
                }
            }
        }
        let mut lines = DepthMap::new(d.width, d.height, d.scale_mm, data);
        lines.intrinsics = d.intrinsics;
        Some(FrameGeometry { cloud: lines.to_point_cloud(MIN_MM, MAX_MM), depth: None, depth_cropped: false })
    }

    fn pose_led(&self) -> bool {
        true
    }
}

/// A Cross Lines + `tracking` pipeline on `config`, its laser lines replaced by the stand-in.
/// On a turntable the filter around the stand-in is built as `pipeline_with` builds it for
/// Feature / Color tracking (automatic support, one init frame).
fn pipeline(config: &ScanConfig) -> PassPipeline {
    let options = PipelineOptions::default();
    let mut p = pipeline_with(config, MIN_MM, MAX_MM, &options).expect("Cross Lines pipeline");
    match config.turntable_mode {
        TurntableMode::HandheldFreeform | TurntableMode::Auto => {
            assert_eq!(p.depth.name(), "laser lines");
            p.depth = Box::new(CrossStandIn);
        }
        _ => {
            let mut turntable = options.turntable.clone();
            turntable.init_frames = 1;
            p.depth = Box::new(TurntableFilter::new(Box::new(CrossStandIn), turntable).require_visible_support());
        }
    }
    p
}

#[derive(Debug, Default)]
struct Run {
    tracked: usize,
    lost: usize,
    idle: usize,
    skipped: usize,
    /// Tracked frames far off the truth: placed wrongly while claiming success.
    wrong: usize,
    max_rot_deg: f32,
    max_trans_mm: f32,
    final_rot_deg: f32,
    final_trans_mm: f32,
}

/// One pass of `frames` frames through `pipeline`; pose errors are against the simulator's truth,
/// relative to the first tracked frame. `blank` frames get their dot pair blacked out (the dot
/// projector off: host stereo finds nothing).
fn run(mut pipeline: PassPipeline, config: &ScanConfig, motion: &MockMotion, frames: u64, blank: Option<(u64, u64)>) -> Run {
    let mut tracker = Tracker::new();
    let mut run = Run::default();
    let mut first: Option<(Transform, Transform)> = None;
    for i in 1..=frames {
        let mut frame = MockDevice::scan_frame(config, motion, i);
        if blank.is_some_and(|(a, b)| (a..=b).contains(&i)) {
            let dots = frame.dots.as_mut().expect("the mock sends the dot pair");
            dots.left.data.fill(0);
            if let Some(r) = dots.right.as_mut() {
                r.data.fill(0);
            }
        }
        let Some(status) = pipeline.process(&frame, &mut tracker) else {
            run.skipped += 1;
            continue;
        };
        match status.state {
            TrackingState::Lost => {
                run.lost += 1;
                continue;
            }
            TrackingState::Idle => {
                run.idle += 1;
                continue;
            }
            _ => {}
        }
        run.tracked += 1;
        let truth = MockDevice::scan_truth(config, motion, i);
        let (t0, p0) = *first.get_or_insert((truth, status.current_pose));
        let want = compose(&t0.inverse(), &truth);
        let got = compose(&p0.inverse(), &status.current_pose);
        let rot = want.rotation.angle_between(got.rotation).to_degrees();
        let trans = (want.translation - got.translation).length();
        run.max_rot_deg = run.max_rot_deg.max(rot);
        run.max_trans_mm = run.max_trans_mm.max(trans);
        if rot > WRONG_ROT_DEG || trans > WRONG_TRANS_MM {
            run.wrong += 1;
        }
        run.final_rot_deg = rot;
        run.final_trans_mm = trans;
    }
    run
}

fn print(name: &str, r: &Run, frames: u64) {
    println!(
        "{name}: {} tracked, {} lost, {} idle, {} without geometry, {} wrong | err max {:.2} deg / {:.1} mm (final {:.2} / {:.1}) of {frames}",
        r.tracked, r.lost, r.idle, r.skipped, r.wrong, r.max_rot_deg, r.max_trans_mm, r.final_rot_deg, r.final_trans_mm
    );
}

/// No frame placed wrongly while claiming success, at most 5 % lost, the pose inside the
/// envelope the Color variant meets on these frames.
fn check_tracked(name: &str, r: &Run, frames: u64) {
    print(name, r, frames);
    assert!(r.tracked > frames as usize / 2, "{name}: only {} of {frames} frames tracked", r.tracked);
    assert!(r.lost * 20 <= frames as usize, "{name}: {} of {frames} frames lost", r.lost);
    assert!(r.max_rot_deg < ENVELOPE_ROT_DEG, "{name}: rotation error {:.2} deg", r.max_rot_deg);
    assert!(r.max_trans_mm < ENVELOPE_TRANS_MM, "{name}: translation error {:.2} mm", r.max_trans_mm);
    assert_eq!(r.wrong, 0, "{name}: {} frames placed wrongly while claiming success", r.wrong);
}

fn handheld(tracking: TrackingMode) -> ScanConfig {
    ScanConfig { light: LightSource::CrossLines, tracking, turntable_mode: TurntableMode::HandheldFreeform, color_texture: false, ..ScanConfig::default() }
}

fn turntable(tracking: TrackingMode) -> ScanConfig {
    ScanConfig { light: LightSource::CrossLines, tracking, turntable_mode: TurntableMode::TurntableContinuous, color_texture: false, ..ScanConfig::default() }
}

/// A part with clear shape, turning relative to the scanner (the scanner orbits it): Feature
/// tracks it within the limits the Color variant meets on the same frames.
#[test]
fn a_part_with_shape_is_tracked_within_the_color_limits() {
    let motion = MockMotion::default(); // the scanner orbits the static desk scene
    let frames = 60;
    let config = handheld(TrackingMode::Feature);
    let feature = run(pipeline(&config), &config, &motion, frames, None);
    // The same frames with Color tracking (the dot pair plus the colour camera): Feature must
    // stay within the limits this variant meets.
    let color_config = handheld(TrackingMode::Color);
    let color = run(pipeline(&color_config), &color_config, &motion, frames, None);
    print("handheld+color", &color, frames);
    check_tracked("handheld+feature", &feature, frames);
    assert!(
        feature.max_rot_deg <= color.max_rot_deg + 0.5 && feature.max_trans_mm <= color.max_trans_mm + 2.0,
        "Feature {:.2} deg / {:.1} mm against Color's {:.2} deg / {:.1} mm on the same frames",
        feature.max_rot_deg,
        feature.max_trans_mm,
        color.max_rot_deg,
        color.max_trans_mm
    );
}

/// A round, unmarked part (the smooth symmetric vase: geometry cannot see its turn about the
/// axis). Cross Lines + Feature must not be placed wrongly while claiming success more often
/// than Hybrid HD + Feature on the same scene — both track by shape alone, so both may slide,
/// but neither may claim success while far off more often than the other.
#[test]
fn a_round_unmarked_part_is_not_placed_wrongly_more_often_than_hybrid_feature() {
    let motion = MockMotion { turntable_step_rad: 1.0f32.to_radians(), smooth_textured_vase: true, ..MockMotion::default() };
    let frames = 120;
    let config = turntable(TrackingMode::Feature);
    let cross = run(pipeline(&config), &config, &motion, frames, None);
    print("cross+feature (round)", &cross, frames);
    // The comparison: Hybrid HD + Feature, the same scene, its own real depth source.
    let hybrid_config = ScanConfig { light: LightSource::HybridHd, ..config.clone() };
    let hybrid_pipeline = pipeline_for(&hybrid_config, MIN_MM, MAX_MM).expect("Hybrid HD + Feature pipeline");
    let hybrid = run(hybrid_pipeline, &hybrid_config, &motion, frames, None);
    print("hybrid+feature (round)", &hybrid, frames);
    assert!(cross.tracked > 0 && hybrid.tracked > 0, "both must claim success at times: {cross:?} {hybrid:?}");
    assert!(
        cross.wrong <= hybrid.wrong,
        "Cross Lines + Feature placed {} frames wrongly while claiming success, Hybrid HD + Feature {}",
        cross.wrong,
        hybrid.wrong
    );
}

/// The dot pattern suddenly gone for a few frames (the projector off, a hand over the scanner):
/// those frames are lost and add nothing, and tracking comes back when the dots return.
/// (A longer loss — 11 frames measured — the inner dot tracker does not re-localise from on
/// this base; see the report's open issues.)
#[test]
fn a_sudden_loss_and_return_recovers() {
    let config = handheld(TrackingMode::Feature);
    let motion = MockMotion::default();
    let frames = 60;
    let r = run(pipeline(&config), &config, &motion, frames, Some((25, 29)));
    print("loss+return", &r, frames);
    // The five blanked frames read lost and add nothing; every other frame tracks.
    assert_eq!(r.lost, 5, "the gap frames must read lost: {r:?}");
    assert_eq!(r.tracked, 55, "tracking must come back after the gap: {r:?}");
    assert!(r.max_rot_deg < ENVELOPE_ROT_DEG && r.max_trans_mm < ENVELOPE_TRANS_MM, "after the return: {:.2} deg / {:.1} mm", r.max_rot_deg, r.max_trans_mm);
    assert_eq!(r.wrong, 0, "{} frames placed wrongly while claiming success", r.wrong);
}

/// Stop and Continue: the capture pauses (the tracker is told, the scanner's clock runs on) and
/// goes on where it was, inside the same envelope as an unpaused pass.
#[test]
fn stop_and_continue_goes_on_where_it_was() {
    let config = handheld(TrackingMode::Feature);
    let motion = MockMotion::default();
    let mut pipeline = pipeline(&config);
    let mut tracker = Tracker::new();
    let mut first: Option<(Transform, Transform)> = None;
    let mut tracked_before = 0usize;
    for i in 1..=40u64 {
        let frame = MockDevice::scan_frame(&config, &motion, i);
        let status = pipeline.process(&frame, &mut tracker).expect("a frame with lines");
        if status.state == TrackingState::Lost || status.state == TrackingState::Idle {
            continue;
        }
        tracked_before += 1;
        if first.is_none() {
            first = Some((MockDevice::scan_truth(&config, &motion, i), status.current_pose));
        }
    }
    assert!(tracked_before > 20, "tracked before the stop: {tracked_before}");
    tracker.note_pause();
    // Continue: the clock has run on 12 s, the orbit goes on from frame 41.
    let mut resumed = 0usize;
    for i in 41..=46u64 {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        frame.timestamp_ms += 12_000;
        let status = pipeline.process(&frame, &mut tracker).expect("a frame with lines");
        if status.state == TrackingState::Lost || status.state == TrackingState::Idle {
            continue;
        }
        resumed += 1;
        let (t0, p0) = first.expect("tracked before the stop");
        let want = compose(&t0.inverse(), &MockDevice::scan_truth(&config, &motion, i));
        let got = compose(&p0.inverse(), &status.current_pose);
        let rot = want.rotation.angle_between(got.rotation).to_degrees();
        let trans = (want.translation - got.translation).length();
        assert!(rot < ENVELOPE_ROT_DEG && trans < ENVELOPE_TRANS_MM, "frame {i} after Continue: {rot:.2} deg / {trans:.1} mm");
    }
    assert!(resumed > 0, "tracking must resume after Continue");
}

/// Continue Pass through the app's real path (review F3, 2026-12-27): a fresh pipeline, the
/// tracker rebuilt from the pass's stored keyframes, `begin_locating` + `start_locating` — not
/// the same-pipeline `note_pause` pause that `stop_and_continue_goes_on_where_it_was` covers.
///
/// What this pins: while the continued pass cannot locate itself, NO frame is placed or fused —
/// no keyframe is added and no point enters the model — so a Continue Pass that never finds its
/// place damages nothing (the safety property `continue_pass_that_finds_no_place_fuses_nothing`
/// pins for Marker passes in the app).
///
/// What it documents, measured on this simulator for Feature and Color alike: with the stand-in
/// laser lines the continued pass NEVER locates (0 of 20 frames placed, resuming on at frame 41
/// or back over the scanned area at frame 8). Root cause, verified by experiment:
/// `DotsPose::locate_in` seeds the inner dot tracker with the OUTER model — the fused laser
/// lines, 875 surfels here — but the inner tracker sees dense dot stereo depth, and aligning
/// dense dot frames against the sparse line model never passes the location gates, so no fixed
/// pose ever reaches the outer tracker (a pose-led frame without one is skipped by design,
/// `scancraft_slam::Tracker::register`). With a first pass whose model matches the inner sensor
/// (9 039 surfels of dot stereo depth) the same path locates and places 10-17 of 20 frames. The
/// outer tracker cannot locate on the lines either (pose-led frames too sparse to align are
/// skipped without a fixed hint). The fix needs a dot-depth model in the pass's frame at
/// Continue time — rebuilt from the pass's raw recording or persisted with the pass; the path is
/// shared with Cross Lines + Color and predates this branch. See the report, "After the review".
#[test]
fn continue_pass_that_cannot_locate_fuses_nothing() {
    use scancraft_slam::TrackerConfig;
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let config = handheld(tracking);
        let motion = MockMotion::default();
        let cfg = TrackerConfig::default();
        let mut first_pipeline = pipeline(&config);
        let mut first_tracker = Tracker::with_config(cfg.clone());
        for i in 1..=40u64 {
            let frame = MockDevice::scan_frame(&config, &motion, i);
            let _ = first_pipeline.process(&frame, &mut first_tracker);
        }
        let stored: Vec<_> = first_tracker.keyframes().iter().map(|k| k.to_data()).collect();
        assert!(stored.len() >= 20, "{tracking:?}: the first pass stored {} keyframes", stored.len());
        for start in [41u64, 8] {
            let mut tracker = Tracker::from_keyframes(cfg.clone(), stored.iter().cloned().map(scancraft_slam::Keyframe::from_data).collect());
            assert!(tracker.begin_locating());
            let mut pipe = pipeline(&config);
            pipe.start_locating(&tracker);
            let mut placed = 0;
            for step in 0..20u64 {
                let frame = MockDevice::scan_frame(&config, &motion, start + step);
                let Some(status) = pipe.process(&frame, &mut tracker) else { continue };
                if status.state == TrackingState::Tracking || status.state == TrackingState::Slow {
                    placed += 1;
                }
            }
            // Measured on this simulator: the inner dot tracker never locates in the sparse line
            // model (root cause above), so nothing is placed, stored or fused. When Continue
            // Pass learns to rebuild or persist a dot-depth model, this assertion and the test's
            // premise change with it.
            assert_eq!(placed, 0, "{tracking:?} resume at {start}: {placed} frames placed while the pass cannot locate");
            assert!(tracker.is_locating(), "{tracking:?} resume at {start}: the pass stopped locating without placing a frame");
            assert_eq!(tracker.keyframes().len(), stored.len(), "{tracking:?} resume at {start}: a frame was stored while locating");
        }
    }
}

/// The measurement behind the root cause in `continue_pass_that_cannot_locate_fuses_nothing`:
/// the same real Continue Pass path with a first pass whose model matches what the inner dot
/// tracker sees (dense dot stereo depth instead of the stand-in lines). It locates and places
/// frames — the locating machinery works; the sparse line model is what it cannot locate in.
/// Ignored: a measurement, not a configuration the app can produce.
#[test]
#[ignore]
fn continue_pass_locates_when_the_model_matches_the_dot_sensor() {
    use scancraft_slam::TrackerConfig;
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let config = handheld(tracking);
        let motion = MockMotion::default();
        let cfg = TrackerConfig::default();
        let mut first_pipeline = pipeline(&config);
        first_pipeline.depth = Box::new(scancraft_pipeline::dots::DotsDepth::new(MIN_MM, MAX_MM));
        let mut first_tracker = Tracker::with_config(cfg.clone());
        for i in 1..=40u64 {
            let frame = MockDevice::scan_frame(&config, &motion, i);
            let _ = first_pipeline.process(&frame, &mut first_tracker);
        }
        let stored: Vec<_> = first_tracker.keyframes().iter().map(|k| k.to_data()).collect();
        for start in [41u64, 8] {
            let mut tracker = Tracker::from_keyframes(cfg.clone(), stored.iter().cloned().map(scancraft_slam::Keyframe::from_data).collect());
            assert!(tracker.begin_locating());
            let mut pipe = pipeline(&config);
            pipe.start_locating(&tracker);
            let mut placed = 0;
            for step in 0..20u64 {
                let frame = MockDevice::scan_frame(&config, &motion, start + step);
                let Some(status) = pipe.process(&frame, &mut tracker) else { continue };
                if status.state == TrackingState::Tracking || status.state == TrackingState::Slow {
                    placed += 1;
                }
            }
            println!("{tracking:?} dense-model resume at {start}: placed {placed}/20, locating={}", tracker.is_locating());
            assert!(placed > 0, "{tracking:?} resume at {start}: the dense model did not locate either");
            assert!(!tracker.is_locating(), "{tracking:?} resume at {start}: still locating after {placed} placed frames");
        }
    }
}

/// Measurement (review F4, 2026-12-27): how long a dot-pattern loss each variant comes back
/// from, on a 90-frame handheld orbit with the dot pair blacked out for frames 25..=25+gap-1.
/// Ignored: prints the numbers; the 5-frame recovery is pinned by
/// `a_sudden_loss_and_return_recovers`. Measured on this branch: gap 5 both variants track 85
/// of 90; gap 11 Feature tracks 24 and loses 66 where Color tracks 79 and loses 11; gap 21
/// both fail. The recovery-after-loss work IS in the base (`scancraft-slam/src/recovery.rs`,
/// `docs/reports/2026-12-24-recover-after-loss-3.md`) — the geometry-only dot path simply does
/// not find its place again on these frames where the colour-assisted one does; root-causing
/// that difference is open (report section 5, item 2).
#[test]
#[ignore]
fn a_longer_loss_measured_for_both_variants() {
    for gap in [5u64, 11, 21] {
        for tracking in [TrackingMode::Feature, TrackingMode::Color] {
            let config = handheld(tracking);
            let motion = MockMotion::default();
            let r = run(pipeline(&config), &config, &motion, 90, Some((25, 25 + gap - 1)));
            println!("gap {gap} {tracking:?}: {} tracked, {} lost, {} wrong, max {:.2} deg / {:.1} mm", r.tracked, r.lost, r.wrong, r.max_rot_deg, r.max_trans_mm);
        }
    }
}
