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

use glam::Vec3;
use scancraft_core::{DepthMap, SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{pipeline_for, pipeline_with, DepthSource, FrameGeometry, PassPipeline, PipelineOptions, TurntableFilter};
use scancraft_slam::{Keyframe, PlaceFrame, Tracker, TrackingState};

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
    pipeline_of(config, &PipelineOptions::default())
}

fn pipeline_of(config: &ScanConfig, options: &PipelineOptions) -> PassPipeline {
    let mut p = pipeline_with(config, MIN_MM, MAX_MM, options).expect("Cross Lines pipeline");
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

/// A pass as the app keeps it between two captures: the stored frames, what its place is found on
/// (`PassPipeline::keep_place`) and nothing else of the capture.
fn stopped(mut pipeline: PassPipeline, mut tracker: Tracker) -> Tracker {
    pipeline.keep_place(&mut tracker);
    let mut kept = Tracker::from_keyframes(tracker.config.clone(), tracker.keyframes().iter().map(|k| Keyframe::from_data(k.to_data())).collect());
    kept.set_place_frames(tracker.place_frames().to_vec());
    kept
}

/// One capture of the frames `seen` of `motion` into `pass`, which it continues if it has frames.
/// Returns the pass and, of the frames that were placed: how many looks it took to the first, and the
/// worst error against the simulator's truth (the world is that of the pass's first frame, `first`).
fn capture(config: &ScanConfig, options: &PipelineOptions, mut tracker: Tracker, motion: &MockMotion, seen: std::ops::RangeInclusive<u64>, first: u64) -> (Tracker, Placed) {
    let mut pipe = pipeline_of(config, options);
    if !tracker.keyframes().is_empty() {
        assert!(tracker.begin_locating());
        pipe.start_locating(&tracker);
    }
    let mut placed = Placed::default();
    let start = MockDevice::scan_truth(config, motion, first);
    for (look, i) in seen.enumerate() {
        let frame = MockDevice::scan_frame(config, motion, i);
        let before = tracker.keyframes().len();
        let Some(status) = pipe.process(&frame, &mut tracker) else { continue };
        if !matches!(status.state, TrackingState::Tracking | TrackingState::Slow) {
            assert_eq!(tracker.keyframes().len(), before, "a frame without a place was stored");
            continue;
        }
        placed.frames += 1;
        placed.after.get_or_insert(look + 1);
        let want = compose(&start.inverse(), &MockDevice::scan_truth(config, motion, i));
        // The scanner looks along +y: the error where the scene is, not at the scanner.
        let at = Vec3::Y * 350.0;
        placed.worst_mm = placed.worst_mm.max(want.transform_point3(at).distance(status.current_pose.transform_point3(at)));
        placed.worst_deg = placed.worst_deg.max(want.rotation.angle_between(status.current_pose.rotation).to_degrees());
    }
    (stopped(pipe, tracker), placed)
}

#[derive(Debug, Default)]
struct Placed {
    frames: usize,
    after: Option<usize>,
    worst_mm: f32,
    worst_deg: f32,
}

/// The rules a new capture runs with (`dot_place`), colour pictures included as in the app's default.
fn continued(tracking: TrackingMode) -> (ScanConfig, PipelineOptions) {
    let config = ScanConfig { color_texture: true, ..handheld(tracking) };
    assert!(scancraft_pipeline::dot_place_default(&config));
    (config, PipelineOptions { dot_place: true, ..Default::default() })
}

/// Continue Pass through the app's real path (review F3, 2026-12-27): a fresh pipeline and the pass's
/// tracker made from what was stored. The scanner's place comes from the pictures of the frames the
/// dot tracker was placed by: right where the scan stopped, looking back at an earlier part, and,
/// after the second capture, on what either of them saw.
#[test]
fn continue_pass_finds_its_place_in_what_every_capture_saw() {
    let motion = MockMotion { paper: 1, ..MockMotion::default() };
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let (config, options) = continued(tracking);
        // The same way in one go: how far this tracking drifts by itself.
        let whole = capture(&config, &options, Tracker::new(), &motion, 1..=69, 1).1;
        println!("{tracking:?}: without a stop {whole:?}");
        let check = |name: &str, p: Placed| {
            println!("{tracking:?} {name}: {p:?}");
            // About a second. Looking back in Feature takes 9 looks on Windows and 12 on Linux (rounding).
            assert!(p.after.is_some_and(|n| n <= 15), "{tracking:?} {name}: {p:?}");
            assert!(p.worst_mm < whole.worst_mm + 2.0 && p.worst_deg < whole.worst_deg + 1.0, "{tracking:?} {name}: {p:?} against {whole:?}");
        };
        let pass = capture(&config, &options, Tracker::new(), &motion, 1..=40, 1).0;
        let again = |pass: &Tracker, seen| {
            let mut copy = Tracker::from_keyframes(pass.config.clone(), pass.keyframes().iter().map(|k| Keyframe::from_data(k.to_data())).collect());
            copy.set_place_frames(pass.place_frames().to_vec());
            capture(&config, &options, copy, &motion, seen, 1)
        };
        check("looking back", again(&pass, 8..=27).1);
        let (both, on) = again(&pass, 41..=69);
        assert!(on.frames >= 20, "{on:?}");
        check("going on", on);
        assert!(both.place_frames().len() > pass.place_frames().len());
        check("back in the first capture", again(&both, 8..=27).1);
        check("back in the second capture", again(&both, 58..=69).1);
    }
}

/// Review finding 7 (2026-12-27): a stretch the user discarded gives no place, but it stays with the
/// pass through the next capture. Undo brings its frames back, and the scanner is placed by them again.
#[test]
fn a_discarded_stretch_that_comes_back_gives_places_again() {
    let motion = MockMotion { paper: 1, ..MockMotion::default() };
    let (config, options) = continued(TrackingMode::Color);
    let mut pass = capture(&config, &options, Tracker::new(), &motion, 1..=60, 1).0;
    let kept: Vec<PlaceFrame> = pass.place_frames().to_vec();
    let stretch: Vec<u64> = pass.keyframes().iter().map(|k| k.id).filter(|&id| id >= 25).collect();
    let flags = |discarded| stretch.iter().map(|&id| (id, discarded)).collect::<Vec<_>>();
    let places = |t: &Tracker| t.place_frames().iter().filter(|f| t.is_place(f)).count();
    pass.set_discarded_many(&flags(true));
    let left = places(&pass);
    assert!(left >= 2 && left < kept.len(), "{left} of {}", kept.len());

    let (mut pass, placed) = capture(&config, &options, pass, &motion, 8..=20, 1);
    assert!(placed.frames >= 5, "{placed:?}");
    assert_eq!(places(&pass), pass.place_frames().len() - (kept.len() - left), "the discarded ones do not count");
    pass.set_discarded_many(&flags(false));
    assert_eq!(places(&pass), pass.place_frames().len());
    for k in &kept {
        assert!(pass.place_frames().iter().any(|f| f.stored == k.stored && f.frame.pose == k.frame.pose && f.picture == k.picture), "{} is gone", k.stored);
    }
    let (pass, back) = capture(&config, &options, pass, &motion, 48..=60, 1);
    println!("in the stretch that came back: {back:?}");
    assert!(back.after.is_some_and(|n| n <= 10) && back.worst_mm < 5.0 && back.worst_deg < 2.0, "{back:?}");
    assert!(kept.iter().all(|k| pass.place_frames().iter().any(|f| f.stored == k.stored && f.picture == k.picture)));
}

/// A turntable pass on the dots looks for its place on the laser lines (the desk in its pictures stands
/// still while the object turns), and never finds it: the app refuses to continue one
/// (`locate_blocked_with`). Two scenes, two prints, 1 and 3 degrees a picture, going on and looking back,
/// both trackings: 0 pictures placed (review finding 3, 2026-12-27). One of them is kept here.
#[test]
fn a_continued_turntable_pass_finds_no_place() {
    let motion = MockMotion { turntable_step_rad: 3.0f32.to_radians(), smooth_textured_vase: true, paper: 1, ..MockMotion::default() };
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let config = ScanConfig { color_texture: true, ..turntable(tracking) };
        assert!(!scancraft_pipeline::dot_place_default(&config));
        let (pass, first) = capture(&config, &PipelineOptions::default(), Tracker::new(), &motion, 1..=30, 1);
        assert_eq!(first.frames, 30, "{tracking:?}");
        let (pass, on) = capture(&config, &PipelineOptions::default(), pass, &motion, 31..=60, 1);
        assert_eq!((on.frames, pass.place_frames().len()), (0, 0), "{tracking:?}: one that is placed could be continued");
    }
}

/// While a continued pass cannot find its place, NO frame is placed or stored: a scanner that looks at
/// something never scanned, a pass that kept no place frames (no colour pictures: the app refuses to
/// continue it), and one captured before `dot_place`, whose place was looked for on the laser lines
/// (replays run it as it was: the lines are too sparse for the dots, it never located).
#[test]
fn continue_pass_that_cannot_locate_fuses_nothing() {
    let motion = MockMotion { paper: 1, ..MockMotion::default() };
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let (config, options) = continued(tracking);
        let (pass, _) = capture(&config, &options, Tracker::new(), &motion, 1..=40, 1);
        let frames = pass.keyframes().len();
        assert!(frames >= 20, "{tracking:?}: the first pass stored {frames} frames");
        let again = |options: &PipelineOptions, place: Vec<PlaceFrame>, motion: &MockMotion, seen| {
            let mut copy = Tracker::from_keyframes(pass.config.clone(), pass.keyframes().iter().map(|k| Keyframe::from_data(k.to_data())).collect());
            copy.set_place_frames(place);
            let (after, placed) = capture(&config, options, copy, motion, seen, 1);
            assert_eq!(placed.frames, 0, "{tracking:?}: {placed:?}");
            assert_eq!(after.keyframes().len(), frames);
            after
        };
        assert!(pass.has_place_frames());
        // The same shapes on another print: they alone do not say that it is the same place.
        let other = MockMotion { paper: 2, ..motion };
        let after = again(&options, pass.place_frames().to_vec(), &other, 41..=60);
        assert_eq!(after.place_frames().len(), pass.place_frames().len(), "a capture that found no place takes none away");
        for seen in [41..=60, 8..=27] {
            again(&options, Vec::new(), &motion, seen.clone());
            again(&PipelineOptions::default(), pass.place_frames().to_vec(), &motion, seen);
        }
    }
    // Without colour pictures there is nothing to find the place on.
    let (config, options) = continued(TrackingMode::Feature);
    let (pass, _) = capture(&ScanConfig { color_texture: false, ..config }, &options, Tracker::new(), &motion, 1..=20, 1);
    assert!(!pass.has_place_frames());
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
