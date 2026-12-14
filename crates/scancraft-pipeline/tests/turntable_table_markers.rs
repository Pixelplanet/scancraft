//! Turntable passes with marker stickers on the turntable AND on the static table it stands on
//! (`MockMotion::table_markers`): two rigid marker sets in view. The marker tracker of a turntable
//! pass must take the table's markers for the static scene (`scancraft_markers::split`) and track
//! the object with the turntable's markers only; nothing of the table may enter the pass's marker
//! map or a captured Global Marker map. Handheld passes keep one map and only warn.
//!
//! Before 2026-12-12 the same scenes stayed at "no motion" with more table markers than turntable
//! markers in view, missed every step of a turntable turned in steps and put 10-60 table markers
//! into the map (`docs/reports/2026-12-12-turntable-markers.md`).
//!
//! `cargo test --release -p scancraft-pipeline --test turntable_table_markers -- --nocapture`

use glam::{Quat, Vec3};
use scancraft_core::{DepthMap, SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion, MockPart, MockSway, MOCK_MARKERS, MOCK_TABLE_MARKERS};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_markers::StoredMarkerMap;
use scancraft_pipeline::{pipeline_with, DepthSource, FrameGeometry, GlobalMarkerStep, ImageOverlay, PassPipeline, PipelineOptions, TurntableFilter};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

const MIN_MM: f32 = 250.0;
const MAX_MM: f32 = 500.0;

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

/// Stand-in for laser lines (as in `examples/turntable_markers.rs`): the depth image's points on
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
        Some(FrameGeometry { cloud: lines.to_point_cloud(MIN_MM, MAX_MM), depth: None })
    }

    fn pose_led(&self) -> bool {
        true
    }
}

struct Scene {
    frames: Vec<SensorFrame>,
    truth: Vec<Transform>,
}

fn scene(motion: MockMotion, n: u64) -> Scene {
    let render = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, tracking: TrackingMode::Marker, color_texture: false, ..ScanConfig::default() };
    Scene {
        frames: (1..=n).map(|i| MockDevice::scan_frame(&render, &motion, i)).collect(),
        truth: (1..=n).map(|i| MockDevice::scan_truth(&render, &motion, i)).collect(),
    }
}

#[derive(Debug, Default)]
struct Run {
    tracked: usize,
    lost: usize,
    /// Tracked frames more than 1 deg or 5 mm off the truth.
    bad: usize,
    max_rot_deg: f32,
    max_trans_mm: f32,
    /// Measured and true turn between the first and the last tracked frame, degrees.
    turn: (f32, f32),
    /// Map markers on a turntable sticker (within 2 mm, turntable frame) and the others.
    map: (usize, usize),
    /// Fused points off the turntable (on the static table or outside the disc), share.
    table_share: f32,
    /// Fused points off the turntable (`table_share` of them).
    off_points: usize,
    /// The last overlay with marker groups.
    overlay: Option<ImageOverlay>,
    /// Every fused point in the turntable's frame.
    fused: Vec<Vec3>,
    /// Turntable <- the pass's world.
    to_turntable: Transform,
    /// What the scenery watch decided about the points it judged.
    counts: Option<scancraft_pipeline::scenery::SceneryCounts>,
}

fn tracker() -> Tracker {
    Tracker::with_config(TrackerConfig { fusion_voxel_mm: 1.0, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() })
}

/// Markers on a true turntable sticker (within 2 mm in the turntable frame) and the others.
fn map_stats(map: &[Vec3]) -> (usize, usize) {
    let on = map.iter().filter(|p| MOCK_MARKERS.iter().any(|m| Vec3::new(m[0], m[1], 0.0).distance(**p) <= 2.0)).count();
    (on, map.len() - on)
}

fn run_pipeline(mut pipeline: PassPipeline, scene: &Scene) -> Run {
    let mut tracker = tracker();
    let mut run = Run::default();
    let mut first: Option<(Transform, Transform)> = None;
    // The first pose of a pass that never started a model (stopped while its frames were held).
    let mut first_any: Option<(Transform, Transform)> = None;
    let mut last = None;
    for (frame, t) in scene.frames.iter().zip(&scene.truth) {
        let was_turntable = pipeline.selects_volume();
        let status = pipeline.process(frame, &mut tracker);
        if !was_turntable && pipeline.selects_volume() {
            assert!(run.tracked > 0, "started handheld");
            assert!(tracker.keyframes().is_empty() && tracker.fused_points().is_empty(), "handheld data survived");
            assert!(pipeline.marker_handles().unwrap().0.lock().unwrap().is_empty());
            first = None;
            last = None;
            run = Run::default();
        }
        let Some(status) = status else { continue };
        if let Some(o) = pipeline.overlay().filter(|o| o.sets.is_some() || o.two_groups) {
            run.overlay = Some(o);
        }
        if status.pose_without_points {
            first_any.get_or_insert((*t, status.current_pose));
        }
        match status.state {
            TrackingState::Lost => {
                run.lost += 1;
                continue;
            }
            TrackingState::Idle => continue,
            _ => {}
        }
        // A pose without a model: the points that start it are still held back.
        if status.pose_without_points && !tracker.has_model() {
            continue;
        }
        run.tracked += 1;
        let (t0, p0) = *first.get_or_insert((*t, status.current_pose));
        let want = compose(&t0.inverse(), t);
        let got = compose(&p0.inverse(), &status.current_pose);
        let (rot, trans) = (want.rotation.angle_between(got.rotation).to_degrees(), (want.translation - got.translation).length());
        run.max_rot_deg = run.max_rot_deg.max(rot);
        run.max_trans_mm = run.max_trans_mm.max(trans);
        if rot > 1.0 || trans > 5.0 {
            run.bad += 1;
        }
        last = Some((want, got));
    }
    pipeline.flush_deferred(&mut tracker);
    run.counts = pipeline.scenery_counts();
    if let Some(c) = &run.counts {
        println!("  scenery counts: {c:?}");
    }
    let (t0, p0) = first.or(first_any).expect("tracking started");
    let to_turntable = compose(&t0, &p0.inverse());
    if let Some((want, got)) = last {
        run.turn = (got.rotation.angle_between(Quat::IDENTITY).to_degrees(), want.rotation.angle_between(Quat::IDENTITY).to_degrees());
    }
    run.to_turntable = to_turntable;
    let points: Vec<Vec3> = tracker.fused_points().iter().map(|p| to_turntable.transform_point3(Vec3::from(p.position))).collect();
    let off = points.iter().filter(|p| p.z < -3.0 || p.x.hypot(p.y) > 107.0).count();
    assert!(!points.is_empty(), "expected fused geometry");
    run.table_share = off as f32 / points.len().max(1) as f32;
    run.off_points = off;
    run.fused = points.clone();
    let map: Vec<Vec3> =
        pipeline.marker_handles().map(|(m, _)| m.lock().unwrap().positions().into_iter().map(|p| to_turntable.transform_point3(p)).collect()).unwrap_or_default();
    run.map = map_stats(&map);
    run
}

fn pass(scene: &Scene, tracking: TrackingMode, laser: bool, motion: TurntableMode) -> Run {
    pass_with(scene, tracking, laser, motion, false)
}

/// [`pass`]; `drop_unhidden` turns on `TurntableConfig::drop_unhidden_scenery` (the stronger crop
/// that also drops scenery nothing ever hid: it can cost a surface of revolution wider than the
/// ring of stickers).
fn pass_with(scene: &Scene, tracking: TrackingMode, laser: bool, motion: TurntableMode, drop_unhidden: bool) -> Run {
    let config = ScanConfig {
        light: if laser { LightSource::CrossLines } else { LightSource::FullFieldHd },
        tracking,
        turntable_mode: motion,
        color_texture: false,
        ..ScanConfig::default()
    };
    let mut options = PipelineOptions::default();
    options.turntable.drop_unhidden_scenery = drop_unhidden;
    let mut pipeline = pipeline_with(&config, MIN_MM, MAX_MM, &options).unwrap();
    if laser {
        pipeline.depth = match motion {
            TurntableMode::HandheldFreeform | TurntableMode::Auto => Box::new(CrossStandIn),
            _ => {
                let mut filter = TurntableFilter::new(Box::new(CrossStandIn), options.turntable.clone());
                filter.defer_lines();
                Box::new(filter)
            }
        };
    }
    run_pipeline(pipeline, scene)
}

fn print(name: &str, r: &Run) {
    println!(
        "{name}: tracked {} lost {} bad {} | err {:.2} deg {:.1} mm | turn {:.1} of {:.1} | map {}+{} | table {:.1} %",
        r.tracked,
        r.lost,
        r.bad,
        r.max_rot_deg,
        r.max_trans_mm,
        r.turn.0,
        r.turn.1,
        r.map.0,
        r.map.1,
        100.0 * r.table_share
    );
}

/// Everything fused off the turntable (static scenery) was counted by the judgement: the scenery
/// the crop could not tell from a surface of revolution is kept as `undecided`, the rest of the
/// points off the platter lie inside the markers' safety circle (`kept_marker_reach`, `kept_at_axis`).
/// What is not in these counts would be fused without the judgement knowing.
fn assert_off_points_counted(name: &str, r: &Run) {
    let c = r.counts.expect("a laser turntable pass counts what it judged");
    let accounted = (c.kept_undecided + c.kept_marker_reach + c.kept_at_axis + c.kept_capture_volume) as usize;
    println!("  {name}: {} fused points off the turntable ({:.1} %), counted: undecided {} + inside the circle {} + capture volume {}", r.off_points, 100.0 * r.table_share, c.kept_undecided, c.kept_marker_reach + c.kept_at_axis, c.kept_capture_volume);
    assert!(r.off_points <= accounted, "{name}: {} points off the turntable were fused, only {accounted} are counted as kept without a decision", r.off_points);
}

/// The pose follows the turn within `deg` / `mm` in every tracked frame, and the map holds the
/// turntable's stickers only (one stray within 2 mm of none is tolerated: a sticker seen at a
/// grazing angle).
fn assert_follows(name: &str, r: &Run, deg: f32, mm: f32, max_lost: usize) {
    assert_follows_from(name, r, deg, mm, max_lost, 20);
}

/// [`assert_follows`] with at least `min_tracked` frames tracked (a turntable turned in steps
/// gives one new frame per step: the still frames between repeat the same IR pair and are skipped).
fn assert_follows_from(name: &str, r: &Run, deg: f32, mm: f32, max_lost: usize, min_tracked: usize) {
    print(name, r);
    assert!(r.tracked >= min_tracked, "{name}: {} frames tracked", r.tracked);
    assert!(r.lost <= max_lost, "{name}: {} frames lost", r.lost);
    assert!(r.max_rot_deg <= deg && r.max_trans_mm <= mm, "{name}: pose error {:.2} deg / {:.1} mm", r.max_rot_deg, r.max_trans_mm);
    assert!((r.turn.0 - r.turn.1).abs() <= deg, "{name}: turned {:.1} deg of {:.1}", r.turn.0, r.turn.1);
    assert!(r.map.0 >= 8 && r.map.1 <= 1, "{name}: map {}+{} (turntable stickers + others)", r.map.0, r.map.1);
}

#[test]
fn review_non_fixed_lines_cannot_start_the_object_model() {
    use scancraft_slam::{PoseHint, HintKind};
    struct Uncertain(bool);
    impl scancraft_pipeline::PoseEstimator for Uncertain {
        fn name(&self) -> &'static str { "uncertain" }
        fn estimate(&mut self, _: &SensorFrame, _: &FrameGeometry, _: &Transform) -> Option<PoseHint> {
            self.0.then_some(PoseHint { kind: HintKind::Prior, pose: Transform::default() })
        }
    }
    let s = scene(Default::default(), 2);
    for prior in [true, false] {
        let config = ScanConfig { tracking: TrackingMode::Marker, turntable_mode: TurntableMode::TurntableContinuous, ..Default::default() };
        let mut p = pipeline_with(&config, MIN_MM, MAX_MM, &PipelineOptions::default()).unwrap();
        let mut filter = TurntableFilter::new(Box::new(CrossStandIn), Default::default()).with_region(scancraft_pipeline::TurntableRegion {
            normal: Vec3::Z, offset: 1000., center: Vec3::Z * 1000., radius_mm: 80., height_mm: 100., plane_margin_mm: 3.,
        });
        filter.defer_lines();
        p.depth = Box::new(filter);
        p.pose = Some(Box::new(Uncertain(prior)));
        let mut t = tracker();
        assert!(CrossStandIn.process(&s.frames[0]).unwrap().cloud.len() > 50);
        for f in &s.frames { let _ = p.process(f, &mut t); }
        t.flush();
        assert!(t.keyframes().is_empty() && t.fused_points().is_empty(), "prior={prior}");
    }
}

#[test]
fn auto_restarts_from_a_clean_model_and_follows_the_part() {
    // 1 degree a frame: the laser pass fuses nothing until the turn has shown what is static (80 degrees).
    let s = scene(MockMotion { turntable_step_rad: 1.0f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), ..Default::default() }, 230);
    for (mode, laser) in [(TrackingMode::Marker, false), (TrackingMode::GlobalMarker, true)] {
        let run = pass(&s, mode, laser, TurntableMode::Auto);
        assert!(run.overlay.as_ref().is_some_and(|o| o.sets.is_some()), "never switched");
        assert_follows("automatic", &run, 1., 5., 2);
        if laser {
            assert_off_points_counted("automatic", &run);
            assert!(run.table_share < 0.4, "static share {}", run.table_share);
            let strict = pass_with(&s, mode, laser, TurntableMode::Auto, true);
            assert!(strict.table_share < 0.001, "static share with the stronger crop {}", strict.table_share);
        }
    }
    let hand = pass(&s, TrackingMode::Marker, false, TurntableMode::HandheldFreeform);
    assert!(hand.overlay.is_some_and(|o| o.sets.is_none()));
}

#[test]
fn replay_uses_the_recorded_switch_even_when_the_probe_would_switch_earlier() {
    let s = scene(MockMotion { turntable_step_rad: 1.5f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), ..Default::default() }, 36);
    let config = ScanConfig { tracking: TrackingMode::Marker, turntable_mode: TurntableMode::Auto, ..Default::default() };
    let mut p = pipeline_with(&config, MIN_MM, MAX_MM, &PipelineOptions::default()).unwrap();
    let mut t = tracker();
    let boundary = s.frames[30].timestamp_ms;
    p.replay_turntable_at(boundary);
    for frame in &s.frames {
        let _ = p.process(frame, &mut t);
        assert_eq!(p.selects_volume(), frame.timestamp_ms >= boundary);
    }
}

#[test]
fn auto_map_capture_keeps_the_shared_handles_and_only_observations_after_the_switch() {
    let s = scene(MockMotion { turntable_step_rad: 1.5f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), ..Default::default() }, 48);
    let config = ScanConfig { tracking: TrackingMode::GlobalMarker, turntable_mode: TurntableMode::Auto, ..Default::default() };
    let options = PipelineOptions { global_markers: GlobalMarkerStep::CaptureMap, ..Default::default() };
    let mut p = pipeline_with(&config, MIN_MM, MAX_MM, &options).unwrap();
    let (map, observations) = p.marker_handles().unwrap();
    let mut t = tracker();
    let mut switched = None;
    for frame in &s.frames {
        p.markers_only(frame, &mut t);
        if p.selects_volume() && switched.is_none() {
            assert!(observations.lock().unwrap().is_empty());
            switched = Some(frame.frame_index);
        }
    }
    let boundary = switched.expect("two groups");
    assert!(!map.lock().unwrap().is_empty());
    let obs = observations.lock().unwrap();
    assert!(!obs.is_empty() && obs.iter().all(|o| o.frame_index > boundary));
}

#[test]
fn marker_tracking_follows_the_turntable_with_more_table_markers_than_turntable_markers_in_view() {
    // 26 table stickers: 8-13 of them in view, more than the turntable's.
    let s = scene(MockMotion { turntable_step_rad: 2.0f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), ..MockMotion::default() }, 61);
    for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker] {
        for motion in [TurntableMode::TurntableContinuous, TurntableMode::TurntableStep] {
            let r = pass(&s, tracking, false, motion);
            assert_follows(&format!("{tracking:?} {motion:?} Full-field"), &r, 0.8, 5.0, 0);
            assert!(r.table_share < 0.005, "only the turntable's object is fused ({:.1} % off it)", 100.0 * r.table_share);
            let sets = r.overlay.and_then(|o| o.sets).expect("the overlay reports the marker groups");
            assert!(sets.table >= 5 && sets.table_known >= 8, "table markers recognised: {sets:?}");
            assert!(!sets.scanner_moved, "a tripod does not move");
        }
    }
    // Laser lines are pose-led: the markers alone carry the pose (a longer turn: the first 80 degrees are held).
    let s = scene(MockMotion { turntable_step_rad: 2.0f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), ..MockMotion::default() }, 121);
    let r = pass(&s, TrackingMode::Marker, true, TurntableMode::TurntableContinuous);
    assert_follows("Marker Cross Lines stand-in", &r, 0.8, 5.0, 4);
    assert_off_points_counted("Marker Cross Lines stand-in", &r);
    assert!(r.table_share < 0.25, "static share {}", r.table_share);
    let strict = pass_with(&s, TrackingMode::Marker, true, TurntableMode::TurntableContinuous, true);
    assert!(strict.table_share < 0.001, "static share with the stronger crop {}", strict.table_share);
}

#[test]
fn raised_platter_keeps_static_stripes_out() {
    let s = scene(MockMotion { platter_height_mm: 30., turntable_step_rad: 2f32.to_radians(),
        table_markers: MOCK_TABLE_MARKERS.len(), ..Default::default() }, 121);
    let r = pass(&s, TrackingMode::Marker, true, TurntableMode::TurntableContinuous);
    assert_follows("raised platter laser", &r, 0.8, 5., 4);
    assert!(r.overlay.clone().unwrap().sets.unwrap().table_known >= 6);
    assert_off_points_counted("raised platter laser", &r);
    assert!(r.table_share < 0.25, "static share {}", r.table_share);
    let strict = pass_with(&s, TrackingMode::Marker, true, TurntableMode::TurntableContinuous, true);
    assert!(strict.table_share < 0.001, "static share with the stronger crop {}", strict.table_share);

    // Exercise a known correct top as well as the estimated stripe plane.
    let config = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker,
        turntable_mode: TurntableMode::TurntableContinuous, ..Default::default() };
    let mut pipeline = pipeline_with(&config, MIN_MM, MAX_MM, &Default::default()).unwrap();
    let sensor = s.truth[0].inverse();
    let normal = sensor.rotation * Vec3::Z;
    let center = sensor.translation;
    let top = scancraft_pipeline::TurntableRegion { center, normal, offset: normal.dot(center),
        radius_mm: 100., height_mm: 130., plane_margin_mm: 3. };
    let mut filter = TurntableFilter::new(Box::new(CrossStandIn), scancraft_pipeline::TurntableConfig { drop_unhidden_scenery: true, ..Default::default() }).with_region(top);
    filter.defer_lines();
    pipeline.depth = Box::new(filter);
    let known = run_pipeline(pipeline, &s);
    assert_follows("known raised top", &known, 0.8, 5., 4);
    assert!(known.table_share < 0.001, "static share {}", known.table_share);
}

#[test]
fn a_turntable_turned_in_steps_is_followed_past_the_table_markers() {
    // 16 degree jumps every 8 frames (the frames between are repeats of the same IR pair).
    let s = scene(MockMotion { turntable_step_rad: 2.0f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), turn_every: 8, ..MockMotion::default() }, 81);
    let r = pass(&s, TrackingMode::Marker, false, TurntableMode::TurntableStep);
    // 10 steps: every step is a tracked frame.
    assert_follows_from("Marker steps Full-field", &r, 0.8, 5.0, 0, 10);
    assert!(r.turn.1 >= 150.0, "the scene turned {:.0} deg", r.turn.1);
    // (the first steps are held back until the turn shows what is static: 80 degrees; a longer
    // turn than the Full-field pass above, whose measured angle folds at 180)
    let s = scene(MockMotion { turntable_step_rad: 2.0f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), turn_every: 8, ..MockMotion::default() }, 161);
    let r = pass(&s, TrackingMode::Marker, true, TurntableMode::TurntableStep);
    assert_follows_from("Marker steps Cross Lines stand-in", &r, 0.8, 5.0, 2, 5);
    assert_off_points_counted("Marker steps Cross Lines stand-in", &r);
    assert!(r.table_share < 0.2, "static share {}", r.table_share);
    let strict = pass_with(&s, TrackingMode::Marker, true, TurntableMode::TurntableStep, true);
    assert!(strict.table_share < 0.001, "static share with the stronger crop {}", strict.table_share);
}

#[test]
fn a_held_scanner_over_a_turning_turntable_keeps_the_table_markers_and_the_table_out() {
    let s = scene(
        MockMotion { turntable_step_rad: 2.0f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), sway: Some(MockSway::default()), ..MockMotion::default() },
        61,
    );
    let r = pass(&s, TrackingMode::Marker, false, TurntableMode::TurntableContinuous);
    assert_follows("held Marker Full-field", &r, 0.8, 5.0, 0);
    // The turntable region follows the table's markers (the sway is up to 15 degrees).
    assert!(r.table_share < 0.02, "{:.1} % of the fused points are off the turntable", 100.0 * r.table_share);
    assert!(r.overlay.and_then(|o| o.sets).is_some_and(|s| s.scanner_moved), "the held scanner's motion is seen");
}

#[test]
fn a_marker_map_captured_on_the_turning_turntable_holds_only_the_turntable() {
    let s = scene(MockMotion { turntable_step_rad: 2.0f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), ..MockMotion::default() }, 61);
    let config = ScanConfig { tracking: TrackingMode::GlobalMarker, turntable_mode: TurntableMode::TurntableContinuous, color_texture: false, ..ScanConfig::default() };
    let options = PipelineOptions { global_markers: GlobalMarkerStep::CaptureMap, ..PipelineOptions::default() };
    let mut pipeline = pipeline_with(&config, MIN_MM, MAX_MM, &options).unwrap();
    let mut tracker = tracker();
    let (map, observations) = pipeline.marker_handles().unwrap();
    let mut first = None;
    for (frame, t) in s.frames.iter().zip(&s.truth) {
        if let Some(st) = pipeline.markers_only(frame, &mut tracker) {
            if st.state == TrackingState::Tracking {
                first.get_or_insert((*t, st.current_pose));
            }
        }
    }
    let (stored, report) = StoredMarkerMap::captured("turntable", &map, &observations);
    let (t0, p0) = first.expect("the capture tracked");
    let positions: Vec<Vec3> = stored.map.positions().into_iter().map(|p| compose(&t0, &p0.inverse()).transform_point3(p)).collect();
    let (on, off) = map_stats(&positions);
    println!("capture: {on} + {off} markers, refine {:.3} -> {:.3} mm, {} pruned", report.rms_before_mm, report.rms_after_mm, report.pruned);
    assert!(on >= 12 && off == 0, "captured map {on}+{off}");
    assert!(stored.usable() && !StoredMarkerMap::doubtful(&report, stored.len()));

    // Step 2 against it, with the table's markers in view.
    let options = PipelineOptions { global_markers: GlobalMarkerStep::Track(stored.map.clone()), ..PipelineOptions::default() };
    let r = run_pipeline(pipeline_with(&config, MIN_MM, MAX_MM, &options).unwrap(), &s);
    assert_follows("GM step 2 on the captured map", &r, 0.8, 5.0, 0);
}

#[test]
fn handheld_marker_passes_say_when_the_markers_move_in_two_groups() {
    // Motion left on Handheld over a turning turntable with table markers: the tracker keeps its
    // one map (handheld tracking is unchanged) and the overlay says the markers move in groups.
    let s = scene(MockMotion { turntable_step_rad: 2.0f32.to_radians(), table_markers: 13, ..MockMotion::default() }, 61);
    let r = pass(&s, TrackingMode::Marker, false, TurntableMode::HandheldFreeform);
    print("Handheld Marker", &r);
    let o = r.overlay.expect("a marker overlay");
    assert!(o.two_groups && o.sets.is_none(), "two groups flagged, no turntable split: {:?} {:?}", o.two_groups, o.sets);

    // Turntable markers only: no warning.
    let s = scene(MockMotion { turntable_step_rad: 2.0f32.to_radians(), ..MockMotion::default() }, 61);
    let r = pass(&s, TrackingMode::Marker, false, TurntableMode::HandheldFreeform);
    assert!(r.overlay.is_none_or(|o| !o.two_groups), "one rigid group, no warning");
}

// ---- Part coverage and static scenery (round 4) ------------------------------------------------
//
// Cross Lines + Marker on a turntable (laser stand-in), a part of known shape. Every scene runs twice,
// with the crop and with `TurntableConfig::line_crop = false` (every stripe point is fused), and the
// fused points are compared with the part's true surface: the crop must keep what the uncropped
// scene covers, and nothing that does not turn with the platter may be fused.

/// A cropped or uncropped marker laser pass over `scene`.
fn laser_pass(scene: &Scene, crop: bool) -> Run {
    laser_pass_with(scene, crop, false)
}

/// [`laser_pass`] with `drop_unhidden_scenery` (the stronger crop) as given.
fn laser_pass_with(scene: &Scene, crop: bool, drop_unhidden: bool) -> Run {
    let config = ScanConfig {
        light: LightSource::CrossLines,
        tracking: TrackingMode::Marker,
        turntable_mode: TurntableMode::TurntableContinuous,
        color_texture: false,
        ..ScanConfig::default()
    };
    let options = PipelineOptions::default();
    let mut pipeline = pipeline_with(&config, MIN_MM, MAX_MM, &options).unwrap();
    let mut filter = TurntableFilter::new(Box::new(CrossStandIn), scancraft_pipeline::TurntableConfig { line_crop: crop, drop_unhidden_scenery: drop_unhidden, ..options.turntable.clone() });
    filter.defer_lines();
    pipeline.depth = Box::new(filter);
    run_pipeline(pipeline, scene)
}

/// Share of `surface` that has a fused point within `reach` mm.
fn coverage(fused: &[Vec3], surface: &[Vec3], reach: f32) -> f32 {
    let cell = |p: Vec3| [(p.x / reach).floor() as i32, (p.y / reach).floor() as i32, (p.z / reach).floor() as i32];
    let mut grid: std::collections::HashMap<[i32; 3], Vec<Vec3>> = std::collections::HashMap::new();
    for p in fused {
        grid.entry(cell(*p)).or_default().push(*p);
    }
    let hit = |q: Vec3| {
        let c = cell(q);
        (-1..=1).any(|dx| (-1..=1).any(|dy| (-1..=1).any(|dz| {
            grid.get(&[c[0] + dx, c[1] + dy, c[2] + dz]).is_some_and(|v| v.iter().any(|p| p.distance(q) <= reach))
        })))
    };
    surface.iter().filter(|q| hit(**q)).count() as f32 / surface.len().max(1) as f32
}

/// Share of the fused points more than `limit` mm from every turning surface (static scenery or noise).
fn off_part_share(fused: &[Vec3], part: MockPart, limit: f32) -> f32 {
    let off = fused.iter().filter(|p| MockDevice::part_distance(part, **p).is_none_or(|d| d > limit)).count();
    off as f32 / fused.len().max(1) as f32
}

/// Runs `motion` cropped and uncropped and checks the round-4 rules: the crop keeps the part
/// surface the uncropped pass covers (0.5 point of the surface at most lost), and only the platter and the part turn into the
/// fused model (`max_off`: share of fused points off them). `scenery` says that the uncropped pass
/// must show static scenery (else the scene would prove nothing).
fn assert_part_kept_and_scenery_out(name: &str, motion: MockMotion, frames: u64, scenery: bool) -> (Run, Run) {
    // Default crop: the wall nothing hides is kept (counted), at most `WALL_KEPT_LIMIT` of the points.
    let kept = assert_part_kept_with_limits(name, motion, frames, scenery, WALL_KEPT_LIMIT, 0.005, TABLE_LEVEL_LIMIT, false);
    // The stronger crop (`drop_unhidden_scenery`): the round 4 limits, nothing but the part above the platter.
    assert_part_kept_with_limits(&format!("{name} (stronger crop)"), motion, frames, scenery, 0.002, 0.005, TABLE_LEVEL_LIMIT, true);
    kept
}

/// What the wall the part never hides may add to the model with the default crop (measured
/// 29-35 % of the fused points above the platter in the scenes with a wall 170-260 mm from the axis).
const WALL_KEPT_LIMIT: f32 = 0.45;

/// Share of the fused points at or below the platter top (z <= 0.5 mm in the turntable frame) that
/// are not on the platter or the part: the table around the platter, with the plane the table
/// stickers fitted cutting it 3 mm above itself. A surface of revolution (the table is one) that a
/// fixed stripe cannot tell from the platter is kept, so a rim of table level near the wall's foot
/// stays (about 0.3 % of the points at radius 160-180 mm in these scenes: the fitted plane is a few
/// millimetres off there). Above the platter (`max_off`) nothing but the part may be fused.
const TABLE_LEVEL_LIMIT: f32 = 0.05;

/// As [`assert_part_kept_and_scenery_out`] with looser limits for the share of fused points off the
/// turning surfaces (`max_off`) and the part coverage the crop may lose (`max_loss`), for a scene
/// whose table stickers the marker split cannot place.
fn assert_part_kept_with_limits(name: &str, motion: MockMotion, frames: u64, scenery: bool, max_off: f32, max_loss: f32, max_level: f32, drop_unhidden: bool) -> (Run, Run) {
    let s = scene(motion, frames);
    let open = laser_pass(&s, false);
    let cut = laser_pass_with(&s, true, drop_unhidden);
    let surface = MockDevice::part_surface(motion.part, 2.0);
    let (open_cover, cut_cover) = (coverage(&open.fused, &surface, 2.5), coverage(&cut.fused, &surface, 2.5));
    let (open_off, cut_off) = (off_part_share(&open.fused, motion.part, 3.0), off_part_share(&cut.fused, motion.part, 3.0));
    let above = |fused: &[Vec3], high: bool| {
        let n = fused.iter().filter(|p| (p.z > 0.5) == high && MockDevice::part_distance(motion.part, **p).is_none_or(|d| d > 3.0)).count();
        n as f32 / fused.len().max(1) as f32
    };
    let (cut_above, cut_level) = (above(&cut.fused, true), above(&cut.fused, false));
    println!("{name}: off the part: above the platter {:.3} %, at table level {:.3} %", 100. * cut_above, 100. * cut_level);
    println!("{name}: pose error uncropped {:.2} deg {:.1} mm bad {} lost {}, cropped {:.2} deg {:.1} mm bad {} lost {}, map {:?}", open.max_rot_deg, open.max_trans_mm, open.bad, open.lost, cut.max_rot_deg, cut.max_trans_mm, cut.bad, cut.lost, cut.map);
    println!(
        "{name}: tracked {}/{} | part coverage uncropped {:.1} % cropped {:.1} % ({} / {} points) | off the turning surfaces: uncropped {:.2} % cropped {:.3} %",
        cut.tracked, open.tracked, 100. * open_cover, 100. * cut_cover, cut.fused.len(), open.fused.len(), 100. * open_off, 100. * cut_off
    );
    // (A step turntable repeats its frames between the steps: one in `turn_every` is processed.)
    let every = motion.turn_every.max(1) as usize;
    let min_cover = if every > 1 { 0.03 } else { 0.15 };
    // (A pass stopped within the first 80 degrees has all its frames held: none is a tracked frame.)
    let min_tracked = if frames < 60 { 0 } else { (frames as usize) / 2 / every };
    assert!(open.tracked >= min_tracked && cut.tracked >= min_tracked, "{name}: tracked {} / {} of {frames}", cut.tracked, open.tracked);
    assert!(cut.max_rot_deg < 1.0 && cut.max_trans_mm < 5.0, "{name}: pose error {:.2} deg {:.1} mm", cut.max_rot_deg, cut.max_trans_mm);
    assert!(open_cover > min_cover, "{name}: the scene shows too little of the part ({open_cover:.2})");
    assert!(cut_cover >= open_cover - max_loss, "{name}: the crop lost part surface: {cut_cover:.3} against {open_cover:.3}");
    // Whatever stays in the model off the turntable was counted by the judgement.
    assert_off_points_counted(name, &cut);
    assert!(cut_above < max_off, "{name}: {:.2} % of the fused points above the platter are not on the part", 100. * cut_above);
    assert!(cut_level < max_level, "{name}: {:.2} % of the fused points at table level are not on the platter", 100. * cut_level);
    if scenery {
        assert!(open_off > 0.03, "{name}: the uncropped scene has no scenery in it ({:.2} %)", 100. * open_off);
    }
    (open, cut)
}

fn bar_motion(part: MockPart) -> MockMotion {
    MockMotion { part, turntable_step_rad: 2f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), ..Default::default() }
}

#[test]
fn a_part_overhanging_the_platter_is_kept_whole() {
    assert_part_kept_and_scenery_out("overhang", bar_motion(MockPart::Overhang), 91, true);
}

#[test]
fn a_part_longer_than_the_sticker_ring_is_kept_whole() {
    assert_part_kept_and_scenery_out("long part", bar_motion(MockPart::Long), 91, true);
}

#[test]
fn stickers_on_a_part_face_with_a_bare_platter_do_not_cut_the_part() {
    let motion = MockMotion { platter_markers: false, ..bar_motion(MockPart::TopStickers) };
    assert_part_kept_and_scenery_out("stickers on the part face", motion, 91, true);
}

#[test]
fn a_static_box_beside_the_turntable_is_not_fused() {
    // The long part makes the old estimate a 250 mm cylinder: the box (110-140 mm) is inside it.
    let motion = MockMotion { scenery_box: true, ..bar_motion(MockPart::Long) };
    assert_part_kept_and_scenery_out("static box", motion, 91, true);
}

#[test]
fn a_platter_raised_over_the_table_keeps_the_part_and_drops_the_scenery() {
    let motion = MockMotion { platter_height_mm: 30., scenery_box: true, ..bar_motion(MockPart::Overhang) };
    assert_part_kept_and_scenery_out("raised platter", motion, 91, true);
}

// A real pass turns the platter a full 360 degrees: a copy of a symmetric or wide part then
// arrives where the part was after a half or quarter turn, and must not pass for static scenery
// (review of round 4, finding 1).

#[test]
fn a_bar_turned_a_full_circle_keeps_both_ends() {
    assert_part_kept_and_scenery_out("long part, 360 deg", bar_motion(MockPart::Long), 181, true);
}

#[test]
fn an_overhanging_part_turned_a_full_circle_is_kept_whole() {
    assert_part_kept_and_scenery_out("overhang, 360 deg", bar_motion(MockPart::Overhang), 181, true);
}

#[test]
fn stickers_on_a_part_face_turned_a_full_circle_do_not_cut_the_part() {
    let motion = MockMotion { platter_markers: false, ..bar_motion(MockPart::TopStickers) };
    assert_part_kept_and_scenery_out("stickers on the part face, 360 deg", motion, 181, true);
}

#[test]
fn a_wide_flat_face_beyond_the_ring_turned_a_full_circle_is_kept() {
    // The plate hides the platter's far side from the marker split here (it reports table "stickers"
    // at random heights), so no table plane is found, none is cut, and the table stays in the model
    // (kept for Clean, 5 % of the points): the part surface is what this test is about.
    // Its coverage differs by +-1 point between runs for reasons other than the crop (with the
    // static test off the cropped run covers 36.3 % against 35.1 % uncropped), so 1.5 points.
    assert_part_kept_with_limits("wide plate, 360 deg", bar_motion(MockPart::Plate), 181, true, 0.3, 0.005, 0.5, false);
}

#[test]
fn a_static_box_beside_a_part_turned_a_full_circle_is_not_fused() {
    let motion = MockMotion { scenery_box: true, ..bar_motion(MockPart::Long) };
    assert_part_kept_and_scenery_out("static box, 360 deg", motion, 181, true);
}

// ---- A moving scanner over a turning platter (round 5) ----------------------------------------
//
// Real passes 5 and 6: the scanner is held in the hand while the platter turns. The model of a
// deferred-lines pass starts only when the first frame is released (after 80 degrees); until then
// the tracker's own pose must follow every fixed marker pose, else the marker estimator is given
// a pose from the first frame as `last_pose` and never matches again.

#[test]
fn a_moving_scanner_over_a_turning_platter_is_tracked_while_frames_are_held() {
    let motion = MockMotion {
        sway: Some(MockSway { yaw_deg: 28.0, elevation_deg: 7.0, distance_mm: 25.0, period_frames: 55.0 }),
        ..bar_motion(MockPart::Overhang)
    };
    let frames = 181;
    let s = scene(motion, frames);
    let open = laser_pass(&s, false);
    let cut = laser_pass(&s, true);
    let surface = MockDevice::part_surface(motion.part, 2.0);
    let (open_cover, cut_cover) = (coverage(&open.fused, &surface, 2.5), coverage(&cut.fused, &surface, 2.5));
    let below = cut.fused.iter().filter(|p| p.z < -3.0 - 8.0).count();
    let share = |high: bool| {
        let n = cut.fused.iter().filter(|p| (p.z > 0.5) == high && MockDevice::part_distance(motion.part, **p).is_none_or(|d| d > 3.0)).count();
        n as f32 / cut.fused.len().max(1) as f32
    };
    let (above, level) = (share(true), share(false));
    println!(
        "moving scanner: tracked {} / {} lost {} / {} bad {} / {} | coverage uncropped {:.1} % cropped {:.1} % | below the table {below} of {} | off the part: above the platter {:.3} %, at table level {:.3} %",
        cut.tracked, open.tracked, cut.lost, open.lost, cut.bad, open.bad, 100. * open_cover, 100. * cut_cover, cut.fused.len(), 100. * above, 100. * level
    );
    assert!(open.tracked as u64 >= frames / 2, "the uncropped control run tracked {} of {frames}", open.tracked);
    assert!(cut.tracked as u64 >= frames / 2, "only {} of {frames} frames tracked while frames were held", cut.tracked);
    assert!(cut.max_rot_deg < 1.0 && cut.max_trans_mm < 5.0, "pose error {:.2} deg {:.1} mm", cut.max_rot_deg, cut.max_trans_mm);
    assert!(open_cover > 0.15, "the control run shows too little of the part ({open_cover:.2})");
    assert!(cut_cover >= open_cover - 0.005, "the crop lost part surface: {cut_cover:.3} against {open_cover:.3}");
    assert_eq!(below, 0, "points below the table were fused");
    // The wall behind the part, seen by a stripe that sweeps with the scanner, is kept (counted as
    // undecided) unless the part hid it: measured 4.0 %, limit 6 %. The table is cut by the plane
    // of the table stickers (a scanner's marker poses scatter by 2.5 mm, `TABLE_LAYER_SLACK_MM`):
    // 0.7 % at table level, limit 2 %.
    assert!(level < 0.02, "{:.2} % of the fused points at table level are not on the platter", 100. * level);
    assert!(above < 0.06, "{:.2} % of the fused points above the platter are not on the part (static scenery)", 100. * above);
    assert_off_points_counted("moving scanner", &cut);
}

// ---- Round 5 scenes: what a crop must never cost, and what it must still keep out -----------
//
// Each runs the pass cropped and uncropped (`assert_part_kept_with_limits`): the crop keeps at
// least the coverage of the uncropped pass (0.5 point of the surface at most lost), nothing but
// the part is fused above the platter, and the scenery at table level stays under a stated share.

#[test]
fn a_centred_flange_wider_than_the_platter_is_kept() {
    // A surface of revolution: the stripe sees the same disc at every angle, so the crop cannot
    // tell it from scenery by its own evidence and must keep it (the table, a revolution surface
    // too, is kept the same way: the limit at table level).
    let motion = MockMotion { platter_markers: false, ..bar_motion(MockPart::Flange) };
    assert_part_kept_with_limits("flange", motion, 181, true, WALL_KEPT_LIMIT, 0.005, 0.1, false);
    // The stronger crop (`drop_unhidden_scenery`) takes the flange's 12 mm side wall for a wall:
    // the trade-off the default avoids (measured: 3.2 points of the part surface lost).
    let s = scene(motion, 181);
    let (open, cut) = (laser_pass(&s, false), laser_pass_with(&s, true, true));
    let surface = MockDevice::part_surface(motion.part, 2.0);
    let (open_cover, cut_cover) = (coverage(&open.fused, &surface, 2.5), coverage(&cut.fused, &surface, 2.5));
    println!("flange, stronger crop: coverage {:.1} % against {:.1} % uncropped", 100. * cut_cover, 100. * open_cover);
    assert!(cut_cover < open_cover - 0.01, "the stronger crop is expected to lose the flange wall ({cut_cover:.3} against {open_cover:.3})");
}

#[test]
fn a_centred_board_beyond_the_sticker_ring_is_kept() {
    let motion = MockMotion { platter_markers: false, ..bar_motion(MockPart::Board) };
    assert_part_kept_with_limits("board", motion, 181, true, WALL_KEPT_LIMIT, 0.005, 0.1, false);
}

#[test]
fn a_tall_slab_hiding_the_wall_for_part_of_the_turn_is_kept_and_the_wall_stays_out() {
    // The slab (220 mm tall, 100 mm wide, 60 mm off the axis) hides the wall behind it when it
    // faces the camera: the wall voxels behind it are then seen only from the other angles.
    // `above` (the wall is the only scenery above the platter) is the wall's share.
    let (_, cut) = assert_part_kept_with_limits("slab in front of the wall", bar_motion(MockPart::Wall), 181, true, 0.2, 0.005, 0.1, false);
    let c = cut.counts.expect("counts");
    println!("slab in front of the wall: {c:?}");
}

#[test]
fn a_pass_without_table_stickers_cuts_no_plane_and_keeps_the_part() {
    // No stickers on the table: no plane is fitted from the stationary table, so no plane cut at
    // all (the stripes' own estimate is a guess). The part is kept; the table is left to Clean.
    let motion = MockMotion { table_markers: 0, ..bar_motion(MockPart::Overhang) };
    assert_part_kept_with_limits("no table stickers", motion, 181, true, WALL_KEPT_LIMIT, 0.005, 0.5, false);
}

#[test]
fn pausing_in_the_first_eighty_degrees_keeps_what_was_scanned() {
    // 40 frames at 2 degrees: the judgement has too little evidence for most points, which are
    // kept and counted, never dropped.
    // Everything is kept, the wall included (10 % of the points above the platter): nothing was
    // judged, the count says so.
    let (_, cut) = assert_part_kept_with_limits("early stop", bar_motion(MockPart::Overhang), 40, false, 0.12, 0.005, 0.5, false);
    let c = cut.counts.expect("counts");
    println!("early stop: {c:?}");
    assert!(c.kept_undecided > 0, "an early stop must report undecided points: {c:?}");
}

#[test]
fn a_turntable_turned_in_45_degree_steps_is_judged_and_keeps_the_part() {
    // 45 degrees every 8 frames, 30 steps = nearly four turns (the turn per step is `turn_every` x
    // `turntable_step_rad`; the simulator repeats the same IR pair between the steps, so only one
    // frame in eight is processed: a step turntable gives the stripes' evidence only once per step).
    let motion = MockMotion { turntable_step_rad: (45f32 / 8.0).to_radians(), turn_every: 8, ..bar_motion(MockPart::Overhang) };
    let (open, cut) = assert_part_kept_with_limits("45 degree steps", motion, 241, false, 0.1, 0.005, 0.5, false);
    println!("45 degree steps: {:?}", cut.counts);
    // One frame in eight is processed, so the share of the true surface is tiny: compare with what
    // the uncropped control run observed of the part instead (every observed sample of the part
    // has a fused point in the cropped run), and require that both runs tracked the same steps.
    let observed: Vec<Vec3> = open.fused.iter().copied().filter(|p| MockDevice::part_distance(motion.part, *p).is_some_and(|d| d <= 1.5)).collect();
    let kept = coverage(&cut.fused, &observed, 1.5);
    println!("45 degree steps: {} observed samples of the part, {:.2} % kept by the crop, poses: control bad {} lost {}, crop bad {} lost {}", observed.len(), 100. * kept, open.bad, open.lost, cut.bad, cut.lost);
    assert!(observed.len() > 100, "the control observed {} samples of the part", observed.len());
    assert!(kept >= 0.99, "the crop kept {:.1} % of what the control observed of the part", 100. * kept);
    assert_eq!((open.bad, cut.bad), (0, 0), "bad poses");
    // The control is valid (it tracked the steps) and the judgement decided: with three steps of
    // evidence the points inside the markers' circle are kept as judged, none are dropped.
    let c = cut.counts.expect("counts");
    assert!(open.tracked >= 20 && cut.tracked >= 20, "tracked {} / {}", cut.tracked, open.tracked);
    assert!(c.kept_judged > 0 && c.dropped_static == 0, "{c:?}");
    // The stronger crop (`drop_unhidden_scenery`) rejects the wall that the part hides at some
    // steps, and still keeps the part.
    let (_, strong) = assert_part_kept_with_limits("45 degree steps (stronger crop)", motion, 241, false, 0.1, 0.005, 0.5, true);
    let sc = strong.counts.expect("counts");
    println!("45 degree steps, stronger crop: {sc:?}");
    assert!(sc.dropped_static > 0, "no wall point was rejected: {sc:?}");
}

// ---- Review of round 5 --------------------------------------------------------------------------

#[test]
fn a_global_marker_pass_with_a_moving_scanner_follows_the_pose_before_the_capture_volume_is_known() {
    // The marker map is fixed (the 16 true stickers), the first fixed pose comes before the
    // turntable's capture volume exists (3 frames pool the stripes): nothing is held or cropped
    // yet, but the pose must still be followed, else the next estimate gets the origin as
    // `last_pose` and a moving scanner never matches the markers again (45 frames fused nothing).
    let motion = MockMotion {
        sway: Some(MockSway { yaw_deg: 28.0, elevation_deg: 7.0, distance_mm: 25.0, period_frames: 55.0 }),
        ..bar_motion(MockPart::Overhang)
    };
    let s = scene(motion, 181);
    let mut map = scancraft_markers::MarkerMap::new();
    for m in MOCK_MARKERS {
        map.add(Vec3::new(m[0], m[1], 0.0), 6.0);
    }
    let config = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::GlobalMarker, turntable_mode: TurntableMode::TurntableContinuous, color_texture: false, ..ScanConfig::default() };
    let options = PipelineOptions { global_markers: GlobalMarkerStep::Track(map), ..PipelineOptions::default() };
    let mut pipeline = pipeline_with(&config, MIN_MM, MAX_MM, &options).unwrap();
    let mut filter = TurntableFilter::new(Box::new(CrossStandIn), options.turntable.clone());
    filter.defer_lines();
    pipeline.depth = Box::new(filter);
    let r = run_pipeline(pipeline, &s);
    print("GM Track, moving scanner", &r);
    assert!(r.tracked >= 90, "only {} frames tracked", r.tracked);
    assert!(r.fused.len() > 3_000, "{} points fused", r.fused.len());
}

#[test]
fn an_early_stop_flushed_in_chunks_keeps_the_pose_of_the_latest_frame() {
    // An early stop: the first chunk of the end-of-pass flush starts the model at an old frame's
    // pose; a later chunk must not restore that pose (it was 26 degrees and 128 mm behind).
    let motion = MockMotion {
        sway: Some(MockSway { yaw_deg: 28.0, elevation_deg: 7.0, distance_mm: 25.0, period_frames: 55.0 }),
        ..bar_motion(MockPart::Overhang)
    };
    let s = scene(motion, 16); // 32 degrees: every frame is still held
    let config = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker, turntable_mode: TurntableMode::TurntableContinuous, color_texture: false, ..ScanConfig::default() };
    let options = PipelineOptions::default();
    let mut pipeline = pipeline_with(&config, MIN_MM, MAX_MM, &options).unwrap();
    let mut filter = TurntableFilter::new(Box::new(CrossStandIn), options.turntable.clone());
    filter.defer_lines();
    pipeline.depth = Box::new(filter);
    let mut tracker = tracker();
    let mut last_fixed = None;
    for frame in &s.frames {
        if let Some(st) = pipeline.process(frame, &mut tracker) {
            if st.pose_without_points || st.state == TrackingState::Tracking {
                last_fixed = Some(st.current_pose);
            }
        }
    }
    let want = last_fixed.expect("a fixed pose was followed");
    // Stop: a chunk of a few frames at a time, as the worker does.
    let mut waited = false;
    while pipeline.flush_deferred_chunk(&mut tracker, 4, &mut waited) == Some(true) {}
    let got = tracker.current_pose;
    let (rot, mm) = (want.rotation.angle_between(got.rotation).to_degrees(), (want.translation - got.translation).length());
    assert!(rot < 0.5 && mm < 2.0, "the pose after the chunks is {rot:.1} deg / {mm:.1} mm from the latest frame's");
}
