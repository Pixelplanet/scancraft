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
use scancraft_driver::mock::{MockDevice, MockMotion, MockSway, MOCK_MARKERS, MOCK_TABLE_MARKERS};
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
        Some(FrameGeometry { cloud: lines.to_point_cloud(MIN_MM, MAX_MM), depth: None, depth_cropped: false })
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
    /// All fused points in the turntable frame (for coverage / share breakdowns).
    points: Vec<Vec3>,
    /// The last overlay with marker groups.
    overlay: Option<ImageOverlay>,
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
        match status.state {
            TrackingState::Lost => {
                run.lost += 1;
                continue;
            }
            TrackingState::Idle => continue,
            _ => {}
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
    let (t0, p0) = first.expect("tracking started");
    let to_turntable = compose(&t0, &p0.inverse());
    if let Some((want, got)) = last {
        run.turn = (got.rotation.angle_between(Quat::IDENTITY).to_degrees(), want.rotation.angle_between(Quat::IDENTITY).to_degrees());
    }
    let points: Vec<Vec3> = tracker.fused_points().iter().map(|p| to_turntable.transform_point3(Vec3::from(p.position))).collect();
    let off = points.iter().filter(|p| p.z < -3.0 || p.x.hypot(p.y) > 107.0).count();
    assert!(!points.is_empty(), "expected fused geometry");
    run.table_share = off as f32 / points.len().max(1) as f32;
    run.points = points;
    let map: Vec<Vec3> =
        pipeline.marker_handles().map(|(m, _)| m.lock().unwrap().positions().into_iter().map(|p| to_turntable.transform_point3(p)).collect()).unwrap_or_default();
    run.map = map_stats(&map);
    run
}

/// Breakdown of the off-turntable share (turntable frame): disc side surface (radius ~105,
/// z -8..0), other points below the disc top, and points beyond the disc radius — with the
/// last split into on the static table and elsewhere (e.g. the wall). The table band reaches
/// 4.5 mm above the table surface, past the crop's 3 mm plane margin, so table clutter that
/// just clears the margin is still counted as on-table, not hidden in `beyond`.
fn off_breakdown(r: &Run, table_z: f32) -> (usize, usize, usize, usize) {
    let (mut side, mut below, mut on_table, mut beyond) = (0, 0, 0, 0);
    for p in &r.points {
        let rad = p.x.hypot(p.y);
        if (100.0..=107.0).contains(&rad) && (-8.5..=-2.5).contains(&p.z) {
            side += 1;
        } else if rad > 107.0 {
            if (-1.5..=4.5).contains(&(p.z - table_z)) {
                on_table += 1;
            } else {
                beyond += 1;
            }
        } else if p.z < -3.0 {
            below += 1;
        }
    }
    (side, below, on_table, beyond)
}

/// The housing signature must be absent: no disc-side wall, nothing below the disc top,
/// nothing on the static table (within the widened band). The admitted share is only
/// `beyond` (the back wall), bounded by the caller.
fn assert_no_housing(name: &str, side: usize, below: usize, on_table: usize, beyond: usize) {
    assert_eq!(below, 0, "{name}: points below the disc top (housing under a lowered base)");
    assert!(side <= 2, "{name}: disc-side points {side} (housing signature)");
    assert_eq!(on_table, 0, "{name}: points on the static table (band to +4.5 mm)");
    let _ = beyond;
}

/// The simulator vase's radius at height `z` and angle `angle` (turntable frame; `mock.rs`).
fn vase_radius(z: f32, angle: f32) -> f32 {
    let dz = z - 55.0;
    let contour = 32.0 + 9.0 * (dz * 0.055).cos() - (dz * 0.015).powi(2) * 8.0;
    (contour + 2.5 * (6.0 * angle).sin()).max(14.0)
}

/// Fused points lying on the vase surface (within 2 mm) with `z` in `band` (turntable frame):
/// the part-coverage count for that height band.
fn vase_points(r: &Run, band: std::ops::Range<f32>) -> usize {
    r.points.iter().filter(|p| {
        band.contains(&p.z)
            && p.x.hypot(p.y) < 47.0
            && ((p.x.hypot(p.y) - vase_radius(p.z, p.y.atan2(p.x))).abs() < 2.0)
    }).count()
}

fn pass(scene: &Scene, tracking: TrackingMode, laser: bool, motion: TurntableMode) -> Run {
    let config = ScanConfig {
        light: if laser { LightSource::CrossLines } else { LightSource::FullFieldHd },
        tracking,
        turntable_mode: motion,
        color_texture: false,
        ..ScanConfig::default()
    };
    let options = PipelineOptions::default();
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

/// Points off the turntable that are not on the side of its own disc (radius 105 mm, 8 mm high): on the
/// static table, on the wall. A marker pass on depth images keeps the disc
/// (`TurntableRegion::base`): it could be the round foot of a part, and it is in its place. Its side
/// has a limit of its own.
fn off_the_disc(name: &str, r: &Run) -> f32 {
    let off = r.points.iter().filter(|p| p.z < -3.0 || p.x.hypot(p.y) > 107.0);
    let (side, other): (Vec<Vec3>, Vec<Vec3>) = off.copied().partition(|p| (p.x.hypot(p.y) - 105.0).abs() < 2.0 && (-9.0..0.5).contains(&p.z));
    println!("{name}: {} points, {} on the side of the disc, {} off the disc", r.points.len(), side.len(), other.len());
    assert!(side.len() * 100 < 3 * r.points.len(), "{name}: {} points on the side of the disc", side.len());
    other.len() as f32 / r.points.len() as f32
}

/// Replay a prepared stereo view. A prior is not a fixed pose, but its
/// absence or weakness must not opt a marker pass into Feature recovery.
#[test]
fn vcsel_marker_prior_after_a_gap_keeps_the_marker_path() {
    use scancraft_pipeline::{PreparedFrame, PreparedGeometry};
    use scancraft_slam::{PoseHint, HintKind};
    struct Prior;
    impl scancraft_pipeline::PoseEstimator for Prior {
        fn name(&self) -> &'static str { "marker prior" }
        fn estimate(&mut self, _: &SensorFrame, _: &FrameGeometry, _: &Transform) -> Option<PoseHint> {
            Some(PoseHint { kind: HintKind::Prior, pose: Transform::default() })
        }
    }
    let config = ScanConfig { light: LightSource::VcselRapid, tracking: TrackingMode::Marker,
        turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
    let mut p = pipeline_with(&config, MIN_MM, MAX_MM, &PipelineOptions::default()).unwrap();
    p.pose = Some(Box::new(Prior));
    let mut frame = scene(Default::default(), 1).frames.remove(0);
    let depth = frame.depth.take().unwrap();
    let mut t = Tracker::new();
    for i in (0..10).chain([40, 41]) {
        frame.timestamp_ms = i * 50;
        frame.frame_index = i;
        let view = FrameGeometry { cloud: depth.to_point_cloud(MIN_MM, MAX_MM),
            depth: Some(depth.clone()), depth_cropped: false };
        let work = PreparedFrame { geometry_prepared: true,
            geometry: Some(PreparedGeometry::Stereo(Some(view))), pose: None };
        let status = p.process_prepared(&frame, work, &mut t).unwrap();
        assert_ne!(status.state, TrackingState::Lost, "frame {i}");
        assert!(!t.has_unconfirmed());
    }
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
            normal: Vec3::Z, offset: 1000., center: Vec3::Z * 1000., radius_mm: 80., height_mm: 100., plane_margin_mm: 3., base: None,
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
    let s = scene(MockMotion { turntable_step_rad: 1.0f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), ..Default::default() }, 56);
    for (mode, laser) in [(TrackingMode::Marker, false), (TrackingMode::GlobalMarker, true)] {
        let run = pass(&s, mode, laser, TurntableMode::Auto);
        assert!(run.overlay.as_ref().is_some_and(|o| o.sets.is_some()), "never switched");
        assert_follows("automatic", &run, 1., 5., 2);
        let share = if laser { run.table_share } else { off_the_disc("automatic", &run) };
        assert!(share == 0., "static share {share}");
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
            let share = off_the_disc("Full-field", &r);
            assert!(share < 0.005, "only the turntable and its object are fused ({:.1} % off it)", 100.0 * share);
            let sets = r.overlay.and_then(|o| o.sets).expect("the overlay reports the marker groups");
            assert!(sets.table >= 5 && sets.table_known >= 8, "table markers recognised: {sets:?}");
            assert!(!sets.scanner_moved, "a tripod does not move");
        }
    }
    // Laser lines are pose-led: the markers alone carry the pose.
    let r = pass(&s, TrackingMode::Marker, true, TurntableMode::TurntableContinuous);
    assert_follows("Marker Cross Lines stand-in", &r, 0.8, 5.0, 2);
    // Keep-more policy (2026-12-14): the lowered table base and the raised fixed-frame
    // ceiling admit the back wall beyond the disc (8.7 % measured, all of it beyond the
    // disc radius, none on the static table); the user removes surroundings later.
    let (side, below, on_table, beyond) = off_breakdown(&r, -8.);
    println!("laser continuous off-disc (side, below, on_table, beyond): {:?} of {} points", (side, below, on_table, beyond), r.points.len());
    assert_no_housing("laser continuous", side, below, on_table, beyond);
    assert!(r.table_share < 0.12, "off-disc share {:.1} % (side {side}, below {below}, beyond {beyond})", 100.0 * r.table_share);
}

#[test]
fn raised_platter_lowers_to_the_table_and_keeps_the_part_whole() {
    let s = scene(MockMotion { platter_height_mm: 30., turntable_step_rad: 2f32.to_radians(),
        table_markers: MOCK_TABLE_MARKERS.len(), ..Default::default() }, 61);
    let r = pass(&s, TrackingMode::Marker, true, TurntableMode::TurntableContinuous);
    assert_follows("raised platter laser", &r, 0.8, 5., 2);
    assert!(r.overlay.as_ref().unwrap().sets.unwrap().table_known >= 6);
    // Keep-more policy (2026-12-14): with the base lowered to the table stickers' plane
    // (30 mm below the disc top) the crop admits the back wall beyond the disc — measured
    // 10.7 % of the fused points, all beyond the disc radius and none on the static table
    // (the disc side itself contributes none at these line densities). The part stays
    // covered over its whole height: fused vase-surface points below and above z = 35.
    let (side, below, on_table, beyond) = off_breakdown(&r, -30.);
    let (vase_low, vase_high) = (vase_points(&r, 0.0..35.0), vase_points(&r, 35.0..115.0));
    println!("raised off-disc (side, below, on_table, beyond): {:?} of {} points; vase z<35: {vase_low}, z>=35: {vase_high}", (side, below, on_table, beyond), r.points.len());
    assert_no_housing("raised platter", side, below, on_table, beyond);
    assert!(r.table_share < 0.12, "off-disc share {:.1} % (side {side}, below {below}, beyond {beyond})", 100.0 * r.table_share);
    // Coverage floor at ~75 % of the measured 81 / 1772: a guard that the part keeps
    // nearly all of its low and high surface, not a base-branch regression pin.
    assert!(vase_low > 60 && vase_high > 1400, "part coverage below {vase_low} / above {vase_high} vase-surface points");

    // Exercise a known correct top as well as the estimated stripe plane.
    let config = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker,
        turntable_mode: TurntableMode::TurntableContinuous, ..Default::default() };
    let mut pipeline = pipeline_with(&config, MIN_MM, MAX_MM, &Default::default()).unwrap();
    let sensor = s.truth[0].inverse();
    let normal = sensor.rotation * Vec3::Z;
    let center = sensor.translation;
    let top = scancraft_pipeline::TurntableRegion { center, normal, offset: normal.dot(center),
        radius_mm: 100., height_mm: 130., plane_margin_mm: 3., base: None };
    let mut filter = TurntableFilter::new(Box::new(CrossStandIn), Default::default()).with_region(top);
    filter.defer_lines();
    pipeline.depth = Box::new(filter);
    let known = run_pipeline(pipeline, &s);
    assert_follows("known raised top", &known, 0.8, 5., 2);
    assert_eq!(known.table_share, 0.);
}

#[test]
fn a_turntable_turned_in_steps_is_followed_past_the_table_markers() {
    // 16 degree jumps every 8 frames (the frames between are repeats of the same IR pair).
    let s = scene(MockMotion { turntable_step_rad: 2.0f32.to_radians(), table_markers: MOCK_TABLE_MARKERS.len(), turn_every: 8, ..MockMotion::default() }, 81);
    let r = pass(&s, TrackingMode::Marker, false, TurntableMode::TurntableStep);
    // 10 steps: every step is a tracked frame.
    assert_follows_from("Marker steps Full-field", &r, 0.8, 5.0, 0, 10);
    assert!(r.turn.1 >= 150.0, "the scene turned {:.0} deg", r.turn.1);
    let r = pass(&s, TrackingMode::Marker, true, TurntableMode::TurntableStep);
    assert_follows_from("Marker steps Cross Lines stand-in", &r, 0.8, 5.0, 2, 8);
    // Keep-more policy (2026-12-14): beyond-disc points are the back wall admitted by the
    // height-limited rim and the raised fixed-frame ceiling; none lie on the static table.
    let (side, below, on_table, beyond) = off_breakdown(&r, -8.);
    println!("laser steps off-disc (side, below, on_table, beyond): {:?} of {} points", (side, below, on_table, beyond), r.points.len());
    assert_no_housing("laser steps", side, below, on_table, beyond);
    assert!(r.table_share < 0.12, "off-disc share {:.1} % (side {side}, below {below}, beyond {beyond})", 100.0 * r.table_share);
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

    // The same stickers in coordinates of their own, as in a map imported from another program or
    // captured from another place: the scanner does not start at the map's origin, and the
    // turntable volume has to land on the object all the same.
    let moved = Transform::from_rotation_translation(Quat::from_rotation_x(1.2) * Quat::from_rotation_z(0.7), Vec3::new(180.0, -90.0, 260.0));
    let elsewhere = StoredMarkerMap::from_markers(
        "elsewhere",
        scancraft_markers::MapOrigin::Imported { file: "x.mkf".into() },
        stored.map.markers.iter().map(|m| (moved.transform_point3(m.pos()), m.diameter_mm)),
    );
    let options = PipelineOptions { global_markers: GlobalMarkerStep::Track(elsewhere.map.clone()), ..PipelineOptions::default() };
    let e = run_pipeline(pipeline_with(&config, MIN_MM, MAX_MM, &options).unwrap(), &s);
    assert_follows("GM step 2 on the map in other coordinates", &e, 0.8, 5.0, 0);
    println!("fused points {} / {}, off the turntable {:.3} / {:.3}", r.points.len(), e.points.len(), r.table_share, e.table_share);
    assert!(e.points.len() as f32 > 0.95 * r.points.len() as f32, "{} points against {}", e.points.len(), r.points.len());
    assert!(e.table_share <= r.table_share + 0.01, "{:.3} of the points off the turntable, {:.3} on the captured map", e.table_share, r.table_share);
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
