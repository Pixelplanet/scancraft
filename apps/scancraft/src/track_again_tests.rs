//! Tests of Track Again: the frame link, the run, the decision and the recovery of recordings.

use std::sync::Mutex;

use glam::Vec3;
use scancraft_core::Transform;

use super::tests::*;
use super::*;
use crate::replay::{ReplayFrames, ReplayTuning};
use crate::track_again::{self as again, Link, Options, Progress, RunInput};
use scancraft_align::compose;
use scancraft_driver::mock::MockMotion;
use scancraft_driver::{MockDevice, TrackingMode, TurntableMode};
use scancraft_io::capture::{CaptureRecord, CaptureSegment, TrackRow};

const JOB: Duration = Duration::from_secs(300);

fn pose_row(ms: u64, pose: Transform) -> TrackRow {
    TrackRow { device_ms: ms, state: "tracking".into(), rotation: pose.rotation.to_array(), translation: pose.translation.to_array(), ..Default::default() }
}

fn motion(deg: f32, mm: [f32; 3]) -> Transform {
    Transform::from_rotation_translation(glam::Quat::from_axis_angle(Vec3::new(0.3, 0.9, 0.2).normalize(), deg.to_radians()), Vec3::from(mm))
}

/// The live rows of a made-up pass orbiting the origin at 300 mm.
fn made_up(n: u64) -> Vec<TrackRow> {
    (0..n)
        .map(|i| {
            let q = glam::Quat::from_rotation_y(i as f32 * 0.02);
            pose_row(100 * i, Transform::from_rotation_translation(q, q * Vec3::new(0.0, 0.0, -300.0)))
        })
        .collect()
}

/// `rows` seen from another frame of reference (`t`: old <- new), each with an error of its own.
fn moved(rows: &[TrackRow], t: &Transform, error: impl Fn(usize) -> Transform) -> Vec<TrackRow> {
    let pose = |r: &TrackRow| Transform::from_rotation_translation(glam::Quat::from_array(r.rotation), Vec3::from(r.translation));
    rows.iter().enumerate().map(|(i, r)| pose_row(r.device_ms, compose(&t.inverse(), &compose(&error(i), &pose(r))))).collect()
}

fn link(old: &[TrackRow], new: &[TrackRow], on_map: bool) -> Link {
    again::frame_link(&CaptureRecord::default(), old, new, Vec3::ZERO, on_map)
}

fn differ(a: &Transform, b: &Transform) -> (f32, f32) {
    (a.translation.distance(b.translation), scancraft_align::rotation_angle(a.rotation, b.rotation).to_degrees())
}

#[test]
fn track_again_link_finds_the_motion_between_two_frames_of_reference() {
    let old = made_up(100);
    let t = motion(40.0, [120.0, -30.0, 55.0]);
    // Every frame a little off, and 40 % of the new poses far off, each elsewhere.
    let small = |i: usize| motion(0.1 * ((i * 7 % 11) as f32 / 5.0 - 1.0), [(i * 3 % 7) as f32 * 0.05 - 0.15, 0.0, (i * 5 % 7) as f32 * 0.05 - 0.15]);
    let new = moved(&old, &t, |i| if i % 5 < 2 { motion(5.0 + i as f32, [20.0 + i as f32, 3.0 * i as f32, 0.0]) } else { small(i) });
    let Link::Held { t: got, report } = link(&old, &new, false) else { panic!("{:?}", link(&old, &new, false)) };
    let (mm, deg) = differ(&got, &t);
    println!("link with 40 % wrong poses: {mm:.3} mm / {deg:.4} deg from the truth; {report:?}");
    assert!(mm < 0.1 && deg < 0.05, "{mm} mm / {deg} deg");
    assert_eq!((report.shared, report.agreeing), (100, 60));
    // A slow drift of up to 1.5 mm keeps the link; the report says how far the poses moved.
    let new = moved(&old, &t, |i| motion(0.0, [1.5 * i as f32 / 99.0, 0.0, 0.0]));
    let Link::Held { report, .. } = link(&old, &new, false) else { panic!("no link with drift") };
    assert!(report.agreeing == 100 && report.p95_mm > 0.6 && report.p95_mm < 1.0, "{report:?}");
}

#[test]
fn track_again_link_is_refused_rather_than_weak() {
    let old = made_up(100);
    let t = motion(40.0, [120.0, -30.0, 55.0]);
    let none = |new: &[TrackRow], old: &[TrackRow], what: &str| {
        let l = link(old, new, false);
        println!("{what}: {l:?}");
        assert!(matches!(l, Link::None { .. }), "{what}: {l:?}");
    };
    let good = moved(&old, &t, |_| Transform::default());
    none(&good[..9], &old, "nine shared frames");
    // Two halves of equal size, each consistent.
    none(&moved(&old, &t, |i| if i < 50 { Transform::default() } else { motion(0.0, [8.0, 0.0, 0.0]) }), &old, "two equal groups");
    // Most frames more than 5 mm from each other.
    none(&moved(&old, &t, |i| if i % 5 < 2 { Transform::default() } else { motion(0.0, [6.0 * i as f32, 0.0, 0.0]) }), &old, "most frames far apart");
    // Another session, or frames lost in one of the two, are not shared.
    let mut other = good.clone();
    other.iter_mut().for_each(|r| r.segment = 1);
    none(&other, &old, "another session");
    let mut lost = good.clone();
    lost.iter_mut().skip(9).for_each(|r| r.state = "lost".into());
    none(&lost, &old, "lost frames");
}

#[test]
fn track_again_link_leaves_out_the_frames_before_the_auto_switch() {
    let mut record = CaptureRecord::default();
    record.captures = vec![CaptureSegment { settings: serde_json::json!({ "auto_turntable_ms": 5900 }), ..Default::default() }];
    let t = motion(40.0, [120.0, -30.0, 55.0]);
    let old = made_up(100);
    // Rows up to the switch (60 of 100) are in a frame that was thrown away.
    let new = moved(&old, &t, |i| if i < 60 { motion(30.0, [50.0, 0.0, 0.0]) } else { Transform::default() });
    let Link::Held { t: got, report } = again::frame_link(&record, &old, &new, Vec3::ZERO, false) else { panic!("no link") };
    let (mm, deg) = differ(&got, &t);
    assert!(mm < 0.05 && deg < 0.05, "{mm} mm / {deg} deg");
    assert_eq!((report.shared, report.agreeing), (40, 40));
}

#[test]
fn track_again_link_on_a_stored_marker_map_is_exactly_nothing_or_none() {
    let old = made_up(60);
    let near = link(&old, &moved(&old, &motion(0.1, [0.3, 0.0, 0.0]), |_| Transform::default()), true);
    assert_eq!(near.transform(), Some(Transform::default()), "{near:?}");
    let far = link(&old, &moved(&old, &motion(0.0, [1.5, 0.0, 0.0]), |_| Transform::default()), true);
    assert!(matches!(far, Link::None { .. }), "{far:?}");
}

// ---------------------------------------------------------------------- on simulator passes

/// Track Again's own view of a pass: its recording, wherever it is now.
fn input(app: &ScanCraftApp, id: u32, options: Options) -> RunInput {
    recorded(app, id);
    assert_eq!(app.track_again_refusal(id), None);
    let p = app.passes.iter().find(|p| p.id == id).unwrap();
    let roots = [app.project.store.data_dir(), app.project.staging.clone()];
    let log = p.meta.capture.as_ref().unwrap().lock().unwrap().clone();
    let root = track_again_ops::recordings_dir(&log, id, &roots).unwrap();
    track_again_ops::run_input(p, &root, options).unwrap()
}

fn as_recorded(app: &ScanCraftApp, id: u32) -> Options {
    let log = capture_of(app, id);
    let log = log.lock().unwrap();
    Options::recorded(&again::session_configs(&log.record)[0])
}

fn run(app: &ScanCraftApp, id: u32, options: Options) -> again::TrackResult {
    again::run(input(app, id, options), &Progress::default()).unwrap()
}

fn positions(points: &[scancraft_core::Point3D]) -> Vec<Vec3> {
    points.iter().map(|p| Vec3::from(p.position)).collect()
}

fn own_points(app: &ScanCraftApp, id: u32) -> Vec<Vec3> {
    positions(&app.passes.iter().find(|p| p.id == id).unwrap().tracker.lock().unwrap().fused_points())
}

fn without(old: &[Vec3], new: &[Vec3], mm: f32) -> f32 {
    100.0 * again::without_neighbour(old, new, mm) as f32 / old.len().max(1) as f32
}

/// One link case: the new result of `i` against the old surface, and against the floor: the live
/// frames alone replayed and moved by a link of their own. At least 98 % of the old surface has new
/// surface within 1 mm, or no more than a point less than the floor.
fn link_case(name: &str, i: RunInput) -> again::TrackResult {
    let old: Vec<Vec3> = i.old.pass_cloud().unwrap().points.iter().map(|(p, _)| *p).collect();
    let map = i.meta.marker_map.as_ref().map(|m| m.map.clone());
    let (log, dir, id) = (i.log.clone(), i.pass_dir.clone(), i.id);
    let r = again::run(i, &Progress::default()).unwrap();
    let logged = crate::replay::replay_log(&log, &dir, id, map.as_ref(), ReplayFrames::Logged, &ReplayTuning::default()).unwrap();
    let centre = old.iter().fold(Vec3::ZERO, |a, p| a + *p) / old.len() as f32;
    let floor = match again::frame_link(&log.record, &log.rows, &logged.rows, centre, false) {
        Link::Held { t, .. } => without(&old, &positions(&logged.tracker.fused_points()).iter().map(|p| t.transform_point3(*p)).collect::<Vec<_>>(), 1.0),
        none => panic!("{name}: the logged replay has no link: {none:?}"),
    };
    let gone = without(&old, &positions(&r.points), 1.0);
    println!("{name}: {:?}\n  old {:?}, new {:?}, decoded {} = {} + {:?}\n  old surface without new within 1 mm: {gone:.2} % (floor {floor:.2} %), 2 mm: {:.2} %", r.link, r.old, r.new, r.decoded, r.processed, r.skipped, 100.0 * r.coverage.unwrap_or_default().share());
    assert!(r.link.transform().is_some(), "{name}: {:?}", r.link);
    assert_eq!(r.decoded, r.processed + r.skipped.values().sum::<usize>(), "{name}: every frame is accounted for");
    assert!(gone <= (floor + 1.0).max(2.0), "{name}: {gone} % of the old surface is gone (floor {floor} %)");
    r
}

fn plain(tracking: TrackingMode, turntable_mode: TurntableMode) -> ScanConfig {
    ScanConfig { tracking, turntable_mode, color_texture: false, ..ScanConfig::default() }
}

#[test]
fn track_again_link_case_handheld_feature_first_frames_skipped_and_seeded() {
    let dir = temp_dir("again-feature");
    let mut app = recording_app_motion(&dir, MockMotion { period_ms: 40, ..Default::default() });
    let id = capture_pass(&mut app, plain(TrackingMode::Feature, TurntableMode::HandheldFreeform), 70);
    let options = as_recorded(&app, id);
    let r = link_case("handheld Feature", input(&app, id, options));

    // The live scan missed the first 30 frames: the old pass is what the others alone give, in a
    // frame of reference of its own.
    let mut i = input(&app, id, options);
    let cut = i.log.rows[30].device_ms;
    i.log.rows.retain(|r| r.device_ms >= cut);
    let old = crate::replay::replay_log(&i.log, &i.pass_dir, id, None, ReplayFrames::Logged, &ReplayTuning::default()).unwrap();
    i.log.rows = old.rows;
    i.old = project::PassSource::Tracked(Arc::new(Mutex::new(old.tracker)));
    let late = link_case("first 30 frames skipped live", i);
    let (mm, deg) = differ(&late.link.transform().unwrap(), &Transform::default());
    println!("  the new frame of reference lies {mm:.1} mm / {deg:.1} deg from the old one");
    assert!(mm > 5.0, "the case needs two frames of reference");

    // Seeded: the pass was started in the project's frame (records from before 2026-12-12).
    let s = motion(35.0, [80.0, -20.0, 40.0]);
    let mut i = input(&app, id, options);
    i.log.record.captures[0].seeded = true;
    for r in &mut i.log.rows {
        let pose = compose(&s, &Transform::from_rotation_translation(glam::Quat::from_array(r.rotation), Vec3::from(r.translation)));
        (r.rotation, r.translation) = (pose.rotation.to_array(), pose.translation.to_array());
    }
    let p = app.passes.iter().find(|p| p.id == id).unwrap();
    let moved = scancraft_slam::Tracker::from_keyframes(project::tracker_config(&p.meta.scan_config, p.meta.device.as_ref(), p.meta.dense_marker_fusion), again::moved_keyframes(&p.tracker.lock().unwrap(), &s));
    i.old = project::PassSource::Tracked(Arc::new(Mutex::new(moved)));
    // The logged floor starts at the origin like the run: `seeded` only says where the live one was.
    let seeded = link_case("seeded", i);
    let want = compose(&s, &r.link.transform().unwrap());
    let (mm, deg) = differ(&seeded.link.transform().unwrap(), &want);
    let (from_s, from_s_deg) = differ(&seeded.link.transform().unwrap(), &s);
    println!("  seeded link: {mm:.4} mm / {deg:.4} deg from S after the unseeded link; {from_s:.4} mm / {from_s_deg:.4} deg from S itself");
    assert!(from_s < 0.2 && from_s_deg < 0.05, "{from_s} mm / {from_s_deg} deg");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_link_case_marker_turntable_with_an_auto_switch() {
    let dir = temp_dir("again-auto");
    let mut app = recording_app_motion(&dir, MockMotion { turntable_step_rad: 1.0f32.to_radians(), period_ms: 60, table_markers: 26, hand_turn: Some((1, 100_000)), ..Default::default() });
    let id = capture_pass(&mut app, plain(TrackingMode::Marker, TurntableMode::Auto), 90);
    let log = capture_of(&app, id);
    let switch = log.lock().unwrap().record.captures[0].settings.get("auto_turntable_ms").and_then(|v| v.as_u64());
    println!("Auto switched at {switch:?} ms");
    assert!(switch.is_some(), "the simulator pass must switch: {}", app.status);
    let r = link_case("marker turntable, Auto switch", input(&app, id, as_recorded(&app, id)));
    assert!(r.old.thrown_away > 0 && r.link.report().shared <= r.old.used, "rows before the switch are not compared: {:?} {:?}", r.old, r.link);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_link_case_continued_pass() {
    let dir = temp_dir("again-continued");
    let mut app = recording_app_motion(&dir, MockMotion { period_ms: 60, ..Default::default() });
    let id = capture_pass(&mut app, plain(TrackingMode::Marker, TurntableMode::HandheldFreeform), 35);
    continue_pass(&mut app, id, 25);
    let r = link_case("continued marker pass", input(&app, id, as_recorded(&app, id)));
    assert!(r.rows.iter().any(|r| r.segment == 1 && r.state == "tracking"), "the second session is tracked too");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_link_case_stored_marker_map() {
    let dir = temp_dir("again-map");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    app.marker_maps = marker_map_ops::MarkerMaps::open(dir.join("marker-maps"));
    let device = MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() }).with_motion(MockMotion { period_ms: 60, ..Default::default() }).with_continuing_orbit();
    app.disconnect();
    pump(&mut app, Duration::from_secs(60), "the disconnect", &|a| a.connection.is_none() && !a.connecting);
    simulator_device(&mut app, device);
    let config = plain(TrackingMode::GlobalMarker, TurntableMode::HandheldFreeform);
    app.scan_config.turntable_mode = config.turntable_mode;
    app.scan_config.tracking = config.tracking;
    app.scan_config.color_texture = false;
    app.marker_maps.next_name = "Desk".into();
    app.capture_marker_map();
    pump(&mut app, Duration::from_secs(60), "the marker map capture to start", &|a| a.capture == Capture::Running);
    pump(&mut app, Duration::from_secs(240), "marker frames", &|a| a.marker_maps.captured_frames() >= 50);
    let map_pass = app.active_pass.unwrap();
    app.stop_scan();
    pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
    settle_capture(&mut app, map_pass);
    // Not saved: the map is with the pass, not on disk (`meta.marker_map`).
    let id = capture_pass(&mut app, config, 30);
    assert!(app.passes.iter().find(|p| p.id == id).unwrap().meta.marker_map.is_some());
    let i = input(&app, id, as_recorded(&app, id));
    assert!(!i.pass_dir.join("marker_map.json").is_file(), "the case is a pass that was never saved");
    let r = link_case("stored marker map", i);
    assert_eq!(r.link.transform(), Some(Transform::default()), "on a stored map the link is exactly nothing");
    let _ = std::fs::remove_dir_all(&dir);
}
