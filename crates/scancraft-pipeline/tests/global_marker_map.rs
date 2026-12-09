//! Global Marker workflow on the simulator's handheld scene (`scancraft_driver::mock`): the
//! scanner orbits the static desk scene with its marker stickers on the turntable top.
//!
//! Step 1 captures a marker map (markers only, nothing fused), refines it and stores it; step 2
//! runs two separate passes, each with a fresh tracker, against the reloaded map. Both must land
//! in the map's frame without any alignment: their poses are compared with the simulator's truth
//! mapped into the map frame (found from the refined map against the true sticker positions).
//!
//! `cargo test -p scancraft-pipeline --test global_marker_map -- --nocapture`

use glam::{Quat, Vec3};
use scancraft_core::Transform;
use scancraft_driver::mock::{MockDevice, MockMotion, MOCK_MARKERS};
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_markers::StoredMarkerMap;
use scancraft_pipeline::{pipeline_with, GlobalMarkerStep, PipelineOptions};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

fn config() -> ScanConfig {
    ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, tracking: TrackingMode::GlobalMarker, color_texture: false, ..ScanConfig::default() }
}

fn tracker() -> Tracker {
    Tracker::with_config(TrackerConfig { fusion_voxel_mm: 1.0, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() })
}

/// Step 1 over `frames`: the stored map and the frames that had a fixed marker pose.
fn capture_map(frames: std::ops::RangeInclusive<u64>, motion: &MockMotion) -> (StoredMarkerMap, usize) {
    let options = PipelineOptions { global_markers: GlobalMarkerStep::CaptureMap, ..PipelineOptions::default() };
    let mut pipeline = pipeline_with(&config(), 150.0, 450.0, &options).unwrap();
    let mut tracker = tracker();
    let (map, observations) = pipeline.marker_handles().expect("a marker tracker");
    let mut fixed = 0;
    for i in frames {
        let frame = MockDevice::scan_frame(&config(), motion, i);
        match pipeline.markers_only(&frame, &mut tracker) {
            Some(s) => {
                fixed += usize::from(s.state == TrackingState::Tracking);
                if std::env::var_os("GM_DEBUG").is_some() {
                    let st = pipeline.overlay().map(|o| (o.count(scancraft_pipeline::OverlayKind::Tracking), o.points.len()));
                    let r = pipeline.pose.as_ref().and_then(|p| p.marker_tracker()).map(|m| m.report().clone());
                    eprintln!("frame {i}: {:?} overlay {st:?} {r:?}", s.state);
                }
            }
            None => eprintln!("frame {i}: no status"),
        }
    }
    assert_eq!(tracker.fused_points().len(), 0, "a marker map capture fuses nothing");
    let (stored, report) = StoredMarkerMap::captured("Desk", &map, &observations);
    println!("marker map: {} markers, refine {:.3} -> {:.3} mm over {} iterations, {} pruned", stored.len(), report.rms_before_mm, report.rms_after_mm, report.iterations, report.pruned);
    (stored, fixed)
}

/// world (simulator) <- map frame, by matching the map's markers to the true sticker centres;
/// and the RMS / worst distance of the matched markers after the fit.
fn map_to_world(map: &StoredMarkerMap, guess: &Transform) -> (Transform, f32, f32, usize) {
    let truth: Vec<Vec3> = MOCK_MARKERS.iter().map(|m| Vec3::new(m[0], m[1], 0.0)).collect();
    let mut tf = *guess;
    let mut stats = (0.0, 0.0, 0);
    for _ in 0..5 {
        let (src, tgt): (Vec<Vec3>, Vec<Vec3>) = map
            .map
            .positions()
            .into_iter()
            .filter_map(|p| {
                let w = tf.transform_point3(p);
                let near = truth.iter().copied().min_by(|a, b| a.distance(w).total_cmp(&b.distance(w)))?;
                (near.distance(w) < 8.0).then_some((p, near))
            })
            .unzip();
        let (q, t) = scancraft_slam::kabsch::kabsch_align(&src, &tgt).expect("enough matched markers");
        tf = Transform::from_rotation_translation(q, t);
        let d: Vec<f32> = src.iter().zip(&tgt).map(|(s, g)| tf.transform_point3(*s).distance(*g)).collect();
        stats = ((d.iter().map(|x| x * x).sum::<f32>() / d.len() as f32).sqrt(), d.iter().copied().fold(0.0, f32::max), d.len());
    }
    (tf, stats.0, stats.1, stats.2)
}

struct PassRun {
    tracked: usize,
    waited: usize,
    max_rot_deg: f32,
    max_trans_mm: f32,
    points: usize,
}

/// Step 2 over `frames` with a fresh pipeline and tracker; pose errors against the truth mapped
/// into the map frame (`world_from_map`).
fn track_pass(map: &StoredMarkerMap, frames: std::ops::RangeInclusive<u64>, motion: &MockMotion, world_from_map: &Transform) -> PassRun {
    let options = PipelineOptions { global_markers: GlobalMarkerStep::Track(map.map.clone()), ..PipelineOptions::default() };
    let mut pipeline = pipeline_with(&config(), 150.0, 450.0, &options).unwrap();
    assert!(pipeline.tracks_marker_map());
    let mut tracker = tracker();
    let map_from_world = world_from_map.inverse();
    let mut run = PassRun { tracked: 0, waited: 0, max_rot_deg: 0.0, max_trans_mm: 0.0, points: 0 };
    for i in frames {
        let frame = MockDevice::scan_frame(&config(), motion, i);
        let Some(status) = pipeline.process(&frame, &mut tracker) else { continue };
        match status.state {
            TrackingState::Idle => run.waited += 1,
            TrackingState::Lost => {}
            _ => {
                run.tracked += 1;
                let want = compose(&map_from_world, &MockDevice::scan_truth(&config(), motion, i));
                run.max_rot_deg = run.max_rot_deg.max(want.rotation.angle_between(status.current_pose.rotation).to_degrees());
                run.max_trans_mm = run.max_trans_mm.max(want.translation.distance(status.current_pose.translation));
            }
        }
    }
    run.points = tracker.fused_points().len();
    run
}

#[test]
fn passes_tracked_against_a_stored_marker_map_share_its_frame() {
    let motion = MockMotion::default();
    // Step 1: about 100 degrees of orbit around the desk, markers only.
    let (stored, fixed) = capture_map(1..=150, &motion);
    // About half: a sticker that entered the growing map off its place keeps nearby fits a prior
    // until the refinement (docs/reports/2026-12-09-global-marker-workflow.md).
    assert!(fixed >= 60, "{fixed} of 150 capture frames had a fixed marker pose");
    assert!(stored.usable() && stored.len() >= 10, "{} markers in the map", stored.len());
    // Stored and read back (the library file).
    let dir = std::env::temp_dir().join(format!("scancraft-gm-pipeline-{}", std::process::id()));
    let path = stored.save_in(&dir).unwrap();
    let reopened = StoredMarkerMap::load(&path).unwrap();
    std::fs::remove_dir_all(&dir).ok();
    assert_eq!(reopened, stored);

    // The map frame is the sensor frame of the capture's first frame.
    let guess = MockDevice::scan_truth(&config(), &motion, 1);
    let (world_from_map, rms, worst, matched) = map_to_world(&reopened, &guess);
    println!("map vs true stickers: {matched} matched, RMS {rms:.3} mm, worst {worst:.3} mm");
    assert!(matched + 2 >= reopened.len(), "{matched} of {} map markers are real stickers", reopened.len());
    assert!(rms < 0.5 && worst < 1.0, "map accuracy: RMS {rms} mm, worst {worst} mm");

    // Step 2: two passes over different parts of the orbit, each on its own.
    for (name, frames) in [("pass A", 30..=70), ("pass B", 100..=140)] {
        let run = track_pass(&reopened, frames.clone(), &motion, &world_from_map);
        let n = frames.count();
        println!(
            "{name}: {} of {n} frames tracked, {} waited for the map; pose error max {:.3} deg / {:.3} mm; {} points",
            run.tracked, run.waited, run.max_rot_deg, run.max_trans_mm, run.points
        );
        assert!(run.tracked * 10 >= n * 9, "{name}: {} of {n} tracked", run.tracked);
        assert!(run.max_rot_deg < 0.5, "{name}: rotation error {:.3} deg", run.max_rot_deg);
        assert!(run.max_trans_mm < 1.5, "{name}: translation error {:.3} mm", run.max_trans_mm);
        assert!(run.points > 10_000, "{name}: {} points fused", run.points);
    }
}

#[test]
fn a_pass_against_a_map_waits_for_a_fixed_pose_before_its_model_starts() {
    // A map of stickers this scene does not have: no frame is ever placed, nothing is fused and
    // the pass does not start a world of its own.
    let fake = StoredMarkerMap::from_markers(
        "Elsewhere",
        scancraft_markers::MapOrigin::Imported { file: "x.mkf".into() },
        (0..8).map(|i| (Vec3::new(500.0 + 37.0 * i as f32, (i * i) as f32 * 9.0, 3.0 * i as f32), 6.0)),
    );
    let motion = MockMotion::default();
    let options = PipelineOptions { global_markers: GlobalMarkerStep::Track(fake.map.clone()), ..PipelineOptions::default() };
    let mut pipeline = pipeline_with(&config(), 150.0, 450.0, &options).unwrap();
    let mut tracker = tracker();
    for i in 1..=6 {
        let frame = MockDevice::scan_frame(&config(), &motion, i);
        if let Some(s) = pipeline.process(&frame, &mut tracker) {
            assert_eq!(s.state, TrackingState::Idle, "frame {i}");
        }
    }
    assert!(!tracker.has_model());
    assert_eq!(tracker.fused_points().len(), 0);
}

#[test]
#[ignore = "diagnostic"]
fn diag_marker_measurement_error() {
    let motion = MockMotion::default();
    let truth_world: Vec<Vec3> = MOCK_MARKERS.iter().map(|m| Vec3::new(m[0], m[1], 0.0)).collect();
    let mut t = scancraft_markers::MarkerTracker::new(scancraft_markers::MarkerTrackerConfig::default());
    let mut per: std::collections::BTreeMap<usize, Vec<f32>> = Default::default();
    for i in (1..=150).step_by(5) {
        let frame = MockDevice::scan_frame(&config(), &motion, i);
        let _ = t.estimate(&frame, &Transform::default());
        let to_sensor = MockDevice::scan_truth(&config(), &motion, i).inverse();
        for m in t.last_markers() {
            let (k, d) = truth_world.iter().enumerate().map(|(k, w)| (k, to_sensor.transform_point3(*w).distance(m.position))).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
            per.entry(k).or_default().push(d);
            if d > 0.5 { eprintln!("frame {i}: marker {k} off {d:.2} mm (left {:?})", m.left); }
        }
    }
    for (k, v) in per { eprintln!("marker {k}: n {} mean {:.3} max {:.3}", v.len(), v.iter().sum::<f32>() / v.len() as f32, v.iter().copied().fold(0.0, f32::max)); }
}
