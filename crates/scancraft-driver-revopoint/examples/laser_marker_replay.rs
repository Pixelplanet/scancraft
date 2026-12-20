//! Replays a laser-line + Marker recording: per frame, the marker tracker with the detector limits
//! for lit images ("old limits": no line removal, none of `MarkerTrackerConfig::raw_*`) and with
//! the raw-pair limits the app uses (detected dots left / right, triangulated markers, pose hint,
//! map size), and the app's pipeline state. Prints a summary at the end.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example laser_marker_replay -- <rec.bin> <calibration dir> [cross|single] [frames]`
//!
//! The calibration dir holds the scanner's calibration files as a capture record keeps them
//! (`camparam.yaml`, `camparam_blue/*`, ...).

use scancraft_core::Transform;
use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
use scancraft_markers::tracker::{MarkerTracker, MarkerTrackerConfig};
use scancraft_slam::{HintKind, Tracker, TrackingState};
use std::path::Path;
use std::sync::Arc;

fn calibration_files(dir: &Path) -> Vec<(String, Vec<u8>)> {
    fn walk(root: &Path, dir: &Path, out: &mut Vec<(String, Vec<u8>)>) {
        for entry in std::fs::read_dir(dir).expect("calibration dir").flatten() {
            let path = entry.path();
            if path.is_dir() {
                walk(root, &path, out);
            } else {
                let name = path.strip_prefix(root).unwrap().to_string_lossy().replace('\\', "/");
                out.push((name, std::fs::read(&path).expect("calibration file")));
            }
        }
    }
    let mut out = Vec::new();
    walk(dir, dir, &mut out);
    out
}

#[derive(Default)]
struct Sum {
    frames: usize,
    detected: usize,
    triangulated: usize,
    fixed: usize,
    prior: usize,
}

fn step(t: &mut MarkerTracker, frame: &scancraft_core::SensorFrame, sum: &mut Sum) -> String {
    let hint = t.estimate(frame, &Transform::default());
    let r = t.report().clone();
    sum.frames += 1;
    sum.detected += r.detected_left;
    sum.triangulated += r.triangulated;
    match hint.map(|h| h.kind) {
        Some(HintKind::Fixed) => sum.fixed += 1,
        Some(HintKind::Prior) => sum.prior += 1,
        None => {}
    }
    let kind = match hint.map(|h| h.kind) {
        Some(HintKind::Fixed) => "fixed",
        Some(HintKind::Prior) => "prior",
        None => "-",
    };
    format!("{:2}/{:2} -> {:2} {:5} map {:2}", r.detected_left, r.detected_right, r.triangulated, kind, r.map_size)
}

fn main() {
    env_logger::init();
    let args: Vec<String> = std::env::args().collect();
    let main = std::fs::File::open(&args[1]).expect("recording");
    let calibration = scancraft_driver_revopoint::offline::calibration_from_files(&calibration_files(Path::new(&args[2]))).expect("calibration");
    let light = if args.get(3).map(String::as_str) == Some("single") { LightSource::SingleLine } else { LightSource::CrossLines };
    let limit: usize = args.get(4).and_then(|s| s.parse().ok()).unwrap_or(usize::MAX);
    let config = ScanConfig { light, tracking: TrackingMode::Marker, ..ScanConfig::default() };

    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).expect("pipeline");
    let mut tracker = Tracker::new();
    let mut plain = MarkerTracker::new(MarkerTrackerConfig {
        raw_line_suppress_px: 0,
        raw_min_peak: 255,
        raw_min_contrast: 1e9,
        raw_max_elongation: 0.0,
        raw_max_bright_ring: 0.0,
        ..MarkerTrackerConfig::default()
    });
    // The app's settings for this light source (`scancraft_pipeline` `marker_config`).
    let app_config = if light == LightSource::SingleLine { MarkerTrackerConfig::single_line() } else { MarkerTrackerConfig::default() };
    let mut suppressed = MarkerTracker::new(app_config);
    let (mut sum_plain, mut sum_suppressed) = (Sum::default(), Sum::default());
    let mut states = std::collections::BTreeMap::<&str, usize>::new();
    let mut n = 0usize;
    println!("frame: old limits (left/right -> 3D, hint, map) | raw-pair limits | app pipeline");
    scancraft_driver_revopoint::offline::decode_recording(&config, Arc::new(calibration), main, None::<std::fs::File>, |frame| {
        n += 1;
        let a = step(&mut plain, &frame, &mut sum_plain);
        let b = step(&mut suppressed, &frame, &mut sum_suppressed);
        let outer = pipeline.process(&frame, &mut tracker);
        let state = match outer.as_ref().map(|s| s.state) {
            Some(TrackingState::Tracking) => "Track",
            Some(TrackingState::Slow) => "Slow",
            Some(TrackingState::Lost) => "Lost",
            Some(TrackingState::Idle) => "Idle",
            None => "-",
        };
        *states.entry(state).or_default() += 1;
        let t = tracker.current_pose.translation;
        println!("frame {n:4}: {a} | {b} | {state} ({:.2}, {:.2}, {:.2})", t.x, t.y, t.z);
        n < limit
    })
    .expect("replay");
    for (name, s) in [("old limits", &sum_plain), ("raw-pair limits", &sum_suppressed)] {
        let f = s.frames.max(1) as f32;
        println!(
            "{name}: {:.1} dots left and {:.1} markers in 3D per frame, fixed hint in {} and prior in {} of {} frames",
            s.detected as f32 / f,
            s.triangulated as f32 / f,
            s.fixed,
            s.prior,
            s.frames
        );
    }
    // A pose-led pass stores every fused frame; the keyframes are the ones re-location uses.
    let keyframes = || tracker.keyframes().iter().filter(|k| k.is_keyframe());
    println!("app pipeline: {states:?}, {} stored frames, {} keyframes", tracker.keyframes().len(), keyframes().count());
    for k in keyframes() {
        let t = k.pose.translation;
        println!("  keyframe {}: at ({:.2}, {:.2}, {:.2}) mm, turned {:.2} deg{}", k.id, t.x, t.y, t.z, k.pose.rotation.angle_between(glam::Quat::IDENTITY).to_degrees(), if k.discarded { ", discarded" } else { "" });
    }
}
