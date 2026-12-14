//! Replays a Cross Lines + Color recording (dots + lines, and its colour stream) through the app's
//! pipeline, and next to it through the dot-pattern tracker alone, with and without colour, to
//! see where tracking is lost. Prints one line per frame and a summary.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example dots_replay -- <rec.bin> <calibration dir> [rec_rgb.bin] [frames]`
//!
//! The calibration dir holds the scanner's calibration files as a capture record keeps them
//! (`camparam.yaml`, `Prgb.bin`, `Distort.bin`, `LC_RT.bin`, `camparam_blue/*`).

use scancraft_core::{PointCloud, Transform};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
use scancraft_pipeline::dots::{DotsDepth, DotsPose};
use scancraft_pipeline::{DepthSource, FrameGeometry, PoseEstimator, VCSEL_RANGE_MM};
use scancraft_slam::{Tracker, TrackingState};
use std::collections::BTreeMap;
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

fn short(state: Option<TrackingState>) -> &'static str {
    match state {
        Some(TrackingState::Tracking) => "Track",
        Some(TrackingState::Slow) => "Slow",
        Some(TrackingState::Lost) => "Lost",
        Some(TrackingState::Idle) => "Idle",
        None => "-",
    }
}

fn main() {
    env_logger::init();
    let args: Vec<String> = std::env::args().collect();
    let main = std::fs::File::open(&args[1]).expect("recording");
    let calibration = scancraft_driver_revopoint::offline::calibration_from_files(&calibration_files(Path::new(&args[2]))).expect("calibration");
    let rgb = args.get(3).filter(|a| !a.is_empty() && *a != "-").map(|p| std::fs::File::open(p).expect("colour recording"));
    let limit: usize = args.get(4).and_then(|s| s.parse().ok()).unwrap_or(usize::MAX);
    let config = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Color, ..ScanConfig::default() };

    // The app's default depth window; the dot tracker inside the pipeline clips it to the VCSEL
    // range, and the side trackers below use the same window.
    let (min_mm, max_mm) = (150.0, 450.0);
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, min_mm, max_mm).expect("pipeline");
    let mut tracker = Tracker::new();
    let (lo, hi) = (f32::max(min_mm, VCSEL_RANGE_MM.0), f32::min(max_mm, VCSEL_RANGE_MM.1));
    let mut with_colour = DotsPose::new(lo, hi, true);
    let mut geometry_only = DotsPose::new(lo, hi, false);
    // Ungated: the raw dot-depth point count of every frame.
    let mut dots = DotsDepth::new(lo, hi);
    let empty = FrameGeometry { cloud: PointCloud::new(), depth: None, depth_cropped: false };
    let mut tally: BTreeMap<String, usize> = BTreeMap::new();
    let mut n = 0usize;
    scancraft_driver_revopoint::offline::decode_recording(&config, Arc::new(calibration), main, rgb, |frame| {
        n += 1;
        let dot = dots.process(&frame);
        let (dot_points, coverage) = dot.as_ref().map_or((0, 0.0), |g| {
            let cov = g.depth.as_ref().map_or(0.0, |d| d.valid_pixel_count() as f32 / d.data.len().max(1) as f32);
            (g.cloud.len(), cov)
        });
        with_colour.estimate(&frame, &empty, &Transform::default());
        geometry_only.estimate(&frame, &empty, &Transform::default());
        let outer = pipeline.process(&frame, &mut tracker);
        // "Idle+P": placed by the dot pose, but too few line points to start the model
        // (`TrackingStatus::pose_without_points`).
        let outer_state = match outer.as_ref() {
            Some(s) if s.pose_without_points => "Idle+P",
            s => short(s.map(|s| s.state)),
        };
        let line = format!(
            "outer {:6} | dots+colour {:5} | dots only {:5}",
            outer_state,
            short(with_colour.last_state),
            short(geometry_only.last_state)
        );
        *tally.entry(line.clone()).or_default() += 1;
        println!(
            "frame {n:4}: {line} | dot points {dot_points:6} coverage {:5.1}% | colour {} | lines {}",
            coverage * 100.0,
            if frame.color.is_some() { "yes" } else { "no " },
            outer.as_ref().map_or(0, |s| s.inliers),
        );
        n < limit
    })
    .expect("replay");
    println!("\n{n} frames, outer keyframes {}", tracker.keyframes().len());
    for (line, count) in tally {
        println!("{count:5}  {line}");
    }
}
