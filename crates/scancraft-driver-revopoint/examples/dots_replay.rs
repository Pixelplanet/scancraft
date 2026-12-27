//! Replays a Cross Lines + Color recording (dots + lines, and its colour stream) through the app's
//! pipeline, and next to it through the dot-pattern tracker alone, with and without colour, to
//! see where tracking is lost. Prints one line per frame and a summary: placed and lost frames of
//! each variant, and how far apart the two paths' poses are (the colour path against the
//! geometry-only path, the Cross Lines + Feature candidate).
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

    // As the app runs a new handheld pass at its default distance range: the scanner's own laser
    // model, tracking on everything the dots reach. The side trackers below do the same.
    let options = scancraft_pipeline::PipelineOptions {
        laser: scancraft_pipeline::LaserPlanesChoice::Online,
        laser_metro: calibration.blue.as_ref().and_then(|b| scancraft_laser::metro::MetroModel::parse(&b.metro_extra).ok()),
        wide_dots: true,
        ..Default::default()
    };
    let mut pipeline = scancraft_pipeline::pipeline_with(&config, 150.0, 450.0, &options).expect("pipeline");
    let mut tracker = Tracker::new();
    let (lo, hi) = VCSEL_RANGE_MM;
    let mut with_colour = DotsPose::new(lo, hi, true).starting_again();
    let mut geometry_only = DotsPose::new(lo, hi, false).starting_again();
    // Ungated: the raw dot-depth point count of every frame.
    let mut dots = DotsDepth::new(lo, hi);
    let empty = FrameGeometry { cloud: PointCloud::new(), depth: None, depth_cropped: false };
    let mut tally: BTreeMap<String, usize> = BTreeMap::new();
    // Placed / lost per variant, and how far apart the two paths' poses are when both place.
    let mut placed = [0usize; 2];
    let mut lost = [0usize; 2];
    let mut apart_mm: Vec<f32> = Vec::new();
    let mut apart_deg: Vec<f32> = Vec::new();
    let mut n = 0usize;
    scancraft_driver_revopoint::offline::decode_recording(&config, Arc::new(calibration), main, rgb, |frame| {
        n += 1;
        let dot = dots.process(&frame);
        let (dot_points, coverage) = dot.as_ref().map_or((0, 0.0), |g| {
            let cov = g.depth.as_ref().map_or(0.0, |d| d.valid_pixel_count() as f32 / d.data.len().max(1) as f32);
            (g.cloud.len(), cov)
        });
        let hint_colour = with_colour.estimate(&frame, &empty, &Transform::default());
        let hint_geo = geometry_only.estimate(&frame, &empty, &Transform::default());
        for (i, gives_pose, state) in [
            (0, hint_colour.is_some(), with_colour.last_state),
            (1, hint_geo.is_some(), geometry_only.last_state),
        ] {
            if gives_pose {
                placed[i] += 1;
            } else if state == Some(TrackingState::Lost) {
                lost[i] += 1;
            }
        }
        if let (Some(a), Some(b)) = (&hint_colour, &hint_geo) {
            apart_mm.push((a.pose.translation - b.pose.translation).length());
            apart_deg.push(a.pose.rotation.angle_between(b.pose.rotation).to_degrees());
        }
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
    // The summary the owner compares on a real recording: placed and lost frames of each variant,
    // and how far apart the two paths are where both place a frame.
    let mut mm = apart_mm.clone();
    let mut deg = apart_deg.clone();
    mm.sort_by(f32::total_cmp);
    deg.sort_by(f32::total_cmp);
    let median = |v: &[f32]| v.get(v.len() / 2).copied().unwrap_or(f32::NAN);
    println!(
        "dots+colour: {}/{} placed, {} lost | dots only (Feature): {}/{} placed, {} lost",
        placed[0], n, lost[0], placed[1], n, lost[1]
    );
    println!(
        "paths apart where both placed ({} frames): mm median {:.2} max {:.2} | deg median {:.2} max {:.2}",
        apart_mm.len(),
        median(&mm),
        mm.last().copied().unwrap_or(f32::NAN),
        median(&deg),
        deg.last().copied().unwrap_or(f32::NAN),
    );
}
