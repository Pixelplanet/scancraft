//! Measurement for the marker map capture faults (docs/open-issues.md §4.10, the 2026-12-24 job):
//! one sticker entered twice when the capture moves fast, and about half the capture frames lost.
//!
//! Runs map captures on the simulator's handheld orbit (the scene of
//! `docs/reports/2026-12-09-global-marker-workflow.md` §3) over three speeds and seeds 1-4 (5
//! and 6 are kept for the final check), and prints per case:
//!
//! | column | meaning |
//! | --- | --- |
//! | stickers | true stickers of the scene (`MOCK_MARKERS`, 16) |
//! | entries | markers in the refined map |
//! | doubles | entries whose nearest true sticker is also another entry's nearest (the same sticker twice) |
//! | off | entries farther than 1 mm from every true sticker (after the best rigid fit) |
//! | med / worst | median and worst entry error in mm after the best rigid fit onto the true stickers |
//! | lost | frames of the capture without a fixed marker pose (a `Prior` or no hint) |
//! | ms/f | mean time per frame of the capture, ms |
//!
//! The best rigid fit is the benchmark's own (`metrics::map_anchor`, Kabsch iterated from the
//! first tracked frame's true pose); the per-entry errors are measured against it, so a map that
//! drifted round the circle shows its real spread, not a fitted-away one.
//!
//! ```
//! cargo run --release -p scancraft-pipeline --example marker_map_capture -- [--seeds 1-4] [--speeds slow,normal,fast]
//! ```

#[allow(dead_code)]
#[path = "track_bench/cases.rs"]
mod cases;
#[allow(dead_code)]
#[path = "track_bench/metrics.rs"]
mod metrics;
#[allow(dead_code)]
#[path = "track_bench/noise.rs"]
mod noise;

use cases::{Group, Motion, Scene};
use glam::Vec3;
use metrics::Pose;
use scancraft_driver::mock::MOCK_MARKERS;
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_markers::StoredMarkerMap;
use scancraft_pipeline::{pipeline_with, GlobalMarkerStep, PipelineOptions};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};
use std::time::Instant;

/// The speeds, as orbit degrees per frame (the report's §4.3 fast case was 0.02 rad = 1.15 deg,
/// 1.7x the simulator's default; the benchmark's `hand-fast` is 3 deg).
const SPEEDS: [(&str, f32, usize); 3] = [
    ("slow", 0.5, 240),
    ("normal", 1.5, 261),
    ("fast", 3.0, 140),
];

/// Time between two frames, ms (the simulator's own rate, 15 fps).
const PERIOD_MS: u64 = 66;

fn main() {
    let mut seeds: Vec<u64> = (1..=4).collect();
    let mut speeds: Vec<usize> = (0..SPEEDS.len()).collect();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--seeds" => {
                seeds = parse_range(&args[i + 1]);
                i += 2;
            }
            "--speeds" => {
                speeds = args[i + 1]
                    .split(',')
                    .map(|s| SPEEDS.iter().position(|(n, _, _)| *n == s).unwrap_or_else(|| panic!("no speed '{s}'")))
                    .collect();
                i += 2;
            }
            other => panic!("unknown argument '{other}'"),
        }
    }
    println!("speed seed frames stickers entries doubles off med_mm worst_mm lost lost_share ms_per_frame");
    for &si in &speeds {
        let (name, deg, frames) = SPEEDS[si];
        for &seed in &seeds {
            let row = run_case(name, deg, frames, seed);
            println!(
                "{} {} {} {} {} {} {} {:.3} {:.3} {} {:.3} {:.2}",
                name, seed, row.frames, row.stickers, row.entries, row.doubles, row.off, row.median_mm, row.worst_mm, row.lost,
                row.lost as f64 / row.frames as f64, row.ms_per_frame
            );
        }
    }
}

fn parse_range(s: &str) -> Vec<u64> {
    match s.split_once('-') {
        Some((a, b)) => (a.parse().unwrap()..=b.parse().unwrap()).collect(),
        None => vec![s.parse().unwrap()],
    }
}

struct Row {
    frames: usize,
    stickers: usize,
    entries: usize,
    doubles: usize,
    off: usize,
    median_mm: f64,
    worst_mm: f64,
    lost: usize,
    ms_per_frame: f64,
}

/// One capture: a handheld orbit at `deg` per frame, `frames` frames, noise of `seed`.
fn run_case(name: &'static str, deg: f32, frames: usize, seed: u64) -> Row {
    let motion = Motion {
        name,
        group: "hand",
        kind: cases::MotionKind::Handheld,
        speed: cases::Speed::Normal,
        turntable: TurntableMode::HandheldFreeform,
        mock: scancraft_driver::mock::MockMotion {
            orbit_step_rad: deg.to_radians(),
            ..Default::default()
        },
        sources: (1..=frames as u64).collect(),
        step_deg: deg as f64,
        covered: 0..0,
    };
    let group = Group::new("hand", std::slice::from_ref(&motion));
    let order = group.order(name);
    // Render the distinct frames on all cores (the simulator is the slow part).
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let mut rendered: Vec<Option<scancraft_core::SensorFrame>> = (0..group.len()).map(|_| None).collect();
    let share = rendered.len().div_ceil(threads);
    std::thread::scope(|scope| {
        for (t, part) in rendered.chunks_mut(share).enumerate() {
            let group = &group;
            scope.spawn(move || {
                part.iter_mut().enumerate().for_each(|(i, f)| *f = Some(group.render(t * share + i)));
            });
        }
    });
    let rendered: Vec<_> = rendered.into_iter().flatten().collect();
    let scene = Scene::new(&motion, order.iter().map(|&i| &rendered[i]).collect());
    let config = ScanConfig {
        turntable_mode: TurntableMode::HandheldFreeform,
        tracking: TrackingMode::GlobalMarker,
        color_texture: false,
        ..ScanConfig::default()
    };
    let options = PipelineOptions { global_markers: GlobalMarkerStep::CaptureMap, ..PipelineOptions::default() };
    let window = motion.window();
    let mut pipeline = pipeline_with(&config, window.0, window.1, &options).expect("a pipeline");
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 1.0, imu_to_sensor: None, ..TrackerConfig::default() });
    let (map, observations) = pipeline.marker_handles().expect("a marker tracker");
    // The capture's own noise, another stream than the pass noise of the benchmark.
    let noise_seed = noise::seed_for(noise::mix(&[seed, 0xCA97]), name);
    let dropped = noise::dropped_frames(noise_seed, scene.frames.len());
    let mut lost = 0usize;
    let mut fed = 0usize;
    let mut guess: Option<Pose> = None;
    let mut busy_ms = 0.0f64;
    for k in 0..scene.frames.len() {
        if dropped[k] {
            continue;
        }
        let clean = scene.frames[k];
        let at = k as u64 + 1;
        let mut frame = scancraft_core::SensorFrame::new(at, at * PERIOD_MS);
        frame.depth = clean.depth.clone();
        frame.ir = clean.ir.clone();
        noise::apply(&mut frame, noise_seed, k as u64);
        fed += 1;
        let started = Instant::now();
        let status = pipeline.markers_only(&frame, &mut tracker);
        busy_ms += started.elapsed().as_secs_f64() * 1000.0;
        match status {
            Some(s) => {
                if s.state == TrackingState::Tracking && guess.is_none() {
                    // The map's frame is the sensor frame of the first tracked frame.
                    guess = Some(scene.truth[k].then(&Pose::of(&s.current_pose).inverse()));
                }
                if s.state != TrackingState::Tracking {
                    lost += 1;
                }
            }
            None => lost += 1, // no status: no marker pose either
        }
    }
    let (stored, report) = StoredMarkerMap::captured("measure", &map, &observations);
    let truth: Vec<Vec3> = MOCK_MARKERS.iter().map(|m| Vec3::new(m[0], m[1], 0.0)).collect();
    let (entries, doubles, off, median_mm, worst_mm) = match guess {
        Some(guess) => {
            let anchor = metrics::map_anchor(&stored.map.positions(), &guess).expect("the map fits the true stickers");
            score(&stored.map.positions(), &anchor, &truth)
        }
        None => (stored.len(), 0, stored.len(), f64::NAN, f64::NAN),
    };
    eprintln!(
        "{name} seed {seed}: refine {:.3} -> {:.3} mm, {} pruned, {} outliers, {} iterations",
        report.rms_before_mm, report.rms_after_mm, report.pruned, report.outliers, report.iterations
    );
    Row {
        frames: fed,
        stickers: truth.len(),
        entries,
        doubles,
        off,
        median_mm,
        worst_mm,
        lost,
        ms_per_frame: busy_ms / fed.max(1) as f64,
    }
}

/// Scores the map's entries against the true stickers in the world frame `anchor` gives:
/// (entries, doubles, entries over 1 mm off any sticker, median and worst error in mm).
fn score(positions: &[Vec3], anchor: &Pose, truth: &[Vec3]) -> (usize, usize, usize, f64, f64) {
    let world: Vec<Vec3> = positions.iter().map(|p| anchor.apply(p.as_dvec3()).as_vec3()).collect();
    // The true sticker nearest to each entry.
    let nearest: Vec<usize> = world
        .iter()
        .map(|w| {
            truth
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| w.distance(**a).total_cmp(&w.distance(**b)))
                .map(|(i, _)| i)
                .unwrap()
        })
        .collect();
    let mut doubles = 0;
    for i in 0..truth.len() {
        let n = nearest.iter().filter(|&&k| k == i).count();
        doubles += n.saturating_sub(1);
    }
    let mut errors: Vec<f64> = world
        .iter()
        .zip(&nearest)
        .map(|(w, &k)| w.distance(truth[k]) as f64)
        .collect();
    errors.sort_by(f64::total_cmp);
    let off = errors.iter().filter(|&&e| e > 1.0).count();
    let median = if errors.is_empty() { f64::NAN } else { errors[errors.len() / 2] };
    let worst = errors.iter().copied().fold(0.0, f64::max);
    (positions.len(), doubles, off, median, worst)
}
