//! A turntable whose black platter gives no depth, with still things behind and beside it (the
//! simulator's `dark_platter` and `still_things`): no region is found, so what stands still is fused
//! at every pose of the part (`docs/reports/2026-12-30-still-crop.md`).
//!
//! The table of the report (`STILL_SEEDS`, default 5; `STILL_TURN` in degrees, default 360):
//! `cargo test --release -p scancraft-pipeline --test still_things -- --ignored --nocapture the_table`

use glam::Vec3;
use scancraft_core::Transform;
use scancraft_driver::mock::{MockDevice, MockMotion, MOCK_STILL_THINGS};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{ColourGeometryOptions, PipelineOptions, TurntableState};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

/// Nothing that turns reaches further from the axis (the platter has 105 mm), nothing still is nearer.
const PLATTER_MM: f32 = 110.0;

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

fn config(light: LightSource, tracking: TrackingMode) -> ScanConfig {
    ScanConfig { light, tracking, turntable_mode: TurntableMode::TurntableContinuous, ..Default::default() }
}

fn motion(step_deg: f32, seed: u64) -> MockMotion {
    MockMotion {
        turntable_step_rad: step_deg.to_radians(),
        dark_platter: true,
        still_things: MOCK_STILL_THINGS,
        depth_noise_mm: 0.15,
        noise_seed: seed,
        ..Default::default()
    }
}

/// The options of a new pass.
fn options(config: &ScanConfig) -> PipelineOptions {
    PipelineOptions {
        colour_geometry: ColourGeometryOptions::for_capture_version(4).unwrap(),
        hybrid_dots: scancraft_pipeline::hybrid_dots_default(scancraft_pipeline::one_layer_default(config)),
        hybrid_movement: true,
        ..Default::default()
    }
}

struct Run {
    tracker: Tracker,
    state: Option<TurntableState>,
    /// Every frame's state, pose, inliers and fit, as the tracker gave them.
    log: Vec<(TrackingState, Transform, usize, f32, f32, Option<u64>)>,
    lost: usize,
    /// The platter's frame <- the tracker's.
    to_platter: Transform,
    worst_turn_deg: f32,
}

fn run(config: &ScanConfig, motion: &MockMotion, frames: u64, options: &PipelineOptions) -> Run {
    let mut pipeline = scancraft_pipeline::pipeline_with(config, 200.0, 600.0, options).unwrap();
    let mut settings = TrackerConfig { fusion_voxel_mm: 0.8, ..Default::default() };
    if scancraft_pipeline::one_layer_default(config) {
        settings.noise.surface = settings.noise.surface.one_layer();
    }
    let mut tracker = Tracker::with_config(settings);
    let (mut log, mut lost, mut first, mut worst) = (Vec::new(), 0, None, 0.0f32);
    for i in 1..=frames {
        let Some(s) = pipeline.process(&MockDevice::scan_frame(config, motion, i), &mut tracker) else { continue };
        log.push((s.state, s.current_pose, s.inliers, s.rmse_mm, s.visibility_conflict, s.keyframe));
        if s.state == TrackingState::Lost {
            lost += 1;
            continue;
        }
        let truth = MockDevice::scan_truth(config, motion, i);
        let to_platter = *first.get_or_insert_with(|| compose(&truth, &s.current_pose.inverse()));
        worst = worst.max(compose(&to_platter, &s.current_pose).rotation.angle_between(truth.rotation).to_degrees());
    }
    tracker.flush();
    Run { state: pipeline.turntable_state(), tracker, log, lost, to_platter: first.expect("a frame was tracked"), worst_turn_deg: worst }
}

impl Run {
    /// The finished cloud in the platter's frame (its axis is z).
    fn cloud(&self) -> Vec<Vec3> {
        self.tracker.fused_points().iter().map(|p| self.to_platter.transform_point3(p.position.into())).collect()
    }

    /// (points, share of them that is background)
    fn background(&self) -> (usize, f32) {
        let cloud = self.cloud();
        let outside = cloud.iter().filter(|p| p.truncate().length() > PLATTER_MM).count();
        (cloud.len(), outside as f32 / cloud.len().max(1) as f32)
    }
}

const MODES: [(&str, LightSource, TrackingMode); 4] = [
    ("Hybrid HD, Color", LightSource::HybridHd, TrackingMode::Color),
    ("Hybrid HD, Feature", LightSource::HybridHd, TrackingMode::Feature),
    ("Full-field HD, Color", LightSource::FullFieldHd, TrackingMode::Color),
    ("Full-field HD, Feature", LightSource::FullFieldHd, TrackingMode::Feature),
];

fn env(name: &str, default: f32) -> f32 {
    std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(default)
}

/// Works `job` off for every item on `workers` threads (each pass keeps all its frames in memory);
/// the results are in the order of the items.
fn on_threads<T: Sync, R: Send>(items: &[T], workers: usize, job: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut done: Vec<(usize, R)> = std::thread::scope(|s| {
        let all: Vec<_> = (0..workers)
            .map(|_| s.spawn(|| std::iter::from_fn(|| { let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed); items.get(i).map(|t| (i, job(t))) }).collect::<Vec<_>>()))
            .collect();
        all.into_iter().flat_map(|r| r.join().unwrap()).collect()
    });
    done.sort_by_key(|(i, _)| *i);
    done.into_iter().map(|(_, r)| r).collect()
}

#[test]
#[ignore = "the table of the report"]
fn the_table() {
    let (seeds, turn, only) = (env("STILL_SEEDS", 5.0) as u64, env("STILL_TURN", 360.0), env("STILL_STEP", 0.0));
    let mut jobs = Vec::new();
    for mode in MODES {
        for step in [0.5, 1.0, 4.0].into_iter().filter(|s| only == 0.0 || *s == only) {
            jobs.extend((0..seeds).map(|seed| (mode, step, seed)));
        }
    }
    let rows = on_threads(&jobs, 6, |&((_, light, tracking), step, seed)| {
        let config = config(light, tracking);
        let r = run(&config, &motion(step, seed), (turn / step) as u64 + 1, &options(&config));
        (r.background(), r.state, r.lost, r.worst_turn_deg)
    });
    println!("| mode | degrees a frame | background, % of the cloud | points | state | lost | worst turn error |");
    for (jobs, rows) in jobs.chunks(seeds as usize).zip(rows.chunks(seeds as usize)) {
        let ((name, ..), step, _) = jobs[0];
        let shares: Vec<String> = rows.iter().map(|r| format!("{:.1}", 100.0 * r.0 .1)).collect();
        println!(
            "| {name} | {step} | {} | {} | {:?} | {} | {:.1} |",
            shares.join(" / "),
            rows.iter().map(|r| r.0 .0).sum::<usize>() / rows.len(),
            rows[0].1,
            rows.iter().map(|r| r.2).sum::<usize>(),
            rows.iter().map(|r| r.3).fold(0.0, f32::max),
        );
    }
}
