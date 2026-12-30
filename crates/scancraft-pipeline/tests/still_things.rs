//! A turntable whose black platter gives no depth, with still things behind and beside it (the
//! simulator's `dark_platter` and `still_things`): no region is found, so what stands still is fused
//! at every pose of the part (`docs/reports/2026-12-30-still-crop.md`).
//!
//! The table of the report (`STILL_SEEDS`, default 5; `STILL_TURN` in degrees, default 360):
//! `cargo test --release -p scancraft-pipeline --test still_things -- --ignored --nocapture the_table`

use glam::Vec3;
use scancraft_core::{Point3D, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion, MOCK_STILL_THINGS};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{ColourGeometryOptions, PipelineOptions, TurntableState};
use std::collections::HashSet;
use scancraft_slam::{Keyframe, KeyframeData, Tracker, TrackerConfig, TrackingState};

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
        // (A part the tracker holds beside them for a whole turn, as it does on the real scanner.)
        smooth_textured_vase: true,
        vase_offset_mm: [30.0, 0.0],
        camera_distance_mm: Some(280.0),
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
        leave_out_still: scancraft_pipeline::leave_out_still_default(config),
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

    /// The pass rebuilt with the rule on or off for every frame.
    fn rebuilt(&self, on: bool) -> Tracker {
        let frames = self.tracker.keyframes().iter().map(|k| Keyframe::from_data(KeyframeData { leave_out_still: on, ..k.to_data() })).collect();
        Tracker::from_keyframes(self.tracker.config().clone(), frames)
    }

    /// The cloud without the rule: its background, and how many of its points on the platter and the part
    /// the rule takes.
    fn without(&self) -> ((usize, f32), usize) {
        let bits = |p: &Point3D| p.position.map(f32::to_bits);
        let kept: HashSet<_> = self.tracker.fused_points().iter().map(bits).collect();
        let near = |p: &&Point3D| self.to_platter.transform_point3(p.position.into()).truncate().length() <= PLATTER_MM;
        let whole = self.rebuilt(false).fused_points();
        let lost = whole.iter().filter(near).filter(|p| !kept.contains(&bits(p))).count();
        let outside = whole.len() - whole.iter().filter(near).count();
        ((whole.len(), outside as f32 / whole.len().max(1) as f32), lost)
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

/// The rule takes what stands still off the finished cloud, nothing of the part and the platter, and
/// tracking knows nothing of it.
#[test]
fn still_things_go_and_tracking_is_the_same_to_the_last_digit() {
    let runs = on_threads(&MODES, 4, |&(name, light, tracking)| {
        let config = config(light, tracking);
        let with = options(&config);
        // (As close together as a real pass stores them where the rule has to work.)
        let (step_deg, frames) = if tracking == TrackingMode::Color { (2.0, 200) } else { (4.0, 96) };
        let pass = |options: &PipelineOptions| run(&config, &motion(step_deg, 1), frames, options);
        (name, pass(&with), pass(&PipelineOptions { leave_out_still: false, ..with.clone() }))
    });
    for (name, on, off) in runs {
        assert_eq!(on.state, Some(TurntableState::NoSupport));
        assert!(on.log.len() > 90 && on.log == off.log, "{name}: tracking changed");
        assert_eq!(off.tracker.still_points_left_out(), 0);
        println!("{name}: background {:?} -> {:?}, {} lost", off.background(), on.background(), on.lost);
        assert_eq!(on.without(), (off.background(), 0), "{name}: the cloud without the rule, and none of the part taken");
        // (Feature tracking follows what stands still in this scene, with and without the rule.)
        if name.ends_with("Color") {
            let points = |(n, share): (usize, f32)| n as f32 * share;
            assert!(off.background().1 > 0.4 && points(on.background()) * 2.0 < points(off.background()), "{name}: {:?} -> {:?}", off.background(), on.background());
        }
    }
}

/// A pass whose turntable is found, and one held in the hand, stay as they are.
#[test]
fn other_passes_do_not_change() {
    let found = MockMotion { dark_platter: false, still_things: &[], ..motion(4.0, 1) };
    let turntable = config(LightSource::HybridHd, TrackingMode::Color);
    let handheld = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..turntable.clone() };
    for (config, motion, state) in [(turntable, found, Some(TurntableState::Cropped)), (handheld, motion(2.0, 1), None)] {
        let on = PipelineOptions { leave_out_still: true, ..options(&config) };
        let passes = [&on, &PipelineOptions { leave_out_still: false, ..on.clone() }].map(|o| run(&config, &motion, 40, o));
        assert_eq!(passes[0].state, state);
        assert!(passes[0].log == passes[1].log && passes[0].cloud() == passes[1].cloud());
        assert!(passes[0].tracker.keyframes().iter().all(|k| !k.leaves_out_still()));
    }
}

/// (background, state, frames lost, worst turn error, points of the part taken, background without the rule)
type Row = ((usize, f32), Option<TurntableState>, usize, f32, usize, (usize, f32));

#[test]
#[ignore = "the table of the report"]
fn the_table() {
    let (seeds, turn, only) = (env("STILL_SEEDS", 5.0) as u64, env("STILL_TURN", 360.0), env("STILL_STEP", 0.0));
    let mut jobs = Vec::new();
    for mode in MODES.into_iter().filter(|m| m.0.contains(&std::env::var("STILL_MODE").unwrap_or_default())) {
        for step in if only > 0.0 { vec![only] } else { vec![0.5, 1.0, 4.0] } {
            jobs.extend((0..seeds).map(|seed| (mode, step, seed)));
        }
    }
    let rows: Vec<Row> = on_threads(&jobs, 6, |&((_, light, tracking), step, seed)| {
        let config = config(light, tracking);
        let r = run(&config, &motion(step, seed), (turn / step) as u64 + 1, &options(&config));
        let (before, part_lost) = r.without();
        eprintln!("{step} degrees, seed {seed}: {before:?} -> {:?}", r.background());
        (r.background(), r.state, r.lost, r.worst_turn_deg, part_lost, before)
    });
    println!("| mode | degrees a frame | background, % of the cloud before | after | points left | part points left out | state | lost | worst turn error |");
    for (jobs, rows) in jobs.chunks(seeds as usize).zip(rows.chunks(seeds as usize)) {
        let ((name, ..), step, _) = jobs[0];
        let shares = |of: fn(&_) -> f32| rows.iter().map(|r| format!("{:.1}", 100.0 * of(r))).collect::<Vec<_>>().join(" / ");
        println!(
            "| {name} | {step} | {} | {} | {} | {} | {:?} | {} | {:.1} |",
            shares(|r: &Row| r.5 .1),
            shares(|r: &Row| r.0 .1),
            rows.iter().map(|r| r.0 .0).sum::<usize>() / rows.len(),
            rows.iter().map(|r| r.4).sum::<usize>(),
            rows[0].1,
            rows.iter().map(|r| r.2).sum::<usize>(),
            rows.iter().map(|r| r.3).fold(0.0, f32::max),
        );
    }
}

#[test]
#[ignore = "a number of the report: what the rule would add to a pass whose turntable is found"]
fn with_a_found_region() {
    for (name, light, tracking) in MODES.into_iter().filter(|m| m.2 == TrackingMode::Color) {
        let config = config(light, tracking);
        let r = run(&config, &MockMotion { dark_platter: false, ..motion(2.0, 1) }, 181, &options(&config));
        let with = r.rebuilt(true);
        println!("{name}: {:?}, {} lost, background {:?}; the rule would leave out {}", r.state, r.lost, r.background(), with.still_points_left_out());
    }
}
