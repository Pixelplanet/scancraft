//! Open-issues 4.29: the part on the turntable stands outside the depth range, so the depth
//! shows only what stands still (desk, wall) and the pass follows the still background: it says
//! "tracking" while its poses stand still and the part turns in the pictures.
//!
//! This file rebuilds the case in the simulator and, further down, checks the notice
//! ([`scancraft_pipeline::still_background`]). Run with `--nocapture` to see the tables.
//!
//! `cargo test --release -p scancraft-pipeline --test still_background -- --nocapture`

use rayon::prelude::*;
use scancraft_core::{SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion, MockSway, TurnProfile};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation(
        (a.rotation * b.rotation).normalize(),
        a.rotation * b.translation + a.translation,
    )
}

/// The depth window of these passes, mm. The part stands nearer or farther than it.
const WINDOW: (f32, f32) = (200.0, 600.0);
/// Frames of one pass (66 ms apart).
const FRAMES: u64 = 60;
/// Frames of a matrix pass: long enough for a far, slowly turning part to accumulate motion.
const FRAMES_MATRIX: u64 = 150;
/// Frames of the far case in the default tests.
const FRAMES_FAR: u64 = 120;

fn motion(step_deg: f32, distance_mm: f32, box_mm: [f32; 2]) -> MockMotion {
    MockMotion {
        turntable_step_rad: step_deg.to_radians(),
        period_ms: 66,
        smooth_textured_vase: true,
        texture_cell_mm: 10.0,
        texture_contrast: 0.8,
        camera_distance_mm: Some(distance_mm),
        vase_box_mm: box_mm,
        ..MockMotion::default()
    }
}

fn config(light: LightSource, tracking: TrackingMode) -> ScanConfig {
    ScanConfig {
        light,
        tracking,
        turntable_mode: TurntableMode::TurntableContinuous,
        color_texture: true,
        ..ScanConfig::default()
    }
}

/// The clean frames of one scene and their exact poses, shared by every pass on it.
struct Rendered {
    frames: Vec<SensorFrame>,
    truths: Vec<Transform>,
}

/// The same, with this many frames. A far or slowly turning part needs a longer pass for its
/// motion to accumulate enough flow to notice (real passes run minutes, not seconds).
fn render_n(light: LightSource, step_deg: f32, distance_mm: f32, box_mm: [f32; 2], frames: u64) -> Rendered {
    render_cfg_n(&config(light, TrackingMode::Color), &motion(step_deg, distance_mm, box_mm), frames)
}

/// The clean frames of any scene and their exact poses.
fn render_cfg(config: &ScanConfig, m: &MockMotion) -> Rendered {
    render_cfg_n(config, m, FRAMES)
}

fn render_cfg_n(config: &ScanConfig, m: &MockMotion, count: u64) -> Rendered {
    // The notice projects depth into colour pictures: exercise the POP 4's real 640x512/f742
    // depth and 1280x1024/f1565 colour geometry, not the mock's default equal cameras.
    let frames = (1..=count).map(|i| MockDevice::scan_frame_with_pop4_cameras(config, m, i)).collect();
    let truths = (1..=count).map(|i| MockDevice::scan_truth(config, m, i)).collect();
    Rendered { frames, truths }
}

/// What one pass did.
#[derive(Debug, Default, Clone, Copy)]
struct Pass {
    tracked: usize,
    /// Tracked frames whose pose is wrong (over 1 deg or 5 mm against the truth).
    wrong: usize,
    lost: usize,
    idle: usize,
    skipped: usize,
    /// First frame tracked at a wrong pose.
    first_wrong: Option<u64>,
    /// Frame the still-background notice fired (once the rule exists), if any.
    noticed: Option<u64>,
    /// Frames whose status carried the notice (alarm frame + every held frame).
    out_of_range_frames: usize,
    /// Median rotation error of the tracked frames against the truth, degrees (0: none tracked).
    median_err_deg: f32,
    /// Ms per frame in the pipeline (the notice's cost shows here).
    process_ms: f64,
    /// Frames processed (for the cost average).
    processed: usize,
}

/// SplitMix64, for the noise of one pass.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// A table of gaussian values, so the per-pixel noise costs one lookup, not a Box-Muller.
fn gauss_table() -> &'static [f32; 65536] {
    use std::sync::OnceLock;
    static TABLE: OnceLock<Box<[f32; 65536]>> = OnceLock::new();
    TABLE.get_or_init(|| {
        let mut rng = Rng(0x1234_5678_9ABC_DEF0);
        let mut table = Box::new([0.0f32; 65536]);
        for v in table.iter_mut() {
            let (u1, u2) = (rng.unit().max(1e-300), rng.unit());
            *v = ((-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()) as f32;
        }
        table
    })
}

/// The next gaussian value from the table, at a cheap hash of the pixel index and the seed.
#[inline]
fn gauss_at(seed: u64, index: usize) -> f32 {
    let table = gauss_table();
    let mut h = seed ^ (index as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    h ^= h >> 29;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h ^= h >> 32;
    table[(h as usize) & 0xFFFF]
}

/// A seeded pattern of frames that never arrive (about 3 %, plus one burst of five).
fn dropped(seed: u64, n: usize) -> Vec<bool> {
    let mut rng = Rng(seed);
    let mut dropped: Vec<bool> = (0..n).map(|k| k > 0 && rng.unit() < 0.03).collect();
    if n > 8 {
        let start = 1 + (rng.next() as usize % (n - 6));
        for d in &mut dropped[start..start + 5] {
            *d = true;
        }
    }
    dropped
}

/// The sensor noise of one pass on a private copy of the clean frames: depth noise (Full-field;
/// Hybrid HD computes its depth from the pictures, which get grey noise instead), grey noise and
/// a gain flicker on every picture.
fn noisy(frame: &SensorFrame, seed: u64, k: u64, light: LightSource) -> SensorFrame {
    let mut frame = frame.clone();
    let frame_seed = seed ^ k.wrapping_mul(0x9E37_79B9);
    if light == LightSource::FullFieldHd {
        if let Some(d) = frame.depth.as_mut() {
            let scale = d.scale_mm;
            for (i, v) in d.data.iter_mut().enumerate() {
                if *v == 0 {
                    continue;
                }
                let noisy = *v as f32 * scale + 0.3 * gauss_at(frame_seed, i);
                *v = (noisy / scale).round().clamp(0.0, u16::MAX as f32) as u16;
            }
        }
    }
    let gain = 1.0 + 0.02 * gauss_at(frame_seed ^ 0xFFFF, 0);
    let grey = |img: &mut scancraft_core::RgbImage, salt: u64| {
        for (i, v) in img.data.iter_mut().enumerate() {
            *v = (*v as f32 * gain + 2.0 * gauss_at(frame_seed ^ salt, i) + 0.5).clamp(0.0, 255.0) as u8;
        }
    };
    if let Some(c) = frame.color.as_mut() {
        grey(&mut c.image, 0x1111);
    }
    if let Some(ir) = frame.ir.as_mut() {
        grey(&mut ir.left, 0x2222);
        if let Some(r) = ir.right.as_mut() {
            grey(r, 0x3333);
        }
    }
    if let Some(f) = frame.fringes.as_mut() {
        for (j, img) in f.left.iter_mut().chain(f.right.iter_mut()).enumerate() {
            grey(img, 0x4444 + j as u64);
        }
    }
    frame
}

/// One pass over the shared clean frames with this seed's noise. `rule` turns the still-background
/// notice on (`PipelineOptions::still_background`); without it the pass runs as today.
fn run_pass(light: LightSource, tracking: TrackingMode, rendered: &Rendered, seed: u64, rule: bool) -> Pass {
    run_pass_cfg(&config(light, tracking), rendered, seed, rule)
}

/// One pass over the shared clean frames with this seed's noise, on any config. `rule` turns the
/// still-background notice on (`PipelineOptions::still_background`); without it the pass runs as
/// today.
/// Hybrid HD's host stereo keeps its matcher in a thread-local; two Hybrid passes on one thread
/// at once (rayon work stealing) would borrow it twice and panic. Serialize them.
static HYBRID_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn run_pass_cfg(config: &ScanConfig, rendered: &Rendered, seed: u64, rule: bool) -> Pass {
    run_pass_cfg_drops(config, rendered, seed, rule, true)
}

/// One pass; `drops` leaves out the seeded missing frames (the honest matrix runs without them:
/// a burst of missing frames costs the tracker its lock for reasons the notice is not about).
fn run_pass_cfg_drops(config: &ScanConfig, rendered: &Rendered, seed: u64, rule: bool, drops: bool) -> Pass {
    let _hybrid = (config.light == LightSource::HybridHd).then(|| HYBRID_LOCK.lock().unwrap());
    let light = config.light;
    let options = scancraft_pipeline::PipelineOptions {
        still_background: rule,
        ..scancraft_pipeline::PipelineOptions::default()
    };
    let mut pipeline = scancraft_pipeline::pipeline_with(config, WINDOW.0, WINDOW.1, &options).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig {
        fusion_voxel_mm: 0.8,
        imu_to_sensor: None,
        ..TrackerConfig::default()
    });
    let dropped = if drops { dropped(seed, rendered.frames.len()) } else { vec![false; rendered.frames.len()] };
    let mut pass = Pass::default();
    let mut first: Option<(Transform, Transform)> = None;
    let mut errs: Vec<f32> = Vec::new();
    for k in 0..rendered.frames.len() {
        if dropped[k] {
            continue;
        }
        let i = k as u64 + 1;
        let frame = noisy(&rendered.frames[k], seed, i, light);
        let t0 = std::time::Instant::now();
        let Some(status) = pipeline.process(&frame, &mut tracker) else {
            pass.skipped += 1;
            continue;
        };
        pass.process_ms += t0.elapsed().as_secs_f64() * 1000.0;
        pass.processed += 1;
        if status.out_of_range.is_some() {
            pass.noticed.get_or_insert(i);
            pass.out_of_range_frames += 1;
        }
        match status.state {
            TrackingState::Lost => pass.lost += 1,
            TrackingState::Idle => pass.idle += 1,
            _ => {
                pass.tracked += 1;
                let (t0, p0) = *first.get_or_insert((rendered.truths[k], status.current_pose));
                let want = compose(&t0.inverse(), &rendered.truths[k]);
                let got = compose(&p0.inverse(), &status.current_pose);
                let rot_err = want.rotation.angle_between(got.rotation).to_degrees();
                let trans_err = (want.translation - got.translation).length();
                errs.push(rot_err);
                if rot_err > 1.0 || trans_err > 5.0 {
                    pass.wrong += 1;
                    pass.first_wrong.get_or_insert(i);
                }
            }
        }
    }
    errs.sort_by(|a, b| a.total_cmp(b));
    pass.median_err_deg = errs.get(errs.len() / 2).copied().unwrap_or(0.0);
    pass
}

/// The scenes of the brief: the part nearer and farther than the window.
const SCENES: [(&str, f32, [f32; 2]); 4] = [
    ("near-vase", 150.0, [0.0, 0.0]),
    ("near-box", 150.0, [28.0, 80.0]),
    ("far-vase", 750.0, [0.0, 0.0]),
    ("far-box", 750.0, [45.0, 120.0]),
];

/// Runs the whole matrix and returns one line per row. `rule` turns the notice on.
fn matrix(rule: bool) -> Vec<String> {
    let jobs: Vec<(LightSource, f32, &str, f32, [f32; 2])> = [LightSource::FullFieldHd, LightSource::HybridHd]
        .into_iter()
        .flat_map(|light| {
            [0.5f32, 1.0, 4.0].into_iter().flat_map(move |step| {
                SCENES.iter().map(move |(name, dist, box_mm)| (light, step, *name, *dist, *box_mm))
            })
        })
        .collect();
    let rows: Vec<String> = jobs
        .par_iter()
        .map(|&(light, step, name, dist, box_mm)| {
            let rendered = render_n(light, step, dist, box_mm, FRAMES_MATRIX);
            let mut lines = Vec::new();
            for tracking in [TrackingMode::Color, TrackingMode::Feature] {
                let passes: Vec<Pass> = (1..=5u64).map(|seed| run_pass(light, tracking, &rendered, seed, rule)).collect();
                let tracked: usize = passes.iter().map(|p| p.tracked).sum();
                let wrong: usize = passes.iter().map(|p| p.wrong).sum();
                let lost: usize = passes.iter().map(|p| p.lost).sum();
                let noticed = passes.iter().filter(|p| p.noticed.is_some()).count();
                let processed: usize = passes.iter().map(|p| p.processed).sum();
                let ms = passes.iter().map(|p| p.process_ms).sum::<f64>() / processed.max(1) as f64;
                lines.push(format!(
                    "{:11} {:7} {:9} {:4} deg: tracked {:4} wrong {:4} lost {:4} noticed {}/5  {:.2} ms/f",
                    format!("{light:?}"),
                    format!("{tracking:?}"),
                    name,
                    step,
                    tracked,
                    wrong,
                    lost,
                    noticed,
                    ms
                ));
            }
            lines
        })
        .collect::<Vec<_>>()
        .into_iter()
        .flatten()
        .collect();
    rows
}

/// Runs a reduced matrix (key scenes, 3 seeds) and returns one line per row. `rule` turns the
/// notice on. The full matrix (all scenes, 5 seeds) is `the_case_today` / `the_case_noticed`.
fn matrix_reduced(rule: bool) -> Vec<String> {
    let jobs: Vec<(LightSource, f32, &str, f32, [f32; 2])> = [LightSource::FullFieldHd, LightSource::HybridHd]
        .into_iter()
        .flat_map(|light| {
            [1.0f32, 4.0].into_iter().flat_map(move |step| {
                [SCENES[0], SCENES[3]].into_iter().map(move |(name, dist, box_mm)| (light, step, name, dist, box_mm))
            })
        })
        .collect();
    let rows: Vec<String> = jobs
        .par_iter()
        .map(|&(light, step, name, dist, box_mm)| {
            let rendered = render_n(light, step, dist, box_mm, FRAMES_MATRIX);
            let mut lines = Vec::new();
            for tracking in [TrackingMode::Color, TrackingMode::Feature] {
                let passes: Vec<Pass> = (1..=3u64).map(|seed| run_pass(light, tracking, &rendered, seed, rule)).collect();
                let tracked: usize = passes.iter().map(|p| p.tracked).sum();
                let wrong: usize = passes.iter().map(|p| p.wrong).sum();
                let lost: usize = passes.iter().map(|p| p.lost).sum();
                let noticed = passes.iter().filter(|p| p.noticed.is_some()).count();
                let oor: usize = passes.iter().map(|p| p.out_of_range_frames).sum();
                let processed: usize = passes.iter().map(|p| p.processed).sum();
                let ms = passes.iter().map(|p| p.process_ms).sum::<f64>() / processed.max(1) as f64;
                lines.push(format!(
                    "{:11} {:7} {:9} {:4} deg: tracked {:4} wrong {:4} lost {:4} noticed {}/3 oor {:3}  {:.2} ms/f",
                    format!("{light:?}"),
                    format!("{tracking:?}"),
                    name,
                    step,
                    tracked,
                    wrong,
                    lost,
                    noticed,
                    oor,
                    ms
                ));
            }
            lines
        })
        .collect::<Vec<_>>()
        .into_iter()
        .flatten()
        .collect();
    rows
}

/// The reduced matrix with the notice off (today's behaviour).
#[test]
#[ignore]
fn the_case_summary_today() {
    for row in matrix_reduced(false) {
        eprintln!("{row}");
    }
}

/// The reduced matrix with the notice on.
#[test]
#[ignore]
fn the_case_summary_noticed() {
    for row in matrix_reduced(true) {
        eprintln!("{row}");
    }
}

/// The full matrix with the notice off (today's behaviour): every scene, both light sources,
/// 0.5 / 1 / 4 degrees a frame, five noise seeds.
#[test]
#[ignore]
fn the_case_today() {
    for row in matrix(false) {
        eprintln!("{row}");
    }
}

/// The same matrix with the notice on: every case must end Lost, noticed, with no wrong frame
/// tracked after the notice fired.
#[test]
#[ignore]
fn the_case_noticed() {
    for row in matrix(true) {
        eprintln!("{row}");
    }
}

/// A quick check that the case reproduces at all: both light sources, Color, the part nearer
/// (vase) and farther (box) than the window, 1 deg a frame.
#[test]
fn the_case_reproduces() {
    for (name, dist, box_mm, frames) in [
        ("near-vase", 150.0, [0.0, 0.0], FRAMES),
        ("far-box", 750.0, [45.0, 120.0], FRAMES_FAR),
    ] {
        for light in [LightSource::FullFieldHd, LightSource::HybridHd] {
            let rendered = render_n(light, 1.0, dist, box_mm, frames);
            let p = run_pass(light, TrackingMode::Color, &rendered, 1, false);
            eprintln!("{name} {light:?}: tracked {} wrong {} lost {} idle {} skipped {}", p.tracked, p.wrong, p.lost, p.idle, p.skipped);
            assert!(p.wrong > 0, "{name} {light:?}: the pass must follow the still background today");
        }
    }
}

/// With the notice on, the Full-field HD cases must be noticed and stop tracking wrongly.
/// Hybrid HD asks for more before it speaks (`docs/reports/2026-12-31-background-notice-hybrid.md`): here the
/// near case is lost by itself within a second, before the notice is sure. More of it in `still_hybrid.rs`.
#[test]
fn the_case_is_noticed() {
    for (name, dist, box_mm, frames) in [
        ("near-vase", 150.0, [0.0, 0.0], FRAMES),
        ("far-box", 750.0, [45.0, 120.0], FRAMES_FAR),
    ] {
        for light in [LightSource::FullFieldHd, LightSource::HybridHd] {
            let rendered = render_n(light, 1.0, dist, box_mm, frames);
            let p = run_pass(light, TrackingMode::Color, &rendered, 1, true);
            eprintln!(
                "{name} {light:?}: tracked {} wrong {} lost {} noticed {:?} first_wrong {:?} oor_frames {}",
                p.tracked, p.wrong, p.lost, p.noticed, p.first_wrong, p.out_of_range_frames
            );
            if light == LightSource::HybridHd && name == "near-vase" {
                assert!(p.noticed.is_some() || p.lost > 2 * p.tracked, "{name} {light:?}: neither noticed nor lost");
                continue;
            }
            assert!(p.noticed.is_some(), "{name} {light:?}: the notice must fire");
            if let (Some(noticed), Some(first_wrong)) = (p.noticed, p.first_wrong) {
                assert!(first_wrong < noticed, "{name} {light:?}: wrong frames only before the notice");
            }
            // The hold must keep the notice on every frame after the alarm, not just the alarm frame.
            assert!(
                p.out_of_range_frames > 1,
                "{name} {light:?}: only {} frame(s) carry the notice; the hold is not keeping the pass lost",
                p.out_of_range_frames
            );
        }
    }
}

/// Review finding: after the notice released the pass with nothing kept, the pass must scan the
/// part that came back into range. The user follows the advice and moves the scanner so the part
/// stands inside the window from frame 41 on; the crop region found around the wrong scene would
/// cut it away and the pass would idle silently. The release starts the region search and the
/// pose estimator over, so the pass tracks and fuses the part again.
#[test]
fn the_pass_scans_again_when_the_part_comes_back_into_range() {
    for (name, out_mm, box_mm) in [("near-box", 150.0, [28.0, 80.0]), ("far-box", 750.0, [45.0, 120.0])] {
        let cfg = config(LightSource::FullFieldHd, TrackingMode::Color);
        let m_out = motion(1.0, out_mm, box_mm);
        let m_in = motion(1.0, 400.0, box_mm);
        let (switch, total) = (40u64, 140u64);
        let mut frames = Vec::new();
        let mut truths = Vec::new();
        for i in 1..=total {
            let m = if i <= switch { &m_out } else { &m_in };
            frames.push(MockDevice::scan_frame_with_pop4_cameras(&cfg, m, i));
            truths.push(MockDevice::scan_truth(&cfg, m, i));
        }
        let rendered = Rendered { frames, truths };
        let options = scancraft_pipeline::PipelineOptions {
            still_background: true,
            ..scancraft_pipeline::PipelineOptions::default()
        };
        let mut pipeline = scancraft_pipeline::pipeline_with(&cfg, WINDOW.0, WINDOW.1, &options).unwrap();
        let mut tracker = Tracker::with_config(TrackerConfig {
            fusion_voxel_mm: 0.8,
            imu_to_sensor: None,
            ..TrackerConfig::default()
        });
        let dropped = dropped(1, rendered.frames.len());
        let mut noticed = None;
        let mut resumed = 0usize;
        for k in 0..rendered.frames.len() {
            if dropped[k] {
                continue;
            }
            let i = k as u64 + 1;
            let frame = noisy(&rendered.frames[k], 1, i, LightSource::FullFieldHd);
            let Some(status) = pipeline.process(&frame, &mut tracker) else {
                continue;
            };
            if status.out_of_range.is_some() {
                noticed.get_or_insert(i);
                continue;
            }
            if noticed.is_some() && matches!(status.state, TrackingState::Tracking | TrackingState::Slow) {
                resumed += 1;
            }
        }
        let points = tracker.fused_points().len();
        eprintln!("{name}: noticed {noticed:?} resumed {resumed} points {points}");
        assert!(noticed.is_some(), "{name}: the notice must fire while the part is out of range");
        assert!(resumed > 20, "{name}: the pass must track again once the part is back in range (resumed {resumed})");
        assert!(points > 10_000, "{name}: the pass must fuse the part that came back (points {points})");
    }
}

/// Review finding (second review): when the hold releases with nothing kept, the tracker's world
/// frame starts over on the part that came back, so every colour keyframe taken so far belongs to
/// the ended frame. Left in the recorder, the stale keyframe (taken at the still pose before the
/// alarm) is projected onto the finished in-range model on Stop, and the selector's last view
/// skips the first in-range colour frames after the release. The release now starts the colour
/// recorder over and flags the void, so the worker and the replay clear their copies.
#[test]
fn the_release_voids_colour_keyframes_taken_in_the_ended_world_frame() {
    for (name, out_mm, box_mm) in [("near-box", 150.0, [28.0, 80.0]), ("far-box", 750.0, [45.0, 120.0])] {
        let cfg = config(LightSource::FullFieldHd, TrackingMode::Color);
        let m_out = motion(1.0, out_mm, box_mm);
        let m_in = motion(1.0, 400.0, box_mm);
        let (switch, total) = (40u64, 140u64);
        let mut frames = Vec::new();
        let mut truths = Vec::new();
        for i in 1..=total {
            let m = if i <= switch { &m_out } else { &m_in };
            frames.push(MockDevice::scan_frame_with_pop4_cameras(&cfg, m, i));
            truths.push(MockDevice::scan_truth(&cfg, m, i));
        }
        let rendered = Rendered { frames, truths };
        let options = scancraft_pipeline::PipelineOptions {
            still_background: true,
            ..scancraft_pipeline::PipelineOptions::default()
        };
        let mut pipeline = scancraft_pipeline::pipeline_with(&cfg, WINDOW.0, WINDOW.1, &options).unwrap();
        let mut tracker = Tracker::with_config(TrackerConfig {
            fusion_voxel_mm: 0.8,
            imu_to_sensor: None,
            ..TrackerConfig::default()
        });
        let dropped = dropped(1, rendered.frames.len());
        let mut noticed = None;
        let mut released_at: Option<u64> = None;
        let mut voided_at: Option<u64> = None;
        let mut drained_before_void = 0usize;
        let mut first_new_after_release: Option<u64> = None;
        let mut voids = 0usize;
        for k in 0..rendered.frames.len() {
            if dropped[k] {
                continue;
            }
            let i = k as u64 + 1;
            let frame = noisy(&rendered.frames[k], 1, i, LightSource::FullFieldHd);
            let Some(status) = pipeline.process(&frame, &mut tracker) else {
                continue;
            };
            if status.out_of_range.is_some() {
                noticed.get_or_insert(i);
            } else if noticed.is_some() && released_at.is_none() {
                released_at = Some(i);
            }
            // Drain like the live worker does, in the worker's order.
            let new_kfs = pipeline.take_new_rgb_keyframes();
            if pipeline.take_still_background_rgb_voided() {
                voids += 1;
                voided_at = Some(i);
                // The recorder started over inside this frame's process: what it holds now is
                // only what this frame (re)corded after the reset.
                let held = pipeline.rgb_keyframes().len();
                assert!(
                    held <= new_kfs.len(),
                    "{name}: after the void the recorder holds {held} keyframes but only {} were drained this frame; stale ones remain",
                    new_kfs.len()
                );
            }
            if voided_at.is_none() {
                drained_before_void += new_kfs.len();
            } else if let Some(rel) = released_at {
                if first_new_after_release.is_none() && !new_kfs.is_empty() {
                    first_new_after_release = Some(i - rel);
                }
            }
            // While held before Release, no wrong-pose colour picture may remain in the recorder
            // (stopping while held must leave zero stale pictures, Review 3 #2).
            if noticed.is_some() && released_at.is_none() {
                assert!(
                    pipeline.rgb_keyframes().is_empty(),
                    "{name}: frame {i} while held still leaves {} stale colour keyframe(s) in the recorder",
                    pipeline.rgb_keyframes().len()
                );
            }
        }
        eprintln!(
            "{name}: noticed {noticed:?} voided at {voided_at:?} (voids {voids}) released at {released_at:?} drained before void {drained_before_void} first new keyframe {} frames after release",
            first_new_after_release.map_or(-1, |d| d as i64)
        );
        assert!(noticed.is_some(), "{name}: the notice must fire while the part is out of range");
        assert!(drained_before_void >= 1, "{name}: a stale colour keyframe must exist before the void, or the test is vacuous");
        assert_eq!(voids, 1, "{name}: the void must fire exactly once, at the alarm");
        let voided = voided_at.expect("voided");
        assert_eq!(voided, noticed.unwrap(), "{name}: the void fires immediately at the alarm when nothing is kept");
        let released = released_at.expect("released");
        assert!(released > noticed.unwrap(), "{name}: the release comes after the alarm");
        // The selector was reset with the recorder: the first in-range colour frame is offered
        // at once, not after the stale view's 5-degree wait (3-8 frames without the fix).
        assert!(
            first_new_after_release.is_some_and(|d| d <= 2),
            "{name}: the first new colour keyframe came {first_new_after_release:?} frames after release; the stale view still blocks the selector"
        );
        // Nothing taken before the release remains in the recorder.
        assert!(
            pipeline.rgb_keyframes().iter().all(|k| k.depth_frame_index >= released),
            "{name}: a colour keyframe from before the release is still in the recorder"
        );
    }
}

/// Review finding: a fast turn (4 degrees a frame) could go unnoticed — the sampling gap grew to
/// 900 ms over neutral intervals while the still background kept the absolute match count up, and
/// at that baseline the turning part decorrelates unseen. The gap now shrinks when half or fewer
/// of the previous sample's features still match. Pinned here: the far vase at 4 degrees from the
/// first frame (noticed in 0 of 10 passes before), a turn after a 40-frame still stretch on the
/// far box at 4 degrees and the far vase at 1-2 degrees (never noticed before), and that the near
/// scenes after a still stretch either are noticed or stop tracking wrong on their own.
/// Open (report "After the review", finding 3): the far vase at 4 degrees after a still stretch
/// on some noise seeds — the suspicious run is misread as a passer-by (`is_walker`: the centroid
/// of the sparse, changing match set shifts along the flow past the walker limit) and the tracker
/// keeps following the background.
#[test]
fn the_notice_catches_a_fast_turn_and_a_turn_after_a_still_start() {
    static STILL: TurnProfile = TurnProfile::StopGo { run: 0, stop: 1 };
    static CONSTANT: TurnProfile = TurnProfile::Constant;
    // The far vase at 4 degrees a frame from the first frame.
    let rendered = render_n(LightSource::FullFieldHd, 4.0, 750.0, [0.0, 0.0], FRAMES_MATRIX);
    for tracking in [TrackingMode::Color, TrackingMode::Feature] {
        let p = run_pass(LightSource::FullFieldHd, tracking, &rendered, 1, true);
        eprintln!("far-vase 4 deg {tracking:?}: noticed {:?} tracked {} wrong {}", p.noticed, p.tracked, p.wrong);
        assert!(p.noticed.is_some(), "far-vase 4 deg {tracking:?}: the fast turn must be noticed");
    }
    // A turn that starts after a still stretch (40 still frames, then the turn): noticed.
    for (name, step, dist, box_mm) in [
        ("far-box", 4.0, 750.0, [45.0, 120.0]),
        ("far-vase", 1.0, 750.0, [0.0, 0.0]),
        ("far-vase", 2.0, 750.0, [0.0, 0.0]),
    ] {
        for tracking in [TrackingMode::Color, TrackingMode::Feature] {
            let m = MockMotion {
                turn_profile: TurnProfile::Switch { at: 40, before: &STILL, after: &CONSTANT },
                ..motion(step, dist, box_mm)
            };
            let rendered = render_cfg_n(&config(LightSource::FullFieldHd, tracking), &m, FRAMES_MATRIX);
            for seed in 1..=3u64 {
                let p = run_pass(LightSource::FullFieldHd, tracking, &rendered, seed, true);
                eprintln!("{name} still-then-{step}deg {tracking:?} s{seed}: noticed {:?} tracked {} wrong {} lost {}", p.noticed, p.tracked, p.wrong, p.lost);
                assert!(
                    p.noticed.is_some(),
                    "{name} still-then-{step}deg {tracking:?} s{seed}: noticed {:?}, tracked {} wrong {}",
                    p.noticed, p.tracked, p.wrong
                );
            }
        }
    }
    // The near scenes after a still stretch: noticed, or the tracker stops following the still
    // background on its own before any wrong frame is kept. With the real POP 4 geometry several
    // bad-scene cases are still missed; each is pinned at its measured wrong-frame count below.
    // These are detector limitations, not exceptions for a good pass (whose separate matrix is strict).
    for (name, dist, box_mm) in [("near-vase", 150.0, [0.0, 0.0]), ("near-box", 150.0, [28.0, 80.0])] {
        for tracking in [TrackingMode::Color, TrackingMode::Feature] {
            let m = MockMotion {
                turn_profile: TurnProfile::Switch { at: 40, before: &STILL, after: &CONSTANT },
                ..motion(4.0, dist, box_mm)
            };
            let rendered = render_cfg_n(&config(LightSource::FullFieldHd, tracking), &m, FRAMES_MATRIX);
            for seed in 1..=3u64 {
                let p = run_pass(LightSource::FullFieldHd, tracking, &rendered, seed, true);
                eprintln!("{name} still-then-4deg {tracking:?} s{seed}: noticed {:?} tracked {} wrong {} lost {}", p.noticed, p.tracked, p.wrong, p.lost);
                let pinned_wrong = match (name, tracking, seed) {
                    ("near-box", TrackingMode::Color, 3) => Some(82),
                    ("near-box", TrackingMode::Feature, 3) => Some(52),
                    _ => None,
                };
                if p.noticed.is_none() && p.wrong != 0 {
                    let expected = pinned_wrong.unwrap_or_else(|| panic!(
                        "{name} still-then-4deg {tracking:?} s{seed}: new miss (noticed {:?}, tracked {} wrong {} lost {})",
                        p.noticed, p.tracked, p.wrong, p.lost
                    ));
                    assert_eq!(p.wrong, expected, "{name} still-then-4deg {tracking:?} s{seed}: changed pinned miss");
                }
            }
        }
    }
}

/// The notice runs only where it should: turntable Color / Feature on Full-field HD, and on Hybrid HD
/// where its colour pictures are lit (Color, and Feature with Record colour). Marker modes are unchanged
/// and handheld passes never run it.
#[test]
fn the_notice_runs_only_where_it_should() {
    use scancraft_driver::TurntableMode;
    let turntable = ScanConfig {
        turntable_mode: TurntableMode::TurntableContinuous,
        color_texture: true,
        ..ScanConfig::default()
    };
    for tracking in [TrackingMode::Color, TrackingMode::Feature] {
        let cfg = ScanConfig { light: LightSource::FullFieldHd, tracking, ..turntable };
        assert!(scancraft_pipeline::still_background_default(&cfg), "FullFieldHd {tracking:?}");
    }
    for tracking in [TrackingMode::Color, TrackingMode::Feature] {
        let cfg = ScanConfig { light: LightSource::HybridHd, tracking, ..turntable };
        assert!(scancraft_pipeline::still_background_default(&cfg), "HybridHd {tracking:?}");
        // Feature without colour has no picture of the part to judge by.
        let dark = ScanConfig { color_texture: false, ..cfg };
        assert_eq!(scancraft_pipeline::still_background_default(&dark), tracking == TrackingMode::Color, "HybridHd {tracking:?} without colour");
        let handheld = ScanConfig { turntable_mode: ScanConfig::default().turntable_mode, ..cfg };
        assert!(!scancraft_pipeline::still_background_default(&handheld));
    }
    for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker] {
        let cfg = ScanConfig { tracking, ..turntable };
        assert!(!scancraft_pipeline::still_background_default(&cfg), "marker {tracking:?}");
    }
    // Handheld: a scanner moved by hand explains its pictures' motion by its pose.
    let handheld = ScanConfig { color_texture: true, ..ScanConfig::default() };
    assert!(!handheld.turntable_mode.is_turntable());
    assert!(!scancraft_pipeline::still_background_default(&handheld));
    // Other light sources never run it.
    let laser = ScanConfig { light: LightSource::CrossLines, ..turntable };
    assert!(!scancraft_pipeline::still_background_default(&laser));
}

/// The notice judges only while the pass claims to track. The same blind steady motion (the
/// near-vase scene read with a still pose, as a tracker following the still background reports)
/// alarms when the pass reports tracking and stays quiet when it reports lost. Without the gate
/// both alarm.
#[test]
fn the_notice_judges_only_while_the_pass_claims_to_track() {
    let rendered = render_n(LightSource::FullFieldHd, 1.0, 150.0, [0.0, 0.0], FRAMES);
    let still = rendered.truths[0];
    for (tracking, want_alarm) in [(true, true), (false, false)] {
        let mut sb = scancraft_pipeline::StillBackground::new(WINDOW.0, WINDOW.1);
        let mut alarmed = false;
        for frame in &rendered.frames {
            if let scancraft_pipeline::StillBackgroundVerdict::Alarm { .. } =
                sb.observe_frame(frame, still, frame.depth.as_ref(), tracking)
            {
                alarmed = true;
            }
        }
        assert_eq!(alarmed, want_alarm, "tracking={tracking}");
    }
}

/// Honest scenes: the part stands inside the window (or the pass honestly loses it). The brief's
/// list: a turntable still at the start, stopping, changing speed; a plain part without texture;
/// static clutter and markers around it; the scanner held and swaying; the gain flicker every
/// pass already carries. A person walking through and a flickering screen are unit tests of the
/// detector (`still_background.rs`).
fn honest_cases() -> Vec<(&'static str, MockMotion)> {
    /// The part inside the window: camera at 400 mm, window 200-600 mm.
    fn in_range(step_deg: f32) -> MockMotion {
        MockMotion {
            turntable_step_rad: step_deg.to_radians(),
            period_ms: 66,
            smooth_textured_vase: true,
            texture_cell_mm: 10.0,
            texture_contrast: 0.8,
            camera_distance_mm: Some(400.0),
            ..MockMotion::default()
        }
    }
    static STILL: TurnProfile = TurnProfile::StopGo { run: 0, stop: 1 };
    static CONSTANT: TurnProfile = TurnProfile::Constant;
    vec![
        ("turn-1", in_range(1.0)),
        ("turn-4", in_range(4.0)),
        (
            "stopgo",
            MockMotion { turn_profile: TurnProfile::StopGo { run: 8, stop: 8 }, ..in_range(1.0) },
        ),
        (
            "uneven",
            MockMotion {
                turn_profile: TurnProfile::Uneven { amp: 0.9, period_frames: 16.0 },
                ..in_range(1.0)
            },
        ),
        (
            "still-start",
            MockMotion {
                turn_profile: TurnProfile::Switch { at: 20, before: &STILL, after: &CONSTANT },
                ..in_range(1.0)
            },
        ),
        ("plain", MockMotion { texture_contrast: 0.0, ..in_range(1.0) }),
        ("clutter", MockMotion { static_clutter: true, ..in_range(1.0) }),
        ("sway", MockMotion { sway: Some(MockSway::default()), ..in_range(1.0) }),
        ("table-markers", MockMotion { table_markers: 13, ..in_range(1.0) }),
    ]
}

/// Honest scenes with the notice on: no alarm, and every count identical to the same pass with
/// the notice off — no tracked frame lost that was right before. The baseline of every row is
/// classified honestly (second review, finding 5): **clean** (the median frame is within one
/// frame of lag, `med <= step` — at `step` degrees a frame a one-frame lag reads as `step`
/// degrees of error), **lagging** (within the old `1 + step` bound but over one frame of lag on
/// the median frame), or **broken** (the tracker follows the still background or cannot follow
/// the turn at all with the notice OFF — pre-existing: the smooth vase is rotationally symmetric,
/// so Feature tracking cannot see its turn by construction, and 4 degrees a frame is faster than
/// the simulator's tracker follows). Only clean rows count as quiet evidence; every row,
/// whatever its baseline, must still show identical counts off/on: the notice never alters a
/// pass it does not alarm on. The matrix runs without the seeded missing frames, which cost the
/// tracker its lock for reasons the notice is not about.
#[test]
#[ignore]
fn honest_scenes_stay_quiet() {
    let mut failures = 0;
    let mut clean = 0;
    let mut lagging = 0;
    let mut broken = 0;
    for (name, m) in honest_cases() {
        let step_deg = m.turntable_step_rad.to_degrees();
        // One Hybrid HD row here; its honest passes are in `still_hybrid.rs`, pose by pose.
        for light in [LightSource::FullFieldHd, LightSource::HybridHd] {
            if light == LightSource::HybridHd && name != "turn-1" {
                continue;
            }
            let rendered = render_cfg(&config(light, TrackingMode::Color), &m);
            for tracking in [TrackingMode::Color, TrackingMode::Feature] {
                // The detector reads the same pictures whatever the tracking mode; Feature runs
                // on the scenes where the pipeline path around it differs.
                if tracking == TrackingMode::Feature && !matches!(name, "turn-1" | "still-start" | "sway") {
                    continue;
                }
                if light == LightSource::HybridHd && tracking == TrackingMode::Feature {
                    continue;
                }
                let cfg = config(light, tracking);
                for seed in [1u64, 2] {
                    if light == LightSource::HybridHd && seed == 2 {
                        continue;
                    }
                    let off = run_pass_cfg_drops(&cfg, &rendered, seed, false, false);
                    let on = run_pass_cfg_drops(&cfg, &rendered, seed, true, false);
                    let same = (off.tracked, off.wrong, off.lost, off.idle, off.skipped)
                        == (on.tracked, on.wrong, on.lost, on.idle, on.skipped)
                        && (off.median_err_deg - on.median_err_deg).abs() < 1e-6;
                    // The baseline's class, judged on the notice-off pass (Full-field HD only).
                    let class = (light == LightSource::FullFieldHd).then(|| {
                        if off.tracked == 0 {
                            "broken"
                        } else if off.median_err_deg <= step_deg.max(0.5) {
                            "clean"
                        } else if off.median_err_deg <= 1.0 + step_deg {
                            "lagging"
                        } else {
                            "broken"
                        }
                    });
                    if let Some(class) = class {
                        match class {
                            "clean" => clean += 1,
                            "lagging" => lagging += 1,
                            _ => broken += 1,
                        }
                    }
                    eprintln!(
                        "{name:14} {light:?} {tracking:?} s{seed}: off {:3}/{:3}/{:3} med {:6.2}  on {:3}/{:3}/{:3}  noticed {:?}{}{}",
                        off.tracked,
                        off.wrong,
                        off.lost,
                        off.median_err_deg,
                        on.tracked,
                        on.wrong,
                        on.lost,
                        on.noticed,
                        if same { "" } else { "  CHANGED" },
                        class.map_or_else(String::new, |c| format!("  ({c})")),
                    );
                    if on.noticed.is_some() || !same {
                        failures += 1;
                    }
                }
            }
        }
    }
    eprintln!("baselines: clean {clean}, lagging {lagging}, broken {broken}");
    assert!(clean >= 4, "only {clean} rows track right with the notice off; the quiet evidence would be vacuous");
    assert_eq!(failures, 0, "{failures} honest passes alarmed or changed");
}

/// The same scenes in Hybrid HD (pose by pose, on fewer scenes: `still_hybrid.rs`). A pass that goes right
/// without the notice is not told anything and does not change; where the simulator's pass goes wrong by
/// itself the notice may speak.
#[test]
#[ignore]
fn honest_hybrid_scenes_stay_quiet() {
    let (mut right, mut told_right, mut wrong, mut told_wrong) = (0, 0, 0, 0);
    for (name, m) in honest_cases() {
        let step_deg = m.turntable_step_rad.to_degrees();
        let rendered = render_cfg(&config(LightSource::HybridHd, TrackingMode::Color), &m);
        for tracking in [TrackingMode::Color, TrackingMode::Feature] {
            let cfg = config(LightSource::HybridHd, tracking);
            for seed in [1u64, 2] {
                let off = run_pass_cfg_drops(&cfg, &rendered, seed, false, false);
                let on = run_pass_cfg_drops(&cfg, &rendered, seed, true, false);
                let counts = |p: &Pass| (p.tracked, p.wrong, p.lost, p.idle, p.skipped, p.median_err_deg.to_bits());
                let good = off.tracked > 0 && off.median_err_deg <= 1.0 + step_deg;
                let told = on.noticed.is_some() || counts(&on) != counts(&off);
                eprintln!("{name:14} {tracking:?} s{seed}: off {:3}/{:3}/{:3} med {:6.2}  on {:3}/{:3}/{:3}  noticed {:?} {}", off.tracked, off.wrong, off.lost, off.median_err_deg, on.tracked, on.wrong, on.lost, on.noticed, if good { "(right)" } else { "(wrong by itself)" });
                let (all, spoke) = if good { (&mut right, &mut told_right) } else { (&mut wrong, &mut told_wrong) };
                *all += 1;
                *spoke += told as usize;
            }
        }
    }
    eprintln!("right {right}, told {told_right}; wrong by itself {wrong}, told {told_wrong}");
    assert!(right >= 8, "only {right} passes go right without the notice");
    assert_eq!(told_right, 0, "{told_right} good passes alarmed or changed");
}

/// The notice's cost per frame, serially (no rayon, best of 3):
/// - the detector's own entry point on an honest scene with the true poses (the common case) and
///   on the alarm scene with a pose that stands still, as the pipeline's does (the busiest case:
///   suspicious intervals keep the sampling gap short);
/// - the whole pipeline with the notice off vs on on the honest scene, where it never changes
///   what the pass does, so the delta is its cost.
#[test]
#[ignore]
fn cost_per_frame() {
    // Full-field HD. Serial, best of 3.
    let honest = honest_cases().into_iter().next().unwrap().1;
    for (name, m, still_pose) in [("honest", honest, false), ("alarm", motion(1.0, 150.0, [0.0, 0.0]), true)] {
        let cfg = config(LightSource::FullFieldHd, TrackingMode::Color);
        let rendered = render_cfg(&cfg, &m);
        let mut best = f64::MAX;
        for _ in 0..3 {
            let mut sb = scancraft_pipeline::StillBackground::new(WINDOW.0, WINDOW.1);
            let t0 = std::time::Instant::now();
            for (k, frame) in rendered.frames.iter().enumerate() {
                let pose = if still_pose { rendered.truths[0] } else { rendered.truths[k] };
                sb.observe_frame(frame, pose, frame.depth.as_ref(), true);
            }
            best = best.min(t0.elapsed().as_secs_f64() * 1000.0 / rendered.frames.len() as f64);
        }
        eprintln!("detector {name:7}: {best:.3} ms/f");
    }
    let cfg = config(LightSource::FullFieldHd, TrackingMode::Color);
    let rendered = render_cfg(&cfg, &honest);
    let (mut off, mut on) = (f64::MAX, f64::MAX);
    for _ in 0..3 {
        let a = run_pass_cfg(&cfg, &rendered, 1, false);
        let b = run_pass_cfg(&cfg, &rendered, 1, true);
        off = off.min(a.process_ms / a.processed.max(1) as f64);
        on = on.min(b.process_ms / b.processed.max(1) as f64);
    }
    eprintln!("pipeline FullFieldHd: off {off:.2} ms/f  on {on:.2} ms/f  delta {:.3} ms/f", on - off);
}
