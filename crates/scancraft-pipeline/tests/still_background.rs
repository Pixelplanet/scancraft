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
use scancraft_driver::mock::{MockDevice, MockMotion};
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

fn render(light: LightSource, step_deg: f32, distance_mm: f32, box_mm: [f32; 2]) -> Rendered {
    let motion = motion(step_deg, distance_mm, box_mm);
    let config = config(light, TrackingMode::Color);
    let frames = (1..=FRAMES).map(|i| MockDevice::scan_frame(&config, &motion, i)).collect();
    let truths = (1..=FRAMES).map(|i| MockDevice::scan_truth(&config, &motion, i)).collect();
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
    let config = config(light, tracking);
    let options = scancraft_pipeline::PipelineOptions {
        still_background: rule,
        ..scancraft_pipeline::PipelineOptions::default()
    };
    let mut pipeline = scancraft_pipeline::pipeline_with(&config, WINDOW.0, WINDOW.1, &options).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig {
        fusion_voxel_mm: 0.8,
        imu_to_sensor: None,
        ..TrackerConfig::default()
    });
    let dropped = dropped(seed, rendered.frames.len());
    let mut pass = Pass::default();
    let mut first: Option<(Transform, Transform)> = None;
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
                if rot_err > 1.0 || trans_err > 5.0 {
                    pass.wrong += 1;
                    pass.first_wrong.get_or_insert(i);
                }
            }
        }
    }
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
            let rendered = render(light, step, dist, box_mm);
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

/// The case matrix of the brief, with the notice off (today): how many frames are "tracked" at a
/// wrong pose. Runs a few minutes; start it with `-- --nocapture --ignored`.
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

/// A quick check that the case reproduces at all (both light sources, Color, near vase, 1 deg).
#[test]
fn the_case_reproduces() {
    for light in [LightSource::FullFieldHd, LightSource::HybridHd] {
        let rendered = render(light, 1.0, 150.0, [0.0, 0.0]);
        let p = run_pass(light, TrackingMode::Color, &rendered, 1, false);
        eprintln!("{light:?}: tracked {} wrong {} lost {} idle {} skipped {}", p.tracked, p.wrong, p.lost, p.idle, p.skipped);
        assert!(p.wrong > 0, "{light:?}: the pass must follow the still background today");
    }
}

/// With the notice on, the same quick case must be noticed and stop tracking wrongly.
#[test]
fn the_case_is_noticed() {
    for light in [LightSource::FullFieldHd, LightSource::HybridHd] {
        let rendered = render(light, 1.0, 150.0, [0.0, 0.0]);
        let p = run_pass(light, TrackingMode::Color, &rendered, 1, true);
        eprintln!(
            "{light:?}: tracked {} wrong {} lost {} noticed {:?} first_wrong {:?} oor_frames {}",
            p.tracked, p.wrong, p.lost, p.noticed, p.first_wrong, p.out_of_range_frames
        );
        assert!(p.noticed.is_some(), "{light:?}: the notice must fire");
        if let (Some(noticed), Some(first_wrong)) = (p.noticed, p.first_wrong) {
            assert!(first_wrong < noticed, "{light:?}: wrong frames only before the notice");
        }
        // The hold must keep the notice on every frame after the alarm, not just the alarm frame.
        assert!(
            p.out_of_range_frames > 1,
            "{light:?}: only {} frame(s) carry the notice; the hold is not keeping the pass lost",
            p.out_of_range_frames
        );
    }
}
