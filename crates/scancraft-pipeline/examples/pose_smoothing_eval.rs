//! Synthetic measurement of the fixed-lag pose smoothing (2026-12-10).
//!
//! A laser pass over a face with a 0.2 mm step, with marker-constellation noise like the user's
//! recordings: six markers seen per frame, each with 3D noise; the Kabsch pose of that
//! constellation places the frame's line points. Without smoothing every frame lands at its own
//! noisy pose; the smoother fits a local quadratic through the neighbouring poses.
//!
//! Reports per frame rate (28 / 80 fps) and lag (3 / 5 / 8, plus off):
//!   * the frame-to-frame offset of the placed points on the flat part (std, mm),
//!   * the scatter inside one frame (the line's own resolution plus the frame's residual tilt),
//!   * the width of the 10-90 % transition across the 0.2 mm step of the union of all frames
//!     (mm; a perfect pose would leave the sensor's own resolution).
//! A fast turn (an arc at 90 deg/s) checks that smoothing follows the motion (no lag artefact).
//!
//! `cargo run --release -p scancraft-pipeline --example pose_smoothing_eval`

use glam::{Quat, Vec3};
use scancraft_core::{Point3D, PointCloud, Transform};
use scancraft_pipeline::smoothing::{PoseSample, PoseSmoother};
use scancraft_slam::kabsch::kabsch_align;

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 33) as f32 / (1u64 << 31) as f32) * 2.0 - 1.0
    }

    fn gauss(&mut self, sigma: f32) -> f32 {
        // 0.577*sigma per axis.
        (0..4).map(|_| self.next()).sum::<f32>() / 2.0 * sigma
    }
}

/// The face: z = 0 for x < 0, `STEP_MM` for x >= 0, spanning y ∈ [-20, 20].
const STEP_MM: f32 = 0.2;
const SPEED_MM_S: f32 = 30.0;
/// Length of the simulated sweep (s): 60 mm, like the flat foot of the user's part.
const SECONDS: f32 = 2.0;
/// Independent noise draws averaged in the table.
const SEEDS: u64 = 5;
/// The sensor's own scatter inside one frame (from the user's measurement: 0.016 mm).
const SENSOR_MM: f32 = 0.016;

fn surface_z(x: f32) -> f32 {
    if x < 0.0 {
        0.0
    } else {
        STEP_MM
    }
}

/// Six markers around the scanner's view at 30 mm radius, 40 mm in front of the face.
fn markers() -> Vec<Vec3> {
    (0..6)
        .map(|i| {
            let a = i as f32 * std::f32::consts::TAU / 6.0;
            Vec3::new(30.0 * a.cos(), 30.0 * a.sin(), 40.0)
        })
        .collect()
}

/// One frame's line: sensor-frame points (x across, y depth) and normals for the truth pose.
fn frame_cloud(rng: &mut Rng, truth: &Transform, center_x: f32) -> PointCloud {
    let mut cloud = PointCloud::new();
    let mut t = -15.0f32;
    while t <= 15.0 {
        let x = center_x + t;
        // Truth world point and its normal, seen from the scanner at `truth`.
        let w = Vec3::new(x, 0.0, surface_z(x));
        let n = Vec3::Z;
        let p = truth.inverse().transform_point3(w) + Vec3::new(rng.gauss(SENSOR_MM), rng.gauss(SENSOR_MM), rng.gauss(SENSOR_MM));
        let n = truth.inverse().rotation * n;
        cloud.push(Point3D::new(p.to_array()).with_normal(n.to_array()));
        t += 0.1;
    }
    cloud
}

/// The noisy marker pose of one frame: sensor marker positions with 3D noise, Kabsch to the
/// world markers.
fn marker_pose(rng: &mut Rng, truth: &Transform, sigma_mm: f32, world_markers: &[Vec3]) -> Transform {
    let sensor: Vec<Vec3> = world_markers
        .iter()
        .map(|m| truth.inverse().transform_point3(*m) + Vec3::new(rng.gauss(sigma_mm), rng.gauss(sigma_mm), rng.gauss(sigma_mm)))
        .collect();
    let (rotation, translation) = kabsch_align(&sensor, world_markers).expect("six markers");
    Transform { rotation, translation, scale: Vec3::ONE }
}

fn truth_pose(t: f32) -> Transform {
    Transform::from_translation(Vec3::new(-25.0 + SPEED_MM_S * t, 0.0, 300.0))
}

#[derive(Debug, Clone, Copy, Default)]
struct Metrics {
    frames: usize,
    inside_mm: f32,
    offset_std_mm: f32,
    step_width_mm: f32,
}

/// Measures the placed points: every frame's sensor points are placed at `poses[i]`; the truth
/// pose of the frame says where they really are.
fn measure(clouds: &[PointCloud], poses: &[Transform], times: &[f32]) -> Metrics {
    let mut per_frame: std::collections::BTreeMap<usize, Vec<f32>> = std::collections::BTreeMap::new();
    let mut edge: Vec<(f32, f32)> = Vec::new();
    for (i, cloud) in clouds.iter().enumerate() {
        let truth = truth_pose(times[i]);
        for p in &cloud.points {
            let ps = Vec3::from_array(p.position);
            let w = truth.transform_point3(ps);
            let q = poses[i].transform_point3(ps);
            // The face is z = 0/0.2 in the truth frame; a frame's own placement error shows as
            // q.z - w.z. Points on the flat part, away from the step, measure the offset.
            // Away from the step both faces are flat: every frame with a line gets points.
            if w.x.abs() > 1.0 {
                per_frame.entry(i).or_default().push(q.z - w.z);
            }
            // The reconstructed surface near the step: placed position and height.
            if q.x > -3.0 && q.x < 3.0 {
                edge.push((q.x, q.z));
            }
        }
    }
    let offsets: Vec<f32> = per_frame
        .values()
        .filter(|v| v.len() >= 20)
        .map(|v| {
            let mut s = v.clone();
            s.sort_by(|a, b| a.total_cmp(b));
            s[s.len() / 2]
        })
        .collect();
    let mean = offsets.iter().sum::<f32>() / offsets.len().max(1) as f32;
    let offset_std = (offsets.iter().map(|o| (o - mean).powi(2)).sum::<f32>() / offsets.len().max(1) as f32).sqrt();
    let mut inside_sq = 0.0f64;
    let mut inside_n = 0usize;
    for v in per_frame.values().filter(|v| v.len() >= 20) {
        let mut s = v.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let med = s[s.len() / 2];
        for z in v {
            inside_sq += ((z - med) as f64).powi(2);
            inside_n += 1;
        }
    }
    let inside = (inside_sq / inside_n.max(1) as f64).sqrt() as f32;
    Metrics { frames: offsets.len(), inside_mm: inside, offset_std_mm: offset_std, step_width_mm: step_width(&edge) }
}

/// Fits `z = STEP * sigmoid((x - x0) / w)` to the placed points near the step and returns `w`
/// (mm): the 10-90 % transition width. A perfect pose leaves the line's own resolution; pose
/// noise in x widens it.
fn step_width(points: &[(f32, f32)]) -> f32 {
    if points.len() < 50 {
        return f32::NAN;
    }
    let mut best = (f32::INFINITY, 0.1f32, 0.0f32);
    let mut w = 0.03f32;
    while w <= 2.0 {
        let mut x0 = -1.0f32;
        while x0 <= 1.0 {
            let mut err = 0.0f64;
            for &(x, z) in points {
                let t = ((x - x0) / w).clamp(-30.0, 30.0);
                let s = STEP_MM / (1.0 + (-t).exp());
                err += ((z - s) as f64).powi(2);
            }
            if err < best.0 as f64 {
                best = (err as f32, w, x0);
            }
            x0 += 0.02;
        }
        w *= 1.15;
    }
    // Refine around the best width.
    let (_, w0, x0) = best;
    let mut w = (w0 / 1.15).max(0.01);
    let end = w0 * 1.15;
    while w <= end {
        let mut x = x0 - 0.02;
        while x <= x0 + 0.02 {
            let mut err = 0.0f64;
            for &(px, z) in points {
                let t = ((px - x) / w).clamp(-30.0, 30.0);
                let s = STEP_MM / (1.0 + (-t).exp());
                err += ((z - s) as f64).powi(2);
            }
            if err < best.0 as f64 {
                best = (err as f32, w, x);
            }
            x += 0.005;
        }
        w *= 1.03;
    }
    best.1
}

/// Runs one configuration: marker-noise calibration is done by the caller, `sigma_mm` is fixed.
fn run(fps: f32, lag: Option<usize>, sigma_mm: f32, seconds: f32, seed: u64) -> (Metrics, Vec<Transform>, Vec<f32>, Vec<PointCloud>) {
    let dt = 1.0 / fps;
    let frames = (seconds * fps) as usize;
    let world_markers = markers();
    let mut rng = Rng(0x9e37_79b9 ^ ((fps as u64) << 8) ^ lag.unwrap_or(0) as u64 ^ seed.wrapping_mul(0x9e37_79b9_7f4a_7c15));
    let mut smoother = lag.map(PoseSmoother::new);
    let mut poses = Vec::with_capacity(frames);
    let mut times = Vec::with_capacity(frames);
    let mut clouds = Vec::with_capacity(frames);
    let mut smoothed_out: Vec<Option<Transform>> = vec![None; frames];
    for i in 0..frames {
        let t = i as f32 * dt;
        let truth = truth_pose(t);
        let cloud = frame_cloud(&mut rng, &truth, truth.translation.x);
        let pose = marker_pose(&mut rng, &truth, sigma_mm, &world_markers);
        poses.push(pose);
        times.push(t);
        clouds.push(cloud);
        if let Some(s) = smoother.as_mut() {
            let sample = PoseSample { frame_index: i as u64, device_ms: (t * 1000.0).round() as u64, pose, quality: None };
            if let Some(e) = s.push(sample) {
                smoothed_out[e.frame_index as usize] = Some(e.pose);
            }
        }
    }
    if let Some(s) = smoother.as_mut() {
        for e in s.flush() {
            smoothed_out[e.frame_index as usize] = Some(e.pose);
        }
    }
    let fused_poses: Vec<Transform> = match lag {
        Some(_) => smoothed_out.iter().map(|p| p.expect("every held frame is flushed")).collect(),
        None => poses.clone(),
    };
    (measure(&clouds, &fused_poses, &times), fused_poses, times, clouds)
}

/// Calibrates the marker noise so the raw frame offset is about 0.1 mm at 80 fps.
fn calibrated_sigma() -> f32 {
    let mut sigma = 0.05f32;
    for i in 0..6 {
        let offset = (0..SEEDS).map(|seed| run(80.0, None, sigma, SECONDS, seed).0.offset_std_mm).sum::<f32>() / SEEDS as f32;
        if std::env::var("DEBUG_SIGMA").is_ok() {
            eprintln!("calibration {i}: sigma {sigma:.4} -> offset {offset:.4} mm");
        }
        let scale = 0.1 / offset.max(1e-4);
        sigma *= scale;
    }
    sigma
}

fn fast_turn(lag: usize) -> (f32, f32, f32) {
    // Arc at 50 mm radius, 1.2 rad/s along it, 90 deg/s about Z, 80 fps, marker noise as in the
    // sweep. Reports the worst smoothed position error (mm) and rotation error (deg).
    let sigma = calibrated_sigma() * 0.5;
    let world_markers = markers();
    let mut rng = Rng(77);
    let mut smoother = PoseSmoother::new(lag);
    let truth = |t: f32| {
        let a = 1.2 * t;
        Transform { rotation: Quat::from_rotation_z(0.5 * t), translation: Vec3::new(-25.0 + 50.0 * a.sin(), 50.0 * (1.0 - a.cos()), 300.0), scale: Vec3::ONE }
    };
    let mut out: Vec<(u64, Transform, Transform)> = Vec::new();
    for i in 0..240u64 {
        let t = i as f32 / 80.0;
        let tr = truth(t);
        let pose = marker_pose(&mut rng, &tr, sigma, &world_markers);
        if let Some(e) = smoother.push(PoseSample { frame_index: i, device_ms: (t * 1000.0).round() as u64, pose, quality: None }) {
            out.push((e.frame_index, e.pose, truth(e.device_ms as f32 / 1000.0)));
        }
    }
    for e in smoother.flush() {
        out.push((e.frame_index, e.pose, truth(e.device_ms as f32 / 1000.0)));
    }
    let mut worst_t = 0.0f32;
    let mut worst_r = 0.0f32;
    let mut along = 0.0f32;
    let velocity = |t: f32| {
        // Derivative of the arc: 1.2 rad/s at 50 mm radius, pointing along the tangent.
        let a = 1.2 * t;
        Vec3::new(60.0 * a.cos(), 60.0 * a.sin(), 0.0).normalize()
    };
    for (f, p, tr) in &out {
        let t = *f as f32 / 80.0;
        let e = p.translation - tr.translation;
        worst_t = worst_t.max(e.length());
        worst_r = worst_r.max(p.rotation.angle_between(tr.rotation).to_degrees());
        along += e.dot(velocity(t));
    }
    (worst_t, worst_r, along / out.len().max(1) as f32)
}

fn main() {
    let sigma = calibrated_sigma();
    println!("marker noise: 0.577*{sigma:.4} mm per axis (tuned so the raw frame offset is ~0.1 mm at 80 fps)\n");
    println!("{:<8} {:>5} {:>7} {:>8} {:>10} {:>11}", "fps", "lag", "frames", "inside", "offset", "step width");
    println!("{:<8} {:>5} {:>7} {:>8} {:>10} {:>11}", "", "", "", "mm", "std mm", "mm");
    let mut all: Vec<(f32, Option<usize>, Metrics, Metrics)> = Vec::new();
    for fps in [28.0f32, 80.0] {
        for lag in [None, Some(3), Some(5), Some(8)] {
            let mut m = Metrics::default();
            let mut inside = 0.0;
            let mut step = 0.0;
            for seed in 0..SEEDS {
                let (one, _p, _t, _c) = run(fps, lag, sigma, SECONDS, seed);
                m.frames = one.frames;
                m.offset_std_mm += one.offset_std_mm / SEEDS as f32;
                inside += one.inside_mm / SEEDS as f32;
                step += one.step_width_mm / SEEDS as f32;
            }
            m.inside_mm = inside;
            m.step_width_mm = step;
            println!(
                "{:<8} {:>5} {:>7} {:>8.4} {:>10.4} {:>11.3}",
                fps,
                lag.map_or("off".to_string(), |k| k.to_string()),
                m.frames,
                m.inside_mm,
                m.offset_std_mm,
                m.step_width_mm
            );
            all.push((fps, lag, m, m));
        }
    }
    println!("\nfast turn (arc + 90 deg/s, 80 fps):");
    for lag in [0, 3, 5, 8] {
        let (t, r, a) = fast_turn(lag);
        println!("  lag {lag}: worst position error {t:.3} mm, rotation {r:.3} deg, mean along-track {a:+.3} mm");
    }
    // A sanity summary: how much the step sharpened at each rate.
    for fps in [28.0f32, 80.0] {
        let raw = all.iter().find(|(f, l, _, _)| *f == fps && l.is_none()).map(|(_, _, m, _)| *m).unwrap();
        println!("\n{fps} fps: raw step width {:.3} mm", raw.step_width_mm);
        for (_, lag, m, _) in all.iter().filter(|(f, l, _, _)| *f == fps && l.is_some()) {
            println!("  lag {lag:?}: step {:+.3} mm ({:.0} %), offset {:.4} -> {:.4} mm", m.step_width_mm - raw.step_width_mm, 100.0 * (m.step_width_mm / raw.step_width_mm - 1.0), raw.offset_std_mm, m.offset_std_mm);
        }
    }
}
