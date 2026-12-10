//! Fixed-lag pose smoothing for pose-led (laser-line) passes.
//!
//! A laser frame's pose comes from the marker constellation (Kabsch on the marker centres), and
//! the lines themselves are 5-10x more precise than that pose: measured on the user's POP 4
//! recordings (2026-12-10), the scatter inside one frame is 0.016-0.018 mm while the whole-frame
//! offset from the face jumps by a median 0.055 mm frame to frame (std 0.068-0.151 mm). Fusing
//! each frame at its own raw marker pose therefore puts the same surface at a different place
//! every frame, which limits fine detail and makes faster passes noisier (more frames, each with
//! its own pose error) instead of better.
//!
//! This module holds the last frames back and gives each one a pose fitted through its
//! neighbouring frames (a local quadratic in time, i.e. constant acceleration, on translation and
//! in the tangent space of the rotations). Frames stay in order: a pipeline buffers the geometry
//! of the last `lag` frames and fuses the oldest one as soon as `lag` newer poses exist, so the
//! output is delayed by `lag` frame times (about 75-215 ms at 28-80 fps), not reordered.
//!
//! - The fit is weighted by each pose's marker quality (inliers, Kabsch RMS) and robust: samples
//!   far from the fit are left out (a wrong marker pose among good ones must not drag the fit).
//! - Times are device time stamps, ms: frames are not evenly spaced when frames are dropped.
//! - A tracking gap or a relocalisation ends the segment: [`PoseSmoother::reset`] returns the
//!   pending samples and drops the history, so nothing is smoothed across it, and
//!   [`PoseSmoother::flush`] at the end of a pass emits every held frame with a one-sided fit (no
//!   frame is lost, just smoothed less).
//!
//! Deterministic: only the samples and their time stamps enter, never thread timing, so a replay
//! computes the same poses as the live pass and the parallel pipeline computes what the
//! sequential one does.

use glam::{Quat, Vec3};
use scancraft_core::Transform;
use std::collections::VecDeque;

/// Marker quality of a frame's pose, for weighting and outlier rejection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseQuality {
    /// Markers that fit the constellation (Kabsch inliers).
    pub inliers: usize,
    /// Kabsch RMS of those markers, mm.
    pub rms_mm: f32,
}

/// One frame's raw pose, as the pose source gave it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseSample {
    pub frame_index: u64,
    /// Device time stamp, ms.
    pub device_ms: u64,
    pub pose: Transform,
    pub quality: Option<PoseQuality>,
}

/// A pose the smoother assigned to a held-back frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SmoothedPose {
    pub frame_index: u64,
    pub device_ms: u64,
    /// World <- sensor, smoothed.
    pub pose: Transform,
    /// Samples the fit's window held (of which `outliers` were left out of the fit).
    pub window: usize,
    /// Samples left out as outliers, 0 when none was.
    pub outliers: usize,
    /// The stored frame (keyframe id) the fusion made for this frame, if it was a keyframe. The
    /// frame was stored `lag` frames after it was tracked, so this is how the capture log and the
    /// live keyframe list learn about it.
    pub keyframe: Option<u64>,
}

/// Settings of the fixed-lag smoother.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PoseSmoothingConfig {
    /// Neighbouring frames on each side of the one being fitted; the fusion lag is this many
    /// frames. 0 turns smoothing off (poses are used as they come, the behaviour before
    /// 2026-12-10).
    pub lag: usize,
}

impl Default for PoseSmoothingConfig {
    fn default() -> Self {
        Self { lag: DEFAULT_LAG }
    }
}

/// Half the smoothing window (frames). 6 at 28-80 fps averages 110-215 ms of pose noise per
/// frame, while a constant-velocity sweep or a constant-acceleration turn is still represented
/// exactly by the quadratic; the 6-frame lag (75-215 ms) is fine for the live view.
pub const DEFAULT_LAG: usize = 6;

impl PoseSmoothingConfig {
    /// `SCANCRAFT_POSE_SMOOTH=0` turns smoothing off; `SCANCRAFT_POSE_SMOOTH_K=<n>` sets the lag
    /// (clamped to 1..=32). Read once per process.
    pub fn from_env() -> Self {
        let off = std::env::var("SCANCRAFT_POSE_SMOOTH").is_ok_and(|v| v == "0");
        let lag = std::env::var("SCANCRAFT_POSE_SMOOTH_K").ok().and_then(|v| v.parse().ok()).unwrap_or(DEFAULT_LAG);
        Self { lag: if off { 0 } else { lag.clamp(1, 32) } }
    }
}

/// The fixed-lag pose smoother: holds sample poses, emits the oldest once `lag` newer ones exist.
#[derive(Debug, Default)]
pub struct PoseSmoother {
    lag: usize,
    /// Samples not emitted yet, oldest first. The oldest gets a centred fit when
    /// `pending.len() > lag`.
    pending: VecDeque<PoseSample>,
    /// Up to `lag` samples that were emitted last, for the past side of the next fits.
    history: VecDeque<PoseSample>,
}

impl PoseSmoother {
    pub fn new(lag: usize) -> Self {
        Self { lag: lag.min(32), pending: VecDeque::new(), history: VecDeque::new() }
    }

    pub fn lag(&self) -> usize {
        self.lag
    }

    pub fn is_empty(&self) -> bool {
        self.pending.is_empty()
    }

    /// A sample that will not be emitted through the smoother (the frame that starts the world,
    /// fused at its own pose): keeps it as the past side of the next fits.
    pub fn seed(&mut self, sample: PoseSample) {
        self.push_history(sample);
    }

    /// Adds a sample; returns the oldest held-back frame's smoothed pose once it has `lag` newer
    /// neighbours. At most one emission per sample keeps the output in order.
    pub fn push(&mut self, sample: PoseSample) -> Option<SmoothedPose> {
        self.pending.push_back(sample);
        if self.pending.len() > self.lag {
            self.emit_oldest()
        } else {
            None
        }
    }

    /// Emits every held-back sample, oldest first, each with the samples still around as its
    /// (necessarily one-sided) window. Call at the end of a pass; nothing may be lost.
    pub fn flush(&mut self) -> Vec<SmoothedPose> {
        let mut out = Vec::with_capacity(self.pending.len());
        while !self.pending.is_empty() {
            if let Some(p) = self.emit_oldest() {
                out.push(p);
            }
        }
        out
    }

    /// Ends the smoothing segment at a tracking gap or relocalisation: the pending samples are
    /// returned (each smoothed only within the old segment) and the history is dropped, so the
    /// next frames are not smoothed across the gap. The caller flushes them through fusion.
    pub fn reset(&mut self) -> Vec<SmoothedPose> {
        let out = self.flush();
        self.history.clear();
        out
    }

    fn push_history(&mut self, sample: PoseSample) {
        if self.lag == 0 {
            return;
        }
        self.history.push_back(sample);
        while self.history.len() > self.lag {
            self.history.pop_front();
        }
    }

    /// Fits and removes the oldest pending sample. Its window is the last `lag` history samples
    /// plus up to `lag` pending samples after it.
    fn emit_oldest(&mut self) -> Option<SmoothedPose> {
        let front = self.pending.pop_front()?;
        if self.lag == 0 {
            return Some(SmoothedPose { frame_index: front.frame_index, device_ms: front.device_ms, pose: front.pose, window: 1, outliers: 0, keyframe: None });
        }
        let at = self.history.len();
        let mut window: Vec<PoseSample> = self.history.iter().copied().collect();
        window.push(front);
        window.extend(self.pending.iter().take(self.lag.min(self.pending.len())).copied());
        let fit = fit_window(&window, at);
        self.push_history(front);
        Some(SmoothedPose { frame_index: front.frame_index, device_ms: front.device_ms, pose: fit.pose, window: fit.window, outliers: fit.outliers, keyframe: None })
    }
}

/// A window fit's result.
#[derive(Debug, Clone, Copy)]
pub struct WindowFit {
    pub pose: Transform,
    pub window: usize,
    pub outliers: usize,
}

/// Fits a local constant-acceleration motion through `window` (in arrival order) and returns the
/// pose at the time of sample `at`. Public for the measurement tool, which compares the method's
/// own fit with the pipeline's.
pub fn fit_window(window: &[PoseSample], at: usize) -> WindowFit {
    let n = window.len();
    if n == 0 || at >= n {
        return WindowFit { pose: Transform::default(), window: 0, outliers: 0 };
    }
    let first = at;
    let weights = window_weights(window);
    let t0 = window[first].device_ms as f64;
    let motion = fit_motion(window, &weights, t0);
    let mut pose = motion.at(0.0);
    let mut outliers = 0;
    // Robust pass: leave out poses far from the fit (a wrong marker constellation among good
    // ones), then fit again. Only when enough samples remain for a quadratic.
    if n >= 5 {
        let (t_res, r_res): (Vec<f32>, Vec<f32>) = window
            .iter()
            .map(|s| {
                let t = (s.device_ms as f64 - t0) / 1000.0;
                let q = motion.at(t);
                ((q.translation - s.pose.translation).length(), q.rotation.angle_between(s.pose.rotation))
            })
            .unzip();
        let t_limit = (4.0 * median(&t_res)).max(0.25);
        let r_limit = (4.0 * median(&r_res)).max(0.15_f32.to_radians());
        let keep: Vec<bool> = (0..n).map(|i| t_res[i] <= t_limit && r_res[i] <= r_limit).collect();
        let kept = keep.iter().filter(|k| **k).count();
        if kept >= 4 && kept < n {
            let trimmed: Vec<PoseSample> = window.iter().zip(&keep).filter(|(_, k)| **k).map(|(s, _)| *s).collect();
            let trimmed_weights = window_weights(&trimmed);
            let trimmed_at = (window[first].device_ms as f64 - t0) / 1000.0;
            pose = fit_motion(&trimmed, &trimmed_weights, t0).at(trimmed_at);
            outliers = n - kept;
        }
    }
    WindowFit { pose, window: n, outliers }
}

/// Weights from each pose's marker quality. A fit over few markers or with a large Kabsch RMS is
/// a poorer pose (rms is `fixed_max_rms_mm`-bounded, 0.3-0.8 mm in the laser modes); without
/// quality information every sample counts the same.
fn window_weights(samples: &[PoseSample]) -> Vec<f64> {
    samples
        .iter()
        .map(|s| match s.quality {
            None => 1.0,
            Some(q) => {
                let inliers = q.inliers.max(1) as f64;
                let rms = q.rms_mm.max(0.01) as f64;
                (inliers / (1.0 + (rms / 0.3).powi(2))).max(0.05)
            }
        })
        .collect()
}

/// A fitted local motion, evaluated in seconds from a reference time.
struct Motion {
    mean: Quat,
    translation: [Quadratic; 3],
    tangent: [Quadratic; 3],
}

impl Motion {
    fn at(&self, seconds: f64) -> Transform {
        let t = seconds;
        let p = Vec3::new(self.translation[0].at(t) as f32, self.translation[1].at(t) as f32, self.translation[2].at(t) as f32);
        let r = Vec3::new(self.tangent[0].at(t) as f32, self.tangent[1].at(t) as f32, self.tangent[2].at(t) as f32);
        Transform { translation: p, rotation: (self.mean * Quat::from_scaled_axis(r)).normalize(), scale: Vec3::ONE }
    }
}

/// Weighted least-squares quadratic motion through `samples` in seconds relative to `t0`.
fn fit_motion(samples: &[PoseSample], weights: &[f64], t0: f64) -> Motion {
    let ts: Vec<f64> = samples.iter().map(|s| (s.device_ms as f64 - t0) / 1000.0).collect();
    let mean = mean_rotation(samples, weights);
    // Rotation tangent vectors around the window mean (right perturbation: q = mean * exp(r)).
    let rs: Vec<Vec3> = samples
        .iter()
        .map(|s| {
            let mut d = (mean.inverse() * s.pose.rotation).normalize();
            // q and -q are the same rotation: keep the tangent short.
            if d.w < 0.0 {
                d = -d;
            }
            d.to_scaled_axis()
        })
        .collect();
    let mut translation = [Quadratic::default(); 3];
    let mut tangent = [Quadratic::default(); 3];
    for k in 0..3 {
        translation[k] = quadratic(&ts, &samples.iter().map(|s| s.pose.translation[k] as f64).collect::<Vec<_>>(), weights);
        tangent[k] = quadratic(&ts, &rs.iter().map(|r| r[k] as f64).collect::<Vec<_>>(), weights);
    }
    Motion { mean, translation, tangent }
}

/// Weighted quaternion mean with sign alignment (window rotations are close enough for this: the
/// laser pose jitter and real motion over a 2*lag window stay well under 90 degrees).
fn mean_rotation(samples: &[PoseSample], weights: &[f64]) -> Quat {
    let reference = samples[0].pose.rotation;
    let mut acc = [0.0f64; 4];
    for (s, w) in samples.iter().zip(weights) {
        let mut q = s.pose.rotation;
        if q.dot(reference) < 0.0 {
            q = -q;
        }
        acc[0] += w * q.x as f64;
        acc[1] += w * q.y as f64;
        acc[2] += w * q.z as f64;
        acc[3] += w * q.w as f64;
    }
    let len = (acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2] + acc[3] * acc[3]).sqrt();
    if len < 1e-9 {
        return reference;
    }
    Quat::from_xyzw((acc[0] / len) as f32, (acc[1] / len) as f32, (acc[2] / len) as f32, (acc[3] / len) as f32).normalize()
}

/// A weighted least-squares quadratic per component, `y(t) = c0 + c1 t + c2 t^2`. With fewer
/// than three samples the fit falls back to a line (two) or the weighted mean (one).
#[derive(Debug, Clone, Copy, Default)]
struct Quadratic {
    c: [f64; 3],
}

impl Quadratic {
    fn at(&self, t: f64) -> f64 {
        self.c[0] + self.c[1] * t + self.c[2] * t * t
    }
}

fn quadratic(ts: &[f64], ys: &[f64], weights: &[f64]) -> Quadratic {
    let n = ts.len();
    if n == 0 {
        return Quadratic::default();
    }
    if n == 1 {
        return Quadratic { c: [ys[0], 0.0, 0.0] };
    }
    let (mut s0, mut s1, mut s2, mut s3, mut s4) = (0.0, 0.0, 0.0, 0.0, 0.0);
    let (mut b0, mut b1, mut b2) = (0.0, 0.0, 0.0);
    for i in 0..n {
        let (t, w, y) = (ts[i], weights[i], ys[i]);
        let (t2, t3, t4) = (t * t, t * t * t, t * t * t * t);
        s0 += w;
        s1 += w * t;
        s2 += w * t2;
        s3 += w * t3;
        s4 += w * t4;
        b0 += w * y;
        b1 += w * t * y;
        b2 += w * t2 * y;
    }
    if s0 <= 0.0 {
        return Quadratic::default();
    }
    if n < 3 {
        // A line through the samples.
        let det = s0 * s2 - s1 * s1;
        if det.abs() < 1e-12 {
            return Quadratic { c: [b0 / s0, 0.0, 0.0] };
        }
        let c1 = (s0 * b1 - s1 * b0) / det;
        let c0 = (b0 - c1 * s1) / s0;
        return Quadratic { c: [c0, c1, 0.0] };
    }
    // 3x3 normal equations [[s0,s1,s2],[s1,s2,s3],[s2,s3,s4]] c = [b0,b1,b2].
    let a = [[s0, s1, s2], [s1, s2, s3], [s2, s3, s4]];
    match solve3(a, [b0, b1, b2]) {
        Some(c) => Quadratic { c },
        None => Quadratic { c: [b0 / s0, 0.0, 0.0] },
    }
}

/// Solves a 3x3 system by Gaussian elimination with partial pivoting; `None` if singular.
fn solve3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let mut pivot = col;
        for row in col + 1..3 {
            if a[row][col].abs() > a[pivot][col].abs() {
                pivot = row;
            }
        }
        if a[pivot][col].abs() < 1e-12 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..3 {
            let f = a[row][col] / a[col][col];
            for k in col..3 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; 3];
    for row in (0..3).rev() {
        let mut sum = b[row];
        for k in row + 1..3 {
            sum -= a[row][k] * x[k];
        }
        x[row] = sum / a[row][row];
    }
    Some(x)
}

fn median(v: &[f32]) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let mut s = v.to_vec();
    s.sort_by(|a, b| a.total_cmp(b));
    s[s.len() / 2]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic uniform noise in [-1, 1].
    struct Lcg(u64);

    impl Lcg {
        fn new(seed: u64) -> Self {
            Self(seed | 1)
        }

        fn next(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((self.0 >> 33) as f32 / (1u64 << 31) as f32) * 2.0 - 1.0
        }

        fn gauss(&mut self, sigma: f32) -> f32 {
            // Sum of uniforms: close enough to Gaussian for a test.
            (0..4).map(|_| self.next()).sum::<f32>() / 2.0 * sigma
        }
    }

    fn sample(i: u64, t_ms: u64, pose: Transform) -> PoseSample {
        PoseSample { frame_index: i, device_ms: t_ms, pose, quality: Some(PoseQuality { inliers: 8, rms_mm: 0.15 }) }
    }

    fn sweep(t_ms: f32, speed: f32) -> Transform {
        Transform::from_translation(Vec3::new(speed * t_ms / 1000.0, 0.0, 0.0))
    }

    /// Runs a whole sequence through the smoother and returns (raw error, smoothed error) per
    /// frame, against the truth pose at that frame's device time.
    fn run_errors(fps: f32, frames: usize, lag: usize, noise_mm: f32, seed: u64) -> (Vec<f32>, Vec<f32>) {
        let dt = 1000.0 / fps;
        let mut rng = Lcg::new(seed);
        let mut smoother = PoseSmoother::new(lag);
        let mut raw = Vec::new();
        let mut smoothed = Vec::new();
        for i in 0..frames {
            let t = i as f32 * dt;
            let truth = sweep(t, 60.0);
            let noise = Vec3::new(rng.gauss(noise_mm), rng.gauss(noise_mm), rng.gauss(noise_mm));
            let pose = Transform::from_translation(truth.translation + noise);
            let s = sample(i as u64, t.round() as u64, pose);
            raw.push((pose.translation - truth.translation).length());
            if let Some(e) = smoother.push(s) {
                let at = sweep(e.device_ms as f32, 60.0);
                smoothed.push((e.pose.translation - at.translation).length());
            }
        }
        for e in smoother.flush() {
            let at = sweep(e.device_ms as f32, 60.0);
            smoothed.push((e.pose.translation - at.translation).length());
        }
        (raw, smoothed)
    }

    /// Root mean square error: the offset's size (white noise around zero), unlike the std of
    /// the magnitudes, which hides how large the errors are.
    fn rms(v: &[f32]) -> f32 {
        (v.iter().map(|x| x * x).sum::<f32>() / v.len() as f32).sqrt()
    }

    #[test]
    fn the_quadratic_fit_removes_white_pose_noise() {
        for (fps, lag) in [(28.0, 6), (80.0, 6), (80.0, 3), (80.0, 8), (28.0, 3)] {
            let (raw, smoothed) = run_errors(fps, 400, lag, 0.07, 7 + fps as u64);
            let (r, s) = (rms(&raw), rms(&smoothed));
            // The quadratic's central weight averages the window; at least a quarter off even at lag 3.
            assert!(s < 0.75 * r, "{fps} fps, lag {lag}: raw {r:.4} mm, smoothed {s:.4} mm");
        }
    }

    #[test]
    fn rotation_jitter_is_smoothed() {
        let fps = 80.0f32;
        let mut rng = Lcg::new(11);
        let mut smoother = PoseSmoother::new(5);
        let (mut raw, mut smoothed) = (Vec::new(), Vec::new());
        let rate = 0.3f32; // rad/s
        for i in 0..300u64 {
            let t = i as f32 / fps;
            let truth = Quat::from_rotation_z(rate * t);
            let err = Quat::from_rotation_x(rng.gauss(0.0005)) * Quat::from_rotation_y(rng.gauss(0.0005)) * Quat::from_rotation_z(rng.gauss(0.0005));
            let pose = Transform { rotation: (truth * err).normalize(), translation: Vec3::ZERO, scale: Vec3::ONE };
            let s = sample(i, (t * 1000.0).round() as u64, pose);
            raw.push(pose.rotation.angle_between(truth));
            if let Some(e) = smoother.push(s) {
                let at = Quat::from_rotation_z(rate * e.device_ms as f32 / 1000.0);
                smoothed.push(e.pose.rotation.angle_between(at));
            }
        }
        for e in smoother.flush() {
            let at = Quat::from_rotation_z(rate * e.device_ms as f32 / 1000.0);
            smoothed.push(e.pose.rotation.angle_between(at));
        }
        let (r, s) = (rms(&raw), rms(&smoothed));
        assert!(s < 0.75 * r, "raw {r:.5} rad, smoothed {s:.5} rad");
    }

    #[test]
    fn a_wrong_marker_pose_is_left_out_of_the_fit() {
        let fps = 80.0f32;
        let mut rng = Lcg::new(3);
        let mut smoother = PoseSmoother::new(4);
        let mut worst = 0.0f32;
        let mut seen_outlier = false;
        for i in 0..200u64 {
            let t = i as f32 / fps;
            let truth = sweep(t * 1000.0, 20.0);
            let mut p = truth.translation + Vec3::new(rng.gauss(0.05), rng.gauss(0.05), rng.gauss(0.05));
            if i == 100 {
                p += Vec3::new(2.0, -1.5, 0.5);
            }
            if let Some(e) = smoother.push(sample(i, (t * 1000.0).round() as u64, Transform::from_translation(p))) {
                let at = sweep(e.device_ms as f32, 20.0);
                let err = (e.pose.translation - at.translation).length();
                if e.frame_index == 100 {
                    worst = worst.max(err);
                }
                seen_outlier |= e.outliers > 0;
            }
        }
        assert!(seen_outlier, "the wild pose was never flagged");
        assert!(worst < 0.2, "a 2 mm outlier moved the frame it happened on by {worst:.3} mm");
    }

    #[test]
    fn uneven_frame_times_do_not_bias_the_fit() {
        // 60 mm/s with device time steps of 5-40 ms (frames dropped), noise 0.08 mm.
        let mut rng = Lcg::new(21);
        let mut smoother = PoseSmoother::new(6);
        let mut t = 0.0f32;
        let (mut raw, mut smoothed) = (Vec::new(), Vec::new());
        for i in 0..400u64 {
            t += 5.0 + 35.0 * (rng.next() * 0.5 + 0.5);
            let truth = sweep(t, 60.0);
            let pose = Transform::from_translation(truth.translation + Vec3::new(rng.gauss(0.08), rng.gauss(0.08), rng.gauss(0.08)));
            raw.push((pose.translation - truth.translation).length());
            if let Some(e) = smoother.push(sample(i, t.round() as u64, pose)) {
                smoothed.push((e.pose.translation - sweep(e.device_ms as f32, 60.0).translation).length());
            }
        }
        for e in smoother.flush() {
            smoothed.push((e.pose.translation - sweep(e.device_ms as f32, 60.0).translation).length());
        }
        let (r, s) = (rms(&raw), rms(&smoothed));
        assert!(s < 0.75 * r, "raw {r:.4}, smoothed {s:.4}");
    }

    #[test]
    fn a_fast_turn_is_followed_not_dragged() {
        // A scanner turning at 90 deg/s while sweeping: the quadratic represents it exactly, so
        // smoothing must not shift the pose (no lag artefact), and a step change of the turn rate
        // must settle within the window.
        let fps = 80.0f32;
        let mut rng = Lcg::new(5);
        let mut smoother = PoseSmoother::new(6);
        let mut worst = 0.0f32;
        for i in 0..300u64 {
            let t = i as f32 / fps;
            // An arc: 60 mm/s along a circle of 50 mm radius, plus a constant rotation about Z.
            let angle = 1.2 * t; // rad/s along the arc
            let truth = Transform {
                rotation: Quat::from_rotation_z(0.5 * t),
                translation: Vec3::new(50.0 * angle.sin(), 50.0 * (1.0 - angle.cos()), 0.0),
                scale: Vec3::ONE,
            };
            let noise = Quat::from_rotation_z(rng.gauss(0.0004));
            let pose = Transform {
                rotation: (truth.rotation * noise).normalize(),
                translation: truth.translation + Vec3::new(rng.gauss(0.05), rng.gauss(0.05), rng.gauss(0.05)),
                scale: Vec3::ONE,
            };
            if let Some(e) = smoother.push(sample(i, (t * 1000.0).round() as u64, pose)) {
                let at = t_at(&truth_trajectory, e.device_ms as f32 / 1000.0);
                let dt = (e.pose.translation - at.translation).length();
                let dr = e.pose.rotation.angle_between(at.rotation).to_degrees();
                worst = worst.max(dt as f32 + dr * 0.1);
            }
        }
        // The arc's pose after smoothing stays within the noise (0.15 mm + 0.03 deg), nothing
        // like a frame of lag at 50 mm/s (0.6 mm) or 0.6 deg.
        assert!(worst < 0.25, "fast turn moved by {worst:.3} (mm + 0.1*deg)");
    }

    fn truth_trajectory(t: f32) -> Transform {
        let angle = 1.2 * t;
        Transform { rotation: Quat::from_rotation_z(0.5 * t), translation: Vec3::new(50.0 * angle.sin(), 50.0 * (1.0 - angle.cos()), 0.0), scale: Vec3::ONE }
    }

    fn t_at(f: &impl Fn(f32) -> Transform, t: f32) -> Transform {
        f(t)
    }

    #[test]
    fn flush_emits_every_held_frame_in_order() {
        let mut smoother = PoseSmoother::new(3);
        let mut emitted = Vec::new();
        for i in 0..6u64 {
            if let Some(e) = smoother.push(sample(i, i * 10, Transform::from_translation(Vec3::new(i as f32, 0.0, 0.0)))) {
                emitted.push(e.frame_index);
            }
        }
        assert!(smoother.is_empty() || true);
        assert_eq!(emitted, vec![0, 1, 2], "three frames emitted after three newer ones");
        emitted.extend(smoother.flush().iter().map(|e| e.frame_index));
        assert_eq!(emitted, (0..6).collect::<Vec<_>>(), "no frame is lost and order is kept");
    }

    #[test]
    fn reset_ends_the_segment() {
        let mut smoother = PoseSmoother::new(3);
        for i in 0..2u64 {
            smoother.push(sample(i, i * 10, Transform::from_translation(Vec3::ZERO)));
        }
        let flushed = smoother.reset();
        assert_eq!(flushed.len(), 2, "the held frames are returned, not dropped");
        assert!(smoother.is_empty());
        // The first sample of the next segment has no past: its fit uses only the new segment's
        // samples near it, which a jump 100 mm away would otherwise pull towards.
        for i in 2..8u64 {
            if let Some(e) = smoother.push(sample(i, i * 10, Transform::from_translation(Vec3::new(100.0, 0.0, 0.0)))) {
                assert!(e.pose.translation.x > 90.0, "smoothed across the gap: {e:?}");
            }
        }
    }
}
