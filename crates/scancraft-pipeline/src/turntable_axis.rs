//! Turntable passes without a support plane (`TurntableState::NoSupport`): the platter axis
//! fitted from the accepted poses' motion, a crop to the volume that turns about it, a
//! one-angle motion model and loop closure (docs/reports/2026-12-20-turntable-axis.md).
//!
//! With the scanner fixed and the object turning, every accepted pose is (within noise) one
//! reference pose rotated about one fixed line — the platter axis in the tracker's world
//! (object) frame. [`AxisEstimator`] fits that line from the screw axes of consecutive pose
//! pairs (robust least squares, two consistent windows, a quality gate). Once the axis is
//! known, [`AxisMode`] predicts each frame's pose as a rotation about the axis by the measured
//! angular rate, has the tracker project accepted poses onto the axis and refuse off-axis ones,
//! and — once the stored keyframes span enough turn to tell turning surface from static
//! scenery — derives the capture volume around the axis and rebuilds the model from the stored
//! keyframes with that crop, so scenery placed before the axis was known never remains.

use glam::{Quat, Vec3};
use scancraft_core::{DepthMap, PointCloud, Transform};
use scancraft_slam::{Keyframe, TurnAxis, TurnAxisModel};

use crate::FrameGeometry;

/// Least total turn the axis fit spans before it is accepted (deg). A longer window averages
/// the per-frame pose noise down: the fit's error becomes a systematic surface offset once
/// poses are projected onto the axis, so it is worth waiting for. Measured as the SIGNED turn
/// along the fitted direction (a stationary platter's pose jitter cancels out and never
/// reaches this, where a sum of unsigned pair angles would accumulate it into a bogus fit).
pub const MIN_TURN_DEG: f32 = 30.0;
/// Frames in `Collecting` with no split at all (neither a depth gap nor separable motion)
/// before the mode gives up and the pass continues without it, with a log line instead of
/// silence.
pub(crate) const ABANDON_FRAMES: usize = 90;

/// Least consecutive pose pairs in the fit.
pub const MIN_PAIRS: usize = 6;
/// A screw pair spans at least this much turn (deg): below it the pair's screw direction is
/// dominated by per-frame pose noise, not by the platter's motion. At the owner's slow platter
/// (~0.27 deg/frame) a consecutive pair carries ~0.3 deg of signal against ~0.1 deg of pose
/// noise, which perturbs its screw direction by ~20 deg; a 5 deg baseline brings the
/// perturbation to ~1.6 deg, inside the fit's gates. Each pose is paired with the earliest
/// later pose this far away, so the baseline grows with the platter's speed instead of being
/// fixed at one frame.
pub const MIN_PAIR_DEG: f32 = 5.0;
/// A screw pair spans at most this much turn (deg).
pub const MAX_PAIR_DEG: f32 = 20.0;
/// How many poses ahead the pair search looks for its baseline (bounds the search cost on a
/// stationary pass, where no pair ever reaches [`MIN_PAIR_DEG`]).
const MAX_PAIR_LOOKAHEAD: usize = 150;
/// A fit whose screw-axis residuals exceed this (mm RMS) is refused; collection continues.
pub const MAX_FIT_RESIDUAL_MM: f32 = 3.0;
/// A fit whose per-pair screw directions spread more than this (deg) about the mean is refused.
pub const MAX_FIT_SPREAD_DEG: f32 = 2.0;
/// The two halves of the fit window must agree within this (deg / mm), else the fit is refused.
/// The mm bound is twice the one-angle model's off-axis tolerance ([`OFF_AXIS_MM`]): two halves
/// this far apart put the combined fit within about the tolerance of both, so a accepted fit
/// cannot sit further off than the model refuses poses for.
pub const MAX_HALF_DISAGREE_DEG: f32 = 1.5;
pub const MAX_HALF_DISAGREE_MM: f32 = 6.0;
/// Consecutive frames the tracker refuses as off the fitted axis before the fit is dropped and
/// collection restarts (only while nothing has been fused yet; see
/// [`AxisMode::observe_axis_refusal`]).
pub const MAX_AXIS_REFUSALS: usize = 8;
/// Keyframes must span at least this much turn before the capture volume is derived from them.
pub const VOLUME_MIN_SPAN_DEG: f32 = 60.0;
/// One-angle model tolerances: an accepted pose off the axis by more than this is refused
/// (lost) instead of fused at a wrong position.
pub const OFF_AXIS_DEG: f32 = 1.5;
pub const OFF_AXIS_MM: f32 = 3.0;
/// The provisional registration crop while the axis is known but the volume is not derived
/// yet: a generous cylinder about the axis (the object turns about it, so it lies near it).
pub const PROVISIONAL_RADIUS_MM: f32 = 250.0;
pub const PROVISIONAL_BELOW_MM: f32 = 400.0;
pub const PROVISIONAL_ABOVE_MM: f32 = 400.0;
/// Margins of the derived volume around the confirmed turning surface.
pub const VOLUME_RADIUS_MARGIN_MM: f32 = 30.0;
pub const VOLUME_TOP_MARGIN_MM: f32 = 40.0;
/// Without a platter layer, the crop starts this far beyond the confirmed surface (one voxel
/// and a noise margin, so no confirmed surface is cut).
pub const VOLUME_BOTTOM_SAFE_MM: f32 = 12.0;
/// A dominant layer further than this from the nearer extreme of the confirmed surface is not
/// the platter top (a large flat face in the middle of the part has surface on both sides).
pub const PLATTER_LAYER_MAX_THIN_SIDE_MM: f32 = 20.0;
/// Loop closure fires once the unwrapped angle passes a full turn by this much (deg).
pub const CLOSURE_MARGIN_DEG: f32 = 20.0;

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

/// One consecutive pose pair's screw motion (world frame): the sensor's motion between two
/// accepted frames, which for a turntable is a rotation about the platter axis.
#[derive(Debug, Clone, Copy)]
struct ScrewPair {
    rotation: Quat,
    translation: Vec3,
    /// Unit screw direction (sign-canonicalised against the fit's mean).
    axis: Vec3,
    /// Rotation angle (rad, 0..pi).
    angle: f32,
}

/// The fitted axis and its quality.
#[derive(Debug, Clone, Copy)]
pub struct AxisFit {
    pub axis: TurnAxis,
    /// RMS residual of the screw-axis position fit (mm).
    pub residual_mm: f32,
    /// Weighted spread of the per-pair screw directions about the fitted direction (deg).
    pub spread_deg: f32,
    /// Total turn the fit spans (deg).
    pub turn_deg: f32,
    /// Pairs used in the fit.
    pub pairs: usize,
}

/// Fits one axis line from screw pairs: direction by sign-aligned weighted mean with outlier
/// rejection, position by robust least squares on `(I - R_i) c = t_i - (dir . t_i) dir` in the
/// plane perpendicular to the direction. Returns the direction, the axis point closest to the
/// world origin, the residual RMS (mm) and the directional spread (deg).
fn fit_axis(pairs: &[ScrewPair]) -> Option<(Vec3, Vec3, f32, f32)> {
    if pairs.len() < 3 {
        return None;
    }
    let mut dir = pairs[0].axis;
    let mut used: Vec<ScrewPair> = pairs.to_vec();
    for _ in 0..3 {
        let mut sum = Vec3::ZERO;
        let mut wsum = 0.0f32;
        for p in &used {
            let a = if p.axis.dot(dir) < 0.0 { -p.axis } else { p.axis };
            sum += a * p.angle;
            wsum += p.angle;
        }
        if wsum <= 0.0 {
            return None;
        }
        dir = (sum / wsum).normalize_or_zero();
        if dir.length_squared() < 0.5 {
            return None;
        }
        // Reject pairs whose screw direction deviates strongly (a mis-tracked step).
        let before = used.len();
        used.retain(|p| {
            let a = if p.axis.dot(dir) < 0.0 { -p.axis } else { p.axis };
            a.angle_between(dir).to_degrees() <= 3.0
        });
        if used.len() < 3 {
            return None;
        }
        if used.len() == before {
            break;
        }
    }
    let mut wsum = 0.0f32;
    let mut spread = 0.0f32;
    for p in &used {
        let a = if p.axis.dot(dir) < 0.0 { -p.axis } else { p.axis };
        let d = a.angle_between(dir);
        spread += p.angle * d * d;
        wsum += p.angle;
    }
    let spread_deg = (spread / wsum.max(1e-6)).sqrt().to_degrees();

    // Position: c = x e1 + y e2 (the axis point closest to the origin, c . dir = 0).
    let e1 = dir.any_orthonormal_vector();
    let e2 = dir.cross(e1);
    let solve = |used: &[ScrewPair]| -> Option<(Vec3, f32)> {
        let (mut a00, mut a01, mut a11) = (0.0f64, 0.0f64, 0.0f64);
        let (mut g0, mut g1) = (0.0f64, 0.0f64);
        for p in used {
            let r = p.rotation;
            // Columns of (I - R) restricted to the plane: e1 - R e1, e2 - R e2.
            let c0 = e1 - r * e1;
            let c1 = e2 - r * e2;
            let b = p.translation - dir * p.translation.dot(dir);
            a00 += c0.dot(c0) as f64;
            a01 += c0.dot(c1) as f64;
            a11 += c1.dot(c1) as f64;
            g0 += c0.dot(b) as f64;
            g1 += c1.dot(b) as f64;
        }
        let det = a00 * a11 - a01 * a01;
        if det.abs() < 1e-9 {
            return None;
        }
        let x = ((a11 * g0 - a01 * g1) / det) as f32;
        let y = ((a00 * g1 - a01 * g0) / det) as f32;
        let c = e1 * x + e2 * y;
        let residual = (used
            .iter()
            .map(|p| {
                let r = p.rotation;
                let b = p.translation - dir * p.translation.dot(dir);
                let pred = c - r * c;
                (pred - b).length_squared()
            })
            .sum::<f32>()
            / used.len() as f32)
            .sqrt();
        Some((c, residual))
    };
    let (mut point, mut residual) = solve(&used)?;
    // One robust refit: drop pairs whose position residual is a clear outlier.
    let residuals: Vec<f32> = used
        .iter()
        .map(|p| {
            let b = p.translation - dir * p.translation.dot(dir);
            (point - p.rotation * point - b).length()
        })
        .collect();
    let mut sorted = residuals.clone();
    sorted.sort_by(f32::total_cmp);
    let median = sorted[sorted.len() / 2];
    let limit = median.max(2.0) * 3.0;
    let kept: Vec<ScrewPair> = used.iter().zip(&residuals).filter(|(_, r)| **r <= limit).map(|(p, _)| *p).collect();
    if kept.len() >= 3 && kept.len() < used.len() {
        used = kept;
        let (c, r) = solve(&used)?;
        point = c;
        residual = r;
    }
    Some((dir, point, residual, spread_deg))
}

/// The platter axis estimator: accepted poses (tracker world <- sensor) with their device
/// times go in; a quality-gated axis fit comes out once the turn spans enough consistent
/// motion. A poor fit is refused and collection continues.
pub struct AxisEstimator {
    poses: Vec<(u64, Transform)>,
    fit: Option<AxisFit>,
}

impl Default for AxisEstimator {
    fn default() -> Self {
        Self::new()
    }
}

impl AxisEstimator {
    pub fn new() -> Self {
        Self { poses: Vec::new(), fit: None }
    }

    pub fn fit(&self) -> Option<AxisFit> {
        self.fit
    }

    pub fn poses(&self) -> &[(u64, Transform)] {
        &self.poses
    }

    /// Feeds one accepted pose. Returns the fit on the call that first accepts one.
    pub fn observe(&mut self, ts_ms: u64, pose: Transform) -> Option<AxisFit> {
        if self.fit.is_some() {
            return self.fit;
        }
        if let Some(&(last_ts, _)) = self.poses.last() {
            if ts_ms <= last_ts {
                return None;
            }
        }
        self.poses.push((ts_ms, pose));
        if self.poses.len() > 600 {
            // Keep the window bounded; the reference pose stays the first one kept.
            self.poses.remove(0);
        }
        self.fit = self.try_fit();
        self.fit
    }

    fn try_fit(&self) -> Option<AxisFit> {
        let poses = &self.poses;
        if poses.len() < MIN_PAIRS + 1 {
            return None;
        }
        // Screw pairs over an adaptive baseline: each pose is paired with the earliest later
        // pose at least MIN_PAIR_DEG away (at most MAX_PAIR_DEG), and the next pair starts where
        // this one ended (non-overlapping, so the pairs' noise is independent). A fixed
        // one-frame baseline would let per-frame pose noise dominate the screw direction on a
        // slow platter and the fit would never pass its gates.
        let mut pairs: Vec<ScrewPair> = Vec::new();
        let mut i = 0;
        while i + 1 < poses.len() {
            let (t0, p0) = &poses[i];
            let mut next = None;
            let lookahead = (i + MAX_PAIR_LOOKAHEAD).min(poses.len());
            for j in i + 1..lookahead {
                let (t1, p1) = &poses[j];
                if *t1 <= *t0 {
                    continue;
                }
                let d = compose(p1, &p0.inverse());
                let q = if d.rotation.w < 0.0 { -d.rotation } else { d.rotation };
                let v = Vec3::new(q.x, q.y, q.z);
                let vlen = v.length();
                if vlen < 1e-6 {
                    continue;
                }
                let angle = 2.0 * vlen.atan2(q.w);
                let deg = angle.to_degrees();
                if deg > MAX_PAIR_DEG {
                    break;
                }
                if deg >= MIN_PAIR_DEG {
                    next = Some((j, d, v / vlen, angle));
                    break;
                }
            }
            match next {
                Some((j, d, axis, angle)) => {
                    pairs.push(ScrewPair { rotation: d.rotation, translation: d.translation, axis, angle });
                    i = j;
                }
                None => i += 1,
            }
        }
        if pairs.len() < MIN_PAIRS {
            return None;
        }
        let (dir, point, residual_mm, spread_deg) = fit_axis(&pairs)?;
        // The turn the fit spans: the SIGNED sum of the pair angles along the fitted direction,
        // over the pairs that pass the same 3 deg outlier gate fit_axis applies. A turning
        // platter accumulates it linearly; a stationary one's pose jitter cancels (random
        // signs), so jitter alone can never reach MIN_TURN_DEG and produce a bogus axis.
        let turn_deg: f32 = pairs
            .iter()
            .filter(|p| {
                let a = if p.axis.dot(dir) < 0.0 { -p.axis } else { p.axis };
                a.angle_between(dir).to_degrees() <= 3.0
            })
            .map(|p| p.angle.to_degrees() * if p.axis.dot(dir) < 0.0 { -1.0 } else { 1.0 })
            .sum();
        if turn_deg < MIN_TURN_DEG {
            return None;
        }
        if residual_mm > MAX_FIT_RESIDUAL_MM || spread_deg > MAX_FIT_SPREAD_DEG {
            return None;
        }
        // Two consistent windows: the first and second half of the pairs must fit the same axis.
        let half = pairs.len() / 2;
        let (d0, c0, _, _) = fit_axis(&pairs[..half])?;
        let (d1, c1, _, _) = fit_axis(&pairs[half..])?;
        if d0.angle_between(d1).to_degrees() > MAX_HALF_DISAGREE_DEG || c0.distance(c1) > MAX_HALF_DISAGREE_MM {
            return None;
        }
        Some(AxisFit {
            axis: TurnAxis { point, dir },
            residual_mm,
            spread_deg,
            turn_deg,
            pairs: pairs.len(),
        })
    }
}

/// The capture volume around the fitted axis: a cylinder about it, bounded along the axis by
/// the platter top when it was found (the dominant thin layer at an extreme of the confirmed
/// turning surface; the crop cuts a little into the thin side beyond it) and otherwise by a
/// safe margin beyond the confirmed surface. Heights are measured from `axis.point` along
/// `axis.dir`; the direction's sign is arbitrary, so `bottom_mm`/`top_mm` are simply the lower
/// and upper height bounds.
#[derive(Debug, Clone, Copy)]
pub struct AxisVolume {
    pub axis: TurnAxis,
    pub radius_mm: f32,
    /// Heights along the axis, measured from `axis.point`.
    pub bottom_mm: f32,
    pub top_mm: f32,
}

impl AxisVolume {
    pub fn contains(&self, world: Vec3) -> bool {
        let d = world - self.axis.point;
        let h = d.dot(self.axis.dir);
        if h < self.bottom_mm || h > self.top_mm {
            return false;
        }
        (d - self.axis.dir * h).length_squared() <= self.radius_mm * self.radius_mm
    }
}

/// A copy of `depth` with every pixel outside the axis volume zeroed (the pixel's sensor-frame
/// point taken to the world frame with `pose`), so the visibility check and colour features
/// see only what the crop keeps. A depth without intrinsics passes through unchanged.
pub fn mask_depth_to_axis_volume(depth: &DepthMap, volume: &AxisVolume, pose: &Transform) -> DepthMap {
    let Some(k) = depth.intrinsics else { return depth.clone() };
    let (w, h) = (depth.width as usize, depth.height as usize);
    let mut out = depth.clone();
    for v in 0..h {
        for u in 0..w {
            let i = v * w + u;
            let raw = depth.data[i];
            if raw == 0 {
                continue;
            }
            let z = raw as f32 * depth.scale_mm;
            let p = Vec3::new((u as f32 - k.cx) * z / k.fx, z, -(v as f32 - k.cy) * z / k.fy);
            if !volume.contains(pose.transform_point3(p)) {
                out.data[i] = 0;
            }
        }
    }
    out
}

/// Derives the capture volume from the stored keyframes: world-frame voxels (10 mm, in
/// axis-aligned coordinates) hit by keyframes spanning at least [`VOLUME_MIN_SPAN_DEG`] of
/// believed turn are turning surface (they stay put in the object frame while the platter
/// turns); static scenery sweeps through a voxel in at most ~40 deg. Returns `None` while the
/// keyframes span too little turn or too little surface confirms.
pub fn derive_volume(axis: &TurnAxis, reference: &Transform, keyframes: &[Keyframe], near_limit_mm: Option<f32>) -> Option<AxisVolume> {
    const CELL_MM: f32 = 10.0;
    // Believed angle of each keyframe, unwrapped in storage order.
    let mut angles: Vec<f32> = Vec::with_capacity(keyframes.len());
    let mut prev = 0.0f32;
    for kf in keyframes {
        let mut a = axis.signed_angle(&kf.pose, reference);
        while a - prev > std::f32::consts::PI {
            a -= std::f32::consts::TAU;
        }
        while a - prev < -std::f32::consts::PI {
            a += std::f32::consts::TAU;
        }
        prev = a;
        angles.push(a);
    }
    let span_rad = angles.iter().copied().fold(f32::NEG_INFINITY, f32::max) - angles.iter().copied().fold(f32::INFINITY, f32::min);
    if span_rad < VOLUME_MIN_SPAN_DEG.to_radians() {
        return None;
    }
    let e1 = axis.dir.any_orthonormal_vector();
    let e2 = axis.dir.cross(e1);
    // Voxel -> (min angle, max angle, hits, sum of heights, sum of radial distances). The sums
    // keep the voxel's actual mean height and radius (cell centres would quantise the platter
    // layer by half a cell). Only points nearer than the safe start's near-layer split can
    // confirm: a static plane perpendicular to the axis (the desk around the platter) is mapped
    // onto itself by the rotation, so every one of its cells is re-occupied at every angle and
    // no world-frame test can tell that from turning surface — the depth separation the safe
    // start already relies on is what keeps scenery out.
    let mut voxels: std::collections::HashMap<[i32; 3], (f32, f32, usize, f32, f32)> = std::collections::HashMap::new();
    for (kf, &angle) in keyframes.iter().zip(&angles) {
        if kf.discarded {
            continue;
        }
        let points = kf.sensor_points();
        let step = (points.len() / 3000).max(1);
        for (p, _) in points.iter().step_by(step) {
            if near_limit_mm.is_some_and(|limit| p.y >= limit) {
                continue;
            }
            let w = kf.pose.transform_point3(*p);
            let d = w - axis.point;
            let h = d.dot(axis.dir);
            let (x, y) = (d.dot(e1), d.dot(e2));
            let key = [(x / CELL_MM).floor() as i32, (y / CELL_MM).floor() as i32, (h / CELL_MM).floor() as i32];
            let e = voxels.entry(key).or_insert((angle, angle, 0, 0.0, 0.0));
            e.0 = e.0.min(angle);
            e.1 = e.1.max(angle);
            e.2 += 1;
            e.3 += h;
            e.4 += x.hypot(y);
        }
    }
    let min_span = VOLUME_MIN_SPAN_DEG.to_radians();
    let mut radial: Vec<f32> = Vec::new();
    let mut heights: Vec<f32> = Vec::new();
    for (_, &(lo, hi, hits, sum_h, sum_r)) in &voxels {
        if hits < 3 || hi - lo < min_span {
            continue;
        }
        radial.push(sum_r / hits as f32);
        heights.push(sum_h / hits as f32);
    }
    if radial.len() < 20 {
        return None;
    }
    radial.sort_by(f32::total_cmp);
    heights.sort_by(f32::total_cmp);

    let p98 = |v: &[f32]| v[(v.len() * 98 / 100).min(v.len() - 1)];
    let radius_mm = (p98(&radial) + VOLUME_RADIUS_MARGIN_MM).clamp(40.0, 250.0);
    let (h_lo, h_hi) = (heights[0], heights[heights.len() - 1]);
    // The platter top: the dominant thin layer perpendicular to the axis at an extreme of the
    // confirmed surface (the surface the object stands on, which turns with it; the platter
    // rim beyond it is thin). The axis direction's sign is arbitrary, so the object side is
    // the side with more confirmed extent: the crop cuts a little into the thin side (as the
    // supported path cuts at its plane margin) and keeps the object side whole, so no part
    // surface is cost. Without such a layer, a safe margin beyond the confirmed surface.
    let mut bins: std::collections::HashMap<i32, usize> = std::collections::HashMap::new();
    for &h in &heights {
        *bins.entry((h / 2.0).floor() as i32).or_default() += 1;
    }
    let mut bottom_mm = h_lo - VOLUME_BOTTOM_SAFE_MM;
    let mut top_mm = h_hi + VOLUME_TOP_MARGIN_MM;
    let mut layers: Vec<f32> = bins
        .iter()
        .filter(|(&b, &c)| {
            let center = b as f32 * 2.0;
            let band = heights.iter().filter(|&&h| (h - center).abs() <= 2.0).count();
            c * 4 >= heights.len() && band * 4 >= heights.len()
        })
        .map(|(&b, _)| b as f32 * 2.0)
        .collect();
    layers.sort_by(f32::total_cmp);
    for layer in layers {
        let (below, above) = (layer - h_lo, h_hi - layer);
        let (thin, object_above) = if below < above { (below, true) } else { (above, false) };
        if thin > PLATTER_LAYER_MAX_THIN_SIDE_MM {
            continue;
        }
        if object_above {
            bottom_mm = layer - 3.0;
        } else {
            top_mm = layer + 3.0;
        }
        break;
    }
    Some(AxisVolume { axis: *axis, radius_mm, bottom_mm, top_mm })
}

/// Where an unsupported turntable pass's axis mode stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AxisPhase {
    /// No axis yet: frames are tracked but nothing is fused; keyframes keep their full points.
    Collecting,
    /// Axis fitted: poses are predicted and enforced on the axis; registration is cropped to a
    /// generous cylinder about it; still nothing fused until the volume can be derived.
    AxisKnown,
    /// Volume derived: frames are cropped to it and fused; the model was rebuilt from the
    /// stored keyframes with the crop.
    Cropping,
}

/// The axis mode of one unsupported turntable pass: estimator, angle state, volume, closures.
pub struct AxisMode {
    pub estimator: AxisEstimator,
    fit: Option<AxisFit>,
    reference: Transform,
    /// Unwrapped on-axis angle of the last accepted pose (rad).
    angle: f32,
    last_ts_ms: u64,
    rate_rad_s: f32,
    recent: std::collections::VecDeque<(u64, f32)>,
    volume: Option<AxisVolume>,
    phase: AxisPhase,
    /// Full revolutions closed so far.
    closures: usize,
    /// Angle of the last volume-derivation attempt (rad): derivation is retried as the turn
    /// grows, not every frame (it reads every stored keyframe).
    last_derive_angle: f32,
    /// Angle of the last closure attempt (rad): a refused closure is retried as the turn grows.
    last_closure_angle: f32,
    /// The safe start's near-layer split, chosen once on the first usable view (the same split
    /// Hybrid HD passes use against a remote wall): registration looks only at sensor depths
    /// below this while the volume is not derived, so static scenery behind the near layer
    /// cannot anchor the tracker at a wrong pose.
    near_limit_mm: Option<f32>,
    near_split_tried: bool,
    /// Consecutive frames the tracker refused as off the fitted axis ([`MAX_AXIS_REFUSALS`]).
    axis_refusals: usize,
    /// Deferred frames seen in `Collecting` without any split (for [`ABANDON_FRAMES`]).
    collecting_frames: usize,
    /// Unwrapped on-axis angle at which cropping (fusion) started (rad): the first RGB
    /// keyframe of the pass is captured at this angle, which anchors the angle unwrapping
    /// when a loop closure re-poses the stored colour keyframes (review finding M7).
    crop_start_angle: f32,
}

impl AxisMode {
    pub fn new() -> Self {
        Self {
            estimator: AxisEstimator::new(),
            fit: None,
            reference: Transform::default(),
            angle: 0.0,
            last_ts_ms: 0,
            rate_rad_s: 0.0,
            recent: std::collections::VecDeque::new(),
            volume: None,
            phase: AxisPhase::Collecting,
            closures: 0,
            last_derive_angle: 0.0,
            last_closure_angle: 0.0,
            near_limit_mm: None,
            near_split_tried: false,
            axis_refusals: 0,
            collecting_frames: 0,
            crop_start_angle: 0.0,
        }
    }

    pub fn phase(&self) -> AxisPhase {
        self.phase
    }

    pub fn fit(&self) -> Option<AxisFit> {
        self.fit
    }

    /// The pose the axis angles are measured against (angle 0).
    pub fn reference(&self) -> Transform {
        self.reference
    }

    pub fn volume(&self) -> Option<AxisVolume> {
        self.volume
    }

    /// The unwrapped on-axis angle of the last accepted pose (rad).
    pub fn angle_rad(&self) -> f32 {
        self.angle
    }

    /// The unwrapped on-axis angle at which cropping (fusion) started (rad); 0 before.
    pub fn crop_start_angle(&self) -> f32 {
        self.crop_start_angle
    }

    pub fn closures(&self) -> usize {
        self.closures
    }

    /// Feeds one accepted pose (tracker world <- sensor) with its device time. Returns true
    /// when the axis was accepted on this call.
    pub fn observe(&mut self, ts_ms: u64, pose: Transform) -> bool {
        self.axis_refusals = 0;
        let accepted_now = self.fit.is_none() && self.estimator.observe(ts_ms, pose).is_some();
        if let Some(fit) = self.estimator.fit() {
            if self.fit.is_none() {
                // Anchor the angle state: the reference is the first pose kept, and every pose
                // in the history is unwrapped in order up to this one.
                self.fit = Some(fit);
                self.reference = self.estimator.poses().first().map(|&(_, p)| p).unwrap_or(pose);
                let mut prev = 0.0f32;
                let mut angle = 0.0f32;
                for &(ts, p) in self.estimator.poses() {
                    let mut a = fit.axis.signed_angle(&p, &self.reference);
                    while a - prev > std::f32::consts::PI {
                        a -= std::f32::consts::TAU;
                    }
                    while a - prev < -std::f32::consts::PI {
                        a += std::f32::consts::TAU;
                    }
                    prev = a;
                    angle = a;
                    self.recent.push_back((ts, a));
                }
                self.angle = angle;
                self.last_ts_ms = ts_ms;
                self.phase = AxisPhase::AxisKnown;
                while self.recent.len() > 2 && ts_ms - self.recent.front().unwrap().0 > 3000 {
                    self.recent.pop_front();
                }
                if let (Some(&(_, a0)), Some(&(t0, _))) = (self.recent.front(), self.recent.back()) {
                    let dt = (ts_ms - t0) as f32 / 1000.0;
                    if dt > 0.2 {
                        self.rate_rad_s = (angle - a0) / dt;
                    }
                }
                return true;
            }
            // Continue the angle state from the accepted pose.
            let mut a = fit.axis.signed_angle(&pose, &self.reference);
            while a - self.angle > std::f32::consts::PI {
                a -= std::f32::consts::TAU;
            }
            while a - self.angle < -std::f32::consts::PI {
                a += std::f32::consts::TAU;
            }
            let dt = ts_ms.saturating_sub(self.last_ts_ms) as f32 / 1000.0;
            if dt > 0.0 {
                let inst = (a - self.angle) / dt;
                // Smooth the rate; a single noisy step must not swing the prediction.
                self.rate_rad_s = if self.rate_rad_s == 0.0 { inst } else { 0.6 * self.rate_rad_s + 0.4 * inst };
            }
            self.angle = a;
            self.last_ts_ms = ts_ms;
            self.recent.push_back((ts_ms, a));
            while self.recent.len() > 2 && ts_ms - self.recent.front().unwrap().0 > 3000 {
                self.recent.pop_front();
            }
            if let (Some(&(t0, a0)), Some(&(t1, a1))) = (self.recent.front(), self.recent.back()) {
                if t1 > t0 + 200 {
                    self.rate_rad_s = (a1 - a0) / ((t1 - t0) as f32 / 1000.0);
                }
            }
        }
        accepted_now
    }

    /// Feeds one frame the tracker refused as off the fitted axis. After [`MAX_AXIS_REFUSALS`]
    /// consecutive refusals the fit is dropped and collection restarts from the next accepted
    /// pose — but only while the volume is not derived yet (phase `AxisKnown`): a fit that
    /// refuses the motion it was fitted from is wrong, and keeping it would refuse the whole
    /// pass. Once cropping has started the fit is never dropped — the crop is in force and
    /// off-axis frames are lost, never fused at a wrong pose. Returns true when the fit was
    /// dropped on this call.
    pub fn observe_axis_refusal(&mut self) -> bool {
        if self.fit.is_none() {
            return false;
        }
        self.axis_refusals += 1;
        if self.axis_refusals < MAX_AXIS_REFUSALS || self.phase != AxisPhase::AxisKnown {
            return false;
        }
        log::info!(
            "turntable axis: fit dropped after {} consecutive off-axis refusals; collecting again",
            self.axis_refusals
        );
        self.fit = None;
        self.estimator = AxisEstimator::new();
        self.phase = AxisPhase::Collecting;
        self.axis_refusals = 0;
        self.recent.clear();
        self.rate_rad_s = 0.0;
        true
    }

    /// The one-angle model for the frame at `ts_ms`: the predicted pose (the reference rotated
    /// about the axis by the predicted angle) and the enforcement tolerances.
    pub fn model_for(&self, ts_ms: u64) -> Option<TurnAxisModel> {
        let fit = self.fit?;
        let dt = ts_ms.saturating_sub(self.last_ts_ms) as f32 / 1000.0;
        let predicted_angle = self.angle + self.rate_rad_s * dt;
        let predicted = compose(&fit.axis.rotation_about(predicted_angle), &self.reference);
        let rate_deg_s = self.rate_rad_s.to_degrees().abs();
        Some(TurnAxisModel {
            axis: fit.axis,
            reference: self.reference,
            predicted,
            // A recovery may sit this far from the predicted angle (the turn limit's slack
            // around the prediction), capped below a half turn so a symmetric view is refused.
            max_recovery_step_deg: (rate_deg_s * dt + 15.0).min(170.0),
            max_off_axis_deg: OFF_AXIS_DEG,
            max_off_axis_mm: OFF_AXIS_MM,
        })
    }

    /// The crop in force for this frame's geometry, if any: the derived volume once cropping,
    /// else the generous provisional cylinder about the known axis.
    pub fn crop_volume(&self) -> Option<AxisVolume> {
        match self.phase {
            AxisPhase::Collecting => None,
            AxisPhase::AxisKnown => {
                let fit = self.fit?;
                Some(AxisVolume {
                    axis: fit.axis,
                    radius_mm: PROVISIONAL_RADIUS_MM,
                    bottom_mm: -PROVISIONAL_BELOW_MM,
                    top_mm: PROVISIONAL_ABOVE_MM,
                })
            }
            AxisPhase::Cropping => self.volume,
        }
    }

    /// Whether this frame fuses nothing (the safe start): before the volume is derived.
    pub fn defers_fusion(&self) -> bool {
        self.phase != AxisPhase::Cropping
    }

    /// Chooses the near-layer split once from a frame's FULL cloud (kept for the keyframes),
    /// whether or not the depth source split its own registration view: the volume derivation
    /// needs the same separation ([`derive_volume`]).
    pub fn observe_near_limit(&mut self, full: &PointCloud) {
        if !self.near_split_tried && full.len() >= 1000 {
            self.near_split_tried = true;
            self.near_limit_mm = crate::turntable::registration_limit(full);
        }
        // Count deferred frames without any split: with no depth gap behind the near layer
        // (a wall right behind the platter) the safe start cannot separate the turning
        // assembly from the scenery, and [`should_abandon`](Self::should_abandon) eventually
        // gives up on the mode instead of fusing nothing forever (review finding H2).
        if self.near_limit_mm.is_none() && self.phase == AxisPhase::Collecting && full.len() >= 1000 {
            self.collecting_frames += 1;
        }
    }

    /// No split has engaged after [`ABANDON_FRAMES`] deferred frames: the mode cannot start
    /// here (a wall right behind the platter leaves no depth gap), and the pass should
    /// continue without it rather than fuse nothing forever, silently (review finding H2).
    pub fn should_abandon(&self) -> bool {
        self.phase == AxisPhase::Collecting && self.near_limit_mm.is_none() && self.collecting_frames >= ABANDON_FRAMES
    }

    /// The safe start's registration view for a depth source that did not split its own
    /// (everything but Hybrid HD, whose filter already does): while the volume is not derived,
    /// registration looks only at the near layer, chosen once on the first usable view, so the
    /// static scenery behind it can neither anchor the tracker at a "no motion" pose nor enter
    /// the registration model at the object pose. The frame's full cloud is kept by the caller
    /// for the keyframes; the split only biases registration, exactly like the Hybrid split.
    pub fn split_near_layer(&mut self, geometry: &mut FrameGeometry) {
        let Some(limit) = self.near_limit_mm else { return };
        let points: Vec<_> = geometry.cloud.points.iter().filter(|p| p.position[1] < limit).copied().collect();
        if points.len() == geometry.cloud.len() {
            return;
        }
        geometry.cloud = PointCloud::from_points(points);
        if let Some(d) = &mut geometry.depth {
            for pixel in &mut d.data {
                if *pixel as f32 * d.scale_mm >= limit {
                    *pixel = 0;
                }
            }
            geometry.depth_cropped = true;
        }
    }

    /// Tries to advance to cropping: derives the volume from the stored keyframes once they
    /// span enough turn. Retried as the turn grows (every 10 deg), not every frame. Returns
    /// the volume only on the call that derived it (the caller rebuilds the model then), not
    /// on every later call.
    pub fn try_derive_volume(&mut self, keyframes: &[Keyframe]) -> Option<AxisVolume> {
        if self.phase != AxisPhase::AxisKnown {
            return None;
        }
        if self.angle - self.last_derive_angle < 10.0f32.to_radians() {
            return None;
        }
        self.last_derive_angle = self.angle;
        let fit = self.fit?;
        let volume = derive_volume(&fit.axis, &self.reference, keyframes, self.near_limit_mm)?;
        self.volume = Some(volume);
        self.crop_start_angle = self.angle;
        self.phase = AxisPhase::Cropping;
        Some(volume)
    }

    /// Whether a loop closure is due (non-mutating check; [`closure_due`](Self::closure_due)
    /// marks the attempt).
    pub fn closure_pending(&self) -> bool {
        if self.phase != AxisPhase::Cropping {
            return false;
        }
        let next = (self.closures + 1) as f32 * std::f32::consts::TAU + CLOSURE_MARGIN_DEG.to_radians();
        self.angle >= next && self.angle - self.last_closure_angle >= 5.0f32.to_radians()
    }

    /// Whether a loop closure is due: a full revolution (plus margin) past the last one, and
    /// at least 5 deg of turn since the last attempt (a refused closure is retried as the turn
    /// grows, not every frame). Marks the attempt.
    pub fn closure_due(&mut self) -> bool {
        if !self.closure_pending() {
            return false;
        }
        self.last_closure_angle = self.angle;
        true
    }

    /// Re-syncs the angle state after a closure corrected the poses by `correction` (rad).
    pub fn applied_closure(&mut self, correction: f32) {
        self.closures += 1;
        self.angle -= correction;
        for (_, a) in self.recent.iter_mut() {
            *a -= correction;
        }
    }
}

impl Default for AxisMode {
    fn default() -> Self {
        Self::new()
    }
}

/// Crops a frame's cloud and depth to the axis volume at `pose` (world <- sensor).
pub fn crop_to_axis_volume(geometry: &mut FrameGeometry, volume: &AxisVolume, pose: &Transform) {
    crop_cloud_to_axis_volume(&mut geometry.cloud, volume, pose);
    if let Some(d) = &geometry.depth {
        let masked = mask_depth_to_axis_volume(d, volume, pose);
        geometry.depth = Some(masked);
        geometry.depth_cropped = true;
    }
}

/// Crops a bare cloud to the axis volume at `pose` (world <- sensor).
pub fn crop_cloud_to_axis_volume(cloud: &mut PointCloud, volume: &AxisVolume, pose: &Transform) {
    cloud.points.retain(|p| volume.contains(pose.transform_point3(Vec3::from(p.position))));
}
