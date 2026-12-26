//! Scores a made-up pass against its true poses, by the best-anchor rule of `track_bench --refine`.
#![allow(dead_code)]

use glam::{DQuat, DVec3, Vec3};
use rayon::prelude::*;
use scancraft_refine::math::Pose;
use scancraft_slam::{Keyframe, KeyframeData, Tracker, TrackerConfig};
use scancraft_synth::sdf::Shape;

/// Error at the middle of the part would hide a turn: angle, and distance of the sensor positions.
pub fn off(got: &Pose, want: &Pose) -> (f64, f64) {
    (
        got.then(&want.inverse()).angle_deg(),
        got.t.distance(want.t),
    )
}

pub fn right(anchor: &Pose, frame: &KeyframeData, truth: &Pose) -> bool {
    let (deg, mm) = off(&anchor.then(&Pose::of(&frame.pose)), truth);
    !frame.discarded && deg <= 1.0 && mm <= 5.0
}

pub struct Score {
    pub wrong: f64,
    pub right_points: usize,
    pub worst: (f64, f64),
    /// 95 % of the kept frames' errors, degrees and mm.
    pub p95: (f64, f64),
    /// Kept frames more than 10 degrees or 40 mm off.
    pub far: usize,
    pub surface_p95: f64,
    pub right: Vec<bool>,
}

/// The best-anchor rule of `track_bench --refine`.
/// `shape`: also judge the rebuilt surface (takes longest).
pub fn score(frames: &[KeyframeData], truth: &[Pose], shape: Option<&Shape>) -> Score {
    let kept: Vec<usize> = (0..frames.len())
        .filter(|&i| !frames[i].discarded)
        .collect();
    let points = |a: &Pose| -> usize {
        kept.iter()
            .filter(|&&i| right(a, &frames[i], &truth[i]))
            .map(|&i| frames[i].points.len())
            .sum()
    };
    let tie = |i: usize| truth[i].then(&Pose::of(&frames[i].pose).inverse());
    let mut best = (0, f64::MAX, Pose::IDENTITY);
    for &i in &kept {
        let a = tie(i);
        let mut far: Vec<f64> = kept
            .iter()
            .map(|&j| off(&a.then(&Pose::of(&frames[j].pose)), &truth[j]).1)
            .collect();
        far.sort_by(f64::total_cmp);
        let (n, median) = (points(&a), far[far.len() / 2]);
        if n > best.0 || (n == best.0 && median < best.1) {
            best = (n, median, a);
        }
    }
    let mut anchor = best.2;
    let (mut q, mut t, mut n) = (DQuat::from_xyzw(0.0, 0.0, 0.0, 0.0), DVec3::ZERO, 0.0);
    for &i in kept
        .iter()
        .filter(|&&i| right(&anchor, &frames[i], &truth[i]))
    {
        let b = tie(i);
        q = q + if b.q.dot(anchor.q) < 0.0 { -b.q } else { b.q };
        t += b.t;
        n += 1.0;
    }
    let mean = Pose {
        q: q.normalize(),
        t: t / n,
    };
    if n > 0.0 && points(&mean) >= best.0 {
        anchor = mean;
    }
    let all: usize = kept.iter().map(|&i| frames[i].points.len()).sum();
    let errors: Vec<(f64, f64)> = kept
        .iter()
        .map(|&i| off(&anchor.then(&Pose::of(&frames[i].pose)), &truth[i]))
        .collect();
    let surface = |shape: &Shape| {
        let config = TrackerConfig {
            fusion_voxel_mm: 0.5,
            ..TrackerConfig::default()
        };
        let frames = frames.iter().cloned().map(Keyframe::from_data).collect();
        let cloud = Tracker::from_keyframes(config, frames).fused_points();
        let mut far: Vec<f64> = cloud
            .par_iter()
            .map(|p| {
                shape
                    .sdf(anchor.apply(Vec3::from(p.position).as_dvec3()))
                    .abs()
            })
            .collect();
        far.sort_by(f64::total_cmp);
        far.get(far.len() * 95 / 100).copied()
    };
    let right_points = points(&anchor);
    let at = |q: f64| -> usize { ((errors.len().saturating_sub(1)) as f64 * q).round() as usize };
    let mut degs: Vec<f64> = errors.iter().map(|e| e.0).collect();
    let mut mms: Vec<f64> = errors.iter().map(|e| e.1).collect();
    degs.sort_by(f64::total_cmp);
    mms.sort_by(f64::total_cmp);
    let p95 = (
        degs.get(at(0.95)).copied().unwrap_or(0.0),
        mms.get(at(0.95)).copied().unwrap_or(0.0),
    );
    let far = errors
        .iter()
        .filter(|e| e.0 > 10.0 || e.1 > 40.0)
        .count();
    Score {
        wrong: 1.0 - right_points as f64 / all.max(1) as f64,
        right_points,
        worst: errors
            .iter()
            .fold((0.0, 0.0), |m, e| (m.0.max(e.0), m.1.max(e.1))),
        p95,
        far,
        surface_p95: shape.and_then(surface).unwrap_or(f64::NAN),
        right: (0..frames.len())
            .map(|i| right(&anchor, &frames[i], &truth[i]))
            .collect(),
    }
}
