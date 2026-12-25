//! Placing a detail scan on a rough scan, at an area the user marked on it.
//!
//! [`crate::global::align_robust`] is made for passes of similar density and accuracy: it counts
//! close point pairs, so a patch with a point every 0.5 mm finds few partners on a rough scan
//! with one every 4 mm, and it prefers a placement where many points happen to be close over the
//! right one. Here more is known: the whole patch lies on the rough surface, near the marked
//! place. So the patch is tried there in every direction, each try settles by point-to-plane ICP
//! (distances to the rough *surface*, so its density does not matter), and the try that puts most
//! of the patch onto the surface wins. The patch is only moved and turned, never scaled.

use glam::{Quat, Vec3};
use rayon::prelude::*;
use scancraft_core::Transform;

use crate::cloud::{centroid, downsample, downsample_to, Index};
use crate::quality::{evaluate, QualityConfig};
use crate::refine::solve;
use crate::{compose, probe, rigid, Agreement, AlignError, Alignment, Oriented, PassCloud};

/// A place on the rough scan (target frame).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DetailArea {
    pub centre: Vec3,
    pub radius_mm: f32,
}

#[derive(Debug, Clone)]
pub struct DetailPlacement {
    pub best: Alignment,
    /// Placements at other poses that fit almost as well, best first: the area has too little
    /// shape to tell them apart. Empty when the best one is clear.
    pub rivals: Vec<Alignment>,
}

/// Grid of the final fit.
const SAMPLE_MM: f32 = 3.0;
/// Points of the patch used for the many first tries, and for the final fits.
const TRY_POINTS: usize = 250;
const FIT_POINTS: usize = 3000;
/// Turns about the area's normal, and how far the patch may lie off the marked centre (in area
/// radii), that are tried.
const TURNS: usize = 24;
const OFFSET: f32 = 0.4;
/// First tries that get the final fit.
const FINALISTS: usize = 16;
/// Distance at which a point no longer counts as lying on the rough surface.
const ON_SURFACE_MM: f32 = 3.0;
/// Two placements further apart than this (degrees, mm) are different ones...
const SAME_PLACE: (f32, f32) = (4.0, 5.0);
/// ...and one that reaches this share of the best one's score is a rival.
const RIVAL: f32 = 0.95;
/// Rivals reported at most.
const MAX_RIVALS: usize = 7;
/// Less than this share of the patch on the rough surface is no placement.
const MIN_SCORE: f32 = 0.5;

struct Target {
    points: Vec<Oriented>,
    index: Index,
}

impl Target {
    /// The rough surface at `p`: offset along its normal and that normal, when it is within
    /// `gate` and faces the same way as `n`.
    fn at(&self, p: Vec3, n: Vec3, gate: f32) -> Option<(f32, Vec3)> {
        let (d, i) = self.index.nearest(p)?;
        let (q, m) = self.points[i];
        (d <= gate * gate && m.dot(n) > 0.6).then(|| (m.dot(p - q), m))
    }

    /// Share of `points` on the surface when moved by `t`, each counted by how close it is.
    fn score(&self, points: &[Oriented], t: &Transform) -> f32 {
        let sum: f32 = points
            .iter()
            .filter_map(|(p, n)| self.at(t.transform_point3(*p), t.rotation * *n, 2.0 * ON_SURFACE_MM))
            .map(|(r, _)| (1.0 - (r / ON_SURFACE_MM).powi(2)).max(0.0))
            .sum();
        sum / points.len().max(1) as f32
    }

    /// Point-to-plane ICP from `t`, one round of `steps` per gate; offsets beyond a third of the
    /// gate count less (Huber).
    fn settle(&self, points: &[Oriented], mut t: Transform, gates: &[f32], steps: usize) -> Transform {
        for &gate in gates {
            for _ in 0..steps {
                let c = t.transform_point3(centroid(points));
                let (mut a, mut b, mut used) = (vec![0.0f64; 36], vec![0.0f64; 6], 0);
                for (p, n) in points {
                    let moved = t.transform_point3(*p);
                    let Some((r, m)) = self.at(moved, t.rotation * *n, gate) else { continue };
                    let w = (gate / 3.0 / r.abs().max(1e-6)).min(1.0) as f64;
                    let k = (moved - c).cross(m);
                    let j = [k.x, k.y, k.z, m.x, m.y, m.z].map(f64::from);
                    for row in 0..6 {
                        for col in 0..6 {
                            a[row * 6 + col] += w * j[row] * j[col];
                        }
                        b[row] -= w * j[row] * r as f64;
                    }
                    used += 1;
                }
                if used < 12 {
                    return t;
                }
                // Directions the surface does not hold (sliding along a flat face) stay put.
                for k in 0..6 {
                    a[k * 7] += 1e-3 * used as f64 * if k < 3 { 100.0 } else { 1.0 };
                }
                let Some(x) = solve(a, b, 6) else { return t };
                let turn = Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32);
                let shift = Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32);
                let q = Quat::from_scaled_axis(turn.clamp_length_max(0.3));
                t = compose(&rigid(q, c + shift.clamp_length_max(gate) - q * c), &t);
                if turn.length() < 1e-4 && shift.length() < 0.01 {
                    break;
                }
            }
        }
        t
    }
}

fn mean_normal(points: &[Oriented]) -> Vec3 {
    points.iter().map(|p| p.1).sum::<Vec3>().normalize_or(Vec3::Z)
}

/// Finds where the detail scan `patch` lies on the scan `rough`, near `area`.
pub fn place_detail(patch: &PassCloud, rough: &PassCloud, area: &DetailArea) -> Result<DetailPlacement, AlignError> {
    let near = |factor: f32, margin: f32| -> Vec<Oriented> {
        let reach = area.radius_mm * factor + margin;
        rough.points.iter().copied().filter(|(p, _)| p.distance_squared(area.centre) <= reach * reach).collect()
    };
    let (tries, _) = downsample_to(&patch.points, SAMPLE_MM, TRY_POINTS);
    let (fits, _) = downsample_to(&patch.points, SAMPLE_MM, FIT_POINTS);
    if fits.len() < 50 {
        return Err(AlignError::TooFewPoints("detail scan"));
    }
    // Room for a patch that lies off the centre and reaches beyond the area.
    let size = fits.iter().map(|(p, _)| p.distance(centroid(&fits))).fold(0.0, f32::max);
    let points = near(1.0 + OFFSET, size + 20.0);
    let inside = near(1.0, 0.0);
    if points.len() < 50 || inside.len() < 20 {
        return Err(AlignError::TooFewPoints("rough scan at this area"));
    }
    let target = Target { index: Index::new(points.iter().map(|p| p.0).collect()), points };

    // The patch's mean direction on the area's, at every turn and a few offsets.
    let (from, to) = (centroid(&tries), centroid(&inside));
    let normal = mean_normal(&inside);
    let upright = Quat::from_rotation_arc(mean_normal(&tries), normal);
    let (u, v) = normal.any_orthonormal_pair();
    let mut starts = Vec::new();
    for turn in 0..TURNS {
        let q = Quat::from_axis_angle(normal, std::f32::consts::TAU * turn as f32 / TURNS as f32) * upright;
        for (x, y) in [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
            let at = to + (u * x as f32 + v * y as f32) * OFFSET * area.radius_mm;
            starts.push(rigid(q, at - q * from));
        }
    }
    let ranked = |list: Vec<Transform>, points: &[Oriented], gates: &[f32], steps: usize| -> Vec<(f32, Transform)> {
        let mut out: Vec<(f32, Transform)> = list
            .into_par_iter()
            .map(|t| {
                let t = target.settle(points, t, gates, steps);
                (target.score(points, &t), t)
            })
            .collect();
        out.sort_by(|a, b| b.0.total_cmp(&a.0));
        out
    };
    let probes = probe(&fits, 200);
    let differ = |a: &Transform, b: &Transform| !Agreement::between(a, b, &probes).within(SAME_PLACE.0, SAME_PLACE.1);
    let mut finalists: Vec<Transform> = Vec::new();
    for (_, t) in ranked(starts, &tries, &[25.0, 10.0], 12) {
        if finalists.len() < FINALISTS && finalists.iter().all(|f| differ(f, &t)) {
            finalists.push(t);
        }
    }
    let done = ranked(finalists, &fits, &[10.0, 6.0], 20);
    let (score, best) = done[0];
    if score < MIN_SCORE {
        return Err(AlignError::NotFound);
    }
    let mut rivals: Vec<Transform> = Vec::new();
    for (s, t) in &done {
        if rivals.len() < MAX_RIVALS && *s >= RIVAL * score && differ(t, &best) && rivals.iter().all(|r| differ(r, t)) {
            rivals.push(*t);
        }
    }

    // The rough scan has a point every few millimetres: the gate must reach the nearest one.
    let config = QualityConfig { gate_mm: 2.0 * ON_SURFACE_MM, ..QualityConfig::for_sample(SAMPLE_MM) };
    let patch = PassCloud { points: downsample(&patch.points, SAMPLE_MM), ..Default::default() };
    let rough = PassCloud { points: target.points, ..Default::default() };
    let judged = |t: Transform| Alignment { transform: t, quality: evaluate(&patch, &rough, &t, config) };
    Ok(DetailPlacement { best: judged(best), rivals: rivals.into_iter().map(judged).collect() })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cloud::Rng;

    /// A table with an L-shaped block on it, seen from above: a point every `pitch` mm with
    /// `noise` mm of noise along the normal.
    fn scene(pitch: f32, noise: f32, seed: u64) -> Vec<Oriented> {
        let mut rng = Rng::new(seed);
        let inside = |x: f32, y: f32| (0.0..80.0).contains(&x) && (0.0..30.0).contains(&y) || (0.0..30.0).contains(&x) && (0.0..60.0).contains(&y);
        let mut out = Vec::new();
        let mut add = |p: Vec3, n: Vec3| out.push((p + n * noise * rng.normal(), n));
        let n = (300.0 / pitch) as i32;
        for i in 0..n {
            for k in 0..n {
                let (x, y) = (i as f32 * pitch - 150.0, k as f32 * pitch - 150.0);
                add(Vec3::new(x, y, if inside(x, y) { 40.0 } else { 0.0 }), Vec3::Z);
            }
        }
        // Side walls: (start, along, length, outward).
        let walls = [
            (Vec3::ZERO, Vec3::X, 80.0, Vec3::NEG_Y),
            (Vec3::ZERO, Vec3::Y, 60.0, Vec3::NEG_X),
            (Vec3::X * 80.0, Vec3::Y, 30.0, Vec3::X),
            (Vec3::new(30.0, 30.0, 0.0), Vec3::X, 50.0, Vec3::Y),
            (Vec3::new(30.0, 30.0, 0.0), Vec3::Y, 30.0, Vec3::X),
            (Vec3::Y * 60.0, Vec3::X, 30.0, Vec3::Y),
        ];
        for (from, along, length, outward) in walls {
            for i in 0..(length / pitch) as i32 {
                for k in 0..(40.0 / pitch) as i32 {
                    add(from + along * i as f32 * pitch + Vec3::Z * k as f32 * pitch, outward);
                }
            }
        }
        out
    }

    /// The scene within `radius` of `centre`, finely scanned, in a frame of its own; and the
    /// transform that puts it back.
    fn patch(centre: Vec3, radius: f32) -> (PassCloud, Transform) {
        let truth = rigid(Quat::from_euler(glam::EulerRot::XYZ, 2.0, -0.7, 1.1), Vec3::new(310.0, -40.0, 95.0));
        let back = truth.inverse();
        let points = scene(0.8, 0.03, 3).into_iter().filter(|(p, _)| p.distance(centre) < radius).map(|(p, n)| (back.transform_point3(p), back.rotation * n)).collect();
        (PassCloud { points, ..Default::default() }, truth)
    }

    #[test]
    fn a_detail_scan_finds_its_place_on_a_rough_scan_near_the_mark() {
        let rough = PassCloud { points: scene(4.0, 1.0, 1), ..Default::default() };
        let (detail, truth) = patch(Vec3::new(30.0, 30.0, 20.0), 45.0);
        // Marked where the detail scan was made, and 20 mm beside it.
        for centre in [Vec3::new(30.0, 30.0, 40.0), Vec3::new(45.0, 42.0, 0.0)] {
            let area = DetailArea { centre, radius_mm: 45.0 };
            let found = place_detail(&detail, &rough, &area).unwrap();
            let off = Agreement::between(&found.best.transform, &truth, &probe(&detail.points, 200));
            assert!(off.within(1.0, 1.0), "{off:?} from the truth, mark at {centre}");
            assert!(found.rivals.is_empty(), "{} rivals", found.rivals.len());
            assert!(found.best.quality.overlap > 0.9, "{:?}", found.best.quality);
        }
    }

    #[test]
    fn a_flat_area_is_reported_as_ambiguous() {
        let rough = PassCloud { points: scene(4.0, 1.0, 1), ..Default::default() };
        let centre = Vec3::new(-80.0, -80.0, 0.0);
        let found = place_detail(&patch(centre, 40.0).0, &rough, &DetailArea { centre, radius_mm: 40.0 }).unwrap();
        assert!(!found.rivals.is_empty());
    }

    #[test]
    fn a_detail_scan_that_is_not_there_is_refused() {
        let rough = PassCloud { points: scene(4.0, 1.0, 1), ..Default::default() };
        let (detail, _) = patch(Vec3::new(30.0, 30.0, 20.0), 45.0);
        let empty = DetailArea { centre: Vec3::new(0.0, 0.0, 900.0), radius_mm: 40.0 };
        assert!(matches!(place_detail(&detail, &rough, &empty), Err(AlignError::TooFewPoints(_))));
        // A ball of 15 mm radius lies nowhere on this scene.
        let ball: Vec<Oriented> = (0..4000)
            .map(|i| {
                let z = 1.0 - 2.0 * (i as f32 + 0.5) / 4000.0;
                let n = Vec3::new((1.0 - z * z).sqrt() * (i as f32 * 2.4).cos(), (1.0 - z * z).sqrt() * (i as f32 * 2.4).sin(), z);
                (n * 15.0, n)
            })
            .collect();
        let area = DetailArea { centre: Vec3::new(30.0, 30.0, 20.0), radius_mm: 40.0 };
        assert!(matches!(place_detail(&PassCloud { points: ball, ..Default::default() }, &rough, &area), Err(AlignError::NotFound)));
    }
}
