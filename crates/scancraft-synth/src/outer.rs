//! How well a mesh reproduces the outer surface of a true part, judged only where the frames
//! measured it: accuracy, completeness, false surface outside and inside the part, open edges and
//! doubled layers.

use std::collections::HashMap;

use glam::DVec3;
use rayon::prelude::*;
use scancraft_core::Mesh;
use serde::{Deserialize, Serialize};

use crate::rng::Rng;
use crate::scan::march;
use crate::score::MeshIndex;
use crate::sdf::{project_to_surface, sdf_normal};
use crate::truth::reference_mesh;

/// Samples of the true surface at most.
pub const MAX_SAMPLES: usize = 200_000;
/// The mesh is looked for this far along the outward normal, both ways, mm.
pub const RANGE_MM: f64 = 1.2;
/// A mesh triangle counts for a sample if the cosine between their normals is at least this.
const FACING: f64 = 0.3;
/// Surface farther than this from the true one is false, mm.
const FALSE_MM: f64 = 0.75;
/// Surface this deep inside the part is false: at most `INSIDE_MM`, less in thin walls, but never
/// less than `INSIDE_MIN_MM` (at a sharp edge the wall has no thickness).
const INSIDE_MM: f64 = 0.4;
const INSIDE_SHARE: f64 = 0.3;
const INSIDE_MIN_MM: f64 = 0.1;
/// Walls are measured, and doubled layers looked for, up to this depth, mm.
const DEEPEST_MM: f64 = 6.0;
/// An open edge counts if all true surface this near was seen, mm.
const EDGE_MM: f64 = 1.5;
/// Crossings nearer to each other than this are one (triangles sharing an edge), mm.
const SAME_MM: f64 = 1e-3;

/// Points on the true surface, evenly spread, with their outward normals.
pub struct Samples {
    pub points: Vec<(DVec3, DVec3)>,
    /// Area they stand for together, mm².
    pub area_mm2: f64,
}

/// `count` area-weighted samples of `sdf`, the same on every call. Points on sharp edges, where the
/// surface has no single normal, are left out.
pub fn samples(sdf: &(impl Fn(DVec3) -> f64 + Sync), bounds: (DVec3, DVec3), cell: f64, count: usize) -> Samples {
    let (mesh, _) = reference_mesh(sdf, [bounds.0.to_array(), bounds.1.to_array()], cell);
    let corner = |i: u32| DVec3::from_array(mesh.vertices[i as usize].position.map(f64::from));
    let mut sum = 0.0;
    let upto: Vec<f64> = mesh
        .triangles
        .iter()
        .map(|t| {
            let [a, b, c] = t.indices.map(corner);
            sum += (b - a).cross(c - a).length() / 2.0;
            sum
        })
        .collect();
    let count = count.min(MAX_SAMPLES);
    let points: Vec<_> = (0..count)
        .into_par_iter()
        .filter_map(|i| {
            let mut rng = Rng::for_parts(&[0x0e7e_5a3b, i as u64]);
            let at = (i as f64 + rng.uniform()) / count as f64 * sum;
            let t = &mesh.triangles[upto.partition_point(|a| *a < at).min(upto.len() - 1)];
            let [a, b, c] = t.indices.map(corner);
            let (mut u, mut v) = (rng.uniform(), rng.uniform());
            if u + v > 1.0 {
                (u, v) = (1.0 - u, 1.0 - v);
            }
            let p = project_to_surface(sdf, a + (b - a) * u + (c - a) * v);
            let n = sdf_normal(sdf, p);
            let step = 0.02;
            let smooth = n != DVec3::ZERO && sdf(p).abs() < 1e-3 && (sdf(p + n * step) - step).abs() < 0.1 * step && (sdf(p - n * step) + step).abs() < 0.1 * step;
            smooth.then_some((p, n))
        })
        .collect();
    Samples { points, area_mm2: sum }
}

/// The true surface of one part and what the frames saw of it.
pub struct OuterTruth {
    samples: Samples,
    seen: Vec<bool>,
    /// Wall behind each sample along its normal, at most [`DEEPEST_MM`].
    thickness: Vec<f64>,
}

impl OuterTruth {
    pub fn new(sdf: &(impl Fn(DVec3) -> f64 + Sync), samples: Samples, seen: Vec<bool>) -> Self {
        assert_eq!(samples.points.len(), seen.len());
        let thickness = samples.points.par_iter().map(|&(p, n)| wall(sdf, p - n * 0.01, -n) + 0.01).collect();
        Self { samples, seen, thickness }
    }

    pub fn seen_area_mm2(&self) -> f64 {
        self.samples.area_mm2 * self.seen.iter().filter(|s| **s).count() as f64 / self.seen.len().max(1) as f64
    }
}

/// Way from `p` inside the part along `dir` until it leaves the part, at most [`DEEPEST_MM`].
fn wall(sdf: &impl Fn(DVec3) -> f64, p: DVec3, dir: DVec3) -> f64 {
    march(&|q| -sdf(q), p, dir, 0.0, DEEPEST_MM).unwrap_or(DEEPEST_MM)
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct OuterScore {
    /// Samples the frames saw, and the area they stand for.
    pub seen: usize,
    pub seen_area_mm2: f64,
    /// Distance of the outermost mesh surface along the outward normal: its median, and
    /// percentiles of its size. [`RANGE_MM`] if the mesh has no surface at all.
    pub bias: f64,
    pub p50: f64,
    pub p95: f64,
    pub p99: f64,
    /// Percent of the seen samples with the mesh within 0.10 / 0.25 / 0.50 mm.
    pub cov010: f64,
    pub cov025: f64,
    pub cov050: f64,
    /// Boundary edges in the middle of seen surface.
    pub open_edge_mm: f64,
    /// All boundary edges, for comparison.
    pub boundary_mm: f64,
    pub area_mm2: f64,
    /// Mesh farther than 0.75 mm from the true surface.
    pub false_area_mm2: f64,
    /// Mesh well inside the part (0.4 mm, less in thin walls).
    pub inside_area_mm2: f64,
    /// Percent of the seen samples with a second surface facing the same way before the far side of
    /// the wall.
    pub extra_layer_pct: f64,
}

/// Scores `mesh` against the part `truth` was sampled from. `scene` is the distance to everything
/// that may be in the mesh: the part, and a table that was scanned with it.
pub fn outer_score(mesh: &Mesh, scene: &(impl Fn(DVec3) -> f64 + Sync), truth: &OuterTruth) -> OuterScore {
    let index = MeshIndex::new(mesh, 1.0);
    let samples = &truth.samples.points;
    let hits: Vec<(Option<f64>, bool)> = samples
        .par_iter()
        .zip(&truth.seen)
        .zip(&truth.thickness)
        .filter(|((_, seen), _)| **seen)
        .map(|((&(p, n), _), &thickness)| {
            // One line from the outer limit down to the far side of the wall.
            let deep = thickness.max(RANGE_MM);
            let (mid, half) = (p + n * (RANGE_MM - deep) / 2.0, (RANGE_MM + deep) / 2.0);
            let shift = (RANGE_MM - deep) / 2.0;
            let same: Vec<f64> = index.crossings_facing(mid, n, half, FACING).iter().rev().map(|t| t + shift).collect();
            let Some(outer) = same.first().copied().filter(|t| *t >= -RANGE_MM) else { return (None, false) };
            let next = same.iter().copied().find(|t| outer - t > SAME_MM && *t > -thickness);
            let extra = next.is_some_and(|next| {
                let opposite = index.crossings_facing(mid, -n, half, FACING);
                !opposite.iter().any(|t| (next..outer).contains(&(shift - t)))
            });
            (Some(outer), extra)
        })
        .collect();
    let seen = hits.len();
    let mut signed: Vec<f64> = hits.iter().filter_map(|h| h.0).collect();
    signed.sort_by(f64::total_cmp);
    let mut size: Vec<f64> = signed.iter().map(|d| d.abs()).collect();
    size.sort_by(f64::total_cmp);
    let at = |v: &[f64], q: f64| if v.is_empty() { RANGE_MM } else { v[((v.len() - 1) as f64 * q).round() as usize] };
    let percent = |n: usize| 100.0 * n as f64 / seen.max(1) as f64;
    let within = |mm: f64| percent(size.partition_point(|d| *d <= mm));

    // Added up in the mesh's order: a parallel sum would differ in the last digits from run to run.
    let areas: Vec<[f64; 3]> = index
        .triangles()
        .par_iter()
        .map(|&[a, b, c]| {
            let normal = (b - a).cross(c - a);
            let area = normal.length() / 2.0;
            let p = (a + b + c) / 3.0;
            let d = scene(p);
            let wrong = d.abs() > FALSE_MM;
            let inside = d < -INSIDE_MM
                || d < -INSIDE_MIN_MM && {
                    let n = sdf_normal(scene, p);
                    let n = if n == DVec3::ZERO { normal.normalize_or(DVec3::Z) } else { n };
                    let thickness = wall(scene, p, n) + wall(scene, p, -n);
                    d < -(INSIDE_SHARE * thickness).clamp(INSIDE_MIN_MM, INSIDE_MM)
                };
            [area, if wrong { area } else { 0.0 }, if inside { area } else { 0.0 }]
        })
        .collect();
    let area = |k: usize| areas.iter().map(|a| a[k]).sum::<f64>();
    let (open_edge_mm, boundary_mm) = open_edges(mesh, truth);

    OuterScore {
        seen,
        seen_area_mm2: truth.seen_area_mm2(),
        bias: at(&signed, 0.5),
        p50: at(&size, 0.5),
        p95: at(&size, 0.95),
        p99: at(&size, 0.99),
        cov010: within(0.10),
        cov025: within(0.25),
        cov050: within(0.50),
        open_edge_mm,
        boundary_mm,
        area_mm2: area(0),
        false_area_mm2: area(1),
        inside_area_mm2: area(2),
        extra_layer_pct: percent(hits.iter().filter(|h| h.1).count()),
    }
}

/// Length of the boundary edges with only seen surface round them, and of all boundary edges. An
/// edge with no true surface near it belongs to false surface, which is counted by its area.
fn open_edges(mesh: &Mesh, truth: &OuterTruth) -> (f64, f64) {
    let mut used: HashMap<(u32, u32), u32> = HashMap::new();
    for t in &mesh.triangles {
        let [a, b, c] = t.indices;
        for (a, b) in [(a, b), (b, c), (c, a)] {
            *used.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let mut open: Vec<(u32, u32)> = used.into_iter().filter(|(_, n)| *n == 1).map(|(e, _)| e).collect();
    open.sort_unstable();
    let key = |p: DVec3| (p / EDGE_MM).floor().as_i64vec3().to_array();
    let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    for (i, (p, _)) in truth.samples.points.iter().enumerate() {
        grid.entry(key(*p)).or_default().push(i as u32);
    }
    let at = |i: u32| DVec3::from_array(mesh.vertices[i as usize].position.map(f64::from));
    let all_seen = |p: DVec3| {
        let [x, y, z] = key(p);
        let near = (0..27).filter_map(|k| grid.get(&[x + k % 3 - 1, y + k / 3 % 3 - 1, z + k / 9 - 1])).flatten();
        let mut any = false;
        for &i in near {
            if truth.samples.points[i as usize].0.distance(p) <= EDGE_MM {
                if !truth.seen[i as usize] {
                    return false;
                }
                any = true;
            }
        }
        any
    };
    let (mut counted, mut total) = (0.0, 0.0);
    for (a, b) in open {
        let (a, b) = (at(a), at(b));
        total += a.distance(b);
        if all_seen((a + b) / 2.0) {
            counted += a.distance(b);
        }
    }
    (counted, total)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sdf::Shape;

    fn boxed(half: [f64; 3]) -> (Shape, (DVec3, DVec3)) {
        let h = DVec3::from_array(half);
        (Shape::Box { center: [0.0; 3], half, round: 0.0 }, (-h, h))
    }

    /// The surface `off` mm outside `part`.
    fn surface(part: &Shape, bounds: (DVec3, DVec3), off: f64) -> Mesh {
        let grow = DVec3::splat(off.max(0.0) + 0.5);
        reference_mesh(&|p| part.sdf(p) - off, [(bounds.0 - grow).to_array(), (bounds.1 + grow).to_array()], 0.3).0
    }

    fn join(mut a: Mesh, b: Mesh) -> Mesh {
        let first = a.vertices.len() as u32;
        a.vertices.extend(b.vertices);
        a.triangles.extend(b.triangles.iter().map(|t| scancraft_core::Triangle::new(t.indices[0] + first, t.indices[1] + first, t.indices[2] + first)));
        a
    }

    /// A flat grid of `n` x `n` quads of `cell` mm at height z facing +z.
    fn sheet(n: u32, cell: f64, z: f64) -> Mesh {
        let mut m = Mesh::new();
        let mid = n as f64 * cell / 2.0;
        for j in 0..=n {
            for i in 0..=n {
                m.add_vertex(scancraft_core::Point3D::new([(i as f64 * cell - mid) as f32, (j as f64 * cell - mid) as f32, z as f32]));
            }
        }
        for j in 0..n {
            for i in 0..n {
                let a = j * (n + 1) + i;
                m.add_triangle(a, a + 1, a + n + 2);
                m.add_triangle(a, a + n + 2, a + n + 1);
            }
        }
        m
    }

    fn run(part: &Shape, bounds: (DVec3, DVec3), mesh: &Mesh, seen: impl Fn(DVec3) -> bool) -> OuterScore {
        let f = |p| part.sdf(p);
        let s = samples(&f, bounds, 0.3, 40_000);
        let seen = s.points.iter().map(|(p, _)| seen(*p)).collect();
        outer_score(mesh, &f, &OuterTruth::new(&f, s, seen))
    }

    #[test]
    fn metric_reads_a_known_offset() {
        let part = Shape::Sphere { center: [0.0; 3], radius: 15.0 };
        let b = DVec3::splat(15.0);
        for off in [0.10, -0.10, 0.0] {
            let s = run(&part, (-b, b), &surface(&part, (-b, b), off), |_| true);
            assert!((s.bias - off).abs() <= 0.005, "{off}: {s:?}");
            assert!((s.p95 - off.abs()).abs() < 0.01);
            assert_eq!((s.cov025, s.false_area_mm2, s.inside_area_mm2, s.extra_layer_pct, s.open_edge_mm), (100.0, 0.0, 0.0, 0.0, 0.0));
            assert!((s.seen_area_mm2 / (4.0 * std::f64::consts::PI * 225.0) - 1.0).abs() < 0.01);
        }
    }

    #[test]
    fn metric_sees_a_false_inner_shell() {
        // 1 mm inside a 20 mm cube: false by depth and by distance.
        let (part, b) = boxed([10.0; 3]);
        let shell = surface(&part, b, -1.0);
        let m = join(surface(&part, b, 0.0), shell);
        let s = run(&part, b, &m, |_| true);
        let area = 6.0 * 18.0 * 18.0;
        assert!((s.inside_area_mm2 / area - 1.0).abs() < 0.05, "{s:?}");
        assert!((s.false_area_mm2 / area - 1.0).abs() < 0.05, "{s:?}");
        assert!(s.bias.abs() < 0.01);
        assert!(s.extra_layer_pct > 75.0, "{s:?}");
    }

    #[test]
    fn metric_sees_a_layer_inside_a_thin_wall() {
        let (part, b) = boxed([20.0, 20.0, 0.5]);
        let clean = surface(&part, b, 0.0);
        let s = run(&part, b, &clean, |_| true);
        assert!(s.extra_layer_pct == 0.0 && s.inside_area_mm2 == 0.0 && s.cov010 > 99.0, "{s:?}");

        // A sheet 0.3 mm below the top, facing up: not deep enough for a fixed 0.4 mm limit, and
        // only samples of the top have it before the far side.
        let m = join(clean, sheet(100, 0.4, 0.2));
        let f = |p| part.sdf(p);
        let all = samples(&f, b, 0.3, 40_000);
        let top = |s: &Samples| s.points.iter().map(|(p, n)| n.z > 0.9 && p.x.abs() < 19.5 && p.y.abs() < 19.5).collect::<Vec<_>>();
        let seen = top(&all);
        let s = outer_score(&m, &f, &OuterTruth::new(&f, all, seen));
        assert!(s.extra_layer_pct >= 95.0, "{s:?}");
        let s = run(&part, b, &join(surface(&part, b, 0.0), sheet(90, 0.4, 0.15)), |_| true);
        assert!((s.inside_area_mm2 / (36.0 * 36.0) - 1.0).abs() < 0.02, "{s:?}");
    }

    #[test]
    fn metric_sees_an_outer_double_layer() {
        let (part, b) = boxed([10.0; 3]);
        let m = join(surface(&part, b, 0.0), surface(&part, b, 0.5));
        let s = run(&part, b, &m, |_| true);
        assert!(s.bias >= 0.45, "{s:?}");
        assert!(s.extra_layer_pct > 90.0 && s.cov025 < 5.0, "{s:?}");
    }

    #[test]
    fn open_edges_count_only_in_the_middle_of_seen_surface() {
        // The top of a plate, with a 4 x 4 mm hole in the mesh and no underside.
        let (part, b) = boxed([20.0, 20.0, 3.0]);
        let mut m = sheet(100, 0.4, 3.0);
        let corner = |m: &Mesh, i: u32| Vec::from(m.vertices[i as usize].position);
        let hole: Vec<bool> = m.triangles.iter().map(|t| t.indices.iter().all(|&i| corner(&m, i)[..2].iter().all(|c| c.abs() < 2.01))).collect();
        let mut k = 0;
        m.triangles.retain(|_| {
            k += 1;
            !hole[k - 1]
        });
        let s = run(&part, b, &m, |p| p.z > 2.9999);
        assert!((s.open_edge_mm - 16.0).abs() < 0.01, "{s:?}");
        assert!((s.boundary_mm - 176.0).abs() < 0.01, "{s:?}");
        assert!((s.cov025 - 99.0).abs() < 0.3 && s.extra_layer_pct == 0.0, "{s:?}");
        // Unseen surface in the middle: the hole is no fault.
        let s = run(&part, b, &m, |p| p.z > 2.9999 && p.x.abs().max(p.y.abs()) > 2.0);
        assert_eq!(s.open_edge_mm, 0.0);
    }

    #[test]
    fn an_empty_mesh_scores_worst() {
        let (part, b) = boxed([10.0; 3]);
        let s = run(&part, b, &Mesh::new(), |_| true);
        assert_eq!((s.p95, s.cov050, s.area_mm2), (RANGE_MM, 0.0, 0.0));
    }

    #[test]
    fn samples_are_even_and_on_the_surface() {
        let (part, b) = boxed([20.0, 10.0, 0.5]);
        let s = samples(&|p| part.sdf(p), b, 0.3, 30_000);
        let top = s.points.iter().filter(|(_, n)| n.z > 0.99).count() as f64 / s.points.len() as f64;
        let exact = 800.0 / (1600.0 + 40.0 + 20.0);
        // The reference mesh cuts the sharp edges off, which costs the top a little.
        assert!((top - exact).abs() < 0.02, "{top} {exact}");
        assert!(s.points.len() > 28_000 && s.points.iter().all(|(p, _)| part.sdf(*p).abs() < 1e-3));
    }
}
