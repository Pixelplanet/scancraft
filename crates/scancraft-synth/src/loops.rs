//! Boundary loops of a mesh sorted by what they are, against a scene's truth: pinholes in a
//! measured surface (on an edge or rim, or on a face) against true openings and unmeasured areas.
//!
//! A loop is a **pinhole** when the true surface crosses its middle (a line through its centroid
//! along the loop's normal meets the part within the loop's radius, at least 1 mm: marching cubes
//! leaves the rim of a pinhole up to a cell off the surface) and that place was measured (merged
//! points within 0.7 mm). Pinholes are on an **edge** when the true normals within 1 mm of the
//! crossing differ by more than 25° (convex and concave edges, rims, relief flanks), else on a
//! **face**. A loop whose middle the true surface does not cross is an **opening** (a hole
//! through the part, an open rim, the outline of a one-sided scan); one whose crossing was not
//! measured is **unmeasured**. Used by `examples/synth_loops.rs`.

use std::collections::HashMap;

use glam::{DVec3, Vec3};
use scancraft_core::Mesh;
use serde::{Deserialize, Serialize};

use crate::sdf::project_to_surface;
use crate::write::Truth;

/// Loops of `mesh` by kind: (edge, face, opening, unmeasured) counts and the summed perimeter of
/// the pinholes (edge and face loops), mm. `measured`: the merged points.
pub fn loop_kinds(truth: &Truth, mesh: &Mesh, measured: &[Vec3]) -> ([usize; 4], f32) {
    let near = PointHash::new(measured, 0.7);
    let mut counts = [0usize; 4];
    let mut pin_mm = 0.0;
    for l in boundary_loops(mesh) {
        let (kind, _, _) = classify(truth, &near, &l);
        let k = ["edge", "face", "opening", "unmeasured"].iter().position(|k| *k == kind).unwrap_or(3);
        counts[k] += 1;
        if k < 2 {
            pin_mm += (0..l.len()).map(|i| l[i].distance(l[(i + 1) % l.len()])).sum::<f32>();
        }
    }
    (counts, pin_mm)
}

/// One boundary loop as `eval.json` lists it.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct LoopInfo {
    /// As [`classify`] calls it, or "far" (see [`open_holes`]).
    pub kind: String,
    /// Length of the loop's vector area.
    pub area_mm2: f64,
    pub centre: [f64; 3],
}

/// Length of the vector area of a loop.
pub fn loop_area(l: &[Vec3]) -> f64 {
    let c = centroid(l).as_dvec3();
    let sum: DVec3 = (0..l.len()).map(|i| (l[i].as_dvec3() - c).cross(l[(i + 1) % l.len()].as_dvec3() - c)).sum();
    0.5 * sum.length()
}

/// The holes a mesh leaves in measured surface: the summed area of the loops [`classify`] calls
/// "edge" or "face", and every loop, the largest first. `classify` looks for the true surface as
/// far as the loop's own radius along its normal, so an open rim can meet something measured deep
/// behind it (the shell's rib): a loop whose crossing is further from its middle than half its
/// radius (at least 1 mm) is "far" and not counted.
pub fn open_holes(truth: &Truth, mesh: &Mesh, measured: &[Vec3]) -> (f64, Vec<LoopInfo>) {
    let near = PointHash::new(measured, 0.7);
    let mut open = 0.0;
    let mut out: Vec<LoopInfo> = boundary_loops(mesh)
        .iter()
        .map(|l| {
            let c = centroid(l);
            let radius = l.iter().map(|p| p.distance(c)).fold(0.0f32, f32::max);
            let (mut kind, at, _) = classify(truth, &near, l);
            let area = loop_area(l);
            if matches!(kind, "edge" | "face") {
                if at.distance(c) > (0.5 * radius).max(1.0) {
                    kind = "far";
                } else {
                    open += area;
                }
            }
            let r = |x: f64| (x * 100.0).round() / 100.0;
            LoopInfo { kind: kind.into(), area_mm2: r(area), centre: c.as_dvec3().to_array().map(r) }
        })
        .collect();
    out.sort_by(|a, b| b.area_mm2.total_cmp(&a.area_mm2).then_with(|| a.centre[0].total_cmp(&b.centre[0])).then_with(|| a.centre[1].total_cmp(&b.centre[1])));
    (open, out)
}

/// Points hashed by cell for "any point within `r`".
pub struct PointHash {
    r: f32,
    cells: HashMap<(i32, i32, i32), Vec<Vec3>>,
}

impl PointHash {
    pub fn new(points: &[Vec3], r: f32) -> Self {
        let mut cells: HashMap<(i32, i32, i32), Vec<Vec3>> = HashMap::new();
        for p in points {
            let k = (*p / r).floor().as_ivec3();
            cells.entry((k.x, k.y, k.z)).or_default().push(*p);
        }
        PointHash { r, cells }
    }

    pub fn count_within(&self, x: Vec3) -> usize {
        let k = (x / self.r).floor().as_ivec3();
        let mut n = 0;
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    if let Some(v) = self.cells.get(&(k.x + dx, k.y + dy, k.z + dz)) {
                        n += v.iter().filter(|p| p.distance_squared(x) < self.r * self.r).count();
                    }
                }
            }
        }
        n
    }
}

/// Boundary loops as vertex positions (edges used by one triangle, chained head to tail; a
/// vertex where two loops touch is followed along the first free edge).
pub fn boundary_loops(mesh: &Mesh) -> Vec<Vec<Vec3>> {
    let mut count: HashMap<(u32, u32), u32> = HashMap::new();
    for t in &mesh.triangles {
        let i = t.indices;
        for k in 0..3 {
            let (a, b) = (i[k], i[(k + 1) % 3]);
            *count.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let mut next: HashMap<u32, Vec<u32>> = HashMap::new();
    for t in &mesh.triangles {
        let i = t.indices;
        for k in 0..3 {
            let (a, b) = (i[k], i[(k + 1) % 3]);
            if count[&(a.min(b), a.max(b))] == 1 {
                next.entry(a).or_default().push(b);
            }
        }
    }
    let pos = |i: u32| Vec3::from(mesh.vertices[i as usize].position);
    let mut loops = Vec::new();
    // In vertex order: loops that touch split at the same place in every run.
    let mut starts: Vec<u32> = next.keys().copied().collect();
    starts.sort_unstable();
    for s in starts {
        while next.get(&s).is_some_and(|v| !v.is_empty()) {
            let mut l = vec![pos(s)];
            let mut a = s;
            loop {
                let Some(b) = next.get_mut(&a).and_then(|v| v.pop()) else { break };
                if b == s {
                    break;
                }
                l.push(pos(b));
                a = b;
                if l.len() > 1_000_000 {
                    break;
                }
            }
            loops.push(l);
        }
    }
    loops
}

pub fn centroid(l: &[Vec3]) -> Vec3 {
    l.iter().copied().sum::<Vec3>() / l.len() as f32
}

/// (kind, where the true surface crosses the loop's middle, spread of the true normals there).
/// The kind is "edge", "face", "opening" or "unmeasured" (see the module docs); `near` holds
/// the measured points.
pub fn classify(truth: &Truth, near: &PointHash, l: &[Vec3]) -> (&'static str, Vec3, f32) {
    let c = centroid(l);
    let radius = l.iter().map(|p| p.distance(c)).fold(0.0f32, f32::max).max(0.35);
    let mut area = Vec3::ZERO;
    for i in 0..l.len() {
        area += (l[i] - c).cross(l[(i + 1) % l.len()] - c);
    }
    let sdf = |p: DVec3| truth.part.sdf(p);
    let cd = c.as_dvec3();
    let dir = if area.length() > 1e-6 { area.normalize().as_dvec3() } else { truth.part.normal(project_to_surface(sdf, cd)) };
    let r = radius.max(1.0) as f64;
    let roots = crate::eval::truth_roots(truth, cd, dir, -r, r);
    let Some(t) = roots.iter().copied().min_by(|a, b| a.abs().total_cmp(&b.abs())) else { return ("opening", c, 0.0) };
    let q = cd + dir * t;
    if near.count_within(q.as_vec3()) < 3 {
        return ("unmeasured", q.as_vec3(), 0.0);
    }
    // Normal spread of the true surface within 1 mm of q.
    let nq = truth.part.normal(q);
    let (u, v) = nq.any_orthonormal_pair();
    let mut spread = 0.0f64;
    for k in 0..12 {
        let a = k as f64 / 12.0 * std::f64::consts::TAU;
        for rr in [0.5, 1.0] {
            let p = project_to_surface(sdf, q + (u * a.cos() + v * a.sin()) * rr);
            if p.distance(q) < 1.5 {
                spread = spread.max(truth.part.normal(p).dot(nq).clamp(-1.0, 1.0).acos().to_degrees());
            }
        }
    }
    (if spread > 25.0 { "edge" } else { "face" }, q.as_vec3(), spread as f32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::run::{run_scene_dir, RunOptions};

    /// Reconstruct (the app's defaults, label isolation) on a catalogue scene: its pinholes.
    fn pinholes(name: &str) -> ([usize; 4], f32) {
        let scene = crate::scenes::build(name, &Default::default()).expect("catalogue scene");
        let dir = std::env::temp_dir().join(format!("scancraft-synth-loops-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        crate::write::generate(&scene, &dir, &Default::default()).expect("generate");
        let options = RunOptions { align_check: false, solid: false, truth_isolation: true, ..Default::default() };
        let (res, truth, out) = run_scene_dir(&dir.join(name), &options).expect("run");
        let _ = std::fs::remove_dir_all(&dir);
        assert!(res.error.is_none(), "{name}: {:?}", res.error);
        let out = out.expect("outputs");
        let measured: Vec<Vec3> = out.merged.points.iter().map(|p| Vec3::from(p.position)).collect();
        let kinds = loop_kinds(&truth, &out.reconstruct, &measured);
        eprintln!("{name}: loops edge / face / opening / unmeasured {:?}, pinhole perimeter {:.0} mm", kinds.0, kinds.1);
        kinds
    }

    #[test]
    fn reconstruct_leaves_no_pinholes_along_convex_edges() {
        // The holes and slots change (sharp 60° field normals) left the face beside a sparsely
        // scanned side face continued past the edge, with an open end: pinholes along the plate's
        // rim, the box's edges and the relief's flanks. Edge + face pinholes on main of
        // 2026-11-29 / now: box_edges 6 / 4, flat_markers 12 / 2, relief_fine 10 / 2,
        // cup_rim_partial 64 / 51 (the limits are about 10 % above "now"; cbdf027, before the
        // sharp normals: 9, 4, 6 and 24, the cup's rim also open in five stretches of 40-69 mm).
        let mut failed = Vec::new();
        for (name, limit) in [("box_edges", 5), ("flat_markers", 3), ("relief_fine", 3), ("cup_rim_partial", 56)] {
            let (k, _) = pinholes(name);
            if k[0] + k[1] > limit {
                failed.push(format!("{name}: {} edge and {} face pinholes (at most {limit})", k[0], k[1]));
            }
        }
        assert!(failed.is_empty(), "{failed:?}");
    }
}
