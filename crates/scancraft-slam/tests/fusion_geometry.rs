//! What the dense-depth fusion (`SurfaceFilter::merge_along_normal_mm` on, as the Full-field +
//! Marker passes use it) does to geometry other than a flat face: a sharp edge, a shallow bend, a
//! thin wall, a slot, and a scanner held still. Frames with Full-field-like noise (0.2 mm per
//! pixel, per-frame pose error 0.2 mm along and 0.35 mm across, 12 degrees of normal noise) are
//! fed through the real `SurfaceModel`; every output surfel is compared with the exact surface.
//!
//! Written for the change that made the fusion average along the normal
//! (`docs/reports/2026-12-12-fusion-averaging.md`); the old numbers are in that report.
//!
//! `cargo test --release -p scancraft-slam --test fusion_geometry -- --include-ignored --nocapture`

use scancraft_core::Vec3;
use scancraft_slam::{SurfaceFilter, SurfaceModel, VoxelMap};

struct Rng(u64);
impl Rng {
    fn u(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 / (1u64 << 53) as f64) as f32
    }
    fn n(&mut self) -> f32 {
        let (a, b) = (self.u().max(1e-9), self.u());
        (-2.0 * a.ln()).sqrt() * (std::f32::consts::TAU * b).cos()
    }
}

/// A rectangular piece of a plane: `origin + u * s + v * t`, `s in [0, len_u]`, `t in [0, len_v]`;
/// the unit normal is `u x v` (a face is seen from the side it points to).
#[derive(Clone, Copy)]
struct Face {
    origin: Vec3,
    u: Vec3,
    v: Vec3,
    len_u: f32,
    len_v: f32,
}

impl Face {
    fn normal(&self) -> Vec3 {
        self.u.cross(self.v).normalize()
    }
    /// Distance of `p` from the face (as a bounded rectangle).
    fn distance(&self, p: Vec3) -> f32 {
        let d = p - self.origin;
        let (s, t) = (d.dot(self.u).clamp(0.0, self.len_u), d.dot(self.v).clamp(0.0, self.len_v));
        (p - (self.origin + self.u * s + self.v * t)).length()
    }
}

struct Scene {
    name: &'static str,
    faces: Vec<Face>,
    /// Surfels nearer than this to `edge` count for the edge figure.
    edge_point: Option<Vec3>,
    edge_dir: Vec3,
}

fn flat(origin: Vec3, u: Vec3, v: Vec3, len_u: f32, len_v: f32) -> Face {
    Face { origin, u, v, len_u, len_v }
}

fn scenes() -> Vec<Scene> {
    let (x, y, z) = (Vec3::X, Vec3::Y, Vec3::Z);
    let bend = |deg: f32| {
        // Top face z = 0 for x in [-8, 0]; a second face leaving the edge x = 0 downwards, turned
        // by `deg` from the top plane (90: a sharp edge, 30: a shallow bend).
        let a = deg.to_radians();
        let dir = Vec3::new(a.cos(), 0.0, -a.sin());
        let top = flat(Vec3::new(-8.0, -8.0, 0.0), x, y, 8.0, 16.0);
        // v x u pointing outwards: use (y, dir) ordering so that the normal faces +x / up
        let side = flat(Vec3::new(0.0, -8.0, 0.0), y, dir, 16.0, 8.0);
        (top, side)
    };
    let (t90, s90) = bend(90.0);
    let (t30, s30) = bend(30.0);
    vec![
        Scene { name: "sharp edge 90 deg", faces: vec![t90, s90], edge_point: Some(Vec3::ZERO), edge_dir: y },
        Scene { name: "shallow bend 30 deg", faces: vec![t30, s30], edge_point: Some(Vec3::ZERO), edge_dir: y },
        Scene {
            name: "thin wall 0.8 mm (opposite normals)",
            faces: vec![flat(Vec3::new(-8.0, -8.0, 0.0), x, y, 16.0, 16.0), flat(Vec3::new(-8.0, 8.0, -0.8), x, -y, 16.0, 16.0)],
            edge_point: None,
            edge_dir: y,
        },
        Scene {
            name: "slot floor 1.5 mm below the rim",
            faces: vec![
                flat(Vec3::new(-8.0, -8.0, 0.0), x, y, 6.0, 16.0),
                flat(Vec3::new(2.0, -8.0, 0.0), x, y, 6.0, 16.0),
                flat(Vec3::new(-2.0, -8.0, -1.5), x, y, 4.0, 16.0),
                // the slot walls
                flat(Vec3::new(-2.0, -8.0, -1.5), y, z, 16.0, 1.5),
                flat(Vec3::new(2.0, 8.0, -1.5), -y, z, 16.0, 1.5),
            ],
            edge_point: None,
            edge_dir: y,
        },
    ]
}

struct Outcome {
    surfels: usize,
    stored: usize,
    /// Mean distance of the output surfels from the exact surface, mm.
    mean: f32,
    p95: f32,
    /// Mean distance of the surfels within 1 mm of the edge (when the scene has one).
    near_edge: f32,
    /// Share of the output surfels that lie beyond 0.5 mm from the surface.
    far_share: f32,
    /// Output surfels per face (counted by the nearest face).
    per_face: Vec<usize>,
}

/// The frames of one scene fed through the fusion; `hold_still` repeats the first frame's
/// pose error for every frame (a scanner that does not move).
fn run(scene: &Scene, frames: usize, merge_mm: f32, seed: u64, hold_still: bool) -> (SurfaceModel, Outcome) {
    let mut rng = Rng(0x9E3779B97F4A7C15 ^ (seed + 1) * 7919);
    let mut m = SurfaceModel::new(0.3, SurfaceFilter { merge_along_normal_mm: merge_mm, min_observations: 3, ..SurfaceFilter::default() });
    let tilt = 12.0f32.to_radians();
    let mut still = (Vec3::ZERO, 0.0f32, 0.0f32, 0.0f32);
    for f in 0..frames {
        let off = (Vec3::new(rng.n() * 0.35, rng.n() * 0.35, rng.n() * 0.2), rng.u() * std::f32::consts::TAU, rng.u() * 0.4, rng.u() * 0.4);
        if f == 0 || !hold_still {
            still = off;
        }
        let (offset, th, px, py) = still;
        let (c, s) = (th.cos(), th.sin());
        let mut pts = Vec::new();
        for face in &scene.faces {
            let n_face = face.normal();
            let n = (face.len_u.max(face.len_v) * 0.75 / 0.4) as i32 + 1;
            for i in -n..=n {
                for j in -n..=n {
                    // a sampling grid rotated and shifted per frame, in the face's own plane
                    let (a0, b0) = (i as f32 * 0.4 + px, j as f32 * 0.4 + py);
                    let (a, b) = (face.len_u / 2.0 + c * a0 - s * b0, face.len_v / 2.0 + s * a0 + c * b0);
                    if !(0.0..=face.len_u).contains(&a) || !(0.0..=face.len_v).contains(&b) {
                        continue;
                    }
                    let p = face.origin + face.u * a + face.v * b + n_face * (rng.n() * 0.2) + offset;
                    let nrm = (n_face + Vec3::new(rng.n() * tilt, rng.n() * tilt, rng.n() * tilt)).normalize();
                    pts.push((p, nrm));
                }
            }
        }
        let vm = VoxelMap::from_points(0.3, pts.iter().copied());
        for sfl in vm.surfels() {
            m.insert(sfl.position, sfl.normal, 1.0);
        }
    }
    m.refresh();
    let out = m.output_surfels();
    let mut dist: Vec<f32> = Vec::new();
    let mut per_face = vec![0usize; scene.faces.len()];
    let mut near_edge = Vec::new();
    for sfl in &out {
        let p = sfl.position;
        // judged away from the borders of the pieces (their ends are cut off)
        if p.y.abs() > 6.0 || p.x.abs() > 7.0 {
            continue;
        }
        let (k, d) = scene.faces.iter().enumerate().map(|(k, f)| (k, f.distance(p))).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
        per_face[k] += 1;
        dist.push(d);
        if let Some(e) = scene.edge_point {
            let r = p - e;
            if (r - scene.edge_dir * r.dot(scene.edge_dir)).length() < 1.0 {
                near_edge.push(d);
            }
        }
    }
    dist.sort_by(|a, b| a.total_cmp(b));
    let mean = |v: &[f32]| if v.is_empty() { 0.0 } else { v.iter().sum::<f32>() / v.len() as f32 };
    let outcome = Outcome {
        surfels: out.len(),
        stored: m.stored(),
        mean: mean(&dist),
        p95: dist.get(dist.len() * 95 / 100).copied().unwrap_or(0.0),
        near_edge: mean(&near_edge),
        far_share: dist.iter().filter(|&&d| d > 0.5).count() as f32 / dist.len().max(1) as f32,
        per_face,
    };
    (m, outcome)
}

#[test]
#[ignore = "measurement"]
fn geometry_through_the_fusion() {
    println!("scene | merge | frames | output | mean dist | p95 dist | near edge | beyond 0.5 mm | per face");
    for scene in scenes() {
        for merge in [0.0f32, 2.0] {
            let o = (0..3).map(|s| run(&scene, 60, merge, s, false).1).collect::<Vec<_>>();
            let k = o.len() as f32;
            let avg = |f: &dyn Fn(&Outcome) -> f32| o.iter().map(f).sum::<f32>() / k;
            println!(
                "{} | {} | 60 | {:.0} | {:.3} | {:.3} | {:.3} | {:.3} | {:?}",
                scene.name,
                if merge > 0.0 { "along normal" } else { "3D (plain)" },
                avg(&|o| o.surfels as f32),
                avg(&|o| o.mean),
                avg(&|o| o.p95),
                avg(&|o| o.near_edge),
                avg(&|o| o.far_share),
                o[0].per_face
            );
        }
    }
}

#[test]
fn edges_walls_and_slots_survive_the_averaging() {
    let all = scenes();
    // A sharp edge and a shallow bend: not rounded (the surfels near the edge are as close to
    // the exact surface as the ones elsewhere, within noise), and both faces stay.
    for scene in &all[..2] {
        let (_, o) = run(scene, 60, 2.0, 11, false);
        assert!(o.near_edge < 0.2, "{}: near the edge {:.3} mm from the surface", scene.name, o.near_edge);
        assert!(o.p95 < 0.6 && o.far_share < 0.08, "{}: p95 {:.3}, {:.3} beyond 0.5 mm", scene.name, o.p95, o.far_share);
        assert!(o.per_face.iter().all(|&n| n > 300), "{}: {:?}", scene.name, o.per_face);
    }
    // Two sides of a thin wall (opposite normals) stay two sheets.
    let (_, wall) = run(&all[2], 60, 2.0, 12, false);
    assert!(wall.per_face.iter().all(|&n| n > 1000), "thin wall: {:?}", wall.per_face);
    assert!(wall.p95 < 0.2 && wall.far_share < 0.01, "thin wall: p95 {:.3}, {:.3} beyond 0.5 mm", wall.p95, wall.far_share);
    // The slot keeps its floor 1.5 mm below the rim (and its walls).
    let (_, slot) = run(&all[3], 60, 2.0, 13, false);
    assert!(slot.per_face[2] > 200, "slot floor: {:?}", slot.per_face);
    assert!(slot.p95 < 0.35 && slot.far_share < 0.03, "slot: p95 {:.3}, {:.3} beyond 0.5 mm", slot.p95, slot.far_share);
}

#[test]
fn a_scanner_held_still_adds_almost_nothing() {
    // The same pose and sampling every frame (only the pixel noise differs): the model saturates.
    // A tail observation of the noise may start a surfel now and then, so "nothing" is "next to
    // nothing": between frame 100 and frame 300 the stored count grows by under 5 % (the old
    // 3D-nearest rule grew by about 20 % over such a stretch and 46 % over frames 20-220).
    let scene = &scenes()[0];
    let stored = |frames: usize| run(scene, frames, 2.0, 21, true).1.stored;
    let (s20, s100, s300) = (stored(20), stored(100), stored(300));
    eprintln!("stored after 20 / 100 / 300 frames held still: {s20} / {s100} / {s300}");
    assert!(s300 as f32 <= s100 as f32 * 1.05, "stored {s100} after 100 frames, {s300} after 300");
}
