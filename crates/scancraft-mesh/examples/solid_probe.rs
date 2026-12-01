//! Free radius of an opening in a solid, measured through the mesh.
//!
//! cargo run --release -p scancraft-mesh --example solid_probe -- <solid.ply> "<x,y,z,nx,ny,nz>" ...
//! cargo run --release -p scancraft-mesh --example solid_probe -- --selftest
//!
//! For each point the tool casts rays along the given normal through rings of offsets across the
//! normal. A ray whose line meets the solid within ±`BLOCK` mm of the point is blocked. The free
//! radius is the largest radius (0.25 mm steps) at which every ray of a 48-point ring is free: the
//! radius of the opening a screw passes through. The crossings along the axis itself are printed
//! too (a cap shows as a crossing at a small distance). `--selftest` runs the same probe on an
//! in-memory washer with a 2 mm through-hole and checks it reads as open: geometry within ±`BLOCK`
//! along the normal (a neighbouring wall, the far face of a thin part) can otherwise make an open
//! hole read 0.00 mm, so a positive control says the tool is measuring what it should.
//!
//! Environment: `BLOCK` (mm; distance along the normal within which a crossing counts as the
//! opening's wall or a cap; default 3), `RINGS` (48), `MAX_R` (8 mm), `NEAR` (triangles within this
//! distance of the point are searched; default 25 mm, must exceed MAX_R + BLOCK).

use glam::Vec3;
use scancraft_core::Mesh;
use std::collections::HashMap;
use std::time::Instant;

fn env_f(k: &str, d: f32) -> f32 {
    std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d)
}

/// Triangle midpoints in 8 mm cells, for the ray queries.
struct Grid {
    cells: HashMap<(i32, i32, i32), Vec<u32>>,
    mid: Vec<Vec3>,
}

impl Grid {
    fn new(mesh: &Mesh) -> Self {
        let mut cells: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
        let mut mid = Vec::with_capacity(mesh.triangles.len());
        for (i, t) in mesh.triangles.iter().enumerate() {
            let p: Vec3 = t.indices.iter().map(|&k| Vec3::from_array(mesh.vertices[k as usize].position)).sum::<Vec3>() / 3.0;
            mid.push(p);
            let key = ((p.x / 8.0).floor() as i32, (p.y / 8.0).floor() as i32, (p.z / 8.0).floor() as i32);
            cells.entry(key).or_default().push(i as u32);
        }
        Self { cells, mid }
    }

    fn within(&self, o: Vec3, near: f32) -> Vec<u32> {
        let c = (near / 8.0).ceil() as i32;
        let k0 = ((o.x / 8.0).floor() as i32, (o.y / 8.0).floor() as i32, (o.z / 8.0).floor() as i32);
        let mut out = Vec::new();
        for dx in -c..=c {
            for dy in -c..=c {
                for dz in -c..=c {
                    if let Some(v) = self.cells.get(&(k0.0 + dx, k0.1 + dy, k0.2 + dz)) {
                        for &i in v {
                            if self.mid[i as usize].distance(o) <= near + 1.0 {
                                out.push(i);
                            }
                        }
                    }
                }
            }
        }
        out
    }
}

/// Parameters `s` of the line `o + s d` where it crosses the mesh's triangles near `o`.
fn crossings(mesh: &Mesh, grid: &Grid, o: Vec3, d: Vec3, near: f32) -> Vec<f32> {
    let mut out = Vec::new();
    for i in grid.within(o, near) {
        let t = &mesh.triangles[i as usize];
        let p: [Vec3; 3] = t.indices.map(|k| Vec3::from_array(mesh.vertices[k as usize].position));
        let (a, e1, e2) = (p[0], p[1] - p[0], p[2] - p[0]);
        let pv = d.cross(e2);
        let det = e1.dot(pv);
        if det.abs() < 1e-12 {
            continue;
        }
        let tv = o - a;
        let u = tv.dot(pv) / det;
        let q = tv.cross(e1);
        let v = d.dot(q) / det;
        if u < 0.0 || v < 0.0 || u + v > 1.0 {
            continue;
        }
        let s = e2.dot(q) / det;
        if s.abs() > 1e-6 {
            out.push(s);
        }
    }
    out
}

/// Probes one point: crossing positions along the normal (sorted by distance), and the largest
/// ring radius at which every ray is free. See the module comment for the meaning of `block`.
fn probe(mesh: &Mesh, grid: &Grid, c: Vec3, n: Vec3, block: f32, rings: usize, max_r: f32, near: f32) -> (Vec<f32>, f32) {
    let a = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let eu = n.cross(a).normalize();
    let ev = n.cross(eu);
    let mut ax: Vec<f32> = crossings(mesh, grid, c, n, near).into_iter().filter(|s| s.abs() < near).collect();
    ax.sort_by(|a, b| a.abs().total_cmp(&b.abs()));
    let mut free = 0.0f32;
    let mut r = 0.0f32;
    'rings: while r <= max_r + 1e-3 {
        for k in 0..rings {
            let th = k as f32 / rings as f32 * std::f32::consts::TAU;
            let o = c + (eu * th.cos() + ev * th.sin()) * r;
            if crossings(mesh, grid, o, n, block + 1.0).iter().any(|s| s.abs() < block) {
                break 'rings;
            }
        }
        free = r;
        r += 0.25;
    }
    (ax, free)
}

/// A washer (round plate with a central through-hole) as a closed triangle mesh: the positive
/// control for [`probe`]. The hole is a 64-gon of radius `r_in`, so its free radius is a little
/// under `r_in`; the probe from the hole's mouth must not call it blocked.
fn washer(r_in: f32, r_out: f32, half_thickness: f32) -> Mesh {
    use scancraft_core::{Point3D, Triangle};
    const N: usize = 64;
    let ring = |r: f32, z: f32| -> Vec<Point3D> {
        (0..N).map(|i| {
            let th = i as f32 / N as f32 * std::f32::consts::TAU;
            Point3D::new([r * th.cos(), r * th.sin(), z])
        }).collect()
    };
    let mut vertices = ring(r_in, half_thickness);   // 0*N: top inner
    vertices.extend(ring(r_out, half_thickness));     // 1*N: top outer
    vertices.extend(ring(r_in, -half_thickness));     // 2*N: bottom inner
    vertices.extend(ring(r_out, -half_thickness));    // 3*N: bottom outer
    let (ti, to, bi, bo) = (0u32, N as u32, 2 * N as u32, 3 * N as u32);
    let mut tris = Vec::with_capacity(4 * N);
    let mut quad = |a: u32, b: u32, c: u32, d: u32| {
        tris.push(Triangle::new(a, b, c));
        tris.push(Triangle::new(a, c, d));
    };
    for i in 0..N as u32 {
        let j = (i + 1) % N as u32;
        quad(ti + i, to + i, to + j, ti + j); // top annulus
        quad(bi + i, bi + j, bo + j, bo + i); // bottom annulus
        quad(ti + i, bi + i, bi + j, ti + j); // hole wall
        quad(to + i, to + j, bo + j, bo + i); // outer wall
    }
    Mesh::from_geometry(vertices, tris)
}

fn selftest() {
    let (r_in, half_thickness, block) = (2.0f32, 1.0f32, env_f("BLOCK", 3.0));
    // Thinner than BLOCK: a ring ray that runs through the material does meet the far face
    // within ±BLOCK, so this really distinguishes the hole (free) from the plate (blocked). A
    // thicker plate would read free over its own material too, because the surface the point
    // sits on is excluded (s = 0) and the far face would be beyond BLOCK.
    let mesh = washer(r_in, 12.0, half_thickness);
    let grid = Grid::new(&mesh);
    // From the middle of the hole's mouth, looking straight through it.
    let (ax, free) = probe(&mesh, &grid, Vec3::new(0.0, 0.0, half_thickness), Vec3::new(0.0, 0.0, -1.0), block, 48, 8.0, 25.0);
    println!("selftest: {:.2} mm thick washer with a {r_in:.2} mm through-hole, {} triangles", 2.0 * half_thickness, mesh.triangles.len());
    println!("  axis crossings: {:?}", ax);
    println!("  free radius through the hole: {free:.2} mm");
    assert!(ax.is_empty(), "an open hole must show no crossing along its axis, got {ax:?}");
    // The 64-gon inradius is r_in*cos(pi/64) = 0.9988*r_in, and the 0.25 mm step lands on 1.75.
    assert!(free >= r_in - 0.5, "an open {r_in:.2} mm hole read as {free:.2} mm free radius");
    assert!(free < r_in + 0.25, "the free radius must stop at the hole's wall, got {free:.2} mm");
    // Negative control: the same probe over solid plate reads blocked (0.00 mm), not free.
    let (_, solid_free) = probe(&mesh, &grid, Vec3::new(8.0, 0.0, half_thickness), Vec3::new(0.0, 0.0, -1.0), block, 48, 8.0, 25.0);
    println!("  free radius over solid plate: {solid_free:.2} mm");
    assert_eq!(solid_free, 0.0, "a point on solid plate must read blocked, got {solid_free:.2} mm");
    println!("  PASS");
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let usage = "usage: solid_probe <solid.ply> \"<x,y,z,nx,ny,nz>\" ... | --selftest";
    let path = args.get(1).expect(usage);
    if path == "--selftest" {
        selftest();
        return;
    }
    let block = env_f("BLOCK", 3.0);
    let rings = env_f("RINGS", 48.0) as usize;
    let max_r = env_f("MAX_R", 8.0);
    let near = env_f("NEAR", 25.0).max(max_r + block + 2.0);
    let t0 = Instant::now();
    let (_, loaded) = scancraft_io::load_ply(path).expect("load solid");
    let Some(mesh) = loaded else { panic!("{path} holds no faces") };
    let grid = Grid::new(&mesh);
    println!(
        "{} vertices, {} triangles, indexed in {:.1} s",
        mesh.vertices.len(),
        mesh.triangles.len(),
        t0.elapsed().as_secs_f32()
    );
    for spec in &args[2..] {
        let v: Vec<f32> = spec.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        assert_eq!(v.len(), 6, "{usage}");
        let (c, n) = (Vec3::new(v[0], v[1], v[2]), Vec3::new(v[3], v[4], v[5]).normalize());
        let (ax, free) = probe(&mesh, &grid, c, n, block, rings, max_r, near);
        println!("\npoint ({:.2}, {:.2}, {:.2}) normal ({:.3}, {:.3}, {:.3})", c.x, c.y, c.z, n.x, n.y, n.z);
        println!("  crossings along the axis (mm): {:?}", ax.iter().take(6).map(|s| (s * 100.0).round() / 100.0).collect::<Vec<_>>());
        println!("  free radius (all {rings} rays free within ±{block} mm): {free:.2} mm");
    }
}
