//! Narrow necks in a closed solid: pairs of surface points on opposite sides of a thin air gap.
//!
//! cargo run --release -p scancraft-mesh --example solid_necks -- <solid.ply> [max_gap_mm]
//!
//! A handle through a thin wall (the rim slits of Make Solid) is an air channel with material on
//! both sides. This tool lists, for distance buckets up to `max_gap_mm` (default 1.6), the number
//! of vertex pairs that face each other across such a gap — nearly opposite normals, not on the
//! same sheet by adjacency — and groups the closest pairs into clusters, so a channel can be
//! located and its width read off. It is a diagnostic for choosing the closing radius, not part of
//! Make Solid.

use glam::Vec3;
use scancraft_core::Mesh;
use std::collections::HashMap;

fn main() {
    let mut args = std::env::args().skip(1);
    let path = args.next().expect("usage: solid_necks <solid.ply> [max_gap_mm]");
    let max_gap: f32 = args.next().and_then(|v| v.parse().ok()).unwrap_or(1.6);
    let (_, mesh) = scancraft_io::load_ply(&path).expect("load PLY");
    let mesh: Mesh = mesh.expect("PLY has no faces");
    let pos: Vec<Vec3> = mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).collect();
    let tris: Vec<[u32; 3]> = mesh.triangles.iter().map(|t| t.indices).collect();
    let nv = pos.len();

    // Area-weighted vertex normals.
    let mut vn = vec![Vec3::ZERO; nv];
    for t in &tris {
        let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
        let f = (b - a).cross(c - a);
        for &i in t {
            vn[i as usize] += f;
        }
    }
    for n in vn.iter_mut() {
        *n = n.normalize_or_zero();
    }

    // Neighbour vertices (1-ring), to skip pairs of the same sheet.
    let mut nbr: Vec<Vec<u32>> = vec![Vec::new(); nv];
    for t in &tris {
        for k in 0..3 {
            nbr[t[k] as usize].push(t[(k + 1) % 3]);
            nbr[t[k] as usize].push(t[(k + 2) % 3]);
        }
    }
    for v in nbr.iter_mut() {
        v.sort_unstable();
        v.dedup();
    }

    let inv = 1.0 / max_gap;
    let mut cells: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
    for (i, p) in pos.iter().enumerate() {
        cells.entry(((p.x * inv).floor() as i32, (p.y * inv).floor() as i32, (p.z * inv).floor() as i32)).or_default().push(i as u32);
    }

    let mut pairs: Vec<(f32, u32, u32)> = Vec::new();
    for (i, p) in pos.iter().enumerate() {
        let c = ((p.x * inv).floor() as i32, (p.y * inv).floor() as i32, (p.z * inv).floor() as i32);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let Some(list) = cells.get(&(c.0 + dx, c.1 + dy, c.2 + dz)) else { continue };
                    for &j in list {
                        let j = j as usize;
                        if j <= i {
                            continue;
                        }
                        if nbr[i].binary_search(&(j as u32)).is_ok() {
                            continue;
                        }
                        // Across the gap: nearly opposite normals.
                        if vn[i].dot(vn[j]) > -0.5 {
                            continue;
                        }
                        let d = p.distance(pos[j]);
                        if d <= max_gap {
                            pairs.push((d, i as u32, j as u32));
                        }
                    }
                }
            }
        }
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));

    println!("{} vertices, {} triangles", nv, tris.len());
    let buckets = [0.4f32, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 2.0, 2.5, 3.5];
    println!("opposite-facing pairs by gap:");
    for w in buckets.iter().filter(|w| **w <= max_gap) {
        let n = pairs.iter().filter(|p| p.0 <= *w).count();
        println!("  <= {w:.1} mm: {n}");
    }

    // Clusters of the pairs up to 1.0 mm (union-find on vertices).
    let close: Vec<&(f32, u32, u32)> = pairs.iter().filter(|p| p.0 <= 1.0).collect();
    let mut parent: Vec<u32> = (0..nv as u32).collect();
    fn find(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i {
            p[i as usize] = p[p[i as usize] as usize];
            i = p[i as usize];
        }
        i
    }
    for &&(_, a, b) in &close {
        let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
        if ra != rb {
            parent[ra as usize] = rb;
        }
    }
    let mut groups: HashMap<u32, Vec<u32>> = HashMap::new();
    for &&(_, a, b) in &close {
        let r = find(&mut parent, a);
        groups.entry(r).or_default().extend([a, b]);
    }
    let mut clusters: Vec<Vec<u32>> = groups.into_values().collect();
    clusters.sort_by_key(|c| std::cmp::Reverse(c.len()));
    println!("{} clusters of pairs <= 1.0 mm", clusters.len());
    for (k, c) in clusters.iter().take(20).enumerate() {
        let mut v: Vec<u32> = c.clone();
        v.sort_unstable();
        v.dedup();
        let cen = v.iter().map(|&i| pos[i as usize]).sum::<Vec3>() / v.len() as f32;
        let (lo, hi) = v.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), &i| (a.min(pos[i as usize]), b.max(pos[i as usize])));
        let widest = close.iter().filter(|&&(_, a, b)| v.binary_search(&a).is_ok() && v.binary_search(&b).is_ok()).map(|p| p.0).fold(0.0f32, f32::max);
        println!(
            "  #{k}: {} verts, centre ({:.1}, {:.1}, {:.1}), extent ({:.1}, {:.1}, {:.1}), widest gap {:.2} mm",
            v.len(),
            cen.x,
            cen.y,
            cen.z,
            hi.x - lo.x,
            hi.y - lo.y,
            hi.z - lo.z,
            widest
        );
    }
}
