//! Locate handles in a closed solid by the local genus of small surface patches.
//!
//! cargo run --release -p scancraft-mesh --example solid_handles -- <solid.ply> [radius_mm] [stride]
//!
//! For every `stride`-th vertex the triangles with all vertices within `radius_mm` (default 3) are
//! taken as a patch; its Euler characteristic and boundary loops give the patch genus
//! `g = (2 - χ - b) / 2` (an orientable patch with `b` boundary loops). A patch with `g > 0`
//! encloses at least one handle. The handle seeds are grouped into clusters and printed with the
//! patch's size, boundary loop count and where it is. Clustering is O(seeds²): the tool is meant
//! for a handful of handles, not as a general-purpose filter.

use glam::Vec3;
use scancraft_core::Mesh;
use std::collections::HashMap;

fn main() {
    let mut args = std::env::args().skip(1);
    let path = args.next().expect("usage: solid_handles <solid.ply> [radius_mm] [stride]");
    let radius: f32 = args.next().and_then(|v| v.parse().ok()).unwrap_or(3.0);
    let stride: usize = args.next().and_then(|v| v.parse().ok()).unwrap_or(40);
    let (_, mesh) = scancraft_io::load_ply(&path).expect("load PLY");
    let mesh: Mesh = mesh.expect("PLY has no faces");
    let pos: Vec<Vec3> = mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).collect();
    let tris: Vec<[u32; 3]> = mesh.triangles.iter().map(|t| t.indices).collect();

    // Triangles bucketed by centroid into cells of `radius` (query 3×3×3).
    let inv = 1.0 / radius;
    let mut cells: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
    for (i, t) in tris.iter().enumerate() {
        let c = (pos[t[0] as usize] + pos[t[1] as usize] + pos[t[2] as usize]) / 3.0;
        cells.entry(((c.x * inv).floor() as i32, (c.y * inv).floor() as i32, (c.z * inv).floor() as i32)).or_default().push(i as u32);
    }
    let near = |p: Vec3| -> Vec<u32> {
        let c = ((p.x * inv).floor() as i32, (p.y * inv).floor() as i32, (p.z * inv).floor() as i32);
        let mut out = Vec::new();
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(v) = cells.get(&(c.0 + dx, c.1 + dy, c.2 + dz)) {
                        for &t in v {
                            let q = &tris[t as usize];
                            if q.iter().all(|&k| pos[k as usize].distance(p) <= radius) {
                                out.push(t);
                            }
                        }
                    }
                }
            }
        }
        out
    };

    let mut seeds: Vec<(u32, i64, usize, usize)> = Vec::new();
    for i in (0..pos.len()).step_by(stride) {
        let p = pos[i];
        let patch = near(p);
        if patch.len() < 8 {
            continue;
        }
        // Unique vertices and edges, boundary loop count of the patch.
        let mut vs: HashMap<u32, u32> = HashMap::new();
        let mut es: HashMap<(u32, u32), u32> = HashMap::new();
        for &t in &patch {
            for k in 0..3 {
                vs.insert(tris[t as usize][k], 0);
                let (a, b) = (tris[t as usize][k], tris[t as usize][(k + 1) % 3]);
                *es.entry((a.min(b), a.max(b))).or_insert(0) += 1;
            }
        }
        let b_edges: Vec<(u32, u32)> = es.iter().filter(|(_, &c)| c == 1).map(|(&e, _)| e).collect();
        let nonmanifold = es.values().any(|&c| c > 2);
        if nonmanifold || b_edges.is_empty() {
            continue;
        }
        // Connected components of the boundary edge graph = boundary loops.
        let mut parent: HashMap<u32, u32> = HashMap::new();
        fn find(p: &mut HashMap<u32, u32>, mut i: u32) -> u32 {
            let mut root = i;
            while let Some(&n) = p.get(&root) {
                if n == root {
                    break;
                }
                root = n;
            }
            while let Some(&n) = p.get(&i) {
                if n == i {
                    break;
                }
                p.insert(i, root);
                i = n;
            }
            root
        }
        for &(a, b) in &b_edges {
            parent.entry(a).or_insert(a);
            parent.entry(b).or_insert(b);
            let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
            if ra != rb {
                parent.insert(ra, rb);
            }
        }
        let mut roots: Vec<u32> = b_edges.iter().map(|&(a, _)| find(&mut parent, a)).collect();
        roots.sort_unstable();
        roots.dedup();
        let loops = roots.len() as i64;
        let v = vs.len() as i64;
        let e = es.len() as i64;
        let f = patch.len() as i64;
        let chi = v - e + f;
        let g = (2 - chi - loops) / 2;
        if g > 0 {
            seeds.push((i as u32, g, patch.len(), loops as usize));
        }
    }
    println!("{} seed vertices, {} with a handle nearby (g > 0)", (pos.len() + stride - 1) / stride, seeds.len());
    if seeds.is_empty() {
        return;
    }
    // Cluster seeds that are within 2*radius of each other.
    let mut parent: Vec<u32> = (0..pos.len() as u32).collect();
    fn find(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i {
            p[i as usize] = p[p[i as usize] as usize];
            i = p[i as usize];
        }
        i
    }
    let dmax = 2.0 * radius;
    for a in 0..seeds.len() {
        for b in a + 1..seeds.len() {
            if pos[seeds[a].0 as usize].distance(pos[seeds[b].0 as usize]) <= dmax {
                let (ra, rb) = (find(&mut parent, seeds[a].0), find(&mut parent, seeds[b].0));
                if ra != rb {
                    parent[ra as usize] = rb;
                }
            }
        }
    }
    let mut groups: HashMap<u32, Vec<usize>> = HashMap::new();
    for (k, s) in seeds.iter().enumerate() {
        groups.entry(find(&mut parent, s.0)).or_default().push(k);
    }
    let mut clusters: Vec<Vec<usize>> = groups.into_values().collect();
    clusters.sort_by_key(|c| std::cmp::Reverse(c.len()));
    println!("{} clusters", clusters.len());
    for (k, c) in clusters.iter().take(40).enumerate() {
        let first = &seeds[c[0]];
        let cen = c.iter().map(|&i| pos[seeds[i].0 as usize]).sum::<Vec3>() / c.len() as f32;
        let max_g = c.iter().map(|&i| seeds[i].1).max().unwrap();
        let (lo, hi) = c.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), &i| {
            let p = pos[seeds[i].0 as usize];
            (a.min(p - Vec3::splat(radius)), b.max(p + Vec3::splat(radius)))
        });
        println!(
            "  #{k}: {} seeds, up to genus {max_g}, centre ({:.1}, {:.1}, {:.1}), extent ({:.1}, {:.1}, {:.1}), patch {} tris / {} loops",
            c.len(),
            cen.x,
            cen.y,
            cen.z,
            hi.x - lo.x,
            hi.y - lo.y,
            hi.z - lo.z,
            first.2,
            first.3
        );
    }
}
