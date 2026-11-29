//! Make Solid's laser-stray test on the passes of generated scenes, counted against the
//! generator's per-point labels (0 part, 1 sticker, 2 table, 3 stray).
//!
//! ```text
//! cargo run --release -p scancraft-synth --example stray_measure -- <data dir> <scene>...
//! ```
//!
//! Every pass is isolated by its labels (table dropped, as `synth_eval --truth-isolation`), then
//! `scancraft_mesh::solid::behind_strays` runs on it with Make Solid's numbers (2.0, 0.4, 1.6).
//! The second row repeats it with the Remove Strays tool's facing guard applied on top (a copy of
//! `apps/scancraft/src/removal.rs::keep_across_points`); once the library test has the guard
//! itself the two rows are the same.

use std::path::Path;

use glam::Vec3;
use rayon::prelude::*;
use scancraft_synth::Truth;

const STRAY_FACING_DEG: f32 = 30.0;

fn guard(points: &[(Vec3, Vec3)], stray: &mut [bool]) {
    let flagged: Vec<usize> = (0..points.len()).filter(|&i| stray[i]).collect();
    let index = scancraft_align::cloud::Index::new(points.iter().map(|p| p.0).collect());
    let (radius, min, max) = (2.0f32, 0.4f32, 1.6f32);
    let reach = (radius * radius + max * max).sqrt();
    let cos = STRAY_FACING_DEG.to_radians().cos();
    let across: Vec<usize> = flagged
        .par_iter()
        .copied()
        .filter(|&i| {
            let (p, n) = points[i];
            let mut f = Vec3::ZERO;
            for j in index.within(p, reach) {
                let (q, m) = points[j];
                let d = q - p;
                let h = d.dot(m);
                if j != i && (min..=max).contains(&h) && (d - m * h).length_squared() <= radius * radius {
                    f += m;
                }
            }
            f.normalize_or_zero().dot(n).abs() < cos
        })
        .collect();
    for i in across {
        stray[i] = false;
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let data = Path::new(&args[0]);
    println!("{:<20} {:>4} {:>8} {:>8} | {:>8} {:>8} {:>8} {:>8}", "scene", "pass", "points", "strays", "found", "part", "sticker", "stray");
    for scene in &args[1..] {
        let dir = data.join(scene);
        let truth: Truth = serde_json::from_str(&std::fs::read_to_string(dir.join("truth.json")).unwrap()).unwrap();
        let passes = scancraft_synth::app_pipeline::load_passes(&dir, &truth).unwrap();
        let mut tot = [[0usize; 4]; 2];
        for p in &passes {
            let labels = p.labels.as_ref().expect("labels");
            let keep: Vec<usize> = (0..p.points.len()).filter(|&i| labels[i] != 2).collect();
            let pts: Vec<(Vec3, Vec3)> = keep
                .iter()
                .filter_map(|&i| {
                    let q = &p.points[i];
                    let n = Vec3::from(q.normal);
                    (n.length() > 1e-3).then(|| (Vec3::from(q.position), n.normalize()))
                })
                .collect();
            let lab: Vec<u8> = keep.iter().filter(|&&i| Vec3::from(p.points[i].normal).length() > 1e-3).map(|&i| labels[i]).collect();
            let strays_in = lab.iter().filter(|l| **l == 3).count();
            let mut a = scancraft_mesh::solid::behind_strays(&pts, 2.0, 0.4, 1.6);
            let mut b = a.clone();
            guard(&pts, &mut b);
            for (row, flags) in [&mut a, &mut b].into_iter().enumerate() {
                let mut c = [0usize; 4];
                for (k, f) in flags.iter().enumerate() {
                    if *f {
                        c[(lab[k] as usize).min(3)] += 1;
                    }
                }
                let found: usize = c.iter().sum();
                println!("{:<20} {:>4} {:>8} {:>8} | {:>8} {:>8} {:>8} {:>8}  {}", scene, p.id, pts.len(), strays_in, found, c[0], c[1], c[3], if row == 0 { "library test" } else { "+ app facing guard" });
                for k in 0..4 {
                    tot[row][k] += c[k];
                }
            }
        }
        for (row, c) in tot.iter().enumerate() {
            println!("{:<20} {:>4} {:>8} {:>8} | {:>8} {:>8} {:>8} {:>8}  {}", scene, "all", "", "", c.iter().sum::<usize>(), c[0], c[1], c[3], if row == 0 { "library test" } else { "+ app facing guard" });
        }
    }
}
