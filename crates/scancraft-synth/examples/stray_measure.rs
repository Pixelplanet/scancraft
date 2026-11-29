//! Make Solid's laser-stray test on the passes of generated scenes, counted against the
//! generator's per-point labels (0 part, 1 sticker, 2 table, 3 stray).
//!
//! ```text
//! cargo run --release -p scancraft-synth --example stray_measure -- <data dir> <scene>...
//! ```
//!
//! Every pass is isolated by its labels (table dropped, as `synth_eval --truth-isolation`), then
//! `scancraft_mesh::solid::behind_strays_facing` runs on it with Make Solid's numbers
//! (2.0, 0.4, 1.6): without the facing guard (the test as it was before the guard, "before"),
//! with the library's 30 degrees ("after") and with 40 degrees (how much room the threshold
//! has). Then, for the points the unguarded test flags, the angle between the point's normal and
//! the sheet in front of it, as a histogram per label.

use std::path::Path;

use glam::Vec3;
use rayon::prelude::*;
use scancraft_synth::Truth;

/// Per point: the angle (degrees, 0-90) between its normal and the summed normals of the points
/// 0.4-1.6 mm in front of it within 2 mm across; `None` without such points.
fn facing_angles(points: &[(Vec3, Vec3)], which: &[usize]) -> Vec<Option<f32>> {
    let index = scancraft_align::cloud::Index::new(points.iter().map(|p| p.0).collect());
    let (radius, min, max) = (2.0f32, 0.4f32, 1.6f32);
    let reach = (radius * radius + max * max).sqrt();
    which
        .par_iter()
        .map(|&i| {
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
            let f = f.normalize_or_zero();
            (f != Vec3::ZERO).then(|| f.dot(n).abs().min(1.0).acos().to_degrees())
        })
        .collect()
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let data = Path::new(&args[0]);
    println!("{:<20} {:>4} {:>8} {:>8} | {:>8} {:>8} {:>8} {:>8}", "scene", "pass", "points", "strays", "found", "part", "sticker", "stray");
    for scene in &args[1..] {
        let dir = data.join(scene);
        let truth: Truth = serde_json::from_str(&std::fs::read_to_string(dir.join("truth.json")).unwrap()).unwrap();
        let passes = scancraft_synth::app_pipeline::load_passes(&dir, &truth).unwrap();
        let mut tot = [[0usize; 4]; 3];
        let mut hist = [[0usize; 8]; 4];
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
            let rows: [(Option<f32>, &str); 3] = [(None, "no guard (before)"), (Some(30.0), "guard 30 (after)"), (Some(40.0), "guard 40")];
            let mut unguarded = Vec::new();
            for (row, (deg, name)) in rows.iter().enumerate() {
                let flags = scancraft_mesh::solid::behind_strays_facing(&pts, 2.0, 0.4, 1.6, *deg);
                let mut c = [0usize; 4];
                for (k, f) in flags.iter().enumerate() {
                    if *f {
                        c[(lab[k] as usize).min(3)] += 1;
                    }
                }
                let found: usize = c.iter().sum();
                println!("{:<20} {:>4} {:>8} {:>8} | {:>8} {:>8} {:>8} {:>8}  {}", scene, p.id, pts.len(), strays_in, found, c[0], c[1], c[3], name);
                for k in 0..4 {
                    tot[row][k] += c[k];
                }
                if row == 0 {
                    unguarded = (0..flags.len()).filter(|&k| flags[k]).collect();
                }
            }
            let angles = facing_angles(&pts, &unguarded);
            for (k, a) in unguarded.iter().zip(&angles) {
                let bucket = a.map_or(7, |a| ((a / 10.0) as usize).min(6));
                hist[(lab[*k] as usize).min(3)][bucket] += 1;
            }
        }
        for (row, c) in tot.iter().enumerate() {
            let name = ["no guard (before)", "guard 30 (after)", "guard 40"][row];
            println!("{:<20} {:>4} {:>8} {:>8} | {:>8} {:>8} {:>8} {:>8}  {}", scene, "all", "", "", c.iter().sum::<usize>(), c[0], c[1], c[3], name);
        }
        println!("{scene}: facing angle of the points the unguarded test flags (all passes), by label; buckets of 10 degrees, last two: 60+, no sheet");
        for (l, name) in [(0, "part"), (1, "sticker"), (3, "stray")] {
            println!("  {:<8} {:?}", name, hist[l]);
        }
    }
}
