//! Fuses a saved pass's stored frames again with other surface rules (no tracking, no carving):
//! `fuse_bench <pass folder> <out.ply> <merge mm> <min observations> <column 0|1> [voxel mm] [every nth frame] [fill weight] [fill of every nth of them]`
//! (column: `SurfaceFilter::one_layer`; fill weight below 0: without the frames' fill)
//! The recording and every output stay outside the repository.

use glam::{Quat, Vec3};
use scancraft_slam::{SurfaceFilter, SurfaceModel};
use std::collections::HashMap;
use std::io::Write;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let dir = std::path::PathBuf::from(&a[1]);
    let f = |i: usize, d: f32| a.get(i).and_then(|v| v.parse().ok()).unwrap_or(d);
    let (merge, seen, column, voxel, nth) = (f(3, 0.0), f(4, 0.0) as u32, f(5, 0.0) > 0.5, f(6, 0.5), f(7, 1.0) as usize);
    let weight = f(8, SurfaceFilter::default().one_layer().fill_weight);
    let fill_every = f(9, 1.0) as usize;
    let log = std::fs::read_to_string(dir.join("tracking.csv")).unwrap();
    let mut lines = log.lines().filter(|l| !l.starts_with('#'));
    let names: Vec<&str> = lines.next().unwrap().split(',').collect();
    let at = |n: &str| names.iter().position(|x| *x == n).unwrap();
    let (kf, cols) = (at("keyframe"), ["qx", "qy", "qz", "qw", "tx", "ty", "tz"].map(at));
    let poses: HashMap<u64, (Quat, Vec3)> = lines
        .filter_map(|l| {
            let v: Vec<&str> = l.split(',').collect();
            let id = v.get(kf)?.parse().ok()?;
            let n = cols.map(|c| v[c].parse::<f32>().unwrap_or(0.0));
            Some((id, (Quat::from_xyzw(n[0], n[1], n[2], n[3]).normalize(), Vec3::new(n[4], n[5], n[6]))))
        })
        .collect();
    let b = std::fs::read(dir.join("keyframes.bin")).unwrap();
    let u64_at = |i: usize| u64::from_le_bytes(b[i..i + 8].try_into().unwrap());
    let f32_at = |i: usize| f32::from_le_bytes(b[i..i + 4].try_into().unwrap());
    let mut model = SurfaceModel::new(voxel, if column { SurfaceFilter { fill_weight: weight, ..SurfaceFilter::default().one_layer() } } else { SurfaceFilter { merge_along_normal_mm: merge, min_observations: seen, ..SurfaceFilter::default() } });
    let (count, mut i) = (u64_at(8), 16);
    let (mut points, mut fills, mut spent, mut looked) = (0usize, 0usize, std::time::Duration::ZERO, std::time::Duration::ZERO);
    for k in 0..count {
        let id = u64_at(i);
        i += 8 + 28 + 4 + 4 + 8 + 1 + 28;
        let n = u64_at(i) as usize;
        i += 8;
        if let Some((q, t)) = poses.get(&id).filter(|_| k as usize % nth == 0) {
            let pts: Vec<(Vec3, Vec3, bool)> = (0..n)
                .map(|j| {
                    let o = i + 15 * j;
                    let normal = Vec3::new(b[o + 12] as i8 as f32, b[o + 13] as i8 as f32, b[o + 14] as i8 as f32);
                    // A point of the frame's fill is stored with a normal of half the length.
                    (Vec3::new(f32_at(o), f32_at(o + 4), f32_at(o + 8)), normal.normalize_or_zero(), normal.length() < 95.0)
                })
                .collect();
            let start = std::time::Instant::now();
            let placed = |fill: bool| -> Vec<(Vec3, Vec3, f32)> {
                pts.iter().filter(|p| p.2 == fill).map(|(p, normal, _)| (*q * *p + *t, *q * *normal, normal.dot(p.normalize_or_zero()).abs())).collect()
            };
            model.insert_frame(&placed(false), None);
            if weight >= 0.0 && (k as usize / nth) % fill_every == 0 {
                model.insert_fill(&placed(true), None);
            }
            let refresh = std::time::Instant::now();
            model.refresh();
            looked += refresh.elapsed();
            spent += start.elapsed();
            points += n;
            fills += pts.iter().filter(|p| p.2).count();
        }
        i += 15 * n;
    }
    let out = model.output_surfels();
    let mut w = std::io::BufWriter::new(std::fs::File::create(&a[2]).unwrap());
    write!(w, "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty float tag\nend_header\n", out.len()).unwrap();
    for s in &out {
        for v in s.position.to_array().iter().chain(&s.normal.to_array()).chain(&[s.count as f32]) {
            w.write_all(&v.to_le_bytes()).unwrap();
        }
    }
    println!("{count} frames, {points} points ({fills} of them fill) in {:.1} s ({:.1} s of it refresh, {:.1} M/s), stored {}, output {}", spent.as_secs_f32(), looked.as_secs_f32(), points as f32 / 1e6 / spent.as_secs_f32(), model.stored(), out.len());
}
