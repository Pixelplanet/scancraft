//! The laser-stray test (`solid::behind_strays_facing`, Make Solid's numbers 2.0 / 0.4 / 1.6) on
//! one oriented point PLY, without the facing guard (or with it at `[deg]` degrees); writes the flagged points as CSV
//! (`x,y,z,nx,ny,nz`, the file's own frame) for measuring tools that classify them.
//!
//! ```text
//! cargo run --release -p scancraft-mesh --example stray_dump -- <in.ply> <out.csv> [deg]
//! ```

use glam::Vec3;
use std::io::Write;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (cloud, _) = scancraft_io::load_ply(&args[0]).expect("read PLY");
    let pts: Vec<(Vec3, Vec3)> = cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero())).collect();
    let flags = scancraft_mesh::solid::behind_strays_facing(&pts, 2.0, 0.4, 1.6, args.get(2).map(|d| d.parse().expect("degrees")));
    let mut out = std::io::BufWriter::new(std::fs::File::create(&args[1]).expect("create CSV"));
    writeln!(out, "x,y,z,nx,ny,nz").unwrap();
    let mut n = 0usize;
    for (k, f) in flags.iter().enumerate() {
        if *f {
            let (p, q) = pts[k];
            writeln!(out, "{},{},{},{},{},{}", p.x, p.y, p.z, q.x, q.y, q.z).unwrap();
            n += 1;
        }
    }
    println!("{}: {} of {} points flagged", args[0], n, pts.len());
}
