//! Independent check of the laser reference plane: the desk plane from **host stereo depth**.
//!
//! The laser reference plane (`scancraft_laser::reference`) is the plane both cross-line families
//! lie on in a static scene. Ghost pairings of the laser lines are self-consistent, so that plane
//! could in principle be a common ghost surface. This tool measures the desk without any laser
//! pairing: it replays a VCSEL Rapid recording of the same scene (host stereo on the dot pattern,
//! `scancraft_pipeline` depth), takes the points of the frames, fits the dominant plane that faces roughly like the reference (RANSAC, `MAX_ANGLE` degrees, default 30; the scene also has a wall and a turntable)
//! and prints it together with the distance of the given laser reference plane to those points.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example desk_depth_check -- <vcsel raw.bin> <camparam.yaml> <nx,ny,nz,offset> [<nx,ny,nz,offset>...]`
//!
//! The last argument is the reference plane printed by `laser_cross_classify` with `REFERENCE=1`
//! (`normal . p = offset`, optical frame of the rectified left camera, mm).

use glam::Vec3;
use scancraft_core::SensorFrame;
use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
use scancraft_driver_revopoint::{DeviceCalibration, StereoCalibration};
use std::sync::Arc;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        eprintln!("usage: desk_depth_check <vcsel raw.bin> <camparam.yaml> <nx,ny,nz,offset>...");
        std::process::exit(2);
    }
    let capture = scancraft_driver::recording::read_file(&args[1]).expect("recording");
    let yaml = std::fs::read_to_string(&args[2]).expect("camparam.yaml");
    // Planes to judge: the first is the laser reference plane, more can follow (alternatives).
    let planes: Vec<(Vec3, f32)> = args[3..]
        .iter()
        .map(|a| {
            let r: Vec<f32> = a.split(',').map(|v| v.trim().parse().expect("number")).collect();
            (Vec3::new(r[0], r[1], r[2]), r[3])
        })
        .collect();
    let (rn, rd) = planes[0];
    let calibration = Arc::new(DeviceCalibration::new(StereoCalibration::parse(&yaml).expect("calibration")));
    let config = ScanConfig { light: LightSource::VcselRapid, tracking: TrackingMode::Feature, ..ScanConfig::default() };
    let mut frames: Vec<SensorFrame> = Vec::new();
    scancraft_driver_revopoint::offline::decode_recording(&config, calibration.clone(), capture.as_slice(), None::<&[u8]>, |f| {
        frames.push(f);
        true
    })
    .expect("decode");
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 100.0, 700.0).expect("pipeline");
    let mut pts: Vec<Vec3> = Vec::new();
    // The pipeline returns the Z-up scanner frame; the laser planes use the optical frame (x, -z, y).
    for f in &frames {
        if let Some(g) = pipeline.depth.process(f) {
            pts.extend(g.cloud.points.iter().map(|p| Vec3::new(p.position[0], -p.position[2], p.position[1])));
        }
    }
    println!("{} frames, {} points", frames.len(), pts.len());
    if pts.len() < 100 {
        return;
    }
    for (k, name) in ["x", "y", "z"].iter().enumerate() {
        let mut v: Vec<f32> = pts.iter().map(|p| p[k]).collect();
        v.sort_by(|a, b| a.total_cmp(b));
        println!("{name}: 1% {:.0}  50% {:.0}  99% {:.0}", v[v.len() / 100], v[v.len() / 2], v[v.len() * 99 / 100]);
    }
    // Deterministic RANSAC for the dominant plane, then a refit on its inliers.
    let tol = 1.5f32;
    let max_angle: f32 = std::env::var("MAX_ANGLE").ok().and_then(|v| v.parse().ok()).unwrap_or(30.0);
    let mut seed = 0x9e3779b97f4a7c15u64;
    let mut rnd = |n: usize| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed % n as u64) as usize
    };
    let sample: Vec<Vec3> = (0..20000.min(pts.len())).map(|_| pts[rnd(pts.len())]).collect();
    let mut best = (0usize, Vec3::Z, 0f32);
    for _ in 0..3000 {
        let (a, b, c) = (sample[rnd(sample.len())], sample[rnd(sample.len())], sample[rnd(sample.len())]);
        let n = (b - a).cross(c - a).normalize_or_zero();
        let n = if n.dot(rn) < 0.0 { -n } else { n };
        // Only planes that face roughly like the reference (the scene also has a wall and a turntable).
        if n == Vec3::ZERO || n.dot(rn) < max_angle.to_radians().cos() {
            continue;
        }
        let d = n.dot(a);
        let count = sample.iter().filter(|p| (n.dot(**p) - d).abs() < tol).count();
        if count > best.0 {
            best = (count, n, d);
        }
    }
    let (_, n0, d0) = best;
    let inl: Vec<Vec3> = pts.iter().copied().filter(|p| (n0.dot(*p) - d0).abs() < 3.0 * tol).collect();
    let c = inl.iter().copied().sum::<Vec3>() / inl.len() as f32;
    let mut m = [[0f32; 3]; 3];
    for p in &inl {
        let d = (*p - c).to_array();
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += d[i] * d[j];
            }
        }
    }
    // Smallest eigenvector by power iteration on (trace I - M).
    let tr = m[0][0] + m[1][1] + m[2][2];
    let mut v = n0;
    for _ in 0..200 {
        let w = Vec3::new(
            (tr - m[0][0]) * v.x - m[0][1] * v.y - m[0][2] * v.z,
            -m[1][0] * v.x + (tr - m[1][1]) * v.y - m[1][2] * v.z,
            -m[2][0] * v.x - m[2][1] * v.y + (tr - m[2][2]) * v.z,
        );
        v = w.normalize_or_zero();
    }
    let n = if v.dot(rn) < 0.0 { -v } else { v };
    let d = n.dot(c);
    let rms = (inl.iter().map(|p| (n.dot(*p) - d).powi(2)).sum::<f32>() / inl.len() as f32).sqrt();
    println!("stereo plane: normal {n:?} offset {d:.1} mm ({} of {} points within {:.1} mm, rms {rms:.2} mm)", inl.len(), pts.len(), 3.0 * tol);
    println!("laser reference plane: normal {rn:?} offset {rd:.1} mm");
    println!("angle between the normals {:.2} deg", n.dot(rn).clamp(-1.0, 1.0).acos().to_degrees());
    // Offset difference at the centre of the stereo plane's points, and the spread over the pixels.
    let at_c = (rn.dot(c) - rd).abs();
    println!("distance of the stereo plane's centroid {c:?} to the laser reference plane: {at_c:.2} mm");
    // Along each viewing ray: where the plane is against where host stereo measured the desk. A
    // ghost pairing of a laser line sits tens of millimetres away in depth (see
    // `laser_cross_classify`'s "ghost spacing"), a true pairing within the stereo noise.
    let inl_sample: Vec<Vec3> = inl.iter().step_by((inl.len() / 50_000).max(1)).copied().collect();
    for (k, (pn, pd)) in planes.iter().enumerate() {
        let mut dz: Vec<f32> = inl_sample
            .iter()
            .filter_map(|p| {
                let den = pn.dot(*p);
                (den.abs() > 1e-3).then(|| (pd / den) * p.z - p.z)
            })
            .collect();
        dz.sort_by(|a, b| a.total_cmp(b));
        println!(
            "plane {k} {pn:?} {pd:.1}: depth along the ray minus the stereo depth: median {:+.1} mm, 10th {:+.1}, 90th {:+.1} ({} rays)",
            dz[dz.len() / 2],
            dz[dz.len() / 10],
            dz[dz.len() * 9 / 10],
            dz.len()
        );
    }
    let mut dist: Vec<f32> = inl.iter().map(|p| (rn.dot(*p) - rd).abs()).collect();
    dist.sort_by(|a, b| a.total_cmp(b));
    println!("stereo desk points to the laser reference plane: median {:.2} mm, 90th percentile {:.2} mm", dist[dist.len() / 2], dist[dist.len() * 9 / 10]);
}
