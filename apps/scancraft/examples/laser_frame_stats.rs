//! Diagnostic for laser-line passes: replays a recorded pass (`pass-<n>` folder of a project)
//! through the app's pipeline and reports, per processed frame, how many line points the depth
//! source gives and where they lie in the camera frame (z percentiles), plus the world-frame
//! spread of what the tracker fuses. Writes `frames.csv` and `fused_by_frame.ply` (points
//! coloured by frame index), `surface.ply` and `surface_n.ply` (the output surfels, the latter
//! with normals and observation counts) to the output folder.
//!
//! `cargo run --release -p scancraft --example laser_frame_stats -- <pass dir> <out dir> [--online]`
//!   `--online` calibrates the laser planes from the recording instead of using the planes the
//!   session started with.

use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;

use scancraft_pipeline::{pipeline_with, LaserPlanesChoice, PipelineOptions};
use scancraft_slam::{Tracker, TrackerConfig};

fn pct(v: &mut [f32], p: f32) -> f32 {
    if v.is_empty() {
        return f32::NAN;
    }
    v.sort_by(|a, b| a.total_cmp(b));
    v[((v.len() - 1) as f32 * p).round() as usize]
}

fn main() {
    let _ = env_logger::try_init();
    let args: Vec<String> = std::env::args().collect();
    let pass = PathBuf::from(&args[1]);
    let out = PathBuf::from(&args[2]);
    let online = args.iter().any(|a| a == "--online");
    std::fs::create_dir_all(&out).unwrap();
    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());
    let planes: Option<scancraft_laser::planes::LaserPlaneSet> = files.iter().find(|(n, _)| n == "laser_planes-0.json").map(|(_, b)| serde_json::from_slice(b).unwrap());
    // PLANES=<file>: replay with that plane set instead (laser planes are scanner geometry).
    let planes = std::env::var("PLANES").ok().map(|f| serde_json::from_slice(&std::fs::read(f).unwrap()).unwrap()).or(planes);
    // The scanner's factory laser model travels with the recording (`camparam_blue/metroExtra.bin`);
    // `SCANCRAFT_LASER_PAIRING=metro|metro+planes` makes the depth source use it.
    let metro = cal.blue.as_ref().and_then(|b| scancraft_laser::metro::MetroModel::parse(&b.metro_extra).ok());
    let pairing = scancraft_laser::PairingMode::from_env();
    println!(
        "laser pairing: {pairing:?}{}",
        match (&metro, pairing) {
            (None, scancraft_laser::PairingMode::Planes) => "",
            (None, _) => " (no factory model in the recording: the planes are used)",
            (Some(_), _) => " (factory model loaded)",
        }
    );
    let choice = || match (&planes, online) {
        (Some(p), false) => LaserPlanesChoice::Given(p.clone()),
        _ => LaserPlanesChoice::Online,
    };
    let options = || PipelineOptions { laser: choice(), laser_metro: metro.clone(), ..Default::default() };
    let get = |k: &str, d: f32| rec["settings"].get(k).and_then(|v| v.as_f64()).map_or(d, |v| v as f32);
    let (min_mm, max_mm) = (get("min_mm", 150.0), get("max_mm", 450.0));
    let mut probe = pipeline_with(&config, min_mm, max_mm, &options()).unwrap();
    let mut pipe = pipeline_with(&config, min_mm, max_mm, &options()).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: config.accuracy.point_pitch_mm(), ..TrackerConfig::default() });
    let logged: std::collections::HashSet<u64> = std::fs::read_to_string(pass.join("tracking.csv"))
        .unwrap()
        .lines()
        .filter(|l| !l.starts_with('#') && !l.starts_with("segment"))
        .filter_map(|l| l.split(',').nth(2)?.parse().ok())
        .collect();
    let mut csv = std::fs::File::create(out.join("frames.csv")).unwrap();
    writeln!(csv, "frame,device_ms,points,cam_z_p5,cam_z_p50,cam_z_p95,cam_x_p50,cam_y_p50,state,new_world,world_x,world_y,world_z").unwrap();
    let mut fused: Vec<([f32; 3], u32)> = Vec::new();
    // RAW_PLY=1: also every frame's own line points placed with the tracker's pose (before
    // fusion), as `raw_world.ply` (binary; x y z + frame index), to tell sensor detail from
    // what fusion keeps.
    let raw_ply = std::env::var("RAW_PLY").is_ok();
    let mut raw_world: Vec<([f32; 3], u32)> = Vec::new();
    let (mut n, mut with) = (0usize, 0usize);
    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        if !logged.contains(&frame.timestamp_ms) {
            return true;
        }
        n += 1;
        let g = probe.depth.process(&frame);
        let pts: Vec<[f32; 3]> = g.as_ref().map(|g| g.cloud.points.iter().map(|p| p.position).collect()).unwrap_or_default();
        if !pts.is_empty() {
            with += 1;
        }
        let mut z: Vec<f32> = pts.iter().map(|p| p[2]).collect();
        let mut x: Vec<f32> = pts.iter().map(|p| p[0]).collect();
        let mut y: Vec<f32> = pts.iter().map(|p| p[1]).collect();
        let (z5, z50, z95) = (pct(&mut z.clone(), 0.05), pct(&mut z.clone(), 0.5), pct(&mut z, 0.95));
        let status = pipe.process(&frame, &mut tracker);
        let new = tracker.take_new_points();
        if raw_ply {
            if let Some(st) = status.as_ref().filter(|s| matches!(s.state, scancraft_slam::TrackingState::Tracking)) {
                for p in &pts {
                    let w = st.current_pose.transform_point3(glam::Vec3::from_array(*p));
                    raw_world.push((w.to_array(), n as u32));
                }
            }
        }
        let c = if new.is_empty() {
            [f32::NAN; 3]
        } else {
            let s = new.iter().fold([0.0f32; 3], |a, p| [a[0] + p.position[0], a[1] + p.position[1], a[2] + p.position[2]]);
            [s[0] / new.len() as f32, s[1] / new.len() as f32, s[2] / new.len() as f32]
        };
        for p in &new {
            fused.push((p.position, n as u32));
        }
        let state = status.as_ref().map_or("none".to_string(), |s| format!("{:?}", s.state));
        writeln!(csv, "{},{},{},{:.1},{:.1},{:.1},{:.1},{:.1},{},{},{:.1},{:.1},{:.1}", frame.frame_index, frame.timestamp_ms, pts.len(), z5, z50, z95, pct(&mut x, 0.5), pct(&mut y, 0.5), state, new.len(), c[0], c[1], c[2]).unwrap();
        true
    })
    .unwrap();
    let mut ply = std::io::BufWriter::new(std::fs::File::create(out.join("fused_by_frame.ply")).unwrap());
    writeln!(ply, "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header", fused.len()).unwrap();
    for (p, f) in &fused {
        let t = *f as f32 / n.max(1) as f32;
        writeln!(ply, "{} {} {} {} {} {}", p[0], p[1], p[2], (255.0 * t) as u8, 80, (255.0 * (1.0 - t)) as u8).unwrap();
    }
    if raw_ply {
        let mut ply = std::io::BufWriter::new(std::fs::File::create(out.join("raw_world.ply")).unwrap());
        write!(ply, "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty uint frame\nend_header\n", raw_world.len()).unwrap();
        for (p, f) in &raw_world {
            for v in p {
                ply.write_all(&v.to_le_bytes()).unwrap();
            }
            ply.write_all(&f.to_le_bytes()).unwrap();
        }
    }
    let surface = tracker.surface().points();
    let mut ply = std::io::BufWriter::new(std::fs::File::create(out.join("surface.ply")).unwrap());
    writeln!(ply, "ply
format ascii 1.0
element vertex {}
property float x
property float y
property float z
end_header", surface.len()).unwrap();
    for p in &surface {
        writeln!(ply, "{} {} {}", p.position[0], p.position[1], p.position[2]).unwrap();
    }
    // The output surfels with normals and observation counts: what a pass's cloud carries into
    // Reconstruct and Merge (`PassSource::surfels`).
    let surfels = tracker.fused_surfels();
    let mut ply = std::io::BufWriter::new(std::fs::File::create(out.join("surface_n.ply")).unwrap());
    writeln!(ply, "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty uint count\nend_header", surfels.len()).unwrap();
    for s in &surfels {
        let n = s.normal.normalize_or_zero();
        writeln!(ply, "{} {} {} {} {} {} {}", s.position.x, s.position.y, s.position.z, n.x, n.y, n.z, s.count).unwrap();
    }
    println!("{} output surface points", surface.len());
    println!("{n} logged frames, {with} with line points, {} fused points", fused.len());
}
