//! Diagnostic for laser-line passes: replays a recorded pass (`pass-<n>` folder of a project)
//! through the app's pipeline and reports, per processed frame, how many line points the depth
//! source gives and where they lie in the camera frame (z percentiles), plus the world-frame
//! spread of what the tracker fuses. Writes `frames.csv` and `fused_by_frame.ply` (points
//! coloured by frame index) to the output folder.
//!
//! `cargo run --release -p scancraft --example laser_frame_stats -- <pass dir> <out dir> [--online]`
//!   `--online` calibrates the laser planes from the recording instead of using the planes the
//!   session started with.
//!   `NOISE_SPLIT=1` (with `REGIONS`, `PLANE_TOL`, `MIN_FRAME_POINTS`) finds the largest flat
//!   regions of the fused surface and prints, per region, the scatter inside one frame and the
//!   frame-to-frame offset std: the raw frames at their raw pose, at the smoothed pose (pose
//!   smoothing on) and the fused surface.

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
    // NOISE_SPLIT=1: at the end, split the error of the raw frames and of the fused surface into
    // the scatter inside one frame and the frame-to-frame offset, on the largest flat regions
    // of the fused surface (see `scancraft_pipeline::laser_noise`). RAW_PLY is not needed: the
    // raw points are collected anyway when NOISE_SPLIT is set.
    let noise_split = std::env::var("NOISE_SPLIT").is_ok_and(|v| v != "0");
    let raw_ply = raw_ply || noise_split;
    let mut raw_world: Vec<([f32; 3], u32)> = Vec::new();
    // NOISE_SPLIT with smoothing: the raw pose each frame's points were placed with, and the
    // pose the smoother fused the frame at, so the same points can be shown at both.
    let mut raw_pose: std::collections::HashMap<u64, scancraft_core::Transform> = std::collections::HashMap::new();
    let mut smoothed_pose: std::collections::HashMap<u64, scancraft_core::Transform> = std::collections::HashMap::new();
    let mut emitted_frames: Vec<u64> = Vec::new();
    let mut last_frame_index = 0u64;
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
        // The fixed-lag smoother fuses a frame a few frames after it was tracked: the points
        // fused now belong to the frame it emitted (empty when smoothing is off).
        let emitted = pipe.take_smoothed_poses();
        let fused_tag = emitted.first().map_or(frame.frame_index, |e| e.frame_index) as u32;
        emitted_frames.extend(emitted.iter().map(|e| e.frame_index));
        for e in &emitted {
            smoothed_pose.insert(e.frame_index, e.pose);
        }
        last_frame_index = frame.frame_index;
        // Drained every frame so which frame the new points came from is known (a merge job
        // left running would otherwise land them with a later frame).
        tracker.flush();
        let new = tracker.take_new_points();
        if raw_ply {
            if let Some(st) = status.as_ref().filter(|s| matches!(s.state, scancraft_slam::TrackingState::Tracking)) {
                raw_pose.insert(frame.frame_index, st.current_pose);
                for p in &pts {
                    let w = st.current_pose.transform_point3(glam::Vec3::from_array(*p));
                    raw_world.push((w.to_array(), frame.frame_index as u32));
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
            fused.push((p.position, fused_tag));
        }
        let state = status.as_ref().map_or("none".to_string(), |s| format!("{:?}", s.state));
        writeln!(csv, "{},{},{},{:.1},{:.1},{:.1},{:.1},{:.1},{},{},{:.1},{:.1},{:.1}", frame.frame_index, frame.timestamp_ms, pts.len(), z5, z50, z95, pct(&mut x, 0.5), pct(&mut y, 0.5), state, new.len(), c[0], c[1], c[2]).unwrap();
        true
    })
    .unwrap();
    // The pass end as the app does it: the smoother fuses the frames it still holds.
    pipe.finish(&mut tracker);
    tracker.flush();
    let tail = tracker.take_new_points();
    let tail_emissions = pipe.take_smoothed_poses();
    let tail_tag = tail_emissions.first().map_or(last_frame_index, |e| e.frame_index) as u32;
    for e in &tail_emissions {
        smoothed_pose.insert(e.frame_index, e.pose);
    }
    for p in &tail {
        fused.push((p.position, tail_tag));
    }
    emitted_frames.push(tail_tag as u64);
    let mut ply = std::io::BufWriter::new(std::fs::File::create(out.join("fused_by_frame.ply")).unwrap());
    writeln!(ply, "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header", fused.len()).unwrap();
    let tag_max = fused.iter().map(|(_, f)| *f).max().unwrap_or(1).max(1) as f32;
    for (p, f) in &fused {
        let t = *f as f32 / tag_max;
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
    println!("{} output surface points", surface.len());
    println!("{n} logged frames, {with} with line points, {} fused points", fused.len());
    if noise_split {
        let fused_world: Vec<glam::Vec3> = fused.iter().map(|(p, _)| glam::Vec3::from_array(*p)).collect();
        let raw_tagged: Vec<(glam::Vec3, u64)> = raw_world.iter().map(|(p, f)| (glam::Vec3::from_array(*p), *f as u64)).collect();
        // The same raw points placed with the pose the smoother fused the frame at (equal to the
        // raw pose where there was nothing to smooth, or smoothing is off).
        let raw_smoothed: Vec<(glam::Vec3, u64)> = raw_world
            .iter()
            .filter_map(|(p, f)| {
                let (pr, ps) = (raw_pose.get(&(*f as u64))?, smoothed_pose.get(&(*f as u64))?);
                let sensor = pr.inverse().transform_point3(glam::Vec3::from_array(*p));
                Some((ps.transform_point3(sensor), *f as u64))
            })
            .collect();
        let fused_tagged: Vec<(glam::Vec3, u64)> = fused.iter().map(|(p, f)| (glam::Vec3::from_array(*p), *f as u64)).collect();
        let max_regions = std::env::var("REGIONS").ok().and_then(|v| v.parse().ok()).unwrap_or(3usize);
        let plane_tol = std::env::var("PLANE_TOL").ok().and_then(|v| v.parse().ok()).unwrap_or(0.08f32);
        let min_points = std::env::var("MIN_FRAME_POINTS").ok().and_then(|v| v.parse().ok()).unwrap_or(20usize);
        let regions = scancraft_pipeline::laser_noise::find_flat_regions(&fused_world, max_regions, 500, plane_tol);
        println!("\n== NOISE_SPLIT: {} flat regions of the fused surface, mm ==", regions.len());
        for (i, r) in regions.iter().enumerate() {
            let raw = scancraft_pipeline::laser_noise::split_stats(r, &raw_tagged, min_points, 0.5);
            let smooth = scancraft_pipeline::laser_noise::split_stats(r, &raw_smoothed, min_points, 0.5);
            let fus = scancraft_pipeline::laser_noise::split_stats(r, &fused_tagged, min_points, 0.5);
            println!(
                "region {i}: {} fused points, quad rms {:.3}, u {:.1}..{:.1}, v {:.1}..{:.1}",
                r.points, r.rms_mm, r.u_range.0, r.u_range.1, r.v_range.0, r.v_range.1
            );
            println!(
                "  raw   : {} frames, inside one frame {:.4}, frame offset std {:.4} (median {:.4}, bias {:+.4})",
                raw.frames, raw.inside_frame_mm, raw.frame_offset_std_mm, raw.frame_offset_median_mm, raw.frame_offset_bias_mm
            );
            if !raw_smoothed.is_empty() {
                println!(
                    "  raw @ smoothed pose : {} frames, inside one frame {:.4}, frame offset std {:.4} (median {:.4}, bias {:+.4})",
                    smooth.frames, smooth.inside_frame_mm, smooth.frame_offset_std_mm, smooth.frame_offset_median_mm, smooth.frame_offset_bias_mm
                );
            }
            println!(
                "  fused : {} frames, inside one frame {:.4}, frame offset std {:.4} (median {:.4}, bias {:+.4})",
                fus.frames, fus.inside_frame_mm, fus.frame_offset_std_mm, fus.frame_offset_median_mm, fus.frame_offset_bias_mm
            );
        }
    }
}
