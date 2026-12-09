//! Diagnostic: places every frame's laser-line points of a recorded marker pass with the tracked
//! pose, moves them into the frame of Revo Scan's project of the same setup (through the marker
//! maps) and measures their distance to Revo's fused cloud. Per frame: points, median distance,
//! share within 1 mm, and the median distance along the viewing direction (depth error, signed:
//! + = our point behind Revo's surface).
//!
//! `cargo run --release -p scancraft --example laser_vs_revo -- <pass dir> <revo project dir> <out csv> [planes.json]`

use std::collections::HashMap;
use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;

use glam::Vec3;
use scancraft_align::{align_markers, Marker, MarkerPlacement};
use scancraft_pipeline::{pipeline_with, LaserPlanesChoice, PipelineOptions};
use scancraft_slam::{Tracker, TrackerConfig};

struct Grid {
    cell: f32,
    map: HashMap<(i32, i32, i32), Vec<Vec3>>,
}

impl Grid {
    fn new(points: &[Vec3], cell: f32) -> Self {
        let mut map: HashMap<(i32, i32, i32), Vec<Vec3>> = HashMap::new();
        for &p in points {
            map.entry(Self::key(p, cell)).or_default().push(p);
        }
        Self { cell, map }
    }
    fn key(p: Vec3, cell: f32) -> (i32, i32, i32) {
        ((p.x / cell).floor() as i32, (p.y / cell).floor() as i32, (p.z / cell).floor() as i32)
    }
    /// Nearest point within `r` cells.
    fn nearest(&self, p: Vec3, r: i32) -> Option<Vec3> {
        let k = Self::key(p, self.cell);
        let mut best: Option<(f32, Vec3)> = None;
        for dx in -r..=r {
            for dy in -r..=r {
                for dz in -r..=r {
                    if let Some(v) = self.map.get(&(k.0 + dx, k.1 + dy, k.2 + dz)) {
                        for &q in v {
                            let d = (q - p).length_squared();
                            if best.is_none_or(|b| d < b.0) {
                                best = Some((d, q));
                            }
                        }
                    }
                }
            }
        }
        best.map(|b| b.1)
    }
}

fn median(v: &mut [f32]) -> f32 {
    if v.is_empty() {
        return f32::NAN;
    }
    v.sort_by(|a, b| a.total_cmp(b));
    v[v.len() / 2]
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let pass = PathBuf::from(&args[1]);
    let revo_dir = PathBuf::from(&args[2]);
    let out = PathBuf::from(&args[3]);
    let revo_markers: Vec<Vec3> = scancraft_io::read_marker_framework(&revo_dir.join("marker_framework.mkf"))
        .unwrap()
        .iter()
        .map(|m| Vec3::new(m.centre[0] as f32, m.centre[1] as f32, m.centre[2] as f32))
        .collect();
    let fused = std::fs::read_dir(revo_dir.join("pointclouds")).unwrap().filter_map(|e| e.ok()).map(|e| e.path()).find(|p| p.extension().is_some_and(|x| x == "ply")).expect("Revo fused cloud");
    let (cloud, _) = scancraft_io::ply::load_ply(&fused).unwrap();
    let revo_pts: Vec<Vec3> = cloud.points.iter().map(|p| Vec3::from_array(p.position)).collect();
    let grid = Grid::new(&revo_pts, 2.0);
    println!("Revo fused cloud: {} points", revo_pts.len());
    let saved: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("markers.json")).unwrap()).unwrap();
    let ours: Vec<Vec3> = saved["markers"]
        .as_array()
        .unwrap()
        .iter()
        .map(|m| {
            let c = &m["centre"];
            Vec3::new(c[0].as_f64().unwrap() as f32, c[1].as_f64().unwrap() as f32, c[2].as_f64().unwrap() as f32)
        })
        .collect();
    let as_markers = |v: &[Vec3]| v.iter().map(|&p| Marker { position: p, id: None, placement: MarkerPlacement::OnObject }).collect::<Vec<_>>();
    let to_revo = align_markers(&as_markers(&ours), &as_markers(&revo_markers), 2.0).expect("align").transform;

    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());
    // Optional 4th argument: another plane set to judge, or `online` (no planes at the start:
    // calibrated during the pass, from markers in a marker pass).
    let choice = match args.get(4).map(String::as_str) {
        Some("online") => LaserPlanesChoice::Online,
        Some(p) => LaserPlanesChoice::Given(serde_json::from_slice(&std::fs::read(p).unwrap()).unwrap()),
        None => LaserPlanesChoice::Given(serde_json::from_slice(&files.iter().find(|(n, _)| n == "laser_planes-0.json").unwrap().1).unwrap()),
    };
    let get = |k: &str, d: f32| rec["settings"].get(k).and_then(|v| v.as_f64()).map_or(d, |v| v as f32);
    let (min_mm, max_mm) = (get("min_mm", 150.0), get("max_mm", 450.0));
    let opts = || PipelineOptions { laser: choice.clone(), ..Default::default() };
    let mut probe = pipeline_with(&config, min_mm, max_mm, &opts()).unwrap();
    let mut pipe = pipeline_with(&config, min_mm, max_mm, &opts()).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: config.accuracy.point_pitch_mm(), ..TrackerConfig::default() });
    let logged: std::collections::HashSet<u64> = std::fs::read_to_string(pass.join("tracking.csv"))
        .unwrap()
        .lines()
        .filter(|l| !l.starts_with('#') && !l.starts_with("segment"))
        .filter_map(|l| l.split(',').nth(2)?.parse().ok())
        .collect();
    let mut csv = std::fs::File::create(&out).unwrap();
    writeln!(csv, "frame,points,with_neighbour,median_mm,within_1mm,depth_err_median_mm").unwrap();
    let (mut all_d, mut all_depth) = (Vec::new(), Vec::new());
    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        if !logged.contains(&frame.timestamp_ms) {
            return true;
        }
        let g = probe.depth.process(&frame);
        let Some(status) = pipe.process(&frame, &mut tracker) else { return true };
        // The probe sees the same markers as the pipeline (plane calibration from markers).
        if let Some(p) = pipe.pose.as_ref() {
            let hints = p.marker_hints();
            if !hints.is_empty() {
                probe.depth.observe_markers(&hints);
            }
        }
        let _ = tracker.take_new_points();
        let Some(g) = g else { return true };
        if g.cloud.points.is_empty() {
            return true;
        }
        let pose = status.current_pose;
        let eye = to_revo.transform_point3(pose.transform_point3(Vec3::ZERO));
        let (mut d, mut depth) = (Vec::new(), Vec::new());
        for p in &g.cloud.points {
            let w = to_revo.transform_point3(pose.transform_point3(Vec3::from_array(p.position)));
            if let Some(q) = grid.nearest(w, 5) {
                let dist = (q - w).length();
                d.push(dist);
                // Signed depth error along the viewing ray: + = ours farther than Revo's surface.
                let ray = (w - eye).normalize();
                depth.push((w - q).dot(ray));
            }
        }
        let within = d.iter().filter(|&&x| x <= 1.0).count();
        all_d.extend(d.iter().copied());
        all_depth.extend(depth.iter().copied());
        writeln!(csv, "{},{},{},{:.2},{:.3},{:.2}", frame.frame_index, g.cloud.points.len(), d.len(), median(&mut d.clone()), within as f32 / g.cloud.points.len() as f32, median(&mut depth)).unwrap();
        true
    })
    .unwrap();
    let n = all_d.len();
    let within = |t: f32| 100.0 * all_d.iter().filter(|&&x| x <= t).count() as f32 / n.max(1) as f32;
    println!("{n} line points with a Revo point within 10 mm: median distance {:.2} mm; within 0.5 / 1 / 2 mm: {:.0} / {:.0} / {:.0} %; depth error median {:+.2} mm", median(&mut all_d.clone()), within(0.5), within(1.0), within(2.0), median(&mut all_depth));
}
