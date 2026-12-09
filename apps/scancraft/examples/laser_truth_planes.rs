//! Diagnostic: uses Revo Scan's fused cloud of the same setup as ground truth for the laser-line
//! pairing of a recorded marker pass. Every left/right chain pairing is placed with the tracked
//! pose and judged by how many of its points lie on Revo's surface. Reports how many lines the
//! projector shows, how many of them have a correct pairing, how often the given planes pick the
//! correct one, and calibrates a plane set from the correct pairings only (written as JSON).
//!
//! `cargo run --release -p scancraft --example laser_truth_planes -- <pass dir> <revo project dir> <out planes.json>`

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;

use glam::Vec3;
use scancraft_align::{align_markers, Marker, MarkerPlacement};
use scancraft_laser::planes::{CalibrationParams, FrameCandidates, LaserPlaneSet};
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
    fn near(&self, p: Vec3, r: f32) -> bool {
        let k = Self::key(p, self.cell);
        let r2 = r * r;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(v) = self.map.get(&(k.0 + dx, k.1 + dy, k.2 + dz)) {
                        if v.iter().any(|q| (*q - p).length_squared() <= r2) {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }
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
    let grid = Grid::new(&revo_pts, 1.0);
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
    let planes: LaserPlaneSet = serde_json::from_slice(&files.iter().find(|(n, _)| n == "laser_planes-0.json").unwrap().1).unwrap();
    let get = |k: &str, d: f32| rec["settings"].get(k).and_then(|v| v.as_f64()).map_or(d, |v| v as f32);
    let (min_mm, max_mm) = (get("min_mm", 150.0), get("max_mm", 450.0));
    let mut pipe = pipeline_with(&config, min_mm, max_mm, &PipelineOptions { laser: LaserPlanesChoice::Given(planes.clone()), ..Default::default() }).unwrap();
    let lines = scancraft_laser::LaserLineDepth::with_planes(scancraft_laser::Pattern::Cross, planes.clone());
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: config.accuracy.point_pitch_mm(), ..TrackerConfig::default() });
    let logged: std::collections::HashSet<u64> = std::fs::read_to_string(pass.join("tracking.csv"))
        .unwrap()
        .lines()
        .filter(|l| !l.starts_with('#') && !l.starts_with("segment"))
        .filter_map(|l| l.split(',').nth(2)?.parse().ok())
        .collect();
    let (mut frames, mut left_chains, mut left_long, mut with_good, mut ambiguous_good) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let (mut chosen_total, mut chosen_good) = (0usize, 0usize);
    let mut truth: Vec<FrameCandidates> = Vec::new();
    let mut baseline_mm = 0.0f32;
    let tol = lines.params.plane_tolerance_mm;
    let min_frac = lines.params.min_plane_fraction;
    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        if !logged.contains(&frame.timestamp_ms) {
            return true;
        }
        let fl = lines.candidates(&frame);
        let Some(status) = pipe.process(&frame, &mut tracker) else { return true };
        let _ = tracker.take_new_points();
        let Some(fl) = fl else { return true };
        frames += 1;
        baseline_mm = frame.ir.as_ref().and_then(|ir| ir.rig.as_ref()).map_or(0.0, |r| r.baseline_mm);
        left_chains += fl.left.len();
        left_long += fl.left.iter().filter(|c| c.points.len() >= 40).count();
        let pose = status.current_pose;
        // Share of each candidate's points on Revo's surface (optical -> scanner -> world -> Revo).
        let good: Vec<f32> = fl
            .candidates
            .iter()
            .map(|c| {
                let on = c.points.iter().filter(|p| grid.near(to_revo.transform_point3(pose.transform_point3(Vec3::new(p.x, p.z, -p.y))), 0.8)).count();
                on as f32 / c.points.len().max(1) as f32
            })
            .collect();
        let families: Vec<i8> = fl.candidates.iter().map(|c| if fl.left[c.left].slope > 0.0 { 1 } else { -1 }).collect();
        // Per left chain: candidates that lie on the surface.
        let mut per_left: HashMap<usize, Vec<usize>> = HashMap::new();
        for (i, c) in fl.candidates.iter().enumerate() {
            if good[i] >= 0.8 {
                per_left.entry(c.left).or_default().push(i);
            }
        }
        with_good += per_left.len();
        ambiguous_good += per_left.values().filter(|v| v.len() > 1).count();
        // Which candidate the given planes pick (same rule as `LaserLineDepth::process`).
        let mut options: HashMap<usize, Vec<(usize, f32, f32)>> = HashMap::new();
        for (i, c) in fl.candidates.iter().enumerate() {
            if let Some((_, frac, rms)) = planes.best_fit(families[i], &c.points, tol) {
                if frac >= min_frac {
                    options.entry(c.left).or_default().push((i, frac, rms));
                }
            }
        }
        for o in options.values_mut() {
            o.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.2.total_cmp(&b.2)));
            if o.len() > 1 && o[1].1 >= o[0].1 - 0.05 && o[1].2 < o[0].2 * 2.0 {
                continue;
            }
            chosen_total += 1;
            if good[o[0].0] >= 0.5 {
                chosen_good += 1;
            }
        }
        // Unambiguous correct pairings feed the truth calibration.
        let keep: Vec<usize> = per_left.values().filter(|v| v.len() == 1).map(|v| v[0]).collect();
        if !keep.is_empty() && frames % 8 == 0 {
            truth.push(FrameCandidates { candidates: keep.iter().map(|&i| fl.candidates[i].clone()).collect(), families: keep.iter().map(|&i| families[i]).collect() });
        }
        true
    })
    .unwrap();
    let f = frames.max(1) as f32;
    println!("{frames} frames: left chains {:.1} per frame ({:.1} with >= 40 samples); with a pairing on Revo's surface {:.1} ({:.1} of them with two)", left_chains as f32 / f, left_long as f32 / f, with_good as f32 / f, ambiguous_good as f32 / f);
    println!("given planes ({}): {:.1} chains chosen per frame, {:.0} % of them on Revo's surface", planes.planes.len(), chosen_total as f32 / f, 100.0 * chosen_good as f32 / chosen_total.max(1) as f32);
    use std::io::Write as _;
    std::io::stdout().flush().ok();
    let n: usize = truth.iter().map(|t| t.candidates.len()).sum();
    println!("truth calibration from {n} pairings in {} frames ...", truth.len());
    let set = LaserPlaneSet::calibrate(&truth, &CalibrationParams { baseline_mm, ..CalibrationParams::default() });
    let mut list: Vec<_> = set.planes.iter().map(|p| (p.family, p.offset, p.normal, p.support)).collect();
    list.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
    for (fam, off, nrm, sup) in &list {
        println!("  family {fam:+} offset {off:7.2} normal [{:.4}, {:.4}, {:.4}] support {sup}", nrm[0], nrm[1], nrm[2]);
    }
    std::fs::write(&out, serde_json::to_string_pretty(&set).unwrap()).unwrap();
    println!("{} planes written to {}", set.planes.len(), out.display());
}
