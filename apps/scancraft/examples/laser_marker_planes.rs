//! Experiment: calibrates the cross-line planes of a recorded marker pass with
//! `LaserPlaneSet::calibrate_pairs`, (a) from pairings verified by marker depth (a line passing
//! over a marker must give the marker's depth there) and (b) from all pairings of long chains
//! (no markers needed). Writes `<out>-markers.json` and `<out>-all.json`; judge them with
//! `laser_vs_markers --planes`.
//!
//! `cargo run --release -p scancraft --example laser_marker_planes -- <pass dir> <out prefix> [every]`

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;

use scancraft_laser::planes::{CalibrationParams, FrameCandidates, LaserPlaneSet};

fn summary(label: &str, set: &LaserPlaneSet) {
    let mut v: Vec<_> = set.planes.iter().collect();
    v.sort_by(|a, b| a.family.cmp(&b.family).then(a.normal[2].total_cmp(&b.normal[2])));
    println!("{label}: {} planes", v.len());
    for p in v {
        println!("  family {:+} offset {:7.2} normal [{:.4}, {:.4}, {:.4}] support {}", p.family, p.offset, p.normal[0], p.normal[1], p.normal[2], p.support);
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let pass = PathBuf::from(&args[1]);
    let out = &args[2];
    let every: usize = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(3);
    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());
    let lines = scancraft_laser::LaserLineDepth::without_cache(scancraft_laser::Pattern::Cross);
    let mut markers = scancraft_markers::MarkerTracker::new(scancraft_markers::MarkerTrackerConfig::default());
    let (mut verified, mut all): (Vec<FrameCandidates>, Vec<FrameCandidates>) = (Vec::new(), Vec::new());
    let mut baseline_mm = 0.0f32;
    let mut idx = 0usize;
    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        idx += 1;
        if idx % every != 0 {
            return true;
        }
        baseline_mm = frame.ir.as_ref().and_then(|ir| ir.rig.as_ref()).map_or(baseline_mm, |r| r.baseline_mm);
        let ms = markers.detect(&frame).unwrap_or_default();
        let Some(fl) = lines.candidates(&frame) else { return true };
        let fam = |c: &scancraft_laser::stereo::Candidate| if fl.left[c.left].slope > 0.0 { 1i8 } else { -1 };
        // (a) per (marker, left chain): the one candidate within 1 mm of the marker depth.
        let mut keep: HashMap<usize, Vec<usize>> = HashMap::new();
        for m in &ms {
            let mut hits: HashMap<usize, Vec<usize>> = HashMap::new();
            for (i, c) in fl.candidates.iter().enumerate() {
                let best = c.pixels.iter().enumerate().map(|(k, (u, v))| (k, (u - m.left.x).powi(2) + (v - m.left.y).powi(2))).min_by(|a, b| a.1.total_cmp(&b.1));
                if let Some((k, d2)) = best {
                    if d2 <= 100.0 && (c.points[k].z - m.position.y).abs() < 1.0 {
                        hits.entry(c.left).or_default().push(i);
                    }
                }
            }
            for (l, h) in hits {
                if h.len() == 1 {
                    keep.entry(l).or_default().push(h[0]);
                }
            }
        }
        let ver: Vec<usize> = keep.values().filter_map(|v| (v.iter().all(|&i| i == v[0])).then_some(v[0])).collect();
        if !ver.is_empty() {
            verified.push(FrameCandidates { candidates: ver.iter().map(|&i| fl.candidates[i].clone()).collect(), families: ver.iter().map(|&i| fam(&fl.candidates[i])).collect() });
        }
        // (b) all candidates of long chains.
        let long: Vec<usize> = (0..fl.candidates.len()).filter(|&i| fl.candidates[i].points.len() >= 30).collect();
        all.push(FrameCandidates { candidates: long.iter().map(|&i| fl.candidates[i].clone()).collect(), families: long.iter().map(|&i| fam(&fl.candidates[i])).collect() });
        true
    })
    .unwrap();
    let params = CalibrationParams { baseline_mm, ..CalibrationParams::default() };
    let nv: usize = verified.iter().map(|f| f.candidates.len()).sum();
    let na: usize = all.iter().map(|f| f.candidates.len()).sum();
    println!("baseline {baseline_mm:.2} mm; {nv} marker-verified pairings in {} frames, {na} long-chain pairings in {} frames", verified.len(), all.len());
    let t = std::time::Instant::now();
    let set = LaserPlaneSet::calibrate_pairs(&verified, &params, 30000, 100);
    println!("(markers took {:.1} s)", t.elapsed().as_secs_f32());
    summary("from marker-verified pairings", &set);
    std::fs::write(format!("{out}-markers.json"), serde_json::to_string_pretty(&set).unwrap()).unwrap();
    // (b) is large: every 5th collected frame (odd, so both families stay in).
    let sub: Vec<FrameCandidates> = all.into_iter().step_by(5).collect();
    let t = std::time::Instant::now();
    let set = LaserPlaneSet::calibrate_pairs(&sub, &params, 30000, 100);
    println!("(all took {:.1} s)", t.elapsed().as_secs_f32());
    summary("from all long-chain pairings", &set);
    std::fs::write(format!("{out}-all.json"), serde_json::to_string_pretty(&set).unwrap()).unwrap();
}
