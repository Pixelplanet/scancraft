//! Diagnostic: how accurate are the markers of a recorded marker pass, judged against Revo Scan's
//! marker map (`marker_framework.mkf`) of the same setup?
//!
//! 1. Aligns the pass's saved marker map (`markers.json`) to Revo's (`align_markers`) and prints
//!    per-marker residuals; markers without a counterpart are ghosts (or not in Revo's map).
//! 2. Replays the recording through a marker tracker that records its observations and compares,
//!    per frame and without any pose, the distance between two observed markers with the distance
//!    of their Revo counterparts: the triangulation error, by depth.
//!
//! `cargo run --release -p scancraft --example marker_vs_revo -- <pass dir> <marker_framework.mkf>`

use std::path::PathBuf;
use std::sync::Arc;

use glam::Vec3;
use scancraft_align::{align_markers, Marker, MarkerPlacement};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let pass = PathBuf::from(&args[1]);
    let revo: Vec<Vec3> = scancraft_io::read_marker_framework(std::path::Path::new(&args[2]))
        .unwrap()
        .iter()
        .map(|m| Vec3::new(m.centre[0] as f32, m.centre[1] as f32, m.centre[2] as f32))
        .collect();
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
    let a = align_markers(&as_markers(&ours), &as_markers(&revo), 2.0).expect("align");
    println!("saved map: {} markers, Revo {}; {} matched, RMS {:.2} mm", ours.len(), revo.len(), a.matches.len(), a.rms_mm);
    // Residual of every saved marker against its nearest Revo marker after the fit.
    let mut res: Vec<(usize, f32)> = ours
        .iter()
        .enumerate()
        .map(|(i, &p)| {
            let q = a.transform.transform_point3(p);
            (i, revo.iter().map(|r| (*r - q).length()).fold(f32::MAX, f32::min))
        })
        .collect();
    res.sort_by(|x, y| x.1.total_cmp(&y.1));
    let bins = [0.5f32, 1.0, 2.0, 4.0, 8.0, f32::MAX];
    let mut lo = 0.0;
    for b in bins {
        let n = res.iter().filter(|r| r.1 >= lo && r.1 < b).count();
        println!("  saved markers {:>4.1}-{:<4.1} mm from a Revo marker: {n}", lo, if b == f32::MAX { 999.0 } else { b });
        lo = b;
    }

    // Per-frame triangulation against Revo distances.
    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());
    let mut mc = scancraft_pipeline::marker_config(config.light, config.object, scancraft_pipeline::marker_line_pieces_effective(&config, scancraft_pipeline::marker_line_pieces_mode_recorded(&rec["captures"][0]["settings"])));
    mc.record_observations = true;
    let mut tracker = scancraft_markers::MarkerTracker::new(mc);
    let mut last = scancraft_core::Transform::default();
    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        if let Some(h) = tracker.estimate(&frame, &last) {
            last = h.pose;
        }
        true
    })
    .unwrap();
    let map = tracker.map();
    let map = map.lock().unwrap();
    let fit = align_markers(&as_markers(&map.positions()), &as_markers(&revo), 2.0).expect("align replay map");
    // map id -> Revo index, for map markers within 1.5 mm of a Revo marker after the fit.
    let mut to_revo = std::collections::HashMap::new();
    for m in &map.markers {
        let q = fit.transform.transform_point3(m.pos());
        let (j, d) = revo.iter().enumerate().map(|(j, r)| (j, (*r - q).length())).fold((0, f32::MAX), |a, b| if b.1 < a.1 { b } else { a });
        if d < 1.5 {
            to_revo.insert(m.id, j);
        }
    }
    println!("replay map: {} markers, {} within 1.5 mm of a Revo marker (fit RMS {:.2} mm)", map.len(), to_revo.len(), fit.rms_mm);
    let obs = tracker.observations();
    let obs = obs.lock().unwrap();
    // (depth of the nearer marker, |observed distance - Revo distance| / Revo distance)
    let mut errs: Vec<(f32, f32, f32)> = Vec::new();
    for o in obs.iter() {
        let known: Vec<(Vec3, usize)> = o.markers.iter().filter_map(|(id, p, ..)| to_revo.get(id).map(|&j| (*p, j))).collect();
        for i in 0..known.len() {
            for k in i + 1..known.len() {
                let d_obs = (known[i].0 - known[k].0).length();
                let d_rev = (revo[known[i].1] - revo[known[k].1]).length();
                if d_rev > 20.0 {
                    errs.push((known[i].0.y.min(known[k].0.y), d_obs - d_rev, (d_obs - d_rev) / d_rev));
                }
            }
        }
    }
    println!("{} observed frames, {} marker pairs compared with Revo's distances", obs.len(), errs.len());
    let report = |label: &str, sel: Vec<&(f32, f32, f32)>| {
        if sel.is_empty() {
            return;
        }
        let mut abs: Vec<f32> = sel.iter().map(|e| e.1.abs()).collect();
        let mut rel: Vec<f32> = sel.iter().map(|e| e.2).collect();
        abs.sort_by(|a, b| a.total_cmp(b));
        rel.sort_by(|a, b| a.total_cmp(b));
        let mean_rel = rel.iter().sum::<f32>() / rel.len() as f32;
        println!(
            "  {label:<14} pairs {:>6}: |error| median {:.2} mm, p90 {:.2} mm; scale error mean {:+.2} %, median {:+.2} %",
            sel.len(),
            abs[abs.len() / 2],
            abs[abs.len() * 9 / 10],
            100.0 * mean_rel,
            100.0 * rel[rel.len() / 2]
        );
    };
    report("all", errs.iter().collect());
    // Per-frame pose check: observed markers placed with the frame's pose vs their Revo marker.
    let mut placed: Vec<f32> = Vec::new();
    for o in obs.iter() {
        for (id, p, ..) in &o.markers {
            if let Some(&j) = to_revo.get(id) {
                placed.push((fit.transform.transform_point3(o.pose.transform_point3(*p)) - revo[j]).length());
            }
        }
    }
    placed.sort_by(|a, b| a.total_cmp(b));
    if !placed.is_empty() {
        println!("posed markers vs Revo: {} observations, median {:.2} mm, p90 {:.2} mm, p99 {:.2} mm", placed.len(), placed[placed.len() / 2], placed[placed.len() * 9 / 10], placed[placed.len() * 99 / 100]);
    }
    for (a, b) in [(0.0, 220.0), (220.0, 260.0), (260.0, 300.0), (300.0, 9999.0)] {
        report(&format!("depth {a:.0}-{b:.0}"), errs.iter().filter(|e| e.0 >= a && e.0 < b).collect());
    }
}
