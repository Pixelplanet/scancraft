//! Diagnostic without any pose or reference scan: where a laser line passes over a marker in the
//! left image, the correct left/right pairing of that line must give the marker's depth there
//! (marker stickers lie on the surface). Per (marker, left chain) near each other, reports whether
//! any pairing candidate matches the marker depth, and whether the pairing the given planes choose
//! does. With `--planes <file>` another plane set is judged instead of the pass's own.
//!
//! `cargo run --release -p scancraft --example laser_vs_markers -- <pass dir> [--planes <json>] [--dump <csv>]`

use std::collections::HashMap;
use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;

use glam::Vec3;
use scancraft_laser::planes::LaserPlaneSet;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let pass = PathBuf::from(&args[1]);
    let arg = |k: &str| args.iter().position(|a| a == k).and_then(|i| args.get(i + 1)).cloned();
    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());
    let planes: LaserPlaneSet = match arg("--planes") {
        Some(p) => serde_json::from_slice(&std::fs::read(p).unwrap()).unwrap(),
        None => serde_json::from_slice(&files.iter().find(|(n, _)| n == "laser_planes-0.json").unwrap().1).unwrap(),
    };
    let mut dump = arg("--dump").map(|p| {
        let mut f = std::fs::File::create(p).unwrap();
        writeln!(f, "frame,family,nx,ny,nz,d,rms,points,marker_dz").unwrap();
        f
    });
    let lines = scancraft_laser::LaserLineDepth::with_planes(scancraft_laser::Pattern::Cross, planes.clone());
    let mut mc = scancraft_markers::MarkerTrackerConfig::default();
    mc.record_observations = false;
    let mut markers = scancraft_markers::MarkerTracker::new(mc);
    let (tol, min_frac) = (lines.params.plane_tolerance_mm, lines.params.min_plane_fraction);
    let (mut frames, mut near, mut any_match, mut chosen_n, mut chosen_match) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut nearest_dz: Vec<f32> = Vec::new();
    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    let mut idx = 0usize;
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        idx += 1;
        if idx % 3 != 0 {
            return true;
        }
        let Some(ms) = markers.detect(&frame) else { return true };
        let Some(fl) = lines.candidates(&frame) else { return true };
        frames += 1;
        let families: Vec<i8> = fl.candidates.iter().map(|c| if fl.left[c.left].slope > 0.0 { 1 } else { -1 }).collect();
        // Pairing the planes choose per left chain (same rule as LaserLineDepth::process).
        let mut options: HashMap<usize, Vec<(usize, f32, f32)>> = HashMap::new();
        for (i, c) in fl.candidates.iter().enumerate() {
            if let Some((_, frac, rms)) = planes.best_fit(families[i], &c.points, tol) {
                if frac >= min_frac {
                    options.entry(c.left).or_default().push((i, frac, rms));
                }
            }
        }
        let mut chosen: HashMap<usize, usize> = HashMap::new();
        for (l, o) in options.iter_mut() {
            o.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.2.total_cmp(&b.2)));
            if o.len() > 1 && o[1].1 >= o[0].1 - 0.05 && o[1].2 < o[0].2 * 2.0 {
                continue;
            }
            chosen.insert(*l, o[0].0);
        }
        for m in &ms {
            let z_marker = m.position.y; // sensor frame: +Y forward = optical z
            // Per left chain: depth of each candidate at its sample nearest to the marker centre.
            let mut per_left: HashMap<usize, Vec<(usize, f32)>> = HashMap::new();
            for (i, c) in fl.candidates.iter().enumerate() {
                let best = c.pixels.iter().enumerate().map(|(k, (u, v))| (k, (u - m.left.x).powi(2) + (v - m.left.y).powi(2))).min_by(|a, b| a.1.total_cmp(&b.1));
                if let Some((k, d2)) = best {
                    if d2 <= 10.0 * 10.0 {
                        per_left.entry(c.left).or_default().push((i, c.points[k].z - z_marker));
                    }
                }
            }
            for (l, cands) in &per_left {
                near += 1;
                let min = cands.iter().map(|c| c.1.abs()).fold(f32::MAX, f32::min);
                nearest_dz.push(min);
                if min < 1.5 {
                    any_match += 1;
                }
                if let Some(&ci) = chosen.get(l) {
                    if let Some(&(_, dz)) = cands.iter().find(|c| c.0 == ci) {
                        chosen_n += 1;
                        if dz.abs() < 1.5 {
                            chosen_match += 1;
                        }
                    }
                }
                // The matching candidate's plane fit, for a plane set calibrated from markers.
                if let (Some(f), Some(&(ci, dz))) = (dump.as_mut(), cands.iter().min_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))) {
                    if dz.abs() < 1.0 {
                        if let Some((n, d, rms, _)) = scancraft_laser::planes::fit_plane(&fl.candidates[ci].points) {
                            writeln!(f, "{idx},{},{:.5},{:.5},{:.5},{:.3},{:.3},{},{:.3}", families[ci], n.x, n.y, n.z, d, rms, fl.candidates[ci].points.len(), dz).unwrap();
                        }
                    }
                }
            }
        }
        let _ = Vec3::ZERO;
        true
    })
    .unwrap();
    nearest_dz.sort_by(|a, b| a.total_cmp(b));
    let med = nearest_dz.get(nearest_dz.len() / 2).copied().unwrap_or(f32::NAN);
    println!("{frames} frames (every 3rd), {near} (marker, left chain) pairs within 10 px");
    println!("  some pairing within 1.5 mm of the marker depth: {any_match} ({:.0} %); nearest |dz| median {med:.2} mm", 100.0 * any_match as f32 / near.max(1) as f32);
    println!("  pairing chosen by the planes ({}): {chosen_n}, of them within 1.5 mm: {chosen_match} ({:.0} %)", planes.planes.len(), 100.0 * chosen_match as f32 / chosen_n.max(1) as f32);
}
