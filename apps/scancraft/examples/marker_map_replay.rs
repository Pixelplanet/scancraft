//! Diagnostic: builds the marker map of a recorded pass of a flat table twice: (a) a new marker
//! joins the map on its first sighting (the rule before 2026-12-09), (b) after
//! `new_marker_sightings` sightings (default, or env SIGHTINGS). `last_pose` is the identity for
//! (a), as in the live pipeline while the laser planes calibrate, and the marker tracker's own
//! fixed pose for (b). Prints how flat each map is, and when off-plane markers enter map (b).
//!
//! `cargo run --release -p scancraft --example marker_map_replay -- <pass dir> [max frames]`

use std::path::PathBuf;
use std::sync::Arc;

use glam::Vec3;
use scancraft_core::math::Transform;

fn flatness(label: &str, pts: &[Vec3]) {
    let n = pts.len();
    if n < 4 { println!("{label}: {n} markers"); return; }
    let mut best = (Vec3::Z, 0.0f32, 0usize);
    for i in 0..n { for j in i + 1..n { for k in j + 1..n {
        let nn = (pts[j] - pts[i]).cross(pts[k] - pts[i]);
        if nn.length() < 1e-6 { continue; }
        let nn = nn.normalize();
        let d = nn.dot(pts[i]);
        let c = pts.iter().filter(|q| (nn.dot(**q) - d).abs() < 2.0).count();
        if c > best.2 { best = (nn, d, c); }
    }}}
    let mut res: Vec<f32> = pts.iter().map(|p| (best.0.dot(*p) - best.1).abs()).collect();
    res.sort_by(|a, b| a.total_cmp(b));
    let off = res.iter().filter(|&&r| r > 3.0).count();
    println!("{label}: {n} markers, {} within 2 mm of the best plane, {off} more than 3 mm off (max {:.0} mm)", best.2, res[n - 1]);
}

fn best_plane(pts: &[Vec3]) -> (Vec3, f32) {
    let n = pts.len();
    let mut best = (Vec3::Z, 0.0f32, 0usize);
    for i in 0..n { for j in i + 1..n { for k in j + 1..n {
        let nn = (pts[j] - pts[i]).cross(pts[k] - pts[i]);
        if nn.length() < 1e-6 { continue; }
        let nn = nn.normalize();
        let d = nn.dot(pts[i]);
        let c = pts.iter().filter(|q| (nn.dot(**q) - d).abs() < 2.0).count();
        if c > best.2 { best = (nn, d, c); }
    }}}
    (best.0, best.1)
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let pass = PathBuf::from(&args[1]);
    let max_frames: usize = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(usize::MAX);
    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());
    // (a) the old rule (a marker joins the map on its first sighting), (b) the current default
    // or SIGHTINGS from the environment.
    let sightings: u32 = std::env::var("SIGHTINGS").ok().and_then(|s| s.parse().ok()).unwrap_or(scancraft_markers::NEW_MARKER_SIGHTINGS);
    let base = scancraft_pipeline::marker_config(config.light, config.object, scancraft_pipeline::marker_line_pieces_effective(&config, scancraft_pipeline::marker_line_pieces_recorded(&rec["captures"][0]["settings"])));
    let mut a = scancraft_markers::MarkerTracker::new(scancraft_markers::MarkerTrackerConfig { new_marker_sightings: 1, ..base.clone() });
    let mut b = scancraft_markers::MarkerTracker::new(scancraft_markers::MarkerTrackerConfig { new_marker_sightings: sightings, ..base });
    let mut b_pose = Transform::default();
    let (mut plane0, mut seen, mut shown): (Option<(Vec3, f32)>, usize, usize) = (None, 0, 0);
    let (mut idx, mut fixed_a, mut fixed_b, mut prior_a) = (0usize, 0usize, 0usize, 0usize);
    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        idx += 1;
        if idx > max_frames { return false; }
        match a.estimate(&frame, &Transform::default()).map(|h| h.kind) {
            Some(scancraft_slam::HintKind::Fixed) => fixed_a += 1,
            Some(_) => prior_a += 1,
            None => {}
        }
        if let Some(h) = b.estimate(&frame, &b_pose) {
            if h.kind == scancraft_slam::HintKind::Fixed { b_pose = h.pose; fixed_b += 1; }
        }
        {
            let pos = b.map().lock().unwrap().positions();
            let r = b.report().clone();
            if pos.len() >= 12 && plane0.is_none() {
                // reference plane: least-squares-free, best 3-point plane of the first markers
                let (n, d) = best_plane(&pos);
                plane0 = Some((n, d));
                println!("frame {idx}: reference plane from {} markers", pos.len());
            }
            if let Some((n, d)) = plane0 {
                let new: Vec<f32> = pos[seen.min(pos.len())..].iter().map(|p| n.dot(*p) - d).collect();
                if !new.is_empty() && new.iter().any(|x| x.abs() > 3.0) {
                    println!("frame {idx}: +{} markers, offsets [{}] | dots {} tri {} inliers {} rms {:.2} hint {:?} reloc {}",
                        new.len(), new.iter().map(|x| format!("{x:+.0}")).collect::<Vec<_>>().join(" "),
                        r.detected_left, r.triangulated, r.inliers, r.rms_mm, r.hint, r.relocalized);
                    shown += 1;
                }
            }
            seen = pos.len();
        }
        if idx % 300 == 0 {
            flatness(&format!("frame {idx} (a) identity"), &a.map().lock().unwrap().positions());
            flatness(&format!("frame {idx} (b) own pose"), &b.map().lock().unwrap().positions());
        }
        true
    })
    .unwrap();
    println!("\n{idx} frames; (a) fixed {fixed_a}, prior {prior_a}; (b) fixed {fixed_b}");
    flatness("(a) first sighting adds", &a.map().lock().unwrap().positions());
    flatness("(b) after N sightings", &b.map().lock().unwrap().positions());
    let map = b.map().lock().unwrap().clone();
    for min in [2u32, 3, 5, 10, 30] {
        let pts: Vec<Vec3> = map.markers.iter().filter(|m| m.observations >= min).map(|m| m.pos()).collect();
        flatness(&format!("(b) seen >= {min} times"), &pts);
    }
    let (n, d) = best_plane(&map.markers.iter().filter(|m| m.observations >= 10).map(|m| m.pos()).collect::<Vec<_>>());
    let mut v: Vec<(f32, u32, f32)> = map.markers.iter().map(|m| (n.dot(m.pos()) - d, m.observations, m.diameter_mm)).collect();
    v.sort_by(|a, b| b.0.abs().total_cmp(&a.0.abs()));
    println!("most off the plane of the well-seen markers (offset mm, observations, diameter):");
    for x in v.iter().take(40) { print!(" ({:+.0}, {}, {:.1})", x.0, x.1, x.2); }
    println!();
}
