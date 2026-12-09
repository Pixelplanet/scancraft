//! Diagnostic: how flat the markers of a recorded pass are when the scene is a flat table.
//! Per sampled frame: markers triangulated, a robust plane through them (best 3-point plane by
//! inlier count at 2 mm, refit), and how many lie more than 3 mm off it, with their epipolar
//! error and diameter. Prints a summary at the end.
//!
//! `cargo run --release -p scancraft --example marker_flatness -- <pass dir> [every] [max frames]`

use std::path::PathBuf;
use std::sync::Arc;

type V = [f64; 3];
fn sub(a: V, b: V) -> V { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn cross(a: V, b: V) -> V { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }
fn dot(a: V, b: V) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }

fn plane(p: &[V]) -> Option<(V, f64)> {
    let n = p.len();
    if n < 4 { return None; }
    let mut best: Option<(V, f64, usize)> = None;
    for i in 0..n { for j in i + 1..n { for k in j + 1..n {
        let nn = cross(sub(p[j], p[i]), sub(p[k], p[i]));
        let l = dot(nn, nn).sqrt();
        if l < 1e-6 { continue; }
        let nn = [nn[0] / l, nn[1] / l, nn[2] / l];
        let d = dot(nn, p[i]);
        let c = p.iter().filter(|q| (dot(nn, **q) - d).abs() < 2.0).count();
        if best.as_ref().map_or(true, |b| c > b.2) { best = Some((nn, d, c)); }
    }}}
    best.map(|(n, d, _)| (n, d))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let pass = PathBuf::from(&args[1]);
    let every: usize = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(5);
    let max_frames: usize = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(usize::MAX);
    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());
    let mut markers = scancraft_markers::MarkerTracker::new(scancraft_markers::MarkerTrackerConfig::default());
    let lines = scancraft_laser::LaserLineDepth::without_cache(scancraft_laser::Pattern::Cross);
    // per marker: nearest line pixel (px) and, of pairings within 10 px, the smallest depth error
    let (mut near_px, mut depth_err, mut n_cands) = (Vec::<f32>::new(), Vec::<f32>::new(), Vec::<usize>::new());
    let (mut idx, mut done) = (0usize, 0usize);
    let (mut total, mut off, mut frames_with_off) = (0usize, 0usize, 0usize);
    let mut off_epi = Vec::new();
    let mut on_epi = Vec::new();
    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        idx += 1;
        if idx % every != 0 { return true; }
        done += 1;
        if done > max_frames { return false; }
        if idx == every {
            if let Some(ir) = frame.ir.as_ref() {
                println!("IR {}x{} rectified {} right {:?}", ir.left.width, ir.left.height, ir.rectified, ir.right.as_ref().map(|r| (r.width, r.height)));
            }
        }
        let ms = markers.detect(&frame).unwrap_or_default();
        let r = markers.report().clone();
        if let Some(fl) = lines.candidates(&frame) {
            n_cands.push(fl.candidates.len());
            for m in &ms {
                let mut best_px = f32::INFINITY;
                let mut best_dz = f32::INFINITY;
                for c in &fl.candidates {
                    if let Some((k, d2)) = c.pixels.iter().enumerate().map(|(k, (u, v))| (k, (u - m.left.x).powi(2) + (v - m.left.y).powi(2))).min_by(|a, b| a.1.total_cmp(&b.1)) {
                        best_px = best_px.min(d2.sqrt());
                        if d2 <= 100.0 { best_dz = best_dz.min((c.points[k].z - m.position.y).abs()); }
                    }
                }
                near_px.push(best_px);
                depth_err.push(best_dz);
            }
        }
        let pts: Vec<V> = ms.iter().map(|m| [m.position.x as f64, m.position.y as f64, m.position.z as f64]).collect();
        let Some((n, d)) = plane(&pts) else {
            println!("frame {idx}: dots L {} R {} markers {}", r.detected_left, r.detected_right, ms.len());
            return true;
        };
        let res: Vec<f64> = pts.iter().map(|p| dot(n, *p) - d).collect();
        let bad: Vec<usize> = (0..res.len()).filter(|&i| res[i].abs() > 3.0).collect();
        total += ms.len();
        off += bad.len();
        if !bad.is_empty() { frames_with_off += 1; }
        for (i, m) in ms.iter().enumerate() {
            if bad.contains(&i) { off_epi.push((m.epipolar_error, m.diameter_mm, res[i])); } else { on_epi.push((m.epipolar_error, m.diameter_mm)); }
        }
        let range = |v: &[f64]| v.iter().cloned().fold(f64::INFINITY, f64::min)..v.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        let depth: Vec<f64> = pts.iter().map(|p| p[1]).collect();
        println!(
            "frame {idx}: dots L {} R {} markers {} depth {:.0}..{:.0} mm, off-plane {} [{}]",
            r.detected_left, r.detected_right, ms.len(), range(&depth).start, range(&depth).end, bad.len(),
            bad.iter().map(|&i| format!("{:+.1}", res[i])).collect::<Vec<_>>().join(" ")
        );
        true
    })
    .unwrap();
    println!("\nmarkers {total}, off the table plane (>3 mm) {off} ({:.1} %), frames with any {frames_with_off} of {}", 100.0 * off as f64 / total.max(1) as f64, done.min(max_frames));
    let med = |mut v: Vec<f32>| { v.sort_by(|a, b| a.total_cmp(b)); v.get(v.len() / 2).copied().unwrap_or(0.0) };
    println!("on-plane:  epipolar median {:.2} px, diameter median {:.2} mm", med(on_epi.iter().map(|x| x.0).collect()), med(on_epi.iter().map(|x| x.1).collect()));
    println!("off-plane: epipolar median {:.2} px, diameter median {:.2} mm, |offset| median {:.1} mm", med(off_epi.iter().map(|x| x.0).collect()), med(off_epi.iter().map(|x| x.1).collect()), med(off_epi.iter().map(|x| x.2.abs() as f32).collect()));
    let q = |v: &mut Vec<f32>, f: f32| { v.sort_by(|a, b| a.total_cmp(b)); v.get(((v.len() as f32 - 1.0) * f) as usize).copied().unwrap_or(f32::NAN) };
    let within = |v: &[f32], t: f32| v.iter().filter(|&&x| x <= t).count();
    println!("pairings per frame: median {:.0}", q(&mut n_cands.iter().map(|&x| x as f32).collect(), 0.5));
    println!("marker -> nearest paired line pixel: p25 {:.1} median {:.1} p75 {:.1} px; within 10.2 px (0.8 % of 1280) {} of {}", q(&mut near_px, 0.25), q(&mut near_px, 0.5), q(&mut near_px, 0.75), within(&near_px, 10.24), near_px.len());
    let finite: Vec<f32> = depth_err.iter().copied().filter(|x| x.is_finite()).collect();
    println!("of those, depth error of the best pairing: within 1 mm {}, within 3 mm {}, within 10 mm {} of {}", within(&finite, 1.0), within(&finite, 3.0), within(&finite, 10.0), finite.len());
}
