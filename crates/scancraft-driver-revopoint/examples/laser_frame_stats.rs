//! Per-frame brightness of a laser-line recording: frame number, device counter, mean of the left
//! image, pixels >= 150 (laser line or saturated markers) and pixels >= 60 (lit markers and
//! lines), to see which frames carry the laser line and which only the fill-LED markers.
//!
//! With env `LASER_PLANES=<planes.json>` (or `calibrate`: online from the first frames given) it
//! also runs the single-line geometry on every frame and
//! prints its statistics (samples, chains, left/right pairings, matched chains, points).
//! `DUMP_SAMPLES=<frame>:<file.csv>` writes that frame's left Steger samples; `DUMP_PAIRS=<frame>`
//! prints its chains and the depth of every left/right pairing.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example laser_frame_stats -- <rec.bin> <calibration dir> [first] [last]`

use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
use std::path::Path;
use std::sync::Arc;

fn calibration_files(dir: &Path) -> Vec<(String, Vec<u8>)> {
    fn walk(root: &Path, dir: &Path, out: &mut Vec<(String, Vec<u8>)>) {
        for entry in std::fs::read_dir(dir).expect("calibration dir").flatten() {
            let path = entry.path();
            if path.is_dir() {
                walk(root, &path, out);
            } else {
                let name = path.strip_prefix(root).unwrap().to_string_lossy().replace('\\', "/");
                out.push((name, std::fs::read(&path).expect("calibration file")));
            }
        }
    }
    let mut out = Vec::new();
    walk(dir, dir, &mut out);
    out
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let main = std::fs::File::open(&args[1]).expect("recording");
    let calibration = scancraft_driver_revopoint::offline::calibration_from_files(&calibration_files(Path::new(&args[2]))).expect("calibration");
    let first: usize = args.get(3).map_or(1, |s| s.parse().expect("first"));
    let last: usize = args.get(4).map_or(usize::MAX, |s| s.parse().expect("last"));
    let config = ScanConfig { light: LightSource::SingleLine, tracking: TrackingMode::Marker, ..ScanConfig::default() };
    let mut n = 0usize;
    let mut laser = std::env::var("LASER_PLANES").ok().map(|p| {
        if p == "calibrate" {
            // Calibrate the plane online from the first frames given (`first`), no cache.
            return scancraft_laser::LaserLineDepth::without_cache(scancraft_laser::Pattern::Single);
        }
        let set: scancraft_laser::planes::LaserPlaneSet = serde_json::from_str(&std::fs::read_to_string(p).expect("planes file")).expect("planes json");
        scancraft_laser::LaserLineDepth::with_planes(scancraft_laser::Pattern::Single, set)
    });
    println!("frame counter mean ge150 ge60{}", if laser.is_some() { " l_samples r_samples l_chains r_chains candidates matched ambiguous points" } else { "" });
    scancraft_driver_revopoint::offline::decode_recording(&config, Arc::new(calibration), main, None::<std::fs::File>, |frame| {
        n += 1;
        if n < first {
            return true;
        }
        if n > last {
            return false;
        }
        if let (Some(ir), Ok(dump)) = (frame.ir.as_ref(), std::env::var("DUMP_SAMPLES")) {
            // `DUMP_SAMPLES=<frame>:<file.csv>`: the left image's Steger samples of that frame.
            if let Some((f, path)) = dump.split_once(':') {
                if f.parse::<usize>().ok() == Some(n) {
                    let (w, h) = (ir.left.width as usize, ir.left.height as usize);
                    let pts = scancraft_laser::steger::extract(&ir.left.data, w, h, &scancraft_laser::steger::StegerParams::default(), 0);
                    let mut out = String::from("u,v,tu,tv,strength
");
                    for p in &pts {
                        out += &format!("{:.2},{:.2},{:.3},{:.3},{:.1}
", p.u, p.v, p.tu, p.tv, p.strength);
                    }
                    std::fs::write(path, out).expect("write samples");
                }
            }
        }
        if std::env::var("DUMP_PAIRS").ok().and_then(|v| v.parse::<usize>().ok()) == Some(n) {
            // `DUMP_PAIRS=<frame>`: each chain's rectified row range and every pair's mid depth.
            if let Some(fl) = scancraft_laser::LaserLineDepth::without_cache(scancraft_laser::Pattern::Single).candidates(&frame) {
                for (side, chains) in [("L", &fl.left), ("R", &fl.right)] {
                    for (i, c) in chains.iter().enumerate() {
                        let (v0, v1) = c.v_range();
                        println!("chain {side}{i}: {} pts, v {v0:.0}..{v1:.0}, u {:.0}..{:.0}, slope {:.3}", c.points.len(), c.points[0].0, c.points[c.points.len() - 1].0, c.slope);
                    }
                }
                for (i, l) in fl.left.iter().enumerate() {
                    for (j, r) in fl.right.iter().enumerate() {
                        let ((l0, l1), (r0, r1)) = (l.v_range(), r.v_range());
                        let vm = 0.5 * (l0.max(r0) + l1.min(r1));
                        let z = match (l.u_at(vm, 6.0), r.u_at(vm, 6.0)) {
                            (Some(ul), Some(ur)) => fl.geometry.triangulate(ul, vm, ur).map_or("none".into(), |p| format!("{:.0} mm (ul {ul:.0}, ur {ur:.0})", p.z)),
                            _ => "no overlap".into(),
                        };
                        println!("pair L{i}-R{j}: overlap rows {:.0}..{:.0}, z {z}", l0.max(r0), l1.min(r1));
                    }
                }
                println!("geometry {:?}", fl.geometry);
            }
        }
        if let Some(ir) = frame.ir.as_ref() {
            let d = &ir.left.data;
            let mean = d.iter().map(|&v| v as u64).sum::<u64>() as f64 / d.len() as f64;
            let ge150 = d.iter().filter(|&&v| v >= 150).count();
            let ge60 = d.iter().filter(|&&v| v >= 60).count();
            let extra = laser.as_mut().and_then(|l| l.process(&frame)).map_or(String::new(), |f| {
                let s = f.stats;
                // The existing columns, then the relief-edge counters: joined right chains,
                // partial plane pairings, same-plane alternatives and ambiguous candidates.
                format!(
                    " {} {} {} {} {} {} {} {} {} {} {} {}",
                    s.left_samples,
                    s.right_samples,
                    s.left_chains,
                    s.right_chains,
                    s.candidates,
                    s.matched_chains,
                    s.ambiguous_chains,
                    s.points,
                    s.right_chains_joined,
                    s.partial_chains,
                    s.same_plane_alternatives,
                    s.ambiguous_candidates
                )
            });
            println!("{n} {} {mean:.1} {ge150} {ge60}{extra}", frame.timestamp_ms);
        }
        true
    })
    .expect("replay");
    if let Some(set) = laser.as_ref().and_then(|l| l.planes()) {
        eprintln!("planes: {}", serde_json::to_string(set).unwrap_or_default());
    }
}
