//! Diagnostic: replays a recorded pass twice — with the marker detector's line-piece rules **off**
//! (the detector as before them) and in the chosen **mode** (`off` / `reject` / `suspect`; default:
//! the session's own, `SCANCRAFT_MARKER_LINE_PIECES` applied) — and prints, per run, the map
//! entries and every entry **founded** during the run with its trusted / suspect sighting counts
//! and the frame it joined, then how many frames later (or earlier) each marker joins than with
//! the rules off. Suspect mode must found no entry the rules distrust (a comb of line pieces never
//! joins); the delay shows what leaving suspect sightings out of the count costs a real new marker.
//!
//! `cargo run --release -p scancraft --example marker_map_replay -- <pass dir> [max frames] [--mode off|reject|suspect] [--sightings N]`
//!
//! `max frames` limits the replay; `--sightings N` sets `new_marker_sightings` (default
//! `NEW_MARKER_SIGHTINGS`, env `SIGHTINGS`; 1 = the first-sighting rule of before 2026-12-09).
//! Works on compressed and plain recordings (`raw.bin`).

use std::path::PathBuf;
use std::sync::Arc;

use glam::Vec3;
use scancraft_core::math::Transform;
use scancraft_markers::{FoundedMarker, LinePiecesMode, MarkerTracker, MarkerTrackerConfig};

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

fn arg_value<'a>(args: &'a [String], name: &str) -> Option<&'a str> {
    args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).map(|s| s.as_str())
}

/// One run over the recording: the tracker, its own last fixed pose, and what it collected.
struct Run {
    tracker: MarkerTracker,
    pose: Transform,
    fixed: usize,
    frames: usize,
}

impl Run {
    fn new(config: MarkerTrackerConfig) -> Self {
        Self { tracker: MarkerTracker::new(config), pose: Transform::default(), fixed: 0, frames: 0 }
    }

    fn feed(&mut self, frame: &scancraft_core::SensorFrame) {
        self.frames += 1;
        if let Some(h) = self.tracker.estimate(frame, &self.pose) {
            if h.kind == scancraft_slam::HintKind::Fixed {
                self.pose = h.pose;
                self.fixed += 1;
            }
        }
    }

    fn founded(&self) -> Vec<FoundedMarker> {
        self.tracker.founded_markers().to_vec()
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 2 || args[1].starts_with("--") {
        eprintln!("usage: marker_map_replay <pass dir> [max frames] [--mode off|reject|suspect] [--sightings N]");
        std::process::exit(2);
    }
    let pass = PathBuf::from(&args[1]);
    let max_frames: usize = args.get(2).filter(|a| !a.starts_with("--")).and_then(|s| s.parse().ok()).unwrap_or(usize::MAX);
    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());

    let recorded = scancraft_pipeline::marker_line_pieces_mode_recorded(&rec["captures"][0]["settings"]);
    let mode = match arg_value(&args, "--mode") {
        Some(v) => LinePiecesMode::parse(v).unwrap_or_else(|| {
            eprintln!("unknown --mode {v:?}; expected off, reject or suspect");
            std::process::exit(2);
        }),
        None => scancraft_pipeline::marker_line_pieces_effective(&config, recorded),
    };
    let sightings: u32 = arg_value(&args, "--sightings")
        .and_then(|s| s.parse().ok())
        .or_else(|| std::env::var("SIGHTINGS").ok().and_then(|s| s.parse().ok()))
        .unwrap_or(scancraft_markers::NEW_MARKER_SIGHTINGS);
    println!(
        "pass {}: {:?} / {:?} / {:?}; session recorded mode {:?}; comparing rules off vs mode {:?} (new_marker_sightings {})",
        pass.display(),
        config.light,
        config.object,
        config.tracking,
        recorded,
        mode,
        sightings
    );

    let cfg_for = |m: LinePiecesMode| MarkerTrackerConfig { new_marker_sightings: sightings, ..scancraft_pipeline::marker_config(config.light, config.object, m) };
    let mut off = Run::new(cfg_for(LinePiecesMode::Off));
    let mut run = Run::new(cfg_for(mode));

    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    let mut idx = 0usize;
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        idx += 1;
        if idx > max_frames {
            return false;
        }
        off.feed(&frame);
        run.feed(&frame);
        true
    })
    .unwrap();

    for (label, r) in [("rules off", &off), (mode.name(), &run)] {
        println!("\n== {label}: {} frames, {} fixed ==", r.frames, r.fixed);
        let map = r.tracker.map().lock().unwrap().clone();
        flatness(&format!("{label} map"), &map.positions());
        let founded = r.founded();
        println!("{label}: {} map entries, {} founded during the run:", map.len(), founded.len());
        for f in &founded {
            println!(
                "  id {:>3} joined frame {:>4}  trusted {} suspect {}  at ({:.1}, {:.1}, {:.1})",
                f.id, f.frame, f.trusted_sightings, f.suspect_sightings, f.position.x, f.position.y, f.position.z
            );
        }
    }

    // How many frames later each marker joins than with the rules off (matched by position).
    let off_founded = off.founded();
    let run_founded = run.founded();
    println!("\n== join delay against the rules off (matched within 2 mm) ==");
    let mut only_off = Vec::new();
    for f in &run_founded {
        match off_founded.iter().find(|o| o.position.distance(f.position) <= 2.0) {
            Some(o) => {
                let delay = f.frame as i64 - o.frame as i64;
                println!(
                    "  ({:.1}, {:.1}, {:.1}): mode {} joins frame {} (trusted {} suspect {}), rules off frame {} -> {}{}",
                    f.position.x,
                    f.position.y,
                    f.position.z,
                    mode.name(),
                    f.frame,
                    f.trusted_sightings,
                    f.suspect_sightings,
                    o.frame,
                    if delay > 0 { format!("{delay} frames later") } else if delay < 0 { format!("{} frames earlier", -delay) } else { "same frame".to_string() },
                    if f.suspect_sightings > 0 { "  <- had suspect sightings" } else { "" }
                );
            }
            None => println!("  ({:.1}, {:.1}, {:.1}): joins frame {} in mode {}, never with the rules off", f.position.x, f.position.y, f.position.z, f.frame, mode.name()),
        }
    }
    for o in &off_founded {
        if !run_founded.iter().any(|f| f.position.distance(o.position) <= 2.0) {
            only_off.push(o);
        }
    }
    println!("{} entries founded only with the rules off (the false entries a mode prevents):", only_off.len());
    for o in &only_off {
        println!("  id {:>3} joined frame {:>4}  trusted {} suspect {}  at ({:.1}, {:.1}, {:.1})", o.id, o.frame, o.trusted_sightings, o.suspect_sightings, o.position.x, o.position.y, o.position.z);
    }

    let map = run.tracker.map().lock().unwrap().clone();
    let (n, d) = best_plane(&map.markers.iter().filter(|m| m.observations >= 10).map(|m| m.pos()).collect::<Vec<_>>());
    let mut v: Vec<(f32, u32, f32)> = map.markers.iter().map(|m| (n.dot(m.pos()) - d, m.observations, m.diameter_mm)).collect();
    v.sort_by(|a, b| b.0.abs().total_cmp(&a.0.abs()));
    println!("\nmode {} map, most off the plane of the well-seen markers (offset mm, observations, diameter):", mode.name());
    for x in v.iter().take(40) { print!(" ({:+.0}, {}, {:.1})", x.0, x.1, x.2); }
    println!();
}
