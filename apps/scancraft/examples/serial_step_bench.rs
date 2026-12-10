//! Benchmark of the sequential part of a laser + marker scan (the part of the scan worker that
//! cannot be spread over the frame pool): how long one frame takes from "prepared" to "posed and
//! fused", broken down by stage.
//!
//! Frames come from a recorded pass (`pass-<n>` folder of a project; the shared test set
//! `usb-pop4-v1` has a Cross Lines + Marker one: fetch it with `tools/testdata/fetch.sh
//! usb-pop4-v1`, then `<set>/cross-marker/pass-2`). They are decoded once, prepared once (the
//! stateless work the frame pool does, timed per frame), and then fed `LOOPS` times in a row to one
//! pipeline and tracker, as a long scan of the same turntable: later loops carry fresh frame
//! indices and timestamps and revisit the same surface, so the model is full-size.
//!
//! `cargo run --release -p scancraft --example serial_step_bench -- <pass dir> [--loops N] [--fps F]`
//!   `--loops N`  how often the recording is fed (default 4)
//!   `--fps F`    the frame rate to judge against (default 100): the budget is 1000 / F ms
//!   `--sequential`  no frame pool: every frame through `PassPipeline::process` (what a replay
//!                   does); with `DUMP_POSES` it shows the pooled run gives the same poses
//! Env: `SCANCRAFT_LASER_PAIRING` as in the app; `DUMP_POSES=<file>` writes every frame's pose and
//! the fused point count (for before/after equivalence checks); `FUSED_HASH=1` prints an
//! order-independent hash of the final surface.

use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

use scancraft_core::SensorFrame;
use scancraft_pipeline::{pipeline_with, LaserPlanesChoice, PipelineOptions};
use scancraft_slam::{Tracker, TrackerConfig};

fn pct(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    sorted[((sorted.len() - 1) as f64 * p).round() as usize]
}

fn summary(label: &str, v: &mut Vec<f64>) {
    v.sort_by(|a, b| a.total_cmp(b));
    let mean = v.iter().sum::<f64>() / v.len().max(1) as f64;
    println!("{label:<34} median {:6.2}  mean {:6.2}  p90 {:6.2}  p99 {:6.2}  max {:6.2}  (ms, {} frames)", pct(v, 0.5), mean, pct(v, 0.9), pct(v, 0.99), pct(v, 1.0), v.len());
}

fn main() {
    let _ = env_logger::try_init();
    let args: Vec<String> = std::env::args().collect();
    let pass = PathBuf::from(args.get(1).expect("usage: serial_step_bench <pass dir> [--loops N] [--fps F]"));
    let flag = |name: &str, default: f64| args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).and_then(|v| v.parse::<f64>().ok()).unwrap_or(default);
    let loops = flag("--loops", 4.0) as usize;
    let fps = flag("--fps", 100.0);
    let sequential = args.iter().any(|a| a == "--sequential");

    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());
    let planes: Option<scancraft_laser::planes::LaserPlaneSet> = files.iter().find(|(n, _)| n == "laser_planes-0.json").map(|(_, b)| serde_json::from_slice(b).unwrap());
    let metro = cal.blue.as_ref().and_then(|b| scancraft_laser::metro::MetroModel::parse(&b.metro_extra).ok());
    let options = || PipelineOptions {
        laser: planes.clone().map_or(LaserPlanesChoice::Online, LaserPlanesChoice::Given),
        laser_metro: metro.clone(),
        ..Default::default()
    };
    let get = |k: &str, d: f32| rec["settings"].get(k).and_then(|v| v.as_f64()).map_or(d, |v| v as f32);
    let (min_mm, max_mm) = (get("min_mm", 150.0), get("max_mm", 450.0));
    let mut pipe = pipeline_with(&config, min_mm, max_mm, &options()).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: config.accuracy.point_pitch_mm(), ..TrackerConfig::default() });

    // 1. Decode every recorded frame.
    let t = Instant::now();
    let mut frames: Vec<SensorFrame> = Vec::new();
    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        frames.push(frame);
        true
    })
    .unwrap();
    println!("decoded {} frames in {:.1} s; pairing {:?}, pipeline '{}'", frames.len(), t.elapsed().as_secs_f32(), scancraft_laser::PairingMode::from_env(), pipe.depth.name());

    // 2. The frame pool's work, one frame at a time (what a worker thread spends per frame).
    let preparer = pipe.preparer(false).expect("a laser + marker pipeline has a preparer");
    let mut prepare_ms = Vec::new();
    let mut prepared: Vec<Option<scancraft_pipeline::PreparedFrame>> = Vec::new();
    scancraft_core::prof::set_enabled(true);
    for f in &frames {
        let t = Instant::now();
        prepared.push(preparer.prepare(f));
        prepare_ms.push(t.elapsed().as_secs_f64() * 1000.0);
    }

    let prepare_spans = scancraft_core::prof::take_report();
    // 3. The sequential part, `loops` times over the recording. A loop's frames are prepared again
    // (the prepared work is consumed), outside the timed part.
    let dump = std::env::var("DUMP_POSES").ok().map(|p| std::io::BufWriter::new(std::fs::File::create(p).unwrap()));
    let mut dump = dump;
    let span = frames.last().map_or(0, |f| f.timestamp_ms) + 100;
    let index_span = frames.last().map_or(0, |f| f.frame_index) + 10;
    let (mut serial_ms, mut total_ms) = (Vec::new(), Vec::new());
    let mut processed = 0usize;
    scancraft_core::prof::set_enabled(true);
    let wall = Instant::now();
    for l in 0..loops {
        let loop_start = serial_ms.len();
        for (i, f) in frames.iter_mut().enumerate() {
            let prep = if sequential {
                None
            } else if l == 0 {
                prepared[i].take()
            } else {
                preparer.prepare(f)
            };
            f.frame_index += if l == 0 { 0 } else { index_span };
            f.timestamp_ms += if l == 0 { 0 } else { span };
            let t0 = Instant::now();
            let status = match prep {
                Some(p) => pipe.process_prepared(f, p, &mut tracker),
                None => pipe.process(f, &mut tracker),
            };
            let mut new_points = Vec::new();
            let mut overlay = None;
            if status.is_some() {
                new_points = tracker.take_new_points();
                pipe.colorize(&mut new_points);
                overlay = pipe.overlay();
            }
            std::hint::black_box((&new_points, &overlay));
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            if status.is_some() {
                processed += 1;
                serial_ms.push(ms);
            }
            total_ms.push(ms);
            if let (Some(d), Some(s)) = (dump.as_mut(), status.as_ref()) {
                writeln!(d, "{} {} {:?} {:?}", l, f.frame_index, s.current_pose.translation.to_array(), s.current_pose.rotation.to_array()).unwrap();
            }
        }
        // How the step scales with the model (the pass fills up, every frame is stored).
        let mut this: Vec<f64> = serial_ms[loop_start..].to_vec();
        this.sort_by(|a, b| a.total_cmp(b));
        eprintln!("loop {l}: serial median {:.3} ms, p90 {:.3} ms, max {:.3} ms ({} frames so far)", pct(&this, 0.5), pct(&this, 0.9), pct(&this, 1.0), serial_ms.len());
    }
    let wall = wall.elapsed().as_secs_f64();
    tracker.flush();
    scancraft_core::prof::set_enabled(false);

    println!();
    let mut p = prepare_ms.clone();
    summary("prepare (frame pool, per frame)", &mut p);
    summary("serial step (frames with a status)", &mut serial_ms);
    summary("serial step (all frames)", &mut total_ms);
    let budget = 1000.0 / fps;
    println!(
        "{processed} frames processed in {wall:.2} s = {:.0} fps through the serial step alone; budget at {fps:.0} fps: {budget:.2} ms",
        processed as f64 / wall
    );
    println!("\nframe pool spans, per prepared frame (one thread, {} frames):", frames.len());
    for (name, calls, ms) in prepare_spans {
        println!("{name:<34} {calls:>8} {ms:>10.1} {:>10.3}", ms / frames.len().max(1) as f64);
    }
    println!("\nsequential-step spans (all loops; a parent includes its children):");
    println!("{:<34} {:>8} {:>10} {:>10}", "name", "calls", "total ms", "ms/frame");
    for (name, calls, ms) in scancraft_core::prof::take_report() {
        println!("{name:<34} {calls:>8} {ms:>10.1} {:>10.3}", ms / processed.max(1) as f64);
    }
    let surface = tracker.surface().points();
    println!("\nfused surface: {} points", surface.len());
    if std::env::var("FUSED_HASH").is_ok() {
        let mut h = 0u64;
        for p in &surface {
            let mut x = 0xcbf29ce484222325u64;
            for v in p.position {
                x ^= v.to_bits() as u64;
                x = x.wrapping_mul(0x100000001b3);
            }
            h = h.wrapping_add(x);
        }
        println!("surface hash {h:016x}");
    }
}
