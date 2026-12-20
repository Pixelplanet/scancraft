//! Full-field HD exposure check on a recorded pass (offline, no scanner): per frame the IR mean,
//! the share of saturated / dark IR pixels and the depth coverage, and how coverage goes with
//! the IR brightness (the input of the draft auto exposure, `streams::ff_exposure`). Shows whether
//! a pass with few points was too bright (saturation, room light) or too dark.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example ff_exposure_replay -- <pass folder> [out.csv]`
//!
//! The pass folder is one the app saved (`raw.bin`, `capture.json`, `calibration/camparam.yaml`).

use scancraft_driver::ScanConfig;
use scancraft_driver_revopoint::streams::ff_exposure::{depth_coverage, ir_stats, IrStats};
use scancraft_driver_revopoint::{DeviceCalibration, StereoCalibration};
use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;

struct Row {
    device_ms: u64,
    left: IrStats,
    right: IrStats,
    coverage: f32,
    /// Coverage counting only depth inside the pass's window.
    in_window: f32,
}

fn pct(v: &mut [f32], p: f32) -> f32 {
    if v.is_empty() {
        return f32::NAN;
    }
    v.sort_by(|a, b| a.total_cmp(b));
    v[((v.len() - 1) as f32 * p).round() as usize]
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let Some(dir) = args.get(1).map(PathBuf::from) else {
        eprintln!("usage: ff_exposure_replay <pass folder> [out.csv]");
        std::process::exit(2);
    };
    let record: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(dir.join("capture.json")).expect("capture.json")).expect("capture.json is JSON");
    let config: ScanConfig = serde_json::from_value(record["scan_config"].clone()).expect("scan_config");
    let window = (record["settings"]["min_mm"].as_f64().unwrap_or(150.0) as f32, record["settings"]["max_mm"].as_f64().unwrap_or(450.0) as f32);
    let yaml = std::fs::read_to_string(dir.join("calibration").join("camparam.yaml")).expect("calibration/camparam.yaml");
    let calibration = Arc::new(DeviceCalibration::new(StereoCalibration::parse(&yaml).expect("calibration")));
    let raw = scancraft_driver::recording::read_file(dir.join("raw.bin")).expect("raw.bin");
    println!(
        "{}: {:?} + {:?}, {:?}, exposure {} us gain {} (camera_override {}), window {:?} mm",
        dir.display(),
        config.light,
        config.tracking,
        config.object,
        config.depth_exposure_us,
        config.depth_gain,
        config.camera_override,
        window
    );
    let mut rows = Vec::new();
    let decoded = scancraft_driver_revopoint::offline::decode_recording(&config, calibration, raw.as_slice(), None::<&[u8]>, |f| {
        let (Some(depth), Some(ir)) = (f.depth.as_ref(), f.ir.as_ref()) else { return true };
        let left = ir_stats(&ir.left);
        let right = ir.right.as_ref().map(ir_stats).unwrap_or_default();
        let scale = depth.scale_mm;
        let inside = depth.data.iter().filter(|&&d| d != 0 && (d as f32 * scale) >= window.0 && (d as f32 * scale) <= window.1).count();
        rows.push(Row { device_ms: f.timestamp_ms, left, right, coverage: depth_coverage(depth), in_window: inside as f32 / depth.data.len().max(1) as f32 });
        true
    })
    .expect("decoding the recording");
    println!("{decoded} frames decoded, {} with depth and IR", rows.len());
    if rows.is_empty() {
        return;
    }
    let span_s = (rows.last().unwrap().device_ms.saturating_sub(rows[0].device_ms)) as f32 / 1000.0;
    println!("device time {span_s:.1} s, {:.1} fps", (rows.len() - 1) as f32 / span_s.max(1e-3));
    let col = |f: &dyn Fn(&Row) -> f32| rows.iter().map(f).collect::<Vec<f32>>();
    for (name, mut v) in [
        ("IR mean L", col(&|r| r.left.mean)),
        ("IR mean R", col(&|r| r.right.mean)),
        ("saturated L %", col(&|r| 100.0 * r.left.saturated)),
        ("saturated R %", col(&|r| 100.0 * r.right.saturated)),
        ("dark L %", col(&|r| 100.0 * r.left.dark)),
        ("depth coverage %", col(&|r| 100.0 * r.coverage)),
        ("in window %", col(&|r| 100.0 * r.in_window)),
    ] {
        println!(
            "{name:>17}: min {:6.2}  p10 {:6.2}  median {:6.2}  p90 {:6.2}  max {:6.2}",
            pct(&mut v, 0.0),
            pct(&mut v, 0.1),
            pct(&mut v, 0.5),
            pct(&mut v, 0.9),
            pct(&mut v, 1.0)
        );
    }
    // Coverage by IR mean band: is less depth tied to dark or to bright images?
    println!("coverage by IR mean (both cameras):");
    for (lo, hi) in [(0.0, 20.0), (20.0, 40.0), (40.0, 70.0), (70.0, 100.0), (100.0, 140.0), (140.0, 256.0)] {
        let sel: Vec<&Row> = rows.iter().filter(|r| (r.left.mean + r.right.mean) * 0.5 >= lo && (r.left.mean + r.right.mean) * 0.5 < hi).collect();
        if sel.is_empty() {
            continue;
        }
        let mut c: Vec<f32> = sel.iter().map(|r| 100.0 * r.coverage).collect();
        let mut s: Vec<f32> = sel.iter().map(|r| 100.0 * r.left.saturated.max(r.right.saturated)).collect();
        println!("  mean {lo:>5.0}-{hi:<5.0}: {:4} frames, coverage median {:5.1} %, saturated median {:5.2} %", sel.len(), pct(&mut c, 0.5), pct(&mut s, 0.5));
    }
    // Does more IR light come with more depth (underexposed) or less (pattern washed out)?
    let n = rows.len() as f32;
    let (mx, my) = (rows.iter().map(|r| (r.left.mean + r.right.mean) * 0.5).sum::<f32>() / n, rows.iter().map(|r| r.coverage).sum::<f32>() / n);
    let (mut sxy, mut sxx, mut syy) = (0.0f32, 0.0f32, 0.0f32);
    for r in &rows {
        let (dx, dy) = ((r.left.mean + r.right.mean) * 0.5 - mx, r.coverage - my);
        sxy += dx * dy;
        sxx += dx * dx;
        syy += dy * dy;
    }
    println!("correlation of depth coverage with IR mean: {:.2} (positive: darker frames lose depth; negative: brighter frames lose depth)", sxy / (sxx * syy).sqrt().max(1e-9));
    if let Some(out) = args.get(2) {
        let mut f = std::fs::File::create(out).expect("out.csv");
        writeln!(f, "device_ms,ir_mean_l,ir_mean_r,sat_l,sat_r,dark_l,dark_r,coverage,in_window").unwrap();
        for r in &rows {
            writeln!(
                f,
                "{},{:.2},{:.2},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}",
                r.device_ms, r.left.mean, r.right.mean, r.left.saturated, r.right.saturated, r.left.dark, r.right.dark, r.coverage, r.in_window
            )
            .unwrap();
        }
        println!("per-frame rows: {out}");
    }
}
