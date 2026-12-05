//! Per-frame brightness of a laser-line recording: frame number, device counter, mean of the left
//! image, pixels >= 150 (laser line or saturated markers) and pixels >= 60 (lit markers and
//! lines), to see which frames carry the laser line and which only the fill-LED markers.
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
    println!("frame counter mean ge150 ge60");
    scancraft_driver_revopoint::offline::decode_recording(&config, Arc::new(calibration), main, None::<std::fs::File>, |frame| {
        n += 1;
        if n < first {
            return true;
        }
        if n > last {
            return false;
        }
        if let Some(ir) = frame.ir.as_ref() {
            let d = &ir.left.data;
            let mean = d.iter().map(|&v| v as u64).sum::<u64>() as f64 / d.len() as f64;
            let ge150 = d.iter().filter(|&&v| v >= 150).count();
            let ge60 = d.iter().filter(|&&v| v >= 60).count();
            println!("{n} {} {mean:.1} {ge150} {ge60}", frame.timestamp_ms);
        }
        true
    })
    .expect("replay");
}
