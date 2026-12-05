//! Probe of the marker detector on one frame of a Cross Lines + Marker recording: writes the IR
//! image (`<side>.pgm`) and the line-removed image for r = 3, 5, 8 (`<side>_lines<r>.pgm`), times
//! the line removal, and prints the dots found with the detector's checks relaxed singly and in
//! combinations (the base is the 1280-wide scaling with line removal r = 3).
//!
//! `cargo run --release -p scancraft-driver-revopoint --example marker_probe -- <rec.bin> <calibration dir> <frame> <out dir>`
//!
//! Env `SIDE=right` probes the right image instead of the left.

use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
use scancraft_markers::detect::{detect_markers, remove_thin_lines, DetectorConfig};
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

fn pgm(path: &Path, data: &[u8], w: usize, h: usize) {
    let mut out = format!("P5\n{w} {h}\n255\n").into_bytes();
    out.extend_from_slice(&data[..w * h]);
    std::fs::write(path, out).expect("write pgm");
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let main = std::fs::File::open(&args[1]).expect("recording");
    let calibration = scancraft_driver_revopoint::offline::calibration_from_files(&calibration_files(Path::new(&args[2]))).expect("calibration");
    let want: usize = args[3].parse().expect("frame");
    let out = Path::new(&args[4]);
    std::fs::create_dir_all(out).unwrap();
    let config = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker, ..ScanConfig::default() };
    let mut n = 0usize;
    scancraft_driver_revopoint::offline::decode_recording(&config, Arc::new(calibration), main, None::<std::fs::File>, |frame| {
        n += 1;
        if n < want {
            return true;
        }
        let ir = frame.ir.as_ref().expect("ir");
        let side = if std::env::var("SIDE").as_deref() == Ok("right") { "right" } else { "left" };
        let img = if side == "right" { ir.right.as_ref().expect("right") } else { &ir.left };
        let (w, h) = (img.width as usize, img.height as usize);
        println!("frame {n}, {side} {w}x{h}, rectified {}", ir.rectified);
        pgm(&out.join(format!("{side}.pgm")), &img.data, w, h);
        for r in [3usize, 5, 8] {
            pgm(&out.join(format!("{side}_lines{r}.pgm")), &remove_thin_lines(&img.data[..w * h], w, h, r).cleaned, w, h);
        }
        for (name, f) in [
            ("grey_opening", &(|| drop(scancraft_markers::detect::grey_opening(&img.data, w, h, 3))) as &dyn Fn()),
            ("remove_thin_lines", &|| drop(remove_thin_lines(&img.data[..w * h], w, h, 3))),
        ] {
            let t = std::time::Instant::now();
            for _ in 0..20 {
                f();
            }
            println!("{name}: {:.2} ms per image", t.elapsed().as_secs_f64() * 1000.0 / 20.0);
        }
        let scale = (w as f32 / 640.0).max(1.0);
        let mut base = DetectorConfig::default();
        base.min_area = (base.min_area as f32 * scale * scale) as usize;
        base.max_area = (base.max_area as f32 * scale * scale) as usize;
        base.background_radius = (base.background_radius as f32 * scale) as usize;
        base.suppress_lines_px = 3;
        let variants: Vec<(&str, DetectorConfig)> = vec![
            ("base (lines 3)", base.clone()),
            ("no line removal", DetectorConfig { suppress_lines_px: 0, ..base.clone() }),
            ("lines 5", DetectorConfig { suppress_lines_px: 5, ..base.clone() }),
            ("lines 8", DetectorConfig { suppress_lines_px: 8, ..base.clone() }),
            ("min_peak 20", DetectorConfig { min_peak: 20, ..base.clone() }),
            ("min_contrast 15", DetectorConfig { min_contrast: 15.0, ..base.clone() }),
            ("min_fill 0.3", DetectorConfig { min_fill: 0.3, ..base.clone() }),
            ("max_elong 10", DetectorConfig { max_elongation: 10.0, ..base.clone() }),
            ("bright_ring 0.5", DetectorConfig { max_bright_ring: 0.5, ..base.clone() }),
            ("area 1..1e6", DetectorConfig { min_area: 1, max_area: 1_000_000, ..base.clone() }),
            ("bg radius 80", DetectorConfig { background_radius: 80, ..base.clone() }),
            ("peak+contrast", DetectorConfig { min_peak: 25, min_contrast: 15.0, ..base.clone() }),
            ("peak+contr+ring", DetectorConfig { min_peak: 25, min_contrast: 15.0, max_bright_ring: 0.5, ..base.clone() }),
            ("p+c+ring.15", DetectorConfig { min_peak: 25, min_contrast: 15.0, max_bright_ring: 0.15, ..base.clone() }),
            ("p+c+r+fill", DetectorConfig { min_peak: 25, min_contrast: 15.0, max_bright_ring: 0.5, min_fill: 0.3, ..base.clone() }),
            ("p+c+r+elong", DetectorConfig { min_peak: 25, min_contrast: 15.0, max_bright_ring: 0.5, max_elongation: 10.0, ..base.clone() }),
            ("p+c+r no lines", DetectorConfig { min_peak: 25, min_contrast: 15.0, max_bright_ring: 0.5, suppress_lines_px: 0, ..base.clone() }),
            ("pc+elong4", DetectorConfig { min_peak: 25, min_contrast: 15.0, max_elongation: 4.0, ..base.clone() }),
            ("pc+elong5", DetectorConfig { min_peak: 25, min_contrast: 15.0, max_elongation: 5.0, ..base.clone() }),
            ("pc+fill.5", DetectorConfig { min_peak: 25, min_contrast: 15.0, min_fill: 0.5, ..base.clone() }),
            ("pc+e5+f.5", DetectorConfig { min_peak: 25, min_contrast: 15.0, max_elongation: 5.0, min_fill: 0.5, ..base.clone() }),
            (
                "all relaxed",
                DetectorConfig {
                    min_peak: 20,
                    min_contrast: 15.0,
                    min_fill: 0.3,
                    max_elongation: 10.0,
                    max_bright_ring: 0.5,
                    min_area: 1,
                    max_area: 1_000_000,
                    ..base.clone()
                },
            ),
        ];
        for (name, c) in variants {
            let t = std::time::Instant::now();
            let dots = detect_markers(img, &c);
            let ms = t.elapsed().as_secs_f64() * 1000.0;
            let name = format!("{name} {ms:.0}ms");
            let list: Vec<String> = dots.iter().take(60).map(|d| format!("({:.0},{:.0} a{:.0} p{:.0} c{:.0})", d.x, d.y, d.area, d.peak, d.contrast)).collect();
            println!("{name:16} {:3} dots: {}", dots.len(), list.join(" "));
        }
        false
    })
    .expect("replay");
    if n < want {
        eprintln!("the recording has only {n} frames");
    }
}
