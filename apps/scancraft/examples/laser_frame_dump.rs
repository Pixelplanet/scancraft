//! Diagnostic: writes the raw left IR image of one frame of a recorded laser pass as PGM plus its
//! detected line chains (raw pixel samples are not kept, so rectified samples) as CSV.
//!
//! `cargo run --release -p scancraft --example laser_frame_dump -- <pass dir> <frame number> <out prefix>`

use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let pass = PathBuf::from(&args[1]);
    let want: usize = args[2].parse().unwrap();
    let out = &args[3];
    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());
    let lines = scancraft_laser::LaserLineDepth::without_cache(scancraft_laser::Pattern::Cross);
    let mut idx = 0usize;
    let main = std::fs::File::open(pass.join("raw.bin")).unwrap();
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        idx += 1;
        if idx < want {
            return true;
        }
        let ir = frame.ir.as_ref().unwrap();
        for (name, img) in [("left", Some(&ir.left)), ("right", ir.right.as_ref())] {
            let Some(img) = img else { continue };
            let mut f = std::fs::File::create(format!("{out}-{name}.pgm")).unwrap();
            write!(f, "P5\n{} {}\n255\n", img.width, img.height).unwrap();
            f.write_all(&img.data).unwrap();
        }
        let fl = lines.candidates(&frame).unwrap();
        let mut f = std::fs::File::create(format!("{out}-chains.csv")).unwrap();
        writeln!(f, "side,chain,slope,u,v").unwrap();
        for (side, chains) in [("L", &fl.left), ("R", &fl.right)] {
            for (i, c) in chains.iter().enumerate() {
                for &(u, v) in &c.points {
                    writeln!(f, "{side},{i},{:.3},{u:.1},{v:.1}", c.slope).unwrap();
                }
            }
        }
        println!("frame {idx}: {}x{} rectified={} ; {} left chains, {} right, {} candidates", ir.left.width, ir.left.height, ir.rectified, fl.left.len(), fl.right.len(), fl.candidates.len());
        false
    })
    .unwrap();
}
