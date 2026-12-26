//! Offline look at a recorded Hybrid HD pass: how bright each pixel was and which matching rule
//! dropped it. Writes every `STEP`th frame's planes for a script to compare:
//! `hybrid_dark <pass folder> <out_dir> [step] [first] [count]`
//!
//! Per frame `NNNN.bin`: u32 width, height, then left speckle (u8), left fringe mean (f32), left
//! fringe modulation (f32), and depth (f32 mm, 0 = none) for the app's settings, for lower
//! thresholds and for speckle only. The recording and every output stay outside the repository.

use scancraft_driver::{LightSource, ObjectType, ScanConfig, TrackingMode};
use scancraft_driver_revopoint::{offline, DeviceCalibration, StereoCalibration};
use scancraft_hybrid::{hybrid_depth, phase::PhaseMap, HybridParams};
use std::io::Write;
use std::sync::Arc;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let pass = std::path::PathBuf::from(a.get(1).expect("usage: hybrid_dark <pass folder> <out_dir> [step] [first] [count]"));
    let out = std::path::PathBuf::from(a.get(2).expect("out_dir"));
    let n = |i: usize, d: usize| a.get(i).and_then(|v| v.parse().ok()).unwrap_or(d);
    let (step, first, count) = (n(3, 50), n(4, 60), n(5, 20));
    std::fs::create_dir_all(&out).unwrap();
    let yaml = std::fs::read_to_string(pass.join("calibration/camparam.yaml")).unwrap();
    let cal = Arc::new(DeviceCalibration::new(StereoCalibration::parse(&yaml).expect("calibration")));
    let config = ScanConfig { light: LightSource::HybridHd, tracking: TrackingMode::Feature, object: ObjectType::General, ..ScanConfig::default() };
    let app = HybridParams { min_mm: 200.0, max_mm: 600.0, ..HybridParams::default() };
    let low = HybridParams { min_modulation: 1.5, min_texture: 1.0, ..app.clone() };
    let main = std::io::BufReader::new(std::fs::File::open(pass.join("raw.bin")).unwrap());
    let (mut i, mut done) = (0usize, 0usize);
    let r = offline::decode_recording(&config, cal, main, None::<std::io::Empty>, |f| {
        i += 1;
        if i < first || (i - first) % step != 0 {
            return true;
        }
        let ir = f.ir.as_ref().unwrap();
        let (rig, right) = (ir.rig.as_ref().unwrap(), ir.right.as_ref().unwrap());
        let (w, h) = (ir.left.width, ir.left.height);
        let mut file = std::io::BufWriter::new(std::fs::File::create(out.join(format!("{i:04}.bin"))).unwrap());
        file.write_all(&w.to_le_bytes()).unwrap();
        file.write_all(&h.to_le_bytes()).unwrap();
        file.write_all(&ir.left.data).unwrap();
        let px = (w * h) as usize;
        let mut floats = |v: &mut dyn Iterator<Item = f32>| v.for_each(|x| file.write_all(&x.to_le_bytes()).unwrap());
        match f.fringes.as_ref() {
            Some(fr) => {
                floats(&mut (0..px).map(|k| fr.left.iter().map(|p| p.data[k] as f32).sum::<f32>() / fr.left.len() as f32));
                let m = PhaseMap::from_images(&fr.left).unwrap();
                floats(&mut m.modulation.iter().copied());
            }
            None => floats(&mut std::iter::repeat_n(0.0, 2 * px)),
        }
        for d in [
            hybrid_depth(&ir.left, right, f.fringes.as_ref(), rig, &app),
            hybrid_depth(&ir.left, right, f.fringes.as_ref(), rig, &low),
            hybrid_depth(&ir.left, right, None, rig, &low),
        ] {
            floats(&mut d.data.iter().map(|&v| v as f32 * d.scale_mm));
        }
        println!("frame {i} at {} ms, fringes {}", f.timestamp_ms, f.fringes.is_some());
        done += 1;
        done < count
    });
    println!("{done} frames written, {r:?}");
}
