//! Prints the decoded factory laser model `metroExtra.bin` and measures it against the scanner's
//! own calibration images (`laserPlane/chkD0`, `chkD1`).
//!
//! `cargo run -p scancraft-driver-revopoint --example metro_extra -- <calib_root>`
//!
//! `<calib_root>` is a folder like Revo Scan's `BLUE` calibration folder: it holds
//! `camparam/{camparam.yaml,mapparamL.bin,mapparamR.bin,metroExtra.bin}` and (optionally)
//! `laserPlane/chkD{0,1}/Image{L,R}0.bmp` and `scancraft_planes_48.json`.
//!
//! The tool never prints the serial number.
//!
//! This is a research/verification tool: nothing in the live app uses it yet.

use scancraft_driver_revopoint::calibration::BlueCalibration;
use scancraft_laser::chains;
use scancraft_laser::metro::MetroModel;
use scancraft_laser::planes::LaserPlaneSet;
use scancraft_laser::steger::{self, StegerParams};
use scancraft_laser::stereo::Rectified;
use std::path::{Path, PathBuf};

fn read(root: &Path, name: &str) -> Result<Vec<u8>, String> {
    let p = root.join(name);
    std::fs::read(&p).map_err(|e| format!("{}: {e}", p.display()))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let root = PathBuf::from(args.get(1).map(String::as_str).unwrap_or("."));
    if let Err(e) = run(&root) {
        eprintln!("metro_extra: {e}");
        std::process::exit(2);
    }
}

fn run(root: &Path) -> Result<(), String> {
    // Calibration files live in `camparam/` in Revo's folder, or directly in the given folder.
    let calib_dir = if root.join("camparam").join("metroExtra.bin").exists() {
        root.join("camparam")
    } else {
        root.to_path_buf()
    };
    let yaml = String::from_utf8(read(&calib_dir, "camparam.yaml")?)
        .map_err(|_| "camparam.yaml is not text")?;
    let blue = BlueCalibration::parse(
        &yaml,
        &read(&calib_dir, "mapparamL.bin")?,
        &read(&calib_dir, "mapparamR.bin")?,
        read(&calib_dir, "metroExtra.bin")?,
    )?;

    let model = MetroModel::parse(&blue.metro_extra).map_err(|e| e.to_string())?;
    println!(
        "metroExtra.bin: {} bytes, timestamp {}, version 0x{:08x}, serial field {}",
        blue.metro_extra.len(),
        model.timestamp,
        model.version,
        if model.has_serial() {
            "present (not printed)"
        } else {
            "blank"
        }
    );
    for (d, section) in model.sections.iter().enumerate() {
        println!(
            "direction {d}: {} blocks, header {:02x?}",
            section.blocks.len(),
            section.header
        );
        if let Some(b) = section.blocks.first() {
            println!(
                "  line 0, band 0: v {:.1}..{:.1}, right←left c = {:?}",
                b.right_from_left[0].v0, b.right_from_left[0].v1, b.right_from_left[0].c
            );
            println!(
                "  line 0, band 0: left←right c = {:?}",
                b.left_from_right[0].c
            );
            println!("  line 0 anchors {:?}", b.anchors);
        }
    }
    if let Some(s) = &model.single {
        println!("single line (direction 2): left plane fitted {:?}", s.left);
        println!(
            "                            right plane fitted {:?}",
            s.right
        );
    }

    // Planes from the model, and their agreement with the reference set if present.
    let rig = Rectified::from_rig(&blue.rig());
    let planes = model.planes(&rig);
    if let Ok(out) = std::env::var("PLANES_OUT") {
        std::fs::write(&out, serde_json::to_string_pretty(&LaserPlaneSet { planes: planes.clone() }).unwrap()).unwrap();
        println!("planes written to {out}");
    }
    println!("\nplanes from the model (one per line, rectified blue left optical frame):");
    for (i, p) in planes.iter().enumerate() {
        let (d, l) = (i / 15, i % 15);
        println!(
            "  dir {d} line {l:2}: n = ({:+.3}, {:+.3}, {:+.3})  offset {:6.2} mm  family {:+}",
            p.normal[0], p.normal[1], p.normal[2], p.offset, p.family
        );
    }
    let reference = root.join("scancraft_planes_48.json");
    if let Ok(text) = std::fs::read_to_string(&reference) {
        match serde_json::from_str::<LaserPlaneSet>(&text) {
            Ok(set) => {
                let mut angles = Vec::new();
                let mut offsets = Vec::new();
                for p in &planes {
                    let n = glam::Vec3::from(p.normal);
                    let mut best: Option<(f32, f32, f32)> = None;
                    for q in &set.planes {
                        let a = n
                            .dot(glam::Vec3::from(q.normal))
                            .abs()
                            .min(1.0)
                            .acos()
                            .to_degrees();
                        let doff = (p.offset.abs() - q.offset.abs()).abs();
                        if best.map_or(true, |b| a + doff < b.0 + b.1) {
                            best = Some((a, doff, q.offset));
                        }
                    }
                    if let Some((a, doff, _)) = best {
                        angles.push(a);
                        offsets.push(doff);
                    }
                }
                angles.sort_by(f32::total_cmp);
                offsets.sort_by(f32::total_cmp);
                let med = |v: &[f32]| v.get(v.len() / 2).copied().unwrap_or(f32::NAN);
                let max = |v: &[f32]| v.iter().copied().fold(0.0f32, f32::max);
                println!(
                    "\nagreement with {} reference planes: normal median {:.2}° (max {:.2}°), \
                    offset median {:.2} mm (max {:.2} mm) over {} planes",
                    set.planes.len(),
                    med(&angles),
                    max(&angles),
                    med(&offsets),
                    max(&offsets),
                    angles.len()
                );
            }
            Err(e) => println!("\n(ignoring {}: {e})", reference.display()),
        }
    }

    // Residuals against the scanner's calibration images, if they are there.
    for (d, name) in [(0usize, "chkD0"), (1, "chkD1")] {
        let dir = root.join("laserPlane").join(name);
        let Some(section) = model.sections.get(d) else {
            continue;
        };
        for imgi in 0..3usize {
            let left_path = dir.join(format!("ImageL{imgi}.bmp"));
            if !left_path.exists() {
                continue;
            }
            let verbose = imgi == 0;
            let left = load_image(&left_path)?;
            let right = load_image(&dir.join(format!("ImageR{imgi}.bmp")))?;
            let (w, h) = (left.width() as usize, left.height() as usize);
            let params = StegerParams::default();
            let lp = steger::extract(left.as_raw(), w, h, &params, 0);
            let rp = steger::extract(right.as_raw(), w, h, &params, 0);
            let lc = chains::link(&lp, w, h, Some(&blue.rectification.left), 2.0, 25);
            let rc = chains::link(&rp, w, h, Some(&blue.rectification.right), 2.0, 25);
            if verbose {
                println!(
                    "\n{} residuals ({name} image {imgi}: {} left / {} right chains, {} / {} centres)",
                    direction_label(d),
                    lc.len(),
                    rc.len(),
                    lp.len(),
                    rp.len()
                );
            }
            let mut all = Vec::new();
            let mut outliers = 0usize;
            for (ci, chain) in lc.iter().enumerate() {
                if chain.points.len() < 50 {
                    continue;
                }
                let mut best: Option<(f32, usize, usize, usize, f32)> = None; // median, line, right, n, as-stored median
                for (line, block) in section.blocks.iter().take(15).enumerate() {
                    for (ri, candidate) in rc.iter().enumerate() {
                        let mut refined = Vec::new();
                        let mut stored = Vec::new();
                        for &(u, v) in chain.points.iter().step_by(3) {
                            let Some(ur) = candidate.u_at(v, 6.0) else {
                                continue;
                            };
                            let Some(pred) = block.right_from_left_refined(u as f64, v as f64) else {
                                continue;
                            };
                            if !(-500.0..1600.0).contains(&pred) {
                                continue;
                            }
                            refined.push((pred as f32 - ur).abs());
                            stored.push((block.right_from_left(u as f64, v as f64) as f32 - ur).abs());
                        }
                        if refined.len() < 10 {
                            continue;
                        }
                        refined.sort_by(f32::total_cmp);
                        stored.sort_by(f32::total_cmp);
                        let median = refined[refined.len() / 2];
                        if best.map_or(true, |b| median < b.0) {
                            best = Some((median, line, ri, refined.len(), stored[stored.len() / 2]));
                        }
                    }
                }
                match best {
                    Some((median, line, _, n, stored)) if median < 3.0 => {
                        if verbose {
                            println!(
                                "  chain {ci:2} ({:3} pts): line {line:2}, {n:3} samples, refined median {median:.2} px (as-stored {stored:.2} px)",
                                chain.points.len()
                            );
                        }
                        all.push(median);
                    }
                    Some((median, ..)) => {
                        outliers += 1;
                        if verbose {
                            println!(
                                "  chain {ci:2} ({:3} pts): outlier, best median {median:.1} px",
                                chain.points.len()
                            );
                        }
                    }
                    None => {
                        outliers += 1;
                        if verbose {
                            println!("  chain {ci:2} ({:3} pts): no line fits", chain.points.len());
                        }
                    }
                }
            }
            all.sort_by(f32::total_cmp);
            if !all.is_empty() {
                println!(
                    "  {} image {imgi}: {} chains within 3 px, median {:.2} px, 90 % {:.2} px; {outliers} outliers",
                    direction_label(d),
                    all.len(),
                    all[all.len() / 2],
                    all[all.len() * 9 / 10]
                );
            }
        }
    }
    Ok(())
}

fn direction_label(d: usize) -> &'static str {
    [
        "cross-line direction 0",
        "cross-line direction 1",
        "direction 2",
    ][d.min(2)]
}

fn load_image(path: &Path) -> Result<image::GrayImage, String> {
    let img = image::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(img.to_luma8())
}
