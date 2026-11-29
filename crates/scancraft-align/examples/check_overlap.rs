//! Check Overlap on placed passes: how far their surfaces disagree where they cover the same
//! surface, per pair, per facing group (median offset, plane fit: shift and tilt), and the
//! correction that would remove it (proposed, never applied). See `scancraft_align::overlap`.
//!
//! ```text
//! check_overlap <scene folder | pass.ply ...> [options]
//!   --all            keep everything (default for a scene folder: drop the table and clutter
//!                    by the labels, as Plane Cut and Isolate Object leave a clean pass)
//!   --sample <mm>    grid the passes are thinned to (default 0.5)
//!   --write <dir>    write each pass's points with their offset as a PLY (`offset` property)
//! ```
//!
//! A scene folder is a `synth_scenes` folder (`truth.json`); its passes are placed at their true
//! poses, so the report shows the faults the scene was made with (printed beside it). PLY files
//! are taken to be in one frame already (pose = identity); the first is the reference.

use std::io::Write;
use std::path::{Path, PathBuf};

use glam::{Quat, Vec3};
use scancraft_align::overlap::{check_overlap, point_offsets, propose_correction, OverlapConfig, OverlapPass};
use scancraft_align::{rigid, Oriented};
use scancraft_core::Transform;

struct Pass {
    name: String,
    points: Vec<Oriented>,
    pose: Transform,
    /// What the scene says is wrong with it.
    fault: Option<String>,
}

fn load_ply(path: &Path, keep: Option<&[u8]>, drop_label: u8) -> Result<Vec<Oriented>, String> {
    let scan = scancraft_io::import_scan(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let cloud = scan.to_point_cloud();
    Ok(cloud
        .points
        .iter()
        .enumerate()
        .filter(|(i, _)| keep.is_none_or(|l| l.get(*i) != Some(&drop_label)))
        .map(|(_, p)| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero()))
        .filter(|(p, n)| p.is_finite() && n.length() > 0.5)
        .collect())
}

fn quat(v: &serde_json::Value) -> Quat {
    let a: Vec<f32> = v.as_array().map(|a| a.iter().filter_map(|x| x.as_f64()).map(|x| x as f32).collect()).unwrap_or_default();
    if a.len() == 4 { Quat::from_xyzw(a[0], a[1], a[2], a[3]) } else { Quat::IDENTITY }
}

fn vec3(v: &serde_json::Value) -> Vec3 {
    let a: Vec<f32> = v.as_array().map(|a| a.iter().filter_map(|x| x.as_f64()).map(|x| x as f32).collect()).unwrap_or_default();
    if a.len() == 3 { Vec3::new(a[0], a[1], a[2]) } else { Vec3::ZERO }
}

fn load_scene(dir: &Path, keep_all: bool) -> Result<Vec<Pass>, String> {
    let truth: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(dir.join("truth.json")).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    let mut out = Vec::new();
    for p in truth["passes"].as_array().ok_or("truth.json has no passes")? {
        let cloud = dir.join(p["cloud"].as_str().ok_or("no cloud")?);
        let labels = p["labels"].as_str().and_then(|l| std::fs::read(dir.join(l)).ok());
        // Labels: 0 part, 1 sticker, 2 table and clutter, 3 laser stray.
        let points = load_ply(&cloud, if keep_all { None } else { labels.as_deref() }, 2)?;
        let pose = rigid(quat(&p["pass_to_part"]["rotation"]), vec3(&p["pass_to_part"]["translation"]));
        let spec = &p["spec"];
        let err = &spec["pose_error"];
        let (rot, shift) = (quat(&err["rotation"]), vec3(&err["translation"]));
        let (axis, angle) = rot.to_axis_angle();
        let fault = format!(
            "depth bias {:.3} mm, offset {:?}, pose error {:.3} deg about ({:.2} {:.2} {:.2}) and {:?} mm",
            spec["depth_bias_mm"].as_f64().unwrap_or(0.0),
            spec["offset_mm"],
            angle.to_degrees(),
            axis.x,
            axis.y,
            axis.z,
            [shift.x, shift.y, shift.z]
        );
        out.push(Pass { name: p["name"].as_str().unwrap_or("pass").to_string(), points, pose, fault: Some(fault) });
    }
    Ok(out)
}

fn write_offsets(path: &Path, points: &[Oriented], pose: &Transform, offsets: &[Option<f32>]) -> std::io::Result<()> {
    let mut w = std::io::BufWriter::new(std::fs::File::create(path)?);
    write!(w, "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty float offset\nend_header\n", points.len())?;
    let m = pose.to_mat4();
    for ((p, n), o) in points.iter().zip(offsets) {
        let (p, n) = (m.transform_point3(*p), pose.rotation * *n);
        for v in [p.x, p.y, p.z, n.x, n.y, n.z, o.unwrap_or(f32::NAN)] {
            w.write_all(&v.to_le_bytes())?;
        }
    }
    w.flush()
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let flag_value = |name: &str| args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).cloned();
    let keep_all = args.iter().any(|a| a == "--all");
    let positional: Vec<&String> = args.iter().enumerate().filter(|(i, a)| !a.starts_with("--") && !(*i > 0 && matches!(args[i - 1].as_str(), "--sample" | "--write"))).map(|(_, a)| a).collect();
    if positional.is_empty() {
        eprintln!("usage: check_overlap <scene folder | pass.ply ...> [--all] [--sample <mm>] [--write <dir>]");
        std::process::exit(2);
    }
    let mut config = OverlapConfig::default();
    if let Some(s) = flag_value("--sample").and_then(|s| s.parse().ok()) {
        config.sample_mm = s;
    }
    let passes: Vec<Pass> = if positional.len() == 1 && PathBuf::from(positional[0]).join("truth.json").is_file() {
        load_scene(Path::new(positional[0]), keep_all).unwrap_or_else(|e| {
            eprintln!("{e}");
            std::process::exit(1)
        })
    } else {
        positional
            .iter()
            .map(|p| {
                let points = load_ply(Path::new(p), None, 255).unwrap_or_else(|e| {
                    eprintln!("{e}");
                    std::process::exit(1)
                });
                Pass { name: Path::new(p).file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default(), points, pose: Transform::default(), fault: None }
            })
            .collect()
    };
    let inputs: Vec<OverlapPass> = passes.iter().enumerate().map(|(i, p)| OverlapPass { points: &p.points, pose: p.pose, fixed: i == 0 }).collect();
    for (i, p) in passes.iter().enumerate() {
        println!("pass {i}: {} ({} points){}", p.name, p.points.len(), p.fault.as_ref().map(|f| format!("\n        scene fault: {f}")).unwrap_or_default());
    }
    let report = check_overlap(&inputs, &config);
    if report.pairs.is_empty() {
        println!("\nno two passes share same-facing surface");
    }
    for pair in &report.pairs {
        println!(
            "\npass {} over pass {}: {} samples, median {:+.3} mm; same-facing neighbour for {:.0} % of pass {}, {:.0} % of pass {}",
            pair.pass,
            pair.against,
            pair.samples,
            pair.median_mm,
            100.0 * pair.covered.0,
            pair.against,
            100.0 * pair.covered.1,
            pair.pass
        );
        for (k, g) in pair.groups.iter().enumerate() {
            println!(
                "  face {k}: normal ({:+.2} {:+.2} {:+.2}), {} samples, median {:+.3} mm (spread {:.3}); plane fit: shift {:+.3} mm at ({:+.1} {:+.1} {:+.1}), tilt {:.3} deg ± {:.3} about ({:+.2} {:+.2} {:+.2}) over {:.1} mm RMS radius, residual {:.3} mm{}",
                g.normal.x,
                g.normal.y,
                g.normal.z,
                g.samples,
                g.median_mm,
                g.spread_mm,
                g.shift_mm,
                g.centre.x,
                g.centre.y,
                g.centre.z,
                g.tilt_deg,
                g.tilt_sigma_deg,
                g.tilt_axis.x,
                g.tilt_axis.y,
                g.tilt_axis.z,
                g.extent_mm,
                g.rms_mm,
                if g.tilt_significant() { "" } else { "  (tilt not significant)" }
            );
        }
    }
    let proposal = propose_correction(&inputs, &config);
    println!("\ncorrection proposal (not applied): {} samples, offsets RMS {:.3} mm, median {:+.3} mm", proposal.samples, proposal.before_rms_mm, proposal.before_median_mm);
    if proposal.corrections.is_empty() {
        println!("  nothing to propose");
    }
    for c in &proposal.corrections {
        println!(
            "  pass {} ({}): {:?}, delta translation ({:+.3} {:+.3} {:+.3}) mm, rotation {:.3} deg, moves the pass {:.3} mm RMS",
            c.pass, passes[c.pass].name, c.kind, c.delta.translation.x, c.delta.translation.y, c.delta.translation.z, c.rotation_deg, c.displacement_mm
        );
    }
    if !proposal.corrections.is_empty() {
        println!("  expected residual RMS {:.3} mm, median {:+.3} mm (a shift alone: {:.3} mm)", proposal.expected_rms_mm, proposal.expected_median_mm, proposal.shift_rms_mm);
    }
    if let Some(dir) = flag_value("--write") {
        std::fs::create_dir_all(&dir).expect("create the out dir");
        let offsets = point_offsets(&inputs, &config);
        for (p, o) in passes.iter().zip(&offsets) {
            let path = Path::new(&dir).join(format!("{}-offsets.ply", p.name));
            write_offsets(&path, &p.points, &p.pose, o).expect("write the PLY");
            println!("wrote {}", path.display());
        }
    }
}
