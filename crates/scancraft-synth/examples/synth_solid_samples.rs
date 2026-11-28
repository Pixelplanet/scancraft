//! Make Solid's working samples of one scene (label isolation, passes at their true poses), for
//! looking at what the solve gets near a feature.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_solid_samples -- <scene dir> <out.ply> [--clean-input]
//! ```
//!
//! Writes the samples as a binary PLY with normals, `kind` (0 measured, 1 marker fill,
//! 2 completion, 3 hole fill), `scan` and `dev` (signed distance to the true part), in the part
//! frame, plus the solid itself beside it (`<out>.solid.ply`, vertex `dev`).

use std::io::Write as _;
use std::path::Path;

use glam::DVec3;
use scancraft_mesh::solid::PointKind;
use scancraft_synth::app_pipeline as app;
use scancraft_synth::run::write_dev_mesh;
use scancraft_synth::write::{Truth, LABEL_STRAY, LABEL_TABLE};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (Some(dir), Some(out)) = (args.first(), args.get(1)) else {
        eprintln!("usage: synth_solid_samples <scene dir> <out.ply> [--clean-input]");
        std::process::exit(2);
    };
    let clean = args.iter().any(|a| a == "--clean-input");
    let dir = Path::new(dir);
    let truth = Truth::load(dir).expect("truth.json");
    let passes = if clean {
        let mut scene = scancraft_synth::scenes::build(&truth.scene, &Default::default()).expect("scene in the catalogue");
        for p in &mut scene.passes {
            p.depth_bias_mm = 0.0;
            p.offset_mm = [0.0; 3];
            p.pose_error = scancraft_synth::sdf::Rigid::IDENTITY;
        }
        app::scan_in_memory(&scene)
    } else {
        app::load_passes(dir, &truth).expect("passes")
    };
    let isolations: Vec<app::Isolation> = passes
        .iter()
        .map(|p| {
            let l = p.labels.as_ref().expect("labels");
            let object: Vec<bool> = l.iter().map(|v| *v != LABEL_TABLE && !(clean && *v == LABEL_STRAY)).collect();
            let kept = object.iter().filter(|o| **o).count();
            app::Isolation { object, support: app::isolate(&p.points).support, kept, fallback: false, seconds: 0.0 }
        })
        .collect();
    let poses: Vec<_> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
    let placed = app::place(&passes, &isolations, &poses, false);
    let solid = app::make_solid(&placed).expect("make solid");
    let s = &solid.samples;
    let mut w = std::io::BufWriter::new(std::fs::File::create(out).expect("create"));
    write!(w, "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty float kind\nproperty float scan\nproperty float dev\nend_header\n", s.len()).unwrap();
    for p in s {
        let kind = match p.kind {
            PointKind::Measured => 0.0f32,
            PointKind::MarkerFill => 1.0,
            PointKind::Completion => 2.0,
            PointKind::HoleFill => 3.0,
        };
        let dev = truth.part.sdf(DVec3::from_array(p.position.to_array().map(f64::from))) as f32;
        for c in p.position.to_array().iter().chain(&p.normal.to_array()).chain(&[kind, p.scan as f32, dev]) {
            w.write_all(&c.to_le_bytes()).unwrap();
        }
    }
    w.flush().unwrap();
    write_dev_mesh(&Path::new(&format!("{out}.solid.ply")), &solid.mesh, &truth).expect("write the solid");
    eprintln!("{} samples, report: {}", s.len(), solid.report.to_json().lines().filter(|l| l.contains("dropped") || l.contains("completion") || l.contains("hole") || l.contains("chi") || l.contains("iso")).collect::<Vec<_>>().join(" "));
}
