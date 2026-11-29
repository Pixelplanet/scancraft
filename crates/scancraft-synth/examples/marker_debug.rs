//! Marker sites of one scene, step by step: which listed markers the app keeps, the cut radius
//! after widening, the annulus coverage and what the fill did, for Reconstruct's preparation.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example marker_debug -- <scene dir> [site filter]
//! ```

use std::path::Path;

use glam::Vec3;
use scancraft_core::PointCloud;
use scancraft_synth::app_pipeline as app;
use scancraft_synth::write::{Truth, LABEL_TABLE};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pos: Vec<&String> = args.iter().filter(|a| !a.starts_with("--")).collect();
    let dir = Path::new(pos.first().expect("scene dir"));
    let filter = pos.get(1).map(|s| s.as_str()).unwrap_or("");
    let truth = Truth::load(dir).expect("truth");
    let passes = app::load_passes(dir, &truth).expect("passes");
    let isolations: Vec<app::Isolation> = passes
        .iter()
        .map(|p| {
            let l = p.labels.as_ref().expect("labels");
            let object: Vec<bool> = l.iter().map(|v| *v != LABEL_TABLE).collect();
            let kept = object.iter().filter(|o| **o).count();
            app::Isolation { object, support: None, kept, fallback: false, seconds: 0.0 }
        })
        .collect();
    let poses: Vec<_> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
    let placed = app::place(&passes, &isolations, &poses, false);
    let merged = PointCloud::from_points(app::merge(&placed).points);
    let markers = app::listed_markers(&placed);
    println!("{} merged points, {} listed markers kept of {}", merged.len(), markers.len(), passes.iter().map(|p| p.markers.len()).sum::<usize>());
    let cfg = scancraft_mesh::PrepareConfig::default();
    let (prepared, rep) = scancraft_mesh::prepare_points(&merged, &markers, &cfg);
    // The fill points are the last ones of the prepared cloud (no point had an unusable normal).
    let fills: Vec<Vec3> = prepared.points[prepared.len() - rep.marker_fill_points..].iter().map(|p| Vec3::from(p.position)).collect();
    for (s, o) in rep.marker_sites.iter().zip(&rep.marker_outcomes) {
        if !s.id.contains(filter) {
            continue;
        }
        println!(
            "{:14} r_cut {:5.2} cut {:5} ann {:5} sectors {} fill {:5} rms {:.3} | {}",
            s.id,
            cfg.markers.cut_radius_mm.max(s.radius_mm + 1.0),
            o.cut_points,
            o.annulus_points,
            o.sectors_covered,
            o.fill_points,
            o.annulus_rms_mm,
            o.fill
        );
        let dev = |lo: f32, hi: f32| {
            let d: Vec<f64> = fills.iter().filter(|p| (p.distance(s.center)) >= lo && p.distance(s.center) < hi).map(|p| truth.part.sdf(p.as_dvec3())).collect();
            if d.is_empty() { "-".to_string() } else { format!("{:+.3} (max {:.3}, n {})", d.iter().sum::<f64>() / d.len() as f64, d.iter().fold(0f64, |m, x| m.max(x.abs())), d.len()) }
        };
        println!("               fill dev from truth: r<2 {} | 2-5 {} | 5-cut {}", dev(0.0, 2.0), dev(2.0, 5.0), dev(5.0, 12.0));
        // radial occupancy of the merged cloud round the site (points within 1.5 mm of its plane)
        let c = s.center;
        let n = s.normal;
        let mut ring = vec![0usize; 16];
        for p in &merged.points {
            let d = Vec3::from(p.position) - c;
            let h = d.dot(n);
            let r = (d - n * h).length();
            if h.abs() < 3.0 && r < 16.0 {
                ring[r as usize] += 1;
            }
        }
        let area = |k: usize| std::f32::consts::PI * (((k + 1) * (k + 1)) as f32 - (k * k) as f32);
        println!("               pts/mm2 by r (1 mm): {}", ring.iter().enumerate().map(|(k, c)| format!("{:.1}", *c as f32 / area(k))).collect::<Vec<_>>().join(" "));
    }
}
