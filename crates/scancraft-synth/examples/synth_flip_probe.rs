//! Where the same-facing disagreement of the true placement of a turned-over plate comes from:
//! pairs of the truth-refined placement split into faces (normal along the part's z) and side
//! walls (edges, slots, holes), with their residual spread.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_flip_probe -- <data dir> <scene>
//! ```

use scancraft_align::cloud::{downsample, downsample_to, Index};
use scancraft_synth::app_pipeline as app;
use scancraft_synth::Truth;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (data, scene) = (&args[0], &args[1]);
    let dir = std::path::Path::new(data).join(scene);
    let truth = Truth::load(&dir).unwrap();
    let passes = app::load_passes(&dir, &truth).unwrap();
    let isolations: Vec<app::Isolation> = passes
        .iter()
        .map(|p| {
            let l = p.labels.as_ref().unwrap();
            let object: Vec<bool> = l.iter().map(|v| *v != scancraft_synth::write::LABEL_TABLE).collect();
            let kept = object.iter().filter(|o| **o).count();
            app::Isolation { object, support: None, kept, fallback: false, seconds: 0.0 }
        })
        .collect();
    let poses: Vec<_> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
    let placed = app::place(&passes, &isolations, &poses, false);
    let mut moving = placed[1].clone();
    moving.transform = scancraft_core::Transform::default();
    let (source, target) = app::align_clouds(&moving, &placed[0]);
    let refined = scancraft_align::global::refine_fine(&source, &target, poses[1], 1.0);
    let t = refined.transform;
    let (src, fine) = downsample_to(&source.points, 1.0, 60_000);
    let tgt = downsample(&target.points, fine);
    let index = Index::new(tgt.iter().map(|p| p.0).collect());
    let m = t.to_mat4();
    let mut rows: Vec<(f32, bool, f32)> = Vec::new(); // residual, is_face, position z
    for &(p, n) in &src {
        let pw = m.transform_point3(p);
        let nw = t.rotation * n;
        let Some((d, i)) = index.nearest(pw) else { continue };
        let (q, nt) = tgt[i];
        if d <= 1.5f32 * 1.5 && nw.dot(nt) > 0.5 {
            rows.push((nt.dot(pw - q).abs(), nt.z.abs() > 0.7, pw.z));
        }
    }
    for (label, face) in [("faces", true), ("sides", false)] {
        let mut r: Vec<f32> = rows.iter().filter(|x| x.1 == face).map(|x| x.0).collect();
        r.sort_by(f32::total_cmp);
        if r.is_empty() {
            continue;
        }
        let q = |f: f32| r[((r.len() - 1) as f32 * f) as usize];
        let beyond = |t: f32| r.iter().filter(|&&v| v > t).count() as f32 / r.len() as f32;
        println!("{label}: {} pairs, median {:.3}, p90 {:.3}, p99 {:.3}; beyond 0.15 {:.3}, 0.3 {:.3}", r.len(), q(0.5), q(0.9), q(0.99), beyond(0.15), beyond(0.3));
    }
    println!("truth-refined rotation error vs truth: {:.3} deg", scancraft_align::rotation_angle(t.rotation, poses[1].rotation).to_degrees());
}
