//! Wall-clock time of Align Pass (`align_robust`) and Align All (`align_all`) with and without the
//! thin-wall search, on a partial overlap of a solid part, a turntable-like project, thin sheets
//! and (with `SCANCRAFT_ALIGN_DATA`) the real Revo shell scans: the table of
//! `docs/reports/2026-12-15-thin-wall-align.md` section 8. Uses only API that the first version of
//! the wall search had too, so the same file runs on the earlier commit.
//!
//! ```text
//! SCANCRAFT_ALIGN_DATA=<list> cargo test --release -p scancraft-align --test wall_timing -- --ignored --nocapture
//! ```

#[allow(dead_code)]
#[path = "../examples/merge_ply.rs"]
mod merge_ply;

use glam::{Quat, Vec3};
use merge_ply::load_scan;
use scancraft_align::synthetic::{object, pass, ring, thin_sheet_passes, SheetKind};
use scancraft_align::{align_all, align_robust, rigid, GraphConfig, PassCloud, RobustConfig};
use scancraft_core::Transform;

fn secs<T>(f: impl FnOnce() -> T) -> (T, f32) {
    let t = std::time::Instant::now();
    let v = f();
    (v, t.elapsed().as_secs_f32())
}

fn robust_cases(name: &str, moving: &PassCloud, reference: &PassCloud) {
    let (with, t_with) = secs(|| align_robust(moving, reference, &RobustConfig::default()));
    let (without, t_without) = secs(|| align_robust(moving, reference, &RobustConfig { thin_wall: None, ..RobustConfig::default() }));
    let describe = |r: &Result<scancraft_align::RobustAlignment, scancraft_align::AlignError>| r.as_ref().map(|r| format!("{:?}{} wall {}", r.verdict(), if r.consistent { "" } else { " (inconsistent)" }, r.best.through_wall.is_some())).unwrap_or_else(|e| e.to_string());
    eprintln!("TIMING align pass | {name} | {t_with:.0} s | {t_without:.0} s | {} | {}", describe(&with), describe(&without));
}

fn all_cases(name: &str, passes: &[PassCloud]) {
    let (with, t_with) = secs(|| align_all(passes, 0, &GraphConfig::default()));
    let off = GraphConfig { robust: RobustConfig { thin_wall: None, ..RobustConfig::default() }, ..GraphConfig::default() };
    let (without, t_without) = secs(|| align_all(passes, 0, &off));
    let walls = |g: &scancraft_align::GraphResult| g.edges.iter().filter(|e| e.through_wall.is_some()).count();
    eprintln!("TIMING align all | {name} | {t_with:.0} s | {t_without:.0} s | connected {} wall edges {} | connected {} wall edges {}", with.connected(), walls(&with), without.connected(), walls(&without));
}

/// The solid test part seen from one side by passes turned `step` radians apart (a turntable).
fn turntable(count: usize, step: f32, span: f32) -> Vec<PassCloud> {
    turntable_dense(count, step, span, 3.0, 1.5)
}

/// The same with the part sampled `spacing` apart and the passes thinned to `pitch` (real passes
/// have 50-100 k points; 1.0 / 0.8 gives about that).
fn turntable_dense(count: usize, step: f32, span: f32, spacing: f32, pitch: f32) -> Vec<PassCloud> {
    let part = object(spacing);
    (0..count)
        .map(|k| {
            let pose = rigid(Quat::from_rotation_z(step * k as f32), Vec3::ZERO);
            let target = pose.transform_point3(Vec3::ZERO);
            let mut views = ring(target, 0.8, 0.0, span, 6, 340.0);
            views.extend(ring(target, 0.3, 0.0, span, 6, 340.0));
            pass(&part, &pose, &views, 0.08, pitch, 5 + k as u64)
        })
        .collect()
}

#[test]
#[ignore = "timing table, minutes"]
fn wall_timing() {
    eprintln!("TIMING kind | case | with wall search | without | result with | result without");
    let passes = turntable(2, 2.0, 1.2);
    robust_cases("solid part, partial overlap (Good, 0.56 of the pass)", &passes[1], &passes[0]);
    all_cases("turntable, 5 passes 40 degrees apart (partial overlaps)", &turntable(5, 0.7, 1.2));
    all_cases("turntable, 4 passes 80 degrees apart", &turntable(4, 1.4, 1.2));
    for (kind, wall) in [(SheetKind::VFold, 2.0), (SheetKind::VFold, 3.7), (SheetKind::VFold, 6.0), (SheetKind::Dome, 3.7)] {
        let (top, bottom, _) = thin_sheet_passes(kind, wall, 0.06, 4.0, 11);
        robust_cases(&format!("{kind:?} sheet {wall} mm, bottom -> top"), &bottom, &top);
    }
    let (top_a, bottom_a, _) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 11);
    let (top_b, bottom_b, _) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 13);
    all_cases("V fold sheet, two tops and two bottoms", &[top_a, top_b, bottom_a, bottom_b]);
    if let Some(root) = std::env::var_os("SCANCRAFT_ALIGN_DATA") {
        let text = std::fs::read_to_string(&root).expect("list");
        let base = std::path::Path::new(&root).parent().expect("dir").to_path_buf();
        let files: std::collections::HashMap<String, std::path::PathBuf> = text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')).filter_map(|l| l.split_once('=')).map(|(k, v)| (k.trim().to_string(), base.join(v.trim()))).collect();
        let scan = |k: &str| load_scan(&files[k], k, false).expect("scan").pass;
        let (s1, s2, s3) = (scan("S1"), scan("S2"), scan("S3"));
        robust_cases("real S2 -> S1 (inside onto outside, rim only)", &s2, &s1);
        robust_cases("real S3 -> S1", &s3, &s1);
        robust_cases("real S3 -> S2", &s3, &s2);
        all_cases("real S1, S2, S3", &[s1, s2, s3]);
    }
    let _ = Transform::default();
}

/// Passes of real size (tens of thousands of points) with a Good, consistent partial overlap: the
/// case where the wall search used to cost minutes for the same result.
#[test]
#[ignore = "timing table, minutes"]
fn wall_timing_dense_partial_overlap() {
    eprintln!("TIMING kind | case | with wall search | without | result with | result without");
    let passes = turntable_dense(2, 2.8, 1.2, 1.0, 0.8);
    eprintln!("TIMING points per pass: {} and {}", passes[0].points.len(), passes[1].points.len());
    robust_cases("dense solid part, partial overlap", &passes[1], &passes[0]);
    all_cases("dense turntable, 5 passes 40 degrees apart", &turntable_dense(5, 0.7, 1.2, 1.0, 0.8));
}
