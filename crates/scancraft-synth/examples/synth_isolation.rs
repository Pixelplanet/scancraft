//! Fast check of the automatic object isolation (`scancraft_fusion::segment_object`, what the
//! app's `isolation::mask_for` runs on a pass that was not cut and whose object was not set) on
//! passes that hold only the part, and a diagnosis of what it drops.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_isolation -- <data dir> <out dir> [filter,...]
//! ```
//!
//! Per pass of every scene (filter: comma-separated parts of scene names):
//!
//! - **part-only**: the pass reduced to the generator's labels 0 and 1 (part and its stickers), as
//!   a perfect Clean leaves it. Kept share of its points, whether the isolation says it is
//!   unsure, and what it dropped: support (points of the plane's band), below the band, above the
//!   band but not joined (pieces: count, largest, plane-like), and without any plane.
//! - **raw**: the pass as imported (table and clutter in), the share of part points kept and the
//!   table and clutter points kept (Before A of `synth_plane_cut`), so one run shows both sides.
//!
//! Output: `<out>/isolation.txt`.

use std::collections::HashMap;
use std::path::PathBuf;

use glam::Vec3;
use scancraft_core::Point3D;
use scancraft_fusion::{cell_components, principal_spread, segment_object_checked, SegmentConfig, SegmentLabel, Segmentation};
use scancraft_synth::app_pipeline;
use scancraft_synth::write::Truth;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (Some(data), Some(out)) = (args.first(), args.get(1)) else {
        eprintln!("usage: synth_isolation <data dir> <out dir> [filter,...]");
        std::process::exit(2);
    };
    let wanted: Vec<&str> = args.get(2).map(|s| s.split(',').filter(|s| !s.is_empty()).collect()).unwrap_or_default();
    let (data, out) = (PathBuf::from(data), PathBuf::from(out));
    std::fs::create_dir_all(&out).expect("create the out dir");
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(&data).expect("read the data dir").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
    scenes.sort();
    let mut text = String::from("Automatic object isolation on passes holding only the part, and on the raw passes\n");
    text.push_str("part-only: kept share of the pass (as the app's default keeps it: 100 % where fallback or whole_by_default); unsure; dropped = support band / below the band / above the band, not joined (pieces, largest, plane-like) / no plane\n");
    text.push_str("raw: part kept / table and clutter kept (of all their points)\n\n");
    text.push_str(&format!(
        "{:<28} {:>4} {:>8} {:>7} {:>11} | {:>7} {:>7} {:>7} {:>21} | {:>8} {:>8} {:>7} {:>11}\n",
        "scene", "pass", "part", "kept %", "unsure", "supp", "below", "other", "pieces/largest/flat", "raw part", "raw tbl", "raw kept", "unsure"
    ));
    let (mut worst, mut worst_name) = (100.0f64, String::new());
    for dir in scenes {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        if !wanted.is_empty() && !wanted.iter().any(|w| name.contains(w)) {
            continue;
        }
        let Ok(truth) = Truth::load(&dir) else { continue };
        let Ok(passes) = app_pipeline::load_passes(&dir, &truth) else { continue };
        // The `align_*` scenes clip a pass to a partial view on purpose, so their part-only share
        // says nothing about isolation and must not become the headline "lowest" (it did: a 30.6 %
        // rim band replaced the 100 % of the scenes that hold the whole part).
        let partial = truth.tags.iter().any(|t| t == "align_place" || t == "align_refuse" || t == "align_unconfirmed");
        for p in &passes {
            let Some(labels) = p.labels.as_ref() else { continue };
            let part: Vec<Point3D> = p.points.iter().zip(labels).filter(|(_, l)| **l <= 1).map(|(q, _)| *q).collect();
            let (seg, unsure, part_ev) = run(&part);
            let kept = seg.count(SegmentLabel::Object);
            let share = 100.0 * kept as f64 / part.len().max(1) as f64;
            let d = diagnose(&part, &seg);
            // The app takes everything when hardly anything is kept, and keeps a pass whole when a
            // doubtful plane (OnlyThePlane, PlateEdge) would take most of it (`whole_by_default`).
            let fell_back = kept < 200 || (kept as f32) < 0.05 * part.len() as f32 || whole_by_default(&unsure, kept, part.len());
            let share = if fell_back { 100.0 } else { share };
            if share < worst && !partial {
                (worst, worst_name) = (share, format!("{name} pass {}", p.id));
            }
            let (raw_part, raw_table, raw_unsure, raw_ev, raw_share) = {
                let (seg, unsure, ev) = run(&p.points);
                let count = |f: &dyn Fn(u8) -> bool| {
                    let total = labels.iter().filter(|l| f(**l)).count().max(1);
                    let kept = labels.iter().zip(&seg.labels).filter(|(l, s)| f(**l) && **s == SegmentLabel::Object).count();
                    (kept, total)
                };
                let (pk, pt) = count(&|l| l <= 1);
                let (tk, tt) = count(&|l| l == 2);
                let raw_kept = seg.count(SegmentLabel::Object);
                let whole = whole_by_default(&unsure, raw_kept, p.points.len());
                let (pk, tk) = if whole { (pt, tt) } else { (pk, tk) };
                (format!("{pk}/{pt}"), format!("{tk}/{tt}"), unsure, ev, if whole { 100.0 } else { 100.0 * raw_kept as f64 / p.points.len().max(1) as f64 })
            };
            let line = format!(
                "{:<28} {:>4} {:>8} {:>6.1}% {:>11} | {:>7} {:>7} {:>7} {:>21} | {:>8} {:>8} {:>6.1}% {:>11}\n",
                name,
                p.id,
                part.len(),
                share,
                unsure.as_deref().unwrap_or(""),
                d.support,
                d.below,
                d.other,
                format!("{}/{}/{}", d.pieces, d.largest, if d.largest_flat { "flat" } else { "no" }),
                raw_part,
                raw_table,
                raw_share,
                raw_unsure.as_deref().unwrap_or("")
            );
            let line = format!("{line}    part-only plane: {part_ev}\n    raw plane:       {raw_ev}\n");
            print!("{line}");
            text.push_str(&line);
        }
    }
    let worst_name = if worst_name.is_empty() { "no counted scene below 100 %".to_string() } else { worst_name };
    text.push_str(&format!("\nLowest part-only kept share: {worst:.1} % ({worst_name})\n"));
    text.push_str("  (scenes that clip a pass to a partial view on purpose, tagged align_*, are not counted)\n");
    std::fs::write(out.join("isolation.txt"), &text).unwrap();
    println!("wrote {}", out.join("isolation.txt").display());
}

/// [`scancraft_fusion::whole_by_default`] for the unsure state printed by [`run`].
fn whole_by_default(unsure: &Option<String>, kept: usize, total: usize) -> bool {
    let u = match unsure.as_deref() {
        Some("OnlyThePlane") => Some(scancraft_fusion::Unsure::OnlyThePlane),
        Some("PlateEdge") => Some(scancraft_fusion::Unsure::PlateEdge),
        _ => None,
    };
    scancraft_fusion::whole_by_default(u, kept, total)
}

/// The isolation the app runs on an uncut pass, and whether it is unsure.
fn run(points: &[Point3D]) -> (Segmentation, Option<String>, String) {
    let positions: Vec<Vec3> = points.iter().map(|p| Vec3::from(p.position)).collect();
    let normals: Vec<Vec3> = points.iter().map(|p| Vec3::from(p.normal).normalize_or_zero()).collect();
    let checked = segment_object_checked(&positions, Some(&normals), &SegmentConfig::default(), None, None);
    let ev = evidence(&checked);
    (checked.segmentation, checked.unsure.map(|u| format!("{u:?}")), ev)
}

#[derive(Default)]
struct Dropped {
    support: usize,
    below: usize,
    other: usize,
    pieces: usize,
    largest: usize,
    largest_flat: bool,
}

/// What was dropped of a part-only pass, by where it lies relative to the support plane.
fn diagnose(points: &[Point3D], seg: &Segmentation) -> Dropped {
    let cfg = SegmentConfig::default();
    let mut d = Dropped::default();
    let mut above: Vec<Vec3> = Vec::new();
    for (p, l) in points.iter().zip(&seg.labels).filter(|(_, l)| **l != SegmentLabel::Object) {
        let q = Vec3::from(p.position);
        match (l, seg.support) {
            (SegmentLabel::Support, _) => d.support += 1,
            (_, Some(s)) if s.height_of(q) < -cfg.plane_band_mm => d.below += 1,
            _ => {
                d.other += 1;
                above.push(q);
            }
        }
    }
    let mut occupancy: HashMap<[i32; 3], usize> = HashMap::new();
    for q in &above {
        *occupancy.entry(scancraft_fusion::cluster::voxel_key(*q, cfg.cluster_voxel_mm)).or_default() += 1;
    }
    let comps = cell_components(&occupancy, 1, 1);
    let mut members: Vec<Vec<Vec3>> = vec![Vec::new(); comps.sizes.len()];
    for q in &above {
        members[comps.label[&scancraft_fusion::cluster::voxel_key(*q, cfg.cluster_voxel_mm)]].push(*q);
    }
    d.pieces = members.iter().filter(|m| m.len() >= 20).count();
    if let Some(big) = members.iter().max_by_key(|m| m.len()) {
        d.largest = big.len();
        let sd = principal_spread(big.iter().copied());
        d.largest_flat = sd[2] < (cfg.plane_like_ratio * sd[0]).max(cfg.plane_like_mm);
    }
    d
}

/// The plane tried first, as one line.
fn evidence(c: &scancraft_fusion::Checked) -> String {
    match c.plane {
        None => "none".to_string(),
        Some(e) => format!(
            "band {} outside {:.0}% below {} flat {:.2} walled {:.2} ({} cells) {}{} n.z {:.2} at {:.1?}",
            e.band_points,
            100.0 * e.outside_share() as f64,
            e.below_points,
            e.flat_share,
            e.walled,
            e.boundary_cells,
            if c.segmentation.support.is_some() { "TABLE" } else { "rejected" },
            c.unsure.map_or(String::new(), |u| format!(" {u:?}")),
            e.plane.map_or(0.0, |p| p.normal.z),
            e.plane.map_or(Vec3::ZERO, |p| p.point)
        ),
    }
}
