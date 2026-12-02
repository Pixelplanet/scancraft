//! Headless check of the Clean stage's Plane Cut on the synthetic scenes: the cut at its
//! automatic placement, then object isolation on what it kept, against the generator's labels.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_plane_cut -- <data dir> <out dir> [filter] [--solid] [--margins 0.3,0.5,1.0] [--no-shift]
//! cargo run --release -p scancraft-synth --example synth_plane_cut -- --real <scan.ply>...
//! ```
//!
//! `--real` runs Before A and After (0.5 mm) on real scans (PLY with normals, no labels) and
//! prints the points each keeps and how much of Before A's object After keeps.
//!
//! For every pass with a table (and, for reference, every other pass) it reports three ways of
//! cleaning, all as the app runs them on an imported, unplaced pass (`app_pipeline.rs`):
//!
//! - **Before A**: the isolation an import gets today (`segment_object`);
//! - **Before B**: the old Remove Plane (RANSAC, 2 mm, keep above) and then that isolation;
//! - **After**: Plane Cut at its automatic placement (`find_table`, up +Z) with the margin, then
//!   isolation on the cut (`segment_on_table`), for every margin.
//!
//! Per way: part points kept of all part points (labels 0 and 1), part points lost within the
//! margin, table and clutter points kept (label 2), strays kept (label 3), the kept points'
//! pieces (2 mm grid, at least 50 points) and how many of them are mostly table or clutter, and
//! for After the table fit against the true table (offset at the fit's point, mm; angle, °).
//! `perforated_grille` is also scanned in memory with its marker block moved 4 mm towards and
//! away from the part (`--no-shift` skips it). `--solid` adds Make Solid's components and genus
//! (all passes at their true poses) for Before A and After at 0.5 mm.
//!
//! Each After line also reports what its cut deletes (share of the pass's points) and the share
//! of those points more than 3 mm below the plane: the measurement behind Plane Cut's safety net
//! (`scancraft_fusion::cut_deletes_its_body`, `FACE_DEEP_MM`); `safety net fires` marks a pass
//! where that net would start at the grid.
//!
//! Pass (for passes with a table, After at 0.5 mm): part kept >= 98 % of the part points above
//! margin + 0.1 mm, table and clutter kept <= 0.2 % with no clutter piece, the same choice for
//! every margin and shift, table fit within 0.05 mm and 0.1°.
//!
//! Output: `<out>/results.txt`, `<out>/results.json`.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use glam::{DVec3, Vec3};
use scancraft_core::{Point3D, PointCloud};
use scancraft_fusion::{PlaneFilterMode, RansacPlaneFilter};
use scancraft_synth::app_pipeline::{self, Isolation, PassData};
use scancraft_synth::sdf::{Rigid, Shape};
use scancraft_synth::write::Truth;
use serde_json::{json, Value};

const SCENES_WITH_TABLE_CHECKED: [&str; 10] = ["perforated_grille", "relief_fine", "flat_vents", "plate_screws_bosses_ribs", "box_edges", "flat_markers", "cup_rim_partial", "shell_on_rim", "cut_join_shell", "cut_join_table"];

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "--real") {
        for path in args.iter().filter(|a| !a.starts_with("--")) {
            real_scan(Path::new(path));
        }
        return;
    }
    // `--margins` takes a value (which is not a positional argument).
    let positional: Vec<&String> = args.iter().enumerate().filter(|(i, a)| !a.starts_with("--") && (*i == 0 || args[*i - 1] != "--margins")).map(|(_, a)| a).collect();
    let (Some(data), Some(out)) = (positional.first(), positional.get(1)) else {
        eprintln!("usage: synth_plane_cut <data dir> <out dir> [filter[,filter...]] [--solid] [--margins 0.3,0.5,1.0] [--no-shift]");
        std::process::exit(2);
    };
    // Comma-separated: a scene runs when its name contains any of the parts (`--quick`'s list).
    let filters: Vec<&str> = positional.get(2).map(|s| s.as_str()).unwrap_or("").split(',').filter(|f| !f.is_empty()).collect();
    let solid = args.iter().any(|a| a == "--solid");
    let shift = !args.iter().any(|a| a == "--no-shift");
    let margins: Vec<f32> = args
        .iter()
        .position(|a| a == "--margins")
        .and_then(|i| args.get(i + 1))
        .map(|m| m.split(',').filter_map(|v| v.parse().ok()).collect())
        .unwrap_or_else(|| vec![0.3, 0.5, 1.0]);
    let (data, out) = (PathBuf::from(data), PathBuf::from(out));
    std::fs::create_dir_all(&out).expect("create the out dir");
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(&data).expect("read the data dir").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
    scenes.sort();
    let scenes: Vec<PathBuf> = scenes.into_iter().filter(|p| p.file_name().is_some_and(|n| scancraft_synth::scenes::matches_filter(&n.to_string_lossy(), &filters))).collect();

    let mut rows: Vec<Value> = Vec::new();
    let mut text = String::new();
    text.push_str(&header(&margins));
    for dir in &scenes {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let truth = match Truth::load(dir) {
            Ok(t) => t,
            Err(e) => {
                eprintln!("{name}: {e}");
                continue;
            }
        };
        let passes = match app_pipeline::load_passes(dir, &truth) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("{name}: {e}");
                continue;
            }
        };
        let tables: Vec<Option<(Vec3, Vec3, f32)>> = truth.passes.iter().map(|p| true_table(p.spec.table.as_ref(), &p.spec.scan_pose, &p.spec.pose_error, p.spec.offset_mm, p.spec.depth_bias_mm)).collect();
        let checked = SCENES_WITH_TABLE_CHECKED.contains(&name.as_str());
        let (scene_rows, isolations) = run_scene(&name, &passes, &tables, &margins, checked);
        for r in &scene_rows {
            text.push_str(&row_text(r, &margins));
        }
        if solid {
            let s = solid_check(dir, &truth, &passes, &isolations);
            let topo = |v: &Value| match (v["components"].as_u64(), v["genus"].as_i64()) {
                (Some(c), Some(g)) => format!("{c} / {g}"),
                _ => v["error"].as_str().unwrap_or("-").to_string(),
            };
            text.push_str(&format!("    Make Solid (pieces / genus): truth {} · Before A {} · After {}\n", topo(&s["truth"]), topo(&s["before_a"]), topo(&s["after"])));
            rows.push(json!({ "scene": name, "solid": s }));
        }
        println!("{name}: {} passes", passes.len());
        rows.extend(scene_rows);
    }
    if shift && scancraft_synth::scenes::matches_filter("perforated_grille", &filters) {
        for dx in [-4.0, 4.0] {
            let Some(mut scene) = scancraft_synth::scenes::build("perforated_grille", &Default::default()) else { break };
            let moved = scancraft_synth::scenes::shift_marker_block(&mut scene, dx);
            let passes = app_pipeline::scan_in_memory(&scene);
            let tables: Vec<Option<(Vec3, Vec3, f32)>> = scene.passes.iter().map(|p| true_table(p.table.as_ref(), &p.scan_pose, &p.pose_error, p.offset_mm, p.depth_bias_mm)).collect();
            let label = format!("perforated_grille, block {dx:+.0} mm ({moved} moved)");
            let (scene_rows, _) = run_scene(&label, &passes, &tables, &margins, true);
            for r in &scene_rows {
                text.push_str(&row_text(r, &margins));
            }
            println!("{label}");
            rows.extend(scene_rows);
        }
    }
    text.push_str(&summary(&rows, &margins));
    text.push_str(&verdicts(&rows, &margins));
    std::fs::write(out.join("results.json"), serde_json::to_string_pretty(&rows).unwrap()).unwrap();
    std::fs::write(out.join("results.txt"), &text).unwrap();
    print!("{text}");
    println!("wrote {}", out.join("results.txt").display());
}

/// The true table of a pass in its own frame (point, normal towards the part): the top of the
/// slab of `table_with_clutter` (the first part of the table union; the marker block, its second
/// part, says which side is up), moved as the scanner moves the pass's points; and the pass's
/// depth bias (along the rays, so not a rigid move: a table fit of such a pass is that much off
/// the truth).
fn true_table(table: Option<&Shape>, scan_pose: &Rigid, pose_error: &Rigid, offset: [f64; 3], depth_bias: f64) -> Option<(Vec3, Vec3, f32)> {
    let Some(Shape::Union { parts }) = table else { return None };
    let (Some(Shape::Box { center: slab, half, .. }), Some(Shape::Box { center: block, .. })) = (parts.first(), parts.get(1)) else { return None };
    let up = if block[2] > slab[2] { 1.0 } else { -1.0 };
    let point = DVec3::new(slab[0], slab[1], slab[2] + up * half[2]);
    let normal = DVec3::new(0.0, 0.0, up);
    let point = scan_pose.apply(pose_error.apply(point + DVec3::from_array(offset)));
    let normal = scan_pose.apply_dir(pose_error.apply_dir(normal));
    Some((point.as_vec3(), normal.as_vec3(), depth_bias as f32))
}

/// What one way of cleaning kept of a pass.
struct Outcome {
    kept: usize,
    part_total: usize,
    part_kept: usize,
    /// After only: part points above margin + 0.1 mm, and part points within the margin.
    part_above: usize,
    part_in_margin: usize,
    table_total: usize,
    table_kept: usize,
    strays_total: usize,
    strays_kept: usize,
    pieces: usize,
    clutter_pieces: usize,
    choice: &'static str,
    fallback: bool,
}

impl Outcome {
    fn of(points: &[Point3D], labels: &[u8], kept: &[bool], fallback: bool, cut: Option<&app_pipeline::PlaneCut>) -> Self {
        let count = |f: &dyn Fn(usize) -> bool| (0..points.len()).filter(|&i| f(i)).count();
        let part = |i: usize| labels[i] <= 1;
        let height = |i: usize| cut.map_or(f32::INFINITY, |c| c.table.plane.height_of(Vec3::from(points[i].position)));
        let margin = cut.map_or(0.0, |c| c.table.margin_mm);
        let part_kept = count(&|i| part(i) && kept[i]);
        let table_kept = count(&|i| labels[i] == 2 && kept[i]);
        let n_kept = count(&|i| kept[i]);
        let (pieces, clutter_pieces) = pieces(points, labels, kept);
        let choice = if n_kept == 0 {
            "nothing"
        } else if fallback && table_kept > 0 {
            "everything"
        } else if part_kept as f32 >= 0.9 * n_kept as f32 {
            "part"
        } else if part_kept as f32 >= 0.5 * n_kept as f32 {
            "part+clutter"
        } else {
            "clutter"
        };
        Outcome {
            kept: n_kept,
            part_total: count(&part),
            part_kept,
            part_above: count(&|i| part(i) && height(i) > margin + 0.1),
            part_in_margin: count(&|i| part(i) && height(i) < margin),
            table_total: count(&|i| labels[i] == 2),
            table_kept,
            strays_total: count(&|i| labels[i] == 3),
            strays_kept: count(&|i| labels[i] == 3 && kept[i]),
            pieces,
            clutter_pieces,
            choice,
            fallback,
        }
    }

    fn json(&self) -> Value {
        json!({
            "kept": self.kept, "part_total": self.part_total, "part_kept": self.part_kept, "part_above_margin": self.part_above,
            "part_in_margin": self.part_in_margin, "table_total": self.table_total, "table_kept": self.table_kept,
            "strays_total": self.strays_total, "strays_kept": self.strays_kept, "pieces": self.pieces, "clutter_pieces": self.clutter_pieces,
            "choice": self.choice, "fallback": self.fallback,
        })
    }
}

/// The kept points' pieces on a 2 mm grid (touching cells, at least 50 points) and how many of
/// them are mostly table or clutter.
fn pieces(points: &[Point3D], labels: &[u8], kept: &[bool]) -> (usize, usize) {
    let cell = 2.0;
    let key = |p: &Point3D| scancraft_fusion::cluster::voxel_key(Vec3::from(p.position), cell);
    let mut occupancy: HashMap<[i32; 3], usize> = HashMap::new();
    for (p, _) in points.iter().zip(kept).filter(|(_, k)| **k) {
        *occupancy.entry(key(p)).or_default() += 1;
    }
    let comps = scancraft_fusion::cell_components(&occupancy, 1, 1);
    let mut clutter = vec![0usize; comps.sizes.len()];
    for ((p, l), _) in points.iter().zip(labels).zip(kept).filter(|(_, k)| **k) {
        if *l == 2 {
            clutter[comps.label[&key(p)]] += 1;
        }
    }
    let big: Vec<usize> = (0..comps.sizes.len()).filter(|&c| comps.sizes[c] >= 50).collect();
    (big.len(), big.iter().filter(|&&c| 2 * clutter[c] > comps.sizes[c]).count())
}

/// Before A, Before B and After (each margin) on every pass of a scene. Also the isolations
/// Make Solid takes: (Before A, After at 0.5 mm or the first margin) per pass.
fn run_scene(name: &str, passes: &[PassData], tables: &[Option<(Vec3, Vec3, f32)>], margins: &[f32], checked: bool) -> (Vec<Value>, Vec<(Isolation, Isolation)>) {
    let mut rows = Vec::new();
    let mut isolations = Vec::new();
    for (k, p) in passes.iter().enumerate() {
        let Some(labels) = p.labels.as_ref() else { continue };
        let table = tables.get(k).copied().flatten();
        let before_a = app_pipeline::isolate(&p.points);
        let a = Outcome::of(&p.points, labels, &before_a.object, before_a.fallback, None);
        let (b, _) = old_remove_plane(&p.points, labels);
        let mut after = Vec::new();
        let mut solid_iso = None;
        for &m in margins {
            let cut = app_pipeline::plane_cut(&p.points, m);
            let (iso, sure) = app_pipeline::isolate_after_cut(&p.points, &cut);
            let o = Outcome::of(&p.points, labels, &iso.object, iso.fallback, Some(&cut));
            // What the cut itself deletes, and how much of that lies clearly below the plane
            // (the safety net's measurement: `plane_cut.rs`, `FACE_DEEP_MM`).
            let removed = cut.kept.iter().filter(|k| !**k).count();
            let deep = p.points.iter().zip(&cut.kept).filter(|(q, k)| !**k && cut.table.plane.height_of(Vec3::from(q.position)) < -scancraft_fusion::FACE_DEEP_MM).count();
            let fit_error = table.map(|(tp, tn, _)| {
                let fp = cut.table.plane.point;
                let fnrm = cut.table.plane.normal;
                (tn.dot(fp - tp), fnrm.dot(tn).clamp(-1.0, 1.0).acos().to_degrees())
            });
            let source = match cut.fit.map(|f| f.source) {
                None => "grid",
                Some(scancraft_fusion::TableSource::Table) => "table",
                Some(scancraft_fusion::TableSource::Lowest) => "lowest",
            };
            if solid_iso.is_none() && (m - 0.5).abs() < 1e-3 {
                solid_iso = Some(iso.clone());
            }
            after.push(json!({
                "margin_mm": m, "outcome": o.json(), "source": source, "sure": if sure.is_finite() { json!(sure) } else { json!(null) },
                "fit_offset_mm": fit_error.map(|e| e.0), "fit_angle_deg": fit_error.map(|e| e.1),
                "cut_removed": removed, "cut_removed_share": removed as f64 / p.points.len().max(1) as f64,
                "cut_deep_share": deep as f64 / removed.max(1) as f64, "face_not_table": cut.face_not_table,
                "seconds_cut": cut.seconds, "seconds_isolate": iso.seconds,
            }));
        }
        let solid_iso = solid_iso.unwrap_or_else(|| app_pipeline::isolate_after_cut(&p.points, &app_pipeline::plane_cut(&p.points, margins[0])).0);
        isolations.push((before_a, solid_iso));
        rows.push(json!({
            "scene": name, "pass": p.id, "pass_name": p.name, "points": p.points.len(), "has_table": table.is_some(), "checked": checked && table.is_some(),
            "depth_bias_mm": table.map_or(0.0, |t| t.2),
            "before_a": a.json(), "before_b": b.json(), "after": after,
        }));
    }
    (rows, isolations)
}

/// The old Remove Plane (`RansacPlaneFilter`, 2 mm, keep above, 150 iterations) on the pass as
/// shown, then the import isolation on what it kept.
fn old_remove_plane(points: &[Point3D], labels: &[u8]) -> (Outcome, Vec<bool>) {
    // The index rides in `confidence` through the filter.
    let tagged: Vec<Point3D> = points.iter().enumerate().map(|(i, p)| Point3D { confidence: i as f32, ..*p }).collect();
    let (cut, plane) = RansacPlaneFilter::new(2.0, 150, PlaneFilterMode::ClipBelow).filter(&PointCloud::from_points(tagged));
    let index: Vec<usize> = if plane.is_some() { cut.points.iter().map(|p| p.confidence as usize).collect() } else { (0..points.len()).collect() };
    let kept_points: Vec<Point3D> = index.iter().map(|&i| points[i]).collect();
    let iso = app_pipeline::isolate(&kept_points);
    let mut kept = vec![false; points.len()];
    for (k, &i) in index.iter().enumerate() {
        kept[i] = iso.object[k];
    }
    (Outcome::of(points, labels, &kept, iso.fallback, None), kept)
}

/// Make Solid on every pass at its true pose, with the Before A and the After isolations:
/// components and genus against the true part's.
fn solid_check(dir: &Path, truth: &Truth, passes: &[PassData], isolations: &[(Isolation, Isolation)]) -> Value {
    let poses: Vec<scancraft_core::Transform> = passes.iter().map(|p| app_pipeline::to_transform(&p.pass_to_part)).collect();
    let truth_topology = truth
        .reference_mesh
        .as_ref()
        .and_then(|m| scancraft_io::load_ply(dir.join(&m.file)).ok())
        .and_then(|(_, mesh)| mesh)
        .map(|m| scancraft_synth::eval::topology(&m));
    let mut out = json!({ "truth": truth_topology.as_ref().map(|t| json!({ "components": t.components, "genus": t.genus })) });
    for (key, pick) in [("before_a", 0usize), ("after", 1)] {
        let iso: Vec<Isolation> = isolations.iter().map(|i| if pick == 0 { i.0.clone() } else { i.1.clone() }).collect();
        let placed = app_pipeline::place(passes, &iso, &poses, false);
        out[key] = match app_pipeline::make_solid(&placed) {
            Ok(s) => {
                let t = scancraft_synth::eval::topology(&s.mesh);
                json!({ "components": t.components, "genus": t.genus, "watertight": t.watertight })
            }
            Err(e) => json!({ "error": e }),
        };
    }
    out
}

fn header(margins: &[f32]) -> String {
    let mut s = String::from("Plane Cut on the synthetic scenes (app defaults; passes as imported, unplaced)\n");
    s.push_str("part: part points kept / all part points; table: table and clutter points kept; pieces: kept pieces (clutter pieces)\n");
    s.push_str("deletes: share of the pass the cut removes (in brackets: share of those points more than 3 mm below the plane)\n");
    s.push_str(&format!(
        "Before A = import isolation today; Before B = old Remove Plane (2 mm) + isolation; After = Plane Cut at its automatic placement + isolation (margins {})\n\n",
        margins.iter().map(|m| format!("{m}")).collect::<Vec<_>>().join(" / ")
    ));
    s
}

fn short(o: &Value) -> String {
    let g = |k: &str| o[k].as_u64().unwrap_or(0);
    format!(
        "part {:>6}/{:<6} table {:>6} strays {:>3} pieces {}({}) {}{}",
        g("part_kept"),
        g("part_total"),
        g("table_kept"),
        g("strays_kept"),
        g("pieces"),
        g("clutter_pieces"),
        o["choice"].as_str().unwrap_or(""),
        if o["fallback"].as_bool().unwrap_or(false) { " (fallback)" } else { "" }
    )
}

fn row_text(r: &Value, _margins: &[f32]) -> String {
    let bias = r["depth_bias_mm"].as_f64().unwrap_or(0.0);
    let mut s = format!(
        "{} pass {} ({}, {} points{}{}{})\n",
        r["scene"].as_str().unwrap_or(""),
        r["pass"],
        r["pass_name"].as_str().unwrap_or(""),
        r["points"],
        if r["has_table"].as_bool().unwrap_or(false) { ", table" } else { ", no table" },
        if bias != 0.0 { format!(", scanned {bias:.2} mm deep") } else { String::new() },
        if r["checked"].as_bool().unwrap_or(false) { ", checked" } else { "" }
    );
    s.push_str(&format!("    Before A        {}\n", short(&r["before_a"])));
    s.push_str(&format!("    Before B        {}\n", short(&r["before_b"])));
    for a in r["after"].as_array().into_iter().flatten() {
        let o = &a["outcome"];
        let fit = match (a["fit_offset_mm"].as_f64(), a["fit_angle_deg"].as_f64()) {
            (Some(d), Some(g)) => format!(" fit {d:+.3} mm {g:.3}°"),
            _ => String::new(),
        };
        let sure = a["sure"].as_f64().map_or(String::new(), |v| format!(" x{v:.1}"));
        let removed_share = 100.0 * a["cut_removed_share"].as_f64().unwrap_or(0.0);
        let deep_share = 100.0 * a["cut_deep_share"].as_f64().unwrap_or(0.0);
        let face = if a["face_not_table"].as_bool().unwrap_or(false) { ", safety net fires" } else { "" };
        s.push_str(&format!(
            "    After {:.1} mm    {} | above {} lost-in-margin {} | {}{}{} | deletes {:.1} % ({:.1} % > {} mm below{})\n",
            a["margin_mm"].as_f64().unwrap_or(0.0),
            short(o),
            o["part_above_margin"],
            o["part_in_margin"],
            a["source"].as_str().unwrap_or(""),
            fit,
            sure,
            removed_share,
            deep_share,
            scancraft_fusion::FACE_DEEP_MM,
            face
        ));
    }
    s
}

/// One line per pass with a table: part points kept and table / clutter points kept, Before A,
/// Before B and After at the main margin.
fn summary(rows: &[Value], margins: &[f32]) -> String {
    let main = margins.iter().position(|m| (m - 0.5).abs() < 1e-3).unwrap_or(0);
    let mut s = format!(
        "\nSummary (passes with a table): part points kept / part points, table+clutter points kept; After at {} mm\n{:52} {:>7} | {:>15} | {:>15} | {:>22}\n",
        margins[main],
        "pass",
        "part",
        "Before A",
        "Before B",
        "After (part > margin + 0.1)"
    );
    for r in rows.iter().filter(|r| r["has_table"].as_bool().unwrap_or(false)) {
        let cell = |o: &Value| format!("{:>6} {:>6}", o["part_kept"].as_u64().unwrap_or(0), o["table_kept"].as_u64().unwrap_or(0));
        let a = &r["after"][main]["outcome"];
        s.push_str(&format!(
            "{:52} {:>7} | {:>15} | {:>15} | {:>6}/{:<6} {:>6}\n",
            format!("{} pass {}", r["scene"].as_str().unwrap_or(""), r["pass"]),
            r["before_a"]["part_total"].as_u64().unwrap_or(0),
            cell(&r["before_a"]),
            cell(&r["before_b"]),
            a["part_kept"].as_u64().unwrap_or(0),
            a["part_above_margin"].as_u64().unwrap_or(0),
            a["table_kept"].as_u64().unwrap_or(0)
        ));
    }
    s
}

/// The pass criteria for the checked passes (After at 0.5 mm, or the first margin).
fn verdicts(rows: &[Value], margins: &[f32]) -> String {
    let main = margins.iter().position(|m| (m - 0.5).abs() < 1e-3).unwrap_or(0);
    let mut s = String::from("\nVerdict (checked passes with a table; After at the main margin):\n");
    let (mut ok, mut all) = (0, 0);
    for r in rows.iter().filter(|r| r["checked"].as_bool().unwrap_or(false)) {
        let Some(after) = r["after"].as_array() else { continue };
        let a = &after[main];
        let o = &a["outcome"];
        let f = |k: &str| o[k].as_f64().unwrap_or(0.0);
        let mut why = Vec::new();
        if f("part_kept") < 0.98 * f("part_above_margin") {
            why.push(format!("part {:.1} % of the part above the margin", 100.0 * f("part_kept") / f("part_above_margin").max(1.0)));
        }
        if f("table_kept") > 0.002 * f("table_total") {
            why.push(format!("table {:.2} %", 100.0 * f("table_kept") / f("table_total").max(1.0)));
        }
        if f("clutter_pieces") > 0.0 {
            why.push(format!("{} clutter pieces", f("clutter_pieces")));
        }
        let choices: Vec<&str> = after.iter().map(|a| a["outcome"]["choice"].as_str().unwrap_or("")).collect();
        if choices.iter().any(|c| *c != choices[0]) || choices[0] != "part" {
            why.push(format!("choices {}", choices.join("/")));
        }
        match (a["fit_offset_mm"].as_f64(), a["fit_angle_deg"].as_f64()) {
            // A pass scanned too deep shows its table that much lower: the fit follows the data.
            (Some(d), Some(g)) if d.abs() > 0.05 + r["depth_bias_mm"].as_f64().unwrap_or(0.0).abs() || g > 0.1 => why.push(format!("fit {d:+.3} mm {g:.3}°")),
            (None, _) => why.push("no true table".into()),
            _ => {}
        }
        if a["source"].as_str() == Some("grid") {
            why.push("no table found".into());
        }
        all += 1;
        if why.is_empty() {
            ok += 1;
        }
        s.push_str(&format!("  {:52} {}\n", format!("{} pass {}", r["scene"].as_str().unwrap_or(""), r["pass"]), if why.is_empty() { "ok".to_string() } else { why.join(", ") }));
    }
    s.push_str(&format!("  {ok} of {all} passes pass\n"));
    s
}

/// `--real`: Before A and After (0.5 mm) on a real scan, against each other.
fn real_scan(path: &Path) {
    let cloud = match scancraft_io::load_ply(path) {
        Ok((c, _)) => c,
        Err(e) => {
            eprintln!("{}: {e}", path.display());
            return;
        }
    };
    let points = &cloud.points;
    let before = app_pipeline::isolate(points);
    let cut = app_pipeline::plane_cut(points, 0.5);
    let (after, sure) = app_pipeline::isolate_after_cut(points, &cut);
    let removed_deep = points.iter().zip(&cut.kept).filter(|(q, k)| !**k && cut.table.plane.height_of(Vec3::from(q.position)) < -scancraft_fusion::FACE_DEEP_MM).count();
    let both = before.object.iter().zip(&after.object).filter(|(a, b)| **a && **b).count();
    let extra = after.kept.saturating_sub(both);
    let removed = cut.kept.iter().filter(|k| !**k).count();
    println!("{}: {} points", path.display(), points.len());
    println!("    Before A        kept {:>8} (fallback {})", before.kept, before.fallback);
    let deep_share = 100.0 * removed_deep as f64 / removed.max(1) as f64;
    let face = if cut.face_not_table { ", the safety net would start at the grid" } else { "" };
    match cut.fit {
        Some(f) => println!(
            "    Plane Cut       {:?} normal {:.4} {:.4} {:.4}, {} inliers, {:.3} mm RMS: deletes {removed} ({:.1} % of the scan, {:.1} % more than {} mm below{face})",
            f.source,
            f.plane.normal.x,
            f.plane.normal.y,
            f.plane.normal.z,
            f.inliers,
            f.rms_mm,
            100.0 * removed as f64 / points.len().max(1) as f64,
            deep_share,
            scancraft_fusion::FACE_DEEP_MM
        ),
        None => println!("    Plane Cut       grid (no table): deletes {removed} ({:.1} % of the scan, {:.1} % of them more than {} mm below)", 100.0 * removed as f64 / points.len().max(1) as f64, deep_share, scancraft_fusion::FACE_DEEP_MM),
    }
    println!(
        "    After 0.5 mm    kept {:>8} (fallback {}, margin {sure:.2}, {:.2} s cut + {:.2} s isolate); of Before A's object {both} ({:.1} %), {extra} beyond Before A",
        after.kept,
        after.fallback,
        cut.seconds,
        after.seconds,
        100.0 * both as f64 / before.kept.max(1) as f64
    );
}
