//! Headless emulation of an AI agent's tool loop for the three use cases in
//! `docs/architecture/ai-agent-tools.md`: an agent tries parameters, reads back only what the
//! proposed MCP tools would return, decides, and the result is scored against the truth
//! afterwards. The truth is never visible to the loop.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example agent_sweep -- solid-cell <data dir> <out dir> [filter]
//! cargo run --release -p scancraft-synth --example agent_sweep -- plane-cut  <data dir> <out dir> [filter]
//! cargo run --release -p scancraft-synth --example agent_sweep -- plane-cut-real <out dir> <scan.ply>...
//! cargo run --release -p scancraft-synth --example agent_sweep -- align      <data dir> <out dir> [filter]
//! ```
//!
//! Each run prints one line per scene with the app's default result, the agent loop's result and
//! the best possible (oracle: the truth is allowed to choose), and writes `<out>/results.json`.
//!
//! The loop's view is a JSON object built only from library return values an MCP tool could
//! return:
//!
//! - `solid-cell`: `SolidReport` + `solid::topo` (watertight, components, genus, defects, vertex
//!   origins) and the build time. Policy: reject a trial that is not a closed single manifold
//!   component; among the rest, prefer the largest cell (fastest build) whose 99th percentile
//!   distance to the measured points is within 20 % + 0.05 mm of the lowest. Measured caveat:
//!   that distance falls as the cell grows, so the rule always takes the largest cell and does
//!   not test the value of iterating (see `docs/architecture/ai-agent-tools.md` §4.2).
//! - `plane-cut`: `PlaneCut` + `isolate_after_cut` (kept counts, fallback, isolation margin) plus
//!   a connected-piece count of the kept points and the deleted points that are body. Policy: a
//!   table must have been found, the isolation must not be unsure or a fallback, the kept set must
//!   be one dominant piece, and at most 75 % of the pass may be deleted; then the smallest margin
//!   wins (it leaves the most of the part and still removes the table). If no cut qualifies the
//!   agent declines to cut and keeps the scan intact.
//! - `align`: every candidate `align_robust` returns (quality, score, ambiguity, agreement) and
//!   the marker agreement of the pass's listed stickers under the candidate (the check
//!   `real_data.rs` uses: matches within 3 mm facing the same way, Horn fit against the
//!   candidate). Policy, for a part described as a thin plate: if the default does not pair the
//!   two passes as a 1-6 mm wall (>= 1000 opposite pairs, half the pass, IQR <= 0.3 mm, no
//!   piercing), the tightest such pairing wins; else the pose with at least four agreeing markers;
//!   else the default.
//!
//! Scoring (afterwards, against the synthetic truth):
//!
//! - solid: feature probes passed / failed and the RMS distance of the mesh to the true part;
//! - plane cut: share of the pass's true part points the Clean stage keeps, true table points and
//!   true stray points it keeps (a table point kept is a failure; the oracle may not keep more
//!   strays than the default);
//! - align: rotation error (deg) and RMS displacement (mm) of the pass's points against its true
//!   pose.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use glam::Vec3;
use scancraft_core::Transform;
use scancraft_fusion::{KnownTable, SupportPlane};
use scancraft_mesh::{build_solid, Solid, SolidConfig, SolidPoint};
use scancraft_synth::app_pipeline::{self as app, PassData};
use scancraft_synth::score::score;
use scancraft_synth::write::{Truth, LABEL_STRAY, LABEL_TABLE};
use serde_json::{json, Value};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(case) = args.first().map(String::as_str) else {
        usage();
    };
    // `plane-cut-real <out dir> <scan.ply>...` takes paths, not a data dir and a filter.
    if case == "plane-cut-real" {
        let rest: Vec<&String> = args
            .iter()
            .skip(1)
            .filter(|a| !a.starts_with("--"))
            .collect();
        let Some(out) = rest.first() else { usage() };
        let out = PathBuf::from(out);
        std::fs::create_dir_all(&out).expect("create the out dir");
        let mut rows = plane_cut_real(&rest[1..]);
        rows.sort_by(|a, b| a["scene"].as_str().cmp(&b["scene"].as_str()));
        std::fs::write(
            out.join("results.json"),
            serde_json::to_string_pretty(&rows).unwrap(),
        )
        .expect("write results.json");
        println!("\nwrote {}", out.join("results.json").display());
        return;
    }
    let positional: Vec<&String> = args
        .iter()
        .skip(1)
        .filter(|a| !a.starts_with("--"))
        .collect();
    let (Some(data), Some(out)) = (positional.first(), positional.get(1)) else {
        usage()
    };
    let filter = positional.get(2).map(|s| s.as_str()).unwrap_or("");
    let (data, out) = (PathBuf::from(data), PathBuf::from(out));
    std::fs::create_dir_all(&out).expect("create the out dir");
    let mut rows = match case {
        "solid-cell" => solid_cell(&data, filter),
        "plane-cut" => plane_cut_case(&data, filter),
        "align" => align_case(&data, filter),
        other => {
            eprintln!("unknown case '{other}'");
            usage()
        }
    };
    rows.sort_by(|a, b| a["scene"].as_str().cmp(&b["scene"].as_str()));
    std::fs::write(
        out.join("results.json"),
        serde_json::to_string_pretty(&rows).unwrap(),
    )
    .expect("write results.json");
    println!("\nwrote {}", out.join("results.json").display());
}

fn usage() -> ! {
    eprintln!("usage: agent_sweep <solid-cell|plane-cut|align> <data dir> <out dir> [filter]");
    eprintln!(
        "       agent_sweep plane-cut-real <out dir> <scan.ply>...   (no truth: decisions only)"
    );
    std::process::exit(2);
}

/// The scenes selected by a comma-split name filter.
fn scene_dirs(data: &Path, filter: &str) -> Vec<PathBuf> {
    let filters: Vec<&str> = filter.split(',').filter(|f| !f.is_empty()).collect();
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(data)
        .expect("read the data dir")
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.join("truth.json").is_file())
        .collect();
    scenes.sort();
    scenes
        .into_iter()
        .filter(|p| {
            p.file_name().is_some_and(|n| {
                scancraft_synth::scenes::matches_filter(&n.to_string_lossy(), &filters)
            })
        })
        .collect()
}

/// Loads a generated scene and isolates its passes as Import does.
fn load_isolated(dir: &Path) -> Option<(Truth, Vec<PassData>, Vec<app::Isolation>)> {
    let truth = Truth::load(dir).ok()?;
    let passes = match app::load_passes(dir, &truth) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("{}: {e}", dir.display());
            return None;
        }
    };
    let isolations = passes.iter().map(|p| app::isolate(&p.points)).collect();
    Some((truth, passes, isolations))
}

/// Loads a generated scene and cleans its passes as the app's Clean stage does: Plane Cut at its
/// automatic placement (0.5 mm, the app's default) and Isolate Object on what it kept.
fn load_cleaned(dir: &Path) -> Option<(Truth, Vec<PassData>, Vec<app::Isolation>)> {
    let truth = Truth::load(dir).ok()?;
    let passes = match app::load_passes(dir, &truth) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("{}: {e}", dir.display());
            return None;
        }
    };
    let isolations = passes
        .iter()
        .map(|p| {
            let cut = app::plane_cut(&p.points, 0.5);
            app::isolate_after_cut(&p.points, &cut).0
        })
        .collect();
    Some((truth, passes, isolations))
}

fn round(x: f32) -> f32 {
    if x.is_finite() {
        (x * 1000.0).round() / 1000.0
    } else {
        x
    }
}

// ---------------------------------------------------------------------------------------------
// Make Solid: cell size

/// Make Solid on `placed` at `cell` (the app's defaults, `app_pipeline::make_solid` with another
/// cell).
fn make_solid_cell(placed: &[app::Placed], cell: f32) -> Result<Solid, String> {
    let config = SolidConfig {
        cell_mm: cell,
        detect: Some(Default::default()),
        ..Default::default()
    };
    let ok = |p: Vec3, n: Vec3| p.is_finite() && n.is_finite() && n.length() > 1e-3;
    let mut points = Vec::new();
    let mut markers = Vec::new();
    for p in placed {
        markers.extend(app::placed_markers(p));
        let m = p.transform.to_mat4();
        points.extend(
            p.surfels
                .iter()
                .map(|(q, n, _)| {
                    (
                        m.transform_point3(*q),
                        (p.transform.rotation * *n).normalize_or_zero(),
                    )
                })
                .filter(|(q, n)| ok(*q, *n))
                .map(|(position, normal)| SolidPoint {
                    position,
                    normal,
                    scan: p.scan,
                }),
        );
    }
    if points.len() < 100 {
        return Err("Make Solid needs points with normals".into());
    }
    let solid = build_solid(&points, &markers, &config);
    if solid.mesh.triangles.is_empty() {
        return Err("no solid could be built".into());
    }
    Ok(solid)
}

/// How far the mesh's surface lies from the measured points (area-weighted samples, mm): the
/// "is this surface where the scanner saw surface?" check an agent can run without truth.
fn surface_to_data(mesh: &scancraft_core::Mesh, data: &scancraft_align::cloud::Index) -> Value {
    let step = (mesh.vertices.len() / 60_000).max(1);
    let mut d: Vec<f32> = mesh
        .vertices
        .iter()
        .step_by(step)
        .filter_map(|v| {
            data.nearest(Vec3::from(v.position))
                .map(|(sq, _)| sq.sqrt())
        })
        .collect();
    d.sort_by(f32::total_cmp);
    let at = |q: f32| {
        d.get(((d.len().saturating_sub(1)) as f32 * q).round() as usize)
            .copied()
            .unwrap_or(0.0)
    };
    json!({
        "p50_mm": round(at(0.5)),
        "p95_mm": round(at(0.95)),
        "p99_mm": round(at(0.99)),
        "share_over_0_2mm": round(d.iter().filter(|x| **x > 0.2).count() as f32 / d.len().max(1) as f32),
    })
}

/// What the `mesh.make_solid` / `mesh.report` tools would return, without any truth.
fn solid_view(
    solid: &Solid,
    cell: f32,
    seconds: f64,
    data: &scancraft_align::cloud::Index,
) -> Value {
    let r = &solid.report;
    let o = r.origin_fractions();
    json!({
        "cell_mm": cell,
        "watertight": r.topology.watertight,
        "manifold": r.topology.manifold,
        "components": r.topology.components.len(),
        "genus": r.topology.genus_total(),
        "boundary_loops": r.topology.boundary_loops,
        "non_manifold_edges": r.topology.non_manifold_edges,
        "self_intersections": r.defects_after.0,
        "folded_edges": r.defects_after.1,
        "measured_share": round(o[0]),
        "marker_share": round(o[1]),
        "hole_fill_share": round(o[2]),
        "completed_share": round(o[3]),
        "invented_share": round(o[2] + o[3]),
        "wall_median_mm": round(r.wall_median_mm),
        "holes_filled": r.holes_filled,
        "triangles": r.topology.triangles,
        "to_data": surface_to_data(&solid.mesh, data),
        "seconds": round(seconds as f32),
    })
}

/// The agent's choice from the trial views: reject meshes that are not closed single manifold
/// components; among the rest keep the largest cell whose 99th percentile distance to the
/// measured points is within 20 % + 0.05 mm of the lowest seen. On the measured scenes that
/// distance falls as the cell grows, so the rule always takes the largest cell; it is one
/// metric-driven policy, not a demonstration that iterating helps.
fn solid_agent_pick(views: &[Value]) -> usize {
    let clean = |v: &Value| {
        v["watertight"].as_bool() == Some(true)
            && v["manifold"].as_bool() == Some(true)
            && v["components"].as_u64() == Some(1)
            && v["non_manifold_edges"].as_u64() == Some(0)
    };
    // Agreement with the measured points. Caveat from the measurement: closing a 1.5 mm slot
    // *lowers* this distance (the invented fill lies close to the measured slot walls, and
    // coarser triangles smooth noise), so the metric cannot see a lost opening.
    let p99 = |v: &Value| v["to_data"]["p99_mm"].as_f64().unwrap_or(1e9);
    let cells = |v: &Value| v["cell_mm"].as_f64().unwrap_or(0.0);
    let keep: Vec<usize> = (0..views.len()).filter(|&i| clean(&views[i])).collect();
    if keep.is_empty() {
        // Nothing is clean: the least broken one (fewest defects, then fewest triangles).
        return (0..views.len())
            .min_by(|&a, &b| {
                let key = |v: &Value| {
                    (
                        v["non_manifold_edges"].as_u64().unwrap_or(9),
                        v["self_intersections"].as_u64().unwrap_or(9),
                        v["triangles"].as_u64().unwrap_or(u64::MAX),
                    )
                };
                key(&views[a]).cmp(&key(&views[b]))
            })
            .unwrap_or(0);
    }
    let low = keep
        .iter()
        .map(|&i| p99(&views[i]))
        .fold(f64::INFINITY, f64::min);
    keep.iter()
        .copied()
        .filter(|&i| p99(&views[i]) <= low * 1.2 + 0.05)
        .max_by(|&a, &b| cells(&views[a]).total_cmp(&cells(&views[b])))
        .unwrap_or(keep[0])
}

fn solid_cell(data: &Path, filter: &str) -> Vec<Value> {
    // The default is the list the doc's runs use (cells 0.4 / 0.5 / 0.6 / 0.8, 4 builds);
    // `AGENT_CELLS=0.4,0.5` limits the sweep while iterating.
    let cells: Vec<f32> = std::env::var("AGENT_CELLS")
        .ok()
        .map(|v| v.split(',').filter_map(|c| c.parse().ok()).collect())
        .unwrap_or_else(|| vec![0.4, 0.5, 0.6, 0.8]);
    let mut rows = Vec::new();
    for dir in scene_dirs(data, filter) {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let Some((truth, passes, isolations)) = load_isolated(&dir) else {
            continue;
        };
        let poses: Vec<Transform> = passes
            .iter()
            .map(|p| app::to_transform(&p.pass_to_part))
            .collect();
        let placed = app::place(&passes, &isolations, &poses, false);
        let data_points: Vec<Vec3> = placed
            .iter()
            .flat_map(|p| {
                let m = p.transform.to_mat4();
                p.surfels
                    .iter()
                    .step_by(3)
                    .map(move |(q, _, _)| m.transform_point3(*q))
                    .collect::<Vec<_>>()
            })
            .collect();
        let data = scancraft_align::cloud::Index::new(data_points);
        let mut trials = Vec::new();
        for &cell in &cells {
            let t = Instant::now();
            match make_solid_cell(&placed, cell) {
                Ok(solid) => {
                    let seconds = t.elapsed().as_secs_f64();
                    let view = solid_view(&solid, cell, seconds, &data);
                    let rep = score(&truth, &solid.mesh);
                    // A feature counts as lost when every one of its probes fails (at a
                    // coarser cell a 1.5 mm slot is bridged, so both its wall probes fail).
                    let lost = rep
                        .features
                        .iter()
                        .filter(|f| f.failed.len() == f.probes)
                        .count();
                    trials.push(json!({
                        "view": view,
                        "truth": {
                            "features_lost": lost,
                            "features": rep.features.len(),
                            "probes_passed": rep.probes_passed,
                            "probes": rep.probes,
                            "rms_mm": round(rep.distance.rms_mm as f32),
                            "p95_mm": round(rep.distance.p95_mm as f32),
                            "seconds": round(seconds as f32),
                        }
                    }));
                }
                Err(e) => {
                    trials.push(json!({ "view": { "cell_mm": cell, "error": e }, "truth": null }))
                }
            }
        }
        let views: Vec<Value> = trials.iter().map(|t| t["view"].clone()).collect();
        let default_idx = cells
            .iter()
            .position(|&c| (c - 0.4).abs() < 1e-6)
            .unwrap_or(0);
        let agent_idx = solid_agent_pick(&views);
        // Oracle: most features kept, then lowest RMS, then fewest triangles.
        let oracle_idx = (0..trials.len())
            .filter(|&i| trials[i]["truth"].is_object())
            .min_by(|&a, &b| {
                let key = |v: &Value| {
                    (
                        v["truth"]["features_lost"].as_i64().unwrap_or(i64::MAX),
                        (v["truth"]["rms_mm"].as_f64().unwrap_or(1e9) * 1000.0) as i64,
                        v["view"]["triangles"].as_u64().unwrap_or(u64::MAX),
                    )
                };
                key(&trials[a]).cmp(&key(&trials[b]))
            })
            .unwrap_or(default_idx);
        println!(
            "{name:31} default 0.40: lost {} probes {}/{} rms {:.3} inv {:.3}  |  agent {:.2}: lost {} probes {}/{} rms {:.3} inv {:.3}  |  oracle {:.2}: lost {} probes {}/{} rms {:.3}",
            trials[default_idx]["truth"]["features_lost"],
            trials[default_idx]["truth"]["probes_passed"],
            trials[default_idx]["truth"]["probes"],
            trials[default_idx]["truth"]["rms_mm"].as_f64().unwrap_or(-1.0),
            views[default_idx]["invented_share"],
            views[agent_idx]["cell_mm"].as_f64().unwrap_or(0.0),
            trials[agent_idx]["truth"]["features_lost"],
            trials[agent_idx]["truth"]["probes_passed"],
            trials[agent_idx]["truth"]["probes"],
            trials[agent_idx]["truth"]["rms_mm"].as_f64().unwrap_or(-1.0),
            views[agent_idx]["invented_share"],
            views[oracle_idx]["cell_mm"].as_f64().unwrap_or(0.0),
            trials[oracle_idx]["truth"]["features_lost"],
            trials[oracle_idx]["truth"]["probes_passed"],
            trials[oracle_idx]["truth"]["probes"],
            trials[oracle_idx]["truth"]["rms_mm"].as_f64().unwrap_or(-1.0),
        );
        rows.push(json!({
            "scene": name,
            "case": "solid-cell",
            "default": default_idx,
            "agent": agent_idx,
            "oracle": oracle_idx,
            "tool_calls": trials.len(),
            "seconds": round(trials.iter().map(|t| t["truth"]["seconds"].as_f64().unwrap_or(0.0)).sum::<f64>() as f32),
            "trials": trials,
        }));
    }
    rows
}

// ---------------------------------------------------------------------------------------------
// Plane Cut: table or grid, and the margin

/// Points in one connected piece at a 2 mm grid (6-neighbours), for the cut's report.
fn pieces_2mm(points: impl Iterator<Item = Vec3>) -> (usize, usize, usize) {
    let mut cells: HashMap<[i32; 3], u32> = HashMap::new();
    let mut parent: Vec<u32> = Vec::new();
    fn find(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i {
            let g = p[p[i as usize] as usize];
            p[i as usize] = g;
            i = g;
        }
        i
    }
    for p in points.filter(|p| p.is_finite()) {
        let key = [
            (p.x / 2.0).floor() as i32,
            (p.y / 2.0).floor() as i32,
            (p.z / 2.0).floor() as i32,
        ];
        if let Some(&i) = cells.get(&key) {
            let _ = find(&mut parent, i);
            continue;
        }
        let i = parent.len() as u32;
        parent.push(i);
        cells.insert(key, i);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(&j) = cells.get(&[key[0] + dx, key[1] + dy, key[2] + dz]) {
                        let (a, b) = (find(&mut parent, i), find(&mut parent, j));
                        if a != b {
                            parent[b as usize] = a;
                        }
                    }
                }
            }
        }
    }
    let mut sizes: HashMap<u32, usize> = HashMap::new();
    for key in cells.keys() {
        let r = find(&mut parent, cells[key]);
        *sizes.entry(r).or_default() += 1;
    }
    let largest = sizes.values().copied().max().unwrap_or(0);
    let total: usize = sizes.values().sum();
    (sizes.len(), largest, total)
}

/// The app's Plane Cut from the grid fallback plane (lowest point, +Z) at `margin`: no table.
fn grid_cut(points: &[scancraft_core::Point3D], margin: f32) -> app::PlaneCut {
    let t = Instant::now();
    let stride = (points.len() / app::PLANE_CUT_SAMPLE).max(1);
    let sample: Vec<&scancraft_core::Point3D> = points.iter().step_by(stride).collect();
    let low = sample
        .iter()
        .filter(|p| p.position.iter().all(|v| v.is_finite()))
        .map(|p| p.position[2])
        .fold(f32::INFINITY, f32::min);
    let c = sample
        .iter()
        .filter(|p| p.position.iter().all(|v| v.is_finite()))
        .map(|p| Vec3::from(p.position))
        .sum::<Vec3>()
        / sample.len().max(1) as f32;
    let plane = SupportPlane {
        point: Vec3::new(c.x, c.y, low),
        normal: Vec3::Z,
    };
    let table = KnownTable::around(plane, margin, sample.iter().map(|p| Vec3::from(p.position)));
    let kept = points
        .iter()
        .map(|p| table.plane.height_of(Vec3::from(p.position)) >= margin)
        .collect();
    app::PlaneCut {
        fit: None,
        table,
        kept,
        face_not_table: false,
        seconds: t.elapsed().as_secs_f64(),
    }
}

/// What the `clean.plane_cut` tool would return, without truth.
fn cut_view(
    points: &[scancraft_core::Point3D],
    cut: &app::PlaneCut,
    iso: &app::Isolation,
    isolation_margin: f32,
    source: &str,
) -> Value {
    let kept_n = cut.kept.iter().filter(|k| **k).count();
    let (pieces, largest, cells_total) = pieces_2mm(
        iso.object
            .iter()
            .enumerate()
            .filter(|(_, o)| **o)
            .map(|(i, _)| Vec3::from(points[i].position)),
    );
    let n = points.len().max(1) as f64;
    // What the safety net sees: deleted points well below the plane whose surface is not parallel
    // to it (a body, not a table top) — computed here so the report can show it.
    let plane = &cut.table.plane;
    let (mut deleted, mut body) = (0usize, 0usize);
    for p in points {
        let h = plane.height_of(Vec3::from(p.position));
        if h < cut.table.margin_mm {
            deleted += 1;
            if h < -3.0 {
                let nrm = Vec3::from(p.normal);
                let flat = nrm.length() > 1e-6 && nrm.normalize().dot(plane.normal).abs() >= 0.87;
                body += (!flat) as usize;
            }
        }
    }
    json!({
        "source": source,
        "margin_mm": cut.table.margin_mm,
        "table_found": cut.fit.is_some(),
        "face_not_table": cut.face_not_table,
        "plane": { "point": plane.point.to_array(), "normal": plane.normal.to_array() },
        "fit": cut.fit.map(|f| json!({ "inliers": f.inliers, "rms_mm": round(f.rms_mm), "source": format!("{:?}", f.source) })),
        "kept": kept_n,
        "kept_share": round((kept_n as f64 / n) as f32),
        "deleted_share": round((deleted as f64 / n) as f32),
        "deep_body_share_of_deleted": if deleted == 0 { 0.0 } else { round(body as f32 / deleted as f32) },
        "isolation_kept": iso.kept,
        "isolation_fallback": iso.fallback,
        "isolation_margin": round(isolation_margin),
        "object_pieces": pieces,
        "largest_piece_share": if cells_total == 0 { 0.0 } else { round(largest as f32 / cells_total as f32) },
        "cut_seconds": round(cut.seconds as f32),
        "isolation_seconds": round(iso.seconds as f32),
    })
}

/// The agent's choice: a found table, an isolation that is sure, one dominant piece, and a cut
/// that does not delete most of the scan (over 75 % is not a table top seen from above, it is the
/// part itself); then the smallest margin, which leaves the most of the part. If every cut is
/// suspicious it declines to cut — keeping the scan intact beats deleting the body.
fn cut_agent_pick(views: &[Value]) -> usize {
    let good = |v: &Value| {
        v["table_found"].as_bool() == Some(true)
            && v["isolation_fallback"].as_bool() == Some(false)
            && v["largest_piece_share"].as_f64().unwrap_or(0.0) >= 0.9
            && v["deleted_share"].as_f64().unwrap_or(0.0) <= 0.75
    };
    let margin = |v: &Value| v["margin_mm"].as_f64().unwrap_or(1e9);
    if let Some(best) = (0..views.len())
        .filter(|&i| good(&views[i]))
        .min_by(|&a, &b| margin(&views[a]).total_cmp(&margin(&views[b])))
    {
        return best;
    }
    // No trustworthy cut: the "no cut" trial (the last one), or the default if it is not there.
    views
        .iter()
        .position(|v| v["source"] == "none")
        .unwrap_or_else(|| {
            views
                .iter()
                .position(|v| {
                    v["source"] == "auto"
                        && (v["margin_mm"].as_f64().unwrap_or(0.0) - 0.5).abs() < 1e-6
                })
                .unwrap_or(0)
        })
}

fn plane_cut_case(data: &Path, filter: &str) -> Vec<Value> {
    let margins = [0.2f32, 0.5, 1.0];
    let mut rows = Vec::new();
    for dir in scene_dirs(data, filter) {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let Some((_truth, passes, _)) = load_isolated(&dir) else {
            continue;
        };
        for pass in &passes {
            // Score with the labels: part = 0/1, table = 2.
            let Some(labels) = &pass.labels else { continue };
            let part_total = labels.iter().filter(|l| **l <= 1).count();
            let table_total = labels.iter().filter(|l| **l == LABEL_TABLE).count();
            let stray_total = labels.iter().filter(|l| **l == LABEL_STRAY).count();
            if part_total == 0 {
                continue;
            }
            let mut trials = Vec::new();
            for source in ["auto", "grid"] {
                for &margin in &margins {
                    let cut = if source == "auto" {
                        app::plane_cut(&pass.points, margin)
                    } else {
                        grid_cut(&pass.points, margin)
                    };
                    let (iso, isolation_margin) = app::isolate_after_cut(&pass.points, &cut);
                    let view = cut_view(&pass.points, &cut, &iso, isolation_margin, source);
                    let mut part_kept = 0usize;
                    let mut table_kept = 0usize;
                    let mut stray_kept = 0usize;
                    for (i, &l) in labels.iter().enumerate() {
                        if iso.object[i] {
                            if l <= 1 {
                                part_kept += 1;
                            } else if l == LABEL_TABLE {
                                table_kept += 1;
                            } else if l == LABEL_STRAY {
                                stray_kept += 1;
                            }
                        }
                    }
                    trials.push(json!({
                        "view": view,
                        "truth": {
                            "part_kept": part_kept,
                            "part_share": round(part_kept as f32 / part_total as f32),
                            "table_kept": table_kept,
                            "table_share": round(table_kept as f32 / table_total.max(1) as f32),
                            "stray_kept": stray_kept,
                            "stray_share": round(stray_kept as f32 / stray_total.max(1) as f32),
                        }
                    }));
                }
            }
            // The agent may also decline to cut: the whole pass stays, table and all.
            trials.push(json!({
                "view": {
                    "source": "none", "margin_mm": 0.0, "table_found": false, "face_not_table": false,
                    "plane": Value::Null, "fit": Value::Null,
                    "kept": pass.points.len(), "kept_share": 1.0, "deleted_share": 0.0, "deep_body_share_of_deleted": 0.0,
                    "isolation_kept": pass.points.len(), "isolation_fallback": false, "isolation_margin": 0.0,
                    "object_pieces": 1, "largest_piece_share": 1.0,
                    "cut_seconds": 0.0, "isolation_seconds": 0.0,
                },
                "truth": { "part_kept": part_total, "part_share": 1.0, "table_kept": table_total, "table_share": if table_total == 0 { 0.0 } else { 1.0 },
                           "stray_kept": stray_total, "stray_share": if stray_total == 0 { 0.0 } else { 1.0 } }
            }));
            let views: Vec<Value> = trials.iter().map(|t| t["view"].clone()).collect();
            let default_idx = views
                .iter()
                .position(|v| {
                    v["source"] == "auto"
                        && (v["margin_mm"].as_f64().unwrap_or(0.0) - 0.5).abs() < 1e-6
                })
                .unwrap_or(0);
            let agent_idx = cut_agent_pick(&views);
            // Oracle: keep the most part with no table beyond noise (0.2 %) and no more strays
            // than the default — otherwise "keep more of the part" could just keep more junk.
            let default_strays = trials[default_idx]["truth"]["stray_share"]
                .as_f64()
                .unwrap_or(1.0);
            let oracle_idx = (0..trials.len())
                .filter(|&i| {
                    trials[i]["truth"]["table_share"].as_f64().unwrap_or(1.0) <= 0.002
                        && trials[i]["truth"]["stray_share"].as_f64().unwrap_or(1.0)
                            <= default_strays + 1e-9
                })
                .max_by(|&a, &b| {
                    let p = |v: &Value| v["truth"]["part_share"].as_f64().unwrap_or(0.0);
                    p(&trials[a]).total_cmp(&p(&trials[b]))
                })
                .unwrap_or(default_idx);
            let t = |i: usize, k: &str| trials[i]["truth"][k].as_f64().unwrap_or(-1.0);
            println!(
                "{name:31} pass {}: default {} {:.1}: part {:.4} table {:.4} strays {:.4}  |  agent {} {:.1}: part {:.4} table {:.4} strays {:.4}  |  oracle {} {:.1}: part {:.4}",
                pass.id,
                views[default_idx]["source"].as_str().unwrap_or("?"),
                views[default_idx]["margin_mm"].as_f64().unwrap_or(0.0),
                t(default_idx, "part_share"),
                t(default_idx, "table_share"),
                t(default_idx, "stray_share"),
                views[agent_idx]["source"].as_str().unwrap_or("?"),
                views[agent_idx]["margin_mm"].as_f64().unwrap_or(0.0),
                t(agent_idx, "part_share"),
                t(agent_idx, "table_share"),
                t(agent_idx, "stray_share"),
                views[oracle_idx]["source"].as_str().unwrap_or("?"),
                views[oracle_idx]["margin_mm"].as_f64().unwrap_or(0.0),
                t(oracle_idx, "part_share"),
            );
            rows.push(json!({
                "scene": name,
                "pass": pass.id,
                "case": "plane-cut",
                "default": default_idx,
                "agent": agent_idx,
                "oracle": oracle_idx,
                "tool_calls": trials.len(),
                "trials": trials,
            }));
        }
    }
    rows
}

/// `plane-cut-real <out dir> <scan.ply>...`: the same margin/table trials on a real scan, which
/// has no labels and no truth. The report therefore describes the loop's *decisions* (which
/// margin it takes, whether isolation stays sure) and cannot score part or table kept.
fn plane_cut_real(files: &[&String]) -> Vec<Value> {
    let margins = [0.2f32, 0.5, 1.0];
    let mut rows = Vec::new();
    for file in files {
        let path = Path::new(file);
        let points = match scancraft_io::load_ply(path) {
            Ok((cloud, _)) => cloud.points,
            Err(e) => {
                eprintln!("{}: {e}", path.display());
                continue;
            }
        };
        let no_cut = json!({
            "source": "none", "margin_mm": 0.0, "table_found": false, "face_not_table": false,
            "plane": Value::Null, "fit": Value::Null,
            "kept": points.len(), "kept_share": 1.0, "deleted_share": 0.0, "deep_body_share_of_deleted": 0.0,
            "isolation_kept": points.len(), "isolation_fallback": false, "isolation_margin": 0.0,
            "object_pieces": 1, "largest_piece_share": 1.0,
            "cut_seconds": 0.0, "isolation_seconds": 0.0,
        });
        let mut trials = Vec::new();
        for source in ["auto", "grid"] {
            for &margin in &margins {
                let cut = if source == "auto" {
                    app::plane_cut(&points, margin)
                } else {
                    grid_cut(&points, margin)
                };
                let (iso, isolation_margin) = app::isolate_after_cut(&points, &cut);
                let view = cut_view(&points, &cut, &iso, isolation_margin, source);
                trials.push(json!({ "view": view, "truth": Value::Null }));
            }
        }
        trials.push(json!({ "view": no_cut, "truth": Value::Null }));
        let views: Vec<Value> = trials.iter().map(|t| t["view"].clone()).collect();
        let default_idx = views
            .iter()
            .position(|v| {
                v["source"] == "auto" && (v["margin_mm"].as_f64().unwrap_or(0.0) - 0.5).abs() < 1e-6
            })
            .unwrap_or(0);
        let agent_idx = cut_agent_pick(&views);
        // The three Revo scans share a file name (`raw_preview.ply`), so keep the folder.
        let name = match (path.parent().and_then(Path::file_name), path.file_stem()) {
            (Some(dir), Some(stem)) => {
                format!("{}/{}", dir.to_string_lossy(), stem.to_string_lossy())
            }
            (None, Some(stem)) => stem.to_string_lossy().to_string(),
            _ => path.display().to_string(),
        };
        // Real tables are noisy: report the band a 0.2 mm margin keeps and a 0.5 mm margin
        // deletes, and how much of it is flat (normal parallel to the cut plane, i.e. table).
        let mut band_line = String::new();
        if let Some(v) = views.iter().find(|v| {
            v["source"] == "auto" && (v["margin_mm"].as_f64().unwrap_or(0.0) - 0.5).abs() < 1e-6
        }) {
            if let (Some(p), Some(n)) = (
                v["plane"]["point"].as_array(),
                v["plane"]["normal"].as_array(),
            ) {
                let num =
                    |a: &[Value], i: usize| a.get(i).and_then(Value::as_f64).unwrap_or(0.0) as f32;
                let (p, n) = (
                    Vec3::new(num(p, 0), num(p, 1), num(p, 2)),
                    Vec3::new(num(n, 0), num(n, 1), num(n, 2)),
                );
                let (mut band, mut flat) = (0usize, 0usize);
                for q in &points {
                    let h = (Vec3::from(q.position) - p).dot(n);
                    if (0.2..0.5).contains(&h) {
                        band += 1;
                        let qn = Vec3::from(q.normal);
                        if qn.length() > 1e-6 && qn.normalize().dot(n).abs() >= 0.87 {
                            flat += 1;
                        }
                    }
                }
                band_line = format!(
                    " | band 0.2-0.5 mm: {band} points, {:.0} % flat",
                    100.0 * flat as f64 / band.max(1) as f64
                );
            }
        }
        let show = |i: usize| {
            let v = &views[i];
            format!(
                "{} {}: kept {} ({:.3}) deleted {:.3} table {} fallback {} pieces {} largest {:.3}",
                v["source"].as_str().unwrap_or("?"),
                v["margin_mm"].as_f64().unwrap_or(0.0),
                v["kept"],
                v["kept_share"].as_f64().unwrap_or(0.0),
                v["deleted_share"].as_f64().unwrap_or(0.0),
                v["table_found"],
                v["isolation_fallback"],
                v["object_pieces"],
                v["largest_piece_share"].as_f64().unwrap_or(0.0),
            )
        };
        println!(
            "{name:31} default {}  |  agent {}{band_line}",
            show(default_idx),
            show(agent_idx)
        );
        rows.push(json!({
            "scene": name,
            "pass": 0,
            "case": "plane-cut-real",
            "default": default_idx,
            "agent": agent_idx,
            "tool_calls": trials.len(),
            "trials": trials,
        }));
    }
    rows
}

// ---------------------------------------------------------------------------------------------
// Alignment: the candidates of Align Pass, judged by the listed markers and by quality

/// Listed markers of a pass in its own frame (centre, normal).
fn pass_markers(p: &PassData) -> Vec<(Vec3, Vec3)> {
    p.markers
        .iter()
        .filter_map(|m| m.normal.filter(|n| n.is_finite()).map(|n| (m.centre, n)))
        .collect()
}

/// Matched markers of a moving pass under `t` against the reference pass placed by `t_ref`, as
/// `real_data.rs` matches them: mutual nearest within 3 mm facing the same way. Returns the pairs
/// (moving pass frame, reference project frame).
fn marker_pairs(
    moving: &PassData,
    t: &Transform,
    reference: &PassData,
    t_ref: &Transform,
) -> Vec<(Vec3, Vec3)> {
    let mm = pass_markers(moving);
    let rm = pass_markers(reference);
    let rp: Vec<(Vec3, Vec3)> = rm
        .iter()
        .map(|(c, n)| {
            (
                t_ref.transform_point3(*c),
                (t_ref.rotation * *n).normalize(),
            )
        })
        .collect();
    let mp: Vec<(Vec3, Vec3)> = mm
        .iter()
        .map(|(c, n)| (t.transform_point3(*c), (t.rotation * *n).normalize()))
        .collect();
    let nearest = |a: &Vec3, list: &[(Vec3, Vec3)], used: &mut Vec<bool>| -> Option<usize> {
        let mut best: Option<(f32, usize)> = None;
        for (i, (b, _)) in list.iter().enumerate() {
            if used[i] {
                continue;
            }
            let d = a.distance(*b);
            if d < 3.0 && best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, i));
            }
        }
        best.map(|(_, i)| i)
    };
    let mut used_m = vec![false; mp.len()];
    let mut used_r = vec![false; rp.len()];
    let mut pairs = Vec::new();
    for (i, (c, n)) in mp.iter().enumerate() {
        let Some(j) = nearest(c, &rp, &mut used_r) else {
            continue;
        };
        if rp[j].1.dot(*n) < 0.866 {
            continue;
        }
        // Mutual.
        let mut back = vec![false; mp.len()];
        back[i] = true;
        if nearest(&rp[j].0, &mp, &mut back) != Some(i) {
            continue;
        }
        used_m[i] = true;
        used_r[j] = true;
        pairs.push((mm[i].0, rm[j].0));
    }
    pairs
}

/// Marker evidence under a candidate: matches, and the best fit of the matched markers against
/// the candidate (rotation difference in deg, RMS displacement on the matched markers in mm).
fn marker_evidence(
    moving: &PassData,
    reference: &PassData,
    t_ref: &Transform,
    t: &Transform,
) -> Value {
    let pairs = marker_pairs(moving, t, reference, t_ref);
    if pairs.len() < 4 {
        return json!({ "marker_matches": pairs.len() });
    }
    match scancraft_align::horn::horn(&pairs) {
        Some(fit) => {
            let deg = scancraft_align::rotation_angle(fit.rotation, t.rotation) as f64;
            let pts: Vec<Vec3> = pairs.iter().map(|(a, _)| *a).collect();
            let rms = scancraft_align::rms_displacement_on(&fit, t, &pts);
            json!({ "marker_matches": pairs.len(), "marker_fit_deg": round(deg as f32), "marker_fit_rms_mm": round(rms) })
        }
        None => {
            json!({ "marker_matches": pairs.len(), "marker_fit_deg": Value::Null, "marker_fit_rms_mm": Value::Null })
        }
    }
}

/// One candidate from the `align.report` tool's view: quality and the marker evidence.
fn align_view(
    moving: &PassData,
    reference: &PassData,
    src: &scancraft_align::PassCloud,
    tgt: &scancraft_align::PassCloud,
    t_ref: &Transform,
    t: &Transform,
    rank_score: f32,
    robust: &scancraft_align::RobustAlignment,
    kind: &str,
) -> Value {
    let q = scancraft_align::quality::evaluate(
        src,
        tgt,
        t,
        scancraft_align::quality::QualityConfig::for_sample(1.0),
    );
    let mut v = json!({
        "kind": kind,
        "score": round(rank_score),
        "quality_score": round(q.score()),
        "verdict": q.verdict().label(),
        "overlap": round(q.overlap),
        "inliers": q.inliers,
        "rmse_mm": round(q.rmse_mm),
        "visibility_conflict": round(q.visibility_conflict),
        "below_support": round(q.below_support),
        "slide_mm": round(q.slide_mm),
        "shell": q.shell.map(|w| json!({ "pairs": w.pairs, "fraction": round(w.fraction), "offset_mm": round(w.offset_mm), "iqr_mm": round(w.iqr_mm), "piercing": round(w.piercing), "is_wall": w.is_wall() })),
        "consistent": robust.consistent,
        "ambiguity_ratio": robust.ambiguity.map(|a| round(a.ratio)),
    });
    let ev = marker_evidence(moving, reference, t_ref, t);
    v["markers"] = ev;
    v
}

/// The agent's choice among the candidates, using the part the user described ("a thin plate"):
///
/// 1. a candidate whose two passes pair as the two faces of a wall (the `align.compare` shell:
///    at least 1000 opposite-facing pairs covering half the pass, 1-6 mm apart, IQR <= 0.3 mm,
///    nothing piercing) explains the data as a thin plate; if the default does not, the tightest
///    such pairing wins;
/// 2. else listed markers matching under the candidate (at least four, fit within 1.5 mm);
/// 3. else keep the app's default (the best-ranked candidate).
fn align_agent_pick(views: &[Value], default_idx: usize) -> usize {
    // A thin plate's two faces: the opposite-facing pairing must cover most of the moving pass,
    // be 1-6 mm apart and tight. (A single sticker ring or a plate turned onto its own other face
    // also pairs a few faces; neither covers half the pass with an IQR below 0.3 mm.)
    let wall = |v: &Value| {
        let s = &v["shell"];
        s["pairs"].as_u64().unwrap_or(0) >= 1000
            && s["fraction"].as_f64().unwrap_or(0.0) >= 0.5
            && s["iqr_mm"].as_f64().unwrap_or(1e9) <= 0.3
            && s["piercing"].as_f64().unwrap_or(1.0) <= 0.01
            && (-6.0..=-1.0).contains(&s["offset_mm"].as_f64().unwrap_or(0.0))
    };
    let wall_iqr = |v: &Value| v["shell"]["iqr_mm"].as_f64().unwrap_or(1e9);
    if wall(&views[default_idx]) {
        return default_idx;
    }
    if let Some(best) = (0..views.len())
        .filter(|&i| wall(&views[i]))
        .min_by(|&a, &b| wall_iqr(&views[a]).total_cmp(&wall_iqr(&views[b])))
    {
        return best;
    }
    let evid = |v: &Value| v["markers"]["marker_matches"].as_u64().unwrap_or(0);
    if let Some(best) = (0..views.len())
        .filter(|&i| {
            evid(&views[i]) >= 4
                && views[i]["markers"]["marker_fit_rms_mm"]
                    .as_f64()
                    .unwrap_or(1e9)
                    <= 1.5
        })
        .min_by(|&a, &b| {
            let k = |v: &Value| {
                (
                    evid(v),
                    std::cmp::Reverse(
                        ((v["markers"]["marker_fit_rms_mm"].as_f64().unwrap_or(1e9)) * 1000.0)
                            as i64,
                    ),
                )
            };
            k(&views[a]).cmp(&k(&views[b]))
        })
    {
        return best;
    }
    default_idx
}

fn align_case(data: &Path, filter: &str) -> Vec<Value> {
    let mut rows = Vec::new();
    for dir in scene_dirs(data, filter) {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let Some((_truth, passes, isolations)) = load_cleaned(&dir) else {
            continue;
        };
        if passes.len() < 2 {
            continue;
        }
        let poses: Vec<Transform> = passes
            .iter()
            .map(|p| app::to_transform(&p.pass_to_part))
            .collect();
        let placed = app::place(&passes, &isolations, &poses, false);
        for i in 1..passes.len() {
            let mut moving = placed[i].clone();
            moving.transform = Transform::default();
            let t = Instant::now();
            let robust = match app::auto_align_full(&moving, &placed[0]) {
                Ok(r) => r,
                Err(e) => {
                    println!("{name:31} pass {}: align failed: {e}", passes[i].id);
                    continue;
                }
            };
            let default_transform = robust.transform();
            let (src, tgt) = app::align_clouds(&moving, &placed[0]);
            let mut trials = Vec::new();
            for (kind, cands) in [
                ("candidate", &robust.candidates),
                ("alternative", &robust.alternatives),
            ] {
                for c in cands {
                    let tr = c.alignment.transform;
                    let view = align_view(
                        &passes[i],
                        &passes[0],
                        &src,
                        &tgt,
                        &poses[0],
                        &tr,
                        c.score(),
                        &robust,
                        kind,
                    );
                    let err = pose_error(&tr, &poses[i], &passes[i].points);
                    trials.push(json!({ "view": view, "truth": { "rotation_deg": round(err.0), "translation_mm": round(err.1) } }));
                }
            }
            // The best result as its own entry (it may be a candidate, but it is what the app uses).
            let dv = align_view(
                &passes[i],
                &passes[0],
                &src,
                &tgt,
                &poses[0],
                &default_transform,
                robust.best.score(),
                &robust,
                "best",
            );
            let de = pose_error(&default_transform, &poses[i], &passes[i].points);
            let default_idx = trials.len();
            trials.push(json!({ "view": dv, "truth": { "rotation_deg": round(de.0), "translation_mm": round(de.1) } }));
            let views: Vec<Value> = trials.iter().map(|t| t["view"].clone()).collect();
            let agent_idx = align_agent_pick(&views, default_idx);
            let oracle_idx = (0..trials.len())
                .min_by(|&a, &b| {
                    let k = |v: &Value| {
                        let r = v["truth"]["rotation_deg"].as_f64().unwrap_or(1e9);
                        let m = v["truth"]["translation_mm"].as_f64().unwrap_or(1e9);
                        ((r * 10.0) as i64, (m * 10.0) as i64)
                    };
                    k(&trials[a]).cmp(&k(&trials[b]))
                })
                .unwrap_or(default_idx);
            let tr = |i: usize, k: &str| trials[i]["truth"][k].as_f64().unwrap_or(-1.0);
            println!(
                "{name:31} pass {}: default ({}) {:.2}° {:.2}mm  |  agent {} {:.2}° {:.2}mm  |  oracle {:.2}° {:.2}mm  |  {} cands {:.1}s",
                passes[i].id,
                views[default_idx]["markers"]["marker_matches"],
                tr(default_idx, "rotation_deg"),
                tr(default_idx, "translation_mm"),
                views[agent_idx]["kind"].as_str().unwrap_or("?"),
                tr(agent_idx, "rotation_deg"),
                tr(agent_idx, "translation_mm"),
                tr(oracle_idx, "rotation_deg"),
                tr(oracle_idx, "translation_mm"),
                trials.len(),
                t.elapsed().as_secs_f32(),
            );
            rows.push(json!({
                "scene": name,
                "pass": passes[i].id,
                "case": "align",
                "default": default_idx,
                "agent": agent_idx,
                "oracle": oracle_idx,
                "tool_calls": trials.len(),
                "seconds": round(t.elapsed().as_secs_f32()),
                "trials": trials,
            }));
        }
    }
    rows
}

/// (rotation error deg, RMS displacement mm) of `found` against the true pose on the pass points.
fn pose_error(
    found: &Transform,
    truth: &Transform,
    points: &[scancraft_core::Point3D],
) -> (f32, f32) {
    let rot = scancraft_align::rotation_angle(found.rotation, truth.rotation).to_degrees();
    let step = (points.len() / 5000).max(1);
    let probe: Vec<Vec3> = points
        .iter()
        .step_by(step)
        .map(|p| Vec3::from(p.position))
        .collect();
    (
        rot,
        scancraft_align::rms_displacement_on(found, truth, &probe),
    )
}
