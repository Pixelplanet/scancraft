//! Measurements of the Clean stage on the synthetic scenes (`crates/scancraft-synth`), as ignored
//! tests: they need the generated scenes.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth
//! SCANCRAFT_SYNTH_DATA=$HOME/synth cargo test --release -p scancraft -- --ignored clean_eval --nocapture --test-threads 1
//! ```
//!
//! - `clean_eval_p1_object_set`: passes holding only the part (every table, clutter and stray
//!   point dropped by the generator's labels, as a perfect Clean would leave them). Before P1 the
//!   automatic isolation (`isolation::mask_for`) segmented them again at Align, Merge and Make
//!   Solid; with the object set by the user it keeps them whole. Per pass: part points, what
//!   Merge's and Make Solid's input keep of them (automatic / object set), and the merged model
//!   of all passes at their true poses (points: automatic / object set / whole scene).
//! - `clean_eval_p4_strays`: Remove Strays (`removal::stray_flags`) on each pass's own points, as
//!   imported and as left by a perfect object choice (part and strays only): strays removed of
//!   all strays, part points removed of all part points; and where the part points it removes on
//!   `shell_two_pass` lie (nearest truth feature, thin walls seen from both sides).
//!
//! `SCANCRAFT_CLEAN_EVAL_SCENES` (comma-separated, parts of names) picks other scenes for P1.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use glam::{DVec3, Vec3};
use scancraft_core::{Point3D, PointCloud};
use scancraft_synth::app_pipeline::{self, PassData};
use scancraft_synth::write::Truth;

use crate::app::{ScanCraftApp, StartConnection};
use crate::isolation;
use crate::model::{CloudLayer, ScanPass};
use crate::project::{AlignMethod, AlignState, PassMeta};

fn data_dir() -> Option<PathBuf> {
    let d = std::env::var_os("SCANCRAFT_SYNTH_DATA").map(PathBuf::from);
    if d.is_none() {
        eprintln!("SCANCRAFT_SYNTH_DATA not set: skipped");
    }
    d
}

fn scenes(data: &Path, wanted: &[String]) -> Vec<PathBuf> {
    let mut all: Vec<PathBuf> = std::fs::read_dir(data).expect("read the data dir").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
    all.sort();
    all.into_iter().filter(|p| wanted.is_empty() || wanted.iter().any(|w| p.file_name().is_some_and(|n| n.to_string_lossy() == *w))).collect()
}

fn is_part(label: u8) -> bool {
    label <= 1
}

/// An app with `passes` (their points, kept by `keep`) placed at their true poses, each an
/// imported scan cleaned to the kept points, the object set by the user or not.
fn app_with(passes: &[PassData], keep: impl Fn(u8) -> bool, object_set: bool) -> ScanCraftApp {
    let rt = Arc::new(tokio::runtime::Runtime::new().unwrap());
    let mut app = ScanCraftApp::new(rt, StartConnection::None, None);
    for (i, p) in passes.iter().enumerate() {
        let labels = p.labels.as_ref().expect("labels");
        let kept: Vec<Point3D> = p.points.iter().zip(labels).filter(|(_, l)| keep(**l)).map(|(q, _)| *q).collect();
        let transform = app_pipeline::to_transform(&p.pass_to_part);
        let mut meta = PassMeta::imported(format!("{}.ply", p.name));
        meta.transform = transform;
        meta.alignment = if i == 0 { AlignState::Reference } else { AlignState::aligned(AlignMethod::Auto, None) };
        meta.object_set = object_set;
        let edit = Arc::new(PointCloud::from_points(kept.clone()));
        app.passes.push(ScanPass {
            id: i as u32 + 1,
            name: p.name.clone(),
            layer: CloudLayer::new(PointCloud::from_points(crate::project::place(kept, &transform)), (1 << 40) + i as u64),
            frames: 0,
            tracker: Arc::new(std::sync::Mutex::new(scancraft_slam::Tracker::new())),
            keyframes: Vec::new(),
            meta,
            tinted: None,
            mask: isolation::cache_for(None, object_set),
            surface: Some(Arc::new(PointCloud::from_points(p.points.clone()))),
            edit: Some(edit),
            rgb_keyframes: Vec::new(),
            markers: Vec::new(),
        });
    }
    app
}

/// What Merge's input and Make Solid's input keep of pass `i` (points).
fn inputs_kept(app: &ScanCraftApp, i: usize) -> (usize, usize) {
    let p = &app.passes[i];
    let merge = isolation::pass_input(p.source().pass_cloud().unwrap(), &p.mask, false).points.len();
    let solid = crate::app::project_ops::solid_surfels(&p.source(), &p.mask, false).unwrap().len();
    (merge, solid)
}

fn merged_points(app: &mut ScanCraftApp) -> usize {
    app.merge_passes();
    let t0 = Instant::now();
    while app.busy.is_some() && t0.elapsed() < Duration::from_secs(600) {
        app.poll_jobs();
        std::thread::sleep(Duration::from_millis(20));
    }
    app.merged.as_ref().map_or(0, |m| m.layer.len())
}

fn pct(a: usize, b: usize) -> f64 {
    if b == 0 { 0.0 } else { 100.0 * a as f64 / b as f64 }
}

fn write_out(name: &str, text: &str) {
    if let Some(dir) = std::env::var_os("SCANCRAFT_CLEAN_EVAL_OUT").map(PathBuf::from) {
        let _ = std::fs::create_dir_all(&dir);
        let _ = std::fs::write(dir.join(name), text);
    }
}

#[test]
#[ignore = "needs SCANCRAFT_SYNTH_DATA (generated synthetic scenes)"]
fn clean_eval_p1_object_set() {
    let Some(data) = data_dir() else { return };
    let wanted: Vec<String> = match std::env::var("SCANCRAFT_CLEAN_EVAL_SCENES") {
        Ok(s) => s.split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect(),
        Err(_) => ["thin_fins", "plate_screws_bosses_ribs", "ball_r15_markers", "ball_r15_marker_holes", "grazing_cylinder_r30", "dome_density_steps", "dome_r60_noise_010", "shell_two_pass"].iter().map(|s| s.to_string()).collect(),
    };
    let mut text = String::from("P1: passes cleaned to the part only (labels), what Align/Merge/Make Solid take of them\n");
    text.push_str(&format!("{:<28} {:>4} {:>8} {:>18} {:>18} {:>10} | merged: {:>8} {:>8} {:>8}\n", "scene", "pass", "part", "merge in (auto)", "solid in (auto)", "set", "auto", "set", "whole"));
    text.push_str("(unsure: the automatic isolation says it is not sure, shown in Clean; fallback: no object told apart, everything kept)\n");
    let mut failures = Vec::new();
    for dir in scenes(&data, &wanted) {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let truth = Truth::load(&dir).expect("truth");
        let passes = app_pipeline::load_passes(&dir, &truth).expect("passes");
        let auto = app_with(&passes, is_part, false);
        let set = app_with(&passes, is_part, true);
        let mut rows = Vec::new();
        for i in 0..passes.len() {
            let part = auto.passes[i].layer.len();
            let (m_auto, s_auto) = inputs_kept(&auto, i);
            let (m_set, s_set) = inputs_kept(&set, i);
            if m_set != part || s_set != part {
                failures.push(format!("{name} pass {}: object set keeps {m_set} / {s_set} of {part}", i + 1));
            }
            let flag = match isolation::cached(&auto.passes[i].mask) {
                Some(m) if m.fallback => "fallback".to_string(),
                Some(m) => m.unsure.map_or(String::new(), |u| format!("unsure ({u:?})")),
                None => String::new(),
            };
            rows.push((i + 1, part, m_auto, s_auto, m_set, flag));
        }
        let (mut auto, mut set) = (auto, set);
        let merged_auto = merged_points(&mut auto);
        let merged_set = merged_points(&mut set);
        set.settings.whole_scene = true;
        let merged_whole = merged_points(&mut set);
        for (k, (pass, part, m_auto, s_auto, m_set, flag)) in rows.into_iter().enumerate() {
            let merged = if k == 0 { format!("{merged_auto:>8} {merged_set:>8} {merged_whole:>8}") } else { String::new() };
            text.push_str(&format!(
                "{:<28} {:>4} {:>8} {:>9} {:>6.1} % {:>9} {:>6.1} % {:>10} | merged: {merged} {flag}\n",
                if k == 0 { name.as_str() } else { "" },
                pass,
                part,
                m_auto,
                pct(m_auto, part),
                s_auto,
                pct(s_auto, part),
                m_set
            ));
        }
        if merged_set != merged_whole {
            failures.push(format!("{name}: merged with the object set {merged_set}, whole scene {merged_whole}"));
        }
    }
    println!("{text}");
    write_out("p1_object_set.txt", &text);
    assert!(failures.is_empty(), "{failures:#?}");
}

/// Wall thickness behind a surface point (part frame, outward normal from the truth): how far
/// inside the part the line along the inward normal stays (mm, up to `max`).
fn wall_behind(truth: &Truth, p: DVec3, max: f64) -> f64 {
    let sdf = |q: DVec3| truth.part.sdf(q);
    let e = 1e-3;
    let g = DVec3::new(sdf(p + DVec3::X * e) - sdf(p - DVec3::X * e), sdf(p + DVec3::Y * e) - sdf(p - DVec3::Y * e), sdf(p + DVec3::Z * e) - sdf(p - DVec3::Z * e));
    let n = g.normalize_or_zero();
    let mut s = 0.05;
    while s < max {
        if sdf(p - n * s) > 0.0 && s > 0.2 {
            return s;
        }
        s += 0.05;
    }
    max
}

#[test]
#[ignore = "needs SCANCRAFT_SYNTH_DATA (generated synthetic scenes)"]
fn clean_eval_p4_strays() {
    let Some(data) = data_dir() else { return };
    let mut text = String::from("P4: Remove Strays per pass (Make Solid's behind_strays on the pass's own points)\n");
    text.push_str(&format!("{:<20} {:>4} {:<16} {:>18} {:>22} {:>16}\n", "scene", "pass", "input", "strays removed", "part points removed", "table removed"));
    let mut checks: Vec<((String, f64, f64), f64, f64)> = Vec::new();
    for dir in scenes(&data, &["flat_laser_strays".to_string(), "shell_two_pass".to_string()]) {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let truth = Truth::load(&dir).expect("truth");
        let passes = app_pipeline::load_passes(&dir, &truth).expect("passes");
        for p in &passes {
            let labels = p.labels.as_ref().expect("labels");
            for (input, keep) in [("as imported", (|_: u8| true) as fn(u8) -> bool), ("part + strays", |l: u8| l != 2)] {
                let idx: Vec<usize> = (0..p.points.len()).filter(|&i| keep(labels[i])).collect();
                let cloud = PointCloud::from_points(idx.iter().map(|&i| p.points[i]).collect());
                let flags = crate::removal::stray_flags(&cloud);
                let count = |f: &dyn Fn(u8) -> bool, removed: bool| idx.iter().zip(&flags).filter(|(i, r)| f(labels[**i]) && (!removed || **r)).count();
                let (strays, strays_rm) = (count(&|l| l == 3, false), count(&|l| l == 3, true));
                let (part, part_rm) = (count(&|l| is_part(l), false), count(&|l| is_part(l), true));
                let (table, table_rm) = (count(&|l| l == 2, false), count(&|l| l == 2, true));
                // Limits for the passes the brief names (as imported).
                if input == "as imported" && strays > 0 {
                    let limits = if name == "flat_laser_strays" { (90.0, 0.2) } else { (60.0, 0.5) };
                    checks.push(((format!("{name} pass {}", p.id), pct(strays_rm, strays), pct(part_rm, part)), limits.0, limits.1));
                }
                text.push_str(&format!(
                    "{:<20} {:>4} {:<16} {:>6} of {:>5} {:>4.0} % {:>6} of {:>6} {:>5.2} % {:>6} of {:>6}\n",
                    name,
                    p.id,
                    input,
                    strays_rm,
                    strays,
                    pct(strays_rm, strays),
                    part_rm,
                    part,
                    pct(part_rm, part),
                    table_rm,
                    table
                ));
                // Where the part points it takes lie (part frame).
                if input == "as imported" && part_rm > 0 {
                    let mut by_kind: std::collections::BTreeMap<String, usize> = Default::default();
                    for (k, &i) in idx.iter().enumerate() {
                        if !(flags[k] && is_part(labels[i])) {
                            continue;
                        }
                        let q = p.pass_to_part.apply(Vec3::from(p.points[i].position).as_dvec3());
                        let near = truth
                            .features
                            .iter()
                            .flat_map(|f| f.probes.iter().map(move |pr| (f, DVec3::from_array(pr.point).distance(q))))
                            .filter(|(_, d)| *d <= 3.0)
                            .min_by(|a, b| a.1.total_cmp(&b.1))
                            .map(|(f, _)| f.kind.clone());
                        let wall = wall_behind(&truth, q, 3.0);
                        let key = match (near, wall < 1.8) {
                            (Some(k), true) => format!("{k} (wall {:.1} mm)", (wall * 2.0).round() / 2.0),
                            (Some(k), false) => k,
                            (None, true) => format!("thin wall {:.1} mm", (wall * 2.0).round() / 2.0),
                            (None, false) => "elsewhere".to_string(),
                        };
                        *by_kind.entry(key).or_default() += 1;
                    }
                    // How far off the true surface they are, against all part points of the pass.
                    let off = |i: usize| truth.part.sdf(p.pass_to_part.apply(Vec3::from(p.points[i].position).as_dvec3())).abs();
                    let mut removed_off: Vec<f64> = idx.iter().zip(&flags).filter(|(i, r)| **r && is_part(labels[**i])).map(|(i, _)| off(*i)).collect();
                    let mut all_off: Vec<f64> = idx.iter().filter(|i| is_part(labels[**i])).map(|i| off(*i)).collect();
                    removed_off.sort_by(f64::total_cmp);
                    all_off.sort_by(f64::total_cmp);
                    let share = |v: &[f64], t: f64| pct(v.iter().filter(|d| **d > t).count(), v.len());
                    text.push_str(&format!(
                        "      off the true surface: removed part points median {:.3} mm, {:.0} % > 0.1 mm, {:.0} % > 0.2 mm; all part points median {:.3} mm, {:.1} % > 0.1 mm, {:.2} % > 0.2 mm\n",
                        removed_off[removed_off.len() / 2],
                        share(&removed_off, 0.1),
                        share(&removed_off, 0.2),
                        all_off[all_off.len() / 2],
                        share(&all_off, 0.1),
                        share(&all_off, 0.2)
                    ));
                    // Make Solid drops isolated points first (1 mm, at most 2 neighbours).
                    let pos: Vec<Vec3> = idx.iter().map(|&i| Vec3::from(p.points[i].position)).collect();
                    let index = scancraft_align::cloud::Index::new(pos.clone());
                    let isolated: Vec<bool> = pos.iter().map(|q| index.within(*q, 1.0).len() <= 2).collect();
                    let iso = |f: &dyn Fn(u8) -> bool, also_behind: bool| idx.iter().enumerate().filter(|(k, i)| f(labels[**i]) && isolated[*k] && (!also_behind || !flags[*k])).count();
                    text.push_str(&format!(
                        "      Make Solid's isolated-point step (1 mm, <= 2 neighbours) on the same points: {} strays ({} not found behind), {} part points\n",
                        iso(&|l| l == 3, false),
                        iso(&|l| l == 3, true),
                        iso(&|l| is_part(l), false)
                    ));
                    // Signed, against the pass's own median offset (pass 2 of the shell sits deep).
                    let signed = |i: usize| truth.part.sdf(p.pass_to_part.apply(Vec3::from(p.points[i].position).as_dvec3()));
                    let mut all_signed: Vec<f64> = idx.iter().filter(|i| is_part(labels[**i])).map(|i| signed(*i)).collect();
                    all_signed.sort_by(f64::total_cmp);
                    let base = all_signed[all_signed.len() / 2];
                    let mut rel: Vec<f64> = idx.iter().zip(&flags).filter(|(i, r)| **r && is_part(labels[**i])).map(|(i, _)| signed(*i) - base).collect();
                    rel.sort_by(f64::total_cmp);
                    text.push_str(&format!(
                        "      against the pass's median offset ({base:+.3} mm): removed part points p10 {:+.3} / median {:+.3} / p90 {:+.3} mm; {:.0} % more than 0.3 mm inside\n",
                        rel[rel.len() / 10],
                        rel[rel.len() / 2],
                        rel[rel.len() * 9 / 10],
                        pct(rel.iter().filter(|d| **d < -0.3).count(), rel.len())
                    ));
                    // Next to strays? Distance to the nearest stray, removed part points against all.
                    let stray_pos: Vec<Vec3> = idx.iter().filter(|i| labels[**i] == 3).map(|i| Vec3::from(p.points[*i].position)).collect();
                    if !stray_pos.is_empty() {
                        let si = scancraft_align::cloud::Index::new(stray_pos);
                        let near = |i: usize| si.nearest(Vec3::from(p.points[i].position)).map_or(f32::MAX, |(d, _)| d.sqrt());
                        let rm: Vec<f32> = idx.iter().zip(&flags).filter(|(i, r)| **r && is_part(labels[**i])).map(|(i, _)| near(*i)).collect();
                        let all: Vec<f32> = idx.iter().filter(|i| is_part(labels[**i])).map(|i| near(*i)).collect();
                        let within = |v: &[f32], t: f32| pct(v.iter().filter(|d| **d <= t).count(), v.len());
                        text.push_str(&format!(
                            "      nearest stray within 1.5 mm: {:.0} % of the removed part points, {:.1} % of all part points; within 3 mm: {:.0} % / {:.1} %\n",
                            within(&rm, 1.5),
                            within(&all, 1.5),
                            within(&rm, 3.0),
                            within(&all, 3.0)
                        ));
                    }
                    // Stickers: label 1 is the sticker itself; how many removed part points lie within
                    // a sticker's outer radius + 1 mm of its centre.
                    let near_sticker = |i: usize| {
                        let q = p.pass_to_part.apply(Vec3::from(p.points[i].position).as_dvec3());
                        truth.stickers.iter().any(|st| DVec3::from_array(st.sticker.center).distance(q) <= st.sticker.outer_radius + 1.0)
                    };
                    let rm: Vec<usize> = idx.iter().zip(&flags).filter(|(i, r)| **r && is_part(labels[**i])).map(|(i, _)| *i).collect();
                    text.push_str(&format!(
                        "      removed part points: {} on a sticker (label 1), {} within a sticker's radius + 1 mm; all part points: {:.1} % within\n",
                        rm.iter().filter(|i| labels[**i] == 1).count(),
                        rm.iter().filter(|i| near_sticker(**i)).count(),
                        pct(idx.iter().filter(|i| is_part(labels[**i]) && near_sticker(**i)).count(), part)
                    ));
                    // The "sheet in front" that condemns them: the same-scan points 0.4-1.6 mm in front
                    // along their own normals within 2 mm across (behind_strays' first test).
                    {
                        let pos: Vec<Vec3> = idx.iter().map(|&i| Vec3::from(p.points[i].position)).collect();
                        let nor: Vec<Vec3> = idx.iter().map(|&i| Vec3::from(p.points[i].normal).normalize_or_zero()).collect();
                        let index = scancraft_align::cloud::Index::new(pos.clone());
                        let (mut front_labels, mut angle_sum, mut own_angle, mut hs, mut n) = ([0usize; 4], 0f64, 0f64, 0f64, 0usize);
                        for (k, &i) in idx.iter().enumerate() {
                            if !(flags[k] && is_part(labels[i])) {
                                continue;
                            }
                            let mut f = Vec3::ZERO;
                            for j in index.within(pos[k], 2.5) {
                                let d = pos[j] - pos[k];
                                let h = d.dot(nor[j]);
                                if j != k && (0.4..=1.6).contains(&h) && (d - nor[j] * h).length() <= 2.0 {
                                    front_labels[labels[idx[j]].min(3) as usize] += 1;
                                    f += nor[j];
                                    hs += h as f64;
                                }
                            }
                            let f = f.normalize_or_zero();
                            angle_sum += f.dot(nor[k]).clamp(-1.0, 1.0).acos().to_degrees() as f64;
                            // How the point's own normal sits against its neighbours' within 1 mm.
                            let near: Vec<usize> = index.within(pos[k], 1.0);
                            let mean = near.iter().map(|&j| nor[j]).sum::<Vec3>().normalize_or_zero();
                            own_angle += mean.dot(nor[k]).clamp(-1.0, 1.0).acos().to_degrees() as f64;
                            n += 1;
                        }
                        // The angle between each flagged point's normal and the line of its sheet in
                        // front (0: facing it or the opposite way, 90: across), strays against part.
                        let mut hist = [[0usize; 9]; 2];
                        for (k, &i) in idx.iter().enumerate() {
                            if !flags[k] || labels[i] == 2 {
                                continue;
                            }
                            let mut f = Vec3::ZERO;
                            for j in index.within(pos[k], 2.5) {
                                let d = pos[j] - pos[k];
                                let h = d.dot(nor[j]);
                                if j != k && (0.4..=1.6).contains(&h) && (d - nor[j] * h).length() <= 2.0 {
                                    f += nor[j];
                                }
                            }
                            let a = f.normalize_or_zero().dot(nor[k]).abs().clamp(0.0, 1.0).acos().to_degrees();
                            hist[(labels[i] == 3) as usize][((a / 10.0) as usize).min(8)] += 1;
                        }
                        text.push_str(&format!("      angle normal / sheet in front, per 10 deg from 0: part {:?} · strays {:?}\n", hist[0], hist[1]));
                        let total: usize = front_labels.iter().sum();
                        text.push_str(&format!(
                            "      their sheet in front: {} points, labels part {} / sticker {} / table {} / stray {}, mean h {:.2} mm; its normal {:.0} deg from the point's; the point's normal {:.0} deg from its 1 mm neighbours'\n",
                            total,
                            front_labels[0],
                            front_labels[1],
                            front_labels[2],
                            front_labels[3],
                            hs / total.max(1) as f64,
                            angle_sum / n.max(1) as f64,
                            own_angle / n.max(1) as f64
                        ));
                    }
                    // Reconstruct's preparation on this pass alone, with and without its laser-stray
                    // step: what the rest of Make Solid's chain (off-surface, ghost layers) adds.
                    for laser in [false, true] {
                        let cfg = scancraft_mesh::PrepareConfig { laser_strays: laser, remove_markers: false, ..Default::default() };
                        let (kept, _) = scancraft_mesh::prepare_points(&cloud, &[], &cfg);
                        let kept: std::collections::HashSet<[u32; 3]> = kept.points.iter().map(|q| q.position.map(f32::to_bits)).collect();
                        let gone = |f: &dyn Fn(u8) -> bool| idx.iter().filter(|i| f(labels[**i]) && !kept.contains(&p.points[**i].position.map(f32::to_bits))).count();
                        text.push_str(&format!(
                            "      Reconstruct's preparation on this pass ({}): {} strays, {} part points\n",
                            if laser { "with the laser-stray step" } else { "off-surface and ghost layers only" },
                            gone(&|l| l == 3),
                            gone(&|l| is_part(l))
                        ));
                    }
                    let mut v: Vec<(String, usize)> = by_kind.into_iter().collect();
                    v.sort_by(|a, b| b.1.cmp(&a.1));
                    let list: Vec<String> = v.iter().map(|(k, n)| format!("{k}: {n}")).collect();
                    text.push_str(&format!("      part points removed by place: {}\n", list.join(" · ")));
                }
            }
        }
    }
    println!("{text}");
    write_out("p4_strays.txt", &text);
    for (pass, strays_min, part_max) in checks {
        assert!(pass.1 >= strays_min && pass.2 <= part_max, "{}: {} % of the strays for {} % of the part (limits {strays_min} % / {part_max} %)", pass.0, pass.1, pass.2);
    }
}
