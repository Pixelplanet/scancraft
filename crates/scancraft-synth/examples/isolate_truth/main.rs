//! Does the automatic object isolation keep the whole part and leave the table and the clutter out?
//! Measured against exact labels on every raw catalogue pass and on random scenes, and on real
//! scans (docs/reports/2026-12-23-isolate-flat.md).
//!
//! ```text
//! cargo run --release -p scancraft-synth --example isolate_truth -- <out dir> [options]
//!   --scenes LIST     catalogue scenes whose name has one of the comma-separated parts (default: all)
//!   --part-only       also every catalogue pass reduced to the part's own points
//!   --seeds A-B       random scenes of these seeds (scenes.rs; 1-30 develop, 101-130 held out)
//!   --cases LIST      hand-made scenes of the review (cases.rs) whose name has one of the parts (all: "")
//!   --stripe A,B      every pass again with a stripe of A (then B) mm without points across the part, a
//!                     quarter of its points to one side, for each of its two long axes; only the stripes are measured
//!   --real NAME=PLY   a real scan without truth (repeatable)
//!   --scraper DIR     R1, R2, R3 of revo-scraper-v1, checked against the cropped cloud of R3
//!   --click NAME=X,Y,Z  an exclude click in that pass (repeatable; the pass is then isolated with it)
//!   --keep NAME=X,Y,Z   a keep click
//!   --disc-clicks     only passes with a disc or board: one exclude click on it, at 4 places of its side
//!                     and 4 of its top; prints the part and the disc kept after each
//!   --piece-clicks    the same on the clutter (a second piece beside the part)
//!   --cut             isolate with Plane Cut at its automatic placement instead (up hint +Z)
//!   --probe           only the evidence of the plane `find_table` finds (probe.rs)
//!   --evidence        also print the evidence of the plane the library judged
//!   --cache DIR       keep the scanned points there (scanning is the slow part)
//!   --against DIR     compare the masks with those of an earlier run (its out dir)
//!   --no-catalogue    skip the catalogue
//!   --jobs N          passes isolated at once (default: all cores; 1 for timings)
//! ```
//!
//! Per pass: part points kept (labels 0 and 1); **lost surface**, the part points with no kept part
//! point within 1 mm, and their largest patch (1 mm voxels, neighbours touching); desk, disc and
//! clutter points kept (told apart by the nearest shape of the scene's table); clutter pieces
//! (kept pieces of at least 50 points on a 2 mm grid that are mostly desk or clutter); the
//! `Unsure` state; whether the pass was kept whole; seconds.
//!
//! Output: `<out>/results.txt` and one mask per pass in `<out>/masks` (one byte per point).

mod cases;
mod probe;
mod scenes;

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use glam::{DVec3, Quat, Vec3};
use rayon::prelude::*;
use scancraft_core::Point3D;
use scancraft_fusion::{cell_components, segment_object_checked, SegmentConfig, SegmentLabel, Seeds};
use scancraft_synth::app_pipeline;
use scancraft_synth::scene::Scene;
use scancraft_synth::sdf::Shape;
use scenes::Role;

const PART: u8 = 0;
const STICKER: u8 = 1;
const DESK: u8 = 2;
const DISC: u8 = 3;
const CLUTTER: u8 = 4;
const ON_DISC: u8 = 5;
const STRAY: u8 = 6;

#[derive(Clone)]
struct Item {
    name: String,
    points: Vec<Point3D>,
    /// Exact class per point (none on real scans).
    class: Option<Vec<u8>>,
    /// Counted: not one of the `align_*` scenes, which clip a pass on purpose.
    counted: bool,
    part_only: bool,
    note: String,
}

struct Outcome {
    object: Vec<bool>,
    kept: usize,
    whole: bool,
    unsure: Option<String>,
    seconds: f64,
}

#[derive(Default)]
struct Args {
    out: PathBuf,
    scenes: Vec<String>,
    no_catalogue: bool,
    part_only: bool,
    seeds: Option<(u64, u64)>,
    cases: Option<Vec<String>>,
    stripe: Vec<f32>,
    real: Vec<(String, PathBuf)>,
    scraper: Option<PathBuf>,
    clicks: Vec<(String, Vec3)>,
    keeps: Vec<(String, Vec3)>,
    disc_clicks: bool,
    piece_clicks: bool,
    cut: bool,
    probe: bool,
    evidence: bool,
    cache: Option<PathBuf>,
    against: Option<PathBuf>,
    jobs: usize,
}

fn parse() -> Option<Args> {
    let mut a = Args::default();
    let mut it = std::env::args().skip(1);
    let point = |v: &str| {
        let (name, p) = v.split_once('=')?;
        let c: Vec<f32> = p.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        (c.len() == 3).then(|| (name.to_string(), Vec3::new(c[0], c[1], c[2])))
    };
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--scenes" => a.scenes = it.next()?.split(',').map(str::to_string).collect(),
            "--no-catalogue" => a.no_catalogue = true,
            "--part-only" => a.part_only = true,
            "--seeds" => {
                let v = it.next()?;
                let (x, y) = v.split_once('-').unwrap_or((&v, &v));
                a.seeds = Some((x.parse().ok()?, y.parse().ok()?));
            }
            "--cases" => a.cases = Some(it.next()?.split(',').map(str::to_string).collect()),
            "--stripe" => a.stripe = it.next()?.split(',').filter_map(|x| x.parse().ok()).collect(),
            "--real" => {
                let v = it.next()?;
                let (n, p) = v.split_once('=')?;
                a.real.push((n.to_string(), p.into()));
            }
            "--scraper" => a.scraper = Some(it.next()?.into()),
            "--click" => a.clicks.push(point(&it.next()?)?),
            "--keep" => a.keeps.push(point(&it.next()?)?),
            "--disc-clicks" => a.disc_clicks = true,
            "--piece-clicks" => a.piece_clicks = true,
            "--cut" => a.cut = true,
            "--probe" => a.probe = true,
            "--evidence" => a.evidence = true,
            "--cache" => a.cache = Some(it.next()?.into()),
            "--against" => a.against = Some(it.next()?.into()),
            "--jobs" => a.jobs = it.next()?.parse().ok()?,
            _ if arg.starts_with("--") => return None,
            _ => a.out = arg.into(),
        }
    }
    (!a.out.as_os_str().is_empty()).then_some(a)
}

fn main() {
    let Some(args) = parse() else {
        eprintln!("usage: isolate_truth <out dir> [--scenes LIST] [--part-only] [--seeds A-B] [--cases LIST] [--stripe A,B] [--real NAME=PLY] [--scraper DIR] [--click NAME=X,Y,Z] [--keep NAME=X,Y,Z] [--disc-clicks] [--piece-clicks] [--cut] [--cache DIR] [--against DIR] [--no-catalogue] [--jobs N]");
        std::process::exit(2);
    };
    std::fs::create_dir_all(args.out.join("masks")).expect("create the out dir");
    if args.jobs > 0 {
        rayon::ThreadPoolBuilder::new().num_threads(args.jobs).build_global().expect("thread pool");
    }
    let mut items = Vec::new();
    if !args.no_catalogue {
        for name in scancraft_synth::scenes::names() {
            if args.scenes.is_empty() || args.scenes.iter().any(|s| name.contains(s.as_str())) {
                items.extend(catalogue(name, args.cache.as_deref()));
            }
        }
        if args.part_only {
            let only: Vec<Item> = items.iter().filter(|i| i.class.as_ref().is_some_and(|c| c.iter().any(|c| *c > STICKER))).map(part_only).collect();
            items.extend(only);
        }
    }
    if let Some((a, b)) = args.seeds {
        items.extend((a..=b).map(|seed| random(seed, args.cache.as_deref())));
    }
    if let Some(parts) = &args.cases {
        items.extend(cases::NAMES.iter().filter(|n| parts.iter().any(|p| n.contains(p.as_str()))).map(|n| case(n, args.cache.as_deref())));
    }
    for (name, path) in &args.real {
        items.push(real(name, path));
    }
    if !args.stripe.is_empty() {
        items = items.iter().filter(|i| i.counted || i.class.is_none()).flat_map(|i| striped(i, &args.stripe)).collect();
    }
    let reference = args.scraper.as_ref().map(|dir| {
        for r in ["R1", "R2", "R3"] {
            items.push(real(r, &dir.join(r).join("raw_preview.ply")));
        }
        Reference::load(dir)
    });

    if args.probe {
        let lines: Vec<String> = items.par_iter().map(|i| probe::line(&i.name, &i.points, i.class.as_deref())).collect();
        println!("{}", lines.join("\n"));
        return;
    }
    if args.disc_clicks || args.piece_clicks {
        let on = if args.disc_clicks { DISC } else { CLUTTER };
        let lines: Vec<String> = items.par_iter().filter_map(|i| clicks_on(i, on)).collect();
        println!("{}", lines.join("\n"));
        return;
    }
    let outcomes: Vec<Outcome> = items.par_iter().map(|i| run(i, &args)).collect();

    let mut text = format!(
        "{:<34} {:>7} {:>15} {:>6} | {:>6} {:>6} | {:>13} {:>13} {:>13} {:>6} | {:>6} {:<12} {:>5}\n",
        "pass", "points", "part kept", "%", "lost", "patch", "desk", "disc", "clutter", "pieces", "whole", "unsure", "s"
    );
    let mut score = Score::default();
    for (item, o) in items.iter().zip(&outcomes) {
        let file = args.out.join("masks").join(format!("{}.mask", item.name.replace(' ', "_")));
        let bytes: Vec<u8> = o.object.iter().map(|k| *k as u8).collect();
        std::fs::write(&file, &bytes).expect("write the mask");
        let mut line = match &item.class {
            Some(class) => judge(item, class, o, &mut score),
            None => format!("{:<34} {:>7} kept {:>7}{:>72} {:<12} {:>5.2}", item.name, item.points.len(), o.kept, if o.whole { "whole" } else { "" }, o.unsure.as_deref().unwrap_or(""), o.seconds),
        };
        if let Some(r) = reference.as_ref().filter(|_| item.class.is_none()) {
            if let Some(more) = r.judge(item, o) {
                line += &more;
            }
        }
        if let Some(old) = args.against.as_ref().and_then(|d| std::fs::read(d.join("masks").join(file.file_name().unwrap())).ok()) {
            if old.len() == bytes.len() {
                let dropped = old.iter().zip(&bytes).filter(|(a, b)| **a == 1 && **b == 0).count();
                let added = old.iter().zip(&bytes).filter(|(a, b)| **a == 0 && **b == 1).count();
                line += &format!(" | against: -{dropped} +{added}");
            }
        }
        if args.evidence {
            line += &evidence(item);
        }
        if !item.note.is_empty() {
            line += &format!("\n      {}", item.note);
        }
        println!("{line}");
        text += &line;
        text.push('\n');
    }
    let summary = score.text();
    println!("{summary}");
    text += &summary;
    std::fs::write(args.out.join("results.txt"), text).expect("write the results");
}

/// The isolation as the app runs it (`app_pipeline`), with this pass's clicks.
fn run(item: &Item, args: &Args) -> Outcome {
    let of = |list: &[(String, Vec3)]| -> Vec<Vec3> { list.iter().filter(|c| c.0 == item.name).map(|c| c.1).collect() };
    let seeds = Seeds { positive: of(&args.keeps), negative: of(&args.clicks) };
    let total = item.points.len();
    if args.cut {
        let cut = app_pipeline::plane_cut(&item.points, 0.5);
        let (iso, _) = app_pipeline::isolate_after_cut(&item.points, &cut);
        return Outcome { whole: iso.kept == total, kept: iso.kept, object: iso.object, unsure: cut.face_not_table.then(|| "net".into()), seconds: cut.seconds + iso.seconds };
    }
    if seeds.positive.is_empty() && seeds.negative.is_empty() {
        let (iso, unsure) = app_pipeline::isolate_checked(&item.points);
        return Outcome { whole: iso.kept == total, kept: iso.kept, object: iso.object, unsure: unsure.map(|u| format!("{u:?}")), seconds: iso.seconds };
    }
    // `isolation.rs::segment_with_seeds`: with clicks the labels are taken as they are.
    let t = std::time::Instant::now();
    let positions: Vec<Vec3> = item.points.iter().map(|p| Vec3::from(p.position)).collect();
    let normals: Vec<Vec3> = item.points.iter().map(|p| Vec3::from(p.normal).normalize_or_zero()).collect();
    let checked = segment_object_checked(&positions, Some(&normals), &SegmentConfig::default(), Some(&seeds), None);
    let object: Vec<bool> = checked.segmentation.labels.iter().map(|l| *l == SegmentLabel::Object).collect();
    let kept = object.iter().filter(|k| **k).count();
    Outcome { whole: kept == total, kept, object, unsure: checked.unsure.map(|u| format!("{u:?}")), seconds: t.elapsed().as_secs_f64() }
}

/// One exclude click on the points of class `on` (the disc, the clutter), at 4 places of its side and 4
/// of its top, each on its own.
fn clicks_on(item: &Item, on: u8) -> Option<String> {
    let class = item.class.as_ref().filter(|c| c.contains(&on))?;
    let normal = |i: usize| Vec3::from(item.points[i].normal).normalize_or_zero();
    let disc: Vec<usize> = (0..class.len()).filter(|&i| class[i] == on).collect();
    // The top's direction: that of most of the disc's points.
    let up = (0..24).map(|k| normal(disc[k * disc.len() / 24])).max_by_key(|u| disc.iter().step_by(50).filter(|&&i| normal(i).dot(*u) > 0.95).count())?;
    let positions: Vec<Vec3> = item.points.iter().map(position).collect();
    let normals: Vec<Vec3> = (0..class.len()).map(normal).collect();
    let mut line = format!("{:<34}", item.name);
    for (what, at) in [("side", disc.iter().copied().filter(|&i| normal(i).dot(up).abs() < 0.2).collect::<Vec<_>>()), ("top", disc.iter().copied().filter(|&i| normal(i).dot(up) > 0.95).collect())] {
        line += &format!(" | {what}");
        if at.len() < 100 {
            line += " not seen";
            continue;
        }
        for k in 0..4 {
            let seeds = Seeds { positive: Vec::new(), negative: vec![positions[at[(2 * k + 1) * at.len() / 8]]] };
            let c = segment_object_checked(&positions, Some(&normals), &SegmentConfig::default(), Some(&seeds), None);
            let share = |f: &dyn Fn(u8) -> bool| {
                let all: Vec<usize> = (0..class.len()).filter(|&i| f(class[i])).collect();
                100.0 * all.iter().filter(|&&i| c.segmentation.labels[i] == SegmentLabel::Object).count() as f64 / all.len().max(1) as f64
            };
            line += &format!("  {:.1}/{:.1}", share(&|c| c <= STICKER), share(&|c| c == on));
        }
    }
    Some(line + "  (% of the part / of what was clicked)")
}

/// What the library found out about its plane.
fn evidence(item: &Item) -> String {
    let positions: Vec<Vec3> = item.points.iter().map(|p| Vec3::from(p.position)).collect();
    let normals: Vec<Vec3> = item.points.iter().map(|p| Vec3::from(p.normal).normalize_or_zero()).collect();
    let c = segment_object_checked(&positions, Some(&normals), &SegmentConfig::default(), None, None);
    c.plane.map_or("\n      no plane".into(), |e| {
        format!(
            "\n      plane: {} on it, {:.2} beyond the piece, flat {:.2}, walled {:.2} of {} cells, {} below; {}",
            e.band_points,
            e.outside_share(),
            e.flat_share,
            e.walled,
            e.boundary_cells,
            e.below_points,
            if c.segmentation.support.is_some() { "taken for the table" } else { "not taken" }
        )
    })
}

// ------------------------------------------------------------------------------------ inputs

fn cached(cache: Option<&Path>, name: &str, make: impl FnOnce() -> (Vec<Point3D>, Vec<u8>, String)) -> (Vec<Point3D>, Vec<u8>, String) {
    let file = cache.map(|c| c.join(format!("{name}.pts")));
    if let Some(b) = file.as_ref().and_then(|f| std::fs::read(f).ok()) {
        let n = u32::from_le_bytes(b[0..4].try_into().unwrap()) as usize;
        let f = |k: usize| f32::from_le_bytes(b[4 + 4 * k..8 + 4 * k].try_into().unwrap());
        let points = (0..n)
            .map(|i| Point3D { position: [f(6 * i), f(6 * i + 1), f(6 * i + 2)], normal: [f(6 * i + 3), f(6 * i + 4), f(6 * i + 5)], color: scancraft_core::ColorRgba::new(176, 176, 170, 255), confidence: 1.0 })
            .collect();
        let at = 4 + 24 * n;
        return (points, b[at..at + n].to_vec(), String::from_utf8_lossy(&b[at + n..]).into_owned());
    }
    let (points, class, note) = make();
    if let Some(f) = file {
        let mut b = (points.len() as u32).to_le_bytes().to_vec();
        for p in &points {
            for v in p.position.iter().chain(&p.normal) {
                b.extend(v.to_le_bytes());
            }
        }
        b.extend(&class);
        b.extend(note.as_bytes());
        std::fs::create_dir_all(f.parent().unwrap()).expect("create the cache");
        std::fs::write(f, b).expect("write the cache");
    }
    (points, class, note)
}

/// Exact classes of pass `k` of `scene`: the generator's label, and for table points the nearest
/// shape of the table.
fn classes(scene: &Scene, k: usize, pass: &app_pipeline::PassData, roles: &[Role]) -> Vec<u8> {
    let labels = pass.labels.as_ref().expect("labels");
    let shapes: Vec<&Shape> = match &scene.passes[k].table {
        Some(Shape::Union { parts }) => parts.iter().collect(),
        Some(s) => vec![s],
        None => Vec::new(),
    };
    pass.points
        .iter()
        .zip(labels)
        .map(|(p, l)| match l {
            0 => PART,
            1 => STICKER,
            3 => STRAY,
            _ => {
                let q = pass.pass_to_part.apply(DVec3::new(p.position[0] as f64, p.position[1] as f64, p.position[2] as f64));
                let near = (0..shapes.len()).min_by(|a, b| shapes[*a].sdf(q).abs().total_cmp(&shapes[*b].sdf(q).abs())).unwrap_or(0);
                match roles.get(near).copied().unwrap_or(if near == 0 { Role::Desk } else { Role::Clutter }) {
                    Role::Desk => DESK,
                    Role::Disc => DISC,
                    Role::Clutter => CLUTTER,
                    Role::OnDisc => ON_DISC,
                }
            }
        })
        .collect()
}

fn catalogue(name: &str, cache: Option<&Path>) -> Vec<Item> {
    let Some(scene) = scancraft_synth::scenes::build(name, &scancraft_synth::scenes::Options::default()) else { return Vec::new() };
    let counted = !scene.tags.iter().any(|t| t.starts_with("align_"));
    let mut scanned = None;
    (0..scene.passes.len())
        .map(|k| {
            let (points, class, note) = cached(cache, &format!("{name}_{}", k + 1), || {
                let passes = scanned.get_or_insert_with(|| app_pipeline::scan_in_memory(&scene));
                (passes[k].points.clone(), classes(&scene, k, &passes[k], &[]), String::new())
            });
            Item { name: format!("{name} {}", k + 1), points, class: Some(class), counted, part_only: false, note }
        })
        .collect()
}

fn part_only(item: &Item) -> Item {
    let class = item.class.as_ref().unwrap();
    let keep = |i: &usize| class[*i] <= STICKER;
    let index: Vec<usize> = (0..class.len()).filter(keep).collect();
    Item {
        name: format!("{} part-only", item.name),
        points: index.iter().map(|&i| item.points[i]).collect(),
        class: Some(index.iter().map(|&i| class[i]).collect()),
        counted: item.counted,
        part_only: true,
        note: String::new(),
    }
}

fn random(seed: u64, cache: Option<&Path>) -> Item {
    let (points, class, note) = cached(cache, &format!("seed_{seed:03}"), || {
        let mut attempt = 0;
        loop {
            let r = scenes::random(seed, attempt);
            let pass = app_pipeline::scan_in_memory(&r.scene).remove(0);
            let class = classes(&r.scene, 0, &pass, &r.roles);
            let part = class.iter().filter(|c| **c <= STICKER).count();
            // Per clutter piece: the points nearest to it.
            let shapes: &[Shape] = match &r.scene.passes[0].table {
                Some(Shape::Union { parts }) => parts,
                _ => &[],
            };
            let mut size = vec![0usize; shapes.len()];
            for (p, _) in pass.points.iter().zip(&class).filter(|(_, c)| **c == CLUTTER || **c == ON_DISC) {
                let q = pass.pass_to_part.apply(DVec3::new(p.position[0] as f64, p.position[1] as f64, p.position[2] as f64));
                if let Some(k) = (0..shapes.len()).min_by(|a, b| shapes[*a].sdf(q).abs().total_cmp(&shapes[*b].sdf(q).abs())) {
                    size[k] += 1;
                }
            }
            if size.iter().all(|s| *s as f64 <= 0.6 * part as f64) || attempt >= 20 {
                return (pass.points, class, r.note);
            }
            attempt += 1;
        }
    });
    Item { name: format!("seed {seed:03}"), points, class: Some(class), counted: true, part_only: false, note }
}

fn case(name: &str, cache: Option<&Path>) -> Item {
    let (points, class, note) = cached(cache, &format!("case_{name}"), || {
        let c = cases::build(name);
        let pass = app_pipeline::scan_in_memory(&c.scene).remove(0);
        let class = classes(&c.scene, 0, &pass, &c.roles);
        (pass.points, class, String::new())
    });
    Item { name: format!("case {name}"), points, class: Some(class), counted: true, part_only: false, note }
}

/// `item` without the points of a stripe across its part (across the whole pass without labels), a
/// quarter of the points to one side, for each width and each of the part's two long axes: a dark
/// line or a view that was never taken.
fn striped(item: &Item, widths: &[f32]) -> Vec<Item> {
    let part: Vec<DVec3> = (0..item.points.len()).filter(|&i| item.class.as_ref().is_none_or(|c| c[i] <= STICKER)).map(|i| position(&item.points[i]).as_dvec3()).collect();
    let mean = part.iter().sum::<DVec3>() / part.len() as f64;
    let mut m = [[0.0f64; 3]; 3];
    for p in &part {
        let d = (*p - mean).to_array();
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += d[i] * d[j];
            }
        }
    }
    let thin = scancraft_synth::scan::smallest_eigenvector(m);
    let long = scancraft_synth::scan::smallest_eigenvector(m.map(|r| r.map(|v| -v)));
    let mut out = Vec::new();
    for (axis, name) in [(long, "a"), (thin.cross(long), "b")] {
        let mut along: Vec<f64> = part.iter().map(|p| (*p - mean).dot(axis)).collect();
        let quarter = along.len() / 4;
        let at = *along.select_nth_unstable_by(quarter, f64::total_cmp).1;
        for w in widths {
            let keep: Vec<usize> = (0..item.points.len()).filter(|&i| ((position(&item.points[i]).as_dvec3() - mean).dot(axis) - at).abs() > 0.5 * *w as f64).collect();
            out.push(Item {
                name: format!("{} gap {w}{name}", item.name),
                points: keep.iter().map(|&i| item.points[i]).collect(),
                class: item.class.as_ref().map(|c| keep.iter().map(|&i| c[i]).collect()),
                note: String::new(),
                ..item.clone()
            });
        }
    }
    out
}

fn real(name: &str, path: &Path) -> Item {
    let (cloud, _) = scancraft_io::load_ply(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    Item { name: name.to_string(), points: cloud.points, class: None, counted: false, part_only: false, note: String::new() }
}

// ------------------------------------------------------------------------------------ measures

fn voxel(p: Vec3, cell: f32) -> [i32; 3] {
    (p / cell).floor().as_ivec3().to_array()
}

fn position(p: &Point3D) -> Vec3 {
    Vec3::from(p.position)
}

/// Points on a grid of cell `r`, for "is one within r".
struct Near {
    r: f32,
    cells: HashMap<[i32; 3], Vec<Vec3>>,
}

impl Near {
    fn new(points: impl Iterator<Item = Vec3>, r: f32) -> Self {
        let mut cells: HashMap<[i32; 3], Vec<Vec3>> = HashMap::new();
        for p in points {
            cells.entry(voxel(p, r)).or_default().push(p);
        }
        Near { r, cells }
    }

    fn any(&self, p: Vec3) -> bool {
        let c = voxel(p, self.r);
        (-1..=1).any(|x| (-1..=1).any(|y| (-1..=1).any(|z| self.cells.get(&[c[0] + x, c[1] + y, c[2] + z]).is_some_and(|l| l.iter().any(|q| q.distance_squared(p) <= self.r * self.r)))))
    }
}

/// Part points (`part`) with no kept part point within 1 mm: how many, and the largest patch.
fn lost_surface(points: &[Point3D], part: impl Fn(usize) -> bool, object: &[bool]) -> (usize, usize) {
    let near = Near::new((0..points.len()).filter(|&i| part(i) && object[i]).map(|i| position(&points[i])), 1.0);
    let lost: Vec<Vec3> = (0..points.len()).filter(|&i| part(i) && !object[i]).map(|i| position(&points[i])).filter(|p| !near.any(*p)).collect();
    let mut cells: HashMap<[i32; 3], usize> = HashMap::new();
    for p in &lost {
        *cells.entry(voxel(*p, 1.0)).or_default() += 1;
    }
    (lost.len(), cell_components(&cells, 1, 1).sizes.into_iter().max().unwrap_or(0))
}

/// Kept pieces of at least 50 points on a 2 mm grid that are mostly desk or clutter.
fn clutter_pieces(points: &[Point3D], class: &[u8], object: &[bool]) -> usize {
    let mut cells: HashMap<[i32; 3], usize> = HashMap::new();
    let kept: Vec<usize> = (0..points.len()).filter(|&i| object[i]).collect();
    for &i in &kept {
        *cells.entry(voxel(position(&points[i]), 2.0)).or_default() += 1;
    }
    let comps = cell_components(&cells, 1, 1);
    let mut bad = vec![0usize; comps.sizes.len()];
    let mut all = vec![0usize; comps.sizes.len()];
    for &i in &kept {
        let c = comps.label[&voxel(position(&points[i]), 2.0)];
        all[c] += 1;
        bad[c] += matches!(class[i], DESK | CLUTTER) as usize;
    }
    (0..all.len()).filter(|&c| all[c] >= 50 && 2 * bad[c] > all[c]).count()
}

/// The success measures that can be read off one run.
#[derive(Default)]
struct Score {
    tables: usize,
    below_99: Vec<String>,
    patches: Vec<String>,
    leftovers: Vec<String>,
    whole: Vec<String>,
    notes: Vec<String>,
    plate_notes: Vec<String>,
    plate_silent: Vec<String>,
    disc_lost: Vec<String>,
    part_only: usize,
    part_only_less: Vec<String>,
    part_only_notes: Vec<String>,
}

fn judge(item: &Item, class: &[u8], o: &Outcome, score: &mut Score) -> String {
    let count = |f: &dyn Fn(u8) -> bool| {
        let total = class.iter().filter(|c| f(**c)).count();
        let kept = class.iter().zip(&o.object).filter(|(c, k)| f(**c) && **k).count();
        (kept, total)
    };
    let (part, part_all) = count(&|c| c <= STICKER);
    let (desk, desk_all) = count(&|c| c == DESK);
    let (disc, disc_all) = count(&|c| c == DISC);
    let (clutter, clutter_all) = count(&|c| c == CLUTTER);
    let (on_disc, on_disc_all) = count(&|c| c == ON_DISC);
    let (lost, patch) = lost_surface(&item.points, |i| class[i] <= STICKER, &o.object);
    let pieces = clutter_pieces(&item.points, class, &o.object);
    let share = 100.0 * part as f64 / part_all.max(1) as f64;
    let plate = o.unsure.as_deref() == Some("RaisedPlate");
    if item.counted {
        let name = item.name.clone();
        let table = desk_all + disc_all + clutter_all > 0;
        if table || item.name.starts_with("seed") {
            score.tables += table as usize;
            if share < 99.0 {
                score.below_99.push(format!("{name} {share:.1} %"));
            }
            if patch >= 20 {
                score.patches.push(format!("{name} {patch}"));
            }
            let left = 100.0 * (desk + clutter) as f64 / (desk_all + clutter_all).max(1) as f64;
            if o.whole && table {
                score.whole.push(format!("{name} ({})", o.unsure.as_deref().unwrap_or("NO NOTE")));
            } else if left > if name.starts_with("perforated_grille") { 5.0 } else { 2.0 } || pieces > 0 {
                score.leftovers.push(format!("{name} {left:.1} %, {pieces} pieces"));
            }
            if disc_all > 0 {
                if !plate {
                    score.plate_silent.push(name.clone());
                }
                if disc < disc_all * 98 / 100 {
                    score.disc_lost.push(format!("{name} {disc}/{disc_all}"));
                }
            } else if plate {
                score.plate_notes.push(name.clone());
            }
            if o.unsure.is_some() {
                score.notes.push(format!("{name} {}", o.unsure.as_deref().unwrap()));
            }
        } else {
            score.part_only += 1;
            if part < part_all {
                score.part_only_less.push(format!("{name} -{}", part_all - part));
            }
            if o.unsure.is_some() {
                score.part_only_notes.push(format!("{name} {}", o.unsure.as_deref().unwrap()));
            }
        }
    }
    let pair = |k: usize, n: usize| if n == 0 { "-".to_string() } else { format!("{k}/{n}") };
    let _ = item.part_only;
    format!(
        "{:<34} {:>7} {:>15} {:>6.2} | {:>6} {:>6} | {:>13} {:>13} {:>13} {:>6} | {:>6} {:<12} {:>5.2}{}",
        item.name,
        item.points.len(),
        format!("{part}/{part_all}"),
        share,
        lost,
        patch,
        pair(desk, desk_all),
        pair(disc, disc_all),
        pair(clutter, clutter_all),
        pieces,
        if o.whole { "whole" } else { "" },
        o.unsure.as_deref().unwrap_or(""),
        o.seconds,
        if on_disc_all > 0 { format!(" | on disc {on_disc}/{on_disc_all}") } else { String::new() }
    )
}

impl Score {
    fn text(&self) -> String {
        let list = |what: &str, v: &[String]| format!("  {what}: {}{}\n", v.len(), if v.is_empty() { String::new() } else { format!(" ({})", v.join("; ")) });
        let mut s = format!("\nSummary ({} passes with a table, {} without; scenes tagged align_* not counted)\n", self.tables, self.part_only);
        s += &list("part kept below 99 %", &self.below_99);
        s += &list("lost patch of 20 or more points", &self.patches);
        s += &list("desk and clutter above 2 % (perforated_grille 5 %) or a clutter piece, not kept whole", &self.leftovers);
        s += &list("kept whole although there is a table", &self.whole);
        s += &list("any note", &self.notes);
        s += &list("raised-plate note without a raised plate", &self.plate_notes);
        s += &list("raised plate without the note", &self.plate_silent);
        s += &list("raised plate cut (below 98 % kept)", &self.disc_lost);
        s += &list("part-only passes that lose points", &self.part_only_less);
        s += &list("part-only passes with a note", &self.part_only_notes);
        s
    }
}

/// The cropped cloud of R3 (part only) as a reference for the scraper scans. The part moved on
/// the turntable between the scans, so each has its own pose, fitted on the part.
struct Reference {
    points: Vec<(Vec3, Vec3)>,
    grid: HashMap<[i32; 3], Vec<usize>>,
    /// Oriented box: centre, axes, half sizes.
    centre: Vec3,
    axes: [Vec3; 3],
    half: Vec3,
}

impl Reference {
    fn load(dir: &Path) -> Self {
        let (cloud, _) = scancraft_io::load_ply(dir.join("R3/fused_0.33mm.ply")).expect("the scraper's reference");
        let points: Vec<(Vec3, Vec3)> = cloud.points.iter().map(|p| (position(p), Vec3::from(p.normal).normalize_or_zero())).collect();
        let mut grid: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
        for (i, p) in points.iter().enumerate() {
            grid.entry(voxel(p.0, 1.0)).or_default().push(i);
        }
        let mean = points.iter().map(|p| p.0.as_dvec3()).sum::<DVec3>() / points.len() as f64;
        let mut m = [[0.0f64; 3]; 3];
        for p in &points {
            let d = (p.0.as_dvec3() - mean).to_array();
            for i in 0..3 {
                for j in 0..3 {
                    m[i][j] += d[i] * d[j];
                }
            }
        }
        let thin = scancraft_synth::scan::smallest_eigenvector(m);
        // The long axis: the smallest eigenvector of the negated matrix.
        let long = scancraft_synth::scan::smallest_eigenvector(m.map(|r| r.map(|v| -v)));
        let axes = [long.as_vec3(), thin.cross(long).as_vec3(), thin.as_vec3()];
        let local = |p: Vec3| Vec3::new(axes[0].dot(p), axes[1].dot(p), axes[2].dot(p));
        let (lo, hi) = points.iter().fold((Vec3::MAX, Vec3::MIN), |(lo, hi), p| (lo.min(local(p.0)), hi.max(local(p.0))));
        Reference { points, grid, centre: 0.5 * (lo + hi), axes, half: 0.5 * (hi - lo) }
    }

    /// Scan frame -> R3's frame.
    fn pose(name: &str) -> Option<(Quat, Vec3)> {
        match name {
            "R1" => Some((Quat::from_xyzw(0.5271246, 0.0535154, 0.0733215, 0.8449258).normalize(), Vec3::new(-82.4155, 249.9142, 148.26))),
            "R2" => Some((Quat::from_xyzw(-0.7368972, 0.0570840, 0.0384245, 0.6724935).normalize(), Vec3::new(-43.7012, -311.8691, 231.7669))),
            "R3" => Some((Quat::IDENTITY, Vec3::ZERO)),
            _ => None,
        }
    }

    fn judge(&self, item: &Item, o: &Outcome) -> Option<String> {
        let (q, t) = Self::pose(&item.name)?;
        let on_part: Vec<bool> = item
            .points
            .iter()
            .map(|p| {
                let (x, n) = (q * position(p) + t, q * Vec3::from(p.normal).normalize_or_zero());
                let c = voxel(x, 1.0);
                (-1..=1).any(|a| {
                    (-1..=1).any(|b| {
                        (-1..=1).any(|d| {
                            self.grid.get(&[c[0] + a, c[1] + b, c[2] + d]).is_some_and(|l| l.iter().any(|&i| self.points[i].0.distance_squared(x) <= 1.0 && self.points[i].1.dot(n) >= std::f32::consts::FRAC_1_SQRT_2))
                        })
                    })
                })
            })
            .collect();
        let far = |p: &Point3D| {
            let x = q * position(p) + t;
            let l = (Vec3::new(self.axes[0].dot(x), self.axes[1].dot(x), self.axes[2].dot(x)) - self.centre).abs() - self.half;
            l.max(Vec3::ZERO).length() > 4.0
        };
        let all = on_part.iter().filter(|p| **p).count();
        let kept = on_part.iter().zip(&o.object).filter(|(p, k)| **p && **k).count();
        let outside = item.points.iter().zip(&o.object).filter(|(p, k)| **k && far(p)).count();
        let (lost, patch) = lost_surface(&item.points, |i| on_part[i], &o.object);
        Some(format!(
            " | reference part {kept}/{all} ({:.2} %), lost {lost} patch {patch}, {outside} kept outside its box ({:.2} %)",
            100.0 * kept as f64 / all.max(1) as f64,
            100.0 * outside as f64 / o.kept.max(1) as f64
        ))
    }
}
