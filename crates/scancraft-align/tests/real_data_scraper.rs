//! Align on the three Revo Scan 6 scans of a plastic ice scraper (`revo-scraper-v1`): the scans of
//! which "two align and the third always lands turned by 180 degrees" (`docs/open-issues.md` §2.10).
//!
//! The part was turned between the scans: in R1 it lies face up, in R2 it is turned over, in R3 it
//! stands on its edge and both faces are seen. R1 and R2 share only the rim. The marker
//! constellations of the scans say where the *turntable* is, not where the part is (no marker sits
//! on it), so the reference poses come from R3, which overlaps each of the others over a whole face.
//!
//! Every run is judged against those references: `right` is within 1 degree and 1.5 mm RMS, over
//! the part's points; `settled` is what the app shows as Good; `offered` says whether one of the
//! placements the app lets the user step through is right. A wrong result must never be settled.
//!
//! ```text
//! export SCANCRAFT_SCRAPER_DATA=<set>/list.txt      # tools/testdata/fetch.sh prints the line
//! cargo test --release -p scancraft-align --test real_data_scraper -- --ignored --nocapture --test-threads=1
//! ```
//!
//! `SCANCRAFT_SCRAPER_OUT=<folder>` also writes views of the cleaned scans and of the placements,
//! `SCRAPER_CANDIDATES=1` lists every candidate of every run, `SCRAPER_NO_WALL=1` turns the
//! thin-wall search off and `SCRAPER_ONLY=<text>` keeps the runs whose name contains the text.

#[allow(dead_code)]
#[path = "../examples/revo_cases/mod.rs"]
mod revo_cases;

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::time::Instant;

use glam::Vec3;
use rayon::prelude::*;
use revo_cases::{markers, merge_ply, outlier_flags, without, Marker};
use scancraft_align::cloud::Index;
use scancraft_align::global::refine_fine;
use scancraft_align::quality::{fine_match_both, moved, QualityConfig};
use scancraft_align::{align_robust, compose, evaluate, horn, probe, Agreement, Candidate, Oriented, PassCloud, Plane, RobustAlignment, RobustConfig, Verdict};
use scancraft_core::Transform;
use scancraft_fusion::{cut_deletes_its_body, find_table, segment_object_checked, segment_on_table_with_margin, whole_by_default, KnownTable, SegmentConfig, SegmentLabel, SupportPlane};

const NAMES: [&str; 3] = ["R1", "R2", "R3"];
/// The pairs (moved, onto), as indices into [`NAMES`].
const PAIRS: [(usize, usize); 3] = [(1, 0), (2, 0), (2, 1)];
const MAX_DEG: f32 = 1.0;
const MAX_MM: f32 = 1.5;

// ------------------------------------------------------------------------------- the data

/// `key = path` of the list; `None` when the variable is not set. A listed file that is missing
/// fails when it is loaded.
fn files() -> Option<HashMap<String, PathBuf>> {
    let Some(list) = std::env::var_os("SCANCRAFT_SCRAPER_DATA").map(PathBuf::from) else {
        eprintln!("SCANCRAFT_SCRAPER_DATA is not set (tools/testdata/fetch.sh revo-scraper-v1): skipped");
        return None;
    };
    let base = list.parent().unwrap_or(Path::new(".")).to_path_buf();
    let text = std::fs::read_to_string(&list).unwrap_or_else(|e| panic!("{}: {e}", list.display()));
    Some(text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')).filter_map(|l| l.split_once('=')).map(|(k, v)| (k.trim().to_string(), base.join(v.trim()))).collect())
}

/// The whole scene of a scan (not `load_scan`'s own isolation, which is not the app's).
fn scene(files: &HashMap<String, PathBuf>, key: &str) -> Vec<Oriented> {
    let path = files.get(key).unwrap_or_else(|| panic!("no {key} in the list"));
    merge_ply::load_scan(path, key, true).unwrap_or_else(|e| panic!("{key}: {e}")).pass.points
}

// --------------------------------------------------------------------------- the cleanings

#[derive(Clone)]
struct Cleaned {
    points: Vec<Oriented>,
    support: Option<Plane>,
    note: String,
}

fn split(points: &[Oriented]) -> (Vec<Vec3>, Vec<Vec3>) {
    points.iter().copied().unzip()
}

fn plane(p: &SupportPlane) -> Plane {
    Plane::through(p.point, p.normal)
}

/// `isolation.rs::from_segmentation`: too few points for an object.
fn unusable(kept: usize, total: usize) -> bool {
    kept < 200 || (kept as f32) < 0.05 * total as f32
}

/// `auto`: what the app isolates on import (`isolation.rs::from_segmentation`).
fn auto(points: &[Oriented]) -> Cleaned {
    let (p, n) = split(points);
    let c = segment_object_checked(&p, Some(&n), &SegmentConfig::default(), None, None);
    let kept: Vec<Oriented> = points.iter().zip(&c.segmentation.labels).filter(|(_, l)| **l == SegmentLabel::Object).map(|(p, _)| *p).collect();
    if unusable(kept.len(), points.len()) || whole_by_default(c.unsure, kept.len(), points.len()) {
        return Cleaned { points: points.to_vec(), support: None, note: format!("kept whole ({:?})", c.unsure) };
    }
    Cleaned { points: kept, support: c.segmentation.support.as_ref().map(plane), note: format!("unsure {:?}", c.unsure) }
}

/// Everything `margin` above `table`, then Isolate Object on it.
fn cut_at(points: &[Oriented], table: SupportPlane, margin: f32, note: String) -> Cleaned {
    let known = KnownTable::around(table, margin, points.iter().map(|p| p.0));
    let kept: Vec<Oriented> = points.iter().filter(|(p, _)| table.height_of(*p) >= margin).copied().collect();
    let (p, n) = split(&kept);
    let (seg, _) = segment_on_table_with_margin(&p, Some(&n), &SegmentConfig::default(), None, &known);
    let object: Vec<Oriented> = kept.iter().zip(&seg.labels).filter(|(_, l)| **l == SegmentLabel::Object).map(|(p, _)| *p).collect();
    let points = if unusable(object.len(), kept.len()) { kept } else { object };
    Cleaned { points, support: Some(plane(&table)), note }
}

/// `cut`: Plane Cut where the app puts it by itself, then Isolate Object (`plane_cut.rs`,
/// `scancraft-synth/src/app_pipeline.rs::{plane_cut, isolate_after_cut}`).
fn cut(points: &[Oriented]) -> Cleaned {
    let stride = (points.len() / 400_000).max(1);
    let (p, n): (Vec<Vec3>, Vec<Vec3>) = points.iter().step_by(stride).copied().unzip();
    let found = find_table(&p, Some(&n), &SegmentConfig::default(), Some(Vec3::Z)).filter(|f| !cut_deletes_its_body(&p, Some(&n), &f.plane, 0.5));
    let table = found.map(|f| f.plane).unwrap_or_else(|| {
        let low = p.iter().map(|p| p.z).fold(f32::INFINITY, f32::min);
        let c = p.iter().sum::<Vec3>() / p.len().max(1) as f32;
        SupportPlane { point: Vec3::new(c.x, c.y, low), normal: Vec3::Z }
    });
    cut_at(points, table, 0.5, if found.is_some() { "table found".into() } else { "no table: grid".into() })
}

/// `part`: what a user does who sees that `auto` and `cut` leave the turntable on the scan: a
/// second Plane Cut picked on the turntable's top (Pick Surface), then Isolate Object. The top is
/// the largest flat layer parallel to the table.
fn part(first: &Cleaned) -> Cleaned {
    let table = first.support.expect("a cut has a plane");
    let level: Vec<f32> = first.points.iter().filter(|(_, n)| n.dot(table.normal) > 0.95).map(|(p, _)| table.distance(*p)).collect();
    let mut bins: HashMap<i32, usize> = HashMap::new();
    for h in &level {
        *bins.entry((h / 0.25).round() as i32).or_default() += 1;
    }
    let mode = bins.iter().max_by_key(|(k, n)| (**n, -**k)).map_or(0.0, |(k, _)| *k as f32 * 0.25);
    let mut top: Vec<f32> = level.into_iter().filter(|h| (h - mode).abs() < 1.0).collect();
    top.sort_by(f32::total_cmp);
    let h = top[top.len() / 2];
    cut_at(&first.points, SupportPlane { point: table.normal * (h - table.d), normal: table.normal }, 0.5, format!("turntable {h:.1} mm over the table"))
}

/// Remove Outliers 12 / 3.
fn sor(c: &Cleaned) -> Cleaned {
    let flags = outlier_flags(&split(&c.points).0, 12, 3.0);
    Cleaned { points: without(&c.points, &flags), support: c.support, note: format!("{} outliers", flags.iter().filter(|f| **f).count()) }
}

/// The cleanings, each for R1, R2, R3 in turn.
const CLEANINGS: [&str; 5] = ["auto", "cut", "cut+sor", "part", "part+sor"];

struct Data {
    /// The part alone in each scan's frame: the points every error is measured on.
    part: [Cleaned; 3],
    cleaned: HashMap<&'static str, [Cleaned; 3]>,
    /// R2 and R3 from Revo's Fused export, `auto`.
    fused: [Cleaned; 2],
    markers: [Vec<Marker>; 3],
    /// Scan k -> R3.
    to_r3: [Transform; 3],
}

impl Data {
    /// The reference pose `b <- a`.
    fn truth(&self, a: usize, b: usize) -> Transform {
        compose(&self.to_r3[b].inverse(), &self.to_r3[a])
    }
}

/// Fine ICP of `source` onto `target` from `guess`, twice (the second time from its own result).
fn settle(source: &PassCloud, target: &PassCloud, guess: Transform) -> Transform {
    refine_fine(source, target, refine_fine(source, target, guess, 0.5).transform, 0.5).transform
}

fn pass(c: &Cleaned) -> PassCloud {
    PassCloud { points: c.points.clone(), views: Vec::new(), support: c.support }
}

/// Rough poses of the part (R3 <- R1, R3 <- R2) from its features, checked by eye on the views
/// (`SCANCRAFT_SCRAPER_OUT`): screw head on screw head, slider on slider; post, two dimples and
/// slot on the back. They only have to be within a few millimetres; the ICP on the shared face
/// does the rest.
const ROUGH_R1_TO_R3: ([f32; 4], [f32; 3]) = ([0.527, 0.054, 0.073, 0.845], [-82.3, 250.0, 148.3]);
const ROUGH_R2_TO_R3: ([f32; 4], [f32; 3]) = ([0.737, -0.057, -0.038, -0.673], [-43.8, -311.8, 231.6]);

fn data() -> Option<&'static Data> {
    static DATA: OnceLock<Option<Data>> = OnceLock::new();
    DATA.get_or_init(|| {
        let files = files()?;
        let raw = NAMES.map(|k| scene(&files, k));
        // Every cleaning works on one scan alone: all of them at once.
        let each = |scans: &[Vec<Oriented>], clean: fn(&[Oriented]) -> Cleaned| -> Vec<Cleaned> { scans.par_iter().map(|p| clean(p)).collect() };
        let three = |v: Vec<Cleaned>| -> [Cleaned; 3] { v.try_into().ok().expect("three scans") };
        let fused_raw = ["R2_fused", "R3_fused"].map(|k| scene(&files, k));
        let ((autos, cuts), fused) = rayon::join(|| rayon::join(|| three(each(&raw, auto)), || three(each(&raw, cut))), || each(&fused_raw, auto));
        // Revo cropped R2 to the part: there is no turntable to cut away, `auto` keeps the part.
        let part = [part(&cuts[0]), autos[1].clone(), part(&cuts[2])];
        let sors = |c: &[Cleaned; 3]| three(c.par_iter().map(sor).collect());
        let mut cleaned = HashMap::new();
        cleaned.insert("cut+sor", sors(&cuts));
        cleaned.insert("part+sor", sors(&part));
        cleaned.insert("auto", autos);
        cleaned.insert("cut", cuts);
        cleaned.insert("part", part.clone());
        let fused: [Cleaned; 2] = fused.try_into().ok().expect("two fused clouds");
        let rough = |(q, t): ([f32; 4], [f32; 3])| scancraft_align::rigid(glam::Quat::from_array(q), Vec3::from(t));
        let r3 = pass(&part[2]);
        let to_r3 = [settle(&pass(&part[0]), &r3, rough(ROUGH_R1_TO_R3)), settle(&pass(&part[1]), &r3, rough(ROUGH_R2_TO_R3)), Transform::default()];
        let markers = NAMES.map(|k| markers(&files[k]));
        Some(Data { part, cleaned, fused, markers, to_r3 })
    })
    .as_ref()
}

fn out_dir(name: &str) -> Option<PathBuf> {
    let dir = PathBuf::from(std::env::var_os("SCANCRAFT_SCRAPER_OUT")?).join(name.replace([' ', '+'], "_"));
    std::fs::create_dir_all(&dir).expect("output folder");
    Some(dir)
}

/// Views of clouds placed at the given poses, seen along `up`.
fn views(name: &str, layers: &[(&[Oriented], Transform)], up: Vec3) {
    let Some(dir) = out_dir(name) else { return };
    let scans: Vec<merge_ply::Scan> = layers.iter().map(|(p, _)| merge_ply::Scan { name: String::new(), path: PathBuf::new(), pass: PassCloud { points: p.to_vec(), ..Default::default() }, file_points: 0, import_s: 0.0, segment_s: 0.0 }).collect();
    let poses: Vec<Option<Transform>> = layers.iter().map(|l| Some(l.1)).collect();
    merge_ply::write_views(&dir, &merge_ply::placed_layers(&scans, &poses), up).expect("views");
}

// ------------------------------------------------------------------- the marker constellations

/// Mutual nearest markers under `t` (`b <- a`) within `limit` whose normals agree within 30 degrees.
fn matches(a: &[Marker], b: &[Marker], t: &Transform, limit: f32) -> Vec<(Vec3, Vec3)> {
    let moved: Vec<Marker> = a.iter().map(|(c, n)| (t.transform_point3(*c), t.rotation * *n)).collect();
    let nearest = |c: Vec3, set: &[Marker]| set.iter().enumerate().map(|(k, m)| (m.0.distance(c), k)).fold((f32::INFINITY, usize::MAX), |x, y| if y.0 < x.0 { y } else { x });
    moved
        .iter()
        .enumerate()
        .filter_map(|(i, (c, n))| {
            let (d, j) = nearest(*c, b);
            (d < limit && n.dot(b[j].1) > 0.866 && nearest(b[j].0, &moved).1 == i).then(|| (a[i].0, b[j].0))
        })
        .collect()
}

/// The rigid motions that lay one marker constellation on the other, most matches first, found
/// from marker triples alone (sides over 20 mm, equal within 0.5 mm): no alignment result is used.
fn constellations(a: &[Marker], b: &[Marker]) -> Vec<(Transform, Vec<(Vec3, Vec3)>)> {
    let side = |s: &[Marker], i: usize, j: usize| s[i].0.distance(s[j].0);
    let mut sides: Vec<(f32, usize, usize)> = (0..b.len()).flat_map(|i| (0..b.len()).map(move |j| (i, j))).filter(|(i, j)| i != j).map(|(i, j)| (side(b, i, j), i, j)).filter(|s| s.0 > 20.0).collect();
    sides.sort_by(|x, y| x.0.total_cmp(&y.0));
    let centre = a.iter().map(|m| m.0).sum::<Vec3>() / a.len().max(1) as f32;
    let mut found: Vec<(Transform, Vec<(Vec3, Vec3)>)> = Vec::new();
    for (i, j) in (0..a.len()).flat_map(|i| (i + 1..a.len()).map(move |j| (i, j))) {
        let ij = side(a, i, j);
        if ij <= 20.0 {
            continue;
        }
        let from = sides.partition_point(|s| s.0 < ij - 0.5);
        for &(_, p, q) in sides[from..].iter().take_while(|s| s.0 <= ij + 0.5) {
            for k in j + 1..a.len() {
                let (ik, jk) = (side(a, i, k), side(a, j, k));
                if ik <= 20.0 || jk <= 20.0 {
                    continue;
                }
                for r in (0..b.len()).filter(|&r| r != p && r != q && (side(b, p, r) - ik).abs() <= 0.5 && (side(b, q, r) - jk).abs() <= 0.5) {
                    let Some(mut t) = horn::horn(&[(a[i].0, b[p].0), (a[j].0, b[q].0), (a[k].0, b[r].0)]) else { continue };
                    let mut m = matches(a, b, &t, 1.0);
                    for _ in 0..3 {
                        if let Some(better) = (m.len() >= 4).then(|| horn::horn(&m)).flatten() {
                            t = better;
                            m = matches(a, b, &t, 1.0);
                        }
                    }
                    if m.len() < 4 {
                        continue;
                    }
                    let same = |o: &Transform| o.rotation.angle_between(t.rotation).to_degrees() < 5.0 && o.transform_point3(centre).distance(t.transform_point3(centre)) < 10.0;
                    match found.iter_mut().find(|f| same(&f.0)) {
                        Some(f) if f.1.len() < m.len() => *f = (t, m),
                        Some(_) => {}
                        None => found.push((t, m)),
                    }
                }
            }
        }
    }
    found.sort_by_key(|f| std::cmp::Reverse(f.1.len()));
    found
}

// --------------------------------------------------------------------------------- the runs

struct Run {
    name: String,
    error: Agreement,
    settled: bool,
    ambiguous: bool,
    poor: bool,
    offered: bool,
    /// The cleaning kept the part and nothing else ([`isolated_right`]) on every scan of the run.
    clean: bool,
}

impl Run {
    fn right(&self) -> bool {
        self.error.within(MAX_DEG, MAX_MM)
    }

    /// What the run breaks, if anything: a wrong result may not be settled. With the part cleanly
    /// isolated it also has to be flagged or Poor, and the right placement has to be offered; a scan
    /// that kept the turntable or lost most of the part is an isolation problem and is not asked
    /// for more.
    fn fault(&self) -> Option<&'static str> {
        match self {
            r if r.right() => None,
            r if r.settled => Some("WRONG AND SETTLED"),
            r if r.clean && !r.ambiguous && !r.poor => Some("WRONG AND NOT FLAGGED"),
            r if r.clean && !r.offered => Some("WRONG AND THE RIGHT PLACEMENT NOT OFFERED"),
            _ => None,
        }
    }
}

/// (share of the part's points the cleaning kept, points it kept that are not the part's).
fn against_part(c: &Cleaned, part: &Cleaned) -> (f32, usize) {
    let index = |p: &[Oriented]| Index::new(p.iter().map(|p| p.0).collect());
    let (all, only) = (index(&c.points), index(&part.points));
    let near = |i: &Index, p: Vec3, r: f32| i.nearest(p).is_some_and(|(d, _)| d <= r * r);
    let kept = part.points.iter().filter(|p| near(&all, p.0, 0.6)).count() as f32 / part.points.len() as f32;
    (kept, c.points.iter().filter(|p| !near(&only, p.0, 1.5)).count())
}

/// The cleaning kept (nearly) all of the part and (nearly) nothing else.
fn isolated_right(c: &Cleaned, part: &Cleaned) -> bool {
    let (kept, extra) = against_part(c, part);
    kept >= 0.9 && extra as f32 <= 0.05 * c.points.len() as f32
}

fn describe(c: &Candidate, error: Agreement) -> String {
    let q = &c.alignment.quality;
    let shell = q.shell.map_or("-".to_string(), |s| format!("{:.2} at {:+.1} mm (IQR {:.1}, piercing {:.3}{})", s.fraction, s.offset_mm, s.iqr_mm, s.piercing, if s.is_wall() { ", wall" } else { "" }));
    let how = match (c.symmetry, c.through_wall) {
        (Some(s), _) => format!("{s:?}"),
        (_, Some(w)) => format!("through a {:.1} mm wall", w.thickness_mm),
        _ => format!("features {:.1}{}", c.voxel_mm, if c.reversed { " rev" } else { "" }),
    };
    format!(
        "{:7.2} deg {:7.2} mm | score {:.4} {:9} | overlap {:.3}/{:.3} rmse {:.3} | fine {:.3}/{:.3} grazing {:.3}/{:.3} | below {:.3}/{:.3} | slide {:4.1} | shell {shell} | {how}",
        error.rotation_deg,
        error.offset_mm,
        c.score(),
        c.verdict().label(),
        q.overlap,
        c.reverse.overlap,
        q.rmse_mm,
        c.fine.conflict,
        c.reverse_fine.conflict,
        c.fine_grazing.conflict,
        c.reverse_fine_grazing.conflict,
        q.below_support,
        c.reverse.below_support,
        q.slide_mm
    )
}

/// The placements the app lets the user step through (`apps/scancraft/src/alignment.rs::placements`).
fn offers(r: &RobustAlignment, source: &[Oriented]) -> Vec<Transform> {
    let probe = probe(source, 1000);
    let mut others: Vec<&Candidate> = r.candidates.iter().chain(&r.alternatives).filter(|c| c.verdict() != Verdict::Poor).collect();
    others.sort_by(|a, b| b.score().total_cmp(&a.score()));
    let mut kept = vec![r.transform()];
    for c in others {
        if kept.len() < 8 && kept.iter().all(|k| !Agreement::between(k, &c.alignment.transform, &probe).within(1.5, 2.0)) {
            kept.push(c.alignment.transform);
        }
    }
    kept
}

/// `pose` scored the way `align_robust` scores its candidates.
fn as_candidate(source: &PassCloud, target: &PassCloud, pose: Transform, like: &Candidate) -> Candidate {
    let (src, tgt, grid) = scancraft_align::global::shared_grid(&source.points, &target.points, 1.0, 60_000);
    let config = QualityConfig::for_sample(grid.max(1.0));
    let index = |p: &[Oriented]| Index::new(p.iter().map(|p| p.0).collect());
    let (si, ti) = (index(&src), index(&tgt));
    let facing = scancraft_align::quality::dominant_direction;
    let (fine, fine_grazing) = fine_match_both(&src, &tgt, &ti, &pose, config.gate_mm, facing(&tgt));
    let (reverse_fine, reverse_fine_grazing) = fine_match_both(&tgt, &src, &si, &pose.inverse(), config.gate_mm, facing(&src));
    let mut c = *like;
    c.alignment.transform = pose;
    c.alignment.quality = evaluate(source, target, &pose, config);
    c.reverse = evaluate(target, source, &pose.inverse(), config);
    (c.fine, c.fine_grazing, c.reverse_fine, c.reverse_fine_grazing) = (fine, fine_grazing, reverse_fine, reverse_fine_grazing);
    (c.symmetry, c.through_wall, c.outline) = (None, None, None);
    c.at_tolerance(like.fine.tolerance_mm)
}

fn wanted(name: &str) -> bool {
    std::env::var("SCRAPER_ONLY").map_or(true, |only| name.contains(&only))
}

fn config() -> RobustConfig {
    let mut c = RobustConfig::default();
    if std::env::var_os("SCRAPER_NO_WALL").is_some() {
        c.thin_wall = None;
    }
    c
}

/// One Align Pass, printed as a table row and judged. `part` are the moved scan's points the
/// error is measured on, `truth` the reference `target <- source`.
fn run(name: &str, source: &PassCloud, target: &PassCloud, part: &[Oriented], truth: &Transform, clean: bool) -> Option<Run> {
    if !wanted(name) {
        return None;
    }
    let probe = probe(part, 4000);
    let error = |t: &Transform| Agreement::between(t, truth, &probe);
    let t0 = Instant::now();
    let result = align_robust(source, target, &config());
    let seconds = t0.elapsed().as_secs_f32();
    let r = match result {
        Ok(r) => r,
        Err(e) => {
            println!("| {name} | none | {e} | | | | {seconds:.2} |");
            return Some(Run { name: name.into(), error: Agreement { rotation_deg: 180.0, offset_mm: f32::INFINITY }, settled: false, ambiguous: false, poor: true, offered: false, clean });
        }
    };
    let e = error(&r.transform());
    let run = Run {
        name: name.into(),
        error: e,
        settled: r.verdict() == Verdict::Good && r.consistent && !r.ambiguous(),
        ambiguous: r.ambiguous(),
        poor: r.verdict() == Verdict::Poor,
        offered: offers(&r, &source.points).iter().any(|t| error(t).within(MAX_DEG, MAX_MM)),
        clean,
    };
    let flag = r.ambiguity.map_or("no".to_string(), |a| format!("yes {:.2}", a.ratio));
    println!("| {name} | {:.2} deg / {:.2} mm | {}{} | {:?} | {flag} | {} | {seconds:.2} | {}", e.rotation_deg, e.offset_mm, r.verdict().label(), if r.best.through_wall.is_some() { " (wall)" } else { "" }, r.consistency, if run.offered { "yes" } else { "no" }, run.fault().unwrap_or(if run.right() { "right" } else { "asks" }));
    if std::env::var_os("SCRAPER_CANDIDATES").is_some() {
        println!("      best      {}", describe(&r.best, e));
        for c in r.candidates.iter().chain(&r.alternatives) {
            println!("                {}", describe(c, error(&c.alignment.transform)));
        }
        println!("      reference {}", describe(&as_candidate(source, target, *truth, &r.best), error(truth)));
        let refined = refine_fine(source, target, *truth, 1.0).transform;
        println!("      ICP of it {}", describe(&as_candidate(source, target, refined, &r.best), error(&refined)));
    }
    let up = scancraft_align::quality::dominant_direction(&target.points).unwrap_or(Vec3::Z);
    views(name, &[(&target.points, Transform::default()), (&source.points, r.transform())], up);
    Some(run)
}

const HEAD: &str = "| run | error | verdict | direction check | ambiguous | offered | s | judged |";

fn judge(runs: impl IntoIterator<Item = Run>) {
    let faults: Vec<String> = runs.into_iter().filter_map(|r| r.fault().map(|f| format!("{}: {:.1} deg / {:.1} mm, {f}", r.name, r.error.rotation_deg, r.error.offset_mm))).collect();
    assert!(faults.is_empty(), "\n{}", faults.join("\n"));
}

// -------------------------------------------------------------------------------- the tests

/// What each cleaning leaves of each scan (a table), and that the cleaning the runs are judged on
/// (`part`) keeps the part without the turntable.
#[test]
#[ignore = "needs SCANCRAFT_SCRAPER_DATA"]
fn what_the_cleanings_keep() {
    let Some(d) = data() else { return };
    println!("| cleaning | scan | points | of the part | not the part | plane | note |");
    for name in CLEANINGS {
        for (k, c) in d.cleaned[name].iter().enumerate() {
            let (kept, extra) = against_part(c, &d.part[k]);
            println!("| {name} | {} | {} | {:.1} % | {extra} | {} | {} |", NAMES[k], c.points.len(), 100.0 * kept, if c.support.is_some() { "yes" } else { "no" }, c.note);
            views(&format!("clean {name} {}", NAMES[k]), &[(&c.points, Transform::default())], scancraft_align::quality::dominant_direction(&c.points).unwrap_or(Vec3::Z));
        }
    }
    for (k, c) in d.fused.iter().enumerate() {
        let (kept, extra) = against_part(c, &d.part[k + 1]);
        println!("| auto | {}_fused | {} | {:.1} % | {extra} | {} | {} |", NAMES[k + 1], c.points.len(), 100.0 * kept, if c.support.is_some() { "yes" } else { "no" }, c.note);
    }
    for (k, c) in d.cleaned["part+sor"].iter().enumerate() {
        assert!(isolated_right(c, &d.part[k]), "{}", NAMES[k]);
    }
}

/// How good the reference poses are: the markers place the turntable (over 50 of them, a few
/// tenths of a millimetre), the part moved against it, and the part's own pose comes from a whole
/// shared face each for R1 and R2 on R3.
#[test]
#[ignore = "needs SCANCRAFT_SCRAPER_DATA"]
fn the_reference_poses_hold() {
    let Some(d) = data() else { return };
    let clouds = d.part.each_ref().map(pass);
    let q = QualityConfig::for_sample(1.0);
    for (a, b) in PAIRS {
        let found = constellations(&d.markers[a], &d.markers[b]);
        let (t, m) = &found[0];
        let next = found.get(1).map_or(0, |f| f.1.len());
        let rms = (m.iter().map(|(x, y)| t.transform_point3(*x).distance_squared(*y)).sum::<f32>() / m.len() as f32).sqrt();
        let still = evaluate(&clouds[a], &clouds[b], t, q);
        let moved_by = Agreement::between(t, &d.truth(a, b), &probe(&clouds[a].points, 4000));
        println!("{} -> {}: {} of {} / {} markers match (next {next}), {rms:.3} mm RMS; at that pose the part overlaps {:.3} at {:.2} mm RMS; the part moved {:.1} deg / {:.1} mm against the markers", NAMES[a], NAMES[b], m.len(), d.markers[a].len(), d.markers[b].len(), still.overlap, still.rmse_mm, moved_by.rotation_deg, moved_by.offset_mm);
        assert!(m.len() >= 8 && m.len() >= 2 * next && rms < 0.5, "{} -> {}", NAMES[a], NAMES[b]);
        assert!(still.overlap < 0.5, "the part did not move against the markers: they are the reference");
    }
    for (k, c) in clouds.iter().enumerate() {
        let index = Index::new(c.points.iter().map(|p| p.0).collect());
        let on = d.markers[k].iter().filter(|(p, n)| index.nearest(*p).is_some_and(|(dist, i)| dist <= 1.0 && c.points[i].1.dot(*n) > 0.866)).count();
        println!("{}: {on} markers on the part", NAMES[k]);
        assert!(on < 4, "{on} markers on the part: use them");
    }
    for k in [0, 1] {
        let t = d.to_r3[k];
        let quality = evaluate(&clouds[k], &clouds[2], &t, q);
        println!("{} -> R3 (the shared face): overlap {:.3}, {:.3} mm RMS, slide {:.1} mm", NAMES[k], quality.overlap, quality.rmse_mm, quality.slide_mm);
        // Starts around the pose come back to it: how well the shared face pins it.
        let probe = probe(&clouds[k].points, 4000);
        let centre = probe.iter().copied().sum::<Vec3>() / probe.len() as f32;
        let mut worst = Agreement { rotation_deg: 0.0, offset_mm: 0.0 };
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            for sign in [-1.0f32, 1.0] {
                let q = glam::Quat::from_axis_angle(axis, sign * 2f32.to_radians());
                let off = scancraft_align::rigid(q, centre - q * centre + axis * sign * 1.5);
                let back = Agreement::between(&settle(&clouds[k], &clouds[2], compose(&t, &off)), &t, &probe);
                worst = Agreement { rotation_deg: worst.rotation_deg.max(back.rotation_deg), offset_mm: worst.offset_mm.max(back.offset_mm) };
            }
        }
        println!("    six starts 2 deg / 1.5 mm off come back within {:.3} deg / {:.3} mm", worst.rotation_deg, worst.offset_mm);
        assert!(quality.overlap > 0.5 && quality.rmse_mm < 0.5 && worst.within(0.2, 0.3), "{quality:?}");
        views(&format!("reference {} on R3", NAMES[k]), &[(&clouds[2].points, Transform::default()), (&clouds[k].points, t)], t.rotation * scancraft_align::quality::dominant_direction(&clouds[k].points).unwrap());
    }
    let t = d.truth(1, 0);
    let quality = evaluate(&clouds[1], &clouds[0], &t, q);
    let icp = Agreement::between(&refine_fine(&clouds[1], &clouds[0], t, 0.5).transform, &t, &probe(&clouds[1].points, 4000));
    println!("R2 -> R1 (composed through R3): overlap {:.3}, {:.3} mm RMS, {:?}; an ICP of the pair alone moves it {:.2} deg / {:.2} mm", quality.overlap, quality.rmse_mm, quality.shell, icp.rotation_deg, icp.offset_mm);
    views("reference R2 on R1", &[(&clouds[0].points, Transform::default()), (&clouds[1].points, t)], scancraft_align::quality::dominant_direction(&clouds[0].points).unwrap());
}

/// Align Pass of every pair after every cleaning.
#[test]
#[ignore = "needs SCANCRAFT_SCRAPER_DATA"]
fn align_pass_of_every_pair() {
    let Some(d) = data() else { return };
    println!("{HEAD}");
    let mut runs = Vec::new();
    for name in CLEANINGS {
        let c = &d.cleaned[name];
        for (a, b) in PAIRS {
            let clean = [a, b].iter().all(|&k| isolated_right(&c[k], &d.part[k]));
            runs.extend(run(&format!("{name} {} to {}", NAMES[a], NAMES[b]), &pass(&c[a]), &pass(&c[b]), &d.part[a].points, &d.truth(a, b), clean));
        }
    }
    // The owner's files are not known: once with Revo's Fused exports instead of the previews.
    let r1 = &d.cleaned["auto"][0];
    for (name, a, b, moving, onto) in [("fused R2_fused to R1", 1, 0, &d.fused[0], r1), ("fused R3_fused to R1", 2, 0, &d.fused[1], r1), ("fused R3_fused to R2_fused", 2, 1, &d.fused[1], &d.fused[0])] {
        runs.extend(run(name, &pass(moving), &pass(onto), &d.part[a].points, &d.truth(a, b), isolated_right(moving, &d.part[a]) && isolated_right(onto, &d.part[b])));
    }
    judge(runs);
}

/// The app's Align Pass with two passes placed already: onto their union, which has no table plane
/// (`app_project.rs::project_model`).
#[test]
#[ignore = "needs SCANCRAFT_SCRAPER_DATA"]
fn align_pass_onto_the_other_two() {
    let Some(d) = data() else { return };
    println!("{HEAD}");
    let mut runs = Vec::new();
    for name in CLEANINGS {
        let c = &d.cleaned[name];
        for a in 0..3 {
            let (b, e) = ((a + 1) % 3, (a + 2) % 3);
            let mut union = pass(&c[b]);
            union.points.extend(moved(&pass(&c[e]), &d.truth(e, b)).points);
            union.support = None;
            let clean = (0..3).all(|k| isolated_right(&c[k], &d.part[k]));
            runs.extend(run(&format!("{name} {} to {}+{}", NAMES[a], NAMES[b], NAMES[e]), &pass(&c[a]), &union, &d.part[a].points, &d.truth(a, b), clean));
        }
    }
    judge(runs);
}

/// Align All with each scan as the reference (`merge_ply::align_scans`, as the app does it).
#[test]
#[ignore = "needs SCANCRAFT_SCRAPER_DATA"]
fn align_all_with_each_reference() {
    let Some(d) = data() else { return };
    println!("{HEAD}");
    let mut runs = Vec::new();
    for name in CLEANINGS {
        let c = &d.cleaned[name];
        let clean = (0..3).all(|k| isolated_right(&c[k], &d.part[k]));
        let scans: Vec<merge_ply::Scan> = c.iter().zip(NAMES).map(|(c, k)| merge_ply::Scan { name: k.into(), path: PathBuf::new(), pass: pass(c), file_points: 0, import_s: 0.0, segment_s: 0.0 }).collect();
        for reference in 0..3 {
            let title = format!("{name} all, reference {}", NAMES[reference]);
            if !wanted(&title) {
                continue;
            }
            let t0 = Instant::now();
            let mut options = merge_ply::Options { reference, ..Default::default() };
            options.graph.robust = config();
            let o = merge_ply::align_scans(&scans, &options);
            let seconds = t0.elapsed().as_secs_f32();
            for k in (0..3).filter(|&k| k != reference) {
                let probe = probe(&d.part[k].points, 4000);
                let error = |t: &Transform| Agreement::between(t, &d.truth(k, reference), &probe);
                let title = format!("{title}: {}", NAMES[k]);
                let Some(pose) = o.poses[k] else {
                    println!("| {title} | not placed | | | | | {seconds:.2} |");
                    runs.push(Run { name: title, error: Agreement { rotation_deg: 180.0, offset_mm: f32::INFINITY }, settled: false, ambiguous: false, poor: true, offered: false, clean });
                    continue;
                };
                // The verdict the app shows: against the union of the other placed passes, never Good when the
                // pass is a guess (ambiguous, weakly held, contested, or placed through a pair that was not Good itself).
                let mut union = PassCloud::default();
                for j in (0..3).filter(|&j| j != k) {
                    if let Some(p) = o.poses[j] {
                        union.points.extend(moved(&scans[j].pass, &p).points);
                    }
                }
                let verdict = evaluate(&scans[k].pass, &union, &pose, QualityConfig::for_sample(1.5)).verdict();
                let guess = o.graph.ambiguous[k].is_some() || o.weak[k].is_some() || o.graph.is_contested(k) || o.graph.is_uncertain(k);
                // The pose, or the rival of the pass's own pair with its parent.
                let parent = o.graph.parents[k].expect("placed");
                let rival = o.graph.edge(k, parent).and_then(|e| {
                    let rival = e.ambiguity?.rival.alignment.transform;
                    Some(compose(&o.poses[parent]?, &if e.from == k { rival } else { rival.inverse() }))
                });
                let offered = [Some(pose), rival].into_iter().flatten().any(|t| error(&t).within(MAX_DEG, MAX_MM));
                let e = error(&pose);
                let run = Run { name: title.clone(), error: e, settled: verdict == Verdict::Good && !guess, ambiguous: guess, poor: verdict == Verdict::Poor, offered, clean };
                let edges: Vec<String> = o.graph.edges.iter().map(|e| format!("{}-{} {:?} {:.3}{}", NAMES[e.from], NAMES[e.to], e.state, e.score, if e.ambiguity.is_some() { " ambiguous" } else { "" })).collect();
                println!("| {title} | {:.2} deg / {:.2} mm | {} | {} | {} | {} | {seconds:.2} | {}", e.rotation_deg, e.offset_mm, verdict.label(), edges.join(", "), if guess { "yes" } else { "no" }, if offered { "yes" } else { "no" }, run.fault().unwrap_or(if run.right() { "right" } else { "asks" }));
                runs.push(run);
            }
        }
    }
    judge(runs);
}
