//! Placing a pass by hand (`scancraft_align::manual`) on the synthetic scenes, against the truth.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_manual_place -- <data dir> flip [filter] [--truth-isolation]
//! cargo run --release -p scancraft-synth --example synth_manual_place -- <data dir> held [filter] [--truth-isolation]
//! cargo run --release -p scancraft-synth --example synth_manual_place -- <data dir> nudge [--seed N] [--trials N]
//! cargo run --release -p scancraft-synth --example synth_manual_place -- <data dir> range [--seed N] [--trials N]
//! ```
//!
//! - `flip`: every pass Align Pass puts more than 150 degrees off (`--all`: every pass). Starts
//!   from the pose `align_robust` finds, applies each of the three half turns, fits, and prints all
//!   three errors. The "matching" flip is the one whose hand pose, before the fit, is nearest the
//!   truth in rotation: it stands in for the user's eye, and the truth is used for nothing else.
//! - `held`: whether a pass can be held at all: `refine_fine` and `fit_from` started at the exact
//!   truth, and how far each drifts (held: either stays within 1 degree / 1.5 mm).
//! - `folded`: every pass put half a turn wrong about each axis of its own box and fitted there,
//!   then flipped back: how Flip does when the wrong placement is a half turn about such an axis.
//!   `--all`: also flipped about the two other axes (the user picks the wrong one).
//! - `mistaken`: every pass flipped away from its right place about each axis: whatever comes out is
//!   wrong, so nothing may read Good.
//! - `right`: Move / Turn from the exact truth: how a right placement reads.
//! - `nudge`: Move / Turn. The first five scenes of a fixed list whose fit from the exact truth ends
//!   within 0.5 degrees / 1 mm; each trial turns the true pose about a random axis through the
//!   pass's centre by 0-10 degrees and moves it 0-10 mm.
//! - `range`: the success rate at fixed start errors of 2 to 30 degrees and mm, the raw fit beside the
//!   fit after the "left the placement" limits.
//!
//! For `folded`, `mistaken` and `right` the scenes can be made worse than the scanner model has them:
//! `--noise 0.23` moves the points along their normals by that much more (standard deviation, mm; it
//! changes over `--cell` mm, 6 by default, as the surface of a dense Full-field scan does), `--no-sides`
//! leaves out what faces sideways, and `--detail` prints what the verdict rests on.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use glam::{Quat, Vec3};
use scancraft_align::cloud::Rng;
use scancraft_align::{compose, fit_from, half_turn, pass_axes, rigid, HandFitConfig, HandOutcome, PassCloud};
use scancraft_core::Transform;
use scancraft_synth::app_pipeline as app;
use scancraft_synth::Truth;

/// Scenes of the `nudge` mode, in the order they are tried: (scene, pass id).
const NUDGE_SCENES: [(&str, usize); 11] = [
    ("shell_two_pass", 2),
    ("shell_three_pass", 3),
    ("flat_two_pass_offset", 2),
    ("flat_two_pass_tilt", 2),
    ("perforated_grille_same_side", 2),
    ("flat_vents_same_side", 2),
    ("box_edges", 2),
    ("perforated_grille", 2),
    ("plate_screws_bosses_ribs", 2),
    ("heldout_faces_a", 2),
    ("heldout_faces_b", 2),
];

/// How the scenes are made worse than they were written.
#[derive(Clone, Copy)]
struct Worse {
    noise_mm: f32,
    cell_mm: f32,
    no_sides: bool,
}

/// `pass` with noise along its normals that changes smoothly over `cell_mm`, and without what faces
/// sideways (more than 60 degrees off its thinnest axis).
fn made_worse(pass: &PassCloud, worse: Worse, seed: u64) -> PassCloud {
    let mut out = pass.clone();
    if worse.no_sides {
        let up = pass_axes(pass).expect("axes").axes[2];
        out.points.retain(|p| p.1.dot(up).abs() > 0.5);
    }
    if worse.noise_mm > 0.0 {
        let at = |c: glam::IVec3| -> f32 {
            let key = [c.x, c.y, c.z].iter().fold(seed.wrapping_add(1), |h, v| (h ^ (*v as i64 as u64)).wrapping_mul(0x100_0000_01b3).rotate_left(23));
            let mut rng = Rng::new(key);
            rng.next_u64();
            rng.normal()
        };
        for (p, n) in &mut out.points {
            let q = *p / worse.cell_mm;
            let (c, f) = (q.floor().as_ivec3(), q - q.floor());
            let (mut sum, mut squares) = (0.0f32, 0.0f32);
            for k in 0..8 {
                let corner = glam::IVec3::new(k & 1, k >> 1 & 1, k >> 2 & 1);
                let w = (0..3).map(|i| if corner[i] == 1 { f[i] } else { 1.0 - f[i] }).product::<f32>();
                sum += w * at(c + corner);
                squares += w * w;
            }
            *p += *n * (worse.noise_mm * sum / squares.sqrt());
        }
    }
    out
}

/// One moving pass against pass 1.
struct Pair {
    id: usize,
    source: PassCloud,
    target: PassCloud,
    truth: Transform,
    /// Of the points taken for the object, those that are table or clutter, %: (pass, pass 1).
    clutter: (f32, f32),
}

impl Pair {
    fn made_worse(self, worse: Worse) -> Pair {
        Pair { source: made_worse(&self.source, worse, 2 * self.id as u64), target: made_worse(&self.target, worse, 1), ..self }
    }

    fn error(&self, t: &Transform) -> (f32, f32) {
        let probe = scancraft_align::probe(&self.source.points, 5000);
        (scancraft_align::rotation_angle(t.rotation, self.truth.rotation).to_degrees(), scancraft_align::rms_displacement_on(t, &self.truth, &probe))
    }
}

fn load(dir: &Path, truth_isolation: bool) -> Vec<Pair> {
    let Ok(truth) = Truth::load(dir) else { return Vec::new() };
    if truth.passes.len() < 2 {
        return Vec::new();
    }
    let passes = match app::load_passes(dir, &truth) {
        Ok(p) => p,
        Err(e) => {
            println!("{}: load failed: {e}", dir.display());
            return Vec::new();
        }
    };
    // As `synth_align` isolates them.
    let isolations: Vec<app::Isolation> = passes
        .iter()
        .map(|p| match (&p.labels, truth_isolation) {
            (Some(l), true) => {
                let object: Vec<bool> = l.iter().map(|v| *v != scancraft_synth::write::LABEL_TABLE).collect();
                let kept = object.iter().filter(|o| **o).count();
                app::Isolation { object, support: app::isolate(&p.points).support, kept, fallback: false, seconds: 0.0 }
            }
            _ => app::isolate(&p.points),
        })
        .collect();
    let poses: Vec<Transform> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
    let placed = app::place(&passes, &isolations, &poses, false);
    let clutter = |i: usize| {
        let Some(l) = &passes[i].labels else { return 0.0 };
        let kept = isolations[i].object.iter().filter(|k| **k).count().max(1);
        let stray = isolations[i].object.iter().zip(l).filter(|(k, l)| **k && **l == scancraft_synth::write::LABEL_TABLE).count();
        100.0 * stray as f32 / kept as f32
    };
    placed
        .iter()
        .enumerate()
        .skip(1)
        .map(|(i, p)| {
            let (source, target) = app::align_clouds(p, &placed[0]);
            Pair { id: passes[i].id, source, target, truth: poses[i], clutter: (clutter(i), clutter(0)) }
        })
        .collect()
}

fn scenes(data: &str, filter: &str) -> Vec<(String, PathBuf)> {
    let mut s: Vec<(String, PathBuf)> = std::fs::read_dir(data)
        .expect("read the data dir")
        .flatten()
        .map(|e| (e.file_name().to_string_lossy().to_string(), e.path()))
        .filter(|(n, p)| p.join("truth.json").is_file() && filter.split(',').any(|f| n.contains(f)))
        .collect();
    s.sort();
    s
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let option = |name: &str| args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).and_then(|v| v.parse::<u64>().ok());
    let number = |name: &str| args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).and_then(|v| v.parse::<f32>().ok());
    let taken: Vec<usize> = ["--seed", "--trials", "--noise", "--cell"].iter().filter_map(|n| args.iter().position(|a| a == n)).map(|i| i + 1).collect();
    let positional: Vec<&String> = args.iter().enumerate().filter(|(i, a)| !a.starts_with("--") && !taken.contains(i)).map(|(_, a)| a).collect();
    let flag = |name: &str| args.iter().any(|a| a == name);
    let (Some(data), Some(mode)) = (positional.first(), positional.get(1)) else {
        eprintln!("usage: synth_manual_place <data dir> flip|held|folded|mistaken|right|nudge|range [filter] [--truth-isolation] [--all] [--seed N] [--trials N] [--noise MM] [--cell MM] [--no-sides] [--detail]");
        std::process::exit(2);
    };
    let filter = positional.get(2).map_or("", |s| s.as_str());
    let (seed, trials) = (option("--seed").unwrap_or(1), option("--trials").unwrap_or(10) as usize);
    match mode.as_str() {
        "flip" => flip(data, filter, flag("--truth-isolation"), flag("--all"), flag("--list")),
        "held" => held(data, filter, flag("--truth-isolation"), flag("--list")),
        "folded" | "mistaken" | "right" => {
            let worse = Worse { noise_mm: number("--noise").unwrap_or(0.0), cell_mm: number("--cell").unwrap_or(6.0), no_sides: flag("--no-sides") };
            match mode.as_str() {
                "folded" => folded(data, filter, flag("--truth-isolation"), flag("--all"), worse, flag("--detail")),
                "mistaken" => mistaken(data, filter, flag("--truth-isolation"), worse, flag("--detail")),
                _ => right(data, filter, flag("--truth-isolation"), worse, flag("--detail")),
            }
        }
        "nudge" => nudge(data, seed, trials, flag("--list")),
        "range" => range(data, seed, trials),
        other => eprintln!("unknown mode {other}"),
    }
}

/// How far `refine_fine` and `fit_from` drift from the exact truth.
fn drift(p: &Pair) -> ((f32, f32), (f32, f32), scancraft_align::HandFit) {
    let fine = scancraft_align::global::refine_fine(&p.source, &p.target, p.truth, 1.0);
    let hand = fit_from(&p.source, std::slice::from_ref(&p.target), &p.truth, None, &HandFitConfig::moved()).expect("enough points");
    let own = hand.fitted.map_or((f32::INFINITY, f32::INFINITY), |c| p.error(&c.alignment.transform));
    (p.error(&fine.transform), own, hand)
}

/// `--list`: every fit `fit_from` tried, with its error.
fn list(p: &Pair, r: &scancraft_align::HandFit) {
    for c in std::iter::once(&r.hand).chain(&r.tried) {
        let e = p.error(&c.alignment.transform);
        let q = &c.alignment.quality;
        println!("        {:7.2} deg {:7.2} mm  score {:.6} {:>9} overlap {:.3} rms {:.3} conflict {:.3} fine x{:.2}/{:.2} noise {:.3}/{:.3} wall {:?}", e.0, e.1, c.score(), c.verdict().label(), q.overlap, q.rmse_mm, q.visibility_conflict, c.fine.factor(), c.reverse_fine.factor(), c.fine.noise_mm, c.reverse_fine.noise_mm, q.wall().map(|w| (w.pairs, w.offset_mm)));
    }
}

fn held(data: &str, filter: &str, truth_isolation: bool, show: bool) {
    println!("{:30} {:>4} {:>18} {:>18} {:>5}", "scene", "pass", "refine_fine", "fit_from", "held");
    for (name, dir) in scenes(data, filter) {
        for p in load(&dir, truth_isolation) {
            let (fine, own, hand) = drift(&p);
            if show {
                list(&p, &hand);
            }
            let ok = |e: (f32, f32)| e.0 <= 1.0 && e.1 <= 1.5;
            println!("{name:30} {:>4} {:>8.3} {:>8.3}  {:>8.3} {:>8.3}  {:>5}", p.id, fine.0, fine.1, own.0, own.1, if ok(fine) || ok(own) { "yes" } else { "no" });
        }
    }
}

/// The app shows the fit as Good: its verdict is, and no other placement fits almost as well.
fn shown_good(h: &scancraft_align::HandFit) -> bool {
    h.ambiguity.is_none() && h.fitted.is_some_and(|c| c.verdict() == scancraft_align::Verdict::Good)
}

fn outcome(h: &scancraft_align::HandFit) -> String {
    match h.outcome {
        HandOutcome::Fitted => h.fitted.map_or("fitted".into(), |c| format!("{}{}", c.verdict().label(), h.ambiguity.map(|a| format!(", ambiguous {:.2}", a.ratio)).unwrap_or_default())),
        HandOutcome::LeftPlacement(why) => format!("{why:?}"),
        HandOutcome::NothingToHold => "Nothing".into(),
    }
}

fn flip(data: &str, filter: &str, truth_isolation: bool, all: bool, show: bool) {
    let (mut checked, mut good) = (0, 0);
    for (name, dir) in scenes(data, filter) {
        for p in load(&dir, truth_isolation) {
            let t0 = Instant::now();
            let found = match scancraft_align::align_robust(&p.source, &p.target, &scancraft_align::RobustConfig::default()) {
                Ok(r) => r,
                Err(e) => {
                    println!("{name} pass {}: Align Pass failed: {e}", p.id);
                    continue;
                }
            };
            let auto = p.error(&found.transform());
            if auto.0 <= 150.0 && !all {
                continue;
            }
            println!("{name} pass {}: Align Pass {:.2} deg {:.2} mm, {} ({:.0} s)", p.id, auto.0, auto.1, found.verdict().label(), t0.elapsed().as_secs_f32());
            let t1 = Instant::now();
            let axes = pass_axes(&p.source).expect("axes");
            let axes_s = t1.elapsed().as_secs_f32();
            // The needed half turn: truth = found . H, so H = found^-1 . truth in the pass's frame.
            let need = compose(&found.transform().inverse(), &p.truth);
            let (need_axis, need_angle) = need.rotation.to_axis_angle();
            println!("    clutter in the object: {:.0} % of the pass, {:.0} % of pass 1", p.clutter.0, p.clutter.1);
            println!("    box {:.1} x {:.1} x {:.1} mm ({axes_s:.2} s); needed: {:.1} deg", axes.size_mm[0], axes.size_mm[1], axes.size_mm[2], need_angle.to_degrees());
            let hands: Vec<Transform> = axes.axes.iter().map(|a| half_turn(&found.transform(), *a, axes.centre)).collect();
            let matching = (0..3).min_by(|&a, &b| p.error(&hands[a]).0.total_cmp(&p.error(&hands[b]).0)).unwrap_or(0);
            for (k, hand) in hands.iter().enumerate() {
                let t = Instant::now();
                let r = fit_from(&p.source, std::slice::from_ref(&p.target), hand, Some(&found.transform()), &HandFitConfig::flipped()).expect("enough points");
                let s = t.elapsed().as_secs_f32();
                let start = p.error(hand);
                let axis_off = axes.axes[k].dot(need_axis).abs().clamp(0.0, 1.0).acos().to_degrees();
                let end = r.fitted.map(|c| p.error(&c.alignment.transform));
                let raw = r.unlimited().map(|c| p.error(&c.alignment.transform));
                let ends = end.map_or("kept the hand pose".into(), |e| format!("{:.2} deg {:.2} mm", e.0, e.1));
                println!(
                    "  {} {:6} flip (axis {axis_off:.1} deg off): hand {:.2} deg {:.2} mm -> {ends}, {} | moved {} | best fit anywhere {} | {s:.1} s",
                    if k == matching { "*" } else { " " },
                    ["long", "middle", "short"][k],
                    start.0,
                    start.1,
                    outcome(&r),
                    r.moved.map_or("-".into(), |m| format!("{:.1} deg {:.1} mm", m.rotation_deg, m.offset_mm)),
                    raw.map_or("-".into(), |e| format!("{:.2} deg {:.2} mm", e.0, e.1)),
                );
                if show {
                    list(&p, &r);
                }
                if k == matching {
                    checked += 1;
                    let ok = end.is_some_and(|e| e.0 <= 1.0 && e.1 <= 1.5);
                    good += usize::from(ok);
                    let (fine, own, _) = drift(&p);
                    println!("      {}; from the exact truth: refine_fine {:.2} deg {:.2} mm, fit_from {:.2} deg {:.2} mm", if ok { "PLACED" } else { "MISSED" }, fine.0, fine.1, own.0, own.1);
                    if let Some(a) = r.ambiguity {
                        let e = p.error(&a.rival.alignment.transform);
                        println!("      the rival (Next Placement): {:.2} deg {:.2} mm, {:.2} of the score", e.0, e.1, a.ratio);
                    }
                    if let Some(e) = end.filter(|e| (e.0 > 5.0 || e.1 > 5.0) && shown_good(&r)) {
                        println!("      WRONG BUT GOOD: {:.2} deg {:.2} mm", e.0, e.1);
                    }
                }
            }
        }
    }
    println!("\n{good} of {checked} matching flips end within 1 deg / 1.5 mm");
}

/// Every pass put half a turn wrong about each axis of its box, fitted there (the wrong placement
/// a search settles on), then flipped back by the tool.
fn folded(data: &str, filter: &str, truth_isolation: bool, all: bool, worse: Worse, details: bool) {
    let (mut checked, mut good, mut wrong_good) = (0, 0, 0);
    println!("{:30} {:>4} {:6} {:>17} {:>17} {:>17}", "scene", "pass", "axis", "wrong placement", "after the flip", "after the fit");
    for (name, dir) in scenes(data, filter) {
        for p in load(&dir, truth_isolation) {
            let p = p.made_worse(worse);
            let axes = pass_axes(&p.source).expect("axes");
            for (k, flip) in (0..3).flat_map(|k| (0..3).map(move |j| (k, j))).filter(|(k, j)| all || k == j) {
                let wrong = scancraft_align::global::refine_fine(&p.source, &p.target, half_turn(&p.truth, axes.axes[k], axes.centre), 1.0).transform;
                let hand = half_turn(&wrong, axes.axes[flip], axes.centre);
                let r = fit_from(&p.source, std::slice::from_ref(&p.target), &hand, Some(&wrong), &HandFitConfig::flipped()).expect("enough points");
                let end = r.fitted.map(|c| p.error(&c.alignment.transform));
                let ok = end.is_some_and(|e| e.0 <= 1.0 && e.1 <= 1.5);
                if k == flip {
                    checked += 1;
                    good += usize::from(ok);
                }
                let bad = end.is_some_and(|e| e.0 > 5.0 || e.1 > 5.0) && shown_good(&r);
                wrong_good += usize::from(bad);
                if std::env::args().any(|a| a == "--tried") {
                    for c in &r.tried {
                        let (e, m) = (p.error(&c.alignment.transform), scancraft_align::Agreement::between(&hand, &c.alignment.transform, &[axes.centre, axes.centre + 30.0 * axes.axes[0], axes.centre + 30.0 * axes.axes[1]]));
                        println!("      {:7.2} deg {:7.2} mm score {:.3} contact {:.2} fine {:.2} {:?}, from the hand {:.1} deg {:.1} mm", e.0, e.1, c.score(), c.alignment.quality.contact(), c.fine.factor(), c.verdict(), m.rotation_deg, m.offset_mm);
                    }
                }
                let show = |e: (f32, f32)| format!("{:7.2} {:7.2}", e.0, e.1);
                println!("{name:30} {:>4} {:6} {:>17} {:>17} {:>17} {} {}{}", p.id, ["long", "middle", "short"][k], show(p.error(&wrong)), show(p.error(&hand)), end.map_or("-".into(), show), outcome(&r), if ok { "" } else if bad { "WRONG BUT GOOD" } else { "missed" }, if all { format!(" (flipped about {}; noise {:.3} mm)", ["long", "middle", "short"][flip], r.fitted.map_or(0.0, |c| c.fine.noise_mm)) } else { String::new() });
                if details {
                    detail(&p, &r);
                }
            }
        }
    }
    println!("\n{good} of {checked} flips back end within 1 deg / 1.5 mm, {wrong_good} wrong but Good");
}

/// What the verdict rests on: the fit's own, how the two scans lie on each other, and the rivals.
fn detail(p: &Pair, r: &scancraft_align::HandFit) {
    let Some(c) = r.fitted else { return };
    let q = c.alignment.quality;
    let own = scancraft_align::Candidate { alignment: scancraft_align::Alignment { quality: scancraft_align::Quality { faces: None, ..q }, ..c.alignment }, ..c };
    println!("      by itself {}, faces {:?}, scatter {:.3}/{:.3} mm of {}/{} pairs, wall {} pairs, score {:.4}", own.verdict().label(), q.faces, c.fine.noise_mm, c.reverse_fine.noise_mm, c.fine.pairs, c.reverse_fine.pairs, q.wall().map_or(0, |w| w.pairs), c.score());
    for rival in &r.rivals {
        let e = p.error(&rival.found.rival.alignment.transform);
        println!("      rival {:.2}{} {:.2} deg {:.2} mm", rival.found.ratio, if rival.before { " where it was" } else { "" }, e.0, e.1);
    }
}

/// Every pass flipped away from its right place.
fn mistaken(data: &str, filter: &str, truth_isolation: bool, worse: Worse, details: bool) {
    let (mut n, mut wrong_good) = (0, 0);
    for (name, dir) in scenes(data, filter) {
        for p in load(&dir, truth_isolation) {
            let p = p.made_worse(worse);
            let axes = pass_axes(&p.source).expect("axes");
            for k in 0..3 {
                let hand = half_turn(&p.truth, axes.axes[k], axes.centre);
                let r = fit_from(&p.source, std::slice::from_ref(&p.target), &hand, Some(&p.truth), &HandFitConfig::flipped()).expect("enough points");
                let end = r.fitted.map(|c| p.error(&c.alignment.transform));
                let bad = shown_good(&r) && end.is_some_and(|e| e.0 > 1.0 || e.1 > 1.5);
                (n, wrong_good) = (n + 1, wrong_good + usize::from(bad));
                println!("{name:30} {:>4} {:6} -> {} {}{}", p.id, ["long", "middle", "short"][k], end.map_or("kept".into(), |e| format!("{:.2} deg {:.2} mm", e.0, e.1)), outcome(&r), if bad { " WRONG BUT GOOD" } else { "" });
                if details {
                    detail(&p, &r);
                }
            }
        }
    }
    println!("\n{wrong_good} of {n} flips away from the right place read Good");
}

/// Move / Turn of every pass from its right place.
fn right(data: &str, filter: &str, truth_isolation: bool, worse: Worse, details: bool) {
    let (mut n, mut held, mut good) = (0, 0, 0);
    for (name, dir) in scenes(data, filter) {
        for p in load(&dir, truth_isolation) {
            let p = p.made_worse(worse);
            let r = fit_from(&p.source, std::slice::from_ref(&p.target), &p.truth, None, &HandFitConfig::moved()).expect("enough points");
            let end = r.fitted.map(|c| p.error(&c.alignment.transform));
            let ok = end.is_some_and(|e| e.0 <= 1.0 && e.1 <= 1.5);
            (n, held, good) = (n + 1, held + usize::from(ok), good + usize::from(ok && shown_good(&r)));
            println!("{name:30} {:>4} move   -> {} {}{}", p.id, end.map_or("kept".into(), |e| format!("{:.2} deg {:.2} mm", e.0, e.1)), outcome(&r), if ok { "" } else { " missed" });
            if details {
                detail(&p, &r);
            }
        }
    }
    println!("\n{held} of {n} hold at the right place, {good} of them read Good");
}

/// The five scenes of `nudge` and `range`: the first of the list whose fit from the exact truth
/// holds within 0.5 degrees / 1 mm.
fn nudge_pairs(data: &str) -> Vec<(String, Pair)> {
    let mut out = Vec::new();
    for (scene, id) in NUDGE_SCENES {
        if out.len() == 5 {
            break;
        }
        let Some(p) = load(&Path::new(data).join(scene), false).into_iter().find(|p| p.id == id) else {
            println!("{scene} pass {id}: not there");
            continue;
        };
        let (_, own, _) = drift(&p);
        let ok = own.0 <= 0.5 && own.1 <= 1.0;
        println!("{scene} pass {id}: from the exact truth {:.3} deg {:.3} mm: {}", own.0, own.1, if ok { "used" } else { "skipped" });
        if ok {
            out.push((format!("{scene} {id}"), p));
        }
    }
    out
}

fn unit(rng: &mut Rng) -> Vec3 {
    Vec3::new(rng.normal(), rng.normal(), rng.normal()).normalize()
}

/// The true pose turned by `deg` about a random axis through the middle of the pass and moved by
/// `mm` in a random direction.
fn off(p: &Pair, centre: Vec3, rng: &mut Rng, deg: f32, mm: f32) -> Transform {
    let c = p.truth.transform_point3(centre);
    let turn = Quat::from_axis_angle(unit(rng), deg.to_radians());
    compose(&rigid(turn, c - turn * c + unit(rng) * mm), &p.truth)
}

/// (within 0.5 deg / 1 mm after the limits, the same without them, the fit, seconds).
fn trial(p: &Pair, start: &Transform) -> (bool, bool, scancraft_align::HandFit, f32) {
    let t = Instant::now();
    let r = fit_from(&p.source, std::slice::from_ref(&p.target), start, None, &HandFitConfig::moved()).expect("enough points");
    let s = t.elapsed().as_secs_f32();
    let ok = |c: Option<scancraft_align::Candidate>| c.is_some_and(|c| { let e = p.error(&c.alignment.transform); e.0 <= 0.5 && e.1 <= 1.0 });
    (ok(r.fitted), ok(r.unlimited().copied()), r, s)
}

fn nudge(data: &str, seed: u64, trials: usize, show: bool) {
    let pairs = nudge_pairs(data);
    let (mut good, mut n, mut seconds) = (0, 0, 0.0);
    for (k, (name, p)) in pairs.iter().enumerate() {
        let centre = pass_axes(&p.source).expect("axes").centre;
        let mut rng = Rng::new(seed * 1000 + k as u64);
        let mut here = 0;
        for i in 0..trials {
            let (deg, mm) = (10.0 * rng.unit(), 10.0 * rng.unit());
            let start = off(p, centre, &mut rng, deg, mm);
            let (ok, _, r, s) = trial(p, &start);
            seconds += s;
            here += usize::from(ok);
            if !ok {
                let e = r.fitted.map(|c| p.error(&c.alignment.transform));
                println!("    {name} trial {i}: start {deg:.1} deg {mm:.1} mm -> {e:?} {}", outcome(&r));
                if show {
                    list(p, &r);
                }
            }
        }
        println!("{name}: {here} of {trials}");
        good += here;
        n += trials;
    }
    println!("\nseed {seed}: {good} of {n} within 0.5 deg / 1 mm, {:.2} s per fit", seconds / n.max(1) as f32);
}

fn range(data: &str, seed: u64, trials: usize) {
    let pairs = nudge_pairs(data);
    let mut table: BTreeMap<u32, (usize, usize, usize, usize, usize)> = BTreeMap::new();
    for (k, (_, p)) in pairs.iter().enumerate() {
        let centre = pass_axes(&p.source).expect("axes").centre;
        for size in [2u32, 5, 10, 15, 20, 30] {
            let mut rng = Rng::new(seed * 1000 + k as u64 * 100 + u64::from(size));
            for _ in 0..trials {
                let start = off(p, centre, &mut rng, size as f32, size as f32);
                let (ok, raw, r, _) = trial(p, &start);
                let row = table.entry(size).or_default();
                row.0 += 1;
                row.1 += usize::from(raw);
                row.2 += usize::from(ok);
                row.3 += usize::from(!ok && shown_good(&r));
                row.4 += usize::from(ok && !shown_good(&r));
            }
        }
    }
    println!("\n{:>12} {:>7} {:>10} {:>14} {:>16} {:>16}", "deg and mm", "trials", "raw fit", "after limits", "wrong but Good", "right, not Good");
    for (size, (n, raw, ok, bad, unsure)) in table {
        println!("{size:>12} {n:>7} {:>8.0} % {:>12.0} % {bad:>16} {unsure:>16}", 100.0 * raw as f32 / n as f32, 100.0 * ok as f32 / n as f32);
    }
}
