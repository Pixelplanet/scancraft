//! Passes with a gap in them, good and wrong, against the check:
//! `gap_passes [--parts bracket,block,brick] [--seed N] [--frames N] [--pairs yes] [--out FILE]`.
//!
//! A hand-held pass orbits the part slowly (0.7 degrees a frame, as the app's simulator does).
//! Frames in a gap are marked discarded, as a busy computer or a lost moment leaves them; the
//! frames on both sides stand right. Variants: `good`, and the part after the gap `turn 3/6/12`
//! degrees about the upright axis through the part, or `shift 5/15` mm along world X.
//! Gap lengths 4, 8, 16, 32, 48 frames, centred at a third, half and two thirds of the pass.
//!
//! One line per case: kept frames, the decision, frames set aside (known-good ones among them,
//! and known-good poses damaged), moved, not checked (groups left where stored counted
//! separately), wrong share and worst error before and after, and of the variant's wrong frames
//! how many the check found (repaired or set aside). Known-good frames are classified by
//! construction (variant and gap side), never by the score threshold, which calls a 5 mm shift
//! right. Errors are measured under the best rigid fit of the kept poses onto the truth, before
//! and after: no side is the fixed reference, so moving either side of a wrong pass counts as
//! repairing it. GOOD-CHANGED marks a change to a known-good frame of a `good` case (a fault
//! variant may move either side). At the end, per fault variant, how many cases were found, and
//! in how many good cases every known-good frame was preserved. Env `SUMMARY=1` prints each
//! report's summary and groups, `TRACE=1` the check's trace.
//! `--drift yes` runs the drift scenes (below `run_drift`).
//! `--pairs yes` prints, for one good gap case per part, what right pairs look like at each view
//! difference (turn between the views): fit quality and share seen through, across the gap and
//! within one side, binned by turn.

#[allow(dead_code)]
#[path = "../../scancraft-pipeline/examples/track_bench/noise.rs"]
mod noise;
#[path = "support/parts.rs"]
mod parts;

use glam::DVec3;
use parts::{motion, orbit, put, store, Camera};
use scancraft_refine::frame::Frame;
use scancraft_refine::math::Pose;
use scancraft_refine::pair::{look, PairSettings};
use scancraft_refine::{refine_pass_traced, Decision, Settings, Trace, Verdict};
use scancraft_slam::KeyframeData;
use scancraft_synth::sdf::Shape;
use std::collections::HashMap;
use std::sync::atomic::AtomicBool;

const CENTRE: DVec3 = DVec3::new(0.0, 0.0, 28.0);
/// Turn between two neighbouring frames, degrees (the app's simulator: 0.012 rad a frame).
const STEP: f64 = 0.7;
/// Frames of a pass.
const FRAMES: usize = 105;
/// Gap lengths, frames.
const GAPS: [usize; 5] = [4, 8, 16, 32, 48];
/// Where the gap is centred, as a share of the pass.
const PLACES: [f64; 3] = [1.0 / 3.0, 0.5, 2.0 / 3.0];
/// The variants: right, or the part after the gap wrong this way.
const VARIANTS: [&str; 6] = ["good", "turn 3", "turn 6", "turn 12", "shift 5", "shift 15"];

fn shape(part: &str) -> Shape {
    match part {
        "brick" => parts::brick(),
        "block" => parts::block_with_boss(),
        _ => parts::bracket(),
    }
}

/// Frame `i` of the pass: a slow orbit round the part, with a little sway.
fn ring(i: usize) -> Pose {
    orbit(
        CENTRE,
        300.0,
        STEP * i as f64,
        32.0 + 8.0 * (i as f64 * 0.05).sin(),
    )
}

/// The gap as a range of frame indices: `len` frames centred at `place` of `n`, never longer
/// than the pass (a small `--frames` shortens it rather than panicking).
fn gap_of(n: usize, len: usize, place: f64) -> std::ops::Range<usize> {
    let len = len.min(n);
    let centre = (n as f64 * place).round() as isize;
    let start = (centre - len as isize / 2).clamp(0, n as isize - len as isize) as usize;
    start..start + len
}

/// What the part after the gap is stored as, per variant. `None`: right.
fn fault(variant: &str, gap_end: usize, i: usize) -> Option<Pose> {
    if i < gap_end {
        return None;
    }
    if let Some(deg) = variant.strip_prefix("turn ") {
        let deg: f64 = deg.parse().expect("degrees");
        Some(motion(CENTRE, deg, DVec3::ZERO))
    } else if let Some(mm) = variant.strip_prefix("shift ") {
        let mm: f64 = mm.parse().expect("mm");
        Some(motion(CENTRE, 0.0, DVec3::X * mm))
    } else {
        None
    }
}

/// Each frame's error against the truth under the best rigid fit of the `fit_over` frames' poses
/// onto the truth: no side is the fixed reference. (degrees, mm at four marks), for every frame.
fn best_fit_errors(
    frames: &[KeyframeData],
    truth: &[Pose],
    fit_over: &[usize],
) -> Vec<(f64, f64)> {
    let marks = marks();
    let mut pairs = Vec::new();
    for &i in fit_over {
        let got = frames[i].pose;
        let want = truth[i].to_transform();
        for m in marks {
            pairs.push((got.transform_point3(m), want.transform_point3(m)));
        }
    }
    let fit = scancraft_align::fit_pairs(&pairs)
        .expect("enough pairs to fit")
        .transform;
    (0..frames.len())
        .map(|i| {
            let got = scancraft_align::compose(&fit, &frames[i].pose);
            let want = truth[i].to_transform();
            let deg =
                scancraft_align::rotation_angle(got.rotation, want.rotation).to_degrees() as f64;
            let mm = marks
                .iter()
                .map(|m| got.transform_point3(*m).distance(want.transform_point3(*m)) as f64)
                .fold(0.0f64, f64::max);
            (deg, mm)
        })
        .collect()
}

/// Whether a frame stands right: within 1 degree and 5 mm (the score's own limits).
fn is_right(e: (f64, f64)) -> bool {
    e.0 <= 1.0 && e.1 <= 5.0
}

/// A wrong frame counts as repaired only when the check moved it towards the truth, not when a
/// wide scoring threshold happens to call its old fault right (notably a 5 mm shift). A small
/// residual in the other measure is allowed: repairing a shift can leave a fraction of a degree.
fn repaired(before: (f64, f64), after: (f64, f64), discarded: bool) -> bool {
    let deg_ok = after.0 <= 0.5 || after.0 < before.0 * 0.5;
    let mm_ok = after.1 <= 0.5 || after.1 < before.1 * 0.5;
    let improved = after.0 < before.0 * 0.5 || after.1 < before.1 * 0.5;
    !discarded && deg_ok && mm_ok && improved
}

fn main() {
    let (mut parts_arg, mut seed, mut frames_n, mut pairs, mut out, mut only, mut drift) = (
        "bracket,block,brick".to_string(),
        1u64,
        FRAMES,
        false,
        None,
        String::new(),
        false,
    );
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let v = it.next().unwrap_or_else(|| panic!("{a} needs a value"));
        match a.as_str() {
            "--parts" => parts_arg = v,
            "--seed" => seed = v.parse().expect("a number"),
            "--frames" => frames_n = v.parse().expect("a number"),
            "--pairs" => pairs = v == "yes",
            "--out" => out = Some(v),
            "--only" => only = v,
            "--drift" => drift = v == "yes",
            _ => panic!("unknown option {a}"),
        }
    }
    if drift {
        run_drift(&parts_arg, seed);
        return;
    }
    let mut results = Vec::new();
    let mut found: HashMap<String, (usize, usize)> = HashMap::new();
    // Good cases run, and those where every known-good frame was preserved.
    let mut good_cases = (0usize, 0usize);
    for part in parts_arg.split(',') {
        let shape = shape(part);
        let scene = move |q: DVec3| shape.sdf(q);
        // The pictures are shared by every case of the part.
        let mut pictures: HashMap<usize, KeyframeData> = HashMap::new();
        let mut picture = |pictures: &mut HashMap<usize, KeyframeData>, k: usize| {
            pictures
                .entry(k)
                .or_insert_with(|| {
                    let mut d = parts::depth(&scene, &ring(k), Camera::FULL);
                    noise::noisy_depth(&mut d, noise::seed_for(seed, part), k as u64);
                    store(k as u64, &d, &ring(k), 4)
                })
                .clone()
        };
        if pairs {
            print_pairs(part, &mut pictures, &mut picture, frames_n);
            continue;
        }
        for len in GAPS {
            for place in PLACES {
                let gap = gap_of(frames_n, len, place);
                // A small `--frames` with a long gap at the first place can start the gap at frame
                // 0, leaving no frame before it: the case cannot be scored against a before side.
                if gap.start == 0 {
                    continue;
                }
                for variant in VARIANTS {
                    let label = format!("{part} gap {} at {place:.2} {variant}", gap.len());
                    if !only.is_empty() && !label.contains(&only) {
                        continue;
                    }
                    let truth: Vec<Pose> = (0..frames_n).map(ring).collect();
                    let frames: Vec<KeyframeData> = (0..frames_n)
                        .map(|i| {
                            let mut f = picture(&mut pictures, i);
                            f.id = i as u64;
                            f.discarded = gap.contains(&i);
                            if let Some(wrong) = fault(variant, gap.end, i) {
                                put(&mut f, &wrong.then(&truth[i]));
                            }
                            f
                        })
                        .collect();
                    let kept_idx: Vec<usize> =
                        (0..frames_n).filter(|&i| !frames[i].discarded).collect();
                    let kept = kept_idx.len();
                    // Wrong by construction, fixed before the check runs: in a fault variant every
                    // kept frame from the gap's end on carries the injected fault, including a
                    // 5 mm shift that the wide score threshold calls right. A fault variant whose
                    // gap runs to the last frame injects nothing, so there is nothing to find.
                    let wrong_frames: Vec<usize> = if variant == "good" {
                        Vec::new()
                    } else {
                        (gap.end..frames_n)
                            .filter(|&i| !frames[i].discarded)
                            .collect()
                    };
                    if variant != "good" && wrong_frames.is_empty() {
                        continue;
                    }
                    // Known-good frames by construction, excluding every injected wrong frame: all
                    // kept frames of a good pass, and in a fault variant only the kept frames
                    // before the gap. Classified by variant and gap side, never by the score
                    // threshold.
                    let good_frames: Vec<usize> = if variant == "good" {
                        kept_idx.clone()
                    } else {
                        kept_idx.iter().copied().filter(|&i| i < gap.end).collect()
                    };
                    // No fixed reference: the errors are measured under the best rigid fit of the
                    // kept poses onto the truth, before and after the check.
                    let eb = best_fit_errors(&frames, &truth, &kept_idx);
                    let start = std::time::Instant::now();
                    let mut trace = Trace::default();
                    trace.live = std::env::var_os("TRACE").is_some();
                    let report = refine_pass_traced(
                        &parts::stored(&frames),
                        &Settings::default(),
                        &AtomicBool::new(false),
                        &mut trace,
                    )
                    .expect("not cancelled");
                    let seconds = start.elapsed().as_secs_f64();
                    let after = report.apply(&frames);
                    let kept_after: Vec<usize> = kept_idx
                        .iter()
                        .copied()
                        .filter(|&i| !report.set_aside[i])
                        .collect();
                    let ea = best_fit_errors(&after, &truth, &kept_after);
                    let wrong_share = |e: &Vec<(f64, f64)>| {
                        kept_idx.iter().filter(|&&i| !is_right(e[i])).count() as f64
                            / kept_idx.len().max(1) as f64
                    };
                    let worst = |e: &Vec<(f64, f64)>| {
                        kept_idx
                            .iter()
                            .fold((0.0f64, 0.0f64), |m, &i| (m.0.max(e[i].0), m.1.max(e[i].1)))
                    };
                    let (wb, wa) = (worst(&eb), worst(&ea));
                    let aside = report.set_aside.iter().filter(|s| **s).count();
                    // Known-good frames set aside: the fault this example hunts.
                    let right_aside = good_frames.iter().filter(|&&i| report.set_aside[i]).count();
                    // Known-good frames whose pose the check damaged: a worse error after than
                    // before (only a changed pose can grow the error). Set-aside ones are counted
                    // in right_aside, not here.
                    let right_damaged = good_frames
                        .iter()
                        .filter(|&&i| {
                            !report.set_aside[i] && (ea[i].0 > eb[i].0 || ea[i].1 > eb[i].1)
                        })
                        .count();
                    // Any good-pass change, in every variant: a known-good frame set aside, or any
                    // known-good frame's pose changed at all. report.poses holds every frame's new
                    // pose (moved_frames counts main-part frames only), and a pose differs from
                    // the stored one only when report.moved is set.
                    let good_changed = right_aside > 0
                        || (report.moved
                            && good_frames
                                .iter()
                                .any(|&i| report.poses[i] != frames[i].pose));
                    let found_frames = wrong_frames
                        .iter()
                        .filter(|&&i| {
                            report.set_aside[i] || repaired(eb[i], ea[i], after[i].discarded)
                        })
                        .count();
                    let repaired_frames = wrong_frames
                        .iter()
                        .filter(|&&i| repaired(eb[i], ea[i], after[i].discarded))
                        .count();
                    let aside_wrong = wrong_frames
                        .iter()
                        .filter(|&&i| report.set_aside[i])
                        .count();
                    let is_open = |i: usize| {
                        report.groups.iter().any(|g| {
                            g.frames.contains(&i)
                                && matches!(g.verdict, Verdict::NotChecked(_))
                                && !g.stayed_where_stored()
                        })
                    };
                    // Mutually exclusive outcomes, in this order: set aside, repaired or moved,
                    // not checked, then kept. A repaired frame can belong to a NotChecked group.
                    let wrong_open = wrong_frames
                        .iter()
                        .filter(|&&i| {
                            !report.set_aside[i]
                                && !repaired(eb[i], ea[i], after[i].discarded)
                                && is_open(i)
                        })
                        .count();
                    let wrong_kept =
                        wrong_frames.len() - aside_wrong - repaired_frames - wrong_open;
                    let good_moved = good_frames
                        .iter()
                        .filter(|&&i| !report.set_aside[i] && report.poses[i] != frames[i].pose)
                        .count();
                    let good_open = good_frames
                        .iter()
                        .filter(|&&i| {
                            !report.set_aside[i] && report.poses[i] == frames[i].pose && is_open(i)
                        })
                        .count();
                    let good_kept = good_frames.len() - right_aside - good_moved - good_open;
                    // Frames the check could not check, excluding groups it proved best left where
                    // they were stored; those are counted separately.
                    let (mut open, mut stayed) = (0usize, 0usize);
                    for g in &report.groups {
                        if matches!(g.verdict, Verdict::NotChecked(_)) {
                            if g.stayed_where_stored() {
                                stayed += g.frames.len();
                            } else {
                                open += g.frames.len();
                            }
                        }
                    }
                    let decision = match &report.decision {
                        Decision::Unchanged(why) => {
                            format!("UNCHANGED: {}", why.split([':', '.']).next().unwrap_or(""))
                        }
                        Decision::Changed if report.moved => "changed+moved".into(),
                        Decision::Changed => "changed aside-only".into(),
                    };
                    let is_found =
                        !wrong_frames.is_empty() && found_frames * 2 >= wrong_frames.len();
                    if variant == "good" {
                        // A good pass injects no wrong frames, so it is never "found": count in how
                        // many good cases every known-good frame was preserved instead.
                        good_cases.1 += 1;
                        if !good_changed {
                            good_cases.0 += 1;
                        }
                    } else {
                        let e = found.entry(variant.to_string()).or_insert((0, 0));
                        e.1 += 1;
                        if is_found {
                            e.0 += 1;
                        }
                    }
                    let label = format!(
                        "{part} gap {:2} at {place:.2} {variant:<8} seed {seed}",
                        gap.len()
                    );
                    println!(
                        "{label:<44} n {kept:3} {seconds:5.1}s wrong {:5.1}>{:5.1} worst {:6.2}/{:5.1}>{:6.2}/{:5.1} aside {aside:3} (right {right_aside}, damaged {right_damaged}) moved {:3} open {open:3} stayed {stayed:3} found {}/{} (repaired {repaired_frames}, aside {aside_wrong}, kept {}) {}{}",
                        wrong_share(&eb) * 100.0,
                        wrong_share(&ea) * 100.0,
                        wb.0,
                        wb.1,
                        wa.0,
                        wa.1,
                        report.moved_frames,
                        found_frames,
                        wrong_frames.len(),
                        wrong_frames.len() - found_frames,
                        if variant == "good" {
                            ""
                        } else if is_found {
                            "FOUND"
                        } else {
                            "missed"
                        },
                        if good_changed && variant == "good" {
                            " GOOD-CHANGED"
                        } else {
                            ""
                        },
                    );
                    if std::env::var_os("SUMMARY").is_some() {
                        println!("    summary: {}", report.summary());
                        for g in &report.groups {
                            println!(
                                "    group {:3} frames {}..{} {:?}",
                                g.frames.len(),
                                g.frames[0],
                                g.frames[g.frames.len() - 1],
                                g.verdict
                            );
                        }
                    }
                    results.push(serde_json::json!({
                        "part": part, "gap": gap.len(), "place": place, "variant": variant,
                        "kept": kept, "seconds": seconds,
                        "wrong": [wrong_share(&eb), wrong_share(&ea)],
                        "worst_deg": [wb.0, wa.0],
                        "worst_mm": [wb.1, wa.1],
                        "set_aside": aside, "right_aside": right_aside,
                        "right_damaged": right_damaged,
                        "moved": report.moved_frames, "not_checked": open, "stayed": stayed,
                        "good_changed": good_changed,
                        "wrong_frames": wrong_frames.len(),
                        "found_frames": found_frames,
                        "repaired_frames": repaired_frames,
                        "aside_wrong": aside_wrong,
                        "wrong_not_checked": wrong_open,
                        "kept_wrong": wrong_kept,
                        "good_frames": good_frames.len(),
                        "good_moved": good_moved,
                        "good_not_checked": good_open,
                        "good_kept": good_kept,
                        "decision": decision,
                    }));
                }
            }
        }
    }
    println!("\nfound (at least half the wrong frames repaired or set aside) / cases:");
    for variant in VARIANTS {
        if variant == "good" {
            continue;
        }
        if let Some((f, n)) = found.get(variant) {
            println!("  {variant:<8} {f} / {n}");
        }
    }
    // A good pass is never "found" (nothing wrong was injected); report its preservation instead.
    if good_cases.1 > 0 {
        println!(
            "  {:<8} preserved {} / {} (no known-good frame set aside or moved)",
            "good", good_cases.0, good_cases.1
        );
    }
    if let Some(out) = out {
        std::fs::write(
            &out,
            serde_json::to_string_pretty(&results).expect("plain JSON"),
        )
        .expect("cannot write the results");
    }
}

/// What right pairs look like at each view difference, for one good gap case: across the gap and
/// within one side, binned by the turn between the views.
fn print_pairs(
    part: &str,
    pictures: &mut HashMap<usize, KeyframeData>,
    picture: &mut dyn FnMut(&mut HashMap<usize, KeyframeData>, usize) -> KeyframeData,
    n: usize,
) {
    let len = std::env::var("PAIR_GAP")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(16);
    let place = std::env::var("PAIR_PLACE")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0.5);
    let gap = gap_of(n, len, place);
    let truth: Vec<Pose> = (0..n).map(ring).collect();
    let frames: Vec<KeyframeData> = (0..n)
        .map(|i| {
            let mut f = picture(pictures, i);
            f.id = i as u64;
            f.discarded = gap.contains(&i);
            f
        })
        .collect();
    let built: Vec<Frame> = frames.iter().map(Frame::new).collect();
    let s = PairSettings::default();
    let rel = |a: usize, b: usize| truth[b].inverse().then(&truth[a]);
    // Per turn bin: (across-gap qualities, across-gap conflicts, within-side qualities, within conflicts).
    let mut bins: HashMap<i32, (Vec<f64>, Vec<f64>, Vec<f64>, Vec<f64>)> = HashMap::new();
    let kept: Vec<usize> = (0..n).filter(|&i| !frames[i].discarded).collect();
    for (x, &a) in kept.iter().enumerate() {
        for &b in &kept[x + 1..] {
            let r = rel(a, b);
            let deg = r.angle_deg();
            if deg > 50.0 {
                continue;
            }
            let (l, q) = look(&built[a], &built[b], &r, &s);
            let across = (a < gap.start) != (b < gap.start);
            let e = bins.entry((deg / 5.0).floor() as i32).or_default();
            if across {
                e.0.push(q);
                e.1.push(l.conflict());
            } else {
                e.2.push(q);
                e.3.push(l.conflict());
            }
        }
    }
    let med = |v: &Vec<f64>| {
        if v.is_empty() {
            return f64::NAN;
        }
        let mut s = v.clone();
        s.sort_by(f64::total_cmp);
        s[s.len() / 2]
    };
    let p80 = |v: &Vec<f64>| {
        if v.is_empty() {
            return f64::NAN;
        }
        let mut s = v.clone();
        s.sort_by(f64::total_cmp);
        s[s.len() * 4 / 5]
    };
    let p20 = |v: &Vec<f64>| {
        if v.is_empty() {
            return f64::NAN;
        }
        let mut s = v.clone();
        s.sort_by(f64::total_cmp);
        s[s.len() / 5]
    };
    println!("{part} gap {len} at {place:.2}, good pass: right pairs by turn between the views");
    println!("  turn  across-gap                          within-one-side");
    println!("  deg   n   qual med/p20   thru med/p80     n   qual med/p20   thru med/p80");
    let mut keys: Vec<i32> = bins.keys().copied().collect();
    keys.sort_unstable();
    for k in keys {
        let (aq, at, wq, wt) = &bins[&k];
        println!(
            "  {:3}-{:<3} {:3}   {:.3}/{:.3}      {:.4}/{:.4}     {:3}   {:.3}/{:.3}      {:.4}/{:.4}",
            k * 5,
            k * 5 + 5,
            aq.len(),
            med(aq),
            p20(aq),
            med(at),
            p80(at),
            wq.len(),
            med(wq),
            p20(wq),
            med(wt),
            p80(wt),
        );
    }
}

/// A small deterministic RNG (xorshift64) for the random gap places of the drift scenes.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n.max(1)
    }
}

/// The marks a pose is scored on (the part is about 300 mm across).
fn marks() -> [glam::Vec3; 4] {
    [
        glam::Vec3::ZERO,
        glam::Vec3::X * 300.0,
        glam::Vec3::Y * 300.0,
        glam::Vec3::Z * 300.0,
    ]
}

/// Passes that drift and have many small gaps, as real hand-held and turntable passes do:
/// 300 to 1000 frames, the stored poses drifting smoothly by 5 to 15 degrees over the pass, 5 to
/// 15 gaps of 3 to 12 frames (the usual step is one frame) at random places, and one pass with a
/// jump of 10 degrees in the middle. The truth is the smooth orbit; the check must repair the
/// drift with its links across the gaps and set nothing aside.
///
/// One line per scene: kept frames, seconds, frames set aside, the share of kept frames right and
/// wrong after the check (best rigid fit onto the truth, 1 degree and 5 mm), the worst error
/// before and after, moved and not checked. Env `SUMMARY=1` prints each report's summary.
fn run_drift(parts_arg: &str, seed: u64) {
    // (frames, drift degrees over the pass, gaps, extra jump degrees from the middle on)
    let family: [(usize, f64, usize, f64); 9] = [
        (300, 5.0, 5, 0.0),
        (300, 15.0, 5, 0.0),
        (300, 15.0, 15, 0.0),
        (600, 10.0, 10, 0.0),
        (1000, 5.0, 15, 0.0),
        (1000, 15.0, 5, 0.0),
        (1000, 15.0, 15, 0.0),
        (600, 10.0, 10, 10.0),
        (600, 0.0, 10, 10.0),
    ];
    for part in parts_arg.split(',') {
        let shape = shape(part);
        let scene = move |q: DVec3| shape.sdf(q);
        let mut pictures: HashMap<usize, KeyframeData> = HashMap::new();
        let picture = |pictures: &mut HashMap<usize, KeyframeData>, k: usize| {
            pictures
                .entry(k)
                .or_insert_with(|| {
                    let mut d = parts::depth(&scene, &ring(k), Camera::FULL);
                    noise::noisy_depth(&mut d, noise::seed_for(seed, part), k as u64);
                    store(k as u64, &d, &ring(k), 4)
                })
                .clone()
        };
        for (n, drift_deg, gaps, jump_deg) in family {
            let label = format!(
                "{part} n {n} drift {drift_deg} gaps {gaps} jump {jump_deg}"
            );
            let truth: Vec<Pose> = (0..n).map(ring).collect();
            // G gaps of 3 to 12 frames, one in each of g+1 equal segments, at a random place.
            let mut rng = Rng(seed ^ (n as u64) << 32 ^ (drift_deg as u64) << 16 ^ gaps as u64);
            let mut discarded = vec![false; n];
            for g in 0..gaps {
                let seg = n / (gaps + 1);
                let lo = g * seg + 1;
                let hi = ((g + 1) * seg).min(n.saturating_sub(13)).max(lo + 12);
                let len = 3 + rng.below(10) as usize;
                let start = lo + rng.below((hi - lo).max(1) as u64) as usize;
                for i in start..(start + len).min(n) {
                    discarded[i] = true;
                }
            }
            let frames: Vec<KeyframeData> = (0..n)
                .map(|i| {
                    let mut f = picture(&mut pictures, i);
                    f.id = i as u64;
                    f.discarded = discarded[i];
                    let angle = drift_deg * i as f64 / (n - 1) as f64
                        + if jump_deg > 0.0 && i >= n / 2 { jump_deg } else { 0.0 };
                    if angle != 0.0 {
                        put(&mut f, &motion(CENTRE, angle, DVec3::ZERO).then(&truth[i]));
                    }
                    f
                })
                .collect();
            let kept_idx: Vec<usize> = (0..n).filter(|&i| !frames[i].discarded).collect();
            let before = best_fit_errors(&frames, &truth, &kept_idx);
            let wrong_before = kept_idx.iter().filter(|&&i| !is_right(before[i])).count();
            let worst_before = kept_idx.iter().fold((0.0f64, 0.0f64), |w, &i| {
                (w.0.max(before[i].0), w.1.max(before[i].1))
            });
            let stored = parts::stored(&frames);
            let started = std::time::Instant::now();
            let report = refine_pass_traced(&stored, &Settings::default(), &AtomicBool::new(false), &mut Trace::default())
                .expect("not cancelled");
            let seconds = started.elapsed().as_secs_f64();
            let after_frames = report.apply(&frames);
            let aside = report.set_aside.iter().filter(|a| **a).count();
            let kept_after: Vec<usize> = kept_idx
                .iter()
                .copied()
                .filter(|&i| !report.set_aside[i])
                .collect();
            let after = best_fit_errors(&after_frames, &truth, &kept_after);
            let wrong_after = kept_after.iter().filter(|&&i| !is_right(after[i])).count();
            let worst_after = kept_after.iter().fold((0.0f64, 0.0f64), |w, &i| {
                (w.0.max(after[i].0), w.1.max(after[i].1))
            });
            let open = report
                .groups
                .iter()
                .filter(|g| matches!(g.verdict, Verdict::NotChecked(_)))
                .map(|g| g.frames.len())
                .sum::<usize>();
            println!(
                "{label:<42} n {:4} {:5.1} s aside {:3} wrong {:5.1} > {:5.1} % worst {:5.2}/{:5.1} > {:5.2}/{:5.1} moved {:3} open {:3}  {}",
                kept_idx.len(),
                seconds,
                aside,
                100.0 * wrong_before as f64 / kept_idx.len().max(1) as f64,
                100.0 * wrong_after as f64 / kept_after.len().max(1) as f64,
                worst_before.0,
                worst_before.1,
                worst_after.0,
                worst_after.1,
                report.moved_frames,
                open,
                match &report.decision {
                    Decision::Unchanged(why) => format!("unchanged: {why}"),
                    Decision::Changed => "changed".to_string(),
                },
            );
            if std::env::var_os("SUMMARY").is_some() {
                println!("    summary: {}", report.summary());
                for g in &report.groups {
                    println!(
                        "    group {:4} frames {}..{} {:?}",
                        g.frames.len(),
                        g.frames[0],
                        g.frames[g.frames.len() - 1],
                        g.verdict
                    );
                }
            }
        }
    }
}
