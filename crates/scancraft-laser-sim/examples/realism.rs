//! Compares drawn pairs of the recording's flat patches with the recording (R1 to R8).
//!
//! `cargo run --release -p scancraft-laser-sim --example realism -- <cross pass> tune (sheet blur brightness n0 n1 speckle along across)...`
//!   section 0 only, and only the numbers that may be tuned on (R1, R2, R4)
//! `... realism -- <cross pass> judge`: section 1 with the frozen numbers, against the limits
//! `... realism -- <single pass> judge <brightness>`: Single Line, only the brightness set again
//! `... realism -- <pass> explain <brightness> [sheet blur n0 n1 speckle [cover reflectance halo]]`: what
//!   other numbers would do, with line profiles; an experiment, not a judgement
//! `... realism -- <single pass> light <brightness>`: peak and line width alone, to set that
//!   brightness (the paper is clipped there: the width tells how bright it is)
//!
//! `--sets 20 --seeds 8` (the defaults): so many independent sets of so many speckle seeds. A
//! value is judged by its mean over the sets, give or take two standard errors; the spread says
//! how much one set can be trusted. `--seeds 1` shows the spread of single speckle patterns, and
//! the still paper of the recording is a single one.
//! `--factory-sheets`: the cross sheets as fitted to the factory model, not moved to where the
//! recorded light is (how the first judgements were made).

use rayon::prelude::*;
use scancraft_laser::Pattern;
use scancraft_laser_sim::measure::{percentile, Measure, Noise, Patch, Plane, Summary, View, CLASS_NAMES};
use scancraft_laser_sim::pass::Pass;
use scancraft_laser_sim::patches;
use scancraft_laser_sim::realism::{line_rows, profile, simulate, Drawn, Limit, Ruling, Simulated, Verdict, PAPER_FILL};
use scancraft_laser_sim::render::{Optics, FROZEN};
use scancraft_laser_sim::run::Scanner;
use scancraft_laser_sim::scene::Look;
use scancraft_laser_sim::sheets::Shot;
use scancraft_laser_sim::trace::depth_source;

/// Measures the patches of one direction on the recording; also the rows its lines cover.
fn recorded(pass: &Pass, patches: &[Patch], family: i8) -> (Measure, Noise, Vec<Option<(f64, f64)>>, Vec<View>) {
    let mut frames = Vec::new();
    pass.frames(|f| {
        frames.push(f);
        true
    })
    .expect("the recording decodes");
    // The lit frames, 40 pairs spread over the pass.
    let frames = &frames[60..];
    let step = if pass.pattern == Pattern::Cross { 2 } else { 1 };
    let picks: Vec<usize> = (0..frames.len() - step).step_by(frames.len() / 40 + 1).collect();
    let views: Vec<(View, View)> = picks
        .par_iter()
        .filter_map(|&i| {
            let view = |i: usize| View::new(&mut depth_source(pass.pattern, &pass.model), &frames[i]);
            let (a, b) = (view(i)?, view(i + step)?);
            if family != 0 && a.trace.family() != family {
                return None;
            }
            Some((a, b))
        })
        .collect();
    let (m, n) = views
        .par_iter()
        .map(|(a, b)| {
            let (mut m, mut n) = (Measure::default(), Noise::default());
            for p in patches {
                m.add(b, Some(a), p);
                n.add(a, b, p);
            }
            (m, n)
        })
        .reduce(Default::default, |mut a, b| {
            a.0.merge(&b.0);
            a.1.merge(&b.1);
            a
        });
    let views: Vec<View> = views.into_iter().map(|v| v.0).collect();
    (m, n, patches.iter().map(|p| line_rows(&views, p)).collect(), views)
}

/// The patches with lines on them, all of one reflectance.
fn drawn(patches: &[Patch], rows: &[Option<(f64, f64)>], albedo: f64) -> Vec<Drawn> {
    patches.iter().zip(rows).filter_map(|(p, r)| Some(Drawn { patch: p.clone(), rows: (*r)?, look: Look::matt(albedo) })).collect()
}

fn tuned(name: &str, m: &Measure, n: &Noise) {
    for (k, c) in [(2, "120-234"), (3, "saturated")] {
        let s: Summary = m.class[k].summary();
        println!("{name:<10} {c:<10} {:6} samples, peak {:4.0} | R1 {:.2} ({:.2} / {:.2}) | R4 contrast {:.3} along {:.2} across {:.2}", s.samples, s.peak, s.r1_width, s.r1_sides[0], s.r1_sides[1], s.r4_contrast, s.r4_along, s.r4_across);
    }
    let (a, b) = n.fit();
    println!("{name:<10} R2 variance = {a:.2} + {b:.4} x grey, between the lines {:.1}", n.background());
    println!("{name:<10} variance / grey at grey: {}", n.curve().iter().map(|(g, s, c)| format!("{:.0}: {:.4} ({c})", g - 16.0, s * s / (g - 16.0))).collect::<Vec<_>>().join(", "));
}

/// The classes with at least 500 recorded samples against the limits, over every set of seeds.
fn judge(name: &str, rec: &Measure, sim: &Simulated) -> bool {
    let mut all = true;
    let total = sim.total();
    for k in 0..4 {
        let (r, t) = (rec.class[k].summary(), total.class[k].summary());
        if r.samples < 500 {
            continue;
        }
        let sets: Vec<Summary> = sim.sets.iter().map(|m| m.class[k].summary()).collect();
        println!("\n{name}, class {}: {} recorded samples, {} drawn; peak {:.0} / {:.0}", CLASS_NAMES[k], r.samples, t.samples, r.peak, t.peak);
        println!("  {:<22} recorded     drawn, mean (smallest to largest set) ratio  limit       sets within", "");
        let mut row = |what: &str, value: &dyn Fn(&Summary) -> f64, limit: Limit| {
            let a = value(&r);
            let j = Ruling::of(limit, a, &sets.iter().map(value).collect::<Vec<_>>());
            let text = match limit {
                Limit::Share(x) => format!("{:.0} %", 100.0 * x),
                Limit::Factor(x) => format!("factor {x}"),
                Limit::Points(x) => format!("{:.0} points", 100.0 * x),
            };
            // No number on the recording: nothing to compare with.
            let verdict = match j.verdict {
                _ if a.is_nan() => "not measured",
                Verdict::Within => "ok",
                Verdict::Misses => "MISSES",
                Verdict::TooClose => "TOO CLOSE TO CALL",
            };
            all &= j.verdict == Verdict::Within || a.is_nan();
            println!("  {what:<22} {a:8.4}  {:8.4} +-{:.4} ({:.4} to {:.4})  {:6.2}  {text:<10}  {:>3} of {:<3} {verdict}", j.mean, j.reach, j.range.0, j.range.1, j.mean / a, j.within, j.sets);
        };
        row("R1 width, px", &|s| s.r1_width, Limit::Share(0.15));
        for (i, side) in ["left", "right"].iter().enumerate() {
            row(&format!("R3 centre {side}, px"), &|s| s.r3_centre[i], Limit::Factor(1.5));
        }
        row("R5 depth, mm", &|s| s.r5_depth, Limit::Factor(1.5));
        for (i, side) in ["left", "right"].iter().enumerate() {
            row(&format!("R6 repeat {side}, px"), &|s| s.r6_repeat[i], Limit::Factor(1.5));
        }
        row("R7 points", &|s| s.r7_points, Limit::Points(0.10));
        for (i, side) in ["left", "right"].iter().enumerate() {
            row(&format!("R8 yield {side}"), &|s| s.r8_yield[i], Limit::Points(0.10));
        }
        println!("  (R4 contrast {:.3} / {:.3}, along {:.2} / {:.2}, across {:.2} / {:.2})", r.r4_contrast, t.r4_contrast, r.r4_along, t.r4_along, r.r4_across, t.r4_across);
        println!("  accepted pairs off the factory model, px, 10 / 50 / 90 %: recorded {:.2?}, drawn {:.2?}", r.residual, t.residual);
    }
    all
}

/// Normal of the cover: that of the paper next to it (one line cannot fix it), through the
/// cover's own points.
fn cover_plane(pass: &Pass, cover: &Patch) -> Plane {
    let mut plane = patches::known_plane("paper 3").unwrap();
    let mut d = Vec::new();
    let mut depth = depth_source(pass.pattern, &pass.model);
    let mut n = 0;
    pass.frames(|f| {
        n += 1;
        if n > 80 && n % 10 == 0 {
            let t = scancraft_laser_sim::trace::trace(&mut depth, &f).expect("a laser frame");
            d.extend(t.samples.iter().filter(|s| cover.contains_left(s.raw.0 as f64, s.raw.1 as f64)).filter_map(|s| s.point).map(|p| plane.normal.dot(p.as_dvec3())));
        }
        n < 160
    })
    .expect("the recording decodes");
    plane.offset = percentile(&mut d.clone(), 0.5);
    println!("cover: {} points, 5 to 95 % within {:+.2} to {:+.2} mm of the plane", d.len(), percentile(&mut d.clone(), 0.05) - plane.offset, percentile(&mut d, 0.95) - plane.offset);
    plane
}

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut option = |name: &str, default: u64| match args.iter().position(|a| a == name) {
        Some(i) => {
            let v = args[i + 1].parse().expect("a whole number");
            args.drain(i..i + 2);
            v
        }
        None => default,
    };
    let (sets, seeds) = (option("--sets", 20), option("--seeds", 8));
    let factory = args.iter().position(|a| a == "--factory-sheets").map(|i| args.remove(i)).is_some();
    let pass = Pass::open(std::path::Path::new(&args[0])).expect("the pass opens");
    let scanner = if factory { Scanner::with_factory_sheets(&pass) } else { Scanner::of(&pass) };
    let paper: Vec<Patch> = patches::paper().into_iter().map(|mut p| {
        p.plane = patches::known_plane(&p.name);
        p
    }).collect();
    if args[1] != "tune" {
        let single = pass.pattern == Pattern::Single;
        let (shot, family) = if single { (Shot::Single, 0) } else { (Shot::Cross(1), 1) };
        let mut groups = vec![("paper", paper)];
        if single {
            let mut cover = patches::cover().remove(0);
            cover.plane = Some(cover_plane(&pass, &cover));
            groups.push(("cover", vec![cover]));
        }
        let mut optics = FROZEN;
        if let Some(b) = args.get(2) {
            optics.brightness = b.parse().expect("a number");
        }
        // Only to explain a miss: sheet, blur, noise, speckle, reflectance and halo other than the frozen ones.
        let extra: Vec<f64> = args.iter().skip(3).map(|a| a.parse().expect("a number")).collect();
        if let ("explain", [sheet, blur, n0, n1, speckle, ..]) = (args[1].as_str(), extra.as_slice()) {
            optics = Optics { sheet_mm: *sheet, blur_px: *blur, noise: [*n0, *n1], speckle: *speckle, halo: extra.get(6).copied().unwrap_or(0.0), ..optics };
        }
        let mut ok = true;
        // Fill light sent back by the paper; other materials reflect the same share of both lights.
        let mut paper_fill = f64::NAN;
        for (name, group) in groups {
            let (rec, noise, rows, seen) = recorded(&pass, &group, family);
            let ground = noise.background();
            if name == "paper" {
                paper_fill = ground;
            }
            let albedo = if name == "paper" { 1.0 } else { extra.get(5).copied().unwrap_or(ground / paper_fill) };
            let group = drawn(&group, &rows, albedo);
            println!("{name}: lines cover raw rows {}", group.iter().map(|g| format!("{:.0}-{:.0} ({})", g.rows.0, g.rows.1, g.patch.name)).collect::<Vec<_>>().join(", "));
            println!("{name}: {ground:.1} grey between the lines, reflectance {:.2}", ground / paper_fill);
            let sim = simulate(&scanner, &group, shot, &optics, if args[1] == "light" { 1 } else { sets }, seeds, paper_fill);
            if args[1] == "explain" {
                let (a, b) = (noise.fit(), sim.noise.fit());
                println!("noise variance: recorded {:.2} + {:.4} x grey, drawn {:.2} + {:.4} x grey", a.0, a.1, b.0, b.1);
                for g in &group {
                    for clipped in [true, false] {
                        for (what, v) in [("recorded", &seen), ("drawn", &sim.views)] {
                            println!("  {} {}, grey at 0 to 12 px, {what:<8}: {:.0?}", g.patch.name, if clipped { "clipped" } else { "not clipped" }, profile(v, &g.patch, 0, clipped));
                        }
                    }
                }
                judge(name, &rec, &sim);
            } else if args[1] == "light" {
                let light = |m: &Measure| {
                    let s = m.total().summary();
                    format!("median peak {:.0}, R1 {:.2}", s.peak, s.r1_width)
                };
                println!("{name}: recorded {}; drawn {}", light(&rec), light(&sim.total()));
            } else {
                ok &= judge(name, &rec, &sim);
            }
        }
        if args[1] == "judge" {
            println!("\n{}", if ok { "every value within its limit" } else { "some values miss their limits or are too close to call" });
        }
        return;
    }
    let x: Vec<f64> = args[2..].iter().map(|a| a.parse().expect("a number")).collect();
    let (m, n, rows, _) = recorded(&pass, &paper, -1);
    let white = drawn(&paper, &rows, 1.0);
    tuned("recorded", &m, &n);
    for x in x.chunks_exact(8) {
        println!("{x:?}");
        let o = Optics { sheet_mm: x[0], blur_px: x[1], brightness: x[2], noise: [x[3], x[4]], speckle: x[5], grain: [x[6], x[7]], halo: 0.0 };
        let s = simulate(&scanner, &white, Shot::Cross(0), &o, 1, 4, PAPER_FILL);
        tuned("drawn", &s.total(), &s.noise);
    }
}
