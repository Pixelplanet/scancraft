//! What the laser code does with a recorded Cross Lines or Single Line pass, stage by stage, and
//! how its lines look on flat, still, unprinted patches (R1 to R8, see the README).
//!
//! `cargo run --release -p scancraft-laser-sim --example recording_stats -- <pass dir> [--hashes] [--patches]`
//!   `--hashes` also prints a hash of every frame's sorted cloud
//!   `--patches` also prints R1 to R8 of every patch by itself
//!
//! Only numbers are printed: no image content, no serial number.

use glam::DVec3;
use rayon::prelude::*;
use scancraft_laser::Pattern;
use scancraft_laser_sim::measure::{percentile, Measure, Noise, Patch, Plane, View, CLASS_NAMES};
use scancraft_laser_sim::pass::Pass;
use scancraft_laser_sim::patches;
use scancraft_laser_sim::report;
use scancraft_laser_sim::trace::{cloud_hash, depth_source, trace, Fate, Trace, FATES};
use std::collections::BTreeMap;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pass = Pass::open(std::path::Path::new(args.first().expect("usage: recording_stats <pass dir> [--hashes]"))).expect("the pass opens");
    let verbose = args.iter().any(|a| a == "--patches");
    let hashes = args.iter().any(|a| a == "--hashes");
    let mut depth = depth_source(pass.pattern, &pass.model);

    // Stage counts over every frame, on all cores (the code keeps no state between frames here:
    // the factory model pairs the lines).
    let mut all_frames = Vec::new();
    pass.frames(|f| {
        all_frames.push(f);
        true
    })
    .expect("the recording decodes");
    let n = all_frames.len();
    let traces: Vec<Trace> = all_frames.par_iter().map_init(|| depth_source(pass.pattern, &pass.model), |d, f| trace(d, f).expect("a laser frame")).collect();
    let mut frames = Vec::new();
    let mut fates: BTreeMap<(i8, Fate), usize> = BTreeMap::new();
    let mut per_family: BTreeMap<i8, (usize, usize, usize, usize)> = BTreeMap::new();
    let mut residuals: BTreeMap<i8, Vec<f64>> = BTreeMap::new();
    let mut all = 0xcbf2_9ce4_8422_2325u64;
    for (f, t) in all_frames.into_iter().zip(&traces) {
        let h = cloud_hash(&t.cloud);
        all = (all ^ h).wrapping_mul(0x0100_0000_01b3);
        if hashes {
            println!("hash {} {h:016x} {}", f.frame_index, t.cloud.len());
        }
        // Frames before the lasers come on show markers only.
        if t.lines.left.iter().map(|c| c.points.len()).sum::<usize>() > 1000 || (pass.pattern == Pattern::Single && t.cloud.len() > 100) {
            let family = if pass.pattern == Pattern::Single { 0 } else { t.family() };
            let e = per_family.entry(family).or_default();
            e.0 += 1;
            e.1 += t.stats.left_samples;
            e.2 += t.samples.len();
            e.3 += t.cloud.len();
            for s in &t.samples {
                *fates.entry((family, s.fate)).or_default() += 1;
                residuals.entry(family).or_default().extend(s.residual.map(|r| r as f64));
            }
            frames.push(f);
        }
    }
    drop(traces);
    // Time of the code alone, one frame at a time.
    let mut times: Vec<f64> = frames
        .iter()
        .step_by(frames.len() / 40 + 1)
        .map(|f| {
            let started = std::time::Instant::now();
            std::hint::black_box(depth.process(f));
            started.elapsed().as_secs_f64() * 1e3
        })
        .collect();
    println!("{n} frames, {} with laser light; hash of all clouds {all:016x}", frames.len());
    println!("time per frame (extraction, pairing, points): median {:.2} ms", percentile(&mut times, 0.5));
    for (family, (f, centres, chained, points)) in &per_family {
        println!("\n{}: {f} frames, per frame {:.0} left centres, {:.0} in chains (one per row), {:.0} points", report::family_name(*family), *centres as f64 / *f as f64, *chained as f64 / *f as f64, *points as f64 / *f as f64);
        for fate in FATES {
            let k = fates.get(&(*family, fate)).copied().unwrap_or(0);
            println!("  {:<24} {:5.1} %", report::fate_name(fate), 100.0 * k as f64 / *chained as f64);
        }
        if let Some(r) = residuals.get_mut(family).filter(|r| !r.is_empty()) {
            println!("  model residual of accepted pairs: median {:.2} px, 10 to 90 % {:.2} to {:.2}", percentile(r, 0.5), percentile(r, 0.1), percentile(r, 0.9));
        }
    }
    drop(residuals);

    // The flat patches: pairs of frames with the same lines, spread over the pass.
    let step = if pass.pattern == Pattern::Cross { 2 } else { 1 };
    let mut patches = patches::paper();
    let cover = patches::cover();
    if pass.pattern == Pattern::Single {
        patches.extend(cover);
    }
    let picks: Vec<usize> = (0..frames.len().saturating_sub(step)).step_by(frames.len() / 40 + 1).collect();
    let view = |i: usize| View::new(&mut depth_source(pass.pattern, &pass.model), &frames[i]).unwrap();
    let views: Vec<(View, View)> = picks.par_iter().map(|&i| (view(i), view(i + step))).collect();
    println!("\nflat patches: {} frame pairs", views.len());
    for patch in &mut patches {
        let pts: Vec<DVec3> = views
            .iter()
            .flat_map(|(v, _)| v.trace.samples.iter())
            .filter(|s| patch.contains_left(s.raw.0 as f64, s.raw.1 as f64))
            .filter_map(|s| s.point.map(|p| p.as_dvec3()))
            .collect();
        // One line does not fix a plane: a single line pass is checked against a plane given.
        patch.plane = if pass.pattern == Pattern::Cross { Plane::fit(&pts) } else { patches::known_plane(&patch.name).or_else(|| Plane::fit(&pts)) };
        let Some(pl) = patch.plane.filter(|_| !pts.is_empty()) else {
            println!("  {:<10} no points", patch.name);
            continue;
        };
        let mut d: Vec<f64> = pts.iter().map(|p| pl.distance(*p).abs()).collect();
        // Mean distance per 5 mm cell: noise averages out, a bent sheet does not.
        let mut cells: BTreeMap<(i64, i64), (f64, usize)> = BTreeMap::new();
        for p in &pts {
            let e = cells.entry(((p.x / 5.0).floor() as i64, (p.y / 5.0).floor() as i64)).or_default();
            e.0 += pl.distance(*p);
            e.1 += 1;
        }
        let mut c: Vec<f64> = cells.values().filter(|c| c.1 >= 50).map(|c| (c.0 / c.1 as f64).abs()).collect();
        let z = pts.iter().map(|p| p.z).sum::<f64>() / pts.len() as f64;
        println!(
            "  {:<10} {:5} points at {z:.0} mm, tilt {:.0} deg; off the plane: median {:.3}, 95 % {:.3} mm; 5 mm cell means: median {:.3}, largest {:.3} mm; plane {:.5?} {:.4}",
            patch.name,
            pts.len(),
            pl.normal.z.abs().acos().to_degrees(),
            percentile(&mut d, 0.5),
            percentile(&mut d, 0.95),
            percentile(&mut c, 0.5),
            percentile(&mut c, 1.0),
            pl.normal.to_array(),
            pl.offset
        );
    }
    let mut noise = Noise::default();
    for (a, b) in &views {
        for p in &patches {
            noise.add(a, b, p);
        }
    }
    let (a, b) = noise.fit();
    println!("\nR2 noise: variance = {a:.2} + {b:.4} x (grey over black)");
    println!("  {}", noise.curve().iter().map(|(g, s, _)| format!("{g:.0}: {s:.2}")).collect::<Vec<_>>().join(", "));
    let families: Vec<i8> = if pass.pattern == Pattern::Cross { vec![-1, 1] } else { vec![0] };
    let (papers, covers): (Vec<Patch>, Vec<Patch>) = patches.into_iter().partition(|p| p.name.starts_with("paper"));
    for family in families {
        let each: Vec<Vec<Patch>> = if verbose { papers.iter().map(|p| vec![p.clone()]).collect() } else { Vec::new() };
        for group in each.iter().chain([&papers, &covers, &vec![Patch::everything()]]).filter(|g| !g.is_empty()) {
            let m = views
                .par_iter()
                .filter(|(v, _)| family == 0 || v.trace.family() == family)
                .map(|(v, w)| {
                    let mut m = Measure::default();
                    group.iter().for_each(|p| m.add(w, Some(v), p));
                    m
                })
                .reduce(Measure::default, |mut a, b| {
                    a.merge(&b);
                    a
                });
            let name = if group.len() > 1 { "all paper" } else { &group[0].name };
            println!("\n{}, {name}", report::family_name(family));
            report::print_measure(&m, &CLASS_NAMES);
        }
    }
}
