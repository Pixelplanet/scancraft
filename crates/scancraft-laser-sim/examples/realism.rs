//! Compares drawn pairs of the recording's flat patches with the recording (R1 to R8).
//!
//! `cargo run --release -p scancraft-laser-sim --example realism -- <cross pass> tune (sheet blur brightness n0 n1 speckle along across)...`
//!   section 0 only, and only the numbers that may be tuned on (R1, R2, R4)

use rayon::prelude::*;
use scancraft_laser_sim::measure::{Measure, Noise, Patch, Summary, View};
use scancraft_laser_sim::pass::Pass;
use scancraft_laser_sim::patches;
use scancraft_laser_sim::realism::simulate;
use scancraft_laser_sim::render::Optics;
use scancraft_laser_sim::run::Scanner;
use scancraft_laser_sim::scene::Look;
use scancraft_laser_sim::sheets::Shot;
use scancraft_laser_sim::trace::depth_source;

/// Measures the patches of one direction on the recording.
fn recorded(pass: &Pass, patches: &[Patch], family: i8) -> (Measure, Noise) {
    let mut frames = Vec::new();
    pass.frames(|f| {
        frames.push(f);
        true
    })
    .expect("the recording decodes");
    // The lit frames, 40 pairs spread over the pass.
    let frames = &frames[60..];
    let step = 2;
    let picks: Vec<usize> = (0..frames.len() - step).step_by(frames.len() / 40 + 1).collect();
    picks
        .par_iter()
        .filter_map(|&i| {
            let view = |i: usize| View::new(&mut depth_source(pass.pattern, &pass.model), &frames[i]);
            let (a, b) = (view(i)?, view(i + step)?);
            if a.trace.family() != family {
                return None;
            }
            let (mut m, mut n) = (Measure::default(), Noise::default());
            for p in patches {
                m.add(&b, Some(&a), p);
                n.add(&a, &b, p);
            }
            Some((m, n))
        })
        .reduce(Default::default, |mut a, b| {
            a.0.merge(&b.0);
            a.1.merge(&b.1);
            a
        })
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

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pass = Pass::open(std::path::Path::new(&args[0])).expect("the pass opens");
    let scanner = Scanner::of(&pass);
    let paper: Vec<Patch> = patches::paper().into_iter().map(|mut p| {
        p.plane = patches::known_plane(&p.name);
        p
    }).collect();
    let white: Vec<(Patch, Look)> = paper.iter().map(|p| (p.clone(), Look::matt(1.0))).collect();
    let x: Vec<f64> = args[2..].iter().map(|a| a.parse().expect("a number")).collect();
    let (m, n) = recorded(&pass, &paper, -1);
    tuned("recorded", &m, &n);
    for x in x.chunks_exact(8) {
        println!("{x:?}");
        let o = Optics { sheet_mm: x[0], blur_px: x[1], brightness: x[2], noise: [x[3], x[4]], speckle: x[5], grain: [x[6], x[7]] };
        let (m, n) = simulate(&scanner, &white, Shot::Cross(0), &o, 4);
        tuned("drawn", &m, &n);
    }
}
