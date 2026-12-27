//! Measuring programs for Continue Pass on simulated shapes, written by an independent review
//! (2026-12-26) and wired in here. All are `#[ignore]`: run one with
//! `cargo test --release -p scancraft-slam --lib <name> -- --ignored --nocapture`.
//! The scene and pass helpers are shared with [`super::return_tests`].

use super::return_tests::{
    above, cylinder, plate, platter, post, prism, table, three_things, turned, turning, twin, uneven, Pass, Surface,
};
use super::tests::at_x;
use super::*;

// ---- probe ----
fn rect(hx: f32, hy: f32) -> impl Fn(f32) -> f32 + Sync + Send + Clone {
    move |a: f32| (hx / a.cos().abs().max(1e-6)).min(hy / a.sin().abs().max(1e-6))
}
fn bump(a: f32, at_deg: f32, w: f32) -> f32 {
    let d = (a - at_deg.to_radians() + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
    (-(d / w).powi(2)).exp()
}
type Section = Box<dyn Fn(f32) -> f32 + Sync + Send>;
fn shapes() -> Vec<(&'static str, Section)> {
    vec![
        ("box32x34", Box::new(rect(16., 17.))),
        ("box40x60", Box::new(rect(20., 30.))),
        ("box32_rib", Box::new(|a| rect(16., 16.)(a) + 3. * bump(a, 126., 0.08))),
        ("box40x44_label", Box::new(|a| rect(20., 22.)(a) + 1.2 * bump(a, 100., 0.25))),
        ("box40_chamfer", Box::new(|a| {
            let c = (a - 45f32.to_radians()).cos();
            let r = rect(20., 20.)(a);
            if c > 0.5 { r.min(24. / c) } else { r }
        })),
        ("tri3", Box::new(|a| 30. + 5. * (3. * a).cos())),
        ("penta5", Box::new(|a| 30. + 3.5 * (5. * a).cos())),
        ("tri3_mark", Box::new(|a| 30. + 5. * (3. * a).cos() + 3. * bump(a, 250., 0.1))),
        ("penta5_mark", Box::new(|a| 30. + 3.5 * (5. * a).cos() + 3. * bump(a, 250., 0.1))),
        ("tri_prism", Box::new(prism(3.))),
        ("penta_prism", Box::new(prism(5.))),
        ("hex", Box::new(prism(6.))),
        ("oct", Box::new(prism(8.))),
        // two alike bosses 130 degrees apart, a third one on the far side
        ("boss3_odd", Box::new(|a| 28. + 8. * (bump(a, 20., 0.2) + bump(a, 150., 0.2) + bump(a, 285., 0.2)))),
        ("twin", Box::new(twin)),
        ("uneven", Box::new(uneven)),
        ("jar", Box::new(|a| 32. + 0.7 * (3. * a).sin() + 0.25 * (7. * a).cos())),
        ("round", Box::new(|_| 32.)),
        ("flatcut", Box::new(|a| { let c = (a - 2.0).cos(); if c > 0.5 { 32f32.min(28. / c) } else { 32. } })),
    ]
}

fn env_list(name: &str, default: &str) -> Vec<f32> {
    std::env::var(name).unwrap_or(default.into()).split(',').map(|s| s.parse().unwrap()).collect()
}

/// Right / near / wrong / not found for continued passes over every shape, arc, noise and side;
/// run `cargo test --release -p scancraft-slam --lib probe_continue -- --ignored --nocapture` (env SHAPES, ARCS, NOISES, SIDES, FRAMES, PLATTER, ALL).
#[test]
#[ignore = "probe"]
fn probe_continue() {
    use rayon::prelude::*;
    use std::sync::Arc;
    let only = std::env::var("SHAPES").unwrap_or_default();
    let arcs = env_list("ARCS", "100,200");
    let noises = env_list("NOISES", "0.1,0.4,0.8");
    let sides = env_list("SIDES", "7,37,67,97,127,157,187,217,247,277,307,337");
    let frames: u64 = std::env::var("FRAMES").ok().and_then(|s| s.parse().ok()).unwrap_or(12);
    let platter_mode = std::env::var_os("PLATTER").is_some();
    for (name, f) in shapes() {
        if !only.is_empty() && !only.split(',').any(|o| o == name) {
            continue;
        }
        let f = Arc::new(f);
        let scene = if platter_mode {
            let g = |a: f32| 0.8 * f(a);
            platter(&[(&g, Vec3::ZERO, 40.)])
        } else {
            post(|a| f(a))
        };
        let pose = |deg: f32| if platter_mode { above(deg) } else { turned(deg) };
        for &arc in &arcs {
            for &noise in &noises {
                let mut pass = Pass::new(platter_mode);
                pass.noise = noise;
                pass.dense = platter_mode;
                for i in 0..=(arc as u64) {
                    pass.see(i * 50, &scene, &pose(i as f32));
                }
                let stored: Vec<_> = pass.tracker.keyframes().iter().map(|k| k.to_data()).collect();
                let lostn = pass.tracker.lost_frames();
                let results: Vec<(f32, usize, String)> = sides
                    .par_iter()
                    .map(|&side| {
                        let mut again = Pass::new(platter_mode);
                        again.noise = noise;
                        again.dense = platter_mode;
                        again.tracker = Tracker::from_keyframes(TrackerConfig::default(), stored.iter().map(|k| Keyframe::from_data(k.clone())).collect());
                        again.tracker.set_turntable_turn_limit(platter_mode);
                        (again.first, again.frame) = (Some(pose(0.)), 5000);
                        assert!(again.tracker.begin_locating());
                        let found = again.found(&scene, 100_000, 50, frames, |ms| pose(side - (ms - 100_000) as f32 * 0.004));
                        let class = match found {
                            None => 3,
                            Some((_, mm, deg)) if mm < 5. && deg < 3. => 0,
                            Some((_, mm, deg)) if mm < 12. && deg < 7. => 1,
                            _ => 2,
                        };
                        let known = side <= arc + 1.;
                        (side, class, format!("side {side} known={known} {found:?} {} alike={:?}", again.reason(), again.tracker.alike))
                    })
                    .collect();
                let mut n = [[0usize; 4]; 2];
                for (side, c, text) in &results {
                    let known = (*side <= arc + 1.) as usize;
                    n[known][*c] += 1;
                    if *c == 2 || *c == 1 || std::env::var_os("ALL").is_some() {
                        println!("  {name} arc {arc} noise {noise}: {text}");
                    }
                }
                println!("ROW {name} platter={platter_mode} arc {arc} noise {noise} kf {} lost {lostn} | unknown r/n/w/none {:?} | known {:?}", stored.len(), n[0], n[1]);
            }
        }
    }
}


fn rnd(s: &mut u64) -> f32 {
    *s ^= *s << 13;
    *s ^= *s >> 7;
    *s ^= *s << 17;
    (*s % 100_000) as f32 / 100_000.
}

fn random_section(seed: u64) -> (String, Section) {
    let mut s = seed.wrapping_mul(0x9E3779B97F4A7C15) | 1;
    for _ in 0..8 { rnd(&mut s); }
    let base = (rnd(&mut s) * 4.) as usize;
    let (hx, hy) = (16. + 10. * rnd(&mut s), 16. + 14. * rnd(&mut s));
    let n = [3f32, 5., 6., 8.][(rnd(&mut s) * 4.) as usize % 4];
    let mut features: Vec<(f32, f32, f32)> = Vec::new();
    let kinds = 1 + (rnd(&mut s) * 3.) as usize;
    for _ in 0..kinds {
        let amp = (1. + 6. * rnd(&mut s)) * if rnd(&mut s) < 0.25 { -1. } else { 1. };
        let width = 0.07 + 0.3 * rnd(&mut s);
        let at = 360. * rnd(&mut s);
        features.push((at, amp, width));
        let copies = (rnd(&mut s) * 3.) as usize;
        let step = if rnd(&mut s) < 0.5 { [90f32, 120., 180.][(rnd(&mut s) * 3.) as usize % 3] } else { 50. + 130. * rnd(&mut s) };
        for c in 1..=copies { features.push((at + step * c as f32, amp, width)); }
    }
    let name = format!("base{base} h {hx:.1}x{hy:.1} n{n} f {features:.1?}");
    let f: Section = Box::new(move |a: f32| {
        let r = match base {
            0 => 29.,
            1 => rect(hx, hy)(a),
            2 => 30. + 3.5 * (n.min(5.) * a).cos(),
            _ => prism(n)(a),
        };
        r + features.iter().map(|&(at, amp, w)| amp * bump(a, at, w)).sum::<f32>()
    });
    (name, f)
}

/// Right / near / wrong / not found for continued passes over random sections, seeds FROM..TO;
/// run `cargo test --release -p scancraft-slam --lib probe_fuzz -- --ignored --nocapture` (env FROM, TO, PLATTER).
#[test]
#[ignore = "probe"]
fn probe_fuzz() {
    use rayon::prelude::*;
    let from: u64 = std::env::var("FROM").ok().and_then(|s| s.parse().ok()).unwrap_or(0);
    let to: u64 = std::env::var("TO").ok().and_then(|s| s.parse().ok()).unwrap_or(100);
    let platter_mode = std::env::var_os("PLATTER").is_some();
    for seed in from..to {
        let (name, f) = random_section(seed);
        let mut s = seed.wrapping_mul(0xD1B54A32D192ED03) | 1;
        for _ in 0..8 { rnd(&mut s); }
        let arc = [50f32, 80., 100., 130., 160., 200.][(rnd(&mut s) * 6.) as usize % 6];
        let noise = [0.1f32, 0.3, 0.6][(rnd(&mut s) * 3.) as usize % 3];
        let scene = if platter_mode {
            platter(&[(&|a: f32| 0.8 * f(a), Vec3::ZERO, 40.)])
        } else {
            post(|a| f(a))
        };
        let pose = |deg: f32| if platter_mode { above(deg) } else { turned(deg) };
        let mut pass = Pass::new(platter_mode);
        pass.noise = noise;
        pass.dense = platter_mode;
        for i in 0..=(arc as u64) {
            pass.see(i * 50, &scene, &pose(i as f32));
        }
        let stored: Vec<_> = pass.tracker.keyframes().iter().map(|k| k.to_data()).collect();
        let offset = 30. * rnd(&mut s);
        let results: Vec<String> = (0..12usize)
            .into_par_iter()
            .map(|i| {
                let side = offset + 30. * i as f32;
                let mut again = Pass::new(platter_mode);
                again.noise = noise;
                again.dense = platter_mode;
                again.tracker = Tracker::from_keyframes(TrackerConfig::default(), stored.iter().map(|k| Keyframe::from_data(k.clone())).collect());
                again.tracker.set_turntable_turn_limit(platter_mode);
                (again.first, again.frame) = (Some(pose(0.)), 5000);
                assert!(again.tracker.begin_locating());
                let found = again.found(&scene, 100_000, 50, 14, |ms| pose(side - (ms - 100_000) as f32 * 0.004));
                let class = match found {
                    None => "none",
                    Some((_, mm, deg)) if mm < 5. && deg < 3. => "right",
                    Some((_, mm, deg)) if mm < 12. && deg < 7. => "near",
                    _ => "wrong",
                };
                format!("CASE seed {seed} side {i} {class} known={} {found:?} {}", side <= arc + 1., again.reason())
            })
            .collect();
        println!("SEED {seed} arc {arc} noise {noise} kf {} {name}", stored.len());
        for r in results { println!("{r}"); }
    }
}


/// Continue with more (or less) noise than the pass had (factor 1.0 to 3.0) on four scenes, right / wrong / none over known sides;
/// run `cargo test --release -p scancraft-slam --lib probe_noise -- --ignored --nocapture`.
#[test]
#[ignore = "probe"]
fn probe_noise() {
    use rayon::prelude::*;
    let shapes: Vec<(&str, Surface)> = vec![("uneven", post(uneven)), ("boss3_odd", post(|a| 28. + 8. * (bump(a, 20., 0.2) + bump(a, 150., 0.2) + bump(a, 285., 0.2)))), ("desk", desk_like()), ("three_things", three_things())];
    for (name, scene) in &shapes {
        let plat = *name == "three_things";
        let handheld_desk = *name == "desk";
        let pose = |deg: f32| if plat { above(deg) } else if handheld_desk { shift(deg) } else { turned(deg) };
        for pass_noise in [0.1f32, 0.3] {
            let mut pass = Pass::new(false);
            pass.noise = pass_noise;
            pass.dense = plat;
            for i in 0..=150u64 {
                pass.see(i * 50, scene, &pose(i as f32));
            }
            let stored: Vec<_> = pass.tracker.keyframes().iter().map(|k| k.to_data()).collect();
            for factor in [1.0f32, 1.3, 1.7, 2.0, 3.0] {
                let res: Vec<(usize, String)> = [3f32, 27.4, 51.9, 77.2, 101.6, 126.3, 148.0]
                    .par_iter()
                    .map(|&side| {
                        let mut again = Pass::new(false);
                        again.noise = pass_noise * factor;
                        again.dense = plat;
                        again.tracker = Tracker::from_keyframes(TrackerConfig::default(), stored.iter().map(|k| Keyframe::from_data(k.clone())).collect());
                        (again.first, again.frame) = (Some(pose(0.)), 5000);
                        assert!(again.tracker.begin_locating());
                        let found = again.found(scene, 100_000, 50, 20, |ms| pose(side - (ms - 100_000) as f32 * 0.002));
                        let c = match found {
                            None => 2,
                            Some((_, mm, deg)) if mm < 8. && deg < 4. => 0,
                            _ => 1,
                        };
                        (c, again.reason().to_string())
                    })
                    .collect();
                let mut n = [0; 3];
                let mut why = std::collections::BTreeMap::new();
                for (c, r) in &res { n[*c] += 1; if *c == 2 { *why.entry(r.clone()).or_insert(0) += 1; } }
                println!("ROW {name} pass noise {pass_noise} x{factor}: right/wrong/none {n:?} {why:?}");
            }
        }
    }
}
fn desk_like() -> Surface { plate(table(vec![[-30., -20., 32., 45., 28.], [12., -5., 18., 25., 16.], [-10., 30., 25., 8., 12.], [40., 10., 14., 30., 9.], [70., -30., 22., 14., 20.]])) }
/// The scanner slides along the desk and tilts a little.
fn shift(deg: f32) -> Transform { at_x(deg * 0.35) }


/// Return after a 10 s loss on a turntable over random sections, seeds FROM..TO, right / near / wrong / none;
/// run `cargo test --release -p scancraft-slam --lib probe_recover -- --ignored --nocapture` (env FROM, TO).
#[test]
#[ignore = "probe"]
fn probe_recover() {
    use rayon::prelude::*;
    let from: u64 = std::env::var("FROM").ok().and_then(|s| s.parse().ok()).unwrap_or(0);
    let to: u64 = std::env::var("TO").ok().and_then(|s| s.parse().ok()).unwrap_or(100);
    for seed in from..to {
        let (name, f) = random_section(seed);
        let mut s = seed.wrapping_mul(0xA24BAED4963EE407) | 1;
        for _ in 0..8 { rnd(&mut s); }
        let arc = [180u64, 200, 240, 300][(rnd(&mut s) * 4.) as usize % 4];
        let noise = [0.1f32, 0.3, 0.6][(rnd(&mut s) * 3.) as usize % 3];
        let scene = post(|a| f(a));
        let end = arc * 100; // 10 degrees a second
        let offset = 30. * rnd(&mut s);
        let results: Vec<String> = (0..12usize)
            .into_par_iter()
            .map(|i| {
                let side = offset + 30. * i as f32;
                let mut pass = Pass::new(true);
                pass.noise = noise;
                pass.track_quiet(&scene, 0, end, turning);
                // Covered for 10 s; the platter then stands `side` degrees round and turns on.
                let at = |ms: u64| turned(side + (ms - end - 10_000) as f32 * 0.01);
                let found = pass.found(&scene, end + 10_000, 50, 30, at);
                let class = match found {
                    None => "none",
                    Some((_, mm, deg)) if mm < 6. && deg < 3. => "right",
                    Some((_, mm, deg)) if mm < 15. && deg < 7. => "near",
                    _ => "wrong",
                };
                format!("CASE seed {seed} side {i} {class} known={} {found:?} {}", side <= arc as f32 + 1., pass.reason())
            })
            .collect();
        println!("SEED {seed} arc {arc} noise {noise} {name}");
        for r in results { println!("{r}"); }
    }
}
impl Pass {
    fn track_quiet(&mut self, scene: &[(Vec3, Vec3)], from: u64, to: u64, path: impl Fn(u64) -> Transform) {
        for ms in (from..to).step_by(100) {
            self.see(ms, scene, &path(ms));
        }
    }
}

/// Return after a 10 s loss for every named shape at offsets +90/+180/+250 degrees, two arc/noise pairs;
/// run `cargo test --release -p scancraft-slam --lib probe_recover_shapes -- --ignored --nocapture` (env SHAPES).
#[test]
#[ignore = "probe"]
fn probe_recover_shapes() {
    let only = std::env::var("SHAPES").unwrap_or_default();
    for (name, f) in shapes() {
        if !only.split(',').any(|o| o == name) {
            continue;
        }
        let scene = post(|a| f(a));
        for (arc, noise) in [(200u64, 0.3f32), (300, 0.6)] {
            let end = arc * 100;
            let mut res = Vec::new();
            for off in [90f32, 180., 250.] {
                let mut pass = Pass::new(true);
                pass.noise = noise;
                pass.track_quiet(&scene, 0, end, turning);
                let start = arc as f32 + off;
                let at = |ms: u64| turned(start + (ms - end - 10_000) as f32 * 0.01);
                let found = pass.found(&scene, end + 10_000, 50, 14, at);
                res.push(match found {
                    None => format!("+{off}: none({})", pass.reason()),
                    Some((_, mm, deg)) if mm < 6. && deg < 3. => format!("+{off}: right"),
                    Some((i, mm, deg)) => format!("+{off}: WRONG frame {i} {mm:.1} mm {deg:.1} deg alike={:?}", pass.tracker.alike),
                });
            }
            println!("RECS {name} arc {arc} noise {noise}: {res:?}");
        }
    }
}


/// Smooth round parts (cylinder, ripple, on a platter centred or off-centre): right / wrong / none at four sides,
/// with the stored keyframe count and pose span; run `cargo test --release -p scancraft-slam --lib probe_round -- --ignored --nocapture` (env SHAPES).
#[test]
#[ignore = "probe"]
fn probe_round() {
    use rayon::prelude::*;
    let mut scenes: Vec<(String, Surface, bool)> = Vec::new();
    for r in [20f32, 32.] {
        scenes.push((format!("cyl r{r}"), cylinder(r, 64., |_| 0.), false));
        for amp in [0.15f32, 0.3, 0.6] {
            scenes.push((format!("ripple r{r} {amp}"), cylinder(r, 64., move |a| amp * (3. * a).sin()), false));
        }
        let round = move |_: f32| r;
        scenes.push((format!("platter centred r{r}"), platter(&[(&round, Vec3::ZERO, 40.)]), true));
        scenes.push((format!("platter off 25 r{r}"), platter(&[(&round, Vec3::new(25., 10., 0.), 40.)]), true));
        scenes.push((format!("platter off 8 r{r}"), platter(&[(&round, Vec3::new(8., 0., 0.), 40.)]), true));
    }
    let only = std::env::var("SHAPES").unwrap_or_default();
    for (name, scene, plat) in &scenes {
        if !only.is_empty() && !name.contains(&only) {
            continue;
        }
        for tt in if *plat { vec![false, true] } else { vec![false] } {
            for arc in [60u64, 180] {
                for noise in [0.1f32, 0.8] {
                    let pose = |deg: f32| if *plat { above(deg) } else { turned(deg) };
                    let mut pass = Pass::new(tt);
                    pass.noise = noise;
                    pass.dense = *plat;
                    for i in 0..=arc {
                        pass.see(i * 50, scene, &pose(i as f32));
                    }
                    let kfs: Vec<_> = pass.tracker.keyframes().to_vec_data();
                    let mut span = 0f32;
                    for a in &kfs { for b in &kfs { span = span.max(a.pose.rotation.angle_between(b.pose.rotation).to_degrees()); } }
                    let res: Vec<usize> = [20f32, 110., 200., 290.]
                        .par_iter()
                        .map(|&side| {
                            let mut again = Pass::new(tt);
                            again.noise = noise;
                            again.dense = *plat;
                            again.tracker = Tracker::from_keyframes(TrackerConfig::default(), kfs.iter().map(|k| Keyframe::from_data(k.clone())).collect());
                            again.tracker.set_turntable_turn_limit(tt);
                            (again.first, again.frame) = (Some(pose(0.)), 5000);
                            assert!(again.tracker.begin_locating());
                            let found = again.found(scene, 100_000, 50, 12, |ms| pose(side - (ms - 100_000) as f32 * 0.004));
                            match found {
                                None => 2,
                                Some((_, mm, deg)) if mm < 8. && deg < 5. => 0,
                                _ => 1,
                            }
                        })
                        .collect();
                    let mut n = [0; 3];
                    for c in res { n[c] += 1; }
                    println!("ROW {name} tt={tt} arc {arc} noise {noise} kf {} span {span:.1} right/wrong/none {n:?}", kfs.len());
                }
            }
        }
    }
}
trait ToData { fn to_vec_data(&self) -> Vec<KeyframeData>; }
impl ToData for [Keyframe] { fn to_vec_data(&self) -> Vec<KeyframeData> { self.iter().map(|k| k.to_data()).collect() } }
