//! Measuring programs for Continue Pass on simulated shapes, written by an independent review
//! (2026-12-26). All are `#[ignore]`: run one with
//! `cargo test --release -p scancraft-slam --lib probe_round -- --ignored --nocapture`.
//! Raw as the review left them: not yet wired into `lib.rs`.

use super::tests::{at_x, depth_of};
use super::*;

type Surface = Vec<(Vec3, Vec3)>;

const CENTRE: Vec3 = Vec3::new(0., 250., 0.);

/// What a scanner at `pose` sees of `scene`: the sides towards it in a 90 mm wide window.
fn view(scene: &[(Vec3, Vec3)], pose: &Transform, seed: u64, noise: f32) -> (PointCloud, DepthMap) {
    let inv = pose.inverse();
    let mut s = (seed as u32).wrapping_mul(2654435761).max(1);
    let mut cloud = PointCloud::new();
    let mut seen = Vec::new();
    for &(p, n) in scene {
        let (q, m) = (inv.transform_point3(p), inv.rotation * n);
        if m.dot(q) >= 0. {
            continue;
        }
        if q.x.abs() < 45. && q.z.abs() < 45. {
            seen.push((p, n));
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            let q = q + Vec3::Y * (s as f32 / u32::MAX as f32 - 0.5) * 2. * noise;
            cloud.push(Point3D::new(q.to_array()).with_normal(m.to_array()));
        }
    }
    let depth = depth_of(&seen, pose);
    (cloud, depth)
}

/// As a scanner sees it: a depth image without gaps, in which near things hide those behind them, and
/// the points of what shows. ([`view`]'s image is too coarse for the free space of a keyframe.)
fn dense_view(scene: &[(Vec3, Vec3)], pose: &Transform, seed: u64, noise: f32) -> (PointCloud, DepthMap) {
    let (w, h) = (320i32, 256i32);
    let k = PinholeIntrinsics { fx: 400., fy: 400., cx: 159.5, cy: 127.5 };
    let inv = pose.inverse();
    let mut near = vec![f32::MAX; (w * h) as usize];
    let seen: Vec<_> = scene
        .iter()
        .map(|&(p, n)| (inv.transform_point3(p), inv.rotation * n))
        .filter(|(q, m)| q.y > 1. && m.dot(*q) < 0.)
        .map(|(q, m)| (q, m, (k.fx * q.x / q.y + k.cx).round() as i32, (k.cy - k.fy * q.z / q.y).round() as i32))
        .filter(|&(_, _, u, v)| (0..w).contains(&u) && (0..h).contains(&v))
        .collect();
    for &(q, _, u, v) in &seen {
        for (u, v) in (-1..=1).flat_map(|dv| (-1..=1).map(move |du| (u + du, v + dv))) {
            if (0..w).contains(&u) && (0..h).contains(&v) {
                let pixel = &mut near[(v * w + u) as usize];
                *pixel = pixel.min(q.y);
            }
        }
    }
    let mut s = (seed as u32).wrapping_mul(2654435761).max(1);
    let mut cloud = PointCloud::new();
    for (q, m, u, v) in seen {
        if q.y < near[(v * w + u) as usize] + 3. {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            let q = q + Vec3::Y * (s as f32 / u32::MAX as f32 - 0.5) * 2. * noise;
            cloud.push(Point3D::new(q.to_array()).with_normal(m.to_array()));
        }
    }
    let data = near.iter().map(|d| if *d < f32::MAX { (d / 0.01) as u16 } else { 0 }).collect();
    (cloud, DepthMap::new(w as u32, h as u32, 0.01, data).with_intrinsics(k))
}

struct Pass {
    tracker: Tracker,
    /// The pose of the first frame is the origin of the pass.
    first: Option<Transform>,
    frame: u64,
    /// Whether the last frame was found again and waits for another one.
    relocalized: bool,
    /// How far a point is off its surface at most (mm).
    noise: f32,
    /// Frames as [`dense_view`] makes them, not [`view`].
    dense: bool,
}

impl Pass {
    fn new(turntable: bool) -> Self {
        let mut tracker = Tracker::new();
        tracker.set_turntable_turn_limit(turntable);
        Self { tracker, first: None, frame: 0, relocalized: false, noise: 0.1, dense: false }
    }

    /// Shows one frame. The error of its pose (mm, degrees) if it was placed.
    fn see(&mut self, ms: u64, scene: &[(Vec3, Vec3)], pose: &Transform) -> Option<(f32, f32)> {
        let shown = if self.dense { dense_view } else { view };
        let (cloud, depth) = shown(scene, pose, self.frame + 1, self.noise);
        self.frame += 1;
        self.tracker.set_frame_context(self.frame, ms, false);
        let turntable = self.tracker.turn_history.is_some();
        // A lost turntable pass goes through `register_recovery`, as the pipeline sends it. A pass
        // that is locating (Continue Pass) is the exception: the pipeline still calls `process`
        // for it (its turntable region is not anchored while locating, so it is not recovery-only),
        // and every frame must reach `locate_frame` — one frame without a fit may not end the
        // search for good.
        let status = if turntable && self.tracker.lost_frames() > 0 && !self.tracker.is_locating() {
            self.tracker.register_recovery(&cloud, Some(&depth), None)
        } else {
            self.tracker.register_with(&cloud, Some(&depth), None)
        };
        self.relocalized = status.relocalized;
        let first = *self.first.get_or_insert(*pose);
        let truth = compose(&first.inverse(), pose);
        let found = status.current_pose;
        (status.state != TrackingState::Lost).then(|| {
            let turned = found.rotation.angle_between(truth.rotation).to_degrees();
            (found.translation.distance(truth.translation), turned)
        })
    }

    /// Tracks along `path` from `from` to `to`, a frame every 50 ms.
    fn track(&mut self, scene: &[(Vec3, Vec3)], from: u64, to: u64, path: impl Fn(u64) -> Transform) {
        for ms in (from..to).step_by(50) {
            let error = self.see(ms, scene, &path(ms));
            assert!(error.is_some_and(|(mm, deg)| mm < 5. && deg < 2.), "at {ms} ms: {error:?} {}", self.reason());
        }
    }

    /// The first of `frames` frames, `dt` ms apart, that is placed, and its error.
    fn found(&mut self, scene: &[(Vec3, Vec3)], from: u64, dt: u64, frames: u64, path: impl Fn(u64) -> Transform) -> Option<(u64, f32, f32)> {
        (0..frames).find_map(|i| {
            let ms = from + i * dt;
            self.see(ms, scene, &path(ms)).map(|(mm, deg)| (i, mm, deg))
        })
    }

    fn reason(&self) -> &'static str {
        self.tracker.last_fit().loss_reason.unwrap_or_default()
    }
}

/// A surface y = 250 - h(x, z), 360 mm long and 150 mm high, seen from -Y.
fn post(radius: impl Fn(f32) -> f32) -> Surface {
    let mut points = Vec::new();
    for i in 0..360 {
        let a = (i as f32).to_radians();
        let (r, dr) = (radius(a), (radius(a + 0.01) - radius(a - 0.01)) / 0.02);
        let out = Vec3::new(a.cos(), a.sin(), 0.);
        let normal = (out * r - Vec3::new(-a.sin(), a.cos(), 0.) * dr).normalize();
        for j in -40..=40 {
            let z = 0.8 * j as f32;
            let swell = 1. + 0.08 * (z * 0.12).sin();
            let slope = -r * 0.08 * 0.12 * (z * 0.12).cos();
            points.push((CENTRE + Vec3::Z * z + out * r * swell, (normal + Vec3::Z * slope).normalize()));
        }
    }
    points
}

/// Turned by half this post looks the same.
fn twin(a: f32) -> f32 {
    32. + 7. * (2. * a).cos() + 2.5 * (4. * a + 0.7).sin()
}

/// No two sides of this one are alike.
fn uneven(a: f32) -> f32 {
    twin(a) + 5. * (a - 1.).cos() + 3. * (3. * a).sin()
}

/// The scanner's pose on a platter turned by `deg`.
fn turned(deg: f32) -> Transform {
    let rotation = Quat::from_rotation_z(deg.to_radians());
    Transform { rotation, translation: CENTRE - rotation * CENTRE, scale: Vec3::ONE }
}

/// 10 degrees a second.
fn prism(n: f32) -> impl Fn(f32) -> f32 {
    move |a| {
        let step = std::f32::consts::TAU / n;
        (28. / (a.rem_euclid(step) - step / 2.).cos()).min(35.)
    }
}

/// A reopened pass that saw `scene` over `arc` degrees, about to be continued.
fn reopened(scene: &[(Vec3, Vec3)], arc: u64, noise: f32) -> Pass {
    let mut pass = Pass::new(false);
    pass.noise = noise;
    for i in 0..=arc {
        pass.see(i * 50, scene, &turned(i as f32));
    }
    let keyframes = pass.tracker.keyframes().iter().map(|k| Keyframe::from_data(k.to_data())).collect();
    let mut again = Pass::new(false);
    again.noise = noise;
    again.tracker = Tracker::from_keyframes(TrackerConfig::default(), keyframes);
    again.first = Some(turned(0.));
    again.frame = 5000;
    assert!(again.tracker.begin_locating());
    again
}

/// Where a continued pass goes on when the scanner is at `side` (degrees) and moves on slowly.
fn continued(pass: &mut Pass, scene: &[(Vec3, Vec3)], side: f32, frames: u64) -> Option<(u64, f32, f32)> {
    pass.found(scene, 100_000, 50, frames, |ms| turned(side - (ms - 100_000) as f32 * 0.004))
}

/// Continue Pass with the scanner at a side that the pass has not seen. No two sides are alike, but
fn platter(parts: &[(&dyn Fn(f32) -> f32, Vec3, f32)]) -> Surface {
    let floor = CENTRE - Vec3::Z * 33.;
    let mut points = Vec::new();
    for i in -90..=90 {
        for j in -90..=90 {
            let at = Vec3::new(i as f32, j as f32, 0.);
            if at.length() <= 90. {
                points.push((floor + at, Vec3::Z));
            }
        }
    }
    for &(section, at, height) in parts {
        points.retain(|(p, _)| {
            let d = *p - floor - at;
            d.length() > section(d.y.atan2(d.x))
        });
        for i in 0..360 {
            let a = (i as f32).to_radians();
            let (r, dr) = (section(a), (section(a + 0.01) - section(a - 0.01)) / 0.02);
            let out = Vec3::new(a.cos(), a.sin(), 0.);
            let normal = (out * r - Vec3::new(-a.sin(), a.cos(), 0.) * dr).normalize();
            points.extend((0..=height as usize).map(|z| (floor + at + Vec3::Z * z as f32 + out * r, normal)));
            let top = |k: usize| floor + at + Vec3::Z * height + out * r * k as f32 / 20.;
            points.extend((1..=20).filter(|k| i % (20 / k).max(1) == 0).map(|k| (top(k), Vec3::Z)));
        }
    }
    points
}

/// The scanner beside the platter, looking down on it, the platter turned by `deg`.
fn above(deg: f32) -> Transform {
    compose(&turned(deg), &{
        let rotation = Quat::from_rotation_x(-35f32.to_radians());
        Transform { rotation, translation: CENTRE - rotation * CENTRE, scale: Vec3::ONE }
    })
}

/// Three things on a platter.
fn three_things() -> Surface {
    let round = |r: f32| move |_: f32| r;
    platter(&[(&round(14.), Vec3::new(-18., 10., 0.), 45.), (&round(11.), Vec3::new(22., 14., 0.), 28.), (&|a| 0.4 * prism(4.)(a), Vec3::new(4., -24., 0.), 20.)])
}

/// A pass that saw `scene` on the platter over `arc` degrees, stored, and what continues it.
fn on_a_platter(scene: &Surface, turntable: bool, arc: u64, noise: f32) -> impl Fn() -> Pass + Sync {
    let new = move || {
        let mut pass = Pass::new(turntable);
        (pass.noise, pass.dense) = (noise, true);
        pass
    };
    let mut pass = new();
    for i in 0..=arc {
        pass.see(i * 50, scene, &above(i as f32));
    }
    let stored: Vec<_> = pass.tracker.keyframes().iter().map(|k| k.to_data()).collect();
    move || {
        let mut again = new();
        again.tracker = Tracker::from_keyframes(TrackerConfig::default(), stored.iter().map(|k| Keyframe::from_data(k.clone())).collect());
        again.tracker.set_turntable_turn_limit(turntable);
        (again.first, again.frame) = (Some(above(0.)), 5000);
        assert!(again.tracker.begin_locating());
        again
    }
}

/// Most of what the scanner sees is the platter, and that fits from every side. The things on it do
/// not: Continue Pass goes on at every side it knows, and at no other. (The first rule against sides
/// that look alike refused such a pass everywhere.)
/// D diagnostic (temporary): a smooth round part continued at four sides, with and without a platter.
fn cylinder(r: f32, h: f32, section: impl Fn(f32) -> f32) -> Surface {
    let mut points = Vec::new();
    for i in 0..360 {
        let a = (i as f32).to_radians();
        let out = Vec3::new(a.cos(), a.sin(), 0.);
        let rr = r + section(a);
        let dr = (section(a + 0.01) - section(a - 0.01)) / 0.02;
        let normal = (out * rr - Vec3::new(-a.sin(), a.cos(), 0.) * dr).normalize();
        let n = (h as i32).max(1);
        for j in 0..=n {
            let z = h * j as f32 / n as f32 - h / 2.;
            points.push((CENTRE + Vec3::Z * z + out * rr, normal));
        }
    }
    let m = (r as i32).max(1);
    for i in -m..=m {
        for j in -m..=m {
            let (x, y) = (i as f32, j as f32);
            if x * x + y * y > r * r {
                continue;
            }
            points.push((CENTRE + Vec3::new(x, y, h / 2.), Vec3::Z));
            points.push((CENTRE + Vec3::new(x, y, -h / 2.), -Vec3::Z));
        }
    }
    points
}

/// Point D (2026-12-26): a smooth round part looks the same from every side. Point-to-plane
/// tracking slides about its axis, so the pass stores one view and the look-alike check has no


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
    let b = |f: Section| f;
    let _ = b;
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

/// Right / near / wrong / not found for continued passes.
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


/// Continue with more (or less) noise than the pass had: right / wrong / none over known sides.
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
/// 10 degrees a second.
fn turning(ms: u64) -> Transform {
    turned(0.01 * ms as f32)
}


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
