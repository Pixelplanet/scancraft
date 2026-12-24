//! Random scenes for the isolation check, one per seed.
//!
//! **Split, fixed before any rule was written:** seeds 1-30 are for development. Seeds 101-130 are
//! held out: they are run once at the end, and no rule is changed afterwards. The review round of
//! 2026-12-23 used seeds 301-315 the same way.
//!
//! `seed % 3` says what the part stands on: 0 a turntable with a desk round it, 1 nothing (no
//! table in the pass), 2 a table. The rest is drawn: the part (a plate 40-140 mm long, 1-8 mm thick,
//! 0-12 holes or slots, 0-3 bosses or ribs; one in five a box or a dome), how far the table is
//! seen round it (10-28 mm), 0-4 clutter pieces 1-15 mm from the part, the turntable (R 50-90,
//! 10-45 mm high, the desk seen 6-60 mm beyond it, its side wall unseen in half of them, the part
//! off its centre and sometimes over its edge) and a rigid pose.
//!
//! A clutter piece stands on what is under it. One on the turntable is part of the raised plate
//! here (`Role::OnDisc`): a turntable with a part and a block on it has the shape of a flange with
//! two bosses, so what stands on a plate that is kept is kept with it. It is counted apart.
//!
//! A clutter piece with more than 60 % of the part's points is drawn again (a larger piece wins the
//! choice of the object, a known limit).

use glam::{DQuat, DVec3};
use scancraft_synth::rng::Rng;
use scancraft_synth::scene::{ring_views, view, PassSpec, Region, Scene, View};
use scancraft_synth::sdf::{Profile2, Rigid, Shape};

/// What a shape of the scene's table union is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    Desk,
    Disc,
    Clutter,
    /// Clutter standing on the turntable.
    OnDisc,
}

pub struct RandomScene {
    pub scene: Scene,
    /// Per shape of the table union, in its order.
    pub roles: Vec<Role>,
    pub note: String,
}

fn boxed(center: [f64; 3], half: [f64; 3], round: f64) -> Shape {
    Shape::Box { center, half, round }
}

/// The part with its underside at z = 0; (shape, half x, half y, height, words).
fn part(rng: &mut Rng) -> (Shape, f64, f64, f64, String) {
    let kind = rng.uniform();
    if kind < 0.1 {
        let (hx, hy, h) = (rng.range(15.0, 45.0), rng.range(12.0, 35.0), rng.range(12.0, 45.0));
        return (boxed([0.0, 0.0, h / 2.0], [hx, hy, h / 2.0], 1.0), hx, hy, h, format!("box {:.0}x{:.0}x{:.0}", 2.0 * hx, 2.0 * hy, h));
    }
    if kind < 0.2 {
        let (r, h) = (rng.range(30.0, 60.0), rng.range(12.0, 28.0));
        let base = (2.0 * r * h - h * h).sqrt();
        let s = Shape::Intersect { parts: vec![Shape::Sphere { center: [0.0, 0.0, h - r], radius: r }, Shape::HalfSpace { normal: [0.0, 0.0, -1.0], offset: 0.0 }] };
        return (s, base, base, h, format!("dome R{r:.0} h{h:.0}"));
    }
    let (hx, hy, t) = (rng.range(20.0, 70.0), rng.range(20.0, 70.0), rng.range(1.0, 8.0));
    let mut cuts = Vec::new();
    let holes = (rng.uniform() * 13.0) as usize;
    for _ in 0..holes {
        let (x, y) = (rng.range(-hx + 7.0, hx - 7.0), rng.range(-hy + 7.0, hy - 7.0));
        let r = rng.range(1.0, 4.5);
        let profile = if rng.uniform() < 0.5 {
            Profile2::Circle { center: [x, y], radius: r }
        } else {
            let (a, l) = (rng.range(0.0, std::f64::consts::PI), rng.range(3.0, 14.0));
            let e = [(x + l * a.cos()).clamp(-hx + 7.0, hx - 7.0), (y + l * a.sin()).clamp(-hy + 7.0, hy - 7.0)];
            Profile2::Stadium { a: [x, y], b: e, radius: r }
        };
        cuts.push(Shape::Prism { profile, z0: -5.0, z1: t + 40.0 });
    }
    let mut h = t;
    let mut solids = vec![boxed([0.0, 0.0, t / 2.0], [hx, hy, t / 2.0], 0.0)];
    let bosses = (rng.uniform() * 4.0) as usize;
    for _ in 0..bosses {
        let (x, y) = (rng.range(-hx + 9.0, hx - 9.0), rng.range(-hy + 9.0, hy - 9.0));
        let up = rng.range(1.5, 14.0);
        h = h.max(t + up);
        solids.push(if rng.uniform() < 0.6 {
            Shape::Cylinder { a: [x, y, t / 2.0], b: [x, y, t + up], radius: rng.range(2.5, 8.0) }
        } else {
            boxed([x, y, (t + up) / 2.0], [rng.range(1.0, 2.5), rng.range(5.0, 9.0), (t + up) / 2.0], 0.0)
        });
    }
    let body = Shape::union(solids);
    let s = if cuts.is_empty() { body } else { Shape::subtract(body, cuts) };
    (s, hx, hy, h, format!("plate {:.0}x{:.0}x{t:.1} holes {holes} bosses {bosses}", 2.0 * hx, 2.0 * hy))
}

/// Smallest distance of a clutter piece from the part, by samples of its outline.
fn gap(part: &Shape, c: DVec3, half: [f64; 3], round: bool) -> f64 {
    let mut best = f64::INFINITY;
    for k in 0..96 {
        let a = std::f64::consts::TAU * k as f64 / 96.0;
        let (x, y) = if round {
            (half[0] * a.cos(), half[0] * a.sin())
        } else {
            let m = (a.cos() / half[0]).abs().max((a.sin() / half[1]).abs());
            (a.cos() / m, a.sin() / m)
        };
        for z in 0..5 {
            best = best.min(part.sdf(c + DVec3::new(x, y, half[2] * (z as f64 / 2.0 - 1.0))));
        }
    }
    best
}

/// Most rays of one view. With a corner of the scanned box beside or behind the camera (a large
/// disc and desk) the scanner's image grows without bound; such a camera is moved back.
const MAX_RAYS: f64 = 25e6;

/// Rays the scanner casts for a view of the box `lo`..`hi` with a table round it (`scan_pass`).
fn rays(v: &View, lo: DVec3, hi: DVec3, spacing: f64) -> f64 {
    let (eye, target) = (DVec3::from_array(v.eye), DVec3::from_array(v.target));
    let forward = (target - eye).normalize();
    let right = forward.cross(if forward.z.abs() > 0.95 { DVec3::Y } else { DVec3::Z }).normalize();
    let up = right.cross(forward);
    let room = DVec3::splat(2.0 + scancraft_synth::scan::TABLE_MARGIN_MM);
    let (mut a, mut b) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for k in 0..8 {
        let far = DVec3::new((k & 1) as f64, (k >> 1 & 1) as f64, (k >> 2 & 1) as f64);
        let c = (lo - room) + (hi - lo + 2.0 * room) * far - eye;
        let z = c.dot(forward).max(1.0);
        for (j, axis) in [right, up].into_iter().enumerate() {
            a[j] = a[j].min(c.dot(axis) / z);
            b[j] = b[j].max(c.dot(axis) / z);
        }
    }
    let pitch = 0.7 * spacing / (target - eye).length();
    (b[0] - a[0]) / pitch * (b[1] - a[1]) / pitch
}

/// Moves the cameras of `pass` back until none casts more than `most` rays.
pub fn move_back(pass: &mut PassSpec, lo: DVec3, hi: DVec3, most: f64) {
    let spacing = pass.spacing_mm;
    for v in &mut pass.views {
        while rays(v, lo, hi, spacing) > most {
            let (eye, target) = (DVec3::from_array(v.eye), DVec3::from_array(v.target));
            *v = view(target + (eye - target) * 1.1, target);
        }
    }
}

/// The scene of `seed`; `attempt` counts the redraws for too large a clutter piece.
pub fn random(seed: u64, attempt: u64) -> RandomScene {
    let mut rng = Rng::for_parts(&[seed, attempt, 0x150_1a7e]);
    let (part, hx, hy, height, mut note) = part(&mut rng);
    let margin = rng.range(10.0, 28.0);
    let wanted = (rng.uniform() * 5.0) as usize;
    let mut roles = Vec::new();
    let mut table: Vec<Shape> = Vec::new();
    let mut clip: Vec<Region> = Vec::new();
    // Bounds of what is seen (the scanner adds 28 mm when there is a table; the clip decides).
    let (mut lo, mut hi) = (DVec3::new(-hx, -hy, -1.0), DVec3::new(hx, hy, height));
    let mut disc = None;
    match seed % 3 {
        0 => {
            let (r, dh, ring) = (rng.range(50.0, 90.0), rng.range(10.0, 45.0), rng.range(6.0, 60.0));
            // The part off the middle; one in three far enough out to hang over the edge.
            let a = rng.range(0.0, std::f64::consts::TAU);
            let off = if rng.uniform() < 0.33 { rng.range(0.5, 0.8) * r } else { rng.range(0.0, 0.25) * r };
            let c = [off * a.cos(), off * a.sin()];
            table.push(boxed([c[0], c[1], -dh - 2.5], [400.0, 400.0, 2.5], 0.0));
            table.push(Shape::Cylinder { a: [c[0], c[1], -dh - 1.0], b: [c[0], c[1], 0.0], radius: r });
            roles.extend([Role::Desk, Role::Disc]);
            let seen = r + ring;
            lo = DVec3::new(lo.x.min(c[0] - seen), lo.y.min(c[1] - seen), -dh - 2.0);
            hi = DVec3::new(hi.x.max(c[0] + seen), hi.y.max(c[1] + seen), height);
            clip.push(Region::Aabb { min: [c[0] - seen, c[1] - seen, -500.0], max: [c[0] + seen, c[1] + seen, 500.0] });
            let wall = rng.uniform() < 0.5;
            if !wall {
                // Its side wall unseen: nothing between the desk and the disc's top.
                let side = Shape::subtract(
                    Shape::Cylinder { a: [c[0], c[1], -dh + 1.0], b: [c[0], c[1], -1.0], radius: r + 1.5 },
                    vec![Shape::Cylinder { a: [c[0], c[1], -dh - 9.0], b: [c[0], c[1], 9.0], radius: r - 1.5 }],
                );
                clip.push(Region::Outside { region: Box::new(Region::Within { shape: Box::new(side) }) });
            }
            disc = Some((c, r, dh));
            note += &format!(", disc R{r:.0} h{dh:.0} desk +{ring:.0} mm, off {off:.0}, wall {}", if wall { "seen" } else { "unseen" });
        }
        1 => note += ", no table",
        _ => {
            table.push(boxed([0.0, 0.0, -2.5], [400.0, 400.0, 2.5], 0.0));
            roles.push(Role::Desk);
            clip.push(Region::Aabb { min: [-hx - margin, -hy - margin, -500.0], max: [hx + margin, hy + margin, 500.0] });
            note += &format!(", table +{margin:.0} mm");
        }
    }
    let mut placed: Vec<(DVec3, f64)> = Vec::new();
    if !table.is_empty() {
        let mut tries = 0;
        while placed.len() < wanted && tries < 60 {
            tries += 1;
            let round = rng.uniform() < 0.4;
            let mut half = [rng.range(3.0, 13.0), rng.range(3.0, 10.0), rng.range(1.5, 11.0)];
            if round {
                half[1] = half[0];
            }
            let (a, want) = (rng.range(0.0, std::f64::consts::TAU), rng.range(1.0, 15.0));
            let dir = DVec3::new(a.cos(), a.sin(), 0.0);
            // From far out towards the part until the gap is the one drawn.
            let at = |d: f64| dir * d + DVec3::new(0.0, 0.0, half[2]);
            let mut d = 260.0;
            while d > 0.0 && gap(&part, at(d), half, round) > want {
                d -= 0.25;
            }
            let mut c = at(d);
            let reach = half[0].hypot(half[1]);
            let mut role = Role::Clutter;
            if let Some((dc, r, dh)) = disc {
                let from = (c.x - dc[0]).hypot(c.y - dc[1]);
                if from + reach < r {
                    role = Role::OnDisc;
                } else if from - reach > r + 1.0 {
                    c.z -= dh;
                } else {
                    continue;
                }
            }
            if placed.iter().any(|(p, r)| (*p - c).truncate().length() < r + reach + 1.0) {
                continue;
            }
            placed.push((c, reach));
            roles.push(role);
            table.push(if round {
                Shape::Cylinder { a: [c.x, c.y, c.z - half[2] - 0.5], b: [c.x, c.y, c.z + half[2]], radius: half[0] }
            } else {
                boxed([c.x, c.y, c.z - 0.25], [half[0], half[1], half[2] + 0.25], 0.3)
            });
            note += &format!(", {} {:.0}x{:.0}x{:.0} at {want:.1}{}", if round { "can" } else { "block" }, 2.0 * half[0], 2.0 * half[1], 2.0 * half[2], if role == Role::OnDisc { " (on disc)" } else { "" });
            hi.z = hi.z.max(c.z + half[2]);
        }
    }

    let target = DVec3::new(0.0, 0.0, height * 0.4);
    let mut views = ring_views(target, 150.0, 168.0, 8, rng.range(0.0, 45.0));
    views.extend(ring_views(target, 205.0, 95.0, 4, rng.range(0.0, 90.0)));
    views.push(view(target + DVec3::new(8.0, 5.0, 228.0), target));
    let mut pass = PassSpec::new("random", views);
    pass.noise_mm = rng.range(0.015, 0.045);
    pass.clip = clip;
    pass.table = (!table.is_empty()).then_some(Shape::Union { parts: table });
    let q = DQuat::from_xyzw(rng.gauss(), rng.gauss(), rng.gauss(), rng.gauss()).normalize();
    if pass.table.is_some() {
        move_back(&mut pass, lo, hi, MAX_RAYS);
    }
    pass.scan_pose = Rigid::new(q, DVec3::new(rng.range(-200.0, 200.0), rng.range(-200.0, 200.0), rng.range(-200.0, 200.0)));
    let scene = Scene {
        name: format!("seed_{seed:03}"),
        description: note.clone(),
        seed: seed * 1009 + attempt,
        part,
        bounds: [lo.to_array(), hi.to_array()],
        stickers: Vec::new(),
        passes: vec![pass],
        features: Vec::new(),
        truth_cell_mm: 0.4,
        tags: vec!["random".into()],
    };
    RandomScene { scene, roles, note }
}
