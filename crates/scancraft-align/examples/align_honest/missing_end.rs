//! Twelve elongated parts with different ends, turned over between two scans, with one end missing
//! in one of them. The two passes share the side walls (and the walls of through holes) only.
//! The last four are nearly symmetric. Fixed seed.
use std::f32::consts::{PI, TAU};

use super::scene::Capture;
use glam::{Quat, Vec2, Vec3};
use scancraft_align::{cloud::Rng, quality::moved, rigid, synthetic, Agreement, Oriented, PassCloud, Plane};
use scancraft_core::Transform;

pub const SEED: u64 = 20261231;

struct Part {
    name: &'static str,
    /// Counter-clockwise, seen from above. Long along x.
    outline: Vec<Vec2>,
    /// Through holes: centre and radius.
    holes: Vec<(Vec2, f32)>,
    height: f32,
}

pub struct EndScene {
    pub name: &'static str,
    /// The two ends differ by little (the last four).
    pub nearly_symmetric: bool,
    /// Share of the length missing in one scan.
    pub missing: f32,
    /// Which scan misses it (0: the reference).
    pub cut_pass: usize,
    pub passes: [PassCloud; 2],
    /// Reference <- moving pass.
    pub truth: Transform,
}

impl EndScene {
    pub fn error(&self, pose: &Transform) -> Agreement {
        Agreement::between(pose, &self.truth, &scancraft_align::probe(&self.passes[1].points, 4000))
    }
}

fn polygon(corners: &[(f32, f32)]) -> Vec<Vec2> {
    corners.iter().map(|&(x, y)| Vec2::new(x, y)).collect()
}

/// A half circle of `radius` about `centre`, from `from` radians on.
fn arc(centre: Vec2, radius: f32, from: f32) -> impl Iterator<Item = Vec2> {
    (0..=16).map(move |k| centre + Vec2::from_angle(from + PI * k as f32 / 16.0) * radius)
}

fn parts() -> Vec<Part> {
    let part = |name, outline, holes: &[(f32, f32, f32)], height| Part { name, outline, holes: holes.iter().map(|&(x, y, r)| (Vec2::new(x, y), r)).collect(), height };
    let mut round_end = polygon(&[(-40.0, -11.0), (29.0, -11.0)]);
    round_end.extend(arc(Vec2::new(29.0, 0.0), 11.0, -0.5 * PI).skip(1));
    round_end.push(Vec2::new(-40.0, 11.0));
    let mut two_radii: Vec<Vec2> = arc(Vec2::new(31.0, 0.0), 11.0, -0.5 * PI).collect();
    two_radii.extend(arc(Vec2::new(-34.0, 0.0), 11.0, 0.5 * PI).map(|p| Vec2::new(-34.0 + (p.x + 34.0) * 0.7, p.y)));
    vec![
        part("round-end", round_end, &[], 9.0),
        part("notch-and-hole", polygon(&[(-45.0, -12.0), (45.0, -12.0), (45.0, 4.0), (36.0, 4.0), (36.0, 12.0), (-45.0, 12.0)]), &[(-33.0, 2.0, 4.0)], 8.0),
        part("taper", polygon(&[(-42.0, -14.0), (43.0, -8.0), (43.0, 8.0), (-42.0, 14.0)]), &[], 10.0),
        part("tongue", polygon(&[(-40.0, -11.0), (22.0, -11.0), (22.0, -6.0), (40.0, -6.0), (40.0, 6.0), (22.0, 6.0), (22.0, 11.0), (-40.0, 11.0)]), &[], 8.0),
        part("fork", polygon(&[(-38.0, -13.0), (38.0, -13.0), (38.0, -4.0), (24.0, -4.0), (24.0, 4.0), (38.0, 4.0), (38.0, 13.0), (-38.0, 13.0)]), &[], 7.0),
        part("side-lug", polygon(&[(-42.0, -10.0), (26.0, -10.0), (26.0, -19.0), (37.0, -19.0), (37.0, -10.0), (42.0, -10.0), (42.0, 10.0), (-42.0, 10.0)]), &[], 9.0),
        part("chamfer", polygon(&[(-40.0, -12.0), (32.0, -12.0), (40.0, -4.0), (40.0, 4.0), (32.0, 12.0), (-40.0, 12.0)]), &[], 11.0),
        part("two-holes", polygon(&[(-44.0, -12.0), (44.0, -12.0), (44.0, 12.0), (-44.0, 12.0)]), &[(34.0, 4.0, 4.0), (20.0, -5.0, 3.0)], 7.0),
        part("one-hole", polygon(&[(-40.0, -11.0), (40.0, -11.0), (40.0, 11.0), (-40.0, 11.0)]), &[(27.0, 0.0, 3.5)], 8.0),
        part("off-centre-hole", polygon(&[(-42.0, -13.0), (42.0, -13.0), (42.0, 13.0), (-42.0, 13.0)]), &[(9.0, 4.0, 4.0)], 9.0),
        part("two-radii", two_radii, &[], 8.0),
        part("corner-notch", polygon(&[(-41.0, -12.0), (37.0, -12.0), (37.0, -8.0), (41.0, -8.0), (41.0, 12.0), (-41.0, 12.0)]), &[], 10.0),
    ]
}

fn inside(outline: &[Vec2], p: Vec2) -> bool {
    let mut odd = false;
    for (k, a) in outline.iter().enumerate() {
        let b = outline[(k + 1) % outline.len()];
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            odd = !odd;
        }
    }
    odd
}

/// A round mark on a face: a boss on top, a recess underneath.
struct Mark {
    centre: Vec2,
    radius: f32,
    /// Height of the boss, or depth of the recess.
    step: f32,
}

/// `count` marks clear of the outline, the holes and each other.
fn marks(part: &Part, count: usize, rng: &mut Rng) -> Vec<Mark> {
    let (low, high) = part.outline.iter().fold((Vec2::MAX, Vec2::MIN), |(l, h), p| (l.min(*p), h.max(*p)));
    let mut out: Vec<Mark> = Vec::new();
    while out.len() < count {
        let (radius, step) = (2.5 + 2.0 * rng.unit(), 0.8 + 1.2 * rng.unit());
        let centre = low + (high - low) * Vec2::new(rng.unit(), rng.unit());
        let clear = (0..24).all(|k| inside(&part.outline, centre + Vec2::from_angle(TAU * k as f32 / 24.0) * (radius + 1.0)))
            && part.holes.iter().all(|&(c, r)| centre.distance(c) > radius + r + 1.0)
            && out.iter().all(|m| centre.distance(m.centre) > radius + m.radius + 2.0);
        if clear {
            out.push(Mark { centre, radius, step });
        }
    }
    out
}

/// Surface samples of the part standing on z = 0. The two faces carry different marks: without
/// them a flat part with a mirrored outline is exactly the same turned over, and no placement
/// would be the right one.
fn surface(part: &Part, rng: &mut Rng, density: f32) -> Vec<Oriented> {
    let faces = [(part.height, 1.0, marks(part, 2, rng)), (0.0, -1.0, marks(part, 1, rng))];
    let (low, high) = part.outline.iter().fold((Vec2::MAX, Vec2::MIN), |(l, h), p| (l.min(*p), h.max(*p)));
    let size = high - low;
    let mut out = Vec::new();
    for (z, up, marks) in &faces {
        for _ in 0..(size.x * size.y * density) as usize {
            let p = low + size * Vec2::new(rng.unit(), rng.unit());
            if inside(&part.outline, p) && part.holes.iter().all(|&(c, r)| p.distance(c) > r) {
                // Out of the face on top (a boss), into the part underneath (a recess).
                let step = marks.iter().find(|m| p.distance(m.centre) < m.radius).map_or(0.0, |m| m.step);
                out.push((p.extend(z + step), Vec3::Z * *up));
            }
        }
        for m in marks {
            for _ in 0..(TAU * m.radius * m.step * density) as usize {
                let d = Vec2::from_angle(TAU * rng.unit());
                // A boss's wall faces out, a recess's faces its middle.
                out.push(((m.centre + d * m.radius).extend(z + m.step * rng.unit()), d.extend(0.0) * *up));
            }
        }
    }
    for (k, &a) in part.outline.iter().enumerate() {
        let b = part.outline[(k + 1) % part.outline.len()];
        let along = b - a;
        let normal = Vec2::new(along.y, -along.x).normalize_or_zero().extend(0.0);
        for _ in 0..(along.length() * part.height * density).ceil() as usize {
            out.push(((a + along * rng.unit()).extend(part.height * rng.unit()), normal));
        }
    }
    for &(c, r) in &part.holes {
        for _ in 0..(TAU * r * part.height * density) as usize {
            let d = Vec2::from_angle(TAU * rng.unit());
            out.push(((c + d * r).extend(part.height * rng.unit()), -d.extend(0.0)));
        }
    }
    out
}

pub fn scene(id: usize) -> EndScene {
    record(id, false, |_| {})
}

pub fn record(id: usize, dense: bool, mut capture: impl FnMut(Capture<'_>)) -> EndScene {
    let part = parts().swap_remove(id);
    let mut rng = Rng::new(SEED + 100 * id as u64);
    // Marks are drawn before sampling. The denser control keeps them and every
    // alignment input identical, including the RNG state for the crop and cameras.
    let detailed = dense.then(|| surface(&part, &mut rng.clone(), 64.));
    let object = surface(&part, &mut rng, 4.);
    let (low, high) = part.outline.iter().fold((f32::MAX, f32::MIN), |(l, h), p| (l.min(p.x), h.max(p.x)));
    let noise = [0.02, 0.05, 0.09][id % 3];
    let table = id % 4 != 3;
    let missing = 0.10 + 0.25 * rng.unit();
    let cut_pass = rng.below(2);
    let cut_end = if rng.below(2) == 0 { 1.0 } else { -1.0 };
    // Turned over about the long axis or about the short one, then put down somewhere else.
    let flip = if rng.below(2) == 0 { Quat::from_rotation_x(PI) } else { Quat::from_rotation_y(PI) };
    let yaw = Quat::from_rotation_z(TAU * rng.unit());
    let lift = Vec3::Z * part.height;
    let over = rigid(yaw * flip, yaw * lift + Vec3::new(30.0 * rng.normal(), 30.0 * rng.normal(), 0.0));
    let placed = [Transform::default(), over];
    // The second scan has a frame of its own.
    let frame = rigid(
        Quat::from_rotation_x(rng.unit() - 0.5) * Quat::from_rotation_z(TAU * rng.unit()),
        Vec3::new(40.0 * rng.normal(), 30.0 * rng.normal(), 10.0 * rng.normal()),
    );
    let frames = [Transform::default(), frame];
    let passes = std::array::from_fn(|k| {
        let centre = placed[k].transform_point3(Vec3::Z * 0.5 * part.height);
        let start = TAU * rng.unit();
        let mut cameras = synthetic::ring(centre, 0.48, start, start + TAU * 7.0 / 8.0, 8, 220.0);
        cameras.push(synthetic::look_at(centre, start, 1.3, 220.0));
        capture(Capture { surface: detailed.as_ref().unwrap_or(&object), placement: placed[k], cameras: &cameras, pass_from_table: frames[k], noise });
        let mut pass = synthetic::pass(&object, &placed[k], &cameras, noise, 0.67, rng.next_u64());
        if k == cut_pass {
            let back = placed[k].inverse();
            let keep = |p: Vec3| {
                let x = back.transform_point3(p).x;
                if cut_end > 0.0 { x <= high - missing * (high - low) } else { x >= low + missing * (high - low) }
            };
            pass.points.retain(|(p, _)| keep(*p));
        }
        for (_, n) in &mut pass.points {
            *n = (*n + Vec3::new(rng.normal(), rng.normal(), rng.normal()) * 0.025).normalize();
        }
        if table {
            pass.support = Some(Plane::through(Vec3::ZERO, Vec3::Z));
        }
        moved(&pass, &frames[k])
    });
    // part -> frame k is frames[k] * placed[k].
    let in_frame: [Transform; 2] = std::array::from_fn(|k| compose(&frames[k], &placed[k]));
    let truth = compose(&in_frame[0], &in_frame[1].inverse());
    EndScene { name: part.name, nearly_symmetric: id >= 8, missing, cut_pass, passes, truth }
}

fn compose(a: &Transform, b: &Transform) -> Transform {
    rigid(a.rotation * b.rotation, a.rotation * b.translation + a.translation)
}

pub const COUNT: usize = 12;
