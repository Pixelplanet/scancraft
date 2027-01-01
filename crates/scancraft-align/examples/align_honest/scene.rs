//! Passes of small parts on a table. The scanner samples the surfaces afresh on every pass.
use std::f32::consts::{PI, TAU};

use glam::{Quat, Vec2, Vec3};
use scancraft_align::{cloud::Rng, quality::moved, rigid, synthetic, Agreement, Oriented, PassCloud, Plane};
use scancraft_core::Transform;

const PARTS: [&str; 10] = [
    "tray",
    "drain",
    "box",
    "plate",
    "bar",
    "bracket",
    "disc",
    "mug",
    "plain-tray",
    "plain-cup",
];

pub struct Scene {
    pub part: &'static str,
    pub noise: f32,
    pub views: bool,
    pub table: bool,
    pub crop: f32,
    pub passes: Vec<PassCloud>,
    pub truth: Vec<Transform>,
}

/// Still in table coordinates, before any crop or removal of the original views.
/// The callback can render depth without changing the inputs to the alignment sweep.
pub struct Capture<'a> {
    pub surface: &'a [Oriented],
    pub placement: Transform,
    pub cameras: &'a [Transform],
    pub pass_from_table: Transform,
    pub noise: f32,
}

struct Surface {
    points: Vec<Oriented>,
    rng: Rng,
}

impl Surface {
    fn patch(&mut self, area: f32, point: impl Fn(f32, f32) -> Oriented) {
        for _ in 0..(area / 0.25) as usize {
            self.points.push(point(self.rng.unit(), self.rng.unit()));
        }
    }

    fn rect(&mut self, x: f32, y: f32, z: f32) {
        self.patch(4.0 * x * y, |u, v| {
            (Vec3::new(x * (2.0 * u - 1.0), y * (2.0 * v - 1.0), z), Vec3::Z)
        });
    }

    fn walls(&mut self, x: f32, y: f32, z: f32, h: f32, sign: f32) {
        for s in [-1., 1.] {
            self.patch(2. * y * h, |u, v| {
                (Vec3::new(s * x, y * (2. * u - 1.), z + h * v), Vec3::X * s * sign)
            });
            self.patch(2. * x * h, |u, v| {
                (Vec3::new(x * (2. * u - 1.), s * y, z + h * v), Vec3::Y * s * sign)
            });
        }
    }

    fn cylinder(&mut self, center: Vec3, radius: f32, h: f32, sign: f32) {
        self.patch(TAU * radius * h, |u, v| {
            let n = Vec2::from_angle(TAU * u).extend(0.);
            (center + n * radius + Vec3::Z * (v * h), n * sign)
        });
    }

    fn part(&mut self, kind: &str, x: f32, y: f32, r: f32, height: f32) {
        let mark = Vec3::new(0.37 * x, -0.27 * y, 0.);
        let hole = matches!(kind, "drain" | "box" | "bracket");
        let round = matches!(kind, "disc" | "mug" | "plain-cup");
        let rim = match kind {
            "tray" | "drain" | "plain-tray" => 7.,
            "mug" | "plain-cup" => 31.,
            _ => 0.,
        };
        let base = match kind {
            "box" => 18.,
            "bar" => 10.,
            _ => 4.,
        };
        self.rect(x, y, base);
        self.points.retain(|(p, _)| {
            (!round || p.truncate().length() < x - if rim > 0. { 3. } else { 0. })
                && (!hole || (*p - mark).truncate().length() > r)
                && (kind != "bracket" || p.y < y - 4.)
        });
        if hole {
            self.cylinder(mark, r, base, -1.);
        } else if !kind.starts_with("plain") && kind != "mug" {
            for (p, _) in &mut self.points {
                if (*p - mark).truncate().length() < r {
                    p.z += height;
                }
            }
            self.cylinder(mark + Vec3::Z * base, r, height, 1.);
        }
        if round {
            self.cylinder(Vec3::ZERO, x, base + rim, 1.);
            if rim > 0. {
                self.cylinder(Vec3::Z * base, x - 3., rim, -1.);
                self.patch(TAU * (x - 1.5) * 3., |u, v| {
                    ((Vec2::from_angle(TAU * u) * (x - 3. * v)).extend(base + rim), Vec3::Z)
                });
            }
            if kind == "mug" {
                // A semicircular handle on the right.
                self.patch(PI * 11. * TAU * 2.5, |u, v| {
                    let axis = Quat::from_rotation_y(PI * u) * Vec3::Z;
                    let normal = axis * (TAU * v).cos() + Vec3::Y * (TAU * v).sin();
                    (Vec3::new(x, 0., 18.) + axis * 11. + normal * 2.5, normal)
                });
            }
        } else {
            self.walls(x, y, 0., base + rim, 1.);
            if rim > 0. {
                self.points.retain(|(p, n)| n.z == 0. || (p.x.abs() < x - 3. && p.y.abs() < y - 3.));
                self.walls(x - 3., y - 3., base, rim, -1.);
                self.rect(x, y, base + rim);
                self.points
                    .retain(|(p, _)| p.z < base + rim || p.x.abs() > x - 3. || p.y.abs() > y - 3.);
            }
            if kind == "bracket" {
                let mut upright = Surface {
                    points: vec![],
                    rng: Rng::new(self.rng.next_u64()),
                };
                upright.walls(x, 2., base, 20., 1.);
                upright.rect(x, 2., base + 20.);
                self.points
                    .extend(upright.points.into_iter().map(|(p, n)| (p + Vec3::Y * (y - 2.), n)));
            }
        }
    }
}

impl Scene {
    pub fn new(id: usize, held: bool) -> Self {
        Self::record(id, held, false, |_| {})
    }

    pub fn record(id: usize, held: bool, dense: bool, mut capture: impl FnMut(Capture<'_>)) -> Self {
        let mut rng = Rng::new(20261229 + id as u64 + if held { 10000 } else { 0 });
        let part = PARTS[id % PARTS.len()];
        let block = id / PARTS.len();
        let count = if block % 3 == 2 { 3 } else { 2 };
        let noise = [0.02, 0.05, 0.09, 0.15][(block + id % 10) % 4];
        let views = rng.below(2) == 0;
        let table = rng.below(3) == 0;
        let crop = [1.1, 1.1, 0.86, 0.6, 0.32][rng.below(5)];
        let (x, y) = match part {
            "bar" => (38., 9.),
            "mug" | "plain-cup" => (17., 17.),
            "disc" => (25., 25.),
            _ => (26. + rng.unit() * 7., 17. + rng.unit() * 6.),
        };
        let r = 1.8 + 3.2 * rng.unit();
        let height = 0.3 + 2.2 * rng.unit();
        let (mut passes, mut truth) = (vec![], vec![]);
        for k in 0..count {
            let mut s = Surface {
                points: vec![],
                rng: Rng::new(rng.next_u64()),
            };
            s.part(part, x, y, r, height);
            if table {
                let side = if rng.below(2) == 0 { 1. } else { -1. };
                let offset = x * (rng.unit() - 0.5);
                s.patch(24. * 10., |u, v| {
                    (Vec3::new(offset + 24. * (u - 0.5), side * (y + 10. * v), 0.), Vec3::Z)
                });
            }
            let a = TAU * rng.unit();
            let arc = 2.6 + 3.1 * rng.unit();
            let mut cameras = synthetic::ring(Vec3::Z * 6., 0.48, a, a + arc, 5, 220.);
            cameras.push(synthetic::look_at(Vec3::ZERO, a, 1.3, 220.));
            let mut pass = synthetic::pass(&s.points, &Transform::default(), &cameras, noise, 0.67, rng.next_u64());
            // Miss one end, sometimes the opposite end too. Pass three sees across the join. The cut
            // comes after the scan: the cameras must not look through the part that is missing. The
            // whole part stays whole, a mug's handle included.
            if crop < 1. && (k == 0 || k == 1 && block.is_multiple_of(2)) {
                let sign = if k == 0 { 1. } else { -1. };
                pass.points.retain(|(p, _)| sign * p.x <= crop * x || table && p.y.abs() > y + 0.5);
            }
            for (_, n) in &mut pass.points {
                *n = (*n + Vec3::new(rng.normal(), rng.normal(), rng.normal()) * 0.025).normalize();
            }
            if !views {
                pass.views.clear();
            }
            if table {
                pass.support = Some(Plane::through(Vec3::ZERO, Vec3::Z));
            }
            let t = if k == 0 {
                Transform::default()
            } else {
                rigid(
                    Quat::from_rotation_x(rng.unit() - 0.5) * Quat::from_rotation_z(TAU * rng.unit()),
                    Vec3::new(40. * rng.normal(), 30. * rng.normal(), 10. * rng.normal()),
                )
            };
            // Control for the finite radius used by the depth renderer. Add independent
            // samples of exactly the same part, leaving the alignment cloud untouched.
            let mut extra = Vec::new();
            if dense {
                extra.extend_from_slice(&s.points);
                let mut sampler = s.rng.clone();
                for _ in 1..16 {
                    let mut layer = Surface { points: vec![], rng: Rng::new(sampler.next_u64()) };
                    layer.part(part, x, y, r, height);
                    extra.extend(layer.points);
                }
            }
            capture(Capture {
                surface: if dense { &extra } else { &s.points },
                placement: Transform::default(),
                cameras: &cameras,
                pass_from_table: t,
                noise,
            });
            passes.push(moved(&pass, &t));
            truth.push(t.inverse());
        }
        Self {
            part,
            noise,
            views,
            table,
            crop,
            passes,
            truth,
        }
    }

    // The plain tray is unchanged by a half turn. The plain cup has no preferred yaw.
    pub fn error(&self, k: usize, pose: &Transform) -> Agreement {
        let truth = self.truth[k];
        let relative = pose.rotation * truth.rotation.inverse();
        let x = relative * Vec3::X;
        let angle = match self.part {
            "plain-tray" if x.x < 0. => PI,
            "plain-cup" => x.y.atan2(x.x),
            _ => 0.,
        };
        let turn = Quat::from_rotation_z(angle);
        let target = rigid(turn * truth.rotation, turn * truth.translation);
        Agreement::between(pose, &target, &scancraft_align::probe(&self.passes[k].points, 4000))
    }
}
