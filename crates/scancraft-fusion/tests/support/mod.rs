//! Test support for the setup-removal proof: synthetic scanning setups (table, marker blocks,
//! fixture) and parts, rendered by raycasting with exact per-point truth (which shape each point
//! lies on), plus the metrics the targets are measured with.
//!
//! Everything is in millimetres, z up, table top at z = 0. A pass is rendered in the setup frame
//! and then moved by a known offset (rotation + translation); the truth correction is the inverse.

#![allow(dead_code)]

use glam::{Quat, Vec3};
use scancraft_fusion::{remove_setup, SetupConfig, SetupRemoval};
use std::collections::HashMap;

/// Deterministic random numbers (LCG + Box-Muller).
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.max(1))
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        self.0
    }

    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f32 {
        ((self.next_u64() >> 40) as f32) / ((1u64 << 24) as f32)
    }

    /// Standard normal.
    pub fn gaussian(&mut self) -> f32 {
        let u1 = self.uniform().max(1e-7);
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f32::consts::PI * u2).cos()
    }
}

/// A solid the raycast renderer can hit.
#[derive(Clone, Copy, Debug)]
pub enum Shape {
    Box { min: Vec3, max: Vec3 },
    Sphere { c: Vec3, r: f32 },
    /// Upper half (z >= c.z) of a sphere: a dome standing on a plane through its centre.
    Dome { c: Vec3, r: f32 },
    Cyl { a: Vec3, b: Vec3, r: f32 },
}

pub fn bx(min: Vec3, max: Vec3) -> Shape {
    Shape::Box {
        min: min.min(max),
        max: min.max(max),
    }
}

#[derive(Clone, Copy)]
pub struct Hit {
    pub t: f32,
    pub n: Vec3,
}

impl Shape {
    /// Nearest positive intersection of the ray `(ro, rd)` (rd unit) with the solid.
    pub fn intersect(&self, ro: Vec3, rd: Vec3) -> Option<Hit> {
        match *self {
            Shape::Box { min, max } => {
                let mut tmin = f32::NEG_INFINITY;
                let mut tmax = f32::INFINITY;
                let mut n = Vec3::ZERO;
                for axis in 0..3 {
                    let (o, d, lo, hi) = (ro[axis], rd[axis], min[axis], max[axis]);
                    if d.abs() < 1e-12 {
                        if o < lo || o > hi {
                            return None;
                        }
                        continue;
                    }
                    let mut t1 = (lo - o) / d;
                    let mut t2 = (hi - o) / d;
                    let mut sign = -1.0f32;
                    if t1 > t2 {
                        std::mem::swap(&mut t1, &mut t2);
                        sign = 1.0;
                    }
                    if t1 > tmin {
                        tmin = t1;
                        n = Vec3::ZERO;
                        n[axis] = sign;
                    }
                    tmax = tmax.min(t2);
                    if tmin > tmax {
                        return None;
                    }
                }
                if tmax < 1e-6 {
                    return None;
                }
                if tmin > 1e-6 {
                    Some(Hit { t: tmin, n })
                } else {
                    // The origin is inside the box: the exit face. Its normal is the axis that
                    // produced tmax (recomputed here, since the loop only tracked the entry).
                    let mut t_exit = f32::NEG_INFINITY;
                    let mut n_exit = Vec3::ZERO;
                    for axis in 0..3 {
                        let (o, d, lo, hi) = (ro[axis], rd[axis], min[axis], max[axis]);
                        if d.abs() < 1e-12 {
                            continue;
                        }
                        let t2 = if d > 0.0 { (hi - o) / d } else { (lo - o) / d };
                        if t2 > t_exit {
                            t_exit = t2;
                            n_exit = Vec3::ZERO;
                            n_exit[axis] = if d > 0.0 { 1.0 } else { -1.0 };
                        }
                    }
                    Some(Hit { t: t_exit, n: n_exit })
                }
            }
            Shape::Sphere { c, r } => {
                let oc = ro - c;
                let b = oc.dot(rd);
                let cc = oc.dot(oc) - r * r;
                let disc = b * b - cc;
                if disc < 0.0 {
                    return None;
                }
                let sq = disc.sqrt();
                let mut t = -b - sq;
                if t < 1e-6 {
                    t = -b + sq;
                    if t < 1e-6 {
                        return None;
                    }
                }
                let p = ro + rd * t;
                Some(Hit {
                    t,
                    n: (p - c) / r,
                })
            }
            Shape::Dome { c, r } => {
                let oc = ro - c;
                let b = oc.dot(rd);
                let cc = oc.dot(oc) - r * r;
                let disc = b * b - cc;
                let mut best: Option<Hit> = None;
                if disc >= 0.0 {
                    let sq = disc.sqrt();
                    for t in [-b - sq, -b + sq] {
                        if t < 1e-6 {
                            continue;
                        }
                        let p = ro + rd * t;
                        if p.z >= c.z - 1e-4 {
                            let n = (p - c) / r;
                            if best.map(|h| t < h.t).unwrap_or(true) {
                                best = Some(Hit { t, n });
                            }
                        }
                    }
                }
                // The flat base (z = c.z, radius r), facing down.
                if rd.z.abs() > 1e-12 {
                    let t = (c.z - ro.z) / rd.z;
                    if t > 1e-6 {
                        let p = ro + rd * t;
                        let d = p - c;
                        if d.x * d.x + d.y * d.y <= r * r && best.map(|h| t < h.t).unwrap_or(true) {
                            best = Some(Hit { t, n: Vec3::new(0.0, 0.0, -1.0) });
                        }
                    }
                }
                best
            }
            Shape::Cyl { a, b, r } => {
                let axis = b - a;
                let len = axis.length();
                let w = axis / len;
                let u = w.any_orthonormal_vector();
                let v = w.cross(u);
                let rel = ro - a;
                let ro_l = Vec3::new(rel.dot(u), rel.dot(v), rel.dot(w));
                let rd_l = Vec3::new(rd.dot(u), rd.dot(v), rd.dot(w));
                let mut best: Option<Hit> = None;
                let mut offer = |t: f32, n: Vec3| {
                    if t > 1e-6 && best.map(|h| t < h.t).unwrap_or(true) {
                        best = Some(Hit { t, n });
                    }
                };
                let qa = rd_l.x * rd_l.x + rd_l.y * rd_l.y;
                if qa > 1e-12 {
                    let qb = 2.0 * (ro_l.x * rd_l.x + ro_l.y * rd_l.y);
                    let qc = ro_l.x * ro_l.x + ro_l.y * ro_l.y - r * r;
                    let disc = qb * qb - 4.0 * qa * qc;
                    if disc >= 0.0 {
                        let sq = disc.sqrt();
                        for t in [(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)] {
                            let z = ro_l.z + t * rd_l.z;
                            if z >= 0.0 && z <= len {
                                let p = ro + rd * t;
                                let radial = (p - a) - w * (p - a).dot(w);
                                if radial.length_squared() > 1e-12 {
                                    offer(t, radial.normalize());
                                }
                            }
                        }
                    }
                }
                if rd_l.z.abs() > 1e-12 {
                    for (zc, cn) in [(0.0f32, -w), (len, w)] {
                        let t = (zc - ro_l.z) / rd_l.z;
                        let x = ro_l.x + t * rd_l.x;
                        let y = ro_l.y + t * rd_l.y;
                        if x * x + y * y <= r * r {
                            // The cap's outward normal opposes the ray at an entry hit and
                            // follows it at an exit hit (origin inside the cylinder).
                            let n = if rd.dot(cn) > 0.0 { -cn } else { cn };
                            offer(t, n);
                        }
                    }
                }
                best
            }
        }
    }
}

/// Which shape a point lies on.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Table,
    Block(usize),
    Fixture,
    Part,
    /// Setup geometry seen only from a pass-only view, never from the recording views.
    Unrecorded,
}
#[derive(Clone)]
pub struct Scene {
    pub shapes: Vec<(Shape, Kind)>,
}

/// The marker blocks: centres and half sizes (14 x 10 x 6 mm).
pub const BLOCKS: [(f32, f32); 3] = [(-28.0, -24.0), (26.0, -24.0), (0.0, 30.0)];

/// The empty scanning setup: table 160 x 140 (top z = 0), three marker blocks, an L fixture at
/// the +y edge (plate y in [50, 54], z in [0, 40]; foot y in [54, 66], z in [0, 4]).
pub fn setup_scene() -> Scene {
    let mut s = Scene { shapes: Vec::new() };
    s.shapes.push((
        bx(Vec3::new(-80.0, -70.0, -12.0), Vec3::new(80.0, 70.0, 0.0)),
        Kind::Table,
    ));
    for (i, &(x, y)) in BLOCKS.iter().enumerate() {
        s.shapes.push((
            bx(Vec3::new(x - 7.0, y - 5.0, 0.0), Vec3::new(x + 7.0, y + 5.0, 6.0)),
            Kind::Block(i),
        ));
    }
    add_fixture(&mut s, 1.0, 0.0);
    s
}

/// The fixture, mirrored to -y when `side` is -1 and shifted by `dx` in x.
pub fn add_fixture(s: &mut Scene, side: f32, dx: f32) {
    let plate = bx(
        Vec3::new(-70.0 + dx, 50.0 * side, 0.0),
        Vec3::new(-40.0 + dx, 54.0 * side, 40.0),
    );
    let foot = bx(
        Vec3::new(-70.0 + dx, 54.0 * side, 0.0),
        Vec3::new(-40.0 + dx, 66.0 * side, 4.0),
    );
    s.shapes.push((plate, Kind::Fixture));
    s.shapes.push((foot, Kind::Fixture));
}

/// A setup with marker block `i` shifted by `d` (for the moved-block case).
pub fn setup_scene_with_block_shift(i: usize, d: Vec3) -> Scene {
    let mut s = setup_scene();
    let (shape, kind) = s.shapes[1 + i];
    if let Shape::Box { min, max } = shape {
        s.shapes[1 + i] = (bx(min + d, max + d), kind);
    }
    s
}

/// A wrong setup: fixture mirrored to the other side, blocks shifted 25 mm in x.
pub fn wrong_setup_scene() -> Scene {
    let mut s = Scene { shapes: Vec::new() };
    s.shapes.push((
        bx(Vec3::new(-80.0, -70.0, -12.0), Vec3::new(80.0, 70.0, 0.0)),
        Kind::Table,
    ));
    for (i, &(x, y)) in BLOCKS.iter().enumerate() {
        s.shapes.push((
            bx(
                Vec3::new(x - 7.0 + 25.0, y - 5.0, 0.0),
                Vec3::new(x + 7.0 + 25.0, y + 5.0, 6.0),
            ),
            Kind::Block(i),
        ));
    }
    add_fixture(&mut s, -1.0, 0.0);
    s
}

/// The parts of the proof.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Part {
    Box,
    Plate,
    CylinderLying,
    Dome,
    Bracket,
    TouchingFixture,
}

pub const PARTS: [Part; 6] = [
    Part::Box,
    Part::Plate,
    Part::CylinderLying,
    Part::Dome,
    Part::Bracket,
    Part::TouchingFixture,
];

impl Part {
    /// Centre of the part on the table (for aiming close-up views).
    pub fn centre(&self) -> Vec3 {
        match self {
            Part::TouchingFixture => Vec3::new(-55.0, 40.0, 0.0),
            _ => Vec3::ZERO,
        }
    }
}

pub fn add_part(s: &mut Scene, part: Part) {
    match part {
        Part::Box => s.shapes.push((
            bx(Vec3::new(-20.0, -15.0, 0.0), Vec3::new(20.0, 15.0, 25.0)),
            Kind::Part,
        )),
        Part::Plate => s.shapes.push((
            bx(Vec3::new(-25.0, -15.0, 0.0), Vec3::new(25.0, 15.0, 3.0)),
            Kind::Part,
        )),
        Part::CylinderLying => s.shapes.push((
            Shape::Cyl {
                a: Vec3::new(-25.0, 0.0, 10.0),
                b: Vec3::new(25.0, 0.0, 10.0),
                r: 10.0,
            },
            Kind::Part,
        )),
        // A dome: the upper half of a sphere standing on the table (the renderer has no CSG,
        // so the lower half is left out rather than rendered through the table).
        Part::Dome => s.shapes.push((
            Shape::Dome {
                c: Vec3::ZERO,
                r: 20.0,
            },
            Kind::Part,
        )),
        Part::Bracket => {
            s.shapes.push((
                bx(Vec3::new(-15.0, -15.0, 0.0), Vec3::new(15.0, -10.0, 35.0)),
                Kind::Part,
            ));
            s.shapes.push((
                bx(Vec3::new(-15.0, -10.0, 0.0), Vec3::new(15.0, 10.0, 5.0)),
                Kind::Part,
            ));
        }
        Part::TouchingFixture => s.shapes.push((
            bx(Vec3::new(-65.0, 30.0, 0.0), Vec3::new(-45.0, 50.0, 20.0)),
            Kind::Part,
        )),
    }
}

/// An orthographic view: rays travel along `d` through an image plane around `centre`.
#[derive(Clone, Copy)]
pub struct View {
    pub d: Vec3,
    pub base: Vec3,
    pub right: Vec3,
    pub up: Vec3,
    pub half_w: f32,
    pub half_h: f32,
}

/// Scanner at azimuth `az_deg` (position direction in xy), elevation `el_deg`, looking at
/// `centre`; the image plane covers `2*half_w` x `2*half_h` mm.
pub fn view(az_deg: f32, el_deg: f32, centre: Vec3, half_w: f32, half_h: f32) -> View {
    let az = az_deg.to_radians();
    let el = el_deg.to_radians();
    let to_scanner = Vec3::new(el.cos() * az.cos(), el.cos() * az.sin(), el.sin());
    let d = -to_scanner;
    let up_world = if d.z.abs() > 0.95 { Vec3::Y } else { Vec3::Z };
    let right = d.cross(up_world).normalize();
    let up = right.cross(d).normalize();
    View {
        d,
        base: centre - d * 500.0,
        right,
        up,
        half_w,
        half_h,
    }
}

/// The views the empty setup is recorded from (all from the -y half: the fixture's +y face, the
/// blocks' +y faces and the table strip behind the fixture are never recorded).
pub fn setup_views() -> Vec<View> {
    vec![
        view(-90.0, 50.0, Vec3::ZERO, 85.0, 75.0),
        view(-90.0, 30.0, Vec3::ZERO, 85.0, 75.0),
        view(-45.0, 45.0, Vec3::ZERO, 85.0, 75.0),
        view(-135.0, 45.0, Vec3::ZERO, 85.0, 75.0),
    ]
}

/// How much of the setup a pass sees.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Vis {
    Full,
    Mid,
    Low,
}

pub fn pass_views(vis: Vis, part: Part) -> Vec<View> {
    let all = setup_views();
    let mut views = match vis {
        // Every recorded view again: the whole recorded setup is seen.
        Vis::Full => all,
        // Two of the four recorded views: about half of the recorded setup.
        Vis::Mid => vec![all[0], all[2]],
        // Two close-up views on the part (directions of two recorded views, smaller images):
        // about a fifth of the recorded setup, with the blocks or the fixture giving the sideways
        // constraints.
        Vis::Low => {
            let c = part.centre();
            [all[0], all[2]]
                .into_iter()
                .map(|v| View {
                    half_w: 30.0,
                    half_h: 30.0,
                    base: c - v.d * 500.0,
                    ..v
                })
                .collect()
        }
    };
    // The pass also looks from the opposite side, which was never recorded. In particular this
    // sees the blocks' +y faces, the fixture's back and the table behind it: real setup geometry
    // with no recorded surface, so the unrecorded-setup metric has a nonempty denominator.
    views.extend(opposite_side_views(vis, part));
    views
}

/// Pass-only views from the +y half. The setup recording deliberately remains `setup_views()`.
fn opposite_side_views(vis: Vis, part: Part) -> Vec<View> {
    let all = [
        view(90.0, 50.0, Vec3::ZERO, 85.0, 75.0),
        view(45.0, 45.0, Vec3::ZERO, 85.0, 75.0),
    ];
    match vis {
        Vis::Full => all.to_vec(),
        Vis::Mid => vec![all[0]],
        Vis::Low => {
            let c = part.centre();
            vec![View {
                half_w: 30.0,
                half_h: 30.0,
                base: c - all[0].d * 500.0,
                ..all[0]
            }]
        }
    }
}

/// A rendered cloud. `points`/`normals` are in the pass frame (after the offset is applied),
/// `truth`/`truth_normals` in the setup frame (before it).
#[derive(Clone)]
pub struct Cloud {
    pub points: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub truth: Vec<Vec3>,
    pub truth_normals: Vec<Vec3>,
    pub kinds: Vec<Kind>,
    /// (view direction bits, pixel) of each point, for projective correspondences.
    pub rays: Vec<([u32; 3], i32, i32)>,
    /// Range of points rendered from each view, for depth-image normal estimation.
    pub view_ranges: Vec<std::ops::Range<usize>>,
}

impl Cloud {
    pub fn len(&self) -> usize {
        self.points.len()
    }
}

/// Render the scene from `views` with sampling pitch `pitch` mm and along-normal noise `noise`
/// mm. Normals are estimated from each view's noisy depth image, as the app and `scancraft-synth`
/// do (a plane fit over the measured neighbours, never across a depth jump, facing the scanner);
/// the exact hit normals are retained only in `truth_normals` for scoring.
pub fn render(scene: &Scene, views: &[View], pitch: f32, noise: f32, rng: &mut Rng) -> Cloud {
    render_jitter(scene, views, pitch, noise, 0.0, rng)
}

/// As [`render`], with each ray's image-plane position jittered by up to `jitter` mm (a real
/// scanner's sampling is not an exact grid) and each hit distance jittered by up to `range_jitter`
/// mm.
pub fn render_jitter(
    scene: &Scene,
    views: &[View],
    pitch: f32,
    noise: f32,
    jitter: f32,
    rng: &mut Rng,
) -> Cloud {
    render_full(scene, views, pitch, noise, jitter, 0.0, rng)
}

/// As [`render_jitter`], with each hit distance also jittered by up to `range_jitter` mm along
/// the ray (independent per cloud: the scanner's range noise is not only along the normal).
pub fn render_full(
    scene: &Scene,
    views: &[View],
    pitch: f32,
    noise: f32,
    jitter: f32,
    range_jitter: f32,
    rng: &mut Rng,
) -> Cloud {
    let mut out = Cloud {
        points: Vec::new(),
        normals: Vec::new(),
        truth: Vec::new(),
        truth_normals: Vec::new(),
        kinds: Vec::new(),
        rays: Vec::new(),
        view_ranges: Vec::new(),
    };
    for v in views.iter() {
        let nw = (v.half_w * 2.0 / pitch).ceil() as i32;
        let nh = (v.half_h * 2.0 / pitch).ceil() as i32;
        let view_start = out.points.len();
        for i in 0..=nw {
            for j in 0..=nh {
                let s = -v.half_w + (i as f32 + 0.5 + jitter * (rng.uniform() - 0.5)) * pitch;
                let t = -v.half_h + (j as f32 + 0.5 + jitter * (rng.uniform() - 0.5)) * pitch;
                let ro = v.base + v.right * s + v.up * t;
                let rd = v.d;
                let mut best: Option<(f32, Vec3, usize)> = None;
                for (si, (shape, _)) in scene.shapes.iter().enumerate() {
                    if let Some(h) = shape.intersect(ro, rd) {
                        if best.map(|(bt, _, _)| h.t < bt).unwrap_or(true) {
                            best = Some((h.t, h.n, si));
                        }
                    }
                }
                if let Some((t, n, si)) = best {
                    // The exact surface point and normal (the truth), then the noisy measurement.
                    let exact = ro + rd * t;
                    let t = t + range_jitter * (rng.uniform() - 0.5);
                    let p = ro + rd * t + n * (noise * rng.gaussian());
                    // Keep the old renderer's random draws so estimated normals change no point.
                    let _normal_noise =
                        Vec3::new(rng.gaussian(), rng.gaussian(), rng.gaussian()) * 0.026;
                    out.points.push(p);
                    out.normals.push(Vec3::ZERO);
                    out.truth.push(exact);
                    out.truth_normals.push(n);
                    out.kinds.push(scene.shapes[si].1);
                    out.rays.push(([v.d.x.to_bits(), v.d.y.to_bits(), v.d.z.to_bits()], i, j));
                }
            }
        }
        out.view_ranges.push(view_start..out.points.len());
    }
    estimate_depth_image_normals(&mut out, views, pitch);
    out
}

/// Estimate normals from the measured points of each view's depth image, as the app and
/// `scancraft-synth` do. Exact hit normals are retained only in `truth_normals` for scoring.
fn estimate_depth_image_normals(cloud: &mut Cloud, views: &[View], pitch: f32) {
    for (v, range) in views.iter().zip(cloud.view_ranges.clone()) {
        let mut image: HashMap<(i32, i32), usize> = HashMap::new();
        for i in range.clone() {
            image.insert((cloud.rays[i].1, cloud.rays[i].2), i);
        }
        for i in range {
            let (ix, iy) = (cloud.rays[i].1, cloud.rays[i].2);
            let p = cloud.points[i];
            // Do not fit across a depth jump, as in scancraft-synth's depth images.
            let jump = 0.8 + 3.0 * pitch;
            let mut win = 1i32;
            let normal = loop {
                let mut pts = Vec::new();
                for dy in -win..=win {
                    for dx in -win..=win {
                        if let Some(&j) = image.get(&(ix + dx, iy + dy)) {
                            let q = cloud.points[j];
                            if (q - p).dot(v.d).abs() <= jump {
                                pts.push(q);
                            }
                        }
                    }
                }
                if pts.len() >= 5 || win >= 3 {
                    break fit_normal(&pts, v.d).unwrap_or(-v.d);
                }
                win += 1;
            };
            cloud.normals[i] = normal;
        }
    }
}

/// Smallest-principal-axis plane normal of measured neighbours, facing the scanner.
fn fit_normal(pts: &[Vec3], ray: Vec3) -> Option<Vec3> {
    if pts.len() < 4 {
        return None;
    }
    let mean = pts.iter().copied().sum::<Vec3>() / pts.len() as f32;
    let mut m = [[0.0f64; 3]; 3];
    for q in pts {
        let d = *q - mean;
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += (d[i] as f64) * (d[j] as f64);
            }
        }
    }
    let mut best = Vec3::ZERO;
    let mut best_value = f64::INFINITY;
    // Symmetric 3x3 Jacobi eigendecomposition; the smallest eigenvalue is the plane normal.
    let mut a = m;
    let mut vecs = [[0.0f64; 3]; 3];
    for i in 0..3 {
        vecs[i][i] = 1.0;
    }
    for _ in 0..32 {
        let (mut p, mut q) = (0, 1);
        let mut largest = 0.0f64;
        for i in 0..3 {
            for j in i + 1..3 {
                if a[i][j].abs() > largest {
                    largest = a[i][j].abs();
                    p = i;
                    q = j;
                }
            }
        }
        if largest < 1e-14 {
            break;
        }
        let theta = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
        let (c, s) = (theta.cos(), theta.sin());
        for k in 0..3 {
            let (akp, akq) = (a[k][p], a[k][q]);
            a[k][p] = c * akp - s * akq;
            a[k][q] = s * akp + c * akq;
        }
        for k in 0..3 {
            let (apk, aqk) = (a[p][k], a[q][k]);
            a[p][k] = c * apk - s * aqk;
            a[q][k] = s * apk + c * aqk;
        }
        for k in 0..3 {
            let (vkp, vkq) = (vecs[k][p], vecs[k][q]);
            vecs[k][p] = c * vkp - s * vkq;
            vecs[k][q] = s * vkp + c * vkq;
        }
    }
    for col in 0..3 {
        if a[col][col] < best_value {
            best_value = a[col][col];
            best = Vec3::new(vecs[0][col] as f32, vecs[1][col] as f32, vecs[2][col] as f32);
        }
    }
    best.try_normalize()
        .map(|n| if n.dot(-ray) < 0.0 { -n } else { n })
}

/// Move a cloud from the setup frame into the pass frame: `p_pass = rot * p + trans`.
pub fn apply_offset(cloud: &mut Cloud, rot: Quat, trans: Vec3) {
    for i in 0..cloud.points.len() {
        cloud.points[i] = rot * cloud.points[i] + trans;
        cloud.normals[i] = rot * cloud.normals[i];
    }
}

/// The offset of a case: translation of `off_mm` along (1, -2, 2), rotation of `off_deg` about
/// (0.3, -0.5, 0.8), both about the origin.
pub fn offset(off_mm: f32, off_deg: f32) -> (Quat, Vec3) {
    let trans = Vec3::new(1.0, -2.0, 2.0).normalize() * off_mm;
    let axis = Vec3::new(0.3, -0.5, 0.8).normalize();
    let rot = if off_deg == 0.0 {
        Quat::IDENTITY
    } else {
        Quat::from_axis_angle(axis, off_deg.to_radians())
    };
    (rot, trans)
}

/// Simple grid for "is there a point within r" queries in the tests.
pub struct PointGrid {
    cell: f32,
    pts: Vec<Vec3>,
    nrm: Vec<Vec3>,
    cells: HashMap<[i32; 3], Vec<u32>>,
}

impl PointGrid {
    pub fn build(pts: &[Vec3], nrm: &[Vec3], cell: f32) -> PointGrid {
        let mut g = PointGrid {
            cell,
            pts: Vec::new(),
            nrm: Vec::new(),
            cells: HashMap::new(),
        };
        for (i, p) in pts.iter().enumerate() {
            if !p.is_finite() {
                continue;
            }
            let at = g.pts.len() as u32;
            g.pts.push(*p);
            g.nrm.push(nrm[i]);
            let key = [
                (p.x / cell).floor() as i32,
                (p.y / cell).floor() as i32,
                (p.z / cell).floor() as i32,
            ];
            g.cells.entry(key).or_default().push(at);
        }
        g
    }

    /// Any point within `r` of `p` (any normal).
    pub fn any_within(&self, p: Vec3, r: f32) -> bool {
        self.any_within_facing(p, Vec3::ZERO, r, -2.0)
    }

    /// The nearest point within `r` of `p`, with its normal.
    pub fn nearest_within(&self, p: Vec3, r: f32) -> Option<(Vec3, Vec3)> {
        let reach = (r / self.cell).ceil() as i32;
        let base = [
            (p.x / self.cell).floor() as i32,
            (p.y / self.cell).floor() as i32,
            (p.z / self.cell).floor() as i32,
        ];
        let r2 = r * r;
        let mut best: Option<(f32, usize)> = None;
        for dx in -reach..=reach {
            for dy in -reach..=reach {
                for dz in -reach..=reach {
                    let key = [base[0] + dx, base[1] + dy, base[2] + dz];
                    if let Some(list) = self.cells.get(&key) {
                        for &i in list {
                            let q = self.pts[i as usize];
                            let d2 = q.distance_squared(p);
                            if d2 <= r2 && best.map(|(b, _)| d2 < b).unwrap_or(true) {
                                best = Some((d2, i as usize));
                            }
                        }
                    }
                }
            }
        }
        best.map(|(_, i)| (self.pts[i], self.nrm[i]))
    }

    /// Any point within `r` of `p` whose normal agrees with `n` by at least `cos`.
    pub fn any_within_facing(&self, p: Vec3, n: Vec3, r: f32, cos: f32) -> bool {
        let reach = (r / self.cell).ceil() as i32;
        let base = [
            (p.x / self.cell).floor() as i32,
            (p.y / self.cell).floor() as i32,
            (p.z / self.cell).floor() as i32,
        ];
        let r2 = r * r;
        for dx in -reach..=reach {
            for dy in -reach..=reach {
                for dz in -reach..=reach {
                    let key = [base[0] + dx, base[1] + dy, base[2] + dz];
                    if let Some(list) = self.cells.get(&key) {
                        for &i in list {
                            let q = self.pts[i as usize];
                            if q.distance_squared(p) <= r2 && self.nrm[i as usize].dot(n) >= cos {
                                return true;
                            }
                        }
                    }
                }
            }
        }
        false
    }
}

/// Rotation angle in degrees, computed in f64 from the vector part. Unlike `2*acos(w)`
/// in f32, this resolves angles around the 0.03 degree correction target.
pub fn rotation_angle_deg(q: Quat) -> f32 {
    let norm = (q.x as f64).hypot(q.y as f64).hypot(q.z as f64).hypot(q.w as f64);
    if norm == 0.0 {
        return 0.0;
    }
    let x = q.x as f64 / norm;
    let y = q.y as f64 / norm;
    let z = q.z as f64 / norm;
    let vector = (x * x + y * y + z * z).sqrt().clamp(0.0, 1.0);
    (2.0 * vector.asin().to_degrees()) as f32
}

/// The measurements of one run against the targets.
#[derive(Default, Clone, Debug)]
pub struct Metrics {
    pub pass_points: usize,
    pub part_far_total: usize,
    pub part_far_removed: usize,
    pub wall_low_total: usize,
    pub wall_low_kept: usize,
    pub rec_total: usize,
    pub rec_removed: usize,
    pub unrec_total: usize,
    pub unrec_kept: usize,
    pub moved_total: usize,
    pub moved_kept: usize,
    pub moved_far_total: usize,
    pub moved_far_kept: usize,
    pub rot_err_deg: f32,
    pub disp_err_max: f32,
    pub disp_err_mean: f32,
    /// New measure (a): along-normal distance of the corrected pass's setup points to the true
    /// setup surface, over the points that were seen. Mean and 95th percentile (mm).
    pub surf_mean: f32,
    pub surf_p95: f32,
    /// New measure (b): the correction error in the directions the data hold. Displacement over
    /// the setup's true points (max, mm) and rotation (deg).
    pub held_disp_max: f32,
    pub held_rot_deg: f32,
    /// How many of the 6 correction directions the data hold, and the expected per-axis error
    /// (rotation x/y/z in deg, translation x/y/z in mm).
    pub held_count: usize,
    pub axis_std: [f32; 6],
    pub visibility: f32,
    pub refused: Option<String>,
    pub removed: usize,
    pub crumbs: usize,
    pub noise_mm: f32,
    pub limit_mm: f32,
}

impl Metrics {
    pub fn part_far_share(&self) -> f32 {
        share(self.part_far_removed, self.part_far_total)
    }
    pub fn wall_low_kept_share(&self) -> f32 {
        share(self.wall_low_kept, self.wall_low_total)
    }
    pub fn rec_share(&self) -> f32 {
        share(self.rec_removed, self.rec_total)
    }
    pub fn unrec_kept_share(&self) -> f32 {
        share(self.unrec_kept, self.unrec_total)
    }
    pub fn moved_kept_share(&self) -> f32 {
        share(self.moved_kept, self.moved_total)
    }

    /// Share of the moved block's points far from any recorded setup surface that were kept.
    pub fn moved_far_kept_share(&self) -> f32 {
        share(self.moved_far_kept, self.moved_far_total)
    }
}

fn share(a: usize, b: usize) -> f32 {
    if b == 0 {
        f32::NAN
    } else {
        a as f32 / b as f32
    }
}

pub fn percent(numerator: usize, denominator: usize) -> String {
    if denominator == 0 {
        format!("{numerator}/{denominator} (EMPTY)")
    } else {
        format!(
            "{numerator}/{denominator} ({:.4}%)",
            numerator as f32 / denominator as f32 * 100.0
        )
    }
}

/// Measure a run. `setup_cloud` is the recorded setup (setup frame), `true_rot`/`true_trans` the
/// offset that was applied to the pass, `moved_block` the block index that moved in the pass.
pub fn evaluate(
    cloud: &Cloud,
    setup_cloud: &Cloud,
    removal: &SetupRemoval,
    true_rot: Quat,
    true_trans: Vec3,
    moved_block: Option<usize>,
) -> Metrics {
    let mut m = Metrics {
        pass_points: cloud.len(),
        refused: removal.refused.clone(),
        removed: removal.counts.removed,
        crumbs: removal.counts.crumbs,
        noise_mm: removal.noise_mm,
        limit_mm: removal.limit_mm,
        ..Default::default()
    };
    let setup_grid = PointGrid::build(&setup_cloud.truth, &setup_cloud.truth_normals, 2.0);
    for i in 0..cloud.len() {
        let flagged = removal.removed(i);
        let kind = cloud.kinds[i];
        let tz = cloud.truth[i].z;
        let tnz = cloud.truth_normals[i].z;
        match kind {
            Kind::Part => {
                if tz > 1.0 {
                    m.part_far_total += 1;
                    if flagged {
                        m.part_far_removed += 1;
                    }
                }
                if tz <= 1.0 && tz >= -0.5 && tnz.abs() < 0.5 {
                    m.wall_low_total += 1;
                    if !flagged {
                        m.wall_low_kept += 1;
                    }
                }
            }
            Kind::Block(b) if Some(b) == moved_block => {
                m.moved_total += 1;
                if !flagged {
                    m.moved_kept += 1;
                }
                // The brief's rules remove points that lie on the recorded setup surface; a
                // moved block's bottom face still lies on the recorded table strip and its top
                // face is coplanar with the old block's top where they overlap. Those points are
                // genuinely on the recorded setup, so the meaningful check is on the moved
                // block's points that are NOT near any recorded setup surface.
                let near = setup_grid.any_within(cloud.truth[i], 1.0);
                if !near {
                    m.moved_far_total += 1;
                    if !flagged {
                        m.moved_far_kept += 1;
                    }
                }
            }
            Kind::Unrecorded => {
                m.unrec_total += 1;
                if !flagged {
                    m.unrec_kept += 1;
                }
            }
            _ => {
                // The point was visible from a recording view. It still has to lie near the
                // recorded cloud: an opposite face at the same pixel can be several mm away.
                let near = setup_grid.any_within(cloud.truth[i], 2.0);
                if near {
                    m.rec_total += 1;
                    if flagged {
                        m.rec_removed += 1;
                    }
                } else {
                    m.unrec_total += 1;
                    if !flagged {
                        m.unrec_kept += 1;
                    }
                }
            }
        }
    }
    // Visibility: share of the setup cloud with a pass point near it.
    let pass_grid = PointGrid::build(&cloud.truth, &cloud.truth_normals, 1.5);
    let mut seen = 0usize;
    let mut total = 0usize;
    for (i, p) in setup_cloud.truth.iter().enumerate() {
        if i % 7 != 0 {
            continue;
        }
        total += 1;
        if pass_grid.any_within_facing(*p, setup_cloud.truth_normals[i], 1.5, 0.3) {
            seen += 1;
        }
    }
    m.visibility = share(seen, total);
    // Correction error, measured by where the found correction puts known setup points.
    if let Some(c) = removal.correction {
        let q = c.rotation * true_rot;
        m.rot_err_deg = rotation_angle_deg(q);
        let mut sum = 0.0f32;
        let mut n = 0usize;
        for (i, p) in setup_cloud.truth.iter().enumerate() {
            if i % 13 != 0 {
                continue;
            }
            let p_pass = true_rot * *p + true_trans;
            let est = c.apply(p_pass);
            let e = est.distance(*p);
            m.disp_err_max = m.disp_err_max.max(e);
            sum += e;
            n += 1;
        }
        if n > 0 {
            m.disp_err_mean = sum / n as f32;
        }

        // New measure (a): along-normal distance of the corrected pass's setup points to the
        // true setup surface, over the points that were seen. Measured on the exact truth
        // points (where the correction puts the pass's true setup points), not on the noisy
        // measurements: the per-point scanner noise (up to 0.15 mm here) would otherwise
        // dominate the distance and hide the correction error the target is about.
        let truth_grid = PointGrid::build(&setup_cloud.truth, &setup_cloud.truth_normals, 2.0);
        let mut dists: Vec<f32> = Vec::new();
        for i in 0..cloud.len() {
            if cloud.kinds[i] == Kind::Part {
                continue;
            }
            // Where the correction puts this point's true position: truth is in the setup
            // frame, the pass applied (true_rot, true_trans), the correction undoes it.
            let p_pass = true_rot * cloud.truth[i] + true_trans;
            let corrected = c.apply(p_pass);
            if let Some((q, nq)) = truth_grid.nearest_within(corrected, 3.0) {
                dists.push((corrected - q).dot(nq).abs());
            }
        }
        if !dists.is_empty() {
            dists.sort_by(f32::total_cmp);
            m.surf_mean = dists.iter().sum::<f32>() / dists.len() as f32;
            m.surf_p95 = dists[(dists.len() * 95 / 100).min(dists.len() - 1)];
        } else {
            m.surf_mean = f32::INFINITY;
            m.surf_p95 = f32::INFINITY;
        }

        // New measure (b): the correction error in the directions the data hold. The error
        // transform (found correction after the true one) is linearised about the observability
        // pivot, projected onto the held directions, and measured as a displacement over the
        // setup's true points plus a rotation angle.
        if let Some(obs) = &removal.observability {
            m.held_count = obs.held.len();
            m.axis_std = obs.axis_std;
            // Error transform: p -> R_e p + t_e with R_e = c.rotation * true_rot,
            // t_e = c.rotation * true_trans + c.translation.
            let r_e = c.rotation * true_rot;
            let t_e = c.rotation * true_trans + c.translation;
            let omega = r_e.to_scaled_axis();
            let pivot = obs.pivot;
            let delta = t_e + (r_e * pivot - pivot);
            let scale = obs.scale_mm.max(1e-3);
            let mut xs = [0f64; 6];
            xs[0] = omega.x as f64 * scale as f64;
            xs[1] = omega.y as f64 * scale as f64;
            xs[2] = omega.z as f64 * scale as f64;
            xs[3] = delta.x as f64;
            xs[4] = delta.y as f64;
            xs[5] = delta.z as f64;
            let mut out = [0f64; 6];
            for v in &obs.held {
                let mut dot = 0f64;
                for k in 0..6 {
                    dot += v[k] as f64 * xs[k];
                }
                for k in 0..6 {
                    out[k] += dot * v[k] as f64;
                }
            }
            let omega_h = Vec3::new(
                (out[0] / scale as f64) as f32,
                (out[1] / scale as f64) as f32,
                (out[2] / scale as f64) as f32,
            );
            let delta_h = Vec3::new(out[3] as f32, out[4] as f32, out[5] as f32);
            m.held_rot_deg = omega_h.length().to_degrees();
            let mut worst = 0.0f32;
            for (i, p) in setup_cloud.truth.iter().enumerate() {
                if i % 13 != 0 {
                    continue;
                }
                let e = omega_h.cross(*p - pivot) + delta_h;
                worst = worst.max(e.length());
            }
            m.held_disp_max = worst;
        } else {
            m.held_disp_max = f32::INFINITY;
            m.held_rot_deg = f32::INFINITY;
        }
    } else {
        m.rot_err_deg = f32::INFINITY;
        m.disp_err_max = f32::INFINITY;
        m.disp_err_mean = f32::INFINITY;
        m.surf_mean = f32::INFINITY;
        m.surf_p95 = f32::INFINITY;
        m.held_disp_max = f32::INFINITY;
        m.held_rot_deg = f32::INFINITY;
    }
    m
}

/// One matrix case.
#[derive(Clone, Copy, Debug)]
pub struct CaseSpec {
    pub part: Part,
    pub noise: f32,
    pub off_mm: f32,
    pub off_deg: f32,
    pub vis: Vis,
    pub seed: u64,
}

/// Render setup and pass for a case and run `remove_setup` on them.
pub fn run_case(spec: &CaseSpec) -> (Metrics, SetupRemoval) {
    run_case_with_setup(spec, &setup_scene(), None)
}

/// As [`run_case`], with a chosen setup scene and an optional moved block in the pass scene.
pub fn run_case_with_setup(
    spec: &CaseSpec,
    setup: &Scene,
    moved_block: Option<(usize, Vec3)>,
) -> (Metrics, SetupRemoval) {
    run_case_scenes(spec, setup, setup, moved_block)
}

/// As [`run_case_with_setup`], with different scenes for the setup recording and the pass: the
/// wrong-setup case records the wrong setup but scans the real scene.
pub fn run_case_scenes(
    spec: &CaseSpec,
    record_scene: &Scene,
    pass_base_scene: &Scene,
    moved_block: Option<(usize, Vec3)>,
) -> (Metrics, SetupRemoval) {
    run_case_scenes_with_config(
        spec,
        record_scene,
        pass_base_scene,
        moved_block,
        &SetupConfig::default(),
    )
}

/// As [`run_case_scenes`], with a chosen [`SetupConfig`]: one rendered case runs under two
/// configs for an on/off comparison of a single rule, on identical clouds (same seed).
/// `remove_setup` always receives the estimated depth-image normals, never the truth normals.
pub fn render_case_scenes(
    spec: &CaseSpec,
    record_scene: &Scene,
    pass_base_scene: &Scene,
    moved_block: Option<(usize, Vec3)>,
) -> RenderedCase {
    let mut rng = Rng::new(spec.seed.wrapping_mul(7919).wrapping_add(17));
    // A real scanner does not sample an exact grid: jitter the rays and the range, differently
    // for the setup recording and the pass.
    let setup_cloud = render_full(record_scene, &setup_views(), 0.7, spec.noise, 0.8, 0.0, &mut rng);
    let mut pass_scene = pass_base_scene.clone();
    if let Some((b, d)) = moved_block {
        let (shape, kind) = pass_scene.shapes[1 + b];
        if let Shape::Box { min, max } = shape {
            pass_scene.shapes[1 + b] = (bx(min + d, max + d), kind);
        }
    }
    add_part(&mut pass_scene, spec.part);
    let views = pass_views(spec.vis, spec.part);
    let mut pass_cloud = render_full(&pass_scene, &views, 0.7, spec.noise, 0.8, 0.0, &mut rng);
    let recorded_views = setup_views();
    let coverage_grid = PointGrid::build(&setup_cloud.truth, &setup_cloud.truth_normals, 1.0);
    for i in 0..pass_cloud.len() {
        let ray = pass_cloud.rays[i];
        if pass_cloud.kinds[i] != Kind::Part
            && !recorded_views.iter().any(|v| {
                v.d.x.to_bits() == ray.0[0] && v.d.y.to_bits() == ray.0[1] && v.d.z.to_bits() == ray.0[2]
            })
            && !coverage_grid.any_within_facing(
                pass_cloud.truth[i],
                pass_cloud.truth_normals[i],
                2.0,
                0.9,
            )
        {
            pass_cloud.kinds[i] = Kind::Unrecorded;
        }
    }
    let (rot, trans) = offset(spec.off_mm, spec.off_deg);
    apply_offset(&mut pass_cloud, rot, trans);
    RenderedCase { setup: setup_cloud, pass: pass_cloud, rot, trans }
}

pub struct RenderedCase {
    pub setup: Cloud,
    pub pass: Cloud,
    pub rot: Quat,
    pub trans: Vec3,
}

pub fn run_case_scenes_with_config(
    spec: &CaseSpec,
    record_scene: &Scene,
    pass_base_scene: &Scene,
    moved_block: Option<(usize, Vec3)>,
    cfg: &SetupConfig,
) -> (Metrics, SetupRemoval) {
    let rendered = render_case_scenes(spec, record_scene, pass_base_scene, moved_block);
    let removal = remove_setup(&rendered.pass.points, Some(&rendered.pass.normals), &rendered.setup.points, Some(&rendered.setup.normals), cfg, None);
    let m = evaluate(&rendered.pass, &rendered.setup, &removal, rendered.rot, rendered.trans, moved_block.map(|(b, _)| b));
    (m, removal)
}

/// All matrix cases for one seed.
pub fn matrix_cases(seed: u64) -> Vec<CaseSpec> {
    let mut out = Vec::new();
    for part in PARTS {
        for noise in [0.05f32, 0.15] {
            for (off_mm, off_deg) in [(0.0f32, 0.0f32), (0.3, 0.0), (0.5, 0.2)] {
                for vis in [Vis::Full, Vis::Mid, Vis::Low] {
                    out.push(CaseSpec {
                        part,
                        noise,
                        off_mm,
                        off_deg,
                        vis,
                        seed,
                    });
                }
            }
        }
    }
    out
}

/// The target checks of one case; returns a list of failures (empty when all targets are met).
pub fn check_targets(spec: &CaseSpec, m: &Metrics) -> Vec<String> {
    let mut bad = Vec::new();
    let tag = format!(
        "{:?} noise {} off {}/{} {:?} seed {}",
        spec.part, spec.noise, spec.off_mm, spec.off_deg, spec.vis, spec.seed
    );
    if m.refused.is_some() {
        bad.push(format!("{tag}: refused: {:?}", m.refused));
        return bad;
    }
    if m.part_far_total > 0 && m.part_far_share() > 0.001 {
        bad.push(format!(
            "{tag}: part points >1mm from the table wrongly removed: {} of {} ({:.4} %)",
            m.part_far_removed,
            m.part_far_total,
            m.part_far_share() * 100.0
        ));
    }
    if m.wall_low_total > 0 && m.wall_low_kept_share() < 0.70 {
        bad.push(format!(
            "{tag}: lowest 1mm of side walls kept: {} of {} ({:.1} %)",
            m.wall_low_kept,
            m.wall_low_total,
            m.wall_low_kept_share() * 100.0
        ));
    }
    if m.rec_total > 0 && m.rec_share() < 0.98 {
        bad.push(format!(
            "{tag}: recorded setup removed: {} of {} ({:.2} %)",
            m.rec_removed,
            m.rec_total,
            m.rec_share() * 100.0
        ));
    }
    if m.unrec_total == 0 {
        bad.push(format!("{tag}: no unrecorded setup points to judge"));
    } else if m.unrec_kept_share() < 0.99 {
        bad.push(format!(
            "{tag}: unrecorded setup kept: {} of {} ({:.2} %)",
            m.unrec_kept,
            m.unrec_total,
            m.unrec_kept_share() * 100.0
        ));
    }
    // The correction is judged on the new measures: (a) the corrected pass's setup points
    // against the true setup surface along its normal, over the points that were seen, and
    // (b) the full correction in the directions the data hold. The old full-correction measures
    // stay in the printout beside them.
    if m.surf_mean > 0.05 {
        bad.push(format!(
            "{tag}: surface distance mean {:.4} mm (p95 {:.4})",
            m.surf_mean, m.surf_p95
        ));
    }
    if m.surf_p95 > 0.1 {
        bad.push(format!(
            "{tag}: surface distance p95 {:.4} mm (mean {:.4})",
            m.surf_p95, m.surf_mean
        ));
    }
    if m.held_rot_deg > 0.03 {
        bad.push(format!(
            "{tag}: held-direction rotation error {:.4} deg (held {}/6)",
            m.held_rot_deg, m.held_count
        ));
    }
    if m.held_disp_max > 0.05 {
        bad.push(format!(
            "{tag}: held-direction displacement error max {:.4} mm (held {}/6)",
            m.held_disp_max, m.held_count
        ));
    }
    bad
}

/// True projective correspondences between two renders of the same scene from the same views:
/// points that share (view, pixel) hit the same surface point. Returns (pass point, setup point)
/// pairs in their own frames.
pub fn true_pairs(a: &Cloud, b: &Cloud) -> Vec<(Vec3, Vec3)> {
    let mut map: HashMap<([u32; 3], i32, i32), Vec3> = HashMap::new();
    for i in 0..b.len() {
        map.insert(b.rays[i], b.points[i]);
    }
    let mut out = Vec::new();
    for i in 0..a.len() {
        if let Some(q) = map.get(&a.rays[i]) {
            out.push((a.points[i], *q));
        }
    }
    out
}

/// Least-squares rigid fit (point-to-point Gauss-Newton) of `from` onto `to` pairs.
pub fn lsq_fit(pairs: &[(Vec3, Vec3)]) -> (Quat, Vec3) {
    let mut r = Quat::IDENTITY;
    let mut t = Vec3::ZERO;
    for _ in 0..50 {
        let mut ata = [[0f64; 6]; 6];
        let mut atb = [0f64; 6];
        for (p, q) in pairs {
            let pc = r * *p + t;
            let d = *q - pc;
            for k in 0..3 {
                let e = [Vec3::X, Vec3::Y, Vec3::Z][k];
                let c = pc.cross(e);
                let mut a = [0f64; 6];
                a[0] = c.x as f64;
                a[1] = c.y as f64;
                a[2] = c.z as f64;
                a[3 + k] = 1.0;
                for i2 in 0..6 {
                    atb[i2] += a[i2] * d[k] as f64;
                    for j2 in 0..6 {
                        ata[i2][j2] += a[i2] * a[j2];
                    }
                }
            }
        }
        for i2 in 0..6 {
            ata[i2][i2] += 1e-9;
        }
        let mut a = ata;
        let mut b = atb;
        for col in 0..6 {
            let mut piv = col;
            for rr in (col + 1)..6 {
                if a[rr][col].abs() > a[piv][col].abs() {
                    piv = rr;
                }
            }
            if a[piv][col].abs() < 1e-18 {
                break;
            }
            if piv != col {
                a.swap(piv, col);
                b.swap(piv, col);
            }
            for rr in (col + 1)..6 {
                let f = a[rr][col] / a[col][col];
                for cc in col..6 {
                    a[rr][cc] -= f * a[col][cc];
                }
                b[rr] -= f * b[col];
            }
        }
        let mut x = [0f64; 6];
        for col in (0..6).rev() {
            let mut s2 = b[col];
            for cc in (col + 1)..6 {
                s2 -= a[col][cc] * x[cc];
            }
            x[col] = s2 / a[col][col];
        }
        let omega = Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32);
        let dt = Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32);
        let dq = if omega.length_squared() < 1e-24 {
            Quat::IDENTITY
        } else {
            Quat::from_scaled_axis(omega)
        };
        r = dq * r;
        t = dq * t + dt;
        if omega.length() < 1e-10 && dt.length() < 1e-7 {
            break;
        }
    }
    (r, t)
}

/// Correction error of a fit (r, t) against the true offset (rot, trans), measured by where the
/// fit puts known setup-frame points.
pub fn correction_error(r: Quat, t: Vec3, rot: Quat, trans: Vec3, setup_cloud: &Cloud) -> (f32, f32, f32) {
    let q_err = r * rot;
    let rot_err = rotation_angle_deg(q_err);
    let mut max_e = 0.0f32;
    let mut sum = 0.0f32;
    let mut n = 0usize;
    for (i, p) in setup_cloud.truth.iter().enumerate() {
        if i % 13 != 0 {
            continue;
        }
        let p_pass = rot * *p + trans;
        let est = r * p_pass + t;
        let e = est.distance(*p);
        max_e = max_e.max(e);
        sum += e;
        n += 1;
    }
    (rot_err, max_e, if n > 0 { sum / n as f32 } else { 0.0 })
}



/// The garbage `poison_cloud` wrote into one entry.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Poison {
    /// NaN coordinates: an unusable point, never flagged.
    Nan,
    /// Infinite coordinates: an unusable point, never flagged.
    Infinite,
    /// An exact duplicate of the previous point: a usable point like any other.
    Duplicate,
    /// A zero normal: the point is usable, its normal is not.
    ZeroNormal,
}

/// Poison every `stride`-th entry of a cloud's points and normals with the garbage a real
/// capture can carry: NaN and infinite coordinates (unusable points), exact duplicates of the
/// previous point (a scanner that reports one hit twice), and zero normals. Returns the poisoned
/// indices with what was written, so the caller can check what the run did with each kind. The
/// truth arrays are left untouched: they describe the scene, not the measurement.
pub fn poison_cloud(cloud: &mut Cloud, stride: usize) -> Vec<(usize, Poison)> {
    let mut poisoned = Vec::new();
    let n = cloud.len();
    for i in 0..n {
        if i % stride != 0 {
            continue;
        }
        let kind = match (i / stride) % 4 {
            0 => {
                cloud.points[i] = Vec3::NAN;
                cloud.normals[i] = Vec3::NAN;
                Poison::Nan
            }
            1 => {
                cloud.points[i] = Vec3::new(f32::INFINITY, 0.0, f32::NEG_INFINITY);
                cloud.normals[i] = Vec3::new(f32::INFINITY, 0.0, 0.0);
                Poison::Infinite
            }
            2 => {
                // An exact duplicate of the previous point, normal included.
                if i > 0 {
                    cloud.points[i] = cloud.points[i - 1];
                    cloud.normals[i] = cloud.normals[i - 1];
                }
                Poison::Duplicate
            }
            _ => {
                cloud.normals[i] = Vec3::ZERO;
                Poison::ZeroNormal
            }
        };
        poisoned.push((i, kind));
    }
    poisoned
}
