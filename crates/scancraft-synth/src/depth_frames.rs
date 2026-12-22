//! Single depth frames of a true part, as a tracker gets them, with separate errors: depth noise,
//! pose error, drift, badly placed frames and mixed pixels at depth edges.
//!
//! [`render_true`] casts the rays once; [`apply_errors`] makes the frames of one error setting and
//! seed from them. (`scan.rs` makes finished fused passes instead.)

use glam::{DMat3, DQuat, DVec3, Vec3};
use rayon::prelude::*;
use scancraft_core::{BackProjection, DepthMap, EdgeFilter, PinholeIntrinsics, PointCloud, Transform};

use crate::rng::Rng;
use crate::scan::{march, ray_box, TABLE_MARGIN_MM};
use crate::sdf::Shape;

/// The POP 4's rectified depth camera at its native size.
pub const CAMERA: PinholeIntrinsics = PinholeIntrinsics { fx: 742.28, fy: 742.28, cx: 319.5, cy: 255.5 };
pub const WIDTH: usize = 640;
pub const HEIGHT: usize = 512;
/// mm per raw depth unit.
pub const DEPTH_UNIT_MM: f32 = 0.01;

/// Surface seen flatter than this (cosine) gives no depth.
const MIN_COS: f64 = 0.15;
/// How far the far background lies behind the part's distance, mm.
const FAR_MM: f64 = 150.0;
/// A depth edge without anything measured behind it mixes with something this far back, mm.
const UNSEEN_BEHIND_MM: f64 = 40.0;
/// Depth step between neighbouring pixels that makes an edge, mm.
const EDGE_STEP_MM: f64 = 2.0;
/// Pixels per cell of the correlated part of the noise, and its share of the variance.
const NOISE_CELL_PX: usize = 4;
const NOISE_CORRELATED: f64 = 0.8;
/// Seed of the viewpoints: the same for every error seed, so frames are rendered once.
const VIEW_SEED: u64 = 0x5ca1_ab1e;
/// Speed of the simulated hand, for the frame times.
const HAND_MM_S: f64 = 150.0;
const HAND_DEG_S: f64 = 60.0;
const MIN_FRAME_MS: f64 = 80.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Views {
    /// All round (Fibonacci sphere).
    Both,
    /// The upper half (+z in the part frame).
    OneSide,
}

/// What stands behind the part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Behind {
    /// Rays that miss the part measure nothing.
    Nothing,
    /// A table `gap_mm` below the part ([`table`]). `fused`: scanned like the part; otherwise its
    /// pixels are only measured, as with a cropped or masked scene.
    Plane { gap_mm: f64, fused: bool },
    /// A wall far behind the part from every view: measured, never fused.
    Far,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameSpec {
    /// Viewpoints. The number of frames is `frames * burst`.
    pub frames: usize,
    /// Frames taken per viewpoint while the scanner hardly moves (less than a keyframe step).
    pub burst: usize,
    pub views: Views,
    pub distance_mm: f64,
    /// Turns part and scanner together, so the same measurement meets the world axes (and the
    /// voxel grid) differently.
    pub world_rot: DQuat,
    pub behind: Behind,
    /// Pixels on the near side of a depth edge whose depth is mixed with what is behind.
    pub mixed_edge_px: u32,
}

impl FrameSpec {
    pub fn new(frames: usize, views: Views) -> Self {
        Self { frames, burst: 1, views, distance_mm: 300.0, world_rot: DQuat::IDENTITY, behind: Behind::Nothing, mixed_edge_px: 0 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ErrorSpec {
    /// Depth noise along the ray where the surface is seen squarely, mm (standard deviation).
    pub noise_mm: f64,
    /// The noise grows with `1 / cos^grazing_power` of the viewing angle.
    pub grazing_power: f64,
    /// Pose error per axis: a shift, and a turn about the point the scanner looks at.
    pub pose_mm: f64,
    pub pose_deg: f64,
    /// Slow drift from the first to the last frame, mm (centred, so its mean is zero).
    pub drift_mm: f64,
    /// Share of the frames placed `bad_mm` off in a random direction.
    pub bad_share: f64,
    pub bad_mm: f64,
    pub seed: u64,
}

pub struct TrueFrame {
    /// Depth along the optical axis; 0 = nothing measured.
    pub depth_mm: Vec<f32>,
    /// Cosine between the surface and the ray.
    pub cos: Vec<f32>,
    /// Pixels that are fused; the other measured ones are background.
    pub fused: Vec<bool>,
    /// Sensor to world, without error.
    pub pose: Transform,
    /// The viewpoint this frame belongs to ([`FrameSpec::burst`]).
    pub view: usize,
    pub time_ms: u64,
}

pub struct NoisyFrame {
    pub depth: DepthMap,
    pub fused: Vec<bool>,
    pub pose: Transform,
    pub time_ms: u64,
    pub bad: bool,
}

impl NoisyFrame {
    /// The points of the pixels that are fused (sensor frame), as the app back-projects them.
    pub fn fused_points(&self, edge: Option<EdgeFilter>) -> PointCloud {
        let mut cloud = self.depth.to_point_cloud_with(&BackProjection { min_mm: 100.0, max_mm: 650.0, edge });
        cloud.points.retain(|p| {
            let [x, y, z] = p.position;
            let u = (CAMERA.fx * x / y + CAMERA.cx).round() as usize;
            let v = (CAMERA.cy - CAMERA.fy * z / y).round() as usize;
            self.fused[v * WIDTH + u]
        });
        cloud
    }
}

/// The table of [`Behind::Plane`]: a slab whose top is `gap_mm` below the part's bounds.
pub fn table(bounds: (DVec3, DVec3), gap_mm: f64) -> Shape {
    let (lo, hi) = bounds;
    let half = (hi - lo) / 2.0 + DVec3::splat(TABLE_MARGIN_MM);
    let mid = (lo + hi) / 2.0;
    Shape::Box { center: [mid.x, mid.y, lo.z - gap_mm - 5.0], half: [half.x, half.y, 5.0], round: 0.0 }
}

/// Scanner poses (part frame), ordered as a hand would move over them, with frame times.
fn path(bounds: (DVec3, DVec3), s: &FrameSpec) -> Vec<(DQuat, DVec3, usize, u64)> {
    let centre = (bounds.0 + bounds.1) / 2.0;
    let mut left: Vec<DVec3> = (0..s.frames)
        .map(|i| {
            let t = (i as f64 + 0.5) / s.frames as f64;
            let z = match s.views {
                Views::Both => 1.0 - 2.0 * t,
                Views::OneSide => 1.0 - t,
            };
            let (r, a) = ((1.0 - z * z).sqrt(), i as f64 * 2.399_963_229_728_653);
            DVec3::new(r * a.cos(), r * a.sin(), z)
        })
        .collect();
    let mut order: Vec<DVec3> = Vec::with_capacity(left.len());
    while !left.is_empty() {
        let last = order.last().copied().unwrap_or(DVec3::Z);
        let next = (0..left.len()).max_by(|&a, &b| left[a].dot(last).total_cmp(&left[b].dot(last)).then(b.cmp(&a))).unwrap();
        order.push(left.remove(next));
    }

    let mut out: Vec<(DQuat, DVec3, usize, u64)> = Vec::with_capacity(s.frames * s.burst);
    let mut time = 0.0;
    for (i, dir) in order.into_iter().enumerate() {
        let mut rng = Rng::for_parts(&[VIEW_SEED, i as u64]);
        let eye = centre + dir * (s.distance_mm + rng.range(-20.0, 20.0));
        let aim = centre + DVec3::new(rng.gauss(), rng.gauss(), rng.gauss()) * 4.0;
        let forward = (aim - eye).normalize();
        let side = if forward.z.abs() > 0.9 { DVec3::X } else { DVec3::Z };
        let x = forward.cross(side).normalize();
        let base = DQuat::from_mat3(&DMat3::from_cols(x, forward, x.cross(forward))) * DQuat::from_rotation_y(rng.range(-20f64, 20.0).to_radians());
        for b in 0..s.burst {
            let (mut rot, mut at) = (base, eye);
            if b > 0 {
                let mut v = || DVec3::new(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0));
                at += v() * 0.5;
                rot *= DQuat::from_scaled_axis(v() * 0.2f64.to_radians());
            }
            if let Some((q, p, ..)) = out.last() {
                let ms = (p.distance(at) / HAND_MM_S).max(q.angle_between(rot).to_degrees() / HAND_DEG_S) * 1000.0;
                time += ms.max(MIN_FRAME_MS);
            }
            out.push((rot.normalize(), at, i, time as u64));
        }
    }
    out
}

/// Renders the frames of `sdf` (part frame, within `bounds`) without any error.
pub fn render_true(sdf: &(impl Fn(DVec3) -> f64 + Sync), bounds: (DVec3, DVec3), s: &FrameSpec) -> Vec<TrueFrame> {
    let (mut lo, mut hi) = (bounds.0 - DVec3::splat(2.0), bounds.1 + DVec3::splat(2.0));
    let slab = match s.behind {
        Behind::Plane { gap_mm, .. } => Some(table(bounds, gap_mm)),
        _ => None,
    };
    if slab.is_some() {
        lo = lo.min(table_corner(bounds, s, false));
        hi = hi.max(table_corner(bounds, s, true));
    }
    let scene = |p: DVec3| slab.as_ref().map_or(f64::INFINITY, |t| t.sdf(p)).min(sdf(p));
    let slab_fused = matches!(s.behind, Behind::Plane { fused: true, .. });
    path(bounds, s)
        .into_iter()
        .map(|(rot, eye, view, time_ms)| {
            // The rays start from the pose as it is stored (f32), so the pose is exact.
            let pose = Transform::from_rotation_translation((s.world_rot * rot).normalize().as_quat(), (s.world_rot * eye).as_vec3());
            let back = s.world_rot.inverse();
            let (rot, eye) = (back * pose.rotation.as_dquat().normalize(), back * pose.translation.as_dvec3());
            let pixels: Vec<(f32, f32, bool)> = (0..WIDTH * HEIGHT)
                .into_par_iter()
                .with_min_len(WIDTH)
                .map(|i| {
                    let on = ray(i % WIDTH, i / WIDTH);
                    let len = on.length();
                    let d = rot * (on / len);
                    let hit = ray_box(eye, d, lo, hi).and_then(|(t0, t1)| march(&scene, eye, d, t0, t1));
                    let Some(t) = hit else {
                        return if s.behind == Behind::Far { ((s.distance_mm + FAR_MM) as f32, 1.0, false) } else { (0.0, 0.0, false) };
                    };
                    let p = eye + d * t;
                    let cos = -crate::sdf::sdf_normal(scene, p).dot(d);
                    if cos < MIN_COS {
                        return (0.0, 0.0, false);
                    }
                    let on_part = slab.as_ref().is_none_or(|t| sdf(p) <= t.sdf(p));
                    ((t / len) as f32, cos as f32, on_part || slab_fused)
                })
                .collect();
            let mut frame = TrueFrame {
                depth_mm: pixels.iter().map(|p| p.0).collect(),
                cos: pixels.iter().map(|p| p.1).collect(),
                fused: pixels.iter().map(|p| p.2).collect(),
                pose,
                view,
                time_ms,
            };
            if s.mixed_edge_px > 0 {
                mix_edges(&mut frame, s.mixed_edge_px as usize);
            }
            frame
        })
        .collect()
}

fn table_corner(bounds: (DVec3, DVec3), s: &FrameSpec, high: bool) -> DVec3 {
    let Behind::Plane { gap_mm, .. } = s.behind else { return bounds.0 };
    let Shape::Box { center, half, .. } = table(bounds, gap_mm) else { unreachable!() };
    let (c, h) = (DVec3::from_array(center), DVec3::from_array(half) + DVec3::splat(1.0));
    if high { c + h } else { c - h }
}

/// Ray through a pixel in the sensor frame, with length 1 along the optical axis.
fn ray(u: usize, v: usize) -> DVec3 {
    let k = CAMERA;
    DVec3::new((u as f64 - k.cx as f64) / k.fx as f64, 1.0, -(v as f64 - k.cy as f64) / k.fy as f64)
}

/// Mixes the depth of the pixels on the near side of a depth edge with the depth behind it: most
/// in the outermost pixel, less further in.
fn mix_edges(f: &mut TrueFrame, width: usize) {
    let clean = f.depth_mm.clone();
    for v in 0..HEIGHT {
        for u in 0..WIDTH {
            let i = v * WIDTH + u;
            let d = clean[i] as f64;
            if d == 0.0 {
                continue;
            }
            // The nearest edge along the image axes: its distance in pixels and the depth behind.
            let mut edge: Option<(usize, f64)> = None;
            for (du, dv) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
                let mut before = d;
                for k in 1..=width {
                    let (nu, nv) = (u as i64 + du * k as i64, v as i64 + dv * k as i64);
                    if nu < 0 || nv < 0 || nu >= WIDTH as i64 || nv >= HEIGHT as i64 {
                        break;
                    }
                    let n = clean[nv as usize * WIDTH + nu as usize] as f64;
                    let behind = if n == 0.0 { d + UNSEEN_BEHIND_MM } else { n };
                    if behind - before > EDGE_STEP_MM {
                        if edge.is_none_or(|(e, _)| k < e) {
                            edge = Some((k, behind));
                        }
                        break;
                    }
                    before = n;
                }
            }
            if let Some((k, behind)) = edge {
                let share = 1.0 - k as f64 / (width + 1) as f64;
                f.depth_mm[i] = (d + share * (behind - d)) as f32;
            }
        }
    }
}

/// The frames with the errors of `e`. The same input gives the same frames on every machine.
pub fn apply_errors(t: &[TrueFrame], e: &ErrorSpec) -> Vec<NoisyFrame> {
    let n = t.len();
    let mut rng = Rng::for_parts(&[e.seed, 1]);
    let mut unit = || loop {
        let v = DVec3::new(rng.gauss(), rng.gauss(), rng.gauss());
        if v.length() > 1e-3 {
            return v.normalize();
        }
    };
    let drift = unit() * e.drift_mm;
    // Bad frames spread over the pass, never the first one (it only defines the world).
    let bad_count = (e.bad_share * n as f64).round() as usize;
    let mut bad = vec![None; n];
    for k in 0..bad_count {
        let span = (n - 1) as f64 / bad_count as f64;
        let at = 1 + ((k as f64 + 0.999 * Rng::for_parts(&[e.seed, 2, k as u64]).uniform()) * span) as usize;
        bad[at.min(n - 1)] = Some(unit() * e.bad_mm);
    }
    t.par_iter()
        .enumerate()
        .map(|(i, f)| {
            // Frames of one viewpoint share their pose error: a tracker aligns them to the same
            // surface.
            let mut rng = Rng::for_parts(&[e.seed, 3, f.view as u64]);
            let mut gauss3 = || DVec3::new(rng.gauss(), rng.gauss(), rng.gauss());
            let (turn, shift) = (DQuat::from_scaled_axis(gauss3() * e.pose_deg.to_radians()), gauss3() * e.pose_mm);
            let (rot, at) = (f.pose.rotation.as_dquat(), f.pose.translation.as_dvec3());
            let pivot = at + rot * DVec3::Y * median_depth(f);
            let slow = drift * (i as f64 / (n - 1).max(1) as f64 - 0.5);
            let at = pivot + turn * (at - pivot) + shift + slow + bad[i].unwrap_or(DVec3::ZERO);
            let pose = Transform::from_rotation_translation((turn * rot).normalize().as_quat(), at.as_vec3());

            let depth = DepthMap::new(WIDTH as u32, HEIGHT as u32, DEPTH_UNIT_MM, noisy_depth(f, e, i)).with_intrinsics(CAMERA);
            NoisyFrame { depth, fused: f.fused.clone(), pose, time_ms: f.time_ms, bad: bad[i].is_some() }
        })
        .collect()
}

fn median_depth(f: &TrueFrame) -> f64 {
    let mut d: Vec<f32> = f.depth_mm.iter().zip(&f.fused).step_by(37).filter(|(d, on)| **on && **d > 0.0).map(|(d, _)| *d).collect();
    if d.is_empty() {
        return 300.0;
    }
    let mid = d.len() / 2;
    *d.select_nth_unstable_by(mid, f32::total_cmp).1 as f64
}

fn noisy_depth(f: &TrueFrame, e: &ErrorSpec, frame: usize) -> Vec<u16> {
    let mut rng = Rng::for_parts(&[e.seed, 4, frame as u64]);
    let (gw, gh) = (WIDTH / NOISE_CELL_PX + 2, HEIGHT / NOISE_CELL_PX + 2);
    let grid: Vec<f64> = (0..gw * gh).map(|_| rng.gauss()).collect();
    let (smooth, white) = (NOISE_CORRELATED.sqrt(), (1.0 - NOISE_CORRELATED).sqrt());
    let mut out = vec![0u16; WIDTH * HEIGHT];
    for v in 0..HEIGHT {
        let (gv, b) = (v / NOISE_CELL_PX, (v % NOISE_CELL_PX) as f64 / NOISE_CELL_PX as f64);
        for u in 0..WIDTH {
            let i = v * WIDTH + u;
            let d = f.depth_mm[i] as f64;
            if d == 0.0 {
                continue;
            }
            let (gu, a) = (u / NOISE_CELL_PX, (u % NOISE_CELL_PX) as f64 / NOISE_CELL_PX as f64);
            let w = [(1.0 - a) * (1.0 - b), a * (1.0 - b), (1.0 - a) * b, a * b];
            let at = gv * gw + gu;
            let field = grid[at] * w[0] + grid[at + 1] * w[1] + grid[at + gw] * w[2] + grid[at + gw + 1] * w[3];
            let field = field / w.iter().map(|w| w * w).sum::<f64>().sqrt();
            let sigma = e.noise_mm / (f.cos[i] as f64).max(MIN_COS).powf(e.grazing_power);
            let along_ray = sigma * (smooth * field + white * rng.gauss());
            let raw = ((d + along_ray / ray(u, v).length()) / DEPTH_UNIT_MM as f64).round();
            out[i] = raw.clamp(1.0, 65535.0) as u16;
        }
    }
    out
}

/// Which of `samples` (part frame: point, outward normal) the frames measured: at least three
/// true frames show it within 0.3 mm of its plane, no flatter than the fusion takes. With `edge`,
/// in pixels which that filter leaves in the true frame: no arm gets the others, so surface that
/// lies only in those was not delivered.
pub fn seen(samples: &[(DVec3, DVec3)], t: &[TrueFrame], world_rot: DQuat, edge: Option<EdgeFilter>) -> Vec<bool> {
    const FRAMES: usize = 3;
    const WITHIN_MM: f64 = 0.3;
    let usable = |f: &TrueFrame| {
        let raw = f.depth_mm.iter().map(|d| (d / DEPTH_UNIT_MM).round() as u16).collect();
        DepthMap::new(WIDTH as u32, HEIGHT as u32, DEPTH_UNIT_MM, raw).valid_mask(&BackProjection { min_mm: 0.0, max_mm: f32::INFINITY, edge })
    };
    let cameras: Vec<(DQuat, DVec3, &TrueFrame, Vec<bool>)> = t
        .par_iter()
        .map(|f| (f.pose.rotation.as_dquat().normalize().inverse() * world_rot, world_rot.inverse() * f.pose.translation.as_dvec3(), f, usable(f)))
        .collect();
    let k = CAMERA;
    samples
        .par_iter()
        .map(|(p, n)| {
            let shows = |(rot, eye, f, usable): &&(DQuat, DVec3, &TrueFrame, Vec<bool>)| {
                let q = *rot * (*p - *eye);
                if q.y < 50.0 {
                    return false;
                }
                let u = (k.fx as f64 * q.x / q.y + k.cx as f64 + 0.5).floor();
                let v = (k.cy as f64 - k.fy as f64 * q.z / q.y + 0.5).floor();
                if !(u >= 0.0 && v >= 0.0 && u < WIDTH as f64 && v < HEIGHT as f64) {
                    return false;
                }
                let i = v as usize * WIDTH + u as usize;
                let cos = -(*rot * *n).dot(q) / q.length();
                let along_ray = (f.depth_mm[i] as f64 - q.y) * q.length() / q.y;
                f.fused[i] && usable[i] && cos >= scancraft_tsdf::MIN_COS as f64 && along_ray.abs() * cos <= WITHIN_MM
            };
            cameras.iter().filter(shows).take(FRAMES).count() == FRAMES
        })
        .collect()
}

/// Points and normals of a cloud, as the TSDF takes them.
pub fn oriented(cloud: &PointCloud) -> Vec<(Vec3, Vec3)> {
    cloud.points.iter().map(|p| (p.position.into(), p.normal.into())).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const BLOCK: ([f64; 3], [f64; 3]) = ([0.0, 0.0, 0.0], [20.0, 15.0, 5.0]);

    fn block() -> (Shape, (DVec3, DVec3)) {
        let half = DVec3::from_array(BLOCK.1);
        (Shape::Box { center: BLOCK.0, half: BLOCK.1, round: 0.0 }, (-half, half))
    }

    fn quiet(seed: u64) -> ErrorSpec {
        ErrorSpec { noise_mm: 0.0, grazing_power: 1.0, pose_mm: 0.0, pose_deg: 0.0, drift_mm: 0.0, bad_share: 0.0, bad_mm: 0.0, seed }
    }

    fn render(s: &FrameSpec) -> Vec<TrueFrame> {
        let (part, bounds) = block();
        render_true(&|p| part.sdf(p), bounds, s)
    }

    #[test]
    fn frames_without_errors_lie_on_the_part() {
        let (part, _) = block();
        for world_rot in [DQuat::IDENTITY, DQuat::from_rotation_arc(DVec3::Z, DVec3::ONE.normalize())] {
            let t = render(&FrameSpec { world_rot, ..FrameSpec::new(6, Views::Both) });
            for f in apply_errors(&t, &quiet(1)) {
                let cloud = f.fused_points(None);
                assert!(cloud.points.len() > 3000, "{}", cloud.points.len());
                for p in &cloud.points {
                    let w = f.pose.transform_point3(p.position.into()).as_dvec3();
                    let d = part.sdf(world_rot.inverse() * w);
                    assert!(d.abs() < 0.03, "{d}");
                }
            }
        }
    }

    #[test]
    fn one_side_views_stay_above_and_the_path_is_smooth() {
        let (_, bounds) = block();
        let one = path(bounds, &FrameSpec::new(60, Views::OneSide));
        assert!(one.iter().all(|p| p.1.z > 0.0));
        let both = path(bounds, &FrameSpec::new(120, Views::Both));
        assert_eq!(both.iter().filter(|p| p.1.z > 0.0).count(), 60);
        // No step is one the tracker calls a jump for the time it took.
        for w in one.windows(2).chain(both.windows(2)) {
            let dt = w[1].3 - w[0].3;
            assert!(dt >= 79, "{dt}");
            if let Some((mm, deg)) = scancraft_slam::quick_step_limits(dt) {
                assert!(w[0].1.distance(w[1].1) < 0.9 * mm as f64 && w[0].0.angle_between(w[1].0).to_degrees() < 0.9 * deg as f64);
            }
        }
    }

    #[test]
    fn bursts_move_less_than_a_keyframe_step() {
        let (_, bounds) = block();
        let p = path(bounds, &FrameSpec { burst: 3, ..FrameSpec::new(10, Views::Both) });
        assert_eq!(p.len(), 30);
        for c in p.chunks(3) {
            for f in &c[1..] {
                // The tracker measures the step about the world origin.
                let turn = f.0 * c[0].0.inverse();
                let step = f.1 - turn * c[0].1;
                assert!(step.length() < 2.9 && turn.angle_between(DQuat::IDENTITY) < 0.03, "{} {}", step.length(), turn.angle_between(DQuat::IDENTITY));
            }
        }
    }

    #[test]
    fn errors_have_the_size_asked_for() {
        let t = render(&FrameSpec::new(40, Views::Both));
        let e = ErrorSpec { noise_mm: 0.2, grazing_power: 1.0, pose_mm: 0.45, pose_deg: 0.1, ..quiet(7) };
        let frames = apply_errors(&t, &e);
        // Noise across the surface: the same at every angle.
        let (mut sum, mut n, mut pair) = (0.0, 0.0, 0.0);
        for (f, t) in frames.iter().zip(&t) {
            for i in (0..WIDTH * HEIGHT - 1).filter(|&i| t.depth_mm[i] > 0.0 && t.depth_mm[i + 1] > 0.0) {
                let off = |i: usize| (f.depth.data[i] as f64 * 0.01 - t.depth_mm[i] as f64) * ray(i % WIDTH, i / WIDTH).length() * t.cos[i] as f64;
                sum += off(i) * off(i);
                pair += off(i) * off(i + 1);
                n += 1.0;
            }
        }
        let sigma = f64::sqrt(sum / n);
        assert!((sigma - 0.2).abs() < 0.01, "{sigma}");
        assert!((0.55..0.85).contains(&(pair / sum)), "correlation {}", pair / sum);

        let shift = |f: &NoisyFrame, t: &TrueFrame| {
            let look = DVec3::Y * median_depth(t);
            let at = |p: &Transform| p.translation.as_dvec3() + p.rotation.as_dquat() * look;
            at(&f.pose) - at(&t.pose)
        };
        let rms = (frames.iter().zip(&t).map(|(f, t)| shift(f, t).length_squared()).sum::<f64>() / 120.0).sqrt();
        assert!((rms - 0.45).abs() < 0.1, "{rms}");
        let deg = (frames.iter().zip(&t).map(|(f, t)| f.pose.rotation.as_dquat().angle_between(t.pose.rotation.as_dquat()).to_degrees().powi(2)).sum::<f64>() / 120.0).sqrt();
        assert!((deg - 0.1).abs() < 0.025, "{deg}");

        // The same seed gives the same frames, another one does not.
        let again = apply_errors(&t, &e);
        assert!(again.iter().zip(&frames).all(|(a, b)| a.depth.data == b.depth.data && a.pose == b.pose));
        assert!(apply_errors(&t, &ErrorSpec { seed: 8, ..e })[3].depth.data != frames[3].depth.data);
    }

    #[test]
    fn drift_and_bad_frames() {
        let t = render(&FrameSpec::new(40, Views::OneSide));
        let off = |e: &ErrorSpec| -> Vec<(DVec3, bool)> {
            apply_errors(&t, e).iter().zip(&t).map(|(f, t)| ((f.pose.translation - t.pose.translation).as_dvec3(), f.bad)).collect()
        };
        let d = off(&ErrorSpec { drift_mm: 0.4, ..quiet(3) });
        assert!(((d[39].0 - d[0].0).length() - 0.4).abs() < 1e-3);
        assert!((d[0].0 + d[39].0).length() < 1e-3);
        let b = off(&ErrorSpec { bad_share: 0.05, bad_mm: 4.7, ..quiet(3) });
        assert_eq!(b.iter().filter(|f| f.1).count(), 2);
        assert!(!b[0].1);
        for (v, bad) in b {
            assert!((v.length() - if bad { 4.7 } else { 0.0 }).abs() < 1e-3);
        }
    }

    #[test]
    fn backgrounds_are_measured_but_only_the_table_can_be_fused() {
        let count = |f: &TrueFrame| (f.depth_mm.iter().filter(|d| **d > 0.0).count(), f.fused.iter().filter(|x| **x).count());
        let spec = FrameSpec::new(3, Views::OneSide);
        let alone = render(&spec);
        let far = render(&FrameSpec { behind: Behind::Far, ..spec });
        let hidden = render(&FrameSpec { behind: Behind::Plane { gap_mm: 5.0, fused: false }, ..spec });
        let fused = render(&FrameSpec { behind: Behind::Plane { gap_mm: 5.0, fused: true }, ..spec });
        for i in 0..3 {
            let (measured, part) = count(&alone[i]);
            assert_eq!(measured, part);
            assert_eq!(count(&far[i]).1, part);
            assert!(count(&far[i]).0 > WIDTH * HEIGHT * 95 / 100);
            // The table is on the far side, so it hides nothing of the part.
            assert_eq!(count(&hidden[i]).1, part);
            let (m, f) = count(&fused[i]);
            assert!(m == f && m > 2 * part, "{m} {part}");
        }
    }

    #[test]
    fn mixed_pixels_lie_behind_the_edge_and_mostly_fail_the_edge_filter() {
        let spec = FrameSpec::new(4, Views::OneSide);
        let (clean, mixed) = (render(&spec), render(&FrameSpec { mixed_edge_px: 2, ..spec }));
        let (mut changed, mut kept) = (0, 0);
        for (c, m) in clean.iter().zip(&mixed) {
            let depth = DepthMap::new(WIDTH as u32, HEIGHT as u32, 0.01, m.depth_mm.iter().map(|d| (d * 100.0).round() as u16).collect());
            let valid = depth.valid_mask(&BackProjection { min_mm: 1.0, max_mm: 650.0, edge: Some(EdgeFilter::default()) });
            for (i, ok) in valid.iter().enumerate() {
                let off = m.depth_mm[i] - c.depth_mm[i];
                assert!(off >= 0.0);
                if off > 0.5 {
                    changed += 1;
                    kept += *ok as usize;
                }
            }
        }
        assert!(changed > 1000 && kept * 50 < changed, "{kept} of {changed}");
    }

    #[test]
    fn seen_samples_face_a_view() {
        let spec = FrameSpec { world_rot: DQuat::from_rotation_x(0.8), ..FrameSpec::new(12, Views::OneSide) };
        let t = render(&spec);
        let at = |x, y, z, n| (DVec3::new(x, y, z), n);
        let samples = [at(0.0, 0.0, 5.0, DVec3::Z), at(0.0, 0.0, -5.0, -DVec3::Z), at(3.0, 2.0, 5.5, DVec3::Z)];
        assert_eq!(seen(&samples, &t, spec.world_rot, None), [true, false, false]);
    }

    #[test]
    fn surface_in_filtered_pixels_only_is_not_seen() {
        // A pin 0.8 mm wide (2 pixels) in front of a table: the filter takes every pixel of it.
        let (pin, bounds) = (Shape::Box { center: [0.0, 0.0, 0.0], half: [0.4, 0.4, 10.0], round: 0.0 }, (DVec3::new(-15.0, -15.0, -10.0), DVec3::new(15.0, 15.0, 10.0)));
        let spec = FrameSpec { behind: Behind::Plane { gap_mm: 5.0, fused: true }, ..FrameSpec::new(12, Views::OneSide) };
        let t = render_true(&|p| pin.sdf(p), bounds, &spec);
        let tip = [(DVec3::new(0.0, 0.0, 10.0), DVec3::Z), (DVec3::new(12.0, 0.0, -15.0), DVec3::Z)];
        assert_eq!(seen(&tip, &t, DQuat::IDENTITY, None), [true, true]);
        assert_eq!(seen(&tip, &t, DQuat::IDENTITY, Some(EdgeFilter::default())), [false, true]);
    }
}
