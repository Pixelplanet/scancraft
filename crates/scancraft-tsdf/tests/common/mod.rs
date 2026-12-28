//! Depth frames of simple solids with an exact answer.
#![allow(dead_code)]

use glam::{DQuat, DVec3, Mat3, Quat, Vec3};
use rayon::prelude::*;
use scancraft_core::{BackProjection, DepthMap, EdgeFilter, Mesh, PinholeIntrinsics, Transform};
use scancraft_tsdf::*;

/// The POP 4's rectified depth camera.
pub const CAMERA: PinholeIntrinsics = PinholeIntrinsics { fx: 742.28, fy: 742.28, cx: 319.5, cy: 255.5 };
pub const WIDTH: u32 = 640;
pub const HEIGHT: u32 = 512;

/// An oriented box: every test solid is a few of them.
#[derive(Clone, Copy)]
pub struct Block {
    pub center: DVec3,
    pub half: DVec3,
    pub rot: DQuat,
}

impl Block {
    pub fn new(half: [f64; 3]) -> Self {
        Self { center: DVec3::ZERO, half: DVec3::from_array(half), rot: DQuat::IDENTITY }
    }

    pub fn at(mut self, center: DVec3) -> Self {
        self.center = center;
        self
    }

    pub fn rotated(mut self, rot: DQuat) -> Self {
        self.rot = rot;
        self
    }

    /// World point to box coordinates.
    pub fn local(&self, p: Vec3) -> DVec3 {
        self.rot.inverse() * (p.as_dvec3() - self.center)
    }

    pub fn world(&self, p: DVec3) -> DVec3 {
        self.center + self.rot * p
    }

    /// Ray parameter of the first hit from outside.
    fn hit(&self, o: DVec3, d: DVec3) -> Option<f64> {
        let (o, d) = (self.rot.inverse() * (o - self.center), self.rot.inverse() * d);
        let (a, b) = ((-self.half - o) / d, (self.half - o) / d);
        let (near, far) = (a.min(b).max_element(), a.max(b).min_element());
        (near > 0.0 && near < far).then_some(near)
    }

    /// Signed distance, negative inside.
    pub fn sdf(&self, p: Vec3) -> f64 {
        let q = self.local(p).abs() - self.half;
        q.max(DVec3::ZERO).length() + q.max_element().min(0.0)
    }
}

/// A sensor at `distance` from `target` in direction `from`, looking at it, rolled by `roll`.
pub fn look_at(target: DVec3, from: DVec3, distance: f64, roll: f64) -> Transform {
    let y = -from.normalize();
    let side = if y.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
    let x = y.cross(side).normalize();
    let z = x.cross(y);
    let r = Mat3::from_cols(x.as_vec3(), y.as_vec3(), z.as_vec3());
    let rot = Quat::from_mat3(&r) * Quat::from_rotation_y(roll as f32);
    Transform::from_rotation_translation(rot.normalize(), (target - y * distance).as_vec3())
}

pub fn render_with(solids: &[Block], pose: &Transform, k: PinholeIntrinsics, scale_mm: f32) -> DepthMap {
    let (rot, origin) = (pose.rotation.as_dquat().normalize(), pose.translation.as_dvec3());
    let data = (0..WIDTH * HEIGHT)
        .into_par_iter()
        .map(|i| {
            let (u, v) = ((i % WIDTH) as f64, (i / WIDTH) as f64);
            let on = DVec3::new((u - k.cx as f64) / k.fx as f64, 1.0, -(v - k.cy as f64) / k.fy as f64);
            let d = solids.iter().filter_map(|b| b.hit(origin, rot * on)).fold(f64::INFINITY, f64::min);
            if d.is_finite() {
                (d / scale_mm as f64).round() as u16
            } else {
                0
            }
        })
        .collect();
    DepthMap::new(WIDTH, HEIGHT, scale_mm, data).with_intrinsics(k)
}

/// Repeatable numbers in 0..1.
pub fn uniform(seed: u32, i: u32) -> f32 {
    let mut x = (seed as u64) << 32 | i as u64;
    x = (x ^ x >> 30).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ x >> 27).wrapping_mul(0x94d0_49bb_1331_11eb);
    ((x ^ x >> 31) >> 40) as f32 / (1u64 << 24) as f32
}

/// Adds noise of standard deviation `sigma_mm` to every measured pixel, the same over 4 x 4 pixels.
pub fn add_noise(depth: &mut DepthMap, sigma_mm: f32, seed: u32) {
    for i in 0..depth.data.len() as u32 {
        let cell = i / WIDTH / 4 * WIDTH + i % WIDTH / 4;
        // The sum of twelve has a deviation of 1.
        let gauss = (0..12).map(|k| uniform(seed, cell * 12 + k)).sum::<f32>() - 6.0;
        let d = &mut depth.data[i as usize];
        if *d > 0 {
            *d = (*d as f32 + gauss * sigma_mm / depth.scale_mm).round() as u16;
        }
    }
}

pub fn render(solids: &[Block], pose: &Transform) -> DepthMap {
    render_with(solids, pose, CAMERA, 0.01)
}

/// The points the tracker would fuse: everything the edge filter keeps.
pub fn fused_points(depth: &DepthMap) -> Vec<(Vec3, Vec3)> {
    let options = BackProjection { min_mm: 0.0, max_mm: 10_000.0, edge: Some(EdgeFilter::default()) };
    depth.to_point_cloud_with(&options).points.iter().map(|p| (Vec3::from_array(p.position), Vec3::from_array(p.normal))).collect()
}

pub struct Prepared {
    pub texels: FrameTexels,
    pub params: FrameParams,
    pub stats: PrepStats,
    pub pose: Transform,
}

pub fn prepare(depth: &DepthMap, pose: &Transform, cfg: &TsdfConfig) -> Prepared {
    let (texels, params, stats) = prepare_frame(depth, &fused_points(depth), Some(EdgeFilter::default()), pose, cfg).unwrap();
    Prepared { texels, params, stats, pose: *pose }
}

pub fn frames(solids: &[Block], poses: &[Transform], cfg: &TsdfConfig) -> Vec<Prepared> {
    poses.iter().map(|p| prepare(&render(solids, p), p, cfg)).collect()
}

pub fn plan(frames: &[Prepared], cfg: &TsdfConfig) -> Result<SlotPlan, TsdfError> {
    plan_slots(frames.iter().map(|f| (&f.texels, &f.params, &f.pose)), cfg)
}

pub fn fuse(frames: &[Prepared], cfg: &TsdfConfig) -> CpuVolume {
    let mut v = CpuVolume::new(&plan(frames, cfg).unwrap(), cfg).unwrap();
    for f in frames {
        v.integrate(&f.texels, &f.params).unwrap();
    }
    v
}

/// Offline settings with a budget that does not depend on the computer.
pub fn config() -> TsdfConfig {
    TsdfConfig { budget_bytes: 4 << 30, ..TsdfConfig::offline() }
}

/// A slot set made by hand.
pub fn plan_of(keys: impl IntoIterator<Item = SlotKey>, voxel_mm: f32) -> SlotPlan {
    let mut keys: Vec<SlotKey> = keys.into_iter().collect();
    keys.sort_unstable();
    keys.dedup();
    SlotPlan { keys, voxel_mm, ..Default::default() }
}

/// All voxels of a volume with their world position and direction.
pub fn voxels(v: &CpuVolume) -> impl Iterator<Item = (Vec3, u8, Voxel)> + '_ {
    v.keys().iter().zip(v.slots()).flat_map(move |(k, s)| {
        s.iter().enumerate().map(move |(i, &voxel)| {
            let i = i as i32;
            let l = glam::IVec3::new(i % 8, i / 8 % 8, i / 64);
            ((k.brick * 8 + l).as_vec3() * v.voxel_mm(), k.dir, voxel)
        })
    })
}

/// Evenly spread directions with z >= `min_z`.
pub fn directions(n: usize, min_z: f64) -> Vec<DVec3> {
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    (0..n)
        .map(|i| {
            let z = 1.0 - (1.0 - min_z) * (i as f64 + 0.5) / n as f64;
            let (r, a) = ((1.0 - z * z).sqrt(), golden * i as f64);
            DVec3::new(r * a.cos(), r * a.sin(), z)
        })
        .collect()
}

pub fn corners(m: &Mesh, t: usize) -> [Vec3; 3] {
    m.triangles[t].indices.map(|i| Vec3::from_array(m.vertices[i as usize].position))
}

/// Heights at which the box-space line (x, y, any z) crosses the mesh, with +1 where the triangle
/// faces +z and -1 where it faces -z. For many lines at once.
pub fn crossings(m: &Mesh, frame: &Block, lines: &[(f64, f64)]) -> Vec<Vec<(f64, i32)>> {
    let tris: Vec<[DVec3; 3]> = (0..m.triangles.len()).map(|t| corners(m, t).map(|p| frame.local(p))).collect();
    lines
        .par_iter()
        .map(|&(x, y)| {
            let mut out = Vec::new();
            for [a, b, c] in &tris {
                let area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                if area == 0.0 {
                    continue;
                }
                let u = ((b.x - x) * (c.y - y) - (b.y - y) * (c.x - x)) / area;
                let v = ((c.x - x) * (a.y - y) - (c.y - y) * (a.x - x)) / area;
                let w = 1.0 - u - v;
                if u >= 0.0 && v >= 0.0 && w > 0.0 {
                    out.push((u * a.z + v * b.z + w * c.z, if area > 0.0 { 1 } else { -1 }));
                }
            }
            out.sort_by(|a: &(f64, i32), b| a.0.total_cmp(&b.0));
            // A line through a shared edge meets both of its triangles.
            out.dedup_by(|a, b| a.1 == b.1 && (a.0 - b.0).abs() < 1e-6);
            out
        })
        .collect()
}

pub fn grid(half: f64, n: usize) -> Vec<(f64, f64)> {
    let at = |i: usize| half * (2.0 * (i as f64 + 0.4937) / n as f64 - 1.0);
    (0..n * n).map(|i| (at(i % n), at(i / n))).collect()
}

/// Mean and the p99 of the absolute values.
pub fn mean_p99(values: &[f64]) -> (f64, f64) {
    let mut a: Vec<f64> = values.iter().map(|v| v.abs()).collect();
    a.sort_by(f64::total_cmp);
    (values.iter().sum::<f64>() / values.len() as f64, a[(a.len() * 99 / 100).min(a.len() - 1)])
}
