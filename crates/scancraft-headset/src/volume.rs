//! Averages posed depth images into one surface: a truncated signed distance volume, stored in
//! blocks only where something was measured.
//!
//! ScanCraft's tracker fuses surfels, which needs a usable normal per pixel. A stereo depth
//! camera at arm's length has more noise than distance between neighbouring pixels, so its
//! per-pixel normals are close to random. Here the distances are averaged first and the normals
//! come from the averaged surface.

use std::collections::{HashMap, HashSet};

use glam::{IVec3, Vec3};
use rayon::prelude::*;
use scancraft_core::{ColorRgba, Point3D};

use crate::sfscan::{Camera, CameraPose};

/// Voxels per block edge.
const SIDE: i32 = 8;
const CELLS: usize = (SIDE * SIDE * SIDE) as usize;
/// Distances are kept up to this many voxels from the surface...
const TRUNCATION_VOXELS: f32 = 4.0;
/// ...and at least this fraction of the depth, which covers the noise of far measurements.
const TRUNCATION_DEPTH: f32 = 0.012;
/// Neighbouring pixels whose depth differs by more than this fraction are an edge, where depth
/// cameras report points between the two surfaces (the headset app uses the same rule).
const EDGE_FRACTION: f32 = 0.04;
/// Weight of a measurement: 1 up to this distance, then falling with its square.
const FULL_WEIGHT_MM: f32 = 500.0;
/// Two neighbouring voxels further apart than this (in truncation distances) are the border of a
/// hidden region, not a surface between them.
const MAX_STEP: f32 = 0.8;

#[derive(Clone, Copy, Default)]
struct Voxel {
    /// Mean signed distance, in truncation distances; positive on the camera's side.
    distance: f32,
    weight: f32,
    rgb: [f32; 3],
    seen: u32,
}

/// Position of a voxel in its block's array.
fn cell(v: IVec3) -> usize {
    (v.x + SIDE * (v.y + SIDE * v.z)) as usize
}

pub struct Volume {
    voxel: f32,
    blocks: HashMap<IVec3, Box<[Voxel]>>,
}

impl Volume {
    pub fn new(voxel_mm: f32) -> Self {
        Self { voxel: voxel_mm, blocks: HashMap::new() }
    }

    /// Blocks in use.
    pub fn blocks(&self) -> usize {
        self.blocks.len()
    }

    fn block_of(&self, p: Vec3) -> IVec3 {
        (p / (self.voxel * SIDE as f32)).floor().as_ivec3()
    }

    fn truncation(&self, depth_mm: f32) -> f32 {
        (TRUNCATION_VOXELS * self.voxel).max(TRUNCATION_DEPTH * depth_mm)
    }

    /// Adds one depth image (`depth` in `camera.mm_per_unit`, `color` RGB per pixel).
    pub fn integrate(&mut self, camera: &Camera, pose: &CameraPose, depth: &[u16], color: &[u8], min_mm: f32, max_mm: f32) {
        let (w, h) = (camera.width, camera.height);
        let raw = |u: usize, v: usize| depth[v * w + u] as f32 * camera.mm_per_unit;
        // Depth per pixel; 0 where there is none, out of range or at an edge.
        let clean: Vec<f32> = (0..w * h)
            .into_par_iter()
            .map(|i| {
                let (u, v) = (i % w, i / w);
                let z = raw(u, v);
                if !(z >= min_mm && z <= max_mm) || u == 0 || v == 0 || u + 1 >= w || v + 1 >= h {
                    return 0.0;
                }
                let limit = (EDGE_FRACTION * z).max(camera.mm_per_unit);
                let edge = [raw(u - 1, v), raw(u + 1, v), raw(u, v - 1), raw(u, v + 1)].iter().any(|n| *n == 0.0 || (n - z).abs() > limit);
                if edge { 0.0 } else { z }
            })
            .collect();

        // The blocks along each ray near its measurement, on a grid of pixels finer than a block.
        let size = self.voxel * SIDE as f32;
        let stride = ((size * 0.5 * camera.fx / max_mm) as usize).clamp(1, 8);
        let touched: HashSet<IVec3> = (0..h)
            .into_par_iter()
            .step_by(stride)
            .fold(HashSet::new, |mut set, v| {
                for u in (0..w).step_by(stride) {
                    let z = clean[v * w + u];
                    if z == 0.0 {
                        continue;
                    }
                    let ray = Vec3::new((u as f32 - camera.cx) / camera.fx, (v as f32 - camera.cy) / camera.fy, 1.0);
                    let t = self.truncation(z);
                    let steps = (2.0 * t * ray.length() / (0.5 * size)).ceil() as i32;
                    for k in 0..=steps {
                        let at = z - t + 2.0 * t * k as f32 / steps as f32;
                        set.insert(self.block_of(pose.rotation * (ray * at) + pose.position));
                    }
                }
                set
            })
            .reduce(HashSet::new, |mut a, b| {
                a.extend(b);
                a
            });

        let mut work: Vec<(IVec3, Box<[Voxel]>)> =
            touched.into_iter().map(|key| (key, self.blocks.remove(&key).unwrap_or_else(|| vec![Voxel::default(); CELLS].into_boxed_slice()))).collect();
        let to_camera = pose.rotation.transpose();
        let voxel = self.voxel;
        work.par_iter_mut().for_each(|(key, block)| {
            for z in 0..SIDE {
                for y in 0..SIDE {
                    for x in 0..SIDE {
                        let local = IVec3::new(x, y, z);
                        let p = to_camera * ((*key * SIDE + local).as_vec3() * voxel - pose.position);
                        if p.z <= 0.0 {
                            continue;
                        }
                        let u = (camera.fx * p.x / p.z + camera.cx).round();
                        let v = (camera.fy * p.y / p.z + camera.cy).round();
                        if !(u >= 0.0 && v >= 0.0 && u < w as f32 && v < h as f32) {
                            continue;
                        }
                        let i = v as usize * w + u as usize;
                        let d = clean[i];
                        if d == 0.0 {
                            continue;
                        }
                        let t = self.truncation(d);
                        let signed = (d - p.z) / t;
                        if signed < -1.0 {
                            continue;
                        }
                        let weight = (FULL_WEIGHT_MM / d).min(1.0).powi(2);
                        let c = &mut block[cell(local)];
                        c.weight += weight;
                        c.seen += 1;
                        let k = weight / c.weight;
                        c.distance += (signed.min(1.0) - c.distance) * k;
                        for (mean, new) in c.rgb.iter_mut().zip(&color[3 * i..3 * i + 3]) {
                            *mean += (*new as f32 - *mean) * k;
                        }
                    }
                }
            }
        });
        self.blocks.extend(work);
    }

    /// The surface: at most one point per voxel, where the averaged distance changes sign, with
    /// the normal towards the camera side. `min_seen` is the number of images each place needs.
    pub fn surface(&self, min_seen: u32) -> Vec<Point3D> {
        const CORNERS: [IVec3; 8] = [
            IVec3::new(0, 0, 0), IVec3::new(1, 0, 0), IVec3::new(0, 1, 0), IVec3::new(1, 1, 0),
            IVec3::new(0, 0, 1), IVec3::new(1, 0, 1), IVec3::new(0, 1, 1), IVec3::new(1, 1, 1),
        ];
        let mut keys: Vec<IVec3> = self.blocks.keys().copied().collect();
        keys.sort_by_key(|k| k.to_array());
        keys.par_iter()
            .flat_map_iter(|key| {
                // The block and its neighbours on the far sides, which hold the last corners.
                let near: [Option<&[Voxel]>; 8] = std::array::from_fn(|i| self.blocks.get(&(*key + CORNERS[i])).map(|b| &b[..]));
                let mut out = Vec::new();
                for i in 0..CELLS as i32 {
                    let at = IVec3::new(i % SIDE, i / SIDE % SIDE, i / (SIDE * SIDE));
                    let corner = |k: usize| -> Option<Voxel> {
                        let v = at + CORNERS[k];
                        let (b, local) = (v / SIDE, v % SIDE);
                        near[(b.x + 2 * b.y + 4 * b.z) as usize].map(|block| block[cell(local)]).filter(|c| c.seen >= min_seen)
                    };
                    let mut c = [Voxel::default(); 8];
                    if !(0..8).all(|k| corner(k).map(|v| c[k] = v).is_some()) {
                        continue;
                    }
                    if let Some(p) = cell_point(&c, (*key * SIDE + at).as_vec3(), self.voxel) {
                        out.push(p);
                    }
                }
                out
            })
            .collect()
    }
}

/// The surface point in the cube between eight voxels: the mean of where the distance changes
/// sign along its edges. Corners are numbered x + 2 y + 4 z.
fn cell_point(c: &[Voxel; 8], origin: Vec3, voxel: f32) -> Option<Point3D> {
    let offset = |k: usize| Vec3::new((k & 1) as f32, (k >> 1 & 1) as f32, (k >> 2 & 1) as f32);
    let (mut sum, mut rgb, mut n) = (Vec3::ZERO, Vec3::ZERO, 0.0);
    for a in 0..8usize {
        for axis in [1usize, 2, 4] {
            let b = a | axis;
            if a & axis != 0 || (c[a].distance > 0.0) == (c[b].distance > 0.0) {
                continue;
            }
            let step = c[b].distance - c[a].distance;
            if step.abs() > MAX_STEP {
                return None;
            }
            let t = -c[a].distance / step;
            sum += offset(a).lerp(offset(b), t);
            rgb += Vec3::from(c[a].rgb).lerp(Vec3::from(c[b].rgb), t);
            n += 1.0;
        }
    }
    if n == 0.0 {
        return None;
    }
    let slope = |axis: usize| (0..8).filter(|k| k & axis == 0).map(|k| c[k | axis].distance - c[k].distance).sum::<f32>();
    let normal = Vec3::new(slope(1), slope(2), slope(4)).try_normalize()?;
    let rgb = (rgb / n).round();
    let seen = c.iter().map(|v| v.seen).min().unwrap_or(0);
    let mut p = Point3D::new(((origin + sum / n) * voxel).to_array())
        .with_normal(normal.to_array())
        .with_color(ColorRgba::new(rgb.x as u8, rgb.y as u8, rgb.z as u8, 255));
    p.confidence = seen as f32;
    Some(p)
}
