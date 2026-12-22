//! From a depth image and the points that were really fused to what the kernel reads.

use crate::config::{tau_mm, TsdfConfig, TsdfError};
use glam::{DMat3, DQuat, Vec3};
use scancraft_core::{BackProjection, DepthMap, EdgeFilter, Transform};

/// Views flatter than this (cosine between normal and viewing ray, about 80°) do not vote for a
/// surface.
pub const MIN_COS: f32 = 0.17;
/// A world direction takes part if the normal's component along it is within this of the largest.
const DIR_BAND: f32 = 0.10;
/// A normal this close to the viewing ray (1 - cosine) may be the back-projection's fallback.
const FALLBACK_EPS: f32 = 1e-6;
/// Pixels between the samples of a normal's tangents in [`DepthMap::to_point_cloud_with`].
const TANGENT_SPAN: usize = 2;

/// One prepared frame, 8 bytes per pixel, row-major.
///
/// Word 0 is `raw depth | direction mask << 16`, word 1 the sensor-frame normal
/// ([`encode_normal`]). A raw depth of 0 is unknown; raw depth with an empty mask votes for free
/// space only; mask bits 0..5 are the world directions +X -X +Y -Y +Z -Z.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FrameTexels {
    pub width: u32,
    pub height: u32,
    pub texels: Vec<[u32; 2]>,
}

/// Everything else the kernel needs for one frame (96 bytes, a GPU uniform).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct FrameParams {
    /// Rows of the world-to-sensor transform.
    pub minv: [[f32; 4]; 3],
    pub fx_fy_cx_cy: [f32; 4],
    /// Voxel size, truncation, the ray distance above which the foot point is checked, mm per raw
    /// depth unit.
    pub h_tau_cap_scale: [f32; 4],
    pub width_height_subtract_pad: [u32; 4],
}

impl FrameParams {
    /// The same frame for another voxel size.
    pub fn with_voxel(mut self, voxel_mm: f32) -> Self {
        let tau = tau_mm(voxel_mm);
        self.h_tau_cap_scale = [voxel_mm, tau, 1.5 * tau, self.h_tau_cap_scale[3]];
        self
    }

    pub(crate) fn with_subtract(mut self, subtract: bool) -> Self {
        self.width_height_subtract_pad[2] = subtract as u32;
        self
    }
}

/// What became of a frame's points and pixels.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PrepStats {
    pub fused_points: usize,
    /// Fused points that belong to a usable pixel of this depth image. The rest (held back from an
    /// earlier frame, or on a pixel the edge filter rejects) cannot vote.
    pub matched: usize,
    /// Pixels with a fused point but seen too flat to vote for a surface.
    pub grazing: usize,
    /// Pixels with a fused point whose normal is only the viewing direction.
    pub fallback_normals: usize,
    /// Pixels that vote for free space only, for whatever reason (including the two above).
    pub free_only: usize,
}

/// Octahedral normal, 16 bits per coordinate. The axes and zero are exact.
pub fn encode_normal(n: Vec3) -> u32 {
    let n = n / (n.x.abs() + n.y.abs() + n.z.abs()).max(1e-20);
    let (mut x, mut y) = (n.x, n.y);
    if n.z < 0.0 {
        (x, y) = ((1.0 - n.y.abs()) * sign(n.x), (1.0 - n.x.abs()) * sign(n.y));
    }
    let q = |v: f32| ((v + 1.0) * 32767.0 + 0.5).floor().clamp(0.0, 65534.0) as u32;
    q(x) | q(y) << 16
}

/// Unit normal of [`encode_normal`].
#[inline]
pub fn decode_normal(w: u32) -> Vec3 {
    let x = (w & 0xffff) as f32 / 32767.0 - 1.0;
    let y = (w >> 16) as f32 / 32767.0 - 1.0;
    let z = 1.0 - x.abs() - y.abs();
    let t = (-z).max(0.0);
    Vec3::new(x - t * sign(x), y - t * sign(y), z).normalize()
}

#[inline]
fn sign(v: f32) -> f32 {
    if v < 0.0 {
        -1.0
    } else {
        1.0
    }
}

/// The world directions a surface with this unit normal votes for.
pub(crate) fn direction_mask(n_world: Vec3) -> u32 {
    let c = [n_world.x, -n_world.x, n_world.y, -n_world.y, n_world.z, -n_world.z];
    let limit = c.iter().fold(f32::MIN, |a, &b| a.max(b)) - DIR_BAND;
    (0..6).filter(|&d| c[d] >= limit).fold(0, |m, d| m | 1 << d)
}

/// Prepares one frame.
///
/// - `depth`: the depth image the tracker was given.
/// - `fused`: position and normal, sensor frame, of the points that went into the surface model,
///   before any thinning. Only their pixels vote for a surface; every other measured pixel votes
///   for the free space in front of it.
/// - `edge`: the tracker's flying-pixel filter. Pixels it rejects are unknown.
/// - `pose`: sensor to world.
pub fn prepare_frame(
    depth: &DepthMap,
    fused: &[(Vec3, Vec3)],
    edge: Option<EdgeFilter>,
    pose: &Transform,
    cfg: &TsdfConfig,
) -> Result<(FrameTexels, FrameParams, PrepStats), TsdfError> {
    let k = depth.intrinsics.ok_or(TsdfError::NoIntrinsics)?;
    if !pose.translation.is_finite() || !pose.rotation.is_finite() || !(pose.scale - Vec3::ONE).abs().cmple(Vec3::splat(1e-5)).all() {
        return Err(TsdfError::ScaledPose);
    }
    let q = pose.rotation.as_dquat();
    if (q.length() - 1.0).abs() > 1e-3 {
        return Err(TsdfError::ScaledPose);
    }
    let rot = pose_rotation(pose);
    let inv = rot.transpose();
    let t = -(inv * pose.translation.as_dvec3());
    let row = |i: usize| {
        let r = inv.row(i).as_vec3();
        [r.x, r.y, r.z, t[i] as f32]
    };
    let params = FrameParams {
        minv: [row(0), row(1), row(2)],
        fx_fy_cx_cy: [k.fx, k.fy, k.cx, k.cy],
        h_tau_cap_scale: [0.0, 0.0, 0.0, depth.scale_mm],
        width_height_subtract_pad: [depth.width, depth.height, 0, 0],
    }
    .with_voxel(cfg.voxel_mm);

    let (w, h) = (depth.width as usize, depth.height as usize);
    let usable = depth.valid_mask(&BackProjection { min_mm: 0.0, max_mm: f32::INFINITY, edge });
    let mut stats = PrepStats { fused_points: fused.len(), ..Default::default() };

    // The first fused point of each pixel. Points of this very image lie at the pixel's own depth;
    // the tolerance only covers rounding.
    let tolerance = (0.6 * depth.scale_mm).max(0.02);
    let mut point_of = vec![u32::MAX; w * h];
    for (i, (p, _)) in fused.iter().enumerate() {
        if !p.is_finite() || p.y <= 0.0 {
            continue;
        }
        let u = (k.fx * p.x / p.y + k.cx + 0.5).floor();
        let v = (k.cy - k.fy * p.z / p.y + 0.5).floor();
        if !(u >= 0.0 && v >= 0.0 && u < w as f32 && v < h as f32) {
            continue;
        }
        let j = v as usize * w + u as usize;
        if usable[j] && (depth.data[j] as f32 * depth.scale_mm - p.y).abs() <= tolerance {
            stats.matched += 1;
            if point_of[j] == u32::MAX {
                point_of[j] = i as u32;
            }
        }
    }

    let rot = rot.as_mat3();
    let has = |u: Option<usize>, v: Option<usize>| match (u, v) {
        (Some(u), Some(v)) => u < w && v < h && point_of[v * w + u] != u32::MAX,
        _ => false,
    };
    let mut texels = vec![[0u32; 2]; w * h];
    for v in 0..h {
        for u in 0..w {
            let j = v * w + u;
            if !usable[j] {
                continue;
            }
            let raw = depth.data[j] as u32;
            texels[j][0] = raw;
            stats.free_only += 1;
            let i = point_of[j];
            if i == u32::MAX {
                continue;
            }
            let Some(n) = fused[i as usize].1.try_normalize() else {
                stats.fallback_normals += 1;
                continue;
            };
            let on = Vec3::new((u as f32 - k.cx) / k.fx, 1.0, -(v as f32 - k.cy) / k.fy);
            let cos = -n.dot(on) / on.length();
            let no_tangents = || {
                let s = TANGENT_SPAN;
                !(has(Some(u + s), Some(v)) || has(u.checked_sub(s), Some(v))) || !(has(Some(u), Some(v + s)) || has(Some(u), v.checked_sub(s)))
            };
            if 1.0 - cos < FALLBACK_EPS && no_tangents() {
                stats.fallback_normals += 1;
                continue;
            }
            if cos < MIN_COS {
                stats.grazing += 1;
                continue;
            }
            stats.free_only -= 1;
            texels[j] = [raw | direction_mask(rot * n) << 16, encode_normal(n)];
        }
    }
    Ok((FrameTexels { width: depth.width, height: depth.height, texels }, params, stats))
}

pub(crate) fn pose_rotation(pose: &Transform) -> DMat3 {
    let q: DQuat = pose.rotation.as_dquat().normalize();
    DMat3::from_quat(q)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normals_survive_packing() {
        assert_eq!(std::mem::size_of::<FrameParams>(), 96);
        for a in [Vec3::X, Vec3::Y, Vec3::Z] {
            assert_eq!(decode_normal(encode_normal(a)), a);
            assert_eq!(decode_normal(encode_normal(-a)), -a);
        }
        let mut worst = 0f32;
        for i in 0..20_000 {
            let (a, z) = (i as f32 * 2.399, 1.0 - (i as f32 + 0.5) / 10_000.0);
            let r = (1.0 - z * z).sqrt();
            let n = Vec3::new(r * a.cos(), r * a.sin(), z);
            worst = worst.max(decode_normal(encode_normal(n)).distance(n));
        }
        assert!(worst < 1e-4, "{worst}");
    }

    #[test]
    fn direction_masks() {
        assert_eq!(direction_mask(Vec3::X), 0b1);
        assert_eq!(direction_mask(-Vec3::Z), 0b10_0000);
        assert_eq!(direction_mask(Vec3::ONE.normalize()), 0b01_0101);
        assert_eq!(direction_mask(Vec3::new(0.8, -0.6, 0.0)), 0b1);
        assert_eq!(direction_mask(Vec3::new(0.74, -0.67, 0.0).normalize()), 0b1001);
    }

    #[test]
    fn flat_views_do_not_vote() {
        // One fused point on the axis of a wall, with normals at given cosines to the ray.
        let k = scancraft_core::PinholeIntrinsics { fx: 500.0, fy: 500.0, cx: 4.0, cy: 4.0 };
        let depth = DepthMap::new(9, 9, 0.01, vec![30_000; 81]).with_intrinsics(k);
        for (cos, votes) in [(0.16f32, false), (0.18, true)] {
            let n = Vec3::new((1.0 - cos * cos).sqrt(), -cos, 0.0);
            let (t, _, stats) = prepare_frame(&depth, &[(Vec3::Y * 300.0, n)], None, &Transform::default(), &TsdfConfig::offline()).unwrap();
            assert_eq!((stats.matched, stats.grazing, t.texels[40][0] >> 16 != 0), (1, !votes as usize, votes), "{cos}");
        }
    }
}
