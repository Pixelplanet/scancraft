//! The CPU volume and the reference kernel.

use crate::blocks::{check_budget, slot_bytes, SlotKey, SlotPlan, BRICK, SLOT_VOXELS};
use crate::config::{TsdfConfig, TsdfError};
use crate::frame::{decode_normal, FrameParams, FrameTexels};
use crate::memory::PeakEstimate;
use glam::{IVec3, Vec3};
use rayon::prelude::*;
use std::time::Instant;

/// Frames a volume can hold: the vote counters have 16 bits.
pub const MAX_FRAMES: u32 = 65_535;
/// Units of [`Voxel::s`] per mm.
pub const SD_UNIT: f32 = 1024.0;

/// Nothing nearer to the sensor than this is touched, mm.
const NEAR_MM: f32 = 50.0;
/// Depth step above which neighbouring pixels are not interpolated, and the ray distance a free
/// vote needs: an absolute part and one growing with the depth.
const STEP_MM: f32 = 1.5;
const FREE_MM: f32 = 1.0;
const PER_DEPTH: f32 = 0.004;
/// Smallest cosine used to turn a ray distance into a plane distance.
const MIN_PLANE_COS: f32 = 0.05;
/// Largest plane distance between a foot point and the surface measured there, mm.
const FOOT_MM: f32 = 0.4;

/// One voxel of one direction: integer sums, so frames can be added in any order and taken out
/// again exactly.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Voxel {
    /// Sum of the signed distances in 1/1024 mm, each rounded. Positive is outside.
    pub s: i32,
    /// Surface votes in the low 16 bits, free votes in the high 16 bits.
    pub nf: u32,
}

impl Voxel {
    /// Frames that measured a surface near this voxel.
    #[inline]
    pub fn votes(self) -> u32 {
        self.nf & 0xffff
    }

    /// Frames that saw through this voxel.
    #[inline]
    pub fn free(self) -> u32 {
        self.nf >> 16
    }

    /// Mean signed distance, mm. Not finite without a vote.
    #[inline]
    pub fn mean_mm(self) -> f32 {
        self.s as f32 / (SD_UNIT * self.votes() as f32)
    }
}

/// A volume with a slot set fixed when it is made. Fusing the same frames in any order gives the
/// same words, and un-fusing a frame gives the words of a volume that never saw it.
pub struct CpuVolume {
    keys: Vec<SlotKey>,
    slots: Vec<[Voxel; SLOT_VOXELS]>,
    voxel_mm: f32,
    frames: u32,
    pub(crate) peak: PeakEstimate,
    pub(crate) lost_area_mm2: f64,
    pub(crate) plan_seconds: f64,
    pub(crate) integrate_seconds: f64,
}

impl CpuVolume {
    /// Allocates the planned slots. Refuses a plan whose expected peak is over the budget.
    pub fn new(plan: &SlotPlan, cfg: &TsdfConfig) -> Result<Self, TsdfError> {
        check_budget(plan, cfg)?;
        debug_assert!(plan.keys.windows(2).all(|k| k[0] < k[1]), "slot keys must be sorted and unique");
        Ok(Self {
            keys: plan.keys.clone(),
            slots: vec![[Voxel::default(); SLOT_VOXELS]; plan.keys.len()],
            voxel_mm: plan.voxel_mm,
            frames: 0,
            peak: plan.peak,
            lost_area_mm2: plan.lost_area_mm2,
            plan_seconds: plan.seconds,
            integrate_seconds: 0.0,
        })
    }

    /// Adds a frame. The volume's own voxel size counts, whatever `p` was prepared for.
    pub fn integrate(&mut self, f: &FrameTexels, p: &FrameParams) -> Result<(), TsdfError> {
        if self.frames >= MAX_FRAMES {
            return Err(TsdfError::TooManyFrames);
        }
        self.run(f, p, false);
        self.frames += 1;
        Ok(())
    }

    /// Takes out a frame that was added with the same texels and parameters.
    pub fn unfuse(&mut self, f: &FrameTexels, p: &FrameParams) {
        assert!(self.frames > 0, "no frame to take out");
        self.run(f, p, true);
        self.frames -= 1;
    }

    /// The voxels of every slot, in the order of [`keys`](Self::keys). Voxel `(x, y, z)` of a slot
    /// is entry `x + 8 * (y + 8 * z)` and sits at `(brick * 8 + (x, y, z)) * voxel_mm`.
    pub fn slots(&self) -> &[[Voxel; SLOT_VOXELS]] {
        &self.slots
    }

    /// Sorted.
    pub fn keys(&self) -> &[SlotKey] {
        &self.keys
    }

    pub fn voxel_mm(&self) -> f32 {
        self.voxel_mm
    }

    /// Frames in the volume.
    pub fn frames(&self) -> u32 {
        self.frames
    }

    /// Memory of the slots and their keys.
    pub fn bytes(&self) -> u64 {
        slot_bytes(self.keys.len())
    }

    fn run(&mut self, f: &FrameTexels, p: &FrameParams, subtract: bool) {
        let t = Instant::now();
        assert_eq!(f.texels.len(), f.width as usize * f.height as usize, "frame size");
        assert_eq!(p.width_height_subtract_pad[..2], [f.width, f.height], "frame size");
        let frame = Frame::new(f, p.with_voxel(self.voxel_mm).with_subtract(subtract));
        self.slots.par_iter_mut().zip(&self.keys).with_min_len(16).for_each(|(slot, key)| {
            if frame.may_touch(key.brick) {
                frame.fuse_slot(slot, key);
            }
        });
        self.integrate_seconds += t.elapsed().as_secs_f64();
    }
}

/// A frame as the kernel sees it.
struct Frame<'a> {
    texels: &'a [[u32; 2]],
    p: FrameParams,
    size: (i32, i32),
    /// Inward normals (sensor frame) of the four sides of the viewing pyramid.
    sides: [Vec3; 4],
    /// Beyond this depth every voxel is behind the surface.
    far_mm: f32,
}

impl<'a> Frame<'a> {
    fn new(f: &'a FrameTexels, p: FrameParams) -> Self {
        let [fx, fy, cx, cy] = p.fx_fy_cx_cy;
        let (w, h) = (f.width as f32, f.height as f32);
        // Pixel u covers u - 0.5 .. u + 0.5.
        let sides = [
            Vec3::new(fx, cx + 0.5, 0.0),
            Vec3::new(-fx, w - 0.5 - cx, 0.0),
            Vec3::new(0.0, cy + 0.5, -fy),
            Vec3::new(0.0, h - 0.5 - cy, fy),
        ]
        .map(Vec3::normalize);
        let deepest = f.texels.par_iter().map(|t| t[0] & 0xffff).max().unwrap_or(0) as f32 * p.h_tau_cap_scale[3];
        let far_mm = deepest + p.h_tau_cap_scale[1] / MIN_PLANE_COS + 1.0;
        Self { texels: &f.texels, p, size: (f.width as i32, f.height as i32), sides, far_mm }
    }

    #[inline(always)]
    fn to_sensor(&self, p: Vec3) -> Vec3 {
        let m = &self.p.minv;
        let row = |r: &[f32; 4]| r[0] * p.x + r[1] * p.y + r[2] * p.z + r[3];
        Vec3::new(row(&m[0]), row(&m[1]), row(&m[2]))
    }

    /// False only if no voxel of the brick can change: a speed-up, never a rule.
    fn may_touch(&self, brick: IVec3) -> bool {
        let h = self.p.h_tau_cap_scale[0];
        let half = 0.5 * (BRICK - 1) as f32;
        let c = self.to_sensor((brick * BRICK).as_vec3() * h + Vec3::splat(half * h));
        let r = half * h * 1.7321 + 0.05;
        c.y + r >= NEAR_MM && c.y - r <= self.far_mm && self.sides.iter().all(|s| s.dot(c) >= -r)
    }

    /// Word 0 of a pixel, or 0 (unknown) outside the image.
    #[inline(always)]
    fn word(&self, u: i32, v: i32) -> u32 {
        if u < 0 || v < 0 || u >= self.size.0 || v >= self.size.1 {
            return 0;
        }
        self.texels[(v * self.size.0 + u) as usize][0]
    }

    fn fuse_slot(&self, slot: &mut [Voxel; SLOT_VOXELS], key: &SlotKey) {
        let h = self.p.h_tau_cap_scale[0];
        let subtract = self.p.width_height_subtract_pad[2] != 0;
        let base = key.brick * BRICK;
        let mut i = 0;
        for z in 0..BRICK {
            for y in 0..BRICK {
                for x in 0..BRICK {
                    let p = (base + IVec3::new(x, y, z)).as_vec3() * h;
                    if let Some((s, nf)) = self.vote(p, key.dir) {
                        let v = &mut slot[i];
                        if subtract {
                            v.s -= s;
                            v.nf -= nf;
                        } else {
                            v.s += s;
                            v.nf += nf;
                        }
                    }
                    i += 1;
                }
            }
        }
    }

    /// What this frame adds to the voxel at world position `p` in direction `dir`: the distance in
    /// 1/1024 mm and one surface vote, or one free vote, or nothing.
    #[inline(always)]
    fn vote(&self, p: Vec3, dir: u8) -> Option<(i32, u32)> {
        const SURFACE: u32 = 1;
        const FREE: u32 = 1 << 16;
        let [fx, fy, cx, cy] = self.p.fx_fy_cx_cy;
        let [_, tau, cap, scale] = self.p.h_tau_cap_scale;

        let q = self.to_sensor(p);
        if q.y < NEAR_MM {
            return None;
        }
        let (fu, fv) = (fx * q.x / q.y + cx, cy - fy * q.z / q.y);
        let (u, v) = ((fu + 0.5).floor() as i32, (fv + 0.5).floor() as i32);
        let word = self.word(u, v);
        let raw = word & 0xffff;
        if raw == 0 {
            return None; // Unknown, never free.
        }
        let nearest = raw as f32 * scale;
        let d = self.interpolated(fu, fv, nearest, scale).unwrap_or(nearest);
        let r = d - q.y;
        let free = r > FREE_MM + PER_DEPTH * d;
        let mask = word >> 16;
        if mask == 0 {
            return (r > tau && free).then_some((0, FREE));
        }

        let on = q / q.y;
        let len = on.length();
        let n = decode_normal(self.texels[(v * self.size.0 + u) as usize][1]);
        let facing = -n.dot(on);
        // Distance to the plane through the measured point, positive in front.
        let sd = r * facing.max(MIN_PLANE_COS * len);
        if sd > tau {
            return free.then_some((0, FREE));
        }
        if sd < -tau || mask >> dir & 1 == 0 {
            return None; // Behind the surface is unknown.
        }
        if r.abs() > cap {
            // A slanted view far from the measured point: is the plane really there, or does it
            // end before it gets below this voxel?
            let foot = q - n * sd;
            let u2 = (fx * foot.x / foot.y + cx + 0.5).floor() as i32;
            let v2 = (cy - fy * foot.z / foot.y + 0.5).floor() as i32;
            let raw2 = self.word(u2, v2) & 0xffff;
            if raw2 == 0 || (raw2 as f32 * scale - foot.y).abs() * (facing / len) > FOOT_MM {
                return None;
            }
        }
        Some(((sd * SD_UNIT + 0.5).floor() as i32, SURFACE))
    }

    /// Bilinear depth at a sub-pixel position, if all four pixels are measured and lie on one
    /// surface.
    #[inline(always)]
    fn interpolated(&self, fu: f32, fv: f32, nearest: f32, scale: f32) -> Option<f32> {
        let (u0, v0) = (fu.floor(), fv.floor());
        let (u, v) = (u0 as i32, v0 as i32);
        let raw = [self.word(u, v), self.word(u + 1, v), self.word(u, v + 1), self.word(u + 1, v + 1)].map(|w| w & 0xffff);
        if raw.contains(&0) {
            return None;
        }
        let d = raw.map(|r| r as f32 * scale);
        let lo = d[0].min(d[1]).min(d[2].min(d[3]));
        let hi = d[0].max(d[1]).max(d[2].max(d[3]));
        if hi - lo > STEP_MM + PER_DEPTH * nearest {
            return None;
        }
        let (a, b) = (fu - u0, fv - v0);
        let top = d[0] + (d[1] - d[0]) * a;
        let bottom = d[2] + (d[3] - d[2]) * a;
        Some(top + (bottom - top) * b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::prepare_frame;
    use glam::Quat;
    use scancraft_core::{DepthMap, PinholeIntrinsics, Transform};

    #[test]
    fn skipped_bricks_would_not_have_changed() {
        // A slanted wall with a step, seen by a small wide camera inside a cloud of bricks.
        let (w, h) = (96u32, 80u32);
        let data = (0..w * h).map(|i| (1_500 + 4 * (i % w) + if i / w > 40 { 300 } else { 0 }) as u16).collect();
        let k = PinholeIntrinsics { fx: 90.0, fy: 95.0, cx: 40.2, cy: 45.7 };
        let depth = DepthMap::new(w, h, 0.1, data).with_intrinsics(k);
        let points: Vec<(Vec3, Vec3)> =
            depth.to_point_cloud(0.0, 1e4).points.iter().map(|p| (p.position.into(), p.normal.into())).collect();
        let pose = Transform::from_rotation_translation(Quat::from_rotation_z(0.7) * Quat::from_rotation_x(-0.4), Vec3::new(20.0, -35.0, 10.0));
        let cfg = TsdfConfig::offline();
        let (texels, params, stats) = prepare_frame(&depth, &points, None, &pose, &cfg).unwrap();
        assert!(stats.matched - stats.grazing > 5_000, "{stats:?}");

        let frame = Frame::new(&texels, params);
        let (mut skipped, mut changed) = (0, 0);
        for i in 0..60_000i32 {
            // Pseudo-random bricks within ±256 mm.
            let r = (i as u32).wrapping_mul(0x9E37_79B9).rotate_left(13).wrapping_mul(0x85EB_CA6B);
            let brick = IVec3::new((r % 160) as i32 - 80, (r >> 8) as i32 % 160 - 80, (r >> 20) as i32 % 160 - 80);
            let mut slot = [Voxel::default(); SLOT_VOXELS];
            frame.fuse_slot(&mut slot, &SlotKey { brick, dir: (i % 6) as u8 });
            let touched = slot.iter().any(|v| *v != Voxel::default());
            changed += touched as usize;
            if !frame.may_touch(brick) {
                skipped += 1;
                assert!(!touched, "brick {brick} was skipped but changes");
            }
        }
        println!("{skipped} skipped, {changed} changed of 60000");
        assert!(skipped > 20_000 && changed > 500);
    }

    /// 65 x 65 pixels, the sensor frame is the world, 1/16 mm per depth unit: distances on the axis
    /// are exact in f32.
    const SMALL: PinholeIntrinsics = PinholeIntrinsics { fx: 500.0, fy: 500.0, cx: 32.0, cy: 32.0 };

    /// Word 0 from `word(u)`, normals squarely towards the sensor.
    fn small_frame(word: impl Fn(u32) -> u32) -> (FrameTexels, FrameParams) {
        let depth = DepthMap::new(65, 65, 0.0625, vec![4800; 65 * 65]).with_intrinsics(SMALL);
        let (mut t, p, _) = prepare_frame(&depth, &[], None, &Transform::default(), &TsdfConfig::offline()).unwrap();
        t.texels.iter_mut().enumerate().for_each(|(i, x)| *x = [word(i as u32 % 65), crate::encode_normal(-Vec3::Y)]);
        (t, p)
    }

    #[test]
    fn votes_worked_out_by_hand() {
        const FREE: Option<(i32, u32)> = Some((0, 1 << 16));
        let surface = |s: i32| Some((s, 1));
        // A wall at 300 mm that faces -Y only (bit 3). τ is 1.2 mm.
        let (t, p) = small_frame(|_| 4800 | 0b1000 << 16);
        let f = Frame::new(&t, p);
        let at = |mm_before: f32| f.vote(Vec3::Y * (300.0 - mm_before), 3);
        assert_eq!(at(0.5), surface(512));
        // Rounded with floor(x + 0.5): -102.5 to -102 (not away from zero), -102.75 to -103.
        assert_eq!(at(-102.5 / 1024.0), surface(-102));
        assert_eq!(at(-102.75 / 1024.0), surface(-103));
        assert_eq!(at(102.5 / 1024.0), surface(103));
        assert_eq!((at(1.1875), at(-1.1875)), (surface(1216), surface(-1216)));
        assert_eq!(at(-1.25), None, "behind the surface is unknown");
        // Free from 1 mm + 0.4 % of 300 mm = 2.2 mm on.
        assert_eq!((at(1.25), at(2.125), at(2.25), at(200.0)), (None, None, FREE, FREE));
        assert_eq!(at(251.0), None, "nearer than 50 mm");
        assert_eq!((f.vote(Vec3::Y * 299.5, 2), f.vote(Vec3::Y * 297.0, 2)), (None, FREE));

        // Measured but not fused: free votes only.
        let (t, p) = small_frame(|_| 4800);
        let f = Frame::new(&t, p);
        assert_eq!([0.5, 1.25, 2.125, 2.25].map(|d| f.vote(Vec3::Y * (300.0 - d), 3)), [None, None, None, FREE]);

        // A depth step between the columns 32 and 33, seen a quarter of a pixel off column 32:
        // interpolated up to 1.5 mm + 0.4 % of 300 mm = 2.7 mm.
        for (step, expected) in [(42, 672), (43, 688), (44, 0), (-42, -672), (-44, 0)] {
            let (t, p) = small_frame(|u| (4800 + if u > 32 { step } else { 0 }) as u32 | 0b1000 << 16);
            let got = Frame::new(&t, p).vote(Vec3::new(0.25 * 300.0 / 500.0, 300.0, 0.0), 3).unwrap();
            assert!((got.0 - expected).abs() <= 1 && got.1 == 1, "{step}: {got:?}");
        }
    }

    #[test]
    fn slots_reach_half_a_voxel_past_the_band() {
        // The band of a wall at 299.5 mm ends at 300.7, the next brick begins at 300.8 mm.
        let (t, p) = small_frame(|_| 4792 | 0b1000 << 16);
        let keys = crate::touched_slots(&t, &p, &Transform::default());
        let y: std::collections::BTreeSet<i32> = keys.iter().map(|k| k.brick.y).collect();
        assert_eq!(y.into_iter().collect::<Vec<_>>(), [93, 94]);
        assert!(keys.iter().all(|k| k.dir == 3));
    }
}
