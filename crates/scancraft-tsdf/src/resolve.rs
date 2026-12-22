//! From the votes of six directions to one field per brick, and from there to a mesh.

use crate::blocks::{SlotKey, BRICK, BRICK_LIMIT, SLOT_VOXELS};
use crate::config::{TsdfConfig, TsdfError};
use crate::cpu::{CpuVolume, Voxel, SD_UNIT};
use glam::IVec3;
use rayon::prelude::*;
use scancraft_mesh::{BlockMesher, Extracted};
use serde::{Deserialize, Serialize};
use std::time::Instant;

/// A surface voxel with fewer votes counts as seen by too few frames ([`TsdfReport::check_votes`]).
/// Calibrated together with [`MAX_FEW_VOTES_SHARE`] on synthetic scans and frozen: thin fins from 40
/// frames all round, the one case that failed for lack of frames, have 0.56-0.66 of their surface
/// below 12 votes, parts with enough well-placed frames at most 0.14
/// (`docs/reports/2026-12-22-tsdf-stage1.md`).
pub const FEW_VOTES: u16 = 12;
/// Largest share of the surface below [`FEW_VOTES`] a pass may have.
pub const MAX_FEW_VOTES_SHARE: f32 = 0.3;
/// Values that agree within this many voxels are averaged.
const AGREE_VOXELS: f32 = 0.5;
/// Shifts the range of half a voxel to either side of the surface in which a voxel counts as a
/// surface voxel, mm. Of a face midway between two planes of voxels exactly one is counted then;
/// rounding would put both just outside.
const SURFACE_SHIFT_MM: f32 = 2.0 / SD_UNIT;
/// Free votes per surface vote above which a direction is ignored.
const MAX_FREE: u32 = 2;
/// Votes from which the histogram of [`TsdfReport`] counts in one bin.
const HISTOGRAM_BINS: usize = 256;
/// Pieces with fewer triangles are noise.
const MIN_TRIANGLES: usize = 24;

/// Numbers of one fusion run.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct TsdfReport {
    pub voxel_mm: f32,
    pub frames: u32,
    pub slots: usize,
    /// Peak memory promised by the plan, and the largest use that was added up from the real
    /// buffer sizes. The second one leaves out the frames in RAM, which belong to the caller.
    pub expected_peak_bytes: u64,
    pub measured_peak_bytes: u64,
    /// Fragments removed from the mesh.
    pub dropped_components: usize,
    pub dropped_area_mm2: f64,
    /// Surface that only one frame saw and that got no slots.
    pub lost_area_mm2: f64,
    /// Share of the surface voxels with fewer than [`FEW_VOTES`] votes.
    pub few_votes_share: f32,
    /// Surface voxels (measured within half a voxel of the surface) by the votes of their best
    /// direction; the last entry holds everything from there up. Entry 1 also holds the surface
    /// without slots (`lost_area_mm2`), as the voxels it would have had.
    pub votes: Vec<u64>,
    pub plan_seconds: f64,
    pub integrate_seconds: f64,
    pub resolve_seconds: f64,
    pub extract_seconds: f64,
}

impl TsdfReport {
    /// Share of the surface voxels with fewer than `min_votes` votes, 1 if there is no surface.
    pub fn share_below(&self, min_votes: u16) -> f32 {
        let total: u64 = self.votes.iter().sum();
        let few: u64 = self.votes.iter().take(min_votes as usize).sum();
        if total == 0 {
            return 1.0;
        }
        few as f32 / total as f32
    }

    /// Refuses a pass with more than `max_share` of its surface seen by too few frames. The
    /// calibrated limit is [`MAX_FEW_VOTES_SHARE`].
    pub fn check_votes(&self, max_share: f32) -> Result<(), TsdfError> {
        let share = self.share_below(FEW_VOTES);
        if share > max_share {
            return Err(TsdfError::TooFewViews { share });
        }
        Ok(())
    }
}

/// A brick and the field values of its voxels, as [`BlockMesher::push_layer`] takes them.
pub type ResolvedBrick = (IVec3, Box<[f32; SLOT_VOXELS]>);

/// One field per brick for all bricks with this brick x, sorted by y, z: the signed distance in
/// mm, `NaN` where nothing is known and `+INFINITY` where frames only saw through. Bricks without
/// any value are left out. Values are laid out like the voxels of a slot.
pub fn resolve_layer(v: &CpuVolume, brick_x: i32, cfg: &TsdfConfig) -> Vec<ResolvedBrick> {
    resolve_counted(v, brick_x, cfg).0
}

fn resolve_counted(v: &CpuVolume, brick_x: i32, cfg: &TsdfConfig) -> (Vec<ResolvedBrick>, Vec<u64>) {
    let keys = v.keys();
    let first = keys.partition_point(|k| k.brick.x < brick_x);
    let last = keys.partition_point(|k| k.brick.x <= brick_x);
    let bricks: Vec<&[SlotKey]> = keys[first..last].chunk_by(|a, b| a.brick == b.brick).collect();
    let starts: Vec<usize> = bricks
        .iter()
        .scan(first, |next, b| {
            let start = *next;
            *next += b.len();
            Some(start)
        })
        .collect();
    let resolved: Vec<_> = bricks
        .par_iter()
        .zip(&starts)
        .map(|(b, &start)| {
            let slots = &v.slots()[start..start + b.len()];
            let mut votes = Vec::new();
            let mut out = Box::new([f32::NAN; SLOT_VOXELS]);
            let mut any = false;
            for (i, o) in out.iter_mut().enumerate() {
                let mut dirs = [Voxel::default(); 6];
                for (d, s) in dirs.iter_mut().zip(slots) {
                    *d = s[i];
                }
                let dirs = &dirs[..slots.len()];
                *o = resolve_voxel(dirs, v.voxel_mm(), cfg);
                any |= !o.is_nan();
                if let Some(best) = dirs.iter().filter(|d| d.votes() > 0).max_by_key(|d| d.votes()) {
                    if (best.mean_mm() - SURFACE_SHIFT_MM).abs() <= 0.5 * v.voxel_mm() {
                        votes.push(best.votes());
                    }
                }
            }
            (any.then_some((b[0].brick, out)), votes)
        })
        .collect();
    let mut histogram = vec![0u64; HISTOGRAM_BINS];
    let mut layer = Vec::with_capacity(resolved.len());
    for (b, votes) in resolved {
        layer.extend(b);
        for n in votes {
            histogram[(n as usize).min(HISTOGRAM_BINS - 1)] += 1;
        }
    }
    (layer, histogram)
}

/// One value from the directions that have a slot here.
pub(crate) fn resolve_voxel(dirs: &[Voxel], voxel_mm: f32, cfg: &TsdfConfig) -> f32 {
    let most = dirs.iter().map(|d| d.votes()).max().unwrap_or(0);
    let need = (cfg.min_obs.max(1) as f32).max(cfg.min_share * most as f32);
    let valid = || dirs.iter().filter(|d| d.votes() as f32 >= need && d.free() <= MAX_FREE * d.votes());
    // The nearest face counts: the smallest value outside, or else the one least deep inside.
    let reference = valid().map(|d| d.mean_mm()).reduce(|a, b| match (a >= 0.0, b >= 0.0) {
        (true, true) => a.min(b),
        (false, false) => a.max(b),
        (true, false) => a,
        (false, true) => b,
    });
    let Some(reference) = reference else {
        let free = dirs.iter().map(|d| d.free()).max().unwrap_or(0);
        return if free >= 2 && free > most { f32::INFINITY } else { f32::NAN };
    };
    let (mut sum, mut n) = (0f32, 0f32);
    for d in valid() {
        let value = d.mean_mm();
        if (value - reference).abs() <= AGREE_VOXELS * voxel_mm {
            sum += value * d.votes() as f32;
            n += d.votes() as f32;
        }
    }
    sum / n
}

/// Meshes the volume, one brick layer at a time. Only fragments of a few triangles are dropped.
pub fn mesh(v: &CpuVolume, cfg: &TsdfConfig) -> (Extracted, TsdfReport) {
    let mut report = TsdfReport {
        voxel_mm: v.voxel_mm(),
        frames: v.frames(),
        slots: v.keys().len(),
        expected_peak_bytes: v.peak.total(),
        lost_area_mm2: v.lost_area_mm2,
        votes: vec![0; HISTOGRAM_BINS],
        plan_seconds: v.plan_seconds,
        integrate_seconds: v.integrate_seconds,
        ..Default::default()
    };
    // One frame a spot: a surface of area A crosses A / h² voxels.
    report.votes[1] = (v.lost_area_mm2 / (v.voxel_mm() as f64).powi(2)).round() as u64;
    // The mesher wants coordinates from 0 on.
    let corner = v.keys().iter().map(|k| k.brick).reduce(|a, b| a.min(b)).unwrap_or(IVec3::ZERO);
    debug_assert!(corner.min_element() >= -BRICK_LIMIT);
    let mut mesher = BlockMesher::new((corner * BRICK).as_vec3() * v.voxel_mm(), v.voxel_mm());
    let mut next = 0;
    while let Some(k) = v.keys().get(next) {
        let x = k.brick.x;
        next += v.keys()[next..].partition_point(|k| k.brick.x == x);
        let t = Instant::now();
        let (mut layer, votes) = resolve_counted(v, x, cfg);
        report.votes.iter_mut().zip(votes).for_each(|(a, b)| *a += b);
        layer.iter_mut().for_each(|b| b.0 -= corner);
        report.resolve_seconds += t.elapsed().as_secs_f64();
        let t = Instant::now();
        mesher.push_layer(layer);
        report.extract_seconds += t.elapsed().as_secs_f64();
    }
    let t = Instant::now();
    let out = mesher.finish(MIN_TRIANGLES, 0.0);
    report.extract_seconds += t.elapsed().as_secs_f64();
    report.measured_peak_bytes = v.bytes() + out.peak_bytes as u64;
    report.dropped_components = out.dropped_components;
    report.dropped_area_mm2 = out.dropped_area_mm2;
    report.few_votes_share = report.share_below(FEW_VOTES);
    (out, report)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn votes(n: u32, mm: f32, free: u32) -> Voxel {
        Voxel { s: (mm * 1024.0).round() as i32 * n as i32, nf: n | free << 16 }
    }

    fn resolve(dirs: &[Voxel]) -> f32 {
        resolve_voxel(dirs, 0.4, &TsdfConfig::offline())
    }

    #[test]
    fn few_votes_do_not_beat_many() {
        let v = resolve(&[votes(100, -0.40, 0), votes(2, 0.05, 0)]);
        assert!((v + 0.40).abs() < 1e-3, "{v}");
        // With a quarter of the votes the nearer face counts.
        let v = resolve(&[votes(100, -0.40, 0), votes(25, 0.05, 0)]);
        assert!((v - 0.05).abs() < 1e-3, "{v}");
    }

    #[test]
    fn directions_are_combined_by_the_nearest_face() {
        // Inside a sheet: the nearer face, not the mean.
        assert!((resolve(&[votes(9, -0.3, 0), votes(9, -0.7, 0)]) + 0.3).abs() < 1e-3);
        // In front of one face the other one is far inside.
        assert!((resolve(&[votes(9, -1.1, 0), votes(9, 0.2, 0)]) - 0.2).abs() < 1e-3);
        // Directions that see the same face are averaged by their votes.
        assert!((resolve(&[votes(30, 0.10, 0), votes(10, 0.18, 0)]) - 0.12).abs() < 2e-3);
        // A distance of zero is outside.
        assert_eq!(resolve(&[votes(9, 0.0, 0), votes(9, -0.5, 0)]), 0.0);
    }

    #[test]
    fn free_votes_decide_only_where_no_surface_was_measured() {
        assert!(resolve(&[]).is_nan());
        assert!(resolve(&[votes(1, 0.1, 0)]).is_nan(), "one vote is not enough");
        assert!(resolve(&[votes(0, 0.0, 1)]).is_nan(), "one free vote is not enough");
        assert_eq!(resolve(&[votes(0, 0.0, 2)]), f32::INFINITY);
        // Up to two free votes per surface vote are tolerated.
        assert!((resolve(&[votes(5, 0.1, 10)]) - 0.1).abs() < 1e-3);
        assert_eq!(resolve(&[votes(5, 0.1, 11)]), f32::INFINITY);
        assert!(resolve(&[votes(1, 0.1, 1), votes(1, -0.1, 0)]).is_nan());
    }
}
