//! Passes on the two sides of a thin wall that share no surface.
//!
//! A scan from above sees only the top face of a thin bent sheet, a scan from below only the bottom
//! face; the rim is a few millimetres wide and barely seen. The feature search of
//! [`crate::global::align_global`] needs shared surface, so it finds nothing, and the thin-wall
//! logic of `align_robust` (`Quality::wall`, the outline check) only re-ranks placements the search
//! already produced.
//!
//! The trick used here: a face and the other face of the same wall have the same shape, `t` apart
//! along the normal. Moving every point of the source inwards along its own normal by `t` (and
//! flipping the normal, which then faces the same way as the target's face) gives a cloud that
//! lies *on* the target's face, so the ordinary search applies to it. The pose found for the
//! offset cloud is also the pose of the real source: the real faces then lie `t` behind the
//! target's, which is what [`crate::quality::Shell`] measures. Sign and side are not a free
//! choice: whatever the pose, the offset cloud's flipped normals are matched to target normals
//! facing the same way, so the real source always ends up *behind* the target's surface, never in
//! front of it.
//!
//! `t` is not known. A few thicknesses are tried ([`ThinWallConfig::thicknesses_mm`]); every pose
//! found is scored with the real source (a consistent wall over a large share of both passes), the
//! thickness is read off that placement, and the best one is refined with
//! [`crate::refine::refine_shell`], which estimates the thickness together with the pose.

use glam::{DQuat, DVec3};
use rayon::prelude::*;
use scancraft_core::Transform;

use crate::cloud::{downsample, downsample_to, Index};
use crate::global::{align_global, GlobalConfig, RobustAlignment};
use crate::refine::{refine_shell, ShellConfig};
use crate::quality::{contact_fraction, weakest_motion, QualityConfig};
use crate::{Agreement, Oriented, PassCloud, Verdict};

/// Settings of the thin-wall search ([`crate::RobustConfig::thin_wall`]).
#[derive(Debug, Clone)]
pub struct ThinWallConfig {
    /// The wall thicknesses the coarse search tries, mm. The measured thickness replaces them
    /// once a pose is found, so these only have to be within a few millimetres of the wall.
    pub thicknesses_mm: Vec<f32>,
    /// The thicknesses the final fit may take, mm.
    pub range_mm: (f32, f32),
    /// Feature grids tried per thickness, as factors of the base grid.
    pub voxel_factors: Vec<f32>,
    /// Both passes need at least this share of their samples paired as two faces of the wall
    /// ([`crate::quality::Shell::fraction`], forward and reverse).
    pub min_wall_fraction: f32,
    /// The wall placement must score at least this many times the ordinary result's.
    pub clearly_better: f32,
    /// An ordinary placement that is Good and consistent and covers at least this share of the
    /// moving pass ends the search; a smaller one is only replaced by a Good wall placement that
    /// covers at least this share of both passes.
    pub settled_contact: f32,
    /// At most this many of the best wall placements are refined (the others are dropped).
    pub polish: usize,
    /// Poses of different thicknesses agree when within these limits (degrees, mm RMS).
    pub agree_rotation_deg: f32,
    pub agree_offset_mm: f32,
    /// A Good, consistent ordinary placement over less than `settled_contact` of the pass is only
    /// doubted (and the wall search run) when there is a sign of a thin wall: both passes are
    /// sheet-like ([`sheet_likeness`] at most this), or one of the ordinary results pairs the
    /// passes as two faces of a wall over at least `evidence_wall_fraction` of both. A partial
    /// overlap of an ordinary part (a turntable pass 40 % over the last) shows neither.
    pub sheet_likeness_max: f32,
    pub evidence_wall_fraction: f32,
}

impl Default for ThinWallConfig {
    fn default() -> Self {
        ThinWallConfig { thicknesses_mm: vec![2.0, 4.0, 6.5], range_mm: (0.8, 8.0), voxel_factors: vec![1.0], min_wall_fraction: 0.2, clearly_better: 1.5, settled_contact: 0.6, polish: 6, agree_rotation_deg: 3.0, agree_offset_mm: 5.0, sheet_likeness_max: 0.3, evidence_wall_fraction: 0.15 }
    }
}

/// How a placement was found: through the wall.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThroughWall {
    /// Measured wall thickness, mm (the median gap of the paired faces).
    pub thickness_mm: f32,
    /// Interquartile range of that gap, mm: how even the wall is.
    pub spread_mm: f32,
    /// Share of the moving pass paired with the other face of the wall, and the same for the other
    /// pass moved onto this one.
    pub fraction: f32,
    pub reverse_fraction: f32,
    /// How many of the thicknesses tried found this pose (or one within the agreement limits).
    pub supporting: usize,
    /// How many thicknesses were tried.
    pub tried: usize,
}

impl ThroughWall {
    /// The placement rests on enough evidence to be shown as a measured one: found with at least two
    /// of the thicknesses tried, and the wall paired over at least half of both passes. Anything
    /// less is a guess.
    pub fn solid(&self) -> bool {
        self.supporting >= 2 && self.fraction.min(self.reverse_fraction) >= 0.5
    }
}

/// Whether the wall search is worth running after the `ordinary` result for this pair: the ordinary
/// result is not Good and consistent (it may be nothing, or two flanks lying on each other), or it
/// is but covers less than [`ThinWallConfig::settled_contact`] of the pass *and* something points
/// to a thin wall: see [`ThinWallConfig::sheet_likeness_max`]. A Good, consistent placement that
/// covers most of the pass, or a partial overlap of two ordinary (not sheet-like) parts, never
/// pays for the search.
pub fn wanted(source: &PassCloud, target: &PassCloud, ordinary: &RobustAlignment, config: &ThinWallConfig) -> bool {
    let best = &ordinary.best;
    if best.verdict() != Verdict::Good || !ordinary.consistent {
        return true;
    }
    if best.alignment.quality.contact() >= config.settled_contact {
        return false;
    }
    let sheets = sheet_likeness(&source.points) <= config.sheet_likeness_max && sheet_likeness(&target.points) <= config.sheet_likeness_max;
    let faces = ordinary.candidates.iter().chain(&ordinary.alternatives).any(|c| {
        let (f, r) = (c.alignment.quality.wall(), c.reverse.wall());
        f.is_some_and(|w| w.fraction >= config.evidence_wall_fraction) && r.is_some_and(|w| w.fraction >= config.evidence_wall_fraction)
    });
    sheets || faces
}

/// A pose found for the offset source.
#[derive(Debug, Clone, Copy)]
pub struct WallPose {
    /// target <- source (the real one).
    pub transform: Transform,
    /// Found by moving the target onto the offset source, then inverted.
    pub reversed: bool,
    /// Voxel of the feature run.
    pub voxel_mm: f32,
    /// The thickness this pose was found with, mm.
    pub start_mm: f32,
}

/// How sheet-like a cloud is: the spread of its points across the thinnest direction over the
/// spread across the middle one (square roots of the covariance's smallest over its middle
/// eigenvalue), 0 for a perfectly flat cloud, about 1 for a solid or a bar. A part that can be a
/// thin wall scanned from one side is flat in this sense (a 190 x 165 mm sheet with a 20 mm fold:
/// about 0.1); a turntable object is not.
pub fn sheet_likeness(points: &[Oriented]) -> f32 {
    let step = (points.len() / 20_000).max(1);
    let sample: Vec<DVec3> = points.iter().step_by(step).map(|p| p.0.as_dvec3()).collect();
    if sample.len() < 10 {
        return 1.0;
    }
    let mean = sample.iter().copied().sum::<DVec3>() / sample.len() as f64;
    let mut c = [[0.0f64; 3]; 3];
    for p in &sample {
        let d = (*p - mean).to_array();
        for (i, row) in c.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += d[i] * d[j];
            }
        }
    }
    let (values, _) = crate::eigen::eigen3(c);
    if values[1] <= 0.0 {
        return 0.0;
    }
    (values[0].max(0.0) / values[1]).sqrt() as f32
}

/// `points` moved `t` mm inwards along their normals, with the normals flipped: the other face of
/// a wall `t` thick, as the surface it is the other face of.
pub fn offset_inwards(points: &[Oriented], t: f32) -> Vec<Oriented> {
    points.iter().map(|&(p, n)| (p - n * t, -n)).collect()
}

/// The poses the ordinary search finds for the source offset by each of the thicknesses, in both
/// directions (`both_directions`), at the feature grids `base * voxel_factors`.
pub fn find_poses(source: &PassCloud, target: &PassCloud, base_voxel: f32, global: &GlobalConfig, both_directions: bool, config: &ThinWallConfig) -> Vec<WallPose> {
    let offsets: Vec<(f32, PassCloud)> = config.thicknesses_mm.iter().map(|&t| (t, PassCloud { points: offset_inwards(&source.points, t), ..Default::default() })).collect();
    let directions: &[bool] = if both_directions { &[false, true] } else { &[false] };
    let jobs: Vec<(usize, f32, bool)> = (0..offsets.len()).flat_map(|k| config.voxel_factors.iter().flat_map(move |&f| directions.iter().map(move |&r| (k, base_voxel * f, r)))).collect();
    jobs.par_iter()
        .filter_map(|&(k, voxel, reversed)| {
            let (t, offset) = &offsets[k];
            let g = GlobalConfig { voxel_mm: Some(voxel), ..global.clone() };
            let found = if reversed { align_global(target, offset, &g).map(|a| a.transform.inverse()) } else { align_global(offset, target, &g).map(|a| a.transform) };
            match found {
                Ok(transform) => Some(WallPose { transform, reversed, voxel_mm: voxel, start_mm: *t }),
                Err(e) => {
                    log::debug!("thin wall: t {t:.1} mm, voxel {voxel:.2} mm, reversed {reversed}: {e}");
                    None
                }
            }
        })
        .collect()
}

/// How many of `poses` agree with `pose` (itself included).
pub fn supporters(pose: &Transform, poses: &[WallPose], probe: &[glam::Vec3], config: &ThinWallConfig) -> usize {
    let mut starts: Vec<u32> = poses.iter().filter(|p| Agreement::between(pose, &p.transform, probe).within(config.agree_rotation_deg, config.agree_offset_mm)).map(|p| p.start_mm.to_bits()).collect();
    starts.sort_unstable();
    starts.dedup();
    starts.len()
}

/// The wall thickness (and the pose that goes with it) that fits best.
///
/// On a fold the pose and the thickness are nearly interchangeable: moving the source along the
/// fold's bisector and taking a thinner (or thicker) wall pairs the flanks just as well, and only
/// the rounded crease says which is right, by a few hundredths of a millimetre of residual. So the
/// fit is not left to estimate the thickness: it is held at each of a series of values (coarse,
/// then finer round the best), the pose fitted at each, and the thickness whose pairs agree best
/// about it is taken.
pub fn profile_thickness(source: &PassCloud, target: &PassCloud, pose: Transform, near_mm: f32, range_mm: (f32, f32)) -> (Transform, f32, f32) {
    let fit = |t: f32| refine_shell(source, target, pose, &ShellConfig { sample_mm: 2.0, max_points: 20_000, thickness_mm: Some(t), fixed_thickness: true, iterations: 5, ..ShellConfig::default() });
    let scan = |ts: Vec<f32>| -> Vec<(f32, f32, usize)> { ts.into_par_iter().map(|t| { let f = fit(t); (t, f.wall_rmse_mm, f.wall_pairs) }).collect() };
    let pick = |rows: &[(f32, f32, usize)]| -> Option<f32> {
        let most = rows.iter().map(|r| r.2).max()?;
        rows.iter().filter(|r| r.2 as f32 >= 0.9 * most as f32 && r.1.is_finite()).min_by(|a, b| a.1.total_cmp(&b.1)).map(|r| r.0)
    };
    let (lo, hi) = range_mm;
    let coarse: Vec<f32> = (0..).map(|k| lo + 0.4 * k as f32).take_while(|t| *t <= hi + 1e-3).chain(std::iter::once(near_mm)).collect();
    let rows = scan(coarse);
    let Some(t0) = pick(&rows) else { return (pose, near_mm, 1.0) };
    let fine: Vec<f32> = (-4..=4).map(|k| (t0 + 0.1 * k as f32).clamp(lo, hi)).collect();
    let t1 = pick(&scan(fine)).unwrap_or(t0);
    let f = refine_shell(source, target, pose, &ShellConfig { thickness_mm: Some(t1), ..ShellConfig::default() });
    // How well the data pins the thickness: the wall residual 1.2 mm either way over the residual at
    // the best. About 1 when the pose and the thickness trade off freely (a smooth dome).
    let at = |t: f32| rows.iter().filter(|r| r.1.is_finite() && (r.0 - t).abs() < 0.21).map(|r| r.1).fold(f32::INFINITY, f32::min);
    let best = at(t0);
    let sides: Vec<f32> = [t0 - 1.2, t0 + 1.2].into_iter().filter(|t| *t >= lo - 1e-3 && *t <= hi + 1e-3).map(at).filter(|v| v.is_finite()).collect();
    let sharpness = if sides.is_empty() || !best.is_finite() || best <= 0.0 { 1.0 } else { (sides.iter().sum::<f32>() / sides.len() as f32 / best).max(1.0) };
    if std::env::var_os("SCANCRAFT_WALL_DEBUG").is_some() {
        eprintln!("profile: t0 {t0:.2} t1 {t1:.2} best rms {best:.4} sharpness {sharpness:.2}; rows {:?}", rows.iter().map(|r| (r.0, (r.1 * 1000.0).round() / 1000.0)).collect::<Vec<_>>());
    }
    (f.alignment.transform, f.thickness_mm, sharpness)
}

/// Where along its weakest motion (the way a bent sheet slides along its own fold) the two faces
/// cover each other best.
///
/// Point-to-plane pairs cannot say how far along such a motion the pose belongs: the surfaces are
/// the same everywhere on it. The outlines can: moved too far, one pass's edge no longer has the
/// other face behind it. The share of both passes that has a partner is measured at a series of
/// positions (up to `range_mm` of RMS displacement either way); the pose moves to the middle of
/// the best stretch when that is clearly better than where it is, else it stays.
pub fn settle_slide(source: &PassCloud, target: &PassCloud, transform: Transform, range_mm: f32) -> Transform {
    let (src, grid) = downsample_to(&source.points, 1.0, 40_000);
    let tgt = downsample(&target.points, grid);
    if src.len() < 100 || tgt.len() < 100 {
        return transform;
    }
    // A narrow sideways window: the edges are what tells where along the fold the faces belong.
    let config = QualityConfig { gate_mm: 0.9 * grid, ..QualityConfig::for_sample(grid) };
    let (src_index, tgt_index) = (Index::new(src.iter().map(|p| p.0).collect()), Index::new(tgt.iter().map(|p| p.0).collect()));
    let Some(motion) = weakest_motion(&src, &tgt, &tgt_index, &transform, &config) else { return transform };
    let at = |s: f64| -> Transform {
        let omega = DVec3::new(motion.twist[0], motion.twist[1], motion.twist[2]) * s / motion.radius;
        let dt = DVec3::new(motion.twist[3], motion.twist[4], motion.twist[5]) * s;
        let dq = if omega.length() > 1e-12 { DQuat::from_scaled_axis(omega) } else { DQuat::IDENTITY };
        let rotation = (dq * transform.rotation.as_dquat()).normalize();
        let translation = dq * (transform.translation.as_dvec3() - motion.centre) + motion.centre + dt;
        crate::rigid(rotation.as_quat(), translation.as_vec3())
    };
    let cover = |t: &Transform| contact_fraction(&src, &tgt, &tgt_index, t, &config) + contact_fraction(&tgt, &src, &src_index, &t.inverse(), &config);
    let here = cover(&transform);
    // Coarse then fine: the middle of the stretch whose coverage is within 0.1 % of the best.
    let scan = |centre: f64, half: f64, steps: usize| -> (f64, f32) {
        let samples: Vec<(f64, f32)> = (0..=2 * steps).into_par_iter().map(|k| centre + half * (k as f64 / steps as f64 - 1.0)).map(|s| (s, cover(&at(s)))).collect();
        let best = samples.iter().map(|x| x.1).fold(f32::MIN, f32::max);
        let near: Vec<f64> = samples.iter().filter(|x| x.1 >= best - 0.001).map(|x| x.0).collect();
        (near.iter().sum::<f64>() / near.len() as f64, best)
    };
    let step = f64::from(range_mm) / 8.0;
    let (coarse, _) = scan(0.0, f64::from(range_mm), 8);
    let (fine, best) = scan(coarse, step, 8);
    if best >= here + 0.004 {
        at(fine)
    } else {
        transform
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::{thin_sheet_passes, SheetKind};
    use glam::{Quat, Vec3};

    #[test]
    fn the_offset_cloud_lies_on_the_other_face_with_its_normals_flipped() {
        let (top, bottom) = crate::synthetic::thin_sheet(SheetKind::Dome, 3.7, 1.0);
        let moved = offset_inwards(&bottom, 3.7);
        // Every offset point is on the top face (the same height field): a top point lies within
        // a fraction of a millimetre, and the normals face the top's way.
        let index = crate::cloud::Index::new(top.iter().map(|p| p.0).collect());
        let (mut worst, mut facing) = (0.0f32, 1.0f32);
        for &(p, n) in moved.iter().step_by(37) {
            let (d_sq, i) = index.nearest(p).expect("a point");
            worst = worst.max(d_sq.sqrt());
            facing = facing.min(n.dot(top[i].1));
        }
        assert!(worst < 1.0, "offset points are {worst:.2} mm from the top face");
        assert!(facing > 0.99, "normals {facing:.3}");
        // The normals are flipped, so offsetting twice by the same amount comes back.
        let back = offset_inwards(&offset_inwards(&bottom, 2.0), 2.0);
        assert!(back.iter().zip(&bottom).all(|(a, b)| (a.0 - b.0).length() < 1e-4));
    }

    /// A pose slid along the fold of a V is put back by the outlines (the surfaces cannot tell).
    #[test]
    fn a_pose_slid_along_the_fold_is_put_back_by_the_outlines() {
        let (top, bottom, pose) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.05, 3.0, 5);
        let truth = pose.inverse();
        let probe: Vec<Vec3> = crate::probe(&bottom.points, 2000);
        // The truth moved 3 mm along the fold (y) and sunk 0.2 mm.
        let slid = crate::compose(&crate::rigid(Quat::IDENTITY, Vec3::new(0.0, 3.0, -0.2)), &truth);
        let before = crate::rms_displacement_on(&slid, &truth, &probe);
        let settled = settle_slide(&bottom, &top, slid, 8.0);
        let after = crate::rms_displacement_on(&settled, &truth, &probe);
        eprintln!("slid {before:.2} mm, settled {after:.2} mm");
        assert!(before > 3.0 && after < 1.0, "{before:.2} -> {after:.2} mm");
    }

    #[test]
    fn sheets_are_flat_and_solids_are_not() {
        let (top, _) = crate::synthetic::thin_sheet(SheetKind::VFold, 3.7, 3.0);
        let dome = crate::synthetic::thin_sheet(SheetKind::Dome, 3.7, 3.0).0;
        let object = crate::synthetic::object(4.0);
        let (sheet, round, solid) = (sheet_likeness(&top), sheet_likeness(&dome), sheet_likeness(&object));
        eprintln!("V fold {sheet:.2}, dome {round:.2}, object {solid:.2}");
        let limit = ThinWallConfig::default().sheet_likeness_max;
        assert!(sheet < limit && round < limit, "sheets: {sheet:.2}, {round:.2}");
        assert!(solid > limit, "a solid part: {solid:.2}");
        assert_eq!(sheet_likeness(&[]), 1.0);
    }

    #[test]
    fn supporters_count_the_thicknesses_that_agree() {
        let at = |x: f32, start: f32| WallPose { transform: crate::rigid(Quat::IDENTITY, Vec3::new(x, 0.0, 0.0)), reversed: false, voxel_mm: 3.0, start_mm: start };
        let poses = vec![at(0.0, 2.0), at(1.0, 4.0), at(40.0, 6.5), at(0.5, 4.0)];
        let probe = vec![Vec3::ZERO, Vec3::new(50.0, 0.0, 0.0)];
        let config = ThinWallConfig::default();
        assert_eq!(supporters(&poses[0].transform, &poses, &probe, &config), 2, "t = 2 and 4 agree, the pose at t = 4 twice counts once");
        assert_eq!(supporters(&poses[2].transform, &poses, &probe, &config), 1);
    }
}
