//! Symmetric alternatives to an alignment.
//!
//! A flat part, a plate with a symmetric outline or a shell scanned from both sides can be placed
//! half way round (or turned over onto its own other face) with the same overlap and the same
//! fit: the geometry that RANSAC and ICP see is the same, and only fine features (stickers,
//! screws, ribs) tell the placements apart. Feature matching proposes such placements in whatever
//! order its random samples fall; [`alternates`] proposes them on purpose: the pass rotated about
//! its overlap by the part's likely symmetries (a quarter, half and three quarters turn about
//! the dominant surface normal, a half turn about the second one and about axes lying in the
//! dominant surface). The caller refines and scores them like any other candidate; an alternative
//! that scores about as well as the best one makes the result ambiguous.

use glam::{Quat, Vec3};
use rayon::prelude::*;
use scancraft_core::Transform;

use crate::cloud::Index;
use crate::overlap::facing_groups;
use crate::{compose, rigid, Oriented};

/// Normals within this angle of a group's axis belong to it, degrees.
const GROUP_DEG: f32 = 25.0;
/// A direction counts as a dominant surface direction with this share of the samples.
const MIN_SHARE: f32 = 0.05;
/// Step between the axes lying in the dominant surface, degrees.
const IN_PLANE_STEP_DEG: f32 = 15.0;

/// What an alternative does to the placement it is derived from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Symmetry {
    /// Turned by `degrees` about the dominant surface normal (through the overlap).
    Spin { degrees: f32 },
    /// Turned over (half turn) about an axis lying in the dominant surface, `degrees` from the
    /// reference direction: the part's other face meets the other pass.
    Flip { axis_degrees: f32 },
    /// Half turn about the second most common surface direction.
    SecondAxis,
    /// Moved along the dominant surface to where the fine detail (stickers, screws, ribs) of
    /// both passes agrees: the surfaces alone let a flat overlap slide.
    Slide,
    /// [`Symmetry::Spin`], then [`Symmetry::Slide`].
    SpinSlide { degrees: f32 },
}

/// Fine tolerance of the slide search's conflict count, mm.
const SLIDE_TOLERANCE_MM: f32 = 0.12;
/// Local maxima of the slide search handed on per starting pose.
const SLIDE_KEEP: usize = 3;
/// Largest shift the slide search tries, in cells, along each direction.
const SLIDE_MAX_CELLS: i32 = 120;
/// Cells of the moved map compared per shift (an even subset when it has more).
const SLIDE_CELL_BUDGET: usize = 3000;

/// A height map over the dominant surface: the mean height along the normal per cell.
struct HeightMap {
    cell: f32,
    u0: f32,
    v0: f32,
    cols: usize,
    rows: usize,
    sum: Vec<f32>,
    count: Vec<u16>,
}

impl HeightMap {
    fn new(cell: f32, u0: f32, v0: f32, cols: usize, rows: usize) -> Self {
        HeightMap { cell, u0, v0, cols, rows, sum: vec![0.0; cols * rows], count: vec![0; cols * rows] }
    }

    fn add(&mut self, u: f32, v: f32, h: f32) {
        let (i, j) = (((u - self.u0) / self.cell).floor(), ((v - self.v0) / self.cell).floor());
        if i >= 0.0 && j >= 0.0 && (i as usize) < self.cols && (j as usize) < self.rows {
            let k = j as usize * self.cols + i as usize;
            self.sum[k] += h;
            self.count[k] = self.count[k].saturating_add(1);
        }
    }

    /// (column, row, mean height) of every occupied cell.
    fn cells(&self) -> Vec<(i32, i32, f32)> {
        (0..self.cols * self.rows).filter(|&k| self.count[k] > 0).map(|k| ((k % self.cols) as i32, (k / self.cols) as i32, self.sum[k] / self.count[k] as f32)).collect()
    }

    fn at(&self, i: i32, j: i32) -> Option<f32> {
        if i < 0 || j < 0 || i as usize >= self.cols || j as usize >= self.rows {
            return None;
        }
        let k = j as usize * self.cols + i as usize;
        (self.count[k] > 0).then(|| self.sum[k] / self.count[k] as f32)
    }
}

/// Translations of `start` (target <- source) along the dominant surface (direction `n1`) that
/// bring the fine detail of both passes into agreement. Both passes are rastered into height
/// maps over the surface (1 mm cells, the mean height along `n1`; only surface facing like `n1`);
/// every shift of the moved map over the target map is scored by the share of the moved cells it
/// overlaps times the [`crate::quality::FineMatch::factor`] of the cells whose heights disagree
/// beyond the tolerance, after taking out their mean difference (ICP finds that anyway). A flat
/// overlap lets the surfaces alone slide freely; the stickers, screws and ribs are what pin it.
/// Returns up to [`SLIDE_KEEP`] local maxima, best first, as poses.
pub fn slide_search(src: &[Oriented], tgt: &[Oriented], start: &Transform, n1: Vec3) -> Vec<Transform> {
    let m = start.to_mat4();
    let helper = if n1.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let e1 = n1.cross(helper).normalize();
    let e2 = n1.cross(e1);
    let facing = |n: Vec3| n.dot(n1) > 0.7;
    let moved: Vec<Vec3> = src.iter().filter(|(_, n)| facing(start.rotation * *n)).map(|(p, _)| m.transform_point3(*p)).collect();
    let target: Vec<Vec3> = tgt.iter().filter(|(_, n)| facing(*n)).map(|(p, _)| *p).collect();
    if moved.len() < 200 || target.len() < 200 {
        return Vec::new();
    }
    let bounds = |pts: &[Vec3]| {
        pts.iter().fold((f32::MAX, f32::MIN, f32::MAX, f32::MIN), |(u0, u1, v0, v1), p| {
            let (u, v) = (p.dot(e1), p.dot(e2));
            (u0.min(u), u1.max(u), v0.min(v), v1.max(v))
        })
    };
    let (tb, mb) = (bounds(&target), bounds(&moved));
    let extent = (tb.1 - tb.0).max(tb.3 - tb.2).max(mb.1 - mb.0).max(mb.3 - mb.2);
    let cell = (extent / 120.0).max(1.0);
    let raster = |pts: &[Vec3], b: (f32, f32, f32, f32)| {
        let mut map = HeightMap::new(cell, b.0, b.2, ((b.1 - b.0) / cell) as usize + 1, ((b.3 - b.2) / cell) as usize + 1);
        for p in pts {
            map.add(p.dot(e1), p.dot(e2), p.dot(n1));
        }
        map
    };
    let (tmap, mmap) = (raster(&target, tb), raster(&moved, mb));
    let all_cells = mmap.cells();
    let cells: Vec<(i32, i32, f32)> = all_cells.iter().step_by((all_cells.len() / SLIDE_CELL_BUDGET).max(1)).copied().collect();
    if cells.len() < 100 {
        return Vec::new();
    }
    // The moved map's cell (i, j) lies at u = mb.0 + i cell; shifting it by (di, dj) cells puts it
    // over the target's cell ((mb.0 - tb.0)/cell + i + di, ...).
    let base_i = ((mb.0 - tb.0) / cell).round() as i32;
    let base_j = ((mb.2 - tb.2) / cell).round() as i32;
    let range = (tmap.cols.max(tmap.rows).max(mmap.cols).max(mmap.rows) as i32).min(SLIDE_MAX_CELLS);
    let shifts: Vec<(i32, i32)> = (-range..=range).flat_map(|di| (-range..=range).map(move |dj| (di, dj))).collect();
    let side = (2 * range + 1) as usize;
    let values: Vec<(f32, f32)> = shifts
        .par_iter()
        .map(|&(di, dj)| {
            let (mut n, mut sum) = (0usize, 0.0f32);
            for &(i, j, h) in &cells {
                if let Some(ht) = tmap.at(i + base_i + di, j + base_j + dj) {
                    n += 1;
                    sum += ht - h;
                }
            }
            if n < 100 || (n as f32) < 0.03 * cells.len() as f32 {
                return (0.0, 0.0);
            }
            let mean = sum / n as f32;
            let mut conflicts = 0usize;
            for &(i, j, h) in &cells {
                if let Some(ht) = tmap.at(i + base_i + di, j + base_j + dj) {
                    if (ht - h - mean).abs() > SLIDE_TOLERANCE_MM {
                        conflicts += 1;
                    }
                }
            }
            let fine = crate::quality::FineMatch { pairs: n, tolerance_mm: SLIDE_TOLERANCE_MM, conflict: conflicts as f32 / n as f32, ..crate::quality::FineMatch::NONE };
            (n as f32 / cells.len() as f32 * fine.factor(), mean)
        })
        .collect();
    let at = |a: i32, b: i32| -> f32 {
        if a < -range || b < -range || a > range || b > range { 0.0 } else { values[(a + range) as usize * side + (b + range) as usize].0 }
    };
    let mut peaks: Vec<(f32, i32, i32)> = Vec::new();
    for &(di, dj) in &shifts {
        let v = at(di, dj);
        if v <= 0.03 {
            continue;
        }
        if (-1..=1).all(|a| (-1..=1).all(|b| (a, b) == (0, 0) || at(di + a, dj + b) <= v)) {
            peaks.push((v, di, dj));
        }
    }
    peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut kept: Vec<(f32, i32, i32)> = Vec::new();
    let apart = (6.0 / cell).ceil() as i32;
    for p in peaks {
        if kept.iter().all(|k| (k.1 - p.1).abs().max((k.2 - p.2).abs()) > apart) {
            kept.push(p);
        }
        if kept.len() == SLIDE_KEEP {
            break;
        }
    }
    kept.into_iter()
        .map(|(_, di, dj)| {
            // Cell (i + base + d) of the target holds the surface that cell i of the moved map
            // covers after moving by (base - (mb - tb)/cell + d) cells.
            let mean = values[(di + range) as usize * side + (dj + range) as usize].1;
            let u = (base_i + di) as f32 * cell - (mb.0 - tb.0);
            let v = (base_j + dj) as f32 * cell - (mb.2 - tb.2);
            let t = e1 * u + e2 * v + n1 * mean;
            compose(&rigid(Quat::IDENTITY, t), start)
        })
        .collect()
}

/// Unit directions of the dominant surfaces (largest first, at most two, no direction twice).
fn dominant_axes(tgt: &[Oriented], moved_normals: &[Vec3]) -> Vec<Vec3> {
    let step = ((tgt.len() + moved_normals.len()) / 20_000).max(1);
    let normals: Vec<Vec3> = tgt.iter().map(|p| p.1).chain(moved_normals.iter().copied()).step_by(step).collect();
    let min = ((normals.len() as f32 * MIN_SHARE) as usize).max(50);
    let mut axes: Vec<Vec3> = Vec::new();
    for group in facing_groups(&normals, GROUP_DEG, min) {
        let axis = group.iter().map(|&i| normals[i]).sum::<Vec3>().normalize_or_zero();
        if axis != Vec3::ZERO && axes.iter().all(|a| a.dot(axis).abs() < 0.85) {
            axes.push(axis);
        }
        if axes.len() == 2 {
            break;
        }
    }
    axes
}

/// Rotation by `angle` about the axis through `c`, as a transform.
fn about(axis: Vec3, angle: f32, c: Vec3) -> Transform {
    let q = Quat::from_axis_angle(axis, angle);
    rigid(q, c - q * c)
}

/// The alternatives to `base` (target <- source) as `(pose, what changed)`. `src`, `tgt` are the
/// subsampled surfaces, `index` is over `tgt`; `gate_mm` decides what overlaps. Empty when no
/// dominant surface direction can be found.
pub fn alternates(src: &[Oriented], tgt: &[Oriented], index: &Index, base: &Transform, gate_mm: f32) -> Vec<(Transform, Symmetry)> {
    let m = base.to_mat4();
    let gate_sq = gate_mm * gate_mm;
    let step = (src.len() / 8000).max(1);
    let moved: Vec<Vec3> = src.iter().step_by(step).map(|(p, _)| m.transform_point3(*p)).collect();
    let moved_normals: Vec<Vec3> = src.iter().step_by(step).map(|(_, n)| (base.rotation * *n).normalize_or_zero()).collect();
    let overlapping: Vec<Vec3> = moved.iter().copied().filter(|p| index.nearest(*p).is_some_and(|(d, _)| d <= gate_sq)).collect();
    let pool = if overlapping.len() >= 50 { &overlapping } else { &moved };
    if pool.is_empty() {
        return Vec::new();
    }
    let centre = pool.iter().copied().sum::<Vec3>() / pool.len() as f32;
    let axes = dominant_axes(tgt, &moved_normals);
    let Some(&n1) = axes.first() else { return Vec::new() };
    let mut out: Vec<(Transform, Symmetry)> = Vec::new();
    for degrees in [90.0f32, 180.0, 270.0] {
        out.push((compose(&about(n1, degrees.to_radians(), centre), base), Symmetry::Spin { degrees }));
    }
    if let Some(&n2) = axes.get(1) {
        out.push((compose(&about(n2, std::f32::consts::PI, centre), base), Symmetry::SecondAxis));
    }
    // Each of those and the placement itself, slid to where the fine detail agrees.
    let spins: Vec<(Transform, Symmetry)> = out.iter().filter(|a| matches!(a.1, Symmetry::Spin { .. })).copied().collect();
    out.extend(slide_search(src, tgt, base, n1).into_iter().map(|t| (t, Symmetry::Slide)));
    for (pose, what) in spins {
        let Symmetry::Spin { degrees } = what else { continue };
        out.extend(slide_search(src, tgt, &pose, n1).into_iter().map(|t| (t, Symmetry::SpinSlide { degrees })));
    }
    // Axes lying in the dominant surface.
    let helper = if n1.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let e1 = n1.cross(helper).normalize();
    let e2 = n1.cross(e1);
    let steps = (180.0 / IN_PLANE_STEP_DEG) as usize;
    for k in 0..steps {
        let a = (k as f32 * IN_PLANE_STEP_DEG).to_radians();
        let axis = e1 * a.cos() + e2 * a.sin();
        out.push((compose(&about(axis, std::f32::consts::PI, centre), base), Symmetry::Flip { axis_degrees: k as f32 * IN_PLANE_STEP_DEG }));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plate(w: f32, h: f32, n: usize) -> Vec<Oriented> {
        let mut rng = crate::cloud::Rng::new(5);
        (0..n).map(|_| (Vec3::new((rng.unit() - 0.5) * w, (rng.unit() - 0.5) * h, 0.0), Vec3::Z)).collect()
    }

    #[test]
    fn a_plate_gets_spins_and_flips_about_its_overlap() {
        let pts = plate(80.0, 60.0, 8000);
        let index = Index::new(pts.iter().map(|p| p.0).collect());
        let alts = alternates(&pts, &pts, &index, &Transform::default(), 1.5);
        assert_eq!(alts.iter().filter(|a| matches!(a.1, Symmetry::Spin { .. })).count(), 3);
        assert_eq!(alts.iter().filter(|a| matches!(a.1, Symmetry::Flip { .. })).count(), 12);
        // A half turn about the normal through the overlap's centre keeps the plate in its plane.
        let (spin, _) = alts.iter().find(|a| a.1 == Symmetry::Spin { degrees: 180.0 }).unwrap();
        let p = spin.transform_point3(Vec3::new(10.0, 5.0, 0.0));
        assert!(p.z.abs() < 1e-3 && (p.x + 10.0).abs() < 2.0 && (p.y + 5.0).abs() < 2.0, "{p}");
        // A flip turns the plate over: its normal now points down.
        let (flip, _) = alts.iter().find(|a| matches!(a.1, Symmetry::Flip { .. })).unwrap();
        assert!((flip.rotation * Vec3::Z).z < -0.99);
    }

    /// A flat sheet with 0.4 mm discs, `keep` choosing the part in x.
    fn sheet(keep: impl Fn(f32) -> bool, seed: u64) -> Vec<Oriented> {
        const DISCS: [(f32, f32); 5] = [(-30.0, 15.0), (-8.0, -20.0), (6.0, 12.0), (24.0, -10.0), (35.0, 25.0)];
        let mut rng = crate::cloud::Rng::new(seed);
        (0..40_000)
            .filter_map(|_| {
                let (x, y) = (-50.0 + rng.unit() * 100.0, -40.0 + rng.unit() * 80.0);
                let proud = DISCS.iter().any(|&(dx, dy)| (x - dx).hypot(y - dy) < 5.0);
                keep(x).then(|| (Vec3::new(x, y, if proud { 0.4 } else { 0.0 } + 0.02 * rng.normal()), Vec3::Z))
            })
            .collect()
    }

    #[test]
    fn the_slide_search_finds_where_the_stickers_agree() {
        // Two halves of a sheet that overlap over 40 mm; the second is placed 25 mm and 8 mm off.
        let left = sheet(|x| x <= 20.0, 1);
        let right = sheet(|x| x >= -20.0, 2);
        let start = rigid(Quat::IDENTITY, Vec3::new(-25.0, 8.0, 0.0));
        let found = slide_search(&right, &left, &start, Vec3::Z);
        assert!(!found.is_empty());
        let off = |t: &Transform| t.translation.truncate().length();
        eprintln!("{:?}", found.iter().map(off).collect::<Vec<_>>());
        // The best one puts the sheet back (translation about zero).
        assert!(off(&found[0]) < 1.5, "best slide leaves {} mm", off(&found[0]));
        assert!(found[0].translation.z.abs() < 0.1, "{}", found[0].translation.z);
        // The plain overlap alone (no stickers) would not fix it: a bare sheet gives no peak
        // better than the others, and the result of a search is never more than the budget.
        assert!(found.len() <= SLIDE_KEEP);
    }

    #[test]
    fn an_empty_target_gets_nothing() {
        let pts = plate(10.0, 10.0, 10);
        let index = Index::new(pts.iter().map(|p| p.0).collect());
        assert!(alternates(&pts, &pts, &index, &Transform::default(), 1.5).is_empty());
    }
}
