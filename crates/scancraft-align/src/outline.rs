//! Outline consistency through a thin wall: do through-openings line up on both faces?
//!
//! Two passes that see the two faces of a plate (or the outside and the inside of a shell) can be
//! placed *through* the wall: the measured face of one pass folded onto the measured face of the
//! other, normals agreeing, overlap 0.9 and better. Nothing in the point-to-plane residual rules
//! that out - the surfaces are parallel - and a symmetric part places just as tightly turned half
//! way round. What tells the right placement from those is the *fine detail seen through the
//! wall*: a through-slot or a screw hole is a gap in the surface on both faces, at the same place;
//! a fold or a half turn moves the gaps onto solid surface (or onto the other gaps only by
//! coincidence).
//!
//! [`outline_match`] projects both passes' points along the reference pass's dominant surface
//! normal onto a raster, fills the raster (a closing), and calls what stays empty inside the
//! filled area an *opening*. Openings are kept as components with a centroid, an area and a shape
//! test (a thin ring - the shadow round a sticker - is not an opening). Two placements are then
//! compared by whether the openings in the shared, eroded footprint have a counterpart of similar
//! area near the same place: a through-hole that one face has and the other does not is the
//! signal. Working on component centroids makes the comparison insensitive to the one-cell rim
//! shifts that sampling noise produces at every opening edge.
//!
//! [`outline_match`] only *measures*. `align_robust` compares its results: it ranks a placement
//! that pairs the passes as the two faces of the wall and keeps their openings agreeing above one
//! that folds one measured face onto the other, and it stops counting a fold whose openings
//! demonstrably disagree as an ambiguity rival. Both decisions need a clear margin (see
//! `global::better_through_wall`), so a pair without through-openings (two plain sheets, a
//! symmetric shell) keeps the library's ranking and its ambiguity flag. Millimetres.

use glam::Vec3;

use crate::quality::dominant_direction;
use crate::{Oriented, Transform};

/// Settings of [`outline_match`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutlineConfig {
    /// Raster cell, mm.
    pub cell_mm: f32,
    /// Closing radius that turns a pass's covered cells into its filled footprint, mm. A bore or
    /// a slot up to about twice this width is closed up by the fill (its cells become part of the
    /// footprint) and is then seen as an *opening* — an empty region inside the footprint — so it
    /// can be compared. A larger opening stays a hole in the footprint itself and is not compared.
    pub close_mm: f32,
    /// The footprint is eroded by this much, mm: the outer silhouette and its sampling noise are
    /// not compared.
    pub margin_mm: f32,
    /// Fewer comparable cells than this: the check cannot judge.
    pub min_comparable: usize,
    /// Openings smaller than this are ignored (sampling gaps, sticker shadows), mm².
    pub min_opening_mm2: f32,
    /// A component is an opening only when it fills at least this share of its bounding box: a
    /// thin ring (a sticker's shadow) is not.
    pub min_fill: f32,
    /// ...and spans at least this many cells in both directions.
    pub min_dim_cells: usize,
    /// An opening matches one of the other pass within this centroid distance, mm.
    pub match_mm: f32,
    /// ...and its area within this factor of the other's.
    pub area_ratio: f32,
    /// Unmatched openings of at least this total area (both sides, inside the shared footprint)
    /// make the openings disagree, mm².
    pub disagree_mm2: f32,
    /// Largest raster the projection may build (width × height in cells); a pair whose bounding
    /// box needs more is not judged rather than allocating hundreds of MB per pass.
    pub max_cells: usize,
}

impl Default for OutlineConfig {
    fn default() -> Self {
        OutlineConfig {
            cell_mm: 0.75,
            close_mm: 3.0,
            margin_mm: 3.0,
            min_comparable: 500,
            min_opening_mm2: 1.0,
            min_fill: 0.45,
            min_dim_cells: 2,
            match_mm: 1.5,
            area_ratio: 2.0,
            disagree_mm2: 3.0,
            max_cells: 16_000_000,
        }
    }
}

/// What [`outline_match`] decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutlineVerdict {
    /// Every opening in the shared footprint has a counterpart on the other face. The placement
    /// sees the same through-detail from both sides.
    Agrees,
    /// A through-opening of one face has no counterpart on the other, over an area large enough
    /// to be real: the placement moves the through-detail of one face onto the other.
    Disagrees,
    /// Too little to compare (no shared footprint, no through-openings, too few points): the
    /// ranking must not rest on this.
    Undecided,
}

/// The opening comparison of one candidate placement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutlineMatch {
    /// Cells inside both passes' eroded filled footprints.
    pub comparable: usize,
    /// Significant openings of the target / moved source whose centroid lies in that shared area.
    pub target_openings: usize,
    pub source_openings: usize,
    /// How many of either side found a counterpart on the other.
    pub matched: usize,
    /// Significant openings without a counterpart on the other side.
    pub unmatched: usize,
    /// Their total area, mm².
    pub unmatched_mm2: f32,
    /// Compact regions inside both footprints that *both* passes leave empty: through-openings
    /// the two faces agree on. Unlike `unmatched`, this does not depend on holes being seen
    /// one-sidedly; it is what a placement that puts the passes on either side of a perforated
    /// wall produces, and a fold of one face onto the other does not.
    pub shared_openings: usize,
    pub shared_mm2: f32,
    pub verdict: OutlineVerdict,
}

impl OutlineMatch {
    pub const NONE: OutlineMatch = OutlineMatch {
        comparable: 0,
        target_openings: 0,
        source_openings: 0,
        matched: 0,
        unmatched: 0,
        unmatched_mm2: 0.0,
        shared_openings: 0,
        shared_mm2: 0.0,
        verdict: OutlineVerdict::Undecided,
    };
}

/// A binary raster.
struct Grid {
    w: usize,
    h: usize,
    cells: Vec<bool>,
}

impl Grid {
    fn new(w: usize, h: usize) -> Self {
        Grid { w, h, cells: vec![false; w * h] }
    }

    fn set(&mut self, x: usize, y: usize) {
        self.cells[y * self.w + x] = true;
    }

    /// Dilation with a square of radius `r` (separable).
    fn dilate(&self, r: usize) -> Grid {
        if r == 0 {
            return Grid { w: self.w, h: self.h, cells: self.cells.clone() };
        }
        let mut mid = Grid::new(self.w, self.h);
        for y in 0..self.h {
            let row = &self.cells[y * self.w..(y + 1) * self.w];
            for x in 0..self.w {
                if row[x] {
                    let lo = x.saturating_sub(r);
                    let hi = (x + r).min(self.w - 1);
                    for k in lo..=hi {
                        mid.cells[y * self.w + k] = true;
                    }
                }
            }
        }
        let mut out = Grid::new(self.w, self.h);
        for x in 0..self.w {
            for y in 0..self.h {
                if mid.cells[y * self.w + x] {
                    let lo = y.saturating_sub(r);
                    let hi = (y + r).min(self.h - 1);
                    for k in lo..=hi {
                        out.cells[k * self.w + x] = true;
                    }
                }
            }
        }
        out
    }

    /// Erosion with a square of radius `r` (separable). Cells outside the raster are clear, so the
    /// border erodes away.
    fn erode(&self, r: usize) -> Grid {
        if r == 0 {
            return Grid { w: self.w, h: self.h, cells: self.cells.clone() };
        }
        let mut mid = Grid::new(self.w, self.h);
        for y in 0..self.h {
            for x in 0..self.w {
                let lo = x.saturating_sub(r);
                let hi = (x + r).min(self.w - 1);
                let clear = x < r || x + r >= self.w;
                mid.cells[y * self.w + x] = !clear && (lo..=hi).all(|k| self.cells[y * self.w + k]);
            }
        }
        let mut out = Grid::new(self.w, self.h);
        for x in 0..self.w {
            for y in 0..self.h {
                let lo = y.saturating_sub(r);
                let hi = (y + r).min(self.h - 1);
                let clear = y < r || y + r >= self.h;
                out.cells[y * self.w + x] = !clear && (lo..=hi).all(|k| mid.cells[k * self.w + x]);
            }
        }
        out
    }

    fn close(&self, r: usize) -> Grid {
        self.dilate(r).erode(r)
    }
}

/// Rasterises the cells covered by projecting `points` onto the plane normal to `n`.
fn rasterise(points: &[Oriented], transform: &Transform, n: Vec3, cell: f32, u0: f32, v0: f32, w: usize, h: usize) -> Grid {
    let helper = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let e1 = n.cross(helper).normalize();
    let e2 = n.cross(e1);
    let m = transform.to_mat4();
    let mut grid = Grid::new(w, h);
    for &(p, _) in points {
        let q = m.transform_point3(p);
        let u = q.dot(e1);
        let v = q.dot(e2);
        let x = ((u - u0) / cell).floor();
        let y = ((v - v0) / cell).floor();
        if x >= 0.0 && y >= 0.0 && (x as usize) < w && (y as usize) < h {
            grid.set(x as usize, y as usize);
        }
    }
    grid
}

/// A compact empty region inside a footprint.
#[derive(Debug, Clone, Copy)]
struct Opening {
    /// Centroid in grid coordinates (cells).
    cx: f32,
    cy: f32,
    /// Area in mm².
    area_mm2: f32,
}

/// The significant openings of `filled & !covered`, with components 8-connected.
fn openings(filled: &Grid, covered: &Grid, cell: f32, config: &OutlineConfig) -> Vec<Opening> {
    let (w, h) = (filled.w, filled.h);
    let is_open = |k: usize| filled.cells[k] && !covered.cells[k];
    let mut seen = vec![false; w * h];
    let mut found = Vec::new();
    let mut stack: Vec<usize> = Vec::new();
    for start in 0..w * h {
        if !is_open(start) || seen[start] {
            continue;
        }
        seen[start] = true;
        stack.push(start);
        let (mut area, mut sx, mut sy) = (0usize, 0.0f64, 0.0f64);
        let (mut x0, mut x1, mut y0, mut y1) = (w, 0usize, h, 0usize);
        while let Some(k) = stack.pop() {
            let (x, y) = (k % w, k / w);
            area += 1;
            sx += x as f64;
            sy += y as f64;
            x0 = x0.min(x);
            x1 = x1.max(x);
            y0 = y0.min(y);
            y1 = y1.max(y);
            for dy in -1i32..=1 {
                for dx in -1i32..=1 {
                    let (nx, ny) = (x as i32 + dx, y as i32 + dy);
                    if nx < 0 || ny < 0 || nx as usize >= w || ny as usize >= h {
                        continue;
                    }
                    let nk = ny as usize * w + nx as usize;
                    if is_open(nk) && !seen[nk] {
                        seen[nk] = true;
                        stack.push(nk);
                    }
                }
            }
        }
        let area_mm2 = area as f32 * cell * cell;
        let bw = (x1 - x0 + 1) as f32;
        let bh = (y1 - y0 + 1) as f32;
        let fill = area as f32 / (bw * bh);
        let compact = bw >= config.min_dim_cells as f32 && bh >= config.min_dim_cells as f32 && fill >= config.min_fill;
        if area_mm2 >= config.min_opening_mm2 && compact {
            found.push(Opening { cx: (sx / area as f64) as f32, cy: (sy / area as f64) as f32, area_mm2 });
        }
    }
    found
}

/// The nearest opening of `others` matching `o` (centroid within [`OutlineConfig::match_mm`] and
/// area within [`OutlineConfig::area_ratio`]), if any.
fn has_counterpart(o: &Opening, others: &[Opening], cell: f32, config: &OutlineConfig) -> bool {
    others.iter().any(|q| {
        let d = ((q.cx - o.cx).powi(2) + (q.cy - o.cy).powi(2)).sqrt() * cell;
        d <= config.match_mm && o.area_mm2.max(q.area_mm2) <= config.area_ratio * o.area_mm2.min(q.area_mm2).max(1e-3)
    })
}

/// [`OutlineMatch`] of `transform` (target <- source): how the through-openings of the moved
/// source line up with the target's. Both point sets are in their own frames; `transform` moves
/// the source into the target's frame. The projection normal is the target pass's dominant
/// surface normal ([`dominant_direction`]).
pub fn outline_match(source: &[Oriented], target: &[Oriented], transform: &Transform, config: &OutlineConfig) -> OutlineMatch {
    let Some(n) = dominant_direction(target) else { return OutlineMatch::NONE };
    if source.len() < 100 || target.len() < 100 {
        return OutlineMatch::NONE;
    }
    let helper = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let e1 = n.cross(helper).normalize();
    let e2 = n.cross(e1);
    let m = transform.to_mat4();
    // Bounds over both projected clouds.
    let mut lo = (f32::MAX, f32::MAX);
    let mut hi = (f32::MIN, f32::MIN);
    for &(p, _) in target {
        let (u, v) = (p.dot(e1), p.dot(e2));
        lo = (lo.0.min(u), lo.1.min(v));
        hi = (hi.0.max(u), hi.1.max(v));
    }
    for &(p, _) in source {
        let q = m.transform_point3(p);
        let (u, v) = (q.dot(e1), q.dot(e2));
        lo = (lo.0.min(u), lo.1.min(v));
        hi = (hi.0.max(u), hi.1.max(v));
    }
    let cell = config.cell_mm.max(0.1);
    // A generous border so the closing and the erosion never touch the raster edge in a way that
    // would look like coverage.
    let border = config.close_mm + config.margin_mm + 2.0 * cell;
    let u0 = lo.0 - border;
    let v0 = lo.1 - border;
    let w = (((hi.0 - lo.0 + 2.0 * border) / cell).ceil() as usize + 1).min(4000);
    let h = (((hi.1 - lo.1 + 2.0 * border) / cell).ceil() as usize + 1).min(4000);
    if w < 8 || h < 8 || w * h > config.max_cells {
        return OutlineMatch::NONE;
    }
    let target_occ = rasterise(target, &Transform::default(), n, cell, u0, v0, w, h);
    let source_occ = rasterise(source, transform, n, cell, u0, v0, w, h);
    let close_r = (config.close_mm / cell).round() as usize;
    let margin_r = (config.margin_mm / cell).round() as usize;
    let target_foot = target_occ.close(close_r);
    let source_foot = source_occ.close(close_r);
    let target_core = target_foot.erode(margin_r);
    let source_core = source_foot.erode(margin_r);

    let mut comparable = 0usize;
    for k in 0..w * h {
        if target_core.cells[k] && source_core.cells[k] {
            comparable += 1;
        }
    }
    let target_openings = openings(&target_foot, &target_occ, cell, config);
    let source_openings = openings(&source_foot, &source_occ, cell, config);
    // Opening area both passes leave empty inside the shared footprint: through-detail the two
    // faces agree on.
    let (shared_mm2, shared_openings) = {
        let mut filled = Grid::new(w, h);
        let mut covered = Grid::new(w, h);
        for k in 0..w * h {
            filled.cells[k] = target_foot.cells[k] && source_foot.cells[k];
            covered.cells[k] = target_occ.cells[k] || source_occ.cells[k];
        }
        let shared = openings(&filled, &covered, cell, config);
        (shared.iter().map(|o| o.area_mm2).sum(), shared.len())
    };

    // Only openings whose centroid lies in the shared, eroded footprint can be compared: one
    // outside it is where the other pass simply did not scan.
    let in_common = |o: &Opening| {
        let x = o.cx.round() as i32;
        let y = o.cy.round() as i32;
        if x < 0 || y < 0 || x as usize >= w || y as usize >= h {
            return false;
        }
        let k = y as usize * w + x as usize;
        target_core.cells[k] && source_core.cells[k]
    };
    let in_common_source: Vec<bool> = source_openings.iter().map(in_common).collect();
    let in_common_target: Vec<bool> = target_openings.iter().map(in_common).collect();
    let target_in = target_openings.iter().zip(&in_common_target).filter(|(_, c)| **c).count();
    let source_in = source_openings.iter().zip(&in_common_source).filter(|(_, c)| **c).count();
    let mut matched = 0usize;
    let mut unmatched = 0usize;
    let mut unmatched_mm2 = 0.0f32;
    for (o, inside) in target_openings.iter().zip(&in_common_target) {
        if !inside {
            continue;
        }
        if has_counterpart(o, &source_openings, cell, config) {
            matched += 1;
        } else {
            unmatched += 1;
            unmatched_mm2 += o.area_mm2;
        }
    }
    for (o, inside) in source_openings.iter().zip(&in_common_source) {
        if !inside {
            continue;
        }
        if has_counterpart(o, &target_openings, cell, config) {
            matched += 1;
        } else {
            unmatched += 1;
            unmatched_mm2 += o.area_mm2;
        }
    }
    let verdict = if comparable < config.min_comparable || target_in + source_in == 0 {
        OutlineVerdict::Undecided
    } else if unmatched_mm2 >= config.disagree_mm2 {
        OutlineVerdict::Disagrees
    } else {
        OutlineVerdict::Agrees
    };
    OutlineMatch { comparable, target_openings: target_in, source_openings: source_in, matched, unmatched, unmatched_mm2, shared_openings, shared_mm2, verdict }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Quat;

    fn cloud(points: &[(Vec3, Vec3)]) -> Vec<Oriented> {
        points.iter().copied().collect()
    }

    /// A one-sided plate at z = 0 with a rectangular opening over `hole`: points on a 0.4 mm grid.
    fn plate(hole: Option<(f32, f32, f32, f32)>, z: f32) -> Vec<Oriented> {
        let mut v = Vec::new();
        let step = 0.4;
        let mut x = -20.0f32;
        while x <= 20.0 {
            let mut y = -15.0f32;
            while y <= 15.0 {
                let in_hole = hole.is_some_and(|(x0, x1, y0, y1)| x > x0 && x < x1 && y > y0 && y < y1);
                if !in_hole {
                    v.push((Vec3::new(x, y, z), Vec3::Z));
                }
                y += step;
            }
            x += step;
        }
        v
    }

    #[test]
    fn matching_openings_agree() {
        let a = plate(Some((-2.0, 2.0, -2.0, 2.0)), 0.0);
        let b = plate(Some((-2.0, 2.0, -2.0, 2.0)), 0.0);
        let m = outline_match(&b, &a, &Transform::default(), &OutlineConfig::default());
        assert_eq!(m.verdict, OutlineVerdict::Agrees, "{m:?}");
        assert_eq!(m.matched, 2);
    }

    #[test]
    fn a_shifted_opening_disagrees() {
        let a = plate(Some((-2.0, 2.0, -2.0, 2.0)), 0.0);
        let b = plate(Some((3.0, 7.0, -2.0, 2.0)), 0.0);
        let m = outline_match(&b, &a, &Transform::default(), &OutlineConfig::default());
        assert_eq!(m.verdict, OutlineVerdict::Disagrees, "{m:?}");
    }

    #[test]
    fn a_small_sub_cell_shift_still_agrees() {
        let a = plate(Some((-2.0, 2.0, -2.0, 2.0)), 0.0);
        let b = plate(Some((-1.2, 2.8, -2.0, 2.0)), 0.0);
        let m = outline_match(&b, &a, &Transform::default(), &OutlineConfig::default());
        assert_eq!(m.verdict, OutlineVerdict::Agrees, "{m:?}");
    }

    #[test]
    fn plain_sheets_cannot_be_judged() {
        let a = plate(None, 0.0);
        let b = plate(None, 0.0);
        let m = outline_match(&b, &a, &Transform::default(), &OutlineConfig::default());
        assert_eq!(m.verdict, OutlineVerdict::Undecided, "{m:?}");
    }

    #[test]
    fn a_fold_onto_the_other_face_moves_the_opening() {
        // Both passes saw the same through-opening at the same place (the second one from the
        // other face, so in its own frame the opening is at the same x, y). Folding one face onto
        // the other with a half turn about an in-plane axis moves the opening unless it sits on
        // that axis; here it does not, so the fold lands it on solid surface.
        let a = plate(Some((-2.0, 2.0, 3.0, 7.0)), 0.0);
        let b = plate(Some((-2.0, 2.0, 3.0, 7.0)), 0.0);
        let flip = crate::rigid(Quat::from_rotation_x(std::f32::consts::PI), Vec3::ZERO);
        let m = outline_match(&b, &a, &flip, &OutlineConfig::default());
        assert_eq!(m.verdict, OutlineVerdict::Disagrees, "{m:?}");
        // An opening centred on the fold axis is where the fold leaves it: the metric cannot
        // tell that half turn from the true placement, and that is the documented limit.
        let centred = plate(Some((-2.0, 2.0, -2.0, 2.0)), 0.0);
        let m = outline_match(&centred, &centred, &flip, &OutlineConfig::default());
        assert_eq!(m.verdict, OutlineVerdict::Agrees, "{m:?}");
    }

    /// A small bore (2.4 mm) at the same place on both faces is shared opening area; move it and
    /// the shared area is gone. This is the signal the fine fallback uses for bores the coarse
    /// closing absorbs.
    #[test]
    fn a_small_bore_seen_from_both_faces_is_shared_area() {
        let fine = OutlineConfig { cell_mm: 0.5, close_mm: 1.0, margin_mm: 2.0, min_opening_mm2: 1.2, min_fill: 0.6, min_dim_cells: 3, ..OutlineConfig::default() };
        let a = plate(Some((-1.2, 1.2, -1.2, 1.2)), 0.0);
        let same = plate(Some((-1.2, 1.2, -1.2, 1.2)), 0.0);
        let m = outline_match(&same, &a, &Transform::default(), &fine);
        assert!(m.shared_mm2 >= 3.0, "{m:?}");
        let moved = plate(Some((5.0, 7.4, -1.2, 1.2)), 0.0);
        let m2 = outline_match(&moved, &a, &Transform::default(), &fine);
        assert!(m2.shared_mm2 < 1.0, "{m2:?}");
    }

    #[test]
    fn too_few_points_cannot_be_judged() {
        let a = cloud(&[(Vec3::ZERO, Vec3::Z)]);
        let m = outline_match(&a, &a, &Transform::default(), &OutlineConfig::default());
        assert_eq!(m.verdict, OutlineVerdict::Undecided);
        assert_eq!(m.comparable, 0);
    }
}
