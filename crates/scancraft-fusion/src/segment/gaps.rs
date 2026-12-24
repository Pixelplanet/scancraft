//! A part crossed by a strip the scanner did not see (a dark line, a view never taken) falls into
//! pieces that all stand on the table. Another object beside the part does too. What tells them
//! apart is the surface: across a strip that was not seen it goes on, at the same height and
//! facing the same way (or bending on as a circle does).
//!
//! A block of the same height beside the part passes that as well when the scanner could not look into
//! the gap. So a piece of `NAMED` points or more joined beside the object is named ([`Unsure::Joined`]).
//!
//! Only the automatic isolation asks this. A Plane Cut keeps its own rules.

use super::*;

/// Widest strip a surface is followed across.
const REACH_MM: f32 = 10.0;
/// Only the rows of a piece nearest to the object say whether the surface goes on.
const EDGE_MM: f32 = 3.0;
/// The far side may lie this much off the surface carried on, more across a wide strip.
const STEP_MM: f32 = 0.4;
const STEP_PER_MM: f32 = 0.06;
/// Both sides face the same way within 60 degrees (8 mm across a cylinder of 15 mm radius bend 31, and
/// more on its flank).
const SAME_WAY_COS: f32 = 0.5;
/// The points looked at are one per cell of this size on both sides. The surface must go on at
/// `MIN_ON` of the near ones and at `MIN_ON_SHARE` of them (seen from the larger side of a perforated
/// plate it is 18 %: the walls of its holes are near the strip as well). Across a strip 2.5 or 8 mm
/// wide it does at 60 and more on nearly every catalogue pass, and at none at a marker block or a can.
const CELL_MM: f32 = 1.0;
const MIN_ON: usize = 10;
const MIN_ON_SHARE: f32 = 0.1;
/// A piece of fewer cells than `CRUMB` needs `CRUMB_ON`: crumbs of a real table beside the part
/// (shell scan S2, up to 78 cells) reach 23.
const CRUMB: usize = 500;
const CRUMB_ON: usize = 25;

/// A joined piece of this many points gives the note.
pub(super) const NAMED: usize = 100;

/// What the search for a surface that goes on needs besides the pieces.
pub(super) struct Gaps<'a> {
    normals: Option<&'a [Vec3]>,
    table: Option<SupportPlane>,
}

impl<'a> Gaps<'a> {
    pub(super) fn new(normals: Option<&'a [Vec3]>, table: Option<SupportPlane>) -> Self {
        Gaps { normals, table }
    }

    /// The `pieces` (none of them in `chosen`, `out` never joins) whose surface goes on that of the
    /// chosen ones, also through each other. Added to `chosen`; returns the size of the largest
    /// one beside the object. (One within its outline is a part of it: a sticker in its empty ring.)
    pub(super) fn join(&self, points: &[Vec3], pieces: &[Vec<usize>], chosen: &mut Vec<usize>, out: &HashSet<usize>) -> usize {
        let mut left: Vec<usize> = (0..pieces.len()).filter(|c| pieces[*c].len() >= MIN_ON && !chosen.contains(c) && !out.contains(c)).collect();
        let mut largest = 0;
        if left.is_empty() || chosen.is_empty() {
            return largest;
        }
        let thinned: Vec<Vec<usize>> = left.iter().map(|&c| thin(points, &pieces[c])).collect();
        let mut thinned: HashMap<usize, Vec<usize>> = left.iter().copied().zip(thinned).collect();
        let first: Vec<usize> = chosen.iter().flat_map(|&c| thin(points, &pieces[c])).collect();
        let outline = self.table.map(|t| Outline::new(points, first.iter().copied(), &t));
        let mut grid = ProximityGrid::new(points, first.into_iter(), REACH_MM);
        loop {
            let found: Vec<usize> = left.iter().copied().filter(|c| self.goes_on(points, &thinned[c], &grid)).collect();
            if found.is_empty() {
                return largest;
            }
            left.retain(|c| !found.contains(c));
            for c in found {
                largest = largest.max(if outline.as_ref().is_none_or(|o| o.leaves_out(points, &pieces[c])) { pieces[c].len() } else { 0 });
                grid.insert(points, thinned.remove(&c).unwrap_or_default().into_iter());
                chosen.push(c);
            }
        }
    }

    fn goes_on(&self, points: &[Vec3], piece: &[usize], object: &ProximityGrid) -> bool {
        let near: Vec<(f32, usize, usize)> = piece.iter().filter_map(|&i| object.nearest_within(points, points[i], REACH_MM).map(|(d, j)| (d, i, j))).collect();
        let closest = near.iter().map(|n| n.0).fold(f32::INFINITY, f32::min);
        let (mut edge, mut on) = (0usize, 0usize);
        for &(d, i, j) in near.iter().filter(|n| n.0 <= closest + EDGE_MM) {
            edge += 1;
            on += self.same_surface(points, d, i, j) as usize;
        }
        on >= if piece.len() < CRUMB { CRUMB_ON } else { MIN_ON } && on as f32 >= MIN_ON_SHARE * edge as f32
    }

    /// Whether the surface at point `i` is the one at point `j`, `d` mm away, carried on.
    fn same_surface(&self, points: &[Vec3], d: f32, i: usize, j: usize) -> bool {
        let across = points[i] - points[j];
        let tolerance = STEP_MM + STEP_PER_MM * d;
        let normal = |k: usize| self.normals.map(|n| n[k]).filter(|n| n.length_squared() > 0.25);
        match (normal(i), normal(j), &self.table) {
            // On a circle the chord is at right angles to the sum of the normals at its ends.
            (Some(a), Some(b), _) => a.dot(b) >= SAME_WAY_COS && across.dot((a + b).normalize_or_zero()).abs() <= tolerance,
            // Without normals: at the same height.
            (_, _, Some(plane)) => across.dot(plane.normal).abs() <= tolerance,
            _ => false,
        }
    }
}

/// The outline (convex) of the object on the table, to tell pieces beside it from parts of it.
pub(super) struct Outline {
    hull: Vec<(f32, f32)>,
    axes: (Vec3, Vec3),
}

impl Outline {
    pub(super) fn new(points: &[Vec3], object: impl Iterator<Item = usize>, table: &SupportPlane) -> Self {
        let u = table.normal.any_orthonormal_vector();
        let axes = (u, table.normal.cross(u));
        Outline { hull: convex_hull_2d(object.map(|i| (axes.0.dot(points[i]), axes.1.dot(points[i]))).collect()), axes }
    }

    /// Whether most of `piece` lies outside.
    pub(super) fn leaves_out(&self, points: &[Vec3], piece: &[usize]) -> bool {
        2 * piece.iter().filter(|&&i| inside_hull(&self.hull, (self.axes.0.dot(points[i]), self.axes.1.dot(points[i])), 0.0)).count() <= piece.len()
    }
}

/// One point per `CELL_MM` cell.
fn thin(points: &[Vec3], piece: &[usize]) -> Vec<usize> {
    let mut seen = VoxelSet::default();
    piece.iter().copied().filter(|&i| seen.insert(voxel_key(points[i], CELL_MM))).collect()
}
