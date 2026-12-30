//! Repairing marked points by hand — the Select Points tool's Flatten, Smooth and Fill Gap
//! (`docs/reports/2026-12-29-repair-points.md`).
//!
//! All three read one target's cloud and the hand marks (one bit per point, in the cloud's
//! order) and return the repaired cloud: the original points in their order — unmarked ones bit
//! for bit the same — with the marked ones moved, and for Fill the new points appended. A repair
//! that does not hold is refused with a plain sentence that has numbers in it.
//!
//! - [`flatten`]: the marked points move onto a plane or cylinder fitted to them (robust fits in
//!   [`crate::fit`]). A fit that does not hold (the points bend too far off it, or too few of
//!   them lie on it) is refused.
//! - [`smooth`]: the noise comes out along the normals: per marked point a height quadric is
//!   fitted to ALL points within the radius that face the same way (weighted, robust in height),
//!   and the point moves to the quadric's height at its own place. Curvature is in the quadric's
//!   squared terms, so a round or curved patch does not shrink; real steps inside the area stay
//!   (the other side's points are height outliers and drop out).
//! - [`fill`]: the gap inside the marks fills with new points that continue the surroundings: a
//!   polynomial surface fitted to the marks around each connected gap gives the heights, at the
//!   surroundings' spacing, with normals from the surface and colour from the nearest marks. It
//!   never fills outside the marks (a gap cell needs marks on both sides within the widest gap)
//!   and refuses marks that lie on two layers.
//!
//! The normals the math reads are passed in ([`RepairInput::normals`]): the cloud's own, or
//! estimated ones for a cloud whose stored normals are placeholders. Filled points store the
//! surface normal when the cloud's normals are real, else the `[0, 0, 1]` placeholder like their
//! neighbours, so the orient tools' helper keeps recognising a cloud without normals. A filled
//! point carries `confidence == 0.0` exactly — that is how the app remembers it.

use std::collections::HashMap;

use glam::Vec3;
use rayon::prelude::*;
use scancraft_core::{ColorRgba, Point3D, PointCloud};

use crate::fit;
use crate::{Oriented, Plane};

/// What Flatten fits to the marked points.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FlatSurface {
    /// The better of plane and cylinder (the cylinder when its RMS is clearly smaller).
    Auto,
    Plane,
    Cylinder,
}

/// What a repair reads.
pub struct RepairInput<'a> {
    /// The target's surface (own frame).
    pub cloud: &'a PointCloud,
    /// One bit per point, in the cloud's order.
    pub marks: &'a [u8],
    /// The normals the math reads, one per point (unit or zero): the cloud's own, or estimated
    /// ones for a cloud without real normals.
    pub normals: &'a [Vec3],
    /// Whether the cloud's stored normals are real (filled points then store the surface normal;
    /// else they store the `[0, 0, 1]` placeholder like their neighbours).
    pub real_normals: bool,
}

/// The result of a repair on one target.
#[derive(Debug)]
pub struct Repair {
    /// The repaired surface: the original points in their order (moved ones at their new places),
    /// then the filled points appended.
    pub cloud: PointCloud,
    /// (index, mm moved) of every point that moved, for the preview's colouring.
    pub moved: Vec<(u32, f32)>,
    /// Points added (filled).
    pub added: usize,
    /// Marked points the action left alone (over the move limit or without enough neighbours).
    pub left: usize,
    /// Median and largest move, mm (0 when nothing moved).
    pub median_mm: f32,
    pub largest_mm: f32,
}

/// The marked indices, in the cloud's order.
fn marked_indices(marks: &[u8]) -> Vec<u32> {
    marks.iter().enumerate().filter(|(_, m)| **m != 0).map(|(i, _)| i as u32).collect()
}

/// The median of `v` (sorted in place).
fn median_of(v: &mut [f32]) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let mid = v.len() / 2;
    *v.select_nth_unstable_by(mid, f32::total_cmp).1
}

/// The median of `v` (f64, sorted in place).
fn median_f64(v: &mut [f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mid = v.len() / 2;
    *v.select_nth_unstable_by(mid, f64::total_cmp).1
}

/// Two unit vectors square to `d` (a basis of its cross plane), right-handed with `d`.
fn ortho(d: Vec3) -> (Vec3, Vec3) {
    let u = if d.x.abs() < d.y.abs() { d.cross(Vec3::X) } else { d.cross(Vec3::Y) }.normalize();
    (u, d.cross(u).normalize())
}

/// A flat uniform grid over `points` for neighbour queries (counting sort into cell order).
/// Queries check the exact distance, so a cell larger than the query radius only costs
/// candidates, never correctness.
struct Grid {
    cell: f32,
    origin: Vec3,
    dims: [usize; 3],
    /// Cell c's points are `order[start[c]..start[c + 1]]`.
    start: Vec<u32>,
    order: Vec<u32>,
}

impl Grid {
    fn new(points: &[Vec3], cell: f32) -> Grid {
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for p in points {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        if !lo.is_finite() {
            lo = Vec3::ZERO;
            hi = Vec3::ZERO;
        }
        let mut cell = cell.max(1e-3);
        let dims = loop {
            let d = [
                ((hi.x - lo.x) / cell).floor() as usize + 1,
                ((hi.y - lo.y) / cell).floor() as usize + 1,
                ((hi.z - lo.z) / cell).floor() as usize + 1,
            ];
            let total = d[0].saturating_mul(d[1]).saturating_mul(d[2]);
            if total <= 1 << 24 || cell > 1e6 {
                break d;
            }
            cell *= 2.0;
        };
        let total = dims[0] * dims[1] * dims[2];
        let flat = |p: Vec3| -> usize {
            let c = [
                ((p.x - lo.x) / cell).floor().max(0.0) as usize,
                ((p.y - lo.y) / cell).floor().max(0.0) as usize,
                ((p.z - lo.z) / cell).floor().max(0.0) as usize,
            ];
            let c = [c[0].min(dims[0] - 1), c[1].min(dims[1] - 1), c[2].min(dims[2] - 1)];
            (c[2] * dims[1] + c[1]) * dims[0] + c[0]
        };
        let mut start = vec![0u32; total + 1];
        for p in points {
            start[flat(*p) + 1] += 1;
        }
        for c in 0..total {
            start[c + 1] += start[c];
        }
        let mut order = vec![0u32; points.len()];
        let mut next = start[..total].to_vec();
        for (i, p) in points.iter().enumerate() {
            let c = flat(*p);
            order[next[c] as usize] = i as u32;
            next[c] += 1;
        }
        Grid { cell, origin: lo, dims, start, order }
    }

    /// Calls `f(i)` for every point within `r` of `p` (exact distance checked).
    fn for_each_within(&self, points: &[Vec3], p: Vec3, r: f32, mut f: impl FnMut(usize)) {
        let reach = (r / self.cell).ceil() as isize;
        let c = [
            ((p.x - self.origin.x) / self.cell).floor() as isize,
            ((p.y - self.origin.y) / self.cell).floor() as isize,
            ((p.z - self.origin.z) / self.cell).floor() as isize,
        ];
        let r2 = r * r;
        for dz in -reach..=reach {
            let z = c[2] + dz;
            if z < 0 || z >= self.dims[2] as isize {
                continue;
            }
            for dy in -reach..=reach {
                let y = c[1] + dy;
                if y < 0 || y >= self.dims[1] as isize {
                    continue;
                }
                for dx in -reach..=reach {
                    let x = c[0] + dx;
                    if x < 0 || x >= self.dims[0] as isize {
                        continue;
                    }
                    let cell = (z as usize * self.dims[1] + y as usize) * self.dims[0] + x as usize;
                    for k in self.start[cell]..self.start[cell + 1] {
                        let i = self.order[k as usize] as usize;
                        if points[i].distance_squared(p) <= r2 {
                            f(i);
                        }
                    }
                }
            }
        }
    }

    /// Whether any point lies within `r` of `p`.
    fn any_within(&self, points: &[Vec3], p: Vec3, r: f32) -> bool {
        let mut found = false;
        self.for_each_within(points, p, r, |_| found = true);
        found
    }
}

/// The points near the marks (within `margin` mm of the marks' bounding box): a compact copy
/// with the map back to the cloud's indices.
struct Near {
    /// The near points' positions.
    pos: Vec<Vec3>,
    /// Near index -> cloud index.
    src: Vec<u32>,
    /// Cloud index -> near index (`u32::MAX` when the point is not near).
    near_of: Vec<u32>,
}

impl Near {
    fn new(cloud: &PointCloud, marks: &[u8], margin: f32) -> Near {
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        let mut any = false;
        for (i, p) in cloud.points.iter().enumerate() {
            if marks.get(i).copied().unwrap_or(0) == 0 {
                continue;
            }
            any = true;
            let q = Vec3::from(p.position);
            lo = lo.min(q);
            hi = hi.max(q);
        }
        if !any {
            return Near { pos: Vec::new(), src: Vec::new(), near_of: vec![u32::MAX; cloud.points.len()] };
        }
        lo -= Vec3::splat(margin);
        hi += Vec3::splat(margin);
        let mut pos = Vec::new();
        let mut src = Vec::new();
        let mut near_of = vec![u32::MAX; cloud.points.len()];
        for (i, p) in cloud.points.iter().enumerate() {
            let q = Vec3::from(p.position);
            if q.x >= lo.x && q.x <= hi.x && q.y >= lo.y && q.y <= hi.y && q.z >= lo.z && q.z <= hi.z {
                near_of[i] = pos.len() as u32;
                pos.push(q);
                src.push(i as u32);
            }
        }
        Near { pos, src, near_of }
    }

    /// The near indices of the marked points.
    fn marked_near(&self, marks: &[u8]) -> Vec<u32> {
        marks
            .iter()
            .enumerate()
            .filter(|(_, m)| **m != 0)
            .filter_map(|(i, _)| match self.near_of[i] {
                u32::MAX => None,
                n => Some(n),
            })
            .collect()
    }
}

/// The point pitch (mm): the median over a sample of the marked points of sqrt(π/12) x the
/// distance to the 12th neighbour among the near points (for a grid of pitch s the 12th neighbour
/// sits at s x sqrt(12/π)).
fn estimate_pitch(near: &Near, marked: &[u32]) -> f32 {
    if near.pos.len() < 13 || marked.is_empty() {
        return 0.5;
    }
    let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
    for p in &near.pos {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let diag = (hi - lo).length().max(1e-3);
    let cell = (diag / 32.0).clamp(0.5, 4.0);
    let grid = Grid::new(&near.pos, cell);
    let reach = (8.0 * cell).max(2.0);
    let stride = (marked.len() / 2000).max(1);
    let mut d12: Vec<f32> = Vec::new();
    for &ni in marked.iter().step_by(stride) {
        let p = near.pos[ni as usize];
        let mut ds: Vec<f32> = Vec::new();
        grid.for_each_within(&near.pos, p, reach, |j| ds.push(near.pos[j].distance(p)));
        if ds.len() >= 13 {
            // Only the 13th smallest distance is read: select it instead of sorting them all.
            d12.push(*ds.select_nth_unstable_by(12, f32::total_cmp).1);
        }
    }
    if d12.is_empty() {
        return 0.5;
    }
    (median_of(&mut d12) * (std::f32::consts::PI / 12.0).sqrt()).clamp(0.02, 50.0)
}

/// The shape error of a fit over the marked points: per `cell_mm` cell (at least `min` points)
/// the squared mean residual minus variance/n — the systematic part, with the noise removed —
/// averaged over the cells, rooted. A noisy flat patch scores ~0; a bent one scores its bend.
/// Points beyond `limit` (the robust fit's drop limit) are left out.
fn shape_error(cloud: &PointCloud, idx: &[u32], res: &[f32], limit: f32, cell_mm: f32, min: usize) -> f32 {
    let mut cells: HashMap<(i32, i32, i32), (f64, f64, usize)> = HashMap::new();
    for (&i, &r) in idx.iter().zip(res.iter()) {
        if r.abs() > limit {
            continue;
        }
        let p = Vec3::from(cloud.points[i as usize].position);
        let key = ((p.x / cell_mm).floor() as i32, (p.y / cell_mm).floor() as i32, (p.z / cell_mm).floor() as i32);
        let e = cells.entry(key).or_insert((0.0, 0.0, 0));
        e.0 += r as f64;
        e.1 += (r as f64) * (r as f64);
        e.2 += 1;
    }
    let (mut acc, mut n) = (0.0f64, 0usize);
    for (sum, sumsq, cnt) in cells.values() {
        if *cnt < min {
            continue;
        }
        let mean = sum / *cnt as f64;
        let var = (sumsq / *cnt as f64) - mean * mean;
        acc += mean * mean - var / *cnt as f64;
        n += 1;
    }
    if n == 0 {
        return 0.0;
    }
    (acc / n as f64).max(0.0).sqrt() as f32
}

/// A fitted surface to move points onto.
enum Surface2 {
    Plane(Plane),
    Cyl { q: Vec3, a: Vec3, r: f32 },
}

impl Surface2 {
    /// The signed residual of `p` (distance to the plane; distance to the axis minus the radius).
    fn residual(&self, p: Vec3) -> f32 {
        match self {
            Surface2::Plane(pl) => pl.distance(p),
            Surface2::Cyl { q, a, r } => {
                let w = p - *q;
                (w - *a * w.dot(*a)).length() - *r
            }
        }
    }

    /// `p` moved onto the surface (along the plane normal, or radially to the axis).
    fn project(&self, p: Vec3) -> Vec3 {
        match self {
            Surface2::Plane(pl) => p - pl.normal * pl.distance(p),
            Surface2::Cyl { q, a, r } => {
                let w = p - *q;
                let t = w.dot(*a);
                let radial = w - *a * t;
                let d = radial.length();
                if d < 1e-6 {
                    p
                } else {
                    *q + *a * t + radial * (*r / d)
                }
            }
        }
    }

    fn name(&self) -> &'static str {
        match self {
            Surface2::Plane(_) => "plane",
            Surface2::Cyl { .. } => "cylinder",
        }
    }
}

/// Flatten: the marked points move onto a plane or cylinder fitted to them. Refused when the fit
/// does not hold: under 80 % of the marks lie on it, or they bend more than 0.15 mm off it (the
/// shape error). Marks over 2 mm off the surface stay and are counted in [`Repair::left`].
pub fn flatten(input: &RepairInput, surface: FlatSurface) -> Result<Repair, String> {
    let cloud = input.cloud;
    if input.marks.len() != cloud.points.len() {
        return Err("The marks belong to an older surface".to_string());
    }
    let idx = marked_indices(input.marks);
    if idx.len() < 30 {
        return Err(format!("Mark at least 30 points to flatten ({} marked)", idx.len()));
    }
    // The fit reads at most 5 000 evenly picked marks.
    let stride = (idx.len() / 5000).max(1);
    let oriented: Vec<Oriented> = idx
        .iter()
        .step_by(stride)
        .map(|&i| (Vec3::from(cloud.points[i as usize].position), input.normals[i as usize]))
        .collect();
    let plane = fit::plane_of(&oriented).ok_or_else(|| "The marked points do not make a surface to flatten onto".to_string())?;
    let cyl = match surface {
        FlatSurface::Plane => None,
        _ => fit::cylinder_of(&oriented, &plane.plane),
    };
    let (surf, sigma) = match surface {
        FlatSurface::Plane => (Surface2::Plane(plane.plane), plane.sigma_mm),
        FlatSurface::Cylinder => match cyl {
            Some(c) => (
                Surface2::Cyl { q: c.point, a: c.axis, r: c.radius },
                c.sigma_mm,
            ),
            None => return Err("No cylinder fits the marked points: they are not round. Choose Plane or Auto.".to_string()),
        },
        FlatSurface::Auto => match cyl {
            Some(c) if c.rms_mm < 0.975 * plane.rms_mm => (
                Surface2::Cyl { q: c.point, a: c.axis, r: c.radius },
                c.sigma_mm,
            ),
            _ => (Surface2::Plane(plane.plane), plane.sigma_mm),
        },
    };
    // All marks against the chosen surface.
    let res: Vec<f32> = idx.iter().map(|&i| surf.residual(Vec3::from(cloud.points[i as usize].position))).collect();
    let limit = 3.0 * sigma;
    let kept = res.iter().filter(|r| r.abs() <= limit).count();
    let share = kept as f32 / res.len() as f32;
    if share < 0.8 {
        return Err(format!(
            "The marked points do not share one surface: only {:.0} % lie on the best {}. Mark one face at a time.",
            100.0 * share,
            surf.name()
        ));
    }
    let e = shape_error(cloud, &idx, &res, limit, 1.5, 8);
    if e > 0.15 {
        return Err(match surf {
            Surface2::Plane(_) => format!("The marked points are not flat: they bend {e:.2} mm off the best plane. Mark a smaller area or choose Cylinder."),
            Surface2::Cyl { .. } => format!("The marked points are not round: they bend {e:.2} mm off the best cylinder. Mark a smaller area or choose Plane."),
        });
    }
    // Move the marks within 2 mm of the surface onto it; the rest stay.
    let mut points = cloud.points.clone();
    let mut moved: Vec<(u32, f32)> = Vec::new();
    let mut left = 0usize;
    for (&i, &r) in idx.iter().zip(res.iter()) {
        if r.abs() > 2.0 {
            left += 1;
            continue;
        }
        let p = Vec3::from(points[i as usize].position);
        let q = surf.project(p);
        let d = (q - p).length();
        if d > 1e-4 {
            points[i as usize].position = q.to_array();
            moved.push((i, d));
        }
    }
    if moved.is_empty() {
        return Err(format!("The marked points already lie on the {}: nothing moves.", surf.name()));
    }
    let mut dists: Vec<f32> = moved.iter().map(|(_, d)| *d).collect();
    let median_mm = median_of(&mut dists);
    let largest_mm = dists.iter().copied().fold(0.0f32, f32::max);
    Ok(Repair { cloud: PointCloud::from_points(points), moved, added: 0, left, median_mm, largest_mm })
}

/// A height quadric z = a x² + b y² + c xy + d x + e y + f in a local frame.
#[derive(Clone, Copy, Debug)]
struct Quadric {
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    e: f64,
    f: f64,
}

impl Quadric {
    fn at(&self, x: f64, y: f64) -> f64 {
        self.a * x * x + self.b * y * y + self.c * x * y + self.d * x + self.e * y + self.f
    }
}

/// Solves a NxN linear system by Gaussian elimination with partial pivoting. None when singular.
fn solve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for col in 0..N {
        let piv = (col..N).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[piv][col].abs() < 1e-12 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for row in (col + 1)..N {
            let f = a[row][col] / a[col][col];
            for k in col..N {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; N];
    for i in (0..N).rev() {
        x[i] = (b[i] - (0..N).map(|k| if k > i { a[i][k] * x[k] } else { 0.0 }).sum::<f64>()) / a[i][i];
    }
    Some(x)
}

/// The weighted least-squares quadric through `pts` (x, y, z, weight), `active` selecting the
/// points. None when the system is singular (e.g. all points on a line). Only the upper triangle
/// of the normal matrix is accumulated (it is symmetric) and mirrored before the solve.
fn solve_quadric(pts: &[(f64, f64, f64, f64)], active: &[bool]) -> Option<Quadric> {
    let mut ata = [[0.0f64; 6]; 6];
    let mut atb = [0.0f64; 6];
    for (i, p) in pts.iter().enumerate() {
        if !active[i] {
            continue;
        }
        let (x, y, z, w) = *p;
        let row = [x * x, y * y, x * y, x, y, 1.0];
        for a in 0..6 {
            atb[a] += w * row[a] * z;
            for b in a..6 {
                ata[a][b] += w * row[a] * row[b];
            }
        }
    }
    for a in 0..6 {
        for b in 0..a {
            ata[a][b] = ata[b][a];
        }
    }
    let s = solve(ata, atb)?;
    Some(Quadric { a: s[0], b: s[1], c: s[2], d: s[3], e: s[4], f: s[5] })
}

/// Reused per-thread buffers of the robust fits (a fit runs once per marked point; allocating
/// its vectors each time cost more than the fit itself).
#[derive(Default)]
struct FitScratch {
    active: Vec<bool>,
    res: Vec<f64>,
    dev: Vec<f64>,
}

/// The robust height quadric through `pts`: three rounds at 4σ, 2.8σ, 2σ dropping the points
/// beyond kσ of the residuals (σ = 1.4826 x MAD, at least 0.01 mm, capped by `sigma_cap` so a
/// bimodal neighbourhood — a step inside the radius — does not inflate σ and hide the step) and
/// refitting. A round that drops nothing still hands over to the next, tighter k.
fn fit_quadric_robust(pts: &[(f64, f64, f64, f64)], sigma_cap: f64, sc: &mut FitScratch) -> Option<Quadric> {
    sc.active.clear();
    sc.active.resize(pts.len(), true);
    let mut q = solve_quadric(pts, &sc.active)?;
    for k in [4.0f64, 2.8, 2.0] {
        // The active points' residuals, once per round (the drop test reuses them).
        sc.res.clear();
        for (i, p) in pts.iter().enumerate() {
            if sc.active[i] {
                sc.res.push(p.2 - q.at(p.0, p.1));
            }
        }
        if sc.res.len() < 12 {
            break;
        }
        let med = median_f64(&mut sc.res);
        sc.dev.clear();
        sc.dev.extend(sc.res.iter().map(|r| (r - med).abs()));
        let sigma = (1.4826 * median_f64(&mut sc.dev)).min(sigma_cap).max(0.01);
        let limit = k * sigma;
        let mut changed = false;
        let mut ri = 0;
        for (i, _) in pts.iter().enumerate() {
            if !sc.active[i] {
                continue;
            }
            let r = sc.res[ri];
            ri += 1;
            if (r - med).abs() > limit {
                sc.active[i] = false;
                changed = true;
            }
        }
        if sc.active.iter().filter(|a| **a).count() < 12 {
            break;
        }
        if changed {
            q = solve_quadric(pts, &sc.active)?;
        }
    }
    Some(q)
}

/// Smooth: the noise comes out of the marked points along their normals, with one strength
/// setting (1-6, default 3). Per marked point a height quadric is fitted to ALL near points
/// within the radius that face the same way (weighted (1 - d²/r²)², robust in height), and the
/// point moves to the quadric's height at its own place, along its averaged normal. The radius is
/// max((3 + strength) x pitch, 5σ). Points with fewer than 12 neighbours or a move over 6σ stay
/// (counted in [`Repair::left`]).
pub fn smooth(input: &RepairInput, strength: u32) -> Result<Repair, String> {
    let cloud = input.cloud;
    if input.marks.len() != cloud.points.len() {
        return Err("The marks belong to an older surface".to_string());
    }
    let idx = marked_indices(input.marks);
    if idx.is_empty() {
        return Err("No points marked to smooth".to_string());
    }
    let strength = strength.clamp(1, 6) as f32;
    let near = Near::new(cloud, input.marks, 30.0);
    let marked = near.marked_near(input.marks);
    if marked.len() < 12 || near.pos.len() < 12 {
        return Err("Too few points around the marks to smooth".to_string());
    }
    // The normals the math reads, per near point.
    let nnorm: Vec<Vec3> = near.src.iter().map(|&ci| input.normals[ci as usize]).collect();
    let pitch = estimate_pitch(&near, &marked);
    let r0 = (3.0 + strength) * pitch;
    // The grid's cell is half the radius: the gather then scans (2.5 r)³ instead of (3 r)³.
    let mut grid = Grid::new(&near.pos, (0.5 * r0).max(0.1));
    // The noise level: 1.4826 x MAD of the sampled quadric residuals at r0.
    let sigma = estimate_noise(&near, &marked, &nnorm, &grid, r0);
    let r = r0.max(5.0 * sigma);
    if r > 2.0 * r0 {
        grid = Grid::new(&near.pos, (0.5 * r).max(0.1));
    }
    let r2 = r * r;
    // Per marked point: gather the neighbours once, average the frame normal, fit, move.
    enum Step {
        Moved(u32, Vec3, f32),
        /// The guards refused this point (too few neighbours, move over 6σ, no usable normal).
        Left,
        /// Nothing to move (the quadric's height at the point is ~0).
        Unchanged,
    }
    // Per-thread scratch: the gather and fit buffers are reused between points (allocating them
    // per point cost more than the fit itself).
    struct Scratch {
        js: Vec<usize>,
        pts: Vec<(f64, f64, f64, f64)>,
        fit: FitScratch,
    }
    let results: Vec<Step> = marked
        .par_iter()
        .map_init(
            || Scratch { js: Vec::with_capacity(256), pts: Vec::with_capacity(128), fit: FitScratch::default() },
            |sc, &ni| {
                let ci = near.src[ni as usize];
                let p = near.pos[ni as usize];
                let n_raw = nnorm[ni as usize];
                if n_raw.length() < 0.5 {
                    return Step::Left;
                }
                let n_raw = n_raw.normalize();
                sc.js.clear();
                grid.for_each_within(&near.pos, p, r, |j| sc.js.push(j));
                if sc.js.len() < 12 {
                    return Step::Left;
                }
                // The frame normal: the neighbours' average over those facing as the point does.
                let mut acc = Vec3::ZERO;
                for &j in sc.js.iter() {
                    let nj = nnorm[j];
                    if nj.dot(n_raw) > 0.7 {
                        acc += nj;
                    }
                }
                let n = if acc.length() > 1e-6 { acc.normalize() } else { n_raw };
                let (u, v) = ortho(n);
                sc.pts.clear();
                for &j in sc.js.iter() {
                    if nnorm[j].dot(n) <= 0.7 {
                        continue;
                    }
                    let w = near.pos[j] - p;
                    let d2 = w.length_squared();
                    let wt = (1.0 - d2 / r2).max(0.0);
                    let wt = wt * wt;
                    if wt <= 1e-6 {
                        continue;
                    }
                    sc.pts.push((w.dot(u) as f64, w.dot(v) as f64, w.dot(n) as f64, wt as f64));
                }
                if sc.pts.len() < 12 {
                    return Step::Left;
                }
                // At most 100 neighbours, by even stride (compacted in place).
                if sc.pts.len() > 100 {
                    let stride = sc.pts.len().div_ceil(100);
                    let mut k = 0;
                    for i in (0..sc.pts.len()).step_by(stride) {
                        sc.pts[k] = sc.pts[i];
                        k += 1;
                    }
                    sc.pts.truncate(k);
                }
                let Some(q) = fit_quadric_robust(&sc.pts, (2.5 * sigma as f64).max(0.05), &mut sc.fit) else { return Step::Left };
                let f = q.f;
                if f.abs() > 6.0 * sigma as f64 {
                    return Step::Left;
                }
                if f.abs() < 1e-4 {
                    return Step::Unchanged;
                }
                Step::Moved(ci, p + n * f as f32, f.abs() as f32)
            },
        )
        .collect();
    let mut points = cloud.points.clone();
    let mut moved: Vec<(u32, f32)> = Vec::new();
    let mut left = 0usize;
    for res in results {
        match res {
            Step::Moved(ci, q, d) => {
                points[ci as usize].position = q.to_array();
                moved.push((ci, d));
            }
            Step::Left => left += 1,
            Step::Unchanged => {}
        }
    }
    if moved.is_empty() {
        return Err("Nothing moves: the marked points are already smooth at this strength".to_string());
    }
    let mut dists: Vec<f32> = moved.iter().map(|(_, d)| *d).collect();
    let median_mm = median_of(&mut dists);
    let largest_mm = dists.iter().copied().fold(0.0f32, f32::max);
    Ok(Repair { cloud: PointCloud::from_points(points), moved, added: 0, left, median_mm, largest_mm })
}

/// The noise level (mm): 1.4826 x MAD of the quadric residuals of up to 2 000 sampled marks,
/// fitted at `r0`.
fn estimate_noise(near: &Near, marked: &[u32], nnorm: &[Vec3], grid: &Grid, r0: f32) -> f32 {
    let stride = (marked.len() / 2000).max(1);
    let r2 = r0 * r0;
    let mut pool: Vec<f64> = Vec::new();
    let mut scratch = FitScratch::default();
    for &ni in marked.iter().step_by(stride) {
        let p = near.pos[ni as usize];
        let n_raw = nnorm[ni as usize];
        if n_raw.length() < 0.5 {
            continue;
        }
        let n_raw = n_raw.normalize();
        let mut js: Vec<usize> = Vec::new();
        grid.for_each_within(&near.pos, p, r0, |j| js.push(j));
        if js.len() < 12 {
            continue;
        }
        let mut acc = Vec3::ZERO;
        for &j in &js {
            let nj = nnorm[j];
            if nj.dot(n_raw) > 0.7 {
                acc += nj;
            }
        }
        let n = if acc.length() > 1e-6 { acc.normalize() } else { n_raw };
        let (u, v) = ortho(n);
        let mut pts: Vec<(f64, f64, f64, f64)> = Vec::new();
        for &j in &js {
            if nnorm[j].dot(n) <= 0.7 {
                continue;
            }
            let w = near.pos[j] - p;
            let d2 = w.length_squared();
            let wt = (1.0 - d2 / r2).max(0.0);
            let wt = wt * wt;
            if wt <= 1e-6 {
                continue;
            }
            pts.push((w.dot(u) as f64, w.dot(v) as f64, w.dot(n) as f64, wt as f64));
        }
        if pts.len() < 12 {
            continue;
        }
        if pts.len() > 100 {
            let stride = pts.len().div_ceil(100);
            pts = pts.into_iter().step_by(stride).collect();
        }
        let Some(q) = fit_quadric_robust(&pts, f64::INFINITY, &mut scratch) else { continue };
        // Up to 32 evenly strided residuals join the pool.
        let stride = pts.len().div_ceil(32).max(1);
        for p in pts.iter().step_by(stride) {
            pool.push(p.2 - q.at(p.0, p.1));
        }
    }
    if pool.len() < 12 {
        return 0.05;
    }
    let med = median_f64(&mut pool);
    let mut dev: Vec<f64> = pool.iter().map(|r| (r - med).abs()).collect();
    (1.4826 * median_f64(&mut dev)).max(0.01) as f32
}

/// A polynomial height field over the (u, v) frame, degrees 2 (quadric) or 3 (cubic).
#[derive(Clone, Copy, Debug)]
struct Poly {
    /// The coefficients: [1, x, y, x², xy, y², x³, x²y, xy², y³]; unused high terms are 0.
    c: [f64; 10],
    degree: usize,
}

impl Poly {
    fn at(&self, x: f64, y: f64) -> f64 {
        let c = &self.c;
        let mut h = c[0] + c[1] * x + c[2] * y + c[3] * x * x + c[4] * x * y + c[5] * y * y;
        if self.degree >= 3 {
            h += c[6] * x * x * x + c[7] * x * x * y + c[8] * x * y * y + c[9] * y * y * y;
        }
        h
    }

    fn grad(&self, x: f64, y: f64) -> (f64, f64) {
        let c = &self.c;
        let hx = c[1] + 2.0 * c[3] * x + c[4] * y + if self.degree >= 3 { 3.0 * c[6] * x * x + 2.0 * c[7] * x * y + c[8] * y * y } else { 0.0 };
        let hy = c[2] + c[4] * x + 2.0 * c[5] * y + if self.degree >= 3 { c[7] * x * x + 2.0 * c[8] * x * y + 3.0 * c[9] * y * y } else { 0.0 };
        (hx, hy)
    }
}

/// The robust polynomial fit (degree 2 or 3) of the height field through `pts` (x, y, h): three
/// rounds dropping the points beyond 3 x max(1.4826 x MAD, 0.05 mm) and refitting. Returns the
/// polynomial and the kept flags.
fn fit_poly(pts: &[(f64, f64, f64)], degree: usize) -> Option<(Poly, Vec<bool>)> {
    let n_terms = if degree >= 3 { 10 } else { 6 };
    let row_of = |x: f64, y: f64| -> [f64; 10] {
        let mut r = [0.0; 10];
        r[0] = 1.0;
        r[1] = x;
        r[2] = y;
        r[3] = x * x;
        r[4] = x * y;
        r[5] = y * y;
        if degree >= 3 {
            r[6] = x * x * x;
            r[7] = x * x * y;
            r[8] = x * y * y;
            r[9] = y * y * y;
        }
        r
    };
    let solve_active = |active: &[bool]| -> Option<[f64; 10]> {
        let mut ata = [[0.0f64; 10]; 10];
        let mut atb = [0.0f64; 10];
        for (i, p) in pts.iter().enumerate() {
            if !active[i] {
                continue;
            }
            let row = row_of(p.0, p.1);
            for a in 0..n_terms {
                atb[a] += row[a] * p.2;
                for b in 0..n_terms {
                    ata[a][b] += row[a] * row[b];
                }
            }
        }
        // Solve the n_terms x n_terms leading system (the unused rows are zero and singular).
        let mut out = [0.0f64; 10];
        if n_terms == 6 {
            let mut a6 = [[0.0f64; 6]; 6];
            let mut b6 = [0.0f64; 6];
            for i in 0..6 {
                b6[i] = atb[i];
                for j in 0..6 {
                    a6[i][j] = ata[i][j];
                }
            }
            let s = solve(a6, b6)?;
            out[..6].copy_from_slice(&s);
        } else {
            out = solve(ata, atb)?;
        }
        Some(out)
    };
    let mut active = vec![true; pts.len()];
    let mut poly = Poly { c: solve_active(&active)?, degree };
    for _ in 0..3 {
        let mut res: Vec<f64> = pts.iter().zip(active.iter()).filter(|(_, a)| **a).map(|(p, _)| p.2 - poly.at(p.0, p.1)).collect();
        if res.len() < 12 {
            break;
        }
        let med = median_f64(&mut res);
        let mut dev: Vec<f64> = res.iter().map(|r| (r - med).abs()).collect();
        let sigma = (1.4826 * median_f64(&mut dev)).max(0.05);
        let limit = 3.0 * sigma;
        let mut changed = false;
        for (i, p) in pts.iter().enumerate() {
            if active[i] && (p.2 - poly.at(p.0, p.1) - med).abs() > limit {
                active[i] = false;
                changed = true;
            }
        }
        if !changed || active.iter().filter(|a| **a).count() < 12 {
            break;
        }
        poly = Poly { c: solve_active(&active)?, degree };
    }
    Some((poly, active))
}

/// The RMS of `poly`'s residuals over the kept points.
fn poly_rms(pts: &[(f64, f64, f64)], poly: &Poly, kept: &[bool]) -> f32 {
    let mut sum = 0.0f64;
    let mut n = 0usize;
    for (i, p) in pts.iter().enumerate() {
        if !kept[i] {
            continue;
        }
        let r = p.2 - poly.at(p.0, p.1);
        sum += r * r;
        n += 1;
    }
    if n == 0 {
        return f32::INFINITY;
    }
    (sum / n as f64).sqrt() as f32
}

/// Fill Gap: the gap inside the marks fills with new points that continue the surroundings.
///
/// With real normals the marks must face one way (their mean normal is the frame; marks facing
/// over 60° away or backwards are refused); with estimated normals, whose signs can be mixed,
/// the frame comes from the marked points instead. Gap cells are raster cells (cell = the point
/// pitch) inside the marks' area with no marks, no point of the reference surface near their
/// centre (a robust height quadric fitted to the marks around each node of a coarse grid says
/// what the surface is locally, so a curved marked surface is followed; a face behind the gap
/// sits off it and does not block the cell), and marks on both sides on at least 5 of 8 lines
/// through the cell, the two sides within `widest_mm` of each other — so nothing outside the
/// marks fills, at any rotation of an inner corner. Per connected gap the marks within 5 mm fit
/// a robust height polynomial (quadric; cubic when the marked band is at least 3 mm wide,
/// clearly better and close to the quadric over the gap), refused when the marks bend over
/// 0.15 mm off the quadric, when the two sides of the gap sit at different heights against the
/// fit (a step reads as two levels and is refused with its height), when a significant minority
/// of the marks lies systematically off the fit (an asymmetric step the robust fit dropped),
/// when one connected ring of marks leaves the lines crossing the gap at different heights
/// against the trend of the marks away from the rim (a step the single fit absorbed into a
/// ramp), or when they lie on two layers.
/// New points sit every pitch/4, nearest the rim first, accepted at 0.8 x pitch from every
/// existing point and every accepted one, at most 200 000. They carry the surface normal (or
/// the placeholder when the cloud's normals are not real), the colour of the 4 nearest marks,
/// and `confidence == 0.0` — the filled flag.
pub fn fill(input: &RepairInput, widest_mm: f32) -> Result<Repair, String> {
    let cloud = input.cloud;
    if input.marks.len() != cloud.points.len() {
        return Err("The marks belong to an older surface".to_string());
    }
    let idx = marked_indices(input.marks);
    if idx.len() < 60 {
        return Err(format!("Mark the points around the gap (at least 60 points; {} marked)", idx.len()));
    }
    let widest = widest_mm.clamp(1.0, 30.0);
    let origin = idx.iter().map(|&i| Vec3::from(cloud.points[i as usize].position)).sum::<Vec3>() / idx.len() as f32;
    // The frame. With real normals it is their mean, and marks facing backwards or far away are
    // refused. Estimated normals can carry mixed signs (sign propagation breaks on wavy or
    // saddle-shaped sheets), so there the frame comes from the marked points — the smallest
    // eigenvector of their covariance — and the sign checks are left to the height checks below.
    let mut mean = Vec3::ZERO;
    for &i in &idx {
        mean += input.normals[i as usize];
    }
    let n = if input.real_normals {
        if mean.length() < 1e-3 {
            return Err("The marked points have no usable normals to fill from".to_string());
        }
        let n = mean.normalize();
        let (mut back, mut away) = (0usize, 0usize);
        for &i in &idx {
            let d = input.normals[i as usize].dot(n);
            if d < 0.0 {
                back += 1;
            } else if d < 0.5 {
                away += 1;
            }
        }
        if back as f32 > 0.05 * idx.len() as f32 {
            return Err("Two faces are marked: mark the points around one gap.".to_string());
        }
        if away as f32 > 0.05 * idx.len() as f32 {
            return Err("The marked points face different ways: mark one gap at a time.".to_string());
        }
        n
    } else {
        let mut cov = [[0.0f64; 3]; 3];
        for &i in &idx {
            let w = (Vec3::from(cloud.points[i as usize].position) - origin).as_dvec3();
            for a in 0..3 {
                for b in 0..3 {
                    cov[a][b] += w[a] * w[b];
                }
            }
        }
        let (_, vecs) = crate::eigen::eigen3(cov);
        let mut n = crate::eigen::vec3_of(&vecs, 0);
        if n == Vec3::ZERO {
            n = mean.normalize_or_zero();
        }
        if n == Vec3::ZERO {
            n = Vec3::Z;
        }
        if n.dot(mean) < 0.0 {
            n = -n;
        }
        n
    };
    let (u, v) = ortho(n);
    // The near points and the pitch.
    let near = Near::new(cloud, input.marks, widest + 10.0);
    let marked = near.marked_near(input.marks);
    let pitch = estimate_pitch(&near, &marked);
    // The 2D raster over the near points, in the (u, v) frame at `origin`.
    let (mut umin, mut umax, mut vmin, mut vmax) = (f32::INFINITY, f32::NEG_INFINITY, f32::INFINITY, f32::NEG_INFINITY);
    for p in &near.pos {
        let w = *p - origin;
        let (x, y) = (w.dot(u), w.dot(v));
        umin = umin.min(x);
        umax = umax.max(x);
        vmin = vmin.min(y);
        vmax = vmax.max(y);
    }
    let pad = widest + 2.0 * pitch;
    umin -= pad;
    umax += pad;
    vmin -= pad;
    vmax += pad;
    let (cell2d, nu, nv) = {
        let mut c = pitch.max(0.05);
        loop {
            let nu = ((umax - umin) / c).ceil() as usize + 1;
            let nv = ((vmax - vmin) / c).ceil() as usize + 1;
            if nu.saturating_mul(nv) <= 1 << 22 || c > 1e4 {
                break (c, nu, nv);
            }
            c *= 2.0;
        }
    };
    let n_cells = nu * nv;
    let cell_of = |x: f32, y: f32| -> Option<usize> {
        let iu = ((x - umin) / cell2d).floor() as isize;
        let iv = ((y - vmin) / cell2d).floor() as isize;
        if iu < 0 || iv < 0 || iu >= nu as isize || iv >= nv as isize {
            return None;
        }
        Some(iv as usize * nu + iu as usize)
    };
    let xy_of = |p: Vec3| -> (f32, f32) {
        let w = p - origin;
        (w.dot(u), w.dot(v))
    };
    // All near points per cell and the marked points per cell (counting sorts).
    let mut point_start = vec![0u32; n_cells + 1];
    let mut mark_start = vec![0u32; n_cells + 1];
    for (ni, p) in near.pos.iter().enumerate() {
        let (x, y) = xy_of(*p);
        if let Some(c) = cell_of(x, y) {
            point_start[c + 1] += 1;
            if input.marks[near.src[ni] as usize] != 0 {
                mark_start[c + 1] += 1;
            }
        }
    }
    for c in 0..n_cells {
        point_start[c + 1] += point_start[c];
        mark_start[c + 1] += mark_start[c];
    }
    let n_pts = point_start[n_cells] as usize;
    let mut point_order = vec![0u32; n_pts];
    let n_marks = mark_start[n_cells] as usize;
    let mut mark_order = vec![0u32; n_marks];
    let mut cursor = point_start[..n_cells].to_vec();
    let mut mcursor = mark_start[..n_cells].to_vec();
    for (ni, p) in near.pos.iter().enumerate() {
        let (x, y) = xy_of(*p);
        if let Some(c) = cell_of(x, y) {
            point_order[cursor[c] as usize] = ni as u32;
            cursor[c] += 1;
            if input.marks[near.src[ni] as usize] != 0 {
                mark_order[mcursor[c] as usize] = ni as u32;
                mcursor[c] += 1;
            }
        }
    }
    let points_in = |c: usize| -> &[u32] { &point_order[point_start[c] as usize..point_start[c + 1] as usize] };
    let marks_in = |c: usize| -> &[u32] { &mark_order[mark_start[c] as usize..mark_start[c + 1] as usize] };
    // The median height of each cell's marks (read when a march hits the cell): the height the
    // marked surface has there, to compare the two sides of a gap against each other.
    let mut mark_h = vec![0.0f32; n_cells];
    for c in 0..n_cells {
        let m = marks_in(c);
        if m.is_empty() {
            continue;
        }
        let mut hs: Vec<f32> = m.iter().map(|&ni| (near.pos[ni as usize] - origin).dot(n)).collect();
        mark_h[c] = median_of(&mut hs);
    }
    // The marks' cell bounding box (gap cells are searched only inside it, +1 cell).
    let (mut cu0, mut cu1, mut cv0, mut cv1) = (nu, 0usize, nv, 0usize);
    for (ni, p) in near.pos.iter().enumerate() {
        if input.marks[near.src[ni] as usize] == 0 {
            continue;
        }
        let (x, y) = xy_of(*p);
        if let Some(c) = cell_of(x, y) {
            let (iu, iv) = (c % nu, c / nu);
            cu0 = cu0.min(iu);
            cu1 = cu1.max(iu);
            cv0 = cv0.min(iv);
            cv1 = cv1.max(iv);
        }
    }
    if cu1 < cu0 || cv1 < cv0 {
        return Err("No marks to fill from".to_string());
    }
    // The reference surface, locally: a robust height quadric fitted to the marks around each
    // node of a coarse grid over the raster. (One global quadric bends off a curved marked
    // surface further than its tolerance, which read intact surface as empty and filled it with
    // spurious points.) A near point counts as occupying its raster cell only when it lies on
    // the reference near it (within that node's tolerance), so a face behind the gap — the back
    // of a plate, a table under the part — projects into the same cells but sits off the surface
    // and no longer blocks the gap. Points too far from any fitted node to judge count as on
    // the surface: they can only block a cell, never open one.
    let node_step = ((3.0 / cell2d).ceil() as usize).max(2);
    let nodes_u = nu.div_ceil(node_step);
    let nodes_v = nv.div_ceil(node_step);
    let n_nodes = nodes_u * nodes_v;
    let node_cell = |k: usize| -> usize {
        let iu = (k % nodes_u) * node_step;
        let iv = (k / nodes_u) * node_step;
        iv.min(nv - 1) * nu + iu.min(nu - 1)
    };
    // The distance of each cell to the nearest mark cell (in cells), to skip nodes with no
    // marks in reach.
    let r_max = widest + 6.0;
    let mut dist_mark = vec![u32::MAX; n_cells];
    {
        let mut queue: Vec<usize> = Vec::new();
        for c in 0..n_cells {
            if !marks_in(c).is_empty() {
                dist_mark[c] = 0;
                queue.push(c);
            }
        }
        let mut head = 0;
        while head < queue.len() {
            let c = queue[head];
            head += 1;
            let (iu, iv) = (c % nu, c / nu);
            for (du, dv) in [(1isize, 0isize), (-1, 0), (0, 1), (0, -1)] {
                let (ju, jv) = (iu as isize + du, iv as isize + dv);
                if ju < 0 || jv < 0 || ju >= nu as isize || jv >= nv as isize {
                    continue;
                }
                let d = jv as usize * nu + ju as usize;
                if dist_mark[d] == u32::MAX {
                    dist_mark[d] = dist_mark[c] + 1;
                    queue.push(d);
                }
            }
        }
    }
    // The node fits: (height quadric in the (u, v) frame, tolerance), None where no fit holds.
    let node_fits: Vec<Option<(Poly, f32)>> = (0..n_nodes)
        .into_par_iter()
        .map(|k| {
            let c = node_cell(k);
            if dist_mark[c] == u32::MAX || dist_mark[c] as f32 * cell2d > r_max {
                return None;
            }
            let (iu, iv) = (c % nu, c / nu);
            let cx = umin + (iu as f32 + 0.5) * cell2d;
            let cy = vmin + (iv as f32 + 0.5) * cell2d;
            // Gather the marks within a radius that grows until enough are found (kept small
            // at the start so a node's fit follows its own side of a gap, not both).
            let mut r = 1.5f32.max(2.0 * cell2d);
            let mut gathered: Vec<u32> = Vec::new();
            loop {
                gathered.clear();
                let reach = (r / cell2d).ceil() as isize;
                for dv in -reach..=reach {
                    for du in -reach..=reach {
                        let (ju, jv) = (iu as isize + du, iv as isize + dv);
                        if ju < 0 || jv < 0 || ju >= nu as isize || jv >= nv as isize {
                            continue;
                        }
                        let wx = umin + (ju as f32 + 0.5) * cell2d - cx;
                        let wy = vmin + (jv as f32 + 0.5) * cell2d - cy;
                        if wx * wx + wy * wy > r * r {
                            continue;
                        }
                        gathered.extend_from_slice(marks_in(jv as usize * nu + ju as usize));
                    }
                }
                if gathered.len() >= 24 || r >= r_max {
                    break;
                }
                r = (r * 1.6).min(r_max);
            }
            if gathered.len() < 8 {
                return None;
            }
            let stride = (gathered.len() / 300).max(1);
            let pts: Vec<(f64, f64, f64)> = gathered
                .iter()
                .step_by(stride)
                .map(|&ni| {
                    let w = near.pos[ni as usize] - origin;
                    (w.dot(u) as f64, w.dot(v) as f64, w.dot(n) as f64)
                })
                .collect();
            let (poly, kept) = fit_poly(&pts, 2)?;
            if kept.iter().filter(|k| **k).count() < 8 {
                return None;
            }
            let rms = poly_rms(&pts, &poly, &kept);
            Some((poly, (3.0 * rms).clamp(0.75, 2.0)))
        })
        .collect();
    // Each cell's nearest fitted node (BFS from the fitted nodes, capped so a fit is never
    // read far from where it was fitted); cells beyond the cap keep no node.
    let node_cap = (2 * node_step + 2) as u32;
    let mut nearest_node = vec![u32::MAX; n_cells];
    {
        let mut ndist = vec![u32::MAX; n_cells];
        let mut queue: Vec<usize> = Vec::new();
        for k in 0..n_nodes {
            if node_fits[k].is_some() {
                let c = node_cell(k);
                if ndist[c] == u32::MAX {
                    ndist[c] = 0;
                    nearest_node[c] = k as u32;
                    queue.push(c);
                }
            }
        }
        let mut head = 0;
        while head < queue.len() {
            let c = queue[head];
            head += 1;
            if ndist[c] >= node_cap {
                continue;
            }
            let (iu, iv) = (c % nu, c / nu);
            for (du, dv) in [(1isize, 0isize), (-1, 0), (0, 1), (0, -1)] {
                let (ju, jv) = (iu as isize + du, iv as isize + dv);
                if ju < 0 || jv < 0 || ju >= nu as isize || jv >= nv as isize {
                    continue;
                }
                let d = jv as usize * nu + ju as usize;
                if ndist[d] == u32::MAX {
                    ndist[d] = ndist[c] + 1;
                    nearest_node[d] = nearest_node[c];
                    queue.push(d);
                }
            }
        }
    }
    // Which near points lie on the reference surface near them, and which cells hold one.
    let on_surface: Vec<bool> = near
        .pos
        .iter()
        .map(|p| {
            let w = *p - origin;
            let (x, y) = (w.dot(u), w.dot(v));
            let Some(c) = cell_of(x, y) else { return true };
            let k = nearest_node[c] as usize;
            let Some((poly, tol)) = node_fits.get(k).and_then(|f| f.as_ref()) else { return true };
            (w.dot(n) as f64 - poly.at(x as f64, y as f64)).abs() as f32 <= *tol
        })
        .collect();
    let mut cell_on = vec![false; n_cells];
    for (ni, p) in near.pos.iter().enumerate() {
        if !on_surface[ni] {
            continue;
        }
        let (x, y) = xy_of(*p);
        if let Some(c) = cell_of(x, y) {
            cell_on[c] = true;
        }
    }
    // A cell counts as occupied when a point within occ_r of its centre lies on the reference
    // surface: the intact surface blocks its cells, a face behind it does not.
    let occ_r = (1.5 * pitch).max(0.75 * cell2d);
    let reach = (occ_r / cell2d).ceil() as isize;
    let occupied = |iu: isize, iv: isize| -> bool {
        let mut any = false;
        for dv in -reach..=reach {
            for du in -reach..=reach {
                let (ju, jv) = (iu + du, iv + dv);
                if ju >= 0 && jv >= 0 && (ju as usize) < nu && (jv as usize) < nv && cell_on[jv as usize * nu + ju as usize] {
                    any = true;
                }
            }
        }
        if !any {
            return false;
        }
        let cx = umin + (iu as f32 + 0.5) * cell2d;
        let cy = vmin + (iv as f32 + 0.5) * cell2d;
        for dv in -reach..=reach {
            for du in -reach..=reach {
                let (ju, jv) = (iu + du, iv + dv);
                if ju < 0 || jv < 0 || ju >= nu as isize || jv >= nv as isize {
                    continue;
                }
                for &ni in points_in(jv as usize * nu + ju as usize) {
                    if !on_surface[ni as usize] {
                        continue;
                    }
                    let (x, y) = xy_of(near.pos[ni as usize]);
                    if (x - cx).powi(2) + (y - cy).powi(2) <= occ_r * occ_r {
                        return true;
                    }
                }
            }
        }
        false
    };
    // Gap cells: no marks, not occupied, inside the marks' box, with marks on both sides on
    // >= 5 of 8 lines, the two sides within `widest` of each other. Five lines keep the empty
    // quadrant beside an inner corner from filling with air whatever the corner's rotation:
    // four fixed lines reach round an axis-aligned corner, and a rotated corner puts four
    // lines across the empty quadrant — never five (measured over rotations 0-45°).
    // The 8 line directions, each oriented into the same half-plane (dx > 0, or dx == 0 with
    // dy > 0) so the height difference of a line's two sides has a comparable sign on every
    // line: h(side the direction points to) - h(other side).
    let dirs: Vec<(f32, f32)> = (0..8)
        .map(|k| {
            let a = k as f32 * std::f32::consts::PI / 8.0;
            let (dx, dy) = (a.cos(), a.sin());
            if dx < 0.0 || (dx == 0.0 && dy < 0.0) { (-dx, -dy) } else { (dx, dy) }
        })
        .collect();
    let march = |cx: f32, cy: f32, dx: f32, dy: f32| -> Option<(f32, usize)> {
        let steps = (widest / cell2d).ceil() as i32 + 1;
        for s in 1..=steps {
            let t = s as f32 * cell2d;
            if t > widest {
                break;
            }
            if let Some(c) = cell_of(cx + dx * t, cy + dy * t) {
                if !marks_in(c).is_empty() {
                    return Some((t, c));
                }
            }
        }
        None
    };
    // The mark cells a gap cell's lines hit on both sides: (gap cell, +side cell, -side cell,
    // away sign). The height difference of the two sides is judged later, per component,
    // against that component's fitted surface (raw heights in the mean-normal frame tilt on a
    // curved surface with unequal mark bands and read a smooth slope as a step).
    let mut line_hits: Vec<(u32, u32, u32, f32)> = Vec::new();
    let mut gap = vec![false; n_cells];
    for iv in cv0.saturating_sub(1)..=(cv1 + 1).min(nv - 1) {
        for iu in cu0.saturating_sub(1)..=(cu1 + 1).min(nu - 1) {
            let c = iv * nu + iu;
            if !marks_in(c).is_empty() || occupied(iu as isize, iv as isize) {
                continue;
            }
            let cx = umin + (iu as f32 + 0.5) * cell2d;
            let cy = vmin + (iv as f32 + 0.5) * cell2d;
            let mut lines = 0;
            for (dx, dy) in &dirs {
                if let (Some((tp, cp)), Some((tm, cm))) = (march(cx, cy, *dx, *dy), march(cx, cy, -*dx, -*dy)) {
                    if tp + tm <= widest {
                        lines += 1;
                        // Oriented away from the origin: h(side away) - h(side toward).
                        let s = if cx * dx + cy * dy >= 0.0 { 1.0f32 } else { -1.0f32 };
                        line_hits.push((c as u32, cp as u32, cm as u32, s));
                    }
                }
            }
            if lines >= 5 {
                gap[c] = true;
            }
        }
    }
    if !gap.iter().any(|g| *g) {
        return Err("No gap inside the marks: mark the points around the gap, or widen Widest gap".to_string());
    }
    // Connected gap cells (4-connectivity), and each cell's BFS distance to the nearest mark cell
    // (rim first).
    let mut comp_of = vec![u32::MAX; n_cells];
    let mut dist = vec![u32::MAX; n_cells];
    let mut queue: Vec<usize> = Vec::new();
    for c in 0..n_cells {
        if !marks_in(c).is_empty() {
            dist[c] = 0;
            queue.push(c);
        }
    }
    let mut head = 0;
    while head < queue.len() {
        let c = queue[head];
        head += 1;
        let (iu, iv) = (c % nu, c / nu);
        for (du, dv) in [(1isize, 0isize), (-1, 0), (0, 1), (0, -1)] {
            let (ju, jv) = (iu as isize + du, iv as isize + dv);
            if ju < 0 || jv < 0 || ju >= nu as isize || jv >= nv as isize {
                continue;
            }
            let d = jv as usize * nu + ju as usize;
            if gap[d] && dist[d] == u32::MAX {
                dist[d] = dist[c] + 1;
                queue.push(d);
            }
        }
    }
    let mut comps: Vec<Vec<usize>> = Vec::new();
    for c in 0..n_cells {
        if !gap[c] || comp_of[c] != u32::MAX {
            continue;
        }
        let id = comps.len() as u32;
        let mut cells = Vec::new();
        let mut stack = vec![c];
        comp_of[c] = id;
        while let Some(cc) = stack.pop() {
            cells.push(cc);
            let (iu, iv) = (cc % nu, cc / nu);
            for (du, dv) in [(1isize, 0isize), (-1, 0), (0, 1), (0, -1)] {
                let (ju, jv) = (iu as isize + du, iv as isize + dv);
                if ju < 0 || jv < 0 || ju >= nu as isize || jv >= nv as isize {
                    continue;
                }
                let d = jv as usize * nu + ju as usize;
                if gap[d] && comp_of[d] == u32::MAX {
                    comp_of[d] = id;
                    stack.push(d);
                }
            }
        }
        comps.push(cells);
    }
    // Components too small to fill are dropped (the odd cell beside an inner corner that five
    // lines reach round at some rotations), and the rest remapped, so the "no gap" answer
    // stays honest.
    {
        let mut remap = vec![u32::MAX; comps.len()];
        let mut kept: Vec<Vec<usize>> = Vec::with_capacity(comps.len());
        for (i, cells) in comps.drain(..).enumerate() {
            if cells.len() >= 4 {
                remap[i] = kept.len() as u32;
                kept.push(cells);
            } else {
                for &c in &cells {
                    comp_of[c] = u32::MAX;
                }
            }
        }
        for c in 0..n_cells {
            let id = comp_of[c];
            if id != u32::MAX {
                comp_of[c] = remap[id as usize];
            }
        }
        comps = kept;
    }
    if comps.is_empty() {
        return Err("No gap inside the marks: mark the points around the gap, or widen Widest gap".to_string());
    }
    // The line hits of each component's cells, for the two-levels check.
    let mut comp_lines: Vec<Vec<(u32, u32, u32, f32)>> = vec![Vec::new(); comps.len()];
    for &(c, cp, cm, s) in &line_hits {
        let id = comp_of[c as usize];
        if id != u32::MAX {
            comp_lines[id as usize].push((c, cp, cm, s));
        }
    }
    // The piece-linking grid and the around-mark stamps are shared by all components (rebuilding
    // them per component cost a pass over all near points each time).
    let link = 2.5 * pitch;
    let link_grid = Grid::new(&near.pos, link.max(0.05));
    let mut seen = vec![0u32; near.pos.len()];
    // The neighbour grid over the near points, for the distance checks and the colours.
    let near_grid = Grid::new(&near.pos, (0.8 * pitch).max(0.05));
    let min_d = 0.8 * pitch;
    let mut filled: Vec<Point3D> = Vec::new();
    // Accepted candidates, in an incremental hash grid of cell min_d.
    let mut cand: HashMap<(i32, i32, i32), Vec<Vec3>> = HashMap::new();
    let cand_key = |p: Vec3| -> (i32, i32, i32) {
        ((p.x / min_d).floor() as i32, (p.y / min_d).floor() as i32, (p.z / min_d).floor() as i32)
    };
    let mut skipped_small = 0usize;
    for (comp_id, cells) in comps.iter().enumerate() {
        if filled.len() >= 200_000 {
            break;
        }
        if cells.len() > 200_000 {
            let area = cells.len() as f32 * cell2d * cell2d;
            return Err(format!(
                "The gap inside the marks is too large to check (about {area:.0} mm²): mark a smaller area round the gap."
            ));
        }
        // The marks within 5 mm (2D) of the component's cells.
        let reach_cells = (5.0 / cell2d).ceil() as isize;
        let mut around: Vec<u32> = Vec::new();
        let stamp = comp_id as u32 + 1;
        for &c in cells {
            let (iu, iv) = (c % nu, c / nu);
            for dv in -reach_cells..=reach_cells {
                for du in -reach_cells..=reach_cells {
                    let (ju, jv) = (iu as isize + du, iv as isize + dv);
                    if ju < 0 || jv < 0 || ju >= nu as isize || jv >= nv as isize {
                        continue;
                    }
                    for &ni in marks_in(jv as usize * nu + ju as usize) {
                        if seen[ni as usize] != stamp {
                            seen[ni as usize] = stamp;
                            around.push(ni);
                        }
                    }
                }
            }
        }
        if around.len() < 60 {
            skipped_small += 1;
            continue;
        }
        // The pieces: connected components of `around` via 3D links within 2.5 pitches.
        let around_set: std::collections::HashSet<u32> = around.iter().copied().collect();
        let mut piece_of: HashMap<u32, u32> = HashMap::new();
        let mut pieces: Vec<Vec<u32>> = Vec::new();
        for &ni in &around {
            if piece_of.contains_key(&ni) {
                continue;
            }
            let id = pieces.len() as u32;
            let mut piece = Vec::new();
            let mut stack = vec![ni];
            piece_of.insert(ni, id);
            while let Some(cur) = stack.pop() {
                piece.push(cur);
                let p = near.pos[cur as usize];
                link_grid.for_each_within(&near.pos, p, link, |j| {
                    let j = j as u32;
                    if around_set.contains(&j) && !piece_of.contains_key(&j) {
                        piece_of.insert(j, id);
                        stack.push(j);
                    }
                });
            }
            pieces.push(piece);
        }
        // Two layers: pieces close in 2D at a consistent height offset.
        if pieces.len() >= 2 {
            let h_of = |ni: u32| (near.pos[ni as usize] - origin).dot(n);
            let reach2 = (2.0 * pitch / cell2d).ceil() as isize;
            for a in 0..pieces.len() {
                for b in (a + 1)..pieces.len() {
                    let idb = b as u32;
                    let mut diffs: Vec<f32> = Vec::new();
                    for &na in &pieces[a] {
                        let (xa, ya) = xy_of(near.pos[na as usize]);
                        // Pairs read in 2D (the raster cells around na), not by 3D distance: a
                        // layer behind pairs by projection, which is what this check looks for.
                        let ciu = ((xa - umin) / cell2d).floor() as isize;
                        let civ = ((ya - vmin) / cell2d).floor() as isize;
                        for dv in -reach2..=reach2 {
                            for du in -reach2..=reach2 {
                                let (ju, jv) = (ciu + du, civ + dv);
                                if ju < 0 || jv < 0 || ju >= nu as isize || jv >= nv as isize {
                                    continue;
                                }
                                for &nb in points_in(jv as usize * nu + ju as usize) {
                                    if piece_of.get(&nb) != Some(&idb) {
                                        continue;
                                    }
                                    let (xb, yb) = xy_of(near.pos[nb as usize]);
                                    let d2 = (xa - xb).powi(2) + (ya - yb).powi(2);
                                    if d2 <= (2.0 * pitch).powi(2) {
                                        diffs.push(h_of(na) - h_of(nb));
                                    }
                                }
                            }
                        }
                    }
                    if diffs.len() >= 4 {
                        let med = median_of(&mut diffs);
                        let mut dev: Vec<f32> = diffs.iter().map(|d| (d - med).abs()).collect();
                        let mad = median_of(&mut dev);
                        if med.abs() > 0.5 && med.abs() > 3.0 * mad {
                            return Err(format!(
                                "The marked points lie on two layers {:.1} mm apart: mark one layer's gap at a time.",
                                med.abs()
                            ));
                        }
                    }
                }
            }
        }
        // A robust height quadric per piece — the natural sides of the gap — for the
        // two-levels check below: each side's own trend, extrapolated to the gap centre. (A fit
        // per small neighbourhood is ill-conditioned in the narrow direction and explodes when
        // extrapolated; a piece's band is a well-conditioned 2D region.)
        let mut piece_fit: Vec<Option<Poly>> = Vec::with_capacity(pieces.len());
        for piece in &pieces {
            let stride = (piece.len() / 1500).max(1);
            let ppts: Vec<(f64, f64, f64)> = piece
                .iter()
                .step_by(stride)
                .map(|&ni| {
                    let w = near.pos[ni as usize] - origin;
                    (w.dot(u) as f64, w.dot(v) as f64, w.dot(n) as f64)
                })
                .collect();
            piece_fit.push(if ppts.len() >= 8 { fit_poly(&ppts, 2).map(|(p, _)| p) } else { None });
        }
        // The two sides of the gap at different heights: each side's own fit extrapolated to
        // the gap cell's centre must meet the other side's there. A step across the gap leaves
        // the two apart on every line that crosses it, under one of the two orientations (a
        // slot reads consistently by direction, a round gap by away-from-centre); a smooth
        // surface — curved, or tilted in the mean-normal frame by unequal mark bands — lets
        // both sides meet within the fit error, because each fit carries its own trend instead
        // of one global frame. Two levels are not one surface to continue. Below ~0.3 mm — the
        // scan noise — a step may still be bridged. (After the overlapping-pieces check above:
        // layers that overlap in 2D are named first; a single connected ring of marks is one
        // piece and never trips this. Lines whose two sides belong to one piece fall back to
        // the raw height difference, which a frame tilt can only inflate by the tilt over that
        // short distance.)
        if pieces.len() >= 2 {
            let piece_of_cell = |c: u32| -> Option<u32> { marks_in(c as usize).first().and_then(|&ni| piece_of.get(&ni).copied()) };
            for orient in 0..2 {
                let mut dh: Vec<f32> = Vec::new();
                for &(c, cp, cm, s) in &comp_lines[comp_id] {
                    let (iu, iv) = (c as usize % nu, c as usize / nu);
                    let cx = (umin + (iu as f32 + 0.5) * cell2d) as f64;
                    let cy = (vmin + (iv as f32 + 0.5) * cell2d) as f64;
                    let d = match (piece_of_cell(cp), piece_of_cell(cm)) {
                        (Some(pa), Some(pb)) if pa != pb => match (&piece_fit[pa as usize], &piece_fit[pb as usize]) {
                            (Some(fa), Some(fb)) => (fa.at(cx, cy) - fb.at(cx, cy)) as f32,
                            _ => continue,
                        },
                        _ => mark_h[cp as usize] - mark_h[cm as usize],
                    };
                    dh.push(if orient == 0 { d } else { s * d });
                }
                if dh.len() < 8 {
                    continue;
                }
                let med = median_of(&mut dh);
                if med.abs() <= 0.3 {
                    continue;
                }
                let clear: Vec<f32> = dh.iter().copied().filter(|d| d.abs() > 0.15).collect();
                let same = clear.iter().filter(|d| **d * med > 0.0).count();
                if !clear.is_empty() && same as f32 >= 0.8 * clear.len() as f32 {
                    return Err(format!(
                        "The marked points lie on two levels {:.1} mm apart: mark one level's gap at a time.",
                        med.abs()
                    ));
                }
            }
        }
        // The height field data in the (u, v, n) frame.
        let pts: Vec<(f64, f64, f64)> = around
            .iter()
            .map(|&ni| {
                let w = near.pos[ni as usize] - origin;
                (w.dot(u) as f64, w.dot(v) as f64, w.dot(n) as f64)
            })
            .collect();
        // The band: the 90th percentile of the marks' 2D distance to the component's cells.
        // (Scanned in the 5 mm window round each mark — the nearest component cell is always
        // in it — instead of over all the component's cells per mark.)
        let mut band_raw: Vec<f32> = Vec::new();
        for &ni in &around {
            let (x, y) = xy_of(near.pos[ni as usize]);
            let ciu = ((x - umin) / cell2d).floor() as isize;
            let civ = ((y - vmin) / cell2d).floor() as isize;
            let mut best = f32::INFINITY;
            for dv in -reach_cells..=reach_cells {
                for du in -reach_cells..=reach_cells {
                    let (ju, jv) = (ciu + du, civ + dv);
                    if ju < 0 || jv < 0 || ju >= nu as isize || jv >= nv as isize {
                        continue;
                    }
                    let cc = jv as usize * nu + ju as usize;
                    if comp_of[cc] != comp_id as u32 {
                        continue;
                    }
                    let cx = umin + (ju as f32 + 0.5) * cell2d;
                    let cy = vmin + (jv as f32 + 0.5) * cell2d;
                    best = best.min(((x - cx).powi(2) + (y - cy).powi(2)).sqrt());
                }
            }
            band_raw.push(best);
        }
        let mut band = band_raw.clone();
        band.sort_by(f32::total_cmp);
        let band_mm = band.get(band.len() * 9 / 10).copied().unwrap_or(0.0);
        // One connected piece of marks round the gap (a ring): the per-piece fits above cannot
        // separate the two sides — a single robust fit can absorb a minority level into a ramp.
        // Judge the lines that cross the gap by their raw height difference against the trend
        // of the marks away from the rim: a frame tilt or curvature moves both ends of a line
        // together and cancels in the difference, while a step across the gap leaves them
        // apart by about the step, whatever the fit made of it.
        if pieces.len() == 1 && !comp_lines[comp_id].is_empty() {
            let rim_mm = (2.5 * pitch).max(1.5);
            let outer: Vec<(f64, f64, f64)> = around
                .iter()
                .zip(band_raw.iter())
                .filter(|(_, d)| **d > rim_mm)
                .map(|(&ni, _)| {
                    let w = near.pos[ni as usize] - origin;
                    (w.dot(u) as f64, w.dot(v) as f64, w.dot(n) as f64)
                })
                .collect();
            let opoly = if outer.len() >= 24 && outer.len() + 8 < around.len() {
                fit_poly(&outer, 2).and_then(|(p, kept)| (poly_rms(&outer, &p, &kept) <= 0.5).then_some(p))
            } else {
                None
            };
            if let Some(opoly) = opoly {
                let centre_of = |c: u32| {
                    let (iu, iv) = (c as usize % nu, c as usize / nu);
                    (
                        (umin + (iu as f32 + 0.5) * cell2d) as f64,
                        (vmin + (iv as f32 + 0.5) * cell2d) as f64,
                    )
                };
                for orient in 0..2 {
                    let mut dh: Vec<f32> = Vec::new();
                    for &(_, cp, cm, s) in &comp_lines[comp_id] {
                        let (xcp, ycp) = centre_of(cp);
                        let (xcm, ycm) = centre_of(cm);
                        let d = (mark_h[cp as usize] - mark_h[cm as usize])
                            - (opoly.at(xcp, ycp) - opoly.at(xcm, ycm)) as f32;
                        dh.push(if orient == 0 { d } else { s * d });
                    }
                    if dh.len() < 8 {
                        continue;
                    }
                    let med = median_of(&mut dh);
                    if med.abs() <= 0.3 {
                        continue;
                    }
                    let clear: Vec<f32> = dh.iter().copied().filter(|d| d.abs() > 0.15).collect();
                    let same = clear.iter().filter(|d| **d * med > 0.0).count();
                    if !clear.is_empty() && same as f32 >= 0.8 * clear.len() as f32 {
                        return Err(format!(
                            "The marked points lie on two levels {:.1} mm apart: mark one level's gap at a time.",
                            med.abs()
                        ));
                    }
                }
            }
        }
        // The fit: quadric; cubic when the band is wide enough and clearly better.
        let (quad, qkept) = fit_poly(&pts, 2).ok_or_else(|| "The marks around the gap do not make a surface to continue".to_string())?;
        let around_cloud_idx: Vec<u32> = around.iter().map(|&ni| near.src[ni as usize]).collect();
        let qrms = poly_rms(&pts, &quad, &qkept);
        // The shape error against the quadric first. A step across the gap bends any single
        // quadric by about half the step; the cubic must not rescue that into a ramp between
        // two levels — it refines a surface the quadric already holds, never one it does not.
        let res_q: Vec<f32> = pts.iter().map(|p| (p.2 - quad.at(p.0, p.1)) as f32).collect();
        let drop_q = 3.0 * qrms.max(0.05);
        let e_q = shape_error(cloud, &around_cloud_idx, &res_q, drop_q, 1.5, 8);
        if e_q > 0.15 {
            return Err(format!(
                "The marked points do not continue one surface: they bend {e_q:.2} mm off the fit. Mark a smaller area."
            ));
        }
        let mut poly = quad;
        let mut rms = qrms;
        if band_mm >= 3.0 {
            if let Some((cubic, ckept)) = fit_poly(&pts, 3) {
                let crms = poly_rms(&pts, &cubic, &ckept);
                // Accepted only when clearly better and close to the quadric over the gap cells.
                let mut worst = 0.0f64;
                for &c in cells {
                    let (iu, iv) = (c % nu, c / nu);
                    let cx = (umin + (iu as f32 + 0.5) * cell2d) as f64;
                    let cy = (vmin + (iv as f32 + 0.5) * cell2d) as f64;
                    worst = worst.max((cubic.at(cx, cy) - quad.at(cx, cy)).abs());
                }
                if crms < 0.8 * rms && worst <= 0.5 + 2.0 * rms as f64 {
                    poly = cubic;
                    rms = crms;
                }
            }
        }
        // The shape error over the marks against the chosen fit (the robust drop limit around
        // the fit's RMS).
        let res: Vec<f32> = pts.iter().map(|p| (p.2 - poly.at(p.0, p.1)) as f32).collect();
        let drop = 3.0 * rms.max(0.05);
        let e = shape_error(cloud, &around_cloud_idx, &res, drop, 1.5, 8);
        if e > 0.15 {
            return Err(format!("The marked points do not continue one surface: they bend {e:.2} mm off the fit. Mark a smaller area."));
        }
        // Marks the fit left out: a minority level the robust fit dropped as outliers (an
        // asymmetric step across the gap, one connected piece of marks) must not be bridged
        // with a ramp — the shape error above skips exactly those points. A coherent minority
        // sitting systematically off a tight fit is a second level, not noise or curvature:
        // curvature misfit inflates the fit's RMS along with it, a step leaves the majority
        // tight, so the bar scales with the fit's own RMS.
        let mut off: Vec<f32> = res.iter().copied().filter(|r| r.abs() > drop).collect();
        if off.len() >= 8 {
            let med = median_of(&mut off);
            let same = off.iter().filter(|r| r.signum() == med.signum()).count();
            if med.abs() > 0.6_f32.max(6.0 * rms) && same as f32 >= 0.8 * off.len() as f32 {
                return Err(format!(
                    "The marked points lie on two levels {:.1} mm apart: mark one level's gap at a time.",
                    med.abs()
                ));
            }
        }
        // Candidates: every pitch/4 in the gap cells, nearest the rim first.
        let mut ordered = cells.clone();
        ordered.sort_by_key(|&c| dist[c]);
        let sub = (cell2d / (pitch * 0.25)).ceil().clamp(1.0, 8.0) as usize;
        for &c in &ordered {
            if filled.len() >= 200_000 {
                break;
            }
            let (iu, iv) = (c % nu, c / nu);
            let x0 = umin + iu as f32 * cell2d;
            let y0 = vmin + iv as f32 * cell2d;
            for sy in 0..sub {
                for sx in 0..sub {
                    let x = x0 + (sx as f32 + 0.5) * cell2d / sub as f32;
                    let y = y0 + (sy as f32 + 0.5) * cell2d / sub as f32;
                    let h = poly.at(x as f64, y as f64) as f32;
                    let pos = origin + u * x + v * y + n * h;
                    // At least 0.8 x pitch from every existing point and every accepted one.
                    if near_grid.any_within(&near.pos, pos, min_d) {
                        continue;
                    }
                    let key = cand_key(pos);
                    let mut too_close = false;
                    for dz in -1..=1 {
                        for dy in -1..=1 {
                            for dx in -1..=1 {
                                if let Some(list) = cand.get(&(key.0 + dx, key.1 + dy, key.2 + dz)) {
                                    if list.iter().any(|q| q.distance_squared(pos) < min_d * min_d) {
                                        too_close = true;
                                    }
                                }
                            }
                        }
                    }
                    if too_close {
                        continue;
                    }
                    // The normal from the surface, signed like the marks'; the colour of the 4
                    // nearest marks.
                    let (hx, hy) = poly.grad(x as f64, y as f64);
                    let normal = (n - u * hx as f32 - v * hy as f32).normalize_or_zero();
                    let mut near_marks: Vec<(f32, usize)> = Vec::new();
                    near_grid.for_each_within(&near.pos, pos, (4.0 * pitch).max(2.0), |j| {
                        if input.marks[near.src[j] as usize] != 0 {
                            near_marks.push((near.pos[j].distance(pos), j));
                        }
                    });
                    near_marks.sort_by(|a, b| a.0.total_cmp(&b.0));
                    let color = if near_marks.is_empty() {
                        ColorRgba::GRAY
                    } else {
                        let mut acc = [0.0f64; 3];
                        let mut wsum = 0.0f64;
                        for (d, j) in near_marks.iter().take(4) {
                            let w = 1.0 / (*d as f64).max(1e-3);
                            let c = cloud.points[near.src[*j] as usize].color;
                            acc[0] += c.r as f64 * w;
                            acc[1] += c.g as f64 * w;
                            acc[2] += c.b as f64 * w;
                            wsum += w;
                        }
                        ColorRgba {
                            r: (acc[0] / wsum).round() as u8,
                            g: (acc[1] / wsum).round() as u8,
                            b: (acc[2] / wsum).round() as u8,
                            a: 255,
                        }
                    };
                    let mut p = Point3D::new(pos.to_array()).with_color(color);
                    p.normal = if input.real_normals { normal.to_array() } else { [0.0, 0.0, 1.0] };
                    p.confidence = 0.0;
                    cand.entry(key).or_default().push(pos);
                    filled.push(p);
                }
            }
        }
    }
    if filled.is_empty() {
        return Err(if skipped_small > 0 {
            "No gap filled: too few marks around it (at least 60 within 5 mm)".to_string()
        } else {
            "No room for new points inside the marks: the gap is already sampled".to_string()
        });
    }
    let added = filled.len();
    let mut points = cloud.points.clone();
    points.extend(filled);
    Ok(Repair { cloud: PointCloud::from_points(points), moved: Vec::new(), added, left: 0, median_mm: 0.0, largest_mm: 0.0 })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A small deterministic RNG (xorshift64) so the patches are reproducible.
    struct Rng(u64);

    impl Rng {
        fn next(&mut self) -> f32 {
            let mut x = self.0;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            self.0 = x;
            (x >> 40) as f32 / (1u64 << 24) as f32
        }

        fn gauss(&mut self) -> f32 {
            // Box-Muller.
            let u1 = self.next().max(1e-7);
            let u2 = self.next();
            (-2.0 * u1.ln()).sqrt() * (std::f32::consts::TAU * u2).cos()
        }
    }

    /// A patch sampled on a pitch grid; `f(x, y)` gives the exact position and normal, noise is
    /// added along the normal.
    fn patch<F: Fn(f32, f32) -> (Vec3, Vec3)>(half: f32, pitch: f32, noise: f32, seed: u64, f: F) -> PointCloud {
        let mut rng = Rng(seed);
        let n = (2.0 * half / pitch).floor() as i32;
        let mut points = Vec::new();
        for iy in -n..=n {
            for ix in -n..=n {
                let (x, y) = (ix as f32 * pitch, iy as f32 * pitch);
                let (p, nrm) = f(x, y);
                let p = p + nrm * (noise * rng.gauss());
                points.push(Point3D::new(p.to_array()).with_normal(nrm.to_array()));
            }
        }
        PointCloud::from_points(points)
    }

    fn plane_patch(half: f32, pitch: f32, noise: f32, seed: u64) -> PointCloud {
        patch(half, pitch, noise, seed, |x, y| (Vec3::new(x, y, 0.0), Vec3::Z))
    }

    /// A cylinder patch, radius `r`, axis along Y through (0, 0, -r); the patch centre is the
    /// origin. `half` is the half width along the arc and along Y.
    fn cylinder_patch(r: f32, half: f32, pitch: f32, noise: f32, seed: u64) -> PointCloud {
        patch(half, pitch, noise, seed, move |a, y| {
            let ang = a / r;
            (
                Vec3::new(r * ang.sin(), y, r * ang.cos() - r),
                Vec3::new(ang.sin(), 0.0, ang.cos()),
            )
        })
    }

    /// A gentle double curve z = 0.004 x² + 0.006 y².
    fn curve_patch(half: f32, pitch: f32, noise: f32, seed: u64) -> PointCloud {
        patch(half, pitch, noise, seed, |x, y| {
            (
                Vec3::new(x, y, 0.004 * x * x + 0.006 * y * y),
                Vec3::new(-0.008 * x, -0.012 * y, 1.0).normalize(),
            )
        })
    }

    fn curve_h(x: f32, y: f32) -> f32 {
        0.004 * x * x + 0.006 * y * y
    }

    /// The distance of `p` to the patch's truth surface.
    fn truth(kind: &str, r: f32, p: Vec3) -> f32 {
        match kind {
            "plane" => p.z.abs(),
            "cylinder" => ((p.x * p.x + (p.z + r) * (p.z + r)).sqrt() - r).abs(),
            "step" => (p.z - if p.x > 0.0 { 0.5 } else { 0.0 }).abs(),
            _ => (p.z - curve_h(p.x, p.y)).abs(),
        }
    }

    /// Marks: one bit per point.
    fn marks_of(cloud: &PointCloud, f: impl Fn(Vec3) -> bool) -> Vec<u8> {
        cloud.points.iter().map(|p| if f(Vec3::from(p.position)) { 1 } else { 0 }).collect()
    }

    fn normals_of(cloud: &PointCloud) -> Vec<Vec3> {
        cloud.points.iter().map(|p| Vec3::from(p.normal)).collect()
    }

    fn input<'a>(cloud: &'a PointCloud, marks: &'a [u8], normals: &'a [Vec3]) -> RepairInput<'a> {
        RepairInput { cloud, marks, normals, real_normals: true }
    }

    /// (RMS, mean, worst) of the truth distances of the given points.
    fn stats(kind: &str, r: f32, cloud: &PointCloud, ids: &[u32]) -> (f32, f32, f32) {
        let ds: Vec<f32> = ids.iter().map(|&i| truth(kind, r, Vec3::from(cloud.points[i as usize].position))).collect();
        let rms = (ds.iter().map(|d| d * d).sum::<f32>() / ds.len().max(1) as f32).sqrt();
        let mean = ds.iter().sum::<f32>() / ds.len().max(1) as f32;
        let worst = ds.iter().copied().fold(0.0f32, f32::max);
        (rms, mean, worst)
    }

    fn all_ids(cloud: &PointCloud) -> Vec<u32> {
        (0..cloud.points.len() as u32).collect()
    }

    /// The marked ids inside (`|x|, |y| < inner`) and at the border (outer `border` mm of the
    /// marked square).
    fn inside_border(cloud: &PointCloud, marks: &[u8], inner: f32, border: f32) -> (Vec<u32>, Vec<u32>) {
        let mut inside = Vec::new();
        let mut edge = Vec::new();
        for (i, p) in cloud.points.iter().enumerate() {
            if marks[i] == 0 {
                continue;
            }
            let q = Vec3::from(p.position);
            let m = q.x.abs().max(q.y.abs());
            if m > inner - border {
                edge.push(i as u32);
            } else {
                inside.push(i as u32);
            }
        }
        (inside, edge)
    }

    #[test]
    fn flatten_plane_reduces_noise_and_keeps_unmarked_bit_for_bit() {
        let cloud = plane_patch(20.0, 0.3, 0.15, 7);
        let marks = marks_of(&cloud, |p| p.x.abs() < 10.0 && p.y.abs() < 10.0);
        let normals = normals_of(&cloud);
        let before = stats("plane", 0.0, &cloud, &all_ids(&cloud));
        let rep = flatten(&input(&cloud, &marks, &normals), FlatSurface::Auto).expect("flatten holds on a plane");
        // Unmarked points are bit for bit the same.
        for (i, p) in cloud.points.iter().enumerate() {
            if marks[i] == 0 {
                assert_eq!(p, &rep.cloud.points[i], "unmarked point {i} changed");
            }
        }
        let marked: Vec<u32> = marks.iter().enumerate().filter(|(_, m)| **m != 0).map(|(i, _)| i as u32).collect();
        let after = stats("plane", 0.0, &rep.cloud, &marked);
        assert!(after.0 < before.0 / 3.0, "RMS {} -> {}", before.0, after.0);
        assert!(rep.moved.len() > marked.len() / 2);
    }

    #[test]
    fn flatten_refuses_a_bent_patch_with_a_sentence_with_numbers() {
        let cloud = curve_patch(15.0, 0.3, 0.05, 3);
        let marks = marks_of(&cloud, |_| true);
        let normals = normals_of(&cloud);
        let err = flatten(&input(&cloud, &marks, &normals), FlatSurface::Plane).unwrap_err();
        assert!(err.contains("not flat"), "{err}");
        assert!(err.chars().any(|c| c.is_ascii_digit()), "no numbers in: {err}");
    }

    #[test]
    fn flatten_auto_picks_the_cylinder_on_a_round_patch() {
        let cloud = cylinder_patch(20.0, 12.0, 0.3, 0.05, 11);
        let marks = marks_of(&cloud, |_| true);
        let normals = normals_of(&cloud);
        let ids = all_ids(&cloud);
        // A plane does not hold on the round patch: refused with numbers.
        let err = flatten(&input(&cloud, &marks, &normals), FlatSurface::Plane).unwrap_err();
        assert!(err.contains("not flat"), "{err}");
        // Auto picks the cylinder.
        let auto = flatten(&input(&cloud, &marks, &normals), FlatSurface::Auto).expect("auto fit runs");
        let (ra, _, _) = stats("cylinder", 20.0, &auto.cloud, &ids);
        assert!(ra < 0.05, "auto RMS {ra}");
    }

    #[test]
    fn flatten_leaves_points_far_off_the_surface() {
        // A plane patch with a second layer 3 mm up over one corner: the corner marks stay.
        let mut cloud = plane_patch(20.0, 0.3, 0.05, 5);
        for p in cloud.points.iter_mut() {
            let q = Vec3::from(p.position);
            if q.x > 15.0 && q.y > 15.0 {
                p.position[2] += 3.0;
            }
        }
        cloud.recompute_bbox();
        let marks = marks_of(&cloud, |_| true);
        let normals = normals_of(&cloud);
        let rep = flatten(&input(&cloud, &marks, &normals), FlatSurface::Plane).expect("the share stays above 80 %");
        assert!(rep.left > 100, "left {}", rep.left);
        for (i, p) in cloud.points.iter().enumerate() {
            let q = Vec3::from(p.position);
            if q.x > 15.0 && q.y > 15.0 {
                assert_eq!(p.position, rep.cloud.points[i].position, "far point {i} moved");
            }
        }
    }

    #[test]
    fn smooth_reduces_noise_without_moving_unmarked_points() {
        for (noise, limit) in [(0.05f32, 0.02f32), (0.15, 0.05)] {
            let cloud = plane_patch(20.0, 0.3, noise, 7);
            let marks = marks_of(&cloud, |p| p.x.abs() < 10.0 && p.y.abs() < 10.0);
            let normals = normals_of(&cloud);
            let rep = smooth(&input(&cloud, &marks, &normals), 3).expect("smooth runs");
            for (i, p) in cloud.points.iter().enumerate() {
                if marks[i] == 0 {
                    assert_eq!(p, &rep.cloud.points[i], "unmarked point {i} changed");
                }
            }
            let marked: Vec<u32> = marks.iter().enumerate().filter(|(_, m)| **m != 0).map(|(i, _)| i as u32).collect();
            let (rms, _, _) = stats("plane", 0.0, &rep.cloud, &marked);
            assert!(rms < limit, "noise {noise}: RMS {rms} not under {limit}");
        }
    }

    #[test]
    fn smooth_does_not_shrink_a_cylinder() {
        let cloud = cylinder_patch(20.0, 12.0, 0.3, 0.05, 11);
        let marks = marks_of(&cloud, |p| p.y.abs() < 8.0);
        let normals = normals_of(&cloud);
        let rep = smooth(&input(&cloud, &marks, &normals), 3).expect("smooth runs");
        let marked: Vec<u32> = marks.iter().enumerate().filter(|(_, m)| **m != 0).map(|(i, _)| i as u32).collect();
        let (rms, _, _) = stats("cylinder", 20.0, &rep.cloud, &marked);
        assert!(rms < 0.03, "RMS {rms}");
        // The signed radius error: a shrink or bulge would show as a nonzero mean.
        let signed: f32 = marked
            .iter()
            .map(|&i| {
                let p = Vec3::from(rep.cloud.points[i as usize].position);
                (p.x * p.x + (p.z + 20.0) * (p.z + 20.0)).sqrt() - 20.0
            })
            .sum::<f32>()
            / marked.len() as f32;
        assert!(signed.abs() < 0.01, "the radius shifted by {signed} mm (shrink or bulge)");
    }

    #[test]
    fn smooth_keeps_a_step_inside_the_area() {
        for (noise, min_step) in [(0.05f32, 0.47f32), (0.15, 0.35)] {
            let mut cloud = plane_patch(20.0, 0.3, noise, 9);
            for p in cloud.points.iter_mut() {
                if p.position[0] > 0.0 {
                    p.position[2] += 0.5;
                }
            }
            cloud.recompute_bbox();
            let marks = marks_of(&cloud, |p| p.x.abs() < 10.0 && p.y.abs() < 10.0);
            let normals = normals_of(&cloud);
            let rep = smooth(&input(&cloud, &marks, &normals), 3).expect("smooth runs");
            // The step: the mean height difference across x = 0, measured clear of the smoothing
            // radius around the edge (within ~r of the edge a neighbourhood spans both sides).
            let (mut lo, mut hi) = (Vec::new(), Vec::new());
            for (i, p) in rep.cloud.points.iter().enumerate() {
                if marks[i] == 0 {
                    continue;
                }
                let q = Vec3::from(p.position);
                if q.y.abs() < 5.0 && q.x.abs() > 2.0 && q.x.abs() < 5.0 {
                    if q.x < 0.0 {
                        lo.push(q.z);
                    } else {
                        hi.push(q.z);
                    }
                }
            }
            let mean = |v: &Vec<f32>| v.iter().sum::<f32>() / v.len() as f32;
            let step = mean(&hi) - mean(&lo);
            assert!(step >= min_step, "noise {noise}: step {step} under {min_step}");
        }
    }

    #[test]
    fn smooth_leaves_no_step_at_the_border_of_the_marked_area() {
        let cloud = plane_patch(20.0, 0.3, 0.15, 13);
        let marks = marks_of(&cloud, |p| p.x.abs() < 10.0 && p.y.abs() < 10.0);
        let normals = normals_of(&cloud);
        let rep = smooth(&input(&cloud, &marks, &normals), 3).expect("smooth runs");
        let (inside, edge) = inside_border(&cloud, &marks, 10.0, 2.0);
        let (ri, _, _) = stats("plane", 0.0, &rep.cloud, &inside);
        let (re, _, _) = stats("plane", 0.0, &rep.cloud, &edge);
        // The signed mean height at the border: a step at the edge of the marked area would
        // show as a nonzero mean (the truth plane is z = 0).
        let signed = edge.iter().map(|&i| rep.cloud.points[i as usize].position[2]).sum::<f32>() / edge.len() as f32;
        assert!(re < 0.06, "border RMS {re}");
        assert!(signed.abs() < 0.02, "border signed mean {signed} (a step at the edge)");
        assert!((re - ri).abs() < 0.03, "border RMS {re} vs inside {ri}");
    }

    /// A plane patch with a round gap of `gap` mm diameter at the centre; the marks are the ring
    /// `band` mm wide around it.
    fn gap_scene(gap: f32, band: f32, noise: f32, seed: u64) -> (PointCloud, Vec<u8>, Vec<Vec3>) {
        let mut cloud = plane_patch(20.0, 0.3, noise, seed);
        let r = gap / 2.0;
        cloud.points.retain(|p| {
            let q = Vec3::from(p.position);
            (q.x * q.x + q.y * q.y).sqrt() > r
        });
        cloud.recompute_bbox();
        let marks = marks_of(&cloud, |p| {
            let d = (p.x * p.x + p.y * p.y).sqrt();
            d > r && d < r + band
        });
        let normals = normals_of(&cloud);
        (cloud, marks, normals)
    }

    #[test]
    fn fill_fills_a_gap_at_the_surroundings_spacing() {
        for gap in [6.0f32, 15.0] {
            let (cloud, marks, normals) = gap_scene(gap, 4.0, 0.05, 17);
            let n_before = cloud.points.len();
            let rep = fill(&input(&cloud, &marks, &normals), 20.0).expect("fill runs");
            assert_eq!(rep.cloud.points.len(), n_before + rep.added);
            assert!(rep.added > 100, "gap {gap}: only {} points", rep.added);
            // The original points are bit for bit the same, in their order.
            for (i, p) in cloud.points.iter().enumerate() {
                assert_eq!(p, &rep.cloud.points[i], "original point {i} changed");
            }
            // The filled points: on the truth, at the surroundings' spacing, marked as filled.
            let filled = &rep.cloud.points[n_before..];
            assert!(filled.iter().all(|p| p.confidence == 0.0), "a filled point without the flag");
            let ds: Vec<f32> = filled.iter().map(|p| truth("plane", 0.0, Vec3::from(p.position))).collect();
            let rms = (ds.iter().map(|d| d * d).sum::<f32>() / ds.len() as f32).sqrt();
            let worst = ds.iter().copied().fold(0.0f32, f32::max);
            assert!(rms <= 0.05, "gap {gap}: RMS {rms}");
            assert!(worst <= 0.1, "gap {gap}: worst {worst}");
            assert!(filled.iter().all(|p| (Vec3::from(p.normal) - Vec3::Z).length() < 0.2), "gap {gap}: a filled normal off the surface");
            // Spacing: the nearest filled neighbour sits near the pitch (0.3 mm), not denser.
            let pos: Vec<Vec3> = filled.iter().map(|p| Vec3::from(p.position)).collect();
            let grid = Grid::new(&pos, 0.6);
            let mut nn: Vec<f32> = Vec::new();
            for (i, p) in pos.iter().enumerate() {
                let mut best = f32::INFINITY;
                grid.for_each_within(&pos, *p, 1.0, |j| {
                    if j != i {
                        best = best.min(pos[j].distance(*p));
                    }
                });
                if best < f32::INFINITY {
                    nn.push(best);
                }
            }
            let med = median_of(&mut nn);
            assert!((0.15..0.45).contains(&med), "gap {gap}: nearest-neighbour median {med}");
            // Nothing outside the marks: every filled point lies within the marked ring's outer
            // edge plus one pitch.
            let r_out = gap / 2.0 + 4.0 + 0.3;
            assert!(
                filled.iter().all(|p| {
                    let q = Vec3::from(p.position);
                    (q.x * q.x + q.y * q.y).sqrt() <= r_out
                }),
                "gap {gap}: a filled point outside the marks"
            );
        }
    }

    #[test]
    fn fill_never_fills_outside_the_marks() {
        // The cloud is only the marked band round the gap: beyond the band there are no points,
        // so the marks' box has empty corners. Those corners are not the gap — a gap cell needs
        // marks on both sides — and nothing may fill there.
        for gap in [6.0f32, 15.0] {
            let (mut cloud, _, _) = gap_scene(gap, 4.0, 0.05, 17);
            let r = gap / 2.0;
            cloud.points.retain(|p| {
                let q = Vec3::from(p.position);
                (q.x * q.x + q.y * q.y).sqrt() < r + 4.0
            });
            cloud.recompute_bbox();
            let marks = marks_of(&cloud, |p| {
                let d = (p.x * p.x + p.y * p.y).sqrt();
                d > r && d < r + 4.0
            });
            let normals = normals_of(&cloud);
            let n_before = cloud.points.len();
            let rep = fill(&input(&cloud, &marks, &normals), 20.0).expect("fill runs");
            let filled = &rep.cloud.points[n_before..];
            assert!(rep.added > 50, "gap {gap}: only {} points", rep.added);
            // The gap itself is filled …
            assert!(
                filled.iter().any(|p| {
                    let q = Vec3::from(p.position);
                    (q.x * q.x + q.y * q.y).sqrt() < r
                }),
                "gap {gap}: the gap itself stayed empty"
            );
            // … and nothing outside the band (the box's empty corners stay empty).
            let r_out = r + 4.0 + 0.3;
            assert!(
                filled.iter().all(|p| {
                    let q = Vec3::from(p.position);
                    (q.x * q.x + q.y * q.y).sqrt() <= r_out
                }),
                "gap {gap}: a filled point outside the marks"
            );
        }
    }

    #[test]
    fn fill_refuses_marks_on_two_layers() {
        let (mut cloud, mut marks, mut normals) = gap_scene(6.0, 4.0, 0.05, 19);
        // A second layer 2 mm up over half the ring, with its own marks.
        let n = cloud.points.len();
        for i in 0..n {
            let q = Vec3::from(cloud.points[i].position);
            if q.x > 0.0 && marks[i] != 0 {
                let mut p = cloud.points[i];
                p.position[2] += 2.0;
                cloud.points.push(p);
                marks.push(1);
                normals.push(Vec3::Z);
            }
        }
        cloud.recompute_bbox();
        let err = fill(&input(&cloud, &marks, &normals), 20.0).unwrap_err();
        assert!(err.contains("two layers"), "{err}");
    }

    #[test]
    fn fill_refuses_marks_facing_backwards() {
        let (cloud, marks, mut normals) = gap_scene(6.0, 4.0, 0.05, 23);
        // A tenth of the marks face backwards (over the 5 % limit, the mean normal still holds).
        let marked: Vec<usize> = marks.iter().enumerate().filter(|(_, m)| **m != 0).map(|(i, _)| i).collect();
        for (k, &i) in marked.iter().enumerate() {
            if k % 10 == 0 {
                normals[i] = -normals[i];
            }
        }
        let err = fill(&input(&cloud, &marks, &normals), 20.0).unwrap_err();
        assert!(err.contains("Two faces"), "{err}");
    }

    #[test]
    fn fill_continues_a_cylinder_gap() {
        // A 6 mm gap on the r = 20 cylinder, marks in a 4 mm band around it.
        let mut cloud = cylinder_patch(20.0, 12.0, 0.3, 0.05, 29);
        cloud.points.retain(|p| {
            let q = Vec3::from(p.position);
            (q.x * q.x + q.y * q.y).sqrt() > 3.0
        });
        cloud.recompute_bbox();
        let marks = marks_of(&cloud, |p| {
            let d = (p.x * p.x + p.y * p.y).sqrt();
            d > 3.0 && d < 7.0
        });
        let normals = normals_of(&cloud);
        let n_before = cloud.points.len();
        let rep = fill(&input(&cloud, &marks, &normals), 20.0).expect("fill runs on the cylinder");
        let filled = &rep.cloud.points[n_before..];
        assert!(!filled.is_empty());
        let ds: Vec<f32> = filled.iter().map(|p| truth("cylinder", 20.0, Vec3::from(p.position))).collect();
        let rms = (ds.iter().map(|d| d * d).sum::<f32>() / ds.len() as f32).sqrt();
        let worst = ds.iter().copied().fold(0.0f32, f32::max);
        assert!(rms <= 0.1, "cylinder gap RMS {rms}");
        assert!(worst <= 0.2, "cylinder gap worst {worst}");
    }

    /// A plate with a round gap in its front face and a full back face `back_mm` behind it.
    /// The marks are the front ring `band` mm wide around the gap. `jitter` moves every point
    /// (front and back independently) off the grid, for unevenly sampled clouds.
    fn plate_with_back(gap: f32, back_mm: f32, band: f32, jitter: f32, seed: u64) -> (PointCloud, Vec<u8>, Vec<Vec3>) {
        let mut rng = Rng(seed);
        let pitch = 0.3f32;
        let n = (20.0 / pitch).floor() as i32;
        let r = gap / 2.0;
        let mut points = Vec::new();
        for iy in -n..=n {
            for ix in -n..=n {
                let (x, y) = (ix as f32 * pitch, iy as f32 * pitch);
                let (jx, jy) = ((rng.next() - 0.5) * 2.0 * jitter, (rng.next() - 0.5) * 2.0 * jitter);
                if (x * x + y * y).sqrt() > r {
                    points.push(Point3D::new([x + jx, y + jy, 0.0]).with_normal([0.0, 0.0, 1.0]));
                }
                let (jx, jy) = ((rng.next() - 0.5) * 2.0 * jitter, (rng.next() - 0.5) * 2.0 * jitter);
                points.push(Point3D::new([x + jx, y + jy, -back_mm]).with_normal([0.0, 0.0, -1.0]));
            }
        }
        let cloud = PointCloud::from_points(points);
        let marks = marks_of(&cloud, |p| {
            let d = (p.x * p.x + p.y * p.y).sqrt();
            p.z > -back_mm / 2.0 && d > r && d < r + band
        });
        let normals = normals_of(&cloud);
        (cloud, marks, normals)
    }

    /// Review finding 1: a surface behind the gap (the back face of a plate, a table under a
    /// part) must not count as filling the gap. The fill continues the marked front face.
    #[test]
    fn fill_ignores_the_surface_behind_the_gap() {
        for (gap, back, jitter, seed) in [(6.0f32, 3.0f32, 0.0f32, 31u64), (6.0, 1.5, 0.0, 32), (15.0, 3.0, 0.0, 33), (6.0, 3.0, 0.1, 34), (15.0, 1.5, 0.1, 35)] {
            let (cloud, marks, normals) = plate_with_back(gap, back, 4.0, jitter, seed);
            let n_before = cloud.points.len();
            let rep = fill(&input(&cloud, &marks, &normals), 20.0)
                .unwrap_or_else(|e| panic!("gap {gap} back {back} jitter {jitter}: refused: {e}"));
            let filled = &rep.cloud.points[n_before..];
            let r = gap / 2.0;
            assert!(rep.added > 100, "gap {gap} back {back} jitter {jitter}: only {} points", rep.added);
            // Every filled point continues the front face (z = 0), inside the gap, not the back.
            for p in filled {
                let q = Vec3::from(p.position);
                assert!(q.z.abs() < 0.2, "gap {gap} back {back}: a filled point off the front face at z {}", q.z);
                assert!((q.x * q.x + q.y * q.y).sqrt() < r + 0.6, "gap {gap}: a filled point outside the gap");
            }
            // Most of the gap is filled (an uneven back face used to block part of it).
            let want = (r * r * std::f32::consts::PI) / (0.3 * 0.3) * 0.5;
            assert!(rep.added as f32 > want, "gap {gap} back {back} jitter {jitter}: {} points, want over {want:.0}", rep.added);
        }
    }

    /// Review finding 2: on unevenly spaced points the fill stays inside the real gap and takes
    /// seconds, not minutes (false gap cells inside the intact surface used to join into huge
    /// components and add points all over the marked area).
    #[test]
    fn fill_on_uneven_points_stays_in_the_gap_and_is_fast() {
        let mut rng = Rng(41);
        let pitch = 0.3f32;
        let n = (20.0 / pitch).floor() as i32;
        let mut points = Vec::new();
        for iy in -n..=n {
            for ix in -n..=n {
                let (x, y) = (ix as f32 * pitch, iy as f32 * pitch);
                if (x * x + y * y).sqrt() < 5.0 {
                    continue; // the real gap: a 10 mm round hole
                }
                let (jx, jy) = ((rng.next() - 0.5) * 0.24, (rng.next() - 0.5) * 0.24);
                points.push(Point3D::new([x + jx, y + jy, 0.0]).with_normal([0.0, 0.0, 1.0]));
            }
        }
        let cloud = PointCloud::from_points(points);
        let marks = marks_of(&cloud, |p| {
            let d = (p.x * p.x + p.y * p.y).sqrt();
            d > 5.0 && d < 9.0
        });
        let normals = normals_of(&cloud);
        let n_before = cloud.points.len();
        let t0 = std::time::Instant::now();
        let rep = fill(&input(&cloud, &marks, &normals), 20.0).expect("fill runs on uneven points");
        let elapsed = t0.elapsed();
        let filled = &rep.cloud.points[n_before..];
        assert!(rep.added > 200, "only {} points", rep.added);
        for p in filled {
            let q = Vec3::from(p.position);
            assert!((q.x * q.x + q.y * q.y).sqrt() < 5.6, "a filled point outside the real gap at {q:?}");
            assert!(q.z.abs() < 0.15, "a filled point off the surface at z {}", q.z);
        }
        assert!(elapsed.as_secs_f32() < 10.0, "the fill took {elapsed:?}");
    }

    /// Two half planes at different heights with a gap between them: the marks lie on two
    /// levels, and the fill must refuse instead of bridging them with a ramp.
    fn step_scene(gap: f32, step: f32, seed: u64) -> (PointCloud, Vec<u8>, Vec<Vec3>) {
        let mut cloud = plane_patch(20.0, 0.3, 0.05, seed);
        let half = gap / 2.0;
        cloud.points.retain(|p| {
            let q = Vec3::from(p.position);
            q.x.abs() > half && q.y.abs() < 10.0
        });
        for p in cloud.points.iter_mut() {
            if p.position[0] > 0.0 {
                p.position[2] += step;
            }
        }
        cloud.recompute_bbox();
        let marks = marks_of(&cloud, |p| p.x.abs() < half + 4.0 && p.y.abs() < 10.0);
        let normals = normals_of(&cloud);
        (cloud, marks, normals)
    }

    /// A round step: a raised boss (radius `rb`, at `step`) inside a plate whose inner edge is
    /// `w` mm outside the boss; the annulus between is the gap. Marks on the boss edge band and
    /// the plate edge band.
    fn annulus_step_scene(w: f32, step: f32, seed: u64) -> (PointCloud, Vec<u8>, Vec<Vec3>) {
        let rb = 5.0;
        let rp = rb + w;
        let mut rng = Rng(seed);
        let pitch = 0.3f32;
        let n = (20.0 / pitch).floor() as i32;
        let mut points = Vec::new();
        for iy in -n..=n {
            for ix in -n..=n {
                let (x, y) = (ix as f32 * pitch, iy as f32 * pitch);
                let r = (x * x + y * y).sqrt();
                if r <= rb {
                    points.push(Point3D::new([x, y, step + 0.03 * rng.gauss()]).with_normal([0.0, 0.0, 1.0]));
                } else if r >= rp {
                    points.push(Point3D::new([x, y, 0.03 * rng.gauss()]).with_normal([0.0, 0.0, 1.0]));
                }
            }
        }
        let cloud = PointCloud::from_points(points);
        let marks = marks_of(&cloud, |p| {
            let r = (p.x * p.x + p.y * p.y).sqrt();
            (r > rb - 2.0 && r <= rb) || (r >= rp && r < rp + 4.0)
        });
        let normals = normals_of(&cloud);
        (cloud, marks, normals)
    }

    /// Review finding 3: marks on two levels across the gap are two layers, not one surface to
    /// continue — in a slot (marks on each side) and in a round gap (a boss inside a plate).
    /// (Below about 0.3 mm — the scan noise — a step is indistinguishable from curvature and
    /// may still be bridged; that limit is documented in the report.)
    #[test]
    fn fill_refuses_a_step_across_the_gap() {
        for (gap, step, widest, seed) in [(6.0f32, 0.5f32, 20.0f32, 51u64), (6.0, 2.0, 20.0, 52), (6.0, 5.0, 20.0, 53), (10.0, 2.0, 30.0, 54), (10.0, 5.0, 30.0, 55)] {
            let (cloud, marks, normals) = step_scene(gap, step, seed);
            match fill(&input(&cloud, &marks, &normals), widest) {
                Err(e) => assert!(e.chars().any(|c| c.is_ascii_digit()), "slot gap {gap} step {step}: no numbers in: {e}"),
                Ok(rep) => panic!("slot gap {gap} step {step}: bridged with {} points, no refusal", rep.added),
            }
        }
        for (w, step, widest, seed) in [(6.0f32, 2.0f32, 20.0f32, 56u64), (6.0, 5.0, 20.0, 57), (10.0, 5.0, 30.0, 58)] {
            let (cloud, marks, normals) = annulus_step_scene(w, step, seed);
            match fill(&input(&cloud, &marks, &normals), widest) {
                Err(e) => assert!(e.chars().any(|c| c.is_ascii_digit()), "annulus w {w} step {step}: no numbers in: {e}"),
                Ok(rep) => panic!("annulus w {w} step {step}: bridged with {} points, no refusal", rep.added),
            }
        }
    }

    /// Review finding 5: the empty quadrant beside an inner corner is not a gap — nothing may
    /// fill there although the marks round the corner have empty cells on both sides.
    #[test]
    fn fill_leaves_the_air_beside_an_inner_corner_empty() {
        let mut cloud = plane_patch(20.0, 0.3, 0.05, 61);
        // An L-shaped plate: the quadrant x > 0, y > 0 is cut out (an inner corner at the origin).
        cloud.points.retain(|p| {
            let q = Vec3::from(p.position);
            !(q.x > 0.0 && q.y > 0.0)
        });
        cloud.recompute_bbox();
        // The surface round the corner is marked up to 14 mm along both edges; nothing is missing.
        let marks = marks_of(&cloud, |p| (p.x * p.x + p.y * p.y).sqrt() < 14.0);
        let normals = normals_of(&cloud);
        match fill(&input(&cloud, &marks, &normals), 20.0) {
            Err(_) => {} // "No gap inside the marks" is the right answer here.
            Ok(rep) => {
                let n_before = cloud.points.len();
                for p in &rep.cloud.points[n_before..] {
                    let q = Vec3::from(p.position);
                    assert!(!(q.x > 0.3 && q.y > 0.3), "a point filled in the empty quadrant at {q:?}");
                }
            }
        }
    }

    /// A gentle saddle, exactly a quadric, so the fill can continue it.
    fn saddle_scene(gap: f32, seed: u64) -> (PointCloud, Vec<u8>) {
        let mut cloud = patch(20.0, 0.3, 0.03, seed, |x, y| {
            (
                Vec3::new(x, y, 0.004 * (x * x - y * y)),
                Vec3::new(-0.008 * x, 0.008 * y, 1.0).normalize(),
            )
        });
        let r = gap / 2.0;
        cloud.points.retain(|p| {
            let q = Vec3::from(p.position);
            (q.x * q.x + q.y * q.y).sqrt() > r
        });
        cloud.recompute_bbox();
        let marks = marks_of(&cloud, |p| {
            let d = (p.x * p.x + p.y * p.y).sqrt();
            d > r && d < r + 4.0
        });
        (cloud, marks)
    }

    /// Review finding 4: on a cloud without real normals the estimated ones can carry mixed
    /// signs (sign propagation breaks on wavy or saddle-shaped sheets). The fill must not read
    /// that as two faces; the frame comes from the points, and the height checks still refuse a
    /// genuinely two-faced marking.
    #[test]
    fn fill_works_with_estimated_normals_of_mixed_sign() {
        let (cloud, marks) = saddle_scene(8.0, 71);
        // Estimated normals with the sign lost on one half of the sheet.
        let normals: Vec<Vec3> = cloud
            .points
            .iter()
            .map(|p| {
                let n = Vec3::from(p.normal);
                if p.position[0] > 0.0 { -n } else { n }
            })
            .collect();
        let input = RepairInput { cloud: &cloud, marks: &marks, normals: &normals, real_normals: false };
        let n_before = cloud.points.len();
        let rep = fill(&input, 20.0).unwrap_or_else(|e| panic!("refused with mixed-sign estimated normals: {e}"));
        let filled = &rep.cloud.points[n_before..];
        assert!(rep.added > 100, "only {} points", rep.added);
        for p in filled {
            let q = Vec3::from(p.position);
            let truth = 0.004 * (q.x * q.x - q.y * q.y);
            assert!((q.z - truth).abs() < 0.1, "a filled point off the saddle at {q:?}");
        }
    }

    /// The guard for the finding-4 fix: without real normals a genuinely two-faced marking
    /// (front and back of the plate marked together) is still refused, by height, not by sign.
    #[test]
    fn fill_still_refuses_two_faces_without_real_normals() {
        // A plate whose front and back faces both have the gap; the user marked both rings.
        let (front, marks_front, _) = gap_scene(6.0, 4.0, 0.05, 81);
        let mut points = front.points.clone();
        let mut marks = marks_front.clone();
        for (p, m) in front.points.iter().zip(marks_front.iter()) {
            let mut q = *p;
            q.position[2] -= 3.0;
            q.normal = [0.0, 0.0, -1.0];
            points.push(q);
            marks.push(*m);
        }
        let cloud = PointCloud::from_points(points);
        // Estimated normals, all pointing the same way (the sign says nothing here).
        let normals: Vec<Vec3> = cloud.points.iter().map(|_| Vec3::Z).collect();
        let input = RepairInput { cloud: &cloud, marks: &marks, normals: &normals, real_normals: false };
        let err = fill(&input, 20.0).unwrap_err();
        assert!(err.contains("two layers") || err.contains("two levels"), "{err}");
    }

    /// The brief's measurement table: distance to the truth before and after, inside and at the
    /// border of the marked area. Run with `--ignored --nocapture`.
    #[test]
    #[ignore]
    fn repair_table() {
        println!("| case | before RMS | after RMS | before worst | after worst | inside after RMS | border after RMS |");
        println!("| --- | --- | --- | --- | --- | --- | --- |");
        let row = |name: &str, kind: &str, r: f32, cloud: &PointCloud, rep: &Repair, marks: &[u8], inner: f32| {
            let marked: Vec<u32> = marks.iter().enumerate().filter(|(_, m)| **m != 0).map(|(i, _)| i as u32).collect();
            let (b_rms, _, b_worst) = stats(kind, r, cloud, &marked);
            let (a_rms, _, a_worst) = stats(kind, r, &rep.cloud, &marked);
            let (inside, edge) = inside_border(cloud, marks, inner, 2.0);
            let (i_rms, _, _) = stats(kind, r, &rep.cloud, &inside);
            let (e_rms, _, _) = stats(kind, r, &rep.cloud, &edge);
            println!("| {name} | {b_rms:.3} | {a_rms:.3} | {b_worst:.3} | {a_worst:.3} | {i_rms:.3} | {e_rms:.3} |");
        };
        for noise in [0.05f32, 0.15] {
            // Flatten and Smooth on the plane, the cylinder and the double curve.
            let plane = plane_patch(20.0, 0.3, noise, 7);
            let marks = marks_of(&plane, |p| p.x.abs() < 10.0 && p.y.abs() < 10.0);
            let normals = normals_of(&plane);
            let rep = flatten(&input(&plane, &marks, &normals), FlatSurface::Auto).unwrap();
            row(&format!("flatten plane noise {noise}"), "plane", 0.0, &plane, &rep, &marks, 10.0);
            let rep = smooth(&input(&plane, &marks, &normals), 3).unwrap();
            row(&format!("smooth plane noise {noise}"), "plane", 0.0, &plane, &rep, &marks, 10.0);

            let cyl = cylinder_patch(20.0, 12.0, 0.3, noise, 11);
            let marks = marks_of(&cyl, |p| p.y.abs() < 8.0);
            let normals = normals_of(&cyl);
            let rep = flatten(&input(&cyl, &marks, &normals), FlatSurface::Auto).unwrap();
            row(&format!("flatten cylinder noise {noise}"), "cylinder", 20.0, &cyl, &rep, &marks, 8.0);
            let rep = smooth(&input(&cyl, &marks, &normals), 3).unwrap();
            row(&format!("smooth cylinder noise {noise}"), "cylinder", 20.0, &cyl, &rep, &marks, 8.0);

            let curve = curve_patch(15.0, 0.3, noise, 3);
            let marks = marks_of(&curve, |p| p.x.abs() < 8.0 && p.y.abs() < 8.0);
            let normals = normals_of(&curve);
            let rep = smooth(&input(&curve, &marks, &normals), 3).unwrap();
            row(&format!("smooth double curve noise {noise}"), "curve", 0.0, &curve, &rep, &marks, 8.0);

            // The step inside the area.
            let mut step = plane_patch(20.0, 0.3, noise, 9);
            for p in step.points.iter_mut() {
                if p.position[0] > 0.0 {
                    p.position[2] += 0.5;
                }
            }
            step.recompute_bbox();
            let marks = marks_of(&step, |p| p.x.abs() < 10.0 && p.y.abs() < 10.0);
            let normals = normals_of(&step);
            let rep = smooth(&input(&step, &marks, &normals), 3).unwrap();
            row(&format!("smooth 0.5 mm step noise {noise}"), "step", 0.0, &step, &rep, &marks, 10.0);

            // Fill the 6 and 15 mm gaps.
            for gap in [6.0f32, 15.0] {
                let (cloud, marks, normals) = gap_scene(gap, 4.0, noise, 17);
                let n_before = cloud.points.len();
                let rep = fill(&input(&cloud, &marks, &normals), 20.0).unwrap();
                let filled: Vec<u32> = (n_before as u32..rep.cloud.points.len() as u32).collect();
                let (rms, mean, worst) = stats("plane", 0.0, &rep.cloud, &filled);
                println!("| fill gap {gap} mm noise {noise} ({} points) | - | {rms:.3} | - | {worst:.3} | mean {mean:.3} | - |", rep.added);
            }
        }
    }

    /// Second review, finding 2: a smooth curved surface with unequal mark bands on the two
    /// sides of a slot is one surface to continue — the mean-normal frame tilts towards the
    /// wider band, and raw height differences across the gap read as a step that is not there.
    /// Each side's own fit carries its trend, so both sides meet at the gap.
    #[test]
    fn fill_continues_a_curved_slot_with_uneven_mark_bands() {
        // A cylinder R = 20 with a 6 mm slot along Y at the crown; marks 3 mm wide on one side
        // and 7 mm on the other (two pieces, unequal bands — the old raw-height check refused).
        for (r, w_lo, w_hi, seed) in [(20.0f32, 3.0f32, 7.0f32, 71u64), (15.0, 4.0, 8.0, 72), (30.0, 3.0, 6.0, 73)] {
            let mut cloud = cylinder_patch(r, 14.0, 0.3, 0.03, seed);
            cloud.points.retain(|p| {
                let q = Vec3::from(p.position);
                let a = r * q.x.atan2(q.z + r);
                a.abs() >= 3.0 && q.y.abs() <= 10.0
            });
            cloud.recompute_bbox();
            let marks = marks_of(&cloud, |p| {
                let a = r * p.x.atan2(p.z + r);
                let d = a.abs();
                let w = if a < 0.0 { w_lo } else { w_hi };
                d > 3.0 && d < 3.0 + w && p.y.abs() < 10.0
            });
            let normals = normals_of(&cloud);
            let n_before = cloud.points.len();
            let rep = fill(&input(&cloud, &marks, &normals), 20.0)
                .unwrap_or_else(|e| panic!("cylinder R {r} bands {w_lo}/{w_hi}: smooth slot refused: {e}"));
            assert!(rep.added > 50, "cylinder R {r}: only {} points filled", rep.added);
            let filled = &rep.cloud.points[n_before..];
            let ds: Vec<f32> = filled.iter().map(|p| truth("cylinder", r, Vec3::from(p.position))).collect();
            let rms = (ds.iter().map(|d| d * d).sum::<f32>() / ds.len() as f32).sqrt();
            assert!(rms <= 0.15, "cylinder R {r} bands {w_lo}/{w_hi}: fill RMS {rms} off the cylinder");
        }
    }

    /// Second review, finding 3: the empty quadrant beside an inner corner is not a gap at any
    /// rotation — the fixed 22.5° line directions must not put enough lines across the open
    /// quadrant to call it a gap (the axis-aligned case alone was pinned before).
    #[test]
    fn fill_leaves_the_air_beside_a_rotated_inner_corner_empty() {
        for rot_deg in [5.0f32, 15.0, 30.0, 35.0] {
            let rot = rot_deg.to_radians();
            let (cz, sz) = (rot.cos(), rot.sin());
            let mut cloud = plane_patch(20.0, 0.3, 0.03, 81);
            cloud.points.retain(|p| {
                let q = Vec3::from(p.position);
                let xr = cz * q.x + sz * q.y;
                let yr = -sz * q.x + cz * q.y;
                !(xr > 0.0 && yr > 0.0)
            });
            cloud.recompute_bbox();
            let marks = marks_of(&cloud, |p| (p.x * p.x + p.y * p.y).sqrt() < 14.0);
            let normals = normals_of(&cloud);
            match fill(&input(&cloud, &marks, &normals), 20.0) {
                Err(_) => {} // "No gap inside the marks" is the right answer here.
                Ok(rep) => {
                    let n_before = cloud.points.len();
                    for p in &rep.cloud.points[n_before..] {
                        let q = Vec3::from(p.position);
                        let xr = cz * q.x + sz * q.y;
                        let yr = -sz * q.x + cz * q.y;
                        assert!(!(xr > 0.3 && yr > 0.3), "rot {rot_deg}: a point filled in the empty quadrant at {q:?}");
                    }
                }
            }
        }
    }

    /// Second review, finding 4: one connected ring of marks across an asymmetric step (a thin
    /// band on the high side, a wide one on the low side) is two levels, not a ramp to bridge.
    /// The robust fit can absorb the minority level into a ramp while the rim marks are in it;
    /// without them it falls back to the majority level — the fill must not depend on that.
    #[test]
    fn fill_refuses_an_asymmetric_step_in_one_connected_ring() {
        for (step, w_hi, w_lo, seed) in [(2.0f32, 1.0f32, 8.0f32, 91u64), (2.0, 1.5, 10.0, 92), (3.0, 1.0, 8.0, 93)] {
            // Pitch 1 mm keeps the ring connected across the step (3D link 2.5 pitches).
            let mut rng = Rng(seed);
            let pitch = 1.0f32;
            let n = (20.0f32 / pitch).ceil() as i32;
            let mut pts = Vec::new();
            for iy in -n..=n {
                for ix in -n..=n {
                    let x = ix as f32 * pitch;
                    let y = iy as f32 * pitch;
                    if (x * x + y * y).sqrt() < 3.0 {
                        continue; // the round gap, straddling the step at x = 0
                    }
                    let z = (if x > 0.0 { step } else { 0.0 }) + 0.03 * rng.gauss();
                    pts.push(Point3D::new([x, y, z]).with_normal([0.0, 0.0, 1.0]));
                }
            }
            let cloud = PointCloud::from_points(pts);
            let marks = marks_of(&cloud, |p| {
                let d = (p.x * p.x + p.y * p.y).sqrt();
                let w = if p.x > 0.0 { w_hi } else { w_lo };
                d > 3.0 && d < 3.0 + w
            });
            let normals = normals_of(&cloud);
            match fill(&input(&cloud, &marks, &normals), 20.0) {
                Err(e) => assert!(
                    e.contains("two levels") || e.contains("two layers"),
                    "step {step} bands {w_hi}/{w_lo}: refused for another reason: {e}"
                ),
                Ok(rep) => panic!("step {step} bands {w_hi}/{w_lo}: bridged with {} points, no refusal", rep.added),
            }
        }
    }

    /// Second review, finding 1: on an intact curved surface the marks' own local shape decides
    /// what is surface — one global quadric read intact points bending off it as missing and
    /// filled spurious points on top of them. A ring of marks round an intact inner disc is no
    /// gap: nothing may be added, and the answer must come fast.
    #[test]
    fn fill_adds_nothing_on_an_intact_curved_surface() {
        for (r, cap_r, m0, m1, seed) in [(60.0f32, 40.0f32, 34.0f32, 39.0f32, 101u64), (80.0, 50.0, 44.0, 49.0, 102)] {
            // A sphere cap R centred at the origin, sampled on a jittered 0.3 mm grid; the ring
            // [m0, m1] is marked, the inner disc is intact surface, unmarked.
            let mut rng = Rng(seed);
            let pitch = 0.3f32;
            let n = (cap_r / pitch).ceil() as i32;
            let mut pts = Vec::new();
            for iy in -n..=n {
                for ix in -n..=n {
                    let x = ix as f32 * pitch + (rng.next() - 0.5) * 0.24;
                    let y = iy as f32 * pitch + (rng.next() - 0.5) * 0.24;
                    let d2 = x * x + y * y;
                    if d2 > cap_r * cap_r {
                        continue;
                    }
                    let z = r - (r * r - d2).max(0.0).sqrt();
                    let nl = (x * x + y * y + (r - z) * (r - z)).sqrt().max(1e-6);
                    let nrm = Vec3::new(x / nl, y / nl, (r - z) / nl);
                    pts.push(Point3D::new([x, y, z + 0.03 * rng.gauss()]).with_normal(nrm.to_array()));
                }
            }
            let cloud = PointCloud::from_points(pts);
            let marks = marks_of(&cloud, |p| {
                let d = (p.x * p.x + p.y * p.y).sqrt();
                d > m0 && d < m1
            });
            let normals = normals_of(&cloud);
            let t0 = std::time::Instant::now();
            match fill(&input(&cloud, &marks, &normals), 20.0) {
                Err(_) => {} // "No gap inside the marks" is the right answer here.
                Ok(rep) => {
                    assert_eq!(rep.added, 0, "sphere R {r}: {added} spurious points on an intact surface", added = rep.added);
                }
            }
            assert!(t0.elapsed().as_secs_f32() < 10.0, "sphere R {r}: fill took {:?}", t0.elapsed());
        }
    }

}

#[cfg(test)]
mod speed_tests {
    //! The brief's speed check at the library level: 200 k marked points of a 1 M and a 5 M
    //! point cloud (1 mm pitch, real normals). Run with `--ignored --nocapture`.
    use super::*;
    use crate::repair::{fill, flatten, smooth, FlatSurface, RepairInput};
    use scancraft_core::Point3D;

    fn plane(half: f32, hole_strip: bool) -> (scancraft_core::PointCloud, Vec<u8>, Vec<Vec3>) {
        let n = (2.0 * half).floor() as i32;
        let mut pts = Vec::new();
        let mut rnd = 12345u32;
        let mut noise = move || {
            rnd = rnd.wrapping_mul(1664525).wrapping_add(1013904223);
            (rnd >> 8) as f32 / 16777216.0 - 1.0
        };
        for iy in -n..=n {
            for ix in -n..=n {
                let (x, y) = (ix as f32, iy as f32);
                if hole_strip && x.abs() <= 5.0 {
                    continue; // a real gap: no points in the strip
                }
                let (nx, ny) = (0.05 * noise(), 0.05 * noise());
                let ln = (nx * nx + ny * ny + 1.0).sqrt();
                pts.push(Point3D::new([x, y, 0.05 * noise()]).with_normal([nx / ln, ny / ln, 1.0 / ln]));
            }
        }
        let cloud = scancraft_core::PointCloud::from_points(pts);
        let marks: Vec<u8> = cloud.points.iter().map(|p| {
            let (x, y) = (p.position[0], p.position[1]);
            (x.abs() < 226.0 && y.abs() < 226.0 && x.abs() > 5.0) as u8
        }).collect();
        let normals: Vec<Vec3> = cloud.points.iter().map(|p| Vec3::from(p.normal)).collect();
        (cloud, marks, normals)
    }

    #[test]
    #[ignore]
    fn repair_speed() {
        for (half, label) in [(250.0f32, "1 M"), (558.0, "5 M")] {
            let (cloud, marks, normals) = plane(half, true);
            let marked = marks.iter().filter(|&&m| m != 0).count();
            let input = RepairInput { cloud: &cloud, marks: &marks, normals: &normals, real_normals: true };
            eprintln!("{label}: {} points, {marked} marked", cloud.points.len());
            let t0 = std::time::Instant::now();
            let r = flatten(&input, FlatSurface::Auto);
            eprintln!("  flatten {:?} · {:?}", t0.elapsed(), r.as_ref().map(|r| r.moved.len()).map_err(|e| e.clone()));
            let t0 = std::time::Instant::now();
            let r = smooth(&input, 3);
            eprintln!("  smooth  {:?} · {:?}", t0.elapsed(), r.as_ref().map(|r| r.moved.len()).map_err(|e| e.clone()));
            let t0 = std::time::Instant::now();
            let r = fill(&input, 20.0);
            eprintln!("  fill    {:?} · {:?}", t0.elapsed(), r.as_ref().map(|r| r.added).map_err(|e| e.clone()));
        }
    }

}
