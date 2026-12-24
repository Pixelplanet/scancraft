//! How thick the wall between two scans of its two faces is, and how well the scans can say so.
//!
//! On a gently bent sheet the thickness and the place of a pass are nearly interchangeable: a wall one
//! millimetre thicker, with the pass moved one millimetre along the sheet's mean normal, pairs the two
//! faces almost as evenly. Only the parts that face another way tell the two apart, and there the
//! difference is a few hundredths of a millimetre, less than a scan bends. The best fit is then a
//! number like any other in a range of several millimetres, so the range has to be told with it.
//!
//! [`WallPair::measure`] reads the gap between the faces over patches of [`PATCH_MM`] (every patch of
//! either pass against a smooth piece of the other, so it does not matter which pass is moved), adds
//! the side walls of the rim and of openings that both passes saw (those lie on each other whatever
//! the thickness), and solves for the pose and the thickness together. From the same equations comes
//! the *reach*: how many millimetres the thickness moves for one millimetre of error in the shape of
//! the faces, when that error has the worst pattern. The errors themselves are what the patches
//! scatter by, and how uneven a real wall is ([`UNEVEN`], which no scan of the two faces can tell from
//! a wall of another thickness). [`ThicknessEvidence`] turns that into a value and a range.
//!
//! The numbers behind the constants: `docs/reports/2026-12-24-wall-thickness.md`.

use std::collections::HashMap;

use glam::{DQuat, DVec3, Vec3};
use rayon::prelude::*;
use scancraft_core::Transform;

use crate::cloud::{downsample_to, Index};
use crate::quality::{WALL_MAX_MM, WALL_MIN_MM};
use crate::{rigid, Oriented, PassCloud};

/// Grid the passes are sampled on, mm, and the most samples per pass.
const SAMPLE_MM: f32 = 1.0;
const MAX_SAMPLES: usize = 40_000;
/// Side of a patch, mm.
const PATCH_MM: f32 = 8.0;
/// The shape error of a scan is one and the same over a square (a face) or a length (a side wall) of
/// this size, mm: neighbouring patches do not average it out.
const FACE_ERROR_SIZE_MM: f64 = 30.0;
const SIDE_ERROR_SIZE_MM: f64 = 25.0;
/// Least error taken for a patch of a face and of a side wall, mm.
const FACE_FLOOR_MM: f64 = 0.04;
const SIDE_FLOOR_MM: f64 = 0.15;
/// Scatter counted at most, mm: beyond it the patches do not belong together (clutter, a rib) and are
/// left out by their weights.
const FACE_SCATTER_MAX_MM: f64 = 0.2;
const SIDE_SCATTER_MAX_MM: f64 = 0.5;
/// How uneven a real wall is, RMS, as a share of its thickness (a bend is a few percent thinner than
/// the flat sheet beside it).
const UNEVEN: f64 = 0.025;
/// One standard deviation of the thickness as a share of what the same errors do to it in the worst
/// pattern. Measured on 656 readings of synthetic sheets: the error is at most 0.56 of the worst case in
/// 95 of 100.
const WORST_CASE_SHARE: f64 = 0.28;
/// Share of the belief kept for "the wall is not even at all": then any thickness is as good as another.
const NOT_EVEN: f64 = 0.01;
/// How near its place the outlines hold a pass along a way its faces leave free, mm RMS. Measured on 160
/// synthetic sheets held at their true thickness: with it 154 lay closer than [`WallPair::sideways`] says,
/// and all 28 that lay more than 0.7 mm off were told to be that uncertain (as were 79 of the other 132).
const OUTLINES_HOLD_MM: f64 = 2.0;
/// Fewer patches than this say nothing.
const MIN_PATCHES: usize = 10;

/// What two scans say about the thickness of the wall between them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThicknessEvidence {
    /// The thickness that fits best, mm; can lie outside what a wall can be.
    pub fitted_mm: f32,
    /// How far shape errors of the faces carry the thickness: mm per mm RMS, in the worst pattern.
    pub reach: f32,
    /// What the gap scatters by from patch to patch, mm.
    pub scatter_mm: f32,
    /// Patches of the faces and of side walls seen by both passes.
    pub patches: (usize, usize),
    /// Standard deviation of the thickness that does not depend on the faces: from the side walls, and
    /// from the number of patches, mm.
    other_sigma: f64,
}

/// A thickness and the range it lies in with 95 % certainty, mm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThicknessRange {
    pub value_mm: f32,
    pub low_mm: f32,
    pub high_mm: f32,
}

impl ThicknessRange {
    /// Nothing is known but the limits.
    pub fn unknown(limits_mm: (f32, f32)) -> Self {
        ThicknessRange { value_mm: 0.5 * (limits_mm.0 + limits_mm.1), low_mm: limits_mm.0, high_mm: limits_mm.1 }
    }

    /// Narrow enough to call the thickness known: within 0.9 mm either way, or a fifth of it. (Of the
    /// synthetic sheets this accepts, 9 in 10 were right within 0.5 mm, none was off by more than 0.8 mm
    /// or a fifth.)
    pub fn decided(&self) -> bool {
        self.high_mm - self.low_mm <= (2.0 * KNOWN_WITHIN_MM).max(2.0 * KNOWN_WITHIN_SHARE * self.value_mm)
    }

    /// A wall of `mm` agrees with the range: inside it, or as little outside as a caliper reading and
    /// the range itself are off.
    pub fn allows(&self, mm: f32) -> bool {
        mm >= self.low_mm - SLACK_MM && mm <= self.high_mm + SLACK_MM
    }

    /// A wall of `mm` is a likely one, not only possible: at most half the way from the best estimate to
    /// the end of the range, about one standard deviation (so are 82 % of the true thicknesses of the
    /// synthetic sheets, 12 % of those typed 3 mm wrong and 5 % of those 4 mm wrong; the whole range holds
    /// a third of these).
    pub fn likely(&self, mm: f32) -> bool {
        let way = if mm > self.value_mm { self.high_mm - self.value_mm } else { self.value_mm - self.low_mm };
        (mm - self.value_mm).abs() <= (0.5 * way).max(0.5)
    }

    fn width(&self) -> f32 {
        (self.high_mm - self.low_mm).max(0.05)
    }

    /// Two readings of one wall as one. When the surer one's value is possible by the other too, the
    /// surer one's range holds (the errors of two readings are not independent, so it gets no
    /// narrower); when not, one of them is wrong and nothing says which: everything both allow. The
    /// value is the mean, the surer reading counting more, moved into the range where it lies outside:
    /// the range is what the scans allow, and a value never stretches it.
    pub fn joined(&self, other: &ThicknessRange) -> ThicknessRange {
        let (sure, wide) = if self.width() <= other.width() { (self, other) } else { (other, self) };
        // One that allows everything says nothing.
        if wide.width() > WALL_MAX_MM - WALL_MIN_MM - 0.05 {
            return *sure;
        }
        let (a, b) = (sure.width().powi(-2), wide.width().powi(-2));
        let value_mm = (sure.value_mm * a + wide.value_mm * b) / (a + b);
        let agree = (wide.low_mm..=wide.high_mm).contains(&sure.value_mm);
        let (low, high) = if agree { (sure.low_mm, sure.high_mm) } else { (sure.low_mm.min(wide.low_mm), sure.high_mm.max(wide.high_mm)) };
        ThicknessRange { value_mm: value_mm.clamp(low, high), low_mm: low, high_mm: high }
    }
}

/// See [`ThicknessRange::decided`].
const KNOWN_WITHIN_MM: f32 = 0.9;
const KNOWN_WITHIN_SHARE: f32 = 0.2;
/// See [`ThicknessRange::allows`].
const SLACK_MM: f32 = 0.3;

impl ThicknessEvidence {
    #[cfg(test)]
    pub(crate) fn from_parts(fitted_mm: f32, reach: f32, scatter_mm: f32) -> Self {
        ThicknessEvidence { fitted_mm, reach, scatter_mm, patches: (900, 0), other_sigma: 0.0 }
    }

    /// One standard deviation of the thickness if the wall is `t` mm thick.
    fn sigma(&self, t: f64) -> f64 {
        let shape = f64::from(self.scatter_mm).min(FACE_SCATTER_MAX_MM).hypot(UNEVEN * t);
        (WORST_CASE_SHARE * f64::from(self.reach) * shape).hypot(self.other_sigma)
    }

    /// The best estimate and its range within `limits_mm`, every thickness there being as likely as
    /// another beforehand.
    ///
    /// The value is the fitted one where that lies well inside the limits. Towards an end of them, and
    /// beyond, it goes over into the middle of what is possible: a fit of 0.6 mm that may be off by 3
    /// speaks for a thin wall, not for the thinnest there can be.
    pub fn within(&self, limits_mm: (f32, f32)) -> ThicknessRange {
        const STEP: f64 = 0.01;
        let (lo, hi) = (f64::from(limits_mm.0), f64::from(limits_mm.1));
        let fitted = f64::from(self.fitted_mm);
        let steps = (((hi - lo) / STEP).round() as usize).max(1);
        let at = |k: usize| lo + (hi - lo) * k as f64 / steps as f64;
        let bell = |x: f64, s: f64| (-0.5 * (x / s).powi(2)).exp() / (s * std::f64::consts::TAU.sqrt());
        let belief: Vec<f64> = (0..=steps).map(|k| (1.0 - NOT_EVEN) * bell(at(k) - fitted, self.sigma(at(k)).max(1e-3)) + NOT_EVEN / f64::from(WALL_MAX_MM - WALL_MIN_MM)).collect();
        let total: f64 = belief.iter().sum();
        let share = |q: f64| {
            let mut sum = 0.0;
            at(belief.iter().position(|b| { sum += b; sum >= q * total }).unwrap_or(steps))
        };
        let inside = fitted.clamp(lo, hi);
        // How much of the bell lies beyond the nearer end: 0 well inside, 1 at the end. Squared, the
        // fitted value holds until the end is near.
        let s = self.sigma(inside).max(1e-3);
        let beyond = (2.0 * below((lo - fitted) / s).max(below((fitted - hi) / s))).min(1.0).powi(2);
        let value = inside + beyond * (share(0.5) - inside);
        ThicknessRange { value_mm: value as f32, low_mm: share(0.025).min(value) as f32, high_mm: share(0.975).max(value) as f32 }
    }
}

/// Share of a normal distribution below `z` standard deviations.
fn below(z: f64) -> f64 {
    // Zelen and Severo, error below 1e-7.
    let t = 1.0 / (1.0 + 0.2316419 * z.abs());
    let tail = (-0.5 * z * z).exp() / std::f64::consts::TAU.sqrt() * t * (0.319381530 + t * (-0.356563782 + t * (1.781477937 + t * (-1.821255978 + t * 1.330274429))));
    if z < 0.0 { tail } else { 1.0 - tail }
}

/// A pass prepared for [`WallPair::measure`]: its faces, and the side walls beside its outlines.
struct Faces {
    face: Vec<Oriented>,
    face_index: Index,
    /// Samples of a side wall, with the direction of the face beside each.
    side: Vec<Oriented>,
    side_index: Index,
    side_face: Vec<Vec3>,
    /// How far apart the samples lie, mm.
    grid: f32,
    /// Samples a patch of the face needs to count.
    least: usize,
}

/// How far apart samples on a surface lie, mm, from how many there are around each (the middle one).
fn spacing(index: &Index, points: &[Oriented], radius: f32) -> f32 {
    let mut around: Vec<usize> = points.iter().step_by(points.len() / 500 + 1).map(|p| index.within(p.0, radius).len()).collect();
    around.sort_unstable();
    around.get(around.len() / 2).map_or(0.0, |&n| (std::f32::consts::PI * radius * radius / n.max(1) as f32).sqrt())
}

impl Faces {
    fn new(points: &[Oriented]) -> Faces {
        let (pts, mut grid) = downsample_to(points, SAMPLE_MM, MAX_SAMPLES);
        let index = Index::new(pts.iter().map(|p| p.0).collect());
        // A cloud coarser than the grid keeps its own spacing: everything around a sample is looked for
        // that much farther out, and a patch has fewer samples.
        let mut least = 12;
        let apart = spacing(&index, &pts, 6.0 * grid);
        if apart > 1.25 * grid {
            grid = apart;
            least = ((0.2 * (PATCH_MM / grid).powi(2)) as usize).clamp(4, 12);
        }
        // The direction of the face around each sample: the mean normal within 8 mm, and again of
        // those that agree with it.
        let around: Vec<Vec3> = pts
            .par_iter()
            .map(|&(p, n)| {
                let near = index.within(p, 8.0);
                let mean = near.iter().map(|&i| pts[i].1).sum::<Vec3>().normalize_or(n);
                near.iter().map(|&i| pts[i].1).filter(|m| m.dot(mean) > 0.85).sum::<Vec3>().normalize_or(mean)
            })
            .collect();
        // The outline: samples with nothing around them over a third of a turn.
        let outline: Vec<Vec3> = pts
            .par_iter()
            .zip(&around)
            .filter_map(|(&(p, _), &n)| {
                let near = index.within(p, 3.5 * grid);
                if near.len() < 6 {
                    return None;
                }
                let (u, v) = n.any_orthonormal_pair();
                let mut turns: Vec<f32> = near.iter().map(|&i| pts[i].0 - p).filter(|d| d.length() > 0.3 * grid).map(|d| d.dot(v).atan2(d.dot(u))).collect();
                turns.sort_by(f32::total_cmp);
                let first = *turns.first()?;
                let widest = turns.iter().zip(turns.iter().skip(1).chain([&(first + std::f32::consts::TAU)])).map(|(a, b)| b - a).fold(0.0, f32::max);
                (widest > std::f32::consts::TAU / 3.0).then_some(p)
            })
            .collect();
        let outline = Index::new(outline);
        // A side wall is turned from the face beside it, near an outline, and more than a stray sample.
        let turned: Vec<bool> = pts.par_iter().zip(&around).map(|(p, f)| p.1.dot(*f) < 0.92 && !outline.is_empty() && outline.nearest_within(p.0, 64.0).is_some()).collect();
        let face: Vec<Oriented> = pts.iter().zip(&turned).filter(|x| !x.1).map(|x| *x.0).collect();
        let kept: Vec<usize> = (0..pts.len()).filter(|&i| turned[i] && index.within(pts[i].0, 2.5).iter().filter(|&&j| turned[j] && pts[j].1.dot(pts[i].1) > 0.8).count() >= 3).collect();
        let side: Vec<Oriented> = kept.iter().map(|&i| pts[i]).collect();
        Faces {
            face_index: Index::new(face.iter().map(|p| p.0).collect()),
            face,
            side_index: Index::new(side.iter().map(|p| p.0).collect()),
            side,
            side_face: kept.iter().map(|&i| around[i]).collect(),
            grid,
            least,
        }
    }
}

/// One equation: the patch at `p` (target frame) changes its reading by `-n . d` when the source moves
/// by `d` there. A face reads the gap (it should be the thickness), a side wall the distance between
/// the two readings of one side wall (it should be 0).
#[derive(Clone, Copy)]
struct Patch {
    side: bool,
    p: DVec3,
    n: DVec3,
    reading: f64,
}

/// A sample's reading, with the patch it belongs to.
type Reading = ((i32, i32, i32, u8), Vec3, Vec3, f32);

/// The readings of one patch as one: the middle one.
fn patches(readings: Vec<Reading>, side: bool, least: usize) -> Vec<Patch> {
    let mut cells: HashMap<(i32, i32, i32, u8), Vec<(Vec3, Vec3, f32)>> = HashMap::new();
    for (key, p, n, r) in readings {
        cells.entry(key).or_default().push((p, n, r));
    }
    let mut cells: Vec<_> = cells.into_iter().filter(|c| c.1.len() >= least).collect();
    cells.sort_unstable_by_key(|c| c.0);
    cells
        .into_iter()
        .map(|(_, c)| {
            let mut r: Vec<f32> = c.iter().map(|x| x.2).collect();
            r.sort_unstable_by(f32::total_cmp);
            Patch { side, p: (c.iter().map(|x| x.0).sum::<Vec3>() / c.len() as f32).as_dvec3(), n: c.iter().map(|x| x.1).sum::<Vec3>().normalize_or_zero().as_dvec3(), reading: f64::from(r[r.len() / 2]) }
        })
        .collect()
}

/// The patches of `a` read against `b` with `a` at `pose` (b <- a), in b's frame; `reach` mm deep.
fn read(a: &Faces, b: &Faces, pose: &Transform, reach: f32) -> Vec<Patch> {
    let m = pose.to_mat4();
    let cell = |p: Vec3, sector: u8| -> (i32, i32, i32, u8) {
        let c = (p / PATCH_MM).floor();
        (c.x as i32, c.y as i32, c.z as i32, sector)
    };
    let side = 2.0 * b.grid;
    let faces: Vec<Reading> = a
        .face
        .par_iter()
        .filter_map(|&(p, n)| {
            let (q, nq) = (m.transform_point3(p), pose.rotation * n);
            let (_, i) = b.face_index.nearest_within(q, reach * reach)?;
            let (o, no) = b.face[i];
            // The other face opposite this sample, as a smooth piece of surface: a flat one would read
            // the gap of a bent wall wrong.
            let near: Vec<Oriented> = b.face_index.within(q - no * no.dot(q - o), side).into_iter().map(|i| b.face[i]).filter(|x| x.1.dot(nq) < -0.7).collect();
            if near.len() < 9 {
                return None;
            }
            let k = near.len() as f32;
            let (mean, normal) = (near.iter().map(|x| x.0).sum::<Vec3>() / k, near.iter().map(|x| x.1).sum::<Vec3>().normalize_or_zero());
            let beside = (q - mean) - normal * normal.dot(q - mean);
            // At the end of the other face its points lie to one side.
            if beside.length() > 0.6 * b.grid {
                return None;
            }
            let (origin, (u, v)) = (mean + beside, normal.any_orthonormal_pair());
            let (mut h, mut g) = ([[0.0f64; 6]; 6], [0.0f64; 6]);
            for (x, _) in &near {
                let d = *x - origin;
                let (s, t) = (f64::from(d.dot(u)), f64::from(d.dot(v)));
                let row = [1.0, s, t, s * s, s * t, t * t];
                for i in 0..6 {
                    g[i] += row[i] * f64::from(d.dot(normal));
                    for j in 0..6 {
                        h[i][j] += row[i] * row[j];
                    }
                }
            }
            for (i, row) in h.iter_mut().enumerate().skip(3) {
                row[i] += 0.05;
            }
            let f = solve(h, g)?;
            let normal = (normal - u * f[1] as f32 - v * f[2] as f32).normalize();
            let gap = f[0] as f32 - normal.dot(q - origin);
            (gap.abs() < reach).then_some((cell(p, 0), q, normal, gap))
        })
        .collect();
    let sides: Vec<Reading> = a
        .side
        .par_iter()
        .zip(&a.side_face)
        .filter_map(|(&(p, n), &f)| {
            let (q, nq, fq) = (m.transform_point3(p), pose.rotation * n, pose.rotation * f);
            // The same piece of side wall in the other pass: facing the same way, beside this one seen
            // along the face's normal, at any depth.
            let mut near: Vec<(f32, usize)> = b
                .side_index
                .within(q, reach)
                .into_iter()
                .filter(|&i| b.side[i].1.dot(nq) > 0.9)
                .filter_map(|i| {
                    let d = b.side[i].0 - q;
                    let deep = d.dot(fq);
                    let beside = (d - fq * deep).length();
                    (beside < 3.0).then_some((beside + 0.5 * deep.abs() + 4.0 * (1.0 - b.side[i].1.dot(nq)), i))
                })
                .collect();
            if near.len() < 3 {
                return None;
            }
            near.sort_unstable_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
            near.truncate(5);
            let mean = near.iter().map(|x| b.side[x.1].0).sum::<Vec3>() / near.len() as f32;
            let normal = near.iter().map(|x| b.side[x.1].1).sum::<Vec3>().normalize_or_zero();
            let sector = u8::from(n.x > 0.0) | u8::from(n.y > 0.0) << 1 | u8::from(n.z > 0.0) << 2;
            Some((cell(p, sector), q, normal, -normal.dot(q - mean)))
        })
        .collect();
    let mut out = patches(faces, false, a.least);
    out.extend(patches(sides, true, 3));
    out
}

/// Gauss elimination with row pivoting; `None` when the system has no single solution.
fn solve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for i in 0..N {
        let k = (i..N).max_by(|&x, &y| a[x][i].abs().total_cmp(&a[y][i].abs()))?;
        if a[k][i].abs() < 1e-14 {
            return None;
        }
        a.swap(i, k);
        b.swap(i, k);
        let (pivot, value) = (a[i], b[i]);
        for r in (0..N).filter(|&r| r != i) {
            let f = a[r][i] / pivot[i];
            for (x, y) in a[r].iter_mut().zip(&pivot) {
                *x -= f * y;
            }
            b[r] -= f * value;
        }
    }
    for i in 0..N {
        b[i] /= a[i][i];
    }
    Some(b)
}

/// The two passes of a wall, prepared once for several placements.
pub struct WallPair<'a> {
    pub(crate) source: &'a PassCloud,
    pub(crate) target: &'a PassCloud,
    faces: [Faces; 2],
}

impl<'a> WallPair<'a> {
    pub fn new(source: &'a PassCloud, target: &'a PassCloud) -> Self {
        let (s, t) = rayon::join(|| Faces::new(&source.points), || Faces::new(&target.points));
        WallPair { source, target, faces: [s, t] }
    }

    /// What the scans say about the thickness where the pass lies (target <- source), from a fit of the
    /// pose and the thickness (from `near_mm`) together. `None` when too little of the faces is paired.
    pub fn measure(&self, at: &Transform, near_mm: f32) -> Option<ThicknessEvidence> {
        self.fit(at, near_mm, false).map(|f| f.1)
    }

    /// The pose (target <- source, from `start`) that fits best with the wall held at `t` mm; `start`
    /// when too little of the faces is paired. Along the ways the sheet slides on itself it stays
    /// where it was.
    pub fn hold(&self, start: &Transform, t: f32) -> Transform {
        self.fit(start, t, true).map_or(*start, |f| f.0)
    }

    /// How far along the wall the pass may lie from where it belongs (RMS, mm; right in 95 of 100) when it is
    /// held at `at` (target <- source) with `t` mm between the faces, though the thickness is right. `None`
    /// when too little of the faces is paired.
    ///
    /// A shape error of the faces moves the pass along every way the sheet nearly slides on itself, farthest
    /// along the weakest. Where the faces hardly hold it, its outlines do ([`crate::thin_wall::settle_slide`]),
    /// and those only to about [`OUTLINES_HOLD_MM`].
    pub fn sideways(&self, at: &Transform, t: f32) -> Option<f32> {
        let rows = self.patches(at.rotation.as_dquat().normalize(), at.translation.as_dvec3(), reach_for(t))?;
        let (centre, radius) = middle(&rows);
        let off = |x: &Patch| x.reading - if x.side { 0.0 } else { f64::from(t) };
        let scale = [(false, FACE_FLOOR_MM), (true, SIDE_FLOOR_MM)].map(|(side, floor)| {
            let mut v: Vec<f64> = rows.iter().filter(|x| x.side == side).map(|x| off(x).abs()).collect();
            v.sort_unstable_by(f64::total_cmp);
            if v.len() < 4 { 10.0 * floor } else { (1.4826 * v[v.len() / 2]).max(floor) }
        });
        // How much a unit step (mm RMS) of each motion shows in the readings, as mean square.
        let (mut shows, mut count) = ([[0.0f64; 6]; 6], 0.0);
        for x in &rows {
            let s = scale[usize::from(x.side)];
            let u = off(x) / (4.0 * s);
            if u.abs() >= 1.0 {
                continue;
            }
            let w = (1.0 - u * u).powi(2);
            let r = (x.p - centre).cross(x.n) / radius;
            let a = [r.x, r.y, r.z, x.n.x, x.n.y, x.n.z];
            count += w;
            for i in 0..6 {
                for j in 0..6 {
                    shows[i][j] += w * a[i] * a[j] * (scale[0] / s).powi(2);
                }
            }
        }
        if count <= 0.0 {
            return None;
        }
        let (ways, _) = crate::eigen::jacobi(shows);
        let error = scale[0].min(FACE_SCATTER_MAX_MM);
        let square: f64 = ways.iter().map(|w| error * error * count / w.max(1e-9 * count)).sum();
        Some((2.0 * WORST_CASE_SHARE * square.sqrt()).min(OUTLINES_HOLD_MM) as f32)
    }

    /// The patches of both passes with the source turned by `rot` and moved by `trans`, all in the target
    /// frame.
    fn patches(&self, rot: DQuat, trans: DVec3, reach: f32) -> Option<Vec<Patch>> {
        let pose = rigid(rot.as_quat(), trans.as_vec3());
        let (mut rows, back) = rayon::join(|| read(&self.faces[0], &self.faces[1], &pose, reach), || read(&self.faces[1], &self.faces[0], &pose.inverse(), reach));
        // Read from the other side: into the target frame, where the normal is the source's own and
        // so points the other way.
        rows.extend(back.into_iter().map(|x| Patch { p: rot * x.p + trans, n: -(rot * x.n), ..x }));
        (rows.iter().filter(|x| !x.side).count() >= MIN_PATCHES).then_some(rows)
    }

    fn fit(&self, start: &Transform, near_mm: f32, held: bool) -> Option<(Transform, ThicknessEvidence)> {
        let (mut rot, mut trans, mut t) = (start.rotation.as_dquat().normalize(), start.translation.as_dvec3(), f64::from(near_mm));
        let mut last = None;
        // Held, the tie slows the way a sheet nearly slides on itself (a dome): more steps, smaller ones.
        let (rounds, still) = if held { (40, 0.004) } else { (12, 0.02) };
        for round in 0..rounds {
            // The start may lie at another thickness than the one it is to be fitted with.
            let reach = if round < 2 { WALL_MAX_MM + 3.0 } else { reach_for(t as f32) };
            let Some(rows) = self.patches(rot, trans, reach) else { return last };
            let Some(fit) = Fit::new(&rows, t, held) else { return last };
            // One step, at most 1.5 mm of thickness.
            let limit = (1.5 / (fit.x[6] - t).abs().max(1e-9)).min(1.0);
            let (w, v) = (DVec3::new(fit.x[0], fit.x[1], fit.x[2]) / fit.radius * limit, DVec3::new(fit.x[3], fit.x[4], fit.x[5]) * limit);
            let turn = if w.length() > 1e-12 { DQuat::from_scaled_axis(w) } else { DQuat::IDENTITY };
            rot = (turn * rot).normalize();
            trans = turn * (trans - fit.centre) + fit.centre + v;
            t += (fit.x[6] - t) * limit;
            last = Some((rigid(rot.as_quat(), trans.as_vec3()), ThicknessEvidence { fitted_mm: t as f32, ..fit.evidence }));
            if round > 2 && v.length() + w.length() * fit.radius < still {
                break;
            }
        }
        last
    }
}

/// How far through a wall of about `t` mm the other face is looked for, mm.
fn reach_for(t: f32) -> f32 {
    (t + 3.0).max(5.0)
}

/// The middle of the patches, and their RMS distance from it (turns a rotation into millimetres).
fn middle(patches: &[Patch]) -> (DVec3, f64) {
    let count = patches.len() as f64;
    let centre = patches.iter().map(|o| o.p).sum::<DVec3>() / count;
    (centre, (patches.iter().map(|o| (o.p - centre).length_squared()).sum::<f64>() / count).sqrt().max(1e-3))
}

/// Weight of a thickness that is held: far above that of all patches together.
const HELD: f64 = 1e12;

/// One robust least-squares fit of rotation, translation and thickness to the patches.
struct Fit {
    /// Rotation (times `radius`), translation, thickness.
    x: [f64; 7],
    centre: DVec3,
    radius: f64,
    evidence: ThicknessEvidence,
}

impl Fit {
    fn new(patches: &[Patch], t: f64, held: bool) -> Option<Fit> {
        let (centre, radius) = middle(patches);
        let rows: Vec<([f64; 7], f64, usize)> = patches
            .iter()
            .map(|o| {
                let w = (o.p - centre).cross(o.n) / radius;
                let thickness = if o.side { 0.0 } else { 1.0 };
                ([w.x, w.y, w.z, o.n.x, o.n.y, o.n.z, thickness], o.reading, usize::from(o.side))
            })
            .collect();
        // Patches that share one error; every place is read from both sides.
        let share = [2.0 * (FACE_ERROR_SIZE_MM / f64::from(PATCH_MM)).powi(2), 2.0 * SIDE_ERROR_SIZE_MM / f64::from(PATCH_MM)];
        let floor = [FACE_FLOOR_MM, SIDE_FLOOR_MM];
        let mut scale = [0.3, 0.8];
        let mut x = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, t];
        let mut weights = vec![0.0f64; rows.len()];
        let mut system = [[0.0f64; 7]; 7];
        for round in 0..15 {
            let left: Vec<f64> = rows.iter().map(|(a, b, _)| b - dot(a, &x)).collect();
            if round > 0 {
                for kind in 0..2 {
                    let mut v: Vec<f64> = left.iter().zip(&rows).filter(|r| r.1 .2 == kind).map(|r| r.0.abs()).collect();
                    if v.len() >= 4 {
                        v.sort_unstable_by(f64::total_cmp);
                        scale[kind] = (1.4826 * v[v.len() / 2]).max(floor[kind]);
                    }
                }
            }
            system = [[0.0; 7]; 7];
            let mut g = [0.0f64; 7];
            for ((weight, (a, b, kind)), r) in weights.iter_mut().zip(&rows).zip(&left) {
                let u = r / (4.0 * scale[*kind]);
                let robust = if round < 2 { 1.0 / u.abs().max(1.0) } else if u.abs() < 1.0 { (1.0 - u * u).powi(2) } else { 0.0 };
                *weight = robust / (scale[*kind].powi(2) * share[*kind]);
                for i in 0..7 {
                    g[i] += *weight * a[i] * b;
                    for j in 0..7 {
                        system[i][j] += *weight * a[i] * a[j];
                    }
                }
            }
            // Weak ties, for what the patches leave free: a step of 5 mm. With the thickness held the
            // faces hold the pose by themselves, but for the ways the sheet slides on itself: there
            // only noise pulls, and the tie is the stronger. A held thickness is a strong tie too.
            let (step, thickness) = if held { (0.002 * weights.iter().sum::<f64>(), HELD) } else { (0.04, 1e-6) };
            for (i, row) in system.iter_mut().enumerate() {
                row[i] += if i < 6 { step } else { thickness };
            }
            if held {
                g[6] += HELD * t;
            }
            x = solve(system, g)?;
        }
        // The last row of the inverse: how the thickness follows each reading.
        let follows = solve(system, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])?;
        let (mut square, mut used) = ([0.0f64; 2], [0usize; 2]);
        for ((a, _, kind), weight) in rows.iter().zip(&weights).filter(|r| *r.1 > 0.0) {
            square[*kind] += (weight * dot(a, &follows)).powi(2);
            used[*kind] += 1;
        }
        let reach = [0, 1].map(|k| (square[k] * used[k] as f64).sqrt());
        let evidence = ThicknessEvidence {
            fitted_mm: x[6] as f32,
            reach: reach[0] as f32,
            scatter_mm: scale[0] as f32,
            patches: (used[0], used[1]),
            other_sigma: (WORST_CASE_SHARE * reach[1] * scale[1].min(SIDE_SCATTER_MAX_MM)).hypot(follows[6].max(0.0).sqrt()),
        };
        Some(Fit { x, centre, radius, evidence })
    }
}

fn dot(a: &[f64; 7], b: &[f64; 7]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::{thin_sheet_passes, SheetKind};

    const ALL: (f32, f32) = (WALL_MIN_MM, WALL_MAX_MM);

    /// The range follows the reach: a shape that tells the thickness gives a narrow one, a gentle bend
    /// a wide one, and the value stays the fitted one while that is well inside.
    #[test]
    fn the_range_follows_how_well_the_shape_tells_the_thickness() {
        let sharp = ThicknessEvidence::from_parts(3.0, 8.0, 0.04).within(ALL);
        assert!(sharp.decided() && (sharp.value_mm - 3.0).abs() < 0.05, "{sharp:?}");
        assert!(sharp.low_mm > 2.4 && sharp.high_mm < 3.7, "{sharp:?}");
        let gentle = ThicknessEvidence::from_parts(3.0, 55.0, 0.04).within(ALL);
        assert!(!gentle.decided() && gentle.low_mm < 2.0 && gentle.high_mm > 5.0, "{gentle:?}");
        assert!((gentle.value_mm - 3.0).abs() < 0.3, "{gentle:?}");
    }

    /// A best fit thinner than a wall can be speaks for a thin wall, not for the thinnest there is; one
    /// that no wall explains says nothing.
    #[test]
    fn a_fit_beyond_the_limits_is_not_taken_at_its_word() {
        let thin = ThicknessEvidence::from_parts(0.5, 52.0, 0.05).within(ALL);
        assert!(thin.value_mm > 1.2 && thin.value_mm < 2.5 && thin.high_mm > 4.0, "{thin:?}");
        let absurd = ThicknessEvidence::from_parts(-4.0, 6.0, 0.04).within(ALL);
        assert!(!absurd.decided() && (absurd.value_mm - 4.4).abs() < 0.5, "{absurd:?}");
    }

    #[test]
    fn two_readings_of_one_wall_agree_or_widen_the_range() {
        let r = |value_mm, low_mm, high_mm| ThicknessRange { value_mm, low_mm, high_mm };
        // The surer one is possible by the wide one: it decides.
        let sure = r(3.0, 2.6, 3.4).joined(&r(1.5, 0.8, 6.9));
        assert!((sure.value_mm - 3.0).abs() < 0.05 && sure.low_mm == 2.6 && sure.high_mm == 3.4, "{sure:?}");
        assert!(sure.decided());
        // Two sure ones that exclude each other: both are possible, and it is no longer known.
        let odds = r(2.0, 1.6, 2.4).joined(&r(4.0, 3.5, 4.5));
        assert_eq!((odds.low_mm, odds.high_mm), (1.6, 4.5));
        assert!(!odds.decided(), "{odds:?}");
        assert!(odds.value_mm > 2.0 && odds.value_mm < 4.0);
        // One that says nothing changes nothing, whichever way round.
        let wide = r(1.7, 0.83, 6.57);
        assert_eq!(wide.joined(&ThicknessRange::unknown(ALL)), wide);
        assert_eq!(ThicknessRange::unknown(ALL).joined(&wide), wide);
    }

    /// A cloud thinned to a third or a seventh of its points says the same.
    #[test]
    fn a_coarse_cloud_is_read_as_well() {
        let (top, bottom, pose) = thin_sheet_passes(SheetKind::Dome, 3.7, 0.06, 4.0, 12);
        let thinned = |c: &PassCloud, step: usize| PassCloud { points: c.points.iter().copied().step_by(step).collect(), ..Default::default() };
        let read = |step: usize| {
            let (b, t) = (thinned(&bottom, step), thinned(&top, step));
            WallPair::new(&b, &t).measure(&pose.inverse(), 3.0).unwrap_or_else(|| panic!("nothing read with one point of {step}")).within(ALL)
        };
        let all = read(1);
        for step in [3, 7] {
            let r = read(step);
            assert!((r.value_mm - all.value_mm).abs() < 0.1 && (r.low_mm - all.low_mm).abs() < 0.2 && (r.high_mm - all.high_mm).abs() < 0.2, "one of {step}: {r:?}, all: {all:?}");
        }
        assert!(all.likely(3.7) && all.likely(3.0) && !all.likely(6.4), "{all:?}");
    }

    /// The search can hand over a pose found at 6.5 mm for a wall held at 1.7 mm: it is fitted as well
    /// from there as from close by.
    #[test]
    fn a_wall_is_held_from_a_start_at_another_thickness() {
        let (top, bottom, pose) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 12);
        let pair = WallPair::new(&bottom, &top);
        let gap = |at: &Transform| crate::evaluate(&bottom, &top, at, crate::quality::QualityConfig::for_sample(1.0)).wall().map(|w| w.thickness_mm());
        for (from, to) in [(6.5, 1.7), (7.5, 2.5), (1.0, 6.5)] {
            let start = pair.hold(&pose.inverse(), from);
            assert!((gap(&start).expect("a wall") - from).abs() < 0.1, "start at {from}: {:?}", gap(&start));
            let at = gap(&pair.hold(&start, to)).expect("a wall");
            assert!((at - to).abs() < 0.05, "{from} -> {to}: {at}");
            assert!(pair.measure(&start, to).is_some(), "{from} read from {to}");
        }
    }

    /// Whichever pass is moved, the thickness and its range are the same; and a held thickness is met.
    #[test]
    fn both_directions_read_the_same_thickness() {
        let (top, bottom, pose) = thin_sheet_passes(SheetKind::Dome, 3.7, 0.06, 4.0, 12);
        let there = WallPair::new(&bottom, &top);
        let a = there.measure(&pose.inverse(), 3.0).expect("paired");
        let b = WallPair::new(&top, &bottom).measure(&pose, 5.0).expect("paired");
        eprintln!("{a:?}\n{b:?}");
        assert!((a.fitted_mm - b.fitted_mm).abs() < 0.05 && (a.reach - b.reach).abs() < 2.0, "{a:?} / {b:?}");
        assert!((a.fitted_mm - 3.7).abs() < 0.2, "{a:?}");
        for t in [2.5, 5.0] {
            let q = crate::evaluate(&bottom, &top, &there.hold(&pose.inverse(), t), crate::quality::QualityConfig::for_sample(1.0));
            assert!((q.wall().expect("a wall").thickness_mm() - t).abs() < 0.05, "{t}: {:?}", q.wall());
        }
    }
}
