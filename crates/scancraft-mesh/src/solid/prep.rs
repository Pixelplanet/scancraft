//! Point preparation for the solid solve: isolated outliers, wall thickness map, ghost layers,
//! offset completion of a missing side, and per-point area weights.
//!
//! Everything here works from the oriented points alone (no side labels): "the other side" of a
//! point is the nearest sheet behind it whose normals face the opposite way.

use super::grid::{cell_key, FxMap, PointGrid};
use super::{PointKind, WorkPoint};
use glam::{IVec3, Vec3};
use rayon::prelude::*;

/// For measuring tools: which cleaning step of [`super::build_solid`],
/// [`crate::prepare_points`] and Reconstruct's field drops which points, and what a mesh looks
/// like without one of them. Off (no cost, no effect) unless [`trace::run`] is used; only what
/// runs on the calling thread is seen.
#[doc(hidden)]
pub mod trace {
    use glam::Vec3;
    use std::cell::RefCell;

    /// A step's name and the measured points (position, normal) left after it.
    pub type Step = (String, Vec<(Vec3, Vec3)>);

    #[derive(Default)]
    struct Run {
        skip: Vec<String>,
        steps: Vec<Step>,
    }

    thread_local! {
        static RUN: RefCell<Option<Run>> = const { RefCell::new(None) };
    }

    /// Runs `f` without the steps named in `skip`; returns also what every step left.
    pub fn run<R>(skip: &[&str], f: impl FnOnce() -> R) -> (R, Vec<Step>) {
        RUN.with(|r| *r.borrow_mut() = Some(Run { skip: skip.iter().map(|s| s.to_string()).collect(), steps: Vec::new() }));
        let out = f();
        (out, RUN.with(|r| r.borrow_mut().take()).map(|r| r.steps).unwrap_or_default())
    }

    /// Whether the running tool switched `step` off.
    pub(crate) fn skipped(step: &str) -> bool {
        RUN.with(|r| r.borrow().as_ref().is_some_and(|r| r.skip.iter().any(|s| s == step)))
    }

    /// Records what `step` left.
    pub(crate) fn step<I: Iterator<Item = (Vec3, Vec3)>>(step: &str, points: impl FnOnce() -> I) {
        RUN.with(|r| {
            if let Some(r) = r.borrow_mut().as_mut() {
                r.steps.push((step.to_string(), points().collect()));
            }
        });
    }

    pub(crate) fn measured(pts: &[super::WorkPoint]) -> impl Iterator<Item = (Vec3, Vec3)> + '_ {
        pts.iter().filter(|p| p.kind == super::PointKind::Measured).map(|p| (p.p, p.n))
    }
}

/// How rough one cloud is: the median, over up to [`NOISE_SAMPLES`] of the points, of the standard
/// deviation of the points facing the same way within [`NOISE_RADIUS_MM`] (across their mean
/// normal) about the plane fitted to them. Curvature hardly counts at that radius (0.01 mm at
/// R 15), and the median leaves edges, relief and strays out. 0 where the cloud is too sparse to
/// tell (fewer than [`NOISE_MIN_POINTS`] points per patch), so a length that follows the noise then
/// keeps its fixed value. Where a second layer lies behind the sheet, the sheet alone is measured.
///
/// Relief over most of a part (studs, a knurl) and two passes laid down beside each other scatter
/// about a plane too without being noise. Two other measures tell: how far neighbours lie off each
/// other along their own normals ([`neighbour_scatter`]: a flank's normal explains its height, and
/// half the neighbours are of the same pass), and the scatter about a curved surface instead of a
/// plane ([`curved_scatter`]: relief whose normals are smeared by the scan). On a plain scan both
/// agree with the plane's; where one reads clearly less ([`NOISE_AGREES`]), it is taken.
///
/// One number for the whole cloud (or scan), never a local one: a rough spot in a clean cloud must
/// not relax the tests that are there to find it.
pub(crate) fn sheet_noise(pos: &[Vec3], normals: &[Vec3]) -> f32 {
    sheet_noise_range(pos, normals).1
}

/// [`sheet_noise`], and before it the noise of the cloud's smoother part (the 20th percentile
/// instead of the median: in one scan about three quarters of it). In a cloud of a laser and a Full-field
/// pass that part is the laser's: what smooths follows it, so that the rough pass does not cost
/// the fine one its detail.
pub(crate) fn sheet_noise_range(pos: &[Vec3], normals: &[Vec3]) -> (f32, f32) {
    if pos.len() < 100 {
        return (0.0, 0.0);
    }
    let grid = PointGrid::new(pos, NOISE_RADIUS_MM);
    let step = pos.len().div_ceil(NOISE_SAMPLES);
    let reach = NOISE_RADIUS_MM.hypot(NOISE_HEIGHT_MM);
    // Per patch: the scatter about its plane, and what the other two measures say.
    type Patch = (f32, Option<f32>, Option<f32>);
    let patches: Vec<Patch> = (0..pos.len())
        .into_par_iter()
        .step_by(step)
        .filter_map(|i| {
            let mut near: Vec<(Vec3, Vec3)> = Vec::new();
            grid.for_each_within(pos, pos[i], reach, |j, _| {
                let j = j as usize;
                if normals[j].dot(normals[i]) > 0.5 {
                    near.push((pos[j] - pos[i], normals[j]));
                }
            });
            // The patch's own direction, not the point's: single normals are noisy too.
            let n = near.iter().map(|e| e.1).sum::<Vec3>().normalize_or_zero();
            if n == Vec3::ZERO {
                return None;
            }
            let (u, v) = n.any_orthonormal_pair();
            let mut rows: Vec<(f64, f64, f64)> = near
                .iter()
                .map(|(d, _)| (d.dot(u) as f64, d.dot(v) as f64, d.dot(n) as f64))
                .filter(|(a, b, z)| a * a + b * b <= (NOISE_RADIUS_MM * NOISE_RADIUS_MM) as f64 && z.abs() <= NOISE_HEIGHT_MM as f64)
                .collect();
            let curved = curved_scatter(&rows);
            let neighbours = neighbour_scatter(&near, normals[i]);
            // A patch with a second layer behind the sheet (strays, a pass laid down beside
            // another) is not as rough as the gap between them: where the middle half of the
            // points lies much closer together than the standard deviation says, only the points
            // near that half are looked at.
            let mut plane = None;
            for _ in 0..3 {
                let (std, mut off) = plane_scatter(&rows)?;
                let mid = median_of(&mut off.clone());
                off.iter_mut().for_each(|o| *o = (*o - mid).abs());
                let half = 1.4826 * median_of(&mut off.clone());
                if half >= 0.6 * std {
                    plane = Some(std);
                    break;
                }
                let mut k = 0;
                rows.retain(|_| {
                    k += 1;
                    off[k - 1] <= 3.0 * half
                });
            }
            let plane = plane.or_else(|| plane_scatter(&rows).map(|s| s.0))?;
            (plane >= NOISE_COMPUTED_MM).then_some((plane, neighbours, curved))
        })
        .collect();
    if patches.len() < 50 {
        return (0.0, 0.0);
    }
    let mut rms: Vec<f32> = patches.iter().map(|p| p.0).collect();
    rms.sort_unstable_by(f32::total_cmp);
    let median = rms[rms.len() / 2];
    // Whether a measure disagrees is asked patch by patch (the medians of a cloud that is half
    // smooth and half rough need not come from the same patches), how much over the whole cloud.
    let mut share = 1f32;
    for other in [|p: &Patch| p.1, |p: &Patch| p.2] {
        let (mut ratio, mut value): (Vec<f32>, Vec<f32>) = patches.iter().filter_map(|p| other(p).map(|o| (o / p.0, o))).unzip();
        if ratio.len() >= 50 && median_of(&mut ratio) < NOISE_AGREES {
            share = share.min(median_of(&mut value) / median);
        }
    }
    (share * rms[rms.len() / 5], share * median)
}

/// Noise by how far the points `near` (offset, normal) lie off the patch's own point (offset 0,
/// normal `n0`) along the mean of both normals: the lower quartile over the [`NEIGHBOURS`] nearest
/// across, so half of them may belong to another sheet.
fn neighbour_scatter(near: &[(Vec3, Vec3)], n0: Vec3) -> Option<f32> {
    let mut off: Vec<(f32, f32)> = near
        .iter()
        .filter(|(d, _)| *d != Vec3::ZERO)
        .filter_map(|(d, n)| {
            let h = d.dot((*n + n0).normalize_or_zero()).abs();
            let across = d.length_squared() - h * h;
            (across <= NOISE_RADIUS_MM * NOISE_RADIUS_MM).then_some((across, h))
        })
        .collect();
    if off.len() < NOISE_MIN_POINTS {
        return None;
    }
    off.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    off.truncate(NEIGHBOURS);
    off.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
    // Linear between the two ranks round the quartile.
    let at = 0.25 * (off.len() - 1) as f32;
    let (lo, hi) = (off[at as usize].1, off[at as usize + 1].1);
    Some(NEIGHBOUR_SCALE * (lo + (hi - lo) * at.fract()))
}

/// The standard deviation of the points (u, v, z) about their least-squares quadric; `None` with
/// fewer than 8 points.
fn curved_scatter(rows: &[(f64, f64, f64)]) -> Option<f32> {
    const TERMS: usize = 6;
    if rows.len() < TERMS + 2 {
        return None;
    }
    let terms = |r: &(f64, f64, f64)| [1.0, r.0, r.1, r.0 * r.0, r.0 * r.1, r.1 * r.1];
    // Normal equations, solved by elimination with pivoting.
    let mut m = [[0f64; TERMS + 1]; TERMS];
    for r in rows {
        let t = terms(r);
        for a in 0..TERMS {
            for b in 0..TERMS {
                m[a][b] += t[a] * t[b];
            }
            m[a][TERMS] += t[a] * r.2;
        }
    }
    for c in 0..TERMS {
        let best = (c..TERMS).max_by(|&a, &b| m[a][c].abs().total_cmp(&m[b][c].abs()))?;
        m.swap(c, best);
        if m[c][c].abs() < 1e-9 {
            return None;
        }
        let row = m[c];
        for (k, other) in m.iter_mut().enumerate() {
            if k != c {
                let f = other[c] / row[c];
                other.iter_mut().zip(&row).for_each(|(o, r)| *o -= f * r);
            }
        }
    }
    let sum: f64 = rows
        .iter()
        .map(|r| {
            let t = terms(r);
            let fit: f64 = (0..TERMS).map(|k| t[k] * m[k][TERMS] / m[k][k]).sum();
            (r.2 - fit).powi(2)
        })
        .sum();
    Some((sum / (rows.len() - TERMS) as f64).sqrt() as f32)
}

/// The standard deviation of the points (u, v, z) about their least-squares plane z = a + b u + c v
/// and every point's offset from it; `None` with fewer than [`NOISE_MIN_POINTS`] points.
fn plane_scatter(rows: &[(f64, f64, f64)]) -> Option<(f32, Vec<f32>)> {
    if rows.len() < NOISE_MIN_POINTS {
        return None;
    }
    let k = rows.len() as f64;
    let mean = rows.iter().fold((0.0, 0.0, 0.0), |m, r| (m.0 + r.0 / k, m.1 + r.1 / k, m.2 + r.2 / k));
    let (mut uu, mut uv, mut vv, mut uz, mut vz) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for r in rows {
        let (a, b, z) = (r.0 - mean.0, r.1 - mean.1, r.2 - mean.2);
        uu += a * a;
        uv += a * b;
        vv += b * b;
        uz += a * z;
        vz += b * z;
    }
    let det = uu * vv - uv * uv;
    if det < 1e-9 {
        return None;
    }
    let (sb, sc) = ((uz * vv - vz * uv) / det, (vz * uu - uz * uv) / det);
    let off: Vec<f32> = rows.iter().map(|r| ((r.2 - mean.2) - sb * (r.0 - mean.0) - sc * (r.1 - mean.1)) as f32).collect();
    let std = (off.iter().map(|o| (o * o) as f64).sum::<f64>() / (k - 3.0)).sqrt() as f32;
    Some((std, off))
}

/// Points looked at by [`sheet_noise`], the radius and half height of a patch (mm) and the points
/// it needs.
const NOISE_SAMPLES: usize = 20_000;
const NOISE_RADIUS_MM: f32 = 1.0;
const NOISE_HEIGHT_MM: f32 = 1.5;
const NOISE_MIN_POINTS: usize = 6;
/// No scan is this smooth: such a patch was computed (the fill of a removed sticker, a dense
/// lattice that is a third of a small part's points) and says nothing about the scan.
const NOISE_COMPUTED_MM: f32 = 0.005;

/// The other two measures of [`sheet_noise`] count as agreeing with the plane's above this share of
/// it, as the median over the patches. Plain captured scans read 0.92-1.26 of it (a laser and a
/// Full-field pass in one cloud 0.91 or more), a knurl all over a part at most 0.87, studs and
/// doubled sheets 0.13-0.88 (docs/reports/2026-12-22-mesh-own-scan-noise.md, "Review").
const NOISE_AGREES: f32 = 0.9;
/// Neighbours [`neighbour_scatter`] looks at, and what makes its quartile a standard deviation
/// (set on the Full-field `own_*` clouds).
const NEIGHBOURS: usize = 12;
const NEIGHBOUR_SCALE: f32 = 1.76;

/// Two points of one sheet stand this many times its noise apart at most (three standard
/// deviations of a difference, 3 x sqrt 2): a length that tells layers apart is never shorter.
pub(crate) const LAYER_GAP_NOISE: f32 = 4.2;

/// `fixed` (mm), or [`LAYER_GAP_NOISE`] times the cloud's `noise` where that is longer.
pub(crate) fn layer_gap(fixed: f32, noise: f32) -> f32 {
    fixed.max(LAYER_GAP_NOISE * noise)
}

/// [`sheet_noise`] of every scan.
pub(crate) fn scan_noise(pts: &[WorkPoint]) -> Vec<(u8, f32)> {
    let scans: std::collections::BTreeSet<u8> = pts.iter().map(|p| p.scan).collect();
    scans
        .into_iter()
        .map(|s| {
            let (p, n): (Vec<Vec3>, Vec<Vec3>) = pts.iter().filter(|p| p.scan == s && p.kind == PointKind::Measured).map(|p| (p.p, p.n)).unzip();
            (s, sheet_noise(&p, &n))
        })
        .collect()
}

/// Drops points with fewer than `min_neighbours` other points within `radius`.
pub fn drop_isolated(pts: &mut Vec<WorkPoint>, radius: f32, min_neighbours: usize) -> usize {
    let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    let grid = PointGrid::new(&pos, radius.max(0.25));
    let keep: Vec<bool> = (0..pts.len())
        .into_par_iter()
        .map(|i| {
            let mut c = 0usize;
            grid.for_each_within(&pos, pos[i], radius, |_, _| c += 1);
            c > min_neighbours // includes the point itself
        })
        .collect();
    let before = pts.len();
    let mut k = 0usize;
    pts.retain(|_| {
        let r = keep[k];
        k += 1;
        r
    });
    before - pts.len()
}

/// Drops points that stand off their local sheet: the plane through the centroid of the
/// same-facing neighbours within `radius` (normal = their mean normal) must be closer than
/// max(`min_mm`, `k_sigma` × the neighbours' own RMS distance to it), and a point whose normal
/// agrees with fewer than 3 of at least 10 neighbours is dropped too. Single stray points pinned
/// by the screening would otherwise pull spikes out of the surface.
pub fn drop_off_surface(pts: &mut Vec<WorkPoint>, radius: f32, min_mm: f32, k_sigma: f32) -> usize {
    let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    let grid = PointGrid::new(&pos, radius.max(0.25));
    let drop: Vec<bool> = (0..pts.len())
        .into_par_iter()
        .map(|i| {
            let p = &pts[i];
            let (mut c, mut nm, mut k, mut all) = (Vec3::ZERO, Vec3::ZERO, 0usize, 0usize);
            let mut nb: [Vec3; 64] = [Vec3::ZERO; 64];
            grid.for_each_within(&pos, p.p, radius, |j, _| {
                let q = &pts[j as usize];
                all += 1;
                if j as usize != i && q.n.dot(p.n) > 0.7 {
                    c += q.p;
                    nm += q.n;
                    if k < 64 {
                        nb[k] = q.p;
                    }
                    k += 1;
                }
            });
            if k < 6 {
                // A point whose normal agrees with almost none of many neighbours is a stray.
                return k < 3 && all >= 10;
            }
            let c = c / k as f32;
            let nm = nm.normalize_or_zero();
            let m = k.min(64);
            let s2 = nb[..m].iter().map(|q| (*q - c).dot(nm).powi(2)).sum::<f32>() / m as f32;
            let d = (p.p - c).dot(nm).abs();
            d > min_mm.max(k_sigma * s2.sqrt())
        })
        .collect();
    let before = pts.len();
    let mut k = 0usize;
    pts.retain(|_| {
        let r = !drop[k];
        k += 1;
        r
    });
    before - pts.len()
}

/// One layer per sheet where scans of different trust overlap. `priority` lists scan ids from
/// the most trusted down; scans not listed share the lowest rank. A point is dropped when, within
/// `radius` and within `tol` of its tangent plane, at least 3 same-facing points of a better
/// ranked scan lie and they are at least half as many as the points of its own rank there.
/// Equal ranks are kept and averaged by the solve. This removes, for example, the sparse,
/// slightly offset strips that an inside scan catches of the outer face where the dense outside
/// scan covers it (they would otherwise be averaged in as blobs).
pub fn drop_covered_layers(pts: &mut Vec<WorkPoint>, priority: &[u8], radius: f32, tol: f32) -> usize {
    if priority.is_empty() {
        return 0;
    }
    let rank = |s: u8| priority.iter().position(|&p| p == s).unwrap_or(priority.len());
    let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    let ranks: Vec<usize> = pts.iter().map(|p| rank(p.scan)).collect();
    let grid = PointGrid::new(&pos, radius.max(0.25));
    let drop: Vec<bool> = (0..pts.len())
        .into_par_iter()
        .map(|i| {
            let p = &pts[i];
            let ri = ranks[i];
            if ri == 0 || p.kind != PointKind::Measured {
                return false;
            }
            let (mut better, mut own) = (0usize, 0usize);
            grid.for_each_within(&pos, p.p, radius, |j, _| {
                let q = &pts[j as usize];
                if q.kind != PointKind::Measured || q.n.dot(p.n) <= 0.7 || (q.p - p.p).dot(p.n).abs() > tol {
                    return;
                }
                let rj = ranks[j as usize];
                if rj < ri {
                    better += 1;
                } else if rj == ri {
                    own += 1;
                }
            });
            better >= 3 && 2 * better >= own
        })
        .collect();
    let before = pts.len();
    let mut k = 0usize;
    pts.retain(|_| {
        let r = !drop[k];
        k += 1;
        r
    });
    before - pts.len()
}

/// Depth along −n of the nearest opposite-facing sheet behind `p`, searched in a cylinder of
/// radius `r_cyl` between `dmin` and `dmax`. Returns the median depth of the hits within 0.4 mm
/// of the nearest hit, so a single stray point does not decide.
pub fn opposite_depth(
    p: Vec3,
    n: Vec3,
    pts: &[WorkPoint],
    pos: &[Vec3],
    grid: &PointGrid,
    r_cyl: f32,
    dmin: f32,
    dmax: f32,
    dot_max: f32,
) -> Option<f32> {
    opposite_depth_where(p, n, pts, pos, grid, r_cyl, dmin, dmax, dot_max, |_, _| true)
}

/// [`opposite_depth`] over the hits `accept` takes (the point hit and its depth): a pair of
/// points may ask for more than `dmin`.
#[allow(clippy::too_many_arguments)]
fn opposite_depth_where(
    p: Vec3,
    n: Vec3,
    pts: &[WorkPoint],
    pos: &[Vec3],
    grid: &PointGrid,
    r_cyl: f32,
    dmin: f32,
    dmax: f32,
    dot_max: f32,
    accept: impl Fn(&WorkPoint, f32) -> bool,
) -> Option<f32> {
    let mid = p - n * (0.5 * (dmin + dmax));
    let rq = (0.25 * (dmax - dmin).powi(2) + r_cyl * r_cyl).sqrt();
    let mut hits: Vec<f32> = Vec::new();
    grid.for_each_within(pos, mid, rq, |i, _| {
        let q = &pts[i as usize];
        if q.n.dot(n) > dot_max {
            return;
        }
        let d = (p - q.p).dot(n);
        if d < dmin || d > dmax || !accept(q, d) {
            return;
        }
        let t2 = (p - q.p).length_squared() - d * d;
        if t2 <= r_cyl * r_cyl {
            hits.push(d);
        }
    });
    if hits.is_empty() {
        return None;
    }
    let dn = hits.iter().copied().fold(f32::MAX, f32::min);
    let mut near: Vec<f32> = hits.into_iter().filter(|d| *d <= dn + 0.4).collect();
    let m = near.len() / 2;
    near.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
    Some(near[m])
}

/// Smooth wall thickness map: medians of measured thickness in 5 mm voxels (stored at the
/// mid-wall position), blended with Gaussian weights and clamped around the global median.
pub struct ThicknessMap {
    voxel: f32,
    cells: FxMap<u64, (f32, u32)>,
    pub global_median: f32,
    pub measurements: usize,
    pub lo: f32,
    pub hi: f32,
}

/// Fewer measurements than this are no wall. In a rough cloud, where a few pairs of points with
/// wrong normals still stand further apart than [`layer_gap`], nor are those of less than 1 % of
/// the places looked at.
pub(crate) const MIN_WALL_MEASUREMENTS: usize = 20;

impl ThicknessMap {
    /// Measures the thickness at a subsample of the points (one per 0.75 mm cell). `noise` is each
    /// scan's own ([`scan_noise`]; a scan not listed counts as 0): a point facing the other way
    /// nearer than [`layer_gap`] of the noisier of the two points' scans is a surface point with a
    /// wrong normal, not the other side of a wall. (A Full-field scan of a dome from one side
    /// measured a 0.92 mm "wall" that way, and the solid came out as a sheet of that thickness
    /// with 16 tunnels.) Pairs of two clean points keep the short gap beside a rough scan.
    pub fn build(pts: &[WorkPoint], pos: &[Vec3], grid: &PointGrid, max_t: f32, default_t: Option<f32>, noise: &[(u8, f32)]) -> Self {
        let mut of_scan = [0.0f32; 256];
        for &(scan, n) in noise {
            of_scan[scan as usize] = n;
        }
        // Whether any scan asks for more than the fixed gap.
        let rough = noise.iter().any(|n| layer_gap(0.8, n.1) > 0.8);
        let sub = PointGrid::new(pos, 0.75).representatives();
        let mut meas: Vec<(Vec3, f32)> = sub
            .par_iter()
            .filter_map(|&i| {
                let p = &pts[i as usize];
                if p.kind != PointKind::Measured {
                    return None;
                }
                let own = of_scan[p.scan as usize];
                let pair = |q: &WorkPoint, d: f32| d >= layer_gap(0.8, own.max(of_scan[q.scan as usize]));
                opposite_depth_where(p.p, p.n, pts, pos, grid, 0.6, layer_gap(0.8, own), max_t, -0.85, pair).map(|t| (p.p - p.n * (0.5 * t), t))
            })
            .collect();
        if rough && meas.len() < MIN_WALL_MEASUREMENTS.max(sub.len() / 100) {
            meas.clear();
        }
        let mut all: Vec<f32> = meas.iter().map(|m| m.1).collect();
        let global = if let Some(t) = default_t {
            t
        } else if all.is_empty() {
            3.0
        } else {
            let m = all.len() / 2;
            all.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
            all[m]
        };
        // Ribs and thin plates measure their own thickness; keep the wall-like measurements.
        let (lo, hi) = (0.85 * global, 1.15 * global);
        let voxel = 5.0f32;
        let mut buckets: FxMap<u64, Vec<f32>> = FxMap::default();
        for (c, t) in &meas {
            if *t < 0.7 * global || *t > 1.4 * global {
                continue;
            }
            buckets.entry(cell_key((*c / voxel).floor().as_ivec3())).or_default().push(*t);
        }
        let cells = buckets
            .into_iter()
            .filter(|(_, v)| v.len() >= 3)
            .map(|(k, mut v)| {
                let m = v.len() / 2;
                v.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
                (k, (v[m], v.len() as u32))
            })
            .collect();
        Self { voxel, cells, global_median: global, measurements: meas.len(), lo, hi }
    }

    /// Thickness estimate at `x` (mid-wall position or a surface point).
    pub fn at(&self, x: Vec3) -> f32 {
        let c = (x / self.voxel).floor().as_ivec3();
        let sigma = 8.0f32;
        let (mut sw, mut st) = (0f32, 0f32);
        for r in [3i32, 6] {
            // The wider pass sums the whole 13³ neighbourhood again from zero, so the inner 7³
            // cells are not counted twice.
            sw = 0.0;
            st = 0.0;
            for dz in -r..=r {
                for dy in -r..=r {
                    for dx in -r..=r {
                        let cc = c + IVec3::new(dx, dy, dz);
                        if let Some(&(t, n)) = self.cells.get(&cell_key(cc)) {
                            let centre = (cc.as_vec3() + Vec3::splat(0.5)) * self.voxel;
                            let d2 = centre.distance_squared(x);
                            let w = (-d2 / (2.0 * sigma * sigma)).exp() * (n.min(20) as f32);
                            sw += w;
                            st += w * t;
                        }
                    }
                }
            }
            if sw > 1.0 {
                break;
            }
        }
        // Blend towards the global median where the map is thin.
        let prior = 0.5f32;
        ((st + prior * self.global_median) / (sw + prior)).clamp(self.lo, self.hi)
    }
}

/// A point [`drop_behind_strays`] takes for a stray is kept when the plane of its own layer
/// ([`layer_normal`]) stands more than this many degrees across the sheet in front of it (cosine
/// below). On the Revo scans 96 % of S3's real strays (the laser lattice) stay flagged this way and
/// 89 % of the surface points the unguarded test takes there are kept (they stand 20-60 degrees
/// across); edge points of the synthetic scenes stand at 70-90 degrees.
pub const STRAY_FACING_DEG: f32 = 20.0;

/// Drops laser-line strays behind a surface (cross-line laser scans): lines of points about a
/// millimetre *behind* the surface the same scan sees in front of them, inside the wall, with an
/// empty gap between. Along a line the strays are as dense as the surface, so density tests miss
/// them. A point goes when
/// - at least 6 points of its own scan lie `min_mm`..`max_mm` in front of it, measured along their
///   own normals, within `radius` across and centred over it (the surface it is behind; the top of
///   a step beside a floor point is off to one side);
/// - they are 1.3 times as many as in its own layer there (seen from the surface the strays are a
///   sheet in front too, but a sparser one: lines);
/// - no point of its scan lies in the gap: within 0.6 mm of the line from it towards that
///   surface, 0.25 mm from it up to 0.2 mm short of the surface.
///
/// It stays when
/// - the plane of its own layer stands more than [`STRAY_FACING_DEG`] across the sheet in front of
///   it (an edge point: the sheet in front is the other face of the edge, whose own face runs
///   through the gap; or a surface point whose sheet in front is the same surface seen through
///   tilted normals);
/// - the layer behind the sheet is the other face of a thin wall seen from both sides: it lies
///   behind nearly all of the face in front, not in lines, however much sparser it is sampled
///   ([`behind_layer_is_a_face`]).
#[cfg(test)]
pub fn drop_behind_strays(pts: &mut Vec<WorkPoint>, radius: f32, min_mm: f32, max_mm: f32) -> usize {
    drop_behind_strays_noise(pts, radius, min_mm, max_mm, &[])
}

/// [`drop_behind_strays`] for scans of the given noise ([`scan_noise`]). At 0.23 mm noise
/// (Full-field HD) a point 0.4 mm behind its neighbours can be one of the surface itself; dropping
/// those (5 % of a scan, all on the inner side) moved the surface outwards by 0.03 mm. So where
/// [`layer_gap`] says the noise reaches `min_mm`, a point also stays unless its depth holds more
/// points than the surface's noise puts there ([`is_a_layer`]). A longer `min_mm` instead kept real
/// strays 0.4-1.0 mm behind a rough surface, which then pulled the solid inwards.
pub fn drop_behind_strays_noise(pts: &mut Vec<WorkPoint>, radius: f32, min_mm: f32, max_mm: f32, noise: &[(u8, f32)]) -> usize {
    let facing_cos = STRAY_FACING_DEG.to_radians().cos();
    drop_behind_strays_facing(pts, radius, |scan| noise.iter().find(|n| n.0 == scan).map_or(0.0, |n| n.1), min_mm, max_mm, facing_cos)
}

/// [`drop_behind_strays`] with the facing guard's cosine given: a point stays when
/// `|n . f| < facing_cos`, `n` the plane of its layer ([`layer_normal`]). `0.0` switches the guard
/// off (the test as it was before the guard, which the unit tests use to show what it changes).
/// `noise` is asked per scan; 0 = the fixed distance alone.
pub(super) fn drop_behind_strays_facing(pts: &mut Vec<WorkPoint>, radius: f32, noise: impl Fn(u8) -> f32 + Sync, min_mm: f32, max_mm: f32, facing_cos: f32) -> usize {
    let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    let grid = PointGrid::new(&pos, radius.max(0.5));
    let reach = (radius * radius + max_mm * max_mm).sqrt();
    let drop: Vec<bool> = (0..pts.len())
        .into_par_iter()
        .map(|i| {
            let p = &pts[i];
            if p.kind != PointKind::Measured {
                return false;
            }
            let (mut f, mut hs, mut c, mut k) = (Vec3::ZERO, 0f32, Vec3::ZERO, 0usize);
            grid.for_each_within(&pos, p.p, reach, |j, _| {
                let q = &pts[j as usize];
                if j as usize == i || q.scan != p.scan || q.kind != PointKind::Measured {
                    return;
                }
                let d = q.p - p.p;
                let h = d.dot(q.n);
                if h >= min_mm && h <= max_mm && (d - q.n * h).length_squared() <= radius * radius {
                    f += q.n;
                    hs += h;
                    c += d;
                    k += 1;
                }
            });
            if k < 6 {
                return false;
            }
            let f = f.normalize_or_zero();
            let h = hs / k as f32;
            let (t0, t1) = (0.25f32, h - 0.2);
            // The surface lies all round above it, not off to one side (the top of a step beside
            // the floor a point is on).
            let c = c / k as f32;
            if f == Vec3::ZERO || t1 <= t0 || (c - f * c.dot(f)).length() > 0.4 * radius {
                return false;
            }
            // The sheet in front is a surface, the point's own layer only lines: within `radius`
            // across, the sheet in front has clearly more points than the layer through the point
            // (seen from the surface, the strays behind it are such a "sheet in front" too, but a
            // sparser one).
            let mut own = 0usize;
            grid.for_each_within(&pos, p.p, reach, |j, _| {
                let q = &pts[j as usize];
                if q.scan == p.scan && q.kind == PointKind::Measured {
                    let d = q.p - p.p;
                    let t = d.dot(f);
                    if t.abs() < 0.25 && (d - f * t).length_squared() <= radius * radius {
                        own += 1;
                    }
                }
            });
            if (k as f32) < 1.3 * own as f32 {
                return false;
            }
            let mid = p.p + f * (0.5 * (t0 + t1));
            let mut blocked = 0usize;
            grid.for_each_within(&pos, mid, 0.5 * (t1 - t0) + 0.6, |j, _| {
                let q = &pts[j as usize];
                if q.scan != p.scan || q.kind != PointKind::Measured {
                    return;
                }
                let d = q.p - p.p;
                let t = d.dot(f);
                if t >= t0 && t <= t1 && (d - f * t).length_squared() < 0.36 {
                    blocked += 1;
                }
            });
            if blocked > 1 || behind_layer_is_a_face(p, i, f, &pts[..], &pos, &grid, min_mm, max_mm, radius) {
                return false;
            }
            // In a rough scan the surface's own inner points lie that far behind it too.
            let noise = noise(p.scan);
            if layer_gap(min_mm, noise) > min_mm && !is_a_layer(p, f, &pts[..], &pos, &grid, (radius, max_mm), noise) {
                return false;
            }
            // Facing guard (last, it is the dearest test): a stray layer lies parallel to the
            // surface in front of it, so the plane of its own layer faces that sheet. A surface
            // point whose "sheet in front" is the other face of an edge, or the same surface seen
            // through tilted normals (S3's grazing band on the Revo part: there the sheet in front
            // lies on the surface too, f 20-60 degrees off the true normal), has its own layer
            // standing across `f` and stays. The plane of the layer, not the stored normal
            // ([`layer_normal`]).
            !(facing_cos > 0.0 && layer_normal(p, f, &pts[..], &pos, &grid, (radius, min_mm, max_mm)).is_some_and(|n| f.dot(n).abs() < facing_cos))
        })
        .collect();
    let before = pts.len();
    let mut k = 0usize;
    pts.retain(|_| {
        let r = !drop[k];
        k += 1;
        r
    });
    before - pts.len()
}

/// Whether clearly more points lie as deep as `p` behind the sheet in front of it (direction `f`)
/// than that sheet's own `noise` puts there: twice as many and eight more, within one standard
/// deviation of `p`'s depth and `range.0` across (`range` is `(radius, max_mm)` of the test).
fn is_a_layer(p: &WorkPoint, f: Vec3, pts: &[WorkPoint], pos: &[Vec3], grid: &PointGrid, range: (f32, f32), noise: f32) -> bool {
    let (radius, max_mm) = range;
    // A scan's strays face its scanner like the surface before them. What faces the other way is
    // the far face of a wall: its inner points see this face `max_mm` away.
    const AWAY: f32 = -0.5;
    if p.n.dot(f) < AWAY {
        return false;
    }
    let top = max_mm + 3.0 * noise;
    let mut heights: Vec<f32> = Vec::new();
    grid.for_each_within(pos, p.p, radius.hypot(top), |j, _| {
        let q = &pts[j as usize];
        if q.scan != p.scan || q.kind != PointKind::Measured {
            return;
        }
        let d = q.p - p.p;
        let t = d.dot(f);
        if q.n.dot(f) >= AWAY && t >= -noise && t <= top && (d - f * t).length_squared() <= radius * radius {
            heights.push(t);
        }
    });
    heights.sort_unstable_by(f32::total_cmp);
    // The sheet's height: where most points lie within one standard deviation, then their mean.
    let within = |lo: f32, hi: f32| &heights[heights.partition_point(|t| *t < lo)..heights.partition_point(|t| *t <= hi)];
    let Some(mut sheet) = heights.iter().copied().max_by_key(|t| within(t - noise, t + noise).len()) else {
        return false;
    };
    for _ in 0..2 {
        let near = within(sheet - 1.5 * noise, sheet + 1.5 * noise);
        sheet = near.iter().sum::<f32>() / near.len().max(1) as f32;
    }
    // 87 % of a normal distribution lies within 1.5 standard deviations.
    let all = within(sheet - 1.5 * noise, sheet + 1.5 * noise).len() as f32 / 0.866;
    let expected = all * (normal_share(1.0 - sheet / noise) - normal_share(-1.0 - sheet / noise));
    within(-noise, noise).len() as f32 >= 2.0 * expected + 8.0
}

/// The share of a normal distribution below `z` standard deviations.
fn normal_share(z: f32) -> f32 {
    // Abramowitz and Stegun 26.2.17, off by less than 1e-5.
    let t = 1.0 / (1.0 + 0.231_641_9 * z.abs());
    let tail = 0.398_942_3 * (-0.5 * z * z).exp() * t * (0.319_381_53 + t * (-0.356_563_78 + t * (1.781_477_9 + t * (-1.821_255_9 + t * 1.330_274_4))));
    if z < 0.0 { tail } else { 1.0 - tail }
}

/// The plane of the layer through `p` with the sheet in front of it (direction `f`) left out:
/// the smallest principal axis of the points of its scan within `radius` that are not part of
/// that sheet (the points [`drop_behind_strays`] counted as it: `min_mm..max_mm` in front along
/// their own normals) and lie from [`LAYER_BACK_MM`] behind to [`LAYER_FRONT_MM`] in front of `p`
/// along `f` (its own layer, not the far face of a thin wall or deeper layers). `None` with fewer than 5 such points or a layer that
/// is a line rather than a sheet ([`LAYER_MIN_SPREAD_MM`]); the guard then takes no part.
/// `range` is `(radius, min_mm, max_mm)` of the test.
///
/// Not the stored normal: on the Revo scans (S3's laser lattice; strays and surface told apart by
/// the other scans, S2 covering the lattice area cleanly) the stored normals of the strays stand
/// anywhere from 0 to 90 degrees across `f` (47 % beyond 30), the layer normals of most of them
/// within 20; the surface points the test takes stand 20-60 degrees across with the layer normal.
/// Measured in `E:/Claude/eval/stray-guard` (not in the repository).
fn layer_normal(p: &WorkPoint, f: Vec3, pts: &[WorkPoint], pos: &[Vec3], grid: &PointGrid, range: (f32, f32, f32)) -> Option<Vec3> {
    let (radius, min_mm, max_mm) = range;
    let (mut s, mut ss, mut k) = (Vec3::ZERO, glam::Mat3::ZERO, 0usize);
    grid.for_each_within(pos, p.p, radius, |j, _| {
        let q = &pts[j as usize];
        if q.scan != p.scan || q.kind != PointKind::Measured {
            return;
        }
        let d = q.p - p.p;
        let h = d.dot(q.n);
        if h >= min_mm && h <= max_mm && (d - q.n * h).length_squared() <= radius * radius {
            return;
        }
        let t = d.dot(f);
        if (-LAYER_BACK_MM..=LAYER_FRONT_MM).contains(&t) {
            s += d;
            ss += glam::Mat3::from_cols(d * d.x, d * d.y, d * d.z);
            k += 1;
        }
    });
    if k < 5 {
        return None;
    }
    let m = s / k as f32;
    let cov = ss * (1.0 / k as f32) - glam::Mat3::from_cols(m * m.x, m * m.y, m * m.z);
    let n = crate::normals::compute_normal_from_covariance(cov);
    // A plane needs a layer that spreads both ways: across a line (a thin stray line, or one the
    // earlier clean-up thinned) the smallest axis turns anywhere about the line.
    let (u, v) = n.any_orthonormal_pair();
    let (a, b, c) = (u.dot(cov * u), u.dot(cov * v), v.dot(cov * v));
    let mid = 0.5 * (a + c) - (0.25 * (a - c) * (a - c) + b * b).sqrt();
    (mid >= LAYER_MIN_SPREAD_MM * LAYER_MIN_SPREAD_MM).then_some(n)
}

/// How far in front of `p` along `f` (mm) the points of its own layer may lie for [`layer_normal`]
/// (the sheet in front is left out by its own definition; this catches what that misses).
const LAYER_FRONT_MM: f32 = 0.3;

/// How far behind `p` along `f` (mm) they may lie: the test's `radius`, so the far face of a thin
/// wall and deeper layers stay out. A tighter band (1 mm) costs surface points the guard keeps
/// (89 % -> 83 % on S3), a band round the point only (0.3 mm) turns a tilted layer into a line
/// and the guard never acts (13 %).
const LAYER_BACK_MM: f32 = 2.0;

/// [`layer_normal`] gives a plane only when its layer spreads at least this far (mm, standard
/// deviation) along its second axis: a uniform band 1 mm wide has a standard deviation of 0.29 mm,
/// so this asks for a band of about 1.04 mm or more. On S3 of the Revo scans this lets the guard
/// keep 4 % of the strays instead of 11 % (thin lines), and 89 % of the surface points instead of
/// 94 %.
const LAYER_MIN_SPREAD_MM: f32 = 0.3;

/// [`drop_behind_strays`] for callers outside the crate (the Clean stage's Remove Strays): the
/// oriented points of one scan in, per point whether it is a laser stray out. The same test with
/// the same numbers, allowing for the scan's noise as in [`drop_behind_strays_noise`]; points come
/// in as measured points of one scan.
pub fn behind_strays(points: &[(Vec3, Vec3)], radius: f32, min_mm: f32, max_mm: f32) -> Vec<bool> {
    let (pos, normals): (Vec<Vec3>, Vec<Vec3>) = points.iter().map(|(p, n)| (*p, n.normalize_or_zero())).unzip();
    flag_strays(points, radius, sheet_noise(&pos, &normals), min_mm, max_mm, Some(STRAY_FACING_DEG))
}

/// [`behind_strays`] with the facing guard's angle given (`None`: no guard, the test as it was
/// before [`STRAY_FACING_DEG`]). For measuring tools; callers use [`behind_strays`].
#[doc(hidden)]
pub fn behind_strays_facing(points: &[(Vec3, Vec3)], radius: f32, min_mm: f32, max_mm: f32, facing_deg: Option<f32>) -> Vec<bool> {
    flag_strays(points, radius, 0.0, min_mm, max_mm, facing_deg)
}

fn flag_strays(points: &[(Vec3, Vec3)], radius: f32, noise: f32, min_mm: f32, max_mm: f32, facing_deg: Option<f32>) -> Vec<bool> {
    // Clamped to 1..89 degrees: 0 or less would keep every point, 90 or more would never keep one.
    let facing_cos = facing_deg.map_or(0.0, |d| d.clamp(1.0, 89.0).to_radians().cos());
    // The index of each point rides in `area` (not read by the test) as a bit pattern.
    let mut pts: Vec<WorkPoint> = points
        .iter()
        .enumerate()
        .map(|(i, (p, n))| WorkPoint { p: *p, n: n.normalize_or_zero(), scan: 0, kind: PointKind::Measured, area: f32::from_bits(i as u32) })
        .collect();
    drop_behind_strays_facing(&mut pts, radius, |_| noise, min_mm, max_mm, facing_cos);
    let mut stray = vec![true; points.len()];
    for w in &pts {
        stray[w.area.to_bits() as usize] = false;
    }
    stray
}

/// Whether the layer through `p` (point `i`), behind the surface facing `f` in front of it, is a
/// face of its own: the other face of a thin wall (a rib, a plate, the wall of a boss) that the
/// scan sees from both sides. Such a face passes every test of [`drop_behind_strays`] whenever it
/// is sampled more sparsely than the face in front (a grazing view), but it is a surface: in
/// nearly every place across where the face in front is, it lies behind it too. Laser strays are
/// lines and lie behind only part of it. Within `2 * radius` across, on 0.6 mm cells: the cells
/// where the same scan has surface facing like `f` (its outermost such point, so curvature does not
/// matter), and among them those with a point `min_mm - 0.2 .. max_mm + 0.4` behind that surface.
#[allow(clippy::too_many_arguments)]
fn behind_layer_is_a_face(
    p: &WorkPoint,
    i: usize,
    f: Vec3,
    pts: &[WorkPoint],
    pos: &[Vec3],
    grid: &PointGrid,
    min_mm: f32,
    max_mm: f32,
    radius: f32,
) -> bool {
    const CELL: f32 = 0.6;
    const FACE_SHARE: f32 = 0.7;
    let r = 2.0 * radius;
    let nc = (r / CELL).ceil() as i32;
    let side = (2 * nc + 1) as usize;
    let (eu, ev) = super::markers::tangent_frame(f);
    let reach = (r * r + (max_mm + 2.0).powi(2)).sqrt();
    // Per cell: the outermost point facing like `f`, and every point's height (along `f`).
    let mut front = vec![f32::NEG_INFINITY; side * side];
    let mut heights: Vec<(usize, f32)> = Vec::new();
    grid.for_each_within(pos, p.p, reach, |j, _| {
        let q = &pts[j as usize];
        if q.scan != p.scan || q.kind != PointKind::Measured {
            return;
        }
        let d = q.p - p.p;
        let (a, b) = (d.dot(eu), d.dot(ev));
        if a * a + b * b > r * r {
            return;
        }
        let k = ((b / CELL).round() as i32 + nc) as usize * side + ((a / CELL).round() as i32 + nc) as usize;
        let t = d.dot(f);
        if q.n.dot(f) >= 0.5 && j as usize != i {
            front[k] = front[k].max(t);
        }
        heights.push((k, t));
    });
    let mut behind = vec![false; side * side];
    for &(k, t) in &heights {
        let depth = front[k] - t;
        if depth >= min_mm - 0.2 && depth <= max_mm + 0.4 {
            behind[k] = true;
        }
    }
    // Only the cells whose surface is the one in front of `p` (not a far-off sheet).
    let (mut cells, mut covered) = (0usize, 0usize);
    for k in 0..side * side {
        if front[k] > -1.5 && front[k] < max_mm + 1.5 {
            cells += 1;
            covered += behind[k] as usize;
        }
    }
    cells >= 8 && covered as f32 >= FACE_SHARE * cells as f32
}

/// Drops the less plausible layer where a sheet is doubled (ghost layers of misregistered
/// passes): a point with a same-facing layer 0.6–2.5 mm in front of or behind it is removed when
/// its own wall thickness deviates from the map clearly more than the other layer's would.
pub fn drop_ghost_layers(pts: &mut Vec<WorkPoint>, map: &ThicknessMap, max_t: f32) -> usize {
    let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    let grid = PointGrid::new(&pos, 1.0);
    let drop: Vec<bool> = (0..pts.len())
        .into_par_iter()
        .map(|i| {
            let p = &pts[i];
            if p.kind != PointKind::Measured {
                return false;
            }
            let mut offs: Vec<f32> = Vec::new();
            grid.for_each_within(&pos, p.p, 2.6, |j, _| {
                let q = &pts[j as usize];
                if q.kind != PointKind::Measured || q.n.dot(p.n) < 0.8 {
                    return;
                }
                let d = (q.p - p.p).dot(p.n);
                if d.abs() < 0.6 || d.abs() > 2.5 {
                    return;
                }
                let t2 = (q.p - p.p).length_squared() - d * d;
                if t2 <= 0.7 * 0.7 {
                    offs.push(d);
                }
            });
            if offs.len() < 3 {
                return false;
            }
            let m = offs.len() / 2;
            offs.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
            let d_other = offs[m];
            let Some(t) = opposite_depth(p.p, p.n, pts, &pos, &grid, 0.6, 0.3, max_t, -0.7) else {
                return false;
            };
            let t_other = t + d_other;
            let th = map.at(p.p - p.n * (0.5 * t));
            let (e_own, e_other) = ((t - th).abs(), (t_other - th).abs());
            e_own > 0.4 && e_own > e_other + 0.25
        })
        .collect();
    let before = pts.len();
    let mut k = 0usize;
    pts.retain(|_| {
        let r = !drop[k];
        k += 1;
        r
    });
    before - pts.len()
}

#[derive(Clone, Debug)]
pub struct CompletionConfig {
    /// Candidate spacing (one candidate per cell of this size).
    pub spacing_mm: f32,
    /// The other side counts as present when an opposite-facing point lies within this radius of
    /// the −n axis behind the candidate.
    pub gap_radius_mm: f32,
    /// Depth behind the wall to which the "material continues" test reaches (bosses, ribs).
    pub reach_mm: f32,
}

impl Default for CompletionConfig {
    fn default() -> Self {
        Self { spacing_mm: 0.45, gap_radius_mm: 2.0, reach_mm: 20.0 }
    }
}

/// Offset completion: wherever a sheet has no opposite sheet behind it within the wall
/// thickness (plus margin), a synthetic point is placed one local wall thickness behind it, with
/// the opposite normal. Candidates near edges (perpendicular normals within the slab) and where
/// any opposite-facing surface lies further along the ray (a boss or rib continues the material)
/// are skipped.
pub fn completion_points(pts: &[WorkPoint], map: &ThicknessMap, prm: &CompletionConfig) -> Vec<WorkPoint> {
    let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    let grid = PointGrid::new(&pos, 1.0);
    let cand = PointGrid::new(&pos, prm.spacing_mm).representatives();
    cand.par_iter()
        .filter_map(|&ci| {
            let p = &pts[ci as usize];
            if p.kind == PointKind::Completion {
                return None;
            }
            let t = map.at(p.p - p.n * (0.5 * map.global_median));
            // Opposite sheet present (wall, rib or plate).
            if opposite_depth(p.p, p.n, pts, &pos, &grid, prm.gap_radius_mm, 0.3, t + 1.2, -0.3).is_some() {
                return None;
            }
            // Edges inside the slab (rim lip, rib or boss walls meeting the wall).
            let mut edge = false;
            let mid = p.p - p.n * (0.5 * (t + 0.5));
            let rq = (0.25 * (t + 0.5).powi(2) + 2.0f32.powi(2)).sqrt();
            grid.for_each_within(&pos, mid, rq, |j, _| {
                if edge {
                    return;
                }
                let q = &pts[j as usize];
                if q.kind == PointKind::Completion || q.n.dot(p.n).abs() > 0.5 {
                    return;
                }
                let d = (p.p - q.p).dot(p.n);
                if d < 0.4 || d > t + 0.9 {
                    return;
                }
                let t2 = (p.p - q.p).length_squared() - d * d;
                if t2 <= 4.0 {
                    edge = true;
                }
            });
            if edge {
                return None;
            }
            // Material continues further behind (boss or rib under the missing side).
            let mut dd = t + 1.2;
            while dd < prm.reach_mm {
                let c = p.p - p.n * (dd + 0.75);
                let mut hit = false;
                grid.for_each_within(&pos, c, 1.0, |j, _| {
                    if !hit && pts[j as usize].kind != PointKind::Completion && pts[j as usize].n.dot(p.n) < 0.0 {
                        hit = true;
                    }
                });
                if hit {
                    return None;
                }
                dd += 1.5;
            }
            Some(WorkPoint { p: p.p - p.n * t, n: -p.n, scan: p.scan, kind: PointKind::Completion, area: 0.0 })
        })
        .collect()
}

/// One offset sample between scans (see [`offset_samples`]).
#[derive(Clone, Copy, Debug)]
pub(crate) struct OffsetSample {
    pub scan: u8,
    /// The other scan most of the reference points belong to.
    pub other: u8,
    /// Position of the point (the scan's frame as placed).
    pub p: Vec3,
    /// Unit mean normal of the other scans' points the offset is measured along.
    pub n: Vec3,
    /// The point's own normal (the direction of a depth bias).
    pub own: Vec3,
    /// Height of the point above the mean plane of the other scans' points near it (mm).
    pub d: f32,
}

/// Offset samples between scans. One point per 0.75 mm cell of each scan: a point counts when at
/// least 5 same-facing points of other scans lie within 1 mm of it and within 0.6 mm of their mean
/// plane; its offset is its height above that plane (along their mean normal), the other scan the
/// one most of those points belong to.
fn offset_samples(pts: &[WorkPoint]) -> Vec<OffsetSample> {
    let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    let grid = PointGrid::new(&pos, 1.0);
    // One point per cell of each scan (a common subsample would split the cells of an overlap
    // between the scans).
    let mut sub: Vec<u32> = Vec::new();
    let scans: std::collections::BTreeSet<u8> = pts.iter().map(|p| p.scan).collect();
    for s in scans {
        let idx: Vec<u32> = (0..pts.len() as u32).filter(|&i| pts[i as usize].scan == s && pts[i as usize].kind == PointKind::Measured).collect();
        let sp: Vec<Vec3> = idx.iter().map(|&i| pos[i as usize]).collect();
        sub.extend(PointGrid::new(&sp, 0.75).representatives().into_iter().map(|k| idx[k as usize]));
    }
    sub.par_iter()
        .filter_map(|&i| {
            let p = &pts[i as usize];
            let (mut c, mut nm, mut k) = (Vec3::ZERO, Vec3::ZERO, 0usize);
            let mut by: [(u8, u32); 4] = [(0, 0); 4];
            grid.for_each_within(&pos, p.p, 1.0, |j, _| {
                let q = &pts[j as usize];
                if q.scan != p.scan && q.kind == PointKind::Measured && q.n.dot(p.n) > 0.8 && (q.p - p.p).dot(p.n).abs() < 0.6 {
                    c += q.p;
                    nm += q.n;
                    k += 1;
                    if let Some(e) = by.iter_mut().find(|e| e.1 == 0 || e.0 == q.scan) {
                        *e = (q.scan, e.1 + 1);
                    }
                }
            });
            if k < 5 {
                return None;
            }
            let nm = nm.normalize_or_zero();
            let other = by.iter().max_by_key(|e| e.1).map_or(0, |e| e.0);
            (nm != Vec3::ZERO).then(|| OffsetSample { scan: p.scan, other, p: p.p, n: nm, own: p.n, d: (p.p - c / k as f32).dot(nm) })
        })
        .collect()
}

/// Signed offset of each scan's surface from the other scans' where they overlap, as (scan, median
/// offset along the other scans' normals in mm, samples); see `offset_samples`. For the tests.
#[cfg(test)]
pub fn scan_offsets(pts: &[WorkPoint]) -> Vec<(u8, f32, usize)> {
    let mut by: std::collections::BTreeMap<u8, Vec<f32>> = std::collections::BTreeMap::new();
    for s in offset_samples(pts) {
        by.entry(s.scan).or_default().push(s.d);
    }
    by.into_iter()
        .map(|(k, mut v)| {
            let m = v.len() / 2;
            v.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
            (k, v[m], v.len())
        })
        .collect()
}

/// Settings of [`equalise_scan_offsets`].
#[derive(Clone, Debug)]
pub struct OffsetConfig {
    /// The reference scan, which never moves; `None` = the lowest scan id.
    pub anchor: Option<u8>,
    /// A correction whose RMS over the overlap samples is below this is not applied (mm).
    pub tolerance_mm: f32,
    /// Largest offset a sample may have (beyond: another sheet or a misalignment) and largest
    /// translation or depth bias a correction may have (mm).
    pub max_mm: f32,
    /// Largest rotation a correction may have (degrees); more is a misalignment, not a bias.
    pub max_tilt_deg: f32,
    /// Largest displacement the correction may give any point of the scan, counted over all rounds
    /// (rotation x the point's distance from the overlap centre + translation + bias; mm). A tilt
    /// only just observed over a small overlap would otherwise swing a long scan far out.
    pub max_displacement_mm: f32,
    /// A scan needs at least this many overlap samples (0.75 mm cells).
    pub min_samples: usize,
    /// Fit a rotation (a tilt) as well as an offset.
    pub tilt: bool,
    /// Fit a depth bias along the scan's own normals as well as the rigid motion.
    pub bias: bool,
    /// Measure-and-correct rounds at most.
    pub rounds: usize,
    /// Pair check. After the corrections of a round, every pair of scans is measured again on the
    /// first round's overlap samples (first order, all rounds' corrections together), also pairs
    /// a correction was not fitted against (above all the anchor): the |mean| and the RMS offset
    /// of a pair may grow by at most `pair_tolerance_mm`, the local offset (|mean| over a
    /// `check_cell_mm` cell) by at most `cell_tolerance_mm`. A correction that makes one grow more has its tilt halved,
    /// then dropped, then is left alone (each step reported; see also `pin_pairs`). 0 = no such
    /// check.
    pub pair_tolerance_mm: f32,
    pub cell_tolerance_mm: f32,
    /// Before damping a correction that makes a pair worse, refit it once with that pair pinned:
    /// the other scan's samples against it added and the pair weighted as much as the rest of
    /// its overlap.
    pub pin_pairs: bool,
    /// A scan whose full correction is refused (a misalignment, a cap, the pair check, the
    /// lever-arm limit) still gets the old offset-only shift along its normals (see
    /// `fallback_offsets`), when that passes the pair check too. This is what keeps Make Solid
    /// from coming out worse than the old offset-only rule where the full correction is refused.
    /// Off when `bias` is off as well: the shift is a depth bias.
    pub fallback_offset: bool,
    /// Check the offset-only fallback against the pairs: no pair's mean or RMS may grow by more
    /// than `pair_tolerance_mm`. (The per-cell check does not apply to it: a constant shift
    /// follows the scan's normals, so where the scan is locally already in place a cell moves the
    /// other way by about the shift - the check would veto the old rule's own correction, which
    /// on the real scans is what keeps the solid from getting worse.) Off: the old rule's shift
    /// whenever a scan sits on one side of every scan it overlaps (for comparisons).
    pub fallback_check: bool,
    /// Cell size of the pair check (mm).
    pub check_cell_mm: f32,
    /// A pair, and a cell of a pair, needs this many samples to be checked.
    pub check_min_samples: usize,
    /// Lever-arm limit of a tilt: where the scan reaches more than `lever_ratio` times as far from
    /// the rotation axis as the overlap it was fitted on (90th percentile of the samples), the
    /// rotation's displacement beyond the overlap's may be at most `lever_extra_mm`; a larger tilt is
    /// scaled down to that.
    pub lever_ratio: f32,
    pub lever_extra_mm: f32,
}

impl Default for OffsetConfig {
    fn default() -> Self {
        Self {
            anchor: None,
            tolerance_mm: 0.03,
            max_mm: 0.4,
            max_tilt_deg: 0.6,
            max_displacement_mm: 0.8,
            min_samples: 500,
            tilt: true,
            bias: true,
            rounds: 3,
            pair_tolerance_mm: 0.03,
            cell_tolerance_mm: 0.08,
            pin_pairs: true,
            fallback_offset: true,
            fallback_check: true,
            check_cell_mm: 20.0,
            check_min_samples: 8,
            lever_ratio: 4.0,
            lever_extra_mm: 0.1,
        }
    }
}

/// The correction applied to one scan by [`equalise_scan_offsets`]: a small rigid motion plus a depth
/// bias along the scan's own normals, `p' = R p + T + bias R n`, `n' = R n`.
#[derive(Clone, Copy, Debug)]
pub struct ScanCorrection {
    pub scan: u8,
    pub rotation: glam::Mat3,
    pub translation: Vec3,
    /// Shift along the point's own normal (mm).
    pub bias_mm: f32,
    /// Centre of the overlap the first round was fitted about.
    pub pivot: Vec3,
    /// Overlap samples of the first round.
    pub samples: usize,
    /// Mean of the shift of the scan's points along their normals (mm; what the old constant-offset
    /// equalisation reported).
    pub mean_shift_mm: f32,
    /// RMS offset of the samples before and after the first round's fit (mm).
    pub rms_before_mm: f32,
    pub rms_after_mm: f32,
    /// Directions of the motion (of 7: 3 rotations, 3 translations, bias) the first round's
    /// overlap fixed.
    pub observed: usize,
}

impl ScanCorrection {
    fn first(scan: u8, m: &Motion, samples: usize) -> Self {
        Self {
            scan,
            rotation: m.rotation,
            translation: m.pivot - m.rotation * m.pivot + m.translation,
            bias_mm: m.bias_mm,
            pivot: m.pivot,
            samples,
            mean_shift_mm: 0.0,
            rms_before_mm: m.rms_before,
            rms_after_mm: m.rms_after,
            observed: m.observed,
        }
    }

    /// The corrected position and normal of a point of the scan.
    pub fn apply(&self, p: Vec3, n: Vec3) -> (Vec3, Vec3) {
        let rn = self.rotation * n;
        (self.rotation * p + self.translation + rn * self.bias_mm, rn)
    }

    /// Rotation angle (degrees) and axis.
    pub fn rotation_deg(&self) -> (f32, Vec3) {
        let (axis, angle) = glam::Quat::from_mat3(&self.rotation).to_axis_angle();
        (angle.to_degrees(), axis)
    }

    /// Where the pivot goes, without the depth bias (mm).
    pub fn shift_at_pivot(&self) -> Vec3 {
        self.rotation * self.pivot + self.translation - self.pivot
    }

    /// Follows this correction by `step` (a later round): `p'' = R2 (R1 p + T1 + b1 R1 n) + T2 + b2 R2 R1 n`.
    fn then(&mut self, step: &ScanCorrection) {
        self.translation = step.rotation * self.translation + step.translation;
        self.rotation = step.rotation * self.rotation;
        self.bias_mm += step.bias_mm;
    }
}

const LEVER_MM: f64 = 25.0;
/// Standard deviation assumed for one offset sample: a 0.75 mm cell of a scan is neither independent
/// of its neighbours nor free of hatching, so the evidence of an overlap counts far less than its
/// sample count.
const SAMPLE_SIGMA_MM: f64 = 0.15;
/// A direction of the motion (rotation scaled by [`LEVER_MM`], translation, bias) is fitted when
/// the overlap fixes it to within this much (mm); the others stay at zero.
const OBSERVED_SIGMA_MM: f64 = 0.03;
const HUBER_MM: f64 = 0.05;
/// The bias column is scaled by this in the fit: on an overlap of one facing direction a translation
/// along the normal and a bias are the same correction, and the minimum-norm solution then gives
/// the bias 90 % of it (the old equalisation was a pure bias along the normals; a rigid lift would
/// leave every other face of the scan where it is).
const BIAS_SCALE: f64 = 3.0;

/// A fitted small motion about `pivot`: first order `u(x) = omega x (x - pivot) + t + bias n`.
#[derive(Clone, Copy, Debug)]
struct Motion {
    pivot: Vec3,
    rotation: glam::Mat3,
    translation: Vec3,
    bias_mm: f32,
    omega: Vec3,
    /// RMS over the samples of the offset before, of the correction, and the offset after.
    rms_before: f32,
    rms_field: f32,
    rms_after: f32,
    /// Directions of the 7-vector (3 rotations, 3 translations, bias) the overlap fixes.
    observed: usize,
}

/// Symmetric eigen-decomposition (cyclic Jacobi) of a 7x7 matrix: eigenvalues and the eigenvectors as rows.
fn eigen7(mut a: [[f64; 7]; 7]) -> ([f64; 7], [[f64; 7]; 7]) {
    let mut v = [[0.0f64; 7]; 7];
    for (i, r) in v.iter_mut().enumerate() {
        r[i] = 1.0;
    }
    for _ in 0..60 {
        let off: f64 = (0..7).flat_map(|i| (0..7).filter(move |&j| j != i).map(move |j| (i, j))).map(|(i, j)| a[i][j] * a[i][j]).sum();
        let diag: f64 = (0..7).map(|i| a[i][i] * a[i][i]).sum();
        if off <= 1e-24 * diag.max(1e-300) {
            break;
        }
        for p in 0..6 {
            for q in p + 1..7 {
                if a[p][q] == 0.0 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = if theta == 0.0 { 1.0 } else { theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt()) };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..7 {
                    let (akp, akq) = (a[k][p], a[k][q]);
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for k in 0..7 {
                    let (apk, aqk) = (a[p][k], a[q][k]);
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for k in 0..7 {
                    let (vpk, vqk) = (v[p][k], v[q][k]);
                    v[p][k] = c * vpk - s * vqk;
                    v[q][k] = s * vpk + c * vqk;
                }
            }
        }
    }
    (std::array::from_fn(|i| a[i][i]), v)
}

/// An overlap sample in a fit: the sample, how far towards the other sheet the scan is to move
/// (1 = all the way, 0.5 = half way, the other scan moves the rest) and its weight.
type FitSample = (OffsetSample, f32, f32);

/// What [`fit_motion`] may fit: the rotation free, fixed (scaled down from an earlier fit) or off,
/// and the depth bias on or off.
#[derive(Clone, Copy, Debug)]
struct FitTerms {
    tilt: bool,
    /// A rotation (rad, scaled axis) to keep fixed instead of fitting one.
    fixed_omega: Option<Vec3>,
    bias: bool,
}

/// Fits the motion that brings `samples` (see [`FitSample`]) onto the other scans' sheets. Huber loss; only
/// the directions the overlap fixes to within [`OBSERVED_SIGMA_MM`] are fitted (truncated
/// pseudo-inverse, so a rotation about an axis the overlap does not span, a slide along a plane
/// and the like stay at zero). `None` without any such direction (and no fixed rotation).
fn fit_motion(samples: &[FitSample], terms: FitTerms) -> Option<Motion> {
    let n = samples.len();
    if n == 0 {
        return None;
    }
    let pivot = samples.iter().map(|s| s.0.p.as_dvec3()).sum::<glam::DVec3>() / n as f64;
    let fixed = terms.fixed_omega.map(|w| w.as_dvec3());
    // (jacobian, offset to remove, offset the free terms see: the fixed rotation's share removed)
    let rows: Vec<([f64; 7], f64, f64, f64)> = samples
        .iter()
        .map(|(s, f, wt)| {
            let x = s.p.as_dvec3() - pivot;
            let nn = s.n.as_dvec3();
            let xn = x.cross(nn);
            let w = xn / LEVER_MM;
            let r = if terms.tilt && fixed.is_none() { [w.x, w.y, w.z] } else { [0.0; 3] };
            let b = if terms.bias { BIAS_SCALE * nn.dot(s.own.as_dvec3()) } else { 0.0 };
            let r0 = *f as f64 * s.d as f64;
            ([r[0], r[1], r[2], nn.x, nn.y, nn.z, b], r0, r0 + fixed.map_or(0.0, |o| xn.dot(o)), *wt as f64)
        })
        .collect();
    let s2 = SAMPLE_SIGMA_MM * SAMPLE_SIGMA_MM;
    let mut theta = [0.0f64; 7];
    let mut observed = 0usize;
    for _ in 0..4 {
        let mut h = [[0.0f64; 7]; 7];
        let mut g = [0.0f64; 7];
        for (j, _, r0, wt) in &rows {
            let r = r0 + j.iter().zip(&theta).map(|(a, b)| a * b).sum::<f64>();
            let w = wt * (HUBER_MM / r.abs().max(1e-12)).min(1.0) / s2;
            for a in 0..7 {
                g[a] += w * j[a] * r0;
                for b in 0..7 {
                    h[a][b] += w * j[a] * j[b];
                }
            }
        }
        let (lam, vec) = eigen7(h);
        let limit = 1.0 / (OBSERVED_SIGMA_MM * OBSERVED_SIGMA_MM);
        theta = [0.0; 7];
        observed = 0;
        for k in 0..7 {
            if lam[k] < limit {
                continue;
            }
            observed += 1;
            let proj: f64 = (0..7).map(|a| vec[k][a] * g[a]).sum::<f64>() / lam[k];
            for a in 0..7 {
                theta[a] -= proj * vec[k][a];
            }
        }
    }
    if observed == 0 && fixed.is_none_or(|o| o == glam::DVec3::ZERO) {
        return None;
    }
    let omega = fixed.unwrap_or(glam::DVec3::new(theta[0], theta[1], theta[2]) / LEVER_MM);
    let (mut sb, mut sf, mut sa) = (0.0f64, 0.0f64, 0.0f64);
    for (j, r0, rf, _) in &rows {
        // The whole correction: the free terms plus the fixed rotation.
        let u: f64 = j.iter().zip(&theta).map(|(a, b)| a * b).sum::<f64>() + (rf - r0);
        sb += r0 * r0;
        sf += u * u;
        sa += (r0 + u) * (r0 + u);
    }
    let rot = glam::DQuat::from_scaled_axis(omega);
    let rotation = glam::Mat3::from_quat(glam::Quat::from_xyzw(rot.x as f32, rot.y as f32, rot.z as f32, rot.w as f32));
    Some(Motion {
        pivot: pivot.as_vec3(),
        rotation,
        translation: glam::DVec3::new(theta[3], theta[4], theta[5]).as_vec3(),
        bias_mm: (BIAS_SCALE * theta[6]) as f32,
        omega: omega.as_vec3(),
        rms_before: (sb / n as f64).sqrt() as f32,
        rms_field: (sf / n as f64).sqrt() as f32,
        rms_after: (sa / n as f64).sqrt() as f32,
        observed,
    })
}

impl Motion {
    /// First-order shift of the scan's surface along `n` at `p` (a point with its own normal `own`).
    fn along(&self, p: Vec3, n: Vec3, own: Vec3) -> f32 {
        n.dot(self.omega.cross(p - self.pivot)) + n.dot(self.translation) + self.bias_mm * n.dot(own)
    }

    /// Displacement of the rotation alone at `p` (mm).
    fn swing_at(&self, p: Vec3) -> f32 {
        self.omega.cross(p - self.pivot).length()
    }
}

/// The listed markers with those of corrected scans moved with their scan (their centres lie on
/// that scan's surface; a marker of no particular scan stays where it is: it sits on whichever
/// scan the sheet is averaged from, and the corrections are far below the cut radius).
pub fn correct_markers(markers: &[super::Marker], corrections: &[ScanCorrection]) -> Vec<super::Marker> {
    markers
        .iter()
        .map(|m| {
            let mut m = m.clone();
            if let Some(c) = m.scan.and_then(|s| corrections.iter().find(|c| c.scan == s)) {
                (m.center, m.normal) = c.apply(m.center, m.normal);
            }
            m
        })
        .collect()
}

/// Evens out the depth differences between overlapping scans, so that a scan that sits a tenth
/// of a millimetre above, or is tilted against, the others where they overlap does not leave steps
/// where the coverage changes from one scan to another, or a marker patch fitted to one scan
/// sitting low or high against the average.
///
/// Every scan but the anchor (`cfg.anchor`, else the lowest scan id: the reference pass, which
/// never moves) gets a small correction fitted against the other scans' sheets where they overlap
/// ([`offset_samples`]): a rotation about the overlap's centre, a translation and a depth bias along
/// its own normals ([`fit_motion`]: Huber, only the directions the overlap fixes). The correction
/// moves all of the scan's measured points, also those beyond the overlap, and turns their
/// normals; where the overlap is a plate's edge strip a tilt is not fixed and stays zero. A
/// correction with an RMS below `tolerance_mm` over the samples is not applied, one whose
/// rotation exceeds `max_tilt_deg` or whose translation or bias exceeds `max_mm` is a
/// misalignment and is left alone, and so is a scan with fewer than `min_samples` samples.
///
/// A tilt the scan would carry far beyond the overlap it was fitted on is scaled down
/// (`lever_ratio`, `lever_extra_mm`). Every round's corrections are then checked against every
/// pair of scans, also the pairs a correction was not fitted against (above all the anchor), on
/// the first round's samples: a correction that would make a pair's mean or RMS offset, or the
/// mean offset in one of its cells, worse beyond the tolerances is refitted with that pair pinned,
/// then its tilt is halved, dropped, and the scan is left alone (`pair_tolerance_mm`,
/// `cell_tolerance_mm`, `pin_pairs`; every step is reported).
///
/// A round measures all scans at once and moves each of them all the way towards the anchor (and
/// towards scans left alone), half way towards other moving scans (they move the other half); up
/// to `rounds` rounds. Returns the accumulated correction per moved scan.
///
/// A scan whose correction is refused (a misalignment, a cap, the pair check) is not simply left
/// where it was: it gets this function's own offset-only correction (`fallback_offsets`), which is
/// what keeps Make Solid from coming out worse than when only that correction was applied.
#[cfg(test)]
pub fn equalise_scan_offsets(pts: &mut [WorkPoint], cfg: &OffsetConfig) -> Vec<ScanCorrection> {
    equalise_scan_offsets_full(pts, cfg).corrections
}

/// What [`equalise_scan_offsets_full`] did.
#[derive(Clone, Debug, Default)]
pub struct OffsetOutcome {
    /// The scan the others were fitted towards (`None` with fewer than two scans).
    pub anchor: Option<u8>,
    pub corrections: Vec<ScanCorrection>,
    /// Scans left alone although they overlap another scan, with the reason (too few samples, no
    /// direction the overlap fixes, a correction beyond the caps, below the tolerance), and
    /// corrections that were limited (a tilt scaled down by the lever-arm limit, halved or dropped
    /// by the pair check): a misalignment shows here rather than being silently ignored.
    pub skipped: Vec<(u8, String)>,
    /// How well each pair of overlapping scans agrees before and after.
    pub pairs: Vec<PairOffset>,
}

/// Offsets between one pair of scans where they overlap (samples of either scan against the
/// other, signed as `a`'s surface above `b`'s; samples beyond `OffsetConfig::max_mm` left out),
/// before the equalisation and after it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PairOffset {
    pub a: u8,
    pub b: u8,
    pub samples_before: usize,
    pub mean_before_mm: f32,
    pub rms_before_mm: f32,
    pub samples_after: usize,
    pub mean_after_mm: f32,
    pub rms_after_mm: f32,
    /// Largest |mean offset| over the pair's check cells (`OffsetConfig::check_cell_mm`, at least
    /// `check_min_samples` samples): the worst local offset, before and after (mm).
    pub worst_cell_before_mm: f32,
    pub worst_cell_after_mm: f32,
}

/// The scan the others are fitted towards: `anchor` when it is among `scans`, else the first of
/// `priority` (the most trusted scan) that is, else the lowest id.
pub fn resolve_anchor(scans: &std::collections::BTreeSet<u8>, anchor: Option<u8>, priority: &[u8]) -> Option<u8> {
    anchor.filter(|a| scans.contains(a)).or_else(|| priority.iter().copied().find(|a| scans.contains(a))).or_else(|| scans.iter().next().copied())
}

/// The overlap samples of one pair of scans, all of them (`cell: false`, judged by their RMS) or
/// those in one cell of the pair check (judged by their mean).
struct CheckGroup {
    a: u8,
    b: u8,
    cell: bool,
    centre: Vec3,
    idx: Vec<u32>,
}

/// Groups the samples (those within `max_mm`) by pair of scans (`a < b`) and cell; with
/// `whole_pairs` also one group per pair.
fn check_groups(samples: &[OffsetSample], cfg: &OffsetConfig, whole_pairs: bool) -> Vec<CheckGroup> {
    use std::collections::BTreeMap;
    let mut cells: BTreeMap<(u8, u8, i32, i32, i32), Vec<u32>> = BTreeMap::new();
    let mut pairs: BTreeMap<(u8, u8), Vec<u32>> = BTreeMap::new();
    let size = cfg.check_cell_mm.max(1.0);
    for (i, s) in samples.iter().enumerate() {
        if s.d.abs() > cfg.max_mm || s.scan == s.other {
            continue;
        }
        let k = (s.p / size).floor().as_ivec3();
        let (a, b) = (s.scan.min(s.other), s.scan.max(s.other));
        cells.entry((a, b, k.x, k.y, k.z)).or_default().push(i as u32);
        if whole_pairs {
            pairs.entry((a, b)).or_default().push(i as u32);
        }
    }
    let min = cfg.check_min_samples.max(1);
    let centre = |idx: &[u32]| idx.iter().map(|&i| samples[i as usize].p).sum::<Vec3>() / idx.len() as f32;
    let whole = pairs.into_iter().filter(|(_, v)| v.len() >= min).map(|((a, b), idx)| CheckGroup { a, b, cell: false, centre: centre(&idx), idx });
    whole.chain(cells.into_iter().filter(|(_, v)| v.len() >= min).map(|((a, b, ..), idx)| CheckGroup { a, b, cell: true, centre: centre(&idx), idx })).collect()
}

/// A sample's offset signed as its pair's `a` above `b`, before and with the scans moved by the
/// motions listed per scan (applied one after the other; first order, at the sample's place).
fn signed_offset(s: &OffsetSample, a: u8, motions: &std::collections::BTreeMap<u8, Vec<Motion>>) -> (f32, f32) {
    let shift = |k: u8, own: Vec3| motions.get(&k).map_or(0.0, |ms| ms.iter().map(|m| m.along(s.p, s.n, own)).sum::<f32>());
    let sign = if s.scan == a { 1.0 } else { -1.0 };
    (sign * s.d, sign * (s.d + shift(s.scan, s.own) - shift(s.other, s.n)))
}

/// What the pair check measures on a group.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Metric {
    /// |mean offset| of a cell.
    CellMean,
    /// |mean offset| of a whole pair.
    PairMean,
    /// RMS offset of a whole pair.
    PairRms,
}

/// A group of a pair whose offset the corrections would make worse.
struct Violation {
    a: u8,
    b: u8,
    metric: Metric,
    centre: Vec3,
    before: f32,
    after: f32,
    /// Mean |shift| the candidate corrections give each scan of the pair over the group.
    move_a: f32,
    move_b: f32,
}

/// The group the candidate corrections `cand` (on top of the corrections `applied` in earlier
/// rounds) would make worst beyond its tolerance, if any. A group is judged against its offset
/// before the first round, and only as far as the candidates make it worse than the earlier
/// rounds left it. With `cells: false` only the whole pairs are judged.
fn worst_violation(
    groups: &[CheckGroup],
    samples: &[OffsetSample],
    applied: &std::collections::BTreeMap<u8, Vec<Motion>>,
    cand: &std::collections::BTreeMap<u8, Motion>,
    cfg: &OffsetConfig,
    cells: bool,
) -> Option<Violation> {
    let mut with = applied.clone();
    for (&s, m) in cand {
        with.entry(s).or_default().push(*m);
    }
    let mut worst: Option<(f32, Violation)> = None;
    for g in groups {
        if !cand.contains_key(&g.a) && !cand.contains_key(&g.b) {
            continue;
        }
        if g.cell && !cells {
            continue;
        }
        let (mut b0, mut b1, mut b2, mut ma, mut mb) = (Vec::new(), Vec::new(), Vec::new(), 0.0f64, 0.0f64);
        for &i in &g.idx {
            let s = &samples[i as usize];
            let (before, prior) = signed_offset(s, g.a, applied);
            b0.push(before);
            b1.push(prior);
            b2.push(signed_offset(s, g.a, &with).1);
            let shift = |k: u8| cand.get(&k).map_or(0.0, |m| m.along(s.p, s.n, if k == s.scan { s.own } else { s.n }).abs() as f64);
            ma += shift(g.a);
            mb += shift(g.b);
        }
        let n = g.idx.len() as f32;
        let mean = |v: &[f32]| (v.iter().sum::<f32>() / n).abs();
        let rms = |v: &[f32]| (v.iter().map(|x| x * x).sum::<f32>() / n).sqrt();
        // A cell by its mean, a whole pair by its mean and its RMS.
        let tests: &[(Metric, fn(&OffsetConfig) -> f32)] = if g.cell { &[(Metric::CellMean, |c| c.cell_tolerance_mm)] } else { &[(Metric::PairMean, |c| c.pair_tolerance_mm), (Metric::PairRms, |c| c.pair_tolerance_mm)] };
        for &(metric, tol) in tests {
            let tol = tol(cfg);
            if tol <= 0.0 {
                continue;
            }
            let f = |v: &[f32]| if metric == Metric::PairRms { rms(v) } else { mean(v) };
            let (before, prior, after) = (f(&b0), f(&b1), f(&b2));
            let excess = after - (before + tol).max(prior + 1e-4);
            if excess > 0.0 && worst.as_ref().is_none_or(|w| excess > w.0) {
                let n = n as f64;
                worst = Some((excess, Violation { a: g.a, b: g.b, metric, centre: g.centre, before, after, move_a: (ma / n) as f32, move_b: (mb / n) as f32 }));
            }
        }
    }
    worst.map(|w| w.1)
}

/// Per pair of scans: (samples, mean, RMS, worst cell |mean|) of the signed offsets.
fn pair_stats(samples: &[OffsetSample], cfg: &OffsetConfig) -> std::collections::BTreeMap<(u8, u8), (usize, f32, f32, f32)> {
    let none: std::collections::BTreeMap<u8, Vec<Motion>> = std::collections::BTreeMap::new();
    let mut acc: std::collections::BTreeMap<(u8, u8), (usize, f64, f64, f32)> = std::collections::BTreeMap::new();
    for s in samples.iter().filter(|s| s.d.abs() <= cfg.max_mm && s.scan != s.other) {
        let a = s.scan.min(s.other);
        let v = signed_offset(s, a, &none).0 as f64;
        let e = acc.entry((a, s.scan.max(s.other))).or_default();
        e.0 += 1;
        e.1 += v;
        e.2 += v * v;
    }
    for c in check_groups(samples, cfg, false) {
        let m = c.idx.iter().map(|&i| signed_offset(&samples[i as usize], c.a, &none).0).sum::<f32>() / c.idx.len() as f32;
        if let Some(e) = acc.get_mut(&(c.a, c.b)) {
            e.3 = e.3.max(m.abs());
        }
    }
    acc.into_iter().map(|(k, (n, s, q, w))| (k, (n, (s / n as f64) as f32, (q / n as f64).sqrt() as f32, w))).collect()
}

/// A scan's candidate correction and the samples it was fitted on.
type Cand = (Motion, Vec<FitSample>);

/// How far a scan's correction is limited (kept over the rounds; only ever lowered).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Level {
    Full,
    HalfTilt,
    NoTilt,
    Skip,
}

impl Level {
    fn lower(self, tilt: bool) -> Self {
        match self {
            Level::Full if tilt => Level::HalfTilt,
            Level::HalfTilt => Level::NoTilt,
            _ => Level::Skip,
        }
    }

    fn action(self) -> &'static str {
        match self {
            Level::Full => "kept",
            Level::HalfTilt => "tilt halved",
            Level::NoTilt => "tilt dropped",
            Level::Skip => "left alone",
        }
    }
}

/// Fits scan `mine`'s correction at `level`; `reach` are the scan's measured points (for the
/// lever-arm limit). Returns the motion and, when the lever-arm limit scaled the tilt down, why.
fn fit_at(level: Level, mine: &[FitSample], cfg: &OffsetConfig, reach: &[Vec3]) -> Option<(Motion, Option<String>)> {
    let terms = FitTerms { tilt: cfg.tilt, fixed_omega: None, bias: cfg.bias };
    match level {
        Level::Skip => None,
        Level::NoTilt => fit_motion(mine, FitTerms { tilt: false, ..terms }).map(|m| (m, None)),
        Level::Full | Level::HalfTilt => {
            let m = fit_motion(mine, terms)?;
            // The lever-arm limit's scale, then halved at `HalfTilt`.
            let half = if level == Level::HalfTilt { 0.5 } else { 1.0 };
            let mut scale = 1.0f32;
            let mut note = None;
            // A rotation beyond the cap is a misalignment (the caller says so), not scaled down.
            if m.omega.length().to_degrees() > cfg.max_tilt_deg {
                return Some((m, None));
            }
            if m.omega != Vec3::ZERO {
                // How far the rotation moves the overlap it was fitted on (90th percentile) and the
                // scan's farthest point.
                let mut inside: Vec<f32> = mine.iter().map(|x| m.swing_at(x.0.p)).collect();
                let k = (inside.len() * 9 / 10).min(inside.len() - 1);
                let d_in = *inside.select_nth_unstable_by(k, |a, b| a.total_cmp(b)).1;
                let far = reach.iter().map(|&p| m.swing_at(p)).fold(0.0f32, f32::max);
                if far > cfg.lever_ratio * d_in && far - d_in > 1e-6 {
                    let k = cfg.lever_extra_mm / (far - d_in);
                    if k < 1.0 {
                        note = Some(format!(
                            "the correction would carry a tilt that moves its overlap by {d_in:.3} mm out to {far:.3} mm at the scan's far points (lever limit {} x, {} mm beyond): tilt scaled to {:.0} %",
                            cfg.lever_ratio,
                            cfg.lever_extra_mm,
                            100.0 * k
                        ));
                        scale = k;
                    }
                }
            }
            scale *= half;
            if scale >= 1.0 {
                return Some((m, note));
            }
            fit_motion(mine, FitTerms { fixed_omega: Some(m.omega * scale), ..terms }).map(|m| (m, note))
        }
    }
}

/// Applies `m` to scan `s`'s measured points and adds it to `corrections` (onto an earlier
/// correction of the same scan if there is one); returns the mean shift along the points' normals
/// (mm).
fn apply_step(pts: &mut [WorkPoint], s: u8, m: &Motion, samples: usize, corrections: &mut Vec<ScanCorrection>) -> f32 {
    let step = ScanCorrection::first(s, m, samples);
    let (mut shift, mut k) = (0.0f64, 0usize);
    for p in pts.iter_mut().filter(|p| p.scan == s && p.kind == PointKind::Measured) {
        let (q, n) = step.apply(p.p, p.n);
        shift += (q - p.p).dot(p.n) as f64;
        k += 1;
        p.p = q;
        p.n = n;
    }
    let mean = (shift / k.max(1) as f64) as f32;
    match corrections.iter_mut().find(|c| c.scan == s) {
        Some(c) => {
            c.then(&step);
            c.mean_shift_mm += mean;
        }
        None => corrections.push(ScanCorrection { mean_shift_mm: mean, ..step }),
    }
    mean
}

/// Whether a skip entry means that the scan's fitted correction was *refused* (rather than that
/// there was nothing to correct): a misalignment, a cap or the pair check ("the correction would
/// ..."), or a motion none of whose directions the overlap fixes. One place for the wording, so
/// [`fallback_offsets`] cannot silently stop matching a refusal message.
fn is_refusal(why: &str) -> bool {
    why.starts_with("misalignment")
        || why.starts_with("the correction would")
        || why.starts_with("no direction of the motion")
}

/// Median of `v` (sorted in place; 0 for an empty slice).
fn median_of(v: &mut [f32]) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let m = v.len() / 2;
    v.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
    v[m]
}

/// The old offset-only equalisation ([`equalise_scan_offsets`] on `main`) for the scans whose full
/// correction was refused: the median offset along the scan's normals against the scans it
/// overlaps, one scan at a time, the scan with the most partners first (then the fewest points,
/// then the largest offset), and a moved scan a fixed reference for the rest.
///
/// It takes `main`'s selection as it is: the pair and pooled medians over *all* the scan's samples,
/// a pair whose median is beyond `max_mm` not a partner, and a scan that sits on one side of every
/// scan it overlaps. It differs from that rule in three ways: the anchor never moves; every pair is
/// checked after the move (`fallback_check`: a shift that would take a whole pair beyond the pair
/// check's tolerances is not applied, and said so); and a scan whose shift the pair check declines
/// is tried once and not again (it stays a reference), so a decline does not use up another scan's
/// turn. `main` applied at most four shifts (its loop's bound); this applies at most one per
/// refused scan. Applying it is what keeps a solid from coming out worse than the old rule's when
/// the full correction is a misalignment: the depth bias of a pass is still taken out, the tilt is
/// not.
fn fallback_offsets(
    pts: &mut [WorkPoint],
    cfg: &OffsetConfig,
    refused: &std::collections::BTreeSet<u8>,
    first: &[OffsetSample],
    groups: &[CheckGroup],
    applied: &std::collections::BTreeMap<u8, Vec<Motion>>,
    out: &mut OffsetOutcome,
) {
    use std::collections::{BTreeMap, BTreeSet};
    // The shift is a depth bias, so `bias: false` ("rigid only") leaves the scan alone as well.
    if !cfg.fallback_offset || !cfg.bias || refused.is_empty() {
        return;
    }
    let counts: BTreeMap<u8, usize> = pts.iter().filter(|p| p.kind == PointKind::Measured).fold(BTreeMap::new(), |mut m, p| {
        *m.entry(p.scan).or_default() += 1;
        m
    });
    // A scan is a reference from the moment it has a correction (the fit rounds' or a fallback's);
    // `tried` holds the refused scans that have had their one attempt at a fallback shift.
    let mut moved: BTreeSet<u8> = out.corrections.iter().map(|c| c.scan).collect();
    let mut tried: BTreeSet<u8> = moved.clone();
    let mut applied = applied.clone();
    for _ in 0..refused.len() {
        let samples = offset_samples(pts);
        let mut by_pair: BTreeMap<(u8, u8), Vec<f32>> = BTreeMap::new();
        let mut by_scan: BTreeMap<u8, Vec<f32>> = BTreeMap::new();
        for s in samples.iter().filter(|s| s.scan != s.other) {
            by_pair.entry((s.scan, s.other)).or_default().push(s.d);
            by_scan.entry(s.scan).or_default().push(s.d);
        }
        // `main`'s rule: medians over all samples, and a pair whose median is beyond `max_mm` is
        // another sheet or a misalignment, not a bias, so it is no partner.
        let pair_med: BTreeMap<(u8, u8), (f32, usize)> = by_pair
            .into_iter()
            .filter(|(_, v)| v.len() >= cfg.min_samples)
            .map(|(k, mut v)| (k, (median_of(&mut v), v.len())))
            .filter(|(_, (m, _))| m.abs() <= cfg.max_mm)
            .collect();
        let pool_med: BTreeMap<u8, f32> = by_scan.into_iter().map(|(k, mut v)| (k, median_of(&mut v))).collect();
        // A scan moves when it sits on one side of *every* scan it overlaps (by more than the
        // tolerance), not when it lies between two of them.
        let pick = refused
            .iter()
            .copied()
            .filter(|s| !tried.contains(s))
            .filter_map(|s| {
                let mine: Vec<&(f32, usize)> = pair_med.iter().filter(|(k, _)| k.0 == s).map(|(_, v)| v).collect();
                if mine.is_empty() || pair_med.keys().filter(|k| k.0 == s).all(|k| moved.contains(&k.1)) {
                    return None;
                }
                let sign = mine[0].0.signum();
                if !mine.iter().all(|v| v.0.abs() > cfg.tolerance_mm && v.0.signum() == sign) {
                    return None;
                }
                let off = *pool_med.get(&s)?;
                (off.abs() > cfg.tolerance_mm && off.abs() <= cfg.max_mm).then_some((s, mine.len(), off))
            })
            .max_by(|a, b| a.1.cmp(&b.1).then(counts.get(&b.0).cmp(&counts.get(&a.0))).then(a.2.abs().total_cmp(&b.2.abs())));
        let Some((s, _, off)) = pick else { break };
        // The old shift: every measured point moved `off` back along its own normal. Its RMS
        // before and after over all the scan's samples, for the report.
        let own: Vec<f32> = samples.iter().filter(|x| x.scan == s).map(|x| x.d).collect();
        let ms = |f: &dyn Fn(f32) -> f64| (own.iter().map(|&d| f(d).powi(2)).sum::<f64>() / own.len().max(1) as f64).sqrt() as f32;
        let (rms_before, rms_after) = (ms(&|d| d as f64), ms(&|d| (d - off) as f64));
        let m = Motion {
            pivot: Vec3::ZERO,
            rotation: glam::Mat3::IDENTITY,
            translation: Vec3::ZERO,
            bias_mm: -off,
            omega: Vec3::ZERO,
            rms_before,
            rms_field: off.abs(),
            rms_after,
            observed: 1,
        };
        // The shift is a constant along the scan's normals: it cannot open a junction the way a
        // far-carried tilt does, and what it does to the pairs is judged over the whole pairs (a
        // cell may move the other way where the scan is locally already in place, as it does on
        // the real scans).
        if let Some(v) = cfg.fallback_check.then(|| worst_violation(groups, first, &applied, &BTreeMap::from([(s, m)]), cfg, false)).flatten() {
            let other = if v.a == s { v.b } else { v.a };
            let what = if v.metric == Metric::PairRms { "the RMS offset" } else { "the mean offset" };
            out.skipped.push((s, format!(
                "the offset-only correction of {:.3} mm would take {what} to scan {other} over their overlap (centre ({:.0}, {:.0}, {:.0})) from {:.3} to {:.3} mm (limit +{:.2} mm): left alone",
                -off, v.centre.x, v.centre.y, v.centre.z, v.before, v.after, cfg.pair_tolerance_mm
            )));
            tried.insert(s);
            continue;
        }
        // What the shift does locally, for the report line: a cell may move the other way where the
        // scan is already in place (a constant shift trades regions); the whole pairs are what the
        // gate judged.
        let mut with = applied.clone();
        with.entry(s).or_default().push(m);
        let (mut cells_worse, mut worst_cell) = (0usize, (0.0f32, Vec3::ZERO));
        for g in groups.iter().filter(|g| g.cell && (g.a == s || g.b == s)) {
            let (mut b0, mut b2) = (Vec::new(), Vec::new());
            for &i in &g.idx {
                let x = &first[i as usize];
                b0.push(signed_offset(x, g.a, &applied).0);
                b2.push(signed_offset(x, g.a, &with).1);
            }
            let n = g.idx.len() as f32;
            let (m0, m2) = ((b0.iter().sum::<f32>() / n).abs(), (b2.iter().sum::<f32>() / n).abs());
            if m2 - m0 > cfg.cell_tolerance_mm {
                cells_worse += 1;
                if m2 - m0 > worst_cell.0 {
                    worst_cell = (m2 - m0, g.centre);
                }
            }
        }
        let local = if cells_worse > 0 {
            format!(" (it takes the local offset in {cells_worse} cells up by up to {:.2} mm near ({:.0}, {:.0}, {:.0}), where the scan is already in place)", worst_cell.0, worst_cell.1.x, worst_cell.1.y, worst_cell.1.z)
        } else {
            String::new()
        };
        let n = own.len();
        let mean = apply_step(pts, s, &m, n, &mut out.corrections);
        applied.entry(s).or_default().push(m);
        moved.insert(s);
        tried.insert(s);
        out.skipped.push((s, format!("no full correction was kept (see above): the median offset of {mean:.3} mm along its normals was applied instead (the offset-only rule){local}")));
    }
}

/// [`equalise_scan_offsets`] with the anchor used, the scans it left alone or limited, the
/// offset-only fallback of the refused ones (`fallback_offsets`) and the pair offsets reported.
pub fn equalise_scan_offsets_full(pts: &mut [WorkPoint], cfg: &OffsetConfig) -> OffsetOutcome {
    use std::collections::{BTreeMap, BTreeSet};
    let scans: BTreeSet<u8> = pts.iter().filter(|p| p.kind == PointKind::Measured).map(|p| p.scan).collect();
    if scans.len() < 2 {
        return OffsetOutcome::default();
    }
    let anchor = resolve_anchor(&scans, cfg.anchor, &[]).unwrap();
    let mut out = OffsetOutcome { anchor: Some(anchor), ..Default::default() };
    // Displacement bound accumulated per scan over the rounds.
    let mut bound: BTreeMap<u8, f32> = BTreeMap::new();
    let mut level: BTreeMap<u8, Level> = scans.iter().map(|&s| (s, Level::Full)).collect();
    // Pairs the pair check pinned, per scan (kept over the rounds).
    let mut pinned: BTreeMap<u8, BTreeSet<u8>> = BTreeMap::new();
    let skip = |out: &mut OffsetOutcome, s: u8, why: String| {
        if !out.skipped.iter().any(|k| k.0 == s && k.1 == why) {
            out.skipped.push((s, why));
        }
    };
    let mut first_stats = BTreeMap::new();
    // The first round's samples and check groups (the pair check judges every round against them)
    // and the corrections applied so far.
    let mut first: Vec<OffsetSample> = Vec::new();
    let mut groups: Vec<CheckGroup> = Vec::new();
    let mut applied: BTreeMap<u8, Vec<Motion>> = BTreeMap::new();
    for round in 0..cfg.rounds.max(1) {
        let samples = offset_samples(pts);
        if round == 0 {
            first_stats = pair_stats(&samples, cfg);
            groups = check_groups(&samples, cfg, true);
            first = samples.clone();
        }
        // The first round has to matter; later rounds only finish what it left.
        let limit = if round == 0 { cfg.tolerance_mm } else { 0.25 * cfg.tolerance_mm };
        // Fits scan s at its level and applies the caps; Err(reason) when it is not applied
        // (None: below the tolerance in a later round, nothing to say).
        let admit = |s: u8, lv: Level, mine: &[FitSample], reach: &[Vec3], bound: &BTreeMap<u8, f32>| -> Result<(Motion, Option<String>), Option<String>> {
            let Some((m, note)) = fit_at(lv, mine, cfg, reach) else {
                return Err((lv != Level::Skip).then(|| "no direction of the motion is fixed by the overlap".to_string()));
            };
            let (deg, t, b) = (m.omega.length().to_degrees(), m.translation.length(), m.bias_mm.abs());
            if deg > cfg.max_tilt_deg || t > cfg.max_mm || b > cfg.max_mm {
                // Where the translation points says whether it is the depth bias over the overlap's
                // normal directions (along them) or a rigid shift of the scan (across them).
                let n_mean = mine.iter().map(|x| x.0.n).sum::<Vec3>().normalize_or_zero();
                let along = m.translation.dot(n_mean);
                let across = (m.translation - n_mean * along).length();
                return Err(Some(format!(
                    "misalignment, not a bias: fitted {deg:.2} deg, translation {t:.2} mm ({along:.2} mm along the overlap's normals, {across:.2} mm across them), bias {b:.2} mm (limits {} deg, {} mm)",
                    cfg.max_tilt_deg, cfg.max_mm
                )));
            }
            // The rotation is extrapolated to the scan's farthest point from the overlap centre.
            let swing = reach.iter().map(|&p| m.swing_at(p)).fold(0.0f32, f32::max) + t + b;
            let total = bound.get(&s).copied().unwrap_or(0.0) + swing;
            if total > cfg.max_displacement_mm {
                return Err(Some(format!("the correction would move the scan's far points by {total:.2} mm (limit {} mm)", cfg.max_displacement_mm)));
            }
            if m.rms_field < limit {
                // A tilt the lever-arm limit scaled down says so (it is why so little is left).
                return Err(match (round, note) {
                    (_, Some(note)) => Some(format!("{note}; the rest, {:.3} mm RMS, is below {} mm", m.rms_field, limit)),
                    (0, None) => Some(format!("correction of {:.3} mm RMS is below {} mm", m.rms_field, cfg.tolerance_mm)),
                    _ => None,
                });
            }
            Ok((m, note))
        };
        // The scans that do not move this round (the anchor never does): `idle`, the scans left alone
        // and those without a correction (too little overlap, below the tolerance, refused).
        // Scan s's samples: all the way towards the anchor and towards a scan that does not move,
        // half way towards another moving scan (it moves the other half). A pair the pair check
        // pinned also brings the other scan's samples against s, and weighs as much as the rest.
        let fit_samples = |s: u8, idle: &BTreeSet<u8>, pinned: &BTreeMap<u8, BTreeSet<u8>>| -> (Vec<FitSample>, usize) {
            let target = |o: u8| if o == anchor || idle.contains(&o) { 1.0 } else { 0.5 };
            let mut v: Vec<FitSample> = samples.iter().filter(|x| x.scan == s && x.d.abs() <= cfg.max_mm).map(|x| (*x, target(x.other), 1.0)).collect();
            let own = v.len();
            let Some(pins) = pinned.get(&s).filter(|p| !p.is_empty()) else { return (v, own) };
            v.extend(samples.iter().filter(|x| pins.contains(&x.scan) && x.other == s && x.d.abs() <= cfg.max_mm).map(|x| (OffsetSample { scan: s, other: x.scan, p: x.p, n: x.n, own: x.n, d: -x.d }, target(x.scan), 1.0)));
            let n_pin = v.iter().filter(|x| pins.contains(&x.0.other)).count();
            if n_pin > 0 {
                let w = ((v.len() - n_pin) as f32 / n_pin as f32).clamp(1.0, 100.0);
                for x in v.iter_mut().filter(|x| pins.contains(&x.0.other)) {
                    x.2 = w;
                }
            }
            (v, own)
        };
        // The scans' measured points (for the lever-arm limit), once per round.
        let reach: BTreeMap<u8, Vec<Vec3>> = scans.iter().map(|&s| (s, pts.iter().filter(|p| p.scan == s && p.kind == PointKind::Measured).map(|p| p.p).collect())).collect();
        // Scan s's candidate correction at its level, with what to say about it.
        let fit_one = |s: u8, idle: &BTreeSet<u8>, level: &BTreeMap<u8, Level>, pinned: &BTreeMap<u8, BTreeSet<u8>>, bound: &BTreeMap<u8, f32>| -> (Option<Cand>, Vec<String>) {
            let (mine, own) = fit_samples(s, idle, pinned);
            if own < cfg.min_samples {
                let note = (round == 0 && own > 0).then(|| format!("{own} overlap samples, {} needed", cfg.min_samples));
                return (None, note.into_iter().collect());
            }
            match admit(s, level[&s], &mine, &reach[&s], bound) {
                Ok((m, note)) => (Some((m, mine)), note.into_iter().collect()),
                Err(why) => (None, why.into_iter().collect()),
            }
        };
        let others: Vec<u8> = scans.iter().copied().filter(|&s| s != anchor).collect();
        let mut idle: BTreeSet<u8> = scans.iter().copied().filter(|s| level[s] == Level::Skip).collect();
        let mut cand: BTreeMap<u8, Cand> = BTreeMap::new();
        let mut notes: Vec<(u8, String)> = Vec::new();
        // Fitted against the others as they will move; a scan that turns out not to move changes
        // what its neighbours are fitted against, so again (a few times at most).
        for _ in 0..3 {
            cand.clear();
            notes.clear();
            for &s in others.iter().filter(|s| level[s] != Level::Skip) {
                let (c, n) = fit_one(s, &idle, &level, &pinned, &bound);
                notes.extend(n.into_iter().map(|n| (s, n)));
                cand.extend(c.map(|c| (s, c)));
            }
            let now: BTreeSet<u8> = others.iter().copied().filter(|s| !cand.contains_key(s)).collect();
            if now == idle {
                break;
            }
            idle = now;
        }
        for (s, n) in notes {
            skip(&mut out, s, n);
        }
        // Pair check: no pair of scans, fitted against each other or not, may get worse locally.
        if (cfg.pair_tolerance_mm > 0.0 || cfg.cell_tolerance_mm > 0.0) && !cand.is_empty() {
            // Every step lowers a scan's level or adds a pin; a scan has at most (n - 2) pins and
            // 3 level steps. Beyond that the scan in question is left alone (`forced`).
            let n = scans.len();
            let steps = (n - 1) * (n + 2);
            for step in 0..steps + n {
                let motions: BTreeMap<u8, Motion> = cand.iter().map(|(&s, c)| (s, c.0)).collect();
                let Some(v) = worst_violation(&groups, &first, &applied, &motions, cfg, true) else { break };
                let forced = step >= steps;
                // Blame the scan that is moved and was not fitted against this pair: the one that is
                // not the anchor, else the one that is moved, else the one that moves more here.
                let blame = if v.a == anchor || !cand.contains_key(&v.a) {
                    v.b
                } else if v.b == anchor || !cand.contains_key(&v.b) {
                    v.a
                } else if v.move_a >= v.move_b {
                    v.a
                } else {
                    v.b
                };
                let other = if blame == v.a { v.b } else { v.a };
                // First refit with that pair pinned (weighted up), then halve the tilt, drop it, and
                // leave the scan alone. Without a fitted tilt there is nothing to halve or drop.
                let pins = pinned.entry(blame).or_default();
                let lv = if forced {
                    Level::Skip
                } else if cfg.pin_pairs && pins.insert(other) {
                    level[&blame]
                } else if cand[&blame].0.omega == Vec3::ZERO {
                    Level::Skip
                } else {
                    level[&blame].lower(cfg.tilt)
                };
                let action = if forced {
                    "left alone (the check's steps are used up)"
                } else if lv == level[&blame] {
                    "refitted with that pair weighted up"
                } else if lv == Level::Skip && applied.contains_key(&blame) {
                    "no further correction"
                } else {
                    lv.action()
                };
                level.insert(blame, lv);
                let (c, tol) = (v.centre, if v.metric == Metric::CellMean { cfg.cell_tolerance_mm } else { cfg.pair_tolerance_mm });
                let what = match v.metric {
                    Metric::CellMean => format!("the mean offset to scan {other} near ({:.0}, {:.0}, {:.0})", c.x, c.y, c.z),
                    Metric::PairMean => format!("the mean offset to scan {other} over their overlap (centre ({:.0}, {:.0}, {:.0}))", c.x, c.y, c.z),
                    Metric::PairRms => format!("the RMS offset to scan {other} over their overlap (centre ({:.0}, {:.0}, {:.0}))", c.x, c.y, c.z),
                };
                skip(&mut out, blame, format!("the correction would take {what} from {:.3} to {:.3} mm (limit +{tol} mm): {action}", v.before, v.after));
                cand.remove(&blame);
                let (c, n) = fit_one(blame, &idle, &level, &pinned, &bound);
                for n in n.into_iter().filter(|_| lv != Level::Skip) {
                    skip(&mut out, blame, n);
                }
                cand.extend(c.map(|c| (blame, c)));
                // A scan that no longer moves is a fixed target for the others now: they were fitted
                // half way towards it. Refit them (one that is refused then is fixed in turn).
                let mut changed = !cand.contains_key(&blame) && idle.insert(blame);
                while changed {
                    changed = false;
                    for t in cand.keys().copied().collect::<Vec<_>>() {
                        let (c, n) = fit_one(t, &idle, &level, &pinned, &bound);
                        for n in n {
                            skip(&mut out, t, n);
                        }
                        match c {
                            Some(c) => {
                                cand.insert(t, c);
                            }
                            None => {
                                cand.remove(&t);
                                changed |= idle.insert(t);
                            }
                        }
                    }
                }
            }
        }
        if cand.is_empty() {
            break;
        }
        for (s, (m, mine)) in cand {
            let swing = reach[&s].iter().map(|&p| m.swing_at(p)).fold(0.0f32, f32::max) + m.translation.length() + m.bias_mm.abs();
            *bound.entry(s).or_default() += swing;
            applied.entry(s).or_default().push(m);
            apply_step(pts, s, &m, mine.len(), &mut out.corrections);
        }
    }
    // A scan that was corrected is not "left alone" for a first-round reason.
    let done: Vec<u8> = out.corrections.iter().map(|c| c.scan).collect();
    out.skipped.retain(|(s, why)| !done.contains(s) || is_refusal(why));
    // A scan whose full correction was refused gets the old offset-only shift instead (`fallback_offsets`).
    let refused: BTreeSet<u8> = out
        .skipped
        .iter()
        .filter(|(s, why)| !done.contains(s) && *s != anchor && is_refusal(why))
        .map(|(s, _)| *s)
        .collect();
    fallback_offsets(pts, cfg, &refused, &first, &groups, &applied, &mut out);
    let last_stats = if out.corrections.is_empty() { first_stats.clone() } else { pair_stats(&offset_samples(pts), cfg) };
    let keys: std::collections::BTreeSet<(u8, u8)> = first_stats.keys().chain(last_stats.keys()).copied().collect();
    out.pairs = keys
        .into_iter()
        .map(|(a, b)| {
            let f = first_stats.get(&(a, b)).copied().unwrap_or((0, 0.0, 0.0, 0.0));
            let l = last_stats.get(&(a, b)).copied().unwrap_or((0, 0.0, 0.0, 0.0));
            PairOffset { a, b, samples_before: f.0, mean_before_mm: f.1, rms_before_mm: f.2, worst_cell_before_mm: f.3, samples_after: l.0, mean_after_mm: l.1, rms_after_mm: l.2, worst_cell_after_mm: l.3 }
        })
        .collect();
    out
}

/// Drops a scan's points where another scan covers the same sheet much more smoothly: the grazing
/// fringe an inside scan catches of the outer face, streaked along its laser lines, where the
/// outside scan sees that face head on. Per point, the roughness of its own scan around it (RMS
/// distance of the same-scan, same-facing points within `radius` from their plane); a point goes
/// when its roughness is above `floor_mm` and at least 6 same-facing points of one other scan lie
/// within `radius` and 0.6 mm of its tangent plane whose median roughness is at most `ratio` times
/// its own. Overlaps of similar quality are kept and averaged by the solve.
pub fn drop_rough_layers(pts: &mut Vec<WorkPoint>, radius: f32, ratio: f32, floor_mm: f32) -> usize {
    let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    let grid = PointGrid::new(&pos, radius.max(0.25));
    let rough: Vec<f32> = (0..pts.len())
        .into_par_iter()
        .map(|i| {
            let p = &pts[i];
            if p.kind != PointKind::Measured {
                return f32::NAN;
            }
            let (mut c, mut nm, mut k) = (Vec3::ZERO, Vec3::ZERO, 0usize);
            let mut nb: [Vec3; 96] = [Vec3::ZERO; 96];
            grid.for_each_within(&pos, p.p, radius, |j, _| {
                let q = &pts[j as usize];
                if q.scan == p.scan && q.kind == PointKind::Measured && q.n.dot(p.n) > 0.7 {
                    c += q.p;
                    nm += q.n;
                    if k < 96 {
                        nb[k] = q.p;
                    }
                    k += 1;
                }
            });
            if k < 8 {
                return f32::NAN;
            }
            let (c, nm) = (c / k as f32, nm.normalize_or_zero());
            let m = k.min(96);
            (nb[..m].iter().map(|q| (*q - c).dot(nm).powi(2)).sum::<f32>() / m as f32).sqrt()
        })
        .collect();
    let drop: Vec<bool> = (0..pts.len())
        .into_par_iter()
        .map(|i| {
            let p = &pts[i];
            let own = rough[i];
            if !(own > floor_mm) {
                return false;
            }
            // Per other scan: roughness values of its points on this sheet here.
            let mut others: Vec<(u8, f32)> = Vec::new();
            grid.for_each_within(&pos, p.p, radius, |j, _| {
                let q = &pts[j as usize];
                if q.scan != p.scan && q.kind == PointKind::Measured && q.n.dot(p.n) > 0.7 && (q.p - p.p).dot(p.n).abs() < 0.6 && rough[j as usize].is_finite() {
                    others.push((q.scan, rough[j as usize]));
                }
            });
            others.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
            others.chunk_by(|a, b| a.0 == b.0).any(|g| g.len() >= 6 && g[g.len() / 2].1 <= ratio * own)
        })
        .collect();
    let before = pts.len();
    let mut k = 0usize;
    pts.retain(|_| {
        let r = !drop[k];
        k += 1;
        r
    });
    before - pts.len()
}

/// Area per point: π R² divided by the number of same-facing points within R (points of
/// overlapping passes share the area, so the passes are averaged rather than summed).
pub fn area_weights(pts: &mut [WorkPoint], radius: f32) {
    let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    let normals: Vec<Vec3> = pts.iter().map(|p| p.n).collect();
    let grid = PointGrid::new(&pos, radius);
    let disc = std::f32::consts::PI * radius * radius;
    let r2 = radius * radius;
    let areas: Vec<f32> = (0..pts.len())
        .into_par_iter()
        .map(|i| {
            let (p, n) = (pos[i], normals[i]);
            let mut w = 0f32;
            grid.for_each_near(p, radius, |j| {
                let d2 = pos[j as usize].distance_squared(p);
                if d2 <= r2 && normals[j as usize].dot(n) > 0.5 {
                    // Smooth falloff so the count does not jump with quantised coordinates.
                    w += 1.0 - 0.5 * d2 / r2;
                }
            });
            // The kernel integrates to 0.75 of the disc over a uniform sampling.
            (0.75 * disc / w.max(1.0)).min(disc)
        })
        .collect();
    for (p, a) in pts.iter_mut().zip(areas) {
        p.area = a;
    }
}
