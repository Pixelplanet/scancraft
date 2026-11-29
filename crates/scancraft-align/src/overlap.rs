//! Check Overlap: how well placed passes agree where they cover the same surface
//! (`docs/architecture/clean-step.md` P5, library part).
//!
//! For every point of a pass, the *signed offset* to the other passes' surface: the mean of
//! `n_q . (p - q)` over the neighbours `q` of the other pass within [`OverlapConfig::gate_mm`]
//! that face the same way (normals within [`OverlapConfig::min_normal_cos`]). Positive: the point
//! lies in front of the other pass's surface (outside it, along its normal); negative: behind it.
//!
//! - [`check_overlap`]: per pair of passes (`pass` against `against`, `against < pass`) the
//!   median offset of `pass`'s surface over `against`'s, and the offset field fitted by a plane
//!   **per facing group**: samples are grouped by the direction their surface faces first
//!   (top and bottom of a plate, the outside and the inside of a shell), and each group gets
//!   its own median, shift and tilt (`offset = shift + gradient . (position - centre)`). One fit
//!   over both faces would average them (-0.067 for -0.075 outside and -0.142 inside on the
//!   shell).
//! - [`point_offsets`]: the per-point offsets (for a colour map).
//! - [`propose_correction`]: a pose change per movable pass that removes the measured offsets,
//!   as a proposal (new pose and expected residual), never applied here. Two kinds: a shift
//!   (translation only; fixes a constant offset) and a refinement of the full pose on the
//!   overlap only (fixes a tilt too). The refinement is damped towards the smallest motion of
//!   the whole pass, so directions the overlap cannot see (sliding along a plane) stay put.
//!
//! Poses are `project <- pass`; all results are in the project frame. Millimetres.

use glam::{DVec3, Quat, Vec3};
use rayon::prelude::*;
use scancraft_core::Transform;

use crate::cloud::{downsample, transform_oriented, Index};
use crate::refine::solve;
use crate::{compose, rigid, Oriented};

/// One pass to check: its points in its own frame and where it is placed.
#[derive(Debug, Clone, Copy)]
pub struct OverlapPass<'a> {
    pub points: &'a [Oriented],
    /// project <- pass.
    pub pose: Transform,
    /// Held in place by [`propose_correction`] (the reference pass).
    pub fixed: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct OverlapConfig {
    /// Grid the passes are thinned to for the pair statistics and the correction.
    pub sample_mm: f32,
    /// Neighbours of a point count within this distance.
    pub gate_mm: f32,
    /// Neighbour normals must agree with the point's by at least this cosine.
    pub min_normal_cos: f32,
    /// A point needs at least this many same-facing neighbours.
    pub min_neighbours: usize,
    /// Samples whose normals lie within this angle of a group's axis belong to it, degrees.
    pub group_deg: f32,
    /// Groups with fewer samples are not reported.
    pub min_group_samples: usize,
    /// Damping of [`propose_correction`]'s refinement towards the smallest motion of the pass:
    /// the cost of a motion that displaces the whole pass by 1 mm RMS, in units of the cost of
    /// the same 1 mm on every measured offset.
    pub damping: f64,
    /// A refinement must lower the residual of the shift by this fraction to be proposed.
    pub refine_gain: f32,
}

impl Default for OverlapConfig {
    fn default() -> Self {
        OverlapConfig { sample_mm: 0.5, gate_mm: 1.0, min_normal_cos: 0.9, min_neighbours: 3, group_deg: 25.0, min_group_samples: 200, damping: 1e-2, refine_gain: 0.2 }
    }
}

/// The offsets of one facing group of one pair, `pass` over `against`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FaceGroup {
    /// Mean surface normal of the group (`against`'s side), project frame.
    pub normal: Vec3,
    /// Centroid of the group's samples.
    pub centre: Vec3,
    pub samples: usize,
    /// Median offset, mm: negative = `pass` lies behind (inside) `against`'s surface.
    pub median_mm: f32,
    /// Robust spread of the offsets (1.4826 MAD), mm.
    pub spread_mm: f32,
    /// The plane fit's offset at `centre`, mm.
    pub shift_mm: f32,
    /// The fit's slope along the two tangent directions (`tangent`), mm per mm.
    pub gradient: [f32; 2],
    /// Orthonormal tangent directions the gradient is given in (both perpendicular to `normal`).
    pub tangent: [Vec3; 2],
    /// Tilt of the fitted plane against `against`, degrees (`atan |gradient|`).
    pub tilt_deg: f32,
    /// Rotation axis (unit, project frame) that turns `against`'s surface into the fitted one:
    /// rotating `pass` by `tilt_deg` about it through `centre` reproduces the field.
    pub tilt_axis: Vec3,
    /// Rough standard error of `tilt_deg` (samples treated as one per gate area), degrees.
    pub tilt_sigma_deg: f32,
    /// RMS radius of the samples about `centre`, mm: how far apart the tilt is measured.
    pub extent_mm: f32,
    /// Residual of the plane fit (robust RMS), mm.
    pub rms_mm: f32,
}

impl FaceGroup {
    /// The tilt is clearly above its noise.
    pub fn tilt_significant(&self) -> bool {
        self.tilt_deg > 3.0 * self.tilt_sigma_deg && self.tilt_deg > 0.03
    }

    /// Offset the fit predicts at `p`.
    pub fn predict(&self, p: Vec3) -> f32 {
        let d = p - self.centre;
        self.shift_mm + self.gradient[0] * d.dot(self.tangent[0]) + self.gradient[1] * d.dot(self.tangent[1])
    }
}

/// How `pass` sits against `against` where they overlap.
#[derive(Debug, Clone, PartialEq)]
pub struct PairOverlap {
    /// The lower pass index.
    pub against: usize,
    pub pass: usize,
    /// Samples in both directions together.
    pub samples: usize,
    /// Median offset over all samples, mm (`pass` over `against`).
    pub median_mm: f32,
    /// Share of each pass's samples with a same-facing neighbour in the other: (`against`, `pass`).
    pub covered: (f32, f32),
    /// Facing groups, the largest first.
    pub groups: Vec<FaceGroup>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct OverlapReport {
    /// Pairs with enough samples, in index order.
    pub pairs: Vec<PairOverlap>,
}

impl OverlapReport {
    pub fn pair(&self, against: usize, pass: usize) -> Option<&PairOverlap> {
        self.pairs.iter().find(|p| p.against == against && p.pass == pass)
    }
}

/// A thinned pass in the project frame with its index.
struct Surface {
    points: Vec<Oriented>,
    index: Index,
}

impl Surface {
    fn new(points: Vec<Oriented>) -> Self {
        let index = Index::new(points.iter().map(|p| p.0).collect());
        Surface { points, index }
    }
}

#[derive(Clone, Copy)]
struct Hit {
    offset: f32,
    /// Mean normal of the neighbours.
    normal: Vec3,
}

/// The offset of a point (`p`, `n`, project frame) to a surface.
fn measure(p: Vec3, n: Vec3, surface: &Surface, config: &OverlapConfig) -> Option<Hit> {
    let (mut sum, mut count, mut nsum) = (0.0f32, 0usize, Vec3::ZERO);
    for i in surface.index.within(p, config.gate_mm) {
        let (q, nq) = surface.points[i];
        if n.dot(nq) < config.min_normal_cos {
            continue;
        }
        sum += nq.dot(p - q);
        nsum += nq;
        count += 1;
    }
    (count >= config.min_neighbours).then(|| Hit { offset: sum / count as f32, normal: nsum.normalize_or_zero() })
}

fn surfaces(passes: &[OverlapPass], config: &OverlapConfig) -> Vec<Surface> {
    passes.par_iter().map(|p| Surface::new(downsample(&transform_oriented(p.points, &p.pose), config.sample_mm))).collect()
}

/// A point of pass `a` that has a neighbour on pass `b`'s surface.
#[derive(Clone, Copy)]
struct Sample {
    a: usize,
    b: usize,
    pos: Vec3,
    /// `b`'s surface normal here.
    normal: Vec3,
    /// `a`'s point over `b`'s surface, mm.
    offset: f32,
}

/// Every sample of the pair (both directions).
fn pair_samples(a: usize, b: usize, surfaces: &[Surface], config: &OverlapConfig) -> Vec<Sample> {
    let one_way = |from: usize, to: usize| -> Vec<Sample> {
        surfaces[from]
            .points
            .par_iter()
            .filter_map(|&(p, n)| measure(p, n, &surfaces[to], config).filter(|h| h.normal != Vec3::ZERO).map(|h| Sample { a: from, b: to, pos: p, normal: h.normal, offset: h.offset }))
            .collect()
    };
    let mut out = one_way(a, b);
    out.extend(one_way(b, a));
    out
}

/// `pass` over `against` in a sample's terms.
fn pass_over_against(s: &Sample, pass: usize) -> f32 {
    if s.a == pass { s.offset } else { -s.offset }
}

fn median(values: &mut [f32]) -> f32 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(f32::total_cmp);
    let n = values.len();
    if n % 2 == 1 { values[n / 2] } else { 0.5 * (values[n / 2 - 1] + values[n / 2]) }
}

/// 1.4826 times the median absolute deviation about `centre`.
fn mad_sigma(values: &[f32], centre: f32) -> f32 {
    let mut dev: Vec<f32> = values.iter().map(|v| (v - centre).abs()).collect();
    1.4826 * median(&mut dev)
}

/// Groups of nearly parallel directions: greedy, the most populated cone (half angle
/// `half_angle_deg`, centre refined as the members' mean) first; groups below `min_count` end it.
pub(crate) fn facing_groups(normals: &[Vec3], half_angle_deg: f32, min_count: usize) -> Vec<Vec<usize>> {
    let cos = half_angle_deg.to_radians().cos();
    let mut left: Vec<usize> = (0..normals.len()).collect();
    let mut groups = Vec::new();
    while left.len() >= min_count.max(1) {
        let step = (left.len() / 256).max(1);
        let candidates: Vec<usize> = left.iter().copied().step_by(step).collect();
        let best = candidates
            .par_iter()
            .map(|&c| (left.iter().filter(|&&i| normals[i].dot(normals[c]) >= cos).count(), c))
            .max_by_key(|&(count, c)| (count, std::cmp::Reverse(c)));
        let Some((count, c)) = best else { break };
        if count < min_count {
            break;
        }
        let mut axis = normals[c];
        for _ in 0..3 {
            let m: Vec3 = left.iter().filter(|&&i| normals[i].dot(axis) >= cos).map(|&i| normals[i]).sum();
            axis = m.normalize_or_zero();
            if axis == Vec3::ZERO {
                axis = normals[c];
                break;
            }
        }
        let (members, rest): (Vec<usize>, Vec<usize>) = left.iter().partition(|&&i| normals[i].dot(axis) >= cos);
        if members.len() < min_count {
            break;
        }
        groups.push(members);
        left = rest;
    }
    groups
}

/// An orthonormal basis perpendicular to `n`.
fn tangents(n: Vec3) -> [Vec3; 2] {
    let helper = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let e1 = n.cross(helper).normalize();
    [e1, n.cross(e1)]
}

/// RMS width below which an overlap strip gives no slope across it, mm.
const THIN_STRIP_MM: f32 = 3.0;

/// Plane fit `value = shift + gu * u + gv * v` over `(u, v, value)`, Huber-weighted. Returns
/// (shift, gu, gv, robust rms).
fn fit_plane(samples: &[(f32, f32, f32)]) -> Option<(f32, f32, f32, f32)> {
    let mut w = vec![1.0f64; samples.len()];
    let mut x = [0.0f64; 3];
    let mut rms = 0.0;
    for round in 0..6 {
        let mut a = vec![0.0f64; 9];
        let mut b = vec![0.0f64; 3];
        for (s, &wk) in samples.iter().zip(&w) {
            let row = [1.0, s.0 as f64, s.1 as f64];
            for i in 0..3 {
                for j in 0..3 {
                    a[i * 3 + j] += wk * row[i] * row[j];
                }
                b[i] += wk * row[i] * s.2 as f64;
            }
        }
        for i in 0..3 {
            a[i * 3 + i] += 1e-9;
        }
        x = solve(a, b, 3)?.try_into().ok()?;
        let res: Vec<f32> = samples.iter().map(|s| s.2 - (x[0] + x[1] * s.0 as f64 + x[2] * s.1 as f64) as f32).collect();
        let sigma = mad_sigma(&res, 0.0).max(0.005);
        let k = (1.5 * sigma) as f64;
        for (wk, r) in w.iter_mut().zip(&res) {
            let r = r.abs() as f64;
            *wk = if r <= k { 1.0 } else { k / r };
        }
        let sw: f64 = w.iter().sum();
        rms = (res.iter().zip(&w).map(|(r, wk)| wk * (*r as f64).powi(2)).sum::<f64>() / sw.max(1e-9)).sqrt() as f32;
        if round == 5 {
            break;
        }
    }
    Some((x[0] as f32, x[1] as f32, x[2] as f32, rms))
}

fn face_group(samples: &[Sample], members: &[usize], pass: usize, config: &OverlapConfig) -> Option<FaceGroup> {
    let normal: Vec3 = members.iter().map(|&i| samples[i].normal).sum::<Vec3>().normalize_or_zero();
    if normal == Vec3::ZERO {
        return None;
    }
    let centre = members.iter().map(|&i| samples[i].pos).sum::<Vec3>() / members.len() as f32;
    let mut tangent = tangents(normal);
    // A narrow strip (the 4 mm edge of a plate) cannot give a slope across its width: its
    // principal directions decide, and the slope across a strip thinner than
    // `THIN_STRIP_MM` (RMS) is taken as zero.
    let coords: Vec<(f32, f32)> = members.iter().map(|&i| (samples[i].pos - centre).dot(tangent[0])).zip(members.iter().map(|&i| (samples[i].pos - centre).dot(tangent[1]))).collect();
    let (suu, svv, suv) = coords.iter().fold((0.0f32, 0.0f32, 0.0f32), |(a, b, c), &(u, v)| (a + u * u, b + v * v, c + u * v));
    let n = coords.len() as f32;
    let (suu, svv, suv) = (suu / n, svv / n, suv / n);
    let angle = 0.5 * (2.0 * suv).atan2(suu - svv);
    let major = tangent[0] * angle.cos() + tangent[1] * angle.sin();
    tangent = [major, normal.cross(major)];
    let half = 0.5 * (suu + svv);
    let spread = (0.25 * (suu - svv) * (suu - svv) + suv * suv).sqrt();
    let (sigma_major, sigma_minor) = ((half + spread).max(0.0).sqrt(), (half - spread).max(0.0).sqrt());
    let strip = sigma_minor < THIN_STRIP_MM;
    let rows: Vec<(f32, f32, f32)> = members
        .iter()
        .map(|&i| {
            let d = samples[i].pos - centre;
            (d.dot(tangent[0]), if strip { 0.0 } else { d.dot(tangent[1]) }, pass_over_against(&samples[i], pass))
        })
        .collect();
    let (shift, gu, gv, rms) = fit_plane(&rows)?;
    let (gu, gv) = (gu, if strip { 0.0 } else { gv });
    let mut values: Vec<f32> = rows.iter().map(|r| r.2).collect();
    let med = median(&mut values);
    let spread_mm = mad_sigma(&values, med);
    let extent = (sigma_major * sigma_major + sigma_minor * sigma_minor).sqrt();
    let g = tangent[0] * gu + tangent[1] * gv;
    let tilt = g.length().atan();
    let tilt_axis = if g.length() > 1e-9 { (g.cross(normal) / g.length()).normalize_or_zero() } else { Vec3::ZERO };
    // Samples are correlated over about a gate: count one per gate area.
    let n_eff = (members.len() as f32 * (config.sample_mm / config.gate_mm).powi(2)).max(4.0);
    let tilt_sigma = (rms / (sigma_major.max(1e-3) * n_eff.sqrt())).atan();
    Some(FaceGroup {
        normal,
        centre,
        samples: members.len(),
        median_mm: med,
        spread_mm,
        shift_mm: shift,
        gradient: [gu, gv],
        tangent,
        tilt_deg: tilt.to_degrees(),
        tilt_axis,
        tilt_sigma_deg: tilt_sigma.to_degrees(),
        extent_mm: extent,
        rms_mm: rms,
    })
}

/// The overlap of every pair of passes (see the module documentation).
pub fn check_overlap(passes: &[OverlapPass], config: &OverlapConfig) -> OverlapReport {
    let surfaces = surfaces(passes, config);
    let mut report = OverlapReport::default();
    for against in 0..passes.len() {
        for pass in against + 1..passes.len() {
            let samples = pair_samples(against, pass, &surfaces, config);
            if samples.len() < config.min_neighbours.max(20) {
                continue;
            }
            let mut offsets: Vec<f32> = samples.iter().map(|s| pass_over_against(s, pass)).collect();
            let median_mm = median(&mut offsets);
            let from_pass = samples.iter().filter(|s| s.a == pass).count();
            let from_against = samples.len() - from_pass;
            let normals: Vec<Vec3> = samples.iter().map(|s| s.normal).collect();
            let mut groups: Vec<FaceGroup> = facing_groups(&normals, config.group_deg, config.min_group_samples).iter().filter_map(|m| face_group(&samples, m, pass, config)).collect();
            groups.sort_by_key(|g| std::cmp::Reverse(g.samples));
            report.pairs.push(PairOverlap {
                against,
                pass,
                samples: samples.len(),
                median_mm,
                covered: (from_against as f32 / surfaces[against].points.len().max(1) as f32, from_pass as f32 / surfaces[pass].points.len().max(1) as f32),
                groups,
            });
        }
    }
    report
}

/// Per point of every pass (input order, own frame): the signed offset to the other passes'
/// surface (mean over the passes that have a same-facing neighbour), `None` where none has.
pub fn point_offsets(passes: &[OverlapPass], config: &OverlapConfig) -> Vec<Vec<Option<f32>>> {
    let surfaces = surfaces(passes, config);
    passes
        .iter()
        .enumerate()
        .map(|(k, pass)| {
            let m = pass.pose.to_mat4();
            pass.points
                .par_iter()
                .map(|&(p, n)| {
                    let (pw, nw) = (m.transform_point3(p), (pass.pose.rotation * n).normalize_or_zero());
                    let hits: Vec<f32> = surfaces.iter().enumerate().filter(|(j, _)| *j != k).filter_map(|(_, s)| measure(pw, nw, s, config)).map(|h| h.offset).collect();
                    (!hits.is_empty()).then(|| hits.iter().sum::<f32>() / hits.len() as f32)
                })
                .collect()
        })
        .collect()
}

/// What a correction does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CorrectionKind {
    /// Translation only.
    Shift,
    /// Rotation and translation fitted on the overlap (a tilt too).
    Refine,
}

/// A proposed new pose for one pass.
#[derive(Debug, Clone, Copy)]
pub struct Correction {
    pub pass: usize,
    pub kind: CorrectionKind,
    /// The pose now, project <- pass.
    pub from: Transform,
    /// The proposed pose, project <- pass.
    pub pose: Transform,
    /// The change in the project frame (`pose = delta ∘ from`).
    pub delta: Transform,
    /// RMS distance the pass's points move, mm.
    pub displacement_mm: f32,
    /// Rotation of the change, degrees.
    pub rotation_deg: f32,
}

/// Proposed corrections for the movable passes, with the residual measured before and expected
/// after (all samples of all pairs, RMS and median of the offsets, mm).
#[derive(Debug, Clone, Default)]
pub struct CorrectionProposal {
    pub corrections: Vec<Correction>,
    pub samples: usize,
    pub before_rms_mm: f32,
    pub before_median_mm: f32,
    pub expected_rms_mm: f32,
    pub expected_median_mm: f32,
    /// The residual a shift alone would leave.
    pub shift_rms_mm: f32,
}

fn residual_stats(samples: &[Sample]) -> (f32, f32) {
    if samples.is_empty() {
        return (0.0, 0.0);
    }
    let rms = (samples.iter().map(|s| s.offset * s.offset).sum::<f32>() / samples.len() as f32).sqrt();
    // The median in the higher pass's terms, as the pair report gives it.
    let mut v: Vec<f32> = samples.iter().map(|s| pass_over_against(s, s.a.max(s.b))).collect();
    (rms, median(&mut v))
}

fn all_samples(surfaces: &[Surface], config: &OverlapConfig) -> Vec<Sample> {
    let mut out = Vec::new();
    for a in 0..surfaces.len() {
        for b in a + 1..surfaces.len() {
            out.extend(pair_samples(a, b, surfaces, config));
        }
    }
    out
}

/// The pass-wide motion metric of a pass about `c0`: for a twist `x` (rotation vector then
/// translation), the mean squared displacement of the pass's points is `x' M x`.
fn motion_metric(points: &[Oriented], c0: Vec3) -> [[f64; 6]; 6] {
    let step = (points.len() / 4000).max(1);
    let mut m = [[0.0f64; 6]; 6];
    let mut n = 0.0f64;
    for (p, _) in points.iter().step_by(step) {
        let d = (*p - c0).as_dvec3();
        // displacement = rotation x d + t = [-d]x rotation + t: rows of the 3x6 Jacobian.
        let jac = [[0.0, d.z, -d.y, 1.0, 0.0, 0.0], [-d.z, 0.0, d.x, 0.0, 1.0, 0.0], [d.y, -d.x, 0.0, 0.0, 0.0, 1.0]];
        for row in &jac {
            for a in 0..6 {
                for b in 0..6 {
                    m[a][b] += row[a] * row[b];
                }
            }
        }
        n += 1.0;
    }
    for row in m.iter_mut() {
        for v in row.iter_mut() {
            *v /= n.max(1.0);
        }
    }
    m
}

/// Solves for the twist of every free pass; `dims` lists the unknowns used per pass (0..3
/// rotation, 3..6 translation). Returns one 6-vector per pass (zeros for fixed passes).
fn solve_twists(samples: &[Sample], free: &[Option<usize>], surfaces: &[Surface], c0: Vec3, dims: &[usize], config: &OverlapConfig) -> Option<Vec<[f64; 6]>> {
    let f = free.iter().flatten().count();
    let d = dims.len();
    let dim = f * d;
    if dim == 0 {
        return None;
    }
    let jacobian = |s: &Sample| -> [f64; 6] {
        let p = (s.pos - c0).as_dvec3();
        let n = s.normal.as_dvec3();
        let r = p.cross(n);
        [r.x, r.y, r.z, n.x, n.y, n.z]
    };
    let solve_with = |weights: &[f64], rhs_offset: &dyn Fn(usize) -> f64| -> Option<Vec<f64>> {
        let mut a = vec![0.0f64; dim * dim];
        let mut b = vec![0.0f64; dim];
        let mut count = vec![0.0f64; free.len()];
        for (k, s) in samples.iter().enumerate() {
            let j = jacobian(s);
            // (slot, sign) of the free passes this sample involves.
            let mut involved: Vec<(usize, f64)> = Vec::new();
            if let Some(slot) = free[s.a] {
                involved.push((slot, 1.0));
            }
            if let Some(slot) = free[s.b] {
                involved.push((slot, -1.0));
            }
            let r = rhs_offset(k);
            for &(sa, sign_a) in &involved {
                for (ia, &da) in dims.iter().enumerate() {
                    b[sa * d + ia] -= weights[k] * sign_a * j[da] * r;
                    for &(sb, sign_b) in &involved {
                        for (ib, &db) in dims.iter().enumerate() {
                            a[(sa * d + ia) * dim + sb * d + ib] += weights[k] * sign_a * sign_b * j[da] * j[db];
                        }
                    }
                }
            }
            if free[s.a].is_some() {
                count[s.a] += weights[k];
            }
            if free[s.b].is_some() {
                count[s.b] += weights[k];
            }
        }
        // Damping towards the smallest motion of the whole pass.
        for (pass, slot) in free.iter().enumerate() {
            let Some(slot) = *slot else { continue };
            let m = motion_metric(&surfaces[pass].points, c0);
            for (ia, &da) in dims.iter().enumerate() {
                for (ib, &db) in dims.iter().enumerate() {
                    a[(slot * d + ia) * dim + slot * d + ib] += config.damping * count[pass].max(1.0) * m[da][db];
                }
            }
        }
        solve(a, b, dim)
    };
    let to_twists = |x: &[f64]| -> Vec<[f64; 6]> {
        let mut out = vec![[0.0f64; 6]; free.len()];
        for (pass, slot) in free.iter().enumerate() {
            if let Some(slot) = *slot {
                for (ia, &da) in dims.iter().enumerate() {
                    out[pass][da] = x[slot * d + ia];
                }
            }
        }
        out
    };
    // Residual of sample k under twists `t`.
    let residual = |s: &Sample, t: &[[f64; 6]]| -> f64 {
        let j = jacobian(s);
        let dot = |tw: &[f64; 6]| (0..6).map(|i| j[i] * tw[i]).sum::<f64>();
        s.offset as f64 + dot(&t[s.a]) - dot(&t[s.b])
    };
    let mut weights = vec![1.0f64; samples.len()];
    let base: Vec<f64> = samples.iter().map(|s| s.offset as f64).collect();
    let mut x = solve_with(&weights, &|k| base[k])?;
    for _ in 0..3 {
        let t = to_twists(&x);
        let res: Vec<f32> = samples.iter().map(|s| residual(s, &t) as f32).collect();
        let sigma = mad_sigma(&res, median(&mut res.clone())).max(0.01);
        let k = 1.5 * sigma as f64;
        for (w, r) in weights.iter_mut().zip(&res) {
            let r = r.abs() as f64;
            *w = if r <= k { 1.0 } else { k / r };
        }
        x = solve_with(&weights, &|k| base[k])?;
    }
    Some(to_twists(&x))
}

/// Translation directions the measured normals hardly see: a share of the samples' normals below
/// [`WEAK_SHARE`] along them. A translation along such a direction would move every sample by
/// next to nothing in the measured sense and is not informed by the data (a shell seen only by
/// its vertical walls says nothing about moving vertically).
const WEAK_SHARE: f64 = 0.02;

/// `twists` without their translation along directions the samples' normals hardly see.
fn drop_unseen_translation(samples: &[Sample], twists: &mut [[f64; 6]]) {
    if samples.is_empty() {
        return;
    }
    let mut m = [[0.0f64; 3]; 3];
    for s in samples {
        let n = s.normal.as_dvec3().to_array();
        for a in 0..3 {
            for b in 0..3 {
                m[a][b] += n[a] * n[b] / samples.len() as f64;
            }
        }
    }
    let (values, vectors) = crate::eigen::jacobi(m);
    for tw in twists.iter_mut() {
        for k in 0..3 {
            if values[k] < WEAK_SHARE {
                let axis = DVec3::new(vectors[0][k], vectors[1][k], vectors[2][k]);
                let t = DVec3::new(tw[3], tw[4], tw[5]);
                let t = t - axis * t.dot(axis);
                (tw[3], tw[4], tw[5]) = (t.x, t.y, t.z);
            }
        }
    }
}

fn apply_twists(passes: &[OverlapPass], twists: &[[f64; 6]], c0: Vec3) -> Vec<Transform> {
    passes
        .iter()
        .zip(twists)
        .map(|(p, t)| {
            if t.iter().all(|v| *v == 0.0) {
                return p.pose;
            }
            let rot = Quat::from_scaled_axis(DVec3::new(t[0], t[1], t[2]).as_vec3());
            // delta(p) = c0 + R (p - c0) + t.
            let delta = rigid(rot, c0 - rot * c0 + DVec3::new(t[3], t[4], t[5]).as_vec3());
            compose(&delta, &p.pose)
        })
        .collect()
}

/// Proposes a pose change for every pass that is not [`OverlapPass::fixed`] that removes the
/// measured offsets: a shift when that is enough, a full refinement on the overlap when it lowers
/// the residual by [`OverlapConfig::refine_gain`] more. The poses are not applied; the proposal
/// carries the residual expected afterwards, measured by placing the passes at the proposed
/// poses and measuring again.
pub fn propose_correction(passes: &[OverlapPass], config: &OverlapConfig) -> CorrectionProposal {
    let surf = surfaces(passes, config);
    let samples = all_samples(&surf, config);
    let mut proposal = CorrectionProposal { samples: samples.len(), ..Default::default() };
    let (rms, med) = residual_stats(&samples);
    proposal.before_rms_mm = rms;
    proposal.before_median_mm = med;
    proposal.expected_rms_mm = rms;
    proposal.expected_median_mm = med;
    proposal.shift_rms_mm = rms;
    let mut slot = 0;
    let free: Vec<Option<usize>> = passes
        .iter()
        .enumerate()
        .map(|(k, p)| {
            // A pass without samples cannot be judged.
            let involved = samples.iter().any(|s| s.a == k || s.b == k);
            (!p.fixed && involved).then(|| {
                slot += 1;
                slot - 1
            })
        })
        .collect();
    if samples.len() < 100 || slot == 0 {
        return proposal;
    }
    let c0 = samples.iter().map(|s| s.pos).sum::<Vec3>() / samples.len() as f32;
    let remeasure = |poses: &[Transform]| -> (Vec<Transform>, f32, f32) {
        let moved: Vec<OverlapPass> = passes.iter().zip(poses).map(|(p, t)| OverlapPass { pose: *t, ..*p }).collect();
        let s = surfaces(&moved, config);
        let after = all_samples(&s, config);
        let (rms, med) = residual_stats(&after);
        // A correction that lowers the residual by moving the passes apart (fewer samples within
        // the gate) is no correction: it keeps its residual at the old one then.
        let rms = if (after.len() as f32) < 0.8 * samples.len() as f32 { f32::INFINITY } else { rms };
        (poses.to_vec(), rms, med)
    };
    let finish = |mut t: Vec<[f64; 6]>| {
        drop_unseen_translation(&samples, &mut t);
        remeasure(&apply_twists(passes, &t, c0))
    };
    let shift = solve_twists(&samples, &free, &surf, c0, &[3, 4, 5], config).map(finish);
    let refine = solve_twists(&samples, &free, &surf, c0, &[0, 1, 2, 3, 4, 5], config).map(finish);
    let mut chosen: Option<(CorrectionKind, Vec<Transform>, f32, f32)> = None;
    if let Some((poses, rms, med)) = shift {
        proposal.shift_rms_mm = rms;
        if rms < proposal.before_rms_mm {
            chosen = Some((CorrectionKind::Shift, poses, rms, med));
        }
    }
    if let Some((poses, rms, med)) = refine {
        let better_than_shift = chosen.as_ref().is_none_or(|c| rms < c.2 * (1.0 - config.refine_gain));
        if better_than_shift && rms < proposal.before_rms_mm {
            chosen = Some((CorrectionKind::Refine, poses, rms, med));
        }
    }
    let Some((kind, poses, rms, med)) = chosen else { return proposal };
    proposal.expected_rms_mm = rms;
    proposal.expected_median_mm = med;
    for (k, p) in passes.iter().enumerate() {
        if free[k].is_none() {
            continue;
        }
        let delta = compose(&poses[k], &p.pose.inverse());
        let step = (p.points.len() / 4000).max(1);
        let moved: Vec<f32> = p.points.iter().step_by(step).map(|(q, _)| (poses[k].transform_point3(*q) - p.pose.transform_point3(*q)).length_squared()).collect();
        let displacement = (moved.iter().sum::<f32>() / moved.len().max(1) as f32).sqrt();
        proposal.corrections.push(Correction { pass: k, kind, from: p.pose, pose: poses[k], delta, displacement_mm: displacement, rotation_deg: 2.0 * delta.rotation.xyz().length().min(1.0).asin().to_degrees() });
    }
    proposal
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cloud::Rng;

    /// A plane patch z = f(x, y) over [x0, x1] x [y0, y1] at about `spacing`, normals +z (or -z
    /// when `down`, the surface then facing down at height `z`).
    fn patch(x0: f32, x1: f32, y0: f32, y1: f32, spacing: f32, seed: u64, z: impl Fn(f32, f32) -> f32, down: bool) -> Vec<Oriented> {
        let mut rng = Rng::new(seed);
        let n = (((x1 - x0) * (y1 - y0)) / (spacing * spacing)) as usize;
        (0..n)
            .map(|_| {
                let (x, y) = (x0 + rng.unit() * (x1 - x0), y0 + rng.unit() * (y1 - y0));
                (Vec3::new(x, y, z(x, y)), if down { -Vec3::Z } else { Vec3::Z })
            })
            .collect()
    }

    fn pass(points: &[Oriented], pose: Transform, fixed: bool) -> OverlapPass<'_> {
        OverlapPass { points, pose, fixed }
    }

    #[test]
    fn measures_a_constant_offset_and_a_tilt_on_flat_passes() {
        let tilt = 0.24f32.to_radians().tan();
        let a = patch(-60.0, 20.0, -40.0, 40.0, 0.4, 1, |_, _| 0.0, false);
        // Pass B over x -20..60, 0.1 mm low at its middle (x = 20) and tilted 0.24 degrees.
        let b = patch(-20.0, 60.0, -40.0, 40.0, 0.4, 2, |x, _| -0.1 + tilt * (x - 20.0), false);
        let report = check_overlap(&[pass(&a, Transform::default(), true), pass(&b, Transform::default(), false)], &OverlapConfig::default());
        let pair = report.pair(0, 1).expect("the passes overlap");
        eprintln!("{pair:?}");
        assert_eq!(pair.groups.len(), 1);
        let g = &pair.groups[0];
        assert!((g.normal - Vec3::Z).length() < 0.01);
        assert!((g.tilt_deg - 0.24).abs() < 0.03, "tilt {}", g.tilt_deg);
        assert!((g.shift_mm + 0.1 - tilt * (g.centre.x - 20.0)).abs() < 0.01, "shift {}", g.shift_mm);
        assert!((pair.median_mm + 0.1 - tilt * (g.centre.x - 20.0)).abs() < 0.02, "median {}", pair.median_mm);
        assert!(g.tilt_significant(), "tilt {} +- {}", g.tilt_deg, g.tilt_sigma_deg);
        // The tilt axis lies in the plane, across the slope (about y).
        assert!(g.tilt_axis.dot(Vec3::Z).abs() < 0.02 && g.tilt_axis.dot(Vec3::Y).abs() > 0.99, "axis {}", g.tilt_axis);
        assert!(g.rms_mm < 0.03, "rms {}", g.rms_mm);
    }

    #[test]
    fn a_narrow_strip_gives_no_slope_across_its_width() {
        // The 4 mm edge of a plate: a vertical wall 60 mm long, 4 mm tall, facing +y, with a 0.1 mm
        // depth step along its height in pass B (a rounded edge), none along its length.
        let wall = |x0: f32, x1: f32, seed: u64, step: f32| -> Vec<Oriented> {
            let mut rng = Rng::new(seed);
            (0..((x1 - x0) * 4.0 * 4.0) as usize)
                .map(|_| {
                    let (x, z) = (x0 + rng.unit() * (x1 - x0), -4.0 * rng.unit());
                    (Vec3::new(x, step * (z / 4.0), z), Vec3::Y)
                })
                .collect()
        };
        let a = wall(-60.0, 20.0, 21, 0.0);
        let b = wall(-20.0, 60.0, 22, 0.1);
        let report = check_overlap(&[pass(&a, Transform::default(), true), pass(&b, Transform::default(), false)], &OverlapConfig::default());
        let g = &report.pair(0, 1).expect("the walls overlap").groups[0];
        eprintln!("{g:?}");
        // Along the strip there is no slope; across it (1 deg of tilt on 4 mm would be 0.07 mm) none is claimed.
        assert!(g.tilt_deg < 0.05, "tilt {} deg on a strip", g.tilt_deg);
        assert!(g.extent_mm > 10.0 && g.samples > 500, "{g:?}");
    }

    #[test]
    fn untilted_aligned_passes_measure_nothing() {
        let a = patch(-60.0, 20.0, -40.0, 40.0, 0.4, 3, |_, _| 0.0, false);
        let b = patch(-20.0, 60.0, -40.0, 40.0, 0.4, 4, |_, _| 0.0, false);
        let report = check_overlap(&[pass(&a, Transform::default(), true), pass(&b, Transform::default(), false)], &OverlapConfig::default());
        let g = &report.pair(0, 1).unwrap().groups[0];
        assert!(g.median_mm.abs() < 0.005 && g.tilt_deg < 0.03 && !g.tilt_significant(), "{g:?}");
    }

    #[test]
    fn the_two_faces_of_a_sheet_are_fitted_separately() {
        // A sheet seen from above (top faces up) and below (faces down) by both passes; pass B's
        // top is 0.075 mm low and its bottom 0.142 mm low (along each face's own normal).
        let top_a = patch(-40.0, 20.0, -30.0, 30.0, 0.4, 5, |_, _| 0.0, false);
        let bottom_a = patch(-40.0, 20.0, -30.0, 30.0, 0.4, 6, |_, _| -3.0, true);
        let top_b = patch(-20.0, 40.0, -30.0, 30.0, 0.4, 7, |_, _| -0.075, false);
        let bottom_b = patch(-20.0, 40.0, -30.0, 30.0, 0.4, 8, |_, _| -3.0 + 0.142, true);
        let a: Vec<Oriented> = top_a.into_iter().chain(bottom_a).collect();
        let b: Vec<Oriented> = top_b.into_iter().chain(bottom_b).collect();
        let report = check_overlap(&[pass(&a, Transform::default(), true), pass(&b, Transform::default(), false)], &OverlapConfig::default());
        let pair = report.pair(0, 1).unwrap();
        eprintln!("{pair:?}");
        assert_eq!(pair.groups.len(), 2, "two facing groups");
        let up = pair.groups.iter().find(|g| g.normal.z > 0.0).unwrap();
        let down = pair.groups.iter().find(|g| g.normal.z < 0.0).unwrap();
        assert!((up.median_mm + 0.075).abs() < 0.01, "up {}", up.median_mm);
        assert!((down.median_mm + 0.142).abs() < 0.01, "down {}", down.median_mm);
        // One pooled number lies between the two and describes neither.
        assert!(pair.median_mm > -0.142 + 0.02 && pair.median_mm < -0.075 - 0.02 || (pair.median_mm + 0.075).abs() < 0.01 || (pair.median_mm + 0.142).abs() < 0.01);
    }

    #[test]
    fn curved_surfaces_are_not_biased() {
        // A sphere cap of radius 60 sampled twice at random; pass B is 0.15 mm deeper (smaller radius).
        let cap = |radius: f32, seed: u64, lo: f32, hi: f32| -> Vec<Oriented> {
            let mut rng = Rng::new(seed);
            (0..60_000)
                .filter_map(|_| {
                    let (az, el) = (rng.unit() * std::f32::consts::TAU, (0.55 + rng.unit() * 0.9) * 0.5 * std::f32::consts::PI);
                    let n = Vec3::new(el.cos() * az.cos(), el.cos() * az.sin(), el.sin());
                    (n.x >= lo && n.x <= hi).then_some((n * radius, n))
                })
                .collect()
        };
        let a = cap(60.0, 9, -1.0, 0.2);
        let b = cap(59.85, 10, -0.2, 1.0);
        let report = check_overlap(&[pass(&a, Transform::default(), true), pass(&b, Transform::default(), false)], &OverlapConfig::default());
        let pair = report.pair(0, 1).expect("overlap on the cap");
        eprintln!("{} samples, median {}", pair.samples, pair.median_mm);
        assert!((pair.median_mm + 0.15).abs() < 0.02, "median {}", pair.median_mm);
        assert!(pair.groups.iter().all(|g| (g.median_mm + 0.15).abs() < 0.03), "{:?}", pair.groups.iter().map(|g| g.median_mm).collect::<Vec<_>>());
    }

    #[test]
    fn opposite_facing_surfaces_are_not_compared() {
        let a = patch(-30.0, 30.0, -30.0, 30.0, 0.4, 11, |_, _| 0.0, false);
        let b = patch(-30.0, 30.0, -30.0, 30.0, 0.4, 12, |_, _| 0.0, true);
        let report = check_overlap(&[pass(&a, Transform::default(), true), pass(&b, Transform::default(), false)], &OverlapConfig::default());
        assert!(report.pair(0, 1).is_none(), "{report:?}");
    }

    #[test]
    fn point_offsets_follow_the_input_order_and_leave_the_rest_empty() {
        let a = patch(-60.0, 20.0, -20.0, 20.0, 0.4, 13, |_, _| 0.0, false);
        let b = patch(-20.0, 60.0, -20.0, 20.0, 0.4, 14, |_, _| -0.1, false);
        let offsets = point_offsets(&[pass(&a, Transform::default(), true), pass(&b, Transform::default(), false)], &OverlapConfig::default());
        assert_eq!((offsets[0].len(), offsets[1].len()), (a.len(), b.len()));
        let inside: Vec<f32> = b.iter().zip(&offsets[1]).filter(|((p, _), _)| p.x < 10.0).filter_map(|(_, o)| *o).collect();
        assert!(inside.len() > 1000 && inside.iter().all(|o| (o + 0.1).abs() < 0.05));
        // B far from A (x > 30): nothing to compare with.
        assert!(b.iter().zip(&offsets[1]).filter(|((p, _), _)| p.x > 30.0).all(|(_, o)| o.is_none()));
        // A over B is the opposite sign.
        let a_over: Vec<f32> = a.iter().zip(&offsets[0]).filter(|((p, _), _)| p.x > -10.0).filter_map(|(_, o)| *o).collect();
        assert!(a_over.len() > 1000 && a_over.iter().all(|o| (o - 0.1).abs() < 0.05));
    }

    #[test]
    fn a_shift_removes_a_constant_offset() {
        let a = patch(-60.0, 20.0, -40.0, 40.0, 0.4, 15, |_, _| 0.0, false);
        let b = patch(-20.0, 60.0, -40.0, 40.0, 0.4, 16, |_, _| -0.13, false);
        let passes = [pass(&a, Transform::default(), true), pass(&b, Transform::default(), false)];
        let proposal = propose_correction(&passes, &OverlapConfig::default());
        eprintln!("{proposal:?}");
        let c = &proposal.corrections[0];
        assert_eq!((c.pass, c.kind), (1, CorrectionKind::Shift));
        assert!((c.delta.translation.z - 0.13).abs() < 0.01 && c.delta.translation.truncate().length() < 0.02, "{:?}", c.delta);
        assert!(proposal.before_median_mm < -0.1 && proposal.expected_rms_mm < 0.03 && proposal.expected_median_mm.abs() < 0.01, "{proposal:?}");
        // Nothing is applied: the input poses are untouched and the fixed pass has no entry.
        assert_eq!(proposal.corrections.len(), 1);
        assert_eq!(c.from, Transform::default());
    }

    #[test]
    fn a_refinement_removes_a_tilt_that_a_shift_cannot() {
        let tilt = 0.25f32.to_radians().tan();
        let a = patch(-60.0, 20.0, -40.0, 40.0, 0.4, 17, |_, _| 0.0, false);
        let b = patch(-20.0, 60.0, -40.0, 40.0, 0.4, 18, |x, _| -0.1 + tilt * (x - 20.0), false);
        let passes = [pass(&a, Transform::default(), true), pass(&b, Transform::default(), false)];
        let proposal = propose_correction(&passes, &OverlapConfig::default());
        eprintln!("{proposal:?}");
        let c = &proposal.corrections[0];
        assert_eq!(c.kind, CorrectionKind::Refine);
        assert!(proposal.shift_rms_mm > 0.04, "a shift leaves {}", proposal.shift_rms_mm);
        assert!(proposal.expected_rms_mm < 0.03, "{proposal:?}");
        // The tilt is undone about the y axis, 0.25 degrees; the pass does not slide sideways.
        assert!((c.rotation_deg - 0.25).abs() < 0.05, "rotation {}", c.rotation_deg);
        let (axis, _) = c.delta.rotation.to_axis_angle();
        assert!(axis.dot(Vec3::Y).abs() > 0.95, "axis {axis}");
        assert!(c.displacement_mm < 0.6, "the far end of pass B moves {} mm RMS", c.displacement_mm);
        // Applying it: the passes now agree.
        let moved = [pass(&a, Transform::default(), true), pass(&b, c.pose, false)];
        let report = check_overlap(&moved, &OverlapConfig::default());
        let g = &report.pair(0, 1).unwrap().groups[0];
        assert!(g.median_mm.abs() < 0.02 && g.tilt_deg < 0.05, "{g:?}");
    }

    #[test]
    fn a_pass_with_nothing_to_compare_gets_no_correction() {
        let a = patch(-60.0, -20.0, -40.0, 40.0, 0.4, 19, |_, _| 0.0, false);
        let b = patch(20.0, 60.0, -40.0, 40.0, 0.4, 20, |_, _| -0.3, false);
        let proposal = propose_correction(&[pass(&a, Transform::default(), true), pass(&b, Transform::default(), false)], &OverlapConfig::default());
        assert!(proposal.corrections.is_empty() && proposal.samples == 0, "{proposal:?}");
    }

    #[test]
    fn facing_groups_split_opposite_and_perpendicular_faces() {
        let mut normals = Vec::new();
        for (n, count) in [(Vec3::Z, 500), (-Vec3::Z, 300), (Vec3::X, 250)] {
            for k in 0..count {
                let wobble = Vec3::new((k as f32 * 0.7).sin(), (k as f32 * 1.3).cos(), 0.0) * 0.05;
                normals.push((n + wobble).normalize());
            }
        }
        let groups = facing_groups(&normals, 25.0, 100);
        assert_eq!(groups.iter().map(Vec::len).collect::<Vec<_>>(), vec![500, 300, 250]);
    }
}
