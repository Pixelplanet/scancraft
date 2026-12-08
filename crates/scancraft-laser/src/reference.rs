//! A reference plane (a desk, a turntable top, a wall) tells true line pairings from ghosts.
//!
//! The ~8 geometrically possible pairings of a laser line stretch lie at different depths. When
//! the scanner looks at a flat surface, the true pairings of all the lines on it lie on one
//! plane. The wrong pairings do too, if they are all wrong in the same way (every line paired
//! with its neighbour on the right: a "ghost plane" at another depth), so one frame cannot tell.
//!
//! What a static scene can and cannot show (measured on the `usb-pop4-v1` recording, report
//! `docs/reports/2026-12-07-cross-lines-coverage.md` section 4b):
//!
//! * The ghosts of the two cross-line families are **not** guaranteed to differ: both families
//!   have nearly the same line pitch, so ghost planes of both can nearly coincide, and "both
//!   families lie on it" does not prove that a plane is real. After the desk pairings were
//!   removed from that recording, a second plane that both families lie on was found (73 and 129
//!   chains against 111 and 108 for the desk).
//! * What the search does is pick the plane with the most support in the **weaker** family, over
//!   frames spread over the recording. That is the desk there, and an independent depth (host
//!   stereo of the same scene, marker dots) agrees with it within the limits given in the report,
//!   but it is a choice by support, not a proof. A result is therefore a *warning* only: nothing
//!   here changes which planes are used.
//!
//! Only a plane that a measurement independent of the line pairings confirms is certain. The
//! checks that are independent of this module are `check.rs` (crossings of the two families) and
//! the `desk_depth_check` / `DOTS=1` parts of the examples.
//!
//! This is what the laser plane calibration lacked: on a static scene (a scanner standing in
//! front of a turntable) it counted the same stretch in every frame as new evidence and accepted
//! planes that ghost pairings defined. See `docs/reports/2026-12-07-cross-lines-coverage.md`.

use crate::planes::{eigen_sym3, FrameCandidates};
use glam::Vec3;

/// A plane found by [`find_reference_plane`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReferencePlane {
    /// Unit normal, optical frame; `normal . p = offset`.
    pub normal: Vec3,
    pub offset: f32,
    /// Chains (frame, left chain) of each family with a pairing on the plane, `[positive, negative]` slope.
    pub chains: [usize; 2],
    /// Frames of the search of each family.
    pub frames: [usize; 2],
}

impl ReferencePlane {
    pub fn distance(&self, p: Vec3) -> f32 {
        self.normal.dot(p) - self.offset
    }

    /// Chains of the weaker family: the support the search ranks by.
    pub fn weaker_support(&self) -> usize {
        self.chains[0].min(self.chains[1])
    }

    /// Whether `other` is the same plane (normals within [`SAME_ANGLE_DEG`] and offsets along the
    /// normal within [`SAME_OFFSET_MM`]); a plane found again from another stretch, or a refit
    /// of it, is not a competitor.
    pub fn same_plane_as(&self, other: &ReferencePlane) -> bool {
        same_plane(self.normal, self.offset, other.normal, other.offset)
    }
}

/// Two planes are the same when their normals are within this angle ...
pub const SAME_ANGLE_DEG: f32 = 2.0;
/// ... and their offsets along the normal within this distance, mm.
pub const SAME_OFFSET_MM: f32 = 5.0;

fn same_plane(n1: Vec3, d1: f32, n2: Vec3, d2: f32) -> bool {
    let cos = n1.dot(n2);
    cos.abs() >= SAME_ANGLE_DEG.to_radians().cos() && (d1 - d2 * cos.signum()).abs() <= SAME_OFFSET_MM
}

/// Two planes that lie on at least this share of the same pairings (of the one with fewer) are
/// the same surface, whatever their fitted tilt.
pub const SAME_PAIRINGS: f32 = 0.5;

/// The best plane must carry at least this many times the weaker-family support of the best
/// *different* plane, or no verdict is given. Measured on `usb-pop4-v1` (see
/// `docs/reports/2026-12-08-cross-lines-fixes.md`); the search draws at most 12 frames per
/// family, so a support is a count of about 6 to 130 chains and 1.5 means "at least half as
/// many again": a runner-up with two thirds of the best's support is too close to call.
pub const CLEAR_MARGIN: f32 = 1.5;

/// The result of [`search_reference_planes`]: the plane with the most support and the best
/// distinct competitor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReferenceSearch {
    pub best: ReferencePlane,
    /// The best plane that is not [`ReferencePlane::same_plane_as`] the best one and does not lie
    /// on [`SAME_PAIRINGS`] of its pairings (any support, also one below the acceptance rule).
    pub runner_up: Option<ReferencePlane>,
}

impl ReferenceSearch {
    /// The best plane beats the runner-up by [`CLEAR_MARGIN`] in the weaker family's support.
    pub fn is_clear(&self) -> bool {
        self.runner_up.is_none_or(|r| self.best.weaker_support() as f32 >= CLEAR_MARGIN * r.weaker_support() as f32)
    }
}

/// Which side of the reference plane a pairing is on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pairing {
    /// Lies on the reference plane (at least `ON_PLANE_FRACTION` of its points).
    OnReference,
    /// Another pairing of the same chain lies on the reference plane: this one is wrong.
    Ghost,
    /// The chain has no pairing on the reference plane (it is not on that surface).
    Unrelated,
}

/// Share of a pairing's points within the tolerance for it to lie on a plane.
pub const ON_PLANE_FRACTION: f32 = 0.9;
/// Pairings with fewer points are not used (too short to say).
const MIN_POINTS: usize = 12;
/// Most frames of a family used by the search.
const MAX_FRAMES_PER_FAMILY: usize = 12;
/// Hypotheses refined and scored on all candidates.
const TOP: usize = 24;
/// Seeds (straight stretches) of the search, 16 hypotheses each.
const SEEDS: usize = 2500;
/// Seeds after which a search with no hypothesis near the acceptance rule stops.
const EARLY_SEEDS: usize = 200;

fn fraction_within(points: &[Vec3], n: Vec3, d: f32, tol: f32) -> f32 {
    points.iter().filter(|p| (n.dot(**p) - d).abs() < tol).count() as f32 / points.len().max(1) as f32
}

/// Whether the points are one straight stretch (all within `tol` of the line first-last).
fn straight_line(points: &[Vec3], tol: f32) -> Option<(Vec3, Vec3)> {
    let (a, b) = (points[0], points[points.len() - 1]);
    let dir = (b - a).normalize_or_zero();
    if dir == Vec3::ZERO || (b - a).length() < 15.0 {
        return None;
    }
    points.iter().all(|p| (*p - a).cross(dir).length() < tol).then_some((a, dir))
}

struct Item<'a> {
    frame: usize,
    left: usize,
    family: i8,
    points: &'a [Vec3],
}

fn items<'a>(frames: &'a [FrameCandidates], subset: &[usize]) -> Vec<Item<'a>> {
    let mut out = Vec::new();
    for &fi in subset {
        let f = &frames[fi];
        for (c, &fam) in f.candidates.iter().zip(&f.families) {
            if c.points.len() >= MIN_POINTS {
                out.push(Item { frame: fi, left: c.left, family: fam, points: &c.points });
            }
        }
    }
    out
}

/// The frames of each family the search uses: those with the most candidates, at most
/// `MAX_FRAMES_PER_FAMILY` each, spread over the recording. The family of a frame is the
/// majority family of its candidates.
fn pick_frames(frames: &[FrameCandidates]) -> ([Vec<usize>; 2], Vec<usize>) {
    let mut by_family: [Vec<usize>; 2] = [Vec::new(), Vec::new()];
    for (i, f) in frames.iter().enumerate() {
        if f.candidates.len() < 5 {
            continue;
        }
        let pos = f.families.iter().filter(|&&x| x > 0).count();
        by_family[usize::from(pos * 2 < f.families.len())].push(i);
    }
    let mut subset = Vec::new();
    for list in by_family.iter_mut() {
        if list.len() > MAX_FRAMES_PER_FAMILY {
            let step = list.len() as f32 / MAX_FRAMES_PER_FAMILY as f32;
            *list = (0..MAX_FRAMES_PER_FAMILY).map(|k| list[(k as f32 * step) as usize]).collect();
        }
        subset.extend(list.iter().copied());
    }
    subset.sort_unstable();
    (by_family, subset)
}

/// Chains of each family (distinct (frame, left)) with a pairing on the plane.
fn support(items: &[Item<'_>], n: Vec3, d: f32, tol: f32) -> [usize; 2] {
    let mut seen = std::collections::HashSet::new();
    let mut count = [0usize; 2];
    for it in items {
        if fraction_within(it.points, n, d, tol) >= ON_PLANE_FRACTION && seen.insert((it.frame, it.left)) {
            count[usize::from(it.family < 0)] += 1;
        }
    }
    count
}

/// Looks for a plane that many line stretches of **both** cross-line families lie on in the
/// given frames (a scene that stands still: the frames are compared as they are, in the camera
/// frame), and **clearly** more than on any other plane ([`CLEAR_MARGIN`]). `None` when there is
/// no such plane: a moving scanner, no flat surface in view, too few frames, or two planes that
/// are about equally supported (then the choice would be a coin flip: see
/// [`search_reference_planes`] for both).
pub fn find_reference_plane(frames: &[FrameCandidates], tol_mm: f32) -> Option<ReferencePlane> {
    let s = search_reference_planes(frames, tol_mm)?;
    if !s.is_clear() {
        if let Some(r) = s.runner_up {
            log::info!(
                "reference plane: no verdict, the best plane (chains {:?}) is not clearly better than another (chains {:?}, normal {:.1} deg away, {:.1} mm apart)",
                s.best.chains,
                r.chains,
                s.best.normal.dot(r.normal).abs().min(1.0).acos().to_degrees(),
                (s.best.offset - r.offset * s.best.normal.dot(r.normal).signum()).abs()
            );
        }
        return None;
    }
    Some(s.best)
}

/// The search behind [`find_reference_plane`]: the best plane that passes the support rule (both
/// families, at least 4 chains and twice their frame count) and the best distinct competitor,
/// without judging the margin. `None` when there is no plane that passes the rule.
///
/// Hypotheses come from one straight stretch and one point of another, scored on a sample first
/// and on all candidates for the best few. Deterministic.
pub fn search_reference_planes(frames: &[FrameCandidates], tol_mm: f32) -> Option<ReferenceSearch> {
    let (by_family, subset) = pick_frames(frames);
    if by_family[0].len() < 3 || by_family[1].len() < 3 {
        return None;
    }
    let all = items(frames, &subset);
    let straight: Vec<(usize, Vec3, Vec3)> = all.iter().enumerate().filter_map(|(i, it)| straight_line(it.points, tol_mm).map(|(c, d)| (i, c, d))).collect();
    if straight.len() < 20 {
        return None;
    }
    let frames_used = [by_family[0].len(), by_family[1].len()];
    // What the acceptance rule needs of each family (chains on the plane).
    let needed = [0, 1].map(|f| 4usize.max((2.0 * frames_used[f] as f32).ceil() as usize));
    let mut seed = 0x2545f4914f6cdd1du64;
    let mut rnd = |n: usize| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed % n.max(1) as u64) as usize
    };
    // A sample of candidates for the quick score: six points each.
    let sample: Vec<(usize, [Vec3; 6])> = (0..1500.min(all.len() * 2))
        .map(|_| {
            let it = &all[rnd(all.len())];
            let n = it.points.len();
            (usize::from(it.family < 0), [0, 1, 2, 3, 4, 5].map(|k| it.points[k * (n - 1) / 5]))
        })
        .collect();
    let sample_per_family = [0, 1].map(|f| sample.iter().filter(|s| s.0 == f).count());
    let items_per_family = [0, 1].map(|f| all.iter().filter(|it| usize::from(it.family < 0) == f).count());
    // A sampled candidate is on the plane when 5 of its 6 points are. A candidate passes the
    // acceptance rule's 90 % test only if it is within that for nearly every sample, so this is
    // the more lenient test; it stops at the second miss (the result is the same, most
    // hypotheses fail within two or three points).
    let quick = |n: Vec3, d: f32| {
        let mut c = [0usize; 2];
        for (f, s) in &sample {
            let mut misses = 0;
            for p in s {
                if (n.dot(*p) - d).abs() >= tol_mm {
                    misses += 1;
                    if misses > 1 {
                        break;
                    }
                }
            }
            if misses <= 1 {
                c[*f] += 1;
            }
        }
        c
    };
    // Could a plane with these sample counts reach the acceptance rule? It needs `needed[f]`
    // of the `items_per_family[f]` candidates of each family; the sample sees that share, give
    // or take chance, so a plane at a quarter of it or less in some family is hopeless.
    let viable = |c: [usize; 2]| {
        (0..2).all(|f| {
            let share = needed[f] as f32 / items_per_family[f].max(1) as f32;
            c[f] as f32 >= 0.25 * share * sample_per_family[f] as f32
        })
    };
    let mut top: Vec<(usize, Vec3, f32)> = Vec::new();
    let mut any_viable = false;
    for seed_no in 0..SEEDS {
        if seed_no == EARLY_SEEDS && !any_viable {
            log::debug!("reference plane search: no hypothesis comes near the acceptance rule after {EARLY_SEEDS} of {SEEDS} seeds, stopped");
            return None;
        }
        let (_, c, dir) = straight[rnd(straight.len())];
        for _ in 0..16 {
            let other = &all[rnd(all.len())];
            let p = other.points[other.points.len() / 2];
            let n = dir.cross(p - c).normalize_or_zero();
            if n == Vec3::ZERO {
                continue;
            }
            let d = n.dot(c);
            if d.abs() < 30.0 {
                continue; // through (or near) the camera: the degenerate back-projection planes
            }
            // Both families must be on the plane: the score is the smaller of their counts.
            let counts = quick(n, d);
            any_viable |= viable(counts);
            let score = counts[0].min(counts[1]) * 4 + counts[0] + counts[1];
            // Distinct planes only (a plane found again from another stretch is the same one).
            if let Some(same) = top.iter_mut().find(|t| t.1.dot(n).abs() > 0.9995 && (t.2 * t.1.dot(n).signum() - d).abs() < 1.0) {
                if score > same.0 {
                    *same = (score, n, d);
                }
            } else if top.len() < TOP || score > top[top.len() - 1].0 {
                top.push((score, n, d));
            }
            top.sort_by(|a, b| b.0.cmp(&a.0));
            top.truncate(TOP);
        }
    }
    // Refine each on its inlier points, score both families on all candidates, rank by the
    // weaker family's support (stable: the first of equals wins, as before the runner-up).
    struct Ranked {
        plane: ReferencePlane,
        total: usize,
        /// Which candidates (indices into `all`) lie on the plane.
        on: Vec<bool>,
    }
    let mut ranked: Vec<Ranked> = Vec::new();
    for &(_, n, d) in &top {
        let pts: Vec<Vec3> = all.iter().filter(|it| fraction_within(it.points, n, d, tol_mm) >= ON_PLANE_FRACTION).flat_map(|it| it.points.iter().copied()).collect();
        let (n2, d2) = refit(&pts).map(|(a, b)| if a.dot(n) < 0.0 { (-a, -b) } else { (a, b) }).unwrap_or((n, d));
        let s = support(&all, n2, d2, tol_mm);
        let on = all.iter().map(|it| fraction_within(it.points, n2, d2, tol_mm) >= ON_PLANE_FRACTION).collect();
        ranked.push(Ranked { plane: ReferencePlane { normal: n2, offset: d2, chains: s, frames: frames_used }, total: s[0] + s[1], on });
    }
    ranked.sort_by(|a, b| (b.plane.weaker_support(), b.total).cmp(&(a.plane.weaker_support(), a.total)));
    let best = ranked.first()?;
    // A competitor explains the scene differently: another plane (angle / offset) that does not
    // lie on mostly the same pairings. A plane 3 deg off that carries 96 % of the same pairings
    // is the same surface seen through the noise (measured on the real recording), not a rival.
    let overlap = |a: &Ranked, b: &Ranked| {
        let both = a.on.iter().zip(&b.on).filter(|(x, y)| **x && **y).count();
        both as f32 / a.on.iter().filter(|x| **x).count().min(b.on.iter().filter(|x| **x).count()).max(1) as f32
    };
    for r in ranked.iter().take(8) {
        log::debug!(
            "reference plane candidate: chains {:?}, {} pairings on it, n {:?} d {:.1}; {:.1} deg / {:.1} mm from the best, {:.0} % of its pairings shared with the best",
            r.plane.chains,
            r.on.iter().filter(|x| **x).count(),
            r.plane.normal,
            r.plane.offset,
            best.plane.normal.dot(r.plane.normal).abs().min(1.0).acos().to_degrees(),
            (best.plane.offset - r.plane.offset * best.plane.normal.dot(r.plane.normal).signum()).abs(),
            overlap(best, r) * 100.0
        );
    }
    let runner_up = ranked.iter().find(|r| !best.plane.same_plane_as(&r.plane) && overlap(best, r) < SAME_PAIRINGS).map(|r| r.plane);
    let best = best.plane;
    log::debug!(
        "reference plane search: {} candidates, {} straight, best n {:?} d {:.1}, chains {:?} in {frames_used:?} frames; runner-up {:?}",
        all.len(),
        straight.len(),
        best.normal,
        best.offset,
        best.chains,
        runner_up.map(|r| (r.normal, r.offset, r.chains))
    );
    // Both families on it, in most of their frames (a scene that moved shows it in few).
    let ok = (0..2).all(|f| best.chains[f] >= 4 && best.chains[f] as f32 >= 2.0 * frames_used[f] as f32);
    ok.then_some(ReferenceSearch { best, runner_up })
}

fn refit(points: &[Vec3]) -> Option<(Vec3, f32)> {
    if points.len() < 10 {
        return None;
    }
    let c = points.iter().copied().sum::<Vec3>() / points.len() as f32;
    let mut m = [[0f32; 3]; 3];
    for p in points {
        let d = (*p - c).to_array();
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += d[i] * d[j];
            }
        }
    }
    let (_, vecs) = eigen_sym3(m);
    let n = vecs[0].normalize_or_zero();
    (n != Vec3::ZERO).then(|| (n, n.dot(c)))
}

/// Classifies every candidate of every frame against the reference plane (same shape as
/// `frames[i].candidates`).
pub fn classify(frames: &[FrameCandidates], reference: &ReferencePlane, tol_mm: f32) -> Vec<Vec<Pairing>> {
    frames
        .iter()
        .map(|f| {
            let on: Vec<bool> = f.candidates.iter().map(|c| c.points.len() >= MIN_POINTS && fraction_within(&c.points, reference.normal, reference.offset, tol_mm) >= ON_PLANE_FRACTION).collect();
            let mut explained = std::collections::HashSet::new();
            for (c, &o) in f.candidates.iter().zip(&on) {
                if o {
                    explained.insert(c.left);
                }
            }
            f.candidates
                .iter()
                .zip(&on)
                .map(|(c, &o)| {
                    if o {
                        Pairing::OnReference
                    } else if explained.contains(&c.left) {
                        Pairing::Ghost
                    } else {
                        Pairing::Unrelated
                    }
                })
                .collect()
        })
        .collect()
}

/// How a plane set behaves on the chains the reference plane explains.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Agreement {
    /// Chains whose pairing the planes chose that is on the reference plane (right).
    pub agree: usize,
    /// Chains where the planes chose a ghost pairing (wrong).
    pub contradict: usize,
}

impl Agreement {
    /// More contradictions than agreements, and enough of them to say so.
    pub fn is_wrong(&self) -> bool {
        self.contradict >= 6 && self.contradict > self.agree
    }
}

/// Judges a plane set against the flat surface in view: finds a reference plane in `frames` and
/// returns how the set pairs the chains on it, or `None` when there is no such surface (a moving
/// scanner, no flat surface, too few frames).
pub fn judge(planes: &crate::planes::LaserPlaneSet, frames: &[FrameCandidates], tol_mm: f32, min_fraction: f32) -> Option<(ReferencePlane, Agreement)> {
    let reference = find_reference_plane(frames, tol_mm)?;
    let a = agreement(planes, frames, &reference, tol_mm, min_fraction);
    Some((reference, a))
}

/// The pairings a plane set would choose (a candidate with at least `min_fraction` of its points
/// within `tol_mm` of a plane of its family, per chain the best), against the reference plane.
pub fn agreement(planes: &crate::planes::LaserPlaneSet, frames: &[FrameCandidates], reference: &ReferencePlane, tol_mm: f32, min_fraction: f32) -> Agreement {
    let classes = classify(frames, reference, tol_mm);
    let mut out = Agreement::default();
    for (f, cls) in frames.iter().zip(&classes) {
        let mut best: std::collections::HashMap<usize, (f32, Pairing)> = std::collections::HashMap::new();
        for ((c, &fam), &class) in f.candidates.iter().zip(&f.families).zip(cls) {
            if class == Pairing::Unrelated {
                continue;
            }
            if let Some((_, frac, _)) = planes.best_fit(fam, &c.points, tol_mm) {
                if frac >= min_fraction && best.get(&c.left).is_none_or(|b| frac > b.0) {
                    best.insert(c.left, (frac, class));
                }
            }
        }
        for (_, class) in best.into_values() {
            match class {
                Pairing::OnReference => out.agree += 1,
                _ => out.contradict += 1,
            }
        }
    }
    out
}

/// How tightly the stretches matched to one plane lie on it.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PlaneResidual {
    /// Index into the plane set.
    pub plane: usize,
    pub family: i8,
    /// Stretches (frame, left chain) whose best pairing matched this plane (fraction of points
    /// within the tolerance at least `min_fraction`).
    pub stretches: usize,
    pub points: usize,
    /// RMS distance of the matched stretches' points to the plane, mm (all points of the
    /// matched pairings).
    pub rms_mm: f32,
    /// RMS over the points within twice the tolerance only, the points the pipeline keeps.
    pub kept_rms_mm: f32,
}

/// Per plane, the RMS distance of the points of the stretches matched to it (the pairing with
/// the highest fit per chain, as `LaserLineDepth::process` chooses; ambiguous chains are
/// included). Tells whether a plane set's matches are tight (a true plane: the noise of the
/// line extraction) or loose (a plane that fits ghosts, or the wrong plane).
pub fn plane_fit_residuals(planes: &crate::planes::LaserPlaneSet, frames: &[FrameCandidates], tol_mm: f32, min_fraction: f32) -> Vec<PlaneResidual> {
    let mut out: Vec<PlaneResidual> = planes.planes.iter().enumerate().map(|(k, p)| PlaneResidual { plane: k, family: p.family, ..Default::default() }).collect();
    let mut sq = vec![0f64; out.len()];
    let mut kept_sq = vec![0f64; out.len()];
    let mut kept_n = vec![0usize; out.len()];
    for f in frames {
        let mut best: std::collections::HashMap<usize, (f32, usize, usize)> = std::collections::HashMap::new();
        for (ci, (c, &fam)) in f.candidates.iter().zip(&f.families).enumerate() {
            if let Some((k, frac, _)) = planes.best_fit(fam, &c.points, tol_mm) {
                if frac >= min_fraction && best.get(&c.left).is_none_or(|b| frac > b.0) {
                    best.insert(c.left, (frac, k, ci));
                }
            }
        }
        for (_, k, ci) in best.into_values() {
            out[k].stretches += 1;
            for p in &f.candidates[ci].points {
                let d = planes.planes[k].distance(*p) as f64;
                out[k].points += 1;
                sq[k] += d * d;
                if d.abs() < 2.0 * tol_mm as f64 {
                    kept_n[k] += 1;
                    kept_sq[k] += d * d;
                }
            }
        }
    }
    for (k, r) in out.iter_mut().enumerate() {
        r.rms_mm = (sq[k] / r.points.max(1) as f64).sqrt() as f32;
        r.kept_rms_mm = (kept_sq[k] / kept_n[k].max(1) as f64).sqrt() as f32;
    }
    out
}
