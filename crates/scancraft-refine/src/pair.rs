//! Direct registration of two stored frames (point to plane, both directions, robust weights),
//! with what a user of the result must know: which directions the shared surface holds, how sure
//! the held ones are, how much of the overlap found a partner, whether another pose close by fits
//! as well, and how much of each frame the other one saw through.
//!
//! The registration starts at the stored relative pose, so a small residual proves nothing: a
//! wrong stored pose is a good local fit, that is why the tracker took it. [`Pair::sound`] asks for
//! all three: residual, share of the overlap with a partner, and free space both ways.

use crate::frame::{Frame, Margin, Sight};
use crate::math::{add_outer, dot, eigen, mirror, Pose, M6, V6};
use glam::{DMat3, DVec3, Vec3};

#[derive(Clone, Debug, PartialEq)]
pub struct PairSettings {
    /// Rounds from coarse to fine: farthest partner, residual beyond which a partner has no weight
    /// (mm), and iterations.
    pub rounds: Vec<(f32, f64, usize)>,
    /// Points of each frame used for the fit (evenly spread), and for the disturbed starts.
    pub points: usize,
    pub restart_points: usize,
    /// Smallest cosine between two partners' normals.
    pub same_normal: f32,
    /// Smallest mean squared part of the unit normals along a direction that the surface holds.
    pub min_normal_share: f64,
    /// ... and at least this many times what the normals' own noise pretends, measured on the pair.
    /// On plates, balls and cylinders the direction held least reaches 1.4 times at most (one pair in
    /// twenty); on parts with shape it is mostly above 2.
    pub normal_noise: f64,
    /// The same for a frame that is held by all its pairs together ([`Pair::loose_info`]). Over the
    /// three free turns of a ball the mean is 1.5 at most.
    pub free_noise: f64,
    /// A direction is held if its predicted standard deviation on the surface is below this, mm.
    pub max_held_mm: f64,
    /// Better held than this, mm, a second good fit along the direction makes the pair ambiguous; a
    /// direction held worse is then only taken as not held.
    pub surely_held_mm: f64,
    /// Real errors divided by those predicted from independent points (measured).
    pub error_scale: f64,
    /// Smallest residual taken for the noise, mm.
    pub min_noise_mm: f64,
    /// Shifts of the disturbed starts along the least held directions, mm on the surface.
    pub restarts_mm: Vec<f64>,
    /// Two fits farther apart than this are different poses, mm on the surface.
    pub different_mm: f64,
    /// A pose must fit better than any other close by with at least this many times what chance
    /// gives, or the pair is ambiguous.
    pub clear_lead: f64,
    pub margin: Margin,
    // Limits of a sound link.
    pub min_partners: usize,
    /// Smallest share of the overlap with a partner, relative to that of a typical right pair of
    /// the same pass ([`PairSettings::usual_quality`]).
    pub min_quality: f64,
    /// Share of the overlap that finds a partner in a right pair: 1 without noise. A pass measures
    /// it on its own neighbouring frames, so that the limit does not depend on the scanner's noise.
    pub usual_quality: f64,
    pub max_rms_mm: f64,
    pub max_through: f64,
}

impl Default for PairSettings {
    fn default() -> Self {
        Self {
            rounds: vec![(6.0, 4.0, 4), (4.0, 2.0, 4), (3.0, 1.2, 4), (3.0, 0.8, 8)],
            points: 1000,
            restart_points: 300,
            same_normal: 0.8,
            min_normal_share: 0.004,
            normal_noise: 1.6,
            free_noise: 1.75,
            max_held_mm: 0.25,
            surely_held_mm: 0.1,
            error_scale: 1.5,
            min_noise_mm: 0.05,
            restarts_mm: vec![-6.0, -3.0, 3.0, 6.0],
            different_mm: 1.0,
            clear_lead: 3.0,
            margin: Margin::default(),
            min_partners: 150,
            min_quality: 0.95,
            usual_quality: 1.0,
            max_rms_mm: 0.4,
            max_through: 0.003,
        }
    }
}

/// How two frames look at one relative pose.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Look {
    /// Points of either frame the other one's free-space view could judge, and those it saw through.
    pub judged: [usize; 2],
    pub through: [usize; 2],
    /// Points of either frame covered by the other's view or measured registration surface.
    pub covered: [usize; 2],
}

impl Look {
    /// The larger share of the two directions (ignoring tiny free-space samples).
    pub fn conflict(&self) -> f64 {
        (0..2)
            .map(|k| {
                if self.judged[k] < 30 || self.through[k] < 2 {
                    0.0
                } else {
                    self.through[k] as f64 / self.judged[k] as f64
                }
            })
            .fold(0.0, f64::max)
    }

    /// Per-pair conflict and the sample weight that may be pooled with other pairs. Directions
    /// with fewer than 30 judged points get no weight, so many tiny samples cannot add up to a
    /// contradiction that no single pair supports. The weighted mean of these conflicts is the
    /// aggregate rule used by group evidence and single-frame proof.
    pub fn evidence(&self) -> (f64, usize) {
        let weight = (0..2)
            .map(|k| {
                if self.judged[k] >= 30 {
                    self.judged[k]
                } else {
                    0
                }
            })
            .sum();
        (self.conflict(), weight)
    }

    pub fn total(&self) -> (usize, usize) {
        (
            self.through[0] + self.through[1],
            self.judged[0] + self.judged[1],
        )
    }

    pub fn total_covered(&self) -> usize {
        self.covered[0] + self.covered[1]
    }
}

/// The result of registering frame `a` to frame `b`.
#[derive(Clone, Debug)]
pub struct Pair {
    /// `b <- a`.
    pub rel: Pose,
    /// Middle of the shared surface, `b`'s sensor frame.
    pub pivot: DVec3,
    /// RMS distance of the shared surface from `pivot`, mm: turns times this are mm on the surface.
    pub lever: f64,
    /// Information about the motion [`Pose::small`] of `a` about `pivot` in `b`'s frame, scaled to
    /// real noise; zero in weak directions.
    pub info: M6,
    /// The same over all directions, without what the normals' noise pretends: only to tell, summed
    /// over the pairs of a frame, whether it is free. Negative where there is less than that.
    pub loose_info: M6,
    /// Directions in units of mm on the surface (turns times `lever`), least held first, with
    /// their predicted standard deviation, mm.
    pub directions: [(V6, f64); 6],
    /// How many of `directions` (the first ones) the surface does not hold.
    pub weak: usize,
    /// Share of the normal energy in the least-held direction, 0..=1.
    pub weakest_share: f64,
    pub partners: usize,
    /// Share of the judged overlap that found a partner on the same surface, 0..=1.
    pub quality: f64,
    /// Weighted RMS of the residuals, mm.
    pub rms_mm: f64,
    pub look: Look,
    /// How clearly this pose fits better than the best other one close by, in units of chance
    /// (infinite: no other found).
    pub lead: f64,
}

impl Pair {
    pub fn sound(&self, s: &PairSettings) -> bool {
        self.partners >= s.min_partners
            && self.quality >= s.min_quality * s.usual_quality
            && self.rms_mm <= s.max_rms_mm
            && self.look.conflict() <= s.max_through
            && self.lead >= s.clear_lead
            && self.weak < 4
    }

    /// A motion of `a` in `b`'s frame as mm on the shared surface (turns times `lever`).
    pub fn on_surface(&self, motion: &Pose) -> V6 {
        let x = motion.small_of(self.pivot);
        std::array::from_fn(|k| if k < 3 { x[k] * self.lever } else { x[k] })
    }

    /// The part of a motion in the held directions: degrees and mm at `pivot`.
    pub fn held_part(&self, motion: &Pose) -> (f64, f64) {
        let x = self.on_surface(motion);
        let mut y = [0.0; 6];
        for (d, _) in &self.directions[self.weak..] {
            let along = dot(d, &x);
            for k in 0..6 {
                y[k] += along * d[k];
            }
        }
        let turn = DVec3::new(y[0], y[1], y[2]).length() / self.lever.max(1e-9);
        (turn.to_degrees(), DVec3::new(y[3], y[4], y[5]).length())
    }
}

fn tukey(r: f64, c: f64) -> f64 {
    let u = r / c;
    if u.abs() >= 1.0 {
        0.0
    } else {
        (1.0 - u * u).powi(2)
    }
}

fn stride(n: usize, want: usize) -> usize {
    n.div_ceil(want.max(1)).max(1)
}

struct Normal {
    h: M6,
    g: V6,
    weight: f64,
    squares: f64,
    partners: usize,
    pivot: DVec3,
    lever: f64,
    /// Mean squared part of the partners' mean normals along any direction that comes from the
    /// noise of the normals alone.
    normal_noise: f64,
}

impl Normal {
    /// Whether the surface has shape along a direction with this eigenvalue of `h`.
    fn has_shape(&self, value: f64, s: &PairSettings) -> bool {
        let share = value / self.weight;
        share >= s.min_normal_share && share >= s.normal_noise * self.normal_noise
    }
}

/// The normal equations at `rel`, about the middle of the shared surface, turns scaled by the lever.
/// Every partner pair gives one equation with the mean of both normals: exact on a sphere of any
/// size, where the plane of one partner alone would be off by the bulge between them.
fn equations(
    a: &Frame,
    b: &Frame,
    rel: &Pose,
    gate: f32,
    cut: f64,
    want: usize,
    s: &PairSettings,
) -> Option<Normal> {
    let turn = DMat3::from_quat(rel.q);
    let back = rel.inverse();
    let turn_back = DMat3::from_quat(back.q);
    let mut rows: Vec<(DVec3, DVec3, f64, f64)> = Vec::with_capacity(2 * want);
    let mut apart: Vec<f64> = Vec::with_capacity(2 * want);
    let mut add = |p: DVec3, n: DVec3, m: DVec3, d: DVec3| {
        let mean = (n + m).normalize();
        let r = mean.dot(d);
        let w = tukey(r, cut);
        if w > 0.0 {
            rows.push((p, mean, r, w));
            apart.push((n - m).length_squared());
        }
    };
    for i in (0..a.points.len()).step_by(stride(a.points.len(), want)) {
        let p = turn * a.points[i].as_dvec3() + rel.t;
        let Some((_, j)) = b.near.nearest(p.as_vec3(), gate) else {
            continue;
        };
        let (n, m) = (turn * a.normals[i].as_dvec3(), b.normals[j].as_dvec3());
        if n.dot(m) >= s.same_normal as f64 {
            let q = b.points[j].as_dvec3();
            add((p + q) * 0.5, n, m, p - q);
        }
    }
    for j in (0..b.points.len()).step_by(stride(b.points.len(), want)) {
        let q = b.points[j].as_dvec3();
        let in_a = turn_back * q + back.t;
        let Some((_, i)) = a.near.nearest(in_a.as_vec3(), gate) else {
            continue;
        };
        let (n, m) = (turn * a.normals[i].as_dvec3(), b.normals[j].as_dvec3());
        if n.dot(m) >= s.same_normal as f64 {
            let p = turn * a.points[i].as_dvec3() + rel.t;
            add((p + q) * 0.5, n, m, p - q);
        }
    }
    let weight: f64 = rows.iter().map(|r| r.3).sum();
    if rows.len() < 12 || weight <= 0.0 {
        return None;
    }
    let pivot = rows.iter().map(|r| r.0 * r.3).sum::<DVec3>() / weight;
    let lever = (rows
        .iter()
        .map(|r| (r.0 - pivot).length_squared() * r.3)
        .sum::<f64>()
        / weight)
        .sqrt()
        .max(1.0);
    // Two partners' normals differ by the noise of both. The difference has two parts of equal size
    // along the surface, so its mean square is the median divided by ln 2 (edges do not count
    // then); the mean normal has an eighth of it in each direction.
    let half = apart.len() / 2;
    let median = *apart.select_nth_unstable_by(half, f64::total_cmp).1;
    let mut out = Normal {
        normal_noise: median / std::f64::consts::LN_2 / 8.0,
        h: [[0.0; 6]; 6],
        g: [0.0; 6],
        weight,
        squares: 0.0,
        partners: rows.len(),
        pivot,
        lever,
    };
    for (p, n, r, w) in rows {
        let c = (p - pivot).cross(n) / lever;
        let j = [c.x, c.y, c.z, n.x, n.y, n.z];
        add_outer(&mut out.h, &j, w);
        for k in 0..6 {
            out.g[k] += w * j[k] * r;
        }
        out.squares += w * r * r;
    }
    mirror(&mut out.h);
    Some(out)
}

/// The directions of `n`, least held first, their eigenvalues, predicted error, and how many are weak.
fn directions(n: &Normal, s: &PairSettings) -> ([(V6, f64); 6], [f64; 6], usize, f64) {
    let (values, vectors) = eigen(&n.h);
    let noise = (n.squares / n.weight).sqrt().max(s.min_noise_mm);
    // Both directions of the matching use the same surface twice.
    let error = |v: f64| {
        if n.has_shape(v, s) {
            s.error_scale * noise * (2.0 / v).sqrt()
        } else {
            f64::INFINITY
        }
    };
    let weak = values
        .iter()
        .take_while(|v| error(**v) > s.max_held_mm)
        .count();
    (
        std::array::from_fn(|k| (vectors[k], error(values[k]))),
        values,
        weak,
        noise,
    )
}

fn refine(
    a: &Frame,
    b: &Frame,
    start: &Pose,
    rounds: &[(f32, f64, usize)],
    want: usize,
    s: &PairSettings,
) -> Option<Pose> {
    let mut rel = *start;
    for (at, &(gate, cut, iterations)) in rounds.iter().enumerate() {
        for _ in 0..iterations {
            let n = equations(a, b, &rel, gate, cut, want, s)?;
            // Only free directions stay where they were: far from the solution every residual is
            // large, so a predicted error would call all of them badly held, and the normals of wrong
            // partners differ, which would pass for noise.
            let (values, vectors) = eigen(&n.h);
            let mut x = [0.0; 6];
            for (value, d) in values
                .iter()
                .zip(&vectors)
                .filter(|(v, _)| **v / n.weight >= s.min_normal_share)
            {
                let step = -dot(d, &n.g) / value;
                for k in 0..6 {
                    x[k] += step * d[k];
                }
            }
            let size = dot(&x, &x).sqrt();
            for v in &mut x[..3] {
                *v /= n.lever;
            }
            rel = Pose::small(&x, n.pivot).then(&rel);
            if size < if at + 1 == rounds.len() { 0.002 } else { 0.02 } {
                break;
            }
        }
    }
    Some(rel)
}

/// Free space both ways, and the share of the judged overlap that lies on the other's surface.
/// `each` gets how well every point fits (0..=1; negative where the overlap cannot be judged).
fn judge(
    a: &Frame,
    b: &Frame,
    rel: &Pose,
    want: usize,
    s: &PairSettings,
    each: &mut Vec<f32>,
) -> (Look, f64) {
    each.clear();
    let (gate, cut) = s.rounds.last().map_or((3.0, 0.8), |r| (r.0, r.1));
    let back = rel.inverse();
    let use_covers = a.sparse_view || b.sparse_view;
    let mut look = Look::default();
    let (mut fits, mut expected) = (0.0, 0usize);
    for (k, (from, to, pose)) in [(a, b, *rel), (b, a, back)].into_iter().enumerate() {
        let turn = pose.q.as_quat();
        let shift = pose.t.as_vec3();
        for i in (0..from.points.len()).step_by(stride(from.points.len(), want)) {
            let (p, n): (Vec3, Vec3) = (turn * from.points[i] + shift, turn * from.normals[i]);
            let sight = to.sight(p, n, &s.margin);
            look.judged[k] += usize::from(sight != Sight::Unknown);
            look.through[k] += usize::from(sight == Sight::Through);
            let fallback = sight == Sight::Unknown && use_covers && to.covers(p, n, &s.margin);
            if fallback {
                if let Some(before) = to.before_surface(p, &s.margin) {
                    look.judged[k] += 1;
                    look.through[k] += usize::from(before);
                }
            }
            let covered = sight != Sight::Unknown || fallback;
            look.covered[k] += usize::from(covered);
            if !covered {
                each.push(-1.0);
                continue;
            }
            let near = to.near.nearest(p, gate);
            expected += 1;
            let fit = near.map_or(0.0, |(_, j)| {
                let m = to.normals[j];
                if n.dot(m) >= s.same_normal {
                    tukey((n + m).normalize().dot(p - to.points[j]) as f64, cut)
                } else {
                    0.0
                }
            });
            fits += fit;
            each.push(fit as f32);
        }
    }
    (look, fits / expected.max(1) as f64)
}

/// How frames `a` and `b` see each other at `rel` (`b <- a`), without any fit.
pub fn look(a: &Frame, b: &Frame, rel: &Pose, s: &PairSettings) -> (Look, f64) {
    judge(a, b, rel, s.points, s, &mut Vec::new())
}

/// How clearly the first of two poses fits better, judged point by point: the summed difference in
/// units of its own scatter. A flat face fits wherever it slides, so another pose may explain nearly
/// every point; the few that hold the direction decide, if they are enough to be no chance.
fn clearly(best: &[f32], other: &[f32]) -> f64 {
    let (mut sum, mut squares) = (0.0f64, 0.0f64);
    for (x, y) in best
        .iter()
        .zip(other)
        .filter(|(x, y)| **x >= 0.0 && **y >= 0.0)
    {
        let d = (x - y) as f64;
        sum += d;
        squares += d * d;
    }
    if squares > 0.0 {
        sum / squares.sqrt()
    } else {
        0.0
    }
}

/// Registers `a` to `b` from `start` (`b <- a`). `None` when they share too little surface.
pub fn register(a: &Frame, b: &Frame, start: &Pose, s: &PairSettings) -> Option<Pair> {
    let mut rel = refine(a, b, start, &s.rounds, s.points, s)?;
    let (gate, cut) = s.rounds.last().map(|r| (r.0, r.1))?;
    let mut lead = f64::INFINITY;
    // Directions, least held first, that a pose close by proved to be not held at all.
    let mut slides = 0;
    let mut cached_n: Option<Normal> = None;
    let mut cached_look: Option<(Look, f64)> = None;
    if !s.restarts_mm.is_empty() {
        let fine = &s.rounds[s.rounds.len().saturating_sub(2)..];
        let n = equations(a, b, &rel, gate, cut, s.points, s)?;
        let (dirs, values, weak, _) = directions(&n, s);
        let hardly = dirs
            .iter()
            .take_while(|(_, error)| *error > s.surely_held_mm)
            .count()
            .max(weak);
        let (mut mine, mut its) = (Vec::new(), Vec::new());
        judge(a, b, &rel, s.restart_points, s, &mut mine);
        let mut to_check: Vec<usize> = (weak..6.min(hardly + 2)).collect();
        let mut extra_checked = false;
        let mut rel_changed = false;
        while let Some(at) = to_check.pop() {
            // Two poses are different when they differ in a direction held at least as well.
            let from = at.min(hardly);
            let apart = |p: &Pose, from_pose: &Pose| {
                let x = p.then(&from_pose.inverse()).small_of(n.pivot);
                let x: V6 = std::array::from_fn(|k| if k < 3 { x[k] * n.lever } else { x[k] });
                dirs[from..]
                    .iter()
                    .map(|(d, _)| dot(d, &x).powi(2))
                    .sum::<f64>()
                    .sqrt()
            };
            let d = &dirs[at].0;
            let mut others: Vec<Pose> = Vec::new();
            for mm in &s.restarts_mm {
                let x: V6 = std::array::from_fn(|k| d[k] * mm / if k < 3 { n.lever } else { 1.0 });
                let start = Pose::small(&x, n.pivot).then(&rel);
                let Some(other) = refine(a, b, &start, fine, s.restart_points, s) else {
                    continue;
                };
                if apart(&other, &rel) <= s.different_mm
                    || others
                        .iter()
                        .any(|o| apart(o, &other) <= s.different_mm * 0.5)
                {
                    continue;
                }
                judge(a, b, &other, s.restart_points, s, &mut its);
                // Far worse even on few points: no need to look closer.
                if clearly(&mine, &its) < s.clear_lead {
                    others.push(other);
                }
            }
            if !others.is_empty() {
                let mut fine_mine = Vec::new();
                let mut mid_fit = Vec::new();
                let mine_look = judge(a, b, &rel, s.points, s, &mut fine_mine);
                cached_look = Some(mine_look);
                for other in others {
                    let Some(other) =
                        refine(a, b, &other, &s.rounds[s.rounds.len() - 1..], s.points, s)
                    else {
                        continue;
                    };
                    if apart(&other, &rel) <= s.different_mm {
                        continue;
                    }
                    let (look, other_q) = judge(a, b, &other, s.points, s, &mut its);
                    let ahead = clearly(&fine_mine, &its);
                    let rival = ahead > -s.clear_lead
                        && ahead < s.clear_lead
                        && look.conflict() <= s.max_through;
                    if rival {
                        if at < hardly {
                            slides = slides.max(at + 1);
                        } else {
                            // Distinguish a continuous flat-face slide from a discrete rival:
                            // a flat slide stays equally good at the midpoint between the two poses.
                            let delta = other.then(&rel.inverse()).small_of(n.pivot);
                            let half: V6 = std::array::from_fn(|k| 0.5 * delta[k]);
                            let mid = Pose::small(&half, n.pivot).then(&rel);
                            let (mid_look, _) = judge(a, b, &mid, s.points, s, &mut mid_fit);
                            let smooth_slide = values[at] / n.weight < 0.05
                                && clearly(&fine_mine, &mid_fit) < 1.0
                                && mid_look.conflict() <= s.max_through;
                            if smooth_slide {
                                slides = slides.max(at + 1);
                            } else {
                                lead = lead.min(ahead);
                            }
                        }
                    } else if ahead <= -s.clear_lead {
                        // Clearly better than what the stored pose led to.
                        lead = lead.min(-ahead);
                        rel = other;
                        rel_changed = true;
                        cached_look = Some((look, other_q));
                        std::mem::swap(&mut fine_mine, &mut its);
                        judge(a, b, &rel, s.restart_points, s, &mut mine);
                    } else if at >= hardly && look.conflict() <= s.max_through {
                        lead = lead.min(ahead);
                    }
                }
            }
            if to_check.is_empty() && !extra_checked && hardly == 0 && slides >= 2 {
                extra_checked = true;
                to_check.push(2);
            }
        }
        if !rel_changed {
            cached_n = Some(n);
        }
    }
    let n = match cached_n {
        Some(n) => n,
        None => equations(a, b, &rel, gate, cut, s.points, s)?,
    };
    let (directions, dir_values, weak, noise) = directions(&n, s);
    let weakest_share = dir_values[0] / n.weight;
    let weak = weak.max(slides);
    let (look, quality) = match cached_look {
        Some(found) => found,
        None => judge(a, b, &rel, s.points, s, &mut Vec::new()),
    };
    // Information about [`Pose::small`]: x in radians and mm, so turns get the lever back.
    let mut info: M6 = [[0.0; 6]; 6];
    for (d, error) in &directions[weak..] {
        let v: V6 = std::array::from_fn(|k| if k < 3 { d[k] * n.lever } else { d[k] });
        add_outer(&mut info, &v, 1.0 / (error * error));
    }
    mirror(&mut info);
    // Everything the pair says about whether a frame is free, noise taken off. Chance lets a single
    // pair of a ball look held; over all pairs of a frame it averages out, if those that show less
    // than their noise count against it.
    let mut loose_info: M6 = [[0.0; 6]; 6];
    let pretended = s.free_noise * n.normal_noise * n.weight;
    for (value, (d, _)) in dir_values.iter().zip(&directions) {
        let v: V6 = std::array::from_fn(|k| if k < 3 { d[k] * n.lever } else { d[k] });
        let error = s.error_scale * noise;
        // Too little shape says nothing for a frame; only less than the noise speaks against it.
        let mut net = value - pretended;
        if *value < s.min_normal_share * n.weight {
            net = net.min(0.0);
        }
        add_outer(&mut loose_info, &v, net / (2.0 * error * error));
    }
    mirror(&mut loose_info);
    Some(Pair {
        loose_info,
        rel,
        pivot: n.pivot,
        lever: n.lever,
        info,
        directions,
        weak,
        weakest_share,
        partners: n.partners,
        quality,
        rms_mm: noise,
        look,
        lead,
    })
}

/// The part of `y` (mm on the surface) in the directions `info` knows something about.
pub(crate) fn held_projection(info: &M6, lever: f64, y: &V6) -> V6 {
    let scaled: M6 = std::array::from_fn(|r| {
        std::array::from_fn(|c| {
            info[r][c] / if r < 3 { lever } else { 1.0 } / if c < 3 { lever } else { 1.0 }
        })
    });
    let (values, vectors) = eigen(&scaled);
    let mut out = [0.0; 6];
    for (v, d) in values.iter().zip(&vectors) {
        if *v > 1e-9 * values[5] {
            let along = dot(d, y);
            for k in 0..6 {
                out[k] += along * d[k];
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_handful_of_points_is_no_conflict() {
        let look = |judged: usize, through: usize| Look {
            judged: [judged, 0],
            through: [through, 0],
            covered: [judged, 0],
        };
        assert_eq!(look(29, 10).conflict(), 0.0, "too few points judged");
        assert_eq!(
            look(29, 10).evidence(),
            (0.0, 0),
            "tiny samples do not pool"
        );
        assert_eq!(look(100, 1).conflict(), 0.0, "one point seen through");
        assert_eq!(look(100, 2).conflict(), 0.02);
        assert_eq!(look(100, 2).evidence(), (0.02, 100));
    }
}
