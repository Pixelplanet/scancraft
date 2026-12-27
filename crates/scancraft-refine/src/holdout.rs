//! The proof that new poses are better: links they have not seen are predicted better.
//!
//! The residual of links used in a solution always falls. So blocks of neighbouring frames are
//! hidden (neighbours share the same error), the rest is solved without them, each hidden frame is
//! placed by one half of its links to the rest, and the other half is predicted. "Before" does the
//! same on the stored poses, with the same links and the same weights.

use crate::graph::{solve, Link};
use crate::math::{cholesky_solve, congruent, dot, mul, Pose, M6, V6};
use crate::refine::{agrees, groups, Settings};
use glam::{DMat3, DVec3};
use rayon::prelude::*;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

const SHORT_BLOCK: usize = 5;
const LONG_BLOCKS: usize = 4;
/// Every this many short blocks one is hidden at a time.
const SHORT_EVERY: usize = 5;

/// Errors of predicted links, mm on the surface.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Predicted {
    pub links: usize,
    pub before_median: f64,
    pub before_p95: f64,
    pub after_median: f64,
    pub after_p95: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HoldOut {
    /// Blocks of five frames hidden.
    pub short: Predicted,
    /// A quarter of the pass hidden.
    pub long: Predicted,
    /// Only the few frames put right in an otherwise good pass ([`single`]).
    pub single: Predicted,
}

impl Predicted {
    pub(crate) fn of(mut pairs: Vec<(f64, f64)>) -> Self {
        let n = pairs.len();
        if n == 0 {
            return Self::default();
        }
        let at = |q: f64| ((n - 1) as f64 * q).round() as usize;
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (before_median, before_p95) = (pairs[at(0.5)].0, pairs[at(0.95)].0);
        pairs.sort_by(|a, b| a.1.total_cmp(&b.1));
        Self {
            links: n,
            before_median,
            before_p95,
            after_median: pairs[at(0.5)].1,
            after_p95: pairs[at(0.95)].1,
        }
    }

    /// Most links are predicted better; or, where only some frames stood wrong, the median is no worse
    /// and the badly predicted ones are far better.
    fn better(&self, s: &Settings) -> bool {
        let (median, p95) = (self.before_median, self.before_p95);
        let most =
            self.after_median <= s.gain_median * median && self.after_p95 <= s.gain_p95 * p95;
        let some = self.after_median <= median && self.after_p95 <= s.gain_p95_alone * p95;
        self.links >= HoldOut::LEAST_LINKS && (most || some)
    }

    fn not_worse(&self) -> bool {
        self.after_median <= self.before_median * 1.02 && self.after_p95 <= self.before_p95 * 1.02
    }
}

impl HoldOut {
    /// Fewer predicted links than this prove nothing.
    pub const LEAST_LINKS: usize = 10;

    /// The poses are nearly right already: what is gained is less than a frame's own noise.
    pub fn small_gain(&self, s: &Settings) -> bool {
        let p = &self.short;
        p.before_median - p.after_median < s.gain_mm && p.before_p95 - p.after_p95 < 2.0 * s.gain_mm
    }

    pub fn better(&self, s: &Settings) -> bool {
        !self.small_gain(s)
            && self.short.better(s)
            && if self.long.links >= Self::LEAST_LINKS {
                self.long.better(s)
            } else {
                self.long.not_worse()
            }
    }
}

/// A link's error in its held directions, mm on the surface.
fn miss_mm(l: &Link, poses: &[Pose]) -> f64 {
    let x = l.residual(poses);
    let y: V6 = std::array::from_fn(|k| if k < 3 { x[k] * l.lever } else { x[k] });
    // Only what the link holds: directions without information carry none of its error.
    let held = crate::pair::held_projection(&l.info, l.lever, &y);
    held.iter().map(|v| v * v).sum::<f64>().sqrt()
}

fn miss_mm_with(l: &Link, poses: &[Pose], h: usize, pose_h: Pose) -> f64 {
    let pa = if l.a == h { pose_h } else { poses[l.a] };
    let pb = if l.b == h { pose_h } else { poses[l.b] };
    let x = pb
        .inverse()
        .then(&pa)
        .then(&l.rel.inverse())
        .small_of(l.pivot);
    let y: V6 = std::array::from_fn(|k| if k < 3 { x[k] * l.lever } else { x[k] });
    let held = crate::pair::held_projection(&l.info, l.lever, &y);
    held.iter().map(|v| v * v).sum::<f64>().sqrt()
}

/// Places a single hidden frame `h` against fixed `poses` using stack 6×6 IRLS (`cut = 1e6`).
fn place_one(h: usize, start: Pose, poses: &[Pose], place: &[&Link]) -> Option<Pose> {
    if place.is_empty() {
        return Some(start);
    }
    let mut cur = start;
    let pose_of = |i: usize, cur: Pose| if i == h { cur } else { poses[i] };
    let middle = place
        .iter()
        .map(|l| pose_of(l.b, cur).apply(l.pivot))
        .sum::<DVec3>()
        / place.len().max(1) as f64;
    let c2 = 1e6f64 * 1e6f64;
    for _ in 0..12 {
        let mut h6 = [0.0f64; 36];
        let mut g6 = [0.0f64; 6];
        for l in place {
            let pa = pose_of(l.a, cur);
            let pb = pose_of(l.b, cur);
            let x = pb
                .inverse()
                .then(&pa)
                .then(&l.rel.inverse())
                .small_of(l.pivot);
            let info_x = mul(&l.info, &x);
            let w = (c2 / (c2 + dot(&x, &info_x))).powi(2);
            let back = DMat3::from_quat(pb.q.conjugate());
            let r = pb.apply(l.pivot) - middle;
            let cross = DMat3::from_cols(DVec3::X.cross(r), DVec3::Y.cross(r), DVec3::Z.cross(r));
            let lower = back * cross;
            let j: M6 = std::array::from_fn(|row| {
                std::array::from_fn(|col| match (row < 3, col < 3) {
                    (true, true) | (false, false) => back.col(col % 3)[row % 3],
                    (false, true) => lower.col(col)[row - 3],
                    (true, false) => 0.0,
                })
            });
            let block = congruent(&j, &l.info, &j);
            let push: V6 =
                std::array::from_fn(|c| (0..6).map(|r| j[r][c] * info_x[r]).sum::<f64>() * w);
            for (from, sign) in [(l.a, 1.0), (l.b, -1.0)] {
                if from != h {
                    continue;
                }
                for r in 0..6 {
                    g6[r] -= sign * push[r];
                    for c in 0..=r {
                        h6[r * 6 + c] += w * block[r][c];
                    }
                }
            }
        }
        for k in 0..6 {
            h6[k * 6 + k] += if k < 3 { 1.0 } else { 1e-4 };
        }
        if !cholesky_solve(&mut h6, &mut g6, 6) {
            return None;
        }
        let x: V6 = std::array::from_fn(|k| g6[k]);
        cur = Pose::small(&x, middle).then(&cur);
        let largest = x[..3]
            .iter()
            .map(|v| v.abs() * 100.0)
            .chain(x[3..].iter().map(|v| v.abs()))
            .fold(0.0f64, f64::max);
        if largest < 1e-4 {
            break;
        }
    }
    Some(cur)
}

/// The piece every frame belongs to when only `links` hold frames together, by the rule that makes
/// groups: a single link between two pieces does not hold them.
fn pieces(n: usize, links: &[Link]) -> Vec<usize> {
    let pairs: Vec<(usize, usize)> = links
        .iter()
        .filter(|l| !l.firm)
        .map(|l| (l.a, l.b))
        .collect();
    let mut of = vec![0; n];
    for (g, frames) in groups(n, &pairs, &[]).iter().enumerate() {
        frames.iter().for_each(|&i| of[i] = g);
    }
    of
}

/// Compares `before` and `after` on hidden links of the `frames` (sorted). `None` when cancelled.
pub fn holdout(
    before: &[Pose],
    after: &[Pose],
    middles: &[DVec3],
    frames: &[usize],
    links: &[Link],
    s: &Settings,
    cancel: &AtomicBool,
) -> Option<HoldOut> {
    fn noop(_: f64) {}
    holdout_inner(before, after, middles, frames, links, s, cancel, &noop)
}

/// Like [`holdout`], but reports the share of the hidden frames judged so far, 0.0..=1.0.
pub(crate) fn holdout_with_progress(
    before: &[Pose],
    after: &[Pose],
    middles: &[DVec3],
    frames: &[usize],
    links: &[Link],
    s: &Settings,
    cancel: &AtomicBool,
    progress: &(dyn Fn(f64) + Sync),
) -> Option<HoldOut> {
    holdout_inner(before, after, middles, frames, links, s, cancel, progress)
}

fn holdout_inner(
    before: &[Pose],
    after: &[Pose],
    middles: &[DVec3],
    frames: &[usize],
    links: &[Link],
    s: &Settings,
    cancel: &AtomicBool,
    progress: &(dyn Fn(f64) + Sync),
) -> Option<HoldOut> {
    let n = frames.len();
    let mut jobs: Vec<(bool, Vec<usize>)> = Vec::new();
    for first in 0..SHORT_EVERY {
        jobs.push((
            false,
            (0..n)
                .filter(|k| (k / SHORT_BLOCK) % SHORT_EVERY == first)
                .map(|k| frames[k])
                .collect(),
        ));
    }
    for q in 0..LONG_BLOCKS {
        jobs.push((
            true,
            (0..n)
                .filter(|k| k * LONG_BLOCKS / n == q)
                .map(|k| frames[k])
                .collect(),
        ));
    }
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); before.len()];
    for (idx, l) in links.iter().enumerate() {
        if !l.firm {
            adj[l.a].push(idx);
            if l.b != l.a {
                adj[l.b].push(idx);
            }
        }
    }
    let htotal: usize = jobs.iter().map(|(_, h)| h.len()).sum::<usize>().max(1);
    let hdone = AtomicUsize::new(0);
    let results: Vec<(bool, Vec<(f64, f64)>)> = jobs
        .par_iter()
        .map(|(long, hidden)| {
            let mut out = Vec::new();
            if cancel.load(Ordering::Relaxed) {
                return (*long, out);
            }
            progress(hdone.load(Ordering::Relaxed) as f64 / htotal as f64);
            let is_hidden = |i: usize| hidden.binary_search(&i).is_ok();
            let rest: Vec<Link> = links
                .iter()
                .filter(|l| !is_hidden(l.a) && !is_hidden(l.b))
                .cloned()
                .collect();
            let mut free = vec![false; before.len()];
            let shown: Vec<usize> = frames.iter().copied().filter(|i| !is_hidden(*i)).collect();
            if shown.is_empty() {
                // So few frames that one block hides them all.
                return (*long, out);
            }
            shown[1..].iter().for_each(|&i| free[i] = true);
            let Some(solved) = solve(
                after,
                &free,
                &rest,
                Some((before, middles, s.hold)),
                &s.cuts[s.cuts.len() - 1..],
                cancel,
            ) else {
                return (*long, out);
            };
            // A link the solution of the rest gave up does not hold two pieces together.
            let holding: Vec<Link> = (rest.iter().filter(|l| agrees(l, &solved.poses, s)))
                .cloned()
                .collect();
            let piece = pieces(before.len(), &holding);
            for &h in hidden {
                let k = hdone.fetch_add(1, Ordering::Relaxed) + 1;
                progress(k as f64 / htotal as f64);
                if cancel.load(Ordering::Relaxed) {
                    return (*long, out);
                }
                let mut own: Vec<&Link> = adj[h]
                    .iter()
                    .map(|&idx| &links[idx])
                    .filter(|l| {
                        (l.a == h && !is_hidden(l.b)) || (l.b == h && !is_hidden(l.a))
                    })
                    .collect();
                // Without the hidden block the rest may fall into pieces whose places to each other
                // nothing tells: only links to one of them can be predicted.
                let of = |l: &Link| piece[if l.a == h { l.b } else { l.a }];
                let mut counts = std::collections::BTreeMap::new();
                own.iter()
                    .for_each(|l| *counts.entry(of(l)).or_insert(0usize) += 1);
                let Some((&most, _)) = counts
                    .iter()
                    .max_by_key(|(p, c)| (**c, std::cmp::Reverse(**p)))
                else {
                    continue;
                };
                own.retain(|l| of(l) == most);
                if own.len() < 2 {
                    continue;
                }
                for half in 0..2 {
                    let place: Vec<&Link> = own
                        .iter()
                        .enumerate()
                        .filter(|(k, _)| k % 2 == half)
                        .map(|(_, l)| *l)
                        .collect();
                    let check: Vec<&Link> = own
                        .iter()
                        .enumerate()
                        .filter(|(k, _)| k % 2 == 1 - half)
                        .map(|(_, l)| *l)
                        .collect();
                    let mut each: Vec<[f64; 2]> = vec![[0.0; 2]; check.len()];
                    let mut ok = true;
                    for (at, poses) in [before, &solved.poses].into_iter().enumerate() {
                        // Both start where the links put the frame, not at a place one side favours.
                        let l = place[0];
                        let start = if l.a == h {
                            poses[l.b].then(&l.rel)
                        } else {
                            poses[l.a].then(&l.rel.inverse())
                        };
                        let Some(placed) = place_one(h, start, poses, &place) else {
                            ok = false;
                            break;
                        };
                        for (k, l) in check.iter().enumerate() {
                            each[k][at] = miss_mm_with(l, poses, h, placed);
                        }
                    }
                    if ok {
                        out.extend(each.iter().map(|m| (m[0], m[1])));
                    }
                }
            }
            (*long, out)
        })
        .collect();
    if cancel.load(Ordering::Relaxed) {
        return None;
    }
    let of = |want: bool| {
        Predicted::of(
            results
                .iter()
                .filter(|r| r.0 == want)
                .flat_map(|r| r.1.iter().copied())
                .collect(),
        )
    };
    Some(HoldOut {
        short: of(false),
        long: of(true),
        single: Predicted::default(),
    })
}

/// Whether frame `i` alone stands wrong among frames that are right at `poses`: placed by one half
/// of its links to them, does it predict the other half clearly better than its own pose there?
/// Gives the errors of the predicted links, before and after.
pub fn single(
    poses: &[Pose],
    i: usize,
    others: impl Fn(usize) -> bool,
    links: &[Link],
    s: &Settings,
    cancel: &AtomicBool,
) -> Option<Vec<(f64, f64)>> {
    let own: Vec<&Link> = links
        .iter()
        .filter(|l| !l.firm && ((l.a == i && others(l.b)) || (l.b == i && others(l.a))))
        .collect();
    if own.len() < 6 {
        return None;
    }
    let mut free = vec![false; poses.len()];
    free[i] = true;
    let mut out = Vec::new();
    for half in 0..2 {
        let part = |keep: usize| {
            own.iter()
                .enumerate()
                .filter(move |(k, _)| k % 2 == keep)
                .map(|(_, l)| (*l).clone())
        };
        let place: Vec<Link> = part(half).collect();
        let mut start = poses.to_vec();
        let l = &place[0];
        start[i] = if l.a == i {
            poses[l.b].then(&l.rel)
        } else {
            poses[l.a].then(&l.rel.inverse())
        };
        let placed = solve(
            &start,
            &free,
            &place,
            None,
            &s.cuts[s.cuts.len() - 1..],
            cancel,
        )?;
        out.extend(part(1 - half).map(|l| (miss_mm(&l, poses), miss_mm(&l, &placed.poses))));
    }
    let p = Predicted::of(out.clone());
    (p.after_median <= 0.5 * p.before_median
        && p.after_p95 <= p.before_p95
        && p.before_median - p.after_median > 2.0 * s.gain_mm)
        .then_some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn both_kinds_of_blocks_must_be_predicted_better() {
        let s = Settings::default();
        let of = |before: f64, after: f64, links: usize| Predicted {
            links,
            before_median: before,
            before_p95: 3.0 * before,
            after_median: after,
            after_p95: 3.0 * after,
        };
        let judged = |short, long| {
            HoldOut {
                short,
                long,
                single: Predicted::default(),
            }
            .better(&s)
        };
        let good = of(1.0, 0.1, 100);
        assert!(judged(good, good));
        assert!(
            !judged(good, of(1.0, 1.2, 100)),
            "neighbours share an error"
        );
        assert!(!judged(good, of(1.0, 1.0, 100)));
        assert!(!judged(of(1.0, 1.0, 100), good));
        // Too few long links to judge: they must at least not speak against it.
        assert!(judged(good, of(1.0, 1.0, 5)));
        assert!(!judged(good, of(1.0, 1.2, 5)));
        assert!(!judged(of(1.0, 0.1, 9), good), "too few links");
        assert!(
            !judged(of(0.04, 0.025, 100), good),
            "less than a frame's noise"
        );
    }
}
