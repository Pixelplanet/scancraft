//! The whole check of a finished pass: links between frames, groups, contradictions, drift, and
//! the proof on hidden links. See [`refine_pass`].

use crate::frame::{Frame, Sight};
use crate::graph::{solve, Hold, Link};
use crate::holdout::{holdout_with_progress, single, HoldOut, Predicted};
use crate::math::{add_outer, dot, eigen, mirror, Pose, M6, V6};
use crate::pair::{look, register, Look, Pair, PairSettings};
use glam::DVec3;
use rayon::prelude::*;
use scancraft_core::Transform;
use scancraft_slam::KeyframeData;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Instant;

/// One stored frame and when it was measured. Numbers and times may start again with each session.
#[derive(Clone, Copy, Debug)]
pub struct StoredFrame<'a> {
    pub data: &'a KeyframeData,
    pub session: u32,
    pub number: u64,
    pub time_ms: u64,
}

/// Strong free-space evidence needs no similar-turn reference: 5 % seen through is far above
/// the right pairs measured at these gaps, while a lower fit alone still means NotChecked.
const GAP_FREE_SPACE_ALONE: f64 = 0.05;

#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    pub pair: PairSettings,
    /// Fewest kept frames a pass is judged with.
    pub min_frames: usize,
    /// Two frames are compared when they look at most this far apart, degrees, and at least this
    /// share of one lies where the other could measure.
    pub max_turn_deg: f64,
    pub min_overlap: f64,
    /// Partners farther away in the pass, per frame.
    pub far_partners: usize,
    /// Predicted errors at which a link loses most of its weight, from coarse to fine.
    pub cuts: Vec<f64>,
    /// A link with at least this weight agrees with the solution.
    pub agreeing: f64,
    /// Predicted error of the stored relative pose in directions the shape does not hold, mm.
    pub weak_mm: f64,
    /// How much the stored poses count where links hardly hold.
    pub hold: Hold,
    /// Pairs compared between two groups, at most.
    pub group_pairs: usize,
    /// Fewest judged points before free space counts as evidence.
    pub min_judged: usize,
    /// Two groups contradict each other when more than this share of the judged points is seen
    /// through (on top of twice what neighbouring frames of the pass see through each other) and
    /// less than `contradict_quality` of the usual overlap fits, or when much more is seen through.
    pub contradict_through: f64,
    pub contradict_quality: f64,
    pub contradict_through_alone: f64,
    /// ... or when less than this share of the usual overlap fits, although both saw surface there.
    pub contradict_quality_alone: f64,
    /// A group that contradicts the main part where it is stored may only be carried to a place where
    /// at least this much of the usual overlap fits. Over four pairs and more 1 right group in 100 is
    /// below 0.89; fewer pairs vary too much to say so.
    pub carried_quality: f64,
    /// Most of the points that may be set aside.
    pub max_set_aside: f64,
    /// A frame can move freely in a direction that all its links together hold no better than this,
    /// mm on the surface.
    pub max_free_mm: f64,
    /// Share of the frames that may have a free direction before the pass is refused.
    pub max_free: f64,
    /// A solution that moves no frame by more than this (mm on the surface) is nothing to improve.
    /// It would take out each frame's own small error, but over an open pass bend the whole by about
    /// as much (up to 0.7 mm on short passes stored within 0.05 degrees).
    pub min_move_mm: f64,
    /// Most the hidden links' median and 95 % error may be, as a share of the error before.
    pub gain_median: f64,
    pub gain_p95: f64,
    /// ... or the 95 % error alone, when the median is only no worse.
    pub gain_p95_alone: f64,
    /// Least fall of the hidden links' median, or twice that of their 95 % error, mm. Even exact
    /// poses are "improved" by a little: a solution also follows each frame's own noise.
    pub gain_mm: f64,
    /// How far a frame's move must reach beyond the scatter of its own links before moving the
    /// whole pass is allowed: the move along each held direction is divided by the error the links
    /// predict there, and the median over the moving frames must exceed this. Measured on
    /// simulated passes: fault-free small or far parts with noisy depth reach a median of 18-25
    /// (the noise gives the pair fits a common bias, and the hidden links carry the same bias),
    /// while a real drift of the same size on a well held part reaches 40-72. Zero switches the
    /// rule off.
    pub move_noise_ratio: f64,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            pair: PairSettings::default(),
            min_frames: 12,
            max_turn_deg: 50.0,
            min_overlap: 0.25,
            far_partners: 6,
            cuts: vec![300.0, 60.0, 12.0, 5.0],
            agreeing: 0.3,
            weak_mm: 0.5,
            hold: Hold {
                mm: 0.5,
                cut: 4.0,
                lever: 50.0,
            },
            group_pairs: 60,
            min_judged: 300,
            contradict_through: 0.01,
            contradict_quality: 0.95,
            contradict_through_alone: 0.005,
            contradict_quality_alone: 0.7,
            carried_quality: 0.9,
            max_set_aside: 0.5,
            max_free_mm: 0.35,
            max_free: 0.2,
            min_move_mm: 0.8,
            gain_median: 0.9,
            gain_p95: 1.0,
            gain_p95_alone: 0.5,
            gain_mm: 0.03,
            move_noise_ratio: 30.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Decision {
    /// Nothing was changed; why, in one plain sentence.
    Unchanged(String),
    Changed,
}

/// Marker in a `NotChecked` reason for a frame the evidence leaves where it was stored; the
/// summary counts those frames separately from the ones that could not be checked.
const STAYED_MARK: &str = "where it was stored";

/// The reason a pass is left as stored because every frame already fits its neighbours there;
/// the decision text matches on this prefix.
const FITS_AS_STORED: &str = "Every frame fits its neighbours as stored.";
/// The same wording without its full stop: the prefix of the caveat form the check builds when
/// frames were left unchecked or the views are sparse ("... as stored, but ...").
const FITS_AS_STORED_PREFIX: &str = "Every frame fits its neighbours as stored";

#[derive(Clone, Debug, PartialEq)]
pub enum Verdict {
    /// Belongs to the pass's main part.
    Main,
    /// Contradicts the main part; why.
    SetAside(String),
    /// Neither supported nor contradicted; why. It keeps its place relative to the frames of the
    /// main part it was stored against and moves with them, unless the evidence judges its stored
    /// place the best fit: then it stays where it was stored and the reason says so.
    NotChecked(String),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Group {
    /// Places in the list of stored frames.
    pub frames: Vec<usize>,
    /// Session, frame number and time (ms) of the first and last frame.
    pub first: (u32, u64, u64),
    pub last: (u32, u64, u64),
    pub points: usize,
    pub verdict: Verdict,
}

impl Group {
    /// Whether the evidence left these frames where they were stored (the reason says so), as
    /// opposed to frames it could not check at all: their stored place is judged the best fit on
    /// proof, so they keep it bit for bit.
    pub fn stayed_where_stored(&self) -> bool {
        matches!(&self.verdict, Verdict::NotChecked(reason) if reason.contains(STAYED_MARK))
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LinkCounts {
    /// Pairs of frames compared, those that gave a sound link, and those left out because another
    /// pose close by fits as well.
    pub tried: usize,
    pub sound: usize,
    pub ambiguous: usize,
    /// Sound links the result agrees with.
    pub agreeing: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub decision: Decision,
    /// The new pose of every frame (bit for bit the stored one where nothing changed).
    pub poses: Vec<Transform>,
    /// Frames set aside by this check (not those the user had discarded).
    pub set_aside: Vec<bool>,
    /// Whether poses were improved (of all frames, or of single ones), not only frames set aside.
    pub moved: bool,
    /// Kept frames of the main part whose new pose differs from the stored one.
    pub moved_frames: usize,
    /// Why the poses were left where they were, when frames were set aside but none moved.
    pub left_why: String,
    pub groups: Vec<Group>,
    pub holdout: Option<HoldOut>,
    pub links: LinkCounts,
    /// Motions the shape does not hold, one plain sentence each.
    pub free: Vec<String>,
    /// True when more than a tenth of the kept frames had sparse views so free space could not be
    /// checked everywhere.
    pub sparse_views: bool,
    /// True when flat surfaces dominate the kept part and 90- or 180-degree turns cannot be ruled
    /// out without a telling feature.
    pub flat_symmetry_risk: bool,
}

impl Report {
    /// Whether the check judged the pass's frames at all, as opposed to refusing it (too few
    /// frames, a shape that does not hold the scan, parts that contradict each other, …). A
    /// refused pass was not found good: it could not be judged, and the decision says why. The
    /// interface uses this to word an unchanged result honestly.
    pub fn judged(&self) -> bool {
        match self.decision {
            Decision::Changed => true,
            Decision::Unchanged(_) => self
                .groups
                .iter()
                .any(|g| matches!(g.verdict, Verdict::Main)),
        }
    }

    /// Whether the check found the pass good: left as stored because every frame fits its
    /// neighbours, with no frame left unchecked and no sparse views. A changed pass, a refusal
    /// and a pass only partly judged are all `false` — the interface must never say "good" for
    /// those ([`Report::judged`] says whether it was judged at all).
    pub fn found_good(&self) -> bool {
        let Decision::Unchanged(why) = &self.decision else {
            return false;
        };
        why.starts_with(FITS_AS_STORED_PREFIX)
            && !self.sparse_views
            && self.groups.iter().all(|g| {
                !matches!(&g.verdict, Verdict::NotChecked(reason) if !reason.contains(STAYED_MARK))
            })
    }

    /// Whether the pass was only **partly** judged: left as stored because every frame fits its
    /// neighbours, but some frames could not be checked against the rest of the pass (or the
    /// views are too sparse to check the empty space everywhere), so it was not found good
    /// either. The interface words this honestly: neither "good" nor "could not be judged".
    pub fn partly_judged(&self) -> bool {
        let Decision::Unchanged(why) = &self.decision else {
            return false;
        };
        why.starts_with(FITS_AS_STORED_PREFIX) && !self.found_good()
    }

    /// The frames with the new poses, those set aside marked as discarded. Points are untouched.
    pub fn apply(&self, frames: &[KeyframeData]) -> Vec<KeyframeData> {
        frames
            .iter()
            .enumerate()
            .map(|(i, f)| KeyframeData {
                pose: self.poses[i],
                discarded: f.discarded || self.set_aside[i],
                ..f.clone()
            })
            .collect()
    }

    /// The frames with the new poses, those set aside marked as discarded, **moving** the given
    /// frames: their points are moved into the result, not cloned, so applying a report to the
    /// only copy of the frames costs no second copy of their points. See [`Report::apply`].
    pub fn apply_owned(&self, frames: Vec<KeyframeData>) -> Vec<KeyframeData> {
        frames
            .into_iter()
            .enumerate()
            .map(|(i, f)| KeyframeData {
                pose: self.poses[i],
                discarded: f.discarded || self.set_aside[i],
                ..f
            })
            .collect()
    }

    /// One honest summary sentence matching the decision, unchecked frames, and shape warnings.
    pub fn summary(&self) -> String {
        fn count(n: usize) -> String {
            format!("{n} frame{}", if n == 1 { "" } else { "s" })
        }
        let out = match &self.decision {
            Decision::Unchanged(why) => format!("Unchanged. {why}"),
            Decision::Changed => {
                let (_main_frames, aside_frames, unchecked_frames, stayed_frames) =
                    if self.groups.is_empty() {
                        let aside = self.set_aside.iter().filter(|a| **a).count();
                        (self.poses.len().saturating_sub(aside), aside, 0, 0)
                    } else {
                        let (mut m, mut a, mut u, mut t) = (0usize, 0usize, 0usize, 0usize);
                        for g in &self.groups {
                            match &g.verdict {
                                Verdict::Main => m += g.frames.len(),
                                Verdict::SetAside(_) => a += g.frames.len(),
                                Verdict::NotChecked(reason) => {
                                    if reason.contains(STAYED_MARK) {
                                        t += g.frames.len();
                                    } else {
                                        u += g.frames.len();
                                    }
                                }
                            }
                        }
                        (m, a, u, t)
                    };
                let moved = self.moved_frames;
                let has_weak = self.free.iter().any(|line| {
                    if line.contains("weakly") {
                        return true;
                    }
                    let mut parts = line.split_whitespace();
                    match (
                        parts.next().and_then(|s| s.parse::<usize>().ok()),
                        parts.nth(1).and_then(|s| s.parse::<usize>().ok()),
                    ) {
                        (Some(k), Some(total)) if total > 0 => k * 20 >= total,
                        _ => false,
                    }
                });
                let undetermined_frames: usize = self
                    .groups
                    .iter()
                    .filter(|g| {
                        matches!(
                            &g.verdict,
                            Verdict::NotChecked(reason)
                                if reason.contains("place could not be determined")
                        )
                    })
                    .map(|g| g.frames.len())
                    .sum();
                let unchecked = if unchecked_frames == 0 {
                    String::new()
                } else if undetermined_frames == unchecked_frames {
                    let (where_was, whose) = if unchecked_frames == 1 {
                        ("it was", "its")
                    } else {
                        ("they were", "their")
                    };
                    format!(
                        ", {} not checked (left where {where_was}; {whose} place could not be determined)",
                        count(unchecked_frames)
                    )
                } else if undetermined_frames > 0 {
                    let (where_was, whose) = if undetermined_frames == 1 {
                        ("it was", "its")
                    } else {
                        ("they were", "their")
                    };
                    format!(
                        ", {} not checked ({} left where {where_was}; {whose} place could not be determined)",
                        count(unchecked_frames),
                        count(undetermined_frames)
                    )
                } else {
                    format!(", {} not checked", count(unchecked_frames))
                };
                let stayed = if stayed_frames == 0 {
                    String::new()
                } else {
                    let where_was = if stayed_frames == 1 {
                        "it was"
                    } else {
                        "they were"
                    };
                    format!(", {} left where {where_was} stored", count(stayed_frames))
                };
                let mut text = if !self.moved || moved == 0 {
                    let why = if self.left_why.is_empty() {
                        String::new()
                    } else {
                        format!(" {}", self.left_why)
                    };
                    format!(
                        "Changed. {} set aside{}, the others left exactly where they were.{why}",
                        count(aside_frames),
                        unchecked
                    )
                } else if aside_frames == 0 {
                    format!(
                        "Changed. {} moved to a better place{unchecked}{stayed}.",
                        count(moved)
                    )
                } else {
                    format!(
                        "Changed. {} set aside, {} moved to a better place{unchecked}{stayed}.",
                        count(aside_frames),
                        count(moved)
                    )
                };
                // At most one sentence on what stays uncertain and what the user can do.
                let uncertainty = if self.flat_symmetry_risk {
                    Some(" Flat surfaces dominate this pass, so 90- or 180-degree turns cannot be ruled out; a telling feature in the scan would settle it.")
                } else if self.sparse_views {
                    Some(" Some frames have too few depth points, so empty space could not be checked everywhere.")
                } else if has_weak {
                    Some(" The shape holds one direction only weakly, so small drift may remain.")
                } else {
                    None
                };
                if let Some(sentence) = uncertainty {
                    text.push_str(sentence);
                }
                text
            }
        };
        out
    }
}

/// The check was cancelled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cancelled;

/// Progress of a check: the stage and the share done, 0.0..=1.0. The share never goes backwards,
/// and the callback fires at least every second while the check works.
#[derive(Clone, Copy, Debug)]
pub struct Progress {
    pub stage: &'static str,
    pub done: f64,
}

/// Calls the progress callback. The share done never goes backwards; a share that advanced or
/// half a second since the last call fires it. Each `run` works in its own share of the whole
/// check, so a strict second try continues where the first left off instead of going back.
struct Reporter<'a> {
    f: &'a (dyn Fn(Progress) + Sync),
    /// Last share reported, when, and the base and span the current `run` works in.
    state: Mutex<(f64, Instant, f64, f64)>,
}

impl<'a> Reporter<'a> {
    fn new(f: &'a (dyn Fn(Progress) + Sync)) -> Self {
        Self {
            f,
            state: Mutex::new((-1.0, Instant::now(), 0.0, 1.0)),
        }
    }

    /// The share of the whole check one `run` call works in: its local 0..=1 maps to
    /// base..base+span.
    fn set_scale(&self, base: f64, span: f64) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.2 = base;
        st.3 = span;
    }

    fn emit_global(&self, stage: &'static str, done: f64) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let now = Instant::now();
        if done < st.0 - 1e-9 {
            return;
        }
        let first = st.0 < 0.0;
        if !first && done <= st.0 + 0.004 && now.duration_since(st.1).as_secs_f64() < 0.5 {
            return;
        }
        if done > st.0 {
            st.0 = done;
        }
        st.1 = now;
        (self.f)(Progress {
            stage,
            done: st.0.max(0.0),
        });
    }

    /// `done` local to the current `run`, mapped into its share of the whole check.
    fn emit(&self, stage: &'static str, done: f64) {
        let (base, span) = {
            let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            (st.2, st.3)
        };
        self.emit_global(stage, base + span * done);
    }
}

struct Pass<'a> {
    stored: &'a [StoredFrame<'a>],
    /// Places of the kept frames; everything below counts in kept frames.
    kept: Vec<usize>,
    frames: Vec<Frame<'a>>,
    poses: Vec<Pose>,
    /// How many time or numbering gaps are before each kept frame, for a constant-time span query.
    gap_prefix: Vec<usize>,
    s: &'a Settings,
    cancel: &'a AtomicBool,
    reporter: Reporter<'a>,
}

/// How much of frame `a` lies where `b` could measure surface, 0..=1.
fn overlap(a: &Frame, b: &Frame, rel: &Pose, s: &Settings) -> f64 {
    let (turn, shift) = (rel.q.as_quat(), rel.t.as_vec3());
    let use_covers = a.sparse_view || b.sparse_view;
    let step = a.points.len().div_ceil(80).max(1);
    let (mut shared, mut all) = (0usize, 0usize);
    for k in (0..a.points.len()).step_by(step) {
        let q = turn * a.points[k] + shift;
        let n = turn * a.normals[k];
        shared += usize::from(
            b.sight(q, n, &s.pair.margin) != Sight::Unknown
                || (use_covers && b.covers(q, n, &s.pair.margin)),
        );
        all += 1;
    }
    shared as f64 / all.max(1) as f64
}

/// `count` values spread evenly over `list`.
fn spread<T: Copy>(list: &[T], count: usize) -> Vec<T> {
    if list.len() <= count {
        return list.to_vec();
    }
    (0..count)
        .map(|k| list[k * (list.len() - 1) / (count - 1).max(1)])
        .collect()
}

impl Pass<'_> {
    fn cancelled(&self) -> Result<(), Cancelled> {
        if self.cancel.load(Ordering::Relaxed) {
            Err(Cancelled)
        } else {
            Ok(())
        }
    }

    fn rel(&self, poses: &[Pose], a: usize, b: usize) -> Pose {
        poses[b].inverse().then(&poses[a])
    }

    /// Whether the stored frames between `a` and `b` contain a gap in time or numbering.
    fn spans_gap(&self, a: usize, b: usize) -> bool {
        let (lo, hi) = if a < b { (a, b) } else { (b, a) };
        self.gap_prefix[hi] > self.gap_prefix[lo]
    }

    /// For every frame, the later frames that share surface with it at `poses`. `lo` and `span`
    /// are the share of the check this search works in, for the progress callback.
    fn neighbours(&self, poses: &[Pose], lo: f64, span: f64) -> Result<Vec<Vec<usize>>, Cancelled> {
        let n = self.frames.len();
        let done = AtomicUsize::new(0);
        (0..n)
            .into_par_iter()
            .map(|i| {
                self.cancelled()?;
                let near: Vec<usize> = (i + 1..n)
                    .filter(|&j| {
                        let rel = self.rel(poses, i, j);
                        rel.angle_deg() <= self.s.max_turn_deg
                            && overlap(&self.frames[i], &self.frames[j], &rel, self.s)
                                >= self.s.min_overlap
                    })
                    .collect();
                let k = done.fetch_add(1, Ordering::Relaxed) + 1;
                self.reporter
                    .emit("Checking frame pairs", lo + span * k as f64 / n as f64);
                Ok(near)
            })
            .collect()
    }

    /// The pairs to register: the next frames, and some farther away spread over all that share
    /// surface.
    fn choose(&self, neighbours: &[Vec<usize>]) -> Vec<(usize, usize)> {
        let mut pairs = Vec::new();
        for (i, all) in neighbours.iter().enumerate() {
            let near = |j: &&usize| matches!(**j - i, 1 | 2 | 4 | 8);
            pairs.extend(all.iter().filter(near).map(|&j| (i, j)));
            let far: Vec<usize> = all
                .iter()
                .copied()
                .filter(|j| j - i > 4 && j - i != 8)
                .collect();
            pairs.extend(
                spread(&far, self.s.far_partners)
                    .into_iter()
                    .map(|j| (i, j)),
            );
        }
        pairs
    }

    fn register(
        &self,
        poses: &[Pose],
        pairs: &[(usize, usize)],
        lo: f64,
        span: f64,
    ) -> Result<Vec<Option<Pair>>, Cancelled> {
        let total = pairs.len().max(1);
        let done = AtomicUsize::new(0);
        let found = pairs
            .par_iter()
            .map(|&(a, b)| {
                self.cancelled()?;
                let pair = register(
                    &self.frames[a],
                    &self.frames[b],
                    &self.rel(poses, a, b),
                    &self.s.pair,
                );
                let k = done.fetch_add(1, Ordering::Relaxed) + 1;
                self.reporter
                    .emit("Checking frame pairs", lo + span * k as f64 / total as f64);
                Ok(pair)
            })
            .collect::<Result<Vec<_>, Cancelled>>()?;
        Ok(found)
    }

    /// Looks at the pairs between two sets of frames: free space and fit, summed up.
    fn between(
        &self,
        poses: &[Pose],
        a: &[usize],
        b: &[usize],
        usual: &Usual,
        view: &ViewExpectation,
    ) -> Evidence {
        let mut pairs: Vec<(usize, usize)> = Vec::new();
        for &i in a {
            for &j in b {
                let rel = self.rel(poses, i, j);
                if i != j && rel.angle_deg() <= self.s.max_turn_deg {
                    pairs.push((i, j));
                }
            }
        }
        // Of many pairs an even spread, then those that share surface.
        let pairs = spread(&pairs, self.s.group_pairs * 8);
        let mut shared: Vec<(usize, usize)> = pairs
            .par_iter()
            .copied()
            .filter(|&(i, j)| {
                let rel = self.rel(poses, i, j);
                overlap(&self.frames[i], &self.frames[j], &rel, self.s) >= self.s.min_overlap
                    || overlap(&self.frames[j], &self.frames[i], &rel.inverse(), self.s)
                        >= self.s.min_overlap
            })
            .collect();
        shared = spread(&shared, self.s.group_pairs);
        let looks: Vec<(Look, f64, Option<(f64, f64)>, bool)> = shared
            .par_iter()
            .map(|&(i, j)| {
                let rel = self.rel(poses, i, j);
                let (l, q) = look(&self.frames[i], &self.frames[j], &rel, &self.s.pair);
                let gap = self.spans_gap(i, j);
                // Only an independent, similar-turn reference may condemn a gap pair.
                let reference = if gap {
                    view.reference_at(rel.angle_deg())
                } else {
                    Some((usual.quality, usual.through))
                };
                (l, q, reference, gap)
            })
            .collect();
        let mut e = Evidence::default();
        for (l, quality, reference, gap) in looks {
            e.add(l, quality, reference, gap);
        }
        e
    }

    /// Deterministically samples overlapping pairs inside `group` at `poses` and returns
    /// `(judged_pairs, contradicting_pairs)`. A cross-gap pair without a similar-turn reference
    /// counts only when its seen-through share passes the strong free-space rule.
    fn self_contradictions(
        &self,
        group: &[usize],
        poses: &[Pose],
        usual: &Usual,
        view: &ViewExpectation,
    ) -> (usize, Vec<(usize, usize)>) {
        const MAX_CHECK: usize = 600;
        let mut cand: Vec<(usize, usize)> = Vec::new();
        for (ia, &a) in group.iter().enumerate() {
            for &b in &group[ia + 1..] {
                if self.rel(poses, a, b).angle_deg() <= self.s.max_turn_deg {
                    cand.push((a, b));
                }
            }
        }
        let cand = spread(&cand, MAX_CHECK * 4);
        let shared: Vec<(usize, usize)> = cand
            .par_iter()
            .copied()
            .filter(|&(a, b)| {
                let rel = self.rel(poses, a, b);
                overlap(&self.frames[a], &self.frames[b], &rel, self.s) >= self.s.min_overlap
                    || overlap(&self.frames[b], &self.frames[a], &rel.inverse(), self.s)
                        >= self.s.min_overlap
            })
            .collect();
        let sampled = spread(&shared, MAX_CHECK);
        let checked: Vec<((usize, usize), Look)> = sampled
            .par_iter()
            .map(|&(a, b)| {
                let (l, _) = look(
                    &self.frames[a],
                    &self.frames[b],
                    &self.rel(poses, a, b),
                    &self.s.pair,
                );
                ((a, b), l)
            })
            .collect();
        let ordinary_limit = usual.limits(&self.s.pair).max_through;
        let mut judged = 0usize;
        let mut bad = Vec::new();
        for ((a, b), l) in checked {
            let rel = self.rel(poses, a, b);
            let limit = if self.spans_gap(a, b) {
                match view.reference_at(rel.angle_deg()) {
                    Some((_, through)) => Some(self.s.pair.max_through + 2.0 * through),
                    None => Some(GAP_FREE_SPACE_ALONE),
                }
            } else {
                Some(ordinary_limit)
            };
            let Some(limit) = limit else { continue };
            let (conflict, weight) = l.evidence();
            if weight > 0 {
                judged += 1;
                if conflict > limit {
                    bad.push((a, b));
                }
            }
        }
        (judged, bad)
    }

    /// Where the group `part` may stand when the main part stands at `poses`, the likeliest place
    /// first. The tracker placed the group by the frames it knew, and which of them counted most is
    /// not stored: the one that shares most surface, its neighbours in time, or one that stays where
    /// it is (the main part may have jumped just before the group). If they share no surface at all,
    /// nothing tells these apart: then it follows the frame before it, as the tracker cannot have
    /// placed it by surface it did not see. Among the places that do not contradict, the one the
    /// evidence fits best comes first, so a group whose stored place fits best stays where it was
    /// stored instead of being carried off by a far frame's correction.
    fn places(
        &self,
        part: &[usize],
        main: &[usize],
        poses: &[Pose],
        usual: &Usual,
        view: &ViewExpectation,
    ) -> Vec<Place> {
        let seen = spread(part, 12);
        let shared: Vec<f64> = main
            .par_iter()
            .map(|&m| {
                let of = |&g: &usize| {
                    let rel = self.rel(&self.poses, m, g);
                    if rel.angle_deg() > self.s.max_turn_deg {
                        return 0.0;
                    }
                    overlap(&self.frames[m], &self.frames[g], &rel, self.s)
                };
                seen.iter().map(of).sum::<f64>()
            })
            .collect();
        let most = (0..main.len())
            .filter(|&k| shared[k] >= self.s.min_overlap)
            .max_by(|&a, &b| shared[a].total_cmp(&shared[b]).then(b.cmp(&a)));
        let after = main.partition_point(|&m| m < part[0]);
        let stays = main.iter().position(|&m| poses[m] == self.poses[m]);
        let nearest = [most, after.checked_sub(1), Some(after), stays];
        let middle = part[part.len() / 2];
        let mut places: Vec<Place> = Vec::new();
        for from in nearest
            .iter()
            .flatten()
            .filter_map(|&k| main.get(k))
            .copied()
        {
            let motion = poses[from].then(&self.poses[from].inverse());
            let motion = (poses[from] != self.poses[from]).then_some(motion);
            let at = |motion: &Option<Pose>, i: usize| match motion {
                Some(m) => m.then(&self.poses[i]),
                None => self.poses[i],
            };
            let known = places.iter().any(|p| {
                moved_mm(
                    &at(&p.motion, middle),
                    &at(&motion, middle),
                    self.frames[middle].centre.as_dvec3(),
                    self.s.hold.lever,
                ) <= self.s.pair.different_mm
            });
            if known {
                continue;
            }
            let mut there = poses.to_vec();
            part.iter().for_each(|&i| there[i] = at(&motion, i));
            let evidence = self.between(&there, part, main, usual, view);
            places.push(Place {
                from,
                motion,
                contradicts: evidence.contradicts_for(part.len(), self.s, usual),
                evidence,
            });
        }
        // Contradicted where it is stored: a place it was carried to must really fit then.
        // Single- and two-frame groups vary as much as one noisy frame (the 0.80 local-quality
        // floor), so the tight 0.90 carried-quality bar only applies to groups of three or more.
        if places.iter().any(|p| p.contradicts && p.motion.is_none()) {
            let (carried_q, min_fit) = if part.len() <= 2 {
                (
                    (self.s.carried_quality - 0.10).max(self.s.contradict_quality_alone),
                    2 * self.s.min_judged,
                )
            } else {
                (self.s.carried_quality, self.s.min_judged)
            };
            for p in &mut places {
                let e = &p.evidence;
                let poor = e
                    .quality_reference(usual)
                    .is_some_and(|(q, expected, fit)| q < carried_q * expected && fit >= min_fit);
                p.contradicts |= poor && e.referenced_pair_count() >= 4;
            }
        }
        // Places that do not contradict first, and among them the one the evidence fits best: a
        // group whose stored place fits the settled frames better than any carried place stays
        // where it was stored instead of being carried further off (review finding 6). Places that
        // contradict keep their listed order, and so do silent ties (nothing judged), so a group
        // with no evidence either way still follows the main part it was stored against.
        places.sort_by(|a, b| {
            a.contradicts.cmp(&b.contradicts).then_with(|| {
                if a.contradicts {
                    std::cmp::Ordering::Equal
                } else {
                    b.evidence.quality().total_cmp(&a.evidence.quality())
                }
            })
        });
        // Rule: a raw fit difference across a gap never moves a group. Only right views at a
        // similar turn can show that another place fits clearly better; without that independent
        // reference the stored place stays and the group is NotChecked.
        if let Some(stored) = places
            .iter()
            .position(|p| p.motion.is_none() && !p.contradicts && p.evidence.has_gap)
        {
            let min_fit = if part.len() <= 2 {
                2 * self.s.min_judged
            } else {
                self.s.min_judged
            };
            let reference = |e: &Evidence| {
                e.quality_reference(usual)
                    .filter(|(_, _, fit)| *fit >= min_fit)
                    .map(|(q, expected, _)| q / expected.max(1e-9))
            };
            let stored_ref = reference(&places[stored].evidence);
            let mut best: Option<(usize, f64)> = None;
            for (i, p) in places.iter().enumerate() {
                if i == stored || p.contradicts {
                    continue;
                }
                let (Some(a), Some(b)) = (stored_ref, reference(&p.evidence)) else {
                    continue;
                };
                let score = b - a;
                if score > 0.05 && best.map_or(true, |(_, old)| score > old) {
                    best = Some((i, score));
                }
            }
            let chosen = best.map_or(stored, |(i, _)| i);
            if chosen != 0 {
                places.swap(0, chosen);
            }
        }
        places
    }
}

/// Where a group may stand once the main part has moved: it keeps its stored place relative to one
/// of the main part's frames.
struct Place {
    from: usize,
    /// `None`: that frame stayed.
    motion: Option<Pose>,
    evidence: Evidence,
    contradicts: bool,
}

/// The first frame of `main` that stands at `stored` as `solved` has it, seen from most of the
/// frames after it. A single wrong first frame is not one.
fn first_right(
    main: &[usize],
    stored: &[Pose],
    solved: &[Pose],
    middle: impl Fn(usize) -> DVec3,
    s: &Settings,
) -> usize {
    const AFTER: usize = 8;
    let rel = |poses: &[Pose], a: usize, b: usize| poses[b].inverse().then(&poses[a]);
    let right = |at: usize| {
        let i = main[at];
        let after = &main[at + 1..main.len().min(at + 1 + AFTER)];
        let agree = after.iter().filter(|&&j| {
            moved_mm(
                &rel(stored, i, j),
                &rel(solved, i, j),
                middle(i),
                s.hold.lever,
            ) <= s.pair.different_mm
        });
        agree.count() * 2 > after.len()
    };
    let at = (0..main.len().saturating_sub(AFTER / 2)).find(|&at| right(at));
    main[at.unwrap_or(0)]
}

/// What the pairs between two groups say together.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Evidence {
    pub pairs: usize,
    /// Weighted mean of the per-pair guarded conflicts, and its valid sample weight.
    pub through: f64,
    pub judged: usize,
    pub fit_judged: usize,
    pub fits: f64,
    /// Whether any compared pair spans a gap, and the weighted free-space sample on gap pairs
    /// without an independent similar-turn reference. It is used only by the strong free-space
    /// rule, never for a fit verdict.
    pub has_gap: bool,
    pub gap_through: f64,
    pub gap_judged: usize,
    /// Pair counts eligible for each negative rule; raw `pairs` also includes unreferenced gaps.
    pub referenced_pairs: usize,
    pub unreferenced_gap_pairs: usize,
    /// Only points with an independent right-view reference may condemn a place. Ordinary
    /// pairs always have one; a gap pair has one only when this pass measured right views at a
    /// similar turn.
    pub referenced_fit_judged: usize,
    pub referenced_fits: f64,
    pub referenced_expected_fits: f64,
    pub referenced_judged: usize,
    pub referenced_through: f64,
    pub referenced_expected_through: f64,
}

impl Evidence {
    fn add(&mut self, l: Look, quality: f64, reference: Option<(f64, f64)>, gap: bool) {
        let (pair_conflict, weight) = l.evidence();
        let fit_judged = l.total_covered();
        self.pairs += 1;
        self.through += pair_conflict * weight as f64;
        self.judged += weight;
        self.fit_judged += fit_judged;
        self.fits += quality * fit_judged as f64;
        self.has_gap |= gap;
        if gap && reference.is_none() {
            self.unreferenced_gap_pairs += 1;
            self.gap_through += pair_conflict * weight as f64;
            self.gap_judged += weight;
        }
        if let Some((expected_q, expected_t)) = reference {
            self.referenced_pairs += 1;
            self.referenced_fit_judged += fit_judged;
            self.referenced_fits += quality * fit_judged as f64;
            self.referenced_expected_fits += expected_q * fit_judged as f64;
            self.referenced_judged += weight;
            self.referenced_through += pair_conflict * weight as f64;
            self.referenced_expected_through += 2.0 * expected_t * weight as f64;
        }
    }

    fn conflict(&self) -> f64 {
        self.through / self.judged.max(1) as f64
    }

    fn referenced_pair_count(&self) -> usize {
        if self.has_gap {
            self.referenced_pairs
        } else {
            self.pairs
        }
    }

    fn quality(&self) -> f64 {
        self.fits / self.fit_judged.max(1) as f64
    }

    /// Actual fit, expected fit and sample count that may be used as negative evidence.
    fn quality_reference(&self, usual: &Usual) -> Option<(f64, f64, usize)> {
        if !self.has_gap {
            return Some((self.quality(), usual.quality, self.fit_judged));
        }
        (self.referenced_fit_judged > 0).then(|| {
            (
                self.referenced_fits / self.referenced_fit_judged as f64,
                self.referenced_expected_fits / self.referenced_fit_judged as f64,
                self.referenced_fit_judged,
            )
        })
    }

    /// Actual seen-through share, its allowed share and sample count for free-space evidence.
    fn through_reference(&self, usual: &Usual) -> Option<(f64, f64, usize)> {
        if !self.has_gap {
            return Some((self.conflict(), 2.0 * usual.through, self.judged));
        }
        (self.referenced_judged > 0).then(|| {
            (
                self.referenced_through / self.referenced_judged as f64,
                self.referenced_expected_through / self.referenced_judged as f64,
                self.referenced_judged,
            )
        })
    }

    /// The fit expected from right views with the same difference, not just from neighbours.
    fn expected_quality(&self, usual: &Usual) -> f64 {
        if !self.has_gap {
            return usual.quality;
        }
        self.quality_reference(usual)
            .map(|(_, expected, _)| expected)
            .unwrap_or(usual.quality)
    }

    /// The share seen through that right views at the same difference allow.
    fn expected_through(&self, usual: &Usual) -> f64 {
        if !self.has_gap {
            return 2.0 * usual.through;
        }
        self.through_reference(usual)
            .map(|(_, expected, _)| expected)
            .unwrap_or(2.0 * usual.through)
    }

    /// Seen-through surface on a gap pair with no similar-turn reference can condemn by itself.
    /// Pairs that do have a reference are judged by that reference instead, however high their
    /// raw seen-through share is.
    fn strong_gap_free_for(&self, group_len: usize, s: &Settings) -> bool {
        if !self.has_gap || (group_len <= 2 && self.unreferenced_gap_pairs < 4) {
            return false;
        }
        let scale = if group_len <= 2 { 2 } else { 1 };
        self.gap_judged >= scale * s.min_judged
            && self.gap_through / self.gap_judged.max(1) as f64
                > scale as f64 * GAP_FREE_SPACE_ALONE
    }

    fn contradicts_by_free_for(&self, group_len: usize, s: &Settings, usual: &Usual) -> bool {
        let scale = if group_len <= 2 { 2 } else { 1 };
        let min_judged = scale * s.min_judged;
        let through_scale = scale as f64;
        if !self.has_gap {
            if group_len <= 2 && self.referenced_pair_count() < 4 {
                return false;
            }
            let has_free = self.judged >= min_judged;
            let has_fit = self.fit_judged >= min_judged;
            let through = self.conflict() - self.expected_through(usual);
            return has_free
                && (through > through_scale * s.contradict_through_alone
                    || (has_fit
                        && through > through_scale * s.contradict_through
                        && self.quality() < s.contradict_quality * self.expected_quality(usual)));
        }
        // Low agreement across a gap is not proof. A large seen-through share is different:
        // it is surface where the other views measured empty space, so it can condemn alone.
        let strong_gap_free = self.strong_gap_free_for(group_len, s);
        let referenced_free = (group_len > 2 || self.referenced_pair_count() >= 4)
            && self
                .through_reference(usual)
                .is_some_and(|(conflict, expected_through, judged)| {
                    let quality = self.quality_reference(usual);
                    let has_free = judged >= min_judged;
                    let has_fit = quality.is_some_and(|(_, _, fit)| fit >= min_judged);
                    let through = conflict - expected_through;
                    has_free
                        && (through > through_scale * s.contradict_through_alone
                            || (has_fit
                                && through > through_scale * s.contradict_through
                                && quality.is_some_and(|(q, expected, _)| {
                                    q < s.contradict_quality * expected
                                })))
                });
        strong_gap_free || referenced_free
    }

    fn contradicts_for(&self, group_len: usize, s: &Settings, usual: &Usual) -> bool {
        let min_fit = if group_len <= 2 {
            2 * s.min_judged
        } else {
            s.min_judged
        };
        let q_bar = if group_len <= 2 {
            (s.contradict_quality_alone - 0.05).max(0.5)
        } else {
            s.contradict_quality_alone
        };
        if !self.has_gap {
            if group_len <= 2 && self.referenced_pair_count() < 4 {
                return false;
            }
            let has_fit = self.fit_judged >= min_fit;
            return self.contradicts_by_free_for(group_len, s, usual)
                || (has_fit && self.quality() < q_bar * self.expected_quality(usual));
        }
        let free = self.contradicts_by_free_for(group_len, s, usual);
        let Some((quality, expected, fit)) = self.quality_reference(usual) else {
            return free;
        };
        if group_len <= 2 && self.referenced_pair_count() < 4 {
            return free;
        }
        free || (fit >= min_fit && quality < q_bar * expected)
    }

    #[cfg(test)]
    fn contradicts_by_free(&self, s: &Settings, usual: &Usual) -> bool {
        self.contradicts_by_free_for(3, s, usual)
    }

    #[cfg(test)]
    fn contradicts(&self, s: &Settings, usual: &Usual) -> bool {
        self.contradicts_for(3, s, usual)
    }
}

/// Links between two groups, their frames on either side, and pairs against.
#[derive(Default)]
struct Between {
    links: usize,
    from: Vec<usize>,
    to: Vec<usize>,
    against: usize,
}

/// Groups of frames that hold on to each other: every frame of a group has two agreeing links into
/// it, and two groups with three agreeing links between different frames are one. Pairs `against`
/// saw through each other: where there are more than one for every `FOR_ONE_AGAINST` links, the
/// links are the chance of a part that looks alike from two sides.
pub(crate) fn groups(
    n: usize,
    links: &[(usize, usize)],
    against: &[(usize, usize)],
) -> Vec<Vec<usize>> {
    const FOR_ONE_AGAINST: usize = 4;
    let list = |pairs: &[(usize, usize)]| {
        let mut near: Vec<Vec<usize>> = vec![Vec::new(); n];
        for &(a, b) in pairs {
            near[a].push(b);
            near[b].push(a);
        }
        near
    };
    let (near, far) = (list(links), list(against));
    let mut of = vec![usize::MAX; n];
    let mut count = 0;
    for &(a, b) in links {
        // Two linked frames with a common partner start a group.
        if of[a] != usize::MAX || of[b] != usize::MAX {
            continue;
        }
        let Some(&c) = near[a]
            .iter()
            .find(|c| near[b].contains(c) && of[**c] == usize::MAX)
        else {
            continue;
        };
        let g = count;
        count += 1;
        let mut open = vec![a, b, c];
        for &i in &open {
            of[i] = g;
        }
        while let Some(i) = open.pop() {
            for &j in &near[i] {
                let inside = |list: &[usize]| list.iter().filter(|k| of[**k] == g).count();
                let held = inside(&near[j]);
                if of[j] == usize::MAX && held >= 2 && inside(&far[j]) * FOR_ONE_AGAINST <= held {
                    of[j] = g;
                    open.push(j);
                }
            }
        }
    }
    for g in &mut of {
        if *g == usize::MAX {
            *g = count;
            count += 1;
        }
    }
    let mut out: Vec<Vec<usize>> = vec![Vec::new(); count];
    for (i, g) in of.iter().enumerate() {
        out[*g].push(i);
    }
    loop {
        let mut of = vec![0; n];
        for (g, frames) in out.iter().enumerate() {
            for &i in frames {
                of[i] = g;
            }
        }
        let mut between: BTreeMap<(usize, usize), Between> = BTreeMap::new();
        for (pairs, agree) in [(links, true), (against, false)] {
            for &(a, b) in pairs {
                let (x, y) = if of[a] < of[b] { (a, b) } else { (b, a) };
                if of[x] == of[y] {
                    continue;
                }
                let e = between.entry((of[x], of[y])).or_default();
                if !agree {
                    e.against += 1;
                    continue;
                }
                e.links += 1;
                if !e.from.contains(&x) {
                    e.from.push(x);
                }
                if !e.to.contains(&y) {
                    e.to.push(y);
                }
            }
        }
        // The best linked first.
        let joined = between
            .iter()
            .filter(|(_, e)| {
                e.links >= 3
                    && e.from.len() >= 2
                    && e.to.len() >= 2
                    && e.against * FOR_ONE_AGAINST <= e.links
            })
            .max_by_key(|(k, e)| (e.links, std::cmp::Reverse(**k)));
        let Some((&(g, h), _)) = joined else { break };
        let more = std::mem::take(&mut out[h]);
        out[g].extend(more);
        out[g].sort_unstable();
        out.remove(h);
    }
    out.sort_by_key(|g| g[0]);
    out
}

fn link_of(pair: &Pair, a: usize, b: usize) -> Link {
    Link {
        a,
        b,
        rel: pair.rel,
        pivot: pair.pivot,
        lever: pair.lever,
        info: pair.info,
        loose_info: pair.loose_info,
        weakest_share: pair.weakest_share,
        firm: false,
    }
}

/// The stored relative pose of neighbours, only in the directions their surface does not hold.
/// Where the surface holds something and says another pose, the tracker jumped there: then its step
/// says nothing about the other directions either.
fn weak_link(pair: &Pair, a: usize, b: usize, stored: Pose, s: &Settings) -> Option<Link> {
    let x = pair.on_surface(&stored.then(&pair.rel.inverse()));
    let held = pair.directions[pair.weak..]
        .iter()
        .map(|(d, _)| dot(d, &x).powi(2));
    if held.sum::<f64>().sqrt() > s.pair.different_mm {
        return None;
    }
    let mm = s.weak_mm;
    let mut info: M6 = [[0.0; 6]; 6];
    for (d, _) in &pair.directions[..pair.weak] {
        let v: V6 = std::array::from_fn(|k| if k < 3 { d[k] * pair.lever } else { d[k] });
        add_outer(&mut info, &v, 1.0 / (mm * mm));
    }
    mirror(&mut info);
    (pair.weak > 0).then_some(Link {
        a,
        b,
        rel: stored,
        pivot: pair.pivot,
        lever: pair.lever,
        info,
        loose_info: info,
        weakest_share: 0.0,
        firm: true,
    })
}

/// A link's information about its frames as a motion in the world about `middle`.
fn in_world(l: &Link, poses: &[Pose], middle: DVec3) -> M6 {
    let j: [V6; 6] = std::array::from_fn(|k| {
        let mut x = [0.0; 6];
        x[k] = 1.0;
        let (turn, shift) = (DVec3::new(x[0], x[1], x[2]), DVec3::new(x[3], x[4], x[5]));
        let back = poses[l.b].q.conjugate();
        let r = poses[l.b].apply(l.pivot) - middle;
        let (t, v) = (back * turn, back * (shift + turn.cross(r)));
        [t.x, t.y, t.z, v.x, v.y, v.z]
    });
    std::array::from_fn(|r| {
        std::array::from_fn(|c| {
            (0..6)
                .map(|a| {
                    (0..6)
                        .map(|b| j[r][a] * l.loose_info[a][b] * j[c][b])
                        .sum::<f64>()
                })
                .sum()
        })
    })
}

/// How far a surface `lever` mm around the pivot moves between two poses of a frame, mm.
pub(crate) fn moved_mm(from: &Pose, to: &Pose, pivot: DVec3, lever: f64) -> f64 {
    let x = to.then(&from.inverse()).small_of(from.apply(pivot));
    let turn = DVec3::new(x[0], x[1], x[2]).length() * lever;
    turn.hypot(DVec3::new(x[3], x[4], x[5]).length())
}

fn unchanged(stored: &[StoredFrame], reason: &str) -> Report {
    Report {
        decision: Decision::Unchanged(reason.into()),
        poses: stored.iter().map(|f| f.data.pose).collect(),
        set_aside: vec![false; stored.len()],
        moved: false,
        moved_frames: 0,
        left_why: String::new(),
        groups: Vec::new(),
        holdout: None,
        links: LinkCounts::default(),
        free: Vec::new(),
        sparse_views: false,
        flat_symmetry_risk: false,
    }
}

/// What the steps found and how long they took, for diagnosis.
#[derive(Clone, Debug)]
pub struct Trace {
    pub lines: Vec<String>,
    /// Also print each line to the error output at once.
    pub live: bool,
    start: std::time::Instant,
}

impl Default for Trace {
    fn default() -> Self {
        Self {
            lines: Vec::new(),
            live: false,
            start: std::time::Instant::now(),
        }
    }
}

impl Trace {
    fn say(&mut self, line: String) {
        let line = format!("{:6.1} s  {line}", self.start.elapsed().as_secs_f64());
        if self.live {
            eprintln!("{line}");
        }
        self.lines.push(line);
    }
}

/// Why the check refuses these stored frames before it does any work, from the facts about them:
/// how many are kept (not discarded), how many of those were placed by markers or laser lines
/// (stored frames that are not keyframes), and how many lack the free-space view they saw
/// through. Cheap — no pairing, no solving — so an interface can ask it on every frame and disable
/// its button with the reason. The rules live here, not in the caller; [`refine_pass`] asks the
/// same question with the same facts.
pub fn refusal_facts(
    kept: usize,
    not_keyframe: usize,
    without_view: usize,
    s: &Settings,
) -> Option<&'static str> {
    if not_keyframe > 0 {
        return Some("This pass holds frames that were placed by markers or laser lines, and only passes placed by shape or colour can be checked.");
    }
    if kept < s.min_frames {
        return Some("The pass has too few stored frames to check them against each other.");
    }
    if without_view * 10 > kept {
        return Some("The pass was saved without the empty space its frames saw through, so contradictions cannot be found.");
    }
    None
}

/// Checks a finished pass. See the crate's text for what it does and when it refuses.
pub fn refine_pass(
    stored: &[StoredFrame],
    s: &Settings,
    cancel: &AtomicBool,
) -> Result<Report, Cancelled> {
    refine_pass_traced(stored, s, cancel, &mut Trace::default())
}

pub fn refine_pass_traced(
    stored: &[StoredFrame],
    s: &Settings,
    cancel: &AtomicBool,
    trace: &mut Trace,
) -> Result<Report, Cancelled> {
    fn noop(_: Progress) {}
    refine_pass_inner(stored, s, cancel, trace, &noop)
}

/// Checks a finished pass and reports progress: the stage and the share done, never backwards,
/// at least every second while the check works, and `Done` at 1.0 when it ends.
pub fn refine_pass_with_progress(
    stored: &[StoredFrame],
    s: &Settings,
    cancel: &AtomicBool,
    progress: &(dyn Fn(Progress) + Sync),
) -> Result<Report, Cancelled> {
    refine_pass_inner(stored, s, cancel, &mut Trace::default(), progress)
}

/// Marks a kept frame whose predecessor in the pass is separated by a real gap. The median
/// step of this pass is the reference, so a busy computer's skipped pictures and a new session
/// count, while ordinary keyframe spacing does not.
fn gap_marks(stored: &[StoredFrame], kept: &[usize]) -> (Vec<bool>, Vec<usize>) {
    let n = kept.len();
    let mut before = vec![false; n];
    let mut times = Vec::new();
    let mut numbers = Vec::new();
    for k in 1..n {
        let (a, b) = (&stored[kept[k - 1]], &stored[kept[k]]);
        if a.session == b.session {
            let dt = b.time_ms.saturating_sub(a.time_ms);
            let dn = b.number.saturating_sub(a.number);
            if dt > 0 {
                times.push(dt);
            }
            if dn > 0 {
                numbers.push(dn);
            }
        }
    }
    let median = |mut v: Vec<u64>| {
        v.sort_unstable();
        if v.is_empty() {
            0
        } else {
            v[v.len() / 2]
        }
    };
    let usual_ms = median(times);
    let usual_n = median(numbers);
    for k in 1..n {
        let (a, b) = (&stored[kept[k - 1]], &stored[kept[k]]);
        if a.session != b.session {
            before[k] = true;
            continue;
        }
        let dt = b.time_ms.saturating_sub(a.time_ms);
        let dn = b.number.saturating_sub(a.number);
        let time_gap = usual_ms > 0 && dt as f64 > 2.5 * usual_ms as f64;
        let number_gap = usual_n > 0 && dn as f64 > 2.5 * usual_n as f64;
        before[k] = time_gap || number_gap;
    }
    let mut prefix = Vec::with_capacity(n);
    let mut count = 0usize;
    for &gap in &before {
        count += usize::from(gap);
        prefix.push(count);
    }
    (before, prefix)
}

fn refine_pass_inner(
    stored: &[StoredFrame],
    s: &Settings,
    cancel: &AtomicBool,
    trace: &mut Trace,
    progress: &(dyn Fn(Progress) + Sync),
) -> Result<Report, Cancelled> {
    let reporter = Reporter::new(progress);
    let refuse = |reason: &str| {
        reporter.emit_global("Done", 1.0);
        Ok(unchanged(stored, reason))
    };
    let kept: Vec<usize> = (0..stored.len())
        .filter(|&i| !stored[i].data.discarded)
        .collect();
    let not_keyframe = kept.iter().filter(|&&i| !stored[i].data.keyframe).count();
    let without_view = kept
        .iter()
        .filter(|&&i| stored[i].data.view.is_none())
        .count();
    if let Some(reason) = refusal_facts(kept.len(), not_keyframe, without_view, s) {
        return refuse(reason);
    }
    reporter.set_scale(0.0, 0.05);
    reporter.emit_global("Reading frames", 0.0);
    let total = kept.len().max(1);
    let built = AtomicUsize::new(0);
    let frames: Vec<Frame> = kept
        .par_iter()
        .map(|&i| {
            if cancel.load(Ordering::Relaxed) {
                return Err(Cancelled);
            }
            let frame = Frame::new(stored[i].data);
            let k = built.fetch_add(1, Ordering::Relaxed) + 1;
            reporter.emit("Reading frames", k as f64 / total as f64);
            Ok(frame)
        })
        .collect::<Result<Vec<_>, Cancelled>>()?;
    let poses: Vec<Pose> = kept
        .iter()
        .map(|&i| Pose::of(&stored[i].data.pose))
        .collect();
    let (_, gap_prefix) = gap_marks(stored, &kept);
    let pass = Pass {
        stored,
        kept,
        frames,
        poses,
        gap_prefix,
        s,
        cancel,
        reporter,
    };
    let (report, loosened) = run(&pass, trace, false, 0.05, 0.90)?;
    // The limits that follow a frame's own neighbours downwards admit links that the pass's usual
    // ones refuse. Where the solution then predicts no hidden link better, try without them: a
    // second try must show a clear margin so noise near the threshold cannot flip a refusal.
    if loosened && !report.moved && report.holdout.is_some() {
        trace.say("no proven gain: again without the loosened limits".into());
        let (again, _) = run(&pass, trace, true, 0.95, 0.04)?;
        if strict_retry_proven(&again, s) {
            pass.reporter.emit_global("Done", 1.0);
            return Ok(again);
        }
        if again.moved {
            trace.say("strict retry gain too small: keeping refusal".into());
        }
    }
    pass.reporter.emit_global("Done", 1.0);
    Ok(report)
}

/// A strict second try (without the loosened limits) is only accepted if individual frames were
/// proven wrong or the hold-out shows a clear margin beyond noise.
fn strict_retry_proven(report: &Report, s: &Settings) -> bool {
    if !report.moved {
        return false;
    }
    let Some(h) = report.holdout else {
        return false;
    };
    if h.single.links >= HoldOut::LEAST_LINKS {
        return true;
    }
    let stricter = Settings {
        gain_median: (2.0 * s.gain_median - 1.0).clamp(0.5, s.gain_median),
        gain_p95: (s.gain_p95 * 0.9).min(s.gain_p95),
        gain_p95_alone: s.gain_p95_alone * 0.8,
        gain_mm: 2.0 * s.gain_mm,
        ..s.clone()
    };
    h.better(&stricter)
}

/// Rounds of looking for links at most.
const ROUNDS: usize = 5;

/// `strict`: every frame is judged by the pass's usual quality, not its neighbours'. Also says
/// whether a link was admitted that the usual limits refuse.
fn run(
    pass: &Pass,
    trace: &mut Trace,
    strict: bool,
    base: f64,
    span: f64,
) -> Result<(Report, bool), Cancelled> {
    pass.reporter.set_scale(base, span);
    let s = pass.s;
    let n = pass.frames.len();
    let mut counts = LinkCounts::default();
    let middles: Vec<DVec3> = pass.frames.iter().map(|f| f.centre.as_dvec3()).collect();
    let mut poses = pass.poses.clone();
    let mut links: Vec<Link> = Vec::new();
    let mut parts: Vec<Vec<usize>> = Vec::new();
    let mut usual: Option<Usual> = None;
    let mut view: Option<ViewExpectation> = None;
    let mut frame_q: Vec<f64> = Vec::new();
    let mut loosened = false;
    // The second round finds the partners the first solution brings together. More follow as long as
    // frames are still being joined: behind a jump each may only be found from the one before.
    let mut done: BTreeMap<(usize, usize), Pose> = BTreeMap::new();
    let mut joined = 0;
    // Pairs that saw through each other: they speak against a common group if they still do so at
    // the solved poses.
    let mut doubted: Vec<(usize, usize)> = Vec::new();
    let mut last_against: Vec<(usize, usize)> = Vec::new();
    for round in 0..ROUNDS {
        // The rounds work in the first 60 % of this run; each round in its own band, the pair
        // search and registration in most of it (they are the slow part).
        let band = 0.60 / ROUNDS as f64;
        let lo = band * round as f64;
        let near = pass.neighbours(&poses, lo, band * 0.15)?;
        let mut pairs = pass.choose(&near);
        let linked_set: BTreeSet<(usize, usize)> = links
            .iter()
            .filter(|l| !l.firm)
            .map(|l| (l.a, l.b))
            .collect();
        pairs.retain(|p| match done.get(p) {
            None => true,
            // A pair without a link gets another try only if its relative pose moved since last time.
            Some(last_rel) => {
                !linked_set.contains(p)
                    && moved_mm(
                        last_rel,
                        &pass.rel(&poses, p.0, p.1),
                        pass.frames[p.0].centre.as_dvec3(),
                        s.hold.lever,
                    ) > s.pair.different_mm
            }
        });
        pass.cancelled()?;
        trace.say(format!("round {round}: {} pairs chosen", pairs.len()));
        let found = pass.register(&poses, &pairs, lo + band * 0.15, band * 0.55)?;
        trace.say(format!("round {round}: registered"));
        // The baseline describes ordinary neighbours, never a view change across a gap. If the
        // first round has no ordinary pair, wait for a later round instead of learning the bar
        // from the very cross-gap fits it will judge.
        let (ordinary_pairs, ordinary_found): (Vec<_>, Vec<_>) = pairs
            .iter()
            .zip(&found)
            .filter(|((a, b), _)| !pass.spans_gap(*a, *b))
            .map(|(pair, found)| (*pair, (*found).clone()))
            .unzip();
        if usual.is_none() && !ordinary_pairs.is_empty() {
            let u = Usual::of(&ordinary_pairs, &ordinary_found);
            if !strict {
                frame_q = local_quality(n, &ordinary_pairs, &ordinary_found, &u, &s.pair);
            }
            usual = Some(u);
            view = Some(ViewExpectation::of(pass, &pairs, &found, &u));
        }
        let u = usual.unwrap_or(Usual::NONE);
        if view.is_none() {
            view = Some(ViewExpectation::none());
        }
        let view = view.as_ref().expect("the view reference was just set");
        let limits = u.limits(&s.pair);
        let mut poor_fit = 0usize;
        for (&(a, b), pair) in pairs.iter().zip(&found) {
            let Some(pair) = pair else { continue };
            let q_a = frame_q.get(a).copied().unwrap_or(u.quality);
            let q_b = frame_q.get(b).copied().unwrap_or(u.quality);
            let mut pair_limits = Usual {
                quality: q_a.min(q_b),
                ..u
            }
            .limits(&s.pair);
            let gap = pass.spans_gap(a, b);
            let gap_reference = gap
                .then(|| view.reference_at(pair.rel.angle_deg()))
                .flatten();
            if gap {
                // Rule: a gap is judged by right views at its own turn; close neighbours alone
                // would condemn right views. Without that reference, this pair gives no negative
                // evidence and the group stays unchecked rather than being set aside.
                if !strict {
                    pair_limits.usual_quality = view.link_quality_at(pair.rel.angle_deg(), &u);
                }
                if let Some((_, through)) = gap_reference {
                    pair_limits.max_through = s.pair.max_through + 2.0 * through;
                }
            }
            if pair.quality < pair_limits.min_quality * pair_limits.usual_quality {
                poor_fit += 1;
            }
            // Without a similar-turn reference only strong free-space evidence speaks against
            // a gap pair; its fit alone never does.
            let doubt_limit = if gap && gap_reference.is_none() {
                GAP_FREE_SPACE_ALONE
            } else {
                pair_limits.max_through
            };
            if pair.look.conflict() > doubt_limit {
                doubted.push((a, b));
            }
            counts.ambiguous += usize::from(pair.lead < s.pair.clear_lead);
            // An unreferenced gap pair is neither positive nor negative evidence: in particular it
            // must not merge a right island before the gap with a wrong side after it.
            if (!gap || gap_reference.is_some()) && pair.sound(&pair_limits) {
                counts.sound += 1;
                loosened |= !pair.sound(&limits);
                links.push(link_of(pair, a, b));
                if b == a + 1 {
                    links.extend(weak_link(pair, a, b, pass.rel(&pass.poses, a, b), s));
                }
            }
        }
        let failed = |f: &dyn Fn(&Pair) -> bool| found.iter().flatten().filter(|p| f(p)).count();
        trace.say(format!(
            "of {} fits: {} few partners, {} poor fit, {} residual, {} seen through, {} rival, {} weak; limits {:.3} {:.4}",
            found.iter().flatten().count(),
            failed(&|p| p.partners < limits.min_partners),
            poor_fit,
            failed(&|p| p.rms_mm > limits.max_rms_mm),
            failed(&|p| p.look.conflict() > limits.max_through),
            failed(&|p| p.lead < limits.clear_lead),
            failed(&|p| p.weak >= 4),
            limits.min_quality * limits.usual_quality,
            limits.max_through,
        ));
        counts.tried += pairs.len();
        for &(a, b) in &pairs {
            done.insert((a, b), pass.rel(&poses, a, b));
        }

        // Solve each part that hangs together, its first frame held.
        let linked: Vec<(usize, usize)> = links
            .iter()
            .filter(|l| !l.firm)
            .map(|l| (l.a, l.b))
            .collect();
        let solves: Vec<Vec<usize>> = groups(n, &linked, &[])
            .into_iter()
            .filter(|p| p.len() > 1)
            .collect();
        let stotal = solves.len().max(1);
        for (si, part) in solves.into_iter().enumerate() {
            pass.reporter.emit(
                "Solving places",
                lo + band * (0.70 + 0.15 * si as f64 / stotal as f64),
            );
            let mut free = vec![false; n];
            part[1..].iter().for_each(|&i| free[i] = true);
            let inside = |i: usize| part.binary_search(&i).is_ok();
            let own: Vec<Link> = links
                .iter()
                .filter(|l| inside(l.a) && inside(l.b))
                .cloned()
                .collect();
            pass.cancelled()?;
            trace.say(format!(
                "solving {} frames, {} links",
                part.len(),
                own.len()
            ));
            let Some(solved) = solve(
                &poses,
                &free,
                &own,
                Some((&pass.poses, &middles, s.hold)),
                &s.cuts,
                pass.cancel,
            ) else {
                pass.cancelled()?;
                continue;
            };
            trace.say(format!("{} rounds", solved.rounds));
            poses = solved.poses;
        }
        if round + 1 < ROUNDS {
            // What is not linked to the largest part yet goes along with the frames it was stored
            // against: from there the next round may find links that hold it. (Where it finds none,
            // `finish` decides from the stored poses again.)
            let parts = groups(n, &linked, &[]);
            let size = |g: &usize| (parts[*g].len(), std::cmp::Reverse(*g));
            let largest = (0..parts.len()).max_by_key(size).unwrap_or(0);
            let usual = usual.unwrap_or(Usual::NONE);
            for (g, part) in parts.iter().enumerate() {
                pass.cancelled()?;
                if g == largest || parts[largest].len() < 3 {
                    continue;
                }
                let places = pass.places(part, &parts[largest], &poses, &usual, view);
                if let Some(motion) = places[0].motion {
                    part.iter().for_each(|&i| poses[i] = motion.then(&poses[i]));
                }
            }
        }
        let agreeing: Vec<(usize, usize)> = links
            .iter()
            .filter(|l| !l.firm && agrees(l, &poses, s))
            .map(|l| (l.a, l.b))
            .collect();
        counts.agreeing = agreeing.len();
        // (A pair tried twice speaks once.)
        doubted.sort_unstable();
        doubted.dedup();
        let atotal = doubted.len().max(1);
        let adone = AtomicUsize::new(0);
        let against: Vec<bool> = doubted
            .par_iter()
            .map(|&(a, b)| {
                let rel = pass.rel(&poses, a, b);
                let limit = if pass.spans_gap(a, b) {
                    Some(match view.reference_at(rel.angle_deg()) {
                        Some((_, through)) => s.pair.max_through + 2.0 * through,
                        None => GAP_FREE_SPACE_ALONE,
                    })
                } else {
                    Some(limits.max_through)
                };
                let still = limit.is_some_and(|limit| {
                    look(&pass.frames[a], &pass.frames[b], &rel, &s.pair)
                        .0
                        .conflict()
                        > limit
                });
                let k = adone.fetch_add(1, Ordering::Relaxed) + 1;
                pass.reporter.emit(
                    "Solving places",
                    lo + band * (0.85 + 0.10 * k as f64 / atotal as f64),
                );
                still
            })
            .collect();
        let against: Vec<(usize, usize)> = doubted
            .iter()
            .zip(against)
            .filter(|(_, a)| *a)
            .map(|(p, _)| *p)
            .collect();
        trace.say(format!(
            "{} pairs saw through each other, {} still do",
            doubted.len(),
            against.len()
        ));
        parts = groups(n, &agreeing, &against);
        last_against = against;
        trace.say(format!(
            "round {round}: {} pairs, {} links, {} agreeing, parts {:?}",
            pairs.len(),
            links.len(),
            agreeing.len(),
            parts.iter().map(|p| (p[0], p.len())).collect::<Vec<_>>()
        ));
        pass.reporter.emit("Solving places", lo + band);
        let largest = parts.iter().map(Vec::len).max().unwrap_or(0);
        if round > 0 && (largest == n || largest <= joined) {
            break;
        }
        joined = largest;
    }
    let usual = usual.unwrap_or(Usual::NONE);
    let view = view.unwrap_or_else(ViewExpectation::none);
    trace.say(format!("{usual:?}"));
    Ok((
        finish(
            pass,
            poses,
            links,
            parts,
            last_against,
            counts,
            usual,
            &view,
            trace,
        )?,
        loosened,
    ))
}

/// For each frame `a`, pick its closest pair `(a, b)` with `b > a && b - a <= 8` that turns at
/// least `2.5°` (so dense passes do not inflate quality with correlated speckle noise); if none
/// reaches `2.5°`, fall back to the smallest `b - a`.
fn reference_pairs<'a>(
    pairs: &[(usize, usize)],
    found: &'a [Option<Pair>],
) -> Vec<(usize, &'a Pair)> {
    let mut best: BTreeMap<usize, (usize, &'a Pair, bool)> = BTreeMap::new();
    for (&(a, b), pair) in pairs.iter().zip(found) {
        if b <= a || b - a > 8 {
            continue;
        }
        let Some(pair) = pair.as_ref() else { continue };
        let dist = b - a;
        let is_far = pair.rel.angle_deg() >= 2.5;
        let replace = match best.get(&a) {
            None => true,
            Some(&(cur_dist, _, cur_far)) => {
                (is_far && !cur_far) || (is_far == cur_far && dist < cur_dist)
            }
        };
        if replace {
            best.insert(a, (dist, pair, is_far));
        }
    }
    best.into_iter().map(|(a, (_, p, _))| (a, p)).collect()
}

/// Per-frame local median quality over `[i - 4 ..= i + 4]` using clean reference pairs, clamped
/// to `[0.80 * usual.quality, usual.quality]`.
fn local_quality(
    n: usize,
    pairs: &[(usize, usize)],
    found: &[Option<Pair>],
    usual: &Usual,
    s: &PairSettings,
) -> Vec<f64> {
    let max_through = s.max_through + 2.0 * usual.through;
    let mut ref_q: Vec<Option<f64>> = vec![None; n];
    for (a, pair) in reference_pairs(pairs, found) {
        if a < n && pair.rms_mm <= s.max_rms_mm && pair.look.conflict() <= max_through {
            ref_q[a] = Some(pair.quality);
        }
    }
    let low = 0.80 * usual.quality;
    let high = usual.quality;
    let mut out = vec![usual.quality; n];
    let mut buf = Vec::with_capacity(9);
    for (i, slot) in out.iter_mut().enumerate() {
        buf.clear();
        let from = i.saturating_sub(4);
        let to = (i + 4).min(n.saturating_sub(1));
        for &q in &ref_q[from..=to] {
            if let Some(q) = q {
                buf.push(q);
            }
        }
        if buf.len() >= 3 {
            buf.sort_by(f64::total_cmp);
            *slot = buf[buf.len() / 2].clamp(low, high);
        }
    }
    out
}

/// What a right pair looks like in this pass, measured on neighbouring frames, so that no limit
/// depends on the scanner's noise.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Usual {
    /// Median quality of the fits.
    pub quality: f64,
    /// Share of the points seen through that four of five pairs stay below.
    pub through: f64,
}

impl Usual {
    const NONE: Self = Self {
        quality: 1.0,
        through: 0.0,
    };

    /// (If most neighbours were wrong, the pass would give few sound links and be refused.)
    pub fn of(pairs: &[(usize, usize)], found: &[Option<Pair>]) -> Self {
        let near: Vec<&Pair> = reference_pairs(pairs, found)
            .into_iter()
            .map(|(_, p)| p)
            .collect();
        let at = |part: f64, f: &dyn Fn(&Pair) -> f64| {
            let mut v: Vec<f64> = near.iter().map(|p| f(p)).collect();
            v.sort_by(f64::total_cmp);
            v.get((v.len() as f64 * part) as usize).copied()
        };
        Self {
            quality: at(0.5, &|p| p.quality).unwrap_or(1.0),
            through: at(0.8, &|p| p.look.conflict()).unwrap_or(0.0).min(0.02),
        }
    }

    pub fn limits(&self, s: &PairSettings) -> PairSettings {
        PairSettings {
            usual_quality: self.quality,
            max_through: s.max_through + 2.0 * self.through,
            ..s.clone()
        }
    }
}

/// What right pairs in this pass look like at a given difference between their views. Only pairs
/// spanning a gap use this reference; ordinary neighbours keep the old `Usual` limits.
#[derive(Clone, Debug)]
struct ViewExpectation {
    /// Independent (within-one-side) fit and seen-through references. Cross-gap pairs never
    /// define this reference: a wrong side must not lower the bar used to judge itself.
    quality: Vec<f64>,
    /// Unclamped fit for admitting links; verdict references keep the conservative clamp below.
    link_quality: Vec<f64>,
    through: Vec<f64>,
    known: Vec<bool>,
}

impl ViewExpectation {
    const BINS: usize = 11;
    /// A reference bin is five degrees wide; do not borrow a distant view's quality.
    const MAX_BIN_DISTANCE: isize = 1;
    const MIN_REFERENCE_PAIRS: usize = 2;

    fn none() -> Self {
        Self {
            quality: vec![0.0; Self::BINS],
            link_quality: vec![0.0; Self::BINS],
            through: vec![0.0; Self::BINS],
            known: vec![false; Self::BINS],
        }
    }

    fn of(pass: &Pass, pairs: &[(usize, usize)], found: &[Option<Pair>], usual: &Usual) -> Self {
        let mut near_q: Vec<Vec<f64>> = (0..Self::BINS).map(|_| Vec::new()).collect();
        let mut near_t: Vec<Vec<f64>> = (0..Self::BINS).map(|_| Vec::new()).collect();
        let s = pass.s;
        for (&(a, b), pair) in pairs.iter().zip(found) {
            let Some(p) = pair.as_ref() else { continue };
            // A pair that is wrong in another way is not a right-view reference. Seen-through is
            // not filtered by the neighbour limit: wide right views can legitimately exceed it,
            // and the robust percentiles below keep isolated bad pairs from setting the reference.
            if p.partners < s.pair.min_partners
                || p.rms_mm > s.pair.max_rms_mm
                || p.lead < s.pair.clear_lead
                || p.weak >= 4
            {
                continue;
            }
            let turn = p.rel.angle_deg();
            let bin = (turn / 5.0).floor() as isize;
            if bin < 0 || bin >= Self::BINS as isize {
                continue;
            }
            let bin = bin as usize;
            if !pass.spans_gap(a, b) {
                near_q[bin].push(p.quality);
                near_t[bin].push(p.look.conflict());
            }
        }
        let percentile = |v: &Vec<f64>, part: f64| {
            if v.len() < Self::MIN_REFERENCE_PAIRS {
                return None;
            }
            let mut v = v.clone();
            v.sort_by(f64::total_cmp);
            let at = ((v.len() as f64 * part) as usize).min(v.len() - 1);
            Some(v[at])
        };
        let mut out = Self::none();
        for bin in 0..Self::BINS {
            if let Some(q) = percentile(&near_q[bin], 0.5) {
                // Only within-one-side pairs are independent evidence, for links and verdicts.
                out.known[bin] = true;
                out.quality[bin] = q.min(usual.quality);
                out.link_quality[bin] = q;
                out.through[bin] = percentile(&near_t[bin], 0.8).unwrap_or(usual.through);
            }
        }
        out
    }

    fn at(values: &[f64], known: &[bool], turn: f64) -> Option<f64> {
        let bin = (turn / 5.0).floor() as isize;
        let nearest = (0..known.len())
            .filter(|&i| {
                known[i] && (i as isize - bin).unsigned_abs() <= Self::MAX_BIN_DISTANCE as usize
            })
            .min_by_key(|&i| (i as isize - bin).unsigned_abs());
        nearest.map(|i| values[i])
    }

    /// The independent reference for a negative verdict, if this pass measured a similar view.
    fn reference_at(&self, turn: f64) -> Option<(f64, f64)> {
        let bin = (turn / 5.0).floor() as isize;
        let nearest = (0..self.known.len())
            .filter(|&i| {
                self.known[i]
                    && (i as isize - bin).unsigned_abs() <= Self::MAX_BIN_DISTANCE as usize
            })
            .min_by_key(|&i| (i as isize - bin).unsigned_abs())?;
        Some((self.quality[nearest], self.through[nearest]))
    }

    fn link_quality_at(&self, turn: f64, usual: &Usual) -> f64 {
        Self::at(&self.link_quality, &self.known, turn).unwrap_or(usual.quality)
    }
}

pub(crate) fn agrees(l: &Link, poses: &[Pose], s: &Settings) -> bool {
    let cut = s.cuts.last().copied().unwrap_or(1.0);
    (cut * cut / (cut * cut + l.chi2(poses))).powi(2) >= s.agreeing
}

/// Whether the links of one frame leave it free: counting all of them, and counting them as six
/// links at most. `held` is what they all know about the direction they hold least.
fn holds(held: f64, links: usize, max_free_mm: f64) -> (bool, bool) {
    let free = |held: f64| held * max_free_mm * max_free_mm < 1.0;
    (free(held), free(held * (6.0 / links as f64).min(1.0)))
}

/// A pass is good but for a few frames when at most one in this many would move.
const FEW: usize = 8;

/// True when at least three quarters of the kept surface lies on at most three flat-surface
/// directions (such as a box or brick) and the pass shows flat-surface shape weakness, so 90- or
/// 180-degree turns cannot be ruled out without a telling feature.
fn flat_surfaces_dominate(
    frames: &[Frame],
    main: &[usize],
    poses: &[Pose],
    few_frames: usize,
    few_turn: usize,
    weak_shape_frames: usize,
) -> bool {
    let weak_flat = (few_frames * 20 >= main.len() && few_turn * 2 < few_frames)
        || weak_shape_frames * 4 >= main.len() * 3;
    if !weak_flat {
        return false;
    }
    let mut normals: Vec<glam::Vec3> = Vec::new();
    for &i in main {
        let q = poses[i].q.as_quat();
        let ns = &frames[i].normals;
        let step = ns.len().div_ceil(40).max(1);
        for k in (0..ns.len()).step_by(step) {
            let n = (q * ns[k]).normalize_or_zero();
            if n.length_squared() > 0.5 {
                normals.push(n);
            }
        }
    }
    if normals.len() < 100 {
        return false;
    }
    const COS_20: f32 = 0.94;
    let mut remaining: Vec<usize> = (0..normals.len()).collect();
    let mut covered = 0usize;
    for _ in 0..3 {
        if remaining.is_empty() {
            break;
        }
        let sample = spread(&remaining, 64);
        let best = sample
            .iter()
            .copied()
            .max_by_key(|&idx| {
                let a = normals[idx];
                remaining
                    .iter()
                    .filter(|&&j| normals[j].dot(a).abs() >= COS_20)
                    .count()
            })
            .expect("remaining non-empty");
        let seed = normals[best];
        let mut sum = glam::Vec3::ZERO;
        for &j in &remaining {
            let n = normals[j];
            let d = n.dot(seed);
            if d.abs() >= COS_20 {
                sum += if d >= 0.0 { n } else { -n };
            }
        }
        let axis = sum.normalize_or_zero();
        if axis.length_squared() < 0.5 {
            break;
        }
        let before = remaining.len();
        remaining.retain(|&j| normals[j].dot(axis).abs() < COS_20);
        covered += before - remaining.len();
    }
    covered * 4 >= normals.len() * 3
}

/// True when a non-trivial share of overlapping judged pairs inside `main` still see through each
/// other. Clean passes are at 0 %; contaminated passes show 2.8 to 19 %.
fn is_self_contradictory(judged: usize, bad: usize) -> bool {
    judged >= 20 && bad >= 4 && bad * 200 >= judged * 3
}

/// True if `main` has a step between `a_frame` and `b_frame` where the stored and solved relative
/// poses jump by more than `s.hold.cut * s.hold.mm` and the step is not a single-frame outlier
/// that immediately steps back on the next frame.
fn has_jump_between(
    main: &[usize],
    stored: &[Pose],
    solved: &[Pose],
    middles: &[DVec3],
    s: &Settings,
    a_frame: usize,
    b_frame: usize,
) -> bool {
    let jump_mm = s.hold.cut * s.hold.mm;
    let rel = |ps: &[Pose], u: usize, v: usize| ps[v].inverse().then(&ps[u]);
    let step = |u: usize, v: usize| {
        moved_mm(
            &rel(stored, u, v),
            &rel(solved, u, v),
            middles[u],
            s.hold.lever,
        )
    };
    let (lo_f, hi_f) = (a_frame.min(b_frame), a_frame.max(b_frame));
    let lo = main.partition_point(|&m| m < lo_f);
    let hi = main
        .partition_point(|&m| m < hi_f)
        .min(main.len().saturating_sub(1));
    if hi <= lo {
        return false;
    }
    for k in lo..hi {
        let (u, v) = (main[k], main[k + 1]);
        if step(u, v) <= jump_mm {
            continue;
        }
        let persists_after = k + 2 > hi || step(u, main[k + 2]) > jump_mm;
        let persists_before = k == lo || step(main[k - 1], v) > jump_mm;
        if persists_after && persists_before {
            return true;
        }
    }
    false
}

/// Splits frames into two internally agreeing sides using `agreeing` links (+1) and `conflicts`
/// (-6), then checks whether the larger side is clearly better supported (>= 1.5x the points of
/// the other side and at least `min_main` frames). Returns `(winner, new_parts)` when so, or
/// `None` when no side is clearly the right one.
fn split_contradicting(
    n: usize,
    agreeing: &[(usize, usize)],
    conflicts: &[(usize, usize)],
    frame_points: &[usize],
    min_main: usize,
) -> Option<(Vec<usize>, Vec<Vec<usize>>)> {
    const CONFLICT_WEIGHT: isize = 6;
    let mut pos: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut neg: Vec<Vec<usize>> = vec![Vec::new(); n];
    for &(a, b) in agreeing {
        pos[a].push(b);
        pos[b].push(a);
    }
    for &(a, b) in conflicts {
        neg[a].push(b);
        neg[b].push(a);
    }
    let &(u0, v0) = conflicts.iter().max_by_key(|&&(a, b)| {
        (
            neg[a].len() + neg[b].len(),
            std::cmp::Reverse((a.min(b), a.max(b))),
        )
    })?;
    let mut side = vec![0i8; n];
    side[u0] = 1;
    side[v0] = -1;
    let mut queue = std::collections::VecDeque::from([u0, v0]);
    while let Some(u) = queue.pop_front() {
        let su = side[u];
        for &v in &neg[u] {
            if side[v] == 0 {
                side[v] = -su;
                queue.push_back(v);
            }
        }
        for &v in &pos[u] {
            if side[v] == 0 && !neg[v].iter().any(|&w| side[w] == su) {
                side[v] = su;
                queue.push_back(v);
            }
        }
    }
    for i in 0..n {
        if side[i] == 0 {
            let p1 = pos[i].iter().filter(|&&j| side[j] == 1).count();
            let pm = pos[i].iter().filter(|&&j| side[j] == -1).count();
            if p1 > 0 || pm > 0 {
                side[i] = if p1 >= pm { 1 } else { -1 };
            }
        }
    }
    for _ in 0..24 {
        let mut flipped = false;
        for i in 0..n {
            if pos[i].is_empty() && neg[i].is_empty() {
                continue;
            }
            let score = |s: i8| -> isize {
                let p = pos[i].iter().filter(|&&j| side[j] == s).count() as isize;
                let c = neg[i].iter().filter(|&&j| side[j] == s).count() as isize;
                p - CONFLICT_WEIGHT * c
            };
            let (s1, sm) = (score(1), score(-1));
            let want = if s1 > sm {
                1
            } else if sm > s1 {
                -1
            } else if side[i] != 0 {
                side[i]
            } else {
                1
            };
            if side[i] != want {
                side[i] = want;
                flipped = true;
            }
        }
        if !flipped {
            break;
        }
    }
    let side_main = |want: i8| -> Vec<usize> {
        let sub_agree: Vec<(usize, usize)> = agreeing
            .iter()
            .copied()
            .filter(|&(a, b)| side[a] == want && side[b] == want)
            .collect();
        let sub_conf: Vec<(usize, usize)> = conflicts
            .iter()
            .copied()
            .filter(|&(a, b)| side[a] == want && side[b] == want)
            .collect();
        groups(n, &sub_agree, &sub_conf)
            .into_iter()
            .filter(|g| side[g[0]] == want)
            .max_by_key(|g| {
                let pts: usize = g.iter().map(|&i| frame_points[i]).sum();
                (pts, std::cmp::Reverse(g[0]))
            })
            .unwrap_or_default()
    };
    let (a, b) = (side_main(1), side_main(-1));
    let pts = |g: &[usize]| -> usize { g.iter().map(|&i| frame_points[i]).sum() };
    let (winner, runner_up) = if (pts(&a), std::cmp::Reverse(a.first().copied().unwrap_or(n)))
        >= (pts(&b), std::cmp::Reverse(b.first().copied().unwrap_or(n)))
    {
        (a, b)
    } else {
        (b, a)
    };
    if winner.len() < min_main || pts(&winner) * 2 < pts(&runner_up) * 3 {
        return None;
    }
    let in_winner = |i: usize| winner.binary_search(&i).is_ok();
    let rest_agree: Vec<(usize, usize)> = agreeing
        .iter()
        .copied()
        .filter(|&(a, b)| !in_winner(a) && !in_winner(b))
        .collect();
    let rest_conf: Vec<(usize, usize)> = conflicts
        .iter()
        .copied()
        .filter(|&(a, b)| !in_winner(a) && !in_winner(b))
        .collect();
    let mut new_parts: Vec<Vec<usize>> = groups(n, &rest_agree, &rest_conf)
        .into_iter()
        .filter(|g| !in_winner(g[0]))
        .collect();
    new_parts.push(winner.clone());
    new_parts.sort_by_key(|g| g[0]);
    Some((winner, new_parts))
}

/// The outcome of the place proof for one frame.
#[derive(Clone, Copy, PartialEq)]
enum PlaceProof {
    /// The frame's place fits the settled frames without contradiction.
    Proven,
    /// The frame's place contradicts a settled frame: too much of what that frame saw lies in
    /// free space there, so the frame cannot be placed there.
    Condemn,
    /// No settled partner shares surface with the frame: nothing to judge against.
    NoEvidence,
}

/// Prove one frame's place against the settled frames: how the frame and six settled partners
/// spread over the pass see each other at the frame's final relative pose. The place itself is
/// judged, not a refined one: a fit can slide along a flat face and then see free space where
/// none is at the place the check holds. The free-space evidence is summed over the partners and
/// judged by the same standards as the rest of the check (enough compared points, the usual
/// share seen through subtracted, the single-pair limit), so the settings that switch
/// contradictions off switch this off too. A frame with too little shared surface to judge is
/// left, and the trace says so.
fn check_main_place(
    pass: &Pass,
    f: usize,
    poses: &[Pose],
    partners: &[usize],
    usual: &Usual,
    view: &ViewExpectation,
) -> PlaceProof {
    let s = pass.s;
    if partners.is_empty() {
        return PlaceProof::NoEvidence;
    }
    let ff = &pass.frames[f];
    let (mut judged, mut through) = (0usize, 0.0f64);
    let (mut gap_judged, mut gap_through) = (0usize, 0.0f64);
    let mut allowed = 0.0;
    for &g in partners {
        let rel = pass.rel(poses, f, g);
        let gap = pass.spans_gap(f, g);
        let expected = if gap {
            view.reference_at(rel.angle_deg())
                .map(|(_, through)| through)
        } else {
            Some(usual.through)
        };
        let (look, _) = look(ff, &pass.frames[g], &rel, &s.pair);
        let (pair_conflict, pair_judged) = look.evidence();
        let pair_through = pair_conflict * pair_judged as f64;
        if gap && expected.is_none() {
            // No similar right view: only a large seen-through share is evidence, never fit.
            gap_judged += pair_judged;
            gap_through += pair_through;
            continue;
        }
        let expected = expected.expect("ordinary and referenced gap pairs have a reference");
        judged += pair_judged;
        through += pair_through;
        allowed += 2.0 * expected * pair_judged as f64;
    }
    if gap_judged >= s.min_judged && gap_through / gap_judged.max(1) as f64 > GAP_FREE_SPACE_ALONE {
        return PlaceProof::Condemn;
    }
    if judged < s.min_judged {
        return PlaceProof::NoEvidence;
    }
    if through / judged as f64 - allowed / judged as f64 > s.contradict_through_alone {
        PlaceProof::Condemn
    } else {
        PlaceProof::Proven
    }
}

/// Frames of `main` that count as Main at a place the check chose, or that stay while their
/// neighbours in time were set aside or moved to a new place, without proof that the place fits
/// the settled frames. Each contradicted frame is set aside and put back at its stored place; a
/// frame with no settled partner to judge against is left, and the trace says so. Flat faces fit
/// in several places when the boss is out of view, and such a frame is not Main anywhere.
fn prove_main_places(
    pass: &Pass,
    main: &[usize],
    poses: &[Pose],
    set_aside_frame: &[bool],
    usual: &Usual,
    view: &ViewExpectation,
    trace: &mut Trace,
) -> Vec<usize> {
    let s = pass.s;
    let n = pass.frames.len();
    // A new place is a move beyond twice what the stored-pose prior holds a frame within.
    let new_place_mm = 2.0 * s.hold.mm * s.hold.cut;
    let moved_at = |i: usize| {
        moved_mm(
            &pass.poses[i],
            &poses[i],
            pass.frames[i].centre.as_dvec3(),
            s.hold.lever,
        )
    };
    let moved_big = |i: usize| moved_at(i) > new_place_mm;
    let mut under = vec![false; n];
    for &i in main {
        if moved_big(i) {
            under[i] = true;
            continue;
        }
        let lo = i.saturating_sub(8);
        let hi = (i + 8).min(n - 1);
        for j in lo..=hi {
            if j != i && (set_aside_frame[j] || moved_big(j)) {
                under[i] = true;
                break;
            }
        }
    }
    let tested: Vec<usize> = main.iter().copied().filter(|&i| under[i]).collect();
    if tested.is_empty() {
        return Vec::new();
    }
    // Settled frames: main frames not under the rule at all — their place is their stored one and
    // no neighbour in time was set aside or moved, so nothing about them is in question. Frames
    // under the rule join the settled set only once proven. Partners are six settled frames
    // spread over the pass; the pair fit inside the test decides whether they really share
    // surface with the frame.
    let mut trusted = vec![false; n];
    for &i in main {
        if !under[i] {
            trusted[i] = true;
        }
    }
    let partners_of = |f: usize, trust: &[bool]| -> Vec<usize> {
        let ps: Vec<usize> = (0..n).filter(|&g| trust[g] && g != f).collect();
        spread(&ps, 6)
    };
    let mut condemned: Vec<usize> = Vec::new();
    let mut no_evidence: Vec<usize> = Vec::new();
    let mut proven = 0usize;
    let mut done = vec![false; n];
    // Deterministic rounds: the settled set is snapshotted per round, frames are tested in
    // parallel, and the proven join the settled set for the next round.
    for round in 0..4 {
        let snapshot = trusted.clone();
        let remaining: Vec<usize> = tested.iter().copied().filter(|&i| !done[i]).collect();
        if remaining.is_empty() {
            break;
        }
        let rlo = 0.86 + 0.02 * round as f64;
        let rtotal = remaining.len().max(1);
        let rdone = AtomicUsize::new(0);
        let results: Vec<(usize, PlaceProof)> = remaining
            .par_iter()
            .map(|&f| {
                if pass.cancelled().is_err() {
                    return (f, PlaceProof::NoEvidence);
                }
                let ps = partners_of(f, &snapshot);
                let proof = check_main_place(pass, f, poses, &ps, usual, view);
                let k = rdone.fetch_add(1, Ordering::Relaxed) + 1;
                pass.reporter
                    .emit("Proving kept places", rlo + 0.02 * k as f64 / rtotal as f64);
                (f, proof)
            })
            .collect();
        if pass.cancelled().is_err() {
            break;
        }
        let mut joined = false;
        for (f, proof) in results {
            done[f] = true;
            match proof {
                PlaceProof::Proven => {
                    trusted[f] = true;
                    proven += 1;
                    joined = true;
                }
                PlaceProof::Condemn => {
                    condemned.push(f);
                    trusted[f] = false;
                }
                PlaceProof::NoEvidence => no_evidence.push(f),
            }
        }
        if !joined {
            break;
        }
    }
    condemned.sort_unstable();
    if !condemned.is_empty() {
        trace.say(format!(
            "{} frames set aside: their place contradicts the settled frames (empty space where those saw surface)",
            condemned.len()
        ));
    }
    if !no_evidence.is_empty() {
        trace.say(format!(
            "{} frames left at their place without proof: no settled frame shares surface with them",
            no_evidence.len()
        ));
    }
    if proven > 0 {
        trace.say(format!(
            "{proven} frames proven at their place against the settled frames"
        ));
    }
    condemned
}

/// The median over the moving frames of how far each frame's move reaches beyond the scatter of
/// its own links: in every direction the links hold, the move along it is divided by the error
/// the links predict there, and the worst direction counts. Below `Settings::move_noise_ratio`
/// the stored places are not contradicted beyond what the depth noise does to a pair fit of this
/// strength.
fn moves_beyond_noise(
    pass: &Pass,
    main: &[usize],
    poses: &[Pose],
    solved: &[Pose],
    moves: &[f64],
    own: &[Link],
    s: &Settings,
) -> bool {
    let agreeing: Vec<&Link> = own
        .iter()
        .filter(|l| !l.firm && agrees(l, solved, s))
        .collect();
    let mut ratios: Vec<f64> = Vec::new();
    for (k, &i) in main.iter().enumerate() {
        if moves[k] <= s.min_move_mm {
            continue;
        }
        let own_i: Vec<&&Link> = agreeing.iter().filter(|l| l.a == i || l.b == i).collect();
        if own_i.is_empty() {
            continue;
        }
        let middle = own_i
            .iter()
            .map(|l| solved[l.b].apply(l.pivot))
            .sum::<DVec3>()
            / own_i.len() as f64;
        let lever = own_i.iter().map(|l| l.lever).sum::<f64>() / own_i.len() as f64;
        let mut sum: M6 = [[0.0; 6]; 6];
        for l in &own_i {
            let m = in_world(l, solved, middle);
            for r in 0..6 {
                for c in 0..6 {
                    let scale = |k: usize| if k < 3 { 1.0 / lever } else { 1.0 };
                    sum[r][c] += m[r][c] * scale(r) * scale(c);
                }
            }
        }
        let (values, vectors) = eigen(&sum);
        let x = poses[i].then(&pass.poses[i].inverse()).small_of(middle);
        let xm: V6 = std::array::from_fn(|k| if k < 3 { x[k] * lever } else { x[k] });
        let mut worst = 0.0f64;
        for (v, d) in values.iter().zip(&vectors) {
            if *v <= 1e-12 {
                continue;
            }
            worst = worst.max(dot(d, &xm).abs() * v.sqrt());
        }
        ratios.push(worst);
    }
    if ratios.is_empty() {
        return true;
    }
    ratios.sort_by(f64::total_cmp);
    ratios[ratios.len() / 2] >= s.move_noise_ratio
}

/// A gap or a new capture session ends a part for verdicts. Cross-gap pairs judge the sides
/// against each other; they must not carry a right island into the wrong side's set-aside.
fn split_at_gaps(pass: &Pass, parts: Vec<Vec<usize>>) -> Vec<Vec<usize>> {
    let mut sides: Vec<Vec<usize>> = Vec::new();
    for part in parts {
        let mut side = Vec::new();
        for i in part {
            if side
                .last()
                .is_some_and(|&previous| pass.spans_gap(previous, i))
            {
                sides.push(std::mem::take(&mut side));
            }
            side.push(i);
        }
        if !side.is_empty() {
            sides.push(side);
        }
    }
    sides
}

/// Decides about the groups, proves the poses on hidden links, and writes the report.
#[allow(clippy::too_many_arguments)]
fn finish(
    pass: &Pass,
    mut solved: Vec<Pose>,
    links: Vec<Link>,
    mut parts: Vec<Vec<usize>>,
    against: Vec<(usize, usize)>,
    counts: LinkCounts,
    usual: Usual,
    view: &ViewExpectation,
    trace: &mut Trace,
) -> Result<Report, Cancelled> {
    let s = pass.s;
    let n = pass.frames.len();
    parts = split_at_gaps(pass, parts);
    pass.reporter.emit("Weighing hidden frames", 0.62);
    let frame_points: Vec<usize> = (0..n)
        .map(|i| pass.stored[pass.kept[i]].data.points.len())
        .collect();
    let points = |frames: &[usize]| -> usize { frames.iter().map(|&i| frame_points[i]).sum() };
    let all_points = points(&(0..n).collect::<Vec<_>>());
    let mut report = unchanged(pass.stored, "");
    report.links = counts;
    let group = |frames: &[usize], verdict: Verdict| {
        let at = |i: usize| {
            let f = &pass.stored[pass.kept[i]];
            (f.session, f.number, f.time_ms)
        };
        Group {
            frames: frames.iter().map(|&i| pass.kept[i]).collect(),
            first: at(frames[0]),
            last: at(*frames.last().expect("a group has frames")),
            points: points(frames),
            verdict,
        }
    };
    let refuse = |mut report: Report, reason: &str| {
        let all: Vec<usize> = (0..n).collect();
        report.groups = vec![group(&all, Verdict::NotChecked(reason.into()))];
        report.decision = Decision::Unchanged(reason.into());
        Ok(report)
    };
    let select_main = |parts: &[Vec<usize>]| -> Option<(usize, usize)> {
        let mut main_at =
            (0..parts.len()).max_by_key(|&g| (points(&parts[g]), std::cmp::Reverse(g)))?;
        // Rule: the first stored side is the gap reference, so a wrong later majority can be found.
        // This is a temporal prior, not proof; a wrong first side remains a documented limitation.
        let anchor = (0..parts.len()).find(|&g| {
            g != main_at
                && parts[g][0] == 0
                && parts[g].len() >= 3
                && pass.spans_gap(0, parts[main_at][0])
        });
        if let Some(g) = anchor {
            main_at = g;
        }
        let min_main = if anchor.is_some() {
            3
        } else {
            s.min_frames.min(n / 4).max(3)
        };
        Some((main_at, min_main))
    };
    let Some((mut main_at, mut min_main)) = select_main(&parts) else {
        return refuse(
            report,
            "The pass has too few stored frames to check them against each other.",
        );
    };
    let mut main = parts[main_at].clone();
    if main.len() < min_main {
        return refuse(
            report,
            "Too few frames fit together to check the scan: they share too little shape, or something in view did not move with the part.",
        );
    }

    // Check `main` against itself before judging any other frames against it: a contaminated main
    // group would throw out right frames. If contradictions remain, try to split into agreeing
    // sides; continue only if one side is clearly better supported and consistent within itself.
    let middles: Vec<DVec3> = pass.frames.iter().map(|f| f.centre.as_dvec3()).collect();
    for split_try in 0..2 {
        pass.cancelled()?;
        let (judged, bad) = pass.self_contradictions(&main, &solved, &usual, view);
        if !is_self_contradictory(judged, bad.len()) {
            break;
        }
        trace.say(format!(
            "main contradicts itself (try {split_try}): {} of {judged} overlapping pairs",
            bad.len()
        ));
        let mut all_conflicts = against.clone();
        all_conflicts.extend(bad);
        all_conflicts.sort_unstable();
        all_conflicts.dedup();
        let agreeing_pairs: Vec<(usize, usize)> = links
            .iter()
            .filter(|l| !l.firm && agrees(l, &solved, s) && !pass.spans_gap(l.a, l.b))
            .map(|l| (l.a, l.b))
            .collect();
        let Some((winner, new_parts)) =
            split_contradicting(n, &agreeing_pairs, &all_conflicts, &frame_points, min_main)
        else {
            return refuse(
                report,
                "The kept part of the scan contradicts itself, and no side is clearly the right one.",
            );
        };
        let in_winner = |i: usize| winner.binary_search(&i).is_ok();
        let own_links: Vec<Link> = links
            .iter()
            .filter(|l| in_winner(l.a) && in_winner(l.b))
            .cloned()
            .collect();
        let mut free = vec![false; n];
        winner[1..].iter().for_each(|&i| free[i] = true);
        let Some(re_solved) = solve(
            &pass.poses,
            &free,
            &own_links,
            Some((&pass.poses, &middles, s.hold)),
            &s.cuts,
            pass.cancel,
        ) else {
            pass.cancelled()?;
            return refuse(
                report,
                "The kept part of the scan contradicts itself, and no side is clearly the right one.",
            );
        };
        trace.say(format!(
            "split contaminated main ({} -> {} frames) and re-solved in {} rounds",
            main.len(),
            winner.len(),
            re_solved.rounds
        ));
        for &i in &winner {
            solved[i] = re_solved.poses[i];
        }
        parts = split_at_gaps(pass, new_parts);
        let Some((new_main_at, new_min_main)) = select_main(&parts) else {
            return refuse(
                report,
                "The pass has too few stored frames to check them against each other.",
            );
        };
        main_at = new_main_at;
        min_main = new_min_main;
        main = parts[main_at].clone();
        if main.len() < min_main {
            return refuse(
                report,
                "Too few frames fit together to check the scan: they share too little shape, or something in view did not move with the part.",
            );
        }
        if split_try == 1 {
            let (judged2, bad2) = pass.self_contradictions(&main, &solved, &usual, view);
            if is_self_contradictory(judged2, bad2.len()) {
                return refuse(
                    report,
                    "The kept part of the scan contradicts itself, and no side is clearly the right one.",
                );
            }
        }
    }

    // Does the shape hold the main part in every direction?
    let agreeing: Vec<&Link> = links
        .iter()
        .filter(|l| !l.firm && agrees(l, &solved, s))
        .collect();
    // `free_frames` counts every link and decides the refusal; `few_frames` counts at most about
    // six links a frame (the links of a dense pass repeat each other) and is only reported.
    let mut free_frames = 0;
    let mut free_turn = 0;
    let mut few_frames = 0;
    let mut few_turn = 0;
    let mut weak_shape_frames = 0;
    for &i in &main {
        let own: Vec<&&Link> = agreeing.iter().filter(|l| l.a == i || l.b == i).collect();
        if own.is_empty() {
            free_frames += 1;
            few_frames += 1;
            continue;
        }
        let mut ws: Vec<f64> = own.iter().map(|l| l.weakest_share).collect();
        ws.sort_by(f64::total_cmp);
        if ws[ws.len() / 2] < 0.025 {
            weak_shape_frames += 1;
        }
        let middle = own
            .iter()
            .map(|l| solved[l.b].apply(l.pivot))
            .sum::<DVec3>()
            / own.len() as f64;
        let lever = own.iter().map(|l| l.lever).sum::<f64>() / own.len() as f64;
        let mut sum: M6 = [[0.0; 6]; 6];
        let own_len = own.len();
        for l in own {
            let m = in_world(l, &solved, middle);
            for r in 0..6 {
                for c in 0..6 {
                    let scale = |k: usize| if k < 3 { 1.0 / lever } else { 1.0 };
                    sum[r][c] += m[r][c] * scale(r) * scale(c);
                }
            }
        }
        let (values, vectors) = eigen(&sum);
        let (free, few) = holds(values[0], own_len, s.max_free_mm);
        let turns = DVec3::new(vectors[0][0], vectors[0][1], vectors[0][2]).length_squared() > 0.5;
        if free {
            free_frames += 1;
            free_turn += usize::from(turns);
        }
        if few {
            few_frames += 1;
            few_turn += usize::from(turns);
        }
    }
    trace.say(format!(
        "main {} frames, {free_frames} with a free direction ({free_turn} turning), {few_frames} counting about six links each, {weak_shape_frames} weakly held",
        main.len()
    ));
    if few_frames > 0 {
        report.free.push(format!(
            "{few_frames} of {} frames can {} without changing their fit.",
            main.len(),
            if few_turn * 2 >= few_frames {
                "turn"
            } else {
                "slide"
            }
        ));
    }
    if free_frames as f64 > s.max_free * main.len() as f64 {
        let reason = if free_turn * 2 >= free_frames {
            "The shape does not hold the scan: the part looks the same when it turns, so wrong turns cannot be told from right ones."
        } else {
            "The shape does not hold the scan: the surface can slide along itself, so wrong places cannot be told from right ones."
        };
        return refuse(report, reason);
    }
    if weak_shape_frames * 4 >= main.len() * 3 {
        report.free.push(format!(
            "{weak_shape_frames} of {} frames are held only weakly by their shape in one direction; small drift there cannot be ruled out.",
            main.len()
        ));
    }

    // The solution as a whole may stand anywhere: tie it to the stored poses by the first frame
    // that stands right among the frames after it. A wrong first frame would move all the others.
    let anchor = first_right(
        &main,
        &pass.poses,
        &solved,
        |i| pass.frames[i].centre.as_dvec3(),
        s,
    );
    let mut poses = pass.poses.clone();
    let shift = pass.poses[anchor].then(&solved[anchor].inverse());
    for &i in &main {
        poses[i] = shift.then(&solved[i]);
    }
    poses[anchor] = pass.poses[anchor];

    // New poses only if they predict hidden links better.
    let inside = |i: usize| main.binary_search(&i).is_ok();
    let own: Vec<Link> = links
        .iter()
        .filter(|l| inside(l.a) && inside(l.b) && (l.firm || agrees(l, &solved, s)))
        .cloned()
        .collect();
    let moves: Vec<f64> = main
        .iter()
        .map(|&i| {
            moved_mm(
                &pass.poses[i],
                &poses[i],
                pass.frames[i].centre.as_dvec3(),
                50.0,
            )
        })
        .collect();
    let largest = moves.iter().copied().fold(0.0, f64::max);
    let mut changed: Vec<usize> = Vec::new();
    // The prefix the decision text below matches on: the pass is left as stored because
    // every frame already fits its neighbours there.
    let mut why = String::from(FITS_AS_STORED);
    if largest > s.min_move_mm {
        pass.cancelled()?;
        let h = holdout_with_progress(
            &pass.poses,
            &poses,
            &middles,
            &main,
            &own,
            s,
            pass.cancel,
            &|share: f64| {
                pass.reporter
                    .emit("Weighing hidden frames", 0.62 + 0.06 * share)
            },
        )
        .ok_or(Cancelled)?;
        trace.say(format!("largest move {largest:.2} mm, hold-out {h:?}"));
        report.moved = h.better(s);
        report.holdout = Some(h);
        // Is the pass good but for a few frames? Then only they may move, if each is proven wrong.
        // Those that would move a little less may, on the same proof.
        let beyond = |mm: f64| -> Vec<usize> {
            let far = main.iter().zip(&moves).filter(|(_, m)| **m > mm);
            far.map(|(&i, _)| i).collect()
        };
        let (far, odd) = (beyond(s.min_move_mm), beyond(0.5 * s.min_move_mm));
        let few = far.len() * FEW <= main.len();
        if few || h.small_gain(s) {
            let right = |i: usize| inside(i) && !odd.contains(&i);
            let ptotal = odd.len().max(1);
            let pdone = AtomicUsize::new(0);
            let proofs: Vec<Option<Vec<(f64, f64)>>> = odd
                .par_iter()
                .map(|&i| {
                    let proof = single(&pass.poses, i, right, &own, s, pass.cancel);
                    let k = pdone.fetch_add(1, Ordering::Relaxed) + 1;
                    pass.reporter.emit(
                        "Weighing hidden frames",
                        0.68 + 0.04 * k as f64 / ptotal as f64,
                    );
                    proof
                })
                .collect();
            pass.cancelled()?;
            changed = odd
                .iter()
                .zip(&proofs)
                .filter(|(_, p)| p.is_some())
                .map(|(&i, _)| i)
                .collect();
            trace.say(format!(
                "of {} frames that moved ({} far), {} are proven wrong on their own",
                odd.len(),
                far.len(),
                changed.len()
            ));
            // Only a few frames would move, and none could be proven wrong on its own: refuse
            // rather than falling back to moving the whole pass.
            if few && changed.is_empty() {
                report.moved = false;
            } else if report.moved && far.iter().any(|i| !changed.contains(i)) {
                // Some that stand far off are not: better to move the pass as a whole, if that is
                // proven.
                changed.clear();
            }
            if !changed.is_empty() {
                // Only they move; every other frame stays bit for bit.
                let mut free = vec![false; n];
                changed.iter().for_each(|&i| free[i] = true);
                let fixed: Vec<Link> = own
                    .iter()
                    .filter(|l| [l.a, l.b].iter().all(|&i| free[i] || right(i)))
                    .cloned()
                    .collect();
                let mut start = pass.poses.clone();
                changed.iter().for_each(|&i| start[i] = poses[i]);
                let placed = solve(
                    &start,
                    &free,
                    &fixed,
                    None,
                    &s.cuts[s.cuts.len() - 1..],
                    pass.cancel,
                );
                if let Some(placed) = placed {
                    poses = placed.poses;
                    report.moved = true;
                    report.holdout = Some(HoldOut {
                        single: Predicted::of(proofs.into_iter().flatten().flatten().collect()),
                        ..h
                    });
                } else {
                    pass.cancelled()?;
                    changed.clear();
                }
            }
        }
        if report.moved && changed.is_empty() {
            // Moving the whole pass needs the stored places to be contradicted beyond what the
            // noise does to a pair fit of this strength; otherwise the move only follows noise.
            if moves_beyond_noise(pass, &main, &poses, &solved, &moves, &own, s) {
                changed = main.iter().copied().filter(|&i| i != anchor).collect();
            } else {
                report.moved = false;
                trace.say(
                    "whole-pass move refused: the moves stay within the noise of the pair fits"
                        .into(),
                );
                why = String::from(
                    "No clear gain: the new places differ from the stored ones by no more than the depth noise itself moves a pair fit, so the pass is left as stored.",
                );
            }
        }
        if !report.moved {
            why = String::from(if h.short.links < HoldOut::LEAST_LINKS {
                "No clear gain: too few frames hang together to prove better places for them."
            } else if h.small_gain(s) || few {
                "No clear gain: some frames may stand slightly wrong, but better places for them could not be proven."
            } else {
                "No clear gain: the new places fit the frames left out of the check no better than the stored ones."
            });
        }
    }
    pass.reporter.emit("Weighing hidden frames", 0.72);
    // The main part as it will be, and every other group against it.
    let solved = poses;
    let mut poses = pass.poses.clone();
    if report.moved {
        changed.iter().for_each(|&i| poses[i] = solved[i]);
        // Never report "improved" if the final kept poses contradict each other in free space.
        let (judged, bad) = pass.self_contradictions(&main, &poses, &usual, view);
        if is_self_contradictory(judged, bad.len()) {
            trace.say(format!(
                "final moved main contradicts itself: {} of {judged} pairs; reverting move",
                bad.len()
            ));
            report.moved = false;
            poses = pass.poses.clone();
            why = String::from(
                "No clear gain: the new places would put surface where other frames saw empty space.",
            );
        }
    }
    let mut aside: Vec<usize> = Vec::new();
    let mut verdicts: Vec<Verdict> = vec![Verdict::Main; parts.len()];
    for (g, part) in parts.iter().enumerate() {
        if g == main_at {
            continue;
        }
        pass.cancelled()?;
        pass.reporter.emit(
            "Placing the parts",
            0.72 + 0.13 * g as f64 / parts.len().max(1) as f64,
        );
        let mut places = pass.places(part, &main, &poses, &usual, view);
        // Poses that could not be proven may still be right: a group that fits them is not
        // condemned for the main part's own drift.
        let excused = !report.moved
            && largest > s.min_move_mm
            && places.iter().all(|p| p.contradicts)
            && (pass.places(part, &main, &solved, &usual, view).iter()).any(|p| !p.contradicts);
        for p in &places {
            trace.say(format!(
                "part at {} ({}), as seen from frame {}: {} pairs, through {:.3} of {}, quality {:.2} of {}{}",
                part[0],
                part.len(),
                p.from,
                p.evidence.pairs,
                p.evidence.conflict(),
                p.evidence.judged,
                p.evidence.quality(),
                p.evidence.fit_judged,
                if p.contradicts { ", contradicts" } else { "" }
            ));
        }
        let ambiguous_jump = !places[0].contradicts
            && places[0].evidence.fit_judged < s.min_judged
            && places[1..].iter().any(|other| {
                !other.contradicts
                    && has_jump_between(
                        &main,
                        &pass.poses,
                        &poses,
                        &middles,
                        s,
                        places[0].from,
                        other.from,
                    )
            });
        let place = places.swap_remove(0);
        let e = place.evidence;
        let min_fit = if part.len() <= 2 {
            2 * s.min_judged
        } else {
            s.min_judged
        };
        let gap_unchecked = e.has_gap
            && e.quality_reference(&usual)
                .map_or(true, |(_, _, fit)| fit < min_fit);
        verdicts[g] = if place.contradicts && !excused {
            aside.push(g);
            // Report the same referenced evidence that condemned the place, not raw gap pairs.
            let (actual_q, expected_q) = e.quality_reference(&usual).map_or(
                (e.quality(), e.expected_quality(&usual)),
                |(q, expected, _)| (q, expected),
            );
            let actual_through = if e.strong_gap_free_for(part.len(), s) {
                e.gap_through / e.gap_judged.max(1) as f64
            } else {
                e.through_reference(&usual)
                    .map_or(e.conflict(), |(conflict, _, _)| conflict)
            };
            let fits = 100.0 * (actual_q / expected_q.max(1e-9)).min(1.0);
            Verdict::SetAside(if e.contradicts_by_free_for(part.len(), s, &usual) {
                format!(
                    "It lies where the rest of the pass saw empty space ({:.1} % of the compared points), and {fits:.0} % of the shared surface fits.",
                    100.0 * actual_through
                )
            } else {
                format!("Only {fits:.0} % of the surface it shares with the rest of the pass fits.")
            })
        } else if ambiguous_jump {
            trace.say(format!(
                "part at {} ({}): left where it was (candidates span a jump inside main)",
                part[0],
                part.len()
            ));
            Verdict::NotChecked(
                "Too little surface is shared with the rest of the pass, and the checked part jumped inside itself, so its place could not be determined.".into(),
            )
        } else if e.fit_judged < s.min_judged {
            Verdict::NotChecked(
                "Too little surface is shared with the rest of the pass to tell.".into(),
            )
        } else if gap_unchecked {
            Verdict::NotChecked(
                "The views across the gap have no similar right views to judge this place.".into(),
            )
        } else if excused {
            Verdict::NotChecked("It does not fit the rest of the pass as stored, but would fit if the rest had drifted, which could not be proven.".into())
        } else if place.motion.is_none() {
            // The evidence judges the stored place the best fit: the frame stays bit for bit and
            // the reason says so, instead of being carried off by another frame's correction.
            Verdict::NotChecked(
                "It fits the rest of the pass best where it was stored, so it stays there.".into(),
            )
        } else {
            Verdict::NotChecked("It does not contradict the rest of the pass, but too little shape holds its exact place.".into())
        };
        if let (false, false, false, Some(motion)) = (
            place.contradicts,
            ambiguous_jump,
            gap_unchecked,
            place.motion,
        ) {
            for &i in part {
                poses[i] = motion.then(&pass.poses[i]);
            }
        }
    }
    if !report.moved && !aside.is_empty() {
        let (judged, bad) = pass.self_contradictions(&main, &poses, &usual, view);
        if is_self_contradictory(judged, bad.len()) {
            trace.say(format!(
                "stored main contradicts itself: {} of {judged} pairs; refusing set-aside",
                bad.len()
            ));
            return refuse(
                report,
                "The kept part of the scan contradicts itself, and no side is clearly the right one.",
            );
        }
    }
    // A frame of the main part that the check moved to a new place, or that stays while its
    // neighbours in time were set aside or moved to a new place, counts as Main only when its
    // place fits the settled frames; a contradicted frame is set aside, back at its stored place.
    let mut set_aside_frame = vec![false; n];
    for &g in &aside {
        for &i in &parts[g] {
            set_aside_frame[i] = true;
        }
    }
    pass.reporter.emit("Proving kept places", 0.86);
    let condemned = prove_main_places(pass, &main, &poses, &set_aside_frame, &usual, view, trace);
    pass.reporter.emit("Proving kept places", 0.95);
    if !condemned.is_empty() {
        for &i in &condemned {
            poses[i] = pass.poses[i];
        }
        let rest: Vec<usize> = main
            .iter()
            .copied()
            .filter(|i| condemned.binary_search(i).is_err())
            .collect();
        if rest.len() < min_main {
            return refuse(
                report,
                "No frame of the scan could be placed without contradicting the settled frames.",
            );
        }
        parts[main_at] = rest;
        parts.push(condemned.clone());
        verdicts.push(Verdict::SetAside(
            "Too much of what the rest of the pass saw lies in empty space at this place, so its place could not be determined.".into(),
        ));
        aside.push(parts.len() - 1);
        // Nothing may be reported as improved when every move was taken back.
        if report.moved && poses.iter().enumerate().all(|(i, p)| *p == pass.poses[i]) {
            report.moved = false;
            why = String::from(
                "No clear gain: every frame that would move stands where the rest of the pass saw empty space, so the pass is left as stored.",
            );
        }
    }
    let lost: usize = aside.iter().map(|g| points(&parts[*g])).sum();
    // The referenced first side may judge a later majority wrong; all other set-asides keep the
    // usual majority safeguard.
    let anchored_gap_set_aside = parts[main_at].first() == Some(&0)
        && parts[main_at].len() >= 3
        && !aside.is_empty()
        && aside
            .iter()
            .all(|&g| pass.spans_gap(parts[main_at][0], parts[g][0]));
    if lost as f64 > s.max_set_aside * all_points as f64 && !anchored_gap_set_aside {
        report.moved = false;
        return refuse(report, "The scan falls into parts that contradict each other, and none is clearly the right one.");
    }
    if report.moved {
        for (i, pose) in poses.iter().enumerate() {
            if *pose != pass.poses[i] {
                report.poses[pass.kept[i]] = pose.to_transform();
                if inside(i) {
                    report.moved_frames += 1;
                }
            }
        }
    }
    for g in &aside {
        for &i in &parts[*g] {
            report.set_aside[pass.kept[i]] = true;
        }
    }
    let unchecked: usize = parts
        .iter()
        .zip(&verdicts)
        .filter(|(_, v)| matches!(v, Verdict::NotChecked(reason) if !reason.contains(STAYED_MARK)))
        .map(|(p, _)| p.len())
        .sum();
    let sparse_views = pass.frames.iter().filter(|f| f.sparse_view).count() * 10 > n;
    report.sparse_views = sparse_views;
    let main_kept: Vec<usize> = main
        .iter()
        .copied()
        .filter(|i| condemned.binary_search(i).is_err())
        .collect();
    // The turn warning belongs to a pass the check changed: on a pass left exactly as stored
    // (nothing moved, nothing set aside) it is noise, also right after "nothing to improve".
    report.flat_symmetry_risk = (report.moved || !aside.is_empty())
        && flat_surfaces_dominate(
            &pass.frames,
            &main_kept,
            &poses,
            few_frames,
            few_turn,
            weak_shape_frames,
        );
    pass.reporter.emit("Summarising", 0.98);
    let raw_groups: Vec<Group> = parts
        .iter()
        .zip(verdicts)
        .map(|(p, v)| group(p, v))
        .collect();
    // Fold contiguous identical `NotChecked` groups so unlinked frames between checked neighbours
    // are reported as runs instead of hundreds of single-frame entries.
    report.groups = fold_not_checked(raw_groups);
    if !report.moved && !aside.is_empty() {
        report.left_why = if why.starts_with(FITS_AS_STORED) {
            "The kept frames fit each other as stored.".into()
        } else {
            why
        };
        report.decision = Decision::Changed;
    } else if report.moved {
        report.decision = Decision::Changed;
    } else {
        // A pass left as stored because every frame fits claims the pass is sound; a "No clear
        // gain" still needs to name any sparse views or unchecked frames that could not be judged.
        let mut but: Vec<String> = Vec::new();
        if sparse_views {
            but.push("some frames have too few depth points, so empty space could not be checked everywhere".into());
        }
        if unchecked > 0 {
            but.push(format!(
                "{} could not be checked against the rest of the pass",
                if unchecked == 1 {
                    "1 frame".to_string()
                } else {
                    format!("{unchecked} frames")
                }
            ));
        }
        if !but.is_empty() {
            if why.starts_with(FITS_AS_STORED) {
                why = format!(
                    "Every frame fits its neighbours as stored, but {}.",
                    but.join(" and ")
                );
            } else {
                let first = &but[0];
                let cap = format!("{}{}", first[..1].to_uppercase(), &first[1..]);
                let tail = if but.len() == 2 {
                    format!("{cap}, and {}.", but[1])
                } else {
                    format!("{cap}.")
                };
                why = format!("{why} {tail}");
            }
        }
        report.decision = Decision::Unchanged(why);
    }
    Ok(report)
}

/// Folds runs of identical `NotChecked` verdicts into one group. Groups interleave (a part's
/// frames need not be contiguous), so a merge may not reach across a frame with another verdict,
/// wherever it stands, and the run's `last` is the frame with the largest number, not the last
/// group merged in.
fn fold_not_checked(raw: Vec<Group>) -> Vec<Group> {
    let most = raw
        .iter()
        .flat_map(|g| g.frames.iter())
        .max()
        .copied()
        .unwrap_or(0);
    let mut checked = vec![false; most + 1];
    for g in &raw {
        if !matches!(g.verdict, Verdict::NotChecked(_)) {
            for &f in &g.frames {
                checked[f] = true;
            }
        }
    }
    let mut folded: Vec<Group> = Vec::with_capacity(raw.len());
    for g in raw {
        let merge = if let (Some(prev), Verdict::NotChecked(r2)) = (folded.last(), &g.verdict) {
            if let Verdict::NotChecked(r1) = &prev.verdict {
                if r1 == r2 {
                    let lo = prev.frames[0].min(g.frames[0]);
                    let hi = (*prev.frames.last().expect("a group has frames"))
                        .max(*g.frames.last().expect("a group has frames"));
                    // No Main or SetAside frame lies anywhere in the merged run.
                    !(lo..=hi).any(|f| checked[f])
                } else {
                    false
                }
            } else {
                false
            }
        } else {
            false
        };
        if merge {
            let prev = folded.last_mut().expect("has prev");
            let later = *g.frames.last().expect("a group has frames")
                > *prev.frames.last().expect("a group has frames");
            prev.frames.extend(g.frames);
            prev.frames.sort_unstable();
            if later {
                prev.last = g.last;
            }
            prev.points += g.points;
        } else {
            folded.push(g);
        }
    }
    folded
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_cheap_refusal_asks_the_same_questions_in_the_same_order_as_the_check() {
        let s = Settings::default();
        // Frames placed by markers or laser lines refuse first, whatever else is wrong.
        assert!(refusal_facts(0, 1, 0, &s)
            .unwrap()
            .contains("markers or laser lines"));
        assert!(refusal_facts(3, 1, 3, &s)
            .unwrap()
            .contains("markers or laser lines"));
        // Too few kept frames, then too many without the free-space view.
        assert!(refusal_facts(s.min_frames - 1, 0, 0, &s)
            .unwrap()
            .contains("too few"));
        assert!(refusal_facts(s.min_frames, 0, s.min_frames / 10 + 1, &s)
            .unwrap()
            .contains("empty space"));
        assert_eq!(refusal_facts(s.min_frames, 0, s.min_frames / 10, &s), None);
        assert_eq!(
            refusal_facts(100, 0, 10, &s),
            None,
            "a tenth without views is allowed"
        );
        assert!(refusal_facts(100, 0, 11, &s).is_some());
    }

    #[test]
    fn a_refused_report_was_not_judged_and_a_judged_one_was() {
        let refused = unchanged(&[], "too few frames");
        assert!(!refused.judged(), "an early refusal has no groups");
        let mut r = unchanged(&[], "no clear majority");
        r.groups = vec![not_checked(&[0, 1, 2])];
        assert!(!r.judged(), "a refusal names every frame not checked");
        let mut r = unchanged(&[], "Every frame fits its neighbours as stored.");
        r.groups = vec![group(&[0, 1, 2], Verdict::Main), not_checked(&[3])];
        assert!(r.judged());
        let mut r = unchanged(&[], "");
        r.decision = Decision::Changed;
        assert!(
            r.judged(),
            "a changed pass was judged, whatever its groups say"
        );
    }

    #[test]
    fn found_good_only_when_every_frame_fits_and_none_is_left_unchecked() {
        let mut r = unchanged(&[], "Every frame fits its neighbours as stored.");
        r.groups = vec![group(&[0, 1, 2], Verdict::Main)];
        assert!(r.found_good(), "every frame fits, none unchecked");
        // A frame left where it was stored on proof is not "unchecked".
        r.groups.push(group(
            &[3],
            Verdict::NotChecked(format!("it stays {STAYED_MARK}")),
        ));
        assert!(r.found_good());
        // A frame that could not be checked: not good, however well the rest fits.
        r.groups.push(not_checked(&[4]));
        assert!(!r.found_good(), "a partly judged pass is not found good");
        // Sparse views: empty space could not be checked everywhere.
        let mut r = unchanged(&[], "Every frame fits its neighbours as stored.");
        r.groups = vec![group(&[0, 1, 2], Verdict::Main)];
        r.sparse_views = true;
        assert!(
            !r.found_good(),
            "sparse views mean only a partial judgement"
        );
        // A refusal and a changed pass are never "good".
        assert!(!unchanged(&[], "too few frames").found_good());
        let mut r = unchanged(&[], "Every frame fits its neighbours as stored.");
        r.decision = Decision::Changed;
        assert!(!r.found_good(), "a changed pass was not left as stored");
        // "No clear gain" judged the pass but did not find it good.
        let mut r = unchanged(&[], "No clear gain: every frame that would move stands where the rest of the pass saw empty space, so the pass is left as stored.");
        r.groups = vec![group(&[0, 1, 2], Verdict::Main)];
        assert!(r.judged() && !r.found_good());
        assert!(
            !r.partly_judged(),
            "a 'no clear gain' pass was judged, not partly"
        );
    }

    #[test]
    fn partly_judged_is_fits_as_stored_but_not_good() {
        // Every frame fits, but one could not be checked against the rest: partly judged.
        let mut r = unchanged(&[], "Every frame fits its neighbours as stored, but 1 frame could not be checked against the rest of the pass.");
        r.groups = vec![group(&[0, 1, 2], Verdict::Main), not_checked(&[3])];
        assert!(r.judged() && !r.found_good() && r.partly_judged());
        // Sparse views with every frame fitting: partly judged too.
        let mut r = unchanged(&[], "Every frame fits its neighbours as stored, but some frames have too few depth points, so empty space could not be checked everywhere.");
        r.groups = vec![group(&[0, 1, 2], Verdict::Main)];
        r.sparse_views = true;
        assert!(r.partly_judged());
        // Found good, refused, changed and "no clear gain" are not partly judged.
        let mut r = unchanged(&[], "Every frame fits its neighbours as stored.");
        r.groups = vec![group(&[0, 1, 2], Verdict::Main)];
        assert!(r.found_good() && !r.partly_judged());
        assert!(!unchanged(&[], "too few frames").partly_judged());
        let mut r = unchanged(&[], "Every frame fits its neighbours as stored.");
        r.decision = Decision::Changed;
        assert!(!r.partly_judged());
    }

    fn group(frames: &[usize], verdict: Verdict) -> Group {
        let at = |i: usize| (0u32, i as u64 + 1, (i as u64 + 1) * 66);
        Group {
            frames: frames.to_vec(),
            first: at(frames[0]),
            last: at(*frames.last().expect("a group has frames")),
            points: frames.len(),
            verdict,
        }
    }

    fn not_checked(frames: &[usize]) -> Group {
        group(frames, Verdict::NotChecked("too little shape".into()))
    }

    /// A fit of the given quality whose frames are `turn` degrees apart.
    fn fit(turn: f64, quality: f64) -> Option<Pair> {
        Some(Pair {
            rel: Pose::small(&[0.0, 0.0, turn.to_radians(), 0.0, 0.0, 0.0], DVec3::ZERO),
            pivot: DVec3::ZERO,
            lever: 50.0,
            info: [[0.0; 6]; 6],
            loose_info: [[0.0; 6]; 6],
            directions: [([0.0; 6], 0.0); 6],
            weak: 0,
            weakest_share: 0.1,
            partners: 1000,
            quality,
            rms_mm: 0.1,
            look: Look::default(),
            lead: f64::INFINITY,
        })
    }

    #[test]
    fn many_links_of_a_frame_are_capped_in_the_warning_but_not_in_the_refusal() {
        // Held by 24 links: enough together, too little if they count as six.
        let held = 2.0 / (0.35 * 0.35);
        assert_eq!(holds(held, 24, 0.35), (false, true));
        assert_eq!(holds(held, 6, 0.35), (false, false));
        assert_eq!(holds(held / 4.0, 24, 0.35), (true, true));
    }

    #[test]
    fn a_reference_pair_turns_enough_to_be_independent() {
        // Neighbouring frames of a dense pass share their speckle: the pair 4 frames on, which
        // turns 3 degrees, stands for frame 0, not the closer one.
        let pairs = [(0, 1), (0, 4)];
        let found = [fit(0.5, 0.99), fit(3.0, 0.8)];
        let chosen = reference_pairs(&pairs, &found);
        assert_eq!(chosen.len(), 1);
        assert_eq!(chosen[0].1.quality, 0.8);
        // Where none turns that far, the closest one.
        let found = [fit(0.5, 0.99), fit(1.5, 0.8)];
        assert_eq!(reference_pairs(&pairs, &found)[0].1.quality, 0.99);
    }

    #[test]
    fn where_the_neighbours_fit_worse_the_limit_follows_them_a_little() {
        let n = 30;
        let pairs: Vec<(usize, usize)> = (0..n - 1).map(|i| (i, i + 1)).collect();
        let found: Vec<Option<Pair>> = (0..n - 1)
            .map(|i| fit(3.0, if i < 15 { 0.9 } else { 0.5 }))
            .collect();
        let usual = Usual {
            quality: 0.9,
            through: 0.0,
        };
        let q = local_quality(n, &pairs, &found, &usual, &PairSettings::default());
        assert_eq!(q[5], 0.9);
        assert!(
            (q[25] - 0.72).abs() < 1e-9,
            "never below four fifths: {}",
            q[25]
        );
    }

    #[test]
    fn a_poor_fit_counts_against_a_group_where_only_covered_points_show_it() {
        let usual = Usual {
            quality: 1.0,
            through: 0.0,
        };
        let e = Evidence {
            pairs: 10,
            through: 0.0,
            judged: 0,
            fit_judged: 1000,
            fits: 500.0,
            ..Evidence::default()
        };
        assert!(e.contradicts(&Settings::default(), &usual));
    }

    #[test]
    fn a_gap_without_a_similar_right_view_needs_strong_free_space() {
        let usual = Usual {
            quality: 0.98,
            through: 0.0,
        };
        // Rule: low fit across a gap is not proof. Without a similar right view, only surface
        // clearly seen through (over 5 %) condemns; 1 % and a poor fit leave the frames in place.
        let e = Evidence {
            pairs: 10,
            through: 10.0,
            judged: 1000,
            fit_judged: 1000,
            fits: 100.0,
            has_gap: true,
            gap_through: 10.0,
            gap_judged: 1000,
            unreferenced_gap_pairs: 10,
            ..Evidence::default()
        };
        assert!(!e.contradicts(&Settings::default(), &usual));
        assert!(!e.contradicts_by_free(&Settings::default(), &usual));
        let strong = Evidence {
            through: 60.0,
            gap_through: 60.0,
            ..e
        };
        assert!(strong.contradicts_by_free(&Settings::default(), &usual));
        assert!(strong.contradicts(&Settings::default(), &usual));
        let referenced = Evidence {
            referenced_pairs: 10,
            referenced_fit_judged: 1000,
            referenced_fits: 100.0,
            referenced_expected_fits: 980.0,
            referenced_judged: 1000,
            ..e
        };
        assert!(referenced.contradicts(&Settings::default(), &usual));
    }

    #[test]
    fn a_similar_right_view_sets_the_gap_free_space_limit() {
        let usual = Usual {
            quality: 0.98,
            through: 0.0,
        };
        // Right views at this turn also see 20 % through and allow twice that. The raw share must
        // not fall back to the 5 % unreferenced rule, and the good fit is not a contradiction.
        let e = Evidence {
            pairs: 10,
            through: 200.0,
            judged: 1000,
            fit_judged: 1000,
            fits: 950.0,
            has_gap: true,
            referenced_pairs: 10,
            referenced_fit_judged: 1000,
            referenced_fits: 950.0,
            referenced_expected_fits: 980.0,
            referenced_judged: 1000,
            referenced_through: 200.0,
            referenced_expected_through: 400.0,
            ..Evidence::default()
        };
        assert!(!e.strong_gap_free_for(3, &Settings::default()));
        assert!(!e.contradicts(&Settings::default(), &usual));
    }

    #[test]
    fn tiny_free_space_samples_never_pool_into_a_contradiction() {
        let mut e = Evidence::default();
        let tiny = Look {
            judged: [25, 25],
            through: [2, 2],
            covered: [25, 25],
        };
        for _ in 0..6 {
            e.add(tiny, 0.0, None, true);
        }
        // Raw totals would be 24 through of 300 (8 %), but every pair's own conflict is zero.
        assert_eq!(e.pairs, 6);
        assert_eq!(e.judged, 0);
        assert_eq!(e.gap_judged, 0);
        assert!(!e.contradicts_by_free_for(3, &Settings::default(), &Usual::NONE));
        assert!(!e.contradicts_for(3, &Settings::default(), &Usual::NONE));
    }

    #[test]
    fn only_eligible_pairs_count_towards_a_small_groups_four_pair_gate() {
        let s = Settings::default();
        let usual = Usual {
            quality: 1.0,
            through: 0.0,
        };
        let mut e = Evidence {
            pairs: 4,
            judged: 1000,
            fit_judged: 1000,
            fits: 100.0,
            has_gap: true,
            referenced_pairs: 1,
            unreferenced_gap_pairs: 3,
            referenced_fit_judged: 1000,
            referenced_fits: 100.0,
            referenced_expected_fits: 1000.0,
            referenced_judged: 1000,
            ..Evidence::default()
        };
        assert!(!e.contradicts_for(1, &s, &usual));
        e.pairs = 7;
        e.referenced_pairs = 4;
        assert!(e.contradicts_for(1, &s, &usual));
    }

    #[test]
    fn splitting_a_contradicting_main_group_keeps_a_clear_majority_and_refuses_a_tie() {
        // 14 frames on side A (0..14), 6 frames on side B (14..20), dense internal links, a few
        // false flat-face cross-links, and conflict edges between A and B.
        let make_links = |from: usize, to: usize| -> Vec<(usize, usize)> {
            (from..to)
                .flat_map(|i| (i + 1..to.min(i + 4)).map(move |j| (i, j)))
                .collect()
        };
        let mut agreeing = make_links(0, 14);
        agreeing.extend(make_links(14, 20));
        // Weak cross-links between A and B.
        agreeing.extend([(2, 15), (5, 16), (8, 17)]);
        let conflicts = vec![(0, 14), (1, 15), (3, 16), (6, 17), (9, 18), (12, 19)];
        let pts = vec![1000usize; 20];
        let (winner, parts) = split_contradicting(20, &agreeing, &conflicts, &pts, 4)
            .expect("14 vs 6 has a clear majority");
        assert_eq!(winner, (0..14).collect::<Vec<_>>());
        assert_eq!(parts.len(), 2);

        // Equal halves (10 vs 10): no clear majority -> must refuse (None).
        let mut tie_agree = make_links(0, 10);
        tie_agree.extend(make_links(10, 20));
        tie_agree.extend([(2, 12), (5, 15)]);
        let tie_conf = vec![(0, 10), (1, 11), (3, 13), (6, 16), (8, 18)];
        assert!(split_contradicting(20, &tie_agree, &tie_conf, &pts, 4).is_none());
    }

    #[test]
    fn strict_retry_margin_rejects_borderline_noise_and_accepts_clear_gain() {
        let s = Settings::default();
        let mut r = unchanged(&[], "");
        r.moved = true;
        // Marginal noise flip (open_rim_cup numbers): passes default HoldOut::better, fails margin.
        let noise_h = HoldOut {
            short: Predicted {
                links: 266,
                before_median: 0.083,
                before_p95: 0.399,
                after_median: 0.070,
                after_p95: 0.268,
            },
            long: Predicted {
                links: 61,
                before_median: 0.096,
                before_p95: 0.184,
                after_median: 0.084,
                after_p95: 0.159,
            },
            single: Predicted::default(),
        };
        assert!(noise_h.better(&s));
        r.holdout = Some(noise_h);
        assert!(!strict_retry_proven(&r, &s));

        // Clear drift repair: accepted.
        r.holdout = Some(HoldOut {
            short: Predicted {
                links: 250,
                before_median: 0.30,
                before_p95: 0.75,
                after_median: 0.07,
                after_p95: 0.27,
            },
            long: Predicted {
                links: 220,
                before_median: 0.29,
                before_p95: 0.75,
                after_median: 0.07,
                after_p95: 0.29,
            },
            single: Predicted::default(),
        });
        assert!(strict_retry_proven(&r, &s));

        // Single-frame proof: accepted directly.
        r.holdout = Some(HoldOut {
            single: Predicted {
                links: 15,
                before_median: 1.5,
                before_p95: 2.0,
                after_median: 0.1,
                after_p95: 0.2,
            },
            ..noise_h
        });
        assert!(strict_retry_proven(&r, &s));
    }

    #[test]
    fn has_jump_between_distinguishes_a_jump_from_smooth_drift_and_single_outliers() {
        let s = Settings::default();
        let main: Vec<usize> = (0..20).collect();
        let middles = vec![DVec3::ZERO; 20];
        let solved: Vec<Pose> = (0..20)
            .map(|i| Pose {
                q: glam::DQuat::IDENTITY,
                t: DVec3::new(i as f64 * 5.0, 0.0, 0.0),
            })
            .collect();
        // Smooth drift: 0.2 mm per step -> 3.8 mm total, no jump.
        let drifted: Vec<Pose> = solved
            .iter()
            .enumerate()
            .map(|(i, p)| Pose {
                q: p.q,
                t: p.t + DVec3::new(0.0, i as f64 * 0.2, 0.0),
            })
            .collect();
        assert!(!has_jump_between(
            &main, &drifted, &solved, &middles, &s, 0, 19
        ));

        // Single outlier frame at 10 (5 mm off, then back) -> not a jump across the pass.
        let mut outlier = solved.clone();
        outlier[10].t.y += 5.0;
        assert!(!has_jump_between(
            &main, &outlier, &solved, &middles, &s, 0, 19
        ));

        // Real jump of 5 mm from frame 10 onward -> detected.
        let mut jumped = solved.clone();
        for p in &mut jumped[10..] {
            p.t.y += 5.0;
        }
        assert!(has_jump_between(
            &main, &jumped, &solved, &middles, &s, 0, 19
        ));
        assert!(!has_jump_between(
            &main, &jumped, &solved, &middles, &s, 0, 9
        ));
        assert!(!has_jump_between(
            &main, &jumped, &solved, &middles, &s, 10, 19
        ));
    }

    #[test]
    fn summary_is_truthful_for_sparse_unchecked_short_and_flat_symmetry_cases() {
        // 1. Short pass (14 frames in main, 13 moved, 0 set aside, 0 unchecked): the summary
        //    counts the moved frames and claims nothing about a "0 set aside".
        let mut r = unchanged(&[], "");
        r.decision = Decision::Changed;
        r.moved = true;
        r.moved_frames = 13;
        r.groups = vec![group(&(0..14).collect::<Vec<_>>(), Verdict::Main)];
        let s = r.summary();
        assert!(
            s.contains("13 frames moved to a better place") && !s.contains("set aside"),
            "short pass all-moved summary wrong: {s}"
        );

        // 2. Even 1 unchecked frame is named next to the moved count.
        let mut r = unchanged(&[], "");
        r.decision = Decision::Changed;
        r.moved = true;
        r.moved_frames = 49;
        r.groups = vec![
            group(&(0..50).collect::<Vec<_>>(), Verdict::Main),
            not_checked(&[50]),
        ];
        let s = r.summary();
        assert!(
            s.contains("49 frames moved to a better place") && s.contains("1 frame not checked"),
            "unchecked frame missing from the summary: {s}"
        );

        // 3. At most one uncertainty sentence, the flat-surface one first; sparse views alone
        //    give the sparse sentence.
        r.sparse_views = true;
        r.flat_symmetry_risk = true;
        let s = r.summary();
        assert!(
            s.contains("Flat surfaces dominate") && !s.contains("too few depth points"),
            "more than one uncertainty sentence, or the wrong one: {s}"
        );
        r.flat_symmetry_risk = false;
        let s = r.summary();
        assert!(
            s.contains("too few depth points") && !s.contains("Flat surfaces"),
            "sparse sentence missing: {s}"
        );
    }

    #[test]
    fn set_aside_reason_matches_contradicts_by_free_measure() {
        let s = Settings::default();
        let usual = Usual {
            quality: 0.9,
            through: 0.003,
        };
        // Conflict = 0.008 exceeds raw contradict_through_alone (0.005), but after subtracting
        // 2 * usual.through (0.006) it is 0.002 <= 0.005: only poor fit contradicts here.
        let e = Evidence {
            pairs: 6,
            through: 8.0,
            judged: 1000,
            fits: 500.0,
            fit_judged: 1000,
            ..Evidence::default()
        };
        assert!(e.contradicts(&s, &usual));
        assert!(!e.contradicts_by_free(&s, &usual));
        // A 1- or 2-frame group needs stronger evidence: fewer than 4 pairs or borderline free-space
        // conflict (0.7 % vs 1.0 %) does not set it aside, while clear conflict (2 %) still does.
        let borderline = Evidence {
            pairs: 5,
            through: 7.0,
            judged: 1000,
            fits: 800.0,
            fit_judged: 1000,
            ..Evidence::default()
        };
        let clean = Usual {
            quality: 0.9,
            through: 0.0,
        };
        assert!(borderline.contradicts_for(4, &s, &clean));
        assert!(!borderline.contradicts_for(1, &s, &clean));
        assert!(!borderline.contradicts_for(2, &s, &clean));
        let clear = Evidence {
            pairs: 5,
            through: 20.0,
            judged: 1000,
            fits: 400.0,
            fit_judged: 1000,
            ..Evidence::default()
        };
        assert!(clear.contradicts_for(1, &s, &clean));
    }

    #[test]
    fn folded_runs_do_not_reach_across_checked_frames_and_keep_the_largest_last() {
        // Interleaved groups: {5, 50} and {6} with a Main frame at 10 between them must not merge.
        let raw = vec![
            not_checked(&[5, 50]),
            not_checked(&[6]),
            group(&[10], Verdict::Main),
        ];
        let folded = fold_not_checked(raw);
        assert_eq!(folded.len(), 3, "{folded:?}");
        assert_eq!(folded[0].frames, vec![5, 50]);
        assert_eq!(folded[1].frames, vec![6]);

        // Without a checked frame in between they merge, and `last` is the largest frame's,
        // not the last group merged in (frame 6 would report the run as "5 to 6").
        let raw = vec![not_checked(&[5, 50]), not_checked(&[6])];
        let folded = fold_not_checked(raw);
        assert_eq!(folded.len(), 1, "{folded:?}");
        assert_eq!(folded[0].frames, vec![5, 6, 50]);
        assert_eq!(folded[0].first, (0, 6, 6 * 66), "{folded:?}");
        assert_eq!(folded[0].last, (0, 51, 51 * 66), "{folded:?}");

        // Contiguous runs of one reason still fold into one, last taken from the largest frame.
        let raw = vec![not_checked(&[1, 2]), not_checked(&[3, 4])];
        let folded = fold_not_checked(raw);
        assert_eq!(folded.len(), 1, "{folded:?}");
        assert_eq!(folded[0].frames, vec![1, 2, 3, 4]);
        assert_eq!(folded[0].last, (0, 5, 5 * 66));

        // A different reason does not merge.
        let raw = vec![
            not_checked(&[1, 2]),
            group(&[3], Verdict::NotChecked("another reason".into())),
            not_checked(&[4]),
        ];
        let folded = fold_not_checked(raw);
        assert_eq!(folded.len(), 3, "{folded:?}");
        // A checked frame inside an earlier run's span blocks a later merge that would reach
        // across it, even when that frame is only processed afterwards.
        let raw = vec![
            not_checked(&[4, 9]),
            not_checked(&[5]),
            group(&[6], Verdict::Main),
        ];
        let folded = fold_not_checked(raw);
        assert_eq!(folded.len(), 3, "{folded:?}");
        assert_eq!(folded[0].frames, vec![4, 9]);
        assert_eq!(folded[1].frames, vec![5]);
    }
}
