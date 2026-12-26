//! Colour + geometry tracking of one frame (stage S4 of the colour-geometry plan,
//! `docs/reports/2026-12-22-colour-geometry-s2.md` and `2026-12-23-colour-s2-fix.md`), armed per frame by the pipeline
//! ([`Tracker::set_joint_colour`]).
//!
//! The pose comes from the frame's colour matches and its surface, fitted together
//! ([`align_joint`]). Where a fit *starts* - the colour pose, the motion measured on earlier
//! frames, the last pose - decides nothing: every start is fitted to the same rows and the
//! results compete. A frame is fused only when the measurements decide its pose:
//!
//! - no clearly different fit explains them nearly as well ([`JointColourConfig::margin_matches`]),
//!   and where the colour matches alone do not hold the pose such a fit is searched for: from both
//!   sides along the direction the measurements see least ([`JointColourConfig::probe_mm`]);
//! - they pin the pose in every direction ([`Tracker::pinned`]); the spin of a round object
//!   without colour matches is pinned by nothing, whatever pose a fit returns.
//!
//! A pose far from where the motion measured so far leads, and any first one after a loss, is only
//! tentative however well it is measured: shown, not fused, and proven when the next frame's own
//! measurements continue it. An undecided frame that agrees with the motion is followed for a few
//! frames and not fused; any other is dropped.

use crate::colour_constraints::ColourConstraints;
use crate::point_to_plane::{align_joint, jacobi6, moved_about_centre, AlignResult, ColourTerms, JointResult, Mat6, PlaneTarget};
use crate::{compose, pivot_diff, Tracker, STALE_POSE_MS};
use glam::{Quat, Vec3};
use scancraft_core::{DepthMap, PinholeIntrinsics, Transform};
use serde::{Deserialize, Serialize};
use std::collections::{HashSet, VecDeque};

/// What the evidence of one frame said ([`crate::FitDiag::verdict`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointVerdict {
    /// The measurements decide the pose: accepted, may be fused.
    Decided,
    /// They do not, but the pose agrees with the motion measured so far: accepted, not fused.
    Followed,
    /// They decide a pose the motion so far did not lead to, or the first one after a loss: accepted,
    /// not fused, and remembered. The next frame decides when its own measurements continue it.
    Tentative,
    /// They do not and nothing vouches for the pose, or the pose is out of reach: the frame is lost.
    Dropped,
}

/// Settings of the joint colour + geometry fit. Inert by itself: the pipeline arms the fit per
/// frame only for the passes the colour-geometry options reach.
#[derive(Debug, Clone, PartialEq)]
pub struct JointColourConfig {
    /// Geometric noise sigma, mm: with `kappa` it sets the colour rows' weight
    /// (`lambda = kappa * sigma_geo^2 / sigma_c^2`).
    pub sigma_geo_mm: f64,
    /// Weight factor of the colour rows against the geometric ones.
    pub kappa: f64,
    /// How much more a match weighs in a fit than when fits are compared. The errors of the
    /// thousands of surface points are not independent (neighbours share the noise of the depth
    /// image), so the plain sum overrates the surface: it held back every turn by 1-3 %. Not higher,
    /// because where the surface does see the pose it sees it better than noisy matches.
    pub fit_weight: f64,
    /// The colour sigma is the proposal RMS clamped to `[sigma_px_min, sigma_px_max]`, px; the
    /// middle of that range without a proposal.
    pub sigma_px_min: f64,
    pub sigma_px_max: f64,
    /// Colour Huber threshold, in sigmas.
    pub huber_sigmas: f64,
    /// An observation this close (px) to where a pose puts it supports the pose; further away it
    /// costs the same however far it is.
    pub support_gate_px: f64,
    /// A strong proposal is contradicted by a pose that keeps less than this share of its
    /// supporting observations.
    pub keep_share: f64,
    /// A proposal with fewer inliers than this, or a worse RMS than `strong_max_rms_px`, competes
    /// with the other starts; a strong one whose fit is pinned needs no competition.
    pub weak_proposal_inliers: usize,
    pub strong_max_rms_px: f32,
    /// Two fits closer than this (pivot distance) are the same answer.
    pub same_deg: f32,
    pub same_mm: f32,
    /// A fit beats a different one only when it explains the measurements better by as much as
    /// this many colour matches weigh.
    pub margin_matches: f64,
    /// Surface information in a direction counts only above this share of the best-seen
    /// direction's. The noise of the normals makes even a perfectly round surface look as if it
    /// held its spin a little.
    pub surface_floor: f64,
    /// How much evidence the matches need to hold a pose depends on where it is. Where the motion so
    /// far leads (within `same_deg` / `same_mm`) `near_share` of them is enough; from there to the edge of
    /// "near" it rises to more than the best of all wrong spins may explain by chance (`chance_share`).
    /// After a loss it takes `strong_share` of them and at least `strong_min` (or
    /// `weak_proposal_inliers` beyond chance), and the pose is still only tentative: a repeating print or a
    /// few dozen wrong matches also agree.
    pub near_share: f32,
    pub chance_share: f32,
    pub strong_share: f32,
    pub strong_min: usize,
    /// "Near": within this share of the usual step, but at least and at most these (degrees, mm).
    pub foreseen_steps: f32,
    pub foreseen_min: (f32, f32),
    pub foreseen_max: (f32, f32),
    /// Beyond that, up to here (degrees, mm), the matches have to rule out chance and be at least
    /// `weak_proposal_inliers`: a turn can be very uneven.
    pub foreseen_wide: (f32, f32),
    /// The surface holds a pose without the matches by more than `trusted_surface` of its information in
    /// the best-seen direction. (A misplaced round part shows 1-3 % about its axis; at its right place
    /// 0.1 %.) `agreed_surface` is enough when the surface alone leads back to the pose from both sides
    /// and fits as well as usual.
    pub trusted_surface: f64,
    pub agreed_surface: f64,
    /// How far to the sides the challengers start, mm at the RMS radius of the frame's points
    /// (about 6 degrees of a hand-sized part's turn).
    pub probe_mm: f64,
    /// A frame whose surface fits this many times worse than usual is challenged when it claims
    /// that the object did not move.
    pub misfit_factor: f64,
    /// A point moved when the depth around its pixel changed by more than this since an earlier
    /// keyframe, mm; when more than `moved_share` of the points did, unmoved ones may be background.
    pub moved_mm: f32,
    pub moved_share: f32,
    /// Undecided frames followed in a row (not fused) before the pass counts as lost.
    pub follow_frames: usize,
    /// Unmoved matches count when there are this many more than the background usually gives, or
    /// `still_share` of the pass's usual support if that is more: then the object stands still.
    pub still_min: usize,
    pub still_share: f32,
    /// When this share of all matches did not move the object has stopped, whatever its usual support
    /// (with `strong_min` more of them than the background gives, and when the depth image agrees).
    pub stopped_share: f32,
}

impl Default for JointColourConfig {
    fn default() -> Self {
        Self {
            sigma_geo_mm: 0.5,
            kappa: 4.0,
            fit_weight: 8.0,
            sigma_px_min: 1.0,
            sigma_px_max: 3.0,
            huber_sigmas: 1.5,
            support_gate_px: 4.0,
            keep_share: 0.75,
            weak_proposal_inliers: 25,
            strong_max_rms_px: 2.5,
            same_deg: 0.75,
            same_mm: 3.0,
            margin_matches: 4.0,
            surface_floor: 0.01,
            near_share: 0.15,
            chance_share: 0.3,
            strong_share: 0.65,
            strong_min: 16,
            foreseen_steps: 0.5,
            foreseen_min: (2.0, 3.0),
            foreseen_max: (5.0, 10.0),
            foreseen_wide: (10.0, 10.0),
            trusted_surface: 0.1,
            agreed_surface: 0.02,
            probe_mm: 8.0,
            misfit_factor: 2.0,
            moved_mm: 1.0,
            moved_share: 0.02,
            follow_frames: 5,
            still_min: 8,
            still_share: 0.35,
            stopped_share: 0.9,
        }
    }
}

impl JointColourConfig {
    /// How many of `n` matches chance does not explain: three standard deviations above
    /// `chance_share` of them (9 of 12, 13 of 20, 21 of 40, 44 of 100).
    fn beyond_chance(&self, n: usize) -> f32 {
        self.above_chance(n, 3.0)
    }

    /// How many of `n` matches say what they say whatever the motion so far: most of them, or many beyond
    /// chance.
    fn clear(&self, n: usize) -> f32 {
        (self.strong_share * n as f32).max(self.strong_min as f32).min(self.many(n))
    }

    fn many(&self, n: usize) -> f32 {
        self.beyond_chance(n).max(self.weak_proposal_inliers as f32)
    }

    fn above_chance(&self, n: usize, deviations: f32) -> f32 {
        let (n, p) = (n as f32, self.chance_share);
        p * n + deviations * (p * (1.0 - p) * n).sqrt()
    }

    /// [`Self::terms`] for a fit on every `step`th surface point.
    fn fit_terms<'a>(&self, c: &'a ColourConstraints, gates_px: &'a [f64], unmoved: Option<&'a [bool]>, step: usize) -> ColourTerms<'a> {
        let terms = self.terms(c, gates_px);
        ColourTerms { unmoved, lambda: self.fit_weight * terms.lambda / step as f64, ..terms }
    }

    /// The colour terms of one frame's constraints, with the colour gate per ICP gate.
    pub fn terms<'a>(&self, c: &'a ColourConstraints, gates_px: &'a [f64]) -> ColourTerms<'a> {
        let sigma_c = if c.proposal.is_some() {
            (c.proposal_rms_px as f64).clamp(self.sigma_px_min, self.sigma_px_max)
        } else {
            0.5 * (self.sigma_px_min + self.sigma_px_max)
        };
        ColourTerms {
            c,
            lambda: self.kappa * self.sigma_geo_mm * self.sigma_geo_mm / (sigma_c * sigma_c),
            huber_px: self.huber_sigmas * sigma_c,
            gates_px,
            support_gate_px: self.support_gate_px,
            surface_floor: self.surface_floor,
            unmoved: None,
        }
    }
}

/// The measurement context a Continue preserves while motion history is cleared: quality
/// statistics and the depth references that tell the turning object from the static desk. This
/// contains no pose start, motion step, axis, turning rate or tentative path.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct JointLocatingData {
    support: VecDeque<usize>,
    background: VecDeque<usize>,
    misfit: VecDeque<usize>,
    references: VecDeque<(Transform, DepthMap)>,
    seen: Option<DepthMap>,
}

fn keep_newest<T>(q: &mut VecDeque<T>, limit: usize) {
    while q.len() > limit {
        q.pop_front();
    }
}

impl JointLocatingData {
    /// Applies the live history's bounds to data loaded from a project as well.
    pub fn bounded(mut self) -> Self {
        keep_newest(&mut self.support, HISTORY);
        keep_newest(&mut self.background, HISTORY);
        keep_newest(&mut self.misfit, HISTORY);
        keep_newest(&mut self.references, REFERENCES);
        self
    }

    fn is_empty(&self) -> bool {
        self.support.is_empty()
            && self.background.is_empty()
            && self.misfit.is_empty()
            && self.references.is_empty()
            && self.seen.is_none()
    }
}

/// What the joint fit remembers between frames.
#[derive(Debug, Clone, Default)]
pub(crate) struct JointHistory {
    /// The last decided pose and its device time.
    last: Option<(u64, Transform)>,
    /// The motion between the last two decided poses and the time it took: a start for the next
    /// fit and the reference an undecided pose is checked against, never a pose by itself.
    step: Option<(Transform, u64)>,
    /// Undecided frames followed since the last decided one.
    followed: usize,
    /// A frame was lost since the last decided one: the next pose is tentative wherever it is.
    lost: bool,
    /// The newest tentative pose, waiting for a frame that continues it.
    tentative: Option<Tentative>,
    /// What the frame being registered adds to the history once the tracker has finally accepted it.
    pending: Option<Pending>,
    /// Per decided frame: matches that supported its pose, and unmoved matches that contradicted
    /// it (the static background).
    support: VecDeque<usize>,
    background: VecDeque<usize>,
    /// Per decided frame: its surface misfit, 1/1000 mm^2.
    misfit: VecDeque<usize>,
    /// Depth images of a few keyframes and their poses, at least [`REFERENCE_DEG`] or
    /// [`REFERENCE_MM`] apart, newest last.
    references: VecDeque<(Transform, DepthMap)>,
    /// The depth image of the last decided frame.
    seen: Option<DepthMap>,
    /// The print was seen to repeat this far apart, mm ([`Tracker::learn_repeat`]). DURABLE
    /// evidence only: the one-frame two-place test ([`Tracker::two_place_evidence`]) and the
    /// colour tracker's durable mark. Never disproved.
    repeat_mm: Option<f32>,
    /// PROVISIONAL repeat evidence: keyframe self-test marks (the colour tracker's provisional
    /// mark). One picture's evidence; independent unique measurements can disprove a false mark
    /// (review point 4, run 3), which clears it for the rest of the session.
    repeat_provisional: Option<f32>,
    /// Consecutive locating frames whose own measurements uniquely support their lock pose
    /// while under a provisional mark (review point 4, run 3).
    repeat_clear: u8,
    /// The provisional mark was disproved; it stays cleared for the session.
    repeat_provisional_cleared: bool,
    /// A pose the two-place test is asked about ([`Tracker::learn_repeat`]): the moved matches of
    /// one frame are to be tested for supporting two poses at once.
    repeat_probe: Option<Transform>,
    /// The moved matches of this frame agree on a pose, as many as it takes to go by them.
    surely_turned: bool,
    /// Moved matches have said since the last decided frame that the object turned on: that it stands where
    /// it was last is wrong from then on, however many matches of the desk say it.
    turning: bool,
    /// The last frame's colour pose, when it was out of reach.
    far: Option<(u64, Transform)>,
    /// While lost: where the last frame with enough moved matches put the object.
    put: Option<(u64, Transform)>,
    /// See [`Tracker::start_next_joint_fit_only_at`].
    only_start: Option<Transform>,
    /// The decided poses of the pass, newest last, for the platter-axis measurement
    /// ([`Tracker::measure_axis`]). Cleared where the history is cleared.
    decided: VecDeque<(u64, Transform)>,
    /// The platter axis frozen when the current loss began ([`Tracker::joint_lost`]); `None`
    /// while tracking, on handheld passes, and when too little turn was measured before the
    /// loss (then the axis rule does not fire).
    axis: Option<TurnAxis>,
}

/// The platter axis measured from the decided frames before a loss ([`Tracker::measure_axis`]),
/// with the limits derived from their scatter. `point` is any point on the axis line; `dir` is
/// its unit direction.
#[derive(Debug, Clone, Copy)]
struct TurnAxis {
    dir: Vec3,
    point: Vec3,
    /// A recovery pose's turn axis may tilt this far from `dir`, degrees.
    tilt_deg: f32,
    /// ... and its translation may lie this far (mm) from what a turn about the line
    /// (`point`, `dir`) gives.
    mm: f32,
}

/// See [`JointVerdict::Tentative`].
#[derive(Debug, Clone, Copy)]
struct Tentative {
    ms: u64,
    pose: Transform,
    /// The motion that led to it from the tentative pose before it.
    step: Option<(Transform, u64)>,
    /// Its matches were too few to rule out chance: the frame that continues it has to do that.
    weak: bool,
}

#[derive(Debug, Clone)]
struct Pending {
    pose: Transform,
    verdict: JointVerdict,
    /// The decided pose continues the tentative one, not the last decided one.
    continues: bool,
    /// See [`Tentative::weak`].
    weak: bool,
    /// Matches that support the pose, unmoved ones that contradict it, and the surface misfit.
    support: Option<(usize, usize)>,
    misfit: usize,
    seen: Option<DepthMap>,
}

const HISTORY: usize = 50;
/// The slowest motion [`Tracker::in_reach`] allows for, whatever was measured before: an object that
/// stood still may start to turn.
const REACH_DEG_S: f32 = 30.0;
const REACH_MM_S: f32 = 60.0;
/// What moved is seen against the depth image of a keyframe this far back: against a nearer one a
/// slow object has not moved enough to tell it from the background.
const REFERENCE_DEG: f32 = 3.0;
const REFERENCE_MM: f32 = 5.0;
const REFERENCES: usize = 4;
/// Two depths this close show the same surface, mm (as in the visibility check).
const SAME_SURFACE_MM: f32 = 4.0;

fn median(h: &VecDeque<usize>) -> usize {
    let mut v: Vec<usize> = h.iter().copied().collect();
    if v.is_empty() {
        return 0;
    }
    let mid = v.len() / 2;
    *v.select_nth_unstable(mid).1
}

fn remember(h: &mut VecDeque<usize>, n: usize) {
    if h.len() == HISTORY {
        h.pop_front();
    }
    h.push_back(n);
}

/// A coarse-to-fine schedule: surface gates (mm) and the colour gate (px) of each.
struct Schedule {
    gates_mm: &'static [f32],
    gates_px: &'static [f64],
    /// How many of the gates only bring the frame near: they do with every [`COARSE_STEP`]th
    /// point, which takes most of the time out of a fit from further away.
    wide: usize,
}
const COARSE_STEP: usize = 4;
/// With fewer points than this in the coarse sample all of them are used throughout.
const COARSE_MIN: usize = 500;
/// From a colour pose: a wider gate would only let the outliers in that the colour solve left out.
const FROM_COLOUR: Schedule = Schedule { gates_mm: &[4.0, 2.0], gates_px: &[6.0, 4.0], wide: 0 };
/// From beside the best fit.
const CHALLENGE: Schedule = Schedule { gates_mm: &[15.0, 8.0, 4.0, 2.0], gates_px: &[16.0, 8.0, 5.0, 4.0], wide: 2 };
/// From the measured motion or the last pose, which can be several degrees off.
const FROM_MOTION: Schedule = Schedule { gates_mm: &[30.0, 15.0, 8.0, 4.0, 2.0], gates_px: &[24.0, 16.0, 8.0, 5.0, 4.0], wide: 3 };

/// Where a measured motion puts the frame, and how far from there a pose is still "near" it.
#[derive(Debug, Clone, Copy)]
struct Expected {
    pose: Transform,
    near: (f32, f32),
    /// No motion is known, `near` is only how far the object can have come: nothing leads anywhere, a pose is
    /// [`NEAR`] or not.
    wide: bool,
}

/// How far from where the measured motion leads a pose lies: 0 = there (`same_deg` / `same_mm`), up to
/// 1 = near it, as an uneven motion may be; [`AROUND`] it; [`ELSEWHERE`]. At the start of a pass, before any motion is
/// measured, everything the object can have come to by now is near.
type Place = f32;
const LED: Place = 0.0;
const NEAR: Place = 1.0;
/// See [`JointColourConfig::foreseen_wide`].
const AROUND: Place = 2.0;
const ELSEWHERE: Place = f32::INFINITY;

/// See [`Tracker::frame_rows`].
struct FrameRows {
    rows: ColourConstraints,
    /// Nearly all matches say that the object has stopped, and so does the depth image.
    stopped: bool,
    /// The pose the matches that moved in the image agree on.
    turned: Option<Transform>,
    /// Per point whether it may be background ([`Tracker::unmoved_points`]).
    unmoved: Option<Vec<bool>>,
}

struct Candidate {
    fit: JointResult,
    conflict: f32,
    label: &'static str,
}

impl Tracker {
    /// The pose of the frame from its colour matches and surface, or `None` when it has to be
    /// dropped. Sets the verdict and the joint diagnostics of [`Tracker::last_fit`].
    pub(crate) fn joint_frame(
        &mut self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        depth: Option<(&DepthMap, PinholeIntrinsics)>,
    ) -> Option<(AlignResult, f32, &'static str)> {
        let _span = scancraft_core::prof::span("cg.joint");
        let cfg = self.config.joint_colour.clone();
        let all = self.colour_constraints.take();
        let only = self.joint.only_start.take();
        let FrameRows { mut rows, stopped, turned, unmoved } = self.frame_rows(all.as_ref(), source, target, depth);
        let unmoved = unmoved.as_deref();
        let pivot = centre(source);
        self.learn_repeat(&mut rows, pivot);
        self.update_repeat_mark(&mut rows, pivot);
        let expected = self.expected_pose(pivot);
        let resumed = self.tentative_paths(pivot);

        let gate = cfg.support_gate_px as f32;
        // The proposal's support among the rows that count (a colour pose resting on the static
        // desk has little left).
        let proposal = rows.proposal.map(|p| (p, rows.support(&p, gate).0));
        let strong = proposal.is_some_and(|(_, n)| n >= cfg.weak_proposal_inliers) && rows.proposal_rms_px <= cfg.strong_max_rms_px;
        // Whether the matches a pose rests on are mostly unmoved ones: it says the object stands
        // still, and a background seen before the pass knows it says the same.
        let rests = |pose: &Transform| {
            let near = |o: &&crate::ColourObservation| rows.residual_px(pose, o).is_some_and(|r| r.length() <= gate);
            let (still, all) = rows.obs.iter().filter(near).fold((0, 0), |(s, n), o| (s + o.is_still() as usize, n + 1));
            2 * still > all
        };
        let refuted = |c: &Candidate| self.refuted(&c.fit.geometry.pose, rests(&c.fit.geometry.pose), all.as_ref(), turned.as_ref(), pivot);
        let usual_misfit = self.usual_misfit();
        let place = |pose: &Transform| self.placed(pose, expected.as_ref(), &resumed, pivot);
        let backed = |pose: &Transform| self.backed(pose, &rows, all.as_ref(), place(pose), &cfg) && self.told_apart(pose, &rows, expected.as_ref());
        let doubtful = |c: &Candidate| {
            let pose = &c.fit.geometry.pose;
            !self.pinned(&c.fit, &rows, backed(pose), false, &cfg) || rests(pose) && usual_misfit.is_none_or(|usual| c.fit.misfit_mm2 > cfg.misfit_factor * usual)
        };

        let mut found: Vec<Candidate> = Vec::with_capacity(6);
        if let Some(start) = only {
            self.fit_starts(source, target, depth, &rows, unmoved, &cfg, &[(start, "joint-test", FROM_COLOUR)], &mut found);
        } else if strong {
            let (p, _) = proposal.expect("strong needs one");
            self.fit_starts(source, target, depth, &rows, unmoved, &cfg, &[(p, "joint", FROM_COLOUR)], &mut found);
        }
        // Where the motion leads the colour pose needs no competition. Anywhere else the pose there has
        // to be asked too.
        let settled = strong && found.first().is_some_and(|b| place(&b.fit.geometry.pose) <= NEAR && !doubtful(b) && !contradicts(b, &rows, proposal, &cfg));
        if !settled && only.is_none() {
            let mut starts: Vec<(Transform, &'static str, Schedule)> = Vec::with_capacity(5);
            if let Some((p, _)) = proposal.filter(|_| !strong) {
                starts.push((p, "joint", FROM_COLOUR));
            }
            let motion = expected.map(|e| (e.pose, "joint-velocity"));
            for (pose, label) in motion.into_iter().chain([(self.current_pose, "joint-current")]) {
                if starts.iter().all(|(s, ..)| apart(s, &pose, pivot, 0.2, 1.0)) {
                    starts.push((pose, label, FROM_MOTION));
                }
            }
            // With the wide gates a frame can be pulled off a start that was right.
            starts.extend(motion.into_iter().chain(resumed.iter().map(|e| (e.pose, "joint-resumed"))).map(|(pose, label)| (pose, label, FROM_COLOUR)));
            self.fit_starts(source, target, depth, &rows, unmoved, &cfg, &starts, &mut found);
        }

        // One cost for all: the same number of surface points and the same matches.
        let lambda = cfg.terms(&rows, &[]).lambda;
        let points = |found: &[Candidate]| found.iter().map(|c| c.fit.comparable).min().unwrap_or(0) as f64;
        let cost = |c: &Candidate, points: f64| points * c.fit.misfit_mm2 + lambda * rows.cost(&c.fit.geometry.pose, gate);
        // A pose most of the matches agree on, or many beyond chance, and whose surface fits as usual is not beaten
        // by one that fits the surface a little better: a round part fits it everywhere, and by chance better
        // where it is not.
        let usable = |c: &Candidate| c.fit.misfit_mm2 <= self.most_misfit(&cfg).max(cfg.sigma_geo_mm * cfg.sigma_geo_mm);
        let clear = |c: &Candidate| usable(c) && !refuted(c) && {
            let pose = &c.fit.geometry.pose;
            rows.support(pose, gate).0 as f32 >= cfg.clear(offered(&rows, pose, gate))
        };
        let rank = |found: &mut Vec<Candidate>| {
            let n = points(found);
            found.sort_by(|a, b| clear(b).cmp(&clear(a)).then(cost(a, n).total_cmp(&cost(b, n))));
        };
        rank(&mut found);
        let (mut agreed, mut challenged) = (false, false);
        if let Some(best) = found.first().filter(|b| only.is_none() && doubtful(b)) {
            // Without matches that hold the pose the challengers go by the surface alone: when it leads
            // them back from both sides, it holds the pose - near where the motion leads. (A round part has
            // hollows elsewhere that do the same.)
            let colour = backed(&best.fit.geometry.pose);
            let none = ColourConstraints::none();
            let weakest = jacobi6(&held_by(&best.fit, cfg.surface_floor, if colour { 1.0 / cfg.fit_weight } else { 0.0 })).1;
            let sides = [cfg.probe_mm, -cfg.probe_mm].map(|mm| {
                let y: [f64; 6] = std::array::from_fn(|a| mm * weakest[a][0]);
                (moved_about_centre(&best.fit.geometry.pose, source, unmoved, &y), "joint-challenge", CHALLENGE)
            });
            let mut challengers = Vec::with_capacity(2);
            self.fit_starts(source, target, depth, if colour { &rows } else { &none }, unmoved, &cfg, &sides, &mut challengers);
            agreed = !colour && place(&best.fit.geometry.pose) <= NEAR && challengers.len() == 2 && challengers.iter().all(|c| !apart(&c.fit.geometry.pose, &best.fit.geometry.pose, pivot, cfg.same_deg, cfg.same_mm));
            challenged = true;
            found.append(&mut challengers);
            rank(&mut found);
        }
        let points = points(&found);
        let cost = |c: &Candidate| cost(c, points);
        let Some(best) = found.first() else {
            self.last_fit.verdict = Some(JointVerdict::Dropped);
            self.colour_constraints = all;
            return None;
        };
        let pose = best.fit.geometry.pose;
        // Review point 4 (run 3): a PROVISIONAL mark (keyframe self-test evidence) can be
        // disproved by independent unique measurements; a DURABLE mark (one-frame two-place
        // evidence) never is. Under a provisional-only mark every lock path below needs
        // `told_apart`, which returns false while lost under any mark, so one false self-test
        // mark refused every continued frame forever — measured: H_-7_260_0.2_9_-40_0.3_2
        // +cont=50-5 lost all 16 frames after the Continue. Two consecutive lost frames whose
        // own measurements uniquely support the best pose disprove the provisional mark for the
        // rest of the session. UNIQUE means independent evidence pins THIS place: the surface
        // fit holds all six directions at a good misfit — on a revolved part the spin is open
        // and at a wrong repeat the misfit is high, so a true repeat's mark is never
        // disproved — plus a clear colour majority no strong proposal contradicts, no
        // refutation, and the one-frame two-place test finding no second place. The mutation
        // waits until the verdict is computed (the closures above borrow `rows` and `self`),
        // so the clearing takes effect from the next frame.
        let mark_provisional = !self.joint.repeat_provisional_cleared && self.joint.repeat_mm.is_none() && self.joint.repeat_provisional.is_some();
        let disproof = if mark_provisional {
            let gate = cfg.support_gate_px as f32;
            let kept = rows.support(&pose, gate).0;
            let alone = self.majority(&pose, &rows, &cfg);
            let surface_alone = self.joint.lost && self.surface_holds_all_six(&best.fit, &rows, &cfg);
            let strong_n = if strong { proposal.map(|(_, n)| n) } else { None };
            let unique = surface_alone
                && alone
                && strong_n.is_none_or(|n| kept as f64 >= cfg.keep_share * n as f64)
                && !refuted(best)
                && self.two_place_evidence(&rows, &pose, pivot).is_none();
            Some(if unique { self.joint.repeat_clear.saturating_add(1) } else { 0 })
        } else {
            None
        };
        let at = place(&pose);
        let margin = cfg.margin_matches * lambda * cfg.support_gate_px * cfg.support_gate_px;
        let support = |c: &Candidate| rows.support(&c.fit.geometry.pose, gate).0;
        // Which fits explain the frame about as well as the best. Where the motion leads, one with half
        // the best's matches does: wrong ones can agree in larger numbers than the right ones.
        let best_clear = clear(best);
        let rivals = |c: &Candidate| cost(c) - cost(best) < margin && (clear(c) || !best_clear) || at > NEAR && place(&c.fit.geometry.pose) == LED && 2 * support(c) >= support(best).max(2 * cfg.still_min);
        let contested = found[1..].iter().any(|r| apart(&r.fit.geometry.pose, &pose, pivot, cfg.same_deg, cfg.same_mm) && rivals(r));
        let contradicted = strong && contradicts(best, &rows, proposal, &cfg);
        // The surface tells this pose from every other one tried, from both sides too. A few matches that agree
        // with it are then enough up to where an uneven turn can lead: they and the surface do not know of
        // each other.
        let mut others = found[1..].iter().filter(|r| apart(&r.fit.geometry.pose, &pose, pivot, cfg.same_deg, cfg.same_mm)).peekable();
        let distinct = challenged && usable(best) && !self.joint.lost && at <= AROUND && others.peek().is_some()
            && others.all(|r| points * (r.fit.misfit_mm2 - best.fit.misfit_mm2) >= DISTINCT * margin);
        let few = |pose: &Transform| (cfg.near_share * offered(&rows, pose, gate) as f32).max(cfg.still_min as f32);
        let held = backed(&pose) || distinct && support(best) as f32 >= few(&pose) && self.told_apart(&pose, &rows, expected.as_ref());
        let sure = !contested && !contradicted && !refuted(best) && !self.astray(&pose, &rows, expected.as_ref(), pivot) && self.pinned(&best.fit, &rows, held, agreed, &cfg);
        // Undecided: of the fits that explain the frame as well as the best, the one that agrees
        // with the motion so far may be followed for a while.
        // Where nothing else is backed by matches either, a better surface alone says nothing against it.
        let open = !backed(&pose);
        // A far pose after a loss stays lost (rule 3 of the colour-s2 frame-time brief): it is
        // not followed either, however well it continues a tentative path - two frames that
        // agree with each other are no evidence.
        let far_after_loss = |p: &Transform| self.joint.lost && self.far_from_led(p, pivot);
        let followed = (!sure && self.joint.followed < cfg.follow_frames)
            .then(|| found.iter().find(|c| place(&c.fit.geometry.pose) == LED && !refuted(c) && !far_after_loss(&c.fit.geometry.pose) && (rivals(c) || open && usable(c))))
            .flatten();
        // Too few matches to decide so far from where the motion leads, but clearly more than any other fit
        // that explains the frame has: the next one may prove it.
        let ahead = found.iter().rev().filter(|c| rivals(c) || open && usable(c)).max_by_key(|c| support(c));
        let thin = ahead.filter(|c| {
            let (pose, n) = (&c.fit.geometry.pose, support(c));
            let least = few(pose);
            let alone = found.iter().filter(|r| rivals(r) && apart(&r.fit.geometry.pose, pose, pivot, cfg.same_deg, cfg.same_mm)).all(|r| 2 * support(r) <= n);
            !sure && !refuted(c) && !self.joint.lost && self.joint.followed < cfg.follow_frames && place(pose) <= AROUND && alone && n as f32 >= least
                && !(strong && contradicts(c, &rows, proposal, &cfg))
                && self.pinned(&c.fit, &rows, true, false, &cfg)
                && self.told_apart(pose, &rows, expected.as_ref())
        });
        let weak = thin.is_some() || self.weak(&pose, &rows, backed(&pose), &cfg);
        let (verdict, best) = match (thin, followed) {
            _ if sure => {
                let alone = distinct || self.majority(&pose, &rows, &cfg);
                // After a loss a far pose is decided only by the surface alone: it must hold all
                // six directions and fit nowhere else (no rival tried fits it about as well; at
                // least one rival must have been tried, or "nowhere else" is unproven). Unlike
                // `distinct` this may hold while lost, and needs no challengers.
                let mut rivals = found[1..].iter().filter(|r| apart(&r.fit.geometry.pose, &pose, pivot, cfg.same_deg, cfg.same_mm)).peekable();
                let surface_alone = self.joint.lost
                    && self.surface_holds_all_six(&best.fit, &rows, &cfg)
                    && rivals.peek().is_some()
                    && rivals.all(|r| points * (r.fit.misfit_mm2 - best.fit.misfit_mm2) >= DISTINCT * margin);
                (self.judge(&pose, expected.as_ref(), &resumed, stopped, alone, surface_alone, best.fit.misfit_mm2, pivot, &cfg), best)
            }
            (Some(c), _) => ((JointVerdict::Tentative, false), c),
            (_, Some(c)) => ((JointVerdict::Followed, false), c),
            _ => ((JointVerdict::Dropped, false), best),
        };
        if let Some(streak) = disproof {
            if streak >= 2 {
                self.joint.repeat_provisional_cleared = true;
                self.joint.repeat_provisional = None;
                self.joint.repeat_clear = 0;
            } else {
                self.joint.repeat_clear = streak;
            }
        }
        self.last_fit.joint = Some(best.fit.diag);
        self.last_fit.colour_disagreed = contradicted;
        let (best_misfit, pose) = (best.fit.misfit_mm2, best.fit.geometry.pose);
        let accepted = (best.fit.geometry, best.conflict, best.label);
        if let Some(((_, last), (all, turned))) = self.joint.last.zip(all.as_ref().zip(turned)) {
            self.joint.turning |= self.excluded(&last, all, &turned, pivot);
        }
        let accept = self.conclude(verdict, sure, weak, pose, best_misfit, all.as_ref());
        self.keep_depth(depth);
        self.colour_constraints = all;
        accept.then_some(accepted)
    }

    /// Keeps what the frame says for [`Self::joint_accepted`]; whether the tracker may take the pose.
    fn conclude(&mut self, (verdict, continues): (JointVerdict, bool), sure: bool, weak: bool, pose: Transform, misfit_mm2: f64, all: Option<&ColourConstraints>) -> bool {
        let gate = self.config.joint_colour.support_gate_px as f32;
        self.last_fit.verdict = Some(verdict);
        self.joint.pending = None;
        if verdict == JointVerdict::Dropped {
            if sure {
                self.note_tentative(pose, weak);
            }
            return false;
        }
        let support = all.map(|c| {
            let background = c.obs.iter().filter(|o| o.is_still() && c.residual_px(&pose, o).is_none_or(|r| r.length() > gate)).count();
            (c.support(&pose, gate).0, background)
        });
        self.joint.pending = Some(Pending { pose, verdict, continues, weak, support, misfit: (misfit_mm2 * 1e3).round() as usize, seen: None });
        true
    }

    fn keep_depth(&mut self, depth: Option<(&DepthMap, PinholeIntrinsics)>) {
        if let Some(p) = self.joint.pending.as_mut().filter(|p| p.verdict == JointVerdict::Decided) {
            p.seen = depth.map(|(d, _)| d.clone());
        }
    }

    /// The tracker has finally accepted the joint fit's pose: only now it enters the history.
    pub(crate) fn joint_accepted(&mut self) {
        let Some(p) = self.joint.pending.take() else { return };
        match p.verdict {
            JointVerdict::Decided => self.note_decided(p),
            JointVerdict::Followed | JointVerdict::Tentative => {
                self.joint.followed += 1;
                if p.verdict == JointVerdict::Tentative {
                    self.note_tentative(p.pose, p.weak);
                }
            }
            JointVerdict::Dropped => {}
        }
    }

    /// Whether the last frame's moved matches said the object turned on (the `turned` argument
    /// of [`Tracker::unmoved_points`]): a round part turns without changing the depth, and the
    /// background cut is still meaningful then.
    pub(crate) fn joint_surely_turned(&self) -> bool {
        self.joint.surely_turned
    }

    /// The frame is lost, whatever the joint fit said about it.
    pub(crate) fn joint_lost(&mut self) {
        if self.joint_colour {
            self.joint.pending = None;
            // Review finding 1 / brief point 1b: freeze the platter axis when the loss begins,
            // measured from the decided frames before it. Called for every lost frame, so only
            // at the onset (`lost` was false); a Continue clears the history and with it the
            // axis, so no axis is frozen there.
            if !self.joint.lost {
                self.joint.axis = self.measure_axis();
            }
            self.joint.lost = true;
            self.last_fit.verdict = self.last_fit.verdict.map(|_| JointVerdict::Dropped);
        }
    }

    /// Continue Pass ([`Tracker::begin_locating`]): the joint history of the session before is
    /// cleared — its poses are in a frame the scanner has left, and nothing may be placed by
    /// them. The pass counts as lost (the scanner moved; the object did not): until colour or a
    /// surface that holds all six directions confirms the lock ([`Tracker::joint_vouches`]), the
    /// continued frames are shown and not fused. Build point 4 of the colour-s2 frame-time brief.
    ///
    /// Kept across the Continue: the quality statistics (`support`, `background`, `misfit` —
    /// they say how well a pose fit, not where; without them every frame whose matches mostly
    /// did not move counts as doubtful and the fit ranking goes wrong), the reference depth
    /// images (`references`, `seen` — views of the scene in the pass's own world frame, which
    /// the object has not left; they mask the background out of the fits, and without them the
    /// desk biases every fit after the lock), and the one-frame `repeat_mm` evidence. The repeat
    /// mark only refuses an ambiguous pose; unlike the pose, motion, axis and rate history it
    /// must protect even a depth-only first frame of the continued session.
    /// The bounded measurement context to persist for a disk Continue. Motion, axis, rate and
    /// tentative state are deliberately not part of it.
    pub fn export_joint_locating(&self) -> Option<JointLocatingData> {
        let data = JointLocatingData {
            support: self.joint.support.clone(),
            background: self.joint.background.clone(),
            misfit: self.joint.misfit.clone(),
            references: self.joint.references.clone(),
            seen: self.joint.seen.clone(),
        };
        (!data.is_empty()).then_some(data.bounded())
    }

    /// Restores [`Self::export_joint_locating`] after [`Self::begin_locating`], and performs the
    /// same history reset even on a rebuilt tracker that has not armed a frame yet. This supplies
    /// no pose or motion; the next frame's own measurements must still lock it.
    pub fn restore_joint_locating(&mut self, data: Option<JointLocatingData>) {
        let (support, background, misfit, references, seen) = match data {
            Some(data) => {
                let JointLocatingData {
                    support,
                    background,
                    misfit,
                    references,
                    seen,
                } = data.bounded();
                (support, background, misfit, references, seen)
            }
            None => (
                std::mem::take(&mut self.joint.support),
                std::mem::take(&mut self.joint.background),
                std::mem::take(&mut self.joint.misfit),
                std::mem::take(&mut self.joint.references),
                self.joint.seen.take(),
            ),
        };
        let repeat_mm = self.joint.repeat_mm;
        let repeat_provisional = self.joint.repeat_provisional;
        let repeat_provisional_cleared = self.joint.repeat_provisional_cleared;
        self.joint = JointHistory {
            lost: true,
            repeat_mm,
            repeat_provisional,
            repeat_provisional_cleared,
            support,
            background,
            misfit,
            references,
            seen,
            ..JointHistory::default()
        };
        self.turn_history = None;
        self.last_fit.verdict = None;
    }

    pub(crate) fn clear_joint_history(&mut self) {
        if self.joint_colour {
            let (support, background, misfit) = (std::mem::take(&mut self.joint.support), std::mem::take(&mut self.joint.background), std::mem::take(&mut self.joint.misfit));
            let (references, seen) = (std::mem::take(&mut self.joint.references), self.joint.seen.take());
            let repeat_mm = self.joint.repeat_mm;
            let repeat_provisional = self.joint.repeat_provisional;
            let repeat_provisional_cleared = self.joint.repeat_provisional_cleared;
            self.joint = JointHistory { lost: true, repeat_mm, repeat_provisional, repeat_provisional_cleared, support, background, misfit, references, seen, ..JointHistory::default() };
            // The platter may have been pushed or stopped during the pause: no turning-rate
            // sample from before it may refuse (or allow) a pose in the new session.
            self.turn_history = None;
            self.last_fit.verdict = None;
        }
    }

    /// Restores one-frame repeat evidence from the colour session. Combined by minimum: a
    /// handover can make the mark stricter, never weaker. This supplies no pose or motion.
    /// DURABLE evidence (the one-frame two-place test): never disproved.
    pub fn restore_joint_repeat_mark(&mut self, repeat_mm: Option<f32>) {
        if let Some(mm) = repeat_mm {
            self.joint.repeat_mm = self.joint.repeat_mm.into_iter().chain(Some(mm)).reduce(f32::min);
        }
    }

    /// Restores PROVISIONAL repeat evidence (keyframe self-test marks) from the colour session
    /// or from stored RGB keyframes. Combined by minimum like the durable mark, but clearable:
    /// independent unique measurements can disprove a false self-test mark (review point 4,
    /// run 3). Ignored once the provisional mark was disproved.
    pub fn restore_joint_repeat_provisional_mark(&mut self, repeat_mm: Option<f32>) {
        if self.joint.repeat_provisional_cleared {
            return;
        }
        if let Some(mm) = repeat_mm {
            self.joint.repeat_provisional = self.joint.repeat_provisional.into_iter().chain(Some(mm)).reduce(f32::min);
        }
    }

    /// The session's effective repeat mark (durable and, unless disproved, provisional), for
    /// the Continue handover and diagnostics.
    pub fn joint_repeat_mark(&self) -> Option<f32> {
        let provisional = if self.joint.repeat_provisional_cleared { None } else { self.joint.repeat_provisional };
        self.joint.repeat_mm.into_iter().chain(provisional).reduce(f32::min)
    }

    /// Whether the provisional repeat mark was disproved by independent unique measurements
    /// (review point 4, run 3). The pipeline hands this to the colour tracker so it stops
    /// exporting the disproved mark.
    pub fn joint_repeat_provisional_cleared(&self) -> bool {
        self.joint.repeat_provisional_cleared
    }

    /// For tests: the next joint fit starts at this pose and nowhere else (the truth, to tell a
    /// fit that went astray from measurements that say something else).
    #[doc(hidden)]
    pub fn start_next_joint_fit_only_at(&mut self, pose: Transform) {
        self.joint.only_start = Some(pose);
    }

    /// Whether the frame's measurements vouch for a pose found another way (a re-location
    /// against stored keyframes): they pin it, and no strong colour pose contradicts it.
    pub(crate) fn joint_vouches(
        &mut self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        depth: Option<(&DepthMap, PinholeIntrinsics)>,
        pose: &Transform,
    ) -> bool {
        let cfg = self.config.joint_colour.clone();
        let all = self.colour_constraints.take();
        let FrameRows { mut rows, stopped, turned, unmoved } = self.frame_rows(all.as_ref(), source, target, depth);
        let gate = cfg.support_gate_px as f32;
        let fit = align_joint(source, target, *pose, &[2.0], 1, Some(&cfg.fit_terms(&rows, &[cfg.support_gate_px], unmoved.as_deref(), 1)));
        let kept = rows.support(pose, gate).0;
        let strong = rows.proposal.map(|p| rows.support(&p, gate).0).filter(|&n| n >= cfg.weak_proposal_inliers);
        let pivot = centre(source);
        self.learn_repeat(&mut rows, pivot);
        self.update_repeat_mark(&mut rows, pivot);
        let (expected, resumed) = (self.expected_pose(pivot), self.tentative_paths(pivot));
        let at = self.placed(pose, expected.as_ref(), &resumed, pivot);
        let backed = self.backed(pose, &rows, all.as_ref(), at, &cfg) && self.told_apart(pose, &rows, expected.as_ref());
        let sure = self.pinned(&fit, &rows, backed, false, &cfg) && strong.is_none_or(|n| kept as f64 >= cfg.keep_share * n as f64)
            && !self.astray(pose, &rows, expected.as_ref(), pivot) && !self.refuted(pose, rows.obs.iter().any(|o| o.is_still()), all.as_ref(), turned.as_ref(), pivot);
        let alone = self.majority(pose, &rows, &cfg);
        // A far pose after a loss needs the surface alone; here no rival candidates were tried,
        // so only the six-directions part can be checked (the re-location that found this pose
        // already compared it against independent starts).
        let surface_alone = self.joint.lost && self.surface_holds_all_six(&fit, &rows, &cfg);
        // Review point 4 (run 3): a PROVISIONAL mark (keyframe self-test evidence) can be
        // disproved by independent unique measurements; a DURABLE mark (one-frame two-place
        // evidence) never is. Under a provisional-only mark both lock paths below used to
        // require a prior decided pose that locating itself cannot produce (`told_apart` returns
        // false while lost under any mark), so one false self-test mark refused every continued
        // frame forever — measured: H_-7_260_0.2_9_-40_0.3_2+cont=50-5 lost all 16 frames after
        // the Continue. Two consecutive lost frames whose own measurements uniquely support
        // their pose disprove the provisional mark for the rest of the session. UNIQUE means
        // independent evidence pins THIS place: the surface fit holds all six directions at a
        // good misfit (`surface_alone`) — on a revolved part the spin is open and at a wrong
        // repeat the misfit is high, so a true repeat's mark is never disproved — plus a clear
        // colour majority no strong proposal contradicts, no refutation, and the one-frame
        // two-place test finding no second place.
        if !self.joint.repeat_provisional_cleared && self.joint.repeat_mm.is_none() && self.joint.repeat_provisional.is_some() {
            let unique = surface_alone
                && alone
                && strong.is_none_or(|n| kept as f64 >= cfg.keep_share * n as f64)
                && !self.refuted(pose, rows.obs.iter().any(|o| o.is_still()), all.as_ref(), turned.as_ref(), pivot)
                && self.two_place_evidence(&rows, pose, pivot).is_none();
            self.joint.repeat_clear = if unique { self.joint.repeat_clear.saturating_add(1) } else { 0 };
            if self.joint.repeat_clear >= 2 {
                self.joint.repeat_provisional_cleared = true;
                self.joint.repeat_provisional = None;
                rows.repeat_provisional = None;
                rows.repeat_mm = rows.repeat_durable.into_iter().chain(self.joint.repeat_mm).reduce(f32::min);
            }
        }
        // While locating (Continue Pass, build point 4 of the colour-s2 frame-time brief) the
        // history before is cleared, so `judge` has no led pose to check against: the lock is
        // confirmed by the frame's own evidence instead — a clear majority of the moved matches
        // at the pose (colour), or a surface that holds all six directions and fits as well as
        // usual — and no strong colour pose contradicts it. Until one of the two confirms it,
        // the frame is shown and not fused.
        let verdict = if self.locating {
            // Brief point 2: a wrong side must not be taken. On a print that repeats itself the
            // moved matches support one repeat off just as well as the right pose, so a colour
            // majority alone must not confirm a lock while the mark says the print repeats:
            // `told_apart` asks whether this pose is distinguishable from one repeat off (while
            // lost under a mark it is not, and colour confirms nothing — the pass stays lost
            // rather than fusing the wrong side; measured: H_6 repeat=3 + cont fused one frame
            // 21 mm / 35 deg off without this check). A surface that holds all six directions
            // can still confirm an UNMARKED pose, but local surface rank cannot tell two repeats
            // apart, so the surface path needs `told_apart` too (independent review).
            let colour_confirms = alone && strong.is_none_or(|n| kept as f64 >= cfg.keep_share * n as f64) && self.told_apart(pose, &rows, expected.as_ref());
            // Review finding 2: a six-direction surface is not independent permission to ignore
            // the colour matches. If a strong proposal explains the frame elsewhere and this pose
            // keeps too few of its matches, the surface path must refuse the lock too.
            let surface_confirms = surface_alone && strong.is_none_or(|n| kept as f64 >= cfg.keep_share * n as f64) && self.told_apart(pose, &rows, expected.as_ref());
            let confirmed = (colour_confirms || surface_confirms) && !self.refuted(pose, rows.obs.iter().any(|o| o.is_still()), all.as_ref(), turned.as_ref(), pivot);
            // The axis rule of brief point 1b applies here too; after a Continue the history
            // (and with it the axis) is cleared, so it does not fire there.
            if confirmed && self.axis_allows(pose, pivot) { (JointVerdict::Decided, false) } else { (JointVerdict::Dropped, false) }
        } else if sure {
            self.judge(pose, expected.as_ref(), &resumed, stopped, alone, surface_alone, fit.misfit_mm2, pivot, &cfg)
        } else {
            (JointVerdict::Dropped, false)
        };
        let weak = self.weak(pose, &rows, backed, &cfg);
        let ok = self.conclude(verdict, sure, weak, *pose, fit.misfit_mm2, all.as_ref());
        self.keep_depth(depth);
        self.colour_constraints = all;
        ok
    }

    /// [`Self::counted_rows`], with the colour pose that explains them best as the proposal: the colour
    /// tracker's own, the moved matches' (where the tracker's is the still background's) or, when the object
    /// has stopped, the last one.
    fn frame_rows(&mut self, all: Option<&ColourConstraints>, source: &[(Vec3, Vec3)], target: &PlaneTarget, depth: Option<(&DepthMap, PinholeIntrinsics)>) -> FrameRows {
        let pivot = centre(source);
        let unmoved = self.unmoved_points(source, depth, false);
        let moved = unmoved.is_some();
        let (mut counted, surely) = self.counted_rows(all, depth.filter(|_| moved), pivot, &|| self.stands(source, depth));
        self.joint.surely_turned = surely.is_some();
        // A round part turns without changing the depth. The background is then what did not move and does not fit
        // where the part has turned to.
        counted.unmoved = unmoved.or_else(|| {
            let still = surely.and_then(|_| self.unmoved_points(source, depth, true))?;
            let fits = |p: Vec3| surely.is_some_and(|pose| target.explains(pose.transform_point3(p), 1.0));
            Some(still.into_iter().zip(source).map(|(still, (p, _))| still && !fits(*p)).collect())
        });
        let gate = self.config.joint_colour.support_gate_px as f32;
        let rows = &mut counted.rows;
        let last = self.joint.last.map(|(_, last)| last).filter(|_| counted.stopped);
        for other in rows.moving.into_iter().chain(last) {
            let (n, rms) = rows.support(&other, gate);
            // (By cost: after a small turn both poses have all matches within the gate.)
            let shown = |p: &Transform| surely == Some(other) && all.is_some_and(|all| self.excluded(p, all, &other, pivot));
            if rows.proposal.is_none_or(|p| rows.cost(&other, gate) < rows.cost(&p, gate) || shown(&p)) {
                (rows.proposal, rows.proposal_support, rows.proposal_rms_px) = (Some(other), n, rms);
            }
        }
        counted
    }

    /// The colour rows that count. A feature that did not move in the image since its keyframe fits a still
    /// object and a static desk alike: it says that the object is where it was at that keyframe.
    ///
    /// - When the matches that did move agree on a pose of their own, the object has turned, and the still
    ///   ones that contradict that pose are the background. (A round part turning about its axis changes no depth
    ///   pixel; nothing else shows its turn.)
    /// - The object has stopped when nearly every match is still, there are clearly more of them than the
    ///   background has been giving and the depth image agrees ([`Self::stands`]; an object with next to no texture
    ///   leaves the matches to the desk): an object that turned would show moved ones. Then the still ones count
    ///   that put it where it was last. Those with older keyframes say that it is back where it was then: only the
    ///   desk does.
    /// - Otherwise, where the depth image shows that something moved (`moved`: it and its intrinsics), a still one counts on a pixel that did; without that only when there are as many as the
    ///   pass usually has.
    fn counted_rows(&self, all: Option<&ColourConstraints>, moved: Option<(&DepthMap, PinholeIntrinsics)>, pivot: Vec3, stands: &dyn Fn() -> bool) -> (FrameRows, Option<Transform>) {
        let Some(c) = all else { return (FrameRows { rows: ColourConstraints::none(), stopped: false, turned: None, unmoved: None }, None) };
        let cfg = &self.config.joint_colour;
        let gate = cfg.support_gate_px as f32;
        let off = |pose: &Transform, o: &crate::ColourObservation| c.residual_px(pose, o).map_or(f32::INFINITY, |r| r.length());
        let only = |counts: &dyn Fn(&crate::ColourObservation) -> bool| ColourConstraints { obs: c.obs.iter().filter(|o| counts(o)).copied().collect(), ..c.clone() };
        let still = c.obs.iter().filter(|o| o.is_still()).count();
        let last = self.joint.last.map(|(_, last)| last);
        // The pose the moved matches agree on, and how many of them do.
        let turning = c.moving.or(c.proposal).map(|pose| (pose, moved_support(c, &pose, gate)));
        let among = c.obs.len() - still;
        let turned = turning.filter(|&(_, n)| n >= cfg.still_min && n as f32 >= cfg.strong_share * among as f32).map(|(pose, _)| pose);
        let surely = turning.filter(|(pose, n)| {
            let near = c.obs.iter().filter(|o| !o.is_still() && off(pose, o) <= gate).count();
            // (Its own direction is all a match says that moved by hardly more than the gate.)
            (if turned.is_some() { near } else { *n }) as f32 >= cfg.clear(among)
        }).map(|(pose, _)| pose);
        let object = still.saturating_sub(median(&self.joint.background));
        let onward = self.joint.turning || turned.zip(last).is_some_and(|(pose, last)| self.excluded(&last, c, &pose, pivot));
        if object >= cfg.strong_min && still as f32 >= cfg.stopped_share * c.obs.len() as f32 && !onward && stands() {
            let rows = only(&|o| !o.is_still() || last.is_none_or(|last| off(&last, o) <= gate));
            return (FrameRows { rows, stopped: true, turned, unmoved: None }, None);
        }
        let counts = |o: &crate::ColourObservation| !o.is_still() || surely.is_none_or(|pose| off(&pose, o) <= gate);
        let rows = if let Some((now, k, then)) = moved.and_then(|(now, k)| Some((now, k, &self.reference(pivot, now)?.1))) {
            only(&|o| !o.is_still() || counts(o) && o.sensor.is_some_and(|p| !unchanged(then, now, k, p, cfg.moved_mm)))
        } else if object as f32 >= (median(&self.joint.support) as f32 * cfg.still_share).max(cfg.still_min as f32) {
            only(&counts)
        } else {
            only(&|o| !o.is_still())
        };
        (FrameRows { rows, stopped: false, turned, unmoved: None }, surely)
    }

    /// Whether the depth image shows what the last decided frame did.
    fn stands(&self, source: &[(Vec3, Vec3)], depth: Option<(&DepthMap, PinholeIntrinsics)>) -> bool {
        let cfg = &self.config.joint_colour;
        let Some((now, k)) = depth else { return true };
        // (The first frame of a pass is only among the references.)
        let Some(then) = self.joint.seen.as_ref().or(self.joint.references.back().map(|(_, d)| d)).filter(|d| (d.width, d.height) == (now.width, now.height)) else { return true };
        let moved = source.iter().filter(|(p, _)| !unchanged(then, now, k, *p, cfg.moved_mm)).count();
        moved as f32 <= cfg.moved_share * source.len() as f32
    }

    /// The depth image what moved in `now` is seen against (see [`REFERENCE_DEG`]).
    fn reference(&self, pivot: Vec3, now: &DepthMap) -> Option<&(Transform, DepthMap)> {
        let far = |(pose, _): &&(Transform, DepthMap)| apart(pose, &self.current_pose, pivot, REFERENCE_DEG, REFERENCE_MM);
        self.joint.references.iter().rev().find(far).or(self.joint.references.front()).filter(|(_, then)| (then.width, then.height) == (now.width, now.height))
    }

    /// Per point whether its depth pixel shows the same as at an earlier keyframe; `None` when
    /// hardly any changed (or nothing is known), so that all points count alike (but also
    /// then when the matches show that the object has `turned`).
    /// The static-background cut joint tracking itself uses: per source point, whether its
    /// depth pixel shows the same as at an earlier keyframe although the image changed
    /// elsewhere. `None` when there is no reference image yet, or when too little moved (the
    /// cut is only meaningful while the object turns: with everything unmoved every point
    /// would be "background" and an inlier share judged on it would mean nothing). Used by
    /// the joint fits and, while locating a joint pass, by [`Tracker::locate_step`] to judge
    /// the inlier share on the part of the frame the model can explain (`align_cut`).
    pub(crate) fn unmoved_points(&self, source: &[(Vec3, Vec3)], depth: Option<(&DepthMap, PinholeIntrinsics)>, turned: bool) -> Option<Vec<bool>> {
        let cfg = &self.config.joint_colour;
        let (now, k) = depth?;
        let (_, then) = self.reference(centre(source), now)?;
        let unmoved: Vec<bool> = source.iter().map(|(p, _)| unchanged(then, now, k, *p, cfg.moved_mm)).collect();
        let moved = unmoved.iter().filter(|u| !**u).count();
        (turned || moved as f32 > cfg.moved_share * source.len() as f32).then_some(unmoved)
    }

    /// A frame becomes a keyframe at the current pose: remembers its depth image, and takes the
    /// points out of it that may not go into the model - those that did not move and that the
    /// pose does not explain. They are the background behind a turning object, which would be
    /// smeared around it and then hide it. `source` is the registration sample of `dense`, one
    /// point per voxel.
    pub(crate) fn joint_keyframe(
        &mut self,
        dense: &mut Vec<(Vec3, Vec3)>,
        source: &mut Vec<(Vec3, Vec3)>,
        target: Option<&PlaneTarget>,
        depth: Option<(&DepthMap, PinholeIntrinsics)>,
    ) {
        if !self.joint_colour {
            return;
        }
        if let Some((unmoved, target)) = self.unmoved_points(source, depth, self.joint.surely_turned).zip(target) {
            let cell = |p: Vec3| (p / self.config.registration_voxel_mm).floor().as_ivec3();
            let mut background = HashSet::new();
            let mut still = unmoved.into_iter();
            source.retain(|(p, _)| {
                let object = !still.next().unwrap_or(false) || target.explains(self.current_pose.transform_point3(*p), 1.0);
                if !object {
                    background.insert(cell(*p));
                }
                object
            });
            dense.retain(|(p, _)| !background.contains(&cell(*p)));
        }
        let pivot = centre(source);
        let new = self.joint.references.back().is_none_or(|(pose, _)| apart(pose, &self.current_pose, pivot, REFERENCE_DEG, REFERENCE_MM));
        if let Some((d, _)) = depth.filter(|_| new) {
            if self.joint.references.len() == REFERENCES {
                self.joint.references.pop_front();
            }
            self.joint.references.push_back((self.current_pose, d.clone()));
        }
    }

    /// Fits every start (side by side) and keeps the results that pass the surface gates.
    #[allow(clippy::too_many_arguments)]
    fn fit_starts(
        &self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        depth: Option<(&DepthMap, PinholeIntrinsics)>,
        rows: &ColourConstraints,
        unmoved: Option<&[bool]>,
        cfg: &JointColourConfig,
        starts: &[(Transform, &'static str, Schedule)],
        out: &mut Vec<Candidate>,
    ) {
        let iterations = self.config.iterations_per_gate;
        let coarse = starts.iter().any(|(.., s)| s.wide > 0).then(|| {
            let unmoved: Option<Vec<bool>> = unmoved.map(|u| u.iter().step_by(COARSE_STEP).copied().collect());
            (source.iter().step_by(COARSE_STEP).copied().collect::<Vec<_>>(), unmoved)
        });
        let coarse = coarse.filter(|(points, _)| points.len() >= COARSE_MIN);
        let fit = |(pose, _, s): &(Transform, &'static str, Schedule)| {
            let (mut pose, mut done) = (*pose, 0);
            if let Some((points, unmoved)) = coarse.as_ref().filter(|_| s.wide > 0) {
                done = s.wide;
                let terms = cfg.fit_terms(rows, &s.gates_px[..done], unmoved.as_deref(), COARSE_STEP);
                pose = align_joint(points, target, pose, &s.gates_mm[..done], iterations, Some(&terms)).geometry.pose;
            }
            let terms = cfg.fit_terms(rows, &s.gates_px[done..], unmoved, 1);
            align_joint(source, target, pose, &s.gates_mm[done..], iterations, Some(&terms))
        };
        let fits: Vec<JointResult> = match starts {
            [] => Vec::new(),
            [only] => vec![fit(only)],
            [first, rest @ ..] => std::thread::scope(|scope| {
                let others: Vec<_> = rest.iter().map(|s| scope.spawn(|| fit(s))).collect();
                let mut all = vec![fit(first)];
                all.extend(others.into_iter().map(|h| h.join().expect("a fit does not panic")));
                all
            }),
        };
        // The model still holds the background of the first frames, which would turn with the object
        // and hide it.
        let then = unmoved.and_then(|_| self.reference(centre(source), depth?.0));
        // (A pass was lost for good at a conflict of 0.1204 although 110 matches held the pose.)
        let gate = cfg.support_gate_px as f32;
        let held = |pose: &Transform| rows.support(pose, gate).0 as f32 >= cfg.many(offered(rows, pose, gate));
        for (fit, (_, label, _)) in fits.into_iter().zip(starts) {
            let g = &fit.geometry;
            let conflict = depth.map_or(0.0, |(d, k)| {
                self.visibility_conflict_of(&g.pose, d, k, |w| !then.is_some_and(|(pose, then)| background(pose, then, d, k, w, cfg.moved_mm)))
            });
            if fit.comparable > 0
                && g.inliers >= self.registration_limit
                && self.accepted(g.inlier_ratio, g.rmse_mm)
                && conflict <= self.config.max_visibility_conflict * if held(&g.pose) { CLEAR_CONFLICT } else { 1.0 }
                && self.imu_consistent(&g.pose)
                && !self.quick_jump(&g.pose)
            {
                out.push(Candidate { fit, conflict, label });
            }
        }
    }

    /// Whether the measurements hold the pose in every direction: moving the frame by
    /// `same_mm` in the direction they see least must cost more than the margin a rival is
    /// judged by. The matches count only for a pose they back ([`Self::backed`]).
    fn pinned(&self, fit: &JointResult, rows: &ColourConstraints, backed: bool, agreed: bool, cfg: &JointColourConfig) -> bool {
        let weakest = if backed {
            jacobi6(&held_by(fit, cfg.surface_floor, 1.0 / cfg.fit_weight)).0[0]
        } else {
            if fit.misfit_mm2 > self.most_misfit(cfg) {
                return false;
            }
            let floor = if agreed { cfg.agreed_surface } else { cfg.trusted_surface };
            // A surface that fits worse than its noise is at the wrong place, or says that much less.
            jacobi6(&held_by(fit, floor, 0.0)).0[0] * (cfg.sigma_geo_mm * cfg.sigma_geo_mm / fit.misfit_mm2.max(1e-9)).min(1.0)
        };
        let margin = cfg.margin_matches * cfg.terms(rows, &[]).lambda * cfg.support_gate_px * cfg.support_gate_px;
        weakest * (cfg.same_mm * cfg.same_mm) as f64 >= margin
    }

    /// Whether the surface alone holds the pose in all six directions: moving the frame by
    /// `same_mm` in the direction its surface sees least must cost more than the margin a rival
    /// is judged by, with no colour rows counting. (A round part's spin is the direction a
    /// surface sees least; a box seen from one side has open directions too.)
    fn surface_holds_all_six(&self, fit: &JointResult, rows: &ColourConstraints, cfg: &JointColourConfig) -> bool {
        if fit.misfit_mm2 > self.most_misfit(cfg) {
            return false;
        }
        // A surface that fits worse than its noise is at the wrong place, or says that much less.
        let weakest = jacobi6(&held_by(fit, cfg.trusted_surface, 0.0)).0[0]
            * (cfg.sigma_geo_mm * cfg.sigma_geo_mm / fit.misfit_mm2.max(1e-9)).min(1.0);
        let margin = cfg.margin_matches * cfg.terms(rows, &[]).lambda * cfg.support_gate_px * cfg.support_gate_px;
        weakest * (cfg.same_mm * cfg.same_mm) as f64 >= margin
    }

    /// Whether enough of the frame's matches support the pose for them to hold it. On a round object
    /// just the spin is open, and of a few dozen wrong matches a handful always agree on some spin: how
    /// many it takes depends on how many there are and on where the pose lies
    /// ([`JointColourConfig::near_share`]).
    ///
    /// After a loss all matches of the frame count as offered, not only the rows left of them; those the
    /// still background usually gives are taken off.
    fn backed(&self, pose: &Transform, rows: &ColourConstraints, all: Option<&ColourConstraints>, place: Place, cfg: &JointColourConfig) -> bool {
        let gate = cfg.support_gate_px as f32;
        let mut offered = offered(rows, pose, gate);
        if let Some(all) = all.filter(|_| self.joint.lost) {
            let against = all.obs.iter().filter(|o| o.is_still() && all.residual_px(pose, o).is_none_or(|r| r.length() > gate)).count();
            // (Lost before the first decided frame the pass does not know its background yet.)
            let unknown = self.joint.background.is_empty() && rows.support(pose, gate).0 >= cfg.strong_min;
            let background = if unknown { against } else { against.min(median(&self.joint.background)) };
            offered = offered.max(self::offered(all, pose, gate) - background);
        }
        let needed = match place {
            far if far > NEAR && self.joint.lost => {
                cfg.clear(offered)
            }
            // (Only tentative there.)
            ELSEWHERE => cfg.above_chance(offered, 2.0).clamp(cfg.strong_min as f32, cfg.weak_proposal_inliers as f32),
            AROUND => cfg.many(offered),
            near => {
                let chance = cfg.beyond_chance(offered);
                let least = if self.joint.tentative.is_some_and(|t| t.weak) && !self.joint.lost {
                    // (`chance_share` is what the best of all wrong spins explains; one that was foretold
                    // explains 5 % at most.)
                    cfg.chance_share * offered as f32
                } else if self.joint.lost && self.joint.tentative.is_none_or(|t| t.weak || Some(t.ms) == self.frame_time_ms) {
                    chance
                } else { cfg.near_share * offered as f32 };
                (least + near * (chance - least)).max(cfg.still_min as f32)
            }
        };
        rows.support(pose, gate).0 as f32 >= needed
    }

    /// Whether a pose that says the object stands still (it `rests` on still matches, or is the last one again)
    /// is wrong because it has turned, as the matches that moved say (`turned`: the pose they agree on) or said in
    /// a frame since the last decided one.
    fn refuted(&self, pose: &Transform, rests: bool, all: Option<&ColourConstraints>, turned: Option<&Transform>, pivot: Vec3) -> bool {
        let cfg = &self.config.joint_colour;
        let same = self.joint.last.is_some_and(|(_, last)| !apart(&last, pose, pivot, cfg.same_deg, cfg.same_mm));
        (rests || same) && all.zip(turned).is_some_and(|(all, turned)| self.excluded(pose, all, turned, pivot)) || rests && same && self.joint.turning
    }

    /// Whether the matches that moved and agree on the pose `turned` do not fit `pose` as well. (In a slow turn
    /// they moved a pixel or two, and a pose next to theirs is as right.)
    fn excluded(&self, pose: &Transform, all: &ColourConstraints, turned: &Transform, pivot: Vec3) -> bool {
        let cfg = &self.config.joint_colour;
        apart(turned, pose, pivot, 2.0 * cfg.same_deg, 2.0 * cfg.same_mm) && 2 * moved_support(all, pose, cfg.support_gate_px as f32) < moved_support(all, turned, cfg.support_gate_px as f32)
    }

    /// Whether so many matches agree on the pose that no few dozen wrong ones do the same: nearly all of them, or
    /// many beyond chance. Enough for an uneven step of the turn to be decided by one frame.
    fn majority(&self, pose: &Transform, rows: &ColourConstraints, cfg: &JointColourConfig) -> bool {
        let gate = cfg.support_gate_px as f32;
        let n = offered(rows, pose, gate);
        let most = (MAJORITY * n as f32).max(cfg.weak_proposal_inliers as f32);
        rows.support(pose, gate).0 as f32 >= most.min(cfg.many(n).max(MANY))
    }

    /// See [`Tentative::weak`].
    fn weak(&self, pose: &Transform, rows: &ColourConstraints, backed: bool, cfg: &JointColourConfig) -> bool {
        let gate = cfg.support_gate_px as f32;
        backed && (rows.support(pose, gate).0 as f32) < cfg.beyond_chance(offered(rows, pose, gate))
    }

    /// A print can repeat itself too far apart to show within one keyframe. Since build point 2
    /// of the colour-s2 frame-time brief the mark is set only on direct evidence in ONE frame
    /// ([`Tracker::two_place_evidence`]): this no longer sets it from poses of different frames
    /// agreeing. It only asks for that test, and only when the pace before is known and not zero
    /// (at rest there is no second place to look for).
    fn learn_repeat(&mut self, rows: &mut ColourConstraints, pivot: Vec3) {
        let cfg = &self.config.joint_colour;
        let support = rows.proposal.map_or(0, |p| rows.support(&p, cfg.support_gate_px as f32).0);
        let agree = support >= cfg.strong_min && support as f32 >= cfg.beyond_chance(rows.obs.len());
        let before = self.joint.far.take();
        if let Some((pose, now)) = rows.proposal.zip(self.frame_time_ms).filter(|_| agree) {
            let on = before.zip(self.joint.step).and_then(|(far, step)| self.moved_on(far, step, STALE_POSE_MS, pivot)).is_some_and(|e| place(&pose, &e, pivot, cfg) <= NEAR);
            let recent = self.joint.last.is_some_and(|(then, _)| now.saturating_sub(then) <= STALE_POSE_MS);
            // (What continues a tentative pose was within reach when that was found.)
            let goes_on = self.tentative_paths(pivot).iter().any(|e| place(&pose, e, pivot, cfg) <= NEAR);
            if on || recent && !goes_on && !self.in_reach(&pose, pivot) {
                self.joint.far = Some((now, pose));
                // Ask for the two-place test when the motion before is known and not zero.
                // Since review findings 1-2 the mark itself is set ONLY by one-frame evidence
                // ([`Tracker::two_place_evidence`], asked here, and the keyframes' self-test):
                // "not where the motion led" is also what a push by hand or a stall looks
                // like, and a mark set from it lasts for the session (measured: a quick
                // movement, a 7-frame cover and a 3 s stall each lost the pass to the end
                // under a falsely set mark). On the second frame of a pass no motion is
                // measured yet, and a mark set from one frame's turn would refuse the very
                // pose a pass that starts while the object turns needs (step D point 5's test
                // measured this), so the ask needs a known, non-zero pace before, as before.
                let (deg, mm) = self.pace(pivot);
                let moving_before = self.joint.step.is_some() && (deg > 0.0 || mm > 0.0);
                if moving_before {
                    self.joint.repeat_probe = Some(pose);
                }
            }
        }
        self.learn_repeat_while_lost(rows, pivot);
    }

    /// While the pass is lost, the matches of one frame put the object somewhere and those of another where it cannot
    /// have come to since: they mean different repeats. (One of the two can be chance on an ordinary print, but
    /// hardly with so many matches.) Since build point 2 this only asks for the one-frame
    /// two-place test ([`Tracker::two_place_evidence`]); it no longer sets the mark itself.
    fn learn_repeat_while_lost(&mut self, rows: &ColourConstraints, pivot: Vec3) {
        let cfg = &self.config.joint_colour;
        let Some((pose, now)) = rows.proposal.zip(self.frame_time_ms).filter(|_| self.joint.lost) else {
            self.joint.put = self.joint.put.filter(|_| self.joint.lost);
            return;
        };
        // (The still desk has a pose of its own.)
        let moved = rows.obs.iter().filter(|o| !o.is_still()).count();
        let support = moved_support(rows, &pose, cfg.support_gate_px as f32);
        if support < cfg.weak_proposal_inliers || (support as f32) < PUT_SHARE * moved as f32 {
            return;
        }
        if let Some((then, before)) = self.joint.put.replace((now, pose)).filter(|(then, _)| *then < now) {
            let (deg, mm) = self.pace(pivot);
            let (deg, mm) = reach(now - then, deg, mm);
            if apart(&before, &pose, pivot, deg, mm) {
                // Ask for the one-frame two-place test when the motion before is known and not
                // zero. The mark itself is not set from two frames' puts (review findings 1-2:
                // cross-frame evidence is also what a push by hand or a stall looks like, and
                // the mark it sets never goes away); only [`Tracker::two_place_evidence`], run
                // on ONE frame's matches by [`Tracker::update_repeat_mark`], sets it.
                let (pace_deg, pace_mm) = self.pace(pivot);
                if self.joint.step.is_some() && (pace_deg > 0.0 || pace_mm > 0.0) {
                    self.joint.repeat_probe = Some(pose);
                }
            }
        }
    }

    /// Direct evidence that the print repeats, in ONE frame: the moved matches support two poses
    /// at least `LEAST_REPEAT_MM` apart — well over half of them at the pose that was found
    /// (`REPEAT_FOUND_SHARE`, true repeats measured 0.63-0.82, a false one 0.49), and at least
    /// `REPEAT_OTHER_MIN` and `REPEAT_OTHER_SHARE` of them at the other place. The other places
    /// tried are the poses this frame and the history already offer (where the motion led, the
    /// last decided pose, the tentative paths, the colour proposal): no new matching search.
    /// Returns the distance of the two places, mm. Build point 2 of the colour-s2 frame-time
    /// brief.
    fn two_place_evidence(&self, rows: &ColourConstraints, found: &Transform, pivot: Vec3) -> Option<f32> {
        let cfg = &self.config.joint_colour;
        let gate = cfg.support_gate_px as f32;
        let moved: Vec<&crate::ColourObservation> = rows.obs.iter().filter(|o| !o.is_still() && o.sensor.is_some()).collect();
        if moved.len() < REPEAT_OTHER_MIN {
            return None;
        }
        let support_at = |pose: &Transform| moved.iter().filter(|o| rows.residual_px(pose, o).is_some_and(|r| r.length() <= gate)).count();
        let at_found = support_at(found);
        if at_found < REPEAT_OTHER_MIN || (at_found as f32) < REPEAT_FOUND_SHARE * moved.len() as f32 {
            return None;
        }
        // The other places: where the motion led, the last decided pose, the tentative paths, the
        // colour tracker's own proposals.
        let mut others: Vec<Transform> = Vec::new();
        if let Some(e) = self.expected_pose(pivot) {
            others.push(e.pose);
        }
        if let Some((_, last)) = self.joint.last {
            others.push(last);
        }
        others.extend(self.tentative_paths(pivot).iter().map(|e| e.pose));
        if let Some(p) = rows.proposal {
            others.push(p);
        }
        if let Some(p) = rows.moving {
            others.push(p);
        }
        if let Some(p) = self.joint.repeat_probe {
            others.push(p);
        }
        let mut best: Option<f32> = None;
        for other in others {
            let (deg, mm) = pivot_diff(&other, found, pivot);
            if deg <= cfg.same_deg && mm <= cfg.same_mm || mm < LEAST_REPEAT_MM {
                continue;
            }
            let n = support_at(&other);
            if n >= REPEAT_OTHER_MIN && (n as f32) >= REPEAT_OTHER_SHARE * moved.len() as f32 {
                best = Some(best.map_or(mm, |b: f32| b.min(mm)));
            }
        }
        best
    }

    /// Runs the two-place test the history asked for ([`Tracker::learn_repeat`]) and hands the mark
    /// to this frame's judging (`astray`, `told_apart`). Called from [`Tracker::joint_frame`]
    /// and [`Tracker::joint_vouches`] right after [`Tracker::learn_repeat`]. The pose the
    /// frame's matches found is the colour proposal.
    ///
    /// The mark-drop of build point 2 (two frames running with a clear majority at one pose and
    /// the test finding one place only drop the mark) is switched off again: measured as a
    /// variant comparison on the true repeating prints of measure 5 — with the cross-frame
    /// setting restored and the drop kept, the scenes still fused wrong (H_4 10, H_7 9 frames);
    /// with the drop off they fuse 0 wrong, identical to before point 2. Once set, the mark
    /// stays for the session; losing frames is the smaller harm.
    fn update_repeat_mark(&mut self, rows: &mut ColourConstraints, pivot: Vec3) {
        // Durable evidence — the colour tracker's one-frame mark and this frame's own two-place
        // test — merges into the permanent session mark, so a later depth-only frame cannot
        // lose the protection. PROVISIONAL evidence (keyframe self-tests) merges into the
        // clearable provisional mark instead (review point 4, run 3: a false self-test mark
        // must not refuse a continued pass forever).
        self.restore_joint_repeat_mark(rows.repeat_durable);
        if !self.joint.repeat_provisional_cleared {
            // A row that carries only the combined mark (older callers, tests) has no split
            // fields: its mark is one frame's export, and only the one-frame tests are durable
            // by construction, so it is treated as provisional evidence.
            let incoming = if rows.repeat_durable.is_none() && rows.repeat_provisional.is_none() { rows.repeat_mm } else { rows.repeat_provisional };
            if let Some(mm) = incoming {
                self.joint.repeat_provisional = Some(self.joint.repeat_provisional.map_or(mm, |old: f32| old.min(mm)));
            }
        }
        if let Some(probe) = self.joint.repeat_probe.take() {
            if let Some(mm) = self.two_place_evidence(rows, &probe, pivot) {
                self.restore_joint_repeat_mark(Some(mm));
            }
        }
        // The effective mark this frame's judging sees. Once the provisional mark was
        // disproved, the colour tracker's combined export is no longer consulted: only durable
        // evidence counts.
        rows.repeat_mm = if self.joint.repeat_provisional_cleared {
            rows.repeat_durable.into_iter().chain(self.joint.repeat_mm).reduce(f32::min)
        } else {
            rows.repeat_mm
                .into_iter()
                .chain(rows.repeat_durable)
                .chain(self.joint.repeat_mm)
                .chain(self.joint.repeat_provisional)
                .reduce(f32::min)
        };
    }

    /// How fast the object last moved, degrees and mm a millisecond.
    fn pace(&self, pivot: Vec3) -> (f32, f32) {
        self.joint.step.zip(self.joint.last).map_or((0.0, 0.0), |((step, ms), (_, last))| {
            let (deg, mm) = pivot_diff(&compose(&step, &last), &last, pivot);
            (deg / ms as f32, mm / ms as f32)
        })
    }

    /// Whether the matches can mean only this pose. On a print that repeats itself they fit one pose per
    /// repeat equally well: the right one is the one the measured motion leads to, and only as long as
    /// that is known to a quarter of the repeat - never after a loss.
    fn told_apart(&self, pose: &Transform, rows: &ColourConstraints, expected: Option<&Expected>) -> bool {
        let Some(repeat) = rows.repeat_mm else { return true };
        let Some(from) = expected.map(|e| e.pose).or(self.joint.last.map(|(_, last)| last)).filter(|_| !self.joint.lost) else { return false };
        let gate = self.config.joint_colour.support_gate_px as f32;
        let near = rows.obs.iter().filter(|o| rows.residual_px(pose, o).is_some_and(|r| r.length() <= gate));
        let (sum, n) = near.filter_map(|o| o.sensor).fold((0.0, 0), |(sum, n), p| (sum + pose.transform_point3(p).distance(from.transform_point3(p)), n + 1));
        n > 0 && sum / n as f32 <= repeat / 4.0
    }

    /// After a loss on a print that repeats itself the surface has to decide alone, and that of a box looks the same
    /// from four sides: only a pose around where the motion led will do.
    fn astray(&self, pose: &Transform, rows: &ColourConstraints, expected: Option<&Expected>, pivot: Vec3) -> bool {
        self.joint.lost && rows.repeat_mm.is_some() && self.place_led(pose, expected, pivot) > AROUND
    }

    /// What a pose the measurements hold is worth: decided where the motion of the decided frames
    /// leads, or where it continues a tentative one (`resumed`; the second value); tentative elsewhere
    /// and for the first frame after a loss. Further than [`CLOSE_DEG`] / [`CLOSE_MM`] from where the motion
    /// leads one frame decides only when its evidence stands `alone` ([`Self::majority`], or a surface that fits
    /// nowhere else).
    ///
    /// After a loss a pose FAR from where the motion led (more than a quarter turn, or beyond
    /// [`reach`] over the lost time) needs evidence a repeat cannot give: two frames that agree
    /// with each other are none, so `resumed` does not decide it; it is decided only when the
    /// surface holds all six directions and fits nowhere else (`surface_alone`). Otherwise the
    /// frame stays lost.
    ///
    /// Review finding 1 / brief point 1b: while a turntable pass is lost, a pose may be Decided
    /// only when it is a turn about the platter axis measured before the loss
    /// ([`Tracker::axis_allows`]); anything else is Dropped, never guessed.
    #[allow(clippy::too_many_arguments)]
    fn judge(&self, pose: &Transform, expected: Option<&Expected>, resumed: &[Expected], stopped: bool, alone: bool, surface_alone: bool, misfit_mm2: f64, pivot: Vec3, cfg: &JointColourConfig) -> (JointVerdict, bool) {
        let (verdict, continues) = self.judge_inner(pose, expected, resumed, stopped, alone, surface_alone, misfit_mm2, pivot, cfg);
        if verdict == JointVerdict::Decided && self.joint.lost && !self.axis_allows(pose, pivot) {
            return (JointVerdict::Dropped, false);
        }
        (verdict, continues)
    }

    #[allow(clippy::too_many_arguments)]
    fn judge_inner(&self, pose: &Transform, expected: Option<&Expected>, resumed: &[Expected], stopped: bool, alone: bool, surface_alone: bool, misfit_mm2: f64, pivot: Vec3, cfg: &JointColourConfig) -> (JointVerdict, bool) {
        // (A few matches can fit a pose some degrees off as well as the right one. The surface shows it, but noisy
        // depth looks the same: the next frame tells.)
        let fits = misfit_mm2 <= self.most_misfit(cfg).max(cfg.misfit_factor * cfg.sigma_geo_mm * cfg.sigma_geo_mm);
        let led = self.place_led(pose, expected, pivot);
        let close = expected.is_none_or(|e| !apart(&e.pose, pose, pivot, CLOSE_DEG, CLOSE_MM));
        // After a loss: is this pose far from where the motion led, over the whole lost time?
        let far_after_loss = self.joint.lost && self.far_from_led(pose, pivot);
        if fits && !self.joint.lost && (led <= NEAR && close || led <= AROUND && alone) {
            return (JointVerdict::Decided, false);
        }
        let here = |other: &Transform| !apart(other, pose, pivot, cfg.same_deg, cfg.same_mm);
        // Nearly every match says that the object has stopped.
        if stopped && !self.joint.lost && self.joint.last.is_some_and(|(_, last)| here(&last)) {
            return (JointVerdict::Decided, false);
        }
        // A far pose after a loss: only the surface alone, holding all six directions and fitting
        // nowhere else, decides it. Two frames that agree with each other (`resumed`) are no such
        // evidence, and the led motion is a check here, never a start taken as the answer.
        if far_after_loss {
            return if fits && surface_alone { (JointVerdict::Decided, false) } else { (JointVerdict::Dropped, false) };
        }
        let far = if self.joint.lost { NEAR } else { AROUND };
        if resumed.iter().any(|e| place(pose, e, pivot, cfg) <= far) {
            return (JointVerdict::Decided, true);
        }
        // Build point 5 of the colour-s2 frame-time brief: a pass may start while the object
        // turns. On the second frame (a last decided pose, no motion measured yet, not lost) a
        // pose beyond reach that a clear majority of the moved matches (`alone`) and the surface
        // (`fits`) support is Tentative, not Dropped; the third frame confirms it through the
        // resumed path above (the tentative pose moved on by the motion that led to it).
        let starting = self.joint.step.is_none() && self.joint.last.is_some() && !self.joint.lost;
        let verdict = if self.joint.followed < cfg.follow_frames && (self.in_reach(pose, pivot) || starting && alone && fits) {
            JointVerdict::Tentative
        } else {
            JointVerdict::Dropped
        };
        (verdict, false)
    }

    /// Whether a pose after a loss lies far from where the motion led: more than a quarter turn
    /// from the led pose (the measured motion carried on over the whole lost time), or beyond
    /// [`reach`] over the lost time from the last decided pose. Without a measured motion
    /// nothing leads anywhere and no pose is far from it, so the rule does not fire (these
    /// checks need a known pace, as the repeat search does); without a last decided pose
    /// nothing is known and every pose is far.
    fn far_from_led(&self, pose: &Transform, pivot: Vec3) -> bool {
        let Some(((then, last), now)) = self.joint.last.zip(self.frame_time_ms) else { return true };
        let Some(step) = self.joint.step else { return false };
        let lost_ms = now.saturating_sub(then);
        let (deg, mm) = self.pace(pivot);
        let (reach_deg, reach_mm) = reach(lost_ms, deg, mm);
        // Beyond what the object can have come over the lost time, from the last decided pose.
        if apart(&last, pose, pivot, reach_deg, reach_mm) {
            return true;
        }
        // More than a quarter turn from where the measured motion led.
        if let Some(led) = self.moved_on_to(now, (then, last), step, u64::MAX, pivot) {
            let (d, _) = pivot_diff(&led.pose, pose, pivot);
            if d > QUARTER_TURN_DEG {
                return true;
            }
        }
        false
    }

    /// Where the pose lies as seen from the decided frames.
    fn place_led(&self, pose: &Transform, expected: Option<&Expected>, pivot: Vec3) -> Place {
        match expected {
            Some(e) => place(pose, e, pivot, &self.config.joint_colour),
            None if self.joint.step.is_none() && !self.joint.lost && self.in_reach(pose, pivot) => NEAR,
            None => ELSEWHERE,
        }
    }

    /// Where the pose lies as seen from the decided frames and from the tentative one.
    fn placed(&self, pose: &Transform, expected: Option<&Expected>, resumed: &[Expected], pivot: Vec3) -> Place {
        let at = |e| place(pose, e, pivot, &self.config.joint_colour);
        resumed.iter().map(at).fold(self.place_led(pose, expected, pivot), f32::min)
    }

    /// Whether the object can have come here since the last decided frame. Further away a pose may
    /// still be right, but following it would show a jump on the word of one frame.
    fn in_reach(&self, pose: &Transform, pivot: Vec3) -> bool {
        let Some(((then, last), now)) = self.joint.last.zip(self.frame_time_ms) else { return false };
        let Some(ms) = now.checked_sub(then).filter(|&ms| ms <= STALE_POSE_MS) else { return false };
        let (deg, mm) = self.pace(pivot);
        let (deg, mm) = reach(ms, deg, mm);
        !apart(&last, pose, pivot, deg, mm)
    }

    /// The platter axis measured from the decided frames before the loss, with limits derived
    /// from their scatter. Only on turntable passes ([`Tracker::set_turntable_turn_limit`];
    /// handheld passes never get one) and only when enough turn was measured: with too little
    /// turn before the loss there is no trustworthy axis and the rule does not fire (the
    /// ordinary loss rules decide, as before). Each usable step's motion is a turn about the
    /// axis; its screw axis (direction, point) is one noisy measurement of the line, and the
    /// scatter of the measurements sets the limits ([`AXIS_SCATTER_K`], with floors).
    fn measure_axis(&self) -> Option<TurnAxis> {
        self.turn_history.as_ref()?;
        let decided: Vec<(u64, Transform)> = self.joint.decided.iter().copied().collect();
        let mut steps: Vec<(Vec3, Vec3, Transform)> = Vec::new();
        for w in decided.windows(2) {
            let ((t0, p0), (t1, p1)) = (w[0], w[1]);
            if t1 <= t0 {
                continue;
            }
            let d = compose(&p1, &p0.inverse());
            let (deg, _) = pivot_diff(&d, &Transform::default(), Vec3::ZERO);
            if deg < AXIS_MIN_STEP_DEG {
                continue;
            }
            // The screw axis of the step: direction d and a point q on it
            // (q = 1/2 (t - (d.t) d + cot(theta/2) (d x t))). Canonical sign first: w >= 0,
            // so the angle is in [0, pi].
            let mut rot = d.rotation.normalize();
            if rot.w < 0.0 {
                rot = -rot;
            }
            let (axis, angle) = rot.to_axis_angle();
            if angle < 1e-6 {
                continue;
            }
            let dir = axis.normalize();
            let t = d.translation;
            let dt = dir.dot(t);
            let half = 0.5 * angle;
            let cot = if half.sin().abs() > 1e-6 { half.cos() / half.sin() } else { 0.0 };
            let q = 0.5 * ((t - dir * dt) + dir.cross(t) * cot);
            steps.push((dir, q, d));
        }
        if steps.len() < AXIS_MIN_STEPS {
            return None;
        }
        // The mean direction (sign-aligned) and the mean point perpendicular to it.
        let first = steps[0].0;
        let mut sum = Vec3::ZERO;
        for (dir, _, _) in &steps {
            sum += if dir.dot(first) >= 0.0 { *dir } else { -*dir };
        }
        let dir = sum.normalize();
        let mut point = Vec3::ZERO;
        for (_, q, _) in &steps {
            point += *q - dir * q.dot(dir);
        }
        point /= steps.len() as f32;
        // The scatter of the measurements about the fitted line, in the two quantities the
        // check uses: the tilt of a step's axis and the residual of its translation against a
        // turn about the line.
        let mut tilt = 0.0f32;
        let mut mm = 0.0f32;
        for (d, _, step) in &steps {
            let cos = d.dot(dir).abs().min(1.0);
            tilt = tilt.max(cos.acos().to_degrees());
            let expected = point - step.rotation.normalize() * point;
            mm = mm.max((step.translation - expected).length());
        }
        Some(TurnAxis {
            dir,
            point,
            tilt_deg: AXIS_TILT_FLOOR_DEG.max(AXIS_SCATTER_K * tilt),
            mm: AXIS_MM_FLOOR.max(AXIS_SCATTER_K * mm),
        })
    }

    /// Review finding 1 / brief point 1b: while a turntable pass is lost, a pose may be Decided
    /// only when it is a turn about the platter axis measured before the loss. The motion from
    /// the last decided pose to `pose` must turn about that line: its rotation axis within
    /// `tilt_deg` of the measured direction, and its translation within `mm` of what a turn
    /// about the line gives (the whole residual, so a slide along the axis - one repeat off on
    /// a thread that runs along it - is refused too). A pose that did not move (within the
    /// usual same-pose limits) is a turn by zero and passes. Without a measured axis (handheld
    /// passes, too little turn before the loss, a Continue that cleared the history) the rule
    /// does not fire. A moved scanner is not a turn about the platter axis, so its poses are
    /// refused and the frames dropped, never guessed; the way back is Stop and Continue Pass,
    /// which clears the history and with it the axis.
    fn axis_allows(&self, pose: &Transform, pivot: Vec3) -> bool {
        let Some(axis) = &self.joint.axis else { return true };
        let Some((_, last)) = self.joint.last else { return true };
        let cfg = &self.config.joint_colour;
        let d = compose(pose, &last.inverse());
        let (deg, mm) = pivot_diff(&d, &Transform::default(), pivot);
        if deg <= cfg.same_deg && mm <= cfg.same_mm {
            return true;
        }
        let angle = d.rotation.angle_between(Quat::IDENTITY);
        if angle < 1e-5 {
            // A pure translation beyond the same-pose limits is not a turn about the axis.
            return false;
        }
        // Canonical sign (w >= 0), so the axis belongs to the angle in [0, pi].
        let mut rot = d.rotation.normalize();
        if rot.w < 0.0 {
            rot = -rot;
        }
        let (dir, _) = rot.to_axis_angle();
        let cos = dir.normalize().dot(axis.dir).abs().min(1.0);
        if cos.acos().to_degrees() > axis.tilt_deg {
            return false;
        }
        let expected = axis.point - rot * axis.point;
        (d.translation - expected).length() <= axis.mm
    }

    /// The misfit of a frame that fits as well as usual: before that is known no worse than the noise the
    /// surface rows are weighted with.
    fn most_misfit(&self, cfg: &JointColourConfig) -> f64 {
        self.usual_misfit().map_or(cfg.sigma_geo_mm * cfg.sigma_geo_mm, |usual| cfg.misfit_factor * usual)
    }

    /// The usual surface misfit of the decided frames, mm^2, once a few are known.
    fn usual_misfit(&self) -> Option<f64> {
        (self.joint.misfit.len() >= 5).then(|| median(&self.joint.misfit) as f64 * 1e-3)
    }

    /// Where the motion measured on the last decided frames puts this one: a start, and what an
    /// undecided pose is checked against. Good for as long as frames may be followed.
    fn expected_pose(&self, pivot: Vec3) -> Option<Expected> {
        let step = self.joint.step?;
        let cfg = &self.config.joint_colour;
        self.moved_on(self.joint.last?, step, STALE_POSE_MS.max((cfg.follow_frames as u64 + 1) * step.1), pivot)
    }

    /// Where the measured motion puts the frame of `at_ms`, when frames before it could not be placed (or
    /// are missing): what the colour matching may look for near. A place to search, never a pose.
    pub fn foreseen_after_gap(&self, at_ms: u64) -> Option<Transform> {
        let step = self.joint.step?;
        let from = self.joint.tentative.map(|t| (t.ms, t.pose)).or(self.joint.last)?;
        if 2 * at_ms.saturating_sub(self.joint.last?.0) <= 3 * step.1 {
            return None;
        }
        self.moved_on_to(at_ms, from, step, STALE_POSE_MS, Vec3::ZERO).map(|e| e.pose)
    }

    /// Where the motion before a loss puts the frame of `at_ms`, however long ago that is: to tell whether the
    /// colour matches fit there as well.
    pub fn led_after_loss(&self, at_ms: u64) -> Option<Transform> {
        let (last, step) = self.joint.last.zip(self.joint.step).filter(|_| self.joint.lost)?;
        self.moved_on_to(at_ms, last, step, u64::MAX, Vec3::ZERO).map(|e| e.pose)
    }

    /// Where the newest tentative pose leads: by the motion that led to it from the last decided pose or
    /// from the tentative one before it and, when that is too long ago, by the last measured motion.
    fn tentative_paths(&self, pivot: Vec3) -> Vec<Expected> {
        let Some(t) = self.joint.tentative else { return Vec::new() };
        let known = |step: &(Transform, u64)| STALE_POSE_MS.max(3 * step.1);
        let since_last = self.joint.last.and_then(|(ms, last)| Some((compose(&t.pose, &last.inverse()), t.ms.checked_sub(ms).filter(|&ms| ms > 0)?)));
        let fresh = since_last.filter(|(_, ms)| *ms <= self.joint.step.as_ref().map_or(STALE_POSE_MS, known));
        let old = self.joint.step.filter(|_| fresh.is_none());
        let paths: Vec<Expected> = [fresh, t.step, old].into_iter().flatten().filter_map(|step| self.moved_on((t.ms, t.pose), step, STALE_POSE_MS, pivot)).collect();
        if !paths.is_empty() {
            return paths;
        }
        // No motion was measured before the loss, or too long ago: the next frame's pose has to lie where the
        // object can have come to since.
        let since = self.frame_time_ms.and_then(|now| now.checked_sub(t.ms)).filter(|ms| (1..=STALE_POSE_MS).contains(ms));
        since.map(|ms| Expected { pose: t.pose, near: reach(ms, 0.0, 0.0), wide: true }).into_iter().collect()
    }

    /// `from` moved on to this frame by `step`, a motion and the time it took.
    fn moved_on(&self, (then, from): (u64, Transform), (step, step_ms): (Transform, u64), longest_ms: u64, pivot: Vec3) -> Option<Expected> {
        self.moved_on_to(self.frame_time_ms?, (then, from), (step, step_ms), longest_ms, pivot)
    }

    fn moved_on_to(&self, now: u64, (then, from): (u64, Transform), (step, step_ms): (Transform, u64), longest_ms: u64, pivot: Vec3) -> Option<Expected> {
        // (A pose of this very frame leads nowhere: the re-location may find the joint fit's again.)
        let since = now.checked_sub(then).filter(|&ms| ms > 0)?;
        if since > longest_ms || step_ms == 0 {
            return None;
        }
        let steps = since as f32 / step_ms as f32;
        let mut pose = from;
        for _ in 0..steps as usize {
            pose = compose(&step, &pose);
        }
        // The rest of a step, about the frame's centre.
        let rest = steps.fract();
        let centre = pose.transform_point3(pivot);
        let rotation = (Quat::IDENTITY.slerp(step.rotation, rest) * pose.rotation).normalize();
        let centre = centre.lerp(step.transform_point3(centre), rest);
        let cfg = &self.config.joint_colour;
        let (deg, mm) = pivot_diff(&compose(&step, &from), &from, pivot);
        let uneven = cfg.foreseen_steps * steps.max(1.0);
        let near = ((uneven * deg).clamp(cfg.foreseen_min.0, cfg.foreseen_max.0), (uneven * mm).clamp(cfg.foreseen_min.1, cfg.foreseen_max.1));
        Some(Expected { pose: Transform::from_rotation_translation(rotation, centre - rotation * pivot), near, wide: false })
    }

    fn note_tentative(&mut self, pose: Transform, weak: bool) {
        let Some(ms) = self.frame_time_ms.filter(|&ms| self.joint.tentative.is_none_or(|t| t.ms != ms)) else { return };
        let step = self.joint.tentative.and_then(|t| Some((compose(&pose, &t.pose.inverse()), ms.checked_sub(t.ms).filter(|ms| (1..=STALE_POSE_MS).contains(ms))?)));
        self.joint.tentative = Some(Tentative { ms, pose, step, weak });
    }

    fn note_decided(&mut self, p: Pending) {
        if let Some((support, background)) = p.support {
            remember(&mut self.joint.background, background);
            remember(&mut self.joint.support, support);
        }
        remember(&mut self.joint.misfit, p.misfit);
        let now = self.frame_time_ms;
        let before = self.joint.tentative.filter(|_| p.continues).map(|t| (t.ms, t.pose)).or(self.joint.last);
        self.joint.step = now.zip(before).and_then(|(now, (then, last))| {
            let ms = now.checked_sub(then).filter(|&ms| ms > 0)?;
            Some((compose(&p.pose, &last.inverse()), ms))
        });
        self.joint.last = now.map(|ms| (ms, p.pose));
        // The decided poses feed the platter-axis measurement of the next loss
        // ([`Tracker::measure_axis`]); the loss is over, so the frozen axis is dropped.
        if let Some(ms) = now {
            if self.joint.decided.len() == AXIS_HISTORY {
                self.joint.decided.pop_front();
            }
            self.joint.decided.push_back((ms, p.pose));
        }
        self.joint.axis = None;
        self.joint.seen = p.seen;
        (self.joint.followed, self.joint.lost, self.joint.tentative, self.joint.turning) = (0, false, None, false);
    }

    /// The first frame of a pass defines the map: its pose is right by definition, and the
    /// measured motion starts from it.
    pub(crate) fn start_joint_history(&mut self, pose: Transform) {
        self.last_fit.verdict = self.joint_colour.then_some(JointVerdict::Decided);
        let decided = self.frame_time_ms.map(|ms| (ms, pose)).into_iter().collect();
        self.joint = JointHistory { last: self.frame_time_ms.map(|ms| (ms, pose)), decided, ..JointHistory::default() };
    }
}

/// See `distinct` in [`Tracker::joint_frame`]: how many margins the surface alone has to be worse elsewhere.
const DISTINCT: f64 = 4.0;

/// A pose further than this from where the motion leads would be fused visibly wrong if its matches are.
const CLOSE_DEG: f32 = 3.0;
const CLOSE_MM: f32 = 5.0;

/// A quarter turn: further than this from where the motion led after a loss, a pose needs
/// evidence a repeat cannot give ([`Tracker::judge`]).
const QUARTER_TURN_DEG: f32 = 90.0;

/// See [`Tracker::majority`].
const MAJORITY: f32 = 0.7;
const MANY: f32 = 48.0;

/// Review finding 1 / brief point 1b: while a turntable pass is lost, a pose may be Decided only
/// when it is a turn about the platter axis measured from the decided frames BEFORE the loss
/// ([`Tracker::measure_axis`], checked by [`Tracker::axis_allows`]). A step turns at least this
/// much to count towards the measurement (below it the screw point is all noise), and at least
/// this many steps are needed: several trusted frames, not one.
const AXIS_MIN_STEP_DEG: f32 = 2.0;
const AXIS_MIN_STEPS: usize = 2;
/// Decided poses kept for the axis measurement.
const AXIS_HISTORY: usize = 16;
/// The limits of the axis check: the measured scatter of the pre-loss steps times this factor,
/// with floors below. Measured on the simulator scenes (cg_probe CSV dumps, see
/// docs/reports/2026-12-26-joint-fixes.md): the pre-loss steps scatter at most ~0.1 deg and
/// ~0.5 mm about their axis, a legitimate recovery pose lies at most ~0.5 deg and ~0.5 mm off
/// it, and a pose one print repeat off lies ~60 mm off it. The floors cover the candidate
/// pose's own noise with about 4x margin; the scatter term adapts the limits to noisier data.
const AXIS_SCATTER_K: f32 = 8.0;
const AXIS_TILT_FLOOR_DEG: f32 = 2.0;
const AXIS_MM_FLOOR: f32 = 3.0;

/// How much further the visibility conflict may go for a pose that many matches hold. (Desk that got into
/// the model turns with it and hides more and more.)
const CLEAR_CONFLICT: f32 = 2.0;

/// The finest print that counts as repeating (the keyframes are searched from here on as well).
const LEAST_REPEAT_MM: f32 = 5.0;
/// See [`Tracker::learn_repeat_while_lost`].
const PUT_SHARE: f32 = 0.2;
/// Build point 2 (colour-s2 frame-time brief): the one-frame two-place test of
/// [`Tracker::two_place_evidence`]. Well over half of the moved matches must support the pose
/// that was found (true repeats measured 0.63-0.82, a false one 0.49)...
const REPEAT_FOUND_SHARE: f32 = 0.6;
/// ...and at least this many, and this share of them, the other place.
const REPEAT_OTHER_MIN: usize = 20;
const REPEAT_OTHER_SHARE: f32 = 0.38;

/// The information that holds a fit: its colour rows, weighted by `colour`, and what its surface has
/// above the floor.
fn held_by(fit: &JointResult, surface_floor: f64, colour: f64) -> Mat6 {
    let (values, vectors) = jacobi6(&fit.surface_info);
    let mut info = fit.colour_info.map(|row| row.map(|v| v * colour));
    for (k, &value) in values.iter().enumerate() {
        let above = (value - surface_floor * values[5]).max(0.0);
        for a in 0..6 {
            for b in 0..6 {
                info[a][b] += above * vectors[a][k] * vectors[b][k];
            }
        }
    }
    info
}

/// How far (degrees, mm) an object can have come in `ms`, when it was last seen moving by `deg` and `mm` a
/// millisecond.
fn reach(ms: u64, deg: f32, mm: f32) -> (f32, f32) {
    let ms = 1.5 * ms as f32;
    (2.0 + ms * deg.max(REACH_DEG_S / 1000.0), 3.0 + ms * mm.max(REACH_MM_S / 1000.0))
}

fn centre(points: &[(Vec3, Vec3)]) -> Vec3 {
    points.iter().map(|(p, _)| *p).sum::<Vec3>() / points.len().max(1) as f32
}

/// The matches a pose is judged by: all but the ones that were only searched for and do not fit
/// ([`crate::ColourObservation::searched`]).
fn offered(rows: &ColourConstraints, pose: &Transform, gate: f32) -> usize {
    rows.obs.iter().filter(|o| !o.searched || rows.residual_px(pose, o).is_some_and(|r| r.length() <= gate)).count()
}

/// How many of the matches that moved in the image agree with the pose: to the gate, and to half of how far
/// they moved (one that moved 3 px is within 4 px of standing still too).
fn moved_support(c: &ColourConstraints, pose: &Transform, gate: f32) -> usize {
    let near = |o: &&crate::ColourObservation| c.residual_px(pose, o).is_some_and(|r| r.length() <= gate.min(0.5 * o.moved_px));
    c.obs.iter().filter(|o| !o.is_still()).filter(near).count()
}

/// Whether the depth images `then` and `now` show the same around the sensor-frame point `p` of
/// `now`, to `mm` (also when there is nothing to compare: nothing says it changed). Taken over a
/// window, so that the noise of single pixels does not look like motion.
fn unchanged(then: &DepthMap, now: &DepthMap, k: PinholeIntrinsics, p: Vec3, mm: f32) -> bool {
    const HALF: i32 = 2;
    // Scanner frame -> depth pixel, as in `visibility_conflict`.
    let (u, v) = ((k.fx * p.x / p.y + k.cx).round() as i32, (k.fy * -p.z / p.y + k.cy).round() as i32);
    let (w, h) = (now.width as i32, now.height as i32);
    let (mut sum, mut n) = (0.0, 0);
    for y in (v - HALF).max(0)..=(v + HALF).min(h - 1) {
        for x in (u - HALF).max(0)..=(u + HALF).min(w - 1) {
            let i = (y * w + x) as usize;
            let (a, b) = (then.data[i], now.data[i]);
            if a != 0 && b != 0 {
                sum += a as f32 * then.scale_mm - b as f32 * now.scale_mm;
                n += 1;
            }
        }
    }
    n == 0 || (sum / n as f32).abs() <= mm
}

/// Whether the model point `w` is background: the frame `then`, placed at `pose`, saw it, and `now`
/// still shows it in the same place.
fn background(pose: &Transform, then: &DepthMap, now: &DepthMap, k: PinholeIntrinsics, w: Vec3, mm: f32) -> bool {
    let p = pose.inverse().transform_point3(w);
    p.y > 1.0 && depth_at(then, k, p).is_some_and(|d| (d - p.y).abs() <= SAME_SURFACE_MM) && unchanged(then, now, k, p, mm)
}

/// The depth (mm) `map` shows where the sensor-frame point `p` projects.
fn depth_at(map: &DepthMap, k: PinholeIntrinsics, p: Vec3) -> Option<f32> {
    let (u, v) = ((k.fx * p.x / p.y + k.cx).round(), (k.fy * -p.z / p.y + k.cy).round());
    let inside = u >= 0.0 && v >= 0.0 && u < map.width as f32 && v < map.height as f32;
    let raw = inside.then(|| map.data[v as usize * map.width as usize + u as usize])?;
    (raw != 0).then_some(raw as f32 * map.scale_mm)
}

/// See [`Place`].
fn place(pose: &Transform, expected: &Expected, pivot: Vec3, cfg: &JointColourConfig) -> Place {
    let (deg, mm) = pivot_diff(&expected.pose, pose, pivot);
    if expected.wide {
        return if deg <= expected.near.0 && mm <= expected.near.1 { NEAR } else { ELSEWHERE };
    }
    if deg <= cfg.same_deg && mm <= cfg.same_mm {
        return LED;
    }
    let off = (deg / expected.near.0).max(mm / expected.near.1);
    match off {
        off if off <= NEAR => off,
        _ if deg <= cfg.foreseen_wide.0 && mm <= cfg.foreseen_wide.1 => AROUND,
        _ => ELSEWHERE,
    }
}

fn apart(a: &Transform, b: &Transform, pivot: Vec3, deg: f32, mm: f32) -> bool {
    let (d, m) = pivot_diff(a, b, pivot);
    d > deg || m > mm
}

/// Whether the pose gives up too many of the matches the proposal explains.
fn contradicts(c: &Candidate, rows: &ColourConstraints, proposal: Option<(Transform, usize)>, cfg: &JointColourConfig) -> bool {
    proposal.is_some_and(|(_, n)| (rows.support(&c.fit.geometry.pose, cfg.support_gate_px as f32).0 as f64) < cfg.keep_share * n as f64)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn turned(deg: f32) -> Transform {
        Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO)
    }

    /// `n` matches of an object that has turned by `deg`.
    fn seen(deg: f32, n: usize, moved_px: f32) -> Vec<crate::ColourObservation> {
        let point = |i: usize| Vec3::new(30.0 * (i as f32 * 2.4).cos(), 300.0 + 30.0 * (i as f32 * 2.4).sin(), (i % 7) as f32 * 8.0);
        let of = |sensor: Vec3| crate::ColourObservation { world: turned(deg).transform_point3(sensor), norm: glam::Vec2::new(sensor.x, -sensor.z) / sensor.y, sensor: Some(sensor), keyframe: 0, moved_px, searched: false };
        (0..n).map(|i| of(point(i))).collect()
    }

    fn matches(deg: f32, n: usize) -> ColourConstraints {
        let mut rows = ColourConstraints { obs: seen(deg, n, 9.0), proposal: Some(turned(deg)), ..ColourConstraints::none() };
        rows.camera.intrinsics.fx = 600.0;
        rows.camera.intrinsics.fy = 600.0;
        rows
    }

    /// Two decided frames, 5 degrees and 100 ms apart; the third is at 200 ms.
    fn tracker() -> Tracker {
        tracker_at(100)
    }

    fn tracker_at(frame_ms: u64) -> Tracker {
        let mut t = Tracker::default();
        t.set_joint_colour(true);
        for k in 0..2 {
            t.frame_time_ms = Some(k * frame_ms);
            assert!(t.conclude((JointVerdict::Decided, false), true, false, turned(5.0 * k as f32), 0.01, None));
            t.joint_accepted();
        }
        t.frame_time_ms = Some(2 * frame_ms);
        t
    }

    fn led(t: &Tracker) -> f32 {
        t.expected_pose(Vec3::ZERO).expect("a measured motion").pose.rotation.to_axis_angle().1.to_degrees()
    }

    /// The joint fit decides, then a later check of the tracker loses the frame: the motion measured so
    /// far must not have taken its pose, and the record must not say decided.
    #[test]
    fn a_pose_refused_later_stays_out_of_the_history() {
        let mut t = tracker();
        assert!((led(&t) - 10.0).abs() < 0.01);
        t.conclude((JointVerdict::Decided, false), true, false, turned(40.0), 0.01, None);
        t.joint_lost();
        t.joint_accepted();
        assert!((led(&t) - 10.0).abs() < 0.01, "led to {} degrees", led(&t));
        assert_eq!(t.last_fit.verdict, Some(JointVerdict::Dropped));
    }

    /// After a loss the still matches count against a pose as well, but for as many as the desk usually gives:
    /// 18 that agree are enough alone, not next to 40 that say the object did not turn.
    #[test]
    fn after_a_loss_all_matches_of_the_frame_count() {
        let mut t = tracker();
        let cfg = t.config.joint_colour.clone();
        t.joint.lost = true;
        remember(&mut t.joint.background, 0);
        let rows = matches(40.0, 18);
        let mut all = rows.clone();
        all.obs.extend(seen(0.0, 40, 0.0));
        let backed = |t: &Tracker, all: &ColourConstraints| t.backed(&turned(40.0), &rows, Some(all), ELSEWHERE, &cfg);
        assert!(backed(&t, &rows));
        assert!(!backed(&t, &all));
        // (Nor does it count what the desk gives, or while the pass does not know that yet.)
        for known in [vec![40], vec![]] {
            t.joint.background = known.into();
            assert!(backed(&t, &all));
        }
        // A dozen of 32 is what chance gives on a round part.
        let mut few = rows.clone();
        few.obs = seen(40.0, 12, 9.0);
        few.obs.extend(seen(-25.0, 20, 9.0));
        assert!(!t.backed(&turned(40.0), &few, Some(&few), ELSEWHERE, &cfg));
    }

    /// After a small turn the still desk's pose has every match within the gate too. The one that lies closer
    /// to them is the proposal, whichever of the two the colour tracker found.
    #[test]
    fn the_closer_of_two_colour_poses_is_the_proposal() {
        let mut t = tracker();
        let gate = t.config.joint_colour.support_gate_px as f32;
        let (truth, desk) = (turned(0.2), turned(0.0));
        for (proposal, moving) in [(desk, truth), (truth, desk)] {
            let all = ColourConstraints { proposal: Some(proposal), moving: Some(moving), ..matches(0.2, 30) };
            assert_eq!((all.support(&desk, gate).0, all.support(&truth, gate).0), (30, 30));
            let rows = t.frame_rows(Some(&all), &[], &PlaneTarget::new(Vec::new(), Vec::new()), None).rows;
            assert_eq!(rows.proposal, Some(truth));
        }
    }

    /// A pose out of reach of the last decided frame that all matches agree on asks for the
    /// one-frame two-place test ([`Tracker::two_place_evidence`], build point 2) — but sets no
    /// mark by itself (review findings 1-2: cross-frame evidence is also what a push by hand or
    /// a stall looks like, and the mark it set never went away; only ONE frame's matches may set
    /// it, in [`Tracker::update_repeat_mark`]). Nor is the test asked when the pose only goes on
    /// from a tentative one that was within reach.
    #[test]
    fn what_goes_on_from_a_tentative_pose_is_no_repeating_print() {
        let mut t = tracker();
        let step = (3..).map(|d| d as f32).take_while(|d| t.in_reach(&turned(5.0 + d), Vec3::ZERO)).last().expect("a step within reach");
        let repeat = |mut t: Tracker| {
            t.frame_time_ms = Some(300);
            assert!(!t.in_reach(&turned(5.0 + 2.0 * step), Vec3::ZERO));
            let mut rows = matches(5.0 + 2.0 * step, 40);
            t.learn_repeat(&mut rows, Vec3::ZERO);
            (t.joint.repeat_mm, t.joint.repeat_probe)
        };
        let (mark, probe) = repeat(tracker());
        assert_eq!(mark, None, "cross-frame evidence sets no mark: only one frame's matches may");
        assert!(probe.is_some(), "the one-frame test is asked for");
        t.conclude((JointVerdict::Tentative, false), true, false, turned(5.0 + step), 0.01, None);
        t.joint_accepted();
        assert_eq!(repeat(t), (None, None));
    }

    /// Moved matches that agree on a turn speak against the pose the object had, however many still ones of the desk
    /// speak for it; not against the turned pose, nor against one that a slow turn hardly differs from. And once the
    /// object is known to turn, still matches alone do not bring it back.
    #[test]
    fn moved_matches_refute_the_standing_pose() {
        let mut t = tracker();
        let refuted = |t: &Tracker, deg: f32, to: f32| {
            let mut all = matches(to, 30);
            all.obs.extend(seen(5.0, 40, 0.0));
            t.refuted(&turned(deg), true, Some(&all), Some(&turned(to)), Vec3::ZERO)
        };
        assert!(refuted(&t, 5.0, 11.0));
        assert!(!refuted(&t, 11.0, 11.0));
        assert!(!refuted(&t, 5.0, 5.5));
        let still = |t: &Tracker| t.refuted(&turned(5.0), true, None, None, Vec3::ZERO);
        assert!(!still(&t));
        t.joint.turning = true;
        assert!(still(&t));
    }

    /// While the pass is lost the matches put the object where it cannot have come to since the frame before:
    /// that asks for the one-frame two-place test ([`Tracker::two_place_evidence`], build point 2)
    /// but sets no mark by itself (review findings 1-2, as in
    /// [`what_goes_on_from_a_tentative_pose_is_no_repeating_print`]). Then a pose the
    /// surface alone could hold (a box looks the same from four sides) is only believed around
    /// where the motion leads, once the mark is set.
    #[test]
    fn a_print_that_puts_the_object_here_and_there_after_a_loss_repeats_itself() {
        let put = |degs: [(u64, f32, usize); 2], lost: bool| {
            let mut t = tracker();
            t.joint.lost = lost;
            // A measured motion before the loss: the one-frame ask needs a known, non-zero pace.
            t.joint.step = Some((turned(3.0), 100));
            t.joint.last = Some((4_900, turned(0.0)));
            for (ms, deg, n) in degs {
                t.frame_time_ms = Some(ms);
                let mut rows = matches(deg, n);
                // Matches that fit no pose; the still desk counts for nothing.
                rows.obs.extend(matches(170.0, 45).obs);
                rows.obs.extend(seen(0.0, 60, 0.0));
                t.learn_repeat_while_lost(&rows, Vec3::ZERO);
            }
            t
        };
        let t = put([(5_000, 60.0, 30), (5_100, 150.0, 30)], true);
        assert_eq!(t.joint.repeat_mm, None, "two frames' puts set no mark: only one frame's matches may");
        assert!(t.joint.repeat_probe.is_some(), "the one-frame test is asked for");
        // Too few matches, a turn that goes on, a pass that is not lost: not even the ask.
        assert_eq!(put([(5_000, 60.0, 30), (5_100, 150.0, 20)], true).joint.repeat_probe, None);
        assert_eq!(put([(5_000, 60.0, 30), (5_100, 65.0, 30)], true).joint.repeat_probe, None);
        assert_eq!(put([(5_000, 60.0, 30), (5_100, 150.0, 30)], false).joint.repeat_probe, None);

        // The astray check needs where the motion leads: a decided pair like `tracker()` sets up
        // (5 degrees a frame), not the step the ask needed above.
        let mut t = tracker();
        t.joint.lost = true;
        t.joint.repeat_mm = Some(40.0);
        let mut rows = matches(150.0, 30);
        t.frame_time_ms = Some(200);
        let led = t.expected_pose(Vec3::ZERO);
        assert!(led.is_some() && !t.astray(&turned(150.0), &rows, led.as_ref(), Vec3::ZERO));
        rows.repeat_mm = t.joint.repeat_mm;
        assert!(t.astray(&turned(150.0), &rows, led.as_ref(), Vec3::ZERO));
        assert!(!t.astray(&led.expect("a motion").pose, &rows, led.as_ref(), Vec3::ZERO));
        assert!(t.astray(&turned(10.0), &rows, None, Vec3::ZERO));
    }

    /// A turntable pass whose decided frames turned `degs` about Z through the origin, one frame
    /// 100 ms apart (the helper of `tracker_at`, with the turntable flag on).
    fn turntable(degs: &[f32]) -> Tracker {
        let mut t = Tracker::default();
        t.set_joint_colour(true);
        t.set_turntable_turn_limit(true);
        for (k, deg) in degs.iter().enumerate() {
            t.frame_time_ms = Some(100 * k as u64);
            assert!(t.conclude((JointVerdict::Decided, false), true, false, turned(*deg), 0.01, None));
            t.joint_accepted();
        }
        t.frame_time_ms = Some(100 * degs.len() as u64);
        t
    }

    /// Brief point 1b / review finding 1: while a turntable pass is lost a pose may be Decided
    /// only as a turn about the platter axis measured from the decided frames BEFORE the loss.
    /// The axis comes from several steps (here three of 5 degrees), not one; a turn that goes on
    /// passes, one print repeat off (0.4 deg and 60 mm, as measured on the H_7 repeat=4 scene),
    /// a pure translation and a turn about another axis are refused.
    #[test]
    fn while_lost_only_a_turn_about_the_measured_axis_is_decided() {
        let mut t = turntable(&[0.0, 5.0, 10.0, 15.0]);
        t.joint_lost();
        let axis = t.joint.axis.expect("three 5-degree steps measure an axis");
        assert!((axis.dir.z.abs() - 1.0).abs() < 1e-3, "the axis is Z, got {:?}", axis.dir);
        assert!(axis.tilt_deg >= AXIS_TILT_FLOOR_DEG && axis.mm >= AXIS_MM_FLOOR);
        let last = turned(15.0);
        assert!(t.axis_allows(&turned(20.0), Vec3::ZERO), "a turn that goes on about the axis");
        assert!(t.axis_allows(&last, Vec3::ZERO), "standing still is a turn by zero");
        // One print repeat off: a small turn and 60 mm sideways (the review's finding 1 pose).
        let repeat_off = Transform::from_rotation_translation(Quat::from_rotation_z(15.4f32.to_radians()), Vec3::new(60.0, 0.0, 0.0));
        assert!(!t.axis_allows(&repeat_off, Vec3::ZERO), "one repeat off is not a turn about the axis");
        // A moved scanner: a translation no turn about the platter axis gives.
        let moved = Transform::from_rotation_translation(last.rotation, Vec3::new(0.0, 0.0, 25.0));
        assert!(!t.axis_allows(&moved, Vec3::ZERO), "a moved scanner is refused, never guessed");
        // A turn about another axis.
        let tilted = compose(&Transform::from_rotation_translation(Quat::from_rotation_x(10f32.to_radians()), Vec3::ZERO), &last);
        assert!(!t.axis_allows(&tilted, Vec3::ZERO));
        // The gate sits in `judge`: without it the surface alone would decide the wrong pose
        // (the review's finding 1: one repeat off fused); with it the pose is Dropped, and a
        // pose that is a turn about the axis keeps its Decided verdict.
        let cfg = t.config.joint_colour.clone();
        let (old, _) = t.judge_inner(&repeat_off, None, &[], false, true, true, 0.0, Vec3::ZERO, &cfg);
        assert_eq!(old, JointVerdict::Decided, "without the axis rule the wrong pose is decided");
        let (now, _) = t.judge(&repeat_off, None, &[], false, true, true, 0.0, Vec3::ZERO, &cfg);
        assert_eq!(now, JointVerdict::Dropped, "with the axis rule it is dropped, never fused");
        let path = [Expected { pose: turned(20.0), near: (5.0, 5.0), wide: false }];
        let (verdict, continues) = t.judge(&turned(20.0), None, &path, false, true, true, 0.0, Vec3::ZERO, &cfg);
        assert_eq!((verdict, continues), (JointVerdict::Decided, true), "a turn about the axis keeps its verdict");
    }

    /// Brief point 1b: when there is no trustworthy axis the rule does not fire. Too little turn
    /// before the loss (steps under 2 degrees, or fewer than two steps) measures none; handheld
    /// passes never get one, however much they turned; a Continue clears the history and with it
    /// the axis (the way back after the scanner was moved).
    #[test]
    fn no_trustworthy_axis_means_the_rule_does_not_fire() {
        // Steps under the minimum angle.
        let mut slow = turntable(&[0.0, 1.0, 2.0, 3.0]);
        slow.joint_lost();
        assert!(slow.joint.axis.is_none(), "1-degree steps measure no axis");
        assert!(slow.axis_allows(&turned(90.0), Vec3::ZERO), "without an axis the rule does not fire");
        // Only one usable step: the review measured the axis from one step; several are required.
        let mut one = turntable(&[0.0, 5.0]);
        one.joint_lost();
        assert!(one.joint.axis.is_none(), "one step is not several trusted frames");
        // Handheld: no turntable flag, no axis, whatever the decided frames did.
        let mut hand = Tracker::default();
        hand.set_joint_colour(true);
        for k in 0..4 {
            hand.frame_time_ms = Some(100 * k);
            assert!(hand.conclude((JointVerdict::Decided, false), true, false, turned(5.0 * k as f32), 0.01, None));
            hand.joint_accepted();
        }
        hand.frame_time_ms = Some(400);
        hand.joint_lost();
        assert!(hand.joint.axis.is_none(), "handheld passes never get an axis");
        assert!(hand.axis_allows(&turned(90.0), Vec3::ZERO));
        // A Continue clears the decided poses and the frozen axis.
        let mut cont = turntable(&[0.0, 5.0, 10.0, 15.0]);
        cont.joint_lost();
        assert!(cont.joint.axis.is_some());
        cont.clear_joint_history();
        assert!(cont.joint.axis.is_none() && cont.joint.decided.is_empty());
        assert!(cont.axis_allows(&turned(90.0), Vec3::ZERO));
    }

    /// Continue clears pose, motion, axis and rate history, but not evidence that the print
    /// repeats: that mark only refuses an ambiguous pose and must also protect a depth-only
    /// first frame of the continued session (review finding 10, independent review).
    #[test]
    fn continue_keeps_the_repeat_mark_but_clears_motion_axis_and_rate() {
        let mut t = turntable(&[0.0, 5.0, 10.0, 15.0]);
        t.joint_lost();
        t.joint.repeat_mm = Some(20.0);
        assert!(t.joint.axis.is_some() && t.turn_history.is_some());
        t.clear_joint_history();
        assert_eq!(t.joint.repeat_mm, Some(20.0), "the one-frame repeat evidence crosses Continue");
        assert!(t.joint.axis.is_none() && t.joint.decided.is_empty() && t.turn_history.is_none(), "pose, axis and rate history do not cross Continue");
        assert!(t.joint.last.is_none() && t.joint.step.is_none() && t.joint.repeat_probe.is_none());
        t.restore_joint_repeat_mark(Some(30.0));
        assert_eq!(t.joint_repeat_mark(), Some(20.0), "a handover cannot loosen the mark");
        t.restore_joint_repeat_mark(Some(10.0));
        assert_eq!(t.joint_repeat_mark(), Some(10.0), "stronger evidence makes it stricter");
    }

    #[test]
    fn disk_locating_restores_measurement_references_but_no_motion() {
        let mut old = turntable(&[0.0, 5.0, 10.0, 15.0]);
        old.joint.support = (0..60).collect();
        old.joint.background = vec![2, 3].into();
        old.joint.misfit = vec![4, 5].into();
        old.joint.references = (0..6)
            .map(|i| {
                (
                    Transform::from_translation(Vec3::X * i as f32),
                    DepthMap::new(2, 2, 0.1, vec![i as u16; 4]),
                )
            })
            .collect();
        old.joint.seen = Some(DepthMap::new(2, 2, 0.1, vec![9; 4]));
        let data = old
            .export_joint_locating()
            .expect("the old session has locating references")
            .bounded();
        assert_eq!(
            data.support.len(),
            HISTORY,
            "loaded quality history is bounded"
        );
        assert_eq!(
            data.references.len(),
            REFERENCES,
            "loaded depth references are bounded"
        );
        assert_eq!(
            data.references.front().unwrap().0.translation.x,
            2.0,
            "the newest references survive"
        );

        let mut restored = turntable(&[0.0, 5.0, 10.0, 15.0]);
        restored.joint_lost();
        restored.joint.repeat_mm = Some(20.0);
        assert!(restored.joint.axis.is_some() && restored.turn_history.is_some());
        restored.restore_joint_locating(Some(data));
        assert!(restored.joint.lost);
        assert!(
            restored.joint.last.is_none()
                && restored.joint.step.is_none()
                && restored.joint.tentative.is_none()
        );
        assert!(
            restored.joint.axis.is_none()
                && restored.joint.decided.is_empty()
                && restored.turn_history.is_none(),
            "disk restore invented no motion, axis or rate"
        );
        assert_eq!(restored.joint.repeat_mm, Some(20.0));
        assert_eq!(restored.joint.support.len(), HISTORY);
        assert_eq!(restored.joint.background, VecDeque::from([2, 3]));
        assert_eq!(restored.joint.references.len(), REFERENCES);
        assert_eq!(
            restored.joint.references.front().unwrap().1.data,
            vec![2; 4]
        );
        assert_eq!(restored.joint.seen.unwrap().data, vec![9; 4]);
    }

    /// A mark restored in the colour tracker reaches the slam history on the first frame that
    /// exports it, so a later frame without a colour picture remains protected too.
    #[test]
    fn an_incoming_colour_repeat_mark_becomes_session_evidence() {
        let mut t = tracker();
        let mut rows = ColourConstraints::none();
        // Durable one-frame evidence merges into the permanent session mark.
        rows.repeat_durable = Some(20.0);
        t.update_repeat_mark(&mut rows, Vec3::ZERO);
        assert_eq!(t.joint.repeat_mm, Some(20.0));
        assert_eq!(rows.repeat_mm, Some(20.0));
        // A second, larger measurement never loosens the existing mark.
        rows.repeat_durable = Some(30.0);
        t.update_repeat_mark(&mut rows, Vec3::ZERO);
        assert_eq!(t.joint.repeat_mm, Some(20.0));
        assert_eq!(rows.repeat_mm, Some(20.0));
        // Provisional self-test evidence merges into the clearable mark instead (review point 4,
        // run 3): the effective mark sees it, the durable one does not.
        let mut t2 = tracker();
        let mut rows2 = ColourConstraints::none();
        rows2.repeat_provisional = Some(12.0);
        t2.update_repeat_mark(&mut rows2, Vec3::ZERO);
        assert_eq!(t2.joint.repeat_mm, None);
        assert_eq!(t2.joint.repeat_provisional, Some(12.0));
        assert_eq!(t2.joint_repeat_mark(), Some(12.0));
        assert_eq!(rows2.repeat_mm, Some(12.0));
    }

    /// Review point 4 (run 3): the provisional mark is clearable session state, the durable one
    /// is not. Once the joint fit disproved the provisional mark, no handover — live Continue or
    /// a pass opened from disk — may import it again, and a Continue keeps the cleared state.
    #[test]
    fn a_disproved_provisional_mark_stays_cleared_and_never_returns() {
        let mut t = tracker();
        t.restore_joint_repeat_provisional_mark(Some(24.0));
        assert_eq!(t.joint_repeat_mark(), Some(24.0));
        assert_eq!(t.joint.repeat_mm, None, "provisional evidence is not durable");
        // A durable mark is independent of the disproof.
        t.restore_joint_repeat_mark(Some(30.0));
        // The disproof the joint fit measures (two unique frames) sets the cleared flag.
        t.joint.repeat_provisional_cleared = true;
        t.joint.repeat_provisional = None;
        assert!(t.joint_repeat_provisional_cleared());
        assert_eq!(t.joint_repeat_mark(), Some(30.0), "only the durable mark remains");
        // A later handover cannot re-import the disproved provisional mark.
        t.restore_joint_repeat_provisional_mark(Some(24.0));
        assert_eq!(t.joint.repeat_provisional, None);
        assert_eq!(t.joint_repeat_mark(), Some(30.0));
        // A Continue (history cleared for locating) keeps the cleared state.
        t.clear_joint_history();
        assert!(t.joint_repeat_provisional_cleared());
        t.restore_joint_repeat_provisional_mark(Some(24.0));
        assert_eq!(t.joint.repeat_provisional, None);
        assert_eq!(t.joint_repeat_mark(), Some(30.0));
    }

    /// Brief point 1b: the limits of the axis check come from the measured scatter of the
    /// pre-loss steps (times [`AXIS_SCATTER_K`], with floors). Clean turns sit at the floors; a
    /// wobbly platter raises them, so a legitimate recovery is not refused for the platter's own
    /// noise — and a tilt the clean limits refuse can pass the wobbly ones.
    #[test]
    fn the_axis_limits_come_from_the_measured_scatter() {
        let clean = turntable(&[0.0, 5.0, 10.0, 15.0]);
        // The same turn with the platter wobbling: each frame tilts about X by +-1.5 degrees and
        // shifts 0.5 mm, so the steps' screw axes scatter.
        let mut wobbly = Tracker::default();
        wobbly.set_joint_colour(true);
        wobbly.set_turntable_turn_limit(true);
        for k in 0..4u64 {
            let tilt = if k % 2 == 0 { 1.5f32 } else { -1.5 };
            let pose = Transform::from_rotation_translation(
                Quat::from_rotation_z((5.0 * k as f32).to_radians()) * Quat::from_rotation_x(tilt.to_radians()),
                Vec3::new(0.5 * (k % 2) as f32, 0.0, 0.0),
            );
            wobbly.frame_time_ms = Some(100 * k);
            assert!(wobbly.conclude((JointVerdict::Decided, false), true, false, pose, 0.01, None));
            wobbly.joint_accepted();
        }
        wobbly.frame_time_ms = Some(400);
        let (mut clean, mut wobbly) = (clean, wobbly);
        clean.joint_lost();
        wobbly.joint_lost();
        let (c, w) = (clean.joint.axis.expect("clean axis"), wobbly.joint.axis.expect("wobbly axis"));
        assert!((c.tilt_deg - AXIS_TILT_FLOOR_DEG).abs() < 1e-3 && (c.mm - AXIS_MM_FLOOR).abs() < 1e-3, "clean turns sit at the floors: {} deg, {} mm", c.tilt_deg, c.mm);
        assert!(w.tilt_deg > c.tilt_deg && w.mm > c.mm, "the scatter raises the limits: {} deg / {} mm against {} / {}", w.tilt_deg, w.mm, c.tilt_deg, c.mm);
        // A recovery tilted 5 degrees off the axis: refused by the clean limits, allowed by the
        // wobbly ones (its translation still matches a turn about the line).
        let last = turned(15.0);
        let recovery = compose(&Transform::from_rotation_translation(Quat::from_rotation_x(5f32.to_radians()), Vec3::ZERO), &last);
        assert!(!clean.axis_allows(&recovery, Vec3::ZERO));
        assert!(wobbly.axis_allows(&recovery, Vec3::ZERO));
    }

    /// The one-frame two-place test itself (build point 2): the moved matches of ONE frame must
    /// support the found pose (well over half of them) and a second pose at least 5 mm away (at
    /// least 20 and 38 % of them). Without the rule there is no evidence and no mark.
    #[test]
    fn a_print_repeats_only_when_one_frame_supports_two_poses() {
        // One observation whose match reprojects exactly under `pose`: sensor point s seen at
        // norm (x, -z)/y (the identity colour camera of `matches`), world point pose * s.
        let obs_at = |pose: &Transform, n: usize, moved_px: f32| -> Vec<crate::ColourObservation> {
            (0..n)
                .map(|i| {
                    let sensor = Vec3::new(30.0 * (i as f32 * 2.4).cos(), 300.0 + 30.0 * (i as f32 * 2.4).sin(), (i % 7) as f32 * 8.0);
                    crate::ColourObservation {
                        world: pose.transform_point3(sensor),
                        norm: glam::Vec2::new(sensor.x, -sensor.z) / sensor.y,
                        sensor: Some(sensor),
                        keyframe: 0,
                        moved_px,
                        searched: false,
                    }
                })
                .collect()
        };
        let mut t = tracker();
        t.joint.lost = true;
        t.frame_time_ms = Some(200);
        // The pivot the real code passes: the centre of the frame's surface points.
        let pivot = Vec3::new(0.0, 300.0, 24.0);
        let found = turned(10.0);
        // A second place away from the found one: a turn of 7.6 degrees more moves the pivot
        // about 40 mm at the 300 mm the points sit at.
        let other = turned(17.6);
        let (d, mm) = pivot_diff(&other, &found, pivot);
        assert!(mm >= LEAST_REPEAT_MM && d > t.config.joint_colour.same_deg, "the two places must be apart: {d} deg, {mm} mm");
        // The second place the history offers: where the measured motion leads this frame to.
        t.joint.repeat_probe = Some(other);
        let rows_with = |share_found: usize, share_other: usize| {
            let mut rows = matches(10.0, 0);
            rows.obs = obs_at(&found, share_found, 9.0);
            rows.obs.extend(obs_at(&other, share_other, 9.0));
            rows.proposal = Some(other);
            rows
        };
        // 62 at the found pose, 38 at the other: 62/100 = 0.62 of the moved matches at the found
        // pose (over 0.6), 38/100 = 0.38 at the other (at the limit), both over 20 matches.
        let rows = rows_with(62, 38);
        let mm = t.two_place_evidence(&rows, &found, pivot).expect("two places supported in one frame");
        assert!(mm >= LEAST_REPEAT_MM, "{mm} mm");
        // One place only: no evidence.
        assert_eq!(t.two_place_evidence(&rows_with(100, 0), &found, pivot), None);
        // The found pose without well over half of the moved matches (a false one measured 0.49):
        // no evidence.
        assert_eq!(t.two_place_evidence(&rows_with(55, 45), &found, pivot), None);
        // The other place below 38 % of the moved matches: no evidence.
        assert_eq!(t.two_place_evidence(&rows_with(70, 30), &found, pivot), None);
        // Too few moved matches at the found pose: no evidence.
        assert_eq!(t.two_place_evidence(&rows_with(12, 10), &found, pivot), None);
        // And the mark follows the evidence: set by update_repeat_mark from the one-frame test.
        // The mark-drop of build point 2 is switched off again (measured on the true repeating
        // prints: two clear frames at the pose a turning repeat has slid to dropped the mark and
        // the wrong repeat was fused right after), so the mark stays once set.
        let mut t = tracker();
        t.joint.lost = true;
        t.frame_time_ms = Some(200);
        t.joint.repeat_probe = Some(found);
        let mut rows = rows_with(62, 38);
        t.update_repeat_mark(&mut rows, pivot);
        assert!(t.joint.repeat_mm.is_some(), "the evidence sets the mark");
        assert_eq!(rows.repeat_mm, t.joint.repeat_mm);
        for _ in 0..2 {
            let mut rows = rows_with(100, 0);
            rows.proposal = Some(found);
            t.update_repeat_mark(&mut rows, pivot);
        }
        assert!(t.joint.repeat_mm.is_some(), "once set, the mark stays for the session");
    }

    /// However many matches a pose has: far from where the motion leads one frame does not decide it.
    #[test]
    fn a_pose_far_from_the_motion_is_not_decided_by_one_frame() {
        let t = tracker();
        let cfg = t.config.joint_colour.clone();
        let judged = |deg: f32| t.judge(&turned(deg), t.expected_pose(Vec3::ZERO).as_ref(), &[], false, true, false, 0.01, Vec3::ZERO, &cfg).0;
        assert_eq!(judged(11.0), JointVerdict::Decided);
        assert_ne!(judged(30.0), JointVerdict::Decided);
        assert_ne!(judged(-20.0), JointVerdict::Decided);
    }

    /// A pose whose surface fits far worse than usual needs the next frame, wherever it lies; then it is taken
    /// (the depth may just be noisy).
    #[test]
    fn a_pose_the_surface_disagrees_with_waits_for_the_next_frame() {
        let mut t = tracker();
        let cfg = t.config.joint_colour.clone();
        let judged = |t: &Tracker, deg: f32, misfit: f64| {
            t.judge(&turned(deg), t.expected_pose(Vec3::ZERO).as_ref(), &t.tentative_paths(Vec3::ZERO), false, true, false, misfit, Vec3::ZERO, &cfg).0
        };
        assert_eq!(judged(&t, 10.0, 0.3), JointVerdict::Decided);
        assert_eq!(judged(&t, 10.0, 0.8), JointVerdict::Tentative);
        t.conclude((JointVerdict::Tentative, false), true, false, turned(10.0), 0.8, None);
        t.joint_accepted();
        t.frame_time_ms = Some(300);
        assert_eq!(judged(&t, 15.0, 0.8), JointVerdict::Decided);
    }

    /// At a slow frame rate too the motion leads on for as many frames as may be followed, and no longer.
    #[test]
    fn the_motion_leads_as_long_as_frames_may_be_followed() {
        let mut t = tracker_at(330);
        let follow = t.config.joint_colour.follow_frames as u64;
        for k in 1..=follow {
            t.frame_time_ms = Some((1 + k) * 330);
            assert!(t.expected_pose(Vec3::ZERO).is_some(), "nothing leads to frame {k} after the last decided one");
        }
        t.frame_time_ms = Some((1 + follow + 2) * 330);
        assert!(t.expected_pose(Vec3::ZERO).is_none());
    }

    /// A tentative pose is confirmed by the next frame, not by a second fit of its own.
    #[test]
    fn a_frame_does_not_confirm_itself() {
        let mut t = tracker();
        let cfg = t.config.joint_colour.clone();
        t.joint.lost = true;
        let judged = |t: &Tracker, deg: f32| t.judge(&turned(deg), None, &t.tentative_paths(Vec3::ZERO), false, true, false, 0.01, Vec3::ZERO, &cfg).0;
        assert_ne!(judged(&t, 12.0), JointVerdict::Decided);
        for _ in 0..2 {
            t.conclude((JointVerdict::Tentative, false), true, false, turned(12.0), 0.01, None);
            t.joint_accepted();
            assert_ne!(judged(&t, 12.0), JointVerdict::Decided);
        }
        t.frame_time_ms = Some(300);
        assert_eq!(judged(&t, 18.0), JointVerdict::Decided);
        assert_ne!(judged(&t, 50.0), JointVerdict::Decided);
    }

    /// Rule 3 of the colour-s2 frame-time brief: after a loss, a pose far from where the motion
    /// led is not decided by two frames that agree with each other (the `resumed` path); it needs
    /// the surface alone (six directions, fits nowhere else), and otherwise the frame stays lost.
    /// Fails when the far check is taken out of `judge` (the resumed branch decides the far pose).
    #[test]
    fn a_far_pose_after_a_loss_needs_the_surface_alone() {
        let mut t = tracker();
        let cfg = t.config.joint_colour.clone();
        // Two decided frames 5 deg apart at 100 ms; the pass is then lost for 1 s (10 frames).
        t.joint.lost = true;
        t.frame_time_ms = Some(1200);
        // A tentative path from a wrong pose 100 deg off continues to 105 deg: two wrong frames
        // agreeing with each other. The led motion (5 deg/100 ms over 1 s) puts the frame at
        // 5 + 12*5 = 65 deg; 105 deg is more than a quarter turn from there.
        let wrong = turned(105.0);
        assert!(t.far_from_led(&wrong, Vec3::ZERO), "105 deg is far from the led 65 deg");
        // A pose near the led motion is not far.
        assert!(!t.far_from_led(&turned(65.0), Vec3::ZERO));
        // The resumed path must not decide the far pose, with or without surface-alone evidence.
        let resumed = [Expected { pose: turned(100.0), near: (10.0, 10.0), wide: false }];
        let judged = |alone: bool| t.judge(&wrong, None, &resumed, false, true, alone, 0.01, Vec3::ZERO, &cfg);
        assert_eq!(judged(false), (JointVerdict::Dropped, false), "no surface alone: stays lost");
        assert_eq!(judged(true), (JointVerdict::Decided, false), "surface alone decides");
        // A pose near the led motion may still be decided through the resumed path.
        let near = turned(65.0);
        let resumed_near = [Expected { pose: turned(63.0), near: (10.0, 10.0), wide: false }];
        assert_eq!(t.judge(&near, None, &resumed_near, false, true, false, 0.01, Vec3::ZERO, &cfg), (JointVerdict::Decided, true));
        // Without a measured motion nothing leads anywhere: the rule does not fire.
        let mut u = tracker();
        u.joint.step = None;
        u.joint.lost = true;
        u.frame_time_ms = Some(1200);
        assert!(!u.far_from_led(&turned(170.0), Vec3::ZERO));
    }

    /// Continue Pass (build point 4 of the colour-s2 frame-time brief): while the tracker
    /// locates itself after `begin_locating` cleared the joint history, a lock is vouched for
    /// only by the frame's own evidence — a clear majority of the moved matches at the pose
    /// (colour), or a surface that holds all six directions — and by no strong colour pose
    /// contradicting it. Without either the frame is shown and not fused.
    #[test]
    fn a_lock_while_locating_needs_colour_or_a_six_direction_surface() {
        // A box corner: three perpendicular planes, so the surface holds all six directions.
        let mut box_pts = Vec::new();
        let mut box_nrm = Vec::new();
        for i in 0..15 {
            for j in 0..15 {
                let (a, b) = (40.0 + 5.0 * i as f32, -10.0 + 5.0 * j as f32);
                box_pts.push(Vec3::new(a, 300.0, b));
                box_nrm.push(Vec3::new(0.0, -1.0, 0.0));
                box_pts.push(Vec3::new(100.0, 240.0 + 5.0 * i as f32, b));
                box_nrm.push(Vec3::new(-1.0, 0.0, 0.0));
                box_pts.push(Vec3::new(a, 240.0 + 5.0 * j as f32, 50.0));
                box_nrm.push(Vec3::new(0.0, 0.0, -1.0));
            }
        }
        let box_target = PlaneTarget::new(box_pts.clone(), box_nrm.clone());
        let box_source: Vec<(Vec3, Vec3)> = box_pts.iter().zip(&box_nrm).map(|(p, n)| (*p, *n)).collect();
        // A flat wall: one plane, the surface holds three directions at most.
        let mut wall_pts = Vec::new();
        let mut wall_nrm = Vec::new();
        for ix in 0..21 {
            for iz in 0..21 {
                wall_pts.push(Vec3::new(-100.0 + 10.0 * ix as f32, 400.0, -100.0 + 10.0 * iz as f32));
                wall_nrm.push(Vec3::new(0.0, -1.0, 0.0));
            }
        }
        let wall_target = PlaneTarget::new(wall_pts.clone(), wall_nrm.clone());
        let wall_source: Vec<(Vec3, Vec3)> = wall_pts.iter().zip(&wall_nrm).map(|(p, n)| (*p, *n)).collect();

        // A continued pass: locating, the joint history cleared (lost, no led pose).
        let locating = |t: &mut Tracker| {
            t.set_joint_colour(true);
            t.locating = true;
            t.clear_joint_history();
            t.frame_time_ms = Some(20_000);
        };
        let vouch = |t: &mut Tracker, source: &[(Vec3, Vec3)], target: &PlaneTarget, all: ColourConstraints, pose: Transform| {
            t.colour_constraints = Some(all);
            t.joint_vouches(source, target, None, &pose)
        };

        // No colour evidence at all (the frame came without a picture): on the flat wall
        // nothing confirms the lock — shown, not fused; on the box the six-direction surface does.
        let mut t = tracker();
        locating(&mut t);
        let none = ColourConstraints::none();
        assert!(!vouch(&mut t, &wall_source, &wall_target, none.clone(), Transform::default()), "a flat wall cannot confirm a lock alone");
        let mut t = tracker();
        locating(&mut t);
        assert!(vouch(&mut t, &box_source, &box_target, none, Transform::default()), "a box corner holds all six directions");
        // The same surface under a repeat mark proves nothing about which repeat it is: the
        // six-direction check must not bypass `told_apart` (review finding 10, independent review).
        let mut marked = ColourConstraints::none();
        marked.repeat_mm = Some(20.0);
        let mut t = tracker();
        locating(&mut t);
        assert!(!vouch(&mut t, &box_source, &box_target, marked, Transform::default()), "a marked repeat cannot confirm a lock through the surface alone");
        // The restored session mark protects even a depth-only first frame, which exports no
        // colour rows of its own.
        let mut t = tracker();
        locating(&mut t);
        t.restore_joint_repeat_mark(Some(20.0));
        assert!(!vouch(&mut t, &box_source, &box_target, ColourConstraints::none(), Transform::default()), "a depth-only frame inherits the restored repeat mark");

        // Colour evidence: 40 moved matches at the pose are a clear majority and confirm the
        // lock even on the flat wall; 12 of 40 (what chance gives on a round part) do not.
        let mut t = tracker();
        locating(&mut t);
        assert!(vouch(&mut t, &wall_source, &wall_target, matches(0.0, 40), turned(0.0)), "a clear majority of moved matches confirms");
        let mut t = tracker();
        locating(&mut t);
        let few = {
            let mut rows = matches(0.0, 12);
            rows.obs.extend(seen(35.0, 28, 9.0));
            rows
        };
        assert!(!vouch(&mut t, &wall_source, &wall_target, few, turned(0.0)), "12 of 40 is no majority");

        // A strong colour pose that contradicts the lock refutes it even with a majority at the
        // lock: 40 matches at 40 degrees against 30 at the lock.
        let mut t = tracker();
        locating(&mut t);
        let contradicting = {
            let mut rows = matches(40.0, 40);
            rows.proposal = Some(turned(40.0));
            rows.obs.extend(seen(0.0, 30, 9.0));
            rows
        };
        assert!(!vouch(&mut t, &wall_source, &wall_target, contradicting, turned(0.0)), "a strong colour pose contradicts the lock");

        // Review finding 2: surface confirmation must obey the same strong-proposal contradiction
        // check as colour confirmation. All 40 matches moved to 40 degrees and none supports the
        // identity; the six-direction box surface must not vouch for identity anyway. The flat
        // wall refuses the same rows through its colour path, and matching rows remain a positive
        // control on both surfaces.
        for (name, source, target) in [("wall", &wall_source, &wall_target), ("box", &box_source, &box_target)] {
            let mut t = tracker();
            locating(&mut t);
            assert!(!vouch(&mut t, source, target, matches(40.0, 40), turned(0.0)), "{name}: a surface lock ignored 0/40 support at identity and 40/40 at 40 degrees");
            let mut t = tracker();
            locating(&mut t);
            assert!(vouch(&mut t, source, target, matches(0.0, 40), turned(0.0)), "{name}: consistent colour and surface evidence must still lock");
        }

        // Without the locating rule the same calls go through `judge` on the cleared history,
        // which has no led pose: the majority case above is not decided there.
        let mut t = tracker();
        t.set_joint_colour(true);
        t.joint.lost = true;
        t.frame_time_ms = Some(20_000);
        let cfg = t.config.joint_colour.clone();
        let rows = matches(0.0, 40);
        let FrameRows { rows, .. } = t.frame_rows(Some(&rows), &wall_source, &wall_target, None);
        let alone = t.majority(&turned(0.0), &rows, &cfg);
        assert!(alone, "the matches are a majority");
        let judged = t.judge(&turned(0.0), None, &[], false, alone, false, 0.01, Vec3::ZERO, &cfg);
        assert_eq!(judged, (JointVerdict::Dropped, false), "without the locating rule the cleared history decides nothing");
    }

    /// Build point 5 of the colour-s2 frame-time brief: a pass may start while the object
    /// turns. On the second frame (a last decided pose, no motion measured yet) a pose beyond
    /// reach that a clear majority of the moved matches and the surface support is Tentative,
    /// not Dropped; the third frame confirms it through the resumed path.
    #[test]
    fn a_pass_may_start_while_the_object_turns() {
        let cfg = JointColourConfig::default();
        // The pass has started: one decided frame (the first), no motion measured yet.
        let mut t = Tracker::default();
        t.set_joint_colour(true);
        t.frame_time_ms = Some(0);
        assert!(t.conclude((JointVerdict::Decided, false), true, false, turned(0.0), 0.01, None));
        t.joint_accepted();
        t.frame_time_ms = Some(100);
        // The object turned 14 degrees in the 100 ms since: beyond reach (6.5 deg, 12 mm at
        // 100 ms with no measured pace), and no motion leads anywhere yet.
        let pose = turned(14.0);
        assert!(!t.in_reach(&pose, Vec3::ZERO), "14 deg is beyond reach at 100 ms");
        assert!(t.expected_pose(Vec3::ZERO).is_none(), "no motion measured yet");
        // A clear majority of the moved matches and a surface that fits: Tentative.
        let judged = |t: &Tracker, alone: bool, fits: bool| t.judge(&pose, None, &[], false, alone, false, if fits { 0.01 } else { 1e6 }, Vec3::ZERO, &cfg);
        assert_eq!(judged(&t, true, true), (JointVerdict::Tentative, false), "majority and surface: Tentative");
        // Without the majority, or without the surface, it stays Dropped.
        assert_eq!(judged(&t, false, true), (JointVerdict::Dropped, false), "no majority: Dropped");
        assert_eq!(judged(&t, true, false), (JointVerdict::Dropped, false), "no surface: Dropped");
        // Once a motion is measured the rule does not fire: the ordinary reach check decides.
        let mut u = tracker();
        u.frame_time_ms = Some(200);
        assert!(u.joint.step.is_some());
        assert_eq!(u.judge(&turned(40.0), None, &[], false, true, false, 0.01, Vec3::ZERO, &cfg), (JointVerdict::Dropped, false), "with a measured motion: Dropped beyond reach");
        // The third frame confirms the tentative second through the resumed path: the tentative
        // pose moved on by the motion that led to it (14 deg in 100 ms) puts the third at 28.
        let mut t = Tracker::default();
        t.set_joint_colour(true);
        t.frame_time_ms = Some(0);
        assert!(t.conclude((JointVerdict::Decided, false), true, false, turned(0.0), 0.01, None));
        t.joint_accepted();
        t.frame_time_ms = Some(100);
        assert!(t.conclude((JointVerdict::Tentative, false), true, false, turned(14.0), 0.01, None));
        t.joint_accepted();
        t.frame_time_ms = Some(200);
        let resumed = t.tentative_paths(Vec3::ZERO);
        assert!(!resumed.is_empty(), "the tentative pose leads somewhere");
        let judged = t.judge(&turned(28.0), None, &resumed, false, true, false, 0.01, Vec3::ZERO, &cfg);
        assert_eq!(judged, (JointVerdict::Decided, true), "the third frame confirms the second");
    }
}
