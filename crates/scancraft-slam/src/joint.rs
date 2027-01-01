//! Colour + geometry tracking of one frame (stage S4 of the colour-geometry plan,
//! `docs/reports/2026-12-22-colour-geometry-s2.md`), armed per frame by the pipeline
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
//! An undecided frame that agrees with the motion measured so far is followed for a few frames
//! and not fused; any other is dropped. This holds after a dropped frame as much as before it.

use crate::colour_constraints::ColourConstraints;
use crate::point_to_plane::{align_joint, jacobi6, moved_about_centre, AlignResult, ColourTerms, JointResult, Mat6, PlaneTarget};
use crate::{compose, pivot_diff, Tracker, STALE_POSE_MS};
use glam::{Quat, Vec3};
use scancraft_core::{DepthMap, PinholeIntrinsics, Transform};
use std::collections::{HashSet, VecDeque};

/// What the evidence of one frame said ([`crate::FitDiag::verdict`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointVerdict {
    /// The measurements decide the pose: accepted, may be fused.
    Decided,
    /// They do not, but the pose agrees with the motion measured so far: accepted, not fused.
    Followed,
    /// They do not, and nothing vouches for the pose: the frame is lost.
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
    /// The matches hold a pose when it explains clearly more of them than `chance_share`, what the best
    /// of all wrong spins may explain, or a few of them this close to where the motion so far leads;
    /// the surface then counts down to `surface_floor`. Any other pose has to be held by the surface
    /// alone, and by more than `trusted_surface` of its information in the best-seen direction. (A
    /// misplaced round part shows 1-3 % about its axis; at its right place 0.1 %.)
    pub trusted_surface: f64,
    pub chance_share: f32,
    pub foreseen_deg: f32,
    pub foreseen_mm: f32,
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
    /// Two pictures agree on a return ([`Tracker::set_joint_return`]) when their poses are no
    /// further apart than this.
    pub return_deg: f32,
    pub return_mm: f32,
    /// The part's shape holds its turn ([`Tracker::shape_holds`]) when, in the median of the pictures
    /// decided so far, the direction the surface sees least has more than `holding_share` of the
    /// information of the best-seen one (three recordings of a jar: 0.005 to 0.014, two of a game
    /// controller: 0.026 to 0.051). A picture placed by that shape alone needs `holds_now` of it.
    pub holding_share: f64,
    pub holds_now: f64,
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
            trusted_surface: 0.1,
            chance_share: 0.3,
            foreseen_deg: 10.0,
            foreseen_mm: 10.0,
            probe_mm: 8.0,
            misfit_factor: 2.0,
            moved_mm: 1.0,
            moved_share: 0.02,
            follow_frames: 5,
            still_min: 8,
            still_share: 0.35,
            return_deg: 4.0,
            return_mm: 8.0,
            holding_share: 0.02,
            holds_now: 0.01,
        }
    }
}

impl JointColourConfig {
    /// How many of `n` matches chance does not explain: three standard deviations above
    /// `chance_share` of them (9 of 12, 13 of 20, 21 of 40, 44 of 100).
    fn beyond_chance(&self, n: usize) -> f32 {
        let (n, p) = (n as f32, self.chance_share);
        p * n + 3.0 * (p * (1.0 - p) * n).sqrt()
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

/// What the joint fit remembers between frames.
#[derive(Debug, Clone, Default)]
pub(crate) struct JointHistory {
    /// The shape is following a Feature picture lock. Keep checking visibility
    /// against recorded free space, just as on the two confirming pictures.
    pub(super) feature_lock: bool,
    /// The last decided pose and its device time.
    pub(super) last: Option<(u64, Transform)>,
    /// The motion between the last two decided poses and the time it took: a start for the next
    /// fit and the reference an undecided pose is checked against, never a pose by itself.
    step: Option<(Transform, u64)>,
    /// Undecided frames followed since the last decided one.
    followed: usize,
    /// Per decided frame: matches that supported its pose, and unmoved matches that contradicted
    /// it (the static background).
    support: VecDeque<usize>,
    background: VecDeque<usize>,
    /// Per decided frame: its surface misfit, 1/1000 mm^2.
    misfit: VecDeque<usize>,
    /// Per decided frame: how well its surface alone holds the pose ([`surface_hold`]), 1e-5.
    hold: VecDeque<usize>,
    /// Per tried frame: how much of the way to an earlier pose was left after a fit by shape alone
    /// that started there ([`Tracker::try_shape_return`]), 1e-3.
    returned: VecDeque<usize>,
    /// Decided frames since the last of those tries.
    since_return: usize,
    /// Depth images of a few keyframes and their poses, at least [`REFERENCE_DEG`] or
    /// [`REFERENCE_MM`] apart, newest last.
    pub(crate) references: VecDeque<(Transform, DepthMap)>,
    /// See [`Tracker::start_next_joint_fit_only_at`].
    only_start: Option<Transform>,
    /// See [`Tracker::decided_surface`].
    surface: Vec<(Vec3, Vec3)>,
    /// A strong pose that nothing but this picture supported, and its device time
    /// ([`Tracker::set_joint_return`]).
    returning: Option<(u64, Transform)>,
    /// Two pictures agreed on the pose of the present frame ([`Self::returning`]).
    pub(crate) agreed: bool,
}

impl JointHistory {
    /// What stays true of the scene across a pause or a rebuild: what has been seen standing
    /// still, how well the pass's pictures fit, and that a Feature pass came back by its pictures
    /// (its shape is checked against the free space it has seen). Poses, motion, and how well the shape holds
    /// are forgotten. Without the depth images of the earlier keyframes the still desk could
    /// not be told from the object, and the fit could lock onto it.
    pub(crate) fn keep_scene(self) -> Self {
        let Self { feature_lock, support, background, misfit, references, .. } = self;
        Self { feature_lock, support, background, misfit, references, ..Self::default() }
    }
}

const HISTORY: usize = 50;
/// How many decided frames [`Tracker::shape_holds`] looks back at: a side of a shaped part may be
/// round.
const HOLD_HISTORY: usize = 1000;
/// What moved is seen against the depth image of a keyframe this far back: against a nearer one a
/// slow object has not moved enough to tell it from the background.
const REFERENCE_DEG: f32 = 3.0;
const REFERENCE_MM: f32 = 5.0;
const REFERENCES: usize = 4;
/// Tries of [`Tracker::try_shape_return`] before [`Tracker::shape_holds`] may say yes (30 decided
/// frames: a misplaced or half-seen round part looks better held than it is), and the share of the
/// way (1e-3) a shape that holds leaves at most, in the median.
const RETURN_TRIES: usize = 10;
/// A try on every this many decided frames: it costs a fit.
const RETURN_EVERY: usize = 3;
const RETURN_LEFT: usize = 500;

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
    ) -> Option<(AlignResult, f32, &'static str, f64)> {
        let _span = scancraft_core::prof::span("cg.joint");
        self.joint.surface.clear();
        let cfg = self.config.joint_colour.clone();
        let all = self.colour_constraints.take();
        let only = self.joint.only_start.take();
        let unmoved = self.unmoved_points(source, depth);
        let unmoved = unmoved.as_deref();
        let rows = self.frame_rows(all.as_ref(), depth.filter(|_| unmoved.is_some()).map(|(now, k)| (now, k, centre(source))));
        let pivot = centre(source);
        let expected = self.expected_pose(pivot);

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
        let usual_misfit = (self.joint.misfit.len() >= 5).then(|| median(&self.joint.misfit) as f64 * 1e-3);
        let doubtful = |c: &Candidate| {
            !self.pinned(&c.fit, &rows, expected.as_ref(), pivot, &cfg)
                || rests(&c.fit.geometry.pose) && usual_misfit.is_none_or(|usual| c.fit.misfit_mm2 > cfg.misfit_factor * usual)
        };

        let mut found: Vec<Candidate> = Vec::with_capacity(3);
        if let Some(start) = only {
            self.fit_starts(source, target, depth, &rows, unmoved, &cfg, &[(start, "joint-test", FROM_COLOUR)], &mut found);
        } else if strong {
            let (p, _) = proposal.expect("strong needs one");
            self.fit_starts(source, target, depth, &rows, unmoved, &cfg, &[(p, "joint", FROM_COLOUR)], &mut found);
        }
        let settled = strong && found.first().is_some_and(|b| !doubtful(b) && !contradicts(b, &rows, proposal, &cfg));
        if !settled && only.is_none() {
            let mut starts: Vec<(Transform, &'static str, Schedule)> = Vec::with_capacity(3);
            if let Some((p, _)) = proposal.filter(|_| !strong) {
                starts.push((p, "joint", FROM_COLOUR));
            }
            for (pose, label) in expected.map(|e| (e, "joint-velocity")).into_iter().chain([(self.current_pose, "joint-current")]) {
                if starts.iter().all(|(s, ..)| apart(s, &pose, pivot, 0.2, 1.0)) {
                    starts.push((pose, label, FROM_MOTION));
                }
            }
            self.fit_starts(source, target, depth, &rows, unmoved, &cfg, &starts, &mut found);
        }

        // One cost for all: the same number of surface points and the same matches.
        let lambda = cfg.terms(&rows, &[]).lambda;
        let points = |found: &[Candidate]| found.iter().map(|c| c.fit.comparable).min().unwrap_or(0) as f64;
        let cost = |c: &Candidate, points: f64| points * c.fit.misfit_mm2 + lambda * rows.cost(&c.fit.geometry.pose, gate);
        let rank = |found: &mut Vec<Candidate>| {
            let n = points(found);
            found.sort_by(|a, b| cost(a, n).total_cmp(&cost(b, n)));
        };
        rank(&mut found);
        if let Some(best) = found.first().filter(|b| only.is_none() && doubtful(b)) {
            let weakest = jacobi6(&held_by(&best.fit, cfg.surface_floor, 1.0 / cfg.fit_weight)).1;
            let sides = [cfg.probe_mm, -cfg.probe_mm].map(|mm| {
                let y: [f64; 6] = std::array::from_fn(|a| mm * weakest[a][0]);
                (moved_about_centre(&best.fit.geometry.pose, source, unmoved, &y), "joint-challenge", CHALLENGE)
            });
            self.fit_starts(source, target, depth, &rows, unmoved, &cfg, &sides, &mut found);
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
        let margin = cfg.margin_matches * lambda * cfg.support_gate_px * cfg.support_gate_px;
        let contested = found[1..].iter().any(|r| apart(&r.fit.geometry.pose, &pose, pivot, cfg.same_deg, cfg.same_mm) && cost(r) - cost(best) < margin);
        let contradicted = strong && contradicts(best, &rows, proposal, &cfg);
        let mut decided = !contested && !contradicted && self.pinned(&best.fit, &rows, expected.as_ref(), pivot, &cfg);
        // No motion to check against, after a pause or a loss: a round part that was turned on
        // needs more matches than one picture may have. A second picture that strongly says the
        // same, within what the platter turns between two pictures, is taken as foreseen. Not on
        // matches that did not move: the still background agrees with itself for ever.
        let returning = self.joint_return && !decided && !contested && !contradicted && expected.is_none() && only.is_none();
        if returning && strong && !rests(&pose) && rows.support(&pose, gate).0 >= cfg.weak_proposal_inliers {
            let now = self.frame_time_ms;
            let agreed = self.joint.returning.zip(now).is_some_and(|((ms, before), now)| {
                now.saturating_sub(ms) <= STALE_POSE_MS && !apart(&before, &pose, pivot, cfg.return_deg, cfg.return_mm)
            });
            decided = agreed && self.pinned(&best.fit, &rows, Some(&pose), pivot, &cfg);
            self.joint.agreed = decided;
            self.joint.returning = now.map(|ms| (ms, pose));
        }
        // Undecided: of the fits that explain the frame as well as the best, the one that agrees
        // with the motion so far may be followed for a while.
        let followed = expected.filter(|_| !decided && !contradicted && self.joint.followed < cfg.follow_frames).and_then(|e| {
            found.iter().find(|c| cost(c) - cost(best) < margin && !apart(&e, &c.fit.geometry.pose, pivot, cfg.same_deg, cfg.same_mm))
        });
        let (verdict, best) = match followed {
            _ if decided => (JointVerdict::Decided, best),
            Some(c) => (JointVerdict::Followed, c),
            None => (JointVerdict::Dropped, best),
        };
        self.last_fit.verdict = Some(verdict);
        self.last_fit.joint = Some(best.fit.diag);
        self.last_fit.surface_hold = Some(surface_hold(&best.fit) as f32);
        self.last_fit.colour_disagreed = contradicted;
        let best_misfit = best.fit.misfit_mm2;
        let accepted = (best.fit.geometry, best.conflict, best.label, best_misfit);
        if verdict == JointVerdict::Decided {
            self.joint.surface = moved_points(source, unmoved);
        }
        self.colour_constraints = all;
        (verdict != JointVerdict::Dropped).then_some(accepted)
    }

    /// The surface points (scanner frame, with normals) of the last frame, without the still
    /// background, when the joint fit decided its pose or its shape held it
    /// ([`Tracker::set_shape_must_hold`]): the colour tracker reads the depths of its
    /// landmarks against the surface of two frames ([`crate::surface_between`]).
    pub fn decided_surface(&self) -> &[(Vec3, Vec3)] {
        &self.joint.surface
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
    ) -> Option<f64> {
        let cfg = self.config.joint_colour.clone();
        let all = self.colour_constraints.take();
        let unmoved = self.unmoved_points(source, depth);
        let rows = self.frame_rows(all.as_ref(), depth.filter(|_| unmoved.is_some()).map(|(now, k)| (now, k, centre(source))));
        let gate = cfg.support_gate_px as f32;
        let fit = align_joint(source, target, *pose, &[2.0], 1, Some(&cfg.fit_terms(&rows, &[cfg.support_gate_px], unmoved.as_deref(), 1)));
        let kept = rows.support(pose, gate).0;
        let strong = rows.proposal.map(|p| rows.support(&p, gate).0).filter(|&n| n >= cfg.weak_proposal_inliers);
        let pivot = centre(source);
        let ok = self.pinned(&fit, &rows, self.expected_pose(pivot).as_ref(), pivot, &cfg) && strong.is_none_or(|n| kept as f64 >= cfg.keep_share * n as f64);
        self.last_fit.verdict = Some(if ok { JointVerdict::Decided } else { JointVerdict::Dropped });
        self.last_fit.surface_hold = Some(surface_hold(&fit) as f32);
        if ok {
            self.joint.surface = moved_points(source, unmoved.as_deref());
        }
        self.colour_constraints = all;
        ok.then_some(fit.misfit_mm2)
    }

    /// [`Self::counted_rows`], with the colour pose that explains more of them as the proposal: the
    /// colour tracker's own or, where that is the still background's, the moved matches'.
    fn frame_rows(&self, all: Option<&ColourConstraints>, moved: Option<(&DepthMap, PinholeIntrinsics, Vec3)>) -> ColourConstraints {
        let mut rows = self.counted_rows(all, moved);
        let gate = self.config.joint_colour.support_gate_px as f32;
        if let Some(moving) = rows.moving {
            let (n, rms) = rows.support(&moving, gate);
            if n > rows.proposal.map_or(0, |p| rows.support(&p, gate).0) {
                (rows.proposal, rows.proposal_support, rows.proposal_rms_px) = (Some(moving), n, rms);
            }
        }
        rows
    }

    /// The colour rows that count. A feature that did not move in the image since its keyframe
    /// fits a still object and a static desk alike. Where the depth image shows that something
    /// moved (`moved`: it, its intrinsics and the frame's centre) it counts on a pixel that did;
    /// otherwise only when there are clearly more of them than the background has been giving,
    /// so that the object must be among them.
    fn counted_rows(&self, all: Option<&ColourConstraints>, moved: Option<(&DepthMap, PinholeIntrinsics, Vec3)>) -> ColourConstraints {
        let Some(c) = all else { return ColourConstraints::none() };
        let cfg = &self.config.joint_colour;
        let only = |counts: &dyn Fn(&crate::ColourObservation) -> bool| ColourConstraints { obs: c.obs.iter().filter(|o| counts(o)).copied().collect(), ..c.clone() };
        if let Some((now, k, then)) = moved.and_then(|(now, k, pivot)| Some((now, k, &self.reference(pivot, now)?.1))) {
            return only(&|o| !o.is_still() || o.sensor.is_some_and(|p| !unchanged(then, now, k, p, cfg.moved_mm)));
        }
        let still = c.obs.iter().filter(|o| o.is_still()).count();
        let object = still.saturating_sub(median(&self.joint.background));
        let usual = median(&self.joint.support) as f32 * cfg.still_share;
        if object as f32 >= usual.max(cfg.still_min as f32) {
            return c.clone();
        }
        only(&|o| !o.is_still())
    }

    /// The depth image what moved in `now` is seen against (see [`REFERENCE_DEG`]).
    fn reference(&self, pivot: Vec3, now: &DepthMap) -> Option<&(Transform, DepthMap)> {
        let far = |(pose, _): &&(Transform, DepthMap)| apart(pose, &self.current_pose, pivot, REFERENCE_DEG, REFERENCE_MM);
        self.joint.references.iter().rev().find(far).or(self.joint.references.front()).filter(|(_, then)| (then.width, then.height) == (now.width, now.height))
    }

    /// Per point whether its depth pixel shows the same as at an earlier keyframe; `None` when
    /// hardly any changed (or nothing is known), so that all points count alike.
    pub(crate) fn unmoved_points(&self, source: &[(Vec3, Vec3)], depth: Option<(&DepthMap, PinholeIntrinsics)>) -> Option<Vec<bool>> {
        let cfg = &self.config.joint_colour;
        let (now, k) = depth?;
        let (_, then) = self.reference(centre(source), now)?;
        let unmoved: Vec<bool> = source.iter().map(|(p, _)| unchanged(then, now, k, *p, cfg.moved_mm)).collect();
        let moved = unmoved.iter().filter(|u| !**u).count();
        (moved as f32 > cfg.moved_share * source.len() as f32).then_some(unmoved)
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
        if !self.joint_colour && !self.shape_must_hold {
            return;
        }
        if let Some((unmoved, target)) = self.unmoved_points(source, depth).zip(target) {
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
        for (fit, (_, label, _)) in fits.into_iter().zip(starts) {
            let g = &fit.geometry;
            let conflict = depth.map_or(0.0, |(d, k)| {
                self.visibility_conflict_of(&g.pose, d, k, |w| !then.is_some_and(|(pose, then)| background(pose, then, d, k, w, cfg.moved_mm)))
            });
            if fit.comparable > 0
                && g.inliers >= self.registration_limit
                && self.accepted(g.inlier_ratio, g.rmse_mm)
                && conflict <= self.config.max_visibility_conflict
                && self.imu_consistent(&g.pose)
                && !self.quick_jump(&g.pose)
            {
                out.push(Candidate { fit, conflict, label });
            }
        }
    }

    /// Whether the measurements hold the pose in every direction: moving the frame by
    /// `same_mm` in the direction they see least must cost more than the margin a rival is
    /// judged by.
    ///
    /// The matches count only for a pose that explains more of them than chance would
    /// ([`JointColourConfig::beyond_chance`]). On a round object just the spin is open, and of a few
    /// dozen wrong matches a handful always agree on some spin. Fewer do
    /// ([`JointColourConfig::still_min`]) where the motion measured on the last frames (`expected`)
    /// says about the same: chance would not.
    fn pinned(&self, fit: &JointResult, rows: &ColourConstraints, expected: Option<&Transform>, pivot: Vec3, cfg: &JointColourConfig) -> bool {
        let pose = &fit.geometry.pose;
        let support = rows.support(pose, cfg.support_gate_px as f32).0;
        let foreseen = expected.is_some_and(|e| !apart(e, pose, pivot, cfg.foreseen_deg, cfg.foreseen_mm));
        let backed = support >= cfg.still_min && (foreseen || support as f32 >= cfg.beyond_chance(rows.obs.len()));
        let weakest = if backed {
            jacobi6(&held_by(fit, cfg.surface_floor, 1.0 / cfg.fit_weight)).0[0]
        } else {
            // A surface that fits worse than its noise is at the wrong place, or says that much less.
            jacobi6(&held_by(fit, cfg.trusted_surface, 0.0)).0[0] * (cfg.sigma_geo_mm * cfg.sigma_geo_mm / fit.misfit_mm2.max(1e-9)).min(1.0)
        };
        let margin = cfg.margin_matches * cfg.terms(rows, &[]).lambda * cfg.support_gate_px * cfg.support_gate_px;
        weakest * (cfg.same_mm * cfg.same_mm) as f64 >= margin
    }

    /// Where the motion measured on the last decided frames puts this one: a start, and what an
    /// undecided pose is checked against.
    fn expected_pose(&self, pivot: Vec3) -> Option<Transform> {
        let (last_ms, last) = self.joint.last?;
        let (step, step_ms) = self.joint.step?;
        let since = self.frame_time_ms?.checked_sub(last_ms)?;
        // A step that spans a loss says nothing about how the platter turns now.
        let valid = if step_ms > STALE_POSE_MS { STALE_POSE_MS } else { STALE_POSE_MS.max(3 * step_ms) };
        if since > valid || step_ms == 0 {
            return None;
        }
        let steps = since as f32 / step_ms as f32;
        let mut pose = last;
        for _ in 0..steps as usize {
            pose = compose(&step, &pose);
        }
        // The rest of a step, about the frame's centre.
        let rest = steps.fract();
        let centre = pose.transform_point3(pivot);
        let rotation = (Quat::IDENTITY.slerp(step.rotation, rest) * pose.rotation).normalize();
        let centre = centre.lerp(step.transform_point3(centre), rest);
        Some(Transform::from_rotation_translation(rotation, centre - rotation * pivot))
    }

    /// Only after registration, slide and turn checks have all accepted this pose.
    pub(super) fn commit_joint(&mut self, pose: Transform, misfit_mm2: f64) {
        if self.last_fit.verdict == Some(JointVerdict::Followed) {
            self.joint.followed += 1;
            return;
        }
        let gate = self.config.joint_colour.support_gate_px as f32;
        if let Some(c) = self.colour_constraints.as_ref() {
            let background = c.obs.iter().filter(|o| o.is_still() && c.residual_px(&pose, o).is_none_or(|r| r.length() > gate)).count();
            remember(&mut self.joint.background, background);
            remember(&mut self.joint.support, c.support(&pose, gate).0);
        }
        remember(&mut self.joint.misfit, (misfit_mm2 * 1e3).round() as usize);
        if let Some(hold) = self.last_fit.surface_hold {
            if self.joint.hold.len() == HOLD_HISTORY {
                self.joint.hold.pop_front();
            }
            self.joint.hold.push_back((hold * 1e5).round() as usize);
        }
        self.joint.returning = None;
        let now = self.frame_time_ms;
        self.joint.step = now.zip(self.joint.last).and_then(|(now, (then, last))| {
            let ms = now.checked_sub(then).filter(|&ms| ms > 0)?;
            Some((compose(&pose, &last.inverse()), ms))
        });
        self.joint.last = now.map(|ms| (ms, pose));
        self.joint.followed = 0;
    }

    /// Whether the shape of the part, as the pictures placed by colour have shown it so far, holds
    /// its turn without any print: a game controller does, a jar does not. `false` until enough
    /// pictures have told.
    pub fn shape_holds(&self) -> bool {
        // After a Pause the history is not yet cleared ([`Tracker::set_frame_context`] does that).
        self.pause_from.is_none()
            && median(&self.joint.hold) as f64 * 1e-5 >= self.config.joint_colour.holding_share
            && self.joint.returned.len() >= RETURN_TRIES
            && median(&self.joint.returned) <= RETURN_LEFT
    }

    /// Whether shape alone finds the way back to `pose`, which colour just decided, from where the
    /// part stood a few degrees earlier. The information of [`surface_hold`] also counts noise: a
    /// round part measured roughly seems to hold its turn, but a fit stays where it starts.
    pub(crate) fn try_shape_return(&mut self, target: &PlaneTarget, pose: &Transform) {
        self.joint.since_return += 1;
        if self.joint.since_return < RETURN_EVERY {
            return;
        }
        let pivot = centre(&self.joint.surface);
        let far = |(at, _): &&(Transform, DepthMap)| apart(at, pose, pivot, REFERENCE_DEG, REFERENCE_MM);
        let Some(&(from, _)) = self.joint.references.iter().rev().find(far) else { return };
        let cfg = &self.config.joint_colour;
        let none = ColourConstraints::none();
        let gates = [cfg.support_gate_px];
        let terms = cfg.fit_terms(&none, &gates, None, 1);
        let _cost = scancraft_core::prof::span("cg.shape_return");
        let fit = align_joint(&self.joint.surface, target, from, CHALLENGE.gates_mm, self.config.iterations_per_gate, Some(&terms));
        // How far apart two poses put the frame: 1 degree counts like 1 mm.
        let way = |a: &Transform, b: &Transform| {
            let (deg, mm) = crate::pivot_diff(a, b, pivot);
            deg + mm
        };
        let left = way(&fit.geometry.pose, pose) / way(&from, pose).max(1e-3);
        remember(&mut self.joint.returned, (left.min(10.0) * 1e3) as usize);
        log::trace!("shape return: {left:.3} of the way left");
        self.joint.since_return = 0;
    }

    /// Whether the colour matches of what moved bring a lost pass back at `pose`: more of them than
    /// chance would support (fewer do where the measured motion says the same), or two pictures
    /// that agreed. A shaped surface alone fits on several sides of a box, and a handful of wrong
    /// matches agrees with any of them.
    pub(crate) fn colour_supports(&self, source: &[(Vec3, Vec3)], depth: Option<(&DepthMap, PinholeIntrinsics)>, pose: &Transform) -> bool {
        let cfg = &self.config.joint_colour;
        let unmoved = self.unmoved_points(source, depth);
        let pivot = centre(source);
        let rows = self.frame_rows(self.colour_constraints.as_ref(), depth.filter(|_| unmoved.is_some()).map(|(now, k)| (now, k, pivot)));
        let support = rows.support(pose, cfg.support_gate_px as f32).0;
        let foreseen = self.expected_pose(pivot).is_some_and(|e| !apart(&e, pose, pivot, cfg.foreseen_deg, cfg.foreseen_mm));
        self.joint.agreed || support >= cfg.still_min && (foreseen || support as f32 >= cfg.beyond_chance(rows.obs.len()))
    }

    /// Whether the surface of this one frame, its `source` points without the still background,
    /// holds it at `pose`, a pose found by shape alone.
    pub(crate) fn shape_holds_at(&mut self, source: &[(Vec3, Vec3)], target: &PlaneTarget, pose: &Transform) -> bool {
        let hold = self.surface_hold_at(source, target, pose);
        let holds = hold >= self.config.joint_colour.holds_now;
        self.last_fit.surface_hold = Some(hold as f32);
        if holds {
            self.joint.surface = source.to_vec();
        }
        holds
    }

    /// Also used to check a proposed Feature return without changing the last fit.
    pub(crate) fn surface_hold_at(&self, source: &[(Vec3, Vec3)], target: &PlaneTarget, pose: &Transform) -> f64 {
        let cfg = &self.config.joint_colour;
        let none = ColourConstraints::none();
        surface_hold(&align_joint(source, target, *pose, &[2.0], 1, Some(&cfg.fit_terms(&none, &[cfg.support_gate_px], None, 1))))
    }

    /// [`Tracker::visibility_conflict_of`] without the still background: the model holds that of the
    /// first frames, which would turn with the object and hide it.
    pub(crate) fn moved_conflict(&self, pose: &Transform, depth: &DepthMap, k: PinholeIntrinsics) -> f32 {
        let then = self.reference(centre(&self.joint.surface), depth);
        let mm = self.config.joint_colour.moved_mm;
        self.visibility_conflict_of(pose, depth, k, |w| !then.is_some_and(|(at, then)| background(at, then, depth, k, w, mm)))
    }

    /// Mask both sides of the comparison. A still depth pixel must neither
    /// contradict a moving point nor increase the count of agreeing points.
    pub(super) fn return_conflict(&self, pose: &Transform, depth: &DepthMap, k: PinholeIntrinsics, limit: Option<&crate::StillLimit>, exclude_unchanged: bool) -> f32 {
        let then = self.reference(centre(&self.joint.surface), depth);
        let mm = self.config.joint_colour.moved_mm;
        // A still thing can have entered the model at many earlier poses,
        // outside the joint fit's short depth history. If two retained views
        // near the proposed pose already saw through a model point, it was
        // not part of the kept surface there. Use recorded free space only.
        let mut views = Vec::new();
        if self.turn_history.is_some() {
            for frame in self.keyframes.iter().filter(|f| f.keyframe && !f.discarded) {
                let Some(view) = &frame.view else { continue };
                let distance = frame.pose.translation.distance(pose.translation) + 200. * frame.pose.rotation.angle_between(pose.rotation);
                views.push((distance, frame.pose.inverse(), view));
            }
            views.sort_by(|a,b| a.0.total_cmp(&b.0));
            views.truncate(6);
        }
        let kept = |w| {
            !then.is_some_and(|(at, then)| background(at, then, depth, k, w, mm))
                && views.iter().filter(|(_, inv, view)| view.sees_through(inv.transform_point3(w), 8.)).nth(1).is_none()
        };
        let measured = |w, p| limit.is_none_or(|l| l.keeps(w)) && !(exclude_unchanged && then.is_some_and(|(_, then)| unchanged(then, depth, k, p, mm)));
        self.visibility_on(pose, depth, k, kept, measured)
    }

    /// The first frame of a pass defines the map: its pose is right by definition, and the
    /// measured motion starts from it.
    pub(crate) fn start_joint_history(&mut self, pose: Transform, source: &[(Vec3, Vec3)]) {
        self.last_fit.verdict = self.joint_colour.then_some(JointVerdict::Decided);
        self.joint = JointHistory { last: self.frame_time_ms.map(|ms| (ms, pose)), surface: source.to_vec(), ..JointHistory::default() };
    }
}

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

/// The information the moved surface has in the direction it sees least, as a share of the best-seen
/// direction's: about 0 for a round or flat part.
fn surface_hold(fit: &JointResult) -> f64 {
    let values = jacobi6(&fit.surface_info).0;
    if values[5] > 0.0 { (values[0] / values[5]).max(0.0) } else { 0.0 }
}

pub(crate) fn moved_points(source: &[(Vec3, Vec3)], unmoved: Option<&[bool]>) -> Vec<(Vec3, Vec3)> {
    source.iter().enumerate().filter(|(i, _)| unmoved.is_none_or(|u| !u[*i])).map(|(_, p)| *p).collect()
}

fn centre(points: &[(Vec3, Vec3)]) -> Vec3 {
    points.iter().map(|(p, _)| *p).sum::<Vec3>() / points.len().max(1) as f32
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
    p.y > 1.0 && depth_at(then, k, p).is_some_and(|d| (d - p.y).abs() <= 4.0) && unchanged(then, now, k, p, mm)
}

/// The depth (mm) `map` shows where the sensor-frame point `p` projects.
fn depth_at(map: &DepthMap, k: PinholeIntrinsics, p: Vec3) -> Option<f32> {
    let (u, v) = ((k.fx * p.x / p.y + k.cx).round(), (k.fy * -p.z / p.y + k.cy).round());
    let inside = u >= 0.0 && v >= 0.0 && u < map.width as f32 && v < map.height as f32;
    let raw = inside.then(|| map.data[v as usize * map.width as usize + u as usize])?;
    (raw != 0).then_some(raw as f32 * map.scale_mm)
}

fn apart(a: &Transform, b: &Transform, pivot: Vec3, deg: f32, mm: f32) -> bool {
    let (d, m) = pivot_diff(a, b, pivot);
    d > deg || m > mm
}

/// Whether the pose gives up too many of the matches the proposal explains.
fn contradicts(c: &Candidate, rows: &ColourConstraints, proposal: Option<(Transform, usize)>, cfg: &JointColourConfig) -> bool {
    proposal.is_some_and(|(_, n)| (rows.support(&c.fit.geometry.pose, cfg.support_gate_px as f32).0 as f64) < cfg.keep_share * n as f64)
}
