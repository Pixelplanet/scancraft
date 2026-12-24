//! Truth metrics for the colour-geometry scenes (section 3.3 of the plan in
//! `docs/reports/2026-12-21-colour-geometry-s1.md`): turn ratio about the truth's turn axis,
//! the colour share, relative pose errors, fused-wrong frames, drift per revolution, and the
//! per-frame diagnostics (fit start, colour kind, accept event, timings).
//!
//! All pose comparisons about the turn use the signed angle about the turn axis
//! (`theta_deg`), never the world-origin translation.

use glam::{Quat, Vec3};
use scancraft_core::Transform;
use scancraft_slam::HintKind;
use std::collections::BTreeMap;

/// One processed frame of a scene run.
#[derive(Debug, Clone, Copy)]
pub struct FrameRec {
    /// The simulator's frame index (from 1).
    pub index: u64,
    /// The pipeline produced no geometry for this frame.
    pub skipped: bool,
    /// The tracker lost this frame.
    pub lost: bool,
    /// The final pose (status pose, or the tracker's current pose when lost).
    pub est: Transform,
    /// The simulator's ground truth (sensor in the scanned frame).
    pub truth: Transform,
    /// The colour proposal, when the estimator made one.
    pub proposal: Option<Transform>,
    /// How the proposal was handed over (Fixed / Prior), or withheld.
    pub kind: Option<HintKind>,
    pub withheld: bool,
    /// All deduplicated colour matches of the frame's estimate (0 without an estimate).
    pub matches: u32,
    pub inliers: u32,
    /// The frame became a tracker keyframe (was fused).
    pub keyframe: bool,
    pub conflict: f32,
    /// The accepted fit's start label (slam `last_fit`).
    pub fit_start: Option<&'static str>,
    /// A legacy fit was accepted although the frame's colour observations disagree with its
    /// pose (slam `FitDiag::colour_disagreed`, stage S4 diagnostics).
    pub colour_disagreed: bool,
    /// What the evidence of the frame said (`None`: joint fit not armed).
    pub verdict: Option<scancraft_slam::JointVerdict>,
    /// What the colour tracker's accept did with the final pose.
    pub accept: scancraft_color::AcceptKind,
    /// Pivot distance between the final pose and the colour proposal (NaN without one).
    pub dev_deg: f32,
    pub dev_mm: f32,
    pub color_ms: Option<f32>,
    /// Wall ms of the pose estimation span (`pl.pose`) and of registration (`slam.register`).
    pub pose_ms: f32,
    pub register_ms: f32,
}

impl FrameRec {
    pub fn tracked(&self) -> bool {
        !self.skipped && !self.lost
    }
}

/// The signed angle of `q` about `axis`, degrees: `2*atan2(q.xyz . axis, q.w)`.
/// The sign is canonicalised (`w >= 0`): q and -q are the same rotation, and a tracker pose
/// sequence flips between them arbitrarily — without this the per-frame angles cancel.
pub fn theta_deg(q: Quat, axis: Vec3) -> f32 {
    let q = q.normalize();
    let q = if q.w < 0.0 { -q } else { q };
    2.0 * Vec3::new(q.x, q.y, q.z).dot(axis).atan2(q.w).to_degrees()
}

/// The relative rotation `a^-1 b` (sensor frame at `a` <- sensor frame at `b`).
pub fn rel_rotation(a: &Transform, b: &Transform) -> Quat {
    (a.rotation.inverse() * b.rotation).normalize()
}

/// The relative pose `a^-1 b`.
pub fn rel_pose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation(rel_rotation(a, b), a.rotation.inverse() * (b.translation - a.translation))
}

/// Composes `a` after `b` (world <- a <- b).
pub fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

/// All metrics of one scene run (section 3.3 of the plan).
#[derive(Debug, Clone, Default)]
pub struct Metrics {
    pub tracked: usize,
    pub lost: usize,
    pub skipped: usize,
    /// The truth's total absolute turn about the axis over all consecutive tracked pairs, deg
    /// (normalises counters per 10 deg of turn).
    pub truth_turn_deg: f32,
    /// Final poses' turn about the truth axis over the truth's turn (tracked frames after 20).
    pub turn_ratio: f32,
    /// The colour proposals' own turn ratio (frames with a proposal).
    pub proposal_turn_ratio: f32,
    /// The share of the colour correction the final pose keeps: sum of the final steps over
    /// sum of the proposal's corrections from the previous final pose (both about the axis).
    /// (The plan's section 3.3 names the numerator and denominator the other way round; this
    /// direction matches the measured basis — C2 keeps 0.50 — and the defect threshold.)
    pub colour_share: f32,
    pub max_rot_err_deg: f32,
    pub max_trans_err_mm: f32,
    /// Keyframe (fused) frames whose relative error exceeds 2.5 deg or 8 mm.
    pub fused_wrong: usize,
    /// Worst drift over one truth revolution (pairs whose truth turn is 360 +- 2 deg in
    /// absolute value — the turn can be negative), deg.
    pub drift_deg_per_rev: f32,
    pub rev_pairs: usize,
    pub max_conflict: f32,
    pub fit_start: BTreeMap<String, usize>,
    pub accept_kind: BTreeMap<String, usize>,
    pub prior: usize,
    pub fixed: usize,
    pub withheld: usize,
    pub median_inliers: f32,
    pub median_pose_ms: f32,
    pub median_register_ms: f32,
    pub median_color_ms: f32,
    /// Frames whose legacy fit was accepted against disagreeing colour observations.
    pub colour_disagreed: usize,
    /// Frames followed without fusing / dropped by the joint fit.
    pub followed: usize,
    pub dropped: usize,
}

fn median(mut v: Vec<f32>) -> f32 {
    if v.is_empty() {
        return f32::NAN;
    }
    v.sort_by(f32::total_cmp);
    v[v.len() / 2]
}

/// Computes the metrics of a run. `frames` must be in frame order.
pub fn compute(frames: &[FrameRec]) -> Metrics {
    let mut m = Metrics::default();
    let tracked: Vec<&FrameRec> = frames.iter().filter(|f| f.tracked()).collect();
    m.tracked = tracked.len();
    m.lost = frames.iter().filter(|f| f.lost).count();
    m.skipped = frames.iter().filter(|f| f.skipped).count();
    let Some(first) = tracked.first() else {
        return m;
    };
    // The turn axis in the frame-0 sensor frame: the truth's turntable z.
    let axis = first.truth.rotation.inverse() * Vec3::Z;
    let est0 = first.est;
    let truth0 = first.truth;

    // Relative errors against the first tracked frame.
    for f in &tracked {
        let want = rel_pose(&truth0, &f.truth);
        let got = rel_pose(&est0, &f.est);
        let err = compose(&got.inverse(), &want);
        m.max_rot_err_deg = m.max_rot_err_deg.max(err.rotation.angle_between(Quat::IDENTITY).to_degrees());
        m.max_trans_err_mm = m.max_trans_err_mm.max(err.translation.length());
        if f.keyframe && (err.rotation.angle_between(Quat::IDENTITY).to_degrees() > 2.5 || err.translation.length() > 8.0) {
            m.fused_wrong += 1;
        }
        m.max_conflict = m.max_conflict.max(f.conflict);
        *m.fit_start.entry(f.fit_start.unwrap_or("none").to_string()).or_insert(0) += 1;
        m.followed += matches!(f.verdict, Some(scancraft_slam::JointVerdict::Followed | scancraft_slam::JointVerdict::Tentative)) as usize;
        m.dropped += (f.verdict == Some(scancraft_slam::JointVerdict::Dropped)) as usize;
        if f.colour_disagreed {
            m.colour_disagreed += 1;
        }
        *m.accept_kind.entry(format!("{:?}", f.accept)).or_insert(0) += 1;
        match f.kind {
            Some(HintKind::Prior) => m.prior += 1,
            Some(HintKind::Fixed) => m.fixed += 1,
            None => {}
        }
        if f.withheld {
            m.withheld += 1;
        }
    }
    m.median_inliers = median(tracked.iter().map(|f| f.inliers as f32).collect());
    m.median_pose_ms = median(tracked.iter().map(|f| f.pose_ms).collect());
    m.median_register_ms = median(tracked.iter().map(|f| f.register_ms).collect());
    m.median_color_ms = median(tracked.iter().filter_map(|f| f.color_ms).collect());

    // Turn ratio over consecutive tracked frames after frame 20.
    let mut est_turn = 0.0f32;
    let mut truth_turn = 0.0f32;
    let mut prop_turn = 0.0f32;
    let mut prop_truth_turn = 0.0f32;
    let mut share_final = 0.0f32;
    let mut share_colour = 0.0f32;
    for w in frames.windows(2) {
        let (a, b) = (&w[0], &w[1]);
        if !a.tracked() || !b.tracked() {
            continue;
        }
        m.truth_turn_deg += theta_deg(rel_rotation(&a.truth, &b.truth), axis).abs();
        if b.index <= 20 {
            continue;
        }
        est_turn += theta_deg(rel_rotation(&a.est, &b.est), axis);
        truth_turn += theta_deg(rel_rotation(&a.truth, &b.truth), axis);
        if let (Some(pa), Some(pb)) = (a.proposal, b.proposal) {
            prop_turn += theta_deg(rel_rotation(&pa, &pb), axis);
            prop_truth_turn += theta_deg(rel_rotation(&a.truth, &b.truth), axis);
            // The colour share: the final step over the proposal's correction from the
            // previous final pose (both about the axis).
            share_final += theta_deg(rel_rotation(&a.est, &b.est), axis);
            share_colour += theta_deg(rel_rotation(&a.est, &pb), axis);
        }
    }
    if truth_turn.abs() > 1e-6 {
        m.turn_ratio = est_turn / truth_turn;
    }
    if prop_truth_turn.abs() > 1e-6 {
        m.proposal_turn_ratio = prop_turn / prop_truth_turn;
    }
    if share_colour.abs() > 1e-6 {
        m.colour_share = share_final / share_colour;
    }

    // Drift per revolution: pairs whose truth turn is 360 +- 2 deg in absolute value (the
    // sensor-in-turntable-frame turn of these scenes is negative, so the signed test never
    // fired — review finding F2). The turn of a pair is the sum of the per-frame steps (each
    // small, so the sign canonicalisation cannot wrap it); prefix sums keep the O(n^2) pair
    // scan cheap.
    let n = tracked.len();
    let mut truth_prefix = vec![0.0f32; n + 1];
    for k in 1..n {
        truth_prefix[k] = truth_prefix[k - 1] + theta_deg(rel_rotation(&tracked[k - 1].truth, &tracked[k].truth), axis);
    }
    for i in 0..n {
        for j in (i + 1)..n {
            let turn = truth_prefix[j] - truth_prefix[i];
            if (turn.abs() - 360.0).abs() <= 2.0 {
                let est_rel = rel_pose(&tracked[i].est, &tracked[j].est);
                let truth_rel = rel_pose(&tracked[i].truth, &tracked[j].truth);
                let drift = compose(&est_rel, &truth_rel.inverse());
                m.drift_deg_per_rev = m.drift_deg_per_rev.max(drift.rotation.angle_between(Quat::IDENTITY).to_degrees());
                m.rev_pairs += 1;
            }
        }
    }
    m
}

impl Metrics {
    /// One line per scene for the report.
    pub fn report(&self, name: &str) -> String {
        format!(
            "{name}: tracked {} lost {} skipped {} | turn ratio {:.3} (proposals {:.3}) colour share {:.3} | max err {:.2} deg / {:.2} mm | fused_wrong {} | drift {:.2} deg/rev over {} pairs | max conflict {:.3} | Prior {} Fixed {} withheld {} | median inliers {:.0} | ms pose {:.2} register {:.2} color {:.2} | truth turn {:.0} deg",
            self.tracked,
            self.lost,
            self.skipped,
            self.turn_ratio,
            self.proposal_turn_ratio,
            self.colour_share,
            self.max_rot_err_deg,
            self.max_trans_err_mm,
            self.fused_wrong,
            self.drift_deg_per_rev,
            self.rev_pairs,
            self.max_conflict,
            self.prior,
            self.fixed,
            self.withheld,
            self.median_inliers,
            self.median_pose_ms,
            self.median_register_ms,
            self.median_color_ms,
            self.truth_turn_deg
        )
    }

    /// The fit-start histogram as `label=count` pairs.
    pub fn fit_start_str(&self) -> String {
        self.fit_start.iter().map(|(k, v)| format!("{k}={v}")).collect::<Vec<_>>().join(" ")
    }

    /// The accept-kind histogram as `label=count` pairs.
    pub fn accept_kind_str(&self) -> String {
        self.accept_kind.iter().map(|(k, v)| format!("{k}={v}")).collect::<Vec<_>>().join(" ")
    }
}

/// The owner's live object-error metric (stage-2 brief): per frame, the mean distance of points
/// on the object from where they should stay in the world, and the single-frame step of that
/// error. The points are given in the truth (turntable) frame; the estimate is aligned to the
/// truth at the first tracked frame, so a constant offset between the two world frames cancels
/// and only drift and jumps show. Steps are taken over consecutive tracked frames only (a lost
/// or skipped frame breaks the chain).
#[derive(Debug, Clone, Copy, Default)]
pub struct ObjectErrorMetrics {
    pub median_mm: f32,
    pub p90_mm: f32,
    pub max_mm: f32,
    /// The largest single-frame step of the object error, and the frame it lands on.
    pub max_step_mm: f32,
    pub max_step_frame: u64,
}

pub fn object_errors(frames: &[FrameRec], points: &[[f32; 3]]) -> ObjectErrorMetrics {
    let tracked: Vec<&FrameRec> = frames.iter().filter(|f| f.tracked()).collect();
    let mut out = ObjectErrorMetrics::default();
    if tracked.len() < 2 || points.is_empty() {
        return out;
    }
    let est0 = tracked[0].est;
    let truth0 = tracked[0].truth;
    // D: truth world -> estimate world at the anchor frame; F_t below is the estimate-world
    // error map at frame t (identity at the anchor, identity throughout for perfect tracking).
    let d = compose(&est0, &truth0.inverse());
    let d_inv = compose(&truth0, &est0.inverse());
    let q: Vec<Vec3> = points.iter().map(|p| d.transform_point3(Vec3::new(p[0], p[1], p[2]))).collect();
    let n = q.len() as f32;
    let mut errs = Vec::with_capacity(tracked.len());
    let mut prev: Option<(u64, Transform)> = None;
    for f in &tracked {
        let ft = compose(&compose(&f.est, &f.truth.inverse()), &d_inv);
        let e = q.iter().map(|p| ft.transform_point3(*p).distance(*p)).sum::<f32>() / n;
        errs.push(e);
        out.max_mm = out.max_mm.max(e);
        if let Some((prev_index, pf)) = prev {
            if f.index == prev_index + 1 {
                let s = q.iter().map(|p| ft.transform_point3(*p).distance(pf.transform_point3(*p))).sum::<f32>() / n;
                if s > out.max_step_mm {
                    out.max_step_mm = s;
                    out.max_step_frame = f.index;
                }
            }
        }
        prev = Some((f.index, ft));
    }
    errs.sort_by(f32::total_cmp);
    out.median_mm = errs[errs.len() / 2];
    out.p90_mm = errs[((errs.len() - 1) as f32 * 0.9).round() as usize];
    out
}

/// Runs of consecutive tracked frames whose colour match count lies in `lo..=hi` (the brief's
/// weak-texture band): `(first frame index, length)` pairs.
pub fn match_runs(frames: &[FrameRec], lo: u32, hi: u32) -> Vec<(u64, usize)> {
    let mut runs = Vec::new();
    let mut start: Option<u64> = None;
    let mut len = 0usize;
    let mut prev_index = 0u64;
    for f in frames.iter().filter(|f| f.tracked()) {
        let in_band = f.matches >= lo && f.matches <= hi;
        if in_band && start.is_some() && f.index == prev_index + 1 {
            len += 1;
        } else if in_band {
            if let Some(s) = start {
                runs.push((s, len));
            }
            start = Some(f.index);
            len = 1;
        } else if let Some(s) = start {
            runs.push((s, len));
            start = None;
            len = 0;
        }
        prev_index = f.index;
    }
    if let Some(s) = start {
        runs.push((s, len));
    }
    runs
}
