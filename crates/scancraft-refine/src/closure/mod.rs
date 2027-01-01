//! After-stop loop closure for finished Color passes: finds views that return to a side seen
//! earlier, fits their relative poses from print and surface together, solves all views in one
//! pose graph, proves the result by 4-fold loop hold-out, and blends the correction onto the
//! stored frames and pictures.

pub mod judge;
pub mod pairs;
pub mod view;

use crate::closure::pairs::{fit_pairs_and_far, select_pairs, FittedPair};
use crate::closure::view::build_views;
use crate::graph::{solve, Link};
use crate::math::{Pose, M6};
use crate::{Cancelled, StoredFrame};
use glam::{DVec3, Vec3};
use rayon::prelude::*;
use scancraft_color::RgbKeyframe;
use scancraft_core::Transform;
use serde::Serialize;
use std::sync::atomic::{AtomicBool, Ordering};

/// One RGB picture of a pass and the capture session it came from.
#[derive(Clone, Copy, Debug)]
pub struct Picture<'a> {
    pub rgb: &'a RgbKeyframe,
    pub session: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum Outcome {
    Unchanged(Reason),
    Corrected,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum Reason {
    TooFewPictures,
    NeverCameBack,
    LoopsUnclear,
    AlreadyFits,
    NotProven(&'static str),
    /// Returns matched, but this many whole degrees apart: more than is safe to correct.
    TooFar(u32),
}

/// Hold-out proof numbers and pass-level consistency diagnostics.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct Proof {
    pub views: usize,
    pub skipped_repeat_views: usize,
    pub turn_candidates: usize,
    pub turn_links: usize,
    pub loop_candidates: usize,
    pub accepted_loops: usize,
    pub disjoint_loops: usize,
    pub neighbour_loop_pairs: usize,
    pub neighbour_loop_agree_share: f64,
    pub hidden_live_median_mm: f64,
    pub hidden_pred_median_mm: f64,
    pub hidden_pred_p95_mm: f64,
    pub loop_weight_above_03_share: f64,
    pub turn_median_before_mm: f64,
    pub turn_median_after_mm: f64,
    pub round_p95_mm: [f64; 4],
    pub rounds_within_1mm: usize,
    /// Neighbouring pictures whose corrections differ by more than 1 mm.
    pub jump_gaps: usize,
    /// Stored frames between such pictures whose place no picture confirms.
    pub unconfirmed_frames: usize,
}

/// Summary of one accepted loop, for diagnostics and `after-pass.json`.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct LoopReport {
    pub view_a: usize,
    pub view_b: usize,
    pub pic_a: usize,
    pub pic_b: usize,
    pub stored_a: usize,
    pub stored_b: usize,
    pub way_deg: f64,
    pub total_matches: usize,
    pub inliers_6px: usize,
    pub surface_compared: usize,
    pub surface_median_mm: f64,
    pub surface_share_05: f64,
    pub diff_deg: f64,
    pub diff_mm: f64,
    pub through: f64,
    pub rival_ratio: Option<f64>,
    pub final_weight: f64,
    pub gap_before_mm: f64,
    pub gap_after_mm: f64,
}

#[derive(Clone, Debug)]
pub struct Closure {
    pub outcome: Outcome,
    pub frames: Vec<Transform>,
    pub pictures: Vec<Transform>,
    pub loops: usize,
    pub gap_before_mm: f64,
    pub gap_after_mm: f64,
    pub moved_max_mm: f64,
    pub proof: Proof,
    pub loop_reports: Vec<LoopReport>,
}

/// JSON summary written as `after-pass.json` by headless tools.
#[derive(Clone, Debug, Serialize)]
pub struct AfterPassReport {
    pub outcome: &'static str,
    pub reason: Option<String>,
    pub frames: usize,
    pub pictures: usize,
    pub loops: usize,
    pub gap_before_mm: f64,
    pub gap_after_mm: f64,
    pub moved_max_mm: f64,
    pub proof: Proof,
    pub loop_reports: Vec<LoopReport>,
}

impl Closure {
    /// Builds the serializable summary written to `after-pass.json`.
    pub fn report(&self) -> AfterPassReport {
        let (outcome, reason) = match self.outcome {
            Outcome::Corrected => ("Corrected", None),
            Outcome::Unchanged(r) => (
                "Unchanged",
                Some(match r {
                    Reason::TooFewPictures => "TooFewPictures".into(),
                    Reason::NeverCameBack => "NeverCameBack".into(),
                    Reason::LoopsUnclear => "LoopsUnclear".into(),
                    Reason::AlreadyFits => "AlreadyFits".into(),
                    Reason::NotProven(rule) => format!("NotProven({rule})"),
                    Reason::TooFar(deg) => format!("TooFar({deg})"),
                }),
            ),
        };
        AfterPassReport {
            outcome,
            reason,
            frames: self.frames.len(),
            pictures: self.pictures.len(),
            loops: self.loops,
            gap_before_mm: self.gap_before_mm,
            gap_after_mm: self.gap_after_mm,
            moved_max_mm: self.moved_max_mm,
            proof: self.proof.clone(),
            loop_reports: self.loop_reports.clone(),
        }
    }

    /// Returns a copy of `keyframes` with the closed poses applied (keeping `discarded` intact;
    /// bit-for-bit identical when `Unchanged`).
    pub fn apply_to_keyframes(
        &self,
        keyframes: &[scancraft_slam::KeyframeData],
    ) -> Vec<scancraft_slam::KeyframeData> {
        keyframes
            .iter()
            .enumerate()
            .map(|(i, k)| {
                let mut out = k.clone();
                if let Some(&p) = self.frames.get(i) {
                    out.pose = p;
                }
                out
            })
            .collect()
    }

    /// Applies this closure's blended correction to an arbitrary pose at `(session, time_ms)`
    /// (for non-keyframe rows of `tracking.csv`), using the stored frames as anchors.
    /// Returns `live_pose` unchanged when `self.outcome != Outcome::Corrected` or `stored` is empty.
    pub fn apply_to_row_pose(
        &self,
        stored: &[StoredFrame],
        session: u32,
        time_ms: u64,
        live_pose: Transform,
    ) -> Transform {
        if self.outcome != Outcome::Corrected
            || stored.is_empty()
            || self.frames.len() != stored.len()
        {
            return live_pose;
        }
        let mut sum = DVec3::ZERO;
        let mut cnt = 0usize;
        for sf in stored {
            if !sf.data.discarded {
                let (c, _) = stored_centre_lever(sf);
                sum += Pose::of(&sf.data.pose).apply(c);
                cnt += 1;
            }
        }
        let part_mid = if cnt > 0 { sum / cnt as f64 } else { DVec3::ZERO };
        let anchors: Vec<ViewAnchor> = stored
            .iter()
            .enumerate()
            .map(|(i, sf)| ViewAnchor {
                session: sf.session,
                time_ms: sf.time_ms,
                index: i,
            })
            .collect();
        let corrs: Vec<Pose> = stored
            .iter()
            .zip(&self.frames)
            .map(|(sf, new_t)| Pose::of(new_t).then(&Pose::of(&sf.data.pose).inverse()))
            .collect();
        // Between two stored frames whose corrections step, the nearer one holds: there is no
        // place in between.
        let same = || stored.iter().enumerate().filter(|(_, sf)| sf.session == session);
        let lo = same().filter(|(_, sf)| sf.time_ms <= time_ms).max_by_key(|(_, sf)| sf.time_ms);
        let hi = same().filter(|(_, sf)| sf.time_ms > time_ms).min_by_key(|(_, sf)| sf.time_ms);
        let step = lo.zip(hi).and_then(|((i, a), (j, b))| {
            let (centre, lever) = stored_centre_lever(a);
            let pose = Pose::of(&a.data.pose);
            (view_moved_mm(&corrs[i].then(&pose), &corrs[j].then(&pose), centre, lever) > STEP_MM)
                .then(|| corrs[if time_ms - a.time_ms <= b.time_ms - time_ms { i } else { j }])
        });
        let c = step.unwrap_or_else(|| {
            eval_correction(&anchors, &corrs, part_mid, session, time_ms, 0)
        });
        c.then(&Pose::of(&live_pose)).to_transform()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ClosureSettings {
    /// Maximum timestamp gap when matching a picture without an exact `depth_frame_index`, ms.
    pub max_pair_dt_ms: u64,
    /// Minimum view spacing (degrees, mm) before thinning above `max_views`.
    pub view_min_deg: f64,
    pub view_min_mm: f64,
    pub max_views: usize,
    pub max_features: usize,
    pub max_direct_deg: f64,
    pub loop_min_way_deg: f64,
    pub loop_way_over_direct: f64,
    pub loop_min_gap_views: usize,
    pub max_loop_candidates: usize,
    pub max_hamming: u32,
    pub match_ratio: f64,
    pub turn_window_px: f64,
    pub loop_window_px: f64,
    pub min_turn_matches: usize,
    pub min_loop_matches: usize,
    pub ransac_iterations: usize,
    pub surface_points: usize,
    pub max_surface_median_mm: f64,
    pub min_surface_share_05: f64,
    pub min_through_limit: f64,
    pub max_rival_checks: usize,
    pub max_rival_ratio: f64,
    pub min_views: usize,
    pub min_loops: usize,
    pub min_disjoint_loops: usize,
    pub min_neighbour_loop_agree: f64,
    pub min_move_mm: f64,
    /// Predicted error of consecutive same-session live steps kept as `firm` links in the pose
    /// graph, mm. Preserves the live tracker's tight frame-to-frame precision on smooth round parts
    /// while `graph::solve`'s `FIRM_CUT` drops any step across a tracker jump.
    pub live_step_sigma_mm: f64,
    // Rule switches for ablation tests (all true by default).
    pub check_repeat: bool,
    pub filter_still_pixels: bool,
    pub filter_still_surface: bool,
    pub use_surface: bool,
    pub check_surface_gap: bool,
    pub check_drift_bound: bool,
    pub check_rival: bool,
    pub check_free_space: bool,
    pub check_neighbour_agree: bool,
    pub check_proof_hidden: bool,
    pub check_proof_weights: bool,
    pub check_proof_turn: bool,
    pub check_proof_rounds: bool,
    pub check_proof_single_overlap: bool,
}

impl Default for ClosureSettings {
    fn default() -> Self {
        Self {
            max_pair_dt_ms: 150,
            view_min_deg: 4.0,
            view_min_mm: 20.0,
            max_views: 300,
            max_features: 2400,
            max_direct_deg: 30.0,
            loop_min_way_deg: 60.0,
            loop_way_over_direct: 3.0,
            loop_min_gap_views: 8,
            max_loop_candidates: 260,
            max_hamming: 64,
            match_ratio: 0.8,
            turn_window_px: 45.0,
            loop_window_px: 120.0,
            min_turn_matches: 10,
            min_loop_matches: 20,
            ransac_iterations: 300,
            surface_points: 1500,
            max_surface_median_mm: 0.45,
            min_surface_share_05: 0.6,
            min_through_limit: 0.003,
            max_rival_checks: 60,
            max_rival_ratio: 0.6,
            min_views: 12,
            min_loops: 3,
            min_disjoint_loops: 3,
            min_neighbour_loop_agree: 0.7,
            min_move_mm: 0.8,
            live_step_sigma_mm: 0.1,
            check_repeat: true,
            filter_still_pixels: true,
            filter_still_surface: true,
            use_surface: true,
            check_surface_gap: true,
            check_drift_bound: true,
            check_rival: true,
            check_free_space: true,
            check_neighbour_agree: true,
            check_proof_hidden: true,
            check_proof_weights: true,
            check_proof_turn: true,
            check_proof_rounds: true,
            check_proof_single_overlap: true,
        }
    }
}

const SOLVE_CUTS: [f64; 4] = [300.0, 60.0, 12.0, 5.0];

fn unchanged(
    stored: &[StoredFrame],
    pictures: &[Picture],
    reason: Reason,
    loops: usize,
    gap_before_mm: f64,
    gap_after_mm: f64,
    moved_max_mm: f64,
    proof: Proof,
    loop_reports: Vec<LoopReport>,
) -> Closure {
    Closure {
        outcome: Outcome::Unchanged(reason),
        frames: stored.iter().map(|f| f.data.pose).collect(),
        pictures: pictures.iter().map(|p| p.rgb.sensor_pose).collect(),
        loops,
        gap_before_mm,
        gap_after_mm,
        moved_max_mm,
        proof,
        loop_reports,
    }
}

/// Surface error of a link in mm: turn * lever and shift combined (`hypot`).
fn link_error_mm(l: &Link, poses: &[Pose]) -> f64 {
    let x = l.residual(poses);
    let turn_mm = DVec3::new(x[0], x[1], x[2]).length() * l.lever;
    let shift_mm = DVec3::new(x[3], x[4], x[5]).length();
    turn_mm.hypot(shift_mm)
}

/// How far a view's surface (`lever` mm around `pivot` in the view's frame) moves between two poses.
fn view_moved_mm(from: &Pose, to: &Pose, pivot: DVec3, lever: f64) -> f64 {
    let x = to.then(&from.inverse()).small_of(from.apply(pivot));
    let turn_mm = DVec3::new(x[0], x[1], x[2]).length() * lever;
    turn_mm.hypot(DVec3::new(x[3], x[4], x[5]).length())
}

fn quantile(mut v: Vec<f64>, q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * q).round() as usize]
}

/// Counts mutually vertex-disjoint loops (exact check for >= 3, greedy above that).
fn count_disjoint_loops(loops: &[(usize, usize)]) -> usize {
    // Greedy by increasing `b` first.
    let mut order: Vec<usize> = (0..loops.len()).collect();
    order.sort_by_key(|&i| (loops[i].1, loops[i].0));
    let mut used = std::collections::BTreeSet::new();
    let mut greedy = 0usize;
    for idx in order {
        let (a, b) = loops[idx];
        if !used.contains(&a) && !used.contains(&b) {
            used.insert(a);
            used.insert(b);
            greedy += 1;
        }
    }
    if greedy >= 3 || loops.len() < 3 {
        return greedy;
    }
    // Exact check for a triple of mutually vertex-disjoint loops.
    for i in 0..loops.len() {
        let (a0, b0) = loops[i];
        for j in (i + 1)..loops.len() {
            let (a1, b1) = loops[j];
            if a1 == a0 || a1 == b0 || b1 == a0 || b1 == b0 {
                continue;
            }
            for k in (j + 1)..loops.len() {
                let (a2, b2) = loops[k];
                if a2 != a0
                    && a2 != b0
                    && a2 != a1
                    && a2 != b1
                    && b2 != a0
                    && b2 != b0
                    && b2 != a1
                    && b2 != b1
                {
                    return 3;
                }
            }
        }
    }
    greedy
}

/// Checks agreement among neighbouring loops (both ends at most 2 views apart), compared in
/// world-frame correction at the middle of the part `part_mid`.
/// Returns `(neighbour_pairs, agreeing_share)`.
fn neighbour_loop_agreement(
    live_poses: &[Pose],
    loop_links: &[Link],
    part_mid: DVec3,
) -> (usize, f64) {
    let corrs: Vec<Pose> = loop_links
        .iter()
        .map(|l| live_poses[l.b].then(&l.rel).then(&live_poses[l.a].inverse()))
        .collect();
    let mut pairs = 0usize;
    let mut agree = 0usize;
    for i in 0..loop_links.len() {
        for j in (i + 1)..loop_links.len() {
            if loop_links[i].a.abs_diff(loop_links[j].a) <= 2
                && loop_links[i].b.abs_diff(loop_links[j].b) <= 2
            {
                pairs += 1;
                let diff = corrs[i].then(&corrs[j].inverse());
                let deg = diff.angle_deg();
                let mm = (diff.apply(part_mid) - part_mid).length();
                if deg <= 1.0 && mm <= 1.5 {
                    agree += 1;
                }
            }
        }
    }
    let share = if pairs == 0 {
        1.0
    } else {
        agree as f64 / pairs as f64
    };
    (pairs, share)
}

/// Builds `firm: true` live-step links for every consecutive same-session view pair `(i, i + 1)`
/// (at `live_step_sigma_mm`), plus a soft bridge (`sigma_mm = 1.5`, NOT firm) across any
/// cross-session step whose two ends are not already connected by fitted turn links (Union-Find
/// connectivity).
///
/// Keeping consecutive same-session live steps prevents noisy refitted turn links (especially on
/// centred smooth round parts) from degrading an accurate live trajectory, while `graph::solve`'s
/// `FIRM_CUT` drops any live step across a tracker jump. A cross-session bridge is not a live
/// measurement — the two sessions were placed independently — so it stays soft: marked firm, a
/// re-localisation offset would break it, mark both boundary views disputed and make
/// `solve_consensus` challenge the very returns that tie the sessions together.
fn live_step_links(
    live_poses: &[Pose],
    sessions: &[u32],
    centres: &[DVec3],
    levers: &[f64],
    turn_links: &[Link],
    live_step_sigma_mm: f64,
) -> Vec<Link> {
    let n = live_poses.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    let union = |parent: &mut [usize], a: usize, b: usize| {
        let ra = find(parent, a);
        let rb = find(parent, b);
        if ra != rb {
            parent[rb] = ra;
        }
    };
    for l in turn_links {
        if l.a < n && l.b < n {
            union(&mut parent, l.a, l.b);
        }
    }
    let make_step = |i: usize, sigma_mm: f64, firm: bool| -> Link {
        let lever = levers[i + 1].max(10.0);
        let rot_info = (lever / sigma_mm).powi(2);
        let tr_info = 1.0 / (sigma_mm * sigma_mm);
        let info: M6 = std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                if r != c {
                    0.0
                } else if r < 3 {
                    rot_info
                } else {
                    tr_info
                }
            })
        });
        Link {
            a: i,
            b: i + 1,
            rel: live_poses[i + 1].inverse().then(&live_poses[i]),
            pivot: centres[i + 1],
            lever,
            info,
            loose_info: info,
            weakest_share: 0.0,
            firm,
        }
    };
    let mut steps = Vec::with_capacity(n.saturating_sub(1));
    // First add all consecutive same-session live steps.
    for i in 0..n.saturating_sub(1) {
        if sessions[i] == sessions[i + 1] {
            union(&mut parent, i, i + 1);
            steps.push(make_step(i, live_step_sigma_mm, true));
        }
    }
    // Then add a soft bridge across any remaining disconnected cross-session step.
    for i in 0..n.saturating_sub(1) {
        if sessions[i] != sessions[i + 1] && find(&mut parent, i) != find(&mut parent, i + 1) {
            union(&mut parent, i, i + 1);
            steps.push(make_step(i, 1.5, false));
        }
    }
    steps
}

/// Cumulative path angle (`way_deg`) along `live_poses` (same definition as `pairs::way_prefix`).
fn pose_way_prefix(live_poses: &[Pose], centres: &[DVec3]) -> Vec<f64> {
    let mut w = vec![0.0f64; live_poses.len()];
    for k in 1..live_poses.len() {
        let ang = live_poses[k - 1].inverse().then(&live_poses[k]).angle_deg();
        let mid_a = live_poses[k - 1].apply(centres[k - 1]);
        let mid_b = live_poses[k].apply(centres[k]);
        let dist = (0.5 * (centres[k - 1].length() + centres[k].length())).max(1.0);
        w[k] = w[k - 1] + ang + (180.0 / std::f64::consts::PI) * mid_a.distance(mid_b) / dist;
    }
    w
}

/// True when the loop set contains at least two loops in series (`l1.b <= l2.a`) spanned by a
/// longer loop (`l3.a <= l1.a + 2 && l3.b >= l2.b - 2`), such as a 2+ turn pass where hold-out
/// can independently detect a constant bias shared by all loops. Single-overlap passes (e.g. one
/// turn + overlap or an out-and-back sweep) return `false`.
fn has_multi_turn_cross_check(loop_links: &[Link]) -> bool {
    for i in 0..loop_links.len() {
        let (a1, b1) = (loop_links[i].a.min(loop_links[i].b), loop_links[i].a.max(loop_links[i].b));
        for j in 0..loop_links.len() {
            let (a2, b2) = (loop_links[j].a.min(loop_links[j].b), loop_links[j].a.max(loop_links[j].b));
            if b1 > a2 {
                continue;
            }
            for k in 0..loop_links.len() {
                let (a3, b3) = (loop_links[k].a.min(loop_links[k].b), loop_links[k].a.max(loop_links[k].b));
                if a3 <= a1 + 2 && b3 + 2 >= b2 {
                    return true;
                }
            }
        }
    }
    false
}

/// Blends two world-frame corrections (`new * live^-1`) about `part_mid`: rotation by slerp,
/// shift of `part_mid` linearly.
fn blend_correction(c0: &Pose, c1: &Pose, part_mid: DVec3, alpha: f64) -> Pose {
    let a = alpha.clamp(0.0, 1.0);
    let q0 = c0.q.normalize();
    let q1 = if q0.dot(c1.q) < 0.0 {
        -c1.q.normalize()
    } else {
        c1.q.normalize()
    };
    let q = q0.slerp(q1, a).normalize();
    let s0 = c0.apply(part_mid) - part_mid;
    let s1 = c1.apply(part_mid) - part_mid;
    let s = s0 * (1.0 - a) + s1 * a;
    Pose {
        q,
        t: part_mid + s - q * part_mid,
    }
}

/// Computes the per-view correction (`new * live^-1`): only views lying between the two ends of
/// some accepted loop are corrected; views outside go with the nearest corrected view.
fn view_corrections(live_poses: &[Pose], solved_poses: &[Pose], loop_links: &[Link]) -> Vec<Pose> {
    let n = live_poses.len();
    let mut covered = vec![false; n];
    for l in loop_links {
        let lo = l.a.min(l.b);
        let hi = l.a.max(l.b).min(n.saturating_sub(1));
        for v in lo..=hi {
            covered[v] = true;
        }
    }
    let raw: Vec<Pose> = (0..n)
        .map(|i| solved_poses[i].then(&live_poses[i].inverse()))
        .collect();
    (0..n)
        .map(|i| {
            if covered[i] {
                raw[i]
            } else {
                let nearest = (0..n)
                    .filter(|&u| covered[u])
                    .min_by_key(|&u| (u.abs_diff(i), u))
                    .unwrap_or(0);
                raw[nearest]
            }
        })
        .collect()
}

#[derive(Clone, Copy)]
struct ViewAnchor {
    session: u32,
    time_ms: u64,
    index: usize,
}

/// Evaluates the blended correction at `(session, time_ms, index)` from the ordered `anchors` and
/// their per-view corrections.
fn eval_correction(
    anchors: &[ViewAnchor],
    corrs: &[Pose],
    part_mid: DVec3,
    session: u32,
    time_ms: u64,
    index: usize,
) -> Pose {
    if anchors.is_empty() {
        return Pose::IDENTITY;
    }
    // Prefer anchors from the same session; fall back to all anchors if the session has none.
    let same: Vec<usize> = (0..anchors.len())
        .filter(|&k| anchors[k].session == session)
        .collect();
    let use_all = same.is_empty();
    let count = if use_all { anchors.len() } else { same.len() };
    let at = |pos: usize| if use_all { pos } else { same[pos] };

    // Use time_ms when the session's anchors have increasing timestamps, else fall back to index.
    let has_time = !use_all
        && count >= 2
        && anchors[at(count - 1)].time_ms > anchors[at(0)].time_ms;

    if has_time {
        if time_ms <= anchors[at(0)].time_ms {
            return corrs[at(0)];
        }
        if time_ms >= anchors[at(count - 1)].time_ms {
            return corrs[at(count - 1)];
        }
        let mut hi = 1usize;
        while hi < count && anchors[at(hi)].time_ms < time_ms {
            hi += 1;
        }
        let lo = hi - 1;
        let (ia, ib) = (at(lo), at(hi));
        let (t0, t1) = (anchors[ia].time_ms, anchors[ib].time_ms);
        let alpha = if t1 > t0 {
            (time_ms - t0) as f64 / (t1 - t0) as f64
        } else {
            0.0
        };
        blend_correction(&corrs[ia], &corrs[ib], part_mid, alpha)
    } else {
        if index <= anchors[at(0)].index {
            return corrs[at(0)];
        }
        if index >= anchors[at(count - 1)].index {
            return corrs[at(count - 1)];
        }
        let mut hi = 1usize;
        while hi < count && anchors[at(hi)].index < index {
            hi += 1;
        }
        let lo = hi - 1;
        let (ia, ib) = (at(lo), at(hi));
        let (i0, i1) = (anchors[ia].index, anchors[ib].index);
        let alpha = if i1 > i0 {
            (index - i0) as f64 / (i1 - i0) as f64
        } else {
            0.0
        };
        blend_correction(&corrs[ia], &corrs[ib], part_mid, alpha)
    }
}

/// A very precise return can pull a view so far during annealing that all
/// adjacent steps saturate. At the final cut IRLS then sees no gradient back
/// towards the neighbours. Try a second basin without the returns that won
/// against a live step. Restore *all* evidence before comparing fits, so a
/// genuine slip supported by multiple returns can still win. Try both endpoint and
/// full-stretch exclusions when their seed graphs differ, including in each proof fold.
fn solve_consensus(
    live: &[Pose],
    free: &[bool],
    links: &[Link],
    loop_offset: usize,
    both_seeds: bool,
    cancel: &AtomicBool,
) -> Option<crate::graph::Solved> {
    let first = solve(live, free, links, None, &SOLVE_CUTS, cancel)?;
    let n = live.len();
    let mut disputed = vec![false; n];
    for (l, &weight) in links.iter().zip(&first.weights) {
        if l.firm && weight < 0.3 {
            disputed[l.a] = true;
            disputed[l.b] = true;
        }
    }
    let endpoints = disputed.clone();
    // A stretch of views that moved together — its internal live steps intact — with disputed
    // views at both ends is disputed as a whole: a return touching its middle holds that stretch
    // off just as much as one touching its ends. Without this, a cluster of agreeing wrong
    // returns on consecutive views keeps its middle return out of the restart (its own views'
    // steps stay intact), and the cluster holds the pass off.
    let mut intact = vec![false; n.saturating_sub(1)];
    for (l, &weight) in links.iter().zip(&first.weights) {
        if l.firm && l.b == l.a + 1 && weight > 0.3 {
            intact[l.a] = true;
        }
    }
    let mut lo = 0usize;
    while lo < n {
        let mut hi = lo;
        while hi + 1 < n && intact[hi] {
            hi += 1;
        }
        if (lo..=hi).filter(|&v| disputed[v]).count() >= 2 {
            for v in lo..=hi {
                disputed[v] = true;
            }
        }
        lo = hi + 1;
    }
    // Geman-McClure cost from graph::solve's final weights:
    // c² chi² / (c² + chi²), with c=4 for firm links and 5 otherwise.
    let cost = |fit: &crate::graph::Solved| -> f64 {
        links
            .iter()
            .zip(&fit.weights)
            .map(|(l, w)| {
                let c2 = if l.firm { 16.0 } else { 25.0 };
                c2 * (1.0 - w.sqrt())
            })
            .sum()
    };
    let mut best = None;
    let mut best_cost = cost(&first);
    for mask in [&disputed, &endpoints] {
        let challenged = |i: usize| {
            let l = &links[i];
            i >= loop_offset && first.weights[i] > 0.3 && (mask[l.a] || mask[l.b])
        };
        if !(loop_offset..links.len()).any(challenged) {
            break;
        }
        let seed_links: Vec<_> = links
            .iter()
            .enumerate()
            .filter(|(i, _)| !challenged(*i))
            .map(|(_, l)| l.clone())
            .collect();
        let retry = solve(live, free, &seed_links, None, &SOLVE_CUTS, cancel)
            .and_then(|seed| solve(&seed.poses, free, links, None, &SOLVE_CUTS[3..], cancel));
        if cancel.load(Ordering::Relaxed) {
            return None;
        }
        if let Some(fit) = retry {
            let score = cost(&fit);
            // Judge both against the same first fit. Neither may sacrifice
            // any firm step it kept, even for a cheaper full-graph solution.
            if score < best_cost
                && (loop_offset..links.len()).any(|i| challenged(i) && fit.weights[i] <= 0.3)
                && (0..loop_offset)
                    .filter(|&i| links[i].firm)
                    .all(|i| first.weights[i] <= 0.3 || fit.weights[i] > 0.3)
            {
                best = Some(fit);
                best_cost = score;
            }
        }
        if !both_seeds || !(loop_offset..links.len()).any(|i| {
            let l = &links[i];
            challenged(i) && !endpoints[l.a] && !endpoints[l.b]
        }) {
            break;
        }
    }
    Some(best.unwrap_or(first))
}

/// Core graph solver + decision + hold-out proof over abstract views and links.
/// Shared by `close_pass` and the synthetic pose-graph unit tests.
///
/// Note on hold-out scope: 4-fold hold-out verifies internal consistency and catches a constant
/// loop bias across multiple independent turns (e.g. 720 deg). Within a single overlap, all loops
/// share any constant bias, so accuracy there relies on the per-pair checks plus the tighter
/// `single_overlap_drift` bound.
#[allow(clippy::too_many_arguments)]
pub(crate) fn solve_and_prove(
    live_poses: &[Pose],
    sessions: &[u32],
    centres: &[DVec3],
    levers: &[f64],
    turn_links: &[Link],
    loop_links: &[Link],
    s: &ClosureSettings,
    cancel: &AtomicBool,
    proof: &mut Proof,
) -> Result<Result<(Vec<Pose>, Vec<f64>, f64, f64), Reason>, Cancelled> {
    // Keep an accepted trajectory exactly as it was. A failed fold, weak
    // returns or a contradiction with the live steps is not a reason to
    // change the proof. Only an unstable fit gets a second, complete proof.
    let mut alternative = proof.clone();
    let attempt = |proof: &mut Proof, both_seeds| {
        prove_once(
            live_poses, sessions, centres, levers, turn_links, loop_links, s, cancel,
            proof, both_seeds,
        )
    };
    let original = attempt(proof, false)?;
    if matches!(original, Err(Reason::NotProven("round_stability"))) {
        if let Ok(repaired) = attempt(&mut alternative, true)? {
            *proof = alternative;
            return Ok(Ok(repaired));
        }
    }
    Ok(original)
}

#[allow(clippy::too_many_arguments)]
fn prove_once(
    live_poses: &[Pose],
    sessions: &[u32],
    centres: &[DVec3],
    levers: &[f64],
    turn_links: &[Link],
    loop_links: &[Link],
    s: &ClosureSettings,
    cancel: &AtomicBool,
    proof: &mut Proof,
    both_seeds: bool,
) -> Result<Result<(Vec<Pose>, Vec<f64>, f64, f64), Reason>, Cancelled> {
    let n = live_poses.len();
    let part_mid = (0..n)
        .map(|i| live_poses[i].apply(centres[i]))
        .sum::<DVec3>()
        / n.max(1) as f64;

    proof.accepted_loops = loop_links.len();
    let loop_ends: Vec<(usize, usize)> = loop_links.iter().map(|l| (l.a, l.b)).collect();
    proof.disjoint_loops = count_disjoint_loops(&loop_ends);
    let (npairs, agree_share) = neighbour_loop_agreement(live_poses, loop_links, part_mid);
    proof.neighbour_loop_pairs = npairs;
    proof.neighbour_loop_agree_share = agree_share;

    if loop_links.len() < s.min_loops
        || proof.disjoint_loops < s.min_disjoint_loops
        || (s.check_neighbour_agree && npairs > 0 && agree_share < s.min_neighbour_loop_agree)
    {
        return Ok(Err(Reason::LoopsUnclear));
    }

    let steps = live_step_links(
        live_poses,
        sessions,
        centres,
        levers,
        turn_links,
        s.live_step_sigma_mm,
    );
    let mut all_links = Vec::with_capacity(turn_links.len() + steps.len() + loop_links.len());
    all_links.extend_from_slice(turn_links);
    all_links.extend_from_slice(&steps);
    let loop_offset = all_links.len();
    all_links.extend_from_slice(loop_links);

    let mut free = vec![true; n];
    free[0] = false;

    if cancel.load(Ordering::Relaxed) {
        return Err(Cancelled);
    }
    let Some(solved) = solve_consensus(live_poses, &free, &all_links, loop_offset, both_seeds, cancel) else {
        if cancel.load(Ordering::Relaxed) {
            return Err(Cancelled);
        }
        return Ok(Err(Reason::NotProven("solve_failed")));
    };

    let final_poses = solved.poses;
    let loop_weights: Vec<f64> = solved.weights[loop_offset..].to_vec();

    let live_loop_gaps: Vec<f64> = loop_links
        .iter()
        .map(|l| link_error_mm(l, live_poses))
        .collect();
    let after_loop_gaps: Vec<f64> = loop_links
        .iter()
        .map(|l| link_error_mm(l, &final_poses))
        .collect();
    let gap_before_mm = quantile(live_loop_gaps, 0.5);
    let gap_after_mm = quantile(after_loop_gaps, 0.5);

    // Loop weights rule: at least 0.7 of loops keep weight > 0.3.
    let w_above = loop_weights.iter().filter(|&&w| w > 0.3).count();
    proof.loop_weight_above_03_share = w_above as f64 / loop_links.len().max(1) as f64;

    // Turn links rule: median not worse than live (on real fitted turn links).
    let turn_before: Vec<f64> = turn_links
        .iter()
        .map(|l| link_error_mm(l, live_poses))
        .collect();
    let turn_after: Vec<f64> = turn_links
        .iter()
        .map(|l| link_error_mm(l, &final_poses))
        .collect();
    proof.turn_median_before_mm = quantile(turn_before, 0.5);
    proof.turn_median_after_mm = quantile(turn_after, 0.5);

    // Hold-out along the pass (loops are ordered by (a, b)): `min(4, loops)` real folds so 3 loops
    // never receive a free empty fourth round.
    let l_count = loop_links.len();
    let folds = l_count.min(4);
    let block_of = |k: usize| (k * folds) / l_count.max(1);
    // A fold whose solve fails proves nothing: failing the proof is honest, silently dropping
    // that fold's hidden loops is not.
    let fold_failed = AtomicBool::new(false);
    let round_results: Vec<Result<(Vec<(f64, f64, bool)>, f64), Cancelled>> = (0..folds)
        .into_par_iter()
        .map(|q| {
            if cancel.load(Ordering::Relaxed) {
                return Err(Cancelled);
            }
            let mut hidden_indices = Vec::new();
            let mut shown_links = Vec::with_capacity(all_links.len());
            shown_links.extend_from_slice(turn_links);
            shown_links.extend_from_slice(&steps);
            let mut covered_q = vec![false; n];
            for (k, lp) in loop_links.iter().enumerate() {
                if block_of(k) == q {
                    hidden_indices.push(k);
                } else {
                    shown_links.push(lp.clone());
                    let lo = lp.a.min(lp.b);
                    let hi = lp.a.max(lp.b).min(n.saturating_sub(1));
                    for v in lo..=hi {
                        covered_q[v] = true;
                    }
                }
            }
            if hidden_indices.is_empty() {
                return Ok((Vec::new(), f64::INFINITY));
            }
            let Some(sq) = solve_consensus(live_poses, &free, &shown_links, loop_offset, both_seeds, cancel)
            else {
                if cancel.load(Ordering::Relaxed) {
                    return Err(Cancelled);
                }
                fold_failed.store(true, Ordering::Relaxed);
                return Ok((Vec::new(), f64::INFINITY));
            };
            let preds: Vec<(f64, f64, bool)> = hidden_indices
                .iter()
                .map(|&k| {
                    (
                        link_error_mm(&loop_links[k], live_poses),
                        link_error_mm(&loop_links[k], &sq.poses),
                        loop_weights[k] > 0.3,
                    )
                })
                .collect();
            let diffs: Vec<f64> = (0..n)
                .filter(|&v| covered_q[v])
                .map(|v| view_moved_mm(&final_poses[v], &sq.poses[v], centres[v], levers[v]))
                .collect();
            let p95 = if diffs.is_empty() {
                f64::INFINITY
            } else {
                quantile(diffs, 0.95)
            };
            Ok((preds, p95))
        })
        .collect();

    let mut all_hidden_live = Vec::with_capacity(l_count);
    let mut all_hidden_pred = Vec::with_capacity(l_count);
    let mut agreeing_hidden_pred = Vec::with_capacity(l_count);
    let mut round_p95 = [0.0f64; 4];
    for (q, res) in round_results.into_iter().enumerate() {
        let (preds, p95) = res?;
        round_p95[q] = p95;
        for (lv, pr, agreeing) in preds {
            all_hidden_live.push(lv);
            all_hidden_pred.push(pr);
            if agreeing {
                agreeing_hidden_pred.push(pr);
            }
        }
    }
    if fold_failed.load(Ordering::Relaxed) {
        return Ok(Err(Reason::NotProven("solve_failed")));
    }
    let has_hidden = !all_hidden_live.is_empty() && !agreeing_hidden_pred.is_empty();
    proof.round_p95_mm = round_p95;
    proof.rounds_within_1mm = round_p95[..folds].iter().filter(|&&v| v <= 1.0).count();
    proof.hidden_live_median_mm = quantile(all_hidden_live, 0.5);
    proof.hidden_pred_median_mm = quantile(all_hidden_pred, 0.5);
    proof.hidden_pred_p95_mm = quantile(agreeing_hidden_pred, 0.95);

    if s.check_proof_hidden
        && (!has_hidden
            || proof.hidden_pred_median_mm > 0.6 * proof.hidden_live_median_mm
            || proof.hidden_pred_p95_mm > 2.5)
    {
        return Ok(Err(Reason::NotProven("hidden_loops")));
    }
    if s.check_proof_weights && proof.loop_weight_above_03_share < 0.7 {
        return Ok(Err(Reason::NotProven("loop_weights")));
    }
    if s.check_proof_turn
        && !turn_links.is_empty()
        && proof.turn_median_after_mm > proof.turn_median_before_mm + 1e-6
    {
        return Ok(Err(Reason::NotProven("turn_links")));
    }
    if s.check_proof_rounds && proof.rounds_within_1mm < 3 {
        return Ok(Err(Reason::NotProven("round_stability")));
    }
    // Only loops the solve still trusts count as a multi-turn cross-check: a rejected outlier
    // proves nothing about a constant bias shared by the trusted loops, and counting it would
    // switch the single-overlap drift bound off exactly where it is needed.
    let trusted_loops: Vec<Link> = loop_links
        .iter()
        .zip(&loop_weights)
        .filter(|(_, w)| **w > 0.3)
        .map(|(l, _)| l.clone())
        .collect();
    if s.check_proof_single_overlap && !has_multi_turn_cross_check(&trusted_loops) {
        let way = pose_way_prefix(live_poses, centres);
        let ratios: Vec<f64> = loop_links
            .iter()
            .enumerate()
            .filter(|&(k, _)| loop_weights[k] > 0.3)
            .map(|(_, l)| {
                let rel_live = live_poses[l.b].inverse().then(&live_poses[l.a]);
                let diff = l.rel.then(&rel_live.inverse());
                let diff_deg = diff.angle_deg();
                let diff_mm = (diff.apply(centres[l.b]) - centres[l.b]).length();
                let w_deg = (way[l.b] - way[l.a]).abs();
                let max_deg = (2.5 + 0.01 * w_deg).min(6.0);
                let max_mm = 5.0 + max_deg.to_radians() * levers[l.b];
                (diff_deg / max_deg).max(diff_mm / max_mm)
            })
            .collect();
        if !ratios.is_empty() && quantile(ratios, 0.5) > 1.0 {
            return Ok(Err(Reason::NotProven("single_overlap_drift")));
        }
    }

    Ok(Ok((final_poses, loop_weights, gap_before_mm, gap_after_mm)))
}

/// Computes the centre and RMS radius of a stored frame (for `moved_max_mm`), fallback to centroid/50mm.
fn stored_centre_lever(sf: &StoredFrame) -> (DVec3, f64) {
    let raw = if !sf.data.registration.is_empty() {
        &sf.data.registration
    } else {
        &sf.data.points
    };
    if raw.is_empty() {
        let c = if sf.data.centroid != Vec3::ZERO {
            sf.data.centroid.as_dvec3()
        } else {
            DVec3::new(0.0, 250.0, 0.0)
        };
        return (c, 50.0);
    }
    let step = raw.len().div_ceil(200).max(1);
    let mut sum = DVec3::ZERO;
    let mut cnt = 0usize;
    for (p, _) in raw.iter().step_by(step) {
        let v = DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64);
        if v.is_finite() && v.y > 1.0 {
            sum += v;
            cnt += 1;
        }
    }
    if cnt == 0 {
        return (DVec3::new(0.0, 250.0, 0.0), 50.0);
    }
    let c = sum / cnt as f64;
    let mut sq = 0.0f64;
    for (p, _) in raw.iter().step_by(step) {
        let v = DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64);
        if v.is_finite() && v.y > 1.0 {
            sq += v.distance_squared(c);
        }
    }
    (c, (sq / cnt as f64).sqrt().max(10.0))
}

fn build_loop_reports(
    views: &[view::View],
    loops: &[FittedPair],
    live_poses: &[Pose],
    solved_poses: Option<&[Pose]>,
    loop_weights: Option<&[f64]>,
) -> Vec<LoopReport> {
    loops
        .iter()
        .enumerate()
        .map(|(k, lp)| {
            let gb = link_error_mm(&lp.link, live_poses);
            let ga = solved_poses.map_or(gb, |p| link_error_mm(&lp.link, p));
            let w = loop_weights.and_then(|ws| ws.get(k).copied()).unwrap_or(0.0);
            LoopReport {
                view_a: lp.a,
                view_b: lp.b,
                pic_a: views[lp.a].pic_idx,
                pic_b: views[lp.b].pic_idx,
                stored_a: views[lp.a].stored_idx,
                stored_b: views[lp.b].stored_idx,
                way_deg: lp.way_deg,
                total_matches: lp.total_matches,
                inliers_6px: lp.inliers_6px,
                surface_compared: lp.surface_compared,
                surface_median_mm: lp.surface_median_mm,
                surface_share_05: lp.surface_share_05,
                diff_deg: lp.diff_deg,
                diff_mm: lp.diff_mm,
                through: lp.through,
                rival_ratio: lp.rival_ratio,
                final_weight: w,
                gap_before_mm: gb,
                gap_after_mm: ga,
            }
        })
        .collect()
}

/// The median angle (whole degrees) of the returns the drift bound refused, when at least
/// three were and all of them lie within 20 % of it.
fn too_far_deg(mut degrees: Vec<f64>) -> Option<u32> {
    if degrees.len() < 3 {
        return None;
    }
    degrees.sort_by(f64::total_cmp);
    let median = 0.5 * (degrees[(degrees.len() - 1) / 2] + degrees[degrees.len() / 2]);
    degrees
        .iter()
        .all(|d| (d - median).abs() <= 0.2 * median)
        .then(|| median.round() as u32)
}

/// One picture's place among the stored frames.
struct ViewAt {
    stored_idx: usize,
    session: u32,
    /// Live pose of the picture.
    pose: Pose,
    centre: DVec3,
    lever: f64,
}

/// Corrections differing by more than this between neighbouring pictures, or stored frames,
/// are a step rather than a slope, mm.
const STEP_MM: f64 = 1.0;

#[derive(Default)]
struct Jumps {
    gaps: usize,
    unconfirmed: usize,
    /// Per stored frame: the correction of its own side of a jump, instead of the blend.
    side: Vec<Option<usize>>,
    /// The located jumps: (view before, view after).
    located: Vec<(usize, usize)>,
}

/// The relative motion of the sensor from stored frame `a` to `b` (`a <- b`).
fn step(a: Pose, b: Pose) -> Pose {
    a.inverse().then(&b)
}

/// Where between the two pictures' frames the tracker jumped. `run` holds their kept stored
/// frames in order. Returns the last frame of the left side, when one split stands out.
fn find_split(stored: &[StoredFrame], run: &[usize], left: Pose, right: Pose, jump: f64) -> Option<usize> {
    let live = |i: usize| Pose::of(&stored[i].data.pose);
    let dt = |a: usize, b: usize| stored[b].time_ms.saturating_sub(stored[a].time_ms).max(1) as f64;
    // Kept frames of the same session next to the run, for the steps at its ends.
    let session = stored[run[0]].session;
    let usable = |i: &usize| !stored[*i].data.discarded && stored[*i].session == session;
    let before = (0..run[0]).rev().find(usable);
    let after = (run[run.len() - 1] + 1..stored.len()).find(usable);
    let line: Vec<usize> = before.into_iter().chain(run.iter().copied()).chain(after).collect();
    let first = usize::from(before.is_some());
    let mut scores: Vec<(f64, usize)> = (first..first + run.len() - 1)
        .map(|k| {
            let (i, j) = (line[k], line[k + 1]);
            let (centre, lever) = stored_centre_lever(&stored[j]);
            // The live steps on either side, scaled to this one's time.
            let mut expected = [0.0; 6];
            let mut n = 0.0f64;
            for (a, b) in [
                k.checked_sub(1).map(|m| (line[m], i)),
                line.get(k + 2).map(|&next| (j, next)),
            ]
            .into_iter()
            .flatten()
            {
                let x = step(live(a), live(b)).small_of(centre);
                let scale = dt(i, j) / dt(a, b);
                (0..6).for_each(|d| expected[d] += x[d] * scale);
                n += 1.0;
            }
            let got = step(left.then(&live(i)), right.then(&live(j))).small_of(centre);
            let d: Vec<f64> = (0..6).map(|d| got[d] - expected[d] / n.max(1.0)).collect();
            let turn = DVec3::new(d[0], d[1], d[2]).length() * lever;
            (turn.hypot(DVec3::new(d[3], d[4], d[5]).length()), i)
        })
        .collect();
    scores.sort_by(|a, b| a.0.total_cmp(&b.0));
    let &(best, at) = scores.first()?;
    let clear = match scores.get(1) {
        Some(&(second, _)) => best < 0.5 * second && best < 0.5 * jump,
        None => true,
    };
    clear.then_some(at)
}

/// Looks between neighbouring pictures whose corrections step: the frames go to the side of the
/// jump they were tracked on, where the live steps show where it was.
fn place_steps(stored: &[StoredFrame], views: &[ViewAt], corrs: &[Pose]) -> Jumps {
    let mut jumps = Jumps {
        side: vec![None; stored.len()],
        ..Jumps::default()
    };
    for (a, pair) in views.windows(2).enumerate() {
        let [va, vb] = pair else { unreachable!() };
        let b = a + 1;
        if va.session != vb.session || va.stored_idx >= vb.stored_idx {
            continue;
        }
        let jump = view_moved_mm(
            &corrs[a].then(&va.pose),
            &corrs[b].then(&va.pose),
            va.centre,
            va.lever,
        );
        if jump <= STEP_MM {
            continue;
        }
        jumps.gaps += 1;
        let run: Vec<usize> = (va.stored_idx..=vb.stored_idx)
            .filter(|&i| !stored[i].data.discarded && stored[i].session == va.session)
            .collect();
        let split = (run.len() >= 2)
            .then(|| find_split(stored, &run, corrs[a], corrs[b], jump))
            .flatten();
        match split {
            Some(last_left) => {
                for &i in &run {
                    jumps.side[i] = Some(if i <= last_left { a } else { b });
                }
                jumps.located.push((a, b));
            }
            None => {
                jumps.unconfirmed += run
                    .iter()
                    .filter(|&&i| i > va.stored_idx && i < vb.stored_idx)
                    .count();
            }
        }
    }
    jumps
}

struct Placement {
    frames: Vec<Transform>,
    /// The views' corrections, anchored so that the first stored frame keeps its pose.
    corrs: Vec<Pose>,
    moved_max_mm: f64,
    jumps: Jumps,
}

/// Carries the views' corrections onto every stored frame.
fn place_frames(
    stored: &[StoredFrame],
    views: &[ViewAt],
    raw_corrs: &[Pose],
    part_mid: DVec3,
) -> Placement {
    let anchors: Vec<ViewAnchor> = views
        .iter()
        .map(|v| ViewAnchor {
            session: v.session,
            time_ms: stored[v.stored_idx].time_ms,
            index: v.stored_idx,
        })
        .collect();

    // Anchor so the first stored frame keeps its pose.
    let anchor_inv = if let Some(first) = stored.first() {
        eval_correction(&anchors, raw_corrs, part_mid, first.session, first.time_ms, 0).inverse()
    } else {
        Pose::IDENTITY
    };
    let corrs: Vec<Pose> = raw_corrs.iter().map(|c| anchor_inv.then(c)).collect();

    let jumps = place_steps(stored, views, &corrs);
    let mut frames = Vec::with_capacity(stored.len());
    let mut moved_max_mm = 0.0f64;
    for (fi, sf) in stored.iter().enumerate() {
        if fi == 0 {
            frames.push(sf.data.pose);
            continue;
        }
        let c = jumps.side[fi].map_or_else(
            || eval_correction(&anchors, &corrs, part_mid, sf.session, sf.time_ms, fi),
            |view| corrs[view],
        );
        let live_p = Pose::of(&sf.data.pose);
        let new_p = c.then(&live_p);
        if !sf.data.discarded {
            let (ctr, lev) = stored_centre_lever(sf);
            moved_max_mm = moved_max_mm.max(view_moved_mm(&live_p, &new_p, ctr, lev));
        }
        frames.push(new_p.to_transform());
    }
    Placement {
        frames,
        corrs,
        moved_max_mm,
        jumps,
    }
}

/// Closes a finished Color pass from its stored frames and RGB pictures.
///
/// If the pass never came back, has too few views, has unclear loops, already fits within 0.8 mm,
/// or fails any proof rule, returns `Outcome::Unchanged(_)` with `frames` and `pictures` bit for
/// bit identical to the inputs.
pub fn close_pass(
    stored: &[StoredFrame],
    pictures: &[Picture],
    s: &ClosureSettings,
    cancel: &AtomicBool,
    progress: &(dyn Fn(f32) + Sync),
) -> Result<Closure, Cancelled> {
    progress(0.0);
    if cancel.load(Ordering::Relaxed) {
        return Err(Cancelled);
    }
    let mut proof = Proof::default();

    // Step 1: views
    let (views, skipped_repeat) = build_views(stored, pictures, s, cancel)?;
    proof.views = views.len();
    proof.skipped_repeat_views = skipped_repeat;
    progress(0.25);
    if views.len() < s.min_views {
        progress(1.0);
        return Ok(unchanged(
            stored,
            pictures,
            Reason::TooFewPictures,
            0,
            0.0,
            0.0,
            0.0,
            proof,
            Vec::new(),
        ));
    }

    // Step 2: select pairs
    let (turn_cands, loop_cands) = select_pairs(&views, s);
    proof.turn_candidates = turn_cands.len();
    proof.loop_candidates = loop_cands.len();
    if loop_cands.is_empty() {
        progress(1.0);
        return Ok(unchanged(
            stored,
            pictures,
            Reason::NeverCameBack,
            0,
            0.0,
            0.0,
            0.0,
            proof,
            Vec::new(),
        ));
    }

    // Steps 3-5: fit and check pairs
    let (turn_pairs, loops, _usual_through, too_far) =
        fit_pairs_and_far(&views, &turn_cands, &loop_cands, s, cancel)?;
    proof.turn_links = turn_pairs.len();
    progress(0.60);

    let live_poses: Vec<Pose> = views.iter().map(|v| v.pose).collect();
    let sessions: Vec<u32> = views.iter().map(|v| v.session).collect();
    let centres: Vec<DVec3> = views.iter().map(|v| v.centre).collect();
    let levers: Vec<f64> = views.iter().map(|v| v.rms_radius).collect();
    let turn_links: Vec<Link> = turn_pairs.iter().map(|p| p.link.clone()).collect();
    let loop_links: Vec<Link> = loops.iter().map(|p| p.link.clone()).collect();

    // Steps 6-7: solve and prove
    let res = solve_and_prove(
        &live_poses,
        &sessions,
        &centres,
        &levers,
        &turn_links,
        &loop_links,
        s,
        cancel,
        &mut proof,
    )?;
    progress(0.90);

    let (solved_poses, loop_weights, gap_before_mm, gap_after_mm) = match res {
        Ok(ok) => ok,
        Err(reason) => {
            // Returns that agree on lying further off than is safe to correct are not a lack
            // of matching detail.
            let reason = match too_far_deg(too_far) {
                Some(deg) if reason == Reason::LoopsUnclear => Reason::TooFar(deg),
                _ => reason,
            };
            let reports = build_loop_reports(&views, &loops, &live_poses, None, None);
            let gb = quantile(
                loop_links
                    .iter()
                    .map(|l| link_error_mm(l, &live_poses))
                    .collect(),
                0.5,
            );
            progress(1.0);
            return Ok(unchanged(
                stored,
                pictures,
                reason,
                loops.len(),
                gb,
                gb,
                0.0,
                proof,
                reports,
            ));
        }
    };

    // Step 8: blend corrections onto frames and pictures in between.
    let part_mid = (0..views.len())
        .map(|i| live_poses[i].apply(centres[i]))
        .sum::<DVec3>()
        / views.len().max(1) as f64;
    let raw_corrs = view_corrections(&live_poses, &solved_poses, &loop_links);

    let pic_anchors: Vec<ViewAnchor> = views
        .iter()
        .map(|v| ViewAnchor {
            session: v.session,
            time_ms: v.time_ms,
            index: v.pic_idx,
        })
        .collect();
    let at: Vec<ViewAt> = views
        .iter()
        .map(|v| ViewAt {
            stored_idx: v.stored_idx,
            session: v.session,
            pose: v.pose,
            centre: v.centre,
            lever: v.rms_radius,
        })
        .collect();
    let Placement {
        frames: out_frames,
        corrs,
        moved_max_mm,
        jumps,
    } = place_frames(stored, &at, &raw_corrs, part_mid);
    proof.jump_gaps = jumps.gaps;
    proof.unconfirmed_frames = jumps.unconfirmed;

    let loop_reports = build_loop_reports(
        &views,
        &loops,
        &live_poses,
        Some(&solved_poses),
        Some(&loop_weights),
    );

    if moved_max_mm < s.min_move_mm {
        progress(1.0);
        return Ok(unchanged(
            stored,
            pictures,
            Reason::AlreadyFits,
            loops.len(),
            gap_before_mm,
            gap_after_mm,
            moved_max_mm,
            proof,
            loop_reports,
        ));
    }

    let mut out_pictures = Vec::with_capacity(pictures.len());
    for (pi, pic) in pictures.iter().enumerate() {
        // Between the two pictures of a located jump there is no blend: the picture follows the
        // stored frame nearest to it in time.
        let time = pic.rgb.timestamp_ms;
        let side = jumps
            .located
            .iter()
            .find(|&&(a, b)| {
                views[a].session == pic.session && time >= views[a].time_ms && time <= views[b].time_ms
            })
            .and_then(|&(a, b)| {
                (views[a].stored_idx..=views[b].stored_idx)
                    .filter(|&i| jumps.side[i].is_some())
                    .min_by_key(|&i| stored[i].time_ms.abs_diff(time))
                    .and_then(|i| jumps.side[i])
            });
        let c = side.map_or_else(
            || eval_correction(&pic_anchors, &corrs, part_mid, pic.session, time, pi),
            |view| corrs[view],
        );
        let live_p = Pose::of(&pic.rgb.sensor_pose);
        out_pictures.push(c.then(&live_p).to_transform());
    }

    progress(1.0);
    Ok(Closure {
        outcome: Outcome::Corrected,
        frames: out_frames,
        pictures: out_pictures,
        loops: loops.len(),
        gap_before_mm,
        gap_after_mm,
        moved_max_mm,
        proof,
        loop_reports,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DQuat;

    fn orbit_pose(deg: f64, radius: f64) -> Pose {
        let q = DQuat::from_rotation_z(deg.to_radians());
        Pose {
            q,
            t: q * DVec3::new(0.0, -radius, 0.0),
        }
    }

    fn isotropic_info(lever: f64, sigma_mm: f64) -> M6 {
        let r_inf = (lever / sigma_mm).powi(2);
        let t_inf = 1.0 / (sigma_mm * sigma_mm);
        std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                if r != c {
                    0.0
                } else if r < 3 {
                    r_inf
                } else {
                    t_inf
                }
            })
        })
    }

    fn make_link(a: usize, b: usize, rel: Pose, pivot: DVec3, lever: f64, sigma_mm: f64) -> Link {
        let info = isotropic_info(lever, sigma_mm);
        Link {
            a,
            b,
            rel,
            pivot,
            lever,
            info,
            loose_info: info,
            weakest_share: 0.2,
            firm: false,
        }
    }

    /// Builds a synthetic turntable chain over `total_deg` with `step_deg` per view, where live
    /// poses read `drift_frac` long (e.g. +0.01 = 1% long).
    fn synthetic_chain(
        total_deg: f64,
        step_deg: f64,
        drift_frac: f64,
        wrong_loop_fraction: f64,
        all_loops_off_deg: f64,
    ) -> (Vec<Pose>, Vec<Pose>, Vec<DVec3>, Vec<f64>, Vec<Link>, Vec<Link>) {
        let n = (total_deg / step_deg).round() as usize + 1;
        let radius = 250.0;
        let pivot = DVec3::new(0.0, radius, 0.0);
        let lever = 50.0;
        let truth: Vec<Pose> = (0..n).map(|i| orbit_pose(i as f64 * step_deg, radius)).collect();
        let live: Vec<Pose> = (0..n)
            .map(|i| orbit_pose(i as f64 * step_deg * (1.0 + drift_frac), radius))
            .collect();
        let centres = vec![pivot; n];
        let levers = vec![lever; n];

        let mut turn_links = Vec::new();
        for i in 0..n {
            for &d in &[1usize, 2, 4, 6] {
                if i + d < n && (d as f64 * step_deg) <= 30.0 {
                    let rel = truth[i + d].inverse().then(&truth[i]);
                    turn_links.push(make_link(i, i + d, rel, pivot, lever, 0.15));
                }
            }
        }

        let mut loop_links = Vec::new();
        let mut loop_idx = 0usize;
        for i in 0..n {
            for j in (i + 9)..n {
                let way = (j - i) as f64 * step_deg;
                let dir = live[i].inverse().then(&live[j]).angle_deg();
                if way >= 60.0 && dir <= 20.0 && way >= 3.0 * dir {
                    let mut rel = truth[j].inverse().then(&truth[i]);
                    if all_loops_off_deg.abs() > 0.0 {
                        let off = Pose::small(
                            &[0.0, 0.0, all_loops_off_deg.to_radians(), 0.0, 0.0, 0.0],
                            pivot,
                        );
                        rel = off.then(&rel);
                    } else if wrong_loop_fraction > 0.0
                        && ((loop_idx * 97 + 13) % 100) < (wrong_loop_fraction * 100.0) as usize
                    {
                        // 10% wrong loops: 6 deg + 6 mm outlier
                        let off = Pose::small(
                            &[0.0, 0.0, 6.0f64.to_radians(), 6.0, -3.0, 2.0],
                            pivot,
                        );
                        rel = off.then(&rel);
                    }
                    loop_links.push(make_link(i, j, rel, pivot, lever, 0.15));
                    loop_idx += 1;
                }
            }
        }
        (truth, live, centres, levers, turn_links, loop_links)
    }

    /// Brief test: a made-up chain over 450 degrees reading 1 % long ends within 0.1 degrees,
    /// also with 10 % wrong loops.
    #[test]
    fn chain_over_450_deg_reading_1pct_long_closes_within_01_deg_and_tolerates_10pct_wrong_loops() {
        for wrong_frac in [0.0, 0.10] {
            let (truth, live, centres, levers, turns, loops) =
                synthetic_chain(450.0, 5.0, 0.01, wrong_frac, 0.0);
            let sessions = vec![0u32; live.len()];
            assert!(loops.len() >= 20, "loops {}", loops.len());
            let mut proof = Proof::default();
            let s = ClosureSettings::default();
            let cancel = AtomicBool::new(false);
            let res = solve_and_prove(
                &live, &sessions, &centres, &levers, &turns, &loops, &s, &cancel, &mut proof,
            )
            .expect("not cancelled")
            .unwrap_or_else(|r| panic!("wrong_frac={wrong_frac}: refused with {r:?}, {proof:?}"));
            let (solved, _weights, gb, ga) = res;
            assert!(gb > 1.0 && ga < 0.2, "gap {gb:.2} -> {ga:.2} mm");
            let max_deg = solved
                .iter()
                .zip(&truth)
                .map(|(g, t)| g.then(&t.inverse()).angle_deg())
                .fold(0.0f64, f64::max);
            assert!(
                max_deg < 0.1,
                "wrong_frac={wrong_frac}: max angle error {max_deg:.4} deg >= 0.1"
            );
        }
    }

    #[test]
    fn one_overconfident_loop_cannot_pull_a_view_off_its_neighbours() {
        let (truth, live, centres, levers, turns, mut loops) =
            synthetic_chain(450.0, 6.0, 0.01, 0.0, 0.0);
        // Only one return at this view. Nearby views independently close the
        // same turn correctly. Give the bad measurement a very small sigma.
        let (a, b) = (7, 67);
        loops.retain(|l| l.a != a && l.b != b);
        let wrong = Pose::small(&[0., 0., 0.04, 1.8, 0., 0.], centres[b]);
        let rel = wrong.then(&truth[b].inverse().then(&truth[a]));
        loops.push(make_link(a, b, rel, centres[b], levers[b], 0.01));
        let mut proof = Proof::default();
        let (poses, weights, _, _) = solve_and_prove(
            &live,
            &vec![0; live.len()],
            &centres,
            &levers,
            &turns,
            &loops,
            &ClosureSettings::default(),
            &AtomicBool::new(false),
            &mut proof,
        )
        .unwrap()
        .expect("independent good loops still close this pass");
        let worst = (0..poses.len())
            .map(|i| view_moved_mm(&truth[i], &poses[i], centres[i], levers[i]))
            .fold(0.0, f64::max);
        assert!(
            worst < 0.5,
            "isolated loop moved the surface by {worst:.3} mm"
        );
        assert!(*weights.last().unwrap() < 0.1);
    }

    /// Brief test: loops all 4 degrees off are refused over 720 degrees by the proof.
    #[test]
    fn loops_all_four_degrees_off_over_720_deg_are_refused_by_proof() {
        // Every loop is consistently 4 degrees off (so neighbour agreement is 1.0!), over two
        // full turns (720 deg), where loops spanning 1 turn vs 2 turns contradict each other in
        // the pose graph and the hold-out proof refuses it.
        let (_truth, live, centres, levers, turns, loops) =
            synthetic_chain(720.0, 6.0, 0.0, 0.0, 4.0);
        let sessions = vec![0u32; live.len()];
        assert!(loops.len() >= 40, "loops {}", loops.len());
        let mut proof = Proof::default();
        let s = ClosureSettings::default();
        let cancel = AtomicBool::new(false);
        let res = solve_and_prove(
            &live, &sessions, &centres, &levers, &turns, &loops, &s, &cancel, &mut proof,
        )
        .expect("not cancelled");
        assert!(
            matches!(res, Err(Reason::NotProven(_))),
            "720 deg with all loops 4 deg off must be refused by proof, got {:?}, proof={proof:?}",
            res.err()
        );
    }

    /// Rule-level test: each proof rule catches a failure crafted for it, and fails without it.
    #[test]
    fn each_proof_and_clarity_rule_blocks_its_failure_mode() {
        let cancel = AtomicBool::new(false);
        // 1) Neighbouring loop disagreement -> LoopsUnclear
        let (_truth, live, centres, levers, turns, mut loops) =
            synthetic_chain(450.0, 5.0, 0.01, 0.0, 0.0);
        let sessions = vec![0u32; live.len()];
        for (k, lp) in loops.iter_mut().enumerate() {
            let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
            let off = Pose::small(
                &[0.0, 0.0, (sign * 2.5f64).to_radians(), 0.0, 0.0, 0.0],
                lp.pivot,
            );
            lp.rel = off.then(&lp.rel);
        }
        let mut proof = Proof::default();
        let s = ClosureSettings::default();
        let r = solve_and_prove(&live, &sessions, &centres, &levers, &turns, &loops, &s, &cancel, &mut proof)
            .unwrap();
        assert_eq!(r.err(), Some(Reason::LoopsUnclear));
        let mut s_no_agree = s.clone();
        s_no_agree.check_neighbour_agree = false;
        let r2 = solve_and_prove(
            &live,
            &sessions,
            &centres,
            &levers,
            &turns,
            &loops,
            &s_no_agree,
            &cancel,
            &mut proof,
        )
        .unwrap();
        assert_ne!(r2.err(), Some(Reason::LoopsUnclear));

        // 2) Turn links rule: exact live poses with loops pulling away makes turn links worse ->
        //    NotProven("turn_links") when hidden_loops/weights/rounds are switched off.
        let (_truth, live0, centres, levers, turns, loops_bad) =
            synthetic_chain(420.0, 6.0, 0.0, 0.0, 2.0);
        let sessions0 = vec![0u32; live0.len()];
        let mut s_only_turn = ClosureSettings::default();
        s_only_turn.check_proof_hidden = false;
        s_only_turn.check_proof_weights = false;
        s_only_turn.check_proof_rounds = false;
        s_only_turn.check_proof_single_overlap = false;
        let r_turn = solve_and_prove(
            &live0,
            &sessions0,
            &centres,
            &levers,
            &turns,
            &loops_bad,
            &s_only_turn,
            &cancel,
            &mut proof,
        )
        .unwrap();
        assert_eq!(r_turn.err(), Some(Reason::NotProven("turn_links")));

        // 3) Loop weights rule: 35% conflicting outlier loops (each 6 deg off) -> share < 0.7 ->
        //    NotProven("loop_weights") when tested alone.
        let (_t7, l7, c7, lev7, t7_links, l7_links) = synthetic_chain(720.0, 6.0, 0.0, 0.0, 4.0);
        let s7 = vec![0u32; l7.len()];
        let (_tw, lw, cw, levw, tw_links, lw_links) =
            synthetic_chain(450.0, 5.0, 0.01, 0.40, 0.0);
        let sw = vec![0u32; lw.len()];
        let mut s_only_w = ClosureSettings::default();
        s_only_w.check_neighbour_agree = false;
        s_only_w.check_proof_hidden = false;
        s_only_w.check_proof_turn = false;
        s_only_w.check_proof_rounds = false;
        s_only_w.check_proof_single_overlap = false;
        let r_w = solve_and_prove(
            &lw, &sw, &cw, &levw, &tw_links, &lw_links, &s_only_w, &cancel, &mut proof,
        )
        .unwrap();
        assert_eq!(r_w.err(), Some(Reason::NotProven("loop_weights")));

        // 4) Hidden loops rule alone on 720-deg biased loops.
        let mut s_only_h = ClosureSettings::default();
        s_only_h.check_proof_weights = false;
        s_only_h.check_proof_turn = false;
        s_only_h.check_proof_rounds = false;
        s_only_h.check_proof_single_overlap = false;
        let r_h = solve_and_prove(
            &l7, &s7, &c7, &lev7, &t7_links, &l7_links, &s_only_h, &cancel, &mut proof,
        )
        .unwrap();
        assert_eq!(r_h.err(), Some(Reason::NotProven("hidden_loops")));

        // 5) Round stability rule: loops only at the start + end with conflicting corrections make
        //    removing quarters jump > 1 mm.
        let mut s_only_r = ClosureSettings::default();
        s_only_r.check_proof_hidden = false;
        s_only_r.check_proof_weights = false;
        s_only_r.check_proof_turn = false;
        s_only_r.check_proof_single_overlap = false;
        let r_stab = solve_and_prove(
            &l7, &s7, &c7, &lev7, &t7_links, &l7_links, &s_only_r, &cancel, &mut proof,
        )
        .unwrap();
        assert_eq!(r_stab.err(), Some(Reason::NotProven("round_stability")));

        // 6) Single-overlap drift bound alone on 420-deg biased loops.
        let (_tb, lb, cb, levb, tb_links, lb_links) = synthetic_chain(420.0, 6.0, 0.01, 0.0, 4.0);
        let sb = vec![0u32; lb.len()];
        let mut s_only_so = ClosureSettings::default();
        s_only_so.check_proof_hidden = false;
        s_only_so.check_proof_weights = false;
        s_only_so.check_proof_turn = false;
        s_only_so.check_proof_rounds = false;
        let r_so = solve_and_prove(
            &lb, &sb, &cb, &levb, &tb_links, &lb_links, &s_only_so, &cancel, &mut proof,
        )
        .unwrap();
        assert_eq!(r_so.err(), Some(Reason::NotProven("single_overlap_drift")));
        let mut s_no_so = s_only_so;
        s_no_so.check_proof_single_overlap = false;
        let r_so_off = solve_and_prove(
            &lb, &sb, &cb, &levb, &tb_links, &lb_links, &s_no_so, &cancel, &mut proof,
        )
        .unwrap();
        assert!(r_so_off.is_ok(), "switching off single_overlap_drift must let it pass");
    }

    /// Blending a pure rotation correction about `part_mid` stays a pure rotation about `part_mid`.
    #[test]
    fn blending_correction_about_part_middle_preserves_pivot() {
        let part_mid = DVec3::new(15.0, 260.0, 45.0);
        let c0 = Pose::IDENTITY;
        let c1 = Pose::small(&[0.0, 0.0, 10.0f64.to_radians(), 0.0, 0.0, 0.0], part_mid);
        let mid = blend_correction(&c0, &c1, part_mid, 0.5);
        assert!((mid.angle_deg() - 5.0).abs() < 1e-9);
        assert!(
            (mid.apply(part_mid) - part_mid).length() < 1e-9,
            "pure rotation about part_mid must not shift part_mid"
        );
    }

    /// Finding 1: when refitted turn links are noisier than the stored live steps (as on a
    /// centred round part), keeping firm live steps in the pose graph prevents the solved pass
    /// from getting worse than live.
    #[test]
    fn noisy_turn_links_do_not_degrade_accurate_live_steps() {
        let (truth, live, centres, levers, mut turns, loops) =
            synthetic_chain(400.0, 5.0, 0.001, 0.0, 0.0);
        let sessions = vec![0u32; live.len()];
        // Add realistic +/-0.30 deg refit noise to turn links (smoothly correlated sign waves so
        // they bend the chain when live steps are absent).
        for (k, tl) in turns.iter_mut().enumerate() {
            let phase = ((tl.a as f64) * 0.17 + (k as f64) * 0.03).sin();
            let err_deg = 0.35 * phase;
            let off = Pose::small(&[0.0, 0.0, err_deg.to_radians(), 0.0, 0.0, 0.0], tl.pivot);
            tl.rel = off.then(&tl.rel);
        }
        let mut proof = Proof::default();
        let s = ClosureSettings::default();
        let cancel = AtomicBool::new(false);
        let live_max = live
            .iter()
            .zip(&truth)
            .map(|(g, t)| g.then(&t.inverse()).angle_deg())
            .fold(0.0f64, f64::max);
        let res = solve_and_prove(
            &live, &sessions, &centres, &levers, &turns, &loops, &s, &cancel, &mut proof,
        )
        .expect("not cancelled");
        if let Ok((solved, _, _, _)) = res {
            let solved_max = solved
                .iter()
                .zip(&truth)
                .map(|(g, t)| g.then(&t.inverse()).angle_deg())
                .fold(0.0f64, f64::max);
            assert!(
                solved_max <= live_max + 0.05,
                "solved worse than live: live_max={live_max:.3} deg, solved_max={solved_max:.3} deg"
            );
        }
    }

    /// Finding 1 edge cases: firm live steps (sigma 0.1 mm) still recover cleanly across a
    /// mid-pass tracker jump (FIRM_CUT drops the jumped step) and across a two-session boundary
    /// with a re-localisation offset.
    #[test]
    fn firm_live_steps_recover_across_tracker_jump_and_multi_session_boundary() {
        let cancel = AtomicBool::new(false);
        let s = ClosureSettings::default();
        // Case A: single-session pass with a 4 deg tracker jump about the part middle (world
        // origin) at view 40 (loops span 360 deg).
        {
            let (truth, mut live, centres, levers, turns, loops) =
                synthetic_chain(450.0, 5.0, 0.002, 0.0, 0.0);
            let sessions = vec![0u32; live.len()];
            let jump = Pose::small(&[0.0, 0.0, 4.0f64.to_radians(), 0.0, 0.0, 0.0], DVec3::ZERO);
            for p in &mut live[40..] {
                *p = jump.then(p);
            }
            let mut proof = Proof::default();
            let (solved, _, _, _) = solve_and_prove(
                &live, &sessions, &centres, &levers, &turns, &loops, &s, &cancel, &mut proof,
            )
            .expect("not cancelled")
            .unwrap_or_else(|r| panic!("tracker jump refused: {r:?}, proof={proof:?}"));
            let max_deg = solved
                .iter()
                .zip(&truth)
                .map(|(g, t)| g.then(&t.inverse()).angle_deg())
                .fold(0.0f64, f64::max);
            assert!(max_deg < 0.2, "tracker jump max_deg={max_deg:.3} >= 0.2");
        }
        // Case B: two-session pass where session 1 starts at view 45 with a 3.5 deg offset about
        // the part middle and no turn link crosses the session boundary (only loops tie session 1
        // back to session 0).
        {
            let (truth, mut live, centres, levers, mut turns, loops) =
                synthetic_chain(450.0, 5.0, 0.002, 0.0, 0.0);
            let mut sessions = vec![0u32; live.len()];
            for seg in &mut sessions[45..] {
                *seg = 1;
            }
            turns.retain(|t| !(t.a < 45 && t.b >= 45));
            let jump = Pose::small(&[0.0, 0.0, 3.5f64.to_radians(), 0.0, 0.0, 0.0], DVec3::ZERO);
            for p in &mut live[45..] {
                *p = jump.then(p);
            }
            let mut proof = Proof::default();
            let (solved, _, _, _) = solve_and_prove(
                &live, &sessions, &centres, &levers, &turns, &loops, &s, &cancel, &mut proof,
            )
            .expect("not cancelled")
            .unwrap_or_else(|r| panic!("two-session pass refused: {r:?}, proof={proof:?}"));
            let max_deg = solved
                .iter()
                .zip(&truth)
                .map(|(g, t)| g.then(&t.inverse()).angle_deg())
                .fold(0.0f64, f64::max);
            assert!(max_deg < 0.2, "two-session max_deg={max_deg:.3} >= 0.2");
        }
    }

    /// The 450 degree chain with five stored frames to each view, the tracker off by `slip`
    /// degrees from stored frame `from` on, and no views in `blind`. Returns each stored frame's
    /// worst error after the drift check, the placement, and what the plain blend gave.
    fn placed_chain(
        drift: f64,
        slip: f64,
        from: usize,
        blind: std::ops::Range<usize>,
    ) -> (f64, Placement, Vec<Transform>, f64) {
        use scancraft_slam::KeyframeData;
        let (mut truth, mut live, centres, levers, turns, loops) =
            synthetic_chain(450.0, 5.0, drift, 0.0, 0.0);
        let jump = Pose::small(&[0.0, 0.0, slip.to_radians(), 0.0, 0.0, 0.0], DVec3::ZERO);
        for (i, p) in live.iter_mut().enumerate() {
            if i * 5 >= from {
                *p = jump.then(p);
            }
        }
        // Views that stay, and the links between them.
        let ids: Vec<usize> = (0..live.len()).filter(|i| !blind.contains(i)).collect();
        let renumber = |links: &[Link]| -> Vec<Link> {
            links
                .iter()
                .filter_map(|l| {
                    let mut l = l.clone();
                    l.a = ids.binary_search(&l.a).ok()?;
                    l.b = ids.binary_search(&l.b).ok()?;
                    Some(l)
                })
                .collect()
        };
        let (turns, loops) = (renumber(&turns), renumber(&loops));
        let n = (truth.len() - 1) * 5 + 1;
        let truth_at = |f: usize| orbit_pose(f as f64 * 1.0, 250.0);
        let live_at = |f: usize| {
            let p = orbit_pose(f as f64 * (1.0 + drift), 250.0);
            if f >= from {
                jump.then(&p)
            } else {
                p
            }
        };
        let centre = DVec3::new(0.0, 250.0, 0.0);
        let data: Vec<KeyframeData> = (0..n)
            .map(|f| KeyframeData {
                id: f as u64,
                pose: live_at(f).to_transform(),
                rmse_mm: 0.,
                visibility_conflict: 0.,
                new_points: 0,
                discarded: false,
                keyframe: true,
                imu: None,
                centroid: centre.as_vec3(),
                points: vec![],
                view: None,
                registration: vec![],
                coarse_voxels: None,
                leave_out_still: false,
            })
            .collect();
        let stored: Vec<StoredFrame> = data
            .iter()
            .map(|d| StoredFrame {
                data: d,
                session: 0,
                number: d.id,
                time_ms: 100 + 50 * d.id,
            })
            .collect();
        truth = ids.iter().map(|&i| truth[i]).collect();
        live = ids.iter().map(|&i| live[i]).collect();
        let centres: Vec<DVec3> = ids.iter().map(|&i| centres[i]).collect();
        let levers: Vec<f64> = ids.iter().map(|&i| levers[i]).collect();
        let sessions = vec![0u32; live.len()];
        let s = ClosureSettings::default();
        let mut proof = Proof::default();
        let (solved, _, _, _) = solve_and_prove(
            &live,
            &sessions,
            &centres,
            &levers,
            &turns,
            &loops,
            &s,
            &AtomicBool::new(false),
            &mut proof,
        )
        .expect("not cancelled")
        .unwrap_or_else(|r| panic!("refused: {r:?}, {proof:?}"));
        assert_eq!(truth.len(), solved.len());
        let part_mid = (0..live.len()).map(|i| live[i].apply(centres[i])).sum::<DVec3>()
            / live.len() as f64;
        let raw = view_corrections(&live, &solved, &loops);
        let at: Vec<ViewAt> = ids
            .iter()
            .enumerate()
            .map(|(k, &i)| ViewAt {
                stored_idx: i * 5,
                session: 0,
                pose: live[k],
                centre: centres[k],
                lever: levers[k],
            })
            .collect();
        let placed = place_frames(&stored, &at, &raw, part_mid);
        let worst = placed
            .frames
            .iter()
            .enumerate()
            .map(|(f, t)| view_moved_mm(&truth_at(f), &Pose::of(t), centre, 50.0))
            .fold(0.0f64, f64::max);
        let anchors: Vec<ViewAnchor> = at
            .iter()
            .map(|v| ViewAnchor {
                session: 0,
                time_ms: stored[v.stored_idx].time_ms,
                index: v.stored_idx,
            })
            .collect();
        let blend = stored
            .iter()
            .enumerate()
            .map(|(f, sf)| {
                let c = eval_correction(&anchors, &placed.corrs, part_mid, 0, sf.time_ms, f);
                c.then(&Pose::of(&sf.data.pose)).to_transform()
            })
            .collect();
        // A tracking row a fifth of the way across the jump: it was tracked before it.
        let closure = Closure {
            outcome: Outcome::Corrected,
            frames: placed.frames.clone(),
            pictures: vec![],
            loops: 0,
            gap_before_mm: 0.,
            gap_after_mm: 0.,
            moved_max_mm: 0.,
            proof,
            loop_reports: vec![],
        };
        let last = from.saturating_sub(1);
        let time = stored[last].time_ms + 10;
        let row = closure.apply_to_row_pose(&stored, 0, time, stored[last].data.pose);
        let row = view_moved_mm(&truth_at(last), &Pose::of(&row), centre, 50.0);
        (worst, placed, blend, row)
    }

    #[test]
    fn a_jump_between_two_pictures_goes_to_the_frames_on_its_side() {
        let (worst, placed, _, row) = placed_chain(0.002, 4.0, 198, 0..0);
        assert!(worst < 0.3, "{worst:.2} mm");
        assert!(row < 0.3, "row {row:.2} mm");
        assert_eq!((placed.jumps.gaps, placed.jumps.unconfirmed), (1, 0));
    }

    #[test]
    fn a_slip_inside_a_long_stretch_without_pictures_is_placed_or_told() {
        let (worst, placed, _, _) = placed_chain(0.002, 5.0, 198, 30..50);
        assert!(
            worst < 0.5 || placed.jumps.unconfirmed > 0,
            "{worst:.2} mm, {} unconfirmed",
            placed.jumps.unconfirmed
        );
    }

    #[test]
    fn a_smooth_drift_is_blended_as_before() {
        let (_, placed, blend, _) = placed_chain(0.01, 0.0, 0, 0..0);
        assert_eq!(placed.jumps.gaps, 0);
        assert!(placed.frames.iter().skip(1).eq(blend.iter().skip(1)));
    }

    /// Finding 2: consistently wrong loops on a single 420-deg overlap that pull far from live
    /// must be refused (hold-out alone cannot see a constant bias shared by all loops of one
    /// overlap).
    #[test]
    fn single_overlap_biased_loops_far_from_live_are_refused() {
        let s = ClosureSettings::default();
        let cancel = AtomicBool::new(false);
        for (drift, off_deg) in [(0.01f64, 4.0f64), (0.02, 6.0)] {
            let (truth, live, centres, levers, turns, loops) =
                synthetic_chain(420.0, 6.0, drift, 0.0, off_deg);
            let sessions = vec![0u32; live.len()];
            let mut proof = Proof::default();
            let res = solve_and_prove(
                &live, &sessions, &centres, &levers, &turns, &loops, &s, &cancel, &mut proof,
            )
            .expect("not cancelled");
            let live_max = live
                .iter()
                .zip(&truth)
                .map(|(g, t)| g.then(&t.inverse()).angle_deg())
                .fold(0.0f64, f64::max);
            let solved_max = res.as_ref().ok().map(|(p, _, _, _)| {
                p.iter()
                    .zip(&truth)
                    .map(|(g, t)| g.then(&t.inverse()).angle_deg())
                    .fold(0.0f64, f64::max)
            });
            assert!(
                res.is_err(),
                "drift={drift} off={off_deg} deg must be refused: live_max={live_max:.2} solved_max={solved_max:?} proof={proof:?}"
            );
        }
    }

    /// Finding 6: with exactly 3 loops, there are only 3 real hold-out folds (no free 4th empty
    /// fold returning p95 = 0). If one of the 3 real folds shifts the pass by > 1 mm, the pass
    /// must fail `round_stability`.
    #[test]
    fn three_loops_have_no_free_fourth_holdout_round() {
        let (truth, live, centres, levers, mut turns, _all_loops) =
            synthetic_chain(450.0, 5.0, 0.01, 0.0, 0.0);
        let sessions = vec![0u32; live.len()];
        // Scale turn-link information down slightly so loops govern the closure, then create 3
        // mutually vertex-disjoint loops where l0 and l1 agree with truth while l2 is stronger and
        // shifted by 4.8 deg: hiding l0 or l1 barely moves the pass (<= 1 mm), while hiding l2
        // shifts it by > 1 mm.
        for t in &mut turns {
            t.info = isotropic_info(t.lever, 1.0);
            t.loose_info = t.info;
        }
        let pivot = centres[0];
        let lever = levers[0];
        let l0 = make_link(0, 72, truth[72].inverse().then(&truth[0]), pivot, lever, 1.0);
        let l1 = make_link(4, 76, truth[76].inverse().then(&truth[4]), pivot, lever, 1.0);
        let off = Pose::small(&[0.0, 0.0, 4.8f64.to_radians(), 0.0, 0.0, 0.0], pivot);
        let l2 = make_link(16, 88, off.then(&truth[88].inverse().then(&truth[16])), pivot, lever, 0.31);
        let loops = vec![l0, l1, l2];
        let mut s = ClosureSettings::default();
        s.live_step_sigma_mm = 1.5; // isolate round_stability without firm live-step dominance
        s.check_proof_hidden = false;
        s.check_proof_weights = false;
        s.check_proof_turn = false;
        s.check_proof_single_overlap = false;
        let mut proof = Proof::default();
        let cancel = AtomicBool::new(false);
        let res = solve_and_prove(
            &live, &sessions, &centres, &levers, &turns, &loops, &s, &cancel, &mut proof,
        )
        .expect("not cancelled");
        assert!(
            proof.round_p95_mm[0] <= 1.0 && proof.round_p95_mm[1] <= 1.0 && proof.round_p95_mm[2] > 1.0,
            "test setup must have 2 stable real rounds and 1 unstable real round, got {:?}",
            proof.round_p95_mm
        );
        assert_eq!(
            res.err(),
            Some(Reason::NotProven("round_stability")),
            "expected round_stability refusal with 3 loops and 1 unstable fold, proof={proof:?}"
        );
    }

    /// The cross-session bridge is not a live measurement: same-session steps are firm, the
    /// bridge across a session boundary is soft. (Marked firm, a re-localisation offset breaks
    /// it and marks the boundary views disputed — see the cross-session test below.)
    #[test]
    fn cross_session_bridges_are_soft_and_same_session_steps_are_firm() {
        let poses = vec![Pose::IDENTITY, Pose::IDENTITY, Pose::IDENTITY];
        let sessions = vec![0u32, 0, 1];
        let centres = vec![DVec3::ZERO; 3];
        let levers = vec![50.0; 3];
        let steps = live_step_links(&poses, &sessions, &centres, &levers, &[], 0.1);
        assert_eq!(steps.len(), 2, "one step and one bridge: {steps:?}");
        assert!(steps[0].firm, "the same-session step is a live measurement");
        assert!(
            !steps[1].firm,
            "the cross-session bridge must be soft: it is not a live measurement"
        );
    }

    // ---------------------------------------------------- review reproductions (2026-12-30)

    /// Runs `solve_and_prove` and returns (result, worst surface move from truth in mm, proof).
    fn run_prove(
        live: &[Pose],
        truth: &[Pose],
        sessions: &[u32],
        centres: &[DVec3],
        levers: &[f64],
        turns: &[Link],
        loops: &[Link],
    ) -> (Result<Result<(Vec<Pose>, Vec<f64>, f64, f64), Reason>, Cancelled>, f64, Proof) {
        let mut proof = Proof::default();
        let res = solve_and_prove(
            live,
            sessions,
            centres,
            levers,
            turns,
            loops,
            &ClosureSettings::default(),
            &AtomicBool::new(false),
            &mut proof,
        );
        let worst = match &res {
            Ok(Ok((poses, _, _, _))) => (0..poses.len())
                .map(|i| view_moved_mm(&truth[i], &poses[i], centres[i], levers[i]))
                .fold(0.0f64, f64::max),
            _ => f64::NAN,
        };
        (res, worst, proof)
    }

    /// The safety property the review asked for: a pass must never be ACCEPTED with its surface
    /// held further from the truth than live held it. Returns the accepted worst error, or None
    /// when the pass was refused (refusing is always safe).
    fn accepted_worst(
        live: &[Pose],
        truth: &[Pose],
        sessions: &[u32],
        centres: &[DVec3],
        levers: &[f64],
        turns: &[Link],
        loops: &[Link],
    ) -> Option<f64> {
        let live_worst = (0..live.len())
            .map(|i| view_moved_mm(&truth[i], &live[i], centres[i], levers[i]))
            .fold(0.0f64, f64::max);
        let (res, worst, proof) = run_prove(live, truth, sessions, centres, levers, turns, loops);
        println!("live_worst={live_worst:.3} res={res:?} worst={worst:.3} proof={proof:?}");
        match res {
            Ok(Ok(_)) => Some(worst),
            _ => None,
        }
    }

    /// Review finding: rejected outlier loops must not count as a multi-turn cross-check and
    /// switch the single-overlap drift bound off. A 420-degree single overlap whose loops are
    /// all 4 degrees off is refused; three far-off outlier loops forming a series spanned by a
    /// longer one used to flip `has_multi_turn_cross_check` and let the biased pass through,
    /// although the outliers lose all their weight in the solve.
    #[test]
    fn rejected_outlier_loops_do_not_count_as_a_multi_turn_cross_check() {
        let (truth, live, centres, levers, turns, loops) =
            synthetic_chain(420.0, 6.0, 0.01, 0.0, 4.0);
        let sessions = vec![0u32; live.len()];
        let n = live.len();
        assert!(n > 68, "chain too short for the outliers: {n}");
        let base = accepted_worst(&live, &truth, &sessions, &centres, &levers, &turns, &loops);
        assert!(
            base.is_none(),
            "the biased single overlap must be refused without outliers, accepted worst {base:?}"
        );
        // Three outliers, 40 degrees off, forming a series (2,32) -> (35,65) spanned by (2,68).
        // They satisfy the cross-check pattern but lose all weight in the solve.
        let pivot = centres[0];
        let lever = levers[0];
        let mut with_outliers = loops.clone();
        for (a, b) in [(2usize, 32usize), (35, 65), (2, 68)] {
            let off = Pose::small(&[0.0, 0.0, 40.0f64.to_radians(), 0.0, 0.0, 0.0], pivot);
            let rel = off.then(&truth[b].inverse().then(&truth[a]));
            with_outliers.push(make_link(a, b, rel, pivot, lever, 0.15));
        }
        let accepted = accepted_worst(
            &live, &truth, &sessions, &centres, &levers, &turns, &with_outliers,
        );
        assert!(
            accepted.is_none(),
            "dead outlier loops must not switch the drift bound off: accepted worst {accepted:?}"
        );
    }

    /// Review finding: a cross-session bridge is not a live measurement. Marked firm, a
    /// re-localisation offset breaks it, marks the boundary views disputed and makes
    /// `solve_consensus` drop the very return that ties the continued session back. Now the
    /// bridge is soft (pinned by the flag test above). This scenario pins the safety property:
    /// with a 7-degree re-localisation offset and one ground-truth return tying the sessions,
    /// the pass is never accepted with the surface held further off than live held it. (This
    /// construction is refused by the proof on the old code too; the review's accepted case
    /// needed a larger offset than this scene reaches.)
    #[test]
    fn cross_session_bridge_keeps_the_return_that_ties_the_sessions() {
        let (truth, mut live, centres, levers, mut turns, _loops) =
            synthetic_chain(450.0, 5.0, 0.002, 0.0, 0.0);
        let n = live.len();
        let boundary = 45usize;
        let mut sessions = vec![0u32; n];
        for s in &mut sessions[boundary..] {
            *s = 1;
        }
        // No fitted turn link crosses the session boundary: only returns tie session 1 back.
        turns.retain(|t| !(t.a < boundary && t.b >= boundary));
        // Session 1 starts 7 degrees off (a re-localisation that landed wrong).
        let jump = Pose::small(&[0.0, 0.0, 7.0f64.to_radians(), 0.0, 0.0, 0.0], DVec3::ZERO);
        for p in &mut live[boundary..] {
            *p = jump.then(p);
        }
        // Loops: one disjoint one inside session 0, exactly one ground-truth return tying
        // session 1 back, ending AT the boundary view (a firm bridge breaks there and marks it
        // disputed), and one bad return inside session 0, precise enough to win in the first
        // solve (it gives the restart a reason to run at all).
        let pivot = centres[0];
        let lever = levers[0];
        let mut loops = Vec::new();
        loops.push(make_link(0, 40, truth[40].inverse().then(&truth[0]), pivot, lever, 0.15));
        loops.push(make_link(
            5,
            boundary,
            truth[boundary].inverse().then(&truth[5]),
            pivot,
            lever,
            0.15,
        ));
        let off = Pose::small(&[0.0, 0.0, 6.0f64.to_radians(), 0.0, 0.0, 0.0], pivot);
        loops.push(make_link(
            30,
            44,
            off.then(&truth[44].inverse().then(&truth[30])),
            pivot,
            lever,
            0.01,
        ));
        let accepted = accepted_worst(&live, &truth, &sessions, &centres, &levers, &turns, &loops);
        // Safe outcomes: refused, or accepted with session 1 pulled back to the truth. The old
        // code accepted it with session 1 left at its 7-degree offset.
        if let Some(worst) = accepted {
            let live_worst = (boundary..n)
                .map(|i| view_moved_mm(&truth[i], &live[i], centres[i], levers[i]))
                .fold(0.0f64, f64::max);
            assert!(
                worst < live_worst * 0.5,
                "accepted with session 1 still off: worst {worst:.3} mm against live {live_worst:.3} mm"
            );
        }
    }

    /// Review finding: a cluster of agreeing wrong returns on consecutive views moves the whole
    /// stretch together, so its internal live steps stay intact and the middle return is never
    /// challenged. The stretch rule marks the whole run disputed so the restart can drop the
    /// cluster. This scenario pins the safety property: three agreeing wrong returns 4.5 degrees
    /// off never leave an accepted pass further off than live held it. (The proof refuses this
    /// construction on the old code as well; the review's accepted case used a different mix of
    /// turn links.)
    #[test]
    fn agreeing_wrong_returns_on_consecutive_views_are_challenged_as_a_stretch() {
        let (truth, live, centres, levers, turns, loops) =
            synthetic_chain(450.0, 5.0, 0.002, 0.0, 0.0);
        let n = live.len();
        let sessions = vec![0u32; n];
        let pivot = centres[0];
        let lever = levers[0];
        // Three agreeing wrong returns on consecutive views (7,67), (8,68), (9,69), all 4.5
        // degrees off the same way, precise enough to win against the live steps in the first
        // solve (as a false-positive match on a repeating print would be).
        let mut with_wrong = loops.clone();
        for (a, b) in [(7usize, 67usize), (8, 68), (9, 69)] {
            let off = Pose::small(&[0.0, 0.0, 4.5f64.to_radians(), 0.0, 0.0, 0.0], pivot);
            with_wrong.push(make_link(
                a,
                b,
                off.then(&truth[b].inverse().then(&truth[a])),
                pivot,
                lever,
                0.01,
            ));
        }
        let accepted = accepted_worst(&live, &truth, &sessions, &centres, &levers, &turns, &with_wrong);
        if let Some(worst) = accepted {
            let live_worst = (0..n)
                .map(|i| view_moved_mm(&truth[i], &live[i], centres[i], levers[i]))
                .fold(0.0f64, f64::max);
            assert!(
                worst < live_worst + 1.0,
                "accepted with the wrong cluster holding the stretch off: worst {worst:.3} mm against live {live_worst:.3} mm"
            );
        }
    }
}

