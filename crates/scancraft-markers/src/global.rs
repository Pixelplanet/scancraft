//! Global Marker workflow (Revo's "Global Markers": scan the marker frame first, then the object
//! against it).
//!
//! Phase 1: track with a growing map and `record_observations: true`
//! ([`GlobalMarkerSession::phase1`]), then [`refine_map`] adjusts all marker positions and frame
//! poses jointly (least squares over every observation) and the map is saved as JSON.
//! Phase 2: load the map and track against it unchanged ([`GlobalMarkerSession::phase2`]).

pub mod pass_refine;

use crate::map::{MarkerMap, SharedMarkerMap};
use crate::tracker::{FrameObservation, MarkerTracker, MarkerTrackerConfig, SharedObservations};
use glam::Vec3;
use scancraft_core::Transform;
use scancraft_slam::kabsch::kabsch_align;
use std::collections::HashMap;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RefineReport {
    /// RMS distance between each observation (mapped by its frame pose) and its marker, mm.
    /// Of the raw capture state (before any refinement): with join candidates the first
    /// refinement's before, not the once-refined state's (review map-code-6: the doubtful
    /// warning was lost because the once-refined state always looks good).
    pub rms_before_mm: f32,
    /// The same over the observations kept (outliers left out), mm.
    pub rms_after_mm: f32,
    pub iterations: usize,
    /// Markers removed as seen too few times (`min_observations`), before or after the outliers
    /// were left out. With join candidates: the first refinement's count plus the final one's
    /// (review map-code-6). Joined entries are not counted here (they were joined, not pruned).
    pub pruned: usize,
    /// Observations left out as outliers (a sticker partly hidden or seen at a grazing angle
    /// measures its centre millimetres off).
    pub outliers: usize,
    /// Pairs of map entries joined as the same sticker before refining ([`join_doubles`]).
    pub joined: usize,
    /// Entries left out of the stored map by the weak-entry safety net ([`prune_weak_entries`]:
    /// few kept observations or residuals far above the map's median). Its own field, not part
    /// of `pruned`: `doubtful` keeps the meaning it was measured with (review map-code-6,
    /// map-code-9).
    pub weak_left_out: usize,
    /// Refinement rounds the joining spent after its first refinement (every case-2 trial; at
    /// most [`JOIN_MAX_ROUNDS`]).
    pub join_rounds: usize,
}

/// Candidate pairs for [`join_doubles`]: at most this far apart, mm. The tracker enters a new
/// marker only beyond `merge_mm` (5 mm) from an old one, so a real double can stand 5-12 mm from
/// its first entry before refining; real neighbours 8 mm apart must stay two, so distance alone
/// cannot decide - the trial refinement in [`join_doubles`] does.
pub const JOIN_CANDIDATE_MM: f32 = 12.0;
/// The diameters of two entries of the same sticker agree within this factor.
pub const JOIN_DIAMETER_RATIO: f32 = 1.5;
/// Case 1 (review map-code-5): the frames of both entries share at least this many OTHER
/// stickers (seen in at least one frame of each entry, not counting the pair itself). With the
/// common stickers tying both entries to the same frames, the once-refined map already decides:
/// two entries of one sticker lie within the noise of each other, two real stickers do not.
pub const JOIN_CASE1_SHARED_MIN: usize = 3;
/// Case 1: the two entries join when they lie within this many times the baseline refinement's
/// residual RMS of each other, and within [`JOIN_CASE1_ABS_MAX_MM`] mm absolutely. Measured on
/// the join test scenes (unit test `join_decision_separates_doubles_from_neighbours`): true
/// doubles refine to 0.02-0.3 mm apart, real neighbours 8 / 10 / 12 mm apart stay 7.9-12 mm
/// apart, so the factor 6 with the 1.0 mm cap separates them; when it cannot be told, two
/// entries are kept.
pub const JOIN_CASE1_RMS_FACTOR: f32 = 6.0;
/// Absolute cap of the case-1 entry distance, mm.
pub const JOIN_CASE1_ABS_MAX_MM: f32 = 1.0;
/// Case 2 (review map-code-5): a loop closure whose re-entered stickers are the only link
/// between their frames has no common stickers, so case 1 cannot decide. All candidate pairs
/// are then tested TOGETHER, and only when there are at least this many: with a single pair the
/// same trial wrongly joins stickers on the two faces of a plate (second reader: 10 of 10
/// maps), with three or more the joint refinement exposes a wrong pair.
pub const JOIN_CASE2_MIN_PAIRS: usize = 3;
/// Cap on the refinement rounds of one case-2 trial. The refinement without outlier rejection
/// converges slowly (the second reader measured ~17 ms per round for 6000 frames in the app's
/// event loop), so the rounds are capped.
pub const JOIN_CASE2_MAX_ROUNDS: usize = 25;
/// Cap on the drop-the-worst-pair repeats of one case-2 trial.
pub const JOIN_CASE2_MAX_DROPS: usize = 8;
/// Cap on the accepted case-2 batches of one [`join_doubles`] run (second review, finding 4:
/// the candidates are recomputed after every accepted batch, so a chain of re-entries joins
/// over several batches). Each accepted batch joins at least [`JOIN_CASE2_MIN_PAIRS`] entries,
/// so the map size bounds the loop anyway; the cap is a safety net.
pub const JOIN_CASE2_MAX_BATCHES: usize = 8;
/// Case 2 acceptance: the joint refinement without outlier rejection must bring the RMS back to
/// this many times the baseline refinement's residual RMS, and under [`JOIN_CASE2_ABS_MAX_MM`]
/// mm absolutely, and both sides of every pair must lie on the joined place within
/// [`JOIN_CASE2_SIDE_MM`] mm (their observation means, mapped by the refined poses, must
/// agree). Measured on the drifted-loop and plate scenes (unit test
/// `join_decision_separates_doubles_from_neighbours`): joined drifted doubles refine to
/// 0.05-0.4 mm RMS with both sides within 0.1-0.5 mm, stickers on the two faces of a plate stay
/// at half the plate thickness on both checks.
pub const JOIN_CASE2_RMS_FACTOR: f32 = 6.0;
/// Absolute cap of the accepted case-2 trial RMS, mm.
pub const JOIN_CASE2_ABS_MAX_MM: f32 = 0.6;
/// Absolute cap of the case-2 side distance (both sides of a pair on the joined place), mm.
pub const JOIN_CASE2_SIDE_MM: f32 = 1.0;
/// Case 2, for a pair that case 1 judged and refused (the frames of both share at least
/// [`JOIN_CASE1_SHARED_MIN`] other stickers): after the trial the two sides' mean places must lie
/// within this many mm of each other, or within the baseline residual RMS when that is larger.
/// Review markers-2: two stickers on opposite faces of a thin sheet are such pairs, and
/// [`JOIN_CASE2_SIDE_MM`] lets 2 mm pass. One pair over the limit refuses all of them. Measured
/// on simulated scenes (noise up to 0.3 mm): real loop doubles end up within about 0.3 mm
/// (0.17 mm up to 0.15 mm noise); sheets of 1 mm and thicker leave some pair at least 0.29 mm
/// apart. Sheets of 0.5 mm are not told apart.
pub const JOIN_CASE2_APART_MM: f32 = 0.25;
/// Refinement rounds one [`join_doubles`] run may spend after its first refinement, over all its
/// case-2 trials: without it, up to [`JOIN_CASE2_MAX_DROPS`] trials of
/// [`JOIN_CASE2_MAX_ROUNDS`] rounds for every batch, on the window's thread.
pub const JOIN_MAX_ROUNDS: usize = 100;

/// One candidate pair of map entries that might be the same sticker twice.
#[derive(Debug, Clone, Copy)]
struct Candidate {
    /// Ids of the two entries (not list positions: an accepted join removes an entry and
    /// shifts every later position — review map-code-2, 2026-12-24, 'the len is 11 but the
    /// index is 11').
    a: u32,
    b: u32,
    /// Distance between the entries, mm (nearest first).
    d: f32,
}

/// Finds map entries that are the same sticker seen twice and joins them, before the final
/// [`refine_map`].
///
/// A capture that moves fast drifts: a sticker already in the growing map is entered again under
/// a new id (the 2026-12-09 report §4.3: two ids 3.7 mm apart; the tracker adds a new entry only
/// beyond `merge_mm` = 5 mm, so doubles can stand 5-12 mm apart), and the refinement cannot join
/// two ids or close the loop. Distance alone cannot tell a double from two real neighbours 8 mm
/// apart, so two cases decide (review map-code-5, the second reader's proposal):
///
/// 1. the map is refined once without joining (the recorded poses of a drifted capture are off,
///    and a decision on them cannot tell a double from two neighbours);
/// 2. **case 1** — the frames of both entries share at least [`JOIN_CASE1_SHARED_MIN`] other
///    stickers: the common stickers tie both entries to the same frames, so the once-refined map
///    already decides. The pair joins when the two entries lie within the noise of each other
///    ([`JOIN_CASE1_RMS_FACTOR`] x the baseline residual RMS, capped at
///    [`JOIN_CASE1_ABS_MAX_MM`] mm);
/// 3. **case 2** — for loop closures: all candidate pairs still there, the ones case 1 refused
///    included (a real loop double can share three others and still stand millimetres apart after
///    the first refinement, and so can two real stickers on a thin sheet; for those the two sides
///    must also agree closely, [`JOIN_CASE2_APART_MM`]), are tested TOGETHER, only when there
///    are at least [`JOIN_CASE2_MIN_PAIRS`] (with a single pair the trial wrongly joins stickers on the
///    two faces of a plate). The pairs are joined on a copy, the whole map is refined WITHOUT
///    outlier rejection until it converges (capped at [`JOIN_CASE2_MAX_ROUNDS`] rounds — a wrong
///    join cannot look good by throwing its contradicting observations out), and the join is
///    accepted when the RMS is back at the noise level and both sides of every pair lie on the
///    joined place; if not, the worst pair is dropped and the trial repeats (capped at
///    [`JOIN_CASE2_MAX_DROPS`] drops). Second review, finding 1 (2026-12-24): only pairs inside
///    one co-visibility component ([`covisibility_components`]) and seen from compatible viewing
///    directions ([`mean_forwards`]) reach the trial — before, opposite faces of a plate with
///    rigidly aligned patterns collapsed into one entry (12 -> 6, measured) and phase 2 tracked
///    against the wrong map with fixed poses millimetres off. Finding 4: batches are
///    vertex-disjoint and the candidates are recomputed after every accepted batch.
///
/// Candidates are pairs up to [`JOIN_CANDIDATE_MM`] apart, diameters within
/// [`JOIN_DIAMETER_RATIO`], never seen together in one frame (also not through a group already
/// joined). Accepted joins are applied to the real map and frames (the kept entry of a group is
/// the one with the most observations, then the lowest id; every member points at it), and the
/// caller refines the joined map once more. Returns the number of joins. `frames` are the
/// recorded observations (they may name markers the map no longer holds; those are ignored).
///
/// The caller runs on the window's thread, so the case-2 trials share a budget of
/// [`JOIN_MAX_ROUNDS`] refinement rounds (review markers-1); when it ends, the pairs not yet
/// joined stay two, the safe direction.
pub fn join_doubles(map: &mut MarkerMap, frames: &mut [FrameObservation], min_observations: u32) -> (usize, Option<RefineReport>) {
    if candidates(map, frames).is_empty() {
        return (0, None);
    }
    // 1. Refine once without joining: the recorded frame poses of a drifted capture are off, and
    // a decision on them cannot tell a double from two neighbours (both look wrong). The
    // once-refined map and poses are the state the decisions run on; accepted joins are applied
    // to it, and the caller's final refinement starts from it.
    let mut base_report = refine_core(map, frames, min_observations, 50);
    let mut rounds = 0usize;
    log::debug!("marker map join: baseline refine rms {:.3} -> {:.3} mm", base_report.rms_before_mm, base_report.rms_after_mm);
    let mut joined = 0usize;
    // 2. Case 1: common stickers + within the noise. Re-computed after every accepted join (an
    // accepted join removes an entry and moves the kept one — review map-code-2: ids are looked
    // up fresh every round, never list positions).
    loop {
        let mut progressed = false;
        for cand in candidates(map, frames) {
            let (ia, ib) = (cand.a, cand.b);
            if map.get(ia).is_none() || map.get(ib).is_none() {
                continue;
            }
            if seen_together(frames, ia, ib) {
                continue;
            }
            if shared_others(frames, ia, ib) < JOIN_CASE1_SHARED_MIN {
                continue;
            }
            let limit = (JOIN_CASE1_RMS_FACTOR * base_report.rms_after_mm).min(JOIN_CASE1_ABS_MAX_MM).max(0.05);
            let d = map.get(ia).unwrap().pos().distance(map.get(ib).unwrap().pos());
            log::debug!("marker map join case 1: entries {ia}/{ib} {:.2} mm apart (limit {limit:.2}), {} shared others", d, shared_others(frames, ia, ib));
            if d <= limit {
                join_pair(map, frames, ia, ib);
                joined += 1;
                progressed = true;
            }
        }
        if !progressed {
            break;
        }
    }
    // 3. Case 2: the remaining candidates together, at least JOIN_CASE2_MIN_PAIRS of them.
    //    Recomputed after every accepted batch: a batch joins vertex-disjoint pairs only, so a
    //    chain (a, b), (b, c) joins over two batches (second review, finding 4).
    for _batch in 0..JOIN_CASE2_MAX_BATCHES {
        // Second review, finding 1: case 2 is for a loop closure, whose two sides stay
        // co-visible through the rest of the map and are re-seen from compatible viewing
        // directions. Pairs outside one co-visibility component (the two faces of a plate
        // scanned separately, rows never seen together) or seen from opposite directions must
        // not reach the trial — its free pose refit joins them anyway (measured: opposite faces
        // with rigidly aligned patterns collapsed 12 -> 6 entries, and phase 2 then tracked
        // against the wrong map with fixed poses millimetres off).
        let comp = covisibility_components(frames);
        let fwd = mean_forwards(frames);
        let rest: Vec<Candidate> = candidates(map, frames)
            .into_iter()
            .filter(|c| map.get(c.a).is_some() && map.get(c.b).is_some() && !seen_together(frames, c.a, c.b))
            .filter(|c| matches!((comp.get(&c.a), comp.get(&c.b)), (Some(x), Some(y)) if x == y))
            .filter(|c| matches!((fwd.get(&c.a), fwd.get(&c.b)), (Some(x), Some(y)) if x.dot(*y) > 0.0))
            .collect();
        if rest.len() < JOIN_CASE2_MIN_PAIRS {
            break;
        }
        let n = case2_joint_trial(map, frames, min_observations, &rest, base_report.rms_after_mm, &mut rounds);
        if n == 0 {
            break;
        }
        joined += n;
    }
    base_report.join_rounds = rounds;
    (joined, Some(base_report))
}

/// How many OTHER stickers the frames of both entries share: seen in at least one frame that
/// sees `a` and at least one frame that sees `b`, not counting `a` and `b` themselves.
fn shared_others(frames: &[FrameObservation], a: u32, b: u32) -> usize {
    let mut with_a: std::collections::HashSet<u32> = std::collections::HashSet::new();
    let mut with_b: std::collections::HashSet<u32> = std::collections::HashSet::new();
    for f in frames {
        let has_a = f.markers.iter().any(|(id, _)| *id == a);
        let has_b = f.markers.iter().any(|(id, _)| *id == b);
        for (id, _) in &f.markers {
            if *id == a || *id == b {
                continue;
            }
            if has_a {
                with_a.insert(*id);
            }
            if has_b {
                with_b.insert(*id);
            }
        }
    }
    with_a.intersection(&with_b).count()
}

/// Case 2 (review map-code-5): the joint trial of all remaining candidate pairs. Joins them all
/// on a copy, refines the whole map without outlier rejection (a wrong join cannot hide its
/// contradicting observations), and accepts when the RMS is back at the noise level and both
/// sides of every pair lie ON the joined place (each side's observations within
/// [`JOIN_CASE2_SIDE_MM`] mm of the joined entry, mapped by the refined poses); otherwise drops
/// the worst pair and repeats. Returns the number of joins applied to the real `map`/`frames`.
///
/// A pair that shares enough other stickers for case 1 must pass one test more: its two sides
/// agree within [`JOIN_CASE2_APART_MM`] (review markers-2). If one such pair of a trial does not,
/// none of them joins. Pairs over [`JOIN_CASE2_SIDE_MM`] are dropped before that is asked, the
/// judged ones among them all at once.
///
/// Second review, finding 4: the batch is reduced to VERTEX-DISJOINT pairs (nearest first). A
/// chain (a, b), (b, c) shares the id b — before, the second pair's join silently no-opped,
/// its side check compared b's observations against the wrong surviving entry, and the
/// acceptance returned group.len() instead of the joins that actually happened. The disjoint
/// rest of a chain is tried in the next batch ([`join_doubles`] recomputes the candidates
/// after every accepted batch).
fn case2_joint_trial(map: &mut MarkerMap, frames: &mut [FrameObservation], min_observations: u32, cands: &[Candidate], base_rms: f32, rounds: &mut usize) -> usize {
    let mut used: std::collections::HashSet<u32> = std::collections::HashSet::new();
    let mut group: Vec<(u32, u32)> = Vec::new();
    for c in cands {
        if used.contains(&c.a) || used.contains(&c.b) {
            continue;
        }
        used.insert(c.a);
        used.insert(c.b);
        group.push((c.a, c.b));
    }
    let rms_limit = (JOIN_CASE2_RMS_FACTOR * base_rms).min(JOIN_CASE2_ABS_MAX_MM).max(0.05);
    let apart_limit = JOIN_CASE2_APART_MM.max(base_rms);
    for _drop in 0..JOIN_CASE2_MAX_DROPS {
        if group.len() < JOIN_CASE2_MIN_PAIRS {
            log::debug!("marker map join case 2: fewer than {JOIN_CASE2_MIN_PAIRS} pairs left, no join");
            return 0;
        }
        // Refusing a join is the safe direction, so no trial starts that the budget cannot hold.
        if JOIN_MAX_ROUNDS - *rounds < JOIN_CASE2_MAX_ROUNDS {
            log::info!("marker map join: {} of {JOIN_MAX_ROUNDS} refinement rounds spent, no further trial; {} candidate pairs stay two", *rounds, group.len());
            return 0;
        }
        // The observations of each side of every pair, by frame position (frames are never
        // reordered), so both sides can be checked after the join re-points them.
        let mut sides: Vec<(Vec<(usize, Vec3)>, Vec<(usize, Vec3)>)> = Vec::new();
        for &(a, b) in &group {
            let mut sa = Vec::new();
            let mut sb = Vec::new();
            for (fi, f) in frames.iter().enumerate() {
                for (id, p) in &f.markers {
                    if *id == a {
                        sa.push((fi, *p));
                    } else if *id == b {
                        sb.push((fi, *p));
                    }
                }
            }
            sides.push((sa, sb));
        }
        // Pairs that case 1 judged and refused get the tighter test below.
        let common: Vec<bool> = group.iter().map(|&(a, b)| shared_others(frames, a, b) >= JOIN_CASE1_SHARED_MIN).collect();
        let mut tm = map.clone();
        let mut tf = frames.to_vec();
        for &(a, b) in &group {
            join_pair(&mut tm, &mut tf, a, b);
        }
        // Without outlier rejection until it converges (capped): every observation counts, so a
        // wrong join shows its misfit instead of throwing it out.
        let (trial, _) = refine_core_full(&mut tm, &mut tf, min_observations, JOIN_CASE2_MAX_ROUNDS, false);
        *rounds += trial.iterations;
        // Both sides of every pair ON the joined place: each side's mean residual against the
        // joined entry (observations mapped by the refined poses) must be within
        // JOIN_CASE2_SIDE_MM. A true double has one consistent place, so both sides fit it at
        // the noise level; two real stickers (the two faces of a plate) have none, and at least
        // one side stays millimetres off however the poses move.
        let side_residual = |k: usize| -> f32 {
            let (a, b) = group[k];
            let kept = if tm.get(a).is_some() { a } else { b };
            let Some(entry) = tm.get(kept) else { return f32::MAX };
            let pos = entry.pos();
            let (sa, sb) = &sides[k];
            let mean_res = |side: &Vec<(usize, Vec3)>| -> f32 {
                if side.is_empty() {
                    return f32::MAX;
                }
                side.iter().map(|(fi, p)| tf[*fi].pose.transform_point3(*p).distance(pos)).sum::<f32>() / side.len() as f32
            };
            mean_res(sa).max(mean_res(sb))
        };
        // How far apart the two sides' mean places are: the noise averages out of this.
        let apart = |k: usize| {
            let mean = |side: &[(usize, Vec3)]| side.iter().map(|(fi, p)| tf[*fi].pose.transform_point3(*p)).sum::<Vec3>() / side.len().max(1) as f32;
            mean(&sides[k].0).distance(mean(&sides[k].1))
        };
        let mut worst: Option<(usize, f32)> = None;
        for k in 0..group.len() {
            let d = side_residual(k);
            if d > JOIN_CASE2_SIDE_MM && worst.map_or(true, |(_, w)| d > w) {
                worst = Some((k, d));
            }
        }
        // A judged pair over the side limit is two stickers: all such go at once, so that several
        // of them do not use up the rounds one trial each.
        if worst.is_some_and(|(k, _)| common[k]) {
            group = (0..group.len()).filter(|&k| !(common[k] && side_residual(k) > JOIN_CASE2_SIDE_MM)).map(|k| group[k]).collect();
            continue;
        }
        // Review markers-2: one judged pair that does not agree means the poses cannot make both
        // halves of the capture agree, and they then only share the misfit out among the others
        // (measured on a 1 mm sheet: after dropping the worst pairs, four others passed). So
        // all the judged pairs stay two, and the rest is tried without them. Only once no pair
        // is over the side limit: two real stickers that are would take the real doubles along.
        if worst.is_none() && (0..group.len()).any(|k| common[k] && apart(k) > apart_limit) {
            log::debug!("marker map join case 2: a pair case 1 refused does not agree within {apart_limit:.2} mm, all such pairs stay two");
            group = group.iter().zip(&common).filter(|(_, c)| !**c).map(|(g, _)| *g).collect();
            continue;
        }
        log::debug!(
            "marker map join case 2: {} pairs, rms {:.3} (limit {rms_limit:.3}), worst side {:?}",
            group.len(), trial.rms_after_mm, worst
        );
        if trial.rms_after_mm <= rms_limit && worst.is_none() {
            let mut n = 0;
            for &(a, b) in &group {
                n += join_pair(map, frames, a, b);
            }
            return n;
        }
        // Drop the worst pair and repeat. When every side is within the limit but the RMS is
        // not, the misfit is not attributable to one pair: drop the pair with the largest side
        // residual anyway (the safe direction is to refuse).
        let k = match worst {
            Some((k, _)) => k,
            None => {
                let mut worst_k = 0;
                let mut worst_d = -1.0f32;
                for k in 0..group.len() {
                    let d = side_residual(k);
                    if d > worst_d {
                        worst_d = d;
                        worst_k = k;
                    }
                }
                worst_k
            }
        };
        group.remove(k);
    }
    0
}

/// Second review, finding 1: the co-visibility components of the recorded frames — ids seen
/// together in one frame are linked, directly or through a chain of other ids. Case 2 joins
/// only within one component: a loop closure's re-entered sticker stays linked to its first
/// entry through the stickers seen throughout the capture, while the two faces of a plate
/// scanned separately share no frame and no sticker. Ids no frame names get no component (and
/// so never reach the trial).
fn covisibility_components(frames: &[FrameObservation]) -> HashMap<u32, usize> {
    let mut parent: HashMap<u32, u32> = HashMap::new();
    fn find(parent: &mut HashMap<u32, u32>, x: u32) -> u32 {
        let mut r = x;
        while let Some(&p) = parent.get(&r) {
            if p == r {
                break;
            }
            r = p;
        }
        let mut c = x;
        while let Some(&p) = parent.get(&c) {
            if p == c {
                break;
            }
            parent.insert(c, r);
            c = p;
        }
        r
    }
    for f in frames {
        for i in 0..f.markers.len() {
            for j in i + 1..f.markers.len() {
                let (rx, ry) = (find(&mut parent, f.markers[i].0), find(&mut parent, f.markers[j].0));
                if rx != ry {
                    parent.insert(rx, ry);
                }
            }
        }
    }
    let mut roots: HashMap<u32, usize> = HashMap::new();
    let mut out: HashMap<u32, usize> = HashMap::new();
    for f in frames {
        for (id, _) in &f.markers {
            if out.contains_key(id) {
                continue;
            }
            let r = find(&mut parent, *id);
            let next = roots.len();
            let l = *roots.entry(r).or_insert(next);
            out.insert(*id, l);
        }
    }
    out
}

/// Second review, finding 1: the mean viewing direction of each marker id over the frames that
/// see it. The camera looks along +Y of the sensor frame (`StereoGeometry`: "+X right, +Y
/// forward, +Z up"), so a frame's forward in the world is `pose.rotation * Vec3::Y`. Case 2
/// joins only pairs whose sides were seen from compatible directions (mean dot > 0): the two
/// faces of a plate are seen from opposite sides, while a loop closure re-sees a sticker from
/// nearly the same direction.
fn mean_forwards(frames: &[FrameObservation]) -> HashMap<u32, Vec3> {
    let mut sum: HashMap<u32, (Vec3, u32)> = HashMap::new();
    for f in frames {
        let fwd = f.pose.rotation * Vec3::Y;
        for (id, _) in &f.markers {
            let e = sum.entry(*id).or_default();
            e.0 += fwd;
            e.1 += 1;
        }
    }
    sum.into_iter().map(|(id, (s, n))| (id, s / n as f32)).collect()
}

/// Whether two entries were seen together in one frame (never the same sticker, however
/// close). Ids, order-independent.
fn seen_together(frames: &[FrameObservation], a: u32, b: u32) -> bool {
    let (lo, hi) = (a.min(b), a.max(b));
    frames.iter().any(|f| {
        let mut has_lo = false;
        let mut has_hi = false;
        for &(id, _) in &f.markers {
            if id == lo {
                has_lo = true;
            } else if id == hi {
                has_hi = true;
            }
            if has_lo && has_hi {
                return true;
            }
        }
        false
    })
}

/// The candidate pairs of `map`: up to [`JOIN_CANDIDATE_MM`] apart, diameters within
/// [`JOIN_DIAMETER_RATIO`], never seen together in one frame (also not through a chain of
/// candidates: two entries seen together are two real stickers, however close), nearest first.
/// Candidates hold marker **ids**, not list positions (review map-code-2: an accepted join
/// removes an entry and shifts every later position).
fn candidates(map: &MarkerMap, frames: &[FrameObservation]) -> Vec<Candidate> {
    // (a, b) seen together in one frame: never the same sticker.
    let mut together: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
    for f in frames {
        for i in 0..f.markers.len() {
            for j in i + 1..f.markers.len() {
                let (a, b) = (f.markers[i].0, f.markers[j].0);
                together.insert((a.min(b), a.max(b)));
            }
        }
    }
    let mut cands: Vec<Candidate> = Vec::new();
    for a in 0..map.markers.len() {
        for b in a + 1..map.markers.len() {
            let (ma, mb) = (&map.markers[a], &map.markers[b]);
            let d = ma.pos().distance(mb.pos());
            if d > JOIN_CANDIDATE_MM {
                continue;
            }
            let (da, db) = (ma.diameter_mm.max(1e-3), mb.diameter_mm.max(1e-3));
            if (da / db).max(db / da) > JOIN_DIAMETER_RATIO {
                continue;
            }
            let (ia, ib) = (ma.id.min(mb.id), ma.id.max(mb.id));
            if together.contains(&(ia, ib)) {
                continue;
            }
            cands.push(Candidate { a: ma.id, b: mb.id, d });
        }
    }
    cands.sort_by(|x, y| x.d.total_cmp(&y.d));
    // Through a group: if a chain a-b, b-c is candidate but a and c were seen together, the
    // chain must not join all three. Keep the union-find check here so the trial loop sees only
    // consistent candidates; the trial loop re-checks ids because accepted joins change the map.
    let id_of: HashMap<u32, usize> = map.markers.iter().enumerate().map(|(i, m)| (m.id, i)).collect();
    let mut parent: Vec<usize> = (0..map.markers.len()).collect();
    fn find(parent: &mut Vec<usize>, mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    let mut kept: Vec<Candidate> = Vec::new();
    for c in cands {
        let (Some(&ia), Some(&ib)) = (id_of.get(&c.a), id_of.get(&c.b)) else { continue };
        let (ra, rb) = (find(&mut parent, ia), find(&mut parent, ib));
        if ra == rb {
            continue;
        }
        let conflict = (0..map.markers.len()).any(|i| {
            find(&mut parent, i) == ra && (0..map.markers.len()).any(|j| {
                find(&mut parent, j) == rb && {
                    let (x, y) = (map.markers[i].id.min(map.markers[j].id), map.markers[i].id.max(map.markers[j].id));
                    together.contains(&(x, y))
                }
            })
        });
        if conflict {
            continue;
        }
        parent[rb] = ra;
        kept.push(c);
    }
    kept
}

/// Joins entry `b` into entry `a` in `map` and re-points the observations of `b` at `a` in
/// `frames` (one observation per sticker and frame: duplicates collapse into their mean). The
/// kept entry is the one with the most observations, then the lowest id - `a` and `b` are swapped
/// when `b` is the better-kept. Returns 1 when a join happened, 0 when either id is missing.
fn join_pair(map: &mut MarkerMap, frames: &mut [FrameObservation], a: u32, b: u32) -> usize {
    let (ia, ib) = match (map.markers.iter().position(|m| m.id == a), map.markers.iter().position(|m| m.id == b)) {
        (Some(ia), Some(ib)) => (ia, ib),
        _ => return 0,
    };
    // The kept entry: most observations, then the lowest id.
    let (keep, drop) = if (map.markers[ib].observations, std::cmp::Reverse(map.markers[ib].id))
        > (map.markers[ia].observations, std::cmp::Reverse(map.markers[ia].id))
    {
        (ib, ia)
    } else {
        (ia, ib)
    };
    let (keep_id, drop_id) = (map.markers[keep].id, map.markers[drop].id);
    // Fold the dropped entry into the kept one (observation-weighted mean position and diameter,
    // summed observations).
    let (n_k, n_d) = (map.markers[keep].observations.max(1), map.markers[drop].observations.max(1));
    let total = (n_k + n_d) as f32;
    let pos = (map.markers[keep].pos() * n_k as f32 + map.markers[drop].pos() * n_d as f32) / total;
    let dia = (map.markers[keep].diameter_mm * n_k as f32 + map.markers[drop].diameter_mm * n_d as f32) / total;
    map.markers[keep].position = pos.to_array();
    map.markers[keep].diameter_mm = dia;
    map.markers[keep].observations = n_k + n_d;
    map.markers.remove(drop);
    // Re-point the observations, one per sticker and frame.
    for f in frames.iter_mut() {
        let mut seen: HashMap<u32, usize> = HashMap::new();
        let mut merged: Vec<(u32, Vec3)> = Vec::with_capacity(f.markers.len());
        for (id, p) in f.markers.drain(..) {
            let id = if id == drop_id { keep_id } else { id };
            match seen.get(&id) {
                Some(&k) => merged[k].1 = (merged[k].1 + p) * 0.5,
                None => {
                    seen.insert(id, merged.len());
                    merged.push((id, p));
                }
            }
        }
        f.markers = merged;
    }
    1
}

/// Least outlier limit, mm: an observation farther than this and than
/// [`OUTLIER_MEDIANS`] times the median residual from its marker is left out.
pub const OUTLIER_MIN_MM: f32 = 0.3;
pub const OUTLIER_MEDIANS: f32 = 4.0;

/// Joint refinement of marker positions and frame poses ("3D bundle adjustment"): alternates
/// (a) every frame pose = Kabsch fit of its observations to the current marker positions and
/// (b) every marker position = mean of its observations mapped by the frame poses, until the
/// residual stops improving. From the second round on, observations farther than
/// max([`OUTLIER_MIN_MM`], [`OUTLIER_MEDIANS`] x median residual) from their marker are left out
/// of both steps: on the simulator a partly hidden sticker measured up to 2.8 mm off, and one
/// such observation added a marker in the wrong place that spoiled every later fit (2026-12-09).
/// The result is re-anchored to the original map frame (Kabsch over all markers) so the pass
/// frame does not drift. Markers seen fewer than `min_observations` times (counting kept
/// observations) are removed.
///
/// This is the whole of [`refine_map`] except the double join, split off so [`join_doubles`] can
/// run trial refinements on copies.
fn refine_core(map: &mut MarkerMap, frames: &mut [FrameObservation], min_observations: u32, max_iterations: usize) -> RefineReport {
    refine_core_full(map, frames, min_observations, max_iterations, true).0
}

/// [`refine_core`] with the outlier rejection switched off (`reject_outliers` = false): every
/// observation stays in both steps, so a wrong join cannot look good by throwing its
/// contradicting observations out — review map-code-5, case 2. The report's `outliers` is 0 and
/// `rms_after_mm` is the plain RMS over all observations. Returns the report and the kept flag
/// of every observation (frame order), so the caller can judge entries by the observations the
/// refinement actually kept (second review, finding 3).
fn refine_core_full(map: &mut MarkerMap, frames: &mut [FrameObservation], min_observations: u32, max_iterations: usize, reject_outliers: bool) -> (RefineReport, Vec<Vec<bool>>) {
    let joined = 0;
    let before = map.len();
    map.prune(min_observations);
    let index: HashMap<u32, usize> = map.markers.iter().enumerate().map(|(i, m)| (m.id, i)).collect();
    let original: Vec<Vec3> = map.positions();
    let mut positions = original.clone();
    // Kept flag per observation, in frame order.
    let mut kept: Vec<Vec<bool>> = frames.iter().map(|f| vec![true; f.markers.len()]).collect();
    let residual = |positions: &[Vec3], frames: &[FrameObservation], kept: &[Vec<bool>]| -> f32 {
        let (mut sq, mut n) = (0.0f64, 0usize);
        for (f, k) in frames.iter().zip(kept) {
            for ((id, p), keep) in f.markers.iter().zip(k) {
                if let (Some(&i), true) = (index.get(id), *keep) {
                    sq += f.pose.transform_point3(*p).distance_squared(positions[i]) as f64;
                    n += 1;
                }
            }
        }
        if n == 0 { 0.0 } else { (sq / n as f64).sqrt() as f32 }
    };
    let rms_before = residual(&positions, frames, &kept);
    let mut rms = rms_before;
    let mut iterations = 0;
    for round in 0..max_iterations {
        iterations += 1;
        if round > 0 && reject_outliers {
            // Outliers against the current solution; a frame keeps at least three observations
            // only if they are inliers (otherwise its pose is not trusted at all).
            let mut all: Vec<f32> = Vec::new();
            for f in frames.iter() {
                for (id, p) in &f.markers {
                    if let Some(&i) = index.get(id) {
                        all.push(f.pose.transform_point3(*p).distance(positions[i]));
                    }
                }
            }
            if !all.is_empty() {
                let mid = all.len() / 2;
                let median = *all.select_nth_unstable_by(mid, f32::total_cmp).1;
                let limit = OUTLIER_MIN_MM.max(OUTLIER_MEDIANS * median);
                for (f, k) in frames.iter().zip(kept.iter_mut()) {
                    for ((id, p), keep) in f.markers.iter().zip(k.iter_mut()) {
                        *keep = index.get(id).is_some_and(|&i| f.pose.transform_point3(*p).distance(positions[i]) <= limit);
                    }
                }
            }
        }
        // (a) poses.
        for (f, k) in frames.iter_mut().zip(&kept) {
            let (src, tgt): (Vec<Vec3>, Vec<Vec3>) =
                f.markers.iter().zip(k).filter(|(_, keep)| **keep).filter_map(|((id, p), _)| index.get(id).map(|&i| (*p, positions[i]))).unzip();
            // Keep the old pose unless the fit really is better: with few, nearly collinear
            // points the SVD-based Kabsch can return a poor rotation.
            if let Some((q, t)) = kabsch_align(&src, &tgt) {
                let cand = Transform::from_rotation_translation(q, t);
                let err = |tf: &Transform| src.iter().zip(&tgt).map(|(s, g)| tf.transform_point3(*s).distance_squared(*g)).sum::<f32>();
                if err(&cand) < err(&f.pose) {
                    f.pose = cand;
                }
            }
        }
        // (b) positions.
        let mut sum = vec![(Vec3::ZERO, 0u32); positions.len()];
        for (f, k) in frames.iter().zip(&kept) {
            for ((id, p), keep) in f.markers.iter().zip(k) {
                if let (Some(&i), true) = (index.get(id), *keep) {
                    sum[i].0 += f.pose.transform_point3(*p);
                    sum[i].1 += 1;
                }
            }
        }
        for (i, (s, n)) in sum.iter().enumerate() {
            if *n > 0 {
                positions[i] = *s / *n as f32;
            }
        }
        let next = residual(&positions, frames, &kept);
        log::debug!("refine iteration {iterations}: rms {next:.4} mm");
        // The first round only sets up the outlier test: always go on to the second.
        let converged = round > 0 && (rms - next).abs() < 1e-4;
        rms = next;
        if converged {
            break;
        }
    }
    // Kept observations per marker: markers left with too few are removed.
    let mut counts = vec![0u32; positions.len()];
    for (f, k) in frames.iter().zip(&kept) {
        for ((id, _), keep) in f.markers.iter().zip(k) {
            if let (Some(&i), true) = (index.get(id), *keep) {
                counts[i] += 1;
            }
        }
    }
    let outliers = kept.iter().flatten().filter(|k| !**k).count();
    // Re-anchor to the original frame (over the markers that stay).
    let stays: Vec<usize> = (0..positions.len()).filter(|&i| counts[i] >= min_observations).collect();
    let (src, tgt): (Vec<Vec3>, Vec<Vec3>) = stays.iter().map(|&i| (positions[i], original[i])).unzip();
    if let Some((q, t)) = kabsch_align(&src, &tgt) {
        let anchor = Transform::from_rotation_translation(q, t);
        positions.iter_mut().for_each(|p| *p = anchor.transform_point3(*p));
        for f in frames.iter_mut() {
            f.pose = crate::constellation::compose(&anchor, &f.pose);
        }
    }
    for ((m, p), n) in map.markers.iter_mut().zip(&positions).zip(&counts) {
        m.position = p.to_array();
        m.observations = *n;
    }
    map.prune(min_observations);
    (
        RefineReport { rms_before_mm: rms_before, rms_after_mm: residual(&positions, frames, &kept), iterations, pruned: before - map.len(), outliers, joined, weak_left_out: 0, join_rounds: 0 },
        kept,
    )
}

/// [`refine_core`] with the double join before it: entries that a trial refinement shows to be
/// the same sticker twice ([`join_doubles`]) are joined first, so the refinement sees one marker
/// per sticker and spreads the drift over the whole map, then the joined map is refined.
pub fn refine_map(map: &mut MarkerMap, frames: &mut [FrameObservation], min_observations: u32, max_iterations: usize) -> RefineReport {
    let (joined, base) = join_doubles(map, frames, min_observations);
    let (mut report, kept) = refine_core_full(map, frames, min_observations, max_iterations, true);
    report.joined = joined;
    if let Some(base) = base {
        // Review map-code-6: with join candidates the first refinement already pruned the
        // entries seen too few times and moved every position, so the final refinement's own
        // rms_before (on the once-refined state) always looked good and its pruned count was
        // zero — the doubtful warning was lost exactly on the captures that need it. Take
        // rms_before from the first refinement (the raw capture state) and add its pruned count
        // (joined entries are not pruned: they were joined, and join_pair removes them before
        // either refinement counts).
        report.rms_before_mm = base.rms_before_mm;
        report.pruned += base.pruned;
        report.join_rounds = base.join_rounds;
    }
    // The weak-entry safety net reports in its own field, not in `pruned` (review map-code-6/
    // map-code-9: doubtful() keeps the meaning it was measured with).
    report.weak_left_out = prune_weak_entries(map, frames, &kept);
    report
}

/// Most kept observations an entry needs to stay in the stored map
/// ([`prune_weak_entries`]). Below this an entry is held by too few frames to trust. The
/// limit follows the capture's length (review map-code-9, 2026-12-24): a tenth of the
/// recorded frames, at least 2 and at most this — a short capture where every sticker is
/// seen 4 times in 6 frames must not lose them all.
const MIN_KEPT_OBSERVATIONS: u32 = 5;

/// Safety net for the stored map (step E, 2026-12-24; review map-code-9 the same day): an
/// entry that is held by too few kept observations, or whose median residual stays above
/// max([`OUTLIER_MIN_MM`], [`OUTLIER_MEDIANS`] x the map's median residual) after refining,
/// is left out. A missing sticker is harmless (later passes simply do not see it); a wrong
/// one poisons every fit that sees it. Measured on the simulator's orbit (orbit-0.02 seed 4,
/// 2026-12-24): the wrong entry had 4 kept observations, median residual 0.35 mm against a
/// map median of 0.08 mm, and survived `min_observations` = 2, landing 2.1 mm off its
/// sticker and making the case's worst error 0.226 -> 1.781 mm.
///
/// Review map-code-9: the residual limit has an absolute floor (the outlier limit, 0.3 mm) —
/// without it a right map measured to 0.03 mm lost its stickers measured to 0.15 mm (3x the
/// map median is 0.09 mm there); and the count limit follows the capture's length, so a
/// short capture does not lose every sticker. The pruning is skipped when fewer than
/// [`MIN_MAP_MARKERS`] entries would remain (a usable map must not become none). The median
/// (not the mean) is used so a few outlier observations of an otherwise good entry (a partly
/// hidden sticker) do not count.
///
/// Second review, finding 3 (2026-12-24): the residuals are judged over the observations the
/// refinement KEPT (`kept`, from [`refine_core_full`]), not over all raw observations. Before,
/// an entry with ten clean inliers and seventeen rejected grazing sightings was dropped
/// because its raw median sat on the outliers; on pose-led laser passes the missing sticker
/// opened ring gaps up to 9 deg / 43 mm wrong. Returns the number of entries removed (reported
/// in [`RefineReport::weak_left_out`]).
fn prune_weak_entries(map: &mut MarkerMap, frames: &[FrameObservation], kept: &[Vec<bool>]) -> usize {
    if map.markers.is_empty() {
        return 0;
    }
    debug_assert_eq!(frames.len(), kept.len(), "the kept mask covers every frame");
    // Residual of every kept observation against the refined map (frame poses and positions are
    // final; the re-anchor moved both, so residuals are unchanged by it).
    let mut all: Vec<f32> = Vec::new();
    let mut per_entry: std::collections::HashMap<u32, Vec<f32>> = std::collections::HashMap::new();
    for (f, k) in frames.iter().zip(kept) {
        debug_assert_eq!(f.markers.len(), k.len(), "the kept mask covers every observation");
        for ((id, p), keep) in f.markers.iter().zip(k) {
            if !keep {
                continue;
            }
            if let Some(mk) = map.get(*id) {
                let r = f.pose.transform_point3(*p).distance(mk.pos());
                all.push(r);
                per_entry.entry(*id).or_default().push(r);
            }
        }
    }
    if all.is_empty() {
        return 0;
    }
    let mid = all.len() / 2;
    let map_median = *all.select_nth_unstable_by(mid, f32::total_cmp).1;
    // Review map-code-9: the same limit as the outlier rejection, with its absolute floor —
    // a right map must not lose its slightly noisier stickers.
    let limit = OUTLIER_MIN_MM.max(OUTLIER_MEDIANS * map_median);
    // Review map-code-9: the count limit follows the capture's length — a tenth of the
    // recorded frames, at least 2 and at most MIN_KEPT_OBSERVATIONS.
    let count_limit = ((frames.len() / 10) as u32).clamp(2, MIN_KEPT_OBSERVATIONS);
    let stays = |mk: &crate::map::MapMarker| {
        if mk.observations < count_limit {
            return false;
        }
        let Some(res) = per_entry.get(&mk.id) else { return false };
        let mut sorted = res.clone();
        let mid = sorted.len() / 2;
        let median = *sorted.select_nth_unstable_by(mid, f32::total_cmp).1;
        median <= limit
    };
    // Review map-code-9: skip the pruning when fewer than MIN_MAP_MARKERS entries would
    // remain — a usable map must not become none (the app refuses it anyway; the wrong
    // entries stay visible for the user to judge).
    if map.markers.iter().filter(|mk| stays(mk)).count() < crate::library::MIN_MAP_MARKERS {
        return 0;
    }
    let before = map.len();
    map.markers.retain(|mk| stays(mk));
    let removed = before - map.len();
    if removed > 0 {
        log::info!(
            "marker map refinement: {removed} weak entries left out of the stored map (fewer than {count_limit} kept observations or median residual above {limit:.3} mm; map median {map_median:.3} mm)"
        );
    }
    removed
}

/// Convenience wrapper for the two phases.
pub struct GlobalMarkerSession;

impl GlobalMarkerSession {
    /// Phase 1 tracker: growing map, observations recorded for refinement. The map repair
    /// (`repair_map`) is left to the caller's config: on for the marker map capture, off for
    /// the one-step scan (Build), which uses phase 1 too (review map-code-7, 2026-12-24).
    pub fn phase1(mut config: MarkerTrackerConfig) -> MarkerTracker {
        config.record_observations = true;
        MarkerTracker::new(config)
    }

    /// Ends phase 1: refines the map with the recorded observations and saves it. Takes the
    /// handles (`tracker.map()`, `tracker.observations()`) so it works while the tracker is boxed
    /// inside a `PassPipeline`.
    pub fn finish_phase1(map: &SharedMarkerMap, observations: &SharedObservations, path: &Path) -> std::io::Result<RefineReport> {
        let mut frames = std::mem::take(&mut *observations.lock().unwrap());
        let mut map = map.lock().unwrap();
        let report = refine_map(&mut map, &mut frames, 2, 50);
        map.save_json(path)?;
        Ok(report)
    }

    /// Phase 2 tracker: the saved map, unchanged while scanning.
    pub fn phase2(config: MarkerTrackerConfig, path: &Path) -> std::io::Result<MarkerTracker> {
        Ok(MarkerTracker::with_fixed_map(config, MarkerMap::load_json(path)?))
    }

    /// Phase 2 tracker on a map already in memory (a [`crate::StoredMarkerMap`]'s).
    pub fn phase2_with(config: MarkerTrackerConfig, map: MarkerMap) -> MarkerTracker {
        MarkerTracker::with_fixed_map(config, map)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constellation::tests::{constellation, pose};
    use crate::detect::tests::Lcg;

    #[test]
    fn two_phase_workflow_saves_and_tracks_against_the_map() {
        use crate::tracker::tests::{render, OFFSET};
        use scancraft_slam::HintKind;
        let world = constellation(31, 24);
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let mut p1 = GlobalMarkerSession::phase1(cfg.clone());
        let (map, obs) = (p1.map(), p1.observations());
        let mut last = Transform::default();
        for i in 0..12u64 {
            let truth = pose(0.0, 0.0, 0.02 * i as f32, Vec3::new(2.0 * i as f32, 0.0, 0.0));
            last = p1.estimate(&render(&world, &truth, i), &last).expect("phase 1 hint").pose;
        }
        let path = std::env::temp_dir().join(format!("scancraft-global-{}.json", std::process::id()));
        let report = GlobalMarkerSession::finish_phase1(&map, &obs, &path).unwrap();
        assert!(report.rms_after_mm <= report.rms_before_mm + 1e-4 && report.rms_after_mm < 0.3, "{report:?}");
        let mut p2 = GlobalMarkerSession::phase2(cfg, &path).unwrap();
        std::fs::remove_file(&path).ok();
        let truth = pose(0.05, 0.0, 0.1, Vec3::new(10.0, 5.0, 0.0));
        let hint = p2.estimate(&render(&world, &truth, 99), &Transform::default()).expect("phase 2 hint");
        assert_eq!(hint.kind, HintKind::Fixed);
        assert!(hint.pose.translation.distance(truth.translation) < 0.5);
    }

    #[test]
    fn refinement_reduces_accumulated_error() {
        let truth_world = constellation(77, 25);
        let mut rng = Lcg(9);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5);
        // Map built by drift-prone tracking: positions off by up to ~1 mm.
        let mut map = MarkerMap::new();
        for p in &truth_world {
            map.add(*p + noise() * 2.0, 6.0);
        }
        for i in 0..map.markers.len() {
            map.markers[i].observations = 5;
        }
        // 30 frames with exact-ish observations (0.05 mm noise) and slightly wrong poses.
        let mut frames = Vec::new();
        for f in 0..30u64 {
            let t = f as f32 * 0.1;
            let truth = pose(0.1 * t.sin(), 0.05 * t, 0.2 * t.cos(), Vec3::new(10.0 * t, 5.0 * t.sin(), 2.0));
            let markers = truth_world
                .iter()
                .enumerate()
                .filter(|(i, _)| !(*i as u64 + f).is_multiple_of(3))
                .map(|(i, p)| (i as u32, truth.inverse().transform_point3(*p) + noise() * 0.1))
                .collect();
            let rough = Transform::from_rotation_translation(truth.rotation, truth.translation + noise());
            frames.push(FrameObservation { frame_index: f, pose: rough, markers });
        }
        let report = refine_map(&mut map, &mut frames, 2, 100);
        assert!(report.rms_after_mm < 0.1 && report.rms_after_mm < report.rms_before_mm / 5.0, "{report:?}");
        // Inter-marker distances are now right (the gauge is free, distances are not).
        let mut worst = 0.0f32;
        for i in 0..truth_world.len() {
            for j in i + 1..truth_world.len() {
                let d_true = truth_world[i].distance(truth_world[j]);
                let d_map = map.markers[i].pos().distance(map.markers[j].pos());
                worst = worst.max((d_true - d_map).abs());
            }
        }
        assert!(worst < 0.15, "worst distance error {worst} mm");
    }

    #[test]
    fn refinement_leaves_out_observations_millimetres_off() {
        // 20 markers, 30 frames with 0.05 mm noise; every 7th observation is 2 mm off (a sticker
        // partly hidden). Averaging them in put markers ~0.3 mm off; left out, they do not count.
        let truth_world = constellation(5, 20);
        let mut rng = Lcg(3);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5);
        let mut map = MarkerMap::new();
        for p in &truth_world {
            map.add(*p + noise() * 0.4, 6.0);
        }
        map.markers.iter_mut().for_each(|m| m.observations = 30);
        let mut frames = Vec::new();
        let mut k = 0u32;
        for f in 0..30u64 {
            let t = f as f32 * 0.1;
            let truth = pose(0.05 * t.sin(), 0.04 * t, 0.1 * t.cos(), Vec3::new(8.0 * t, 3.0 * t.sin(), 1.0));
            let markers = truth_world
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    k += 1;
                    let off = if k % 7 == 0 { Vec3::new(2.0, 0.0, 0.0) } else { Vec3::ZERO };
                    (i as u32, truth.inverse().transform_point3(*p) + noise() * 0.1 + off)
                })
                .collect();
            frames.push(FrameObservation { frame_index: f, pose: truth, markers });
        }
        let report = refine_map(&mut map, &mut frames, 2, 100);
        assert!(report.outliers >= 80, "{report:?}");
        assert!(report.rms_after_mm < 0.08, "{report:?}");
        let mut worst = 0.0f32;
        for i in 0..truth_world.len() {
            for j in i + 1..truth_world.len() {
                worst = worst.max((truth_world[i].distance(truth_world[j]) - map.markers[i].pos().distance(map.markers[j].pos())).abs());
            }
        }
        assert!(worst < 0.1, "worst distance error {worst} mm");
    }

    // ------------------------------------------------------------------ join_doubles tests

    /// A synthetic capture scene for the join tests: `n` true stickers, observed over `frames`
    /// frames with exact poses and Gaussian-ish observation noise of `noise_mm`, each frame seeing
    /// a rotating subset. Sticker 0 is entered twice in the map, `double_mm` apart, seen in
    /// disjoint halves of the frames (a drifted double: never together with its first entry).
    /// Returns (map, frames, truth, id of the double entry).
    fn scene_with_double(
        seed: u64,
        n: usize,
        n_frames: u64,
        noise_mm: f32,
        double_mm: f32,
    ) -> (MarkerMap, Vec<FrameObservation>, Vec<Vec3>, u32) {
        let truth = constellation(seed, n);
        let mut rng = Lcg(seed ^ 0x5eed);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * noise_mm);
        let mut map = MarkerMap::new();
        for (i, p) in truth.iter().enumerate() {
            // Entries off their true place by up to ~1 mm (a drifted growing map), sticker 0 by
            // more: its first entry drifted away before the second was added.
            let off = if i == 0 { 0.5 * double_mm } else { 0.3 };
            map.add(*p + Vec3::new(off, 0.0, 0.0) + noise() * 0.5, 6.0);
        }
        let double_id = map.add(truth[0] + Vec3::new(-0.5 * double_mm, 0.0, 0.0) + noise() * 0.5, 6.0);
        for m in map.markers.iter_mut() {
            m.observations = 6;
        }
        let mut frames = Vec::new();
        for f in 0..n_frames {
            let t = f as f32 * 0.05;
            let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
            let inv = tf.inverse();
            let mut markers = Vec::new();
            for (i, p) in truth.iter().enumerate() {
                if i == 0 {
                    // The first entry early, the double late: never in the same frame.
                    let id = if f < n_frames / 2 { 0 } else { double_id };
                    markers.push((id, inv.transform_point3(*p) + noise()));
                    continue;
                }
                if (i as u64 + f) % 4 == 0 {
                    continue;
                }
                markers.push((i as u32, inv.transform_point3(*p) + noise()));
            }
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        (map, frames, truth, double_id)
    }

    /// The same scene but with two REAL stickers `gap_mm` apart instead of a double: sticker 0
    /// and an extra sticker at `truth[0] + (gap_mm, 0, 0)`, each seen in disjoint halves of the
    /// frames (never together), both tied to the common markers seen in every frame.
    fn scene_with_neighbours(
        seed: u64,
        n: usize,
        n_frames: u64,
        noise_mm: f32,
        gap_mm: f32,
        together: bool,
    ) -> (MarkerMap, Vec<FrameObservation>, Vec<Vec3>) {
        let mut truth = constellation(seed, n);
        truth.push(truth[0] + Vec3::new(gap_mm, 0.0, 0.0));
        let mut rng = Lcg(seed ^ 0x5eed);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * noise_mm);
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p + noise() * 0.5, 6.0);
        }
        for m in map.markers.iter_mut() {
            m.observations = 6;
        }
        let extra = (truth.len() - 1) as u32;
        let mut frames = Vec::new();
        for f in 0..n_frames {
            let t = f as f32 * 0.05;
            let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
            let inv = tf.inverse();
            let mut markers = Vec::new();
            for (i, p) in truth.iter().enumerate() {
                if i == 0 || i as u32 == extra {
                    if together || (f < n_frames / 2) == (i == 0) {
                        markers.push((i as u32, inv.transform_point3(*p) + noise()));
                    }
                    continue;
                }
                if (i as u64 + f) % 4 == 0 {
                    continue;
                }
                markers.push((i as u32, inv.transform_point3(*p) + noise()));
            }
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        (map, frames, truth)
    }

    /// All observations kept: the mask for direct [`prune_weak_entries`] calls that run no
    /// refinement before them (second review, finding 3 — the mask judges kept observations).
    fn all_kept(frames: &[FrameObservation]) -> Vec<Vec<bool>> {
        frames.iter().map(|f| vec![true; f.markers.len()]).collect()
    }

    /// The worst error of the distances between map entries against the true distances (the frame
    /// of the map is free, distances are not).
    fn worst_distance_error(map: &MarkerMap, truth: &[Vec3]) -> f32 {
        let mut worst: f32 = 0.0;
        for i in 0..map.len() {
            for j in i + 1..map.len() {
                let d_map = map.markers[i].pos().distance(map.markers[j].pos());
                // The true distance to the nearest pair of true stickers at this map distance.
                let mut best: f32 = f32::MAX;
                for a in 0..truth.len() {
                    for b in a + 1..truth.len() {
                        best = best.min((truth[a].distance(truth[b]) - d_map).abs());
                    }
                }
                worst = worst.max(best);
            }
        }
        worst
    }

    /// Review map-code-5: the measurement the case-1 limit is chosen from — the distance of the
    /// two entries after the once-refined baseline, for true doubles and for real neighbours
    /// 8 / 10 / 12 mm apart, never seen together, with common markers (case 1 applies: the frames
    /// of both entries share the other stickers), at 0.05 and 0.15 mm observation noise. Same
    /// criteria as the old trial test (doubles joinable, neighbours not); the decision quantity
    /// is now the post-baseline entry distance (case 1), not a subset-trial RMS.
    #[test]
    fn join_decision_separates_doubles_from_neighbours() {
        for &noise in &[0.05f32, 0.15] {
            for &d in &[3.0f32, 6.0, 10.0] {
                let (mut map, mut frames, _, double_id) = scene_with_double(11, 10, 20, noise, d);
                let base = refine_core(&mut map, &mut frames, 2, 50);
                let cands = candidates(&map, &frames);
                assert!(!cands.is_empty(), "no candidate for a double {d} mm apart");
                let c = cands[0];
                let (ia, ib) = (c.a, c.b);
                let dist = map.get(ia).unwrap().pos().distance(map.get(ib).unwrap().pos());
                let shared = shared_others(&frames, ia, ib);
                let limit = (JOIN_CASE1_RMS_FACTOR * base.rms_after_mm).min(JOIN_CASE1_ABS_MAX_MM).max(0.05);
                println!(
                    "double {d} mm (ids {ia}/{ib}, double id {double_id}), noise {noise}: post-baseline d {dist:.3} mm (limit {limit:.3}), shared others {shared}, baseline rms {:.3}",
                    base.rms_after_mm
                );
                assert!(shared >= JOIN_CASE1_SHARED_MIN, "double {d} mm noise {noise}: case 1 must apply (shared {shared})");
                assert!(dist <= limit, "double {d} mm noise {noise} must be joinable: d {dist:.3} > limit {limit:.3}");
            }
            for &gap in &[8.0f32, 10.0, 12.0] {
                let (mut map, mut frames, _) = scene_with_neighbours(12, 10, 20, noise, gap, false);
                let base = refine_core(&mut map, &mut frames, 2, 50);
                let cands = candidates(&map, &frames);
                assert!(!cands.is_empty(), "no candidate for neighbours {gap} mm apart");
                let c = cands[0];
                let (ia, ib) = (c.a, c.b);
                let dist = map.get(ia).unwrap().pos().distance(map.get(ib).unwrap().pos());
                let shared = shared_others(&frames, ia, ib);
                let limit = (JOIN_CASE1_RMS_FACTOR * base.rms_after_mm).min(JOIN_CASE1_ABS_MAX_MM).max(0.05);
                println!(
                    "neighbours {gap} mm (ids {ia}/{ib}), noise {noise}: post-baseline d {dist:.3} mm (limit {limit:.3}), shared others {shared}, baseline rms {:.3}",
                    base.rms_after_mm
                );
                assert!(shared >= JOIN_CASE1_SHARED_MIN, "neighbours {gap} mm noise {noise}: case 1 applies (shared {shared})");
                assert!(dist > limit, "neighbours {gap} mm noise {noise} must NOT be joinable: d {dist:.3} <= limit {limit:.3}");
            }
        }
    }

    #[test]
    fn doubles_3_6_and_10_mm_apart_join() {
        for &d in &[3.0f32, 6.0, 10.0] {
            let (mut map, mut frames, truth, double_id) = scene_with_double(11, 10, 20, 0.05, d);
            let before = map.len();
            let report = refine_map(&mut map, &mut frames, 2, 50);
            assert_eq!(report.joined, 1, "double {d} mm apart must join");
            assert_eq!(map.len(), before - 1, "one entry per sticker");
            assert!(map.markers.iter().all(|m| m.id != double_id), "the double entry is gone");
            // No frame names the joined-away id, and none names one id twice.
            for f in &frames {
                assert!(f.markers.iter().all(|(id, _)| *id != double_id));
                let mut ids: Vec<u32> = f.markers.iter().map(|(id, _)| *id).collect();
                ids.sort_unstable();
                ids.dedup();
                assert_eq!(ids.len(), f.markers.len(), "frame {} names one id twice", f.frame_index);
            }
            assert!(report.rms_after_mm < 0.3, "double {d} mm: {report:?}");
            assert!(worst_distance_error(&map, &truth) < 0.5, "double {d} mm: distances off by {}", worst_distance_error(&map, &truth));
        }
    }

    #[test]
    fn neighbours_8_and_10_mm_apart_never_seen_together_stay_two() {
        for &gap in &[8.0f32, 10.0] {
            let (mut map, mut frames, _) = scene_with_neighbours(12, 10, 20, 0.05, gap, false);
            let before = map.len();
            let report = refine_map(&mut map, &mut frames, 2, 50);
            assert_eq!(report.joined, 0, "real neighbours {gap} mm apart must stay two");
            assert_eq!(map.len(), before, "no entry lost");
        }
    }

    #[test]
    fn neighbours_seen_together_stay_two() {
        // Two real stickers 3 mm apart, seen together in every frame: never candidates (the
        // never-seen-together rule, checked directly and through the group chain), never joined.
        let (map, frames, _) = scene_with_neighbours(13, 10, 20, 0.05, 3.0, true);
        assert!(candidates(&map, &frames).is_empty(), "entries seen together are never candidates");
        let (mut map, mut frames, _) = scene_with_neighbours(13, 10, 20, 0.05, 3.0, true);
        let before = map.len();
        let report = refine_map(&mut map, &mut frames, 2, 50);
        assert_eq!(report.joined, 0, "entries seen together are two real stickers");
        assert_eq!(map.len(), before);
    }

    #[test]
    fn different_diameters_stay_two() {
        let (mut map, mut frames, _, double_id) = scene_with_double(14, 10, 20, 0.05, 3.0);
        // The double measures a clearly different diameter: not the same sticker.
        for m in map.markers.iter_mut() {
            if m.id == double_id {
                m.diameter_mm = 12.0;
            }
        }
        let before = map.len();
        let report = refine_map(&mut map, &mut frames, 2, 50);
        assert_eq!(report.joined, 0, "different diameters are not the same sticker");
        assert_eq!(map.len(), before);
    }

    #[test]
    fn a_joined_drift_is_spread_over_the_map() {
        // A map whose entries drifted round a circle, sticker 0 entered twice: after the join and
        // the refinement the distances between the entries match the true distances (the frame of
        // the map is free, so absolute positions are not compared).
        let n = 12;
        let truth: Vec<Vec3> = (0..n)
            .map(|i| {
                let a = i as f32 * std::f32::consts::TAU / n as f32;
                Vec3::new(100.0 * a.cos(), 100.0 * a.sin(), 0.0)
            })
            .collect();
        let mut map = MarkerMap::new();
        let mut rng = Lcg(31);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5);
        for (i, p) in truth.iter().enumerate() {
            let drift = Vec3::new((i as f32 * 0.15).sin(), (i as f32 * 0.15).cos(), 0.0) * 2.0;
            map.add(*p + drift + noise() * 0.1, 6.0);
        }
        let double_id = map.add(truth[0] + Vec3::new(3.0, 1.0, 0.0), 6.0);
        for m in map.markers.iter_mut() {
            m.observations = 6;
        }
        let mut frames = Vec::new();
        for f in 0..24u64 {
            let a = f as f32 * 0.05;
            let tf = pose(0.0, 0.0, a, Vec3::new(5.0 * a, 0.0, 0.0));
            let inv = tf.inverse();
            let mut markers = Vec::new();
            for (i, p) in truth.iter().enumerate() {
                if i == 0 {
                    let id = if f < 12 { 0 } else { double_id };
                    markers.push((id, inv.transform_point3(*p) + noise() * 0.05));
                    continue;
                }
                if (i as u64 + f) % 3 == 0 {
                    continue;
                }
                markers.push((i as u32, inv.transform_point3(*p) + noise() * 0.05));
            }
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        // Without the join the double stays a separate entry and the distances are off.
        let mut map2 = map.clone();
        let mut frames2 = frames.clone();
        let plain = refine_core(&mut map2, &mut frames2, 2, 50);
        let worst_plain = worst_distance_error(&map2, &truth);
        let report = refine_map(&mut map, &mut frames, 2, 50);
        assert_eq!(report.joined, 1, "{report:?}");
        assert_eq!(map.len(), n, "one entry per sticker");
        let worst = worst_distance_error(&map, &truth);
        println!("drift spread: worst distance error without join {worst_plain:.3} mm (rms {:.3}), with join {worst:.3} mm (rms {:.3})", plain.rms_after_mm, report.rms_after_mm);
        assert!(worst < 0.5, "worst distance error {worst} mm after the join and refine");
        assert!(worst <= worst_plain + 1e-3, "the join must not make the distances worse: {worst} vs {worst_plain}");
    }

    #[test]
    fn a_map_without_candidates_is_untouched() {
        // No pair within 12 mm: the join does nothing and the refinement gives the same bytes as
        // refine_core alone (same map, same frames).
        let (map, frames, _, _) = scene_with_double(15, 10, 20, 0.05, 50.0);
        // 50 mm apart: beyond the candidate limit, so no candidates at all.
        assert!(candidates(&map, &frames).is_empty());
        let mut map_a = map.clone();
        let mut frames_a = frames.clone();
        let mut map_b = map.clone();
        let mut frames_b = frames.clone();
        let ra = refine_map(&mut map_a, &mut frames_a, 2, 50);
        let rb = refine_core(&mut map_b, &mut frames_b, 2, 50);
        assert_eq!(ra.joined, 0);
        assert_eq!(map_a, map_b, "same map bytes");
        assert_eq!(frames_a, frames_b, "same frames");
        assert_eq!(ra.rms_after_mm, rb.rms_after_mm);
        assert_eq!(ra.pruned, rb.pruned);
    }

    #[test]
    fn the_kept_entry_is_the_one_with_most_observations() {
        // The known bug of the first version: every member of a joined group must point at the
        // kept entry (most observations, then lowest id). Here the LATER entry (the double) is
        // seen in more frames than the first, so it must be the one kept. (The observations
        // field at join time is the kept-observation count of the once-refined baseline, so the
        // frame distribution decides, not a hand-set field.)
        let (mut map, mut frames, truth, double_id) = scene_with_double(16, 10, 20, 0.05, 3.0);
        // Re-deal sticker 0's observations: the first entry in frames 0..5 only, the double in
        // frames 5..20 (15 frames against 5).
        for f in frames.iter_mut() {
            f.markers.retain(|(id, _)| *id != 0 && *id != double_id);
            let sensor0 = f.pose.inverse().transform_point3(truth[0]);
            if f.frame_index < 5 {
                f.markers.push((0, sensor0));
            } else {
                f.markers.push((double_id, sensor0));
            }
        }
        let report = refine_map(&mut map, &mut frames, 2, 50);
        assert_eq!(report.joined, 1);
        assert!(map.markers.iter().any(|m| m.id == double_id), "the entry with most observations is kept");
        assert!(!map.markers.iter().any(|m| m.id == 0), "the other entry is joined away");
        for f in &frames {
            assert!(f.markers.iter().all(|(id, _)| *id != 0), "no observation points at the joined-away id");
        }
    }

    /// Step E safety net ([`prune_weak_entries`]), count criterion: an entry held by fewer
    /// kept observations than the capture-length limit is left out of the stored map, even
    /// when `min_observations` (2) would keep it. 60 frames, so the limit is
    /// clamp(60/10, 2, 5) = 5 (review map-code-9: the limit follows the capture's length).
    /// The weak entry here is seen in 3 frames with consistent, noise-level observations, so
    /// `refine_core` keeps it (3 >= 2); only the safety net removes it (3 < 5). The six good
    /// entries (60 frames each) must stay.
    #[test]
    fn weak_entries_are_left_out_of_the_stored_map() {
        let truth = constellation(21, 6);
        let mut rng = Lcg(21);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * 0.1;
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p + noise() * 0.2, 6.0);
        }
        // The weak entry at its own place, 2 mm from sticker 0. It is seen together with
        // entry 0 in the same frames, so the join never considers the pair.
        let weak_pos = truth[0] + Vec3::new(2.0, 0.0, 0.0);
        let weak_id = map.add(weak_pos, 6.0);
        // `map.add` counts one observation; the initial prune uses this field, so set the
        // counts the frames below actually give (60 for the good entries, 3 for the weak).
        for m in map.markers.iter_mut() {
            m.observations = 60;
        }
        map.markers.iter_mut().find(|m| m.id == weak_id).unwrap().observations = 3;
        let mut frames = Vec::new();
        for f in 0..60u64 {
            let t = f as f32 * 0.05;
            let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
            let inv = tf.inverse();
            let mut markers: Vec<(u32, Vec3)> = truth
                .iter()
                .enumerate()
                .map(|(i, p)| (i as u32, inv.transform_point3(*p) + noise()))
                .collect();
            if f < 3 {
                // Seen in the first 3 frames only, at its own place (consistent observations).
                markers.push((weak_id, inv.transform_point3(weak_pos) + noise()));
            }
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        let report = refine_map(&mut map, &mut frames, 2, 50);
        assert!(!map.markers.iter().any(|m| m.id == weak_id), "the weak entry is gone from the stored map: {report:?}");
        assert_eq!(map.len(), 6, "all six good entries stay");
        // Review map-code-6: the weak-entry removal is reported in its own field, not in
        // `pruned` (which keeps the meaning doubtful() was measured with: seen too few times).
        assert_eq!(report.weak_left_out, 1, "the removal is counted in the report: {report:?}");
        assert_eq!(report.pruned, 0, "no entry was seen too few times: {report:?}");
        let worst = worst_distance_error(&map, &truth);
        assert!(worst < 0.2, "worst distance error {worst} mm among the kept entries");
    }

    /// Step E safety net, residual criterion ([`prune_weak_entries`] directly): an entry
    /// whose median residual over all its observations stays above
    /// max([`OUTLIER_MIN_MM`], [`OUTLIER_MEDIANS`] x the map's median) is left out, even when
    /// it is held by enough frames (the count criterion does not apply). Hand-crafted
    /// residuals: the good entries sit at 0.05 mm, the weak entry's observations at 2 mm, so
    /// its median (2 mm) is far above the limit (max(0.3, 4 x 0.05) = 0.3 mm). Five good
    /// entries, so removing the weak one leaves 5 >= MIN_MAP_MARKERS (review map-code-9: the
    /// pruning is skipped when fewer would remain). Through `refine_map` this state is hard
    /// to construct synthetically (the refinement moves an entry towards the majority of its
    /// observations and the outlier rejection drops the rest); the orbit case that motivated
    /// the rule (seed 4, entry with 4 kept of 17 observations at up to 2.2 mm) is covered by
    /// the count criterion and the end-to-end measurements.
    #[test]
    fn an_entry_with_high_residuals_is_left_out_even_when_well_observed() {
        let mut map = MarkerMap::new();
        let mut good_ids = Vec::new();
        for i in 0..5u32 {
            good_ids.push(map.add(Vec3::new(50.0 * i as f32, 0.0, 0.0), 6.0));
        }
        let weak = map.add(Vec3::new(300.0, 0.0, 0.0), 6.0);
        for m in map.markers.iter_mut() {
            m.observations = 60;
        }
        // 60 frames with the identity pose; observations placed to give the residuals above:
        // good entries always at 0.05 mm, the weak entry always at 2 mm.
        let mut frames = Vec::new();
        for f in 0..60u64 {
            let mut markers: Vec<(u32, Vec3)> = good_ids
                .iter()
                .enumerate()
                .map(|(i, &id)| (id, Vec3::new(50.0 * i as f32 + 0.05, 0.0, 0.0)))
                .collect();
            markers.push((weak, Vec3::new(302.0, 0.0, 0.0)));
            frames.push(FrameObservation { frame_index: f, pose: Transform::default(), markers });
        }
        let removed = prune_weak_entries(&mut map, &frames, &all_kept(&frames));
        assert_eq!(removed, 1, "exactly the weak entry is removed");
        assert!(!map.markers.iter().any(|m| m.id == weak), "the high-residual entry is gone");
        assert!(good_ids.iter().all(|id| map.markers.iter().any(|m| m.id == *id)), "the good entries stay");
        // And the count criterion alone: an entry with few kept observations but low
        // residuals is removed too. 60 frames, so the count limit is 5; the weak entry has 3.
        let mut map2 = MarkerMap::new();
        let mut good2 = Vec::new();
        for i in 0..5u32 {
            good2.push(map2.add(Vec3::new(50.0 * i as f32, 0.0, 0.0), 6.0));
        }
        let w = map2.add(Vec3::new(300.0, 0.0, 0.0), 6.0);
        for m in map2.markers.iter_mut() {
            m.observations = 60;
        }
        map2.markers.iter_mut().find(|m| m.id == w).unwrap().observations = 3;
        let mut frames2 = Vec::new();
        for f in 0..60u64 {
            let mut markers: Vec<(u32, Vec3)> = good2
                .iter()
                .enumerate()
                .map(|(i, &id)| (id, Vec3::new(50.0 * i as f32 + 0.05, 0.0, 0.0)))
                .collect();
            if f < 3 {
                markers.push((w, Vec3::new(300.05, 0.0, 0.0)));
            }
            frames2.push(FrameObservation { frame_index: f, pose: Transform::default(), markers });
        }
        let removed2 = prune_weak_entries(&mut map2, &frames2, &all_kept(&frames2));
        assert_eq!(removed2, 1, "the few-observations entry is removed");
        assert!(!map2.markers.iter().any(|m| m.id == w), "the weak entry is gone");
        assert!(good2.iter().all(|id| map2.markers.iter().any(|m| m.id == *id)), "the good entries stay");
    }


    // ------------------------------------------------------ review step 3 (2026-12-24)

    /// A scene with `n_doubles` stickers each entered twice, `double_mm` apart, plus `n` true
    /// stickers. Each double's two entries are seen in disjoint halves of the frames (never
    /// together). `doubles_last`: the double entries are added after all other entries (list
    /// positions at the end) or interleaved. Returns (map, frames, truth, double ids).
    fn scene_with_many_doubles(
        seed: u64,
        n: usize,
        n_doubles: usize,
        n_frames: u64,
        noise_mm: f32,
        double_mm: f32,
        doubles_last: bool,
    ) -> (MarkerMap, Vec<FrameObservation>, Vec<Vec3>, Vec<u32>) {
        let truth = constellation(seed, n);
        let mut rng = Lcg(seed ^ 0x5eed);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * noise_mm);
        let mut map = MarkerMap::new();
        let mut double_ids = Vec::new();
        // First entries of the doubled stickers (0..n_doubles), drifted by half the distance.
        for (i, p) in truth.iter().enumerate() {
            let off = if i < n_doubles { 0.5 * double_mm } else { 0.3 };
            map.add(*p + Vec3::new(off, 0.0, 0.0) + noise() * 0.5, 6.0);
        }
        // The second entries. With `doubles_last` they come after every other entry (the list
        // positions the stale-index panic needed); otherwise right after their first entry.
        let mut second_entries: Vec<(usize, u32)> = Vec::new();
        for i in 0..n_doubles {
            let id = map.add(truth[i] + Vec3::new(-0.5 * double_mm, 0.0, 0.0) + noise() * 0.5, 6.0);
            double_ids.push(id);
            second_entries.push((i, id));
        }
        if !doubles_last {
            // Rebuild interleaved: first entry, its double, next entry, ... (ids re-dealt).
            let mut map2 = MarkerMap::new();
            let mut new_double_ids = Vec::new();
            for (i, p) in truth.iter().enumerate() {
                let off = if i < n_doubles { 0.5 * double_mm } else { 0.3 };
                map2.add(*p + Vec3::new(off, 0.0, 0.0), 6.0);
                if i < n_doubles {
                    let id = map2.add(truth[i] + Vec3::new(-0.5 * double_mm, 0.0, 0.0), 6.0);
                    new_double_ids.push(id);
                }
            }
            for m in map2.markers.iter_mut() {
                m.observations = 6;
            }
            // Frames below reference ids by INDEX of the truth sticker; rebuild them for map2.
            let mut frames = Vec::new();
            for f in 0..n_frames {
                let t = f as f32 * 0.05;
                let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
                let inv = tf.inverse();
                let mut markers = Vec::new();
                for (i, p) in truth.iter().enumerate() {
                    if i < n_doubles {
                        // First entry early, the double late: never in the same frame. The ids
                        // in map2: first entry of sticker i has id 2*i, its double 2*i+1.
                        let id = if f < n_frames / 2 { (2 * i) as u32 } else { (2 * i + 1) as u32 };
                        markers.push((id, inv.transform_point3(*p) + noise()));
                        continue;
                    }
                    if (i as u64 + f) % 4 == 0 {
                        continue;
                    }
                    // Id of sticker i in map2: 2*n_doubles + (i - n_doubles).
                    let id = (2 * n_doubles + (i - n_doubles)) as u32;
                    markers.push((id, inv.transform_point3(*p) + noise()));
                }
                frames.push(FrameObservation { frame_index: f, pose: tf, markers });
            }
            return (map2, frames, truth, new_double_ids);
        }
        for m in map.markers.iter_mut() {
            m.observations = 6;
        }
        let mut frames = Vec::new();
        for f in 0..n_frames {
            let t = f as f32 * 0.05;
            let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
            let inv = tf.inverse();
            let mut markers = Vec::new();
            for (i, p) in truth.iter().enumerate() {
                if i < n_doubles {
                    let id = if f < n_frames / 2 { i as u32 } else { double_ids[i] };
                    markers.push((id, inv.transform_point3(*p) + noise()));
                    continue;
                }
                if (i as u64 + f) % 4 == 0 {
                    continue;
                }
                markers.push((i as u32, inv.transform_point3(*p) + noise()));
            }
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        let _ = second_entries;
        (map, frames, truth, double_ids)
    }

    /// map-code-2 (high): two or more doubles in one map panicked the join — the first accepted
    /// join removes an entry and the next candidate still used the old list positions ('the len
    /// is 11 but the index is 11'). The app crashed when the capture was stopped, with the
    /// observations already taken out. With ids instead of positions and a skip when one id is
    /// gone, 2, 3 and 4 doubles all join, in every list position, without a panic.
    #[test]
    fn many_doubles_join_without_a_stale_index_panic() {
        for &n_doubles in &[2usize, 3, 4] {
            for &doubles_last in &[true, false] {
                for seed in 41..45u64 {
                    let (mut map, mut frames, truth, double_ids) =
                        scene_with_many_doubles(seed, 10, n_doubles, 24, 0.05, 6.0, doubles_last);
                    let before = map.len();
                    // Must not panic (the old code panicked here with 2+ doubles last in the
                    // list) and must join every double.
                    let report = refine_map(&mut map, &mut frames, 2, 50);
                    println!("{n_doubles} doubles (last={doubles_last}, seed={seed}): {} join rounds", report.join_rounds);
                    assert_eq!(
                        report.joined, n_doubles,
                        "{n_doubles} doubles (last={doubles_last}, seed={seed}): joined {} of {n_doubles}: {report:?}",
                        report.joined
                    );
                    assert_eq!(map.len(), before - n_doubles, "one entry per sticker");
                    for id in &double_ids {
                        // Each double id is either kept (most observations) or joined away;
                        // what must not remain is two entries for one sticker.
                        let _ = id;
                    }
                    // No frame names one id twice.
                    for f in &frames {
                        let mut ids: Vec<u32> = f.markers.iter().map(|(id, _)| *id).collect();
                        ids.sort_unstable();
                        ids.dedup();
                        assert_eq!(ids.len(), f.markers.len(), "frame {} names one id twice", f.frame_index);
                    }
                    // The kept entries sit near their true stickers (distances, the frame free).
                    let worst = worst_distance_error(&map, &truth);
                    assert!(worst < 1.0, "{n_doubles} doubles (last={doubles_last}, seed={seed}): worst distance error {worst:.2} mm");
                }
            }
        }
    }


    /// map-code-6 (high): the 'check it, something moved' warning was lost whenever the map had
    /// a join candidate — even when no pair was joined. The first (baseline) refinement pruned
    /// the entries seen too few times and moved every position, so the final refinement's
    /// rms_before (on the once-refined state) always looked good and its pruned count was zero.
    /// This test: a map with one candidate pair (two real neighbours 9 mm apart, never seen
    /// together, NOT joined) and 20 entries seen only once must give the same rms_before,
    /// pruned and doubtful as the plain refinement of the same raw scene (what dev did, before
    /// the join existed). On the branch code before this fix: pruned 0, rms_before small, not
    /// doubtful — the warning lost.
    #[test]
    fn a_candidate_pair_does_not_lose_the_doubtful_warning() {
        // 12 good entries seen in every frame; 20 entries seen in exactly one frame each (a
        // capture that mixed markers moving differently). Two of the good entries are real
        // neighbours 9 mm apart, seen in disjoint halves of the frames: a candidate pair the
        // trial refuses (real neighbours tied to the common markers make the RMS jump).
        let n_good = 12usize;
        let n_once = 20usize;
        let n_frames = 20u64;
        let truth = constellation(77, n_good + n_once);
        let mut rng = Lcg(77);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * 0.1;
        let mut map = MarkerMap::new();
        for (i, p) in truth.iter().enumerate() {
            // Entries 0 and 1 are the close pair: entry 1 sits 9 mm from entry 0.
            let p = if i == 1 { truth[0] + Vec3::new(9.0, 0.0, 0.0) } else { *p };
            map.add(p + noise() * 0.5, 6.0);
        }
        for m in map.markers.iter_mut() {
            m.observations = 20;
        }
        let mut frames = Vec::new();
        for f in 0..n_frames {
            let t = f as f32 * 0.05;
            let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
            let inv = tf.inverse();
            let mut markers = Vec::new();
            for i in 0..n_good {
                // Entries 0 and 1 in disjoint halves: never seen together (a candidate pair).
                if i == 0 && f >= n_frames / 2 {
                    continue;
                }
                if i == 1 && f < n_frames / 2 {
                    continue;
                }
                let p = if i == 1 { truth[0] + Vec3::new(9.0, 0.0, 0.0) } else { truth[i] };
                markers.push((i as u32, inv.transform_point3(p) + noise()));
            }
            // The seen-once entries: entry n_good + k seen in frame k only.
            for k in 0..n_once {
                if k as u64 == f {
                    let i = n_good + k;
                    markers.push((i as u32, inv.transform_point3(truth[i]) + noise()));
                }
            }
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        // The pair must be a candidate (so the baseline refinement runs) and must NOT join.
        let (map_c, frames_c) = (map.clone(), frames.clone());
        assert!(!candidates(&map_c, &frames_c).is_empty(), "the close pair is a candidate");

        // The plain refinement of the same raw scene: what dev reported before the join existed.
        let (mut map_core, mut frames_core) = (map.clone(), frames.clone());
        let core = refine_core(&mut map_core, &mut frames_core, 2, 50);

        // The full path with the candidate pair present.
        let (mut map_full, mut frames_full) = (map, frames);
        let full = refine_map(&mut map_full, &mut frames_full, 2, 50);
        assert_eq!(full.joined, 0, "the real neighbours are not joined: {full:?}");

        // Same rms_before (the raw capture state), same pruned (the 20 seen-once entries), same
        // doubtful verdict.
        assert_eq!(
            full.rms_before_mm, core.rms_before_mm,
            "rms_before must come from the raw capture state: full {full:?} vs core {core:?}"
        );
        assert_eq!(full.pruned, core.pruned, "pruned must count the seen-once entries: full {full:?} vs core {core:?}");
        assert!(full.pruned >= 20, "the 20 seen-once entries are pruned: {full:?}");
        let kept = map_full.len();
        assert_eq!(
            crate::StoredMarkerMap::doubtful(&full, kept),
            crate::StoredMarkerMap::doubtful(&core, map_core.len()),
            "the doubtful verdict must not change: full {full:?} (kept {kept}) vs core {core:?}"
        );
        assert!(crate::StoredMarkerMap::doubtful(&full, kept), "a capture with 20 of 32 entries seen once is doubtful: {full:?}");
    }


    /// map-code-9 (a): a RIGHT map must not lose its slightly noisier stickers. 20 right
    /// stickers, 15 measured with 0.03 mm noise and 5 distant ones with 0.15 mm: the old rule
    /// (3x the map median, no absolute floor) removed 4 of the 5 although the map is right to
    /// 0.03 mm. With the absolute floor (max(0.3, 4x median)) all 20 stay.
    #[test]
    fn a_right_map_keeps_its_slightly_noisier_stickers() {
        let truth = constellation(91, 20);
        let mut rng = Lcg(91);
        // 15 stickers with 0.03 mm noise, 5 (the last) with 0.15 mm.
        let mut noise_for = |i: usize| {
            let amp = if i < 15 { 0.03 } else { 0.15 };
            Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * amp)
        };
        let mut map = MarkerMap::new();
        for (i, p) in truth.iter().enumerate() {
            map.add(*p + noise_for(i) * 0.5, 6.0);
        }
        for m in map.markers.iter_mut() {
            m.observations = 60;
        }
        let mut frames = Vec::new();
        for f in 0..60u64 {
            let t = f as f32 * 0.05;
            let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
            let inv = tf.inverse();
            let markers: Vec<(u32, Vec3)> = truth
                .iter()
                .enumerate()
                .map(|(i, p)| (i as u32, inv.transform_point3(*p) + noise_for(i)))
                .collect();
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        let report = refine_map(&mut map, &mut frames, 2, 50);
        assert_eq!(map.len(), 20, "all 20 right stickers stay: {report:?}");
        assert_eq!(report.weak_left_out, 0, "no right sticker is left out: {report:?}");
    }

    /// map-code-9 (b): a SHORT capture must not lose every sticker. Each sticker seen 4 times
    /// in 6 frames: the old fixed limit (5 kept observations) removed all 20 and the app said
    /// '0 markers were seen in at least two frames'. With the capture-length limit
    /// (clamp(6/10, 2, 5) = 2) all 20 stay.
    #[test]
    fn a_short_capture_keeps_its_stickers() {
        let truth = constellation(92, 20);
        let mut rng = Lcg(92);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * 0.06;
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p + noise() * 0.5, 6.0);
        }
        for m in map.markers.iter_mut() {
            m.observations = 4;
        }
        // 6 frames; each sticker seen in 4 of them (frames f, f+1, f+2, f+3 mod 6 pattern:
        // simply the first 4 frames for even ids, the last 4 for odd ids).
        let mut frames = Vec::new();
        for f in 0..6u64 {
            let t = f as f32 * 0.05;
            let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
            let inv = tf.inverse();
            let markers: Vec<(u32, Vec3)> = truth
                .iter()
                .enumerate()
                .filter(|(i, _)| if i % 2 == 0 { f < 4 } else { f >= 2 })
                .map(|(i, p)| (i as u32, inv.transform_point3(*p) + noise()))
                .collect();
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        let report = refine_map(&mut map, &mut frames, 2, 50);
        assert_eq!(map.len(), 20, "all 20 stickers of the short capture stay: {report:?}");
        assert_eq!(report.weak_left_out, 0, "no sticker is left out: {report:?}");
    }

    /// map-code-9: the pruning is skipped when fewer than MIN_MAP_MARKERS entries would
    /// remain — a usable map must not become none.
    #[test]
    fn the_weak_pruning_is_skipped_when_too_few_entries_would_remain() {
        // 5 entries, 4 of them weak (3 kept observations each, 60 frames so the count limit
        // is 5): the pruning would leave 1 entry (< MIN_MAP_MARKERS = 4), so it is skipped
        // and all 5 stay.
        let mut map = MarkerMap::new();
        let mut ids = Vec::new();
        for i in 0..5u32 {
            ids.push(map.add(Vec3::new(50.0 * i as f32, 0.0, 0.0), 6.0));
        }
        for m in map.markers.iter_mut() {
            m.observations = 60;
        }
        for &id in ids.iter().skip(1) {
            map.markers.iter_mut().find(|m| m.id == id).unwrap().observations = 3;
        }
        let mut frames = Vec::new();
        for f in 0..60u64 {
            let mut markers: Vec<(u32, Vec3)> = ids
                .iter()
                .enumerate()
                .map(|(i, &id)| (id, Vec3::new(50.0 * i as f32 + 0.05, 0.0, 0.0)))
                .collect();
            // The weak entries are seen in the first 3 frames only.
            if f >= 3 {
                markers.retain(|(id, _)| *id == ids[0]);
            }
            frames.push(FrameObservation { frame_index: f, pose: Transform::default(), markers });
        }
        let removed = prune_weak_entries(&mut map, &frames, &all_kept(&frames));
        assert_eq!(removed, 0, "the pruning is skipped: it would leave 1 entry (< MIN_MAP_MARKERS)");
        assert_eq!(map.len(), 5, "all 5 entries stay");
    }

    // ------------------------------------------------------ review step 4 prototype (map-code-5)

    /// A handheld orbit whose recorded poses carry drift: `n` stickers round a circle of
    /// radius `radius_mm`, the scanner orbits once plus a bit (`n_frames` frames, `n_visible`
    /// stickers per frame, a contiguous window round the circle). The recorded frame poses are
    /// the true poses composed with a drift that grows over the orbit and does NOT close
    /// (`drift_mm` at the loop closure). Stickers re-seen after the closure are entered again
    /// under new ids (`n_doubles` of them), at the place the drifted poses put them. Returns
    /// (map, frames, truth, double ids).
    fn scene_drifted_loop(
        seed: u64,
        n: usize,
        n_frames: u64,
        n_visible: usize,
        drift_mm: f32,
        n_doubles: usize,
        noise_mm: f32,
    ) -> (MarkerMap, Vec<FrameObservation>, Vec<Vec3>, Vec<u32>) {
        let radius = 100.0f32;
        let truth: Vec<Vec3> = (0..n)
            .map(|i| {
                let a = i as f32 * std::f32::consts::TAU / n as f32;
                Vec3::new(radius * a.cos(), radius * a.sin(), 0.0)
            })
            .collect();
        let mut rng = Lcg(seed ^ 0x5eed);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * noise_mm);
        // True scanner pose per frame: orbit round the circle center, looking at it.
        let true_pose = |f: u64| -> Transform {
            let a = f as f32 * std::f32::consts::TAU / n_frames as f32;
            // Scanner at radius*2 from the center, at angle a; z rotation so it faces the center.
            pose(0.0, 0.0, a + std::f32::consts::PI, Vec3::new(2.0 * radius * a.cos(), 2.0 * radius * a.sin(), 50.0))
        };
        // Recorded pose = true pose composed with a drift growing linearly over the orbit.
        // Drift in the map frame: translation (drift_mm * f/n_frames) along x plus a small
        // rotation, so the loop does not close.
        let recorded_pose = |f: u64| -> Transform {
            let t = f as f32 / n_frames as f32;
            let d = pose(0.0, 0.0, 0.002 * t * drift_mm, Vec3::new(drift_mm * t, 0.3 * drift_mm * t, 0.0));
            crate::constellation::compose(&d, &true_pose(f))
        };
        // Which stickers each frame sees: a contiguous window of n_visible round the circle,
        // centered on the scanner's angle.
        let visible = |f: u64| -> Vec<usize> {
            let a = f as f32 * std::f32::consts::TAU / n_frames as f32;
            let center = (a / std::f32::consts::TAU * n as f32).round() as i64;
            (0..n_visible)
                .map(|k| ((center + k as i64 - n_visible as i64 / 2).rem_euclid(n as i64)) as usize)
                .collect()
        };
        // The map as the drifted capture grows it: first pass entries at the place the drifted
        // poses put them (drift at the time first seen), re-entries after the closure under new
        // ids. Simplify: entry of sticker i (first pass) sits at truth[i] + drift(f_first(i));
        // the double entry sits at truth[i] + drift(f_second(i)).
        let first_seen = |i: usize| -> u64 {
            (0..n_frames).find(|&f| visible(f).contains(&i)).unwrap_or(0)
        };
        let mut map = MarkerMap::new();
        for (i, p) in truth.iter().enumerate() {
            let f = first_seen(i);
            let t = f as f32 / n_frames as f32;
            let off = Vec3::new(drift_mm * t, 0.3 * drift_mm * t, 0.0);
            map.add(*p + off + noise() * 0.5, 6.0);
        }
        // Re-entries: the first n_doubles stickers of the window at the closure are entered
        // again (the tracker adds a new entry beyond merge_mm = 5 mm from the old one).
        let closure_frame = n_frames - 1;
        let closure_vis = visible(closure_frame);
        let mut double_ids = Vec::new();
        let mut doubled: Vec<usize> = Vec::new();
        for &i in closure_vis.iter().take(n_doubles) {
            // Only re-enter when the drifted place is beyond merge_mm from the first entry.
            let t = closure_frame as f32 / n_frames as f32;
            let off = Vec3::new(drift_mm * t, 0.3 * drift_mm * t, 0.0);
            let f0 = first_seen(i);
            let t0 = f0 as f32 / n_frames as f32;
            let off0 = Vec3::new(drift_mm * t0, 0.3 * drift_mm * t0, 0.0);
            if off.distance(off0) < 5.0 {
                continue;
            }
            let id = map.add(truth[i] + off + noise() * 0.5, 6.0);
            double_ids.push(id);
            doubled.push(i);
        }
        for m in map.markers.iter_mut() {
            m.observations = 6;
        }
        // Frames: observations from the TRUE poses (the sensor measures the true geometry),
        // recorded with the DRIFTED poses; ids: first-pass entries before the closure, the
        // double ids for the doubled stickers at and after the closure.
        let mut frames = Vec::new();
        for f in 0..n_frames {
            let tp = true_pose(f);
            let inv = tp.inverse();
            let mut markers = Vec::new();
            for &i in &visible(f) {
                let after_closure = f as f32 / n_frames as f32 > 0.75;
                let id = if after_closure {
                    doubled.iter().position(|&d| d == i).map(|k| double_ids[k]).unwrap_or(i as u32)
                } else {
                    i as u32
                };
                markers.push((id, inv.transform_point3(truth[i]) + noise()));
            }
            frames.push(FrameObservation { frame_index: f, pose: recorded_pose(f), markers });
        }
        (map, frames, truth, double_ids)
    }

    /// A plate with stickers on BOTH faces (review map-code-5, the safety scene): 6 stickers on
    /// the top face (z = thickness) and 6 on the bottom face (z = 0), each bottom sticker a few
    /// mm off its top neighbour (non-rigid per-sticker offsets, so no rigid motion maps one
    /// face's pattern onto the other). The scanner sees the top face in the first half of the
    /// frames and the bottom face in the second half: opposite stickers are never seen together,
    /// stand 6-8 mm apart (candidate pairs), and share NO other sticker between their frames.
    /// Two real stickers on the two faces must never be joined. Returns (map, frames, truth).
    fn scene_plate_two_faces(seed: u64, noise_mm: f32) -> (MarkerMap, Vec<FrameObservation>, Vec<Vec3>) {
        let thickness = 6.0f32;
        let top_xy: Vec<(f32, f32)> = vec![(-40.0, -20.0), (0.0, -20.0), (40.0, -20.0), (-40.0, 20.0), (0.0, 20.0), (40.0, 20.0)];
        // Non-rigid per-sticker offsets of the bottom stickers against their top neighbours.
        let offsets: Vec<(f32, f32)> = vec![(3.0, 1.0), (-2.0, 3.0), (4.0, -2.0), (-3.0, -3.0), (2.0, 4.0), (-4.0, 1.0)];
        let mut truth: Vec<Vec3> = Vec::new();
        for &(x, y) in &top_xy {
            truth.push(Vec3::new(x, y, thickness));
        }
        for (k, &(x, y)) in top_xy.iter().enumerate() {
            truth.push(Vec3::new(x + offsets[k].0, y + offsets[k].1, 0.0));
        }
        let mut rng = Lcg(seed ^ 0x5eed);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * noise_mm);
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p + noise() * 0.5, 6.0);
        }
        for m in map.markers.iter_mut() {
            m.observations = 20;
        }
        // 40 frames: 0..20 above the plate looking down (sees the top stickers), 20..40 below
        // looking up (sees the bottom stickers). Exact poses.
        let mut frames = Vec::new();
        for f in 0..40u64 {
            let above = f < 20;
            let tf = if above {
                pose(0.0, 0.0, 0.0, Vec3::new(0.0, 0.0, 150.0))
            } else {
                pose(std::f32::consts::PI, 0.0, 0.0, Vec3::new(0.0, 0.0, -150.0))
            };
            let inv = tf.inverse();
            let mut markers = Vec::new();
            for i in 0..6usize {
                let idx = if above { i } else { 6 + i };
                markers.push((idx as u32, inv.transform_point3(truth[idx]) + noise()));
            }
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        (map, frames, truth)
    }

    /// Review map-code-5 (the fault): a handheld orbit whose recorded poses carry drift re-enters
    /// stickers after the loop closes, and the old per-pair trial joined almost none of them
    /// (second reader: 0 of 180 candidate pairs with two or more re-entered stickers; measured on
    /// this scene with the old code: 0-1 of 4 joined, worst distance error 22-26 mm). With case 1
    /// (common stickers) and case 2 (the joint trial of all pairs of the closure, at least 3)
    /// every re-entered sticker is resolved: one entry per true sticker, the distances back at
    /// the noise level. The recorded poses carry the drift (the scene generator composes the true
    /// poses with a drift that does not close), as the second reader asked.
    #[test]
    fn drifted_loop_closure_doubles_join() {
        for seed in [7u64, 8] {
            for &drift in &[5.0f32, 9.0] {
                for &n_doubles in &[4usize, 7] {
                    for &noise in &[0.05f32, 0.15] {
                        let (mut map, mut frames, truth, _) =
                            scene_drifted_loop(seed, 24, 120, 7, drift, n_doubles, noise);
                        let report = refine_map(&mut map, &mut frames, 2, 50);
                        let worst = worst_distance_error(&map, &truth);
                        println!(
                            "seed {seed} drift {drift} doubles {n_doubles} noise {noise}: entries -> {}, joined {}, worst {worst:.3} mm, {} join rounds",
                            map.len(), report.joined, report.join_rounds
                        );
                        assert_eq!(map.len(), 24, "seed {seed} drift {drift} doubles {n_doubles} noise {noise}: one entry per true sticker (joined {})", report.joined);
                        assert!(report.joined >= 3, "seed {seed} drift {drift} doubles {n_doubles} noise {noise}: the closure's doubles join: {report:?}");
                        assert!(worst < 0.5, "seed {seed} drift {drift} doubles {n_doubles} noise {noise}: worst distance error {worst:.3} mm");
                        for f in &frames {
                            let mut ids: Vec<u32> = f.markers.iter().map(|(id, _)| *id).collect();
                            ids.sort_unstable();
                            ids.dedup();
                            assert_eq!(ids.len(), f.markers.len(), "frame {} names one id twice", f.frame_index);
                        }
                    }
                }
            }
        }
    }

    /// Adds two real stickers `apart` mm from each other to a [`scene_drifted_loop`], one seen in
    /// frames 10..30 and the other in 30..50 (the two faces of a thin wall): a candidate pair that
    /// shares other stickers, never shares a picture and is no double. `x` places the pair.
    fn add_unseen_pair(map: &mut MarkerMap, frames: &mut [FrameObservation], truth: &mut Vec<Vec3>, drift_mm: f32, x: f32, apart: f32) {
        for (k, range) in [10usize..30, 30..50].into_iter().enumerate() {
            let p = Vec3::new(x, 80.0, 10.0 + k as f32 * apart);
            let drift = |f: usize| {
                let t = f as f32 / frames.len() as f32;
                pose(0.0, 0.0, 0.002 * t * drift_mm, Vec3::new(drift_mm * t, 0.3 * drift_mm * t, 0.0))
            };
            let id = map.add(drift(range.start).transform_point3(p), 6.0);
            map.markers.iter_mut().find(|m| m.id == id).unwrap().observations = 6;
            truth.push(p);
            let seen: Vec<Vec3> = range.clone().map(|f| frames[f].pose.inverse().transform_point3(drift(f).transform_point3(p))).collect();
            for (f, q) in range.zip(seen) {
                frames[f].markers.push((id, q));
            }
        }
    }

    /// Review of markers-2: one pair of real stickers that never shares a picture stands in the
    /// first joint trial of a loop closure. It disagrees by millimetres, and the 0.25 mm test
    /// then took every judged pair out with it, the real doubles too: nothing joined.
    #[test]
    fn a_pair_of_real_stickers_does_not_stop_the_loop_doubles_joining() {
        for seed in [7u64, 8, 9, 10] {
            for drift in [5.0f32, 9.0] {
                for apart in [4.0f32, 6.0, 10.0] {
                    let (mut map, mut frames, mut truth, _) = scene_drifted_loop(seed, 24, 120, 7, drift, 4, 0.05);
                    add_unseen_pair(&mut map, &mut frames, &mut truth, drift, 0.0, apart);
                    let report = refine_map(&mut map, &mut frames, 2, 50);
                    println!("seed {seed} drift {drift} apart {apart}: entries {}, joined {}, {} join rounds", map.len(), report.joined, report.join_rounds);
                    assert_eq!(map.len(), 26, "seed {seed} drift {drift} apart {apart}: one entry per real sticker: {report:?}");
                }
            }
        }
    }

    /// The same with four such pairs: dropped one trial each, they used up the budget of
    /// rounds before the real doubles were tried alone.
    #[test]
    fn several_pairs_of_real_stickers_do_not_use_up_the_rounds() {
        for seed in [7u64, 8, 9, 10] {
            for drift in [5.0f32, 9.0] {
                for apart in [6.0f32, 10.0] {
                    let (mut map, mut frames, mut truth, _) = scene_drifted_loop(seed, 24, 120, 7, drift, 4, 0.05);
                    for x in [-40.0f32, -20.0, 0.0, 20.0] {
                        add_unseen_pair(&mut map, &mut frames, &mut truth, drift, x, apart);
                    }
                    let report = refine_map(&mut map, &mut frames, 2, 50);
                    println!("seed {seed} drift {drift} apart {apart}: entries {}, joined {}, {} join rounds", map.len(), report.joined, report.join_rounds);
                    assert_eq!(map.len(), 32, "seed {seed} drift {drift} apart {apart}: one entry per real sticker: {report:?}");
                }
            }
        }
    }

    /// Review map-code-5 (the safety scene the second reader asked for): two REAL stickers on the
    /// two faces of a plate, 6-8 mm apart, never seen together, sharing no other sticker between
    /// their frames — candidate pairs that case 2 must never join. With both acceptance guards
    /// switched off the joint trial wrongly joins all 6 pairs (12 -> 6 entries, measured); each
    /// guard alone still refuses (measured). The bottom face's pattern differs from the top
    /// face's non-rigidly (per-sticker offsets), so no rigid motion maps one onto the other and
    /// the misfit cannot hide.
    #[test]
    fn plate_two_faces_never_join() {
        for seed in [3u64, 4] {
            for &noise in &[0.05f32, 0.15] {
                let (mut map, mut frames, truth) = scene_plate_two_faces(seed, noise);
                let before = map.len();
                assert_eq!(candidates(&map, &frames).len(), 6, "the six opposite pairs are candidates");
                let report = refine_map(&mut map, &mut frames, 2, 50);
                let worst = worst_distance_error(&map, &truth);
                println!("plate seed {seed} noise {noise}: entries {before} -> {}, joined {}, worst {worst:.3} mm", map.len(), report.joined);
                assert_eq!(report.joined, 0, "plate seed {seed} noise {noise}: stickers on the two faces are never joined: {report:?}");
                assert_eq!(map.len(), before, "plate seed {seed} noise {noise}: no entry lost");
                assert!(worst < 0.2, "plate seed {seed} noise {noise}: worst distance error {worst:.3} mm");
            }
        }
    }

    // ------------------------------------------------------ second review (2026-12-24)

    /// Second review, finding 1 (high), the rigidly-aligned variant: a plate whose bottom
    /// stickers sit at the SAME (x, y) as the top ones, so a rigid motion (a translation by the
    /// thickness) maps one face's pattern exactly onto the other. The joint trial refits every
    /// frame pose freely, so the top frames shift by half the thickness and the bottom frames by
    /// the other half, both acceptance guards pass, and the opposite stickers join into one
    /// entry — a wrong map that phase 2 then tracks against with fixed poses millimetres off.
    /// The faces share no other sticker and are seen from opposite viewing directions; case 2
    /// must refuse them. Returns (map, frames, truth).
    fn scene_plate_two_faces_rigid(seed: u64, noise_mm: f32, thickness: f32) -> (MarkerMap, Vec<FrameObservation>, Vec<Vec3>) {
        let top_xy: Vec<(f32, f32)> = vec![(-40.0, -20.0), (0.0, -20.0), (40.0, -20.0), (-40.0, 20.0), (0.0, 20.0), (40.0, 20.0)];
        let mut truth: Vec<Vec3> = Vec::new();
        for &(x, y) in &top_xy {
            truth.push(Vec3::new(x, y, thickness));
        }
        for &(x, y) in &top_xy {
            truth.push(Vec3::new(x, y, 0.0));
        }
        let mut rng = Lcg(seed ^ 0x5eed);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * noise_mm);
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p + noise() * 0.5, 6.0);
        }
        for m in map.markers.iter_mut() {
            m.observations = 20;
        }
        // 40 frames: 0..20 above the plate looking down (camera forward is +Y of the sensor
        // frame, so a -90 deg X rotation looks along -Z), 20..40 below looking up. Exact poses.
        let mut frames = Vec::new();
        for f in 0..40u64 {
            let above = f < 20;
            let tf = if above {
                pose(-std::f32::consts::FRAC_PI_2, 0.0, 0.0, Vec3::new(0.0, 0.0, 150.0))
            } else {
                pose(std::f32::consts::FRAC_PI_2, 0.0, 0.0, Vec3::new(0.0, 0.0, -150.0))
            };
            let inv = tf.inverse();
            let mut markers = Vec::new();
            for i in 0..6usize {
                let idx = if above { i } else { 6 + i };
                markers.push((idx as u32, inv.transform_point3(truth[idx]) + noise()));
            }
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        (map, frames, truth)
    }

    /// Second review, finding 1 (high): opposite faces with rigidly aligned patterns must never
    /// join, at any plate thickness in the candidate range.
    #[test]
    fn opposite_faces_with_rigidly_aligned_patterns_never_join() {
        for &thickness in &[6.0f32, 8.0, 11.5] {
            let (mut map, mut frames, truth) = scene_plate_two_faces_rigid(5, 0.05, thickness);
            let before = map.len();
            assert_eq!(candidates(&map, &frames).len(), 6, "thickness {thickness}: the six opposite pairs are candidates");
            let report = refine_map(&mut map, &mut frames, 2, 50);
            let worst = worst_distance_error(&map, &truth);
            println!("rigid plate {thickness} mm: entries {before} -> {}, joined {}, worst {worst:.3} mm", map.len(), report.joined);
            assert_eq!(report.joined, 0, "thickness {thickness}: opposite faces are never joined: {report:?}");
            assert_eq!(map.len(), before, "thickness {thickness}: no entry lost");
            assert!(worst < 0.2, "thickness {thickness}: worst distance error {worst:.3} mm");
        }
    }

    /// Second review, finding 1 (high), the bridged variant: opposite-face pairs share four
    /// bridge markers (seen with the top stickers in the bridge frames above and with the
    /// bottom stickers in the bridge frames below), so case 1 already decides them — 8 mm
    /// apart, far beyond the 1 mm noise limit — and they must not reach case 2, where the joint
    /// trial's free pose refit lets the numerous face frames outvote the few rigid bridge frames
    /// and joins them anyway. Returns (map, frames, truth).
    fn scene_plate_bridged(seed: u64, noise_mm: f32, thickness: f32) -> (MarkerMap, Vec<FrameObservation>, Vec<Vec3>) {
        let top_xy: Vec<(f32, f32)> = vec![(-40.0, -20.0), (0.0, -20.0), (40.0, -20.0), (-40.0, 20.0), (0.0, 20.0), (40.0, 20.0)];
        // Four bridge markers off the plate, non-coplanar, spanning both sides of it.
        let bridges: Vec<Vec3> = vec![
            Vec3::new(-70.0, -40.0, -25.0),
            Vec3::new(70.0, -40.0, 10.0),
            Vec3::new(-70.0, 40.0, 25.0),
            Vec3::new(70.0, 40.0, 40.0),
        ];
        let mut truth: Vec<Vec3> = Vec::new();
        for &(x, y) in &top_xy {
            truth.push(Vec3::new(x, y, thickness));
        }
        for &(x, y) in &top_xy {
            truth.push(Vec3::new(x, y, 0.0));
        }
        truth.extend(bridges.iter().copied());
        let mut rng = Lcg(seed ^ 0x5eed);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * noise_mm);
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p + noise() * 0.5, 6.0);
        }
        for m in map.markers.iter_mut() {
            m.observations = 20;
        }
        let mut frames = Vec::new();
        let mut push = |f: u64, tf: Transform, ids: &[usize]| {
            let inv = tf.inverse();
            let markers = ids.iter().map(|&i| (i as u32, inv.transform_point3(truth[i]) + noise())).collect();
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        };
        let top_ids: Vec<usize> = (0..6).collect();
        let bottom_ids: Vec<usize> = (6..12).collect();
        let bridge_ids: Vec<usize> = (12..16).collect();
        let mut f = 0u64;
        // 150 face frames per side (the numerous frames that outvote the bridge frames).
        for k in 0..150u64 {
            let tf = pose(-std::f32::consts::FRAC_PI_2, 0.0, 0.002 * k as f32, Vec3::new(0.05 * k as f32, 0.0, 150.0));
            push(f, tf, &top_ids);
            f += 1;
        }
        for k in 0..150u64 {
            let tf = pose(std::f32::consts::FRAC_PI_2, 0.0, 0.002 * k as f32, Vec3::new(0.05 * k as f32, 0.0, -150.0));
            push(f, tf, &bottom_ids);
            f += 1;
        }
        // 3 bridge frames per side: they see the bridge markers together with one face.
        for k in 0..3u64 {
            let tf = pose(-0.3, 0.0, 0.0, Vec3::new(0.0, -200.0 + 10.0 * k as f32, 60.0));
            let mut ids = bridge_ids.clone();
            ids.extend(top_ids.iter().copied());
            push(f, tf, &ids);
            f += 1;
        }
        for k in 0..3u64 {
            let tf = pose(2.84, 0.0, 0.0, Vec3::new(0.0, 200.0 - 10.0 * k as f32, -60.0));
            let mut ids = bridge_ids.clone();
            ids.extend(bottom_ids.iter().copied());
            push(f, tf, &ids);
            f += 1;
        }
        (map, frames, truth)
    }

    /// Second review, finding 1 (high): pairs that case 1 already decided (enough shared other
    /// stickers, and apart beyond the noise limit) must not be retried by case 2.
    #[test]
    fn bridged_opposite_faces_decided_apart_never_reach_case_2() {
        let (mut map, mut frames, truth) = scene_plate_bridged(6, 0.05, 8.0);
        let before = map.len();
        let cands = candidates(&map, &frames);
        assert_eq!(cands.len(), 6, "the six opposite pairs are candidates");
        for c in &cands {
            assert!(
                shared_others(&frames, c.a, c.b) >= JOIN_CASE1_SHARED_MIN,
                "pair ({}, {}) shares only {} others: case 1 must apply", c.a, c.b, shared_others(&frames, c.a, c.b)
            );
        }
        let report = refine_map(&mut map, &mut frames, 2, 50);
        let worst = worst_distance_error(&map, &truth);
        println!("bridged plate: entries {before} -> {}, joined {}, worst {worst:.3} mm, report {report:?}", map.len(), report.joined);
        assert_eq!(report.joined, 0, "case 1 decided the pairs apart; case 2 must not join them: {report:?}");
        assert_eq!(map.len(), before, "no entry lost");
        assert!(worst < 0.2, "worst distance error {worst:.3} mm");
    }

    /// A thin upright sheet (faces along +-Y, `thick` mm apart) with exactly opposite sticker
    /// pairs at `pairs` (x, z) and five base stickers on the table that both sides see. The scanner
    /// looks down at 60 degrees, first from the front, then from the back. Ids: 0..5 base, then
    /// the front faces, then the back faces.
    fn scene_upright_sheet(seed: u64, noise_mm: f32, thick: f32, pairs: &[(f32, f32)]) -> (MarkerMap, Vec<FrameObservation>, Vec<Vec3>) {
        let n = pairs.len();
        let mut truth: Vec<Vec3> = vec![Vec3::new(-40.0, -6.0, 0.0), Vec3::new(40.0, -6.0, 0.0), Vec3::new(-25.0, 7.0, 0.0), Vec3::new(25.0, 8.0, 0.0), Vec3::new(0.0, -9.0, 0.0)];
        truth.extend(pairs.iter().map(|&(x, z)| Vec3::new(x, -0.5 * thick, z)));
        truth.extend(pairs.iter().map(|&(x, z)| Vec3::new(x, 0.5 * thick, z)));
        let mut rng = Lcg(seed ^ 0x5eed);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * noise_mm);
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p + noise() * 0.5, 6.0);
        }
        for m in map.markers.iter_mut() {
            m.observations = 20;
        }
        let mut frames = Vec::new();
        for f in 0..40u64 {
            let front = f < 20;
            let tilt = glam::Quat::from_rotation_x(-60f32.to_radians());
            let turn = if front { glam::Quat::IDENTITY } else { glam::Quat::from_rotation_z(std::f32::consts::PI) };
            let q = turn * tilt;
            let at = Vec3::new(0.4 * (f % 20) as f32 - 4.0, 0.0, 20.0) - q * Vec3::Y * 150.0;
            let tf = Transform::from_rotation_translation(q, at);
            let inv = tf.inverse();
            let face = if front { 5..5 + n } else { 5 + n..5 + 2 * n };
            let markers = (0..5).chain(face).map(|i| (i as u32, inv.transform_point3(truth[i]) + noise())).collect();
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        (map, frames, truth)
    }

    /// Review markers-2: pairs that case 1 refused as two real stickers (enough shared others,
    /// and apart beyond the noise) go on into case 2, whose side limit of 1 mm let the sticker
    /// pairs on the two faces of a 2 mm upright sheet become one entry each. With six pairs on a
    /// 1 mm sheet the poses line some pairs up and share the misfit out, so dropping only the
    /// worst pair still joined four.
    #[test]
    fn stickers_on_the_two_faces_of_a_thin_upright_sheet_stay_apart() {
        let four = [(-10.0f32, 15.0f32), (10.0, 15.0), (-10.0, 35.0), (10.0, 35.0)];
        let six = [(-10.0f32, 15.0f32), (10.0, 15.0), (-10.0, 35.0), (10.0, 35.0), (-28.0, 25.0), (28.0, 25.0)];
        for (thick, pairs) in [(2.0f32, &four[..]), (1.0, &six[..])] {
            for seed in [3u64, 4, 5] {
                let (mut map, mut frames, truth) = scene_upright_sheet(seed, 0.05, thick, pairs);
                let n = pairs.len() as u32;
                let cands = candidates(&map, &frames);
                let fwd = mean_forwards(&frames);
                for i in 0..n {
                    let (a, b) = (5 + i, 5 + n + i);
                    assert!(cands.iter().any(|c| (c.a.min(c.b), c.a.max(c.b)) == (a, b)), "pair {a}/{b} is no candidate: {cands:?}");
                    assert!(fwd[&a].dot(fwd[&b]) > 0.0, "pair {a}/{b} is seen from opposite directions: the scene does not reach case 2");
                }
                let report = refine_map(&mut map, &mut frames, 2, 50);
                let worst = worst_distance_error(&map, &truth);
                println!("upright {thick} mm sheet, {n} pairs, seed {seed}: entries {}, joined {}, worst {worst:.3} mm, {} join rounds", map.len(), report.joined, report.join_rounds);
                assert_eq!(report.joined, 0, "{thick} mm, seed {seed}: the two faces were joined: {report:?}");
                assert_eq!(map.len(), truth.len(), "{thick} mm, seed {seed}");
            }
        }
    }

    /// Review markers-1: many candidate pairs that no join can settle cost a bounded number of
    /// refinement rounds (the refinement runs on the window's thread). Twelve real pairs 6-8 mm
    /// apart, each with its own offset, seen from one side: half the frames see one set, half the
    /// other, linked by one common sticker.
    #[test]
    fn joining_hopeless_pairs_stays_within_its_budget_of_rounds() {
        let mut truth: Vec<Vec3> = vec![Vec3::new(45.0, 100.0, 5.0)];
        for i in 0..12usize {
            truth.push(Vec3::new(30.0 * (i % 4) as f32, 30.0 * (i / 4) as f32, (i % 3) as f32 * 6.0));
        }
        for i in 0..12usize {
            let angle = i as f32 * 2.4;
            let offset = Vec3::new(angle.cos(), angle.sin(), 0.3 * (1.7 * i as f32).sin()).normalize() * (6.0 + (i % 5) as f32 * 0.5);
            truth.push(truth[1 + i] + offset);
        }
        let mut rng = Lcg(91);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * 0.1;
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p + noise() * 0.5, 6.0);
        }
        for m in map.markers.iter_mut() {
            m.observations = 20;
        }
        let mut frames = Vec::new();
        for f in 0..48u64 {
            let t = f as f32 * 0.05;
            let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
            let inv = tf.inverse();
            // Each frame sees the common sticker and a run of two of its set: the refinement
            // settles slowly, as along a long capture.
            let first = if f < 24 { 1 } else { 13 };
            let run = (0..2).map(|k| first + (f as usize + k) % 12);
            let markers = std::iter::once(0).chain(run).map(|i: usize| (i as u32, inv.transform_point3(truth[i]) + noise())).collect();
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        assert_eq!(candidates(&map, &frames).len(), 12, "the twelve pairs are the candidates");
        assert!(candidates(&map, &frames).iter().all(|c| shared_others(&frames, c.a, c.b) < JOIN_CASE1_SHARED_MIN), "case 2 decides them");
        let report = refine_map(&mut map, &mut frames, 2, 50);
        println!("twelve hopeless pairs: joined {}, {} join rounds, report {report:?}", report.joined, report.join_rounds);
        assert_eq!(report.joined, 0, "real stickers were joined: {report:?}");
        assert_eq!(map.len(), 25);
        assert!(report.join_rounds <= JOIN_MAX_ROUNDS, "{} rounds spent on joining", report.join_rounds);
    }

    /// Second review, finding 3 (medium) scene: six stickers seen in 27 frames; five are clean
    /// every frame, the sixth is seen cleanly in 10 frames and through 17 grazing sightings
    /// (2.5 mm off, spread round the sticker so their mean stays on it) that `refine_core`'s
    /// outlier rejection leaves out. The sticker still holds ten kept inliers and must stay in
    /// the stored map. Returns (map, frames, truth, id of the grazing sticker).
    fn scene_grazing_outliers(seed: u64, noise_mm: f32) -> (MarkerMap, Vec<FrameObservation>, Vec<Vec3>, u32) {
        let truth = constellation(seed, 6);
        let mut rng = Lcg(seed ^ 0x5eed);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * noise_mm);
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p + noise() * 0.5, 6.0);
        }
        for m in map.markers.iter_mut() {
            m.observations = 27;
        }
        let grazing = 5u32;
        let mut frames = Vec::new();
        for f in 0..27u64 {
            let t = f as f32 * 0.05;
            let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
            let inv = tf.inverse();
            let mut markers: Vec<(u32, Vec3)> = truth
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    let mut q = inv.transform_point3(*p) + noise();
                    if i as u32 == grazing && f >= 10 {
                        // A grazing sighting: 2.5 mm off, the direction turning frame by frame so
                        // the offsets cancel in the mean.
                        let a = f as f32 * 2.4;
                        q += Vec3::new(2.5 * a.cos(), 2.5 * a.sin(), 0.8 * (a * 1.7).sin());
                    }
                    (i as u32, q)
                })
                .collect();
            markers.sort_by_key(|(id, _)| *id);
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        (map, frames, truth, grazing)
    }

    /// Second review, finding 3 (medium): an entry judged by the median residual over ALL its
    /// raw observations — including the outliers the refinement already rejected — loses a
    /// sticker that still holds ten clean inliers. On pose-led laser passes the missing sticker
    /// opened ring gaps up to 9 deg / 43 mm wrong. The median must be over the kept inliers.
    #[test]
    fn a_sticker_with_kept_inliers_and_rejected_grazing_sightings_stays() {
        let (mut map, mut frames, truth, grazing) = scene_grazing_outliers(7, 0.05);
        let report = refine_map(&mut map, &mut frames, 2, 50);
        println!("grazing scene: entries -> {}, weak_left_out {}, report {report:?}", map.len(), report.weak_left_out);
        assert!(
            map.markers.iter().any(|m| m.id == grazing),
            "the sticker with ten kept inliers stays in the stored map: {report:?}"
        );
        assert_eq!(report.weak_left_out, 0, "no well-held sticker is left out: {report:?}");
        assert!(worst_distance_error(&map, &truth) < 0.2, "worst distance error {} mm", worst_distance_error(&map, &truth));
    }

    /// Second review, finding 4 (medium) scene: three stickers, each entered three times as the
    /// recorded poses drift (generations A, B, C 5.5 and 11 mm apart along +X), with mixing
    /// frames that see stickers of two generations together (a real capture re-enters stickers
    /// one by one, so the generations stay co-visible). The candidate pairs form chains
    /// (A, B), (B, C). Returns (map, frames, truth).
    fn scene_drifted_chains(seed: u64, noise_mm: f32) -> (MarkerMap, Vec<FrameObservation>, Vec<Vec3>) {
        let truth: Vec<Vec3> = (0..3).map(|i| Vec3::new(40.0 * i as f32, 15.0 * (i % 2) as f32, 8.0 * i as f32)).collect();
        let mut rng = Lcg(seed ^ 0x5eed);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * (2.0 * noise_mm);
        // Ids: generation g of sticker i is 3 * g + i (A = 0..3, B = 3..6, C = 6..9).
        let id = |g: usize, i: usize| (3 * g + i) as u32;
        let gen_pos = |g: usize, i: usize| truth[i] + Vec3::new(5.5 * g as f32, 0.0, 0.0);
        let mut map = MarkerMap::new();
        for g in 0..3usize {
            for i in 0..3usize {
                map.add(gen_pos(g, i) + noise() * 0.5, 6.0);
            }
        }
        // Observation counts per generation (the join keeps the entry with most observations):
        // A 20, B 10, C 25.
        for m in map.markers.iter_mut() {
            m.observations = match m.id / 3 {
                0 => 20,
                1 => 10,
                _ => 25,
            };
        }
        // Frame plan: (drift mm, generation per sticker).
        let plan: Vec<(f32, [usize; 3])> = vec![
            (0.0, [0, 0, 0]),
            (5.5, [1, 0, 0]),
            (5.5, [1, 1, 0]),
            (11.0, [2, 1, 1]),
            (11.0, [2, 2, 1]),
            (11.0, [2, 2, 2]),
        ];
        let mut frames = Vec::new();
        let mut f = 0u64;
        for (drift, gens) in &plan {
            for _ in 0..10u64 {
                let t = f as f32 * 0.05;
                let true_pose = pose(0.002 * t, 0.001 * t, 0.003 * t, Vec3::new(0.3 * t, 0.1 * t, 0.0));
                // The recorded pose carries the drift; the sensor measures the true geometry.
                let recorded = crate::constellation::compose(&Transform::from_rotation_translation(glam::Quat::IDENTITY, Vec3::new(*drift, 0.0, 0.0)), &true_pose);
                let inv = true_pose.inverse();
                let markers = (0..3usize).map(|i| (id(gens[i], i), inv.transform_point3(truth[i]) + noise())).collect();
                frames.push(FrameObservation { frame_index: f, pose: recorded, markers });
                f += 1;
            }
        }
        (map, frames, truth)
    }

    /// Second review, finding 4 (medium): candidate chains (a, b), (b, c) broke the case-2
    /// trial — the second pair's join silently no-opped, its side check compared against the
    /// wrong surviving entry, and the report counted group.len() instead of the joins that
    /// actually happened. Every generation of every sticker must join into one entry, and the
    /// reported join count must equal the entries actually removed.
    #[test]
    fn drifted_chains_join_fully_and_count_the_actual_joins() {
        let (mut map, mut frames, truth) = scene_drifted_chains(11, 0.04);
        let before = map.len();
        let cands = candidates(&map, &frames);
        println!("chain scene: {before} entries, {} candidates, ids {:?}", cands.len(), cands.iter().map(|c| (c.a, c.b)).collect::<Vec<_>>());
        assert!(cands.len() >= 3, "the chain pairs are candidates");
        assert!(
            cands.iter().any(|c| cands.iter().any(|d| d.a == c.b || d.b == c.a)),
            "the candidates form chains (a, b), (b, c): {:?}",
            cands.iter().map(|c| (c.a, c.b)).collect::<Vec<_>>()
        );
        let report = refine_map(&mut map, &mut frames, 2, 50);
        let removed = before - map.len();
        let worst = worst_distance_error(&map, &truth);
        println!("chain scene: entries {before} -> {}, joined {} (removed {removed}), worst {worst:.3} mm, report {report:?}", map.len(), report.joined);
        assert_eq!(map.len(), 3, "one entry per sticker after the chains join: {report:?}");
        assert_eq!(report.joined, removed, "the report counts the joins that actually happened: {report:?}");
        assert_eq!(report.joined, 6, "all six generation joins happened: {report:?}");
        for f in &frames {
            let mut ids: Vec<u32> = f.markers.iter().map(|(id, _)| *id).collect();
            ids.sort_unstable();
            ids.dedup();
            assert_eq!(ids.len(), f.markers.len(), "frame {} names one id twice", f.frame_index);
        }
        assert!(worst < 0.5, "worst distance error {worst:.3} mm");
    }

}
