//! Global Marker workflow (Revo's "Global Markers": scan the marker frame first, then the object
//! against it).
//!
//! Phase 1: track with a growing map and `record_observations: true`
//! ([`GlobalMarkerSession::phase1`]), then [`refine_map`] adjusts all marker positions and frame
//! poses jointly (least squares over every observation) and the map is saved as JSON.
//! Phase 2: load the map and track against it unchanged ([`GlobalMarkerSession::phase2`]).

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
}

/// Candidate pairs for [`join_doubles`]: at most this far apart, mm. The tracker enters a new
/// marker only beyond `merge_mm` (5 mm) from an old one, so a real double can stand 5-12 mm from
/// its first entry before refining; real neighbours 8 mm apart must stay two, so distance alone
/// cannot decide - the trial refinement in [`join_doubles`] does.
pub const JOIN_CANDIDATE_MM: f32 = 12.0;
/// The diameters of two entries of the same sticker agree within this factor.
pub const JOIN_DIAMETER_RATIO: f32 = 1.5;
/// At most this many trial refinements in one [`join_doubles`] call.
pub const JOIN_MAX_TRIALS: usize = 20;
/// A trial join is accepted when the refined RMS of the observations that see either entry stays
/// under this many times the RMS of the plain refinement over the same observations (the noise
/// level), and under [`JOIN_ABS_MAX_MM`] mm absolutely. Measured on synthetic maps (unit test
/// `join_trial_rms_separates_doubles_from_neighbours`): true doubles joined at 0.05 / 0.15 mm
/// observation noise refine to 0.05-0.2 mm, real neighbours 8 / 10 / 12 mm apart tied to common
/// markers jump to 0.7-4 mm, so the factor 3 with the 0.6 mm absolute cap separates them; when a
/// trial cannot be told either way it is refused (two entries kept).
pub const JOIN_RMS_FACTOR: f32 = 3.0;
/// Absolute cap of the accepted trial RMS, mm (above any plausible measurement noise).
pub const JOIN_ABS_MAX_MM: f32 = 0.6;

/// Which observations a trial refinement runs on: the frames that see one of the two entries,
/// plus the frames that see a marker near either entry (within [`JOIN_NEIGHBOUR_MM`]), which tie
/// the pair to the rest of the map - without them a wrong join of two real neighbours would look
/// as good as a right one, because nothing contradicts it.
const JOIN_NEIGHBOUR_MM: f32 = 30.0;
/// At least this many map entries in a trial subset (the nearest to the pair), so the pair stays
/// tied to common markers even in a sparse map.
const JOIN_MIN_CONTEXT: usize = 6;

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
/// apart, so a **trial** decides:
///
/// 1. the map is refined once without joining (the recorded poses of a drifted capture are off,
///    and a trial on them cannot tell a double from two neighbours);
/// 2. candidates are pairs up to [`JOIN_CANDIDATE_MM`] apart, diameters within
///    [`JOIN_DIAMETER_RATIO`], never seen together in one frame (also not through a group already
///    joined), nearest first, at most [`JOIN_MAX_TRIALS`] trials;
/// 3. for each candidate a copy with the pair joined (observations re-pointed, one observation
///    per sticker and frame) is refined over the frames that see either entry or a marker near
///    them; the join is accepted when that RMS stays at the noise level ( [`JOIN_RMS_FACTOR`] x
///    the baseline RMS over the same observations, and under [`JOIN_ABS_MAX_MM`] mm): real
///    neighbours tied to common markers make the RMS jump, a drifted double does not. When it
///    cannot be told, two entries are kept.
///
/// Accepted joins are applied to the real map and frames (the kept entry of a group is the one
/// with the most observations, then the lowest id; every member points at it), and the caller
/// refines the joined map once more. Returns the number of joins. `frames` are the recorded
/// observations (they may name markers the map no longer holds; those are ignored).
pub fn join_doubles(map: &mut MarkerMap, frames: &mut [FrameObservation], min_observations: u32) -> (usize, Option<RefineReport>) {
    if candidates(map, frames).is_empty() {
        return (0, None);
    }
    // 1. Refine once without joining: the recorded frame poses of a drifted capture are off, and
    // a trial on them cannot tell a double from two neighbours (both look wrong). The once-refined
    // map and poses are the state the trials run on; accepted joins are applied to it, and the
    // caller's final refinement starts from it.
    let base_report = refine_core(map, frames, min_observations, 50);
    log::debug!("marker map join: baseline refine rms {:.3} -> {:.3} mm", base_report.rms_before_mm, base_report.rms_after_mm);
    // Candidates again on the refined map (pruning may have removed entries, positions moved).
    let candidates = candidates(map, frames);
    // 2./3. Trials, nearest first; accepted joins accumulate in `map`/`frames`.
    let mut joined = 0usize;
    let mut trials = 0usize;
    let n_cands = candidates.len();
    for cand in candidates {
        if trials >= JOIN_MAX_TRIALS {
            log::info!("marker map: join trials bounded at {JOIN_MAX_TRIALS}, {} candidates left", n_cands - trials);
            break;
        }
        // The pair may have been joined already through an earlier accepted candidate (an
        // accepted join removes an entry; the ids are looked up fresh every round — review
        // map-code-2: list positions went stale and panicked with two or more doubles).
        let (ia, ib) = (cand.a, cand.b);
        if map.get(ia).is_none() || map.get(ib).is_none() {
            continue;
        }
        // Never seen together, re-checked against the frames as they are now: an earlier
        // accepted join re-pointed observations, so a pair that looked disjoint before can now
        // share a frame (review map-code-2: re-check after each accepted join).
        if seen_together(frames, ia, ib) {
            continue;
        }
        trials += 1;
        let (sub_map, sub_frames) = trial_subset(map, frames, ia, ib);
        if sub_map.len() < 4 || sub_frames.is_empty() {
            continue;
        }
        // Baseline RMS over exactly these observations (the once-refined state).
        let mut bm = sub_map.clone();
        let mut bf = sub_frames.clone();
        let base = refine_core(&mut bm, &mut bf, min_observations, 50);
        // The trial: the same subset with the pair joined.
        let mut tm = sub_map.clone();
        let mut tf = sub_frames.clone();
        if join_pair(&mut tm, &mut tf, ia, ib) == 0 {
            continue;
        }
        let trial = refine_core(&mut tm, &mut tf, min_observations, 50);
        // Accepted when the joined refinement stays at the noise level: its RMS within
        // JOIN_RMS_FACTOR of the baseline and under JOIN_ABS_MAX_MM, and it leaves out no more
        // observations than the baseline (a wrong join must throw observations out as outliers to
        // look good). Real neighbours tied to common markers make the RMS jump; a drifted double
        // does not. When it cannot be told, two entries are kept.
        let limit = (JOIN_RMS_FACTOR * base.rms_after_mm).min(JOIN_ABS_MAX_MM).max(0.05);
        let acceptable = trial.rms_after_mm <= limit && trial.outliers <= base.outliers;
        log::debug!(
            "marker map join trial: entries {ia}/{ib} {:.1} mm apart, rms {:.3} -> {:.3} mm (limit {limit:.3}), outliers {} -> {}",
            cand.d, base.rms_after_mm, trial.rms_after_mm, base.outliers, trial.outliers
        );
        if acceptable {
            // Accepted: apply the same join to the real map and frames.
            join_pair(map, frames, ia, ib);
            joined += 1;
        }
    }
    (joined, Some(base_report))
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

/// The subset a trial refines on: a copy of the map (same ids) restricted to the entries near
/// `a` or `b` (within [`JOIN_NEIGHBOUR_MM`], at least [`JOIN_MIN_CONTEXT`] entries so the pair
/// stays tied to the rest of the map), and the frames that see any of them, with the observations
/// restricted to the subset. Without the common markers a wrong join of two real neighbours would
/// look as good as a right one, because nothing contradicts it.
fn trial_subset(map: &MarkerMap, frames: &[FrameObservation], a: u32, b: u32) -> (MarkerMap, Vec<FrameObservation>) {
    let (pa, pb) = match (map.get(a), map.get(b)) {
        (Some(ma), Some(mb)) => (ma.pos(), mb.pos()),
        _ => return (MarkerMap::new(), Vec::new()),
    };
    let dist = |p: Vec3| p.distance(pa).min(p.distance(pb));
    let mut idx: Vec<usize> = (0..map.markers.len()).filter(|&i| dist(map.markers[i].pos()) <= JOIN_NEIGHBOUR_MM).collect();
    if idx.len() < JOIN_MIN_CONTEXT {
        let mut rest: Vec<usize> = (0..map.markers.len()).filter(|i| !idx.contains(i)).collect();
        rest.sort_by(|&x, &y| dist(map.markers[x].pos()).total_cmp(&dist(map.markers[y].pos())));
        idx.extend(rest.into_iter().take(JOIN_MIN_CONTEXT - idx.len()));
    }
    idx.sort_unstable();
    let mut sub = MarkerMap::new();
    sub.version = map.version;
    for &i in &idx {
        sub.markers.push(map.markers[i].clone());
    }
    sub.continue_ids();
    let ids: std::collections::HashSet<u32> = sub.markers.iter().map(|m| m.id).collect();
    let mut sub_frames: Vec<FrameObservation> = Vec::new();
    for f in frames {
        let markers: Vec<(u32, Vec3)> = f.markers.iter().filter(|(id, _)| ids.contains(id)).copied().collect();
        if markers.is_empty() {
            continue;
        }
        sub_frames.push(FrameObservation { frame_index: f.frame_index, pose: f.pose, markers });
    }
    (sub, sub_frames)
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
        if round > 0 {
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
    RefineReport { rms_before_mm: rms_before, rms_after_mm: residual(&positions, frames, &kept), iterations, pruned: before - map.len(), outliers, joined, weak_left_out: 0 }
}

/// [`refine_core`] with the double join before it: entries that a trial refinement shows to be
/// the same sticker twice ([`join_doubles`]) are joined first, so the refinement sees one marker
/// per sticker and spreads the drift over the whole map, then the joined map is refined.
pub fn refine_map(map: &mut MarkerMap, frames: &mut [FrameObservation], min_observations: u32, max_iterations: usize) -> RefineReport {
    let (joined, base) = join_doubles(map, frames, min_observations);
    let mut report = refine_core(map, frames, min_observations, max_iterations);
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
    }
    // The weak-entry safety net reports in its own field, not in `pruned` (review map-code-6/
    // map-code-9: doubtful() keeps the meaning it was measured with).
    report.weak_left_out = prune_weak_entries(map, frames);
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
/// hidden sticker) do not count. Returns the number of entries removed (reported in
/// [`RefineReport::weak_left_out`]).
fn prune_weak_entries(map: &mut MarkerMap, frames: &[FrameObservation]) -> usize {
    if map.markers.is_empty() {
        return 0;
    }
    // Residual of every observation against the refined map (frame poses and positions are
    // final; the re-anchor moved both, so residuals are unchanged by it).
    let mut all: Vec<f32> = Vec::new();
    let mut per_entry: std::collections::HashMap<u32, Vec<f32>> = std::collections::HashMap::new();
    for f in frames {
        for (id, p) in &f.markers {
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

    #[test]
    fn join_trial_rms_separates_doubles_from_neighbours() {
        // The measurement the acceptance limit is chosen from: RMS before and after a trial join,
        // for true doubles and for real neighbours 8 / 10 / 12 mm apart, never seen together,
        // with common markers, at 0.05 and 0.15 mm observation noise.
        for &noise in &[0.05f32, 0.15] {
            for &d in &[3.0f32, 6.0, 10.0] {
                let (map, frames, _, double_id) = scene_with_double(11, 10, 20, noise, d);
                let cands = candidates(&map, &frames);
                assert!(!cands.is_empty(), "no candidate for a double {d} mm apart");
                let c = cands[0];
                let (ia, ib) = (c.a, c.b);
                let (sub_map, sub_frames) = trial_subset(&map, &frames, ia, ib);
                let mut bm = sub_map.clone();
                let mut bf = sub_frames.clone();
                let before = refine_core(&mut bm, &mut bf, 2, 50);
                let mut tm = sub_map.clone();
                let mut tf = sub_frames.clone();
                assert_eq!(join_pair(&mut tm, &mut tf, ia, ib), 1);
                let after = refine_core(&mut tm, &mut tf, 2, 50);
                println!(
                    "double {d} mm (ids {ia}/{ib}, double id {double_id}), noise {noise}: rms {:.3} -> {:.3} mm, outliers {} -> {}",
                    before.rms_after_mm, after.rms_after_mm, before.outliers, after.outliers
                );
                assert!(
                    after.rms_after_mm <= JOIN_ABS_MAX_MM.max(JOIN_RMS_FACTOR * before.rms_after_mm) && after.outliers <= before.outliers,
                    "double {d} mm noise {noise} must be joinable: {before:?} -> {after:?}"
                );
            }
            for &gap in &[8.0f32, 10.0, 12.0] {
                let (map, frames, _) = scene_with_neighbours(12, 10, 20, noise, gap, false);
                let cands = candidates(&map, &frames);
                assert!(!cands.is_empty(), "no candidate for neighbours {gap} mm apart");
                let c = cands[0];
                let (ia, ib) = (c.a, c.b);
                let (sub_map, sub_frames) = trial_subset(&map, &frames, ia, ib);
                let mut bm = sub_map.clone();
                let mut bf = sub_frames.clone();
                let before = refine_core(&mut bm, &mut bf, 2, 50);
                let mut tm = sub_map.clone();
                let mut tf = sub_frames.clone();
                assert_eq!(join_pair(&mut tm, &mut tf, ia, ib), 1);
                let after = refine_core(&mut tm, &mut tf, 2, 50);
                println!(
                    "neighbours {gap} mm (ids {ia}/{ib}), noise {noise}: rms {:.3} -> {:.3} mm, outliers {} -> {}",
                    before.rms_after_mm, after.rms_after_mm, before.outliers, after.outliers
                );
                let limit = (JOIN_RMS_FACTOR * before.rms_after_mm).min(JOIN_ABS_MAX_MM).max(0.05);
                assert!(
                    after.rms_after_mm > limit || after.outliers > before.outliers,
                    "neighbours {gap} mm noise {noise} must NOT be joinable: {before:?} -> {after:?}"
                );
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
        let removed = prune_weak_entries(&mut map, &frames);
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
        let removed2 = prune_weak_entries(&mut map2, &frames2);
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
        let removed = prune_weak_entries(&mut map, &frames);
        assert_eq!(removed, 0, "the pruning is skipped: it would leave 1 entry (< MIN_MAP_MARKERS)");
        assert_eq!(map.len(), 5, "all 5 entries stay");
    }

}
