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
    pub rms_before_mm: f32,
    /// The same over the observations kept (outliers left out), mm.
    pub rms_after_mm: f32,
    pub iterations: usize,
    /// Markers removed: seen fewer than `min_observations` times, before or after the outliers
    /// were left out.
    pub pruned: usize,
    /// Observations left out as outliers (a sticker partly hidden or seen at a grazing angle
    /// measures its centre millimetres off).
    pub outliers: usize,
    /// Pairs of map entries joined as the same sticker before refining ([`join_doubles`]).
    pub joined: usize,
}

/// Two map entries are the same sticker when they are this close, mm. Real neighbours down to
/// 8 mm apart must stay two, so the limit stays well under that; a drifted double is a few mm
/// apart (the 2026-12-09 report §4.3 saw 3.7 mm).
pub const JOIN_MAX_MM: f32 = 6.0;
/// The diameters of two entries of the same sticker agree within this factor.
pub const JOIN_DIAMETER_RATIO: f32 = 1.5;

/// Finds map entries that are the same sticker seen twice and joins them, before [`refine_map`].
///
/// A capture that moves fast drifts: a sticker already in the growing map is entered again a few
/// millimetres away under a new id (the 2026-12-09 report §4.3: two ids 3.7 mm apart), and the
/// refinement cannot join two ids or close the loop. Two entries are joined when
///
/// - they are at most [`JOIN_MAX_MM`] apart (real neighbours stay two down to 8 mm),
/// - their mean diameters agree within [`JOIN_DIAMETER_RATIO`], and
/// - they were **never seen together in one frame**: two entries observed in the same frame are
///   two real stickers, however close (a frame sees each sticker once).
///
/// The observations of the joined-away entry are re-pointed at the kept entry, so the refinement
/// spreads the drift over the whole map instead of leaving it in one entry. Returns the number of
/// joins. `frames` are the recorded observations (they may name markers the map no longer holds;
/// those are ignored).
pub fn join_doubles(map: &mut MarkerMap, frames: &mut [FrameObservation]) -> usize {
    // (a, b) seen together in one frame: never the same sticker.
    let mut together: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
    for f in frames.iter() {
        for i in 0..f.markers.len() {
            for j in i + 1..f.markers.len() {
                let (a, b) = (f.markers[i].0, f.markers[j].0);
                together.insert((a.min(b), a.max(b)));
            }
        }
    }
    // Candidate pairs, nearest first, so a chain of near entries joins into one entry.
    let mut candidates: Vec<(f32, usize, usize)> = Vec::new();
    for a in 0..map.markers.len() {
        for b in a + 1..map.markers.len() {
            let (ma, mb) = (&map.markers[a], &map.markers[b]);
            let d = ma.pos().distance(mb.pos());
            if d > JOIN_MAX_MM {
                continue;
            }
            let (da, db) = (ma.diameter_mm.max(1e-3), mb.diameter_mm.max(1e-3));
            let ratio = (da / db).max(db / da);
            if ratio > JOIN_DIAMETER_RATIO {
                continue;
            }
            let (ia, ib) = (ma.id.min(mb.id), ma.id.max(mb.id));
            if together.contains(&(ia, ib)) {
                continue;
            }
            candidates.push((d, a, b));
        }
    }
    candidates.sort_by(|x, y| x.0.total_cmp(&y.0));
    // Union-find over the map indices; a pair is joined only when neither side was seen together
    // with the other side's whole group (two real stickers never merge through a chain).
    let mut parent: Vec<usize> = (0..map.markers.len()).collect();
    let find = |parent: &mut Vec<usize>, mut x: usize| {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    };
    let mut joined = 0usize;
    for &(_, a, b) in &candidates {
        let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
        if ra == rb {
            continue;
        }
        let (ga, gb): (Vec<usize>, Vec<usize>) = (
            (0..map.markers.len()).filter(|&i| find(&mut parent, i) == ra).collect(),
            (0..map.markers.len()).filter(|&i| find(&mut parent, i) == rb).collect(),
        );
        let conflict = ga.iter().any(|&i| {
            gb.iter().any(|&j| {
                let (x, y) = (map.markers[i].id.min(map.markers[j].id), map.markers[i].id.max(map.markers[j].id));
                together.contains(&(x, y))
            })
        });
        if conflict {
            continue;
        }
        parent[rb] = ra;
        joined += 1;
    }
    if joined == 0 {
        return 0;
    }
    // The kept entry of each group: the one with the most observations (the earliest sightings
    // made it), then the lowest id.
    let mut keep: Vec<Option<usize>> = vec![None; map.markers.len()];
    for i in 0..map.markers.len() {
        let r = find(&mut parent, i);
        keep[i] = Some(match keep[r] {
            None => i,
            Some(k) => {
                let (a, b) = (&map.markers[k], &map.markers[i]);
                if (b.observations, std::cmp::Reverse(b.id)) > (a.observations, std::cmp::Reverse(a.id)) { i } else { k }
            }
        });
        // Propagate to the root so every member sees the group's kept entry.
        if keep[r].is_none() {
            keep[r] = keep[i];
        }
    }
    for i in 0..map.markers.len() {
        let r = find(&mut parent, i);
        keep[i] = keep[r];
    }
    // Re-point the observations of every joined-away entry at its group's kept entry.
    let mut remap: HashMap<u32, u32> = HashMap::new();
    for i in 0..map.markers.len() {
        if let Some(k) = keep[i] {
            if k != i {
                remap.insert(map.markers[i].id, map.markers[k].id);
            }
        }
    }
    for f in frames.iter_mut() {
        for (id, _) in f.markers.iter_mut() {
            if let Some(&to) = remap.get(id) {
                *id = to;
            }
        }
        // One entry per sticker per frame: duplicates of the kept id collapse into one
        // observation (their mean), so no frame counts one sticker twice.
        let mut seen: HashMap<u32, usize> = HashMap::new();
        let mut merged: Vec<(u32, Vec3)> = Vec::with_capacity(f.markers.len());
        for (id, p) in f.markers.drain(..) {
            match seen.get(&id) {
                Some(&k) => {
                    merged[k].1 = (merged[k].1 + p) * 0.5;
                }
                None => {
                    seen.insert(id, merged.len());
                    merged.push((id, p));
                }
            }
        }
        f.markers = merged;
    }
    // Fold the joined-away entries into the kept one (observation-weighted mean position and
    // diameter, summed observations) and drop them.
    let mut drop: Vec<bool> = vec![false; map.markers.len()];
    for i in 0..map.markers.len() {
        let Some(k) = keep[i] else { continue };
        if k == i {
            continue;
        }
        drop[i] = true;
        let (n_k, n_i) = (map.markers[k].observations.max(1), map.markers[i].observations.max(1));
        let total = (n_k + n_i) as f32;
        let pos = (map.markers[k].pos() * n_k as f32 + map.markers[i].pos() * n_i as f32) / total;
        let dia = (map.markers[k].diameter_mm * n_k as f32 + map.markers[i].diameter_mm * n_i as f32) / total;
        map.markers[k].position = pos.to_array();
        map.markers[k].diameter_mm = dia;
        map.markers[k].observations = n_k + n_i;
    }
    let mut i = 0;
    map.markers.retain(|_| {
        let d = drop[i];
        i += 1;
        !d
    });
    joined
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
pub fn refine_map(map: &mut MarkerMap, frames: &mut [FrameObservation], min_observations: u32, max_iterations: usize) -> RefineReport {
    // Same sticker entered twice while the growing map drifted: join the entries first, so the
    // refinement sees one marker per sticker and spreads the drift over the whole map.
    let joined = join_doubles(map, frames);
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
    RefineReport { rms_before_mm: rms_before, rms_after_mm: residual(&positions, frames, &kept), iterations, pruned: before - map.len(), outliers, joined }
}

/// Convenience wrapper for the two phases.
pub struct GlobalMarkerSession;

impl GlobalMarkerSession {
    /// Phase 1 tracker: growing map, observations recorded for refinement.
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

    /// A map with one sticker entered twice (a drifted capture), its observations over frames.
    /// Returns the map, the frames and the index of the true sticker each entry belongs to.
    fn doubled_map() -> (MarkerMap, Vec<FrameObservation>, Vec<usize>) {
        let truth = constellation(11, 10);
        let mut map = MarkerMap::new();
        let mut owner = Vec::new();
        let mut rng = Lcg(21);
        let mut noise = || Vec3::new(rng.next_f32() - 0.5, rng.next_f32() - 0.5, rng.next_f32() - 0.5) * 0.1;
        // Every sticker once, the first one twice 3 mm apart (the drifted second entry).
        for (i, p) in truth.iter().enumerate() {
            map.add(*p + noise(), 6.0);
            owner.push(i);
        }
        map.add(truth[0] + Vec3::new(3.0, 0.0, 0.0) + noise(), 6.2);
        owner.push(0);
        for m in map.markers.iter_mut() {
            m.observations = 4;
        }
        // 20 frames; the double is seen only in the second half (the drift appeared late), the
        // original only in the first half: never together in one frame.
        let mut frames = Vec::new();
        for f in 0..20u64 {
            let t = f as f32 * 0.05;
            let tf = pose(0.02 * t, 0.01 * t, 0.03 * t, Vec3::new(t, 0.5 * t, 0.0));
            let inv = tf.inverse();
            let mut markers = Vec::new();
            for (i, p) in truth.iter().enumerate() {
                if i == 0 {
                    // The original entry early, the double late.
                    let id = if f < 10 { 0 } else { 10 };
                    markers.push((id, inv.transform_point3(*p) + noise()));
                    continue;
                }
                if (i as u64 + f) % 4 == 0 {
                    continue; // not every sticker in every frame
                }
                markers.push((i as u32, inv.transform_point3(*p) + noise()));
            }
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        (map, frames, owner)
    }

    #[test]
    fn join_doubles_merges_a_sticker_entered_twice() {
        let (mut map, mut frames, owner) = doubled_map();
        assert_eq!(map.len(), 11);
        let joined = join_doubles(&mut map, &mut frames);
        assert_eq!(joined, 1, "one pair joined");
        assert_eq!(map.len(), 10, "one entry per sticker");
        // Every remaining entry is near its own true sticker.
        let truth = constellation(11, 10);
        for (m, &o) in map.markers.iter().zip(&owner) {
            if m.id == 10 {
                continue; // joined away
            }
            assert!(m.pos().distance(truth[o]) < 1.0, "entry {} off {}", m.id, m.pos().distance(truth[o]));
        }
        // No frame names the joined-away id any more, and none names one id twice.
        for f in &frames {
            assert!(f.markers.iter().all(|(id, _)| *id != 10), "frame {} still names the double", f.frame_index);
            let mut ids: Vec<u32> = f.markers.iter().map(|(id, _)| *id).collect();
            ids.sort_unstable();
            ids.dedup();
            assert_eq!(ids.len(), f.markers.len(), "frame {} names one id twice", f.frame_index);
        }
        // The refinement over the joined observations lands on the true stickers.
        let report = refine_map(&mut map, &mut frames, 2, 50);
        assert_eq!(report.joined, 0, "nothing left to join");
        assert!(report.rms_after_mm < 0.2, "{report:?}");
        for (m, &o) in map.markers.iter().zip(&owner) {
            if m.id == 10 {
                continue;
            }
            assert!(m.pos().distance(truth[o]) < 0.5, "entry {} off {} after refine", m.id, m.pos().distance(truth[o]));
        }
    }

    #[test]
    fn join_doubles_keeps_real_neighbours_seen_together() {
        // Two real stickers 8 mm apart, seen together in every frame: never joined, however
        // close they are.
        let truth = constellation(12, 8);
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p, 6.0);
        }
        let close = truth[0] + Vec3::new(8.0, 0.0, 0.0);
        map.add(close, 6.0);
        for m in map.markers.iter_mut() {
            m.observations = 5;
        }
        let mut frames = Vec::new();
        for f in 0..10u64 {
            let tf = pose(0.0, 0.0, 0.01 * f as f32, Vec3::new(f as f32, 0.0, 0.0));
            let inv = tf.inverse();
            let markers = truth
                .iter()
                .chain(std::iter::once(&close))
                .enumerate()
                .map(|(i, p)| (i as u32, inv.transform_point3(*p)))
                .collect();
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        let joined = join_doubles(&mut map, &mut frames);
        assert_eq!(joined, 0, "real neighbours seen together are never joined");
        assert_eq!(map.len(), 9);
    }

    #[test]
    fn join_doubles_keeps_neighbours_never_seen_together_at_8_mm() {
        // Two real stickers 8 mm apart that no frame sees together (each at the edge of the
        // view in turn): the distance alone must not join them (limit is 6 mm).
        let truth = constellation(13, 8);
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p, 6.0);
        }
        let close = truth[0] + Vec3::new(8.0, 0.0, 0.0);
        map.add(close, 6.0);
        for m in map.markers.iter_mut() {
            m.observations = 5;
        }
        let mut frames = Vec::new();
        for f in 0..10u64 {
            let tf = pose(0.0, 0.0, 0.01 * f as f32, Vec3::new(f as f32, 0.0, 0.0));
            let inv = tf.inverse();
            // Even frames see sticker 0, odd frames the neighbour 8 mm away, never both.
            let markers: Vec<(u32, Vec3)> = truth
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != 0)
                .map(|(i, p)| (i as u32, inv.transform_point3(*p)))
                .chain(std::iter::once(if f % 2 == 0 {
                    (0, inv.transform_point3(truth[0]))
                } else {
                    (8, inv.transform_point3(close))
                }))
                .collect();
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        let joined = join_doubles(&mut map, &mut frames);
        assert_eq!(joined, 0, "8 mm apart stays two entries");
        assert_eq!(map.len(), 9);
    }

    #[test]
    fn join_doubles_refuses_different_diameters() {
        // Same place, never seen together, but clearly different stickers (a big one and a
        // small one): the diameter check keeps them apart.
        let truth = constellation(14, 8);
        let mut map = MarkerMap::new();
        for p in &truth {
            map.add(*p, 6.0);
        }
        map.add(truth[0] + Vec3::new(2.0, 0.0, 0.0), 12.0);
        for m in map.markers.iter_mut() {
            m.observations = 5;
        }
        let mut frames = Vec::new();
        for f in 0..10u64 {
            let tf = pose(0.0, 0.0, 0.01 * f as f32, Vec3::new(f as f32, 0.0, 0.0));
            let inv = tf.inverse();
            let markers: Vec<(u32, Vec3)> = truth
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != 0)
                .map(|(i, p)| (i as u32, inv.transform_point3(*p)))
                .chain(std::iter::once(if f % 2 == 0 {
                    (0, inv.transform_point3(truth[0]))
                } else {
                    (8, inv.transform_point3(truth[0] + Vec3::new(2.0, 0.0, 0.0)))
                }))
                .collect();
            frames.push(FrameObservation { frame_index: f, pose: tf, markers });
        }
        let joined = join_doubles(&mut map, &mut frames);
        assert_eq!(joined, 0, "different diameters are not the same sticker");
        assert_eq!(map.len(), 9);
    }

    #[test]
    fn refinement_spreads_a_joined_drift_over_the_map() {
        // The loop closes: a map whose entries drifted round a circle (each a little off, the
        // last one a double of the first) refines to the true stickers after the join, where
        // without it the double stays a separate wrong entry.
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
        // Entries drifted by up to 2 mm round the circle; sticker 0 entered twice, 3 mm apart.
        for (i, p) in truth.iter().enumerate() {
            let drift = Vec3::new((i as f32 * 0.15).sin(), (i as f32 * 0.15).cos(), 0.0) * 2.0;
            map.add(*p + drift + noise() * 0.1, 6.0);
        }
        map.add(truth[0] + Vec3::new(3.0, 1.0, 0.0), 6.0);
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
                    let id = if f < 12 { 0 } else { n as u32 };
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
        let report = refine_map(&mut map, &mut frames, 2, 50);
        assert_eq!(report.joined, 1, "{report:?}");
        assert_eq!(map.len(), n, "one entry per sticker");
        assert!(report.rms_after_mm < 0.15, "{report:?}");
        // Every entry on its true sticker: the drift is spread, not left in one entry.
        let mut worst: f32 = 0.0;
        for (m, p) in map.markers.iter().zip(&truth) {
            worst = worst.max(m.pos().distance(*p));
        }
        assert!(worst < 0.5, "worst entry error {worst} mm after the join and refine");
    }
} 
