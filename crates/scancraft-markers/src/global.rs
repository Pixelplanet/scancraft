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
    /// Suspect observations (flagged by the line-piece rules) left out of the refinement
    /// entirely (review 2026-12-22, M3).
    pub suspect_ignored: usize,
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
/// Observations flagged suspect (the line-piece rules distrust them) are removed from the frames
/// first and take no part in positions, counts, pose fits or outlier statistics (review
/// 2026-12-22, M3: back-filled suspect sightings moved and pruned Global Marker entries).
pub fn refine_map(map: &mut MarkerMap, frames: &mut [FrameObservation], min_observations: u32, max_iterations: usize) -> RefineReport {
    let mut suspect_ignored = 0usize;
    for f in frames.iter_mut() {
        let before = f.markers.len();
        f.markers.retain(|(_, _, suspect)| !suspect);
        suspect_ignored += before - f.markers.len();
    }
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
            for ((id, p, _), keep) in f.markers.iter().zip(k) {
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
                for (id, p, _) in &f.markers {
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
                    for ((id, p, _), keep) in f.markers.iter().zip(k.iter_mut()) {
                        *keep = index.get(id).is_some_and(|&i| f.pose.transform_point3(*p).distance(positions[i]) <= limit);
                    }
                }
            }
        }
        // (a) poses.
        for (f, k) in frames.iter_mut().zip(&kept) {
            let (src, tgt): (Vec<Vec3>, Vec<Vec3>) =
                f.markers.iter().zip(k).filter(|(_, keep)| **keep).filter_map(|((id, p, _), _)| index.get(id).map(|&i| (*p, positions[i]))).unzip();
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
            for ((id, p, _), keep) in f.markers.iter().zip(k) {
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
        for ((id, _, _), keep) in f.markers.iter().zip(k) {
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
    RefineReport { rms_before_mm: rms_before, rms_after_mm: residual(&positions, frames, &kept), iterations, pruned: before - map.len(), outliers, suspect_ignored }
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
                .map(|(i, p)| (i as u32, truth.inverse().transform_point3(*p) + noise() * 0.1, false))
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
                    (i as u32, truth.inverse().transform_point3(*p) + noise() * 0.1 + off, false)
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

    /// Review 2026-12-22, M3: suspect observations must not move or prune map entries in the
    /// refinement. A marker with 9 trusted observations on the spot and 30 suspect ones 2 mm off
    /// stays put; the control (the same observations unflagged — the old behaviour) moves it
    /// ~1.5 mm, which shows the test has teeth.
    #[test]
    fn refinement_ignores_suspect_observations() {
        let true_pos = Vec3::new(10.0, 20.0, 30.0);
        let run = |flag_suspect: bool| {
            let mut map = MarkerMap::new();
            let id = map.add(true_pos, 6.0);
            map.markers[0].observations = 39;
            let mut frames = Vec::new();
            for f in 0..39u64 {
                // Frames 0-8: trusted on the spot. Frames 9-38: suspect, 2 mm off.
                let (p, suspect) = if f < 9 { (true_pos, false) } else { (true_pos + Vec3::new(2.0, 0.0, 0.0), flag_suspect) };
                frames.push(FrameObservation { frame_index: f, pose: Transform::default(), markers: vec![(id, p, suspect)] });
            }
            let report = refine_map(&mut map, &mut frames, 2, 50);
            let err = map.markers.iter().find(|m| m.id == id).map(|m| m.pos().distance(true_pos));
            (err, report)
        };
        let (err, report) = run(true);
        assert_eq!(report.suspect_ignored, 30, "the suspect observations are left out: {report:?}");
        assert!(err.is_some_and(|e| e < 0.05), "the marker stays put: {err:?} mm off");
        let (err, _) = run(false);
        assert!(err.is_some_and(|e| e > 1.0), "control: unflagged, the same observations move the marker: {err:?} mm off");
    }
}
