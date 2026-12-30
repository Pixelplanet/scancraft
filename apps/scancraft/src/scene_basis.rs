//! Which depth the tracker registers while the live AI mask is on: the whole scene, or the object
//! only (`live_ai::SceneChoice`).
//!
//! * **Scanner moves** (a handheld scan of a static scene): the whole depth image is registered.
//!   The desk and the wall pin the pose down as well as the object, so a small or rotationally
//!   symmetric object (a can, a block) does not make the pose drift, and only the object is fused.
//! * **Object moves** (an object on a turntable or turned by hand in front of a static
//!   background): the depth cut to the object is registered. Registering the whole image would
//!   lock onto the static background and the object's views would pile up unaligned.
//!
//! The automatic setting decides by comparing how the object and the whole frame move between two
//! frames a few frames apart: both are registered against the older frame (point-to-plane ICP, no
//! model), and the object's points are then checked under the whole frame's motion. A scanner
//! moving in a static scene moves everything alike, so the whole frame's motion explains the
//! object as well as its own does. An object moving in front of a static background does not:
//! the whole frame stays (nearly) where it was, and the object's points do not fit that.

use glam::Vec3;
use scancraft_core::{BackProjection, DepthMap, EdgeFilter, Transform};
use scancraft_io::live_mask::TrackBasis;
use scancraft_slam::point_to_plane::{align, PlaneTarget};
use scancraft_slam::VoxelMap;

/// Frames between the reference and the frame compared with it.
pub const COMPARE_EVERY_FRAMES: u32 = 5;
/// The fewest object points (after thinning) that say anything about its motion.
const MIN_OBJECT_POINTS: usize = 300;
/// Thinning of the points the motions are estimated from, mm.
const VOXEL_MM: f32 = 3.0;
/// At most this many points of a frame go into the registrations (stride beyond that).
const MAX_SOURCE: usize = 4000;
const MAX_TARGET: usize = 12000;
/// Correspondence distance at which a point "fits", mm.
const FIT_GATE_MM: f32 = 2.5;
/// Motion (at the object's centroid) below which a frame pair says nothing, mm.
const MIN_MOTION_MM: f32 = 1.5;
/// Evidence for the object moving that switches from the scene to the object, and the other way.
const SWITCH_TO_OBJECT: i32 = 2;
const SWITCH_TO_SCENE: i32 = -3;
const GATES_MM: [f32; 4] = [30.0, 15.0, 6.0, 3.0];
/// Gauss-Newton steps per gate.
const ITERATIONS: usize = 10;

/// What one comparison of two frames found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Evidence {
    /// Motion of the whole frame at the object's centroid, mm.
    pub scene_motion_mm: f32,
    /// Motion of the object alone at its centroid, mm.
    pub object_motion_mm: f32,
    /// Fraction of the object's points that fit the older frame's object under the object's own motion.
    pub fit_own: f32,
    /// The same under the whole frame's motion.
    pub fit_scene: f32,
    pub vote: Vote,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Vote {
    /// The object moves differently from the frame.
    ObjectMoves,
    /// The frame moves and takes the object along.
    SceneMoves,
    /// Nothing moved, or the object's motion could not be measured.
    None,
}

type Oriented = Vec<(Vec3, Vec3)>;

struct Snapshot {
    scene: PlaneTarget,
    object: PlaneTarget,
}

/// Decides, frame by frame, what the tracker registers (see the module notes).
pub struct SceneDetector {
    basis: TrackBasis,
    score: i32,
    reference: Option<Snapshot>,
    /// The frame index of the reference.
    reference_frame: u64,
    /// Comparisons made, and the (reference frame, frame) of the last one.
    compared: u32,
    last_compare: Option<(u64, u64)>,
    /// No sampling before this frame index (a frame with too little to compare is not retried at
    /// once: every retry builds two whole point clouds).
    retry_from: u64,
    min_mm: f32,
    max_mm: f32,
    /// Frames whose depth was sampled (tests count these instead of timing `observe`).
    #[cfg(test)]
    sampled: u32,
}

impl SceneDetector {
    /// Starts on `start`: the scan settings say whether the object moves (a turntable mode).
    pub fn new(start: TrackBasis, min_mm: f32, max_mm: f32) -> Self {
        Self {
            basis: start,
            score: 0,
            reference: None,
            reference_frame: 0,
            retry_from: 0,
            compared: 0,
            last_compare: None,
            min_mm,
            max_mm,
            #[cfg(test)]
            sampled: 0,
        }
    }

    pub fn basis(&self) -> TrackBasis {
        self.basis
    }

    /// Starts from `basis` (the one in force while a fixed choice was made): no evidence is kept
    /// for or against it.
    pub fn adopt(&mut self, basis: TrackBasis) {
        if self.basis != basis {
            self.basis = basis;
            self.score = 0;
        }
    }

    /// How many comparisons were made.
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn comparisons(&self) -> u32 {
        self.compared
    }

    /// Drops the reference: the frames since are not the ones before it (no mask, a frame without
    /// a result, or nobody asking for the answer).
    pub fn forget(&mut self) {
        self.reference = None;
    }

    /// Takes one frame: its device index, its whole depth image and the same cut to the object
    /// (`None` while there is no mask). Returns the basis for the following frames.
    ///
    /// Frames are compared when their indices are [`COMPARE_EVERY_FRAMES`] apart. Frames taken
    /// out in between (held, track-only, skipped as newer) do not count as observed ones: a
    /// reference older than twice that is replaced, not compared against, because the motion
    /// between two far-apart frames says little about who moved.
    pub fn observe(&mut self, frame_index: u64, scene: &DepthMap, object: Option<&DepthMap>) -> TrackBasis {
        let Some(object) = object else {
            // No mask: the reference is no longer the frame before.
            self.reference = None;
            return self.basis;
        };
        let mut stale = false;
        if self.reference.is_some() {
            if frame_index < self.reference_frame {
                // A new stream.
                stale = true;
            } else {
                let gap = frame_index - self.reference_frame;
                // Between two comparisons nothing is sampled: building the points, normals and
                // voxel maps of two whole depth images is the expensive part and only the
                // reference and the compared frame use it.
                if gap < COMPARE_EVERY_FRAMES as u64 {
                    return self.basis;
                }
                stale = gap > 2 * COMPARE_EVERY_FRAMES as u64;
            }
        }
        if frame_index < self.retry_from && self.reference.is_none() {
            return self.basis;
        }
        #[cfg(test)]
        {
            self.sampled += 1;
        }
        let (scene_pts, object_pts) = (self.sample(scene), self.sample(object));
        if object_pts.len() < MIN_OBJECT_POINTS || scene_pts.len() < MIN_OBJECT_POINTS {
            self.reference = None;
            self.retry_from = frame_index + COMPARE_EVERY_FRAMES as u64;
            return self.basis;
        }
        let snapshot = |scene_pts: &Oriented, object_pts: &Oriented| Snapshot { scene: target(scene_pts, MAX_TARGET), object: target(object_pts, MAX_TARGET) };
        let reference = match self.reference.as_ref() {
            Some(r) if !stale => r,
            _ => {
                self.reference = Some(snapshot(&scene_pts, &object_pts));
                self.reference_frame = frame_index;
                return self.basis;
            }
        };
        let evidence = compare(reference, &scene_pts, &object_pts);
        self.compared += 1;
        self.last_compare = Some((self.reference_frame, frame_index));
        self.reference = Some(snapshot(&scene_pts, &object_pts));
        self.reference_frame = frame_index;
        log::debug!("scene detector: {evidence:?} score {} basis {:?}", self.score, self.basis);
        match evidence.vote {
            Vote::ObjectMoves => self.score += 1,
            Vote::SceneMoves => self.score -= 1,
            Vote::None => {}
        }
        match self.basis {
            TrackBasis::Scene if self.score >= SWITCH_TO_OBJECT => {
                self.basis = TrackBasis::Object;
                self.score = 0;
            }
            TrackBasis::Object if self.score <= SWITCH_TO_SCENE => {
                self.basis = TrackBasis::Scene;
                self.score = 0;
            }
            _ => {}
        }
        // Evidence for the side already in use is not kept (it would have to be unlearned first).
        match self.basis {
            TrackBasis::Scene => self.score = self.score.max(0).min(SWITCH_TO_OBJECT),
            TrackBasis::Object | TrackBasis::Legacy => self.score = self.score.min(0).max(SWITCH_TO_SCENE),
        }
        self.basis
    }

    fn sample(&self, depth: &DepthMap) -> Oriented {
        let cloud = depth.to_point_cloud_with(&BackProjection { min_mm: self.min_mm, max_mm: self.max_mm, edge: Some(EdgeFilter::default()) });
        let oriented = cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).filter(|(_, n)| n.length_squared() > 0.5);
        VoxelMap::from_points(VOXEL_MM, oriented).surfels().iter().map(|s| (s.position, s.normal)).collect()
    }
}

fn target(points: &Oriented, cap: usize) -> PlaneTarget {
    let stride = (points.len() / cap).max(1);
    let kept: Vec<&(Vec3, Vec3)> = points.iter().step_by(stride).collect();
    PlaneTarget::new(kept.iter().map(|p| p.0).collect(), kept.iter().map(|p| p.1).collect())
}

fn strided(points: &Oriented, cap: usize) -> Oriented {
    let stride = (points.len() / cap).max(1);
    points.iter().step_by(stride).copied().collect()
}

fn fit(points: &[(Vec3, Vec3)], target: &PlaneTarget, pose: Transform) -> f32 {
    align(points, target, pose, &[FIT_GATE_MM], 0).inlier_ratio
}

/// Registers the frame and the object in it against the older frame, and reads the evidence.
fn compare(reference: &Snapshot, scene_pts: &Oriented, object_pts: &Oriented) -> Evidence {
    let scene_src = strided(scene_pts, MAX_SOURCE);
    let object_src = strided(object_pts, MAX_SOURCE);
    let centroid = object_pts.iter().map(|p| p.0).sum::<Vec3>() / object_pts.len() as f32;
    let scene_pose = align(&scene_src, &reference.scene, Transform::default(), &GATES_MM, ITERATIONS).pose;
    let own = align(&object_src, &reference.object, Transform::default(), &GATES_MM, ITERATIONS);
    let fit_own = fit(&object_src, &reference.object, own.pose);
    let fit_scene = fit(&object_src, &reference.object, scene_pose);
    let motion = |pose: &Transform| (pose.transform_point3(centroid) - centroid).length();
    let (scene_motion_mm, object_motion_mm) = (motion(&scene_pose), motion(&own.pose));
    let apart_mm = (scene_pose.transform_point3(centroid) - own.pose.transform_point3(centroid)).length();
    let vote = if fit_own < 0.55 {
        // The object's own motion is not well measured (too little shape, a bad mask).
        Vote::None
    } else if fit_scene + 0.2 <= fit_own && apart_mm >= MIN_MOTION_MM {
        Vote::ObjectMoves
    } else if scene_motion_mm >= MIN_MOTION_MM && fit_scene + 0.1 >= fit_own {
        Vote::SceneMoves
    } else {
        Vote::None
    };
    Evidence { scene_motion_mm, object_motion_mm, fit_own, fit_scene, vote }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::live_ai_truth::SimScene;
    use scancraft_driver::mock::{MockMotion, MockObject};
    use scancraft_driver::types::TurntableMode;
    use scancraft_driver::ScanConfig;
    use scancraft_segment::Mask2D;
    use std::sync::Arc;

    /// Feeds the scene's frames with the exact object masks; the basis after each frame.
    fn bases(scene: &Arc<SimScene>, object: MockObject, start: TrackBasis) -> Vec<TrackBasis> {
        let mut d = SceneDetector::new(start, 150.0, 600.0);
        scene
            .frames
            .iter()
            .map(|f| {
                let depth = f.depth.as_ref().unwrap();
                let cam = f.color.as_ref().unwrap().camera.as_deref().unwrap();
                let img = scene.image(f.frame_index);
                let mask = Mask2D { width: img.width, height: img.height, data: img.mask_of(object, 0) };
                let cut = crate::live_ai::mask_depth_map(depth, cam, &mask).unwrap();
                d.observe(f.frame_index, depth, Some(&cut))
            })
            .collect()
    }

    fn handheld(orbit_step_rad: f32, frames: u64) -> Arc<SimScene> {
        let config = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        SimScene::new("orbit", config, MockMotion { orbit_step_rad, period_ms: 66, ..Default::default() }, frames)
    }

    /// What one `observe` costs per frame, to hold against the frame budget (66 ms at 15 fps).
    /// `cargo test --release -p scancraft scene_basis -- --ignored --nocapture detector_cost`.
    #[test]
    #[ignore = "a measurement"]
    fn detector_cost() {
        let scene = handheld(0.012, 20);
        let mut d = SceneDetector::new(TrackBasis::Scene, 150.0, 600.0);
        let mut times = Vec::new();
        for f in &scene.frames {
            let depth = f.depth.as_ref().unwrap();
            let cam = f.color.as_ref().unwrap().camera.as_deref().unwrap();
            let img = scene.image(f.frame_index);
            let mask = Mask2D { width: img.width, height: img.height, data: img.mask_of(MockObject::Vase, 0) };
            let cut = crate::live_ai::mask_depth_map(depth, cam, &mask).unwrap();
            let t = std::time::Instant::now();
            d.observe(f.frame_index, depth, Some(&cut));
            times.push(t.elapsed().as_secs_f32() * 1000.0);
        }
        println!("observe ms per frame ({}x{}): {:?}", scene.frames[0].depth.as_ref().unwrap().width, scene.frames[0].depth.as_ref().unwrap().height, times);
    }

    /// What the detector costs next to the tracker on the frames of a handheld scan (the simulator's
    /// 640x512 depth): per frame in ms, `observe` and `process_split` and their sum, for the frames
    /// the detector works on (the reference frame and every fifth after it) and the rest.
    /// `cargo test --release -p scancraft scene_basis -- --ignored --nocapture detector_and_pipeline_cost`.
    #[test]
    #[ignore = "a measurement"]
    fn detector_and_pipeline_cost() {
        let scene = handheld(0.012, 41);
        let cfg = crate::worker::WorkerConfig { point_pitch_mm: scene.config.accuracy.point_pitch_mm(), min_mm: 150.0, max_mm: 600.0, imu_to_sensor: None, laser_metro: None, live_mask_off: None, transport: None, marker_line_pieces: false, colour_geometry_version: None, one_layer: false, hybrid_dots: Default::default(), hybrid_movement: false, wide_dots: false, dot_place: false, leave_out_still: false, still_background: false, colour_ahead: None };
        let mut pipeline = scancraft_pipeline::pipeline_for(&scene.config, 150.0, 600.0).unwrap();
        let tracker = crate::worker::new_tracker(&cfg);
        let mut d = SceneDetector::new(TrackBasis::Scene, 150.0, 600.0);
        let (mut det, mut proc) = (Vec::new(), Vec::new());
        for (i, f) in scene.frames.iter().enumerate() {
            let depth = f.depth.as_ref().unwrap();
            let cam = f.color.as_ref().unwrap().camera.as_deref().unwrap();
            let img = scene.image(f.frame_index);
            let mask = Mask2D { width: img.width, height: img.height, data: img.mask_of(MockObject::Vase, 0) };
            let cut = crate::live_ai::mask_depth_map(depth, cam, &mask).unwrap();
            let t = std::time::Instant::now();
            d.observe(f.frame_index, depth, Some(&cut));
            det.push(t.elapsed().as_secs_f32() * 1000.0);
            let t = std::time::Instant::now();
            let _ = pipeline.process_split(f, &cut, &mut tracker.lock().unwrap());
            proc.push(t.elapsed().as_secs_f32() * 1000.0);
            let _ = i;
        }
        let mean = |v: &[f32]| v.iter().sum::<f32>() / v.len().max(1) as f32;
        // Frame 0 is the reference, 5, 10, ... compare.
        let work: Vec<usize> = (0..scene.frames.len()).filter(|i| i % 5 == 0).collect();
        let idle: Vec<usize> = (0..scene.frames.len()).filter(|i| i % 5 != 0).collect();
        let pick = |v: &[f32], at: &[usize]| at.iter().map(|&i| v[i]).collect::<Vec<f32>>();
        println!("detector working frames: observe {:.1} ms, process {:.1} ms, together {:.1} ms (max {:.1})",
            mean(&pick(&det, &work)), mean(&pick(&proc, &work)),
            mean(&pick(&det, &work)) + mean(&pick(&proc, &work)),
            work.iter().map(|&i| det[i] + proc[i]).fold(0.0, f32::max));
        println!("other frames:            observe {:.3} ms, process {:.1} ms", mean(&pick(&det, &idle)), mean(&pick(&proc, &idle)));
        println!("mean per frame: detector {:.1} ms + process {:.1} ms = {:.1} ms (a fixed choice: process only, {:.1} ms)", mean(&det), mean(&proc), mean(&det) + mean(&proc), mean(&proc));
    }

    #[test]
    fn the_frames_between_two_comparisons_are_not_sampled() {
        let scene = handheld(0.012, 14);
        let mut d = SceneDetector::new(TrackBasis::Scene, 150.0, 600.0);
        let (mut ms, mut sampled) = (Vec::new(), Vec::new());
        for f in &scene.frames {
            let depth = f.depth.as_ref().unwrap();
            let cam = f.color.as_ref().unwrap().camera.as_deref().unwrap();
            let img = scene.image(f.frame_index);
            let mask = Mask2D { width: img.width, height: img.height, data: img.mask_of(MockObject::Vase, 0) };
            let cut = crate::live_ai::mask_depth_map(depth, cam, &mask).unwrap();
            let t = std::time::Instant::now();
            d.observe(f.frame_index, depth, Some(&cut));
            ms.push(t.elapsed().as_secs_f32() * 1000.0);
            sampled.push(d.sampled);
        }
        // Frame 0 sets the reference, frames 1-4 only count, frame 5 compares and sets the next
        // reference, 6-9 count: only frames 0, 5 and 10 sample their depth. Counted, not timed
        // (one preemption of an idle frame on a loaded machine outlasts the work); the times are
        // only printed.
        assert_eq!(sampled, [1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 3], "ms per frame: {ms:?}");
    }

    #[test]
    fn frames_are_compared_by_their_index_and_a_gap_starts_a_new_reference() {
        let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
        let scene = SimScene::new("gap", config, MockMotion { turntable_step_rad: 2.0f32.to_radians(), period_ms: 66, ..Default::default() }, 60);
        let feed = |d: &mut SceneDetector, i: usize| {
            let f = &scene.frames[i];
            let cam = f.color.as_ref().unwrap().camera.as_deref().unwrap();
            let img = scene.image(f.frame_index);
            let mask = Mask2D { width: img.width, height: img.height, data: img.mask_of(MockObject::Block, 0) };
            let cut = crate::live_ai::mask_depth_map(f.depth.as_ref().unwrap(), cam, &mask).unwrap();
            d.observe(f.frame_index, f.depth.as_ref().unwrap(), Some(&cut));
        };
        // Every frame observed: the reference is compared with the frame five later, and so on.
        let mut steady = SceneDetector::new(TrackBasis::Scene, 150.0, 600.0);
        (0..30).for_each(|i| {
            feed(&mut steady, i);
        });
        assert_eq!(steady.comparisons(), 5);
        assert_eq!(steady.last_compare, Some((21, 26)), "the last pair, by frame index (frames start at 1)");
        // Frames 1-4 observed, then the pass spent 35 frames track-only (the detector never saw
        // them) and frames 41 and on are observed. Counted by observed frames the fifth is 5 frames
        // after the reference; by index the reference is 40 frames old: it is replaced, and the
        // first comparison is between two frames five apart.
        let mut gapped = SceneDetector::new(TrackBasis::Scene, 150.0, 600.0);
        (0..4).chain(40..50).for_each(|i| {
            feed(&mut gapped, i);
        });
        assert_eq!(gapped.comparisons(), 1, "{:?}", gapped.last_compare);
        assert_eq!(gapped.last_compare, Some((41, 46)));
    }

    #[test]
    fn a_frame_with_too_little_to_compare_is_not_sampled_again_at_once() {
        let scene = handheld(0.012, 12);
        let mut d = SceneDetector::new(TrackBasis::Scene, 150.0, 600.0);
        // An empty cut: no object points.
        let whole = scene.frames[0].depth.as_ref().unwrap();
        let mut empty = whole.clone();
        empty.data.iter_mut().for_each(|v| *v = 0);
        let (mut ms, mut sampled) = (Vec::new(), Vec::new());
        for i in 0..8usize {
            let t = std::time::Instant::now();
            d.observe(i as u64 + 1, scene.frames[i].depth.as_ref().unwrap(), Some(&empty));
            ms.push(t.elapsed().as_secs_f32() * 1000.0);
            sampled.push(d.sampled);
        }
        // Frame 1 is sampled and fails; frames 2-5 wait; frame 6 tries again (and fails, so 7 and 8
        // wait). Counted, not timed; the times are only printed.
        assert_eq!(sampled, [1, 1, 1, 1, 1, 2, 2, 2], "ms per frame: {ms:?}");
    }

    #[test]
    fn a_detector_resumes_from_the_basis_that_was_in_force() {
        let scene = handheld(0.012, 40);
        let mut d = SceneDetector::new(TrackBasis::Scene, 150.0, 600.0);
        d.adopt(TrackBasis::Object);
        assert_eq!(d.basis(), TrackBasis::Object);
        // Watching in a fixed mode keeps its reference; the scanner orbits a still scene, so once
        // Automatic is chosen again it goes back to the scene by its votes, from the adopted start.
        let mut seen = Vec::new();
        for f in &scene.frames {
            let depth = f.depth.as_ref().unwrap();
            let cam = f.color.as_ref().unwrap().camera.as_deref().unwrap();
            let img = scene.image(f.frame_index);
            let mask = Mask2D { width: img.width, height: img.height, data: img.mask_of(MockObject::Canister, 0) };
            let cut = crate::live_ai::mask_depth_map(depth, cam, &mask).unwrap();
            seen.push(d.observe(f.frame_index, depth, Some(&cut)));
        }
        assert_eq!(seen[0], TrackBasis::Object, "no evidence yet: the adopted basis stands");
        assert_eq!(*seen.last().unwrap(), TrackBasis::Scene, "{seen:?}");
    }

    #[test]
    fn a_scanner_orbiting_a_still_scene_is_a_scene_that_moves_even_for_a_symmetric_object() {
        let scene = handheld(0.012, 40);
        // Wrongly started on the object: the whole frame explains the can's motion as well as
        // its own does, so the votes bring it back to the scene (a can alone cannot say its yaw).
        let seen = bases(&scene, MockObject::Canister, TrackBasis::Object);
        assert_eq!(*seen.last().unwrap(), TrackBasis::Scene, "{seen:?}");
        // Started on the scene it never leaves it.
        let seen = bases(&scene, MockObject::Canister, TrackBasis::Scene);
        assert!(seen.iter().all(|b| *b == TrackBasis::Scene), "{seen:?}");
        let seen = bases(&scene, MockObject::Block, TrackBasis::Scene);
        assert!(seen.iter().all(|b| *b == TrackBasis::Scene), "{seen:?}");
    }

    #[test]
    fn a_slow_scanner_with_big_steps_between_frames_stays_on_the_scene() {
        // The POP 4 over Wi-Fi: 6.5 fps, so twice the motion between two frames.
        let config = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let scene = SimScene::new("pop4", config, MockMotion { orbit_step_rad: 0.025, period_ms: 154, ..Default::default() }, 40);
        for object in [MockObject::Canister, MockObject::Block, MockObject::Vase] {
            let seen = bases(&scene, object, TrackBasis::Scene);
            assert!(seen.iter().all(|b| *b == TrackBasis::Scene), "{object:?}: {seen:?}");
        }
    }

    #[test]
    fn an_object_turning_in_front_of_a_still_background_is_an_object_that_moves() {
        let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
        let scene = SimScene::new("turntable", config, MockMotion { turntable_step_rad: 1.2f32.to_radians(), period_ms: 66, ..Default::default() }, 40);
        // The block shows its turn; the detector moves from the scene to the object and stays.
        let seen = bases(&scene, MockObject::Block, TrackBasis::Scene);
        assert_eq!(*seen.last().unwrap(), TrackBasis::Object, "{seen:?}");
        let at = seen.iter().position(|b| *b == TrackBasis::Object).unwrap();
        assert!(seen[at..].iter().all(|b| *b == TrackBasis::Object), "{seen:?}");
        assert!(at <= 30, "switched at frame {at}");
        // A vase or a can turning about its own axis looks the same in every frame: nothing in the
        // depth says it moves, so the start stands (the scan modes start the turntable on the object).
        for object in [MockObject::Vase, MockObject::Canister] {
            let seen = bases(&scene, object, TrackBasis::Object);
            assert!(seen.iter().all(|b| *b == TrackBasis::Object), "{object:?}: {seen:?}");
        }
    }

    #[test]
    fn nothing_moving_changes_nothing() {
        let scene = handheld(0.0, 20);
        for start in [TrackBasis::Scene, TrackBasis::Object] {
            let seen = bases(&scene, MockObject::Vase, start);
            assert!(seen.iter().all(|b| *b == start), "{start:?}: {seen:?}");
        }
    }
}
