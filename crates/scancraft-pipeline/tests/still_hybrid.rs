//! Open-issues 4.29 in Hybrid HD: the part on the turntable is (mostly) in range, but the pass follows
//! something that stands still beside or behind it: its poses stand, or turn too slowly.
//! `docs/reports/2026-12-31-background-notice-hybrid.md`.
//!
//! `cargo test --release -p scancraft-pipeline --test still_hybrid -- --nocapture`

use rayon::prelude::*;
use scancraft_core::{SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion, MockPart, MockShape, TurnProfile, MOCK_STILL_THINGS};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{ColourGeometryOptions, FrameGeometry, PassPipeline, PipelineOptions, PoseEstimator};
use scancraft_slam::{HintKind, PoseHint, Tracker, TrackerConfig, TrackingState};

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

fn config(tracking: TrackingMode) -> ScanConfig {
    ScanConfig { light: LightSource::HybridHd, tracking, turntable_mode: TurntableMode::TurntableContinuous, color_texture: true, ..Default::default() }
}

/// A printed box on a dark platter, 1 degree a frame.
fn printed_box() -> MockMotion {
    MockMotion {
        turntable_step_rad: 1f32.to_radians(),
        period_ms: 95,
        dark_platter: true,
        smooth_textured_vase: true,
        camera_distance_mm: Some(320.0),
        depth_noise_mm: 0.15,
        vase_offset_mm: [15.0, 0.0],
        texture_cell_mm: 6.0,
        texture_contrast: 0.6,
        part: MockPart { shape: MockShape::Box, scale: 1.7, ..Default::default() },
        ..Default::default()
    }
}

/// A small round part whose faint print hardly shows its turn.
fn faint_vase() -> MockMotion {
    MockMotion {
        turntable_step_rad: 0.4f32.to_radians(),
        camera_distance_mm: Some(300.0),
        vase_offset_mm: [0.0, 0.0],
        texture_contrast: 0.4,
        part: MockPart { shape: MockShape::Vase, scale: 0.7, ..Default::default() },
        ..printed_box()
    }
}

fn render(m: &MockMotion, frames: std::ops::RangeInclusive<u64>) -> Vec<SensorFrame> {
    // Real POP 4 depth/colour geometry: the notice's depth lookup must cover the larger colour image.
    frames.into_par_iter().map(|i| MockDevice::scan_frame_with_pop4_cameras(&config(TrackingMode::Color), m, i)).collect()
}

fn truth(m: &MockMotion, i: u64) -> Transform {
    MockDevice::scan_truth(&config(TrackingMode::Color), m, i)
}

/// Places the frames exactly, but in `lies` the part turns at `speed` of its turn only.
struct Lying {
    motion: MockMotion,
    lies: std::ops::Range<u64>,
    speed: f32,
}

impl PoseEstimator for Lying {
    fn name(&self) -> &'static str {
        "lying"
    }
    fn estimate(&mut self, frame: &SensorFrame, _: &FrameGeometry, _: &Transform) -> Option<PoseHint> {
        let i = frame.frame_index;
        let mut pose = truth(&self.motion, i);
        if self.lies.contains(&i) {
            let since = pose.rotation * truth(&self.motion, self.lies.start).rotation.inverse();
            let back = glam::Quat::IDENTITY.slerp(since.inverse(), 1.0 - self.speed);
            pose = compose(&Transform::from_rotation_translation(back, glam::Vec3::ZERO), &pose);
        }
        Some(PoseHint { pose, kind: HintKind::Fixed })
    }
}

fn pipeline(tracking: TrackingMode, notice: bool) -> PassPipeline {
    let options = PipelineOptions {
        colour_geometry: ColourGeometryOptions::for_capture_version(5).unwrap(),
        hybrid_dots: scancraft_pipeline::hybrid_dots_default(true),
        hybrid_movement: true,
        leave_out_still: true,
        still_background: notice,
        ..Default::default()
    };
    scancraft_pipeline::pipeline_with(&config(tracking), 200.0, 600.0, &options).unwrap()
}

#[derive(Debug, Default, PartialEq)]
struct Pass {
    /// The notice said that colour cannot find its place again.
    colour_lost: bool,
    /// First frame the notice spoke up on, and how many carry it.
    noticed: Option<u64>,
    told: usize,
    /// First frame after the last that carries it.
    again: Option<u64>,
    poses: Vec<Transform>,
    /// Frame and pose of every stored frame that is left at the end, ...
    kept: Vec<(u64, Transform)>,
    /// ... of the pictures the worker has at the end, ...
    pictures: Vec<u64>,
    /// ... and how many stored frames were taken out for the user to restore.
    taken_out: usize,
    voided: usize,
    /// First keyframe id belonging to the pass's final world frame (`Tracker::world_start_keyframe_id`).
    world_start: u64,
    /// All discarded keyframe ids left in the tracker.
    discarded_ids: Vec<u64>,
    /// All kept keyframe ids left in the tracker.
    kept_ids: Vec<u64>,
}

/// Runs the frames as the live worker does.
fn run(mut p: PassPipeline, frames: &[SensorFrame]) -> Pass {
    let mut t = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: None, ..Default::default() });
    let mut pass = Pass::default();
    let mut stored = std::collections::HashMap::new();
    for f in frames {
        let Some(status) = p.process(f, &mut t) else { continue };
        pass.poses.push(status.current_pose);
        if let Some(out) = status.out_of_range {
            assert!(out.follows_still && status.state == TrackingState::Lost && status.keyframe.is_none(), "{status:?}");
            pass.colour_lost |= out.colour_lost;
            pass.noticed.get_or_insert(f.frame_index);
            pass.told += 1;
            pass.again = None;
        } else {
            pass.again.get_or_insert(f.frame_index);
        }
        stored.extend(status.keyframe.map(|id| (id, f.frame_index)));
        stored.extend(p.take_deferred_keyframes().into_iter().map(|(frame, id)| (id, frame)));
        pass.taken_out += p.take_still_background_discarded().len();
        if p.take_still_background_rgb_voided() {
            pass.voided += 1;
            pass.pictures.clear();
        }
        let dropped = p.take_still_background_pictures();
        pass.pictures.retain(|i| !dropped.iter().any(|d| d.1 == *i));
        pass.pictures.extend(p.take_new_rgb_keyframes().iter().map(|k| k.depth_frame_index));
    }
    p.flush_deferred(&mut t);
    pass.world_start = t.world_start_keyframe_id();
    pass.discarded_ids = t.keyframes().iter().filter(|k| k.discarded).map(|k| k.id).collect();
    pass.kept_ids = t.keyframes().iter().filter(|k| !k.discarded).map(|k| k.id).collect();
    pass.kept = t.keyframes().iter().filter(|k| !k.discarded).map(|k| (stored[&k.id], k.pose)).collect();
    pass
}

/// The largest turn between the kept frames' poses and the truth, degrees: they share one start.
fn worst(pass: &Pass, m: &MockMotion) -> f32 {
    let Some(&(first, pose)) = pass.kept.last() else { return 0.0 };
    let to = compose(&truth(m, first), &pose.inverse());
    pass.kept.iter().map(|(i, pose)| compose(&to, pose).rotation.angle_between(truth(m, *i).rotation).to_degrees()).fold(0.0, f32::max)
}

/// Without and with the notice, side by side.
fn both(pass: impl Fn(bool) -> Pass + Sync) -> [Pass; 2] {
    std::thread::scope(|s| [false, true].map(|notice| s.spawn({ let pass = &pass; move || pass(notice) })).map(|t| t.join().unwrap()))
}

fn lying(m: &MockMotion, lies: std::ops::Range<u64>, speed: f32, notice: bool) -> PassPipeline {
    let mut p = pipeline(TrackingMode::Color, notice);
    p.pose = Some(Box::new(Lying { motion: *m, lies, speed }));
    p
}

/// The pass goes right for 50 degrees, then its poses turn at 45 % (the second real scan) or stand still
/// (the first), then go right again: the wrong frames go with their pictures, the right ones stay, and
/// the pass goes on once the poses are proven.
#[test]
fn poses_that_fall_behind_the_print_are_noticed_and_taken_back() {
    let m = printed_box();
    let frames = render(&m, 1..=110);
    for speed in [0.45, 0.0] {
        let [today, pass] = both(|notice| run(lying(&m, 50..80, speed, notice), &frames));
        // (Poses that stand still store nothing new.)
        assert!(today.noticed.is_none() && (speed == 0.0 || worst(&today, &m) > 10.0), "the case: wrong frames stay in the pass");
        eprintln!("speed {speed}: noticed {:?} told {} again {:?} taken out {} kept {:?} worst {:.1} pictures {:?}", pass.noticed, pass.told, pass.again, pass.taken_out, pass.kept.iter().map(|k| k.0).collect::<Vec<_>>(), worst(&pass, &m), pass.pictures);
        assert!(pass.noticed.is_some_and(|i| (54..=68).contains(&i)), "noticed at {:?}", pass.noticed);
        assert!(pass.again.is_some_and(|i| (81..=100).contains(&i)), "in step again at {:?}", pass.again);
        assert!((speed == 0.0 || pass.taken_out > 0) && pass.voided == 0);
        assert!(worst(&pass, &m) < 1.0, "a frame at a wrong pose stayed: {:.1} degrees", worst(&pass, &m));
        assert!(pass.kept.iter().any(|k| k.0 < 40) && pass.kept.iter().any(|k| k.0 > 90), "what was right stays, and the pass goes on");
        assert!(pass.kept.iter().chain(&[]).all(|k| !(50..80).contains(&k.0) || k.0 == 50));
        assert!(!pass.pictures.is_empty() && pass.pictures.iter().all(|i| !(51..80).contains(i)), "{:?}", pass.pictures);
    }
}

/// Wrong from the first frame: nothing of it stays, the pass starts over on its own and keeps what came
/// once the poses were right, with no toast for frames it only tried.
#[test]
fn a_pass_that_starts_wrong_starts_over_until_its_poses_follow_the_part() {
    let m = printed_box();
    let frames = render(&m, 1..=90);
    let pass = run(lying(&m, 0..50, 0.45, true), &frames);
    eprintln!("noticed {:?} told {} again {:?} taken out {} kept {:?} worst {:.1} voided {} pictures {:?}", pass.noticed, pass.told, pass.again, pass.taken_out, pass.kept.iter().map(|k| k.0).collect::<Vec<_>>(), worst(&pass, &m), pass.voided, pass.pictures);
    assert!(pass.noticed.is_some_and(|i| i <= 20), "noticed at {:?}", pass.noticed);
    assert!(pass.again.is_some_and(|i| (51..=75).contains(&i)), "in step at {:?}", pass.again);
    assert!(worst(&pass, &m) < 1.0 && pass.kept.iter().all(|k| k.0 >= 50) && pass.kept.iter().any(|k| k.0 > 80), "{:?}", pass.kept);
    assert!(pass.voided > 0 && !pass.pictures.is_empty() && pass.pictures.iter().all(|&i| i >= 50));
    // notice-core #5: every discarded keyframe from before start_over has id < world_start, and
    // every kept keyframe of the new world has id >= world_start.
    assert!(pass.world_start > 0 && !pass.discarded_ids.is_empty(), "start_over must record the world boundary");
    assert!(pass.discarded_ids.iter().all(|&id| id < pass.world_start), "old-world frames {:?} must be < world_start {}", pass.discarded_ids, pass.world_start);
    assert!(pass.kept_ids.iter().all(|&id| id >= pass.world_start), "new-world frames {:?} must be >= world_start {}", pass.kept_ids, pass.world_start);
    // Stopped before anything was proven: nothing stays.
    let stopped = run(lying(&m, 0..200, 0.45, true), &frames[..40]);
    assert!(stopped.noticed.is_some() && stopped.kept.is_empty(), "{:?}", stopped.kept);
    assert!(stopped.pictures.is_empty());
}

/// Without a lying estimator: the pass's own joint fit stays with what stands still around a part whose print
/// is too faint for it. The poses stand while marks on the platter go round. Once the things are taken
/// away the pass goes on by itself.
#[test]
fn a_faint_part_among_still_things_is_noticed_and_scanned_once_they_are_gone() {
    let alone = faint_vase();
    let among = MockMotion { still_things: MOCK_STILL_THINGS, ..alone };
    let mut frames = render(&among, 1..=50);
    frames.extend(render(&alone, 51..=150));
    for tracking in [TrackingMode::Color, TrackingMode::Feature] {
        let today = run(pipeline(tracking, false), &frames[..50]);
        let turned = today.poses[0].rotation.angle_between(today.poses[49].rotation).to_degrees();
        assert!(turned < 2.0 && !today.kept.is_empty(), "{tracking:?}: the case, the poses stand still ({turned:.1} degrees)");
        let pass = run(pipeline(tracking, true), &frames);
        eprintln!("{tracking:?}: noticed {:?} told {} again {:?} taken out {} kept {} first_kept {:?} worst {:.1}", pass.noticed, pass.told, pass.again, pass.taken_out, pass.kept.len(), pass.kept.first().map(|k| k.0), worst(&pass, &alone));
        assert!(pass.noticed.is_some_and(|i| i <= 50), "{tracking:?}: noticed at {:?}", pass.noticed);
        assert!(pass.again.is_some() && !pass.kept.is_empty(), "{tracking:?}: the pass goes on");
        assert!(pass.kept.iter().all(|k| k.0 >= pass.noticed.unwrap()) && worst(&pass, &alone) < 3.0, "{tracking:?}: worst {:.1}", worst(&pass, &alone));
    }
}

/// Good passes: not a word, and every pose, stored frame and picture as without the notice.
#[test]
fn a_good_pass_is_the_same_with_and_without_the_notice() {
    static STILL: TurnProfile = TurnProfile::StopGo { run: 0, stop: 1 };
    static TURN: TurnProfile = TurnProfile::Constant;
    let m = printed_box();
    for (name, m, n) in [
        ("box", m, 60),
        ("stops and goes", MockMotion { turn_profile: TurnProfile::StopGo { run: 12, stop: 12 }, ..m }, 60),
        ("starts late", MockMotion { turn_profile: TurnProfile::Switch { at: 20, before: &STILL, after: &TURN }, ..m }, 50),
        ("still things", MockMotion { still_things: MOCK_STILL_THINGS, ..m }, 50),
        ("faint print", faint_vase(), 70),
    ] {
        let frames = render(&m, 1..=n);
        for tracking in [TrackingMode::Color, TrackingMode::Feature] {
            let [off, on] = both(|notice| run(pipeline(tracking, notice), &frames));
            assert_eq!(on.noticed, None, "{name} {tracking:?}: a false alarm");
            assert!(on == off, "{name} {tracking:?}: the notice changed a good pass");
            assert!(!on.kept.is_empty() && worst(&on, &m) < 3.0, "{name} {tracking:?}: not a good pass, {:.1}", worst(&on, &m));
        }
    }
}

/// Review 3 #3 / notice-core #2: on a slow honest Hybrid HD turn where `PictureTurn` proves the
/// poses (`Said::Agrees { proven: true }`) while the shorter-gap flow check stays neutral (never
/// returning `Verdict::Honest`), `pending_keyframes` must still be cleared alongside `unproven`
/// so already-proven keyframes are never discarded by a later `Stands`.
#[test]
fn slow_honest_turn_clears_pending_keyframes_on_print_proof() {
    // 0.12 deg / 95 ms at 400 mm over 380 frames (45.6 deg), matching Review 3 #3's repro:
    // PictureTurn proves the slow turn (Agrees { proven: true }) on frames where the shorter-gap
    // flow check does not return Honest, and must clear pending_keyframes alongside unproven.
    let m = MockMotion {
        turntable_step_rad: 0.12f32.to_radians(),
        period_ms: 95,
        camera_distance_mm: Some(400.0),
        ..printed_box()
    };
    let frames = render(&m, 1..=380);
    let mut sb = scancraft_pipeline::StillBackground::for_hybrid(200.0, 600.0);
    let mut noted = 0usize;
    let mut cleared_without_honest = false;
    for (k, frame) in frames.iter().enumerate() {
        let i = frame.frame_index;
        let pose = truth(&m, i);
        if k % 20 == 0 {
            noted += 1;
            sb.note_keyframe(i, noted as u64, frame.timestamp_ms);
        }
        let before = sb.pending_keyframe_ids().count();
        let verdict = sb.observe_frame(frame, pose, frame.depth.as_ref(), true);
        assert!(
            !matches!(verdict, scancraft_pipeline::StillBackgroundVerdict::Behind { .. } | scancraft_pipeline::StillBackgroundVerdict::Stands),
            "honest slow turn must not alarm at frame {i}: {verdict:?}"
        );
        let after = sb.pending_keyframe_ids().count();
        if before >= 1 && after == 0 && verdict != scancraft_pipeline::StillBackgroundVerdict::Honest {
            cleared_without_honest = true;
        }
    }
    let left_pending = sb.pending_keyframe_ids().count();
    let left_unproven = sb.take_unproven_keyframes().len();
    eprintln!(
        "slow honest turn: noted {noted}, cleared_without_honest {cleared_without_honest}, left_pending {left_pending}, left_unproven {left_unproven}"
    );
    assert!(cleared_without_honest, "PictureTurn proof (without flow Honest) must clear pending_keyframes");
    assert!(left_pending <= left_unproven, "pending_keyframes ({left_pending}) must not stay behind unproven ({left_unproven})");
    assert!(left_unproven <= 3, "PictureTurn must prove the 45.6 deg slow turn (left_unproven {left_unproven})");
}

/// notice-core #2: a Hybrid HD pass turns over a real angle (>= 20 deg), then the turntable stops
/// while a blind textured area moves steadily behind the part for > 1 s (`Stands`). None of the
/// turned pass's keyframes may be taken back, `start_over()` must not run, and colour pictures
/// must stay intact.
#[test]
fn stopped_turntable_with_moving_background_keeps_the_turned_pass() {
    // Faint small vase so PictureTurn does not prove the pass (worst case for notice-core #2:
    // every turned keyframe is still in `pending_keyframes`).
    let m = MockMotion {
        turntable_step_rad: 1.5f32.to_radians(),
        period_ms: 95,
        camera_distance_mm: Some(300.0),
        texture_contrast: 0.25,
        part: MockPart { shape: MockShape::Vase, scale: 0.7, ..Default::default() },
        ..printed_box()
    };
    let turn_frames = 35u64; // 52.5 degrees of real turn
    let mut frames = render(&m, 1..=turn_frames);
    let last_frame = frames.last().unwrap().clone();
    // Append 35 stopped-turntable frames where the part stays in range on the left while a
    // unique-textured blind strip in the right background (blacked out in IR/fringes so host
    // stereo measures no depth there) scrolls steadily rightward with wrapping.
    for step in 1..=35u64 {
        let mut f = last_frame.clone();
        f.frame_index = turn_frames + step;
        f.timestamp_ms = last_frame.timestamp_ms + step * 95;
        let blank_right = |img: &mut scancraft_core::RgbImage| {
            let (w, h, ch) = (img.width as usize, img.height as usize, img.channels as usize);
            for y in 0..h {
                for x in (w * 3 / 5)..w {
                    let off = (y * w + x) * ch;
                    for c in 0..ch {
                        img.data[off + c] = 0;
                    }
                }
            }
        };
        if let Some(ir) = f.ir.as_mut() {
            blank_right(&mut ir.left);
            if let Some(r) = ir.right.as_mut() {
                blank_right(r);
            }
        }
        if let Some(fr) = f.fringes.as_mut() {
            for img in fr.left.iter_mut().chain(fr.right.iter_mut()) {
                blank_right(img);
            }
        }
        if let Some(c) = f.color.as_mut() {
            c.timestamp_ms = f.timestamp_ms;
            let (w, h) = (c.image.width as usize, c.image.height as usize);
            let x_start = w * 2 / 3;
            let x_end = w - 20;
            let span = x_end - x_start;
            let shift = (step as usize * 12) % span;
            // Non-repeating deterministic block pattern so Lowe's ratio test accepts every match.
            for y in 120..(h - 120) {
                let cy = (y / 20) as u64;
                for x in x_start..x_end {
                    let sx = (x - x_start + span - shift) % span;
                    let cx = (sx / 20) as u64;
                    let mut hash = cx.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ cy.wrapping_mul(0xBF58_476D_1CE4_E5B9);
                    hash ^= hash >> 30;
                    hash = hash.wrapping_mul(0x94D0_49BB_1331_11EB);
                    let v = ((hash >> 24) & 0xFF) as u8;
                    let off = (y * w + x) * 3;
                    c.image.data[off] = v;
                    c.image.data[off + 1] = v;
                    c.image.data[off + 2] = v;
                }
            }
        }
        frames.push(f);
    }
    // Use exact poses: turns for 1..=turn_frames, then stands still at turn_frames's pose.
    let mut p = pipeline(TrackingMode::Color, true);
    struct TurnThenStop {
        motion: MockMotion,
        stop_at: u64,
    }
    impl PoseEstimator for TurnThenStop {
        fn name(&self) -> &'static str {
            "turn-then-stop"
        }
        fn estimate(&mut self, frame: &SensorFrame, _: &FrameGeometry, _: &Transform) -> Option<PoseHint> {
            let idx = frame.frame_index.min(self.stop_at);
            Some(PoseHint { pose: truth(&self.motion, idx), kind: HintKind::Fixed })
        }
    }
    p.pose = Some(Box::new(TurnThenStop { motion: m, stop_at: turn_frames }));
    let pass = run(p, &frames);
    eprintln!(
        "stopped turntable: noticed {:?} told {} taken_out {} voided {} kept {} pictures {}",
        pass.noticed, pass.told, pass.taken_out, pass.voided, pass.kept.len(), pass.pictures.len()
    );
    assert!(pass.noticed.is_some_and(|i| i > turn_frames), "Stands must fire during the stopped scrolling-background stretch, got {:?}", pass.noticed);
    assert_eq!(pass.taken_out, 0, "no frame of the turned pass may be taken out when the turntable stops");
    assert_eq!(pass.voided, 0, "start_over must not run when the pass already turned");
    assert!(pass.kept.len() >= 10, "the turned pass must keep all its frames, got {}", pass.kept.len());
    assert!(!pass.pictures.is_empty(), "the turned pass must keep its colour pictures");
}

fn round_vase() -> MockMotion {
    MockMotion {
        turntable_step_rad: 1.0f32.to_radians(),
        period_ms: 95,
        dark_platter: true,
        smooth_textured_vase: true,
        camera_distance_mm: Some(300.0),
        depth_noise_mm: 0.15,
        vase_offset_mm: [0.0, 0.0],
        texture_cell_mm: 6.0,
        texture_contrast: 0.7,
        part: MockPart { shape: MockShape::Vase, scale: 1.2, ..Default::default() },
        ..Default::default()
    }
}

// Wrap the real ColorPoseEstimator so frames 46..=75 feed lagging fixed poses (triggering
// `Behind` with taken-back suffix frames) while every other frame uses the real estimator
// untouched — including `observe`, `forget_from`, `colour_constraints`, and `joint_enabled`.
struct LagSuffix {
    inner: Box<dyn PoseEstimator>,
    motion: MockMotion,
    lag: std::ops::RangeInclusive<u64>,
}
impl PoseEstimator for LagSuffix {
    fn name(&self) -> &'static str { self.inner.name() }
    fn is_colour(&self) -> bool { self.inner.is_colour() }
    fn set_turntable_region(&mut self, r: Option<&scancraft_pipeline::TurntableRegion>) { self.inner.set_turntable_region(r); }
    fn set_turntable_volume(&mut self, v: Option<(scancraft_pipeline::TurntableRegion, Transform)>) { self.inner.set_turntable_volume(v); }
    fn set_object_only(&mut self, on: bool) { self.inner.set_object_only(on); }
    fn set_outer(&mut self, t: &Tracker) { self.inner.set_outer(t); }
    fn joint_enabled(&self, turntable: bool) -> bool { self.inner.joint_enabled(turntable) }
    fn colour_constraints(&self) -> Option<scancraft_slam::ColourConstraints> { self.inner.colour_constraints() }
    fn set_joint_decided(&mut self, d: Option<bool>) { self.inner.set_joint_decided(d); }
    fn set_decided_surface(&mut self, s: &[(glam::Vec3, glam::Vec3)]) { self.inner.set_decided_surface(s); }
    fn shape_only(&self) -> bool { self.inner.shape_only() }
    fn shape_must_hold(&self) -> bool { self.inner.shape_must_hold() }
    fn estimate(&mut self, frame: &SensorFrame, g: &FrameGeometry, last: &Transform) -> Option<PoseHint> {
        if self.lag.contains(&frame.frame_index) {
            let pose = truth(&self.motion, frame.frame_index);
            let since = pose.rotation * truth(&self.motion, *self.lag.start()).rotation.inverse();
            let back = glam::Quat::IDENTITY.slerp(since.inverse(), 0.6);
            return Some(PoseHint { pose: compose(&Transform::from_rotation_translation(back, glam::Vec3::ZERO), &pose), kind: HintKind::Fixed });
        }
        self.inner.estimate(frame, g, last)
    }
    fn observe(&mut self, frame: &SensorFrame, status: &scancraft_slam::TrackingStatus) {
        if !self.lag.contains(&frame.frame_index) {
            self.inner.observe(frame, status);
        }
    }
    fn observe_recovery(&mut self, frame: &SensorFrame, status: &scancraft_slam::TrackingStatus) { self.inner.observe_recovery(frame, status); }
    fn restart(&mut self) { self.inner.restart(); }
    fn forget_from(&mut self, first: u64) { self.inner.forget_from(first); }
    fn poses_proven(&mut self) { self.inner.poses_proven(); }
    fn lost_its_map(&self) -> bool { self.inner.lost_its_map() }
}

/// notice-core #3: Hybrid HD on a round printed vase where frames 1..=50 are kept, then poses lag
/// and `Behind` takes back only the wrong suffix (`kept == true`). Calling `p.forget_from(first)`
/// instead of `p.restart()` keeps the colour map of frames 1..=50 intact so the round vase
/// relocalises on its print and finishes at the right turn (with `p.restart()` the empty colour
/// map leaves the round vase stuck Lost forever).
#[test]
fn kept_frames_keep_their_colour_map_so_a_round_part_recovers() {
    let m = round_vase();
    // Frames 1..=45: good round printed vase turning 0..45 deg.
    // Frames 46..=75: part keeps turning 46..75 deg while poses lag at 40% (storing bad keyframes).
    // Frames 76..=115: part is back in view from 40..80 deg (overlapping the kept 0..45 deg views)
    // and the real ColorPoseEstimator must relocalise on the kept colour map.
    let mut frames = render(&m, 1..=75);
    let resume = render(&m, 40..=85);
    for (k, mut f) in resume.into_iter().enumerate() {
        f.frame_index = 76 + k as u64;
        f.timestamp_ms = 75 * 95 + (k as u64 + 1) * 95;
        if let Some(c) = f.color.as_mut() {
            c.timestamp_ms = f.timestamp_ms;
        }
        frames.push(f);
    }

    let mut p = pipeline(TrackingMode::Color, true);
    let inner = p.pose.take().expect("Hybrid HD Color has a ColorPoseEstimator");
    p.pose = Some(Box::new(LagSuffix { inner, motion: m, lag: 46..=75 }));
    let pass = run(p, &frames);
    eprintln!(
        "round vase kept recovery: noticed {:?} told {} again {:?} taken_out {} voided {} kept {:?}",
        pass.noticed,
        pass.told,
        pass.again,
        pass.taken_out,
        pass.voided,
        pass.kept.iter().map(|k| k.0).collect::<Vec<_>>()
    );
    assert!(pass.noticed.is_some_and(|i| (50..=75).contains(&i)), "Behind must fire on the lagging suffix, got {:?}", pass.noticed);
    assert_eq!(pass.voided, 0, "frames 1..=45 were kept, so the world frame must not start over");
    assert!(pass.taken_out > 0, "bad suffix frames must be taken out");
    assert!(pass.again.is_some_and(|i| i >= 76), "the real ColorPoseEstimator must recover on its kept colour map, got {:?}", pass.again);
    assert!(pass.kept.iter().any(|k| k.0 < 40) && pass.kept.iter().any(|k| k.0 >= 90), "both kept prefix and recovered suffix must be in the pass");
    // The recovered suffix must land at the right turn in the kept world frame, not displaced.
    let truth_for = |i: u64| truth(&m, if i <= 75 { i } else { i - 76 + 40 });
    let (first_i, first_pose) = pass.kept[0];
    let to_truth = compose(&truth_for(first_i), &first_pose.inverse());
    let worst_deg = pass
        .kept
        .iter()
        .map(|&(i, pose)| compose(&to_truth, &pose).rotation.angle_between(truth_for(i).rotation).to_degrees())
        .fold(0.0f32, f32::max);
    eprintln!("round vase kept recovery worst error across prefix+suffix: {worst_deg:.2} deg");
    assert!(worst_deg < 3.0, "recovered suffix landed at wrong turn: worst {worst_deg:.2} deg");
}

/// A continued session's colour map holds its own views only. All of them are taken back, the first
/// session's model stays: the pass cannot find its place by colour any more, and says so instead of
/// asking the user to clear the table.
#[test]
fn a_continued_pass_whose_colour_views_are_all_taken_back_says_that_colour_is_lost() {
    let m = round_vase();
    let frames = render(&m, 1..=90);
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: None, ..Default::default() });
    let mut first = pipeline(TrackingMode::Color, true);
    for f in &frames[..40] {
        first.process(f, &mut tracker);
    }
    let kept = tracker.keyframes().iter().filter(|k| !k.discarded).count();
    assert!(kept > 1, "the first session stores frames");
    let mut second = pipeline(TrackingMode::Color, true);
    let inner = second.pose.take().expect("Hybrid HD Color has a ColorPoseEstimator");
    // A few pictures placed by colour, then the poses lag.
    second.pose = Some(Box::new(LagSuffix { inner, motion: m, lag: 46..=90 }));
    let (mut noticed, mut colour_lost) = (None, false);
    for f in &frames[40..] {
        let Some(status) = second.process(f, &mut tracker) else { continue };
        if let Some(out) = status.out_of_range {
            noticed.get_or_insert(f.frame_index);
            colour_lost |= out.colour_lost;
        }
    }
    let left = tracker.keyframes().iter().filter(|k| !k.discarded).count();
    eprintln!("first session {kept}, noticed {noticed:?}, left {left}, colour lost {colour_lost}");
    assert!(noticed.is_some() && left >= kept.min(2), "the lag is noticed and the first session stays");
    assert!(colour_lost, "the second session's colour map is gone");
}
/// A static depth world with faint print moving over it. The weak pose source
/// can place the background perfectly. It cannot place the print.
#[test]
fn dim_motion_without_colour_support_takes_back_the_stationary_start() {
    struct Background;
    impl PoseEstimator for Background {
        fn name(&self) -> &'static str { "stationary background" }
        fn weak_turntable_print(&self) -> bool { true }
        fn estimate(&mut self, f: &SensorFrame, _: &FrameGeometry, _: &Transform) -> Option<PoseHint> {
            // A trial that drifts past 20° without picture support must stay out.
            let radians = if f.frame_index >= 6 { 0.45 } else { 0. };
            let pose = Transform::from_rotation_translation(glam::Quat::from_rotation_z(radians), glam::Vec3::ZERO);
            Some(PoseHint { pose, kind: HintKind::Fixed })
        }
    }

    let mut p = pipeline(TrackingMode::Color, true);
    p.pose = Some(Box::new(Background));
    let mut tracker = Tracker::new();
    let mut f = render(&printed_box(), 1..=1).pop().unwrap();
    let mut warned = false;
    for i in 1..=6 {
        f.frame_index = i;
        f.timestamp_ms = 1000 * i;
        let c = f.color.as_mut().unwrap();
        c.timestamp_ms = f.timestamp_ms;
        c.jpeg = None;
        let (w, channels) = (c.image.width as usize, c.image.channels as usize);
        for (j, pixel) in c.image.data.chunks_exact_mut(channels).enumerate() {
            let at = j%w/4 + w - i as usize*3 + j/w/4*w/4;
            let value = (at as u32).wrapping_mul(2654435761).rotate_left(11) % 16;
            pixel.fill(value as u8);
        }
        let status = p.process(&f, &mut tracker).unwrap();
        if warned {
            assert!(status.out_of_range.is_some(), "unverified trial released");
        }
        if let Some(reason) = status.out_of_range {
            assert!(reason.follows_still && reason.weak_print);
            assert_eq!(status.state, TrackingState::Lost);
            assert!(status.keyframe.is_none());
            warned = true;
        }
    }
    assert!(warned);
    assert!(!p.take_still_background_discarded().is_empty());
    assert!(p.take_still_background_rgb_voided());
    p.flush_deferred(&mut tracker);
    assert!(tracker.keyframes().iter().all(|k| k.discarded));
}

fn dim_review(kept: bool, platter: bool, version: u8) -> Pass {
    struct Trial { m: MockMotion, kept: bool, platter: bool, i: u64 }
    impl PoseEstimator for Trial {
        fn name(&self) -> &'static str { "delayed evidence" }
        // The returned view is independently registered to the retained prefix only
        // after the stale, relatively correct stretch. The platter case has no RGB detail.
        fn print_anchor(&self, _: &Transform) -> bool { self.kept && self.i > 150 }
        fn set_turntable_region(&mut self, r: Option<&scancraft_pipeline::TurntableRegion>) { if r.is_some() && !self.platter { eprintln!("platter after {}", self.i); } self.platter = r.is_some(); }
        fn has_platter(&self) -> bool { self.platter }
        fn weak_turntable_print(&self) -> bool { !(self.kept && self.i == 1 || self.platter && self.i >= 121) }
        fn estimate(&mut self, f: &SensorFrame, _: &FrameGeometry, _: &Transform) -> Option<PoseHint> {
            self.i = f.frame_index;
            let pose = match self.i {
                1..=7 => truth(&self.m, 1),
                8..=120 => truth(&self.m, 18),
                151.. if self.kept => truth(&self.m, self.i),
                _ => compose(&truth(&self.m, 30), &compose(&truth(&self.m, 121).inverse(), &truth(&self.m, self.i))),
            };
            Some(PoseHint { pose, kind: HintKind::Fixed })
        }
    }
    // Sample the blind interval sparsely, then restore light at 120 degrees.
    let m = printed_box();
    let mut frames = render(&m, 1..=9);
    let lit = if platter { MockMotion { turntable_step_rad: m.turntable_step_rad, period_ms: m.period_ms, ..Default::default() } } else { m };
    if platter {
        frames = (1..=9).chain(121..=180).map(|i| MockDevice::scan_frame(&config(TrackingMode::Color), if i < 121 { &m } else { &lit }, i)).collect();
    } else {
        frames.extend(render(&lit, 121..=if kept { 180 } else { 150 }));
    }
    let mut p = scancraft_pipeline::pipeline_with(&config(TrackingMode::Color), 200., 600., &PipelineOptions {
        colour_geometry: ColourGeometryOptions::for_capture_version(version).unwrap(), still_background: true, ..Default::default()
    }).unwrap();
    assert_eq!(p.pose.as_ref().unwrap().colour_tracker_config().unwrap().features.dim_print, version == 5);
    p.pose = Some(Box::new(Trial { m, kept, platter: false, i: 0 }));
    for f in &mut frames {
        let i = f.frame_index;
        f.timestamp_ms = if i < 121 { i * 1000 } else { 12000 + (i-121)*95 };
        let c = f.color.as_mut().unwrap();
        c.timestamp_ms = f.timestamp_ms;
        if i >= 121 && !platter { continue; }
        c.jpeg = None;
        let (w, channels) = (c.image.width as usize, c.image.channels as usize);
        for (j, pixel) in c.image.data.chunks_exact_mut(channels).enumerate() {
            let at = j%w/4 + w - i as usize*3 + j/w/4*w/4;
            let value = (at as u32).wrapping_mul(2654435761).rotate_left(11) % 16;
            pixel.fill(if i <= 7 { value as u8 } else { 0 });
        }
    }
    run(p, &frames)
}

#[test]
fn review_old_capture_keeps_legacy_detector_and_no_print_hold() { assert!(dim_review(false, false, 4).noticed.is_none()); }

fn check_review(kept: bool, platter: bool) {
    let pass = dim_review(kept, platter, 5);
    eprintln!("notice {:?} again {:?} kept {:?} worst {}", pass.noticed, pass.again, pass.kept.iter().map(|k|k.0).collect::<Vec<_>>(), worst(&pass,&printed_box()));
    assert!(pass.noticed.is_some_and(|i| i<=7));
    assert!(pass.again.is_some_and(|i| i >= if kept { 151 } else { 121 }));
    assert_eq!(pass.kept.iter().any(|k| k.0==1), kept);
    assert!(pass.kept.iter().any(|k| k.0>=121));
    assert!(worst(&pass, &printed_box()) < 3.);
}
#[test]
fn review_empty_drops_every_blind_trial_keyframe() { check_review(false,false); }
#[test]
fn review_kept_waits_for_a_return_to_the_prefix() { check_review(true,false); }
#[test]
fn review_platter_releases_without_picture_detail() { check_review(false,true); }
