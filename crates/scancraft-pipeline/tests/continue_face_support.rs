//! A face of the part must not be taken for the turntable (2026-12-31).
//!
//! The part is the simulator's [`MockShape::Wedge`]: a wide block with a sloped flat top and a knob
//! on it. With the black platter nothing of the turntable is seen. A pass is stopped after a short
//! first session and continued.

use glam::Vec3;
use scancraft_core::Transform;
use scancraft_driver::mock::{MockDevice, MockMotion, MockPart, MockShape};
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{PassPipeline, PipelineOptions, TurntableRegion};
use scancraft_slam::{Keyframe, Tracker, TrackerConfig, TrackingState};

/// Frames of the first session: 40 degrees of turn.
const FIRST: u64 = 34;
const TOTAL: u64 = 110;

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

fn config() -> ScanConfig {
    ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, tracking: TrackingMode::Feature, color_texture: false, ..ScanConfig::default() }
}

fn tracker_config() -> TrackerConfig {
    TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() }
}

/// The wedge turned by `yaw_deg`, on a platter that gives no depth.
fn wedge(yaw_deg: i16) -> MockMotion {
    MockMotion {
        smooth_textured_vase: true,
        part: MockPart { shape: MockShape::Wedge { yaw_deg }, ..Default::default() },
        dark_platter: true,
        spin_cue_only_on_object: true,
        ..MockMotion::default()
    }
}

/// The platter's normal in the sensor frame when the scanner looks down by `elevation` degrees.
fn platter_normal(elevation: f32) -> Vec3 {
    let (sin, cos) = elevation.to_radians().sin_cos();
    Vec3::new(0.0, -sin, cos)
}

struct Session {
    pipeline: PassPipeline,
    tracker: Tracker,
    /// Truth and pose of the first tracked frame: errors are relative to it.
    origin: Option<(Transform, Transform)>,
}

#[derive(Default, Debug)]
struct Seen {
    /// Frames lost before the first tracked one and after it.
    lost_before: usize,
    lost_after: Vec<u64>,
    tracked: usize,
    max_rot_deg: f32,
    max_trans_mm: f32,
    /// Every different region the filter used (sensor frame).
    regions: Vec<TurntableRegion>,
}

impl Session {
    fn first() -> Self {
        Self { pipeline: scancraft_pipeline::pipeline_for(&config(), 250.0, 500.0).unwrap(), tracker: Tracker::with_config(tracker_config()), origin: None }
    }

    /// Continue Pass, as the app does it: the stored frames, and the region only if one was measured.
    fn continued(&self) -> Self {
        let stored = self.tracker.keyframes().iter().map(|k| Keyframe::from_data(k.to_data())).collect();
        let mut tracker = Tracker::from_keyframes(tracker_config(), stored);
        assert!(tracker.begin_locating());
        let options = PipelineOptions { turntable_pass_region: self.pipeline.turntable_object_region(), ..Default::default() };
        let mut pipeline = scancraft_pipeline::pipeline_with(&config(), 250.0, 500.0, &options).unwrap();
        pipeline.start_locating(&tracker);
        Self { pipeline, tracker, origin: self.origin }
    }

    fn run(&mut self, motion: &MockMotion, frames: std::ops::RangeInclusive<u64>) -> Seen {
        let start = *frames.start();
        let mut seen = Seen::default();
        for i in frames {
            let mut frame = MockDevice::scan_frame(&config(), motion, i);
            frame.frame_index = i - start + 1;
            frame.timestamp_ms = (i - start + 1) * motion.period_ms;
            let status = self.pipeline.process(&frame, &mut self.tracker);
            if let Some(r) = self.pipeline.turntable_region() {
                if seen.regions.last() != Some(&r) {
                    seen.regions.push(r);
                }
            }
            match status.filter(|s| s.state != TrackingState::Lost) {
                Some(s) => {
                    seen.tracked += 1;
                    let truth = MockDevice::scan_truth(&config(), motion, i);
                    let (truth0, pose0) = *self.origin.get_or_insert((truth, s.current_pose));
                    let want = compose(&truth0.inverse(), &truth);
                    let got = compose(&pose0.inverse(), &s.current_pose);
                    seen.max_rot_deg = seen.max_rot_deg.max(want.rotation.angle_between(got.rotation).to_degrees());
                    seen.max_trans_mm = seen.max_trans_mm.max(want.translation.distance(got.translation));
                }
                None if seen.tracked == 0 => seen.lost_before += 1,
                None => seen.lost_after.push(i),
            }
        }
        seen
    }
}

/// A first session and its continuation, both with `motion`.
fn split(first: &MockMotion, second: &MockMotion) -> (Seen, Seen) {
    let mut session = Session::first();
    let a = session.run(first, 1..=FIRST);
    let b = session.continued().run(second, FIRST + 1..=TOTAL);
    (a, b)
}

fn assert_only_platter(name: &str, seen: &Seen, elevation: f32) {
    for r in &seen.regions {
        let tilt = r.normal.angle_between(platter_normal(elevation)).to_degrees();
        assert!(tilt < 5.0, "{name}: a region {tilt:.0} degrees off the platter: {r:?}");
    }
}

/// The continued session takes no region from the sloped face, places its pictures as the unsplit
/// pass does and does not drift. One picture confirms the place.
fn continued_without_a_platter(yaw: i16) {
    let motion = wedge(yaw);
    let unsplit = Session::first().run(&motion, 1..=TOTAL);
    assert_eq!((unsplit.lost_before, unsplit.lost_after.len()), (0, 0), "yaw {yaw}: unsplit {unsplit:?}");
    assert!(unsplit.regions.is_empty(), "yaw {yaw}: unsplit {:?}", unsplit.regions);
    let (first, second) = split(&motion, &motion);
    assert!(first.regions.is_empty(), "yaw {yaw}: first session {:?}", first.regions);
    eprintln!("yaw {yaw}: continued lost {} + {}, {:.1} deg / {:.1} mm, regions {}", second.lost_before, second.lost_after.len(), second.max_rot_deg, second.max_trans_mm, second.regions.len());
    assert!(second.regions.is_empty(), "yaw {yaw}: {:?}", second.regions);
    assert!(second.lost_before <= 1 && second.lost_after.is_empty(), "yaw {yaw}: lost {} + {:?}", second.lost_before, second.lost_after);
    assert!(second.max_rot_deg < 3.0 && second.max_trans_mm < 8.0, "yaw {yaw}: {second:?}");
}

/// On the base of 2026-12-31 the face was taken after the place was found: 28 degrees of drift.
#[test]
fn a_face_is_not_taken_when_the_place_is_found() {
    continued_without_a_platter(200);
}

/// ... and here before it was: the face cut the frames that look for the place. At this angle the
/// wedge looks too much alike to be found again at all, so the measure is a session that never crops.
#[test]
fn a_face_does_not_cut_the_frames_that_look_for_the_place() {
    let motion = wedge(225);
    let mut session = Session::first();
    session.run(&motion, 1..=FIRST);
    let mut continued = session.continued();
    let stored = session.tracker.keyframes().iter().map(|k| Keyframe::from_data(k.to_data())).collect();
    let mut tracker = Tracker::from_keyframes(tracker_config(), stored);
    assert!(tracker.begin_locating());
    let mut options = PipelineOptions::default();
    options.turntable.force_no_support = true;
    let mut pipeline = scancraft_pipeline::pipeline_with(&config(), 250.0, 500.0, &options).unwrap();
    pipeline.start_locating(&tracker);
    let whole = Session { pipeline, tracker, origin: session.origin }.run(&motion, FIRST + 1..=TOTAL);
    let second = continued.run(&motion, FIRST + 1..=TOTAL);
    assert!(second.regions.is_empty(), "{:?}", second.regions);
    assert_eq!((second.lost_before, second.lost_after), (whole.lost_before, whole.lost_after));
}

/// A capture from before the check replays as it ran: a face of the part is taken for the turntable,
/// in the first session and in the continued one.
#[test]
fn a_capture_from_before_the_check_still_takes_any_support() {
    let motion = wedge(90);
    let taken = |trust_any_support: bool| {
        let mut options = PipelineOptions::default();
        options.turntable.trust_any_support = trust_any_support;
        let mut session = Session::first();
        session.pipeline = scancraft_pipeline::pipeline_with(&config(), 250.0, 500.0, &options).unwrap();
        session.run(&motion, 1..=FIRST).regions.len()
    };
    assert_eq!(taken(false), 0);
    assert!(taken(true) > 0);
}

/// A first session searches too, and takes no face either: the part's sides hang below it.
#[test]
fn a_first_session_takes_no_face_of_the_part() {
    for yaw in [0, 20, 90, 330] {
        let seen = Session::first().run(&wedge(yaw), 1..=TOTAL);
        assert!(seen.regions.is_empty(), "yaw {yaw}: {:?}", seen.regions);
        assert!(seen.lost_before == 0 && seen.lost_after.is_empty() && seen.max_rot_deg < 3.0, "yaw {yaw}: {seen:?}");
    }
}

/// The platter comes into view in the second session: it is found, used once the place is found and
/// costs the part nothing.
#[test]
fn a_platter_seen_only_in_the_second_session_is_used() {
    let elevation = 30.0;
    for yaw in [180, 200] {
        let first = MockMotion { camera_elevation_deg: Some(elevation), ..wedge(yaw) };
        let second = MockMotion { dark_platter: false, ..first };
        let mut session = Session::first();
        let a = session.run(&first, 1..=FIRST);
        let mut continued = session.continued();
        let b = continued.run(&second, FIRST + 1..=TOTAL);
        assert!(a.regions.is_empty(), "yaw {yaw}: first session {:?}", a.regions);
        eprintln!("yaw {yaw}: continued lost {} + {}, {:.1} deg / {:.1} mm, region {:?}", b.lost_before, b.lost_after.len(), b.max_rot_deg, b.max_trans_mm, b.regions.last());
        assert!(continued.pipeline.turntable_object_region().is_some(), "yaw {yaw}: the platter is not used");
        assert_only_platter("second session", &b, elevation);
        // The platter has no stickers and the part is smooth: a few degrees of creep are the tracker's.
        assert!(b.tracked >= 70 && b.max_rot_deg < 8.0, "yaw {yaw}: {b:?}");
    }
}

/// A platter under a steep camera, seen in both sessions: the three things of the usual scene.
#[test]
fn a_steeply_seen_platter_is_accepted_in_both_sessions() {
    let elevation = 45.0;
    let motion = MockMotion { camera_elevation_deg: Some(elevation), ..MockMotion::default() };
    let mut session = Session::first();
    let a = session.run(&motion, 1..=FIRST);
    let first = session.pipeline.turntable_object_region().expect("first session finds the platter");
    let mut continued = session.continued();
    let b = continued.run(&motion, FIRST + 1..=TOTAL);
    eprintln!("first lost {}, continued lost {} + {}, {:.1} deg / {:.1} mm, regions {:?}", a.lost_after.len(), b.lost_before, b.lost_after.len(), b.max_rot_deg, b.max_trans_mm, b.regions.last());
    let second = continued.pipeline.turntable_object_region().expect("continued session has the platter");
    assert!(first.height_of(second.center).abs() < 2.5, "{first:?} {second:?}");
    assert_only_platter("first session", &a, elevation);
    assert_only_platter("second session", &b, elevation);
    assert!(b.lost_before <= 1 && b.lost_after.is_empty() && b.max_rot_deg < 3.0, "{b:?}");
}

/// The scanner was moved 90 mm back between the sessions: the platter no longer stands where the
/// pass's views saw their part, and it still has to be found (review, 2026-12-31).
#[test]
fn a_moved_scanner_still_finds_the_pass() {
    let first = MockMotion::default();
    let second = MockMotion { camera_distance_mm: Some(420.0), ..first };
    let (_, b) = split(&first, &second);
    assert!(b.tracked >= 70 && b.lost_after.is_empty() && b.max_rot_deg < 3.0 && b.max_trans_mm < 8.0, "{b:?}");
}

/// The first session of a box part takes the desk, 8 mm under the turntable top, for the support,
/// so most of what the pass stores is turntable top. The top found by the continued session has
/// that in its plane and is not sure before the place is; it still has to take the first turn, or
/// nothing is placed (join review, 2027-01-01). Also with the scanner 30 mm farther.
#[test]
fn a_turntable_top_the_first_session_stored_does_not_keep_the_pass_from_being_found() {
    let first = MockMotion { smooth_textured_vase: true, part: MockPart { shape: MockShape::Box, ..Default::default() }, ..MockMotion::default() };
    for farther_mm in [0.0, 30.0] {
        let second = MockMotion { camera_distance_mm: (farther_mm != 0.0).then_some(330.0 + farther_mm), ..first };
        let mut session = Session::first();
        session.run(&first, 1..=FIRST);
        let mut continued = session.continued();
        // Up to frame 68: later the box alone, continued or not, loses the turn.
        let b = continued.run(&second, FIRST + 1..=68);
        assert!(b.tracked >= 28, "{farther_mm} mm farther: {b:?}");
        assert!(b.max_rot_deg < 3.0 && b.max_trans_mm < 8.0, "{farther_mm} mm farther: {b:?}");
    }
}
