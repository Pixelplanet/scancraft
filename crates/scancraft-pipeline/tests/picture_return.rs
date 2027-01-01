//! Simulator tests for Color returns before and after a session boundary.
#[path = "common/picture_sessions.rs"]
mod picture_sessions;

use picture_sessions::*;
use scancraft_core::Transform;
use scancraft_driver::mock::MockDevice;
use scancraft_pipeline::PassPipeline;
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

fn gap(hand: bool, end: u64, missing: u64) {
    let (config, motion) = scene(hand);
    let mut pipe = pipeline(&config);
    let mut tracker = tracker();
    let mut store_ms = vec![];
    let mut ask_ms = vec![];
    for i in 1..=end {
        let f = MockDevice::scan_frame(&config, &motion, i);
        let status = pipe.process(&f, &mut tracker).unwrap();
        if scancraft_core::prof::enabled() {
            store_ms.push(
                scancraft_core::prof::take_report()
                    .iter()
                    .find(|r| r.0 == "color.store_picture")
                    .map_or(0., |r| r.2),
            );
        }
        if status.state != TrackingState::Lost {
            let (deg, mm) = errors(&config, &motion, i, status.current_pose);
            assert!(deg <= 3. && mm <= 15., "prefix {i}: {deg} deg {mm} mm");
        }
    }
    let before = tracker.keyframes().len();
    eprintln!(
        "prefix {end} gap {missing}, keys {before}, lost {} error {:?}",
        tracker.lost_frames(),
        errors(&config, &motion, end, tracker.current_pose)
    );
    assert!(before >= 2);
    // Handheld, the scanner comes back to the beginning after losing sight
    // of the part. On the turntable just leave out the specified pictures.
    if hand {
        for _ in 0..missing {
            tracker.skip_frame_as_lost();
        }
    }
    let mut first = None;
    let mut candidate = false;
    let mut worst = (0f32, 0f32);
    for j in 1..=52 {
        let i = if hand { j } else { end + missing + j };
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        if hand {
            frame.frame_index += end + missing;
            frame.timestamp_ms += (end + missing) * motion.period_ms;
            frame.color.as_mut().unwrap().timestamp_ms = frame.timestamp_ms;
        }
        let status = pipe.process(&frame, &mut tracker).unwrap();
        if scancraft_core::prof::enabled() {
            if let Some(r) = scancraft_core::prof::take_report()
                .iter()
                .find(|r| r.0 == "color.picture_return")
            {
                ask_ms.push(r.2);
            }
        }
        if status.state == TrackingState::Lost {
            candidate |= status.relocalized;
            if first.is_none() {
                assert_eq!(tracker.keyframes().len(), before);
            }
            continue;
        }
        let (deg, mm) = errors(&config, &motion, i, status.current_pose);
        worst = (worst.0.max(deg), worst.1.max(mm));
        assert!(deg <= 3. && mm <= 15., "wrong at {i}: {deg} deg {mm} mm");
        first.get_or_insert(j);
        if j >= first.unwrap() + 6 {
            break;
        }
    }
    if !store_ms.is_empty() {
        store_ms.sort_by(f64::total_cmp);
        eprintln!(
            "store median {:.3} ms, ask ms {ask_ms:.2?}",
            store_ms[store_ms.len() / 2]
        );
    }
    eprintln!("return {first:?}, worst {worst:?}");
    assert!(candidate && first.is_some_and(|j| j * motion.period_ms <= 3000));
}

#[test]
fn handheld_returns_to_a_known_side() {
    gap(true, 34, 100)
}

#[test]
#[ignore = "six long simulator passes"]
fn printed_vase_beside_still_cube() {
    scancraft_core::prof::set_enabled(true);
    for missing in [200, 60] {
        for extra in [0, 8, 16] {
            gap(false, 240 - missing + extra, missing);
        }
    }
    scancraft_core::prof::set_enabled(false);
}

// Compare on the very same inputs, including the first good picture after
// losing the surface. This side of the vase has never been in the index.
fn short_losses(failures: &[u64], gap: std::ops::Range<u64>, end: u64) {
    let (config, mut motion) = scene(false);
    motion.still_things = &[];
    motion.turntable_step_rad = 0.75f32.to_radians();
    let (mut old, mut new) = (versioned(&config, 5), versioned(&config, 6));
    let (mut a, mut b) = (tracker(), tracker());
    let mut missed = 0;
    for i in 1..=end {
        if gap.contains(&i) {
            continue;
        }
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        if failures.contains(&i) {
            frame.depth = None;
        }
        // No depth source produced a cloud. Count the dropped frame in
        // both trackers just as a failed registration would.
        let run = |pipe: &mut PassPipeline, t: &mut Tracker| {
            pipe.process(&frame, t)
                .unwrap_or_else(|| t.skip_frame_as_lost())
        };
        let expected = run(&mut old, &mut a);
        let got = run(&mut new, &mut b);
        assert_eq!(
            (got.state, got.current_pose, got.keyframe),
            (expected.state, expected.current_pose, expected.keyframe),
            "frame {i}"
        );
        assert_eq!(b.lost_frames(), a.lost_frames(), "lost count at {i}");
        assert_eq!(
            b.registration_limit(),
            a.registration_limit(),
            "support at {i}"
        );
        assert_eq!(
            b.last_fit().loss_reason,
            a.last_fit().loss_reason,
            "reason at {i}"
        );
        if expected.state == TrackingState::Lost {
            missed += 1;
        }
        if failures.contains(&(i - 1)) || i == gap.end || i == end {
            assert!(
                matches!(
                    expected.state,
                    TrackingState::Tracking | TrackingState::Slow
                ),
                "v5 failed at {i}"
            );
        }
    }
    assert!(
        missed > 0,
        "the baseline must have had a loss to recover from"
    );
}

#[test]
fn short_loss_at_a_new_side_keeps_the_next_picture() {
    short_losses(&[16], 0..0, 25);
}

#[test]
fn short_losses_three_times_on_the_first_turn() {
    short_losses(&[13, 30, 47], 0..0, 57);
}

#[test]
fn short_loss_across_a_delivery_gap_keeps_the_old_poses() {
    short_losses(&[16], 17..21, 38);
}

#[test]
#[ignore = "first turn and three continuations"]
fn continue_printed_writes_only_at_known_sides() {
    let (_, mut motion) = scene(false);
    motion.still_things = &[];
    let (mut original, pictures) = session(&motion, 137);
    let keys = original.keyframes().to_vec();
    let views = original.picture_views().to_vec();
    resume(&mut original, &pictures, &motion, 121, 0, true);
    for (start, refuse) in [(61, 0), (201, 38)] {
        let mut map = Tracker::from_keyframes(
            TrackerConfig {
                fusion_voxel_mm: 0.8,
                ..Default::default()
            },
            keys.clone(),
        );
        // (A rebuilt tracker keeps the pass's views, as the app's rebuilds do.)
        map.set_picture_views(views.clone());
        resume(&mut map, &pictures, &motion, start, refuse, true);
    }
}

#[test]
fn continue_plain_vase_uses_the_checked_shape_sweep() {
    let (_, mut motion) = scene(false);
    motion.still_things = &[];
    motion.part.printed_deg = 0.;
    let (mut map, pictures) = session(&motion, 15);
    resume(&mut map, &pictures, &motion, 121, 10, false);
    resume(&mut map, &[], &motion, 121, 10, false);
}

#[test]
#[ignore = "first turn with four identical labels"]
fn continue_repeated_labels_stays_locating() {
    let (_, mut motion) = scene(false);
    motion.still_things = &[];
    motion.part.repeats_around_only = true;
    motion.texture_repeat_cells = 9;
    motion.texture_cell_mm = 38. * std::f32::consts::TAU / 36.;
    let (mut map, pictures) = session(&motion, 137);
    resume(&mut map, &pictures, &motion, 121, 16, false);
}

/// At this step the pictures of the second session fall between those of the first at one copy of
/// the label and onto them at another: the better match is the wrong side (review, 2027-01-01).
#[test]
#[ignore = "first turn with four identical labels"]
fn a_repeated_label_seen_from_nearer_by_is_not_taken_for_the_right_one() {
    let (_, mut motion) = scene(false);
    motion.still_things = &[];
    motion.turntable_step_rad = 1.2f32.to_radians();
    motion.part.repeats_around_only = true;
    motion.texture_repeat_cells = 9;
    motion.texture_cell_mm = 38. * std::f32::consts::TAU / 36.;
    let (mut map, pictures) = session(&motion, 175);
    resume(&mut map, &pictures, &motion, 76, 34, false);
}

#[test]
fn continued_colour_keeps_joint_evidence_inside_the_pass_volume() {
    use scancraft_pipeline::{
        pipeline_with, turntable::infer_pass_region, ColourGeometryOptions, PipelineOptions,
    };
    let (config, mut motion) = scene(false);
    motion.still_things = &[];
    let (mut map, pictures) = session(&motion, 36);
    // Stand in for a saved volume. Only use the kept model to measure it.
    let region = infer_pass_region(&map, &Default::default()).expect("volume from first session");
    let options = PipelineOptions {
        turntable_pass_region: Some(region),
        colour_geometry: ColourGeometryOptions::for_capture_version(6).unwrap(),
        leave_out_still: true,
        ..Default::default()
    };
    let mut pipe = pipeline_with(&config, 80., 228., &options).unwrap();
    pipe.force_turntable_no_support(None);
    assert!(map.begin_locating());
    pipe.start_locating(&map);
    pipe.restore_colour_views(&map, &pictures);
    let mut worst = (0f32, 0f32);
    let (mut placed, mut joint, mut fused) = (0, 0, 0);
    for step in 1..=28 {
        let i = step + 3;
        let mut f = MockDevice::scan_frame(&config, &motion, i);
        f.frame_index = step;
        f.timestamp_ms = motion.period_ms * step;
        f.color.as_mut().unwrap().timestamp_ms = f.timestamp_ms;
        let status = pipe.process(&f, &mut map).unwrap();
        if map.is_locating() {
            assert!(status.keyframe.is_none());
            continue;
        }
        assert!(pipe.turntable_object_region().is_some());
        if status.state != TrackingState::Lost {
            let (deg, mm) = errors(&config, &motion, i, status.current_pose);
            worst = (worst.0.max(deg), worst.1.max(mm));
            assert!(deg <= 3. && mm <= 15., "wrong at {i}: {deg} deg {mm} mm");
            placed += 1;
            fused += usize::from(status.keyframe.is_some());
            joint += usize::from(
                map.last_fit()
                    .joint
                    .as_ref()
                    .is_some_and(|fit| fit.colour_support >= 8),
            );
        }
    }
    eprintln!("pass volume: placed {placed}, joint {joint}, stored {fused}, worst {worst:?}");
    assert!(joint >= 20 && fused > 0);
}

/// The picture search keeps views of its own: the texture pictures are chosen, numbered and
/// stored as in version 5, and tracking is what it was.
#[test]
fn texture_pictures_are_those_of_version_five() {
    for hand in [false, true] {
        let (config, motion) = scene(hand);
        let run = |version| {
            let mut pipe = versioned(&config, version);
            let mut map = tracker();
            for i in 1..=48 {
                let f = MockDevice::scan_frame(&config, &motion, i);
                pipe.process(&f, &mut map).unwrap();
            }
            let pictures: Vec<_> = pipe
                .rgb_keyframes()
                .iter()
                .map(|p| (p.id, p.depth_frame_index, p.timestamp_ms, p.sensor_pose, p.jpeg.clone()))
                .collect();
            (map, pictures)
        };
        let (old_map, old) = run(5);
        let (map, new) = run(6);
        assert!(old.len() >= 5);
        assert_eq!(new, old, "handheld {hand}");
        let poses = |t: &Tracker| -> Vec<_> { t.keyframes().iter().map(|k| (k.id, k.pose)).collect() };
        assert_eq!(poses(&map), poses(&old_map), "handheld {hand}");
        assert!(old_map.picture_views().is_empty(), "version 5 keeps no views");
        let views: Vec<u64> = map.picture_views().iter().map(|v| v.frame).collect();
        let keys: Vec<u64> = map.keyframes().iter().map(|k| k.id).collect();
        assert_eq!(views, keys, "one view for each stored frame, handheld {hand}");
    }
}

/// The printed vase from 0 to 205 degrees, one stored frame per picture, and a rebuilt tracker of
/// it (what a reopened or rebuilt pass holds).
fn first_turn() -> &'static (Vec<scancraft_slam::Keyframe>, Vec<scancraft_color::RgbKeyframe>, Vec<std::sync::Arc<scancraft_slam::PictureView>>) {
    static PASS: std::sync::OnceLock<(Vec<scancraft_slam::Keyframe>, Vec<scancraft_color::RgbKeyframe>, Vec<std::sync::Arc<scancraft_slam::PictureView>>)> = std::sync::OnceLock::new();
    PASS.get_or_init(|| {
        let (_, mut motion) = scene(false);
        motion.still_things = &[];
        let (map, pictures) = session(&motion, 137);
        (map.keyframes().to_vec(), pictures, map.picture_views().to_vec())
    })
}

fn kept_pass() -> Tracker {
    let (keys, _, views) = first_turn();
    let mut map = Tracker::from_keyframes(TrackerConfig { fusion_voxel_mm: 0.8, ..Default::default() }, keys.clone());
    map.set_picture_views(views.clone());
    map
}

/// The stored frame of the simulator's picture `i`.
fn frame_of(i: u64) -> u64 {
    first_turn().0[i as usize - 1].id
}

/// A pass whose scan slid: from the 70th frame on (beyond 103 degrees) the poses, and those of the
/// pictures, are half a turn off. The user discards from there on.
fn slid_and_discarded() -> (Tracker, Vec<scancraft_color::RgbKeyframe>) {
    let (config, mut motion) = scene(false);
    motion.still_things = &[];
    let truth = |i| MockDevice::scan_truth(&config, &motion, i);
    // 120 steps of 1.5 degrees, in the pass's frame (that of the first picture).
    let half = truth(1).inverse();
    let half = compose(compose(half, truth(121)), compose(half, truth(1)).inverse());
    let (keys, pictures, views) = first_turn();
    let (from, first_off) = (frame_of(70), pictures.iter().position(|p| p.depth_frame_index >= 70).unwrap());
    let keys = keys.iter().map(|k| {
        let mut data = k.to_data();
        if data.id >= from {
            data.pose = compose(half, data.pose);
        }
        scancraft_slam::Keyframe::from_data(data)
    });
    let mut pictures = pictures.clone();
    for p in &mut pictures[first_off..] {
        p.sensor_pose = compose(half, p.sensor_pose);
        p.camera_pose = compose(half, p.camera_pose);
    }
    let mut map = Tracker::from_keyframes(TrackerConfig { fusion_voxel_mm: 0.8, ..Default::default() }, keys.collect());
    map.set_picture_views(views.clone());
    map.discard_from(from);
    (map, pictures)
}

fn compose(a: Transform, b: Transform) -> Transform {
    Transform::from_rotation_translation(a.rotation * b.rotation, a.transform_point3(b.translation))
}

/// Discarded pictures give no place, the side before them still does, and a restore gives their
/// side back.
#[test]
fn discarded_frames_give_no_place_and_restored_ones_do() {
    let (_, mut motion) = scene(false);
    motion.still_things = &[];
    // At a discarded side: refused, nothing stored.
    let (mut map, pictures) = slid_and_discarded();
    resume(&mut map, &pictures, &motion, 110, 16, false);
    // At a kept one: placed.
    let (mut map, pictures) = slid_and_discarded();
    resume(&mut map, &pictures, &motion, 41, 0, true);
    // Discarded and restored frames (with their right poses): their side is found again.
    let pictures = &first_turn().1;
    let mut map = kept_pass();
    map.discard_from(frame_of(70));
    map.set_discarded_many(&first_turn().0.iter().map(|k| (k.id, false)).collect::<Vec<_>>());
    resume(&mut map, pictures, &motion, 110, 0, true);
}

/// The running search hears of a discard made in a pause, also between its two pictures.
#[test]
fn a_discard_reaches_a_search_that_is_under_way() {
    let (config, mut motion) = scene(false);
    motion.still_things = &[];
    let pictures = &first_turn().1;
    let mut map = kept_pass();
    let mut pipe = pipeline(&config);
    assert!(map.begin_locating());
    pipe.start_locating(&map);
    pipe.restore_colour_views(&map, pictures);
    let feed = |pipe: &mut PassPipeline, map: &mut Tracker, step: u64| {
        let mut f = MockDevice::scan_frame(&config, &motion, 109 + step);
        f.frame_index = step;
        f.timestamp_ms = motion.period_ms * step;
        f.color.as_mut().unwrap().timestamp_ms = f.timestamp_ms;
        pipe.process(&f, map).unwrap()
    };
    let mut step = 1;
    while !feed(&mut pipe, &mut map, step).relocalized {
        assert!(map.is_locating() && step < 10, "no first answer");
        step += 1;
    }
    // A discard elsewhere: no later picture confirms what was concluded before it. (The second
    // one after it is far enough in time to confirm; a new first answer is too fresh for that.)
    map.set_discarded(frame_of(3), true);
    for step in step + 1..=step + 2 {
        let status = feed(&mut pipe, &mut map, step);
        assert!(map.is_locating() && status.keyframe.is_none(), "confirmed by an answer from before the discard");
    }
    // The side the scanner looks at is discarded: nothing places it any more.
    map.discard_from(frame_of(70));
    let keys = map.keyframes().len();
    for step in step + 3..step + 20 {
        let status = feed(&mut pipe, &mut map, step);
        assert!(map.is_locating() && status.state == TrackingState::Lost);
    }
    assert_eq!(map.keyframes().len(), keys);
}

/// A Color pass of version 5 (its texture pictures are all it has, at least 5 degrees apart),
/// continued at a side it holds. Returns the picture it was placed on, if it was.
fn continue_version_five(shape: scancraft_driver::mock::MockShape, scale: f32) -> Option<u64> {
    let (config, mut motion) = scene(false);
    motion.still_things = &[];
    (motion.part.shape, motion.part.scale) = (shape, scale);
    let mut pipe = versioned(&config, 5);
    let mut map = tracker();
    for i in 1..=137 {
        pipe.process(&MockDevice::scan_frame(&config, &motion, i), &mut map).unwrap();
    }
    map.flush();
    let (pictures, keys) = (pipe.rgb_keyframes().to_vec(), map.keyframes().len());
    assert!(map.picture_views().is_empty() && pictures.len() > 10, "{} pictures", pictures.len());

    let mut pipe = pipeline(&config);
    assert!(map.begin_locating());
    pipe.start_locating(&map);
    pipe.restore_colour_views(&map, &pictures);
    let mut placed = None;
    for step in 0..40 {
        let mut frame = MockDevice::scan_frame(&config, &motion, 61 + step);
        (frame.frame_index, frame.timestamp_ms) = (step + 1, motion.period_ms * (step + 1));
        frame.color.as_mut().unwrap().timestamp_ms = frame.timestamp_ms;
        let status = pipe.process(&frame, &mut map).unwrap();
        if map.is_locating() {
            assert!(status.pictures_unusable, "the screen says what to do");
            assert_eq!(map.keyframes().len(), keys);
            assert!(!map.frame_has_colour_pose(), "the shape decides, with its checks");
        } else if status.state != TrackingState::Lost {
            let (deg, mm) = errors(&config, &motion, 61 + step, status.current_pose);
            assert!(deg <= 3. && mm <= 15., "wrong at {step}: {deg} deg {mm} mm");
            assert!(!status.pictures_unusable);
            placed.get_or_insert(step);
        }
    }
    eprintln!("{shape:?}: placed on {placed:?}");
    assert_eq!(map.is_locating(), placed.is_none());
    placed
}

#[test]
fn a_version_five_pass_continues_by_shape_or_not_at_all() {
    use scancraft_driver::mock::MockShape;
    // (The wedge is wider than the vase: smaller, so that the camera sees around it from here.)
    assert!(continue_version_five(MockShape::Wedge { yaw_deg: 0 }, 0.6).is_some(), "a part with shape is found");
    assert_eq!(continue_version_five(MockShape::Vase, 1.0), None, "a round part is not");
}

/// From farther away (the simulator's own distance) the version 5 rule takes a picture every 12 mm
/// of the camera's way, about 2.5 degrees here and there: an older pass whose pictures can answer.
/// Their views are made when the pass is continued, each following the frame it was taken at.
#[test]
fn an_older_pass_searches_views_made_from_its_texture_pictures() {
    let (config, mut motion) = scene(false);
    motion.still_things = &[];
    motion.camera_distance_mm = None;
    let build = |version| {
        let opts = scancraft_pipeline::PipelineOptions {
            colour_geometry: scancraft_pipeline::ColourGeometryOptions::for_capture_version(version).unwrap(),
            ..Default::default()
        };
        scancraft_pipeline::pipeline_with(&config, 250., 500., &opts).unwrap()
    };
    let mut pipe = build(5);
    let mut map = tracker();
    for i in 1..=110 {
        pipe.process(&MockDevice::scan_frame(&config, &motion, i), &mut map).unwrap();
    }
    map.flush();
    let keys: Vec<_> = map.keyframes().iter().map(|k| k.to_data()).collect();
    let pictures = pipe.rgb_keyframes().to_vec();
    assert_eq!(keys.len(), 110);

    // Continues at `start`; returns whether it was placed. What is placed is right.
    let continued = |map: &mut Tracker, pictures: &[scancraft_color::RgbKeyframe], start: u64, count: u64| -> bool {
        let mut pipe = build(6);
        assert!(map.begin_locating());
        pipe.start_locating(map);
        pipe.restore_colour_views(map, pictures);
        let stored = map.keyframes().len();
        let mut placed = false;
        for step in 0..count {
            let mut frame = MockDevice::scan_frame(&config, &motion, start + step);
            (frame.frame_index, frame.timestamp_ms) = (step + 1, motion.period_ms * (step + 1));
            frame.color.as_mut().unwrap().timestamp_ms = frame.timestamp_ms;
            let status = pipe.process(&frame, map).unwrap();
            if map.is_locating() {
                assert!(!status.pictures_unusable);
                assert_eq!(map.keyframes().len(), stored);
            } else if status.state != TrackingState::Lost {
                let (deg, mm) = errors(&config, &motion, start + step, status.current_pose);
                assert!(deg <= 3. && mm <= 15., "wrong at {}: {deg} deg {mm} mm", start + step);
                placed = true;
            }
        }
        placed
    };
    let rebuilt = |keys: &[scancraft_slam::KeyframeData]| {
        Tracker::from_keyframes(TrackerConfig { fusion_voxel_mm: 0.8, ..Default::default() }, keys.iter().cloned().map(scancraft_slam::Keyframe::from_data).collect())
    };
    // The round vase: only the pictures can tell where it is.
    assert!(continued(&mut rebuilt(&keys), &pictures, 40, 30), "a side its pictures cover");

    // As in `slid_and_discarded`: from the 70th frame on the poses, and those of the pictures, are
    // half a turn off, and the user discarded from there. Those pictures place nothing.
    let truth = |i| MockDevice::scan_truth(&config, &motion, i);
    let half = truth(1).inverse();
    let half = compose(compose(half, truth(121)), compose(half, truth(1)).inverse());
    let (mut slid, mut moved) = (keys.clone(), pictures.clone());
    for k in &mut slid[69..] {
        k.pose = compose(half, k.pose);
    }
    for p in moved.iter_mut().filter(|p| p.depth_frame_index >= 70) {
        p.sensor_pose = compose(half, p.sensor_pose);
        p.camera_pose = compose(half, p.camera_pose);
    }
    for (start, count, expect) in [(40, 30, true), (75, 36, false)] {
        let mut map = rebuilt(&slid);
        map.discard_from(map.keyframes()[69].id);
        assert_eq!(continued(&mut map, &moved, start, count), expect, "from {start}");
    }
}

#[test]
fn a_capture_seeded_from_other_passes_is_not_told_its_pictures_cannot_say() {
    let (config, mut motion) = scene(false);
    motion.still_things = &[];
    let (pass, _) = session(&motion, 15);
    let points: Vec<_> = pass.fused_points().iter().map(|p| (p.position.into(), p.normal.into())).collect();
    let views: Vec<_> = pass.keyframes().iter().map(|k| scancraft_slam::SeedView { pose: k.pose, imu: None, centroid: k.centroid() }).collect();
    let mut map = tracker();
    assert!(map.seed_model(&points, &views));
    let mut pipe = pipeline(&config);
    pipe.start_locating(&map);
    let status = pipe.process(&MockDevice::scan_frame(&config, &motion, 121), &mut map).unwrap();
    assert!(status.locating && !status.pictures_unusable);
}

/// A Color pass of the desk scene, continued with the scanner `farther_mm` farther away than it
/// stood: the pictures answer only near where they were taken, so after a while the shape is
/// asked too. Returns the picture the pass was placed on, if it was.
fn continue_moved(hand: bool, farther_mm: f32, count: u64) -> Option<u64> {
    use scancraft_driver::{mock::MockMotion, ScanConfig};
    let config = ScanConfig {
        tracking: scancraft_driver::TrackingMode::Color,
        turntable_mode: if hand { scancraft_driver::TurntableMode::HandheldFreeform } else { scancraft_driver::TurntableMode::TurntableContinuous },
        ..Default::default()
    };
    let first = MockMotion::default();
    let second = MockMotion { camera_distance_mm: Some(if hand { 280. } else { 330. } + farther_mm), ..first };
    let build = || {
        let opts = scancraft_pipeline::PipelineOptions {
            colour_geometry: scancraft_pipeline::ColourGeometryOptions::for_capture_version(6).unwrap(),
            ..Default::default()
        };
        scancraft_pipeline::pipeline_with(&config, 150., 600., &opts).unwrap()
    };
    let mut pipe = build();
    let mut map = tracker();
    for i in 1..=200 {
        pipe.process(&MockDevice::scan_frame(&config, &first, i), &mut map).unwrap();
    }
    map.flush();
    let pictures = pipe.rgb_keyframes().to_vec();
    assert!(map.picture_views().len() > 10);
    let base = MockDevice::scan_truth(&config, &first, 1).inverse();

    let mut pipe = build();
    assert!(map.begin_locating());
    pipe.start_locating(&map);
    pipe.restore_colour_views(&map, &pictures);
    let mut placed = None;
    for step in 0..count {
        let mut frame = MockDevice::scan_frame(&config, &second, 30 + step);
        (frame.frame_index, frame.timestamp_ms) = (step + 1, second.period_ms * (step + 1));
        frame.color.as_mut().unwrap().timestamp_ms = frame.timestamp_ms;
        let status = pipe.process(&frame, &mut map).unwrap();
        if !map.is_locating() && status.state != TrackingState::Lost {
            let at = MockDevice::scan_truth(&config, &second, 30 + step);
            let deg = status.current_pose.rotation.angle_between(base.rotation * at.rotation).to_degrees();
            let mm = status.current_pose.translation.distance(base.transform_point3(at.translation));
            assert!(deg <= 3. && mm <= 15., "wrong at {step}: {deg} deg {mm} mm");
            placed.get_or_insert(step);
        }
    }
    eprintln!("hand {hand}, {farther_mm} mm farther: placed on {placed:?}");
    placed
}

#[test]
fn a_continued_pass_is_found_by_a_scanner_that_was_moved() {
    for hand in [false, true] {
        assert!(continue_moved(hand, 15., 90).is_some(), "hand {hand}");
    }
}

/// One successful Continue of a sparse version 5 pass leaves a few views that are neighbours. Its
/// other sides, which have none near, are still found by their shape (join review, 2027-01-01).
#[test]
fn a_continued_sparse_pass_stays_continuable_at_its_other_sides() {
    let (config, mut motion) = scene(false);
    motion.still_things = &[];
    (motion.part.shape, motion.part.scale) = (scancraft_driver::mock::MockShape::Wedge { yaw_deg: 0 }, 0.6);
    let mut pipe = versioned(&config, 5);
    let mut map = tracker();
    for i in 1..=137 {
        pipe.process(&MockDevice::scan_frame(&config, &motion, i), &mut map).unwrap();
    }
    map.flush();
    let pictures = pipe.rgb_keyframes().to_vec();
    let continued = |map: &mut Tracker, start: u64, count: u64| {
        let mut pipe = pipeline(&config);
        assert!(map.begin_locating());
        pipe.start_locating(map);
        pipe.restore_colour_views(map, &pictures);
        let mut placed = None;
        for step in 0..count {
            let mut frame = MockDevice::scan_frame(&config, &motion, start + step);
            (frame.frame_index, frame.timestamp_ms) = (step + 1, motion.period_ms * (step + 1));
            frame.color.as_mut().unwrap().timestamp_ms = frame.timestamp_ms;
            let status = pipe.process(&frame, map).unwrap();
            if !map.is_locating() && status.state != TrackingState::Lost {
                let (deg, mm) = errors(&config, &motion, start + step, status.current_pose);
                assert!(deg <= 3. && mm <= 15., "wrong at {step} from {start}: {deg} deg {mm} mm");
                placed.get_or_insert(step);
            }
        }
        eprintln!("from {start}: placed on {placed:?}");
        placed
    };
    assert!(continued(&mut map, 61, 20).is_some());
    assert!(!map.picture_views().is_empty());
    assert!(continued(&mut map, 110, 70).is_some(), "another side");
}

/// Long after the shape has joined the silent pictures, a round part at a side never seen, or one
/// whose labels repeat, is still not placed: the shape sweep's own checks refuse it.
#[test]
fn a_round_part_stays_refused_when_the_shape_is_asked_too() {
    let (config, mut motion) = scene(false);
    motion.still_things = &[];
    let refused = |motion: &scancraft_driver::mock::MockMotion, first: u64, count: u64| {
        let (mut map, pictures) = session(motion, first);
        let mut pipe = pipeline(&config);
        assert!(map.begin_locating());
        pipe.start_locating(&map);
        pipe.restore_colour_views(&map, &pictures);
        let keys = map.keyframes().len();
        for step in 0..count {
            let mut frame = MockDevice::scan_frame(&config, motion, 121 + step);
            (frame.frame_index, frame.timestamp_ms) = (step + 1, motion.period_ms * (step + 1));
            frame.color.as_mut().unwrap().timestamp_ms = frame.timestamp_ms;
            let status = pipe.process(&frame, &mut map).unwrap();
            assert!(map.is_locating(), "placed on picture {step}");
            // The pictures of this printed part can still answer at a side it holds.
            assert!(!status.sides_alike, "told that it cannot be continued, picture {step}");
        }
        assert_eq!(map.keyframes().len(), keys);
    };
    // Half a turn on from a first session of 20 degrees, and on for 130 more.
    refused(&motion, 15, 90);
    motion.part.repeats_around_only = true;
    motion.texture_repeat_cells = 9;
    motion.texture_cell_mm = 38. * std::f32::consts::TAU / 36.;
    refused(&motion, 137, 70);
}

/// A continued pass inside its turntable volume tracks a healthy scene as the first session did:
/// where a frame has no colour matches and its shape holds the turn, the joint fit has nothing to
/// add, and it used to follow or drop such frames (join review, 2027-01-01).
#[test]
fn a_continued_pass_in_its_volume_keeps_the_frames_without_colour_matches() {
    use scancraft_driver::{mock::MockMotion, ScanConfig};
    let config = ScanConfig { tracking: scancraft_driver::TrackingMode::Color, turntable_mode: scancraft_driver::TurntableMode::TurntableContinuous, ..Default::default() };
    let motion = MockMotion::default();
    let mut options = scancraft_pipeline::PipelineOptions { colour_geometry: scancraft_pipeline::ColourGeometryOptions::for_capture_version(6).unwrap(), ..Default::default() };
    let build = |options: &_| scancraft_pipeline::pipeline_with(&config, 250., 500., options).unwrap();
    let mut pipe = build(&options);
    let mut map = tracker();
    for i in 1..=300 {
        pipe.process(&MockDevice::scan_frame(&config, &motion, i), &mut map).unwrap();
    }
    map.flush();
    let pictures = pipe.rgb_keyframes().to_vec();
    options.turntable_pass_region = pipe.turntable_object_region();
    assert!(options.turntable_pass_region.is_some());
    let mut pipe = build(&options);
    assert!(map.begin_locating());
    pipe.start_locating(&map);
    pipe.restore_colour_views(&map, &pictures);
    let base = MockDevice::scan_truth(&config, &motion, 1).inverse();
    let (mut stored, mut lost) = (0, 0);
    for step in 0..150u64 {
        let mut frame = MockDevice::scan_frame(&config, &motion, 301 + step);
        (frame.frame_index, frame.timestamp_ms) = (step + 1, motion.period_ms * (step + 1));
        frame.color.as_mut().unwrap().timestamp_ms = frame.timestamp_ms;
        let status = pipe.process(&frame, &mut map).unwrap();
        if map.is_locating() {
            continue;
        }
        if status.state == TrackingState::Lost {
            lost += 1;
        } else if status.keyframe.is_some() {
            let at = MockDevice::scan_truth(&config, &motion, 301 + step);
            let mm = status.current_pose.translation.distance(base.transform_point3(at.translation));
            assert!(mm <= 6., "wrong at {step}: {mm} mm");
            stored += 1;
        }
    }
    eprintln!("stored {stored}, lost {lost}");
    assert!(lost == 0 && stored >= 145, "stored {stored}, lost {lost}");
}
