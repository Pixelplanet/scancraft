//! Simulator truth enters the score only. No turn information is passed to the search.
use scancraft_core::Transform;
use scancraft_driver::{
    mock::{MockDevice, MockMotion, StillThing},
    ScanConfig, TrackingMode, TurntableMode,
};
use scancraft_pipeline::{pipeline_with, ColourGeometryOptions, PassPipeline, PipelineOptions};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

fn scene(hand: bool) -> (ScanConfig, MockMotion) {
    let config = ScanConfig {
        tracking: TrackingMode::Color,
        turntable_mode: if hand {
            TurntableMode::HandheldFreeform
        } else {
            TurntableMode::TurntableContinuous
        },
        ..Default::default()
    };
    let motion = MockMotion {
        orbit_step_rad: 0.6f32.to_radians(),
        turntable_step_rad: 1.5f32.to_radians(),
        smooth_textured_vase: true,
        spin_cue_only_on_object: true,
        texture_cell_mm: 7.,
        texture_contrast: 1.,
        camera_distance_mm: Some(if hand { 280. } else { 150. }),
        dark_platter: true,
        still_things: &[StillThing::Block {
            centre: [65., -15., 26.],
            half: [14.; 3],
            yaw_deg: 13.,
        }],
        ..Default::default()
    };
    (config, motion)
}

fn pipeline(config: &ScanConfig) -> PassPipeline {
    versioned(config, 6)
}

fn versioned(config: &ScanConfig, version: u8) -> PassPipeline {
    let opts = PipelineOptions {
        colour_geometry: ColourGeometryOptions::for_capture_version(version).unwrap(),
        leave_out_still: true,
        ..Default::default()
    };
    let mut pipe = pipeline_with(
        config,
        80.,
        if config.turntable_mode.is_turntable() {
            228.
        } else {
            500.
        },
        &opts,
    )
    .unwrap();
    if config.turntable_mode.is_turntable() {
        pipe.force_turntable_no_support(None);
    }
    pipe
}

fn tracker() -> Tracker {
    Tracker::with_config(TrackerConfig {
        fusion_voxel_mm: 0.8,
        ..Default::default()
    })
}

fn errors(config: &ScanConfig, motion: &MockMotion, i: u64, pose: Transform) -> (f32, f32) {
    let base = MockDevice::scan_truth(config, motion, 1);
    let at = MockDevice::scan_truth(config, motion, i);
    let truth = base.inverse();
    (
        pose.rotation
            .angle_between(truth.rotation * at.rotation)
            .to_degrees(),
        pose.translation
            .distance(truth.transform_point3(at.translation)),
    )
}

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
