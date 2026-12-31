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
    let opts = PipelineOptions {
        colour_geometry: ColourGeometryOptions::for_capture_version(6).unwrap(),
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
    for i in 1..=end {
        let f = MockDevice::scan_frame(&config, &motion, i);
        let status = pipe.process(&f, &mut tracker).unwrap();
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
    for missing in [200, 60] {
        for extra in [0, 8, 16] {
            gap(false, 240 - missing + extra, missing);
        }
    }
}
