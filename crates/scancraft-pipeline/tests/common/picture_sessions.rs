//! Simulator truth enters the score only. No turn information is passed to the search.
use scancraft_core::Transform;
use scancraft_driver::{
    mock::{MockDevice, MockMotion, StillThing},
    ScanConfig, TrackingMode, TurntableMode,
};
use scancraft_pipeline::{pipeline_with, ColourGeometryOptions, PassPipeline, PipelineOptions};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

pub fn scene(hand: bool) -> (ScanConfig, MockMotion) {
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

pub fn pipeline(config: &ScanConfig) -> PassPipeline {
    versioned(config, 6)
}

pub fn versioned(config: &ScanConfig, version: u8) -> PassPipeline {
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

pub fn tracker() -> Tracker {
    Tracker::with_config(TrackerConfig {
        fusion_voxel_mm: 0.8,
        ..Default::default()
    })
}

pub fn errors(config: &ScanConfig, motion: &MockMotion, i: u64, pose: Transform) -> (f32, f32) {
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

pub fn session(motion: &MockMotion, count: u64) -> (Tracker, Vec<scancraft_color::RgbKeyframe>) {
    let (cfg, _) = scene(false);
    let mut pipe = pipeline(&cfg);
    let mut map = tracker();
    for i in 1..=count {
        let f = MockDevice::scan_frame(&cfg, motion, i);
        pipe.process(&f, &mut map).unwrap();
    }
    map.flush();
    eprintln!(
        "{count} frames, {} keys, {} pictures",
        map.keyframes().len(),
        pipe.rgb_keyframes().len()
    );
    assert!(map.has_model());
    (map, pipe.rgb_keyframes().to_vec())
}

pub fn resume(
    map: &mut Tracker,
    pictures: &[scancraft_color::RgbKeyframe],
    motion: &MockMotion,
    start: u64,
    refuse: u64,
    expect: bool,
) {
    let (cfg, _) = scene(false);
    let mut pipe = pipeline(&cfg);
    assert!(map.begin_locating());
    pipe.start_locating(map);
    pipe.restore_colour_views(map, pictures);
    let keys = map.keyframes().len();
    let mut proposed = false;
    let mut placed = None;
    let mut worst = (0f32, 0f32);
    for step in 0..refuse + if expect { 16 } else { 0 } {
        let i = start + step;
        let mut f = MockDevice::scan_frame(&cfg, motion, i);
        f.frame_index = step + 1;
        f.timestamp_ms = motion.period_ms * (step + 1);
        f.color.as_mut().unwrap().timestamp_ms = f.timestamp_ms;
        let status = pipe.process(&f, map).unwrap();
        if map.is_locating() {
            // The unprinted vase and a pass without pictures must use
            // Feature's locating context. A printed one must stay in Color.
            assert_eq!(
                map.frame_has_colour_pose(),
                motion.part.printed_deg != 0. && !pictures.is_empty()
            );
            assert_eq!(map.keyframes().len(), keys);
            assert_eq!(status.state, TrackingState::Lost);
            assert!(pipe.rgb_keyframes().is_empty());
            proposed |= status.relocalized;
        } else {
            assert!(step >= refuse, "placed an unknown or ambiguous side at {i}");
            if status.state != TrackingState::Lost {
                let (deg, mm) = errors(&cfg, motion, i, status.current_pose);
                assert!(deg <= 3. && mm <= 15., "wrong at {i}: {deg} deg {mm} mm");
                worst = (worst.0.max(deg), worst.1.max(mm));
                placed.get_or_insert(step);
            }
        }
    }
    eprintln!("from {start} first {placed:?} worst {worst:?} proposed {proposed}");
    if expect {
        assert!(proposed && placed.is_some_and(|step| step >= 3));
    } else {
        assert!(map.is_locating());
    }
}
