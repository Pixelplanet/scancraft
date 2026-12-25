//! What the tracker is told by the pipeline and the app, on simulated passes.
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{pipeline_for, PassPipeline};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState, TrackingStatus};

/// The simulator's frame number `shown` at a device time.
fn see(pipeline: &mut PassPipeline, tracker: &mut Tracker, config: &ScanConfig, motion: &MockMotion, shown: u64, ms: u64) -> Option<TrackingStatus> {
    let mut frame = MockDevice::scan_frame(config, motion, shown);
    (frame.frame_index, frame.timestamp_ms) = (ms / 66, ms);
    pipeline.process(&frame, tracker)
}

/// The platter (15 degrees a second) is stopped with the capture and started again with it. The
/// scanner's clock runs on, so the tracker has to be told.
#[test]
fn a_platter_stopped_for_a_pause_goes_on_where_it_was() {
    let config = ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
    let motion = MockMotion { turntable_step_rad: 1f32.to_radians(), ..MockMotion::default() };
    let mut pipeline = pipeline_for(&config, 150.0, 450.0).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
    let mut last = None;
    for i in 1..=60 {
        last = see(&mut pipeline, &mut tracker, &config, &motion, i, 66 * i);
    }
    let last = last.expect("a frame with depth");
    assert_ne!(last.state, TrackingState::Lost);
    tracker.note_pause();
    let back = (61..=66).find_map(|i| see(&mut pipeline, &mut tracker, &config, &motion, i, 66 * i + 12_000).filter(|s| s.state != TrackingState::Lost).map(|s| (i, s)));
    let (i, status) = back.unwrap_or_else(|| panic!("lost: {:?}", tracker.last_fit().loss_reason));
    let turned = last.current_pose.rotation.angle_between(status.current_pose.rotation).to_degrees();
    assert!((turned - (i - 60) as f32).abs() < 1.5, "{turned} degrees in {} frames", i - 60);
}

/// The platter was turned back by hand during the pause. The pass has not seen every side, so it may
/// stay lost, but it must not go on where the part only looks alike.
#[test]
fn a_platter_turned_back_during_a_pause_is_not_placed_wrongly() {
    let config = ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
    let motion = MockMotion { turntable_step_rad: 2f32.to_radians(), ..MockMotion::default() };
    let mut pipeline = pipeline_for(&config, 150.0, 450.0).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
    let mut known = Vec::new();
    for i in 0..=70 {
        known.push(see(&mut pipeline, &mut tracker, &config, &motion, i, 132 * (i + 1)).map(|s| s.current_pose.rotation));
    }
    tracker.note_pause();
    for i in 0..6 {
        let status = see(&mut pipeline, &mut tracker, &config, &motion, 40 + i, 132 * (72 + i) + 5000);
        let Some(status) = status.filter(|s| s.state != TrackingState::Lost) else {
            continue;
        };
        let off = known[40 + i as usize].unwrap().angle_between(status.current_pose.rotation).to_degrees();
        assert!(off < 3., "frame {i}: {off} degrees off");
    }
}

/// Without its markers a marker pass waits for them; the geometry must not place it.
#[test]
fn the_tracker_knows_what_places_the_frames() {
    let motion = MockMotion::default();
    for (light, tracking, external) in [
        (LightSource::FullFieldHd, TrackingMode::Feature, false),
        (LightSource::FullFieldHd, TrackingMode::Color, false),
        (LightSource::FullFieldHd, TrackingMode::Marker, true),
        (LightSource::CrossLines, TrackingMode::Marker, true),
    ] {
        let config = ScanConfig { light, tracking, ..ScanConfig::default() };
        let mut pipeline = pipeline_for(&config, 150.0, 450.0).unwrap();
        let mut tracker = Tracker::new();
        for i in 1..=2 {
            see(&mut pipeline, &mut tracker, &config, &motion, i, 66 * i);
        }
        assert_eq!(tracker.external_tracking(), external, "{light:?} {tracking:?}");
    }
}
