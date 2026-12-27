//! Which laser planes a pipeline gets for each tracking mode (review F1, 2026-12-27): a
//! dot-tracked Cross Lines pass (Feature / Color) never calibrates on its own — without stored
//! planes it gives no line points and the app says to scan once with Marker tracking first. A
//! Marker pass keeps the live choice (calibrated from markers), and an explicit choice (a
//! replay's) is honoured whatever the tracking.
//!
//! One test in this file: it sets `LOCALAPPDATA` / `XDG_DATA_HOME`, which are process-wide.

use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
use scancraft_laser::PlanesOrigin;
use scancraft_pipeline::{pipeline_for, pipeline_with, LaserPlanesChoice, PipelineOptions};
use scancraft_slam::Tracker;

fn config(tracking: TrackingMode) -> ScanConfig {
    ScanConfig { light: LightSource::CrossLines, tracking, color_texture: false, ..ScanConfig::default() }
}

/// The origin the depth source reports after one simulated frame.
fn origin_after_one_frame(config: &ScanConfig, options: &PipelineOptions) -> PlanesOrigin {
    let mut pipeline = pipeline_with(config, 250.0, 500.0, options).expect("a Cross Lines pipeline");
    let mut tracker = Tracker::new();
    let frame = MockDevice::scan_frame(config, &MockMotion::default(), 1);
    let _ = pipeline.process(&frame, &mut tracker);
    let (origin, _) = pipeline.depth.laser_planes().expect("a laser depth source reports its planes");
    origin.clone()
}

#[test]
fn dot_tracked_cross_lines_use_stored_planes_only() {
    let root = std::env::temp_dir().join(format!("scancraft-pipeline-stored-planes-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::env::remove_var(scancraft_laser::PLANES_ENV);
    std::env::set_var("LOCALAPPDATA", &root);
    std::env::set_var("XDG_DATA_HOME", &root);

    // The default choice (Live) becomes stored-planes-only for the dot-tracked modes: with no
    // cache here the session records no planes (Unknown), where the old live choice calibrated
    // online (Online) and saved the set to the cache.
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let origin = origin_after_one_frame(&config(tracking), &PipelineOptions::default());
        assert_eq!(origin, PlanesOrigin::Unknown, "{tracking:?}: no stored planes, nothing calibrated, nothing recorded");
    }
    // Marker tracking keeps the live choice: it calibrates from markers (online until then).
    let origin = origin_after_one_frame(&config(TrackingMode::Marker), &PipelineOptions::default());
    assert_eq!(origin, PlanesOrigin::Online, "a Marker pass keeps the live plane choice");

    // An explicit choice is honoured whatever the tracking (a replay's Given / Online / NoPlanes).
    let given = PipelineOptions { laser: LaserPlanesChoice::Given(scancraft_laser::planes::LaserPlaneSet::default()), ..PipelineOptions::default() };
    assert_eq!(origin_after_one_frame(&config(TrackingMode::Feature), &given), PlanesOrigin::Given);
    let online = PipelineOptions { laser: LaserPlanesChoice::Online, ..PipelineOptions::default() };
    assert_eq!(origin_after_one_frame(&config(TrackingMode::Feature), &online), PlanesOrigin::Online);
    let none = PipelineOptions { laser: LaserPlanesChoice::NoPlanes, ..PipelineOptions::default() };
    assert_eq!(origin_after_one_frame(&config(TrackingMode::Feature), &none), PlanesOrigin::Unknown);

    // pipeline_for (the app's live path) takes the default options.
    let mut pipeline = pipeline_for(&config(TrackingMode::Feature), 250.0, 500.0).expect("a Cross Lines pipeline");
    let mut tracker = Tracker::new();
    let frame = MockDevice::scan_frame(&config(TrackingMode::Feature), &MockMotion::default(), 1);
    let _ = pipeline.process(&frame, &mut tracker);
    let (origin, _) = pipeline.depth.laser_planes().expect("a laser depth source reports its planes");
    assert_eq!(origin, &PlanesOrigin::Unknown, "the live app path records no planes without stored ones");
    assert!(pipeline.depth.calibrating(), "the app shows the wait-for-a-Marker-pass message");
    let _ = std::fs::remove_dir_all(&root);
}
