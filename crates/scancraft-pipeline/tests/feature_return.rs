//! Exercise Feature tracking with the simulator's measured depth so a stereo
//! mismatch cannot stand in for loss of pose. Truth is used only for scoring.
use scancraft_driver::{
    mock::{MockDevice, MockMotion, MockShape},
    LightSource, ScanConfig, TrackingMode, TurntableMode,
};
use scancraft_pipeline::{pipeline_with, ColourGeometryOptions, PassPipeline, PipelineOptions};
use scancraft_slam::{Tracker, TrackingState};

fn setup(record: bool, version: u8) -> (ScanConfig, PassPipeline) {
    let mut config = ScanConfig {
        tracking: TrackingMode::Feature,
        light: LightSource::HybridHd,
        turntable_mode: TurntableMode::TurntableContinuous,
        color_texture: record,
        ..Default::default()
    };
    let opts = PipelineOptions {
        colour_geometry: ColourGeometryOptions::for_capture_version(version).unwrap(),
        leave_out_still: true,
        ..Default::default()
    };
    let mut pipe = pipeline_with(&config, 80., 228., &opts).unwrap();
    config.light = LightSource::FullFieldHd;
    pipe.depth = pipeline_with(&config, 80., 228., &opts).unwrap().depth;
    pipe.force_turntable_no_support(None);
    (config, pipe)
}

fn scene(shape: MockShape, print: f32) -> MockMotion {
    let mut m = MockMotion {
        turntable_step_rad: 1.5f32.to_radians(),
        smooth_textured_vase: true,
        spin_cue_only_on_object: true,
        texture_cell_mm: 7.,
        texture_contrast: print,
        camera_distance_mm: Some(150.),
        dark_platter: true,
        vase_offset_mm: [0., 0.],
        ..Default::default()
    };
    m.part.shape = shape;
    m.part.scale = 0.6;
    m
}

fn gap(mut m: MockMotion, printed: bool) {
    let (config, mut pipe) = setup(true, 6);
    let mut tracker = Tracker::new();
    for i in 1..=64 {
        let f = MockDevice::scan_frame(&config, &m, i);
        pipe.process(&f, &mut tracker).unwrap();
    }
    let before = tracker.keyframes().len();
    assert!(before > 1);
    assert!(tracker.picture_views().len() >= 2);
    for _ in 65..=240 {
        tracker.skip_frame_as_lost();
    }
    if !printed {
        m.texture_contrast = 0.;
    }
    let origin = MockDevice::scan_truth(&config, &m, 1).inverse();
    let mut candidate = false;
    let mut placed = 0;
    for i in 241..=267 {
        let f = MockDevice::scan_frame(&config, &m, i);
        let s = pipe.process(&f, &mut tracker).unwrap();
        if s.state == TrackingState::Lost {
            candidate |= s.relocalized;
            continue;
        }
        let at = MockDevice::scan_truth(&config, &m, i);
        let deg = s
            .current_pose
            .rotation
            .angle_between(origin.rotation * at.rotation)
            .to_degrees();
        let mm = s
            .current_pose
            .translation
            .distance(origin.transform_point3(at.translation));
        assert!(
            printed && deg <= 3. && mm <= 15.,
            "frame {i}: {deg} degrees, {mm} mm"
        );
        if placed == 0 {
            assert!(candidate && tracker.confirmed_relocation());
            assert_eq!(tracker.keyframes().len(), before);
        }
        placed += 1;
    }
    if printed {
        assert!(
            placed >= 6 && tracker.keyframes().len() > before,
            "{placed} placements"
        );
    } else {
        assert_eq!(tracker.keyframes().len(), before);
    }
}

#[test]
fn printed_feature_returns_and_shape_carries_it() {
    gap(scene(MockShape::Wedge { yaw_deg: 0 }, 1.), true);
}

#[test]
fn plain_round_feature_stays_lost() {
    gap(scene(MockShape::Vase, 1.), false);
}

#[test]
fn feature_without_recording_keeps_every_pose() {
    let (config, mut old) = setup(false, 5);
    let (_, mut new) = setup(false, 6);
    let m = scene(MockShape::Wedge { yaw_deg: 0 }, 1.);
    let (mut a, mut b) = (Tracker::new(), Tracker::new());
    for i in (1..=14).chain(241..=250) {
        let f = MockDevice::scan_frame(&config, &m, i);
        assert!(f.color.is_none());
        let x = old.process(&f, &mut a).unwrap();
        let y = new.process(&f, &mut b).unwrap();
        assert_eq!(
            (x.current_pose, x.state, x.keyframe),
            (y.current_pose, y.state, y.keyframe)
        );
    }
    assert!(b.picture_views().is_empty());
}

#[test]
fn only_version_six_recorded_feature_turntables_search_after_loss() {
    for version in 0..=6 {
        let options = PipelineOptions {
            colour_geometry: ColourGeometryOptions::for_capture_version(version).unwrap(),
            ..Default::default()
        };
        for (light, mode, record) in [
            (
                LightSource::HybridHd,
                TurntableMode::TurntableContinuous,
                true,
            ),
            (LightSource::HybridHd, TurntableMode::HandheldFreeform, true),
            (
                LightSource::FullFieldHd,
                TurntableMode::TurntableContinuous,
                true,
            ),
            (
                LightSource::HybridHd,
                TurntableMode::TurntableContinuous,
                false,
            ),
        ] {
            let config = ScanConfig {
                tracking: TrackingMode::Feature,
                light,
                turntable_mode: mode,
                color_texture: record,
                ..Default::default()
            };
            let mut pipe = pipeline_with(&config, 200., 600., &options).unwrap();
            let estimator = pipe.pose.as_mut();
            let expected =
                version == 6 && light == LightSource::HybridHd && record && mode.is_turntable();
            if let Some(p) = estimator {
                assert!(
                    p.picture_return().is_none(),
                    "Continue keeps its shape search"
                );
                assert_eq!(
                    p.lost_picture_return().map(|(_, feature)| feature),
                    expected.then_some(true)
                );
            } else {
                assert!(!expected);
            }
        }
    }
}
