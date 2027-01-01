//! Exercise Feature tracking with the simulator's measured depth so a stereo
//! mismatch cannot stand in for loss of pose. Truth is used only for scoring.
use scancraft_driver::{
    mock::{MockDevice, MockMotion, MockShape, StillThing},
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

/// Something stands still beside the part. The pictures bring the pass back, then it is paused:
/// its shape has to go on as if there had been no pause (review, 2027-01-01).
#[test]
fn a_pause_after_the_return_keeps_the_place_beside_a_still_block() {
    let mut m = scene(MockShape::Wedge { yaw_deg: 0 }, 1.);
    m.still_things = &[StillThing::Block { centre: [45., -15., 26.], half: [12.; 3], yaw_deg: 13. }];
    let (config, mut pipe) = setup(true, 6);
    let mut tracker = Tracker::new();
    for i in 1..=64 {
        pipe.process(&MockDevice::scan_frame(&config, &m, i), &mut tracker).unwrap();
    }
    for _ in 65..=240 {
        tracker.skip_frame_as_lost();
    }
    let back = (241..=267)
        .find(|&i| pipe.process(&MockDevice::scan_frame(&config, &m, i), &mut tracker).unwrap().state != TrackingState::Lost)
        .expect("the pictures bring it back");
    tracker.note_pause();
    let still = MockDevice::scan_frame(&config, &m, back + 1);
    let mut tracked = 0;
    for k in 0..20 {
        let mut f = still.clone();
        f.frame_index += k;
        f.timestamp_ms += 1500 + k * m.period_ms;
        f.color.as_mut().unwrap().timestamp_ms = f.timestamp_ms;
        tracked += usize::from(pipe.process(&f, &mut tracker).unwrap().state != TrackingState::Lost);
    }
    assert!(tracked >= 18, "{tracked} of 20 frames tracked after the pause");
}

/// With the platter in view the shape alone places the frames, and no corners are looked for in
/// their pictures. They are still what a lost pass is found by.
#[test]
fn a_pass_with_its_platter_in_view_keeps_pictures_to_come_back_by() {
    let mut m = scene(MockShape::Wedge { yaw_deg: 0 }, 1.);
    m.dark_platter = false;
    m.camera_elevation_deg = Some(45.);
    m.camera_distance_mm = None;
    m.part.scale = 1.;
    let (config, _) = setup(true, 6);
    let opts = PipelineOptions { colour_geometry: ColourGeometryOptions::for_capture_version(6).unwrap(), leave_out_still: true, ..Default::default() };
    let hybrid = ScanConfig { light: LightSource::HybridHd, ..config.clone() };
    let mut pipe = pipeline_with(&hybrid, 200., 500., &opts).unwrap();
    pipe.depth = pipeline_with(&config, 200., 500., &opts).unwrap().depth;
    let mut tracker = Tracker::new();
    for i in 1..=40 {
        pipe.process(&MockDevice::scan_frame(&config, &m, i), &mut tracker).unwrap();
    }
    assert!(pipe.turntable_object_region().is_some(), "the platter is not in use");
    let (views, stored) = (tracker.picture_views(), tracker.keyframes().len());
    assert!(views.len() * 2 >= stored && views.len() >= 10, "{} views of {stored} stored frames", views.len());
    // Their points are the part's: each lies on the surface of the frame it belongs to.
    for v in views {
        let k = tracker.keyframes().iter().find(|k| k.id == v.frame).unwrap();
        let surface: Vec<_> = k.sensor_points().into_iter().map(|(p, _)| p).collect();
        for c in v.corners.iter().step_by(7) {
            assert!(surface.iter().any(|p| p.distance(c.point()) < 6.), "a corner off the surface");
        }
    }

    // Continued: what the search compares is ready before the first frame.
    pipe.keep_place(&mut tracker);
    assert!(tracker.picture_views().iter().all(|v| v.thumb.lock().unwrap().is_none()));
    assert!(tracker.begin_locating());
    let mut next = pipeline_with(&hybrid, 200., 500., &opts).unwrap();
    next.start_locating(&tracker);
    next.restore_colour_views(&tracker, &[]);
    assert!(tracker.picture_views().iter().all(|v| v.thumb.lock().unwrap().is_some()));
}
