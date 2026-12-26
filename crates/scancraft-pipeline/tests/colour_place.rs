//! Same geometry on two sides. A colour place must be independently
//! supported on each frame before the surface can be extended.
use glam::{Mat3, Vec3};
use scancraft_color::{features::blob_texture, synthetic::TexturedPlane, RgbKeyframe};
use scancraft_core::{ColorCamera, PinholeIntrinsics, SensorFrame, Transform};
use scancraft_driver::{ScanConfig, TrackingMode};
use scancraft_pipeline::pipeline_for;
use scancraft_slam::{Tracker, TrackingState};

fn frame(seed: u64, i: u64) -> SensorFrame {
    let camera = ColorCamera {
        width: 640,
        height: 512,
        intrinsics: PinholeIntrinsics {
            fx: 780.,
            fy: 780.,
            cx: 320.,
            cy: 256.,
        },
        rotation: Mat3::IDENTITY,
        translation: Vec3::ZERO,
        distortion: [0.; 5],
    };
    use std::sync::OnceLock;
    static ONE: OnceLock<TexturedPlane> = OnceLock::new();
    static TWO: OnceLock<TexturedPlane> = OnceLock::new();
    let plane = match seed {
        5 => &ONE,
        19 => &TWO,
        _ => unreachable!(),
    }
    .get_or_init(|| TexturedPlane {
        texture: blob_texture(512, 416, seed),
        distance_mm: 300.,
        texels_per_mm: 2.,
        depth_noise_mm: 0.1,
    });
    let (rgb, depth) = plane.render(
        &Transform::default(),
        &camera,
        PinholeIntrinsics {
            fx: 390.,
            fy: 390.,
            cx: 160.,
            cy: 128.,
        },
        (320, 256),
        i * 50,
    );
    let mut f = SensorFrame::new(i, i * 50);
    f.depth = Some(depth);
    f.color = Some(rgb);
    f
}

fn picture(seed: u64, x: f32) -> RgbKeyframe {
    let f = frame(seed, 1);
    let rgb = f.color.as_ref().unwrap();
    RgbKeyframe::new(
        1,
        rgb,
        rgb.camera.clone().unwrap(),
        Transform {
            translation: Vec3::X * x,
            ..Default::default()
        },
        1.,
        1,
    )
    .unwrap()
}

fn run(tracking: TrackingMode, repeat: bool, level: Option<u8>, reopen: bool) {
    let config = ScanConfig {
        color_texture: true,
        tracking,
        ..Default::default()
    };
    let mut t = Tracker::new();
    let mut p = pipeline_for(&config, 150., 450.).unwrap();
    let f = frame(5, 1);
    let cloud = f.depth.as_ref().unwrap().to_point_cloud(150., 450.);
    for x in [0., 300.] {
        t.register_with(
            &cloud,
            f.depth.as_ref(),
            Some(scancraft_slam::PoseHint {
                kind: scancraft_slam::HintKind::Fixed,
                pose: Transform {
                    translation: Vec3::X * x,
                    ..Default::default()
                },
            }),
        );
    }
    t.flush();
    let count = t.keyframes().len();
    let mut views = vec![picture(5, 0.), picture(if repeat { 5 } else { 19 }, 300.)];
    if reopen {
        views = serde_json::from_slice(&serde_json::to_vec(&views).unwrap()).unwrap();
    }
    p.color.as_mut().unwrap().seed_places(views);
    assert!(t.begin_locating());
    p.start_locating(&t);
    for i in 10..=11 {
        let mut f = frame(5, i);
        if let Some(value) = level {
            f.color.as_mut().unwrap().image.data.fill(value);
        }
        let status = p.process(&f, &mut t).unwrap();
        if repeat || level.is_some() {
            assert_ne!(t.last_fit().loss_reason, Some("print_confirming"));
            assert_eq!(status.state, TrackingState::Lost);
            assert_eq!(t.keyframes().len(), count);
        } else if i == 10 {
            assert_eq!(status.state, TrackingState::Lost);
            assert_eq!(t.last_fit().loss_reason, Some("print_confirming"));
            assert_eq!(t.keyframes().len(), count);
        } else {
            assert_ne!(
                status.state,
                TrackingState::Lost,
                "{:?}",
                t.last_fit().loss_reason
            );
            assert!(status.current_pose.translation.length() < 3.);
            assert!(
                status
                    .current_pose
                    .rotation
                    .angle_between(glam::Quat::IDENTITY)
                    < 0.02
            );
        }
    }
}

#[test]
fn different_print_places_both_tracking_modes() {
    for mode in [TrackingMode::Feature, TrackingMode::Color] {
        run(mode, false, None, false);
    }
}
#[test]
fn repeated_print_cannot_select_a_twin() {
    run(TrackingMode::Feature, true, None, false);
    run(TrackingMode::Feature, false, None, false);
}
#[test]
fn unprinted_and_dark_views_use_shape_only() {
    for level in [130, 0] {
        run(TrackingMode::Feature, false, Some(level), false);
    }
    run(TrackingMode::Feature, false, None, false);
}
#[test]
fn serialized_views_rebuild_the_index() {
    run(TrackingMode::Feature, false, None, true);
}

#[test]
fn gap_needs_two_distinct_pictures_before_placing_the_frame() {
    for skip in [20, 60] {
        let config = ScanConfig {
            color_texture: true,
            tracking: TrackingMode::Feature,
            ..Default::default()
        };
        let mut t = Tracker::new();
        let mut p = pipeline_for(&config, 150., 450.).unwrap();
        p.color.as_mut().unwrap().seed_places(vec![picture(5, 0.)]);
        let first = frame(5, 1);
        assert_ne!(
            p.process(&first, &mut t).unwrap().state,
            TrackingState::Lost
        );
        t.flush();
        let count = t.keyframes().len();
        let mut f = frame(5, 2 + skip);
        for _ in 0..2 {
            let status = p.process(&f, &mut t).unwrap();
            assert_eq!(status.state, TrackingState::Lost);
            assert_eq!(t.last_fit().loss_reason, Some("print_confirming"));
            assert_eq!(t.keyframes().len(), count);
            f.frame_index += 1;
            f.timestamp_ms += 50;
        }
        f.color.as_mut().unwrap().timestamp_ms = f.timestamp_ms;
        let status = p.process(&f, &mut t).unwrap();
        assert_ne!(status.state, TrackingState::Lost);
        assert!(status.current_pose.translation.length() < 3.);
    }
}

// Most of the visible surface has no useful texture or orientation.
// A single archived view also leaves no pair for the shape comparison.
#[test]
fn small_print_places_a_single_view_on_a_dominant_plane() {
    fn patch(i: u64) -> SensorFrame {
        let mut f = frame(5, i);
        let image = &mut f.color.as_mut().unwrap().image;
        for (index, pixel) in image.data.chunks_exact_mut(3).enumerate() {
            if !(224..416).contains(&(index % 640)) || !(180..332).contains(&(index / 640)) {
                pixel.fill(128);
            }
        }
        f
    }

    for printed in [false, true] {
        let config = ScanConfig {
            tracking: TrackingMode::Feature,
            color_texture: true,
            ..Default::default()
        };
        let mut tracker = Tracker::new();
        let mut pipeline = pipeline_for(&config, 150., 450.).unwrap();
        let first = patch(1);
        pipeline.process(&first, &mut tracker).unwrap();
        tracker.flush();
        assert_eq!(tracker.keyframes().len(), 1);
        let mut next = pipeline_for(&config, 150., 450.).unwrap();
        if printed {
            let rgb = first.color.as_ref().unwrap();
            let picture = RgbKeyframe::new(
                1,
                rgb,
                rgb.camera.clone().unwrap(),
                Transform::default(),
                1.,
                1,
            )
            .unwrap();
            next.color.as_mut().unwrap().seed_places(vec![picture]);
        }
        assert!(tracker.begin_locating());
        next.start_locating(&tracker);
        let tentative = next.process(&patch(20), &mut tracker).unwrap();
        assert_eq!(tentative.state, TrackingState::Lost);
        assert_eq!(tracker.keyframes().len(), 1);
        let status = next.process(&patch(21), &mut tracker).unwrap();
        assert_eq!(status.state != TrackingState::Lost, printed);
        if printed {
            assert!(status.current_pose.translation.length() < 3.);
            assert!(status.current_pose.rotation.angle_between(glam::Quat::IDENTITY) < 0.02);
        }
    }
}
