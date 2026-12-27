//! Only a printed surface that moves with the part can help with a return.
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

fn at(x: f32) -> Transform {
    Transform::from_translation(Vec3::X * x)
}

// A raised, curved patch on a flat support. The camera moves eight depth pixels.
fn shaped(i: u64, shift: i32, support_print: bool, moved: i32) -> SensorFrame {
    let mut f = frame(5, i);
    let depth = f.depth.as_mut().unwrap();
    depth.scale_mm = 0.1;
    let part = |u: i32, v: i32| {
        let x = u + shift - moved - 96;
        let z = v - 128;
        if x.abs() < 65 && z.abs() < 60 {
            let (x, z) = (x as f32, z as f32);
            Some(275. + 6. * (x * 0.06).sin() * (z * 0.08).cos() + 0.04 * x + 0.002 * z * z)
        } else {
            None
        }
    };
    for (j, d) in depth.data.iter_mut().enumerate() {
        let (u, v) = ((j % 320) as i32, (j / 320) as i32);
        *d = (10. * part(u, v).unwrap_or(300.)).round() as u16 + *d % 5;
    }
    let img = &mut f.color.as_mut().unwrap().image;
    let original = img.data.clone();
    for (j, p) in img.data.chunks_exact_mut(3).enumerate() {
        let (u, v) = ((j % 640) as i32, (j / 640) as i32);
        let x = u + 2 * shift;
        if (0..640).contains(&x)
            && (support_print || (shift == 0) == (v < 256))
            && part(u / 2, v / 2).is_some() != support_print
        {
            let k = (v as usize * 640 + x as usize) * 3;
            p.copy_from_slice(&original[k..k + 3]);
        } else {
            p.fill(128);
        }
    }
    f
}

fn store(t: &mut Tracker, f: &SensorFrame, pose: Transform) -> RgbKeyframe {
    let d = f.depth.as_ref().unwrap();
    let rgb = f.color.as_ref().unwrap();
    let status = t.register_with(
        &d.to_point_cloud(150., 450.),
        Some(d),
        Some(scancraft_slam::PoseHint {
            kind: scancraft_slam::HintKind::Fixed,
            pose,
        }),
    );
    let id = status.keyframe.unwrap();
    let mut picture = RgbKeyframe::new(
        id,
        rgb,
        rgb.camera.clone().unwrap(),
        pose,
        1.,
        f.frame_index,
    )
    .unwrap();
    picture.depth_keyframe_id = Some(id);
    picture
}

#[derive(PartialEq)]
enum Scene {
    Part,
    Still,
    Flat,
    Support,
    Platter,
}

fn run(views: usize, scene: Scene, moved: i32) -> bool {
    let support = matches!(scene, Scene::Support | Scene::Platter);
    let config = ScanConfig {
        color_texture: true,
        tracking: TrackingMode::Feature,
        ..Default::default()
    };
    let mut t = Tracker::new();
    let mut p = pipeline_for(&config, 150., 450.).unwrap();
    let make = |i, shift, moved| {
        if scene == Scene::Flat {
            frame(5, i)
        } else {
            shaped(i, shift, support, moved)
        }
    };
    let pictures = vec![
        store(&mut t, &make(1, 0, 0), at(0.)),
        store(&mut t, &make(2, 8, 0), at(5.65)),
    ];
    // End the old pass away from the return. The new view is cropped, so
    // centring it on the whole archived surface gives a bad start.
    store(&mut t, &frame(19, 3), at(400.));
    t.flush();
    let count = t.keyframes().len();
    p.color
        .as_mut()
        .unwrap()
        .seed_places(pictures.into_iter().take(views).collect());
    ready(p.color.as_mut().unwrap(), &t);
    assert!(t.begin_locating());
    p.start_locating(&t);
    for i in 10..18 {
        let shift = if scene == Scene::Still || i % 2 == 0 {
            0
        } else {
            8
        };
        let mut f = make(i, shift, moved);
        for row in f.depth.as_mut().unwrap().data.chunks_exact_mut(320) {
            row[155..].fill(0);
        }
        let status = if scene == Scene::Platter {
            t.set_turntable_turn_limit(true);
            t.set_frame_context(i, f.timestamp_ms, false);
            let d = f.depth.as_ref().unwrap();
            let cloud = d.to_point_cloud(150., 450.);
            t.register_with_places(&cloud, Some(d), None, None, &mut |t| {
                p.color.as_mut()?.find_place(f.color.as_ref()?, &cloud, t)
            })
        } else {
            p.process(&f, &mut t).unwrap()
        };
        if status.state != TrackingState::Lost {
            assert_eq!(t.last_fit().start, Some("stored_rgb"));
            assert!(i > 10);
            assert!(
                status
                    .current_pose
                    .translation
                    .distance(at(shift as f32 * 0.706).translation)
                    < 3.
            );
            assert!(
                status
                    .current_pose
                    .rotation
                    .angle_between(glam::Quat::IDENTITY)
                    < 0.02
            );
            return true;
        }
        assert_eq!(t.keyframes().len(), count);
    }
    false
}

#[test]
fn printed_shape_returns_where_centroid_starts_miss() {
    assert!(!run(0, Scene::Part, 0));
    assert!(run(2, Scene::Part, 0));
}

#[test]
fn one_stored_view_cannot_confirm_itself() {
    assert!(!run(1, Scene::Part, 0));
}

#[test]
fn stationary_camera_does_not_confirm_itself() {
    assert!(!run(2, Scene::Still, 0));
}

#[test]
fn an_unseen_copy_on_a_flat_face_stays_lost() {
    assert!(!run(2, Scene::Flat, 0));
}

#[test]
fn print_on_the_support_cannot_place_a_moved_part() {
    for moved in [20, 40, 80] {
        assert!(!run(2, Scene::Support, moved));
    }
}

#[test]
fn replacing_a_part_on_a_printed_platter_stays_lost() {
    assert!(!run(2, Scene::Platter, 80));
}

#[test]
fn only_the_kept_depth_frame_at_its_original_pose_can_back_a_picture() {
    let mut t = Tracker::new();
    let f = shaped(1, 0, false, 0);
    let pic = store(&mut t, &f, at(0.));
    let rgb = f.color.as_ref().unwrap();
    let cloud = f.depth.as_ref().unwrap().to_point_cloud(150., 450.);
    let mut recorder = scancraft_color::ColorRecorder::default();
    recorder.seed_places(vec![pic.clone()]);
    ready(&mut recorder, &t);
    let mut wrong = pic.clone();
    wrong.sensor_pose = at(6.);
    recorder.seed_places(vec![wrong]);
    assert!(recorder.find_place(rgb, &cloud, &t).is_none());
    let mut unlinked = pic.clone();
    unlinked.depth_keyframe_id = None;
    recorder.seed_places(vec![unlinked]);
    assert!(recorder.find_place(rgb, &cloud, &t).is_none());

    recorder.seed_places(vec![pic]);
    ready(&mut recorder, &t);
    assert!(recorder.find_place(rgb, &cloud, &t).is_some());
    let mut replaced = t.keyframes().to_vec();
    replaced[0].pose = at(15.);
    let moved = Tracker::from_keyframes(Default::default(), replaced);
    assert!(recorder.find_place(rgb, &cloud, &moved).is_none());
    t.discard_from(0);
    assert!(recorder.find_place(rgb, &cloud, &t).is_none());
    t.rollback_capture(0);
    assert!(recorder.find_place(rgb, &cloud, &t).is_none());
}

fn ready(recorder: &mut scancraft_color::ColorRecorder, t: &Tracker) {
    let start = std::time::Instant::now();
    while !recorder.prepare_places(t) {
        assert!(start.elapsed().as_secs() < 60);
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
}

#[test]
#[ignore = "timing probe, run alone on four cores"]
fn picture_cost() {
    use scancraft_color::ColorRecorder;

    use std::time::Instant;

    let camera = ColorCamera {
        width: 1280,
        height: 1024,
        intrinsics: PinholeIntrinsics {
            fx: 1560.,
            fy: 1560.,
            cx: 640.,
            cy: 512.,
        },
        rotation: Mat3::IDENTITY,
        translation: Vec3::ZERO,
        distortion: [0.; 5],
    };
    let plane = TexturedPlane {
        texture: blob_texture(1024, 832, 5),
        distance_mm: 300.,
        texels_per_mm: 4.,
        depth_noise_mm: 0.1,
    };
    let (rgb, mut depth) = plane.render(
        &Transform::default(),
        &camera,
        PinholeIntrinsics {
            fx: 390.,
            fy: 390.,
            cx: 160.,
            cy: 128.,
        },
        (320, 256),
        50,
    );
    for row in depth.data.chunks_exact_mut(320).skip(55).take(140) {
        for d in &mut row[85..235] {
            *d -= 3000;
        }
    }
    let cloud = depth.to_point_cloud(150., 450.);
    let mut t = Tracker::new();
    t.register_with(&cloud, Some(&depth), None);
    t.flush();
    let mut pic = RgbKeyframe::new(
        1,
        &rgb,
        rgb.camera.clone().unwrap(),
        Transform::default(),
        1.,
        1,
    )
    .unwrap();
    pic.depth_keyframe_id = Some(0);
    for n in [1, 4, 25, 100, 200, 400] {
        let mut c = ColorRecorder::default();
        c.seed_places(
            (0..n)
                .map(|_| RgbKeyframe {
                    place: Default::default(),
                    ..pic.clone()
                })
                .collect(),
        );
        let start = Instant::now();
        assert!(c.find_place(&rgb, &cloud, &t).is_none());
        let first = start.elapsed().as_secs_f64() * 1000.;
        ready(&mut c, &t);
        let built = start.elapsed().as_secs_f64() * 1000.;
        let mut times = vec![];
        for _ in 0..12 {
            let start = Instant::now();
            let pose = c.find_place(&rgb, &cloud, &t);
            times.push(start.elapsed().as_secs_f64() * 1000.);
            assert_eq!(pose.is_some(), n <= 4);
        }
        times[1..].sort_by(f64::total_cmp);
        println!(
            "{n} views, first {first:.3} ms, ready {built:.2} ms, median {:.2} ms, max {:.2} ms",
            times[6],
            times[11].max(times[0])
        );
    }
}

#[test]
fn repeated_print_cannot_select_a_twin() {
    let mut t = Tracker::new();
    let f = shaped(1, 0, false, 0);
    let first = store(&mut t, &f, at(0.));
    let twin = store(&mut t, &f, at(400.));
    let rgb = f.color.as_ref().unwrap();
    let cloud = f.depth.as_ref().unwrap().to_point_cloud(150., 450.);
    let mut recorder = scancraft_color::ColorRecorder::default();
    recorder.seed_places(vec![first.clone()]);
    ready(&mut recorder, &t);
    assert!(first.place.ready());
    assert!(recorder.find_place(rgb, &cloud, &t).is_some());
    recorder.seed_places(vec![first, twin]);
    ready(&mut recorder, &t);
    assert!(recorder.find_place(rgb, &cloud, &t).is_none());
}

#[test]
fn old_rules_ignore_even_the_current_sessions_pictures() {
    let mut t = Tracker::new();
    let f = shaped(1, 0, false, 0);
    let pic = store(&mut t, &f, at(0.));
    let rgb = f.color.as_ref().unwrap();
    let cloud = f.depth.as_ref().unwrap().to_point_cloud(150., 450.);
    let mut c = scancraft_color::ColorRecorder::default();
    c.observe_linked(&f, &at(0.), pic.depth_keyframe_id);
    ready(&mut c, &t);
    assert!(c.find_place(rgb, &cloud, &t).is_some());
    c.disable_placement();
    assert!(c.find_place(rgb, &cloud, &t).is_none());
    assert_eq!(c.keyframes().len(), 1);
}

#[test]
fn blank_and_damaged_pictures_cannot_offer_a_place() {
    let mut t = Tracker::new();
    let f = shaped(1, 0, false, 0);
    let mut pic = store(&mut t, &f, at(0.));
    let mut rgb = f.color.clone().unwrap();
    let cloud = f.depth.as_ref().unwrap().to_point_cloud(150., 450.);
    let mut c = scancraft_color::ColorRecorder::default();
    pic.jpeg = std::sync::Arc::new(vec![0xff, 0xd8]);
    c.seed_places(vec![pic]);
    ready(&mut c, &t);
    assert!(c.find_place(&rgb, &cloud, &t).is_none());
    let pic = store(&mut t, &f, at(400.));
    c.seed_places(vec![pic]);
    ready(&mut c, &t);
    assert!(c.find_place(&rgb, &cloud, &t).is_some());
    for level in [0, 130] {
        rgb.image.data.fill(level);
        assert!(c.find_place(&rgb, &cloud, &t).is_none());
    }
}
