use super::*;
use crate::{features::blob_texture, synthetic::TexturedPlane, ColorTracker, ColorTrackerConfig};
use scancraft_core::PinholeIntrinsics;

fn render(dx: f32, time: u64) -> (ColorFrame, Vec<(Vec2, Vec3)>, Transform) {
    static PLANE: std::sync::OnceLock<TexturedPlane> = std::sync::OnceLock::new();
    let plane = PLANE.get_or_init(|| TexturedPlane {
        texture: blob_texture(900, 760, 13),
        distance_mm: 400.,
        texels_per_mm: 1.2,
        depth_noise_mm: 0.1,
    });
    let k = PinholeIntrinsics {
        fx: 600.,
        fy: 600.,
        cx: 320.,
        cy: 256.,
    };
    let camera = ColorCamera {
        width: 640,
        height: 512,
        intrinsics: k,
        distortion: [0.; 5],
        rotation: glam::Mat3::IDENTITY,
        translation: Vec3::new(4., 1., 0.),
    };
    let pose = Transform {
        translation: Vec3::X * dx,
        ..Default::default()
    };
    let (frame, depth) = plane.render(&pose, &camera, k, (640, 512), time);
    let mut t = ColorTracker::new(ColorTrackerConfig::default());
    t.estimate(&frame, Some(&depth), &pose);
    (frame, t.pending_corners().collect(), pose)
}

fn map() -> PictureSearch {
    let mut map = PictureSearch::default();
    for i in 0..5 {
        let (f, points, pose) = render(i as f32, 10 * i);
        map.store(i, &f.image, pose, points.into_iter());
    }
    assert!(map.has_print());
    map
}

#[test]
fn independent_moving_queries_need_agreeing_flow() {
    let mut map = map();
    let (mut f, _, _) = render(-2., 100);
    assert!(map.find(&f).is_none());
    f.timestamp_ms = 160;
    assert!(map.find(&f).is_none());
    let (f, _, truth) = render(1.3, 340);
    let mut first = map.find(&f).unwrap();
    assert!(near(truth, first.pose, 0.5, 3.));
    let (mut f, _, truth) = render(3.7, 410);
    assert!(!map.find(&f).unwrap().confirms(&first));
    f.timestamp_ms = 460;
    let second = map.find(&f).unwrap();
    assert!(near(truth, second.pose, 0.5, 3.));
    assert!(second.confirms(&first));
    first.pose.translation.x += 8.;
    assert!(!second.confirms(&first));
    f.timestamp_ms += 401;
    assert!(map.find(&f).is_none());
}

#[test]
fn duplicate_print_and_forgotten_views_cannot_vote() {
    let mut map = map();
    let (f, p, mut pose) = render(2., 100);
    let image = small(&f.image);
    assert!(map.neighbours(&image).is_some());
    pose.translation.x += 100.;
    map.store(5, &f.image, pose, p.into_iter());
    assert!(map.neighbours(&image).is_none());
    map.forget_from(5);
    assert!(map.neighbours(&image).is_some());
    map.forget_from(1);
    assert!(map.neighbours(&image).is_none());
}

#[test]
fn all_views_and_storage_budget() {
    use std::{mem::size_of, time::Instant};
    let mut map = map();
    let (f, p, mut pose) = render(100., 100);
    let start = Instant::now();
    for i in 5..MAX_VIEWS {
        pose.translation.y += 1.;
        map.store(i as u64, &f.image, pose, p.iter().copied());
    }
    let bytes = MAX_VIEWS
        * (size_of::<View>() + W * H + 80 * 64 * 4 + MAX_CORNERS * size_of::<(Vec2, Vec3)>());
    assert!(bytes < 60_000_000);
    eprintln!("{} bytes, store {:?}", bytes, start.elapsed() / 395);
    let (mut a, _, _) = render(0., 100);
    let (mut b, _, _) = render(3., 200);
    let mut times = vec![];
    for i in 0..20 {
        a.timestamp_ms = i * 600 + 100;
        b.timestamp_ms = i * 600 + 340;
        map.find(&a);
        let start = Instant::now();
        assert!(map.find(&b).is_some());
        times.push(start.elapsed());
    }
    times.sort();
    eprintln!("search median {:?}, worst {:?}", times[10], times[19]);
}
