use super::*;
use std::sync::Arc;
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

type Views = Vec<(Arc<PictureView>, Transform)>;

fn view(frame: u64, f: &ColorFrame, points: &[(Vec2, Vec3)]) -> Arc<PictureView> {
    Arc::new(measured_view(frame, &f.image, points.iter().copied()).unwrap())
}

fn map() -> Views {
    let map: Views = (0..5)
        .map(|i| {
            let (f, points, pose) = render(i as f32, 10 * i);
            (view(i, &f, &points), pose)
        })
        .collect();
    assert!(can_answer(&map));
    map
}

#[test]
fn independent_moving_queries_need_agreeing_flow() {
    let map = map();
    let mut search = PictureSearch::default();
    let (mut f, _, _) = render(-2., 100);
    assert!(search.find(&f, &map).is_none());
    f.timestamp_ms = 160;
    assert!(search.find(&f, &map).is_none());
    let (f, _, truth) = render(1.3, 340);
    let mut first = search.find(&f, &map).unwrap();
    assert!(near(truth, first.pose, 0.5, 3.));
    let (mut f, _, truth) = render(3.7, 410);
    assert!(!search.find(&f, &map).unwrap().confirms(&first));
    f.timestamp_ms = 460;
    let second = search.find(&f, &map).unwrap();
    assert!(near(truth, second.pose, 0.5, 3.));
    assert!(second.confirms(&first));
    first.pose.translation.x += 8.;
    assert!(!second.confirms(&first));
    f.timestamp_ms += 401;
    assert!(search.find(&f, &map).is_none());
}

#[test]
fn duplicate_print_and_missing_views_cannot_vote() {
    let mut map = map();
    let search = PictureSearch::default();
    let (f, p, mut pose) = render(2., 100);
    let image = small(&f.image);
    assert!(search.neighbours(&image, &map).is_some());
    pose.translation.x += 100.;
    map.push((view(5, &f, &p), pose));
    assert!(search.neighbours(&image, &map).is_none());
    assert!(search.neighbours(&image, &map[..5]).is_some());
    assert!(search.neighbours(&image, &map[..1]).is_none());
    assert!(!can_answer(&[map[0].clone(), map[5].clone()]));
}

/// The next copy of a fine pattern, nearer than another side and farther than a neighbouring view.
#[test]
fn a_copy_of_the_print_close_by_is_a_rival_too() {
    let mut map = map();
    let pictures = || [render(1.3, 100).0, render(2.7, 340).0];
    let mut search = PictureSearch::default();
    let [a, b] = pictures();
    search.find(&a, &map);
    assert!(search.find(&b, &map).is_some() && !search.ambiguous());
    // Seen from a little to the side: it scores clearly lower than the views of the right place.
    for i in 0..5 {
        let (f, p, mut pose) = render(8. + i as f32, 10 * i);
        pose.translation.x += 50.;
        map.push((view(5 + i, &f, &p), pose));
    }
    let mut search = PictureSearch::default();
    search.find(&a, &map);
    assert!(search.find(&b, &map).is_none(), "both copies fit");
    assert!(search.ambiguous());
}

/// A neighbouring view that looks more like the picture must not take the copy's place.
#[test]
fn several_places_close_by_are_rivals() {
    let mut map = map();
    for (shift, seen) in [(30., 4.5), (60., 5.5)] {
        let (f, p, mut pose) = render(seen, 100);
        pose.translation.x = shift;
        map.push((view(map.len() as u64, &f, &p), pose));
    }
    let image = small(&render(1.3, 100).0.image);
    let (_, rivals) = PictureSearch::default().neighbours(&image, &map).unwrap();
    assert_eq!(rivals, [[5], [6]]);
}

#[test]
fn all_views_and_storage_budget() {
    use std::{mem::size_of, time::Instant};
    use scancraft_slam::MAX_PICTURE_VIEWS;
    let mut map = map();
    let (f, p, mut pose) = render(100., 100);
    let start = Instant::now();
    for i in 5..MAX_PICTURE_VIEWS {
        pose.translation.y += 1.;
        map.push((view(i as u64, &f, &p), pose));
    }
    let measured = start.elapsed() / 395;
    let start = Instant::now();
    for (v, _) in &map {
        finish(v);
    }
    let finished = start.elapsed() / 400;
    // A view holds its corners, its kept picture and the thumbnail; the search a few decoded
    // pictures and the queries.
    let kept = map.iter().map(|(v, _)| encoded(v).len()).max().unwrap();
    let bytes = MAX_PICTURE_VIEWS
        * (size_of::<PictureView>() + kept.max(VIEW_BYTES - MAX_CORNERS * 10) + 80 * 64 * 4 + MAX_CORNERS * size_of::<ViewCorner>())
        + (GREY_CACHE + 16) * W * H;
    assert!(bytes < 60_000_000, "{bytes}");
    assert!(map.iter().all(|(v, _)| encoded(v).len() + v.corners.len() * 10 + 64 <= VIEW_BYTES));
    eprintln!("{bytes} bytes, largest picture {kept}, view {measured:?}, kept in {finished:?}");
    let (mut a, _, _) = render(0., 100);
    let (mut b, _, _) = render(3., 200);
    let mut search = PictureSearch::default();
    let mut times = vec![];
    for i in 0..20 {
        a.timestamp_ms = i * 600 + 100;
        b.timestamp_ms = i * 600 + 340;
        search.find(&a, &map);
        let start = Instant::now();
        assert!(search.find(&b, &map).is_some());
        times.push(start.elapsed());
    }
    times.sort();
    eprintln!("search median {:?}, worst {:?}", times[10], times[19]);
}
