//! Passes that lose their place and find it again, on simple shapes: what a user does between two
//! frames (pauses, stops the platter, takes a thing away) must not cost the pass, and no side of a
//! part may be taken for another one.
use super::tests::{at_x, depth_of};
use super::*;

pub(super) type Surface = Vec<(Vec3, Vec3)>;

const CENTRE: Vec3 = Vec3::new(0., 250., 0.);

/// What a scanner at `pose` sees of `scene`: the sides towards it in a 90 mm wide window.
fn view(scene: &[(Vec3, Vec3)], pose: &Transform, seed: u64, noise: f32) -> (PointCloud, DepthMap) {
    let inv = pose.inverse();
    let mut s = (seed as u32).wrapping_mul(2654435761).max(1);
    let mut cloud = PointCloud::new();
    let mut seen = Vec::new();
    for &(p, n) in scene {
        let (q, m) = (inv.transform_point3(p), inv.rotation * n);
        if m.dot(q) >= 0. {
            continue;
        }
        if q.x.abs() < 45. && q.z.abs() < 45. {
            seen.push((p, n));
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            let q = q + Vec3::Y * (s as f32 / u32::MAX as f32 - 0.5) * 2. * noise;
            cloud.push(Point3D::new(q.to_array()).with_normal(m.to_array()));
        }
    }
    let depth = depth_of(&seen, pose);
    (cloud, depth)
}

/// As a scanner sees it: a depth image without gaps, in which near things hide those behind them, and
/// the points of what shows. ([`view`]'s image is too coarse for the free space of a keyframe.)
fn dense_view(scene: &[(Vec3, Vec3)], pose: &Transform, seed: u64, noise: f32) -> (PointCloud, DepthMap) {
    let (w, h) = (320i32, 256i32);
    let k = PinholeIntrinsics { fx: 400., fy: 400., cx: 159.5, cy: 127.5 };
    let inv = pose.inverse();
    let mut near = vec![f32::MAX; (w * h) as usize];
    let seen: Vec<_> = scene
        .iter()
        .map(|&(p, n)| (inv.transform_point3(p), inv.rotation * n))
        .filter(|(q, m)| q.y > 1. && m.dot(*q) < 0.)
        .map(|(q, m)| (q, m, (k.fx * q.x / q.y + k.cx).round() as i32, (k.cy - k.fy * q.z / q.y).round() as i32))
        .filter(|&(_, _, u, v)| (0..w).contains(&u) && (0..h).contains(&v))
        .collect();
    for &(q, _, u, v) in &seen {
        for (u, v) in (-1..=1).flat_map(|dv| (-1..=1).map(move |du| (u + du, v + dv))) {
            if (0..w).contains(&u) && (0..h).contains(&v) {
                let pixel = &mut near[(v * w + u) as usize];
                *pixel = pixel.min(q.y);
            }
        }
    }
    let mut s = (seed as u32).wrapping_mul(2654435761).max(1);
    let mut cloud = PointCloud::new();
    for (q, m, u, v) in seen {
        if q.y < near[(v * w + u) as usize] + 3. {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            let q = q + Vec3::Y * (s as f32 / u32::MAX as f32 - 0.5) * 2. * noise;
            cloud.push(Point3D::new(q.to_array()).with_normal(m.to_array()));
        }
    }
    let data = near.iter().map(|d| if *d < f32::MAX { (d / 0.01) as u16 } else { 0 }).collect();
    (cloud, DepthMap::new(w as u32, h as u32, 0.01, data).with_intrinsics(k))
}

pub(super) struct Pass {
    pub(super) tracker: Tracker,
    /// The pose of the first frame is the origin of the pass.
    pub(super) first: Option<Transform>,
    pub(super) frame: u64,
    /// Whether the last frame was found again and waits for another one.
    relocalized: bool,
    /// How far a point is off its surface at most (mm).
    pub(super) noise: f32,
    /// Frames as [`dense_view`] makes them, not [`view`].
    pub(super) dense: bool,
}

impl Pass {
    pub(super) fn new(turntable: bool) -> Self {
        let mut tracker = Tracker::new();
        tracker.set_turntable_turn_limit(turntable);
        Self { tracker, first: None, frame: 0, relocalized: false, noise: 0.1, dense: false }
    }

    /// Shows one frame. The error of its pose (mm, degrees) if it was placed.
    pub(super) fn see(&mut self, ms: u64, scene: &[(Vec3, Vec3)], pose: &Transform) -> Option<(f32, f32)> {
        let shown = if self.dense { dense_view } else { view };
        let (cloud, depth) = shown(scene, pose, self.frame + 1, self.noise);
        self.frame += 1;
        self.tracker.set_frame_context(self.frame, ms, false);
        let turntable = self.tracker.turn_history.is_some();
        // A lost turntable pass goes through `register_recovery`, as the pipeline sends it. A pass
        // that is locating (Continue Pass) is the exception: the pipeline still calls `process`
        // for it (its turntable region is not anchored while locating, so it is not recovery-only),
        // and every frame must reach `locate_frame` — one frame without a fit may not end the
        // search for good.
        let status = if turntable && self.tracker.lost_frames() > 0 && !self.tracker.is_locating() {
            self.tracker.register_recovery(&cloud, Some(&depth), None)
        } else {
            self.tracker.register_with(&cloud, Some(&depth), None)
        };
        self.relocalized = status.relocalized;
        let first = *self.first.get_or_insert(*pose);
        let truth = compose(&first.inverse(), pose);
        let found = status.current_pose;
        (status.state != TrackingState::Lost).then(|| {
            let turned = found.rotation.angle_between(truth.rotation).to_degrees();
            (found.translation.distance(truth.translation), turned)
        })
    }

    /// Tracks along `path` from `from` to `to`, a frame every 50 ms.
    fn track(&mut self, scene: &[(Vec3, Vec3)], from: u64, to: u64, path: impl Fn(u64) -> Transform) {
        for ms in (from..to).step_by(50) {
            let error = self.see(ms, scene, &path(ms));
            assert!(error.is_some_and(|(mm, deg)| mm < 5. && deg < 2.), "at {ms} ms: {error:?} {}", self.reason());
        }
    }

    /// The first of `frames` frames, `dt` ms apart, that is placed, and its error.
    pub(super) fn found(&mut self, scene: &[(Vec3, Vec3)], from: u64, dt: u64, frames: u64, path: impl Fn(u64) -> Transform) -> Option<(u64, f32, f32)> {
        (0..frames).find_map(|i| {
            let ms = from + i * dt;
            self.see(ms, scene, &path(ms)).map(|(mm, deg)| (i, mm, deg))
        })
    }

    pub(super) fn reason(&self) -> &'static str {
        self.tracker.last_fit().loss_reason.unwrap_or_default()
    }
}

/// A surface y = 250 - h(x, z), 360 mm long and 150 mm high, seen from -Y.
pub(super) fn plate(h: impl Fn(f32, f32) -> f32) -> Surface {
    let mut points = Vec::new();
    for i in -130..230 {
        for j in -75..75 {
            let (x, z) = (i as f32, j as f32);
            let dx = (h(x + 0.1, z) - h(x - 0.1, z)) / 0.2;
            let dz = (h(x, z + 0.1) - h(x, z - 0.1)) / 0.2;
            points.push((Vec3::new(x, 250. - h(x, z), z), Vec3::new(-dx, -1., -dz).normalize()));
        }
    }
    points
}

/// Deterministic value in 0..1.
fn scattered(i: u32) -> f32 {
    let mut s = i.wrapping_mul(747796405).wrapping_add(2891336453);
    s ^= s >> 15;
    s = s.wrapping_mul(277803737);
    s ^= s >> 17;
    (s % 10007) as f32 / 10007.
}

/// Raised letters: soft-edged boxes of height `mm`, irregularly placed.
fn relief(mm: f32) -> impl Fn(f32, f32) -> f32 {
    let boxes: Vec<[f32; 4]> = (0..70)
        .map(|i| [-120. + 340. * scattered(4 * i), -70. + 140. * scattered(4 * i + 1), 3. + 7. * scattered(4 * i + 2), 3. + 7. * scattered(4 * i + 3)])
        .collect();
    move |x, z| {
        let inside = |b: &[f32; 4]| 0.5 - ((x - b[0]).abs() - b[2]).max((z - b[1]).abs() - b[3]) / 2.;
        mm * boxes.iter().map(inside).fold(0f32, f32::max).min(1.)
    }
}

/// The plate bent about an axis along Z behind it.
fn bent(plate: &Surface, radius: f32) -> Surface {
    plate
        .iter()
        .map(|&(p, n)| {
            let turn = Quat::from_rotation_z(p.x / radius);
            (Vec3::new(0., 250. + radius, p.z) + turn * Vec3::new(0., p.y - 250. - radius, 0.), turn * n)
        })
        .collect()
}

/// A table with blocks: their corner (x, z), size (x, z) and height. The sides are drafted, so that
/// the scanner sees them.
pub(super) fn table(blocks: Vec<[f32; 5]>) -> impl Fn(f32, f32) -> f32 {
    move |x, z| {
        let height = |b: &[f32; 5]| {
            let inside = (x - b[0]).min(b[0] + b[2] - x).min(z - b[1]).min(b[1] + b[3] - z);
            b[4].min(5. * (inside + 1.)).max(0.)
        };
        blocks.iter().map(height).fold(0f32, f32::max)
    }
}

/// A table with three blocks and, if `piece` is not 0, one more of that width.
fn desk(piece: f32) -> Surface {
    let mut blocks = vec![[40., -20., 32., 45., 28.], [82., -5., 18., 25., 16.], [60., 30., 25., 8., 12.]];
    if piece > 0. {
        blocks.push([30., -40., piece, 14., 14.]);
    }
    plate(table(blocks))
}

/// An upright post, 65 mm high, whose section is given by its radius over the angle.
pub(super) fn post(radius: impl Fn(f32) -> f32) -> Surface {
    let mut points = Vec::new();
    for i in 0..360 {
        let a = (i as f32).to_radians();
        let (r, dr) = (radius(a), (radius(a + 0.01) - radius(a - 0.01)) / 0.02);
        let out = Vec3::new(a.cos(), a.sin(), 0.);
        let normal = (out * r - Vec3::new(-a.sin(), a.cos(), 0.) * dr).normalize();
        for j in -40..=40 {
            let z = 0.8 * j as f32;
            let swell = 1. + 0.08 * (z * 0.12).sin();
            let slope = -r * 0.08 * 0.12 * (z * 0.12).cos();
            points.push((CENTRE + Vec3::Z * z + out * r * swell, (normal + Vec3::Z * slope).normalize()));
        }
    }
    points
}

/// Turned by half this post looks the same.
pub(super) fn twin(a: f32) -> f32 {
    32. + 7. * (2. * a).cos() + 2.5 * (4. * a + 0.7).sin()
}

/// No two sides of this one are alike.
pub(super) fn uneven(a: f32) -> f32 {
    twin(a) + 5. * (a - 1.).cos() + 3. * (3. * a).sin()
}

/// The scanner's pose on a platter turned by `deg`.
pub(super) fn turned(deg: f32) -> Transform {
    let rotation = Quat::from_rotation_z(deg.to_radians());
    Transform { rotation, translation: CENTRE - rotation * CENTRE, scale: Vec3::ONE }
}

/// 10 degrees a second.
pub(super) fn turning(ms: u64) -> Transform {
    turned(0.01 * ms as f32)
}

/// A frame of a plate with raised letters has no 50 points 4 mm off its plane. That alone must not
/// keep the pass lost, neither where it was nor further along.
#[test]
fn a_flat_part_with_a_low_relief_comes_back() {
    let flat = plate(relief(3.));
    for (what, scene) in [("plate", flat.clone()), ("panel", bent(&flat, 600.))] {
        for away in [0f32, -40.] {
            if what == "panel" && away != 0. {
                continue;
            }
            let mut pass = Pass::new(false);
            let path = |ms: u64| at_x(ms.min(1950) as f32 * 0.03);
            pass.track(&scene, 0, 2000, path);
            let found = pass.found(&scene, 7000, 50, 5, |ms| at_x(path(ms).translation.x + away));
            assert!(found.is_some_and(|(_, mm, deg)| mm < 1. && deg < 1.), "{what}, {away} mm away: {found:?} {}", pass.reason());
        }
    }
}

/// Letters 3 mm high lie within reach of a bare table too. They are explained where the pass has
/// them, not there.
#[test]
fn a_low_relief_is_not_explained_by_a_bare_surface() {
    let seen = |scene: &Surface| -> Surface {
        let (cloud, _) = view(scene, &at_x(20.), 1, 0.1);
        cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).collect()
    };
    let source = seen(&plate(relief(3.)));
    let bare = plate(|_, _| 0.);
    let off = recovery::off_plane(&source, 4., 0.4);
    assert!(off.enough());
    for (scene, there) in [(plate(relief(3.)), true), (bare.clone(), false)] {
        // Not one height everywhere: the search tree cannot split that.
        let rough = |(i, p): (usize, &(Vec3, Vec3))| p.0 + Vec3::ONE * 0.05 * scattered(i as u32);
        let target = PlaneTarget::new(scene.iter().enumerate().map(rough).collect(), scene.iter().map(|p| p.1).collect());
        // Also between the table and the letters: near enough to both for the gate.
        for lift in if there { [0., 0.2] } else { [0., 1.4] } {
            let pose = Transform::from_translation(Vec3::new(20., lift, 0.));
            let share = off.share(&target, &pose, 2.);
            assert_eq!(share >= recovery::OFF_PLANE_SHARE, there, "{lift} mm: {share}");
        }
    }
    assert!(!recovery::off_plane(&seen(&bare), 4., 0.4).enough(), "a bare table says nothing");
}

/// A piece of 14 mm is taken away or put down during a pause. The rest of the view still says where
/// the scanner is.
#[test]
fn a_small_change_during_a_pause_does_not_keep_the_pass_lost() {
    for (before, after) in [(desk(20.), desk(0.)), (desk(0.), desk(20.))] {
        let mut pass = Pass::new(false);
        let path = |ms: u64| at_x(30. + ms.min(1950) as f32 * 0.02);
        pass.track(&before, 0, 2000, path);
        let found = pass.found(&after, 7000, 50, 5, path);
        assert!(found.is_some_and(|(_, mm, deg)| mm < 1. && deg < 1.), "{found:?} {}", pass.reason());
    }
}

/// The platter stops while the pass is lost and starts again later. A pass that has seen every
/// side comes back wherever the part is now.
#[test]
fn a_pass_that_knows_every_side_does_not_need_the_platters_rate() {
    let scene = post(uneven);
    for (gap, rate) in [(12_000u64, 0.01f32), (12_000, 0.), (25_000, 0.005)] {
        let mut pass = Pass::new(true);
        pass.track(&scene, 0, 36_500, turning);
        let path = |ms: u64| turned(364.5 + (ms - 36_450 - gap) as f32 * rate);
        let found = pass.found(&scene, 36_450 + gap, 50, 20, path);
        assert!(found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 1.), "{gap} ms, {rate}: {found:?} {}", pass.reason());
        assert!(found.is_some_and(|(i, ..)| i > 3), "{found:?}: the places at the platter's rate come first");
    }
}

/// Paused after three seconds, with the platter stopped for that time (or not). The pass knows a
/// few sides only, but it was told of the pause.
#[test]
fn a_platter_stopped_with_the_capture_goes_on_with_it() {
    let scene = post(twin);
    for (paused, stopped) in [(12_000u64, 12_000u64), (12_000, 11_000), (12_000, 0), (20_000, 20_000)] {
        for told in [true, false] {
            let mut pass = Pass::new(true);
            pass.track(&scene, 0, 3000, turning);
            if told {
                pass.tracker.note_pause();
            }
            let path = |ms: u64| turning(ms - stopped);
            let found = pass.found(&scene, 3000 + paused, 50, 20, path);
            assert!(found.is_none_or(|(_, mm, deg)| mm < 5. && deg < 1.), "{paused} ms, stopped for {stopped}, told {told}: {found:?}");
            // 120 degrees on, the pass has not seen the side in view.
            assert_eq!(found.is_some(), told && stopped > 0, "{paused} ms, stopped for {stopped}, told {told}: {}", pass.reason());
        }
    }
}

/// Lost again a third of a second after a return from a loss of four seconds: the new frames do not
/// tell the platter's rate yet. The side in view is one the pass does not know, and it looks like
/// one that it does.
#[test]
fn the_platters_rate_outlives_a_loss() {
    let scene = post(twin);
    let path = |ms: u64| turned(0.004 * ms as f32);
    let mut pass = Pass::new(true);
    pass.track(&scene, 0, 6000, path);
    let back = pass.found(&scene, 10_000, 50, 4, path);
    assert!(back.is_some_and(|(_, _, deg)| deg < 2.), "{back:?} {}", pass.reason());
    pass.track(&scene, 10_200, 10_500, path);
    let found = pass.found(&scene, 50_000, 50, 40, path);
    assert!(found.is_none(), "{found:?}");
    assert_eq!(pass.reason(), "turn", "the log says what kept the pass lost");
}

/// A slow PC: less than one frame a second.
#[test]
fn slow_frames_find_the_place_too() {
    let scene = desk(0.);
    for dt in [600u64, 1100, 1500] {
        let mut pass = Pass::new(false);
        let path = |ms: u64| at_x(30. + ms as f32 * 0.002);
        for i in 0..12 {
            assert!(pass.see(i * dt, &scene, &path(i * dt)).is_some());
        }
        let found = pass.found(&scene, 11 * dt + 5000, dt, 4, path);
        assert!(found.is_some_and(|(_, mm, _)| mm < 1.), "{dt} ms a frame: {found:?} {}", pass.reason());
    }
}

/// Continue Pass starts from every stored view before it takes a place: a part with two like sides
/// stays open however it is held, one without them locks at once.
#[test]
fn continue_pass_looks_at_every_side_first() {
    for (alike, scene) in [(true, post(twin)), (false, post(uneven))] {
        let mut pass = Pass::new(false);
        pass.track(&scene, 0, 37_000, turning);
        let data: Vec<_> = pass.tracker.keyframes().iter().map(|k| k.to_data()).collect();
        for side in [0f32, 90., 100., 200., 260., 340.] {
            let keyframes = data.iter().cloned().map(Keyframe::from_data).collect();
            let mut again = Pass::new(false);
            again.tracker = Tracker::from_keyframes(TrackerConfig::default(), keyframes);
            again.first = Some(turned(0.));
            again.frame = 1000;
            assert!(again.tracker.begin_locating());
            let found = again.found(&scene, 60_000, 50, 8, |ms| turned(side - (ms - 60_000) as f32 * 0.002));
            if alike {
                assert!(found.is_none(), "{side}: {found:?}");
                assert_eq!(again.reason(), "alike");
            } else {
                assert!(found.is_some_and(|(i, mm, deg)| i < 3 && mm < 5. && deg < 1.), "{side}: {found:?} {}", again.reason());
            }
        }
    }
}

/// A pass with more views than one frame can be started from tries them in turns, and no place is
/// taken before all of them were tried.
#[test]
fn a_long_pass_tries_its_views_in_turns() {
    let scene = post(uneven);
    let mut tracker = Tracker::new();
    tracker.set_frame_context(1, 1000, false);
    let target = PlaneTarget::new(scene.iter().map(|p| p.0).collect(), scene.iter().map(|p| p.1).collect());
    let (cloud, _) = view(&scene, &turned(40.), 7, 0.15);
    let oriented = cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal)));
    let source: Vec<_> = VoxelMap::from_points(2.5, oriented).surfels().iter().map(|s| (s.position, s.normal)).collect();
    let mut views = vec![at_x(5000.); 150];
    views[140] = turned(42.);
    let found = |attempt| tracker.screen(&source, &target, None, &views, attempt).len();
    assert_eq!((found(0), found(1), found(2)), (0, 0, 1));
    assert_eq!(Tracker::screening_frames(views.len()), 3);
    for i in 0..3 {
        let step = tracker.locate_step(&source, &target, None, vec![(turned(42.), true)], 3);
        assert_eq!(matches!(step, Located::Lock(..)), i == 2, "frame {i}");
    }
}

/// An almost round jar: a frame started a few degrees off stops there, because hardly anything pulls
/// it round.
#[test]
fn a_better_place_beside_the_first_fit_is_found() {
    let scene = post(|a| 32. + 0.35 * (3. * a).sin() + 0.25 * (7. * a).cos());
    let target = PlaneTarget::new(scene.iter().map(|p| p.0).collect(), scene.iter().map(|p| p.1).collect());
    let mut tracker = Tracker::new();
    tracker.set_turntable_turn_limit(true);
    let (mut stopped, mut left) = (0f32, 0f32);
    for side in [0f32, 50., 130., 210., 300.] {
        let (cloud, _) = view(&scene, &turned(side), 7, 0.15);
        let oriented = cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal)));
        let source: Vec<_> = VoxelMap::from_points(2.5, oriented).surfels().iter().map(|s| (s.position, s.normal)).collect();
        for off in [-6f32, 6.] {
            let config = &tracker.config;
            let fit = point_to_plane::settled(&source, &target, turned(side + off), &config.gates_mm, config.iterations_per_gate);
            let error = |pose: &Transform| pose.rotation.angle_between(turned(side).rotation).to_degrees();
            stopped = stopped.max(error(&fit.pose));
            left = left.max(error(&tracker.beside(&source, &target, fit, 0.5).pose));
        }
    }
    assert!(stopped > 3., "the plain fit is off by up to {stopped} degrees, so the case tests nothing");
    assert!(left < 1., "{left} degrees off, {stopped} before");
}

/// After five seconds the scanner sees a desk like the one of the pass, but without its big block,
/// or with one that was not there when the pass looked at that place. It is another desk.
#[test]
fn a_place_that_the_depth_contradicts_is_refused() {
    let block = |there: bool| {
        let mut blocks = vec![[30., -30., 20., 20., 12.], [52., 10., 10., 24., 18.], [20., 14., 14., 12., 9.]];
        if there {
            blocks.push([64., -40., 26., 40., 30.]);
        }
        plate(table(blocks))
    };
    for (before, after) in [(block(true), block(false)), (block(false), block(true))] {
        let mut pass = Pass::new(false);
        let path = |ms: u64| at_x(35. + ms.min(1950) as f32 * 0.01);
        pass.track(&before, 0, 2000, path);
        let same = pass.found(&before, 7000, 50, 3, path);
        assert!(same.is_some_and(|(_, mm, _)| mm < 1.), "the same desk: {same:?} {}", pass.reason());
        let other = pass.found(&after, 14_000, 50, 8, path);
        assert!(other.is_none(), "{other:?}");
    }
}

/// A return far from the last pose needs about the support that the pass had. A strip of the view can
/// look like many things.
#[test]
fn a_strip_of_the_view_is_no_far_return() {
    let scene = plate(ground);
    let mut pass = Pass::new(false);
    pass.track(&scene, 0, 4000, |ms| at_x(ms as f32 * 0.03));
    let there = at_x(20.);
    let (whole, depth) = view(&scene, &there, 5, 0.1);
    let mut strip = PointCloud::new();
    whole.points.iter().filter(|p| p.position[2].abs() < 11.).for_each(|p| strip.push(*p));
    for (cloud, back) in [(&strip, false), (&whole, true)] {
        let mut state = TrackingState::Lost;
        for i in 0..4 {
            let ms = if back { 12_000 } else { 9000 } + 50 * i;
            pass.tracker.set_frame_context(ms, ms, false);
            state = pass.tracker.register_with(cloud, Some(&depth), None).state;
            if state != TrackingState::Lost {
                break;
            }
        }
        assert_eq!(state != TrackingState::Lost, back, "{}", pass.reason());
        assert!(back || pass.reason() == "support", "{}", pass.reason());
    }
}

/// A platter stopped by hand; the two sides of the part differ by a millimetre or two, or by a tenth.
/// Compared with what the pass's own frames fit like both are a lot.
#[test]
fn nearly_like_sides_are_told_apart_by_the_passs_own_residual() {
    for mm in [0.8, 0.1] {
        let scene = post(|a| twin(a) + mm * (a - 1.).cos());
        let mut pass = Pass::new(true);
        pass.track(&scene, 0, 36_500, turning);
        let found = pass.found(&scene, 48_000, 50, 20, |_| turned(30.));
        assert!(found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 1.), "{mm} mm: {found:?} {}", pass.reason());
    }
}

/// Where a second start is needed: the scanner stops from one frame to the next, and the pattern
/// repeats at less than twice the step.
#[test]
fn a_sudden_stop_does_not_carry_the_motion_on() {
    let wave = std::f32::consts::TAU / 34.;
    let scene = plate(|x, z| 3. * (wave * x).sin() + 0.6 * (0.05 * x + 0.02 * z).sin() + 2. * (0.09 * z).sin());
    let mut pass = Pass::new(false);
    // One millimetre more on every frame, up to 23.
    let path = |ms: u64| at_x(-85. + (ms / 50 * (ms / 50 + 1) / 2) as f32);
    pass.track(&scene, 0, 1200, path);
    for i in 0..5 {
        let error = pass.see(1200 + 50 * i, &scene, &path(1150));
        assert!(error.is_some_and(|(mm, _)| mm < 2.), "frame {i}: {error:?} {}", pass.reason());
    }
}

/// The table of the pass, and after a loss one with something else on it. The table alone fits, and
/// that thing would stand just outside of what the pass has seen: nothing contradicts the place.
#[test]
fn a_table_does_not_say_where_on_it_the_scanner_is() {
    let known = plate(table(vec![[-25., -30., 25., 35., 18.], [8., 0., 22., 30., 26.], [15., -35., 23., 17., 12.]]));
    let other = plate(|x, z| (45. + 4. * (0.2 * x).sin() + 3. * (0.15 * z).cos()).min(50. * (x - 20.)).max(0.));
    for (away, speed) in [(3000u64, 0.025f32), (700, 0.11)] {
        // To the right and back, and lost on the way to the right again.
        let path = |ms: u64| {
            let there = 60. - (ms as f32 - 1200.).abs() * 0.05;
            at_x(if ms < 2400 { there } else { (ms - 2400) as f32 * speed })
        };
        let until = 2400 + ((15. / speed) as u64).next_multiple_of(50);
        let mut pass = Pass::new(false);
        pass.track(&known, 0, until, path);
        // Nothing in reach.
        let far = plate(|x, _| x - 150.);
        assert!(pass.see(until, &far, &at_x(0.)).is_none());
        let found = pass.found(&other, until + away, 50, 10, |_| at_x(0.));
        assert!(found.is_none(), "{away} ms: at {:?}, {found:?}", pass.tracker.current_pose.translation);
        let found = pass.found(&known, until + away + 3000, 50, 4, |_| at_x(20.));
        assert!(found.is_some_and(|(_, mm, _)| mm < 2.), "{away} ms: {found:?} {}", pass.reason());
    }
}

/// Back 80 mm from where the pass was lost, half beyond what it has seen. The table fits much better
/// in a dozen other places, but only what stands on it tells where the scanner is.
#[test]
fn the_table_does_not_hide_the_place_of_what_stands_on_it() {
    let blocks = table(vec![[-88., -30., 16., 35., 14.], [-68., 0., 11., 30., 10.]]);
    let scene = plate(|x, z| {
        let pin = |i: i32| {
            let at = Vec3::new(-52. + 21. * i as f32, 0., 32. * (2.4 * i as f32).sin());
            (24. - 4. * Vec3::new(x, 0., z).distance(at)).clamp(0., 12.)
        };
        (0..14).map(pin).fold(blocks(x, z), f32::max)
    });
    let mut pass = Pass::new(false);
    let path = |ms: u64| at_x(94. - (ms as f32 - 4800.).abs() * 0.03);
    pass.track(&scene, 0, 7600, path);
    let found = pass.found(&scene, 7600 + 3167, 50, 6, path);
    assert!(found.is_some_and(|(_, mm, _)| mm < 2.), "{found:?} {}", pass.reason());
}

/// Half a second without frames over a pattern that repeats: two places fit alike, and the frame
/// does not say which.
#[test]
fn like_places_after_a_short_loss_stay_open() {
    let wave = std::f32::consts::TAU / 30.;
    let scene = plate(|x, z| 4. * (wave * x).sin() + 3. * (0.09 * z).sin());
    let mut pass = Pass::new(false);
    pass.track(&scene, 0, 2000, |ms| at_x(-60. + 0.06 * ms as f32));
    pass.track(&scene, 2000, 3000, |ms| at_x(60. - 0.06 * (ms - 2000) as f32));
    for i in 0..4 {
        let found = pass.see(3600 + 50 * i, &scene, &at_x(-15.));
        assert!(found.is_none(), "frame {i}: {found:?}");
        assert_eq!(pass.reason(), "ambiguous");
        assert!(!pass.relocalized, "nothing is found yet");
    }
}

/// Uneven ground.
fn ground(x: f32, z: f32) -> f32 {
    8. * (0.05 * x).sin() * (0.07 * z + 0.01 * x).cos() + 6. * (0.0004 * x * x).sin()
}

/// Far from the last pose. The pass looked through the place where now a block stands.
#[test]
fn a_thing_where_the_pass_saw_through_refuses_a_far_place() {
    let before = plate(ground);
    let after = plate(|x, z| ground(x, z) + (5. * (16. - (x - 25.).abs().max((z - 5.).abs()))).clamp(0., 25.));
    for (scene, back) in [(&after, false), (&before, true)] {
        let mut pass = Pass::new(false);
        pass.track(&before, 0, 4000, |ms| at_x(30. + 0.025 * ms as f32));
        let found = pass.found(scene, 9000, 50, 6, |_| at_x(32.));
        assert_eq!(found.is_some(), back, "{found:?} {}", pass.reason());
        assert!(back || pass.reason() == "conflict", "{}", pass.reason());
    }
}

/// Lost for a third of a second. One frame fits far to the left, the next one far to the right: no
/// scanner moves like that, and nobody knows which of the two is wrong.
#[test]
fn a_place_after_a_short_loss_needs_a_frame_that_follows_it() {
    let scene = plate(ground);
    let mut pass = Pass::new(false);
    pass.track(&scene, 0, 4000, |ms| at_x(-60. + 0.05 * ms as f32));
    let far = plate(|x, _| x - 150.);
    pass.track(&scene, 4000, 5000, |ms| at_x(140. - 0.05 * (ms - 4000) as f32));
    assert!(pass.see(5000, &far, &at_x(0.)).is_none());
    assert!(pass.see(5300, &scene, &at_x(20.)).is_none(), "one frame far from the last pose is not enough");
    assert_eq!(pass.reason(), "confirming");
    let other = pass.see(5350, &scene, &at_x(140.));
    assert!(other.is_none(), "{other:?}");
    let found = pass.found(&scene, 5400, 50, 4, |_| at_x(20.));
    assert!(found.is_some_and(|(_, mm, _)| mm < 1.), "{found:?} {}", pass.reason());
}

/// An almost round jar comes back 20 degrees on. Its frames stop beside the best place, where they
/// fit too badly.
#[test]
fn a_round_part_comes_back() {
    let scene = post(|a| 32. + 0.35 * (3. * a).sin() + 0.25 * (7. * a).cos());
    let mut pass = Pass::new(true);
    for ms in (0..2000).step_by(50) {
        assert!(pass.see(ms, &scene, &turning(ms)).is_some());
    }
    let found = pass.found(&scene, 4000, 50, 6, turning);
    assert!(found.is_some_and(|(_, _, deg)| deg < 2.), "{found:?} {}", pass.reason());
}

/// By hand round a vase whose other sides the pass has not seen. The best of many fits next to a
/// wrong place is smooth enough to pass, but no place is right.
#[test]
fn a_side_of_a_round_part_that_the_pass_does_not_know_stays_lost() {
    for (wave, from) in [(0.7, 100.), (0.7, 180.), (1.2, 180.), (1.2, 220.)] {
        let scene = post(|a| 32. + wave * (3. * a).sin() + 0.25 * (7. * a).cos());
        let mut pass = Pass::new(false);
        pass.noise = 1.;
        for ms in (0..2000).step_by(50) {
            pass.see(ms, &scene, &turned(0.02 * ms as f32));
        }
        let found = pass.found(&scene, 7000, 50, 6, |ms| turned(from + (ms - 7000) as f32 * 0.005));
        assert!(found.is_none(), "{wave} mm, from {from}: {found:?}");
    }
}

/// The scanner comes back at the other side of a part. That side looks like the one it was at, but
/// has no rib: the place of the last pose fits a little worse than usual, and the depth contradicts
/// it a little. That is not a thing taken away.
#[test]
fn the_other_side_of_a_part_is_not_the_last_one_with_a_small_change() {
    for rib in [10., 12.] {
        let scene = post(|a| twin(a) + 0.2 * (3. * a - 1.).cos() + rib * (-((a - 5.3) / 0.09).powi(2)).exp());
        let mut pass = Pass::new(false);
        pass.noise = 1.;
        pass.track(&scene, 0, 2000, |ms| turned(0.02 * ms as f32));
        let found = pass.found(&scene, 7000, 50, 6, |ms| turned(219. + (ms - 7000) as f32 * 0.005));
        assert!(found.is_none(), "{rib} mm: {found:?}");
        assert_eq!(pass.reason(), "conflict");
    }
}

/// Continue Pass at the edge of what the pass knows. Elsewhere there is a group of blocks like the
/// one in view, but for one of them: more of the frame fits there, though worse.
#[test]
fn continue_pass_does_not_take_the_weaker_place() {
    let group = |x: f32| [[x, -30., 14., 26., 16.], [x + 22., 6., 20., 22., 24.], [x + 48., -26., 12., 40., 12.]];
    let mut blocks = Vec::from(group(-70.));
    blocks.extend(group(130.));
    // The one that is missing there.
    blocks.push([-38., -28., 14., 20., 20.]);
    blocks.extend((0..9).map(|i| [16. + 12.5 * i as f32, 30. * (2.4 * i as f32).sin(), 7., 7., 11.]));
    let scene = plate(table(blocks));
    let mut pass = Pass::new(false);
    pass.track(&scene, 0, 7200, |ms| at_x(0.022 * ms as f32));
    let data: Vec<_> = pass.tracker.keyframes().iter().map(|k| k.to_data()).collect();
    for x in [-35f32, -30., -25., -20.] {
        let keyframes = data.iter().cloned().map(Keyframe::from_data).collect();
        let mut again = Pass::new(false);
        again.tracker = Tracker::from_keyframes(TrackerConfig::default(), keyframes);
        again.first = Some(at_x(0.));
        again.frame = 1000;
        assert!(again.tracker.begin_locating());
        let found = again.found(&scene, 60_000, 50, 12, |_| at_x(x));
        assert!(found.is_none_or(|(_, mm, _)| mm < 1.), "{x}: {found:?}");
        assert!(found.is_some() || x < -20., "{x}: {}", again.reason());
    }
}

/// During a pause the platter was turned by hand to the side that looks like the last one. Its rate
/// must not decide between the two then.
#[test]
fn after_a_pause_the_rate_does_not_decide_between_like_sides() {
    let scene = post(|a| twin(a) + 0.05 * (a - 1.).cos());
    for paused in [true, false] {
        let mut pass = Pass::new(true);
        pass.track(&scene, 0, 22_000, turning);
        if paused {
            pass.tracker.note_pause();
        }
        // Without a pause the platter went on as before.
        let from = if paused { 40. } else { 270. };
        let found = pass.found(&scene, 27_000, 50, 8, |ms| turned(from + (ms - 27_000) as f32 * 0.01));
        assert_eq!(found.is_none(), paused, "{found:?} {}", pass.reason());
        assert!(!paused || pass.reason() == "ambiguous");
    }
}

/// Points in one row, and nothing else to hold the frame but the turn about that row: no point
/// moves with it, so there is no motion per millimetre.
#[test]
fn a_turn_that_moves_no_point_is_no_motion() {
    let row = |i: i32| {
        let a = 0.7 * i as f32;
        let normal = Vec3::new(a.cos(), a.sin(), if i % 2 == 0 { 0.5 } else { -0.5 }).normalize();
        (Vec3::new(0., 250., 2. * i as f32), normal)
    };
    let source: Surface = (-15..15).map(row).collect();
    let target = PlaneTarget::new(source.iter().map(|p| p.0).collect(), source.iter().map(|p| p.1).collect());
    let mut tracker = Tracker::new();
    tracker.set_turntable_turn_limit(true);
    let fit = point_to_plane::settled(&source, &target, Transform::default(), &[4., 2.], 10);
    assert_eq!(fit.inliers, source.len());
    let pose = tracker.beside(&source, &target, fit, 0.5).pose;
    assert!(pose.translation.length() < 0.01, "{pose:?}");
    // Whatever else gives a pose that is none: it fits nowhere, and the search goes on.
    let nowhere = Transform::from_translation(Vec3::splat(f32::NAN));
    assert_eq!(point_to_plane::settled(&source, &target, nowhere, &[4., 2.], 10).inliers, 0);
}

/// Stop and Continue, discarded frames and a device clock that starts again: the platter was
/// touched, or its last turn belongs to frames that are gone.
#[test]
fn the_platters_turn_is_forgotten_with_the_frames_it_was_measured_on() {
    let scene = post(uneven);
    type Reset = fn(&mut Tracker);
    let resets: [(&str, Reset); 3] = [
        ("Continue Pass", |t| assert!(t.begin_locating())),
        ("discarded frames", |t| t.discard_from(t.keyframes()[t.keyframes().len() / 2].id)),
        ("a new clock", |t| t.set_frame_context(0, 10, false)),
    ];
    for (what, reset) in resets {
        let mut pass = Pass::new(true);
        pass.track(&scene, 100, 4000, turning);
        pass.tracker.paused_ms = 700;
        pass.tracker.note_pause();
        reset(&mut pass.tracker);
        let t = &pass.tracker;
        assert!(t.platter.is_none(), "{what}: the rate");
        assert_eq!(t.turn_history.as_ref().map(|h| h.len()), Some(0), "{what}: the turns it is measured on");
        assert_eq!((t.paused_ms, t.pause_from), (0, None), "{what}: the pause");
    }
}

/// Continue Pass a second and a half after Stop, with the part put down another way round. The step
/// between the two sessions is no turn of the platter.
#[test]
fn the_step_to_the_next_session_is_no_turn_of_the_platter() {
    let scene = post(uneven);
    let mut pass = Pass::new(true);
    pass.track(&scene, 0, 36_000, turning);
    assert!(pass.tracker.begin_locating());
    let path = |ms: u64| turned(150. + (ms - 37_450) as f32 * 0.01);
    let found = pass.found(&scene, 37_450, 50, 8, path);
    let (i, ..) = found.unwrap_or_else(|| panic!("lost: {}", pass.reason()));
    for ms in (37_500 + i * 50..41_000).step_by(50) {
        assert!(pass.see(ms, &scene, &path(ms)).is_some_and(|(_, deg)| deg < 1.), "at {ms} ms");
        let history = pass.tracker.turn_history.as_ref().unwrap();
        let turned = history.front().zip(history.back()).map_or(0., |(a, b)| a.1.angle_between(b.1).to_degrees());
        assert!(turned < 32., "at {ms} ms: {turned} degrees in {} ms", TURN_WINDOW_MS);
    }
}

/// The device clock goes back while the pass is lost, but not to before its last pose. A place
/// found by the old clock is not kept until the new one catches up.
#[test]
fn a_clock_that_goes_back_during_a_loss_forgets_the_places() {
    let scene = plate(ground);
    let far = plate(|x, _| x - 200.);
    let mut pass = Pass::new(false);
    pass.track(&scene, 100, 1100, |ms| at_x(0.03 * ms as f32));
    assert!(pass.see(5000, &scene, &at_x(20.)).is_none());
    assert!(pass.tracker.has_pending_return(), "{}", pass.reason());
    assert!(pass.see(3000, &far, &at_x(0.)).is_none());
    assert!(!pass.tracker.has_pending_return());
    // The same while Continue Pass looks for its place.
    assert!(pass.tracker.begin_locating());
    assert!(pass.see(50_000, &scene, &at_x(20.)).is_none());
    assert!(!pass.tracker.returns.located.is_empty(), "{}", pass.reason());
    assert!(pass.see(100, &far, &at_x(0.)).is_none());
    assert!(pass.tracker.returns.located.is_empty());
}

/// The device clock goes back into the time of a loss, on a turntable, and the part was turned on
/// meanwhile. Its two sides look alike: neither is taken only because the clock changed.
#[test]
fn a_clock_that_goes_back_during_a_loss_does_not_choose_a_side() {
    let scene = post(twin);
    let empty = plate(|x, _| x - 200.);
    for turn in [90f32, 120., 290.] {
        let mut pass = Pass::new(true);
        pass.track(&scene, 0, 36_500, turning);
        assert!(pass.see(50_000, &empty, &turned(0.)).is_none());
        for i in 0..8 {
            let ms = 40_000 + 50 * i;
            let found = pass.see(ms, &scene, &turned(4.5 + turn + 0.5 * i as f32));
            assert!(found.is_none_or(|(_, deg)| deg < 1.), "{turn} degrees, frame {i}: {found:?}");
        }
        assert!(pass.tracker.turn_measured(), "the platter's rate stays");
    }
}

/// Full-field HD with markers over USB places the depth of a frame when the next one is there. The
/// step back to its time is no new clock, and it does not end a pause.
#[test]
fn a_frame_that_waited_is_no_clock_that_goes_back() {
    let mut pass = Pass::new(true);
    pass.track(&post(uneven), 100, 4000, turning);
    let t = &mut pass.tracker;
    let turns = t.turn_history.as_ref().map(|h| h.len());
    t.set_frame_context(100, 4000, false);
    t.set_waiting_frame_context(99, 3950);
    t.set_frame_context(100, 4000, false);
    t.note_pause();
    t.set_waiting_frame_context(99, 3950);
    t.set_frame_context(101, 5000, false);
    assert!(t.platter.is_some() && t.last_accepted.is_some());
    assert_eq!(t.turn_history.as_ref().map(|h| h.len()), turns);
    assert_eq!(t.paused_ms, 1000);
}

/// A pass whose stored views are tried in three groups. During a pause the platter was turned by
/// hand to the side that looks like the last one, or it only stood still. Only the views of one of
/// the groups lead to that other side. After five seconds the platter's rate excludes it, after
/// twelve it does not.
#[test]
fn a_side_that_only_some_frames_look_at_stays_in_question() {
    for (alike, scene) in [(true, post(|a| twin(a) + 0.02 * (a - 1.).cos())), (false, post(uneven))] {
        for (group, paused) in [(0u64, 5000u64), (1, 5000), (2, 5000), (0, 12_000), (1, 12_000), (2, 12_000)] {
            let mut pass = Pass::new(true);
            pass.track(&scene, 0, 2000, turning);
            for deg in (0..360).step_by(10) {
                let pose = turned(deg as f32);
                let (seen, _) = view(&scene, &pose, 500 + deg, 0.1);
                let seen: Vec<_> = seen.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).collect();
                pass.tracker.registration_model_add(&pose, &seen, None);
            }
            // Views of the two halves of the part, most of them from too far up to lead anywhere.
            let like = pass.tracker.keyframes().last().unwrap().to_data();
            let views = (0..192u64).map(|id| {
                let side = if id / 64 == group { 180. } else { 0. };
                let mut pose = turned(side + 10. * (id % 8) as f32);
                pose.translation.z += 35. * (id / 8 % 8 + if id / 64 == (group + 2) % 3 { 8 } else { 0 }) as f32;
                Keyframe::from_data(KeyframeData { id, pose, ..like.clone() })
            });
            pass.tracker.keyframes = views.collect();
            assert_eq!(Tracker::screening_frames(pass.tracker.view_starts(&[(CENTRE, Vec3::Y)]).len()), 3);
            pass.tracker.note_pause();
            let from = if alike { 199.5 } else { 19.5 };
            let start = 1950 + paused;
            let found = pass.found(&scene, start, 50, 12, |ms| turned(from + (ms - start) as f32 * 0.01));
            let what = format!("group {group}, {paused} ms: {found:?} {}", pass.reason());
            if alike {
                assert!(found.is_none() && pass.reason() == "ambiguous", "{what}");
            } else {
                assert!(found.is_some_and(|(i, mm, deg)| i >= 2 && mm < 5. && deg < 1.), "{what}");
            }
        }
    }
}

/// A place carried from before a pause has already seen the frames a return needs when the
/// pause's frames come: no place is taken before every group of stored views was tried
/// (`choose_return`'s `untried`), though the frames rule alone would let it through.
#[test]
fn a_carried_place_waits_for_every_group_of_stored_views() {
    let scene = post(uneven);
    let mut pass = Pass::new(true);
    pass.track(&scene, 0, 2000, turning);
    for deg in (0..360).step_by(10) {
        let pose = turned(deg as f32);
        let (seen, _) = view(&scene, &pose, 500 + deg, 0.1);
        let seen: Vec<_> = seen.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).collect();
        pass.tracker.registration_model_add(&pose, &seen, None);
    }
    // Stored views of the side in view, in two groups (one group is tried on a frame).
    let like = pass.tracker.keyframes().last().unwrap().to_data();
    let views = (0..120u64).map(|id| {
        let mut pose = turned(19.5 + 10. * (id % 8) as f32);
        pose.translation.z += 35. * (id / 8) as f32;
        Keyframe::from_data(KeyframeData { id, pose, ..like.clone() })
    });
    pass.tracker.keyframes = views.collect();
    assert_eq!(Tracker::screening_frames(pass.tracker.view_starts(&[(CENTRE, Vec3::Y)]).len()), 2);
    // Lost before the pause is noted, the platter going on at its rate: the frame fits, is
    // carried, and waits for a second one (the frames rule alone refuses it).
    assert!(pass.see(3450, &scene, &turned(34.5)).is_none(), "lost: {}", pass.reason());
    assert_eq!(pass.reason(), "confirming", "carried, waiting for a second frame");
    pass.tracker.note_pause();
    // The platter stands still during the pause. On the first paused frame the carried place has
    // the frames a return needs, but only one of the two groups is tried: no return yet.
    let found = pass.found(&scene, 3500, 50, 6, |_| turned(34.5));
    assert!(found.is_some_and(|(i, mm, deg)| i >= 1 && mm < 5. && deg < 1.), "{found:?} {}", pass.reason());
}

/// A part that the pass knows from every side is turned by hand during a pause of three seconds,
/// further than the platter turns in that time.
#[test]
fn a_part_turned_by_hand_in_a_short_pause_comes_back() {
    let scene = post(uneven);
    for side in [130f32, 220., 300.] {
        let mut pass = Pass::new(true);
        pass.track(&scene, 0, 36_500, turning);
        pass.tracker.note_pause();
        let found = pass.found(&scene, 39_500, 50, 12, |ms| turned(side + (ms - 39_500) as f32 * 0.01));
        assert!(found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 1.), "{side}: {found:?} {}", pass.reason());
    }
}

/// The same with a part whose two sides look alike: knowing every side does not tell which one it is.
/// Only frames that fit one of them clearly better than the other do.
#[test]
fn like_sides_stand_against_each_other_after_a_pause() {
    let scene = post(|a| twin(a) + 0.05 * (a - 1.).cos());
    for side in [4.5f32, 184.5] {
        for paused in [5000u64, 12_000] {
            let mut pass = Pass::new(true);
            pass.track(&scene, 0, 36_500, turning);
            pass.tracker.note_pause();
            for i in 0..12 {
                let ms = 36_450 + paused + 50 * i;
                if let Some((_, deg)) = pass.see(ms, &scene, &turned(side + 0.5 * i as f32)) {
                    assert!(deg < 1., "{side}, {paused} ms, frame {i}: {deg} degrees off");
                    break;
                }
                // After twelve seconds the platter may have come to either side by itself.
                assert!(paused > 5000 || pass.reason() == "ambiguous", "{side}, frame {i}: {}", pass.reason());
            }
        }
    }
}

/// Continue Pass on a turntable takes an almost round jar where it fits best, not where a frame that
/// was started a few degrees off stops.
#[test]
fn continue_pass_takes_the_better_place_beside_the_first_fit() {
    let scene = post(|a| 32. + 0.35 * (3. * a).sin() + 0.25 * (7. * a).cos());
    let target = PlaneTarget::new(scene.iter().map(|p| p.0).collect(), scene.iter().map(|p| p.1).collect());
    for table in [true, false] {
        let mut left = 0f32;
        for (side, off) in [(0f32, 6f32), (50., -6.), (130., 6.), (210., -6.), (300., 6.)] {
            let (cloud, _) = view(&scene, &turned(side), 7, 0.15);
            let oriented = cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal)));
            let source: Vec<_> = VoxelMap::from_points(2.5, oriented).surfels().iter().map(|s| (s.position, s.normal)).collect();
            let mut tracker = Tracker::new();
            tracker.set_turntable_turn_limit(table);
            let mut step = || tracker.locate_step(&source, &target, None, vec![(turned(side + off), true)], 1);
            assert!(matches!(step(), Located::Candidate(..)), "{side}");
            let Located::Lock(fit, _) = step() else { panic!("{side}: not locked") };
            left = left.max(fit.pose.rotation.angle_between(turned(side).rotation).to_degrees());
        }
        assert!(if table { left < 1. } else { left > 3. }, "table {table}: {left} degrees off");
    }
}

/// The platter was stopped with the capture. Something small was put beside the part meanwhile, and
/// the frames are a little noisier than before: the pass goes on. This passes without the wider limit
/// for contradictions on a turntable too; no scene was found that needs it.
#[test]
fn a_thing_put_on_a_stopped_platter_does_not_keep_the_pass_lost() {
    let mut pass = Pass::new(true);
    pass.noise = 1.;
    let path = |ms: u64| compose(&turned(ms.min(1950) as f32 * 0.005), &at_x(35.));
    pass.track(&desk(0.), 0, 2000, path);
    pass.tracker.note_pause();
    pass.noise = 1.25;
    let found = pass.found(&desk(20.), 7000, 50, 5, path);
    assert!(found.is_some_and(|(_, mm, deg)| mm < 1. && deg < 1.), "{found:?} {}", pass.reason());
}

/// Turned by hand during a pause of two seconds: that turn does not tell how fast the platter goes on,
/// although the frames before it are not older than those that its rate is measured on.
#[test]
fn a_turn_by_hand_in_a_pause_is_no_turn_of_the_platter() {
    let scene = post(uneven);
    let mut pass = Pass::new(true);
    pass.track(&scene, 0, 36_500, turning);
    pass.tracker.note_pause();
    let path = |ms: u64| turned(150. + (ms - 38_450) as f32 * 0.01);
    let found = pass.found(&scene, 38_450, 50, 12, path);
    let (i, _, deg) = found.unwrap_or_else(|| panic!("lost: {}", pass.reason()));
    assert!(deg < 1., "{deg} degrees off");
    for ms in (38_500 + i * 50..41_500).step_by(50) {
        assert!(pass.see(ms, &scene, &path(ms)).is_some_and(|(_, deg)| deg < 1.), "at {ms} ms");
        let rate = 1000. * pass.tracker.platter.as_ref().map_or(0., |p| p.rate());
        assert!((8. ..12.).contains(&rate), "at {ms} ms: {rate} degrees a second");
    }
}

/// A post with `n` flat sides, 28 mm from its axis.
pub(super) fn prism(n: f32) -> impl Fn(f32) -> f32 {
    move |a| {
        let step = std::f32::consts::TAU / n;
        (28. / (a.rem_euclid(step) - step / 2.).cos()).min(35.)
    }
}

/// A reopened pass that saw `scene` over `arc` degrees, about to be continued.
fn reopened(scene: &[(Vec3, Vec3)], arc: u64, noise: f32) -> Pass {
    let mut pass = Pass::new(false);
    pass.noise = noise;
    for i in 0..=arc {
        pass.see(i * 50, scene, &turned(i as f32));
    }
    let keyframes = pass.tracker.keyframes().iter().map(|k| Keyframe::from_data(k.to_data())).collect();
    let mut again = Pass::new(false);
    again.noise = noise;
    again.tracker = Tracker::from_keyframes(TrackerConfig::default(), keyframes);
    again.first = Some(turned(0.));
    again.frame = 5000;
    assert!(again.tracker.begin_locating());
    again
}

/// Every frame discarded after a Continue Pass that had not found its place: what comes next starts
/// the pass anew. The search stayed on and looked for the place in its own first frame.
#[test]
fn discarding_every_frame_ends_the_search_of_continue_pass() {
    let plain = cylinder(32., 64., |_| 0.);
    let mut pass = reopened(&plain, 100, 0.1);
    let flags: Vec<_> = pass.tracker.keyframes().iter().map(|k| (k.id, true)).collect();
    pass.tracker.set_discarded_many(&flags);
    assert!(!pass.tracker.begin_locating(), "nothing is left to locate against");
    pass.first = None;
    pass.see(100_000, &plain, &turned(90.));
    let second = pass.see(100_050, &plain, &turned(89.8));
    assert_eq!(pass.tracker.state, TrackingState::Tracking, "{second:?} {}", pass.reason());
}

/// Where a continued pass goes on when the scanner is at `side` (degrees) and moves on slowly.
fn continued(pass: &mut Pass, scene: &[(Vec3, Vec3)], side: f32, frames: u64) -> Option<(u64, f32, f32)> {
    pass.found(scene, 100_000, 50, frames, |ms| turned(side - (ms - 100_000) as f32 * 0.004))
}

/// Continue Pass with the scanner at a side that the pass has not seen. No two sides are alike, but
/// one that it knows fits well enough for the gates alone: 57 to 179 degrees off, until 2026-12-25.
#[test]
fn continue_pass_at_an_unknown_side_takes_no_other_one() {
    let scene = post(uneven);
    for (arc, noise, side) in [(40, 0.1, 247.), (40, 0.1, 307.), (40, 0.8, 187.), (100, 0.1, 247.), (100, 0.8, 187.)] {
        let mut pass = reopened(&scene, arc, noise);
        let found = continued(&mut pass, &scene, side, 8);
        assert!(found.is_none(), "{arc}, {noise} mm, {side}: {found:?}");
        assert!(["conflict", "residual", "flat"].contains(&pass.reason()), "{}", pass.reason());
        // Back at a side that it knows it goes on.
        let found = continued(&mut pass, &scene, 20., 8);
        assert!(found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 1.), "{arc}, {noise} mm: {found:?} {}", pass.reason());
    }
}

/// A box looks alike from every side, and which one is in view is not known after a stop: the pass
/// is not continued by its shape, and the status says why.
#[test]
fn continue_pass_does_not_choose_between_the_sides_of_a_box() {
    let scene = post(prism(4.));
    for side in [187., 247.] {
        let mut pass = reopened(&scene, 100, 0.8);
        let found = continued(&mut pass, &scene, side, 8);
        assert!(found.is_none(), "{side}: {found:?}");
        assert_eq!(pass.reason(), "alike");
        let (cloud, depth) = view(&scene, &turned(side), 7, 0.8);
        let status = pass.tracker.register_with(&cloud, Some(&depth), None);
        assert!(status.locating && status.sides_alike);
        // Poses from markers do tell.
        let hint = PoseHint { pose: turned(20.), kind: HintKind::Fixed };
        let (cloud, depth) = view(&scene, &turned(20.), 8, 0.8);
        let status = [0; 2].map(|_| pass.tracker.register_with(&cloud, Some(&depth), Some(hint)));
        assert!(!status[1].locating && !status[1].sides_alike);
    }
}

/// A pass that has not gone round the part, continued at a side that it never saw. That side looks
/// like one it knows but for a rib, and nothing in the pass says that there are such sides: the
/// place passed every gate a quarter turn off, until 2026-12-26.
#[test]
fn continue_pass_at_an_unseen_side_takes_no_side_that_looks_like_it() {
    let scene = post(|a| prism(4.)(a) + 6. * (-((a - 2.2) / 0.12).powi(2)).exp());
    for (arc, noise, side) in [(40, 0.1, 127.), (40, 0.8, 67.), (40, 0.8, 127.), (40, 0.8, 187.), (40, 0.8, 307.)] {
        let mut pass = reopened(&scene, arc, noise);
        let found = continued(&mut pass, &scene, side, 12);
        assert!(found.is_none(), "{arc}, {noise} mm, {side}: {found:?}");
        // Back at a side that it knows it goes on.
        let found = continued(&mut pass, &scene, 20., 8);
        assert!(found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 1.), "{arc}, {noise} mm: {found:?} {}", pass.reason());
    }
}

/// Measures how often a continued pass goes on in the right place, in a wrong one or not at all, by
/// part, for sides that it knows and others (`EVAL_ROWS=1`: every wrong place).
#[test]
#[ignore = "measurement"]
fn continue_pass_in_numbers() {
    use rayon::prelude::*;
    type Section = Box<dyn Fn(f32) -> f32 + Sync>;
    let shapes: Vec<(&str, Section)> = vec![
        ("uneven", Box::new(uneven)),
        ("twin", Box::new(twin)),
        ("box", Box::new(prism(4.))),
        ("box, rib", Box::new(|a| prism(4.)(a) + 6. * (-((a - 2.2) / 0.12).powi(2)).exp())),
        ("jar", Box::new(|a| 32. + 0.7 * (3. * a).sin() + 0.25 * (7. * a).cos())),
        ("vase", Box::new(|a| 32. + 2.5 * (3. * a).sin() + 0.8 * (7. * a).cos())),
        ("mug", Box::new(|a| 32. + 12. * (-((a - 1.) / 0.16).powi(2)).exp())),
    ];
    let mut cases = Vec::new();
    for (name, section) in &shapes {
        for arc in [40, 100, 180] {
            for noise in [0.1, 0.8] {
                cases.extend((0..6).map(|side| (*name, section, arc, noise, side as f32 * 60. + 7.)));
            }
        }
    }
    let rows: Vec<_> = cases
        .par_iter()
        .map(|&(name, section, arc, noise, side)| {
            let scene = post(section);
            let mut pass = reopened(&scene, arc, noise);
            let found = continued(&mut pass, &scene, side, 12);
            let class = match found {
                None => 2,
                Some((_, mm, deg)) if mm < 5. && deg < 3. => 0,
                _ => 1,
            };
            if class == 1 && std::env::var_os("EVAL_ROWS").is_some() {
                println!("wrong: {name}, seen over {arc}, {noise} mm, at {side}: {found:?}");
            }
            (name, side <= arc as f32 + 10., class)
        })
        .collect();
    let mut table = std::collections::BTreeMap::new();
    for (name, known, class) in rows {
        for name in [name, "all"] {
            table.entry((name, known)).or_insert([0; 3])[class] += 1;
        }
    }
    println!("part, side known: right / wrong / not found");
    for ((name, known), n) in table {
        println!("{name}, {known}: {} / {} / {}", n[0], n[1], n[2]);
    }
}

/// A round platter with `parts` standing on it: their section, place (mm off its centre) and height.
pub(super) fn platter(parts: &[(&dyn Fn(f32) -> f32, Vec3, f32)]) -> Surface {
    let floor = CENTRE - Vec3::Z * 33.;
    let mut points = Vec::new();
    for i in -90..=90 {
        for j in -90..=90 {
            let at = Vec3::new(i as f32, j as f32, 0.);
            if at.length() <= 90. {
                points.push((floor + at, Vec3::Z));
            }
        }
    }
    for &(section, at, height) in parts {
        points.retain(|(p, _)| {
            let d = *p - floor - at;
            d.length() > section(d.y.atan2(d.x))
        });
        for i in 0..360 {
            let a = (i as f32).to_radians();
            let (r, dr) = (section(a), (section(a + 0.01) - section(a - 0.01)) / 0.02);
            let out = Vec3::new(a.cos(), a.sin(), 0.);
            let normal = (out * r - Vec3::new(-a.sin(), a.cos(), 0.) * dr).normalize();
            points.extend((0..=height as usize).map(|z| (floor + at + Vec3::Z * z as f32 + out * r, normal)));
            let top = |k: usize| floor + at + Vec3::Z * height + out * r * k as f32 / 20.;
            points.extend((1..=20).filter(|k| i % (20 / k).max(1) == 0).map(|k| (top(k), Vec3::Z)));
        }
    }
    points
}

/// The scanner beside the platter, looking down on it, the platter turned by `deg`.
pub(super) fn above(deg: f32) -> Transform {
    compose(&turned(deg), &{
        let rotation = Quat::from_rotation_x(-35f32.to_radians());
        Transform { rotation, translation: CENTRE - rotation * CENTRE, scale: Vec3::ONE }
    })
}

/// Three things on a platter.
pub(super) fn three_things() -> Surface {
    let round = |r: f32| move |_: f32| r;
    platter(&[(&round(14.), Vec3::new(-18., 10., 0.), 45.), (&round(11.), Vec3::new(22., 14., 0.), 28.), (&|a| 0.4 * prism(4.)(a), Vec3::new(4., -24., 0.), 20.)])
}

/// A pass that saw `scene` on the platter over `arc` degrees, stored, and what continues it.
fn on_a_platter(scene: &Surface, turntable: bool, arc: u64, noise: f32) -> impl Fn() -> Pass + Sync {
    let new = move || {
        let mut pass = Pass::new(turntable);
        (pass.noise, pass.dense) = (noise, true);
        pass
    };
    let mut pass = new();
    for i in 0..=arc {
        pass.see(i * 50, scene, &above(i as f32));
    }
    let stored: Vec<_> = pass.tracker.keyframes().iter().map(|k| k.to_data()).collect();
    move || {
        let mut again = new();
        again.tracker = Tracker::from_keyframes(TrackerConfig::default(), stored.iter().map(|k| Keyframe::from_data(k.clone())).collect());
        again.tracker.set_turntable_turn_limit(turntable);
        (again.first, again.frame) = (Some(above(0.)), 5000);
        assert!(again.tracker.begin_locating());
        again
    }
}

/// Most of what the scanner sees is the platter, and that fits from every side. The things on it do
/// not: Continue Pass goes on at every side it knows, and at no other. (The first rule against sides
/// that look alike refused such a pass everywhere.)
#[test]
fn continue_pass_knows_its_sides_on_a_round_platter() {
    use rayon::prelude::*;
    let scene = three_things();
    [(false, 0.8), (true, 0.8), (true, 0.4)].par_iter().for_each(|&(turntable, noise)| {
        let again = on_a_platter(&scene, turntable, 130, noise);
        [(5., true), (65., true), (130., true), (200., false), (260., false)].par_iter().for_each(|&(side, known)| {
            let mut pass = again();
            let found = pass.found(&scene, 100_000, 50, 8, |ms| above(side - (ms - 100_000) as f32 * 0.004));
            let right = found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 2.);
            assert!(if known { right } else { found.is_none() }, "turntable {turntable}, {noise} mm, {side}: {found:?} {}", pass.reason());
            assert_ne!(pass.tracker.alike, Some(true));
        });
    });
}

/// [`continue_pass_in_numbers`] for parts on a platter.
#[test]
#[ignore = "measurement"]
fn continue_pass_on_a_platter_in_numbers() {
    use rayon::prelude::*;
    let round = |r: f32| move |_: f32| r;
    let scenes: Vec<(&str, Surface)> = vec![
        ("three things", three_things()),
        ("uneven", platter(&[(&|a| 0.8 * uneven(a), Vec3::ZERO, 40.)])),
        ("box", platter(&[(&|a| 0.9 * prism(4.)(a), Vec3::ZERO, 40.)])),
        ("box, off centre", platter(&[(&|a| 0.7 * prism(4.)(a), Vec3::new(25., 10., 0.), 40.)])),
        ("jar, small box", platter(&[(&round(24.), Vec3::ZERO, 40.), (&|a| 0.25 * prism(4.)(a), Vec3::new(38., 0., 0.), 12.)])),
    ];
    let mut cases = Vec::new();
    for (name, scene) in &scenes {
        for turntable in [false, true] {
            for arc in [40u64, 130, 200] {
                cases.extend([0.1f32, 0.8].map(|noise| (*name, scene, turntable, arc, noise)));
            }
        }
    }
    let rows: Vec<_> = cases
        .par_iter()
        .flat_map_iter(|&(name, scene, turntable, arc, noise)| {
            let again = on_a_platter(scene, turntable, arc, noise);
            let sides = [0., 0.25, 0.5, 0.75, 1.].map(|s| (s * arc as f32, true)).into_iter().chain([(arc as f32 + 70., false), (arc as f32 + 130., false)]);
            sides
                .map(|(side, known)| {
                    let mut again = again();
                    let found = again.found(scene, 100_000, 50, 12, |ms| above(side - (ms - 100_000) as f32 * 0.004));
                    // The pass itself is up to 6 mm off by then.
                    let class = match found {
                        None => 2,
                        Some((_, mm, deg)) if mm < 15. && deg < 5. => 0,
                        _ => 1,
                    };
                    if std::env::var_os("EVAL_ROWS").is_some() && (class == 1 || class == 2 && known) {
                        println!("{name}, turntable {turntable}, seen over {arc}, {noise} mm, at {side}: {found:?} {} {:?}", again.reason(), again.tracker.alike);
                    }
                    (name, turntable, known, class)
                })
                .collect::<Vec<_>>()
        })
        .collect();
    let mut table = std::collections::BTreeMap::new();
    for (name, turntable, known, class) in rows {
        table.entry((name, turntable, known)).or_insert([0; 3])[class] += 1;
    }
    println!("scene, turntable, side known: right / wrong / not found");
    for ((name, turntable, known), n) in table {
        println!("{name}, {turntable}, {known}: {} / {} / {}", n[0], n[1], n[2]);
    }
}

/// An object in the hand: turned by `deg` as on a platter, then rolled in the picture.
fn held(deg: f32, roll: f32) -> Transform {
    compose(&turned(deg), &Transform::from_rotation_translation(Quat::from_rotation_y(roll.to_radians()), Vec3::ZERO))
}

/// Three seconds of a held object that turns by 30 degrees, then nothing for two seconds.
fn held_pass(scene: &Surface) -> Pass {
    let mut pass = Pass::new(false);
    pass.tracker.set_object_only(true);
    pass.track(scene, 0, 3000, turning);
    pass
}

/// No scanner held by hand is rolled about its line of sight, but an object in the hand is: a side
/// the pass knows is found again whichever way up it is held.
#[test]
fn a_held_object_comes_back_rolled_in_the_picture() {
    let scene = post(uneven);
    for roll in [0f32, 40., 90., 140., 180., 250.] {
        for deg in [5f32, 25.] {
            let mut pass = held_pass(&scene);
            let found = pass.found(&scene, 5000, 50, 12, |_| held(deg, roll));
            assert!(found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 1.5), "{deg} rolled {roll}: {found:?} {}", pass.reason());
        }
    }
}

/// An object that looks the same upside down: its shape cannot say which way up it came back.
#[test]
fn a_held_object_with_like_ends_is_not_placed_by_a_guess() {
    let half: Surface = post(uneven).into_iter().filter(|(p, _)| p.z > 0.).collect();
    let over = Quat::from_rotation_y(std::f32::consts::PI);
    let scene: Surface = half.iter().map(|&(p, n)| (CENTRE + over * (p - CENTRE), over * n)).chain(half.iter().copied()).collect();
    for roll in [0f32, 180.] {
        let mut pass = held_pass(&scene);
        let found = pass.found(&scene, 5000, 50, 30, |_| held(0., roll));
        assert!(found.is_none(), "rolled {roll}: {found:?}");
    }
}

/// Colour that is off by a little more in every frame. A shape that holds its place corrects it; on
/// a round one, which fits at every turn, colour stays the one to follow.
#[test]
fn the_shape_of_a_held_object_corrects_colour_where_it_can() {
    for (scene, holds) in [(post(uneven), true), (post(|_| 30.), false)] {
        let mut tracker = Tracker::new();
        tracker.set_object_only(true);
        let mut off = 0.;
        for i in 0..40u64 {
            let truth = turning(50 * i);
            let (cloud, depth) = view(&scene, &truth, i + 1, 0.1);
            tracker.set_frame_context(i + 1, 50 * i, true);
            let drifted = PoseHint { pose: turned(0.5 * i as f32 * 1.1), kind: HintKind::Fixed };
            let status = tracker.register_with(&cloud, Some(&depth), Some(drifted));
            assert_ne!(status.state, TrackingState::Lost, "frame {i}, holds {holds}");
            off = status.current_pose.rotation.angle_between(truth.rotation).to_degrees();
        }
        assert!(if holds { off < 0.3 } else { off > 1.5 }, "holds {holds}: {off:.2} degrees off");
    }
}

/// Continue Pass of a hand-turned Color pass (2026-12-27 combined review, finding 1): while
/// locating, the object-only rule "never on a round or flat view" must hold too. The stored views
/// fit a smooth cylinder at any turn, and the new session's colour estimator has no keyframes
/// yet, so without a colour pose a round view has no place. As Continue Pass of a shape-tracked
/// pass refuses a smooth round part ("alike"), the colour pass must refuse it here ("ambiguous"),
/// not lock by shape alone at a wrong turn and fuse there.
#[test]
fn a_continued_colour_pass_does_not_lock_a_round_view_by_shape_alone() {
    let scene = post(|_| 30.); // a smooth cylinder: its shape fits at every turn about its axis
    // The first session, on the object alone with Color: colour-built views at the truth poses.
    let mut tracker = Tracker::new();
    tracker.set_object_only(true);
    for i in 0..60u64 {
        let truth = turning(50 * i);
        let (cloud, depth) = view(&scene, &truth, i + 1, 0.1);
        tracker.set_frame_context(i + 1, 50 * i, true);
        let status = tracker.register_with(&cloud, Some(&depth), Some(PoseHint { pose: truth, kind: HintKind::Fixed }));
        assert_ne!(status.state, TrackingState::Lost, "frame {i}: {}", tracker.last_fit().loss_reason.unwrap_or(""));
    }
    assert!(tracker.keyframes().len() >= 2, "stored views: {}", tracker.keyframes().len());
    // Continue Pass: the scanner was put down and picked up, the object turned in the hand. The
    // new session's colour estimator has no keyframes yet, so no frame brings a pose hint.
    assert!(tracker.begin_locating());
    for (i, deg) in [40f32, 90., 140., 190., 240., 300.].iter().enumerate() {
        let truth = turned(*deg);
        let (cloud, depth) = view(&scene, &truth, 100 + i as u64, 0.1);
        tracker.set_frame_context(100 + i as u64, 3000 + 50 * i as u64, true);
        let status = tracker.register_with(&cloud, Some(&depth), None);
        assert!(
            status.state == TrackingState::Lost && !status.relocalized,
            "turned {deg} deg: placed {:.0} deg off (reason {})",
            status.current_pose.rotation.angle_between(truth.rotation).to_degrees(),
            tracker.last_fit().loss_reason.unwrap_or("")
        );
    }
}

/// The frame fits on a known side, but only half of that side is there: beside the object there is
/// nothing where the rest would have to be. (No depth beside it: the background is out of range.)
#[test]
fn a_known_side_that_would_stick_out_beside_the_object_is_no_place() {
    let whole = post(uneven);
    let upper: Surface = whole.iter().filter(|(p, _)| p.z > 0.).copied().collect();
    let ends_at = |z: f32| -> Option<BesideObject> { Some(std::sync::Arc::new(move |p: Vec3| (z + 8. - p.z).max(0.))) };
    for (scene, outline, placed) in [(&upper, None, true), (&upper, ends_at(-8.), false), (&whole, ends_at(-40.), true)] {
        let mut pass = held_pass(&whole);
        pass.tracker.set_beside_object(outline);
        let mut reasons = Vec::new();
        let found = (0..20).find_map(|i| {
            let error = pass.see(5000 + 50 * i, scene, &held(5., 0.));
            reasons.push(pass.reason());
            error
        });
        assert_eq!(found.is_some(), placed, "{found:?} {reasons:?}");
        assert_eq!(reasons.contains(&"outline"), !placed, "{reasons:?}");
        assert!(found.is_none_or(|(mm, deg)| mm < 5. && deg < 1.5), "{found:?}");
    }
}

/// The back of an object looks like the front, and the pass knows only the front: turned round
/// during a loss, the back was laid on it. The print on the front is not there.
#[test]
fn a_side_with_another_print_is_no_place() {
    let scene = post(twin);
    for (usual, back, print, refused) in [
        // Without colour the shape decides, wrongly.
        (30, true, None, false),
        (30, true, Some(0), true),
        (30, false, Some(15), false),
        // A plain object: its few points come and go, and say nothing about its sides.
        (2, false, Some(0), false),
    ] {
        let mut pass = Pass::new(false);
        pass.tracker.set_object_only(true);
        let show = |pass: &mut Pass, share: usize| pass.tracker.set_known_print(print.map(|_| -> KnownPrint { std::sync::Arc::new(move |_| (100, share)) }));
        show(&mut pass, usual);
        pass.track(&scene, 0, 3000, turning);
        show(&mut pass, print.unwrap_or(0));
        let mut reasons = Vec::new();
        let found = (0..20).any(|i| {
            let found = pass.see(5000 + 50 * i, &scene, &held(if back { 185. } else { 5. }, 0.)).is_some();
            reasons.push(pass.reason());
            found
        });
        assert_eq!(found, !refused, "usual {usual}, back {back}, print {print:?}: {reasons:?}");
        assert_eq!(reasons.contains(&"print"), refused, "{reasons:?}");
    }
}

/// After a longer loss the first frames are followed, but nothing of them is stored: a wrong place is
/// lost again after a few frames, and must not have left anything behind.
#[test]
fn the_first_frames_after_a_longer_loss_are_not_stored() {
    let scene = post(uneven);
    for (alone, away, trial) in [(true, 3000, true), (true, 300, false), (false, 3000, false)] {
        let mut pass = Pass::new(false);
        pass.tracker.set_object_only(alone);
        pass.track(&scene, 0, 3000, turning);
        let stored = pass.tracker.keyframes().len();
        let from = 3000 + away;
        let (mut followed, mut on_trial) = (0, 0);
        for i in 0..60 {
            if pass.see(from + 50 * i, &scene, &turning(2500 - 25 * i)).is_none() {
                continue;
            }
            followed += 1;
            if pass.tracker.on_trial() {
                on_trial += 1;
                assert_eq!(pass.tracker.keyframes().len(), stored, "frame {i}");
            }
        }
        assert!(followed > 40, "alone {alone}, away {away}: {followed}");
        assert_eq!(on_trial, if trial { recovery::TRIAL_FRAMES as usize } else { 0 }, "alone {alone}, away {away}");
    }
}

/// Turned quickly, a held object may be laid on a wrong place beside the right one, where it fits much
/// worse. Such a place is followed, but nothing of it is stored until the object fits as before again.
#[test]
fn a_place_that_suddenly_fits_worse_is_not_stored() {
    let scene = post(uneven);
    for (alone, step, noise, doubtful) in [(true, 7., 0.9, true), (true, 7., 0.3, false), (true, 1., 0.9, false), (false, 7., 0.9, false)] {
        let what = format!("alone {alone}, step {step}, noise {noise}");
        let mut pass = Pass::new(false);
        pass.noise = 0.3;
        pass.tracker.set_object_only(true);
        pass.track(&scene, 0, 3000, turning);
        pass.tracker.set_object_only(alone);
        let stored = pass.tracker.keyframes().len();
        let path = |i: u64| turned(29.5 + step + i as f32);
        pass.noise = noise;
        for i in 0..5 {
            let error = pass.see(3000 + 50 * i, &scene, &path(i));
            assert!(error.is_some_and(|(mm, deg)| mm < 5. && deg < 2.), "{what}, frame {i}: {error:?} {}", pass.reason());
            assert_eq!(pass.tracker.on_trial(), doubtful, "{what}, frame {i}");
        }
        assert_eq!(pass.tracker.keyframes().len() == stored, doubtful, "{what}");
        pass.noise = 0.3;
        let settled = (5..20).find(|&i| pass.see(3000 + 50 * i, &scene, &path(i)).is_some() && !pass.tracker.on_trial());
        assert!(settled.is_some_and(|i| i < 5 + recovery::SETTLED_FRAMES as u64), "{what}: {settled:?}");
        assert!(pass.tracker.keyframes().len() > stored, "{what}");
    }
}

/// A place that never fits as before again is given up. The pass goes on from its last sure place and
/// has nothing of the doubtful one.
#[test]
fn a_place_that_stays_doubtful_is_given_up() {
    let scene = post(uneven);
    let mut pass = Pass::new(false);
    pass.noise = 0.3;
    pass.tracker.set_object_only(true);
    pass.track(&scene, 0, 3000, turning);
    let stored = pass.tracker.keyframes().len();
    pass.noise = 0.9;
    let lost = (0..40).find(|&i| pass.see(3000 + 50 * i, &scene, &turned(36.5)).is_none());
    assert_eq!(lost, Some(recovery::DOUBT_FRAMES as u64 + 1), "{}", pass.reason());
    assert_eq!(pass.tracker.keyframes().len(), stored);
    assert!(!pass.tracker.on_trial());
    pass.noise = 0.3;
    let found = pass.found(&scene, 5000, 50, 20, |_| turned(25.));
    assert!(found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 2.), "{found:?} {}", pass.reason());
}

/// The platter stops while the pass is lost (not paused) after half a turn, then turns on from
/// where it was: a part with distinct sides comes back on PlaceChecks, while a part with like
/// sides, an unseen side, or too little arc scanned to detect symmetry stays lost.
#[test]
fn a_platter_stopped_during_a_loss_returns_when_sides_are_distinct() {
    // Distinct sides, half a turn (180 deg), lost for 10 s with platter stopped, then turns on.
    let scene = post(uneven);
    let mut pass = Pass::new(true);
    pass.track(&scene, 0, 18_000, turning);
    let last_deg = 179.5;
    let found = pass.found(&scene, 28_000, 50, 20, |ms| turned(last_deg + (ms - 28_000) as f32 * 0.01));
    assert!(found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 2.), "uneven stopped: {found:?} {}", pass.reason());

    // Dense platter scene (most points on the round platter), half a turn, stopped for 10 s.
    let platter_scene = three_things();
    let mut pass = Pass::new(true);
    (pass.noise, pass.dense) = (0.4, true);
    for i in 0..=180u64 {
        assert!(pass.see(i * 100, &platter_scene, &above(i as f32)).is_some(), "frame {i}");
    }
    let found = pass.found(&platter_scene, 28_000, 100, 20, |ms| above(180. + (ms - 28_000) as f32 * 0.01));
    assert!(found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 2.), "three_things stopped: {found:?} {}", pass.reason());

    // Same half turn, uncovered at an unseen side (260 deg): must stay lost.
    let mut pass = Pass::new(true);
    pass.track(&scene, 0, 18_000, turning);
    let found = pass.found(&scene, 28_000, 50, 20, |ms| turned(260. + (ms - 28_000) as f32 * 0.01));
    assert!(found.is_none(), "uneven unseen side: {found:?}");

    // Less than half a turn (120 deg) on a 2-fold symmetric part: symmetry is not yet visible
    // among stored views, so an off-rate return must stay refused.
    let mut pass = Pass::new(true);
    pass.track(&post(twin), 0, 12_000, turning);
    let found = pass.found(&post(twin), 22_000, 50, 20, |ms| turned(119.5 + (ms - 22_000) as f32 * 0.01));
    assert!(found.is_none(), "twin under half turn must stay lost: {found:?}");

    // Symmetric parts (twin, box), half a turn, lost for 10 s with platter stopped: must stay lost.
    for (name, sym) in [("twin", post(twin)), ("box", post(prism(4.)))] {
        let mut pass = Pass::new(true);
        pass.track(&sym, 0, 18_000, turning);
        let found = pass.found(&sym, 28_000, 50, 20, |ms| turned(last_deg + (ms - 28_000) as f32 * 0.01));
        assert!(found.is_none(), "{name} stopped must stay lost: {found:?}");
    }
}

/// Wide search during Continue Pass (including the very first frame showing no known surface) must
/// bound its work per frame so no frame stalls past 250 ms, while still finding known sides.
#[test]
fn continue_pass_bounds_work_per_frame_on_unknown_and_known_views() {
    use std::time::Instant;
    // The work a frame may cost is bounded in fits (screened starts, locating fits, look-alike
    // pairs, beside trials), not in milliseconds: a time assert fails on a loaded computer. The
    // times are only printed.
    const MAX_FITS_PER_FRAME: usize = 150;
    let measure = |label: &str, pass: &mut Pass, scene: &Surface, from_ms: u64, frames: u64, path: &dyn Fn(u64) -> Transform| -> (Option<(u64, f32, f32)>, f64, usize) {
        let mut first_ms = 0.0f64;
        let mut max_ms = 0.0f64;
        let mut max_fits = 0usize;
        let mut found = None;
        for i in 0..frames {
            let ms = from_ms + i * 50;
            let t0 = Instant::now();
            let res = pass.see(ms, scene, &path(ms));
            let dt = t0.elapsed().as_secs_f64() * 1000.0;
            let fits = pass.tracker.search_fits();
            eprintln!("[C-bench] {label} frame {i}: {dt:.1} ms, {fits} search fits");
            assert!(fits <= MAX_FITS_PER_FRAME, "{label} frame {i}: {fits} search fits (limit {MAX_FITS_PER_FRAME})");
            if i == 0 {
                first_ms = dt;
            }
            max_ms = max_ms.max(dt);
            max_fits = max_fits.max(fits);
            if let Some((mm, deg)) = res {
                found = Some((i, mm, deg));
                break;
            }
        }
        eprintln!("[C-bench] {label}: first={first_ms:.1} ms, max={max_ms:.1} ms, max fits={max_fits}, found={found:?}, reason={}", pass.reason());
        (found, max_ms, max_fits)
    };

    // 1. Dense platter scene (three_things, 200 deg scanned): unknown side (270 deg) then known (65 deg).
    let platter_scene = three_things();
    let again_platter = on_a_platter(&platter_scene, true, 200, 0.4);
    let mut p_unknown = again_platter();
    let (f_unk, max_unk, fits_unk) = measure("three_things unknown(270)", &mut p_unknown, &platter_scene, 100_000, 12, &|ms| above(270. - (ms - 100_000) as f32 * 0.004));
    assert!(f_unk.is_none(), "unknown side must not lock: {f_unk:?}");

    let mut p_known = again_platter();
    let (f_kn, max_kn, fits_kn) = measure("three_things known(65)", &mut p_known, &platter_scene, 100_000, 16, &|ms| above(65. - (ms - 100_000) as f32 * 0.004));
    assert!(f_kn.is_some_and(|(_, mm, deg)| mm < 5. && deg < 2.), "known side must lock: {f_kn:?} {}", p_known.reason());

    // 2. Full-turn post (uneven, 360 deg scanned): unknown surface (ground) then known side (90 deg).
    let uneven_scene = post(uneven);
    let mut base = Pass::new(false);
    base.track(&uneven_scene, 0, 37_000, turning);
    let data: Vec<_> = base.tracker.keyframes().iter().map(|k| k.to_data()).collect();
    let make_uneven = || {
        let mut again = Pass::new(false);
        again.tracker = Tracker::from_keyframes(TrackerConfig::default(), data.iter().cloned().map(Keyframe::from_data).collect());
        again.first = Some(turned(0.));
        again.frame = 1000;
        assert!(again.tracker.begin_locating());
        again
    };
    let unknown_scene = plate(ground);
    let mut u_unk = make_uneven();
    let (fu_unk, max_u_unk, fits_u_unk) = measure("uneven unknown(ground)", &mut u_unk, &unknown_scene, 60_000, 10, &|_| at_x(0.));
    assert!(fu_unk.is_none(), "unrelated surface must not lock: {fu_unk:?}");

    let mut u_kn = make_uneven();
    let (fu_kn, max_u_kn, fits_u_kn) = measure("uneven known(90)", &mut u_kn, &uneven_scene, 60_000, 16, &|ms| turned(90. - (ms - 60_000) as f32 * 0.002));
    assert!(fu_kn.is_some_and(|(_, mm, deg)| mm < 5. && deg < 1.), "uneven known side must lock: {fu_kn:?} {}", u_kn.reason());

    let worst_ms = max_unk.max(max_kn).max(max_u_unk).max(max_u_kn);
    let worst_fits = fits_unk.max(fits_kn).max(fits_u_unk).max(fits_u_kn);
    eprintln!("[C-bench] worst frame: {worst_ms:.1} ms, {worst_fits} search fits (limit {MAX_FITS_PER_FRAME})");
}

/// D diagnostic (temporary): a smooth round part continued at four sides, with and without a platter.
pub(super) fn cylinder(r: f32, h: f32, section: impl Fn(f32) -> f32) -> Surface {
    let mut points = Vec::new();
    for i in 0..360 {
        let a = (i as f32).to_radians();
        let out = Vec3::new(a.cos(), a.sin(), 0.);
        let rr = r + section(a);
        let dr = (section(a + 0.01) - section(a - 0.01)) / 0.02;
        let normal = (out * rr - Vec3::new(-a.sin(), a.cos(), 0.) * dr).normalize();
        let n = (h as i32).max(1);
        for j in 0..=n {
            let z = h * j as f32 / n as f32 - h / 2.;
            points.push((CENTRE + Vec3::Z * z + out * rr, normal));
        }
    }
    let m = (r as i32).max(1);
    for i in -m..=m {
        for j in -m..=m {
            let (x, y) = (i as f32, j as f32);
            if x * x + y * y > r * r {
                continue;
            }
            points.push((CENTRE + Vec3::new(x, y, h / 2.), Vec3::Z));
            points.push((CENTRE + Vec3::new(x, y, -h / 2.), -Vec3::Z));
        }
    }
    points
}

/// Point D (2026-12-26): a smooth round part looks the same from every side. Point-to-plane
/// tracking slides about its axis, so the pass stores one view and the look-alike check has no
/// two views to compare; Continue Pass must still refuse to go on by the shape alone.
#[test]
fn continue_pass_refuses_a_smooth_round_part() {
    let plain = cylinder(32., 64., |_| 0.);
    for arc in [100u64, 180] {
        for noise in [0.1f32, 0.8] {
            for side in [30f32, 120., 210., 300.] {
                let mut pass = reopened(&plain, arc, noise);
                let found = continued(&mut pass, &plain, side, 12);
                assert!(found.is_none(), "hand arc={arc} noise={noise} side={side}: went on at {found:?}");
                assert_eq!(pass.reason(), "alike", "hand arc={arc} noise={noise} side={side}");
            }
            for turntable in [false, true] {
                for side in [30f32, 120., 210., 300.] {
                    let again = on_a_platter(&plain, turntable, arc, noise);
                    let mut pass = again();
                    let found = pass.found(&plain, 100_000, 50, 12, |ms| above(side - (ms - 100_000) as f32 * 0.004));
                    assert!(found.is_none(), "platter tt={turntable} arc={arc} noise={noise} side={side}: went on at {found:?}");
                    assert_eq!(pass.reason(), "alike", "platter tt={turntable} arc={arc} noise={noise} side={side}");
                }
            }
        }
    }
}

/// Point D (2026-12-26): a round part whose frame shows its feature is still found. The handle of
/// a mug pins the pose, so Continue Pass goes on where the frame shows it and refuses where the
/// frame shows only the smooth side, which fits every turn; a feature the pass never saw cannot
/// place the frame either.
#[test]
fn continue_pass_finds_a_round_part_whose_frame_shows_its_feature() {
    let mug = post(|a: f32| 32. + 12. * (-((a - 1.) / 0.16).powi(2)).exp());
    // The handle stands at world angle 1 rad; the scanner has it in frame from about 137 to 157 deg.
    for side in [137f32, 147., 157.] {
        let mut pass = reopened(&mug, 180, 0.1);
        let found = continued(&mut pass, &mug, side, 12);
        assert!(
            found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 3.),
            "handle shown at {side}: {found:?} {}",
            pass.reason()
        );
    }
    // Where the frame shows only the smooth side, the pass is refused, as for a plain round part.
    for side in [90f32, 270.] {
        let mut pass = reopened(&mug, 180, 0.1);
        let found = continued(&mut pass, &mug, side, 12);
        assert!(found.is_none(), "handle hidden at {side}: went on at {found:?}");
        assert_eq!(pass.reason(), "alike", "handle hidden at {side}");
    }
    // A handle the pass never saw cannot place the frame.
    let mut pass = reopened(&mug, 40, 0.1);
    let found = continued(&mut pass, &mug, 147., 12);
    assert!(found.is_none(), "unseen handle: went on at {found:?}");
    // Relief the frame shows places it too.
    let vase = post(|a: f32| 32. + 2.5 * (3. * a).sin() + 0.8 * (7. * a).cos());
    let mut pass = reopened(&vase, 180, 0.1);
    let found = continued(&mut pass, &vase, 147., 12);
    assert!(
        found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 3.),
        "relief shown: {found:?} {}",
        pass.reason()
    );
}

/// Point 1 (2026-12-26): a round part that stands off the platter's centre. Its tracked poses
/// slid over 12-14 degrees — too little for the stored-view pair check (sides more than 45
/// degrees apart) — so no look-alike check ran and Continue Pass went on at a wrong place (26 of
/// these 32 cases on the code before the fix, up to 392 mm / 146 degrees off). The turned-frame
/// check now runs whenever the pair list is empty, and no case locks wrong.
#[test]
fn continue_pass_refuses_a_round_part_off_the_platters_centre() {
    for r in [20f32, 32.] {
        let round = move |_: f32| r;
        let scene = platter(&[(&round, Vec3::new(25., 10., 0.), 40.)]);
        for turntable in [false, true] {
            for noise in [0.1f32, 0.8] {
                let again = on_a_platter(&scene, turntable, 180, noise);
                for side in [20f32, 110., 200., 290.] {
                    let mut pass = again();
                    let found = pass.found(&scene, 100_000, 50, 12, |ms| above(side - (ms - 100_000) as f32 * 0.004));
                    assert!(
                        found.is_none_or(|(_, mm, deg)| mm < 8. && deg < 5.),
                        "r={r} tt={turntable} noise={noise} side={side}: locked wrong at {found:?} {}",
                        pass.reason()
                    );
                }
            }
        }
    }
}

/// Point 3 (2026-12-26): `locate_sweep_frames` must say what the locating search needs — one
/// group of LOCATE_VIEWS_PER_FRAME (32) starts a frame — not half of it (the recovery path's 64
/// a frame), or the pipeline changes the platter cut before every stored view was tried with it.
#[test]
fn locate_sweep_frames_says_what_the_locating_search_needs() {
    let scene = post(uneven);
    let mut pass = Pass::new(true);
    pass.track(&scene, 0, 2000, turning);
    for deg in (0..360).step_by(10) {
        let pose = turned(deg as f32);
        let (seen, _) = view(&scene, &pose, 500 + deg, 0.1);
        let seen: Vec<_> = seen.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).collect();
        pass.tracker.registration_model_add(&pose, &seen, None);
    }
    // 96 stored views over the turn and in height, all further apart than the coarsest gate.
    let like = pass.tracker.keyframes().last().unwrap().to_data();
    let views = (0..96u64).map(|id| {
        let mut pose = turned(10. * (id % 12) as f32);
        pose.translation.z += 35. * (id / 12) as f32;
        Keyframe::from_data(KeyframeData { id, pose, ..like.clone() })
    });
    pass.tracker.keyframes = views.collect();
    let starts = pass.tracker.view_starts(&[(CENTRE, Vec3::Y)]).len();
    assert!(starts >= 65, "the case needs more than 64 starts, got {starts}");
    // The search tries LOCATE_VIEWS_PER_FRAME starts a frame, so a full sweep needs
    // ceil(starts / 32) frames; the old code said ceil(starts / 64), the recovery path's grouping.
    let needed = starts.div_ceil(LOCATE_VIEWS_PER_FRAME);
    assert!(needed > starts.div_ceil(64), "the case must tell the two groupings apart: {starts} starts");
    assert_eq!(pass.tracker.locate_sweep_frames(), needed);
}

/// Point 4 (2026-12-26): a refusal of the turned-frame check must not stay while the pose is
/// near — also when it came from a partly covered frame, which the next frames may see through.
/// The verdict is reused for five frames and asked again after that; the re-ask frames stay
/// within the per-frame fit bound.
#[test]
fn continue_pass_asks_the_turned_check_again_after_five_frames() {
    let plain = cylinder(32., 64., |_| 0.);
    let mut pass = reopened(&plain, 180, 0.1);
    let mut verdicts: Vec<(u64, bool, usize)> = Vec::new();
    for i in 0..12u64 {
        let ms = 100_000 + i * 50;
        let found = pass.see(ms, &plain, &turned(30. - (ms - 100_000) as f32 * 0.004));
        assert!(found.is_none(), "frame {i}: the smooth round part locked at {found:?}");
        assert!(pass.tracker.search_fits() <= 150, "frame {i}: {} fits", pass.tracker.search_fits());
        if let Some((_, refuse, at)) = pass.tracker.alike_turned {
            verdicts.push((i, refuse, at));
        }
    }
    // Refused from the second frame on, every frame the lock attempt was reached.
    assert!(verdicts.len() >= 10, "the lock attempt must be reached on the frames: {verdicts:?}");
    assert!(verdicts.iter().all(|(_, refuse, _)| *refuse), "{verdicts:?}");
    let (first_frame, _, first_at) = verdicts[0];
    // Reused while the pose is near and fewer than five frames have passed ...
    assert!(
        verdicts.iter().filter(|(i, _, _)| *i < first_frame + TURNED_REASK_FRAMES as u64).all(|(_, _, at)| *at == first_at),
        "verdict not reused within the window: {verdicts:?}"
    );
    // ... and asked again after five frames, then every five frames.
    assert!(
        verdicts.iter().any(|(_, _, at)| *at == first_at + TURNED_REASK_FRAMES),
        "never asked again after five frames: {verdicts:?}"
    );
}


/// Point 5 (2026-12-26), rule 1: no lock before the look-alike check has finished. A full-turn
/// pass of a part whose sides all differ stores 361 views, and the pair check needs three frames
/// for them. On the second frame a place is already confirming, but the check is still running,
/// so the frame is not locked; it locks right on the third. With the gate switched off the second
/// frame locks already, before the check could have refused it.
#[test]
fn continue_pass_locks_only_once_the_look_alike_check_has_finished() {
    let scene = post(uneven);
    let mut pass = reopened(&scene, 360, 0.1);
    let mut locked = None;
    for i in 0..6u64 {
        let ms = 100_000 + i * 50;
        let found = pass.see(ms, &scene, &turned(90. - (ms - 100_000) as f32 * 0.004));
        if i == 1 {
            // A place confirms ("confirming" is only said when one does), but the check over the
            // stored views has not finished, so the frame must not lock.
            assert!(found.is_none(), "frame 1 locked at {found:?} before the look-alike check finished");
            assert!(pass.tracker.alike.is_none(), "frame 1: the check should still be running");
            assert_eq!(pass.reason(), "confirming", "frame 1: no place was waiting, the case proves nothing");
        }
        if let Some((mm, deg)) = found {
            locked = Some((i, mm, deg));
            break;
        }
    }
    let (i, mm, deg) = locked.expect("the known side must lock once the check has finished");
    assert!(i >= 2, "locked on frame {i}, before the look-alike check finished");
    assert!(mm < 5. && deg < 3., "locked wrong: {mm} mm, {deg} deg");
}

/// Point 5 (2026-12-26), rule 2: an independent start has to lead to a place once, not on every
/// frame (`Place::note_reached`). On a turntable pass continued while the platter turns on, the
/// stored views fall behind the part: after the first frames no independent start leads to the
/// right place again, and without the rule the pass is never placed although the place fits and
/// looks as the pass did there. With it, the place reached once is followed and locks right.
#[test]
fn continue_pass_follows_a_place_an_independent_start_reached_once() {
    let scene = post(uneven);
    let mut pass = Pass::new(true);
    pass.noise = 0.1;
    for ms in (0..18_000).step_by(100) {
        pass.see(ms, &scene, &turning(ms));
    }
    let stored: Vec<_> = pass.tracker.keyframes().iter().map(|k| k.to_data()).collect();
    assert_eq!(stored.len(), 180, "the case needs the full turn stored");
    let mut again = Pass::new(true);
    again.noise = 0.1;
    again.tracker = Tracker::from_keyframes(TrackerConfig::default(), stored.iter().map(|k| Keyframe::from_data(k.clone())).collect());
    again.tracker.set_turntable_turn_limit(true);
    (again.first, again.frame) = (Some(turned(0.)), 5000);
    assert!(again.tracker.begin_locating());
    // The platter turns on at 10 deg/s from 200 degrees, 20 degrees past the scanned arc.
    let found = again.found(&scene, 100_000, 50, 8, |ms| turned(200. + (ms - 100_000) as f32 * 0.01));
    assert!(
        found.is_some_and(|(_, mm, deg)| mm < 5. && deg < 3.),
        "the place reached once must be followed to a right lock within eight frames: {found:?} {}",
        again.reason()
    );
}

/// Point 5 (2026-12-26), rule 3: a residual under VIEW_RESIDUAL_MM (0.15 mm) never counts against
/// a place ([`Tracker::looks_known`]). A frame ten times noisier than the clean pass lies on the
/// model by its own noise — over VIEW_RESIDUAL times the stored view's residual, but under the
/// floor — and must still look known; without the floor it counts as worse and the place is
/// refused.
#[test]
fn continue_pass_residual_floor_admits_a_frame_no_rougher_than_its_own_noise() {
    let scene = post(uneven);
    let mut pass = Pass::new(false);
    pass.noise = 0.02;
    for i in 0..=40u64 {
        pass.see(i * 50, &scene, &turned(i as f32));
    }
    let target = PlaneTarget::new(scene.iter().map(|p| p.0).collect(), scene.iter().map(|p| p.1).collect());
    let pose = turned(30.);
    let (cloud, _) = view(&scene, &pose, 999, 0.2);
    let source: Vec<(Vec3, Vec3)> = cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).collect();
    let gate = pass.tracker.config.gates_mm.last().copied().unwrap_or(1.);
    let (_, rms) = point_to_plane::residual(&source, &target, &pose, gate);
    // The case must lie between the plain comparison (VIEW_RESIDUAL times the stored view's
    // residual, hundredths of a millimetre here) and the floor, or it proves nothing.
    assert!(rms > 0.05 && rms < 0.15, "rms {rms} mm must lie in the floor's window");
    let fence = pass.tracker.stored_fence(0.0);
    let look = pass.tracker.looks_known(&source, &target, &pose, fence);
    assert_eq!(look, recovery::Look::Same, "rms {rms} mm must stay under the 0.15 mm floor");
}
