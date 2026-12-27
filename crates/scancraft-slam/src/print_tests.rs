//! Exercise the last frame of an otherwise cleared colour return.
use super::*;
use crate::tests::{observe, scene, wall_depth};

struct Attempt {
    t: Tracker,
    print: PrintMatch,
    depth: DepthMap,
    points: Vec<(Vec3, Vec3)>,
}

fn at(x: f32) -> Transform {
    Transform::from_translation(Vec3::X * x)
}

fn target(points: &[(Vec3, Vec3)]) -> PlaneTarget {
    let (p, n) = points.iter().copied().unzip();
    PlaneTarget::new(p, n)
}

impl Attempt {
    fn new() -> Self {
        let mut t = Tracker::new();
        t.register_frame(&observe(&scene(), &at(0.), 11));
        assert!(t.begin_locating());
        t.set_frame_context(2, 100, false);
        t.pending_print = Some(PrintRun {
            clear: Arc::new(OnceLock::from(true)),
            first: at(-6.),
            last: at(-6.),
            stored: at(-6.),
            time: 50,
            rgb: 50,
            frames: 1,
        });
        let points = t.model_points();
        let mut depth = wall_depth(false);
        depth.data.fill(0);
        let print = PrintMatch {
            rgb_ms: 100,
            pose: at(0.),
            stored: at(0.),
        };
        Self {
            t,
            print,
            depth,
            points,
        }
    }

    fn accepts(mut self) -> bool {
        let d = (&self.depth, self.depth.intrinsics.unwrap());
        self.t
            .fit_print(self.print, &self.points, target(&self.points), Some(d))
            .is_some()
    }

    fn run(&mut self) -> &mut PrintRun {
        self.t.pending_print.as_mut().unwrap()
    }
}

#[test]
fn print_control_has_a_clear_second_view() {
    assert!(Attempt::new().accepts());
}

#[test]
fn print_fit_starts_at_the_depth_view() {
    let mut a = Attempt::new();
    a.print.stored = at(400.);
    assert!(!a.accepts());
}

#[test]
fn print_cannot_slide_more_than_the_fine_gate() {
    let mut a = Attempt::new();
    a.print.pose = at(3.);
    assert!(!a.accepts());
}

#[test]
fn print_cannot_turn_four_degrees_about_the_patch() {
    let mut a = Attempt::new();
    let p = Vec3::Y * 250.;
    let r = Quat::from_rotation_y(4f32.to_radians());
    a.print.pose = Transform::from_rotation_translation(r, p - r * p);
    assert!(!a.accepts());
}

#[test]
fn print_needs_the_reference_support_even_with_perfect_overlap() {
    let mut a = Attempt::new();
    a.t.support_reference = Some(a.points.len() * 100);
    assert!(!a.accepts());
}

#[test]
fn print_rejects_a_view_the_pass_saw_through() {
    let mut a = Attempt::new();
    a.t.keyframes[0].view = FreeSpaceView::from_depth(&wall_depth(false), 2);
    assert!(!a.accepts());
}

#[test]
fn print_rejects_a_model_in_front_of_the_reading() {
    let mut a = Attempt::new();
    a.depth = wall_depth(false);
    assert!(!a.accepts());
}

#[test]
fn print_rejects_a_flat_face_even_at_zero_residual() {
    let mut a = Attempt::new();
    for (p, n) in &mut a.points {
        p.y = 250.;
        *n = Vec3::NEG_Y;
    }
    assert!(!a.accepts());
}

#[test]
fn print_cannot_override_a_pair_verdict() {
    let mut a = Attempt::new();
    a.t.alike = Some(true);
    assert!(!a.accepts());
}

#[test]
fn print_waits_for_the_rival_search() {
    let mut a = Attempt::new();
    a.run().clear = Arc::default();
    assert!(!a.accepts());
}

#[test]
fn print_respects_a_rival_veto() {
    let mut a = Attempt::new();
    a.run().clear = Arc::new(OnceLock::from(false));
    assert!(!a.accepts());
}

#[test]
fn print_requires_a_changed_current_view() {
    let mut a = Attempt::new();
    a.run().first = at(0.);
    assert!(!a.accepts());
}

#[test]
fn print_requires_a_different_stored_view() {
    let mut a = Attempt::new();
    a.run().stored = at(0.);
    assert!(!a.accepts());
}

#[test]
fn print_requires_a_new_rgb_frame() {
    let mut a = Attempt::new();
    a.print.rgb_ms = 50;
    assert!(!a.accepts());
}

#[test]
fn print_requires_a_new_device_frame() {
    let mut a = Attempt::new();
    a.run().time = 100;
    assert!(!a.accepts());
}

#[test]
fn print_cannot_confirm_a_distant_previous_registration() {
    let mut a = Attempt::new();
    a.run().last = at(50.);
    assert!(!a.accepts());
}

#[test]
fn print_cannot_drift_away_from_the_checked_place() {
    let mut a = Attempt::new();
    a.run().first = at(50.);
    assert!(!a.accepts());
}

#[test]
fn print_cannot_confirm_after_a_gap() {
    let mut a = Attempt::new();
    a.t.frame_time_ms = Some(2 * STALE_POSE_MS);
    assert!(!a.accepts());
}

#[test]
fn print_with_no_nearby_view_waits_for_the_full_run() {
    let mut a = Attempt::new();
    a.t.keyframes[0].centroid += Vec3::X * 100.;
    assert!(!a.accepts());
}

#[test]
fn print_needs_a_margin_over_another_site() {
    let a = Attempt::new();
    let sample = search_points(&a.points, SEARCH_FIT_POINTS);
    let mut both = a.points.clone();
    both.extend(a.points.iter().map(|(p, n)| (*p + Vec3::X * 400., *n)));
    let mut check = RivalCheck {
        starts: vec![at(0.)],
        config: a.t.config.clone(),
        surface: vec![],
        sides: false,
        margin: clear_margin(sample.len()),
        target: target(&both),
        sample,
    };
    let fit = point_to_plane::settled(&check.sample, &check.target, at(0.), &[2.], 2);
    assert!(check.clear(fit, 0., || false));
    check.starts.push(at(400.));
    assert!(!check.clear(fit, 0., || false));
}

#[test]
fn print_checks_the_frame_turned_on_a_symmetric_surface() {
    let mut points = Vec::new();
    for i in 0..180 {
        let angle = (i as f32 * 2.).to_radians();
        let n = Vec3::new(angle.sin(), angle.cos(), 0.);
        for z in -6..=6 {
            points.push((n * 25. + Vec3::Z * z as f32 * 3., n));
        }
    }
    let check = RivalCheck {
        starts: vec![],
        config: TrackerConfig::default(),
        surface: points
            .iter()
            .map(|&(position, normal)| Surfel {
                position,
                normal,
                count: 1,
            })
            .collect(),
        sides: false,
        margin: clear_margin(points.len()),
        target: target(&points),
        sample: points,
    };
    let fit = point_to_plane::settled(&check.sample, &check.target, at(0.), &[2.], 2);
    assert!(!check.clear(fit, 0., || false));
}

#[test]
fn print_requires_finite_motion() {
    let mut a = Attempt::new();
    a.print.pose.translation.x = f32::NAN;
    assert!(!a.accepts());
}

#[test]
fn print_requires_the_relocation_ratio() {
    let mut a = Attempt::new();
    a.t.config.relocalize_min_inlier_ratio = 0.9;
    a.run().frames = AWAY_FRAMES;
    let model = target(&a.points);
    for (p, _) in a.points.iter_mut().step_by(5) {
        p.x += 400.;
    }
    let d = (&a.depth, a.depth.intrinsics.unwrap());
    assert!(a.t.fit_print(a.print, &a.points, model, Some(d)).is_none());
}

#[test]
fn print_checks_the_residual_fence() {
    let mut a = Attempt::new();
    a.t.config.max_rmse_mm = 0.01;
    // Keep a smooth, sub-gate ripple between the reading and the model.
    let model = target(&a.points);
    for (i, (p, _)) in a.points.iter_mut().enumerate() {
        p.y += (i as f32).sin() * 0.09;
    }
    let d = (&a.depth, a.depth.intrinsics.unwrap());
    assert!(a.t.fit_print(a.print, &a.points, model, Some(d)).is_none());
}

#[test]
fn print_checks_the_nearby_view_quality() {
    let mut a = Attempt::new();
    let model = target(&a.points);
    for (i, (p, _)) in a.points.iter_mut().enumerate() {
        p.y += (i as f32).sin() * 0.45;
    }
    let d = (&a.depth, a.depth.intrinsics.unwrap());
    assert!(a.t.fit_print(a.print, &a.points, model, Some(d)).is_none());
}

#[test]
fn print_observes_the_speed_limit() {
    let mut a = Attempt::new();
    a.t.locating = false;
    a.t.last_accepted = Some((50, at(400.)));
    assert!(!a.accepts());
}

#[test]
fn print_observes_the_platter_turn_limit() {
    let mut a = Attempt::new();
    a.t.locating = false;
    a.t.set_turntable_turn_limit(true);
    a.t.last_accepted = Some((
        0,
        Transform::from_rotation_translation(Quat::from_rotation_y(0.5), Vec3::ZERO),
    ));
    a.t.frame_time_ms = Some(450);
    a.run().time = 400;
    assert!(!a.accepts());
}
