//! Slam-level tests of the one-angle turntable model (`TurnAxisModel`): the projected pose is
//! re-validated before fusion (review finding M4) and re-location skips candidate starts the
//! model would refuse so the remaining candidates are still tried (review finding M3).
//!
//! Synthetic scenes only; the true pose is never fed to the tracker — it is used solely to
//! build the frames and to assert against. Run: cargo test --release -p scancraft-slam --test axis_model

use glam::{Quat, Vec3};
use scancraft_core::{Point3D, PointCloud, Transform};
use scancraft_slam::{Keyframe, KeyframeData, Tracker, TrackerConfig, TrackingState, TurnAxis, TurnAxisModel};

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

/// Surface points of a box (centre, half extents) with outward normals, world frame.
fn box_points(center: Vec3, half: Vec3, per_face: usize) -> Vec<(Vec3, Vec3)> {
    let mut out = Vec::new();
    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    for (ai, axis) in axes.iter().enumerate() {
        let (u, v) = (axes[(ai + 1) % 3], axes[(ai + 2) % 3]);
        for &sign in &[-1.0f32, 1.0] {
            for i in 0..per_face {
                for j in 0..per_face {
                    let a = (i as f32 + 0.5) / per_face as f32 * 2.0 - 1.0;
                    let b = (j as f32 + 0.5) / per_face as f32 * 2.0 - 1.0;
                    let p = center + *axis * (half.dot(*axis) * sign) + u * (half.dot(u) * a) + v * (half.dot(v) * b);
                    out.push((p, *axis * sign));
                }
            }
        }
    }
    out
}

fn cloud_of(points: &[(Vec3, Vec3)], pose: &Transform) -> PointCloud {
    let inv = pose.inverse();
    PointCloud::from_points(
        points
            .iter()
            .map(|(p, n)| Point3D::new(inv.transform_point3(*p).to_array()).with_normal((inv.rotation * *n).to_array()))
            .collect(),
    )
}

fn pack(points: &[(Vec3, Vec3)], pose: &Transform) -> (Vec<([f32; 3], [i8; 3])>, Vec3) {
    let inv = pose.inverse();
    let q = |v: f32| (v.clamp(-1.0, 1.0) * 127.0).round() as i8;
    let mut packed = Vec::new();
    let mut sum = Vec3::ZERO;
    for (p, n) in points {
        let sp = inv.transform_point3(*p);
        let sn = inv.rotation * *n;
        sum += sp;
        packed.push((sp.to_array(), [q(sn.x), q(sn.y), q(sn.z)]));
    }
    (packed, sum / points.len() as f32)
}

fn keyframe(id: u64, pose: Transform, points: &[(Vec3, Vec3)]) -> KeyframeData {
    let (packed, centroid) = pack(points, &pose);
    KeyframeData {
        id,
        pose,
        rmse_mm: 0.0,
        visibility_conflict: 0.0,
        new_points: 0,
        discarded: false,
        keyframe: true,
        imu: None,
        centroid,
        points: packed,
        view: None,
        registration: Vec::new(),
        coarse_voxels: None,
    }
}

fn model(axis: TurnAxis, reference: Transform, predicted: Transform) -> TurnAxisModel {
    TurnAxisModel {
        axis,
        reference,
        predicted,
        max_recovery_step_deg: 20.0,
        max_off_axis_deg: 1.5,
        max_off_axis_mm: 3.0,
    }
}

/// Review finding M4: a pose within the off-axis tolerances is fused at the pose PROJECTED onto
/// the axis — and the projection moves it by up to the tolerances. The support must be
/// re-checked at the projected pose; if the data no longer backs it there, the frame is refused
/// instead of being fused millimetres from where it matched.
///
/// Scene: two walls forming a corner (plane y = 300, normal -y, and plane x = -250, normal +x),
/// turning about the true axis (z through the origin). The model's axis is offset 2.5 mm —
/// inside the 3 mm tolerance — so an accepted pose is projected onto the wrong axis; the
/// projection displaces the world points by d(θ) = c - R(θ)c, whose component along the big
/// wall's normal is 2.5·sin(θ) mm and shows fully in the point-to-plane residual (≈1.25 mm at
/// 30 deg, past the 1.0 mm rmse gate). Each angle is registered on a FRESH tracker built from
/// stored keyframes, so no earlier frame has smeared the model (accepted frames fuse at the
/// projected pose) and the re-check runs before any fusion. The tracker's current pose is set
/// to the model's own prediction (the wrong axis at θ - 2.5 deg), never the true pose. Before
/// the fix every angle up to the 3 mm off-axis limit (5·sin(θ/2) = 3 mm, θ ≈ 74 deg) was
/// accepted and fused at the wrong projected pose; now 30 deg and beyond are refused while
/// 10-20 deg (residual under the gate) still pass. Walls are used because on a sphere the
/// projection error is largely tangential and point-to-plane cannot see it.
#[test]
fn projected_poses_are_revalidated_before_fusion() {
    let true_axis = TurnAxis { point: Vec3::ZERO, dir: Vec3::Z };
    let wrong_axis = TurnAxis { point: Vec3::new(2.5, 0.0, 0.0), dir: Vec3::Z };
    // Wall A: plane y = 300, x in [-200, 200], z in [0, 600], normal -y (the big wall).
    let mut scene: Vec<(Vec3, Vec3)> = Vec::new();
    for i in 0..40 {
        for j in 0..30 {
            let x = -200.0 + (i as f32 + 0.5) * 10.0;
            let z = (j as f32 + 0.5) * 20.0;
            scene.push((Vec3::new(x, 300.0, z), Vec3::new(0.0, -1.0, 0.0)));
        }
    }
    // Wall B: plane x = -250, y in [0, 300], z in [0, 600], normal +x (the corner return).
    for i in 0..15 {
        for j in 0..30 {
            let y = (i as f32 + 0.5) * 20.0;
            let z = (j as f32 + 0.5) * 20.0;
            scene.push((Vec3::new(-250.0, y, z), Vec3::new(1.0, 0.0, 0.0)));
        }
    }
    // The model: stored keyframes of the scene (each view holds the whole scene, so the model
    // is complete from any of them); the last one sits at 0 deg.
    let kfs: Vec<Keyframe> = [120.0f32, 240.0, 0.0]
        .iter()
        .enumerate()
        .map(|(i, a)| Keyframe::from_data(keyframe(i as u64, true_axis.rotation_about(a.to_radians()), &scene)))
        .collect();
    let reference = Transform::default();
    let mut refused = Vec::new();
    let mut accepted = Vec::new();
    for deg in [10.0f32, 20.0, 30.0, 40.0, 50.0] {
        let mut tracker = Tracker::from_keyframes(TrackerConfig::default(), kfs.clone());
        // The model's own prediction for this frame (wrong axis at deg - 2.5): a near step, and
        // never the true pose.
        let predicted = wrong_axis.rotation_about((deg - 2.5).to_radians());
        tracker.current_pose = predicted;
        tracker.set_frame_context(1, 66, false);
        tracker.set_turn_axis_model(Some(model(wrong_axis, reference, predicted)));
        let true_pose = true_axis.rotation_about(deg.to_radians());
        let st = tracker.register_with(&cloud_of(&scene, &true_pose), None, None);
        println!("theta {deg}: state {:?} inliers {} rmse {:.3} (projection residual along the big wall {:.2} mm)", st.state, st.inliers, st.rmse_mm, 2.5 * deg.to_radians().sin());
        if matches!(st.state, TrackingState::Tracking | TrackingState::Slow) {
            accepted.push(deg);
        } else {
            refused.push(deg);
        }
    }
    assert_eq!(accepted, vec![10.0, 20.0], "angles whose projection residual is under the rmse gate must still pass: {accepted:?}");
    assert_eq!(refused, vec![30.0, 40.0, 50.0], "angles whose projection residual exceeds the rmse gate must be refused, not fused at the projected pose: {refused:?}");
}

/// Review finding M3: re-location took the first geometrically good keyframe start and broke,
/// then the axis check refused that pose — the correct candidate was never tried and the pass
/// stayed lost. Now starts the model would refuse are skipped inside the loop.
///
/// Scene: a square box centred on the axis (90-degree symmetric about it), so the view at
/// angle 5 deg also matches at 95 deg. Keyframes: the 90-deg twin stored FIRST, the 0-deg view
/// second. The tracker is lost (one empty frame) and its current pose is moved 500 mm away so
/// the ordinary starts cannot align; re-location must skip the 95-deg twin (90 deg from the
/// predicted 5 deg, beyond the 20 deg recovery step) and take the 0-deg keyframe.
#[test]
fn relocation_skips_starts_the_axis_model_would_refuse() {
    let axis = TurnAxis { point: Vec3::new(100.0, 0.0, 0.0), dir: Vec3::Z };
    let center = Vec3::new(100.0, 0.0, 300.0);
    let world = box_points(center, Vec3::new(40.0, 40.0, 40.0), 12);
    // Keyframes at 90 deg (stored first) and 0 deg; both map the sensor cloud onto the same
    // world box (the box is 90-degree symmetric about the axis).
    let pose90 = axis.rotation_about(90.0f32.to_radians());
    let pose0 = axis.rotation_about(0.0f32);
    let kfs = vec![keyframe(0, pose90, &world), keyframe(1, pose0, &world)];
    let mut tracker = Tracker::from_keyframes(TrackerConfig::default(), kfs.into_iter().map(Keyframe::from_data).collect());
    let reference = Transform::default();
    let predicted = axis.rotation_about(5.0f32.to_radians());
    tracker.set_turn_axis_model(Some(model(axis, reference, predicted)));
    // One empty frame: the tracker is lost (lost_frames = 1).
    tracker.set_frame_context(1, 1000, false);
    let st = tracker.register_with(&PointCloud::new(), None, None);
    assert_eq!(st.state, TrackingState::Lost, "the empty frame must be lost");
    // The ordinary starts must not align: move the current pose 500 mm away.
    tracker.current_pose = Transform::from_rotation_translation(tracker.current_pose.rotation, tracker.current_pose.translation + Vec3::new(500.0, 0.0, 0.0));
    // Frames at the true angle 5 deg; re-location runs every third lost frame.
    let true_pose = axis.rotation_about(5.0f32.to_radians());
    let mut relocalized = false;
    let mut relocked: Option<Transform> = None;
    for t in 2..=8u64 {
        tracker.set_frame_context(t, 1000 + t * 66, false);
        tracker.set_turn_axis_model(Some(model(axis, reference, predicted)));
        let st = tracker.register_with(&cloud_of(&world, &true_pose), None, None);
        println!("frame {t}: state {:?}, relocalized {}, pose translation {:?}", st.state, st.relocalized, st.current_pose.translation);
        relocalized |= st.relocalized;
        if matches!(st.state, TrackingState::Tracking | TrackingState::Slow) {
            relocked = Some(st.current_pose);
            break;
        }
    }
    assert!(relocalized, "re-location never produced a tentative pose (the first candidate was refused after the fact and the correct one never tried)");
    let pose = relocked.expect("the pass never re-locked");
    let err = pose.rotation.angle_between(true_pose.rotation).to_degrees();
    let terr = pose.translation.distance(true_pose.translation);
    println!("re-locked at rotation error {err:.2} deg, translation error {terr:.2} mm (true angle 5 deg; the symmetric twin sits at 95 deg)");
    assert!(err < 1.0 && terr < 2.0, "re-locked at the wrong (symmetric) pose: {err:.2} deg, {terr:.2} mm");
}

/// Review finding M1: the loop closure ran for any frame status. On a lost frame `current_pose`
/// is the stale last pose, and aligning this frame's cloud against it reads the staleness as a
/// misclosure — every candidate sees the same shift, so the agreement check passes and the wrong
/// correction is applied to every keyframe. The closure must refuse a frame that was not placed.
///
/// Scene: an off-centre box with a bump (no rotational symmetry) turning about z through the
/// origin. Keyframes at 16, 17, 18 deg (inside the closure window around 15 deg) and far ones at
/// 60..300 deg. The tracker is LOST with `current_pose` 3 deg stale (375 deg) while the sample
/// is the true view at 378 deg. Before the fix the closure applied E ≈ -3.1 deg and rotated
/// every keyframe (the far ones by up to 2.5 deg); now it returns None and moves nothing. The
/// true pose (378 deg) is never given to the code under test — only the stale 375 deg state.
#[test]
fn loop_closure_refuses_a_frame_that_was_not_placed() {
    let axis = TurnAxis { point: Vec3::ZERO, dir: Vec3::Z };
    let mut scene = box_points(Vec3::new(150.0, 0.0, 300.0), Vec3::new(60.0, 40.0, 80.0), 12);
    scene.extend(box_points(Vec3::new(150.0, 140.0, 300.0), Vec3::new(25.0, 25.0, 25.0), 6));
    let kfs: Vec<Keyframe> = [16.0f32, 17.0, 18.0, 60.0, 120.0, 180.0, 240.0, 300.0]
        .iter()
        .enumerate()
        .map(|(i, a)| Keyframe::from_data(keyframe(i as u64, axis.rotation_about(a.to_radians()), &scene)))
        .collect();
    let mut tracker = Tracker::from_keyframes(TrackerConfig::default(), kfs);
    // Lost, with the pose 3 deg behind the sample's true angle (378 deg).
    tracker.state = TrackingState::Lost;
    tracker.current_pose = axis.rotation_about(375.0f32.to_radians());
    let before: Vec<Transform> = tracker.keyframes().iter().map(|k| k.pose).collect();
    let pose_before = tracker.current_pose;
    // The sample: the scene as seen at the true angle 378 deg (sensor frame).
    let true_pose = axis.rotation_about(378.0f32.to_radians());
    let inv = true_pose.inverse();
    let sample: Vec<(Vec3, Vec3)> = scene.iter().map(|(p, n)| (inv.transform_point3(*p), inv.rotation * *n)).collect();
    let correction = tracker.turntable_loop_closure(&axis, &Transform::default(), &sample, None);
    println!("closure on a lost frame returned {correction:?} (before the fix: Some(-3.1 deg) and every keyframe rotated)");
    assert!(correction.is_none(), "the closure ran on a frame that was not placed and applied {correction:?} rad");
    assert_eq!(tracker.current_pose.translation, pose_before.translation, "the current pose moved");
    assert!(tracker.current_pose.rotation.angle_between(pose_before.rotation) < 1e-3, "the current pose rotated");
    for (kf, b) in tracker.keyframes().iter().zip(before.iter()) {
        assert!(kf.pose.rotation.angle_between(b.rotation) < 1e-3 && kf.pose.translation.distance(b.translation) < 1e-3, "a keyframe moved on a lost frame");
    }
}
