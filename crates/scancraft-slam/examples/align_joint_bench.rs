//! Bench of the joint colour+geometry fit against plain `align` (stage S3 of the colour-geometry
//! plan, `docs/reports/2026-12-22-colour-geometry-s2.md`): 3000 surfels and 200 colour
//! observations, the live frame's sizes. Prints the joint/align wall-time ratio; the plan's
//! acceptance bound is <= 1.10 (the live budget is ~47 ms a frame, so the joint fit must not
//! cost a second full ICP).
//!
//! Run: `cargo run --release -p scancraft-slam --example align_joint_bench`

use glam::{Mat3, Vec2, Vec3};
use scancraft_core::{ColorCamera, PinholeIntrinsics, Transform};
use scancraft_slam::colour_constraints::{ColourConstraints, ColourObservation};
use scancraft_slam::point_to_plane::{align, align_joint, ColourTerms, PlaneTarget};
use std::time::Instant;

/// Deterministic xorshift64 RNG (no external crates, reproducible across runs).
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * ((self.next() >> 11) as f64 / (1u64 << 53) as f64)
    }
}

fn main() {
    let mut rng = Rng(0x1234_5678_9abc_def0);
    // A scene like a live frame's registration sample: 3000 oriented points on a few planes and
    // a curved patch, in the WORLD frame (the target). The source is the same surface seen from
    // the sensor at the truth pose; both fits start at the identity guess, `truth` off, so they
    // run the same iterations and the ratio measures the colour rows' cost only.
    let n = 3000usize;
    let mut tgt_pts = Vec::with_capacity(n);
    let mut tgt_nrm = Vec::with_capacity(n);
    for i in 0..n {
        let (p, nrm) = match i % 3 {
            0 => {
                // A table plane z = 0.
                (Vec3::new(rng.range(-150.0, 150.0) as f32, rng.range(-150.0, 150.0) as f32, 0.0), Vec3::Z)
            }
            1 => {
                // A wall plane y = 120.
                (Vec3::new(rng.range(-150.0, 150.0) as f32, 120.0, rng.range(0.0, 120.0) as f32), Vec3::new(0.0, -1.0, 0.0))
            }
            _ => {
                // A cylinder r 60 about the z axis through (30, 40).
                let a = rng.range(0.0, std::f64::consts::TAU) as f32;
                let c = Vec3::new(30.0 + 60.0 * a.cos(), 40.0 + 60.0 * a.sin(), rng.range(0.0, 120.0) as f32);
                (c, Vec3::new(a.cos(), a.sin(), 0.0))
            }
        };
        tgt_pts.push(p);
        tgt_nrm.push(nrm);
    }
    let target = PlaneTarget::new(tgt_pts.clone(), tgt_nrm.clone());
    let truth = Transform::from_rotation_translation(
        glam::Quat::from_rotation_z(2.0f32.to_radians()),
        Vec3::new(5.0, 0.0, 0.0),
    );
    let truth_inv = truth.inverse();
    let src: Vec<(Vec3, Vec3)> = tgt_pts
        .iter()
        .zip(&tgt_nrm)
        .map(|(p, n)| (truth_inv.transform_point3(*p), truth_inv.transform_vector3(*n)))
        .collect();

    // 200 colour observations on the same surface, seen by a camera rotated 3 deg and shifted
    // (-24, 0, 0) — the plan's test camera — reprojected at the truth pose, with 1 px of noise.
    let camera = ColorCamera {
        width: 640,
        height: 512,
        intrinsics: PinholeIntrinsics { fx: 500.0, fy: 500.0, cx: 320.0, cy: 256.0 },
        distortion: [0.0; 5],
        rotation: Mat3::from_rotation_y(3.0f32.to_radians()),
        translation: Vec3::new(-24.0, 0.0, 0.0),
    };
    let mut obs = Vec::with_capacity(200);
    for (i, p) in tgt_pts.iter().enumerate() {
        if obs.len() >= 200 {
            break;
        }
        let s = truth_inv.transform_point3(*p);
        let mo = Vec3::new(s.x, -s.z, s.y);
        let c = camera.rotation * mo + camera.translation;
        if c.z <= 1.0 {
            continue;
        }
        let norm = Vec2::new(
            c.x / c.z + rng.range(-0.002, 0.002) as f32,
            c.y / c.z + rng.range(-0.002, 0.002) as f32,
        );
        obs.push(ColourObservation { world: *p, norm, keyframe: i as u32, moved_px: 10.0, searched: false, sensor: None });
    }
    let constraints = ColourConstraints {
        obs,
        camera,
        proposal: Some(truth),
        proposal_support: 180,
        moving: None,
        proposal_rms_px: 1.5,
        repeat_mm: None,
        repeat_durable: None,
        repeat_provisional: None,
    };
    let gates_px = [16.0f64, 16.0, 8.0, 4.0, 4.0];
    let terms = ColourTerms { c: &constraints, lambda: 4.0 * 0.25 / 2.25, huber_px: 1.5 * 1.5, gates_px: &gates_px, support_gate_px: 4.0, surface_floor: 0.01, unmoved: None };
    let gates_mm = [30.0f32, 15.0, 8.0, 4.0, 2.0];
    let guess = Transform::from_rotation_translation(glam::Quat::IDENTITY, Vec3::ZERO);

    // Warm up, then time both fits over the same repetitions.
    let reps = 20u32;
    for _ in 0..3 {
        let _ = align(&src, &target, guess, &gates_mm, 10);
        let _ = align_joint(&src, &target, guess, &gates_mm, 10, Some(&terms));
    }
    let t0 = Instant::now();
    for _ in 0..reps {
        let _ = align(&src, &target, guess, &gates_mm, 10);
    }
    let align_ms = t0.elapsed().as_secs_f64() * 1000.0 / reps as f64;
    let t0 = Instant::now();
    for _ in 0..reps {
        let _ = align_joint(&src, &target, guess, &gates_mm, 10, Some(&terms));
    }
    let joint_ms = t0.elapsed().as_secs_f64() * 1000.0 / reps as f64;
    let t0 = Instant::now();
    for _ in 0..reps {
        let _ = align_joint(&src, &target, guess, &gates_mm, 10, None);
    }
    let none_ms = t0.elapsed().as_secs_f64() * 1000.0 / reps as f64;

    let r = align_joint(&src, &target, guess, &gates_mm, 10, Some(&terms));
    println!("surfels {} observations {} gates {:?} iterations 10", src.len(), constraints.obs.len(), gates_mm);
    println!("align            {align_ms:.3} ms");
    println!("align_joint None {none_ms:.3} ms (bit-identical path)");
    println!("align_joint Some {joint_ms:.3} ms  ratio {:.3} (bound 1.10)", joint_ms / align_ms);
    println!(
        "joint result: inliers {} rmse {:.3} mm | colour support {} rms {:.3} px weak_ratio {:.2e} spin share {:.3}",
        r.geometry.inliers, r.geometry.rmse_mm, r.diag.colour_support, r.diag.colour_rms_px, r.diag.weak_ratio, r.diag.spin_dir_info_share
    );
}
