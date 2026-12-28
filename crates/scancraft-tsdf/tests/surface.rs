//! The fused surface of simple solids against the truth.

mod common;

use common::*;
use glam::{DQuat, DVec3, Vec3};
use scancraft_core::{PinholeIntrinsics, Transform};
use scancraft_mesh::Extracted;
use scancraft_tsdf::*;

/// Orientation of the test plates: no face along a world axis.
fn tilted() -> DQuat {
    DQuat::from_rotation_arc(DVec3::Z, DVec3::new(0.3, 0.5, 0.8).normalize())
}

/// `n` views of the top of `part`, `angle` degrees off its normal, moved a little each time.
fn views(part: &Block, angle: f64, n: usize) -> Vec<Transform> {
    (0..n)
        .map(|i| {
            let t = i as f64;
            let a = (angle + 0.7 * (t * 1.7).sin()).to_radians();
            let turn = 0.05 * t;
            let from = DVec3::new(a.sin() * turn.cos(), a.sin() * turn.sin(), a.cos());
            let target = part.world(DVec3::new((t * 2.1).sin(), (t * 1.3).cos(), part.half.z));
            look_at(target, part.rot * from, 300.0 + 3.0 * (t * 0.9).sin(), 0.1 * t)
        })
        .collect()
}

/// Mean and p99 of the height of the top face over the truth, on a grid of lines, every one of
/// which must cross the face exactly once.
fn top_error(m: &Extracted, part: &Block, half: f64) -> (f64, f64) {
    let lines = crossings(&m.mesh, part, &grid(half, 60));
    let mut errors = Vec::new();
    for l in &lines {
        let up: Vec<f64> = l.iter().filter(|c| c.1 > 0).map(|c| c.0 - part.half.z).collect();
        assert_eq!(up.len(), 1, "a line crosses the top at {up:?}");
        errors.push(up[0]);
    }
    mean_p99(&errors)
}

#[test]
fn plane_is_exact() {
    let cfg = config();
    for rot in [DQuat::IDENTITY, tilted()] {
        let part = Block::new([25.0, 25.0, 5.0]).rotated(rot);
        for angle in [0.0, 30.0, 60.0] {
            let (m, _) = mesh(&fuse(&frames(&[part], &views(&part, angle, 10), &cfg), &cfg), &cfg);
            let (bias, p99) = top_error(&m, &part, 23.0);
            println!("plane at {angle} deg: bias {bias:+.4}, p99 {p99:.4} mm");
            assert!(bias.abs() <= 0.01 && p99 <= 0.03, "{angle}: bias {bias}, p99 {p99}");
        }
    }
}

#[test]
fn off_centre_principal_point() {
    let cfg = config();
    let k = PinholeIntrinsics { cx: 170.6, ..CAMERA };
    let part = Block::new([25.0, 25.0, 5.0]).rotated(tilted());
    let frames: Vec<Prepared> = views(&part, 20.0, 10).iter().map(|p| prepare(&render_with(&[part], p, k, 0.01), p, &cfg)).collect();
    let (m, _) = mesh(&fuse(&frames, &cfg), &cfg);
    let (bias, p99) = top_error(&m, &part, 23.0);
    println!("cx 170.6: bias {bias:+.4}, p99 {p99:.4} mm");
    assert!(bias.abs() <= 0.01, "bias {bias}");
}

#[test]
fn slanted_plane_keeps_its_votes() {
    let cfg = config();
    let part = Block::new([40.0, 40.0, 5.0]).rotated(tilted());
    let v = fuse(&frames(&[part], &views(&part, 75.0, 10), &cfg), &cfg);
    let (mut band, mut empty, mut fewest) = (0, 0, u32::MAX);
    let mut best = std::collections::HashMap::new();
    for (p, _, voxel) in voxels(&v) {
        let l = part.local(p);
        let sd = l.z - part.half.z;
        if l.x.abs() < 20.0 && l.y.abs() < 20.0 && sd.abs() <= cfg.tau_mm() as f64 - 0.02 {
            let n = best.entry(p.to_array().map(f32::to_bits)).or_insert(0);
            *n = voxel.votes().max(*n);
        }
    }
    for &n in best.values() {
        band += 1;
        empty += (n == 0) as usize;
        fewest = fewest.min(n);
    }
    println!("{band} voxels in the band, {empty} without a vote, fewest {fewest}");
    // The band of a 40 x 40 mm patch: nothing may be missing from the slots either.
    let expected = 40.0 * 40.0 * 2.0 * (cfg.tau_mm() as f64 - 0.02) / (cfg.voxel_mm as f64).powi(3);
    assert!((band as f64 / expected - 1.0).abs() < 0.02, "{band} of {expected}");
    assert_eq!(empty, 0);
}

/// How far the mesh of a thin plate reaches past the plate's rim, for views `angles` degrees off its
/// normal, `turns` of them round it.
fn past_the_rim(angles: &[f64], turns: usize) -> f64 {
    let cfg = config();
    let part = Block::new([15.0, 15.0, 0.5]).rotated(tilted());
    let mut poses = Vec::new();
    for angle in angles {
        for turn in 0..turns {
            let a = angle.to_radians();
            let t = turn as f64 * std::f64::consts::TAU / turns as f64;
            poses.push(look_at(DVec3::ZERO, part.rot * DVec3::new(a.sin() * t.cos(), a.sin() * t.sin(), a.cos()), 300.0, 0.3 * t));
        }
    }
    let (m, _) = mesh(&fuse(&frames(&[part], &poses, &cfg), &cfg), &cfg);
    assert!(m.mesh.triangles.len() > 5_000);
    let past = |p: Vec3| part.local(p).abs().truncate().max_element() - 15.0;
    m.mesh.vertices.iter().map(|v| past(Vec3::from_array(v.position))).fold(f64::MIN, f64::max)
}

#[test]
fn plane_does_not_grow_past_a_rim() {
    // Steep views alone are what the foot-point test is for: without it the mesh ends 1.1 to 1.3 mm
    // past the rim there. Square views among them hide that.
    for (angles, turns) in [(&[0.0, 40.0, 70.0][..], 6), (&[75.0], 12), (&[78.0], 12)] {
        let farthest = past_the_rim(angles, turns);
        println!("views at {angles:?} deg: farthest past the rim {farthest:.3} mm");
        assert!(farthest <= 0.5, "{angles:?}: {farthest}");
    }
}

#[test]
fn thin_sheet_keeps_both_faces() {
    let cfg = config();
    for rot in [DQuat::IDENTITY, tilted()] {
        let part = Block::new([15.0, 15.0, 0.5]).rotated(rot);
        let poses: Vec<Transform> = directions(40, -1.0).iter().enumerate().map(|(i, &d)| look_at(DVec3::ZERO, d, 300.0, i as f64)).collect();
        let (m, _) = mesh(&fuse(&frames(&[part], &poses, &cfg), &cfg), &cfg);
        let lines = crossings(&m.mesh, &part, &grid(13.5, 60));
        let (mut top, mut bottom) = (Vec::new(), Vec::new());
        let mut extra = 0;
        for l in &lines {
            let up: Vec<f64> = l.iter().filter(|c| c.1 > 0).map(|c| c.0 - 0.5).collect();
            let down: Vec<f64> = l.iter().filter(|c| c.1 < 0).map(|c| -0.5 - c.0).collect();
            assert!(!up.is_empty() && !down.is_empty(), "a face is missing");
            extra += (up.len() + down.len() > 2) as usize;
            top.push(up[up.len() - 1]);
            bottom.push(down[0]);
        }
        let ((a, pa), (b, pb)) = (mean_p99(&top), mean_p99(&bottom));
        println!("1 mm sheet: bias {a:+.4} / {b:+.4}, p99 {pa:.4} / {pb:.4}, {extra} of {} lines with more layers", lines.len());
        assert!(a.abs() <= 0.03 && b.abs() <= 0.03, "bias {a} / {b}");
        assert_eq!(extra, 0);
    }
}

#[test]
fn one_sided_scan_makes_no_back() {
    let cfg = config();
    let part = Block::new([15.0, 15.0, 1.0]).rotated(tilted());
    let poses: Vec<Transform> = directions(24, 0.5).iter().map(|&d| look_at(DVec3::ZERO, part.rot * d, 300.0, 0.0)).collect();
    let (m, _) = mesh(&fuse(&frames(&[part], &poses, &cfg), &cfg), &cfg);
    assert!(m.mesh.triangles.len() > 5_000);
    // The top and the four sides are seen, the underside is not: nothing may lie behind them.
    let mut deepest = 0f64;
    let mut back = 0;
    for t in 0..m.mesh.triangles.len() {
        let [a, b, c] = corners(&m.mesh, t);
        deepest = deepest.max(-part.sdf((a + b + c) / 3.0));
        let n = part.rot.inverse() * (b - a).cross(c - a).as_dvec3();
        let l = part.local((a + b + c) / 3.0);
        back += (n.normalize_or_zero().z < -0.7 && l.truncate().abs().max_element() < 14.0) as usize;
    }
    println!("deepest triangle {deepest:.3} mm inside, {back} facing backwards");
    assert!(deepest <= 0.5, "{deepest}");
    assert_eq!(back, 0);
}
