//! The volume against a second kernel, written in f64 from the rules in
//! `docs/architecture/tsdf-fusion.md` without looking at speed.

mod common;

use common::*;
use glam::{DVec3, IVec3, Vec3};
use rayon::prelude::*;
use scancraft_core::{EdgeFilter, Transform};
use scancraft_tsdf::*;

/// One frame's effect on a voxel: sum, surface votes, free votes.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
struct Vote {
    s: i64,
    n: u32,
    f: u32,
}

/// The rules for one voxel, and how far the closest decision was from going the other way (in
/// pixels or mm): f32 may decide differently there.
fn reference(p: DVec3, dir: u8, f: &Prepared, tau: f64) -> (Vote, f64) {
    const SCALE: f64 = 0.01f32 as f64;
    let (w, h) = (f.texels.width as i64, f.texels.height as i64);
    let (fx, fy) = (CAMERA.fx as f64, CAMERA.fy as f64);
    let (cx, cy) = (CAMERA.cx as f64, CAMERA.cy as f64);
    let q = f.pose.rotation.as_dquat().normalize().inverse() * (p - f.pose.translation.as_dvec3());
    let none = Vote::default();
    let mut close = f64::MAX;
    let mut over = |value: f64, limit: f64| {
        close = close.min((value - limit).abs());
        value > limit
    };
    if !over(q.y, 50.0) {
        return (none, close);
    }
    let texel = |u: i64, v: i64| if u < 0 || v < 0 || u >= w || v >= h { [0, 0] } else { f.texels.texels[(v * w + u) as usize] };
    let depth = |u: i64, v: i64| (texel(u, v)[0] & 0xffff) as f64 * SCALE;
    let project = |q: DVec3| (fx * q.x / q.y + cx, cy - fy * q.z / q.y);
    let to_edge = |x: f64| 0.5 - (x - x.floor() - 0.5).abs();

    let (fu, fv) = project(q);
    let (u, v) = ((fu + 0.5).floor() as i64, (fv + 0.5).floor() as i64);
    for x in [fu, fu + 0.5, fv, fv + 0.5] {
        over(to_edge(x), 0.0);
    }
    let nearest = depth(u, v);
    if nearest == 0.0 {
        return (none, close);
    }
    let (u0, v0) = (fu.floor() as i64, fv.floor() as i64);
    let four = [depth(u0, v0), depth(u0 + 1, v0), depth(u0, v0 + 1), depth(u0 + 1, v0 + 1)];
    let step = four.iter().fold(0.0, |a: f64, b| a.max(*b)) - four.iter().fold(f64::MAX, |a, b| a.min(*b));
    let mut d = nearest;
    if four.iter().all(|&x| x > 0.0) && !over(step, 1.5 + 0.004 * nearest) {
        let (a, b) = (fu - fu.floor(), fv - fv.floor());
        d = (four[0] * (1.0 - a) + four[1] * a) * (1.0 - b) + (four[2] * (1.0 - a) + four[3] * a) * b;
    }
    let r = d - q.y;
    let free = Vote { f: over(r, 1.0 + 0.004 * d) as u32, ..none };
    let [word, normal] = texel(u, v);
    let mask = word >> 16;
    if mask == 0 {
        return (if over(r, tau) { free } else { none }, close);
    }
    let on = q / q.y;
    let n = decode_normal(normal).as_dvec3();
    let sd = r * (-n.dot(on)).max(0.05 * on.length());
    if over(sd, tau) {
        return (free, close);
    }
    if !over(sd, -tau) || mask >> dir & 1 == 0 {
        return (none, close);
    }
    if over(r.abs(), 1.5 * tau) {
        let foot = q - n * sd;
        let (a, b) = project(foot);
        over(to_edge(a + 0.5), 0.0);
        over(to_edge(b + 0.5), 0.0);
        let there = depth((a + 0.5).floor() as i64, (b + 0.5).floor() as i64);
        if there == 0.0 || over((there - foot.y).abs() * -n.dot(on) / on.length(), 0.4) {
            return (none, close);
        }
    }
    (Vote { s: (sd * 1024.0 + 0.5).floor() as i64, n: 1, f: 0 }, close)
}

#[test]
fn the_volume_follows_the_written_rules() {
    // Two thin plates with a step and a gap, a wall behind them that is measured but not fused, and
    // depth noise: every branch of the kernel is taken.
    let part = [Block::new([14.0, 10.0, 0.5]), Block::new([6.0, 10.0, 0.6]).at(DVec3::new(-3.0, 0.0, 4.0))];
    let wall = Block::new([80.0, 80.0, 2.0]).at(DVec3::new(0.0, 0.0, -25.0));
    let poses: Vec<Transform> = directions(10, 0.15).iter().enumerate().map(|(i, &d)| look_at(DVec3::ZERO, d, 290.0, i as f64)).collect();
    for voxel_mm in [0.4, 0.7] {
        let cfg = TsdfConfig { voxel_mm, ..config() };
        let frames: Vec<Prepared> = poses
            .iter()
            .enumerate()
            .map(|(i, pose)| {
                let mut depth = render(&[part[0], part[1], wall], pose);
                add_noise(&mut depth, 0.1, i as u32);
                let fused: Vec<(Vec3, Vec3)> = fused_points(&depth).into_iter().filter(|p| pose.transform_point3(p.0).z > -10.0).collect();
                let (texels, params, stats) = prepare_frame(&depth, &fused, Some(EdgeFilter::default()), pose, &cfg).unwrap();
                Prepared { texels, params, stats, pose: *pose }
            })
            .collect();
        let v = fuse(&frames, &cfg);
        // Voxels, with surface votes, with free votes, differing away from every threshold.
        let counts = v
            .keys()
            .par_iter()
            .zip(v.slots())
            .map(|(key, slot)| {
                let mut out = [0usize; 4];
                for (i, got) in slot.iter().enumerate() {
                    let i = i as i32;
                    let p = (key.brick * 8 + IVec3::new(i % 8, i / 8 % 8, i / 64)).as_dvec3() * voxel_mm as f64;
                    let (mut sum, mut close) = (Vote::default(), f64::MAX);
                    for f in &frames {
                        let (x, c) = reference(p, key.dir, f, cfg.tau_mm() as f64);
                        sum = Vote { s: sum.s + x.s, n: sum.n + x.n, f: sum.f + x.f };
                        close = close.min(c);
                    }
                    let same = (got.votes(), got.free()) == (sum.n, sum.f) && (got.s as i64 - sum.s).abs() <= sum.n as i64;
                    out[0] += 1;
                    out[1] += (sum.n > 0) as usize;
                    out[2] += (sum.f > 0) as usize;
                    out[3] += (!same && close > 1e-3) as usize;
                }
                out
            })
            .reduce(|| [0; 4], |a, b| std::array::from_fn(|i| a[i] + b[i]));
        println!("{voxel_mm} mm: {} voxels, {} with surface votes, {} with free votes, {} differ", counts[0], counts[1], counts[2], counts[3]);
        assert!(counts[1] > 5_000 && counts[2] > 10_000);
        assert_eq!(counts[3], 0);
    }
}
