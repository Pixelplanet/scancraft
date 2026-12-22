//! What single frames add to the voxels, and that they can be taken out again.

mod common;

use common::*;
use glam::{DVec3, IVec3, Quat, Vec3};
use scancraft_core::{BackProjection, DepthMap, EdgeFilter, Transform};
use scancraft_tsdf::*;

/// Sensor at the origin looking along +Y at a wall 300 mm away.
fn wall_at(scale_mm: f32) -> DepthMap {
    let wall = Block::new([100.0, 10.0, 100.0]).at(DVec3::new(0.0, 310.0, 0.0));
    render_with(&[wall], &Transform::default(), CAMERA, scale_mm)
}

/// Every direction of every brick between the sensor and a little behind the wall, in a slim
/// column round the viewing axis.
fn column(voxel_mm: f32) -> SlotPlan {
    let side = 8.0 * voxel_mm;
    let r = (12.0 / side).ceil() as i32;
    let keys = (-r..=r).flat_map(move |x| {
        (-r..=r).flat_map(move |z| {
            ((200.0 / side) as i32..(310.0 / side) as i32).flat_map(move |y| (0..6).map(move |dir| SlotKey { brick: IVec3::new(x, y, z), dir }))
        })
    });
    plan_of(keys, voxel_mm)
}

/// Pixel a point in the sensor frame falls on.
fn pixel(p: Vec3) -> (i32, i32) {
    let u = CAMERA.fx * p.x / p.y + CAMERA.cx;
    let v = CAMERA.cy - CAMERA.fy * p.z / p.y;
    ((u + 0.5).floor() as i32, (v + 0.5).floor() as i32)
}

fn one_frame(f: &Prepared, cfg: &TsdfConfig) -> CpuVolume {
    let mut v = CpuVolume::new(&column(cfg.voxel_mm), cfg).unwrap();
    v.integrate(&f.texels, &f.params).unwrap();
    v
}

#[test]
fn missing_and_edge_pixels_are_unknown() {
    let cfg = config();
    let mut depth = wall_at(0.01);
    // Left half: a hole 9 pixels wide. Right half: a step the edge filter rejects on both sides.
    let hole = |u: i32| (311..320).contains(&u);
    for i in 0..depth.data.len() {
        let u = i as i32 % WIDTH as i32;
        if hole(u) {
            depth.data[i] = 0;
        } else if u >= 330 {
            depth.data[i] += 2_000;
        }
    }
    let usable = depth.valid_mask(&BackProjection { min_mm: 0.0, max_mm: f32::INFINITY, edge: Some(EdgeFilter::default()) });
    let f = prepare(&depth, &Transform::default(), &cfg);
    let v = one_frame(&f, &cfg);
    let (mut unknown, mut free, mut on_edge) = (0, 0, 0);
    for (p, _, voxel) in voxels(&v) {
        let (a, b) = pixel(p);
        if usable[(b * WIDTH as i32 + a) as usize] {
            free += voxel.free();
        } else {
            unknown += 1;
            on_edge += (!hole(a)) as usize;
            assert_eq!(voxel, Voxel::default(), "a vote along an unknown ray at {p}");
        }
    }
    println!("{unknown} voxels on unknown rays ({on_edge} at edges), {free} free votes elsewhere");
    assert!(unknown > 10_000 && on_edge > 1_000 && free > 100_000);
}

#[test]
fn unfused_pixels_vote_free_only() {
    let cfg = config();
    let depth = wall_at(0.01);
    let pose = Transform::default();
    // The left half was cropped away before fusing.
    let kept: Vec<(Vec3, Vec3)> = fused_points(&depth).into_iter().filter(|p| pixel(p.0).0 >= 320).collect();
    let (texels, params, stats) = prepare_frame(&depth, &kept, Some(EdgeFilter::default()), &pose, &cfg).unwrap();
    assert_eq!((stats.fused_points, stats.matched), (kept.len(), kept.len()));
    let v = one_frame(&Prepared { texels, params, stats, pose }, &cfg);
    let (mut votes, mut free, mut front) = ([0u32; 2], 0, 0);
    for (p, _, voxel) in voxels(&v) {
        let side = (pixel(p).0 >= 320) as usize;
        votes[side] += voxel.votes();
        if side == 0 {
            free += voxel.free();
            // In front of the wall by more than the largest free margin (1 mm + 0.4 %).
            if p.y < 297.0 {
                front += 1;
                assert_eq!(voxel.free(), 1, "no free vote at {p}");
            }
        }
    }
    println!("unfused half: {} surface votes, {free} free votes ({front} voxels well in front); fused half {}", votes[0], votes[1]);
    assert_eq!(votes[0], 0);
    assert!(front > 100_000 && votes[1] > 10_000);

    let (texels, params, _) = prepare_frame(&depth, &[], Some(EdgeFilter::default()), &pose, &cfg).unwrap();
    assert!(texels.texels.iter().any(|t| t[0] != 0));
    assert!(touched_slots(&texels, &params, &pose).is_empty());
}

#[test]
fn fallback_normals_do_not_vote() {
    let cfg = config();
    let mut depth = wall_at(0.01);
    // Isolated columns one pixel wide have no neighbours to take a normal from.
    for (i, d) in depth.data.iter_mut().enumerate() {
        if i % 8 != 0 {
            *d = 0;
        }
    }
    let pose = Transform::default();
    let points: Vec<(Vec3, Vec3)> =
        depth.to_point_cloud(0.0, 10_000.0).points.iter().map(|p| (Vec3::from_array(p.position), Vec3::from_array(p.normal))).collect();
    let (texels, params, stats) = prepare_frame(&depth, &points, None, &pose, &cfg).unwrap();
    println!("{stats:?}");
    assert_eq!((stats.matched, stats.fallback_normals, stats.free_only), (points.len(), points.len(), points.len()));
    let v = one_frame(&Prepared { texels, params, stats, pose }, &cfg);
    assert_eq!(voxels(&v).map(|(.., x)| x.votes()).sum::<u32>(), 0);

    // A real normal that happens to point at the sensor is no fallback.
    let depth = wall_at(0.01);
    let points = fused_points(&depth);
    let (.., stats) = prepare_frame(&depth, &points, Some(EdgeFilter::default()), &pose, &cfg).unwrap();
    assert_eq!((stats.matched, stats.fallback_normals, stats.grazing), (points.len(), 0, 0));
}

#[test]
fn pixel_match_works_at_both_scales() {
    let cfg = config();
    let part = Block::new([40.0, 40.0, 5.0]);
    for scale in [0.01, 0.1] {
        for (i, d) in directions(12, 0.2).into_iter().enumerate() {
            let pose = look_at(DVec3::ZERO, d, 250.0 + 20.0 * i as f64, i as f64);
            let depth = render_with(&[part], &pose, CAMERA, scale);
            let mut points = fused_points(&depth);
            // The tracker stores points rounded a little.
            for (p, _) in &mut points {
                *p = (*p * 1024.0).round() / 1024.0;
            }
            assert!(points.len() > 1_000);
            let (.., stats) = prepare_frame(&depth, &points, Some(EdgeFilter::default()), &pose, &cfg).unwrap();
            assert_eq!((stats.fused_points, stats.matched), (points.len(), points.len()), "scale {scale}");
            // The tolerance follows the depth unit: 0.02 mm at 0.01 mm per unit, 0.06 mm at 0.1.
            let shifted: Vec<(Vec3, Vec3)> = points.iter().map(|&(p, n)| (p * ((p.y + 0.05) / p.y), n)).collect();
            let (.., stats) = prepare_frame(&depth, &shifted, Some(EdgeFilter::default()), &pose, &cfg).unwrap();
            assert_eq!(stats.matched, if scale == 0.1 { points.len() } else { 0 }, "scale {scale}");
            // Points of another image, 1 mm nearer, belong to no pixel.
            let moved: Vec<(Vec3, Vec3)> = points.iter().map(|&(p, n)| (p * ((p.y - 1.0) / p.y), n)).collect();
            let (.., stats) = prepare_frame(&depth, &moved, Some(EdgeFilter::default()), &pose, &cfg).unwrap();
            assert_eq!(stats.matched, 0, "scale {scale}");
        }
    }
}

/// 20 views of a small thin plate, all round.
fn plate_frames(cfg: &TsdfConfig) -> Vec<Prepared> {
    let part = Block::new([10.0, 7.0, 0.5]);
    let poses: Vec<Transform> = directions(20, -1.0).iter().enumerate().map(|(i, &d)| look_at(DVec3::ZERO, d, 280.0, i as f64)).collect();
    frames(&[part], &poses, cfg)
}

fn words(v: &CpuVolume) -> &[u32] {
    bytemuck::cast_slice(v.slots())
}

fn differing(a: &CpuVolume, b: &CpuVolume) -> usize {
    assert_eq!(a.keys(), b.keys());
    words(a).iter().zip(words(b)).filter(|(x, y)| x != y).count()
}

#[test]
fn order_does_not_matter() {
    let cfg = config();
    let frames = plate_frames(&cfg);
    let slots = plan(&frames, &cfg).unwrap();
    let fuse_in = |order: &[usize]| {
        let mut v = CpuVolume::new(&slots, &cfg).unwrap();
        order.iter().for_each(|&i| v.integrate(&frames[i].texels, &frames[i].params).unwrap());
        v
    };
    let straight = fuse_in(&(0..20).collect::<Vec<_>>());
    assert!(words(&straight).iter().filter(|&&w| w != 0).count() > 100_000);
    for step in [7, 11, 19] {
        let shuffled: Vec<usize> = (0..20).map(|i| (i * step + 3) % 20).collect();
        assert_eq!(differing(&straight, &fuse_in(&shuffled)), 0);
    }
}

#[test]
fn unfuse_is_exact() {
    let cfg = config();
    let frames = plate_frames(&cfg);
    let slots = plan(&frames, &cfg).unwrap();
    let mut all = CpuVolume::new(&slots, &cfg).unwrap();
    frames.iter().for_each(|f| all.integrate(&f.texels, &f.params).unwrap());
    let mut some = CpuVolume::new(&slots, &cfg).unwrap();
    for (i, f) in frames.iter().enumerate() {
        if i % 3 == 0 {
            all.unfuse(&f.texels, &f.params);
        } else {
            some.integrate(&f.texels, &f.params).unwrap();
        }
    }
    assert_eq!((all.frames(), some.frames()), (13, 13));
    assert_eq!(differing(&all, &some), 0);
}

#[test]
fn frames_without_a_rigid_pose_or_camera_are_refused() {
    let cfg = config();
    let depth = wall_at(0.1);
    let prepare = |depth: &DepthMap, pose: Transform| prepare_frame(depth, &[], None, &pose, &cfg).map(|_| ());
    assert_eq!(prepare(&depth, Transform::default()), Ok(()));
    assert_eq!(prepare(&depth, Transform { scale: Vec3::splat(1.01), ..Default::default() }), Err(TsdfError::ScaledPose));
    assert_eq!(prepare(&depth, Transform::from_translation(Vec3::NAN)), Err(TsdfError::ScaledPose));
    assert_eq!(prepare(&depth, Transform { rotation: Quat::from_xyzw(0.0, 0.0, 0.0, 0.0), ..Default::default() }), Err(TsdfError::ScaledPose));
    let bare = DepthMap { intrinsics: None, ..depth };
    assert_eq!(prepare(&bare, Transform::default()), Err(TsdfError::NoIntrinsics));
}

#[test]
fn a_full_volume_refuses_frames() {
    let cfg = config();
    let texels = FrameTexels { width: 1, height: 1, texels: vec![[0, 0]] };
    let mut depth = DepthMap::new(1, 1, 0.01, vec![0]);
    depth.intrinsics = Some(CAMERA);
    let (_, params, _) = prepare_frame(&depth, &[], None, &Transform::default(), &cfg).unwrap();
    let mut v = CpuVolume::new(&plan_of([], 0.4), &cfg).unwrap();
    for _ in 0..MAX_FRAMES {
        v.integrate(&texels, &params).unwrap();
    }
    assert_eq!(v.integrate(&texels, &params), Err(TsdfError::TooManyFrames));
}
