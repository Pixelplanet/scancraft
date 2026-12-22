//! Slot sets and the memory budget.

mod common;

use common::*;
use glam::{DQuat, DVec3};
use scancraft_core::Transform;
use scancraft_tsdf::*;

fn views(n: usize) -> Vec<Transform> {
    directions(n, -1.0).iter().enumerate().map(|(i, &d)| look_at(DVec3::ZERO, d, 300.0, i as f64)).collect()
}

#[test]
fn budget_ladder() {
    let part = Block::new([15.0, 12.0, 1.0]).rotated(DQuat::from_rotation_x(0.6));
    let cfg = config();
    let frames = frames(&[part], &views(12), &cfg);
    let need = |h: f32| plan(&frames, &TsdfConfig { voxel_mm: h, ..cfg }).unwrap().peak.total();
    let needs = LADDER_MM.map(need);
    println!("needs {needs:?} bytes");
    assert!(needs[0] > needs[1] && needs[1] > needs[2]);
    let pick = |budget_bytes: u64| plan(&frames, &TsdfConfig { budget_bytes, ..cfg });
    assert_eq!(pick(needs[0]).unwrap().voxel_mm, 0.4);
    assert_eq!(pick(needs[0] - 1).unwrap().voxel_mm, 0.5);
    assert_eq!(pick(needs[1] - 1).unwrap().voxel_mm, 0.7);
    let Err(TsdfError::OverBudget { slots, bytes, budget }) = pick(needs[2] - 1) else { panic!("over budget") };
    assert!(slots > 0);
    assert_eq!((bytes, budget), (needs[2], needs[2] - 1));
    // The preview does not fall back to finer voxels.
    assert_eq!(TsdfConfig::preview().ladder().collect::<Vec<_>>(), [1.0]);
    // A plan is checked again when the volume is made.
    let plan = pick(needs[0]).unwrap();
    assert!(CpuVolume::new(&plan, &TsdfConfig { budget_bytes: needs[0] - 1, ..cfg }).is_err());
}

#[test]
fn a_coarser_plan_fuses_frames_prepared_for_a_finer_one() {
    let part = Block::new([15.0, 12.0, 1.0]);
    let (fine, coarse) = (config(), TsdfConfig { voxel_mm: 0.7, ..config() });
    let (a, b) = (frames(&[part], &views(12), &fine), frames(&[part], &views(12), &coarse));
    let slots = plan(&b, &coarse).unwrap();
    let fuse = |frames: &[Prepared]| {
        let mut v = CpuVolume::new(&slots, &coarse).unwrap();
        frames.iter().for_each(|f| v.integrate(&f.texels, &f.params).unwrap());
        v
    };
    assert!(fuse(&a).slots() == fuse(&b).slots());
}

#[test]
fn surface_seen_by_one_frame_is_left_out_and_counted() {
    let cfg = config();
    // Two plates; the second one is in a single view.
    let (a, b) = (Block::new([10.0, 10.0, 1.0]), Block::new([10.0, 10.0, 1.0]).at(DVec3::X * 60.0));
    let top = |x: f64, roll: f64| look_at(DVec3::X * x, DVec3::Z, 300.0, roll);
    let mut f = frames(&[a], &[top(0.0, 0.0), top(0.0, 0.5)], &cfg);
    f.extend(frames(&[b], &[top(60.0, 0.0)], &cfg));
    let plan = plan(&f, &cfg).unwrap();
    println!("lost {:.1} mm2", plan.lost_area_mm2);
    // 400 mm² less the pixels the edge filter takes round the rim.
    assert!((370.0..=400.0).contains(&plan.lost_area_mm2), "{}", plan.lost_area_mm2);
    assert!(plan.keys.iter().all(|k| (k.brick.x as f32) * 8.0 * cfg.voxel_mm < 20.0));
    let v = {
        let mut v = CpuVolume::new(&plan, &cfg).unwrap();
        f.iter().for_each(|f| v.integrate(&f.texels, &f.params).unwrap());
        v
    };
    let (_, report) = mesh(&v, &cfg);
    assert_eq!(report.lost_area_mm2, plan.lost_area_mm2);
    assert_eq!((report.frames, report.slots), (3, plan.keys.len()));
}

#[test]
fn surface_without_enough_frames_refuses_the_pass() {
    let cfg = config();
    let part = Block::new([15.0, 12.0, 0.5]);
    let view = |side: f64, roll: f64| look_at(DVec3::ZERO, DVec3::Z * side, 300.0, roll);
    let report = |poses: &[Transform]| {
        let (m, report) = mesh(&fuse(&frames(&[part], poses, &cfg), &cfg), &cfg);
        println!("{} frames: {} triangles, {:.0} mm2 lost, share {:.3}", poses.len(), m.mesh.triangles.len(), report.lost_area_mm2, report.few_votes_share);
        report
    };
    // One frame gives no slots at all; one frame a side gives slots but no triangle.
    for poses in [&[view(1.0, 0.0)][..], &[view(1.0, 0.0), view(-1.0, 0.3)]] {
        let r = report(poses);
        assert_eq!(r.few_votes_share, 1.0);
        assert_eq!(r.check_votes(0.1), Err(TsdfError::TooFewViews { share: 1.0 }));
    }
    let r = TsdfReport::default();
    assert_eq!((r.share_below(12), r.check_votes(0.5).is_err()), (1.0, true), "nothing measured is not enough");
    let many: Vec<Transform> = (0..60).map(|i| view(if i % 2 == 0 { 1.0 } else { -1.0 }, 0.2 * i as f64)).collect();
    let r = report(&many);
    assert!(r.few_votes_share < 0.05 && r.check_votes(0.1).is_ok());
}

#[test]
fn surface_lost_to_the_two_frame_rule_counts_as_few_votes() {
    let cfg = config();
    // Two equal plates, one seen by 40 frames and the other by one: half the surface has one vote.
    let (a, b) = (Block::new([10.0, 10.0, 1.0]), Block::new([10.0, 10.0, 1.0]).at(DVec3::X * 60.0));
    let top = |x: f64, roll: f64| look_at(DVec3::X * x, DVec3::Z, 300.0, roll);
    let poses: Vec<Transform> = (0..40).map(|i| top(0.0, 0.3 * i as f64)).collect();
    let mut f = frames(&[a], &poses, &cfg);
    f.extend(frames(&[b], &[top(60.0, 0.0)], &cfg));
    let (_, r) = mesh(&fuse(&f, &cfg), &cfg);
    println!("lost {:.0} mm2, share {:.3}", r.lost_area_mm2, r.few_votes_share);
    assert!((0.45..0.55).contains(&r.few_votes_share), "{}", r.few_votes_share);
}

#[test]
fn a_face_midway_between_voxel_planes_is_counted() {
    let cfg = config();
    // The top at 1.0 mm lies between the voxel planes 0.8 and 1.2: both are 0.2 mm away, and
    // rounding to 1/1024 mm makes that 0.2002.
    let part = Block::new([15.0, 12.0, 1.0]);
    let poses: Vec<Transform> = (0..16).map(|i| look_at(DVec3::ZERO, DVec3::Z, 300.0, 0.2 * i as f64)).collect();
    let (_, r) = mesh(&fuse(&frames(&[part], &poses, &cfg), &cfg), &cfg);
    let counted: u64 = r.votes.iter().sum();
    let layer = 30.0 * 24.0 / (cfg.voxel_mm as f64).powi(2);
    println!("{counted} surface voxels, {layer:.0} per layer");
    // The sides add a little.
    assert!((0.95..1.15).contains(&(counted as f64 / layer)), "{counted}");
}

#[test]
fn a_voxel_size_that_makes_no_sense_is_refused() {
    let cfg = config();
    let f = frames(&[Block::new([10.0, 10.0, 1.0])], &views(3), &cfg);
    for voxel_mm in [0.0, -0.4, 0.01, 50.0, f32::NAN, f32::INFINITY] {
        let r = plan(&f, &TsdfConfig { voxel_mm, ..cfg });
        assert!(matches!(r, Err(TsdfError::BadVoxelSize { .. })), "{voxel_mm}");
    }
    assert!(plan(&f, &TsdfConfig { voxel_mm: 1.0, ..cfg }).is_ok());
}

#[test]
#[should_panic(expected = "voxel size")]
fn a_counter_wants_a_sensible_voxel_size() {
    SlotCounter::new(0.0);
}

/// Cases 21 and 22 of the evaluation: sheets of 450 x 300 and 900 x 600 mm, both faces scanned.
/// Slots only: no volume is made.
fn sheet_bytes(size: [f64; 2], rot: DQuat) -> [u64; 4] {
    let part = Block::new([size[0] / 2.0, size[1] / 2.0, 1.0]).rotated(rot);
    let cfg = config();
    let mut counters = [0.4, 0.5, 0.7, 1.0].map(SlotCounter::new);
    // A frame covers 258 x 206 mm at 300 mm; every spot is in two or more.
    let steps = |len: f64, view: f64| (2.0 * len / view).ceil() as i32;
    let (nx, ny) = (steps(size[0], 250.0), steps(size[1], 200.0));
    for side in [1.0, -1.0] {
        for ix in 0..=nx {
            for iy in 0..=ny {
                let at = DVec3::new((ix as f64 / nx as f64 - 0.5) * size[0], (iy as f64 / ny as f64 - 0.5) * size[1], side);
                // Straight down, with the image rows along the sheet's long side.
                let (x, z) = (part.rot * DVec3::X, part.rot * DVec3::Y * side);
                let y = -(part.rot * DVec3::Z * side);
                let m = glam::DMat3::from_cols(x, y, z);
                let q = DQuat::from_mat3(&m).as_quat();
                let pose = Transform::from_rotation_translation(q, (part.world(at) - y * 300.0).as_vec3());
                let f = prepare(&render(&[part], &pose), &pose, &cfg);
                assert!(f.stats.matched > 30_000);
                counters.iter_mut().for_each(|c| c.add(&f.texels, &f.params, &pose));
            }
        }
    }
    counters.map(|c| c.finish(0).peak.slots)
}

#[test]
fn large_sheets_match_the_memory_table() {
    let area = 450.0 * 300.0 * 2.0;
    let kb = |b: [u64; 4], area: f64| b.map(|b| b as f64 / 1024.0 / area);
    let diagonal = DQuat::from_rotation_arc(DVec3::Z, DVec3::ONE.normalize());
    let mut lo = [f64::MAX; 4];
    let mut hi = [0f64; 4];
    for (name, rot) in [
        ("flat", DQuat::IDENTITY),
        ("45 deg about x", DQuat::from_rotation_x(std::f64::consts::FRAC_PI_4)),
        ("30 deg about x", DQuat::from_rotation_x(0.52)),
        ("normal (1,1,1)", diagonal),
        ("normal (1,1,2)", DQuat::from_rotation_arc(DVec3::Z, DVec3::new(1.0, 1.0, 2.0).normalize())),
    ] {
        let k = kb(sheet_bytes([450.0, 300.0], rot), area);
        println!("450 x 300, {name}: {k:.3?} KB/mm2 at 0.4 / 0.5 / 0.7 / 1.0");
        for i in 0..4 {
            lo[i] = lo[i].min(k[i]);
            hi[i] = hi[i].max(k[i]);
        }
    }
    let big = kb(sheet_bytes([900.0, 600.0], diagonal), 4.0 * area);
    println!("900 x 600, normal (1,1,1): {big:.3?}");
    println!("range {lo:.3?} .. {hi:.3?}");
    // The table in docs/architecture/tsdf-fusion.md, 0.4 / 0.5 / 0.7 / 1.0 mm.
    let table = [(0.79, 3.45), (0.51, 2.22), (0.26, 0.92), (0.13, 0.46)];
    for (i, (low, high)) in table.into_iter().enumerate() {
        assert!((lo[i] / low - 1.0).abs() < 0.05 && (hi[i] / high - 1.0).abs() < 0.05, "{} .. {}", lo[i], hi[i]);
        assert!((big[i] / high - 1.0).abs() < 0.05, "{}", big[i]);
    }
}
