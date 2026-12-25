use super::*;
use glam::{Quat, Vec3};
use std::path::PathBuf;

const W: usize = 160;
const H: usize = 120;
const F: f32 = 120.0;
const BALL: Vec3 = Vec3::new(0.0, 0.1, 0.0);
const RADIUS: f32 = 0.1;

fn put(out: &mut Vec<u8>, values: &[f32]) {
    values.iter().for_each(|v| out.extend_from_slice(&v.to_le_bytes()));
}

fn put_pose(out: &mut Vec<u8>, q: Quat, p: Vec3) {
    put(out, &[q.x, q.y, q.z, q.w, p.x, p.y, p.z]);
}

/// A recording as the headset app writes it (room axes Y up, metres): a camera going round a ball
/// of 100 mm radius that stands on the floor, blue below and red above its middle.
fn ball_recording(frames: usize) -> Vec<u8> {
    let mut out = b"SFSCAN01".to_vec();
    out.extend_from_slice(&(W as i32).to_le_bytes());
    out.extend_from_slice(&(H as i32).to_le_bytes());
    put(&mut out, &[F, F, W as f32 / 2.0 - 0.5, H as f32 / 2.0 - 0.5, 0.001]);
    // Camera axes (Y down, Z forward) on the head (Y up, Z backward), 50 mm above the eyes.
    let (mount_q, mount_p) = (Quat::from_rotation_x(std::f32::consts::PI), Vec3::new(0.0, 0.05, 0.0));
    put_pose(&mut out, mount_q, mount_p);
    for i in 0..frames {
        let a = std::f32::consts::TAU * i as f32 / frames as f32;
        let q = Quat::from_rotation_y(a) * Quat::from_rotation_x(-0.5);
        let eye = BALL + q * Vec3::new(0.0, 0.0, 0.5);
        out.extend_from_slice(b"FRAM");
        out.extend_from_slice(&(i as u32).to_le_bytes());
        out.extend_from_slice(&(i as i64 * 66_000_000).to_le_bytes());
        put_pose(&mut out, q, eye - q * mount_p);
        out.extend_from_slice(&0u32.to_le_bytes());
        let (mut depth, mut color) = (Vec::new(), Vec::new());
        for v in 0..H {
            for u in 0..W {
                let ray = q * mount_q * Vec3::new((u as f32 - W as f32 / 2.0 + 0.5) / F, (v as f32 - H as f32 / 2.0 + 0.5) / F, 1.0);
                let (o, len2) = (eye - BALL, ray.length_squared());
                let b = o.dot(ray) / len2;
                let disc = b * b - (o.length_squared() - RADIUS * RADIUS) / len2;
                let ball = (disc > 0.0).then(|| -b - disc.sqrt());
                let floor = (ray.y < 0.0).then(|| -eye.y / ray.y);
                let t = ball.or(floor).unwrap_or(0.0);
                depth.extend_from_slice(&((t * 1000.0).round() as u16).to_le_bytes());
                color.extend_from_slice(if (eye + ray * t).y > BALL.y { &[255, 0, 0] } else { &[0, 0, 255] });
            }
        }
        out.extend(depth);
        out.extend(color);
    }
    out
}

fn write(name: &str, bytes: &[u8]) -> PathBuf {
    let path = std::env::temp_dir().join(format!("scancraft-headset-{}-{name}", std::process::id()));
    std::fs::write(&path, bytes).unwrap();
    path
}

#[test]
fn a_recording_becomes_a_surface_in_mm_with_z_up() {
    let path = write("ball.sfscan", &ball_recording(40));
    let r = fuse_recording(&path, &FuseConfig::default()).unwrap();
    std::fs::remove_file(&path).unwrap();
    assert_eq!((r.frames, r.skipped, r.cut_off, r.voxel_mm), (40, 0, false, 4.0));
    // The room's Y (up) is ScanCraft's Z: the ball's middle is 100 mm above the floor.
    let middle = Vec3::new(0.0, 0.0, 100.0);
    let (mut ball, mut floor) = (Vec::new(), Vec::new());
    for p in &r.surface.points {
        let (q, n) = (Vec3::from(p.position), Vec3::from(p.normal));
        if q.z > 40.0 {
            ball.push((q.distance(middle) - 100.0).abs());
            assert!(n.dot((q - middle).normalize()) > 0.9, "normal {n} at {q}");
            if q.z > 115.0 {
                assert!(p.color.r > 200 && p.color.b < 60, "{:?} at {q}", p.color);
            }
        } else if (150.0..500.0).contains(&q.truncate().length()) {
            // (Farther out this small camera sees the floor at a flat angle, a few pixels per voxel row.)
            floor.push(q.z.abs());
            assert!(n.z > 0.9, "normal {n} at {q}");
        }
    }
    let p95 = |v: &mut Vec<f32>| {
        v.sort_by(f32::total_cmp);
        v[v.len() * 95 / 100]
    };
    assert!(ball.len() > 2000 && floor.len() > 2000, "{} ball and {} floor points", ball.len(), floor.len());
    let (ball, floor) = (p95(&mut ball), p95(&mut floor));
    assert!(ball < 1.5 && floor < 1.0, "95 % within {ball} mm on the ball, {floor} mm on the floor");
}

#[test]
fn a_cut_off_recording_keeps_its_complete_frames() {
    let whole = ball_recording(6);
    let path = write("cut.sfscan", &whole[..whole.len() - 1000]);
    let r = fuse_recording(&path, &FuseConfig { min_observations: 1, ..Default::default() }).unwrap();
    assert_eq!((r.frames, r.cut_off), (5, true));
    assert!(!r.surface.is_empty());
    std::fs::write(&path, &whole[..64]).unwrap();
    assert!(matches!(fuse_recording(&path, &FuseConfig::default()), Err(RecordingError::Empty)));
    std::fs::write(&path, &whole[..30]).unwrap();
    assert!(matches!(fuse_recording(&path, &FuseConfig::default()), Err(RecordingError::Magic)));
    std::fs::remove_file(&path).unwrap();
}

#[test]
fn damaged_headers_and_poses_are_noticed() {
    let mut bytes = ball_recording(4);
    let frame = 48 + W * H * 5;
    // The second frame has no head pose.
    bytes[64 + frame + 16..64 + frame + 32].fill(0);
    let path = write("pose.sfscan", &bytes);
    let r = fuse_recording(&path, &FuseConfig { min_observations: 1, ..Default::default() }).unwrap();
    assert_eq!((r.frames, r.skipped), (4, 1));
    bytes[64 + frame] = b'X';
    std::fs::write(&path, &bytes).unwrap();
    assert!(matches!(fuse_recording(&path, &FuseConfig::default()), Err(RecordingError::Damaged(_))));
    bytes[8..12].copy_from_slice(&(-5i32).to_le_bytes());
    std::fs::write(&path, &bytes).unwrap();
    assert!(matches!(fuse_recording(&path, &FuseConfig::default()), Err(RecordingError::Damaged(_))));
    std::fs::remove_file(&path).unwrap();
}

#[test]
fn a_scene_too_large_for_the_memory_limit_gets_larger_voxels() {
    let path = write("large.sfscan", &ball_recording(10));
    let r = fuse_recording(&path, &FuseConfig { max_blocks: 400, ..Default::default() }).unwrap();
    std::fs::remove_file(&path).unwrap();
    assert!(r.voxel_mm > 4.0 && !r.surface.is_empty(), "{} mm", r.voxel_mm);
}

#[test]
fn the_headsets_files_are_recognised() {
    let ply = write("surface.ply", b"ply\nformat binary_little_endian 1.0\ncomment steamframe-scanner 1\nend_header\n");
    let other = write("other.ply", b"ply\nformat ascii 1.0\ncomment a scan\nend_header\ncomment steamframe-scanner 1\n");
    let unnamed = write("recording.bin", &ball_recording(1));
    assert!(is_headset_ply(&ply) && !is_headset_ply(&other) && !is_headset_ply(&unnamed));
    assert!(is_recording(&unnamed) && !is_recording(&ply) && is_recording(Path::new("missing.SFSCAN")));
    for p in [ply, other, unnamed] {
        std::fs::remove_file(p).unwrap();
    }
}
