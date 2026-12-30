//! Made-up parts seen by a made-up scanner: stored frames at their true poses, and faults put into
//! the poses afterwards. Used by the crate's tests and by `examples/other_objects.rs`.
#![allow(dead_code)]

use glam::{DMat3, DQuat, DVec3, Vec3};
use rayon::prelude::*;
use scancraft_core::{BackProjection, DepthMap, PinholeIntrinsics};
use scancraft_refine::math::Pose;
use scancraft_refine::StoredFrame;
use scancraft_slam::{FreeSpaceView, KeyframeData, VoxelMap};
use scancraft_synth::scan::march;
use scancraft_synth::sdf::{Profile2, Rigid, Shape};

/// Picture of the made-up scanner; the focal length follows the width as on a POP 4.
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub width: u32,
    pub height: u32,
}

impl Camera {
    pub const SMALL: Self = Self {
        width: 200,
        height: 160,
    };
    pub const FULL: Self = Self {
        width: 640,
        height: 512,
    };

    fn intrinsics(&self) -> PinholeIntrinsics {
        let f = 654.8 * self.width as f32 / 640.0;
        PinholeIntrinsics {
            fx: f,
            fy: f,
            cx: self.width as f32 * 0.5 - 0.5,
            cy: self.height as f32 * 0.5 - 0.5,
        }
    }
}

/// The scanner `distance` mm from `target`, `turn` degrees round it and `up` degrees above it.
pub fn orbit(target: DVec3, distance: f64, turn: f64, up: f64) -> Pose {
    let (s, c) = turn.to_radians().sin_cos();
    let (su, cu) = up.to_radians().sin_cos();
    let out = DVec3::new(c * cu, s * cu, su);
    let forward = -out;
    let right = forward.cross(DVec3::Z).normalize();
    let above = right.cross(forward);
    Pose {
        q: DQuat::from_mat3(&DMat3::from_cols(right, forward, above)).normalize(),
        t: target + out * distance,
    }
}

/// The depth image of `scene` (world frame) from `pose`.
pub fn depth(scene: &(impl Fn(DVec3) -> f64 + Sync), pose: &Pose, camera: Camera) -> DepthMap {
    let k = camera.intrinsics();
    let scale = 0.02;
    let data: Vec<u16> = (0..camera.width * camera.height)
        .into_par_iter()
        .map(|i| {
            let (u, v) = ((i % camera.width) as f64, (i / camera.width) as f64);
            let ray = DVec3::new(
                (u - k.cx as f64) / k.fx as f64,
                1.0,
                -(v - k.cy as f64) / k.fy as f64,
            );
            let length = ray.length();
            march(scene, pose.t, pose.q * (ray / length), 100.0, 700.0)
                .map_or(0, |t| (t / length / scale).round().min(65535.0) as u16)
        })
        .collect();
    DepthMap::new(camera.width, camera.height, scale as f32, data).with_intrinsics(k)
}

/// A depth image as the tracker stores it, at `pose`.
pub fn store(id: u64, depth: &DepthMap, pose: &Pose, block: u32) -> KeyframeData {
    let cloud = depth.to_point_cloud_with(&BackProjection::filtered(150.0, 600.0));
    let oriented: Vec<(Vec3, Vec3)> = cloud
        .points
        .iter()
        .map(|p| (Vec3::from(p.position), Vec3::from(p.normal)))
        .collect();
    let pack = |mm: f32| -> Vec<([f32; 3], [i8; 3])> {
        VoxelMap::from_points(mm, oriented.iter().copied())
            .surfels()
            .iter()
            .map(|s| {
                (
                    s.position.to_array(),
                    s.normal.to_array().map(|v| (v * 127.0).round() as i8),
                )
            })
            .collect()
    };
    let registration = pack(2.5);
    let centroid = registration.iter().map(|p| Vec3::from(p.0)).sum::<Vec3>()
        / registration.len().max(1) as f32;
    let points = pack(0.5);
    KeyframeData {
        id,
        pose: pose.to_transform(),
        rmse_mm: 0.1,
        visibility_conflict: 0.0,
        new_points: points.len(),
        discarded: false,
        keyframe: true,
        imu: None,
        centroid,
        points,
        view: FreeSpaceView::from_depth(depth, block),
        registration,
        coarse_voxels: None,
        leave_out_still: false,
    }
}

/// Frames as the check takes them: one session, 66 ms apart.
pub fn stored(frames: &[KeyframeData]) -> Vec<StoredFrame<'_>> {
    frames
        .iter()
        .enumerate()
        .map(|(i, data)| StoredFrame {
            data,
            session: 0,
            number: i as u64 + 1,
            time_ms: (i as u64 + 1) * 66,
        })
        .collect()
}

/// `pose` as the frame's pose.
pub fn put(frame: &mut KeyframeData, pose: &Pose) {
    frame.pose = pose.to_transform();
}

/// A turn by `degrees` about the upright axis through `centre`, then a shift.
pub fn motion(centre: DVec3, degrees: f64, shift: DVec3) -> Pose {
    Pose::small(
        &[0.0, 0.0, degrees.to_radians(), shift.x, shift.y, shift.z],
        centre,
    )
}

fn boxed(center: [f64; 3], half: [f64; 3], round: f64) -> Shape {
    Shape::Box {
        center,
        half,
        round,
    }
}

/// An angle bracket with a rib and two holes: no symmetry.
pub fn bracket() -> Shape {
    let hole = |x: f64, y: f64, r: f64| Shape::Prism {
        profile: Profile2::Circle {
            center: [x, y],
            radius: r,
        },
        z0: -5.0,
        z1: 60.0,
    };
    let foot = Shape::subtract(
        boxed([0.0, 0.0, 6.0], [50.0, 32.0, 6.0], 1.0),
        vec![hole(28.0, 14.0, 7.0), hole(30.0, -16.0, 4.0)],
    );
    let wall = boxed([-43.0, 0.0, 35.0], [7.0, 32.0, 35.0], 1.0);
    let rib = boxed([-20.0, 12.0, 20.0], [20.0, 4.0, 14.0], 1.0).placed(Rigid::axis_angle(
        [0.0, 1.0, 0.0],
        25.0,
        [0.0, 0.0, 0.0],
    ));
    Shape::union(vec![foot, wall, rib])
}

/// A square block with one small boss: from four sides nearly the same.
pub fn block_with_boss() -> Shape {
    Shape::union(vec![
        boxed([0.0, 0.0, 25.0], [30.0, 30.0, 25.0], 2.0),
        Shape::Cylinder {
            a: [14.0, 9.0, 49.0],
            b: [14.0, 9.0, 56.0],
            radius: 6.0,
        },
    ])
}

/// A brick 80x50x50 mm with one 4 mm-radius boss on an end face: large flat faces that slide,
/// and only the boss tells a wrong turn from a right one.
pub fn brick() -> Shape {
    Shape::union(vec![
        boxed([0.0, 0.0, 25.0], [40.0, 25.0, 25.0], 2.0),
        Shape::Cylinder {
            a: [39.0, 0.0, 25.0],
            b: [46.0, 0.0, 25.0],
            radius: 4.0,
        },
    ])
}

/// A smooth upright cylinder: nothing tells its turn.
pub fn cylinder() -> Shape {
    Shape::Cylinder {
        a: [0.0, 0.0, 0.0],
        b: [0.0, 0.0, 70.0],
        radius: 32.0,
    }
}

/// A smooth ball: nothing tells any turn.
pub fn ball() -> Shape {
    Shape::Sphere {
        center: [0.0, 0.0, 28.0],
        radius: 35.0,
    }
}

/// A flat plate larger than any picture.
pub fn plate() -> Shape {
    boxed([0.0, 0.0, -5.0], [600.0, 600.0, 5.0], 0.0)
}

/// A small part, 28x20x27 mm, with one boss on top so its sides are not all alike.
pub fn small_part() -> Shape {
    Shape::union(vec![
        boxed([0.0, 0.0, 11.5], [14.0, 10.0, 11.5], 1.0),
        Shape::Cylinder {
            a: [6.0, 4.0, 23.0],
            b: [6.0, 4.0, 27.0],
            radius: 3.5,
        },
    ])
}
