//! Render keyframes for the diagnostic only. The originals are dense surface samples,
//! not meshes. Rasterise tangent discs over them so sparse sampling does not let the
//! scanner see the table through a solid part. Keep the nearest intersection per pixel.
use super::scene::Capture;
use glam::{Quat, Vec3};
use scancraft_align::{cloud::Rng, compose, rigid};
use scancraft_core::{DepthMap, PinholeIntrinsics, Transform};
use scancraft_slam::FreeSpaceView;

const W: usize = 640;
const H: usize = 512;
const K: PinholeIntrinsics = PinholeIntrinsics {
    fx: 742.278,
    fy: 742.278,
    cx: 320.,
    cy: 256.,
};

pub struct Frame {
    pub sensor_from_pass: Transform,
    pub drifted: Transform,
    pub view: FreeSpaceView,
    pub part_only: FreeSpaceView,
}

fn ray(x: usize, y: usize) -> Vec3 {
    Vec3::new((x as f32 - K.cx) / K.fx, 1., (K.cy - y as f32) / K.fy)
}

fn disc(z: &mut [f32], p: Vec3, n: Vec3, radius: f32) {
    let d = p.dot(n);
    if d >= 0. {
        return;
    }
    let u = (K.cx + K.fx * p.x / p.y).round() as i32;
    let v = (K.cy - K.fy * p.z / p.y).round() as i32;
    let r = (1.2 * K.fx * radius / (p.y - radius)).ceil() as i32;
    for y in (v - r).max(0)..=(v + r).min(H as i32 - 1) {
        for x in (u - r).max(0)..=(u + r).min(W as i32 - 1) {
            let line = ray(x as usize, y as usize);
            let t = d / n.dot(line);
            let cell = &mut z[y as usize * W + x as usize];
            if t < *cell && (t * line).distance_squared(p) <= radius * radius {
                *cell = t;
            }
        }
    }
}

pub fn render(c: Capture<'_>, dense: bool) -> Vec<Frame> {
    // About ten samples in a disc on a flat face at either sampling density.
    let radius = if dense { 0.225 } else { 0.9 };
    let mut rng = Rng::new(0x5ca1);
    // When turned over, the bosses extend below the nominal z=0 face.
    let floor = c.surface.iter().map(|(p, _)| c.placement.transform_point3(*p).z).fold(0., f32::min);
    let mut frames = Vec::new();
    for (i, camera) in c.cameras.iter().enumerate() {
        let local = compose(&camera.inverse(), &c.placement);
        let mut z = vec![f32::INFINITY; W * H];
        for &(p, n) in c.surface {
            disc(&mut z, local.transform_point3(p), local.rotation * n, radius);
        }
        let mut depth = DepthMap::new(W as u32, H as u32, 0.01, vec![0; W * H]);
        depth.intrinsics = Some(K);
        for (raw, t) in depth.data.iter_mut().zip(z) {
            if t.is_finite() {
                *raw = ((t + rng.normal() * c.noise) * 100.).round() as u16;
            }
        }
        let part_only = FreeSpaceView::from_depth(&depth, 4).unwrap();
        // An optimistic second reading with a fully measured table. It may have
        // been removed in Clean. Only fill the background, never overwrite a hit.
        for (j, raw) in depth.data.iter_mut().enumerate() {
            if *raw == 0 {
                let t = (floor - camera.translation.z) / (camera.rotation * ray(j % W, j / W)).z;
                if t > 0. && t < 400. {
                    *raw = ((t + rng.normal() * c.noise) * 100.).round() as u16;
                }
            }
        }
        let view = FreeSpaceView::from_depth(&depth, 4).unwrap();
        let phase = i as f32 / (c.cameras.len() - 1) as f32 - 0.5;
        let rot = Quat::from_rotation_y(phase.to_radians());
        let centre = c.placement.translation;
        let drift = rigid(rot, centre - rot * centre + Vec3::Z * (2. * phase));
        frames.push(Frame {
            sensor_from_pass: compose(&c.pass_from_table, camera).inverse(),
            drifted: compose(&c.pass_from_table, &compose(&drift, camera)).inverse(),
            view,
            part_only,
        });
    }
    frames
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{missing_end, scene::Scene};

    #[test]
    fn cropped_floor_still_blocks_the_table_in_both_pass_frames() {
        let mut frames = vec![];
        let s = Scene::record(341, false, false, |c| frames.push(render(c, false)));
        for (k, views) in frames.iter().enumerate() {
            let sign = if k == 0 { 1. } else { -1. };
            let floor = Vec3::new(sign * 18., 0., 4.);
            assert!(s.passes[k]
                .points
                .iter()
                .all(|(p, _)| s.truth[k].transform_point3(*p).distance(floor) > 5.));
            let local = |v: &Frame, p| v.sensor_from_pass.transform_point3(s.truth[k].inverse().transform_point3(p));
            let top = views.last().unwrap();
            assert!(top.part_only.sees_through(local(top, floor + Vec3::Z * 5.), 1.));
            assert!(views.iter().all(|v| !v.view.sees_through(local(v, floor), 0.5)));
            let outside = local(top, Vec3::new(50., 0., 12.));
            assert!(top.view.sees_through(outside, 1.));
            assert!(!top.part_only.sees_through(outside, 1.));
        }
    }

    #[test]
    fn dense_render_does_not_change_the_alignment_clouds() {
        let standard = missing_end::scene(0);
        let dense = missing_end::record(0, true, |_| {});
        for (a, b) in standard.passes.iter().zip(&dense.passes) {
            assert_eq!(a.points, b.points);
        }
        let standard = Scene::new(261, false);
        let dense = Scene::record(261, false, true, |_| {});
        for (a, b) in standard.passes.iter().zip(&dense.passes) {
            assert_eq!(a.points, b.points);
        }
    }
}
