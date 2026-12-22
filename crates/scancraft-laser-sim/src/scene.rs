//! What the simulated cameras look at: an exact shape placed before the scanner, and how its
//! surface reflects light.

use glam::{DMat3, DVec3};
use scancraft_synth::{Rigid, Shape};
use std::sync::Arc;

/// How a surface point reflects.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Look {
    /// Diffuse reflectance; white paper is 1.
    pub albedo: f64,
    /// Extra return of the fill light (retro-reflective stickers).
    pub glow: f64,
    /// Strength of a mirror-like lobe of the laser light.
    pub shine: f64,
    /// Share of what a mirror would show of a neighbouring face.
    pub mirror: f64,
}

impl Look {
    pub const fn matt(albedo: f64) -> Self {
        Look { albedo, glow: 0.0, shine: 0.0, mirror: 0.0 }
    }
}

type LookFn = dyn Fn(DVec3, DVec3) -> Look + Send + Sync;

/// A shape in front of the cameras (rectified left optical frame, mm).
#[derive(Clone)]
pub struct Scene {
    pub name: String,
    shape: Arc<Shape>,
    turn: DMat3,
    move_by: DVec3,
    /// Share of the distance a ray may step: 1 for exact distances.
    stride: f64,
    /// Look at a point of the shape's own frame with its normal.
    look: Arc<LookFn>,
}

/// Rays end here, mm from the camera.
const FAR: f64 = 900.0;
const NEAR: f64 = 60.0;

impl Scene {
    /// `pose` takes the shape's frame to the cameras' frame. `exact`: the shape's distance
    /// function is exact or a lower bound (not a height field or a smooth intersection).
    pub fn new(name: &str, shape: Shape, pose: Rigid, exact: bool, look: impl Fn(DVec3, DVec3) -> Look + Send + Sync + 'static) -> Self {
        Self {
            name: name.into(),
            shape: Arc::new(shape),
            turn: DMat3::from_quat(pose.quat()),
            move_by: DVec3::from_array(pose.translation),
            stride: if exact { 1.0 } else { 0.5 },
            look: Arc::new(look),
        }
    }

    /// Camera frame to the shape's frame.
    pub fn local(&self, p: DVec3) -> DVec3 {
        self.turn.transpose() * (p - self.move_by)
    }

    pub fn distance(&self, p: DVec3) -> f64 {
        self.shape.sdf(self.local(p))
    }

    /// Outward normal in the camera frame.
    pub fn normal(&self, p: DVec3) -> DVec3 {
        self.turn * self.shape.normal(self.local(p))
    }

    pub fn look(&self, p: DVec3, normal: DVec3) -> Look {
        (self.look)(self.local(p), self.turn.transpose() * normal)
    }

    /// First hit `origin + t dir`, `t` between the bounds.
    pub fn march(&self, origin: DVec3, dir: DVec3, from: f64, to: f64) -> Option<f64> {
        let (o, d) = (self.local(origin), self.turn.transpose() * dir);
        let len = d.length();
        let at = |t: f64| self.shape.sdf(o + d * t);
        let (mut t, mut outside) = (from, from);
        for _ in 0..20_000 {
            let s = at(t);
            if s <= 0.0 {
                if t == from {
                    return Some(t);
                }
                let (mut a, mut b) = (outside, t);
                while (b - a) * len > 1e-6 {
                    let m = 0.5 * (a + b);
                    if at(m) <= 0.0 {
                        b = m;
                    } else {
                        a = m;
                    }
                }
                return Some(0.5 * (a + b));
            }
            outside = t;
            // At least 2 micrometres, so rays along a surface end.
            t += (s * self.stride).max(0.002) / len;
            if t > to {
                return None;
            }
        }
        None
    }

    /// Where a camera ray (`dir.z` = 1) first meets the shape; `t` is the depth.
    pub fn hit(&self, camera: DVec3, dir: DVec3) -> Option<f64> {
        self.march(camera, dir, NEAR, FAR)
    }

    /// Whether nothing stands between a surface point and `eye`, and the surface faces it.
    pub fn sees(&self, p: DVec3, normal: DVec3, eye: DVec3) -> bool {
        let to = eye - p;
        normal.dot(to) > 0.0 && self.march(p + normal * 0.01, to, 0.0, 0.98).is_none()
    }
}

/// A flat plate facing the cameras: its front face is at z = 0 of the plate's frame.
pub fn plate(half_x: f64, half_y: f64, thick: f64) -> Shape {
    Shape::Box { center: [0.0, 0.0, 0.5 * thick], half: [half_x, half_y, 0.5 * thick], round: 0.0 }
}
