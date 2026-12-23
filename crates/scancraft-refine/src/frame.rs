//! One stored frame, prepared for pairing: its own measurement as a thinned point set with a
//! nearest-neighbour index, and the free space it saw.

use glam::Vec3;
use scancraft_align::cloud::Index;
use scancraft_slam::{FreeSpaceView, KeyframeData, VoxelMap};

/// Grid of the registration sample made for frames stored without one (as the tracker's).
const SAMPLE_MM: f32 = 2.5;

pub struct Frame<'a> {
    pub points: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub index: Index,
    pub view: Option<&'a FreeSpaceView>,
    /// Mean of `points`.
    pub centre: Vec3,
}

/// What a view says about a point given in its sensor frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sight {
    /// The sensor looked through the point at something clearly behind it.
    Through,
    /// The point lies about where the sensor measured surface.
    Surface,
    /// Outside the picture, no usable value there, behind the surface, or seen edge-on.
    Unknown,
}

impl<'a> Frame<'a> {
    pub fn new(data: &'a KeyframeData) -> Self {
        let unpack = |v: &[([f32; 3], [i8; 3])]| -> Vec<(Vec3, Vec3)> {
            v.iter().map(|(p, n)| (Vec3::from(*p), Vec3::new(n[0] as f32, n[1] as f32, n[2] as f32).normalize_or_zero())).filter(|(p, n)| p.is_finite() && *n != Vec3::ZERO).collect()
        };
        // `points` may hold surface of earlier frames, carried along by a guessed pose; the
        // registration sample is the frame's own measurement.
        let sample = if data.registration.is_empty() {
            VoxelMap::from_points(SAMPLE_MM, unpack(&data.points).into_iter()).surfels().iter().map(|s| (s.position, s.normal)).collect()
        } else {
            unpack(&data.registration)
        };
        let (points, normals): (Vec<Vec3>, Vec<Vec3>) = sample.into_iter().unzip();
        let centre = points.iter().copied().sum::<Vec3>() / points.len().max(1) as f32;
        Self { index: Index::new(points.clone()), points, normals, view: data.view.as_ref(), centre }
    }

    /// `p` and its normal `n` are in this frame's sensor frame.
    pub fn sight(&self, p: Vec3, n: Vec3, margin: &Margin) -> Sight {
        let Some(view) = self.view else { return Sight::Unknown };
        if p.y <= 1.0 {
            return Sight::Unknown;
        }
        let k = view.intrinsics();
        let u = (k.fx * p.x / p.y + k.cx).round();
        let v = (k.fy * -p.z / p.y + k.cy).round();
        if u < 0.0 || v < 0.0 || u >= view.width() as f32 || v >= view.height() as f32 {
            return Sight::Unknown;
        }
        let raw = view.near_u16()[v as usize * view.width() + u as usize];
        if raw == 0 {
            return Sight::Unknown;
        }
        let near = raw as f32 * view.scale_mm();
        if p.y < near - margin.at(p.y) {
            return Sight::Through;
        }
        // Facing away or edge-on: this sensor would not have measured the point.
        if -n.dot(p.normalize()) < margin.min_facing {
            return Sight::Unknown;
        }
        // The cell holds the nearest depth of its surroundings: a point on a slope lies behind it.
        if p.y <= near + margin.behind_mm {
            Sight::Surface
        } else {
            Sight::Unknown
        }
    }
}

/// How far a point must lie before the measured surface to count as seen through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Margin {
    pub base_mm: f32,
    pub per_mm: f32,
    pub behind_mm: f32,
    /// Cosine between the viewing ray and the surface normal below which a point is edge-on.
    pub min_facing: f32,
}

impl Default for Margin {
    fn default() -> Self {
        Self { base_mm: 2.0, per_mm: 0.003, behind_mm: 6.0, min_facing: 0.3 }
    }
}

impl Margin {
    fn at(&self, depth_mm: f32) -> f32 {
        self.base_mm + self.per_mm * depth_mm
    }
}
