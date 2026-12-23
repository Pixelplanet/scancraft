//! One stored frame, prepared for pairing: its own measurement as a thinned point set with a
//! nearest-neighbour lookup, and the free space it saw.

use glam::Vec3;
use scancraft_slam::{FreeSpaceView, KeyframeData, VoxelMap};

/// Grid of the registration sample made for frames stored without one (as the tracker's).
const SAMPLE_MM: f32 = 2.5;

pub struct Frame<'a> {
    pub points: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub near: Near,
    pub view: Option<&'a FreeSpaceView>,
    /// Mean of `points`.
    pub centre: Vec3,
}

/// Finds the nearest point within a few millimetres. The points of a frame were seen by one sensor,
/// so they are sorted into cells of the viewing direction: a query looks at a handful of cells, where
/// a k-d tree walks down a dozen levels. The answer is the same.
pub struct Near {
    /// Points with their places, cell after cell.
    points: Vec<(Vec3, u32)>,
    /// First entry of each cell, and the end.
    start: Vec<u32>,
    low: [f32; 2],
    cells: [usize; 2],
    size: f32,
}

/// Width of a cell on the surface, mm.
const CELL_MM: f32 = 3.0;

fn ray(p: Vec3) -> [f32; 2] {
    [p.x / p.y, p.z / p.y]
}

impl Near {
    fn new(points: &[Vec3]) -> Self {
        let rays: Vec<[f32; 2]> = points.iter().map(|p| ray(*p)).collect();
        let (mut low, mut high) = ([f32::MAX; 2], [f32::MIN; 2]);
        for r in &rays {
            for k in 0..2 {
                low[k] = low[k].min(r[k]);
                high[k] = high[k].max(r[k]);
            }
        }
        let depth = points.iter().map(|p| p.y).sum::<f32>() / points.len().max(1) as f32;
        let widest = if points.is_empty() {
            0.0
        } else {
            (high[0] - low[0]).max(high[1] - low[1])
        };
        // At most 1000 cells across, whatever the points are.
        let size = (CELL_MM / depth.max(1.0)).max(widest / 1000.0);
        let cells = std::array::from_fn(|k| {
            if points.is_empty() {
                1
            } else {
                ((high[k] - low[k]) / size) as usize + 1
            }
        });
        let cell = |r: &[f32; 2]| {
            ((r[1] - low[1]) / size) as usize * cells[0] + ((r[0] - low[0]) / size) as usize
        };
        let mut start = vec![0u32; cells[0] * cells[1] + 1];
        for r in &rays {
            start[cell(r) + 1] += 1;
        }
        for c in 1..start.len() {
            start[c] += start[c - 1];
        }
        let mut next = start.clone();
        let mut sorted = vec![(Vec3::ZERO, 0); points.len()];
        for (i, (p, r)) in points.iter().zip(&rays).enumerate() {
            let at = &mut next[cell(r)];
            sorted[*at as usize] = (*p, i as u32);
            *at += 1;
        }
        Self {
            points: sorted,
            start,
            low,
            cells,
            size,
        }
    }

    /// (squared distance, place) of the nearest point no farther than `reach`; of equally near ones
    /// the first.
    pub fn nearest(&self, p: Vec3, reach: f32) -> Option<(f32, usize)> {
        if p.y <= reach + 1.0 || self.points.is_empty() {
            return None;
        }
        let r = ray(p);
        // A point within `reach` lies at least this deep, and its ray differs by at most this much.
        let side = |k: usize| reach * (1.0 + r[k].abs()) / (p.y - reach) + 1e-6;
        let range = |k: usize| {
            let (from, to) = (
                (r[k] - side(k) - self.low[k]) / self.size,
                (r[k] + side(k) - self.low[k]) / self.size,
            );
            (to >= 0.0 && from < self.cells[k] as f32)
                .then(|| (from.max(0.0) as usize, (to as usize).min(self.cells[k] - 1)))
        };
        let ((x0, x1), (y0, y1)) = (range(0)?, range(1)?);
        let mut best = (reach * reach, usize::MAX);
        for y in y0..=y1 {
            let row = y * self.cells[0];
            for (q, i) in
                &self.points[self.start[row + x0] as usize..self.start[row + x1 + 1] as usize]
            {
                let d = q.distance_squared(p);
                if d < best.0 || (d == best.0 && (*i as usize) < best.1) {
                    best = (d, *i as usize);
                }
            }
        }
        (best.1 != usize::MAX).then_some(best)
    }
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
            v.iter()
                .map(|(p, n)| {
                    (
                        Vec3::from(*p),
                        Vec3::new(n[0] as f32, n[1] as f32, n[2] as f32).normalize_or_zero(),
                    )
                })
                .filter(|(p, n)| p.is_finite() && p.y > 1.0 && *n != Vec3::ZERO)
                .collect()
        };
        // `points` may hold surface of earlier frames, carried along by a guessed pose; the
        // registration sample is the frame's own measurement.
        let sample = if data.registration.is_empty() {
            VoxelMap::from_points(SAMPLE_MM, unpack(&data.points))
                .surfels()
                .iter()
                .map(|s| (s.position, s.normal))
                .collect()
        } else {
            unpack(&data.registration)
        };
        let (points, normals): (Vec<Vec3>, Vec<Vec3>) = sample.into_iter().unzip();
        let centre = points.iter().copied().sum::<Vec3>() / points.len().max(1) as f32;
        Self {
            near: Near::new(&points),
            points,
            normals,
            view: data.view.as_ref(),
            centre,
        }
    }

    /// `p` and its normal `n` are in this frame's sensor frame.
    pub fn sight(&self, p: Vec3, n: Vec3, margin: &Margin) -> Sight {
        let Some(view) = self.view else {
            return Sight::Unknown;
        };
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
        Self {
            base_mm: 2.0,
            per_mm: 0.003,
            behind_mm: 6.0,
            min_facing: 0.3,
        }
    }
}

impl Margin {
    fn at(&self, depth_mm: f32) -> f32 {
        self.base_mm + self.per_mm * depth_mm
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_align::cloud::{Index, Rng};

    #[test]
    fn the_nearest_point_is_the_one_a_tree_finds() {
        let mut rng = Rng::new(3);
        let points: Vec<Vec3> = (0..3000)
            .map(|_| {
                Vec3::new(
                    rng.unit() * 160.0 - 80.0,
                    250.0 + rng.unit() * 90.0,
                    rng.unit() * 140.0 - 70.0,
                )
            })
            .collect();
        let (near, tree) = (Near::new(&points), Index::new(points.clone()));
        let mut found = 0;
        for reach in [3.0f32, 6.0, 15.0] {
            for _ in 0..3000 {
                let p = Vec3::new(
                    rng.unit() * 200.0 - 100.0,
                    240.0 + rng.unit() * 110.0,
                    rng.unit() * 180.0 - 90.0,
                );
                let want = tree.nearest(p).filter(|(d, _)| *d <= reach * reach);
                assert_eq!(
                    near.nearest(p, reach).map(|n| n.0),
                    want.map(|w| w.0),
                    "{p}"
                );
                found += usize::from(want.is_some());
            }
        }
        assert!(found > 1000, "{found}");
        assert_eq!(
            Near::new(&[]).nearest(Vec3::new(0.0, 300.0, 0.0), 3.0),
            None
        );
    }
}
