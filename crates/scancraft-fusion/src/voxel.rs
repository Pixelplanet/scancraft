use scancraft_core::{ColorRgba, Point3D, PointCloud};
use std::collections::HashMap;

/// Voxel grid based point cloud downsampling and fusion filter
pub struct VoxelFilter {
    pub voxel_size_mm: f32,
}

impl VoxelFilter {
    pub fn new(voxel_size_mm: f32) -> Self {
        Self { voxel_size_mm }
    }

    /// Consolidate dense point cloud into voxel grid centroids
    pub fn filter(&self, cloud: &PointCloud) -> PointCloud {
        if self.voxel_size_mm <= 1e-4 {
            return cloud.clone();
        }

        let inv_size = 1.0 / self.voxel_size_mm;
        let mut grid: HashMap<(i32, i32, i32), (Point3D, usize)> = HashMap::new();

        for p in &cloud.points {
            let key = (
                (p.position[0] * inv_size).floor() as i32,
                (p.position[1] * inv_size).floor() as i32,
                (p.position[2] * inv_size).floor() as i32,
            );

            let entry = grid.entry(key).or_insert((
                Point3D {
                    position: [0.0; 3],
                    normal: [0.0; 3],
                    color: ColorRgba::BLACK,
                    confidence: 0.0,
                },
                0,
            ));

            entry.0.position[0] += p.position[0];
            entry.0.position[1] += p.position[1];
            entry.0.position[2] += p.position[2];
            entry.0.normal[0] += p.normal[0];
            entry.0.normal[1] += p.normal[1];
            entry.0.normal[2] += p.normal[2];
            entry.0.confidence += p.confidence;
            entry.0.color = p.color;
            entry.1 += 1;
        }

        // A HashMap iterates in an order that depends on the process's random hasher seed: sorting
        // the voxels by key makes the same input give the same output (and so the same result from
        // every tool downstream, e.g. alignment after a Downsample) in every run.
        let mut cells: Vec<((i32, i32, i32), (Point3D, usize))> = grid.into_iter().collect();
        cells.sort_unstable_by_key(|(key, _)| *key);
        let mut out = PointCloud::new();
        for (_, (mut pt, count)) in cells {
            let inv_count = 1.0 / (count as f32);
            pt.position[0] *= inv_count;
            pt.position[1] *= inv_count;
            pt.position[2] *= inv_count;
            pt.normal[0] *= inv_count;
            pt.normal[1] *= inv_count;
            pt.normal[2] *= inv_count;
            pt.confidence *= inv_count;
            out.push(pt);
        }

        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cloud(points: impl IntoIterator<Item = Point3D>) -> PointCloud {
        PointCloud::from_points(points.into_iter().collect())
    }

    fn scattered(n: usize) -> Vec<Point3D> {
        (0..n)
            .map(|i| {
                let f = i as f32;
                Point3D::new([(f * 0.37).sin() * 10.0, (f * 0.71).cos() * 10.0, (f * 1.13).sin() * 10.0]).with_normal([0.0, 0.0, 1.0])
            })
            .collect()
    }

    /// The output used to come out in `HashMap` order, which differs from process to process (and
    /// from one map to the next): the same cloud gave a different point list, and everything
    /// downstream (alignment after a Downsample) could give a different result. The output is now
    /// sorted by voxel key, so two runs give the same points in the same order.
    #[test]
    fn filtering_is_deterministic() {
        let points = scattered(4000);
        let filter = VoxelFilter::new(0.5);
        let (a, b) = (filter.filter(&cloud(points.iter().copied())), filter.filter(&cloud(points.iter().copied())));
        assert!(a.len() > 100, "{}", a.len());
        assert_eq!(a.len(), b.len());
        for (k, (x, y)) in a.points.iter().zip(&b.points).enumerate() {
            assert_eq!(x.position, y.position, "point {k}");
            assert_eq!(x.normal, y.normal, "normal {k}");
        }
        // In voxel-key order (a centroid stays inside its voxel).
        let key = |p: &Point3D| {
            let s = |v: f32| (v / 0.5).floor() as i32;
            (s(p.position[0]), s(p.position[1]), s(p.position[2]))
        };
        assert!(a.points.windows(2).all(|w| key(&w[0]) <= key(&w[1])), "not in voxel-key order");
    }

    #[test]
    fn a_tiny_voxel_size_leaves_the_cloud_as_it_is() {
        let points = scattered(10);
        let out = VoxelFilter::new(0.0).filter(&cloud(points.iter().copied()));
        assert_eq!(out.points.len(), points.len());
    }
}
