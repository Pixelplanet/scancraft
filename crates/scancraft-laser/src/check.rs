//! A precision check for laser geometry that needs no ground truth: in a static scene the lines
//! of the two cross-line families of two neighbouring frames cross, and where they cross both
//! give the depth of the same surface point. A wrongly identified line is off by several mm
//! there, so the share of crossings that agree measures how many identifications are right.
//! Only valid while the scene moves little between the two frames (a scanner standing still, a
//! slowly turning table).

use scancraft_core::PointCloud;
use std::collections::HashMap;

/// Depth differences (mm) at the crossings of `a` and `b`: for every point of `a`, the nearest
/// point of `b` within `radius` in ray space (`x/y`, `z/y` of the scanner frame, about 1/f per
/// pixel), as `|y_a - y_b|`.
pub fn crossing_depth_differences(a: &PointCloud, b: &PointCloud, radius: f32) -> Vec<f32> {
    let ray = |p: &[f32; 3]| (p[0] / p[1], p[2] / p[1]);
    let cell = |r: (f32, f32)| ((r.0 / radius).floor() as i32, (r.1 / radius).floor() as i32);
    let mut grid: HashMap<(i32, i32), Vec<(f32, f32, f32)>> = HashMap::new();
    for p in b.points.iter() {
        let pos = p.position;
        if pos[1] > 1.0 {
            let r = ray(&pos);
            grid.entry(cell(r)).or_default().push((r.0, r.1, pos[1]));
        }
    }
    let mut out = Vec::new();
    for p in a.points.iter() {
        let pos = p.position;
        if pos[1] <= 1.0 {
            continue;
        }
        let r = ray(&pos);
        let (cx, cy) = cell(r);
        let mut best: Option<(f32, f32)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for &(u, v, y) in grid.get(&(cx + dx, cy + dy)).into_iter().flatten() {
                    let d = ((u - r.0).powi(2) + (v - r.1).powi(2)).sqrt();
                    if d <= radius && best.is_none_or(|b| d < b.0) {
                        best = Some((d, y));
                    }
                }
            }
        }
        if let Some((_, y)) = best {
            out.push((pos[1] - y).abs());
        }
    }
    out
}

/// Summary of [`crossing_depth_differences`] over many frame pairs.
#[derive(Debug, Clone, Default)]
pub struct CrossingReport {
    pub crossings: usize,
    pub within_0_5_mm: usize,
    pub within_2_mm: usize,
    pub median_mm: f32,
}

impl CrossingReport {
    pub fn from_differences(mut d: Vec<f32>) -> Self {
        d.sort_by(f32::total_cmp);
        Self {
            crossings: d.len(),
            within_0_5_mm: d.iter().filter(|&&v| v <= 0.5).count(),
            within_2_mm: d.iter().filter(|&&v| v <= 2.0).count(),
            median_mm: d.get(d.len() / 2).copied().unwrap_or(0.0),
        }
    }

    /// Share of crossings within 0.5 mm, 0 when there are none.
    pub fn agreement(&self) -> f32 {
        self.within_0_5_mm as f32 / self.crossings.max(1) as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_core::Point3D;

    fn cloud(pts: &[[f32; 3]]) -> PointCloud {
        let mut c = PointCloud::new();
        for p in pts {
            c.push(Point3D::new(*p));
        }
        c
    }

    #[test]
    fn crossings_report_the_depth_difference_of_the_same_ray() {
        let a = cloud(&[[0.0, 250.0, 0.0], [10.0, 250.0, 5.0]]);
        // Same rays at depth 250.3 and 260 (scaled), plus a point far away in ray space.
        let b = cloud(&[[0.0, 250.3, 0.0], [10.0 * 260.0 / 250.0, 260.0, 5.0 * 260.0 / 250.0], [100.0, 250.0, 0.0]]);
        let mut d = crossing_depth_differences(&a, &b, 0.0007);
        d.sort_by(f32::total_cmp);
        assert_eq!(d.len(), 2);
        assert!((d[0] - 0.3).abs() < 1e-3 && (d[1] - 10.0).abs() < 1e-3, "{d:?}");
        let r = CrossingReport::from_differences(d);
        assert_eq!((r.crossings, r.within_0_5_mm, r.within_2_mm), (2, 1, 1));
    }
}
