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
    /// True when `view` is missing or covers less than 35 % of this frame's own registration points.
    pub sparse_view: bool,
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
    /// Deepest `p.y` inside the closed-then-eroded interior of the measured surface (0 if outside).
    interior_y: Vec<f32>,
    /// Shallowest `p.y` over the unclosed 3x3 measured neighbourhood (0 if any of the 9 cells lacks
    /// measured points or their depth span exceeds `SMOOTH_SPAN_MM`). Never bridges a gap.
    measured_low: Vec<f32>,
    low: [f32; 2],
    cells: [usize; 2],
    size: f32,
}

/// Width of a cell on the surface, mm.
const CELL_MM: f32 = 3.0;
/// Largest depth span (mm) across neighbours allowed when closing/eroding `Near::covers`.
const SMOOTH_SPAN_MM: f32 = 12.0;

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
        let mut max_y = vec![0.0f32; cells[0] * cells[1]];
        let mut min_y = vec![f32::MAX; cells[0] * cells[1]];
        for (p, r) in points.iter().zip(&rays) {
            let c = cell(r);
            start[c + 1] += 1;
            max_y[c] = max_y[c].max(p.y);
            min_y[c] = min_y[c].min(p.y);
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
        let (w, h) = (cells[0], cells[1]);
        let mut closed_max = max_y.clone();
        let mut closed_min = min_y.clone();
        for y in 0..h {
            for x in 0..w {
                let c = y * w + x;
                if closed_max[c] > 0.0 {
                    continue;
                }
                for (dx, dy) in [(1isize, 0isize), (0, 1), (1, 1), (1, -1)] {
                    let (x1, y1) = (x as isize - dx, y as isize - dy);
                    let (x2, y2) = (x as isize + dx, y as isize + dy);
                    if x1 >= 0
                        && x1 < w as isize
                        && y1 >= 0
                        && y1 < h as isize
                        && x2 >= 0
                        && x2 < w as isize
                        && y2 >= 0
                        && y2 < h as isize
                    {
                        let c1 = y1 as usize * w + x1 as usize;
                        let c2 = y2 as usize * w + x2 as usize;
                        if max_y[c1] > 0.0 && max_y[c2] > 0.0 {
                            let hi = max_y[c1].max(max_y[c2]);
                            let lo = min_y[c1].min(min_y[c2]);
                            if hi - lo <= SMOOTH_SPAN_MM {
                                closed_max[c] = hi;
                                closed_min[c] = lo;
                                break;
                            }
                        }
                    }
                }
            }
        }
        let mut interior_y = vec![0.0f32; w * h];
        let mut measured_low = vec![0.0f32; w * h];
        if w >= 3 && h >= 3 {
            for y in 1..h - 1 {
                for x in 1..w - 1 {
                    let c = y * w + x;
                    let n = [c, c - w, c + w, c - 1, c + 1];
                    if n.iter().all(|&k| closed_max[k] > 0.0) {
                        let hi = n.iter().fold(0.0f32, |acc, &k| acc.max(closed_max[k]));
                        let lo = n.iter().fold(f32::MAX, |acc, &k| acc.min(closed_min[k]));
                        if hi - lo <= SMOOTH_SPAN_MM {
                            interior_y[c] = closed_max[c];
                        }
                    }
                    // Free space requires the cell and its four direct neighbours to hold real
                    // measured points (no morphological closing across thin walls or gaps), stay
                    // smooth within `SMOOTH_SPAN_MM`, and have no foreground surface sticking out
                    // in any of the 8 surrounding cells.
                    if n.iter().all(|&k| max_y[k] > 0.0) {
                        let cross_hi = n.iter().fold(0.0f32, |acc, &k| acc.max(max_y[k]));
                        let mut m_lo = n.iter().fold(f32::MAX, |acc, &k| acc.min(min_y[k]));
                        for dy in -1isize..=1 {
                            let row = (y as isize + dy) as usize * w;
                            for dx in -1isize..=1 {
                                let k = row + (x as isize + dx) as usize;
                                if max_y[k] > 0.0 {
                                    m_lo = m_lo.min(min_y[k]);
                                }
                            }
                        }
                        if cross_hi - m_lo <= SMOOTH_SPAN_MM {
                            measured_low[c] = m_lo;
                        }
                    }
                }
            }
        }
        Self {
            points: sorted,
            start,
            interior_y,
            measured_low,
            low,
            cells,
            size,
        }
    }

    /// True when `p` projects into the closed-then-eroded interior of the measured surface.
    pub fn covers(&self, p: Vec3, behind_mm: f32) -> bool {
        self.cell_of(p)
            .is_some_and(|c| self.interior_y[c] > 0.0 && p.y <= self.interior_y[c] + behind_mm)
    }

    /// Shallowest depth of the unclosed 3x3 measured surface around the ray to `p`, if all 9 cells
    /// directly hold smooth measured points.
    pub fn measured_low(&self, p: Vec3) -> Option<f32> {
        let c = self.cell_of(p)?;
        let low = self.measured_low[c];
        (low > 0.0).then_some(low)
    }

    /// True when the measured points in the 3x3 cells around `p`'s ray tightly enclose the ray
    /// without a stripped-feature gap (left+right and down+up spans both `<= 3.5 mm`).
    pub fn encloses_ray(&self, p: Vec3) -> bool {
        let Some(c) = self.cell_of(p) else {
            return false;
        };
        if self.measured_low[c] <= 0.0 {
            return false;
        }
        let (w, h) = (self.cells[0], self.cells[1]);
        let (cx, cy) = (c % w, c / w);
        if cx == 0 || cy == 0 || cx + 1 >= w || cy + 1 >= h {
            return false;
        }
        let r = ray(p);
        let (mut lx, mut rx, mut lz, mut rz) = (f32::MAX, f32::MAX, f32::MAX, f32::MAX);
        let (mut lu, mut ru, mut lv, mut rv) = (f32::MAX, f32::MAX, f32::MAX, f32::MAX);
        const INV_SQRT2: f32 = std::f32::consts::FRAC_1_SQRT_2;
        for y in cy - 1..=cy + 1 {
            let row = y * w;
            for (q, _) in
                &self.points[self.start[row + cx - 1] as usize..self.start[row + cx + 2] as usize]
            {
                let dx = (q.x / q.y - r[0]) * q.y;
                let dz = (q.z / q.y - r[1]) * q.y;
                if dz.abs() <= 2.5 {
                    if dx <= 0.0 {
                        lx = lx.min(-dx);
                    }
                    if dx >= 0.0 {
                        rx = rx.min(dx);
                    }
                }
                if dx.abs() <= 2.5 {
                    if dz <= 0.0 {
                        lz = lz.min(-dz);
                    }
                    if dz >= 0.0 {
                        rz = rz.min(dz);
                    }
                }
                let u = (dx + dz) * INV_SQRT2;
                let v = (dx - dz) * INV_SQRT2;
                if v.abs() <= 2.5 {
                    if u <= 0.0 {
                        lu = lu.min(-u);
                    }
                    if u >= 0.0 {
                        ru = ru.min(u);
                    }
                }
                if u.abs() <= 2.5 {
                    if v <= 0.0 {
                        lv = lv.min(-v);
                    }
                    if v >= 0.0 {
                        rv = rv.min(v);
                    }
                }
            }
        }
        lx + rx <= 3.5 && lz + rz <= 3.5 && lu + ru <= 3.5 && lv + rv <= 3.5
    }

    fn cell_of(&self, p: Vec3) -> Option<usize> {
        if p.y <= 1.0 || self.points.is_empty() {
            return None;
        }
        let r = ray(p);
        let cx_f = (r[0] - self.low[0]) / self.size;
        let cy_f = (r[1] - self.low[1]) / self.size;
        if cx_f < 0.0 || cy_f < 0.0 || cx_f >= self.cells[0] as f32 || cy_f >= self.cells[1] as f32 {
            return None;
        }
        Some(cy_f as usize * self.cells[0] + cx_f as usize)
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
        let mut frame = Self {
            near: Near::new(&points),
            points,
            normals,
            view: data.view.as_ref(),
            sparse_view: false,
            centre,
        };
        if frame.view.is_none() {
            frame.sparse_view = true;
        } else {
            let step = frame.points.len().div_ceil(120).max(1);
            let default_margin = Margin::default();
            let (mut hit, mut all) = (0usize, 0usize);
            for k in (0..frame.points.len()).step_by(step) {
                hit += usize::from(
                    frame.sight(frame.points[k], frame.normals[k], &default_margin)
                        != Sight::Unknown,
                );
                all += 1;
            }
            frame.sparse_view = (hit as f64 / all.max(1) as f64) < 0.35;
        }
        frame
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

    /// True when the projected `FreeSpaceView` cell is missing/zero and this frame's smooth
    /// interior of measured registration points covers the ray to `p`.
    pub fn covers(&self, p: Vec3, n: Vec3, margin: &Margin) -> bool {
        if p.y <= 1.0 || -n.dot(p.normalize()) < margin.min_facing {
            return false;
        }
        if let Some(view) = self.view {
            let k = view.intrinsics();
            let u = (k.fx * p.x / p.y + k.cx).round();
            let v = (k.fy * -p.z / p.y + k.cy).round();
            if u >= 0.0 && v >= 0.0 && u < view.width() as f32 && v < view.height() as f32 {
                if view.near_u16()[v as usize * view.width() + u as usize] != 0 {
                    return false;
                }
            }
        }
        self.near.covers(p, margin.behind_mm)
    }

    /// For a point [`Frame::covers`]: whether the unclosed 3x3 measured surface can judge free
    /// space here, and if so whether `p` stands clearly before it. Returns `None` over closed gaps
    /// or stripped thin-feature bands (> 3.5 mm across) so thin walls are never called free space.
    pub fn before_surface(&self, p: Vec3, margin: &Margin) -> Option<bool> {
        let near = self.near.measured_low(p)?;
        if p.y < near - 2.0 * margin.at(p.y) {
            self.near.encloses_ray(p).then_some(true)
        } else {
            Some(false)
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

    #[test]
    fn near_covers_measured_surface_without_free_space_view() {
        let mut points = Vec::new();
        for ix in -10..=10 {
            for iz in -10..=10 {
                points.push(Vec3::new(ix as f32 * 2.0, 300.0, iz as f32 * 2.0));
            }
        }
        let normals = vec![Vec3::NEG_Y; points.len()];
        let data = KeyframeData {
            id: 0,
            pose: scancraft_core::Transform::default(),
            rmse_mm: 0.0,
            visibility_conflict: 0.0,
            new_points: points.len(),
            discarded: false,
            keyframe: true,
            imu: None,
            centroid: Vec3::new(0.0, 300.0, 0.0),
            points: points
                .iter()
                .zip(&normals)
                .map(|(p, n)| (p.to_array(), [(n.x * 127.0) as i8, (n.y * 127.0) as i8, (n.z * 127.0) as i8]))
                .collect(),
            view: None,
            registration: Vec::new(),
            coarse_voxels: None,
            leave_out_still: false,
        };
        let frame = Frame::new(&data);
        let m = Margin::default();
        assert!(frame.covers(Vec3::new(0.0, 300.0, 0.0), Vec3::NEG_Y, &m));
        assert!(frame.covers(Vec3::new(2.0, 290.0, 2.0), Vec3::NEG_Y, &m));
        assert!(!frame.covers(Vec3::new(0.0, 320.0, 0.0), Vec3::NEG_Y, &m), "occluded behind");
        assert!(!frame.covers(Vec3::new(0.0, 300.0, 0.0), Vec3::Y, &m), "back-facing");
        assert!(!frame.covers(Vec3::new(24.0, 300.0, 0.0), Vec3::NEG_Y, &m), "no silhouette halo");
        assert!(!frame.covers(Vec3::new(80.0, 300.0, 0.0), Vec3::NEG_Y, &m), "outside patch");

        // A depth step (> SMOOTH_SPAN_MM jump) must not be bridged or included in interior_y.
        let mut step_points = Vec::new();
        for ix in -10..=10 {
            for iz in -10..=10 {
                if ix == 0 {
                    continue;
                }
                let y = if ix < 0 { 300.0 } else { 330.0 };
                step_points.push(Vec3::new(ix as f32 * 2.0, y, iz as f32 * 2.0));
            }
        }
        let step_data = KeyframeData {
            points: step_points
                .iter()
                .map(|p| (p.to_array(), [0, -127, 0]))
                .collect(),
            ..data.clone()
        };
        let step_frame = Frame::new(&step_data);
        assert!(
            !step_frame.covers(Vec3::new(0.0, 300.0, 0.0), Vec3::NEG_Y, &m),
            "depth step must not be bridged"
        );
        assert!(
            step_frame.covers(Vec3::new(-10.0, 300.0, 0.0), Vec3::NEG_Y, &m),
            "flat side still covered"
        );

        // A non-zero FreeSpaceView cell must never be overridden by covers().
        let k = scancraft_core::PinholeIntrinsics {
            fx: 300.0,
            fy: 300.0,
            cx: 4.0,
            cy: 4.0,
        };
        let mut near = vec![0u16; 9 * 9];
        near[4 * 9 + 4] = 3000; // 300.0 mm at centre ray (0, y, 0)
        let view = FreeSpaceView::from_u16(9, 9, k, 0.1, near).expect("valid view");
        let with_view = KeyframeData {
            view: Some(view),
            ..data
        };
        let vf = Frame::new(&with_view);
        assert!(
            !vf.covers(Vec3::new(0.0, 300.0, 0.0), Vec3::NEG_Y, &m),
            "non-zero view cell blocks covers()"
        );
        assert!(
            vf.covers(Vec3::new(6.0, 300.0, 0.0), Vec3::NEG_Y, &m),
            "zero view cell still falls back to covers()"
        );

        // A 1-cell gap closed by `covers()` must never judge free space (`before_surface` == None),
        // while an unclosed 3x3 measured interior judges points clearly in front as `Some(true)`.
        let mut gapped = Vec::new();
        for ix in -10..=10 {
            for iz in -10..=10 {
                if ix == 0 && iz == 0 {
                    continue;
                }
                gapped.push(Vec3::new(ix as f32 * 3.0, 300.0, iz as f32 * 3.0));
            }
        }
        let gap_data = KeyframeData {
            points: gapped.iter().map(|p| (p.to_array(), [0, -127, 0])).collect(),
            registration: gapped.iter().map(|p| (p.to_array(), [0, -127, 0])).collect(),
            view: None,
            ..step_data
        };
        let gf = Frame::new(&gap_data);
        assert!(
            gf.covers(Vec3::new(0.0, 280.0, 0.0), Vec3::NEG_Y, &m),
            "1-cell gap still covered for surface fit"
        );
        assert_eq!(
            gf.before_surface(Vec3::new(0.0, 280.0, 0.0), &m),
            None,
            "closed gap must not assert free space"
        );
        assert_eq!(
            gf.before_surface(Vec3::new(15.0, 280.0, 15.0), &m),
            Some(true),
            "solid 3x3 interior sees point in front as free space"
        );
        assert_eq!(
            gf.before_surface(Vec3::new(15.0, 300.0, 15.0), &m),
            Some(false),
            "solid 3x3 interior sees surface point as not free space"
        );
    }
}
