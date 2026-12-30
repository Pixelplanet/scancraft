//! Free-space evidence from a depth image: where the sensor measured a surface, the space in
//! front of it along the viewing ray is empty. Model points found there are "seen through" and
//! were noise (or misregistered), so fusion removes them (free-space carving).

use glam::Vec3;
use scancraft_core::{DepthMap, PinholeIntrinsics};

/// A reduced-resolution, conservative copy of one depth image for free-space tests. Each cell
/// holds the *nearest* depth of its block of full-resolution pixels and its 3 x 3 neighbourhood,
/// and only where all of them have a measurement: silhouettes, holes and steep slopes therefore
/// never carve, and sub-cell projection errors cannot make a point look "in front".
#[derive(Debug, Clone, PartialEq)]
pub struct FreeSpaceView {
    width: usize,
    height: usize,
    k: PinholeIntrinsics,
    /// Depth scale in millimetres (`raw == 0` where the cell cannot be used).
    scale_mm: f32,
    /// Nearest depth around each cell in `scale_mm` units; 0 where the cell cannot be used.
    near: Vec<u16>,
}

/// The intrinsics of a grid with `b` x `b` pixels per cell.
fn of_cells(k: PinholeIntrinsics, b: usize) -> PinholeIntrinsics {
    let s = 1.0 / b as f32;
    // Pixel centres: full-res pixel u covers [u - 0.5, u + 0.5]; cell c covers b pixels.
    PinholeIntrinsics { fx: k.fx * s, fy: k.fy * s, cx: (k.cx + 0.5) * s - 0.5, cy: (k.cy + 0.5) * s - 0.5 }
}

/// The nearest depth of each cell and the eight around it; 0 (not known) at the border and where
/// one of them is not known.
fn nearest_around(w: usize, h: usize, cells: &[f32]) -> Vec<f32> {
    let mut near = vec![0f32; w * h];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            // (0 is the nearest of all.)
            near[y * w + x] = (0..9).map(|i| cells[(y + i / 3 - 1) * w + x + i % 3 - 1]).fold(f32::MAX, f32::min);
        }
    }
    near
}

/// The cell that `p` (sensor frame) falls into.
fn cell_of(k: &PinholeIntrinsics, w: usize, h: usize, p: Vec3) -> Option<usize> {
    if p.y <= 1.0 {
        return None;
    }
    let (u, v) = ((k.fx * p.x / p.y + k.cx).round(), (k.fy * -p.z / p.y + k.cy).round());
    (u >= 0.0 && v >= 0.0 && u < w as f32 && v < h as f32).then(|| v as usize * w + u as usize)
}

/// How many pixels of each cell of a [`FreeSpaceView`] a frame saw, measured or filled.
pub(crate) struct SeenPixels {
    w: usize,
    h: usize,
    k: PinholeIntrinsics,
    all: usize,
    seen: Vec<usize>,
}

impl SeenPixels {
    /// The pixels of a frame's points (sensor frame, one per pixel), on the grid of its view.
    pub fn of(view: &FreeSpaceView, block: u32, points: &[(Vec3, Vec3)]) -> Self {
        let mut seen = Self { w: view.width, h: view.height, k: view.k, all: block.max(1).pow(2) as usize, seen: vec![0; view.near.len()] };
        points.iter().for_each(|(p, _)| seen.add(*p));
        seen
    }

    /// One more pixel, by its point (sensor frame).
    pub fn add(&mut self, p: Vec3) {
        if let Some(c) = cell_of(&self.k, self.w, self.h, p) {
            self.seen[c] += 1;
        }
    }

    /// Whether every pixel of the point's cell and of those around it was seen: only there may a
    /// view say that the space in front is empty.
    pub fn all_around(&self, p: Vec3) -> bool {
        cell_of(&self.k, self.w, self.h, p).is_some_and(|c| {
            let (x, y) = (c % self.w, c / self.w);
            x > 0 && y > 0 && x + 1 < self.w && y + 1 < self.h && (0..9).all(|i| self.seen[(y + i / 3 - 1) * self.w + x + i % 3 - 1] >= self.all)
        })
    }
}

impl FreeSpaceView {
    /// `block` full-resolution pixels per cell along each axis (4 for the POP 4's 640 x 512).
    /// `None` without intrinsics.
    pub fn from_depth(depth: &DepthMap, block: u32) -> Option<Self> {
        let k = depth.intrinsics?;
        let b = block.max(1) as usize;
        let (fw, fh) = (depth.width as usize, depth.height as usize);
        let (w, h) = (fw / b, fh / b);
        if w < 3 || h < 3 {
            return None;
        }
        // Block minima (0 if any pixel of the block lacks depth).
        let mut blocks = vec![0f32; w * h];
        for by in 0..h {
            for bx in 0..w {
                let mut m = f32::MAX;
                'block: for y in by * b..(by + 1) * b {
                    for x in bx * b..(bx + 1) * b {
                        let raw = depth.data[y * fw + x];
                        if raw == 0 {
                            m = 0.0;
                            break 'block;
                        }
                        m = m.min(raw as f32 * depth.scale_mm);
                    }
                }
                blocks[by * w + bx] = m;
            }
        }
        Some(Self::quantised(w, h, of_cells(k, b), nearest_around(w, h, &blocks)))
    }

    fn quantised(width: usize, height: usize, k: PinholeIntrinsics, near_mm: Vec<f32>) -> Self {
        let max_mm = near_mm.iter().copied().fold(0.0, f32::max);
        let scale_mm = if max_mm <= 6553.5 { 0.1 } else { (max_mm / u16::MAX as f32) * 1.0001 };
        let inv = 1.0 / scale_mm;
        let near: Vec<u16> = near_mm
            .into_iter()
            .map(|d| if d > 0.0 { (d * inv).round().clamp(1.0, u16::MAX as f32) as u16 } else { 0 })
            .collect();
        Self { width, height, k, scale_mm, near }
    }

    /// What the same frame saw with its fill, on the grid of `measured`: `points` are its thinned
    /// points (sensor frame), each with what [`SeenPixels::all_around`] says of it. A cell can be
    /// used if it could be without the fill, or with one point that has everything around it seen.
    pub(crate) fn with_fill(measured: &Self, points: impl Iterator<Item = (Vec3, bool)>) -> Self {
        let (w, h, k) = (measured.width, measured.height, measured.k);
        let (mut cells, mut usable) = (vec![0f32; w * h], vec![false; w * h]);
        for (p, all_around) in points {
            if let Some(c) = cell_of(&k, w, h, p) {
                cells[c] = if cells[c] == 0.0 { p.y } else { cells[c].min(p.y) };
                usable[c] |= all_around;
            }
        }
        let mut near_mm = nearest_around(w, h, &cells);
        for (c, near) in near_mm.iter_mut().enumerate() {
            if measured.near[c] > 0 {
                *near = measured.near[c] as f32 * measured.scale_mm;
            } else if !usable[c] {
                *near = 0.0;
            }
        }
        Self::quantised(w, h, k, near_mm)
    }

    /// Reconstructs a saved free-space view from its quantised `u16` buffer (`0` = invalid cell).
    pub fn from_u16(width: usize, height: usize, k: PinholeIntrinsics, scale_mm: f32, near: Vec<u16>) -> Option<Self> {
        if width < 3
            || height < 3
            || near.len() != width.checked_mul(height)?
            || !(scale_mm > 0.0 && scale_mm.is_finite())
            || !(k.fx.is_finite() && k.fy.is_finite() && k.cx.is_finite() && k.cy.is_finite())
        {
            return None;
        }
        Some(Self { width, height, k, scale_mm, near })
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn intrinsics(&self) -> PinholeIntrinsics {
        self.k
    }

    pub fn scale_mm(&self) -> f32 {
        self.scale_mm
    }

    pub fn near_u16(&self) -> &[u16] {
        &self.near
    }

    /// True if `p` (sensor frame: +X right, +Y forward, +Z up) lies more than `margin_mm` in front
    /// of the surface the sensor measured along its ray.
    pub fn sees_through(&self, p: Vec3, margin_mm: f32) -> bool {
        cell_of(&self.k, self.width, self.height, p).is_some_and(|c| self.near[c] > 0 && p.y < self.near[c] as f32 * self.scale_mm - margin_mm)
    }

    /// Whether `p` (sensor frame) is in the picture and nothing seen stands in front of it.
    pub(crate) fn is_open(&self, p: Vec3, margin_mm: f32) -> bool {
        cell_of(&self.k, self.width, self.height, p).is_some_and(|c| self.near[c] == 0 || self.near[c] as f32 * self.scale_mm > p.y - margin_mm)
    }

    /// The nearest depth measured around `p`'s ray, mm.
    pub(crate) fn depth_at(&self, p: Vec3) -> Option<f32> {
        cell_of(&self.k, self.width, self.height, p).filter(|&c| self.near[c] > 0).map(|c| self.near[c] as f32 * self.scale_mm)
    }

    /// Memory held, bytes (the view is stored with each keyframe so rebuilds carve the same way).
    pub fn size_bytes(&self) -> usize {
        self.near.len() * std::mem::size_of::<u16>()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_points_clearly_in_front_of_interior_measurements_are_seen_through() {
        let k = PinholeIntrinsics { fx: 80.0, fy: 80.0, cx: 31.5, cy: 23.5 };
        let mut data = vec![30000u16; 64 * 48]; // wall at 300 mm
        for v in 0..48 {
            for u in 40..64 {
                data[v * 64 + u] = 0; // no measurement on the right
            }
        }
        let view = FreeSpaceView::from_depth(&DepthMap::new(64, 48, 0.01, data).with_intrinsics(k), 4).unwrap();
        assert!(view.sees_through(Vec3::new(0.0, 250.0, 0.0), 3.0), "50 mm in front of the wall");
        assert!(!view.sees_through(Vec3::new(0.0, 298.5, 0.0), 3.0), "within the margin");
        assert!(!view.sees_through(Vec3::new(0.0, 320.0, 0.0), 3.0), "behind the wall: occluded, not empty");
        // Ray through the unmeasured part (x = 15 px * 250 / 80 right of the hole border).
        assert!(!view.sees_through(Vec3::new(20.0 * 250.0 / 80.0, 250.0, 0.0), 3.0));
        assert!(!view.sees_through(Vec3::new(0.0, -10.0, 0.0), 3.0), "behind the sensor");
    }
}
