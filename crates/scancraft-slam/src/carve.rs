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

/// Half of the 4 x 4 pixels of a cell ([`NoiseConfig::carve_block_px`](crate::NoiseConfig::carve_block_px)).
const LEAST_POINTS: u32 = 8;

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
        let s = 1.0 / b as f32;
        // Pixel centres: full-res pixel u covers [u - 0.5, u + 0.5]; cell c covers b pixels.
        let k = PinholeIntrinsics { fx: k.fx * s, fy: k.fy * s, cx: (k.cx + 0.5) * s - 0.5, cy: (k.cy + 0.5) * s - 0.5 };
        Some(Self::from_blocks(w, h, k, blocks))
    }

    /// `blocks`: the nearest depth in each cell (mm), 0 where it cannot be used.
    fn from_blocks(w: usize, h: usize, k: PinholeIntrinsics, blocks: Vec<f32>) -> Self {
        let mut near_mm = vec![0f32; w * h];
        let mut max_mm = 0.0_f32;
        for y in 1..h - 1 {
            for x in 1..w - 1 {
                let mut m = f32::MAX;
                for dy in 0..3 {
                    for dx in 0..3 {
                        let d = blocks[(y + dy - 1) * w + x + dx - 1];
                        if d == 0.0 {
                            m = 0.0;
                        }
                        m = m.min(d);
                    }
                }
                if m > 0.0 {
                    max_mm = max_mm.max(m);
                }
                near_mm[y * w + x] = m;
            }
        }
        let scale_mm = if max_mm <= 6553.5 { 0.1 } else { (max_mm / u16::MAX as f32) * 1.0001 };
        let inv = 1.0 / scale_mm;
        let near: Vec<u16> = near_mm
            .into_iter()
            .map(|d| if d > 0.0 { (d * inv).round().clamp(1.0, u16::MAX as f32) as u16 } else { 0 })
            .collect();
        Self { width: w, height: h, k, scale_mm, near }
    }

    /// The same for points of that frame (sensor frame, about one per pixel), on the grid of
    /// `like`: a cell counts with [`LEAST_POINTS`] in it.
    pub(crate) fn from_points(like: &Self, points: impl Iterator<Item = Vec3>) -> Self {
        let (w, h, k) = (like.width, like.height, like.k);
        let mut cells = vec![(f32::MAX, 0u32); w * h];
        for p in points.filter(|p| p.y > 1.0) {
            let (u, v) = ((k.fx * p.x / p.y + k.cx).round(), (k.fy * -p.z / p.y + k.cy).round());
            if u >= 0.0 && v >= 0.0 && u < w as f32 && v < h as f32 {
                let cell = &mut cells[v as usize * w + u as usize];
                *cell = (cell.0.min(p.y), cell.1 + 1);
            }
        }
        let blocks = cells.into_iter().map(|(near, n)| if n >= LEAST_POINTS { near } else { 0.0 }).collect();
        Self::from_blocks(w, h, k, blocks)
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
        if p.y <= 1.0 {
            return false;
        }
        let u = (self.k.fx * p.x / p.y + self.k.cx).round();
        let v = (self.k.fy * -p.z / p.y + self.k.cy).round();
        if u < 0.0 || v < 0.0 || u >= self.width as f32 || v >= self.height as f32 {
            return false;
        }
        let raw = self.near[v as usize * self.width + u as usize];
        raw > 0 && p.y < raw as f32 * self.scale_mm - margin_mm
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
