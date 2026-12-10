//! Measurement of laser-pass pose noise on a real recording (`laser_frame_stats` with
//! `NOISE_SPLIT=1`).
//!
//! A laser line's points are far more precise than the marker pose that places them in the
//! world. On a flat part of the surface the two errors separate cleanly:
//!
//! - **inside one frame**: the scatter of a frame's own points about a smooth fit of the face
//!   (a line on a flat face is almost exactly on it),
//! - **frame offset**: the distance of the whole frame's points from that fit, frame to frame
//!   (white noise of the marker pose).
//!
//! [`find_flat_regions`] finds the largest flat patches of the fused surface with RANSAC planes
//! and refines each with a quadratic height field; [`split_stats`] then reports both numbers for
//! raw frames placed with their own poses and for the fused surface, so a smoothing change can
//! be judged against the same recording.

use glam::Vec3;

/// A flat patch of the fused surface: a plane for the region, with a smooth quadratic height
/// field over it (`h = q[0] + q[1]u + q[2]v + q[3]u² + q[4]uv + q[5]v²`, mm, u/v in the plane).
#[derive(Debug, Clone)]
pub struct FlatRegion {
    /// Unit normal and plane offset (n·p = offset).
    pub normal: Vec3,
    pub offset: f32,
    /// In-plane axes (orthonormal, with `normal`).
    pub u: Vec3,
    pub v: Vec3,
    pub center: Vec3,
    /// Footprint of the region's fused points along `u` and `v`.
    pub u_range: (f32, f32),
    pub v_range: (f32, f32),
    /// Fused points that made the region.
    pub points: usize,
    /// Quadratic height field coefficients.
    pub quad: [f64; 6],
    /// RMS of the fused points about the height field, mm.
    pub rms_mm: f32,
}

impl FlatRegion {
    /// Signed height of the fitted surface at a world point, mm (relative to the plane).
    pub fn height(&self, p: Vec3) -> f32 {
        let d = p - self.center;
        let (u, v) = (d.dot(self.u) as f64, d.dot(self.v) as f64);
        quad_height(&self.quad, u, v) as f32
    }

    /// Signed distance of a world point above (+) or below (-) the fitted surface, mm.
    pub fn residual(&self, p: Vec3) -> f32 {
        (p - self.center).dot(self.normal) - self.height(p)
    }

    /// Whether a world point lies over the region's footprint (a small margin included).
    pub fn covers(&self, p: Vec3, margin_mm: f32) -> bool {
        let d = p - self.center;
        let (u, v) = (d.dot(self.u), d.dot(self.v));
        u >= self.u_range.0 - margin_mm && u <= self.u_range.1 + margin_mm && v >= self.v_range.0 - margin_mm && v <= self.v_range.1 + margin_mm
    }
}

/// Deterministic pseudo-random numbers (a fixed seed keeps a measurement repeatable).
struct Lcg(u64);

impl Lcg {
    fn new(seed: u64) -> Self {
        Self(seed | 1)
    }

    fn next(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 40) as f32 / (1u32 << 24) as f32
    }

    fn pick(&mut self, n: usize) -> usize {
        ((self.next() * n as f32) as usize).min(n.saturating_sub(1))
    }
}

/// The largest flat-ish patches of a cloud, largest first: RANSAC planes over the points (inliers
/// within `plane_tolerance_mm`), then a quadratic height field per plane region. Regions with
/// fewer than `min_points` points are not returned.
pub fn find_flat_regions(points: &[Vec3], max_regions: usize, min_points: usize, plane_tolerance_mm: f32) -> Vec<FlatRegion> {
    let mut remaining: Vec<usize> = (0..points.len()).collect();
    let mut rng = Lcg::new(0x5ca2_c1a1);
    let mut out = Vec::new();
    let iterations = 400;
    while out.len() < max_regions && remaining.len() >= min_points {
        let mut best: Option<(usize, Vec3, f32)> = None; // (inliers, normal, offset)
        for _ in 0..iterations {
            let (a, b, c) =
                (points[remaining[rng.pick(remaining.len())]], points[remaining[rng.pick(remaining.len())]], points[remaining[rng.pick(remaining.len())]]);
            let n = (b - a).cross(c - a);
            if n.length_squared() < 1e-6 {
                continue;
            }
            let n = n.normalize();
            let off = n.dot(a);
            let inliers = remaining.iter().filter(|&&i| (n.dot(points[i]) - off).abs() <= plane_tolerance_mm).count();
            if best.as_ref().is_none_or(|(b, _, _)| inliers > *b) {
                best = Some((inliers, n, off));
            }
        }
        let Some((_, n, off)) = best else { break };
        let inliers: Vec<usize> = remaining.iter().copied().filter(|&i| (n.dot(points[i]) - off).abs() <= plane_tolerance_mm).collect();
        if inliers.len() < min_points {
            break;
        }
        let region = region_from_plane(points, &inliers, n, off);
        // The quadratic height field may pull points in that the plane was too flat to include:
        // grow to everything within half a millimetre of the fitted surface, at most doubling.
        let mut mask = vec![false; points.len()];
        for &i in &inliers {
            mask[i] = true;
        }
        let mut members = inliers.clone();
        let limit = inliers.len() * 2;
        for &i in &remaining {
            if members.len() >= limit {
                break;
            }
            if !mask[i] && region.residual(points[i]).abs() <= 0.5 {
                mask[i] = true;
                members.push(i);
            }
        }
        let region = if members.len() > inliers.len() { region_from_plane(points, &members, n, off) } else { region };
        out.push(region);
        remaining.retain(|i| !mask[*i]);
    }
    out.sort_by(|a, b| b.points.cmp(&a.points));
    out
}

fn region_from_plane(points: &[Vec3], idx: &[usize], normal: Vec3, offset: f32) -> FlatRegion {
    let centroid = idx.iter().map(|&i| points[i]).sum::<Vec3>() / idx.len() as f32;
    let n = normal.normalize();
    let helper = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let u = n.cross(helper).normalize();
    let v = n.cross(u).normalize();
    let local: Vec<(f64, f64, f64)> = idx
        .iter()
        .map(|&i| {
            let d = points[i] - centroid;
            (d.dot(u) as f64, d.dot(v) as f64, d.dot(n) as f64)
        })
        .collect();
    // Robust quadratic height field: one fit, leave out gross outliers, fit again.
    let mut keep: Vec<bool> = vec![true; local.len()];
    let mut quad = fit_quadratic(&local, &keep);
    if local.len() >= 12 {
        let res: Vec<f32> = local.iter().map(|&(uu, vv, h)| (quad_height(&quad, uu, vv) - h).abs() as f32).collect();
        let mut sorted = res.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let median = sorted[sorted.len() / 2];
        let limit = (0.08f32).max(3.0 * median);
        let kept = res.iter().filter(|r| **r <= limit).count();
        if kept >= 8 && kept < local.len() {
            keep = res.iter().map(|r| *r <= limit).collect();
            quad = fit_quadratic(&local, &keep);
        }
    }
    let used: Vec<&(f64, f64, f64)> = local.iter().zip(&keep).filter(|(_, k)| **k).map(|(p, _)| p).collect();
    let mut rms = 0.0f64;
    for &&(uu, vv, h) in &used {
        let d = quad_height(&quad, uu, vv) - h;
        rms += d * d;
    }
    let rms = (rms / used.len().max(1) as f64).sqrt() as f32;
    let (mut u0, mut u1, mut v0, mut v1) = (f32::INFINITY, f32::NEG_INFINITY, f32::INFINITY, f32::NEG_INFINITY);
    for (uu, vv, _) in &local {
        u0 = u0.min(*uu as f32);
        u1 = u1.max(*uu as f32);
        v0 = v0.min(*vv as f32);
        v1 = v1.max(*vv as f32);
    }
    FlatRegion { normal: n, offset, u, v, center: centroid, u_range: (u0, u1), v_range: (v0, v1), points: used.len(), quad, rms_mm: rms }
}

/// Least-squares quadratic `q0 + q1 u + q2 v + q3 u² + q4 uv + q5 v²` for the kept samples.
fn fit_quadratic(local: &[(f64, f64, f64)], keep: &[bool]) -> [f64; 6] {
    let mut ata = [[0.0f64; 6]; 6];
    let mut atb = [0.0f64; 6];
    for ((u, v, h), _) in local.iter().zip(keep).filter(|(_, k)| **k) {
        let basis = [1.0, *u, *v, u * u, u * v, v * v];
        for r in 0..6 {
            for c in 0..6 {
                ata[r][c] += basis[r] * basis[c];
            }
            atb[r] += basis[r] * h;
        }
    }
    solve(ata, atb).unwrap_or([0.0; 6])
}

fn solve(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let mut pivot = col;
        for row in col + 1..6 {
            if a[row][col].abs() > a[pivot][col].abs() {
                pivot = row;
            }
        }
        if a[pivot][col].abs() < 1e-9 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..6 {
            let f = a[row][col] / a[col][col];
            for k in col..6 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; 6];
    for row in (0..6).rev() {
        let mut sum = b[row];
        for k in row + 1..6 {
            sum -= a[row][k] * x[k];
        }
        x[row] = sum / a[row][row];
    }
    Some(x)
}

fn quad_height(q: &[f64; 6], u: f64, v: f64) -> f64 {
    q[0] + q[1] * u + q[2] * v + q[3] * u * u + q[4] * u * v + q[5] * v * v
}

/// The two error scales of a region: how thick one frame's own points are about the face, and
/// how much the whole frame moves from frame to frame.
#[derive(Debug, Clone, Copy, Default)]
pub struct SplitStats {
    /// Frames with at least `min_points` points in the region.
    pub frames: usize,
    /// Points in the region over all those frames.
    pub points: usize,
    /// RMS of a frame's own points about the face after removing the frame's offset, mm.
    pub inside_frame_mm: f32,
    /// Standard deviation of the per-frame offsets (median residual of the frame), mm.
    pub frame_offset_std_mm: f32,
    /// Median absolute per-frame offset, mm.
    pub frame_offset_median_mm: f32,
    /// Median of the per-frame offsets (a bias of the fit, should be near zero), mm.
    pub frame_offset_bias_mm: f32,
}

/// Measures [`SplitStats`] of points tagged with the frame they came from (world frame), inside
/// one flat region. Points over the footprint further than `max_residual_mm` from the face are
/// ignored (another surface above or below). `min_points` is the floor for a frame's offset.
pub fn split_stats(region: &FlatRegion, tagged: &[(Vec3, u64)], min_points: usize, max_residual_mm: f32) -> SplitStats {
    let margin = 0.5;
    let mut by_frame: std::collections::BTreeMap<u64, Vec<f32>> = std::collections::BTreeMap::new();
    for &(p, f) in tagged {
        if !region.covers(p, margin) {
            continue;
        }
        let r = region.residual(p);
        if r.abs() <= max_residual_mm {
            by_frame.entry(f).or_default().push(r);
        }
    }
    let mut offsets = Vec::new();
    let mut inside_sq = 0.0f64;
    let mut inside_n = 0usize;
    let mut points = 0usize;
    for res in by_frame.values().filter(|r| r.len() >= min_points.max(1)) {
        let mut sorted = res.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let median = sorted[sorted.len() / 2];
        for r in res {
            let d = (r - median) as f64;
            inside_sq += d * d;
            inside_n += 1;
        }
        offsets.push(median);
        points += res.len();
    }
    if offsets.is_empty() {
        return SplitStats::default();
    }
    let mean = offsets.iter().sum::<f32>() / offsets.len() as f32;
    let std = (offsets.iter().map(|o| (o - mean).powi(2)).sum::<f32>() / offsets.len() as f32).sqrt();
    let mut abs: Vec<f32> = offsets.iter().map(|o| o.abs()).collect();
    abs.sort_by(|a, b| a.total_cmp(b));
    SplitStats {
        frames: offsets.len(),
        points,
        inside_frame_mm: (inside_sq / inside_n.max(1) as f64).sqrt() as f32,
        frame_offset_std_mm: std,
        frame_offset_median_mm: abs[abs.len() / 2],
        frame_offset_bias_mm: mean,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Rng(u64);

    impl Rng {
        fn next(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((self.0 >> 33) as f32 / (1u64 << 31) as f32) * 2.0 - 1.0
        }

        fn gauss(&mut self, sigma: f32) -> f32 {
            (0..4).map(|_| self.next()).sum::<f32>() / 2.0 * sigma
        }
    }

    /// A gently curved face (sphere cap, 3 m radius) sampled by laser lines: each frame is a
    /// strip across the face at a moving height, with a known pose offset per frame and known
    /// scatter inside the frame. The quadratic height field is what makes the region flat.
    fn synthetic(frames: u64, inside_mm: f32, offset_mm: f32, seed: u64) -> Vec<(Vec3, u64)> {
        let mut rng = Rng(seed | 1);
        let mut out = Vec::new();
        for f in 0..frames {
            let x0 = -20.0 + 40.0 * f as f32 / frames as f32;
            let off = Vec3::new(rng.gauss(offset_mm), rng.gauss(offset_mm), rng.gauss(offset_mm));
            for k in 0..40 {
                let y = -25.0 + 50.0 * k as f32 / 39.0;
                let x = x0 + 0.5 * (y * 0.2).sin();
                let z = -(x * x + y * y) / 6000.0;
                let p = Vec3::new(x + rng.gauss(inside_mm), y + rng.gauss(inside_mm), z + rng.gauss(inside_mm)) + off;
                out.push((p, f));
            }
        }
        out
    }

    #[test]
    fn the_flat_region_and_the_two_error_scales_are_recovered() {
        let inside = 0.02f32;
        let offset = 0.08f32;
        let points = synthetic(60, inside, offset, 5);
        let world: Vec<Vec3> = points.iter().map(|(p, _)| *p).collect();
        let regions = find_flat_regions(&world, 2, 300, 0.3);
        assert!(!regions.is_empty(), "no region found");
        let r = &regions[0];
        assert!(r.points > points.len() * 9 / 10, "region only has {} of {} points", r.points, points.len());
        assert!(r.rms_mm < 0.2, "fit rms {} mm", r.rms_mm);
        let stats = split_stats(r, &points, 20, 0.5);
        assert_eq!(stats.frames as u64, 60);
        // `gauss` is 0.577*sigma per axis, and the measured quantity is along one axis.
        assert!((stats.inside_frame_mm - inside * 0.577).abs() < 0.004, "inside {} mm", stats.inside_frame_mm);
        assert!((stats.frame_offset_std_mm - offset * 0.577).abs() < 0.02, "offset std {} mm", stats.frame_offset_std_mm);
        assert!(stats.frame_offset_bias_mm.abs() < 0.02);
    }

    #[test]
    fn a_second_surface_is_not_counted_in_the_region() {
        let mut points = synthetic(20, 0.0, 0.0, 9);
        let region = find_flat_regions(&points.iter().map(|(p, _)| *p).collect::<Vec<_>>(), 1, 100, 0.2).remove(0);
        // Points 1 mm above the face (another layer) must not join the offsets.
        let high: Vec<(Vec3, u64)> = (0..20).map(|f| (Vec3::new(0.0, 0.0, region.center.z + 1.0), f)).collect();
        let stats = split_stats(&region, &high, 1, 0.5);
        assert_eq!(stats.frames, 0);
        points.clear();
    }
}
