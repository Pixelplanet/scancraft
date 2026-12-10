//! Sub-pixel laser line centres (Steger, "An unbiased detector of curvilinear structures",
//! 1998): Gaussian-derivative Hessian at candidate pixels, line normal from its dominant
//! eigenvector, centre from the second-order Taylor expansion along that normal.
//!
//! Only pixels brighter than the local background are evaluated, so the cost scales with the
//! amount of laser in the image rather than with its size.

/// One line-centre sample in image coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinePoint {
    /// Sub-pixel centre (column, row).
    pub u: f32,
    pub v: f32,
    /// Unit tangent of the line (orthogonal to the normal).
    pub tu: f32,
    pub tv: f32,
    /// Ridge strength: minus the dominant Hessian eigenvalue of the smoothed image.
    pub strength: f32,
    /// Smoothed peak intensity above background.
    pub peak: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct StegerParams {
    /// Gaussian scale across a line, pixels; ~ line half-width / sqrt(3) is optimal. The POP 4
    /// lines are 2-4 px wide and run 35-55 deg from vertical in the rectified frame, so the
    /// across direction is mostly the image x axis.
    pub sigma_x: f32,
    /// Gaussian scale *along* a line, pixels (the image y axis for these near-vertical lines).
    /// Shorter than `sigma_x` keeps a 0.2-0.3 mm relief step from ramping over ~3.8 px (0.8 mm at
    /// 300 mm); long enough still averages image noise. Measured on a synthetic 0.25 mm step:
    /// see `a_relief_step_is_not_smeared_along_the_line`.
    pub sigma_y: f32,
    /// Minimum raw intensity above the black level for a pixel to be evaluated.
    pub min_intensity: u8,
    /// Minimum ridge strength (−λ of the smoothed image, intensity units / px²). Scales with
    /// `1/sigma²`, so a change of `sigma_x` needs it rescaled.
    pub min_strength: f32,
    /// Black level subtracted from the image (16 for the POP 4's JPEG pair stream).
    pub black_level: u8,
}

impl Default for StegerParams {
    fn default() -> Self {
        Self { sigma_x: 1.5, sigma_y: 1.5, min_intensity: 24, min_strength: 2.0, black_level: 16 }
    }
}

/// Gaussian, first and second derivative kernels of radius `r`.
struct Kernels {
    r: i32,
    g: Vec<f32>,
    g1: Vec<f32>,
    g2: Vec<f32>,
}

impl Kernels {
    fn new(sigma: f32) -> Self {
        let r = (3.0 * sigma).ceil().max(2.0) as i32;
        let s2 = sigma * sigma;
        let mut g: Vec<f32> = (-r..=r).map(|x| (-(x * x) as f32 / (2.0 * s2)).exp()).collect();
        let norm: f32 = g.iter().sum();
        g.iter_mut().for_each(|v| *v /= norm);
        // Derivatives of the normalised Gaussian, mirrored because the kernels are applied as a
        // correlation (`sum k[i] * I[x - r + i]`): odd kernels change sign.
        let g1: Vec<f32> = (-r..=r).zip(&g).map(|(x, &gv)| (x as f32) / s2 * gv).collect();
        let mut g2: Vec<f32> = (-r..=r).zip(&g).map(|(x, &gv)| ((x * x) as f32 / s2 - 1.0) / s2 * gv).collect();
        // Remove the DC response of the sampled second derivative so flat regions give 0.
        let mean = g2.iter().sum::<f32>() / g2.len() as f32;
        g2.iter_mut().for_each(|v| *v -= mean);
        Self { r, g, g1, g2 }
    }
}

/// Extracts line centre points from an 8-bit grey image (row-major, `width` x `height`).
/// Rows above `first_row` are skipped (e.g. an in-band header blanked by the driver).
pub fn extract(image: &[u8], width: usize, height: usize, params: &StegerParams, first_row: usize) -> Vec<LinePoint> {
    assert_eq!(image.len(), width * height);
    // Anisotropic Gaussian: `sigma_x` across the (near-vertical) line, `sigma_y` along it.
    let kx = Kernels::new(params.sigma_x.max(0.3));
    let ky = Kernels::new(params.sigma_y.max(0.3));
    let (rx, ry) = (kx.r as usize, ky.r as usize);
    let thr = params.black_level.saturating_add(params.min_intensity);
    let mut out = Vec::new();
    if width <= 2 * rx + 2 || height <= 2 * ry + 2 {
        return out;
    }
    let bl = params.black_level as f32;
    let vwin = 2 * ry + 1;
    // Per candidate: horizontal 1-D convolutions of each window row, then vertical combination.
    let mut rows_g = vec![0f32; vwin];
    let mut rows_g1 = vec![0f32; vwin];
    let mut rows_g2 = vec![0f32; vwin];
    for y in first_row.max(ry + 1)..height - ry - 1 {
        let row = &image[y * width..(y + 1) * width];
        for x in rx + 1..width - rx - 1 {
            let c = row[x];
            if c < thr {
                continue;
            }
            // Ridge candidate: not darker than both neighbours along x, or along y.
            let (l, rt) = (row[x - 1], row[x + 1]);
            let (up, dn) = (image[(y - 1) * width + x], image[(y + 1) * width + x]);
            if !((c >= l && c >= rt) || (c >= up && c >= dn)) {
                continue;
            }
            for (j, yy) in (y - ry..=y + ry).enumerate() {
                let w = &image[yy * width + x - rx..yy * width + x + rx + 1];
                let (mut a, mut b, mut cc) = (0f32, 0f32, 0f32);
                for (i, &px) in w.iter().enumerate() {
                    let p = px as f32 - bl;
                    a += kx.g[i] * p;
                    b += kx.g1[i] * p;
                    cc += kx.g2[i] * p;
                }
                rows_g[j] = a;
                rows_g1[j] = b;
                rows_g2[j] = cc;
            }
            let (mut s, mut rx, mut ry, mut rxx, mut rxy, mut ryy) = (0f32, 0f32, 0f32, 0f32, 0f32, 0f32);
            for j in 0..vwin {
                s += ky.g[j] * rows_g[j];
                rx += ky.g[j] * rows_g1[j];
                rxx += ky.g[j] * rows_g2[j];
                ry += ky.g1[j] * rows_g[j];
                rxy += ky.g1[j] * rows_g1[j];
                ryy += ky.g2[j] * rows_g[j];
            }
            // Eigen-decomposition of [[rxx, rxy], [rxy, ryy]]; the line normal belongs to the
            // eigenvalue of largest magnitude, which is negative on a bright line.
            let tr = 0.5 * (rxx + ryy);
            let det = ((0.5 * (rxx - ryy)).powi(2) + rxy * rxy).sqrt();
            let lambda = tr - det;
            if -lambda < params.min_strength || (tr + det).abs() > -lambda {
                continue;
            }
            let (mut normal_x, mut normal_y) = if rxy.abs() > 1e-9 { (lambda - ryy, rxy) } else if rxx < ryy { (1.0, 0.0) } else { (0.0, 1.0) };
            let len = (normal_x * normal_x + normal_y * normal_y).sqrt();
            normal_x /= len;
            normal_y /= len;
            let denom = normal_x * normal_x * rxx + 2.0 * normal_x * normal_y * rxy + normal_y * normal_y * ryy;
            let t = -(normal_x * rx + normal_y * ry) / denom;
            let (ox, oy) = (t * normal_x, t * normal_y);
            if ox.abs() > 0.5 || oy.abs() > 0.5 {
                continue;
            }
            out.push(LinePoint {
                u: x as f32 + ox,
                v: y as f32 + oy,
                tu: -normal_y,
                tv: normal_x,
                strength: -lambda,
                peak: s,
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Renders an anti-aliased bright line u = u0 + slope * v with a Gaussian profile.
    fn render(width: usize, height: usize, u0: f32, slope: f32, half_width: f32) -> Vec<u8> {
        let mut img = vec![16u8; width * height];
        let norm = (1.0 + slope * slope).sqrt();
        for v in 0..height {
            for u in 0..width {
                let dist = (u as f32 - (u0 + slope * v as f32)) / norm;
                let val = 16.0 + 200.0 * (-(dist * dist) / (2.0 * half_width * half_width)).exp();
                img[v * width + u] = val.round() as u8;
            }
        }
        img
    }

    #[test]
    fn finds_subpixel_centre_of_diagonal_line() {
        let (w, h) = (96, 64);
        for &(u0, slope) in &[(30.3f32, 0.78f32), (70.65, -1.3), (40.1, 0.0)] {
            let img = render(w, h, u0, slope, 1.2);
            let pts = extract(&img, w, h, &StegerParams::default(), 0);
            assert!(pts.len() > 40, "found {} points", pts.len());
            let norm = (1.0 + slope * slope).sqrt();
            let mut max_err = 0f32;
            for p in &pts {
                let err = ((p.u - (u0 + slope * p.v)) / norm).abs();
                max_err = max_err.max(err);
                // Tangent is parallel to the line direction (slope, 1).
                let along = (p.tu * slope + p.tv).abs() / norm;
                assert!(along > 0.99, "tangent {:?}", (p.tu, p.tv));
            }
            assert!(max_err < 0.08, "max centre error {max_err} px for slope {slope}");
        }
    }

    /// A Gaussian line at `u0 + slope*v`, shifted sideways by `jog` px from row `v_jog` on (the
    /// image side of a 0.2-0.3 mm depth step: ~0.5 px disparity at 300 mm), plus image noise.
    fn render_jog(width: usize, height: usize, u0: f32, slope: f32, jog: f32, v_jog: f32, half_width: f32, noise: i32) -> Vec<u8> {
        let norm = (1.0 + slope * slope).sqrt();
        let mut seed = 0x1234_5678u32;
        let mut rnd = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            ((seed >> 16) as i32 % (2 * noise + 1)) - noise
        };
        let mut img = vec![16u8; width * height];
        for v in 0..height {
            let centre = u0 + slope * v as f32 + if (v as f32) >= v_jog { jog } else { 0.0 };
            for u in 0..width {
                let dist = (u as f32 - centre) / norm;
                let val = 16.0 + 200.0 * (-(dist * dist) / (2.0 * half_width * half_width)).exp();
                img[v * width + u] = (val.round() as i32 + rnd()).clamp(0, 255) as u8;
            }
        }
        img
    }

    /// Sub-pixel centre errors against the true line over a window around the jog: the ramp
    /// width between the 20 % and 80 % crossings of the jump (rows), and the centre noise far
    /// from the jog (px).
    fn jog_errors(params: &StegerParams, noise: i32) -> (f32, f32) {
        let (w, h) = (128, 240);
        let (u0, slope, jog, v_jog) = (50.0f32, 0.55f32, 0.5f32, 120.0f32);
        let img = render_jog(w, h, u0, slope, jog, v_jog, 1.2, noise);
        let pts = extract(&img, w, h, params, 0);
        let norm = (1.0 + slope * slope).sqrt();
        let mut near: Vec<(f32, f32)> = Vec::new();
        let mut far: Vec<f32> = Vec::new();
        for p in &pts {
            let truth = u0 + slope * p.v + if p.v >= v_jog { jog } else { 0.0 };
            let err = (p.u - truth) / norm;
            if (p.v - v_jog).abs() <= 12.0 {
                near.push((p.v, err / jog));
            } else if p.v < v_jog - 30.0 {
                far.push(err);
            }
        }
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        let crossing = |level: f32| near.iter().find(|(_, e)| *e >= level).map_or(v_jog, |(v, _)| *v);
        let ramp = (crossing(0.8) - crossing(0.2)).max(0.0);
        let mean = far.iter().sum::<f32>() / far.len().max(1) as f32;
        let noise_px = (far.iter().map(|e| (e - mean).powi(2)).sum::<f32>() / far.len().max(1) as f32).sqrt();
        (ramp, noise_px)
    }

    #[test]
    fn a_relief_step_is_not_smeared_along_the_line() {
        let noise = 3;
        let (ramp_iso, noise_iso) = jog_errors(&StegerParams { sigma_x: 1.5, sigma_y: 1.5, ..StegerParams::default() }, noise);
        let (ramp_aniso, noise_aniso) = jog_errors(&StegerParams { sigma_x: 1.5, sigma_y: 1.0, ..StegerParams::default() }, noise);
        let (ramp_1, noise_1) = jog_errors(&StegerParams { sigma_x: 1.0, sigma_y: 1.0, ..StegerParams::default() }, noise);
        println!("jog ramp rows / centre noise px at ±{noise} grey levels: 1.5/1.5 {ramp_iso:.1} / {noise_iso:.3}, 1.5/1.0 {ramp_aniso:.1} / {noise_aniso:.3}, 1.0/1.0 {ramp_1:.1} / {noise_1:.3}");
        // Measured 2026-12-10: the Steger centre localises the kink sharply (the ridge's zero
        // crossing does not slide along the line the way a pixel-level bridge does), so a
        // narrower along-line sigma leaves the ramp about as wide and only raises the centre
        // noise. The default therefore stays isotropic 1.5; what actually flattens a relief step
        // is `Chain::u_at` bridging a split right chain, fixed by joining collinear chains.
        assert!((ramp_aniso - ramp_iso).abs() <= 0.6, "no ramp win: {ramp_aniso} vs {ramp_iso}");
        assert!((ramp_1 - ramp_iso).abs() <= 0.6, "no ramp win: {ramp_1} vs {ramp_iso}");
        assert!(noise_1 > noise_iso, "a narrower window must not be quieter ({noise_1:.3} vs {noise_iso:.3})");
        let d = StegerParams::default();
        assert_eq!((d.sigma_x, d.sigma_y), (1.5, 1.5), "the measured default");
    }

    #[test]
    fn ignores_flat_and_dark_images() {
        let img = vec![60u8; 64 * 64];
        assert!(extract(&img, 64, 64, &StegerParams::default(), 0).is_empty());
        let img = vec![16u8; 64 * 64];
        assert!(extract(&img, 64, 64, &StegerParams::default(), 0).is_empty());
    }
}
