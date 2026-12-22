//! A plain Steger line detector for measuring: every pixel bright enough is tested, without the
//! raw-peak test of `scancraft_laser::steger`. What it finds and the code under test does not is
//! a line the code lost. Same scale and thresholds as the code's defaults, but a centre may lie
//! [`GATE`] px from the pixel instead of 0.5: the second-order estimate overshoots near half a
//! pixel, and with 0.5 a line passing from one pixel column to the next is lost for some rows.

use scancraft_laser::steger::LinePoint;

const R: i32 = 5;
const SIGMA: f64 = 1.5;
pub const BLACK: f64 = 16.0;
const GATE: f64 = 0.6;

fn kernels() -> [[f64; (2 * R + 1) as usize]; 3] {
    let mut k = [[0.0; (2 * R + 1) as usize]; 3];
    let s2 = SIGMA * SIGMA;
    let norm: f64 = (-R..=R).map(|x| (-(x * x) as f64 / (2.0 * s2)).exp()).sum();
    for x in -R..=R {
        let g = (-(x * x) as f64 / (2.0 * s2)).exp() / norm;
        let i = (x + R) as usize;
        k[0][i] = g;
        k[1][i] = x as f64 / s2 * g;
        k[2][i] = ((x * x) as f64 / s2 - 1.0) / s2 * g;
    }
    let mean = k[2].iter().sum::<f64>() / k[2].len() as f64;
    k[2].iter_mut().for_each(|v| *v -= mean);
    k
}

/// Line centres of an 8-bit image; integer coordinates are pixel centres.
pub fn centres(image: &[u8], width: usize, height: usize) -> Vec<LinePoint> {
    let k = kernels();
    let r = R as usize;
    let mut out = Vec::new();
    for y in r..height - r {
        for x in r..width - r {
            if (image[y * width + x] as f64) < BLACK + 24.0 {
                continue;
            }
            // g, gx, gy, gxx, gxy, gyy
            let mut d = [0.0f64; 6];
            for j in 0..=2 * r {
                let mut row = [0.0f64; 3];
                let line = &image[(y + j - r) * width + x - r..(y + j - r) * width + x + r + 1];
                for (i, &p) in line.iter().enumerate() {
                    let p = p as f64 - BLACK;
                    row[0] += k[0][i] * p;
                    row[1] += k[1][i] * p;
                    row[2] += k[2][i] * p;
                }
                d[0] += k[0][j] * row[0];
                d[1] += k[0][j] * row[1];
                d[2] += k[1][j] * row[0];
                d[3] += k[0][j] * row[2];
                d[4] += k[1][j] * row[1];
                d[5] += k[2][j] * row[0];
            }
            let [g, gx, gy, gxx, gxy, gyy] = d;
            let half = ((0.5 * (gxx - gyy)).powi(2) + gxy * gxy).sqrt();
            let (low, high) = (0.5 * (gxx + gyy) - half, 0.5 * (gxx + gyy) + half);
            if -low < 2.0 || high.abs() > -low {
                continue;
            }
            // Direction across the line: the eigenvector of `low`.
            let angle = 0.5 * (2.0 * gxy).atan2(gxx - gyy) + std::f64::consts::FRAC_PI_2;
            let (nx, ny) = (angle.cos(), angle.sin());
            let t = -(nx * gx + ny * gy) / low;
            if (t * nx).abs() > GATE || (t * ny).abs() > GATE {
                continue;
            }
            out.push(LinePoint { u: (x as f64 + t * nx) as f32, v: (y as f64 + t * ny) as f32, tu: -ny as f32, tv: nx as f32, strength: -low as f32, peak: g as f32 });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A clean, almost vertical line has a centre in every row, also between two pixel columns.
    #[test]
    fn finds_an_almost_vertical_line_in_every_row() {
        let (w, h) = (60, 400);
        let mut img = vec![16u8; w * h];
        for v in 0..h {
            for u in 0..w {
                let d = u as f64 - (25.2 + 0.024 * v as f64);
                img[v * w + u] = (16.0 + 180.0 * (-d * d / 2.0).exp()).round() as u8;
            }
        }
        let c = centres(&img, w, h);
        let rows: std::collections::BTreeSet<i32> = c.iter().map(|p| p.v.round() as i32).collect();
        assert_eq!(rows.len(), h - 2 * R as usize, "every row the kernel fits in");
        assert!(c.iter().all(|p| (p.u as f64 - 25.2 - 0.024 * p.v as f64).abs() < 0.06));
    }

    #[test]
    fn finds_the_centre_of_a_slanted_line_at_pixel_centres() {
        let (w, h) = (80, 60);
        let mut img = vec![16u8; w * h];
        let n = (1.0f64 + 0.5 * 0.5).sqrt();
        for v in 0..h {
            for u in 0..w {
                let d = (u as f64 - (20.3 + 0.5 * v as f64)) / n;
                img[v * w + u] = (16.0 + 180.0 * (-d * d / 2.0).exp()).round() as u8;
            }
        }
        let c = centres(&img, w, h);
        assert!(c.len() > 40);
        for p in c {
            let err = (p.u as f64 - (20.3 + 0.5 * p.v as f64)) / n;
            assert!(err.abs() < 0.03, "{err}");
        }
    }
}
