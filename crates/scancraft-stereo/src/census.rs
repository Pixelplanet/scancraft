//! Census transform: each pixel becomes a bit string of "neighbour < centre" comparisons over a
//! window. Hamming distance between bit strings is a matching cost that is robust to the gain and
//! exposure differences between the two IR cameras.

use rayon::prelude::*;

/// Census window half sizes: 9x7 (62 comparisons, fits a u64).
pub const HALF_W: usize = 4;
pub const HALF_H: usize = 3;

/// Census transform of a `width` x `height` 8-bit image. Border pixels (where the window leaves
/// the image) get 0, which makes them match poorly against textured pixels.
pub fn census_9x7(img: &[u8], width: usize, height: usize, out: &mut Vec<u64>) {
    out.clear();
    out.resize(width * height, 0);
    if width <= 2 * HALF_W || height <= 2 * HALF_H {
        return;
    }
    out.par_chunks_mut(width).enumerate().skip(HALF_H).take(height - 2 * HALF_H).for_each(|(y, row)| {
        // Pack eight comparisons at a time in byte lanes across adjacent
        // centres. The ninth bit completes a row of the original 63-bit word.
        const LANES: usize = 16;
        let mut x = HALF_W;
        while x + LANES + HALF_W <= width {
            let at = y * width + x;
            let centres = &img[at..at + LANES];
            let cells = &mut row[x..x + LANES];
            for dy in 0..=2 * HALF_H {
                let base = (y + dy - HALF_H) * width + x - HALF_W;
                let strip = &img[base..base + LANES + 8];
                let mut bits = [0u8; LANES];
                for dx in 0..8 {
                    for i in 0..LANES {
                        bits[i] = (bits[i] << 1) | (strip[dx + i] < centres[i]) as u8;
                    }
                }
                for i in 0..LANES {
                    cells[i] = (cells[i] << 9) | ((bits[i] as u64) << 1) | (strip[8 + i] < centres[i]) as u64;
                }
            }
            x += LANES;
        }
        for (x, cell) in row[..width - HALF_W].iter_mut().enumerate().skip(x) {
            let centre = img[y * width + x];
            let mut bits = 0u64;
            for dy in 0..=2 * HALF_H {
                let base = (y + dy - HALF_H) * width + x - HALF_W;
                for &v in &img[base..base + 2 * HALF_W + 1] {
                    bits = (bits << 1) | (v < centre) as u64;
                }
            }
            *cell = bits;
        }
    });
}

/// Marks pixels whose 9x7 window has an intensity standard deviation of at least `min_std`
/// grey levels. Untextured pixels have no reliable match (all candidates cost the same, and the
/// SGM smoothness term then decides alone).
pub fn texture_mask(img: &[u8], width: usize, height: usize, min_std: f32, out: &mut Vec<bool>) {
    out.clear();
    out.resize(width * height, false);
    if width <= 2 * HALF_W || height <= 2 * HALF_H {
        return;
    }
    let n = ((2 * HALF_W + 1) * (2 * HALF_H + 1)) as f32;
    let min_var_n2 = min_std * min_std * n * n;
    out.par_chunks_mut(width).enumerate().skip(HALF_H).take(height - 2 * HALF_H).for_each(|(y, row)| {
        // A column enters and leaves the window as a whole. Both sums
        // fit in u32 even for a white image, so regrouping them is exact.
        let column = |x: usize| {
            let (mut sum, mut squares) = (0u32, 0u32);
            for yy in y - HALF_H..=y + HALF_H {
                let v = img[yy * width + x] as u32;
                sum += v;
                squares += v * v;
            }
            (sum, squares)
        };
        let (mut s, mut s2) = (0u32, 0u32);
        for x in 0..2 * HALF_W {
            let (a, b) = column(x);
            s += a;
            s2 += b;
        }
        for (x, cell) in row.iter_mut().enumerate().skip(HALF_W).take(width - 2 * HALF_W) {
            let (a, b) = column(x + HALF_W);
            s += a;
            s2 += b;
            // n * sum(v^2) - sum(v)^2 = n^2 * variance
            let var_n2 = n * s2 as f32 - (s as f32) * (s as f32);
            *cell = var_n2 >= min_var_n2;
            let (a, b) = column(x - HALF_W);
            s -= a;
            s2 -= b;
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packed_windows_match_scalar_at_borders_and_tails() {
        let (mut words, mut mask) = (Vec::new(), Vec::new());
        for width in [65, 24, 23, 40, 9, 8] {
            let img = super::super::sgm::tests::texture(width, 15, 1234);
            census_9x7(&img, width, 15, &mut words);
            texture_mask(&img, width, 15, 30., &mut mask);
            for (i, &v) in img.iter().enumerate() {
                let (x, y) = (i % width, i / width);
                let (mut bits, mut sum, mut sq) = (0u64, 0u32, 0u32);
                if x >= 4 && x + 4 < width && (3..12).contains(&y) {
                    for yy in y - 3..=y + 3 {
                        for &t in &img[yy * width + x - 4..=yy * width + x + 4] {
                            bits = (bits << 1) | (t < v) as u64;
                            sum += t as u32;
                            sq += (t as u32).pow(2);
                        }
                    }
                }
                assert_eq!(words[i], bits);
                assert_eq!(mask[i], 63. * sq as f32 - (sum as f32).powi(2) >= 900. * 63. * 63.);
            }
        }
    }

    #[test]
    fn census_is_invariant_to_gain_and_offset() {
        let (w, h) = (20, 12);
        let img: Vec<u8> = (0..w * h).map(|i| ((i * 37) % 97) as u8).collect();
        let bright: Vec<u8> = img.iter().map(|&v| v * 2 + 10).collect();
        let (mut a, mut b) = (Vec::new(), Vec::new());
        census_9x7(&img, w, h, &mut a);
        census_9x7(&bright, w, h, &mut b);
        assert_eq!(a, b);
        assert_eq!(a[0], 0, "border is zero");
        assert_ne!(a[6 * w + 10], 0);
    }
}
