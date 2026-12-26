//! Small image helpers: grey conversion, pyramids, sharpness, bilinear sampling, JPEG decode.

use glam::Vec2;
use scancraft_core::RgbImage;
use serde::{Deserialize, Serialize};

/// 8-bit single-channel image.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Gray {
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

impl Gray {
    pub fn new(width: usize, height: usize) -> Self {
        Self { width, height, data: vec![0; width * height] }
    }

    #[inline]
    pub fn at(&self, x: usize, y: usize) -> u8 {
        self.data[y * self.width + x]
    }

    /// Bilinear sample; `None` outside the image.
    #[inline]
    pub fn sample(&self, p: Vec2) -> Option<f32> {
        let (x0, y0) = (p.x.floor(), p.y.floor());
        if x0 < 0.0 || y0 < 0.0 || x0 as usize + 1 >= self.width || y0 as usize + 1 >= self.height {
            return None;
        }
        let (fx, fy) = (p.x - x0, p.y - y0);
        let i = y0 as usize * self.width + x0 as usize;
        let d = &self.data;
        let top = d[i] as f32 * (1.0 - fx) + d[i + 1] as f32 * fx;
        let bottom = d[i + self.width] as f32 * (1.0 - fx) + d[i + self.width + 1] as f32 * fx;
        Some(top * (1.0 - fy) + bottom * fy)
    }
}

/// Luma (BT.601) of an RGB or grey image.
pub fn to_gray(img: &RgbImage) -> Gray {
    let (w, h) = (img.width as usize, img.height as usize);
    let data = match img.channels {
        1 => img.data.clone(),
        c => img
            .data
            .chunks_exact(c as usize)
            .map(|p| ((77 * p[0] as u32 + 150 * p[1] as u32 + 29 * p[2] as u32) >> 8) as u8)
            .collect(),
    };
    Gray { width: w, height: h, data }
}

/// Halves the resolution with a 2x2 box filter.
pub fn downsample2(img: &Gray) -> Gray {
    let (w, h) = (img.width / 2, img.height / 2);
    let mut out = Gray::new(w, h);
    for y in 0..h {
        let r0 = &img.data[2 * y * img.width..];
        let r1 = &img.data[(2 * y + 1) * img.width..];
        for x in 0..w {
            let s = r0[2 * x] as u32 + r0[2 * x + 1] as u32 + r1[2 * x] as u32 + r1[2 * x + 1] as u32;
            out.data[y * w + x] = ((s + 2) / 4) as u8;
        }
    }
    out
}

/// 3x3 binomial blur (separable 1-2-1).
pub fn blur3(img: &Gray) -> Gray {
    let (w, h) = (img.width, img.height);
    let mut tmp = vec![0u16; w * h];
    for y in 0..h {
        for x in 0..w {
            let l = img.at(x.saturating_sub(1), y) as u16;
            let r = img.at((x + 1).min(w - 1), y) as u16;
            tmp[y * w + x] = l + 2 * img.at(x, y) as u16 + r;
        }
    }
    let mut out = Gray::new(w, h);
    for y in 0..h {
        for x in 0..w {
            let u = tmp[y.saturating_sub(1) * w + x];
            let d = tmp[(y + 1).min(h - 1) * w + x];
            out.data[y * w + x] = ((u + 2 * tmp[y * w + x] + d + 8) / 16) as u8;
        }
    }
    out
}

/// See [`align_patch`], px.
const PATCH_SIGMA: f32 = 1.7;

/// Where the patch of `from` around `p` lies in `to`, near `q`: translation-only alignment
/// (inverse-compositional Lucas-Kanade) that ignores a brightness offset. `None` when the patch
/// has too little texture, does not fit better there, or ends more than 2 px from `q`.
///
/// The pixels count less the further out they are ([`PATCH_SIGMA`]): what does not move with the feature (the
/// background beside an edge of the object, the shading of a round part) would pull it back to where it was.
/// With all of 13 x 13 pixels counting alike a turning small part was read 5-19 % short.
pub fn align_patch(from: &Gray, p: Vec2, to: &Gray, q: Vec2) -> Option<Vec2> {
    const R: i32 = 5;
    const N: usize = ((2 * R + 1) * (2 * R + 1)) as usize;
    // Per pixel out from the middle; their sum over the patch is 1.
    static WEIGHTS: std::sync::LazyLock<[f32; R as usize + 1]> = std::sync::LazyLock::new(|| {
        let w: [f32; R as usize + 1] = std::array::from_fn(|d| (-((d * d) as f32) / (2.0 * PATCH_SIGMA * PATCH_SIGMA)).exp());
        let sum = w[0] + 2.0 * w[1..].iter().sum::<f32>();
        w.map(|v| v / sum)
    });
    let weights = &*WEIGHTS;
    let (px, py) = (p.x.round() as i32, p.y.round() as i32);
    if px <= R || py <= R || px + R + 1 >= from.width as i32 || py + R + 1 >= from.height as i32 {
        return None;
    }
    let at = |dx: i32, dy: i32| from.at((px + dx) as usize, (py + dy) as usize) as f32;
    let mut patch = [(Vec2::ZERO, 0.0f32, Vec2::ZERO, 0.0f32); N];
    let (mut mean, mut mean_grad) = (0.0, Vec2::ZERO);
    for (i, s) in patch.iter_mut().enumerate() {
        let (dx, dy) = (i as i32 % (2 * R + 1) - R, i as i32 / (2 * R + 1) - R);
        let grad = Vec2::new(at(dx + 1, dy) - at(dx - 1, dy), at(dx, dy + 1) - at(dx, dy - 1)) * 0.5;
        let weight = weights[dx.unsigned_abs() as usize] * weights[dy.unsigned_abs() as usize];
        *s = (Vec2::new(dx as f32, dy as f32), at(dx, dy), grad, weight);
        mean += weight * s.1;
        mean_grad += weight * grad;
    }
    let (mut xx, mut xy, mut yy) = (0.0f32, 0.0, 0.0);
    for s in patch.iter_mut() {
        s.1 -= mean;
        s.2 -= mean_grad;
        xx += s.3 * s.2.x * s.2.x;
        xy += s.3 * s.2.x * s.2.y;
        yy += s.3 * s.2.y * s.2.y;
    }
    let det = xx * yy - xy * xy;
    // The weaker direction needs a gradient of about one grey level per pixel.
    if det <= xx + yy {
        return None;
    }
    // Squared difference and gradient-weighted difference at a position.
    let compare = |at: Vec2| -> Option<(f32, Vec2)> {
        let mut values = [0.0f32; N];
        let mut mean = 0.0;
        for (v, s) in values.iter_mut().zip(&patch) {
            *v = to.sample(at + s.0)?;
            mean += s.3 * *v;
        }
        let (mut ssd, mut b) = (0.0, Vec2::ZERO);
        for (v, s) in values.iter().zip(&patch) {
            let e = v - mean - s.1;
            ssd += s.3 * e * e;
            b += s.3 * e * s.2;
        }
        Some((ssd, b))
    };
    let mut at = q;
    let (before, mut b) = compare(at)?;
    let mut after = before;
    for _ in 0..8 {
        let step = Vec2::new(yy * b.x - xy * b.y, xx * b.y - xy * b.x) / det;
        at -= step;
        if at.distance(q) > 2.0 {
            return None;
        }
        (after, b) = compare(at)?;
        if step.length() < 0.02 {
            break;
        }
    }
    (after <= before).then_some(at)
}

/// Sobel gradient magnitude (L1), as f32.
pub fn gradient_magnitude(img: &Gray) -> Vec<f32> {
    let (w, h) = (img.width, img.height);
    let mut out = vec![0f32; w * h];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let p = |dx: isize, dy: isize| img.at((x as isize + dx) as usize, (y as isize + dy) as usize) as f32;
            let gx = p(1, -1) + 2.0 * p(1, 0) + p(1, 1) - p(-1, -1) - 2.0 * p(-1, 0) - p(-1, 1);
            let gy = p(-1, 1) + 2.0 * p(0, 1) + p(1, 1) - p(-1, -1) - 2.0 * p(0, -1) - p(1, -1);
            out[y * w + x] = gx.abs() + gy.abs();
        }
    }
    out
}

/// Image sharpness: variance of the 4-neighbour Laplacian. Motion blur and defocus lower it; it
/// also depends on scene texture, so compare it between nearby frames of the same view.
pub fn sharpness(img: &Gray) -> f32 {
    let (w, h) = (img.width, img.height);
    if w < 3 || h < 3 {
        return 0.0;
    }
    let (mut sum, mut sum2, mut n) = (0f64, 0f64, 0f64);
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let c = img.at(x, y) as i32;
            let l = img.at(x - 1, y) as i32 + img.at(x + 1, y) as i32 + img.at(x, y - 1) as i32 + img.at(x, y + 1) as i32 - 4 * c;
            sum += l as f64;
            sum2 += (l * l) as f64;
            n += 1.0;
        }
    }
    let mean = sum / n;
    (sum2 / n - mean * mean) as f32
}

/// Bilinear RGB sample; `None` outside the image.
#[inline]
pub fn sample_rgb(img: &RgbImage, p: Vec2) -> Option<[f32; 3]> {
    let (w, h) = (img.width as usize, img.height as usize);
    let c = img.channels as usize;
    let (x0, y0) = (p.x.floor(), p.y.floor());
    if x0 < 0.0 || y0 < 0.0 || x0 as usize + 1 >= w || y0 as usize + 1 >= h {
        return None;
    }
    let (fx, fy) = (p.x - x0, p.y - y0);
    let i = (y0 as usize * w + x0 as usize) * c;
    let row = w * c;
    let d = &img.data;
    let mut out = [0f32; 3];
    for (k, o) in out.iter_mut().enumerate() {
        let k = if c == 1 { 0 } else { k };
        let top = d[i + k] as f32 * (1.0 - fx) + d[i + c + k] as f32 * fx;
        let bottom = d[i + row + k] as f32 * (1.0 - fx) + d[i + row + c + k] as f32 * fx;
        *o = top * (1.0 - fy) + bottom * fy;
    }
    Some(out)
}

/// Decodes a JPEG into an RGB image.
pub fn decode_jpeg(jpeg: &[u8]) -> Option<RgbImage> {
    let rgb = image::load_from_memory_with_format(jpeg, image::ImageFormat::Jpeg).ok()?.to_rgb8();
    let (width, height) = rgb.dimensions();
    Some(RgbImage { width, height, channels: 3, data: rgb.into_raw() })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A patch is found to a tenth of a pixel (median), under another brightness, from the rounded position.
    /// Blobs with the contrast of what the feature detector picks.
    fn print() -> Gray {
        let mut img = crate::features::blob_texture(160, 160, 7);
        img.data.iter_mut().for_each(|v| *v = (128.0 + 3.0 * (*v as f32 - 128.0)).clamp(20.0, 235.0) as u8);
        img
    }

    #[test]
    fn align_patch_finds_a_sub_pixel_shift() {
        let img = blur3(&blur3(&print()));
        let shift = Vec2::new(0.63, -0.38);
        let mut moved = Gray::new(160, 160);
        for y in 2..157 {
            for x in 2..157 {
                let v = img.sample(Vec2::new(x as f32, y as f32) - shift).expect("inside");
                moved.data[y * 160 + x] = (v + 9.0).round().min(255.0) as u8;
            }
        }
        let mut errors = Vec::new();
        for i in 0..64 {
            let p = Vec2::new(24.0 + 16.0 * (i % 8) as f32, 24.0 + 16.0 * (i / 8) as f32);
            if let Some(at) = align_patch(&img, p, &moved, p + shift.round()) {
                errors.push((at - p - shift).length());
            }
        }
        errors.sort_by(f32::total_cmp);
        assert!(errors.len() > 25, "only {} of 64 patches found", errors.len());
        assert!(errors[errors.len() / 2] < 0.1 && errors[errors.len() - 1] < 0.3, "{errors:?}");
        assert!(align_patch(&Gray::new(160, 160), Vec2::splat(50.0), &moved, Vec2::splat(50.0)).is_none(), "a flat patch has no position");
    }

    /// The print of a round part moves when it turns, its outline does not. A feature close to the outline has it
    /// in the patch, and must not be held back by it.
    #[test]
    fn a_still_outline_does_not_hold_a_feature_back() {
        let print = print();
        let (edge, shift) = (80, 2.4f32);
        let seen = |by: f32| {
            let mut img = Gray::new(160, 160);
            for y in 0..160 {
                for x in 0..160 {
                    let on = Vec2::new((x as f32 - by).max(0.0), y as f32);
                    img.data[y * 160 + x] = if x > edge { 30 } else { print.sample(on).unwrap_or(0.0).round() as u8 };
                }
            }
            blur3(&img)
        };
        let (then, now) = (seen(0.0), seen(shift));
        let mut short: Vec<f32> = (12..148)
            .filter_map(|y| {
                let p = Vec2::new(edge as f32 - 7.0, y as f32);
                align_patch(&then, p, &now, p + Vec2::new(2.0, 0.0)).map(|at| shift - (at - p).x)
            })
            .collect();
        short.sort_by(f32::total_cmp);
        let middle = short[short.len() / 2];
        let mean = short.iter().sum::<f32>() / short.len() as f32;
        println!("{} features: held back by {middle:.2} px (median), {mean:.2} px (mean) of {shift}", short.len());
        assert!(short.len() > 20 && mean.abs() < 0.1, "{} features held back by {mean:.2} px of {shift}", short.len());
    }

    #[test]
    fn sharpness_drops_with_blur() {
        let mut img = Gray::new(64, 64);
        for y in 0..64 {
            for x in 0..64 {
                img.data[y * 64 + x] = if (x / 4 + y / 4) % 2 == 0 { 200 } else { 30 };
            }
        }
        let blurred = blur3(&blur3(&img));
        assert!(sharpness(&img) > 3.0 * sharpness(&blurred));
        assert_eq!(downsample2(&img).width, 32);
        assert!((img.sample(Vec2::new(1.5, 1.0)).unwrap() - 200.0).abs() < 1e-3);
    }
}
