//! Sensor noise for the simulator's clean frames: depth noise and holes, grey-level noise,
//! dropped frames and false bright dots.
//!
//! Every random number depends only on (seed, frame, pixel, stream), never on the order frames are
//! made in or on threads. Only the 0.25 mm depth noise comes from a measurement (POP 4 Full-field
//! HD on a plane: 0.205-0.26 mm RMS); the other values are assumptions, fixed before any tracking
//! result was looked at.

use scancraft_core::{DepthMap, RgbImage, SensorFrame};
use std::sync::OnceLock;

/// Standard deviation of the depth on a plane seen head-on, mm (measured on a POP 4).
pub const DEPTH_SIGMA_MM: f32 = 0.25;
/// Share of the depth noise's variance that is correlated between neighbouring pixels.
pub const DEPTH_CORRELATED_SHARE: f32 = 0.5;
/// Node spacing of the correlated part, px.
pub const DEPTH_CORRELATION_PX: usize = 4;
/// The noise grows with 1 / cos(angle of incidence) up to this factor.
pub const DEPTH_MAX_GRAZING: f32 = 3.0;
/// A pixel lies on a depth edge if one of its 8 neighbours is this much nearer or farther, mm (or
/// has no depth). Neighbour against centre, not over the whole 3 x 3 patch: the turntable's far
/// rim seen from 22 degrees already spans 2.9 mm over three rows without any edge.
pub const EDGE_JUMP_MM: f32 = 3.0;
pub const EDGE_DROP: f32 = 0.5;
pub const EDGE_RING_DROP: f32 = 0.2;
/// Share of the edge pixels that get a depth between the two sides ("flying pixels").
pub const EDGE_MIXED: f32 = 0.02;
/// Surface seen more obliquely than this cosine mostly gives no depth.
pub const GRAZING_COS: f32 = 0.2;
pub const GRAZING_DROP: f32 = 0.8;
pub const RANDOM_DROP: f32 = 0.002;
/// Grey-level noise of the IR and colour images (8 bit), and the brightness flicker per frame.
pub const GREY_SIGMA: f32 = 2.5;
pub const FLICKER: f32 = 0.02;
/// Frames that never arrive: a share at random plus one burst.
pub const FRAME_DROP: f64 = 0.03;
pub const FRAME_DROP_BURST: usize = 5;
/// Up to this many false sticker-like dots per frame, the same ones in both IR images.
pub const FALSE_DOTS_MAX: u64 = 3;
pub const FALSE_DOT_RANGE_MM: (f64, f64) = (250.0, 450.0);
/// Radii of the simulator's stickers, mm (white dot, black ring).
const DOT_MM: f64 = 3.0;
const RING_MM: f64 = 4.5;

/// The noise settings for the result file: two runs are only comparable with equal ones.
pub fn settings_json() -> serde_json::Value {
    serde_json::json!({
        "depth_sigma_mm": DEPTH_SIGMA_MM,
        "depth_correlated_share": DEPTH_CORRELATED_SHARE,
        "depth_correlation_px": DEPTH_CORRELATION_PX,
        "depth_max_grazing": DEPTH_MAX_GRAZING,
        "edge_jump_mm": EDGE_JUMP_MM,
        "edge_drop": EDGE_DROP,
        "edge_ring_drop": EDGE_RING_DROP,
        "edge_mixed": EDGE_MIXED,
        "grazing_cos": GRAZING_COS,
        "grazing_drop": GRAZING_DROP,
        "random_drop": RANDOM_DROP,
        "grey_sigma": GREY_SIGMA,
        "flicker": FLICKER,
        "frame_drop": FRAME_DROP,
        "frame_drop_burst": FRAME_DROP_BURST,
        "false_dots_max": FALSE_DOTS_MAX,
        "false_dot_range_mm": [FALSE_DOT_RANGE_MM.0, FALSE_DOT_RANGE_MM.1],
    })
}

/// What a random number is for.
#[derive(Clone, Copy)]
#[repr(u64)]
enum Stream {
    DepthWhite = 1,
    DepthNodes,
    DepthHoles,
    IrLeft,
    IrRight,
    Colour,
    IrGain,
    ColourGain,
    Dots,
    FrameDrop,
}

const GOLDEN: u64 = 0x9e37_79b9_7f4a_7c15;

#[inline]
fn splitmix(z: u64) -> u64 {
    let z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    let z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

/// Mixes several numbers into one.
pub fn mix(parts: &[u64]) -> u64 {
    parts.iter().fold(GOLDEN, |h, &p| {
        splitmix((h ^ p.wrapping_mul(0xd6e8_feb8_6659_fd93)).wrapping_add(GOLDEN))
    })
}

/// The seed of one motion: the same for every case on it, so all modes see the same noise, and
/// different between motions.
pub fn seed_for(seed: u64, name: &str) -> u64 {
    name.bytes().fold(mix(&[seed]), |h, b| mix(&[h, b as u64]))
}

/// The `i`-th 64 random bits of a stream (SplitMix64, addressed by index).
#[inline]
fn bits(base: u64, i: usize) -> u64 {
    splitmix(base.wrapping_add((i as u64 + 1).wrapping_mul(GOLDEN)))
}

fn unit(b: u64) -> f64 {
    (b >> 11) as f64 / (1u64 << 53) as f64
}

/// A small sequential generator for the few numbers per frame.
struct Rng(u64);

impl Rng {
    fn new(seed: u64, frame: u64, stream: Stream) -> Self {
        Self(mix(&[seed, frame, stream as u64]))
    }

    fn uniform(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(GOLDEN);
        unit(splitmix(self.0))
    }

    fn below(&mut self, n: u64) -> u64 {
        ((self.uniform() * n as f64) as u64).min(n.saturating_sub(1))
    }

    /// Box-Muller.
    fn gauss(&mut self) -> f64 {
        let (u1, u2) = (self.uniform().max(1e-300), self.uniform());
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }
}

/// Standard normal values by their quantile (16 random bits each). Box-Muller per pixel would cost
/// more than the tracking it feeds: about two million values a frame.
fn normal_table() -> &'static [f32] {
    static TABLE: OnceLock<Vec<f32>> = OnceLock::new();
    TABLE.get_or_init(|| {
        let n = 1usize << 16;
        // The quantiles by integrating the density: x(p) with dx/dp = 1 / pdf(x), from the middle
        // outwards (midpoint rule, 16 steps per entry), then scaled to variance exactly 1.
        let pdf = |x: f64| (-0.5 * x * x).exp() / std::f64::consts::TAU.sqrt();
        let mut half = Vec::with_capacity(n / 2);
        let mut x = 0.0f64;
        let mut advance = |dp: f64| {
            for _ in 0..16 {
                let h = dp / 16.0;
                let mid = x + 0.5 * h / pdf(x);
                x += h / pdf(mid);
            }
            x
        };
        half.push(advance(0.5 / n as f64));
        for _ in 1..n / 2 {
            half.push(advance(1.0 / n as f64));
        }
        let rms = (half.iter().map(|x| x * x).sum::<f64>() / half.len() as f64).sqrt();
        half.iter()
            .rev()
            .map(|x| -x / rms)
            .chain(half.iter().map(|x| x / rms))
            .map(|x| x as f32)
            .collect()
    })
}

/// Adds everything to `frame` (a private copy of the clean one; its `frame_index` is not used).
/// `k` is the frame's place in the pass.
pub fn apply(frame: &mut SensorFrame, seed: u64, k: u64) {
    if let Some(depth) = frame.depth.as_mut() {
        noisy_depth(depth, seed, k);
    }
    if let Some(ir) = frame.ir.as_mut() {
        if let (Some(right), Some(rig)) = (ir.right.as_mut(), ir.rig.as_ref()) {
            let geometry = (
                rig.intrinsics.fx as f64,
                rig.baseline_mm as f64,
                rig.disparity_offset_px as f64,
            );
            false_dots(&mut ir.left, right, geometry, seed, k);
        }
        let gain = 1.0 + FLICKER * Rng::new(seed, k, Stream::IrGain).gauss() as f32;
        grey_noise(&mut ir.left, gain, mix(&[seed, k, Stream::IrLeft as u64]));
        if let Some(right) = ir.right.as_mut() {
            grey_noise(right, gain, mix(&[seed, k, Stream::IrRight as u64]));
        }
    }
    if let Some(colour) = frame.color.as_mut() {
        let gain = 1.0 + FLICKER * Rng::new(seed, k, Stream::ColourGain).gauss() as f32;
        grey_noise(
            &mut colour.image,
            gain,
            mix(&[seed, k, Stream::Colour as u64]),
        );
    }
}

/// Covers the scanner: no depth, black images (the grey noise is added afterwards).
pub fn blank(frame: &mut SensorFrame) {
    if let Some(depth) = frame.depth.as_mut() {
        depth.data.fill(0);
    }
    if let Some(ir) = frame.ir.as_mut() {
        ir.left.data.fill(0);
        if let Some(right) = ir.right.as_mut() {
            right.data.fill(0);
        }
    }
    if let Some(colour) = frame.color.as_mut() {
        colour.image.data.fill(0);
    }
}

/// Which of `n` frames never arrive: 3 % at random and one burst of five, never the first.
pub fn dropped_frames(seed: u64, n: usize) -> Vec<bool> {
    let mut rng = Rng::new(seed, 0, Stream::FrameDrop);
    let mut dropped: Vec<bool> = (0..n)
        .map(|k| rng.uniform() < FRAME_DROP && k > 0)
        .collect();
    if n > FRAME_DROP_BURST + 1 {
        let start = 1 + rng.below((n - FRAME_DROP_BURST) as u64) as usize;
        dropped[start..start + FRAME_DROP_BURST].fill(true);
    }
    dropped
}

fn grey_noise(image: &mut RgbImage, gain: f32, base: u64) {
    let table = normal_table();
    // Four values from each 64 random bits.
    for (block, px) in image.data.chunks_mut(4).enumerate() {
        let b = bits(base, block);
        for (i, v) in px.iter_mut().enumerate() {
            let g = table[(b >> (16 * i)) as u16 as usize];
            *v = (*v as f32 * gain + GREY_SIGMA * g + 0.5).clamp(0.0, 255.0) as u8;
        }
    }
}

/// Depth noise and missing pixels, in place.
pub fn noisy_depth(depth: &mut DepthMap, seed: u64, k: u64) {
    let (w, h) = (depth.width as usize, depth.height as usize);
    let Some(cam) = depth.intrinsics else { return };
    let scale = depth.scale_mm;
    let clean: Vec<f32> = depth.data.iter().map(|&d| d as f32 * scale).collect();

    // 1 = on a depth edge, 2 = next to one.
    let mut edge = vec![0u8; w * h];
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            for (dx, dy) in [(1i64, 0i64), (0, 1), (1, 1), (-1, 1)] {
                let (nx, ny) = (x as i64 + dx, y as i64 + dy);
                if nx < 0 || nx >= w as i64 || ny >= h as i64 {
                    continue;
                }
                let j = ny as usize * w + nx as usize;
                let (a, b) = (clean[i], clean[j]);
                // (No depth is 0 mm: a jump of the whole distance. Two empty pixels: none.)
                if (a - b).abs() > EDGE_JUMP_MM {
                    edge[i] = 1;
                    edge[j] = 1;
                }
            }
        }
    }
    let on_edge: Vec<usize> = (0..w * h).filter(|&i| edge[i] == 1).collect();
    for i in on_edge {
        for j in neighbours(i, w, h) {
            if edge[j] == 0 {
                edge[j] = 2;
            }
        }
    }

    // Correlated part: Gaussian nodes every few pixels, interpolated. Interpolation averages the
    // nodes, so each pixel is divided by the standard deviation its weights leave.
    let table = normal_table();
    let cell = DEPTH_CORRELATION_PX;
    let nw = w / cell + 2;
    let nodes_base = mix(&[seed, k, Stream::DepthNodes as u64]);
    let nodes: Vec<f32> = (0..nw * (h / cell + 2))
        .map(|i| table[bits(nodes_base, i) as u16 as usize])
        .collect();
    let weights: Vec<(f32, f32)> = (0..cell)
        .map(|i| {
            let f = i as f32 / cell as f32;
            (f, 1.0 / ((1.0 - f) * (1.0 - f) + f * f).sqrt())
        })
        .collect();
    let (white_sigma, node_sigma) = (
        DEPTH_SIGMA_MM * (1.0 - DEPTH_CORRELATED_SHARE).sqrt(),
        DEPTH_SIGMA_MM * DEPTH_CORRELATED_SHARE.sqrt(),
    );

    let white_base = mix(&[seed, k, Stream::DepthWhite as u64]);
    let hole_base = mix(&[seed, k, Stream::DepthHoles as u64]);
    for y in 0..h {
        let (gy, (fy, ny)) = (y / cell, weights[y % cell]);
        for x in 0..w {
            let i = y * w + x;
            let z = clean[i];
            if z <= 0.0 {
                continue;
            }
            let cos = incidence_cos(&clean, w, h, x, y, (cam.fx, cam.fy, cam.cx, cam.cy));
            let holes = bits(hole_base, i);
            let draw = |shift: u32| ((holes >> shift) & 0xf_ffff) as f32 / (1u32 << 20) as f32;
            let mut z = z;
            if edge[i] == 1 {
                let r = draw(0);
                if r < EDGE_MIXED {
                    // Between this side and the neighbour across the largest jump.
                    let across = neighbours(i, w, h)
                        .filter(|&j| clean[j] > 0.0)
                        .map(|j| clean[j])
                        .max_by(|a, b| (a - z).abs().total_cmp(&(b - z).abs()));
                    if let Some(other) = across {
                        z += (other - z) * (0.2 + 0.6 * draw(20));
                    }
                } else if r < EDGE_MIXED + EDGE_DROP {
                    depth.data[i] = 0;
                    continue;
                }
            } else if edge[i] == 2 && draw(0) < EDGE_RING_DROP {
                depth.data[i] = 0;
                continue;
            }
            let lost = if cos < GRAZING_COS {
                GRAZING_DROP
            } else {
                RANDOM_DROP
            };
            if draw(40) < lost {
                depth.data[i] = 0;
                continue;
            }
            let (gx, (fx, nx)) = (x / cell, weights[x % cell]);
            let n = gy * nw + gx;
            let node = ((nodes[n] * (1.0 - fx) + nodes[n + 1] * fx) * (1.0 - fy)
                + (nodes[n + nw] * (1.0 - fx) + nodes[n + nw + 1] * fx) * fy)
                * nx
                * ny;
            let white = table[bits(white_base, i) as u16 as usize];
            let noise =
                (white * white_sigma + node * node_sigma) * (1.0 / cos).min(DEPTH_MAX_GRAZING);
            depth.data[i] = ((z + noise) / scale).round().clamp(1.0, 65535.0) as u16;
        }
    }
}

fn neighbours(i: usize, w: usize, h: usize) -> impl Iterator<Item = usize> {
    let (x, y) = ((i % w) as i64, (i / w) as i64);
    (-1..=1i64)
        .flat_map(move |dy| (-1..=1i64).map(move |dx| (x + dx, y + dy)))
        .filter_map(move |(nx, ny)| {
            let inside = nx >= 0 && ny >= 0 && nx < w as i64 && ny < h as i64 && (nx, ny) != (x, y);
            inside.then_some(ny as usize * w + nx as usize)
        })
}

/// Cosine of the angle between the surface normal (from the clean depth) and the view ray.
#[inline]
fn incidence_cos(
    z: &[f32],
    w: usize,
    h: usize,
    x: usize,
    y: usize,
    (fx, fy, cx, cy): (f32, f32, f32, f32),
) -> f32 {
    // Over two pixels to each side: one pixel's step is mostly the 0.1 mm depth rounding. Sides
    // across an edge are left out.
    const SPAN: usize = 2;
    let i = y * w + x;
    let z0 = z[i];
    let slope = |back: Option<usize>, fwd: Option<usize>| {
        let step = |j: Option<usize>| {
            j.map(|j| z[j] - z0)
                .filter(|d| d.abs() <= EDGE_JUMP_MM * SPAN as f32)
                .map(|d| d / SPAN as f32)
        };
        match (step(back), step(fwd)) {
            (Some(b), Some(f)) => 0.5 * (f - b),
            (Some(b), None) => -b,
            (None, Some(f)) => f,
            (None, None) => 0.0,
        }
    };
    let zu = slope(
        (x >= SPAN).then(|| i - SPAN),
        (x + SPAN < w).then(|| i + SPAN),
    );
    let zv = slope(
        (y >= SPAN).then(|| i - SPAN * w),
        (y + SPAN < h).then(|| i + SPAN * w),
    );
    // Normal of a perspective depth image; its dot product with the ray (a, b, 1) is just -z.
    let (a, b) = ((x as f32 - cx) / fx, (y as f32 - cy) / fy);
    let n2 = (fx * zu).powi(2)
        + (fy * zv).powi(2)
        + (z0 + (x as f32 - cx) * zu + (y as f32 - cy) * zv).powi(2);
    z0 / (n2 * (a * a + b * b + 1.0)).sqrt()
}

/// Sticker-sized dots that are no stickers: reflections that give a marker at a different place in
/// every frame. `geometry`: focal length px, baseline mm, principal point offset px.
fn false_dots(
    left: &mut RgbImage,
    right: &mut RgbImage,
    geometry: (f64, f64, f64),
    seed: u64,
    k: u64,
) {
    let mut rng = Rng::new(seed, k, Stream::Dots);
    for (z, x, y) in dot_places(&mut rng, left.width as f64, left.height as f64, geometry) {
        let (f, baseline, offset) = geometry;
        draw_dot(left, x, y, f / z);
        draw_dot(right, x - f * baseline / z + offset, y, f / z);
    }
}

fn dot_places(
    rng: &mut Rng,
    w: f64,
    h: f64,
    (f, baseline, offset): (f64, f64, f64),
) -> Vec<(f64, f64, f64)> {
    (0..rng.below(FALSE_DOTS_MAX + 1))
        .map(|_| {
            let z = FALSE_DOT_RANGE_MM.0
                + (FALSE_DOT_RANGE_MM.1 - FALSE_DOT_RANGE_MM.0) * rng.uniform();
            // Whole in both images.
            let margin = RING_MM * f / z + 2.0;
            let min_x = margin + f * baseline / z - offset;
            (
                z,
                min_x + (w - margin - min_x) * rng.uniform(),
                margin + (h - 2.0 * margin) * rng.uniform(),
            )
        })
        .collect()
}

/// A white dot in a black ring at (x, y), `px_per_mm` large, anti-aliased by 3 x 3 samples.
fn draw_dot(image: &mut RgbImage, x: f64, y: f64, px_per_mm: f64) {
    let (dot, ring) = (DOT_MM * px_per_mm, RING_MM * px_per_mm);
    let (w, h) = (image.width as i64, image.height as i64);
    for py in (y - ring - 1.0).floor() as i64..=(y + ring + 1.0).ceil() as i64 {
        for px in (x - ring - 1.0).floor() as i64..=(x + ring + 1.0).ceil() as i64 {
            if px < 0 || py < 0 || px >= w || py >= h {
                continue;
            }
            let i = (py * w + px) as usize;
            let under = image.data[i] as f64;
            let mut sum = 0.0;
            for sy in [-1.0, 0.0, 1.0] {
                for sx in [-1.0, 0.0, 1.0] {
                    let r = (px as f64 + sx / 3.0 - x).hypot(py as f64 + sy / 3.0 - y);
                    sum += if r <= dot {
                        250.0
                    } else if r <= ring {
                        12.0
                    } else {
                        under
                    };
                }
            }
            image.data[i] = (sum / 9.0).round() as u8;
        }
    }
}
