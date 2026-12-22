//! Draws the raw left and right infrared images of one laser frame.
//!
//! Every raw pixel near a light line is split into 2 x 2 rays. Each ray meets the shape; the
//! light there is the sheet's Gaussian profile times reflectance, the cosine to the projector
//! and the fall-off with distance, if the projector sees the point. Then come the camera blur,
//! speckle, the fill light, sensor noise, the black level, clipping and rounding. Integer
//! coordinates are pixel centres.

use crate::rig::{SimRig, HEIGHT, WIDTH};
use crate::scene::Scene;
use crate::sheets::{Sheet, Shot};
use glam::DVec3;
use rayon::prelude::*;
use scancraft_core::SensorFrame;
use scancraft_driver::{LightSource, ObjectType};
use scancraft_driver_revopoint::media::{decode_planes, FrameLayout};
use scancraft_driver_revopoint::streams::{laser::LaserLines, ModeStream};
use scancraft_laser::Pattern;
use scancraft_synth::rng::mix;

/// Rays per pixel and direction.
const SUB: usize = 2;
/// Raw pixels per cell of the first, coarse pass.
const CELL: usize = 2;
/// Standard deviations of the halo's two equal parts, px.
const HALO_PX: [f64; 2] = [2.5, 8.0];
const SW: usize = WIDTH * SUB;
const SH: usize = HEIGHT * SUB;
pub const BLACK: f64 = 16.0;

/// The eight tuned numbers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Optics {
    /// Standard deviation of the light sheet's profile, mm.
    pub sheet_mm: f64,
    /// Standard deviation of the camera blur, px.
    pub blur_px: f64,
    /// Grey over black of a line's middle on white paper, square to the light at 250 mm, before
    /// the blur.
    pub brightness: f64,
    /// Noise variance = `noise[0] + noise[1] x (grey over black)`.
    pub noise: [f64; 2],
    /// Standard deviation of the speckle, share of the brightness, before a pixel averages it.
    pub speckle: f64,
    /// Standard deviation of the speckle grain along and across a line, px.
    pub grain: [f64; 2],
    /// Share of the laser light spread around it by paper and lens. Not one of the eight: 0 in the
    /// frozen numbers, for experiments only.
    pub halo: f64,
}

/// Tuned on line width, sensor noise and brightness variation (R1, R2, R4) of one direction
/// (section 0) of the recorded Cross Lines pass, on paper at about 205 mm; then frozen.
pub const FROZEN: Optics = Optics { sheet_mm: 0.085, blur_px: 0.63, brightness: 343.0, noise: [0.16, 0.0826], speckle: 0.17, grain: [0.42, 0.45], halo: 0.0 };

/// What changes from frame to frame.
#[derive(Debug, Clone, Copy)]
pub struct Exposure {
    pub shot: Shot,
    /// Fill and room light on white paper, grey.
    pub fill: f64,
    /// Seed of the speckle: the same while nothing moves.
    pub scene_seed: u64,
    /// Seed of the sensor noise.
    pub frame_seed: u64,
}

/// One camera's image before speckle, noise and clipping, and which line lit each pixel.
pub struct Clean {
    /// Grey over black, laser and fill light.
    pub grey: Vec<f32>,
    /// Laser light alone.
    laser: Vec<f32>,
    /// 0: none; `1 + line`; [`REFLECTED`] added when the line is seen in a mirror.
    pub line: Vec<u8>,
}

pub const REFLECTED: u8 = 0x80;

/// Light arriving at a surface point from the nearest sheet.
struct Lit {
    line: usize,
    /// Signed distance from the sheet's middle, mm.
    off: f64,
}

fn nearest(sheets: &[Sheet], p: DVec3) -> Lit {
    let mut best = Lit { line: 0, off: f64::INFINITY };
    for (line, s) in sheets.iter().enumerate() {
        let off = s.distance(p);
        if off.abs() < best.off.abs() {
            best = Lit { line, off };
        }
    }
    best
}

struct Painter<'a> {
    rig: &'a SimRig,
    scene: &'a Scene,
    sheets: &'a [Sheet],
    optics: &'a Optics,
    fill: f64,
}

/// What one ray sees.
#[derive(Clone, Copy)]
struct Seen {
    depth: f64,
    /// Distance from the nearest sheet, mm, directly or in a mirror.
    off: f64,
    line: usize,
    ambient: f64,
}

const NOTHING: Seen = Seen { depth: f64::INFINITY, off: f64::INFINITY, line: 0, ambient: 0.0 };

impl Painter<'_> {
    fn look_at(&self, side: usize, u: f64, v: f64, from: f64) -> Option<(DVec3, DVec3, f64)> {
        let (ru, rv) = self.rig.rectify(side, u, v);
        let (eye, dir) = (self.rig.centre(side), self.rig.ray(side, ru, rv));
        let t = if from > 0.0 { self.scene.march(eye, dir, from, 900.0) } else { self.scene.hit(eye, dir) }?;
        Some((eye + dir * t, dir, t))
    }

    /// The mirror image of a neighbouring face at `p`: the point seen in it.
    fn mirrored(&self, p: DVec3, n: DVec3, dir: DVec3) -> Option<DVec3> {
        let r = (dir - n * 2.0 * dir.dot(n)).normalize();
        self.scene.march(p + n * 0.01, r, 0.0, 200.0).map(|t| p + n * 0.01 + r * t)
    }

    fn coarse(&self, side: usize, u: f64, v: f64) -> Seen {
        let Some((p, dir, depth)) = self.look_at(side, u, v, 0.0) else { return NOTHING };
        let n = self.scene.normal(p);
        let look = self.scene.look(p, n);
        let mut lit = nearest(self.sheets, p);
        if look.mirror > 0.0 {
            if let Some(q) = self.mirrored(p, n, dir) {
                let other = nearest(self.sheets, q);
                if other.off.abs() < lit.off.abs() {
                    lit = other;
                }
            }
        }
        Seen { depth, off: lit.off, line: lit.line, ambient: self.fill * (look.albedo + look.glow) }
    }

    /// Laser light sent to the camera from `p` (grey), without mirrors, and its line.
    fn laser(&self, p: DVec3, n: DVec3, to_eye: DVec3) -> (f64, usize) {
        let lit = nearest(self.sheets, p);
        let s = self.optics.sheet_mm;
        if lit.off.abs() > 5.0 * s {
            return (0.0, lit.line);
        }
        let apex = self.sheets[lit.line].apex();
        let to = apex - p;
        let far = to.length();
        let cos = n.dot(to) / far;
        if cos <= 0.0 || !self.scene.sees(p, n, apex) {
            return (0.0, lit.line);
        }
        let look = self.scene.look(p, n);
        let mut back = look.albedo;
        if look.shine > 0.0 {
            // A mirror lobe about 8 degrees wide round the mirrored light.
            let half = (to / far + to_eye.normalize()).normalize();
            let tilt = n.dot(half).clamp(-1.0, 1.0).acos().to_degrees();
            back += look.shine * (-0.5 * (tilt / 4.0).powi(2)).exp();
        }
        let profile = (-0.5 * (lit.off / s).powi(2)).exp();
        (self.optics.brightness * profile * back * cos * 250.0 / far, lit.line)
    }

    /// Laser grey, ambient grey and line label of one ray.
    fn fine(&self, side: usize, u: f64, v: f64, from: f64) -> (f64, f64, u8) {
        let Some((p, dir, _)) = self.look_at(side, u, v, from) else { return (0.0, 0.0, 0) };
        let n = self.scene.normal(p);
        let look = self.scene.look(p, n);
        let (mut grey, line) = self.laser(p, n, -dir);
        let mut label = line as u8 + 1;
        if look.mirror > 0.0 {
            if let Some(q) = self.mirrored(p, n, dir) {
                let (g, l) = self.laser(q, self.scene.normal(q), p - q);
                if g * look.mirror > grey {
                    label = (l as u8 + 1) | REFLECTED;
                }
                grey += g * look.mirror;
            }
        }
        (grey, self.fill * (look.albedo + look.glow), if grey > 0.0 { label } else { 0 })
    }

    fn paint(&self, side: usize) -> Clean {
        const NW: usize = WIDTH / CELL + 1;
        const NH: usize = HEIGHT / CELL + 1;
        let corner = |i: usize| (i * CELL) as f64 - 0.5;
        let nodes: Vec<Seen> = (0..NW * NH).into_par_iter().with_min_len(256).map(|i| self.coarse(side, corner(i % NW), corner(i / NW))).collect();
        let s = self.optics.sheet_mm;
        let (cells, step) = (WIDTH / CELL, CELL * SUB);
        let mut laser = vec![0f32; SW * SH];
        let mut ambient = vec![0f32; SW * SH];
        let mut label = vec![0u8; SW * SH];
        laser.par_chunks_mut(SW * step).zip(ambient.par_chunks_mut(SW * step)).zip(label.par_chunks_mut(SW * step)).enumerate().for_each(|(cy, ((laser, ambient), label))| {
            for cx in 0..cells {
                let c = [nodes[cy * NW + cx], nodes[cy * NW + cx + 1], nodes[(cy + 1) * NW + cx], nodes[(cy + 1) * NW + cx + 1]];
                let (lo, hi) = c.iter().fold((f64::INFINITY, 0f64), |(a, b), n| (a.min(n.depth), b.max(n.depth)));
                let broken = hi - lo > 3.0 || hi.is_infinite();
                let spread = c.iter().map(|n| (n.off - c[0].off).abs()).fold(0.0, f64::max);
                let near = c.iter().map(|n| n.off.abs()).fold(f64::INFINITY, f64::min);
                let mixed = c.iter().any(|n| n.line != c[0].line) || c.iter().any(|n| n.off.signum() != c[0].off.signum());
                let patchy = c.iter().any(|n| n.ambient != c[0].ambient);
                let active = lo.is_finite() && (broken || patchy || near < 5.0 * s + 2.0 * spread || (mixed && near < 5.0 * s + 4.0));
                let mean = 0.25 * c.iter().map(|n| n.ambient).sum::<f64>();
                for j in 0..step {
                    for i in 0..step {
                        let at = j * SW + cx * step + i;
                        if !active {
                            ambient[at] = mean as f32;
                            continue;
                        }
                        let sub = |c: usize, k: usize| (c * CELL) as f64 - 0.5 + (k as f64 + 0.5) / SUB as f64;
                        // A smooth cell's surface lies within its corners' depths.
                        let from = if broken { 0.0 } else { (lo - 3.0).max(60.0) };
                        let (g, a, l) = self.fine(side, sub(cx, i), sub(cy, j), from);
                        (laser[at], ambient[at], label[at]) = (g as f32, a as f32, l);
                    }
                }
            }
        });
        let halo = (self.optics.halo > 0.0).then(|| HALO_PX.map(|s| blur(&laser, s * SUB as f64)));
        let mut laser = blur(&laser, self.optics.blur_px * SUB as f64);
        if let Some([a, b]) = halo {
            let h = self.optics.halo as f32;
            laser.par_iter_mut().zip(a.par_iter().zip(&b)).for_each(|(l, (a, b))| *l = (1.0 - h) * *l + 0.5 * h * (a + b));
        }
        let ambient = blur(&ambient, self.optics.blur_px * SUB as f64);
        let mut grey = vec![0f32; WIDTH * HEIGHT];
        let mut line = vec![0u8; WIDTH * HEIGHT];
        grey.par_chunks_mut(WIDTH).zip(line.par_chunks_mut(WIDTH)).enumerate().for_each(|(y, (grey, line))| {
            for x in 0..WIDTH {
                let (mut g, mut best) = (0.0, (0f32, 0u8));
                for j in 0..SUB {
                    for i in 0..SUB {
                        let at = (y * SUB + j) * SW + x * SUB + i;
                        g += laser[at] + ambient[at];
                        if label[at] != 0 && laser[at] > best.0 {
                            best = (laser[at], label[at]);
                        }
                    }
                }
                grey[x] = g / (SUB * SUB) as f32;
                line[x] = best.1;
            }
        });
        Clean { grey, laser, line }
    }
}

/// Gaussian blur of a sub-pixel image; zero runs are skipped.
fn blur(image: &[f32], sigma: f64) -> Vec<f32> {
    if sigma < 0.05 {
        return image.to_vec();
    }
    let r = (3.5 * sigma).ceil() as usize;
    let mut k: Vec<f32> = (0..=2 * r).map(|i| (-0.5 * ((i as f64 - r as f64) / sigma).powi(2)).exp() as f32).collect();
    let sum: f32 = k.iter().sum();
    k.iter_mut().for_each(|x| *x /= sum);
    let mut across = vec![0f32; image.len()];
    across.par_chunks_mut(SW).zip(image.par_chunks(SW)).for_each(|(out, row)| {
        for (x, &v) in row.iter().enumerate().filter(|(_, v)| **v != 0.0) {
            let lo = x.saturating_sub(r);
            for (o, k) in out[lo..(x + r + 1).min(SW)].iter_mut().zip(&k[lo + r - x..]) {
                *o += v * k;
            }
        }
    });
    let mut out = vec![0f32; image.len()];
    out.par_chunks_mut(SW).enumerate().for_each(|(y, out)| {
        for yy in y.saturating_sub(r)..(y + r + 1).min(SH) {
            let w = k[yy + r - y];
            for (o, v) in out.iter_mut().zip(&across[yy * SW..(yy + 1) * SW]) {
                *o += w * v;
            }
        }
    });
    out
}

/// A cheap, nearly normal random number for a grid position (the sum of four uniform ones); the
/// grain kernel averages many of them.
fn white(seed: u64, x: usize, y: usize) -> f32 {
    let mut z = seed ^ (((y as u64) << 32) | x as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^= z >> 31;
    let sum: u32 = (0..4).map(|k| ((z >> (16 * k)) & 0xffff) as u32).sum();
    // Four uniform numbers: mean 2, variance 1/3.
    (sum as f32 / 65535.0 - 2.0) * 1.732_050_8
}

/// Speckle grain kernels for 32 directions of the line's normal.
struct Grain {
    r: usize,
    k: Vec<Vec<f32>>,
}

const TURNS: usize = 32;

impl Grain {
    fn new(grain: [f64; 2]) -> Self {
        let (along, across) = (grain[0] * SUB as f64, grain[1] * SUB as f64);
        let r = (2.5 * along.max(across)).ceil().max(1.0) as usize;
        let k = (0..TURNS)
            .map(|t| {
                let (s, c) = (std::f64::consts::PI * t as f64 / TURNS as f64).sin_cos();
                let mut k: Vec<f32> = Vec::new();
                for y in -(r as i32)..=r as i32 {
                    for x in -(r as i32)..=r as i32 {
                        let (x, y) = (x as f64, y as f64);
                        let (n, t) = (x * c + y * s, -x * s + y * c);
                        k.push((-0.5 * ((n / across.max(0.05)).powi(2) + (t / along.max(0.05)).powi(2))).exp() as f32);
                    }
                }
                let norm = k.iter().map(|v| v * v).sum::<f32>().sqrt();
                k.iter_mut().for_each(|v| *v /= norm);
                k
            })
            .collect();
        Self { r, k }
    }

    fn at(&self, seed: u64, turn: usize, x: usize, y: usize) -> f32 {
        let w = 2 * self.r + 1;
        let mut sum = 0.0;
        for j in 0..w {
            for i in 0..w {
                sum += self.k[turn][j * w + i] * white(seed, x + i, y + j);
            }
        }
        sum
    }
}

/// Speckle, noise, black level, clipping and rounding of one image.
fn expose(clean: &Clean, optics: &Optics, speckle_seed: u64, noise_seed: u64, out: &mut [u8]) {
    let grain = Grain::new(optics.grain);
    // A log-normal factor with mean 1 and standard deviation `speckle`.
    let s = (1.0 + optics.speckle * optics.speckle).ln().sqrt() as f32;
    let sub = |x: i64, y: i64| clean.laser[y.clamp(0, SH as i64 - 1) as usize * SW + x.clamp(0, SW as i64 - 1) as usize];
    out.par_chunks_mut(WIDTH).enumerate().for_each(|(y, out)| {
        for (x, out) in out.iter_mut().enumerate() {
            let mut grey = clean.grey[y * WIDTH + x];
            if s > 0.0 {
                for j in 0..SUB {
                    for i in 0..SUB {
                        let (px, py) = (x * SUB + i, y * SUB + j);
                        let l = clean.laser[py * SW + px];
                        if l < 0.05 {
                            continue;
                        }
                        let (qx, qy) = (px as i64, py as i64);
                        // Across the line is where the light changes fastest.
                        let (gx, gy) = (sub(qx + 2, qy) - sub(qx - 2, qy), sub(qx, qy + 2) - sub(qx, qy - 2));
                        let turn = (gy.atan2(gx) / std::f32::consts::PI * TURNS as f32).round().rem_euclid(TURNS as f32) as usize % TURNS;
                        let g = grain.at(speckle_seed, turn, px, py);
                        grey += l * ((s * g - 0.5 * s * s).exp() - 1.0) / (SUB * SUB) as f32;
                    }
                }
            }
            let grey = grey as f64;
            let var = optics.noise[0] + optics.noise[1] * grey.max(0.0);
            let noise = if var > 0.0 { var.sqrt() * scancraft_synth::rng::Rng::for_parts(&[noise_seed, y as u64, x as u64]).gauss() } else { 0.0 };
            *out = (BLACK + grey + noise).round().clamp(0.0, 255.0) as u8;
        }
    });
}

/// Draws the images before speckle and noise: the costly part, the same for every frame of a
/// still scene.
pub fn draw(rig: &SimRig, scene: &Scene, sheets: &[Sheet], optics: &Optics, fill: f64) -> [Clean; 2] {
    let p = Painter { rig, scene, sheets, optics, fill };
    [p.paint(0), p.paint(1)]
}

/// The frame buffer of images drawn by [`draw`].
pub fn finish(clean: &[Clean; 2], optics: &Optics, exposure: &Exposure) -> Vec<u8> {
    let mut buffer = vec![0u8; 2 * WIDTH * HEIGHT];
    let shot = match exposure.shot {
        Shot::Cross(s) => s as u64,
        Shot::Single => 2,
    };
    for (side, out) in buffer.chunks_mut(WIDTH * HEIGHT).enumerate() {
        let speckle = mix(&[exposure.scene_seed, shot, side as u64, 1]);
        let noise = mix(&[exposure.frame_seed, shot, side as u64, 2]);
        expose(&clean[side], optics, speckle, noise, out);
    }
    buffer
}

/// The frame as the driver hands it to the depth source: the buffer goes through the driver's own
/// plane splitter and the laser mode's stream.
pub fn sensor_frame(rig: &SimRig, shot: Shot, buffer: &[u8], index: u64) -> SensorFrame {
    let light = match shot {
        Shot::Cross(_) => LightSource::CrossLines,
        Shot::Single => LightSource::SingleLine,
    };
    let decoded = decode_planes(FrameLayout::JpegIrPair, WIDTH, HEIGHT, buffer).expect("a full buffer");
    let mut stream = LaserLines::new(light, ObjectType::General, &rig.calibration, None).expect("a blue calibration");
    stream.to_sensor_frame(decoded, index).expect("a laser frame")
}

pub fn pattern_of(shot: Shot) -> Pattern {
    match shot {
        Shot::Cross(_) => Pattern::Cross,
        Shot::Single => Pattern::Single,
    }
}
