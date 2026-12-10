//! Synthetic frames for testing and measuring the recording compression: what a POP 4 laser
//! frame looks like to a byte compressor (a YUY2 1280x1024 image, 2.6 MB, almost black with
//! a few thin bright laser lines, marker dots and sensor noise), plus the two cases around it.
//!
//! This is a model, not a capture: the noise levels are the unknown that decides the ratio, so
//! [`FrameKind::Laser`] takes it as a parameter and the measurements report several. The records
//! are deterministic for a seed.

/// Image size of the POP 4's laser stream.
pub const WIDTH: usize = 1280;
pub const HEIGHT: usize = 1024;
/// Bytes of one YUY2 frame.
pub const FRAME_BYTES: usize = WIDTH * HEIGHT * 2;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FrameKind {
    /// Dark frame: black level 10 with Gaussian sensor noise of `sigma` grey levels, 2 to 6
    /// laser lines (Gaussian profile 1 to 3 px wide, slightly wavy, peak 150-255) and 3 to 8
    /// marker dots (r 3-7 px), chroma 128.
    Laser { sigma: f32 },
    /// Uniformly random bytes: the worst case, incompressible.
    AllNoise,
    /// A bright, textured full-field-like image (smooth pattern plus noise of 6 levels).
    Bright,
}

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    /// Uniform in [0, 1).
    fn f(&mut self) -> f32 {
        (self.next() >> 40) as f32 / (1u64 << 24) as f32
    }
    /// Approximately standard normal (sum of four uniforms).
    fn g(&mut self) -> f32 {
        (self.f() + self.f() + self.f() + self.f() - 2.0) * 1.732
    }
}

/// One frame of `kind`; the same `seed` gives the same bytes.
pub fn frame(kind: FrameKind, seed: u64) -> Vec<u8> {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    match kind {
        FrameKind::AllNoise => (0..FRAME_BYTES).map(|_| (rng.next() >> 33) as u8).collect(),
        FrameKind::Bright => {
            let mut y = vec![0f32; WIDTH * HEIGHT];
            for row in 0..HEIGHT {
                for x in 0..WIDTH {
                    y[row * WIDTH + x] = 90.0 + 60.0 * ((x as f32 / 200.0).sin() * (row as f32 / 150.0).cos()) + 6.0 * rng.g();
                }
            }
            yuy2(&y, 2.0, &mut rng)
        }
        FrameKind::Laser { sigma } => {
            let mut y = vec![0f32; WIDTH * HEIGHT];
            for p in y.iter_mut() {
                *p = 10.0 + sigma * rng.g();
            }
            for _ in 0..2 + rng.next() % 5 {
                let x0 = rng.f() * WIDTH as f32;
                let slope = (rng.f() - 0.5) * 0.6;
                let peak = 150.0 + rng.f() * 105.0;
                let width = 1.0 + rng.f() * 2.0;
                for row in 0..HEIGHT {
                    let cx = x0 + slope * row as f32 + 20.0 * (row as f32 / 90.0).sin();
                    let (lo, hi) = ((cx - 6.0).max(0.0) as usize, ((cx + 6.0) as usize).min(WIDTH - 1));
                    for x in lo..=hi.max(lo) {
                        let d = (x as f32 - cx) / width;
                        y[row * WIDTH + x] += peak * (-0.5 * d * d).exp() * (0.8 + 0.4 * rng.f());
                    }
                }
            }
            for _ in 0..3 + rng.next() % 6 {
                let (cx, cy, radius) = (rng.f() * WIDTH as f32, rng.f() * HEIGHT as f32, 3.0 + rng.f() * 4.0);
                for row in (cy - radius - 2.0).max(0.0) as usize..((cy + radius + 2.0) as usize).min(HEIGHT) {
                    for x in (cx - radius - 2.0).max(0.0) as usize..((cx + radius + 2.0) as usize).min(WIDTH) {
                        let d = ((x as f32 - cx).powi(2) + (row as f32 - cy).powi(2)).sqrt();
                        if d < radius {
                            y[row * WIDTH + x] += 200.0;
                        } else if d < radius + 1.5 {
                            y[row * WIDTH + x] += 80.0;
                        }
                    }
                }
            }
            yuy2(&y, 0.0, &mut rng)
        }
    }
}

/// Packs luma into YUY2 (`Y0 U Y1 V`) with chroma 128 plus noise of `chroma_sigma`.
fn yuy2(y: &[f32], chroma_sigma: f32, rng: &mut Rng) -> Vec<u8> {
    let mut out = vec![0u8; FRAME_BYTES];
    let q = |v: f32| v.round().clamp(0.0, 255.0) as u8;
    for i in 0..y.len() / 2 {
        out[4 * i] = q(y[2 * i]);
        out[4 * i + 1] = q(128.0 + chroma_sigma * rng.g());
        out[4 * i + 2] = q(y[2 * i + 1]);
        out[4 * i + 3] = q(128.0 + chroma_sigma * rng.g());
    }
    out
}

/// A small record for tests: `len` bytes of a repeating pattern with noise, compressible.
pub fn small_record(len: usize, seed: u64) -> Vec<u8> {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    (0..len).map(|i| if rng.next().is_multiple_of(16) { (rng.next() >> 33) as u8 } else { (i % 7) as u8 }).collect()
}
