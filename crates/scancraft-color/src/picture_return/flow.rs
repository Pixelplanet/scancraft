//! Inverse compositional Lucas–Kanade. Image coordinates refer to pixel centres.
//! Compute the reference gradients once per level, then translate the other patch.
use crate::image_ops::{downsample2, Gray};
use glam::Vec2;

const SIDE: usize = 9;
const N: usize = SIDE * SIDE;
const ITERATIONS: usize = 14;
const STOP_PX: f32 = 0.01;
const MAX_ERROR: f32 = 10.;
const ROUND_TRIP_PX: f32 = 0.85 / 2.;

pub(super) struct Pyramid<'a> {
    base: &'a Gray,
    half: Gray,
    quarter: Gray,
}
impl<'a> Pyramid<'a> {
    pub fn new(base: &'a Gray) -> Self {
        let half = downsample2(base);
        let quarter = downsample2(&half);
        Self {
            base,
            half,
            quarter,
        }
    }

    fn track(&self, other: &Self, p: Vec2) -> Option<(Vec2, f32)> {
        let mut delta = Vec2::ZERO;
        let mut error = 0.;
        for (a, b, scale) in [
            (&self.quarter, &other.quarter, 4.),
            (&self.half, &other.half, 2.),
            (self.base, other.base, 1.),
        ] {
            let at = (p + 0.5) / scale - 0.5;
            let patch = Patch::new(a, at)?;
            delta *= 2.;
            for _ in 0..ITERATIONS {
                let step = patch.step(b, at + delta)?;
                delta += step;
                if step.length_squared() < STOP_PX * STOP_PX {
                    break;
                }
            }
            if scale == 1. {
                let mut sum = 0.;
                sample::<SIDE>(b, at + delta, |i, v| sum += (v - patch.value[i]).abs())?;
                error = sum / N as f32;
            }
        }
        Some((p + delta, error))
    }

    pub fn link(&self, other: &Self, p: Vec2) -> Option<Vec2> {
        let (q, error) = self.track(other, p)?;
        if error >= MAX_ERROR {
            return None;
        }
        let (back, _) = other.track(self, q)?;
        (back.distance(p) < ROUND_TRIP_PX).then_some(q)
    }
}

#[inline]
fn sample<const S: usize>(img: &Gray, p: Vec2, mut f: impl FnMut(usize, f32)) -> Option<()> {
    let a = p - (S / 2) as f32;
    if !(a.x >= 0. && a.y >= 0. && a.x < (img.width - S) as f32 && a.y < (img.height - S) as f32) {
        return None;
    }
    let (x, y) = (a.x as usize, a.y as usize);
    let b = a - a.floor();
    for row in 0..S {
        let start = (y + row) * img.width + x;
        let top = &img.data[start..start + S + 1];
        let bottom = &img.data[start + img.width..start + img.width + S + 1];
        for i in 0..S {
            let u = (1. - b.x) * top[i] as f32 + b.x * top[i + 1] as f32;
            let v = (1. - b.x) * bottom[i] as f32 + b.x * bottom[i + 1] as f32;
            f(row * S + i, (1. - b.y) * u + b.y * v);
        }
    }
    Some(())
}

struct Patch {
    value: [f32; N],
    gradient: [Vec2; N],
    inverse: glam::Mat2,
}

impl Patch {
    fn new(img: &Gray, at: Vec2) -> Option<Self> {
        const D: usize = SIDE + 2;
        let mut data = [0.; D * D];
        sample::<D>(img, at, |i, v| data[i] = v)?;
        let mut value = [0.; N];
        let mut gradient = [Vec2::ZERO; N];
        let mut h = glam::Mat2::ZERO;
        for i in 0..N {
            let j = (1 + i / SIDE) * D + 1 + i % SIDE;
            let g = Vec2::new(data[j + 1] - data[j - 1], data[j + D] - data[j - D]) * 0.5;
            h.x_axis += g * g.x;
            h.y_axis += g * g.y;
            gradient[i] = g;
            value[i] = data[j];
        }
        if h.determinant() <= (h.x_axis.x + h.y_axis.y) * N as f32 {
            return None;
        }
        Some(Self {
            value,
            gradient,
            inverse: h.inverse(),
        })
    }

    fn step(&self, img: &Gray, at: Vec2) -> Option<Vec2> {
        let mut g = Vec2::ZERO;
        sample::<SIDE>(img, at, |i, v| g += self.gradient[i] * (self.value[i] - v))?;
        Some(self.inverse * g)
    }
}
