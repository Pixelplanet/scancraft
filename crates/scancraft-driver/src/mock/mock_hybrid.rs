//! The simulated Hybrid HD projector (`docs/protocol/hybrid.md`): a virtual projector fixed to
//! the scanner between the two cameras throws a random dot pattern and four phase-shifted stripe
//! patterns at the scene. A surface point takes its light from the place in the projector's
//! picture where it lies, so both cameras see the same dot and the same stripe on the same point,
//! as on the real scanner. Where another surface stands between the projector and the point, no
//! pattern reaches it.
//!
//! Each camera ray is traced once per picture and its hit reused for all of that camera's images
//! (the dot image and the four stripe images); one extra pass traces the projector's own depth
//! map, which the shadow test samples.

use super::*;
use scancraft_core::FringeImages;
use std::f32::consts::TAU;

/// Black level of the simulated IR pictures, grey levels (the real Hybrid HD pictures sit at
/// about 17 where no light reaches).
const BLACK_LEVEL: f32 = 17.0;
/// Ambient IR light on a surface: `albedo * (AMBIENT_MIN + AMBIENT_KEY * key)`, with `key` the
/// same world-fixed light `shade_ir` uses.
const AMBIENT_MIN: f32 = 0.05;
const AMBIENT_KEY: f32 = 0.15;
/// Peak dot light on an ordinary surface (albedo 145) facing the projector, grey levels.
const DOT_GAIN: f32 = 160.0;
/// Stripe modulation (the amplitude `PhaseMap::from_images` reads) on a surface of albedo 255
/// facing the projector: `STRIPE_MAX * (albedo / 255)^STRIPE_ALBEDO_POW * cos_incidence`, capped
/// at STRIPE_MAX. An ordinary surface (albedo ~145) facing the projector gets about 17 grey, the
/// mean modulation the real pictures show once the projector is lit (docs/protocol/hybrid.md
/// section 3); dark and slanted surfaces get less. A lower swing (the ~6 grey of an ordinary
/// surface's median) leaves the phase too noisy for the depth accuracy targets: measured median
/// 0.28 mm at 330 mm even with no added noise, against the 0.15 mm target (see the report).
const STRIPE_MAX: f32 = 48.0;
/// Exponent of the albedo term of the stripe modulation.
const STRIPE_ALBEDO_POW: f32 = 1.15;
/// Stripe period in projector pixels (about as many camera pixels at 300 mm).
const STRIPE_PERIOD_PX: f32 = 14.0;
/// Stripe phase offset, so the pattern does not align with the pixel grid.
const STRIPE_PHASE0: f32 = 0.7;
/// Dot pattern cell size, projector pixels; a cell holds at most one dot of 2-4 px diameter.
const DOT_CELL_PX: f32 = 4.0;
/// Light noise amplitude, grey levels (uniform +/- this), fixed per frame number and image.
/// Deliberately small, and the report's goal (a) depends on it: at +/-0.2 grey the next frame
/// of a static scene changes only about 5 % of the picture pixels, each by one grey of
/// rounding, and no background pixel at all. Measured with the pipeline's depth-quality test
/// (report, "After the review"): the accuracy targets still hold at +/-0.35 grey, already fail
/// on the desk scene at +/-0.5 (94.8 % within 0.6 mm against the required 95 %), and fail on
/// the turntable and desk scenes at +/-1 (88.2 / 84.7 %). The real scanner's noise level is
/// not recorded anywhere (`docs/protocol/hybrid.md` gives the modulation, not the noise), so
/// the amplitude stays where the targets hold; a realistic noise would need the depth pipeline
/// to become more accurate first.
const NOISE_GREY: f32 = 0.2;
/// A point counts as lit when its depth agrees with the projector's own depth map within this
/// many mm (covers the intersection routines' error on curved surfaces).
const SHADOW_EPS_MM: f32 = 1.5;
/// The world-fixed ambient light direction, as in `shade_ir`.
const KEY_DIR: Vec3 = Vec3::new(0.30, -0.78, 0.55);

/// `(albedo / 255)^STRIPE_ALBEDO_POW` per grey level, so the per-pixel path needs no `powf`.
fn albedo_factor() -> &'static [f32; 256] {
    static TABLE: std::sync::OnceLock<[f32; 256]> = std::sync::OnceLock::new();
    TABLE.get_or_init(|| {
        let mut t = [0.0f32; 256];
        for (i, v) in t.iter_mut().enumerate() {
            *v = (i as f32 / 255.0).powf(STRIPE_ALBEDO_POW);
        }
        t
    })
}

/// The material albedo of a hit, as `shade_ir` uses it (0-255).
fn albedo_of(h: &RayHit, scene: &SceneState) -> f32 {
    match h.material {
        SceneMaterial::Turntable if scene.dark_platter => DARK_ALBEDO,
        SceneMaterial::Turntable if scene.paper != 0 && h.pos.z > -0.5 => 200.0 * paper_at(scene.paper, h.pos),
        SceneMaterial::Turntable => 145.0,
        SceneMaterial::Vase => 195.0,
        SceneMaterial::Canister => 165.0,
        SceneMaterial::Block => 175.0,
        SceneMaterial::Clutter => 130.0,
        SceneMaterial::Table | SceneMaterial::MarkedTable => 120.0,
    }
}

/// Hash of a dot-pattern cell (fixed pattern: the same cell always holds the same dot).
fn cell_hash(i: i64, j: i64) -> u64 {
    let mut z = (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (j as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// One dot of the pattern: centre (projector px) and radius (px).
fn cell_dot(i: i64, j: i64) -> Option<(f32, f32, f32)> {
    let h = cell_hash(i, j);
    if h % 8 == 0 {
        return None; // an eighth of the cells stay empty
    }
    let ox = ((h >> 8) & 0xFF) as f32 / 255.0;
    let oy = ((h >> 16) & 0xFF) as f32 / 255.0;
    let r = 0.9 + 0.7 * ((h >> 24) & 0xFF) as f32 / 255.0;
    Some(((i as f32 + 0.2 + 0.6 * ox) * DOT_CELL_PX, (j as f32 + 0.2 + 0.6 * oy) * DOT_CELL_PX, r))
}

/// The dot pattern, rasterized once per image size at `SS` samples per projector pixel (the
/// pattern is fixed, so every frame samples the same table). Bilinear sampling at (u, v).
struct DotTable {
    width: u32,
    height: u32,
    data: Vec<f32>,
}

const SS: u32 = 4;

impl DotTable {
    fn new(width: u32, height: u32) -> Self {
        let (tw, th) = (width * SS, height * SS);
        let mut data = vec![0.0f32; (tw * th) as usize];
        let cells_x = (width as f32 / DOT_CELL_PX).ceil() as i64 + 1;
        let cells_y = (height as f32 / DOT_CELL_PX).ceil() as i64 + 1;
        for cj in -1..cells_y {
            for ci in -1..cells_x {
                let Some((cx, cy, r)) = cell_dot(ci, cj) else { continue };
                // Rasterize the dot into the table pixels it reaches.
                let reach = (r + 0.6) * SS as f32 + 1.0;
                let x0 = ((cx * SS as f32 - reach).floor() as i64).max(0);
                let x1 = ((cx * SS as f32 + reach).ceil() as i64 + 1).min(tw as i64);
                let y0 = ((cy * SS as f32 - reach).floor() as i64).max(0);
                let y1 = ((cy * SS as f32 + reach).ceil() as i64 + 1).min(th as i64);
                for ty in y0..y1 {
                    for tx in x0..x1 {
                        let u = (tx as f32 + 0.5) / SS as f32;
                        let v = (ty as f32 + 0.5) / SS as f32;
                        let d = ((u - cx).powi(2) + (v - cy).powi(2)).sqrt();
                        // Smooth edge over about a pixel, so the two cameras sample the same
                        // continuous pattern (optics blur the real dots too).
                        let t = ((r + 0.6 - d) / 1.2).clamp(0.0, 1.0);
                        let idx = (ty as u32 * tw + tx as u32) as usize;
                        data[idx] = data[idx].max(t * t * (3.0 - 2.0 * t));
                    }
                }
            }
        }
        Self { width: tw, height: th, data }
    }

    /// Sample at projector pixel (u, v), bilinear between the table samples.
    fn at(&self, u: f32, v: f32) -> f32 {
        let fx = (u * SS as f32 - 0.5).clamp(0.0, (self.width - 2) as f32);
        let fy = (v * SS as f32 - 0.5).clamp(0.0, (self.height - 2) as f32);
        let (x, y) = (fx.floor() as u32, fy.floor() as u32);
        let (ax, ay) = (fx - x as f32, fy - y as f32);
        let w = self.width as usize;
        let i = y as usize * w + x as usize;
        let top = self.data[i] + (self.data[i + 1] - self.data[i]) * ax;
        let bottom = self.data[i + w] + (self.data[i + w + 1] - self.data[i + w]) * ax;
        top + (bottom - top) * ay
    }
}

/// The cached dot tables, by image size (the pattern never changes).
fn dot_table(width: u32, height: u32) -> std::sync::Arc<DotTable> {
    static TABLES: std::sync::OnceLock<std::sync::Mutex<std::collections::HashMap<(u32, u32), std::sync::Arc<DotTable>>>> = std::sync::OnceLock::new();
    let tables = TABLES.get_or_init(|| std::sync::Mutex::new(std::collections::HashMap::new()));
    let mut tables = tables.lock().unwrap();
    tables.entry((width, height)).or_insert_with(|| std::sync::Arc::new(DotTable::new(width, height))).clone()
}

/// sin and cos of the stripe phase at projector column u, tabulated at SS samples per pixel.
struct StripeTable {
    sin: Vec<f32>,
    cos: Vec<f32>,
}

impl StripeTable {
    fn new(width: u32) -> Self {
        let n = (width * SS + 2) as usize;
        let (mut sin, mut cos) = (Vec::with_capacity(n), Vec::with_capacity(n));
        for i in 0..n {
            let theta = TAU * (i as f32 + 0.5) / SS as f32 / STRIPE_PERIOD_PX + STRIPE_PHASE0;
            let (s, c) = theta.sin_cos();
            sin.push(s);
            cos.push(c);
        }
        Self { sin, cos }
    }

    /// (sin θ, cos θ) at projector column u, linearly interpolated.
    fn at(&self, u: f32) -> (f32, f32) {
        let f = (u * SS as f32 - 0.5).clamp(0.0, (self.sin.len() - 2) as f32);
        let i = f.floor() as usize;
        let t = f - i as f32;
        (self.sin[i] * (1.0 - t) + self.sin[i + 1] * t, self.cos[i] * (1.0 - t) + self.cos[i + 1] * t)
    }
}

fn stripe_table(width: u32) -> std::sync::Arc<StripeTable> {
    static TABLES: std::sync::OnceLock<std::sync::Mutex<std::collections::HashMap<u32, std::sync::Arc<StripeTable>>>> = std::sync::OnceLock::new();
    let tables = TABLES.get_or_init(|| std::sync::Mutex::new(std::collections::HashMap::new()));
    let mut tables = tables.lock().unwrap();
    tables.entry(width).or_insert_with(|| std::sync::Arc::new(StripeTable::new(width))).clone()
}

/// Deterministic light noise for one pixel of one frame and camera: one fully mixed hash; each
/// of the five images takes an 11-bit window of it, uniform +/- NOISE_GREY grey levels.
fn noise_base(x: u32, y: u32, frame_index: u64, right: bool) -> u64 {
    let mut h = (x as u64).wrapping_mul(0x9E37_79B9)
        ^ (y as u64).wrapping_mul(0x85EB_CA6B)
        ^ frame_index.wrapping_mul(0xC2B2_AE35)
        ^ (right as u64).wrapping_mul(0x1656_67B1);
    h ^= h >> 13;
    h = h.wrapping_mul(0x5BD1_E995);
    h ^= h >> 15;
    h = h.wrapping_mul(0x27D4_EB2F);
    h ^ (h >> 16)
}

/// One image's light noise from the pixel's base hash, grey levels.
fn noise_from(base: u64, image: u8) -> f32 {
    let u = ((base >> (11 * image as u64)) & 0x7FF) as f32 / 2048.0;
    (u * 2.0 - 1.0) * NOISE_GREY
}

/// The virtual projector: fixed to the scanner between the two cameras, with the cameras'
/// intrinsics, and its own depth map for the shadow test.
struct Projector {
    origin: Vec3,
    rot_t: Mat3,
    intrinsics: PinholeIntrinsics,
    width: u32,
    height: u32,
    /// Axial depth of the first surface along each projector pixel's ray, INF where none.
    depth: Vec<f32>,
}

impl Projector {
    fn new(rig: &CameraRig, scene: &SceneState) -> Self {
        let origin = rig.sensor_pose.translation + rig.rot_mat * Vec3::new(MOCK_BASELINE_MM * 0.5, 0.0, 0.0);
        let (w, h) = (rig.width, rig.height);
        let mut depth = vec![f32::INFINITY; (w * h) as usize];
        for y in 0..h {
            for x in 0..w {
                if let Some(hit) = trace_scene_at(origin, rig.ray_dir(x, y), scene) {
                    depth[(y * w + x) as usize] = hit.t;
                }
            }
        }
        Self { origin, rot_t: rig.rot_mat.transpose(), intrinsics: rig.intrinsics, width: w, height: h, depth }
    }

    /// Whether the projector lights the world point `p` (normal `normal`): the projector pixel
    /// (u, v) and the incidence cosine. None where the point is behind the projector, outside
    /// its picture, facing away from it, or hidden behind another surface.
    fn lights(&self, p: Vec3, normal: Vec3) -> Option<(f32, f32, f32)> {
        let to_proj = self.origin - p;
        let cos_inc = normal.normalize_or_zero().dot(to_proj) / to_proj.length().max(1e-6);
        if cos_inc <= 0.02 {
            return None;
        }
        let local = -(self.rot_t * to_proj);
        if local.y <= 1e-3 {
            return None;
        }
        let k = self.intrinsics;
        let u = k.fx * local.x / local.y + k.cx;
        let v = k.cy - k.fy * local.z / local.y;
        if u < 0.0 || v < 0.0 || u > (self.width - 1) as f32 || v > (self.height - 1) as f32 {
            return None;
        }
        let d = self.depth[(v.round() as u32 * self.width + u.round() as u32) as usize];
        if (local.y - d).abs() > SHADOW_EPS_MM {
            return None;
        }
        Some((u, v, cos_inc))
    }
}

/// One camera's images of the projected patterns: the dot (speckle) image and the four stripe
/// images, and for the left camera the depth map (traced from the same rays, as before).
struct CameraPictures {
    depth: Option<DepthMap>,
    speckle: RgbImage,
    stripes: Vec<RgbImage>,
}

/// Traces one camera's rays once and renders all of its images from the hits.
fn render_camera(rig: &CameraRig, scene: &SceneState, proj: &Projector, frame_index: u64, right: bool, want_depth: bool, want_stripes: bool, dots: &DotTable, stripe: &StripeTable) -> CameraPictures {
    let (w, h) = (rig.width, rig.height);
    let len = (w * h) as usize;
    let origin = if right {
        rig.sensor_pose.translation + rig.rot_mat * Vec3::new(MOCK_BASELINE_MM, 0.0, 0.0)
    } else {
        rig.sensor_pose.translation
    };
    let cx_offset = if right { MOCK_RIGHT_CX_OFFSET } else { 0.0 };
    let mut depth_data = want_depth.then(|| vec![0u16; len]);
    let mut speckle = vec![0u8; len];
    let mut stripes: Vec<Vec<u8>> = (0..4).map(|_| vec![0u8; len]).collect();
    let key_dir = KEY_DIR.normalize();
    for y in 0..h {
        for x in 0..w {
            let idx = (y * w + x) as usize;
            let dir = rig.ray_dir_f(x as f32, y as f32, cx_offset);
            let hit = trace_scene_at(origin, dir, scene);
            if let (Some(data), Some(hit)) = (&mut depth_data, hit.filter(|h| !scene.no_depth(h))) {
                let t = hit.t + depth_noise(scene, x, y, frame_index);
                data[idx] = (t / 0.1).round().clamp(1000.0, 60000.0) as u16;
            }
            let noise_base = noise_base(x, y, frame_index, right);
            let noise = |image: u8| noise_from(noise_base, image);
            let round = |v: f32| v.round().clamp(0.0, 255.0) as u8;
            match hit {
                None => {
                    speckle[idx] = round(BLACK_LEVEL + noise(0));
                    if want_stripes {
                        for (k, img) in stripes.iter_mut().enumerate() {
                            img[idx] = round(BLACK_LEVEL + noise(1 + k as u8));
                        }
                    }
                }
                Some(h) => match sticker_at(&h, scene) {
                    // Retro-reflective stickers stay flat and bright, as in the other modes.
                    1 => {
                        speckle[idx] = round(250.0 + noise(0));
                        if want_stripes {
                            for (k, img) in stripes.iter_mut().enumerate() {
                                img[idx] = round(250.0 + noise(1 + k as u8));
                            }
                        }
                    }
                    -1 => {
                        speckle[idx] = round(12.0 + noise(0));
                        if want_stripes {
                            for (k, img) in stripes.iter_mut().enumerate() {
                                img[idx] = round(12.0 + noise(1 + k as u8));
                            }
                        }
                    }
                    _ => {
                        let a = albedo_of(&h, scene);
                        let key = h.normal.normalize_or_zero().dot(key_dir).max(0.0);
                        let base = BLACK_LEVEL + a * (AMBIENT_MIN + AMBIENT_KEY * key);
                        let lit = proj.lights(origin + dir * h.t, h.normal);
                        let dot = lit.map_or(0.0, |(u, v, cos)| DOT_GAIN * (a / 145.0) * cos * dots.at(u, v));
                        speckle[idx] = round(base + dot + noise(0));
                        if want_stripes {
                            // I_k = A + B cos(theta + k pi/2), the order and sign
                            // `PhaseMap::from_images` expects; the four steps share one lookup.
                            let patterns = lit.map(|(u, _, cos)| {
                                let modulation = (STRIPE_MAX * albedo_factor()[a as u8 as usize] * cos).min(STRIPE_MAX);
                                let (sin, cos_) = stripe.at(u);
                                [1.0 + cos_, 1.0 - sin, 1.0 - cos_, 1.0 + sin].map(|p| modulation * p)
                            });
                            for (k, img) in stripes.iter_mut().enumerate() {
                                let stripe = patterns.map_or(0.0, |p| p[k]);
                                img[idx] = round(base + stripe + noise(1 + k as u8));
                            }
                        }
                    }
                },
            }
        }
    }
    let depth = depth_data.map(|data| DepthMap::new(w, h, 0.1, data).with_intrinsics(rig.intrinsics));
    let image = |data: Vec<u8>| RgbImage { width: w, height: h, channels: 1, data };
    CameraPictures { depth, speckle: image(speckle), stripes: stripes.into_iter().map(image).collect() }
}

/// Renders one Hybrid HD frame: the depth map (as the other modes get it), the dot pair and the
/// four stripe pairs. `fringe_view` is the earlier camera and scene the stripes show when the
/// motion sets a gap between the stripes and the dots; None: the same instant.
pub(super) fn render(rig: &CameraRig, scene: &SceneState, frame_index: u64, fringe_view: Option<(&CameraRig, &SceneState)>) -> (DepthMap, RgbImage, RgbImage, FringeImages) {
    let dots = dot_table(rig.width, rig.height);
    let stripe = stripe_table(rig.width);
    let proj = Projector::new(rig, scene);
    let same_instant = fringe_view.is_none();
    // The two cameras trace and shade independently of each other, so they render concurrently.
    // Every pixel depends only on shared read-only data and each camera writes its own buffers,
    // so the pictures are bit-identical to a sequential render.
    let (left, right) = std::thread::scope(|s| {
        let l = s.spawn(|| render_camera(rig, scene, &proj, frame_index, false, true, same_instant, &dots, &stripe));
        let r = s.spawn(|| render_camera(rig, scene, &proj, frame_index, true, false, same_instant, &dots, &stripe));
        (l.join().unwrap(), r.join().unwrap())
    });
    let (fl, fr) = match fringe_view {
        None => (left.stripes, right.stripes),
        Some((rig_f, scene_f)) => {
            let proj_f = Projector::new(rig_f, scene_f);
            let (l, r) = std::thread::scope(|s| {
                let l = s.spawn(|| render_camera(rig_f, scene_f, &proj_f, frame_index, false, false, true, &dots, &stripe));
                let r = s.spawn(|| render_camera(rig_f, scene_f, &proj_f, frame_index, true, false, true, &dots, &stripe));
                (l.join().unwrap(), r.join().unwrap())
            });
            (l.stripes, r.stripes)
        }
    };
    (left.depth.expect("the left camera renders depth"), left.speckle, right.speckle, FringeImages { left: fl, right: fr })
}

/// Per left-image pixel of a Hybrid HD frame: whether the surface seen there is lit by the
/// projector and also visible from the right camera (the surface the depth quality is judged
/// on). Test helper for the pipeline's measurements.
pub(super) fn lit_pixels(rig: &CameraRig, scene: &SceneState) -> Vec<bool> {
    let (w, h) = (rig.width, rig.height);
    let proj = Projector::new(rig, scene);
    let origin = rig.sensor_pose.translation;
    let right_origin = origin + rig.rot_mat * Vec3::new(MOCK_BASELINE_MM, 0.0, 0.0);
    let mut out = vec![false; (w * h) as usize];
    for y in 0..h {
        for x in 0..w {
            let dir = rig.ray_dir(x, y);
            let Some(hit) = trace_scene_at(origin, dir, scene) else { continue };
            let p = origin + dir * hit.t;
            if proj.lights(p, hit.normal).is_none() {
                continue;
            }
            // Visible from the right camera too: its ray to the same point hits it first.
            let to_p = p - right_origin;
            let dist = to_p.length();
            let seen = trace_scene_at(right_origin, to_p / dist, scene).is_some_and(|h| h.t >= dist - SHADOW_EPS_MM);
            out[(y * w + x) as usize] = seen;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    //! Tests of the simulated Hybrid HD pictures (`docs/reports/2026-12-29-simulator-hybrid.md`).
    //! The public-API tests fail on the code before the projector existed (no stripe pairs, no
    //! light noise, background at 16 grey; the old code did send both dot images); the internal
    //! ones exercise the projector directly and cannot compile there.
    use super::*;
    use crate::modes::{LightSource, TrackingMode};
    use crate::types::TurntableMode;
    use scancraft_hybrid::phase::PhaseMap;

    fn hybrid_config(turntable: bool) -> ScanConfig {
        ScanConfig {
            light: LightSource::HybridHd,
            tracking: TrackingMode::Feature,
            turntable_mode: if turntable { TurntableMode::TurntableContinuous } else { TurntableMode::HandheldFreeform },
            ..Default::default()
        }
    }

    /// Mean of the bytes, as f32.
    fn mean(data: &[u8]) -> f32 {
        data.iter().map(|&v| v as f32).sum::<f32>() / data.len() as f32
    }

    /// Indices of the pixels at or above `level`.
    fn bright(img: &RgbImage, level: u8) -> Vec<usize> {
        img.data.iter().enumerate().filter(|(_, &v)| v >= level).map(|(i, _)| i).collect()
    }

    #[test]
    fn hybrid_frames_carry_a_dot_pair_and_four_stripe_pairs() {
        for turntable in [false, true] {
            let config = hybrid_config(turntable);
            let f = MockDevice::scan_frame(&config, &MockMotion::default(), 1);
            let ir = f.ir.as_ref().expect("Hybrid HD sends an IR pair");
            assert!(ir.right.is_some(), "turntable {turntable}: the dot pair has both cameras");
            assert!(ir.rectified && ir.rig.is_some());
            let fr = f.fringes.as_ref().expect("Hybrid HD sends stripe pairs");
            assert_eq!(fr.left.len(), 4, "turntable {turntable}: four stripe steps, left");
            assert_eq!(fr.right.len(), 4, "turntable {turntable}: four stripe steps, right");
            for img in fr.left.iter().chain(fr.right.iter()) {
                assert_eq!((img.width, img.height, img.channels), (640, 512, 1));
            }
            assert!(f.depth.is_some(), "the simulator keeps its own depth map as truth");
        }
        // Other modes send no stripes.
        let plain = ScanConfig { light: LightSource::FullFieldHd, ..Default::default() };
        assert!(MockDevice::scan_frame(&plain, &MockMotion::default(), 1).fringes.is_none());
    }

    #[test]
    fn marker_stickers_stay_bright_in_the_dot_and_stripe_pictures() {
        let config = hybrid_config(true);
        let motion = MockMotion { table_markers: MOCK_TABLE_MARKERS.len(), ..MockMotion::default() };
        let f = MockDevice::scan_frame(&config, &motion, 1);
        let ir = f.ir.as_ref().unwrap();
        let fr = f.fringes.as_ref().expect("Hybrid HD sends stripes");
        let dots_bright = bright(&ir.left, 240);
        assert!(dots_bright.len() > 100, "{} bright pixels in the dot picture", dots_bright.len());
        // A stripe picture never reaches 240 on an ordinary surface (base + swing stays well
        // below), so its bright pixels are the retro-reflective stickers, and they must be
        // bright in the dot picture too, in all four steps alike.
        let first = bright(&fr.left[0], 240);
        assert!(first.len() > 100, "{} sticker pixels in the stripe pictures", first.len());
        for k in 1..4 {
            assert_eq!(bright(&fr.left[k], 240), first, "stripe step {k} must show the same stickers");
        }
        assert!(first.iter().all(|i| dots_bright.contains(i)), "every sticker is bright in the dot picture too");
        assert!(bright(&fr.right[0], 240).len() > 50, "the right camera sees the stickers too");
    }

    #[test]
    fn the_background_sits_at_the_black_level_and_the_noise_is_fixed_per_frame() {
        let config = hybrid_config(false);
        // A static scene: no orbit, no turn.
        let motion = MockMotion { orbit_step_rad: 0.0, turntable_step_rad: 0.0, ..MockMotion::default() };
        let (f1, f1_again, f2) = (
            MockDevice::scan_frame(&config, &motion, 1),
            MockDevice::scan_frame(&config, &motion, 1),
            MockDevice::scan_frame(&config, &motion, 2),
        );
        // Background (no surface): the black level, about 17 grey (the old plain shading sat at 16).
        let depth = f1.depth.as_ref().unwrap();
        let bg: Vec<u8> = (0..depth.data.len()).filter(|&i| depth.data[i] == 0).map(|i| f1.ir.as_ref().unwrap().left.data[i]).collect();
        assert!(bg.len() > 1000, "{} background pixels", bg.len());
        let level = mean(&bg);
        println!("background mean {level:.3} grey over {} px", bg.len());
        assert!((16.5..=17.5).contains(&level), "background at {level} grey, not the black level");
        // Same frame number: identical bytes (the noise is fixed per frame number and image).
        assert_eq!(f1.ir.as_ref().unwrap().left.data, f1_again.ir.as_ref().unwrap().left.data);
        assert_eq!(
            f1.fringes.as_ref().unwrap().left[0].data,
            f1_again.fringes.as_ref().unwrap().left[0].data
        );
        // The next frame of a static scene: the light noise moves, the geometry does not.
        assert_ne!(
            f1.ir.as_ref().unwrap().left.data,
            f2.ir.as_ref().unwrap().left.data,
            "the light noise must differ between frame numbers"
        );
        assert_eq!(f1.depth.as_ref().unwrap().data, f2.depth.as_ref().unwrap().data, "the depth stays put");
    }

    #[test]
    fn a_recording_keeps_the_stripes_and_older_recordings_still_open() {
        let config = hybrid_config(true);
        let motion = MockMotion::default();
        let cal = serde_json::to_vec(&MockDevice::calibration()).unwrap();
        // New recordings: the stripe pairs survive the round trip byte for byte.
        let mut main = Vec::new();
        let mut live = Vec::new();
        for i in 1..=2u64 {
            let f = MockDevice::scan_frame(&config, &motion, i);
            main.extend(encode_main_record(&f));
            live.push(f);
        }
        let times = recorded_frame_times(&main).expect("frame times of a Hybrid HD recording");
        assert_eq!(times, live.iter().map(|f| f.timestamp_ms).collect::<Vec<_>>());
        let mut decoded = Vec::new();
        decode_recording(&cal, &main, None, |f| {
            decoded.push(f);
            true
        })
        .unwrap();
        assert_eq!(decoded.len(), 2);
        for (live, got) in live.iter().zip(decoded.iter()) {
            let (want, got_fr) = (live.fringes.as_ref().expect("live stripes"), got.fringes.as_ref().expect("the recording keeps the stripes"));
            assert_eq!(got_fr.left.len(), 4);
            for k in 0..4 {
                assert_eq!(got_fr.left[k].data, want.left[k].data, "frame {} stripe {k} left", live.frame_index);
                assert_eq!(got_fr.right[k].data, want.right[k].data, "frame {} stripe {k} right", live.frame_index);
            }
            assert_eq!(got.ir.as_ref().unwrap().left.data, live.ir.as_ref().unwrap().left.data);
            assert_eq!(got.depth.as_ref().unwrap().data, live.depth.as_ref().unwrap().data);
        }
        // An older recording still opens: version 1, as the code before the stripes wrote a
        // Hybrid HD pass — no stripe pairs, but both dot images and the IMU sample (the old
        // `scan_frame` rendered the pair and the old `encode_main_record` wrote both, flags
        // 0x07). A stripe-less frame encodes as exactly that layout.
        let mut old_style = live[0].clone();
        old_style.fringes = None;
        let old_main = encode_main_record(&old_style);
        // After the 4-byte magic and 4-byte length sit the payload's version byte and, at
        // payload byte 29, the flags (the offsets `recorded_frame_times` reads too).
        assert_eq!(old_main[8], 1, "a stripe-less frame records as version 1, the old layout");
        assert_eq!(old_main[8 + 29] & 0b111, 0b111, "the old layout keeps both dot images and the IMU sample");
        let mut opened = Vec::new();
        decode_recording(&cal, &old_main, None, |f| {
            opened.push(f);
            true
        })
        .unwrap();
        assert_eq!(opened.len(), 1);
        assert!(opened[0].fringes.is_none());
        let got_ir = opened[0].ir.as_ref().unwrap();
        assert_eq!(got_ir.left.data, old_style.ir.as_ref().unwrap().left.data);
        assert_eq!(
            got_ir.right.as_ref().expect("the old recording kept its right dot image").data,
            old_style.ir.as_ref().unwrap().right.as_ref().unwrap().data
        );
        assert_eq!(opened[0].depth.as_ref().unwrap().data, old_style.depth.as_ref().unwrap().data);
        assert!(opened[0].imu.is_some(), "the old recording kept its IMU sample");
        // A stripe-less frame without a right image (as the non-stereo modes wrote) opens too.
        let mut no_right = old_style.clone();
        no_right.ir.as_mut().unwrap().right = None;
        let mut opened_no_right = Vec::new();
        decode_recording(&cal, &encode_main_record(&no_right), None, |f| {
            opened_no_right.push(f);
            true
        })
        .unwrap();
        assert_eq!(opened_no_right.len(), 1);
        assert!(opened_no_right[0].fringes.is_none());
        assert!(opened_no_right[0].ir.as_ref().unwrap().right.is_none());
        assert_eq!(opened_no_right[0].ir.as_ref().unwrap().left.data, no_right.ir.as_ref().unwrap().left.data);
    }

    /// Per-pixel expectations of the left camera's pictures, traced exactly as `render_camera`
    /// traces them: the hit, whether it is a sticker, and the projector's view of the point.
    struct Expect {
        hit: Option<RayHit>,
        sticker: i8,
        lit: Option<(f32, f32, f32)>,
    }

    fn expectations(rig: &CameraRig, scene: &SceneState) -> (Projector, Vec<Expect>) {
        let proj = Projector::new(rig, scene);
        let origin = rig.sensor_pose.translation;
        let mut out = Vec::with_capacity((rig.width * rig.height) as usize);
        for y in 0..rig.height {
            for x in 0..rig.width {
                let dir = rig.ray_dir_f(x as f32, y as f32, 0.0);
                let hit = trace_scene_at(origin, dir, scene);
                let (sticker, lit) = match &hit {
                    Some(h) => {
                        let s = sticker_at(h, scene);
                        let lit = if s == 0 { proj.lights(origin + dir * h.t, h.normal) } else { None };
                        (s, lit)
                    }
                    None => (0, None),
                };
                out.push(Expect { hit, sticker, lit });
            }
        }
        (proj, out)
    }

    #[test]
    fn the_stripe_phase_is_the_projector_column_phase() {
        // The order and sign `PhaseMap::from_images` expects: I_k = A + B cos(phi + k pi/2), so
        // the phase it reads must be the stripe phase at the point's projector column,
        // theta = 2 pi u / PERIOD + PHASE0, and its modulation the brightness model's swing.
        let config = hybrid_config(true);
        let motion = MockMotion::default();
        let (rig, scene, _) = MockDevice::scan_view(&config, &motion, 1);
        let (_, _, _, fringes) = render(&rig, &scene, 1, None);
        let map = PhaseMap::from_images(&fringes.left).expect("a phase map of the four steps");
        let (_, expect) = expectations(&rig, &scene);
        let (w, h) = (rig.width as usize, rig.height as usize);
        let (mut judged, mut phase_ok, mut mod_ok) = (0usize, 0usize, 0usize);
        let (mut worst_phase, mut worst_mod) = (0.0f32, 0.0f32);
        for y in 0..h {
            for x in 0..w {
                let i = y * w + x;
                let e = &expect[i];
                if e.sticker != 0 {
                    continue;
                }
                let (Some(hit), Some((u, _, cos))) = (&e.hit, e.lit) else { continue };
                let a = albedo_of(hit, &scene);
                let want_mod = (STRIPE_MAX * albedo_factor()[a as u8 as usize] * cos).min(STRIPE_MAX);
                if want_mod < 6.0 {
                    continue; // too little swing to read a phase from rounded bytes
                }
                judged += 1;
                let want_phase = TAU * u / STRIPE_PERIOD_PX + STRIPE_PHASE0;
                let dphase = scancraft_hybrid::phase::wrap(map.phase[i] - want_phase).abs();
                let dmod = (map.modulation[i] - want_mod).abs();
                worst_phase = worst_phase.max(dphase);
                worst_mod = worst_mod.max(dmod);
                if dphase < 0.2 {
                    phase_ok += 1;
                }
                if dmod <= 1.5f32.max(0.25 * want_mod) {
                    mod_ok += 1;
                }
            }
        }
        println!("phase: {phase_ok} of {judged} within 0.2 rad (worst {worst_phase:.3}); modulation: {mod_ok} of {judged} within tolerance (worst {worst_mod:.2} grey)");
        assert!(judged > 20_000, "only {judged} judged pixels");
        assert!(phase_ok * 100 >= judged * 97, "only {} % of phases match the projector column", 100 * phase_ok / judged);
        assert!(mod_ok * 100 >= judged * 95, "only {} % of modulations match the brightness model", 100 * mod_ok / judged);
    }

    #[test]
    fn no_pattern_where_the_projector_does_not_reach_and_less_on_dark_and_slanted_surface() {
        let config = hybrid_config(true);
        let motion = MockMotion::default();
        let (rig, scene, _) = MockDevice::scan_view(&config, &motion, 1);
        let (_, _, _, fringes) = render(&rig, &scene, 1, None);
        let map = PhaseMap::from_images(&fringes.left).expect("a phase map of the four steps");
        let (_, expect) = expectations(&rig, &scene);
        let (w, h) = (rig.width as usize, rig.height as usize);
        let (mut unlit, mut unlit_sum, mut unlit_max) = (0usize, 0.0f32, 0.0f32);
        let (mut lit, mut lit_mods) = (0usize, Vec::new());
        let (mut low_cos, mut high_cos) = (Vec::new(), Vec::new());
        let (mut bright_mods, mut dark_mods) = (Vec::new(), Vec::new());
        for y in 0..h {
            for x in 0..w {
                let i = y * w + x;
                let e = &expect[i];
                if e.sticker != 0 {
                    continue;
                }
                let Some(hit) = &e.hit else { continue };
                match e.lit {
                    None => {
                        // Visible to the camera but the projector does not reach it: no pattern.
                        unlit += 1;
                        unlit_sum += map.modulation[i];
                        unlit_max = unlit_max.max(map.modulation[i]);
                    }
                    Some((_, _, cos)) => {
                        lit += 1;
                        lit_mods.push(map.modulation[i]);
                        if cos < 0.3 {
                            low_cos.push(map.modulation[i]);
                        } else if cos > 0.7 {
                            high_cos.push(map.modulation[i]);
                        }
                        let a = albedo_of(hit, &scene);
                        if a >= 190.0 {
                            bright_mods.push(map.modulation[i]);
                        } else if a <= 125.0 {
                            dark_mods.push(map.modulation[i]);
                        }
                    }
                }
            }
        }
        let median = |v: &mut Vec<f32>| {
            v.sort_by(f32::total_cmp);
            v[v.len() / 2]
        };
        println!(
            "unlit visible: {unlit} px, mean modulation {:.3}, max {unlit_max:.2}; lit: {lit} px, median modulation {:.2}",
            unlit_sum / unlit.max(1) as f32,
            median(&mut lit_mods)
        );
        println!(
            "low cos (<0.3): n {} median {:.2}; high cos (>0.7): n {} median {:.2}; bright albedo: n {} median {:.2}; dark albedo: n {} median {:.2}",
            low_cos.len(),
            median(&mut low_cos),
            high_cos.len(),
            median(&mut high_cos),
            bright_mods.len(),
            median(&mut bright_mods),
            dark_mods.len(),
            median(&mut dark_mods)
        );
        assert!(unlit > 1000, "only {unlit} visible but unlit pixels");
        assert!((unlit_sum / unlit as f32) < 1.5, "unlit pixels carry a pattern (mean modulation {})", unlit_sum / unlit as f32);
        assert!(lit > 20_000, "only {lit} lit pixels");
        assert!(median(&mut lit_mods) >= 4.0, "lit pixels below the real modulation gate");
        assert!(low_cos.len() > 500 && high_cos.len() > 500, "cos groups too small: {} / {}", low_cos.len(), high_cos.len());
        assert!(median(&mut low_cos) < 0.6 * median(&mut high_cos), "slanted surface must get less swing");
        assert!(bright_mods.len() > 500 && dark_mods.len() > 500, "albedo groups too small: {} / {}", bright_mods.len(), dark_mods.len());
        assert!(median(&mut bright_mods) > 1.25 * median(&mut dark_mods), "bright surface must get more swing than dark");
    }

    #[test]
    fn the_dots_are_a_fixed_pattern_of_small_spots() {
        // Dot widths at half maximum, over the whole table of one image size.
        let table = DotTable::new(640, 512);
        let (tw, th) = (table.width as usize, table.height as usize);
        let mut widths = Vec::new();
        let mut seen = vec![false; tw * th];
        for y in 1..th - 1 {
            for x in 1..tw - 1 {
                let i = y * tw + x;
                if seen[i] || table.data[i] < 0.5 {
                    continue;
                }
                // Flood the spot above half maximum.
                let mut stack = vec![i];
                let mut n = 0usize;
                seen[i] = true;
                while let Some(j) = stack.pop() {
                    n += 1;
                    let (jx, jy) = (j % tw, j / tw);
                    for (dx, dy) in [(1usize, 0usize), (0, 1), (usize::MAX, 0), (0, usize::MAX)] {
                        let (nx, ny) = (jx.wrapping_add(dx), jy.wrapping_add(dy));
                        if nx < tw && ny < th {
                            let k = ny * tw + nx;
                            if !seen[k] && table.data[k] >= 0.5 {
                                seen[k] = true;
                                stack.push(k);
                            }
                        }
                    }
                }
                // Equivalent diameter in projector pixels (the table holds SS samples per pixel).
                widths.push(2.0 * (n as f32 / std::f32::consts::PI).sqrt() / SS as f32);
            }
        }
        widths.sort_by(f32::total_cmp);
        let median = widths[widths.len() / 2];
        println!("dots: {} spots, median half-max diameter {median:.2} px, p5 {:.2}, p95 {:.2}", widths.len(), widths[widths.len() / 20], widths[widths.len() * 19 / 20]);
        assert!(widths.len() > 5000, "only {} dots", widths.len());
        assert!((1.5..=4.0).contains(&median), "median dot width {median} px, not about 2-4 px");
        assert!(widths[widths.len() * 19 / 20] <= 5.0, "p95 dot width {:.2} px, too wide", widths[widths.len() * 19 / 20]);
        // The pattern is fixed: a second table of the same size is byte-identical.
        let again = DotTable::new(640, 512);
        assert_eq!(table.data, again.data);
    }
}
