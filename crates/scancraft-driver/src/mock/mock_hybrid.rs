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
            if let (Some(data), Some(hit)) = (&mut depth_data, hit) {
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
