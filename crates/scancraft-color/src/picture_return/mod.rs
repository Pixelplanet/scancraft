//! Lost-only search. A view votes with measured world points, a query with image
//! coordinates alone. In particular the pose fit never needs query depth.
mod flow;

use crate::{
    features::ranked_corners,
    tracker::{refine_pnp, reprojection, Corr},
    FeatureConfig, Gray,
};
use flow::Pyramid;
use glam::{Vec2, Vec3};
use scancraft_core::{ColorCamera, ColorFrame, RgbImage, Transform};
use scancraft_slam::{PictureView, ViewCorner, VIEW_SIZE};
use std::collections::VecDeque;
use std::sync::Arc;

// Flow at half the prototype resolution. All pixel distances below are in
// this grid, including the original 3 and 35 px gates at 1280 x 1024.
const W: usize = VIEW_SIZE.0;
const H: usize = VIEW_SIZE.1;
const MAX_CORNERS: usize = 1200;
const MAX_QUERY: usize = 180;
const BEST: f32 = 0.70;
const NEIGHBOUR: f32 = 0.60;
const VIEW_DEG: f32 = 4.;
const VIEW_MM: f32 = 25.;
const POOL: usize = 5;
const MIN_VIEWS: usize = 2;
const RIVAL_MARGIN: f32 = 0.012;
/// Another side: so far from the best picture's place that print and part may repeat there. What is
/// nearer, but no neighbouring view, is the same side seen a little differently, or the next copy
/// of a fine pattern.
const RIVAL_DEG: f32 = 12.;
const RIVAL_MM: f32 = 75.;
/// How many other sides that look like the picture are tried, and views of each.
const RIVALS: usize = 3;
const RIVAL_POOL: usize = 3;
/// So many places between the best one and other sides are tried as well.
const BESIDE: usize = 4;
/// Another side is as good an explanation only if it fits all over the picture: this share of the
/// answer's corners has one of its own within so many pixels. Copies of a print reach 0.94 to 1;
/// the evenly placed stickers of a turntable, half a turn on, 0.81 at most.
const SAME_PICTURE: f32 = 0.88;
const SAME_PLACE_PX: f32 = 12.;
const MOTION_PX: f32 = 0.9 / 2.;
const ASSOCIATION_PX: f32 = 2. / 2.;
const MIN_PAIRS: usize = 20;
const ITERATIONS: usize = 120;
const REPROJECTION_PX: f32 = 3. / 4.;
const SPREAD_PX: f32 = 35. / 4.;
const FIT_DEG: f32 = 2.5;
const FIT_MM: f32 = 12.;
const BASELINE_MS: u64 = 240;
const EXPIRE_MS: u64 = 400;

struct Query {
    time: u64,
    image: Gray,
}

/// The stored views of a pass that can be searched now, each with the present pose of its frame
/// ([`scancraft_slam::Tracker::placed_views`]). The search holds no place of its own.
pub type PlacedViews = [(Arc<PictureView>, Transform)];

/// A kept picture stays within this many bytes, corners included (8 MB for 250 views).
const VIEW_BYTES: usize = 32_000;
/// Decoded pictures held from one lost frame to the next.
const GREY_CACHE: usize = 32;

/// The live search's own state. The views are the pass's, kept by its tracker.
#[derive(Default)]
pub struct PictureSearch {
    recent: VecDeque<Query>,
    greys: VecDeque<(Arc<PictureView>, Arc<Gray>)>,
    ambiguous: bool,
}

/// The view of a stored frame: its picture, and full-resolution pixels paired with their measured
/// points in the scanner's frame (the live tracker has already done the expensive registration).
/// `None` if there is too little to place anything by. Cheap: [`finish`] does the rest.
pub fn measured_view(frame: u64, img: &RgbImage, measured: impl Iterator<Item = (Vec2, Vec3)>) -> Option<PictureView> {
    if img.width == 0 || img.height == 0 {
        return None;
    }
    let s = scale(img);
    let corners: Box<[_]> = measured
        .filter(|(p, x)| p.is_finite() && p.min_element() >= 0. && p.x < img.width as f32 && p.y < img.height as f32 && x.is_finite())
        .filter_map(|(p, x)| ViewCorner::new((p + 0.5) * s - 0.5, x))
        .take(MAX_CORNERS)
        .collect();
    (corners.len() >= MIN_PAIRS).then(|| PictureView {
        frame,
        corners,
        grey: std::sync::Mutex::new(small(img).data),
        ..Default::default()
    })
}

fn lock<T>(m: &std::sync::Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

fn encode(grey: &[u8], corners: usize) -> Vec<u8> {
    let limit = VIEW_BYTES.saturating_sub(64 + corners * 10);
    let mut out = Vec::new();
    for quality in [85, 70, 55, 40, 25, 12, 5] {
        out.clear();
        let mut encoder = image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, quality);
        if encoder.encode(grey, W as u32, H as u32, image::ExtendedColorType::L8).is_err() {
            out.clear();
            break;
        }
        if out.len() <= limit {
            break;
        }
    }
    out
}

/// The picture as it is kept and saved.
pub fn encoded(view: &PictureView) -> &[u8] {
    view.jpeg.get_or_init(|| encode(&std::mem::take(&mut *lock(&view.grey)), view.corners.len()))
}

/// The picture the search works on. It is always the kept one, so that a pass searches the same
/// before and after it was saved. A damaged one is black and matches nothing.
fn decoded(view: &PictureView) -> Gray {
    let mut gray = Gray::new(W, H);
    if let Ok(img) = image::load_from_memory_with_format(encoded(view), image::ImageFormat::Jpeg) {
        let img = img.into_luma8();
        if img.dimensions() == (W as u32, H as u32) {
            gray.data = img.into_raw();
        }
    }
    gray
}

fn thumb_of(view: &PictureView) -> Arc<[f32]> {
    lock(&view.thumb).get_or_insert_with(|| thumbnail(&decoded(view)).into()).clone()
}

/// Encodes the picture and works out what the sweep compares, ahead of the first lost frame.
pub fn finish(view: &PictureView) {
    thumb_of(view);
}

/// Lets go of what [`finish`] works out. It is made again when the search next needs it.
pub fn release(view: &PictureView) {
    *lock(&view.thumb) = None;
}

/// A view made from a texture picture, for a pass that saved none (an older version's, another
/// scanner's): `surface` is what its stored frame measured, in the frame of the scanner as it was
/// when the picture was taken. The picture's corners get their points from it.
pub fn view_of_picture(frame: u64, picture: &crate::RgbKeyframe, surface: impl Iterator<Item = Vec3>) -> Option<PictureView> {
    view_of_image(frame, &crate::decode_jpeg(&picture.jpeg)?, &picture.camera, surface)
}

/// The same from the picture itself. `surface` is in the scanner's frame.
pub fn view_of_image(frame: u64, img: &RgbImage, camera: &ColorCamera, surface: impl Iterator<Item = Vec3>) -> Option<PictureView> {
    if img.width == 0 || img.height == 0 {
        return None;
    }
    let image = small(img);
    let features = detect(&image);
    if features.len() < MIN_PAIRS {
        return None;
    }
    let camera = flow_camera(camera);
    let mut z = vec![f32::INFINITY; W * H];
    for p in surface {
        let Some((uv, d)) = camera.project_sensor(p) else { continue };
        let (x, y) = (uv.x.round() as i32, uv.y.round() as i32);
        if (0..W as i32).contains(&x) && (0..H as i32).contains(&y) {
            let at = &mut z[y as usize * W + x as usize];
            *at = at.min(d);
        }
    }
    let corners: Box<[_]> = features
        .into_iter()
        .filter_map(|(_, x, y)| {
            let uv = Vec2::new(x as f32, y as f32);
            let mut front = f32::INFINITY;
            let mut back = 0f32;
            // The detector leaves a border around all corners. Reject
            // discontinuities and use the measured depth on the ray.
            for row in y - 1..=y + 1 {
                for &d in &z[row * W + x - 1..=row * W + x + 1] {
                    if d.is_finite() {
                        front = front.min(d);
                        back = back.max(d);
                    }
                }
            }
            if !front.is_finite() || back - front > 5. {
                return None;
            }
            let center = z[y * W + x];
            let d = if center.is_finite() { center } else { (front + back) * 0.5 };
            ViewCorner::new(uv, camera.color_to_sensor(camera.unproject_color(uv, d)))
        })
        .take(MAX_CORNERS)
        .collect();
    (corners.len() >= MIN_PAIRS).then(|| PictureView {
        frame,
        corners,
        grey: std::sync::Mutex::new(image.data),
        ..Default::default()
    })
}

/// Whether two places are within the limits for neighbouring views.
pub fn neighbouring(a: Transform, b: Transform) -> bool {
    near(a, b, VIEW_DEG, VIEW_MM)
}

/// Whether the search can ever answer: it needs two views within its limits of each other.
pub fn can_answer(views: &PlacedViews) -> bool {
    views.iter().enumerate().any(|(i, a)| views[i + 1..].iter().any(|b| neighbouring(a.1, b.1)))
}

/// What a fit has to show: from how many views its matches come, and how near the picture it
/// started at the pose stays.
struct Limits {
    views: usize,
    deg: f32,
    mm: f32,
}

/// An answer. Two views that agree, at the place of the best picture.
const ANSWER: Limits = Limits { views: 2, deg: FIT_DEG, mm: FIT_MM };
/// Enough to doubt an answer: how densely another side was seen says nothing about whether it
/// looks the same.
const DOUBT: Limits = Limits { views: 1, deg: 2. * FIT_DEG, mm: 2. * FIT_MM };

/// The picture that is looked for, the one before it, and the corners of the first.
struct Look<'a> {
    now: Pyramid<'a>,
    before: Pyramid<'a>,
    corners: Vec<(f32, usize, usize)>,
}

pub struct Proposal {
    pub pose: Transform,
    time: u64,
    image: Gray,
    camera: ColorCamera,
    inliers: Vec<(Vec2, Vec3)>,
}

fn near(a: Transform, b: Transform, deg: f32, mm: f32) -> bool {
    a.translation.distance(b.translation) <= mm
        && a.rotation.angle_between(b.rotation) <= deg.to_radians()
}

fn scale(img: &RgbImage) -> Vec2 {
    Vec2::new(W as f32 / img.width as f32, H as f32 / img.height as f32)
}

fn small(img: &RgbImage) -> Gray {
    let mut gray = Gray::new(W, H);
    let s = scale(img).recip();
    let channels = img.channels as usize;
    // Four samples around the centre of each output pixel. The usual input
    // sizes are two or four times the flow grid in each direction.
    let columns: [(usize, usize); W] = std::array::from_fn(|x| {
        let at = |offset: f32| ((x as f32 + offset) * s.x) as usize * channels;
        (at(0.25), at(0.75))
    });
    for y in 0..H {
        let y0 = ((y as f32 + 0.25) * s.y) as usize;
        let y1 = ((y as f32 + 0.75) * s.y) as usize;
        let row = |v| &img.data[v * img.width as usize * channels..];
        let (a, b) = (row(y0), row(y1));
        for (x, &(i, j)) in columns.iter().enumerate() {
            let sum =
                |c: usize| a[i + c] as u32 + a[j + c] as u32 + b[i + c] as u32 + b[j + c] as u32;
            gray.data[y * W + x] = if channels == 1 {
                (sum(0) / 4) as u8
            } else {
                ((77 * sum(0) + 150 * sum(1) + 29 * sum(2)) >> 10) as u8
            };
        }
    }
    gray
}

fn thumbnail(gray: &Gray) -> Box<[f32]> {
    use crate::image_ops::downsample2;
    let a = downsample2(&downsample2(gray));
    let mut out: Vec<f32> = a.data.iter().map(|&v| v as f32).collect();
    let mut temp = vec![0.; out.len()];
    // Separable Gaussian, sigma 2 pixels.
    let kernel: [f32; 13] = std::array::from_fn(|i| (-((i as f32 - 6.).powi(2)) / 8.).exp());
    let sum = kernel.iter().sum::<f32>();
    for (w, h) in [(a.width, a.height), (a.height, a.width)] {
        for y in 0..h {
            for x in 0..w {
                let row = &out[y * w..(y + 1) * w];
                temp[x * h + y] = kernel
                    .iter()
                    .enumerate()
                    .map(|(i, k)| row[(x + i).saturating_sub(6).min(w - 1)] * k)
                    .sum::<f32>()
                    / sum;
            }
        }
        std::mem::swap(&mut temp, &mut out);
    }
    for (v, &u) in out.iter_mut().zip(&a.data) {
        *v = u as f32 - *v;
    }
    let norm = out.iter().map(|x| x * x).sum::<f32>().sqrt().max(1e-3);
    for v in &mut out {
        *v /= norm;
    }
    out.into_boxed_slice()
}

fn score(a: &[f32], b: &[f32]) -> f32 {
    // Independent accumulators let the compiler vectorize the whole sweep.
    let mut s = [0.; 8];
    for (x, y) in a.chunks_exact(8).zip(b.chunks_exact(8)) {
        for i in 0..8 {
            s[i] += x[i] * y[i]
        }
    }
    s.iter().sum()
}

fn detect(image: &Gray) -> Vec<(f32, usize, usize)> {
    ranked_corners(
        image,
        &FeatureConfig {
            cell_px: 16,
            fast_threshold: 8,
            ..Default::default()
        },
        false,
    )
}

fn flow_camera(original: &ColorCamera) -> ColorCamera {
    let mut camera = original.scaled(W as u32, H as u32);
    // Pixel centres move when averaging a block of input pixels.
    camera.intrinsics.cx += (W as f32 / original.width as f32 - 1.) * 0.5;
    camera.intrinsics.cy += (H as f32 / original.height as f32 - 1.) * 0.5;
    camera
}

impl PictureSearch {
    /// Missing print can fall back to the full shape sweep. An unfamiliar or
    /// ambiguous printed side must wait, even when it resembles a known shape.
    pub fn can_ask(&self, color: Option<&ColorFrame>, views: &PlacedViews) -> bool {
        can_answer(views)
            && color.is_some_and(|c| {
                c.camera.is_some()
                    && c.image.width > 0
                    && c.image.height > 0
                    && detect(&small(&c.image)).len() >= MIN_PAIRS
            })
    }

    pub fn clear_queries(&mut self) {
        self.recent.clear();
    }

    /// Whether the last picture was refused because it fits another side as well.
    pub fn ambiguous(&self) -> bool {
        self.ambiguous
    }

    fn grey(&mut self, view: &Arc<PictureView>) -> Arc<Gray> {
        if let Some((_, g)) = self.greys.iter().find(|(v, _)| Arc::ptr_eq(v, view)) {
            return g.clone();
        }
        let g = Arc::new(decoded(view));
        if self.greys.len() >= GREY_CACHE {
            self.greys.pop_front();
        }
        self.greys.push_back((view.clone(), g.clone()));
        g
    }

    /// The best picture's neighbourhood, and those of other sides that look like the picture too,
    /// as indices into `views`.
    fn neighbours(&self, image: &Gray, views: &PlacedViews) -> Option<(Vec<usize>, Vec<Vec<usize>>)> {
        let thumb = thumbnail(image);
        let mut ranked: Vec<_> = views
            .iter()
            .enumerate()
            .map(|(i, v)| (score(&thumb, &thumb_of(&v.0)), i))
            .filter(|(s, _)| *s >= NEIGHBOUR)
            .collect();
        ranked.sort_by(|a, b| b.0.total_cmp(&a.0));
        let &(best, first) = ranked.first()?;
        if best < BEST {
            return None;
        }
        let first = views[first].1;
        // A second comparable peak away from this neighbourhood could be
        // another copy of the label. Never break such ties by insertion order.
        if ranked
            .iter()
            .any(|&(s, i)| s >= best - RIVAL_MARGIN && !near(first, views[i].1, VIEW_DEG, VIEW_MM))
        {
            return None;
        }
        let mut around: Vec<usize> = Vec::new();
        let mut beside: Vec<Vec<usize>> = Vec::new();
        let mut rivals: Vec<Vec<usize>> = Vec::new();
        for (_, i) in ranked {
            let at = views[i].1;
            if near(first, at, VIEW_DEG, VIEW_MM) {
                if around.len() < POOL {
                    around.push(i);
                }
            } else if near(first, at, RIVAL_DEG, RIVAL_MM) {
                // The best of them is often just the next view of this side: several are kept.
                match beside.iter().position(|b| near(views[b[0]].1, at, VIEW_DEG, VIEW_MM)) {
                    Some(b) if beside[b].len() < RIVAL_POOL => beside[b].push(i),
                    None if beside.len() < BESIDE => beside.push(vec![i]),
                    _ => {}
                }
            } else if let Some(r) = rivals.iter_mut().find(|r| near(views[r[0]].1, at, RIVAL_DEG, RIVAL_MM)) {
                if r.len() < RIVAL_POOL && near(views[r[0]].1, at, VIEW_DEG, VIEW_MM) {
                    r.push(i);
                }
            } else if rivals.len() < RIVALS {
                rivals.push(vec![i]);
            }
        }
        rivals.extend(beside);
        (around.len() >= MIN_VIEWS).then_some((around, rivals))
    }

    /// Ask every view. History supplies evidence of motion only. Each new
    /// pose is solved independently, even during confirmation.
    pub fn find(&mut self, color: &ColorFrame, views: &PlacedViews) -> Option<Proposal> {
        let time = color.timestamp_ms;
        self.ambiguous = false;
        if views.len() < MIN_VIEWS || color.image.width == 0 || color.image.height == 0 {
            return None;
        }
        let camera = flow_camera(color.camera.as_ref()?);
        if self.recent.back().is_some_and(|q| q.time >= time) {
            self.clear_queries()
        }
        while self.recent.len() >= 16
            || self
                .recent
                .front()
                .is_some_and(|q| time - q.time > EXPIRE_MS)
        {
            self.recent.pop_front();
        }
        self.recent.push_back(Query {
            time,
            image: small(&color.image),
        });
        let image = self.recent.back()?.image.clone();
        let (near, rivals) = self.neighbours(&image, views)?;
        let before = self
            .recent
            .iter()
            .filter(|q| q.time < time)
            .min_by_key(|q| (time - q.time).abs_diff(BASELINE_MS))?
            .image
            .clone();
        let look = Look { now: Pyramid::new(&image), before: Pyramid::new(&before), corners: detect(&image) };
        let pairs = self.pairs(&look, &camera, &near, views)?;
        let (pose, inliers) = fit(&camera, views[near[0]].1, &pairs, &ANSWER)?;
        // A print (and a part) that repeats looks the same from another side, and the better
        // score goes to the side that was seen from nearer by, not to the right one. Nothing in
        // the picture tells them apart, unless a part of it fits one side only.
        for rival in rivals {
            let other = self.pairs(&look, &camera, &rival, views).and_then(|p| fit(&camera, views[rival[0]].1, &p, &DOUBT));
            if other.is_some_and(|(other, fits)| !self::near(pose, other, VIEW_DEG, VIEW_MM) && explains(&fits, &inliers)) {
                self.ambiguous = true;
                return None;
            }
        }
        Some(Proposal {
            pose,
            time,
            image: image.clone(),
            camera,
            inliers,
        })
    }

    /// The moving corners of the picture matched with the measured ones of the views `near`.
    fn pairs(&mut self, look: &Look, camera: &ColorCamera, near: &[usize], views: &PlacedViews) -> Option<Vec<Pair>> {
        let greys: Vec<_> = near.iter().map(|&i| self.grey(&views[i].0)).collect();
        let (a, b) = (&look.now, &look.before);
        // Spend flow on the neighbourhoods of depth-bearing corners only.
        let mut nearby = vec![false; W * H];
        for &i in near {
            for p in views[i].0.corners.iter().map(ViewCorner::pixel) {
                let (x, y) = ((p.x as usize).min(W - 1), (p.y as usize).min(H - 1));
                for r in y.saturating_sub(6)..=(y + 6).min(H - 1) {
                    nearby[r * W + x.saturating_sub(6)..r * W + (x + 7).min(W)].fill(true);
                }
            }
        }
        let moving: Vec<_> = look
            .corners
            .iter()
            .copied()
            .filter(|&(_, x, y)| nearby[y * W + x])
            .take(MAX_QUERY)
            .map(|(_, x, y)| Vec2::new(x as f32, y as f32))
            .filter_map(|p| {
                let template = a.prepare(p)?;
                let q = a.link(b, p, Some(&template))?;
                (q.distance(p) > MOTION_PX).then_some((p, template))
            })
            .collect();
        if moving.len() < MIN_PAIRS {
            return None;
        }
        let mut pairs = Vec::new();
        // Insert each flow end into every cell its association disc can
        // touch. Preserve link order for exact ties and still check the
        // original subpixel distance. Empty cells cost no distance tests.
        const CELL: usize = 8;
        const STRIDE: usize = W.div_ceil(CELL);
        let mut bins = vec![Vec::new(); STRIDE * H.div_ceil(CELL)];
        for (tag, (&i, grey)) in near.iter().zip(&greys).enumerate() {
            let (view, pose) = &views[i];
            let target = Pyramid::new(grey);
            for bin in &mut bins {
                bin.clear();
            }
            let mut count = 0;
            for (p, template) in &moving {
                let Some(q) = a.link(&target, *p, Some(template)) else {
                    continue;
                };
                count += 1;
                // Pad by one pixel to keep points on a floating-point boundary.
                let cells = |x: f32, extent: usize| {
                    let pad = ASSOCIATION_PX + 1.;
                    (x - pad) as usize / CELL..=((x + pad) as usize).min(extent - 1) / CELL
                };
                for y in cells(q.y, H) {
                    for x in cells(q.x, W) {
                        bins[y * STRIDE + x].push((*p, q));
                    }
                }
            }
            if count < 4 {
                continue;
            }
            for corner in view.corners.iter() {
                let (pixel, world) = (corner.pixel(), pose.transform_point3(corner.point()));
                let cell = (pixel.y as usize).min(H - 1) / CELL * STRIDE
                    + (pixel.x as usize).min(W - 1) / CELL;
                let Some(&(p, q)) = bins[cell].iter().min_by(|a, b| {
                    a.1.distance_squared(pixel)
                        .total_cmp(&b.1.distance_squared(pixel))
                }) else {
                    continue;
                };
                if q.distance(pixel) <= ASSOCIATION_PX {
                    let uv = p + (pixel - q);
                    pairs.push(Pair {
                        tag,
                        uv,
                        corr: Corr::plain(camera.unproject_color(uv, 1.).truncate(), None, world),
                    });
                }
            }
        }
        Some(pairs)
    }
}

struct Pair {
    tag: usize,
    uv: Vec2,
    corr: Corr,
}

/// Whether `other` has a corner near nearly every one of `answer`'s.
fn explains(other: &[(Vec2, Vec3)], answer: &[(Vec2, Vec3)]) -> bool {
    let there = answer.iter().filter(|(p, _)| other.iter().any(|(q, _)| p.distance(*q) <= SAME_PLACE_PX)).count();
    there as f32 >= SAME_PICTURE * answer.len() as f32
}

fn spread(pixels: impl Iterator<Item = Vec2>) -> bool {
    let mut sum = Vec2::ZERO;
    let mut square = Vec2::ZERO;
    let mut product = 0.;
    let mut n = 0.;
    for p in pixels {
        sum += p;
        square += p * p;
        product += p.x * p.y;
        n += 1.;
    }
    if n < MIN_PAIRS as f32 {
        return false;
    }
    let v = (square - sum * sum / n) / (n - 1.);
    let c = (product - sum.x * sum.y / n) / (n - 1.);
    (v.x + v.y - ((v.x - v.y).powi(2) + 4. * c * c).sqrt()) * 0.5 >= SPREAD_PX.powi(2)
}

fn fit(
    camera: &ColorCamera,
    start: Transform,
    pairs: &[Pair],
    limits: &Limits,
) -> Option<(Transform, Vec<(Vec2, Vec3)>)> {
    if pairs.len() < MIN_PAIRS {
        return None;
    }
    let k = camera.intrinsics;
    let f = Vec2::new(k.fx, k.fy);
    let agrees = |pose: &Transform, p: &Pair| {
        reprojection(camera, pose, &p.corr).is_some_and(|r| (r * f).length() <= REPROJECTION_PX)
    };
    let gate = REPROJECTION_PX / f.max_element();
    let mut best = Vec::new();
    let mut pose = start;
    let mut seed = 719u32;
    // Local PnP RANSAC. The best picture supplies the linearisation point
    // only. First try all pairs, then random subsets if there are outliers.
    for trial in 0..ITERATIONS {
        let sample: Vec<_> = if trial == 0 {
            pairs.iter().map(|p| &p.corr).collect()
        } else {
            (0..6)
                .map(|_| {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    &pairs[seed as usize % pairs.len()].corr
                })
                .collect()
        };
        let hypothesis = refine_pnp(camera, start, &sample, gate);
        let inliers: Vec<_> = pairs.iter().filter(|p| agrees(&hypothesis, p)).collect();
        if inliers.len() > best.len() {
            best = inliers;
            pose = hypothesis;
        }
        let share = best.len() as f32 / pairs.len() as f32;
        if (1. - share.powi(6)).powi(trial as i32) < 0.001 {
            break;
        }
    }
    if best.len() < MIN_PAIRS || best.len() * 2 < pairs.len() {
        return None;
    }
    pose = refine_pnp(
        camera,
        pose,
        &best.iter().map(|p| &p.corr).collect::<Vec<_>>(),
        gate,
    );
    best.retain(|p| agrees(&pose, p));
    if best.len() * 2 < pairs.len()
        || !spread(best.iter().map(|p| p.uv))
        || (limits.views > 1 && !best.iter().any(|p| p.tag != best[0].tag))
        || !near(start, pose, limits.deg, limits.mm)
    {
        return None;
    }
    Some((pose, best.iter().map(|p| (p.uv, p.corr.world)).collect()))
}

impl Proposal {
    /// The two independent poses must also explain tracked displacements
    /// between the queries. No speed, axis or extrapolation participates.
    pub fn confirms(&self, first: &Self) -> bool {
        if !matches!(self.time.checked_sub(first.time), Some(100..=EXPIRE_MS)) {
            return false;
        }
        let a = Pyramid::new(&self.image);
        let b = Pyramid::new(&first.image);
        let inv = first.pose.inverse();
        let mut tested = 0;
        let mut good = Vec::new();
        for &(uv, world) in self.inliers.iter().take(100) {
            let Some(q) = a.link(&b, uv, None) else {
                continue;
            };
            tested += 1;
            if q.distance(uv) > MOTION_PX
                && first
                    .camera
                    .project_sensor(inv.transform_point3(world))
                    .is_some_and(|(p, _)| p.distance(q) <= REPROJECTION_PX)
            {
                good.push(uv);
            }
        }
        good.len() * 2 >= tested && spread(good.into_iter())
    }

    pub fn expired(&self, time: u64) -> bool {
        !matches!(time.checked_sub(self.time), Some(0..=EXPIRE_MS))
    }
}

#[cfg(test)]
mod tests;
