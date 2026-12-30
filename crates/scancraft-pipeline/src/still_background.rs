//! Notice that the pictures change steadily while the shape says nothing moves: the part on the
//! turntable stands outside the depth range, the depth shows only what stands still, and the pass
//! follows the still background (open-issues 4.29, `docs/reports/2026-12-29-still-background.md`).
//!
//! The notice samples the pass's picture (the colour picture, or the left IR image where a pass
//! has no colour) a few times a second and matches its features against the previous sample.
//! Matches that moved, have no depth in the scan's range, and are not explained by the scanner's
//! pose change are the signature: the moving surface is out of range. Steady intervals of them
//! raise the alarm; matches the pose explains, or that have depth, prove the pass honest.
//!
//! Everything here works on device time and the frames themselves, never on wall time, so a
//! replay decides exactly as the live pass did.

use glam::{Vec2, Vec3};
use scancraft_color::features::{detect, match_features, Feature, FeatureConfig};
use scancraft_color::image_ops::{downsample2, to_gray};
use scancraft_core::{ColorCamera, DepthMap, PinholeIntrinsics, RgbImage, SensorFrame, Transform};

/// A match has moved when its pixel moved at least this far since the previous sample.
const MOVED_PX: f32 = 5.0;
/// Matches are searched this far around the previous sample's pixel.
const MATCH_WINDOW_PX: f32 = 80.0;
/// Fewer moved matches than this: nothing moves enough to judge (neutral interval).
const MIN_MOVED: usize = 10;
/// An interval is suspicious from this many moved, blind, unexplained matches.
const MIN_SUSPICIOUS: usize = 8;
/// A coherent match has at least this many neighbours (itself counts) moving alike.
const COHERENT_NEIGHBOURS: usize = 3;
const COHERENT_RADIUS_PX: f32 = 64.0;
const COHERENT_COS: f32 = 0.7;
/// The alarm needs this many suspicious intervals in one run.
const ALARM_INTERVALS: usize = 6;
/// ... spanning at least this much device time ...
const ALARM_SPAN_MS: u64 = 800;
/// ... with at least this much summed flow.
const ALARM_FLOW_PX: f32 = 30.0;
/// A run whose centroid shifts along the flow by more than this fraction of the summed mean flow
/// is a passer-by crossing the view, not a part turning in place.
const WALKER_SHIFT: f32 = 0.4;
/// The pose explains a match when the old pixel lies this close to the segment the pose change
/// sweeps (at least 3 px, or 30 % of the flow).
const EXPLAINED_PX: f32 = 3.0;
const EXPLAINED_FLOW_FRACTION: f32 = 0.3;
/// The segment is swept between these depths, mm (the scanner's whole working range).
const SWEEP_NEAR_MM: f32 = 80.0;
const SWEEP_FAR_MM: f32 = 1500.0;
/// Sampling gaps, ms of device time: short for a fast turn, long for a slow one.
const GAP_SHORT_MS: u64 = 150;
const GAP_LONG_MS: u64 = 450;
/// After an honest interval the pass is checked only this often (a sample costs a few ms).
const GAP_HONEST_MS: u64 = 1000;
/// Three neutral intervals in a row end a run: nothing moves.
const MAX_NEUTRAL: usize = 3;
/// Two failed intervals in a row end a run.
const MAX_FAILED: usize = 2;
/// The pose is proven by this many moved matches it explains.
const PROOF_MATCHES: usize = 10;
/// A colour picture missing on this many frames in a row, before any colour sample was taken,
/// switches the notice to the IR picture (a scanner that sends no colour at all).
const COLOR_MISSING_LIMIT: u32 = 10;
/// The depth view is built from every this-th depth sample, splatted to cover the gaps.
const DEPTH_STEP: usize = 3;

/// Which picture of a frame the notice reads, and how its pixels map to depth.
#[derive(Clone)]
pub enum Picture {
    /// The colour picture; depth is projected into it through the colour camera.
    Color(std::sync::Arc<ColorCamera>),
    /// The left IR image; its pixels are the depth map's (a rectified pair). `size` is the
    /// image's, which can differ from the depth map's.
    Ir { intrinsics: PinholeIntrinsics, size: (u32, u32) },
}

impl Picture {
    /// The pixel of a sensor-frame point in this picture, if it is in front.
    fn project(&self, p: Vec3) -> Option<Vec2> {
        match self {
            Picture::Color(cam) => cam.project_sensor(p).map(|(px, _)| px),
            Picture::Ir { intrinsics: k, .. } => {
                if p.y <= 1e-3 {
                    return None;
                }
                Some(Vec2::new(k.cx + k.fx * p.x / p.y, k.cy - k.fy * p.z / p.y))
            }
        }
    }

    /// The sensor-frame point seen at pixel `px` at `depth_mm` along the camera's axis.
    fn unproject(&self, px: Vec2, depth_mm: f32) -> Vec3 {
        match self {
            Picture::Color(cam) => cam.color_to_sensor(cam.unproject_color(px, depth_mm)),
            Picture::Ir { intrinsics: k, .. } => {
                Vec3::new((px.x - k.cx) * depth_mm / k.fx, depth_mm, -(px.y - k.cy) * depth_mm / k.fy)
            }
        }
    }
}

/// One sampled picture with its pose and the frame's uncropped depth.
pub struct Sample<'a> {
    /// Features in the half-resolution grey image, and their full-resolution pixels.
    pub features: Vec<Feature>,
    pub pixels: Vec<Vec2>,
    /// World <- sensor at this frame.
    pub pose: Transform,
    /// Device time, ms.
    pub at_ms: u64,
    pub picture: Picture,
    /// The uncropped depth image of this frame (Full-field: the device's; Hybrid HD: the host
    /// stereo's), for the blind test and the distance. `None`: the interval is neutral.
    pub depth: Option<&'a DepthMap>,
}

/// What the notice says after a frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Verdict {
    /// Nothing to say; the pass goes on as it did.
    Quiet,
    /// The pictures prove the pass honest: the pose explains the motion, or the moving surface
    /// has depth in range.
    Honest,
    /// The moving surface has no depth in range: hold the pass. `distance_mm` is the measured
    /// distance of the moving surface, when the depth image still reaches it.
    Alarm { distance_mm: Option<f32> },
    /// Held, and the moving surface has depth in range again, twice in a row: release the pass.
    Release,
    /// Held; stays held. `distance_mm` as at the alarm.
    Held { distance_mm: Option<f32> },
}

struct Reference {
    features: Vec<Feature>,
    pixels: Vec<Vec2>,
    pose: Transform,
    picture: Picture,
}

/// One suspicious interval: when, how the matches moved, and where they were.
struct Interval {
    at_ms: u64,
    /// Sum of the moved, blind, unexplained matches' flow vectors, and of their lengths.
    flow_sum: Vec2,
    flow_abs: f32,
    /// Mean of their current pixels.
    centroid: Vec2,
    count: usize,
    /// Raw depth (mm, any range) at their pixels, for the distance.
    depths: Vec<f32>,
}

#[derive(Default)]
struct Run {
    intervals: Vec<Interval>,
    failed: usize,
    neutral: usize,
    /// Samples in a row whose moving surface has depth again (the release test).
    released: usize,
}

/// The notice of one pass. Created only for the passes [`still_background_default`] names.
pub struct StillBackground {
    min_mm: f32,
    max_mm: f32,
    config: FeatureConfig,
    reference: Option<Reference>,
    run: Run,
    held: bool,
    distance_mm: Option<f32>,
    /// Device time of the last sample, and the gap to the next.
    last_sample_ms: u64,
    gap_ms: u64,
    long_gap: bool,
    /// Device time of the last honest interval (sampling slows down after one).
    honest_ms: u64,
    /// Which picture the pass is read from: `Some(true)` colour, `Some(false)` IR, `None` not
    /// decided yet (the first frame with a picture decides). Never mixed within a pass.
    color: Option<bool>,
    /// Colour frames missing in a row before any colour sample was taken.
    color_missing: u32,
    /// Keyframe ids stored since the last honest interval; the pipeline fills this after each
    /// frame and takes it on the alarm, to discard what was fused while the part was out of range.
    pending_keyframes: Vec<u64>,
}

impl StillBackground {
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self {
            min_mm,
            max_mm,
            config: FeatureConfig { max_features: 400, ..FeatureConfig::default() },
            reference: None,
            run: Run::default(),
            held: false,
            distance_mm: None,
            last_sample_ms: 0,
            gap_ms: 0,
            long_gap: false,
            honest_ms: 0,
            color: None,
            color_missing: 0,
            pending_keyframes: Vec::new(),
        }
    }

    /// Whether the pass is held (the alarm fired and has not released).
    pub fn held(&self) -> bool {
        self.held
    }

    /// The measured distance of the moving surface while held, if known.
    pub fn distance_mm(&self) -> Option<f32> {
        self.distance_mm
    }

    /// A keyframe the pass stored; kept for the alarm's discard.
    pub fn note_keyframe(&mut self, id: u64) {
        self.pending_keyframes.push(id);
    }

    /// The keyframes stored since the last honest interval, to discard on the alarm.
    pub fn take_pending_keyframes(&mut self) -> Vec<u64> {
        std::mem::take(&mut self.pending_keyframes)
    }

    /// Finds the features of a picture: greyscale, half resolution, corners, descriptors.
    fn features_of(image: &RgbImage, config: &FeatureConfig) -> (Vec<Feature>, Vec<Vec2>) {
        let gray = downsample2(&to_gray(image));
        let features = detect(&gray, config);
        let pixels = features.iter().map(|f| f.pos * 2.0 + Vec2::splat(0.5)).collect();
        (features, pixels)
    }

    /// Feeds one frame. `depth` is the frame's uncropped depth image (Full-field: the device's;
    /// Hybrid HD: the host stereo's, before any crop). Returns [`Verdict::Quiet`] on frames that
    /// are not sampled. While held, only a frame with a depth image can release the pass.
    pub fn observe_frame(&mut self, frame: &SensorFrame, pose: Transform, depth: Option<&DepthMap>) -> Verdict {
        if frame.timestamp_ms < self.last_sample_ms + self.gap_ms {
            return if self.held { Verdict::Held { distance_mm: self.distance_mm } } else { Verdict::Quiet };
        }
        // Which picture this pass is read from. Once decided, never mixed; a colour picture that
        // never comes (a scanner without colour) switches to IR before the first colour sample.
        let want_color = match self.color {
            Some(c) => c,
            None => {
                let has_color = frame.color.as_ref().is_some_and(|c| c.camera.is_some());
                let has_ir = frame.ir.is_some() && depth.and_then(|d| d.intrinsics).is_some();
                if has_color {
                    self.color = Some(true);
                    true
                } else if has_ir {
                    self.color = Some(false);
                    false
                } else {
                    return if self.held { Verdict::Held { distance_mm: self.distance_mm } } else { Verdict::Quiet };
                }
            }
        };
        let (image, picture) = if want_color {
            let Some(c) = frame.color.as_ref().filter(|c| c.camera.is_some()) else {
                // Late colour: skip the sample, never mix in IR.
                if self.reference.is_none() {
                    self.color_missing += 1;
                    if self.color_missing >= COLOR_MISSING_LIMIT {
                        self.color = Some(false);
                    }
                }
                return if self.held { Verdict::Held { distance_mm: self.distance_mm } } else { Verdict::Quiet };
            };
            self.color_missing = 0;
            (&c.image, Picture::Color(c.camera.as_ref().unwrap().clone()))
        } else {
            let (Some(ir), Some(k)) = (frame.ir.as_ref(), depth.and_then(|d| d.intrinsics)) else {
                return if self.held { Verdict::Held { distance_mm: self.distance_mm } } else { Verdict::Quiet };
            };
            (&ir.left, Picture::Ir { intrinsics: k, size: (ir.left.width, ir.left.height) })
        };
        if self.held && depth.is_none() {
            return Verdict::Held { distance_mm: self.distance_mm };
        }
        let (features, pixels) = Self::features_of(image, &self.config);
        self.observe_sample(Sample { features, pixels, pose, at_ms: frame.timestamp_ms, picture, depth })
    }

    /// The heart of the notice, on one sampled picture. Unit tests drive this directly.
    pub fn observe_sample(&mut self, sample: Sample) -> Verdict {
        self.last_sample_ms = sample.at_ms;
        if self.held {
            self.gap_ms = GAP_SHORT_MS;
            return self.observe_held(sample);
        }
        let Some(reference) = self.reference.take() else {
            self.set_reference(&sample);
            self.gap_ms = GAP_SHORT_MS;
            return Verdict::Quiet;
        };
        let verdict = self.judge(&reference, &sample);
        self.set_reference(&sample);
        match verdict {
            Verdict::Honest => {
                self.run = Run::default();
                self.honest_ms = sample.at_ms;
                self.pending_keyframes.clear();
                self.gap_ms = GAP_HONEST_MS;
            }
            Verdict::Alarm { distance_mm } => {
                self.held = true;
                self.distance_mm = distance_mm;
                self.gap_ms = GAP_SHORT_MS;
            }
            Verdict::Quiet => {
                self.gap_ms = if self.long_gap { GAP_SHORT_MS } else { GAP_LONG_MS };
                self.long_gap = !self.long_gap;
            }
            _ => self.gap_ms = GAP_SHORT_MS,
        }
        verdict
    }

    fn set_reference(&mut self, sample: &Sample) {
        self.reference = Some(Reference {
            features: sample.features.clone(),
            pixels: sample.pixels.clone(),
            pose: sample.pose,
            picture: sample.picture.clone(),
        });
    }

    /// While held: release when two samples in a row show the moving surface has depth in range.
    fn observe_held(&mut self, sample: Sample) -> Verdict {
        let Some(reference) = self.reference.take() else {
            self.set_reference(&sample);
            return Verdict::Held { distance_mm: self.distance_mm };
        };
        let moved = moved_matches(&reference, &sample);
        self.set_reference(&sample);
        let Some(depth) = sample.depth else {
            return Verdict::Held { distance_mm: self.distance_mm };
        };
        if moved.is_empty() {
            self.run.released = 0;
            return Verdict::Held { distance_mm: self.distance_mm };
        }
        let view = DepthView::new(&sample.picture, depth);
        let with_depth = moved
            .iter()
            .filter(|(px, _, _)| view.at(*px).is_some_and(|d| d >= self.min_mm && d <= self.max_mm))
            .count();
        if with_depth * 2 >= moved.len() {
            self.run.released += 1;
            if self.run.released >= 2 {
                self.held = false;
                self.run = Run::default();
                self.distance_mm = None;
                self.gap_ms = GAP_SHORT_MS;
                return Verdict::Release;
            }
        } else {
            self.run.released = 0;
        }
        Verdict::Held { distance_mm: self.distance_mm }
    }

    /// Judges one interval against the reference (the previous sample).
    fn judge(&mut self, reference: &Reference, sample: &Sample) -> Verdict {
        let moved = moved_matches(reference, sample);
        if moved.len() < MIN_MOVED {
            self.run.neutral += 1;
            if self.run.neutral >= MAX_NEUTRAL {
                self.run = Run::default();
            }
            return Verdict::Quiet;
        }
        self.run.neutral = 0;
        let Some(depth) = sample.depth else {
            return Verdict::Quiet;
        };
        let view = DepthView::new(&sample.picture, depth);
        let relative = compose(&reference.pose.inverse(), &sample.pose);
        let mut blind = 0usize;
        let mut explained = 0usize;
        let mut mbu: Vec<(Vec2, Vec2, Option<f32>)> = Vec::new();
        for &(px, ref_px, flow) in &moved {
            let raw = view.at(px);
            let is_blind = raw.is_none_or(|d| d < self.min_mm || d > self.max_mm);
            let expl = is_explained(reference, sample, px, ref_px, flow, &relative);
            if is_blind {
                blind += 1;
            }
            if expl {
                explained += 1;
            }
            if is_blind && !expl {
                mbu.push((px, flow, raw));
            }
        }
        // The pose explains the picture motion: honest movement of the scanner.
        if explained >= PROOF_MATCHES {
            return Verdict::Honest;
        }
        // The moving surface has depth in range: the part is where the depth is.
        if blind * 2 < moved.len() {
            return Verdict::Honest;
        }
        let coherent = count_coherent(&mbu);
        let suspicious = mbu.len() >= MIN_SUSPICIOUS
            && blind * 2 >= moved.len()
            && explained * 2 < moved.len()
            && coherent >= MIN_SUSPICIOUS;
        if !suspicious {
            self.run.failed += 1;
            if self.run.failed >= MAX_FAILED {
                self.run = Run::default();
            }
            return Verdict::Quiet;
        }
        self.run.failed = 0;
        let mut flow_sum = Vec2::ZERO;
        let mut flow_abs = 0.0f32;
        let mut centroid = Vec2::ZERO;
        let mut depths = Vec::new();
        for &(px, flow, raw) in &mbu {
            flow_sum += flow;
            flow_abs += flow.length();
            centroid += px;
            if let Some(d) = raw {
                depths.push(d);
            }
        }
        let n = mbu.len() as f32;
        self.run.intervals.push(Interval {
            at_ms: sample.at_ms,
            flow_sum,
            flow_abs,
            centroid: centroid / n,
            count: mbu.len(),
            depths,
        });
        let intervals = &self.run.intervals;
        if intervals.len() >= ALARM_INTERVALS {
            let span = intervals.last().unwrap().at_ms - intervals[0].at_ms;
            let total_flow: f32 = intervals.iter().map(|i| i.flow_abs).sum();
            if span >= ALARM_SPAN_MS && total_flow >= ALARM_FLOW_PX && !is_walker(intervals) {
                let distance_mm = median(&intervals.last().unwrap().depths);
                return Verdict::Alarm { distance_mm };
            }
        }
        Verdict::Quiet
    }
}

/// The moved matches between the reference and the sample: (current pixel, reference pixel, flow).
fn moved_matches(reference: &Reference, sample: &Sample) -> Vec<(Vec2, Vec2, Vec2)> {
    let matches = match_features(&sample.features, &reference.features, 64, 0.85, |i, j| {
        (sample.pixels[i] - reference.pixels[j]).length() <= MATCH_WINDOW_PX
    });
    matches
        .into_iter()
        .map(|(i, j, _)| (sample.pixels[i], reference.pixels[j], sample.pixels[i] - reference.pixels[j]))
        .filter(|(_, _, flow)| flow.length() >= MOVED_PX)
        .collect()
}

/// Raw depth (mm, any range) at picture pixels, projected once per sample. For the IR picture the
/// depth map's own pixels; for the colour picture the depth image projected through the camera.
struct DepthView<'a> {
    width: usize,
    height: usize,
    /// Raw depth per pixel, `f32::INFINITY` where the depth image has none.
    z: Vec<f32>,
    /// IR pictures read the depth map directly (scaled to its size).
    direct: Option<(&'a DepthMap, (u32, u32))>,
}

impl<'a> DepthView<'a> {
    fn new(picture: &Picture, depth: &'a DepthMap) -> Self {
        match picture {
            Picture::Ir { size, .. } => Self {
                width: depth.width as usize,
                height: depth.height as usize,
                z: Vec::new(),
                direct: Some((depth, *size)),
            },
            Picture::Color(cam) => {
                let (w, h) = (cam.width as usize, cam.height as usize);
                let mut z = vec![f32::INFINITY; w * h];
                if let Some(k) = depth.intrinsics {
                    let (dw, dh) = (depth.width as usize, depth.height as usize);
                    for v in (0..dh).step_by(DEPTH_STEP) {
                        for u in (0..dw).step_by(DEPTH_STEP) {
                            let raw = depth.data[v * dw + u];
                            if raw == 0 {
                                continue;
                            }
                            let d = raw as f32 * depth.scale_mm;
                            let sensor = Vec3::new((u as f32 - k.cx) * d / k.fx, d, -(v as f32 - k.cy) * d / k.fy);
                            let Some((p, zc)) = cam.project_sensor(sensor) else { continue };
                            // Splat so the gaps between the stepped samples are covered.
                            let (x0, y0) = (p.x.round() as i64, p.y.round() as i64);
                            for dy in 0..DEPTH_STEP as i64 {
                                for dx in 0..DEPTH_STEP as i64 {
                                    let (x, y) = (x0 + dx, y0 + dy);
                                    if x < 0 || y < 0 || x >= w as i64 || y >= h as i64 {
                                        continue;
                                    }
                                    let i = y as usize * w + x as usize;
                                    if zc < z[i] {
                                        z[i] = zc;
                                    }
                                }
                            }
                        }
                    }
                }
                Self { width: w, height: h, z, direct: None }
            }
        }
    }

    /// The raw depth (mm, any range) at a picture pixel, if the depth image measures it.
    fn at(&self, px: Vec2) -> Option<f32> {
        if let Some((depth, size)) = &self.direct {
            let (sx, sy) = (depth.width as f32 / size.0 as f32, depth.height as f32 / size.1 as f32);
            let (x, y) = ((px.x * sx).round() as i64, (px.y * sy).round() as i64);
            if x < 0 || y < 0 || x >= depth.width as i64 || y >= depth.height as i64 {
                return None;
            }
            let raw = depth.data[(y as u32 * depth.width + x as u32) as usize];
            return (raw != 0).then(|| raw as f32 * depth.scale_mm);
        }
        let (x, y) = (px.x.round() as i64, px.y.round() as i64);
        if x < 0 || y < 0 || x >= self.width as i64 || y >= self.height as i64 {
            return None;
        }
        let z = self.z[y as usize * self.width + x as usize];
        z.is_finite().then_some(z)
    }
}

/// Whether the pose change from the reference to the sample explains a match: the reference pixel
/// lies near the segment the current pixel's ray sweeps through the pose change.
fn is_explained(
    reference: &Reference,
    sample: &Sample,
    px: Vec2,
    ref_px: Vec2,
    flow: Vec2,
    relative: &Transform,
) -> bool {
    let near = sample.picture.unproject(px, SWEEP_NEAR_MM);
    let far = sample.picture.unproject(px, SWEEP_FAR_MM);
    let (Some(a), Some(b)) = (
        reference.picture.project(relative.transform_point3(near)),
        reference.picture.project(relative.transform_point3(far)),
    ) else {
        return false;
    };
    let tol = EXPLAINED_PX.max(EXPLAINED_FLOW_FRACTION * flow.length());
    dist_to_segment(ref_px, a, b) <= tol
}

/// The distance from `p` to the segment `a`-`b`.
fn dist_to_segment(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 < 1e-6 {
        return (p - a).length();
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    (p - (a + ab * t)).length()
}

/// How many of the moved, blind, unexplained matches have neighbours moving alike.
fn count_coherent(mbu: &[(Vec2, Vec2, Option<f32>)]) -> usize {
    mbu.iter()
        .filter(|(p, f, _)| {
            let dir = *f / f.length().max(1e-6);
            mbu.iter()
                .filter(|(q, g, _)| {
                    (*q - *p).length() <= COHERENT_RADIUS_PX && dir.dot(*g / g.length().max(1e-6)) > COHERENT_COS
                })
                .count()
                >= COHERENT_NEIGHBOURS
        })
        .count()
}

/// Whether the run is a passer-by crossing the view: its centroid shifts along the flow by more
/// than a part turning in place would.
fn is_walker(intervals: &[Interval]) -> bool {
    let (Some(first), Some(last)) = (intervals.first(), intervals.last()) else {
        return false;
    };
    let flow_sum: Vec2 = intervals.iter().map(|i| i.flow_sum).sum();
    if flow_sum.length() < 1e-3 {
        return false;
    }
    let dir = flow_sum / flow_sum.length();
    let shift = (last.centroid - first.centroid).dot(dir);
    let mean_flow: f32 = intervals.iter().map(|i| i.flow_abs / i.count.max(1) as f32).sum();
    shift > WALKER_SHIFT * mean_flow
}

fn median(values: &[f32]) -> Option<f32> {
    if values.is_empty() {
        return None;
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    Some(sorted[sorted.len() / 2])
}

/// `a` then `b` (both world <- sensor): the sensor motion from `a`'s frame to `b`'s.
fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation(
        (a.rotation * b.rotation).normalize(),
        a.rotation * b.translation + a.translation,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The IR picture's intrinsics for the synthetic samples: 640x512, fx=fy=500, centre middle.
    fn intrinsics() -> PinholeIntrinsics {
        PinholeIntrinsics { fx: 500.0, fy: 500.0, cx: 320.0, cy: 256.0 }
    }

    /// A depth map of `w`x`h` with every pixel at `depth_mm` (0: no measurement anywhere).
    fn depth_map(w: u32, h: u32, depth_mm: f32) -> DepthMap {
        let raw = if depth_mm <= 0.0 { 0 } else { (depth_mm / 0.1).round() as u16 };
        DepthMap {
            width: w,
            height: h,
            scale_mm: 0.1,
            data: vec![raw; (w * h) as usize],
            intrinsics: Some(intrinsics()),
        }
    }

    /// A feature at `px` with a descriptor unique to `id` (same id: same descriptor, so features
    /// match across samples; different ids: far descriptors, so they do not).
    fn feature(id: u64, px: Vec2) -> (Feature, Vec2) {
        let mut descriptor = [0u64; 4];
        for (i, d) in descriptor.iter_mut().enumerate() {
            *d = id.wrapping_mul(0x9E37_79B9_7F4A_7C15).rotate_left((i * 17) as u32);
        }
        (Feature { pos: px / 2.0, angle: 0.0, score: 1.0, descriptor }, px)
    }

    /// A sample at `at_ms` with the given features (id, pixel), the scanner at `pose`, and a depth
    /// map where every pixel measures `depth_mm` (0: none).
    fn sample(at_ms: u64, features: &[(u64, Vec2)], pose: Transform, depth_mm: f32) -> Sample<'static> {
        let (f, p): (Vec<Feature>, Vec<Vec2>) = features.iter().map(|&(id, px)| feature(id, px)).unzip();
        let depth = depth_map(640, 512, depth_mm);
        Sample {
            features: f,
            pixels: p,
            pose,
            at_ms,
            picture: Picture::Ir { intrinsics: intrinsics(), size: (640, 512) },
            depth: Some(Box::leak(Box::new(depth))),
        }
    }

    /// A grid of `n` feature ids at pixels around the centre, `spacing` px apart.
    fn grid(n: usize, spacing: f32) -> Vec<(u64, Vec2)> {
        let side = (n as f32).sqrt().ceil() as usize;
        (0..n)
            .map(|i| {
                let (x, y) = (i % side, i / side);
                (i as u64 + 1, Vec2::new(200.0 + x as f32 * spacing, 150.0 + y as f32 * spacing))
            })
            .collect()
    }

    /// The same features moved by `flow` (a part turning in place: every feature moves alike).
    fn moved(features: &[(u64, Vec2)], flow: Vec2) -> Vec<(u64, Vec2)> {
        features.iter().map(|&(id, px)| (id, px + flow)).collect()
    }

    /// Feeds `samples` to a fresh notice and returns the verdicts.
    fn run(samples: Vec<Sample>) -> Vec<Verdict> {
        let mut sb = StillBackground::new(200.0, 600.0);
        samples.into_iter().map(|s| sb.observe_sample(s)).collect()
    }

    fn identity() -> Transform {
        Transform::default()
    }

    /// The bug: a part turns in place outside the depth range. Every sample's features move
    /// alike, none has depth in range, the pose does not explain the motion. The notice must
    /// alarm.
    #[test]
    fn turning_part_out_of_range_alarms() {
        let base = grid(40, 20.0);
        let mut samples = Vec::new();
        for k in 0..12u64 {
            let flow = Vec2::new(8.0, 2.0) * k as f32;
            // Depth at 100 mm: nearer than the 200 mm window (out of range).
            samples.push(sample(k * 200, &moved(&base, flow), identity(), 100.0));
        }
        let verdicts = run(samples);
        assert!(
            verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "a part turning outside the range must alarm, got {verdicts:?}"
        );
    }

    /// The same turning part inside the depth range: the moving surface has depth, the pass is
    /// honest. No alarm.
    #[test]
    fn turning_part_in_range_is_honest() {
        let base = grid(40, 20.0);
        let mut samples = Vec::new();
        for k in 0..12u64 {
            let flow = Vec2::new(8.0, 2.0) * k as f32;
            // Depth at 300 mm: inside the 200-600 mm window.
            samples.push(sample(k * 200, &moved(&base, flow), identity(), 300.0));
        }
        let verdicts = run(samples);
        assert!(
            !verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "a part turning inside the range must not alarm, got {verdicts:?}"
        );
    }

    /// The scanner moved by hand around a still part: the pose change explains the picture motion.
    /// No alarm.
    #[test]
    fn handheld_scanner_is_honest() {
        let base = grid(40, 20.0);
        let mut samples = Vec::new();
        for k in 0..12u64 {
            // The scanner moves right by 20 mm per sample; the picture motion is what that pose
            // change predicts for a surface at 300 mm.
            let pose = Transform::from_rotation_translation(
                glam::Quat::IDENTITY,
                Vec3::new(-20.0 * k as f32, 0.0, 0.0),
            );
            // Features stay at the same pixels (the scanner and the part move together in the
            // world; the relative pose explains any residual motion).
            samples.push(sample(k * 200, &base, pose, 300.0));
        }
        let verdicts = run(samples);
        assert!(
            !verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "a handheld scanner around a still part must not alarm, got {verdicts:?}"
        );
    }

    /// A person crossing the view: features move coherently and are blind (the person is nearer
    /// than the window), but the centroid shifts along the flow (the person crosses, not turns in
    /// place). No alarm.
    #[test]
    fn walker_does_not_alarm() {
        let base = grid(40, 20.0);
        let mut samples = Vec::new();
        for k in 0..12u64 {
            // The whole group translates right by 30 px per sample: a passer-by crossing the view.
            let flow = Vec2::new(30.0 * k as f32, 0.0);
            samples.push(sample(k * 200, &moved(&base, flow), identity(), 100.0));
        }
        let verdicts = run(samples);
        assert!(
            !verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "a passer-by must not alarm, got {verdicts:?}"
        );
    }

    /// A screen or lamp flickers: the features do not move (same pixels every sample). Neutral.
    #[test]
    fn flicker_does_not_alarm() {
        let base = grid(40, 20.0);
        let mut samples = Vec::new();
        for k in 0..12u64 {
            samples.push(sample(k * 200, &base, identity(), 100.0));
        }
        let verdicts = run(samples);
        assert!(
            !verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "a flicker must not alarm, got {verdicts:?}"
        );
    }

    /// A plain part without texture: no features at all. Neutral.
    #[test]
    fn plain_part_does_not_alarm() {
        let mut samples = Vec::new();
        for k in 0..12u64 {
            samples.push(sample(k * 200, &[], identity(), 100.0));
        }
        let verdicts = run(samples);
        assert!(
            !verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "a plain part must not alarm, got {verdicts:?}"
        );
    }

    /// A turntable that stands still at the start, then turns: the still start is neutral, the
    /// turn (out of range) alarms.
    #[test]
    fn stop_then_turn_alarms_only_on_the_turn() {
        let base = grid(40, 20.0);
        let mut samples = Vec::new();
        // 4 still samples (the platter stands still).
        for k in 0..4u64 {
            samples.push(sample(k * 200, &base, identity(), 100.0));
        }
        // Then the platter turns (out of range).
        for k in 4..16u64 {
            let flow = Vec2::new(8.0, 2.0) * (k - 4) as f32;
            samples.push(sample(k * 200, &moved(&base, flow), identity(), 100.0));
        }
        let verdicts = run(samples);
        let first_alarm = verdicts.iter().position(|v| matches!(v, Verdict::Alarm { .. }));
        assert!(first_alarm.is_some(), "the turn must alarm, got {verdicts:?}");
        assert!(first_alarm.unwrap() >= 4, "the still start must not alarm, got {verdicts:?}");
    }

    /// Uneven turning (the platter changes speed): the motion is still coherent and blind, the
    /// notice must alarm.
    #[test]
    fn uneven_turning_alarms() {
        let base = grid(40, 20.0);
        let mut samples = Vec::new();
        let mut flow = Vec2::ZERO;
        for k in 0..16u64 {
            // Alternating fast and slow steps.
            let step = if k % 2 == 0 { 12.0 } else { 3.0 };
            flow += Vec2::new(step, 1.0);
            samples.push(sample(k * 200, &moved(&base, flow), identity(), 100.0));
        }
        let verdicts = run(samples);
        assert!(
            verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "uneven turning outside the range must alarm, got {verdicts:?}"
        );
    }

    /// Every feature forced blind (no depth anywhere), but the pose explains the motion: a
    /// handheld scanner over a scene the depth does not reach. The pose proof must keep it quiet.
    #[test]
    fn all_blind_but_pose_explains_is_honest() {
        let base = grid(40, 20.0);
        let mut samples = Vec::new();
        for k in 0..12u64 {
            // The scanner turns; the features move as the pose predicts. No depth anywhere.
            let angle = (k as f32 * 2.0).to_radians();
            let pose = Transform::from_rotation_translation(
                glam::Quat::from_rotation_z(angle),
                Vec3::ZERO,
            );
            // Features move left as the scanner turns right (a still world seen from a turning
            // scanner): the pose change explains the flow.
            let flow = Vec2::new(-500.0 * angle.tan(), 0.0);
            samples.push(sample(k * 200, &moved(&base, flow), pose, 0.0));
        }
        let verdicts = run(samples);
        assert!(
            !verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "a pose-explained motion must not alarm even with no depth, got {verdicts:?}"
        );
    }
}
