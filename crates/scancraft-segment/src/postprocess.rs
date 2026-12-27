//! Mask upsampling, thresholding, stability/IoU scoring, and lost-object detection.

use crate::par::for_row_blocks;
use crate::preprocess::ImageTransform;

/// Configuration for converting decoder logits into a binary mask and tracking status.
#[derive(Debug, Clone, PartialEq)]
pub struct PostprocessConfig {
    /// Logit threshold above which a pixel is foreground (SAM 2 uses `0.0`).
    pub mask_threshold: f32,
    /// Offset around `mask_threshold` used for SAM's stability score (`iou(logits > t + d, logits > t - d)`).
    pub stability_delta: f32,
    /// Minimum predicted IoU below which the frame is marked lost/low-confidence.
    pub min_iou: f32,
    /// Minimum stability score below which the frame is marked low-confidence/lost.
    pub min_stability: f32,
    /// Minimum `object_score_logit` (`<= 0` means SAM 2 predicts the object is occluded/absent).
    pub min_object_score: f32,
    /// Minimum foreground pixel count before reporting [`LostReason::EmptyMask`].
    pub min_foreground_pixels: usize,
    /// When `true`, a tracked frame whose object score or predicted IoU is too low is not written
    /// to the memory bank (a real-time shortcut). SAM 2 itself writes every frame, with the
    /// object-absent embedding for a low score, and the PyTorch parity check
    /// (`tools/sam2/validate_sam2_video.py`) validates that behaviour, so the default is `false`.
    /// Prompted frames are always written.
    pub skip_low_quality_memory: bool,
    /// Prepares the graphs to run as one chain on a graphics card, without waiting in between (live mask). It is used
    /// while no encoded pictures are kept (`Sam2VideoSegmenter::set_vision_cache_capacity(0)`); preparing it takes
    /// time and memory on the card, so AI Segment leaves it off.
    pub run_as_chain: bool,
}

impl Default for PostprocessConfig {
    fn default() -> Self {
        Self {
            mask_threshold: 0.0,
            stability_delta: 1.0,
            min_iou: 0.5,
            min_stability: 0.7,
            min_object_score: 0.0,
            min_foreground_pixels: 16,
            skip_low_quality_memory: false,
            run_as_chain: false,
        }
    }
}

/// Reason a tracked frame is considered lost.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LostReason {
    NoObjectScore,
    EmptyMask,
    LowIoU,
    LowStability,
}

/// Tracking health for a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackingStatus {
    Tracked,
    LowConfidence,
    Lost { reason: LostReason },
}

impl TrackingStatus {
    pub fn is_lost(self) -> bool {
        matches!(self, Self::Lost { .. })
    }
}

/// Per-stage wall-clock timings for one frame, in milliseconds. `memory_encoder_ms` and `postprocess_ms` run side by
/// side, so the stages can add up to more than `total_ms`. When the graphs run as a chain on a graphics card (live
/// mask), `vision_encoder_ms` and `memory_attention_ms` are only the time to submit them, and `mask_decoder_ms` holds
/// the wait for the whole chain.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FrameTimings {
    pub preprocess_ms: f32,
    pub vision_encoder_ms: f32,
    pub memory_attention_ms: f32,
    pub mask_decoder_ms: f32,
    pub memory_encoder_ms: f32,
    pub postprocess_ms: f32,
    pub total_ms: f32,
    /// The graphs ran as a chain: the first three stages have the meaning above.
    pub chained: bool,
}

/// Binary 2D segmentation mask (`0` = background, `255` = foreground).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Mask2D {
    pub width: u32,
    pub height: u32,
    pub data: Vec<u8>,
}

impl Mask2D {
    pub fn foreground_count(&self) -> usize {
        self.data.iter().filter(|&&v| v > 127).count()
    }

    pub fn foreground_fraction(&self) -> f32 {
        self.foreground_count() as f32 / self.data.len().max(1) as f32
    }

    #[inline]
    pub fn is_foreground(&self, x: u32, y: u32) -> bool {
        if x < self.width && y < self.height {
            self.data[(y * self.width + x) as usize] > 127
        } else {
            false
        }
    }

    /// Intersection-over-Union against another mask of identical dimensions.
    pub fn iou(&self, other: &Mask2D) -> f32 {
        if self.width != other.width || self.height != other.height {
            return 0.0;
        }
        let mut inter = 0usize;
        let mut union = 0usize;
        for (&a, &b) in self.data.iter().zip(&other.data) {
            let fa = a > 127;
            let fb = b > 127;
            if fa && fb {
                inter += 1;
            }
            if fa || fb {
                union += 1;
            }
        }
        if union == 0 { 1.0 } else { inter as f32 / union as f32 }
    }

    /// Erodes the foreground mask by `radius_px` (Chebyshev L-inf disk) to guard boundary silhouettes.
    pub fn eroded(&self, radius_px: usize) -> Self {
        if radius_px == 0 {
            return self.clone();
        }
        let (w, h) = (self.width as usize, self.height as usize);
        let span = 2 * radius_px + 1;
        let mut out = vec![0u8; self.data.len()];
        if w < span || h < span {
            return Self { width: self.width, height: self.height, data: out };
        }
        let mut horiz = vec![0u8; self.data.len()];
        for y in 0..h {
            let row = &self.data[y * w..(y + 1) * w];
            let hrow = &mut horiz[y * w..(y + 1) * w];
            let mut count: usize = row[..span].iter().filter(|&&v| v > 127).count();
            if count == span {
                hrow[radius_px] = 1;
            }
            for x in (radius_px + 1)..(w - radius_px) {
                count += usize::from(row[x + radius_px] > 127);
                count -= usize::from(row[x - radius_px - 1] > 127);
                if count == span {
                    hrow[x] = 1;
                }
            }
        }
        for x in radius_px..(w - radius_px) {
            let mut count: usize = (0..span).map(|y| horiz[y * w + x] as usize).sum();
            if count == span {
                out[radius_px * w + x] = 255;
            }
            for y in (radius_px + 1)..(h - radius_px) {
                count += horiz[(y + radius_px) * w + x] as usize;
                count -= horiz[(y - radius_px - 1) * w + x] as usize;
                if count == span {
                    out[y * w + x] = 255;
                }
            }
        }
        Self { width: self.width, height: self.height, data: out }
    }
}

/// Complete segmentation result for one video frame.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameMask {
    pub frame_index: u64,
    pub mask: Mask2D,
    pub iou_score: f32,
    pub stability_score: f32,
    pub object_score_logit: f32,
    pub status: TrackingStatus,
    pub timings: FrameTimings,
}

/// Computes SAM's mask stability score: `IoU(logits > threshold + delta, logits > threshold - delta)`.
pub fn compute_stability_score(logits: &[f32], threshold: f32, delta: f32) -> f32 {
    let (inter, union) = stability_counts(logits, threshold, delta);
    if union == 0 { 0.0 } else { inter as f32 / union as f32 }
}

fn stability_counts(logits: &[f32], threshold: f32, delta: f32) -> (usize, usize) {
    let (hi_t, lo_t) = (threshold + delta, threshold - delta);
    logits.iter().fold((0, 0), |(inter, union), &v| (inter + usize::from(v > lo_t && v > hi_t), union + usize::from(v > lo_t)))
}

/// Bilinearly resamples `src_w x src_h` model-space logits into original image resolution.
pub fn resample_mask_logits(logits: &[f32], src_w: usize, src_h: usize, tf: &ImageTransform) -> Vec<f32> {
    resample_map(logits, src_w, src_h, tf, |v| v).unwrap_or_else(|| vec![0.0; tf.orig_width as usize * tf.orig_height as usize])
}

/// Resamples the logits to the original image and stores `to(logit)` per pixel; `None` without usable logits.
fn resample_map<T: Copy + Default + Send>(logits: &[f32], src_w: usize, src_h: usize, tf: &ImageTransform, to: impl Fn(f32) -> T + Sync) -> Option<Vec<T>> {
    let (dst_w, dst_h) = (tf.orig_width as usize, tf.orig_height as usize);
    if src_w == 0 || src_h == 0 || logits.len() < src_w * src_h {
        return None;
    }
    let mut out = vec![T::default(); dst_w * dst_h];
    let sx_model = src_w as f32 / tf.model_size as f32;
    let sy_model = src_h as f32 / tf.model_size as f32;
    let columns: Vec<(usize, usize, f32)> = (0..dst_w)
        .map(|x| {
            let mx = ((x as f32 + 0.5) * tf.scale_x + tf.pad_x) * sx_model - 0.5;
            let mx_c = mx.clamp(0.0, (src_w - 1) as f32);
            let x0 = mx_c.floor() as usize;
            (x0, (x0 + 1).min(src_w - 1), mx_c - x0 as f32)
        })
        .collect();

    for_row_blocks(&mut out, dst_w, |first, block| {
        for (k, row) in block.chunks_mut(dst_w).enumerate() {
            let my = (((first + k) as f32 + 0.5) * tf.scale_y + tf.pad_y) * sy_model - 0.5;
            let my_c = my.clamp(0.0, (src_h - 1) as f32);
            let y0 = my_c.floor() as usize;
            let y1 = (y0 + 1).min(src_h - 1);
            let wy = my_c - y0 as f32;
            let (upper, lower) = (&logits[y0 * src_w..(y0 + 1) * src_w], &logits[y1 * src_w..(y1 + 1) * src_w]);
            for (o, &(x0, x1, wx)) in row.iter_mut().zip(&columns) {
                let top = upper[x0] + (upper[x1] - upper[x0]) * wx;
                let bot = lower[x0] + (lower[x1] - lower[x0]) * wx;
                *o = to(top + (bot - top) * wy);
            }
        }
    });
    Some(out)
}

/// Resamples, thresholds, scores stability, and determines tracking status for one frame.
pub fn threshold_mask(
    frame_index: u64,
    model_logits: &[f32],
    src_w: usize,
    src_h: usize,
    tf: &ImageTransform,
    iou_score: f32,
    object_score_logit: f32,
    cfg: &PostprocessConfig,
    timings: FrameTimings,
) -> FrameMask {
    let stability_score = compute_stability_score(model_logits, cfg.mask_threshold, cfg.stability_delta);
    let suppressed = object_score_logit <= cfg.min_object_score;
    let to_mask = |v: f32| if !suppressed && v > cfg.mask_threshold { 255u8 } else { 0 };
    let same_size = src_w == tf.orig_width as usize && src_h == tf.orig_height as usize && tf.pad_x == 0.0 && tf.pad_y == 0.0;
    let data: Vec<u8> = if same_size {
        model_logits[..src_w * src_h].iter().map(|&v| to_mask(v)).collect()
    } else {
        // Without usable logits every pixel counts as logit 0.
        resample_map(model_logits, src_w, src_h, tf, to_mask)
            .unwrap_or_else(|| vec![to_mask(0.0); tf.orig_width as usize * tf.orig_height as usize])
    };
    let mask = Mask2D { width: tf.orig_width, height: tf.orig_height, data };
    let fg = mask.foreground_count();

    let status = if suppressed {
        TrackingStatus::Lost { reason: LostReason::NoObjectScore }
    } else if fg < cfg.min_foreground_pixels {
        TrackingStatus::Lost { reason: LostReason::EmptyMask }
    } else if iou_score < cfg.min_iou && stability_score < cfg.min_stability {
        TrackingStatus::Lost { reason: LostReason::LowIoU }
    } else if iou_score < cfg.min_iou {
        TrackingStatus::LowConfidence
    } else if stability_score < cfg.min_stability {
        TrackingStatus::LowConfidence
    } else {
        TrackingStatus::Tracked
    };

    FrameMask { frame_index, mask, iou_score, stability_score, object_score_logit, status, timings }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::preprocess::ResizeMode;

    #[test]
    fn stability_score_and_iou_behave_as_expected() {
        // 4 pixels well inside (+5), 1 pixel in transition (0.5), rest well outside (-5).
        let mut logits = vec![-5.0f32; 16];
        logits[0..4].fill(5.0);
        logits[4] = 0.5;
        // > +1.0 => 4; > -1.0 => 5 => 4/5 = 0.8
        let stab = compute_stability_score(&logits, 0.0, 1.0);
        assert!((stab - 0.8).abs() < 1e-6, "{stab}");

        let a = Mask2D { width: 2, height: 2, data: vec![255, 255, 0, 0] };
        let b = Mask2D { width: 2, height: 2, data: vec![255, 0, 255, 0] };
        assert!((a.iou(&b) - 1.0 / 3.0).abs() < 1e-6);
        assert!((a.iou(&a) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn threshold_mask_detects_lost_states() {
        let tf = ImageTransform::new(32, 32, 32, ResizeMode::DirectResize).unwrap();
        let cfg = PostprocessConfig::default();
        let logits = vec![5.0f32; 32 * 32];

        let no_obj = threshold_mask(0, &logits, 32, 32, &tf, 0.95, -0.5, &cfg, FrameTimings::default());
        assert_eq!(no_obj.status, TrackingStatus::Lost { reason: LostReason::NoObjectScore });
        assert_eq!(no_obj.mask.foreground_count(), 0);

        let low_iou = threshold_mask(1, &logits, 32, 32, &tf, 0.2, 4.0, &cfg, FrameTimings::default());
        assert_eq!(low_iou.status, TrackingStatus::LowConfidence);

        let neg_logits = vec![-5.0f32; 32 * 32];
        let empty = threshold_mask(2, &neg_logits, 32, 32, &tf, 0.9, 4.0, &cfg, FrameTimings::default());
        assert_eq!(empty.status, TrackingStatus::Lost { reason: LostReason::EmptyMask });

        let tracked = threshold_mask(3, &logits, 32, 32, &tf, 0.9, 4.0, &cfg, FrameTimings::default());
        assert_eq!(tracked.status, TrackingStatus::Tracked);
        assert_eq!(tracked.mask.foreground_count(), 1024);
    }

    #[test]
    fn erosion_shrinks_foreground_border() {
        let mut data = vec![0u8; 7 * 7];
        for y in 1..6 {
            for x in 1..6 {
                data[y * 7 + x] = 255;
            }
        }
        let m = Mask2D { width: 7, height: 7, data };
        let e = m.eroded(1);
        assert_eq!(e.foreground_count(), 9);
        assert!(e.is_foreground(3, 3));
        assert!(!e.is_foreground(1, 1));
    }

    #[test]
    fn fast_erosion_matches_brute_force_reference() {
        let (w, h) = (29usize, 23usize);
        let mut data = vec![0u8; w * h];
        for y in 0..h {
            for x in 0..w {
                if (x >= 2 && x <= 25 && y >= 1 && y <= 20) && !(x == 12 && y == 10) && !(x == 19 && y == 5) {
                    data[y * w + x] = 255;
                }
            }
        }
        let m = Mask2D { width: w as u32, height: h as u32, data };
        for r in [0usize, 1, 2, 4, 15] {
            let fast = m.eroded(r);
            let ri = r as isize;
            let mut ref_data = vec![0u8; w * h];
            for y in 0..h {
                for x in 0..w {
                    let mut keep = true;
                    'outer: for dy in -ri..=ri {
                        for dx in -ri..=ri {
                            let (xx, yy) = (x as isize + dx, y as isize + dy);
                            if xx < 0 || yy < 0 || xx >= w as isize || yy >= h as isize || m.data[yy as usize * w + xx as usize] <= 127 {
                                keep = false;
                                break 'outer;
                            }
                        }
                    }
                    if keep {
                        ref_data[y * w + x] = 255;
                    }
                }
            }
            assert_eq!(fast.data, ref_data, "mismatch at radius {r}");
        }
    }

    /// The plain single-threaded version the threaded one replaced.
    fn resample_reference(logits: &[f32], src_w: usize, src_h: usize, tf: &ImageTransform) -> Vec<f32> {
        let (dst_w, dst_h) = (tf.orig_width as usize, tf.orig_height as usize);
        let mut out = vec![0.0f32; dst_w * dst_h];
        if src_w == 0 || src_h == 0 || logits.len() < src_w * src_h {
            return out;
        }
        let sx_model = src_w as f32 / tf.model_size as f32;
        let sy_model = src_h as f32 / tf.model_size as f32;

        for y in 0..dst_h {
            let my = ((y as f32 + 0.5) * tf.scale_y + tf.pad_y) * sy_model - 0.5;
            let my_c = my.clamp(0.0, (src_h - 1) as f32);
            let y0 = my_c.floor() as usize;
            let y1 = (y0 + 1).min(src_h - 1);
            let wy = my_c - y0 as f32;

            for x in 0..dst_w {
                let mx = ((x as f32 + 0.5) * tf.scale_x + tf.pad_x) * sx_model - 0.5;
                let mx_c = mx.clamp(0.0, (src_w - 1) as f32);
                let x0 = mx_c.floor() as usize;
                let x1 = (x0 + 1).min(src_w - 1);
                let wx = mx_c - x0 as f32;

                let v00 = logits[y0 * src_w + x0];
                let v10 = logits[y0 * src_w + x1];
                let v01 = logits[y1 * src_w + x0];
                let v11 = logits[y1 * src_w + x1];
                let top = v00 + (v10 - v00) * wx;
                let bot = v01 + (v11 - v01) * wx;
                out[y * dst_w + x] = top + (bot - top) * wy;
            }
        }
        out
    }

    #[test]
    fn threaded_mask_is_exactly_the_reference_mask() {
        let size = 256usize;
        let logits: Vec<f32> = (0..size * size).map(|i| ((i % size) as f32 * 0.11).sin() * 6.0 + ((i / size) as f32 * 0.07).cos() * 5.0).collect();
        let cfg = PostprocessConfig::default();
        for (w, h) in [(1280u32, 1024u32), (640, 480), (256, 256), (31, 700)] {
            for mode in [ResizeMode::DirectResize, ResizeMode::Letterbox] {
                let tf = ImageTransform::new(w, h, size as u32, mode).unwrap();
                let reference = resample_reference(&logits, size, size, &tf);
                assert!(resample_mask_logits(&logits, size, size, &tf) == reference, "{w}x{h} {mode:?}");
                let mask = threshold_mask(0, &logits, size, size, &tf, 0.9, 4.0, &cfg, FrameTimings::default()).mask;
                assert!(mask.data.iter().zip(&reference).all(|(&m, &v)| (m == 255) == (v > cfg.mask_threshold)), "{w}x{h} {mode:?}");
            }
        }
        assert_eq!(resample_mask_logits(&[], 0, 0, &ImageTransform::new(8, 4, 8, ResizeMode::DirectResize).unwrap()), vec![0.0; 32]);
    }
}
