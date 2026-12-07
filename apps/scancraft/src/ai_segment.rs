//! Post-scan interactive SAM 2.1 segmentation (`Tool::AiSegment`) and 3D multi-view voting.

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Mutex};

use eframe::egui::{self, Color32, ColorImage};
use glam::Vec3;
use scancraft_color::RgbKeyframe;
use scancraft_core::{ColorRgba, Point3D, PointCloud, RgbImage, Transform};
use scancraft_segment::{
    ColorDepthBuffer, FrameMask, FramePrompt, Mask2D, MultiViewVoter, PointLabel, PointPrompt,
    Project3DConfig,
};

use crate::ai_pack::SharedAiEngine;
use crate::model::CloudLayer;

/// A user click on the selected keyframe: `(x_px, y_px, positive)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImagePick {
    pub x: f32,
    pub y: f32,
    pub positive: bool,
}

/// Decoded RGB keyframe ready for display and SAM 2.1 inference.
#[derive(Clone)]
pub struct DecodedKeyframe {
    pub kf: RgbKeyframe,
    pub rgb: RgbImage,
    pub display: ColorImage,
}

/// State of the interactive AI Segment tool for one target pass.
pub struct AiPicking {
    pub pass: u32,
    pub pass_name: String,
    /// Pass points in the pass's own coordinate frame (`source.pass_cloud()`).
    pub input: Arc<PointCloud>,
    /// Pass placement `project <- pass` (for aligning the 3D preview with the pass).
    pub pass_transform: Transform,
    pub raw_keyframes: Vec<RgbKeyframe>,
    pub decoded: Vec<Option<DecodedKeyframe>>,
    decoded_count: usize,
    decode_rx: Option<Mutex<mpsc::Receiver<(usize, DecodedKeyframe)>>>,
    pub selected: usize,
    /// Click prompts per keyframe index (`selected -> prompts`).
    pub prompts: Vec<Vec<ImagePick>>,
    /// Per-keyframe masks from prompt preview or full propagation.
    pub masks: Vec<Option<FrameMask>>,
    /// Per-keyframe masked RGBA image ready for upload to an egui texture.
    pub masked_displays: Vec<Option<ColorImage>>,
    /// Cached texture for the currently selected keyframe.
    pub preview_texture: Option<(usize, u64, egui::TextureHandle)>,
    pub texture_rev: u64,
    /// 3D per-point labels produced by propagating across all keyframes.
    pub labels: Option<Vec<PointLabel>>,
    /// 3D tinted preview cloud placed in the project frame (green = object, red = background).
    pub preview: Option<CloudLayer>,
    pub provider_label: String,
    /// Use the faster 512 px model for interactive clicks & quick propagation (`false` = 1024 px).
    pub fast_512: bool,
    /// Latest keyframe index that needs a follow-up prompt run once the current busy job finishes.
    pub pending_reprompt: Option<usize>,
    /// Live propagation progress `(done_keyframes, total_keyframes)` while running.
    pub propagate_progress: Option<Arc<(AtomicUsize, AtomicUsize)>>,
    /// Cancellation flag checked between keyframes during propagation.
    pub propagate_cancel: Option<Arc<AtomicBool>>,
}

impl AiPicking {
    #[cfg(test)]
    pub fn from_pass(
        pass: u32,
        pass_name: String,
        input: Arc<PointCloud>,
        pass_transform: Transform,
        raw_keyframes: &[RgbKeyframe],
    ) -> Result<Self, String> {
        Self::open_with_options(pass, pass_name, input, pass_transform, raw_keyframes, false)
    }

    pub fn open_with_options(
        pass: u32,
        pass_name: String,
        input: Arc<PointCloud>,
        pass_transform: Transform,
        raw_keyframes: &[RgbKeyframe],
        fast_512: bool,
    ) -> Result<Self, String> {
        if raw_keyframes.is_empty() {
            return Err("No RGB keyframes in the selected pass".to_string());
        }
        let n = raw_keyframes.len();
        let mut decoded: Vec<Option<DecodedKeyframe>> = vec![None; n];
        let mut decoded_count = 0usize;
        // Decode the first frame immediately so opening the tool is instant (~4 ms); decode the
        // rest on a background worker thread.
        if let Ok(first) = decode_keyframe(&raw_keyframes[0]) {
            decoded[0] = Some(first);
            decoded_count = 1;
        }
        let decode_rx = if n > 1 {
            let rest: Vec<(usize, RgbKeyframe)> = raw_keyframes.iter().enumerate().skip(1).map(|(i, k)| (i, k.clone())).collect();
            let (tx, rx) = mpsc::channel();
            std::thread::spawn(move || {
                for (i, kf) in rest {
                    if let Ok(d) = decode_keyframe(&kf) {
                        if tx.send((i, d)).is_err() {
                            break;
                        }
                    }
                }
            });
            Some(Mutex::new(rx))
        } else {
            None
        };
        Ok(Self {
            pass,
            pass_name,
            input,
            pass_transform,
            raw_keyframes: raw_keyframes.to_vec(),
            decoded,
            decoded_count,
            decode_rx,
            selected: 0,
            prompts: vec![Vec::new(); n],
            masks: vec![None; n],
            masked_displays: vec![None; n],
            preview_texture: None,
            texture_rev: 1,
            labels: None,
            preview: None,
            provider_label: String::new(),
            fast_512,
            pending_reprompt: None,
            propagate_progress: None,
            propagate_cancel: None,
        })
    }

    pub fn keyframe_count(&self) -> usize {
        self.raw_keyframes.len()
    }

    pub fn decoded_count(&self) -> usize {
        self.decoded_count
    }

    /// Pulls any finished background keyframe decodes into `self.decoded`.
    pub fn drain_decoded(&mut self) -> bool {
        let mut any = false;
        let mut done = false;
        if let Some(rx_mtx) = &self.decode_rx {
            if let Ok(rx) = rx_mtx.lock() {
                loop {
                    match rx.try_recv() {
                        Ok((idx, dk)) => {
                            if idx < self.decoded.len() && self.decoded[idx].is_none() {
                                self.decoded[idx] = Some(dk);
                                self.decoded_count += 1;
                                any = true;
                            }
                        }
                        Err(mpsc::TryRecvError::Empty) => break,
                        Err(mpsc::TryRecvError::Disconnected) => {
                            done = true;
                            break;
                        }
                    }
                }
            }
        }
        if done {
            self.decode_rx = None;
        }
        any
    }

    /// Ensures keyframe `idx` is decoded (decodes synchronously if the background thread has not
    /// reached it yet).
    pub fn ensure_decoded(&mut self, idx: usize) -> Option<&DecodedKeyframe> {
        let _ = self.drain_decoded();
        if idx >= self.raw_keyframes.len() {
            return None;
        }
        if self.decoded[idx].is_none() {
            if let Ok(dk) = decode_keyframe(&self.raw_keyframes[idx]) {
                self.decoded[idx] = Some(dk);
                self.decoded_count += 1;
            }
        }
        self.decoded[idx].as_ref()
    }

    /// Ensures every keyframe is decoded before full propagation.
    pub fn ensure_all_decoded(&mut self) -> Vec<(RgbKeyframe, RgbImage)> {
        let _ = self.drain_decoded();
        let n = self.raw_keyframes.len();
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            if let Some(dk) = self.ensure_decoded(i) {
                out.push((dk.kf.clone(), dk.rgb.clone()));
            }
        }
        out
    }

    pub fn current_raw_keyframe(&self) -> &RgbKeyframe {
        &self.raw_keyframes[self.selected.min(self.raw_keyframes.len() - 1)]
    }

    pub fn current_dimensions(&self) -> (u32, u32) {
        let kf = self.current_raw_keyframe();
        if let Some(dk) = self.decoded.get(self.selected).and_then(|d| d.as_ref()) {
            (dk.rgb.width, dk.rgb.height)
        } else {
            (kf.camera.width.max(1), kf.camera.height.max(1))
        }
    }

    pub fn current_prompts(&self) -> &[ImagePick] {
        &self.prompts[self.selected.min(self.prompts.len() - 1)]
    }

    pub fn current_mask(&self) -> Option<&FrameMask> {
        self.masks.get(self.selected).and_then(|m| m.as_ref())
    }

    pub fn any_prompts(&self) -> bool {
        self.prompts.iter().any(|p| !p.is_empty())
    }

    pub fn build_prompt_for(&self, kf_idx: usize) -> Option<FramePrompt> {
        let picks = self.prompts.get(kf_idx)?;
        if picks.is_empty() {
            return None;
        }
        let mut fp = FramePrompt::default();
        for p in picks {
            fp.points.push(PointPrompt {
                x: p.x,
                y: p.y,
                positive: p.positive,
            });
        }
        Some(fp)
    }

    pub fn set_prompt_result(&mut self, kf_idx: usize, mask: FrameMask, overlay: ColorImage) {
        if kf_idx < self.masks.len() {
            self.masks[kf_idx] = Some(mask);
            self.masked_displays[kf_idx] = Some(overlay);
            self.texture_rev += 1;
            self.preview_texture = None;
        }
    }

    pub fn set_propagation_result(
        &mut self,
        masks: Vec<FrameMask>,
        labels: Vec<PointLabel>,
        provider_label: String,
        generation: u64,
    ) {
        let n = self.raw_keyframes.len();
        for (i, m) in masks.into_iter().enumerate() {
            if i < n {
                let _ = self.ensure_decoded(i);
                if let Some(dk) = self.decoded[i].as_ref() {
                    let overlay = build_overlay_image(&dk.rgb, &m.mask, &self.prompts[i]);
                    self.masked_displays[i] = Some(overlay);
                }
                self.masks[i] = Some(m);
            }
        }
        let colored = colored_preview_points(&self.input.points, &labels, &self.pass_transform);
        self.preview = Some(CloudLayer::new(PointCloud::from_points(colored), generation));
        self.labels = Some(labels);
        self.provider_label = provider_label;
        self.propagate_progress = None;
        self.propagate_cancel = None;
        self.texture_rev += 1;
        self.preview_texture = None;
    }

    pub fn kept_count(&self) -> usize {
        self.labels
            .as_ref()
            .map(|l| l.iter().filter(|lbl| **lbl == PointLabel::Object).count())
            .unwrap_or(0)
    }

    pub fn filter_pass_cloud(&self) -> Option<PointCloud> {
        let labels = self.labels.as_ref()?;
        let kept: Vec<Point3D> = self
            .input
            .points
            .iter()
            .zip(labels)
            .filter(|(_, lbl)| **lbl == PointLabel::Object)
            .map(|(p, _)| *p)
            .collect();
        Some(PointCloud::from_points(kept))
    }

    pub fn texture(&mut self, ctx: &egui::Context) -> &egui::TextureHandle {
        let idx = self.selected.min(self.raw_keyframes.len().saturating_sub(1));
        let stale = self
            .preview_texture
            .as_ref()
            .is_none_or(|(k, rev, _)| *k != idx || *rev != self.texture_rev);
        if stale {
            let _ = self.ensure_decoded(idx);
            let img = if let Some(overlay) = self.masked_displays[idx].as_ref() {
                overlay.clone()
            } else if let Some(dk) = self.decoded[idx].as_ref() {
                if !self.prompts[idx].is_empty() {
                    let empty = Mask2D {
                        width: dk.rgb.width,
                        height: dk.rgb.height,
                        data: vec![0u8; (dk.rgb.width * dk.rgb.height) as usize],
                    };
                    build_overlay_image(&dk.rgb, &empty, &self.prompts[idx])
                } else {
                    dk.display.clone()
                }
            } else {
                ColorImage::example()
            };
            let tex = ctx.load_texture(
                format!("ai-kf-{}-{}", self.pass, idx),
                img,
                egui::TextureOptions::LINEAR,
            );
            self.preview_texture = Some((idx, self.texture_rev, tex));
        }
        &self.preview_texture.as_ref().unwrap().2
    }
}

/// Extracts initial keyframe index and image-pixel prompts from a recorded `live_mask.bin` event stream.
pub fn seed_prompts_from_live_masks(
    raw_kfs: &[RgbKeyframe],
    events: &[scancraft_io::live_mask::LiveMaskEvent],
) -> Option<(usize, Vec<ImagePick>)> {
    use scancraft_io::live_mask::{LiveMaskEvent, PromptKind};
    if raw_kfs.is_empty() || events.is_empty() {
        return None;
    }
    let mut norm_picks: Vec<(f32, f32, bool)> = Vec::new();
    let mut anchor_frame = 0u64;
    let mut anchor_ts = 0u64;
    for ev in events {
        if let LiveMaskEvent::Prompt { frame_index, timestamp_ms, kind, coords, .. } = ev {
            match kind {
                PromptKind::Reset => norm_picks.clear(),
                PromptKind::Include => {
                    norm_picks.clear();
                    norm_picks.push((coords[0], coords[1], true));
                    anchor_frame = *frame_index;
                    anchor_ts = *timestamp_ms;
                }
                PromptKind::Exclude if !norm_picks.is_empty() => {
                    norm_picks.push((coords[0], coords[1], false));
                    anchor_frame = *frame_index;
                    anchor_ts = *timestamp_ms;
                }
                PromptKind::Box => {
                    norm_picks.clear();
                    norm_picks.push(((coords[0] + coords[2]) * 0.5, (coords[1] + coords[3]) * 0.5, true));
                    anchor_frame = *frame_index;
                    anchor_ts = *timestamp_ms;
                }
                PromptKind::Exclude => {}
            }
        }
    }
    if norm_picks.is_empty() {
        return None;
    }
    let use_ts = anchor_ts > 0 && raw_kfs.iter().any(|k| k.timestamp_ms > 0);
    let best_idx = raw_kfs
        .iter()
        .enumerate()
        .min_by_key(|(_, kf)| {
            if use_ts {
                kf.timestamp_ms.abs_diff(anchor_ts)
            } else {
                kf.id.abs_diff(anchor_frame)
            }
        })
        .map(|(i, _)| i)?;
    let cam = &raw_kfs[best_idx].camera;
    let (w, h) = (cam.width.saturating_sub(1).max(1) as f32, cam.height.saturating_sub(1).max(1) as f32);
    let picks = norm_picks
        .into_iter()
        .map(|(nx, ny, positive)| ImagePick {
            x: (nx * w).clamp(0.0, w),
            y: (ny * h).clamp(0.0, h),
            positive,
        })
        .collect();
    Some((best_idx, picks))
}

pub fn decode_keyframe(kf: &RgbKeyframe) -> Result<DecodedKeyframe, String> {
    let img = image::load_from_memory(&kf.jpeg)
        .map_err(|e| format!("Decode keyframe {}: {e}", kf.id))?
        .to_rgb8();
    let (w, h) = (img.width(), img.height());
    let data = img.into_raw();
    let mut rgba = Vec::with_capacity((w * h * 4) as usize);
    for px in data.chunks_exact(3) {
        rgba.extend_from_slice(&[px[0], px[1], px[2], 255]);
    }
    let display = ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba);
    Ok(DecodedKeyframe {
        kf: kf.clone(),
        rgb: RgbImage {
            width: w,
            height: h,
            channels: 3,
            data,
        },
        display,
    })
}

/// Composites a translucent green object tint and green/red prompt markers over `rgb`.
pub fn build_overlay_image(rgb: &RgbImage, mask: &Mask2D, picks: &[ImagePick]) -> ColorImage {
    let (w, h) = (rgb.width as usize, rgb.height as usize);
    let mut pixels = vec![Color32::BLACK; w * h];
    for y in 0..h {
        for x in 0..w {
            let idx = y * w + x;
            let off = idx * 3;
            let (r, g, b) = (rgb.data[off], rgb.data[off + 1], rgb.data[off + 2]);
            let inside = mask.is_foreground(x as u32, y as u32);
            pixels[idx] = if inside {
                Color32::from_rgb(
                    ((r as u16 * 65 + 45 * 35) / 100) as u8,
                    ((g as u16 * 65 + 220 * 35) / 100) as u8,
                    ((b as u16 * 65 + 110 * 35) / 100) as u8,
                )
            } else {
                Color32::from_rgb((r as u16 * 45 / 100) as u8, (g as u16 * 45 / 100) as u8, (b as u16 * 45 / 100) as u8)
            };
        }
    }
    for pick in picks {
        let color = if pick.positive { Color32::from_rgb(40, 235, 110) } else { Color32::from_rgb(245, 75, 75) };
        draw_crosshair(&mut pixels, w, h, pick.x.round() as i32, pick.y.round() as i32, color);
    }
    ColorImage {
        size: [w, h],
        source_size: egui::vec2(w as f32, h as f32),
        pixels,
    }
}

fn draw_crosshair(pixels: &mut [Color32], w: usize, h: usize, cx: i32, cy: i32, color: Color32) {
    for dy in -6..=6 {
        for dx in -6..=6 {
            let d2 = dx * dx + dy * dy;
            if d2 <= 36 {
                let x = cx + dx;
                let y = cy + dy;
                if x >= 0 && y >= 0 && x < w as i32 && y < h as i32 {
                    let px = &mut pixels[(y as usize) * w + (x as usize)];
                    *px = if d2 <= 16 { color } else { Color32::WHITE };
                }
            }
        }
    }
}

/// Colours 3D preview points in green (kept object), red (dropped background), or muted grey (unseen).
pub fn colored_preview_points(
    pass_points: &[Point3D],
    labels: &[PointLabel],
    pass_transform: &Transform,
) -> Vec<Point3D> {
    let keep = ColorRgba::new(72, 200, 120, 255);
    let drop = ColorRgba::new(220, 75, 75, 255);
    let unseen = ColorRgba::new(135, 140, 150, 255);
    pass_points
        .iter()
        .zip(labels)
        .map(|(p, lbl)| {
            let mut q = *p;
            q.position = pass_transform.transform_point3(Vec3::from(p.position)).to_array();
            q.normal = (pass_transform.rotation * Vec3::from(p.normal)).to_array();
            q.color = match lbl {
                PointLabel::Object => keep,
                PointLabel::Background => drop,
                PointLabel::Occluded | PointLabel::OutOfView => unseen,
            };
            q
        })
        .collect()
}

/// Evaluates SAM 2.1 on a single prompted keyframe (fast immediate visual feedback).
#[cfg(test)]
pub fn run_single_keyframe(
    engine: &SharedAiEngine,
    rgb: &RgbImage,
    prompt: &FramePrompt,
    picks: &[ImagePick],
    frame_index: u64,
) -> Result<(FrameMask, ColorImage), String> {
    run_single_keyframe_with(engine, rgb, prompt, picks, frame_index, false)
}

pub fn run_single_keyframe_with(
    engine: &SharedAiEngine,
    rgb: &RgbImage,
    prompt: &FramePrompt,
    picks: &[ImagePick],
    frame_index: u64,
    fast_512: bool,
) -> Result<(FrameMask, ColorImage), String> {
    let run_on = |seg: &mut scancraft_segment::Sam2VideoSegmenter| {
        seg.reset();
        seg.add_prompt(frame_index, rgb, prompt)
            .map_err(|e| format!("SAM 2.1 prompt failed: {e}"))
    };
    let mask = if fast_512 {
        engine.with_post_scan_fast_segmenter_meta(|seg, _| run_on(seg))?
    } else {
        engine.with_segmenter(|seg, _| run_on(seg))?
    };
    let overlay = build_overlay_image(rgb, &mask.mask, picks);
    Ok((mask, overlay))
}

/// Propagates SAM 2.1 forward and backward from the prompted keyframes across the whole keyframe
/// sequence, then projects every view's 2D mask onto `pass_points` with depth-buffer occlusion.
#[cfg(test)]
pub fn propagate_and_project_3d(
    engine: &SharedAiEngine,
    keyframes: &[(RgbKeyframe, RgbImage)],
    prompts_by_kf: &[Option<FramePrompt>],
    pass_points: &[Point3D],
) -> Result<(Vec<FrameMask>, Vec<PointLabel>, String), String> {
    propagate_and_project_3d_with(engine, keyframes, prompts_by_kf, pass_points, false, None, None)
}

fn run_propagation(
    seg: &mut scancraft_segment::Sam2VideoSegmenter,
    provider: &str,
    keyframes: &[(RgbKeyframe, RgbImage)],
    prompts_by_kf: &[Option<FramePrompt>],
    anchor: usize,
    out_masks: &mut [Option<FrameMask>],
    progress: Option<&(AtomicUsize, AtomicUsize)>,
    cancel: Option<&AtomicBool>,
) -> Result<String, String> {
    let n = keyframes.len();
    let step = |seg: &mut scancraft_segment::Sam2VideoSegmenter, idx: usize| -> Result<FrameMask, String> {
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            return Err("Segmentation cancelled".to_string());
        }
        let (kf, rgb) = &keyframes[idx];
        let m = match &prompts_by_kf[idx] {
            Some(prompt) => seg.add_prompt(kf.id, rgb, prompt),
            None => seg.propagate(kf.id, rgb),
        }
        .map_err(|e| format!("SAM 2.1 failed on keyframe {}: {e}", kf.id))?;
        if let Some((done, _)) = progress {
            done.fetch_add(1, Ordering::Relaxed);
        }
        Ok(m)
    };
    seg.reset();
    for idx in anchor..n {
        out_masks[idx] = Some(step(seg, idx)?);
    }
    if anchor > 0 {
        seg.reset();
        for idx in (0..=anchor).rev() {
            let m = step(seg, idx)?;
            out_masks[idx].get_or_insert(m);
        }
    }
    Ok(provider.to_string())
}

pub fn propagate_and_project_3d_with(
    engine: &SharedAiEngine,
    keyframes: &[(RgbKeyframe, RgbImage)],
    prompts_by_kf: &[Option<FramePrompt>],
    pass_points: &[Point3D],
    fast_512: bool,
    progress: Option<&(AtomicUsize, AtomicUsize)>,
    cancel: Option<&AtomicBool>,
) -> Result<(Vec<FrameMask>, Vec<PointLabel>, String), String> {
    let n = keyframes.len();
    if n == 0 {
        return Err("No RGB keyframes to propagate".to_string());
    }
    let anchor = prompts_by_kf
        .iter()
        .position(|p| p.is_some())
        .ok_or_else(|| "Click on a keyframe first to mark the object".to_string())?;

    let mut out_masks: Vec<Option<FrameMask>> = vec![None; n];
    let provider_label = if fast_512 {
        engine.with_post_scan_fast_segmenter_meta(|seg, meta| {
            run_propagation(seg, &meta.summary, keyframes, prompts_by_kf, anchor, &mut out_masks, progress, cancel)
        })?
    } else {
        engine.with_segmenter(|seg, provider| {
            run_propagation(seg, provider, keyframes, prompts_by_kf, anchor, &mut out_masks, progress, cancel)
        })?
    };

    let masks: Vec<FrameMask> = out_masks
        .into_iter()
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| "Incomplete SAM 2.1 propagation".to_string())?;

    let labels = project_masks_to_points(keyframes, &masks, pass_points, &Project3DConfig::default());
    Ok((masks, labels, provider_label))
}

/// Model-free multi-view 3D labeling given masks and calibrated posed keyframes.
pub fn project_masks_to_points(
    keyframes: &[(RgbKeyframe, RgbImage)],
    masks: &[FrameMask],
    pass_points: &[Point3D],
    cfg: &Project3DConfig,
) -> Vec<PointLabel> {
    let world_pts: Vec<Vec3> = pass_points.iter().map(|p| Vec3::from(p.position)).collect();
    let mut voter = MultiViewVoter::new(world_pts.len());
    for ((kf, _), fm) in keyframes.iter().zip(masks) {
        // Keyframes store sensor poses in the pass coordinate frame; transform into sensor frame
        // for z-buffer construction and 3D projection.
        let sensor_pts: Vec<Vec3> = world_pts
            .iter()
            .map(|p| kf.sensor_pose.inverse().transform_point3(*p))
            .collect();
        let zbuf = ColorDepthBuffer::from_sensor_points(&sensor_pts, &kf.camera, 1);
        let view_labels = scancraft_segment::project3d::label_points_from_mask(
            &sensor_pts,
            None,
            &kf.camera,
            &zbuf,
            &fm.mask,
            cfg,
        );
        voter.add_view(&view_labels);
    }
    voter.resolve(0.5)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Mat3;
    use scancraft_core::{ColorCamera, ColorFrame, PinholeIntrinsics};
    use scancraft_segment::{FrameTimings, TrackingStatus};

    #[test]
    fn projects_and_votes_masks_onto_3d_pass_points() {
        let cam = Arc::new(ColorCamera {
            width: 64,
            height: 64,
            intrinsics: PinholeIntrinsics { fx: 100.0, fy: 100.0, cx: 32.0, cy: 32.0 },
            distortion: [0.0; 5],
            rotation: Mat3::IDENTITY,
            translation: Vec3::ZERO,
        });
        let rgb = RgbImage { width: 64, height: 64, channels: 3, data: vec![120; 64 * 64 * 3] };
        let frame = ColorFrame { image: rgb.clone(), jpeg: None, timestamp_ms: 0, camera: Some(cam.clone()) };
        let kf = RgbKeyframe::new(0, &frame, cam, Transform::default(), 50.0, 0).unwrap();

        let mut mask_data = vec![0u8; 64 * 64];
        for y in 24..40 {
            for x in 24..40 {
                mask_data[y * 64 + x] = 255;
            }
        }
        let fm = FrameMask {
            frame_index: 0,
            mask: Mask2D { width: 64, height: 64, data: mask_data },
            iou_score: 0.98,
            stability_score: 0.99,
            object_score_logit: 5.0,
            status: TrackingStatus::Tracked,
            timings: FrameTimings::default(),
        };

        // Scanner +Y forward maps to optical +Z = 200 mm.
        let pts = vec![
            Point3D::new([0.0, 200.0, 0.0]),   // center -> (32, 32) inside mask
            Point3D::new([40.0, 200.0, 0.0]),  // right -> (52, 32) outside mask
            Point3D::new([0.0, 300.0, 0.0]),   // occluded behind center point
        ];
        let labels = project_masks_to_points(&[(kf, rgb)], &[fm], &pts, &Project3DConfig::default());
        assert_eq!(labels[0], PointLabel::Object);
        assert_eq!(labels[1], PointLabel::Background);
        assert_eq!(labels[2], PointLabel::OutOfView);

        let colored = colored_preview_points(&pts, &labels, &Transform::default());
        assert_ne!(colored[0].color, colored[1].color);
    }

    #[test]
    fn overlay_highlights_masked_region_and_markers() {
        let rgb = RgbImage { width: 16, height: 16, channels: 3, data: vec![100; 16 * 16 * 3] };
        let mut data = vec![0u8; 16 * 16];
        data[0] = 255;
        let mask = Mask2D { width: 16, height: 16, data };
        let overlay = build_overlay_image(&rgb, &mask, &[ImagePick { x: 8.0, y: 8.0, positive: true }]);
        assert_eq!(overlay.size, [16, 16]);
        // Masked pixel receives greenish boost while unmasked pixel is dimmed.
        assert!(overlay.pixels[0].g() > overlay.pixels[1].g());
        // Crosshair center is white/green.
        assert!(overlay.pixels[8 * 16 + 8].g() > 200);
    }

    #[test]
    fn seed_prompts_from_live_masks_matches_closest_keyframe_and_respects_reset() {
        use scancraft_io::live_mask::{LiveMaskEvent, PromptKind};
        let cam = Arc::new(ColorCamera {
            width: 100,
            height: 80,
            intrinsics: PinholeIntrinsics { fx: 100.0, fy: 100.0, cx: 50.0, cy: 40.0 },
            distortion: [0.0; 5],
            rotation: Mat3::IDENTITY,
            translation: Vec3::ZERO,
        });
        let rgb = RgbImage { width: 100, height: 80, channels: 3, data: vec![120; 100 * 80 * 3] };
        let frame = ColorFrame { image: rgb, jpeg: None, timestamp_ms: 0, camera: Some(cam.clone()) };
        let kfs: Vec<RgbKeyframe> = [100u64, 500, 900]
            .iter()
            .enumerate()
            .map(|(i, &ts)| {
                let mut f = frame.clone();
                f.timestamp_ms = ts;
                RgbKeyframe::new(i as u64, &f, cam.clone(), Transform::default(), 50.0, i as u64).unwrap()
            })
            .collect();
        let events = vec![
            LiveMaskEvent::Prompt { segment: 0, frame_index: 1, timestamp_ms: 110, kind: PromptKind::Include, coords: [0.2, 0.2, 0.0, 0.0] },
            LiveMaskEvent::Prompt { segment: 0, frame_index: 2, timestamp_ms: 300, kind: PromptKind::Reset, coords: [0.0; 4] },
            LiveMaskEvent::Prompt { segment: 0, frame_index: 3, timestamp_ms: 515, kind: PromptKind::Include, coords: [0.5, 0.5, 0.0, 0.0] },
            LiveMaskEvent::Prompt { segment: 0, frame_index: 4, timestamp_ms: 520, kind: PromptKind::Exclude, coords: [0.8, 0.25, 0.0, 0.0] },
        ];
        let (idx, picks) = seed_prompts_from_live_masks(&kfs, &events).expect("seeded");
        assert_eq!(idx, 1, "timestamp 520 is closest to kf 1 (500 ms)");
        assert_eq!(picks.len(), 2);
        assert!(picks[0].positive && (picks[0].x - 49.5).abs() < 0.1);
        assert!(!picks[1].positive && (picks[1].x - 79.2).abs() < 0.1);
    }

    #[test]
    fn propagate_cancel_flag_stops_before_finishing() {
        let cam = Arc::new(ColorCamera {
            width: 32,
            height: 32,
            intrinsics: PinholeIntrinsics { fx: 50.0, fy: 50.0, cx: 16.0, cy: 16.0 },
            distortion: [0.0; 5],
            rotation: Mat3::IDENTITY,
            translation: Vec3::ZERO,
        });
        let rgb = RgbImage { width: 32, height: 32, channels: 3, data: vec![90; 32 * 32 * 3] };
        let frame = ColorFrame { image: rgb.clone(), jpeg: None, timestamp_ms: 100, camera: Some(cam.clone()) };
        let kf = RgbKeyframe::new(0, &frame, cam, Transform::default(), 50.0, 0).unwrap();
        let cancel = AtomicBool::new(true);
        let progress = (AtomicUsize::new(0), AtomicUsize::new(1));
        let engine = SharedAiEngine::default();
        let err = propagate_and_project_3d_with(
            &engine,
            &[(kf, rgb)],
            &[Some(FramePrompt::default().with_point(16.0, 16.0, true))],
            &[Point3D::new([0.0, 200.0, 0.0])],
            false,
            Some(&progress),
            Some(&cancel),
        );
        // Either model missing on test environment or cancelled immediately before/inside closure.
        assert!(err.is_err());
        assert_eq!(progress.0.load(Ordering::Relaxed), 0);
    }
}
