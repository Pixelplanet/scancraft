//! AI Object in Clean (`Tool::AiSegment`): finding the clicked object in a pass's colour pictures
//! (SAM 2.1) and voting the pictures' masks onto the pass's points. What the app does with it is
//! in `ai_object.rs`.

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Mutex};

use eframe::egui::{self, Color32, ColorImage};
use glam::Vec3;
use scancraft_color::RgbKeyframe;
use scancraft_core::{Point3D, PointCloud, RgbImage, Transform};
use scancraft_render::GpuPoint;
use scancraft_segment::{
    ColorDepthBuffer, FrameMask, FramePrompt, Mask2D, MultiViewVoter, PointLabel, PointPrompt,
    Project3DConfig, Sam2VideoSegmenter,
};

use crate::ai_pack::SharedAiEngine;

/// A user click on the selected keyframe: `(x_px, y_px, positive)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImagePick {
    pub x: f32,
    pub y: f32,
    pub positive: bool,
    /// The opposite corner, where a box round the object was drawn instead of a click.
    pub corner: Option<[f32; 2]>,
}

/// Decoded RGB keyframe ready for display and SAM 2.1 inference.
#[derive(Clone)]
pub struct DecodedKeyframe {
    pub kf: RgbKeyframe,
    pub rgb: Arc<RgbImage>,
    pub display: ColorImage,
}

/// What looks for the object in the pictures: the loaded SAM 2.1 models, or a stand-in in tests.
pub trait PictureFinder: Send + Sync {
    /// Runs `job` with the loaded models (`fast`: the smaller ones); the text says what they run on.
    fn with_session(&self, fast: bool, job: &mut dyn FnMut(&mut dyn PictureSession, &str) -> Result<(), RunEnd>) -> Result<(), RunEnd>;
    /// Loads the models in the background, so the first click does not wait for them.
    fn warm_up(self: Arc<Self>, fast: bool);
}

/// One look through a pass's pictures; it remembers the object between them until `reset`.
pub trait PictureSession {
    fn reset(&mut self);
    /// The object at the clicks in `prompt`.
    fn clicked(&mut self, id: u64, picture: &RgbImage, prompt: &FramePrompt) -> Result<FrameMask, String>;
    /// The same object in the next picture.
    fn follow(&mut self, id: u64, picture: &RgbImage) -> Result<FrameMask, String>;
}

struct SamSession<'a>(&'a mut Sam2VideoSegmenter);

impl PictureSession for SamSession<'_> {
    fn reset(&mut self) {
        self.0.reset();
    }
    fn clicked(&mut self, id: u64, picture: &RgbImage, prompt: &FramePrompt) -> Result<FrameMask, String> {
        self.0.add_prompt(id, picture, prompt).map_err(|e| e.to_string())
    }
    fn follow(&mut self, id: u64, picture: &RgbImage) -> Result<FrameMask, String> {
        self.0.propagate(id, picture).map_err(|e| e.to_string())
    }
}

impl PictureFinder for SharedAiEngine {
    fn with_session(&self, fast: bool, job: &mut dyn FnMut(&mut dyn PictureSession, &str) -> Result<(), RunEnd>) -> Result<(), RunEnd> {
        let ran = if fast {
            self.with_post_scan_fast_segmenter_meta(|seg, meta| Ok(job(&mut SamSession(seg), &meta.summary)))
        } else {
            self.with_segmenter(|seg, provider| Ok(job(&mut SamSession(seg), provider)))
        };
        ran.unwrap_or_else(|detail| Err(RunEnd::NotStarted(detail)))
    }

    fn warm_up(self: Arc<Self>, fast: bool) {
        let load = move || {
            if let Err(e) = self.with_session(fast, &mut |_, _| Ok(())) {
                log::debug!("AI Object: loading the models ahead failed: {e:?}");
            }
        };
        std::thread::Builder::new().name("scancraft-ai-object-warmup".into()).spawn(load).ok();
    }
}

/// Why looking for the object ended without a result.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RunEnd {
    Cancelled,
    /// The models did not load (the raw reason).
    NotStarted(String),
    /// A picture could not be looked at (the raw reason).
    Failed(String),
}

impl RunEnd {
    /// What the user reads; the raw reason goes into Details.
    pub fn message(&self) -> &'static str {
        match self {
            RunEnd::Cancelled => "Stopped: the pictures are not all checked",
            RunEnd::NotStarted(_) => "The AI could not start",
            RunEnd::Failed(_) => "The AI could not look at the pictures",
        }
    }

    pub fn detail(&self) -> &str {
        match self {
            RunEnd::Cancelled => "",
            RunEnd::NotStarted(e) | RunEnd::Failed(e) => e,
        }
    }
}

/// How far a run through all pictures is.
#[derive(Debug, Default)]
pub struct RunProgress {
    pub done: AtomicUsize,
    /// The pictures are done and their votes go onto the points.
    pub marking: AtomicBool,
}

/// A running job of the tool.
pub struct AiRun {
    /// Tells its result from that of an older run (also one of a tool closed meanwhile).
    pub id: u64,
    /// All pictures (`false`: only the clicked one).
    pub all: bool,
    pub cancel: Arc<AtomicBool>,
    pub progress: Arc<RunProgress>,
}

impl AiRun {
    fn new(all: bool) -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(1);
        Self { id: NEXT.fetch_add(1, Ordering::Relaxed), all, cancel: Arc::default(), progress: Arc::default() }
    }
}

/// What the tool does as soon as the app is free.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Look for the object at the clicks in this picture.
    Look(usize),
    /// Find it in all pictures and mark the points.
    All,
}

/// The object as found in all pictures, on the pass's points.
pub struct FoundObject {
    /// One mask per picture (`None`: the picture cannot be read).
    pub masks: Vec<Option<FrameMask>>,
    /// One label per point of the pass.
    pub labels: Vec<PointLabel>,
    /// What the AI ran on, for Details.
    pub provider: String,
}

/// [`FoundObject`] as the card and the view show it.
pub struct ShownObject {
    pub labels: Vec<PointLabel>,
    /// The pass in its own colours with everything Keep Object deletes marked (drawn red).
    pub layer: Arc<Vec<GpuPoint>>,
    pub generation: u64,
    pub provider: String,
    pub kept: usize,
    /// Deleted points no picture shows (hidden, out of view, or only in pictures without the object).
    pub unseen: usize,
    pub pictures: usize,
    /// Pictures the object was found in; the others have no vote.
    pub found_in: usize,
}

impl ShownObject {
    pub fn deleted(&self) -> usize {
        self.labels.len() - self.kept
    }

    /// The object is missing in more than half of the pictures.
    pub fn mostly_lost(&self) -> bool {
        (self.pictures - self.found_in) * 2 > self.pictures
    }
}

/// What the card says the tool is doing.
#[derive(Debug, PartialEq)]
pub enum AiState {
    NeedsClick,
    /// Looking at the clicked picture (or about to).
    Looking,
    Checking { done: usize, total: usize },
    Marking,
    Stopping,
    /// Cancelled or failed; Try Again goes on.
    Stopped(RunEnd),
    Found,
}

/// State of the interactive AI Object tool for one target pass.
pub struct AiPicking {
    pub pass: u32,
    pub pass_name: String,
    /// Pass points in the pass's own coordinate frame (`source.pass_cloud()`).
    pub input: Arc<PointCloud>,
    /// The same points as the view shows them (project frame, scanner colours).
    shown: Arc<PointCloud>,
    pub raw_keyframes: Vec<RgbKeyframe>,
    pub decoded: Vec<Option<DecodedKeyframe>>,
    decoded_count: usize,
    decode_rx: Option<Mutex<mpsc::Receiver<(usize, DecodedKeyframe)>>>,
    pub selected: usize,
    /// Click prompts per picture.
    pub prompts: Vec<Vec<ImagePick>>,
    /// The clicks in their order: the picture and how many prompt points the click added.
    clicks: Vec<(usize, usize)>,
    /// Mask per picture, from the click's own look or the run through all pictures.
    pub masks: Vec<Option<FrameMask>>,
    /// Cached texture for the selected picture.
    pub preview_texture: Option<(usize, u64, egui::TextureHandle)>,
    pub texture_rev: u64,
    /// The object in all pictures, for the clicks as they are now.
    pub found: Option<ShownObject>,
    /// Use the faster, smaller models.
    pub fast_512: bool,
    pub run: Option<AiRun>,
    pub next: Option<Step>,
    /// Why the work stopped before a result, and the step Try Again goes on with.
    pub stopped: Option<(RunEnd, Step)>,
    /// The last click found nothing and was taken back.
    pub nothing_there: bool,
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
        Self::open(pass, pass_name, input, None, pass_transform, raw_keyframes, false, 0)
    }

    /// `shown` is the pass as the view has it, used when it holds the same points; `first` the
    /// picture to start on (read at once, the others in the background).
    #[allow(clippy::too_many_arguments)]
    pub fn open(
        pass: u32,
        pass_name: String,
        input: Arc<PointCloud>,
        shown: Option<Arc<PointCloud>>,
        pass_transform: Transform,
        raw_keyframes: &[RgbKeyframe],
        fast_512: bool,
        first: usize,
    ) -> Result<Self, String> {
        if raw_keyframes.is_empty() {
            return Err("This pass has no colour pictures".to_string());
        }
        let n = raw_keyframes.len();
        let first = first.min(n - 1);
        let shown = shown.filter(|s| s.len() == input.len()).unwrap_or_else(|| {
            let placed = input.points.iter().map(|p| {
                let mut q = *p;
                q.position = pass_transform.transform_point3(Vec3::from(p.position)).to_array();
                q.normal = (pass_transform.rotation * Vec3::from(p.normal)).to_array();
                q
            });
            Arc::new(PointCloud::from_points(placed.collect()))
        });
        let mut picking = Self {
            pass,
            pass_name,
            input,
            shown,
            raw_keyframes: raw_keyframes.to_vec(),
            decoded: vec![None; n],
            decoded_count: 0,
            decode_rx: None,
            selected: first,
            prompts: vec![Vec::new(); n],
            clicks: Vec::new(),
            masks: vec![None; n],
            preview_texture: None,
            texture_rev: 1,
            found: None,
            fast_512,
            run: None,
            next: None,
            stopped: None,
            nothing_there: false,
        };
        // The first picture at once (about 4 ms), the rest on a thread of its own.
        let _ = picking.ensure_decoded(first);
        if n > 1 {
            let rest: Vec<(usize, RgbKeyframe)> = raw_keyframes.iter().cloned().enumerate().filter(|(i, _)| *i != first).collect();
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
            picking.decode_rx = Some(Mutex::new(rx));
        }
        Ok(picking)
    }

    pub fn keyframe_count(&self) -> usize {
        self.raw_keyframes.len()
    }

    #[cfg(test)]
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

    /// Every picture for a run, in their order; those not read yet are read by the run.
    pub fn pictures(&mut self) -> Vec<RunPicture> {
        let _ = self.drain_decoded();
        self.raw_keyframes.iter().zip(&self.decoded).map(|(kf, d)| (kf.clone(), d.as_ref().map(|d| Arc::clone(&d.rgb)))).collect()
    }

    pub fn select(&mut self, picture: usize) {
        self.selected = picture.min(self.keyframe_count() - 1);
        self.preview_texture = None;
    }

    pub fn current_dimensions(&self) -> (u32, u32) {
        let kf = &self.raw_keyframes[self.selected];
        match &self.decoded[self.selected] {
            Some(dk) => (dk.rgb.width, dk.rgb.height),
            None => (kf.camera.width.max(1), kf.camera.height.max(1)),
        }
    }

    pub fn current_mask(&self) -> Option<&FrameMask> {
        self.masks.get(self.selected).and_then(|m| m.as_ref())
    }

    /// The picks in the order they were made: each click or drawn box with its picture (a click
    /// may bring the box of what was found there along, before it).
    fn steps(&self) -> impl Iterator<Item = (usize, &[ImagePick])> {
        let mut seen = std::collections::HashMap::new();
        self.clicks.iter().map(move |&(at, added)| {
            let from = seen.entry(at).or_insert(0usize);
            let picks = &self.prompts[at][*from..*from + added];
            *from += added;
            (at, picks)
        })
    }

    /// Whether the user drew a box round the object (a click alone may find only a part of it).
    pub fn any_box(&self) -> bool {
        self.steps().any(|(_, picks)| picks.last().is_some_and(|p| p.corner.is_some()))
    }

    /// The picks of a picture that count. A box names the object anew: what was picked before it
    /// in the same picture is void, and so are earlier clicks in pictures without a box, which may
    /// have found only a part.
    fn counting_picks(&self, picture: usize) -> &[ImagePick] {
        let (mut from, mut here, mut boxed) = (0, 0, false);
        for (at, picks) in self.steps() {
            let has_box = picks.iter().any(|p| p.corner.is_some());
            if at == picture {
                if has_box {
                    (from, boxed) = (here, true);
                }
                here += picks.len();
            } else if !boxed && picks.last().is_some_and(|p| p.corner.is_some()) {
                from = here;
            }
        }
        self.prompts.get(picture).map_or(&[], |picks| &picks[from.min(picks.len())..])
    }

    pub fn any_prompts(&self) -> bool {
        self.prompts.iter().any(|p| !p.is_empty())
    }

    pub fn build_prompt_for(&self, kf_idx: usize) -> Option<FramePrompt> {
        let picks = self.counting_picks(kf_idx);
        if picks.is_empty() {
            return None;
        }
        let mut fp = FramePrompt::default();
        for p in picks {
            match p.corner {
                Some([x, y]) => fp = fp.with_box(p.x, p.y, x, y),
                None => fp.points.push(PointPrompt { x: p.x, y: p.y, positive: p.positive }),
            }
        }
        Some(fp)
    }

    /// The clicks of the live choice, on the picture they were made on.
    pub fn seed(&mut self, picture: usize, picks: Vec<ImagePick>) {
        if picture >= self.keyframe_count() || picks.is_empty() {
            return;
        }
        self.clicks = vec![(picture, 1); picks.len()];
        self.prompts[picture] = picks;
        self.select(picture);
        self.clicks_changed();
        self.next = Some(Step::Look(picture));
    }

    /// Takes a click on the selected picture: the object is looked for again with all clicks, also
    /// in the middle of a run. `Err` says why the click cannot be used.
    pub fn click(&mut self, pick: ImagePick) -> Result<(), &'static str> {
        let at = self.selected;
        let mut added = 1;
        // The first click in a picture where the object was found corrects it: the box of what was
        // found goes with it, since a click alone would name only the part under it.
        if pick.corner.is_none() && self.counting_picks(at).is_empty() {
            let found = self.masks[at].as_ref().filter(|m| !m.status.is_lost()).and_then(|m| mask_box(&m.mask));
            match found {
                Some(b) if !pick.positive => {
                    self.prompts[at].push(b);
                    added = 2;
                }
                None if !pick.positive => return Err("Choose the object in this picture first, then what does not belong to it"),
                Some(b) if self.any_box() => {
                    if let Some(b) = box_with(b, pick) {
                        self.prompts[at].push(b);
                        added = 2;
                    }
                }
                _ => {}
            }
        }
        if pick.corner.is_some() {
            // What was found before belongs to the earlier choice.
            self.masks.iter_mut().for_each(|m| *m = None);
        }
        self.prompts[at].push(pick);
        self.clicks.push((at, added));
        self.clicks_changed();
        self.next = Some(Step::Look(at));
        Ok(())
    }

    /// Takes the last click back and shows its picture.
    pub fn undo_click(&mut self) {
        let Some((at, _)) = self.clicks.last().copied() else { return };
        if let Some(run) = &self.run {
            run.cancel.store(true, Ordering::Relaxed);
        }
        self.take_back_click(at);
        self.select(at);
        self.clicks_changed();
        self.next = match (self.counting_picks(at).is_empty(), self.any_prompts()) {
            (false, _) => Some(Step::Look(at)),
            (true, true) => Some(Step::All),
            (true, false) => None,
        };
    }

    /// Whether what Undo takes back is a box.
    pub fn last_is_box(&self) -> bool {
        self.clicks.last().and_then(|(at, _)| self.prompts[*at].last()).is_some_and(|p| p.corner.is_some())
    }

    pub fn can_undo_click(&self) -> bool {
        !self.clicks.is_empty()
    }

    fn take_back_click(&mut self, picture: usize) {
        let Some(i) = self.clicks.iter().rposition(|(p, _)| *p == picture) else { return };
        let (_, added) = self.clicks.remove(i);
        let left = self.prompts[picture].len().saturating_sub(added);
        self.prompts[picture].truncate(left);
        self.masks[picture] = None;
        self.texture_rev += 1;
    }

    /// The result no longer fits the clicks: it goes, and a running search for the old clicks stops.
    fn clicks_changed(&mut self) {
        self.found = None;
        self.stopped = None;
        self.nothing_there = false;
        self.texture_rev += 1;
        if let Some(run) = self.run.as_ref().filter(|r| r.all || !self.any_prompts()) {
            run.cancel.store(true, Ordering::Relaxed);
        }
    }

    /// Switches between the fast and the exact models; a result is worked out again.
    pub fn set_fast(&mut self, fast: bool) {
        if self.fast_512 == fast {
            return;
        }
        self.fast_512 = fast;
        if self.any_prompts() {
            let next = self.next.take().or(Some(Step::All));
            self.clicks_changed();
            self.next = next;
        }
    }

    /// Cancel: the running search stops, nothing waits.
    pub fn cancel(&mut self) {
        let waiting = self.next.take();
        match &self.run {
            Some(run) => run.cancel.store(true, Ordering::Relaxed),
            None => self.stopped = waiting.map(|step| (RunEnd::Cancelled, step)),
        }
    }

    pub fn try_again(&mut self) {
        if let Some((_, step)) = self.stopped.take() {
            self.next = Some(step);
        }
    }

    /// Notes a job as started; its result comes back with the run's id.
    pub fn start_run(&mut self, all: bool) -> &AiRun {
        self.stopped = None;
        self.run.insert(AiRun::new(all))
    }

    pub fn is_run(&self, id: u64) -> bool {
        self.run.as_ref().is_some_and(|r| r.id == id)
    }

    /// The clicked picture was looked at. Found: all pictures are next. Nothing there: the click
    /// is taken back.
    pub fn looked(&mut self, picture: usize, result: Result<FrameMask, RunEnd>) {
        let cancelled = self.run.take().is_some_and(|r| r.cancel.load(Ordering::Relaxed));
        let step = Step::Look(picture);
        match result {
            _ if cancelled => self.stop(RunEnd::Cancelled, step),
            Err(why) => self.stop(why, step),
            Ok(mask) => {
                let lost = mask.status.is_lost();
                self.masks[picture] = Some(mask);
                self.texture_rev += 1;
                if lost && self.next != Some(step) {
                    self.take_back_click(picture);
                    self.nothing_there = true;
                    if self.next.is_none() {
                        self.next = match (self.counting_picks(picture).is_empty(), self.any_prompts()) {
                            (false, _) => Some(step),
                            (true, true) => Some(Step::All),
                            (true, false) => None,
                        };
                    }
                } else if self.next.is_none() {
                    self.next = Some(Step::All);
                }
            }
        }
    }

    /// All pictures were checked. A result for clicks that changed meanwhile is dropped.
    pub fn checked_all(&mut self, result: Result<FoundObject, RunEnd>, generation: u64) {
        let cancelled = self.run.take().is_some_and(|r| r.cancel.load(Ordering::Relaxed));
        let found = match result {
            _ if cancelled => return self.stop(RunEnd::Cancelled, Step::All),
            Err(why) => return self.stop(why, Step::All),
            Ok(found) => found,
        };
        let count = |of: fn(&PointLabel) -> bool| found.labels.iter().filter(|l| of(l)).count();
        self.found = Some(ShownObject {
            layer: Arc::new(self.shown.points.iter().zip(&found.labels).map(|(p, l)| GpuPoint::from_point(p).marked(*l != PointLabel::Object)).collect()),
            generation,
            provider: found.provider,
            kept: count(|l| *l == PointLabel::Object),
            unseen: count(|l| matches!(l, PointLabel::Occluded | PointLabel::OutOfView)),
            pictures: found.masks.len(),
            found_in: found.masks.iter().flatten().filter(|m| !m.status.is_lost()).count(),
            labels: found.labels,
        });
        self.nothing_there = false;
        self.masks = found.masks;
        self.masks.resize(self.raw_keyframes.len(), None);
        self.texture_rev += 1;
    }

    /// A job ended without a result: what waits goes on, else the card says why it stopped.
    pub fn stop(&mut self, why: RunEnd, step: Step) {
        self.run = None;
        if self.next.is_none() && self.any_prompts() {
            self.stopped = Some((why, step));
        }
    }

    pub fn state(&self) -> AiState {
        if let Some(run) = &self.run {
            let p = &run.progress;
            return match () {
                _ if run.cancel.load(Ordering::Relaxed) && self.next.is_none() => AiState::Stopping,
                _ if !run.all || self.next.is_some() => AiState::Looking,
                _ if p.marking.load(Ordering::Relaxed) => AiState::Marking,
                _ => AiState::Checking { done: p.done.load(Ordering::Relaxed), total: self.keyframe_count() },
            };
        }
        match (&self.next, &self.stopped, &self.found) {
            (Some(_), ..) => AiState::Looking,
            (_, Some((why, _)), _) => AiState::Stopped(why.clone()),
            (.., Some(_)) => AiState::Found,
            _ => AiState::NeedsClick,
        }
    }

    /// The object's points, in the pass's own frame.
    pub fn kept_cloud(&self) -> Option<PointCloud> {
        let found = self.found.as_ref()?;
        let kept = self.input.points.iter().zip(&found.labels).filter(|(_, l)| **l == PointLabel::Object).map(|(p, _)| *p);
        Some(PointCloud::from_points(kept.collect()))
    }

    pub fn texture(&mut self, ctx: &egui::Context) -> &egui::TextureHandle {
        let idx = self.selected;
        let stale = self
            .preview_texture
            .as_ref()
            .is_none_or(|(k, rev, _)| *k != idx || *rev != self.texture_rev);
        if stale {
            let _ = self.ensure_decoded(idx);
            let img = match (&self.decoded[idx], &self.masks[idx]) {
                (Some(dk), Some(m)) => build_overlay_image(&dk.rgb, &m.mask, self.counting_picks(idx)),
                (Some(dk), None) if !self.counting_picks(idx).is_empty() => {
                    let empty = Mask2D {
                        width: dk.rgb.width,
                        height: dk.rgb.height,
                        data: vec![0u8; (dk.rgb.width * dk.rgb.height) as usize],
                    };
                    build_overlay_image(&dk.rgb, &empty, self.counting_picks(idx))
                }
                (Some(dk), None) => dk.display.clone(),
                (None, _) => ColorImage::example(),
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

/// The picture that shows the most of the scan in its middle and is sharp: where the tool starts.
pub fn best_picture(points: &[Point3D], pictures: &[RgbKeyframe]) -> usize {
    /// Enough points to compare the views.
    const SAMPLE: usize = 4000;
    let step = points.len().div_ceil(SAMPLE).max(1);
    let sample: Vec<Vec3> = points.iter().step_by(step).map(|p| Vec3::from(p.position)).collect();
    let mut sharp: Vec<f32> = pictures.iter().map(|k| k.sharpness.max(0.0)).collect();
    sharp.sort_by(f32::total_cmp);
    let usual = sharp.get(sharp.len() / 2).copied().unwrap_or(0.0).max(1e-3);
    let score = |k: &RgbKeyframe| {
        let (w, h) = (k.camera.width as f32, k.camera.height as f32);
        // The middle: 60 % of the width and height.
        let middle = |x: f32, size: f32| (x - size / 2.0).abs() <= 0.3 * size;
        let shown = sample.iter().filter(|p| k.project_world(**p).is_some_and(|(px, _)| middle(px.x, w) && middle(px.y, h))).count();
        shown as f32 * k.sharpness.max(0.0) / (k.sharpness.max(0.0) + usual)
    };
    let mut best = (0, f32::NEG_INFINITY);
    for (i, k) in pictures.iter().enumerate() {
        let s = score(k);
        if s > best.1 {
            best = (i, s);
        }
    }
    best.0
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
    // (x, y, belongs to the object, opposite corner of a box), as fractions of the picture.
    let mut norm_picks: Vec<(f32, f32, bool, Option<[f32; 2]>)> = Vec::new();
    let mut anchor_frame = 0u64;
    let mut anchor_ts = 0u64;
    for ev in events {
        if let LiveMaskEvent::Prompt { frame_index, timestamp_ms, kind, coords, .. } = ev {
            match kind {
                PromptKind::Reset => norm_picks.clear(),
                PromptKind::Include => {
                    norm_picks.clear();
                    norm_picks.push((coords[0], coords[1], true, None));
                    anchor_frame = *frame_index;
                    anchor_ts = *timestamp_ms;
                }
                PromptKind::Exclude if !norm_picks.is_empty() => {
                    norm_picks.push((coords[0], coords[1], false, None));
                    anchor_frame = *frame_index;
                    anchor_ts = *timestamp_ms;
                }
                PromptKind::Box => {
                    norm_picks.clear();
                    norm_picks.push((coords[0], coords[1], true, Some([coords[2], coords[3]])));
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
        .map(|(nx, ny, positive, corner)| ImagePick {
            x: (nx * w).clamp(0.0, w),
            y: (ny * h).clamp(0.0, h),
            positive,
            corner: corner.map(|[x, y]| [(x * w).clamp(0.0, w), (y * h).clamp(0.0, h)]),
        })
        .collect();
    Some((best_idx, picks))
}

fn read_picture(kf: &RgbKeyframe) -> Result<RgbImage, String> {
    let img = image::load_from_memory(&kf.jpeg)
        .map_err(|e| format!("Decode keyframe {}: {e}", kf.id))?
        .to_rgb8();
    Ok(RgbImage { width: img.width(), height: img.height(), channels: 3, data: img.into_raw() })
}

pub fn decode_keyframe(kf: &RgbKeyframe) -> Result<DecodedKeyframe, String> {
    let rgb = read_picture(kf)?;
    let display = ColorImage::from_rgb([rgb.width as usize, rgb.height as usize], &rgb.data);
    Ok(DecodedKeyframe { kf: kf.clone(), rgb: Arc::new(rgb), display })
}

/// The box round what is in `mask`.
fn mask_box(mask: &Mask2D) -> Option<ImagePick> {
    let (mut x0, mut y0, mut x1, mut y1) = (u32::MAX, u32::MAX, 0, 0);
    for y in 0..mask.height {
        for x in (0..mask.width).filter(|&x| mask.is_foreground(x, y)) {
            (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
        }
    }
    (x0 <= x1).then(|| ImagePick { x: x0 as f32, y: y0 as f32, positive: true, corner: Some([x1 as f32, y1 as f32]) })
}

/// The box `b` grown to hold the click of a missing part. `None` when the click is further off
/// than a quarter of the box: it names something else.
fn box_with(b: ImagePick, click: ImagePick) -> Option<ImagePick> {
    let [x1, y1] = b.corner?;
    let (rx, ry) = ((x1 - b.x) * 0.25, (y1 - b.y) * 0.25);
    let near = (b.x - rx..=x1 + rx).contains(&click.x) && (b.y - ry..=y1 + ry).contains(&click.y);
    near.then(|| ImagePick { x: b.x.min(click.x), y: b.y.min(click.y), positive: true, corner: Some([x1.max(click.x), y1.max(click.y)]) })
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
        if let Some([x, y]) = pick.corner {
            draw_box(&mut pixels, w, h, [pick.x, pick.y, x, y], Color32::from_rgb(40, 235, 110));
            continue;
        }
        let color = if pick.positive { Color32::from_rgb(40, 235, 110) } else { Color32::from_rgb(245, 75, 75) };
        draw_crosshair(&mut pixels, w, h, pick.x.round() as i32, pick.y.round() as i32, color);
    }
    ColorImage {
        size: [w, h],
        source_size: egui::vec2(w as f32, h as f32),
        pixels,
    }
}

/// The outline of a box drawn round the object, three pixels wide.
fn draw_box(pixels: &mut [Color32], w: usize, h: usize, [x0, y0, x1, y1]: [f32; 4], color: Color32) {
    let at = |v: f32, size: usize| (v.round().max(0.0) as usize).min(size.saturating_sub(1));
    let (x0, x1, y0, y1) = (at(x0.min(x1), w), at(x0.max(x1), w), at(y0.min(y1), h), at(y0.max(y1), h));
    for y in y0..=y1 {
        for x in x0..=x1 {
            if x < x0 + 3 || x + 3 > x1 || y < y0 + 3 || y + 3 > y1 {
                pixels[y * w + x] = color;
            }
        }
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

/// A picture for a run: read already, or `None` to be read by the run.
pub type RunPicture = (RgbKeyframe, Option<Arc<RgbImage>>);

/// Looks for the object at the clicks of one picture.
pub fn look_at_picture(finder: &dyn PictureFinder, id: u64, rgb: &RgbImage, prompt: &FramePrompt, fast: bool) -> Result<FrameMask, RunEnd> {
    let mut mask = None;
    finder.with_session(fast, &mut |session, _| {
        session.reset();
        mask = Some(session.clicked(id, rgb, prompt).map_err(RunEnd::Failed)?);
        Ok(())
    })?;
    mask.ok_or_else(|| RunEnd::Failed("no mask".to_string()))
}

fn check_cancel(cancel: Option<&AtomicBool>) -> Result<(), RunEnd> {
    match cancel {
        Some(c) if c.load(Ordering::Relaxed) => Err(RunEnd::Cancelled),
        _ => Ok(()),
    }
}

/// Follows the object from the first clicked picture to both ends. A picture that cannot be read
/// gets no mask.
fn find_in_pictures(
    session: &mut dyn PictureSession,
    pictures: &[RunPicture],
    prompts: &[Option<FramePrompt>],
    first: usize,
    masks: &mut [Option<FrameMask>],
    progress: Option<&RunProgress>,
    cancel: Option<&AtomicBool>,
) -> Result<(), RunEnd> {
    let step = |session: &mut dyn PictureSession, i: usize| -> Result<Option<FrameMask>, RunEnd> {
        check_cancel(cancel)?;
        let (kf, read) = &pictures[i];
        let Some(rgb) = read.clone().or_else(|| read_picture(kf).ok().map(Arc::new)) else { return Ok(None) };
        let mask = match &prompts[i] {
            Some(prompt) => session.clicked(kf.id, &rgb, prompt),
            None => session.follow(kf.id, &rgb),
        };
        mask.map(Some).map_err(|e| RunEnd::Failed(format!("picture {}: {e}", i + 1)))
    };
    let count = || {
        if let Some(p) = progress {
            p.done.fetch_add(1, Ordering::Relaxed);
        }
    };
    session.reset();
    for i in first..pictures.len() {
        masks[i] = step(session, i)?;
        count();
    }
    if first > 0 {
        session.reset();
        // The clicked picture again, so the way back starts from the object too.
        step(session, first)?;
        for i in (0..first).rev() {
            masks[i] = step(session, i)?;
            count();
        }
    }
    Ok(())
}

/// Finds the clicked object in every picture, then votes the masks onto `points` (own frame of the
/// pass), with the points hidden in a picture left out of its vote. `cancel` stops it between
/// pictures and between votes.
pub fn find_object(
    finder: &dyn PictureFinder,
    pictures: &[RunPicture],
    prompts: &[Option<FramePrompt>],
    points: &[Point3D],
    fast: bool,
    progress: Option<&RunProgress>,
    cancel: Option<&AtomicBool>,
) -> Result<FoundObject, RunEnd> {
    let Some(first) = prompts.iter().position(|p| p.is_some()) else {
        return Err(RunEnd::Failed("no click".to_string()));
    };
    let mut masks: Vec<Option<FrameMask>> = vec![None; pictures.len()];
    let mut provider = String::new();
    finder.with_session(fast, &mut |session, runs_on| {
        provider = runs_on.to_string();
        find_in_pictures(session, pictures, prompts, first, &mut masks, progress, cancel)
    })?;
    if let Some(p) = progress {
        p.marking.store(true, Ordering::Relaxed);
    }
    let labels = vote_masks(pictures.iter().map(|(kf, _)| kf).zip(&masks), points, &Project3DConfig::default(), cancel)?;
    Ok(FoundObject { masks, labels, provider })
}

/// Labels every point by the pictures that show it. Pictures the object was not found in have no
/// vote: their empty mask would call the object background.
pub fn vote_masks<'a>(
    pictures: impl Iterator<Item = (&'a RgbKeyframe, &'a Option<FrameMask>)>,
    points: &[Point3D],
    cfg: &Project3DConfig,
    cancel: Option<&AtomicBool>,
) -> Result<Vec<PointLabel>, RunEnd> {
    let mut voter = MultiViewVoter::new(points.len());
    for (kf, mask) in pictures {
        check_cancel(cancel)?;
        let Some(mask) = mask.as_ref().filter(|m| !m.status.is_lost()) else { continue };
        // Keyframes store sensor poses in the pass coordinate frame; transform into sensor frame
        // for z-buffer construction and 3D projection.
        let to_sensor = kf.sensor_pose.inverse();
        let sensor_pts: Vec<Vec3> = points.iter().map(|p| to_sensor.transform_point3(Vec3::from(p.position))).collect();
        let zbuf = ColorDepthBuffer::from_sensor_points(&sensor_pts, &kf.camera, 1);
        let view_labels = scancraft_segment::project3d::label_points_from_mask(&sensor_pts, None, &kf.camera, &zbuf, &mask.mask, cfg);
        voter.add_view(&view_labels);
    }
    check_cancel(cancel)?;
    Ok(voter.resolve(0.5))
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Mat3;
    use scancraft_core::{ColorCamera, ColorFrame, PinholeIntrinsics};
    use scancraft_segment::{FrameTimings, TrackingStatus};

    /// A picture of `size` pixels; `at`: where the camera stands (pass frame).
    fn view(id: u64, size: u32, focal: f32, at: Vec3, sharpness: f32) -> RgbKeyframe {
        let half = size as f32 / 2.0;
        let cam = Arc::new(ColorCamera {
            width: size,
            height: size,
            intrinsics: PinholeIntrinsics { fx: focal, fy: focal, cx: half, cy: half },
            distortion: [0.0; 5],
            rotation: Mat3::IDENTITY,
            translation: Vec3::ZERO,
        });
        let rgb = RgbImage { width: size, height: size, channels: 3, data: vec![120; (size * size * 3) as usize] };
        let frame = ColorFrame { image: rgb, jpeg: None, timestamp_ms: id, camera: Some(cam.clone()) };
        RgbKeyframe::new(id, &frame, cam, Transform::from_translation(at), sharpness, id).unwrap()
    }

    fn mask(size: u32, inside: impl Fn(u32, u32) -> bool, status: TrackingStatus) -> Option<FrameMask> {
        let data = (0..size * size).map(|i| if inside(i % size, i / size) { 255 } else { 0 }).collect();
        Some(FrameMask {
            frame_index: 0,
            mask: Mask2D { width: size, height: size, data },
            iou_score: 0.98,
            stability_score: 0.99,
            object_score_logit: 5.0,
            status,
            timings: FrameTimings::default(),
        })
    }

    fn lost() -> TrackingStatus {
        TrackingStatus::Lost { reason: scancraft_segment::LostReason::EmptyMask }
    }

    /// The scanner looks along +Y: a point in the middle of the picture, one beside it, one
    /// hidden behind the first.
    fn three_points() -> Vec<Point3D> {
        vec![Point3D::new([0.0, 200.0, 0.0]), Point3D::new([40.0, 200.0, 0.0]), Point3D::new([0.0, 300.0, 0.0])]
    }

    #[test]
    fn projects_and_votes_masks_onto_3d_pass_points() {
        let kf = view(0, 64, 100.0, Vec3::ZERO, 50.0);
        let middle = mask(64, |x, y| (24..40).contains(&x) && (24..40).contains(&y), TrackingStatus::Tracked);
        let labels = vote_masks([(&kf, &middle)].into_iter(), &three_points(), &Project3DConfig::default(), None).unwrap();
        assert_eq!(labels, [PointLabel::Object, PointLabel::Background, PointLabel::OutOfView]);
    }

    #[test]
    fn pictures_without_the_object_have_no_vote() {
        let kf = view(0, 64, 100.0, Vec3::ZERO, 50.0);
        let middle = mask(64, |x, y| (24..40).contains(&x) && (24..40).contains(&y), TrackingStatus::Tracked);
        let empty = mask(64, |_, _| false, lost());
        let cfg = Project3DConfig::default();
        // Found once, lost twice, one picture cannot be read: the one that has it decides.
        let votes = [(&kf, &middle), (&kf, &empty), (&kf, &empty), (&kf, &None)];
        let labels = vote_masks(votes.into_iter(), &three_points(), &cfg, None).unwrap();
        assert_eq!(labels[..2], [PointLabel::Object, PointLabel::Background]);
        // Lost everywhere: no picture says anything about any point.
        let labels = vote_masks([(&kf, &empty)].into_iter(), &three_points(), &cfg, None).unwrap();
        assert_eq!(labels, [PointLabel::OutOfView; 3]);
        // Cancel also ends the marking.
        let stop = AtomicBool::new(true);
        assert_eq!(vote_masks([(&kf, &middle)].into_iter(), &three_points(), &cfg, Some(&stop)), Err(RunEnd::Cancelled));
    }

    #[test]
    fn the_best_picture_shows_most_of_the_scan_in_its_middle_and_is_sharp() {
        let points: Vec<Point3D> = (-10..=10).flat_map(|x| (-10..=10).map(move |z| Point3D::new([x as f32, 200.0, z as f32]))).collect();
        let at = |x: f32| Vec3::new(x, 0.0, 0.0);
        // Beside the object, blurred on it, sharp on it, sharper with half of it.
        let views = [view(0, 64, 100.0, at(100.0), 60.0), view(1, 64, 100.0, at(0.0), 4.0), view(2, 64, 100.0, at(0.0), 50.0), view(3, 64, 100.0, at(38.0), 60.0)];
        assert_eq!(best_picture(&points, &views), 2);
        assert_eq!(best_picture(&[], &views[..1]), 0);
    }

    #[test]
    fn overlay_highlights_masked_region_and_markers() {
        let rgb = RgbImage { width: 16, height: 16, channels: 3, data: vec![100; 16 * 16 * 3] };
        let mut data = vec![0u8; 16 * 16];
        data[0] = 255;
        let mask = Mask2D { width: 16, height: 16, data };
        let overlay = build_overlay_image(&rgb, &mask, &[ImagePick { x: 8.0, y: 8.0, positive: true, corner: None }]);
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
}
