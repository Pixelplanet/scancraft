//! One object followed by the AI through a recording's colour pictures, for Track Again's "Track
//! only the object": the user draws a box round it on one picture, and from there the model follows
//! it to the end and back to the beginning. Every depth frame is then cut to the mask of its own
//! picture (`docs/reports/2026-12-26-hand-turned-ai-mask.md`).

use std::collections::HashMap;
use std::ops::Range;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use scancraft_color::ObjectArea;
use scancraft_core::{ColorCamera, DepthMap, RgbImage, SensorFrame};
use scancraft_driver_revopoint::{color_stream, offline};
use scancraft_io::live_mask::{decode_mask_rle, encode_mask_rle};
use scancraft_pipeline::{PassPipeline, PreparedFrame};
use scancraft_segment::{FramePrompt, Mask2D};
use scancraft_slam::{Tracker, TrackingStatus};

use crate::capture::CaptureLog;
use crate::live_ai::{LiveBackend, LiveSession};

/// The object to follow: a box round it (left, top, right, bottom, in fractions of the picture) on
/// the picture taken at `picture_ms` (device time).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ObjectPick {
    pub picture_ms: u64,
    pub area: [f32; 4],
}

impl ObjectPick {
    fn prompt(&self, image: &RgbImage) -> FramePrompt {
        let (w, h) = (image.width as f32, image.height as f32);
        let [x0, y0, x1, y1] = self.area;
        FramePrompt::default().with_box(x0 * w, y0 * h, x1 * w, y1 * h)
    }
}

/// A recorded colour picture, packed as the recording holds it.
#[derive(Clone)]
pub struct Picture {
    pub ms: u64,
    data: Packed,
}

#[derive(Clone)]
enum Packed {
    /// The scanner's packet (JPEG and time stamp).
    Packet(Arc<Vec<u8>>),
    Plain(Arc<RgbImage>),
}

impl Picture {
    pub fn image(&self) -> Result<Arc<RgbImage>, String> {
        match &self.data {
            Packed::Packet(p) => color_stream::decode_packet(p, None).map(|f| Arc::new(f.image)),
            Packed::Plain(i) => Ok(i.clone()),
        }
    }
}

/// The colour pictures of a recording, read from the file each time.
#[derive(Clone)]
pub struct Pictures {
    file: PathBuf,
    offset: u64,
    len: u64,
    simulator: bool,
}

impl Pictures {
    /// The colour recording of a pass of one capture session.
    pub fn of(log: &CaptureLog, pass_dir: &Path) -> Result<Self, String> {
        let mut spans = crate::replay::session_spans(&log.record, pass_dir);
        if spans.len() != 1 {
            return Err("the pass has more than one capture session".into());
        }
        let (file, start, end) = spans.remove(0).1.ok_or("the pass has no colour recording")?;
        let format = log.record.captures.first().and_then(|s| s.stream.get("format")).and_then(|f| f.as_str()).unwrap_or(offline::STREAM_FORMAT);
        Ok(Self { file, offset: start, len: end - start, simulator: format == scancraft_driver::mock::MOCK_STREAM_FORMAT })
    }

    /// Every picture in the order it was taken, until `each` returns `false`. A damaged recording
    /// ends where it can no longer be read.
    pub fn each(&self, mut each: impl FnMut(Picture) -> bool) -> Result<(), String> {
        use std::io::Read;
        let mut reader = scancraft_driver::recording::open_span(&self.file, self.offset, self.len).map_err(|e| format!("{}: {e}", self.file.display()))?;
        if self.simulator {
            let mut all = Vec::new();
            if let Err(e) = reader.read_to_end(&mut all) {
                log::warn!("colour recording read up to byte {}: {e}", all.len());
            }
            return scancraft_driver::mock::each_colour_picture(&all, |ms, image| each(Picture { ms, data: Packed::Plain(Arc::new(image)) }));
        }
        let mut parser = color_stream::RgbPacketParser::default();
        let mut part = vec![0u8; 1 << 18];
        loop {
            let n = match reader.read(&mut part) {
                Ok(0) => return Ok(()),
                Ok(n) => n,
                Err(e) => {
                    log::warn!("colour recording: {e}");
                    return Ok(());
                }
            };
            parser.push(&part[..n]);
            while let Some(packet) = parser.next_packet() {
                let Some(ms) = color_stream::split_packet(&packet).map(|(_, ms)| ms as u64) else { continue };
                if !each(Picture { ms, data: Packed::Packet(Arc::new(packet)) }) {
                    return Ok(());
                }
            }
        }
    }

    /// At most `most` pictures spread evenly over the recording, the first one among them.
    pub fn some(&self, most: usize, go_on: impl Fn() -> bool) -> Result<Vec<Picture>, String> {
        let (mut kept, mut every, mut n) = (Vec::new(), 1usize, 0usize);
        self.each(|p| {
            if n % every == 0 {
                kept.push(p);
                if kept.len() > most.max(1) {
                    let mut i = 0;
                    kept.retain(|_| {
                        i += 1;
                        i % 2 == 1
                    });
                    every *= 2;
                }
            }
            n += 1;
            go_on()
        })?;
        Ok(kept)
    }

    fn range(&self, wanted: Range<usize>) -> Result<Vec<Picture>, String> {
        let (mut out, mut n) = (Vec::with_capacity(wanted.len()), 0usize);
        self.each(|p| {
            if wanted.contains(&n) {
                out.push(p);
            }
            n += 1;
            n < wanted.end
        })?;
        Ok(out)
    }
}

/// Pictures held in memory at a time (0.3 MB each).
const BLOCK: usize = 200;

/// The object loses its unbroken run when it is not seen for this long.
const GAP_MS: u64 = 1000;

/// Said when the box holds nothing the AI would follow.
pub const NOTHING_THERE: &str = "the AI finds no object in the box: draw it closely round the object";

/// Where the object is in every picture of a recording.
#[derive(Clone, Default)]
pub struct ObjectMasks {
    /// By the picture's device time; `None`: not found there.
    masks: HashMap<u64, Option<Vec<u8>>>,
    width: u32,
    height: u32,
    /// The first picture of the run round the chosen one in which the object is never gone for
    /// long. The pass starts there: what its first frame shows is what all others are placed on.
    pub from_ms: u64,
}

/// Where a depth frame's object is.
pub enum ObjectAt {
    Mask(Mask2D),
    NotFound,
    /// The AI had not followed the object without a gap up to here.
    BeforeStart,
    NoPicture,
}

impl ObjectMasks {
    pub fn at(&self, picture_ms: Option<u64>) -> ObjectAt {
        let Some(mask) = picture_ms.and_then(|ms| self.masks.get(&ms)) else { return ObjectAt::NoPicture };
        if picture_ms < Some(self.from_ms) {
            return ObjectAt::BeforeStart;
        }
        let size = self.width as usize * self.height as usize;
        match mask.as_ref().and_then(|m| decode_mask_rle(m, size).ok()) {
            Some(data) => ObjectAt::Mask(Mask2D { width: self.width, height: self.height, data }),
            None => ObjectAt::NotFound,
        }
    }

    pub fn pictures(&self) -> usize {
        self.masks.len()
    }

    pub fn found(&self) -> usize {
        self.masks.values().flatten().count()
    }

    fn take(&mut self, ms: u64, answer: Result<scancraft_segment::FrameMask, String>) -> Result<bool, String> {
        let answer = answer?;
        // (As sure as the live mask must be.)
        let sure = answer.iou_score >= scancraft_segment::PostprocessConfig::default().min_iou;
        let found = sure && !answer.status.is_lost() && answer.mask.data.iter().any(|v| *v > 127);
        if found {
            (self.width, self.height) = (answer.mask.width, answer.mask.height);
        }
        self.masks.insert(ms, found.then(|| encode_mask_rle(&answer.mask.data)));
        Ok(found)
    }

    fn set_start(&mut self, chosen: u64) {
        let mut found: Vec<u64> = self.masks.iter().filter(|(ms, m)| m.is_some() && **ms <= chosen).map(|(ms, _)| *ms).collect();
        found.sort_unstable();
        self.from_ms = found.iter().rev().fold(chosen, |from, &ms| if from - ms <= GAP_MS { ms } else { from });
    }
}

/// How far behind what the colour camera sees a point may lie and still count as seen, mm.
const HIDDEN_MM: f32 = 15.0;

/// The depth pixels that show the object of `mask` (of the colour picture `cam` took). The colour
/// camera sits beside the depth camera: what it does not see lies behind something nearer, and a
/// mask says nothing about it. Without that check a strip of the background goes with the object.
pub fn cut_to_object(depth: &DepthMap, cam: &ColorCamera, mask: &Mask2D) -> Option<DepthMap> {
    let mut cut = crate::live_ai::mask_depth_map_warped(depth, cam, mask, None, None)?;
    let k = depth.intrinsics?;
    let width = cam.width.min(320);
    let coarse = cam.scaled(width, (cam.height * width / cam.width).max(1));
    let front = scancraft_color::DepthInColor::new(depth, &coarse, 0.0, f32::MAX, 1);
    for (i, v) in cut.data.iter_mut().enumerate().filter(|(_, v)| **v > 0) {
        let d = *v as f32 * depth.scale_mm;
        let (x, y) = (i as u32 % depth.width, i as u32 / depth.width);
        let point = glam::Vec3::new((x as f32 - k.cx) / k.fx * d, d, -(y as f32 - k.cy) / k.fy * d);
        let hidden = coarse.project_sensor(point).is_some_and(|(px, z)| front.depth_at(px).is_some_and(|seen| z > seen + HIDDEN_MM));
        if hidden {
            *v = 0;
        }
    }
    Some(cut)
}

/// Tracks and fuses only the object `mask` shows on the frame's colour picture.
pub fn process_object(
    pipeline: &mut PassPipeline,
    tracker: &mut Tracker,
    frame: &SensorFrame,
    prepared: Option<PreparedFrame>,
    (mask, camera): (&Mask2D, &ColorCamera),
    fuse: bool,
) -> Option<TrackingStatus> {
    let cut = |d: &DepthMap| cut_to_object(d, camera, mask);
    let area = ObjectArea::of(&mask.data, mask.width, mask.height);
    pipeline.process_object(frame, prepared, &cut, Some(Arc::new(area)), fuse, tracker)
}

/// Follows the object through all pictures: from the chosen one to the end, then back to the
/// beginning. `go_on` is told after each picture how many are done of how many.
pub fn follow(pictures: &Pictures, pick: &ObjectPick, backend: &dyn LiveBackend, go_on: &dyn Fn(usize, usize) -> bool) -> Result<ObjectMasks, String> {
    let mut times = Vec::new();
    pictures.each(|p| {
        times.push(p.ms);
        go_on(0, 0)
    })?;
    if !go_on(0, 0) {
        return Err(crate::replay::CANCELLED.into());
    }
    let chosen = times.iter().position(|ms| *ms == pick.picture_ms).ok_or("the picture the object was chosen on is not in the recording")?;
    let mut masks = ObjectMasks::default();
    let mut result = Ok(());
    backend.with_session(&mut |session, meta| {
        log::info!("following the object through {} pictures with {}", times.len(), meta.summary);
        result = follow_with(session, pictures, pick, chosen, times.len(), &mut masks, go_on);
        session.reset();
    })?;
    result?;
    masks.set_start(pick.picture_ms);
    Ok(masks)
}

fn follow_with(session: &mut dyn LiveSession, pictures: &Pictures, pick: &ObjectPick, chosen: usize, n: usize, masks: &mut ObjectMasks, go_on: &dyn Fn(usize, usize) -> bool) -> Result<(), String> {
    let mut done = 0;
    // The model looks back at the pictures with lower numbers: they rise in both directions.
    let mut step = 0u64;
    let mut one = |session: &mut dyn LiveSession, i: usize, p: &Picture| -> Result<(), String> {
        let image = match p.image() {
            Ok(image) => image,
            Err(e) => {
                log::warn!("colour picture {i} not read: {e}");
                masks.masks.insert(p.ms, None);
                return Ok(());
            }
        };
        session.note_device_frame(i as u64 + 1);
        if i == chosen {
            session.reset();
            step = 0;
            if !masks.take(p.ms, session.add_prompt(0, &image, &pick.prompt(&image)))? {
                return Err(NOTHING_THERE.into());
            }
        } else {
            step += 1;
            masks.take(p.ms, session.propagate(step, &image))?;
        }
        done += 1;
        if go_on(done.min(n), n) { Ok(()) } else { Err(crate::replay::CANCELLED.into()) }
    };
    let mut at = chosen;
    while at < n {
        for (k, p) in pictures.range(at..(at + BLOCK).min(n))?.iter().enumerate() {
            one(session, at + k, p)?;
        }
        at += BLOCK;
    }
    let mut end = if chosen > 0 { chosen + 1 } else { 0 };
    while end > 0 {
        let start = end.saturating_sub(BLOCK);
        for (k, p) in pictures.range(start..end)?.iter().enumerate().rev() {
            one(session, start + k, p)?;
        }
        end = start;
    }
    Ok(())
}

/// What the AI takes for the object in the box, on the picture it was drawn on.
pub fn look(picture: &Picture, area: [f32; 4], backend: &dyn LiveBackend) -> Result<Mask2D, String> {
    let image = picture.image()?;
    let prompt = ObjectPick { picture_ms: picture.ms, area }.prompt(&image);
    let mut answer = Err(String::new());
    backend.with_session(&mut |session, _| {
        session.reset();
        answer = session.add_prompt(0, &image, &prompt);
        session.reset();
    })?;
    let answer = answer?;
    if answer.status.is_lost() || !answer.mask.data.iter().any(|v| *v > 127) {
        return Err(NOTHING_THERE.into());
    }
    Ok(answer.mask)
}

/// The AI for a finished recording: the fast model, apart from the one the live mask follows with.
pub struct RecordedBackend(pub Arc<crate::ai_pack::SharedAiEngine>);

impl LiveBackend for RecordedBackend {
    fn with_session(&self, op: &mut dyn FnMut(&mut dyn LiveSession, &crate::live_ai::LiveBackendMeta)) -> Result<(), String> {
        self.0.with_post_scan_fast_segmenter_meta(|model, meta| {
            op(model, &meta.into());
            Ok(())
        })
    }
}

#[test]
fn an_unsure_answer_is_no_mask() {
    use scancraft_segment::{FrameMask, FrameTimings, TrackingStatus};
    let answer = |iou_score, status| {
        let mask = Mask2D { width: 2, height: 1, data: vec![255, 0] };
        Ok(FrameMask { frame_index: 0, mask, iou_score, stability_score: 0.99, object_score_logit: 1.0, status, timings: FrameTimings::default() })
    };
    let mut masks = ObjectMasks::default();
    assert_eq!(masks.take(10, answer(0.9, TrackingStatus::Tracked)), Ok(true));
    // Steady, but the AI does not trust it: the live mask holds such a frame too.
    assert_eq!(masks.take(20, answer(0.3, TrackingStatus::LowConfidence)), Ok(false));
    assert!(matches!(masks.at(Some(10)), ObjectAt::Mask(_)) && matches!(masks.at(Some(20)), ObjectAt::NotFound));
}
