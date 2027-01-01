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
//! An interval too weak to judge says nothing: it neither adds to a run nor ends one, and the
//! next sample waits longer, so a far or slowly turning part (few pixels of motion a frame)
//! accumulates enough flow to see. Too few matches keep the gap short (fast motion breaks
//! matching), and so does an interval where half or fewer of the previous sample's features
//! still match: the picture changed too much for the baseline, and a still background would
//! otherwise keep the match count up while the turning part decorrelates unseen. A flow that
//! reverses against the previous interval starts a new run: a part on the turntable keeps
//! turning the same way, a hand waving in the background goes back and forth.
//!
//! Hybrid HD ([`StillBackground::for_hybrid`]) has a second proof, and a stricter first one. The second:
//! where the print on the part has depth, the pictures give the part's own turn, and poses that stay
//! behind it follow something else ([`crate::picture_turn`]). The first asks more there, because host stereo leaves
//! holes at edges and on dark paint: the poses must have stood still while the pictures moved, longer, and a
//! match beside measured surface is not blind.
//!
//! Everything here works on device time and the frames themselves, never on wall time, so a
//! replay decides exactly as the live pass did.

mod unplaced;

use crate::picture_turn::{PictureTurn, Said, View};
use glam::{Vec2, Vec3};
use scancraft_color::features::{detect, match_features, Feature, FeatureConfig};
use scancraft_color::image_ops::{downsample2, to_gray};
use scancraft_core::{ColorCamera, DepthMap, PinholeIntrinsics, RgbImage, SensorFrame, Transform};

/// A match has moved when its pixel moved at least this far since the previous sample.
const MOVED_PX: f32 = 4.0;
/// Matches are searched this far around the previous sample's pixel.
const MATCH_WINDOW_PX: f32 = 80.0;
/// Fewer moved matches than this: nothing moves enough to judge (neutral interval).
const MIN_MOVED: usize = 8;
/// An interval is suspicious from this many moved, blind, unexplained matches.
const MIN_SUSPICIOUS: usize = 6;
/// A coherent match has at least this many neighbours (itself counts) moving alike.
const COHERENT_NEIGHBOURS: usize = 3;
const COHERENT_RADIUS_PX: f32 = 64.0;
const COHERENT_COS: f32 = 0.7;
/// The alarm needs this many suspicious intervals in one run.
const ALARM_INTERVALS: usize = 3;
/// ... spanning at least this much device time (three intervals at the short gap span ~400 ms;
/// a pass that follows the still background often loses on its own after a second, and the
/// notice judges only while the pass claims to track).
const ALARM_SPAN_MS: u64 = 350;
/// ... with at least this much summed flow.
const ALARM_FLOW_PX: f32 = 30.0;
/// A run whose centroid shifts along the flow by more than this fraction of the summed mean flow
/// is a passer-by crossing the view, not a part turning in place.
const WALKER_SHIFT: f32 = 0.4;
/// The pose explains a match with a measured depth when the point carried through the pose
/// change lands this close to the reference pixel.
const EXPLAINED_PX: f32 = 3.0;
/// Sampling gaps, ms of device time. An interval too weak to judge grows the gap (a far or
/// slowly turning part moves few pixels a frame, so its motion needs a longer baseline to see),
/// up to this much; too few matches keep it short (fast motion breaks matching, and those
/// samples are cheap).
const GAP_SHORT_MS: u64 = 150;
const GAP_MAX_MS: u64 = 900;
/// After a suspicious interval the gap shrinks to at most this, so a run accumulates fast.
const GAP_RUN_MS: u64 = 450;
/// While held, a reference without a 4 px match is kept up to this long so a small or slowly
/// turning part can accumulate enough baseline to release.
const HELD_REF_MAX_AGE_MS: u64 = 3000;
/// Fewer matches than this: the gap stays short (look again soon; the samples are cheap).
const GAP_MIN_MATCHES: usize = 4;
/// After an honest interval the pass is checked only this often (a sample costs a few ms).
const GAP_HONEST_MS: u64 = 1000;
/// Intervals older than this fall out of a run: the alarm is about recent, steady motion.
const RUN_WINDOW_MS: u64 = 5000;
/// Two failed intervals in a row end a run.
const MAX_FAILED: usize = 2;
/// The pose is proven by this many moved matches it explains.
const PROOF_MATCHES: usize = 10;
/// A colour picture missing on this many frames in a row, before any colour sample was taken,
/// switches the notice to the IR picture (a scanner that sends no colour at all).
const COLOR_MISSING_LIMIT: u32 = 10;
/// Hybrid HD: a match without depth this close to measured surface in range says nothing (an edge, a
/// dark spot of the part).
const EDGE_PX: f32 = 10.0;
/// Hybrid HD: the alarm asks for more intervals over a longer time, ...
const HYBRID_INTERVALS: usize = 4;
const HYBRID_SPAN_MS: u64 = 1000;
/// ... and for poses that turned less than this share of the least turn the pictures can show.
const HYBRID_STILL_SHARE: f32 = 0.4;
/// A turning part moves in the picture by at most its radius over its distance times the turn: 100 mm at
/// 200 mm. So a flow of this share of the focal length is at least one radian.
const FLOW_PER_RADIAN: f32 = 0.5;
/// ... Once it was raised, poses that turned this far without anything against them follow the part.
pub(crate) const HYBRID_TURNS_DEG: f32 = 20.0;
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

    fn focal_px(&self) -> f32 {
        match self {
            Picture::Color(cam) => cam.intrinsics.fx,
            Picture::Ir { intrinsics, .. } => intrinsics.fx,
        }
    }

    /// Pixel scale relative to the 640 px / f ≈ 655 reference picture the pixel thresholds were
    /// tuned on (1.0 on 640x512 IR, ~2.39 on the POP 4's 1280x1024 colour camera).
    fn pixel_scale(&self) -> f32 {
        (self.focal_px() / 655.0).max(1.0)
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
    /// Hybrid HD: the poses stay this many degrees behind the part's turn in the pictures: they follow
    /// something that stands still. Until [`Verdict::InStep`] the poses are not to be trusted.
    Behind { degrees: f32 },
    /// Hybrid HD: the poses stand still while the pictures move where nothing is measured. As
    /// [`Verdict::Behind`], for a part out of range or with too little print to give its turn.
    Stands,
    /// Hybrid HD, after [`Verdict::Behind`] or [`Verdict::Stands`]: the pictures contradict the poses again.
    Doubt,
    /// Hybrid HD, after [`Verdict::Behind`] or [`Verdict::Stands`]: the poses follow the part again.
    InStep,
}

struct Reference {
    features: Vec<Feature>,
    pixels: Vec<Vec2>,
    pose: Transform,
    at_ms: u64,
    picture: Picture,
}

/// One suspicious interval: when, how the matches moved, and where they were.
struct Interval {
    at_ms: u64,
    /// Device time of the reference picture the interval starts at.
    start_ms: u64,
    /// Sum of the moved, blind, unexplained matches' flow vectors, and of their lengths.
    flow_sum: Vec2,
    flow_abs: f32,
    /// Mean of their current pixels.
    centroid: Vec2,
    count: usize,
    /// Raw depth (mm, any range) at their pixels, for the distance.
    depths: Vec<f32>,
    /// How far the poses turned, and the least the pictures show, degrees.
    turned_deg: f32,
    least_deg: f32,
}

/// What Hybrid HD has besides.
#[derive(Default)]
struct Hybrid {
    unplaced: Option<unplaced::Unplaced>,
    turn: PictureTurn,
    /// The poses follow something that stands still.
    follows: bool,
    /// ... which only [`Verdict::Stands`] says: the pose since when nothing speaks against it (`None`
    /// inside: the next one). The pictures did not show the part's own turn, so they may never agree.
    stands: Option<Option<Transform>>,
    /// Device time since when the poses have looked wrong when [`Verdict::Stands`] was raised.
    stands_run_start_ms: Option<u64>,
    /// The first suspicious interval since the poses were last proven: its reference picture's
    /// device time and pose. A run that starts over, after a lost picture say, proves nothing about
    /// them, and neither does one uneven interval of a slip, so it stays. Only a proof clears it:
    /// an honest interval, a picture that agrees with the poses, or a turn of the poses.
    wrong_since: Option<(u64, Transform)>,
    /// Device time of the last picture looked at (the colour camera's clock and the frame's).
    picture_ms: Option<u64>,
    looked_ms: u64,
    /// Keyframes stored since pictures and poses were last proven to turn alike.
    unproven: Vec<(u64, u64)>,
}

#[derive(Default)]
struct Run {
    intervals: Vec<Interval>,
    failed: usize,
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
    /// What the last interval saw, for the next sampling gap: too few matches to judge, or
    /// matches but too little motion (neutral), or so few of the reference's features still
    /// match that the baseline was too long (fast motion decorrelates the picture).
    last_few_matches: bool,
    last_neutral: bool,
    last_low_match_rate: bool,
    /// Device time of the last honest interval (sampling slows down after one).
    honest_ms: u64,
    /// Which picture the pass is read from: `Some(true)` colour, `Some(false)` IR, `None` not
    /// decided yet (the first frame with a picture decides). Never mixed within a pass.
    color: Option<bool>,
    /// Colour frames missing in a row before any colour sample was taken.
    color_missing: u32,
    /// Keyframes (frame, id, at_ms) stored since the last honest interval; the pipeline fills this
    /// after each frame and takes it on the alarm, to discard what was fused while the part was
    /// out of range.
    pending_keyframes: Vec<(u64, u64, u64)>,
    hybrid: Option<Hybrid>,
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
            last_few_matches: false,
            last_neutral: false,
            last_low_match_rate: false,
            honest_ms: 0,
            color: None,
            color_missing: 0,
            pending_keyframes: Vec::new(),
            hybrid: None,
        }
    }

    /// The platter returned. A later weak stretch starts with a fresh picture.
    pub(crate) fn interrupt_print(&mut self) {
        if let Some(h) = &mut self.hybrid {
            h.unplaced = None;
        }
    }

    /// An independent contradiction when neither a platter nor strong print
    /// constrains a Hybrid Color pose. Keep its own take-back list: even a
    /// moving patch with depth may have been ignored by the shape fit.
    pub(crate) fn check_print(
        &mut self,
        frame: &SensorFrame,
        pose: Transform,
        keyframe: Option<u64>,
        unsupported: bool,
    ) -> Option<Vec<(u64, u64)>> {
        if !self.config.dim_print { return None; }
        let h = self.hybrid.as_mut()?;
        // note_keyframe ran before observe_frame. If the picture proof
        // has since cleared the list, this key must stay outside the next
        // rollback even when the colour tracker itself found no anchor.
        if !unsupported || h.follows || (keyframe.is_some() && h.unproven.is_empty()) {
            h.unplaced = None;
            return None;
        }
        let keys = unplaced::Unplaced::check(
            &mut h.unplaced, frame.timestamp_ms, frame.color.as_ref().map(|c| &c.image), pose,
            keyframe.map(|id| (frame.frame_index, id)),
        )?;
        h.follows = true;
        // This is a print contradiction, not evidence that the object
        // was out of range. A drifting trial can itself accumulate 20°.
        // Require picture agreement, as for Behind, before admitting it.
        h.stands = None;
        Some(keys)
    }

    pub(crate) fn finish_print_hold(&mut self, released: bool) {
        self.restart_turn();
        if let Some(h) = &mut self.hybrid {
            h.follows = !released;
            h.stands = None;
        }
    }

    pub(crate) fn set_dim_print(&mut self, enabled: bool) {
        self.config.dim_print = enabled;
    }

    /// The notice of a Hybrid HD pass with colour pictures.
    pub fn for_hybrid(min_mm: f32, max_mm: f32) -> Self {
        // (Weak print counts too: the colour tracker lowers its threshold as far when it is short of print.)
        let config = FeatureConfig { max_features: 400, fast_threshold: FeatureConfig::default().fast_threshold / 2, ..FeatureConfig::default() };
        Self { hybrid: Some(Hybrid::default()), config, ..Self::new(min_mm, max_mm) }
    }

    /// Hybrid HD: the poses follow something that stands still ([`Verdict::Behind`]).
    pub fn follows_still(&self) -> bool {
        self.hybrid.as_ref().is_some_and(|h| h.follows)
    }

    /// The pass starts over on a new model: nothing before counts.
    pub fn restart_turn(&mut self) {
        self.run = Run::default();
        self.reference = None;
        self.pending_keyframes.clear();
        if let Some(h) = &mut self.hybrid {
            h.unplaced = None;
            h.turn.restart();
            h.unproven.clear();
            h.stands = h.stands.map(|_| None);
            h.stands_run_start_ms = None;
            h.wrong_since = None;
        }
    }

    /// The keyframes stored since pictures and poses were last proven to turn alike.
    pub fn take_unproven_keyframes(&mut self) -> Vec<(u64, u64)> {
        self.pending_keyframes.clear();
        self.hybrid.as_mut().map(|h| std::mem::take(&mut h.unproven)).unwrap_or_default()
    }

    /// Whether the pass is held (the alarm fired and has not released).
    pub fn held(&self) -> bool {
        self.held
    }

    /// The measured distance of the moving surface while held, if known.
    pub fn distance_mm(&self) -> Option<f32> {
        self.distance_mm
    }

    /// A keyframe the pass stored from frame `frame` at device time `at_ms`; kept for the alarm's
    /// discard.
    pub fn note_keyframe(&mut self, frame: u64, id: u64, at_ms: u64) {
        self.pending_keyframes.push((frame, id, at_ms));
        if let Some(h) = &mut self.hybrid {
            h.unproven.push((frame, id));
        }
    }

    /// Keyframe ids currently pending (stored since the last honest or print-proven interval).
    pub fn pending_keyframe_ids(&self) -> impl Iterator<Item = u64> + '_ {
        self.pending_keyframes.iter().map(|&(_, id, _)| id)
    }

    /// The keyframes stored since the last honest interval, to discard on the alarm.
    pub fn take_pending_keyframes(&mut self) -> Vec<(u64, u64)> {
        std::mem::take(&mut self.pending_keyframes).into_iter().map(|(f, id, _)| (f, id)).collect()
    }

    /// Keyframes to take back on [`Verdict::Stands`]. When the pass already turned by at least
    /// [`HYBRID_TURNS_DEG`] over the pending keyframes (the turntable turned and then stopped
    /// while something moved behind the part), take back only keyframes stored since the poses
    /// began to look wrong; otherwise take back every pending keyframe.
    pub fn take_stands_keyframes(&mut self, turned_over_pending: bool) -> Vec<(u64, u64)> {
        let since = self.hybrid.as_mut().and_then(|h| h.stands_run_start_ms.take());
        let pending = std::mem::take(&mut self.pending_keyframes);
        if let Some(h) = &mut self.hybrid {
            if turned_over_pending {
                let since = since.unwrap_or(u64::MAX);
                h.unproven.retain(|&(f, id)| pending.iter().all(|&(pf, pid, at)| (pf, pid) != (f, id) || at <= since));
                return pending.into_iter().filter(|&(_, _, at)| at > since).map(|(f, id, _)| (f, id)).collect();
            }
            h.unproven.clear();
        }
        pending.into_iter().map(|(f, id, _)| (f, id)).collect()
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
    pub fn observe_frame(&mut self, frame: &SensorFrame, pose: Transform, depth: Option<&DepthMap>, tracking: bool) -> Verdict {
        if self.hybrid.is_some() {
            return self.observe_hybrid(frame, pose, depth, tracking);
        }
        if !self.held && !tracking {
            // The notice judges a pass that says it tracks. A pass that already says it is lost
            // needs no notice, and judging there alarms on honest scenes whose tracker lost for
            // other reasons (a textureless part the host stereo cannot see, say).
            self.run = Run::default();
            return Verdict::Quiet;
        }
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

    fn observe_hybrid(&mut self, frame: &SensorFrame, pose: Transform, depth: Option<&DepthMap>, tracking: bool) -> Verdict {
        if !tracking {
            // (The turn of the pictures goes on over a short loss: both ends of an interval are tracked frames.)
            self.run = Run::default();
            return Verdict::Quiet;
        }
        let at_ms = frame.timestamp_ms;
        let (gap_ms, last_sample_ms) = (self.gap_ms, self.last_sample_ms);
        let h = self.hybrid.as_mut().expect("a Hybrid HD pass");
        if h.wrong_since.is_some_and(|(_, then)| then.rotation.angle_between(pose.rotation).to_degrees() >= HYBRID_TURNS_DEG) {
            h.wrong_since = None;
        }
        if let Some(since) = &mut h.stands {
            if since.get_or_insert(pose).rotation.angle_between(pose.rotation).to_degrees() >= HYBRID_TURNS_DEG {
                (h.follows, h.stands, h.wrong_since) = (false, None, None);
                h.unproven.clear();
                self.pending_keyframes.clear();
                self.run = Run::default();
                return Verdict::InStep;
            }
        }
        // The first proof has a gap of its own, and is not asked while the second has the say.
        let flow_due = (!h.follows || h.stands.is_some()) && at_ms >= last_sample_ms + gap_ms;
        if !flow_due && at_ms < h.looked_ms + h.turn.gap_ms {
            return Verdict::Quiet;
        }
        let Some((color, camera)) = frame.color.as_ref().and_then(|c| Some((c, c.camera.as_ref()?))) else { return Verdict::Quiet };
        let Some(depth) = depth else { return Verdict::Quiet };
        if h.picture_ms.replace(color.timestamp_ms) == Some(color.timestamp_ms) {
            // The picture of the frame before: the part is where it was in it.
            return Verdict::Quiet;
        }
        h.looked_ms = at_ms;
        let (features, pixels) = Self::features_of(&color.image, &self.config);
        let picture = Picture::Color(camera.clone());
        let sample = Sample { features, pixels, pose, at_ms, picture, depth: Some(depth) };
        let view = DepthView::new(&sample.picture, depth);
        let points = sample.pixels.iter().map(|&px| surface_at(&sample.picture, &view, depth, px, (self.min_mm, self.max_mm))).collect();
        let now = View { features: sample.features.clone(), pixels: sample.pixels.clone(), points, pose, at_ms, attitude: frame.imu.map(|i| i.orientation) };
        let match_window = MATCH_WINDOW_PX * sample.picture.pixel_scale();
        let said = h.turn.observe(now, |reference, now| {
            match_features(&now.features, &reference.features, 64, 0.85, |i, j| (now.pixels[i] - reference.pixels[j]).length() <= match_window)
                .into_iter()
                .map(|(i, j, _)| (i, j))
                .collect()
        });
        match said {
            Said::Behind { degrees } => {
                (h.follows, h.stands) = (true, None);
                return Verdict::Behind { degrees };
            }
            Said::Doubt if h.follows => return Verdict::Doubt,
            Said::Agrees { degrees, .. } if h.follows && degrees >= crate::picture_turn::PROVEN_DEG => {
                (h.follows, h.stands, h.wrong_since) = (false, None, None);
                h.unproven.clear();
                self.pending_keyframes.clear();
                self.run = Run::default();
                return Verdict::InStep;
            }
            Said::Agrees { proven: true, .. } => {
                h.wrong_since = None;
                h.unplaced = None;
                h.unproven.clear();
                self.pending_keyframes.clear();
                self.run = Run::default();
            }
            _ => {}
        }
        if !flow_due {
            return Verdict::Quiet;
        }
        match self.observe_sample(sample) {
            Verdict::Alarm { .. } => self.raise_stands(),
            said => said,
        }
    }

    /// Hybrid HD: the alarm does not hold the pass, it says the poses stand.
    fn raise_stands(&mut self) -> Verdict {
        let run_start = self.run.intervals.first().map(|i| i.start_ms);
        (self.held, self.run) = (false, Run::default());
        let h = self.hybrid.as_mut().expect("a Hybrid HD pass");
        let run_start = run_start.into_iter().chain(h.wrong_since.map(|(ms, _)| ms)).min();
        (h.follows, h.stands, h.stands_run_start_ms) = (true, Some(None), run_start);
        Verdict::Stands
    }

    /// The heart of the notice, on one sampled picture. Unit tests drive this directly.
    pub fn observe_sample(&mut self, sample: Sample) -> Verdict {
        self.last_sample_ms = sample.at_ms;
        if self.held {
            // The release check does not need the shortest gap; the held stretch otherwise
            // dominates the notice's per-frame cost.
            self.gap_ms = GAP_RUN_MS;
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
                if let Some(h) = &mut self.hybrid {
                    h.wrong_since = None;
                }
                self.gap_ms = GAP_HONEST_MS;
            }
            Verdict::Alarm { distance_mm } => {
                self.held = true;
                self.distance_mm = distance_mm;
                self.gap_ms = GAP_SHORT_MS;
            }
            Verdict::Quiet => {
                // Too few matches, or so few of the reference's features still match that the
                // baseline was too long (fast motion decorrelates the picture): look again soon,
                // those samples are cheap and a long baseline would see nothing at all. Too
                // little motion with the picture still recognised: wait longer, so a far or slow
                // turn accumulates enough flow to judge — but not much longer: past ~1 s the
                // matches of a turning part decorrelate faster than its flow grows. Otherwise
                // keep the gap.
                self.gap_ms = if self.last_few_matches || self.last_low_match_rate {
                    GAP_SHORT_MS
                } else if self.last_neutral {
                    (self.gap_ms * 2).clamp(GAP_SHORT_MS, GAP_MAX_MS)
                } else {
                    self.gap_ms
                };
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
            at_ms: sample.at_ms,
            picture: sample.picture.clone(),
        });
    }

    /// While held: release when two samples in a row show the moving surface has depth in range.
    fn observe_held(&mut self, sample: Sample) -> Verdict {
        let Some(reference) = self.reference.take() else {
            self.set_reference(&sample);
            return Verdict::Held { distance_mm: self.distance_mm };
        };
        let matches = match_matches(&reference, &sample);
        let moved: Vec<(Vec2, Vec2, Vec2)> = matches
            .iter()
            .copied()
            .filter(|(_, _, flow)| flow.length() >= MOVED_PX)
            .collect();
        if moved.is_empty() {
            // Keep the old reference until the part accumulates >= MOVED_PX of motion (up to
            // HELD_REF_MAX_AGE_MS) or matching breaks, so a small or slowly turning part can
            // release once it is back in range.
            let aged = sample.at_ms.saturating_sub(reference.at_ms) >= HELD_REF_MAX_AGE_MS;
            if aged || matches.len() < GAP_MIN_MATCHES {
                self.set_reference(&sample);
                self.run.released = 0;
            } else {
                self.reference = Some(reference);
            }
            return Verdict::Held { distance_mm: self.distance_mm };
        }
        self.set_reference(&sample);
        let Some(depth) = sample.depth else {
            return Verdict::Held { distance_mm: self.distance_mm };
        };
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
        let matches = match_matches(reference, sample);
        let n_matches = matches.len();
        self.last_few_matches = matches.len() < GAP_MIN_MATCHES;
        // Half or fewer of the reference's features still match: the picture changed too much
        // between the samples (a fast turn decorrelates it), so the baseline was too long and
        // the next sample must come sooner. A still background keeps matching whatever the
        // part does, so the absolute match count alone never shows this.
        self.last_low_match_rate = n_matches * 2 < reference.features.len();
        let moved: Vec<(Vec2, Vec2, Vec2)> = matches
            .into_iter()
            .filter(|(_, _, flow)| flow.length() >= MOVED_PX)
            .collect();
        self.last_neutral = moved.len() < MIN_MOVED;
        if self.last_neutral {
            // Nothing moved enough to judge. This says nothing about the pass either way, so it
            // neither adds to a run nor ends one; the next sample waits longer to see motion.
            return Verdict::Quiet;
        }
        let Some(depth) = sample.depth else {
            return Verdict::Quiet;
        };
        let scale = sample.picture.pixel_scale();
        let view = DepthView::new(&sample.picture, depth);
        let relative = compose(&reference.pose.inverse(), &sample.pose);
        let moved: Vec<_> = if self.hybrid.is_some() {
            let beside_surface = |px: Vec2| view.at(px).is_none() && view.any_near(px, EDGE_PX * scale, self.min_mm, self.max_mm);
            moved.into_iter().filter(|&(px, ..)| !beside_surface(px)).collect()
        } else {
            moved
        };
        if moved.len() < MIN_MOVED {
            return Verdict::Quiet;
        }
        let mut blind = 0usize;
        let mut in_range = 0usize;
        let mut verified = 0usize;
        let mut mbu: Vec<(Vec2, Vec2, Option<f32>)> = Vec::new();
        for &(px, ref_px, flow) in &moved {
            let raw = view.at(px);
            match raw {
                Some(d) if d >= self.min_mm && d <= self.max_mm => {
                    in_range += 1;
                    if pose_explains_at_depth(reference, sample, px, ref_px, d, &relative) {
                        verified += 1;
                    }
                }
                _ => {
                    blind += 1;
                    mbu.push((px, flow, raw));
                }
            }
        }
        // The pose is proven by the matches whose depth can be checked: the scanner moved, and
        // the picture motion is what that move predicts at the measured depths. A match without
        // depth in range cannot prove anything either way.
        if in_range >= PROOF_MATCHES && verified * 2 >= in_range {
            return Verdict::Honest;
        }
        // The moving surface has depth in range: the part is where the depth is.
        if blind * 2 < moved.len() {
            return Verdict::Honest;
        }
        let coherent = count_coherent(&mbu, COHERENT_RADIUS_PX * scale);
        let suspicious = mbu.len() >= MIN_SUSPICIOUS && coherent >= MIN_SUSPICIOUS;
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
        // The alarm is about recent, steady motion: intervals older than the window fall out, and
        // a flow that reverses against the last interval starts a new run (a part on the turntable
        // keeps turning the same way; a hand waving in the background goes back and forth).
        self.run.intervals.retain(|i| sample.at_ms.saturating_sub(i.at_ms) <= RUN_WINDOW_MS);
        if self.run.intervals.last().is_some_and(|last| last.flow_sum.dot(flow_sum) < 0.0) {
            self.run = Run::default();
        }
        self.gap_ms = self.gap_ms.min(GAP_RUN_MS);
        let turned_deg = relative.rotation.angle_between(glam::Quat::IDENTITY).to_degrees();
        // Capped at the small picture's matching window: a background flowing past very fast would
        // otherwise demand so much turn that turning poses look still.
        let least_deg = ((flow_abs / n).min(MATCH_WINDOW_PX) / (FLOW_PER_RADIAN * sample.picture.focal_px())).to_degrees();
        if let Some(h) = &mut self.hybrid {
            h.wrong_since.get_or_insert((reference.at_ms, reference.pose));
        }
        self.run.intervals.push(Interval {
            at_ms: sample.at_ms,
            start_ms: reference.at_ms,
            flow_sum,
            flow_abs,
            centroid: centroid / n,
            count: mbu.len(),
            depths,
            turned_deg,
            least_deg,
        });
        let intervals = &self.run.intervals;
        // Hybrid HD: "nothing moves" is what the poses must say, over a longer time.
        let poses_stand = || {
            let sum = |of: fn(&Interval) -> f32| intervals.iter().map(of).sum::<f32>();
            intervals.len() >= HYBRID_INTERVALS
                && sample.at_ms - intervals[0].at_ms >= HYBRID_SPAN_MS
                && sum(|i| i.turned_deg) <= HYBRID_STILL_SHARE * sum(|i| i.least_deg)
        };
        if intervals.len() >= ALARM_INTERVALS && (self.hybrid.is_none() || poses_stand()) {
            let span = intervals.last().unwrap().at_ms - intervals[0].at_ms;
            let total_flow: f32 = intervals.iter().map(|i| i.flow_abs).sum();
            if span >= ALARM_SPAN_MS && total_flow >= ALARM_FLOW_PX * scale && !is_walker(intervals) {
                let distance_mm = median(&intervals.last().unwrap().depths);
                return Verdict::Alarm { distance_mm };
            }
        }
        Verdict::Quiet
    }
}

/// The matches between the reference and the sample: (current pixel, reference pixel, flow).
fn match_matches(reference: &Reference, sample: &Sample) -> Vec<(Vec2, Vec2, Vec2)> {
    let window = MATCH_WINDOW_PX * sample.picture.pixel_scale();
    let matches = match_features(&sample.features, &reference.features, 64, 0.85, |i, j| {
        (sample.pixels[i] - reference.pixels[j]).length() <= window
    });
    matches
        .into_iter()
        .map(|(i, j, _)| (sample.pixels[i], reference.pixels[j], sample.pixels[i] - reference.pixels[j]))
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
                            // Cover the sample's whole projected cell, not a fixed number of colour
                            // pixels: the POP 4's colour focal length is about 2.1 times the depth
                            // camera's, so neighbouring samples are about 6.3 colour pixels apart.
                            let side = |step: f32| (step.ceil() + 1.0).clamp(3.0, 16.0) as i64;
                            let sx = side(DEPTH_STEP as f32 * cam.intrinsics.fx * d / (k.fx * zc));
                            let sy = side(DEPTH_STEP as f32 * cam.intrinsics.fy * d / (k.fy * zc));
                            let (x0, y0) = (
                                (p.x - (sx - 1) as f32 * 0.5).round() as i64,
                                (p.y - (sy - 1) as f32 * 0.5).round() as i64,
                            );
                            for dy in 0..sy {
                                for dx in 0..sx {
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

    /// Whether anything within `radius` pixels has depth between `min_mm` and `max_mm`.
    fn any_near(&self, px: Vec2, radius: f32, min_mm: f32, max_mm: f32) -> bool {
        let r = radius.round() as i32;
        let step = ((r / 5).max(2)) as usize;
        (-r..=r).step_by(step).any(|dy| (-r..=r).step_by(step).any(|dx| self.at(px + Vec2::new(dx as f32, dy as f32)).is_some_and(|d| d >= min_mm && d <= max_mm)))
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

/// The surface point (scanner frame) a picture's pixel shows, read from the depth image itself; `None` without
/// depth in range there, and at a step.
fn surface_at(picture: &Picture, view: &DepthView, depth: &DepthMap, px: Vec2, (min_mm, max_mm): (f32, f32)) -> Option<Vec3> {
    let k = depth.intrinsics?;
    let mut p = picture.unproject(px, view.at(px)?);
    let eye = picture.unproject(px, 0.0);
    for _ in 0..3 {
        let (u, v) = ((k.cx + k.fx * p.x / p.y).round() as i64, (k.cy - k.fy * p.z / p.y).round() as i64);
        let (mut sum, mut n, mut lo, mut hi) = (0.0f32, 0, f32::MAX, 0.0f32);
        for (x, y) in (-1..=1).flat_map(|dy| (-1..=1).map(move |dx| (u + dx, v + dy))) {
            if x < 0 || y < 0 || x >= depth.width as i64 || y >= depth.height as i64 {
                return None;
            }
            let raw = depth.data[y as usize * depth.width as usize + x as usize];
            if raw != 0 {
                let d = raw as f32 * depth.scale_mm;
                (sum, n, lo, hi) = (sum + d, n + 1, lo.min(d), hi.max(d));
            }
        }
        if n < 5 || hi - lo > 6.0 {
            return None;
        }
        // Where the pixel's ray has that depth.
        p = eye + (p - eye) * ((sum / n as f32 - eye.y) / (p.y - eye.y));
    }
    (p.is_finite() && p.y >= min_mm && p.y <= max_mm).then_some(p)
}

/// Whether the pose change from the reference to the sample explains a match whose depth is
/// measured: the current pixel's point at its measured depth, carried through the pose change
/// into the reference frame, lands on the reference pixel.
fn pose_explains_at_depth(
    reference: &Reference,
    sample: &Sample,
    px: Vec2,
    ref_px: Vec2,
    depth_mm: f32,
    relative: &Transform,
) -> bool {
    let p = sample.picture.unproject(px, depth_mm);
    let Some(a) = reference.picture.project(relative.transform_point3(p)) else {
        return false;
    };
    // Never more than half the way the match moved (but the unscaled limit): on a large picture
    // the scaled limit alone let a standing pose explain what moved 4 to 7 px.
    let limit = (EXPLAINED_PX * sample.picture.pixel_scale()).min(((px - ref_px).length() * 0.5).max(EXPLAINED_PX));
    (a - ref_px).length() <= limit
}

/// How many of the moved, blind, unexplained matches have neighbours moving alike.
fn count_coherent(mbu: &[(Vec2, Vec2, Option<f32>)], radius_px: f32) -> usize {
    mbu.iter()
        .filter(|(p, f, _)| {
            let dir = *f / f.length().max(1e-6);
            mbu.iter()
                .filter(|(q, g, _)| {
                    (*q - *p).length() <= radius_px && dir.dot(*g / g.length().max(1e-6)) > COHERENT_COS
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

    /// The same features moved by `flow` (every feature translates alike).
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

    /// Review finding 4 (documented limit, report "After the review"): a still, correctly tracked
    /// part with something moving steadily behind it — a screen out of range whose content
    /// scrolls — raises the same signature as the part itself standing out of range: moving
    /// matches with no depth in the window, a pose that does not explain them, and still
    /// in-range matches that never enter the moved set. Picture and depth alone cannot separate
    /// the two, so the notice alarms on both once the moving group's matched subset changes (a
    /// perfect steady translation is caught by the walker heuristic, `walker_does_not_alarm`; a
    /// real scroll wraps and changes the subset). Pinned: the same stream alarms whether the
    /// moving group is the part (750 mm) or what is behind it (1500 mm) — the depth value outside
    /// the window does not matter — and stays quiet with the moving group in range (the depth,
    /// not the thing, decides).
    #[test]
    fn a_scrolling_blind_group_alarms_whether_it_is_the_part_or_what_is_behind_it() {
        // Depth map split at x = 320: left half `left_mm` (the still part), right half `right_mm`
        // (the moving group).
        let split_sample = |at_ms: u64, still: &[(u64, Vec2)], moving: &[(u64, Vec2)], left_mm: f32, right_mm: f32| -> Sample<'static> {
            let all: Vec<(u64, Vec2)> = still.iter().chain(moving.iter()).copied().collect();
            let (f, p): (Vec<Feature>, Vec<Vec2>) = all.iter().map(|&(id, px)| feature(id, px)).unzip();
            let (w, h) = (640u32, 512u32);
            let mut data = vec![0u16; (w * h) as usize];
            for y in 0..h {
                for x in 0..w {
                    let mm = if x < 320 { left_mm } else { right_mm };
                    data[(y * w + x) as usize] = if mm <= 0.0 { 0 } else { (mm / 0.1).round() as u16 };
                }
            }
            let depth = DepthMap { width: w, height: h, scale_mm: 0.1, data, intrinsics: Some(intrinsics()) };
            Sample {
                features: f,
                pixels: p,
                pose: identity(),
                at_ms,
                picture: Picture::Ir { intrinsics: intrinsics(), size: (640, 512) },
                depth: Some(Box::leak(Box::new(depth))),
            }
        };
        // The still group (the part, in range at 400 mm) on the left; the moving group on the right.
        let still: Vec<(u64, Vec2)> = (1..=20u64).map(|i| (i, Vec2::new(120.0 + (i % 5) as f32 * 20.0, 200.0 + (i / 5) as f32 * 20.0))).collect();
        let moving0: Vec<(u64, Vec2)> = (101..=120u64)
            .map(|i| {
                let j = i - 101;
                (i, Vec2::new(380.0 + (j % 5) as f32 * 20.0, 200.0 + (j / 5) as f32 * 20.0))
            })
            .collect();
        let stream = |right_mm: f32, wrap: bool| -> Vec<Verdict> {
            let mut samples = Vec::new();
            for k in 0..12u64 {
                let dx = 6.0 * k as f32;
                let moving: Vec<(u64, Vec2)> = moving0
                    .iter()
                    .map(|&(id, px)| {
                        let mut x = px.x + dx;
                        if wrap && x > 500.0 {
                            x -= 160.0; // scrolled off the right, reappears at the left
                        }
                        (id, Vec2::new(x, px.y))
                    })
                    .collect();
                samples.push(split_sample(k * 200, &still, &moving, 400.0, right_mm));
            }
            run(samples)
        };
        let alarms = |v: &[Verdict]| v.iter().filter(|v| matches!(v, Verdict::Alarm { .. })).count();
        // The scrolling group out of range alarms, whether it is the part or what is behind it.
        for (name, right_mm) in [("the part itself", 750.0f32), ("a screen behind it", 1500.0)] {
            let verdicts = stream(right_mm, true);
            assert_eq!(alarms(&verdicts), 1, "{name} out of range must alarm exactly once, got {verdicts:?}");
        }
        // The same scroll with the moving group in range: the depth says the moving surface is
        // where the depth is, so the pass is honest and nothing alarms.
        let verdicts = stream(400.0, true);
        assert_eq!(alarms(&verdicts), 0, "a moving group in range must not alarm, got {verdicts:?}");
        // A perfect steady translation (nothing wraps, the matched subset never changes) is
        // caught by the walker heuristic instead.
        let verdicts = stream(1500.0, false);
        assert_eq!(alarms(&verdicts), 0, "a perfect translation must not alarm (walker), got {verdicts:?}");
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

    /// A hand waving in the background, out of the depth range: features move coherently and are
    /// blind, but the motion reverses again and again instead of steady turning. No alarm.
    #[test]
    fn waving_hand_does_not_alarm() {
        let base = grid(24, 8.0);
        let mut samples = Vec::new();
        for k in 0..12u64 {
            // The hand swings left and right, 20 px each way, reversing every sample.
            let flow = Vec2::new(if k % 2 == 0 { 20.0 } else { -20.0 }, 0.0);
            samples.push(sample(k * 200, &moved(&base, flow), identity(), 100.0));
        }
        let verdicts = run(samples);
        assert!(
            !verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "a waving hand must not alarm, got {verdicts:?}"
        );
    }

    /// A handheld scanner turns (its pose verified by the in-range matches at their measured
    /// depths) while a blind group moves steadily beside it. The verified motion reads the
    /// interval as honest; without the pose proof the blind majority would alarm. (The simulator's
    /// wall stands inside the depth window, so no scene exercises this; a real room's far wall
    /// does.)
    #[test]
    fn verified_scanner_motion_overrides_blind_motion() {
        let pic = Picture::Ir { intrinsics: intrinsics(), size: (640, 512) };
        // Group A: in range (400 mm), moving exactly as the scanner's turn predicts.
        let group_a: Vec<(u64, Vec2)> = (0..15)
            .map(|i| (300 + i as u64, Vec2::new(200.0 + (i % 4) as f32 * 20.0, 150.0 + (i / 4) as f32 * 20.0)))
            .collect();
        // Group B: blind (100 mm), two clusters moving apart, zero net flow (not a passer-by).
        let left: Vec<(u64, Vec2)> = (0..12)
            .map(|i| (100 + i as u64, Vec2::new(408.0 + (i % 4) as f32 * 8.0, 292.0 + (i / 4) as f32 * 8.0)))
            .collect();
        let right: Vec<(u64, Vec2)> = (0..12)
            .map(|i| (200 + i as u64, Vec2::new(468.0 + (i % 4) as f32 * 8.0, 292.0 + (i / 4) as f32 * 8.0)))
            .collect();
        // A depth map with group A's area in range and the rest blind.
        let mut depth = depth_map(640, 512, 100.0);
        for y in 120..240 {
            for x in 150..500 {
                depth.data[(y * 640 + x) as usize] = (400.0f32 / 0.1).round() as u16;
            }
        }
        let mut sb = StillBackground::new(200.0, 600.0);
        let mut pixels_a: Vec<Vec2> = group_a.iter().map(|&(_, px)| px).collect();
        let mut prev_pose = identity();
        let mut verdicts = Vec::new();
        for k in 0..8u64 {
            let angle = (k as f32 * 2.0).to_radians();
            let pose = Transform::from_rotation_translation(glam::Quat::from_rotation_z(angle), Vec3::ZERO);
            if k > 0 {
                let relative = compose(&prev_pose.inverse(), &pose).inverse();
                pixels_a = pixels_a
                    .iter()
                    .map(|&px| pic.project(relative.transform_point3(pic.unproject(px, 400.0))).unwrap_or(px))
                    .collect();
            }
            let flow = 6.0 * k as f32;
            let features: Vec<(u64, Vec2)> = group_a
                .iter()
                .map(|&(id, _)| id)
                .zip(pixels_a.iter().cloned())
                .chain(left.iter().map(|&(id, px)| (id, px - Vec2::new(flow, 0.0))))
                .chain(right.iter().map(|&(id, px)| (id, px + Vec2::new(flow, 0.0))))
                .collect();
            let (f, p): (Vec<Feature>, Vec<Vec2>) = features.iter().map(|&(id, px)| feature(id, px)).unzip();
            verdicts.push(sb.observe_sample(Sample {
                features: f,
                pixels: p,
                pose,
                at_ms: k * 200,
                picture: pic.clone(),
                depth: Some(Box::leak(Box::new(depth.clone()))),
            }));
            prev_pose = pose;
        }
        assert!(
            !verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "a verified scanner motion must stay quiet, got {verdicts:?}"
        );
    }

    /// A fast turn decorrelates the picture: half or fewer of the reference's features still
    /// match, so the next sample must come at the short gap, not after a doubled one — a still
    /// background keeps the absolute match count up while the turning part decorrelates unseen.
    /// A recognised still picture still grows the gap (a slow turn needs the longer baseline).
    #[test]
    fn a_collapsed_match_rate_keeps_the_gap_short() {
        let base = grid(40, 20.0);
        let mut sb = StillBackground::new(200.0, 600.0);
        sb.observe_sample(sample(0, &base, identity(), 400.0));
        assert_eq!(sb.gap_ms, GAP_SHORT_MS);
        // Only a quarter of the features still match, and those barely moved: neutral, but the
        // baseline was too long for this picture.
        let few: Vec<(u64, Vec2)> = base.iter().take(10).map(|&(id, px)| (id, px + Vec2::new(1.0, 0.0))).collect();
        sb.observe_sample(sample(200, &few, identity(), 400.0));
        assert_eq!(sb.gap_ms, GAP_SHORT_MS, "a collapsed match rate must keep the short gap");
        // The same neutral interval with the picture still recognised grows the gap.
        let mut sb2 = StillBackground::new(200.0, 600.0);
        sb2.observe_sample(sample(0, &base, identity(), 400.0));
        sb2.observe_sample(sample(200, &base, identity(), 400.0));
        assert_eq!(sb2.gap_ms, GAP_SHORT_MS * 2, "a recognised still picture grows the gap");
    }

    /// The alarm holds the pass, and two samples whose moved matches have depth in range again
    /// release it (the part came back into the window).
    #[test]
    fn held_releases_when_the_moving_surface_has_depth_again() {
        // Two clusters moving apart, zero net flow (not a passer-by), all blind: the alarm fires.
        let left: Vec<(u64, Vec2)> = (0..12)
            .map(|i| (100 + i as u64, Vec2::new(408.0 + (i % 4) as f32 * 8.0, 292.0 + (i / 4) as f32 * 8.0)))
            .collect();
        let right: Vec<(u64, Vec2)> = (0..12)
            .map(|i| (200 + i as u64, Vec2::new(468.0 + (i % 4) as f32 * 8.0, 292.0 + (i / 4) as f32 * 8.0)))
            .collect();
        let mut sb = StillBackground::new(200.0, 600.0);
        let mut verdicts = Vec::new();
        for k in 0..6u64 {
            let flow = 6.0 * k as f32;
            let features: Vec<(u64, Vec2)> = left
                .iter()
                .map(|&(id, px)| (id, px - Vec2::new(flow, 0.0)))
                .chain(right.iter().map(|&(id, px)| (id, px + Vec2::new(flow, 0.0))))
                .collect();
            verdicts.push(sb.observe_sample(sample(k * 200, &features, identity(), 100.0)));
        }
        assert!(
            verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "the blind steady motion must alarm, got {verdicts:?}"
        );
        assert!(sb.held());
        // The same motion, now with depth in range everywhere: held, held, release.
        let mut released = None;
        for k in 6..10u64 {
            let flow = 6.0 * k as f32;
            let features: Vec<(u64, Vec2)> = left
                .iter()
                .map(|&(id, px)| (id, px - Vec2::new(flow, 0.0)))
                .chain(right.iter().map(|&(id, px)| (id, px + Vec2::new(flow, 0.0))))
                .collect();
            let v = sb.observe_sample(sample(k * 200, &features, identity(), 400.0));
            if matches!(v, Verdict::Release) {
                released = Some(k);
                break;
            }
            assert!(matches!(v, Verdict::Held { .. }), "expected held, got {v:?}");
        }
        assert!(released.is_some(), "the pass must release once the moving surface has depth again");
        assert!(!sb.held());
    }

    /// notice-core #4: while held, a small or slowly turning part moves less than 4 px per 450 ms
    /// sample. Keeping the reference until motion reaches 4 px (up to 3 s) lets it release once it
    /// is back in range, while a genuinely still scene (> 3 s) stays held.
    #[test]
    fn held_releases_for_a_slowly_moving_part_by_growing_the_baseline() {
        let left: Vec<(u64, Vec2)> = (0..12)
            .map(|i| (100 + i as u64, Vec2::new(380.0 + (i % 4) as f32 * 8.0, 292.0 + (i / 4) as f32 * 8.0)))
            .collect();
        let right: Vec<(u64, Vec2)> = (0..12)
            .map(|i| (200 + i as u64, Vec2::new(440.0 + (i % 4) as f32 * 8.0, 292.0 + (i / 4) as f32 * 8.0)))
            .collect();
        let at_flow = |flow: f32| -> Vec<(u64, Vec2)> {
            left.iter()
                .map(|&(id, px)| (id, px - Vec2::new(flow, 0.0)))
                .chain(right.iter().map(|&(id, px)| (id, px + Vec2::new(flow, 0.0))))
                .collect()
        };
        let mut sb = StillBackground::new(200.0, 600.0);
        for k in 0..6u64 {
            sb.observe_sample(sample(k * 200, &at_flow(6.0 * k as f32), identity(), 100.0));
        }
        assert!(sb.held(), "fixture must be held after blind motion");

        // Now the part is back in range (400 mm), moving slowly: only 1.5 px per 450 ms sample
        // (< MOVED_PX = 4.0). Without keeping the reference, every sample has moved.is_empty()
        // and the hold never ends.
        let base_flow = 30.0f32;
        let mut released = None;
        for step in 1..=10u64 {
            let t = 1200 + step * 450;
            let v = sb.observe_sample(sample(t, &at_flow(base_flow + 1.5 * step as f32), identity(), 400.0));
            if matches!(v, Verdict::Release) {
                released = Some(step);
                break;
            }
            assert!(matches!(v, Verdict::Held { .. }), "expected held, got {v:?}");
        }
        assert!(released.is_some(), "slowly moving in-range part must release by growing the baseline");
        assert!(!sb.held());

        // A genuinely still scene (> 3 s with 0 px motion) must stay held and reset `released`.
        let mut sb_still = StillBackground::new(200.0, 600.0);
        for k in 0..6u64 {
            sb_still.observe_sample(sample(k * 200, &at_flow(6.0 * k as f32), identity(), 100.0));
        }
        assert!(sb_still.held());
        sb_still.run.released = 1;
        for step in 1..=10u64 {
            let v = sb_still.observe_sample(sample(1200 + step * 450, &at_flow(30.0), identity(), 400.0));
            assert!(matches!(v, Verdict::Held { .. }), "still scene must stay held, got {v:?}");
        }
        assert_eq!(sb_still.run.released, 0, "an aged-out still reference resets release count");
    }

    /// The POP 4's colour picture has about 2.1 times the depth picture's focal length in pixels.
    /// Every projected surface pixel must still find depth; a fixed 3x3 splat covers only about
    /// 22 % of it. Border pixels are left out: no sample outside the depth image can cover them.
    #[test]
    fn pop4_colour_pixels_have_their_depth() {
        let k = PinholeIntrinsics { fx: 742.278, fy: 742.278, cx: 320.0, cy: 256.0 };
        let cam = ColorCamera {
            width: 1280,
            height: 1024,
            intrinsics: PinholeIntrinsics { fx: 1564.9022, fy: 1564.9022, cx: 640.0, cy: 512.0 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: Vec3::ZERO,
        };
        let depth = DepthMap {
            width: 640,
            height: 512,
            scale_mm: 0.1,
            data: vec![4000; 640 * 512],
            intrinsics: Some(k),
        };
        let view = DepthView::new(&Picture::Color(std::sync::Arc::new(cam.clone())), &depth);
        let (mut covered, mut total) = (0usize, 0usize);
        for y in (16..1008).step_by(4) {
            for x in (16..1264).step_by(4) {
                let px = Vec2::new(x as f32, y as f32);
                total += 1;
                covered += view.at(px).is_some_and(|z| (z - 400.0).abs() < 0.2) as usize;
            }
        }
        let share = covered as f32 / total as f32;
        eprintln!("POP 4 colour pixels with depth: {covered}/{total} = {:.1} %", share * 100.0);
        assert!(total > 5000);
        assert!(share > 0.95, "only {:.1} % of the colour surface has depth", share * 100.0);
    }

    /// On the POP 4's 1280x1024 (fx ≈ 1565) colour picture, features on the same part are about
    /// 2.4 times farther apart in pixels than on a 640x512 (fx ≈ 655) picture. The coherence
    /// neighbourhood and matching window must scale with the focal length so sparse moving
    /// features on a turning part still count as coherent.
    #[test]
    fn pop4_colour_camera_scales_spatial_thresholds() {
        let cam = std::sync::Arc::new(ColorCamera {
            width: 1280,
            height: 1024,
            intrinsics: PinholeIntrinsics { fx: 1564.9022, fy: 1564.9022, cx: 640.0, cy: 512.0 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: Vec3::ZERO,
        });
        let depth = DepthMap {
            width: 640,
            height: 512,
            scale_mm: 0.1,
            data: vec![1000; 640 * 512], // 100 mm: out of range (blind)
            intrinsics: Some(PinholeIntrinsics { fx: 742.278, fy: 742.278, cx: 320.0, cy: 256.0 }),
        };
        // Two clusters moving apart (zero net flow, not a walker), spaced 90 px apart in the
        // 1280x1024 picture (~38 px at fx=655, beyond the unscaled 64 px coherence radius).
        let left: Vec<(u64, Vec2)> = (0..6)
            .map(|i| (100 + i as u64, Vec2::new(260.0 + (i % 3) as f32 * 90.0, 320.0 + (i / 3) as f32 * 90.0)))
            .collect();
        let right: Vec<(u64, Vec2)> = (0..6)
            .map(|i| (200 + i as u64, Vec2::new(760.0 + (i % 3) as f32 * 90.0, 320.0 + (i / 3) as f32 * 90.0)))
            .collect();
        let mut sb = StillBackground::new(200.0, 600.0);
        let mut alarmed = false;
        for k in 0..6u64 {
            let flow = 15.0 * k as f32;
            let features: Vec<(u64, Vec2)> = left
                .iter()
                .map(|&(id, px)| (id, px - Vec2::new(flow, 0.0)))
                .chain(right.iter().map(|&(id, px)| (id, px + Vec2::new(flow, 0.0))))
                .collect();
            let (f, p): (Vec<Feature>, Vec<Vec2>) = features.iter().map(|&(id, px)| feature(id, px)).unzip();
            let v = sb.observe_sample(Sample {
                features: f,
                pixels: p,
                pose: identity(),
                at_ms: k * 200,
                picture: Picture::Color(cam.clone()),
                depth: Some(&depth),
            });
            if matches!(v, Verdict::Alarm { .. }) {
                alarmed = true;
            }
        }
        assert!(alarmed, "coherent blind motion at POP 4 pixel scale must alarm");
    }

    /// Hybrid HD: when `Stands` fires after the pass already turned (>= 20 deg), `take_stands_keyframes(true)`
    /// must take back only keyframes stored from the first suspicious interval of the run onward,
    /// leaving the earlier turned pass intact; when the pass never turned (`false`), all pending
    /// keyframes are taken back.
    #[test]
    fn hybrid_stands_take_respects_whether_the_pass_turned() {
        let split_sample = |at_ms: u64, still: &[(u64, Vec2)], moving: &[(u64, Vec2)]| -> Sample<'static> {
            let all: Vec<(u64, Vec2)> = still.iter().chain(moving.iter()).copied().collect();
            let (f, p): (Vec<Feature>, Vec<Vec2>) = all.iter().map(|&(id, px)| feature(id, px)).unzip();
            let (w, h) = (640u32, 512u32);
            let mut data = vec![0u16; (w * h) as usize];
            for y in 0..h {
                for x in 0..w {
                    let mm: f32 = if x < 320 { 400.0 } else { 1500.0 };
                    data[(y * w + x) as usize] = (mm / 0.1).round() as u16;
                }
            }
            let depth = DepthMap { width: w, height: h, scale_mm: 0.1, data, intrinsics: Some(intrinsics()) };
            Sample {
                features: f,
                pixels: p,
                pose: identity(),
                at_ms,
                picture: Picture::Ir { intrinsics: intrinsics(), size: (640, 512) },
                depth: Some(Box::leak(Box::new(depth))),
            }
        };
        let still: Vec<(u64, Vec2)> = (1..=20u64).map(|i| (i, Vec2::new(100.0 + (i % 5) as f32 * 20.0, 200.0 + (i / 5) as f32 * 20.0))).collect();
        let moving0: Vec<(u64, Vec2)> = (101..=120u64)
            .map(|i| {
                let j = i - 101;
                (i, Vec2::new(380.0 + (j % 5) as f32 * 20.0, 200.0 + (j / 5) as f32 * 20.0))
            })
            .collect();
        let drive_to_stands = |sb: &mut StillBackground| -> u64 {
            // Keyframes stored earlier while turning (t = 100, 500, 900 ms).
            sb.note_keyframe(1, 10, 100);
            sb.note_keyframe(5, 11, 500);
            sb.note_keyframe(9, 12, 900);
            let mut alarm_at = None;
            for k in 0..12u64 {
                let at_ms = 2000 + k * 350;
                if k == 3 {
                    // One stray keyframe stored during the stopped-turntable run.
                    sb.note_keyframe(30, 13, at_ms);
                }
                let dx = 12.0 * k as f32;
                let moving: Vec<(u64, Vec2)> = moving0
                    .iter()
                    .map(|&(id, px)| {
                        let mut x = px.x + dx;
                        if x > 500.0 {
                            x -= 160.0;
                        }
                        (id, Vec2::new(x, px.y))
                    })
                    .collect();
                if matches!(sb.observe_sample(split_sample(at_ms, &still, &moving)), Verdict::Alarm { .. }) {
                    sb.raise_stands();
                    alarm_at = Some(at_ms);
                    break;
                }
            }
            alarm_at.expect("scrolling blind background must raise Alarm/Stands")
        };

        let mut sb_turned = StillBackground::for_hybrid(200.0, 600.0);
        drive_to_stands(&mut sb_turned);
        assert_eq!(sb_turned.take_stands_keyframes(true), vec![(30, 13)], "only keyframes from the run onward are taken");

        let mut sb_still = StillBackground::for_hybrid(200.0, 600.0);
        drive_to_stands(&mut sb_still);
        assert_eq!(sb_still.take_stands_keyframes(false), vec![(1, 10), (5, 11), (9, 12), (30, 13)], "a pass that never turned takes everything back");
    }

    /// A turntable stretch for the Hybrid HD notice: a still part in range at the left, a printed
    /// strip without depth at the right that scrolls by `step` steps, the poses turned by `deg`.
    fn stretch(at_ms: u64, step: u64, deg: f32) -> Sample<'static> {
        let still = (1..=20u64).map(|i| (i, Vec2::new(100.0 + (i % 5) as f32 * 20.0, 200.0 + (i / 5) as f32 * 20.0)));
        let moving = (0..20u64).map(|j| {
            let mut x = 380.0 + (j % 5) as f32 * 20.0 + 12.0 * step as f32;
            while x > 500.0 {
                x -= 160.0;
            }
            (101 + j, Vec2::new(x, 200.0 + (j / 5) as f32 * 20.0))
        });
        let (features, pixels): (Vec<Feature>, Vec<Vec2>) = still.chain(moving).map(|(id, px)| feature(id, px)).unzip();
        let (w, h) = (640u32, 512u32);
        let data = (0..w * h).map(|i| if i % w < 320 { 4000u16 } else { 15000 }).collect();
        let depth = DepthMap { width: w, height: h, scale_mm: 0.1, data, intrinsics: Some(intrinsics()) };
        Sample {
            features,
            pixels,
            pose: Transform::from_rotation_translation(glam::Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO),
            at_ms,
            picture: Picture::Ir { intrinsics: intrinsics(), size: (640, 512) },
            depth: Some(Box::leak(Box::new(depth))),
        }
    }

    /// Feeds the stretch from `at_ms` until the notice says the poses stand; `before` sees each
    /// sample number first. Returns the sample number.
    fn drive_until_stands(sb: &mut StillBackground, at_ms: u64, deg: impl Fn(u64) -> f32, mut before: impl FnMut(u64, &mut StillBackground)) -> u64 {
        for k in 0..30u64 {
            before(k, sb);
            if matches!(sb.observe_sample(stretch(at_ms + k * 350, k, deg(k))), Verdict::Alarm { .. }) {
                sb.raise_stands();
                return k;
            }
        }
        panic!("the notice never says the poses stand");
    }

    /// The poses began to look wrong before the run that raised the notice: a keyframe stored since
    /// the last picture that agreed with them is taken back too.
    #[test]
    fn a_keyframe_since_the_last_good_picture_is_taken_back_when_the_poses_stand() {
        let mut sb = StillBackground::for_hybrid(200.0, 600.0);
        sb.note_keyframe(1, 10, 900);
        // The first sample is the reference of the first interval.
        drive_until_stands(&mut sb, 2000, |_| 0.0, |k, sb| {
            if k == 1 {
                sb.note_keyframe(2, 11, 2100);
            }
        });
        assert_eq!(sb.take_stands_keyframes(true), vec![(2, 11)]);
    }

    /// A lost picture proves nothing: what was stored before it since the poses began to look wrong
    /// is as wrong as what came after.
    #[test]
    fn a_lost_picture_does_not_forget_since_when_the_poses_look_wrong() {
        let mut sb = StillBackground::for_hybrid(200.0, 600.0);
        sb.note_keyframe(1, 10, 900);
        drive_until_stands(&mut sb, 2000, |_| 0.0, |k, sb| match k {
            2 => sb.note_keyframe(3, 12, 2000 + 2 * 350 - 100),
            3 => assert_eq!(sb.observe_frame(&SensorFrame::new(4, 3000), identity(), None, false), Verdict::Quiet),
            _ => {}
        });
        assert_eq!(sb.take_stands_keyframes(true), vec![(3, 12)]);
    }

    /// A platter that stopped looking wrong and turned on again: what that turn stored stays.
    #[test]
    fn a_good_turn_after_a_suspicious_picture_keeps_its_keyframes() {
        let mut sb = StillBackground::for_hybrid(200.0, 600.0);
        for k in 0..2u64 {
            assert!(!matches!(sb.observe_sample(stretch(2000 + k * 350, k, 0.0)), Verdict::Alarm { .. }));
        }
        for k in 2..5u64 {
            let deg = 8.5 * (k - 1) as f32;
            assert!(!matches!(sb.observe_sample(stretch(2000 + k * 350, k, deg)), Verdict::Alarm { .. }));
            sb.note_keyframe(k, 10 + k, 2000 + k * 350);
        }
        sb.observe_frame(&SensorFrame::new(9, 4000), identity(), None, false);
        // The pipeline shows the notice every tracked frame, so it sees the poses' turn.
        sb.observe_frame(&SensorFrame::new(10, 4000), stretch(4000, 0, 25.5).pose, None, true);
        drive_until_stands(&mut sb, 4000, |_| 25.5, |_, _| {});
        assert!(sb.take_stands_keyframes(true).is_empty(), "the turned frames stay");
    }

    /// Slipping poses (a little turn each picture, one picture more) read now as standing, now
    /// not. A picture that reads as not standing proves nothing: after a lost picture, what was
    /// stored during the slip is still taken back, whether that picture came before the storing or
    /// was the first one.
    #[test]
    fn an_uneven_interval_of_a_slip_does_not_forget_since_when_the_poses_look_wrong() {
        // The sample whose interval turns more, and the sample before which a keyframe is stored.
        for (uneven, stored) in [(3u64, 2u64), (1, 2)] {
            let mut sb = StillBackground::for_hybrid(200.0, 600.0);
            sb.note_keyframe(1, 10, 900);
            let slip = |k: u64| 0.2 * k as f32 + if k >= uneven { 1.1 } else { 0.0 };
            drive_until_stands(&mut sb, 2000, slip, |k, sb| {
                if k == stored {
                    sb.note_keyframe(3, 12, 2000 + k * 350 - 100);
                }
                if k == 4 {
                    assert_eq!(sb.observe_frame(&SensorFrame::new(4, 3300), identity(), None, false), Verdict::Quiet);
                }
            });
            assert_eq!(sb.take_stands_keyframes(true), vec![(3, 12)], "uneven interval {uneven}");
        }
    }

    /// The POP 4's colour camera (1280x1024, f 1565) with the depth of an identical pose.
    fn pop4_picture() -> Picture {
        Picture::Color(std::sync::Arc::new(ColorCamera {
            width: 1280,
            height: 1024,
            intrinsics: PinholeIntrinsics { fx: 1564.9022, fy: 1564.9022, cx: 640.0, cy: 512.0 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: Vec3::ZERO,
        }))
    }

    /// Depth for [`pop4_picture`]: 400 mm left of the picture's middle, 100 mm (out of range) right.
    fn pop4_depth() -> &'static DepthMap {
        let data = (0..640u32 * 512).map(|i| if i % 640 < 320 { 4000u16 } else { 1000 }).collect();
        Box::leak(Box::new(DepthMap {
            width: 640,
            height: 512,
            scale_mm: 0.1,
            data,
            intrinsics: Some(PinholeIntrinsics { fx: 742.278, fy: 742.278, cx: 320.0, cy: 256.0 }),
        }))
    }

    fn pop4_sample(at_ms: u64, points: &[(u64, Vec2)], deg: f32) -> Sample<'static> {
        let (features, pixels): (Vec<Feature>, Vec<Vec2>) = points.iter().map(|&(id, px)| feature(id, px)).unzip();
        let pose = Transform::from_rotation_translation(glam::Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO);
        Sample { features, pixels, pose, at_ms, picture: pop4_picture(), depth: Some(pop4_depth()) }
    }

    /// On the large colour picture a pose that stood still "explained" matches that moved 6 px, so a
    /// pass whose part is partly out of range counted as honest.
    #[test]
    fn a_standing_pose_does_not_explain_matches_that_moved_on_the_large_picture() {
        let grid = |n: u64, first: u64, x: f32| (0..n).map(move |i| (first + i, Vec2::new(x + (i % 4) as f32 * 60.0, 300.0 + (i / 4) as f32 * 60.0)));
        let points: Vec<(u64, Vec2)> = grid(12, 100, 300.0).chain(grid(14, 200, 760.0)).collect();
        let mut sb = StillBackground::new(200.0, 600.0);
        sb.note_keyframe(1, 7, 0);
        for k in 0..8u64 {
            let moved: Vec<_> = points.iter().map(|&(id, px)| (id, px + Vec2::new(6.0 * k as f32, 0.0))).collect();
            let verdict = sb.observe_sample(pop4_sample(k * 450, &moved, 0.0));
            assert_ne!(verdict, Verdict::Honest, "sample {k}");
        }
        assert_eq!(sb.pending_keyframe_ids().collect::<Vec<_>>(), vec![7], "what was stored stays to be taken back");
    }

    /// A background that flows past very fast does not make poses that turn at 10 degrees a second
    /// look still.
    #[test]
    fn a_fast_background_does_not_make_turning_poses_look_still() {
        let mut sb = StillBackground::for_hybrid(200.0, 600.0);
        for k in 0..12u64 {
            // Six columns 90 px apart, moving two columns a sample and coming round.
            let points: Vec<(u64, Vec2)> = (0..30u64)
                .map(|i| {
                    let column = (i % 6 + 2 * k) % 6;
                    (100 + i, Vec2::new(700.0 + column as f32 * 90.0, 300.0 + (i / 6) as f32 * 90.0))
                })
                .collect();
            let verdict = sb.observe_sample(pop4_sample(k * 450, &points, 4.5 * k as f32));
            assert!(!matches!(verdict, Verdict::Alarm { .. }), "sample {k}: the poses turn");
        }
    }

    /// A handheld scanner turns over a still scene inside the depth range: every feature has a
    /// measured depth and moves exactly as the pose change predicts at that depth. The pose proof
    /// must keep it quiet.
    #[test]
    fn pose_verified_by_measured_depth_is_honest() {
        let base = grid(40, 20.0);
        let pic = Picture::Ir { intrinsics: intrinsics(), size: (640, 512) };
        let mut pixels: Vec<Vec2> = base.iter().map(|&(_, px)| px).collect();
        let ids: Vec<u64> = base.iter().map(|&(id, _)| id).collect();
        let mut samples = Vec::new();
        let mut prev_pose = identity();
        for k in 0..12u64 {
            let angle = (k as f32 * 2.0).to_radians();
            let pose = Transform::from_rotation_translation(glam::Quat::from_rotation_z(angle), Vec3::ZERO);
            if k > 0 {
                // Carry the previous pixels through the pose change at their measured depth:
                // where the same world points appear in this sample's picture.
                let relative = compose(&prev_pose.inverse(), &pose).inverse();
                pixels = pixels
                    .iter()
                    .map(|&px| pic.project(relative.transform_point3(pic.unproject(px, 400.0))).unwrap_or(px))
                    .collect();
            }
            let features: Vec<(u64, Vec2)> = ids.iter().cloned().zip(pixels.iter().cloned()).collect();
            samples.push(sample(k * 200, &features, pose, 400.0));
            prev_pose = pose;
        }
        let verdicts = run(samples);
        assert!(
            !verdicts.iter().any(|v| matches!(v, Verdict::Alarm { .. })),
            "a pose-verified motion must not alarm, got {verdicts:?}"
        );
    }
}

#[test]
fn a_platter_or_picture_proof_ends_the_weak_interval() {
    let mut sb = StillBackground::for_hybrid(200., 600.);
    sb.set_dim_print(true);
    let frame = SensorFrame::new(1, 100);
    sb.note_keyframe(1, 0, 100);
    sb.check_print(&frame, Transform::default(), Some(0), true);
    assert!(sb.hybrid.as_ref().unwrap().unplaced.is_some());
    sb.interrupt_print();
    assert!(sb.hybrid.as_ref().unwrap().unplaced.is_none());

    sb.note_keyframe(2, 1, 200);
    sb.check_print(&SensorFrame::new(2, 200), Transform::default(), Some(1), true);
    sb.note_keyframe(3, 2, 300);
    // The independent picture proof includes the key added for this frame.
    sb.hybrid.as_mut().unwrap().unproven.clear();
    sb.check_print(&SensorFrame::new(3, 300), Transform::default(), Some(2), true);
    assert!(sb.hybrid.as_ref().unwrap().unplaced.is_none());
}

#[test]
fn dim_notice_uses_the_trackers_faint_corners() {
    let mut sb = StillBackground::for_hybrid(200., 600.);
    let mut image = RgbImage { width: 384, height: 320, channels: 1, data: vec![10; 384*320] };
    for (i, p) in image.data.iter_mut().enumerate() {
        if i % 384 % 80 < 36 && i / 384 % 80 < 36 {
            *p = 15;
        }
    }
    assert!(StillBackground::features_of(&image, &sb.config).0.is_empty());
    sb.set_dim_print(true);
    let tracker = FeatureConfig { dim_print: true, ..Default::default() };
    let expected = StillBackground::features_of(&image, &tracker);
    assert!(!expected.0.is_empty());
    assert_eq!(StillBackground::features_of(&image, &sb.config), expected);
}
