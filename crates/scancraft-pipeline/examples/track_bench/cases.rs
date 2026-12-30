//! The benchmark's motions and cases, and how one case is run through the pass pipeline.
//!
//! A motion is rendered once, with depth, IR pair and colour, and shared by all cases on it. Every
//! case gets private copies of the frames with only the streams its mode uses.

// `colour_geometry` is set by tools/eval/track.sh on commits that have those options.
#![allow(unexpected_cfgs)]

use crate::metrics::{self, Anchor, Outcome, PassRun, Pose, Shape, Stored};
use crate::noise;
use glam::{DVec3, Quat, Vec3};
use scancraft_core::{DepthMap, IrImages, SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion, MockSway, MOCK_MARKERS};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_markers::{
    GlobalMarkerSession, MarkerMap, MarkerTracker, MarkerTrackerConfig, StoredMarkerMap,
};
use scancraft_pipeline::{
    pipeline_with, DepthSource, DepthTiming, FrameGeometry, GlobalMarkerStep, LaserPlanesChoice,
    MarkerDepthChoice, PassPipeline, PipelineOptions,
};
use scancraft_slam::{DenseMarkerFusion, Tracker, TrackerConfig, TrackingState};
use serde_json::{json, Value};
use std::time::Instant;

/// Time between two frames, ms (the simulator's own rate, 15 fps).
const PERIOD_MS: u64 = 66;
/// Background fusion is waited for this often: its queue has no limit, and dense marker passes
/// hand it every frame.
const FLUSH_EVERY: usize = 20;
/// After this many lost frames in a row, only every [`LOST_STRIDE`]-th frame is fed until the
/// tracker finds something. The search for a lost pose takes seconds per frame, so on a scanner
/// most frames would be left out there too (a slow consumer gets the newest frame); feeding all of
/// them made the few hopeless cases take longer than all others together.
pub const LOST_PATIENCE: usize = 30;
pub const LOST_STRIDE: usize = 5;
/// Clean frames that decide which surface a pass should cover.
const COVERAGE_VIEWS: usize = 24;

// ------------------------------------------------------------------------------------- motions

/// How the scanner and the object move in a pass, and which rendered frames show it.
#[derive(Clone, Debug)]
pub struct Motion {
    pub name: &'static str,
    /// Motions with the same group share their rendered frames.
    pub group: &'static str,
    pub kind: MotionKind,
    pub speed: Speed,
    /// What the frames are rendered with (never `Auto`: the simulator takes that for handheld).
    pub turntable: TurntableMode,
    pub mock: MockMotion,
    /// The simulator's frame index shown in each frame of the pass.
    pub sources: Vec<u64>,
    /// Largest regular turn between two frames, degrees.
    pub step_deg: f64,
    /// Frames (from 0) in which the scanner is covered.
    pub covered: std::ops::Range<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MotionKind {
    Handheld,
    /// Turntable, scanner on a tripod.
    Tripod,
    /// Turntable, scanner held.
    Held,
    Steps,
    Uneven,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Speed {
    Slow,
    Normal,
    Fast,
}

pub const MOTIONS: [&str; 16] = [
    // Those many cases wait for first (the marker map for `held` is captured on `table-normal`).
    "table-normal",
    "hand-normal",
    "held",
    "table-26",
    "held-13",
    "step-16",
    "hand-fast",
    "table-fast",
    "step",
    "uneven",
    "vase",
    "held-fast",
    "hand-slow",
    "table-slow",
    "knock",
    "covered",
];
/// Only for the comparison with `examples/turntable_markers.rs`.
pub const CHECK_MOTION: &str = "check-table-91";
/// A vase without flutes that fills the picture, as an operator frames a part: camera at 150 mm
/// (the framing of the colour + geometry stage's own scenes). Only in builds that have that stage.
#[cfg(colour_geometry)]
pub const CLOSE_MOTION: &str = "close";
/// Motions of cases in no set.
pub const EXTRA_MOTIONS: &[&str] = &[
    CHECK_MOTION,
    "return-same", "return-unseen", "return-opposite", "stall", "bracket",
    #[cfg(colour_geometry)]
    CLOSE_MOTION,
];

/// The frames of a 1 degree turntable motion an uneven turn shows: 0 to 4 degrees per frame with
/// two stops of ten frames.
fn uneven_sources(n: usize) -> Vec<u64> {
    let (mut at, mut carry) = (1u64, 0.0f64);
    (0..n)
        .map(|k| {
            let stopped = (62..72).contains(&k) || (131..141).contains(&k);
            if k > 0 && !stopped {
                let t = k as f64 * std::f64::consts::TAU;
                carry += (2.25 + 1.5 * (t / 47.0).sin() + 0.8 * (t / 13.0).sin()).clamp(0.0, 4.0);
                let stride = carry.floor().min(4.0);
                carry -= stride;
                at += stride as u64;
            }
            at
        })
        .collect()
}

pub fn motion(name: &str) -> Motion {
    let hand = |deg: f32| MockMotion {
        orbit_step_rad: deg.to_radians(),
        ..MockMotion::default()
    };
    let table = |deg: f32| MockMotion {
        turntable_step_rad: deg.to_radians(),
        ..MockMotion::default()
    };
    let sway = Some(MockSway::default());
    let wide_sway = Some(MockSway {
        yaw_deg: 30.0,
        elevation_deg: 10.0,
        distance_mm: 20.0,
        period_frames: 45.0,
    });
    use MotionKind::*;
    use Speed::*;
    const HAND: TurntableMode = TurntableMode::HandheldFreeform;
    const TABLE: TurntableMode = TurntableMode::TurntableContinuous;
    const STEP: TurntableMode = TurntableMode::TurntableStep;
    // (group, kind, speed, render mode, motion, frames, regular step)
    let (group, kind, speed, turntable, mock, frames, step_deg) = match name {
        "return-same" | "return-opposite" => ("hand-normal", Handheld, Normal, HAND, hand(1.5), 170, 1.5),
        "return-unseen" => ("unseen", Handheld, Normal, HAND, hand(1.5), 170, 1.5),
        "bracket" => ("bracket", Handheld, Normal, HAND, hand(1.5), 170, 1.5),
        "stall" => ("table-normal", Tripod, Normal, TABLE, table(2.0), 160, 2.0),
        "hand-slow" => ("hand-slow", Handheld, Slow, HAND, hand(0.69), 180, 0.69),
        "hand-normal" | "covered" => ("hand-normal", Handheld, Normal, HAND, hand(1.5), 261, 1.5),
        "knock" => (
            "hand-normal",
            Handheld,
            Normal,
            HAND,
            MockMotion {
                disturb_frames: Some((121, 128)),
                ..hand(1.5)
            },
            261,
            1.5,
        ),
        "hand-fast" => ("hand-fast", Handheld, Fast, HAND, hand(3.0), 140, 3.0),
        "table-slow" => ("table-slow", Tripod, Slow, TABLE, table(0.5), 180, 0.5),
        "table-normal" => ("table-normal", Tripod, Normal, TABLE, table(2.0), 196, 2.0),
        "table-fast" => ("table-fast", Tripod, Fast, TABLE, table(4.0), 105, 4.0),
        "held" => (
            "held",
            Held,
            Normal,
            TABLE,
            MockMotion { sway, ..table(2.0) },
            196,
            2.0,
        ),
        "held-fast" => (
            "held-fast",
            Held,
            Fast,
            TABLE,
            MockMotion {
                sway: wide_sway,
                ..table(2.0)
            },
            196,
            2.0,
        ),
        "step" => (
            "step",
            Steps,
            Slow,
            STEP,
            MockMotion {
                turn_every: 5,
                ..table(0.5)
            },
            240,
            2.5,
        ),
        "step-16" => (
            "step-16",
            Steps,
            Fast,
            STEP,
            MockMotion {
                turn_every: 8,
                ..table(2.0)
            },
            196,
            16.0,
        ),
        "uneven" => ("uneven", Uneven, Normal, TABLE, table(1.0), 196, 4.0),
        "vase" => (
            "vase",
            Tripod,
            Normal,
            TABLE,
            MockMotion {
                smooth_textured_vase: true,
                ..table(2.0)
            },
            196,
            2.0,
        ),
        "table-26" => (
            "table-26",
            Tripod,
            Normal,
            TABLE,
            MockMotion {
                table_markers: 26,
                ..table(2.0)
            },
            196,
            2.0,
        ),
        "held-13" => (
            "held-13",
            Held,
            Normal,
            TABLE,
            MockMotion {
                sway,
                table_markers: 13,
                ..table(2.0)
            },
            196,
            2.0,
        ),
        CHECK_MOTION => (CHECK_MOTION, Tripod, Normal, TABLE, table(2.0), 91, 2.0),
        #[cfg(colour_geometry)]
        CLOSE_MOTION => (
            CLOSE_MOTION,
            Tripod,
            Slow,
            TABLE,
            MockMotion {
                smooth_textured_vase: true,
                vase_offset_mm: metrics::CLOSE_VASE_AT.map(|v| v as f32),
                spin_cue_only_on_object: true,
                texture_cell_mm: 12.0,
                texture_contrast: 0.2,
                camera_distance_mm: Some(150.0),
                ..table(0.5)
            },
            240,
            0.5,
        ),
        other => panic!("no motion '{other}'"),
    };
    let sources = if name == "return-same" {
        (1..=frames as u64).map(|i| if i > 100 { i - 31 } else { i }).collect()
    } else if name == "return-opposite" {
        (1..=frames as u64).map(|i| if i > 100 { i + 89 } else { i }).collect()
    } else if name == "stall" {
        // 45 missing intervals of 66 ms. The platter moves during the stall.
        (1..=frames as u64).map(|i| if i > 100 { i + 45 } else { i }).collect()
    } else if name == "uneven" {
        uneven_sources(frames)
    } else {
        (1..=frames as u64).collect()
    };
    let name = MOTIONS
        .into_iter()
        .chain(EXTRA_MOTIONS.iter().copied())
        .find(|m| *m == name)
        .expect("listed above");
    let covered = if matches!(name, "covered" | "return-same" | "return-unseen" | "return-opposite" | "bracket") { 100..130 } else { 0..0 };
    Motion {
        name,
        group,
        kind,
        speed,
        turntable,
        mock,
        sources,
        step_deg,
        covered,
    }
}

impl Motion {
    fn render_config(&self) -> ScanConfig {
        ScanConfig {
            turntable_mode: self.turntable,
            tracking: TrackingMode::Marker,
            color_texture: true,
            ..ScanConfig::default()
        }
    }

    pub fn is_turntable(&self) -> bool {
        self.turntable.is_turntable()
    }

    pub fn shape(&self) -> Shape {
        if self.name == "bracket" {
            return Shape::Bracket;
        }
        #[cfg(colour_geometry)]
        if self.name == CLOSE_MOTION {
            return Shape::CloseVase;
        }
        if self.mock.smooth_textured_vase {
            Shape::SmoothVase
        } else {
            Shape::Desk
        }
    }

    /// The scan's depth window, mm.
    pub fn window(&self) -> (f32, f32) {
        #[cfg(colour_geometry)]
        if self.name == CLOSE_MOTION {
            // The usual far limit, scaled from the usual 330 mm; near enough not to cut the vase.
            return (80.0, 227.0);
        }
        if self.is_turntable() {
            (250.0, 500.0)
        } else {
            (150.0, 450.0)
        }
    }

    /// The exact pose of the simulator's frame `index`.
    fn truth_of(&self, index: u64) -> Transform {
        MockDevice::scan_truth(&self.render_config(), &self.mock, index)
    }

    /// The exact pose of every frame of the pass.
    pub fn truth(&self) -> Vec<Pose> {
        self.sources
            .iter()
            .map(|&i| {
                let mut p = Pose::of(&self.truth_of(i));
                // The second part is on a different bench, entirely outside the old map.
                if self.name == "return-unseen" && i > 130 {
                    p.t.x += 1000.;
                }
                p
            })
            .collect()
    }

    /// One thing to render per frame of the pass; frames that show the same are equal.
    fn views(&self) -> Vec<View> {
        let mut previous: Option<(Transform, u64)> = None;
        self.sources
            .iter()
            .map(|&index| {
                let truth = self.truth_of(index);
                // While a turntable turned in steps stands still, every frame is the same picture.
                let index = match previous {
                    Some((t, i)) if t == truth => i,
                    _ => index,
                };
                previous = Some((truth, index));
                let disturbed = self
                    .mock
                    .disturb_frames
                    .is_some_and(|(a, b)| (a..=b).contains(&index));
                View { index, disturbed }
            })
            .collect()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct View {
    index: u64,
    disturbed: bool,
}

/// The distinct frames of one group of motions.
pub struct Group {
    pub name: &'static str,
    /// What to render, and for each motion which of them its frames are.
    jobs: Vec<(Motion, u64)>,
    orders: Vec<(&'static str, Vec<usize>)>,
}

impl Group {
    pub fn new(name: &'static str, motions: &[Motion]) -> Self {
        let (mut jobs, mut orders, mut known) =
            (Vec::new(), Vec::new(), std::collections::HashMap::new());
        for m in motions.iter().filter(|m| m.group == name) {
            let order = m
                .views()
                .into_iter()
                .map(|v| {
                    *known.entry(v).or_insert_with(|| {
                        jobs.push((m.clone(), v.index));
                        jobs.len() - 1
                    })
                })
                .collect();
            orders.push((m.name, order));
        }
        Self { name, jobs, orders }
    }

    /// Number of distinct frames.
    pub fn len(&self) -> usize {
        self.jobs.len()
    }

    pub fn render(&self, job: usize) -> SensorFrame {
        let (m, index) = &self.jobs[job];
        let mut frame = MockDevice::scan_frame(&m.render_config(), &m.mock, *index);
        // The unseen return looks at a completely different part after the cover.
        if m.name == "bracket" || (m.name == "return-unseen" && *index > 130) {
            bracket(frame.depth.as_mut().unwrap(), m.truth_of(*index));
        }
        frame
    }

    pub fn order(&self, motion: &str) -> &[usize] {
        &self
            .orders
            .iter()
            .find(|o| o.0 == motion)
            .expect("a motion of this group")
            .1
    }
}

/// Feature-only depth scene. An asymmetric bracket with two unequal uprights
/// and a short rib. Intersect camera rays with the four boxes in world space.
fn bracket(depth: &mut DepthMap, pose: Transform) {
    let cam = depth.intrinsics.unwrap();
    let origin = pose.translation;
    for (i, sample) in depth.data.iter_mut().enumerate() {
        let u = (i % depth.width as usize) as f32;
        let v = (i / depth.width as usize) as f32;
        let ray = pose.rotation * Vec3::new((u - cam.cx) / cam.fx, 1., (cam.cy - v) / cam.fy);
        let mut z = f32::INFINITY;
        for (lo, hi) in metrics::BRACKET {
            let a = (Vec3::from_array(lo) - origin) / ray;
            let b = (Vec3::from_array(hi) - origin) / ray;
            let entry = a.min(b).max_element();
            if entry > 0. && entry <= a.max(b).min_element() {
                z = z.min(entry);
            }
        }
        *sample = if z.is_finite() { (z / depth.scale_mm).round() as u16 } else { 0 };
    }
}

/// A rendered motion.
pub struct Scene<'a> {
    pub motion: &'a Motion,
    /// The clean frame of each frame of the pass.
    pub frames: Vec<&'a SensorFrame>,
    pub truth: Vec<Pose>,
}

/// What the scores need to know about a motion.
pub struct SceneFacts {
    pub cells: Vec<DVec3>,
    pub floor: Value,
    pub hash: String,
}

impl<'a> Scene<'a> {
    pub fn new(motion: &'a Motion, frames: Vec<&'a SensorFrame>) -> Self {
        Self {
            motion,
            frames,
            truth: motion.truth(),
        }
    }

    /// The clean depth of frame `k` in the depth window, at its true pose; every `step`-th pixel.
    pub fn clean_points(&self, k: usize, step: usize) -> Vec<DVec3> {
        let Some((d, cam)) = self.frames[k]
            .depth
            .as_ref()
            .and_then(|d| Some((d, d.intrinsics?)))
        else {
            return Vec::new();
        };
        let (lo, hi) = self.motion.window();
        let mut out = Vec::new();
        for y in (0..d.height).step_by(step) {
            for x in (0..d.width).step_by(step) {
                let z = d.data[(y * d.width + x) as usize] as f64 * d.scale_mm as f64;
                if z < lo as f64 || z > hi as f64 {
                    continue;
                }
                let right = (x as f64 - cam.cx as f64) * z / cam.fx as f64;
                let down = (y as f64 - cam.cy as f64) * z / cam.fy as f64;
                out.push(self.truth[k].apply(DVec3::new(right, z, -down)));
            }
        }
        out
    }

    pub fn facts(&self) -> SceneFacts {
        let n = self.frames.len();
        let turntable = self.motion.is_turntable();
        let views: Vec<Vec<DVec3>> = (0..COVERAGE_VIEWS.min(n))
            .map(|i| i * n / COVERAGE_VIEWS.min(n))
            .filter(|k| !self.motion.covered.contains(k))
            .map(|k| self.clean_points(k, 2))
            .collect();
        let sample = [0, n / 2, n - 1];
        let mut on_shape: Vec<DVec3> = sample
            .iter()
            .flat_map(|&k| self.clean_points(k, 2))
            .collect();
        on_shape.retain(|p| !(turntable && metrics::is_scenery(*p)));
        SceneFacts {
            cells: metrics::coverage_cells(&views, turntable),
            floor: metrics::renderer_floor(self.motion.shape(), &on_shape),
            hash: self.hash(&sample),
        }
    }

    /// Identifies the rendered scene: a few clean frames, their true poses, and which frame shows
    /// which view.
    fn hash(&self, sample: &[usize]) -> String {
        let mut h = noise::mix(&[
            self.frames.len() as u64,
            self.motion.covered.start as u64,
            self.motion.covered.end as u64,
        ]);
        let mut bytes = |data: &[u8]| {
            for chunk in data.chunks(8) {
                let mut word = [0u8; 8];
                word[..chunk.len()].copy_from_slice(chunk);
                h = noise::mix(&[h, u64::from_le_bytes(word)]);
            }
        };
        for &k in sample {
            let f = self.frames[k];
            if let Some(d) = &f.depth {
                bytes(
                    &d.data
                        .iter()
                        .flat_map(|v| v.to_le_bytes())
                        .collect::<Vec<u8>>(),
                );
            }
            if let Some(ir) = &f.ir {
                bytes(&ir.left.data);
                bytes(ir.right.as_ref().map_or(&[], |r| &r.data));
            }
            if let Some(c) = &f.color {
                bytes(&c.image.data);
            }
        }
        for t in &self.truth {
            for v in t.q.to_array().into_iter().chain(t.t.to_array()) {
                bytes(&(v as f32).to_le_bytes());
            }
        }
        format!("{h:016x}")
    }
}

// ------------------------------------------------------------------------------------- cases

/// What tracks the pass.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Track {
    Feature,
    Color,
    /// Color on a turntable pass that is told it has no turntable plane. The colour + geometry
    /// options act on nothing else, and the simulator's plane is always found.
    ColorNoSupport,
    Marker,
    /// Marker with the waiting-frame path of a USB scanner (without its 16 ms lag, which the
    /// simulator does not have).
    MarkerUsb,
    /// Marker with the app's Auto motion setting.
    MarkerAuto,
    /// Global Marker with its own growing map.
    GlobalBuild,
    /// Global Marker on a stored map of the exact sticker positions.
    GlobalTrue,
    /// Global Marker on a stored map captured on this motion.
    GlobalCaptured(&'static str),
    /// Marker with points on two thin lines instead of dense depth. Not real laser lines.
    Standin,
}

impl Track {
    pub fn mode(self) -> TrackingMode {
        match self {
            Track::Feature => TrackingMode::Feature,
            Track::Color | Track::ColorNoSupport => TrackingMode::Color,
            Track::Marker | Track::MarkerUsb | Track::MarkerAuto | Track::Standin => {
                TrackingMode::Marker
            }
            Track::GlobalBuild | Track::GlobalTrue | Track::GlobalCaptured(_) => {
                TrackingMode::GlobalMarker
            }
        }
    }

    pub fn uses_markers(self) -> bool {
        matches!(
            self.mode(),
            TrackingMode::Marker | TrackingMode::GlobalMarker
        )
    }

    fn label(self) -> &'static str {
        match self {
            Track::Feature => "feature",
            Track::Color => "color",
            Track::ColorNoSupport => "color-nosupport",
            Track::Marker => "marker",
            Track::MarkerUsb => "marker-usb",
            Track::MarkerAuto => "marker-auto",
            Track::GlobalBuild => "global-build",
            Track::GlobalTrue => "global-true",
            Track::GlobalCaptured(_) => "global-captured",
            Track::Standin => "standin",
        }
    }
}

#[derive(Clone, Debug)]
pub struct Case {
    pub name: String,
    pub track: Track,
    pub motion: &'static str,
    pub noisy: bool,
    pub quick: bool,
}

/// The cases of the quick set.
const QUICK: [&str; 10] = [
    "feature-hand-normal",
    "feature-covered",
    "feature-step",
    "marker-hand-normal",
    "marker-table-normal",
    "marker-held-13",
    "marker-usb-table-normal",
    "global-captured-held",
    "color-table-normal",
    "color-hand-normal",
];

pub const CHECK_CASE: &str = "check-marker-table-91";

/// Every case of the full set.
pub fn all_cases() -> Vec<Case> {
    let mut cases = Vec::new();
    let mut add = |track: Track, motion: &'static str, noisy: bool| {
        let name = format!(
            "{}-{motion}{}",
            track.label(),
            if noisy { "" } else { "-clean" }
        );
        let quick = QUICK.contains(&name.as_str());
        cases.push(Case {
            name,
            track,
            motion,
            noisy,
            quick,
        });
    };
    for m in [
        "hand-slow",
        "hand-normal",
        "hand-fast",
        "table-slow",
        "table-normal",
        "table-fast",
        "held",
        "held-fast",
        "step",
        "uneven",
        "knock",
        "covered",
    ] {
        add(Track::Feature, m, true);
    }
    for m in [
        "hand-normal",
        "hand-fast",
        "table-normal",
        "table-fast",
        "held-13",
        "table-26",
        "step-16",
    ] {
        add(Track::Marker, m, true);
    }
    add(Track::MarkerUsb, "table-normal", true);
    add(Track::MarkerAuto, "table-26", true);
    add(Track::GlobalBuild, "table-normal", true);
    add(Track::GlobalTrue, "table-normal", true);
    add(Track::GlobalCaptured("table-normal"), "table-normal", true);
    // The same turntable, so the same map.
    add(Track::GlobalCaptured("table-normal"), "held", true);
    add(Track::GlobalCaptured("hand-normal"), "hand-normal", true);
    for m in [
        "hand-normal",
        "table-normal",
        "table-fast",
        "held",
        "step",
        "uneven",
        "vase",
        "table-26",
    ] {
        add(Track::Color, m, true);
    }
    add(Track::Standin, "hand-normal", true);
    for (track, m) in [
        (Track::Feature, "hand-normal"),
        (Track::Feature, "table-normal"),
        (Track::Marker, "hand-normal"),
        (Track::Color, "table-normal"),
    ] {
        add(track, m, false);
    }
    cases
}

/// Cases in no set, only reachable by name: the one that repeats a row of
/// `examples/turntable_markers.rs`, and those the colour + geometry options act on.
pub fn extra_cases() -> Vec<Case> {
    let mut cases = vec![Case {
        name: CHECK_CASE.into(),
        track: Track::Marker,
        motion: CHECK_MOTION,
        noisy: false,
        quick: false,
    }];
    for motion in ["return-same", "return-unseen", "return-opposite", "stall", "bracket"] {
        cases.push(Case {
            name: format!("feature-{motion}"),
            track: Track::Feature,
            motion,
            noisy: true,
            quick: false,
        });
    }
    let nosupport = [
        "table-normal",
        "vase",
        #[cfg(colour_geometry)]
        CLOSE_MOTION,
    ];
    for motion in nosupport {
        cases.push(Case {
            name: format!("color-nosupport-{motion}"),
            track: Track::ColorNoSupport,
            motion,
            noisy: true,
            quick: false,
        });
    }
    cases
}

/// Deliberately worse settings, to prove that the benchmark notices them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    VisibilityOff,
    LooseRelock,
    FirstSighting,
    CoarseFit,
    /// True markers enter the map far too late.
    LateMarkers,
    /// The turntable plane is never found, so the pass has no crop and keeps the room.
    NoPlane,
    /// No fault: the marker tracker is replaced as for `FirstSighting`, with the default setting.
    /// Must change nothing.
    SightingsControl,
}

impl Fault {
    pub const ALL: [(&'static str, Fault); 7] = [
        ("visibility-off", Fault::VisibilityOff),
        ("loose-relock", Fault::LooseRelock),
        ("first-sighting", Fault::FirstSighting),
        ("coarse-fit", Fault::CoarseFit),
        ("late-markers", Fault::LateMarkers),
        ("no-plane", Fault::NoPlane),
        ("sightings-control", Fault::SightingsControl),
    ];

    pub fn parse(name: &str) -> Result<Self, String> {
        let names = Self::ALL.map(|f| f.0).join(", ");
        Self::ALL
            .iter()
            .find(|f| f.0 == name)
            .map(|f| f.1)
            .ok_or_else(|| format!("unknown fault '{name}' (known: {names})"))
    }
}

/// What applies to every case of a run.
#[derive(Clone, Debug, Default)]
pub struct RunSettings {
    pub seed: u64,
    pub fault: Option<Fault>,
    /// Options of the colour + geometry fit, where the build has them.
    pub tune: Option<String>,
}

/// Checks a `--tune` text without running anything.
pub fn check_tune(spec: &str) -> Result<(), String> {
    apply_tune(&mut PipelineOptions::default(), spec)
}

/// `track.sh` sets `colour_geometry` when the pipeline has the option.
#[allow(unused_variables)]
fn apply_tune(options: &mut PipelineOptions, spec: &str) -> Result<(), String> {
    #[cfg(colour_geometry)]
    {
        options.colour_geometry = scancraft_pipeline::ColourGeometryOptions::parse(spec)?;
        Ok(())
    }
    #[cfg(not(colour_geometry))]
    Err(
        "this build has no colour + geometry options (--tune); build it with tools/eval/track.sh"
            .into(),
    )
}

/// Tells the pipeline there is no turntable plane (an option as old as the colour + geometry ones).
#[allow(unused_variables)]
fn force_no_support(options: &mut PipelineOptions) -> Result<(), String> {
    #[cfg(colour_geometry)]
    {
        options.turntable.force_no_support = true;
        Ok(())
    }
    #[cfg(not(colour_geometry))]
    Err(
        "this build cannot switch the turntable plane off; build it with tools/eval/track.sh"
            .into(),
    )
}

/// A marker map captured on a motion.
pub struct CapturedMap {
    pub map: MarkerMap,
    pub usable: bool,
    pub doubtful: bool,
    /// object <- map, or why the map cannot be judged.
    pub anchor: Result<Pose, String>,
}

/// The settings a case's pipeline is built from.
struct Setup {
    config: ScanConfig,
    options: PipelineOptions,
    tracker: TrackerConfig,
}

fn setup(
    case: &Case,
    motion: &Motion,
    map: Option<MarkerMap>,
    run: &RunSettings,
) -> Result<Setup, String> {
    let check = case.name == CHECK_CASE;
    let config = ScanConfig {
        light: if case.track == Track::Standin {
            LightSource::CrossLines
        } else {
            LightSource::FullFieldHd
        },
        tracking: case.track.mode(),
        turntable_mode: if case.track == Track::MarkerAuto {
            TurntableMode::Auto
        } else {
            motion.turntable
        },
        color_texture: false,
        ..ScanConfig::default()
    };
    // As the app makes it for a scanner without a working IMU (`new_tracker`, worker.rs).
    let mut tracker = TrackerConfig {
        fusion_voxel_mm: config.accuracy.point_pitch_mm(),
        imu_to_sensor: None,
        ..TrackerConfig::default()
    };
    if check {
        tracker.fusion_voxel_mm = 1.0;
        tracker.imu_to_sensor = Some(Quat::IDENTITY);
    }
    // No stored laser planes: nothing may be read from the home folder.
    let mut options = PipelineOptions {
        laser: LaserPlanesChoice::Online,
        ..PipelineOptions::default()
    };
    // The rules a new pass runs with today (the app's defaults for a new capture).
    options.turntable_region_full_depth = scancraft_pipeline::turntable_region_full_depth_default(&config);
    if let Some(map) = map {
        options.global_markers = GlobalMarkerStep::Track(map);
    }
    if case.track == Track::ColorNoSupport {
        force_no_support(&mut options)?;
    }
    let timing = (case.track == Track::MarkerUsb).then(|| DepthTiming {
        offset_ms: 0.0,
        ..DepthTiming::pop4_usb()
    });
    if timing.is_some() {
        options.marker_depth = MarkerDepthChoice::Custom {
            timing: timing.clone(),
            fusion: Some(DenseMarkerFusion::default()),
        };
    }
    match run.fault {
        Some(Fault::VisibilityOff) => {
            tracker.max_visibility_conflict = 1.0;
            tracker.relocalize_max_visibility_conflict = 1.0;
            // Dense marker passes have a gate of their own.
            if case.track.uses_markers() && case.track != Track::Standin {
                options.marker_depth = MarkerDepthChoice::Custom {
                    timing,
                    fusion: Some(DenseMarkerFusion {
                        max_conflict: 1.0,
                        ..Default::default()
                    }),
                };
            }
        }
        Some(Fault::LooseRelock) => {
            // A re-located pose must pass the ordinary limits too, so those are loosened as well.
            tracker.min_inlier_ratio = 0.1;
            tracker.relocalize_min_inlier_ratio = 0.1;
            tracker.max_visibility_conflict = 1.0;
            tracker.relocalize_max_visibility_conflict = 1.0;
            tracker.max_rmse_mm = 3.0;
        }
        Some(Fault::CoarseFit) => tracker.gates_mm = vec![30.0],
        Some(Fault::NoPlane) => force_no_support(&mut options)?,
        Some(Fault::FirstSighting | Fault::LateMarkers | Fault::SightingsControl) | None => {}
    }
    if let Some(spec) = &run.tune {
        apply_tune(&mut options, spec)?;
    }
    Ok(Setup {
        config,
        options,
        tracker,
    })
}

/// Stand-in for laser lines (after `examples/turntable_markers.rs`): the depth image's points on a
/// cross of two thin diagonals. Sparse and placed by the pose alone, as laser frames are.
struct CrossStandIn {
    window: (f32, f32),
}

impl DepthSource for CrossStandIn {
    fn name(&self) -> &'static str {
        "cross stand-in"
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let d = frame.depth.as_ref()?;
        let (w, h) = (d.width as i64, d.height as i64);
        let mut data = vec![0u16; d.data.len()];
        for y in 0..h {
            for x in 0..w {
                let (a, b) = (x - y * w / h, x - (w - y * w / h));
                if (a.abs() < 2 || b.abs() < 2) && (x + y) % 3 == 0 {
                    data[(y * w + x) as usize] = d.data[(y * w + x) as usize];
                }
            }
        }
        let mut lines = DepthMap::new(d.width, d.height, d.scale_mm, data);
        lines.intrinsics = d.intrinsics;
        Some(FrameGeometry {
            cloud: lines.to_point_cloud(self.window.0, self.window.1),
            depth: None,
            depth_cropped: false,
        })
    }

    fn pose_led(&self) -> bool {
        true
    }
}

fn build_pipeline(
    case: &Case,
    motion: &Motion,
    setup: &Setup,
    fault: Option<Fault>,
) -> Result<PassPipeline, String> {
    let window = motion.window();
    let mut pipeline = pipeline_with(&setup.config, window.0, window.1, &setup.options)?;
    if case.track == Track::Standin {
        pipeline.depth = Box::new(CrossStandIn { window });
    }
    let sightings = match fault {
        Some(Fault::FirstSighting) => Some(1),
        Some(Fault::LateMarkers) => Some(60),
        Some(Fault::SightingsControl) => Some(MarkerTrackerConfig::default().new_marker_sightings),
        _ => None,
    };
    if let Some(new_marker_sightings) = sightings {
        // (These light sources use the default marker settings.)
        let config = MarkerTrackerConfig {
            new_marker_sightings,
            ..Default::default()
        };
        let marker = match case.track {
            Track::Marker | Track::MarkerUsb | Track::MarkerAuto | Track::Standin => {
                Some(MarkerTracker::new(config))
            }
            Track::GlobalBuild => Some(GlobalMarkerSession::phase1(config)),
            _ => None,
        };
        if let Some(mut marker) = marker {
            if setup.config.turntable_mode.is_turntable() {
                marker.enable_turntable_split();
            }
            pipeline.pose = Some(Box::new(marker));
        }
    }
    Ok(pipeline)
}

/// The frames of `scene` as one case's scanner delivers them.
struct Feed<'a> {
    scene: &'a Scene<'a>,
    noise_seed: Option<u64>,
    dropped: Vec<bool>,
    pair: bool,
    colour: bool,
    imu: bool,
}

impl<'a> Feed<'a> {
    fn new(scene: &'a Scene<'a>, track: Track, noise_seed: Option<u64>, imu: bool) -> Self {
        let n = scene.frames.len();
        let dropped = noise_seed.map_or_else(|| vec![false; n], |s| noise::dropped_frames(s, n));
        Self {
            scene,
            noise_seed,
            dropped,
            pair: track.uses_markers(),
            colour: track.mode() == TrackingMode::Color,
            imu,
        }
    }

    /// Frame `k`, or `None` if it never arrives.
    fn frame(&self, k: usize) -> Option<SensorFrame> {
        if self.dropped[k] {
            return None;
        }
        let clean = self.scene.frames[k];
        let at = k as u64 + 1;
        let at = if self.scene.motion.name == "stall" && k >= 100 { at + 45 } else { at };
        let mut frame = SensorFrame::new(k as u64 + 1, at * PERIOD_MS);
        frame.depth = clean.depth.clone();
        frame.ir = clean.ir.as_ref().map(|ir| IrImages {
            left: ir.left.clone(),
            right: ir.right.as_ref().filter(|_| self.pair).cloned(),
            rectified: ir.rectified,
            rig: ir.rig.clone(),
        });
        frame.color = clean.color.as_ref().filter(|_| self.colour).cloned();
        if let Some(c) = frame.color.as_mut() {
            c.timestamp_ms = frame.timestamp_ms;
        }
        frame.imu = clean.imu.filter(|_| self.imu);
        if let Some(imu) = frame.imu.as_mut() {
            imu.timestamp_ms = frame.timestamp_ms;
        }
        if self.scene.motion.covered.contains(&k) {
            noise::blank(&mut frame);
        }
        if let Some(seed) = self.noise_seed {
            noise::apply(&mut frame, seed, k as u64);
        }
        Some(frame)
    }
}

/// Captures a marker map on `scene`, as Global Marker step 1 does.
pub fn capture_map(scene: &Scene, noisy: bool, run: &RunSettings) -> Result<CapturedMap, String> {
    let motion = scene.motion;
    let config = ScanConfig {
        tracking: TrackingMode::GlobalMarker,
        turntable_mode: motion.turntable,
        color_texture: false,
        ..ScanConfig::default()
    };
    let options = PipelineOptions {
        global_markers: GlobalMarkerStep::CaptureMap,
        turntable_region_full_depth: scancraft_pipeline::turntable_region_full_depth_default(&config),
        ..PipelineOptions::default()
    };
    let window = motion.window();
    let mut pipeline = pipeline_with(&config, window.0, window.1, &options)?;
    let mut tracker = Tracker::with_config(TrackerConfig {
        fusion_voxel_mm: config.accuracy.point_pitch_mm(),
        imu_to_sensor: None,
        ..TrackerConfig::default()
    });
    let (map, observations) = pipeline
        .marker_handles()
        .ok_or("the capture has no marker tracker")?;
    // Another noise than that of the pass that tracks on the map.
    let seed = noisy.then(|| noise::seed_for(noise::mix(&[run.seed, 0xCA97]), motion.name));
    let feed = Feed::new(scene, Track::GlobalBuild, seed, false);
    let mut guess = None;
    for k in 0..scene.frames.len() {
        let Some(frame) = feed.frame(k) else { continue };
        if let Some(s) = pipeline.markers_only(&frame, &mut tracker) {
            if s.state == TrackingState::Tracking && guess.is_none() {
                // The map's frame is the sensor frame of the first frame (its pose is the identity).
                guess = Some(scene.truth[k].then(&Pose::of(&s.current_pose).inverse()));
            }
        }
    }
    let (stored, report) = StoredMarkerMap::captured("benchmark", &map, &observations);
    let anchor = match guess {
        Some(guess) => metrics::map_anchor(&stored.map.positions(), &guess),
        None => Err("no frame of the map capture was tracked".into()),
    };
    Ok(CapturedMap {
        usable: stored.usable(),
        doubtful: StoredMarkerMap::doubtful(&report, stored.len()),
        map: stored.map,
        anchor,
    })
}

/// The exact stickers as a stored map, in the object's frame.
fn true_map() -> MarkerMap {
    let mut map = MarkerMap::new();
    for m in MOCK_MARKERS {
        map.add(Vec3::new(m[0], m[1], 0.0), 6.0);
    }
    map
}

/// A finished case: its result for the file, and one line per frame.
pub struct CaseResult {
    pub json: Value,
    pub trace: String,
}

/// Runs one case. `map`: the captured map of a [`Track::GlobalCaptured`] case.
pub fn run_case(
    case: &Case,
    scene: &Scene,
    facts: &SceneFacts,
    map: Option<&CapturedMap>,
    run: &RunSettings,
) -> CaseResult {
    run_case_with(case, scene, facts, map, run, &mut |_, _| Ok(()))
}

/// [`run_case`], and hands the finished pass with its tracker to `finished` (its error is the
/// case's result).
pub fn run_case_with(
    case: &Case,
    scene: &Scene,
    facts: &SceneFacts,
    map: Option<&CapturedMap>,
    run: &RunSettings,
    finished: &mut dyn FnMut(&PassRun, &Tracker) -> Result<(), String>,
) -> CaseResult {
    let mut settings = json!({});
    // A crash in the pipeline is this case's result, not the end of the benchmark.
    let outcome: Result<PassRun, String> = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let (pass, tracker) = track_pass(case, scene, &facts.cells, map, run, &mut settings)?;
        finished(&pass, &tracker)?;
        Ok(pass)
    }))
    .unwrap_or_else(|_| Err("the pass panicked".into()));
    let (metrics, error, trace) = match outcome {
        Ok(pass) => (metrics::score(&pass), None, metrics::trace(&pass)),
        Err(e) => (json!({}), Some(e), String::new()),
    };
    CaseResult {
        json: json!({
            "name": case.name,
            "tracking": case.track.mode().label(),
            "variant": case.track.label(),
            "motion": case.motion,
            "noise": case.noisy,
            "map_usable": map.map(|m| m.usable),
            "map_doubtful": map.map(|m| m.doubtful),
            "settings": settings,
            "metrics": metrics,
            "error": error,
        }),
        trace,
    }
}

/// Runs the frames of a case through its pipeline; `settings` gets what it was built with.
pub fn run_pass<'a>(
    case: &Case,
    scene: &'a Scene,
    cells: &'a [DVec3],
    map: Option<&CapturedMap>,
    run: &RunSettings,
    settings: &mut Value,
) -> Result<PassRun<'a>, String> {
    track_pass(case, scene, cells, map, run, settings).map(|(pass, _)| pass)
}

/// [`run_pass`] that also hands out the finished tracker.
pub fn track_pass<'a>(
    case: &Case,
    scene: &'a Scene,
    cells: &'a [DVec3],
    map: Option<&CapturedMap>,
    run: &RunSettings,
    settings: &mut Value,
) -> Result<(PassRun<'a>, Tracker), String> {
    let motion = scene.motion;
    let (stored_map, anchor) = match (case.track, map) {
        (Track::GlobalTrue, _) => (Some(true_map()), Anchor::Known(Pose::IDENTITY)),
        (Track::GlobalCaptured(_), Some(m)) => {
            (Some(m.map.clone()), Anchor::Known(m.anchor.clone()?))
        }
        (Track::GlobalCaptured(_), None) => return Err("no captured marker map".into()),
        _ => (None, Anchor::FirstPose),
    };
    let setup = setup(case, motion, stored_map, run)?;
    *settings = describe(&setup, motion);
    let mut pipeline = build_pipeline(case, motion, &setup, run.fault)?;
    let mut tracker = Tracker::with_config(setup.tracker.clone());
    tracker.report_fusion_frames(true);

    let seed = case.noisy.then(|| noise::seed_for(run.seed, motion.name));
    let feed = Feed::new(
        scene,
        case.track,
        seed,
        setup.tracker.imu_to_sensor.is_some(),
    );
    let n = scene.frames.len();
    let mut outcomes = vec![Outcome::Dropped; n];
    let mut times_ms = Vec::with_capacity(n);
    let mut diagnostics = vec![String::new(); n];
    // Use only with --jobs 1. Profiling counters are process-wide.
    let profile = std::env::var_os("TRACK_BENCH_PROFILE").is_some();
    if profile {
        scancraft_core::prof::set_enabled(true);
        scancraft_core::prof::take_report();
    }
    let mut fusion_wait_ms = 0.0;
    let mut wait_for_fusion = |tracker: &Tracker| {
        let start = Instant::now();
        tracker.flush();
        fusion_wait_ms += start.elapsed().as_secs_f64() * 1000.0;
    };
    // Lost frames in a row, and how many frames to leave out before the next one.
    let (mut lost_run, mut leave_out) = (0usize, 0usize);
    for k in 0..n {
        if leave_out > 0 && !feed.dropped[k] && !motion.covered.contains(&k) {
            leave_out -= 1;
            outcomes[k] = Outcome::LeftOut;
            continue;
        }
        let Some(frame) = feed.frame(k) else { continue };
        let volume_before = pipeline.selects_volume();
        let start = Instant::now();
        let status = pipeline.process(&frame, &mut tracker);
        times_ms.push((k, start.elapsed().as_secs_f64() * 1000.0));
        if profile {
            for (name, calls, ms) in scancraft_core::prof::take_report() {
                if matches!(name, "slam.register" | "slam.gap") {
                    eprintln!("profile {} {} {name} {calls} {ms:.4}", case.name, k + 1);
                }
            }
        }
        if let Some(s) = &status {
            diagnostics[k] = format!("{},{:.4},{:.4},{}", s.inliers, s.rmse_mm, s.visibility_conflict,
                tracker.last_fit().loss_reason.unwrap_or_default());
        }
        outcomes[k] = match status {
            _ if motion.covered.contains(&k) => Outcome::Blanked,
            None => Outcome::Skipped,
            Some(s) => match s.state {
                TrackingState::Idle => Outcome::Idle,
                TrackingState::Lost => Outcome::Lost,
                TrackingState::Tracking | TrackingState::Slow => {
                    Outcome::Tracked(Pose::of(&s.current_pose))
                }
            },
        };
        match outcomes[k] {
            Outcome::Lost => lost_run += 1,
            Outcome::Tracked(_) => lost_run = 0,
            _ => {}
        }
        // (A re-located pose has to be confirmed by the very next frame.)
        if lost_run >= LOST_PATIENCE && !tracker.has_unconfirmed() && !tracker.has_pending_return() {
            leave_out = LOST_STRIDE - 1;
        }
        if !volume_before && pipeline.selects_volume() {
            // Auto motion found a turntable: the capture so far is gone, a new world starts.
            for o in outcomes[..=k]
                .iter_mut()
                .filter(|o| !matches!(o, Outcome::Dropped | Outcome::Blanked))
            {
                *o = Outcome::RolledBack;
            }
            times_ms.clear();
        }
        if (k + 1) % FLUSH_EVERY == 0 {
            wait_for_fusion(&tracker);
        }
    }
    pipeline.flush_deferred(&mut tracker);
    pipeline.finish();
    wait_for_fusion(&tracker);

    let pass = PassRun {
        outcomes,
        truth: &scene.truth,
        step_deg: motion.step_deg,
        anchor,
        stored: stored_frames(&tracker)?,
        points: tracker
            .fused_points()
            .iter()
            .map(|p| Vec3::from(p.position))
            .collect(),
        map: pipeline
            .marker_handles()
            .map(|(m, _)| m.lock().unwrap_or_else(|e| e.into_inner()).positions()),
        turntable: motion.is_turntable(),
        shape: motion.shape(),
        cells,
        times_ms,
        diagnostics,
        fusion_wait_ms,
    };
    Ok((pass, tracker))
}

/// The kept stored frames with the frame each was measured in, as the tracker itself reports it (a
/// frame that waited for its pose is stored while a later one is processed).
fn stored_frames(tracker: &Tracker) -> Result<Vec<Stored>, String> {
    let sources = tracker.take_frame_fusion();
    let stored = tracker.keyframes();
    if sources.len() != stored.len() {
        return Err(format!(
            "{} stored frames but {} reported by the fusion",
            stored.len(),
            sources.len()
        ));
    }
    Ok(stored
        .iter()
        .zip(&sources)
        .filter(|(k, _)| !k.discarded)
        .map(|(k, (index, _))| Stored {
            frame: *index as usize - 1,
            pose: Pose::of(&k.pose),
            points: k.point_count(),
        })
        .collect())
}

/// The case's settings for the result file.
fn describe(setup: &Setup, motion: &Motion) -> Value {
    let (step, map) = match &setup.options.global_markers {
        GlobalMarkerStep::Track(map) => ("track", Some(map.len())),
        GlobalMarkerStep::Build => ("build", None),
        GlobalMarkerStep::CaptureMap => ("capture", None),
    };
    // The marker map itself would fill pages.
    let options = PipelineOptions {
        global_markers: GlobalMarkerStep::Build,
        ..setup.options.clone()
    };
    json!({
        "light": setup.config.light.label(),
        "turntable_mode": setup.config.turntable_mode.label(),
        "window_mm": [motion.window().0, motion.window().1],
        "frames": motion.sources.len(),
        "point_pitch_mm": setup.tracker.fusion_voxel_mm,
        "imu": setup.tracker.imu_to_sensor.is_some(),
        "global_marker_step": step,
        "stored_map_markers": map,
        "gates_mm": setup.tracker.gates_mm,
        "min_inlier_ratio": setup.tracker.min_inlier_ratio,
        "max_rmse_mm": setup.tracker.max_rmse_mm,
        "max_visibility_conflict": setup.tracker.max_visibility_conflict,
        "pipeline_options": format!("{options:?}"),
    })
}
