//! Offline reproduction of the USB "Cross Lines + Color" runs of 2026-12-04 (static scene):
//! run A (colour on few depth frames) tracked 198 of 200 frames, run B (colour on every depth
//! frame) tracked 0 of 300. This feeds a static synthetic scene through the Cross Lines + Color
//! pipeline twice: colour on every 7th frame (A) and on every frame (B).
//!
//! Scene (scanner frame = world frame, scanner at the origin, +Y forward, +Z up): a box face at
//! y = 300 mm (100 x 80 mm) in front of a wall at y = 380 mm.
//! - `frame.dots`: a rectified 640x512 pair with the POP 4 red rig's principal-point offset
//!   (+305 px), lit by a projected speckle pattern, so `DotsDepth` (host stereo) finds depth.
//! - `frame.color`: a calibrated colour camera 30 mm to the right, the surfaces textured with
//!   value noise (corners for the ORB features).
//! - The outer depth source (laser lines) is replaced by [`LinePoints`]: ~120 points on a
//!   horizontal and a vertical line of the true scene, like one cross-line frame. The laser
//!   triangulation needs the blue rig's raw images and a plane calibration, which a synthetic
//!   test cannot provide cheaply; the outer tracker only needs a sparse cloud to place.
//!
//! Run (release: host stereo and features are slow in debug):
//! `cargo test -p scancraft-pipeline --release dots_color_repro -- --ignored --nocapture`

use super::*;
use crate::color::ColorPoseEstimator;
use crate::{pipeline_with, LaserPlanesChoice, PipelineOptions};
use glam::{Mat3, Vec3};
use scancraft_color::ColorTrackStats;
use scancraft_slam::TrackingStatus;
use scancraft_core::{ColorCamera, ColorFrame, IrImages, PinholeIntrinsics, Point3D, PointCloud, RgbImage, StereoRig};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use std::sync::{Arc, Mutex};

const W: u32 = 640;
const H: u32 = 512;
const FRONT_Y: f32 = 300.0;
const WALL_Y: f32 = 380.0;
const BOX_HALF_X: f32 = 50.0;
const BOX_HALF_Z: f32 = 40.0;
/// Range `mode_check` passes to `pipeline_for` (the dots get 200..600 of it).
const RANGE: (f32, f32) = (150.0, 600.0);
const FRAMES: u64 = 30;
const PERIOD_MS: u64 = 50;

#[derive(Clone, Copy, PartialEq)]
enum Face {
    Front,
    Wall,
}

fn trace(o: Vec3, d: Vec3) -> Option<(Vec3, Face)> {
    if d.y <= 1e-6 {
        return None;
    }
    let t = (FRONT_Y - o.y) / d.y;
    let p = o + d * t;
    if t > 0.0 && p.x.abs() <= BOX_HALF_X && p.z.abs() <= BOX_HALF_Z {
        return Some((p, Face::Front));
    }
    let t = (WALL_Y - o.y) / d.y;
    let p = o + d * t;
    (t > 0.0 && p.x.abs() < 400.0 && p.z.abs() < 350.0).then_some((p, Face::Wall))
}

fn hash(i: i64, j: i64, seed: u64) -> u64 {
    let mut x = (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (j as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ seed.wrapping_mul(0x1656_67B1_9E37_79F9);
    x ^= x >> 31;
    x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x ^= x >> 29;
    x = x.wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 32)
}

fn unit(h: u64) -> f32 {
    (h & 0xFFFF) as f32 / 65535.0
}

/// Smooth value noise, 0..1.
fn value_noise(x: f32, y: f32, cell: f32, seed: u64) -> f32 {
    let (fx, fy) = (x / cell, y / cell);
    let (i, j) = (fx.floor() as i64, fy.floor() as i64);
    let (tx, ty) = (fx - fx.floor(), fy - fy.floor());
    let s = |t: f32| t * t * (3.0 - 2.0 * t);
    let (sx, sy) = (s(tx), s(ty));
    let v00 = unit(hash(i, j, seed));
    let v10 = unit(hash(i + 1, j, seed));
    let v01 = unit(hash(i, j + 1, seed));
    let v11 = unit(hash(i + 1, j + 1, seed));
    let a = v00 + (v10 - v00) * sx;
    let b = v01 + (v11 - v01) * sx;
    a + (b - a) * sy
}

/// Colour texture (grey level, tint) of a surface point.
fn albedo(p: Vec3, face: Face) -> [f32; 3] {
    let seed = if face == Face::Front { 11 } else { 23 };
    let n = 0.5 * value_noise(p.x, p.z, 6.0, seed) + 0.3 * value_noise(p.x, p.z, 3.0, seed + 1) + 0.2 * value_noise(p.x, p.z, 1.5, seed + 2);
    let g = ((n - 0.5) * 2.6 + 0.5).clamp(0.0, 1.0) * 220.0 + 20.0;
    match face {
        Face::Front => [g, g * 0.85, g * 0.7],
        Face::Wall => [g * 0.8, g * 0.9, g],
    }
}

/// IR brightness of a surface point lit by the dot projector at `PROJECTOR`.
const PROJECTOR: Vec3 = Vec3::new(25.0, 0.0, 0.0);
fn speckle(p: Vec3) -> f32 {
    let r = p - PROJECTOR;
    let (a, b) = (r.x / r.y, r.z / r.y);
    const CELL: f32 = 0.0055;
    const SIGMA: f32 = 0.0011;
    let (ci, cj) = ((a / CELL).floor() as i64, (b / CELL).floor() as i64);
    let mut v = 25.0;
    for di in -1..=1 {
        for dj in -1..=1 {
            let h = hash(ci + di, cj + dj, 77);
            if h % 100 >= 60 {
                continue;
            }
            let ca = ((ci + di) as f32 + 0.15 + 0.7 * unit(h >> 16)) * CELL;
            let cb = ((cj + dj) as f32 + 0.15 + 0.7 * unit(h >> 32)) * CELL;
            let d2 = (a - ca).powi(2) + (b - cb).powi(2);
            v += (150.0 + 80.0 * unit(h >> 48)) * (-d2 / (2.0 * SIGMA * SIGMA)).exp();
        }
    }
    v
}

fn red_rig() -> StereoRig {
    StereoRig {
        width: W,
        height: H,
        intrinsics: PinholeIntrinsics { fx: 560.0, fy: 560.0, cx: 319.5, cy: 255.5 },
        baseline_mm: 55.0,
        disparity_offset_px: 305.0,
        calibration_set: "red".into(),
        rectification: None,
    }
}

/// One rectified IR image of the dot pair: camera at `origin`, principal point `cx_offset` right.
fn render_ir(rig: &StereoRig, origin: Vec3, cx_offset: f32) -> RgbImage {
    let k = rig.intrinsics;
    let mut data = vec![0u8; (rig.width * rig.height) as usize];
    for v in 0..rig.height {
        for u in 0..rig.width {
            let mut sum = 0.0;
            for (su, sv) in [(-0.25, -0.25), (0.25, -0.25), (-0.25, 0.25), (0.25, 0.25)] {
                let dx = (u as f32 + su - k.cx - cx_offset) / k.fx;
                let dz = -(v as f32 + sv - k.cy) / k.fy;
                sum += trace(origin, Vec3::new(dx, 1.0, dz)).map_or(10.0, |(p, _)| speckle(p));
            }
            data[(v * rig.width + u) as usize] = (sum / 4.0).clamp(0.0, 255.0) as u8;
        }
    }
    RgbImage { width: rig.width, height: rig.height, channels: 1, data }
}

fn color_camera() -> ColorCamera {
    ColorCamera {
        width: 800,
        height: 600,
        intrinsics: PinholeIntrinsics { fx: 640.0, fy: 640.0, cx: 399.5, cy: 299.5 },
        distortion: [0.0; 5],
        rotation: Mat3::IDENTITY,
        // Colour camera 30 mm to the right of the depth camera (optical frame).
        translation: Vec3::new(-30.0, 0.0, 0.0),
    }
}

fn render_color(cam: &ColorCamera) -> RgbImage {
    let k = cam.intrinsics;
    let origin = cam.color_to_sensor(Vec3::ZERO);
    let mut data = vec![0u8; (cam.width * cam.height * 3) as usize];
    for v in 0..cam.height {
        for u in 0..cam.width {
            let dir = cam.color_to_sensor(Vec3::new((u as f32 - k.cx) / k.fx, (v as f32 - k.cy) / k.fy, 1.0)) - origin;
            let c = trace(origin, dir).map_or([30.0, 30.0, 40.0], |(p, f)| albedo(p, f));
            let o = ((v * cam.width + u) * 3) as usize;
            for ch in 0..3 {
                data[o + ch] = c[ch].clamp(0.0, 255.0) as u8;
            }
        }
    }
    RgbImage { width: cam.width, height: cam.height, channels: 3, data }
}

/// Sensor noise, deterministic per pixel and frame (a static scene never repeats an image
/// exactly on a real camera).
fn noisy(img: &RgbImage, frame: u64, amplitude: i32) -> RgbImage {
    let mut out = img.clone();
    for (i, px) in out.data.iter_mut().enumerate() {
        let n = (hash(i as i64, frame as i64, 5) % (2 * amplitude as u64 + 1)) as i32 - amplitude;
        *px = (*px as i32 + n).clamp(0, 255) as u8;
    }
    out
}

/// Stand-in for the laser-line depth source: 120 points of one cross-line frame, 60 on a
/// horizontal and 60 on a vertical line, `spacing_px` apart in the image.
/// - `LIVE_SPACING_PX` (1 px, one point per image row / column as a line extractor gives): the
///   points fill only ~25 of the tracker's 2.5 mm registration voxels, fewer than the 50 it
///   needs, so the outer tracker never registers a frame (as live: 0 keyframes in run A).
/// - `DENSE_SPACING_PX`: the same count spread over the whole image, > 50 voxels.
struct LinePoints(PointCloud);
const LIVE_SPACING_PX: f32 = 1.0;
const DENSE_SPACING_PX: f32 = 8.0;

impl LinePoints {
    fn new(spacing_px: f32) -> Self {
        let k = red_rig().intrinsics;
        let mut cloud = PointCloud::new();
        let mut add = |u: f32, v: f32| {
            let d = Vec3::new((u - k.cx) / k.fx, 1.0, -(v - k.cy) / k.fy);
            if let Some((p, _)) = trace(Vec3::ZERO, d) {
                cloud.push(Point3D::new(p.to_array()).with_normal([0.0, -1.0, 0.0]));
            }
        };
        for i in 0..60 {
            let o = (i as f32 - 30.0) * spacing_px;
            add(k.cx + 10.0 + o, k.cy - 6.0);
            add(k.cx + 10.0, k.cy - 6.0 + o * 0.8);
        }
        Self(cloud)
    }
}

impl DepthSource for LinePoints {
    fn name(&self) -> &'static str {
        "laser lines (synthetic stand-in)"
    }

    fn process(&mut self, _frame: &SensorFrame) -> Option<FrameGeometry> {
        Some(FrameGeometry { cloud: self.0.clone(), depth: None, depth_cropped: false })
    }
}

struct Scene {
    rig: Arc<StereoRig>,
    left: RgbImage,
    right: RgbImage,
    cam: Arc<ColorCamera>,
    color: RgbImage,
}

impl Scene {
    fn render() -> Self {
        let rig = red_rig();
        let left = render_ir(&rig, Vec3::ZERO, 0.0);
        let right = render_ir(&rig, Vec3::new(rig.baseline_mm, 0.0, 0.0), rig.disparity_offset_px);
        let cam = color_camera();
        let color = render_color(&cam);
        Self { rig: Arc::new(rig), left, right, cam: Arc::new(cam), color }
    }

    /// Frame `i` (from 1) of `v`.
    fn frame(&self, i: u64, v: &Variant) -> SensorFrame {
        let ts = 1000 + i * PERIOD_MS;
        let mut f = SensorFrame::new(i, ts);
        let (left, right) = if v.blank_dots.contains(&i) {
            // A dot pair without usable texture (e.g. a frame before the exposure settled).
            let mut black = self.left.clone();
            black.data.fill(0);
            (black.clone(), black)
        } else {
            (noisy(&self.left, i, 3), noisy(&self.right, i + 1000, 3))
        };
        f.dots = Some(IrImages { left, right: Some(right), rectified: true, rig: Some(self.rig.clone()) });
        if i % v.color_every == 0 {
            f.color = Some(ColorFrame { image: noisy(&self.color, i + 2000, 3), jpeg: None, timestamp_ms: ts, camera: Some(self.cam.clone()) });
        }
        f
    }
}

#[derive(Debug, Clone)]
struct Variant {
    name: &'static str,
    /// Colour on frames whose index is a multiple of this.
    color_every: u64,
    line_spacing_px: f32,
    /// Frames whose dot pair is black.
    blank_dots: Vec<u64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct Counts {
    tracked: usize,
    lost: usize,
    no_status: usize,
    /// Frames the outer tracker left `Idle` (nothing registered, nothing fused).
    idle: usize,
    outer_keyframes: usize,
}

fn cross_lines_color() -> ScanConfig {
    ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Color, turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() }
}

fn count(c: &mut Counts, status: Option<&TrackingStatus>) {
    match status {
        Some(s) if matches!(s.state, TrackingState::Tracking | TrackingState::Slow) => c.tracked += 1,
        Some(s) if s.state == TrackingState::Idle => c.idle += 1,
        Some(_) => c.lost += 1,
        None => c.no_status += 1,
    }
}

/// The real pipeline (`pipeline_with`), outer depth source swapped for [`LinePoints`].
fn run_real(scene: &Scene, v: &Variant) -> Counts {
    let options = PipelineOptions { laser: LaserPlanesChoice::Online, ..Default::default() };
    let mut p = pipeline_with(&cross_lines_color(), RANGE.0, RANGE.1, &options).expect("Cross Lines + Color pipeline");
    assert_eq!(p.pose.as_ref().unwrap().name(), "dot pattern");
    p.depth = Box::new(LinePoints::new(v.line_spacing_px));
    let mut tracker = Tracker::new();
    let mut c = Counts::default();
    for i in 1..=FRAMES {
        count(&mut c, p.process(&scene.frame(i, v), &mut tracker).as_ref());
    }
    c.outer_keyframes = tracker.keyframes().len();
    c
}

/// What the instrumented run saw in one frame.
#[derive(Debug, Clone, Default)]
struct Row {
    had_color: bool,
    color_hint: Option<HintKind>,
    color_stats: Option<ColorTrackStats>,
    color_keyframes: usize,
    inner: Option<TrackingState>,
    inner_inliers: usize,
    inner_rmse: f32,
    inner_conflict: f32,
    inner_pose_mm: f32,
    inner_keyframes: usize,
    dots_hint: bool,
}

/// Colour estimator with a tap: identical behaviour, records hint kind and tracker stats.
struct ColorTap {
    est: ColorPoseEstimator,
    row: Arc<Mutex<Row>>,
}

impl PoseEstimator for ColorTap {
    fn name(&self) -> &'static str {
        self.est.name()
    }

    fn is_colour(&self) -> bool {
        self.est.is_colour()
    }

    fn estimate(&mut self, frame: &SensorFrame, geometry: &FrameGeometry, last_pose: &Transform) -> Option<PoseHint> {
        let hint = self.est.estimate(frame, geometry, last_pose);
        let mut r = self.row.lock().unwrap();
        r.had_color = frame.color.is_some();
        r.color_hint = hint.map(|h| h.kind);
        r.color_stats = frame.color.is_some().then_some(self.est.tracker.last_stats);
        hint
    }

    fn observe(&mut self, frame: &SensorFrame, status: &TrackingStatus) {
        self.est.observe(frame, status);
        self.row.lock().unwrap().color_keyframes = self.est.tracker.keyframe_count();
    }
}

/// `DotsPose` with taps on the inner colour estimator and the inner tracker. Same logic as
/// `DotsPose::estimate`, but keeps the inner status.
struct DotsTap {
    dots: DotsPose,
    row: Arc<Mutex<Row>>,
    rows: Arc<Mutex<Vec<Row>>>,
}

impl PoseEstimator for DotsTap {
    fn name(&self) -> &'static str {
        self.dots.name()
    }

    fn estimate(&mut self, frame: &SensorFrame, _geometry: &FrameGeometry, _last_pose: &Transform) -> Option<PoseHint> {
        *self.row.lock().unwrap() = Row { had_color: frame.color.is_some(), ..Row::default() };
        let status = self.dots.inner.process(frame, &mut self.dots.tracker);
        self.dots.last_state = status.as_ref().map(|s| s.state);
        let hint = status.as_ref().and_then(|s| matches!(s.state, TrackingState::Tracking | TrackingState::Slow).then_some(PoseHint { pose: s.current_pose, kind: HintKind::Fixed }));
        let mut r = self.row.lock().unwrap().clone();
        r.inner = status.as_ref().map(|s| s.state);
        if let Some(s) = &status {
            r.inner_inliers = s.inliers;
            r.inner_rmse = s.rmse_mm;
            r.inner_conflict = s.visibility_conflict;
            r.inner_pose_mm = s.current_pose.translation.length();
        }
        r.inner_keyframes = self.dots.tracker.keyframes().len();
        r.dots_hint = hint.is_some();
        self.rows.lock().unwrap().push(r);
        hint
    }

    fn pose_required(&self) -> bool {
        true
    }
}

/// Instrumented run, built as `pipeline_with` builds Cross Lines + Color.
fn run_instrumented(scene: &Scene, v: &Variant, verbose: bool) -> Counts {
    let (lo, hi) = (RANGE.0.max(crate::VCSEL_RANGE_MM.0), RANGE.1.min(crate::VCSEL_RANGE_MM.1));
    let row = Arc::new(Mutex::new(Row::default()));
    let rows = Arc::new(Mutex::new(Vec::new()));
    let mut dots = DotsPose::new(lo, hi, true);
    dots.inner.pose = Some(Box::new(ColorTap { est: ColorPoseEstimator::new(lo, hi), row: row.clone() }));
    let mut p = PassPipeline {
        color_estimate_ms: None,
        depth: Box::new(LinePoints::new(v.line_spacing_px)),
        pose: Some(Box::new(DotsTap { dots, row, rows: rows.clone() })),
        color: Some(scancraft_color::ColorRecorder::default()),
        auto: None, exported_rgb_keyframes: 0,
        withhold_pose: false,
        pose_leads: false, places: None, leave_out_still: false,
        timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, deferred_keyframes: Vec::new(),
        distance_samples_mm: None,
        still_background: None,
        still_background_frame_depth: false,
        still_background_discarded: Vec::new(),
        still_background_rgb_voided: false,
        still_background_started_over_while_held: false,
        still_background_pictures: Vec::new(),
        follows: None,
    };
    let mut tracker = Tracker::new();
    let mut c = Counts::default();
    if verbose {
        println!("--- {}: colour on every {}. frame, line spacing {} px, black dot pairs {:?} ---", v.name, v.color_every, v.line_spacing_px, v.blank_dots);
    }
    for i in 1..=FRAMES {
        let status = p.process(&scene.frame(i, v), &mut tracker);
        count(&mut c, status.as_ref());
        if !verbose {
            continue;
        }
        let r = rows.lock().unwrap().last().cloned().unwrap_or_default();
        let cs = r.color_stats.map_or("-".to_string(), |s| {
            format!("feat {} depth {} match {} inl {} rms {:.2} kf {}", s.features, s.features_with_depth, s.matches, s.inliers, s.rms_px, s.keyframes)
        });
        println!(
            "{i:2} colour {:5} | colour hint {:?} [{cs}] colour kfs {} | inner {:?} inl {} rmse {:.2} conflict {:.3} |t| {:.2} kfs {} | dots hint {} | outer {:?} inl {} kfs {}",
            r.had_color,
            r.color_hint,
            r.color_keyframes,
            r.inner,
            r.inner_inliers,
            r.inner_rmse,
            r.inner_conflict,
            r.inner_pose_mm,
            r.inner_keyframes,
            r.dots_hint,
            status.as_ref().map(|s| s.state),
            status.as_ref().map_or(0, |s| s.inliers),
            tracker.keyframes().len()
        );
    }
    c.outer_keyframes = tracker.keyframes().len();
    c
}

fn variant(name: &'static str, color_every: u64, line_spacing_px: f32, blank_dots: &[u64]) -> Variant {
    Variant { name, color_every, line_spacing_px, blank_dots: blank_dots.to_vec() }
}

fn check_dot_depth(scene: &Scene) {
    let mut dd = DotsDepth::new(200.0, 600.0);
    let g = dd.process(&scene.frame(1, &variant("", 1, 1.0, &[]))).expect("dot depth");
    let d = g.depth.as_ref().unwrap();
    let valid: Vec<f32> = (0..d.data.len()).filter_map(|i| d.get_depth_mm(i as u32 % d.width, i as u32 / d.width)).collect();
    let front = valid.iter().filter(|z| (**z - FRONT_Y).abs() < 3.0).count();
    let wall = valid.iter().filter(|z| (**z - WALL_Y).abs() < 3.0).count();
    println!("dot depth: {} valid of {} px ({front} on the box face, {wall} on the wall)", valid.len(), d.data.len());
    assert!(valid.len() > (W * H) as usize / 3, "host stereo found too little depth");
}

/// The 2026-12-04 hypothesis: colour on every frame (run B) breaks tracking, colour on few
/// frames (run A) does not. On a consistent static scene both track every frame, with dense and
/// with live-like sparse laser lines: colour alone does not make frames lost.
#[test]
#[ignore = "renders a synthetic scene and runs host stereo per frame (~25 s in release); run with --release --ignored"]
fn dots_color_repro_colour_on_every_frame_still_tracks() {
    let t0 = std::time::Instant::now();
    let scene = Scene::render();
    check_dot_depth(&scene);
    let variants = [
        variant("A dense lines", 7, DENSE_SPACING_PX, &[]),
        variant("B dense lines", 1, DENSE_SPACING_PX, &[]),
        variant("A live-like lines", 7, LIVE_SPACING_PX, &[]),
        variant("B live-like lines", 1, LIVE_SPACING_PX, &[]),
    ];
    for v in &variants {
        let c = run_instrumented(&scene, v, v.name.starts_with("B live"));
        println!("{}: {c:?}", v.name);
        assert!(c.tracked >= FRAMES as usize - 1 && c.outer_keyframes >= 1, "{}: {c:?}", v.name);
    }
    for v in &variants[2..] {
        let c = run_real(&scene, v);
        println!("{} (pipeline_with): {c:?}", v.name);
        assert!(c.tracked >= FRAMES as usize - 1 && c.outer_keyframes >= 1, "{}: {c:?}", v.name);
    }
    println!("total {:?}", t0.elapsed());
}

/// Run B's pattern (every frame lost) does appear without any colour problem: one frame whose
/// dot pair gives no inner pose makes the outer tracker `Lost` (`skip_frame_as_lost`), and with
/// live-like sparse laser lines (< 50 registration voxels) every later frame returns early from
/// `Tracker::register` without touching the state, so the outer tracker stays `Lost` although
/// the inner (dot) tracker hands it a fixed pose on every later frame. With dense lines it
/// recovers on the next frame.
///
/// Asserts recovery: failed before the outer tracker took a fixed pose on sparse geometry
/// (fixed 2026-12-05, `Tracker::register`).
#[test]
#[ignore = "renders a synthetic scene and runs host stereo per frame (~30 s in release); run with --release --ignored"]
fn dots_color_repro_one_frame_without_dot_pose_must_not_lose_the_rest() {
    let scene = Scene::render();
    let variants = [
        variant("C dense lines, colour every frame, frame 1 dots black", 1, DENSE_SPACING_PX, &[1]),
        variant("C live-like lines, colour every frame, frame 1 dots black", 1, LIVE_SPACING_PX, &[1]),
        variant("D live-like lines, colour every 7th, frame 1 dots black", 7, LIVE_SPACING_PX, &[1]),
        variant("E live-like lines, colour every 7th, frame 10 dots black", 7, LIVE_SPACING_PX, &[10]),
    ];
    let mut results = Vec::new();
    for v in &variants {
        let c = run_instrumented(&scene, v, v.name.starts_with("C live"));
        let real = run_real(&scene, v);
        println!("{}: instrumented {c:?} | pipeline_with {real:?}", v.name);
        assert_eq!(c, real, "the instrumented copy must behave like the real pipeline");
        results.push((v.name, c));
    }
    for (name, c) in results {
        assert!(c.tracked >= FRAMES as usize - 1 && c.outer_keyframes >= 1, "{name}: {c:?}");
    }
}

