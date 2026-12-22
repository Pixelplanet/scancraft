//! Simulated marker passes for the pass refinement (`scancraft_markers::global::pass_refine`):
//! renders the simulator's scenes once, adds seeded depth and sticker noise, runs the real
//! pipeline and tracker, and measures poses, marker map and rebuilt surface against the truth.
//!
//! Used by `tests/marker_pass_refine.rs` and `examples/marker_pass_refine_sim.rs` (`#[path]`).
#![allow(dead_code)]

use glam::{DMat3, DQuat, DVec3, Quat, Vec3};
use scancraft_core::{DepthMap, ImuSample, IrImages, Point3D, RgbImage, SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion, MockSway, MOCK_MARKERS, MOCK_RIGHT_CX_OFFSET, MOCK_TABLE_MARKERS};
use scancraft_driver::{DeviceTransport, LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_markers::{FrameDetection, FrameObservation, MarkerDetection, MarkerMap};
use scancraft_pipeline::{pipeline_with, DepthSource, FrameGeometry, PipelineOptions, PreparedFrame, PreparedPose, TurntableFilter};
use scancraft_slam::{Keyframe, Tracker, TrackerConfig, TrackingState};
use std::collections::HashMap;

/// Depth noise, mm (normal, per pixel).
pub const DEPTH_NOISE_MM: f32 = 0.25;
/// Sticker centre noise across the viewing ray, mm; along it this times z / [`NOISE_BASELINE_MM`].
pub const STICKER_NOISE_MM: f32 = 0.05;
/// The POP 4's stereo baseline.
pub const NOISE_BASELINE_MM: f32 = 118.0;
/// Middle of the objects on the turntable / desk (scene frame), where pose errors are judged.
pub const OBJECT_CENTRE: DVec3 = DVec3::new(0.0, 0.0, 40.0);
const OBJECT_HALF_MM: f64 = 50.0;

pub fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

// ---------------------------------------------------------------------------------------- scenes

#[derive(Debug, Clone)]
pub struct SimScene {
    pub name: String,
    pub turntable: bool,
    /// Per frame of the pass (USB scenes: per frame too; [`SimScene::fine_motion`] divides it).
    pub motion: MockMotion,
    pub frames: u64,
    /// Depth measured 16 ms after the IR pair, and the pipeline told so.
    pub usb: bool,
    /// Cross Lines stand-in instead of dense depth.
    pub laser: bool,
    /// From the third frame on only this many stickers can be seen (0: all).
    pub max_stickers: usize,
}

impl SimScene {
    /// `tripod` / `held`, with stickers on the table, degrees a frame and frames.
    pub fn turntable(held: bool, table_markers: usize, degrees: f32, frames: u64, usb: bool) -> Self {
        let name = format!("{}-{table_markers}-d{degrees}{}", if held { "held" } else { "tripod" }, if usb { "-usb" } else { "" });
        let motion = MockMotion { turntable_step_rad: degrees.to_radians(), table_markers, sway: held.then(MockSway::default), ..MockMotion::default() };
        Self { name, turntable: true, motion, frames, usb, laser: false, max_stickers: 0 }
    }

    /// The scanner orbits the static desk scene.
    pub fn handheld(step_rad: f32, frames: u64) -> Self {
        let motion = MockMotion { orbit_step_rad: step_rad, ..MockMotion::default() };
        Self { name: format!("orbit-{step_rad}"), turntable: false, motion, frames, usb: false, laser: false, max_stickers: 0 }
    }

    pub fn with_laser(mut self) -> Self {
        self.laser = true;
        self.name.push_str("-cross");
        self
    }

    pub fn range_mm(&self) -> (f32, f32) {
        if self.turntable { (250.0, 500.0) } else { (150.0, 450.0) }
    }

    fn render_config(&self, stereo: bool) -> ScanConfig {
        ScanConfig {
            turntable_mode: if self.turntable { TurntableMode::TurntableContinuous } else { TurntableMode::HandheldFreeform },
            tracking: if stereo { TrackingMode::Marker } else { TrackingMode::Feature },
            color_texture: false,
            ..ScanConfig::default()
        }
    }

    /// USB scenes are rendered on a time grid four times as fine (16 ms).
    fn fine_motion(&self) -> MockMotion {
        if !self.usb {
            return self.motion;
        }
        MockMotion {
            period_ms: 16,
            orbit_step_rad: self.motion.orbit_step_rad / 4.0,
            turntable_step_rad: self.motion.turntable_step_rad / 4.0,
            sway: self.motion.sway.map(|s| MockSway { period_frames: s.period_frames * 4.0, ..s }),
            ..self.motion
        }
    }
}

/// The scenes of the brief: Full-field + Marker for all, the Cross Lines stand-in for some.
pub fn all_scenes() -> Vec<SimScene> {
    let mut v = Vec::new();
    for (degrees, frames, usb) in [(2.0, 200, false), (0.26, 150, false), (0.14, 150, true)] {
        for held in [false, true] {
            for table in [0, 13, 26] {
                v.push(SimScene::turntable(held, table, degrees, frames, usb));
            }
        }
    }
    v.push(SimScene::handheld(0.012, 550));
    v.push(SimScene::handheld(0.02, 330));
    for (degrees, frames) in [(2.0, 200), (0.26, 150)] {
        v.push(SimScene::turntable(false, 26, degrees, frames, false).with_laser());
        v.push(SimScene::turntable(true, 13, degrees, frames, false).with_laser());
    }
    v.push(SimScene::handheld(0.02, 330).with_laser());
    v
}

// ------------------------------------------------------------------------------------- rendering

/// Runs `f(0..n)` on `threads` threads, results in order.
pub fn par_map<T: Send>(n: usize, threads: usize, f: impl Fn(usize) -> T + Sync) -> Vec<T> {
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut out: Vec<(usize, T)> = std::thread::scope(|s| {
        let workers: Vec<_> = (0..threads.max(1).min(n.max(1)))
            .map(|_| {
                s.spawn(|| {
                    let mut mine = Vec::new();
                    loop {
                        let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        if i >= n {
                            return mine;
                        }
                        mine.push((i, f(i)));
                    }
                })
            })
            .collect();
        workers.into_iter().flat_map(|w| w.join().expect("worker")).collect()
    });
    out.sort_by_key(|(i, _)| *i);
    out.into_iter().map(|(_, t)| t).collect()
}

/// One frame without noise: the infrared images are replaced by the dots found in them.
pub struct SimFrame {
    pub index: u64,
    pub time_ms: u64,
    pub depth: DepthMap,
    pub detection: FrameDetection,
    pub imu: Option<ImuSample>,
    /// Scene <- sensor when the infrared pair was taken.
    pub truth: Transform,
    /// Scene <- sensor when the depth was taken.
    pub depth_truth: Transform,
}

pub fn threads() -> usize {
    std::thread::available_parallelism().map_or(4, |n| n.get())
}

pub fn render(scene: &SimScene) -> Vec<SimFrame> {
    let motion = scene.fine_motion();
    let config = scene.render_config(true);
    let detect = MarkerDetection::new(Default::default(), Some(MOCK_RIGHT_CX_OFFSET));
    par_map(scene.frames as usize, threads(), |k| {
        let fine = if scene.usb { 4 * k as u64 + 1 } else { k as u64 + 1 };
        let mut frame = MockDevice::scan_frame(&config, &motion, fine);
        let mut detection = detect.detect(&frame).expect("a rendered stereo pair");
        if scene.max_stickers > 0 && k >= 2 {
            keep_stickers(&mut detection, &MockDevice::scan_truth(&config, &motion, fine), scene.max_stickers);
        }
        let truth = MockDevice::scan_truth(&config, &motion, fine);
        let (depth, depth_truth) = if scene.usb {
            let late = MockDevice::scan_frame(&scene.render_config(false), &motion, fine + 1);
            (late.depth.expect("depth"), MockDevice::scan_truth(&config, &motion, fine + 1))
        } else {
            (frame.depth.take().expect("depth"), truth)
        };
        SimFrame { index: k as u64 + 1, time_ms: frame.timestamp_ms, depth, detection, imu: frame.imu, truth, depth_truth }
    })
}

/// Leaves only the detections of the first `n` true stickers (a pass with too few stickers).
fn keep_stickers(d: &mut FrameDetection, truth: &Transform, n: usize) {
    let keep: Vec<bool> = d
        .markers
        .iter()
        .map(|m| {
            let w = truth.transform_point3(m.position);
            MOCK_MARKERS[..n].iter().any(|s| Vec3::new(s[0], s[1], 0.0).distance(w) < 4.0)
        })
        .collect();
    let mut k = keep.iter();
    d.markers.retain(|_| *k.next().unwrap());
    let mut k = keep.iter();
    d.marker_dots.retain(|_| *k.next().unwrap());
}

/// A small seeded generator (SplitMix64), the same in every run.
pub struct Rng(pub u64);

impl Rng {
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    pub fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }

    /// Two independent standard normals.
    pub fn normal2(&mut self) -> (f32, f32) {
        let r = (-2.0 * self.uniform().ln()).sqrt();
        let (s, c) = (std::f64::consts::TAU * self.uniform()).sin_cos();
        ((r * c) as f32, (r * s) as f32)
    }
}

/// The frame as the pipeline gets it with noise `seed` (0: none).
fn noisy(f: &SimFrame, seed: u64) -> (SensorFrame, FrameDetection) {
    let mut depth = f.depth.clone();
    let mut detection = f.detection.clone();
    if seed != 0 {
        let mut rng = Rng(seed.wrapping_mul(0x1000_0000_01B3) ^ f.index.wrapping_mul(0x9E37_79B9));
        let sigma = DEPTH_NOISE_MM / depth.scale_mm;
        for pair in depth.data.chunks_mut(2) {
            let n = rng.normal2();
            for (v, n) in pair.iter_mut().zip([n.0, n.1]) {
                if *v != 0 {
                    *v = (*v as f32 + n * sigma).round().clamp(1.0, u16::MAX as f32) as u16;
                }
            }
        }
        for m in &mut detection.markers {
            let (a, b) = rng.normal2();
            let (c, _) = rng.normal2();
            let ray = m.position.normalize();
            let u = ray.any_orthonormal_vector();
            let v = ray.cross(u);
            let along = STICKER_NOISE_MM * m.position.y / NOISE_BASELINE_MM;
            m.position += u * (a * STICKER_NOISE_MM) + v * (b * STICKER_NOISE_MM) + ray * (c * along);
        }
    }
    let mut frame = SensorFrame::new(f.index, f.time_ms);
    frame.depth = Some(depth);
    frame.imu = f.imu;
    // Only its presence is read: the dots were found already.
    let blank = || RgbImage { width: 8, height: 8, channels: 3, data: vec![0; 192] };
    frame.ir = Some(IrImages { left: blank(), right: Some(blank()), rectified: true, rig: None });
    (frame, detection)
}

// ------------------------------------------------------------------------------------------ pass

/// Stand-in for laser lines: the depth image's points on a cross of two 4 px wide diagonal lines
/// (as in `examples/turntable_markers.rs`).
struct CrossStandIn {
    min_mm: f32,
    max_mm: f32,
}

impl DepthSource for CrossStandIn {
    fn name(&self) -> &'static str {
        "laser lines (cross stand-in)"
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let d = frame.depth.as_ref()?;
        let (w, h) = (d.width as i64, d.height as i64);
        let mut data = vec![0u16; d.data.len()];
        for y in 0..h {
            for x in 0..w {
                let (a, b) = (x - (y * w / h), x - (w - y * w / h));
                if (a.abs() < 2 || b.abs() < 2) && (x + y) % 3 == 0 {
                    data[(y * w + x) as usize] = d.data[(y * w + x) as usize];
                }
            }
        }
        let mut lines = DepthMap::new(d.width, d.height, d.scale_mm, data);
        lines.intrinsics = d.intrinsics;
        Some(FrameGeometry { cloud: lines.to_point_cloud(self.min_mm, self.max_mm), depth: None, depth_cropped: false })
    }

    fn pose_led(&self) -> bool {
        true
    }
}

/// A finished pass and what is needed to refine it.
pub struct SimPass {
    pub tracker: Tracker,
    pub map: MarkerMap,
    pub observations: Vec<FrameObservation>,
    /// Frame index of every stored frame, one to one with `tracker.keyframes()`.
    pub stored: Vec<u64>,
    /// Time stamp of every frame's infrared pair, by frame index.
    pub times: HashMap<u64, u64>,
    /// How much later than its infrared pair the depth was taken, ms.
    pub depth_offset_ms: f64,
    /// Truth of every stored frame's depth (scene <- sensor).
    pub truth: Vec<Transform>,
    pub lost: usize,
    pub idle: usize,
}

impl SimPass {
    /// The instant each stored frame's depth was measured, ms.
    pub fn stored_times(&self) -> Vec<f64> {
        self.stored.iter().map(|i| self.times[i] as f64 + self.depth_offset_ms).collect()
    }

    pub fn poses(&self) -> Vec<Transform> {
        self.tracker.keyframes().iter().map(|k| k.pose).collect()
    }
}

/// Runs the pass with noise `seed` through the real pipeline and tracker.
pub fn run_pass(scene: &SimScene, frames: &[SimFrame], seed: u64) -> SimPass {
    let (min_mm, max_mm) = scene.range_mm();
    let config = ScanConfig {
        light: if scene.laser { LightSource::CrossLines } else { LightSource::FullFieldHd },
        ..scene.render_config(true)
    };
    let usb = DeviceTransport::Usb { vid: 0, pid: 0, serial: None, control_interface: 0, stream_endpoint: 0 };
    let options = PipelineOptions { transport: scene.usb.then_some(usb), ..PipelineOptions::default() };
    let mut pipeline = pipeline_with(&config, min_mm, max_mm, &options).expect("a marker pipeline");
    if scene.laser {
        let source = Box::new(CrossStandIn { min_mm, max_mm });
        pipeline.depth = if scene.turntable { Box::new(TurntableFilter::new(source, options.turntable.clone())) } else { source };
    }
    pipeline.pose.as_mut().and_then(|p| p.marker_tracker_mut()).expect("a marker tracker").config.record_observations = true;
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 1.0, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    tracker.report_fusion_frames(true);
    let mut stored: Vec<u64> = Vec::new();
    let (mut lost, mut idle) = (0, 0);
    // Noise is made on the other cores, a few frames ahead.
    for chunk in frames.chunks(2 * threads()) {
        let ready = par_map(chunk.len(), threads(), |i| noisy(&chunk[i], seed));
        for (frame, detection) in ready {
            let prepared = PreparedFrame { geometry_prepared: false, geometry: None, pose: Some(PreparedPose::Markers(detection)) };
            match pipeline.process_prepared(&frame, prepared, &mut tracker).map(|s| s.state) {
                Some(TrackingState::Lost) => lost += 1,
                Some(TrackingState::Idle) | None => idle += 1,
                _ => {}
            }
            collect_stored(&tracker, &mut stored);
        }
    }
    pipeline.flush_deferred(&mut tracker);
    collect_stored(&tracker, &mut stored);
    assert_eq!(stored.len(), tracker.keyframes().len(), "{}: one table entry per stored frame", scene.name);
    assert!(stored.windows(2).all(|w| w[0] < w[1]), "{}: stored frames in rising order", scene.name);
    let (map, observations) = pipeline.marker_handles().expect("marker handles");
    let (map, observations) = (map.lock().unwrap().clone(), observations.lock().unwrap().clone());
    let by_index: HashMap<u64, &SimFrame> = frames.iter().map(|f| (f.index, f)).collect();
    let truth = stored.iter().map(|i| by_index[i].depth_truth).collect();
    SimPass {
        tracker,
        map,
        observations,
        stored,
        times: frames.iter().map(|f| (f.index, f.time_ms)).collect(),
        depth_offset_ms: if scene.usb { 16.0 } else { 0.0 },
        truth,
        lost,
        idle,
    }
}

/// Adds the frames merged since the last call (read after every frame: a rebuild empties the
/// list, and a rollback shortens the stored frames).
fn collect_stored(tracker: &Tracker, stored: &mut Vec<u64>) {
    tracker.flush();
    stored.extend(tracker.take_frame_fusion().into_iter().map(|(i, _)| i));
    stored.truncate(tracker.keyframes().len());
}

/// The pass's stored frames at other poses, fused again.
pub fn rebuilt(pass: &SimPass, poses: &[Transform]) -> Tracker {
    assert_eq!(poses.len(), pass.tracker.keyframes().len());
    let mut keyframes: Vec<Keyframe> = pass.tracker.keyframes().to_vec();
    for (k, p) in keyframes.iter_mut().zip(poses) {
        k.pose = *p;
    }
    Tracker::from_keyframes(pass.tracker.config.clone(), keyframes)
}

/// Whether two clouds hold the same points, whatever their order.
pub fn same_cloud(a: &[Point3D], b: &[Point3D]) -> bool {
    let key = |c: &[Point3D]| {
        let mut v: Vec<[u32; 3]> = c.iter().map(|p| p.position.map(f32::to_bits)).collect();
        v.sort_unstable();
        v
    };
    key(a) == key(b)
}

// ------------------------------------------------------------------------------------- measuring

/// A rigid transform in f64.
#[derive(Debug, Clone, Copy)]
pub struct Rigid {
    pub r: DMat3,
    pub t: DVec3,
}

impl Rigid {
    pub const IDENTITY: Self = Self { r: DMat3::IDENTITY, t: DVec3::ZERO };

    pub fn of(t: &Transform) -> Self {
        Self { r: DMat3::from_quat(t.rotation.as_dquat().normalize()), t: t.translation.as_dvec3() }
    }

    pub fn apply(&self, p: DVec3) -> DVec3 {
        self.r * p + self.t
    }

    pub fn then(&self, first: &Rigid) -> Rigid {
        Rigid { r: self.r * first.r, t: self.r * first.t + self.t }
    }

    pub fn inverse(&self) -> Rigid {
        let r = self.r.transpose();
        Rigid { r, t: -(r * self.t) }
    }

    pub fn angle_deg(&self) -> f64 {
        // From the skew part: exact near zero, where acos of the trace is not.
        let m = self.r;
        let s = DVec3::new(m.y_axis.z - m.z_axis.y, m.z_axis.x - m.x_axis.z, m.x_axis.y - m.y_axis.x).length() * 0.5;
        let c = (m.x_axis.x + m.y_axis.y + m.z_axis.z - 1.0) * 0.5;
        s.atan2(c).to_degrees()
    }
}

/// Least-squares rigid fit target <- source (Horn's quaternion, by power iteration in f64).
pub fn rigid_fit(pairs: &[(DVec3, DVec3)]) -> Rigid {
    if pairs.is_empty() {
        return Rigid::IDENTITY;
    }
    let n = pairs.len() as f64;
    let ms = pairs.iter().map(|p| p.0).sum::<DVec3>() / n;
    let mt = pairs.iter().map(|p| p.1).sum::<DVec3>() / n;
    // Gauss-Newton on the rotation from the f32 Kabsch start: quadratic, exact to f64.
    let (s, t): (Vec<Vec3>, Vec<Vec3>) = pairs.iter().map(|(a, b)| ((*a - ms).as_vec3(), (*b - mt).as_vec3())).unzip();
    let q = scancraft_slam::kabsch::kabsch_align(&s, &t).map_or(DQuat::IDENTITY, |(q, _)| q.as_dquat().normalize());
    let mut r = DMat3::from_quat(q);
    for _ in 0..6 {
        let (mut a, mut g) = (DMat3::ZERO, DVec3::ZERO);
        for (p, q) in pairs {
            let x = r * (*p - ms);
            let d = *q - mt;
            a += DMat3::from_diagonal(DVec3::splat(x.length_squared())) - DMat3::from_cols(x * x.x, x * x.y, x * x.z);
            g += x.cross(d);
        }
        if a.determinant().abs() < 1e-12 {
            break;
        }
        r = DMat3::from_quat(DQuat::from_scaled_axis(a.inverse() * g).normalize()) * r;
    }
    Rigid { r, t: mt - r * ms }
}

/// RMS, 95 % and worst.
#[derive(Debug, Clone, Copy, Default)]
pub struct Spread {
    pub rms: f64,
    pub p95: f64,
    pub worst: f64,
}

impl Spread {
    pub fn of(mut v: Vec<f64>) -> Self {
        if v.is_empty() {
            return Self::default();
        }
        v.sort_by(f64::total_cmp);
        Self { rms: (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt(), p95: v[(v.len() - 1) * 95 / 100], worst: v[v.len() - 1] }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct PoseError {
    pub deg: Spread,
    /// Displacement of points around the object's centre.
    pub mm: Spread,
}

fn object_points() -> [DVec3; 8] {
    std::array::from_fn(|i| {
        let s = |b: usize| if i >> b & 1 == 1 { OBJECT_HALF_MM } else { -OBJECT_HALF_MM };
        OBJECT_CENTRE + DVec3::new(s(0), s(1), s(2) * 0.8)
    })
}

/// Scene <- pass, one best fit over all frames.
pub fn best_fit(poses: &[Transform], truth: &[Transform]) -> Rigid {
    let mut pairs = Vec::with_capacity(poses.len() * 8);
    for (p, t) in poses.iter().zip(truth) {
        let to_pass = Rigid::of(p).then(&Rigid::of(t).inverse());
        pairs.extend(object_points().map(|w| (to_pass.apply(w), w)));
    }
    rigid_fit(&pairs)
}

/// Pose errors after placing the pass in the scene with `fit`.
pub fn pose_error(poses: &[Transform], truth: &[Transform], fit: &Rigid) -> PoseError {
    let (mut deg, mut mm) = (Vec::new(), Vec::new());
    for (p, t) in poses.iter().zip(truth) {
        let e = fit.then(&Rigid::of(p)).then(&Rigid::of(t).inverse());
        deg.push(e.angle_deg());
        let sq: f64 = object_points().iter().map(|w| (e.apply(*w) - *w).length_squared()).sum();
        mm.push((sq / 8.0).sqrt());
    }
    PoseError { deg: Spread::of(deg), mm: Spread::of(mm) }
}

/// Pose errors relative to the first frame (rotation, and translation of the sensor as the older
/// tools measure it).
pub fn pose_error_first(poses: &[Transform], truth: &[Transform]) -> PoseError {
    let (Some(p0), Some(t0)) = (poses.first(), truth.first()) else { return PoseError::default() };
    let (mut deg, mut mm) = (Vec::new(), Vec::new());
    for (p, t) in poses.iter().zip(truth) {
        let got = Rigid::of(p0).inverse().then(&Rigid::of(p));
        let want = Rigid::of(t0).inverse().then(&Rigid::of(t));
        deg.push(want.inverse().then(&got).angle_deg());
        mm.push((want.t - got.t).length());
    }
    PoseError { deg: Spread::of(deg), mm: Spread::of(mm) }
}

pub fn true_stickers() -> Vec<DVec3> {
    MOCK_MARKERS.iter().map(|m| DVec3::new(m[0] as f64, m[1] as f64, 0.0)).collect()
}

/// About the best possible: each stored frame's own (noisy) sightings fitted to the true stickers.
pub fn floor(frames: &[SimFrame], pass: &SimPass, seed: u64) -> PoseError {
    let stored: std::collections::HashSet<u64> = pass.stored.iter().copied().collect();
    let used: Vec<&SimFrame> = frames.iter().filter(|f| stored.contains(&f.index)).collect();
    let stickers = true_stickers();
    let fits: Vec<Option<(Transform, Transform)>> = par_map(used.len(), threads(), |i| {
        let f = used[i];
        let (_, detection) = noisy(f, seed);
        let truth = Rigid::of(&f.truth);
        let mut pairs: Vec<(DVec3, DVec3)> = detection
            .markers
            .iter()
            .filter_map(|m| {
                let w = truth.apply(m.position.as_dvec3());
                stickers.iter().copied().find(|s| s.distance(w) < 4.0).map(|s| (m.position.as_dvec3(), s))
            })
            .collect();
        for _ in 0..2 {
            if pairs.len() < 4 {
                return None;
            }
            let fit = rigid_fit(&pairs);
            let mut d: Vec<f64> = pairs.iter().map(|(a, b)| fit.apply(*a).distance(*b)).collect();
            let all = d.clone();
            d.sort_by(f64::total_cmp);
            let limit = (4.0 * d[d.len() / 2]).max(0.3);
            let mut k = all.iter();
            pairs.retain(|_| *k.next().unwrap() <= limit);
        }
        if pairs.len() < 4 {
            return None;
        }
        let fit = rigid_fit(&pairs);
        let q = DQuat::from_mat3(&fit.r).normalize();
        Some((Transform::from_rotation_translation(q.as_quat(), fit.t.as_vec3()), f.truth))
    });
    let (poses, truth): (Vec<Transform>, Vec<Transform>) = fits.into_iter().flatten().unzip();
    pose_error(&poses, &truth, &best_fit(&poses, &truth))
}

#[derive(Debug, Clone, Copy, Default)]
pub struct MapError {
    /// Distance to the true stickers after a rigid fit, over entries within 2 mm of one that were
    /// seen at least `often` times.
    pub rms: f64,
    pub worst: f64,
    pub on: usize,
    pub off: usize,
    /// Pairs of entries closer than 5 mm.
    pub doubles: usize,
    /// Entries at the height of the static table, outside the disc.
    pub table: usize,
}

/// `fit`: scene <- pass, a start good to a few millimetres.
pub fn map_error(map: &MarkerMap, fit: &Rigid, often: u32) -> MapError {
    let stickers = true_stickers();
    let positions: Vec<(DVec3, u32)> = map.markers.iter().map(|m| (m.pos().as_dvec3(), m.observations)).collect();
    let mut fit = *fit;
    for _ in 0..5 {
        let pairs: Vec<(DVec3, DVec3)> = positions
            .iter()
            .filter(|(_, n)| *n >= often)
            .filter_map(|(p, _)| {
                let w = fit.apply(*p);
                stickers.iter().copied().min_by(|a, b| a.distance(w).total_cmp(&b.distance(w))).filter(|s| s.distance(w) < 5.0).map(|s| (*p, s))
            })
            .collect();
        if pairs.len() < 3 {
            break;
        }
        fit = rigid_fit(&pairs);
    }
    let mut e = MapError::default();
    let (mut sq, mut n) = (0.0, 0);
    for (p, seen) in &positions {
        let w = fit.apply(*p);
        let d = stickers.iter().map(|s| s.distance(w)).fold(f64::INFINITY, f64::min);
        if d <= 2.0 {
            e.on += 1;
        } else {
            e.off += 1;
        }
        if d <= 5.0 && *seen >= often {
            sq += d * d;
            n += 1;
            e.worst = e.worst.max(d);
        }
        let table = MOCK_TABLE_MARKERS.iter().any(|m| (w.x.hypot(w.y) - (m[0] as f64).hypot(m[1] as f64)).abs() < 3.0);
        if table && w.z < -4.0 {
            e.table += 1;
        }
    }
    for i in 0..positions.len() {
        for j in i + 1..positions.len() {
            e.doubles += usize::from(positions[i].0.distance(positions[j].0) < 5.0);
        }
    }
    e.rms = (sq / n.max(1) as f64).sqrt();
    e
}

/// The true surface as the simulator's own noise-free depth shows it at the true poses, on a
/// 0.5 mm grid.
pub struct Reference {
    cells: HashMap<[i32; 3], usize>,
    position: Vec<Vec3>,
    normal: Vec<Vec3>,
    kept: Vec<bool>,
}

const CELL_MM: f32 = 0.5;

fn cell(p: Vec3) -> [i32; 3] {
    [(p.x / CELL_MM).floor() as i32, (p.y / CELL_MM).floor() as i32, (p.z / CELL_MM).floor() as i32]
}

impl Reference {
    /// Cells seen by at least 3 frames, over at most about 160 of the frames.
    pub fn new(scene: &SimScene, frames: &[SimFrame]) -> Self {
        let (min_mm, max_mm) = scene.range_mm();
        let step = frames.len().div_ceil(160).max(1);
        let mut acc: HashMap<[i32; 3], (Vec3, Vec3, u32, u32, u32)> = HashMap::new();
        let used: Vec<&SimFrame> = frames.iter().step_by(step).collect();
        for (c, chunk) in used.chunks(threads()).enumerate() {
            let clouds = par_map(chunk.len(), threads(), |i| {
                let t = chunk[i].depth_truth;
                let cloud = chunk[i].depth.to_point_cloud(min_mm, max_mm);
                // The scene around the part (desk, wall) is not judged.
                cloud
                    .points
                    .iter()
                    .map(|p| (t.rotation * Vec3::from(p.position) + t.translation, t.rotation * Vec3::from(p.normal)))
                    .filter(|(p, _)| p.x.hypot(p.y) < 115.0 && p.z > -3.0)
                    .collect::<Vec<_>>()
            });
            for (i, cloud) in clouds.into_iter().enumerate() {
                let frame = (c * threads() + i + 1) as u32;
                for (p, n) in cloud {
                    let e = acc.entry(cell(p)).or_insert((Vec3::ZERO, Vec3::ZERO, 0, 0, 0));
                    e.0 += p;
                    e.1 += n;
                    e.2 += 1;
                    if e.4 != frame {
                        e.3 += 1;
                        e.4 = frame;
                    }
                }
            }
        }
        let mut r = Self { cells: HashMap::new(), position: Vec::new(), normal: Vec::new(), kept: Vec::new() };
        for (key, (p, n, count, seen, _)) in acc {
            let normal = n.normalize_or_zero();
            if seen >= 3 && normal != Vec3::ZERO {
                r.cells.insert(key, r.position.len());
                r.position.push(p / count as f32);
                r.normal.push(normal);
            }
        }
        r.kept = vec![true; r.position.len()];
        r
    }

    /// Keeps the cells within 1 mm of a point of `cloud` (scene frame).
    pub fn keep_reached(&mut self, cloud: &[Vec3]) {
        self.kept = self.reached(cloud);
    }

    fn reached(&self, cloud: &[Vec3]) -> Vec<bool> {
        let mut hit = vec![false; self.position.len()];
        for p in cloud {
            self.near(*p, 1.0, |i, _| hit[i] = true);
        }
        hit
    }

    fn near(&self, p: Vec3, radius: f32, mut f: impl FnMut(usize, f32)) {
        let c = cell(p);
        let k = (radius / CELL_MM).ceil() as i32;
        for x in -k..=k {
            for y in -k..=k {
                for z in -k..=k {
                    if let Some(&i) = self.cells.get(&[c[0] + x, c[1] + y, c[2] + z]) {
                        let d = self.position[i].distance(p);
                        if d <= radius {
                            f(i, d);
                        }
                    }
                }
            }
        }
    }

    pub fn judge(&self, cloud: &[Vec3]) -> SurfaceError {
        let chunks: Vec<&[Vec3]> = cloud.chunks(4096).collect();
        let parts = par_map(chunks.len(), threads(), |c| {
            let (mut off, mut far) = (Vec::new(), 0usize);
            for p in chunks[c] {
                // A wider search only where the narrow one finds nothing.
                let mut best = None::<(usize, f32)>;
                for radius in [1.0, 3.0] {
                    self.near(*p, radius, |i, d| {
                        if best.is_none_or(|(_, b)| d < b) {
                            best = Some((i, d));
                        }
                    });
                    if best.is_some() {
                        break;
                    }
                }
                match best {
                    Some((i, _)) if self.kept[i] => off.push((*p - self.position[i]).dot(self.normal[i]).abs() as f64),
                    Some(_) => {}
                    None => far += 1,
                }
            }
            (off, far)
        });
        let far = parts.iter().map(|p| p.1).sum::<usize>();
        let mut off: Vec<f64> = parts.into_iter().flat_map(|p| p.0).collect();
        off.sort_by(f64::total_cmp);
        let at = |q: usize| if off.is_empty() { f64::NAN } else { off[(off.len() - 1) * q / 100] };
        let reached = self.reached(cloud);
        let kept = self.kept.iter().filter(|k| **k).count();
        let covered = reached.iter().zip(&self.kept).filter(|(r, k)| **r && **k).count();
        SurfaceError {
            median: at(50),
            p95: at(95),
            coverage: covered as f64 / kept.max(1) as f64,
            far: far as f64 / cloud.len().max(1) as f64,
            points: cloud.len(),
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct SurfaceError {
    /// Distance along the reference normal, mm.
    pub median: f64,
    pub p95: f64,
    /// Share of the kept reference cells with a point within 1 mm.
    pub coverage: f64,
    /// Share of points with no reference surface within 3 mm.
    pub far: f64,
    pub points: usize,
}

/// A fused cloud in the scene frame.
pub fn placed(points: &[Point3D], fit: &Rigid) -> Vec<Vec3> {
    points.iter().map(|p| fit.apply(Vec3::from(p.position).as_dvec3()).as_vec3()).collect()
}
