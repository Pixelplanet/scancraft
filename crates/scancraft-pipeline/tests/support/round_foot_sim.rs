//! Simulated turntable passes of a part with a wide round foot, on a turntable whose rim may be out
//! of view: the foot's top looks like a turntable's disc. Depth is ray-traced with 0.25 mm of noise;
//! the stickers are given to the marker tracker as found (0.05 mm across the ray, more along it),
//! which is much faster than drawing and searching infrared images.
//!
//! Turntable frame: z = 0 is the turntable's top, the axis is x = y = 0.
#![allow(dead_code)]

use glam::{Mat3, Quat, Vec2, Vec3};
use scancraft_core::{DepthMap, IrImages, PinholeIntrinsics, RgbImage, SensorFrame, Transform};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_markers::{DotState, FrameDetection, Marker3D, StoredMarkerMap};
use scancraft_pipeline::{pipeline_with, GlobalMarkerStep, PipelineOptions, PreparedFrame, PreparedPose, TurntableRegion};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

const W: usize = 400;
const H: usize = 320;
const NEAR_MM: f32 = 250.0;
const FAR_MM: f32 = 500.0;

pub fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Marker,
    /// Global Marker without a stored map: the same growing map, every observation kept.
    MapOnTheWay,
    /// Global Marker against a stored map of all turning stickers at their true places.
    StoredMap,
}

#[derive(Debug, Clone, Copy)]
pub struct Scene {
    /// Radius and height of the foot; the body on it is a cylinder standing off its centre.
    pub foot: (f32, f32),
    pub body: (f32, f32),
    /// Radius and height of the turntable. A radius over 200 mm has no rim in view.
    pub platter: (f32, f32),
    /// Stickers on the foot, on the turntable beside it and on the still table.
    pub stickers: (usize, usize, usize),
    pub step_deg: f32,
    /// The turntable starts to turn in this frame.
    pub starts_at: usize,
    pub held: bool,
    pub frames: usize,
    pub seed: u64,
}

impl Scene {
    pub fn new(foot: (f32, f32), stickers: (usize, usize, usize), held: bool, seed: u64) -> Self {
        Self { foot, body: (28.0, 60.0), platter: (260.0, 8.0), stickers, step_deg: 2.0, starts_at: 0, held, frames: 90, seed }
    }
}

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn uniform(&mut self) -> f32 {
        ((self.next() >> 40) as f32 + 0.5) / (1u64 << 24) as f32
    }

    fn normal(&mut self) -> f32 {
        (-2.0 * self.uniform().ln()).sqrt() * (std::f32::consts::TAU * self.uniform()).cos()
    }
}

/// Nearest hit with an upright cylinder.
fn cylinder(o: Vec3, d: Vec3, centre: Vec2, radius: f32, bottom: f32, top: f32) -> f32 {
    let (p, q) = (o.truncate() - centre, d.truncate());
    let (a, b, c) = (q.length_squared(), p.dot(q), p.length_squared() - radius * radius);
    let mut best = f32::INFINITY;
    let root = b * b - a * c;
    if a > 1e-9 && root >= 0.0 {
        let t = (-b - root.sqrt()) / a;
        if t > 0.0 && (bottom..=top).contains(&(o.z + t * d.z)) {
            best = t;
        }
    }
    let t = (top - o.z) / d.z;
    if t > 0.0 && (p + q * t).length() <= radius {
        best = best.min(t);
    }
    best
}

impl Scene {
    fn body_centre(&self) -> Vec2 {
        Vec2::new(4.0, 3.0)
    }

    /// Distance along the ray (turntable frame, `wall`: a point and the normal of the wall there).
    fn trace(&self, o: Vec3, d: Vec3, wall: (Vec3, Vec3)) -> f32 {
        let (foot, body) = (self.foot, self.body);
        let still_table = if d.z < 0.0 { (-self.platter.1 - o.z) / d.z } else { f32::INFINITY };
        let at_wall = wall.1.dot(wall.0 - o) / wall.1.dot(d);
        [
            cylinder(o, d, Vec2::ZERO, foot.0, 0.0, foot.1),
            cylinder(o, d, self.body_centre(), body.0, foot.1, foot.1 + body.1),
            cylinder(o, d, Vec2::ZERO, self.platter.0, -self.platter.1, 0.0),
            if at_wall > 0.0 { at_wall } else { f32::INFINITY },
            still_table,
        ]
        .into_iter()
        .fold(f32::INFINITY, f32::min)
    }

    /// The turning stickers (foot first) and the still ones (at turn 0), turntable frame.
    pub fn sticker_places(&self) -> (Vec<Vec3>, Vec<Vec3>) {
        let mut rng = Rng(self.seed.wrapping_mul(7919));
        let mut ring = |count: usize, from: f32, to: f32, z: f32| {
            let mut out: Vec<Vec3> = Vec::new();
            for k in 0..count * 40 {
                if out.len() == count {
                    break;
                }
                // Spread around the axis, but not evenly: an even ring fits itself at other turns.
                let angle = (out.len() as f32 + 0.8 * rng.uniform() + 0.01 * k as f32) * std::f32::consts::TAU / count as f32;
                let p = (Vec2::from_angle(angle) * (from + (to - from) * rng.uniform())).extend(z);
                if out.iter().all(|q| q.distance(p) > 12.0) {
                    out.push(p);
                }
            }
            out
        };
        let mut turning = ring(self.stickers.0, (self.body.0 + 12.0).max(self.foot.0 - 30.0), self.foot.0 - 8.0, self.foot.1);
        let out = (self.platter.0 - 8.0).min(self.foot.0 + 45.0);
        turning.extend(ring(self.stickers.1, self.foot.0 + 12.0, out, 0.0));
        let still = ring(self.stickers.2, self.platter.0 + 12.0, self.platter.0 + 60.0, -self.platter.1);
        (turning, still)
    }

    /// Turn of the turntable, radians, and room <- sensor in frame `i`.
    fn place(&self, i: usize) -> (f32, Transform) {
        let t = i as f32;
        let sway = |amount: f32, period: f32| if self.held { amount * (std::f32::consts::TAU * t / period + self.seed as f32).sin() } else { 0.0 };
        let (yaw, elevation, distance) = (sway(15.0, 90.0).to_radians(), (33.0 + sway(6.0, 153.0)).to_radians(), 345.0 + sway(15.0, 207.0));
        let target = Vec3::new(0.0, 0.0, 25.0);
        let eye = target + distance * Vec3::new(elevation.cos() * yaw.sin(), -elevation.cos() * yaw.cos(), elevation.sin());
        let forward = (target - eye).normalize();
        let right = forward.cross(Vec3::Z).normalize();
        let axes = Mat3::from_cols(right, forward, right.cross(forward));
        ((self.step_deg * i.saturating_sub(self.starts_at) as f32).to_radians(), Transform::from_rotation_translation(Quat::from_mat3(&axes), eye))
    }

    /// Turntable <- sensor in frame `i`.
    pub fn truth(&self, i: usize) -> Transform {
        let (turn, room) = self.place(i);
        compose(&Transform::from_rotation_translation(Quat::from_rotation_z(-turn), Vec3::ZERO), &room)
    }

    /// Frame `i`: the depth image and the stickers found.
    pub fn render(&self, i: usize) -> (SensorFrame, FrameDetection) {
        let k = PinholeIntrinsics { fx: 409.0, fy: 409.0, cx: W as f32 / 2.0, cy: H as f32 / 2.0 };
        let (turn, pose) = (self.place(i).0, self.truth(i));
        let to_table = Quat::from_rotation_z(-turn);
        let wall = (to_table * Vec3::new(0.0, 270.0, 0.0), to_table * -Vec3::Y);
        let mut rng = Rng(self.seed.wrapping_mul(0x1000_0000_01B3) ^ (i as u64 + 1).wrapping_mul(0x9E37_79B9));
        let mut data = vec![0u16; W * H];
        for (at, z) in data.iter_mut().enumerate() {
            let (u, v) = ((at % W) as f32, (at / W) as f32);
            let ray = pose.rotation * Vec3::new((u - k.cx) / k.fx, 1.0, -(v - k.cy) / k.fy);
            let depth = self.trace(pose.translation, ray, wall) + 0.25 * rng.normal();
            if (NEAR_MM..FAR_MM).contains(&depth) {
                *z = (depth * 20.0).round() as u16;
            }
        }
        let (turning, still) = self.sticker_places();
        let still = still.into_iter().map(|p| to_table * p);
        let from_table = pose.inverse();
        let (mut markers, mut dots) = (Vec::new(), Vec::new());
        for p in turning.into_iter().chain(still) {
            let s = from_table.transform_point3(p);
            let to_sticker = p - pose.translation;
            let (x, y) = (k.cx + k.fx * s.x / s.y, k.cy - k.fy * s.z / s.y);
            let in_view = (4.0..W as f32 - 4.0).contains(&x) && (4.0..H as f32 - 4.0).contains(&y) && s.y < FAR_MM;
            if !in_view || self.trace(pose.translation, to_sticker, wall) < 0.995 || rng.uniform() < 0.03 {
                continue;
            }
            let ray = s.normalize();
            let across = ray.any_orthonormal_vector();
            let noise = across * (0.05 * rng.normal()) + ray.cross(across) * (0.05 * rng.normal()) + ray * (0.05 * rng.normal() * s.y / 118.0);
            let left = Vec2::new(x, y);
            markers.push(Marker3D { position: s + noise, left, right: left, epipolar_error: 0.0, diameter_mm: 6.0 });
            dots.push(DotState { x, y, radius: 4.0, triangulated: true, tracking: false, fixed: false });
        }
        let detection = FrameDetection {
            marker_dots: (0..dots.len()).map(Some).collect(),
            detected_left: dots.len(),
            detected_right: dots.len(),
            markers,
            dots,
            image_size: (W as u32, H as u32),
            right_cx_offset: 0.0,
            fingerprint: i as u64 + 1,
        };
        let mut frame = SensorFrame::new(i as u64 + 1, 66 * (i as u64 + 1));
        let mut depth = DepthMap::new(W as u32, H as u32, 0.05, data);
        depth.intrinsics = Some(k);
        frame.depth = Some(depth);
        let blank = || RgbImage { width: 8, height: 8, channels: 3, data: vec![0; 192] };
        frame.ir = Some(IrImages { left: blank(), right: Some(blank()), rectified: true, rig: None });
        (frame, detection)
    }
}

#[derive(Debug, Default, Clone)]
pub struct Outcome {
    pub tracked: usize,
    pub lost: usize,
    /// Tracked frames more than 1 degree or 5 mm off, and the largest turn error.
    pub bad: usize,
    pub worst_deg: f32,
    /// Share of the foot's surface over 1 mm that the depth images showed (5 degree sectors of its
    /// side and of the outer 15 mm of its top) and that is in the cloud at its place.
    pub foot: f32,
    /// Height of the region's plane over the turntable: first and last.
    pub plane: (f32, f32),
    /// The last region keeps something below its plane.
    pub base: bool,
    /// Turning and still stickers in the pass's marker map.
    pub map: (usize, usize),
}

/// Sector of the foot's side or outer top a point (turntable frame) lies in.
fn foot_sector(scene: &Scene, p: Vec3) -> Option<usize> {
    let (r, h) = scene.foot;
    let from_axis = p.truncate().length();
    let side = (from_axis - r).abs() < 1.5 && (1.0..h - 1.0).contains(&p.z);
    let top = (r - 15.0..r - 2.0).contains(&from_axis) && (p.z - h).abs() < 1.0;
    let sector = (p.y.atan2(p.x).to_degrees().rem_euclid(360.0) / 5.0) as usize % 72;
    (side || top).then_some(sector + if top { 72 } else { 0 })
}

pub fn run(scene: &Scene, mode: Mode) -> Outcome {
    let config = ScanConfig {
        light: LightSource::FullFieldHd,
        tracking: if mode == Mode::Marker { TrackingMode::Marker } else { TrackingMode::GlobalMarker },
        turntable_mode: TurntableMode::TurntableContinuous,
        color_texture: false,
        ..ScanConfig::default()
    };
    let (turning, _) = scene.sticker_places();
    let global_markers = match mode {
        Mode::StoredMap => {
            let origin = scancraft_markers::MapOrigin::Imported { file: "true.mkf".into() };
            GlobalMarkerStep::Track(StoredMarkerMap::from_markers("true", origin, turning.iter().map(|p| (*p, 6.0))).map)
        }
        _ => GlobalMarkerStep::Build,
    };
    let options = PipelineOptions { global_markers, ..PipelineOptions::default() };
    let mut pipeline = pipeline_with(&config, NEAR_MM, FAR_MM, &options).expect("a marker pipeline");
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 1.0, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let mut out = Outcome::default();
    // Turntable frame <- tracker frame, from the first tracked frame (a stored map: known).
    let mut to_table = (mode == Mode::StoredMap).then(Transform::default);
    let mut shown = [0usize; 144];
    let mut plane: Option<(f32, f32)> = None;
    for i in 0..scene.frames {
        let truth = scene.truth(i);
        let (frame, detection) = scene.render(i);
        let depth = frame.depth.as_ref().expect("depth").to_point_cloud(NEAR_MM, FAR_MM);
        let prepared = PreparedFrame { geometry_prepared: false, geometry: None, pose: Some(PreparedPose::Markers(detection)) };
        let status = pipeline.process_prepared(&frame, prepared, &mut tracker);
        if let Some(region) = pipeline.turntable_region() {
            let z = height_at_axis(&region, &scene.place(0).1);
            plane = Some((plane.map_or(z, |p| p.0), z));
            out.base = region.base.is_some();
        }
        let Some(status) = status else { continue };
        match status.state {
            TrackingState::Lost => out.lost += 1,
            TrackingState::Idle => {}
            _ => {
                out.tracked += 1;
                let tie = *to_table.get_or_insert_with(|| compose(&truth, &status.current_pose.inverse()));
                let got = compose(&tie, &status.current_pose);
                let turn = got.rotation.angle_between(truth.rotation).to_degrees();
                out.worst_deg = out.worst_deg.max(turn);
                out.bad += usize::from(turn > 1.0 || got.translation.distance(truth.translation) > 5.0);
                for p in depth.points.iter().step_by(3) {
                    if let Some(s) = foot_sector(scene, truth.transform_point3(Vec3::from(p.position))) {
                        shown[s] += 1;
                    }
                }
            }
        }
    }
    pipeline.flush_deferred(&mut tracker);
    tracker.flush();
    let to_table = to_table.unwrap_or_default();
    let mut fused = [0usize; 144];
    for p in tracker.fused_points() {
        if let Some(s) = foot_sector(scene, to_table.transform_point3(Vec3::from(p.position))) {
            fused[s] += 1;
        }
    }
    let seen = shown.iter().filter(|n| **n >= 100).count();
    out.foot = shown.iter().zip(&fused).filter(|(s, f)| **s >= 100 && **f >= 5).count() as f32 / seen.max(1) as f32;
    out.plane = plane.unwrap_or((f32::NAN, f32::NAN));
    if let Some((map, _)) = pipeline.marker_handles() {
        let map = map.lock().unwrap().positions();
        let on = map.iter().filter(|p| turning.iter().any(|t| t.distance(to_table.transform_point3(**p)) < 3.0)).count();
        out.map = (on, map.len() - on);
    }
    out
}

/// Height of the region's plane over the turntable's top at the axis (`room`: the first frame's
/// pose; the region stands in that frame).
fn height_at_axis(region: &TurntableRegion, room: &Transform) -> f32 {
    let (normal, centre) = (room.rotation * region.normal, room.transform_point3(region.center));
    normal.dot(centre) / normal.z
}

pub fn print(name: &str, scene: &Scene, mode: Mode, o: &Outcome) {
    println!(
        "{name} {mode:?} foot {:.0}x{:.0} on {:.0} stickers {:?} {} seed {}: tracked {} lost {} bad {} worst {:.1} deg | foot kept {:.0} % | plane {:.1} -> {:.1} base {} | map {}+{}",
        scene.foot.0, scene.foot.1, scene.platter.0, scene.stickers, if scene.held { "held" } else { "tripod" }, scene.seed,
        o.tracked, o.lost, o.bad, o.worst_deg, 100.0 * o.foot, o.plane.0, o.plane.1, o.base, o.map.0, o.map.1
    );
}
