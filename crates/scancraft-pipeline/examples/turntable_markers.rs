//! Turntable passes with marker stickers on the turntable AND on the static table it stands on
//! (two rigid marker sets in view), on the simulator's turntable scene (`scancraft_driver::mock`,
//! `MockMotion::table_markers`, `MockMotion::sway`). No scanner is opened: frames come from
//! `MockDevice::scan_frame`.
//!
//! For each scanner (on a tripod / held and swaying while the turntable turns), each marker set
//! (turntable only / turntable + table) and each Motion setting (Handheld, Turntable) the pass is
//! run through `pipeline_with` with every tracking mode (Marker, Global Marker without a map,
//! Feature, Color on Full-field HD; Marker on a Cross Lines stand-in), and the poses are compared
//! with the simulator's truth (the sensor in the turntable's frame, relative to the first tracked
//! frame). Then the Global Marker workflow: a marker map captured while the turntable turns, and
//! step 2 against that map and against the true turntable-only map.
//!
//! `cargo run --release -p scancraft-pipeline --example turntable_markers [frames] [scenarios] [filter]`
//! (frames: default 91; scenarios: comma separated `tripod|held-<table markers>[-s<frames per
//! turn step>][-d<degrees a frame>][-usb]`, e.g. `tripod-26-d0.26` (the real turntable over
//! Wi-Fi, 1.7 deg/s at 6.5 fps; USB 0.14, laser modes 0.06) or `held-13-d0.14-usb` (USB depth
//! timing); filter: substrings of the case name separated by `|`). `TRACE=1` prints every frame.

use glam::{Quat, Vec3};
use scancraft_core::{DepthMap, SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion, MockSway, MOCK_MARKERS, MOCK_TABLE_MARKERS};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_markers::{MarkerMap, StoredMarkerMap};
use scancraft_pipeline::{pipeline_with, DepthSource, FrameGeometry, GlobalMarkerStep, PassPipeline, PipelineOptions, TurntableFilter};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

const MIN_MM: f32 = 250.0;
const MAX_MM: f32 = 500.0;

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

/// Stand-in for laser lines: the depth image's points on a cross of two 4 px wide diagonal lines
/// (a few hundred points, sparse like a laser frame; the real lines are not simulated).
struct CrossStandIn;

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
        let cloud = lines.to_point_cloud(MIN_MM, MAX_MM);
        Some(FrameGeometry { cloud, depth: None, depth_cropped: false })
    }

    fn pose_led(&self) -> bool {
        true
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Light {
    FullField,
    CrossLines,
}

struct Outcome {
    tracked: usize,
    /// Tracked frames more than 1 deg or 5 mm off the truth.
    bad: usize,
    lost: usize,
    idle: usize,
    max_rot: f32,
    max_trans: f32,
    /// Measured turn of the object between the first and last tracked frame, and the truth.
    turn: (f32, f32),
    /// Fused points (turntable frame).
    points: Vec<Vec3>,
    /// Marker map in the turntable frame, if a marker tracker ran.
    map: Vec<Vec3>,
    region: bool,
}

trait Report {
    fn marker_tracker_report(&self) -> String;
}

impl Report for PassPipeline {
    /// The marker tracker's last frame: markers triangulated, inliers, RMS, hint, far, map size.
    fn marker_tracker_report(&self) -> String {
        let Some(m) = self.pose.as_ref().and_then(|p| p.marker_tracker()) else { return String::new() };
        let r = m.report();
        let split = r.split.map_or(String::new(), |s| format!(" | table {} turntable {} scene {} moved {} ({:.1} mm {:.2} deg) relabelled {}", s.static_markers, s.object_markers, s.scene_size, s.scanner_moved, s.scene_shift_mm, s.scene_turn_deg, s.relabelled));
        format!(" | markers {} inl {} rms {:.2} {:?} far {} map {}{split}", r.triangulated, r.inliers, r.rms_mm, r.hint, r.relocalized, r.map_size)
    }
}

fn tracker() -> Tracker {
    Tracker::with_config(TrackerConfig { fusion_voxel_mm: 1.0, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() })
}

fn run_pipeline(mut pipeline: PassPipeline, frames: &[SensorFrame], truth: &[Transform]) -> Outcome {
    let mut tracker = tracker();
    let (mut tracked, mut bad, mut lost, mut idle) = (0, 0, 0, 0);
    let mut first: Option<(Transform, Transform)> = None;
    let (mut max_rot, mut max_trans) = (0.0f32, 0.0f32);
    let mut last: Option<(Transform, Transform)> = None;
    for (frame, t) in frames.iter().zip(truth) {
        let Some(status) = pipeline.process(frame, &mut tracker) else {
            idle += 1;
            continue;
        };
        match status.state {
            TrackingState::Lost => {
                lost += 1;
                if std::env::var_os("TRACE").is_some() {
                    println!("  frame {:>3}: lost{}", frame.frame_index, pipeline.marker_tracker_report());
                }
                continue;
            }
            TrackingState::Idle => {
                idle += 1;
                if std::env::var_os("TRACE").is_some() {
                    println!("  frame {:>3}: idle{}", frame.frame_index, pipeline.marker_tracker_report());
                }
                continue;
            }
            _ => {}
        }
        tracked += 1;
        let (t0, p0) = *first.get_or_insert((*t, status.current_pose));
        let want = compose(&t0.inverse(), t);
        let got = compose(&p0.inverse(), &status.current_pose);
        let (rot, trans) = (want.rotation.angle_between(got.rotation).to_degrees(), (want.translation - got.translation).length());
        max_rot = max_rot.max(rot);
        max_trans = max_trans.max(trans);
        if rot > 1.0 || trans > 5.0 {
            bad += 1;
        }
        if std::env::var_os("TRACE").is_some() {
            let report = pipeline.marker_tracker_report();
            println!(
                "  frame {:>3}: truth turn {:>6.1} got {:>6.1} | err {rot:>5.2} deg {trans:>6.1} mm | {:?}{report}",
                frame.frame_index,
                want.rotation.angle_between(Quat::IDENTITY).to_degrees(),
                got.rotation.angle_between(Quat::IDENTITY).to_degrees(),
                status.state
            );
        }
        last = Some((want, got));
    }
    if std::env::var_os("TRACE").is_some() {
        if let Some(r) = pipeline.turntable_region() {
            // In the turntable frame (truth of the first frame): the disc top is z = 0.
            let t = MockDevice::scan_truth(&ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() }, &MockMotion::default(), 1);
            println!("  region: normal {:.3?} offset-centre {:.1?} radius {:.0} height {:.0}", t.rotation * r.normal, t.transform_point3(r.center), r.radius_mm, r.height_mm);
        }
    }
    let Some((t0, p0)) = first else {
        return Outcome { tracked, bad, lost, idle, max_rot: f32::NAN, max_trans: f32::NAN, turn: (0.0, 0.0), points: Vec::new(), map: Vec::new(), region: false };
    };
    let to_turntable = compose(&t0, &p0.inverse());
    let points = tracker.fused_points().iter().map(|p| to_turntable.transform_point3(Vec3::from(p.position))).collect();
    let map = pipeline.marker_handles().map(|(m, _)| m.lock().unwrap().positions().into_iter().map(|p| to_turntable.transform_point3(p)).collect()).unwrap_or_default();
    let turn = last.map_or((0.0, 0.0), |(want, got)| {
        // The turn about the turntable axis: the object's rotation seen by the sensor.
        (got.rotation.angle_between(Quat::IDENTITY).to_degrees(), want.rotation.angle_between(Quat::IDENTITY).to_degrees())
    });
    Outcome { tracked, bad, lost, idle, max_rot, max_trans, turn, points, map, region: pipeline.turntable_region().is_some() }
}

/// The simulator's vase radius at height `z` and angle `angle` (turntable frame; `mock.rs`).
fn vase_radius(z: f32, angle: f32) -> f32 {
    let dz = z - 55.0;
    let contour = 32.0 + 9.0 * (dz * 0.055).cos() - (dz * 0.015).powi(2) * 8.0;
    (contour + 2.5 * (6.0 * angle).sin()).max(14.0)
}

fn near_other_object(p: Vec3) -> bool {
    (p.x - 66.0).hypot(p.y - 14.0) < 25.0 || (p.x + 62.0).hypot(p.y + 14.0) < 30.0
}

/// (fused points off the turntable / all, vase side median distance to the truth, 95 %).
fn surface_stats(points: &[Vec3]) -> (f32, f32, f32) {
    if points.is_empty() {
        return (f32::NAN, f32::NAN, f32::NAN);
    }
    let table = points.iter().filter(|p| p.z < -3.0 || p.x.hypot(p.y) > 107.0).count() as f32 / points.len() as f32;
    let mut off: Vec<f32> = points
        .iter()
        .filter(|p| (15.0..105.0).contains(&p.z) && p.x.hypot(p.y) < 47.0 && !near_other_object(**p))
        .map(|p| (p.x.hypot(p.y) - vase_radius(p.z, p.y.atan2(p.x))).abs())
        .collect();
    if off.len() < 50 {
        return (table, f32::NAN, f32::NAN);
    }
    off.sort_by(f32::total_cmp);
    (table, off[off.len() / 2], off[off.len() * 95 / 100])
}

/// Map markers on a true turntable sticker (within 2 mm, turntable frame) and the others.
fn map_stats(map: &[Vec3]) -> (usize, usize) {
    let on = map.iter().filter(|p| MOCK_MARKERS.iter().any(|m| Vec3::new(m[0], m[1], 0.0).distance(**p) <= 2.0)).count();
    (on, map.len() - on)
}

fn print_row(name: &str, o: &Outcome) {
    let (table, median, p95) = surface_stats(&o.points);
    let map = if o.map.is_empty() { "-".to_string() } else { let (on, off) = map_stats(&o.map); format!("{on}+{off}") };
    println!(
        "{name:<44} tracked {:>3} bad {:>3} lost {:>3} idle {:>3} | err {:>6.2} deg {:>7.1} mm | turn {:>6.1} of {:>6.1} | pts {:>7} table {:>5.1} % vase {:>5.2}/{:>5.2} mm | map {map:>6} | region {}",
        o.tracked,
        o.bad,
        o.lost,
        o.idle,
        o.max_rot,
        o.max_trans,
        o.turn.0,
        o.turn.1,
        o.points.len(),
        table * 100.0,
        median,
        p95,
        o.region
    );
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let n: u64 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(91);
    // Scenarios: `tripod|held`-<table markers>[-s<frames per turn step>], comma separated.
    let scenarios = args.get(2).cloned().unwrap_or_else(|| "tripod-0,tripod-13,held-0,held-13".into());
    let filter = args.get(3).cloned().unwrap_or_default();
    let render = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, tracking: TrackingMode::Marker, color_texture: true, ..ScanConfig::default() };
    println!("frames {n}; bad = frames more than 1 deg / 5 mm off; map = markers on a true turntable sticker + others; vase = median / 95 % distance of the fused vase side to the truth");
    for set in scenarios.split(',') {
        let parts: Vec<&str> = set.split('-').collect();
        let held = parts[0] == "held";
        let table_markers: usize = parts.get(1).and_then(|s| s.parse().ok()).unwrap_or(0);
        let turn_every: u64 = parts.iter().skip(2).find_map(|s| s.strip_prefix('s')).and_then(|s| s.parse().ok()).unwrap_or(0);
        let degrees: f32 = parts.iter().skip(2).find_map(|s| s.strip_prefix('d')).and_then(|s| s.parse().ok()).unwrap_or(2.0);
        let usb = parts.iter().skip(2).any(|s| *s == "usb");
        let motion = MockMotion { turntable_step_rad: degrees.to_radians(), table_markers, turn_every, sway: held.then(MockSway::default), ..MockMotion::default() };
        let frames: Vec<SensorFrame> = (1..=n).map(|i| MockDevice::scan_frame(&render, &motion, i)).collect();
        let truth: Vec<Transform> = (1..=n).map(|i| MockDevice::scan_truth(&render, &motion, i)).collect();
        // Which markers the detector triangulates, by the truth: on a turntable sticker or not.
        let detect = scancraft_markers::MarkerDetection::new(Default::default(), Some(scancraft_driver::mock::MOCK_RIGHT_CX_OFFSET));
        let counts: Vec<(usize, usize)> = frames
            .iter()
            .zip(&truth)
            .step_by(10)
            .filter_map(|(f, t)| detect.detect(f).map(|d| d.markers.iter().map(|m| t.transform_point3(m.position)).collect::<Vec<_>>()))
            .map(|w| map_stats(&w))
            .collect();
        println!("{set}: triangulated markers every 10th frame (turntable + other): {counts:?} ({} table stickers in the scene)", table_markers.min(MOCK_TABLE_MARKERS.len()));
        for motion_setting in [TurntableMode::HandheldFreeform, TurntableMode::TurntableContinuous] {
            for (tracking, light) in [
                (TrackingMode::Marker, Light::FullField),
                (TrackingMode::GlobalMarker, Light::FullField),
                (TrackingMode::Feature, Light::FullField),
                (TrackingMode::Color, Light::FullField),
                (TrackingMode::Marker, Light::CrossLines),
            ] {
                let name = format!(
                    "{set} {} {:?} {}",
                    if motion_setting == TurntableMode::HandheldFreeform { "Handheld" } else { "Turntable" },
                    tracking,
                    if light == Light::FullField { "FF" } else { "Cross" }
                );
                if !filter.is_empty() && !filter.split('|').any(|f| name.contains(f)) {
                    continue;
                }
                let config = ScanConfig {
                    light: if light == Light::FullField { LightSource::FullFieldHd } else { LightSource::CrossLines },
                    tracking,
                    turntable_mode: motion_setting,
                    color_texture: false,
                    ..ScanConfig::default()
                };
                let options = PipelineOptions { transport: usb.then(usb_transport), ..PipelineOptions::default() };
                let mut pipeline = match pipeline_with(&config, MIN_MM, MAX_MM, &options) {
                    Ok(p) => p,
                    Err(e) => {
                        println!("{name}: no pipeline: {e}");
                        continue;
                    }
                };
                if light == Light::CrossLines {
                    pipeline.depth = if motion_setting == TurntableMode::HandheldFreeform {
                        Box::new(CrossStandIn)
                    } else {
                        Box::new(TurntableFilter::new(Box::new(CrossStandIn), options.turntable.clone()))
                    };
                }
                let o = run_pipeline(pipeline, &frames, &truth);
                print_row(&name, &o);
            }
        }
        // Global Marker workflow: a marker map captured while the turntable turns, then step 2.
        if filter.is_empty() || filter.split('|').any(|f| "GM workflow".contains(f)) {
            global_marker(set, &frames, &truth);
        }
    }
}

fn usb_transport() -> scancraft_driver::DeviceTransport {
    scancraft_driver::DeviceTransport::Usb { vid: 0, pid: 0, serial: None, control_interface: 0, stream_endpoint: 0 }
}

fn global_marker(set: &str, frames: &[SensorFrame], truth: &[Transform]) {
    let config = ScanConfig { tracking: TrackingMode::GlobalMarker, turntable_mode: TurntableMode::TurntableContinuous, color_texture: false, ..ScanConfig::default() };
    let options = PipelineOptions { global_markers: GlobalMarkerStep::CaptureMap, ..PipelineOptions::default() };
    let mut pipeline = pipeline_with(&config, MIN_MM, MAX_MM, &options).unwrap();
    let mut tracker = tracker();
    let (map, observations) = pipeline.marker_handles().unwrap();
    let mut fixed = 0;
    let mut first: Option<(Transform, Transform)> = None;
    for (frame, t) in frames.iter().zip(truth) {
        if let Some(s) = pipeline.markers_only(frame, &mut tracker) {
            if s.state == TrackingState::Tracking {
                fixed += 1;
                first.get_or_insert((*t, s.current_pose));
            }
        }
    }
    let (stored, report) = StoredMarkerMap::captured("turntable", &map, &observations);
    let in_turntable: Vec<Vec3> = match first {
        Some((t0, p0)) => stored.map.positions().into_iter().map(|p| compose(&t0, &p0.inverse()).transform_point3(p)).collect(),
        None => Vec::new(),
    };
    let (on, off) = map_stats(&in_turntable);
    println!(
        "{set} GlobalMarker step 1 (map capture on the turning turntable): {fixed} of {} frames fixed; map {} markers ({on} on turntable stickers, {off} other), refine {:.3} -> {:.3} mm, {} pruned, usable {}",
        frames.len(),
        stored.len(),
        report.rms_before_mm,
        report.rms_after_mm,
        report.pruned,
        stored.usable()
    );
    // Step 2 with the captured map and with the true turntable-only map.
    let mut ideal = MarkerMap::new();
    for m in MOCK_MARKERS {
        ideal.add(Vec3::new(m[0], m[1], 0.0), 6.0);
    }
    for (label, m) in [("captured map", stored.map.clone()), ("true turntable map", ideal)] {
        for motion_setting in [TurntableMode::HandheldFreeform, TurntableMode::TurntableContinuous] {
            let config = ScanConfig { turntable_mode: motion_setting, ..config.clone() };
            let options = PipelineOptions { global_markers: GlobalMarkerStep::Track(m.clone()), ..PipelineOptions::default() };
            let pipeline = pipeline_with(&config, MIN_MM, MAX_MM, &options).unwrap();
            let o = run_pipeline(pipeline, frames, truth);
            let name = format!("{set} {} GM step 2 / {label}", if motion_setting == TurntableMode::HandheldFreeform { "Handheld" } else { "Turntable" });
            print_row(&name, &o);
        }
    }
}
