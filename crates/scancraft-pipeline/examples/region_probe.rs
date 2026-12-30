//! Region probe: measures the turntable capture region and the final cloud of simulated
//! passes, for `docs/reports/2026-12-29-turntable-region.md` (open-issues 4.16 and 4.28).
//!
//! `region_probe [--only SUBSTRING] [--seeds LIST] [--speeds LIST] [--jobs N]`
//!
//! Every run prints one line, fields separated by `|`:
//! `scene|tracking|light|seed|deg/frame|switch-frame centre-x centre-y plane-z tilt radius
//! tracked lost bad part% platter% background% coverage%`
//!
//! The region is printed in the turntable frame (the disc at the origin, the wall at
//! y = `wall_y_mm`): centre x/y, the plane's height over the disc top, its tilt from horizontal
//! and the cylinder radius. `switch-frame` > 1 emulates an Auto pass whose turntable switch
//! happened at that frame: the frames before it are not fed, so the filter pools its first
//! frames from there (the region estimate depends only on the pooled frames).
//!
//! Shares classify the fused cloud (in the turntable frame) against the simulator's exact
//! geometry: part = on the objects, platter = on the disc, background = everything else (the
//! static table and wall, and part surface fused in a wrong place). Coverage is the share of
//! the part's visible surface cells (2 mm, seen in at least 3 clean truth views) with a fused
//! point within 1.5 mm.

#[path = "track_bench/metrics.rs"]
mod metrics;
#[path = "track_bench/noise.rs"]
mod noise;

use glam::{DVec3, Vec3};
use scancraft_core::Transform;
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{pipeline_with, PipelineOptions, TurntableRegion};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

/// A frame is misplaced when it is farther off than this (the tracking benchmark's limits).
const BAD_DEG: f64 = 1.0;
const BAD_MM: f64 = 5.0;

#[derive(Clone, Copy)]
struct Spec {
    name: &'static str,
    motion: MockMotion,
    tracking: TrackingMode,
    light: LightSource,
    seed: u64,
    deg_per_frame: f32,
    frames: u64,
    /// Emulated Auto switch: the pass runs in `TurntableMode::Auto` and the switch is replayed
    /// at this device time (ms), as a Track Again run does (`replay_turntable_at`). `None`: a
    /// turntable pass from the first frame.
    switch_ms: Option<u64>,
    /// The depth window (the app's mode preset; the benchmark's turntable window).
    range: (f32, f32),
}

struct Outcome {
    region: Option<TurntableRegion>,
    tracked: usize,
    lost: usize,
    bad: usize,
    part: usize,
    platter: usize,
    background: usize,
    coverage: f64,
}

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation(
        (a.rotation * b.rotation).normalize(),
        a.rotation * b.translation + a.translation,
    )
}

/// Signed distance to a body with a flat bottom and top whose side is `radial` away (mm).
fn cylinder(radial: f64, z: f64, bottom: f64, top: f64) -> f64 {
    let axial = (bottom - z).max(z - top);
    if radial > 0.0 && axial > 0.0 {
        radial.hypot(axial)
    } else {
        radial.max(axial)
    }
}

/// The simulator's disc (radius 105 mm, z -8..0), turntable frame.
fn disc_distance(p: DVec3) -> f64 {
    cylinder(p.x.hypot(p.y) - 105.0, p.z, -8.0, 0.0)
}

fn box_distance(p: DVec3, centre: DVec3, half: DVec3) -> f64 {
    let q = (p - centre).abs() - half;
    q.max(DVec3::ZERO).length() + q.max_element().min(0.0)
}

/// The simulator's block: half extents (18, 15, 24) at (-62, -14), turned 22 degrees, z 0..48.
fn block_distance(p: DVec3) -> f64 {
    let (s, c) = 22.0f64.to_radians().sin_cos();
    let (x, y) = (p.x + 62.0, p.y + 14.0);
    box_distance(
        DVec3::new(c * x + s * y, -s * x + c * y, p.z),
        DVec3::new(0.0, 0.0, 24.0),
        DVec3::new(18.0, 15.0, 24.0),
    )
}

/// The simulator's vase at `offset`, turntable frame (the profile of `mock.rs`).
fn vase_distance(p: DVec3, offset: [f32; 2], flutes: f64) -> f64 {
    let q = p - DVec3::new(offset[0] as f64, offset[1] as f64, 0.0);
    let r = q.x.hypot(q.y);
    let dz = q.z.clamp(0.0, 115.0) - 55.0;
    let angle = 6.0 * q.y.atan2(q.x);
    let radius = 32.0 + 9.0 * (0.055 * dz).cos() - 8.0 * (0.015 * dz).powi(2) + flutes * angle.sin();
    if radius <= 14.0 {
        return (r - 14.0).max(q.z.max(-q.z).max(0.0) - 0.0_f64.max(115.0 - q.z).max(0.0));
    }
    let by_z = -9.0 * 0.055 * (0.055 * dz).sin() - 16.0 * 0.015 * 0.015 * dz;
    let by_angle = 6.0 * flutes * angle.cos();
    let side = (r - radius) / (1.0 + by_z * by_z + (by_angle / r.max(1.0)).powi(2)).sqrt();
    // Cap the distance at the top and bottom rims.
    let axial = (0.0 - q.z).max(q.z - 115.0);
    if side > 0.0 && axial > 0.0 {
        side.hypot(axial)
    } else {
        side.max(axial)
    }
}

/// Distance to the scene's objects (not the disc, not the static table and wall).
fn part_distance(motion: &MockMotion, p: DVec3) -> f64 {
    let mut d = f64::INFINITY;
    if !motion.smooth_textured_vase {
        d = d.min(cylinder((p.x - 66.0).hypot(p.y - 14.0) - 21.0, p.z, 0.0, 76.0));
        d = d.min(block_distance(p));
    }
    if motion.vase_box_mm[0] > 0.0 {
        let [half, height] = motion.vase_box_mm;
        let centre = DVec3::new(
            motion.vase_offset_mm[0] as f64,
            motion.vase_offset_mm[1] as f64,
            0.5 * height as f64,
        );
        d = d.min(box_distance(
            p,
            centre,
            DVec3::new(half as f64, half as f64, 0.5 * height as f64),
        ));
    } else {
        let flutes = if motion.smooth_textured_vase { 0.0 } else { 2.5 };
        d = d.min(vase_distance(p, motion.vase_offset_mm, flutes));
    }
    d
}

/// The depth window of a light source, as the app's mode preset sets it.
fn window(light: LightSource) -> (f32, f32) {
    match light {
        LightSource::HybridHd => (200.0, 600.0),
        _ => (250.0, 500.0),
    }
}

fn run(spec: &Spec, full_depth: bool, new_defaults: bool) -> Outcome {
    let motion = MockMotion {
        turntable_step_rad: spec.deg_per_frame.to_radians(),
        ..spec.motion
    };
    let config = ScanConfig {
        light: spec.light,
        tracking: spec.tracking,
        turntable_mode: if spec.switch_ms.is_some() {
            TurntableMode::Auto
        } else {
            TurntableMode::TurntableContinuous
        },
        color_texture: spec.tracking == TrackingMode::Color,
        ..ScanConfig::default()
    };
    let (lo, hi) = spec.range;
    let rule = if new_defaults { scancraft_pipeline::turntable_region_full_depth_default(&config) } else { full_depth };
    let options = PipelineOptions { turntable_region_full_depth: rule, ..PipelineOptions::default() };
    let mut pipeline = pipeline_with(&config, lo, hi, &options).unwrap();
    if let Some(ms) = spec.switch_ms {
        pipeline.replay_turntable_at(ms);
    }
    // As the app makes it for a scanner without a working IMU (worker.rs `new_tracker`).
    let mut tracker = Tracker::with_config(TrackerConfig {
        fusion_voxel_mm: config.accuracy.point_pitch_mm(),
        imu_to_sensor: None,
        ..TrackerConfig::default()
    });
    let n = spec.frames as usize;
    let dropped = (spec.seed > 0).then(|| noise::dropped_frames(spec.seed, n));
    // The pass's own first frame: after the emulated switch (pre-switch fusion is rolled back).
    let anchor_from = spec.switch_ms.map_or(1, |ms| {
        (1..=spec.frames)
            .find(|&i| scancraft_driver::mock::frame_timestamp_ms(&motion, i) >= ms)
            .unwrap_or(spec.frames)
    });
    let mut tracked = 0usize;
    let mut lost = 0usize;
    let mut bad = 0usize;
    let mut first: Option<(Transform, Transform)> = None;
    for i in 1..=spec.frames {
        let k = (i - 1) as usize;
        if dropped.as_ref().is_some_and(|d| d[k]) {
            continue;
        }
        let t_frame = std::time::Instant::now();
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        let t_render = t_frame.elapsed();
        if spec.seed > 0 {
            noise::apply(&mut frame, spec.seed, i - 1);
        }
        let Some(status) = pipeline.process(&frame, &mut tracker) else {
            continue;
        };
        if std::env::var_os("PROBE_TRACE").is_some() {
            eprintln!("  frame {i}: render {:.0} ms, process {:.0} ms", t_render.as_millis(), t_frame.elapsed().as_millis());
        }
        if status.state == TrackingState::Lost {
            if i >= anchor_from {
                lost += 1;
            }
            continue;
        }
        if i < anchor_from {
            continue;
        }
        tracked += 1;
        let truth = MockDevice::scan_truth(&config, &motion, i);
        let (t0, p0) = *first.get_or_insert((truth, status.current_pose));
        let want = compose(&t0.inverse(), &truth);
        let got = compose(&p0.inverse(), &status.current_pose);
        let deg = want.rotation.angle_between(got.rotation).to_degrees() as f64;
        let mm = (want.translation - got.translation).length() as f64;
        if deg > BAD_DEG || mm > BAD_MM {
            bad += 1;
        }
    }
    let region = pipeline.turntable_region();
    // Fused points in the turntable frame, anchored at the first tracked frame.
    let (part, platter, background, coverage) = match first {
        Some((t0, p0)) => {
            let to_turntable = compose(&t0, &p0.inverse());
            let points: Vec<DVec3> = tracker
                .fused_points()
                .iter()
                .map(|p| {
                    let q = to_turntable.transform_point3(Vec3::from(p.position));
                    DVec3::new(q.x as f64, q.y as f64, q.z as f64)
                })
                .collect();
            let (mut part, mut platter, mut background) = (0usize, 0usize, 0usize);
            for &p in &points {
                if disc_distance(p).abs() < 1.5 {
                    platter += 1;
                } else if part_distance(&motion, p).abs() < 2.0 {
                    part += 1;
                } else {
                    background += 1;
                }
            }
            let cells = coverage_cells(&config, &motion, spec, lo, hi, anchor_from);
            let cov = if cells.is_empty() {
                f64::NAN
            } else {
                metrics::coverage(&cells, &points)
            };
            (part, platter, background, cov)
        }
        None => (0, 0, 0, f64::NAN),
    };
    Outcome {
        region,
        tracked,
        lost,
        bad,
        part,
        platter,
        background,
        coverage,
    }
}

/// The part surface a pass should cover: 2 mm cells of the objects that at least three clean
/// truth views saw (points above the disc top, on the objects).
fn coverage_cells(config: &ScanConfig, motion: &MockMotion, spec: &Spec, lo: f32, hi: f32, from: u64) -> Vec<DVec3> {
    let n = spec.frames as usize;
    let views = 8.min(n);
    let mut cells: std::collections::HashMap<[i32; 3], (u32, DVec3, u32)> = std::collections::HashMap::new();
    for v in 0..views {
        let k = from as usize - 1 + v * (n - from as usize + 1) / views;
        if k >= n {
            continue;
        }
        let i = k as u64 + 1;
        let frame = MockDevice::scan_frame(config, motion, i);
        let truth = MockDevice::scan_truth(config, motion, i);
        let Some(d) = frame.depth.as_ref().and_then(|d| d.intrinsics.map(|c| (d, c))) else {
            continue;
        };
        let (d, cam) = d;
        let mut seen = std::collections::HashSet::new();
        for y in (0..d.height).step_by(2) {
            for x in (0..d.width).step_by(2) {
                let z = d.data[(y * d.width + x) as usize] as f64 * d.scale_mm as f64;
                if z < lo as f64 || z > hi as f64 {
                    continue;
                }
                let right = (x as f64 - cam.cx as f64) * z / cam.fx as f64;
                let down = (y as f64 - cam.cy as f64) * z / cam.fy as f64;
                let sensor = DVec3::new(right, z, -down);
                let p = {
                    let t = truth;
                    let q = t.rotation * Vec3::new(sensor.x as f32, sensor.y as f32, sensor.z as f32) + t.translation;
                    DVec3::new(q.x as f64, q.y as f64, q.z as f64)
                };
                if p.z <= 1.0 || part_distance(motion, p).abs() > 2.0 {
                    continue;
                }
                let key = [(p.x / 2.0).floor() as i32, (p.y / 2.0).floor() as i32, (p.z / 2.0).floor() as i32];
                let cell = cells.entry(key).or_default();
                cell.0 += u32::from(seen.insert(key));
                cell.1 += p;
                cell.2 += 1;
            }
        }
    }
    let mut out: Vec<([i32; 3], DVec3)> = cells
        .into_iter()
        .filter(|(_, c)| c.0 >= 3)
        .map(|(k, c)| (k, c.1 / c.2 as f64))
        .collect();
    out.sort_by_key(|c| c.0);
    out.into_iter().map(|c| c.1).collect()
}

/// The region in the turntable frame (the sensor stands still; frame 1 looks at angle 0).
fn region_in_turntable(config: &ScanConfig, motion: &MockMotion, region: &TurntableRegion) -> (DVec3, f64, f64, f64) {
    let t = MockDevice::scan_truth(config, motion, 1);
    let n = t.rotation * region.normal;
    let c = t.rotation * region.center + t.translation;
    let offset = region.offset as f64 + n.dot(t.translation) as f64;
    let plane_z = if n.z.abs() > 0.5 { offset / n.z as f64 } else { f64::NAN };
    let tilt = n.angle_between(Vec3::Z).to_degrees() as f64;
    (
        DVec3::new(c.x as f64, c.y as f64, c.z as f64),
        plane_z,
        tilt,
        region.radius_mm as f64,
    )
}

fn scenes() -> Vec<(&'static str, MockMotion)> {
    let base = MockMotion {
        period_ms: 66,
        table_markers: 13,
        ..MockMotion::default()
    };
    let mut out = vec![("std", base)];
    for (name, half) in [("wide95", 95.0f32), ("wide115", 115.0)] {
        out.push((
            name,
            MockMotion {
                vase_box_mm: [half, 60.0],
                ..base
            },
        ));
    }
    out.push(("flat", MockMotion { vase_box_mm: [60.0, 6.0], ..base }));
    out.push(("rim", MockMotion { vase_offset_mm: [75.0, 0.0], ..base }));
    for (name, behind) in [("wall20", 20.0f32), ("wall60", 60.0), ("wall150", 150.0)] {
        out.push((
            name,
            MockMotion {
                wall_y_mm: 105.0 + behind,
                ..base
            },
        ));
    }
    for (name, drop) in [("desk5", 5.0f32), ("desk20", 20.0), ("desk60", 60.0)] {
        out.push((name, MockMotion { platter_height_mm: drop, ..base }));
    }
    out
}

fn main() {
    let mut only = String::new();
    let mut seeds = vec![1u64, 2, 3, 4, 5];
    let mut speeds = vec![4.0f32, 1.0, 0.5];
    let mut jobs = 1usize;
    let mut near_override: Option<f32> = None;
    let mut frames_override: Option<u64> = None;
    let mut modes: Option<String> = None;
    let mut lights: Option<String> = None;
    let mut full_depth = false;
    let mut new_defaults = false;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--only" => only = args.next().unwrap_or_default(),
            "--near" => near_override = args.next().and_then(|s| s.parse().ok()),
            "--frames" => frames_override = args.next().and_then(|s| s.parse().ok()),
            "--modes" => modes = Some(args.next().unwrap_or_default()),
            "--lights" => lights = Some(args.next().unwrap_or_default()),
            "--full-depth" => full_depth = true,
            "--new-defaults" => new_defaults = true,
            "--seeds" => {
                seeds = args
                    .next()
                    .unwrap_or_default()
                    .split(',')
                    .filter_map(|s| s.parse().ok())
                    .collect()
            }
            "--speeds" => {
                speeds = args
                    .next()
                    .unwrap_or_default()
                    .split(',')
                    .filter_map(|s| s.parse().ok())
                    .collect()
            }
            "--jobs" => jobs = args.next().and_then(|s| s.parse().ok()).unwrap_or(1),
            other => panic!("unknown argument {other}"),
        }
    }
    let mut specs: Vec<Spec> = Vec::new();
    // The 4.28 recording: Marker, Auto motion, 1 degree a frame, 26 table stickers, the object
    // turned by hand under a still camera (hand_turn), the static wall behind the turntable,
    // the switch replayed at 660..1200 ms (period 60 ms), the Full-field HD window 250-500 mm.
    let rec = MockMotion {
        period_ms: 60,
        table_markers: 26,
        hand_turn: Some((1, 100_000)),
        ..MockMotion::default()
    };
    for switch_ms in [660u64, 720, 780, 840, 900, 960, 1080, 1200] {
        for range in [(250.0f32, 500.0f32), (150.0, 450.0)] {
            specs.push(Spec {
                name: if range.0 > 200.0 { "4.28" } else { "4.28-near150" },
                motion: rec,
                tracking: TrackingMode::Marker,
                light: LightSource::FullFieldHd,
                seed: 0,
                deg_per_frame: 1.0,
                frames: 90,
                switch_ms: Some(switch_ms),
                range,
            });
        }
    }
    for (name, motion) in scenes() {
        for tracking in [TrackingMode::Marker, TrackingMode::Feature, TrackingMode::Color] {
            for light in [LightSource::FullFieldHd, LightSource::HybridHd] {
                // Hybrid HD only on the scenes the report names.
                if light == LightSource::HybridHd && !["std", "rim", "wide115"].contains(&name) {
                    continue;
                }
                for &seed in &seeds {
                    for &deg in &speeds {
                        // 1 and 0.5 degrees only on the scenes the report names.
                        if deg < 4.0 && !["std", "wide115", "rim"].contains(&name) {
                            continue;
                        }
                        let frames = match deg {
                            d if d >= 4.0 => 45,
                            d if d >= 1.0 => 90,
                            _ => 120,
                        };
                        specs.push(Spec {
                            name,
                            motion,
                            tracking,
                            light,
                            seed,
                            deg_per_frame: deg,
                            frames,
                            switch_ms: None,
                            range: window(light),
                        });
                    }
                }
            }
        }
    }
    // Review-finding regression scenes (`docs/reports/2026-12-29-turntable-region.md`, "After the
    // review"). Finding 1: a low, wide part close to the scanner — the windowed points find the
    // table, and a retry whose plane tips onto the part's own top must not be taken (it cropped
    // the part away, coverage 94 -> 19 %). Finding 2: 4.28 with depth noise, where the retry
    // verifies the right disc but the unverified windowed plane lies nearer.
    for (name, half, height, off, dist, tracking, seed, frames) in [
        ("low75x24", 75.0f32, 24.0f32, [-25.0f32, -20.0], 255.0f32, TrackingMode::Marker, 5u64, 20u64),
        ("low75x24", 75.0, 24.0, [-25.0, -20.0], 255.0, TrackingMode::Marker, 5, 90),
        ("low75x24", 75.0, 24.0, [-25.0, -20.0], 255.0, TrackingMode::Marker, 1, 20),
        ("low95x10", 95.0, 10.0, [0.0, 0.0], 270.0, TrackingMode::Marker, 1, 20),
        ("low75x10", 75.0, 10.0, [0.0, 0.0], 245.0, TrackingMode::Feature, 1, 20),
        ("low80x10", 80.0, 10.0, [0.0, 0.0], 240.0, TrackingMode::Feature, 5, 20),
    ] {
        specs.push(Spec {
            name,
            motion: MockMotion {
                vase_box_mm: [half, height],
                vase_offset_mm: off,
                camera_distance_mm: Some(dist),
                period_ms: 66,
                table_markers: 13,
                ..MockMotion::default()
            },
            tracking,
            light: LightSource::FullFieldHd,
            seed,
            deg_per_frame: 1.0,
            frames,
            switch_ms: None,
            range: (250.0, 500.0),
        });
    }
    for (seed, dist, switch_ms) in [(2u64, 260.0f32, 660u64), (2, 260.0, 780), (5, 280.0, 780)] {
        specs.push(Spec {
            name: "4.28noise",
            motion: MockMotion {
                period_ms: 60,
                table_markers: 26,
                hand_turn: Some((1, 100_000)),
                camera_distance_mm: Some(dist),
                ..MockMotion::default()
            },
            tracking: TrackingMode::Marker,
            light: LightSource::FullFieldHd,
            seed,
            deg_per_frame: 1.0,
            frames: 90,
            switch_ms: Some(switch_ms),
            range: (250.0, 500.0),
        });
    }
    specs.retain(|s| s.name.contains(&only));
    if let Some(m) = &modes {
        specs.retain(|s| m.contains(format!("{:?}", s.tracking).as_str()));
    }
    if let Some(l) = &lights {
        specs.retain(|s| l.contains(format!("{:?}", s.light).as_str()));
    }
    if let Some(f) = frames_override {
        for s in specs.iter_mut() {
            s.frames = f;
        }
    }
    if let Some(near) = near_override {
        for s in specs.iter_mut() {
            s.range.0 = near;
        }
    }
    eprintln!("{} runs", specs.len());
    let next = std::sync::atomic::AtomicUsize::new(0);
    let specs = &specs;
    let next = &next;
    std::thread::scope(|s| {
        for _ in 0..jobs.max(1) {
            s.spawn(move || loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some(spec) = specs.get(i) else { break };
                let t0 = std::time::Instant::now();
                let o = run(spec, full_depth, new_defaults);
                eprintln!("{}|{:?}|{:?}|s{}|{}deg took {:.1}s", spec.name, spec.tracking, spec.light, spec.seed, spec.deg_per_frame, t0.elapsed().as_secs_f64());
                let (centre, plane_z, tilt, radius) = match &o.region {
                    Some(r) => {
                        let config = ScanConfig {
                            light: spec.light,
                            tracking: spec.tracking,
                            turntable_mode: if spec.switch_ms.is_some() {
                                TurntableMode::Auto
                            } else {
                                TurntableMode::TurntableContinuous
                            },
                            color_texture: spec.tracking == TrackingMode::Color,
                            ..ScanConfig::default()
                        };
                        let motion = MockMotion {
                            turntable_step_rad: spec.deg_per_frame.to_radians(),
                            ..spec.motion
                        };
                        region_in_turntable(&config, &motion, r)
                    }
                    None => (DVec3::NAN, f64::NAN, f64::NAN, f64::NAN),
                };
                let total = (o.part + o.platter + o.background).max(1);
                println!(
                    "{}|{:?}|{:?}|{}|{}|{} {:.1} {:.1} {:.1} {:.1} {:.0} {} {} {} {:.1} {:.1} {:.1} {:.1}",
                    spec.name,
                    spec.tracking,
                    spec.light,
                    spec.seed,
                    spec.deg_per_frame,
                    spec.switch_ms.map_or(0, |ms| ms),
                    centre.x,
                    centre.y,
                    plane_z,
                    tilt,
                    radius,
                    o.tracked,
                    o.lost,
                    o.bad,
                    100.0 * o.part as f64 / total as f64,
                    100.0 * o.platter as f64 / total as f64,
                    100.0 * o.background as f64 / total as f64,
                    100.0 * o.coverage,
                );
            });
        }
    });
}
