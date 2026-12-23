//! Hashes of every pose and of the fused cloud of simulator passes, to show that two builds do
//! bit for bit the same. It uses nothing newer than the colour-geometry stage 1 options, so the file
//! can be copied into an older checkout.
//!
//! `[HASH_SPEC=anchor,edge] [HASH_SCENES=SC2,LASER] cargo test --release -p scancraft-pipeline --test pose_hash -- --ignored --nocapture`

use glam::Quat;
use scancraft_core::{DepthMap, SensorFrame};
use scancraft_driver::mock::{MockDevice, MockMotion, TurnProfile, MOCK_TABLE_MARKERS};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{pipeline_with, ColourGeometryOptions, DepthSource, FrameGeometry, PipelineOptions, TurntableFilter};
use scancraft_slam::{Tracker, TrackerConfig};

static BEFORE: TurnProfile = TurnProfile::Uneven { amp: 0.6, period_frames: 60.0 };
static AFTER: TurnProfile = TurnProfile::StopGo { run: 45, stop: 15 };

/// Stand-in for laser lines: the depth image's points on two thin diagonal lines, pose-led.
struct Cross;

impl DepthSource for Cross {
    fn name(&self) -> &'static str {
        "laser lines (cross stand-in)"
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let d = frame.depth.as_ref()?;
        let (w, h) = (d.width as i64, d.height as i64);
        let on = |x: i64, y: i64| ((x - y * w / h).abs() < 2 || (x - w + y * w / h).abs() < 2) && (x + y) % 3 == 0;
        let data = (0..w * h).map(|i| if on(i % w, i / w) { d.data[i as usize] } else { 0 }).collect();
        let mut lines = DepthMap::new(d.width, d.height, d.scale_mm, data);
        lines.intrinsics = d.intrinsics;
        Some(FrameGeometry { cloud: lines.to_point_cloud(250.0, 500.0), depth: None, depth_cropped: false })
    }

    fn pose_led(&self) -> bool {
        true
    }
}

/// Name, tracking mode, turntable mode, motion, frames, depth window.
type Scene = (&'static str, TrackingMode, TurntableMode, MockMotion, u64, (f32, f32));

fn scenes() -> Vec<Scene> {
    let turn = |deg: f32| MockMotion { turntable_step_rad: deg.to_radians(), ..MockMotion::default() };
    let vase = |deg: f32| MockMotion {
        smooth_textured_vase: true,
        vase_offset_mm: [40.0, 0.0],
        texture_cell_mm: 12.0,
        texture_contrast: 0.2,
        camera_distance_mm: Some(150.0),
        ..turn(deg)
    };
    let sc2 = MockMotion { spin_cue_only_on_object: true, static_clutter: true, ..vase(0.25) };
    let near = (80.0, 500.0 * 150.0 / 330.0);
    let (table, hand) = (TurntableMode::TurntableContinuous, TurntableMode::HandheldFreeform);
    let markers = MockMotion { table_markers: MOCK_TABLE_MARKERS.len(), ..turn(1.5) };
    vec![
        ("SC2", TrackingMode::Color, table, sc2, 240, near),
        ("SC60", TrackingMode::Color, table, MockMotion { static_clutter: true, ..turn(0.3) }, 200, (150.0, 450.0)),
        ("SHT", TrackingMode::Color, table, MockMotion { turn_profile: TurnProfile::Switch { at: 120, before: &BEFORE, after: &AFTER }, ..sc2 }, 240, near),
        ("SHH", TrackingMode::Color, hand, MockMotion { hand_turn: Some((2, 200)), orbit_step_rad: 0.0, ..vase(0.5) }, 200, near),
        ("SXC", TrackingMode::Color, table, turn(0.75), 160, (150.0, 450.0)),
        ("MARKER", TrackingMode::Marker, table, markers, 90, (250.0, 500.0)),
        ("FEATURE", TrackingMode::Feature, table, turn(1.0), 120, (150.0, 450.0)),
        ("HAND", TrackingMode::Feature, hand, MockMotion::default(), 120, (150.0, 450.0)),
        ("LASER", TrackingMode::Marker, table, markers, 90, (250.0, 500.0)),
    ]
}

#[test]
#[ignore = "a comparison between two builds"]
fn pose_hash() {
    let spec = std::env::var("HASH_SPEC").unwrap_or_default();
    let wanted = std::env::var("HASH_SCENES").ok();
    for (name, tracking, turntable_mode, motion, frames, (lo, hi)) in scenes() {
        if wanted.as_ref().is_some_and(|w| !w.split(',').any(|x| x == name)) {
            continue;
        }
        let laser = name == "LASER";
        let light = if laser { LightSource::CrossLines } else { LightSource::FullFieldHd };
        let config = ScanConfig { light, tracking, turntable_mode, color_texture: false, ..ScanConfig::default() };
        let options = PipelineOptions { colour_geometry: ColourGeometryOptions::parse(&spec).unwrap(), ..PipelineOptions::default() };
        let mut pipeline = pipeline_with(&config, lo, hi, &options).unwrap();
        if laser {
            let mut filter = TurntableFilter::new(Box::new(Cross), options.turntable.clone());
            filter.defer_lines();
            pipeline.depth = Box::new(filter);
        }
        if ["SC2", "SHT", "SC60"].contains(&name) {
            pipeline.force_turntable_no_support(None);
        }
        let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
        let hash = |h: u64, b: u32| (h ^ b as u64).wrapping_mul(0x100_0000_01b3);
        let (mut poses, mut keyframes, mut lost) = (0xcbf2_9ce4_8422_2325u64, 0, 0);
        // The simulator renders for the real light source, not the stand-in.
        let render = ScanConfig { light: LightSource::FullFieldHd, ..config.clone() };
        for i in 1..=frames {
            let status = pipeline.process(&MockDevice::scan_frame(&render, &motion, i), &mut tracker);
            let p = status.as_ref().map_or(tracker.current_pose, |s| s.current_pose);
            let (t, q) = (p.translation, p.rotation);
            poses = [t.x, t.y, t.z, q.x, q.y, q.z, q.w].iter().fold(poses, |h, v| hash(h, v.to_bits()));
            let state = status.as_ref().map_or(99, |s| s.state as u32);
            let kept = status.as_ref().is_some_and(|s| s.keyframe.is_some());
            poses = hash(hash(poses, state), kept as u32);
            keyframes += kept as usize;
            lost += status.is_some_and(|s| s.state == scancraft_slam::TrackingState::Lost) as usize;
        }
        tracker.flush();
        let cloud = tracker.fused_points();
        let bits = cloud.iter().flat_map(|p| p.position.into_iter().chain(p.normal)).fold(0xcbf2_9ce4_8422_2325u64, |h, v| hash(h, v.to_bits()));
        println!("HASH [{spec}] {name}: poses {poses:016x} cloud {bits:016x} | {keyframes} keyframes, {lost} lost, {} points", cloud.len());
        // SC60's round object stays at the first pose until the joint fit is on.
        let least = if name == "SC60" && !spec.contains("joint") { 1 } else { 3 };
        assert!(keyframes >= least && !cloud.is_empty(), "{name} says nothing: {keyframes} keyframes, {} points", cloud.len());
    }
}
