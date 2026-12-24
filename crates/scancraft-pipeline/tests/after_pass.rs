//! After-stop loop closure (`scancraft_refine::closure::close_pass`) simulator scenes and
//! four-state measurements: live, live + `refine_pass`, live + `close_pass`, live +
//! `refine_pass` + `close_pass`.
//!
//! Colour weight is set to 3 (`JointColourConfig { fit_weight: 3.0, .. }`) on every scene, as
//! specified by the task brief, with stage-2 colour-geometry (`anchor,edge,joint`; plus
//! `all-scope` on handheld sweeps so colour tracking runs with the same rules).
//!
//! Run the baseline (live + `refine_pass`):
//! `cargo test --release -j 4 -p scancraft-pipeline --test after_pass -- --ignored --nocapture ap_baseline`

use glam::{DVec3, Quat};
use scancraft_color::RgbKeyframe;
use scancraft_core::Transform;
use scancraft_driver::mock::{MockDevice, MockMotion, MockPart, MockShape, TurnProfile};
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{pipeline_with, ColourGeometryOptions, PipelineOptions};
use scancraft_refine::math::Pose;
use scancraft_refine::{refine_pass, Decision, Settings as RefineSettings, StoredFrame};
use scancraft_slam::{JointColourConfig, KeyframeData, Tracker, TrackerConfig, TrackingState};
use std::collections::HashMap;
use std::sync::atomic::AtomicBool;

const TUNED_CELL_MM: f32 = 12.0;
const TUNED_CONTRAST: f32 = 0.2;
const VASE_CAMERA_DISTANCE_MM: f32 = 150.0;
const VASE_NEAR_MM: f32 = 80.0;
const VASE_FAR_MM: f32 = 500.0 * VASE_CAMERA_DISTANCE_MM / 330.0;

#[derive(Clone)]
enum FrameSchedule {
    /// Standard sequential frames `1..=frames`.
    Sequential(u64),
    /// Handheld sweep away and back: `half_steps` out (odd indices `1, 3, ..., 2*n-1`) and back
    /// (even indices `2*n-2, 2*n-4, ..., 2`, plus `1` -> no duplicate frame indices, independent
    /// depth noise on the return).
    SweepOutBack { half_steps: u64 },
}

#[derive(Clone)]
struct SceneSpec {
    name: String,
    config: ScanConfig,
    motion: MockMotion,
    schedule: FrameSchedule,
    force_no_support: bool,
    all_scope: bool,
    use_imu: bool,
    near: f32,
    far: f32,
    fit_weight: f64,
}

#[derive(Clone)]
struct PassCapture {
    name: String,
    keyframes: Vec<KeyframeData>,
    /// `(session, number, time_ms)` per stored keyframe.
    meta: Vec<(u32, u64, u64)>,
    /// Exact ground-truth sensor pose per stored keyframe.
    truth: Vec<Transform>,
    /// Stored RGB keyframes with their session.
    pictures: Vec<(u32, RgbKeyframe)>,
    /// Exact ground-truth sensor pose per RGB picture.
    #[allow(dead_code)]
    pic_truth: Vec<Transform>,
    /// Reference points on the scanned object in truth-world coordinates.
    points: [[f32; 3]; 8],
    total_frames: usize,
    lost_frames: usize,
}

#[derive(Clone, Copy, Debug, Default)]
struct Score {
    kept: usize,
    median_mm: f64,
    p95_mm: f64,
    max_mm: f64,
    median_deg: f64,
    p95_deg: f64,
    max_deg: f64,
}

fn color_config(turntable_mode: TurntableMode) -> ScanConfig {
    ScanConfig {
        turntable_mode,
        tracking: TrackingMode::Color,
        color_texture: false,
        ..ScanConfig::default()
    }
}

fn sc2_motion(step_deg: f32) -> MockMotion {
    MockMotion {
        turntable_step_rad: step_deg.to_radians(),
        smooth_textured_vase: true,
        vase_offset_mm: [40.0, 0.0],
        spin_cue_only_on_object: true,
        texture_cell_mm: TUNED_CELL_MM,
        texture_contrast: TUNED_CONTRAST,
        static_clutter: true,
        camera_distance_mm: Some(VASE_CAMERA_DISTANCE_MM),
        ..MockMotion::default()
    }
}

fn turntable_scene(
    name: impl Into<String>,
    motion: MockMotion,
    frames: u64,
    near: f32,
    far: f32,
) -> SceneSpec {
    SceneSpec {
        name: name.into(),
        config: color_config(TurntableMode::TurntableContinuous),
        motion,
        schedule: FrameSchedule::Sequential(frames),
        force_no_support: true,
        all_scope: false,
        use_imu: true,
        near,
        far,
        fit_weight: 3.0,
    }
}

fn sc2_spec() -> SceneSpec {
    turntable_scene("SC2", sc2_motion(0.25), 480, VASE_NEAR_MM, VASE_FAR_MM)
}

fn sc3_spec() -> SceneSpec {
    let motion = MockMotion {
        camera_distance_mm: Some(185.0),
        ..sc2_motion(0.75)
    };
    turntable_scene("SC3", motion, 520, VASE_NEAR_MM, 500.0 * 185.0 / 330.0)
}

fn live_spec(
    name: &str,
    step_deg: f32,
    distance_mm: f32,
    contrast: f32,
    cell_mm: f32,
    profile: TurnProfile,
    frames: u64,
) -> SceneSpec {
    let motion = MockMotion {
        camera_distance_mm: Some(distance_mm),
        texture_contrast: contrast,
        texture_cell_mm: cell_mm,
        turn_profile: profile,
        period_ms: 330,
        ..sc2_motion(step_deg)
    };
    turntable_scene(
        name,
        motion,
        frames,
        distance_mm * 0.5,
        500.0 * distance_mm / 330.0,
    )
}

fn small_far_spec(
    name: &str,
    scale: f32,
    distance_mm: f32,
    offset_mm: f32,
    step_deg: f32,
    frames: u64,
) -> SceneSpec {
    let motion = MockMotion {
        camera_distance_mm: Some(distance_mm),
        texture_contrast: 0.4,
        texture_cell_mm: 9.0,
        vase_offset_mm: [offset_mm, 0.0],
        depth_noise_mm: 0.3,
        period_ms: 330,
        part: MockPart {
            shape: MockShape::Cylinder,
            scale,
            ..MockPart::default()
        },
        ..sc2_motion(step_deg)
    };
    turntable_scene(
        name,
        motion,
        frames,
        distance_mm * 0.5,
        500.0 * distance_mm / 330.0,
    )
}

fn repeat_spec(
    name: &str,
    step_deg: f32,
    distance_mm: f32,
    contrast: f32,
    cell_mm: f32,
    offset_mm: f32,
    repeat_cells: u32,
    shape: MockShape,
    around_only: bool,
    frames: u64,
) -> SceneSpec {
    let motion = MockMotion {
        camera_distance_mm: Some(distance_mm),
        texture_contrast: contrast,
        texture_cell_mm: cell_mm,
        vase_offset_mm: [offset_mm, 0.0],
        depth_noise_mm: 0.3,
        period_ms: 330,
        texture_repeat_cells: repeat_cells,
        part: MockPart {
            shape,
            repeats_around_only: around_only,
            ..MockPart::default()
        },
        ..sc2_motion(step_deg)
    };
    turntable_scene(
        name,
        motion,
        frames,
        distance_mm * 0.5,
        500.0 * distance_mm / 330.0,
    )
}

/// Handheld sweep away (0 -> ~135 deg) and back over the same side, with plain or printed table.
/// Uses `hand_turn = Some((u64::MAX, u64::MAX))` so `MockDevice` orbits the camera around the
/// static object + static table together with `part.desk_print` active.
/// Uses standard handheld tracking (`all_scope = false`, as in the app) and a smooth weakly-textured
/// cylinder so the handheld sweep develops real drift on the way out and back.
fn handheld_sweep_spec(name: &str, desk_print: f32) -> SceneSpec {
    let dist = 260.0f32;
    let motion = MockMotion {
        orbit_step_rad: 1.5f32.to_radians(), // half-step = 1.5 deg, stride 2 = 3.0 deg/frame
        turntable_step_rad: 0.0,
        period_ms: 200,
        hand_turn: Some((u64::MAX, u64::MAX)),
        smooth_textured_vase: true,
        vase_offset_mm: [0.0, 0.0],
        spin_cue_only_on_object: true,
        texture_cell_mm: 12.0,
        texture_contrast: 0.12,
        static_clutter: false,
        depth_noise_mm: 0.3,
        camera_distance_mm: Some(dist),
        part: MockPart {
            shape: MockShape::Cylinder,
            scale: 1.0,
            printed_deg: 360.0,
            repeats_around_only: false,
            desk_print,
        },
        ..MockMotion::default()
    };
    SceneSpec {
        name: name.into(),
        config: color_config(TurntableMode::HandheldFreeform),
        motion,
        schedule: FrameSchedule::SweepOutBack { half_steps: 46 }, // 0 -> 135 deg -> 0 deg (92 frames)
        force_no_support: false,
        all_scope: false,
        use_imu: false, // POP 4 firmware v5.3.99 has IMU off; lets natural handheld drift develop
        near: dist * 0.45,
        far: 550.0,
        fit_weight: 3.0,
    }
}

fn vase_points(spec: &SceneSpec) -> [[f32; 3]; 8] {
    let ([x, y], scale) = (spec.motion.vase_offset_mm, spec.motion.part.scale);
    std::array::from_fn(|i| {
        let (dx, dy) = [(35.0, 0.0), (0.0, 35.0), (-35.0, 0.0), (0.0, -35.0)][i % 4];
        [
            x + dx * scale,
            y + dy * scale,
            if i < 4 { 30.0 } else { 80.0 } * scale,
        ]
    })
}

fn run_capture(spec: &SceneSpec) -> PassCapture {
    let cg_spec = if spec.all_scope {
        "anchor,edge,joint,all-scope"
    } else {
        "anchor,edge,joint"
    };
    let options = PipelineOptions {
        colour_geometry: ColourGeometryOptions::parse(cg_spec).unwrap(),
        ..PipelineOptions::default()
    };
    let mut pipeline =
        pipeline_with(&spec.config, spec.near, spec.far, &options).expect("pipeline builds");
    if spec.force_no_support {
        pipeline.force_turntable_no_support(None);
    }
    let mut joint = JointColourConfig::default();
    joint.fit_weight = spec.fit_weight;
    let mut tracker = Tracker::with_config(TrackerConfig {
        fusion_voxel_mm: 0.8,
        imu_to_sensor: spec.use_imu.then_some(Quat::IDENTITY),
        joint_colour: joint,
        ..TrackerConfig::default()
    });

    let render_indices: Vec<u64> = match spec.schedule {
        FrameSchedule::Sequential(n) => (1..=n).collect(),
        FrameSchedule::SweepOutBack { half_steps } => {
            let mut idx = Vec::with_capacity((half_steps * 2) as usize);
            for k in 0..half_steps {
                idx.push(1 + 2 * k);
            }
            for k in (0..half_steps).rev() {
                idx.push(2 + 2 * k);
            }
            idx
        }
    };

    let mut frame_truth: HashMap<u64, Transform> = HashMap::new();
    let mut kf_meta: HashMap<u64, (u32, u64, u64, Transform)> = HashMap::new();
    let mut lost_frames = 0usize;

    for (seq, &render_idx) in render_indices.iter().enumerate() {
        let fidx = (seq + 1) as u64;
        let ts = fidx * spec.motion.period_ms;
        let mut frame = MockDevice::scan_frame(&spec.config, &spec.motion, render_idx);
        frame.frame_index = fidx;
        frame.timestamp_ms = ts;
        if let Some(c) = frame.color.as_mut() {
            c.timestamp_ms = ts;
        }
        if !spec.use_imu {
            frame.imu = None;
        } else if let Some(imu) = frame.imu.as_mut() {
            imu.timestamp_ms = ts;
        }
        let truth = MockDevice::scan_truth(&spec.config, &spec.motion, render_idx);
        frame_truth.insert(fidx, truth);
        let status = pipeline.process(&frame, &mut tracker);
        if let Some(s) = &status {
            if s.state == TrackingState::Lost {
                lost_frames += 1;
            }
            if let Some(kf_id) = s.keyframe {
                kf_meta.insert(kf_id, (0, fidx, ts, truth));
            }
        }
        for (deferred_idx, kf_id) in pipeline.take_deferred_keyframes() {
            if let Some(&tr) = frame_truth.get(&deferred_idx) {
                kf_meta.insert(kf_id, (0, deferred_idx, deferred_idx * spec.motion.period_ms, tr));
            }
        }
        let _ = tracker.take_new_points();
    }
    if pipeline.flush_deferred(&mut tracker) {
        for (deferred_idx, kf_id) in pipeline.take_deferred_keyframes() {
            if let Some(&tr) = frame_truth.get(&deferred_idx) {
                kf_meta.insert(kf_id, (0, deferred_idx, deferred_idx * spec.motion.period_ms, tr));
            }
        }
    }
    tracker.flush();

    let keyframes: Vec<KeyframeData> = tracker.keyframes().iter().map(|k| k.to_data()).collect();
    let mut meta = Vec::with_capacity(keyframes.len());
    let mut truth = Vec::with_capacity(keyframes.len());
    for (i, kf) in keyframes.iter().enumerate() {
        let (seg, num, ms, tr) = kf_meta.get(&kf.id).copied().unwrap_or((
            0,
            (i + 1) as u64,
            (i + 1) as u64 * spec.motion.period_ms,
            Transform::default(),
        ));
        meta.push((seg, num, ms));
        truth.push(tr);
    }
    let rgb = pipeline.take_new_rgb_keyframes();
    let mut pictures = Vec::with_capacity(rgb.len());
    let mut pic_truth = Vec::with_capacity(rgb.len());
    for k in rgb {
        let tr = frame_truth
            .get(&k.depth_frame_index)
            .copied()
            .unwrap_or_default();
        pictures.push((0, k));
        pic_truth.push(tr);
    }

    PassCapture {
        name: spec.name.clone(),
        keyframes,
        meta,
        truth,
        pictures,
        pic_truth,
        points: vase_points(spec),
        total_frames: render_indices.len(),
        lost_frames,
    }
}

fn score_poses(
    poses: &[Transform],
    discarded: &[bool],
    truth: &[Transform],
    points: &[[f32; 3]; 8],
) -> Score {
    let kept: Vec<usize> = (0..poses.len()).filter(|&i| !discarded[i]).collect();
    if kept.is_empty() {
        return Score::default();
    }
    let est0 = Pose::of(&poses[kept[0]]);
    let truth0 = Pose::of(&truth[kept[0]]);
    // D: truth world -> estimate world at the anchor frame.
    let d = est0.then(&truth0.inverse());
    let d_inv = d.inverse();
    let q_pts: Vec<DVec3> = points
        .iter()
        .map(|p| d.apply(DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64)))
        .collect();
    let mut mm_list = Vec::with_capacity(kept.len());
    let mut deg_list = Vec::with_capacity(kept.len());
    for &i in &kept {
        let est = Pose::of(&poses[i]);
        let tr = Pose::of(&truth[i]);
        let err = est.then(&tr.inverse()).then(&d_inv);
        let deg = err.angle_deg();
        let mm = q_pts
            .iter()
            .map(|p| err.apply(*p).distance(*p))
            .sum::<f64>()
            / q_pts.len() as f64;
        mm_list.push(mm);
        deg_list.push(deg);
    }
    mm_list.sort_by(f64::total_cmp);
    deg_list.sort_by(f64::total_cmp);
    let q = |v: &[f64], p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
    Score {
        kept: kept.len(),
        median_mm: q(&mm_list, 0.5),
        p95_mm: q(&mm_list, 0.95),
        max_mm: *mm_list.last().unwrap(),
        median_deg: q(&deg_list, 0.5),
        p95_deg: q(&deg_list, 0.95),
        max_deg: *deg_list.last().unwrap(),
    }
}

fn run_refine(cap: &PassCapture) -> (Vec<Transform>, Vec<bool>, String) {
    let stored: Vec<StoredFrame> = cap
        .keyframes
        .iter()
        .zip(&cap.meta)
        .map(|(data, &(session, number, time_ms))| StoredFrame {
            data,
            session,
            number,
            time_ms,
        })
        .collect();
    let report =
        refine_pass(&stored, &RefineSettings::default(), &AtomicBool::new(false)).expect("refine");
    let discarded: Vec<bool> = cap
        .keyframes
        .iter()
        .zip(&report.set_aside)
        .map(|(k, &a)| k.discarded || a)
        .collect();
    let tag = match &report.decision {
        Decision::Changed => format!(
            "Changed(aside={})",
            report.set_aside.iter().filter(|a| **a).count()
        ),
        Decision::Unchanged(why) => {
            let short = why.split('.').next().unwrap_or(why);
            format!("Unchanged({short})")
        }
    };
    (report.poses, discarded, tag)
}

fn all_scenes() -> Vec<SceneSpec> {
    vec![
        // SC3 (390 deg)
        sc3_spec(),
        // Live-like scenes for 420 deg
        live_spec("SLE_420", 8.0, 220.0, 0.2, 9.0, TurnProfile::Constant, 55),
        live_spec(
            "SLU_420",
            7.0,
            220.0,
            0.25,
            9.0,
            TurnProfile::Uneven {
                amp: 0.3,
                period_frames: 9.0,
            },
            63,
        ),
        live_spec(
            "SLS_420",
            7.0,
            240.0,
            0.3,
            9.0,
            TurnProfile::StopGo { run: 10, stop: 4 },
            88,
        ),
        live_spec("SLO_420", 6.0, 240.0, 0.3, 9.0, TurnProfile::Constant, 72),
        live_spec("SLF_420", 10.0, 220.0, 0.4, 9.0, TurnProfile::Constant, 44),
        // Small far scenes of stage-2 report for 420 deg
        small_far_spec("SF_071_247", 0.71, 247.0, 30.0, 5.5, 78),
        small_far_spec("SF_060_311", 0.60, 311.0, 30.0, 5.5, 78),
        small_far_spec("SF_037_180", 0.37, 180.0, 20.0, 5.5, 78),
        // Repeat scenes
        repeat_spec("REP_c9_r1", 6.0, 230.0, 0.5, 9.0, 40.0, 1, MockShape::Vase, false, 72),
        repeat_spec("REP_c45_r2", 6.0, 230.0, 0.5, 4.5, 40.0, 2, MockShape::Vase, false, 72),
        repeat_spec("REP_c6_r2", 6.0, 230.0, 0.5, 6.0, 40.0, 2, MockShape::Vase, false, 72),
        repeat_spec("REP_c9_r2", 6.0, 230.0, 0.5, 9.0, 40.0, 2, MockShape::Vase, false, 72),
        repeat_spec("REP_c8_r3_d5", 5.0, 230.0, 0.5, 8.0, 40.0, 3, MockShape::Vase, false, 86),
        repeat_spec("REP_c8_r3_d6", 6.0, 230.0, 0.5, 8.0, 40.0, 3, MockShape::Vase, false, 72),
        repeat_spec(
            "REP_cyl_r3_ar",
            5.0,
            230.0,
            0.5,
            8.0,
            40.0,
            3,
            MockShape::Cylinder,
            true,
            86,
        ),
        repeat_spec(
            "REP_cyl_r4_ar",
            7.0,
            230.0,
            0.56,
            8.0,
            50.0,
            4,
            MockShape::Cylinder,
            true,
            62,
        ),
        repeat_spec(
            "REP_vase_r4_ar",
            8.0,
            240.0,
            0.50,
            7.0,
            50.0,
            4,
            MockShape::Vase,
            true,
            55,
        ),
        repeat_spec(
            "REP_box_r2",
            7.0,
            260.0,
            0.45,
            8.0,
            20.0,
            2,
            MockShape::Box,
            false,
            62,
        ),
        // Exact 45-deg repeating cylinder (r=35 mm, circ ~220 mm, 45 deg = 27.5 mm = 4 * 6.875 mm)
        repeat_spec(
            "REP_cyl_45deg",
            6.0,
            230.0,
            0.55,
            6.875,
            0.0,
            4,
            MockShape::Cylinder,
            true,
            72,
        ),
        // SC2 (120 deg, open pass)
        sc2_spec(),
        // Handheld sweeps away and back over the same side (plain vs printed table)
        handheld_sweep_spec("HH_PLAIN", 0.0),
        handheld_sweep_spec("HH_PRINT", 0.5),
    ]
}

#[test]
fn smoke_handheld_sweep_captures_frames_and_pictures() {
    let mut spec = handheld_sweep_spec("HH_SMOKE", 0.5);
    spec.schedule = FrameSchedule::SweepOutBack { half_steps: 10 };
    let cap = run_capture(&spec);
    assert!(cap.keyframes.len() >= 10, "kf {}", cap.keyframes.len());
    assert!(cap.pictures.len() >= 4, "pics {}", cap.pictures.len());
    let poses: Vec<Transform> = cap.keyframes.iter().map(|k| k.pose).collect();
    let disc: Vec<bool> = cap.keyframes.iter().map(|k| k.discarded).collect();
    let sc = score_poses(&poses, &disc, &cap.truth, &cap.points);
    assert!(sc.p95_mm.is_finite() && sc.p95_deg.is_finite());
}

#[test]
#[ignore]
fn ap_baseline() {
    let filter = std::env::var("AP_SCENE").ok();
    let scenes: Vec<SceneSpec> = all_scenes()
        .into_iter()
        .filter(|s| {
            filter
                .as_deref()
                .is_none_or(|f| f.split_whitespace().any(|tok| tok == s.name))
        })
        .collect();
    println!(
        "{:<16} | {:>5} {:>4} {:>4} {:>4} | {:>16} | {:>16} | {:>16} | {}",
        "scene",
        "fr",
        "lost",
        "kf",
        "pic",
        "live med/p95 mm",
        "live med/p95 deg",
        "ref  med/p95 mm",
        "refine decision"
    );
    println!("{}", "-".repeat(120));
    for spec in &scenes {
        let t0 = std::time::Instant::now();
        let cap = run_capture(spec);
        let live_poses: Vec<Transform> = cap.keyframes.iter().map(|k| k.pose).collect();
        let live_disc: Vec<bool> = cap.keyframes.iter().map(|k| k.discarded).collect();
        let s_live = score_poses(&live_poses, &live_disc, &cap.truth, &cap.points);
        let (ref_poses, ref_disc, ref_tag) = run_refine(&cap);
        let s_ref = score_poses(&ref_poses, &ref_disc, &cap.truth, &cap.points);
        println!(
            "{:<16} | {:>5} {:>4} {:>4} {:>4} | {:>7.2} / {:>6.2} | {:>7.2} / {:>6.2} | {:>7.2} / {:>6.2} | {} ({:.1}s)",
            cap.name,
            cap.total_frames,
            cap.lost_frames,
            cap.keyframes.len(),
            cap.pictures.len(),
            s_live.median_mm,
            s_live.p95_mm,
            s_live.median_deg,
            s_live.p95_deg,
            s_ref.median_mm,
            s_ref.p95_mm,
            ref_tag,
            t0.elapsed().as_secs_f64()
        );
        // Also print ref deg
        println!(
            "  details: live max {:.2} mm / {:.2} deg | ref med/p95/max deg {:.2} / {:.2} / {:.2} (kept {})",
            s_live.max_mm,
            s_live.max_deg,
            s_ref.median_deg,
            s_ref.p95_deg,
            s_ref.max_deg,
            s_ref.kept
        );
    }
}
