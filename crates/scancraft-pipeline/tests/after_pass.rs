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
use scancraft_refine::closure::pairs::{fit_all_pairs, fit_pair_from, select_pairs};
use scancraft_refine::closure::view::build_views;
use scancraft_refine::closure::{close_pass, Closure, ClosureSettings, Outcome, Picture, Reason};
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
    let mut spec = turntable_scene(
        name,
        motion,
        frames,
        distance_mm * 0.5,
        500.0 * distance_mm / 330.0,
    );
    // Keep normal turntable platter support when the part is off-centre (or a Box) so fine
    // repeating prints (9-18 mm) keep tracking across the full 420 deg pass instead of dropping
    // on frame 2; centred cylinders (offset == 0) already track cleanly with no-support.
    if offset_mm > 0.0 || shape == MockShape::Box {
        spec.force_no_support = false;
    }
    spec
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
    println!("Capture {}: {} lost of {}", spec.name, lost_frames, render_indices.len());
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
        // Repeat scenes: track the full 420 deg pass (plus ~20 frames for turntable platter
        // detection where `force_no_support == false`) so every repeat scene delivers a full
        // multi-picture pass to `close_pass`.
        repeat_spec("REP_c9_r1", 3.0, 230.0, 0.5, 9.0, 40.0, 1, MockShape::Vase, false, 160),
        repeat_spec("REP_c45_r2", 3.0, 230.0, 0.5, 4.5, 40.0, 2, MockShape::Vase, false, 160),
        repeat_spec("REP_c6_r2", 3.0, 230.0, 0.5, 6.0, 40.0, 2, MockShape::Vase, false, 160),
        repeat_spec("REP_c9_r2", 3.0, 230.0, 0.5, 9.0, 40.0, 2, MockShape::Vase, false, 160),
        repeat_spec("REP_c8_r3_d5", 3.5, 230.0, 0.5, 8.0, 40.0, 3, MockShape::Vase, false, 140),
        repeat_spec("REP_c8_r3_d6", 4.0, 230.0, 0.5, 8.0, 40.0, 3, MockShape::Vase, false, 125),
        repeat_spec(
            "REP_cyl_r3_ar",
            3.5,
            230.0,
            0.5,
            8.0,
            40.0,
            3,
            MockShape::Cylinder,
            true,
            140,
        ),
        repeat_spec(
            "REP_cyl_r4_ar",
            4.0,
            230.0,
            0.56,
            8.0,
            50.0,
            4,
            MockShape::Cylinder,
            true,
            125,
        ),
        repeat_spec(
            "REP_vase_r4_ar",
            4.0,
            240.0,
            0.50,
            7.0,
            50.0,
            4,
            MockShape::Vase,
            true,
            125,
        ),
        repeat_spec(
            "REP_box_r2",
            3.0,
            260.0,
            0.45,
            8.0,
            20.0,
            2,
            MockShape::Box,
            false,
            160,
        ),
        // Exact 45-deg repeating cylinder (r=35 mm, circ ~220 mm, 45 deg = 27.5 mm = 4 * 6.875 mm)
        repeat_spec(
            "REP_cyl_45deg",
            5.0,
            230.0,
            0.55,
            6.875,
            0.0,
            4,
            MockShape::Cylinder,
            true,
            86,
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

// ---------------------------------------------------------------------------
// Step 2: view.rs and pairs.rs verified against exact simulator truth
// ---------------------------------------------------------------------------

fn make_stored_and_pics<'a>(
    cap: &'a PassCapture,
) -> (Vec<StoredFrame<'a>>, Vec<Picture<'a>>) {
    let stored: Vec<StoredFrame<'a>> = cap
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
    let pics: Vec<Picture<'a>> = cap
        .pictures
        .iter()
        .map(|(session, rgb)| Picture {
            rgb,
            session: *session,
        })
        .collect();
    (stored, pics)
}

fn pair_truth_error(
    pair: &scancraft_refine::closure::pairs::FittedPair,
    views: &[scancraft_refine::closure::view::View],
    pic_truth: &[Transform],
) -> (f64, f64) {
    let ta = Pose::of(&pic_truth[views[pair.a].pic_idx]);
    let tb = Pose::of(&pic_truth[views[pair.b].pic_idx]);
    let rel_truth = tb.inverse().then(&ta);
    let err = pair.link.rel.then(&rel_truth.inverse());
    let deg = err.angle_deg();
    let piv = views[pair.b].centre;
    let mm = (err.apply(piv) - piv).length();
    (deg, mm)
}

/// Step 2 test: a pair started 4 degrees off ends at the right place or is refused (print and
/// surface do not both fit there).
#[test]
fn pair_started_four_degrees_off_ends_right_or_is_refused() {
    let spec = live_spec("PAIR_4DEG", 6.0, 220.0, 0.35, 9.0, TurnProfile::Constant, 24);
    let cap = run_capture(&spec);
    let (stored, pics) = make_stored_and_pics(&cap);
    let s = ClosureSettings::default();
    let cancel = AtomicBool::new(false);
    let (views, skipped) = build_views(&stored, &pics, &s, &cancel).unwrap();
    assert_eq!(skipped, 0);
    assert!(views.len() >= 4, "views {}", views.len());

    let mut tested = 0usize;
    for i in 0..views.len().saturating_sub(1) {
        let j = i + 1;
        let ta = Pose::of(&cap.pic_truth[views[i].pic_idx]);
        let tb = Pose::of(&cap.pic_truth[views[j].pic_idx]);
        let rel_truth = tb.inverse().then(&ta);
        // Perturb the start by 4 degrees around the view middle (z-axis in b's frame).
        let rot4 = Pose::small(
            &[0.0, 0.0, 4.0f64.to_radians(), 0.0, 0.0, 0.0],
            views[j].centre,
        );
        let bad_start = rot4.then(&rel_truth);
        tested += 1;
        if let Some(fitted) = fit_pair_from(&views, i, j, true, 360.0, Some(bad_start), &s) {
            let (deg, mm) = pair_truth_error(&fitted, &views, &cap.pic_truth);
            assert!(
                deg < 1.5 && mm < 2.0,
                "pair ({i},{j}) started 4 deg off accepted at wrong pose: {deg:.2} deg / {mm:.2} mm"
            );
        }
    }
    assert!(tested >= 3);
}

/// Exercise pair validation independently of live tracking. Simulate a pass
/// stored at known poses with the cylinder alone selected. Keep the rendered
/// noisy depths and RGB, including the identical print every eighth turn.
fn repeated_cylinder() -> PassCapture {
    let (step, count) = (10.8, 43);
    let spec = repeat_spec(
        "REP_rival",
        step,
        230.0,
        0.55,
        6.875,
        0.0,
        4,
        MockShape::Cylinder,
        true,
        count,
    );
    let mut keyframes = Vec::new();
    let mut pictures = Vec::new();
    let mut meta = Vec::new();
    let mut truth = Vec::new();
    for id in 1..=count {
        let frame = MockDevice::scan_frame(&spec.config, &spec.motion, id);
        let pose = MockDevice::scan_truth(&spec.config, &spec.motion, id);
        let rgb = frame.color.unwrap();
        let picture =
            RgbKeyframe::new(id, &rgb, rgb.camera.clone().unwrap(), pose, 1.0, id).unwrap();
        let cloud = frame.depth.unwrap().to_point_cloud(spec.near, spec.far);
        let mut points = Vec::new();
        let mut sum = glam::Vec3::ZERO;
        for p in cloud.points {
            let v = glam::Vec3::from_array(p.position);
            let world = pose.transform_point3(v);
            if world.z > 2. && world.z <= 101. && world.truncate().length() < 36. {
                points.push((p.position, p.normal.map(|x| (x * 127.).round() as i8)));
                sum += v;
            }
        }
        assert!(!points.is_empty());
        keyframes.push(KeyframeData {
            id,
            pose,
            rmse_mm: 0.,
            visibility_conflict: 0.,
            new_points: points.len(),
            discarded: false,
            keyframe: true,
            imu: None,
            centroid: sum / points.len() as f32,
            points,
            view: None,
            registration: Vec::new(),
            coarse_voxels: None,
            leave_out_still: false,
        });
        meta.push((0, id, frame.timestamp_ms));
        pictures.push((0, picture));
        truth.push(pose);
    }
    PassCapture {
        name: spec.name.clone(),
        keyframes,
        meta,
        pic_truth: truth.clone(),
        truth,
        pictures,
        points: vase_points(&spec),
        total_frames: count as usize,
        lost_frames: 0,
    }
}

/// Repeated print must not be enough to accept a return on a cylinder.
#[test]
fn repeating_45deg_print_gives_no_loop() {
    let cap = repeated_cylinder();
    let (stored, pics) = make_stored_and_pics(&cap);
    let s = ClosureSettings::default();
    let cancel = AtomicBool::new(false);
    let (views, skipped) = build_views(&stored, &pics, &s, &cancel).unwrap();
    let (turn_cands, loop_cands) = select_pairs(&views, &s);
    let (_turns, loops, _) = fit_all_pairs(&views, &turn_cands, &loop_cands, &s, &cancel).unwrap();
    println!(
        "REP_rival: pics {} views {} skipped_repeat {} loop_cands {} accepted_loops {}",
        pics.len(),
        views.len(),
        skipped,
        loop_cands.len(),
        loops.len()
    );
    assert_eq!(loops.len(), 0, "repeating ~45-deg print must produce 0 loops");

    // Verify both the rival check and drift bound are doing real work:
    // 1) Switching off `check_rival` lets repeating-print loops slip through.
    let mut s_norival = s.clone();
    s_norival.check_rival = false;
    let (_, loops_norival, _) =
        fit_all_pairs(&views, &turn_cands, &loop_cands, &s_norival, &cancel).unwrap();
    assert!(
        !loops_norival.is_empty(),
        "without rival check the 45-deg repeat must admit loops"
    );
    // 2) Switching off `check_drift_bound` too admits wrong loops snapped onto the next
    // repeat sector.
    let mut s_noboth = s_norival;
    s_noboth.check_drift_bound = false;
    let (_, loops_noboth, _) =
        fit_all_pairs(&views, &turn_cands, &loop_cands, &s_noboth, &cancel).unwrap();
    let wrong_30 = loops_noboth
        .iter()
        .filter(|lp| pair_truth_error(lp, &views, &cap.pic_truth).0 > 30.0)
        .count();
    assert!(
        wrong_30 > 0,
        "without rival + drift bound the 45-deg repeat must admit >30-deg wrong loops (got {})",
        loops_noboth.len()
    );
}

/// Finding 5: when more loops than `max_rival_checks` exist and any sampled loop fails the rival
/// check, all remaining unchecked loops must be checked too so rival loops cannot leak through.
#[test]
fn rival_check_expands_to_all_loops_when_sample_finds_a_rival() {
    let cap = repeated_cylinder();
    let (stored, pics) = make_stored_and_pics(&cap);
    let cancel = AtomicBool::new(false);
    let base = ClosureSettings::default();
    let (views, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
    let (turn_cands, loop_cands) = select_pairs(&views, &base);

    let mut s_norival = base.clone();
    s_norival.check_rival = false;
    let (_, loops_norival, _) =
        fit_all_pairs(&views, &turn_cands, &loop_cands, &s_norival, &cancel).unwrap();
    assert!(
        loops_norival.len() >= 4,
        "expected >= 4 pre-rival repeating loops, got {}",
        loops_norival.len()
    );

    // Cap the initial sample below the number of loops: without expanding to all loops on a
    // sampled rival hit, unchecked repeating loops leak through.
    let mut s_sampled = base.clone();
    s_sampled.max_rival_checks = 2;
    let (_, loops_sampled, _) =
        fit_all_pairs(&views, &turn_cands, &loop_cands, &s_sampled, &cancel).unwrap();
    assert_eq!(
        loops_sampled.len(),
        0,
        "unchecked rival loops leaked past max_rival_checks=2: {} of {} survived",
        loops_sampled.len(),
        loops_norival.len()
    );
}

/// Finding 4: `check_drift_bound` and `check_free_space` each have a fast test in the normal
/// (non-ignored) suite that fails when that rule alone is switched off.
#[test]
fn drift_bound_and_free_space_rules_reject_bad_loops() {
    let base = ClosureSettings::default();
    let cancel = AtomicBool::new(false);
    let mut cap = run_capture(&handheld_sweep_spec("NORM_RULES", 0.5));
    let (stored, pics) = make_stored_and_pics(&cap);
    let (views, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
    let (_, lc) = select_pairs(&views, &base);
    assert!(!lc.is_empty(), "need at least one loop candidate");
    let (ca, cb, cway) = lc[0];

    // 1) check_drift_bound: 16 deg live drift (>15 deg cap) rejected with default settings.
    {
        let mut views_drifted = build_views(&stored, &pics, &base, &cancel).unwrap().0;
        let rot16 = Pose {
            q: glam::DQuat::from_rotation_y(16.0f64.to_radians()),
            t: DVec3::ZERO,
        };
        views_drifted[cb].pose = views_drifted[cb].pose.then(&rot16);
        let p_on = fit_pair_from(&views_drifted, ca, cb, true, cway, None, &base);
        assert!(
            p_on.is_none(),
            "check_drift_bound must reject a 16 deg drifted loop"
        );
    }

    // 2) check_free_space: shifting stored FreeSpaceView 40 mm behind the surface creates a
    //    through-surface conflict that must reject loop (ca, cb) with default settings.
    {
        let target_stored = views[ca].stored_idx;
        if let Some(old_v) = cap.keyframes[target_stored].view.take() {
            let step = (40.0f32 / old_v.scale_mm()).round() as u16;
            let shifted: Vec<u16> = old_v
                .near_u16()
                .iter()
                .map(|&d| if d == 0 { 0 } else { d.saturating_add(step) })
                .collect();
            cap.keyframes[target_stored].view = scancraft_slam::FreeSpaceView::from_u16(
                old_v.width(),
                old_v.height(),
                old_v.intrinsics(),
                old_v.scale_mm(),
                shifted,
            );
        }
        let (stored2, pics2) = make_stored_and_pics(&cap);
        let (views2, _) = build_views(&stored2, &pics2, &base, &cancel).unwrap();
        let (tc2, lc2) = select_pairs(&views2, &base);
        let (_, lp_on, _) = fit_all_pairs(&views2, &tc2, &lc2, &base, &cancel).unwrap();
        assert!(
            !lp_on.iter().any(|p| p.a == ca && p.b == cb),
            "check_free_space must reject the through-surface loop ({ca},{cb})"
        );
    }
}

/// Finding 3: random handheld scenes and fine-repeat scenes must keep tracking and store multiple
/// frames/pictures so `close_pass` and `check_repeat` actually receive them.
#[test]
fn repeat_and_random_handheld_scenes_track_multiple_frames() {
    // 1) RND_01 (a handheld sweep from `random_scene`) must track as HandheldFreeform.
    let (mut hh_spec, _) = random_scene(2026122401);
    hh_spec.schedule = FrameSchedule::SweepOutBack { half_steps: 10 };
    let hh_cap = run_capture(&hh_spec);
    assert!(
        hh_cap.keyframes.len() >= 12 && hh_cap.pictures.len() >= 4,
        "random handheld scene must track multiple frames, got kf={} pics={}",
        hh_cap.keyframes.len(),
        hh_cap.pictures.len()
    );

    // 2) REP_c9_r1 (9 mm repeating print) must track multiple frames and pictures, and
    //    `check_repeat` must skip its views when ON while keeping them when OFF.
    let mut rep_spec = all_scenes()
        .into_iter()
        .find(|sc| sc.name == "REP_c9_r1")
        .unwrap();
    rep_spec.schedule = FrameSchedule::Sequential(64);
    let rep_cap = run_capture(&rep_spec);
    assert!(
        rep_cap.keyframes.len() >= 20 && rep_cap.pictures.len() >= 6,
        "REP_c9_r1 must track multiple frames/pics, got kf={} pics={} lost={}",
        rep_cap.keyframes.len(),
        rep_cap.pictures.len(),
        rep_cap.lost_frames
    );
    let (stored, pics) = make_stored_and_pics(&rep_cap);
    let cancel = AtomicBool::new(false);
    let base = ClosureSettings::default();
    let (v_on, sk_on) = build_views(&stored, &pics, &base, &cancel).unwrap();
    let mut off = base.clone();
    off.check_repeat = false;
    let (v_off, sk_off) = build_views(&stored, &pics, &off, &cancel).unwrap();
    assert!(
        sk_on >= 3 && v_on.is_empty() && sk_off == 0 && v_off.len() >= 3,
        "check_repeat must skip repeating views: ON=({},{}) OFF=({},{})",
        v_on.len(),
        sk_on,
        v_off.len(),
        sk_off
    );
}

// ---------------------------------------------------------------------------
// Step 3: full close_pass tests (open pass, cancel, 1 vs 6 threads, surface coverage)
// ---------------------------------------------------------------------------

fn assert_bit_identical_transforms(a: &[Transform], b: &[Transform], label: &str) {
    assert_eq!(a.len(), b.len(), "{label}: length mismatch");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        assert_eq!(
            x.rotation.to_array().map(f32::to_bits),
            y.rotation.to_array().map(f32::to_bits),
            "{label}: rotation bits differ at {i}"
        );
        assert_eq!(
            x.translation.to_array().map(f32::to_bits),
            y.translation.to_array().map(f32::to_bits),
            "{label}: translation bits differ at {i}"
        );
    }
}

/// Counts truth-world 5 mm surface voxels covered within 3 mm of truth by the kept frames.
/// Returns `(covered_before, still_covered_after)` so we verify no covered truth area is lost.
fn truth_area_coverage_preserved(
    cap: &PassCapture,
    before_poses: &[Transform],
    after_poses: &[Transform],
    discarded: &[bool],
) -> (usize, usize) {
    use std::collections::HashSet;
    let kept: Vec<usize> = (0..cap.keyframes.len()).filter(|&i| !discarded[i]).collect();
    if kept.is_empty() {
        return (0, 0);
    }
    let align_inv = |poses: &[Transform]| -> Pose {
        let est0 = Pose::of(&poses[kept[0]]);
        let tr0 = Pose::of(&cap.truth[kept[0]]);
        tr0.then(&est0.inverse())
    };
    let to_truth_before = align_inv(before_poses);
    let to_truth_after = align_inv(after_poses);
    let cell = |p: DVec3| -> (i32, i32, i32) {
        (
            (p.x / 5.0).floor() as i32,
            (p.y / 5.0).floor() as i32,
            (p.z / 5.0).floor() as i32,
        )
    };
    let mut cov_before: HashSet<(i32, i32, i32)> = HashSet::new();
    let mut cov_after: HashSet<(i32, i32, i32)> = HashSet::new();
    for &i in &kept {
        let tr = Pose::of(&cap.truth[i]);
        let pb = to_truth_before.then(&Pose::of(&before_poses[i]));
        let pa = to_truth_after.then(&Pose::of(&after_poses[i]));
        let pts = if !cap.keyframes[i].registration.is_empty() {
            &cap.keyframes[i].registration
        } else {
            &cap.keyframes[i].points
        };
        let step = pts.len().div_ceil(300).max(1);
        for (p, _) in pts.iter().step_by(step) {
            let ps = DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64);
            if !ps.is_finite() || ps.y <= 1.0 {
                continue;
            }
            let pt_truth = tr.apply(ps);
            let k = cell(pt_truth);
            if pb.apply(ps).distance(pt_truth) <= 3.0 {
                cov_before.insert(k);
            }
            if pa.apply(ps).distance(pt_truth) <= 3.0 {
                cov_after.insert(k);
            }
        }
    }
    let preserved = cov_before.iter().filter(|k| cov_after.contains(k)).count();
    (cov_before.len(), preserved)
}

fn run_close(cap: &PassCapture, s: &ClosureSettings, cancel: &AtomicBool) -> Result<Closure, scancraft_refine::Cancelled> {
    let (stored, pics) = make_stored_and_pics(cap);
    close_pass(&stored, &pics, s, cancel, &|_| {})
}

/// Scores poses after removing the best single rigid transform aligning truth to estimate across
/// all kept frames (eliminating frame-0 anchor noise).
fn score_poses_best_rigid(
    poses: &[Transform],
    discarded: &[bool],
    truth: &[Transform],
    points: &[[f32; 3]; 8],
) -> Score {
    let kept: Vec<usize> = (0..poses.len()).filter(|&i| !discarded[i]).collect();
    if kept.is_empty() {
        return Score::default();
    }
    let obj_pts: Vec<DVec3> = points
        .iter()
        .map(|p| DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64))
        .collect();
    // Initial rigid alignment from frame 0, then refine D: truth_world -> est_world by GN.
    let mut d = Pose::of(&poses[kept[0]]).then(&Pose::of(&truth[kept[0]]).inverse());
    let mut pairs: Vec<(DVec3, DVec3)> = Vec::with_capacity(kept.len() * obj_pts.len());
    for &i in &kept {
        let est = Pose::of(&poses[i]);
        let tr = Pose::of(&truth[i]);
        for &p in &obj_pts {
            // Point in sensor frame under truth is tr^-1(p); placed by est it is est(tr^-1(p)).
            let p_sens = tr.inverse().apply(p);
            pairs.push((p, est.apply(p_sens)));
        }
    }
    let mid_t = pairs.iter().map(|(a, _)| *a).sum::<DVec3>() / pairs.len() as f64;
    for _ in 0..8 {
        let mut h = [[0.0f64; 6]; 6];
        let mut g = [0.0f64; 6];
        let piv = d.apply(mid_t);
        for &(pt, pe) in &pairs {
            let cur = d.apply(pt);
            let r = cur - pe;
            let dp = cur - piv;
            // d(cur)/dw_k = e_k x dp
            let rows = [
                [0.0, dp.z, -dp.y, 1.0, 0.0, 0.0],
                [-dp.z, 0.0, dp.x, 0.0, 1.0, 0.0],
                [dp.y, -dp.x, 0.0, 0.0, 0.0, 1.0],
            ];
            let rv = [r.x, r.y, r.z];
            for axis in 0..3 {
                for a in 0..6 {
                    g[a] += rows[axis][a] * rv[axis];
                    for b in 0..=a {
                        h[a][b] += rows[axis][a] * rows[axis][b];
                    }
                }
            }
        }
        let mut flat = [0.0f64; 36];
        for r in 0..6 {
            for c in 0..=r {
                flat[r * 6 + c] = h[r][c];
            }
            flat[r * 6 + r] += 1e-9;
        }
        let mut step = std::array::from_fn(|k| -g[k]);
        if !scancraft_refine::math::cholesky_solve(&mut flat, &mut step, 6) {
            break;
        }
        d = Pose::small(&step, piv).then(&d);
        if step.iter().map(|x| x * x).sum::<f64>() < 1e-18 {
            break;
        }
    }
    let d_inv = d.inverse();
    let q_pts: Vec<DVec3> = obj_pts.iter().map(|&p| d.apply(p)).collect();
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

/// Finding 1: centred printed vases must not get worse after `close_pass` (neither anchored on
/// frame 0 nor with the best single rigid transform removed).
#[test]
fn centred_printed_vase_does_not_get_worse() {
    let cases = [
        ("RV_2p5_400_plain", 2.5f32, 160u64, 0.25f32, 0.0f32),
        ("RV_3p0_420_plain", 3.0, 140, 0.30, 0.0),
        ("RV_2p5_400_desk", 2.5, 160, 0.25, 0.6),
    ];
    let s = ClosureSettings::default();
    let cancel = AtomicBool::new(false);
    for (name, step_deg, frames, noise_mm, desk_print) in cases {
        let dist = 200.0f32;
        let motion = MockMotion {
            camera_distance_mm: Some(dist),
            turntable_step_rad: step_deg.to_radians(),
            turn_every: 1,
            period_ms: 250,
            depth_noise_mm: noise_mm,
            texture_contrast: 0.3,
            texture_cell_mm: 10.0,
            vase_offset_mm: [0.0, 0.0],
            part: MockPart {
                shape: MockShape::Vase,
                scale: 1.0,
                printed_deg: 360.0,
                repeats_around_only: false,
                desk_print,
            },
            ..sc2_motion(step_deg)
        };
        let spec = turntable_scene(name, motion, frames, dist * 0.5, 500.0 * dist / 330.0);
        let cap = run_capture(&spec);
        let live_f: Vec<Transform> = cap.keyframes.iter().map(|k| k.pose).collect();
        let disc: Vec<bool> = cap.keyframes.iter().map(|k| k.discarded).collect();
        let cl = run_close(&cap, &s, &cancel).unwrap();
        let s_live = score_poses(&live_f, &disc, &cap.truth, &cap.points);
        let s_after = score_poses(&cl.frames, &disc, &cap.truth, &cap.points);
        let r_live = score_poses_best_rigid(&live_f, &disc, &cap.truth, &cap.points);
        let r_after = score_poses_best_rigid(&cl.frames, &disc, &cap.truth, &cap.points);
        println!(
            "{name}: outcome={:?} loops={} | anc {:.3}/{:.3} ({:.2}d) -> {:.3}/{:.3} ({:.2}d) | rigid {:.3}/{:.3} -> {:.3}/{:.3}",
            cl.outcome,
            cl.loops,
            s_live.median_mm,
            s_live.p95_mm,
            s_live.p95_deg,
            s_after.median_mm,
            s_after.p95_mm,
            s_after.p95_deg,
            r_live.median_mm,
            r_live.p95_mm,
            r_after.median_mm,
            r_after.p95_mm,
        );
        assert!(
            s_after.median_mm <= s_live.median_mm + 0.05 && s_after.p95_mm <= s_live.p95_mm + 0.10,
            "{name}: anchored worse than live: {:.3}/{:.3} -> {:.3}/{:.3}",
            s_live.median_mm,
            s_live.p95_mm,
            s_after.median_mm,
            s_after.p95_mm
        );
        assert!(
            r_after.median_mm <= r_live.median_mm + 0.05 && r_after.p95_mm <= r_live.p95_mm + 0.10,
            "{name}: best-rigid worse than live: {:.3}/{:.3} -> {:.3}/{:.3}",
            r_live.median_mm,
            r_live.p95_mm,
            r_after.median_mm,
            r_after.p95_mm
        );
    }
}

/// Brief test: an open pass of 250 degrees stays bit for bit unchanged (`NeverCameBack`).
#[test]
fn open_pass_of_250_deg_stays_bit_for_bit() {
    let spec = live_spec("OPEN_250", 4.0, 220.0, 0.3, 9.0, TurnProfile::Constant, 63); // 248 deg
    let cap = run_capture(&spec);
    let cl = run_close(&cap, &ClosureSettings::default(), &AtomicBool::new(false)).unwrap();
    assert_eq!(cl.outcome, Outcome::Unchanged(Reason::NeverCameBack), "{:?}", cl.proof);
    let live_f: Vec<Transform> = cap.keyframes.iter().map(|k| k.pose).collect();
    let live_p: Vec<Transform> = cap.pictures.iter().map(|(_, k)| k.sensor_pose).collect();
    assert_bit_identical_transforms(&cl.frames, &live_f, "open 250 frames");
    assert_bit_identical_transforms(&cl.pictures, &live_p, "open 250 pictures");
}

/// A drift too large to correct is reported as that, not as missing detail: the printed closing
/// scene 12 degrees off over one turn plus overlap. The tracker is already about 4 degrees off on
/// this scene, so 8 more are added the same way.
#[test]
fn twelve_degrees_of_drift_are_reported_as_too_far_and_left_alone() {
    let mut cap = run_capture(&sc3_spec());
    // The turntable's axis in the pass's own coordinates, from two poses a quarter turn or so
    // apart.
    let first = cap.keyframes[0].pose;
    let (axis, centre) = cap
        .keyframes
        .iter()
        .find_map(|k| {
            let rel = Pose::of(&k.pose).then(&Pose::of(&first).inverse()).to_transform();
            let (axis, angle) = rel.rotation.to_axis_angle();
            (angle > 1.2 && angle < 2.0).then(|| {
                let across = rel.translation - axis * rel.translation.dot(axis);
                (axis, 0.5 * (across + axis.cross(across) / (angle * 0.5).tan()))
            })
        })
        .expect("a pose a quarter turn on");
    // 0.75 degrees a frame: 480 frames are one turn.
    let drifted = |frame: u64, pose: &Transform| {
        let r = Quat::from_axis_angle(axis, (-8.0 * frame as f32 / 480.0).to_radians());
        let d = Transform::from_rotation_translation(r, centre - r * centre);
        Pose::of(&d).then(&Pose::of(pose)).to_transform()
    };
    for (k, meta) in cap.keyframes.iter_mut().zip(&cap.meta) {
        k.pose = drifted(meta.1, &k.pose);
    }
    for (_, rgb) in cap.pictures.iter_mut() {
        rgb.sensor_pose = drifted(rgb.depth_frame_index, &rgb.sensor_pose);
        rgb.camera_pose = rgb.camera.world_from_color(&rgb.sensor_pose);
    }
    let cl = run_close(&cap, &ClosureSettings::default(), &AtomicBool::new(false)).unwrap();
    assert!(
        matches!(cl.outcome, Outcome::Unchanged(Reason::TooFar(10..=14))),
        "{:?} {:?}",
        cl.outcome,
        cl.proof
    );
    let frames: Vec<Transform> = cap.keyframes.iter().map(|k| k.pose).collect();
    let pictures: Vec<Transform> = cap.pictures.iter().map(|(_, k)| k.sensor_pose).collect();
    assert_bit_identical_transforms(&cl.frames, &frames, "too far frames");
    assert_bit_identical_transforms(&cl.pictures, &pictures, "too far pictures");
}

/// Brief tests: cancel returns within 0.5 s; 1 and 6 threads give the exact same bits; no surface
/// is lost (every truth area covered before is covered after); handheld printed table is Corrected
/// and at least 2x better at 95 %.
#[test]
fn handheld_printed_table_corrects_is_deterministic_preserves_surface_and_cancels_fast() {
    let cap = run_capture(&handheld_sweep_spec("HH_PRINT", 0.5));
    let s = ClosureSettings::default();
    let live_poses: Vec<Transform> = cap.keyframes.iter().map(|k| k.pose).collect();
    let disc: Vec<bool> = cap.keyframes.iter().map(|k| k.discarded).collect();
    let s_live = score_poses(&live_poses, &disc, &cap.truth, &cap.points);

    // 1 vs 6 threads must produce bit-for-bit identical output.
    let run_on = |threads: usize| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap()
            .install(|| run_close(&cap, &s, &AtomicBool::new(false)).unwrap())
    };
    let cl1 = run_on(1);
    let cl6 = run_on(6);
    assert_eq!(cl1.outcome, Outcome::Corrected, "HH_PRINT proof={:?}", cl1.proof);
    assert_eq!(cl1.outcome, cl6.outcome);
    assert_eq!(cl1.loops, cl6.loops);
    assert_eq!(cl1.proof, cl6.proof);
    assert_bit_identical_transforms(&cl1.frames, &cl6.frames, "1 vs 6 threads frames");
    assert_bit_identical_transforms(&cl1.pictures, &cl6.pictures, "1 vs 6 threads pictures");
    // Frame 0 stays bit for bit identical.
    assert_bit_identical_transforms(&cl1.frames[..1], &live_poses[..1], "frame 0");

    let s_after = score_poses(&cl1.frames, &disc, &cap.truth, &cap.points);
    println!(
        "HH_PRINT: outcome={:?} loops={} gap {:.3}->{:.3} mm moved_max {:.2} mm | live med/p95 {:.3}/{:.3} mm ({:.3}/{:.3} deg) -> after med/p95 {:.3}/{:.3} mm ({:.3}/{:.3} deg)",
        cl1.outcome, cl1.loops, cl1.gap_before_mm, cl1.gap_after_mm, cl1.moved_max_mm, s_live.median_mm, s_live.p95_mm, s_live.median_deg, s_live.p95_deg, s_after.median_mm, s_after.p95_mm, s_after.median_deg, s_after.p95_deg
    );
    // No truth surface area covered before is lost after.
    let (cov_before, preserved) =
        truth_area_coverage_preserved(&cap, &live_poses, &cl1.frames, &disc);
    println!("HH_PRINT surface truth area: before={cov_before} preserved={preserved}");
    assert!(cov_before > 50);
    assert_eq!(
        preserved, cov_before,
        "lost {} of {cov_before} covered truth surface voxels",
        cov_before - preserved
    );

    // Cancel returns within 0.5 s (both pre-set and mid-run).
    let flag_now = AtomicBool::new(true);
    let t0 = std::time::Instant::now();
    assert!(run_close(&cap, &s, &flag_now).is_err());
    assert!(t0.elapsed().as_secs_f64() < 0.5);

    let flag_mid = std::sync::Arc::new(AtomicBool::new(false));
    let flag_bg = flag_mid.clone();
    std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(20));
        flag_bg.store(true, std::sync::atomic::Ordering::Relaxed);
    });
    let t1 = std::time::Instant::now();
    let res = run_close(&cap, &s, &flag_mid);
    let dt = t1.elapsed().as_secs_f64();
    assert!(res.is_err(), "mid-run cancel must abort");
    assert!(dt < 0.5, "cancel took {dt:.3} s >= 0.5 s");

    // Check the accuracy target last so a miss still exercises cancellation and coverage.
    assert!(
        s_after.p95_mm * 2.0 <= s_live.p95_mm,
        "HH_PRINT p95 must be at least 2x better: {:.3} -> {:.3} mm",
        s_live.p95_mm,
        s_after.p95_mm
    );
}

/// Target check: SC3 (390 deg) closes to <= 1 deg / 2 mm at 95 % and preserves surface area;
/// SC2 (120 deg) stays bit-for-bit unchanged.
#[test]
fn sc3_corrects_within_target_and_sc2_stays_bit_for_bit() {
    let s = ClosureSettings::default();
    let cancel = AtomicBool::new(false);

    // SC2 (120 deg) must stay bit-for-bit unchanged.
    let cap2 = run_capture(&sc2_spec());
    let cl2 = run_close(&cap2, &s, &cancel).unwrap();
    assert_eq!(cl2.outcome, Outcome::Unchanged(Reason::NeverCameBack));
    let live2_f: Vec<Transform> = cap2.keyframes.iter().map(|k| k.pose).collect();
    let live2_p: Vec<Transform> = cap2.pictures.iter().map(|(_, k)| k.sensor_pose).collect();
    assert_bit_identical_transforms(&cl2.frames, &live2_f, "SC2 frames");
    assert_bit_identical_transforms(&cl2.pictures, &live2_p, "SC2 pictures");

    // SC3 (390 deg) must be Corrected and reach <= 1.0 deg / 2.0 mm at 95 %.
    let cap3 = run_capture(&sc3_spec());
    let live3_f: Vec<Transform> = cap3.keyframes.iter().map(|k| k.pose).collect();
    let disc3: Vec<bool> = cap3.keyframes.iter().map(|k| k.discarded).collect();
    let s3_live = score_poses(&live3_f, &disc3, &cap3.truth, &cap3.points);
    let cl3 = run_close(&cap3, &s, &cancel).unwrap();
    let s3_after = score_poses(&cl3.frames, &disc3, &cap3.truth, &cap3.points);
    println!(
        "SC3: outcome={:?} loops={} gap {:.3}->{:.3} mm moved_max {:.2} mm | live med/p95 {:.3}/{:.3} mm ({:.3}/{:.3} deg) -> after med/p95 {:.3}/{:.3} mm ({:.3}/{:.3} deg) | proof={:?}",
        cl3.outcome,
        cl3.loops,
        cl3.gap_before_mm,
        cl3.gap_after_mm,
        cl3.moved_max_mm,
        s3_live.median_mm,
        s3_live.p95_mm,
        s3_live.median_deg,
        s3_live.p95_deg,
        s3_after.median_mm,
        s3_after.p95_mm,
        s3_after.median_deg,
        s3_after.p95_deg,
        cl3.proof
    );
    assert_eq!(cl3.outcome, Outcome::Corrected, "SC3 must be Corrected");
    assert!(
        s3_after.p95_deg <= 1.0 && s3_after.p95_mm <= 2.0,
        "SC3 target <= 1.0 deg / 2.0 mm at 95 %, got {:.3} deg / {:.3} mm",
        s3_after.p95_deg,
        s3_after.p95_mm
    );
    let (cov_before, preserved) =
        truth_area_coverage_preserved(&cap3, &live3_f, &cl3.frames, &disc3);
    assert!(cov_before > 50);
    assert_eq!(preserved, cov_before, "SC3 lost covered surface area");
}

/// Step 2 test: print-only pair poses fail on a part turning before a still, printed desk;
/// print + surface passes (or refuses bad poses).
#[test]
fn print_only_fails_before_still_printed_desk_while_print_and_surface_passes() {
    // A small textured vase turning before a strongly printed static desk: without the still-desk
    // filter + surface check, a print-only fit at a near-zero live relative pose (360-deg loop
    // where live drifted by 5 deg so rel_live ~ 0 deg) latches onto the still desk!
    let dist = 250.0f32;
    let motion = MockMotion {
        camera_distance_mm: Some(dist),
        texture_contrast: 0.55,
        texture_cell_mm: 8.0,
        vase_offset_mm: [45.0, 0.0],
        depth_noise_mm: 0.3,
        period_ms: 330,
        part: MockPart {
            shape: MockShape::Vase,
            scale: 0.95,
            printed_deg: 360.0,
            repeats_around_only: false,
            desk_print: 0.65,
        },
        ..sc2_motion(5.0)
    };
    let spec = turntable_scene("DESK_TEST", motion, 20, dist * 0.5, 500.0 * dist / 330.0);
    let cap = run_capture(&spec);
    let (stored, pics) = make_stored_and_pics(&cap);
    let cancel = AtomicBool::new(false);
    let s_full = ClosureSettings::default();
    let (views_full, _) = build_views(&stored, &pics, &s_full, &cancel).unwrap();
    assert!(views_full.len() >= 3, "views {}", views_full.len());

    let mut s_print_only = ClosureSettings::default();
    s_print_only.use_surface = false;
    s_print_only.check_surface_gap = false;
    s_print_only.filter_still_pixels = false;
    s_print_only.check_free_space = false;
    s_print_only.check_drift_bound = false;
    let (views_po, _) = build_views(&stored, &pics, &s_print_only, &cancel).unwrap();
    assert!(views_po.len() >= 3);

    // Pair (0, 1) where the part turned ~5-20 deg before the still printed desk:
    // print-only started at identity latches onto the still desk, whereas print + surface
    // strips the still desk and fits the turning part cleanly!
    let (a, b) = (0usize, 1usize);
    let ta = Pose::of(&cap.pic_truth[views_full[a].pic_idx]);
    let tb = Pose::of(&cap.pic_truth[views_full[b].pic_idx]);
    let rel_truth = tb.inverse().then(&ta);
    assert!(
        rel_truth.angle_deg() >= 4.0,
        "views 0 and 1 should be >= 4 deg apart, got {:.2}",
        rel_truth.angle_deg()
    );

    let print_only = fit_pair_from(&views_po, a, b, true, 360.0, Some(Pose::IDENTITY), &s_print_only);
    let po_err = print_only
        .as_ref()
        .map(|p| pair_truth_error(p, &views_po, &cap.pic_truth));
    let full = fit_pair_from(&views_full, a, b, true, 360.0, None, &s_full);
    let full_err = full
        .as_ref()
        .map(|p| pair_truth_error(p, &views_full, &cap.pic_truth));
    let mut s_diag = s_full.clone();
    s_diag.check_surface_gap = false;
    s_diag.check_drift_bound = false;
    let diag = fit_pair_from(&views_full, a, b, true, 360.0, None, &s_diag);
    println!(
        "still printed desk (truth turn {:.1} deg, feats {}/{}): print-only={:?} (err={:?}), print+surface={:?} (err={:?}), diag={:?}",
        rel_truth.angle_deg(),
        views_full[a].features.len(),
        views_full[b].features.len(),
        print_only.as_ref().map(|p| p.inliers_6px),
        po_err,
        full.as_ref().map(|p| (p.inliers_6px, p.surface_median_mm)),
        full_err,
        diag.as_ref().map(|p| (p.inliers_6px, p.total_matches, p.surface_compared, p.surface_median_mm, p.surface_share_05, p.diff_deg, p.through, pair_truth_error(p, &views_full, &cap.pic_truth)))
    );
    // Print-only accepts a wildly wrong pose (> 5 deg off, latched onto the still printed desk).
    let (po_deg, _) = po_err.expect("print-only must latch onto the still printed desk");
    assert!(
        po_deg > 5.0,
        "print-only should fail on the still printed desk, got {po_deg:.2} deg"
    );
    // Print + surface recovers the true turning object cleanly (< 1 deg / < 1 mm)!
    let (f_deg, f_mm) = full_err.expect("print+surface must pass on the turning part");
    assert!(
        f_deg < 1.0 && f_mm < 1.0,
        "print+surface error too large: {f_deg:.2} deg / {f_mm:.2} mm"
    );
    // And even when started at IDENTITY (18 deg off), print+surface must never accept the desk pose.
    if let Some(bad) = fit_pair_from(&views_full, a, b, true, 360.0, Some(Pose::IDENTITY), &s_full) {
        let (bd, bm) = pair_truth_error(&bad, &views_full, &cap.pic_truth);
        assert!(
            bd < 2.0 && bm < 2.0,
            "print+surface started at IDENTITY accepted wrong pose: {bd:.2} deg / {bm:.2} mm"
        );
    }
}

/// Step 2 diagnostic: check views, skipped_repeat, loop_cands, accepted_loops on all repeat scenes.
#[test]
#[ignore]
fn ap_step2_repeats() {
    let s = ClosureSettings::default();
    let cancel = AtomicBool::new(false);
    for spec in all_scenes().into_iter().filter(|sc| sc.name.starts_with("REP_")) {
        let cap = run_capture(&spec);
        let (stored, pics) = make_stored_and_pics(&cap);
        let (views, skipped) = build_views(&stored, &pics, &s, &cancel).unwrap();
        let (turn_cands, loop_cands) = select_pairs(&views, &s);
        let (turns, loops, _) = fit_all_pairs(&views, &turn_cands, &loop_cands, &s, &cancel).unwrap();
        eprintln!(
            "{:<16} kf={:>3} lost={:>2} pics={:>2} views={:>2} skip_rep={:>2} turn={:>2}/{:>2} loops={:>2}/{:>2}",
            cap.name,
            cap.keyframes.len(),
            cap.lost_frames,
            pics.len(),
            views.len(),
            skipped,
            turns.len(),
            turn_cands.len(),
            loops.len(),
            loop_cands.len()
        );
    }
}

/// Step 2 evaluation: inspect all accepted turn pairs and loop pairs against exact simulator truth
/// on SC3, SF_071_247, HH_PRINT, and SLE_420.
#[test]
#[ignore]
fn ap_step2_pairs_truth() {
    let scenes = [
        sc3_spec(),
        small_far_spec("SF_071_247", 0.71, 247.0, 30.0, 5.5, 78),
        handheld_sweep_spec("HH_PRINT", 0.5),
        live_spec("SLE_420", 8.0, 220.0, 0.2, 9.0, TurnProfile::Constant, 55),
    ];
    let s = ClosureSettings::default();
    let cancel = AtomicBool::new(false);
    for spec in &scenes {
        let cap = run_capture(spec);
        let (stored, pics) = make_stored_and_pics(&cap);
        let (views, skipped) = build_views(&stored, &pics, &s, &cancel).unwrap();
        let (turn_cands, loop_cands) = select_pairs(&views, &s);
        let (turns, loops, usual_thr) =
            fit_all_pairs(&views, &turn_cands, &loop_cands, &s, &cancel).unwrap();
        let stats = |list: &[scancraft_refine::closure::pairs::FittedPair]| {
            let mut errs: Vec<(f64, f64)> = list
                .iter()
                .map(|p| pair_truth_error(p, &views, &cap.pic_truth))
                .collect();
            let bad_3_5 = errs.iter().filter(|&&(d, m)| d > 3.0 || m > 5.0).count();
            let above_1_2 = errs.iter().filter(|&&(d, m)| d > 1.0 || m > 2.0).count();
            let max_d = errs.iter().map(|e| e.0).fold(0.0f64, f64::max);
            let max_m = errs.iter().map(|e| e.1).fold(0.0f64, f64::max);
            errs.sort_by(|a, b| a.0.total_cmp(&b.0));
            let med_d = errs.get(errs.len() / 2).map_or(0.0, |e| e.0);
            errs.sort_by(|a, b| a.1.total_cmp(&b.1));
            let med_m = errs.get(errs.len() / 2).map_or(0.0, |e| e.1);
            (med_d, max_d, med_m, max_m, above_1_2, bad_3_5)
        };
        let ts = stats(&turns);
        let ls = stats(&loops);
        println!(
            "{:<12} views {:>3} (skip {}) | turns {:>3}/{:>3} med {:.2}d/{:.2}mm max {:.2}d/{:.2}mm (>1/2: {}, >3/5: {}) | loops {:>3}/{:>3} med {:.2}d/{:.2}mm max {:.2}d/{:.2}mm (>1/2: {}, >3/5: {}) | thr {:.4}",
            cap.name,
            views.len(),
            skipped,
            turns.len(),
            turn_cands.len(),
            ts.0,
            ts.2,
            ts.1,
            ts.3,
            ts.4,
            ts.5,
            loops.len(),
            loop_cands.len(),
            ls.0,
            ls.2,
            ls.1,
            ls.3,
            ls.4,
            ls.5,
            usual_thr
        );
        assert_eq!(ls.5, 0, "{}: {} accepted loops > 3 deg or 5 mm wrong", cap.name, ls.5);
        if !loops.is_empty() {
            assert!(
                ls.4 as f64 / loops.len() as f64 <= 0.05 + 1e-9,
                "{}: {}/{} loops > 1 deg or 2 mm wrong",
                cap.name,
                ls.4,
                loops.len()
            );
        }
    }
}

// ---------------------------------------------------------------------------
// Step 5: four-state evaluation, speed/memory benchmark, ablations
// ---------------------------------------------------------------------------

fn cap_with_poses(cap: &PassCapture, poses: &[Transform], discarded: &[bool]) -> PassCapture {
    let mut keyframes = cap.keyframes.clone();
    let mut delta_by_num: std::collections::HashMap<(u32, u64), Pose> =
        std::collections::HashMap::new();
    for (i, kf) in keyframes.iter_mut().enumerate() {
        let live_p = Pose::of(&kf.pose);
        let new_p = Pose::of(&poses[i]);
        let (seg, num, _) = cap.meta[i];
        delta_by_num.insert((seg, num), new_p.then(&live_p.inverse()));
        kf.pose = poses[i];
        kf.discarded = discarded[i];
    }
    let mut pictures = cap.pictures.clone();
    for (seg, rgb) in &mut pictures {
        if let Some(d) = delta_by_num.get(&(*seg, rgb.depth_frame_index)) {
            rgb.sensor_pose = d.then(&Pose::of(&rgb.sensor_pose)).to_transform();
            rgb.camera_pose = d.then(&Pose::of(&rgb.camera_pose)).to_transform();
        }
    }
    PassCapture {
        name: cap.name.clone(),
        keyframes,
        meta: cap.meta.clone(),
        truth: cap.truth.clone(),
        pictures,
        pic_truth: cap.pic_truth.clone(),
        points: cap.points,
        total_frames: cap.total_frames,
        lost_frames: cap.lost_frames,
    }
}

fn outcome_short(o: Outcome) -> String {
    match o {
        Outcome::Corrected => "Corrected".into(),
        Outcome::Unchanged(Reason::TooFewPictures) => "Unch(TooFew)".into(),
        Outcome::Unchanged(Reason::NeverCameBack) => "Unch(NeverBack)".into(),
        Outcome::Unchanged(Reason::LoopsUnclear) => "Unch(Unclear)".into(),
        Outcome::Unchanged(Reason::AlreadyFits) => "Unch(AlreadyFits)".into(),
        Outcome::Unchanged(Reason::NotProven(r)) => format!("Unch(NotPrv:{r})"),
        Outcome::Unchanged(Reason::TooFar(deg)) => format!("Unch(TooFar:{deg})"),
    }
}

fn loop_truth_stats(
    cap: &PassCapture,
    s: &ClosureSettings,
) -> (usize, usize, usize, f64, f64) {
    let (stored, pics) = make_stored_and_pics(cap);
    let cancel = AtomicBool::new(false);
    let Ok((views, _)) = build_views(&stored, &pics, s, &cancel) else {
        return (0, 0, 0, 0.0, 0.0);
    };
    if views.len() < s.min_views {
        return (0, 0, 0, 0.0, 0.0);
    }
    let (tc, lc) = select_pairs(&views, s);
    if lc.is_empty() {
        return (0, 0, 0, 0.0, 0.0);
    }
    let Ok((_, loops, _)) = fit_all_pairs(&views, &tc, &lc, s, &cancel) else {
        return (0, 0, 0, 0.0, 0.0);
    };
    let mut bad_3_5 = 0usize;
    let mut above_1_2 = 0usize;
    let mut max_d = 0.0f64;
    let mut max_m = 0.0f64;
    for lp in &loops {
        let (d, m) = pair_truth_error(lp, &views, &cap.pic_truth);
        if d > 3.0 || m > 5.0 {
            bad_3_5 += 1;
        }
        if d > 1.0 || m > 2.0 {
            above_1_2 += 1;
        }
        max_d = max_d.max(d);
        max_m = max_m.max(m);
    }
    (loops.len(), above_1_2, bad_3_5, max_d, max_m)
}

/// Step 5: evaluates all 23 scenes (plus an edged Box scene for order comparison) in all four
/// states: live; live + refine_pass; live + close_pass; live + refine_pass + close_pass; plus
/// reverse order `live + close_pass + refine_pass`.
#[test]
#[ignore]
fn ap_four_states() {
    let s = ClosureSettings::default();
    let cancel = AtomicBool::new(false);
    let mut scenes = all_scenes();
    // Extra non-baseline edged-part scene to directly test refine_pass + close_pass order when
    // refine_pass actually changes the pass.
    let mut box_spec = sc3_spec();
    box_spec.name = "BOX_390".into();
    box_spec.motion.part.shape = MockShape::Box;
    scenes.push(box_spec);

    println!(
        "{:<16} | {:>3} {:>2} | {:<17} | {:<17} | {:<17} {:<17} {:>2} | {:<17} {:<17} {:>2} | {:<17} | loops (>1/2,>3/5,max)",
        "Scene", "kf", "pc", "Live med/p95(deg)", "Refine med/p95", "Close outcome", "Close med/p95(deg)", "lp", "Ref+Cls outcome", "Ref+Cls med/p95", "lp", "Cls+Ref med/p95"
    );
    println!("{}", "-".repeat(190));

    let mut total_loops = 0usize;
    let mut total_above_1_2 = 0usize;
    let mut total_bad_3_5 = 0usize;
    let mut sf_corrected = 0usize;
    let mut sf_total = 0usize;
    let mut violations: Vec<String> = Vec::new();

    for spec in &scenes {
        let cap = run_capture(spec);
        let live_f: Vec<Transform> = cap.keyframes.iter().map(|k| k.pose).collect();
        let live_p: Vec<Transform> = cap.pictures.iter().map(|(_, k)| k.sensor_pose).collect();
        let live_d: Vec<bool> = cap.keyframes.iter().map(|k| k.discarded).collect();

        // State 1: live
        let s1 = score_poses(&live_f, &live_d, &cap.truth, &cap.points);

        // State 2: live + refine_pass
        let (ref_f, ref_d, ref_tag) = run_refine(&cap);
        let s2 = score_poses(&ref_f, &ref_d, &cap.truth, &cap.points);

        // State 3: live + close_pass
        let cl3 = run_close(&cap, &s, &cancel).unwrap();
        let s3 = score_poses(&cl3.frames, &live_d, &cap.truth, &cap.points);
        let (n_lp, n_12, n_35, max_d, max_m) = loop_truth_stats(&cap, &s);
        total_loops += n_lp;
        total_above_1_2 += n_12;
        total_bad_3_5 += n_35;

        // State 4: live + refine_pass + close_pass
        let cap_ref = cap_with_poses(&cap, &ref_f, &ref_d);
        let cl4 = run_close(&cap_ref, &s, &cancel).unwrap();
        let s4 = score_poses(&cl4.frames, &ref_d, &cap.truth, &cap.points);

        // Reverse order: live + close_pass + refine_pass
        let cap_cl = cap_with_poses(&cap, &cl3.frames, &live_d);
        let (cr_f, cr_d, cr_tag) = run_refine(&cap_cl);
        let s_cr = score_poses(&cr_f, &cr_d, &cap.truth, &cap.points);

        println!(
            "{:<16} | {:>3} {:>2} | {:>4.2}/{:>4.2} ({:>4.2}d) | {:>4.2}/{:>4.2} {:<7} | {:<17} {:>4.2}/{:>4.2} ({:>4.2}d) {:>2} | {:<17} {:>4.2}/{:>4.2} ({:>4.2}d) {:>2} | {:>4.2}/{:>4.2} {:<7} | {} ({},{},{:.2}d/{:.2}m)",
            cap.name,
            cap.keyframes.len(),
            cap.pictures.len(),
            s1.median_mm, s1.p95_mm, s1.p95_deg,
            s2.median_mm, s2.p95_mm, if ref_tag.starts_with("Changed") { "Chg" } else { "Unch" },
            outcome_short(cl3.outcome), s3.median_mm, s3.p95_mm, s3.p95_deg, cl3.loops,
            outcome_short(cl4.outcome), s4.median_mm, s4.p95_mm, s4.p95_deg, cl4.loops,
            s_cr.median_mm, s_cr.p95_mm, if cr_tag.starts_with("Changed") { "Chg" } else { "Unch" },
            n_lp, n_12, n_35, max_d, max_m
        );

        // Assert every scene actually tracked and stored enough frames/pictures to test close_pass.
        if cap.keyframes.len() < 16 || cap.pictures.len() < 4 {
            violations.push(format!(
                "{}: too few stored frames/pics (kf={}, pics={})",
                cap.name,
                cap.keyframes.len(),
                cap.pictures.len()
            ));
        }
        if cap.name.starts_with("REP_") && (cap.keyframes.len() < 40 || cap.pictures.len() < 12) {
            violations.push(format!(
                "{}: repeat scene must track >= 40 kf and >= 12 pics (got kf={}, pics={})",
                cap.name,
                cap.keyframes.len(),
                cap.pictures.len()
            ));
        }
        // Check targets on the 23 standard scenes (and safety on BOX_390 too!).
        if n_35 > 0 {
            violations.push(format!("{}: {n_35} accepted loops > 3 deg or 5 mm wrong", cap.name));
        }
        if s3.median_mm > s1.median_mm + 0.05 || s3.p95_mm > s1.p95_mm + 0.10 {
            violations.push(format!(
                "{}: live+close worse than live ({:.3}/{:.3} -> {:.3}/{:.3})",
                cap.name, s1.median_mm, s1.p95_mm, s3.median_mm, s3.p95_mm
            ));
        }
        if s4.median_mm > s2.median_mm + 0.05 || s4.p95_mm > s2.p95_mm + 0.10 {
            violations.push(format!(
                "{}: refine+close worse than refine ({:.3}/{:.3} -> {:.3}/{:.3})",
                cap.name, s2.median_mm, s2.p95_mm, s4.median_mm, s4.p95_mm
            ));
        }
        if cap.name == "SC2" || cap.name.starts_with("REP_") {
            if cl3.outcome == Outcome::Corrected {
                violations.push(format!("{}: MUST NOT be Corrected (got {:?})", cap.name, cl3.outcome));
            }
            assert_bit_identical_transforms(&cl3.frames, &live_f, &format!("{} s3 frames", cap.name));
            assert_bit_identical_transforms(&cl3.pictures, &live_p, &format!("{} s3 pics", cap.name));
            if cl4.outcome == Outcome::Corrected {
                violations.push(format!("{}: Ref+Close MUST NOT be Corrected", cap.name));
            }
        }
        if cap.name == "SC3" {
            if cl3.outcome != Outcome::Corrected || s3.p95_deg > 1.0 || s3.p95_mm > 2.0 {
                violations.push(format!(
                    "SC3 missed target: {:?} {:.3} deg / {:.3} mm",
                    cl3.outcome, s3.p95_deg, s3.p95_mm
                ));
            }
        }
        if cap.name == "HH_PRINT" {
            if cl3.outcome != Outcome::Corrected || s3.p95_mm * 2.0 > s1.p95_mm {
                violations.push(format!(
                    "HH_PRINT missed 2x target: {:?} {:.3} -> {:.3} mm",
                    cl3.outcome, s1.p95_mm, s3.p95_mm
                ));
            }
        }
        if cap.name.starts_with("SF_") {
            sf_total += 1;
            if cl3.outcome == Outcome::Corrected {
                sf_corrected += 1;
            }
        }
        if cl3.outcome == Outcome::Corrected {
            let (cb, pres) = truth_area_coverage_preserved(&cap, &live_f, &cl3.frames, &live_d);
            if pres < cb {
                violations.push(format!(
                    "{}: lost truth surface voxels {pres}/{cb}",
                    cap.name
                ));
            }
        }
    }
    println!();
    println!(
        "Totals: accepted loops={total_loops}, >1deg/2mm={total_above_1_2} ({:.2}%), >3deg/5mm={total_bad_3_5} | Small-far Corrected: {sf_corrected}/{sf_total}",
        if total_loops > 0 { 100.0 * total_above_1_2 as f64 / total_loops as f64 } else { 0.0 }
    );
    assert_eq!(total_bad_3_5, 0, "loops > 3 deg / 5 mm: {total_bad_3_5}");
    if total_loops > 0 {
        assert!(
            total_above_1_2 as f64 / total_loops as f64 <= 0.05 + 1e-9,
            "more than 5% of loops > 1 deg / 2 mm: {total_above_1_2}/{total_loops}"
        );
    }
    assert!(violations.is_empty(), "Target violations:\n{}", violations.join("\n"));
}

fn read_proc_rss_mb() -> (f64, f64) {
    let Ok(s) = std::fs::read_to_string("/proc/self/status") else {
        return (0.0, 0.0);
    };
    let parse_kb = |key: &str| -> f64 {
        s.lines()
            .find_map(|l| l.strip_prefix(key))
            .and_then(|v| v.split_whitespace().next())
            .and_then(|n| n.parse::<f64>().ok())
            .unwrap_or(0.0)
            / 1024.0
    };
    (parse_kb("VmRSS:"), parse_kb("VmHWM:"))
}

/// Step 5 speed and memory target: 600 stored frames in <= 60 s (on 6 cores; note host core count)
/// and <= 1 GB RAM.
#[test]
#[ignore]
fn ap_perf_600() {
    measure_closure(600);
}

#[test]
#[ignore]
fn ap_perf_1000() {
    measure_closure(1000);
}

fn measure_closure(count: u64) {
    // 600 frames at 1.6 deg/frame (turn_every = 1) -> 600 stored keyframes (~150 RGB pics, >2.5
    // turns, exercising the 260-loop-candidate cap and full 4-fold hold-out proof).
    let mut spec = sc3_spec();
    spec.name = format!("PERF_{count}");
    spec.motion.turn_every = 1;
    spec.motion.turntable_step_rad = 1.6f32.to_radians();
    spec.schedule = FrameSchedule::Sequential(count);
    let cap = run_capture(&spec);
    let (stored, pics) = make_stored_and_pics(&cap);
    println!("Measuring closure for {} stored frames", stored.len());
    let (rss_before, hwm_before) = read_proc_rss_mb();
    let t0 = std::time::Instant::now();
    let cl = close_pass(
        &stored,
        &pics,
        &ClosureSettings::default(),
        &AtomicBool::new(false),
        &|_| {},
    )
    .unwrap();
    let elapsed = t0.elapsed().as_secs_f64();
    let (rss_after, hwm_after) = read_proc_rss_mb();
    let delta_mb = (hwm_after - hwm_before).max(rss_after - rss_before).max(0.0);
    println!(
        "PERF_{count}: stored={} pics={} views={} turns={} loops={} (cands={}) outcome={:?} | time={:.2} s on {} threads | VmRSS {:.1} -> {:.1} MB, VmHWM {:.1} -> {:.1} MB (close_pass delta {:.1} MB)",
        stored.len(),
        pics.len(),
        cl.proof.views,
        cl.proof.turn_links,
        cl.loops,
        cl.proof.loop_candidates,
        cl.outcome,
        elapsed,
        rayon::current_num_threads(),
        rss_before,
        rss_after,
        hwm_before,
        hwm_after,
        delta_mb
    );
    assert!(stored.len() + 10 >= count as usize, "expected ~{count} stored frames, got {}", stored.len());
    if count == 600 {
        assert_eq!(cl.outcome, Outcome::Corrected);
    } else {
        // The thousand-frame case exercises the proof even if the hidden
        // links fail it. A refusal must keep the original poses.
        assert_eq!(stored.len(), count as usize);
        assert!(cl.proof.hidden_live_median_mm > 0.0);
        if matches!(cl.outcome, Outcome::Unchanged(_)) {
            assert!(cl.frames.iter().zip(&stored).all(|(p, f)| p == &f.data.pose));
        }
    }
    assert!(elapsed <= 60.0, "{count} stored frames took {elapsed:.2} s > 60 s");
    assert!(delta_mb <= 1024.0, "close_pass memory delta {delta_mb:.1} MB > 1024 MB");
}

/// Step 5 ablations: switches off each of the 8 front-end rules in `ClosureSettings` one at a time
/// and checks that its dedicated scenario fails without it (the 5 solver/proof rules are verified
/// individually in `scancraft_refine::closure::tests::each_proof_and_clarity_rule_blocks_its_failure_mode`).
#[test]
#[ignore]
fn ap_ablations() {
    let base = ClosureSettings::default();
    let cancel = AtomicBool::new(false);
    let mut failures: Vec<String> = Vec::new();

    // 1. check_repeat: repeating fine print on REP_c9_r1 must track many pictures and be skipped
    //    when ON, kept when OFF.
    {
        let spec = all_scenes().into_iter().find(|sc| sc.name == "REP_c9_r1").unwrap();
        let cap = run_capture(&spec);
        let (stored, pics) = make_stored_and_pics(&cap);
        let (v_on, sk_on) = build_views(&stored, &pics, &base, &cancel).unwrap();
        let mut off = base.clone();
        off.check_repeat = false;
        let (v_off, sk_off) = build_views(&stored, &pics, &off, &cancel).unwrap();
        println!(
            "ABL check_repeat       | kf={} pics={} | ON: views={} skipped={} | OFF: views={} skipped={}",
            cap.keyframes.len(), pics.len(), v_on.len(), sk_on, v_off.len(), sk_off
        );
        if !(cap.keyframes.len() >= 40
            && pics.len() >= 12
            && sk_on >= 10
            && v_on.len() < base.min_views
            && sk_off == 0
            && v_off.len() >= base.min_views)
        {
            failures.push(format!(
                "check_repeat: kf={} pics={} ON=({},{}) OFF=({},{})",
                cap.keyframes.len(),
                pics.len(),
                v_on.len(),
                sk_on,
                v_off.len(),
                sk_off
            ));
        }
    }

    // 2. filter_still_pixels: centered axisymmetric vase turning before a strongly printed still
    //    desk, started at IDENTITY (where vase surface fits either way!).
    {
        let dist = 250.0f32;
        let motion = MockMotion {
            camera_distance_mm: Some(dist),
            texture_contrast: 0.45,
            texture_cell_mm: 8.0,
            vase_offset_mm: [0.0, 0.0],
            depth_noise_mm: 0.3,
            period_ms: 330,
            part: MockPart {
                shape: MockShape::Vase,
                scale: 0.95,
                printed_deg: 360.0,
                repeats_around_only: false,
                desk_print: 0.75,
            },
            ..sc2_motion(5.0)
        };
        let spec = turntable_scene("ABL_DESK_PX", motion, 20, dist * 0.5, 500.0 * dist / 330.0);
        let cap = run_capture(&spec);
        let (stored, pics) = make_stored_and_pics(&cap);
        let (v_on, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
        let p_on = fit_pair_from(&v_on, 0, 1, true, 360.0, Some(Pose::IDENTITY), &base);
        let err_on = p_on.as_ref().map(|p| pair_truth_error(p, &v_on, &cap.pic_truth).0);

        let mut off = base.clone();
        off.filter_still_pixels = false;
        let (v_off, _) = build_views(&stored, &pics, &off, &cancel).unwrap();
        let p_off = fit_pair_from(&v_off, 0, 1, true, 360.0, Some(Pose::IDENTITY), &off);
        let err_off = p_off.as_ref().map(|p| pair_truth_error(p, &v_off, &cap.pic_truth).0);
        println!(
            "ABL filter_still_pixels| ON: err={err_on:?} deg | OFF: err={err_off:?} deg"
        );
        if !(err_on.is_none_or(|d| d < 1.5) && err_off.is_some_and(|d| d > 3.0)) {
            failures.push(format!("filter_still_pixels: ON={err_on:?} OFF={err_off:?}"));
        }
    }

    // 3. filter_still_surface: offset vase turning before a plain still desk/wall; turning off
    //    ONLY filter_still_surface lets ~2000 still desk/wall points flood the surface fit and
    //    pulls the pose toward the still background (>3x worse translation error).
    {
        let dist = 250.0f32;
        let motion = MockMotion {
            camera_distance_mm: Some(dist),
            texture_contrast: 0.35,
            texture_cell_mm: 8.0,
            vase_offset_mm: [45.0, 0.0],
            depth_noise_mm: 0.3,
            period_ms: 330,
            part: MockPart {
                shape: MockShape::Vase,
                scale: 0.95,
                printed_deg: 360.0,
                repeats_around_only: false,
                desk_print: 0.0,
            },
            ..sc2_motion(5.0)
        };
        let spec = turntable_scene("ABL_DESK_SURF", motion, 20, dist * 0.5, 500.0 * dist / 330.0);
        let cap = run_capture(&spec);
        let (stored, pics) = make_stored_and_pics(&cap);
        let (views, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
        let p_on = fit_pair_from(&views, 0, 1, false, 15.0, None, &base);
        let err_on = p_on.as_ref().map(|p| pair_truth_error(p, &views, &cap.pic_truth));
        let mut off = base.clone();
        off.filter_still_surface = false;
        let p_off = fit_pair_from(&views, 0, 1, false, 15.0, None, &off);
        let err_off = p_off.as_ref().map(|p| pair_truth_error(p, &views, &cap.pic_truth));
        println!(
            "ABL filter_still_surf  | ON: err={err_on:?} (med={:?}, cmp={:?}) | OFF: err={err_off:?} (med={:?}, cmp={:?})",
            p_on.as_ref().map(|p| p.surface_median_mm),
            p_on.as_ref().map(|p| p.surface_compared),
            p_off.as_ref().map(|p| p.surface_median_mm),
            p_off.as_ref().map(|p| p.surface_compared)
        );
        if !(err_on.is_some_and(|(d, m)| d < 0.5 && m < 0.5)
            && (err_off.is_none()
                || err_off.is_some_and(|(d, m)| {
                    d > err_on.unwrap().0 * 2.0 || m > err_on.unwrap().1 * 2.5
                })))
        {
            failures.push(format!("filter_still_surface: ON={err_on:?} OFF={err_off:?}"));
        }
    }

    // 4. use_surface: offset vase with sparse print — print-only GN (use_surface = false) is
    //    significantly worse than joint print + surface GN (or loses loops).
    {
        let cap = run_capture(&sc3_spec());
        let (stored, pics) = make_stored_and_pics(&cap);
        let (views, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
        let (tc, lc) = select_pairs(&views, &base);
        let (_, lp_on, _) = fit_all_pairs(&views, &tc, &lc, &base, &cancel).unwrap();
        let mut off = base.clone();
        off.use_surface = false;
        let (_, lp_off, _) = fit_all_pairs(&views, &tc, &lc, &off, &cancel).unwrap();
        let mean_err = |list: &[scancraft_refine::closure::pairs::FittedPair]| -> (f64, f64) {
            if list.is_empty() {
                return (99.0, 99.0);
            }
            let (mut sd, mut sm) = (0.0, 0.0);
            for p in list {
                let (d, m) = pair_truth_error(p, &views, &cap.pic_truth);
                sd += d;
                sm += m;
            }
            (sd / list.len() as f64, sm / list.len() as f64)
        };
        let e_on = mean_err(&lp_on);
        let e_off = mean_err(&lp_off);
        println!(
            "ABL use_surface        | ON: {} loops mean {:.3}d/{:.3}mm | OFF: {} loops mean {:.3}d/{:.3}mm",
            lp_on.len(), e_on.0, e_on.1, lp_off.len(), e_off.0, e_off.1
        );
        if !(lp_on.len() >= 10
            && e_on.0 < 0.2
            && (lp_off.len() < lp_on.len() || e_off.0 > e_on.0 * 1.5 || e_off.1 > e_on.1 * 1.5))
        {
            failures.push(format!("use_surface: ON={:?} OFF={:?}", (lp_on.len(), e_on), (lp_off.len(), e_off)));
        }
    }

    // 5. check_surface_gap: a pair where print fits on a shifted surface with > 0.45 mm depth
    //    error is rejected when ON and accepted when OFF.
    {
        let mut box_spec = sc3_spec();
        box_spec.name = "ABL_GAP".into();
        box_spec.motion.part.shape = MockShape::Box;
        box_spec.schedule = FrameSchedule::Sequential(40);
        let mut cap = run_capture(&box_spec);
        let idx1 = {
            let (stored, pics) = make_stored_and_pics(&cap);
            let (views, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
            views[1].stored_idx
        };
        for (p, _) in &mut cap.keyframes[idx1].registration {
            p[1] += 2.0;
        }
        let (stored, pics) = make_stored_and_pics(&cap);
        let (views, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
        let mut s_on = base.clone();
        s_on.use_surface = false;
        let p_on = fit_pair_from(&views, 0, 1, false, 10.0, None, &s_on);
        let mut s_off = s_on.clone();
        s_off.check_surface_gap = false;
        let p_off = fit_pair_from(&views, 0, 1, false, 10.0, None, &s_off);
        println!(
            "ABL check_surface_gap  | ON: accepted={} | OFF: accepted={} (med={:?} mm)",
            p_on.is_some(),
            p_off.is_some(),
            p_off.as_ref().map(|p| p.surface_median_mm)
        );
        if !(p_on.is_none() && p_off.is_some()) {
            failures.push(format!("check_surface_gap: ON={} OFF={}", p_on.is_some(), p_off.is_some()));
        }
    }

    // 6. check_drift_bound: a true loop whose live pose was artificially drifted by 16 deg
    //    (>15 deg cap, still inside the 120 px loop search window) is rejected when ON and
    //    accepted when OFF.
    {
        let cap = run_capture(&handheld_sweep_spec("ABL_DRIFT", 0.5));
        let (stored, pics) = make_stored_and_pics(&cap);
        let (mut views, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
        let (_, lc) = select_pairs(&views, &base);
        let (ca, cb, cway) = lc[0];
        let rot16 = Pose {
            q: glam::DQuat::from_rotation_y(16.0f64.to_radians()),
            t: DVec3::ZERO,
        };
        views[cb].pose = views[cb].pose.then(&rot16);
        let p_on = fit_pair_from(&views, ca, cb, true, cway, None, &base);
        let mut off = base.clone();
        off.check_drift_bound = false;
        let p_off = fit_pair_from(&views, ca, cb, true, cway, None, &off);
        println!(
            "ABL check_drift_bound  | ON: accepted={} | OFF: accepted={} (diff={:?} deg)",
            p_on.is_some(),
            p_off.is_some(),
            p_off.as_ref().map(|p| p.diff_deg)
        );
        if !(p_on.is_none() && p_off.is_some()) {
            failures.push(format!("check_drift_bound: ON={} OFF={}", p_on.is_some(), p_off.is_some()));
        }
    }

    // 7. check_rival: 45-deg repeating cylinder admits 0 loops when ON and >0 loops when OFF.
    {
        let cap = repeated_cylinder();
        let (stored, pics) = make_stored_and_pics(&cap);
        let (views, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
        let (tc, lc) = select_pairs(&views, &base);
        let (_, lp_on, _) = fit_all_pairs(&views, &tc, &lc, &base, &cancel).unwrap();
        let mut off = base.clone();
        off.check_rival = false;
        let (_, lp_off, _) = fit_all_pairs(&views, &tc, &lc, &off, &cancel).unwrap();
        println!(
            "ABL check_rival        | ON: loops={} | OFF: loops={}",
            lp_on.len(), lp_off.len()
        );
        if !(lp_on.is_empty() && !lp_off.is_empty()) {
            failures.push(format!("check_rival: ON={} OFF={}", lp_on.len(), lp_off.len()));
        }
    }

    // 8. check_free_space: a pair whose stored FreeSpaceView depth sits 40 mm behind the surface
    //    (so the partner's points sit 40 mm in front of it, seeing straight through free space)
    //    is rejected when ON and accepted when OFF.
    {
        let mut cap = run_capture(&handheld_sweep_spec("ABL_FREE", 0.5));
        let (target_stored, target_a, target_b) = {
            let (stored, pics) = make_stored_and_pics(&cap);
            let (views, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
            let (_, lc) = select_pairs(&views, &base);
            let (ca, cb, _) = lc[0];
            (views[ca].stored_idx, ca, cb)
        };
        if let Some(old_v) = cap.keyframes[target_stored].view.take() {
            let step = (40.0f32 / old_v.scale_mm()).round() as u16;
            let shifted: Vec<u16> = old_v
                .near_u16()
                .iter()
                .map(|&d| if d == 0 { 0 } else { d.saturating_add(step) })
                .collect();
            cap.keyframes[target_stored].view = scancraft_slam::FreeSpaceView::from_u16(
                old_v.width(),
                old_v.height(),
                old_v.intrinsics(),
                old_v.scale_mm(),
                shifted,
            );
        }
        let (stored, pics) = make_stored_and_pics(&cap);
        let (views, _) = build_views(&stored, &pics, &base, &cancel).unwrap();
        let (tc, lc) = select_pairs(&views, &base);
        let (_, lp_on, thr) = fit_all_pairs(&views, &tc, &lc, &base, &cancel).unwrap();
        let mut off = base.clone();
        off.check_free_space = false;
        let (_, lp_off, _) = fit_all_pairs(&views, &tc, &lc, &off, &cancel).unwrap();
        let has_on = lp_on.iter().any(|p| p.a == target_a && p.b == target_b);
        let has_off = lp_off.iter().any(|p| p.a == target_a && p.b == target_b);
        println!(
            "ABL check_free_space   | ON: loop_kept={has_on} (total={}, thr={thr:.4}) | OFF: loop_kept={has_off} (total={})",
            lp_on.len(), lp_off.len()
        );
        if !(!has_on && has_off) {
            failures.push(format!("check_free_space: ON={has_on} OFF={has_off}"));
        }
    }
    assert!(failures.is_empty(), "Ablation failures:\n{}", failures.join("\n"));
}

/// Deterministic SplitMix64 PRNG for the one-shot 20-random-scenes hold-out test.
struct Rng64(u64);
impl Rng64 {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e3779b97f4a7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        z ^ (z >> 31)
    }
    fn f32(&mut self, lo: f32, hi: f32) -> f32 {
        let u = (self.next() >> 40) as f32 / ((1u32 << 24) as f32);
        lo + u * (hi - lo)
    }
    fn usize(&mut self, n: usize) -> usize {
        (self.next() as usize) % n
    }
}

fn random_scene_named(prefix: &str, idx: u64, seed: u64) -> (SceneSpec, String) {
    let mut rng = Rng64(seed);
    let kind = rng.usize(5); // 0,1: turntable full turn; 2: turntable open; 3: handheld sweep; 4: turntable w/ desk print or repeat
    let shapes = [MockShape::Vase, MockShape::Cylinder, MockShape::Box];
    let shape = shapes[rng.usize(shapes.len())];
    let scale = rng.f32(0.72, 1.12);
    let contrast = rng.f32(0.20, 0.55);
    let cell_mm = rng.f32(7.5, 13.5);
    let noise_mm = rng.f32(0.15, 0.40);
    let name = format!("{prefix}_{idx:02}");

    if kind == 3 {
        let desk_print = if rng.usize(2) == 0 { 0.0 } else { rng.f32(0.35, 0.65) };
        let half_steps = 36 + rng.usize(20) as u64; // 36..55 -> ~108..165 deg sweep out and back
        let step_deg = rng.f32(2.4, 3.3);
        let dist = rng.f32(235.0, 295.0);
        let motion = MockMotion {
            camera_distance_mm: Some(dist),
            // SweepOutBack strides by 2 render indices per frame, so half step_deg gives step_deg/frame.
            orbit_step_rad: (step_deg * 0.5).to_radians(),
            turntable_step_rad: 0.0,
            period_ms: 200,
            hand_turn: Some((u64::MAX, u64::MAX)),
            smooth_textured_vase: true,
            vase_offset_mm: [rng.f32(0.0, 20.0), 0.0],
            spin_cue_only_on_object: true,
            static_clutter: false,
            depth_noise_mm: noise_mm,
            texture_contrast: contrast,
            texture_cell_mm: cell_mm,
            part: MockPart {
                shape,
                scale,
                printed_deg: 360.0,
                repeats_around_only: false,
                desk_print,
            },
            ..MockMotion::default()
        };
        let desc = format!(
            "hh {:?} s={:.2} d={:.0} dp={:.2} st={:.1}d*{}",
            shape, scale, dist, desk_print, step_deg, half_steps
        );
        let spec = SceneSpec {
            name,
            config: color_config(TurntableMode::HandheldFreeform),
            motion,
            schedule: FrameSchedule::SweepOutBack { half_steps },
            force_no_support: false,
            all_scope: false,
            use_imu: false,
            near: dist * 0.45,
            far: 550.0,
            fit_weight: 3.0,
        };
        return (spec, desc);
    }

    let dist = rng.f32(155.0, 250.0);
    let offset = rng.f32(0.0, 48.0);
    let is_open = kind == 2;
    let is_repeat = kind == 4 && rng.usize(2) == 0;
    let desk_print = if kind == 4 && !is_repeat { rng.f32(0.35, 0.65) } else { 0.0 };
    let total_deg = if is_open {
        rng.f32(130.0, 255.0)
    } else {
        rng.f32(390.0, 450.0)
    };
    let mut step_deg = if is_open {
        rng.f32(2.0, 4.5)
    } else {
        rng.f32(2.0, 3.6) // ~110..220 frames -> 28..55 pics
    };
    let profile = match rng.usize(3) {
        0 => TurnProfile::Constant,
        1 => TurnProfile::Uneven {
            amp: rng.f32(0.15, 0.35),
            period_frames: rng.f32(8.0, 16.0),
        },
        _ => TurnProfile::StopGo { run: 6, stop: 2 },
    };
    let (repeat_cells, repeats_around) = if is_repeat {
        if rng.usize(2) == 0 { (2, false) } else { (4, true) }
    } else {
        (0, false)
    };
    if repeat_cells > 0 {
        step_deg = step_deg.min(3.0);
    }
    let extra = if repeat_cells > 0 { 20 } else { 0 };
    let frames = ((total_deg / step_deg).ceil() as u64 + extra).clamp(40, 260);
    let motion = MockMotion {
        camera_distance_mm: Some(dist),
        turntable_step_rad: step_deg.to_radians(),
        turn_every: 1,
        turn_profile: profile,
        period_ms: 250,
        depth_noise_mm: noise_mm,
        texture_contrast: contrast,
        texture_cell_mm: cell_mm,
        texture_repeat_cells: repeat_cells,
        vase_offset_mm: [offset, 0.0],
        part: MockPart {
            shape,
            scale,
            printed_deg: 360.0,
            repeats_around_only: repeats_around,
            desk_print,
        },
        ..sc2_motion(step_deg)
    };
    let desc = format!(
        "tt {:?} {:.0}d s={:.2} d={:.0} c={:.2} off={:.0} dp={:.2} rep={}{}",
        shape,
        frames as f32 * step_deg,
        scale,
        dist,
        contrast,
        offset,
        desk_print,
        repeat_cells,
        if repeats_around { "a" } else { "" }
    );
    let mut spec = turntable_scene(&name, motion, frames, dist * 0.5, 500.0 * dist / 330.0);
    if repeat_cells > 0 {
        spec.force_no_support = false;
    }
    (spec, desc)
}

fn random_scene(seed: u64) -> (SceneSpec, String) {
    random_scene_named("RND", seed.saturating_sub(2026122400), seed)
}

fn run_random_holdout(prefix: &str, start_seed: u64, count: u64, label: &str) {
    let s = ClosureSettings::default();
    let cancel = AtomicBool::new(false);
    println!(
        "{:<7} | {:<48} | {:>3} {:>2} | {:<17} | {:<17} | {:<17} | {:>2} | loops (>1/2,>3/5,max)",
        "Scene", "Params", "kf", "pc", "Live med/p95(deg)", "Outcome", "Close med/p95(d)", "lp"
    );
    println!("{}", "-".repeat(155));

    let mut corrected = 0usize;
    let mut total_loops = 0usize;
    let mut total_12 = 0usize;
    let mut total_35 = 0usize;
    let mut regressions: Vec<String> = Vec::new();

    for offset in 0..count {
        let seed = start_seed + offset;
        let (spec, desc) = random_scene_named(prefix, offset + 1, seed);
        let cap = run_capture(&spec);
        let live_f: Vec<Transform> = cap.keyframes.iter().map(|k| k.pose).collect();
        let live_d: Vec<bool> = cap.keyframes.iter().map(|k| k.discarded).collect();
        let s1 = score_poses(&live_f, &live_d, &cap.truth, &cap.points);
        let cl = run_close(&cap, &s, &cancel).unwrap();
        let s3 = score_poses(&cl.frames, &live_d, &cap.truth, &cap.points);
        let (n_lp, n_12, n_35, max_d, max_m) = loop_truth_stats(&cap, &s);
        if cl.outcome == Outcome::Corrected {
            corrected += 1;
        }
        total_loops += n_lp;
        total_12 += n_12;
        total_35 += n_35;

        println!(
            "{:<7} | {:<48} | {:>3} {:>2} | {:>4.2}/{:>4.2} ({:>4.2}d) | {:<17} | {:>4.2}/{:>4.2} ({:>4.2}d) | {:>2} | {} ({},{},{:.2}d/{:.2}m)",
            cap.name,
            desc,
            cap.keyframes.len(),
            cap.pictures.len(),
            s1.median_mm,
            s1.p95_mm,
            s1.p95_deg,
            outcome_short(cl.outcome),
            s3.median_mm,
            s3.p95_mm,
            s3.p95_deg,
            cl.loops,
            n_lp,
            n_12,
            n_35,
            max_d,
            max_m
        );

        if cap.keyframes.len() < 20 || cap.pictures.len() < 6 {
            regressions.push(format!(
                "{} ({desc}): too few stored frames/pics (kf={}, pics={})",
                cap.name,
                cap.keyframes.len(),
                cap.pictures.len()
            ));
        }
        if s3.median_mm > s1.median_mm + 0.05 || s3.p95_mm > s1.p95_mm + 0.10 {
            regressions.push(format!(
                "{} ({desc}): worse than live ({:.3}/{:.3} -> {:.3}/{:.3})",
                cap.name, s1.median_mm, s1.p95_mm, s3.median_mm, s3.p95_mm
            ));
        }
        if n_35 > 0 {
            regressions.push(format!("{} ({desc}): {n_35} loops > 3 deg / 5 mm", cap.name));
        }
        if spec.motion.texture_repeat_cells > 0 && cl.outcome == Outcome::Corrected {
            regressions.push(format!("{} ({desc}): repeat scene was Corrected!", cap.name));
        }
    }
    println!();
    println!(
        "{label} SUMMARY: corrected={corrected}/{count}, loops={total_loops}, >1deg/2mm={total_12} ({:.2}%), >3deg/5mm={total_35}, regressions={}",
        if total_loops > 0 { 100.0 * total_12 as f64 / total_loops as f64 } else { 0.0 },
        regressions.len()
    );
    assert!(regressions.is_empty(), "{label} regressions:\n{}", regressions.join("\n"));
}

/// Hold-out check: original 20 random scenes (2026122401..=2026122420), repeated after fixing
/// Findings 1-6 (including HandheldFreeform and tracked repeats).
#[test]
#[ignore]
fn ap_random_20() {
    run_random_holdout("RND", 2026122401, 20, "RANDOM-20");
}

/// Fresh hold-out check after review fixes: 20 never-used seeds (2026122501..=2026122520), run
/// once on frozen post-review code to verify `live_step_sigma_mm = 0.1` and all review fixes.
#[test]
#[ignore]
fn ap_random_fresh_20() {
    run_random_holdout("FRH", 2026122501, 20, "FRESH-20");
}
