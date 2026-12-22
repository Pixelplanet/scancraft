//! Colour-geometry scenes (stages S0/S1 of the plan in
//! `docs/reports/2026-12-21-colour-geometry-s1.md`): simulator turntable and handheld passes
//! whose per-frame poses, colour proposals, fit diagnostics and timings are recorded and reduced
//! to the truth metrics of `common/colour_metrics.rs`.
//!
//! Baselines run with `ColourGeometryOptions::off()` (the old code, bit for bit) and assert the
//! defect the scene exists to show; the S1 tests run the same scene with `anchor,edge` and compare.
//! Long scenes are `#[ignore]`d with the `cg_` prefix:
//!
//! `cargo test --release -p scancraft-pipeline --test colour_geometry -- --ignored --nocapture`

#[path = "common/colour_metrics.rs"]
mod colour_metrics;

use colour_metrics::{compose, compute, match_runs, object_errors, FrameRec, Metrics};
use glam::Quat;
use scancraft_core::Transform;
use scancraft_color::{AcceptKind, ColorTrackCounters};
use scancraft_driver::mock::{MockDevice, MockMotion, TurnProfile, WeakTexture};
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::color::ColourEstimatorStats;
use scancraft_pipeline::{pipeline_with, ColourGeometryOptions, PipelineOptions, TurntableState};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};
use std::sync::Mutex;

/// The prof table is process-wide: scene runs serialize on this lock so per-frame `take_report`
/// calls of one run never clear another run's spans (tests in this binary run on several threads).
static RUN_LOCK: Mutex<()> = Mutex::new(());

/// Texture tuning of the smooth vase (S0e), found with `cg_texture_tuning` and a 480-frame
/// probe (numbers in the report): cell 12 mm, contrast 0.2 gives, on the forced NoSupport vase
/// scene, median 49 inliers (live C2: 33-62), max 66 — never Fixed, every estimate a Prior as
/// live — and, below the 80-inlier keyframe floor on every frame, the legacy "every frame is a
/// keyframe" odometry regime the plan's measured basis describes (479 of 480 frames forced).
const TUNED_CELL_MM: f32 = 12.0;
const TUNED_CONTRAST: f32 = 0.2;

/// The vase scenes frame the object large, as an operator framing a part does (see the report:
/// at the default 330 mm the object is a small part of the whole frame a NoSupport pass
/// registers and the static platter and desk outvote it in both colour and ICP, which no live
/// pass shows). 150 mm puts the vase over most of the frame.
const VASE_CAMERA_DISTANCE_MM: f32 = 150.0;
/// The depth window of the vase scenes. The near limit stays open (80 mm) so it never cuts
/// through the turning vase — a near edge fixed to the sensor pulls tracking towards "no motion"
/// (mock.rs). The far limit is the live POP 4 Full-field window's 500 mm scaled by the framing
/// (150/330): with the far limit open (450 mm) the static far desk and wall fill a NoSupport
/// pass, the final pose stops following colour (share 0.007 against live C2's 0.50) and the pass
/// freezes — which no live pass shows (report section "Scene framing").
const VASE_NEAR_MM: f32 = 80.0;
const VASE_FAR_MM: f32 = 500.0 * VASE_CAMERA_DISTANCE_MM / 330.0;

static SHT_BEFORE: TurnProfile = TurnProfile::Uneven { amp: 0.6, period_frames: 60.0 };
static SHT_AFTER: TurnProfile = TurnProfile::StopGo { run: 90, stop: 30 };

/// The SC2W washout profile (tuned with `cg_sc2w_probe`; numbers in the stage-2 report): at
/// SC2's 0.25 deg a frame the 3 deg window is 12 frames, recurring every 30 deg (120 frames).
const SC2W_PERIOD_DEG: f32 = 30.0;
const SC2W_WIDTH_DEG: f32 = 3.0;
const SC2W_START_DEG: f32 = 10.1;
const SC2W_CONTRAST: f32 = 0.79;

#[derive(Clone, Copy)]
enum Expect {
    /// After every processed frame the turntable state must be this (forced NoSupport; handheld
    /// passes have no filter at all).
    EveryFrame(Option<TurntableState>),
    /// The state must reach this within the first frames and hold to the end (support found).
    Reaches(TurntableState),
}

struct SceneSpec {
    name: &'static str,
    config: ScanConfig,
    motion: MockMotion,
    frames: u64,
    force_no_support: bool,
    expect: Expect,
    /// The depth window's near and far limits (mm).
    near: f32,
    far: f32,
}

struct SceneRun {
    recs: Vec<FrameRec>,
    metrics: Metrics,
    counters: Option<ColorTrackCounters>,
    stats: Option<ColourEstimatorStats>,
}

fn off() -> PipelineOptions {
    PipelineOptions::default()
}

fn anchor_edge() -> PipelineOptions {
    only("anchor,edge")
}

fn only(spec: &str) -> PipelineOptions {
    PipelineOptions {
        colour_geometry: ColourGeometryOptions::parse(spec).unwrap(),
        ..PipelineOptions::default()
    }
}

fn recommended() -> PipelineOptions {
    PipelineOptions {
        colour_geometry: ColourGeometryOptions::recommended(),
        ..PipelineOptions::default()
    }
}

fn color_config(turntable_mode: TurntableMode) -> ScanConfig {
    ScanConfig {
        turntable_mode,
        tracking: TrackingMode::Color,
        color_texture: false,
        ..ScanConfig::default()
    }
}

fn feature_config(turntable_mode: TurntableMode) -> ScanConfig {
    ScanConfig {
        turntable_mode,
        tracking: TrackingMode::Feature,
        color_texture: false,
        ..ScanConfig::default()
    }
}

/// The SC2 scene motion: a smooth textured vase off the platter axis, the spin cue on the object
/// only, static clutter in the world frame, at `step_deg` per frame.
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

fn forced(name: &'static str, config: ScanConfig, motion: MockMotion, frames: u64, near: f32) -> SceneSpec {
    SceneSpec {
        name,
        config,
        motion,
        frames,
        force_no_support: true,
        expect: Expect::EveryFrame(Some(TurntableState::NoSupport)),
        near,
        far: 450.0,
    }
}

fn sc2(frames: u64) -> SceneSpec {
    forced("SC2", color_config(TurntableMode::TurntableContinuous), sc2_motion(0.25), frames, VASE_NEAR_MM).with_far(VASE_FAR_MM)
}

/// SC3 turns the vase all the way round. At SC2's 150 mm the off-axis vase comes closer than the
/// 100 mm the simulator's depth is clamped at (turn 190-355 deg): its front became a flat plate
/// and every tracker lost it there. 185 mm keeps it in range.
fn sc3(frames: u64) -> SceneSpec {
    let motion = MockMotion { camera_distance_mm: Some(185.0), ..sc2_motion(0.75) };
    forced("SC3", color_config(TurntableMode::TurntableContinuous), motion, frames, VASE_NEAR_MM).with_far(500.0 * 185.0 / 330.0)
}

/// SC2W (stage S4, brief item 4): SC2 with stretches of frames whose visible texture gives only
/// a few colour matches — a veiling-glare washout ([`WeakTexture`]) over the colour rendering
/// while the turn angle is inside a profile window. At SC2's 0.25 deg a frame a 3 deg window is
/// 12 frames, recurring every 30 deg (120 frames): windows at frames 41-52, 161-172, ...
fn sc2w(frames: u64) -> SceneSpec {
    let mut motion = sc2_motion(0.25);
    motion.weak_texture = Some(WeakTexture {
        period_deg: SC2W_PERIOD_DEG,
        width_deg: SC2W_WIDTH_DEG,
        start_deg: SC2W_START_DEG,
        contrast: SC2W_CONTRAST,
    });
    forced("SC2W", color_config(TurntableMode::TurntableContinuous), motion, frames, VASE_NEAR_MM).with_far(VASE_FAR_MM)
}

fn sc60(frames: u64) -> SceneSpec {
    forced(
        "SC60",
        color_config(TurntableMode::TurntableContinuous),
        MockMotion {
            turntable_step_rad: 0.3f32.to_radians(),
            static_clutter: true,
            ..MockMotion::default()
        },
        frames,
        150.0,
    )
}

fn sc60n(frames: u64) -> SceneSpec {
    let mut spec = sc60(frames);
    spec.name = "SC60n";
    spec.motion.depth_noise_mm = 0.8;
    spec
}

fn sxc(frames: u64) -> SceneSpec {
    SceneSpec {
        name: "SXC",
        config: color_config(TurntableMode::TurntableContinuous),
        motion: MockMotion {
            turntable_step_rad: 0.75f32.to_radians(),
            ..MockMotion::default()
        },
        frames,
        force_no_support: false,
        expect: Expect::Reaches(TurntableState::Cropped),
        near: 150.0,
        far: 450.0,
    }
}

fn sht(frames: u64) -> SceneSpec {
    let mut motion = sc2_motion(0.25);
    motion.turn_profile = TurnProfile::Switch { at: 240, before: &SHT_BEFORE, after: &SHT_AFTER };
    forced("SHT", color_config(TurntableMode::TurntableContinuous), motion, frames, VASE_NEAR_MM).with_far(VASE_FAR_MM)
}

fn scs(frames: u64) -> SceneSpec {
    SceneSpec {
        force_no_support: false,
        expect: Expect::Reaches(TurntableState::Cropped),
        ..sc2(frames)
    }
    .with_name("SCS")
}

fn shh(frames: u64) -> SceneSpec {
    SceneSpec {
        name: "SHH",
        config: color_config(TurntableMode::HandheldFreeform),
        motion: MockMotion {
            hand_turn: Some((2, frames)),
            orbit_step_rad: 0.0,
            turntable_step_rad: 0.5f32.to_radians(),
            smooth_textured_vase: true,
            vase_offset_mm: [40.0, 0.0],
            texture_cell_mm: TUNED_CELL_MM,
            texture_contrast: TUNED_CONTRAST,
            camera_distance_mm: Some(VASE_CAMERA_DISTANCE_MM),
            ..MockMotion::default()
        },
        frames,
        force_no_support: false,
        expect: Expect::EveryFrame(None),
        near: VASE_NEAR_MM,
        far: VASE_FAR_MM,
    }
}

impl SceneSpec {
    fn with_name(mut self, name: &'static str) -> Self {
        self.name = name;
        self
    }

    fn with_far(mut self, far: f32) -> Self {
        self.far = far;
        self
    }
}

/// One scene run: every frame's pose, truth, colour record, fit diagnostic and span timings.
fn run_scene(spec: &SceneSpec, options: &PipelineOptions) -> SceneRun {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut pipeline = pipeline_with(&spec.config, spec.near, spec.far, options).expect("pipeline builds");
    if spec.force_no_support {
        pipeline.force_turntable_no_support(None);
    }
    // The simulator's IMU reports the scanner's orientation in the world (identity mounting).
    let mut tracker = Tracker::with_config(TrackerConfig {
        fusion_voxel_mm: 0.8,
        imu_to_sensor: Some(Quat::IDENTITY),
        ..TrackerConfig::default()
    });
    scancraft_core::prof::set_enabled(true);
    let mut recs = Vec::with_capacity(spec.frames as usize);
    let mut states: Vec<Option<TurntableState>> = Vec::new();
    let mut frames = SceneFrames::new(spec);
    for i in 1..=spec.frames {
        let frame = frames.frame(i);
        let truth = MockDevice::scan_truth(&spec.config, &spec.motion, i);
        scancraft_core::prof::take_report(); // clear anything the frame render left
        let status = pipeline.process(&frame, &mut tracker);
        let report = scancraft_core::prof::take_report();
        let span_ms = |name: &str| {
            report.iter().find(|(n, _, _)| *n == name).map_or(0.0, |(_, _, ms)| *ms as f32)
        };
        let state = pipeline.turntable_state();
        states.push(state);
        match spec.expect {
            Expect::EveryFrame(want) => {
                assert_eq!(state, want, "{}: turntable state after frame {i}", spec.name)
            }
            Expect::Reaches(_) => {}
        }
        let rec = pipeline.pose.as_ref().and_then(|p| p.colour_record());
        let fit = tracker.last_fit();
        let (skipped, lost) = match &status {
            None => (true, false),
            Some(s) => (false, s.state == TrackingState::Lost),
        };
        let est = status.as_ref().map_or(tracker.current_pose, |s| s.current_pose);
        recs.push(FrameRec {
            index: i,
            skipped,
            lost,
            est,
            truth,
            proposal: rec.and_then(|r| r.pose),
            kind: rec.and_then(|r| r.kind),
            withheld: rec.is_some_and(|r| r.withheld),
            matches: rec.map_or(0, |r| r.matches),
            inliers: rec.map_or(0, |r| r.inliers),
            keyframe: status.as_ref().and_then(|s| s.keyframe).is_some(),
            conflict: status.as_ref().map_or(0.0, |s| s.visibility_conflict),
            fit_start: fit.start,
            colour_disagreed: fit.colour_disagreed,
            verdict: fit.verdict,
            accept: rec.map_or(AcceptKind::NoPending, |r| r.accept.kind),
            dev_deg: rec.map_or(f32::NAN, |r| r.accept.dev_deg),
            dev_mm: rec.map_or(f32::NAN, |r| r.accept.dev_mm),
            color_ms: pipeline.color_estimate_ms,
            pose_ms: span_ms("pl.pose"),
            register_ms: span_ms("slam.register"),
        });
    }
    scancraft_core::prof::set_enabled(false);
    if let Expect::Reaches(want) = spec.expect {
        let first = states.iter().position(|s| *s == Some(want));
        assert_eq!(states.last(), Some(&Some(want)), "{}: final turntable state", spec.name);
        assert!(first.is_some_and(|f| f < 6), "{}: state {want:?} reached at frame {:?}", spec.name, first);
    }
    let counters = pipeline.pose.as_ref().and_then(|p| p.colour_counters());
    let stats = pipeline.colour_estimator_stats();
    let metrics = compute(&recs);
    dump_frames(spec, options, &recs);
    SceneRun { recs, metrics, counters, stats }
}

/// The rendered frames of a scene. With `CG_CACHE=<dir>` the pixels are kept on disk (about 2 MB
/// a frame, outside the repository), because rendering takes several times as long as tracking
/// and every option set sees the same frames. Only for scenes whose scanner stands still, where
/// nothing but the pixels and the clock differs between frames.
struct SceneFrames<'a> {
    spec: &'a SceneSpec,
    dir: Option<std::path::PathBuf>,
    template: Option<scancraft_core::SensorFrame>,
}

impl<'a> SceneFrames<'a> {
    fn new(spec: &'a SceneSpec) -> Self {
        let still = spec.motion.sway.is_none() && spec.motion.disturb_frames.is_none() && (spec.config.turntable_mode.is_turntable() || spec.motion.orbit_step_rad == 0.0);
        let key = format!("{:?}|{:?}", spec.motion, spec.config).bytes().fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ b as u64).wrapping_mul(0x100_0000_01b3));
        let dir = std::env::var_os("CG_CACHE").filter(|_| still).map(|d| std::path::PathBuf::from(d).join(format!("{key:016x}")));
        if let Some(d) = &dir {
            std::fs::create_dir_all(d).expect("the frame cache folder");
        }
        Self { spec, dir, template: None }
    }

    fn frame(&mut self, i: u64) -> scancraft_core::SensorFrame {
        let render = |i| MockDevice::scan_frame(&self.spec.config, &self.spec.motion, i);
        let Some(dir) = &self.dir else { return render(i) };
        let path = dir.join(format!("{i}.raw"));
        let template = self.template.get_or_insert_with(|| render(1));
        let mut f = template.clone();
        let (Some(depth), Some(ir), Some(color)) = (f.depth.as_mut(), f.ir.as_mut(), f.color.as_mut()) else { return render(i) };
        let (nd, ni, nc) = (depth.data.len() * 2, ir.left.data.len(), color.image.data.len());
        if let Some(raw) = std::fs::read(&path).ok().filter(|r| r.len() == nd + ni + nc) {
            for (d, b) in depth.data.iter_mut().zip(raw.chunks_exact(2)) {
                *d = u16::from_le_bytes([b[0], b[1]]);
            }
            ir.left.data.copy_from_slice(&raw[nd..nd + ni]);
            color.image.data.copy_from_slice(&raw[nd + ni..]);
            let ts = i * self.spec.motion.period_ms;
            f.frame_index = i;
            f.timestamp_ms = ts;
            color.timestamp_ms = ts;
            if let Some(imu) = f.imu.as_mut() {
                imu.timestamp_ms = ts;
            }
            return f;
        }
        let f = render(i);
        if let (Some(depth), Some(ir), Some(color)) = (&f.depth, &f.ir, &f.color) {
            let mut raw: Vec<u8> = depth.data.iter().flat_map(|d| d.to_le_bytes()).collect();
            raw.extend_from_slice(&ir.left.data);
            raw.extend_from_slice(&color.image.data);
            // Written under another name first: scenes run side by side share the folder.
            let part = dir.join(format!("{i}.{}.part", std::process::id()));
            if std::fs::write(&part, raw).is_ok() {
                let _ = std::fs::rename(&part, &path);
            }
        }
        f
    }
}

/// With `CG_DUMP=<dir>`: one CSV per scene run with every frame's object error, step and colour
/// numbers (analysis only; the folder stays outside the repository).
fn dump_frames(spec: &SceneSpec, options: &PipelineOptions, recs: &[FrameRec]) {
    let Ok(dir) = std::env::var("CG_DUMP") else { return };
    let cg = options.colour_geometry;
    let stage = match (cg.anchor_at_proposal, cg.joint) {
        (_, true) => "s2",
        (true, false) => "s1",
        _ => "base",
    };
    let mut out = String::from("frame,lost,keyframe,start,matches,inliers,err_mm,step_mm,rot_err_deg,step_err_deg,prop_err_deg,conflict,verdict,accept,register_ms\n");
    let Some(first) = recs.iter().find(|r| r.tracked()) else { return };
    let to_est = compose(&first.est, &first.truth.inverse());
    let points: Vec<glam::Vec3> = VASE_POINTS.iter().map(|p| glam::Vec3::from(*p)).collect();
    // World error map of a pose: identity for a perfect one.
    let err = |pose: &Transform, truth: &Transform| compose(&compose(&to_est.inverse(), pose), &truth.inverse());
    let mean = |a: &Transform, b: &Transform| points.iter().map(|p| a.transform_point3(*p).distance(b.transform_point3(*p))).sum::<f32>() / points.len() as f32;
    let deg = |t: &Transform| t.rotation.angle_between(Quat::IDENTITY).to_degrees();
    let mut last: Option<Transform> = None;
    for r in recs {
        let e = err(&r.est, &r.truth);
        let step = last.map_or(0.0, |l| mean(&e, &l));
        let step_deg = last.map_or(0.0, |l| e.rotation.angle_between(l.rotation).to_degrees());
        let prop = r.proposal.map_or(f32::NAN, |p| deg(&err(&p, &r.truth)));
        out += &format!(
            "{},{},{},{},{},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.4},{},{:?},{:.2}\n",
            r.index, r.lost as u8, r.keyframe as u8, r.fit_start.unwrap_or("-"), r.matches, r.inliers,
            mean(&e, &Transform::default()), step, deg(&e), step_deg, prop, r.conflict, r.verdict.map_or("-".to_owned(), |v| format!("{v:?}")), r.accept, r.register_ms
        );
        if r.tracked() {
            last = Some(e);
        }
    }
    let _ = std::fs::write(std::path::Path::new(&dir).join(format!("{}_{stage}.csv", spec.name)), out);
}

fn print_run(label: &str, run: &SceneRun) {
    println!("{}", run.metrics.report(label));
    println!("  fit_start: {}", run.metrics.fit_start_str());
    println!("  accept: {}", run.metrics.accept_kind_str());
    // The final-vs-proposal deviation (pivot distance) over the frames that had both: the
    // agreement gate's input (review findings F5/F6 analysis).
    let mut devs: Vec<f32> = run.recs.iter().map(|r| r.dev_deg).filter(|d| d.is_finite()).collect();
    let mut devs_mm: Vec<f32> = run.recs.iter().map(|r| r.dev_mm).filter(|d| d.is_finite()).collect();
    devs.sort_by(f32::total_cmp);
    devs_mm.sort_by(f32::total_cmp);
    let q = |v: &Vec<f32>, f: f32| -> f32 {
        if v.is_empty() {
            return f32::NAN;
        }
        v[((v.len() - 1) as f32 * f).round() as usize]
    };
    println!(
        "  dev (final vs proposal, pivot): deg p50 {:.3} p90 {:.3} max {:.3} (>0.75: {}, >1.5: {}) | mm p50 {:.3} max {:.3} over {} frames",
        q(&devs, 0.5),
        q(&devs, 0.9),
        devs.last().copied().unwrap_or(f32::NAN),
        devs.iter().filter(|d| **d > 0.75).count(),
        devs.iter().filter(|d| **d > 1.5).count(),
        q(&devs_mm, 0.5),
        devs_mm.last().copied().unwrap_or(f32::NAN),
        devs.len()
    );
    if let Some(c) = run.counters {
        println!(
            "  counters: estimates {} added {} refused_deviation {} refused_close {} refused_weak {} refused_unanchored {} forced_low_inliers {} restarts {} static_consistent {}",
            c.estimates,
            c.added,
            c.refused_deviation,
            c.refused_close,
            c.refused_weak,
            c.refused_unanchored,
            c.forced_low_inliers,
            c.restarts,
            c.static_consistent_matches
        );
    }
    if let Some(s) = run.stats {
        println!(
            "  colour stats: estimates {} fixed {} prior {} withheld {} last_inliers {} max_inliers {}",
            s.estimates, s.handed_fixed, s.handed_prior, s.withheld, s.last_inliers, s.max_inliers
        );
    }
}

/// `forced_low_inliers` per 10 deg of truth turn.
fn forced_per_10deg(run: &SceneRun) -> f32 {
    let c = run.counters.map_or(0, |c| c.forced_low_inliers);
    if run.metrics.truth_turn_deg <= 1e-3 {
        return 0.0;
    }
    c as f32 / (run.metrics.truth_turn_deg / 10.0)
}

// ---------------------------------------------------------------------------
// Non-ignored smoke tests
// ---------------------------------------------------------------------------

#[test]
fn smoke_sc2_metrics_are_finite() {
    let run = run_scene(&sc2(40), &off());
    print_run("SC2 smoke (40f, off)", &run);
    let m = &run.metrics;
    assert!(m.tracked > 20, "tracked {}", m.tracked);
    assert!(m.turn_ratio.is_finite());
    assert!(m.max_rot_err_deg.is_finite() && m.max_trans_err_mm.is_finite());
    assert!(m.median_inliers.is_finite());
    assert!(m.median_pose_ms > 0.0, "the pl.pose span must be measured");
}

#[test]
fn force_no_support_holds_no_support_from_frame_one() {
    // The per-frame assert inside `run_scene` checks the state; this run also shows the forced
    // branch never falls back to a crop.
    let run = run_scene(&sc2(10), &off());
    assert_eq!(run.recs.len(), 10);
    assert!(run.recs.iter().all(|f| !f.skipped), "every frame must produce geometry");
}

#[test]
fn parse_spec_accepts_s1_tokens_and_refuses_later_stages() {
    let o = ColourGeometryOptions::parse("anchor,edge").unwrap();
    assert!(o.anchor_at_proposal && o.edge_reject);
    assert_eq!(o.scope, scancraft_pipeline::ColourGeometryScope::Turntable);
    let o = ColourGeometryOptions::parse("anchor,all-scope").unwrap();
    assert_eq!(o.scope, scancraft_pipeline::ColourGeometryScope::All);
    assert!(!o.edge_reject);
    assert_eq!(ColourGeometryOptions::parse("off").unwrap(), ColourGeometryOptions::off());
    assert_eq!(ColourGeometryOptions::parse("").unwrap(), ColourGeometryOptions::off());
    // Stage 2 tokens are built now.
    let o = ColourGeometryOptions::parse("anchor,edge,joint").unwrap();
    assert!(o.joint && !o.anchor_at_proposal);
    assert!(ColourGeometryOptions::parse("joint,veto").unwrap_err().contains("veto"), "the veto went into the joint fit");
    // Later stages are not built yet: their tokens are refused, not silently ignored.
    for token in ["guard", "cgate", "db"] {
        assert!(ColourGeometryOptions::parse(token).is_err(), "{token} must be refused");
    }
    assert!(ColourGeometryOptions::parse("nonsense").is_err());
}

/// Review finding F2: the drift-per-revolution metric compared the signed truth turn against
/// +360 deg, but the sensor-in-turntable-frame turn of these scenes is negative, so no pair
/// ever qualified and the metric silently read 0.00 over 0 pairs. This test drives `compute`
/// with a negative-turn truth sequence (no tracker involved): revolution pairs must be found
/// and the drift measured.
#[test]
fn drift_per_revolution_counts_pairs_when_the_truth_turn_is_negative() {
    let rec = |k: u64, est: Transform, truth: Transform| FrameRec {
        index: k,
        skipped: false,
        lost: false,
        est,
        truth,
        proposal: None,
        kind: None,
        withheld: false,
        matches: 0,
        inliers: 0,
        keyframe: false,
        conflict: 0.0,
        fit_start: None,
        colour_disagreed: false,
        verdict: None,
        accept: AcceptKind::NoPending,
        dev_deg: f32::NAN,
        dev_mm: f32::NAN,
        color_ms: None,
        pose_ms: 0.0,
        register_ms: 0.0,
    };
    let rot = |deg: f32| Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), glam::Vec3::ZERO);
    // 520 frames turning -0.75 deg per frame about z (total -390 deg, as SXC's truth does).
    let truth_at = |k: u64| rot(-0.75 * k as f32);
    // (a) est == truth: pairs must be found and the drift ~0.
    let frames: Vec<FrameRec> = (0..520u64).map(|k| rec(k + 1, truth_at(k), truth_at(k))).collect();
    let m = compute(&frames);
    assert!(m.truth_turn_deg > 362.0, "truth turn {:.0} deg", m.truth_turn_deg);
    assert!(m.rev_pairs > 0, "a -390 deg truth turn must yield revolution pairs (got {})", m.rev_pairs);
    assert!(m.drift_deg_per_rev < 0.01, "zero drift expected, got {:.3}", m.drift_deg_per_rev);
    // (b) est leads truth by a constant 2 deg per revolution: the drift must read ~2 deg/rev.
    let frames: Vec<FrameRec> = (0..520u64)
        .map(|k| rec(k + 1, compose(&rot(2.0 * k as f32 / 480.0), &truth_at(k)), truth_at(k)))
        .collect();
    let m = compute(&frames);
    assert!(m.rev_pairs > 0, "revolution pairs must be found ({})", m.rev_pairs);
    assert!(
        m.drift_deg_per_rev > 1.5 && m.drift_deg_per_rev < 2.5,
        "a 2 deg/rev lead must read as drift, got {:.3} deg/rev over {} pairs",
        m.drift_deg_per_rev,
        m.rev_pairs
    );
}

/// Review finding F2's assert: where the tracked truth turn reaches a full revolution
/// (>= 362 deg), the drift metric must actually measure pairs — a scene that turns a full
/// revolution with no losses cannot read "0 pairs".
fn check_rev_pairs_measured(name: &str, run: &SceneRun) {
    let m = &run.metrics;
    if m.truth_turn_deg >= 362.0 {
        assert!(
            m.rev_pairs > 0,
            "{name}: tracked truth turn {:.0} deg >= 362 but the drift metric found {} revolution pairs",
            m.truth_turn_deg,
            m.rev_pairs
        );
    }
}

// ---------------------------------------------------------------------------
// Baselines (options off): each asserts the defect the scene exists to show.
// ---------------------------------------------------------------------------

#[test]
#[ignore]
fn cg_sc2_baseline_shows_the_defect() {
    // Review finding F3, stated plainly: this scene is NOT a live reproduction. It reproduces
    // the live inlier regime (median 49, never Fixed, every frame a forced keyframe) and the
    // under-turn, but its NoSupport colour proposals UNDER-read the turn (0.36) where live C2
    // OVER-reads (1.44x, measured basis #3) — at live-like inlier counts this simulator's
    // whole-frame colour measures the turn worse than the live scanner does. The defect assert
    // below is the brief's OR; the scene that reproduces the live mechanism is SCS (below).
    let run = run_scene(&sc2(480), &off());
    print_run("SC2 baseline (off)", &run);
    let m = &run.metrics;
    assert!(
        m.turn_ratio < 0.9 || m.colour_share < 0.8 || m.max_rot_err_deg > 4.0,
        "SC2 must show the C2 defect: ratio {:.3} share {:.3} max_rot {:.2}",
        m.turn_ratio,
        m.colour_share,
        m.max_rot_err_deg
    );
}

#[test]
#[ignore]
fn cg_sc3_baseline_shows_the_defect() {
    // Not a live reproduction either (F3): the fast forced vase under-turns and loses frames,
    // but its colour share reads 1.20 against live C3's 0.86, and the losses break every
    // revolution pair, so drift/rev is unmeasurable here (truth turn 269 deg tracked < 362).
    let run = run_scene(&sc3(520), &off());
    print_run("SC3 baseline (off)", &run);
    let m = &run.metrics;
    assert!(
        m.drift_deg_per_rev > 0.5 || m.turn_ratio < 0.97,
        "SC3 must show the C3 defect: drift {:.2} deg/rev ratio {:.3}",
        m.drift_deg_per_rev,
        m.turn_ratio
    );
}

#[test]
#[ignore]
fn cg_sc60_baseline_shows_the_defect() {
    // Not a live reproduction (F3): at the default 330 mm framing the pass freezes (ratio
    // 0.000, lost 0) and shows the C60 mechanism through the visibility conflict (0.101 >
    // 0.08) instead of through the 106-174 lost frames live C60 shows. Simulator static
    // content at this framing is heavier than live C60's view (report section 3).
    let run = run_scene(&sc60(600), &off());
    print_run("SC60 baseline (off)", &run);
    let m = &run.metrics;
    assert!(
        m.lost > 0 || m.max_conflict > 0.08,
        "SC60 must show the C60 defect: lost {} max conflict {:.3}",
        m.lost,
        m.max_conflict
    );
}

#[test]
#[ignore]
fn cg_sc60n_baseline() {
    let run = run_scene(&sc60n(600), &off());
    print_run("SC60n baseline (off)", &run);
}

#[test]
#[ignore]
fn cg_sxc_baseline() {
    let run = run_scene(&sxc(520), &off());
    print_run("SXC baseline (off)", &run);
    check_rev_pairs_measured("SXC baseline", &run);
}

#[test]
#[ignore]
fn cg_sht_baseline() {
    let run = run_scene(&sht(480), &off());
    print_run("SHT baseline (off)", &run);
}

#[test]
#[ignore]
fn cg_scs_baseline() {
    // SCS is the scene that reproduces the live C2 mechanism (review finding F3): colour
    // measures the turn (proposals within [0.97, 1.03], as live C2's over-reading colour does)
    // while the final pose drops most of the colour step (share < 0.8; live C2 keeps 0.50) —
    // the confirmed feedback loop's precondition. These asserts pin the scene's meaning: if a
    // future retune moves SCS off the live pattern, they fail.
    let run = run_scene(&scs(480), &off());
    print_run("SCS baseline (off)", &run);
    let m = &run.metrics;
    assert!(
        m.proposal_turn_ratio > 0.97 && m.proposal_turn_ratio < 1.03,
        "SCS colour must measure the turn: proposals {:.3} not in [0.97, 1.03]",
        m.proposal_turn_ratio
    );
    assert!(m.colour_share < 0.8, "SCS must show the step drop: colour share {:.3} not < 0.8", m.colour_share);
    assert!(m.turn_ratio < 0.9, "SCS must under-turn: ratio {:.3}", m.turn_ratio);
}

#[test]
#[ignore]
fn cg_scs_s1_anchor_edge() {
    // SCS is cropped (support found), so after review finding F4's fix the switches are
    // inactive here and S1 must be bit-identical to the baseline. SCS therefore pins the
    // live-pattern BASELINE (cg_scs_baseline above); it cannot be an S1 acceptance scene —
    // no simulator scene can be one: the NoSupport scenes' colour under-reads the turn at
    // live-like inlier counts (SC2), and the cropped scenes run legacy by design (F4). The
    // owner's live A/B is the arbiter (report Review section).
    let base = run_scene(&scs(480), &off());
    let s1 = run_scene(&scs(480), &anchor_edge());
    print_run("SCS baseline", &base);
    print_run("SCS S1 (anchor,edge)", &s1);
    assert_bit_identical("SCS", &base, &s1);
}

#[test]
#[ignore]
fn cg_shh_baseline() {
    let run = run_scene(&shh(300), &off());
    print_run("SHH baseline (off)", &run);
}

// ---------------------------------------------------------------------------
// S1 (anchor,edge) against the baseline
// ---------------------------------------------------------------------------

#[test]
#[ignore]
fn cg_sc2_s1_anchor_edge() {
    let base = run_scene(&sc2(480), &off());
    let s1 = run_scene(&sc2(480), &anchor_edge());
    print_run("SC2 baseline", &base);
    print_run("SC2 S1 (anchor,edge)", &s1);
    let (b, s) = (&base.metrics, &s1.metrics);
    // Review finding F1: the plan's SC2 outcome criteria are asserted in full by
    // `cg_sc2_s1_plan_criteria` below, which is marked known-failing — this simulator scene
    // cannot meet them (its NoSupport colour under-reads the turn at live-like inlier counts;
    // report Review section). This test asserts what S1 demonstrably does on the scene and
    // prints the plan criteria with their measured values.
    let gap_base = (1.0 - b.turn_ratio).abs();
    let gap_s1 = (1.0 - s.turn_ratio).abs();
    println!(
        "SC2 S1 vs baseline: proposal ratio {:.3} vs {:.3} (plan [0.97, 1.03]), final ratio {:.3} vs {:.3} (gap closure {:.0} %, plan >= 50 %), fused_wrong {} vs {} (plan <=), lost {} vs {} — plan criteria asserted in cg_sc2_s1_plan_criteria",
        s.proposal_turn_ratio,
        b.proposal_turn_ratio,
        s.turn_ratio,
        b.turn_ratio,
        100.0 * (gap_base - gap_s1) / gap_base.max(1e-6),
        s.fused_wrong,
        b.fused_wrong,
        s.lost,
        b.lost
    );
    assert!(
        s.proposal_turn_ratio > b.proposal_turn_ratio,
        "proposal turn ratio {:.3} not better than baseline {:.3}",
        s.proposal_turn_ratio,
        b.proposal_turn_ratio
    );
    assert!(
        s.turn_ratio > b.turn_ratio,
        "final turn ratio {:.3} not better than baseline {:.3}",
        s.turn_ratio,
        b.turn_ratio
    );
    assert!(s.lost <= b.lost, "lost {} > baseline {}", s.lost, b.lost);
    assert!(
        s.median_color_ms <= b.median_color_ms + 0.3,
        "color ms {:.2} > baseline {:.2} + 0.3",
        s.median_color_ms,
        b.median_color_ms
    );
}

/// Review finding F1: the brief's SC2 acceptance criteria, asserted exactly as named. Marked
/// known-failing: at the tuned texture (live inlier regime) this simulator's NoSupport colour
/// proposals under-read the turn (baseline 0.36, S1 ~0.5) where live C2 over-reads (1.44x), so
/// anchoring cannot recover a turn colour never measured — the cropped twin SCS reads 0.989 at
/// the same inlier count, which is the evidence that whole-frame static structure in the colour
/// map is the cause (a simulator fidelity gap, not a code-path difference; report Review
/// section). The test goes green when the scene or the mechanism meets the criteria; until
/// then it fails loudly instead of being asserted away. Production is unaffected (capture
/// version stays 0; the owner's live A/B checks fused_wrong from colour_diag.csv).
#[test]
#[ignore = "known failing: S1 plan criteria not met on the SC2 sim scene (colour under-reads the turn; see report Review section)"]
fn cg_sc2_s1_plan_criteria() {
    let base = run_scene(&sc2(480), &off());
    let s1 = run_scene(&sc2(480), &anchor_edge());
    print_run("SC2 baseline", &base);
    print_run("SC2 S1 (anchor,edge)", &s1);
    let (b, s) = (&base.metrics, &s1.metrics);
    // The brief's SC2 acceptance, verbatim:
    assert!(
        s.proposal_turn_ratio >= 0.97 && s.proposal_turn_ratio <= 1.03,
        "plan: proposals' own turn ratio {:.3} not within [0.97, 1.03]",
        s.proposal_turn_ratio
    );
    let gap_base = (1.0 - b.turn_ratio).abs();
    let gap_s1 = (1.0 - s.turn_ratio).abs();
    assert!(
        gap_base - gap_s1 >= 0.5 * gap_base,
        "plan: final ratio closes only {:.0} % of the baseline gap (need >= 50 %)",
        100.0 * (gap_base - gap_s1) / gap_base.max(1e-6)
    );
    assert!(s.fused_wrong <= b.fused_wrong, "plan: fused_wrong {} > baseline {}", s.fused_wrong, b.fused_wrong);
    assert!(s.lost <= b.lost, "plan: lost {} > baseline {}", s.lost, b.lost);
}

/// Review finding F6: restarts re-anchor the colour map at the ICP (final) pose — the very
/// lag S1 removes — and rise sharply under S1 (SC2 1 -> 13, SC3 2 -> 33, SHT 1 -> 14 at the
/// final config; report Review section). The reviewer's suggested budget is asserted here:
/// restarts at most 2x baseline. Marked known-failing: both candidate mitigations were
/// implemented and measured during the review run — `match_keyframes` 3 -> 5 (kept; it improves
/// the SC2 ratio but does not reduce restarts) and a longer restart streak 5 -> 15 (reverted:
/// ratio 0.520 -> 0.392, fused_wrong 40 -> 48) — and the rise remains open. The bursts that
/// trigger restarts come from the sim's NoSupport colour under-read making proposal-anchored
/// keyframes mutually inconsistent (the same fidelity gap as F1), and each restart re-bakes
/// lag at the final pose. The test goes green when the mechanism or the scene meets the
/// budget; until then it fails loudly. Owner: watch the `Restart` accept kind and the
/// `refused_*` counters in colour_diag.csv on the live replays.
#[test]
#[ignore = "known failing: S1 restarts exceed 2x baseline on the SC2 sim scene (map re-anchors at the ICP pose; see report Review section F6)"]
fn cg_sc2_s1_restart_budget() {
    let base = run_scene(&sc2(480), &off());
    let s1 = run_scene(&sc2(480), &anchor_edge());
    print_run("SC2 baseline", &base);
    print_run("SC2 S1 (anchor,edge)", &s1);
    let rb = base.counters.map_or(0, |c| c.restarts);
    let rs = s1.counters.map_or(0, |c| c.restarts);
    assert!(
        rs <= 2 * rb,
        "review F6: restarts {} > 2x baseline {} (map re-anchors at the ICP pose)",
        rs,
        rb
    );
}

/// The fast-scene acceptance (SC3, SXC): turn ratio not worse than baseline by more than 0.01,
/// lost <= baseline, and the forced-low-inliers keyframes fall at least 3x per 10 deg of turn.
/// Both scenes meet these at the tuned texture (numbers in report section 6).
fn check_s1_fast_scene(spec: &SceneSpec, base: &SceneRun, s1: &SceneRun) {
    let (b, s) = (&base.metrics, &s1.metrics);
    assert!(
        s.turn_ratio >= b.turn_ratio - 0.01,
        "{}: turn ratio {:.3} worse than baseline {:.3} by more than 0.01",
        spec.name,
        s.turn_ratio,
        b.turn_ratio
    );
    assert!(s.lost <= b.lost, "{}: lost {} > baseline {}", spec.name, s.lost, b.lost);
    let (fb, fs) = (forced_per_10deg(base), forced_per_10deg(s1));
    if fb > 1e-6 {
        assert!(
            fs <= fb / 3.0 + 1e-6,
            "{}: forced_low_inliers per 10 deg {:.2} must fall 3x from baseline {:.2}",
            spec.name,
            fs,
            fb
        );
    }
}

#[test]
#[ignore]
fn cg_sc3_s1_anchor_edge() {
    let base = run_scene(&sc3(520), &off());
    let s1 = run_scene(&sc3(520), &anchor_edge());
    print_run("SC3 baseline", &base);
    print_run("SC3 S1 (anchor,edge)", &s1);
    let (b, s) = (&base.metrics, &s1.metrics);
    // Plan criteria for the fast scene (ratio within 0.01 of baseline, lost <= baseline,
    // forced_low_inliers per 10 deg down at least 3x) are MET at the tuned texture and are
    // asserted through check_s1_fast_scene; all numbers are in report section 6.
    println!(
        "SC3 S1 vs baseline: ratio {:.3} vs {:.3}, lost {} vs {}, forced/10deg {:.2} vs {:.2}, max err {:.1} vs {:.1} deg (plan: ratio within 0.01, lost <=, forced down 3x) — see the report",
        s.turn_ratio,
        b.turn_ratio,
        s.lost,
        b.lost,
        forced_per_10deg(&s1),
        forced_per_10deg(&base),
        s.max_rot_err_deg,
        b.max_rot_err_deg
    );
    check_s1_fast_scene(&sc3(520), &base, &s1);
}

#[test]
#[ignore]
fn cg_sxc_s1_anchor_edge() {
    // Review finding F4's resolution: the colour-geometry switches act on NoSupport passes
    // only, so on this cropped (supported) pass S1 must be bit-identical to the baseline — the
    // strongest form of the owner rule "supported-turntable behaviour must not get worse".
    // The plan's SXC forced-keyframe criterion (forced_low_inliers down 3x per 10 deg) is therefore
    // not applicable on cropped passes: the ablation below shows the anchor switch there only
    // weakens colour (withheld 21 -> 164, restarts 3 -> 25) with no ratio benefit, and live XC
    // shows no step-drop defect (share 1.00) for it to fix. XC's drift goal stays with S4/S5.
    let base = run_scene(&sxc(520), &off());
    let s1 = run_scene(&sxc(520), &anchor_edge());
    print_run("SXC baseline", &base);
    print_run("SXC S1 (anchor,edge)", &s1);
    check_rev_pairs_measured("SXC baseline", &base);
    check_rev_pairs_measured("SXC S1", &s1);
    assert_bit_identical("SXC", &base, &s1);
    // check_s1_fast_scene's ratio/lost asserts hold trivially (identical runs); its
    // forced-keyframe 3x assert is not applicable here — see the comment above.
    assert!(s1.metrics.turn_ratio >= base.metrics.turn_ratio - 0.01);
    assert!(s1.metrics.lost <= base.metrics.lost);
}

/// Every processed frame's pose, skipped/lost flags identical between two runs.
fn assert_bit_identical(name: &str, a: &SceneRun, b: &SceneRun) {
    assert_eq!(a.recs.len(), b.recs.len(), "{name}: frame count");
    for (fa, fb) in a.recs.iter().zip(&b.recs) {
        assert_eq!(fa.est.translation.to_array(), fb.est.translation.to_array(), "{name} frame {} translation", fa.index);
        assert_eq!(fa.est.rotation.to_array(), fb.est.rotation.to_array(), "{name} frame {} rotation", fa.index);
        assert_eq!(fa.skipped, fb.skipped, "{name} frame {} skipped", fa.index);
        assert_eq!(fa.lost, fb.lost, "{name} frame {} lost", fa.index);
    }
    println!("{name}: {} frames bit-identical", a.recs.len());
}

/// Review finding F4's ablation, after the fix: on the cropped SXC pass every S1 variant must
/// be bit-identical to the baseline (the switches are inactive with a capture volume set).
/// Before the fix the anchor variant withheld 7.8x more (21 -> 164) and restarted 8x more
/// (3 -> 25) with no ratio benefit — the numbers are quoted in the report's Review section.
#[test]
#[ignore]
fn cg_sxc_ablation_anchor_only_vs_edge_only() {
    let base = run_scene(&sxc(520), &off());
    let anchor_only = run_scene(&sxc(520), &only("anchor"));
    let edge_only = run_scene(&sxc(520), &only("edge"));
    let both = run_scene(&sxc(520), &anchor_edge());
    print_run("SXC baseline", &base);
    print_run("SXC anchor only", &anchor_only);
    print_run("SXC edge only", &edge_only);
    print_run("SXC anchor+edge", &both);
    for (label, run) in [("anchor only", &anchor_only), ("edge only", &edge_only), ("anchor+edge", &both)] {
        assert_bit_identical(&format!("SXC {label}"), &base, run);
        check_rev_pairs_measured("SXC", run);
    }
}

/// The same ablation on the NoSupport SC2 scene, where the switches DO act: it separates the
/// anchor switch (proposal anchoring + spaced keyframes) from the edge switch (silhouette
/// depth-edge rejection). Prints the full runs; the asserts pin what each switch does.
#[test]
#[ignore]
fn cg_sc2_ablation_anchor_only_vs_edge_only() {
    let base = run_scene(&sc2(480), &off());
    let anchor_only = run_scene(&sc2(480), &only("anchor"));
    let edge_only = run_scene(&sc2(480), &only("edge"));
    let both = run_scene(&sc2(480), &anchor_edge());
    print_run("SC2 baseline", &base);
    print_run("SC2 anchor only", &anchor_only);
    print_run("SC2 edge only", &edge_only);
    print_run("SC2 anchor+edge", &both);
    let (b, a, e, bo) = (&base.metrics, &anchor_only.metrics, &edge_only.metrics, &both.metrics);
    // The anchor switch is what moves the turn ratios on this scene; the edge switch alone
    // leaves them at the baseline (it only strips silhouette points from the whole-frame map).
    assert!(a.turn_ratio > b.turn_ratio, "anchor only: ratio {:.3} not above baseline {:.3}", a.turn_ratio, b.turn_ratio);
    assert!(bo.turn_ratio > b.turn_ratio, "anchor+edge: ratio {:.3} not above baseline {:.3}", bo.turn_ratio, b.turn_ratio);
    assert!(
        (e.turn_ratio - b.turn_ratio).abs() <= 0.01,
        "edge only must leave the ratio at the baseline: {:.3} vs {:.3}",
        e.turn_ratio,
        b.turn_ratio
    );
    for (label, run) in [("anchor only", &anchor_only), ("edge only", &edge_only), ("anchor+edge", &both)] {
        assert!(run.metrics.lost <= b.lost, "{label}: lost {} > baseline {}", run.metrics.lost, b.lost);
    }
}

#[test]
#[ignore]
fn cg_sc60_s1_anchor_edge() {
    let base = run_scene(&sc60(600), &off());
    let s1 = run_scene(&sc60(600), &anchor_edge());
    print_run("SC60 baseline", &base);
    print_run("SC60 S1 (anchor,edge)", &s1);
    assert!(s1.metrics.lost <= base.metrics.lost, "lost {} > baseline {}", s1.metrics.lost, base.metrics.lost);
    assert!(
        s1.metrics.turn_ratio >= base.metrics.turn_ratio - 0.01,
        "turn ratio {:.3} worse than baseline {:.3}",
        s1.metrics.turn_ratio,
        base.metrics.turn_ratio
    );
}

#[test]
#[ignore]
fn cg_sht_s1_anchor_edge() {
    let base = run_scene(&sht(480), &off());
    let s1 = run_scene(&sht(480), &anchor_edge());
    print_run("SHT baseline", &base);
    print_run("SHT S1 (anchor,edge)", &s1);
    assert!(s1.metrics.lost <= base.metrics.lost, "lost {} > baseline {}", s1.metrics.lost, base.metrics.lost);
}

// ---------------------------------------------------------------------------
// Feature twins: the options must not touch Feature passes at all.
// ---------------------------------------------------------------------------

#[test]
#[ignore]
fn cg_feature_twins_are_bit_identical() {
    let specs = [
        forced("F-SC2", feature_config(TurntableMode::TurntableContinuous), sc2_motion(0.25), 120, VASE_NEAR_MM).with_far(VASE_FAR_MM),
        forced(
            "F-SC60",
            feature_config(TurntableMode::TurntableContinuous),
            MockMotion {
                turntable_step_rad: 0.3f32.to_radians(),
                static_clutter: true,
                ..MockMotion::default()
            },
            120,
            150.0,
        ),
        SceneSpec {
            name: "F-SXC",
            config: feature_config(TurntableMode::TurntableContinuous),
            motion: MockMotion {
                turntable_step_rad: 0.75f32.to_radians(),
                ..MockMotion::default()
            },
            frames: 120,
            force_no_support: false,
            expect: Expect::Reaches(TurntableState::Cropped),
            near: 150.0,
            far: 450.0,
        },
    ];
    for spec in &specs {
        let a = run_scene(spec, &off());
        // Neither the stage-1 set nor the full stage-2 set (joint + all-scope, the
        // widest reach the switches have) may change a single pose of a Feature pass.
        for (label, opts) in [("recommended", recommended()), ("stage-2", only("anchor,edge,joint,all-scope"))] {
            let b = run_scene(spec, &opts);
            assert_eq!(a.recs.len(), b.recs.len());
            for (fa, fb) in a.recs.iter().zip(&b.recs) {
                assert_eq!(fa.est.translation.to_array(), fb.est.translation.to_array(), "{} frame {} translation", spec.name, fa.index);
                assert_eq!(fa.est.rotation.to_array(), fb.est.rotation.to_array(), "{} frame {} rotation", spec.name, fa.index);
                assert_eq!(fa.skipped, fb.skipped, "{} frame {} skipped", spec.name, fa.index);
                assert_eq!(fa.lost, fb.lost, "{} frame {} lost", spec.name, fa.index);
            }
            println!("{}: {} frames bit-identical off vs {label}", spec.name, a.recs.len());
        }
    }
}

// ---------------------------------------------------------------------------
// Texture tuning (S0e): median colour inliers on the smooth vase, target 30-80.
// ---------------------------------------------------------------------------

#[test]
#[ignore]
fn cg_texture_tuning() {
    // Target (S0e): median colour inliers on the smooth vase 30-80 (live C2: 33-62) and never
    // Fixed (live: every estimate is a Prior; the Fixed threshold is 100 inliers). Sweeps the
    // vase scenes' framing (forced NoSupport and cropped) so the values hardcoded in
    // TUNED_CELL_MM / TUNED_CONTRAST can be checked against both.
    for (cell, contrast) in [
        (7.0f32, 1.0f32),
        (7.0, 0.5),
        (7.0, 0.3),
        (7.0, 0.2),
        (7.0, 0.0),
        (12.0, 1.0),
        (12.0, 0.5),
        (12.0, 0.3),
        (12.0, 0.2),
        (4.0, 0.5),
    ] {
        for (label, force) in [("forced", true), ("cropped", false)] {
            let mut motion = sc2_motion(0.25);
            motion.texture_cell_mm = cell;
            motion.texture_contrast = contrast;
            let spec = SceneSpec {
                name: "tune",
                config: color_config(TurntableMode::TurntableContinuous),
                motion,
                frames: 100,
                force_no_support: force,
                expect: if force {
                    Expect::EveryFrame(Some(TurntableState::NoSupport))
                } else {
                    Expect::Reaches(TurntableState::Cropped)
                },
                near: VASE_NEAR_MM,
                far: VASE_FAR_MM,
            };
            let run = run_scene(&spec, &off());
            let max_inl = run.recs.iter().map(|r| r.inliers).max().unwrap_or(0);
            println!(
                "cell {cell} contrast {contrast} {label}: median inliers {:.0} max {} | Prior {} Fixed {} withheld {} | ratio {:.3} prop {:.3} lost {}",
                run.metrics.median_inliers,
                max_inl,
                run.metrics.prior,
                run.metrics.fixed,
                run.metrics.withheld,
                run.metrics.turn_ratio,
                run.metrics.proposal_turn_ratio,
                run.metrics.lost
            );
        }
    }
}

// ---------------------------------------------------------------------------
// SC2W (stage S4, brief item 4): weak-texture stretches.
// ---------------------------------------------------------------------------

/// Object points of the SC2/SC2W vase in the truth (turntable) frame, for the object-error
/// metric: four azimuths at two heights on the vase's surface (vase centre (40, 0), radius ~35,
/// z 30 and 80; mock.rs `vase_radius` gives 32 +- 9 around z 55 over a height of [0, 115]).
const VASE_POINTS: [[f32; 3]; 8] = [
    [75.0, 0.0, 30.0],
    [40.0, 35.0, 30.0],
    [5.0, 0.0, 30.0],
    [40.0, -35.0, 30.0],
    [75.0, 0.0, 80.0],
    [40.0, 35.0, 80.0],
    [5.0, 0.0, 80.0],
    [40.0, -35.0, 80.0],
];

fn print_object_errors(label: &str, run: &SceneRun) {
    let oe = object_errors(&run.recs, &VASE_POINTS);
    let runs = match_runs(&run.recs, 8, 24);
    println!(
        "{label}: object err median {:.2} p90 {:.2} max {:.2} mm | max step {:.2} mm at frame {} | match runs(8-24) {:?}",
        oe.median_mm, oe.p90_mm, oe.max_mm, oe.max_step_mm, oe.max_step_frame, runs
    );
    println!("{}", run.metrics.report(label));
    println!("  fit_start: {}", run.metrics.fit_start_str());
}

/// SC2W weak stretches (brief item 4): the scene must contain runs of 10-15 consecutive frames
/// whose colour matches stay in the brief's 8-24 band (at SC2's 0.25 deg a frame the 3 deg
/// profile window is 12 frames, recurring every 30 deg = 120 frames). Asserted at the stage-1
/// and stage-2 option sets, where the brief's defect and fix are measured: the washout only
/// shows as a match drop when the keyframe map holds full-contrast keyframes. At baseline the
/// tracker keeps one keyframe per frame, so inside a window it matches against keyframes that
/// are themselves washed out (same dots, same appearance) and the matches stay above the band —
/// measured baseline runs [(42, 12), (408, 1)], one stretch; at stage 1 [(39, 12), (402, 14)],
/// at stage 2 [(40, 11), (402, 14)] (plus map-sparsity runs early in the pass, e.g. (13, 23)).
#[test]
#[ignore]
fn cg_sc2w_weak_stretches_in_the_match_band() {
    for (label, opts) in [("s1", anchor_edge()), ("s2", only("anchor,edge,joint"))] {
        let run = run_scene(&sc2w(480), &opts);
        let runs = match_runs(&run.recs, 8, 24);
        println!("SC2W {label} match runs (8-24): {runs:?}");
        print_object_errors(&format!("SC2W {label}"), &run);
        let in_band = runs.iter().filter(|(_, len)| (10..=15).contains(len)).count();
        assert!(in_band >= 2, "SC2W at {label} must show stretches of 10-15 frames with 8-24 matches, got {runs:?}");
    }
}

/// SC2W at stage 1 vs stage 2 (brief item 4): the owner's object-error metric and the
/// single-frame step, side by side, for the report.
#[test]
#[ignore]
fn cg_sc2w_s1_vs_s2() {
    for (label, opts) in [("s1 anchor,edge", anchor_edge()), ("s2 anchor,edge,joint", only("anchor,edge,joint"))] {
        let run = run_scene(&sc2w(480), &opts);
        print_object_errors(label, &run);
    }
}

/// Brief item 4's stage-1 jump bound on SC2W: at least one accepted single-frame object-error
/// step > 3 mm. NOT met on this simulator scene (measured max 1.48 mm over 480 frames at stage
/// 1, at frame 238): the matches that survive the washout are vase dots fixed on the object, so
/// the weak poses are unbiased, and geometry — which sees the turn through the offset vase —
/// corrects them; the defect shows as smooth drift (turn ratio 0.455, object error median
/// 10.96 mm growing through and after the windows), not as jumps. The live jumps need a biased
/// weak pose (matches dominated by static structure), which this scene does not produce: its
/// static floor is 0-5 matches. Asserted as known-failing per the brief's rule; see the
/// stage-2 report.
#[test]
#[ignore = "known failing: SC2W at stage 1 shows no accepted single-frame step > 3 mm (max 1.48 mm over 480 frames) - the weak poses are unbiased on this scene, the defect is drift; see the stage-2 report"]
fn cg_sc2w_s1_jump_bound() {
    let run = run_scene(&sc2w(480), &anchor_edge());
    let oe = object_errors(&run.recs, &VASE_POINTS);
    print_object_errors("s1 anchor,edge", &run);
    assert!(oe.max_step_mm > 3.0, "stage 1 must show a jump > 3 mm on SC2W, max step {:.2} mm at frame {}", oe.max_step_mm, oe.max_step_frame);
}

/// Brief item 4's stage-2 bound on SC2W: with the joint fit no accepted single-frame
/// object-error step may exceed 1.5 mm.
#[test]
#[ignore]
fn cg_sc2w_s2_steps_bounded() {
    let run = run_scene(&sc2w(480), &only("anchor,edge,joint"));
    let oe = object_errors(&run.recs, &VASE_POINTS);
    print_object_errors("s2 anchor,edge,joint", &run);
    assert!(oe.max_step_mm <= 1.5, "stage 2 must keep every SC2W step <= 1.5 mm, max step {:.2} mm at frame {}", oe.max_step_mm, oe.max_step_frame);
}

/// Brief item 4's stage-2 fused_wrong bound on SC2W: nothing wrong may be fused. NOT met
/// (measured 48 of 480 frames at stage 2, max relative error 7.45 deg): the residual error is
/// turn under-read about the platter axis (turn ratio 0.947, so ~6.4 deg over the pass's 120 deg
/// of truth turn; the 21.8 mm error translation matches the camera's ~150 mm distance from the
/// axis), accumulating inside the weak windows, where the colour rows are few and the joint fit
/// cannot constrain what no row constrains. Stage 1 is worse on every other measure (ratio
/// 0.455, object error median 10.96 mm against 1.76 mm), so the bound is asserted as
/// known-failing per the brief's rule rather than met by weakening the scene; see the stage-2
/// report.
#[test]
#[ignore = "known failing: SC2W at stage 2 fuses frames with a turn under-read above 2.5 deg (48 of 480 frames, ratio 0.947) - the under-read accumulates in the weak windows where colour rows are few; see the stage-2 report"]
fn cg_sc2w_s2_fused_wrong_bound() {
    let run = run_scene(&sc2w(480), &only("anchor,edge,joint"));
    print_object_errors("s2 anchor,edge,joint", &run);
    assert_eq!(run.metrics.fused_wrong, 0, "stage 2 must fuse nothing wrong on SC2W, got {} fused_wrong (max err {:.2} deg / {:.2} mm)", run.metrics.fused_wrong, run.metrics.max_rot_err_deg, run.metrics.max_trans_err_mm);
}

// ---------------------------------------------------------------------------
// Stage S4: the joint fit in steady tracking, on every cg_ scene.
// ---------------------------------------------------------------------------

/// The stage-S4 scene table (plan section S4): every cg_ scene at baseline (off), stage 1
/// (anchor,edge) and stage 2 (anchor,edge,joint — the static guard of the plan's
/// `recommended()` is stage S2, not built here; SHH needs `all-scope` because a handheld pass
/// has no turntable state). Prints the plan's metrics, the owner's object-error metric on the
/// vase scenes, the fit-start histogram and the stage-S4 counters; the bounds are asserted in
/// the per-scene tests below.
#[test]
#[ignore]
fn cg_s4_scene_table() {
    let scenes: [(&str, SceneSpec, bool, &str); 7] = [
        ("SC2", sc2(480), true, "anchor,edge,joint"),
        ("SC3", sc3(520), true, "anchor,edge,joint"),
        ("SHT", sht(480), true, "anchor,edge,joint"),
        ("SC60", sc60(600), false, "anchor,edge,joint"),
        ("SC60n", sc60n(600), false, "anchor,edge,joint"),
        ("SCS", scs(480), true, "anchor,edge,joint"),
        ("SHH", shh(300), true, "anchor,edge,joint,all-scope"),
    ];
    for (name, spec, vase, s2spec) in scenes {
        for (label, opts) in [("base", off()), ("s1", anchor_edge()), ("s2", only(s2spec))] {
            let run = run_scene(&spec, &opts);
            let m = &run.metrics;
            println!(
                "{name} {label}: ratio {:.3} (prop {:.3}) share {:.3} | max err {:.2} deg / {:.2} mm | fused_wrong {} | lost {} skipped {} | inliers {:.0} | ms pose {:.2} reg {:.2} | fit {} | followed {} dropped {}",
                m.turn_ratio,
                m.proposal_turn_ratio,
                m.colour_share,
                m.max_rot_err_deg,
                m.max_trans_err_mm,
                m.fused_wrong,
                m.lost,
                m.skipped,
                m.median_inliers,
                m.median_pose_ms,
                m.median_register_ms,
                m.fit_start_str(),
                m.followed,
                m.dropped
            );
            if vase {
                let oe = object_errors(&run.recs, &VASE_POINTS);
                println!(
                    "  object err median {:.2} p90 {:.2} max {:.2} mm | max step {:.2} mm at frame {}",
                    oe.median_mm, oe.p90_mm, oe.max_mm, oe.max_step_mm, oe.max_step_frame
                );
            }
        }
    }
}

/// SCS at stage 2 must be bit-identical to the baseline: the scene is cropped (support found),
/// and review finding F4's scoping keeps every colour-geometry switch — the joint fit included —
/// disarmed on a capture-volume pass (the estimator exports no constraints and `run_with` does
/// not arm the tracker there).
#[test]
#[ignore]
fn cg_scs_s2_bit_identical() {
    let base = run_scene(&scs(480), &off());
    let s2 = run_scene(&scs(480), &only("anchor,edge,joint"));
    print_run("SCS baseline", &base);
    print_run("SCS S2 (anchor,edge,joint)", &s2);
    assert_bit_identical("SCS", &base, &s2);
}

/// Stage S4 on SC2 (plan bounds: turn ratio [0.97, 1.03], colour share >= 0.95, max_rot_err
/// <= 1.0 deg, max_trans_err <= 3 mm, fused_wrong = 0, lost <= baseline + 2; median
/// slam.register <= stage 1 + 1.5 ms in the same run). Measured at 480 frames, same run:
/// ratio 0.361 -> 0.520 (S1) -> **0.974 (S2) — the ratio bound is met** for the first time;
/// max err 75.90 -> 56.76 -> **3.54 deg** and 203.95 -> 157.59 -> **10.10 mm**; object error
/// median 19.89 -> 11.32 -> **1.16 mm**, max step 0.22 -> 1.09 -> **0.32 mm**; fused_wrong
/// 25 -> 40 -> 27; lost 0 throughout. The joint fit takes 473 of 480 frames
/// (joint=294, joint-velocity=179). The error bounds themselves are NOT met — asserted as
/// known-failing in `cg_sc2_s2_plan_error_bounds`; this test asserts the met bound and the
/// improvements, and prints the plan criteria with their measured values.
#[test]
#[ignore]
fn cg_sc2_s2_joint() {
    let base = run_scene(&sc2(480), &off());
    let s1 = run_scene(&sc2(480), &anchor_edge());
    let s2 = run_scene(&sc2(480), &only("anchor,edge,joint"));
    print_run("SC2 baseline", &base);
    print_run("SC2 S1 (anchor,edge)", &s1);
    print_run("SC2 S2 (anchor,edge,joint)", &s2);
    print_object_errors("SC2 baseline", &base);
    print_object_errors("SC2 S1", &s1);
    print_object_errors("SC2 S2", &s2);
    let (b, s1m, s2m) = (&base.metrics, &s1.metrics, &s2.metrics);
    // The plan's ratio bound, met at stage 2 (stage 1 could not meet it: 0.520).
    assert!(
        (0.97..=1.03).contains(&s2m.turn_ratio),
        "SC2 stage 2 turn ratio {:.3} outside the plan's [0.97, 1.03]",
        s2m.turn_ratio
    );
    // Every error measure improves against both baseline and stage 1.
    assert!(s2m.max_rot_err_deg < s1m.max_rot_err_deg && s2m.max_rot_err_deg < b.max_rot_err_deg, "max rot err {:.2} not below S1 {:.2} / base {:.2}", s2m.max_rot_err_deg, s1m.max_rot_err_deg, b.max_rot_err_deg);
    assert!(s2m.max_trans_err_mm < s1m.max_trans_err_mm && s2m.max_trans_err_mm < b.max_trans_err_mm, "max trans err {:.2} not below S1 {:.2} / base {:.2}", s2m.max_trans_err_mm, s1m.max_trans_err_mm, b.max_trans_err_mm);
    let (oe_b, oe_1, oe_2) = (object_errors(&base.recs, &VASE_POINTS), object_errors(&s1.recs, &VASE_POINTS), object_errors(&s2.recs, &VASE_POINTS));
    assert!(oe_2.median_mm < oe_1.median_mm && oe_2.median_mm < oe_b.median_mm, "object err median {:.2} not below S1 {:.2} / base {:.2}", oe_2.median_mm, oe_1.median_mm, oe_b.median_mm);
    assert!(oe_2.max_step_mm <= 1.5, "object err max step {:.2} mm above 1.5 mm", oe_2.max_step_mm);
    assert!(s2m.lost <= b.lost + 2, "lost {} > baseline {} + 2", s2m.lost, b.lost);
    // The joint fit must actually take the frames (not silently fall back to the legacy chain).
    let joint_frames = s2m.fit_start.get("joint").copied().unwrap_or(0) + s2m.fit_start.get("joint-velocity").copied().unwrap_or(0);
    assert!(joint_frames >= 400, "only {joint_frames} frames accepted as joint/joint-velocity");
    println!(
        "plan criteria: ratio [{:.3}] in [0.97,1.03] {}; share {:.3} vs >= 0.95; max err {:.2} deg / {:.2} mm vs <= 1.0 / <= 3; fused_wrong {} vs 0; lost {} vs <= {}; register ms {:.2} vs S1 {:.2} (bound +1.5)",
        s2m.turn_ratio,
        (0.97..=1.03).contains(&s2m.turn_ratio),
        s2m.colour_share,
        s2m.max_rot_err_deg,
        s2m.max_trans_err_mm,
        s2m.fused_wrong,
        s2m.lost,
        b.lost + 2,
        s2m.median_register_ms,
        s1m.median_register_ms
    );
}

/// The plan's SC2 error bounds at stage 2, asserted as known-failing per the brief's rule:
/// max_rot_err <= 1.0 deg, max_trans_err <= 3 mm, fused_wrong = 0 are NOT met (measured
/// 3.54 deg / 10.10 mm / 27 at 480 frames) — improved by an order of magnitude against
/// baseline (75.90 deg / 203.95 mm / 25) and stage 1 (56.76 deg / 157.59 mm / 40), but the
/// residual turn under-read inside the weak-texture windows still crosses the thresholds.
/// See the stage-2 report, section 9.
#[test]
#[ignore = "known failing: SC2 at stage 2 keeps max err 3.54 deg / 10.10 mm and fused_wrong 27 against the plan's <= 1.0 deg / <= 3 mm / 0 (baseline 75.90 deg / 203.95 mm / 25, stage 1 56.76 deg / 157.59 mm / 40) - improved but not met; see the stage-2 report"]
fn cg_sc2_s2_plan_error_bounds() {
    let s2 = run_scene(&sc2(480), &only("anchor,edge,joint"));
    print_run("SC2 S2 (anchor,edge,joint)", &s2);
    assert!(
        s2.metrics.max_rot_err_deg <= 1.0 && s2.metrics.max_trans_err_mm <= 3.0 && s2.metrics.fused_wrong == 0,
        "plan error bounds not met: max err {:.2} deg / {:.2} mm, fused_wrong {}",
        s2.metrics.max_rot_err_deg,
        s2.metrics.max_trans_err_mm,
        s2.metrics.fused_wrong
    );
}

/// Stage S4 on SC3 (fast scene; plan bound: turn ratio [0.98, 1.02]). Measured at 520 frames,
/// same run: ratio 0.554 -> 0.563 (S1) -> **0.976 (S2)** — inside 0.004 of the plan's lower
/// bound but not inside it (known-failing, `cg_sc3_s2_plan_ratio_bound`); max err 108.22 ->
/// 101.39 -> **29.43 deg**, object error median 20.91 -> 22.09 -> **2.91 mm**, lost 160 -> 160
/// -> **153**. Mixed, reported honestly: fused_wrong 86 -> 85 -> 114 (worse than baseline) and
/// the max single step 0.69 -> 0.84 -> 2.00 mm — the fast scene's weak frames still jump
/// occasionally; see the stage-2 report, section 9.
#[test]
#[ignore]
fn cg_sc3_s2_joint() {
    let base = run_scene(&sc3(520), &off());
    let s1 = run_scene(&sc3(520), &anchor_edge());
    let s2 = run_scene(&sc3(520), &only("anchor,edge,joint"));
    print_run("SC3 baseline", &base);
    print_run("SC3 S1 (anchor,edge)", &s1);
    print_run("SC3 S2 (anchor,edge,joint)", &s2);
    print_object_errors("SC3 baseline", &base);
    print_object_errors("SC3 S1", &s1);
    print_object_errors("SC3 S2", &s2);
    let (b, s1m, s2m) = (&base.metrics, &s1.metrics, &s2.metrics);
    assert!(s2m.turn_ratio > s1m.turn_ratio && s2m.turn_ratio > b.turn_ratio, "ratio {:.3} not above S1 {:.3} / base {:.3}", s2m.turn_ratio, s1m.turn_ratio, b.turn_ratio);
    assert!(s2m.max_rot_err_deg < s1m.max_rot_err_deg && s2m.max_rot_err_deg < b.max_rot_err_deg, "max rot err {:.2} not below S1 {:.2} / base {:.2}", s2m.max_rot_err_deg, s1m.max_rot_err_deg, b.max_rot_err_deg);
    let (oe_b, oe_2) = (object_errors(&base.recs, &VASE_POINTS), object_errors(&s2.recs, &VASE_POINTS));
    assert!(oe_2.median_mm < oe_b.median_mm, "object err median {:.2} not below base {:.2}", oe_2.median_mm, oe_b.median_mm);
    assert!(s2m.lost <= b.lost, "lost {} > baseline {}", s2m.lost, b.lost);
    println!("plan criterion: ratio {:.3} in [0.98, 1.02] {} (known-failing, see cg_sc3_s2_plan_ratio_bound); fused_wrong {} (base {}, S1 {}); max step {:.2} mm", s2m.turn_ratio, (0.98..=1.02).contains(&s2m.turn_ratio), s2m.fused_wrong, b.fused_wrong, s1m.fused_wrong, object_errors(&s2.recs, &VASE_POINTS).max_step_mm);
}

/// The plan's SC3 ratio bound at stage 2, asserted as known-failing per the brief's rule:
/// [0.98, 1.02] is NOT met (measured 0.976 at 520 frames; baseline 0.554, stage 1 0.563) — the
/// fast scene's remaining under-read sits in its weak frames. See the stage-2 report, section 9.
#[test]
#[ignore = "known failing: SC3 at stage 2 reaches turn ratio 0.976 against the plan's [0.98, 1.02] (baseline 0.554, stage 1 0.563) - improved but not met; see the stage-2 report"]
fn cg_sc3_s2_plan_ratio_bound() {
    let s2 = run_scene(&sc3(520), &only("anchor,edge,joint"));
    print_run("SC3 S2 (anchor,edge,joint)", &s2);
    assert!((0.98..=1.02).contains(&s2.metrics.turn_ratio), "plan ratio bound not met: {:.3}", s2.metrics.turn_ratio);
}

/// Stage S4 on SHT (plan bounds: max_rot_err <= 1.0 deg, fused_wrong = 0, lost <= 3). Measured
/// at 480 frames, same run: ratio 0.384 -> 0.666 (S1) -> **0.966 (S2)**; max err 63.19 ->
/// 38.04 -> **4.16 deg** / 176.92 -> 110.26 -> **11.98 mm**; object error median 19.48 ->
/// 9.98 -> **1.44 mm**, max step 0.20 -> 0.99 -> **0.30 mm**; fused_wrong 22 -> 41 -> 21;
/// lost 0 throughout (**lost <= 3 met**). The 1.0 deg / fused_wrong = 0 bounds are NOT met —
/// known-failing in `cg_sht_s2_plan_error_bounds`; this test asserts the met bound and the
/// improvements.
#[test]
#[ignore]
fn cg_sht_s2_joint() {
    let base = run_scene(&sht(480), &off());
    let s1 = run_scene(&sht(480), &anchor_edge());
    let s2 = run_scene(&sht(480), &only("anchor,edge,joint"));
    print_run("SHT baseline", &base);
    print_run("SHT S1 (anchor,edge)", &s1);
    print_run("SHT S2 (anchor,edge,joint)", &s2);
    print_object_errors("SHT baseline", &base);
    print_object_errors("SHT S1", &s1);
    print_object_errors("SHT S2", &s2);
    let (b, s1m, s2m) = (&base.metrics, &s1.metrics, &s2.metrics);
    assert!(s2m.turn_ratio > s1m.turn_ratio && s2m.turn_ratio > b.turn_ratio, "ratio {:.3} not above S1 {:.3} / base {:.3}", s2m.turn_ratio, s1m.turn_ratio, b.turn_ratio);
    assert!(s2m.max_rot_err_deg < s1m.max_rot_err_deg && s2m.max_rot_err_deg < b.max_rot_err_deg, "max rot err {:.2} not below S1 {:.2} / base {:.2}", s2m.max_rot_err_deg, s1m.max_rot_err_deg, b.max_rot_err_deg);
    let (oe_b, oe_1, oe_2) = (object_errors(&base.recs, &VASE_POINTS), object_errors(&s1.recs, &VASE_POINTS), object_errors(&s2.recs, &VASE_POINTS));
    assert!(oe_2.median_mm < oe_1.median_mm && oe_2.median_mm < oe_b.median_mm, "object err median {:.2} not below S1 {:.2} / base {:.2}", oe_2.median_mm, oe_1.median_mm, oe_b.median_mm);
    assert!(s2m.lost <= 3, "lost {} above the plan's 3", s2m.lost);
    assert!(s2m.fused_wrong <= b.fused_wrong && s2m.fused_wrong < s1m.fused_wrong, "fused_wrong {} not <= base {} and < S1 {}", s2m.fused_wrong, b.fused_wrong, s1m.fused_wrong);
    println!("plan criteria: max err {:.2} deg vs <= 1.0 (known-failing); fused_wrong {} vs 0 (known-failing); lost {} vs <= 3 met", s2m.max_rot_err_deg, s2m.fused_wrong, s2m.lost);
}

/// The plan's SHT error bounds at stage 2, asserted as known-failing per the brief's rule:
/// max_rot_err <= 1.0 deg and fused_wrong = 0 are NOT met (measured 4.16 deg / 21 at 480
/// frames; baseline 63.19 deg / 22, stage 1 38.04 deg / 41) — improved strongly but not met.
/// See the stage-2 report, section 9.
#[test]
#[ignore = "known failing: SHT at stage 2 keeps max err 4.16 deg and fused_wrong 21 against the plan's <= 1.0 deg / 0 (baseline 63.19 deg / 22, stage 1 38.04 deg / 41) - improved but not met; see the stage-2 report"]
fn cg_sht_s2_plan_error_bounds() {
    let s2 = run_scene(&sht(480), &only("anchor,edge,joint"));
    print_run("SHT S2 (anchor,edge,joint)", &s2);
    assert!(s2.metrics.max_rot_err_deg <= 1.0 && s2.metrics.fused_wrong == 0, "plan error bounds not met: max err {:.2} deg, fused_wrong {}", s2.metrics.max_rot_err_deg, s2.metrics.fused_wrong);
}

/// Stage S4 on the SC60 box pass and its no-clutter twin (the plan's "S2 bounds still hold";
/// S2 — the static guard — is not built, so the stage-1 bounds apply: lost <= baseline and the
/// turn ratio within 0.01 of baseline). Measured at 600 frames, same run, both scenes: ratio
/// 0.000 -> -0.000 -> -0.000, lost 0 -> 0 -> 0, fused_wrong 0 -> 0 -> 0 — **all hold**. The
/// pass stays frozen at this framing (stage-1 report section 6: the simulator's box framing
/// gives colour no turn to see, prop 0.000); the joint fit takes every frame (joint=599) and
/// converges to the same pose the legacy chain found (max err and inliers identical to S1),
/// so stage 2 neither fixes nor breaks this scene. Its cost is real though: median register
/// 143.21 -> 160.04 -> 227.35 ms (SC60) — see the stage-2 report, section 7.
#[test]
#[ignore]
fn cg_sc60_s2_joint() {
    for (name, spec) in [("SC60", sc60(600)), ("SC60n", sc60n(600))] {
        let base = run_scene(&spec, &off());
        let s1 = run_scene(&spec, &anchor_edge());
        let s2 = run_scene(&spec, &only("anchor,edge,joint"));
        print_run(&format!("{name} baseline"), &base);
        print_run(&format!("{name} S1 (anchor,edge)"), &s1);
        print_run(&format!("{name} S2 (anchor,edge,joint)"), &s2);
        let (b, s1m, s2m) = (&base.metrics, &s1.metrics, &s2.metrics);
        assert!(s2m.lost <= b.lost, "{name}: lost {} > baseline {}", s2m.lost, b.lost);
        assert!((s2m.turn_ratio - b.turn_ratio).abs() <= 0.01, "{name}: ratio {:.3} not within 0.01 of baseline {:.3}", s2m.turn_ratio, b.turn_ratio);
        assert_eq!(s2m.fused_wrong, b.fused_wrong, "{name}: fused_wrong {} != baseline {}", s2m.fused_wrong, b.fused_wrong);
        assert!(s2m.lost <= s1m.lost, "{name}: lost {} > S1 {}", s2m.lost, s1m.lost);
    }
}

/// Stage S4 on SHH (handheld; plan bound: with scope All, max_rot_err not worse than the
/// scope-Turntable run by more than 0.1 deg — report the gain). A handheld pass has no
/// turntable state, so at scope Turntable every switch is off (`colour_geometry_for` returns
/// off for a non-turntable mode): the S1 run is bit-identical to the baseline (measured: same
/// ratio 0.808, max err 29.27 deg / 82.33 mm, fused_wrong 72, fit hint=299). At scope All the
/// joint fit arms and, measured at 300 frames: ratio 0.808 -> **0.954**, max err 29.27 ->
/// **7.60 deg** / 82.33 -> **21.49 mm** (gain 21.67 deg — bound met), fused_wrong 72 -> **4**,
/// object error median 9.56 -> **1.02 mm**, lost 0 -> 1. Reported honestly: the joint fit takes
/// only 112 of 300 frames there (joint=95, joint-velocity=17); on 185 frames the joint fits
/// fail and the legacy hint start is accepted with `colour_disagreed` set (veto off — with the
/// veto on those frames would be dropped instead), and the max single step is 3.09 mm at the
/// last frame. See the stage-2 report, sections 6 and 9.
#[test]
#[ignore]
fn cg_shh_s2_joint_all_scope() {
    let base = run_scene(&shh(300), &off());
    let s1 = run_scene(&shh(300), &anchor_edge());
    let s2 = run_scene(&shh(300), &only("anchor,edge,joint,all-scope"));
    print_run("SHH baseline", &base);
    print_run("SHH S1 (anchor,edge, scope Turntable = off on handheld)", &s1);
    print_run("SHH S2 (anchor,edge,joint,all-scope)", &s2);
    print_object_errors("SHH baseline", &base);
    print_object_errors("SHH S2 all-scope", &s2);
    // Scope Turntable must not touch a handheld pass at all.
    assert_bit_identical("SHH scope Turntable", &base, &s1);
    let (b, s2m) = (&base.metrics, &s2.metrics);
    assert!(
        s2m.max_rot_err_deg <= b.max_rot_err_deg + 0.1,
        "scope All max rot err {:.2} worse than scope Turntable {:.2} by more than 0.1 deg",
        s2m.max_rot_err_deg,
        b.max_rot_err_deg
    );
    assert!(s2m.turn_ratio > b.turn_ratio, "ratio {:.3} not above baseline {:.3}", s2m.turn_ratio, b.turn_ratio);
    assert!(s2m.fused_wrong < b.fused_wrong, "fused_wrong {} not below baseline {}", s2m.fused_wrong, b.fused_wrong);
    let (oe_b, oe_2) = (object_errors(&base.recs, &VASE_POINTS), object_errors(&s2.recs, &VASE_POINTS));
    assert!(oe_2.median_mm < oe_b.median_mm, "object err median {:.2} not below base {:.2}", oe_2.median_mm, oe_b.median_mm);
    println!("plan criterion: max err {:.2} deg vs scope-Turntable {:.2} (gain {:.2} deg, bound: not worse by > 0.1) — met; disagreed {} frames", s2m.max_rot_err_deg, b.max_rot_err_deg, b.max_rot_err_deg - s2m.max_rot_err_deg, s2m.colour_disagreed);
}

/// One scene at one option set, chosen by environment, so scenes can run side by side as separate
/// processes: `CG_SCENE=SC2 CG_SPEC=anchor,edge,joint [CG_FRAMES=n] [CG_DUMP=dir]`.
#[test]
#[ignore]
fn cg_probe() {
    let Ok(name) = std::env::var("CG_SCENE") else { return };
    let options = only(&std::env::var("CG_SPEC").unwrap_or_default());
    let frames: Option<u64> = std::env::var("CG_FRAMES").ok().and_then(|v| v.parse().ok());
    let n = |default: u64| frames.unwrap_or(default);
    let spec = match name.as_str() {
        "SC2" => sc2(n(480)),
        "SC3" => sc3(n(520)),
        "SHT" => sht(n(480)),
        "SC2W" => sc2w(n(480)),
        "SC60" => sc60(n(600)),
        "SC60n" => sc60n(n(600)),
        "SHH" => shh(n(300)),
        "SCS" => scs(n(480)),
        // L-<step deg>-<distance mm>-<contrast>-<c|u|s>[-<vase offset mm>-<cell mm>-<clutter 0|1>]: exploring live-like passes.
        l if l.starts_with("L-") => {
            let f: Vec<&str> = l.split('-').collect();
            let num = |i: usize, d: f32| f.get(i).and_then(|v| v.parse().ok()).unwrap_or(d);
            let mut motion = sc2_motion(num(1, 8.0));
            motion.camera_distance_mm = Some(num(2, 250.0));
            motion.texture_contrast = num(3, 0.2);
            motion.turn_profile = match f.get(4).copied().unwrap_or("c") {
                "u" => TurnProfile::Uneven { amp: 0.3, period_frames: 9.0 },
                "s" => TurnProfile::StopGo { run: 10, stop: 4 },
                _ => TurnProfile::Constant,
            };
            motion.vase_offset_mm = [num(5, 40.0), 0.0];
            motion.period_ms = 330;
            motion.texture_cell_mm = num(6, TUNED_CELL_MM);
            motion.static_clutter = num(7, 1.0) > 0.0;
            let d = num(2, 250.0);
            forced("L", color_config(TurntableMode::TurntableContinuous), motion, n(60), d * 0.5).with_far(500.0 * d / 330.0)
        }
        other => panic!("unknown scene {other}"),
    };
    let mut spec = spec;
    if name.starts_with("L-") {
        spec.name = Box::leak(name.clone().into_boxed_str());
    }
    let run = run_scene(&spec, &options);
    print_object_errors(&format!("{name} [{}]", std::env::var("CG_SPEC").unwrap_or_default()), &run);
    println!("  disagreed {} | accept {}", run.metrics.colour_disagreed, run.metrics.accept_kind_str());
}

#[test]
#[ignore]
fn cg_view() {
    let out = std::env::var("CG_VIEW").unwrap();
    for (dist, contrast) in [(190.0f32, 0.2f32), (220.0, 0.2), (250.0, 0.2), (330.0, 0.2)] {
        let motion = MockMotion { camera_distance_mm: Some(dist), texture_contrast: contrast, ..sc2_motion(8.0) };
        let cfg = color_config(TurntableMode::TurntableContinuous);
        for i in [1u64, 24, 35] {
            let f = MockDevice::scan_frame(&cfg, &motion, i);
            let img = f.color.unwrap().image;
            let mut b = format!("P6\n{} {}\n255\n", img.width, img.height).into_bytes();
            b.extend(&img.data);
            std::fs::write(format!("{out}/v{dist}_{i}.ppm"), b).unwrap();
            let d = f.depth.unwrap();
            let mut v: Vec<f32> = d.data.iter().filter(|&&x| x > 0).map(|&x| x as f32 * d.scale_mm).collect();
            v.sort_by(f32::total_cmp);
            println!("dist {dist} frame {i}: depth min {:.0} p10 {:.0} p50 {:.0} p90 {:.0} max {:.0}", v[0], v[v.len() / 10], v[v.len() / 2], v[v.len() * 9 / 10], v[v.len() - 1]);
        }
    }
}

/// Analysis: for the first frames of a pass, how many colour matches agree with the true pose, with the
/// proposal and with "no motion".
#[test]
#[ignore]
fn cg_truth_support() {
    let step: f32 = std::env::var("CG_STEP").ok().and_then(|v| v.parse().ok()).unwrap_or(8.0);
    let dist: f32 = std::env::var("CG_DIST").ok().and_then(|v| v.parse().ok()).unwrap_or(220.0);
    let contrast: f32 = std::env::var("CG_CONTRAST").ok().and_then(|v| v.parse().ok()).unwrap_or(0.5);
    let cell: f32 = std::env::var("CG_CELL").ok().and_then(|v| v.parse().ok()).unwrap_or(7.0);
    let motion = MockMotion { camera_distance_mm: Some(dist), texture_contrast: contrast, texture_cell_mm: cell, static_clutter: false, ..sc2_motion(step) };
    let cfg = color_config(TurntableMode::TurntableContinuous);
    let mut t = scancraft_color::ColorTracker::new(scancraft_color::ColorTrackerConfig { min_depth_mm: dist * 0.5, max_depth_mm: 500.0 * dist / 330.0, robust_solve: std::env::var("CG_ROBUST").is_ok(), ..scancraft_color::ColorTrackerConfig::colour_geometry() });
    let f1 = MockDevice::scan_frame(&cfg, &motion, 1);
    let truth1 = MockDevice::scan_truth(&cfg, &motion, 1);
    t.estimate(f1.color.as_ref().unwrap(), f1.depth.as_ref(), &truth1);
    t.accept(&truth1);
    for i in 2..=5u64 {
        let f = MockDevice::scan_frame(&cfg, &motion, i);
        let truth = MockDevice::scan_truth(&cfg, &motion, i);
        let p = t.estimate(f.color.as_ref().unwrap(), f.depth.as_ref(), &truth1);
        let s = t.last_stats;
        let Some(c) = t.last_constraints(0.0) else { println!("frame {i}: no constraints {s:?}"); continue };
        let near = |pose: &Transform, g: f32| c.support(pose, g).0;
        println!("frame {i}: matches {} inliers {} rms {:.2} | support 4 px / 2 px at truth {} {} proposal {} {} still {} {} | proposal error {:.2} deg", s.matches, s.inliers, s.rms_px,
            near(&truth, 4.0), near(&truth, 2.0), p.map_or(0, |p| near(&p, 4.0)), p.map_or(0, |p| near(&p, 2.0)), near(&truth1, 4.0), near(&truth1, 2.0),
            p.map_or(f32::NAN, |p| scancraft_slam::pivot_diff(&p, &truth, glam::Vec3::Y * dist).0));
        if i == 2 {
            let mut v: Vec<_> = c.obs.iter().filter_map(|o| Some((c.residual_px(&truth, o)?, c.residual_px(&truth1, o)?, o))).collect();
            v.sort_by(|a, b| a.0.length().total_cmp(&b.0.length()));
            for (rt, rs, o) in v.iter().step_by((v.len() / 24).max(1)) {
                println!("   at truth ({:6.1},{:6.1}) px  at still ({:6.1},{:6.1}) px  world {:5.0} {:5.0} {:5.0}", rt.x, rt.y, rs.x, rs.y, o.world.x, o.world.y, o.world.z);
            }
        }
    }
}
