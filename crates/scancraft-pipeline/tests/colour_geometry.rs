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

use colour_metrics::{compose, compute, FrameRec, Metrics};
use glam::Quat;
use scancraft_core::Transform;
use scancraft_color::{AcceptKind, ColorTrackCounters};
use scancraft_driver::mock::{MockDevice, MockMotion, TurnProfile};
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::color::ColourEstimatorStats;
use scancraft_pipeline::{pipeline_with, ColourGeometryOptions, PipelineOptions, TurntableState};
use scancraft_slam::{JointVerdict, Tracker, TrackerConfig, TrackingState};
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

fn sc3(frames: u64) -> SceneSpec {
    forced("SC3", color_config(TurntableMode::TurntableContinuous), sc2_motion(0.75), frames, VASE_NEAR_MM).with_far(VASE_FAR_MM)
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
    for i in 1..=spec.frames {
        let frame = MockDevice::scan_frame(&spec.config, &spec.motion, i);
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
            inliers: rec.map_or(0, |r| r.inliers),
            keyframe: status.as_ref().and_then(|s| s.keyframe).is_some(),
            conflict: status.as_ref().map_or(0.0, |s| s.visibility_conflict),
            fit_start: fit.start,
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
    SceneRun { recs, metrics, counters, stats }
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
fn parse_spec_accepts_joint_and_refuses_unavailable_stages() {
    let o = ColourGeometryOptions::parse("anchor,edge").unwrap();
    assert!(o.anchor_at_proposal && o.edge_reject);
    assert_eq!(o.scope, scancraft_pipeline::ColourGeometryScope::Turntable);
    let o = ColourGeometryOptions::parse("anchor,all-scope").unwrap();
    assert_eq!(o.scope, scancraft_pipeline::ColourGeometryScope::All);
    assert!(!o.edge_reject);
    assert_eq!(ColourGeometryOptions::parse("off").unwrap(), ColourGeometryOptions::off());
    assert_eq!(ColourGeometryOptions::parse("").unwrap(), ColourGeometryOptions::off());
    let joint = ColourGeometryOptions::parse("anchor,edge,joint").unwrap();
    assert!(joint.anchor_at_proposal && joint.edge_reject && joint.joint && !joint.given_depths);
    assert_eq!(joint, ColourGeometryOptions::for_capture_version(2).unwrap());
    for token in ["guard", "veto", "cgate", "db"] {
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
        inliers: 0,
        keyframe: false,
        conflict: 0.0,
        fit_start: None,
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
        let b = run_scene(spec, &recommended());
        assert_eq!(a.recs.len(), b.recs.len());
        for (fa, fb) in a.recs.iter().zip(&b.recs) {
            assert_eq!(fa.est.translation.to_array(), fb.est.translation.to_array(), "{} frame {} translation", spec.name, fa.index);
            assert_eq!(fa.est.rotation.to_array(), fb.est.rotation.to_array(), "{} frame {} rotation", spec.name, fa.index);
            assert_eq!(fa.skipped, fb.skipped, "{} frame {} skipped", spec.name, fa.index);
            assert_eq!(fa.lost, fb.lost, "{} frame {} lost", spec.name, fa.index);
        }
        println!("{}: {} frames bit-identical off vs recommended", spec.name, a.recs.len());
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

/// The object is turned by hand in front of the still scanner and is all that is tracked
/// (`PassPipeline::process_object`): the table and wall, most of the view, take no part.
#[test]
fn colour_follows_an_object_turned_by_hand_when_only_it_is_tracked() {
    let (worst, placed) = turned_by_hand(0..0);
    assert_eq!(placed, 45);
    assert!(worst.0 < 8.0 && worst.1 < 2.5, "{worst:?}");
}

/// The shape of a round object fits at every turn. After a gap in which it turned on, a frame whose
/// colour gives no pose is not placed by its shape (it was 7 degrees off, and 20 after a few more).
#[test]
fn a_round_object_that_turned_on_unseen_is_never_placed_by_its_shape() {
    for unseen in [22..31, 20..33] {
        let (worst, placed) = turned_by_hand(unseen.clone());
        assert!(placed >= unseen.start as usize - 1, "{unseen:?}: {placed} placed");
        assert!(worst.0 < 8.0 && worst.1 < 2.5, "{unseen:?}: {worst:?}");
    }
}

/// 45 frames of a round printed vase turned by 1 degree each, without those `unseen`: the largest error
/// of a placed frame in mm and degrees, and how many were placed.
fn turned_by_hand(unseen: std::ops::Range<u64>) -> ((f32, f32), usize) {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let frames = 45;
    let mut spec = shh(frames);
    spec.motion.turntable_step_rad = 1f32.to_radians();
    let mut pipeline = pipeline_with(&spec.config, spec.near, spec.far, &PipelineOptions { colour_geometry: ColourGeometryOptions::recommended(), ..off() }).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let (mut first, mut worst, mut placed) = (None, (0f32, 0f32), 0);
    for i in (1..=frames).filter(|i| !unseen.contains(i)) {
        let frame = MockDevice::scan_frame(&spec.config, &spec.motion, i);
        let truth = MockDevice::scan_truth(&spec.config, &spec.motion, i);
        let cut = |d: &scancraft_core::DepthMap| {
            let k = d.intrinsics?;
            let mut out = d.clone();
            for (n, v) in out.data.iter_mut().enumerate() {
                let z = *v as f32 * d.scale_mm;
                let (x, y) = (n as u32 % d.width, n as u32 / d.width);
                let p = truth.transform_point3(glam::Vec3::new((x as f32 - k.cx) / k.fx * z, z, -(y as f32 - k.cy) / k.fy * z));
                if p.z < 2.0 || (p.truncate() - glam::Vec2::from(spec.motion.vase_offset_mm)).length() > 45.0 {
                    *v = 0;
                }
            }
            Some(out)
        };
        let status = pipeline.process_object(&frame, None, &cut, None, true, &mut tracker).expect("the object is in view");
        if status.state == TrackingState::Lost {
            continue;
        }
        placed += 1;
        let est = status.current_pose;
        let to_truth = *first.get_or_insert_with(|| compose(&truth, &est.inverse()));
        let off = compose(&truth.inverse(), &compose(&to_truth, &est));
        worst = (worst.0.max(off.translation.length()), worst.1.max(off.rotation.to_axis_angle().1.to_degrees()));
    }
    println!("unseen {unseen:?}: {placed} placed, worst {:.2} mm, {:.2} deg", worst.0, worst.1);
    (worst, placed)
}

#[test]
fn joint_round_part_bootstraps_print_after_missing_or_sparse_colour() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut failures = Vec::new();
    for case in ["normal", "late", "black", "thin", "none"] {
        let spec = sc3(16);
        let mut pipeline = pipeline_with(&spec.config, spec.near, spec.far, &only("anchor,edge,joint")).unwrap();
        pipeline.force_turntable_no_support(None);
        let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
        let (mut lost, mut fits, mut tail) = (0, 0, 0);
        let first = MockDevice::scan_truth(&spec.config, &spec.motion, 1);
        let mut worst = 0.0f32;
        for i in 1..=spec.frames {
            let mut frame = MockDevice::scan_frame(&spec.config, &spec.motion, i);
            match case {
                "late" if i <= 2 => frame.color = None,
                "none" => frame.color = None,
                "black" if i == 1 => frame.color.as_mut().unwrap().image.data.fill(0),
                "thin" if i == 1 => {
                    let img = &mut frame.color.as_mut().unwrap().image;
                    let h = img.height as usize;
                    for (y, row) in img.data.chunks_mut(img.width as usize * 3).enumerate() {
                        if y.abs_diff(h / 2) > 5 {
                            row.fill(0);
                        }
                    }
                }
                _ => {}
            }
            let status = pipeline.process(&frame, &mut tracker).unwrap();
            fits += usize::from(tracker.last_fit().joint.is_some());
            if status.state == TrackingState::Lost {
                lost += 1;
                if i > 10 {
                    tail += 1;
                }
            } else {
                let truth = MockDevice::scan_truth(&spec.config, &spec.motion, i);
                let angle = (first.rotation * status.current_pose.rotation).angle_between(truth.rotation);
                worst = worst.max(angle.to_degrees());
            }
        }
        eprintln!("{case} lost={lost} tail={tail} fits={fits} worst={worst:.2}");
        if tail != 0 || (case != "none" && (fits < 10 || worst > 3.0)) || (case == "none" && lost != 0) {
            failures.push(case);
        }
    }
    assert!(failures.is_empty(), "{failures:?}");
}

#[test]
fn joint_print_after_a_pause() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut failures = Vec::new();
    for case in ["pause8", "gap8", "gap30"] {
        let spec = sc3(55);
        let mut pipeline = pipeline_with(&spec.config, spec.near, spec.far, &only("anchor,edge,joint")).unwrap();
        pipeline.force_turntable_no_support(None);
        let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
        let (mut lost, mut fits, mut tail) = (0, 0, 0);
        let first = MockDevice::scan_truth(&spec.config, &spec.motion, 1);
        let mut worst = 0.0f32;
        for i in 1..=spec.frames {
            // After the long gap, show the tracker an already seen side
            // again without rewinding the capture clock.
            let mut k = if case == "gap30" && i >= 49 { i - 40 } else { i };
            if case.starts_with("pause") && i >= 26 {
                if i == 26 {
                    tracker.note_pause();
                }
                k += 8;
            }
            let mut frame = MockDevice::scan_frame(&spec.config, &spec.motion, k);
            if k < i {
                frame.frame_index = i;
                frame.timestamp_ms = i * spec.motion.period_ms;
                frame.color.as_mut().unwrap().timestamp_ms = frame.timestamp_ms;
            }
            if case.starts_with("gap") && (16..if case == "gap8" { 24 } else { 46 }).contains(&i) {
                frame.color = None;
            }
            let status = pipeline.process(&frame, &mut tracker).unwrap();
            fits += usize::from(tracker.last_fit().joint.is_some());
            if status.state == TrackingState::Lost {
                lost += 1;
                if i > 51 {
                    tail += 1;
                }
            } else {
                let truth = MockDevice::scan_truth(&spec.config, &spec.motion, k);
                let angle = (first.rotation * status.current_pose.rotation).angle_between(truth.rotation);
                worst = worst.max(angle.to_degrees());
            }
        }
        eprintln!("{case} lost={lost} tail={tail} fits={fits} worst={worst:.2}");
        if tail != 0 || fits < 10 || worst > 3.0 || (case == "pause8" && lost > 1) {
            failures.push(case);
        }
    }
    assert!(failures.is_empty(), "{failures:?}");
}

#[test]
fn weak_print_uses_shape_and_good_print_can_return() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let spec = sc3(40);
    let options = PipelineOptions { colour_geometry: ColourGeometryOptions::for_capture_version(3).unwrap(), ..off() };
    let mut pipeline = pipeline_with(&spec.config, spec.near, spec.far, &options).unwrap();
    pipeline.force_turntable_no_support(None);
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
    let mut joint_before = 0;
    let mut joint_after = 0;
    for i in 1..=spec.frames {
        let mut frame = MockDevice::scan_frame(&spec.config, &spec.motion, i);
        let blank = i <= 4 || (17..=24).contains(&i);
        if blank {
            frame.color.as_mut().unwrap().image.data.fill(0);
        }
        let status = pipeline.process(&frame, &mut tracker).unwrap();
        let joint = tracker.last_fit().joint.is_some();
        if blank {
            assert_ne!(status.state, TrackingState::Lost, "blank frame {i}");
            assert!(!joint, "colour without measurements at {i}");
        } else if joint && status.state != TrackingState::Lost {
            if i < 17 {
                joint_before += 1;
            } else {
                joint_after += 1;
            }
        }
    }
    assert!(joint_before > 0 && joint_after > 0, "accepted joint fits {joint_before} / {joint_after}");
}

// The review of the switch (report "After the review of the switch"): what capture version 4
// changes, and the version-3 rules nothing else guards. The scene is a printed vase on the
// platter's axis without a support: its shape shows no turn at all, so only print can.

struct VaseRun {
    /// Largest turn error of a placed picture against the first one, degrees.
    worst: f32,
    /// Keyframes stored more than 3 degrees off.
    wrong_keyframes: usize,
    lost: usize,
    /// Pictures lost since the last placed one.
    tail: usize,
    joint: usize,
}

/// `rich`: print with full contrast, so that colour matches can bridge a few missed pictures.
/// `dark`: the colour picture is black. `pause`: the capture is paused before this picture while
/// the platter turns on by so many pictures.
fn vase_pass(version: u8, rich: bool, frames: u64, dark: impl Fn(u64) -> bool, pause: Option<(u64, u64)>) -> VaseRun {
    let config = color_config(TurntableMode::TurntableContinuous);
    let mut motion = sc2_motion(1.5);
    motion.vase_offset_mm = [0.0, 0.0];
    if rich {
        motion.texture_cell_mm = 7.0;
        motion.texture_contrast = 1.0;
    }
    let options = PipelineOptions { colour_geometry: ColourGeometryOptions::for_capture_version(version).unwrap(), ..off() };
    let mut pipeline = pipeline_with(&config, VASE_NEAR_MM, VASE_FAR_MM, &options).unwrap();
    pipeline.force_turntable_no_support(None);
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let mut run = VaseRun { worst: 0.0, wrong_keyframes: 0, lost: 0, tail: 0, joint: 0 };
    let mut to_truth = None;
    for i in 1..=frames {
        let mut k = i;
        if let Some((at, missed)) = pause {
            if i == at {
                tracker.note_pause();
            }
            if i >= at {
                k += missed;
            }
        }
        let mut frame = MockDevice::scan_frame(&config, &motion, k);
        if dark(i) {
            frame.color.as_mut().unwrap().image.data.fill(0);
        }
        let status = pipeline.process(&frame, &mut tracker).unwrap();
        run.joint += usize::from(tracker.last_fit().joint.is_some());
        if status.state == TrackingState::Lost {
            run.lost += 1;
            run.tail += 1;
            continue;
        }
        run.tail = 0;
        let truth = MockDevice::scan_truth(&config, &motion, k).rotation;
        let est = status.current_pose.rotation;
        let off = (*to_truth.get_or_insert_with(|| truth * est.inverse()) * est).angle_between(truth).to_degrees();
        run.worst = run.worst.max(off);
        run.wrong_keyframes += usize::from(off > 3.0 && status.keyframe.is_some());
    }
    println!(
        "v{version} rich={rich}: worst {:.2} deg, {} wrong keyframes, {} lost ({} at the end), {} joint",
        run.worst, run.wrong_keyframes, run.lost, run.tail, run.joint
    );
    run
}

/// Review F1: once colour has led, pictures without print are not placed by shape alone. Version 3
/// follows them at "no motion", founds the colour map anew there and fuses 9 degrees off.
#[test]
fn print_lost_after_colour_led_is_never_placed_by_a_guess() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let run = vase_pass(4, false, 60, |i| (30..35).contains(&i), None);
    assert!(run.worst <= 3.0 && run.wrong_keyframes == 0, "worst {} deg, {} wrong keyframes", run.worst, run.wrong_keyframes);
    // The pictures before the dark ones stay placed.
    assert!(run.lost <= 31, "{} lost", run.lost);
}

/// A part whose shape holds its turn (the desk scene's pieces, off the axis) goes on by that shape
/// while its print is out of view: judged by the joint fit alone, as a round part is, it was lost for
/// good (recorded game controller: 855 of 1087 pictures after 60 without print).
#[test]
fn a_part_whose_shape_holds_its_turn_goes_on_without_print() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let config = color_config(TurntableMode::TurntableContinuous);
    let motion = MockMotion { turntable_step_rad: 1.0f32.to_radians(), ..MockMotion::default() };
    let options = PipelineOptions { colour_geometry: ColourGeometryOptions::for_capture_version(4).unwrap(), ..off() };
    let mut pipeline = pipeline_with(&config, 150.0, 450.0, &options).unwrap();
    pipeline.force_turntable_no_support(None);
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let (mut to_truth, mut worst, mut lost, mut by_shape) = (None, 0.0f32, 0, 0);
    for i in 1..=90 {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        if (40..70).contains(&i) {
            frame.color.as_mut().unwrap().image.data.fill(0);
        }
        let status = pipeline.process(&frame, &mut tracker).unwrap();
        if i == 39 {
            println!("shape holds: {} ({:?})", tracker.shape_holds(), tracker.last_fit().surface_hold);
        }
        by_shape += usize::from(pipeline.pose.as_ref().unwrap().shape_only());
        if status.state == TrackingState::Lost {
            lost += 1;
            continue;
        }
        let truth = MockDevice::scan_truth(&config, &motion, i).rotation;
        let est = status.current_pose.rotation;
        worst = worst.max((*to_truth.get_or_insert_with(|| truth * est.inverse()) * est).angle_between(truth).to_degrees());
    }
    println!("worst {worst:.2} deg, {lost} lost, {by_shape} by shape");
    assert!(lost == 0 && worst <= 3.0, "{lost} lost, worst {worst} deg");
    assert!((29..=34).contains(&by_shape), "{by_shape} by shape");
}

/// Review F2: print that comes and goes every picture, from the start or later, leaves colour in
/// the lead. Version 3 never returns to it.
#[test]
fn print_that_comes_and_goes_every_picture_keeps_colour_leading() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    for from in [2, 30] {
        let run = vase_pass(4, false, 60, |i| i >= from && i % 2 == 0, None);
        assert!(run.worst <= 3.0 && run.wrong_keyframes == 0, "from {from}: worst {} deg", run.worst);
        assert!(run.lost <= 2 && run.joint >= 50, "from {from}: {} lost, {} joint", run.lost, run.joint);
    }
}

/// Review F3: after Resume the platter has turned on and one picture has too few matches to be
/// taken alone. A second one that agrees brings the pass back; version 3 stays lost.
#[test]
fn two_agreeing_pictures_bring_the_pass_back_after_resume() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let run = vase_pass(4, true, 55, |_| false, Some((40, 5)));
    assert!(run.worst <= 3.0 && run.wrong_keyframes == 0, "worst {} deg", run.worst);
    // At least one: the first picture after Resume is not taken on its own.
    assert!((1..=2).contains(&run.lost) && run.tail == 0, "{} lost, {} at the end", run.lost, run.tail);
}

/// The vase pass of version `version` up to picture `frames`, for the rules looked at picture by
/// picture: `look` sees the pipeline and tracker after each one.
fn vase_rules(version: u8, frames: u64, dark: impl Fn(u64) -> bool, mut look: impl FnMut(u64, &mut scancraft_pipeline::PassPipeline, &mut Tracker)) {
    let config = color_config(TurntableMode::TurntableContinuous);
    let mut motion = sc2_motion(0.75);
    motion.vase_offset_mm = [0.0, 0.0];
    let options = PipelineOptions { colour_geometry: ColourGeometryOptions::for_capture_version(version).unwrap(), ..off() };
    let mut pipeline = pipeline_with(&config, VASE_NEAR_MM, VASE_FAR_MM, &options).unwrap();
    pipeline.force_turntable_no_support(None);
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..TrackerConfig::default() });
    for i in 1..=frames {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        if dark(i) {
            frame.color.as_mut().unwrap().image.data.fill(0);
        }
        pipeline.process(&frame, &mut tracker).unwrap();
        look(i, &mut pipeline, &mut tracker);
    }
}

/// Version 3's rules that passes already recorded with it replay by, and that no other test would
/// miss: one good picture after a dark one does not yet return to colour, and the tracker is told
/// that a picture placed by shape carries no colour pose. Version 4 has seen colour lead by then.
#[test]
fn version_3_returns_to_colour_after_two_good_pictures_and_version_4_stays() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    for version in [3, 4] {
        let mut seen = Vec::new();
        vase_rules(version, 12, |i| i == 9, |i, pipeline, tracker| {
            if i >= 8 {
                seen.push((pipeline.pose.as_ref().unwrap().shape_only(), tracker.frame_has_colour_pose()));
            }
        });
        let shape: &[bool] = if version == 3 { &[false, true, true, false, false] } else { &[false; 5] };
        assert_eq!(seen.iter().map(|s| s.0).collect::<Vec<_>>(), shape, "version {version}");
        assert_eq!(seen.iter().map(|s| !s.1).collect::<Vec<_>>(), shape, "version {version}");
    }
}

/// A pass that is finding its place (Continue Pass) is never placed by shape alone: the estimator
/// is told that the tracker is locating.
#[test]
fn a_locating_pass_is_not_placed_by_shape_alone() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    for version in [3, 4] {
        // Dark from the start, so that version 4 has not seen colour lead either.
        let mut shape = Vec::new();
        vase_rules(version, 8, |_| true, |i, pipeline, tracker| {
            if i == 6 {
                assert!(tracker.begin_locating(), "the pass has a model to be found in");
            }
            if i >= 6 {
                shape.push(pipeline.pose.as_ref().unwrap().shape_only());
            }
        });
        // Picture 6 itself was judged before; 7 and 8 while locating.
        assert_eq!(shape, [true, false, false], "version {version}");
    }
}

// The review of going on by shape (report "After the review of going on by shape").

/// One picture of a [`v4_pass`].
struct Step {
    i: u64,
    lost: bool,
    shape_only: bool,
    /// Turn error against the first placed picture, degrees (0 when lost).
    off: f32,
    keyframe: bool,
}

/// A version-4 pass without a support; `dark` pictures have a black colour image. `look` may act on
/// the tracker before each picture.
fn v4_pass(motion: &MockMotion, near: f32, far: f32, frames: u64, dark: impl Fn(u64) -> bool, mut look: impl FnMut(u64, &mut Tracker)) -> Vec<Step> {
    let config = color_config(TurntableMode::TurntableContinuous);
    let options = PipelineOptions { colour_geometry: ColourGeometryOptions::for_capture_version(4).unwrap(), ..off() };
    let mut pipeline = pipeline_with(&config, near, far, &options).unwrap();
    pipeline.force_turntable_no_support(None);
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let mut to_truth = None;
    (1..=frames)
        .map(|i| {
            look(i, &mut tracker);
            let mut frame = MockDevice::scan_frame(&config, motion, i);
            if dark(i) {
                frame.color.as_mut().unwrap().image.data.fill(0);
            }
            let status = pipeline.process(&frame, &mut tracker).unwrap();
            let lost = status.state == TrackingState::Lost;
            let shape_only = pipeline.pose.as_ref().unwrap().shape_only();
            let off = if lost {
                0.0
            } else {
                let truth = MockDevice::scan_truth(&config, motion, i).rotation;
                let est = status.current_pose.rotation;
                (*to_truth.get_or_insert_with(|| truth * est.inverse()) * est).angle_between(truth).to_degrees()
            };
            Step { i, lost, shape_only, off, keyframe: status.keyframe.is_some() }
        })
        .collect()
}

fn wrong_keyframes(run: &[Step]) -> usize {
    run.iter().filter(|s| s.keyframe && s.off > 3.0).count()
}

/// Review F1: a square box looks the same turned by 90 degrees. Seen face-on its surface does not
/// hold a picture, which is dropped; after that only colour brings the pass back. It came back by
/// shape on the next face, 90 degrees off, and the colour map was grown there.
#[test]
fn a_box_lost_without_print_comes_back_only_by_its_colour() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut motion = sc2_motion(2.0);
    motion.vase_offset_mm = [0.0, 0.0];
    motion.vase_box_mm = [28.0, 80.0];
    motion.camera_distance_mm = Some(170.0);
    // A full turn, so that the sides colour has seen come round again with their print.
    let run = v4_pass(&motion, VASE_NEAR_MM, 260.0, 230, |i| (41..100).contains(&i), |_, _| {});
    let lost_at = run.iter().find(|s| s.lost).expect("seen face-on, the box is not held by its surface").i;
    let back = run.iter().filter(|s| s.i > lost_at && !s.lost).count();
    println!("lost at {lost_at}, {back} placed after that, {} wrong keyframes", wrong_keyframes(&run));
    // The gate on each picture's own surface: without it the face-on pictures follow the velocity.
    assert!(lost_at < 100, "lost at {lost_at}");
    assert_eq!(wrong_keyframes(&run), 0);
    assert!(run.iter().all(|s| s.off <= 3.0), "placed wrongly");
    assert!(run.iter().all(|s| !(s.i > lost_at && s.shape_only && !s.lost)), "placed by shape after a loss");
    assert!(back > 20, "colour brings it back: {back} placed");
}

/// A pass with a found platter: every pose, none for a lost picture. Pictures 21 to 23 show something
/// else: no colour, and 25 mm waves for a surface.
fn platter_pass_with_a_loss(version: u8, spec: &SceneSpec) -> Vec<Option<Transform>> {
    let options = PipelineOptions { colour_geometry: ColourGeometryOptions::for_capture_version(version).unwrap(), ..off() };
    let mut pipeline = pipeline_with(&spec.config, spec.near, spec.far, &options).unwrap();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let placed = (1..=spec.frames)
        .map(|i| {
            let mut frame = MockDevice::scan_frame(&spec.config, &spec.motion, i);
            if (21..=23).contains(&i) {
                frame.color.as_mut().unwrap().image.data.fill(0);
                let depth = frame.depth.as_mut().unwrap();
                for (n, v) in depth.data.iter_mut().enumerate().filter(|(_, v)| **v > 0) {
                    let wave = ((n as u32 % depth.width) as f32 * 0.2).sin() * ((n as u32 / depth.width) as f32 * 0.2).cos();
                    *v = (*v as f32 + wave * 25.0 / depth.scale_mm) as u16;
                }
            }
            let status = pipeline.process(&frame, &mut tracker).unwrap();
            assert!(version != 4 || i != 20 || pipeline.pose.as_ref().unwrap().shape_must_hold(), "{}: colour has led this pass", spec.name);
            (status.state != TrackingState::Lost).then_some(status.current_pose)
        })
        .collect();
    assert_eq!(pipeline.turntable_state(), Some(TurntableState::Cropped), "{}", spec.name);
    placed
}

/// Review of the fix: with a found platter the joint fit is not used, so no colour matches reach the
/// tracker. The rule that only colour brings a pass back must not act there: after one lost picture
/// none of the rest of the pass was placed. Version 4 is version 3 on such a pass.
#[test]
fn a_loss_does_not_end_a_pass_with_a_found_platter() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut weak = scs(35);
    weak.motion.turntable_step_rad = 1f32.to_radians();
    for spec in [sxc(35), weak] {
        let run = platter_pass_with_a_loss(4, &spec);
        let placed: Vec<bool> = run.iter().map(Option::is_some).collect();
        assert!(placed[..20].iter().all(|p| *p) && placed[20..23].iter().all(|p| !p), "{}: {placed:?}", spec.name);
        assert!(placed[23..].iter().filter(|p| **p).count() >= 10, "{}: it comes back: {placed:?}", spec.name);
        assert!(run == platter_pass_with_a_loss(3, &spec), "{}: not placed as version 3 places it", spec.name);
    }
}

/// Review F2: noise adds information to the turn a round part does not show, so a roughly measured
/// jar passed the limit, was placed at "no motion" without print and ended 58 degrees off.
#[test]
fn a_noisy_round_part_does_not_count_as_holding_its_turn() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut motion = sc2_motion(1.5);
    motion.vase_offset_mm = [0.0, 0.0];
    motion.camera_distance_mm = Some(170.0);
    motion.depth_noise_mm = 0.8;
    let mut said_holds = false;
    let run = v4_pass(&motion, VASE_NEAR_MM, 260.0, 100, |i| (51..81).contains(&i), |i, tracker| {
        said_holds |= i <= 51 && tracker.shape_holds();
    });
    let by_shape = run.iter().filter(|s| s.shape_only).count();
    let worst = run.iter().map(|s| s.off).fold(0.0, f32::max);
    println!("{by_shape} by shape, worst {worst:.1} deg");
    assert!(!said_holds && by_shape == 0, "{by_shape} by shape");
    // What drifts while the print is in view (3.5 degrees at this noise) is not this rule's.
    assert!(worst < 6.0, "worst {worst}");
}

/// A shaped part is not yet known to hold its turn before 30 pictures have said so.
#[test]
fn a_part_is_not_known_to_hold_before_thirty_pictures() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let motion = MockMotion { turntable_step_rad: 1.0f32.to_radians(), ..MockMotion::default() };
    let run = v4_pass(&motion, 150.0, 450.0, 26, |i| i >= 22, |_, _| {});
    assert!(run.iter().all(|s| !s.shape_only), "{} by shape", run.iter().filter(|s| s.shape_only).count());
}

/// After Pause nothing is known about the shape any more, also for the first picture, which is
/// judged before the history is cleared.
#[test]
fn after_a_pause_the_shape_is_not_known_to_hold() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let motion = MockMotion { turntable_step_rad: 1.0f32.to_radians(), ..MockMotion::default() };
    let run = v4_pass(&motion, 150.0, 450.0, 62, |i| i >= 60, |i, tracker| {
        if i == 60 {
            assert!(tracker.shape_holds(), "the desk pieces hold their turn");
            tracker.note_pause();
            assert!(!tracker.shape_holds());
        }
    });
    assert!(!run[59].shape_only, "placed by shape right after Resume");
}

/// The same after pictures that were placed by shape: the estimator must give colour a say again,
/// or the lost pass is never found when the print is back.
#[test]
fn a_box_lost_after_going_on_by_shape_is_found_by_its_colour() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut motion = sc2_motion(3.0);
    motion.vase_offset_mm = [0.0, 0.0];
    motion.vase_box_mm = [28.0, 80.0];
    motion.camera_distance_mm = Some(170.0);
    let run = v4_pass(&motion, VASE_NEAR_MM, 260.0, 160, |i| (41..100).contains(&i), |_, _| {});
    let by_shape = run.iter().filter(|s| s.shape_only && !s.lost).count();
    let lost_at = run.iter().find(|s| s.lost).expect("seen face-on, the box is not held by its surface").i;
    let back = run.iter().filter(|s| s.i > lost_at && !s.lost).count();
    println!("{by_shape} by shape, lost at {lost_at}, {back} placed after that, {} wrong keyframes", wrong_keyframes(&run));
    assert!(by_shape > 10, "{by_shape} by shape before the loss");
    assert_eq!(wrong_keyframes(&run), 0);
    assert!(run.iter().all(|s| s.off <= 3.0), "placed wrongly");
    assert!(back > 10, "colour brings it back: {back} placed");
}

/// After Pause the fit still knows what stood still before it: the depth images of the earlier
/// keyframes. Without them a pass with a large printed thing beside the turntable never found its
/// way back after Resume.
#[test]
fn a_pause_beside_a_printed_thing_does_not_lose_the_pass() {
    use scancraft_driver::mock::StillThing;
    static BOARD: &[StillThing] = &[StillThing::Block { centre: [-110.0, 60.0, 60.0], half: [45.0, 5.0, 70.0], yaw_deg: 30.0 }];
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let config = color_config(TurntableMode::TurntableContinuous);
    let mut motion = sc2_motion(1.5);
    motion.vase_offset_mm = [0.0, 0.0];
    motion.texture_cell_mm = 7.0;
    motion.texture_contrast = 1.0;
    motion.still_things = BOARD;
    let options = PipelineOptions { colour_geometry: ColourGeometryOptions::for_capture_version(4).unwrap(), ..off() };
    let mut pipeline = pipeline_with(&config, VASE_NEAR_MM, 280.0, &options).unwrap();
    pipeline.force_turntable_no_support(None);
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let (mut worst, mut wrong, mut lost, mut tail, mut to_truth) = (0.0f32, 0, 0, 0, None);
    for i in 1..=70u64 {
        // Paused before picture 40 while the platter turns on by five pictures.
        let mut k = i;
        if i >= 40 {
            if i == 40 {
                tracker.note_pause();
            }
            k += 5;
        }
        let frame = MockDevice::scan_frame(&config, &motion, k);
        let status = pipeline.process(&frame, &mut tracker).unwrap();
        if status.state == TrackingState::Lost {
            lost += 1;
            tail += 1;
            continue;
        }
        tail = 0;
        let truth = MockDevice::scan_truth(&config, &motion, k).rotation;
        let est = status.current_pose.rotation;
        let off = (*to_truth.get_or_insert_with(|| truth * est.inverse()) * est).angle_between(truth).to_degrees();
        worst = worst.max(off);
        wrong += usize::from(off > 3.0 && status.keyframe.is_some());
    }
    println!("worst {worst:.2} deg, {wrong} wrong keyframes, {lost} lost ({tail} at the end)");
    assert!(worst <= 3.0 && wrong == 0, "worst {worst} deg, {wrong} wrong keyframes");
    assert!(tail == 0, "{lost} lost, {tail} at the end");
}

/// A picture whose pose nothing measured pins is followed, not placed: it must not colour the
/// model either.
#[test]
fn a_followed_picture_is_not_recorded_for_the_model_colour() {
    let _guard = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut config = color_config(TurntableMode::TurntableContinuous);
    config.color_texture = true;
    let mut motion = sc2_motion(1.5);
    motion.vase_offset_mm = [0.0, 0.0];
    let options = PipelineOptions { colour_geometry: ColourGeometryOptions::for_capture_version(4).unwrap(), ..off() };
    let mut pipeline = pipeline_with(&config, VASE_NEAR_MM, VASE_FAR_MM, &options).unwrap();
    pipeline.force_turntable_no_support(None);
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
    let mut followed = Vec::new();
    for i in 1..=60u64 {
        let mut frame = MockDevice::scan_frame(&config, &motion, i);
        if i > 10 && i % 3 == 0 {
            // Noise, new in every picture: sharp enough to be recorded, nothing to match.
            for (n, v) in frame.color.as_mut().unwrap().image.data.iter_mut().enumerate() {
                *v = ((n as u64 / 3 ^ i << 32).wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 56) as u8;
            }
        }
        pipeline.process(&frame, &mut tracker).unwrap();
        if tracker.last_fit().verdict == Some(JointVerdict::Followed) {
            followed.push(frame.frame_index);
        }
    }
    let recorded: Vec<u64> = pipeline.rgb_keyframes().iter().map(|k| k.depth_frame_index).collect();
    println!("followed {followed:?}, recorded {recorded:?}");
    assert!(!followed.is_empty() && !recorded.is_empty());
    let both: Vec<u64> = recorded.iter().copied().filter(|i| followed.contains(i)).collect();
    assert!(both.is_empty(), "pictures of followed frames were recorded: {both:?}");
}
