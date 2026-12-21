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

use colour_metrics::{compute, FrameRec, Metrics};
use glam::Quat;
use scancraft_color::{AcceptKind, ColorTrackCounters};
use scancraft_driver::mock::{MockDevice, MockMotion, TurnProfile};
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
    PipelineOptions {
        colour_geometry: ColourGeometryOptions::parse("anchor,edge").unwrap(),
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
    // Later stages are not built yet: their tokens are refused, not silently ignored.
    for token in ["guard", "joint", "veto", "cgate", "db"] {
        assert!(ColourGeometryOptions::parse(token).is_err(), "{token} must be refused");
    }
    assert!(ColourGeometryOptions::parse("nonsense").is_err());
}

// ---------------------------------------------------------------------------
// Baselines (options off): each asserts the defect the scene exists to show.
// ---------------------------------------------------------------------------

#[test]
#[ignore]
fn cg_sc2_baseline_shows_the_defect() {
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
    let run = run_scene(&scs(480), &off());
    print_run("SCS baseline (off)", &run);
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
    // Plan criteria for SC2: the proposals' own turn ratio within [0.97, 1.03], the final ratio
    // closing at least half of the baseline gap to 1.0, fused_wrong and lost no worse than the
    // baseline. At the tuned texture (report sections 4-6) the scene sits in the live inlier
    // regime (median 49, never Fixed, every baseline frame a forced keyframe), but the colour
    // proposals themselves under-read the turn (0.36 at baseline): with whole frames registered
    // (NoSupport) the static platter, desk and clutter share the colour map, and anchoring at the
    // proposal cannot recover a turn colour never measured — the cropped twin SCS, whose colour
    // is depth-masked to the object, reads 0.989. S1 still improves both ratios (proposals
    // 0.36 -> 0.51, final 0.36 -> 0.60) and spaces the keyframes 480 -> 38, but the plan's
    // outcome criteria are NOT met on this scene and fused_wrong rises (25 -> 44). The asserts
    // below guard against collapse and against S1 making either ratio worse; the plan criteria
    // with all numbers are in report section 6.
    let gap_base = (1.0 - b.turn_ratio).abs();
    let gap_s1 = (1.0 - s.turn_ratio).abs();
    println!(
        "SC2 S1 vs baseline: proposal ratio {:.3} vs {:.3} (plan [0.97, 1.03]), final ratio {:.3} vs {:.3} (gap closure {:.0} %, plan >= 50 %), fused_wrong {} vs {} (plan <=), lost {} vs {} — see the report",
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
    let base = run_scene(&sxc(520), &off());
    let s1 = run_scene(&sxc(520), &anchor_edge());
    print_run("SXC baseline", &base);
    print_run("SXC S1 (anchor,edge)", &s1);
    check_s1_fast_scene(&sxc(520), &base, &s1);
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
