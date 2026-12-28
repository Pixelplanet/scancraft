//! The surfel route a user has today against the TSDF, on the same synthetic depth frames.
//!
//! A case is a part, a way to scan it and an error level ([`cases`]); every seed gives another
//! draw of the errors. All arms get the same frames with the same poses, times and fused points.
//! The surfel arms run the app's tracker with fixed (marker) poses and the app's Reconstruct; the
//! TSDF arms fuse exactly the frames that tracker stored. `tsdf_verdict.rs` judges the results;
//! `examples/synth_tsdf.rs` runs it all.

use std::collections::BTreeMap;
use std::path::Path;
use std::time::Instant;

use glam::{DQuat, DVec3, Vec3};
use rayon::prelude::*;
use scancraft_core::{EdgeFilter, Mesh, Point3D, PointCloud};
use scancraft_slam::{DenseMarkerFusion, HintKind, PoseHint, Surfel, Tracker, TrackerConfig, TrackingState};
use scancraft_tsdf::{plan_slots, prepare_frame, CpuVolume, FrameParams, FrameTexels, TsdfConfig, TsdfError, TsdfReport};
use serde::{Deserialize, Serialize};

use crate::app_pipeline::{defaults, reconstruct_with, to_transform};
use crate::depth_frames::{apply_errors, oriented, render_true, seen, table, Behind, ErrorSpec, FrameSpec, NoisyFrame, TrueFrame, Views};
use crate::outer::{outer_score, samples, OuterScore, OuterTruth};
use crate::scene::Scene;
use crate::scenes::{self, Options};
use crate::sdf::{v3, Rigid, Shape};

/// Raise it when a change makes stored results incomparable: older files are then run again.
pub const RESULT_FORMAT: u32 = 2;
/// Samples of the true surface per case.
const SAMPLES: usize = 100_000;

/// Pose error of the frames. All levels have 0.2 mm depth noise.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Level {
    /// 0.2 mm and 0.06° per axis.
    N,
    /// 0.45 mm and 0.10° per axis: the size measured on real marker-placed frames, on the high
    /// side.
    R,
    /// N plus a slow drift of 0.4 mm over the pass.
    D,
}

/// How a case counts in the verdict.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Group {
    /// Enough frames on all of the surface.
    Dense,
    /// Dense, with some frames badly placed.
    BadPoses,
    /// Few frames per spot: judged on its own.
    FewVotes,
    /// Only for information.
    Reported,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Part {
    /// A scene of the catalogue (`scenes::build`).
    Named(&'static str),
    /// `scenes::through_hole_variant(thickness, diameter)`.
    ThroughHoles(f64, f64),
}

impl Part {
    fn scene(self) -> Scene {
        let options = Options::default();
        match self {
            Part::Named(n) => scenes::build(n, &options).expect("a scene of the catalogue"),
            Part::ThroughHoles(t, d) => scenes::through_hole_variant(t, d, &options),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Case {
    pub id: u32,
    pub part: Part,
    pub what: &'static str,
    pub levels: &'static [Level],
    pub group: Group,
    /// Counts for the gain on thin parts.
    pub thin: bool,
    pub frames: FrameSpec,
    /// Pose error (mm, degrees) in place of the level's.
    pub pose: Option<(f64, f64)>,
    pub grazing_power: f64,
    /// Share of the frames that are badly placed, and by how much, mm.
    pub bad: (f64, f64),
    /// Also run the TSDF at 0.5 and 0.7 mm.
    pub coarse: bool,
    /// Feature tracking: the surfel model fuses keyframes only and without the marker rules, the
    /// TSDF takes every frame the tracker accepted.
    pub feature: bool,
}

/// The cases of the comparison. Numbers 21 and 22 (slots of large sheets) have no surface to score:
/// `large_sheets_match_the_memory_table` in `scancraft-tsdf` covers them.
pub fn cases() -> Vec<Case> {
    use Level::*;
    let both = FrameSpec::new(120, Views::Both);
    let one = |n| FrameSpec::new(n, Views::OneSide);
    let fins = Part::Named("thin_fins");
    let sheet = Part::ThroughHoles(1.0, 3.0);
    let base = |id, part, what| Case {
        id,
        part,
        what,
        levels: &[N],
        group: Group::Dense,
        thin: false,
        frames: both,
        pose: None,
        grazing_power: 1.0,
        bad: (0.0, 0.0),
        coarse: false,
        feature: false,
    };
    let thin = |id, part, what| Case { thin: true, ..base(id, part, what) };
    let few = |id, part, what, frames| Case { group: Group::FewVotes, levels: &[N, R], frames, ..base(id, part, what) };
    let bad = |id, what, mm| Case { group: Group::BadPoses, bad: (0.05, mm), ..base(id, fins, what) };
    vec![
        thin(1, Part::ThroughHoles(2.0, 3.0), "2 mm plate with holes, both sides"),
        Case { levels: &[N, R], coarse: true, ..thin(2, sheet, "1 mm plate with holes, both sides") },
        Case { levels: &[N, R, D], coarse: true, ..thin(3, fins, "fins, both sides") },
        Case { frames: FrameSpec { world_rot: DQuat::from_rotation_arc(DVec3::Z, DVec3::ONE.normalize()), ..both }, ..thin(4, fins, "fins, plate normal along (1,1,1)") },
        few(5, fins, "fins, 40 frames", FrameSpec::new(40, Views::Both)),
        few(6, fins, "fins, one side, 60 frames", one(60)),
        bad(7, "fins, 5 % of the frames 1.5 mm off", 1.5),
        bad(8, "fins, 5 % of the frames 4.7 mm off", 4.7),
        thin(9, Part::Named("perforated_grille"), "grille, both sides"),
        thin(10, Part::Named("shell_two_pass"), "shell, both sides"),
        thin(11, Part::Named("cup_rim_partial"), "cup, both sides"),
        Case { levels: &[N, R], ..base(12, Part::Named("box_edges"), "block, both sides") },
        Case { levels: &[N, R], coarse: true, ..base(13, Part::Named("relief_fine"), "relief, both sides") },
        Case { pose: Some((0.05, 0.02)), ..base(14, Part::Named("relief_fine"), "relief, pose error 0.05 mm / 0.02°") },
        few(15, Part::Named("shell_two_pass"), "shell, one side, 60 frames", one(60)),
        Case { frames: FrameSpec { behind: Behind::Plane { gap_mm: 5.0, fused: true }, ..one(120) }, ..base(16, fins, "fins, scanned table 5 mm behind") },
        Case { frames: FrameSpec { behind: Behind::Plane { gap_mm: 20.0, fused: false }, ..one(120) }, ..base(17, Part::Named("perforated_grille"), "grille, table 20 mm behind, not fused") },
        Case { frames: FrameSpec { mixed_edge_px: 2, ..both }, ..base(18, fins, "fins, mixed pixels at depth edges") },
        Case { levels: &[N], feature: true, ..few(19, fins, "fins, Feature tracking (keyframes only)", FrameSpec { burst: 3, ..FrameSpec::new(40, Views::Both) }) },
        Case { group: Group::Reported, grazing_power: 2.0, ..base(20, Part::Named("box_edges"), "block, noise growing with 1/cos²") },
        Case { levels: &[N, R], frames: one(170), ..base(23, fins, "fins, one side, 170 frames") },
        Case { levels: &[N, R], frames: FrameSpec { behind: Behind::Far, ..both }, ..base(24, sheet, "1 mm plate with holes, far background") },
    ]
}

impl Case {
    /// Every arm a run of this case has.
    pub fn arms(&self) -> Vec<&'static str> {
        let tsdf = TSDF_ARMS.iter().take(if self.coarse { 3 } else { 1 }).flat_map(|a| [a.1, a.2]);
        SURFEL_ARMS.iter().map(|a| a.0).chain(tsdf).chain([ALL_FRAMES_ARM]).collect()
    }

    pub fn errors(&self, level: Level, seed: u64) -> ErrorSpec {
        let (pose_mm, pose_deg) = self.pose.unwrap_or(match level {
            Level::N | Level::D => (0.2, 0.06),
            Level::R => (0.45, 0.10),
        });
        ErrorSpec {
            noise_mm: 0.2,
            grazing_power: self.grazing_power,
            pose_mm,
            pose_deg,
            drift_mm: if level == Level::D { 0.4 } else { 0.0 },
            bad_share: self.bad.0,
            bad_mm: self.bad.1,
            seed,
        }
    }
}

/// A surfel arm: name, pitch of the fused points, marker fusion rules, cell of Reconstruct.
/// `surfel_dense` is what the app does by default, `surfel_fine` its High Detail setting.
pub const SURFEL_ARMS: [(&str, f32, bool, f32); 5] = [
    ("surfel_dense", 0.5, true, defaults::MC_CELL_MM),
    ("surfel_plain", 0.5, false, defaults::MC_CELL_MM),
    ("surfel_fine", 0.3, true, defaults::MC_CELL_MM),
    ("surfel_cell04", 0.5, true, 0.4),
    ("surfel_fine_cell04", 0.3, true, 0.4),
];
/// The app's default, which the coarser voxels are compared with.
pub const DEFAULT_ARM: &str = SURFEL_ARMS[0].0;
/// TSDF arms: voxel, the volume's own mesh, and Reconstruct run on its vertices.
pub const TSDF_ARMS: [(f32, &str, &str); 3] = [(0.4, "tsdf", "tsdf_points"), (0.5, "tsdf_05", "tsdf_points_05"), (0.7, "tsdf_07", "tsdf_points_07")];
/// Like `tsdf`, with the frames the tracker refused as well. Never judged.
pub const ALL_FRAMES_ARM: &str = "tsdf_all_frames";

/// One arm on one case and seed.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ArmRun {
    pub score: OuterScore,
    /// Frames fused.
    pub frames: usize,
    pub fuse_seconds: f64,
    pub mesh_seconds: f64,
    /// Surfel arms: whether the better result had the observation counts as confidence (a cleaned
    /// or merged pass) or 1 (an untouched pass), and the coverage within 0.25 mm of the other one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub counts_as_confidence: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub other_cov025: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tsdf: Option<TsdfReport>,
    /// Why there is no mesh.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// Everything about one case, level and seed (one JSON file).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CaseRun {
    pub format: u32,
    /// The commit it was made at, and a hash of all code there: results of different code are not
    /// judged together.
    pub commit: String,
    pub code: String,
    pub case: u32,
    pub what: String,
    pub level: Level,
    pub group: Group,
    pub thin: bool,
    pub seed: u64,
    pub frames: usize,
    /// Frames the tracker (at the app's default settings) stored, and how many of them were badly
    /// placed ones.
    pub stored: usize,
    pub bad_stored: usize,
    /// Samples of the true surface, and how many of them three frames show if the pixels the edge
    /// filter rejects count too (the score's `seen` leaves those out: no arm got them).
    pub samples: usize,
    pub in_view: usize,
    /// Fused points per frame, and how many of the stored frames' points voted in no TSDF pixel.
    pub points_per_frame: usize,
    pub unmatched_points: usize,
    pub seconds: f64,
    pub arms: BTreeMap<String, ArmRun>,
}

/// The frames of a case without errors and the truth to judge meshes by. Takes a while to make and
/// is the same for all levels and seeds.
pub struct Rendered {
    part: Shape,
    /// The table if it was scanned with the part.
    table: Option<Shape>,
    world_rot: DQuat,
    frames: Vec<TrueFrame>,
    truth: OuterTruth,
    samples: usize,
    in_view: usize,
}

impl Rendered {
    pub fn new(case: &Case) -> Self {
        let scene = case.part.scene();
        let bounds = (v3(scene.bounds[0]), v3(scene.bounds[1]));
        let part = scene.part;
        let sdf = |p: DVec3| part.sdf(p);
        let frames = render_true(&sdf, bounds, &case.frames);
        let points = samples(&sdf, bounds, scene.truth_cell_mm, SAMPLES);
        let in_view = seen(&points.points, &frames, case.frames.world_rot, None).into_iter().filter(|s| *s).count();
        let seen = seen(&points.points, &frames, case.frames.world_rot, edge_filter());
        let count = points.points.len();
        let truth = OuterTruth::new(&sdf, points, seen);
        let table = match case.frames.behind {
            Behind::Plane { gap_mm, fused: true } => Some(table(bounds, gap_mm)),
            _ => None,
        };
        Self { part, table, world_rot: case.frames.world_rot, frames, truth, samples: count, in_view }
    }

    /// Whether `case` can use these frames.
    pub fn same_frames(a: &Case, b: &Case) -> bool {
        a.part == b.part && a.frames == b.frames
    }

    /// Scores a mesh in the world frame.
    fn score(&self, mesh: &Mesh) -> OuterScore {
        let scene = |p: DVec3| self.table.as_ref().map_or(f64::INFINITY, |t| t.sdf(p)).min(self.part.sdf(p));
        if self.world_rot == DQuat::IDENTITY {
            return outer_score(mesh, &scene, &self.truth);
        }
        outer_score(&self.in_part_frame(mesh), &scene, &self.truth)
    }

    fn in_part_frame(&self, mesh: &Mesh) -> Mesh {
        let back = to_transform(&Rigid::new(self.world_rot.inverse(), DVec3::ZERO));
        let mut mesh = mesh.clone();
        for v in &mut mesh.vertices {
            v.position = back.transform_point3(v.position.into()).to_array();
            v.normal = (back.rotation * Vec3::from(v.normal)).to_array();
        }
        mesh
    }
}

/// The filter for flying pixels every arm gets its points through.
fn edge_filter() -> Option<EdgeFilter> {
    TrackerConfig::default().noise.edge_filter
}

/// What the tracker made of a pass.
struct SurfelPass {
    surfels: Vec<Surfel>,
    /// Frames it stored (and fused), and frames it accepted.
    stored: Vec<usize>,
    accepted: Vec<usize>,
    seconds: f64,
}

fn track(frames: &[NoisyFrame], clouds: &[PointCloud], pitch_mm: f32, marker_rules: bool) -> SurfelPass {
    let t = Instant::now();
    let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: pitch_mm, ..TrackerConfig::default() });
    if marker_rules {
        tracker.use_dense_marker_fusion(&DenseMarkerFusion::default());
    }
    let (mut stored, mut accepted) = (Vec::new(), Vec::new());
    for (i, (f, cloud)) in frames.iter().zip(clouds).enumerate() {
        tracker.set_frame_context(i as u64, f.time_ms, false);
        let before = tracker.keyframes().len();
        let status = tracker.register_with(cloud, Some(&f.depth), Some(PoseHint { pose: f.pose, kind: HintKind::Fixed }));
        if tracker.keyframes().len() > before {
            stored.push(i);
        }
        if status.state == TrackingState::Tracking {
            accepted.push(i);
        }
    }
    tracker.flush();
    let surfels = tracker.fused_surfels();
    SurfelPass { surfels, stored, accepted, seconds: t.elapsed().as_secs_f64() }
}

type Prepared = (FrameTexels, FrameParams);

fn fuse_tsdf(frames: &[NoisyFrame], prepared: &[Prepared], which: &[usize], voxel_mm: f32) -> Result<(Mesh, TsdfReport), TsdfError> {
    // The voxel size is part of the arm: never fall back to a coarser one.
    let cfg = TsdfConfig { voxel_mm, budget_bytes: u64::MAX, ..TsdfConfig::offline() };
    let plan = plan_slots(which.iter().map(|&i| (&prepared[i].0, &prepared[i].1, &frames[i].pose)), &cfg)?;
    let mut volume = CpuVolume::new(&plan, &cfg)?;
    for &i in which {
        volume.integrate(&prepared[i].0, &prepared[i].1)?;
    }
    let (out, report) = scancraft_tsdf::mesh(&volume, &cfg);
    Ok((out.mesh, report))
}

/// Runs every arm of `case` on one seed. With `meshes`, writes the arms' meshes (part frame) there
/// as PLY files. `code` is the commit and the hash of the code.
pub fn run_case(case: &Case, level: Level, seed: u64, rendered: &Rendered, code: (&str, &str), meshes: Option<&Path>) -> Result<CaseRun, String> {
    let start = Instant::now();
    let frames = apply_errors(&rendered.frames, &case.errors(level, seed));
    let edge = edge_filter();
    let clouds: Vec<PointCloud> = frames.par_iter().map(|f| f.fused_points(edge)).collect();

    let mut arms: BTreeMap<String, ArmRun> = BTreeMap::new();
    let save = |name: &str, mesh: &Mesh| -> Result<(), String> {
        let Some(dir) = meshes else { return Ok(()) };
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
        let file = dir.join(format!("case{:02}-{level:?}-{seed:04}-{name}.ply", case.id));
        scancraft_io::save_mesh_ply_binary(&rendered.in_part_frame(mesh), file).map_err(|e| e.to_string())
    };

    // Surfels: one tracker run per pitch and rule set.
    let mut passes: Vec<(f32, bool, SurfelPass)> = Vec::new();
    for (name, pitch, marker_rules, cell) in SURFEL_ARMS {
        let rules = marker_rules && !case.feature;
        if !passes.iter().any(|p| (p.0, p.1) == (pitch, rules)) {
            passes.push((pitch, rules, track(&frames, &clouds, pitch, rules)));
        }
        let pass = &passes.iter().find(|p| (p.0, p.1) == (pitch, rules)).unwrap().2;
        let mut best: Option<(ArmRun, Mesh)> = None;
        for counts in [false, true] {
            let t = Instant::now();
            let points = pass.surfels.iter().map(|s| Point3D { confidence: if counts { s.count as f32 } else { 1.0 }, ..Point3D::new(s.position.to_array()).with_normal(s.normal.to_array()) });
            let mesh = reconstruct_with(&PointCloud::from_points(points.collect()), &[], defaults::MESH_SMOOTHNESS, &crate::app_pipeline::AppSettings { cell_mm: cell, ..crate::app_pipeline::AppSettings::imports(0) }).mesh;
            let mesh_seconds = t.elapsed().as_secs_f64();
            let run = ArmRun {
                score: rendered.score(&mesh),
                frames: pass.stored.len(),
                fuse_seconds: pass.seconds,
                mesh_seconds,
                counts_as_confidence: Some(counts),
                other_cov025: best.as_ref().map(|b| b.0.score.cov025),
                ..Default::default()
            };
            match &mut best {
                Some((b, _)) if b.score.cov025 >= run.score.cov025 => b.other_cov025 = Some(run.score.cov025),
                _ => best = Some((run, mesh)),
            }
        }
        let (run, mesh) = best.expect("two runs");
        save(name, &mesh)?;
        arms.insert(name.into(), run);
    }

    // TSDF: what the tracker stored at the app's default settings.
    let default = &passes[0].2;
    let which = if case.feature { &default.accepted } else { &default.stored };
    let cfg = TsdfConfig::offline();
    let prepared: Vec<(FrameTexels, FrameParams, usize)> = frames
        .par_iter()
        .zip(&clouds)
        .map(|(f, c)| prepare_frame(&f.depth, &oriented(c), edge, &f.pose, &cfg).map(|(t, p, s)| (t, p, s.fused_points - s.matched)))
        .collect::<Result<_, _>>()
        .map_err(|e| e.to_string())?;
    let unmatched_points = which.iter().map(|&i| prepared[i].2).sum();
    let prepared: Vec<Prepared> = prepared.into_iter().map(|p| (p.0, p.1)).collect();
    for (voxel, own, points) in TSDF_ARMS.into_iter().take(if case.coarse { 3 } else { 1 }) {
        match fuse_tsdf(&frames, &prepared, which, voxel) {
            Ok((mesh, report)) => {
                let run = ArmRun {
                    score: rendered.score(&mesh),
                    frames: which.len(),
                    fuse_seconds: report.plan_seconds + report.integrate_seconds,
                    mesh_seconds: report.resolve_seconds + report.extract_seconds,
                    tsdf: Some(report),
                    ..Default::default()
                };
                save(own, &mesh)?;
                let t = Instant::now();
                let cloud = PointCloud::from_points(mesh.vertices.iter().map(|v| Point3D::new(v.position).with_normal(v.normal)).collect());
                let again = reconstruct_with(&cloud, &[], defaults::MESH_SMOOTHNESS, &crate::app_pipeline::AppSettings::imports(0)).mesh;
                let mesh_seconds = run.mesh_seconds + t.elapsed().as_secs_f64();
                save(points, &again)?;
                arms.insert(points.into(), ArmRun { score: rendered.score(&again), frames: which.len(), fuse_seconds: run.fuse_seconds, mesh_seconds, ..Default::default() });
                arms.insert(own.into(), run);
            }
            Err(e) => {
                let failed = ArmRun { score: rendered.score(&Mesh::new()), error: Some(e.to_string()), ..Default::default() };
                arms.insert(own.into(), failed.clone());
                arms.insert(points.into(), failed);
            }
        }
    }
    let all: Vec<usize> = (0..frames.len()).collect();
    let run = if *which == all {
        arms[TSDF_ARMS[0].1].clone()
    } else {
        match fuse_tsdf(&frames, &prepared, &all, TSDF_ARMS[0].0) {
            Ok((mesh, report)) => ArmRun {
                score: rendered.score(&mesh),
                frames: all.len(),
                fuse_seconds: report.plan_seconds + report.integrate_seconds,
                mesh_seconds: report.resolve_seconds + report.extract_seconds,
                tsdf: Some(report),
                ..Default::default()
            },
            Err(e) => ArmRun { score: rendered.score(&Mesh::new()), error: Some(e.to_string()), ..Default::default() },
        }
    };
    arms.insert(ALL_FRAMES_ARM.into(), run);

    Ok(CaseRun {
        format: RESULT_FORMAT,
        commit: code.0.into(),
        code: code.1.into(),
        case: case.id,
        what: case.what.into(),
        level,
        group: case.group,
        thin: case.thin,
        seed,
        frames: frames.len(),
        stored: default.stored.len(),
        bad_stored: default.stored.iter().filter(|&&i| frames[i].bad).count(),
        samples: rendered.samples,
        in_view: rendered.in_view,
        points_per_frame: clouds.iter().map(|c| c.points.len()).sum::<usize>() / clouds.len().max(1),
        unmatched_points,
        seconds: start.elapsed().as_secs_f64(),
        arms,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_core::Transform;

    #[test]
    fn the_cases_are_the_plan() {
        let c = cases();
        let ids: Vec<u32> = c.iter().map(|c| c.id).collect();
        assert_eq!(ids, (1..=20).chain(23..=24).collect::<Vec<_>>());
        assert_eq!(c.iter().map(|c| c.levels.len()).sum::<usize>(), 32);
        let of = |g| c.iter().filter(|c| c.group == g).map(|c| c.id).collect::<Vec<_>>();
        assert_eq!(of(Group::FewVotes), [5, 6, 15, 19]);
        assert_eq!(of(Group::BadPoses), [7, 8]);
        assert_eq!(of(Group::Reported), [20]);
        assert_eq!(c.iter().filter(|c| c.thin).map(|c| c.id).collect::<Vec<_>>(), [1, 2, 3, 4, 9, 10, 11]);
        assert_eq!(c.iter().filter(|c| c.coarse).map(|c| c.id).collect::<Vec<_>>(), [2, 3, 13]);
        for case in &c {
            assert!(!case.part.scene().name.is_empty());
        }
    }

    /// The whole path on a small part.
    #[test]
    fn every_arm_runs_on_the_same_frames() {
        let case = Case { frames: FrameSpec::new(16, Views::Both), ..cases()[1] };
        let rendered = Rendered::new(&case);
        let run = run_case(&case, Level::N, 1, &rendered, ("test", "0"), None).unwrap();
        assert_eq!((run.frames, run.stored, run.bad_stored), (16, 16, 0));
        let names: Vec<&str> = run.arms.keys().map(String::as_str).collect();
        let mut expected = case.arms();
        expected.sort_unstable();
        assert_eq!(names, expected);
        for (name, a) in &run.arms {
            assert!(a.error.is_none() && a.frames == 16, "{name}");
            assert!(a.score.cov050 > 50.0 && a.score.p50 < 0.3, "{name}: {:?}", a.score);
        }
        assert_eq!(run.arms["surfel_dense"].fuse_seconds, run.arms["surfel_cell04"].fuse_seconds);
        assert_eq!(run.unmatched_points, 0);
        // The same seed gives the same result.
        let again = run_case(&case, Level::N, 1, &rendered, ("test", "0"), None).unwrap();
        assert!(again.arms.iter().all(|(k, a)| a.score == run.arms[k].score));
    }

    /// A frame placed 12 mm too deep: the model stands in front of what it measured by more than
    /// the 8 mm the tracker calls a contradiction, so it refuses the frame, and the TSDF must not
    /// get it either. (On the small plates the tracker sees too little to judge and takes it.)
    #[test]
    fn the_tsdf_gets_the_frames_the_tracker_stored() {
        let case = Case { frames: FrameSpec::new(16, Views::Both), coarse: false, part: Part::Named("box_edges"), ..cases()[1] };
        let mut rendered = Rendered::new(&case);
        let pose = &mut rendered.frames[9].pose;
        *pose = Transform::from_rotation_translation(pose.rotation, pose.translation + pose.rotation * Vec3::Y * 12.0);
        let run = run_case(&case, Level::N, 1, &rendered, ("test", "0"), None).unwrap();
        assert_eq!(run.stored, 15);
        assert_eq!((run.arms["tsdf"].frames, run.arms["surfel_dense"].frames, run.arms[ALL_FRAMES_ARM].frames), (15, 15, 16));
        assert_eq!(run.arms["surfel_plain"].frames, 16);
    }

    #[test]
    fn feature_tracking_fuses_keyframes_and_gives_the_tsdf_all_accepted_frames() {
        let feature = cases().into_iter().find(|c| c.feature).unwrap();
        let case = Case { part: Part::ThroughHoles(2.0, 3.0), frames: FrameSpec { frames: 12, ..feature.frames }, ..feature };
        let run = run_case(&case, Level::N, 2, &Rendered::new(&case), ("test", "0"), None).unwrap();
        assert_eq!((run.frames, run.stored), (36, 12));
        assert_eq!((run.arms["tsdf"].frames, run.arms["surfel_dense"].frames), (36, 12));
    }

    #[test]
    fn turning_part_and_scanner_together_keeps_the_score() {
        let flat = Case { frames: FrameSpec::new(24, Views::Both), coarse: false, ..cases()[0] };
        let turned = Case { frames: FrameSpec { world_rot: DQuat::from_rotation_arc(DVec3::Z, DVec3::ONE.normalize()), ..flat.frames }, ..flat };
        let score = |c: &Case| run_case(c, Level::N, 3, &Rendered::new(c), ("test", "0"), None).unwrap().arms["tsdf"].score.clone();
        let (a, b) = (score(&flat), score(&turned));
        assert!((a.cov025 - b.cov025).abs() < 3.0 && (a.bias - b.bias).abs() < 0.03 && a.seen.abs_diff(b.seen) < a.seen / 100, "{a:?}\n{b:?}");
    }
}
