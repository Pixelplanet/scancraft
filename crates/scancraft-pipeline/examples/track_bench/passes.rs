//! Finished Feature and Color passes on disk: `--passes DIR` writes them in the project's own file
//! formats with the truth beside them, `--refine DIR` reads them back, refines them with
//! `scancraft-refine` and scores each pass before and after. Nothing is tracked again.
//!
//! **The anchor.** `metrics::score` ties a pass to its first tracked frame. If that frame's group is
//! the minority, a sound cloud would count as all wrong. Here the anchor is the one frame's
//! `truth x pose^-1` that makes the most points right (tie: the lowest median position error), then
//! once replaced by the average over the frames it makes right, unless that makes fewer points
//! right. The same rule applies before and after; the first-frame anchor is a second column.

use crate::cases::{Case, Motion, RunSettings, Track};
use crate::metrics::{self, Anchor, Outcome, PassRun, Pose, Stored};
use crate::pass_files;
use glam::{DQuat, DVec3, Vec3};
use scancraft_core::Point3D;
use scancraft_io::capture::{ColorPairing, TrackRow};
use scancraft_refine::{refine_pass_traced, Decision, Settings, StoredFrame, Trace};
use scancraft_slam::{Keyframe, KeyframeData, Tracker, TrackerConfig};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;
use std::sync::{Condvar, Mutex};
use std::time::Instant;

const TRUTH: &str = "truth.bin";
const PASS: &str = "pass.json";
/// The scores of the pass as stored, once made.
const BEFORE: &str = "before.json";
/// Time between two frames, ms (as in `cases.rs`).
const PERIOD_MS: u64 = 66;

/// Whether a case's pass is written: Feature and Color passes, whose frames are placed by shape.
fn wanted(case: &Case) -> bool {
    matches!(case.track, Track::Feature | Track::Color)
}

pub fn case_dir(dir: &Path, seed: u64, case: &str) -> PathBuf {
    dir.join(format!("seed-{seed}")).join(case)
}

/// Bits of a cloud in its order: equal only for the same points in the same order.
fn cloud_hash(points: &[Point3D]) -> String {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    let mut add = |v: f32| {
        for b in v.to_bits().to_le_bytes() {
            h = (h ^ b as u64).wrapping_mul(0x0100_0000_01b3);
        }
    };
    for p in points {
        p.position.iter().chain(&p.normal).for_each(|v| add(*v));
        add(p.confidence);
    }
    format!("{h:016x}-{}", points.len())
}

fn pose_numbers(p: &Pose) -> [f64; 7] {
    [p.q.x, p.q.y, p.q.z, p.q.w, p.t.x, p.t.y, p.t.z]
}

fn write_numbers(path: &Path, numbers: impl Iterator<Item = f64>) -> Result<(), String> {
    let bytes: Vec<u8> = numbers.flat_map(f64::to_le_bytes).collect();
    std::fs::write(path, bytes).map_err(|e| format!("{}: {e}", path.display()))
}

fn read_numbers(path: &Path) -> Result<Vec<f64>, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let (chunks, []) = bytes.as_chunks::<8>() else {
        return Err(format!("{} is damaged", path.display()));
    };
    Ok(chunks.iter().map(|c| f64::from_le_bytes(*c)).collect())
}

/// A handheld pass is 400 MB, and rebuilding its cloud takes 1.5 GB for a moment: only this many
/// rebuilds run at once, whatever the number of jobs.
static REBUILDS: (Mutex<usize>, Condvar) = (Mutex::new(2), Condvar::new());

struct Slot;

impl Slot {
    fn take() -> Self {
        let mut free = REBUILDS.0.lock().unwrap_or_else(|e| e.into_inner());
        while *free == 0 {
            free = REBUILDS.1.wait(free).unwrap_or_else(|e| e.into_inner());
        }
        *free -= 1;
        Self
    }
}

impl Drop for Slot {
    fn drop(&mut self) {
        *REBUILDS.0.lock().unwrap_or_else(|e| e.into_inner()) += 1;
        REBUILDS.1.notify_one();
    }
}

/// Writes one finished pass. Also proves the control: the stored frames, copied and written and read
/// again, give the live cloud bit for bit (`control` in `pass.json`).
pub fn write(
    dir: &Path,
    case: &Case,
    motion: &Motion,
    run: &RunSettings,
    pass: &PassRun,
    tracker: &Tracker,
) -> Result<(), String> {
    if !wanted(case) {
        return Ok(());
    }
    static ONE: Mutex<()> = Mutex::new(());
    let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
    let dir = case_dir(dir, run.seed, &case.name);
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let frames: Vec<KeyframeData> = tracker.keyframes().iter().map(Keyframe::to_data).collect();
    if frames.len() != pass.stored.len() {
        return Err("a stored frame is discarded: its frame number is unknown".into());
    }
    let mut rows: Vec<TrackRow> = Vec::new();
    for (k, o) in pass.outcomes.iter().enumerate() {
        let (state, pose) = match o {
            Outcome::Dropped | Outcome::LeftOut => continue,
            Outcome::Tracked(p) => ("tracking", *p),
            Outcome::Lost => ("lost", Pose::IDENTITY),
            Outcome::Idle => ("idle", Pose::IDENTITY),
            _ => ("no_geometry", Pose::IDENTITY),
        };
        let at = k as u64 + 1;
        rows.push(TrackRow {
            segment: 0,
            frame: at,
            device_ms: at * PERIOD_MS,
            host_ms: at * PERIOD_MS,
            state: state.into(),
            keyframe: pass
                .stored
                .iter()
                .position(|s| s.frame == k)
                .map(|i| frames[i].id),
            rotation: pose.q.as_quat().to_array(),
            translation: pose.t.as_vec3().to_array(),
            color: ColorPairing::None,
            ..TrackRow::default()
        });
    }
    pass_files::write(&dir, &frames, &rows)?;

    let live = cloud_hash(&tracker.fused_points());
    let copied = cloud_hash(&rebuilt(tracker.config.clone(), frames));
    let fresh = TrackerConfig {
        fusion_voxel_mm: tracker.config.fusion_voxel_mm,
        ..TrackerConfig::default()
    };
    let read = cloud_hash(&rebuilt(fresh, pass_files::read_frames(&dir)?));
    let control = json!({
        "live": live,
        "copied_is_live": copied == live,
        "read_is_live": read == live,
    });
    if copied != live || read != live {
        eprintln!("{}: CONTROL FAILED {control}", case.name);
    }
    write_numbers(
        &dir.join(TRUTH),
        pass.truth
            .iter()
            .flat_map(pose_numbers)
            .chain(pass.cells.iter().flat_map(|c| c.to_array())),
    )?;
    let tracked: Vec<usize> = (0..pass.outcomes.len())
        .filter(|&k| matches!(pass.outcomes[k], Outcome::Tracked(_)))
        .collect();
    // The first tracked frame's anchor, as `metrics::score` takes it.
    let first = tracked.first().map(|&k| match pass.outcomes[k] {
        Outcome::Tracked(p) => pose_numbers(&pass.truth[k].then(&p.inverse())),
        _ => unreachable!("filtered"),
    });
    let info = json!({
        "case": case.name,
        "tracking": case.track.mode().label(),
        "motion": motion.name,
        "seed": run.seed,
        "noise": case.noisy,
        "frames": pass.truth.len(),
        "cells": pass.cells.len(),
        "point_pitch_mm": tracker.config.fusion_voxel_mm,
        "first_anchor": first,
        "live_wrong_share_first_anchor": metrics::score(pass)["wrong_pose_share"],
        "control": control,
    });
    let text = serde_json::to_string_pretty(&info).expect("plain JSON");
    std::fs::write(dir.join(PASS), text).map_err(|e| format!("{}: {e}", dir.display()))
}

fn rebuilt(config: TrackerConfig, frames: Vec<KeyframeData>) -> Vec<Point3D> {
    Tracker::from_keyframes(config, frames.into_iter().map(Keyframe::from_data).collect())
        .fused_points()
}

/// A pass read back, with its truth.
pub struct SavedPass {
    pub name: String,
    pub seed: u64,
    pub motion: Motion,
    pub pitch_mm: f32,
    pub frames: Vec<KeyframeData>,
    /// Place in the pass of each stored frame, from 0.
    pub places: Vec<usize>,
    /// True pose of every frame of the pass.
    pub truth: Vec<Pose>,
    cells: Vec<DVec3>,
    first_anchor: Option<Pose>,
    control: bool,
}

fn pose_from(v: &[f64]) -> Pose {
    Pose {
        q: DQuat::from_xyzw(v[0], v[1], v[2], v[3]),
        t: DVec3::new(v[4], v[5], v[6]),
    }
}

impl SavedPass {
    pub fn read(dir: &Path) -> Result<Self, String> {
        let path = dir.join(PASS);
        let text =
            std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let info: Value =
            serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        let n = info["frames"].as_u64().ok_or("no frame count")? as usize;
        let numbers = read_numbers(&dir.join(TRUTH))?;
        let (truth, cells) = numbers.split_at_checked(n * 7).ok_or("truth.bin is damaged")?;
        let frames = pass_files::read_frames(dir)?;
        let places = pass_files::read_times(dir, &frames)
            .into_iter()
            .map(|t| t.map(|t| t.1 as usize - 1).ok_or("a stored frame has no row"))
            .collect::<Result<Vec<_>, _>>()?;
        let first: Option<Vec<f64>> = info["first_anchor"]
            .as_array()
            .map(|a| a.iter().filter_map(Value::as_f64).collect());
        Ok(Self {
            name: info["case"].as_str().ok_or("no case name")?.to_string(),
            seed: info["seed"].as_u64().ok_or("no seed")?,
            motion: crate::cases::motion(info["motion"].as_str().ok_or("no motion")?),
            pitch_mm: info["point_pitch_mm"].as_f64().ok_or("no pitch")? as f32,
            frames,
            places,
            truth: truth.chunks(7).map(pose_from).collect(),
            cells: cells.chunks(3).map(DVec3::from_slice).collect(),
            first_anchor: first.filter(|v| v.len() == 7).map(|v| pose_from(&v)),
            control: info["control"]["read_is_live"] == true,
        })
    }

    pub fn true_pose(&self, i: usize) -> Pose {
        self.truth[self.places[i]]
    }

    fn error(&self, a: &Pose, i: usize, f: &KeyframeData) -> (f64, f64) {
        metrics::pose_error(&a.then(&Pose::of(&f.pose)), &self.true_pose(i))
    }

    /// Which kept frames `a` makes right.
    pub fn right(&self, frames: &[KeyframeData], a: &Pose) -> Vec<bool> {
        let ok = |(deg, mm): (f64, f64)| deg <= metrics::BAD_DEG && mm <= metrics::BAD_MM;
        frames
            .iter()
            .enumerate()
            .map(|(i, f)| !f.discarded && ok(self.error(a, i, f)))
            .collect()
    }

    /// See the module's text.
    pub fn best_anchor(&self, frames: &[KeyframeData]) -> Option<Pose> {
        let points = |right: &[bool]| -> usize {
            frames
                .iter()
                .zip(right)
                .filter(|(_, r)| **r)
                .map(|(f, _)| f.points.len())
                .sum()
        };
        let kept: Vec<usize> = (0..frames.len()).filter(|&i| !frames[i].discarded).collect();
        let tied = |i: usize| {
            self.true_pose(i)
                .then(&Pose::of(&frames[i].pose).inverse())
        };
        let mut best: Option<(usize, f64, Pose)> = None;
        for &i in &kept {
            let a = tied(i);
            let n = points(&self.right(frames, &a));
            let mut off: Vec<f64> = kept.iter().map(|&j| self.error(&a, j, &frames[j]).1).collect();
            off.sort_by(f64::total_cmp);
            let median = off[off.len() / 2];
            if best.is_none_or(|(m, d, _)| n > m || (n == m && median < d)) {
                best = Some((n, median, a));
            }
        }
        let (n, _, a) = best?;
        // The average over the frames it makes right, taken at the middle of the object.
        let right = self.right(frames, &a);
        let (mut q, mut t, mut count) = (DQuat::from_xyzw(0.0, 0.0, 0.0, 0.0), DVec3::ZERO, 0.0);
        for &i in kept.iter().filter(|&&i| right[i]) {
            let b = tied(i);
            q = q + if b.q.dot(a.q) < 0.0 { -b.q } else { b.q };
            t += b.t;
            count += 1.0;
        }
        let mean = Pose {
            q: q.normalize(),
            t: t / count,
        };
        if count > 0.0 && points(&self.right(frames, &mean)) >= n {
            Some(mean)
        } else {
            Some(a)
        }
    }

    /// Every number of `metrics::score` for the kept frames of `frames`, at the best anchor and
    /// (`first_*`) at the first tracked frame's, plus the coverage by right frames alone.
    pub fn score(&self, frames: &[KeyframeData]) -> Value {
        let config = TrackerConfig {
            fusion_voxel_mm: self.pitch_mm,
            ..TrackerConfig::default()
        };
        let cloud = {
            let _slot = Slot::take();
            rebuilt(config.clone(), frames.to_vec())
        };
        let points: Vec<Vec3> = cloud.iter().map(|p| Vec3::from(p.position)).collect();
        let Some(best) = self.best_anchor(frames) else {
            return json!({ "error": "no frame is kept" });
        };
        let run = |anchor: Pose, points: Vec<Vec3>| {
            let mut outcomes = vec![Outcome::Idle; self.truth.len()];
            let mut stored = Vec::new();
            for (f, &place) in frames.iter().zip(&self.places) {
                if !f.discarded {
                    let pose = Pose::of(&f.pose);
                    outcomes[place] = Outcome::Tracked(pose);
                    stored.push(Stored {
                        frame: place,
                        pose,
                        points: f.points.len(),
                    });
                }
            }
            metrics::score(&PassRun {
                outcomes,
                truth: &self.truth,
                step_deg: self.motion.step_deg,
                anchor: Anchor::Known(anchor),
                stored,
                points,
                map: None,
                turntable: self.motion.is_turntable(),
                shape: self.motion.shape(),
                cells: &self.cells,
                // No live run behind these stored frames: no per-frame fit diagnostics.
                diagnostics: Vec::new(),
                times_ms: Vec::new(),
                fusion_wait_ms: 0.0,
            })
        };
        let mut out = run(best, points);
        let right = self.right(frames, &best);
        let right_points: usize = (frames.iter().zip(&right))
            .filter(|(_, r)| **r)
            .map(|(f, _)| f.points.len())
            .sum();
        out["right_points"] = json!(right_points);
        out["bad_stored"] =
            json!((frames.iter().zip(&right)).filter(|(f, r)| !f.discarded && !**r).count());
        out["coverage_right"] = if right.iter().zip(frames).all(|(r, f)| *r || f.discarded) {
            out["coverage"].clone()
        } else {
            let _slot = Slot::take();
            let only: Vec<KeyframeData> = frames
                .iter()
                .zip(&right)
                .filter(|(_, r)| **r)
                .map(|(f, _)| f.clone())
                .collect();
            let points = rebuilt(config, only)
                .iter()
                .map(|p| Vec3::from(p.position))
                .collect();
            run(best, points)["coverage"].clone()
        };
        if let Some(first) = self.first_anchor {
            let s = run(first, Vec::new());
            for key in ["rot_worst_deg", "trans_worst_mm", "wrong_pose_share"] {
                out[format!("first_{key}")] = s[key].clone();
            }
        }
        out
    }
}

/// The pass folders below `dir` (`seed-N/CASE`), sorted.
pub fn find(dir: &Path, only: Option<&[String]>) -> Result<Vec<PathBuf>, String> {
    let list = |dir: &Path| -> Result<Vec<PathBuf>, String> {
        let mut v: Vec<PathBuf> = std::fs::read_dir(dir)
            .map_err(|e| format!("{}: {e}", dir.display()))?
            .filter_map(|e| Some(e.ok()?.path()))
            .filter(|p| p.is_dir())
            .collect();
        v.sort();
        Ok(v)
    };
    let mut out = Vec::new();
    for seed in list(dir)? {
        for case in list(&seed)? {
            let name = case.file_name().unwrap_or_default().to_string_lossy();
            if case.join(PASS).exists() && only.is_none_or(|o| o.iter().any(|n| *n == *name)) {
                out.push(case);
            }
        }
    }
    Ok(out)
}

/// Refines every pass below `dir` and scores it before and after.
pub fn refine_all(dir: &Path, only: Option<&[String]>, jobs: usize) -> Result<Value, String> {
    let folders = find(dir, only)?;
    let next = Mutex::new(0usize);
    let results: Mutex<Vec<(usize, Value)>> = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..jobs.max(1) {
            scope.spawn(|| loop {
                let i = {
                    let mut n = next.lock().unwrap();
                    *n += 1;
                    *n - 1
                };
                let Some(folder) = folders.get(i) else { return };
                let result = refine_one(folder)
                    .unwrap_or_else(|e| json!({ "folder": folder.display().to_string(), "error": e }));
                println!("{}", line(&result));
                results.lock().unwrap().push((i, result));
            });
        }
    });
    let mut results = results.into_inner().unwrap();
    results.sort_by_key(|r| r.0);
    Ok(Value::Array(results.into_iter().map(|r| r.1).collect()))
}

fn refine_one(folder: &Path) -> Result<Value, String> {
    let pass = SavedPass::read(folder)?;
    let times = pass_files::read_times(folder, &pass.frames);
    let stored: Vec<StoredFrame> = pass
        .frames
        .iter()
        .zip(times)
        .map(|(data, t)| {
            let (session, number, time_ms) = t.unwrap_or_default();
            StoredFrame {
                data,
                session,
                number,
                time_ms,
            }
        })
        .collect();
    let mut trace = Trace::default();
    trace.live = std::env::var_os("TRACK_BENCH_LIVE").is_some();
    let start = Instant::now();
    let settings = Settings::default();
    let report = refine_pass_traced(&stored, &settings, &AtomicBool::new(false), &mut trace)
        .map_err(|_| "cancelled")?;
    let seconds = start.elapsed().as_secs_f64();
    let frames = report.apply(&pass.frames);
    // Rebuilding the cloud takes longer than the check: the stored pass is scored once.
    let known = folder.join(BEFORE);
    let score_before = || match std::fs::read_to_string(&known) {
        Ok(text) => serde_json::from_str(&text).unwrap_or_default(),
        Err(_) => {
            let v = pass.score(&pass.frames);
            // (Only a saving of time: a folder that cannot be written is scored again.)
            let _ = std::fs::write(&known, v.to_string());
            v
        }
    };
    let changed = report.decision == Decision::Changed;
    let (before, after) = rayon::join(score_before, || changed.then(|| pass.score(&frames)));
    let after = if let Some(after) = after {
        after
    } else {
        let same = frames
            .iter()
            .zip(&pass.frames)
            .all(|(a, b)| a.pose == b.pose && a.discarded == b.discarded);
        if !same {
            return Err("an unchanged pass was changed".into());
        }
        before.clone()
    };

    // Frame by frame at the best anchor of each side.
    let anchors = (pass.best_anchor(&pass.frames), pass.best_anchor(&frames));
    let (mut lost_right, mut lost_right_frames, mut spoiled, mut kept_right) = (0, 0, 0, 0);
    let mut per_frame = Vec::new();
    if let (Some(a), Some(b)) = anchors {
        let (was, is) = (pass.right(&pass.frames, &a), pass.right(&frames, &b));
        for i in 0..frames.len() {
            let n = frames[i].points.len();
            if was[i] && frames[i].discarded {
                lost_right += n;
                lost_right_frames += 1;
            }
            if was[i] && is[i] {
                kept_right += n;
            }
            let (from, to) = (Pose::of(&pass.frames[i].pose), Pose::of(&frames[i].pose));
            let (deg, mm) = metrics::pose_error(&to, &from);
            if was[i] && !is[i] && !frames[i].discarded && (deg > 0.3 || mm > 2.0) {
                spoiled += 1;
            }
            let e = (
                metrics::pose_error(&a.then(&from), &pass.true_pose(i)),
                metrics::pose_error(&b.then(&to), &pass.true_pose(i)),
            );
            per_frame.push(json!([
                pass.places[i],
                e.0 .0,
                e.0 .1,
                e.1 .0,
                e.1 .1,
                u8::from(frames[i].discarded)
            ]));
        }
    }
    let groups: Vec<Value> = report
        .groups
        .iter()
        .map(|g| {
            json!({
                "frames": g.frames.len(),
                "first": g.first.1,
                "last": g.last.1,
                "points": g.points,
                "verdict": format!("{:?}", g.verdict),
                "wrong_before": per_frame_wrong(&per_frame, &g.frames, 1),
            })
        })
        .collect();
    Ok(json!({
        "case": pass.name,
        "seed": pass.seed,
        "stored": pass.frames.len(),
        "control": pass.control,
        "seconds": seconds,
        "decision": format!("{:?}", report.decision),
        "changed": changed,
        "moved": report.moved,
        "holdout": format!("{:?}", report.holdout),
        "links": format!("{:?}", report.links),
        "free": report.free,
        "groups": groups,
        "trace": trace.lines,
        "before": before,
        "after": after,
        "right_points_set_aside": lost_right,
        "right_frames_set_aside": lost_right_frames,
        "right_points_kept": kept_right,
        "spoiled_frames": spoiled,
        "frame_errors": per_frame,
    }))
}

/// How many of `frames` are off by more than the limits (`at`: 1 = before, 3 = after).
fn per_frame_wrong(errors: &[Value], frames: &[usize], at: usize) -> usize {
    let off = |i: usize, k: usize| errors.get(i).and_then(|e| e[k].as_f64()).unwrap_or(0.0);
    frames
        .iter()
        .filter(|&&i| off(i, at) > metrics::BAD_DEG || off(i, at + 1) > metrics::BAD_MM)
        .count()
}

fn line(r: &Value) -> String {
    if let Some(e) = r["error"].as_str() {
        return format!("{}: {e}", r["folder"].as_str().unwrap_or("?"));
    }
    let f = |v: &Value, k: &str, by: f64, d: usize| {
        v[k].as_f64()
            .map_or("-".into(), |v| format!("{:.d$}", v * by))
    };
    let half = |v: &Value| {
        format!(
            "wrong {} % (first {}), worst {}/{} mm, surface {}/{}, cov {}/{}",
            f(v, "wrong_pose_share", 100.0, 1),
            f(v, "first_wrong_pose_share", 100.0, 1),
            f(v, "rot_worst_deg", 1.0, 2),
            f(v, "trans_worst_mm", 1.0, 1),
            f(v, "surface_median_mm", 1.0, 2),
            f(v, "surface_p95_mm", 1.0, 2),
            f(v, "coverage", 100.0, 1),
            f(v, "coverage_right", 100.0, 1),
        )
    };
    format!(
        "{:<28} s{} n{:<3} {:.0} s {}\n    before {}\n    after  {}\n    right set aside {} ({} points), spoiled {}",
        r["case"].as_str().unwrap_or("?"),
        r["seed"],
        r["stored"],
        r["seconds"].as_f64().unwrap_or(0.0),
        r["decision"].as_str().unwrap_or("?"),
        half(&r["before"]),
        half(&r["after"]),
        r["right_frames_set_aside"],
        r["right_points_set_aside"],
        r["spoiled_frames"],
    )
}
