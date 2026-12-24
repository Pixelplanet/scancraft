//! Checks a finished pass on disk: `refine_pass PASS_FOLDER [--out CLOUD.ply] [--trace]`.
//!
//! `PASS_FOLDER` holds `keyframes.bin`, `views.bin` and `tracking.csv` (the last may be missing),
//! as in a saved project (`<project>/pass-<id>`). Prints the decision, the groups of frames and
//! every reason. With `--out` the cloud before and after is written next to each other
//! (`CLOUD-before.ply`, `CLOUD-after.ply`). Nothing is ever written into the pass folder.

#[path = "support/pass_files.rs"]
#[allow(dead_code)]
mod pass_files;

use scancraft_core::PointCloud;
use scancraft_refine::{refine_pass_traced, Decision, Settings, StoredFrame, Trace, Verdict};
use scancraft_slam::{Keyframe, KeyframeData, Tracker, TrackerConfig};
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;

fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        std::process::exit(1);
    }
}

fn run() -> Result<(), String> {
    let (mut folder, mut out, mut poses_out, mut stats, mut trace) =
        (None, None, None, false, Trace::default());
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        match a.as_str() {
            "--out" => out = Some(PathBuf::from(it.next().ok_or("--out needs a file name")?)),
            "--poses" => {
                poses_out = Some(PathBuf::from(
                    it.next().ok_or("--poses needs a file name")?,
                ))
            }
            "--stats" => stats = true,
            "--trace" => trace.live = true,
            _ if a.starts_with("--") || folder.is_some() => {
                return Err(format!("unexpected argument {a}"))
            }
            _ => folder = Some(PathBuf::from(a)),
        }
    }
    let folder = folder.ok_or(
        "usage: refine_pass PASS_FOLDER [--out CLOUD.ply] [--poses FILE.csv] [--stats] [--trace]",
    )?;
    if let Some(out) = &out {
        outside(out, &folder)?;
    }
    if let Some(poses_out) = &poses_out {
        outside(poses_out, &folder)?;
    }
    let frames = pass_files::read_frames(&folder)?;
    let times = pass_files::read_times(&folder, &frames);
    if stats || std::env::var_os("SCRATCH_STATS").is_some() {
        for (i, f) in frames.iter().enumerate().filter(|(i, _)| *i < 60 || i % 50 == 0) {
            println!(
                "frame {i} id {} key {} discarded {} points {} registration {} view {}",
                f.id,
                f.keyframe,
                f.discarded,
                f.points.len(),
                f.registration.len(),
                f.view.is_some()
            );
        }
        return Ok(());
    }
    let unknown = times.iter().filter(|t| t.is_none()).count();
    if unknown > 0 {
        println!(
            "{unknown} of {} stored frames are not in {}: their number stands for the time.",
            frames.len(),
            pass_files::TRACKING
        );
    }
    let stored: Vec<StoredFrame> = frames
        .iter()
        .zip(&times)
        .map(|(data, t)| {
            let (session, number, time_ms) = t.unwrap_or((0, data.id, 0));
            StoredFrame {
                data,
                session,
                number,
                time_ms,
            }
        })
        .collect();
    let start = std::time::Instant::now();
    let report = refine_pass_traced(
        &stored,
        &Settings::default(),
        &AtomicBool::new(false),
        &mut trace,
    )
    .map_err(|_| "cancelled")?;
    println!(
        "{} stored frames, {:.1} s on {} threads",
        frames.len(),
        start.elapsed().as_secs_f64(),
        std::thread::available_parallelism().map_or(1, usize::from)
    );

    let aside = report.set_aside.iter().filter(|s| **s).count();
    match &report.decision {
        Decision::Unchanged(why) => println!("Unchanged. {why}"),
        Decision::Changed => println!(
            "Changed. {aside} frames set aside, {}",
            if report.moved {
                "the places of the others improved."
            } else {
                "the others left exactly where they were."
            }
        ),
    }
    let l = report.links;
    println!("{} pairs of frames compared: {} hold each other, {} of them agree with the result, {} fit in more than one place.", l.tried, l.sound, l.agreeing, l.ambiguous);
    for f in &report.free {
        println!("{f}");
    }
    if let Some(h) = &report.holdout {
        for (name, p) in [
            ("blocks of 5 frames", h.short),
            ("a quarter of the pass", h.long),
        ] {
            println!("Hidden {name}: {} links, median error {:.3} -> {:.3} mm, 95 % below {:.3} -> {:.3} mm", p.links, p.before_median, p.after_median, p.before_p95, p.after_p95);
        }
    }
    println!("Groups:");
    for g in &report.groups {
        let (state, why) = match &g.verdict {
            Verdict::Main => ("main", ""),
            Verdict::SetAside(why) => ("set aside", why.as_str()),
            Verdict::NotChecked(why) => ("not checked", why.as_str()),
        };
        println!(
            "  {state:<11} {:4} frames, {:9} points, session {} frame {} ({:.1} s) to session {} frame {} ({:.1} s)  {why}",
            g.frames.len(), g.points, g.first.0, g.first.1, g.first.2 as f64 / 1000.0, g.last.0, g.last.1, g.last.2 as f64 / 1000.0
        );
    }
    let poses_path = poses_out.or_else(|| std::env::var_os("SCRATCH_POSES").map(PathBuf::from));
    if let Some(csv) = poses_path {
        use std::io::Write;
        outside(&csv, &folder)?;
        let file = std::fs::File::create(&csv).map_err(|e| format!("{}: {e}", csv.display()))?;
        let mut w = std::io::BufWriter::new(file);
        writeln!(w, "id,frame,device_ms,aside,qx,qy,qz,qw,tx,ty,tz,ax,ay,az,aw,ux,uy,uz")
            .map_err(|e| e.to_string())?;
        let after: std::collections::HashMap<_, _> = report
            .apply(&frames)
            .into_iter()
            .map(|f| (f.id, f.pose))
            .collect();
        for (i, f) in frames.iter().enumerate() {
            let t = times[i].unwrap_or((0, 0, 0));
            let (a, b) = (f.pose, after.get(&f.id).copied().unwrap_or(f.pose));
            let (q, r) = (a.rotation, b.rotation);
            let (x, y) = (a.translation, b.translation);
            writeln!(
                w,
                "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                f.id,
                t.1,
                t.2,
                report.set_aside[i] as u8,
                q.x,
                q.y,
                q.z,
                q.w,
                x.x,
                x.y,
                x.z,
                r.x,
                r.y,
                r.z,
                r.w,
                y.x,
                y.y,
                y.z
            )
            .map_err(|e| e.to_string())?;
        }
    }
    if let Some(out) = out {
        for (name, frames) in [("before", frames.clone()), ("after", report.apply(&frames))] {
            let path = with_suffix(&out, name);
            let cloud = cloud(frames);
            scancraft_io::ply::save_ply_binary(&cloud, &path)
                .map_err(|e| format!("{}: {e}", path.display()))?;
            println!("{} ({} points)", path.display(), cloud.len());
        }
    }
    Ok(())
}

/// The pass folder is somebody's scan: refuse to write into it.
fn outside(out: &Path, folder: &Path) -> Result<(), String> {
    let parent = match out.parent() {
        Some(p) if !p.as_os_str().is_empty() => p.to_path_buf(),
        _ => PathBuf::from("."),
    };
    let real = |p: &Path| {
        p.canonicalize()
            .map_err(|e| format!("{}: {e}", p.display()))
    };
    if real(&parent)?.starts_with(real(folder)?) {
        return Err(
            "the clouds are never written into the pass folder: choose another place for --out"
                .into(),
        );
    }
    Ok(())
}

fn with_suffix(out: &Path, name: &str) -> PathBuf {
    let stem = out
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "cloud".into());
    out.with_file_name(format!("{stem}-{name}.ply"))
}

fn cloud(frames: Vec<KeyframeData>) -> PointCloud {
    let tracker = Tracker::from_keyframes(
        TrackerConfig::default(),
        frames.into_iter().map(Keyframe::from_data).collect(),
    );
    PointCloud::from_points(tracker.fused_points())
}
