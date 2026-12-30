//! Closes a finished Color pass of a saved project:
//! `close_pass <project> <pass id> [--out <folder>]`.
//!
//! `<project>` is a project folder, a `.scancraft` file, a `.scancraftz` bundle, or any folder
//! holding `pass-<id>/keyframes.bin`. Nothing is ever written into the project or pass folder.
//! With `--out <folder>`, writes the closed poses CSV, the rebuilt point clouds
//! (`pass-<id>-before.ply`, `pass-<id>-after.ply` via `Tracker::from_keyframes`), and
//! `after-pass.json`.

#[path = "support/pass_files.rs"]
#[allow(dead_code)]
mod pass_files;

use glam::{Quat, Vec3};
use scancraft_color::RgbKeyframe;
use scancraft_core::{ColorCamera, PointCloud, Transform};
use scancraft_io::capture::{read_tracking_log, write_tracking_log, TrackRow};
use scancraft_io::project as io_proj;
use scancraft_refine::{close_pass, ClosureSettings, Outcome, Picture, StoredFrame};
use scancraft_slam::{Keyframe, KeyframeData, Tracker, TrackerConfig};
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;
use std::sync::Arc;

#[derive(serde::Deserialize)]
struct RgbKeyframeManifestEntry {
    id: u64,
    timestamp_ms: u64,
    jpeg_file: String,
    width: u32,
    height: u32,
    camera: ColorCamera,
    sensor_pose: Transform,
    camera_pose: Transform,
    sharpness: f32,
    depth_frame_index: u64,
    #[serde(default)]
    object: Option<scancraft_color::ObjectArea>,
}

fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        std::process::exit(1);
    }
}

fn run() -> Result<(), String> {
    let mut positional: Vec<String> = Vec::new();
    let mut out: Option<PathBuf> = None;
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        match a.as_str() {
            "--out" => out = Some(PathBuf::from(it.next().ok_or("--out needs a folder")?)),
            _ if a.starts_with("--") => return Err(format!("unexpected option {a}")),
            _ => positional.push(a),
        }
    }
    if positional.len() != 2 {
        return Err("usage: close_pass <project> <pass id> [--out <folder>]".into());
    }
    let project = PathBuf::from(&positional[0]);
    let pass_id: u32 = positional[1]
        .parse()
        .map_err(|_| format!("pass id is not a number: {}", positional[1]))?;

    let mut _unpacked = None;
    let root = if io_proj::is_bundle(&project) {
        let tmp = std::env::temp_dir().join("scancraft-close-pass");
        let copy = scancraft_io::workdir::UnpackedCopy::unpack(&project, &tmp)
            .map_err(|e| format!("{}: {e}", project.display()))?;
        let d = copy.dir().to_path_buf();
        _unpacked = Some(copy);
        d
    } else if project.join(io_proj::keyframes_path(pass_id)).is_file() {
        project.clone()
    } else {
        io_proj::locate(&project)
            .map_err(|e| format!("{}: {e}", project.display()))?
            .root
    };
    let pass_dir = root.join(io_proj::pass_dir(pass_id));
    if !pass_dir.join(pass_files::KEYFRAMES).is_file() {
        return Err(format!(
            "pass {pass_id} has no {} in {}",
            pass_files::KEYFRAMES,
            pass_dir.display()
        ));
    }
    if let Some(out_dir) = &out {
        outside(out_dir, &root)?;
    }

    let frames = pass_files::read_frames(&pass_dir)?;
    let times = pass_files::read_times(&pass_dir, &frames);
    let rows = read_tracking_log(&pass_dir.join(pass_files::TRACKING)).unwrap_or_default();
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

    let rgb_kfs = read_rgb_keyframes(&root, pass_id)?;
    let pic_sessions = infer_picture_sessions(&rgb_kfs, &rows);
    let pictures: Vec<Picture> = rgb_kfs
        .iter()
        .zip(&pic_sessions)
        .map(|(rgb, &session)| Picture { rgb, session })
        .collect();

    let t0 = std::time::Instant::now();
    let closure = close_pass(
        &stored,
        &pictures,
        &ClosureSettings::default(),
        &AtomicBool::new(false),
        &|_| {},
    )
    .map_err(|_| "cancelled")?;

    println!(
        "pass {pass_id}: {} stored frames, {} pictures, {} views ({} skipped repeat), {:.1} s on {} threads",
        frames.len(),
        pictures.len(),
        closure.proof.views,
        closure.proof.skipped_repeat_views,
        t0.elapsed().as_secs_f64(),
        rayon::current_num_threads()
    );
    println!(
        "outcome: {:?} | loops: {} (of {} cands, {} disjoint) | gap: {:.3} -> {:.3} mm | moved_max: {:.2} mm",
        closure.outcome,
        closure.loops,
        closure.proof.loop_candidates,
        closure.proof.disjoint_loops,
        closure.gap_before_mm,
        closure.gap_after_mm,
        closure.moved_max_mm
    );
    println!(
        "proof: neighbour agree {:.1}% ({} pairs), hidden med {:.3} -> {:.3} mm (p95 {:.3} mm), weights>0.3 {:.1}%, turn med {:.3} -> {:.3} mm, rounds<=1mm {}/4 ({:?})",
        closure.proof.neighbour_loop_agree_share * 100.0,
        closure.proof.neighbour_loop_pairs,
        closure.proof.hidden_live_median_mm,
        closure.proof.hidden_pred_median_mm,
        closure.proof.hidden_pred_p95_mm,
        closure.proof.loop_weight_above_03_share * 100.0,
        closure.proof.turn_median_before_mm,
        closure.proof.turn_median_after_mm,
        closure.proof.rounds_within_1mm,
        closure.proof.round_p95_mm
    );

    if let Some(out_dir) = out {
        std::fs::create_dir_all(&out_dir).map_err(|e| format!("{}: {e}", out_dir.display()))?;
        let csv_after = out_dir.join(format!("pass-{pass_id}-after.csv"));
        let ply_before = out_dir.join(format!("pass-{pass_id}-before.ply"));
        let ply_after = out_dir.join(format!("pass-{pass_id}-after.ply"));
        let json_path = out_dir.join("after-pass.json");

        if !rows.is_empty() {
            let after_rows = update_rows(&rows, &frames, &stored, &closure);
            write_tracking_log(&csv_after, &after_rows)
                .map_err(|e| format!("{}: {e}", csv_after.display()))?;
        } else {
            write_frame_poses_csv(&csv_after, &frames, &times, &closure.frames)?;
        }

        let cloud_before = rebuild_cloud(&frames);
        let after_frames = closure.apply_to_keyframes(&frames);
        let cloud_after = rebuild_cloud(&after_frames);
        scancraft_io::ply::save_ply_binary(&cloud_before, &ply_before)
            .map_err(|e| format!("{}: {e}", ply_before.display()))?;
        scancraft_io::ply::save_ply_binary(&cloud_after, &ply_after)
            .map_err(|e| format!("{}: {e}", ply_after.display()))?;
        let json =
            serde_json::to_string_pretty(&closure.report()).map_err(|e| e.to_string())?;
        std::fs::write(&json_path, json)
            .map_err(|e| format!("{}: {e}", json_path.display()))?;
        println!(
            "wrote {}, {} ({} pts), {} ({} pts), and {}",
            csv_after.display(),
            ply_before.display(),
            cloud_before.len(),
            ply_after.display(),
            cloud_after.len(),
            json_path.display()
        );
    }
    Ok(())
}

fn read_rgb_keyframes(project_root: &Path, pass_id: u32) -> Result<Vec<RgbKeyframe>, String> {
    let manifest_rel = io_proj::rgb_manifest_path(pass_id);
    let manifest_path = project_root.join(&manifest_rel);
    if !manifest_path.is_file() {
        return Ok(Vec::new());
    }
    let rgb_dir = manifest_path
        .parent()
        .ok_or_else(|| "invalid RGB manifest path".to_string())?;
    let json = std::fs::read_to_string(&manifest_path)
        .map_err(|e| format!("{}: {e}", manifest_path.display()))?;
    let entries: Vec<RgbKeyframeManifestEntry> = serde_json::from_str(&json)
        .map_err(|e| format!("{}: {e}", manifest_path.display()))?;
    let mut seen = HashSet::new();
    let mut out = Vec::with_capacity(entries.len());
    for e in entries.into_iter().rev() {
        if !seen.insert(e.jpeg_file.clone()) {
            continue;
        }
        let jpeg_path = io_proj::resolve(rgb_dir, &e.jpeg_file).map_err(|er| er.to_string())?;
        let jpeg = std::fs::read(&jpeg_path)
            .map_err(|err| format!("{}: {err}", jpeg_path.display()))?;
        out.push(RgbKeyframe {
            id: e.id,
            timestamp_ms: e.timestamp_ms,
            jpeg: Arc::new(jpeg),
            width: e.width,
            height: e.height,
            camera: Arc::new(e.camera),
            sensor_pose: e.sensor_pose,
            camera_pose: e.camera_pose,
            sharpness: e.sharpness,
            depth_frame_index: e.depth_frame_index,
            object: e.object.map(Arc::new),
        });
    }
    out.reverse();
    Ok(out)
}

fn infer_picture_sessions(kfs: &[RgbKeyframe], rows: &[TrackRow]) -> Vec<u32> {
    if kfs.is_empty() {
        return Vec::new();
    }
    let max_seg = rows.iter().map(|r| r.segment).max().unwrap_or(0);
    if max_seg == 0 {
        return vec![0; kfs.len()];
    }
    let mut by_frame: HashMap<u64, Vec<(u32, u64)>> = HashMap::new();
    for r in rows {
        by_frame.entry(r.frame).or_default().push((r.segment, r.device_ms));
    }
    let mut out = Vec::with_capacity(kfs.len());
    let mut cur_seg = 0u32;
    let mut prev_id = None::<u64>;
    for kf in kfs {
        if let Some(pid) = prev_id {
            if kf.id <= pid {
                cur_seg = (cur_seg + 1).min(max_seg);
            }
        }
        let seg = by_frame
            .get(&kf.depth_frame_index)
            .and_then(|cands| {
                cands
                    .iter()
                    .filter(|&&(s, _)| s >= cur_seg)
                    .min_by_key(|&&(_, ms)| ms.abs_diff(kf.timestamp_ms))
                    .map(|&(s, _)| s)
            })
            .unwrap_or(cur_seg);
        cur_seg = seg;
        prev_id = Some(kf.id);
        out.push(seg);
    }
    out
}

fn update_rows(
    rows: &[TrackRow],
    frames: &[KeyframeData],
    stored: &[StoredFrame],
    closure: &scancraft_refine::Closure,
) -> Vec<TrackRow> {
    if closure.outcome != Outcome::Corrected {
        return rows.to_vec();
    }
    let kf_pose: HashMap<u64, Transform> = frames
        .iter()
        .zip(&closure.frames)
        .map(|(k, &p)| (k.id, p))
        .collect();
    rows.iter()
        .map(|row| {
            let mut out = row.clone();
            if let Some(p) = row.keyframe.and_then(|k| kf_pose.get(&k).copied()) {
                out.rotation = p.rotation.to_array();
                out.translation = p.translation.to_array();
            } else if row.has_pose() {
                let live = Transform {
                    rotation: Quat::from_array(row.rotation),
                    translation: Vec3::from(row.translation),
                    scale: Vec3::ONE,
                };
                let updated =
                    closure.apply_to_row_pose(stored, row.segment, row.device_ms, live);
                out.rotation = updated.rotation.to_array();
                out.translation = updated.translation.to_array();
            }
            out
        })
        .collect()
}

fn write_frame_poses_csv(
    path: &Path,
    frames: &[KeyframeData],
    times: &[Option<(u32, u64, u64)>],
    poses: &[Transform],
) -> Result<(), String> {
    use std::io::Write;
    let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut w = std::io::BufWriter::new(file);
    writeln!(w, "id,session,frame,device_ms,discarded,qx,qy,qz,qw,tx,ty,tz")
        .map_err(|e| e.to_string())?;
    for ((f, t), p) in frames.iter().zip(times).zip(poses) {
        let (seg, num, ms) = t.unwrap_or((0, f.id, 0));
        let (q, v) = (p.rotation, p.translation);
        writeln!(
            w,
            "{},{},{},{},{},{},{},{},{},{},{},{}",
            f.id, seg, num, ms, f.discarded as u8, q.x, q.y, q.z, q.w, v.x, v.y, v.z
        )
        .map_err(|e| e.to_string())?;
    }
    Ok(())
}

fn rebuild_cloud(frames: &[KeyframeData]) -> PointCloud {
    let tracker = Tracker::from_keyframes(
        TrackerConfig::default(),
        frames.iter().cloned().map(Keyframe::from_data).collect(),
    );
    PointCloud::from_points(tracker.fused_points())
}

fn outside(out: &Path, root: &Path) -> Result<(), String> {
    let mut probe = out.to_path_buf();
    while !probe.exists() {
        let Some(p) = probe.parent() else { break };
        if p.as_os_str().is_empty() {
            probe = PathBuf::from(".");
            break;
        }
        probe = p.to_path_buf();
    }
    let real_out = probe
        .canonicalize()
        .map_err(|e| format!("{}: {e}", out.display()))?;
    let real_root = root
        .canonicalize()
        .map_err(|e| format!("{}: {e}", root.display()))?;
    if real_out.starts_with(&real_root) {
        return Err(
            "output is never written inside the project folder: choose another --out folder"
                .into(),
        );
    }
    Ok(())
}
