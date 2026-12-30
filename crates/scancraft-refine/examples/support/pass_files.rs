//! Reads and writes the three files of a stored pass (`keyframes.bin`, `views.bin`,
//! `tracking.csv`) in the project's own formats. The mapping is that of
//! `apps/scancraft/src/project.rs`. Also used by the tracking benchmark
//! (`crates/scancraft-pipeline/examples/track_bench`).

use glam::{Quat, Vec3};
use scancraft_core::{PinholeIntrinsics, Transform};
use scancraft_io::capture::TrackRow;
use scancraft_io::project::{self, FreeSpaceViewRecord, KeyframeRecord, KeyframeViewRecord};
use scancraft_slam::{FreeSpaceView, KeyframeData};
use std::path::Path;

pub const KEYFRAMES: &str = "keyframes.bin";
pub const VIEWS: &str = "views.bin";
pub const TRACKING: &str = "tracking.csv";

fn to_record(k: &KeyframeData) -> KeyframeRecord {
    KeyframeRecord {
        id: k.id,
        rotation: k.pose.rotation.to_array(),
        translation: k.pose.translation.to_array(),
        rmse_mm: k.rmse_mm,
        visibility_conflict: k.visibility_conflict,
        new_points: k.new_points as u64,
        discarded: k.discarded,
        keyframe: k.keyframe,
        imu: k.imu.map(|q| q.to_array()),
        centroid: k.centroid.to_array(),
        points: k.points.clone(),
    }
}

fn from_record(r: KeyframeRecord) -> KeyframeData {
    KeyframeData {
        id: r.id,
        pose: Transform {
            rotation: Quat::from_array(r.rotation),
            translation: Vec3::from(r.translation),
            scale: Vec3::ONE,
        },
        rmse_mm: r.rmse_mm,
        visibility_conflict: r.visibility_conflict,
        new_points: r.new_points as usize,
        discarded: r.discarded,
        keyframe: r.keyframe,
        imu: r.imu.map(Quat::from_array),
        centroid: Vec3::from(r.centroid),
        points: r.points,
        view: None,
        registration: Vec::new(),
        coarse_voxels: None,
        leave_out_still: false,
    }
}

fn to_view_record(k: &KeyframeData) -> KeyframeViewRecord {
    let view = k.view.as_ref().map(|v| {
        let i = v.intrinsics();
        FreeSpaceViewRecord {
            width: v.width() as u32,
            height: v.height() as u32,
            fx: i.fx,
            fy: i.fy,
            cx: i.cx,
            cy: i.cy,
            scale_mm: v.scale_mm(),
            near_u16: v.near_u16().to_vec(),
        }
    });
    KeyframeViewRecord {
        keyframe_id: k.id,
        view,
        registration: k.registration.clone(),
        coarse_voxels: k.coarse_voxels,
    }
}

/// Writes the three files into `dir` (made if missing).
#[allow(dead_code)]
pub fn write(dir: &Path, frames: &[KeyframeData], rows: &[TrackRow]) -> Result<(), String> {
    let text = |e: scancraft_io::IoError| format!("{}: {e}", dir.display());
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let records: Vec<KeyframeRecord> = frames.iter().map(to_record).collect();
    project::write_keyframes(&dir.join(KEYFRAMES), &records).map_err(text)?;
    let views: Vec<KeyframeViewRecord> = frames.iter().map(to_view_record).collect();
    project::write_keyframe_views(&dir.join(VIEWS), &views).map_err(text)?;
    scancraft_io::capture::write_tracking_log(&dir.join(TRACKING), rows).map_err(text)
}

/// The stored frames of the pass in `dir`, with their views if `views.bin` exists.
pub fn read_frames(dir: &Path) -> Result<Vec<KeyframeData>, String> {
    let text = |e: scancraft_io::IoError| format!("{}: {e}", dir.display());
    let mut frames: Vec<KeyframeData> = project::read_keyframes(&dir.join(KEYFRAMES))
        .map_err(text)?
        .into_iter()
        .map(from_record)
        .collect();
    let views = dir.join(VIEWS);
    if !views.exists() {
        return Ok(frames);
    }
    let mut by_id: std::collections::HashMap<u64, KeyframeViewRecord> =
        project::read_keyframe_views(&views)
            .map_err(text)?
            .into_iter()
            .map(|v| (v.keyframe_id, v))
            .collect();
    for k in &mut frames {
        let Some(r) = by_id.remove(&k.id) else {
            continue;
        };
        k.view = r.view.and_then(|v| {
            let intrinsics = PinholeIntrinsics {
                fx: v.fx,
                fy: v.fy,
                cx: v.cx,
                cy: v.cy,
            };
            FreeSpaceView::from_u16(
                v.width as usize,
                v.height as usize,
                intrinsics,
                v.scale_mm,
                v.near_u16,
            )
        });
        k.registration = r.registration;
        k.coarse_voxels = r.coarse_voxels;
    }
    Ok(frames)
}

/// Session, frame number and device time (ms) of each stored frame, from `tracking.csv`; `None`
/// where the log does not name the frame (or is missing).
pub fn read_times(dir: &Path, frames: &[KeyframeData]) -> Vec<Option<(u32, u64, u64)>> {
    let rows = scancraft_io::capture::read_tracking_log(&dir.join(TRACKING)).unwrap_or_default();
    let by_id: std::collections::HashMap<u64, (u32, u64, u64)> = rows
        .iter()
        .filter_map(|r| r.keyframe.map(|k| (k, (r.segment, r.frame, r.device_ms))))
        .collect();
    frames.iter().map(|k| by_id.get(&k.id).copied()).collect()
}
