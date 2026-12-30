//! Run the same worker as the Check Pass card without applying the proposal.
use super::PassReplay;
use crate::check_pass::{self, LogRow, Progress, RunInput};
use scancraft_io::capture::TrackRow;
use scancraft_slam::{Keyframe, Tracker};
use serde_json::json;
use std::path::Path;
use std::sync::{Arc, Mutex};

fn row(r: &TrackRow) -> LogRow {
    LogRow {
        session: r.segment,
        number: r.frame,
        device_ms: r.device_ms,
        keyframe: r.keyframe,
    }
}

pub(super) fn replayed(r: PassReplay, id: u32) -> RunInput {
    RunInput {
        motion: r.motion,
        id,
        tracker: Arc::new(Mutex::new(r.tracker)),
        config: r.tracker_config,
        rows: r.rows.iter().map(row).collect(),
        pictures: r.pictures,
    }
}

pub(super) fn stored(dir: &Path, id: u32) -> Result<RunInput, String> {
    let (project, _) = crate::project::load_readable(dir)?;
    let p = project
        .passes
        .into_iter()
        .find(|p| p.id == id)
        .ok_or_else(|| format!("No readable pass {id}"))?;
    if p.keyframes.is_empty()
        || p.meta
            .unread
            .iter()
            .any(|u| u.part != crate::app::unread::Part::Places)
    {
        return Err("Missing or unreadable pass data".into());
    }
    let config = crate::project::tracker_config(
        &p.meta.scan_config,
        p.meta.device.as_ref(),
        p.meta.dense_marker_fusion,
        p.meta.one_layer_fusion,
    );
    let mut rows = Vec::new();
    if let Some(log) = &p.meta.capture {
        for r in &log.lock().map_err(|_| "Cannot read tracking log")?.rows {
            let mut item = row(r);
            if let Some(again) = &p.meta.tracked_again {
                item.keyframe = again.row_keyframe(r);
            }
            rows.push(item);
        }
    }
    let frames = p.keyframes.into_iter().map(Keyframe::from_data).collect();
    let mut tracker = Tracker::from_keyframes(config.clone(), frames);
    tracker.set_place_frames(p.places);
    Ok(RunInput {
        motion: Some(p.meta.scan_config.turntable_mode),
        id,
        tracker: Arc::new(Mutex::new(tracker)),
        rows,
        config,
        pictures: p.rgb_keyframes,
    })
}

pub(super) fn finish(input: Result<RunInput, String>, out: &Path) -> i32 {
    match input.and_then(|i| measure(i, out)) {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("Check Pass failed: {e}");
            1
        }
    }
}

fn measure(input: RunInput, out: &Path) -> Result<(), String> {
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
    let id = input.id;
    let original = input.tracker.clone();
    let by_id: std::collections::HashMap<_, _> = input
        .rows
        .iter()
        .filter_map(|r| r.keyframe.map(|k| (k, *r)))
        .collect();
    let start = std::time::Instant::now();
    let result = check_pass::run(input, &Progress::default())?;
    let seconds = start.elapsed().as_secs_f64();
    let old = original.lock().map_err(|_| "Tracker unavailable")?;
    let new = result.tracker.as_ref().unwrap_or(&old);
    let frames: Vec<_> = old.keyframes().iter().zip(new.keyframes()).map(|(a,b)| {
        let r = by_id.get(&a.id);
        let moved = if a.pose == b.pose { 0. } else {
            let data = a.to_data();
            check_pass::surface_move_mm(&data.points, data.centroid, &a.pose, &b.pose)
        };
        json!({"id":a.id, "session":r.map(|r|r.session), "frame":r.map(|r|r.number),
            "ms":r.map(|r|r.device_ms), "before":a.pose, "after":b.pose, "move_mm":moved,
            "turn_deg":scancraft_align::rotation_angle(a.pose.rotation,b.pose.rotation).to_degrees(),
            "was_discarded":a.discarded, "discarded":b.discarded})
    }).collect();
    let path = out.join(format!("check-pass-{id}.json"));
    let data = json!({"seconds":seconds,"shape":result.report.summary(),"colour":result.returns.map(|r| r.words()),
        "moved":result.moved.0,"median_mm":result.moved.1,"max_mm":result.moved.2,"max_deg":result.moved.4,
        "set_aside":result.set_aside,"frames":frames});
    std::fs::write(&path, serde_json::to_vec(&data).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    println!(
        "Check Pass {id}: {} moved, {} set aside in {seconds:.2} s. Wrote {}",
        result.moved.0,
        result.set_aside,
        path.display()
    );
    Ok(())
}
