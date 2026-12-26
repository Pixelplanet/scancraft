//! Check Pass: the pass check (`scancraft-refine`) on a pass's stored frames, and what using its
//! result changes. No interface state here: the refusal ([`refusal`]), the run ([`run`]) and the
//! saved record ([`CheckedPass`]). The card is `app_check_pass.rs` / `ui_check_pass.rs`.
//!
//! The check never touches the pass: the run works on a copy of the stored frames, and using the
//! result builds a **new** tracker from them, so Undo keeps the old one bit for bit.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Mutex;

use scancraft_core::Point3D;
use scancraft_refine::{refine_pass_with_progress, Decision, Report, Settings, StoredFrame};
use scancraft_slam::{Keyframe, KeyframeData, Tracker, TrackerConfig};

use crate::model::KeyframeInfo;

/// How a check is getting on, and the wish to end it. The library reports the stage and the share
/// done (never backwards, at least every second); the card reads them once a frame.
#[derive(Debug, Default)]
pub struct Progress {
    /// Thousandths of the check done; only grows.
    done: AtomicU32,
    stage: Mutex<&'static str>,
    pub cancel: AtomicBool,
}

impl Progress {
    pub fn share(&self) -> f32 {
        self.done.load(Ordering::Relaxed) as f32 / 1000.0
    }

    pub fn stage(&self) -> &'static str {
        *self.stage.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn cancelled(&self) -> bool {
        self.cancel.load(Ordering::Relaxed)
    }

    fn report(&self, p: scancraft_refine::Progress) {
        self.done.fetch_max((p.done * 1000.0) as u32, Ordering::Relaxed);
        *self.stage.lock().unwrap_or_else(|e| e.into_inner()) = p.stage;
    }
}

/// What a run starts from. The frames are copied inside the job, under a brief lock; the check
/// itself never holds the tracker.
pub struct RunInput {
    pub id: u32,
    pub tracker: crate::model::SharedTracker,
    /// Keyframe id -> (session, frame number, device time ms), from the pass's tracking log.
    pub times: HashMap<u64, (u32, u64, u64)>,
    /// Driver frame number -> keyframe id, for moving a colour picture with its depth frame.
    pub frame_to_keyframe: HashMap<u64, u64>,
    /// The tracker config the pass is rebuilt with (the same a reopen uses).
    pub config: TrackerConfig,
    /// The pass's colour pictures, to move with their frames.
    pub pictures: Vec<scancraft_color::RgbKeyframe>,
}

/// A finished check: the report, and what using it would change.
pub struct CheckOutcome {
    pub report: Report,
    /// The stored frames as they were (the check's input).
    pub frames: Vec<KeyframeData>,
    /// The new tracker built from [`Report::apply`] (new poses, set-aside frames marked
    /// discarded), when the check changed anything.
    pub tracker: Option<Tracker>,
    /// Its fused surface (pass frame), when the check changed anything.
    pub points: Vec<Point3D>,
    /// The pass's colour pictures, moved with their frames.
    pub pictures: Vec<scancraft_color::RgbKeyframe>,
    /// Pictures whose depth frame is not a stored frame: kept as they are.
    pub pictures_unmoved: usize,
    /// Kept frames whose pose the check changed, and how far they moved, measured at each frame's
    /// centroid (mm on the surface) and in degrees: (count, median mm, largest mm, median deg,
    /// largest deg).
    pub moved: (usize, f32, f32, f32, f32),
    /// Frames this check set aside, and kept frames it could not check.
    pub set_aside: usize,
    pub not_checked: usize,
}

impl CheckOutcome {
    /// Whether the check changed anything (the decision the card offers to use).
    pub fn changed(&self) -> bool {
        matches!(self.report.decision, Decision::Changed)
    }
}

/// The check on a copy of the pass's stored frames. `Err(CANCELLED)` when asked to stop; a panic
/// inside the library is caught by the caller's job wrapper, as with any job.
pub fn run(input: RunInput, progress: &Progress) -> Result<CheckOutcome, String> {
    let RunInput {
        id,
        tracker,
        times,
        frame_to_keyframe,
        config,
        mut pictures,
    } = input;
    // A copy of the stored frames, under a brief lock; the check works on the copy.
    let frames: Vec<KeyframeData> = {
        let t = tracker
            .lock()
            .map_err(|_| "The pass's tracker is unavailable".to_string())?;
        t.keyframes().iter().map(Keyframe::to_data).collect()
    };
    if progress.cancelled() {
        return Err(crate::replay::CANCELLED.into());
    }
    let stored: Vec<StoredFrame> = frames
        .iter()
        .map(|f| {
            let (session, number, time_ms) = times.get(&f.id).copied().unwrap_or((0, f.id, 0));
            StoredFrame {
                data: f,
                session,
                number,
                time_ms,
            }
        })
        .collect();
    let started = std::time::Instant::now();
    let report = refine_pass_with_progress(&stored, &Settings::default(), &progress.cancel, &|p| {
        progress.report(p)
    })
    .map_err(|_| crate::replay::CANCELLED.to_string())?;
    let new_frames = report.apply(&frames);
    let changed = matches!(report.decision, Decision::Changed);
    let (tracker, points) = if changed {
        if progress.cancelled() {
            return Err(crate::replay::CANCELLED.into());
        }
        // The same rebuild a reopen does: from_keyframes re-fuses the kept frames synchronously.
        let kfs = new_frames.iter().cloned().map(Keyframe::from_data).collect();
        let mut t = Tracker::from_keyframes(config, kfs);
        // The run asked for each frame's fusion count, which nobody collects from here on.
        t.report_fusion_frames(false);
        let _ = t.take_new_points();
        let points = t.fused_points();
        (Some(t), points)
    } else {
        (None, Vec::new())
    };
    // How far the kept frames moved, measured where their surface is: each frame's centroid.
    let mut mm: Vec<f32> = Vec::new();
    let mut deg: Vec<f32> = Vec::new();
    for (old, new) in frames.iter().zip(&new_frames) {
        if old.discarded || old.pose == new.pose {
            continue;
        }
        let a = old.pose.transform_point3(old.centroid);
        let b = new.pose.transform_point3(old.centroid);
        mm.push(a.distance(b));
        deg.push(scancraft_align::rotation_angle(old.pose.rotation, new.pose.rotation).to_degrees());
    }
    let median = |v: &mut Vec<f32>| {
        v.sort_by(f32::total_cmp);
        v.get(v.len() / 2).copied().unwrap_or(0.0)
    };
    let largest = |v: &Vec<f32>| v.iter().copied().fold(0.0f32, f32::max);
    let moved = (
        mm.len(),
        median(&mut mm),
        largest(&mm),
        median(&mut deg),
        largest(&deg),
    );
    let pictures_unmoved = move_pictures_with_frames(&mut pictures, &frame_to_keyframe, &frames, &new_frames);
    let set_aside = report.set_aside.iter().filter(|a| **a).count();
    let not_checked = report
        .groups
        .iter()
        .filter(|g| matches!(g.verdict, scancraft_refine::Verdict::NotChecked(_)))
        .map(|g| g.frames.len())
        .sum();
    log::info!(
        "Check Pass, pass {id}: {} stored frames in {:.1} s, changed: {changed}, {} moved, {} set aside",
        frames.len(),
        started.elapsed().as_secs_f32(),
        moved.0,
        set_aside
    );
    Ok(CheckOutcome {
        report,
        frames,
        tracker,
        points,
        pictures,
        pictures_unmoved,
        moved,
        set_aside,
        not_checked,
    })
}

/// Moves each colour picture with the stored frame its depth frame became: by that frame's pose
/// change (`new * old^-1` applied to the picture's sensor pose; the camera pose follows from the
/// camera's fixed place on the scanner). Returns how many pictures have no stored frame (their
/// depth frame was not stored): they keep their place.
pub fn move_pictures_with_frames(
    pictures: &mut [scancraft_color::RgbKeyframe],
    frame_to_keyframe: &HashMap<u64, u64>,
    old: &[KeyframeData],
    new: &[KeyframeData],
) -> usize {
    let at: HashMap<u64, usize> = old.iter().enumerate().map(|(i, f)| (f.id, i)).collect();
    let mut unmoved = 0;
    for p in pictures.iter_mut() {
        let Some(&kf) = frame_to_keyframe.get(&p.depth_frame_index) else {
            unmoved += 1;
            continue;
        };
        let Some(&i) = at.get(&kf) else {
            unmoved += 1;
            continue;
        };
        if old[i].pose == new[i].pose {
            continue;
        }
        let delta = scancraft_align::compose(&new[i].pose, &old[i].pose.inverse());
        p.sensor_pose = scancraft_align::compose(&delta, &p.sensor_pose);
        p.camera_pose = p.camera.world_from_color(&p.sensor_pose);
    }
    unmoved
}

/// Why the check cannot run on a pass with these stored frames, from the library's own cheap
/// refusal ([`scancraft_refine::refusal_facts`]): the rules stay in the library. Cheap — counts
/// only, no disk and no tracker lock — so the menu can ask it on every frame.
pub fn refusal(keyframes: &[KeyframeInfo]) -> Option<&'static str> {
    let kept = keyframes.iter().filter(|k| !k.discarded).count();
    let not_keyframe = keyframes.iter().filter(|k| !k.discarded && !k.keyframe).count();
    let without_view = keyframes.iter().filter(|k| !k.discarded && !k.view).count();
    scancraft_refine::refusal_facts(kept, not_keyframe, without_view, &Settings::default())
}

/// Saved with a pass whose frames the check moved (the pass field `checked_pass`): when, by which
/// build, and what the check did. Optional; older projects have none and open as before.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct CheckedPass {
    /// When, and by which version of the app.
    pub date: String,
    pub app: String,
    /// Kept frames whose pose moved, frames set aside as wrong, frames not checked.
    pub moved: u64,
    pub set_aside: u64,
    pub not_checked: u64,
    /// How far the moved frames moved, mm on the surface: median and largest.
    pub median_mm: f32,
    pub max_mm: f32,
}

impl CheckedPass {
    /// What was done, for the inspector's tooltip.
    pub fn words(&self) -> String {
        let mut lines = vec![format!(
            "Checked on {} by ScanCraft {}",
            self.date, self.app
        )];
        lines.push(format!(
            "{} frames moved (median {:.2} mm, largest {:.2} mm), {} set aside, {} not checked",
            self.moved, self.median_mm, self.max_mm, self.set_aside, self.not_checked
        ));
        lines.join("\n")
    }
}
