//! Check Pass: the pass check (`scancraft-refine`) on a pass's stored frames, and what using its
//! result changes. No interface state here: the refusal ([`refusal`]), the run ([`run`]) and the
//! saved record ([`CheckedPass`]). The card is `app_check_pass.rs` / `ui_check_pass.rs`.
//!
//! The check never touches the pass: the run works on a copy of the stored frames, and using the
//! result builds a **new** tracker from them, so Undo keeps the old one bit for bit.

mod evidence;

use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Mutex;

use glam::Vec3;
use scancraft_core::{Point3D, Transform};
use scancraft_refine::{refine_pass_with_progress, Decision, Report, Settings, StoredFrame};
use scancraft_refine::closure::{close_pass, ClosureSettings, Outcome, Picture, Reason};
use scancraft_slam::{Keyframe, KeyframeData, Tracker, TrackerConfig};

use crate::model::KeyframeInfo;

/// How a check is getting on, and the wish to end it. The library reports the stage and the share
/// done (never backwards, at least every second); the card reads them once a frame. The library's
/// own bar ends at "Done" before the app has applied the result and built the new surface, so its
/// share is scaled into the first 90 % and its "Done" is not the app's stage: the last tenth is
/// the app's own work, named as its own stage.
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
        // The library's share is scaled into the first 90 %; its "Done" is its own end, not the
        // app's — the app still has to apply the result and build the surface.
        self.done.fetch_max((p.done * 900.0) as u32, Ordering::Relaxed);
        if p.stage != "Done" {
            *self.stage.lock().unwrap_or_else(|e| e.into_inner()) = p.stage;
        }
    }

    /// The app's own last stage: applying the result and building the new surface.
    fn building_stage(&self) {
        *self.stage.lock().unwrap_or_else(|e| e.into_inner()) = "Building the new surface";
    }

    /// The answer is ready: the bar completes.
    fn finished(&self) {
        self.done.fetch_max(1000, Ordering::Relaxed);
    }
}

/// One row of the pass's tracking log, as the check needs it: when a frame was measured and
/// which stored frame it became. A copy; the log is never changed.
#[derive(Clone, Copy, Debug)]
pub struct LogRow {
    pub session: u32,
    /// The driver's frame number, which starts again with each stream (session).
    pub number: u64,
    /// The frame's device time stamp, ms (the device clock does not start again with a stream).
    pub device_ms: u64,
    pub keyframe: Option<u64>,
}

/// The rows of a pass's log, as the card and the command line use them.
///
/// The log of a pass Track Again made is still that of the live scan: its frame numbers count other pictures and it has
/// no row for a stored frame the live scan skipped. The new run's own map names every stored frame by session and
/// device time, a clock live and replay share, so there nothing goes by number (no picture has `u64::MAX`). The log's
/// rows still give the times between stored frames and name the frames of sessions that were continued live later.
pub fn log_rows(rows: &[scancraft_io::capture::TrackRow], again: Option<&crate::track_again::TrackedAgain>) -> Vec<LogRow> {
    let mapped = again.filter(|a| !a.row_frames.is_empty());
    let stored = mapped.into_iter().flat_map(|a| &a.row_frames).map(|&(session, device_ms, kf)| LogRow { session, number: u64::MAX, device_ms, keyframe: Some(kf) });
    let logged = rows.iter().map(|r| LogRow {
        session: r.segment,
        number: if mapped.is_some() { u64::MAX } else { r.frame },
        device_ms: r.device_ms,
        keyframe: match (mapped, again) {
            // (Its stored frames are named above, once each.)
            (Some(a), _) if r.segment < a.sessions => None,
            (_, Some(a)) => a.row_keyframe(r),
            _ => r.keyframe,
        },
    });
    stored.chain(logged).collect()
}

/// What a run starts from. The frames are copied inside the job, under a brief lock; the check
/// itself never holds the tracker.
pub struct RunInput {
    /// Resolved motion, including Auto after capture.
    pub motion: Option<scancraft_driver::TurntableMode>,
    pub id: u32,
    pub tracker: crate::model::SharedTracker,
    /// The pass's tracking log rows (every processed frame, with the stored frame it became).
    pub rows: Vec<LogRow>,
    /// The tracker config the pass is rebuilt with (the same a reopen uses).
    pub config: TrackerConfig,
    /// The pass's colour pictures, to move with their frames.
    pub pictures: Vec<scancraft_color::RgbKeyframe>,
}

/// A finished check: the report, and what using it would change.
pub struct CheckOutcome {
    pub report: Report,
    pub returns: Option<ReturnCheck>,
    /// Independent picture pairs selected the final placements. No drift
    /// solve ran afterwards, so there is no return-gap measurement.
    pub picture_selection: bool,
    /// How many stored frames the check looked at (a count, not the frames: the answer keeps no
    /// copy of them).
    pub frame_count: usize,
    /// The rebuilt tracker after both stages, only when either changed the pass.
    pub tracker: Option<Tracker>,
    /// Its fused surface (pass frame), when the check changed anything.
    pub points: Vec<Point3D>,
    /// The pass's colour pictures, moved with their frames.
    pub pictures: Vec<scancraft_color::RgbKeyframe>,
    /// What using the result does to the pictures (moved with their frame, with the frames
    /// around them in time, kept, left out).
    pub picture_moves: PictureMoves,
    /// Kept frames whose pose the check changed, and how far they moved, measured on each
    /// frame's own surface (the largest move over its points) from [`MOVE_GATE_MM`] on, and in
    /// degrees: (count, median mm, largest mm, median deg, largest deg).
    pub moved: (usize, f32, f32, f32, f32),
    /// Frames this check set aside, and kept frames it could not check (which move with the part
    /// they were stored against) or left where they were stored on proof.
    pub set_aside: usize,
    pub not_checked: usize,
    /// Kept frames the evidence left where they were stored on proof (they keep their place bit
    /// for bit), counted separately from the ones it could not check.
    pub stayed: usize,
}

impl CheckOutcome {
    /// Whether the check changed anything (the decision the card offers to use).
    pub fn changed(&self) -> bool {
        self.tracker.is_some()
    }

    pub fn colour_summary(&self) -> Option<String> {
        if self.picture_selection {
            Some("The colour pictures were used to check the proposed moves along the pass.".into())
        } else {
            self.returns.map(ReturnCheck::words)
        }
    }

    pub fn return_gap(&self) -> Option<[f64; 2]> {
        self.returns
            .filter(|r| r.outcome == Outcome::Corrected)
            .map(|r| [r.before, r.after])
    }
}

/// The shape report is kept intact even if only the colour pictures can prove a change.
#[derive(Clone, Copy, Debug)]
pub struct ReturnCheck {
    pub too_dark: bool,
    pub outcome: Outcome,
    pub before: f64,
    pub after: f64,
    /// Frames moved between two pictures where no picture confirms their place.
    pub unconfirmed: usize,
}

impl ReturnCheck {
    pub fn words(self) -> String {
        if self.too_dark {
            return "The colour pictures are too dark to check for drift.".into();
        }
        match self.outcome {
            Outcome::Corrected => {
                let mut words = format!(
                    "Where the scan came back to the same side, the two views were typically {:.2} mm apart. Now they are {:.2} mm apart.",
                    self.before, self.after
                );
                if self.unconfirmed > 0 {
                    words.push_str(&format!(
                        " {} frames between two pictures moved without a picture that confirms their place.",
                        self.unconfirmed
                    ));
                }
                words
            }
            Outcome::Unchanged(Reason::NeverCameBack) =>
                "By its tracked positions the scan did not return to the same side, so the pictures cannot show drift.".into(),
            Outcome::Unchanged(Reason::TooFar(degrees)) => format!(
                "The pictures suggest the pass is about {degrees} degrees off where it came back. That is too much to correct safely."
            ),
            Outcome::Unchanged(Reason::TooFewPictures) =>
                "Too few usable colour pictures to check for drift.".into(),
            Outcome::Unchanged(Reason::AlreadyFits) =>
                "The pictures already line up where the scan came back to the same side.".into(),
            Outcome::Unchanged(Reason::LoopsUnclear) =>
                "The pictures did not show enough matching detail to confirm drift.".into(),
            Outcome::Unchanged(Reason::NotProven(_)) =>
                "The pictures could not confirm a reliable correction for drift.".into(),
        }
    }
}

// Only explain a failed match. A readable dark print can still prove a correction.
// Sample across the pass so one covered lens or a black first picture cannot decide it.
fn too_dark<'a>(len: usize, jpeg: impl Fn(usize) -> &'a [u8]) -> bool {
    use scancraft_color::image_ops::{decode_jpeg, to_gray};
    let n = len.min(7);
    if n < 3 {
        return false;
    }
    let mut decoded = 0;
    let mut dark = 0;
    for k in 0..n {
        if let Some(img) = decode_jpeg(jpeg(k * (len - 1) / (n - 1))) {
            let gray = to_gray(&img);
            let sum: u64 = gray.data.iter().map(|&v| u64::from(v)).sum();
            decoded += 1;
            if sum < 16 * gray.data.len() as u64 {
                dark += 1;
            }
        }
    }
    decoded >= 3 && dark * 2 > decoded
}

#[test]
fn dark_pictures_need_a_majority_of_decodable_views() {
    fn picture(value: u8) -> Vec<u8> {
        let mut bytes = vec![];
        image::codecs::jpeg::JpegEncoder::new(&mut bytes)
            .encode(&[value; 64], 8, 8, image::ExtendedColorType::L8).unwrap();
        bytes
    }
    let (black, normal) = (picture(10), picture(100));
    assert!(too_dark(9, |i| if i == 0 { &normal } else { &black }));
    assert!(!too_dark(9, |i| if i == 0 { &black } else { &normal }));
    assert!(!too_dark(9, |i| if i < 2 { &black } else { &[] }));
}

#[test]
fn a_frame_without_a_log_row_borrows_its_place_in_time_and_no_number() {
    let frames: Vec<KeyframeData> = (0..5)
        .map(|id| KeyframeData {
            id,
            pose: Default::default(),
            rmse_mm: 0.0,
            visibility_conflict: 0.0,
            new_points: 0,
            discarded: false,
            keyframe: true,
            imu: None,
            centroid: Default::default(),
            points: Vec::new(),
            view: None,
            registration: Vec::new(),
            coarse_voxels: None,
            leave_out_still: false,
        })
        .collect();
    let of = |times: &HashMap<u64, (u32, u64, u64)>| -> Vec<(u32, u64, u64)> {
        stored_frames(&frames, times).iter().map(|f| (f.session, f.number, f.time_ms)).collect()
    };
    // Frames 2 (between two rows) and 4 (the last) have none.
    let times = HashMap::from([(0, (1, 10, 500)), (1, (1, 11, 600)), (3, (2, 4, 900))]);
    let got = of(&times);
    assert_eq!(got[2], (1, u64::MAX, 600), "the earlier neighbour on a tie");
    assert_eq!(got[4], (2, u64::MAX, 900));
    assert_eq!(got[3], (2, 4, 900));
    // No rows at all: nothing that a picture's frame number could name.
    assert_eq!(of(&HashMap::new()), vec![(0, u64::MAX, 0); 5]);
}

// A frame without a log row takes session and time from the nearest stored frame that has one (the
// earlier on a tie). Its number stays unknown, so no picture pairs with it by a made-up number.
fn stored_frames<'a>(
    frames: &'a [KeyframeData],
    times: &HashMap<u64, (u32, u64, u64)>,
) -> Vec<StoredFrame<'a>> {
    let known: Vec<(usize, (u32, u64, u64))> = frames
        .iter()
        .enumerate()
        .filter_map(|(i, f)| times.get(&f.id).map(|&row| (i, row)))
        .collect();
    frames
        .iter()
        .enumerate()
        .map(|(i, f)| {
            let (session, number, time_ms) = times.get(&f.id).copied().unwrap_or_else(|| {
                let after = known.partition_point(|&(k, _)| k < i);
                // `min_by_key` keeps the first of equals: the earlier one.
                let near = known[after.saturating_sub(1)..known.len().min(after + 1)]
                    .iter()
                    .min_by_key(|&&(k, _)| k.abs_diff(i));
                let (session, time_ms) = near.map_or((0, 0), |&(_, (s, _, t))| (s, t));
                (session, u64::MAX, time_ms)
            });
            StoredFrame {
                data: f,
                session,
                number,
                time_ms,
            }
        })
        .collect()
}

// The frame number can restart on Continue. Prefer the corresponding depth
// row and use device time to distinguish repeated frame numbers.
fn picture_session(rows: &[LogRow], rgb: &scancraft_color::RgbKeyframe) -> u32 {
    rows.iter()
        .min_by_key(|r| {
            (
                r.number != rgb.depth_frame_index,
                r.device_ms.abs_diff(rgb.timestamp_ms),
            )
        })
        .map_or(0, |r| r.session)
}

/// The check on a copy of the pass's stored frames. `Err(CANCELLED)` when asked to stop; a panic
/// inside the library is caught by the caller's job wrapper, as with any job.
pub fn run(input: RunInput, progress: &Progress) -> Result<CheckOutcome, String> {
    let RunInput {
        motion,
        id,
        tracker,
        rows,
        config,
        mut pictures,
    } = input;
    // Keyframe id -> (session, frame number, device time ms), from the pass's tracking log.
    let mut times: HashMap<u64, (u32, u64, u64)> = HashMap::new();
    for r in &rows {
        if let Some(kf) = r.keyframe {
            times.insert(kf, (r.session, r.number, r.device_ms));
        }
    }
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
    let stored = stored_frames(&frames, &times);
    let started = std::time::Instant::now();
    let mut report = refine_pass_with_progress(&stored, &Settings::default(), &progress.cancel, &|p| {
        progress.report(p)
    })
    .map_err(|_| crate::replay::CANCELLED.to_string())?;
    let selected = if !pictures.is_empty() && report.moved {
        *progress.stage.lock().unwrap_or_else(|e| e.into_inner()) = "Checking moves against colour pictures";
        let pics: Vec<_> = pictures
            .iter()
            .map(|rgb| Picture {
                rgb,
                session: picture_session(&rows, rgb),
            })
            .collect();
        evidence::choose(&mut report, &stored, motion, &pics, &progress.cancel)
            .map_err(|_| crate::replay::CANCELLED.to_string())?
    } else {
        false
    };
    drop(stored); // the borrow of `frames` ends here; the frames are moved on below
    let frame_count = frames.len();
    if progress.cancelled() {
        return Err(crate::replay::CANCELLED.into());
    }
    let shape_changed = matches!(report.decision, Decision::Changed);
    let old: Vec<OldPlace> = frames
        .iter()
        .map(|f| OldPlace {
            id: f.id,
            pose: f.pose,
            discarded: f.discarded,
        })
        .collect();
    let mut new_frames = frames;
    let mut picture_moves = PictureMoves::default();
    if shape_changed {
        new_frames = report.apply_owned(new_frames);
        picture_moves = move_pictures_with_frames(&mut pictures, &rows, &old, &new_frames);
    }

    // Both checks see the same pass coordinates. Shape can set frames aside,
    // so match pictures only after applying that result to the private copy.
    let mut returns = None;
    if !selected && !pictures.is_empty() {
        *progress.stage.lock().unwrap_or_else(|e| e.into_inner()) = "Comparing colour pictures";
        let stored = stored_frames(&new_frames, &times);
        let pics: Vec<_> = pictures
            .iter()
            .map(|rgb| Picture {
                rgb,
                session: picture_session(&rows, rgb),
            })
            .collect();
        let closure = close_pass(
            &stored,
            &pics,
            &ClosureSettings::default(),
            &progress.cancel,
            &|f| {
                progress
                    .done
                    .fetch_max(900 + (f * 50.) as u32, Ordering::Relaxed);
            },
        )
        .map_err(|_| crate::replay::CANCELLED.to_string())?;
        returns = Some(ReturnCheck {
            too_dark: matches!(closure.outcome, Outcome::Unchanged(
                Reason::TooFewPictures | Reason::NeverCameBack | Reason::LoopsUnclear
            )) && closure.proof.turn_links == 0
                && too_dark(pictures.len(), |i| pictures[i].jpeg.as_slice()),
            outcome: closure.outcome,
            before: closure.gap_before_mm,
            after: closure.gap_after_mm,
            unconfirmed: closure.proof.unconfirmed_frames,
        });
        if closure.outcome == Outcome::Corrected {
            for (frame, pose) in new_frames.iter_mut().zip(closure.frames) {
                frame.pose = pose;
            }
            for (rgb, pose) in pictures.iter_mut().zip(closure.pictures) {
                rgb.sensor_pose = pose;
                rgb.camera_pose = rgb.camera.world_from_color(&pose);
            }
        }
    }
    if progress.cancelled() {
        return Err(crate::replay::CANCELLED.into());
    }
    let corrected = returns.is_some_and(|r| r.outcome == Outcome::Corrected);
    let changed = shape_changed || corrected;
    let mut moved = (0usize, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
    if changed {
        progress.building_stage();

        // How far the kept frames moved, measured on each frame's own surface (at the centroid a
        // turn about an axis near it looked like nothing). A frame counts as moved from
        // MOVE_GATE_MM on; the frames below are not mentioned, though their poses are used
        // everywhere.
        let mut mm: Vec<f32> = Vec::new();
        let mut deg: Vec<f32> = Vec::new();
        for (o, n) in old.iter().zip(&new_frames) {
            if o.discarded || n.discarded || o.pose == n.pose {
                continue;
            }
            let m = surface_move_mm(&n.points, n.centroid, &o.pose, &n.pose);
            if m < MOVE_GATE_MM {
                continue;
            }
            mm.push(m);
            deg.push(scancraft_align::rotation_angle(o.pose.rotation, n.pose.rotation).to_degrees());
        }
        let median = |v: &mut Vec<f32>| {
            v.sort_by(f32::total_cmp);
            v.get(v.len() / 2).copied().unwrap_or(0.0)
        };
        let largest = |v: &Vec<f32>| v.iter().copied().fold(0.0f32, f32::max);
        moved = (
            mm.len(),
            median(&mut mm),
            largest(&mm),
            median(&mut deg),
            largest(&deg),
        );
    }
    // The new tracker, built from the new frames (moved, not cloned) — the same rebuild a reopen
    // does: from_keyframes re-fuses the kept frames synchronously.
    let (tracker, points) = if changed {
        if progress.cancelled() {
            return Err(crate::replay::CANCELLED.into());
        }
        let kfs = new_frames.into_iter().map(Keyframe::from_data).collect();
        let mut t = Tracker::from_keyframes(config, kfs);
        // The run asked for each frame's fusion count, which nobody collects from here on.
        t.report_fusion_frames(false);
        let _ = t.take_new_points();
        let points = t.fused_points();
        (Some(t), points)
    } else {
        (None, Vec::new())
    };
    // A cancel asked while the surface was built drops the result: the pass stays as it was.
    if progress.cancelled() {
        return Err(crate::replay::CANCELLED.into());
    }
    progress.finished();
    let set_aside = report.set_aside.iter().filter(|a| **a).count();
    // Frames the evidence says nothing about, and frames it left where they were stored on
    // proof, counted separately: the first move with the part they were stored against, the
    // second keep their place bit for bit.
    let mut not_checked = 0;
    let mut stayed = 0;
    // These are shape-only claims. A later colour correction supersedes them.
    if !corrected {
        for g in &report.groups {
            if matches!(g.verdict, scancraft_refine::Verdict::NotChecked(_)) {
                if g.stayed_where_stored() {
                    stayed += g.frames.len();
                } else {
                    not_checked += g.frames.len();
                }
            }
        }
    }
    log::info!(
        "Check Pass, pass {id}: {frame_count} stored frames in {:.1} s, changed: {changed}, {} moved (median {:.2} mm, largest {:.2} mm, largest turn {:.2} deg), {set_aside} set aside",
        started.elapsed().as_secs_f32(),
        moved.0,
        moved.1,
        moved.2,
        moved.4,
    );
    Ok(CheckOutcome {
        picture_selection: selected,
        report,
        returns,
        frame_count,
        tracker,
        points,
        pictures,
        picture_moves,
        moved,
        set_aside,
        not_checked,
        stayed,
    })
}

/// How closely a picture's sensor pose must match a stored frame's pose for the frame to count
/// as the one the picture was taken with. Both are stored as f32 and round-trip exactly, so the
/// tolerance only covers rounding, never a real difference of place.
const PICTURE_POSE_MM: f32 = 0.05;
const PICTURE_POSE_DEG: f32 = 0.05;

/// Whether a picture's sensor pose and a stored frame's pose are the same place, to rounding.
fn same_place(a: &scancraft_core::Transform, b: &scancraft_core::Transform) -> bool {
    a.translation.distance(b.translation) <= PICTURE_POSE_MM
        && scancraft_align::rotation_angle(a.rotation, b.rotation).to_degrees() <= PICTURE_POSE_DEG
}

/// A frame counts as moved from this surface move on (mm); the frames below are not mentioned
/// in the numbers, though their poses are used everywhere else.
pub const MOVE_GATE_MM: f32 = 0.05;

/// What the measurements need of a stored frame as it was before the check: its id, pose and
/// discarded flag. Its points are the new frame's — the check never touches them — so the old
/// frames themselves can be moved into the new ones instead of cloned.
#[derive(Clone, Copy, Debug)]
pub struct OldPlace {
    pub id: u64,
    pub pose: Transform,
    pub discarded: bool,
}

/// How far a frame's own surface moved between two poses: the largest move over its points
/// (sensor frame), over the corners of their bounding box when there are too many to walk with
/// a transform each (the move is convex in the point, so the box's corners bound it from
/// above), at the centroid when the frame has no points. 0 when the poses are equal.
pub fn surface_move_mm(
    points: &[([f32; 3], [i8; 3])],
    centroid: Vec3,
    old_pose: &Transform,
    new_pose: &Transform,
) -> f32 {
    if old_pose == new_pose {
        return 0.0;
    }
    const EXACT_POINTS: usize = 8192;
    if points.is_empty() {
        return old_pose.transform_point3(centroid).distance(new_pose.transform_point3(centroid));
    }
    if points.len() <= EXACT_POINTS {
        return points
            .iter()
            .map(|(p, _)| {
                let p = Vec3::from_slice(p);
                old_pose.transform_point3(p).distance(new_pose.transform_point3(p))
            })
            .fold(0.0f32, f32::max);
    }
    let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
    for (p, _) in points {
        let p = Vec3::from_slice(p);
        lo = lo.min(p);
        hi = hi.max(p);
    }
    let mut worst = 0.0f32;
    for x in [lo.x, hi.x] {
        for y in [lo.y, hi.y] {
            for z in [lo.z, hi.z] {
                let p = Vec3::new(x, y, z);
                worst = worst.max(old_pose.transform_point3(p).distance(new_pose.transform_point3(p)));
            }
        }
    }
    worst
}

/// What using the check's result does to the pass's colour pictures.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PictureMoves {
    /// Found their own stored frame (moved with it, or it did not move).
    pub with_frame: usize,
    /// Their depth frame was tracked but not stored: moved with the stored frames around them
    /// in time, in the same session.
    pub with_neighbours: usize,
    /// Kept their place: stored frames near them in time but nothing moved, or no stored frame
    /// near and nothing in their session moved.
    pub kept: usize,
    /// No stored frame near them in time and their session moved: left out, they would paint
    /// the moved surface from the old place.
    pub left_out: usize,
    /// Their own stored frame the check set aside as wrong: left out, they would paint the good
    /// surface with colours from a wrong place.
    pub set_aside: usize,
}

/// The pose change of one stored frame (`new * old^-1`).
fn frame_delta(old: &Transform, new: &Transform) -> Transform {
    scancraft_align::compose(new, &old.inverse())
}

/// Moves each colour picture with the stored frame it was taken with: by that frame's pose
/// change (`new * old^-1` applied to the picture's sensor pose; the camera pose follows from the
/// camera's fixed place on the scanner). A picture's frame is found **by place**: the stored
/// frames that stand where the picture was taken from (its sensor pose against the frame's pose
/// before the check, to rounding). No log is needed for that, so a pass Track Again made — which
/// keeps the live log, whose frame ids name the live frames, not these — and a pass without a
/// tracking log are matched the same way. When several stored frames stand at that place, the
/// log's device time decides (a picture was taken at a time, not at a number), and an exact tie
/// is no agreement at all — never picked by chance.
///
/// A picture whose depth frame was tracked but not stored (no stored frame stands where the
/// picture was taken) moves with the stored frames **around it in time, in its own session**: by
/// the pose change of the nearest stored frame in time (an exact tie goes to the earlier one),
/// when one is close — within three median gaps between stored frames (at least 250 ms, at most
/// 10 s). The nearest frame is the best evidence for which group the picture's own frame
/// belonged to: the check's changes are steps per group, and interpolating between a moved and
/// an unmoved neighbour would put the picture at a place neither of them supports (when both
/// neighbours moved together, the nearest frame's change is theirs to within the repair's own
/// scatter). A picture with no stored frame near in time keeps its place only when nothing in
/// its session moved (from [`MOVE_GATE_MM`] on, measured on the frames' own surface); when the
/// session moved it is **left out** — it would paint the moved surface from the old place. A
/// picture whose own stored frame the check **set aside as wrong** leaves the pass with it (a
/// set-aside frame keeps its pose, so without this rule the picture would stay and paint the
/// good surface with colours from a wrong place), and set-aside frames are never neighbours.
/// Returns what happened to each picture.
pub fn move_pictures_with_frames(
    pictures: &mut Vec<scancraft_color::RgbKeyframe>,
    rows: &[LogRow],
    old: &[OldPlace],
    new: &[KeyframeData],
) -> PictureMoves {
    let at: HashMap<u64, usize> = old.iter().enumerate().map(|(i, f)| (f.id, i)).collect();
    // Frames the check set aside as wrong (discarded now, not before): their pictures must not
    // colour the new surface — the check said that place is wrong.
    let aside: HashSet<usize> = old
        .iter()
        .zip(new)
        .enumerate()
        .filter(|(_, (o, n))| n.discarded && !o.discarded)
        .map(|(i, _)| i)
        .collect();
    // The row that named each stored frame (a frame is stored once), for the tie-break between
    // frames standing at one place: the log's device time decides, never a chance pick.
    let mut row_of: HashMap<u64, &LogRow> = HashMap::new();
    for r in rows {
        if let Some(kf) = r.keyframe {
            if at.contains_key(&kf) {
                row_of.entry(kf).or_insert(r);
            }
        }
    }
    // The stored frames of each session in device time, and the device-time range of each
    // session over all rows (the clock carries on across sessions, so the ranges do not
    // overlap; a picture's session is the range its time falls in, else the nearest).
    let mut session_frames: HashMap<u32, Vec<(u64, usize)>> = HashMap::new();
    let mut ranges: HashMap<u32, (u64, u64)> = HashMap::new();
    for r in rows {
        let e = ranges.entry(r.session).or_insert((r.device_ms, r.device_ms));
        e.0 = e.0.min(r.device_ms);
        e.1 = e.1.max(r.device_ms);
        let Some(kf) = r.keyframe else { continue };
        let Some(&i) = at.get(&kf) else { continue };
        if aside.contains(&i) {
            continue; // a set-aside frame is no neighbour: its place is known to be wrong
        }
        session_frames.entry(r.session).or_default().push((r.device_ms, i));
    }
    for v in session_frames.values_mut() {
        v.sort_by_key(|&(ms, _)| ms);
    }
    // How near in time a stored frame must be to count as around a picture.
    let window = |frames: &[(u64, usize)]| -> u64 {
        let mut gaps: Vec<u64> = frames.windows(2).map(|w| w[1].0 - w[0].0).collect();
        gaps.sort_unstable();
        let median = gaps.get(gaps.len() / 2).copied().unwrap_or(0);
        (3 * median).clamp(250, 10_000)
    };
    let session_of = |ms: u64| -> Option<u32> {
        ranges
            .iter()
            .min_by_key(|(_, &(lo, hi))| {
                if ms < lo {
                    lo - ms
                } else if ms > hi {
                    ms - hi
                } else {
                    0
                }
            })
            .map(|(&s, _)| s)
    };
    let mut moves = PictureMoves::default();
    let mut drop: Vec<usize> = Vec::new();
    for (pi, p) in pictures.iter_mut().enumerate() {
        // The stored frames that stand where the picture was taken (to rounding). No log is
        // needed to find them: a pass Track Again made keeps the live log, whose frame ids name
        // the live frames rather than these, and a pass without a log has no rows at all — but
        // the picture still stands exactly where its own frame stood.
        let agreeing: Vec<usize> = old
            .iter()
            .enumerate()
            .filter(|(_, f)| same_place(&p.sensor_pose, &f.pose))
            .map(|(i, _)| i)
            .collect();
        let chosen = match agreeing.as_slice() {
            [] => None,
            [i] => Some(*i),
            _ => {
                // Several stored frames stand at the same place: the log's device time decides
                // (a picture was taken at a time, not at a number), and an exact tie is no
                // agreement at all (never picked by chance).
                let mut best: Option<(u64, usize)> = None;
                let mut tied = false;
                for &i in &agreeing {
                    let Some(r) = row_of.get(&old[i].id) else {
                        continue;
                    };
                    let d = r.device_ms.abs_diff(p.timestamp_ms);
                    match best {
                        None => best = Some((d, i)),
                        Some((b, _)) if d < b => {
                            best = Some((d, i));
                            tied = false;
                        }
                        Some((b, _)) if d == b => tied = true,
                        _ => {}
                    }
                }
                if tied { None } else { best.map(|(_, i)| i) }
            }
        };
        if let Some(i) = chosen {
            if aside.contains(&i) {
                // The check set this picture's own frame aside as wrong: the picture leaves the
                // pass with it, it would paint the good surface from a wrong place.
                drop.push(pi);
                moves.set_aside += 1;
                continue;
            }
            if old[i].pose != new[i].pose {
                let delta = frame_delta(&old[i].pose, &new[i].pose);
                p.sensor_pose = scancraft_align::compose(&delta, &p.sensor_pose);
                p.camera_pose = p.camera.world_from_color(&p.sensor_pose);
            }
            moves.with_frame += 1;
            continue;
        }
        // The depth frame was tracked but not stored (or stands nowhere near the picture):
        // move the picture with the stored frames around it in time, in its own session.
        let Some(seg) = session_of(p.timestamp_ms) else {
            moves.kept += 1;
            continue;
        };
        let Some(frames) = session_frames.get(&seg) else {
            // No stored frame in this session at all: the check changed nothing here.
            moves.kept += 1;
            continue;
        };
        let w = window(frames);
        let ms = p.timestamp_ms;
        // The nearest stored frame in time (an exact tie goes to the earlier one).
        let nearest = frames.iter().min_by_key(|(fms, _)| (fms.abs_diff(ms), *fms)).copied();
        match nearest {
            Some((fms, i)) if fms.abs_diff(ms) <= w => {
                if surface_move_mm(&new[i].points, new[i].centroid, &old[i].pose, &new[i].pose) >= MOVE_GATE_MM {
                    let delta = frame_delta(&old[i].pose, &new[i].pose);
                    p.sensor_pose = scancraft_align::compose(&delta, &p.sensor_pose);
                    p.camera_pose = p.camera.world_from_color(&p.sensor_pose);
                    moves.with_neighbours += 1;
                } else {
                    moves.kept += 1;
                }
            }
            _ => {
                // No stored frame near in time. The picture may stay only when nothing in its
                // session moved away from under it; otherwise it is left out.
                let moved = frames
                    .iter()
                    .any(|&(_, i)| surface_move_mm(&new[i].points, new[i].centroid, &old[i].pose, &new[i].pose) >= MOVE_GATE_MM);
                if moved {
                    drop.push(pi);
                    moves.left_out += 1;
                } else {
                    moves.kept += 1;
                }
            }
        }
    }
    for &pi in drop.iter().rev() {
        pictures.remove(pi);
    }
    moves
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
    /// Kept frames whose pose moved, frames set aside as wrong, frames not checked, frames left
    /// where they were stored on proof.
    pub moved: u64,
    pub set_aside: u64,
    pub not_checked: u64,
    pub stayed: u64,
    /// How far the moved frames moved, mm on each frame's own surface: median and largest.
    pub median_mm: f32,
    pub max_mm: f32,
    /// The largest turn of a moved frame, degrees (shown from 0.5° on).
    pub max_deg: f32,
    /// Median return gap before and after the colour correction, in mm.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub return_gap_mm: Option<[f64; 2]>,
}

impl CheckedPass {
    /// What was done, for the inspector's tooltip.
    pub fn words(&self) -> String {
        let mut lines = vec![format!(
            "Checked on {} by ScanCraft {}",
            self.date, self.app
        )];
        let mut l = format!(
            "{} frames moved (median {:.2} mm, largest {:.2} mm), {} set aside, {} not checked, {} left where they were stored",
            self.moved, self.median_mm, self.max_mm, self.set_aside, self.not_checked, self.stayed
        );
        if self.max_deg >= 0.5 {
            l += &format!(", largest turn {:.1}°", self.max_deg);
        }
        lines.push(l);
        if let Some([before, after]) = self.return_gap_mm {
            let check = ReturnCheck {
                too_dark: false,
                outcome: Outcome::Corrected,
                before,
                after,
                unconfirmed: 0,
            };
            lines.push(check.words());
        }
        lines.push(
            "In plain words: the millimetres say how far a moved frame's own surface points moved (the largest over its points), not how far the scanner moved; frames that moved less than 0.05 mm are not counted."
                .to_string(),
        );
        lines.join("\n")
    }
}
