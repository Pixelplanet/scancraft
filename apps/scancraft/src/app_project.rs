//! Project-level actions of the app: alignment (auto, point pairs, Align All, global
//! refinement) with a preview before accepting, merging, the reference pass, old same-position
//! seeding, and saving / opening the project folder. A child module of `app`, so it shares the
//! app's private state.
//!
//! Alignment, refinement and merging use each pass's object only (`crate::isolation`) unless the
//! user turns on "Use whole scene".

use std::path::PathBuf;
use std::sync::Arc;

use glam::Vec3;
use scancraft_align::{Alignment, MergeConfig, MergeInput, PassCloud};
use scancraft_core::{PointCloud, Transform};
use scancraft_mesh::Mesher;
use scancraft_render::{Camera, CameraPreset};

use super::{AlignPreview, HandResult, PairPicking, PosesPreview, Proposal, ScanCraftApp, ToastAction, Tone};
use crate::alignment::{self, AlignAllOutcome, PassInput, RefineOutcome};
use crate::isolation::{self, MaskCache};
use crate::model::*;
use crate::project::{self, AlignMethod, AlignState, LoadedPass, PassMarker, PassSource, PlacementDoubt, ProjectInfo, StoredPass, StoredProject, WallDoubt};
use crate::storage::{same_path, OpenRequest, OpenTarget, Store};
use scancraft_io::bundle::Item;
use scancraft_io::lock::LockFile;
use scancraft_io::workdir::{self, WorkFolder};

/// What a background job needs of one pass: (id, project <- pass, placed, reference, surface,
/// isolation cache).
type JobPass = (u32, Transform, bool, bool, PassSource, MaskCache);

/// All notes of one save, one after the other: none hides another. `None` when there is none.
fn join_notes<const N: usize>(notes: [Option<String>; N]) -> Option<String> {
    let all: String = notes.into_iter().flatten().collect();
    (!all.is_empty()).then_some(all)
}

/// What a tab's project lives in, for the rules of a save.
#[derive(Clone, Copy, PartialEq, Eq)]
enum StoreKind {
    /// A project folder (or not saved yet): it stays where it is when the tab saves elsewhere.
    Folder,
    /// A bundle's working folder: removed when the tab closes or moves to the saved place.
    Bundle,
}

/// Said when a save into the project's own place is refused because someone else holds it.
const SAVE_ELSEWHERE: &str = "To keep your changes, save under another name in Save Project";

/// The name a project is shown by in the status and the history, from the path it was picked as:
/// a bundle or project file without its extension, an older `project.json` or a project folder
/// by the folder's name.
pub(crate) fn project_label(path: &std::path::Path) -> String {
    use scancraft_io::project::{has_extension, BUNDLE_EXTENSION, PROJECT_EXTENSION};
    let name = |p: &std::path::Path| p.file_name().map(|n| n.to_string_lossy().into_owned());
    let label = if has_extension(path, BUNDLE_EXTENSION) || (has_extension(path, PROJECT_EXTENSION) && !path.is_dir()) {
        path.file_stem().map(|n| n.to_string_lossy().into_owned())
    } else if path.is_file() {
        path.parent().and_then(name)
    } else {
        name(path)
    };
    label.filter(|l| !l.is_empty()).unwrap_or_else(|| "project".into())
}

/// Passes with fewer points take no part in Align All.
const ALIGN_ALL_MIN_POINTS: usize = 200;

/// Passes placed in the project frame, as (transform, surface, isolation), optionally leaving one
/// out.
pub(super) fn placed(app: &ScanCraftApp, except: Option<u32>) -> Vec<(Transform, PassSource, MaskCache)> {
    app.passes.iter().filter(|p| p.meta.alignment.is_placed() && Some(p.id) != except).map(|p| (p.meta.transform, p.source(), p.mask.clone())).collect()
}

/// Which of the passes [`placed`] returns, in its order, are a guess through a wall, or hang on one.
pub(super) fn guessed_walls(app: &ScanCraftApp, except: Option<u32>) -> Vec<bool> {
    app.passes.iter().filter(|p| p.meta.alignment.is_placed() && Some(p.id) != except).map(|p| p.meta.alignment.doubt().is_some_and(|d| d.weak_wall)).collect()
}

/// Whether nothing holds the pass `source` at `pose` but passes whose own place through a wall is a guess
/// (`guessed`, one for each of `targets`): then it is off by as much as they are, however well it fits
/// them. `wall`: the wall the pass itself was placed through.
pub(super) fn rests_on_guess(source: &PassCloud, pose: &Transform, wall: Option<&scancraft_align::ThroughWall>, targets: &[(Transform, PassSource, MaskCache)], guessed: &[bool], whole_scene: bool) -> Result<bool, String> {
    if !guessed.contains(&true) {
        return Ok(false);
    }
    let sure: Vec<_> = targets.iter().zip(guessed).filter(|(_, guess)| !**guess).map(|(t, _)| t.clone()).collect();
    Ok(sure.is_empty() || !alignment::holds(&project_model(&sure, whole_scene)?, source, pose, wall.is_some_and(|w| w.settled())))
}

/// Said of such a pass when it is proposed.
pub(super) const ON_GUESS: &str = "it hangs on a pass placed through a wall on weak evidence";

/// A pass as alignment sees it, in its own frame: its object only unless `whole_scene`.
/// Filled points (Select Points' Fill Gap, confidence 0.0 on an edited surface) do not count:
/// the isolation mask is computed on ALL points and applied (its labels index the full cloud),
/// and the filled ones are dropped after, so the labels never shift.
pub(crate) fn pass_input(source: &PassSource, mask: &MaskCache, whole_scene: bool) -> Result<PassCloud, String> {
    let cloud = source.pass_cloud()?;
    let filled: Option<Vec<bool>> = match source {
        PassSource::Edited { surface, .. } if surface.points.iter().any(|p| p.confidence == 0.0) => {
            Some(surface.points.iter().map(|p| p.confidence == 0.0).collect())
        }
        _ => None,
    };
    let Some(filled) = filled else {
        return Ok(isolation::pass_input(cloud, mask, whole_scene));
    };
    if whole_scene {
        let points = cloud.points.into_iter().zip(filled).filter(|(_, f)| !*f).map(|(p, _)| p).collect();
        return Ok(PassCloud { points, views: cloud.views, support: cloud.support });
    }
    let m = isolation::mask_for(mask, &cloud.points);
    let points = cloud
        .points
        .into_iter()
        .zip(filled)
        .zip(m.object.iter())
        .filter(|((_, f), o)| !*f && **o)
        .map(|((p, _), _)| p)
        .collect();
    Ok(PassCloud { points, views: cloud.views, support: m.support })
}

/// The union of passes in the project frame, for aligning against. It keeps a table plane only
/// when it is a single pass (the passes stood differently on the table).
pub(super) fn project_model(passes: &[(Transform, PassSource, MaskCache)], whole_scene: bool) -> Result<PassCloud, String> {
    let mut model = PassCloud::default();
    for moved in project_passes(passes, whole_scene)? {
        model.points.extend(moved.points);
        model.views.extend(moved.views);
        model.support = if passes.len() == 1 { moved.support } else { None };
    }
    Ok(model)
}

/// Passes in the project frame, each for itself with its own table.
pub(super) fn project_passes(passes: &[(Transform, PassSource, MaskCache)], whole_scene: bool) -> Result<Vec<PassCloud>, String> {
    passes.iter().map(|(t, source, mask)| Ok(scancraft_align::quality::moved(&pass_input(source, mask, whole_scene)?, t))).collect()
}

/// The passes' clouds for a job, in their own frames.
fn job_inputs(passes: &[JobPass], whole_scene: bool) -> Result<Vec<PassInput>, String> {
    use rayon::prelude::*;
    passes
        .par_iter()
        .map(|(id, pose, placed, reference, source, mask)| Ok(PassInput { id: *id, pose: *pose, placed: *placed, reference: *reference, cloud: pass_input(source, mask, whole_scene)? }))
        .collect()
}

/// "a", "a and b", "a, b and c" for a status line naming passes.
pub(crate) fn join_names(names: &[String]) -> String {
    match names {
        [] => String::new(),
        [one] => one.clone(),
        [a, b] => format!("{a} and {b}"),
        [rest @ .., last] => format!("{} and {last}", rest.join(", ")),
    }
}

/// The note after Merge naming the passes it takes whole because their automatic isolation is
/// not sure ("Scan 1 taken whole (isolation not sure: check it in Clean)"); `None` when none is.
pub(crate) fn whole_unsure_note(names: &[String]) -> Option<String> {
    if names.is_empty() {
        return None;
    }
    let them = if names.len() == 1 { "it" } else { "them" };
    Some(format!("{} taken whole (isolation not sure: check {them} in Clean)", join_names(names)))
}

/// What Make Solid is built from: the placed passes as separate scans (the solid keeps one layer
/// per surface, from the most trusted pass), or, when no pass is placed (an opened older project
/// with only a merged model), the working cloud as one scan.
pub enum SolidInput {
    Passes {
        /// (scan id from 1, project <- pass, surface, isolation, merge weight, marker map in the pass frame)
        passes: Vec<(u8, Transform, PassSource, MaskCache, f32, Vec<PassMarker>)>,
        whole_scene: bool,
        /// The scan of the project's reference pass, which the offset correction never moves
        /// (`SolidConfig::anchor_scan`); `None` when no pass is the reference.
        anchor_scan: Option<u8>,
        /// (scan id, pass name) of every scan above, for the result summary.
        names: Vec<(u8, String)>,
    },
    Cloud(PointCloud),
}

impl SolidInput {
    /// The project's reference pass as a scan id (`anchor_scan`) and each scan's pass name; both
    /// empty for a cloud with no passes.
    pub fn passes_info(&self) -> (Option<u8>, Vec<(u8, String)>) {
        match self {
            SolidInput::Passes { anchor_scan, names, .. } => (*anchor_scan, names.clone()),
            SolidInput::Cloud(_) => (None, Vec::new()),
        }
    }
}

/// For each marker of `map` (pass frame), the normal Make Solid / Reconstruct use for it, or `None`
/// when it is no marker site: its centre is not finite, it is too small for a sticker (Revo lists
/// ~1 mm entries on bracket edges and screw bosses), or it lies neither on `surfels` nor in a
/// round sticker-sized cut-out of the sheet (Revo lists markers on parts it cut from the preview).
/// The decision is `scancraft_mesh::solid::marker_sites`; the normal is the listed one (Revo's
/// marker file has it), else the sum of the surface normals around it.
pub fn markers_on_surface(map: &[PassMarker], surfels: impl Iterator<Item = (Vec3, Vec3)>) -> Vec<Option<Vec3>> {
    let listed: Vec<scancraft_mesh::solid::ListedMarker> = map
        .iter()
        .map(|m| scancraft_mesh::solid::ListedMarker { centre: m.centre, normal: m.normal, radius_mm: m.radius_mm })
        .collect();
    scancraft_mesh::solid::marker_sites(&listed, surfels)
}

/// Which of a pass's markers Make Solid would use, for the interface (see
/// [`ScanCraftApp::marker_use`]).
#[derive(Debug, Clone, PartialEq)]
pub struct MarkerUse {
    key: u64,
    /// Per marker: on the pass's scanned surface (table and blocks included).
    pub on_scan: Vec<bool>,
    /// Per marker: on the isolated object; `None` until the pass's object has been isolated.
    pub on_object: Option<Vec<bool>>,
}

/// The solid's input points, its listed markers and the scan priority (most trusted first;
/// `None` when all passes weigh the same). Runs in the background job.
pub fn solid_points(input: SolidInput) -> Result<(Vec<scancraft_mesh::SolidPoint>, Vec<scancraft_mesh::solid::markers::Marker>, Option<Vec<u8>>), String> {
    use scancraft_mesh::SolidPoint;
    let ok = |p: Vec3, n: Vec3| p.is_finite() && n.is_finite() && n.length() > 1e-3;
    match input {
        SolidInput::Cloud(cloud) => Ok((
            cloud
                .points
                .iter()
                .map(|p| (Vec3::from_array(p.position), Vec3::from_array(p.normal)))
                .filter(|(p, n)| ok(*p, *n))
                .map(|(position, n)| SolidPoint { position, normal: n.normalize(), scan: 0 })
                .collect(),
            Vec::new(),
            None,
        )),
        SolidInput::Passes { passes, whole_scene, .. } => {
            let mut points = Vec::new();
            let mut markers = Vec::new();
            for (scan, t, source, mask, _, map) in &passes {
                let surfels = solid_surfels(source, mask, whole_scene)?;
                markers.extend(placed_markers(*scan, t, map, &surfels));
                let m = t.to_mat4();
                points.extend(surfels.into_iter().map(|(p, n, _)| (m.transform_point3(p), (t.rotation * n).normalize_or_zero())).filter(|(p, n)| ok(*p, *n)).map(|(position, normal)| SolidPoint { position, normal, scan: *scan }));
            }
            let weights: Vec<f32> = passes.iter().map(|p| p.4).collect();
            let priority = (weights.iter().any(|w| (w - weights[0]).abs() > 1e-6)).then(|| {
                let mut order: Vec<(u8, f32)> = passes.iter().map(|p| (p.0, p.4)).collect();
                order.sort_by(|a, b| b.1.total_cmp(&a.1));
                order.into_iter().map(|o| o.0).collect()
            });
            Ok((points, markers, priority))
        }
    }
}

/// One pass as Save Project collects it: (id, name, frames, shown, meta, tracker, imported
/// surface, cleaned surface, colour keyframes, object mask, marker map).
pub(crate) type SavePass = (u32, String, u64, bool, project::PassMeta, SharedTracker, Option<Arc<PointCloud>>, Option<Arc<PointCloud>>, Vec<scancraft_color::RgbKeyframe>, Option<Arc<isolation::ObjectMask>>, Vec<PassMarker>);

/// What Save Project writes, collected from the app (see `ScanCraftApp::save_input`).
pub(crate) struct SaveInput {
    passes: Vec<SavePass>,
    reference: Option<u32>,
    next_pass_id: u32,
    /// The merged model, shared with the app: a save writes it without copying it on the UI thread.
    merged: Option<(Arc<PointCloud>, Vec<u32>)>,
    merged_table_cut: Option<scancraft_fusion::KnownTable>,
    /// The mesh, shared with the app.
    mesh: Option<Arc<scancraft_core::Mesh>>,
    settings: serde_json::Value,
    notes: String,
    /// What could not be read when the project was opened: kept as it is.
    unread: crate::app::unread::Unread,
    /// The scan workers of this tab: a save waits for a stop's worker, which can log one more
    /// frame after the stop (`crate::worker::ScanWorkers`).
    scan_workers: Arc<crate::worker::ScanWorkers>,
}

impl SaveInput {
    /// Waits (at most `limit`) until the capture files of the passes are final: the scan workers
    /// that a stop may have left running one more frame have ended (their frame's row is in the
    /// tracking log by then), and the raw recordings have been written out. `false` when one is
    /// still writing.
    fn wait_for_recordings(&self, limit: std::time::Duration) -> bool {
        let until = || std::time::Instant::now().checked_add(limit).unwrap_or_else(std::time::Instant::now);
        let mut deadline = until();
        let mut done = true;
        for (id, _, _, _, meta, tracker, ..) in &self.passes {
            if meta.capture.is_none() || self.scan_workers.wait(*id, deadline.saturating_duration_since(std::time::Instant::now())) {
                continue;
            }
            // Not a recording: after a long pass the worker still merges the last keyframes into
            // the surface, holding the tracker, which the save needs anyway. Its files follow.
            drop(tracker.lock());
            deadline = until();
            done &= self.scan_workers.wait(*id, limit);
        }
        let stats: Vec<_> = self.passes.iter().filter_map(|p| p.4.capture.as_ref()).filter_map(|c| c.lock().ok().map(|l| l.recording_stats())).flatten().collect();
        done & scancraft_driver::recording::wait_finished(&stats, deadline.saturating_duration_since(std::time::Instant::now()))
    }

    /// Writes the project, named `name`, into `dir` ([`project::save_keeping`]). `raw_renames`
    /// are the free names raw recordings took while staging (rule 8): the pass fields and capture
    /// records are pointed at them before anything is written. Returns a note when a late capture
    /// record could not be written or kept files were not at `previous` to copy (the project
    /// itself is complete).
    ///
    /// The capture records are shared with the running app, so a free name must not stay in the
    /// live record when the save fails and its copy is removed again (finding 6, question E):
    /// what the renames touch is snapshotted here and put back on any error. No recorder runs
    /// while a save writes (a save waits for them first), so nothing else changes these fields
    /// in between.
    pub(crate) fn write(self, name: String, dir: &std::path::Path, previous: Option<&std::path::Path>, raw_renames: &[RawRename]) -> Result<Option<String>, String> {
        // Only the records a free name points at are mutated ([`apply_raw_renames`]); snapshotting
        // any other record would lock it before the save reaches its pass — a running pass's
        // record stays locked by its worker until the save has staged the earlier passes.
        let snapshot: Vec<(crate::capture::SharedCapture, scancraft_io::capture::CaptureRecord)> = self
            .passes
            .iter()
            .filter(|p| raw_renames.iter().any(|r| r.pass == p.0))
            .filter_map(|p| p.4.capture.clone())
            .filter_map(|c| c.lock().ok().map(|l| (c.clone(), l.record.clone())))
            .collect();
        let result = self.write_inner(name, dir, previous, raw_renames);
        if result.is_err() {
            for (capture, record) in snapshot {
                if let Ok(mut log) = capture.lock() {
                    log.record.raw_main = record.raw_main;
                    log.record.raw_rgb = record.raw_rgb;
                    for (segment, before) in log.record.captures.iter_mut().zip(record.captures) {
                        segment.raw_file = before.raw_file;
                        segment.raw_rgb_file = before.raw_rgb_file;
                    }
                }
            }
        }
        result
    }

    /// The write itself, after [`SaveInput::write`] has snapshotted the shared capture records.
    fn write_inner(mut self, name: String, dir: &std::path::Path, previous: Option<&std::path::Path>, raw_renames: &[RawRename]) -> Result<Option<String>, String> {
        apply_raw_renames(&mut self, raw_renames);
        let unread = std::mem::take(&mut self.unread);
        // A worker that outlasted the wait writes its pass's capture files too, maybe before this
        // save puts its own in place: those are then written again as they are now.
        let running = |id: u32| self.scan_workers.running(id) > 0;
        let late: Vec<_> = self.passes.iter().filter(|p| running(p.0)).filter_map(|p| Some((p.0, p.4.capture.clone()?))).collect();
        let SaveInput { passes, reference, next_pass_id, merged, merged_table_cut, mesh, settings, notes, .. } = self;
        // The project without its keyframes and results: a save copies the keyframes out of each
        // pass's tracker one pass at a time, while that pass's files are written (never all
        // passes at once), and writes the shared merged model and mesh without copying them.
        let mut stored = Vec::with_capacity(passes.len());
        let mut trackers: Vec<(u32, SharedTracker)> = Vec::with_capacity(passes.len());
        for (id, pass_name, frames, visible, mut meta, tracker, surface, edit, rgb_keyframes, mask, markers) in passes {
            if let Ok(t) = tracker.lock() {
                meta.world_start_keyframe_id = meta.world_start_keyframe_id.max(t.world_start_keyframe_id());
            }
            trackers.push((id, tracker));
            stored.push(StoredPass { id, name: pass_name, frames, visible, meta, keyframes: Vec::new(), surface, edit, rgb_keyframes, mask, markers, places: Vec::new() });
        }
        let project = StoredProject { name, reference, next_pass_id, passes: stored, merged: None, merged_table_cut, cleaned: None, mesh: None, settings, notes };
        let mut keyframes_of = |id: u32| -> Result<project::TrackerFrames, String> {
            let tracker = trackers.iter().find(|(i, _)| *i == id).map(|(_, t)| t).ok_or_else(|| format!("pass {id} has no tracker"))?;
            let t = tracker.lock().map_err(|_| "A pass's tracker is unavailable".to_string())?;
            Ok(project::tracker_frames(&t))
        };
        let (not_brought, notices) = project::save_keeping_with(
            dir,
            &project,
            previous,
            &unread,
            &mut keyframes_of,
            merged.as_ref().map(|(cloud, from)| (cloud.as_ref(), from.as_slice())),
            mesh.as_deref(),
        )?;
        // The project is complete on disk now. What the settle of an earlier interrupted save
        // says, and kept files that were not at the old place to copy, are notes, not a failed
        // save: the message says them.
        let mut note: Option<String> = None;
        for n in notices {
            note = join_notice(note, Some(n));
        }
        if !not_brought.is_empty() {
            let old = previous.map(|p| p.display().to_string()).unwrap_or_default();
            let msg = format!(" · not copied from {old} (not there; they stay there): {}", not_brought.join(", "));
            note = Some(msg);
        }
        // A late capture record that cannot be written is a note too: the pass's earlier record
        // is there, and the next save writes it again.
        for (id, capture) in late {
            let result = capture.lock().map_err(|_| "a capture record is unavailable".to_string()).and_then(|mut log| crate::capture::write(dir, id, &mut log));
            if let Err(e) = result {
                log::warn!("the capture record of pass {id} was not updated on the save to {}: {e}", dir.display());
                let pass_name = format!("Scan {id}");
                let msg = format!(" · the capture record of {pass_name} is not up to date ({e}): save again");
                note = Some(note.map_or(msg.clone(), |n: String| format!("{n}{msg}")));
            }
        }
        Ok(note)
    }
}

/// How long a save waits for raw recordings that are still being written out.
const RECORDING_FLUSH: std::time::Duration = std::time::Duration::from_secs(30);

/// A save whose recorder is still active stops before recovery, copies or moves: copying the
/// current EOF and unlinking the source could lose the tail that the open writer appends later.
fn require_recordings_final(finished: bool) -> Result<(), String> {
    if finished {
        Ok(())
    } else {
        Err("the capture files are still being written; nothing was saved or moved — save again when the capture has stopped".into())
    }
}

/// Whether two files have exactly the same bytes, compared in small chunks. A length alone does
/// not prove that a staged recording was already moved: a stale destination of the same size must
/// never cause the source to be deleted.
fn same_file_bytes(a: &std::path::Path, b: &std::path::Path) -> std::io::Result<bool> {
    use std::io::Read;
    let mut a = std::fs::File::open(a)?;
    let mut b = std::fs::File::open(b)?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        let (am, bm) = (a.metadata()?, b.metadata()?);
        if am.dev() == bm.dev() && am.ino() == bm.ino() {
            return Ok(true);
        }
    }
    let mut ab = [0u8; 64 * 1024];
    let mut bb = [0u8; 64 * 1024];
    loop {
        let na = a.read(&mut ab)?;
        let nb = b.read(&mut bb)?;
        if na != nb || ab[..na] != bb[..nb] {
            return Ok(false);
        }
        if na == 0 {
            return Ok(true);
        }
    }
}

// Tests: raw recordings of this thread go to another drive (no hard link) that is full.
#[cfg(test)]
std::thread_local! {
    static FULL_ON_RAW_COPY: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// The hard link of a staged recording; fails on another drive.
fn hard_link_raw(src: &std::path::Path, dest: &std::path::Path) -> std::io::Result<()> {
    #[cfg(test)]
    if FULL_ON_RAW_COPY.with(std::cell::Cell::get) {
        return Err(std::io::Error::new(std::io::ErrorKind::Unsupported, "another drive (test)"));
    }
    std::fs::hard_link(src, dest)
}

/// Copies one recording through a unique, create-new partial file and puts it in place (without
/// replacing a destination, or over it when `replace` — the same recording with more data, rule
/// 8). A copy that did not finish removes its partial again (the source stays in staging until
/// the whole save has succeeded, so the partial is never the only copy — a full drive must not
/// stay full of them, F6); a name that is already there is never truncated or removed.
fn copy_raw_file(src: &std::path::Path, dest: &std::path::Path, replace: bool) -> std::io::Result<()> {
    static NEXT_PARTIAL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let token = scancraft_io::lock::Owner::this_process().token;
    let serial = NEXT_PARTIAL.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let partial = dest.with_extension(format!("bin.partial-{token}-{serial}.tmp"));
    let mut created = false;
    let result = (|| -> std::io::Result<()> {
        let mut input = std::fs::File::open(src)?;
        let mut output = std::fs::OpenOptions::new().write(true).create_new(true).open(&partial)?;
        created = true;
        #[cfg(test)]
        if FULL_ON_RAW_COPY.with(std::cell::Cell::get) {
            return Err(std::io::Error::new(std::io::ErrorKind::StorageFull, "No space left on device (test)"));
        }
        std::io::copy(&mut input, &mut output)?;
        output.sync_all()?;
        drop(output);
        if replace {
            scancraft_io::fsutil::rename_replace(&partial, dest)
        } else {
            scancraft_io::fsutil::rename_noreplace(&partial, dest)
        }
    })();
    if result.is_err() && created {
        let _ = std::fs::remove_file(&partial);
    }
    result
}

/// Whether the shorter of two files is the byte-for-byte start of the longer: the same
/// recording, one continued after the other was copied (rule 8). Equal lengths are not a prefix
/// relation (that is `same_file_bytes`'s job). Compared in chunks, never whole files in memory.
fn one_is_start_of_the_other(a: &std::path::Path, b: &std::path::Path) -> std::io::Result<bool> {
    use std::io::Read;
    let (la, lb) = (a.metadata()?.len(), b.metadata()?.len());
    if la == lb {
        return Ok(false);
    }
    let (short, long, mut left) = if la < lb { (a, b, la) } else { (b, a, lb) };
    let mut fs = std::fs::File::open(short)?;
    let mut fl = std::fs::File::open(long)?;
    let mut buf_s = vec![0u8; 64 * 1024];
    let mut buf_l = vec![0u8; 64 * 1024];
    while left > 0 {
        let chunk = left.min(buf_s.len() as u64) as usize;
        fs.read_exact(&mut buf_s[..chunk])?;
        fl.read_exact(&mut buf_l[..chunk])?;
        if buf_s[..chunk] != buf_l[..chunk] {
            return Ok(false);
        }
        left -= chunk as u64;
    }
    Ok(true)
}

/// A free name beside `dest` for a recording whose destination holds other content (rule 8):
/// `raw.bin` becomes `raw-2.bin`, `raw-3.bin`, … (the `raw-<n>.bin` family a continued session
/// uses), never an existing file with other content. A sibling that already holds the source's
/// bytes (a previous save attempt's copy) is reused, so a retried save is idempotent; the bool
/// says whether the file is already there.
fn free_raw_name(dest: &std::path::Path, src: &std::path::Path) -> std::io::Result<(std::path::PathBuf, bool)> {
    let stem = dest.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
    let ext = dest.extension().map(|e| e.to_string_lossy().into_owned()).unwrap_or_default();
    let size = src.metadata()?.len();
    for n in 2..1000u32 {
        let name = if ext.is_empty() { format!("{stem}-{n}") } else { format!("{stem}-{n}.{ext}") };
        let candidate = dest.with_file_name(name);
        match std::fs::symlink_metadata(&candidate) {
            Ok(m) if m.is_file() && m.len() == size && same_file_bytes(src, &candidate)? => return Ok((candidate, true)),
            Ok(_) => continue,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok((candidate, false)),
            Err(e) => return Err(e),
        }
    }
    Err(std::io::Error::new(std::io::ErrorKind::AlreadyExists, format!("no free name beside {}", dest.display())))
}

/// One raw recording that had to take a free name (rule 8): in pass `pass`, the file the save
/// staged as `from_name` lies as `to_name`, and the capture record points at the new name.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct RawRename {
    pub(crate) pass: u32,
    pub(crate) from_name: String,
    pub(crate) to_name: String,
}

/// What staging the raw recordings did: how many are in place, which took a free name, and which
/// destinations this attempt created (hard link or copy) — removed again when the save fails
/// (finding 6: a failed first save must not leave recordings in the target; the originals stay in
/// staging). A destination that already held the same recording (judged by rule 8) is not created
/// and never removed.
#[derive(Debug, Default)]
pub(crate) struct RawStaged {
    staged: usize,
    renames: Vec<RawRename>,
    created: Vec<std::path::PathBuf>,
}

impl RawStaged {
    /// Removes every destination this attempt created (best effort; the originals are still in
    /// staging). Logs what could not be removed.
    fn remove_created(&self) {
        for path in &self.created {
            if let Err(e) = std::fs::remove_file(path) {
                if e.kind() != std::io::ErrorKind::NotFound {
                    log::warn!("the staged raw recording {} could not be removed again: {e}", path.display());
                }
            }
        }
    }
}

/// Judges an existing destination by rule 8 (F7) — the one judging path for both the first look
/// and a destination that appeared during the hard link: the same bytes are already there; one
/// file the byte-for-byte start of the other is the same recording and the longer one stays (the
/// longer source replaces the shorter destination atomically through a partial file); other
/// content gives the new recording a free name, copied there and recorded in `out.renames`.
/// `Err` when the destination is not a regular file.
fn judge_raw_dest(src: &std::path::Path, dest: &std::path::Path, m: &std::fs::Metadata, size: u64, fname: &str, pass_id: Option<u32>, out: &mut RawStaged) -> std::io::Result<()> {
    if !m.is_file() {
        return Err(std::io::Error::new(std::io::ErrorKind::AlreadyExists, format!("{} exists and is not a file", dest.display())));
    }
    if m.len() == size && same_file_bytes(src, dest)? {
        return Ok(());
    }
    if one_is_start_of_the_other(src, dest)? {
        if size < m.len() {
            // The project copy holds this recording and more (the pass continued after the
            // copy): the longer one stays, the finish phase removes the source once its writer
            // has ended.
            return Ok(());
        }
        // The source holds the recording and more: it replaces the shorter copy, atomically
        // through a partial file, never truncated in place.
        copy_raw_file(src, dest, true)?;
        return Ok(());
    }
    // Other content: the new recording takes a free name (rule 8).
    let (free, already) = free_raw_name(dest, src)?;
    if !already {
        copy_raw_file(src, &free, false)?;
        out.created.push(free.clone());
    }
    if let Some(id) = pass_id {
        out.renames.push(RawRename { pass: id, from_name: fname.to_string(), to_name: free.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default() });
    }
    Ok(())
}

/// The source of a raw move: a regular file, not a link, and not one this process is still writing.
fn raw_source(src: &std::path::Path) -> std::io::Result<std::fs::Metadata> {
    let meta = std::fs::symlink_metadata(src)?;
    if !meta.is_file() {
        return Err(std::io::Error::new(std::io::ErrorKind::InvalidInput, format!("{} is not a regular file", src.display())));
    }
    if scancraft_driver::recording::recording_is_active(src) {
        return Err(std::io::Error::new(std::io::ErrorKind::WouldBlock, format!("{} is still being written", src.display())));
    }
    Ok(meta)
}

/// First phase of moving staged recordings into `to`: hard-link each source beside its destination
/// when the drive allows it, else copy it through a partial file. The source stays in staging until
/// [`finish_raw_move`] after the whole project save has succeeded, so a failed Save As still has
/// every original. An existing destination is never a reason to refuse the save (rule 8, F7): the
/// same bytes are already there; one file the byte-for-byte start of the other is the same
/// recording and the longer one stays (the longer source replaces the shorter destination
/// atomically); other content gives the new recording a free name, which the capture record is
/// pointed at ([`apply_raw_renames`]). Every file is tried; the first error is returned after all,
/// and what this attempt created is removed again before the error is returned (finding 6: a
/// failed save leaves no recordings behind; the originals stay in staging). On success the
/// returned value lists what was created, so the caller can remove it again when the project
/// write itself fails.
fn stage_raw_files(from: &std::path::Path, to: &std::path::Path) -> std::io::Result<RawStaged> {
    let mut out = RawStaged::default();
    let mut failed: Option<std::io::Error> = None;
    for (src, _) in crate::app::try_raw_files_in(from)? {
        let (Some(pass), Some(fname)) = (src.parent().and_then(|p| p.file_name()), src.file_name()) else { continue };
        let fname = fname.to_string_lossy().into_owned();
        let pass_id = pass.to_string_lossy().strip_prefix("pass-").and_then(|n| n.parse::<u32>().ok());
        let dest = to.join(pass).join(&fname);
        let result = (|| -> std::io::Result<()> {
            let size = raw_source(&src)?.len();
            match std::fs::symlink_metadata(&dest) {
                Ok(m) => return judge_raw_dest(&src, &dest, &m, size, &fname, pass_id, &mut out),
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => return Err(e),
            }
            std::fs::create_dir_all(dest.parent().unwrap_or(to))?;
            match hard_link_raw(&src, &dest) {
                Ok(()) => {
                    out.created.push(dest.clone());
                    return Ok(());
                }
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
                    // A destination appeared after the check above: judge it by the same rules.
                    let m = std::fs::symlink_metadata(&dest)?;
                    return judge_raw_dest(&src, &dest, &m, size, &fname, pass_id, &mut out);
                }
                Err(_) => {}
            }
            copy_raw_file(&src, &dest, false)?;
            out.created.push(dest.clone());
            Ok(())
        })();
        match result {
            Ok(_) => out.staged += 1,
            Err(e) => {
                log::warn!("raw recording {} not staged in {}: {e}", src.display(), dest.display());
                failed.get_or_insert(e);
            }
        }
    }
    match failed {
        Some(e) => {
            // Finding 6: a failed save leaves nothing of this attempt behind; the originals
            // stay in staging.
            out.remove_created();
            Err(e)
        }
        None => Ok(out),
    }
}

/// Last phase of the raw move, after the project save succeeded: every destination must still hold
/// the source's bytes — exactly, or more of the same recording (the destination grew after the
/// copy; the source is its byte-for-byte start, so removing it loses nothing, rule 8). Sources
/// that took a free name are found under their new name (`renames`). The driver removes the source
/// only if its recorder has finished; an active or changed file stays in staging and the next save
/// tries again.
fn finish_raw_move(from: &std::path::Path, to: &std::path::Path, renames: &[RawRename]) -> std::io::Result<usize> {
    let mut moved = 0;
    let mut failed: Option<std::io::Error> = None;
    for (src, _) in crate::app::try_raw_files_in(from)? {
        let (Some(pass), Some(fname)) = (src.parent().and_then(|p| p.file_name()), src.file_name()) else { continue };
        let fname = fname.to_string_lossy().into_owned();
        let renamed = renames.iter().find(|r| {
            Some(r.pass) == pass.to_string_lossy().strip_prefix("pass-").and_then(|n| n.parse::<u32>().ok()) && r.from_name == fname
        });
        let dest = match renamed {
            Some(r) => to.join(pass).join(&r.to_name),
            None => to.join(pass).join(&fname),
        };
        let result = (|| -> std::io::Result<()> {
            let size = raw_source(&src)?.len();
            let meta = std::fs::symlink_metadata(&dest)?;
            let exact = meta.is_file() && meta.len() == size && same_file_bytes(&src, &dest)?;
            let contains = !exact && meta.is_file() && meta.len() > size && one_is_start_of_the_other(&src, &dest)?;
            if !exact && !contains {
                return Err(std::io::Error::new(std::io::ErrorKind::AlreadyExists, format!("{} no longer has the staged bytes", dest.display())));
            }
            if !scancraft_driver::recording::remove_recording_if_finished(&src)? {
                return Err(std::io::Error::new(std::io::ErrorKind::WouldBlock, format!("{} is still being written", src.display())));
            }
            Ok(())
        })();
        match result {
            Ok(()) => moved += 1,
            Err(e) => {
                log::warn!("raw recording {} not finished in {}: {e}", src.display(), dest.display());
                failed.get_or_insert(e);
            }
        }
    }
    match failed {
        Some(e) => Err(e),
        None => Ok(moved),
    }
}

/// A complete raw move for focused tests. The app splits these two phases around its project write.
#[cfg(test)]
fn move_raw_files(from: &std::path::Path, to: &std::path::Path) -> std::io::Result<usize> {
    let staged = stage_raw_files(from, to)?;
    finish_raw_move(from, to, &staged.renames)
}

/// Points the save at the free names raw recordings took (rule 8): the pass's `raw_recording`
/// field and its capture record name the file the save actually wrote, so the project file and
/// capture.json (both written by the save itself) point at it.
fn apply_raw_renames(input: &mut SaveInput, renames: &[RawRename]) {
    for r in renames {
        for p in &mut input.passes {
            if p.0 == r.pass {
                apply_raw_rename_to_meta(&mut p.4, r);
            }
        }
    }
}

/// Points one pass's fields at the free name its recording took (rule 8). Also the per-session
/// files of a continued pass (question E: they were skipped before), and the shared live capture
/// record — which [`SaveInput::write`] puts back when the save fails.
pub(crate) fn apply_raw_rename_to_meta(meta: &mut project::PassMeta, r: &RawRename) {
    let old_rel = format!("{}/{}", scancraft_io::project::pass_dir(r.pass), r.from_name);
    if meta.raw_recording.as_deref() == Some(old_rel.as_str()) {
        meta.raw_recording = Some(format!("{}/{}", scancraft_io::project::pass_dir(r.pass), r.to_name));
    }
    if let Some(capture) = &meta.capture {
        if let Ok(mut log) = capture.lock() {
            if log.record.raw_main.as_deref() == Some(r.from_name.as_str()) {
                log.record.raw_main = Some(r.to_name.clone());
            }
            if log.record.raw_rgb.as_deref() == Some(r.from_name.as_str()) {
                log.record.raw_rgb = Some(r.to_name.clone());
            }
            for segment in &mut log.record.captures {
                if segment.raw_file.as_deref() == Some(r.from_name.as_str()) {
                    segment.raw_file = Some(r.to_name.clone());
                }
                if segment.raw_rgb_file.as_deref() == Some(r.from_name.as_str()) {
                    segment.raw_rgb_file = Some(r.to_name.clone());
                }
            }
        }
    }
}

/// Stages every retained raw recording before the project file is written. Unlike the finish
/// phase after a successful save, an error here aborts the save: publishing without a scan's raw
/// recording would leave a persistent mixed project. Returns what the staging did, including the
/// free names recordings took (rule 8), which [`apply_raw_renames`] points the save at before the
/// project is written; on a failed project write the caller removes what this attempt created
/// ([`RawStaged::remove_created`], finding 6).
fn require_raw_staged(staging: Option<&std::path::Path>, to: &std::path::Path, into_working_folder: bool) -> Result<RawStaged, String> {
    let Some(staging) = staging else { return Ok(RawStaged::default()) };
    stage_raw_files(staging, to).map_err(|e| {
        let text = format!("the raw recordings in {} could not be staged in {} ({e}); nothing was published — the originals stay in staging", staging.display(), to.display());
        with_full_drive(text, e.kind(), to, into_working_folder)
    })
}

/// `text`, the error of copying files into `to` before the project is saved, with what a full
/// drive means added when `kind` says that was the cause (save-core-2). Another place for the
/// project helps only when the copy went to the project itself, not to a working folder.
fn with_full_drive(text: String, kind: std::io::ErrorKind, to: &std::path::Path, into_working_folder: bool) -> String {
    use scancraft_io::fsutil::{format_bytes, free_space};
    if kind != std::io::ErrorKind::StorageFull {
        return text;
    }
    let free = free_space(to).map_or_else(|_| "its free room could not be read".to_string(), |f| format!("{} is free there now", format_bytes(f)));
    let elsewhere = if into_working_folder { "" } else { " or use Save As… on another drive" };
    format!("{text}. The drive is full: these files are copied into {} before the project is saved, and {free}. Free some room on that drive{elsewhere}.", to.display())
}

/// The text of a failed copy of pass folders or recordings into `to` that stops the save.
fn copy_failed(e: &scancraft_io::IoError, to: &std::path::Path, into_working_folder: bool) -> String {
    let kind = match e {
        scancraft_io::IoError::Io(e) => e.kind(),
        _ => std::io::ErrorKind::Other,
    };
    with_full_drive(e.to_string(), kind, to, into_working_folder)
}

/// What a save says about moving the staged raw recordings: nothing when they moved, else why
/// they stayed where they were (nothing is lost: they are moved on the next save).
fn staging_note(staging: &std::path::Path, moved: std::io::Result<usize>) -> Option<String> {
    match moved {
        Ok(_) => None,
        Err(e) => {
            log::warn!("raw recordings in {} were not moved into the project: {e}", staging.display());
            Some(format!(" · the raw recordings stay in {} ({e}); the next save tries again", staging.display()))
        }
    }
}

/// The status message of a bundle save.
fn bundle_message(passes: &str, report: &scancraft_io::bundle::BundleReport) -> String {
    let mut message = format!("Saved {passes} to {} ({})", report.path.display(), scancraft_io::fsutil::format_bytes(report.bytes));
    if !report.deleted_passes.is_empty() {
        let names: Vec<String> = report.deleted_passes.iter().map(|id| format!("Pass {id}")).collect();
        message.push_str(&format!(" · without the files of deleted scans ({})", names.join(", ")));
    }
    if !report.left_out.is_empty() {
        let items: Vec<&str> = report.left_out.iter().map(|l| l.item.label()).collect();
        message.push_str(&format!(" · left out: {}", items.join(", ")));
    }
    message
}

/// Joins two notices with the separator the open messages use.
fn join_notice(a: Option<String>, b: Option<String>) -> Option<String> {
    match (a, b) {
        (Some(a), Some(b)) => Some(format!("{a} · {b}")),
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => None,
    }
}

/// Settles the save folders of `dir` (this app holds the project's lock): finishes an interrupted
/// swap, sets every other save folder aside as `unfinished-save-<date>-<n>/`. Returns the
/// sentences to tell the user, or the one plain sentence why the open or save must not proceed
/// (a save of a program that may still be running, a swap that could not be finished, a damaged
/// file) — nothing was deleted then.
fn recover_save(dir: &std::path::Path) -> Result<Option<String>, String> {
    let settled = scancraft_io::fsutil::settle_save_folders(dir);
    for n in &settled.notices {
        log::info!("save recovery in {}: {n}", dir.display());
    }
    if let Some(refused) = settled.refused {
        // Finding D (run 5): what was settled before the refusal is not lost either.
        let notices = (!settled.notices.is_empty()).then(|| settled.notices.join(" · "));
        return Err(with_recovery(refused, &notices));
    }
    let mut message: Option<String> = None;
    for n in settled.notices {
        message = join_notice(message, Some(n));
    }
    Ok(message)
}

/// Finding A (run 5): on a failed write, what this attempt staged into the project stays when a
/// save record is still there — a later open or save finishes that swap, and the finished
/// project names those files. Only when no record survives are they removed again (finding 6: a
/// failed save leaves nothing of its own behind). A save settles older records first, so a
/// record found now is this save's own.
fn remove_staged_unless_record_kept(staged: &RawStaged, copied: &[PathBuf], root: &std::path::Path) {
    if scancraft_io::fsutil::save_record_may_exist(root) {
        log::info!("a save record is still in {}: what the failed save staged stays for the swap it may finish", root.display());
        return;
    }
    staged.remove_created();
    workdir::remove_copies(copied);
}

/// Finding D (run 5): the sentences of a settle that ran before a failed step are not lost — the
/// error carries them.
fn with_recovery(error: String, recovery: &Option<String>) -> String {
    // Point 3 (run 6): as in the library, add only what the error does not already contain — when
    // the set-aside itself fails, its sentence comes back as refusal and notice and must not be
    // repeated per layer. The recovery string may hold several sentences, joined with " · ".
    let Some(r) = recovery else { return error };
    let mut out = error;
    for part in r.split(" · ") {
        if !part.is_empty() && !out.contains(part) {
            out = format!("{out} · {part}");
        }
    }
    out
}

/// Whether a lock failure means the place is read-only (finding C, run 5): no permission, or a
/// read-only filesystem (write-protected media). Both take the read-only look, not a refusal.
pub(crate) fn lock_read_only(e: &std::io::Error) -> bool {
    matches!(e.kind(), std::io::ErrorKind::PermissionDenied | std::io::ErrorKind::ReadOnlyFilesystem)
}

/// Content of every project-owned file a read-only open can read, before and after that read.
/// Raw stream recordings are not read by `load_readable` (and can be gigabytes), and save folders
/// and set-aside ones are not project files (own_save_path excludes them); everything else is
/// hashed. This catches a same-size save even on a filesystem with coarse modification times.
fn read_only_fingerprint(dir: &std::path::Path) -> Result<Vec<(String, String)>, String> {
    let files = scancraft_io::fsutil::walk_files(dir).map_err(|e| format!("the project could not be checked while it is opened read-only: {e}"))?;
    let mut out = Vec::new();
    for file in files {
        if !scancraft_io::fsutil::own_save_path(&file.rel) {
            continue;
        }
        let in_pass = file.rel.split('/').next().is_some_and(|first| first.strip_prefix("pass-").is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit())));
        let name = std::path::Path::new(&file.rel).file_name().map(|n| n.to_string_lossy()).unwrap_or_default();
        if in_pass && scancraft_io::capture::is_raw_stream_name(&name) {
            continue;
        }
        let hash = scancraft_io::fsutil::sha256_file(&file.path).map_err(|e| format!("{} could not be checked while it is opened read-only: {e}", file.path.display()))?;
        out.push((file.rel, hash));
    }
    Ok(out)
}

/// Reads the project in `dir` and rebuilds its passes (runs in a job). The caller fills in the
/// path shown and the store.
fn read_opened(dir: &std::path::Path) -> Result<OpenedProject, String> {
    let (stored, unread) = project::load_readable(dir)?;
    let passes: Vec<LoadedPass> = {
        use rayon::prelude::*;
        // A colour pass parallelises over views internally. Avoid multiplying
        // its per-view projection buffers by the number of open passes.
        if stored.passes.iter().any(|p| !p.rgb_keyframes.is_empty()) {
            stored.passes.into_iter().map(project::rebuild).collect()
        } else {
            stored.passes.into_par_iter().map(project::rebuild).collect()
        }
    };
    let mesh = stored.mesh.map(|m| {
        let a = Mesher::analyze(&m);
        (m, a)
    });
    Ok(OpenedProject {
        path: dir.to_path_buf(),
        store: Store::None,
        recovered: false,
        read_only: false,
        notice: None,
        name: stored.name,
        next_pass_id: stored.next_pass_id,
        passes,
        merged: stored.merged,
        merged_table_cut: stored.merged_table_cut,
        cleaned: stored.cleaned,
        mesh,
        settings: stored.settings,
        notes: stored.notes,
        unread,
    })
}

/// When a leftover was last changed: the newest changed file in it, else when its bundle was last
/// saved or opened.
fn last_change(l: &workdir::Leftover) -> std::time::SystemTime {
    use std::time::{Duration, UNIX_EPOCH};
    let files = match &l.status {
        workdir::LeftoverStatus::Orphaned { changed, .. } => changed.as_slice(),
        _ => &[],
    };
    let newest = files.iter().filter_map(|f| std::fs::metadata(l.dir.join(f)).and_then(|m| m.modified()).ok()).max();
    newest.unwrap_or_else(|| UNIX_EPOCH + Duration::from_secs(l.state.as_ref().map_or(0, |s| s.saved.unwrap_or(s.opened))))
}

/// Whether two leftovers belong to the same bundle file: by the file's canonical path when it
/// exists (one bundle opened through a mapped drive and its network path, a junction or a link is
/// one bundle), else by spelling.
fn same_bundle(a: &(PathBuf, Option<PathBuf>), b: &(PathBuf, Option<PathBuf>)) -> bool {
    match (&a.1, &b.1) {
        (Some(x), Some(y)) => same_path(x, y),
        _ => same_path(&a.0, &b.0),
    }
}

/// One entry per bundle for the recovery question: of several working folders of one bundle (the
/// app ended by an installer more than once) the one with something to recover that changed last
/// represents it. Returns the entries (in the order of their first appearance) and, for each
/// represented entry, the other folders of its bundle with their status. Bundles are matched by
/// [`same_bundle`]. Folders without a readable state are never grouped.
fn group_by_bundle(list: Vec<workdir::Leftover>) -> (Vec<workdir::Leftover>, std::collections::HashMap<PathBuf, Vec<workdir::Leftover>>) {
    use scancraft_io::workdir::LeftoverStatus as S;
    let mut groups: Vec<(Option<(PathBuf, Option<PathBuf>)>, Vec<workdir::Leftover>)> = Vec::new();
    for l in list {
        let key = l.state.as_ref().map(|s| (s.bundle.clone(), std::fs::canonicalize(&s.bundle).ok()));
        let same = key.as_ref().and_then(|k| groups.iter().position(|(gk, _)| gk.as_ref().is_some_and(|gk| same_bundle(gk, k))));
        match same {
            Some(i) => groups[i].1.push(l),
            None => groups.push((key, vec![l])),
        }
    }
    let mut out = Vec::new();
    let mut more = std::collections::HashMap::new();
    for (_, mut g) in groups {
        // The best representative: recoverable first, then the newest change.
        let best = (0..g.len()).max_by_key(|&i| (matches!(g[i].status, S::Orphaned { .. }), last_change(&g[i]))).unwrap_or(0);
        let rep = g.remove(best);
        if !g.is_empty() {
            more.insert(rep.dir.clone(), g);
        }
        out.push(rep);
    }
    (out, more)
}

/// How a leftover's bundle file stands against the copy the folder was last opened or saved
/// from. Worked out once per start ([`ScanCraftApp::check_leftovers`]: the question is drawn
/// every frame, and a file check on a drive that is not connected can take seconds) and again
/// when the folder is opened.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum BundleNow {
    /// The same file (or a new bundle that was never written and still is not).
    Same,
    /// Changed by someone else since, and newer.
    Changed,
    /// A file older than the one recorded (an older copy put back): the folder may hold the
    /// only copy of the last save.
    Older,
    /// The file is gone (deleted or moved), its folder is still there: the folder may be the
    /// only copy; Open recovers it and Save writes the bundle again.
    Missing,
    /// The bundle's folder is gone (deleted, renamed or moved) on a drive that is there: the
    /// folder may be the only copy; Open opens it as a recovered copy that Save puts in a new
    /// place.
    FolderGone,
    /// The bundle's drive or network share cannot be reached (not connected): the folder may be
    /// the only copy. Open recovers it into the bundle once the drive is back, else opens it as
    /// a recovered copy that Save puts in a new place.
    Unreachable,
}

/// The root of an absolute path: the drive (`D:\`) or network share (`\\server\share\`) on
/// Windows, `/` elsewhere. `None` for a relative path.
pub(crate) fn path_root(path: &std::path::Path) -> Option<PathBuf> {
    use std::path::Component;
    let root: PathBuf = path.components().take_while(|c| matches!(c, Component::Prefix(_) | Component::RootDir)).collect();
    root.has_root().then_some(root)
}

/// How a bundle whose file cannot be read stands when its folder `parent` is not there: is its
/// drive or share there (`root_reachable`)?
fn folder_gone_or_unreachable(root_reachable: bool) -> BundleNow {
    if root_reachable {
        BundleNow::FolderGone
    } else {
        BundleNow::Unreachable
    }
}

pub(crate) fn bundle_now(s: &workdir::WorkState) -> BundleNow {
    match std::fs::metadata(&s.bundle) {
        Ok(m) => {
            let mtime = scancraft_io::fsutil::mtime_ns(&m);
            if (m.len(), mtime) == (s.bundle_size, s.bundle_mtime_ns) {
                BundleNow::Same
            } else if mtime < s.bundle_mtime_ns {
                BundleNow::Older
            } else {
                BundleNow::Changed
            }
        }
        Err(_) if (s.bundle_size, s.bundle_mtime_ns) == (0, 0) => BundleNow::Same,
        Err(_) if s.bundle.parent().is_some_and(|p| !p.is_dir()) => folder_gone_or_unreachable(path_root(&s.bundle).is_none_or(|r| r.is_dir())),
        Err(_) => BundleNow::Missing,
    }
}

/// What the recovery question says about a leftover's bundle, if anything (`short`: for the other
/// folders of a grouped entry, where the bundle-wide notes were already said).
fn bundle_note(now: Option<BundleNow>, short: bool) -> Option<&'static str> {
    match (now?, short) {
        (BundleNow::Same, _) => None,
        (BundleNow::Changed, false) => Some("the bundle was changed since, so save it under a new name"),
        (BundleNow::Changed, true) => Some("the bundle was changed since"),
        (BundleNow::Older, false) => Some("the bundle there is older than this folder: it may be the only copy of the last save"),
        (BundleNow::Older, true) => Some("the bundle there is older than this folder"),
        (BundleNow::Missing, false) => Some("the bundle file is missing: this folder may be the only copy"),
        (BundleNow::FolderGone, false) => Some("the bundle's folder is gone: this folder may be the only copy; Open it and save it in a new place"),
        (BundleNow::Unreachable, false) => Some("the bundle's drive cannot be reached: this folder may be the only copy; connect the drive before Open, or Open it and save it in a new place"),
        (BundleNow::Missing | BundleNow::FolderGone | BundleNow::Unreachable, true) => None,
    }
}

/// What a leftover holds, for the recovery question (`now`: how its bundle stood when the
/// question was put; `short`: see [`bundle_note`]).
fn leftover_what(l: &workdir::Leftover, now: Option<BundleNow>, short: bool) -> String {
    use scancraft_io::workdir::LeftoverStatus as S;
    match &l.status {
        S::Orphaned { changed, .. } => {
            let mut w = match changed.len() {
                0 => "no changed files".to_string(),
                1 => "1 changed file".to_string(),
                n => format!("{n} changed files"),
            };
            if let Some(note) = bundle_note(now, short) {
                w.push_str(if short { ", " } else { "; " });
                w.push_str(note);
            }
            w
        }
        S::Incomplete => "unpacking stopped part-way: nothing to recover".to_string(),
        S::Closing => "its removal stopped part-way: nothing to recover".to_string(),
        S::Damaged(why) => format!("cannot be read ({why}): nothing to recover"),
        S::InUse(_) => "in use".to_string(),
    }
}

/// Opens the leftover working folder `dir` as a recovered copy (its bundle's folder is gone or
/// cannot be reached, `now`): nothing is locked there, and Save asks for a new place. Refused for
/// a folder another running ScanCraft uses. A folder that holds data of an interrupted save is
/// settled first (its owner is dead — checked above — and no lock can be taken beside a gone
/// bundle): the save is finished or put back before anything is read, and such a folder is never
/// called discardable (F3).
fn recover_as_copy(dir: &std::path::Path, state: &workdir::WorkState, now: BundleNow) -> JobResult {
    use scancraft_io::lock::Liveness;
    if !state.owner.is_this_process() && state.owner.liveness() != Liveness::Dead {
        return JobResult::Failed(format!("Could not recover {}: another ScanCraft uses it", dir.display()));
    }
    let had_save_data = workdir::holds_save_data(dir);
    if had_save_data {
        match recover_save(dir) {
            Ok(_) => {}
            Err(e) => return JobResult::Failed(e),
        }
    }
    if !had_save_data && (state.closing || !state.complete) {
        return JobResult::Failed(format!("Could not recover {}: it holds no changes; discard it", dir.display()));
    }
    match read_opened(dir) {
        Ok(mut opened) => {
            if had_save_data {
                // save-core-3: the interrupted first save was settled, so the project is in the
                // folder now; the next start must offer it as orphaned work, not call it
                // incomplete and offer only to delete it.
                if let Err(e) = workdir::mark_complete(dir) {
                    log::warn!("{} could not be marked complete after its recovery: {e}", dir.display());
                }
            }
            opened.path = state.bundle.clone();
            opened.store = Store::read_only_folder(dir.to_path_buf());
            opened.recovered = true;
            opened.read_only = true;
            opened.notice = Some(match now {
                BundleNow::Unreachable => "its bundle's drive cannot be reached: Save asks for a new place".into(),
                _ => "its bundle's folder is gone: Save asks for a new place".into(),
            });
            JobResult::Opened(Box::new(opened))
        }
        Err(e) => {
            if had_save_data {
                // The interrupted save left no readable project (it was put back before anything
                // was replaced): the folder is kept, not called discardable.
                JobResult::Failed(format!("Could not recover {}: {e}; the folder is kept — check it before deleting it", dir.display()))
            } else {
                JobResult::Failed(format!("Could not recover {}: {e}", dir.display()))
            }
        }
    }
}

/// Where a recovered copy is proposed to be saved: beside its bundle when that folder is there,
/// else in `Documents/ScanCraft` under the bundle's name (a free name either way).
fn recovered_copy_place(bundle: &std::path::Path) -> PathBuf {
    let beside = bundle.parent().is_some_and(|p| p.is_dir());
    let at = if beside { bundle.to_path_buf() } else { crate::storage::documents_dir().join(bundle.file_name().unwrap_or_else(|| std::ffi::OsStr::new("Project.scancraftz"))) };
    if at.exists() || beside {
        crate::storage::free_sibling(&at)
    } else {
        at
    }
}

/// Removes a leftover working folder that holds nothing to recover.
fn discard_quietly(dir: &std::path::Path) {
    match workdir::discard(dir) {
        Ok(()) => log::info!("removed the working folder {} (nothing unsaved in it)", dir.display()),
        Err(e) => log::warn!("could not remove the working folder {}: {e}", dir.display()),
    }
}

/// A pass's surface as Make Solid and Reconstruct's marker removal take it: its object only unless
/// `whole_scene`.
pub(crate) fn solid_surfels(source: &PassSource, mask: &MaskCache, whole_scene: bool) -> Result<Vec<(Vec3, Vec3, u32)>, String> {
    let surfels = source.surfels()?;
    if whole_scene {
        return Ok(surfels);
    }
    let oriented: Vec<(Vec3, Vec3)> = surfels.iter().map(|s| (s.0, s.1)).collect();
    Ok(isolation::mask_for(mask, &oriented).keep(surfels))
}

/// A pass's listed markers that lie on `surfels` ([`markers_on_surface`]), in the project frame.
fn placed_markers(scan: u8, t: &Transform, map: &[PassMarker], surfels: &[(Vec3, Vec3, u32)]) -> Vec<scancraft_mesh::solid::markers::Marker> {
    use scancraft_mesh::solid::markers::{Marker, MarkerSource};
    let m = t.to_mat4();
    let normals = markers_on_surface(map, surfels.iter().map(|s| (s.0, s.1)));
    map.iter()
        .zip(normals)
        .enumerate()
        .filter_map(|(k, (marker, n))| {
            Some(Marker {
                id: format!("S{scan}-M{k}"),
                center: m.transform_point3(marker.centre),
                normal: (t.rotation * n?).normalize(),
                scan: Some(scan),
                source: MarkerSource::List,
                radius_mm: marker.radius_mm.unwrap_or(0.0),
                score: 0.0,
            })
        })
        .collect()
}

/// The listed markers Reconstruct removes: those of [`solid_points`], without building the
/// points. Runs in the background job.
pub fn listed_markers(input: SolidInput) -> Result<Vec<scancraft_mesh::solid::markers::Marker>, String> {
    let SolidInput::Passes { passes, whole_scene, .. } = input else { return Ok(Vec::new()) };
    let mut markers = Vec::new();
    for (scan, t, source, mask, _, map) in passes.iter().filter(|p| !p.5.is_empty()) {
        markers.extend(placed_markers(*scan, t, map, &solid_surfels(source, mask, whole_scene)?));
    }
    Ok(markers)
}

/// A pass read from a project (opened or added), shown by `layer`.
fn loaded_pass(lp: LoadedPass, layer: CloudLayer) -> ScanPass {
    let table_cut = lp.stored.meta.table_cut;
    let pitch_mm = lp.stored.meta.scan_config.accuracy.point_pitch_mm();
    let is_fixed_or_edited = lp.stored.edit.is_some() || lp.stored.surface.is_some();
    let (expected_kf_key, expected_pos_key) = if !is_fixed_or_edited {
        let kf_key = (!lp.tracker.keyframes().is_empty()).then(|| isolation::tracker_identity(&lp.tracker, table_cut.as_ref(), pitch_mm));
        let pos_key = if lp.stored.mask.as_ref().is_some_and(|m| m.kf_key.is_none()) {
            Some(isolation::surface_key(lp.tracker.fused_surfels().iter().map(|s| s.position), table_cut.as_ref()))
        } else {
            None
        };
        (kf_key, pos_key)
    } else {
        let own = lp.stored.edit.as_deref().or(lp.stored.surface.as_deref());
        let pos_key = own
            .filter(|_| lp.stored.mask.is_some())
            .map(|c| isolation::surface_key(c.points.iter().map(|p| Vec3::from(p.position)), table_cut.as_ref()));
        (None, pos_key)
    };
    let mask = isolation::cache_with_keys(lp.stored.mask, table_cut, lp.stored.meta.object_set, expected_kf_key, expected_pos_key, pitch_mm);
    ScanPass {
        id: lp.stored.id,
        name: lp.stored.name,
        layer,
        frames: lp.stored.frames,
        tracker: Arc::new(std::sync::Mutex::new(lp.tracker)),
        keyframes: lp.keyframes,
        meta: lp.stored.meta,
        tinted: None,
        mask,
        surface: lp.stored.surface,
        edit: lp.stored.edit,
        rgb_keyframes: lp.stored.rgb_keyframes,
        markers: lp.stored.markers,
    }
}

/// Display samples of a cloud for the point-pair panes.
fn sample(points: &[scancraft_core::Point3D], max: usize, colour: [u8; 3], to_frame: &Transform) -> Vec<(Vec3, Vec3, [u8; 3])> {
    let stride = (points.len() / max.max(1)).max(1);
    let m = to_frame.to_mat4();
    points.iter().step_by(stride).map(|p| (m.transform_point3(Vec3::from(p.position)), to_frame.rotation * Vec3::from(p.normal), colour)).collect()
}

/// The settings of both searches, with the thickness of the wall between the passes when the user gave it.
pub(crate) fn robust_config(wall_mm: Option<f32>) -> scancraft_align::RobustConfig {
    let mut config = scancraft_align::RobustConfig::default();
    if let Some(wall) = config.thin_wall.as_mut() {
        wall.known_mm = wall_mm;
    }
    config
}

/// The doubt over a pass Align All placed: it was placed through a pair with a rival, or a rival
/// placement is shown for it or for a pass it hangs from ([`PlacementDoubt`]). For an
/// alternative the ratio is the chosen rival's (the pass's own, or that of the pass it moved
/// along with), not the strongest ambiguity on its way to the reference.
pub(crate) fn align_all_doubt(o: &AlignAllOutcome, p: &crate::alignment::Placement) -> Option<PlacementDoubt> {
    let alternative = p.moved_from_measured();
    // A pass the user moved off its measured pose is an alternative placement whatever the
    // measured pose was doubted for: the doubt names what is shown now.
    if !alternative {
        // Another pair of scans says the pass lies elsewhere: the plainest doubt there is.
        if o.rests_on_contested(p) {
            return Some(PlacementDoubt { ratio: p.ambiguity.map(|a| a.ratio), alternative, weak_wall: o.rests_on_wall_guess(p), by_hand: false, contested: true, uncertain_pair: false });
        }
        // The pair that placed the pass was itself not sure of the pose: a guess however well the
        // union fits it. A wall guess under it stays named, so a later fit resting on this pass
        // sees it (guessed_walls).
        if o.rests_on_through_uncertain(p) {
            return Some(PlacementDoubt { ratio: None, alternative, weak_wall: o.rests_on_wall_guess(p), by_hand: false, contested: false, uncertain_pair: true });
        }
    }
    if p.ambiguity.is_none() && !alternative {
        return o.rests_on_wall_guess(p).then_some(PlacementDoubt { ratio: None, alternative: false, weak_wall: true, by_hand: false, contested: false, uncertain_pair: false });
    }
    if !alternative {
        return Some(PlacementDoubt { ratio: p.ambiguity.map(|a| a.ratio), alternative, weak_wall: false, by_hand: false, contested: false, uncertain_pair: false });
    }
    // Up the tree to the pass whose rival was chosen (bounded: the tree has no cycles, but a
    // malformed outcome must not hang the app).
    let mut at = Some(p);
    let mut ratio = None;
    for _ in 0..=o.placements.len() {
        let Some(q) = at else { break };
        if let Some(r) = q.rival.filter(|r| r.chosen) {
            ratio = Some(r.ratio);
            break;
        }
        at = q.parent.and_then(|id| o.placements.iter().find(|x| x.id == id));
    }
    Some(PlacementDoubt { ratio, alternative, weak_wall: false, by_hand: false, contested: false, uncertain_pair: false })
}

/// The doubt over the placement an Align Pass preview would accept: an alternative to the best
/// (shown > 0), or a best with a rival that fits almost as well. Point Pairs has neither, but can be a
/// guess through a wall like the others. A pass placed by hand that no fit confirmed has a doubt of its own.
pub(crate) fn preview_doubt(preview: &AlignPreview) -> Option<PlacementDoubt> {
    if preview.method == AlignMethod::PointPairs {
        return wall_doubt(preview);
    }
    if preview.shown > 0 {
        let ratio = preview.placements.get(preview.shown).map(|o| o.score_ratio);
        return Some(PlacementDoubt { ratio, alternative: true, weak_wall: false, by_hand: false, contested: false, uncertain_pair: false });
    }
    let contradicted = preview.check.is_some_and(|c| c.reverse.contradicted());
    if let Some(HandResult::Fitted { doubt: Some(d) }) = preview.hand.filter(|_| !contradicted) {
        return Some(d);
    }
    if let Some(a) = preview.check.and_then(|c| c.ambiguity) {
        return Some(PlacementDoubt { ratio: Some(a.ratio), alternative: false, weak_wall: false, by_hand: false, contested: false, uncertain_pair: false });
    }
    let by_hand = match preview.hand {
        Some(HandResult::Placed) => true,
        // Accept keeps the quality seen from this pass only: without the doubt it could read Good.
        Some(HandResult::Fitted { .. }) => contradicted,
        _ => false,
    };
    if by_hand {
        return Some(PlacementDoubt { ratio: None, alternative: false, weak_wall: false, by_hand: true, contested: false, uncertain_pair: false });
    }
    if matches!(preview.hand, Some(HandResult::Wall { weak: true, .. })) {
        return Some(PlacementDoubt { ratio: None, alternative: false, weak_wall: true, by_hand: false, contested: false, uncertain_pair: false });
    }
    wall_doubt(preview)
}

/// Found through a wall on weak evidence (few thicknesses found it, little of the passes is paired, or
/// the fit is not Good), or the scans leave its thickness open or do not fit the one the user gave, or
/// nothing holds the pass but one that is such a guess: a guess, though no other placement fits as well.
fn wall_doubt(preview: &AlignPreview) -> Option<PlacementDoubt> {
    let check = preview.check?;
    let own = check.through_wall.is_some_and(|w| !w.settled() || alignment::checked_verdict(&preview.alignment.quality, Some(&check)) != scancraft_align::Verdict::Good);
    (own || check.on_guess).then_some(PlacementDoubt { ratio: None, alternative: false, weak_wall: true, by_hand: false, contested: false, uncertain_pair: false })
}

fn fitted_camera(points: &[(Vec3, Vec3, [u8; 3])]) -> Camera {
    let mut camera = Camera::default();
    let mut b = scancraft_core::BoundingBox::default();
    for (p, _, _) in points {
        b.extend(*p);
    }
    camera.set_view_preset(CameraPreset::Isometric);
    if !b.is_empty() {
        camera.fit_bounding_box(&b);
    }
    camera
}

impl ScanCraftApp {
    pub fn pass_colour(&self, id: u32) -> [u8; 3] {
        if self.passes.iter().any(|p| p.id == id && p.meta.alignment == AlignState::Reference) {
            return PASS_COLOURS[0];
        }
        let k = self.passes.iter().filter(|p| p.meta.alignment != AlignState::Reference).position(|p| p.id == id).unwrap_or(0);
        PASS_COLOURS[1 + k % (PASS_COLOURS.len() - 1)]
    }

    /// Unsaved changes since the project was last saved or opened. Raw recordings in a staging
    /// folder (a project never saved, or a save that could not move them) and those a bundle
    /// left out count too: closing the tab would delete them.
    pub fn dirty(&self) -> bool {
        ((self.has_geometry() || !self.passes.is_empty()) && self.next_generation != self.project.saved_generation) || self.project.staging.is_some() || self.project.raw_not_in_bundle
    }

    pub fn reference_pass(&self) -> Option<u32> {
        self.passes.iter().find(|p| p.meta.alignment == AlignState::Reference).map(|p| p.id)
    }

    /// The pass the Align commands act on: the selected one if it is not the reference, else the
    /// first unaligned pass.
    pub fn align_target(&self) -> Option<u32> {
        let selected = match self.selection {
            Some(Node::Pass(id)) | Some(Node::Frame(id, _)) => Some(id),
            _ => None,
        };
        selected
            .filter(|id| self.passes.iter().any(|p| p.id == *id && p.meta.alignment != AlignState::Reference))
            .or_else(|| self.passes.iter().find(|p| p.meta.alignment == AlignState::Unaligned).map(|p| p.id))
    }

    /// Why the pass cannot be aligned now.
    pub fn align_blocked(&self, id: Option<u32>) -> Option<&'static str> {
        if self.busy.is_some() {
            return Some("Another operation is running");
        }
        if self.capture != super::Capture::Idle {
            return Some("Stop the capture first");
        }
        if let Some(why) = self.result_first() {
            return Some(why);
        }
        let Some(id) = id else { return Some("Every pass is aligned") };
        let Some(p) = self.passes.iter().find(|p| p.id == id) else { return Some("Select a pass") };
        if p.meta.alignment == AlignState::Reference {
            return Some("This pass is the reference: select another pass");
        }
        if p.layer.len() < 200 {
            return Some("The pass has too few points");
        }
        if placed(self, Some(id)).is_empty() {
            return Some("There is nothing to align to yet: no other pass is in the project frame");
        }
        None
    }

    pub fn pairs_blocked(&self, id: u32) -> Option<&'static str> {
        self.align_blocked(Some(id))
    }

    // ------------------------------------------------------------------ placing passes

    /// Moves a pass to a new project <- pass transform (its layer follows).
    pub(super) fn place_pass(&mut self, id: u32, transform: Transform, alignment: AlignState) {
        let g = self.generation();
        // An open Plane Cut was placed on the passes where they were.
        self.close_plane_cut();
        let Some(p) = self.passes.iter_mut().find(|p| p.id == id) else { return };
        let delta = scancraft_align::compose(&transform, &p.meta.transform.inverse());
        let visible = p.layer.visible;
        p.layer = if p.layer.pending_colour.is_some() {
            // Moving a pass replaces its layer. Reissue pending colour in the new
            // placement so a fast alignment cannot strand it in grey.
            let own = project::place(p.layer.cloud.points.clone(), &p.meta.transform.inverse());
            CloudLayer::from_capture(own, &p.rgb_keyframes, transform, g)
        } else {
            CloudLayer::new(PointCloud::from_points(project::place(p.layer.cloud.points.clone(), &delta)), g)
        };
        p.layer.visible = visible;
        p.meta.transform = transform;
        p.meta.alignment = alignment;
        p.tinted = None;
    }

    /// The warnings a placement carries that `rebase_project` moves to the old reference or drops:
    /// bare nouns, so a status line can say "the weak hold moves to Scan 1" or "the new frame rests
    /// on its weak hold". A quality's numbers are not a warning; its marks (weak, faces) are.
    pub(super) fn warning_items(a: AlignState) -> Vec<&'static str> {
        let mut items = Vec::new();
        if a.doubt().is_some() {
            items.push("placement warning");
        }
        if a.check().is_some() {
            items.push("direction check");
        }
        if a.wall().is_some() {
            items.push("wall");
        }
        if let Some(q) = a.quality() {
            if q.weak {
                items.push("weak hold");
            }
            if q.faces.is_some() {
                items.push("faces warning");
            }
        }
        items
    }

    /// Join warning names for a status line: "a", "a and b", "a, b and c".
    pub(super) fn join_words(items: &[&str]) -> String {
        match items.len() {
            0 => String::new(),
            1 => items[0].to_string(),
            2 => format!("{} and {}", items[0], items[1]),
            _ => format!("{} and {}", items[..items.len() - 1].join(", "), items[items.len() - 1]),
        }
    }

    /// Makes pass `id` the reference without moving anything. The project frame stays where it
    /// is: an orientation from Auto Orient or Datums is kept, and the merged model and mesh still
    /// fit. (It used to rebuild the frame around the new reference at the origin, which silently
    /// undid any orientation.) Align All and refinement hold the reference at its current pose,
    /// so it does not need to sit at the origin.
    ///
    /// Returns what the new reference's placement carried that found no old reference to move to
    /// (the old reference was deleted, or there was none): the caller says the new frame rests on
    /// it, because a shown warning must not vanish silently.
    pub(super) fn rebase_project(&mut self, id: u32) -> Vec<&'static str> {
        // The new reference's own placement fields have no meaning in the frame it defines, but
        // the doubt, the direction check, the wall and the quality's marks belong to the relation:
        // they move to the old reference, which is now the pass placed through that relation (the
        // two faces of a wall swap sides). Nothing moves geometrically.
        let moved = self.passes.iter().find(|p| p.id == id).and_then(|p| {
            let a = p.meta.alignment;
            let AlignState::Aligned { quality, doubt, check, wall, .. } = a else { return None };
            let items = Self::warning_items(a);
            if items.is_empty() {
                None
            } else {
                Some((items, quality, doubt, check, wall))
            }
        });
        let (items, quality, doubt, check, wall) = moved.unwrap_or_default();
        let mut received = false;
        for p in &mut self.passes {
            if p.id == id {
                p.meta.alignment = AlignState::Reference;
            } else if p.meta.alignment == AlignState::Reference {
                received = true;
                // A quality that carries a never-Good mark moves whole, like the check does: the
                // marks live in the quality and nowhere else, and the save file keeps them only
                // inside one.
                let quality = quality.filter(|q| q.weak || q.faces.is_some());
                let wall = wall.map(|w| scancraft_align::ThroughWall { fraction: w.reverse_fraction, reverse_fraction: w.fraction, ..w });
                p.meta.alignment = AlignState::Aligned { method: AlignMethod::Auto, quality, doubt, check, wall };
            }
        }
        // Only a label changed: the project counts as edited (saving records the reference).
        let _ = self.generation();
        if received {
            Vec::new()
        } else {
            items
        }
    }

    pub fn set_reference(&mut self, id: u32) {
        if !self.can_edit() || !self.passes.iter().any(|p| p.id == id && p.meta.alignment.is_placed()) {
            return;
        }
        let name = self.pass_name(id);
        self.record(self.snapshot(&format!("Make {name} the Reference")));
        self.clear_previews();
        // What the new reference's placement carried moves to the old reference (rebase_project).
        let items = self.passes.iter().find(|p| p.id == id).map(|p| Self::warning_items(p.meta.alignment)).unwrap_or_default();
        let old = self.reference_pass().filter(|r| *r != id).map(|r| self.pass_name(r));
        let dropped = self.rebase_project(id);
        match (items.is_empty(), old, dropped.is_empty()) {
            (_, _, false) => {
                // No old reference is left to carry them to: the new frame rests on them instead.
                self.say(Tone::Warning, format!("{name} is the reference; nothing moved · the new frame rests on its {}", Self::join_words(&dropped)))
            }
            (false, Some(old), true) => {
                let verb = if items.len() == 1 { "moves" } else { "move" };
                self.say(Tone::Warning, format!("{name} is the reference; nothing moved · the {} {verb} to {old}", Self::join_words(&items)))
            }
            _ => self.say(Tone::Normal, format!("{name} is the reference; nothing moved")),
        }
    }

    /// Back to its own frame (e.g. a wrong alignment).
    pub fn reset_alignment(&mut self, id: u32) {
        if !self.can_edit() || !self.passes.iter().any(|p| p.id == id && matches!(p.meta.alignment, AlignState::Aligned { .. })) {
            return;
        }
        let name = self.pass_name(id);
        self.record(self.snapshot(&format!("Reset Alignment of {name}")));
        self.clear_previews();
        self.place_pass(id, Transform::default(), AlignState::Unaligned);
        self.invalidate_results(&format!("{name} was moved"), true);
        self.say(Tone::Normal, format!("{name} is back in its own frame"));
    }

    /// The project <- pass transform `pass` is drawn at right now: the candidate an Align Pass,
    /// Align All or Refine All preview would place it with, else its own pose. Markers and
    /// anything else belonging to the pass follow the same transform, so they do not float away
    /// from the previewed points.
    pub fn shown_transform(&self, pass: u32) -> Option<Transform> {
        if let Some(a) = self.align_preview.as_ref().filter(|a| a.pass == pass) {
            return Some(a.alignment.transform);
        }
        match &self.poses_preview.as_ref()?.proposal {
            Proposal::AlignAll(o) => o.placements.iter().find(|p| p.id == pass && !p.reference).and_then(|p| p.pose),
            Proposal::Refine(o) => o.poses.iter().find(|(id, _)| *id == pass).map(|(_, t)| *t),
        }
    }

    /// The marker dots of `pass`, in the project frame, as the view draws them: through the
    /// preview transform when a preview moves the pass, else its own pose.
    pub fn marker_points(&self, pass: &ScanPass) -> Vec<glam::Vec3> {
        let t = self.shown_transform(pass.id).unwrap_or(pass.meta.transform);
        pass.markers.iter().map(|m| t.transform_point3(m.centre)).collect()
    }

    /// Make Solid's input (see [`SolidInput`]): the included, placed passes, as Merge takes them.
    /// Which of `pass`'s markers lie on its scan and on its isolated object, as Make Solid filters
    /// them ([`markers_on_surface`]). Computed once per content of the pass (its points, markers
    /// and isolation) and cached. `None` while the pass is being captured (the tracker's markers
    /// are triangulated on its surface) or when it has no markers.
    pub fn marker_use(&self, pass: &ScanPass) -> Option<Arc<MarkerUse>> {
        use std::hash::{Hash, Hasher};
        if pass.markers.is_empty() || (self.active_pass == Some(pass.id) && self.capture != super::Capture::Idle) {
            return None;
        }
        let mask = isolation::cached(&pass.mask);
        let mut h = std::collections::hash_map::DefaultHasher::new();
        (pass.layer.generation, pass.layer.len(), mask.as_ref().map(|m| (m.key, m.object.len())), pass.meta.object_set).hash(&mut h);
        pass.edit.as_ref().map(Arc::as_ptr).hash(&mut h);
        pass.surface.as_ref().map(Arc::as_ptr).hash(&mut h);
        for m in &pass.markers {
            m.centre.to_array().map(f32::to_bits).hash(&mut h);
            m.normal.map(|n| n.to_array().map(f32::to_bits)).hash(&mut h);
            // marker_sites rejects stickers by radius.
            m.radius_mm.map(f32::to_bits).hash(&mut h);
        }
        let key = h.finish();
        let mut cache = self.marker_use.lock().ok()?;
        if let Some(u) = cache.get(&pass.id).filter(|u| u.key == key) {
            return Some(Arc::clone(u));
        }
        // Without waiting for a tracker a background job holds (asked again next frame).
        let surfels: Vec<(Vec3, Vec3, u32)> = match pass.source() {
            PassSource::Tracked(t) => t.try_lock().ok()?.fused_surfels().iter().map(|s| (s.position, s.normal.normalize_or_zero(), s.count)).collect(),
            source => source.surfels().ok()?,
        };
        let on =|normals: Vec<Option<Vec3>>| normals.iter().map(Option::is_some).collect::<Vec<bool>>();
        let on_scan = on(markers_on_surface(&pass.markers, surfels.iter().map(|s| (s.0, s.1))));
        // The object as Make Solid isolates it, if it has been isolated for these surfels.
        let fingerprint = || isolation::fingerprint(surfels.iter().map(|s| s.0));
        // A pass whose object the user set is all object.
        let on_object = if pass.meta.object_set { Some(on_scan.clone()) } else { None };
        let on_object = on_object.or_else(|| mask.filter(|m| m.object.len() == surfels.len() && m.key == fingerprint()).map(|m| {
            let kept = surfels.iter().zip(&m.object).filter(|(_, o)| **o).map(|(s, _)| (s.0, s.1));
            on(markers_on_surface(&pass.markers, kept))
        }));
        let u = Arc::new(MarkerUse { key, on_scan, on_object });
        cache.insert(pass.id, Arc::clone(&u));
        Some(u)
    }

    /// The listed markers Make Solid would use from the included, placed passes, and whether the
    /// number is exact (`false`: a pass is not isolated yet, so its markers on the table and
    /// blocks are still counted).
    pub fn solid_marker_count(&self) -> (usize, bool) {
        let mut exact = true;
        let mut count = 0;
        for p in self.passes.iter().filter(|p| p.meta.included && p.meta.alignment.is_placed()) {
            match self.marker_use(p) {
                Some(u) => {
                    let on = if self.settings.whole_scene { Some(&u.on_scan) } else { u.on_object.as_ref() };
                    exact &= on.is_some();
                    count += on.unwrap_or(&u.on_scan).iter().filter(|o| **o).count();
                }
                None => count += p.markers.len(),
            }
        }
        (count, exact)
    }

    pub(super) fn solid_input(&self) -> SolidInput {
        let placed: Vec<&ScanPass> = self.passes.iter().filter(|p| p.meta.included && p.meta.alignment.is_placed()).collect();
        if placed.is_empty() {
            return SolidInput::Cloud(self.working_cloud());
        }
        // The reference pass is the one the offset correction must not move; without one the
        // library picks the most trusted scan (`SolidConfig::anchor_scan`).
        let reference = self.reference_pass();
        let mut anchor_scan = None;
        let mut names = Vec::with_capacity(placed.len());
        let passes = placed
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let scan = (i + 1).min(255) as u8;
                if Some(p.id) == reference {
                    anchor_scan = Some(scan);
                }
                names.push((scan, p.name.clone()));
                (scan, p.meta.transform, p.source(), p.mask.clone(), p.meta.weight, p.markers.clone())
            })
            .collect();
        SolidInput::Passes { passes, whole_scene: self.settings.whole_scene, anchor_scan, names }
    }

    pub(crate) fn pass_name(&self, id: u32) -> String {
        self.passes.iter().find(|p| p.id == id).map(|p| p.name.clone()).unwrap_or_else(|| format!("Pass {id}"))
    }

    // ------------------------------------------------------------------ aligning

    /// Global registration of a pass against the project model (several feature grids, both
    /// directions), shown as a preview. A wall thickness the user gave for the pass still holds.
    pub fn align_auto(&mut self, id: u32) {
        self.align_auto_with(id, self.given_wall(Some(id)));
    }

    /// The same with the thickness of the wall to the other passes given, mm (`None`: found, if the pass
    /// is placed through a wall at all).
    pub(crate) fn align_auto_with(&mut self, id: u32, wall_mm: Option<f32>) {
        if let Some(why) = self.result_first() {
            // A result waits for a decision: no new proposal behind it (its Accept would apply to
            // points the result replaces).
            self.say(Tone::Warning, why);
            return;
        }
        if self.align_blocked(Some(id)).is_some() {
            return;
        }
        let Some((pass_source, mask)) = self.passes.iter().find(|p| p.id == id).map(|p| (p.source(), p.mask.clone())) else { return };
        let (targets, guessed) = (placed(self, Some(id)), guessed_walls(self, Some(id)));
        let name = self.pass_name(id);
        let whole_scene = self.settings.whole_scene;
        self.clear_previews();
        self.spawn_job(&format!("Aligning {name}"), move || {
            let t0 = std::time::Instant::now();
            let source = match pass_input(&pass_source, &mask, whole_scene) {
                Ok(s) => s,
                Err(e) => return JobResult::Failed(e),
            };
            let target = match project_model(&targets, whole_scene) {
                Ok(m) => m,
                Err(e) => return JobResult::Failed(e),
            };
            match scancraft_align::align_robust(&source, &target, &robust_config(wall_mm)) {
                Ok(r) => {
                    let mut placements = alignment::placements(&r, &source.points, !whole_scene);
                    match rests_on_guess(&source, &placements[0].alignment.transform, r.best.through_wall.as_ref(), &targets, &guessed, whole_scene) {
                        Ok(on_guess) => placements[0].check.on_guess = on_guess,
                        Err(e) => return JobResult::Failed(e),
                    }
                    let (alignment, check) = (placements[0].alignment, placements[0].check);
                    let seconds = t0.elapsed().as_secs_f32();
                    let how = match (check.ambiguity, check.through_wall) {
                        (Some(a), _) => format!("Found a placement for {name} in {seconds:.1} s, but another fits almost as well ({:.0} %) · step through the placements, check each, then Accept", a.ratio * 100.0),
                        (None, Some(w)) => match crate::wall_field::open_range(&w) {
                            Some((low, high)) => format!("Found a placement for {name} through a wall in {seconds:.1} s, but the scans leave its thickness open ({low:.1} to {high:.1} mm) · measure the wall and type it on the card, or check it, then Accept"),
                            None => {
                                let but = w.contradicts_given().map(|(low, high)| format!(", but the scans fit {low:.1} to {high:.1} mm, not the thickness you gave")).unwrap_or_default();
                                format!("Found a placement for {name} through a {:.1} mm wall in {seconds:.1} s{but} · check it, then Accept", w.thickness_mm)
                            }
                        },
                        (None, None) if check.on_guess => format!("Found a placement for {name} in {seconds:.1} s, but {ON_GUESS} · check both, then Accept"),
                        (None, None) if wall_mm.is_some() => format!("Found a placement for {name} in {seconds:.1} s, but not through a wall: the thickness you gave was not used · check it, then Accept"),
                        (None, None) => format!("Found a placement for {name} in {seconds:.1} s · check it, then Accept"),
                    };
                    JobResult::Aligned { pass: id, method: AlignMethod::Auto, alignment, check: Some(check), placements, message: how }
                }
                Err(e) => JobResult::Failed(format!("Could not align {name}: {e}. Try point pairs.")),
            }
        });
    }

    /// Why Align All cannot run now.
    pub fn align_all_blocked(&self) -> Option<&'static str> {
        self.align_all_blocked_by(true)
    }

    /// The same; without `proposal` a proposal that waits for a decision is no reason (it is replaced).
    pub(crate) fn align_all_blocked_by(&self, proposal: bool) -> Option<&'static str> {
        if self.busy.is_some() {
            return Some("Another operation is running");
        }
        if self.capture != super::Capture::Idle {
            return Some("Stop the capture first");
        }
        if let Some(why) = self.proposal_blocks().filter(|_| proposal || self.hand_open()) {
            return Some(why);
        }
        if self.passes.iter().filter(|p| p.layer.len() >= ALIGN_ALL_MIN_POINTS).count() < 2 {
            return Some("Capture at least two passes first");
        }
        // Every pass is placed in the reference's frame, so the reference must take part.
        if !self.passes.iter().any(|p| p.meta.alignment == AlignState::Reference && p.layer.len() >= ALIGN_ALL_MIN_POINTS) {
            return Some("The reference pass has too few points · make another pass the reference");
        }
        None
    }

    /// Aligns every pass against every other at once and places them all from the reference;
    /// shown as a preview with a report of every pair. A wall thickness the user gave still holds.
    pub fn align_all(&mut self) {
        if self.align_all_blocked().is_none() {
            self.align_all_with(self.given_wall(None));
        }
    }

    /// The same with the thickness of the wall between the passes given, mm; replaces a proposal.
    pub(crate) fn align_all_with(&mut self, wall_mm: Option<f32>) {
        if self.align_all_blocked_by(false).is_some() {
            return;
        }
        let passes: Vec<JobPass> = self
            .passes
            .iter()
            .filter(|p| p.layer.len() >= ALIGN_ALL_MIN_POINTS)
            .map(|p| (p.id, p.meta.transform, p.meta.alignment.is_placed(), p.meta.alignment == AlignState::Reference, p.source(), p.mask.clone()))
            .collect();
        let whole_scene = self.settings.whole_scene;
        self.clear_previews();
        let n = passes.len();
        self.spawn_job(&format!("Aligning all {n} passes"), move || match job_inputs(&passes, whole_scene) {
            Ok(inputs) => JobResult::AlignedAll(Box::new(alignment::align_all_passes(&inputs, &scancraft_align::GraphConfig { robust: robust_config(wall_mm), ..Default::default() }))),
            Err(e) => JobResult::Failed(e),
        });
    }

    /// Preview layers: each pass placed at a proposed project <- pass transform, in its colour.
    fn preview_layers(&mut self, poses: &[(u32, Transform)]) -> Vec<(u32, CloudLayer)> {
        let mut layers = Vec::new();
        for (id, pose) in poses {
            let g = self.preview_generation();
            let colour = self.pass_colour(*id);
            let Some(p) = self.passes.iter().find(|p| p.id == *id) else { continue };
            let delta = scancraft_align::compose(pose, &p.meta.transform.inverse());
            let mut layer = CloudLayer::new(PointCloud::from_points(project::place(p.layer.cloud.points.clone(), &delta)), g);
            layer.gpu = Arc::new(tinted_points(&layer.cloud, colour));
            layers.push((*id, layer));
        }
        layers
    }

    pub(super) fn show_align_all(&mut self, outcome: AlignAllOutcome) {
        let poses: Vec<(u32, Transform)> = outcome.moved().filter_map(|p| p.pose.map(|t| (p.id, t))).collect();
        let placed = poses.len();
        let unconnected: Vec<String> = outcome.unconnected().map(|p| self.pass_name(p.id)).collect();
        // An ambiguous placement is never Good, so it never makes the result a Success.
        let worst = outcome.moved().filter_map(|p| outcome.verdict_of(p)).max_by_key(|v| match v {
            scancraft_align::Verdict::Good => 0,
            scancraft_align::Verdict::Fair => 1,
            scancraft_align::Verdict::Poor => 2,
        });
        let ambiguous: Vec<String> = outcome.ambiguous().map(|p| self.pass_name(p.id)).collect();
        let contested: Vec<String> = outcome.moved().filter(|p| outcome.rests_on_contested(p)).map(|p| self.pass_name(p.id)).collect();
        let uncertain: Vec<String> = outcome.moved().filter(|p| !outcome.rests_on_contested(p) && outcome.rests_on_through_uncertain(p)).map(|p| self.pass_name(p.id)).collect();
        let outcome_walls: Vec<(u32, scancraft_align::ThroughWall)> = outcome.moved().filter_map(|p| p.through_wall.map(|w| (p.id, w))).collect();
        let seconds = outcome.seconds;
        let layers = self.preview_layers(&poses);
        self.poses_preview = Some(PosesPreview { proposal: Proposal::AlignAll(Box::new(outcome)), layers });
        self.picking = None;
        self.stage = Stage::Align;
        if placed == 0 {
            // The report stays up with every pair and why it was rejected; nothing to accept.
            self.say(Tone::Error, format!("Align All could not place any pass ({:.0} s) · the report says why · try Align Pass on each pass, or Point Pairs", seconds));
            return;
        }
        let mut message = format!("Placed {placed} pass{} in {:.0} s", if placed == 1 { "" } else { "es" }, seconds);
        if !unconnected.is_empty() {
            message.push_str(&format!(" · could not place {}", unconnected.join(", ")));
        }
        if !ambiguous.is_empty() {
            message.push_str(&format!(" · another placement fits almost as well for {}", ambiguous.join(", ")));
        }
        if !contested.is_empty() {
            // "Another pair" is singular however many passes it names.
            let lies = if contested.len() == 1 { "lies" } else { "lie" };
            message.push_str(&format!(" · another pair of scans says {} {lies} elsewhere", contested.join(", ")));
        }
        if !uncertain.is_empty() {
            message.push_str(&format!(" · placed through a pair that was not sure of it: {}", uncertain.join(", ")));
        }
        let walls: Vec<String> = outcome_walls.iter().map(|(id, w)| format!("{} ({})", self.pass_name(*id), crate::wall_field::wall_words(w))).collect();
        if !walls.is_empty() {
            message.push_str(&format!(" · placed as the other side of a wall: {}", walls.join(", ")));
        }
        let open = outcome_walls.iter().any(|(_, w)| crate::wall_field::open_range(w).is_some());
        if let Some((low, high)) = outcome_walls.iter().find_map(|(_, w)| w.contradicts_given()) {
            message.push_str(&format!(" · the scans fit {low:.1} to {high:.1} mm, not the thickness you gave"));
        }
        message.push_str(if open { " · measure the wall and type it on the card, or check the report, then Accept" } else { " · check the report, then Accept" });
        let tone = if unconnected.is_empty() && ambiguous.is_empty() && worst == Some(scancraft_align::Verdict::Good) { Tone::Success } else { Tone::Warning };
        self.say(tone, message);
    }

    /// Shows the other placement of pass `id` in the Align All proposal: its rival when the best
    /// is shown, the best again after it. The passes that hang from it move with it; Accept takes
    /// what is shown. Nothing happens for a pass without a rival.
    pub fn switch_align_all_placement(&mut self, id: u32) {
        let Some(mut preview) = self.poses_preview.take() else { return };
        let Proposal::AlignAll(outcome) = &mut preview.proposal else {
            self.poses_preview = Some(preview);
            return;
        };
        let Some(moved) = outcome.switch(id) else {
            self.poses_preview = Some(preview);
            return;
        };
        let rival = outcome.placements.iter().find(|p| p.id == id).and_then(|p| p.rival);
        let followers: Vec<String> = moved.iter().filter(|(m, _)| *m != id).map(|(m, _)| self.pass_name(*m)).collect();
        for (pid, layer) in self.preview_layers(&moved) {
            match preview.layers.iter_mut().find(|(l, _)| *l == pid) {
                Some(entry) => entry.1 = layer,
                None => preview.layers.push((pid, layer)),
            }
        }
        self.poses_preview = Some(preview);
        let name = self.pass_name(id);
        let follows = if followers.is_empty() { String::new() } else { format!(" · {} follow{} it", followers.join(", "), if followers.len() == 1 { "s" } else { "" }) };
        match rival {
            Some(r) if r.chosen => self.say(Tone::Warning, format!("{name}: placement 2 of 2 · an alternative ({:.0} %), not a confident result{follows} · check it, then Accept", r.ratio * 100.0)),
            _ => self.say(Tone::Warning, format!("{name}: back to placement 1 of 2, the best{follows} · check it, then Accept")),
        }
    }

    /// Why the proposed Align All or Refine All placements cannot be accepted now.
    pub fn accept_poses_blocked(&self) -> Option<&'static str> {
        let preview = self.poses_preview.as_ref()?;
        if let Some(why) = self.edit_blocked() {
            return Some(why);
        }
        match &preview.proposal {
            Proposal::AlignAll(o) if o.moved().next().is_none() => Some("Align All placed no pass: there is nothing to accept"),
            _ => None,
        }
    }

    /// Accepts the proposed Align All or Refine All placements (undoable).
    pub fn accept_poses(&mut self) {
        if self.accept_poses_blocked().is_some() {
            return;
        }
        let Some(preview) = self.poses_preview.take() else { return };
        let (label, placements): (&str, Vec<(u32, Transform, AlignState)>) = match &preview.proposal {
            Proposal::AlignAll(o) => (
                "Align All",
                o.moved()
                    .filter_map(|p| {
                        let quality = if p.moved_from_measured() { None } else { p.quality };
                        p.pose.map(|t| (p.id, t, AlignState::Aligned { method: AlignMethod::AllPasses, quality, doubt: align_all_doubt(o, p), check: None, wall: p.shown_wall() }))
                    })
                    .collect(),
            ),
            Proposal::Refine(r) => (
                "Refine All",
                r.poses
                    .iter()
                    .map(|(id, t)| {
                        let quality = r.qualities.iter().find(|(q, _)| q == id).map(|(_, q)| *q);
                        // A weakness the aligner found is not one of the pairwise numbers Refine
                        // All re-measures: the pass still sits in the same flat valley, so the
                        // flag survives the re-fit (else it would read Good again). A doubt over the
                        // faces is measured at a pose: the refinement measured it again.
                        let weak = self.passes.iter().find(|p| p.id == *id).and_then(|p| p.meta.alignment.quality()).is_some_and(|q| q.weak);
                        let quality = quality.map(|q| scancraft_align::Quality { weak, ..q });
                        // Refining does not decide between symmetric placements: a doubt stays.
                        let doubt = self.passes.iter().find(|p| p.id == *id).and_then(|p| p.meta.alignment.doubt());
                        let wall = self.passes.iter().find(|p| p.id == *id).and_then(|p| p.meta.alignment.wall());
                        // The direction check was not measured again: Refine All must not clear a
                        // contradicted or unconfirmed placement it did not re-check.
                        let check = self.passes.iter().find(|p| p.id == *id).and_then(|p| p.meta.alignment.check());
                        (*id, *t, AlignState::Aligned { method: AlignMethod::Refined, quality, doubt, check, wall })
                    })
                    .collect(),
            ),
        };
        self.record(self.snapshot(label));
        let n = placements.len();
        for (id, pose, state) in placements {
            self.place_pass(id, pose, state);
        }
        self.invalidate_results("The alignment changed", true);
        let unaligned: Vec<String> = self.passes.iter().filter(|p| p.meta.alignment == AlignState::Unaligned).map(|p| p.name.clone()).collect();
        let passes = format!("{n} pass{}", if n == 1 { "" } else { "es" });
        // Refining keeps a guess: the status says so rather than sending the user on to Merge.
        if matches!(preview.proposal, Proposal::Refine(_)) {
            match self.guesses_status() {
                Some(guesses) => self.say(Tone::Warning, format!("Refined {passes}; {guesses}")),
                None => self.say(Tone::Success, format!("Refined {passes}. Next: Merge")),
            }
            return;
        }
        // Both what is still to place and what is a guess: neither hides the other.
        let mut warnings = Vec::new();
        if !unaligned.is_empty() {
            let (is, it) = if unaligned.len() == 1 { ("is", "it") } else { ("are", "them") };
            warnings.push(format!("{} {is} still not aligned (try Align Pass or Point Pairs for {it})", unaligned.join(", ")));
        }
        warnings.extend(self.guesses_status());
        if warnings.is_empty() {
            self.say(Tone::Success, format!("Placed {passes}. Next: Merge"));
        } else {
            self.say(Tone::Warning, format!("Placed {passes}; {}", warnings.join("; ")));
        }
    }

    /// The status-line words for a placement whose verdict is not Good and that no list of
    /// [`guesses_status`](ScanCraftApp::guesses_status) names: the overlap itself does not
    /// confirm it.
    fn verdict_words(v: Option<scancraft_align::Verdict>) -> String {
        match v {
            Some(scancraft_align::Verdict::Poor) => "the overlap contradicts what was measured · check it before Merge".to_string(),
            _ => "the overlap does not fully confirm the placement · check it before Merge".to_string(),
        }
    }

    /// The placed passes that are still a guess, for a status line: the ambiguous ones, those at
    /// an alternative placement, those a direction check contradicts or did not confirm, and
    /// those the overlap holds only weakly (Align All's re-fit moved them) named apart, then
    /// "check it / them before Merge". `None` when nothing is in doubt.
    pub(super) fn guesses_status(&self) -> Option<String> {
        let names = |alternative: bool| -> Vec<String> {
            self.passes.iter().filter(|p| p.meta.alignment.doubt().is_some_and(|d| d.alternative == alternative && !d.weak_wall && !d.by_hand && !d.contested && !d.uncertain_pair)).map(|p| p.name.clone()).collect()
        };
        let (ambiguous, alternatives) = (names(false), names(true));
        // Another pair of scans says the pass lies elsewhere: not a rival either.
        let contested: Vec<String> = self.passes.iter().filter(|p| p.meta.alignment.doubt().is_some_and(|d| d.contested)).map(|p| p.name.clone()).collect();
        let uncertain: Vec<String> = self.passes.iter().filter(|p| p.meta.alignment.doubt().is_some_and(|d| d.uncertain_pair && !d.contested)).map(|p| p.name.clone()).collect();
        // Placed through a wall on weak evidence, or one whose thickness is open: not a rival either.
        let wall_names = |why: WallDoubt| -> Vec<String> { self.passes.iter().filter(|p| p.meta.alignment.doubt().is_some_and(|d| d.weak_wall) && WallDoubt::of(p.meta.alignment.wall().as_ref()) == why).map(|p| p.name.clone()).collect() };
        let below_weak_walls = wall_names(WallDoubt::Inherited);
        let own_walls: Vec<(WallDoubt, Vec<String>)> = [WallDoubt::Weak, WallDoubt::Open, WallDoubt::Unread, WallDoubt::NotAsGiven].map(|why| (why, wall_names(why))).into_iter().filter(|w| !w.1.is_empty()).collect();
        // Placed by hand and no fit confirmed it: nothing says that another placement fits.
        let by_hand: Vec<String> = self.passes.iter().filter(|p| p.meta.alignment.doubt().is_some_and(|d| d.by_hand && !d.alternative)).map(|p| p.name.clone()).collect();
        // A weak hold is not a guess between rivals: the pass has its place, but the surfaces do
        // not pin it. A pass that is both is named under its doubt only.
        let weak: Vec<String> = self
            .passes
            .iter()
            .filter(|p| p.meta.alignment.doubt().is_none() && p.meta.alignment.quality().is_some_and(|q| q.weak))
            .map(|p| p.name.clone())
            .collect();
        // Placed by hand where the overlap does not show the same surface.
        let faces: Vec<(String, scancraft_align::FaceDoubt)> = self.passes.iter().filter(|p| p.meta.alignment.doubt().is_none()).filter_map(|p| Some((p.name.clone(), p.meta.alignment.quality()?.faces?))).collect();
        // The direction check contradicts the placement or did not confirm it: the card shows the
        // same, so the status line must not call the project aligned.
        let contradicted: Vec<String> = self.passes.iter().filter(|p| p.meta.alignment.doubt().is_none()).filter(|p| p.meta.alignment.check().is_some_and(|c| c.reverse.contradicted())).map(|p| p.name.clone()).collect();
        let unconfirmed: Vec<String> = self.passes.iter().filter(|p| p.meta.alignment.doubt().is_none()).filter(|p| p.meta.alignment.check().is_some_and(|c| !c.reverse.contradicted() && c.agreement.is_some() && !c.consistent)).map(|p| p.name.clone()).collect();
        let mut parts = Vec::new();
        if !ambiguous.is_empty() {
            parts.push(format!("another placement fits almost as well for {}", ambiguous.join(", ")));
        }
        if !alternatives.is_empty() {
            let is = if alternatives.len() == 1 { "is at an alternative placement" } else { "are at alternative placements" };
            parts.push(format!("{} {is}", alternatives.join(", ")));
        }
        if !contested.is_empty() {
            let lies = if contested.len() == 1 { "lies" } else { "lie" };
            parts.push(format!("another pair of scans says {} {lies} elsewhere", contested.join(", ")));
        }
        if !uncertain.is_empty() {
            let (was, it) = if uncertain.len() == 1 { ("was", "it") } else { ("were", "them") };
            parts.push(format!("{} {was} placed through a pair that was not sure of {it}", uncertain.join(", ")));
        }
        for (why, names) in &own_walls {
            let is = if names.len() == 1 { "is" } else { "are" };
            parts.push(format!("{} {is} placed through a wall {}", names.join(", "), why.words()));
        }
        if !below_weak_walls.is_empty() {
            let hang = if below_weak_walls.len() == 1 { "hangs" } else { "hang" };
            parts.push(format!("{} {hang} on a pass placed through a wall on weak evidence", below_weak_walls.join(", ")));
        }
        if !by_hand.is_empty() {
            let is = if by_hand.len() == 1 { "is" } else { "are" };
            parts.push(format!("{} {is} placed by hand", by_hand.join(", ")));
        }
        if !contradicted.is_empty() {
            let (placement, contradicts) = if contradicted.len() == 1 { ("placement", "contradicts") } else { ("placements", "contradict") };
            parts.push(format!("seen from the other pass, the {placement} of {} {contradicts} what was measured", contradicted.join(", ")));
        }
        if !unconfirmed.is_empty() {
            parts.push(format!("aligning the other way round found a different fit for {}", unconfirmed.join(", ")));
        }
        if !weak.is_empty() {
            let is = if weak.len() == 1 { "is" } else { "are" };
            parts.push(format!("{} {is} held only weakly by the overlap", weak.join(", ")));
        }
        parts.extend(faces.iter().map(|(name, d)| format!("{name} {}", crate::project::face_doubt_words(*d))));
        if parts.is_empty() {
            return None;
        }
        let it = if faces.len() + ambiguous.len() + alternatives.len() + weak.len() + own_walls.iter().map(|w| w.1.len()).sum::<usize>() + below_weak_walls.len() + by_hand.len() + contested.len() + uncertain.len() + contradicted.len() + unconfirmed.len() == 1 { "it" } else { "them" };
        Some(format!("{} · check {it} before Merge", parts.join("; ")))
    }

    pub fn reject_poses(&mut self) {
        let Some(preview) = self.poses_preview.take() else { return };
        match &preview.proposal {
            // An empty report proposed nothing: closing it keeps what to try next.
            Proposal::AlignAll(o) if o.moved().next().is_none() => self.say(Tone::Normal, "Closed the Align All report · try Align Pass on each pass, or Point Pairs"),
            _ => self.say(Tone::Normal, "Rejected the proposed alignment; the passes are unchanged"),
        }
    }

    /// Opens the split view for picking pairs on `id` and the project model.
    pub(super) fn start_picking(&mut self, id: u32) -> bool {
        if self.pairs_blocked(id).is_some() {
            return false;
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id) else { return false };
        // The pass in its own frame, the model in the project frame.
        let moving = sample(&p.layer.cloud.points, 60_000, self.pass_colour(id), &p.meta.transform.inverse());
        let mut model = Vec::new();
        let others: Vec<&ScanPass> = self.passes.iter().filter(|q| q.id != id && q.meta.alignment.is_placed()).collect();
        let per = 80_000 / others.len().max(1);
        for q in others {
            model.extend(sample(&q.layer.cloud.points, per, self.pass_colour(q.id), &Transform::default()));
        }
        self.align_preview = None;
        self.picking = Some(PairPicking {
            pass: id,
            pairs: Vec::new(),
            model_camera: fitted_camera(&model),
            moving_camera: fitted_camera(&moving),
            model: Arc::new(model),
            moving: Arc::new(moving),
        });
        true
    }

    /// Complete pairs picked so far.
    pub fn picked_pairs(&self) -> Vec<(Vec3, Vec3)> {
        self.picking.as_ref().map(|p| p.pairs.iter().filter_map(|(a, b)| Some(((*b)?, (*a)?))).collect()).unwrap_or_default()
    }

    /// Kabsch on the picked pairs, then ICP; shown as a preview.
    pub(super) fn align_point_pairs(&mut self, id: u32) {
        let pairs = self.picked_pairs();
        if pairs.len() < 3 {
            self.say(Tone::Warning, "Pick at least three pairs: a point on the model, then the same point on the pass");
            return;
        }
        if let Some(why) = self.result_first() {
            self.say(Tone::Warning, why);
            return;
        }
        if self.align_blocked(Some(id)).is_some() {
            return;
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id) else { return };
        let (pass_source, mask) = (p.source(), p.mask.clone());
        let fine = p.meta.scan_config.accuracy.point_pitch_mm().max(1.0);
        let (targets, guessed) = (placed(self, Some(id)), guessed_walls(self, Some(id)));
        let (name, wall_mm) = (self.pass_name(id), self.given_wall(Some(id)));
        let whole_scene = self.settings.whole_scene;
        self.spawn_job(&format!("Aligning {name} from {} pairs", pairs.len()), move || {
            let source = match pass_input(&pass_source, &mask, whole_scene) {
                Ok(s) => s,
                Err(e) => return JobResult::Failed(e),
            };
            let target = match project_model(&targets, whole_scene) {
                Ok(m) => m,
                Err(e) => return JobResult::Failed(e),
            };
            match scancraft_align::align_point_pairs(&source, &target, &pairs, fine) {
                Ok(mut alignment) => {
                    use super::place_ops::{as_a_wall, hand_check};
                    // Through a wall the pairs and the fit say no more about the thickness than Align does.
                    let mut message = format!("Placed {name} from {} point pairs", pairs.len());
                    let wall = scancraft_align::settle_on_wall(&source, &target, &alignment.transform, wall_mm);
                    if let Some(c) = &wall {
                        alignment = c.alignment;
                        message.push_str(&as_a_wall(c.through_wall.as_ref()));
                    }
                    let on_guess = match rests_on_guess(&source, &alignment.transform, wall.as_ref().and_then(|c| c.through_wall.as_ref()), &targets, &guessed, whole_scene) {
                        Ok(on_guess) => on_guess,
                        Err(e) => return JobResult::Failed(e),
                    };
                    if on_guess {
                        message.push_str(&format!(", but {ON_GUESS}"));
                    }
                    let measured = || scancraft_align::measure_placement(&source, std::slice::from_ref(&target), &alignment.transform, &scancraft_align::HandFitConfig::moved()).ok();
                    let check = wall.or_else(|| measured().filter(|_| on_guess)).map(|c| AlignCheck { on_guess, ..hand_check(&c, !whole_scene, None) });
                    JobResult::Aligned { pass: id, method: AlignMethod::PointPairs, alignment, check, placements: Vec::new(), message: format!("{message} · check it, then Accept") }
                }
                Err(e) => JobResult::Failed(format!("Could not align {name}: {e}")),
            }
        });
    }

    pub(super) fn show_preview(&mut self, pass: u32, method: AlignMethod, alignment: Alignment, check: Option<AlignCheck>, placements: Vec<AlignOption>, message: String) {
        let Some(layer) = self.placed_layer(pass, &alignment.transform, 1) else { return };
        // Stepping needs somewhere to step to.
        let placements = if placements.len() > 1 { placements } else { Vec::new() };
        self.align_preview = Some(AlignPreview { pass, method, alignment, check, placements, shown: 0, layer, hand: None });
        self.picking = None;
        if matches!(self.tool, Some(Tool::PointPairs(_))) {
            self.tool = None;
        }
        self.selection = Some(Node::Pass(pass));
        let tone = match self.align_preview.as_ref().map(AlignPreview::verdict) {
            Some(scancraft_align::Verdict::Good) => Tone::Success,
            _ => Tone::Warning,
        };
        self.say(tone, message);
    }

    /// Shows placement `index` of the proposed alignment (wrapping round); Accept then takes it.
    pub fn show_placement(&mut self, index: usize) {
        self.sync_hand();
        if self.hand_open() {
            return;
        }
        let Some(preview) = self.align_preview.as_ref().filter(|p| p.placements.len() > 1) else { return };
        let (pass, index) = (preview.pass, index % preview.placements.len());
        let (n, placement) = (preview.placements.len(), preview.placements[index]);
        let Some(layer) = self.placed_layer(pass, &placement.alignment.transform, 1) else { return };
        if let Some(p) = self.align_preview.as_mut() {
            p.alignment = placement.alignment;
            p.check = Some(placement.check);
            p.shown = index;
            p.layer = layer;
        }
        let good = self.align_preview.as_ref().is_some_and(|p| p.verdict() == scancraft_align::Verdict::Good);
        let tone = if good { Tone::Success } else { Tone::Warning };
        let first = self.align_preview.as_ref().map_or("best", |p| p.first_placement());
        let which = if index == 0 { first.to_string() } else { crate::project::share_words(placement.score_ratio) };
        let note = if index == 0 { "" } else { " · an alternative, not a confident result" };
        self.say(tone, format!("Placement {} of {n} · {which} ({}){note} · check it, then Accept", index + 1, alignment::placement_how(placement.symmetry, placement.check.through_wall.as_ref())));
    }

    /// The next placement of the proposed alignment, after the last the best again.
    pub fn next_placement(&mut self) {
        if let Some(shown) = self.align_preview.as_ref().map(|p| p.shown) {
            self.show_placement(shown + 1);
        }
    }

    pub fn accept_preview(&mut self) {
        // The live preview of an open hand tool is no proposal: Apply makes it one.
        self.sync_hand();
        if self.hand_open() {
            self.say(Tone::Warning, "Apply or cancel the open tool first");
            return;
        }
        let Some(preview) = self.align_preview.take() else { return };
        // A pass that became the reference while its preview was open keeps the frame: the
        // proposal was computed against the old reference and must not overwrite it.
        if self.passes.iter().any(|p| p.id == preview.pass && p.meta.alignment == AlignState::Reference) {
            let name = self.pass_name(preview.pass);
            self.say(Tone::Warning, format!("{name} is the reference now; the open proposal is closed"));
            return;
        }
        if !self.can_edit() {
            self.align_preview = Some(preview);
            if let Some(why) = self.edit_blocked() {
                self.say(Tone::Warning, why);
            }
            return;
        }
        let name = self.pass_name(preview.pass);
        self.record(self.snapshot(&format!("Align {name}")));
        // An ambiguous result or an alternative stays a guess; a clear best (or Point Pairs)
        // decides the placement and clears an earlier doubt.
        let doubt = preview_doubt(&preview);
        let state = AlignState::Aligned { method: preview.method, quality: Some(preview.alignment.quality), doubt, check: preview.check, wall: preview.check.and_then(|c| c.through_wall) };
        // The verdict the card and the dot will show: the status line must not say more than it.
        let verdict = state.verdict();
        self.place_pass(preview.pass, preview.alignment.transform, state);
        self.invalidate_results(&format!("{name} was aligned"), true);
        let next = self.passes.iter().find(|p| p.meta.alignment == AlignState::Unaligned).map(|p| p.name.clone());
        let wall_note = preview.check.and_then(|c| c.through_wall).map(|w| format!(" as the other side of a {}", crate::wall_field::wall_words(&w))).unwrap_or_default();
        match (doubt, next) {
            (Some(d), next) => {
                let what = if d.weak_wall {
                    match preview.check.and_then(|c| c.through_wall) {
                        Some(wall) => format!("Aligned {name} as the other side of a wall {}, not a confident result", WallDoubt::of(Some(&wall)).words()),
                        None => format!("Aligned {name}, but {ON_GUESS}"),
                    }
                } else if d.alternative {
                    format!("Aligned {name} at an alternative placement{}, not a confident result", d.of_the_best())
                } else if d.by_hand {
                    format!("Placed {name} by hand")
                } else if d.uncertain_pair {
                    format!("Aligned {name} through a pair that was not sure of it, not a confident result")
                } else if d.contested {
                    format!("Aligned {name}; another pair of scans says it lies elsewhere, not a confident result")
                } else {
                    format!("Aligned {name}; another placement {}", crate::project::rival_words(d.ratio))
                };
                let then = next.map(|n| format!(". Next: {n}")).unwrap_or_default();
                self.say(Tone::Warning, format!("{what} · check it before Merge{then}"));
            }
            // Nothing else fits as well, but the overlap does not show the same surface: no success.
            (None, Some(next)) if preview.alignment.quality.faces.is_some() => {
                let what = preview.alignment.quality.faces.map(crate::project::face_doubt_words).unwrap_or_default();
                self.say(Tone::Warning, format!("Aligned {name}{wall_note}; it {what} · check it before Merge. Next: {next}"));
            }
            // No success while the verdict or another pass's doubt says otherwise: the status
            // line says what the card and the dot say (guesses_status names the passes in doubt).
            (None, Some(n)) => match (verdict, self.guesses_status()) {
                (Some(scancraft_align::Verdict::Good), None) => self.say(Tone::Success, format!("Aligned {name}{wall_note}. Next: {n}")),
                (v, guesses) => self.say(Tone::Warning, format!("Aligned {name}{wall_note}; {}. Next: {n}", guesses.unwrap_or_else(|| Self::verdict_words(v)))),
            },
            // Every pass is placed, but others may still be guesses: check those before Merge.
            (None, None) => match (verdict, self.guesses_status()) {
                (Some(scancraft_align::Verdict::Good), None) => self.say(Tone::Success, format!("Aligned {name}{wall_note}. All passes are aligned: Refine All, then Merge")),
                (v, guesses) => self.say(Tone::Warning, format!("Aligned {name}{wall_note}; {}", guesses.unwrap_or_else(|| Self::verdict_words(v)))),
            },
        }
    }

    pub fn discard_preview(&mut self) {
        self.sync_hand();
        if self.hand_open() {
            self.say(Tone::Warning, "Apply or cancel the open tool first");
            return;
        }
        if self.align_preview.take().is_some() {
            self.say(Tone::Normal, "Rejected the proposed alignment; the pass is unchanged");
        }
    }

    /// Pairwise ICP between overlapping placed passes (the two faces of a wall paired too) and
    /// pose-graph optimisation, shown as a preview with every link before and after.
    pub fn refine_all(&mut self) {
        if self.refine_blocked().is_some() {
            return;
        }
        let passes: Vec<JobPass> = self
            .passes
            .iter()
            .filter(|p| p.meta.alignment.is_placed())
            .map(|p| (p.id, p.meta.transform, true, p.meta.alignment == AlignState::Reference, p.source(), p.mask.clone()))
            .collect();
        // The refinement does not judge which face lies on which: measured again where that was in doubt.
        let faces: Vec<u32> = self.passes.iter().filter(|p| p.meta.alignment.quality().is_some_and(|q| q.faces.is_some())).map(|p| p.id).collect();
        let whole_scene = self.settings.whole_scene;
        let walls = self.passes.iter().any(|p| p.meta.alignment.wall().is_some());
        self.clear_previews();
        self.spawn_job("Refining all alignments", move || {
            let inputs = match job_inputs(&passes, whole_scene) {
                Ok(i) => i,
                Err(e) => return JobResult::Failed(e),
            };
            match alignment::refine_passes(&inputs, walls) {
                Some(mut outcome) => {
                    alignment::measure_faces(&inputs, &mut outcome, &faces);
                    JobResult::Refined(Box::new(outcome))
                }
                None => JobResult::NoChange("No passes overlap enough to refine".into()),
            }
        });
    }

    pub fn refine_blocked(&self) -> Option<&'static str> {
        if self.busy.is_some() {
            return Some("Another operation is running");
        }
        if self.capture != super::Capture::Idle {
            return Some("Stop the capture first");
        }
        if let Some(why) = self.proposal_blocks() {
            return Some(why);
        }
        (self.passes.iter().filter(|p| p.meta.alignment.is_placed()).count() < 2).then_some("Align at least two passes first")
    }

    /// A finished refinement: previewed, or rejected at once when it made the fit worse.
    pub(super) fn show_refinement(&mut self, outcome: RefineOutcome) {
        let (before, after) = (outcome.median_before(), outcome.median_after());
        let mm = |v: Option<f32>| v.map_or("—".to_string(), |v| format!("{v:.2} mm"));
        if outcome.worse() {
            self.say(Tone::Warning, format!("Refinement would make the fit worse (median pair error {} → {}); the alignment is unchanged", mm(before), mm(after)));
            return;
        }
        let message = format!("Refined {} links in {:.1} s · median pair error {} → {} · check it, then Accept", outcome.edges.len(), outcome.seconds, mm(before), mm(after));
        let layers = self.preview_layers(&outcome.poses);
        self.poses_preview = Some(PosesPreview { proposal: Proposal::Refine(Box::new(outcome)), layers });
        self.say(Tone::Success, message);
    }

    // ------------------------------------------------------------------ merging

    pub fn merge_blocked(&self) -> Option<&'static str> {
        if self.busy.is_some() {
            return Some("Another operation is running");
        }
        if self.capture != super::Capture::Idle {
            return Some("Stop the capture first");
        }
        // The view shows the pass where the card or the proposal has it, the merge would take it
        // where it was.
        if let Some(why) = self.proposal_blocks() {
            return Some(why);
        }
        if !self.passes.iter().any(|p| p.meta.included && p.meta.alignment.is_placed() && p.layer.len() > 0) {
            return Some("No aligned pass is included");
        }
        if self.passes.iter().any(|p| p.meta.included && p.meta.alignment.is_placed() && self.unfinished(p.id)) {
            return Some(super::history_ops::STILL_FINISHING);
        }
        None
    }

    /// Fuses all included, placed passes into one model.
    pub fn merge_passes(&mut self) {
        if self.merge_blocked().is_some() {
            return;
        }
        let inputs: Vec<(u32, String, Transform, f32, PassSource, MaskCache)> = self
            .passes
            .iter()
            .filter(|p| p.meta.included && p.meta.alignment.is_placed())
            .map(|p| (p.id, p.name.clone(), p.meta.transform, p.meta.weight, p.source(), p.mask.clone()))
            .collect();
        // Imported scans have no scan settings: the captured passes set the pitch.
        let pitch = self.merge_pitch_mm();
        let skipped = self.passes.iter().filter(|p| p.meta.included && !p.meta.alignment.is_placed()).count();
        let config = MergeConfig { pitch_mm: pitch, outliers: self.settings.merge_outliers.then_some((12, self.settings.merge_sigma)), ..MergeConfig::default() };
        let whole_scene = self.settings.whole_scene;
        self.clear_previews();
        self.spawn_undoable("Merging passes", "Merge", move || {
            let t0 = std::time::Instant::now();
            let mut merge_inputs = Vec::new();
            let mut left_out = 0;
            // Passes the merge takes whole because their automatic isolation is not sure (Clean
            // says the same before Merge).
            let mut whole_unsure: Vec<String> = Vec::new();
            for (_, name, t, weight, source, mask) in &inputs {
                let surfels = match source.surfels() {
                    Ok(s) => s,
                    Err(e) => return JobResult::Failed(e),
                };
                let surfels = if whole_scene {
                    surfels
                } else {
                    let points: Vec<(Vec3, Vec3)> = surfels.iter().map(|s| (s.0, s.1)).collect();
                    let before = surfels.len();
                    let part = isolation::mask_for(mask, &points);
                    let kept = part.keep(surfels);
                    left_out += before - kept.len();
                    if part.unsure.is_some() && part.kept == before {
                        whole_unsure.push(name.clone());
                    }
                    kept
                };
                let m = t.to_mat4();
                let points = surfels.into_iter().map(|(p, n, count)| (m.transform_point3(p), (t.rotation * n).normalize_or_zero(), count)).collect();
                merge_inputs.push(MergeInput { points, weight: *weight });
            }
            let r = scancraft_align::merge(&merge_inputs, &config);
            if r.points.is_empty() {
                return JobResult::Failed("The merge produced no points".into());
            }
            let mut message = format!(
                "Merged {} · {} points ({} outweighed by more accurate passes, {} isolated, {} outliers removed) in {:.1} s",
                if inputs.len() == 1 { "1 pass".to_string() } else { format!("{} passes", inputs.len()) },
                thousands(r.points.len()),
                thousands(r.outweighed),
                thousands(r.isolated),
                thousands(r.outliers),
                t0.elapsed().as_secs_f32()
            );
            if left_out > 0 {
                message.push_str(&format!(" · {} table and loose points left out", thousands(left_out)));
            }
            if skipped > 0 {
                message.push_str(&format!(" · {skipped} unaligned pass{} left out", if skipped == 1 { "" } else { "es" }));
            }
            if let Some(note) = whole_unsure_note(&whole_unsure) {
                message.push_str(" · ");
                message.push_str(&note);
            }
            JobResult::Merged { cloud: PointCloud::from_points(r.points), passes: inputs.iter().map(|i| i.0).collect(), message }
        });
    }

    pub fn discard_merged(&mut self) {
        if !self.can_edit() || self.merged.is_none() {
            return;
        }
        self.record(self.snapshot("Delete Merged Model"));
        self.merged = None;
        for p in &mut self.passes {
            p.layer.visible = true;
        }
        if self.selection == Some(Node::Merged) {
            self.selection = None;
        }
        self.say(Tone::Normal, "Deleted the merged model; the passes are unchanged");
    }

    // ------------------------------------------------------------------ project files

    /// What a save writes, collected on the UI thread (the job reads the trackers).
    pub(crate) fn save_input(&self) -> SaveInput {
        SaveInput {
            passes: self
                .passes
                .iter()
                .map(|p| (p.id, p.name.clone(), p.frames, p.layer.visible, p.meta.clone(), p.tracker.clone(), p.surface.clone(), p.edit.clone(), p.rgb_keyframes.clone(), isolation::cached(&p.mask), p.markers.clone()))
                .collect(),
            reference: self.reference_pass(),
            next_pass_id: self.next_pass_id,
            merged: self.merged.as_ref().map(|m| (Arc::clone(&m.layer.cloud), m.passes.clone())),
            merged_table_cut: self.merged.as_ref().and_then(|m| m.table_cut),
            mesh: self.mesh.as_ref().map(|m| Arc::clone(&m.mesh)),
            settings: {
                let mut settings = serde_json::json!({
                "min_mm": self.settings.min_mm,
                "max_mm": self.settings.max_mm,
                "merge_outliers": self.settings.merge_outliers,
                "merge_sigma": self.settings.merge_sigma,
                "whole_scene": self.settings.whole_scene,
                // The processing parameters of the later steps (informative: what the outputs
                // were last made with) and the app that saved them.
                "processing": self.processing_settings(),
                "saved_by": crate::capture::app_build(),
                });
                crate::app::results::MeshSource::save(self.mesh.as_ref().and_then(|m| m.source.as_ref()), &mut settings);
                crate::app::results::save_merged_cleaned(self.merged.as_ref().is_some_and(|m| m.cleaned), &mut settings);
                settings
            },
            notes: self.project.notes.clone(),
            unread: self.unread_now(),
            scan_workers: Arc::clone(&self.scan_workers),
        }
    }

    /// What a save waits for (`SaveInput::wait_for_recordings`), for tests with a short `limit`.
    #[cfg(test)]
    pub(crate) fn capture_files_final(&self, limit: std::time::Duration) -> bool {
        self.save_input().wait_for_recordings(limit)
    }

    /// The project's processing history: what was saved with it before, then this session's
    /// done steps (oldest first; at most `MAX_HISTORY` of a session).
    pub(crate) fn history_log(&self) -> Vec<serde_json::Value> {
        let mut log = self.project.history_before.clone();
        let utc = |t: std::time::SystemTime| scancraft_io::fsutil::format_utc(t.duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0));
        log.extend(self.history.timeline().into_iter().filter(|s| s.done).map(|s| serde_json::json!({ "utc": utc(s.at), "step": s.label, "app": crate::capture::version_label() })));
        log
    }

    /// Clean / Reconstruct / Make Solid / Fill Holes settings as saved with the project.
    pub(crate) fn processing_settings(&self) -> serde_json::Value {
        let s = &self.settings;
        serde_json::json!({
            "point_budget": s.point_budget,
            "plane_margin_mm": s.plane_margin_mm,
            "plane_isolate": s.plane_isolate,
            "sor_neighbors": s.sor_neighbors,
            "sor_std_dev": s.sor_std_dev,
            "voxel_mm": s.voxel_mm,
            "mc_cell_mm": s.mc_cell_mm,
            "mesh_smoothness": s.mesh_smoothness,
            "mesh_auto_smooth": s.mesh_auto_smooth,
            "mesh_suppress_artefacts": s.mesh_suppress_artefacts,
            "mesh_remove_markers": s.mesh_remove_markers,
            "smooth_iterations": s.smooth_iterations,
            "smooth_keep_edges": s.smooth_keep_edges,
            "fill_max_mm": s.fill_max_mm,
            "fill_keep_largest": s.fill_keep_largest,
            "solid_cell_mm": s.solid_cell_mm,
            "solid_remove_markers": s.solid_remove_markers,
            "solid_sharp_top": s.solid_sharp_top,
            "solid_keep_open": self.solid_keep.iter().map(|k| serde_json::json!({
                "centre": k.centre, "normal": k.normal, "radius_mm": k.radius_mm
            })).collect::<Vec<_>>(),
            "solid_close_tunnels": s.solid_close_tunnels,
            "decimate_ratio": s.decimate_ratio,
            "history": self.history_log(),
        })
    }

    /// The save target the Save card's three fields make (`crate::storage::save_target`): the
    /// project folder or bundle file created inside the folder under the name.
    pub(crate) fn save_target_field(&self) -> PathBuf {
        crate::storage::save_target(&self.settings.save_folder, &self.settings.save_name, self.settings.save_bundle)
    }

    /// The folder a direct save of a never-saved project writes into: the preferences' last save
    /// folder while its drive is there, else `Documents/ScanCraft`.
    pub(crate) fn default_save_folder(&self) -> PathBuf {
        self.prefs.default_save_folder()
    }

    /// The target a direct save of a named, never-saved project writes: the default folder under
    /// the project's name, in the default form set in Settings, else the last save's form.
    pub(crate) fn default_save_target(&self) -> PathBuf {
        let form = self.prefs.default_project_bundle.or(self.prefs.last_save_bundle).unwrap_or(false);
        crate::storage::save_target(&self.default_save_folder().display().to_string(), &self.project.name, form)
    }

    /// The app bar's Save button: a project with a place saves there at once, a named project
    /// that was never saved writes to the default place (the conflict question asks when
    /// something else is there already, and nothing is overwritten), and a project without a
    /// name opens the Save card.
    pub fn save_button(&mut self) {
        // The click comes before the tab's edit sees that it lost the keyboard: what was typed
        // there is the project's name first (it was saved under the old one, and the typed name
        // was gone). A refused name keeps its field and reason, and nothing is saved.
        if self.tab_rename.is_some() && !self.accept_tab_rename() {
            return;
        }
        if let Some(path) = self.project.path.clone() {
            self.save_project(path);
        } else if self.project.named {
            let target = self.default_save_target();
            self.save_project(target);
        } else {
            self.open_tool(Tool::SaveProject);
        }
    }

    /// Fills the Save card's three fields from the project: its place, the free place proposed
    /// for it, or its name in the default folder.
    pub(crate) fn init_save_fields(&mut self) {
        let at = self.project.path.clone().or_else(|| self.project.proposed.as_ref().map(|(_, free)| free.clone()));
        match at {
            Some(p) => self.set_save_fields_from(&p),
            None => {
                self.settings.save_folder = self.default_save_folder().display().to_string();
                self.settings.save_name = self.project.name.clone();
                self.settings.save_bundle = self.prefs.default_project_bundle.or(self.prefs.last_save_bundle).unwrap_or(false);
            }
        }
    }

    /// The folder and form of a save from the card become the last-choice default for the next
    /// new project — unless a default is set in Settings, which a single save never overwrites
    /// (while none is set, the last choice is kept as before).
    pub(crate) fn note_card_save_saved(&mut self, path: &std::path::Path) {
        if !std::mem::take(&mut self.save_from_card) {
            return;
        }
        if self.prefs.default_project_folder.is_none() {
            self.prefs.last_save_folder = path.parent().map(std::path::Path::to_path_buf);
        }
        if self.prefs.default_project_bundle.is_none() {
            self.prefs.last_save_bundle = Some(scancraft_io::project::has_extension(path, scancraft_io::project::BUNDLE_EXTENSION));
        }
        self.save_prefs();
    }

    /// Fills the Save card's three fields from a place (a project folder or a bundle file): its
    /// parent into Save in, its name into Name, its form into Save as.
    pub(crate) fn set_save_fields_from(&mut self, place: &std::path::Path) {
        let bundle = scancraft_io::project::has_extension(place, scancraft_io::project::BUNDLE_EXTENSION);
        let name = if bundle { place.file_stem() } else { place.file_name() }.map(|n| n.to_string_lossy().into_owned()).unwrap_or_else(|| self.project.name.clone());
        self.settings.save_folder = place.parent().map(|p| p.display().to_string()).unwrap_or_default();
        self.settings.save_name = name;
        self.settings.save_bundle = bundle;
    }

    /// Proposes `free` beside `beside` in the Save card (the conflict question's Save As…, a
    /// read-only or recovered copy): the free name into Name, its folder into Save in, and
    /// remembers it as proposed ([`ProjectInfo::proposed`]).
    pub(crate) fn set_proposed_place(&mut self, beside: &std::path::Path, free: &std::path::Path) {
        self.set_save_fields_from(free);
        self.project.proposed = Some((beside.to_path_buf(), free.to_path_buf()));
    }

    /// Save Project into `target`: a project folder, or a bundle when `target` ends in
    /// `.scancraftz`. Saving where the project already is writes it there (a bundle tab: into its
    /// working folder, then back into the bundle). Saving anywhere else moves the tab there
    /// (Save As Project Folder, Save as Bundle…): the new place is locked, the old one unlocked,
    /// and a bundle's old working folder removed. The project is named after the folder or file.
    ///
    /// When the project file or bundle was changed by someone else since it was opened or last
    /// saved here, or the target holds another project, nothing is saved: the conflict question
    /// (`save_conflict`) asks first.
    pub fn save_project(&mut self, target: PathBuf) {
        self.save_project_with(target, false);
    }

    /// The conflict question's Save Anyway: saves over the version someone else saved.
    pub fn save_anyway(&mut self) {
        let Some(conflict) = self.save_conflict.take() else { return };
        // (The question holds the tabs, so this is a last guard; a never-saved project has no path.)
        if self.project.path != conflict.from {
            self.save_refused("Not saved: the project shown is no longer the one asked about".into());
            return;
        }
        self.save_project_with(conflict.target, true);
    }

    /// The conflict question's Save As…: the Save Project card, proposing a free name beside the
    /// changed project (both versions are kept).
    pub fn save_conflict_as(&mut self) {
        let Some(conflict) = self.save_conflict.take() else { return };
        self.open_tool(Tool::SaveProject);
        self.propose_beside(&conflict.target);
        self.say(Tone::Normal, "Choose where to save this version, then Save");
    }

    /// Fills the Save card with a free name beside `path` (`X (2)`, `X (2).scancraftz`, …) and
    /// remembers it as proposed ([`ProjectInfo::proposed`]).
    fn propose_beside(&mut self, path: &std::path::Path) {
        let free = crate::storage::free_sibling(path);
        self.set_proposed_place(path, &free);
    }

    /// The conflict question's Cancel: nothing is saved (a close, a quit or a Save All waiting for
    /// the save stops too).
    pub fn cancel_save_conflict(&mut self) {
        if self.save_conflict.take().is_some() {
            self.pending_close = false;
            self.save_from_card = false;
            self.end_save_all();
            self.say(Tone::Normal, "Not saved");
        }
    }

    /// A save that did not start: as a failed one, it neither closes the tab it was for nor
    /// quits.
    pub(crate) fn save_refused(&mut self, message: String) {
        self.pending_close = false;
        self.save_from_card = false;
        if self.save_all_queue.take().is_some() {
            self.quit_confirmed = false;
        }
        self.say(Tone::Error, message);
    }

    /// Asks about a save that would replace someone else's version. A Save All on quit waits for
    /// the answer, as a tab's close does: Save Anyway and Save As… carry on with the other tabs,
    /// Cancel ends it. (It ended here before, and after Save Anyway nothing said that the other
    /// tabs were still unsaved.)
    fn ask_save_conflict(&mut self, target: PathBuf, why: String) {
        self.save_conflict = Some(crate::storage::SaveConflict { target, message: why, other_project: false, from: self.project.path.clone() });
    }

    /// Whether a save into `target`, which is not this tab's place, was stopped by the question
    /// about another project that is there already.
    fn ask_about_other_project(&mut self, target: &std::path::Path) -> bool {
        let Some(what) = crate::storage::occupied(target) else { return false };
        self.ask_save_conflict(target.to_path_buf(), what);
        if let Some(conflict) = self.save_conflict.as_mut() {
            conflict.other_project = true;
        }
        true
    }

    /// Marks a save as running. [`ProjectInfo::saving`] exists only while the save job runs: it
    /// is set here, immediately before the job starts, so every refusal and question above leaves
    /// nothing behind (a stuck `saving` blocked the tab's name edit forever).
    fn begin_saving(&mut self) {
        self.project.saving = Some(project::Saving { notes: self.project.notes.clone(), generation: self.next_generation, unfinished: self.passes.iter().any(|p| self.unfinished(p.id)) });
    }

    /// [`Self::save_project`]; `overwrite`: save even over a version someone else saved (the
    /// conflict question's Save Anyway).
    pub(crate) fn save_project_with(&mut self, target: PathBuf, overwrite: bool) {
        if let Some(why) = self.tool_blocked(Tool::SaveProject) {
            let back = if self.emptied() { self.way_back() } else { "" };
            self.save_refused(format!("Not saved: {}{}{back}", why[..1].to_lowercase(), &why[1..]));
            return;
        }
        if target.as_os_str().is_empty() {
            self.save_refused("Enter a folder or bundle file for the project".into());
            return;
        }
        let target = std::path::absolute(&target).unwrap_or(target);
        // A free name proposed earlier that is taken by now (another tab, app or computer saved
        // there meanwhile): what is there now is never replaced; the next free name is proposed.
        if let Some((beside, proposal)) = self.project.proposed.clone() {
            // Refuse only when something is really there: a project or pass data (`occupied`),
            // or an existing bundle file. An empty folder this save itself created and failed
            // to fill is tried again, not taken for another save's.
            if same_path(&proposal, &target) && target.exists() && crate::storage::occupied(&target).is_some() {
                self.propose_beside(&beside);
                self.save_refused(format!("Not saved: {} was created meanwhile by another save. The Save card now proposes {}", target.display(), self.save_target_field().display()));
                return;
            }
        }
        let as_bundle = scancraft_io::project::has_extension(&target, scancraft_io::project::BUNDLE_EXTENSION);
        if !as_bundle && target.is_file() {
            self.save_refused(format!("{} is a file: enter a folder, or a .scancraftz file to save a bundle", target.display()));
            return;
        }
        let name = if as_bundle { target.file_stem() } else { target.file_name() }.map(|n| n.to_string_lossy().to_string()).unwrap_or_else(|| self.project.name.clone());
        let input = self.save_input();
        let mut contents = self.prefs.bundle_contents;
        // Saved because the tab closes or the app quits: the only copy of the raw recordings goes
        // with the staging or working folder, so the bundle takes them whatever the settings say.
        if self.pending_close || self.save_all_queue.is_some() {
            contents.set(Item::RawRecordings, true);
        }
        let only_copy = self.project.raw_not_in_bundle;
        let mut old_dir = self.project.store.data_dir();
        // Pass folders on disk the project does not name (scanned, never saved): a save to
        // another place copies them whole, so the scan keeps the settings to replay it. A deleted
        // pass's folder is not copied: its files go into no bundle whatever the contents say.
        let deleted = self.deleted_passes();
        let unsaved_folders: Vec<u32> = self.unsaved_pass_folders().into_iter().filter(|id| !deleted.contains(id)).collect();
        // Whether this tab's project lives in a bundle's working folder (removed when the tab
        // closes or moves): there a save must not leave recordings behind without a word.
        let store_kind = if self.project.store.is_bundle() { StoreKind::Bundle } else { StoreKind::Folder };
        // Raw streams recorded before the project had a folder of its own (`ProjectInfo::staging`).
        let staging = self.project.staging.clone().filter(|d| d.is_dir());
        let n = input.passes.len();
        let passes = format!("{n} pass{}", if n == 1 { "" } else { "es" });
        if as_bundle {
            if let Store::Bundle { work, dir } = &self.project.store {
                // A bundle tab: into its working folder, then back into this or another bundle.
                let (work, dir) = (work.clone(), dir.clone());
                // Still this tab's to write: a lock another computer took over and has let go
                // since is taken again (as a project folder's); one someone else holds now
                // refuses the save, naming them.
                let relocked = match work.lock() {
                    Ok(mut w) if same_path(w.bundle(), &target) => w.relock().map_err(|e| e.to_string()),
                    Ok(_) => Ok(()),
                    Err(_) => Err("the working folder is unavailable".to_string()),
                };
                if let Err(e) = relocked {
                    self.save_refused(format!("Could not save the bundle: {e}. {SAVE_ELSEWHERE}"));
                    return;
                }
                if !overwrite {
                    let changed = work.lock().ok().filter(|w| same_path(w.bundle(), &target) && w.bundle().exists() && w.bundle_changed()).map(|w| w.bundle().to_path_buf());
                    if let Some(bundle) = changed {
                        self.ask_save_conflict(target, format!("{} was changed by someone else since it was opened here.", bundle.display()));
                        return;
                    }
                }
                let own = work.lock().is_ok_and(|w| same_path(w.bundle(), &target));
                if !own && !overwrite && self.ask_about_other_project(&target) {
                    return;
                }
                self.begin_saving();
                self.spawn_job("Saving the bundle", move || {
                    let saved = (|| -> Result<(scancraft_io::bundle::BundleReport, Option<String>, Vec<RawRename>), String> {
                        require_recordings_final(input.wait_for_recordings(RECORDING_FLUSH))?;
                        // An interrupted save is settled first (the working folder is this tab's
                        // own): a recorded swap is finished, anything else is set aside.
                        let recovery = recover_save(&dir)?;
                        let staged_raw = match require_raw_staged(staging.as_deref(), &dir, true) {
                            Ok(r) => r,
                            Err(e) => return Err(with_recovery(e, &recovery)),
                        };
                        let write_note = match input.write(name.clone(), &dir, None, &staged_raw.renames) {
                            Ok(n) => join_notice(recovery, n),
                            Err(e) => {
                                // Findings 6 and A: a failed save leaves none of this attempt's
                                // recordings behind — unless its record is kept, whose swap a
                                // later open may finish (the originals stay in staging either way).
                                remove_staged_unless_record_kept(&staged_raw, &[], &dir);
                                return Err(with_recovery(e, &recovery));
                            }
                        };
                        let mut work = work.lock().map_err(|_| "the working folder is unavailable".to_string())?;
                        // Save keeps everything the bundle holds (the working folder, its only
                        // other copy, goes when the tab closes) and adds what the settings ask
                        // for; Save as Bundle… writes what the settings ask for.
                        let report = if same_path(work.bundle(), &target) {
                            let keep = work.held_contents().union(&contents);
                            if overwrite {
                                work.save_overwriting(&keep)
                            } else {
                                work.save(&keep)
                            }
                        } else {
                            work.save_as(&target, &contents)
                        };
                        // Point 1 (run 6): the bundle write fails after `input.write` succeeded —
                        // the settle's warning (in `write_note`) goes with the error, not lost.
                        let report = report.map_err(|e| with_recovery(e.to_string(), &write_note))?;
                        let finished = staging.as_deref().and_then(|st| staging_note(st, finish_raw_move(st, &dir, &staged_raw.renames)));
                        Ok((report, join_notes([write_note, finished]), staged_raw.renames))
                    })();
                    match saved {
                        Ok((report, note, raw_renames)) => JobResult::Saved { message: format!("{}{}", bundle_message(&passes, &report), note.unwrap_or_default()), path: target, name, store: None, raw_renames },
                        Err(e) => JobResult::Failed(format!("Could not save the bundle: {e}")),
                    }
                });
            } else {
                // Save as Bundle… of a project folder or a new project: a new working folder.
                if !overwrite && self.ask_about_other_project(&target) {
                    return;
                }
                let root = self.prefs.work_root();
                self.begin_saving();
                self.spawn_job("Saving the bundle", move || {
                    if let Err(e) = require_recordings_final(input.wait_for_recordings(RECORDING_FLUSH)) {
                        return JobResult::Failed(format!("Could not save the bundle: {e}"));
                    }
                    let mut work = match WorkFolder::create(&target, &root) {
                        Ok(w) => w,
                        Err(e) => return JobResult::Failed(format!("Could not save the bundle: {e}")),
                    };
                    let saved = (|| {
                        // Stage the recordings before the project file, which is renamed last.
                        // Their staging originals stay until the bundle itself has been written.
                        let staged_raw = require_raw_staged(staging.as_deref(), work.dir(), true)?;
                        let write_note = match input.write(name.clone(), work.dir(), old_dir.as_deref(), &staged_raw.renames) {
                            Ok(n) => n,
                            Err(e) => {
                                // Findings 6 and A: a failed save leaves none of this attempt's
                                // recordings behind — unless its record is kept, whose swap a
                                // later open may finish (the originals stay in staging either way).
                                remove_staged_unless_record_kept(&staged_raw, &[], work.dir());
                                return Err(e);
                            }
                        };
                        // From now on the folder holds the project (for a new one, its only copy
                        // on disk): a crash while the bundle is written leaves it recoverable.
                        work.project_written().map_err(|e| e.to_string())?;
                        // The raw recordings the app does not hold, only when the bundle takes them
                        // (or this tab has their only copy: closing it asks about them then). The
                        // old folder of a folder tab stays where it is, so recordings that cannot
                        // be copied from there do not stop the save: the message says so.
                        // The pass folders the project does not name (scanned, never saved) go
                        // whole, so the scan keeps its capture record and calibration.
                        let mut copy_note = None;
                        if let Some(old) = &old_dir {
                            if let Err(e) = workdir::copy_pass_folders(old, work.dir(), &unsaved_folders) {
                                if store_kind == StoreKind::Folder {
                                    log::warn!("the never-saved pass folders of {} were not copied into the bundle: {e}", old.display());
                                    copy_note = Some(format!(" · the never-saved scans were not copied from {} ({e}); they stay there", old.display()));
                                } else {
                                    return Err(copy_failed(&e, work.dir(), true));
                                }
                            }
                        }
                        if let (Some(old), true) = (&old_dir, contents.includes(Item::RawRecordings) || only_copy) {
                            match workdir::copy_item_files(old, work.dir(), Item::RawRecordings) {
                                Ok(_) => {}
                                Err(e) if store_kind == StoreKind::Folder => {
                                    log::warn!("the raw recordings of {} were not copied into the bundle: {e}", old.display());
                                    let msg = format!(" · the raw recordings were not copied from {} ({e}); they stay there", old.display());
                                    copy_note = Some(copy_note.map_or(msg.clone(), |n| format!("{n}{msg}")));
                                }
                                Err(e) => return Err(copy_failed(&e, work.dir(), true)),
                            }
                        }
                        let note = join_notes([copy_note, write_note]);
                        let report = work.save(&contents).map_err(|e| e.to_string())?;
                        // Only a complete bundle lets the staging originals go. If this finish
                        // fails, JobResult::Saved keeps the staging folder and says to save again.
                        let finished = staging.as_deref().and_then(|st| staging_note(st, finish_raw_move(st, work.dir(), &staged_raw.renames)));
                        Ok((report, join_notes([note, finished]), staged_raw.renames))
                    })();
                    match saved {
                        Ok((report, note, raw_renames)) => JobResult::Saved { message: format!("{}{}", bundle_message(&passes, &report), note.unwrap_or_default()), path: target, name, store: Some(Store::bundle(work)), raw_renames },
                        Err(e) => {
                            // Once the project file is written, this folder can hold the only copy
                            // of a new scan. Keep it for recovery; only an incomplete folder (no
                            // project file yet) may be removed. Dropping `work` releases its lock
                            // but deliberately leaves a complete folder on disk.
                            let work_dir = work.dir().to_path_buf();
                            let kept = if work.state().complete {
                                format!(" · the project files stay in {}; nothing was deleted", work_dir.display())
                            } else {
                                match work.close() {
                                    Ok(()) => String::new(),
                                    Err(close) => format!(" · the working folder {} stays ({close})", work_dir.display()),
                                }
                            };
                            JobResult::Failed(format!("Could not save the bundle: {e}{kept}"))
                        }
                    }
                });
            }
            return;
        }
        // Never into the working folders (closing a bundle tab removes its working folder), also
        // those under an earlier root.
        if let Some(root) = self.prefs.work_roots().into_iter().find(|root| target.starts_with(root) || std::path::absolute(root).is_ok_and(|r| target.starts_with(r))) {
            self.save_refused(format!("{} is where opened bundles are unpacked: choose another folder", root.display()));
            return;
        }
        // A project folder: locked first unless it is this tab's folder already.
        let mut set_aside = None;
        let (lock, seen) = if self.project.store.is_folder(&target) {
            // This tab's folder: still locked by this tab (a lock broken by another computer that
            // has since let go is taken again; one held by someone else refuses the save), and
            // not saved by someone else meanwhile.
            let Store::Folder { lock, seen } = &mut self.project.store else { unreachable!("is_folder") };
            if !lock.is_held() {
                match LockFile::lock_project(&target) {
                    Ok(again) => *lock = again,
                    Err(e) => {
                        self.save_refused(format!("Could not save the project: {e}. {SAVE_ELSEWHERE}"));
                        return;
                    }
                }
            }
            let seen = seen.clone();
            let recorded = seen.lock().ok().and_then(|s| *s);
            if !overwrite {
                if let Err(scancraft_io::IoError::Conflict(why)) = scancraft_io::project::check_unchanged(&target, recorded) {
                    self.ask_save_conflict(target, why);
                    return;
                }
            }
            (None, Some(seen))
        } else {
            let lock_target = || std::fs::create_dir_all(&target).map_err(scancraft_io::IoError::from).and_then(|_| LockFile::lock_project(&target));
            let mut locked = lock_target();
            // Nobody has it open. Another project there: asked about first; Save Anyway keeps it
            // under a free name beside this one (its recordings and pass data must not mix).
            if locked.is_ok() && crate::storage::occupied(&target).is_some() {
                drop(locked);
                // (Renaming it would take an open project inside it along.)
                if let Some(inside) = self.open_project_inside(&target) {
                    self.save_refused(format!("Not saved: {} holds another project and also {}, which is open. Choose another folder", target.display(), inside.display()));
                    return;
                }
                if !overwrite && self.ask_about_other_project(&target) {
                    return;
                }
                let aside = crate::storage::free_sibling(&target);
                if let Err(e) = std::fs::rename(&target, &aside) {
                    self.save_refused(format!("Not saved: the project in {} could not be renamed ({e}). {SAVE_ELSEWHERE}", target.display()));
                    return;
                }
                // (A read-only tab may have read that very project: all tabs, parked ones too.)
                self.project.store.source_moved(&target, &aside);
                for tab in &mut self.tabs {
                    tab.project.store.source_moved(&target, &aside);
                }
                old_dir = self.project.store.data_dir();
                set_aside = Some(format!(" · the project that was there is now {}", aside.display()));
                locked = lock_target();
            }
            match locked {
                Ok(lock) => (Some(lock), None),
                Err(e) => {
                    self.save_refused(format!("Could not save the project: {e}{}", set_aside.unwrap_or_default()));
                    return;
                }
            }
        };
        let set_aside = set_aside.unwrap_or_default();
        self.begin_saving();
        self.spawn_job("Saving the project", move || {
            let saved = (|| {
                require_recordings_final(input.wait_for_recordings(RECORDING_FLUSH))?;
                // An interrupted save is settled first (the folder is locked by this tab or this
                // job), before anything is copied in.
                let recovery = recover_save(&target)?;
                // From a bundle (or another folder): bring the files the app does not hold. First, so
                // that a save that fails leaves nothing there that looks like another project.
                // A folder tab keeps its old folder (it stays where it is), so recordings that
                // cannot be copied from there (the drive gone, one unreadable, no room) do not
                // stop the save: the project is written and the message says which recordings are
                // missing and where they were. A bundle tab's working folder is removed after the
                // save, so there the copy must succeed.
                let from_bundle = matches!(store_kind, StoreKind::Bundle);
                let (copied, note): (Vec<PathBuf>, Option<String>) = match (&lock, &old_dir) {
                    (Some(_), Some(old)) => {
                        // First the pass folders the project does not name (scanned, never
                        // saved): whole, so the scan keeps its capture record and calibration.
                        let mut all = Vec::new();
                        let mut note: Option<String> = None;
                        match workdir::copy_pass_folders(old, &target, &unsaved_folders) {
                            Ok(c) => all = c,
                            Err(e) if !from_bundle => {
                                log::warn!("the never-saved pass folders of {} were not copied to {}: {e}", old.display(), target.display());
                                note = Some(format!(" · the never-saved scans were not copied from {} ({e}); they stay there", old.display()));
                            }
                            Err(e) => return Err(with_recovery(copy_failed(&e, &target, false), &recovery)),
                        }
                        match workdir::copy_item_files(old, &target, Item::RawRecordings) {
                            Ok(mut c) => {
                                all.append(&mut c);
                                (all, note)
                            }
                            Err(e) if !from_bundle => {
                                log::warn!("the raw recordings of {} were not copied to {}: {e}", old.display(), target.display());
                                let msg = format!(" · the raw recordings were not copied from {} ({e}); they stay there", old.display());
                                (all, Some(note.map_or(msg.clone(), |n| format!("{n}{msg}"))))
                            }
                            Err(e) => return Err(with_recovery(copy_failed(&e, &target, false), &recovery)),
                        }
                    }
                    _ => (Vec::new(), None),
                };
                // Recorded before the project had a folder: staged BEFORE the project file, so
                // that file is still renamed last. A stop or a failed write leaves every original
                // in staging; the next save, including Save As elsewhere, can stage it again.
                let staged_raw = match require_raw_staged(staging.as_deref(), &target, false) {
                    Ok(r) => r,
                    Err(e) => {
                        workdir::remove_copies(&copied);
                        return Err(with_recovery(e, &recovery));
                    }
                };
                let write_note = match input.write(name.clone(), &target, old_dir.as_deref(), &staged_raw.renames) {
                    Ok(n) => join_notice(recovery, n),
                    Err(e) => {
                        // Findings 6 and A: a failed save leaves nothing of this attempt behind —
                        // unless its record is kept, whose swap a later open may finish (the
                        // originals stay in staging; the live capture record is put back by
                        // SaveInput::write).
                        remove_staged_unless_record_kept(&staged_raw, &copied, &target);
                        return Err(with_recovery(e, &recovery));
                    }
                };
                // The project is complete only now: identical destinations let the sources go.
                let finished = staging.as_deref().and_then(|st| staging_note(st, finish_raw_move(st, &target, &staged_raw.renames)));
                Ok::<_, String>((join_notes([note, write_note, finished]), staged_raw.renames))
            })();
            match saved {
                Ok((note, raw_renames)) => {
                    // What the project file is now: the next save checks nobody else saved since.
                    let stamp = scancraft_io::project::project_file_stamp(&target);
                    if let Some(Ok(mut s)) = seen.as_ref().map(|s| s.lock()) {
                        *s = stamp;
                    }
                    JobResult::Saved { message: format!("Saved {passes} to {}{set_aside}{}", target.display(), note.unwrap_or_default()), path: target, name, store: lock.map(|l| Store::folder(l, stamp)), raw_renames }
                }
                Err(e) => JobResult::Failed(format!("Could not save the project: {e}{set_aside}")),
            }
        });
    }

    /// The tab that has `path` open (its project folder or bundle).
    pub fn tab_with_path(&self, path: &std::path::Path) -> Option<usize> {
        self.tab_labels().iter().position(|t| t.path.as_deref().is_some_and(|p| same_path(p, path)))
    }

    /// Opens a project folder, project file or bundle in a new tab (or in the current one when it
    /// is empty). A project that is open in a tab already is switched to. The project is locked
    /// while open. One open in another app on this computer is refused; one open on another
    /// computer is asked about (`lock_prompt`: Take Over, Open Read-Only or Cancel), and so is one held
    /// by a ScanCraft on this computer that cannot be looked at (another Windows user's): the same
    /// question with Take Over disabled. A lock left by a ScanCraft that has ended (also one whose
    /// process id another program has taken since) is taken over, and the status says so. A bundle is unpacked
    /// into a working folder (under the working-folder root) and the tab works there.
    pub fn open_project(&mut self, path: PathBuf) {
        // A waiting result does not hold the tabs: the project gets a tab of its own and the
        // result stays with its tab. A job, a capture, a dialog or a question still does.
        if self.tabs_held().is_some() {
            return;
        }
        let Some(target) = OpenTarget::of(&path) else {
            let why = scancraft_io::project::locate(&path).err().map(|e| e.to_string()).unwrap_or_else(|| format!("{} is not a ScanCraft project", path.display()));
            self.say(Tone::Error, format!("Could not open the project: {why}"));
            return;
        };
        if let Some(i) = self.tab_with_path(target.path()) {
            // (Also when more opens wait in the queue.)
            if self.show_tab(i) {
                self.say(Tone::Normal, format!("{} is already open", self.project.name));
            }
            return;
        }
        match LockFile::lock_project(target.path()) {
            Ok(lock) => self.open_locked(target, lock),
            Err(scancraft_io::IoError::Locked { owner: Some(owner), .. }) if owner.lock_question_applies() => {
                self.lock_prompt = Some(crate::storage::LockPrompt { target, owner: *owner });
            }
            Err(e) => self.say(Tone::Error, format!("Could not open the project: {e}")),
        }
    }

    /// The stage that fits the open project: Mesh when it has a mesh or a merged model, Align when
    /// several passes are placed, Clean for passes still to clean; `None` for an empty project.
    pub(crate) fn stage_for_project(&self) -> Option<Stage> {
        if self.mesh.is_some() || self.merged.is_some() {
            Some(Stage::Mesh)
        } else if self.passes.iter().filter(|p| p.meta.alignment.is_placed()).count() >= 2 {
            Some(Stage::Align)
        } else if !self.passes.is_empty() {
            Some(Stage::Clean)
        } else {
            None
        }
    }

    /// Opens `target` with its lock taken.
    fn open_locked(&mut self, target: OpenTarget, lock: LockFile) {
        // Never silently: a lock taken from an ended ScanCraft (or, after the question, from
        // another computer) is named in the status.
        let notice = lock.replaced().map(|o| format!("its lock was taken over from {}", o.describe()));
        match target {
            OpenTarget::Bundle(bundle) => {
                let root = self.prefs.work_root();
                self.spawn_job("Opening the bundle", move || {
                    let work = match WorkFolder::open_with_lock(&bundle, &root, lock) {
                        Ok(w) => w,
                        Err(e) => return JobResult::Failed(format!("Could not open the bundle: {e}")),
                    };
                    // An interrupted save is settled first (the working folder is locked and ours).
                    let recovery = match recover_save(work.dir()) {
                        Ok(r) => r,
                        Err(e) => {
                            // Do not close (remove) the working folder: it holds the unsettled files.
                            return JobResult::Failed(e);
                        }
                    };
                    match read_opened(work.dir()) {
                        Ok(mut opened) => {
                            opened.path = bundle;
                            opened.store = Store::bundle(work);
                            opened.notice = join_notice(notice, recovery);
                            JobResult::Opened(Box::new(opened))
                        }
                        Err(e) => {
                            let _ = work.close();
                            JobResult::Failed(format!("Could not open the bundle: {e}{}", recovery.as_deref().map(|m| format!(" · {m}")).unwrap_or_default()))
                        }
                    }
                });
            }
            OpenTarget::Folder(dir) => {
                self.spawn_job("Opening the project", move || {
                    // An interrupted save is settled first (the lock is held: no save runs here):
                    // a recorded swap is finished, anything else is set aside; a folder of a
                    // program that may still be running, or a swap that cannot be finished,
                    // refuses with one plain sentence and touches nothing.
                    let recovery = match recover_save(&dir) {
                        Ok(r) => r,
                        Err(e) => return JobResult::Failed(e),
                    };
                    // Taken after recovery and before reading: a roll-forward can create the
                    // project file, and the next save must compare against that new file.
                    let seen = scancraft_io::project::project_file_stamp(&dir);
                    match read_opened(&dir) {
                        Ok(mut opened) => {
                            opened.store = Store::folder(lock, seen);
                            opened.notice = join_notice(notice, recovery);
                            JobResult::Opened(Box::new(opened))
                        }
                        Err(e) => JobResult::Failed(format!("Could not open the project: {e}{}", recovery.as_deref().map(|m| format!(" · {m}")).unwrap_or_default())),
                    }
                });
            }
        }
    }

    /// The lock question's message: who has the project, and what each answer does.
    pub fn lock_prompt_message(&self) -> String {
        let Some(p) = &self.lock_prompt else { return String::new() };
        if !p.owner.may_be_taken_over() {
            return format!(
                "{} is in use by {}.\nA ScanCraft process with that id runs on this computer but cannot be checked (probably another Windows user's), so Take Over is not offered: if both saved, one would lose its changes. Open Read-Only opens a copy here; Save then asks for a new place. If ScanCraft is not running, delete {}.",
                p.target.path().display(),
                p.owner.describe(),
                LockFile::path_for(p.target.path()).display()
            );
        }
        format!(
            "{} is in use by {}.\nTake Over only if that ScanCraft is no longer running or has the project open by mistake: if both save, one loses its changes. Open Read-Only opens a copy here; Save then asks for a new place.",
            p.target.path().display(),
            p.owner.describe()
        )
    }

    /// Whether the lock question's Take Over is offered: only for a holder on another computer
    /// (never for a ScanCraft on this one, which cannot be looked at but may well be running).
    pub fn lock_prompt_take_over_allowed(&self) -> bool {
        self.lock_prompt.as_ref().is_some_and(|p| p.owner.may_be_taken_over())
    }

    /// The lock question's Take Over: takes the lock from the holder shown (refused when someone
    /// else holds it by now) and opens the project.
    pub fn take_over_and_open(&mut self) {
        if !self.lock_prompt_take_over_allowed() {
            return;
        }
        let Some(p) = self.lock_prompt.take() else { return };
        if self.tabs_held().is_some() {
            return;
        }
        match LockFile::take_over_from(&LockFile::path_for(p.target.path()), &p.owner) {
            Ok(lock) => self.open_locked(p.target, lock),
            Err(e) => self.say(Tone::Error, format!("Could not take over the project: {e}")),
        }
    }

    /// The lock question's Open Read-Only: reads the project without its lock into a tab with
    /// no place on disk (a bundle through an unpacked copy under the working-folder root, kept
    /// until the tab closes or is saved elsewhere). Nothing is written where it is; Save asks for
    /// a new place and brings the raw recordings and the fields of later versions along.
    pub fn open_read_only(&mut self) {
        let Some(p) = self.lock_prompt.take() else { return };
        if self.tabs_held().is_some() {
            return;
        }
        match p.target {
            OpenTarget::Bundle(bundle) => {
                let root = self.prefs.work_root();
                self.spawn_job("Opening a read-only copy", move || {
                    let copy = match workdir::UnpackedCopy::unpack(&bundle, &root) {
                        Ok(c) => c,
                        Err(e) => return JobResult::Failed(format!("Could not open the bundle: {e}")),
                    };
                    // The copy stays while the tab is open: a save to a new place takes the raw
                    // recordings and the fields of later versions from it.
                    match read_opened(copy.dir()) {
                        Ok(mut opened) => {
                            opened.path = bundle.clone();
                            opened.store = Store::read_only_bundle(bundle, copy);
                            opened.read_only = true;
                            JobResult::Opened(Box::new(opened))
                        }
                        Err(e) => JobResult::Failed(format!("Could not open the bundle: {e}")),
                    }
                });
            }
            OpenTarget::Folder(dir) => {
                self.spawn_job("Opening a read-only copy", move || {
                    // Read-only changes nothing on the disk: an interrupted save is only looked
                    // at. Where nothing was replaced yet the old state is read as it lies; where
                    // the files are partly in place the open refuses in one plain sentence instead
                    // of showing a mix (opening normally finishes the save).
                    let before = match read_only_fingerprint(&dir) {
                        Ok(before) => before,
                        Err(e) => return JobResult::Failed(format!("Could not open the project read-only: {e}; nothing on disk was changed")),
                    };
                    let inspection = scancraft_io::fsutil::inspect_save_folders_read_only(&dir);
                    let notice = match &inspection {
                        scancraft_io::fsutil::ReadOnlySave::Open => None,
                        scancraft_io::fsutil::ReadOnlySave::OpenWithNotice(n) => Some(n.clone()),
                        scancraft_io::fsutil::ReadOnlySave::Refuse(m) => {
                            return JobResult::Failed(format!("Could not open the project read-only: {m}; nothing on disk was changed"))
                        }
                    };
                    let opened = read_opened(&dir);
                    // Inspection and reading are separate and hold no lock (read-only must not
                    // write one). Compare the contents as well as the inspection: a writer that
                    // changed the state meanwhile invalidates what was read, even when the project
                    // file kept its size and its coarse modification time.
                    let after = match read_only_fingerprint(&dir) {
                        Ok(after) => after,
                        Err(e) => return JobResult::Failed(format!("Could not open the project read-only: {e}; nothing on disk was changed, so open it again")),
                    };
                    if before != after || inspection != scancraft_io::fsutil::inspect_save_folders_read_only(&dir) {
                        return JobResult::Failed(
                            "Could not open the project read-only: the project changed while it was being opened; nothing on disk was changed, so open it again".into(),
                        );
                    }
                    match opened {
                        Ok(mut opened) => {
                            opened.store = Store::read_only_folder(dir);
                            opened.read_only = true;
                            opened.notice = join_notice(opened.notice, notice);
                            JobResult::Opened(Box::new(opened))
                        }
                        Err(e) => JobResult::Failed(format!("Could not open the project: {e}")),
                    }
                });
            }
        }
    }

    /// Opens a working folder left behind by a crash as a tab with its unsaved changes (Save
    /// writes them into its bundle). When the bundle's folder is gone or its drive cannot be
    /// reached, nothing can be locked beside it: the folder opens as a recovered copy instead,
    /// which nothing writes into and which Save puts in a new place; the folder itself stays
    /// (listed again at the next start, where it can be discarded once saved elsewhere).
    pub fn recover_project(&mut self, dir: PathBuf) {
        if self.tabs_held().is_some() {
            return;
        }
        self.spawn_job("Recovering unsaved work", move || {
            if let Some(state) = std::fs::read(dir.join(workdir::STATE_FILE)).ok().and_then(|b| serde_json::from_slice::<workdir::WorkState>(&b).ok()) {
                let now = bundle_now(&state);
                if matches!(now, BundleNow::FolderGone | BundleNow::Unreachable) {
                    return recover_as_copy(&dir, &state, now);
                }
            }
            let work = match WorkFolder::recover(&dir) {
                Ok(w) => w,
                Err(e) => return JobResult::Failed(format!("Could not recover {}: {e}", dir.display())),
            };
            // An interrupted save is settled first (the recovered working folder is ours alone).
            let recovery = match recover_save(work.dir()) {
                Ok(r) => r,
                Err(e) => {
                    // The folder stays listed for another recovery; it is not closed or removed.
                    return JobResult::Failed(e);
                }
            };
            // A folder recovered although its project was never marked written (the app ended
            // between the save's record and that call) is marked now that the save is settled.
            let mut work = work;
            if !work.state().complete {
                if let Err(e) = work.project_written() {
                    return JobResult::Failed(format!("Could not recover {}: {e}", dir.display()));
                }
            }
            let missing = !work.bundle().exists();
            match read_opened(work.dir()) {
                Ok(mut opened) => {
                    opened.path = work.bundle().to_path_buf();
                    opened.store = Store::bundle(work);
                    opened.recovered = true;
                    opened.notice = join_notice(
                        missing.then(|| "its bundle file was missing: Save writes it again".to_string()),
                        recovery,
                    );
                    JobResult::Opened(Box::new(opened))
                }
                // The folder stays (listed again at the next start).
                Err(e) => JobResult::Failed(format!("Could not recover {}: {e}", dir.display())),
            }
        });
    }

    /// A request of a later start ([`crate::single_instance`]): open its project, or say why it
    /// was refused or which of its options were not used. With a project those options are
    /// named with the messages of its open ([`ScanCraftApp::carried_note`]), which would
    /// otherwise replace them at once.
    pub fn take_handover(&mut self, handover: crate::single_instance::Handover) {
        use crate::single_instance::{ignored_message, Handover};
        match handover {
            Handover::Open(p) => self.request_open(OpenRequest::Path(p)),
            Handover::Refused { path, why } => self.say(Tone::Error, format!("Could not open {path}: {why}")),
            Handover::Ignored { options, project: true } => self.carried_note = Some(ignored_message(&options, true)),
            Handover::Ignored { options, project: false } => self.say(Tone::Warning, ignored_message(&options, false)),
            Handover::Focus => {}
        }
    }

    /// The lock question's Cancel: nothing is opened.
    pub fn cancel_lock_prompt(&mut self) {
        if self.lock_prompt.take().is_some() {
            self.say(Tone::Normal, "Not opened");
        }
    }

    /// Opens (or recovers) a project now, or once the running operation has finished.
    pub fn request_open(&mut self, request: OpenRequest) {
        // A project opened (or asked to open) while Save All waits ends the quit: the user did
        // something else. It says nothing and the tabs stay as they are.
        self.end_save_all();
        // The condition the Open button is enabled under: nothing holds the tabs, and no import
        // waits ahead of this open (files held back for this tab would land in the newly opened
        // one). A waiting result does not hold the tabs: the project gets a tab of its own.
        if self.tabs_held().is_none() && self.pending_imports.is_empty() && self.pending_open.is_empty() {
            match request {
                OpenRequest::Path(p) => self.open_project(p),
                OpenRequest::Recover(d) => self.recover_project(d),
            }
        } else {
            let name = match &request {
                OpenRequest::Path(p) | OpenRequest::Recover(p) => p.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default(),
            };
            self.pending_open.push_back(request);
            // Name what the open waits for: the operation or question holding the tabs, or the
            // imports queued ahead of it — which wait for a decision themselves when one waits.
            let why = self
                .tabs_held()
                .map(str::to_owned)
                .or_else(|| (!self.pending_imports.is_empty()).then(|| self.result_first().unwrap_or("Wait for the imports to finish").to_string()))
                .unwrap_or_else(|| "Wait for the open ahead of it".to_string());
            self.say(Tone::Normal, format!("{name} opens later: {why}"));
        }
    }

    /// At start: the working folders that a crashed ScanCraft left behind, under the
    /// working-folder root and the earlier ones (an earlier root with nothing left in it is
    /// forgotten). Those with nothing to recover (no changed files since the last save, whether or
    /// not the bundle was changed by someone else meanwhile) and stopped removals are removed at
    /// once, except when the bundle file is missing, cannot be reached or is older than the
    /// folder's last save: then the folder may be the only copy and is asked about. The others
    /// are put to the user in one question (`recovery`), one entry per bundle (several folders of
    /// one bundle: `recovery_more`). Folders of a running ScanCraft and folders that are not
    /// working folders are left alone.
    pub fn check_leftovers(&mut self) {
        use scancraft_io::workdir::LeftoverStatus as S;
        let mut ask = Vec::new();
        let mut emptied = Vec::new();
        let mut bundles = std::collections::HashMap::new();
        for root in self.prefs.work_roots() {
            for l in workdir::leftovers(&root) {
                // How its bundle stands, looked at once (the question shows the result every
                // frame).
                let now = match (&l.status, &l.state) {
                    (S::Orphaned { .. }, Some(s)) => Some(bundle_now(s)),
                    _ => None,
                };
                match &l.status {
                    S::InUse(_) => {}
                    // Nothing changed in it since the last save: nothing to recover, whether or not
                    // the bundle file was changed meanwhile (that bundle holds the last save or a
                    // newer one). A bundle that is missing, cannot be reached or is older than
                    // the last save may have lost it: then the folder is the copy, asked about.
                    S::Orphaned { changed, .. } if changed.is_empty() && now.is_none_or(|n| matches!(n, BundleNow::Same | BundleNow::Changed)) && !workdir::holds_save_data(&l.dir) => discard_quietly(&l.dir),
                    S::Closing if !workdir::holds_save_data(&l.dir) => discard_quietly(&l.dir),
                    // Not a working folder (no state file): never touched.
                    S::Damaged(_) if !l.dir.join(workdir::STATE_FILE).is_file() => {}
                    _ => {
                        if let Some(n) = now {
                            bundles.insert(l.dir.clone(), n);
                        }
                        ask.push(l);
                    }
                }
            }
            if workdir::leftovers(&root).is_empty() {
                emptied.push(root);
            }
        }
        let before = self.prefs.past_work_roots.len();
        self.prefs.past_work_roots.retain(|p| !emptied.iter().any(|e| same_path(e, p)));
        if self.prefs.past_work_roots.len() != before {
            self.save_prefs();
        }
        let (ask, more) = group_by_bundle(ask);
        self.recovery = (!ask.is_empty()).then_some(ask);
        self.recovery_more = more;
        self.recovery_bundles = bundles;
        // Raw recordings of never-saved projects: not working folders, so listed on their own.
        self.orphan_captures = crate::app::orphaned_captures(&self.prefs.work_roots());
    }

    /// The question about recordings of never-saved projects a crash left (see
    /// `check_leftovers`).
    pub fn orphan_captures_message(&self) -> String {
        let mut lines = vec!["ScanCraft stopped while scanning a project that was never saved. Its raw recordings are still on disk:".to_string()];
        for (dir, bytes) in &self.orphan_captures {
            lines.push(format!("• {} ({})", dir.display(), scancraft_io::fsutil::format_bytes(*bytes)));
        }
        lines.push("Recover makes passes of them, each folder an unsaved project in a tab of its own. Keep leaves them for later (asked again at the next start); Delete removes them.".to_string());
        lines.join("\n")
    }

    /// Deletes the recordings of never-saved projects that a crash left.
    pub fn delete_orphan_captures(&mut self) {
        let list = std::mem::take(&mut self.orphan_captures);
        let failed: Vec<String> = list
            .iter()
            .filter(|(d, _)| !scancraft_io::workdir::holds_save_data(d))
            .filter_map(|(d, _)| std::fs::remove_dir_all(d).err().map(|e| format!("{} ({e})", d.display())))
            .collect();
        let kept = list.iter().filter(|(d, _)| scancraft_io::workdir::holds_save_data(d)).count();
        let deleted = list.len() - kept;
        if !failed.is_empty() {
            self.say(Tone::Error, format!("Could not delete {}", failed.join(", ")));
        } else if kept > 0 {
            self.say(
                Tone::Warning,
                format!("Deleted {deleted}; {kept} kept: {} a save that was interrupted", if kept == 1 { "it holds" } else { "they hold" }),
            );
        } else {
            self.say(Tone::Normal, format!("Deleted {deleted} unsaved recording folder{}", if deleted == 1 { "" } else { "s" }));
        }
    }

    /// The recovery question's message: one line per bundle. A bundle with several working
    /// folders says what each of them holds, that Open takes the newest and leaves the others for
    /// the next start, and that Discard removes all of them with their changes. Reads no file:
    /// how each bundle stands was looked at once, in [`ScanCraftApp::check_leftovers`].
    #[cfg(test)]
    pub fn recovery_message(&self) -> String {
        let (intro, items, outro) = self.recovery_parts();
        std::iter::once(intro).chain(items).chain(std::iter::once(outro)).collect::<Vec<_>>().join("\n")
    }

    /// [`Self::recovery_message`] in its parts for the question (`kit::confirm_modal_list`): the
    /// first line, one entry per bundle (the list scrolls, however many folders were left), the
    /// last line.
    pub fn recovery_parts(&self) -> (String, Vec<String>, String) {
        let Some(list) = &self.recovery else { return Default::default() };
        let intro = "ScanCraft did not close normally. It left working folders of these bundles:".to_string();
        let mut lines = Vec::new();
        let mut grouped = false;
        for l in list {
            let bundle = l.state.as_ref().and_then(|s| s.bundle.file_name()).map(|n| n.to_string_lossy().to_string()).unwrap_or_else(|| l.dir.display().to_string());
            let what = leftover_what(l, self.recovery_bundles.get(&l.dir).copied(), false);
            match self.recovery_more.get(&l.dir).filter(|o| !o.is_empty()) {
                Some(others) => {
                    grouped = true;
                    let n = others.len() + 1;
                    let rest: Vec<String> = others.iter().map(|o| leftover_what(o, self.recovery_bundles.get(&o.dir).copied(), true)).collect();
                    let changes = std::iter::once(l).chain(others).any(|o| matches!(&o.status, scancraft_io::workdir::LeftoverStatus::Orphaned { changed, .. } if !changed.is_empty()));
                    lines.push(format!(
                        "• {bundle}: {n} working folders. Open takes the newest: {what}. {} for the next start: {}. Discard removes {}{}.",
                        if others.len() == 1 { "The other stays" } else { "The others stay" },
                        rest.join("; "),
                        if n == 2 { "both".to_string() } else { format!("all {n}") },
                        if changes { ", with all their changes" } else { "" },
                    ));
                }
                None => lines.push(format!("• {bundle}: {what}")),
            }
        }
        let outro = if grouped {
            "Open opens the newest folder of each bundle as a tab, Discard removes every listed folder, Later asks again at the next start.".into()
        } else {
            "Open them as tabs to save them, discard them, or decide at the next start.".into()
        };
        (intro, lines, outro)
    }

    /// The recovery question's Open: the recoverable folders open as tabs, one after another.
    pub fn recover_leftovers(&mut self) {
        use scancraft_io::workdir::LeftoverStatus as S;
        self.recovery_more.clear();
        self.recovery_bundles.clear();
        for l in self.recovery.take().unwrap_or_default() {
            if matches!(l.status, S::Orphaned { .. }) {
                self.request_open(OpenRequest::Recover(l.dir));
            }
        }
    }

    /// The recovery question's Discard: removes every listed working folder, the other folders of
    /// a grouped bundle included.
    pub fn discard_leftovers(&mut self) {
        let mut failed = Vec::new();
        let list = self.recovery.take().unwrap_or_default();
        let mut more = std::mem::take(&mut self.recovery_more);
        self.recovery_bundles.clear();
        let mut count = 0;
        for l in &list {
            for dir in std::iter::once(l.dir.clone()).chain(more.remove(&l.dir).unwrap_or_default().into_iter().map(|o| o.dir)) {
                count += 1;
                if let Err(e) = workdir::discard(&dir) {
                    failed.push(format!("{} ({e})", dir.display()));
                }
            }
        }
        if failed.is_empty() {
            self.say(Tone::Normal, format!("Discarded {count} working folder{}", if count == 1 { "" } else { "s" }));
        } else {
            self.say(Tone::Error, format!("Could not remove {}", failed.join(", ")));
        }
    }

    /// Whether the active tab holds anything an opened project must not take the place of: passes
    /// (also one without points, kept for its raw recording), results, recordings of a scan never
    /// saved, or steps Undo can bring a scan back with.
    fn tab_used(&self) -> bool {
        self.has_geometry() || !self.passes.is_empty() || self.project.staging.is_some() || self.history.can_undo() || self.history.can_redo()
    }

    pub(super) fn install_project(&mut self, mut opened: OpenedProject) {
        // Opens into a new tab unless the current one is empty: nothing is replaced. When no tab
        // can be added now, the open goes back to the front of the queue.
        if self.tab_used() && !self.add_empty_tab() {
            let request = match std::mem::take(&mut opened.store) {
                // A recovered working folder is kept as it is (its lock let go meanwhile).
                Store::Bundle { dir, .. } if opened.recovered => OpenRequest::Recover(dir),
                // So is one opened as a recovered copy (its bundle cannot be reached).
                Store::ReadOnly { source, copy: None } if opened.recovered => OpenRequest::Recover(source),
                // A freshly unpacked one holds nothing yet: removed, and unpacked again.
                store => {
                    store.close();
                    OpenRequest::Path(opened.path.clone())
                }
            };
            self.pending_open.push_front(request);
            let why = self.tabs_held().unwrap_or("the app is free");
            self.say(Tone::Warning, format!("{} opens when possible: {why}", opened.path.display()));
            return;
        }
        // An object chosen for the empty project is not the opened one's.
        self.forget_chosen_object();
        // An empty tab's own folder or bundle (nothing unsaved in it) is let go.
        std::mem::take(&mut self.project.store).close();
        self.clear_previews();
        self.picking = None;
        self.object_picking = None;
        self.drop_ai_picking();
        self.plane_cut = None;
        self.highlight = None;
        self.passes.clear();
        self.pending_final.clear();
        // The open project's results are replaced, not invalidated, by the opened ones.
        self.merged = None;
        self.mesh = None;
        self.solid_offsets = None;
        let n = opened.passes.len();
        for mut lp in opened.passes {
            let g = self.generation();
            let mut layer = CloudLayer::new(PointCloud::from_points(std::mem::take(&mut lp.points)), g);
            layer.visible = lp.stored.visible;
            self.passes.push(loaded_pass(lp, layer));
        }
        // A project without a reference (e.g. edited by hand) gets a placed pass, preferring one
        // that carries no warning: promoting a marked one would drop its marks, and a shown
        // warning must not vanish silently (Delete Pass and Make Reference say what the new
        // frame rests on).
        if !self.passes.iter().any(|p| p.meta.alignment == AlignState::Reference) {
            match self
                .passes
                .iter()
                .find(|p| p.meta.alignment.is_placed() && Self::warning_items(p.meta.alignment).is_empty())
                .or_else(|| self.passes.iter().find(|p| p.meta.alignment.is_placed()))
                .map(|p| p.id)
            {
                Some(id) => {
                    // No old reference exists here by definition, so a carried warning has no one
                    // to move to: the new frame rests on it, and the status says so.
                    let dropped = self.rebase_project(id);
                    if !dropped.is_empty() {
                        let notice = format!("{} is the reference now · the new frame rests on its {}", self.pass_name(id), Self::join_words(&dropped));
                        opened.notice = Some(match opened.notice.take() {
                            Some(n) => format!("{n} · {notice}"),
                            None => notice,
                        });
                    }
                }
                // (The reference may be a pass that could not be read: it keeps its place.)
                None if opened.unread.passes.iter().any(|r| r.alignment.status != "unaligned") => {}
                None => {
                    if let Some(id) = self.passes.first().map(|p| p.id) {
                        self.place_pass(id, Transform::default(), AlignState::Reference);
                    }
                }
            }
        }
        self.next_pass_id = opened.next_pass_id.max(self.passes.iter().map(|p| p.id + 1).max().unwrap_or(1));
        // A project saved before cleaning became per pass has one cleaned cloud of everything:
        // it was made from the merged model (or from all passes), so it becomes the merged model.
        let all: Vec<u32> = self.passes.iter().map(|p| p.id).collect();
        let older_cleaned = opened.cleaned.is_some();
        let merged = match (opened.merged, opened.cleaned) {
            (Some((_, passes)), Some(cleaned)) => Some((cleaned, passes, "Cleaned merged model, opened with the project".to_string())),
            (None, Some(cleaned)) => Some((cleaned, all, "Cleaned cloud from an older project, opened as the merged model".to_string())),
            (Some((cloud, passes)), None) => Some((cloud, passes, "Opened with the project".to_string())),
            (None, None) => None,
        };
        let merged_table_cut = opened.merged_table_cut;
        let merged_cleaned = older_cleaned || merged_table_cut.is_some() || crate::app::results::merged_was_cleaned(&opened.settings);
        self.merged = merged.map(|(cloud, passes, summary)| {
            let g = self.generation();
            let mut layer = MergedLayer::new(cloud, g, passes, summary);
            layer.table_cut = merged_table_cut;
            layer.cleaned = merged_cleaned;
            layer
        });
        self.mesh = opened.mesh.map(|(m, a)| {
            let g = self.generation();
            MeshLayer { source: crate::app::results::MeshSource::saved(&opened.settings), ..MeshLayer::new(m, a, g) }
        });
        // The newest result is shown; the inputs stay in the browser.
        if self.mesh.is_some() {
            if let Some(m) = &mut self.merged {
                m.layer.visible = false;
            }
        }
        if self.merged.is_some() || self.mesh.is_some() {
            for p in &mut self.passes {
                p.layer.visible = false;
            }
        }
        if let Some(v) = opened.settings.get("merge_sigma").and_then(|v| v.as_f64()) {
            self.settings.merge_sigma = v as f32;
        }
        if let Some(v) = opened.settings.get("merge_outliers").and_then(|v| v.as_bool()) {
            self.settings.merge_outliers = v;
        }
        self.settings.whole_scene = opened.settings.get("whole_scene").and_then(|v| v.as_bool()).unwrap_or(false);
        // Make Solid's kept-open places (absent in projects saved before them: none).
        self.solid_keep = opened
            .settings
            .get("processing")
            .and_then(|p| p.get("solid_keep_open"))
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|e| {
                        let v3 = |k: &str| {
                            let v = e.get(k)?.as_array()?;
                            Some([v.first()?.as_f64()? as f32, v.get(1)?.as_f64()? as f32, v.get(2)?.as_f64()? as f32])
                        };
                        let radius = e.get("radius_mm")?.as_f64()? as f32;
                        Some(crate::model::SolidKeepSite { centre: v3("centre")?, normal: v3("normal")?, radius_mm: radius })
                    })
                    .collect()
            })
            .unwrap_or_default();
        let history_before: Vec<serde_json::Value> = opened.settings.get("processing").and_then(|p| p.get("history")).and_then(|h| h.as_array()).cloned().unwrap_or_default();
        // A recovered project holds changes its bundle does not have yet.
        let saved_generation = if opened.recovered { 0 } else { self.next_generation };
        if opened.read_only && opened.recovered {
            // A recovered working folder whose bundle cannot be reached: no place on disk, Save
            // proposes one (beside the bundle if its folder is there).
            self.project = ProjectInfo { name: format!("{} (recovered)", opened.name), named: false, path: None, saved_generation, store: opened.store, proposed: None, notes: opened.notes.clone(), staging: None, raw_not_in_bundle: false, seen_passes: Default::default(), saving: None, unread: Default::default(), history_before: history_before.clone() };
            let free = recovered_copy_place(&opened.path);
            self.set_proposed_place(&opened.path, &free);
        } else if opened.read_only {
            // A copy with no place on disk: Save proposes a new one beside the original.
            self.project = ProjectInfo { name: format!("{} (read-only)", opened.name), named: false, path: None, saved_generation, store: opened.store, proposed: None, notes: opened.notes.clone(), staging: None, raw_not_in_bundle: false, seen_passes: Default::default(), saving: None, unread: Default::default(), history_before: history_before.clone() };
            self.propose_beside(&opened.path);
        } else {
            let at = opened.path.clone();
            self.project = ProjectInfo { name: opened.name, named: true, path: Some(opened.path), saved_generation, store: opened.store, proposed: None, notes: opened.notes.clone(), staging: None, raw_not_in_bundle: false, seen_passes: Default::default(), saving: None, unread: Default::default(), history_before: history_before.clone() };
            self.set_save_fields_from(&at);
        }
        // What could not be read is named, and saves keep it.
        if let Some(notice) = opened.unread.notice() {
            opened.notice = Some(opened.notice.take().map_or(notice.clone(), |n| format!("{n} · {notice}")));
        }
        self.project.unread = std::mem::take(&mut opened.unread);
        self.project.unread.opened_merged = self.merged.as_ref().map(|m| m.layer.generation);
        self.project.seen_passes = self.project.unread.deleted.iter().copied().collect();
        // Recovered after a crash: the working folder may hold recordings the bundle never got.
        self.project.raw_not_in_bundle = match &self.project.store {
            Store::Bundle { .. } => self.bundle_lacks_recordings(),
            store => opened.recovered && store.data_dir().is_some_and(|d| crate::app::staging_holds_raw(&d)),
        };
        self.selection = None;
        self.tool = None;
        if let Some(stage) = self.stage_for_project() {
            self.stage = stage;
        }
        self.framed_radius = 0.0;
        self.fit_view();
        let passes = format!("{n} pass{}", if n == 1 { "" } else { "es" });
        // Pass folders on disk that the project file does not name: recorded, never saved (the app
        // stopped first). Their ids are not used again, and the user is told where they are.
        let unsaved = self.unsaved_pass_folders();
        if let (Some(dir), false) = (self.project.store.data_dir(), unsaved.is_empty()) {
            let (deleted, never): (Vec<u32>, Vec<u32>) = unsaved.iter().partition(|id| self.project.seen_passes.contains(id));
            let names = |ids: &[u32]| ids.iter().map(|id| scancraft_io::project::pass_dir(*id)).collect::<Vec<_>>().join(", ");
            let mut parts = Vec::new();
            if !never.is_empty() {
                parts.push(format!("{} in {} hold{} a recording that is not in the project (scanned, never saved)", names(&never), dir.display(), if never.len() == 1 { "s" } else { "" }));
            }
            if !deleted.is_empty() {
                parts.push(format!("{} in {} hold{} a recording written after the last save, but the pass is deleted", names(&deleted), dir.display(), if deleted.len() == 1 { "s" } else { "" }));
            }
            let notice = format!("{}; Recover makes them passes, and the folders stay otherwise", parts.join(" · "));
            log::warn!("{notice}");
            opened.notice = Some(match opened.notice.take() {
                Some(n) => format!("{n} · {notice}"),
                None => notice,
            });
            let toast = match (never.is_empty(), deleted.is_empty()) {
                (false, true) => format!("{} scanned but never saved", names(&never)),
                (true, false) => format!("{} deleted, with a recording written after the last save", names(&deleted)),
                _ => format!("{} with a recording not in the project", names(&unsaved)),
            };
            self.show_choice_toast(toast, ToastAction::RecoverPasses);
        }
        self.know_project_marker_maps();
        if opened.recovered {
            match opened.notice {
                Some(notice) => self.say(Tone::Warning, format!("Recovered {} · {passes} · {notice}", self.project.name)),
                None => self.say(Tone::Success, format!("Recovered {} · {passes} · Save writes the changes into the bundle", self.project.name)),
            }
        } else if let (true, Some(notice)) = (opened.read_only, &opened.notice) {
            self.say(Tone::Warning, format!("Opened {} · {passes} · nothing is written where it is: Save asks for a new place · {notice}", self.project.name));
        } else if opened.read_only {
            self.say(Tone::Warning, format!("Opened {} · {passes} · nothing is written where it is: Save asks for a new place", self.project.name));
        } else if let Some(notice) = opened.notice {
            self.say(Tone::Warning, format!("Opened {} · {passes} · {notice}", self.project.name));
        } else {
            self.say(Tone::Success, format!("Opened {} · {passes}", self.project.name));
        }
    }

    // ------------------------------------------------------------------ imports

    /// Why a scan file or another project cannot be added now.
    pub fn import_blocked(&self) -> Option<&'static str> {
        if self.busy.is_some() {
            return Some("Another operation is running");
        }
        if self.capture != super::Capture::Idle {
            return Some("Stop the capture first");
        }
        // A waiting result decides first: the files come in after the decision, into this tab.
        if let Some(why) = self.result_first() {
            return Some(why);
        }
        None
    }

    /// Reads a PLY, OBJ or STL file as a new, unaligned pass (undoable).
    pub fn import_scan(&mut self, path: PathBuf) {
        if self.import_blocked().is_some() {
            return;
        }
        if path.as_os_str().is_empty() {
            self.say(Tone::Error, "Enter the scan file to import");
            return;
        }
        let file = path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        self.spawn_undoable(&format!("Importing {file}"), &format!("Import {file}"), move || match crate::imports::read_scan(&path) {
            Ok(scan) => JobResult::Imported(Box::new(scan)),
            Err(e) => JobResult::Failed(e),
        });
    }

    /// Appends the passes of the project in `dir` (a project folder, its project file or a
    /// bundle), unaligned and with fresh ids (undoable). A bundle is unpacked into a temporary
    /// folder under the working-folder root, read, and the folder removed again; it is not
    /// locked, so a bundle open in another tab or app can be added too.
    pub fn add_project(&mut self, dir: PathBuf) {
        if self.import_blocked().is_some() {
            return;
        }
        let label = project_label(&dir);
        if scancraft_io::project::is_bundle(&dir) {
            let root = self.prefs.work_root();
            self.spawn_undoable(&format!("Adding {label}"), &format!("Add Project {label}"), move || {
                let copy = match workdir::UnpackedCopy::unpack(&dir, &root) {
                    Ok(c) => c,
                    Err(e) => return JobResult::Failed(format!("Could not add the bundle: {e}")),
                };
                let read = crate::imports::read_project(copy.dir());
                drop(copy);
                match read {
                    Ok((name, passes)) if passes.is_empty() => JobResult::Failed(format!("{name} holds no passes")),
                    Ok((name, passes)) => JobResult::AddedProject { name, passes, notice: None },
                    Err(e) => JobResult::Failed(e),
                }
            });
            return;
        }
        // The project root first (findings 3 and C): exactly what Open accepts — the dialog gives
        // a folder, its .scancraft file, an older project.json, or a folder whose project file is
        // not in place (a crash between its two renames, an interrupted first save). The lock, the
        // settle and the read all work on the folder, so a partly swapped project is never
        // imported as a mix whatever form was picked.
        let root = match OpenTarget::of(&dir) {
            Some(OpenTarget::Folder(root)) => root,
            Some(OpenTarget::Bundle(b)) => {
                self.say(Tone::Error, format!("Could not add the project: {} is a bundle", b.display()));
                return;
            }
            None => {
                let why = scancraft_io::project::locate(&dir).err().map(|e| e.to_string()).unwrap_or_else(|| format!("{} is not a ScanCraft project", dir.display()));
                self.say(Tone::Error, format!("Could not add the project: {why}"));
                return;
            }
        };
        self.spawn_undoable(&format!("Adding {label}"), &format!("Add Project {label}"), move || {
            // Like Open (F13): an interrupted save is settled under the project's lock before
            // anything is read, so a partly swapped folder is never imported as a mix. A folder
            // another program is saving refuses with one plain sentence; one open in another tab
            // of this app is read as it is (that tab settles under its own lock before writing).
            // A read-only place takes no lock (finding 4): the save folders are only inspected,
            // which writes nothing, and a mix refuses instead of being imported.
            let mut notice: Option<String> = None;
            let lock = match scancraft_io::lock::LockFile::lock_project(&root) {
                Ok(l) => Some(l),
                Err(scancraft_io::IoError::Locked { owner: Some(o), .. }) if o.is_this_process() => None,
                Err(scancraft_io::IoError::Io(e)) if lock_read_only(&e) => {
                    match scancraft_io::fsutil::inspect_save_folders_read_only(&root) {
                        scancraft_io::fsutil::ReadOnlySave::Open => None,
                        scancraft_io::fsutil::ReadOnlySave::OpenWithNotice(n) => {
                            notice = Some(n);
                            None
                        }
                        scancraft_io::fsutil::ReadOnlySave::Refuse(m) => {
                            return JobResult::Failed(format!("Could not add the project: {m}"));
                        }
                    }
                }
                Err(e) => return JobResult::Failed(format!("Could not add the project: {e}")),
            };
            if lock.is_some() {
                match recover_save(&root) {
                    Ok(n) => notice = join_notice(notice, n),
                    Err(e) => return JobResult::Failed(e),
                }
            }
            let read = crate::imports::read_project(&root);
            drop(lock);
            match read {
                Ok((name, passes)) if passes.is_empty() => JobResult::Failed(format!("{name} holds no passes")),
                Ok((name, passes)) => JobResult::AddedProject { name, passes, notice },
                // Point 1 (run 6): the read fails after the settle — its notice goes with the error.
                Err(e) => JobResult::Failed(with_recovery(e, &notice)),
            }
        });
    }

    /// Adds new passes to the project. If no pass is in the project frame yet, the first of them
    /// becomes the reference (as the first captured pass does).
    fn append_passes(&mut self, passes: Vec<ScanPass>) -> usize {
        let n = passes.len();
        let first = passes.first().map(|p| p.id);
        let any_placed = self.passes.iter().any(|p| p.meta.alignment.is_placed());
        self.clear_previews();
        self.passes.extend(passes);
        if let (false, Some(id)) = (any_placed, first) {
            self.place_pass(id, Transform::default(), AlignState::Reference);
        }
        // New passes are shown with the passes, not hidden behind an older result.
        for p in &mut self.passes {
            p.layer.visible = true;
        }
        if let Some(m) = &mut self.merged {
            m.layer.visible = false;
        }
        if let Some(m) = &mut self.mesh {
            m.visible = false;
        }
        // New passes are usually cleaned first (table, fragments), then aligned.
        self.stage = Stage::Clean;
        self.framed_radius = 0.0;
        self.fit_view();
        n
    }

    pub(super) fn install_imported(&mut self, scan: crate::imports::ImportedScan) {
        // Never the id of a pass folder already on disk (recorded, not saved, crashed): its
        // capture record would be written over (a new scan skips it too).
        let id = self.free_pass_id();
        let g = self.generation();
        let points = scan.surface.len();
        let taken: Vec<String> = self.passes.iter().map(|p| p.name.clone()).collect();
        let pass = ScanPass {
            id,
            name: crate::imports::unique_name(&scan.name, &taken),
            layer: CloudLayer::new(PointCloud::from_points(scan.surface.points.clone()), g),
            frames: 0,
            tracker: Arc::new(std::sync::Mutex::new(scancraft_slam::Tracker::new())),
            keyframes: Vec::new(),
            meta: scan.meta,
            tinted: None,
            mask: scan.mask,
            surface: Some(scan.surface),
            edit: None,
            rgb_keyframes: Vec::new(),
            markers: scan.markers,
        };
        let markers = pass.markers.len();
        let name = pass.name.clone();
        self.append_passes(vec![pass]);
        self.selection = Some(Node::Pass(id));
        let normals = match scan.normals {
            scancraft_io::NormalSource::File => "normals from the file",
            scancraft_io::NormalSource::Faces => "normals from its faces",
            scancraft_io::NormalSource::Estimated => "normals estimated",
            scancraft_io::NormalSource::None => "no normals",
        };
        let (tone, marker_note) = match &scan.marker_file {
            None => (Tone::Success, String::new()),
            Some((file, None)) => (Tone::Success, format!(", {markers} marker{} from {file}", if markers == 1 { "" } else { "s" })),
            Some((file, Some(e))) => (Tone::Warning, format!("; its {file} could not be read, so it has no markers ({e})")),
        };
        self.say(tone, format!("Imported {name} · {} points, {normals}{marker_note}. Next: clean it, then Align All", thousands(points)));
        let no_markers = match &scan.marker_file {
            Some((file, Some(_))) => Some(format!("{name} was imported without markers: its {file} could not be read")),
            _ => None,
        };
        if scan.likely_metres {
            let metres = format!("{name} is under {} units across, so probably in metres.", crate::imports::METRES_MAX_EXTENT);
            // Both in the one toast, and the marker warning outlasts the choice.
            match no_markers {
                Some(note) => {
                    self.show_choice_toast(format!("{metres} {note}."), ToastAction::MetresToMm(id));
                    self.toast_note = Some(note);
                }
                None => self.show_choice_toast(metres, ToastAction::MetresToMm(id)),
            }
        } else if let Some(note) = no_markers {
            self.show_toast(note);
        }
    }

    pub(super) fn install_added(&mut self, project: String, mut passes: Vec<LoadedPass>, notice: Option<String>) {
        let taken: Vec<String> = self.passes.iter().map(|p| p.name.clone()).collect();
        self.next_pass_id = crate::imports::remap(&mut passes, self.next_pass_id, &taken, &project, &|id| self.pass_folder_taken(id));
        let added: Vec<ScanPass> = passes
            .into_iter()
            .map(|mut lp| {
                let g = self.generation();
                let layer = CloudLayer::new(PointCloud::from_points(std::mem::take(&mut lp.points)), g);
                loaded_pass(lp, layer)
            })
            .collect();
        let n = self.append_passes(added);
        let message = format!("Added {n} pass{} from {project}, unaligned. Next: clean them, then Align All", if n == 1 { "" } else { "es" });
        match notice {
            Some(notice) => self.say(Tone::Warning, format!("{message} · {notice}")),
            None => self.say(Tone::Success, message),
        }
    }

    /// Multiplies an imported pass's coordinates by `factor` (e.g. metres to mm; undoable). An
    /// aligned pass goes back to its own frame, as its alignment no longer fits.
    pub fn scale_pass(&mut self, id: u32, factor: f32) {
        if !self.can_edit() {
            return;
        }
        if let Some(why) = self.passes.iter().find(|p| p.id == id).and_then(|p| p.scale_unread()) {
            self.say(Tone::Warning, why);
            return;
        }
        let Some(surface) = self.passes.iter().find(|p| p.id == id).and_then(|p| p.surface.clone()) else { return };
        let name = self.pass_name(id);
        self.record(self.snapshot(&format!("Scale {name}")));
        self.clear_previews();
        let surface = Arc::new(crate::imports::scaled(&surface, factor));
        let g = self.generation();
        let Some(p) = self.passes.iter_mut().find(|p| p.id == id) else { return };
        if matches!(p.meta.alignment, AlignState::Aligned { .. }) {
            p.meta.alignment = AlignState::Unaligned;
            p.meta.transform = Transform::default();
        }
        // Its cleaning and its markers are scaled with it.
        p.edit = p.edit.as_ref().map(|e| Arc::new(crate::imports::scaled(e, factor)));
        p.markers = p.markers.iter().map(|m| m.scaled(factor)).collect();
        let shown = p.edit.as_ref().unwrap_or(&surface).points.clone();
        let visible = p.layer.visible;
        p.layer = CloudLayer::new(PointCloud::from_points(project::place(shown, &p.meta.transform)), g);
        p.layer.visible = visible;
        p.surface = Some(surface);
        // A Plane Cut is scaled with the surface (its margin stays what it was in mm).
        p.meta.table_cut = p.meta.table_cut.map(|t| scancraft_fusion::KnownTable {
            plane: scancraft_fusion::SupportPlane { point: t.plane.point * factor, normal: t.plane.normal },
            centre: t.centre * factor,
            ..t
        });
        p.mask = isolation::cache_for(p.meta.table_cut, p.meta.object_set);
        p.tinted = None;
        // The kept-open places sat on the points as they were: they would cut the solid at the
        // old size. (The snapshot taken above holds them, so Undo brings them back.)
        let cleared = self.solid_keep.len();
        self.solid_keep.clear();
        self.solid_picking = None;
        self.invalidate_results(&format!("{name} was scaled"), true);
        self.framed_radius = 0.0;
        self.fit_view();
        let note = if factor == 1000.0 { " (metres to mm)" } else { "" };
        let cleared = if cleared > 0 { format!("; cleared {cleared} kept-open place{}", if cleared == 1 { "" } else { "s" }) } else { String::new() };
        self.say(Tone::Success, format!("Scaled {name} by {factor}{note}{cleared}"));
    }
}

#[cfg(test)]
mod note_tests {
    use super::{apply_raw_rename_to_meta, copy_raw_file, finish_raw_move, join_notes, move_raw_files, read_only_fingerprint, stage_raw_files, RawRename};

    /// save-core-2: the raw recordings are the largest files of a new scan, copied into the
    /// project before it is saved. A full drive there gave the system's text alone.
    #[test]
    fn a_raw_recording_copy_on_a_full_drive_says_what_happened() {
        let root = std::env::temp_dir().join(format!("scancraft-raw-full-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let (staging, to) = (root.join("staging"), root.join("project"));
        std::fs::create_dir_all(staging.join("pass-1")).unwrap();
        std::fs::create_dir_all(&to).unwrap();
        std::fs::write(staging.join("pass-1/raw.bin"), b"the recording").unwrap();
        for into_working_folder in [false, true] {
            super::FULL_ON_RAW_COPY.with(|f| f.set(true));
            let result = super::require_raw_staged(Some(&staging), &to, into_working_folder);
            super::FULL_ON_RAW_COPY.with(|f| f.set(false));
            let err = result.err().expect("the copy fails on the full drive");
            assert!(err.contains("No space left"), "the original error is kept: {err}");
            assert!(err.contains("The drive is full"), "{err}");
            assert!(err.contains("is free"), "{err}");
            let named = format!("copied into {}", to.display());
            assert!(err.contains(&named), "the folder on the full drive is named: {err}");
            // Another place for the project helps only when the copy went to the project.
            assert_eq!(err.contains("Save As"), !into_working_folder, "{err}");
            assert_eq!(std::fs::read(staging.join("pass-1/raw.bin")).unwrap(), b"the recording", "the original stays");
            assert_eq!(std::fs::read_dir(to.join("pass-1")).unwrap().count(), 0, "nothing half-copied is left");
        }
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn a_save_shows_all_its_notes() {
        assert_eq!(join_notes([None, None, None]), None);
        assert_eq!(join_notes([Some(" · a".into()), None, Some(" · b".into())]).as_deref(), Some(" · a · b"));
    }

    /// Rule 8 (F7): a raw move never refuses over an existing destination and never deletes the
    /// only copy of a recording. Other content is never replaced — the recording takes a free
    /// name; one file the byte-for-byte start of the other is the same recording and the longer
    /// one stays; the source goes only when the destination verifiably holds all its bytes.
    #[test]
    fn a_raw_move_judges_an_existing_destination_by_rule_8_and_never_loses_the_only_copy() {
        let root = std::env::temp_dir().join(format!("scancraft-raw-move-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let from = root.join("from");
        let to = root.join("to");
        std::fs::create_dir_all(from.join("pass-1")).unwrap();
        std::fs::create_dir_all(to.join("pass-1")).unwrap();
        let src = from.join("pass-1/raw.bin");
        let dest = to.join("pass-1/raw.bin");
        // Other content at the destination (even of the same length): never replaced, never a
        // refusal — the recording takes a free name, and the source stays until the finish.
        std::fs::write(&src, b"good").unwrap();
        std::fs::write(&dest, b"evil").unwrap();
        let staged = stage_raw_files(&from, &to).unwrap();
        assert_eq!(
            staged.renames,
            vec![RawRename { pass: 1, from_name: "raw.bin".into(), to_name: "raw-2.bin".into() }],
            "{staged:?}"
        );
        assert_eq!(std::fs::read(&dest).unwrap(), b"evil", "the other content is never replaced");
        assert_eq!(std::fs::read(to.join("pass-1/raw-2.bin")).unwrap(), b"good");
        assert!(src.exists(), "the only copy stays until the finish proves the copy");
        finish_raw_move(&from, &to, &staged.renames).unwrap();
        assert!(!src.exists(), "the proven copy lets the source go");
        assert_eq!(std::fs::read(&dest).unwrap(), b"evil", "the other content is still untouched");
        // The destination is the start of the source (a copy that stopped part-way): the same
        // recording — the longer source replaces it atomically, no free name.
        std::fs::write(&src, b"good").unwrap();
        std::fs::write(&dest, b"go").unwrap();
        let staged = stage_raw_files(&from, &to).unwrap();
        assert!(staged.renames.is_empty(), "{staged:?}");
        assert_eq!(std::fs::read(&dest).unwrap(), b"good", "the longer one stays");
        // The source is the start of the destination (the project copy grew after the copy): the
        // longer destination stays, and the finish may remove the source — the destination holds
        // all of its bytes.
        std::fs::write(&src, b"go").unwrap();
        std::fs::write(&dest, b"good").unwrap();
        let staged = stage_raw_files(&from, &to).unwrap();
        assert!(staged.renames.is_empty(), "{staged:?}");
        assert_eq!(std::fs::read(&dest).unwrap(), b"good");
        finish_raw_move(&from, &to, &staged.renames).unwrap();
        assert!(!src.exists(), "the destination holds all of the source's bytes");
        // An identical copy: already moved, the source goes.
        std::fs::write(&src, b"good").unwrap();
        assert_eq!(move_raw_files(&from, &to).unwrap(), 1, "an identical copy was already moved");
        assert!(!src.exists(), "only the proven second copy is removed");
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn a_raw_copy_never_truncates_an_existing_partial_name() {
        let dir = std::env::temp_dir().join(format!("scancraft-raw-copy-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let src = dir.join("raw.bin");
        let dest = dir.join("moved/raw.bin");
        std::fs::create_dir_all(dest.parent().unwrap()).unwrap();
        std::fs::write(&src, b"the recording").unwrap();
        let user_partial = dest.with_extension("bin.partial.tmp");
        std::fs::write(&user_partial, b"the user's file").unwrap();
        copy_raw_file(&src, &dest, false).unwrap();
        assert_eq!(std::fs::read(&dest).unwrap(), b"the recording");
        assert_eq!(std::fs::read(&src).unwrap(), b"the recording", "the move removes the source only after the copy");
        assert_eq!(std::fs::read(&user_partial).unwrap(), b"the user's file");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_raw_move_refuses_a_recording_whose_writer_is_still_active() {
        let root = std::env::temp_dir().join(format!("scancraft-raw-active-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let from = root.join("from");
        let to = root.join("to");
        std::fs::create_dir_all(from.join("pass-1")).unwrap();
        let src = from.join("pass-1/raw.bin");
        let stats = scancraft_driver::recording::RecordStats::new();
        let recorder = scancraft_driver::recording::RawRecorder::open_with(
            &src,
            false,
            stats.clone(),
            1 << 20,
            scancraft_driver::recording::RecorderOptions { compress: false, threads: 1 },
        )
        .unwrap();
        assert!(!stats.finished.load(std::sync::atomic::Ordering::SeqCst));
        assert!(move_raw_files(&from, &to).is_err(), "an active recording is not moved");
        assert!(src.exists(), "the active source stays");
        assert!(!to.join("pass-1/raw.bin").exists(), "no prefix is published as the destination");
        drop(recorder);
        assert!(scancraft_driver::recording::wait_finished(&[stats], std::time::Duration::from_secs(5)));
        assert_eq!(move_raw_files(&from, &to).unwrap(), 1, "the finished recording can move");
        assert!(!src.exists() && to.join("pass-1/raw.bin").is_file());
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn a_failed_folder_save_then_save_as_keeps_the_raw_recording() {
        let root = std::env::temp_dir().join(format!("scancraft-raw-save-as-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let staging = root.join("staging");
        let first = root.join("first");
        let second = root.join("second");
        std::fs::create_dir_all(staging.join("pass-1")).unwrap();
        std::fs::write(staging.join("pass-1/raw.bin"), b"the only recording").unwrap();
        // The folder-save sequence stages the raw files before writing the project. The project
        // write now fails, before the finish phase; Save As tries the next folder with the same
        // staging folder and must still have the original.
        stage_raw_files(&staging, &first).unwrap();
        assert_eq!(std::fs::read(staging.join("pass-1/raw.bin")).unwrap(), b"the only recording");
        let staged = stage_raw_files(&staging, &second).unwrap();
        finish_raw_move(&staging, &second, &staged.renames).unwrap();
        assert_eq!(std::fs::read(second.join("pass-1/raw.bin")).unwrap(), b"the only recording");
        let _ = std::fs::remove_dir_all(&root);
    }

    /// F6: a copy that did not finish removes its partial — a full drive must not stay full of
    /// them, and the source stays in staging.
    #[test]
    fn a_raw_copy_that_fails_removes_its_partial_and_keeps_the_source() {
        let dir = std::env::temp_dir().join(format!("scancraft-raw-partial-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("moved")).unwrap();
        let src = dir.join("raw.bin");
        let dest = dir.join("moved/raw.bin");
        std::fs::write(&src, b"the recording").unwrap();
        // The destination exists: the copy runs, the no-replace rename fails, the partial goes.
        std::fs::write(&dest, b"other content").unwrap();
        assert!(copy_raw_file(&src, &dest, false).is_err());
        assert_eq!(std::fs::read(&dest).unwrap(), b"other content", "the destination is never replaced");
        assert_eq!(std::fs::read(&src).unwrap(), b"the recording", "the source stays");
        let partials: Vec<_> = std::fs::read_dir(dir.join("moved")).unwrap().flatten().map(|e| e.file_name().to_string_lossy().into_owned()).filter(|n| n.contains("partial")).collect();
        assert!(partials.is_empty(), "no partial left: {partials:?}");
        // A read error mid-copy (a directory as the source) also leaves no partial.
        let src2 = dir.join("moved/raw2.bin");
        assert!(copy_raw_file(&dir.join("moved"), &src2, false).is_err());
        let partials: Vec<_> = std::fs::read_dir(dir.join("moved")).unwrap().flatten().map(|e| e.file_name().to_string_lossy().into_owned()).filter(|n| n.contains("partial")).collect();
        assert!(partials.is_empty(), "no partial left after the read error: {partials:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// F7 / rule 8: an existing destination is never a reason to refuse the save — the same
    /// bytes are already there, one file the start of the other is the same recording (the
    /// longer one stays), and other content gives the new recording a free name that the
    /// capture record is pointed at.
    #[test]
    fn an_existing_raw_destination_is_judged_by_rule_8_not_refused() {
        let root = std::env::temp_dir().join(format!("scancraft-raw-rule8-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let staging = root.join("staging");
        let project = root.join("project");
        std::fs::create_dir_all(staging.join("pass-1")).unwrap();
        std::fs::create_dir_all(project.join("pass-1")).unwrap();
        let src = staging.join("pass-1/raw.bin");
        let dest = project.join("pass-1/raw.bin");

        // The same bytes: already there, nothing written, no rename.
        std::fs::write(&src, b"abcdef").unwrap();
        std::fs::write(&dest, b"abcdef").unwrap();
        let staged = stage_raw_files(&staging, &project).unwrap();
        assert!(staged.renames.is_empty(), "{staged:?}");
        assert_eq!(std::fs::read(&dest).unwrap(), b"abcdef");

        // The destination is the start of the source (the pass continued after the copy): the
        // longer source replaces the shorter destination, atomically.
        std::fs::write(&src, b"abcdefgh").unwrap();
        let staged = stage_raw_files(&staging, &project).unwrap();
        assert!(staged.renames.is_empty(), "{staged:?}");
        assert_eq!(std::fs::read(&dest).unwrap(), b"abcdefgh", "the longer one stays");

        // The source is the start of the destination (the project copy grew): the longer
        // destination stays, the source is not copied over it.
        std::fs::write(&src, b"abc").unwrap();
        std::fs::write(&dest, b"abcdefgh").unwrap();
        let staged = stage_raw_files(&staging, &project).unwrap();
        assert!(staged.renames.is_empty(), "{staged:?}");
        assert_eq!(std::fs::read(&dest).unwrap(), b"abcdefgh", "the longer one stays");
        // …and the finish phase may remove the source: the destination holds all of its bytes.
        finish_raw_move(&staging, &project, &staged.renames).unwrap();
        assert!(!src.exists(), "the contained source is removed");
        std::fs::write(&src, b"abc").unwrap();

        // Other content: the new recording takes a free name, and the rename is reported.
        std::fs::write(&src, b"XYZ").unwrap();
        std::fs::write(&dest, b"abcdefgh").unwrap();
        let staged = stage_raw_files(&staging, &project).unwrap();
        assert_eq!(staged.renames, vec![RawRename { pass: 1, from_name: "raw.bin".into(), to_name: "raw-2.bin".into() }], "{staged:?}");
        assert_eq!(std::fs::read(project.join("pass-1/raw-2.bin")).unwrap(), b"XYZ");
        assert_eq!(std::fs::read(&dest).unwrap(), b"abcdefgh", "the other content is never replaced");
        // A retried save reuses the name a previous attempt gave the recording (idempotent).
        let again = stage_raw_files(&staging, &project).unwrap();
        assert_eq!(again.renames, staged.renames, "{again:?}");
        assert!(!project.join("pass-1/raw-3.bin").exists(), "no second copy");
        let _ = std::fs::remove_dir_all(&root);
    }

    /// Rule 8, the capture record: the pass's fields point at the free name the recording took.
    #[test]
    fn a_raw_rename_points_the_pass_and_its_capture_record_at_the_new_name() {
        let mut meta = crate::project::PassMeta::new(scancraft_driver::ScanConfig::default(), None, crate::project::PassStart::Moved);
        meta.raw_recording = Some("pass-1/raw.bin".to_string());
        let capture: crate::capture::SharedCapture = std::sync::Arc::new(std::sync::Mutex::new(crate::capture::CaptureLog::default()));
        {
            let mut log = capture.lock().unwrap();
            log.record.raw_main = Some("raw.bin".to_string());
            log.record.raw_rgb = Some("raw_rgb.bin".to_string());
        }
        meta.capture = Some(capture.clone());
        let rename = RawRename { pass: 1, from_name: "raw.bin".into(), to_name: "raw-2.bin".into() };
        apply_raw_rename_to_meta(&mut meta, &rename);
        assert_eq!(meta.raw_recording.as_deref(), Some("pass-1/raw-2.bin"));
        let log = capture.lock().unwrap();
        assert_eq!(log.record.raw_main.as_deref(), Some("raw-2.bin"));
        assert_eq!(log.record.raw_rgb.as_deref(), Some("raw_rgb.bin"), "the other stream is untouched");
    }

    #[test]
    fn a_read_only_check_hashes_the_files_it_reads_not_the_raw_streams() {
        let dir = std::env::temp_dir().join(format!("scancraft-read-only-hash-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("pass-1")).unwrap();
        // A save folder of an interrupted save: its staged copies are not project files.
        std::fs::create_dir_all(dir.join(".scancraft-save-1-2-3/pass-1")).unwrap();
        std::fs::write(dir.join("Part.scancraft"), b"old").unwrap();
        std::fs::write(dir.join("pass-1/keyframes.bin"), b"aaaa").unwrap();
        std::fs::write(dir.join("pass-1/raw.bin"), b"raw old").unwrap();
        std::fs::write(dir.join(".scancraft-save-1-2-3/pass-1/keyframes.bin"), b"staged copy").unwrap();
        let before = read_only_fingerprint(&dir).unwrap();
        std::fs::write(dir.join("pass-1/raw.bin"), b"raw new").unwrap();
        std::fs::write(dir.join(".scancraft-save-1-2-3/pass-1/keyframes.bin"), b"new staged copy").unwrap();
        assert_eq!(read_only_fingerprint(&dir).unwrap(), before, "raw streams and staged copies are not read");
        std::fs::write(dir.join("pass-1/keyframes.bin"), b"bbbb").unwrap();
        assert_ne!(read_only_fingerprint(&dir).unwrap(), before, "a same-length content change invalidates the open");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
