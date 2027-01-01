//! Parts of a saved project that could not be read when it was opened: a file cut by a full disk,
//! held open by another program, or on a network drive that was away for a moment. The project
//! opens without them and says which; a save leaves their files and their entries in the project
//! file as they are, so they are back once the files can be read again.

use std::path::Path;

use scancraft_core::Transform;
use scancraft_io::fsutil;
use scancraft_io::project::{AlignmentRecord, OutputRecord, PassRecord, TableCutRecord};

use crate::app::results::MeshSource;
use crate::app::ScanCraftApp;
use crate::project::StoredPass;

/// What of a pass could not be read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Part {
    /// Its cleaned surface: the pass is shown uncleaned.
    Cleaned,
    /// All its colour pictures (their list), or some of them (`UnreadPart::entries`).
    Colour,
    Markers,
    /// The depth views of its frames (what a rebuild uses to remove points seen through).
    Views,
    /// What Continue Pass finds the scanner's place on (`places.bin`).
    Places,
    /// The small pictures of its frames that Continue Pass compares with (`picture_views.bin`).
    PictureViews,
    /// The stored marker map it was tracked against.
    MarkerMap,
    /// The capture record (settings, events, tracking log).
    Capture,
    /// Files beside the capture record: calibration files or the live mask.
    CaptureFiles,
}

impl Part {
    /// Whether it only serves to find the place of the stored frames again: Track Again and Check
    /// Pass need none of it.
    pub fn only_finds_a_place(self) -> bool {
        matches!(self, Part::Places | Part::PictureViews)
    }

    fn label(self) -> &'static str {
        match self {
            Part::Cleaned => "the cleaned surface",
            Part::Colour => "colour pictures",
            Part::Markers => "the markers",
            Part::Views => "the depth views",
            Part::Places => "the stored places",
            Part::PictureViews => "the stored picture views",
            Part::MarkerMap => "the marker map",
            Part::Capture => "the capture record",
            Part::CaptureFiles => "the calibration or the AI Object record",
        }
    }

    /// The label at the start of a sentence.
    pub fn title(self) -> String {
        match self.label().strip_prefix("the ") {
            Some(rest) => format!("The {rest}"),
            None => "The list of the colour pictures".into(),
        }
    }
}

/// One unread part of a pass (`PassMeta::unread`: it goes with the pass through undo).
#[derive(Debug, Clone, PartialEq)]
pub struct UnreadPart {
    pub part: Part,
    /// Its files or folders, relative to the project folder: not removed, and copied when the
    /// project is saved somewhere else.
    pub files: Vec<String>,
    /// The entry of the pass's `scan_config` that names it.
    pub entry: Option<(String, serde_json::Value)>,
    /// `Colour`: the list entries of the pictures that could not be read; empty: the whole list.
    pub entries: Vec<serde_json::Value>,
}

/// What of a project could not be read, apart from the parts of the passes that were
/// (`UnreadPart`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Unread {
    /// Passes left out as a whole.
    pub passes: Vec<PassRecord>,
    /// The merged model or the mesh, until their passes change (`ScanCraftApp::outdate_unread`).
    pub outputs: Vec<OutputRecord>,
    /// Passes deleted from the project: their folders stay on disk, a bundle leaves them out.
    pub deleted: Vec<u32>,
    /// Where the passes that were read and placed lay: the frame `passes` are placed in.
    pub placed: Vec<(u32, Transform)>,
    /// What an unread mesh was made from, and an unread merged model's Plane Cut: stored elsewhere
    /// in the project file, kept with them.
    pub mesh_source: Option<MeshSource>,
    pub merged_table_cut: Option<TableCutRecord>,
    /// Whether an unread merged model was cleaned (the mark lives in the settings, which a save
    /// rebuilds; kept here so it survives the save).
    pub merged_cleaned: bool,
    /// The merged model the project was opened with (its layer's generation).
    pub opened_merged: Option<u64>,
    /// Everything not read, for the message: "the mesh", "the cleaned surface of Pass 1".
    pub names: Vec<String>,
}

impl Unread {
    pub fn is_empty(&self) -> bool {
        self.names.is_empty()
    }

    /// Notes an unread part of pass `pass` and returns it for the pass.
    pub fn part(&mut self, pass: &str, part: Part, files: Vec<String>, why: &str) -> UnreadPart {
        log::warn!("{} of {pass} not read: {why}", part.label());
        self.names.push(format!("{} of {pass}", part.label()));
        UnreadPart { part, files, entry: None, entries: Vec::new() }
    }

    /// Said with the "Opened" message; `None` when everything was read.
    pub fn notice(&self) -> Option<String> {
        const SHOWN: usize = 4;
        if self.names.is_empty() {
            return None;
        }
        let mut list = self.names.iter().take(SHOWN).cloned().collect::<Vec<_>>().join(", ");
        if self.names.len() > SHOWN {
            list.push_str(&format!(" and {} more (see the log)", self.names.len() - SHOWN));
        }
        Some(format!("Could not read {list}. Saving keeps the files: open the project again to retry"))
    }

    /// The project's outputs that were not read and that the project has no new one for.
    pub fn kept_outputs<'a>(&'a self, now: &'a [OutputRecord]) -> impl Iterator<Item = &'a OutputRecord> {
        self.outputs.iter().filter(|o| !now.iter().any(|n| n.kind == o.kind))
    }

    /// The entries of the passes left out, for a save in which the passes `now` (id, transform) are
    /// placed. When none of those lies where it was, the project has another frame than the one
    /// these were placed in: they are not aligned to it.
    pub fn kept_passes(&self, now: &[(u32, Transform)]) -> Vec<PassRecord> {
        let other_frame = !now.is_empty() && !now.iter().any(|p| self.placed.contains(p));
        let mut kept = self.passes.clone();
        for r in kept.iter_mut().filter(|r| other_frame && r.alignment.status != "unaligned") {
            log::warn!("{} was placed in a frame the project no longer has: kept as not aligned", r.name);
            r.alignment = AlignmentRecord { status: "unaligned".into(), ..Default::default() };
            r.transform = Transform::default();
        }
        kept
    }
}

/// What of `passes` was not read and would be missing without a word where they are added.
pub fn incomplete<'a>(passes: impl Iterator<Item = &'a StoredPass>) -> Vec<String> {
    let missing = |p: &StoredPass, part: Part| (part == Part::Cleaned && p.edit.is_none()) || part == Part::Colour;
    passes.flat_map(|p| p.meta.unread.iter().filter(move |u| missing(p, u.part)).map(|u| format!("{} of {}", u.part.label(), p.name))).collect()
}

impl ScanCraftApp {
    /// What of the project a save has to keep. An older project's cleaned model stands for its
    /// merged model, and beside the one it was opened with it stays; a newer one replaces it.
    pub(crate) fn unread_now(&self) -> Unread {
        let mut unread = Unread { deleted: self.deleted_passes(), ..self.project.unread.clone() };
        if self.merged.as_ref().is_some_and(|m| Some(m.layer.generation) != unread.opened_merged) {
            unread.outputs.retain(|o| o.kind != "cleaned");
            // A new merged model replaces the unread one: its own cleaned mark counts now.
            unread.merged_cleaned = false;
        }
        unread
    }

    /// A save has written new files in the place of some that could not be read: those are no longer
    /// kept, also not by an Undo to before the new ones.
    pub(crate) fn unread_replaced(&mut self) {
        for p in &mut self.passes {
            let new = |part: Part| match part {
                Part::Cleaned => p.edit.is_some(),
                Part::Markers => !p.markers.is_empty(),
                Part::MarkerMap => p.meta.marker_map.is_some(),
                Part::Capture => p.meta.capture.is_some(),
                // (Their list is kept, and nothing makes new ones for a pass without them.)
                Part::Colour | Part::Views | Part::Places | Part::PictureViews | Part::CaptureFiles => false,
            };
            let done: Vec<Part> = p.meta.unread.iter().map(|u| u.part).filter(|part| new(*part)).collect();
            if !done.is_empty() {
                p.meta.unread.retain(|u| !done.contains(&u.part));
                self.history.forget_unread(p.id, &done);
            }
        }
        let new = [self.merged.is_some().then_some("merged"), self.mesh.is_some().then_some("mesh")];
        self.project.unread = self.unread_now();
        self.project.unread.outputs.retain(|o| !new.iter().flatten().any(|n| *n == o.kind));
        if self.merged.is_some() {
            self.project.unread.merged_cleaned = false;
        }
        self.history.forget_unread_outputs(&self.project.unread.outputs);
    }
}

/// Copies `rel` (a file or folder of the project in `from`) into `to` unless it is there. What is
/// not there to copy is skipped, and so are files the running save has written anew and raw
/// recordings (of any size, copied with the others); one that cannot be read is an error: the save
/// must not leave it behind without a word. Returns `Ok(false)` when `rel` was expected at `from`
/// but is not there (the drive away, the file gone): the caller names it in the save message.
pub fn bring_along(from: &Path, to: &Path, rel: &str) -> Result<bool, String> {
    if !fsutil::is_safe_relative(rel) {
        return Ok(true);
    }
    let (src, dest) = (from.join(rel), to.join(rel));
    if src.is_dir() {
        let mut all = true;
        for e in std::fs::read_dir(&src).map_err(|e| format!("{}: {e}", src.display()))?.flatten() {
            if let Some(name) = e.file_name().to_str() {
                all &= bring_along(from, to, &format!("{rel}/{name}"))?;
            }
        }
        return Ok(all);
    }
    let raw = src.file_name().and_then(|n| n.to_str()).is_some_and(scancraft_io::capture::is_raw_stream_name);
    if raw || dest.exists() || fsutil::is_written(&dest) {
        return Ok(true);
    }
    if !src.exists() {
        // Expected at the old place but not there (the drive cannot be reached, the file is
        // gone): not brought along, and the save message says so.
        return Ok(false);
    }
    fsutil::ensure_parent(&dest).map_err(|e| e.to_string())?;
    let mut file = std::fs::File::open(&src).map_err(|e| format!("{} cannot be read, so it cannot be brought along ({e})", src.display()))?;
    fsutil::atomic_write_with(&dest, |w| std::io::copy(&mut file, w).map(|_| ()).map_err(Into::into)).map_err(|e| format!("{}: {e}", src.display()))?;
    Ok(true)
}
