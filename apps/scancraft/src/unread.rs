//! Parts of a saved project that could not be read when it was opened: a file cut by a full disk,
//! held open by another program, or on a network drive that was away for a moment. The project
//! opens without them and says which; a save leaves their files and their entries in the project
//! file as they are, so they are back once the files can be read again.

use std::path::Path;

use scancraft_io::project::{OutputRecord, PassRecord};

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
    /// The stored marker map it was tracked against.
    MarkerMap,
    /// The capture record (settings, events, tracking log).
    Capture,
}

impl Part {
    fn label(self) -> &'static str {
        match self {
            Part::Cleaned => "the cleaned surface",
            Part::Colour => "colour pictures",
            Part::Markers => "the markers",
            Part::Views => "the depth views",
            Part::MarkerMap => "the marker map",
            Part::Capture => "the capture record",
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
    /// The merged model or the mesh.
    pub outputs: Vec<OutputRecord>,
    /// Passes deleted from the project: their folders stay on disk, a bundle leaves them out.
    pub deleted: Vec<u32>,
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
}

/// Copies `rel` (a file or folder of the project in `from`) into `to` unless it is there. What is
/// not there to copy is skipped; one that cannot be read is an error: the save must not leave it
/// behind without a word.
pub fn bring_along(from: &Path, to: &Path, rel: &str) -> Result<(), String> {
    if !scancraft_io::fsutil::is_safe_relative(rel) {
        return Ok(());
    }
    let (src, dest) = (from.join(rel), to.join(rel));
    if src.is_dir() {
        for e in std::fs::read_dir(&src).map_err(|e| format!("{}: {e}", src.display()))?.flatten() {
            if let Some(name) = e.file_name().to_str() {
                bring_along(from, to, &format!("{rel}/{name}"))?;
            }
        }
        return Ok(());
    }
    if !src.exists() || dest.exists() {
        return Ok(());
    }
    if let Some(parent) = dest.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let bytes = std::fs::read(&src).map_err(|e| format!("{} cannot be read, so it cannot be brought along ({e})", src.display()))?;
    scancraft_io::fsutil::atomic_write(&dest, &bytes).map_err(|e| e.to_string())
}
