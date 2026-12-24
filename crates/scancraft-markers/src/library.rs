//! Stored marker maps of the Global Marker workflow: the markers around a work area, captured on
//! their own (step 1, [`StoredMarkerMap::captured`]) or imported from Revo Scan's marker file,
//! kept as one JSON file each in a per-user library folder (and copied into the projects whose
//! passes were tracked against them). Step 2 loads one and tracks against it unchanged
//! ([`crate::GlobalMarkerSession::phase2_with`]).

use crate::global::{refine_map, RefineReport};
use crate::map::{MarkerMap, SharedMarkerMap};
use crate::tracker::SharedObservations;
use glam::Vec3;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// File format version of [`StoredMarkerMap`].
pub const STORED_MAP_VERSION: u32 = 1;
/// Extension of a stored marker map file (`<name>.markermap.json`, the name made file-name safe
/// by [`file_stem`]).
pub const STORED_MAP_SUFFIX: &str = ".markermap.json";
/// Fewest markers a map needs to place a frame (a fixed pose needs four, see
/// `MarkerTrackerConfig::fixed_min_inliers`).
pub const MIN_MAP_MARKERS: usize = 4;

/// Where a stored marker map came from.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum MapOrigin {
    /// Captured with ScanCraft's marker map capture and refined over every observation.
    Captured {
        /// Frames with markers that went into the refinement.
        frames: usize,
        rms_before_mm: f32,
        rms_after_mm: f32,
        /// Markers dropped because they were seen fewer than twice.
        pruned: usize,
    },
    /// Read from another program's marker file (Revo Scan's `marker_framework.mkf`).
    Imported { file: String },
}

/// One marker map of the library.
///
/// Room for later (open-issues §4.9): unknown fields are ignored on load, so the geometry of a
/// setup (table or board surface, marker blocks) can be added as an optional field beside `map`
/// without a format change; every pass keeps its own copy (`pass-<id>/marker_map.json`) with the
/// id of the library entry it used.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StoredMarkerMap {
    #[serde(default = "stored_version")]
    pub version: u32,
    /// Stable, unique (`mm-<unix ms>-<n>`): the identity of the map. Projects and passes
    /// remember a map by this id, so a rename never changes it; the file name follows the
    /// name instead ([`file_name`](Self::file_name)).
    pub id: String,
    pub name: String,
    /// Unix time, seconds.
    #[serde(default)]
    pub created_unix_s: u64,
    pub origin: MapOrigin,
    pub map: MarkerMap,
}

fn stored_version() -> u32 {
    STORED_MAP_VERSION
}

impl StoredMarkerMap {
    /// A new map with a fresh id.
    pub fn new(name: impl Into<String>, origin: MapOrigin, map: MarkerMap) -> Self {
        let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
        static COUNTER: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        Self { version: STORED_MAP_VERSION, id: format!("mm-{}-{n}", now.as_millis()), name: name.into(), created_unix_s: now.as_secs(), origin, map }
    }

    /// Ends a marker map capture: refines the growing map of a phase-1 tracker with every
    /// recorded observation (markers seen fewer than twice are dropped) and returns it with the
    /// refinement report. The handles are `MarkerTracker::map()` / `observations()`; the
    /// observations are taken out.
    pub fn captured(name: impl Into<String>, map: &SharedMarkerMap, observations: &SharedObservations) -> (Self, RefineReport) {
        let mut frames = std::mem::take(&mut *observations.lock().unwrap_or_else(|e| e.into_inner()));
        let mut map = map.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let report = refine_map(&mut map, &mut frames, 2, 50);
        let origin = MapOrigin::Captured { frames: frames.len(), rms_before_mm: report.rms_before_mm, rms_after_mm: report.rms_after_mm, pruned: report.pruned };
        (Self::new(name, origin, map), report)
    }

    /// A map from marker centres (mm) and diameters, e.g. an imported marker file.
    pub fn from_markers(name: impl Into<String>, origin: MapOrigin, markers: impl IntoIterator<Item = (Vec3, f32)>) -> Self {
        let mut map = MarkerMap::new();
        for (p, d) in markers {
            let id = map.add(p, d);
            // Treated as well observed: an imported map is final.
            if let Some(m) = map.markers.iter_mut().find(|m| m.id == id) {
                m.observations = 100;
            }
        }
        Self::new(name, origin, map)
    }

    pub fn len(&self) -> usize {
        self.map.len()
    }

    pub fn is_empty(&self) -> bool {
        self.map.is_empty()
    }

    /// Whether the map has enough markers to place a frame.
    pub fn usable(&self) -> bool {
        self.map.len() >= MIN_MAP_MARKERS
    }

    /// A captured map whose refinement says its markers did not all keep still relative to each
    /// other: most of them were seen only once (`pruned`), or the observations were far from the
    /// map before refining. Measured on the simulator (2026-12-12): maps that mixed the markers
    /// of a turning turntable with the table's pruned 49 of 61, 36 of 67 and 7 of 12 markers with
    /// 1.06-1.28 mm before refining, while a right map pruned 1 of 16 at 0.40 mm. The refined RMS
    /// says nothing here (0.02-0.05 mm on the wrong maps: refinement fits what it keeps).
    pub fn doubtful(report: &RefineReport, kept: usize) -> bool {
        let total = kept + report.pruned;
        report.rms_before_mm > 0.9 || (total >= 8 && report.pruned * 10 > total * 4)
    }

    /// The file name of this map in a library folder: the name, made file-name safe
    /// ([`file_stem`]), plus the suffix. The id inside the file is the identity; the file name
    /// is for humans and follows the name, so a rename moves the file.
    pub fn file_name(&self) -> String {
        format!("{}{STORED_MAP_SUFFIX}", file_stem(&self.name))
    }

    /// Writes the map into `dir` as [`file_name`](Self::file_name) (via a temporary file, so a
    /// crash never leaves half a map). Another map's file is never overwritten: since the file
    /// name follows the map name, two maps could otherwise share one — a different id (or an
    /// unreadable file) at the target path is refused; the same id is this map saved again.
    pub fn save_in(&self, dir: &Path) -> std::io::Result<PathBuf> {
        std::fs::create_dir_all(dir)?;
        let path = dir.join(self.file_name());
        if path.exists() {
            match Self::load(&path) {
                Ok(other) if other.id == self.id => {}
                _ => {
                    return Err(std::io::Error::new(
                        std::io::ErrorKind::AlreadyExists,
                        format!("{}: another marker map or an unreadable file has this name", path.display()),
                    ))
                }
            }
        }
        let tmp = dir.join(format!("{}.tmp", self.file_name()));
        std::fs::write(&tmp, serde_json::to_string_pretty(self).map_err(std::io::Error::other)?)?;
        std::fs::rename(&tmp, &path)?;
        Ok(path)
    }

    /// Gives the map a new name in the library `dir` and returns the renamed map. The id stays
    /// (projects and passes remember a map by its id), the file follows the new name
    /// ([`file_name`](Self::file_name)) and the old file is gone afterwards.
    ///
    /// The new file is written completely first (a temporary name, then a rename), so an error
    /// or a power cut never loses the map. Another map is never overwritten: a name taken by a
    /// map with a different id is an error, compared as file names case-insensitively (Windows
    /// file names are case-insensitive, so "Desk" taken refuses "desk" too) — changing only
    /// the case of this map's own name works, on Windows as a rewrite of the same file. An
    /// empty or only-spaces name is an error. Characters Windows forbids in file names are
    /// replaced in the file name ([`file_stem`]), so any other name works.
    pub fn rename_in(&self, dir: &Path, new_name: &str) -> std::io::Result<Self> {
        let name = new_name.trim();
        if name.is_empty() {
            return Err(std::io::Error::new(std::io::ErrorKind::InvalidInput, "a marker map name is empty or only spaces"));
        }
        let mut updated = self.clone();
        updated.name = name.to_string();
        let old_path = dir.join(self.file_name());
        let new_path = dir.join(updated.file_name());

        // Never overwrite another map: the file name must not be taken by a map with a
        // different id, and a file at the target path that is not this map's own file is left
        // alone (it may be unreadable, so `list` does not see it).
        for other in Self::list(dir) {
            if other.id != self.id && other.file_name().to_lowercase() == updated.file_name().to_lowercase() {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::AlreadyExists,
                    format!("the name '{name}' is taken by another marker map"),
                ));
            }
        }
        if new_path.exists() && !same_file(&old_path, &new_path) {
            return Err(std::io::Error::new(
                std::io::ErrorKind::AlreadyExists,
                format!("{} exists and is not this map's file", new_path.display()),
            ));
        }

        // The new file completely first (temporary name, then rename), so an error or a power
        // cut never loses the map.
        std::fs::create_dir_all(dir)?;
        let tmp = dir.join(format!("{}.tmp", updated.file_name()));
        std::fs::write(&tmp, serde_json::to_string_pretty(&updated).map_err(std::io::Error::other)?)?;
        std::fs::rename(&tmp, &new_path)?;

        // The old file is gone afterwards — unless old and new are one file (Windows: a
        // case-only different name is the same file; removing the old path would delete the
        // renamed map).
        if old_path.exists() && !same_file(&old_path, &new_path) {
            std::fs::remove_file(&old_path)?;
        }
        Ok(updated)
    }

    pub fn load(path: &Path) -> std::io::Result<Self> {
        let mut stored: Self = serde_json::from_str(&std::fs::read_to_string(path)?).map_err(std::io::Error::other)?;
        // Ids of later markers continue after the loaded ones.
        stored.map.continue_ids();
        if stored.id.is_empty() || stored.id.contains(['/', '\\', '.']) {
            return Err(std::io::Error::other(format!("{}: not a valid marker map id", path.display())));
        }
        Ok(stored)
    }

    /// Every readable marker map in `dir`, oldest first. Unreadable files are skipped with a
    /// warning; a missing folder is an empty library.
    pub fn list(dir: &Path) -> Vec<Self> {
        let Ok(entries) = std::fs::read_dir(dir) else { return Vec::new() };
        let mut maps: Vec<Self> = entries
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.ends_with(STORED_MAP_SUFFIX)))
            .filter_map(|p| match Self::load(&p) {
                Ok(m) => Some(m),
                Err(e) => {
                    log::warn!("marker map {} skipped: {e}", p.display());
                    None
                }
            })
            .collect();
        maps.sort_by(|a, b| (a.created_unix_s, &a.id).cmp(&(b.created_unix_s, &b.id)));
        maps
    }
}

/// A map name as a file-name stem: the characters Windows forbids in file names
/// (`< > : " / \ | ? *` and control characters) replaced by `_`, trailing dots and spaces
/// removed (Windows strips them, so "Desk." and "Desk" would be one file there), a reserved
/// device name (CON, PRN, AUX, NUL, COM1-9, LPT1-9 — refused whatever the extension) prefixed
/// with `_`, and never empty.
fn file_stem(name: &str) -> String {
    let replaced: String = name
        .chars()
        .map(|c| match c {
            '<' | '>' | ':' | '"' | '/' | '\\' | '|' | '?' | '*' => '_',
            c if (c as u32) < 32 => '_',
            c => c,
        })
        .collect();
    let trimmed = replaced.trim_end_matches(['.', ' ']);
    let stem = if trimmed.is_empty() { "_" } else { trimmed };
    let first = stem.to_uppercase();
    let first = first.split('.').next().unwrap_or("");
    let reserved = matches!(
        first,
        "CON" | "PRN" | "AUX" | "NUL"
            | "COM1" | "COM2" | "COM3" | "COM4" | "COM5" | "COM6" | "COM7" | "COM8" | "COM9"
            | "LPT1" | "LPT2" | "LPT3" | "LPT4" | "LPT5" | "LPT6" | "LPT7" | "LPT8" | "LPT9"
    );
    if reserved {
        format!("_{stem}")
    } else {
        stem.to_string()
    }
}

/// Whether two paths are one file. On Windows file names are case-insensitive, so a case-only
/// difference (`desk…` / `Desk…`) is the same file: `canonicalize` asks the file system and
/// returns the on-disk name, which makes the two paths equal. On Unix they are two files.
/// False when either path does not exist.
fn same_file(a: &Path, b: &Path) -> bool {
    match (std::fs::canonicalize(a), std::fs::canonicalize(b)) {
        (Ok(x), Ok(y)) => x == y,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constellation::tests::constellation;

    fn temp_library(test: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("scancraft-markermaps-{}-{test}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    fn test_map(name: &str, seed: u64) -> StoredMarkerMap {
        StoredMarkerMap::from_markers(name, MapOrigin::Imported { file: "x.mkf".into() }, constellation(seed, 8).into_iter().map(|p| (p, 6.0)))
    }

    fn map_files(dir: &Path) -> Vec<PathBuf> {
        std::fs::read_dir(dir)
            .map(|entries| {
                entries
                    .flatten()
                    .map(|e| e.path())
                    .filter(|p| p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.ends_with(STORED_MAP_SUFFIX)))
                    .collect()
            })
            .unwrap_or_default()
    }

    #[test]
    fn a_stored_map_round_trips_and_lists() {
        let dir = std::env::temp_dir().join(format!("scancraft-markermaps-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let a = StoredMarkerMap::from_markers("Desk", MapOrigin::Imported { file: "marker_framework.mkf".into() }, constellation(3, 8).into_iter().map(|p| (p, 6.0)));
        let b = StoredMarkerMap::from_markers("Wall", MapOrigin::Imported { file: "x.mkf".into() }, constellation(4, 3).into_iter().map(|p| (p, 6.0)));
        assert_ne!(a.id, b.id);
        assert!(a.usable() && !b.usable());
        a.save_in(&dir).unwrap();
        b.save_in(&dir).unwrap();
        std::fs::write(dir.join("broken.markermap.json"), "{").unwrap();
        let listed = StoredMarkerMap::list(&dir);
        std::fs::remove_dir_all(&dir).ok();
        assert_eq!(listed.len(), 2, "the broken file is skipped");
        let back = listed.iter().find(|m| m.id == a.id).unwrap();
        assert_eq!(back, &a);
        let mut map = back.map.clone();
        assert_eq!(map.add(Vec3::ZERO, 6.0), 8, "new ids continue after the stored ones");
    }

    #[test]
    fn renaming_keeps_the_id_and_moves_the_file() {
        let dir = temp_library("rename");
        let map = test_map("Desk", 3);
        map.save_in(&dir).unwrap();
        let old_path = dir.join(map.file_name());
        let updated = map.rename_in(&dir, "Bench").unwrap();
        assert_eq!(updated.id, map.id, "the id stays");
        assert_eq!(updated.name, "Bench");
        let new_path = dir.join(updated.file_name());
        assert_ne!(old_path, new_path);
        assert!(new_path.is_file(), "the file follows the new name");
        assert!(!old_path.exists(), "the old file is gone");
        assert_eq!(StoredMarkerMap::load(&new_path).unwrap(), updated);
        // The library lists one map, under the new name, still found by its id.
        let listed = StoredMarkerMap::list(&dir);
        assert_eq!(listed.len(), 1);
        assert_eq!(listed[0].id, map.id);
        assert_eq!(listed[0].name, "Bench");
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn a_taken_name_is_refused() {
        let dir = temp_library("taken");
        let a = test_map("Desk", 3);
        let b = test_map("Wall", 4);
        let c = test_map("a<b", 5);
        a.save_in(&dir).unwrap();
        b.save_in(&dir).unwrap();
        c.save_in(&dir).unwrap();
        // The exact name of another map.
        let err = b.rename_in(&dir, "Desk").unwrap_err();
        assert_eq!(err.kind(), std::io::ErrorKind::AlreadyExists);
        // A case-variant of it: Windows file names are case-insensitive, so "desk" would be
        // the same file as "Desk".
        assert_eq!(b.rename_in(&dir, "desk").unwrap_err().kind(), std::io::ErrorKind::AlreadyExists);
        // A different name that sanitizes to the same file name ("a<b" and "a>b" both give
        // a_b.markermap.json).
        assert_eq!(b.rename_in(&dir, "a>b").unwrap_err().kind(), std::io::ErrorKind::AlreadyExists);
        // Nothing changed: all three maps are still listed with their names.
        let listed = StoredMarkerMap::list(&dir);
        assert_eq!(listed.len(), 3);
        for name in ["Desk", "Wall", "a<b"] {
            assert!(listed.iter().any(|m| m.name == name), "{name} still listed");
        }
        assert_eq!(map_files(&dir).len(), 3);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn an_empty_or_only_spaces_name_is_refused() {
        let dir = temp_library("empty");
        let map = test_map("Desk", 3);
        map.save_in(&dir).unwrap();
        for bad in ["", "   ", "\t\n "] {
            let err = map.rename_in(&dir, bad).unwrap_err();
            assert_eq!(err.kind(), std::io::ErrorKind::InvalidInput, "name {bad:?}");
        }
        // The map and its file are untouched.
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1);
        assert!(dir.join(map.file_name()).is_file());
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn windows_forbidden_characters_in_a_name_work() {
        let dir = temp_library("forbidden");
        let map = test_map("Desk", 3);
        map.save_in(&dir).unwrap();
        let updated = map.rename_in(&dir, "Site <A>: \"bench\"?*/\\|").unwrap();
        assert_eq!(updated.name, "Site <A>: \"bench\"?*/\\|", "the name itself is kept");
        assert_eq!(updated.id, map.id);
        let file = updated.file_name();
        for c in ['<', '>', ':', '"', '/', '\\', '|', '?', '*'] {
            assert!(!file.contains(c), "file name {file:?} contains {c:?}");
        }
        let path = dir.join(&file);
        assert!(path.is_file());
        assert!(!dir.join(map.file_name()).exists(), "the old file is gone");
        let back = StoredMarkerMap::load(&path).unwrap();
        assert_eq!(back.name, updated.name);
        assert_eq!(back.id, map.id);
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn the_file_stem_makes_any_name_file_name_safe() {
        assert_eq!(file_stem("Desk"), "Desk");
        assert_eq!(file_stem("a<b>c:d\"e/f\\g|h?i*j"), "a_b_c_d_e_f_g_h_i_j");
        assert_eq!(file_stem("line\nbreak"), "line_break", "control characters are replaced");
        assert_eq!(file_stem("Desk."), "Desk", "trailing dots are stripped");
        assert_eq!(file_stem("Desk. "), "Desk", "trailing dots and spaces are stripped");
        assert_eq!(file_stem("..."), "_", "never empty");
        assert_eq!(file_stem("CON"), "_CON", "reserved device names are refused by Windows");
        assert_eq!(file_stem("con"), "_con");
        assert_eq!(file_stem("COM1"), "_COM1");
        assert_eq!(file_stem("LPT9"), "_LPT9");
        assert_eq!(file_stem("COM0"), "COM0", "not a reserved name");
        assert_eq!(file_stem("console"), "console", "not a reserved name");
    }

    #[test]
    fn a_case_only_rename_leaves_one_file() {
        let dir = temp_library("case");
        let map = test_map("Desk", 3);
        map.save_in(&dir).unwrap();
        let updated = map.rename_in(&dir, "desk").unwrap();
        assert_eq!(updated.id, map.id);
        assert_eq!(updated.name, "desk");
        // Exactly one map file in the library — on Windows the case-only different name is
        // the same file, rewritten; on Unix the old file is removed.
        let files = map_files(&dir);
        assert_eq!(files.len(), 1, "one file: {files:?}");
        let back = StoredMarkerMap::load(&files[0]).unwrap();
        assert_eq!(back.id, map.id);
        assert_eq!(back.name, "desk");
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn a_rename_that_keeps_the_file_name_rewrites_the_same_file() {
        let dir = temp_library("stem");
        // "a<b" and "a>b" sanitize to the same file name: the rename rewrites that one file
        // (atomically), it must not refuse it as "existing" nor delete it as "the old file".
        let map = test_map("a<b", 3);
        map.save_in(&dir).unwrap();
        let file_name = map.file_name();
        assert_eq!(file_name, "a_b.markermap.json");
        let updated = map.rename_in(&dir, "a>b").unwrap();
        assert_eq!(updated.file_name(), file_name);
        assert_eq!(updated.name, "a>b");
        let files = map_files(&dir);
        assert_eq!(files.len(), 1, "one file: {files:?}");
        let back = StoredMarkerMap::load(&dir.join(&file_name)).unwrap();
        assert_eq!(back.name, "a>b");
        assert_eq!(back.id, map.id);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn renaming_a_map_without_a_library_file_writes_the_new_one() {
        let dir = temp_library("nosave");
        let map = test_map("Desk", 3); // never saved in this library
        let updated = map.rename_in(&dir, "Bench").unwrap();
        assert_eq!(updated.id, map.id);
        let path = dir.join(updated.file_name());
        assert!(path.is_file());
        assert_eq!(StoredMarkerMap::load(&path).unwrap().name, "Bench");
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn save_in_never_overwrites_another_map() {
        let dir = temp_library("saveguard");
        let a = test_map("Desk", 3);
        a.save_in(&dir).unwrap();
        // A different map (different id) with the same name must not overwrite a's file.
        let b = test_map("Desk", 9);
        assert_ne!(a.id, b.id);
        let err = b.save_in(&dir).unwrap_err();
        assert_eq!(err.kind(), std::io::ErrorKind::AlreadyExists);
        assert_eq!(StoredMarkerMap::load(&dir.join(a.file_name())).unwrap(), a, "a's file is intact");
        // Saving the same map again (the same id) replaces its own file.
        a.save_in(&dir).unwrap();
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn same_file_knows_one_file_from_two() {
        let dir = temp_library("samefile");
        std::fs::create_dir_all(&dir).unwrap();
        let a = dir.join("Desk.markermap.json");
        let b = dir.join("Wall.markermap.json");
        std::fs::write(&a, "x").unwrap();
        std::fs::write(&b, "y").unwrap();
        assert!(same_file(&a, &a), "a path is its own file");
        assert!(!same_file(&a, &b), "two files are not one");
        assert!(!same_file(&a, &dir.join("missing.markermap.json")), "a missing path is no file");
        std::fs::remove_dir_all(&dir).ok();
    }
}
