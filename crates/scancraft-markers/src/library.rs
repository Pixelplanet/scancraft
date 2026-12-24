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
/// Extension of a stored marker map file (`<id>.markermap.json`; the id is the file name, as
/// 0.4.0 and earlier stored it — see `docs/reports/2026-12-24-marker-map-doubles.md`, review
/// step 1: name-based file names made delete, save, rename and long names collide).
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
    /// remember a map by this id, so a rename never changes it; the id is also the file name
    /// ([`file_name`](Self::file_name]), so every map has its own file whatever its name.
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
    /// other: most of them were seen too few times (`pruned`), or the observations were far from
    /// the map before refining. `pruned` counts entries seen fewer than `min_observations` times
    /// on the raw capture state (review map-code-6: with join candidates it comes from the first
    /// refinement); entries left out as weak are in `weak_left_out`, not here. Measured on the simulator (2026-12-12): maps that mixed the markers
    /// of a turning turntable with the table's pruned 49 of 61, 36 of 67 and 7 of 12 markers with
    /// 1.06-1.28 mm before refining, while a right map pruned 1 of 16 at 0.40 mm. The refined RMS
    /// says nothing here (0.02-0.05 mm on the wrong maps: refinement fits what it keeps).
    pub fn doubtful(report: &RefineReport, kept: usize) -> bool {
        let total = kept + report.pruned;
        report.rms_before_mm > 0.9 || (total >= 8 && report.pruned * 10 > total * 4)
    }

    /// The file name of this map in a library folder: the id plus the suffix. The id is the
    /// file name (as 0.4.0 and earlier stored it), so two maps of the same name never share a
    /// file and a rename only rewrites the name inside the same file.
    pub fn file_name(&self) -> String {
        format!("{}{STORED_MAP_SUFFIX}", self.id)
    }

    /// The file of the map with `id` in `dir`, found by the id inside the files (not by the
    /// file name): files already written under a plain name by test builds are found too.
    /// `None` when no readable file in `dir` holds that id.
    pub fn find_file(dir: &Path, id: &str) -> Option<PathBuf> {
        let entries = std::fs::read_dir(dir).ok()?;
        entries
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.ends_with(STORED_MAP_SUFFIX)))
            .find(|p| Self::load(p).is_ok_and(|m| m.id == id))
    }

    /// Writes the map into `dir` as [`file_name`](Self::file_name) (via a temporary file, so a
    /// crash never leaves half a map). The id is the file name, so maps of the same name are
    /// both stored; saving a map again replaces its own file. A file at the target path whose
    /// id inside is a different map is refused, never overwritten. A file written under a plain
    /// name by an earlier test build that holds this id is replaced too: found before the
    /// write, removed only after the id-named file is complete, so one id is never listed
    /// twice (second review, finding 5: `rename_in` missed the overwrite guard and destroyed a
    /// foreign map's file, and both wrote a second file beside a plain-named one).
    fn store_in(&self, dir: &Path) -> std::io::Result<PathBuf> {
        std::fs::create_dir_all(dir)?;
        let path = dir.join(self.file_name());
        if path.exists() {
            match Self::load(&path) {
                Ok(other) if other.id == self.id => {}
                _ => {
                    return Err(std::io::Error::new(
                        std::io::ErrorKind::AlreadyExists,
                        format!("{}: another marker map or an unreadable file has this id as its file name", path.display()),
                    ))
                }
            }
        }
        // Other files holding this id (plain-named ones from an earlier test build).
        let mut old = Vec::new();
        if let Ok(entries) = std::fs::read_dir(dir) {
            for p in entries.flatten().map(|e| e.path()) {
                if p == path {
                    continue;
                }
                if p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.ends_with(STORED_MAP_SUFFIX)) && Self::load(&p).is_ok_and(|m| m.id == self.id) {
                    old.push(p);
                }
            }
        }
        let tmp = dir.join(format!("{}.tmp", self.file_name()));
        std::fs::write(&tmp, serde_json::to_string_pretty(self).map_err(std::io::Error::other)?)?;
        std::fs::rename(&tmp, &path)?;
        for p in old {
            if let Err(e) = std::fs::remove_file(&p) {
                log::warn!("marker map {}: the old file {} could not be removed: {e}", self.id, p.display());
            }
        }
        Ok(path)
    }

    /// Writes the map into `dir` as [`file_name`](Self::file_name); see [`store_in`](Self::store_in).
    pub fn save_in(&self, dir: &Path) -> std::io::Result<PathBuf> {
        self.store_in(dir)
    }

    /// Gives the map a new name in the library `dir` and returns the renamed map. The id stays
    /// (projects and passes remember a map by its id) and so does the file: the id is the file
    /// name, so the rename only rewrites the name inside the same file — written completely
    /// first (a temporary name, then a rename), so an error or a power cut never loses the map.
    /// The same guards as [`save_in`](Self::save_in) apply: a foreign file at the id-named path
    /// is refused, never overwritten, and a plain-named file holding this id is replaced.
    ///
    /// Names may repeat (two maps of the same name are two files); an empty or only-spaces name
    /// is an error. A map without a library file yet gets one written.
    pub fn rename_in(&self, dir: &Path, new_name: &str) -> std::io::Result<Self> {
        let name = new_name.trim();
        if name.is_empty() {
            return Err(std::io::Error::new(std::io::ErrorKind::InvalidInput, "a marker map name is empty or only spaces"));
        }
        let mut updated = self.clone();
        updated.name = name.to_string();
        updated.store_in(dir)?;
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
    fn renaming_keeps_the_id_and_rewrites_the_same_file() {
        let dir = temp_library("rename");
        let map = test_map("Desk", 3);
        map.save_in(&dir).unwrap();
        let path = dir.join(map.file_name());
        let updated = map.rename_in(&dir, "Bench").unwrap();
        assert_eq!(updated.id, map.id, "the id stays");
        assert_eq!(updated.name, "Bench");
        assert_eq!(updated.file_name(), map.file_name(), "the id is the file name: the file stays");
        assert!(path.is_file(), "the same file holds the new name");
        assert_eq!(StoredMarkerMap::load(&path).unwrap(), updated);
        // The library lists one map, under the new name, still found by its id.
        let listed = StoredMarkerMap::list(&dir);
        assert_eq!(listed.len(), 1);
        assert_eq!(listed[0].id, map.id);
        assert_eq!(listed[0].name, "Bench");
        assert_eq!(map_files(&dir).len(), 1, "one file");
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn names_may_repeat() {
        // The id is the file name, so a rename to a name another map has is allowed: the two
        // maps stay two files with two ids (review map-code-4: before this branch both were
        // stored, the name-based file name made the second save fail).
        let dir = temp_library("taken");
        let a = test_map("Desk", 3);
        let b = test_map("Wall", 4);
        a.save_in(&dir).unwrap();
        b.save_in(&dir).unwrap();
        let updated = b.rename_in(&dir, "Desk").unwrap();
        assert_eq!(updated.id, b.id);
        assert_eq!(updated.name, "Desk");
        let listed = StoredMarkerMap::list(&dir);
        assert_eq!(listed.len(), 2, "both maps listed");
        assert_eq!(listed.iter().filter(|m| m.name == "Desk").count(), 2, "two maps named Desk");
        assert_ne!(listed[0].id, listed[1].id);
        assert_eq!(map_files(&dir).len(), 2, "two files");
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
        // The name is kept verbatim inside the file; the file name is the id, so characters
        // Windows forbids in file names never reach a file name.
        let dir = temp_library("forbidden");
        let map = test_map("Desk", 3);
        map.save_in(&dir).unwrap();
        let updated = map.rename_in(&dir, "Site <A>: \"bench\"?*/\\|").unwrap();
        assert_eq!(updated.name, "Site <A>: \"bench\"?*/\\|", "the name itself is kept");
        assert_eq!(updated.id, map.id);
        let path = dir.join(updated.file_name());
        assert!(path.is_file());
        let back = StoredMarkerMap::load(&path).unwrap();
        assert_eq!(back.name, updated.name);
        assert_eq!(back.id, map.id);
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1);
        assert_eq!(map_files(&dir).len(), 1);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn a_case_only_rename_leaves_one_file() {
        let dir = temp_library("case");
        let map = test_map("Desk", 3);
        map.save_in(&dir).unwrap();
        let updated = map.rename_in(&dir, "desk").unwrap();
        assert_eq!(updated.id, map.id);
        assert_eq!(updated.name, "desk");
        // Exactly one map file in the library: the id is the file name, so any rename rewrites
        // the same file.
        let files = map_files(&dir);
        assert_eq!(files.len(), 1, "one file: {files:?}");
        let back = StoredMarkerMap::load(&files[0]).unwrap();
        assert_eq!(back.id, map.id);
        assert_eq!(back.name, "desk");
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1);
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
        // A different map with the same name is a different file (different id): both stored.
        let b = test_map("Desk", 9);
        assert_ne!(a.id, b.id);
        b.save_in(&dir).unwrap();
        assert_eq!(StoredMarkerMap::list(&dir).len(), 2);
        // A file at the id path whose content is another map (or unreadable) is refused, never
        // overwritten.
        let foreign = dir.join(a.file_name());
        std::fs::write(&foreign, serde_json::to_string_pretty(&b).unwrap()).unwrap();
        let err = a.save_in(&dir).unwrap_err();
        assert_eq!(err.kind(), std::io::ErrorKind::AlreadyExists);
        assert_eq!(StoredMarkerMap::load(&foreign).unwrap().id, b.id, "the foreign file is intact");
        // Saving the same map again (the same id) replaces its own file.
        std::fs::remove_file(&foreign).unwrap();
        a.save_in(&dir).unwrap();
        assert_eq!(StoredMarkerMap::list(&dir).len(), 2);
        std::fs::remove_dir_all(&dir).ok();
    }

    // ------------------------------------------------------ review step 1 (2026-12-24)
    // The review found that name-based file names break delete, save, rename and long names
    // (map-code-3, 4, 8, 11). The fix settles all four with one change: the id is the file
    // name again, as 0.4.0 and earlier stored it. These tests show each fault; they fail on
    // the name-based code and pass on the id-based one.

    /// map-code-3: deleting a map must remove ITS file, never another map's. With name-based
    /// file names an old id-named file and a new map of the same name collide: deleting the
    /// old one removes the new map's file. The id is the file name, so each map has its own
    /// file; `find_file` locates a map's file by the id inside it (also for files written
    /// under a plain name by test builds).
    #[test]
    fn deleting_a_map_removes_its_own_file_only() {
        let dir = temp_library("review-delete");
        // An old map stored by 0.4.0 or earlier: the file is named after its id.
        let old = test_map("Desk", 3);
        let old_path = dir.join(format!("{}{STORED_MAP_SUFFIX}", old.id));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(&old_path, serde_json::to_string_pretty(&old).unwrap()).unwrap();
        // A new map of the same name, saved now.
        let new = test_map("Desk", 9);
        assert_ne!(old.id, new.id);
        new.save_in(&dir).unwrap();
        // Both are listed.
        assert_eq!(StoredMarkerMap::list(&dir).len(), 2);
        // Deleting the old one removes the old file, not the new map's.
        let old_file = StoredMarkerMap::find_file(&dir, &old.id).expect("the old map's file is found by its id");
        std::fs::remove_file(&old_file).unwrap();
        assert!(!old_path.exists(), "the old id-named file is gone");
        let remaining = StoredMarkerMap::list(&dir);
        assert_eq!(remaining.len(), 1, "one map remains: {remaining:?}");
        assert_eq!(remaining[0].id, new.id, "the new map of the same name is still there");
        // And the new map's file is found by its id too.
        assert!(StoredMarkerMap::find_file(&dir, &new.id).is_some());
        assert!(StoredMarkerMap::find_file(&dir, &old.id).is_none(), "the deleted map's file is gone");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// map-code-3c: an old map on its own (id-named file) is found by `find_file`, so the app
    /// can show Delete and delete it; a name-based lookup misses it.
    #[test]
    fn an_old_id_named_file_is_found_by_its_id() {
        let dir = temp_library("review-oldalone");
        let old = test_map("Desk", 3);
        std::fs::create_dir_all(&dir).unwrap();
        let old_path = dir.join(format!("{}{STORED_MAP_SUFFIX}", old.id));
        std::fs::write(&old_path, serde_json::to_string_pretty(&old).unwrap()).unwrap();
        // The file name is the id, not the name.
        assert_eq!(old.file_name(), format!("{}{STORED_MAP_SUFFIX}", old.id), "the id is the file name");
        assert!(StoredMarkerMap::find_file(&dir, &old.id).is_some(), "found by the id inside the file");
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1);
        std::fs::remove_dir_all(&dir).ok();
    }

    /// map-code-4: a second map with the same name is saved too (before the name-based change
    /// both were stored; the name-based file name made the second save fail with
    /// AlreadyExists and the capture was lost after the program ended).
    #[test]
    fn two_maps_with_the_same_name_are_both_stored() {
        let dir = temp_library("review-samename");
        let a = test_map("Desk", 3);
        let b = test_map("Desk", 9);
        assert_ne!(a.id, b.id);
        a.save_in(&dir).unwrap();
        b.save_in(&dir).unwrap(); // must not fail with AlreadyExists
        // Case variants and sanitizing variants too ("desk", "Desk.", "a:b" beside "a/b").
        let c = test_map("desk", 11);
        let d = test_map("Desk.", 12);
        c.save_in(&dir).unwrap();
        d.save_in(&dir).unwrap();
        let e = test_map("a:b", 13);
        let f = test_map("a/b", 14);
        e.save_in(&dir).unwrap();
        f.save_in(&dir).unwrap();
        // All six are on disk and listed after a reload.
        let listed = StoredMarkerMap::list(&dir);
        assert_eq!(listed.len(), 6, "all six maps listed: {:?}", listed.iter().map(|m| &m.name).collect::<Vec<_>>());
        assert_eq!(map_files(&dir).len(), 6, "six files on disk");
        for m in [&a, &b, &c, &d, &e, &f] {
            assert!(StoredMarkerMap::find_file(&dir, &m.id).is_some(), "{} found by id", m.id);
        }
        std::fs::remove_dir_all(&dir).ok();
    }

    /// map-code-8: renaming a map stored by 0.4.0 or earlier (id-named file) leaves exactly
    /// one file and one entry; re-saving it afterwards does not double it either.
    #[test]
    fn renaming_an_old_id_named_map_leaves_one_file() {
        let dir = temp_library("review-renameold");
        let old = test_map("Desk", 3);
        std::fs::create_dir_all(&dir).unwrap();
        let old_path = dir.join(format!("{}{STORED_MAP_SUFFIX}", old.id));
        std::fs::write(&old_path, serde_json::to_string_pretty(&old).unwrap()).unwrap();
        // Rename: the id stays, the name inside the file changes, the file is the same.
        let updated = old.rename_in(&dir, "Bench").unwrap();
        assert_eq!(updated.id, old.id);
        assert_eq!(updated.name, "Bench");
        assert_eq!(map_files(&dir).len(), 1, "exactly one file: {:?}", map_files(&dir));
        let listed = StoredMarkerMap::list(&dir);
        assert_eq!(listed.len(), 1, "one entry");
        assert_eq!(listed[0].name, "Bench");
        assert_eq!(listed[0].id, old.id);
        // Re-saving the renamed map does not double it.
        updated.save_in(&dir).unwrap();
        assert_eq!(map_files(&dir).len(), 1, "still one file after re-save");
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1, "still one entry after re-save");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// map-code-11: a long name (238+ characters) is saved — the file name is the id, so the
    /// name length does not matter (Windows refuses name-based file names over ~236 chars).
    #[test]
    fn a_very_long_name_is_saved() {
        let dir = temp_library("review-longname");
        let long_name = "Desk ".repeat(60); // 300 characters
        assert!(long_name.len() >= 238);
        let map = test_map(&long_name, 3);
        map.save_in(&dir).unwrap();
        let listed = StoredMarkerMap::list(&dir);
        assert_eq!(listed.len(), 1);
        assert_eq!(listed[0].name, long_name);
        // Renaming to another long name works too (rename_in trims surrounding spaces).
        let longer = "Bench ".repeat(60);
        let updated = map.rename_in(&dir, &longer).unwrap();
        assert_eq!(updated.name, longer.trim());
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1);
        assert_eq!(map_files(&dir).len(), 1);
        std::fs::remove_dir_all(&dir).ok();
    }

    // ------------------------------------------------------ second review (2026-12-24)

    /// Second review, finding 5 (medium): `rename_in` wrote straight to the id-named path
    /// without `save_in`'s guard, so a foreign map's file sitting at that path was silently
    /// overwritten and destroyed. The rename must refuse it exactly like `save_in` does.
    #[test]
    fn rename_in_never_overwrites_another_maps_file() {
        let dir = temp_library("review2-renameguard");
        let a = test_map("Desk", 3);
        let b = test_map("Wall", 9);
        assert_ne!(a.id, b.id);
        // A foreign map B sits at A's id-named path (copied files, an old build, ...).
        std::fs::create_dir_all(&dir).unwrap();
        let foreign = dir.join(a.file_name());
        std::fs::write(&foreign, serde_json::to_string_pretty(&b).unwrap()).unwrap();
        let err = a.rename_in(&dir, "Bench").unwrap_err();
        assert_eq!(err.kind(), std::io::ErrorKind::AlreadyExists, "the rename refuses the foreign file");
        assert_eq!(StoredMarkerMap::load(&foreign).unwrap().id, b.id, "the foreign file is intact");
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1, "only the foreign map is listed");
        // On a free path (or its own file) the rename still works.
        std::fs::remove_file(&foreign).unwrap();
        a.save_in(&dir).unwrap();
        let updated = a.rename_in(&dir, "Bench").unwrap();
        assert_eq!(updated.name, "Bench");
        assert_eq!(updated.id, a.id);
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1);
        assert_eq!(map_files(&dir).len(), 1);
        std::fs::remove_dir_all(&dir).ok();
    }

    /// Second review, finding 5 (medium), the duplicate listing: a map stored under a plain
    /// name by an earlier test build (`Desk.markermap.json` holding its id) is written again
    /// under its id name on save or rename without removing the old file, and the library then
    /// lists the same id twice (and delete removes only one of the two files). Saving and
    /// renaming must leave exactly one file per id: the id-named file is written first and the
    /// plain-named one removed only after it is complete.
    #[test]
    fn saving_or_renaming_a_plain_named_file_leaves_one_file() {
        let dir = temp_library("review2-plainname");
        let map = test_map("Desk", 3);
        std::fs::create_dir_all(&dir).unwrap();
        let plain = dir.join(format!("Desk{STORED_MAP_SUFFIX}"));
        std::fs::write(&plain, serde_json::to_string_pretty(&map).unwrap()).unwrap();
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1, "the plain-named file is found by its id");
        // Save: the id-named file replaces the plain-named one.
        map.save_in(&dir).unwrap();
        assert_eq!(map_files(&dir).len(), 1, "one file after save: {:?}", map_files(&dir));
        assert_eq!(StoredMarkerMap::list(&dir).len(), 1, "one entry after save");
        assert!(dir.join(map.file_name()).is_file(), "the id-named file holds the map");
        // Rename from a plain-named file: the same.
        std::fs::remove_dir_all(&dir).ok();
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(&plain, serde_json::to_string_pretty(&map).unwrap()).unwrap();
        let updated = map.rename_in(&dir, "Bench").unwrap();
        assert_eq!(updated.name, "Bench");
        assert_eq!(map_files(&dir).len(), 1, "one file after rename: {:?}", map_files(&dir));
        let listed = StoredMarkerMap::list(&dir);
        assert_eq!(listed.len(), 1, "one entry after rename");
        assert_eq!(listed[0].name, "Bench");
        assert_eq!(listed[0].id, map.id);
        std::fs::remove_dir_all(&dir).ok();
    }

}
