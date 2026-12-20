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
/// Extension of a stored marker map file (`<id>.markermap.json`).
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
    /// Stable, unique, file-name safe (`mm-<unix ms>-<n>`).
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

    /// The file name of this map in a library or project folder.
    pub fn file_name(&self) -> String {
        format!("{}{STORED_MAP_SUFFIX}", self.id)
    }

    /// Writes the map into `dir` as [`file_name`](Self::file_name) (via a temporary file, so a
    /// crash never leaves half a map).
    pub fn save_in(&self, dir: &Path) -> std::io::Result<PathBuf> {
        std::fs::create_dir_all(dir)?;
        let path = dir.join(self.file_name());
        let tmp = dir.join(format!("{}.tmp", self.file_name()));
        std::fs::write(&tmp, serde_json::to_string_pretty(self).map_err(std::io::Error::other)?)?;
        std::fs::rename(&tmp, &path)?;
        Ok(path)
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
}
