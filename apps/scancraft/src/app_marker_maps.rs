//! Global Marker workflow (Revo Scan's "Global Markers"; `docs/architecture/scan-modes.md`
//! section 4): step 1 captures only the markers around a work area (**Capture Marker Map**: no
//! surface, the map is refined over every observation when the capture stops) or imports Revo
//! Scan's marker file; the map goes into a per-user library. Step 2: every capture with Global
//! Marker tracking tracks against the chosen map, unchanged, so its pass is in the map's frame;
//! a pass on a map that a placed pass also used takes that pass's placement, without Align.
//!
//! A child module of `app`, so it shares the app's private state.

use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use glam::Vec3;
use scancraft_core::Transform;
use scancraft_driver::{ScanConfig, TrackingMode};
use scancraft_markers::{MapOrigin, StoredMarkerMap, MIN_MAP_MARKERS};

use super::{Capture, ScanCraftApp, Tone};
use crate::worker::{MarkerPlan, MarkerSlot};

/// The library folder: `%LOCALAPPDATA%\ScanCraft\marker-maps` (tests: a fresh folder per app).
pub fn default_dir() -> PathBuf {
    #[cfg(test)]
    {
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        std::env::temp_dir().join(format!("scancraft-test-marker-maps-{}-{n}", std::process::id()))
    }
    #[cfg(not(test))]
    {
        crate::ai_pack::settings_dir().join("marker-maps")
    }
}

/// The marker map library and the workflow's state in one app.
pub struct MarkerMaps {
    /// Where library maps are stored.
    pub dir: PathBuf,
    /// The library (and maps of opened projects that are not in it), oldest first.
    pub maps: Vec<Arc<StoredMarkerMap>>,
    /// The map Global Marker captures track against; `None`: a growing map (as Marker tracking).
    pub chosen: Option<String>,
    /// The name the next captured or imported map gets (empty: "Marker map <n>").
    pub next_name: String,
    /// A running marker map capture: where its worker leaves the tracker's map.
    capture: Option<MarkerSlot>,
    /// Delete Marker Map asks first: the map in question.
    pub confirm_delete: Option<String>,
    /// The ids of the maps that have a file in `dir`, as last read or written: the Scan Setup
    /// asks on every redraw ([`Self::in_library`]).
    library_ids: HashSet<String>,
}

impl MarkerMaps {
    /// The library in `dir` (an empty one when the folder does not exist yet).
    pub fn open(dir: PathBuf) -> Self {
        let maps: Vec<Arc<StoredMarkerMap>> = StoredMarkerMap::list(&dir).into_iter().map(Arc::new).collect();
        let library_ids = maps.iter().map(|m| m.id.clone()).collect();
        Self { dir, maps, chosen: None, next_name: String::new(), capture: None, confirm_delete: None, library_ids }
    }

    /// Reads the library folder again (after another program or app instance added maps). The
    /// maps only an opened project brought along stay listed.
    pub fn reload(&mut self) {
        let on_disk: Vec<Arc<StoredMarkerMap>> = StoredMarkerMap::list(&self.dir).into_iter().map(Arc::new).collect();
        let extra: Vec<Arc<StoredMarkerMap>> = self.maps.iter().filter(|m| !on_disk.iter().any(|d| d.id == m.id)).cloned().collect();
        self.library_ids = on_disk.iter().map(|m| m.id.clone()).collect();
        self.maps = on_disk;
        self.maps.extend(extra);
        if self.chosen.as_ref().is_some_and(|id| !self.maps.iter().any(|m| &m.id == id)) {
            self.chosen = None;
        }
    }

    pub fn chosen_map(&self) -> Option<&Arc<StoredMarkerMap>> {
        let id = self.chosen.as_ref()?;
        self.maps.iter().find(|m| &m.id == id)
    }

    pub fn get(&self, id: &str) -> Option<&Arc<StoredMarkerMap>> {
        self.maps.iter().find(|m| m.id == id)
    }

    /// True while a marker map capture runs (from Capture Marker Map until it stops).
    pub fn capturing(&self) -> bool {
        self.capture.is_some()
    }

    /// Tests: as if a marker map capture were running (the slot a reset must not drop).
    #[cfg(test)]
    pub(crate) fn capturing_for_test(&mut self) {
        self.capture = Some(MarkerSlot::default());
    }

    /// Frames with markers the running marker map capture has kept for the refinement (0 when
    /// none runs).
    pub fn captured_frames(&self) -> usize {
        let Some(slot) = &self.capture else { return 0 };
        let handles = slot.lock().unwrap_or_else(|e| e.into_inner());
        handles.as_ref().map_or(0, |(_, obs)| obs.lock().unwrap_or_else(|e| e.into_inner()).len())
    }

    /// Ends the marker map capture state; its slot, if one ran.
    pub fn end_capture(&mut self) -> Option<MarkerSlot> {
        self.capture.take()
    }

    /// Adds a map (or replaces the entry with its id) and chooses it.
    fn add(&mut self, map: Arc<StoredMarkerMap>) {
        self.maps.retain(|m| m.id != map.id);
        self.chosen = Some(map.id.clone());
        self.maps.push(map);
    }

    /// A map an opened project brought along: listed (not stored in the library).
    pub fn know(&mut self, map: &Arc<StoredMarkerMap>) {
        if !self.maps.iter().any(|m| m.id == map.id) {
            self.maps.push(Arc::clone(map));
        }
    }

    /// The name for a new map: the typed one, else the first free "Marker map <n>".
    fn take_name(&mut self) -> String {
        let typed = std::mem::take(&mut self.next_name).trim().to_string();
        if !typed.is_empty() {
            return typed;
        }
        (1..).map(|n| format!("Marker map {n}")).find(|name| !self.maps.iter().any(|m| &m.name == name)).unwrap_or_default()
    }

    /// Whether `map` has a library file (maps from an opened project may not), as the folder
    /// was last read or written: no disk access, it is asked while drawing (review markers-5).
    /// Known by the id inside the files, so an old id-named file (0.4.0 or earlier) and a file
    /// written under a plain name by a test build count too (review map-code-3).
    pub fn in_library(&self, map: &StoredMarkerMap) -> bool {
        self.library_ids.contains(&map.id)
    }
}

/// One line about a map for lists and tooltips: "16 markers · captured, 0.06 mm".
pub fn map_summary(map: &StoredMarkerMap) -> String {
    let source = match &map.origin {
        MapOrigin::Captured { rms_after_mm, .. } => format!("captured, {rms_after_mm:.2} mm"),
        MapOrigin::Imported { file } => format!("imported from {file}"),
    };
    format!("{} markers · {source}", map.len())
}

impl ScanCraftApp {
    /// What a Start Capture with the current settings does about markers, in words (R13): which
    /// of "tracks against a chosen map", "builds one while capturing" and "captures a marker map"
    /// it is. `None` when the tracking is not Global Marker.
    pub fn global_marker_plan(&self) -> Option<String> {
        if self.scan_config.tracking != TrackingMode::GlobalMarker {
            return None;
        }
        if self.marker_maps.capturing() {
            return Some("Capturing a marker map".to_string());
        }
        Some(match self.marker_maps.chosen_map() {
            Some(m) if m.usable() => format!("Tracks against map {}", m.name),
            Some(m) => format!("Map {} has too few markers: builds one while capturing", m.name),
            None => "No map chosen: builds one while capturing".to_string(),
        })
    }

    /// Capture Marker Map: starts a capture that keeps only the markers (Global Marker step 1).
    /// The map is refined and stored when the capture stops.
    pub fn capture_marker_map(&mut self) {
        if self.scan_config.tracking != TrackingMode::GlobalMarker {
            self.say(Tone::Warning, "Choose Global Marker tracking to capture a marker map");
            return;
        }
        if self.capture != Capture::Idle || self.marker_maps.capturing() {
            return;
        }
        self.marker_maps.capture = Some(MarkerSlot::default());
        self.continue_pass = None;
        self.begin_capture();
        if self.capture != Capture::Starting {
            // Not started (no scanner, a mode the scanner cannot run): the reason was said.
            self.marker_maps.capture = None;
        }
    }

    /// The marker map a new capture with `scan_config` tracks against (Global Marker step 2).
    pub(super) fn marker_map_for_capture(&self, scan_config: &ScanConfig) -> Option<Arc<StoredMarkerMap>> {
        if scan_config.tracking != TrackingMode::GlobalMarker || self.marker_maps.capturing() {
            return None;
        }
        self.marker_maps.chosen_map().filter(|m| m.usable()).cloned()
    }

    /// The placement (project <- pass) of a placed pass tracked against map `id`.
    pub(super) fn placed_pass_on_map(&self, id: &str) -> Option<Transform> {
        self.passes.iter().find(|p| p.meta.alignment.is_placed() && p.meta.marker_map.as_ref().is_some_and(|m| m.id == id)).map(|p| p.meta.transform)
    }

    /// What the scan worker of pass `pass` does with markers: a marker map capture leaves its map
    /// in a slot the app refines from; a pass with a stored map tracks against it (a continued
    /// pass against the map it started with).
    pub(super) fn marker_plan(&self, pass: u32, scan_config: &ScanConfig) -> MarkerPlan {
        use scancraft_pipeline::GlobalMarkerStep;
        if scan_config.tracking != TrackingMode::GlobalMarker {
            return MarkerPlan::default();
        }
        if let Some(slot) = &self.marker_maps.capture {
            return MarkerPlan { step: GlobalMarkerStep::CaptureMap, slot: Some(Arc::clone(slot)), ..Default::default() };
        }
        match self.passes.iter().find(|p| p.id == pass).and_then(|p| p.meta.marker_map.as_ref()) {
            Some(map) => MarkerPlan { step: GlobalMarkerStep::Track(map.map.clone()), slot: None, ..Default::default() },
            None => MarkerPlan::default(),
        }
    }

    /// Ends a marker map capture: refines the captured map over every observation, stores it in
    /// the library and chooses it for the next Global Marker captures.
    pub(super) fn store_captured_marker_map(&mut self, slot: &MarkerSlot) {
        let handles = slot.lock().unwrap_or_else(|e| e.into_inner()).take();
        let Some((map, observations)) = handles else {
            self.say(Tone::Warning, "No marker map: the capture ended before any frame was processed");
            return;
        };
        let name = self.marker_maps.take_name();
        let (stored, report) = StoredMarkerMap::captured(name, &map, &observations);
        log::info!(
            "marker map capture: {} markers, refine {:.3} -> {:.3} mm, {} outliers, {} pruned, {} weak left out",
            stored.len(), report.rms_before_mm, report.rms_after_mm, report.outliers, report.pruned, report.weak_left_out
        );
        if !stored.usable() {
            self.last_capture = Some(super::LastCapture {
                pass: None,
                map: Some(super::MapResult { name: stored.name.clone(), markers: stored.len(), rms_mm: None, usable: false }),
            });
            self.marker_maps.next_name = stored.name.clone();
            // Review map-code-9: name the real reason — entries seen too few times, or left
            // out as weak (few kept observations or residuals far above the map's), not always
            // "seen in at least two frames".
            let reason = if report.weak_left_out > 0 {
                format!("{} left out as weak (too few frames or residuals far above the map's)", report.weak_left_out)
            } else {
                format!("{} seen too few times", report.pruned)
            };
            self.say(
                Tone::Warning,
                format!(
                    "No marker map kept: {} markers remain ({reason}), {MIN_MAP_MARKERS} are needed. Capture again and move more slowly.",
                    stored.len()
                ),
            );
            return;
        }
        let saved = stored.save_in(&self.marker_maps.dir);
        if saved.is_ok() {
            self.marker_maps.library_ids.insert(stored.id.clone());
        }
        let (name, n, rms) = (stored.name.clone(), stored.len(), report.rms_after_mm);
        self.last_capture = Some(super::LastCapture {
            pass: None,
            map: Some(super::MapResult { name: name.clone(), markers: n, rms_mm: Some((report.rms_before_mm, report.rms_after_mm)), usable: true }),
        });
        self.marker_maps.add(Arc::new(stored));
        // Kept, but said: a map that mixed markers moving differently (a turntable turned while
        // Motion was Handheld, an object moved) gives wrong poses in step 2.
        let doubt = StoredMarkerMap::doubtful(&report, n).then(|| {
            format!(
                " · check it: {} of {} markers were seen too few times and the frames agreed to {:.2} mm before refining. If something moved during the capture, capture again (on a turntable with Motion: Turntable).",
                report.pruned,
                n + report.pruned,
                report.rms_before_mm
            )
        });
        // Review map-code-9: say how many stickers were left out as weak.
        let weak_note = if report.weak_left_out > 0 {
            format!(" · {} weak left out", report.weak_left_out)
        } else {
            String::new()
        };
        match saved {
            Ok(_) if doubt.is_some() => self.say(Tone::Warning, format!("{name} saved · {n} markers{weak_note}{}", doubt.unwrap_or_default())),
            Ok(_) => self.say(Tone::Success, format!("{name} saved · {n} markers{weak_note}, {rms:.2} mm RMS · Global Marker captures now track against it")),
            Err(e) => self.say(Tone::Warning, format!("{name} is used for this session but could not be saved in the library: {e}")),
        }
    }

    /// Import Revo Markers…: Revo Scan's marker file (`marker_framework.mkf` of a Revo project)
    /// as a library map. Its frame is the Revo scan's, so passes tracked against it land where
    /// that scan is.
    pub fn import_revo_markers(&mut self, path: &Path) {
        let markers = match scancraft_io::read_marker_framework(path) {
            Ok(m) => m,
            Err(e) => {
                self.say(Tone::Error, format!("Not imported: {e}"));
                return;
            }
        };
        let file = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let typed = self.marker_maps.next_name.trim().to_string();
        let name = if !typed.is_empty() {
            typed
        } else {
            // A Revo project's file is always `marker_framework.mkf`: name it after the project.
            let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
            let folder = path.parent().and_then(|p| p.file_name()).map(|n| n.to_string_lossy().into_owned());
            match folder {
                Some(f) if stem.eq_ignore_ascii_case("marker_framework") && !f.is_empty() => f,
                _ => stem,
            }
        };
        let stored = StoredMarkerMap::from_markers(
            name,
            MapOrigin::Imported { file },
            markers.iter().map(|m| (Vec3::new(m.centre[0] as f32, m.centre[1] as f32, m.centre[2] as f32), 2.0 * m.radius_mm)),
        );
        if !stored.usable() {
            self.say(Tone::Warning, format!("Not imported: the file has {} markers, {MIN_MAP_MARKERS} are needed", stored.len()));
            return;
        }
        self.marker_maps.next_name.clear();
        let saved = stored.save_in(&self.marker_maps.dir);
        if saved.is_ok() {
            self.marker_maps.library_ids.insert(stored.id.clone());
        }
        let (name, n) = (stored.name.clone(), stored.len());
        self.marker_maps.add(Arc::new(stored));
        match saved {
            Ok(_) => self.say(Tone::Success, format!("{name} imported · {n} markers · Global Marker captures now track against it")),
            Err(e) => self.say(Tone::Warning, format!("{name} is used for this session but could not be saved in the library: {e}")),
        }
    }

    /// Chooses the map Global Marker captures track against (`None`: a growing map).
    pub fn choose_marker_map(&mut self, id: Option<String>) {
        self.marker_maps.chosen = id.filter(|id| self.marker_maps.get(id).is_some());
    }

    /// Delete Marker Map: removes a map from the library (passes already tracked against it keep
    /// their copy in the project). The file is found by the id inside it, so the map's own file
    /// is removed, never another map's of the same name (review map-code-3).
    pub fn delete_marker_map(&mut self, id: &str) {
        let Some(map) = self.marker_maps.get(id).cloned() else { return };
        if let Some(path) = StoredMarkerMap::find_file(&self.marker_maps.dir, id) {
            if let Err(e) = std::fs::remove_file(&path) {
                self.say(Tone::Error, format!("{} could not be deleted: {e}", map.name));
                return;
            }
        }
        self.marker_maps.maps.retain(|m| m.id != id);
        self.marker_maps.library_ids.remove(id);
        if self.marker_maps.chosen.as_deref() == Some(id) {
            self.marker_maps.chosen = None;
        }
        self.say(Tone::Normal, format!("{} deleted from the library", map.name));
    }

    /// Maps that passes of the shown project were tracked against are listed too (an opened
    /// project from another PC brings its maps along).
    pub(crate) fn know_project_marker_maps(&mut self) {
        let maps: Vec<Arc<StoredMarkerMap>> = self.passes.iter().filter_map(|p| p.meta.marker_map.clone()).collect();
        for m in &maps {
            self.marker_maps.know(m);
        }
    }
}

// ------------------------------------------------------------------ locating by markers

/// Fewest markers a capture that must find its place by markers (Continue Pass)
/// needs to locate against: a fixed marker pose takes four (`MarkerTrackerConfig::fixed_min_inliers`).
pub(crate) const LOCATE_MIN_MARKERS: usize = MIN_MAP_MARKERS;

/// The distinct markers of a list (centres closer than `SAME_MARKER_MM` count once) with their
/// diameters (6 mm when unknown): what a seed is made of, and what a refusal counts.
fn distinct_markers(markers: impl IntoIterator<Item = (Vec3, Option<f32>)>) -> Vec<(Vec3, f32)> {
    let near = crate::project::SAME_MARKER_MM;
    let mut kept: Vec<(Vec3, f32)> = Vec::new();
    for (c, radius) in markers {
        if c.is_finite() && !kept.iter().any(|(k, _)| k.distance(c) < near) {
            kept.push((c, radius.filter(|r| *r > 0.0).map_or(6.0, |r| 2.0 * r)));
        }
    }
    kept
}

/// A marker map to seed a capture's marker tracker with (`PipelineOptions::marker_seed`): the
/// markers' centres and diameters (twice the radius where known, else Revo's 6 mm stickers),
/// markers within `project::SAME_MARKER_MM` of an earlier one left out. `None` with fewer than
/// [`LOCATE_MIN_MARKERS`].
pub(crate) fn marker_seed(markers: impl IntoIterator<Item = (Vec3, Option<f32>)>) -> Option<scancraft_markers::MarkerMap> {
    let kept = distinct_markers(markers);
    if kept.len() < LOCATE_MIN_MARKERS {
        return None;
    }
    let mut map = scancraft_markers::MarkerMap::new();
    for (c, d) in kept {
        map.add(c, d);
    }
    Some(map)
}

impl ScanCraftApp {
    /// Whether a capture that has to find its place lacks what it finds it by: laser lines with
    /// Marker tracking (or Global Marker without a stored map) are placed by markers only, those
    /// tracked on the dot pattern by the frames the pass kept (`Tracker::place_frames`).
    /// `continue_pass`: the pass to continue, judged on the settings it is captured with
    /// (`continued_config`: the pass's own scan mode and tracking, not the card's); `None`: a new
    /// pass with the card's settings (a new pass is a fresh scan: it never has to locate).
    pub(crate) fn locate_blocked(&self, continue_pass: Option<u32>) -> Option<String> {
        let config = match continue_pass {
            Some(id) => super::continued_config(&self.passes.iter().find(|p| p.id == id)?.meta.scan_config, &self.scan_config),
            None => self.scan_config.clone(),
        };
        self.locate_blocked_with(&config, continue_pass)
    }

    /// Why the connected scanner sends no colour pictures in a pass with `config`, with Record colour on.
    fn no_colour(&self, config: &ScanConfig) -> Option<String> {
        self.connection.as_ref()?.capabilities.scan_color_refusal(&ScanConfig { color_texture: true, ..config.clone() })
    }

    /// What the setup says before a pass that nothing could be added to later: the place in one tracked
    /// on the dot pattern is found by its colour pictures, and it will have none.
    pub(crate) fn not_continuable(&self) -> Option<&'static str> {
        let without = scancraft_pipeline::dot_place_default(&self.scan_config) && !self.record_colour().on;
        without.then_some("Without colour, Continue Pass will not work for this pass: the scanner finds its place again by the colour pictures.")
    }

    /// `locate_blocked` for a capture that starts with `config`.
    pub(crate) fn locate_blocked_with(&self, config: &ScanConfig, continue_pass: Option<u32>) -> Option<String> {
        // Laser lines placed by the dot pattern: on what the pass has kept of it.
        if let Some(id) = continue_pass.filter(|_| scancraft_pipeline::wide_dots_default(config)) {
            let p = self.passes.iter().find(|p| p.id == id)?;
            // The desk in the pictures stands still while the object turns, and the laser lines are too
            // few for the dots: such a pass was never placed again (measured on the simulator).
            if config.turntable_mode.is_turntable() {
                return Some(format!("The scanner cannot find its place again in {}, a turntable pass with {} and {} tracking: start a new pass instead.", p.name, config.light.label(), config.tracking.label()));
            }
            let kept = match p.tracker.try_lock() {
                // (The last capture leaves it behind when it ends.)
                Ok(t) if !self.unfinished(id) => t.has_place_frames(),
                _ => return Some(super::history_ops::STILL_FINISHING.into()),
            };
            // Without colour pictures the new pass could not be continued either: say so.
            if let Some(why) = self.no_colour(config) {
                return Some(format!("The scanner finds its place again in {} by colour pictures, but {why}: start a new pass instead.", p.name));
            }
            return match (kept, p.rgb_keyframes.is_empty()) {
                (true, _) => None,
                (false, true) => Some(format!("{} was scanned without colour pictures, by which the scanner finds its place again: start a new pass with Record colour on.", p.name)),
                (false, false) => Some(format!("{} does not have what the scanner needs to find its place again: start a new pass instead.", p.name)),
            };
        }
        let stored_map = match continue_pass {
            Some(id) => self.passes.iter().find(|p| p.id == id).is_some_and(|p| p.meta.marker_map.is_some()),
            None => self.marker_map_for_capture(config).is_some(),
        };
        let by_markers = config.tracking == TrackingMode::Marker || (config.tracking == TrackingMode::GlobalMarker && !stored_map);
        if !crate::ui_viewport::pose_led(config) || !by_markers || self.marker_maps.capturing() {
            return None;
        }
        match continue_pass {
            Some(id) => {
                let p = self.passes.iter().find(|p| p.id == id)?;
                let n = distinct_markers(p.markers.iter().map(|m| (m.centre, m.radius_mm))).len();
                (n < LOCATE_MIN_MARKERS).then(|| {
                    format!("{} has {n} markers, the scanner needs {LOCATE_MIN_MARKERS} to find its place again: start a new pass instead.", p.name)
                })
            }
            None => None,
        }
    }
}
