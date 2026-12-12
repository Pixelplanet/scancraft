//! Application state and the actions behind every control: connecting, live capture, the
//! clean/mesh/export jobs, undo, and the viewport camera.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use eframe::egui::{self, TextureHandle, TextureOptions};
use scancraft_core::{BoundingBox, PointCloud};
use scancraft_driver::mock::MockDriver;
use scancraft_driver::{DeviceParam, DeviceTransport, DiscoveredDevice, DriverRegistry, ModeSupport, ScanConfig};
use scancraft_driver_revopoint::RevopointDriver;
use scancraft_mesh::Mesher;
use scancraft_render::{Camera, CameraPreset, MeshShading, PointShading};
use scancraft_slam::TrackingStatus;
use tokio::runtime::Runtime;
use tokio::sync::mpsc;

use crate::isolation::{self, ObjectPicking};
use crate::model::*;
use crate::project::{self, AlignMethod, AlignState, PassMeta, PassSource, PassStart, ProjectInfo};
use crate::scan_modes::{self, Choice};
use crate::stream_status::{StreamNote, StreamOp, StreamStart};
use crate::worker::{self, WorkerConfig};

#[path = "app_orient.rs"]
mod orient_ops;
pub(crate) use orient_ops::with_real_normals;
#[path = "app_project.rs"]
pub(crate) mod project_ops;
#[path = "app_tabs.rs"]
mod tab_ops;
#[path = "app_marker_maps.rs"]
pub(crate) mod marker_map_ops;
#[path = "app_view.rs"]
mod view_ops;
pub use view_ops::ViewFollow;
pub use orient_ops::{DatumKind, DatumPicking, OrientPreview, ScalePicking};
pub use project_ops::MarkerUse;
pub use tab_ops::{ClosePrompt, ProjectTab};

/// Live capture state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Capture {
    Idle,
    Starting,
    Running,
    Paused,
    Stopping,
}

/// What a left drag in the viewport does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NavTool {
    Orbit,
    Pan,
    Zoom,
}

/// Tone of the status bar message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tone {
    Normal,
    Success,
    Warning,
    Error,
}

/// Which camera image the bottom-left camera view displays.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum InsetView {
    #[default]
    Ir,
    Depth,
    Color,
}

/// Frames per second over a short window.
#[derive(Default)]
pub struct FpsMeter {
    stamps: std::collections::VecDeque<Instant>,
}

impl FpsMeter {
    pub fn tick(&mut self) {
        let now = Instant::now();
        self.stamps.push_back(now);
        while self.stamps.front().is_some_and(|t| now.duration_since(*t) > Duration::from_secs(2)) {
            self.stamps.pop_front();
        }
    }

    pub fn clear(&mut self) {
        self.stamps.clear();
    }

    /// `None` until there are enough recent frames to say.
    pub fn fps(&self) -> Option<f32> {
        let (first, last) = (self.stamps.front()?, self.stamps.back()?);
        if self.stamps.len() < 3 || last.elapsed() > Duration::from_millis(1500) {
            return None;
        }
        let span = last.duration_since(*first).as_secs_f32();
        (span > 0.0).then(|| (self.stamps.len() - 1) as f32 / span)
    }
}

pub struct Settings {
    pub min_mm: f32,
    pub max_mm: f32,
    pub point_budget: usize,
    /// Plane Cut: also delete this much above the plane (so what stood on the table comes apart
    /// from it), and run Isolate Object on the cut passes.
    pub plane_margin_mm: f32,
    pub plane_isolate: bool,
    /// Remove Outliers: neighbours and threshold (standard deviations), Merge's by default.
    pub sor_neighbors: usize,
    pub sor_std_dev: f32,
    /// Remove Strays: only on passes scanned with laser lines (the others have none).
    pub strays_laser_only: bool,
    pub voxel_mm: f32,
    pub crop_min: [f32; 3],
    pub crop_max: [f32; 3],
    /// Reconstruct: triangle size, smoothness (support radius in point spacings) and the
    /// feature-preserving smoothing applied right after.
    pub mc_cell_mm: f32,
    pub mesh_smoothness: f32,
    pub mesh_auto_smooth: usize,
    /// The user moved Triangle size or Then smooth: they no longer follow the scans
    /// ([`mesh_detail_defaults`]).
    pub mesh_detail_chosen: bool,
    /// Reconstruct: drop laser-line strays and points off the surface first, and cut the passes'
    /// listed marker stickers out and fill them from the surface around them
    /// (`scancraft_mesh::prepare_points`).
    pub mesh_suppress_artefacts: bool,
    pub mesh_remove_markers: bool,
    /// Smooth: strength (normal-filtering iterations) and how much edges are kept (0–1).
    pub smooth_iterations: usize,
    pub smooth_keep_edges: f32,
    /// Fill Holes: largest hole filled (boundary length) and whether the largest opening (the
    /// border of an open scan) stays open.
    pub fill_max_mm: f32,
    pub fill_keep_largest: bool,
    /// Make Solid: grid spacing of the solve and whether marker stickers are found and removed.
    pub solid_cell_mm: f32,
    pub solid_remove_markers: bool,
    /// Make Solid: keep edges sharp on the most trusted pass (highest merge weight).
    pub solid_sharp_top: bool,
    /// Make Solid: radius of a new kept-open marker (mm); 0 = estimated from the scan's hole.
    pub solid_keep_radius_mm: f32,
    /// Make Solid: cut and cap narrow tunnels through regions the scan never saw (the rim lip
    /// between two measured sheets). On the real Revo shell it takes the solid from genus 10 to 4
    /// in about 5-7 s. Off by default (user decision 2026-12-03): it also closes real
    /// through-holes that were scanned from one side only (5 of 12 plate variants in the sweep,
    /// `docs/reports/2026-12-03-solid-surgery.md`), and no rule tells the two apart, so the user
    /// turns it on where Make Solid left false tunnels.
    pub solid_close_tunnels: bool,
    pub decimate_ratio: f32,
    pub export_path: String,
    pub export_format: ExportFormat,
    /// The user picked the format / typed the file name in this session: the defaults (a mesh
    /// format once a mesh exists, the project's name) no longer apply.
    pub export_format_chosen: bool,
    pub export_path_chosen: bool,
    pub ip: String,
    /// Folder for Save / Open Project.
    pub project_path: String,
    /// Merge: statistical outlier removal and its threshold.
    pub merge_outliers: bool,
    pub merge_sigma: f32,
    /// Align, refine and merge whole passes, table and loose fragments included (otherwise
    /// each pass's object only).
    pub whole_scene: bool,
    /// Last file chosen for Import Scan, and last folder for Add Project: where their dialogs
    /// open next time.
    pub import_path: String,
    pub add_project_path: String,
    /// Optional live SAM 2.1 segmentation of RGB frames while capturing.
    pub live_ai_segment: bool,
    /// Erode live AI masks at the edge: 2 px when fresh, more with age when lagging behind the camera.
    pub live_ai_erode: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            min_mm: 150.0,
            max_mm: 450.0,
            point_budget: 3_000_000,
            plane_margin_mm: 0.5,
            plane_isolate: true,
            // Merge's statistical outlier step (12 neighbours, 3 sigma): the old 16 / 1.2 dropped
            // 85-99 % of the points on open edges and hole rims.
            sor_neighbors: 12,
            sor_std_dev: 3.0,
            strays_laser_only: true,
            voxel_mm: 0.8,
            crop_min: [-150.0, 100.0, -150.0],
            crop_max: [150.0, 450.0, 150.0],
            mc_cell_mm: 0.7,
            mesh_smoothness: 3.0,
            mesh_auto_smooth: 4,
            mesh_detail_chosen: false,
            mesh_suppress_artefacts: true,
            mesh_remove_markers: true,
            smooth_iterations: 4,
            smooth_keep_edges: 0.7,
            fill_max_mm: 60.0,
            fill_keep_largest: true,
            solid_cell_mm: 0.4,
            solid_remove_markers: true,
            solid_sharp_top: false,
            solid_keep_radius_mm: 0.0,
            solid_close_tunnels: false,
            decimate_ratio: 0.5,
            export_path: "scan.ply".to_string(),
            export_format: ExportFormat::PlyCloud,
            export_format_chosen: false,
            export_path_chosen: false,
            ip: String::new(),
            project_path: default_project_path(),
            merge_outliers: true,
            merge_sigma: 3.0,
            whole_scene: false,
            import_path: String::new(),
            add_project_path: String::new(),
            live_ai_segment: false,
            live_ai_erode: true,
        }
    }
}

/// Reconstruct's triangle size (mm) and "Then smooth" steps for these passes. High Detail laser-line
/// passes get 0.35 mm and 2 steps: on a 0.2 mm deep logo scanned with the POP 4 (2026-12-10) the
/// generic 0.7 mm / 4 widened its edge from 1.3 to 1.8 mm (Single Line) and 1.0 to 1.6 mm (Cross
/// Lines); 0.35 / 2 keeps 1.4 / 1.1 mm at about 3x the triangles. Everything else, or a mix, keeps
/// 0.7 mm / 4.
pub(crate) fn mesh_detail_defaults<'a>(configs: impl IntoIterator<Item = &'a ScanConfig>) -> (f32, usize) {
    let (mut any, mut all) = (false, true);
    for c in configs {
        any = true;
        all &= matches!(c.light, scancraft_driver::LightSource::CrossLines | scancraft_driver::LightSource::SingleLine) && c.accuracy == scancraft_driver::AccuracyPreset::HighDetail;
    }
    if any && all {
        (0.35, 2)
    } else {
        (0.7, 4)
    }
}

impl ScanCraftApp {
    /// Until the user moves them, Reconstruct's triangle size and smoothing follow the passes
    /// ([`mesh_detail_defaults`]).
    pub(crate) fn follow_mesh_detail_defaults(&mut self) {
        if self.settings.mesh_detail_chosen {
            return;
        }
        let (cell, smooth) = mesh_detail_defaults(self.passes.iter().map(|p| &p.meta.scan_config));
        self.settings.mc_cell_mm = cell;
        self.settings.mesh_auto_smooth = smooth;
    }
}

/// A path typed or pasted into a field, without surrounding spaces and quotes (Explorer's "Copy as
/// path" adds quotes).
fn trim_quotes(path: &str) -> String {
    path.trim().trim_matches('"').trim().to_string()
}

/// The feature-preserving smoother for a strength (iterations) and how much edges are kept (0 =
/// smooth like a Laplacian, 1 = keep creases crisp).
fn smoother(strength: usize, keep_edges: f32) -> scancraft_mesh::FeatureSmoother {
    let keep = keep_edges.clamp(0.0, 1.0);
    scancraft_mesh::FeatureSmoother { iterations: strength, sigma_normal: 1.2 + (0.22 - 1.2) * keep, ..Default::default() }
}

/// Make Solid's settings, taken from the panel when the tool runs.
#[derive(Clone, Debug)]
pub(crate) struct SolidJob {
    config: scancraft_mesh::SolidConfig,
    remove_markers: bool,
    sharp_top: bool,
    /// Places the user marked to stay open (the Make Solid card's keep-open tool).
    keep_open: Vec<scancraft_mesh::solid::KeepOpenSite>,
}

impl SolidJob {
    pub(crate) fn from_settings(s: &Settings, keep_open: Vec<scancraft_mesh::solid::KeepOpenSite>) -> Self {
        SolidJob {
            config: scancraft_mesh::SolidConfig {
                cell_mm: s.solid_cell_mm,
                detect: s.solid_remove_markers.then(Default::default),
                surgery: s.solid_close_tunnels.then(scancraft_mesh::solid::SurgeryConfig::default),
                ..Default::default()
            },
            remove_markers: s.solid_remove_markers,
            sharp_top: s.solid_sharp_top,
            keep_open,
        }
    }
}

/// The Make Solid job's work (off the UI thread): the passes' points and markers into a closed
/// solid.
pub(crate) fn make_solid(input: project_ops::SolidInput, job: SolidJob) -> Result<scancraft_mesh::Solid, String> {
    let SolidJob { mut config, remove_markers, sharp_top, keep_open, .. } = job;
    config.keep_open = keep_open;
    // The reference pass never moves in the offset correction; without one the library picks the
    // most trusted scan.
    config.anchor_scan = input.passes_info().0;
    let (points, markers, priority) = project_ops::solid_points(input)?;
    if points.len() < 100 {
        return Err("Make Solid needs points with normals: align the passes (or merge them) first".into());
    }
    // The most trusted pass wins where passes cover the same surface; with equal weights all
    // passes are averaged (`SolidConfig::scan_priority`).
    if let Some(order) = priority {
        if sharp_top {
            config.sharp_scans = vec![order[0]];
        }
        config.scan_priority = order;
    }
    let markers = if remove_markers { markers } else { Vec::new() };
    let solid = scancraft_mesh::build_solid(&points, &markers, &config);
    if solid.mesh.triangles.is_empty() {
        return Err("No solid could be built from these points; try a larger cell size".into());
    }
    Ok(solid)
}

/// The status line after Make Solid.
///
/// `close_tunnels` is whether "Close tunnels" was on for this run: the message tells the user what
/// the setting did, or, when it was off, what is left that it could close (the user decides, the
/// automatic step never does: open-issues §2.8).
pub(crate) fn solid_message(r: &scancraft_mesh::SolidReport, analysis: &scancraft_mesh::MeshAnalysis, names: &[(u8, String)], close_tunnels: bool) -> String {
    let mut message = format!(
        "Solid of {} triangles, wall {:.1} mm · {} hole{} filled, {} marker{} removed · {}",
        thousands(analysis.triangle_count),
        r.wall_median_mm,
        r.holes_filled,
        if r.holes_filled == 1 { "" } else { "s" },
        r.marker_sites.len(),
        if r.marker_sites.len() == 1 { "" } else { "s" },
        if analysis.is_watertight { "watertight" } else { "not watertight: check the open edges" }
    );
    let lines = solid_offset_lines(r, names);
    if !lines.is_empty() {
        // The status line is one line on screen: a refusal matters more than a pass that moved,
        // and the whole list is in the card.
        let shown = status_offset_lines(&lines);
        message.push_str(" · ");
        message.push_str(&shown.iter().map(|l| l.sentence()).collect::<Vec<_>>().join(" · "));
        if shown.len() < lines.len() {
            message.push_str(&format!(" · … and {} more in the Make Solid card", lines.len() - shown.len()));
        }
    }
    // The tunnels come after the offset problems, which matter more (ui-wording.md §4).
    message.push_str(&solid_tunnel_message(r, close_tunnels));
    message
}

/// The label of Make Solid's handle-surgery checkbox, which the status line names when it points
/// the user to it.
pub(crate) const CLOSE_TUNNELS_LABEL: &str = "Close tunnels where the scan has no data";

/// Handles (tunnels or openings) left in the solid that the user did not ask for: per closed
/// component its genus minus the kept-open places cut through it (each such cut is a handle on
/// purpose), never below 0; open components have no genus (they count -1 in
/// `TopologyStats::genus_total`) and a cut through one takes nothing off another component.
/// (A cut that merged with a tunnel the solid already had still takes one off its component:
/// the topology cannot tell the two apart.)
pub(crate) fn solid_tunnels_left(r: &scancraft_mesh::SolidReport) -> usize {
    r.topology.components.iter().filter(|c| c.closed).map(|c| (c.genus - c.kept_open as i64).max(0) as usize).sum()
}

/// Make Solid's status clause about tunnels. With "Close tunnels" off it says how many tunnels or
/// openings are left and names the setting (the program cannot tell an invented tunnel from an
/// opening of the part, so the user decides). With it on it says how many were closed, that Undo
/// takes the solid back if one was an opening, and what could not be closed. Empty when there is
/// nothing to say.
pub(crate) fn solid_tunnel_message(r: &scancraft_mesh::SolidReport, close_tunnels: bool) -> String {
    let left = solid_tunnels_left(r);
    let count = |n: usize, one: &str, many: &str| if n == 1 { format!("1 {one}") } else { format!("{n} {many}") };
    let left_text = count(left, "tunnel or opening", "tunnels or openings");
    if !close_tunnels {
        if left == 0 {
            return String::new();
        }
        return format!(" · {left_text} · turn on \"{CLOSE_TUNNELS_LABEL}\" if some are not in the part");
    }
    let closed = r.surgery.kept;
    match (closed, left) {
        (0, 0) => String::new(),
        (0, _) => format!(" · no tunnel could be closed · {left_text} left"),
        (_, 0) => format!(" · {} closed · Undo if one was an opening", count(closed, "tunnel", "tunnels")),
        _ => format!(" · {} closed, {left_text} left · Undo if one was an opening", count(closed, "tunnel", "tunnels")),
    }
}

/// What Make Solid's status line says about the marked kept-open places: how many were cut, out of
/// how many were marked, and why the others were not (`no_axis`: the mark has no usable
/// direction; the rest have a cylinder that holds no material, so they lie outside the solid).
pub(crate) fn kept_open_message(cut: usize, asked: usize, no_axis: usize) -> String {
    let places = |n: usize| if n == 1 { "1 place".to_string() } else { format!("{n} places") };
    if asked == 0 {
        return String::new();
    }
    if cut >= asked {
        return format!(" · {} kept open", places(cut));
    }
    let left = asked - cut;
    let no_axis = no_axis.min(left);
    let no_material = left - no_axis;
    let mut reasons = Vec::new();
    if no_material > 0 {
        let marks = if no_material == 1 { "1 mark lies".to_string() } else { format!("{no_material} marks lie") };
        reasons.push(format!("{marks} outside the solid"));
    }
    if no_axis > 0 {
        let marks = if no_axis == 1 { "1 mark".to_string() } else { format!("{no_axis} marks") };
        reasons.push(format!("{marks} could not be cut"));
    }
    let why = reasons.join(", ");
    if cut == 0 {
        return format!(" · no place could be cut open: {why}");
    }
    let word = if asked == 1 { "place" } else { "places" };
    format!(" · {cut} of {asked} {word} kept open: {why}")
}

/// The lines the status line carries at most; the Make Solid card shows every one.
const STATUS_OFFSET_LINES: usize = 4;

/// The offset lines for the status line: the problems first (they matter most), then the rest,
/// at most [`STATUS_OFFSET_LINES`].
fn status_offset_lines(lines: &[SolidOffsetLine]) -> Vec<&SolidOffsetLine> {
    let mut shown: Vec<&SolidOffsetLine> = lines.iter().filter(|l| l.problem).collect();
    shown.extend(lines.iter().filter(|l| !l.problem));
    shown.truncate(STATUS_OFFSET_LINES);
    shown
}

/// What a skip of the offset correction says happened to the scan. Ordered by strength: a scan
/// that ends up left alone (refused) says so even after a tilt was halved first, and one whose
/// refused correction was replaced by the offset-only correction says that.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum OffsetSkip {
    /// A tilt halved, dropped or scaled, so the correction fits the pairs.
    Reduced,
    /// The pair check's steps used up, the scan left as it is: no full correction.
    Refused,
    /// The full correction refused, its median offset along the normals applied instead.
    Replaced,
}

/// Which of the report's skip reasons is worth telling the user, and how. Notes about a
/// correction that was simply below the tolerance (`"correction of 0.001 mm RMS is below 0.01
/// mm"`, also after a lever-arm note) are not, and neither is a pair refit that changed nothing
/// but its weight. The pair check and the caps write what they did at the end of the reason.
fn offset_skip_kind(why: &str) -> Option<(OffsetSkip, &'static str)> {
    if why.contains(" is below ") {
        return None;
    }
    if why.starts_with("no full correction was kept") {
        return Some((OffsetSkip::Replaced, "correction replaced by an offset-only correction"));
    }
    if why.starts_with("misalignment") || why.starts_with("no direction of the motion") {
        return Some((OffsetSkip::Refused, "correction refused"));
    }
    if why.ends_with(": tilt halved") || why.ends_with(": tilt dropped") {
        return Some((OffsetSkip::Reduced, "correction reduced to fit the other passes"));
    }
    if why.ends_with(": left alone") || why.ends_with(": left alone (the check's steps are used up)") || why.ends_with(": no further correction") {
        return Some((OffsetSkip::Refused, "correction refused"));
    }
    if why.ends_with(": refitted with that pair weighted up") {
        // The fit was only re-weighted, then applied: nothing was reduced.
        return None;
    }
    if why.starts_with("the correction would") && why.contains("tilt scaled to ") {
        return Some((OffsetSkip::Reduced, "correction reduced to keep its far points in place"));
    }
    if why.starts_with("the correction would") && why.ends_with(" mm)") {
        // The far-point displacement cap (`(limit N mm)`): the correction was refused.
        return Some((OffsetSkip::Refused, "correction refused"));
    }
    None
}

/// Make Solid's offset summary: one line per corrected pass, one per refused, reduced or replaced
/// correction (the full reason for a tooltip), and the worst pair agreement before -> after.
/// Empty when the offsets were not equalised (one pass, or offsets off).
pub(crate) fn solid_offset_lines(r: &scancraft_mesh::SolidReport, names: &[(u8, String)]) -> Vec<SolidOffsetLine> {
    let name = |scan: u8| names.iter().find(|(s, _)| *s == scan).map(|(_, n)| n.clone()).unwrap_or_else(|| format!("Pass {scan}"));
    let corrected: Vec<u8> = r.scan_corrections.iter().map(|c| c.scan).collect();
    let mut lines = Vec::new();
    for c in &r.scan_corrections {
        let shift = c.mean_shift_mm.abs();
        let mut text = if shift < 0.005 { "moved less than 0.01 mm along its surface".to_string() } else { format!("moved {shift:.2} mm along its surface") };
        let (deg, _) = c.rotation_deg();
        if deg >= 0.05 {
            text.push_str(&format!(" and turned {deg:.2}°"));
        }
        lines.push(SolidOffsetLine { label: name(c.scan), text, tip: None, problem: false });
    }
    // Per scan, the strongest outcome and every reason, in the order the scans were first named.
    let mut skipped: Vec<(u8, OffsetSkip, &'static str, Vec<String>)> = Vec::new();
    for (scan, why) in &r.scan_skips {
        let Some((kind, text)) = offset_skip_kind(why) else { continue };
        match skipped.iter_mut().find(|s| s.0 == *scan) {
            Some(s) => {
                // A scan can collect several reasons (a reduced tilt, then a refused pair).
                if kind > s.1 {
                    s.1 = kind;
                    s.2 = text;
                }
                s.3.push(why.clone());
            }
            None => skipped.push((*scan, kind, text, vec![why.clone()])),
        }
    }
    for (scan, kind, text, reasons) in skipped {
        // A scan that already moved earlier in the fit and then had a further correction refused
        // says so: next to its "moved" line, "correction refused" would read as a contradiction.
        let text = if kind == OffsetSkip::Refused && corrected.contains(&scan) { "further correction refused" } else { text };
        lines.push(SolidOffsetLine { label: name(scan), text: text.to_string(), tip: Some(reasons.join("; ")), problem: true });
    }
    if !lines.is_empty() {
        // A pair that is no longer observed after the correction (`samples_after == 0`, its RMS
        // filled in as 0) cannot be shown as having improved to 0 mm.
        if let Some(worst) = r.scan_pairs.iter().filter(|p| p.samples_before > 0 && p.samples_after > 0).max_by(|a, b| a.rms_before_mm.total_cmp(&b.rms_before_mm)) {
            lines.push(SolidOffsetLine {
                label: "Worst pair".to_string(),
                text: format!("{}–{} {:.2} → {:.2} mm RMS", name(worst.a), name(worst.b), worst.rms_before_mm, worst.rms_after_mm),
                tip: None,
                problem: worst.rms_after_mm > worst.rms_before_mm + 0.01,
            });
        }
    }
    lines
}

/// `Documents/ScanCraft`, where exports and projects go unless a folder is given.
fn documents_dir() -> std::path::PathBuf {
    std::env::var("USERPROFILE").or_else(|_| std::env::var("HOME")).map(|h| std::path::Path::new(&h).join("Documents").join("ScanCraft")).unwrap_or_else(|_| std::path::PathBuf::from("."))
}

fn default_project_path() -> String {
    default_project_path_for(&ProjectInfo::default().name)
}

/// Where a project called `name` is saved unless the user picks another folder.
fn default_project_path_for(name: &str) -> String {
    std::env::var("USERPROFILE")
        .or_else(|_| std::env::var("HOME"))
        .map(|h| std::path::Path::new(&h).join("Documents").join("ScanCraft").join(name).display().to_string())
        .unwrap_or_else(|_| name.to_string())
}

/// The Fill Holes result: "Filled 79 of 82 holes (+1,200 triangles) · 3 could not be patched ·
/// 13 openings left, including the scan border". `failed` holes were tried and their patch
/// was refused.
pub(crate) fn fill_holes_message(filled: usize, failed: usize, added_triangles: usize, left: usize, watertight: bool, keep_largest: bool) -> String {
    let plural = |n: usize, one: &str, many: &str| if n == 1 { one.to_string() } else { many.to_string() };
    let tried = filled + failed;
    let mut m = if failed > 0 {
        format!("Filled {filled} of {tried} holes (+{} triangles)", thousands(added_triangles))
    } else {
        format!("Filled {filled} hole{} (+{} triangles)", plural(filled, "", "s"), thousands(added_triangles))
    };
    if failed > 0 {
        m.push_str(&format!(" · {failed} could not be patched"));
    }
    if watertight {
        m.push_str(" · the mesh is watertight");
    } else if left > 0 {
        m.push_str(&format!(" · {left} opening{} left{}", plural(left, "", "s"), if keep_largest { ", including the scan border" } else { "" }));
    }
    m
}

/// A candidate alignment shown before it is accepted.
pub struct AlignPreview {
    pub pass: u32,
    pub method: AlignMethod,
    pub alignment: scancraft_align::Alignment,
    /// For automatic alignment: the reverse view and whether both directions agree.
    pub check: Option<AlignCheck>,
    /// The placements to step through (best first); empty when there is only the one.
    pub placements: Vec<AlignOption>,
    /// Which of `placements` is shown (and would be accepted).
    pub shown: usize,
    /// The pass placed by the candidate, in its colour.
    pub layer: CloudLayer,
}

/// New placements for several passes at once, shown before they are accepted.
pub enum Proposal {
    AlignAll(Box<crate::alignment::AlignAllOutcome>),
    Refine(Box<crate::alignment::RefineOutcome>),
}

/// A [`Proposal`] and the passes it moves, drawn where they would go.
pub struct PosesPreview {
    pub proposal: Proposal,
    pub layers: Vec<(u32, CloudLayer)>,
}

/// How long a toast stays up; one that offers a choice stays longer.
const TOAST_SECONDS: f32 = 6.0;
const CHOICE_TOAST_SECONDS: f32 = 20.0;
/// How often a running capture's capture files are written next to its recording.
const CAPTURE_FILES_EVERY: Duration = Duration::from_secs(30);

/// A choice a toast offers besides Undo.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ToastAction {
    /// The imported pass looks like it is in metres: scale it to mm.
    MetresToMm(u32),
    /// After Plane Cut: undo the isolation and open Isolate Object on the cut pass.
    ChooseObject(CleanTarget),
}

impl ToastAction {
    pub fn label(self) -> &'static str {
        match self {
            ToastAction::MetresToMm(_) => "Convert to mm",
            ToastAction::ChooseObject(_) => "Choose Object",
        }
    }
}

/// Point-pair picking in the split view: the project model (left) and the pass (right).
pub struct PairPicking {
    pub pass: u32,
    /// (on the project model, project frame; on the pass, its own frame).
    pub pairs: Vec<(Option<glam::Vec3>, Option<glam::Vec3>)>,
    /// Display samples: position (in the pane's frame), normal, colour.
    pub model: Arc<Vec<(glam::Vec3, glam::Vec3, [u8; 3])>>,
    pub moving: Arc<Vec<(glam::Vec3, glam::Vec3, [u8; 3])>>,
    pub model_camera: Camera,
    pub moving_camera: Camera,
}

/// A keyframe's points placed in the world, for the viewport overlay.
pub struct Highlight {
    pub pass: u32,
    pub frame: u64,
    pub discarded: bool,
    pub layer: CloudLayer,
}

pub struct ScanCraftApp {
    pub rt: Arc<Runtime>,
    registry: DriverRegistry,
    pub(crate) dev_tx: mpsc::Sender<DeviceEvent>,
    /// Runtime parameter changes on their way to the scanner, coalesced and rate-limited (a
    /// dragged slider changes every UI frame; `param_sender.rs`).
    param_sender: crate::param_sender::ParamSender,
    dev_rx: mpsc::Receiver<DeviceEvent>,
    job_tx: mpsc::Sender<JobResult>,
    job_rx: mpsc::Receiver<JobResult>,
    updates: Option<mpsc::Receiver<ScanUpdate>>,
    /// The scan workers this app started that have not ended yet, by pass. A capture's worker can
    /// outlive the device's stop by the frame it had queued (at most one), and the capture files
    /// written at the stop can miss that frame's row in the tracking log. The worker writes the
    /// pass's capture files once more when it ends, and a save waits for the worker here, so no
    /// saved project ever loses that row (`worker::ScanWorkers`).
    pub(crate) scan_workers: Arc<crate::worker::ScanWorkers>,
    /// Passes whose capture was stopped while their scan worker still ran: the worker's last
    /// frame is taken into the pass when it ends (`refresh_finished_pass`).
    pub(crate) pending_final: std::collections::HashSet<u32>,
    /// Set when Stop is pressed while the capture is still starting. The stop can reach the
    /// scanner before the start does (both wait for the device lock, in no fixed order); the
    /// start task stops the stream it just started when the flag is set, so a stop always
    /// leaves the scanner idle.
    scan_stop_early: Option<Arc<std::sync::atomic::AtomicBool>>,
    /// The start requests so far: an early-stopped start does not stop the stream of a capture
    /// that was started after it (a newer request has the device).
    scan_serial: Arc<std::sync::atomic::AtomicU64>,
    /// Tests: delays the start task before it takes the device lock, so a test can press Stop
    /// while the start is still waiting (the stop reaches the scanner first).
    #[cfg(test)]
    start_delay: Option<Duration>,

    // Device.
    pub discovered: Vec<DiscoveredDevice>,
    pub selected_discovered: usize,
    pub discovering: bool,
    pub connecting: bool,
    pub connection: Option<Connection>,
    /// Stop / disconnect tasks of `disconnect()`; `shutdown()` waits for them.
    pub(crate) disconnecting: Vec<tokio::task::JoinHandle<()>>,
    /// Scanner Wi-Fi form of the Connect stage (`scanner_wifi.rs`).
    pub scanner_wifi: crate::scanner_wifi::ScannerWifi,
    pub scan_config: ScanConfig,
    pub capture: Capture,
    pub previewing: bool,
    pub preview_starting: bool,
    /// The stream start the user waits for (connect, live preview, capture, Continue), with the
    /// step it is at: shown over the view with a spinner (`stream_status.rs`).
    pub stream_start: Option<crate::stream_status::StreamStart>,
    stream_token: u64,
    /// The driver's start stages, the start tasks' "holds the scanner" and the scanner's buttons.
    pub(crate) notes_tx: std::sync::mpsc::Sender<crate::stream_status::StreamNote>,
    notes_rx: std::sync::mpsc::Receiver<crate::stream_status::StreamNote>,
    /// The status line a stream start said last: a step replaces it only while it is still shown.
    stream_said: Option<String>,
    /// When the last scanner-button toast was shown (a button without an action: at most one a
    /// second).
    pub(crate) key_toast_at: Option<Instant>,
    /// The scanner's press time of the last Play press (ms on its clock), for the double-press
    /// guard (`scanner_buttons.rs`).
    pub(crate) last_play_key_ms: Option<u32>,
    /// What the scanner's + / − change, as M chose it, with the scan mode it was chosen in
    /// (`scanner_buttons.rs`): `None`, another scan mode, or a setting the mode no longer
    /// offers means the default (what captures the points). Cleared at every stream start.
    pub(crate) step_choice: Option<(crate::scanner_buttons::StepTarget, (scancraft_driver::LightSource, scancraft_driver::TrackingMode))>,
    /// `SCANCRAFT_NO_AUTO_PREVIEW=1` (session plan P3): no live preview of its own after a
    /// capture stopped.
    pub no_auto_preview: bool,
    /// Tests: every stream start that ended, with its steps.
    #[cfg(test)]
    pub ended_streams: Vec<StreamStart>,

    // Live read-outs.
    pub ir_texture: Option<TextureHandle>,
    pub depth_texture: Option<TextureHandle>,
    pub color_texture: Option<TextureHandle>,
    pub ai_mask_texture: Option<TextureHandle>,
    pub inset_view: InsetView,
    pub show_inset: bool,
    pub distance_mm: Option<f32>,
    pub tracking: Option<TrackingStatus>,
    pub fps: FpsMeter,
    pub budget_reached: bool,

    // Geometry.
    pub passes: Vec<ScanPass>,
    pub active_pass: Option<u32>,
    /// The capture record session of the running capture (`CaptureLog::begin`): a worker of an
    /// earlier session of the same pass may end after a new one started.
    active_segment: Option<usize>,
    next_pass_id: u32,
    next_generation: u64,
    /// Generations of preview layers (see `preview_generation`), far above any geometry one.
    next_preview: u64,
    pub merged: Option<MergedLayer>,
    pub mesh: Option<MeshLayer>,
    /// Make Solid's offset summary, shown in its card until the mesh it made is gone.
    pub solid_offsets: Option<Vec<SolidOffsetLine>>,
    /// Fill Holes: the current mesh's holes.
    pub holes: Option<HolePreview>,
    /// Open projects; the active one's slot holds a placeholder (its state is in the fields
    /// above). See `app_tabs.rs`.
    pub tabs: Vec<ProjectTab>,
    pub active_tab: usize,
    /// A Save / Discard / Cancel question waiting for an answer.
    pub close_prompt: Option<ClosePrompt>,
    /// Close the active tab once the save that was started for it succeeds.
    pending_close: bool,
    /// A never-saved project has to be saved before a close or quit: the Save As… file dialog
    /// (`PickPurpose::SaveProjectAs`) has to be opened for it (see `try_open_save_as`).
    awaiting_save_as: bool,
    /// The user chose to quit without saving: the next close request goes through.
    pub quit_confirmed: bool,
    /// "Quit Without Saving" was chosen while a capture ran on a project that already had unsaved
    /// changes: that choice covers what the capture adds, so the quit is confirmed once the
    /// capture has stopped ([`ScanCraftApp::capture_stopped_for_quit`]) instead of asking again.
    quit_after_stop: bool,
    /// The preview was started by the app (on connect, after a capture stopped), not by the user:
    /// it starts without its "Live preview" message, which would hide what just happened.
    preview_auto: bool,
    /// Save All on quit: the tabs still to save, in order; quits when the last save worked.
    save_all_queue: Option<std::collections::VecDeque<usize>>,
    /// Set when the app should close the window (Save All finished).
    pub close_window: bool,
    /// The history timeline card is open, and whether its button was under the pointer this
    /// frame (a click on the button toggles it instead of closing it as an outside click).
    pub show_history: bool,
    pub history_button_hovered: bool,
    /// Projects to open (picked in the Open dialog, handed over by a second start, or recovered)
    /// while the app was busy: opened one after another once it is free.
    pending_open: std::collections::VecDeque<crate::storage::OpenRequest>,
    /// Project-file preferences (working-folder root, bundle contents) and where they are kept
    /// (`None`: not kept, as in tests).
    pub prefs: crate::storage::Prefs,
    pub prefs_path: Option<std::path::PathBuf>,
    /// Working folders a crash left behind, waiting for the Open / Discard / Later question.
    pub recovery: Option<Vec<scancraft_io::workdir::Leftover>>,
    /// For an entry of `recovery` (by its folder): the other working folders of the same bundle,
    /// with their own status. The question names the bundle once and says what each of them
    /// holds; Open takes only the entry, Discard removes them too.
    pub recovery_more: std::collections::HashMap<std::path::PathBuf, Vec<scancraft_io::workdir::Leftover>>,
    /// For the folders of `recovery` and `recovery_more` with a state: how their bundle stood
    /// when the question was put (looked at once; the question is drawn every frame).
    pub(crate) recovery_bundles: std::collections::HashMap<std::path::PathBuf, project_ops::BundleNow>,
    /// Staging folders with raw recordings of never-saved projects that a crash left behind
    /// (path, bytes), waiting for the Keep / Delete question.
    pub orphan_captures: Vec<(std::path::PathBuf, u64)>,
    /// A project another computer has open, waiting for Take Over / Open Read-Only / Cancel.
    pub lock_prompt: Option<crate::storage::LockPrompt>,
    /// A save that would replace someone else's version, waiting for Save Anyway / Save As… /
    /// Cancel.
    pub save_conflict: Option<crate::storage::SaveConflict>,
    pub history: History,
    pub settings: Settings,
    pub project: ProjectInfo,
    pub align_preview: Option<AlignPreview>,
    /// Align All or Refine All waiting for Accept / Reject.
    pub poses_preview: Option<PosesPreview>,
    /// Auto Orient's candidate project frame waiting for Accept / Reject.
    pub orient_preview: Option<OrientPreview>,
    pub picking: Option<PairPicking>,
    /// The Orient by Datums tool's picks and the frame they imply.
    pub datum_picking: Option<DatumPicking>,
    /// The Scale from Lengths tool's picked lengths on a pass.
    pub scale_picking: Option<ScalePicking>,
    /// The Isolate Object tool's picks and result.
    pub object_picking: Option<ObjectPicking>,
    /// Make Solid: the places the user marked to stay open (project frame), and what its picker
    /// clicks on while its card is open.
    pub solid_keep: Vec<crate::model::SolidKeepSite>,
    pub solid_picking: Option<crate::model::SolidPicking>,
    /// The Plane Cut tool's plane while its card is open (`None` while the table is searched).
    pub plane_cut: Option<crate::plane_cut::PlaneCutState>,
    /// The shown targets the last "Finding the table" job was started for.
    pub plane_cut_started: Option<Vec<CleanTarget>>,
    /// What the last restore showed for want of anything shown (the merged model, or these
    /// passes), so that a Redo which brings a mesh back hides it again.
    revealed_by_undo: (bool, Vec<u32>),
    /// The open Clean tool's removal preview (or, with no tool open, what the automatic object
    /// isolation leaves out), the newest computed; see `crate::removal`.
    pub proposal: Option<Arc<crate::removal::Proposal>>,
    /// The proposal being computed: its key and where the result arrives.
    pub(crate) proposal_job: Option<(u64, std::sync::mpsc::Receiver<Result<crate::removal::Proposal, String>>)>,
    /// The key of a proposal that could not be computed, and why (not tried again until the key
    /// changes).
    pub proposal_failed: Option<(u64, String)>,
    /// The AI Segment tool's interactive SAM 2.1 picking/propagation state.
    pub ai_picking: Option<crate::ai_segment::AiPicking>,
    /// Optional AI Pack runtime, installation status, and consent modal flag.
    pub ai_engine: Arc<crate::ai_pack::SharedAiEngine>,
    pub ai_status: crate::ai_pack::AiPackStatus,
    pub ai_pack_modal: bool,
    /// The running download was asked for by the installer's "on first start" checkbox, so the
    /// dialog also says where it came from.
    pub ai_startup_download: bool,
    /// An action that replaces the AI engines is running as the current job; see
    /// [`ScanCraftApp::spawn_engine_job`].
    engine_replacement_pending: bool,
    /// The pending engine job loads the live engine itself (a benchmark): reload it after the
    /// epoch bump of its end so the next stream does not stall.
    engine_replacement_rewarm: bool,
    pub live_ai: Arc<crate::worker::LiveAiState>,
    pub live_ai_status: Option<(f32, String)>,
    pub live_color_frame_index: Option<u64>,
    /// The undo snapshot of the running job, pushed when it succeeds.
    pending_undo: Option<Snapshot>,
    /// A message shown over the view for a few seconds.
    pub toast: Option<(String, Instant)>,
    /// What the toast offers besides Undo.
    pub toast_action: Option<ToastAction>,
    /// A warning the choice toast also gives, said again after its choice runs (the choice's own
    /// status message would otherwise replace it).
    toast_note: Option<String>,
    /// Dropped scan files and project folders still to add, one job each.
    pending_imports: std::collections::VecDeque<std::path::PathBuf>,
    /// The open file / folder dialog, if any.
    pub picker: crate::file_picker::FilePicker,
    /// Align stage: show each pass in its own colour.
    pub colour_passes: bool,

    // Interface.
    pub stage: Stage,
    pub tool: Option<Tool>,
    pub selection: Option<Node>,
    pub pass_rename: Option<(u32, String, bool)>,
    pub folds: HashMap<String, bool>,
    pub camera: Camera,
    pub nav_tool: NavTool,
    pub point_shading: PointShading,
    pub manual_point_shading: bool,
    pub mesh_shading: MeshShading,
    pub show_grid: bool,
    pub show_edges: bool,
    pub point_size: f32,
    pub display_menu: bool,
    /// Radius of the geometry when the view was last framed automatically (0: not yet).
    framed_radius: f32,
    /// The automatic framing during a capture and its eased moves (`app_view.rs`).
    pub view_follow: ViewFollow,
    pub status: String,
    /// A note shown with the next status message (appended to it, as a warning): which options
    /// of a later start were not used. It is kept while a job runs, whose result would replace
    /// it at once, and dropped once shown with a message after which nothing runs.
    pub carried_note: Option<String>,
    /// Windows asked to close the app (an installer or a logoff) while an operation ran
    /// ([`Self::tell_close_waits_for_operation`]). Shown beside that operation's label while it
    /// runs (`ui_shell::status_text`), moved to a job chained after it or queued behind it, and
    /// shown with the last status message of the frame in which the work ended
    /// ([`Self::settle_session_note`]); dropped when the logoff is cancelled
    /// ([`Self::drop_session_note`]) or the work ends without a message.
    pub session_note: Option<SessionNote>,
    /// A status message was said after the session-end note's operation ended and since the
    /// last [`Self::settle_session_note`].
    said_this_frame: bool,
    pub tone: Tone,
    pub busy: Option<String>,
    /// Exposure and gain are still the chosen preset's (the user has not changed them).
    pub camera_from_preset: bool,
    /// Shared with the scan worker: while set, frames are not registered.
    paused_flag: Arc<AtomicBool>,
    /// The pass the next capture continues, if any.
    continue_pass: Option<u32>,
    /// The scan mode (light source, tracking) of the capture that starts or runs, kept from its
    /// start: `continue_pass` is used up once the capture runs, and the card may show another
    /// mode (`settings_mode`). `None` while no capture runs.
    pub(crate) capture_mode: Option<(scancraft_driver::LightSource, scancraft_driver::TrackingMode)>,
    /// What the last change of the Scan Setup moved ("Object changed to Everyday object: ...").
    pub setup_notice: Option<SetupNotice>,
    /// The Scan Setup dialog is open.
    pub setup_open: bool,
    /// The inspector card (Selected pass / Merged model / Frame) next to the left column.
    pub inspector_open: bool,
    /// The selection the inspector was last opened for by itself (a pass with a problem on the
    /// Align stage): closing it keeps it closed for that selection.
    pub inspector_auto_for: Option<Node>,
    /// The Connect stage's scanner card while a scanner is connected (facts, Wi-Fi, Disconnect).
    pub scanner_card_open: bool,
    /// The Scan stage's AI Mask card (the live mask's controls) is open.
    pub ai_mask_open: bool,
    /// The Pass finished card was closed with its ×.
    pub strip_dismissed: bool,
    /// Whether the Scan Setup dialog's "More settings" drawer is expanded.
    pub setup_more_open: bool,
    /// Whether the Scan Setup dialog's selected mode details panel is expanded.
    pub setup_details_open: bool,
    /// Which rows `[Light, Tracking, Object]` were auto-moved by the last Scan Setup click
    /// (cleared on open and updated on each `choose_mode`).
    pub setup_adjusted_fields: [bool; 3],
    /// Scripted runs: scroll the dialog's body to this offset (points) on the next frame.
    pub setup_scroll: Option<f32>,
    /// The setup the user has seen (opened the dialog, captured a pass, opened a project with
    /// passes): until then the first capture of a session shows it (R15a).
    pub setup_seen: bool,
    /// The pass the Scan card's strip talks about: the last one captured, until a new capture
    /// starts (R16).
    pub last_capture: Option<LastCapture>,
    /// What the running capture's start hid so only its new pass shows (`hide_for_new_pass`):
    /// shown again only when the capture ends without keeping its pass.
    hidden_for_capture: Option<HiddenForCapture>,
    /// The marker map the running capture's pass had when the capture started (Continue Pass):
    /// the new capture's marker tracker starts empty, so its map is merged into this one.
    capture_markers: Vec<project::PassMarker>,
    /// Global Marker workflow: the marker map library, the map Global Marker passes track
    /// against, and a running marker map capture (`app_marker_maps.rs`).
    pub marker_maps: marker_map_ops::MarkerMaps,
    /// Per pass: which of its markers Make Solid would use (see `marker_use`).
    marker_use: std::sync::Mutex<HashMap<u32, Arc<MarkerUse>>>,
    /// The selected keyframe's points, drawn over the model.
    pub highlight: Option<Highlight>,
    /// When the tracker last reported a re-location.
    pub relocated_at: Option<Instant>,
    /// Since when the capture has been locating (Continue Pass), and whether the
    /// status line has said what to do after it took long.
    locating_since: Option<Instant>,
    locating_hint_said: bool,
    /// The capture locates by markers (a marker seed or stored map): the locating hints ask for
    /// the markers; otherwise for the scanned area, whatever the tracking mode.
    pub locate_by_markers: bool,
    /// The last frame's markers (or other features) while capturing.
    pub overlay: Option<scancraft_pipeline::ImageOverlay>,
    /// Frame rates reported by the scan worker while capturing.
    pub rates: Option<FrameRates>,
    /// Width of the camera view's image, points (the user resizes it; kept for the session,
    /// clamped to the camera view's range every frame).
    pub inset_width: f32,
    /// The width the user chose while a smaller window forced `inset_width` down: the image
    /// grows back to it when the window does. `None` when nothing was cut.
    /// `(width it was cut to, width wanted)`; ignored once `inset_width` is no longer the first.
    pub inset_wanted: Option<(f32, f32)>,
    /// Height of the camera view's settings block last frame (0: not drawn yet), so the image is
    /// sized to leave it room.
    pub inset_controls_h: f32,
    /// Where the camera view was drawn last frame (the browser makes room for it).
    pub inset_rect: Option<egui::Rect>,
    /// The part of the 3D viewport the cards leave free, as the last frame measured it: the
    /// scene is centred in it and Fit / Home frame the geometry inside it (`central`).
    pub free_view: scancraft_render::FreeView,
    /// Development and tests: record the simulator's streams into the project too (real
    /// scanners are recorded whenever `prefs.record_raw` is on).
    pub record_simulator: bool,
    /// The id of the pass the starting capture creates (taken when the capture is asked for, so
    /// the raw files can be named before the stream starts).
    reserved_pass: Option<u32>,
    /// Last check of the recording drive's free space and of dropped records while capturing.
    recording_check: Option<Instant>,
    recording_dropped_seen: u64,
    /// When the running capture's capture files were last written next to its recording.
    capture_files_written: Option<Instant>,
    /// Free space a drive needs for a recording to start, and below which a running one stops
    /// (`crate::capture::MIN_FREE_TO_START` / `MIN_FREE_WHILE_RECORDING`; tests lower them).
    pub min_free_to_record: (u64, u64),
    /// Tests: this app's own working-folder root, removed with the app. The last field, so it
    /// is dropped after everything that may hold a file in it.
    #[cfg(test)]
    test_work_root: TestWorkRoot,
}

/// The session-end note ([`ScanCraftApp::session_note`]): its text and the label of the
/// operation it waits for.
pub struct SessionNote {
    pub operation: String,
    pub text: String,
}

/// Device to connect as soon as the app starts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StartConnection {
    None,
    Mock,
    Ip(String),
    /// A recorded marker stream (`--replay <recording.bin> <camparam.yaml>`).
    Replay(std::path::PathBuf, std::path::PathBuf),
}

/// Tests: the working folders of bundles (and capture files) of a test app go to a folder of
/// its own in the temp folder, never to the user's real work root, where every saved bundle left
/// a folder that the next real start offered in the Recover question (Windows check
/// 2026-12-04). The folder is removed when the app is dropped, so a test run leaves nothing.
#[cfg(test)]
struct TestWorkRoot(std::path::PathBuf);

#[cfg(test)]
impl TestWorkRoot {
    fn new() -> Self {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        Self(std::env::temp_dir().join(format!("scancraft-test-work-{}-{n}", std::process::id())))
    }
}

#[cfg(test)]
impl Drop for TestWorkRoot {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Marks the connect message that says the laser modes are off over this USB link.
/// The toast when the live preview stays off after a capture over Wi-Fi
/// ([`ScanCraftApp::preview_after_stop`]).
pub(crate) const WIFI_PREVIEW_OFF_HINT: &str = "Live preview stays off over Wi-Fi after this capture · click Live Preview: the scanner's Play button works only while it runs";

const LASER_OFF_OVER_USB: &str = "Cross Lines and Single Line are not available";

/// "Connected to POP 4 (USB)", with the reason when the link leaves out the laser modes the
/// scanner has over Wi-Fi (USB without its HID command route): the user sees why they are
/// greyed out, not only the log.
fn connect_message(info: &scancraft_driver::DeviceInfo, capabilities: &scancraft_driver::ScannerCapabilities) -> String {
    use scancraft_driver::{Availability, LightSource};
    let mut message = format!("Connected to {} ({})", info.model, info.active_transport.description());
    if matches!(info.active_transport, scancraft_driver::DeviceTransport::Usb { .. }) {
        let off = |light| match capabilities.modes.light(light) {
            Availability::NotImplemented(why) => Some(why),
            _ => None,
        };
        if let (Some(why), Some(_)) = (off(LightSource::CrossLines), off(LightSource::SingleLine)) {
            message = format!("{message} · {LASER_OFF_OVER_USB} over this USB link: {why}");
        }
    }
    message
}

impl ScanCraftApp {
    /// `mock_modes`: development, `--mock-modes pop4` — give the simulator another device's mode
    /// table *before* anything connects (including `StartConnection::Mock`). The driver reports
    /// that table and starts those modes, so the app no longer offers a mode the simulator then
    /// refuses.
    pub fn new(rt: Arc<Runtime>, start: StartConnection, mock_modes: Option<ModeSupport>) -> Self {
        let registry = DriverRegistry::new();
        {
            let registry = registry.clone();
            rt.block_on(async move {
                registry.register(Arc::new(RevopointDriver)).await;
                match mock_modes {
                    Some(modes) => registry.register(Arc::new(MockDriver::with_mode_support(modes))).await,
                    None => registry.register(Arc::new(MockDriver::new())).await,
                }
            });
        }
        let (dev_tx, dev_rx) = mpsc::channel(32);
        let (notes_tx, notes_rx) = std::sync::mpsc::channel();
        let (job_tx, job_rx) = mpsc::channel(8);
        let scan_config = ScanConfig::default();
        let ai_engine = Arc::new(crate::ai_pack::SharedAiEngine::default());
        let ai_status = crate::ai_pack::inspect_pack(Some(&ai_engine));
        let live_ai = Arc::new(crate::worker::LiveAiState::new(Arc::clone(&ai_engine)));
        let mut app = ScanCraftApp {
            rt,
            registry,
            dev_tx,
            param_sender: Default::default(),
            dev_rx,
            job_tx,
            job_rx,
            updates: None,
            scan_workers: crate::worker::ScanWorkers::new(),
            pending_final: Default::default(),
            scan_stop_early: None,
            scan_serial: Arc::new(std::sync::atomic::AtomicU64::new(0)),
            #[cfg(test)]
            start_delay: None,
            discovered: Vec::new(),
            selected_discovered: 0,
            discovering: false,
            connecting: false,
            connection: None,
            disconnecting: Vec::new(),
            scanner_wifi: Default::default(),
            scan_config,
            capture: Capture::Idle,
            previewing: false,
            preview_starting: false,
            stream_start: None,
            stream_token: 0,
            notes_tx,
            notes_rx,
            stream_said: None,
            key_toast_at: None,
            last_play_key_ms: None,
            step_choice: None,
            no_auto_preview: crate::stream_status::no_auto_preview_from_env(),
            #[cfg(test)]
            ended_streams: Vec::new(),
            ir_texture: None,
            depth_texture: None,
            color_texture: None,
            ai_mask_texture: None,
            inset_view: InsetView::Ir,
            show_inset: true,
            distance_mm: None,
            tracking: None,
            fps: FpsMeter::default(),
            budget_reached: false,
            passes: Vec::new(),
            active_pass: None,
            active_segment: None,
            next_pass_id: 1,
            next_generation: 1,
            next_preview: 1 << 56,
            merged: None,
            holes: None,
            tabs: vec![ProjectTab::empty(String::new())],
            active_tab: 0,
            close_prompt: None,
            pending_close: false,
            awaiting_save_as: false,
            quit_confirmed: false,
            quit_after_stop: false,
            preview_auto: false,
            save_all_queue: None,
            close_window: false,
            show_history: false,
            history_button_hovered: false,
            pending_open: Default::default(),
            // The settings a new app starts with, before `main` loads the user's (`prefs_path`).
            prefs: Default::default(),
            prefs_path: None,
            recovery: None,
            recovery_more: Default::default(),
            recovery_bundles: Default::default(),
            orphan_captures: Vec::new(),
            lock_prompt: None,
            save_conflict: None,
            mesh: None,
            solid_offsets: None,
            history: History::default(),
            settings: Settings::default(),
            project: ProjectInfo::default(),
            align_preview: None,
            poses_preview: None,
            orient_preview: None,
            picking: None,
            datum_picking: None,
            scale_picking: None,
            object_picking: None,
            solid_keep: Vec::new(),
            solid_picking: None,
            plane_cut: None,
            plane_cut_started: None,
            revealed_by_undo: (false, Vec::new()),
            proposal: None,
            proposal_job: None,
            proposal_failed: None,
            ai_picking: None,
            ai_engine,
            ai_status,
            ai_pack_modal: false,
            ai_startup_download: false,
            engine_replacement_pending: false,
            engine_replacement_rewarm: false,
            live_ai,
            live_ai_status: None,
            live_color_frame_index: None,
            pending_undo: None,
            toast: None,
            toast_action: None,
            toast_note: None,
            pending_imports: Default::default(),
            picker: Default::default(),
            colour_passes: true,
            stage: Stage::Connect,
            tool: None,
            selection: None,
            pass_rename: None,
            folds: HashMap::new(),
            camera: Camera::default(),
            nav_tool: NavTool::Orbit,
            point_shading: PointShading::Lit,
            manual_point_shading: false,
            mesh_shading: MeshShading::Lit,
            show_grid: true,
            show_edges: false,
            point_size: 2.0,
            display_menu: false,
            framed_radius: 0.0,
            view_follow: ViewFollow::default(),
            status: "Ready".to_string(),
            carried_note: None,
            session_note: None,
            said_this_frame: false,
            tone: Tone::Normal,
            busy: None,
            camera_from_preset: false,
            paused_flag: Arc::new(AtomicBool::new(false)),
            continue_pass: None,
            capture_mode: None,
            setup_notice: None,
            setup_open: false,
            inspector_open: false,
            inspector_auto_for: None,
            scanner_card_open: false,
            ai_mask_open: false,
            strip_dismissed: false,
            setup_more_open: false,
            setup_details_open: false,
            setup_adjusted_fields: [false; 3],
            setup_scroll: None,
            setup_seen: false,
            last_capture: None,
            hidden_for_capture: None,
            capture_markers: Vec::new(),
            marker_maps: marker_map_ops::MarkerMaps::open(marker_map_ops::default_dir()),
            marker_use: Default::default(),
            highlight: None,
            relocated_at: None,
            locating_since: None,
            locating_hint_said: false,
            locate_by_markers: false,
            overlay: None,
            rates: None,
            inset_width: crate::ui_viewport::INSET_DEFAULT_W,
            inset_wanted: None,
            inset_controls_h: 0.0,
            inset_rect: None,
            free_view: scancraft_render::FreeView::default(),
            record_simulator: false,
            reserved_pass: None,
            recording_check: None,
            capture_files_written: None,
            recording_dropped_seen: 0,
            min_free_to_record: (crate::capture::MIN_FREE_TO_START, crate::capture::MIN_FREE_WHILE_RECORDING),
            #[cfg(test)]
            test_work_root: TestWorkRoot::new(),
        };
        #[cfg(test)]
        {
            app.prefs.work_root = Some(app.test_work_root.0.clone());
        }
        app.camera.set_view_preset(CameraPreset::Isometric);
        app.camera.target = glam::Vec3::new(0.0, 250.0, 0.0);
        app.camera.set_view_preset(CameraPreset::Isometric);
        match start {
            StartConnection::None => {}
            StartConnection::Mock => app.connect_mock(),
            StartConnection::Replay(recording, camparam) => app.connect_replay(recording, camparam),
            StartConnection::Ip(ip) => {
                app.settings.ip = ip;
                app.connect_ip();
            }
        }
        app
    }

    pub(crate) fn generation(&mut self) -> u64 {
        self.next_generation += 1;
        self.next_generation
    }

    /// A layer generation for something only shown, not part of the project (previews,
    /// highlights, outlines): unique like [`generation`](Self::generation) but it does not mark
    /// the project as changed.
    pub(crate) fn preview_generation(&mut self) -> u64 {
        self.next_preview += 1;
        self.next_preview
    }

    pub fn say(&mut self, tone: Tone, message: impl Into<String>) {
        let mut message = message.into();
        let mut tone = tone;
        if let Some(note) = &self.carried_note {
            message = format!("{message} · {note}");
            if tone != Tone::Error {
                tone = Tone::Warning;
            }
            if self.busy.is_none() {
                self.carried_note = None;
            }
        }
        self.tone = tone;
        self.status = message;
        // Only a message said once the session-end note's operation has ended counts for it: a
        // message from earlier in the frame (or from the UI of the frame before, while the
        // operation still ran) is no result of that operation.
        if self.session_note.as_ref().is_some_and(|n| self.busy.as_deref() != Some(n.operation.as_str())) {
            self.said_this_frame = true;
        }
    }

    /// Once a frame, after everything that may say something: the session-end note
    /// ([`Self::session_note`]) stays while an operation runs, and follows the operation that
    /// runs by now when its own has ended (a handler that chains the next job: Save All's next
    /// save, Plane Cut finding the table again). Once nothing runs it goes with the last status
    /// message of the frame (as a warning); while queued work waits to start (imports, projects
    /// to open, Save All's next project) it is kept for that work. It is dropped when nothing
    /// runs, nothing is queued and nothing was said (a job whose handler said nothing, such as a
    /// Plane Cut start after the user switched tools).
    pub fn settle_session_note(&mut self) {
        let said = std::mem::take(&mut self.said_this_frame);
        if self.session_note.is_none() {
            return;
        }
        if let Some(busy) = self.busy.clone() {
            // Its own operation (the text follows the queue) or the one chained after it.
            self.session_note = Some(self.session_note_for(&busy));
            return;
        }
        let text = if self.work_queued() {
            // Kept for the queued work, whose next item takes it over once it starts.
            let text = "Windows asked to close ScanCraft · quit when the queued work is done".to_string();
            self.session_note = Some(SessionNote { operation: String::new(), text: text.clone() });
            text
        } else {
            let Some(note) = self.session_note.take() else { return };
            note.text
        };
        if said {
            self.status = format!("{} · {text}", self.status);
            if self.tone != Tone::Error {
                self.tone = Tone::Warning;
            }
        }
    }

    /// The session-end note for the running operation `label`: quit when it is done, and the
    /// queued work after it if there is any.
    pub(crate) fn session_note_for(&self, label: &str) -> SessionNote {
        let mut chars = label.chars();
        let what: String = chars.next().map(|c| c.to_lowercase().chain(chars).collect()).unwrap_or_default();
        let text = if self.work_queued() {
            format!("Windows asked to close ScanCraft · quit when {what} and the queued work are done")
        } else {
            format!("Windows asked to close ScanCraft · quit when {what} is done")
        };
        SessionNote { operation: label.to_string(), text }
    }

    /// Whether work waits to start after the running operation: imports, projects to open or
    /// recover, the next project of Save All.
    fn work_queued(&self) -> bool {
        !self.pending_imports.is_empty() || !self.pending_open.is_empty() || self.save_all_queue.as_ref().is_some_and(|q| !q.is_empty())
    }

    /// Windows cancelled the logoff it had asked about: the session-end note goes.
    pub fn drop_session_note(&mut self) {
        self.session_note = None;
    }

    /// Keeps the project-file preferences for the next start.
    pub fn save_prefs(&mut self) {
        let Some(path) = self.prefs_path.clone() else { return };
        if let Err(e) = self.prefs.save(&path) {
            self.say(Tone::Error, format!("Could not keep the settings in {}: {e}", path.display()));
        }
    }

    /// A message over the view for a few seconds.
    pub fn show_toast(&mut self, message: impl Into<String>) {
        self.toast = Some((message.into(), Instant::now()));
        self.toast_action = None;
        self.toast_note = None;
    }

    /// A message over the view that also offers `action`.
    pub fn show_choice_toast(&mut self, message: impl Into<String>, action: ToastAction) {
        self.show_toast(message);
        self.toast_action = Some(action);
    }

    /// The toast still showing, if any.
    pub fn current_toast(&self) -> Option<&str> {
        let seconds = if self.toast_action.is_some() { CHOICE_TOAST_SECONDS } else { TOAST_SECONDS };
        self.toast.as_ref().filter(|(_, at)| at.elapsed().as_secs_f32() < seconds).map(|(m, _)| m.as_str())
    }

    /// Closes the toast and drops the choice it offered.
    pub fn dismiss_toast(&mut self) {
        self.toast = None;
        self.toast_action = None;
        self.toast_note = None;
    }

    /// The toast's Undo: undoes the last step and closes the toast (its message and choice
    /// belong to the state before the undo; the status line says what was undone).
    pub fn undo_from_toast(&mut self) {
        self.undo();
        self.dismiss_toast();
    }

    /// Runs the toast's choice and closes it.
    pub fn run_toast_action(&mut self) {
        let Some(action) = self.toast_action.take() else { return };
        self.toast = None;
        let note = self.toast_note.take();
        match action {
            ToastAction::MetresToMm(id) => self.scale_pass(id, 1000.0),
            ToastAction::ChooseObject(target) => self.choose_object_after_cut(target),
        }
        if let Some(note) = note {
            self.say(Tone::Warning, format!("{} · {note}", self.status));
        }
    }

    /// Drops the mesh: it was made from passes that have since moved (or from an older merge),
    /// and meshing must not start from it. The caller has pushed an undo snapshot that still
    /// holds it. Returns whether anything was dropped. (Each pass's cleaning is in its own frame
    /// and moves with it.)
    pub fn invalidate_derived(&mut self, reason: &str) -> bool {
        self.invalidate_results(reason, false)
    }

    /// [`invalidate_derived`](Self::invalidate_derived), and with `merged` also the merged
    /// model (named in the same message).
    fn invalidate_results(&mut self, reason: &str, merged: bool) -> bool {
        let merged = merged && self.merged.is_some();
        let dropped: Vec<&str> = [merged.then_some("merged model"), self.mesh.is_some().then_some("mesh")].into_iter().flatten().collect();
        if merged {
            self.merged = None;
            if self.selection == Some(Node::Merged) {
                self.selection = None;
            }
        }
        self.mesh = None;
        self.solid_offsets = None;
        // Make Solid's click targets are a copy of the points as they were: read again (the
        // viewport does it on the next click when the card is open).
        self.solid_picking = None;
        // An open Isolate Object / AI Segment tool works on a copy of the old points, placed as they were.
        if self.object_picking.take().is_some() && self.tool == Some(Tool::IsolateObject) {
            self.tool = None;
        }
        if self.ai_picking.take().is_some() && self.tool == Some(Tool::AiSegment) {
            self.tool = None;
        }
        self.close_plane_cut();
        if matches!(self.selection, Some(Node::Mesh)) {
            self.selection = None;
        }
        // The only shown layer is gone (or the caller cleared the merged model itself before
        // asking, as Reset Alignment, Accept Align All / Refine All, Accept Align Pass and Scale
        // do): show the merged model if it remains, else the passes. A visible layer is left be.
        self.reveal_something(false);
        if dropped.is_empty() {
            return false;
        }
        self.show_toast(format!("{reason}: deleted the {}, which no longer match. Undo restores them.", dropped.join(" and ")));
        true
    }

    /// Forgets every proposal waiting for a decision.
    pub fn clear_previews(&mut self) {
        self.align_preview = None;
        self.poses_preview = None;
        self.orient_preview = None;
    }

    pub fn folded(&self, key: &str, default_open: bool) -> bool {
        self.folds.get(key).copied().unwrap_or(default_open)
    }

    // ------------------------------------------------------------------ device

    pub fn display_shading(&self) -> PointShading {
        if !self.manual_point_shading && self.point_shading == PointShading::Lit {
            let mut shown = self.passes.iter().filter(|p| p.layer.visible && p.layer.len() > 0);
            if shown.next().is_some_and(|p| !p.rgb_keyframes.is_empty()) && shown.next().is_none() {
                return PointShading::Vertex;
            }
        }
        self.point_shading
    }

    pub fn discover(&mut self) {
        if self.discovering {
            return;
        }
        self.discovering = true;
        self.say(Tone::Normal, "Searching for scanners…");
        let registry = self.registry.clone();
        let tx = self.dev_tx.clone();
        self.rt.spawn(async move {
            let devices = registry.discover_all().await;
            let _ = tx.send(DeviceEvent::DiscoveryFinished(devices)).await;
        });
    }

    fn connect_transport(&mut self, driver_id: String, transport: DeviceTransport, label: String) {
        if self.connecting || self.connection.is_some() {
            return;
        }
        self.connecting = true;
        self.say(Tone::Normal, format!("Connecting to {label}…"));
        self.begin_stream(StreamOp::Connect, &format!("Connecting to {label}"), true, true);
        let registry = self.registry.clone();
        let tx = self.dev_tx.clone();
        let notes = self.notes_tx.clone();
        let sink = crate::stream_status::progress_sink(notes.clone());
        self.rt.spawn(async move {
            match registry.connect_with_progress(&driver_id, &transport, Some(sink)).await {
                Ok(mut device) => {
                    // The device keeps the progress sink for its stream starts; its buttons
                    // come through the same channel.
                    crate::stream_status::watch_device(device.as_mut(), &notes, false);
                    let info = device.info().clone();
                    let capabilities = device.capabilities().clone();
                    let device = Arc::new(tokio::sync::Mutex::new(device));
                    let _ = tx.send(DeviceEvent::Connected { device, info, capabilities, driver_id }).await;
                }
                Err(e) => {
                    let _ = tx.send(DeviceEvent::ConnectFailed(e.to_string())).await;
                }
            }
        });
    }

    pub fn connect_discovered(&mut self) {
        let Some(dev) = self.discovered.get(self.selected_discovered).cloned() else { return };
        self.connect_transport(dev.driver_id.clone(), dev.selected_transport.clone(), dev.model_name.clone());
    }

    /// Index of the first discovered device whose model name or transport description contains
    /// `text` (case-insensitive). Script steps (`connect:usb`, `connect:simulat`).
    pub fn find_discovered(&self, text: &str) -> Option<usize> {
        let text = text.to_lowercase();
        self.discovered.iter().position(|d| {
            d.model_name.to_lowercase().contains(&text) || d.selected_transport.description().to_lowercase().contains(&text)
        })
    }

    /// Connects to the first discovered device matching `text` (empty: the selected one) and
    /// says which one: model and transport, never the serial.
    pub fn connect_discovered_matching(&mut self, text: &str) {
        if !text.trim().is_empty() {
            match self.find_discovered(text.trim()) {
                Some(i) => self.selected_discovered = i,
                None => {
                    self.say(Tone::Error, format!("No discovered scanner matches '{}'", text.trim()));
                    return;
                }
            }
        }
        if let Some(d) = self.discovered.get(self.selected_discovered) {
            log::info!("connecting to {} over {}", d.model_name, d.selected_transport.description());
        }
        self.connect_discovered();
    }

    /// Whether discovery, a connect or a preview start is still in progress (script steps wait).
    pub fn device_op_pending(&self) -> bool {
        self.discovering || self.connecting || self.preview_starting || self.scanner_wifi.busy
    }

    /// Shows `op` as the stream start the user waits for, at `first_step`; returns its token
    /// (the start task's [`StreamNote::Locked`] names it). `locked`: the driver's stages belong to
    /// it from the start (a connect holds no scanner lock). `status_follows`: the status line shows
    /// its steps too, while nothing else has said something since.
    fn begin_stream(&mut self, op: StreamOp, first_step: &str, locked: bool, status_follows: bool) -> u64 {
        if let Some(old) = self.stream_start.take() {
            old.finish("replaced by a new start");
        }
        self.stream_token += 1;
        self.stream_start = Some(StreamStart::new(op, self.stream_token, first_step, locked));
        self.stream_said = status_follows.then(|| self.status.clone());
        self.stream_token
    }

    /// Ends the shown stream start when `is_it` says it is the one that ended, and logs how long it took.
    fn end_stream(&mut self, is_it: impl Fn(&StreamOp) -> bool, outcome: &str) {
        if self.stream_start.as_ref().is_some_and(|s| is_it(&s.op)) {
            if let Some(s) = self.stream_start.take() {
                s.finish(outcome);
                #[cfg(test)]
                self.ended_streams.push(s);
            }
            self.stream_said = None;
        }
    }

    /// Takes the driver's start stages, the start tasks' "holds the scanner" notes and the
    /// scanner's button presses.
    pub fn poll_stream_notes(&mut self) {
        while let Ok(note) = self.notes_rx.try_recv() {
            let changed = match (note, self.stream_start.as_mut()) {
                (StreamNote::Key(key), _) => {
                    self.on_scanner_key(key);
                    false
                }
                (StreamNote::Stage(stage), Some(s)) => s.on_stage(&stage),
                (StreamNote::Locked { token, waited }, Some(s)) => s.on_locked(token, waited),
                _ => false,
            };
            if changed {
                self.say_stream_step();
            }
        }
    }

    /// The status line follows the stream start's step while it still shows what the start said.
    fn say_stream_step(&mut self) {
        let Some(s) = &self.stream_start else { return };
        let line = s.step_line();
        if self.stream_said.as_ref().is_some_and(|said| *said == self.status) {
            self.say(Tone::Normal, line);
            self.stream_said = Some(self.status.clone());
        }
    }

    /// Connect a recorded marker scan as the scanner (development, `--replay`).
    pub fn connect_replay(&mut self, recording: std::path::PathBuf, camparam: std::path::PathBuf) {
        match crate::replay::ReplayDevice::open(recording, camparam) {
            Ok(device) => {
                // The recording is a Full-field HD marker stream.
                self.scan_config.tracking = scancraft_driver::TrackingMode::Marker;
                self.connect_device(Box::new(device), "replay");
            }
            Err(e) => self.say(Tone::Error, format!("Cannot open the recording: {e}")),
        }
    }

    /// Connects an already opened device (a recording, or a simulator set up by a test).
    pub fn connect_device(&mut self, mut device: Box<dyn scancraft_driver::ScannerDevice>, driver_id: &str) {
        {
            let _rt = self.rt.enter();
            crate::stream_status::watch_device(device.as_mut(), &self.notes_tx, true);
        }
        let info = device.info().clone();
        let capabilities = device.capabilities().clone();
        let device = Arc::new(tokio::sync::Mutex::new(device));
        self.connecting = true;
        let tx = self.dev_tx.clone();
        let driver_id = driver_id.to_string();
        self.rt.spawn(async move {
            let _ = tx.send(DeviceEvent::Connected { device, info, capabilities, driver_id }).await;
        });
    }

    pub fn connect_mock(&mut self) {
        self.connect_transport("mock".into(), DeviceTransport::Virtual { name: "simulated_scanner_0".into() }, "the simulator".into());
    }

    pub fn ip_valid(&self) -> bool {
        self.settings.ip.trim().parse::<std::net::Ipv4Addr>().is_ok()
    }

    pub fn connect_ip(&mut self) {
        if !self.ip_valid() {
            self.say(Tone::Error, "Enter an IPv4 address, for example 192.168.1.20");
            return;
        }
        let ip = self.settings.ip.trim().to_string();
        let transport = DeviceTransport::WiFi { ip: ip.clone(), control_port: 80, data_port: 8871, imu_port: 9999 };
        self.connect_transport("revopoint".into(), transport, ip);
    }

    pub fn disconnect(&mut self) {
        self.end_stream(|_| true, "given up (disconnect)");
        self.overlay = None;
        self.rates = None;
        self.stop_preview();
        self.stop_scan();
        if let Some(conn) = self.connection.take() {
            let tx = self.dev_tx.clone();
            let handle = self.rt.spawn(async move {
                let mut dev = conn.device.lock().await;
                let _ = dev.stop_scan().await;
                let _ = dev.disconnect().await;
                let _ = tx.send(DeviceEvent::Disconnected).await;
            });
            self.disconnecting.retain(|h| !h.is_finished());
            self.disconnecting.push(handle);
        }
        self.updates = None;
        self.distance_mm = None;
        self.tracking = None;
        self.fps.clear();
        self.say(Tone::Normal, "Disconnected");
    }

    pub fn start_preview(&mut self) {
        if self.connection.is_none() || self.previewing || self.preview_starting || self.capture != Capture::Idle {
            return;
        }
        if self.engine_replacement_blocks_stream() {
            return;
        }
        if self.connection.is_none() {
            return;
        }
        self.preview_starting = true;
        log::info!("live preview: start asked");
        let token = self.begin_stream(StreamOp::Preview, crate::stream_status::STEP_WAITING, false, false);
        let notes = self.notes_tx.clone();
        let Some(conn) = &self.connection else { return };
        if self.settings.live_ai_segment && self.ai_status.ready && self.ai_status.models_dir.is_dir() && self.ai_status.runtime_dir.is_dir() {
            self.ai_engine.warm_up_live();
        }
        let device = conn.device.clone();
        let tx = self.dev_tx.clone();
        self.rt.spawn(async move {
            let asked = std::time::Instant::now();
            let mut dev = device.lock().await;
            let _ = notes.send(StreamNote::Locked { token, waited: asked.elapsed() });
            match dev.start_preview().await {
                Ok(rx) => {
                    let _ = tx.send(DeviceEvent::PreviewStarted(rx)).await;
                }
                Err(e) => {
                    let _ = tx.send(DeviceEvent::PreviewFailed(e.to_string())).await;
                }
            }
        });
    }

    /// Starts the live preview on its own, so the camera views and the live AI mask show the
    /// scanner working without a click: after connecting and after a capture stopped. Not while
    /// the window is closing (a stop on the way to quitting).
    pub(crate) fn auto_start_preview(&mut self) {
        if self.close_window {
            return;
        }
        log::info!("live preview: starts on its own");
        self.start_preview();
        self.preview_auto = self.preview_starting;
    }

    /// After a capture stopped: the live preview starts on its own
    /// ([`crate::stream_status::auto_preview_after_stop`]), except with
    /// `SCANCRAFT_NO_AUTO_PREVIEW` and over Wi-Fi after a capture in another light source than
    /// Full-field HD. Then a toast says so: the scanner's Play button starts a capture only from
    /// the live preview, and with no stream running the scanner's buttons do not even reach the
    /// app (they are read from the frame headers), so a Play there does nothing at all.
    pub(crate) fn preview_after_stop(&mut self, light: scancraft_driver::LightSource) {
        let transport = self.connection.as_ref().map(|c| c.info.active_transport.clone());
        let wifi_switch = crate::stream_status::wifi_auto_preview_from_env();
        if self.no_auto_preview {
            log::info!("SCANCRAFT_NO_AUTO_PREVIEW: no live preview after the capture stop");
        } else if transport.as_ref().is_some_and(|t| !crate::stream_status::auto_preview_after_stop(false, t, light, wifi_switch)) {
            log::info!("live preview: not started on its own after a {light:?} capture over Wi-Fi (SCANCRAFT_WIFI_AUTO_PREVIEW=1 starts it)");
            if self.toast_action.is_none() || self.current_toast().is_none() {
                self.show_toast(WIFI_PREVIEW_OFF_HINT);
            }
        } else {
            self.auto_start_preview();
        }
    }

    pub fn stop_preview(&mut self) {
        if !self.previewing && !self.preview_starting {
            return;
        }
        log::info!("live preview: stop asked (it was {})", if self.previewing { "running" } else { "starting" });
        self.end_stream(|op| *op == StreamOp::Preview, "live preview start given up");
        self.previewing = false;
        self.preview_starting = false;
        self.updates = None;
        self.live_color_frame_index = None;
        self.fps.clear();
        if let Some(conn) = &self.connection {
            let device = conn.device.clone();
            self.rt.spawn(async move {
                let asked = std::time::Instant::now();
                let mut dev = device.lock().await;
                let locked = asked.elapsed();
                let _ = dev.stop_preview().await;
                log::info!("live preview: stopped {} ms after the stop was asked (waited {} ms for the scanner)", asked.elapsed().as_millis(), locked.as_millis());
            });
        }
    }

    /// The live preview's frames stopped by themselves (`poll_updates`): say so instead of
    /// leaving a frozen view, and send the scanner the stop (one client at a time; the RGB task
    /// would otherwise keep reconnecting, and a media session closed only on the host side is how
    /// the media server wedges). Live Preview starts it again.
    fn preview_ended(&mut self) {
        log::warn!("live preview: the frame stream ended without a stop; stopping the scanner");
        self.stop_preview();
        self.say(Tone::Error, "Live preview ended: the scanner stopped sending frames");
    }

    /// The connected scanner's modes, or `None` when nothing is connected.
    pub fn modes(&self) -> Option<&ModeSupport> {
        self.connection.as_ref().map(|c| &c.capabilities.modes)
    }

    pub fn mode_choice(&self) -> Choice {
        Choice { light: self.scan_config.light, tracking: self.scan_config.tracking, object: self.scan_config.object }
    }

    /// Set the three choices as they are (scripts, connecting): the camera settings follow the
    /// preset of the new scan mode and object unless the user changed exposure or gain
    /// (`camera_override`), and the depth window follows the scan mode's working distance when it
    /// no longer fits. Use [`ScanCraftApp::choose_mode`] for a change the user made: it also
    /// moves the other two choices to a combination the scanner can scan.
    pub fn set_mode_choice(&mut self, c: Choice) {
        let preset_changed = c.light != self.scan_config.light || c.object != self.scan_config.object;
        let light_changed = c.light != self.scan_config.light;
        let tracking_changed = c.tracking != self.scan_config.tracking;
        self.scan_config.light = c.light;
        self.scan_config.tracking = c.tracking;
        self.scan_config.object = c.object;
        if preset_changed {
            if self.scan_config.camera_override {
                // Exposure and gain are the user's: they stay, and the dialog says how to go back
                // (only where the new choice has a preset to go back to).
                if scan_modes::preset(c.light, c.object).is_some() {
                    self.note_setup("Exposure kept; Reset applies the preset.", true);
                }
            } else {
                self.apply_preset();
            }
        }
        if light_changed {
            self.fit_depth_window_to_mode();
        }
        if light_changed || tracking_changed {
            // + / − change the new mode's own setting (what captures its points), not M's
            // choice from before (the tracking can change the stream: Cross Lines + Color).
            self.step_choice = None;
        }
    }

    /// A scan mode without a camera preset: the depth window moves to the mode's working
    /// distance (driver text) when the current one does not lie inside it. The window of a mode
    /// with a preset comes from [`ScanCraftApp::apply_preset`].
    fn fit_depth_window_to_mode(&mut self) {
        if scan_modes::preset(self.scan_config.light, self.scan_config.object).is_some() {
            return;
        }
        let Some((lo, hi)) = self.modes().and_then(|m| m.info.light(self.scan_config.light)).and_then(|t| t.distance_mm) else { return };
        let (lo, hi) = (lo as f32, hi as f32);
        if self.settings.min_mm >= lo && self.settings.max_mm <= hi {
            return;
        }
        self.settings.min_mm = lo;
        self.settings.max_mm = hi;
        // No Reset: the window follows the mode's distance, there is no earlier value to go back to.
        self.note_setup(&format!("Depth window set to {lo:.0}–{hi:.0} mm for {}.", self.scan_config.light.label()), false);
    }

    /// The user picked `value` of `field` in the Scan Setup (`c` is the choice with it set): the
    /// other two choices move to the nearest combination the scanner can scan, and a notice says
    /// what moved (R2). Without a scanner nothing is judged and the pick is taken as it is.
    pub fn choose_mode(&mut self, field: scan_modes::Field, c: Choice) {
        let before = self.mode_choice();
        self.setup_notice = None;
        let reconciled = match self.modes() {
            Some(m) => scan_modes::reconcile_after_change(m, c, field),
            None => scan_modes::Reconciled { choice: c, notice: None },
        };
        let to = reconciled.choice;
        self.setup_adjusted_fields = [
            field != scan_modes::Field::Light && to.light != before.light,
            field != scan_modes::Field::Tracking && to.tracking != before.tracking,
            field != scan_modes::Field::Object && to.object != before.object,
        ];
        self.set_mode_choice(to);
        if let Some(text) = reconciled.notice {
            // The notice of the preset / window follows the one for the fields that moved.
            let extra = self.setup_notice.take();
            self.setup_notice = Some(SetupNotice { text: match &extra { Some(e) => format!("{text} {}", e.text), None => text }, reset: extra.is_some_and(|e| e.reset) });
        }
    }

    /// One line the Scan Setup shows after a change moved something (`reset`: offer Reset, which
    /// applies the preset of the choice).
    fn note_setup(&mut self, text: &str, reset: bool) {
        self.setup_notice = Some(match self.setup_notice.take() {
            Some(old) => SetupNotice { text: format!("{} {text}", old.text), reset: old.reset || reset },
            None => SetupNotice { text: text.to_string(), reset },
        });
    }

    /// Exposure, gain and depth window from the preset of the chosen light source and object
    /// (the device applies the same preset when the stream starts).
    pub fn apply_preset(&mut self) {
        self.camera_from_preset = false;
        self.scan_config.camera_override = false;
        self.scan_config.laser_exposure_us = None;
        if let Some((exposure_us, gain, (near, far))) = scan_modes::preset(self.scan_config.light, self.scan_config.object) {
            self.scan_config.depth_exposure_us = exposure_us;
            self.scan_config.depth_gain = gain;
            self.settings.min_mm = near;
            self.settings.max_mm = far;
            self.camera_from_preset = true;
        }
    }

    /// The Camera View's Reset: [`Self::apply_preset`], but a laser exposure the running capture
    /// already took live stays (`laser_reset_blocked`: the scanner keeps it until the capture ends).
    pub fn reset_to_preset(&mut self) {
        let kept = self.laser_reset_blocked().and(self.scan_config.laser_exposure_us);
        self.apply_preset();
        if kept.is_some() {
            self.scan_config.laser_exposure_us = kept;
        }
    }

    /// Why the current choice cannot be scanned, if it cannot.
    pub fn mode_blocked(&self) -> Option<String> {
        self.mode_blocked_for(&self.scan_config)
    }

    /// Why a capture with `config` cannot start on the connected scanner (and its link), if it
    /// cannot: the reason of the option the scanner does not offer, else of the combination.
    pub fn mode_blocked_for(&self, config: &ScanConfig) -> Option<String> {
        let m = self.modes()?;
        let c = Choice { light: config.light, tracking: config.tracking, object: config.object };
        if m.can_scan(c.light, c.tracking, c.object) {
            return None;
        }
        let name = |a: scancraft_driver::Availability| match a {
            scancraft_driver::Availability::NotImplemented(why) => Some(format!("Not available yet: {why}")),
            scancraft_driver::Availability::Unsupported => Some("this scanner does not have it".to_string()),
            scancraft_driver::Availability::Available => None,
        };
        let reason = name(m.light(c.light))
            .map(|w| format!("{}: {w}", c.light.label()))
            .or_else(|| name(m.tracking(c.tracking)).map(|w| format!("{} tracking: {w}", c.tracking.label())))
            .or_else(|| name(m.object(c.object)).map(|w| format!("{}: {w}", scan_modes::object_name(Some(m), c.object))));
        Some(reason.unwrap_or_else(|| format!("{} with {} tracking is not available for {} on this scanner", c.light.label(), c.tracking.label(), scan_modes::object_name(Some(m), c.object))))
    }

    /// Why pass `id` cannot be continued now, if it cannot (R16, R18): the pass, the scanner and
    /// its link must all allow it. A continue runs with the pass's own settings, so *its* mode
    /// must be startable on the connected scanner.
    pub fn continue_refusal(&self, id: u32) -> Option<String> {
        let Some(pass) = self.passes.iter().find(|p| p.id == id) else { return Some("This pass is gone".into()) };
        if pass.is_fixed() {
            return Some("An imported pass cannot be continued".into());
        }
        if pass.is_cleaned() {
            return Some("A cleaned pass cannot be continued: reset its cleaning first".into());
        }
        let Some(conn) = &self.connection else { return Some("Connect a scanner first".into()) };
        if self.capture != Capture::Idle {
            return Some("Stop the capture first".into());
        }
        if self.busy.is_some() {
            return Some("Another operation is running".into());
        }
        // The same scanner: calibration and laser planes belong to one device. A pass of this
        // session keeps the plain serial; one from a saved project keeps an anonymous hash made
        // with the key of the PC that saved it. A hash cannot be compared with a plain serial (and
        // another PC's cannot be told from another scanner's), so the model decides then.
        if let (Some(then), now) = (pass.meta.device.as_ref(), &conn.info) {
            let serial_differs = !then.serial_number.is_empty() && !now.serial_number.is_empty() && !scancraft_io::capture::is_serial_hash(&then.serial_number) && then.serial_number != now.serial_number;
            if serial_differs || then.model != now.model {
                return Some(format!("Pass {id} was captured with another scanner ({}): continue it with that one", then.model));
            }
        }
        if let Some(why) = self.mode_blocked_for(&pass.meta.scan_config) {
            return Some(format!("The pass's own settings cannot start now: {why}"));
        }
        // The start would be refused anyway when the scanner cannot find its place again (laser
        // lines placed by markers on a pass with too few): grey the button with the reason.
        self.locate_blocked(Some(id))
    }

    /// The settings a capture starts with: the card's, or for a pass that is continued the pass's
    /// own fixed fields (scan mode, tracking, object, colour, motion, pitch) with the card's
    /// adjustable ones (exposure, gain, laser power, ...). A continue never mixes modes.
    pub fn capture_config(&self) -> ScanConfig {
        match self.continue_pass.and_then(|id| self.passes.iter().find(|p| p.id == id)) {
            Some(p) => continued_config(&p.meta.scan_config, &self.scan_config),
            None => self.scan_config.clone(),
        }
    }

    /// The Scan Setup dialog opens (the setup counts as seen).
    pub fn open_setup(&mut self) {
        self.setup_open = true;
        self.setup_seen = true;
        self.setup_notice = None;
        self.setup_adjusted_fields = [false; 3];
    }

    pub fn close_setup(&mut self) {
        self.setup_open = false;
    }

    /// Start Capture from a button or `Space`: the first capture of a session with no pass shows
    /// the setup first (R15a), later ones start at once. Without a scanner it says why nothing
    /// starts.
    pub fn start_scan_from_ui(&mut self) {
        if self.connection.is_none() {
            self.say(Tone::Warning, "Connect a scanner first");
            return;
        }
        if self.capture == Capture::Idle && !self.setup_seen && self.passes.is_empty() {
            self.open_setup();
            return;
        }
        self.start_scan();
    }

    /// Why Start Capture cannot start with the setup as it is, if it cannot.
    pub fn start_blocked(&self) -> Option<String> {
        if self.connection.is_none() {
            return Some("Connect a scanner first".to_string());
        }
        match self.capture {
            Capture::Idle => {}
            Capture::Stopping => return Some("Wait for the capture to stop".to_string()),
            _ => return Some("A capture is running".to_string()),
        }
        self.mode_blocked().or_else(|| self.locate_blocked(None))
    }

    /// Whether Record colour is on, and when the toggle is fixed, why (R11). Colour recording
    /// changes nothing else; Color tracking needs it; a scanner without a colour camera, or a
    /// mode that sends no colour on this link, cannot have it.
    pub fn record_colour(&self) -> ColourState {
        let c = &self.scan_config;
        let Some(conn) = &self.connection else {
            return ColourState { on: c.color_texture, fixed: Some("Connect a scanner to see whether it records colour".into()) };
        };
        let caps = &conn.capabilities;
        if !caps.has_rgb_camera {
            return ColourState { on: false, fixed: Some("This scanner has no colour camera".into()) };
        }
        if let Some(why) = caps.color_off_reason(c.light, c.tracking) {
            return ColourState { on: false, fixed: Some(why.to_string()) };
        }
        if c.tracking == scancraft_driver::TrackingMode::Color {
            return ColourState { on: true, fixed: Some("Color tracking joins frames by the colour image".into()) };
        }
        ColourState { on: c.color_texture, fixed: None }
    }

    /// Whether a pass captured with `config` recorded colour, for its summary: the setting, but
    /// not where the connected scanner's link sends no colour for that mode (`color_off`), and
    /// always for Color tracking, which needs the colour image.
    pub fn pass_has_colour(&self, config: &ScanConfig) -> bool {
        if config.tracking == scancraft_driver::TrackingMode::Color {
            return true;
        }
        config.color_texture && !self.connection.as_ref().is_some_and(|c| c.capabilities.color_off_reason(config.light, config.tracking).is_some())
    }

    pub fn set_record_colour(&mut self, on: bool) {
        if self.record_colour().fixed.is_none() {
            self.scan_config.color_texture = on;
        }
    }

    /// What the setup says about the live AI mask: `Some(reason)` when the mask will be off for a
    /// pass with these settings although the user turned it on.
    pub fn live_mask_line(&self) -> Option<String> {
        if !self.live_ai.is_enabled() {
            return None;
        }
        self.live_mask_off_reason()
    }

    /// Fits the Camera View's width to `max_w` (the window's room), remembering a width the
    /// window cut so that it comes back when there is room again.
    pub fn fit_inset_width(&mut self, max_w: f32) {
        use crate::ui_viewport::INSET_MIN_W;
        let base = self.inset_wanted.filter(|(cut, _)| *cut == self.inset_width).map_or(self.inset_width, |(_, wanted)| wanted);
        let fitted = base.clamp(INSET_MIN_W, max_w.max(INSET_MIN_W));
        self.inset_wanted = (base > fitted).then_some((fitted, base));
        self.inset_width = fitted;
    }

    /// The pass strip's pass: the last one captured, if it still exists.
    pub fn strip_pass(&self) -> Option<&ScanPass> {
        let id = self.last_capture.as_ref()?.pass?;
        self.passes.iter().find(|p| p.id == id)
    }

    /// Whether the card's setup differs from pass `id` in a field the pass fixes (scan mode,
    /// tracking, object, motion, pitch, colour): then "Continue This Pass" runs on the pass's
    /// own settings and says so (R18).
    pub fn setup_differs_from_pass(&self, id: u32) -> Option<String> {
        let p = self.passes.iter().find(|p| p.id == id)?;
        let (a, b) = (&p.meta.scan_config, &self.scan_config);
                let differs = a.light != b.light || a.tracking != b.tracking || a.object != b.object || a.turntable_mode != b.turntable_mode || a.accuracy != b.accuracy || a.color_texture != b.color_texture;
        differs.then(|| {
            let m = self.modes();
            format!("{} · {} tracking", a.light.label(), a.tracking.label()) + &format!(" · {}", scan_modes::object_name(m, a.object))
        })
    }

    /// The segments of a pass's capture record whose fixed settings disagree: a pass captured
    /// before settings were fixed per pass (2026-12) can mix modes. `None` for a pass of one
    /// kind of setting.
    pub fn mixed_settings(&self, id: u32) -> Option<Vec<String>> {
        let p = self.passes.iter().find(|p| p.id == id)?;
        let log = p.meta.capture.as_ref()?.lock().ok()?;
        mixed_segments(&log.record.captures)
    }

    /// Why a new pass with pass `id`'s settings cannot start now, if it cannot.
    pub fn start_blocked_for_new_pass(&self, id: u32) -> Option<String> {
        if self.connection.is_none() {
            return Some("Connect a scanner first".to_string());
        }
        if self.capture != Capture::Idle {
            return Some("Stop the capture first".to_string());
        }
        let p = self.passes.iter().find(|p| p.id == id)?;
        let config = continued_config(&p.meta.scan_config, &self.scan_config);
        self.mode_blocked_for(&p.meta.scan_config).or_else(|| self.locate_blocked_with(&config, None))
    }

    /// Continue the pass the strip shows.
    pub fn continue_last(&mut self) {
        if let Some(id) = self.strip_pass().map(|p| p.id) {
            self.stage = Stage::Scan;
            self.continue_scan(id);
        }
    }

    /// New Pass, Same Settings: the setup of the pass just captured (it already is the card's
    /// unless the user changed it since), a new pass.
    pub fn new_pass_same_settings(&mut self) {
        if let Some(p) = self.strip_pass() {
            self.scan_config = continued_config(&p.meta.scan_config, &self.scan_config);
        }
        self.stage = Stage::Scan;
        self.start_scan();
    }

    /// New Pass, Other Settings…: the dialog, starting from the pass just captured.
    pub fn new_pass_other_settings(&mut self) {
        if let Some(p) = self.strip_pass() {
            self.scan_config = continued_config(&p.meta.scan_config, &self.scan_config);
        }
        self.open_setup();
    }

    pub fn start_scan(&mut self) {
        self.continue_pass = None;
        self.begin_capture();
    }

    /// Start capturing into an existing pass, with its tracker. Continue Pass is for an object that
    /// has not moved (every new pass is a fresh scan in a frame of its own, aligned afterwards): only
    /// the scanner was put down and picked up, so the capture first finds the scanner's place on
    /// the pass's model, by its markers in the marker modes (`MarkerPlan::seed`) or by its surface,
    /// and fuses nothing until it has (`Tracker::begin_locating`). It no longer carries on from
    /// the last pose: that put a continued marker pass where the previous session had ended
    /// (2026-12-10).
    pub fn continue_scan(&mut self, pass: u32) {
        if !self.passes.iter().any(|p| p.id == pass && !p.is_fixed() && !p.is_cleaned()) {
            return;
        }
        // The pass's own mode must be startable now (same scanner, a link that offers it).
        if let Some(why) = self.continue_refusal(pass).filter(|_| self.connection.is_some() && self.capture == Capture::Idle) {
            self.say(Tone::Error, format!("Cannot continue: {why}"));
            return;
        }
        self.continue_pass = Some(pass);
        self.begin_capture();
    }

    fn begin_capture(&mut self) {
        if self.connection.is_none() {
            self.say(Tone::Warning, "Connect a scanner first");
            return;
        }
        if self.capture != Capture::Idle {
            if self.capture == Capture::Stopping {
                self.say(Tone::Warning, "Wait for the capture to stop, then start again");
            }
            return;
        }
        if self.engine_replacement_blocks_stream() {
            return;
        }
        let Some(conn) = &self.connection else { return };
        let device = conn.device.clone();
        // SCANCRAFT_EXPERIMENTAL_MODES (live checks of modes not offered yet): the driver's own
        // capability check decides, opened by the same switch.
        let experimental = std::env::var_os("SCANCRAFT_EXPERIMENTAL_MODES").is_some();
        // A continued pass is judged on its own settings, not the card's (F3).
        let config = self.capture_config();
        if let Some(reason) = self.mode_blocked_for(&config).filter(|_| !experimental) {
            self.say(Tone::Error, format!("Cannot start: {reason}"));
            return;
        }
        // Continue Pass finds its place before it fuses anything; in the
        // laser modes only markers can place a frame.
        if let Some(why) = self.locate_blocked(self.continue_pass) {
            self.continue_pass = None;
            self.say(Tone::Warning, why);
            return;
        }
        // What the user waits for, step by step, and in the log with its time since the click.
        let preview_was_on = self.previewing || self.preview_starting;
        let op = match self.continue_pass {
            Some(id) => StreamOp::Continue(self.pass_name(id)),
            None => StreamOp::Capture,
        };
        log::info!("click: {} ({} · {} tracking · {}; live preview {})", op.heading(), config.light.label(), config.tracking.label(), config.object.label(), if preview_was_on { "on" } else { "off" });
        self.stop_preview();
        self.capture = Capture::Starting;
        self.capture_mode = Some((config.light, config.tracking));
        self.last_capture = None;
        // Global Marker: say which of the three starts this is (a chosen map, a map built while
        // capturing, a marker map capture), never silently (R13).
        match (self.global_marker_plan(), self.continue_pass) {
            (Some(plan), None) => self.say(Tone::Normal, format!("Starting capture… Global Marker: {}", plan.to_lowercase_first())),
            _ => self.say(Tone::Normal, "Starting capture…"),
        }
        // A Global Marker start keeps its message in the status line (R13); the pill shows the steps.
        let status_follows = self.global_marker_plan().is_none() || self.continue_pass.is_some();
        let first_step = if preview_was_on { crate::stream_status::STEP_STOPPING_PREVIEW } else { crate::stream_status::STEP_WAITING };
        let token = self.begin_stream(op, first_step, false, status_follows);
        let notes = self.notes_tx.clone();
        let tx = self.dev_tx.clone();
        // The pass this capture fills, and where its raw streams are recorded.
        let pass = match self.continue_pass {
            Some(id) => id,
            None => {
                // Never the id of a pass folder already on disk (recorded, not saved, crashed).
                let mut id = self.next_pass_id;
                while self.pass_folder_taken(id) {
                    id += 1;
                }
                self.next_pass_id = id + 1;
                self.reserved_pass = Some(id);
                id
            }
        };
        // A marker map capture keeps only the map: no raw streams.
        let recording = if self.marker_maps.capturing() { Ok(None) } else { self.recording_target(pass) };
        let (target, pass_dir, mut not_recorded) = match recording {
            Ok(Some((t, dir))) => (Some(t), Some(dir), None),
            Ok(None) => (None, None, None),
            Err(why) => (None, None, Some(why)),
        };
        let stop_early = Arc::new(AtomicBool::new(false));
        self.scan_stop_early = Some(Arc::clone(&stop_early));
        // This start's number: the value the counter holds now (fetch_add returns the old one;
        // the start task's "no newer start since" test is `load() == serial`).
        let serial = self.scan_serial.fetch_add(1, Ordering::SeqCst) + 1;
        let serials = Arc::clone(&self.scan_serial);
        #[cfg(test)]
        let start_delay = self.start_delay;
        self.rt.spawn(async move {
            #[cfg(test)]
            if let Some(d) = start_delay {
                tokio::time::sleep(d).await;
            }
            let asked = std::time::Instant::now();
            let mut dev = device.lock().await;
            let locked_at = std::time::Instant::now();
            let _ = notes.send(StreamNote::Locked { token, waited: asked.elapsed() });
            let mut target = target;
            if let Some(t) = target.clone() {
                if !dev.set_recording(Some(t)) {
                    target = None;
                    not_recorded = Some("this scanner has no raw stream to record".into());
                }
            }
            let started = dev.start_scan(&config).await;
            log::info!(
                "start_scan {} after {} ms with the scanner ({} ms after the start task asked for it)",
                if started.is_ok() { "returned" } else { "failed" },
                locked_at.elapsed().as_millis(),
                asked.elapsed().as_millis()
            );
            match started {
                Ok(rx) => {
                    // Stopped while starting: the stop reached the scanner first. Stop the
                    // stream now (the stop task sends ScanStopped either way), unless a newer
                    // start has been asked for since (its own start takes the scanner).
                    if stop_early.load(Ordering::SeqCst) {
                        if serials.load(Ordering::SeqCst) == serial {
                            let _ = dev.stop_scan().await;
                        }
                        return;
                    }
                    let info = dev.recording_info(&config);
                    let drops = dev.frame_drops();
                    let start = Box::new(crate::model::CaptureStart { info, target, pass_dir, not_recorded, drops });
                    let _ = tx.send(DeviceEvent::ScanStarted(rx, config, start)).await;
                }
                Err(e) => {
                    let _ = dev.set_recording(None);
                    let _ = tx.send(DeviceEvent::ScanFailed(e.to_string())).await;
                }
            }
        });
    }

    /// The folder raw streams of this tab are recorded into: the project folder or a bundle's
    /// working folder, else (a new or read-only project) a staging folder under the
    /// working-folder root that the first save moves into the project.
    pub fn capture_dir(&mut self) -> Result<std::path::PathBuf, String> {
        if matches!(self.project.store, crate::storage::Store::Folder { .. } | crate::storage::Store::Bundle { .. }) {
            if let Some(dir) = self.project.store.data_dir() {
                return Ok(dir);
            }
        }
        if let Some(dir) = &self.project.staging {
            return Ok(dir.clone());
        }
        let stamp = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_millis()).unwrap_or(0);
        let dir = self.prefs.work_root().join("captures").join(format!("{}-{stamp}", std::process::id()));
        std::fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
        self.project.staging = Some(dir.clone());
        Ok(dir)
    }

    /// Where pass `pass`'s raw streams go, or why they are not recorded (`Ok(None)`: not wanted,
    /// nothing to say: the simulator, a replay).
    fn recording_target(&mut self, pass: u32) -> Result<Option<(scancraft_driver::RecordingTarget, std::path::PathBuf)>, String> {
        let Some(conn) = &self.connection else { return Ok(None) };
        let simulator = matches!(conn.info.active_transport, DeviceTransport::Virtual { .. }) || conn.driver_id == "replay";
        if simulator && !self.record_simulator {
            return Ok(None);
        }
        if !self.prefs.record_raw {
            return Err("raw recording is turned off (Save Project card)".into());
        }
        let dir = self.capture_dir()?;
        let free = scancraft_io::fsutil::free_space(&dir).unwrap_or(u64::MAX);
        if free < self.min_free_to_record.0 {
            return Err(format!("only {} free on the drive of {}", scancraft_io::fsutil::format_bytes(free), dir.display()));
        }
        let pass_dir = dir.join(scancraft_io::project::pass_dir(pass));
        let (main, rgb) = (pass_dir.join("raw.bin"), pass_dir.join("raw_rgb.bin"));
        // A continued pass appends to its recording; a new pass starts one. A continued pass whose
        // recording is not in this folder (still in the staging folder after a save that could
        // not move it, or in the read-only original) and a file that already holds a recording
        // get files of their own for this session (`raw-<n>.bin`): no recording is written over.
        let continued = self.continue_pass == Some(pass);
        let log = self.passes.iter().find(|p| p.id == pass).and_then(|p| p.meta.capture.clone());
        let (sessions, recorded_before) = log.as_ref().and_then(|l| l.lock().ok().map(|l| (l.record.captures.len(), l.has_raw()))).unwrap_or((0, false));
        let holds = |p: &std::path::Path| std::fs::metadata(p).is_ok_and(|m| m.len() > 0);
        let target = if continued && main.is_file() {
            scancraft_driver::RecordingTarget::new(main, rgb, true)
        } else if !holds(&main) && !holds(&rgb) && !(continued && recorded_before) {
            scancraft_driver::RecordingTarget::new(main, rgb, false)
        } else {
            let mut n = sessions.max(1);
            while holds(&pass_dir.join(format!("raw-{n}.bin"))) || holds(&pass_dir.join(format!("raw_rgb-{n}.bin"))) {
                n += 1;
            }
            scancraft_driver::RecordingTarget::new(pass_dir.join(format!("raw-{n}.bin")), pass_dir.join(format!("raw_rgb-{n}.bin")), false)
        };
        Ok(Some((target, pass_dir)))
    }

    /// Whether pass folder `id` already holds files where this tab records (or in its project
    /// folder): a pass recorded but never saved before a crash. Its id is not given to a new pass.
    fn pass_folder_taken(&self, id: u32) -> bool {
        let name = scancraft_io::project::pass_dir(id);
        [self.project.store.data_dir(), self.project.staging.clone()].into_iter().flatten().any(|d| std::fs::read_dir(d.join(&name)).is_ok_and(|mut e| e.next().is_some()))
    }

    /// "raw scan recordings (1.2 GB in <folder>)" when this tab's staging folder holds some (they
    /// are in no saved project yet).
    pub fn staged_raw_note(&self) -> Option<String> {
        let dir = self.project.staging.as_ref()?;
        let bytes: u64 = raw_files_in(dir).iter().map(|f| f.1).sum();
        (bytes > 0).then(|| format!("raw scan recordings ({} in {})", scancraft_io::fsutil::format_bytes(bytes), dir.display()))
    }

    /// Pass folders in the project folder with a recording or capture record of a pass the
    /// project does not have (scanned, never saved).
    pub fn unsaved_pass_folders(&self) -> Vec<u32> {
        let Some(dir) = self.project.store.data_dir() else { return Vec::new() };
        let mut ids: Vec<u32> = std::fs::read_dir(&dir)
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|e| e.file_name().to_str().and_then(|n| n.strip_prefix("pass-")).and_then(|n| n.parse::<u32>().ok()).map(|id| (id, e.path())))
            .filter(|(id, _)| !self.passes.iter().any(|p| p.id == *id))
            .filter(|(_, path)| std::fs::read_dir(path).into_iter().flatten().flatten().any(|f| f.file_name().to_str().is_some_and(|n| n == "capture.json" || scancraft_io::capture::is_raw_stream_name(n))))
            .map(|(id, _)| id)
            .collect();
        ids.sort_unstable();
        ids
    }

    /// Notes something about the running capture in its pass's capture record.
    fn capture_event(&mut self, what: String) {
        let Some(capture) = self.active_pass.and_then(|id| self.passes.iter().find(|p| p.id == id)).and_then(|p| p.meta.capture.clone()) else { return };
        if let Ok(mut log) = capture.lock() {
            log.event(what);
        };
    }

    /// While capturing: stops the raw recording when its drive is nearly full and warns once
    /// when the disk could not keep up (records were dropped). Scanning goes on either way.
    fn watch_recording(&mut self) {
        if !matches!(self.capture, Capture::Running | Capture::Paused) {
            return;
        }
        if self.recording_check.is_some_and(|t| t.elapsed() < Duration::from_secs(2)) {
            return;
        }
        self.recording_check = Some(Instant::now());
        let Some(capture) = self.active_pass.and_then(|id| self.passes.iter().find(|p| p.id == id)).and_then(|p| p.meta.capture.clone()) else { return };
        let (stats, dropped, dir) = match capture.lock() {
            Ok(mut log) => {
                log.refresh();
                (log.recording_stats(), log.dropped_records(), log.record_root.clone())
            }
            Err(_) => return,
        };
        if stats.is_empty() {
            return;
        }
        // The capture files are kept current while recording (a crash loses at most this much
        // of the tracking log; the raw streams are flushed by their writers).
        if self.capture_files_written.is_none_or(|t| t.elapsed() >= CAPTURE_FILES_EVERY) {
            self.capture_files_written = Some(Instant::now());
            if let Some(id) = self.active_pass {
                write_capture_files(capture.clone(), id, false);
            }
        }
        if let Some(free) = dir.and_then(|d| scancraft_io::fsutil::free_space(&d).ok()) {
            if free < self.min_free_to_record.1 && !stats.iter().all(|s| s.stop.load(Ordering::Relaxed)) {
                for s in &stats {
                    s.stop.store(true, Ordering::Relaxed);
                }
                let msg = format!("Raw recording stopped: only {} left on the drive. Scanning goes on", scancraft_io::fsutil::format_bytes(free));
                self.capture_event(msg.clone());
                self.say(Tone::Warning, msg);
            }
        }
        if dropped > self.recording_dropped_seen {
            if self.recording_dropped_seen == 0 {
                let msg = format!("The disk cannot keep up with the raw stream: {dropped} frames were not recorded. Scanning goes on");
                self.show_toast(msg.clone());
                self.say(Tone::Warning, msg);
            }
            self.capture_event(format!("{} frames not captured so far (disk too slow)", dropped));
            self.recording_dropped_seen = dropped;
        }
    }

    /// The raw stream bytes recorded for a pass (shown in the interface).
    pub fn raw_bytes(&self, pass: &ScanPass) -> u64 {
        pass.meta.capture.as_ref().and_then(|c| c.lock().ok().map(|l| l.raw_bytes())).unwrap_or(0)
    }

    /// Changes the project's notes (an unsaved change).
    pub fn set_notes(&mut self, notes: String) {
        if notes != self.project.notes {
            self.project.notes = notes;
            self.next_generation += 1;
        }
    }

    /// The raw stream bytes recorded in this project.
    pub fn project_raw_bytes(&self) -> u64 {
        self.passes.iter().map(|p| self.raw_bytes(p)).sum()
    }

    pub fn toggle_pause(&mut self) {
        let Some(conn) = &self.connection else { return };
        let pause = match self.capture {
            Capture::Running => true,
            Capture::Paused => false,
            _ => return,
        };
        if pause {
            // Stop registering at once; frames already in flight must not reach the model.
            self.paused_flag.store(true, Ordering::Relaxed);
        }
        let device = conn.device.clone();
        self.capture_event(if pause { "paused".into() } else { "resumed".into() });
        let tx = self.dev_tx.clone();
        self.rt.spawn(async move {
            let mut dev = device.lock().await;
            let result = if pause { dev.pause_scan().await } else { dev.resume_scan().await };
            match result {
                Ok(()) => {
                    let _ = tx.send(DeviceEvent::Paused(pause)).await;
                }
                Err(e) => {
                    let _ = tx.send(DeviceEvent::ScanFailed(e.to_string())).await;
                }
            }
        });
    }

    pub fn stop_scan(&mut self) {
        if matches!(self.capture, Capture::Idle | Capture::Stopping) {
            return;
        }
        // A stop pressed while the start is still running: the stop task can reach the scanner
        // before the start task does, so it may find the device idle. The start task stops the
        // stream it just opened when it sees this flag (before it announces the start).
        if self.capture == Capture::Starting {
            if let Some(flag) = &self.scan_stop_early {
                flag.store(true, Ordering::SeqCst);
            }
            self.end_stream(|op| matches!(op, StreamOp::Capture | StreamOp::Continue(_)), "capture start stopped");
        }
        log::info!("click: Stop Capture");
        // Live exposure / gain / laser values still waiting for their interval are dropped: sent
        // after the stop they would be idle writes the capture never made (`param_sender.rs`).
        self.param_sender.clear();
        self.capture = Capture::Stopping;
        self.updates = None;
        if let Some(conn) = &self.connection {
            let device = conn.device.clone();
            let tx = self.dev_tx.clone();
            self.rt.spawn(async move {
                let _ = device.lock().await.stop_scan().await;
                let _ = tx.send(DeviceEvent::ScanStopped).await;
            });
        } else {
            self.capture = Capture::Idle;
            self.capture_mode = None;
        }
    }

    /// How exposure / gain changes reach the scanner on this link, in the light source that runs:
    /// the capture's own (Continue This Pass runs on the pass's light, which the card may not
    /// show) during a capture, else the chosen one.
    pub fn camera_control(&self) -> scancraft_driver::CameraControl {
        let light = self.settings_light();
        self.connection.as_ref().map_or(scancraft_driver::CameraControl::Live, |c| c.capabilities.camera_control(light))
    }

    /// The user changed exposure or gain: the value goes into the scan settings (used when a scan
    /// starts) and, during a capture, to the scanner at once when the link takes it while
    /// streaming. Over USB it does not (a control query during a USB stream can stop the
    /// scanner): the value waits for the next start.
    pub fn change_camera(&mut self, param: DeviceParam) {
        match param {
            DeviceParam::DepthExposure(us) => self.scan_config.depth_exposure_us = us,
            DeviceParam::DepthGain(gain) => self.scan_config.depth_gain = gain,
            _ => return,
        }
        self.camera_from_preset = false;
        self.scan_config.camera_override = true;
        if self.capture != Capture::Idle && self.camera_control() == scancraft_driver::CameraControl::Live {
            self.set_parameter(param);
        }
    }

    /// The user changed a laser setting (power, exposure): kept in the scan settings (used when a
    /// scan starts) and, during a capture, sent at once only where the link takes it while
    /// streaming (`ScannerCapabilities::laser_settings`); over USB it waits for the next start
    /// like the camera's exposure (a change during a USB stream can stop the scanner).
    pub fn change_laser(&mut self, param: DeviceParam) {
        let kind = match param {
            DeviceParam::LaserPower(power) => {
                self.scan_config.laser_power = power;
                crate::scanner_buttons::StepTarget::LaserPower
            }
            DeviceParam::LaserExposure(us) => {
                self.scan_config.laser_exposure_us = Some(us);
                crate::scanner_buttons::StepTarget::LaserExposure
            }
            _ => return,
        };
        if self.capture != Capture::Idle && self.step_control(kind) == Some(scancraft_driver::CameraControl::Live) {
            self.set_parameter(param);
        }
    }

    /// Send a runtime parameter to the device (exposure, gain, laser power). Changes are
    /// coalesced: per kind only the newest unsent value goes, in order, at most about three times
    /// a second (`param_sender.rs`), so a dragged slider does not flood the link.
    pub fn set_parameter(&mut self, param: DeviceParam) {
        if self.connection.is_none() {
            return;
        }
        self.capture_event(format!("set {param:?}"));
        let Some(conn) = &self.connection else { return };
        self.param_sender.push(&self.rt, conn.device.clone(), param, self.dev_tx.clone());
    }

    fn worker_config(&self, pitch_mm: f32) -> WorkerConfig {
        WorkerConfig {
            min_mm: self.settings.min_mm,
            max_mm: self.settings.max_mm,
            point_pitch_mm: pitch_mm,
            imu_to_sensor: self.connection.as_ref().and_then(|c| c.info.imu_to_sensor),
            laser_metro: None,
            live_mask_off: None,
            transport: self.connection.as_ref().map(|c| c.info.active_transport.clone()),
        }
    }

    pub fn poll_device_events(&mut self) {
        self.poll_stream_notes();
        if !self.pending_final.is_empty() {
            self.refresh_pending_final(None);
        }
        while let Ok(event) = self.dev_rx.try_recv() {
            match event {
                DeviceEvent::DiscoveryFinished(devices) => {
                    self.discovering = false;
                    self.selected_discovered = 0;
                    let n = devices.len();
                    self.discovered = devices;
                    if n == 0 {
                        self.say(Tone::Warning, "No scanners found");
                    } else {
                        self.say(Tone::Normal, format!("Found {n} scanner{}", if n == 1 { "" } else { "s" }));
                    }
                }
                DeviceEvent::Connected { device, info, capabilities, driver_id } => {
                    self.connecting = false;
                    self.end_stream(|op| *op == StreamOp::Connect, "connected");
                    let message = connect_message(&info, &capabilities);
                    let tone = if message.contains(LASER_OFF_OVER_USB) { Tone::Warning } else { Tone::Success };
                    let conn = Connection { device, info, capabilities, driver_id };
                    self.scanner_wifi = Default::default();
                    self.settings.min_mm = conn.info.recommended_distance_range_mm.0.min(self.settings.min_mm);
                    self.settings.max_mm = conn.info.recommended_distance_range_mm.1.max(self.settings.max_mm);
                    let choice = scan_modes::reconcile(&conn.capabilities.modes, self.mode_choice());
                    let has_rgb = conn.capabilities.has_rgb_camera;
                    self.connection = Some(conn);
                    self.scan_config.light = choice.light;
                    self.scan_config.tracking = choice.tracking;
                    self.scan_config.object = choice.object;
                    self.scan_config.color_texture = has_rgb;
                    self.apply_preset();
                    self.step_choice = None;
                    self.selection = Some(Node::Device);
                    self.say(tone, message);
                    if self.stage == Stage::Connect {
                        self.stage = Stage::Scan;
                    }
                    self.auto_start_preview();
                }
                DeviceEvent::ConnectFailed(e) => {
                    self.connecting = false;
                    self.end_stream(|op| *op == StreamOp::Connect, "connect failed");
                    self.say(Tone::Error, format!("Connection failed: {e}"));
                }
                DeviceEvent::PreviewStarted(rx) => {
                    self.end_stream(|op| *op == StreamOp::Preview, "live preview running");
                    self.preview_starting = false;
                    let auto = std::mem::take(&mut self.preview_auto);
                    if self.connection.is_none() || self.capture != Capture::Idle {
                        continue;
                    }
                    self.previewing = true;
                    self.step_choice = None;
                    let (tx, urx) = mpsc::channel(4);
                    self.updates = Some(urx);
                    self.fps.clear();
                    self.rt.spawn(worker::preview_worker(rx, tx, Arc::clone(&self.live_ai)));
                    if !auto {
                        self.say(Tone::Normal, "Live preview");
                    }
                }
                DeviceEvent::PreviewFailed(e) => {
                    self.end_stream(|op| *op == StreamOp::Preview, "live preview failed");
                    self.preview_starting = false;
                    self.preview_auto = false;
                    self.say(Tone::Error, format!("Preview failed: {e}"));
                }
                DeviceEvent::ScanStarted(rx, scan_config, start) => {
                    if self.capture != Capture::Starting {
                        continue;
                    }
                    self.end_stream(|op| matches!(op, StreamOp::Capture | StreamOp::Continue(_)), "capture running (first frame in)");
                    self.capture = Capture::Running;
                    // The mode that really started (a continued pass's own, not the card's).
                    self.capture_mode = Some((scan_config.light, scan_config.tracking));
                    self.step_choice = None;
                    self.budget_reached = false;
                    let mut config = self.worker_config(scan_config.accuracy.point_pitch_mm());
                    // A scan the live AI mask cannot work in (no colour frames, no depth image to
                    // cut) is captured unmasked; the scanner and the pipeline say so before frames come.
                    config.live_mask_off = crate::live_ai::mask_off_reason(self.connection.as_ref().map(|c| &c.capabilities), &scan_config);
                    let live_mask_off = config.live_mask_off.clone();
                    // The scanner's factory laser model rides in the calibration the driver reports
                    // at start; the laser depth source uses it when SCANCRAFT_LASER_PAIRING asks
                    // for a metro mode (the default `planes` ignores it).
                    if let Some((_, bytes)) = start.info.as_ref().and_then(|i| i.calibration.iter().find(|(n, _)| n == "camparam_blue/metroExtra.bin")) {
                        match scancraft_laser::metro::MetroModel::parse(bytes) {
                            Ok(model) => config.laser_metro = Some(model),
                            Err(e) => log::warn!("factory laser model metroExtra.bin could not be parsed: {e}"),
                        }
                    }
                    let continued = self.continue_pass.take().and_then(|id| self.passes.iter_mut().find(|p| p.id == id));
                    let mut dropped_choice: Option<String> = None;
                    let mut model_basis = None;
                    let mut hid_others: Option<&'static str> = None;
                    // The markers this capture locates against (Continue Pass: the pass's own, in
                    // its frame; a new pass has none: it is a fresh scan).
                    let mut marker_seed: Option<scancraft_markers::MarkerMap> = None;
                    self.hidden_for_capture = None;
                    self.locating_since = None;
                    self.locating_hint_said = false;
                    let (id, tracker, verb) = match continued {
                        Some(pass) => {
                            pass.layer.visible = true;
                            // An object the user accepted for the whole pass belongs to the points
                            // it was judged on: the frames about to come (table, clutter) were
                            // never seen. Merge isolates the object again unless it is accepted
                            // anew (a cleaned pass cannot be continued, so there is no surface
                            // choice to lose).
                            if pass.meta.object_set {
                                pass.meta.object_set = false;
                                pass.mask = isolation::cache_for(pass.meta.table_cut, false);
                                dropped_choice = Some(pass.name.clone());
                            }
                            self.capture_markers = pass.markers.iter().map(|m| project::PassMarker { matched: false, ..*m }).collect();
                            marker_seed = marker_map_ops::marker_seed(pass.markers.iter().map(|m| (m.centre, m.radius_mm)));
                            // The live mask keeps to what the pass's model was made on.
                            model_basis = pass.meta.model_basis();
                            (pass.id, pass.tracker.clone(), "Continuing")
                        }
                        None => {
                            self.capture_markers.clear();
                            let id = self.reserved_pass.take().unwrap_or_else(|| {
                                self.next_pass_id += 1;
                                self.next_pass_id - 1
                            });
                            self.next_pass_id = self.next_pass_id.max(id + 1);
                            let generation = self.generation();
                            let tracker = worker::new_tracker(&config);
                            let device = self.connection.as_ref().map(|c| c.info.clone());
                            let first = !self.passes.iter().any(|p| p.meta.alignment.is_placed());
                            // Global Marker step 2: the pass is in the chosen marker map's frame,
                            // so it shares the placement of every pass tracked against that map.
                            let marker_map = self.marker_map_for_capture(&scan_config);
                            let same_map = marker_map.as_ref().and_then(|m| self.placed_pass_on_map(&m.id));
                            let mut meta = PassMeta::new(scan_config.clone(), device, PassStart::Moved);
                            meta.marker_map = marker_map;
                            meta.alignment = if let Some(transform) = same_map {
                                meta.transform = transform;
                                AlignState::aligned(project::AlignMethod::MarkerMap, None)
                            } else if first {
                                AlignState::Reference
                            } else {
                                AlignState::Unaligned
                            };
                            // A pass in its own frame does not line up with the others until it
                            // is aligned: only it is shown while it is scanned. A Global Marker
                            // pass on a map other placed passes share is in the project frame:
                            // the placed passes, the merged model and the mesh stay, only passes
                            // not placed (in frames of their own) are hidden. A marker map
                            // capture keeps no pass.
                            let lines_up = same_map.is_some();
                            if !self.marker_maps.capturing() && self.hide_for_new_pass(lines_up) {
                                hid_others = Some(if lines_up { UNPLACED_HIDDEN_WHILE_SCANNING } else { HIDDEN_WHILE_SCANNING });
                            }
                            let name = if self.marker_maps.capturing() { "Marker map capture".to_string() } else {
                                crate::imports::unique_name(&format!("Pass {id}"), &self.passes.iter().map(|p| p.name.clone()).collect::<Vec<_>>())
                            };
                            self.passes.push(ScanPass {
                                id,
                                name,
                                layer: CloudLayer::new(PointCloud::new(), generation),
                                frames: 0,
                                tracker: tracker.clone(),
                                keyframes: Vec::new(),
                                meta,
                                tinted: None,
                                mask: isolation::new_cache(),
                                surface: None,
                                edit: None,
                                rgb_keyframes: Vec::new(),
                                markers: Vec::new(),
                            });
                            (id, tracker, "Capturing")
                        }
                    };
                    if let Some(name) = dropped_choice {
                        // A project change (it is saved with the pass): the close and quit
                        // questions must be able to ask about it.
                        let _ = self.generation();
                        self.show_toast(format!("{name}: the accepted object is taken back, because new frames are coming in. Accept it again, or isolate the object, after the scan."));
                    }
                    self.active_pass = Some(id);
                    self.begin_view_follow();
                    self.selection = Some(Node::Pass(id));
                    self.paused_flag = Arc::new(AtomicBool::new(false));
                    self.live_ai_status = None;
                    self.live_color_frame_index = None;
                    // The capture record of the pass: one session per capture.
                    // A marker map capture keeps no pass and no capture record (only the map).
                    let session = if self.marker_maps.capturing() { None } else { self.begin_capture_record(id, &scan_config, &config, &start, verb == "Continuing") };
                    self.active_segment = session.as_ref().map(|(_, seg)| *seg);
                    // The recording describes itself from the start (calibration, stream layout,
                    // offsets): after a crash it can still be decoded.
                    if let Some((capture, _)) = &session {
                        write_capture_files(capture.clone(), id, false);
                    }
                    self.capture_files_written = Some(Instant::now());
                    let (tx, urx) = mpsc::channel(4);
                    self.updates = Some(urx);
                    self.fps.clear();
                    let mut markers = self.marker_plan(id, &scan_config);
                    self.locate_by_markers = marker_seed.is_some() && matches!(scan_config.tracking, scancraft_driver::TrackingMode::Marker | scancraft_driver::TrackingMode::GlobalMarker);
                    markers.seed = marker_seed;
                    markers.locate = verb == "Continuing";
                    let worker = worker::scan_worker_in(rx, tx, config, scan_config, tracker, self.paused_flag.clone(), Arc::clone(&self.live_ai), session.clone(), model_basis, markers);
                    // The worker may still log the frame it had queued after the stop wrote the
                    // pass's capture files: write them once more when it ends, and let a save
                    // wait for it (`worker::ScanWorkers`). The event tells the app when a stream
                    // ended without a stop (a device error).
                    let workers = Arc::clone(&self.scan_workers);
                    let ended_tx = self.dev_tx.clone();
                    let segment = session.as_ref().map_or(0, |(_, seg)| *seg);
                    let capture_for_end = session.map(|(c, _)| c);
                    workers.begin(id);
                    // Freed on every way out of the worker, a panic included: a save waits for
                    // the registry entry and the app shows the capture until the event arrives.
                    let mut ended = worker::WorkerEnded::new(Arc::clone(&workers), id, segment, ended_tx);
                    self.rt.spawn(async move {
                        let reason = worker.await;
                        ended.set_reason(reason);
                        if let Some(capture) = capture_for_end {
                            // Off the runtime's threads like the other capture writes: the log of a
                            // long pass is a few MB.
                            let _ = tokio::task::spawn_blocking(move || write_capture_files_now(&capture, id, false)).await;
                        }
                        // `ended` drops here: the registry entry goes and the app is told.
                    });
                    let hidden = hid_others.unwrap_or("");
                    let mask_note = live_mask_off.filter(|_| self.live_ai.is_enabled()).map(|why| format!(" · live mask off for this pass · {why}")).unwrap_or_default();
                    let tone = if mask_note.is_empty() { Tone::Normal } else { Tone::Warning };
                    match &start.not_recorded {
                        _ if self.marker_maps.capturing() => self.say(Tone::Normal, "Capturing a marker map · move around the work area so every marker is seen from several sides"),
                        Some(why) => self.say(Tone::Warning, format!("{verb} pass {id} · raw streams not recorded: {why}{mask_note}{hidden}")),
                        None if start.target.is_some() => self.say(tone, format!("{verb} pass {id} · recording the raw stream{mask_note}{hidden}")),
                        None => self.say(tone, format!("{verb} pass {id}{mask_note}{hidden}")),
                    }
                }
                DeviceEvent::ScanFailed(e) => {
                    self.end_stream(|op| matches!(op, StreamOp::Capture | StreamOp::Continue(_)), "capture failed");
                    if self.capture == Capture::Starting {
                        self.capture = Capture::Idle;
                        self.capture_mode = None;
                        self.continue_pass = None;
                        self.reserved_pass = None;
                        self.marker_maps.end_capture();
                    }
                    self.say(Tone::Error, format!("Capture failed: {e}"));
                }
                DeviceEvent::ScanStopped => {
                    // The capture's own light source (a continued pass runs on its own), read
                    // before `finish_capture` forgets it.
                    let stopped_light = self.settings_light();
                    let map_capture = self.marker_maps.end_capture();
                    let stopped = self.active_pass;
                    // Still looking for its place: nothing of this capture was fused.
                    let unlocated = self.locating_since.take().is_some();
                    let (points, kept_empty) = self.finish_capture();
                    if map_capture.is_none() {
                        self.last_capture = stopped.filter(|id| self.passes.iter().any(|p| p.id == *id)).map(|id| LastCapture { pass: Some(id), map: None });
                    }
                    if let Some(slot) = map_capture {
                        self.store_captured_marker_map(&slot);
                    } else if unlocated {
                        let kept = if kept_empty { "; the empty pass is kept for its raw recording" } else { "" };
                        self.say(Tone::Warning, format!("Capture stopped before the scanner found its place · nothing was added{kept}"));
                    } else if kept_empty {
                        self.say(Tone::Warning, "Capture stopped · no points; the pass is kept for its raw recording (unplaced, not merged)");
                    } else {
                        self.say(Tone::Normal, format!("Capture stopped · {}", point_count(points)));
                    }
                    self.preview_after_stop(stopped_light);
                }
                DeviceEvent::ScanWorkerEnded { pass, segment, reason } => {
                    // Every worker ends after a stop (that is how a stop ends it); one that ends
                    // while its capture still runs means it did not end because the app stopped
                    // it. The scanner may still be streaming (the last frames can arrive after
                    // the worker left), so tell it to stop too: one client at a time, and a
                    // media session that only closed on the host side is a wedged scanner.
                    // A worker of an earlier session of the same pass (stopped, continued, its
                    // event still in the queue) is not the running one.
                    self.refresh_pending_final(Some(pass));
                    if self.active_pass == Some(pass) && self.active_segment == Some(segment) && matches!(self.capture, Capture::Running | Capture::Paused) {
                        let map_capture = self.marker_maps.end_capture();
                        let stopped = self.active_pass;
                        let (points, kept_empty) = self.finish_capture();
                        if map_capture.is_none() {
                            self.last_capture = stopped.filter(|id| self.passes.iter().any(|p| p.id == *id)).map(|id| LastCapture { pass: Some(id), map: None });
                        }
                        if let Some(slot) = map_capture {
                            // What was seen until the stream ended is still a marker map.
                            self.store_captured_marker_map(&slot);
                        }
                        self.param_sender.clear();
                        if let Some(conn) = &self.connection {
                            let device = conn.device.clone();
                            self.rt.spawn(async move {
                                // No ScanStopped: the capture is over, and a second one would
                                // end a capture that has started since.
                                let _ = device.lock().await.stop_scan().await;
                            });
                        }
                        let kept = if kept_empty { "no points; the pass is kept for its raw recording".to_string() } else { format!("{} kept", point_count(points)) };
                        let why = match reason {
                            WorkerEndReason::StreamEnded => "the scanner stopped sending frames",
                            WorkerEndReason::Failed => "the scan worker stopped",
                        };
                        self.say(Tone::Error, format!("Capture ended: {why} ({kept})"));
                    }
                }
                DeviceEvent::Paused(paused) => {
                    if matches!(self.capture, Capture::Running | Capture::Paused) {
                        self.capture = if paused { Capture::Paused } else { Capture::Running };
                        self.paused_flag.store(paused, Ordering::Relaxed);
                        self.say(Tone::Normal, if paused { "Capture paused" } else { "Capture resumed" });
                    }
                }
                DeviceEvent::ParameterFailed(e) => self.say(Tone::Warning, format!("The scanner rejected a setting: {e}")),
                DeviceEvent::Disconnected => {}
                DeviceEvent::Wifi(event) => self.on_wifi_event(event),
            }
        }
    }

    /// The running capture's marker tracker map (pass frame), merged into the markers its pass had
    /// when the capture started (see [`project::PassMarker::merged`]).
    /// Continue Pass: says when the capture found its place, and what to do when
    /// it takes long (nothing is fused meanwhile).
    fn locating_progress(&mut self, locating: bool, state: scancraft_slam::TrackingState) {
        let name = self.active_pass.map(|id| self.pass_name(id)).unwrap_or_default();
        if locating {
            let since = *self.locating_since.get_or_insert_with(Instant::now);
            if !self.locating_hint_said && since.elapsed() >= LOCATING_HINT_AFTER {
                self.locating_hint_said = true;
                let aim = if self.locate_by_markers {
                    "the markers scanned before"
                } else {
                    "the area scanned before"
                };
                self.say(Tone::Warning, format!("{name} has not found its place yet: aim at {aim}. Nothing is added until it does. If the object was moved, stop and start a new pass."));
            }
            return;
        }
        if self.locating_since.take().is_some() && matches!(state, scancraft_slam::TrackingState::Tracking | scancraft_slam::TrackingState::Slow) {
            self.say(Tone::Success, format!("{name} found its place again; capturing on the scanned part"));
        }
    }

    fn apply_capture_marker_map(&mut self, map: &[([f32; 3], bool)]) {
        if map.is_empty() {
            return;
        }
        if let Some(pass) = self.active_pass.and_then(|id| self.passes.iter_mut().find(|p| p.id == id)) {
            pass.markers = project::PassMarker::merged(&self.capture_markers, map);
        }
    }

    pub fn poll_updates(&mut self, ctx: &egui::Context) {
        self.watch_recording();
        let Some(rx) = self.updates.as_mut() else { return };
        let mut updates = Vec::new();
        let ended = loop {
            match rx.try_recv() {
                Ok(u) => updates.push(u),
                Err(mpsc::error::TryRecvError::Empty) => break false,
                Err(mpsc::error::TryRecvError::Disconnected) => break true,
            }
        };
        if ended && self.previewing && self.capture == Capture::Idle {
            // The preview worker left although nobody stopped the preview: its frame channel
            // closed (the driver gave up on a stream with no packet for 30 s, or the stream task
            // failed). A capture has `ScanWorkerEnded` for this; the preview is handled here.
            self.preview_ended();
            return;
        }
        for u in updates {
            self.fps.tick();
            self.distance_mm = u.distance_mm;
            if let Some(img) = u.ir_image {
                match &mut self.ir_texture {
                    Some(t) => t.set(img, TextureOptions::LINEAR),
                    None => self.ir_texture = Some(ctx.load_texture("ir_preview", img, TextureOptions::LINEAR)),
                }
            }
            if let Some(img) = u.depth_image {
                match &mut self.depth_texture {
                    Some(t) => t.set(img, TextureOptions::LINEAR),
                    None => self.depth_texture = Some(ctx.load_texture("depth_preview", img, TextureOptions::LINEAR)),
                }
            }
            if let Some(img) = u.color_image {
                match &mut self.color_texture {
                    Some(t) => t.set(img, TextureOptions::LINEAR),
                    None => self.color_texture = Some(ctx.load_texture("color_preview", img, TextureOptions::LINEAR)),
                }
            }
            if let Some(img) = u.ai_mask_overlay {
                let [w, h] = img.size;
                let t0 = Instant::now();
                match &mut self.ai_mask_texture {
                    Some(t) => t.set(img, TextureOptions::LINEAR),
                    None => self.ai_mask_texture = Some(ctx.load_texture("ai_mask_preview", img, TextureOptions::LINEAR)),
                }
                log::debug!("live_ai texture_upload={:.2}ms size={}x{}", t0.elapsed().as_secs_f32() * 1000.0, w, h);
            }
            if u.ai_status.is_some() {
                self.live_ai_status = u.ai_status;
            }
            if u.color_frame_index.is_some() {
                self.live_color_frame_index = u.color_frame_index;
            }
            if !u.rgb_keyframes.is_empty() {
                if let Some(pass) = self.active_pass.and_then(|id| self.passes.iter_mut().find(|p| p.id == id)) {
                    pass.rgb_keyframes.extend(u.rgb_keyframes);
                }
            }
            if let Some(t) = &u.tracking {
                if t.relocalized && !t.locating {
                    self.relocated_at = Some(Instant::now());
                }
                self.locating_progress(t.locating, t.state);
            }
            if u.tracking.is_some() {
                self.tracking = u.tracking;
            }
            if u.rates.is_some() {
                self.rates = u.rates;
            }
            if let Some(o) = u.overlay {
                self.apply_capture_marker_map(&o.map);
                self.overlay = Some(o);
            }
            if !u.keyframes.is_empty() {
                if let Some(pass) = self.active_pass.and_then(|id| self.passes.iter_mut().find(|p| p.id == id)) {
                    pass.keyframes.extend(u.keyframes);
                }
            }
            if let Some(basis) = u.track_basis {
                if let Some(pass) = self.active_pass.and_then(|id| self.passes.iter_mut().find(|p| p.id == id)) {
                    if pass.meta.track_basis != Some(basis) {
                        pass.meta.track_basis = Some(basis);
                        // Saved with the pass: a project change.
                        let _ = self.generation();
                    }
                }
            }
            // Whatever the tracker fused belongs in the pass, even if it arrives just after a
            // pause; the worker stops registering while paused.
            if !matches!(self.capture, Capture::Running | Capture::Paused) || u.new_points.is_empty() {
                continue;
            }
            let total: usize = self.passes.iter().map(|p| p.layer.len()).sum();
            if total + u.new_points.len() > self.settings.point_budget {
                if !self.budget_reached {
                    self.budget_reached = true;
                    self.say(Tone::Warning, format!("Point budget of {} reached; new points are not kept", thousands(self.settings.point_budget)));
                }
                continue;
            }
            if let Some(pass) = self.active_pass.and_then(|id| self.passes.iter_mut().find(|p| p.id == id)) {
                pass.frames += 1;
                pass.layer.append(project::place(u.new_points, &pass.meta.transform));
            }
            // Frame the first points, and again whenever the scan has grown well past the view
            // (robustly, eased, never once the user has moved the view: `app_view.rs`).
            self.auto_frame(Instant::now());
        }
    }

    // ------------------------------------------------------------------ geometry

    pub fn total_points(&self) -> usize {
        self.passes.iter().map(|p| p.layer.len()).sum()
    }

    /// The passes meshing and export work on: the visible ones, or all when none is visible
    /// (a result hides the passes it was made from). Cleaning uses `clean_targets` instead.
    pub fn input_passes(&self) -> impl Iterator<Item = &ScanPass> {
        let any_visible = self.passes.iter().any(|p| p.layer.visible);
        self.passes.iter().filter(move |p| p.layer.visible || !any_visible)
    }

    /// The visible passes (all when none is visible) put together: what meshing and point export
    /// take when the merged model is not shown.
    pub fn merged_passes(&self) -> PointCloud {
        let mut points = Vec::with_capacity(self.input_passes().map(|p| p.layer.len()).sum());
        for p in self.input_passes() {
            points.extend_from_slice(&p.layer.cloud.points);
        }
        PointCloud::from_points(points)
    }

    /// Whether meshing and export take the merged model: it is shown, or nothing is shown and
    /// it exists.
    fn working_is_merged(&self) -> bool {
        self.merged.as_ref().is_some_and(|m| m.layer.visible || !self.passes.iter().any(|p| p.layer.visible))
    }

    /// The cloud meshing and point export work on: the merged model when it is shown, else the
    /// visible passes (each as cleaned).
    pub fn working_cloud(&self) -> PointCloud {
        match &self.merged {
            Some(m) if self.working_is_merged() => (*m.layer.cloud).clone(),
            _ => self.merged_passes(),
        }
    }

    pub fn working_len(&self) -> usize {
        match &self.merged {
            Some(m) if self.working_is_merged() => m.layer.len(),
            _ => self.input_passes().map(|p| p.layer.len()).sum(),
        }
    }

    /// What [`working_cloud`](Self::working_cloud) is, for labels.
    pub fn working_source(&self) -> &'static str {
        if self.working_is_merged() { "Merged model" } else { "Scan passes" }
    }

    /// What the Clean tools work on, each on its own: every shown pass, and the merged model
    /// when it is shown. Hidden ones are left alone.
    pub fn clean_targets(&self) -> Vec<CleanTarget> {
        let mut targets: Vec<CleanTarget> = self.passes.iter().filter(|p| p.layer.visible && p.layer.len() > 0).map(|p| CleanTarget::Pass(p.id)).collect();
        if self.merged.as_ref().is_some_and(|m| m.layer.visible && m.layer.len() > 0) {
            targets.push(CleanTarget::Merged);
        }
        targets
    }

    /// Points the Clean tools would work on.
    pub fn clean_len(&self) -> usize {
        self.clean_targets().iter().map(|t| self.target_cloud(*t).map_or(0, |c| c.len())).sum()
    }

    /// A clean target's points as shown (project frame), shared.
    pub fn target_cloud_arc(&self, target: CleanTarget) -> Option<Arc<PointCloud>> {
        match target {
            CleanTarget::Pass(id) => self.passes.iter().find(|p| p.id == id).map(|p| Arc::clone(&p.layer.cloud)),
            CleanTarget::Merged => self.merged.as_ref().map(|m| Arc::clone(&m.layer.cloud)),
        }
    }

    /// A clean target's points as shown (project frame).
    pub fn target_cloud(&self, target: CleanTarget) -> Option<&PointCloud> {
        match target {
            CleanTarget::Pass(id) => self.passes.iter().find(|p| p.id == id).map(|p| &*p.layer.cloud),
            CleanTarget::Merged => self.merged.as_ref().map(|m| &*m.layer.cloud),
        }
    }

    pub fn target_name(&self, target: CleanTarget) -> String {
        match target {
            CleanTarget::Pass(id) => self.pass_name(id),
            CleanTarget::Merged => "Merged model".to_string(),
        }
    }

    /// The Clean tools' targets for labels: "Pass 1, Pass 2", or how many.
    pub fn clean_targets_label(&self) -> String {
        let targets = self.clean_targets();
        match targets.len() {
            0 => "Nothing shown".to_string(),
            1..=3 => targets.iter().map(|t| self.target_name(*t)).collect::<Vec<_>>().join(", "),
            n => format!("{n} passes"),
        }
    }

    pub fn data_bbox(&self) -> Option<BoundingBox> {
        let mut boxes: Vec<BoundingBox> = self.passes.iter().filter(|p| p.layer.visible && p.layer.len() > 0).map(|p| p.layer.cloud.bbox).collect();
        if let Some(m) = self.merged.as_ref().filter(|m| m.layer.visible && m.layer.len() > 0) {
            boxes.push(m.layer.cloud.bbox);
        }
        if let Some(m) = self.mesh.as_ref().filter(|m| m.visible) {
            boxes.push(m.mesh.bbox);
        }
        union_bbox(boxes.iter())
    }

    pub fn has_geometry(&self) -> bool {
        self.total_points() > 0 || self.merged.is_some() || self.mesh.is_some()
    }

    /// The project as it is now, for the undo history. Cheap: layers are shared, not copied.
    pub(crate) fn snapshot(&self, label: &str) -> Snapshot {
        Snapshot {
            camera: Some(self.camera.clone()),
            merged: self.merged.clone(),
            mesh: self.mesh.clone(),
            passes: self
                .passes
                .iter()
                .map(|p| PassSnapshot {
                    id: p.id,
                    name: p.name.clone(),
                    layer: p.layer.clone(),
                    frames: p.frames,
                    tracker: p.tracker.clone(),
                    // The tracker's full stored-frame list, when it is free: a pose-led pass also
                    // stores fused frames that are not keyframes, and undo has to restore their
                    // discarded state too. Busy (the worker holds it): the copy the app has.
                    keyframes: p.tracker.try_lock().map(|t| KeyframeInfo::list(&t)).unwrap_or_else(|_| p.keyframes.clone()),
                    meta: p.meta.clone(),
                    mask: p.mask.clone(),
                    surface: p.surface.clone(),
                    edit: p.edit.clone(),
                    rgb_keyframes: p.rgb_keyframes.clone(),
                    markers: p.markers.clone(),
                })
                .collect(),
            solid_keep: self.solid_keep.clone(),
            label: label.to_string(),
            at: std::time::SystemTime::now(),
            #[cfg(test)]
            summary_for_test: String::new(),
        }
    }

    /// Records the state before an action in the undo history, then drops the oldest steps if
    /// the history holds too much memory of its own.
    fn record(&mut self, snapshot: Snapshot) {
        self.history.push(snapshot);
        let live = self.snapshot("").blocks();
        self.history.trim(&live);
    }

    /// Records the project as it is now as the state before `label` (a step done right after
    /// another one, such as Plane Cut's isolation).
    pub(crate) fn record_step(&mut self, label: &str) {
        self.record(self.snapshot(label));
    }

    /// Closes the Plane Cut card if it is open: its plane and counts were made for the points as
    /// they were.
    pub(crate) fn close_plane_cut(&mut self) {
        if self.plane_cut.take().is_some() && self.tool == Some(Tool::PlaneCut) {
            self.tool = None;
        }
    }

    /// Puts a snapshot's project back. Its layers come back as they were (same points, same GPU
    /// copy); only what is shown or hidden stays as it is now.
    fn restore(&mut self, s: Snapshot) {
        // Any move through the history (Undo of a toast, Ctrl+Z, the timeline) outdates a toast:
        // its message and its choice (Choose Object, metres → mm) describe the state left.
        self.dismiss_toast();
        self.clear_previews();
        self.picking = None;
        self.object_picking = None;
        if self.ai_picking.take().is_some() {
            self.ai_engine.clear_vision_caches();
        }
        self.datum_picking = None;
        self.scale_picking = None;
        self.plane_cut = None;
        self.solid_picking = None;
        self.solid_offsets = None;
        // The kept-open places belong to the restored state (an orientation step moves them
        // with the frame).
        self.solid_keep = s.solid_keep;
        if matches!(self.tool, Some(Tool::IsolateObject | Tool::AiSegment | Tool::Datums | Tool::Scale(_) | Tool::PlaneCut)) {
            self.tool = None;
        }
        let merged_visible = self.merged.as_ref().is_none_or(|m| m.layer.visible);
        self.merged = s.merged.map(|mut m| {
            m.layer.visible = merged_visible;
            m
        });
        let mesh_appears = self.mesh.is_none() && s.mesh.is_some();
        let mesh_visible = self.mesh.as_ref().is_none_or(|m| m.visible);
        self.mesh = s.mesh.map(|mut m| {
            m.visible = mesh_visible;
            m
        });
        let visible: HashMap<u32, bool> = self.passes.iter().map(|p| (p.id, p.layer.visible)).collect();
        // Trackers whose discard flags differ from the restored ones are brought back in line.
        let mut resync = Vec::new();
        self.passes = s
            .passes
            .into_iter()
            .map(|p| {
                let mut layer = p.layer;
                layer.visible = visible.get(&p.id).copied().unwrap_or(true);
                let flags: Vec<(u64, bool)> = p.keyframes.iter().map(|k| (k.id, k.discarded)).collect();
                let differs = p
                    .tracker
                    .try_lock()
                    .map(|t| t.keyframes().iter().any(|k| flags.iter().any(|(id, d)| *id == k.id && *d != k.discarded)))
                    .unwrap_or(true);
                if differs {
                    resync.push((p.id, p.tracker.clone(), flags));
                }
                ScanPass { id: p.id, name: p.name, layer, frames: p.frames, tracker: p.tracker, keyframes: p.keyframes, meta: p.meta, tinted: None, mask: p.mask, surface: p.surface, edit: p.edit, rgb_keyframes: p.rgb_keyframes, markers: p.markers }
            })
            .collect();
        // A mesh coming back (Redo) hides again what the undo had to show for want of anything else.
        if mesh_appears {
            let (merged, passes) = std::mem::take(&mut self.revealed_by_undo);
            if merged {
                if let Some(m) = &mut self.merged {
                    m.layer.visible = false;
                }
            }
            for p in self.passes.iter_mut().filter(|p| passes.contains(&p.id)) {
                p.layer.visible = false;
            }
        }
        // The project changed (for unsaved-changes tracking), though no layer is new.
        let _ = self.generation();
        match self.selection {
            Some(Node::Pass(id)) | Some(Node::Frame(id, _)) if !self.passes.iter().any(|p| p.id == id) => self.selection = None,
            Some(Node::Merged) if self.merged.is_none() => self.selection = None,
            Some(Node::Mesh) if self.mesh.is_none() => self.selection = None,
            _ => {}
        }
        self.highlight = None;
        self.show_something();
        // Several passes may need their frames restored: one job, one pass after the other.
        if !resync.is_empty() {
            self.spawn_frames_job(resync);
        }
    }

    /// After a restore: when nothing is shown any more (undoing a mesh hid the merged model and
    /// the passes when the mesh appeared), the merged model comes back, or the passes without one.
    fn show_something(&mut self) {
        self.reveal_something(true);
    }

    /// A new pass is starting: hides what would not line up with it, so the live pass is not
    /// seen over clouds in other frames. In its own frame (`in_project_frame` false) that is every
    /// shown pass, the merged model and the mesh; a pass that starts in the project frame (Same
    /// Position on the placed passes, Global Marker on a shared map) hides only the passes not
    /// placed. Remembers what it hid in case the capture keeps no points. Shown / hidden is no
    /// history step, so this is none either. Returns whether anything was hidden.
    fn hide_for_new_pass(&mut self, in_project_frame: bool) -> bool {
        let mut hidden = HiddenForCapture::default();
        if !in_project_frame {
            if let Some(m) = self.merged.as_mut().filter(|m| m.layer.visible) {
                m.layer.visible = false;
                hidden.merged = true;
            }
            if let Some(m) = self.mesh.as_mut().filter(|m| m.visible) {
                m.visible = false;
                hidden.mesh = true;
            }
        }
        for p in self.passes.iter_mut().filter(|p| p.layer.visible && !(in_project_frame && p.meta.alignment.is_placed())) {
            p.layer.visible = false;
            hidden.passes.push(p.id);
        }
        let any = hidden.merged || hidden.mesh || !hidden.passes.is_empty();
        if any {
            self.hidden_for_capture = Some(hidden);
        }
        any
    }

    /// When nothing is visible any more — a step dropped the mesh or the merged model that was
    /// the only thing shown, or a pass was deleted — the merged model comes back (if it remains),
    /// or else the passes. `remember_for_undo`: what was revealed this way (an undo), to hide it
    /// again when a later redo brings the mesh back; a plain step reveals without remembering.
    pub(crate) fn reveal_something(&mut self, remember_for_undo: bool) {
        let shown = self.mesh.as_ref().is_some_and(|m| m.visible) || self.merged.as_ref().is_some_and(|m| m.layer.visible) || self.passes.iter().any(|p| p.layer.visible && p.layer.len() > 0);
        // What an earlier reveal showed is hidden again only when a redo brings the mesh back;
        // from then on this call's answer (or nothing) stands.
        self.revealed_by_undo = (false, Vec::new());
        if shown {
            return;
        }
        if let Some(m) = &mut self.merged {
            m.layer.visible = true;
            self.revealed_by_undo.0 = remember_for_undo;
        } else {
            for p in &mut self.passes {
                p.layer.visible = true;
                if remember_for_undo {
                    self.revealed_by_undo.1.push(p.id);
                }
            }
        }
    }

    /// Re-applies discard flags to the trackers of restored passes and takes their rebuilt
    /// models (one job for all of them, so a jump over several steps never collides with a job
    /// still running).
    fn spawn_frames_job(&mut self, passes: Vec<(u32, SharedTracker, Vec<(u64, bool)>)>) {
        if self.busy.is_some() {
            return;
        }
        self.busy = Some("Restoring frames".to_string());
        let tx = self.job_tx.clone();
        self.rt.spawn_blocking(move || {
            // All rebuilt first, then reported: the first result ends the busy state.
            let results: Vec<JobResult> = passes
                .into_iter()
                .map(|(pass, tracker, flags)| match tracker.lock() {
                    Ok(mut t) => {
                        t.set_discarded_many(&flags);
                        JobResult::Rebuilt { pass, points: t.fused_points(), keyframes: KeyframeInfo::list(&t), message: "Restored the frames".into() }
                    }
                    Err(_) => JobResult::Failed("The pass's tracker is unavailable".into()),
                })
                .collect();
            for result in results {
                let _ = tx.blocking_send(result);
            }
        });
    }

    pub fn can_edit(&self) -> bool {
        self.capture == Capture::Idle && self.busy.is_none()
    }

    /// Why editing the project is blocked right now (for a disabled button's tooltip).
    pub fn edit_blocked(&self) -> Option<&'static str> {
        if self.busy.is_some() {
            Some("Another operation is running")
        } else if self.capture != Capture::Idle {
            Some("Stop the capture first")
        } else {
            None
        }
    }

    /// Frames can be discarded while idle or paused (the worker is not registering then).
    pub fn can_edit_frames(&self) -> bool {
        matches!(self.capture, Capture::Idle | Capture::Paused) && self.busy.is_none()
    }

    /// Run `op` on a pass's tracker off the UI thread, then take its rebuilt model.
    fn spawn_tracker_job(&mut self, label: &str, pass: u32, tracker: SharedTracker, op: impl FnOnce(&mut scancraft_slam::Tracker) -> String + Send + 'static) {
        if self.busy.is_some() {
            return;
        }
        self.busy = Some(label.to_string());
        self.say(Tone::Normal, format!("{label}…"));
        let tx = self.job_tx.clone();
        self.rt.spawn_blocking(move || {
            let result = match tracker.lock() {
                Ok(mut t) => {
                    let message = op(&mut t);
                    JobResult::Rebuilt { pass, points: t.fused_points(), keyframes: KeyframeInfo::list(&t), message }
                }
                Err(_) => JobResult::Failed("The pass's tracker is unavailable".into()),
            };
            let _ = tx.blocking_send(result);
        });
    }

    /// An object accepted for the whole pass belongs to the frames it was judged on: when the
    /// user discards or restores frames the pass's surfaces change, and Merge would take the
    /// new ones whole without anyone having looked at them. Takes the choice back (call after the
    /// undo snapshot, so Undo brings it back with the old frames) and says so.
    fn take_back_whole_pass_object(&mut self, pass: u32) {
        let Some(p) = self.passes.iter_mut().find(|p| p.id == pass && p.meta.object_set && p.edit.is_none()) else { return };
        p.meta.object_set = false;
        p.mask = isolation::cache_for(p.meta.table_cut, false);
        let name = p.name.clone();
        // A saved flag changed: the close and quit questions must ask.
        let _ = self.generation();
        self.show_toast(format!("{name}: the accepted object is taken back, because the frames changed. Accept it again, or isolate the object."));
    }

    /// Discard (or restore) one keyframe of a pass and rebuild the pass from the kept ones.
    pub fn set_frame_discarded(&mut self, pass: u32, frame: u64, discarded: bool) {
        if !self.can_edit_frames() {
            return;
        }
        if self.passes.iter().any(|p| p.id == pass && p.is_cleaned()) {
            self.say(Tone::Warning, "This pass is cleaned: reset its cleaning before discarding or restoring frames");
            return;
        }
        let Some(tracker) = self.passes.iter().find(|p| p.id == pass).map(|p| p.tracker.clone()) else { return };
        let verb = if discarded { "Discarded" } else { "Restored" };
        self.record(self.snapshot(&format!("{} Frame {frame}", if discarded { "Discard" } else { "Restore" })));
        self.take_back_whole_pass_object(pass);
        self.spawn_tracker_job(if discarded { "Discarding frame" } else { "Restoring frame" }, pass, tracker, move |t| {
            if t.set_discarded(frame, discarded) {
                format!("{verb} frame {frame}")
            } else {
                format!("Frame {frame} is no longer stored")
            }
        });
    }

    /// Discard a keyframe and every later one (the scan drifted from there on).
    pub fn discard_frames_from(&mut self, pass: u32, frame: u64) {
        if !self.can_edit_frames() {
            return;
        }
        let Some(p) = self.passes.iter().find(|p| p.id == pass) else { return };
        if p.is_cleaned() {
            self.say(Tone::Warning, "This pass is cleaned: reset its cleaning before discarding frames");
            return;
        }
        let tracker = p.tracker.clone();
        self.record(self.snapshot(&format!("Discard Frames from {frame}")));
        self.take_back_whole_pass_object(pass);
        self.spawn_tracker_job("Discarding frames", pass, tracker, move |t| {
            // Counted on the tracker: a pose-led pass also stores the fused frames that are not
            // keyframes, and this discards them too.
            let n = t.keyframes().iter().filter(|k| k.id >= frame && !k.discarded).count();
            t.discard_from(frame);
            format!("Discarded {n} frame{} from frame {frame} on", if n == 1 { "" } else { "s" })
        });
    }

    /// Keep the selected keyframe's overlay in step with the selection.
    pub fn update_highlight(&mut self, kept: [u8; 3], discarded: [u8; 3]) {
        let Some(Node::Frame(pass, frame)) = self.selection else {
            self.highlight = None;
            return;
        };
        let Some(p) = self.passes.iter().find(|p| p.id == pass) else { return };
        let is_discarded = p.keyframes.iter().any(|k| k.id == frame && k.discarded);
        if self.highlight.as_ref().is_some_and(|h| h.pass == pass && h.frame == frame && h.discarded == is_discarded) {
            return;
        }
        // A discarded frame is shown in its own colour: where it landed, though no longer used.
        let colour = if is_discarded { discarded } else { kept };
        // While the worker holds the tracker, try again next frame.
        let Ok(tracker) = p.tracker.try_lock() else { return };
        let Some(kf) = tracker.keyframes().iter().find(|k| k.id == frame) else {
            drop(tracker);
            self.highlight = None;
            return;
        };
        let colour = scancraft_core::ColorRgba::new(colour[0], colour[1], colour[2], 255);
        let points: Vec<_> = project::place(kf.world_points(), &p.meta.transform).into_iter().map(|p| p.with_color(colour)).collect();
        drop(tracker);
        let g = self.preview_generation();
        self.highlight = Some(Highlight { pass, frame, discarded: is_discarded, layer: CloudLayer::new(PointCloud::from_points(points), g) });
    }

    pub fn undo(&mut self) {
        self.jump_history(-1);
    }

    pub fn redo(&mut self) {
        self.jump_history(1);
    }

    /// Memory the undo history holds on its own (geometry the live project no longer uses).
    pub fn history_memory(&self) -> usize {
        self.history.held_bytes(&self.snapshot("").blocks())
    }

    /// Moves to the state after `done` actions of the timeline (0 = before the first one kept).
    /// The view goes back to the one stored with that state, so a jump does not lose the angle
    /// the work was done at. A step without a stored view (an older snapshot) falls back to
    /// framing what is visible, since it can sit at a very different place in the project.
    pub fn jump_to_step(&mut self, done: usize) {
        let before = self.history.done_count();
        let delta = done as isize - before as isize;
        if delta == 0 {
            return;
        }
        let camera = self.history.camera_at(done);
        self.jump_history(delta);
        if self.history.done_count() != before {
            match camera {
                Some(camera) => self.camera = camera,
                None => self.fit_view(),
            }
        }
    }

    /// Undoes (negative) or redoes (positive) `steps` actions in one go.
    fn jump_history(&mut self, steps: isize) {
        if steps == 0 || !self.can_edit() {
            return;
        }
        let steps_list = self.history.timeline();
        let done = self.history.done_count();
        let current = self.snapshot("");
        let Some(target) = self.history.jump(current, steps) else { return };
        self.restore(target);
        let message = if steps < 0 {
            let undone: Vec<&str> = steps_list[(done as isize + steps) as usize..done].iter().rev().map(|s| s.label.as_str()).collect();
            if undone.len() == 1 { format!("Undid {}", undone[0]) } else { format!("Undid {} steps (back to before {})", undone.len(), undone.last().copied().unwrap_or_default()) }
        } else {
            let redone: Vec<&str> = steps_list[done..done + steps as usize].iter().map(|s| s.label.as_str()).collect();
            if redone.len() == 1 { format!("Redid {}", redone[0]) } else { format!("Redid {} steps (up to {})", redone.len(), redone.last().copied().unwrap_or_default()) }
        };
        self.say(Tone::Normal, message);
    }

    pub fn begin_pass_rename(&mut self, id: u32) {
        if self.can_edit() && self.passes.iter().any(|p| p.id == id) {
            self.pass_rename = Some((id, self.pass_name(id), true));
        }
    }

    pub fn rename_blocked(&self, id: u32, name: &str) -> Option<&'static str> {
        let name = name.trim();
        if name.is_empty() {
            return Some("Enter a pass name");
        }
        if self.passes.iter().any(|p| p.id != id && p.name.trim().to_lowercase() == name.to_lowercase()) {
            return Some("Another pass already has this name");
        }
        self.edit_blocked()
    }

    pub fn rename_pass(&mut self, id: u32, name: &str) {
        let name = name.trim();
        if self.rename_blocked(id, name).is_some() {
            return;
        }
        let Some(i) = self.passes.iter().position(|p| p.id == id && p.name != name) else { return };
        self.record_step("Rename Pass");
        self.passes[i].name = name.to_owned();
    }

    pub fn delete_pass(&mut self, id: u32) {
        if !self.can_edit() {
            return;
        }
        let name = self.passes.iter().find(|p| p.id == id).map(|p| p.name.clone()).unwrap_or_default();
        self.record(self.snapshot(&format!("Delete {name}")));
        let was_reference = self.passes.iter().any(|p| p.id == id && p.meta.alignment == AlignState::Reference);
        self.passes.retain(|p| p.id != id);
        if self.align_preview.as_ref().is_some_and(|a| a.pass == id) {
            self.align_preview = None;
        }
        // A proposal for several passes is no longer complete.
        self.poses_preview = None;
        if was_reference {
            // The first aligned pass (else the first pass) takes over the project frame.
            let next = self.passes.iter().find(|p| p.meta.alignment.is_placed()).or(self.passes.first()).map(|p| p.id);
            if let Some(next) = next {
                if self.passes.iter().any(|p| p.id == next && p.meta.alignment.is_placed()) {
                    self.rebase_project(next);
                } else if let Some(p) = self.passes.iter_mut().find(|p| p.id == next) {
                    p.meta.alignment = AlignState::Reference;
                }
            }
        }
        if self.selection == Some(Node::Pass(id)) {
            self.selection = None;
        }
        self.say(Tone::Normal, format!("Deleted {name}"));
        // The deleted pass may have been the only layer shown.
        self.reveal_something(false);
    }

    pub fn discard_mesh(&mut self) {
        if !self.can_edit() || self.mesh.is_none() {
            return;
        }
        self.record(self.snapshot("Delete Mesh"));
        self.mesh = None;
        self.solid_offsets = None;
        if self.selection == Some(Node::Mesh) {
            self.selection = None;
        }
        self.say(Tone::Normal, "Deleted the mesh");
        // The mesh may have been the only layer shown (it hides the passes when it appears).
        self.reveal_something(false);
    }

    pub fn clear_session(&mut self) {
        if !self.can_edit() || !self.has_geometry() {
            return;
        }
        self.record(self.snapshot("Clear Session"));
        self.passes.clear();
        self.pending_final.clear();
        self.last_capture = None;
        self.clear_previews();
        self.picking = None;
        self.object_picking = None;
        self.merged = None;
        self.mesh = None;
        self.solid_offsets = None;
        self.solid_picking = None;
        self.solid_keep.clear();
        self.selection = None;
        self.framed_radius = 0.0;
        self.say(Tone::Normal, "Cleared all scan data");
    }

    /// Why a tool cannot run now, or `None` when it can.
    pub fn tool_blocked(&self, tool: Tool) -> Option<&'static str> {
        if self.busy.is_some() {
            return Some("Another operation is running");
        }
        match tool {
            Tool::ConnectIp => {
                if self.connection.is_some() {
                    Some("Disconnect the current scanner first")
                } else if self.connecting {
                    Some("Connecting…")
                } else {
                    None
                }
            }
            _ if self.capture != Capture::Idle => Some("Stop the capture first"),
            Tool::Strays => self.strays_blocked(),
            Tool::PlaneCut | Tool::Outliers | Tool::Downsample | Tool::Crop => {
                if !self.has_geometry() {
                    Some("No points to work on: scan or import first")
                } else if self.clean_len() == 0 {
                    Some("Nothing shown: show the passes to clean")
                } else {
                    None
                }
            }
            Tool::Reconstruct | Tool::MakeSolid => (self.working_len() == 0).then_some("No points to work on: scan first"),
            Tool::IsolateObject => {
                if let Some(why) = self.isolate_blocked() {
                    Some(why)
                } else if self.object_picking.as_ref().is_some_and(|o| !o.current()) {
                    Some("Finding the object…")
                } else {
                    None
                }
            }
            Tool::AiSegment => self.ai_segment_blocked(),
            Tool::Smooth | Tool::Decimate => self.mesh.is_none().then_some("Reconstruct a surface first"),
            Tool::FillHoles => match &self.mesh {
                None => Some("Reconstruct a surface first"),
                Some(m) if m.analysis.open_edges == 0 => Some("The mesh has no holes"),
                Some(_) => None,
            },
            Tool::PointPairs(id) => self.pairs_blocked(id),
            Tool::Datums => self.datums_blocked(),
            Tool::Scale(id) => self.scale_blocked(Some(id)),
            Tool::SaveProject => (!self.has_geometry()).then_some("Nothing to save yet"),
            Tool::Export(f) => {
                if f.needs_mesh() {
                    self.mesh.is_none().then_some("Reconstruct a surface first")
                } else {
                    (self.working_len() == 0).then_some("No points to export")
                }
            }
        }
    }

    pub fn open_tool(&mut self, tool: Tool) {
        if let Tool::Export(format) = tool {
            // A ribbon button or menu entry is a choice of its own.
            self.settings.export_format_chosen = true;
            self.set_export_format(format);
        }
        if tool == Tool::Crop {
            if let Some(b) = self.data_bbox() {
                self.settings.crop_min = b.min.to_array();
                self.settings.crop_max = b.max.to_array();
            }
        }
        if let Tool::PointPairs(id) = tool {
            if !self.start_picking(id) {
                return;
            }
        }
        if tool == Tool::IsolateObject && !self.start_object_picking() {
            return;
        }
        if tool == Tool::PlaneCut && !self.start_plane_cut() {
            return;
        }
        if tool == Tool::AiSegment && !self.start_ai_picking() {
            return;
        }
        if tool == Tool::Datums && !self.start_datum_picking() {
            return;
        }
        if let Tool::Scale(id) = tool {
            if !self.start_scale_picking(id) {
                return;
            }
        }
        if tool == Tool::MakeSolid {
            self.start_solid_picking();
        }
        if tool != Tool::IsolateObject && !tool.is_file() {
            self.object_picking = None;
        }
        if tool != Tool::AiSegment && !tool.is_file() {
            if self.ai_picking.take().is_some() {
                self.ai_engine.clear_vision_caches();
            }
        }
        if tool != Tool::Datums && !tool.is_file() {
            self.datum_picking = None;
        }
        if tool != Tool::PlaneCut && !tool.is_file() {
            self.plane_cut = None;
        }
        if !matches!(tool, Tool::Scale(_)) && !tool.is_file() {
            self.scale_picking = None;
        }
        if tool != Tool::MakeSolid && !tool.is_file() {
            self.solid_picking = None;
        }
        if tool == Tool::SaveProject {
            if let Some(path) = &self.project.path {
                self.settings.project_path = path.display().to_string();
            }
        }
        self.tool = Some(tool);
        if !tool.is_file() {
            self.stage = tool.stage();
        }
    }

    /// Closes the open tool's card and whatever it was showing.
    pub fn close_tool(&mut self) {
        // Cancelling Save Project also cancels the close it was opened for.
        if self.tool == Some(Tool::SaveProject) {
            self.pending_close = false;
        }
        self.tool = None;
        self.picking = None;
        self.object_picking = None;
        if self.ai_picking.take().is_some() {
            self.ai_engine.clear_vision_caches();
        }
        self.datum_picking = None;
        self.scale_picking = None;
        self.plane_cut = None;
    }

    pub fn set_export_format(&mut self, format: ExportFormat) {
        self.settings.export_format = format;
        if !self.settings.export_path_chosen {
            self.settings.export_path = self.export_default_name(format);
            return;
        }
        let path = std::path::Path::new(&self.settings.export_path);
        let stem = path.with_extension("");
        self.settings.export_path = format!("{}.{}", stem.display(), format.extension());
    }

    /// The project's name as a file name, with the extension of `format`.
    pub fn export_default_name(&self, format: ExportFormat) -> String {
        let stem: String = self.project.name.trim().chars().map(|c| if "<>:\"/\\|?*".contains(c) || c.is_control() { '_' } else { c }).collect();
        let stem = stem.trim_matches(|c: char| c == '.' || c == ' ');
        format!("{}.{}", if stem.is_empty() { "scan" } else { stem }, format.extension())
    }

    /// Where a relative export file name goes: the saved project's folder (next to a bundle),
    /// else `Documents/ScanCraft`.
    pub fn export_dir(&self) -> std::path::PathBuf {
        match &self.project.path {
            Some(p) if p.is_dir() => p.clone(),
            Some(p) => p.parent().map(std::path::Path::to_path_buf).unwrap_or_else(documents_dir),
            None => documents_dir(),
        }
    }

    /// The absolute file the Export card writes.
    pub fn export_target(&self) -> std::path::PathBuf {
        let typed = self.settings.export_path.trim().trim_matches('"');
        let path = std::path::Path::new(typed);
        if path.is_absolute() { path.to_path_buf() } else { self.export_dir().join(path) }
    }

    /// Defaults of the Export card while the user has not chosen: once a mesh exists the format
    /// is a mesh format (STL, for printing), and the file is named after the project.
    pub fn refresh_export_defaults(&mut self) {
        if !self.settings.export_format_chosen && !self.settings.export_format.needs_mesh() && self.mesh.is_some() {
            self.set_export_format(ExportFormat::StlMesh);
            if self.tool.is_some_and(|t| matches!(t, Tool::Export(_))) {
                self.tool = Some(Tool::Export(ExportFormat::StlMesh));
            }
        }
        if !self.settings.export_format_chosen && self.settings.export_format.needs_mesh() && self.mesh.is_none() {
            // The automatic switch to a mesh format is undone when the mesh is gone.
            self.set_export_format(ExportFormat::PlyCloud);
            if self.tool.is_some_and(|t| matches!(t, Tool::Export(_))) {
                self.tool = Some(Tool::Export(ExportFormat::PlyCloud));
            }
        }
        if !self.settings.export_path_chosen {
            self.settings.export_path = self.export_default_name(self.settings.export_format);
        }
    }

    pub(crate) fn spawn_job(&mut self, label: &str, job: impl FnOnce() -> JobResult + Send + 'static) {
        if self.busy.is_some() {
            return;
        }
        self.busy = Some(label.to_string());
        self.say(Tone::Normal, format!("{label}…"));
        let tx = self.job_tx.clone();
        self.rt.spawn_blocking(move || {
            let _ = tx.blocking_send(job());
        });
    }

    /// [`spawn_job`](Self::spawn_job) for a job that changes geometry: the state before it goes
    /// on the undo stack once the job succeeds, and is dropped if it fails or changes nothing.
    pub(crate) fn spawn_undoable(&mut self, label: &str, undo_label: &str, job: impl FnOnce() -> JobResult + Send + 'static) {
        if self.busy.is_some() {
            return;
        }
        self.pending_undo = Some(self.snapshot(undo_label));
        self.spawn_job(label, job);
    }

    /// Whether a job result changed geometry (its undo snapshot is kept).
    fn changes_geometry(result: &JobResult) -> bool {
        matches!(result, JobResult::Cleaned { .. } | JobResult::PlaneCut { .. } | JobResult::Mesh { .. } | JobResult::Merged { .. } | JobResult::Imported(_) | JobResult::AddedProject { .. })
    }

    /// Puts Clean results in place: each pass gets its cleaned surface, the merged model its new
    /// cloud. Shown and hidden stay as they were.
    ///
    /// Results made from the old surfaces go (the caller has pushed the undo snapshot that still
    /// holds them): the merged model when a pass it was made from changed, and the mesh in any
    /// case (it was made from the passes or from the merged model before this cleaning).
    pub(crate) fn apply_cleaned(&mut self, passes: Vec<(u32, PointCloud)>, merged: Option<PointCloud>) {
        let changed: Vec<u32> = passes.iter().map(|(id, _)| *id).collect();
        self.invalidate_after_cleaning(&changed, "Cleaning changed the scans");
        for (id, own) in passes {
            let g = self.generation();
            let Some(p) = self.passes.iter_mut().find(|p| p.id == id) else { continue };
            let visible = p.layer.visible;
            p.layer = CloudLayer::new(PointCloud::from_points(project::display_points(own.points.clone(), &p.rgb_keyframes, &p.meta.transform)), g);
            p.layer.visible = visible;
            p.edit = Some(Arc::new(own));
            // Object isolation and the tinted copy were made from the old surface; a Plane Cut
            // still holds (what it removed stays removed), and so does an object the user set.
            p.mask = isolation::cache_for(p.meta.table_cut, p.meta.object_set);
            p.tinted = None;
        }
        if let Some(cloud) = merged {
            let g = self.generation();
            if let Some(m) = self.merged.take() {
                let visible = m.layer.visible;
                let mut layer = MergedLayer::new(cloud, g, m.passes, m.summary);
                layer.layer.visible = visible;
                layer.table_cut = m.table_cut;
                self.merged = Some(layer);
            }
        }
    }

    /// Marks `ids` as passes whose object the user set in Clean ([`PassMeta::object_set`]):
    /// Align, Merge and Make Solid take them as they are from now on, without isolating their
    /// object again. Call after `apply_cleaned` (it is part of the same undo step).
    pub(crate) fn mark_object_set(&mut self, ids: &[u32]) {
        for p in self.passes.iter_mut().filter(|p| ids.contains(&p.id) && !p.meta.object_set) {
            p.meta.object_set = true;
            p.mask = isolation::cache_for(p.meta.table_cut, true);
        }
    }

    /// Finds the mesh's holes if the mesh changed, lets the size limit set the choice until the
    /// user picks holes by hand, and colours their outlines (accent: filled, grey: left open).
    pub fn refresh_holes(&mut self) {
        let Some(mesh) = &self.mesh else {
            self.holes = None;
            return;
        };
        let (max_mm, keep_largest) = (self.settings.fill_max_mm, self.settings.fill_keep_largest);
        if self.holes.as_ref().is_none_or(|h| h.mesh_generation != mesh.generation) {
            let holes = scancraft_mesh::HoleFiller::find_holes(&mesh.mesh);
            self.holes = Some(HolePreview::new(mesh.generation, holes, max_mm, keep_largest));
        }
        if let Some(h) = self.holes.as_mut() {
            h.follow_size(max_mm, keep_largest);
        }
        let Some(h) = self.holes.as_ref() else { return };
        let key = (max_mm, keep_largest, h.revision);
        let stale = h.outline.as_ref().is_none_or(|(k, _)| *k != key);
        if !stale {
            return;
        }
        let fill = scancraft_core::ColorRgba::new(255, 140, 40, 255);
        let open = scancraft_core::ColorRgba::new(140, 145, 155, 255);
        let mut points = Vec::new();
        for (i, hole) in h.holes.iter().enumerate() {
            let colour = if h.fills(i) { fill } else { open };
            let n = hole.vertices.len();
            for k in 0..n {
                let a = glam::Vec3::from(mesh.mesh.vertices[hole.vertices[k] as usize].position);
                let b = glam::Vec3::from(mesh.mesh.vertices[hole.vertices[(k + 1) % n] as usize].position);
                // Dense enough along each edge to read as a line.
                let steps = ((a.distance(b) / 0.15).ceil() as usize).clamp(1, 64);
                for s in 0..steps {
                    let p = a.lerp(b, s as f32 / steps as f32);
                    points.push(scancraft_core::Point3D::new(p.to_array()).with_color(colour));
                }
            }
        }
        let g = self.preview_generation();
        if let Some(h) = self.holes.as_mut() {
            h.outline = Some((key, CloudLayer::new(PointCloud::from_points(points), g)));
        }
    }

    /// Fill Holes: fills or keeps hole `i` open (a click on its outline or its row in the card).
    pub fn toggle_hole(&mut self, i: usize) {
        if let Some(h) = self.holes.as_mut() {
            h.toggle(i);
        }
    }

    /// Fill Holes: chooses every hole.
    pub fn fill_all_holes(&mut self) {
        if let Some(h) = self.holes.as_mut() {
            h.fill_all();
        }
    }

    /// Fill Holes: keeps every hole open.
    pub fn keep_all_holes(&mut self) {
        if let Some(h) = self.holes.as_mut() {
            h.keep_all();
        }
    }

    /// Drops what was made from the passes in `changed` before they changed: the merged model if
    /// it contains one of them, and the mesh.
    fn invalidate_after_cleaning(&mut self, changed: &[u32], reason: &str) {
        let merged_stale = self.merged.as_ref().is_some_and(|m| changed.iter().any(|id| m.passes.contains(id)));
        self.invalidate_results(reason, merged_stale);
    }

    /// Whether any shown pass has been cleaned or has an object accepted for the whole pass
    /// (Reset Cleaning has something to do).
    pub fn can_reset_cleaning(&self) -> bool {
        self.passes.iter().any(|p| p.layer.visible && p.has_cleaning_to_reset())
    }

    /// Takes the shown passes back to their surfaces as scanned or imported (undoable).
    pub fn reset_cleaning(&mut self) {
        let ids: Vec<u32> = self.passes.iter().filter(|p| p.layer.visible && p.has_cleaning_to_reset()).map(|p| p.id).collect();
        self.reset_cleaning_of(&ids);
    }

    /// Takes the given passes back to their surfaces as scanned or imported (undoable).
    pub fn reset_cleaning_of(&mut self, ids: &[u32]) {
        if !self.can_edit() || !self.passes.iter().any(|p| ids.contains(&p.id) && p.has_cleaning_to_reset()) {
            return;
        }
        self.record(self.snapshot("Reset Cleaning"));
        let mut names = Vec::new();
        let mut reset = Vec::new();
        for i in 0..self.passes.len() {
            if !(ids.contains(&self.passes[i].id) && self.passes[i].has_cleaning_to_reset()) {
                continue;
            }
            let was_cleaned = self.passes[i].is_cleaned();
            self.passes[i].edit = None;
            self.passes[i].meta.table_cut = None;
            self.passes[i].meta.object_set = false;
            // The cache follows the flags at once (also when the surface cannot be read below).
            self.passes[i].mask = isolation::new_cache();
            if !was_cleaned {
                // The points are as scanned: only the accepted object goes, which is a project
                // change like setting it was (the close and quit questions must ask).
                let _ = self.generation();
                names.push(self.passes[i].name.clone());
                continue;
            }
            reset.push(self.passes[i].id);
            let own = match self.passes[i].source() {
                PassSource::Fixed(s) => s.points.clone(),
                PassSource::Tracked(t) => match t.lock() {
                    Ok(t) => t.fused_points(),
                    Err(_) => continue,
                },
                PassSource::Edited { .. } => continue,
            };
            let g = self.generation();
            let p = &mut self.passes[i];
            let visible = p.layer.visible;
            p.layer = CloudLayer::new(PointCloud::from_points(project::display_points(own, &p.rgb_keyframes, &p.meta.transform)), g);
            p.layer.visible = visible;
            p.mask = isolation::new_cache();
            p.tinted = None;
            names.push(p.name.clone());
        }
        // Taking back an accepted object changes no points, so nothing made from them goes
        // (neither the merged model nor the mesh: accepting it dropped nothing either).
        if !reset.is_empty() {
            self.invalidate_after_cleaning(&reset, "Reset Cleaning changed the scans");
        }
        self.say(Tone::Normal, format!("Reset the cleaning of {}", names.join(", ")));
    }

    // ------------------------------------------------------------------ isolate object

    /// Opens the Isolate Object tool on the working cloud and finds the object without picks.
    fn start_object_picking(&mut self) -> bool {
        if self.object_picking.is_some() {
            return true;
        }
        if self.busy.is_some() || self.isolate_blocked().is_some() {
            return false;
        }
        let Some(&target) = self.isolate_targets().first() else { return false };
        // A pass is isolated from its own surface (with observation counts), placed.
        let input = match target {
            CleanTarget::Pass(id) => {
                let Some(p) = self.passes.iter().find(|p| p.id == id) else { return false };
                match p.source().editable() {
                    Ok(own) => PointCloud::from_points(project::place(own.points, &p.meta.transform)),
                    Err(e) => {
                        self.say(Tone::Error, e);
                        return false;
                    }
                }
            }
            CleanTarget::Merged => match &self.merged {
                Some(m) => (*m.layer.cloud).clone(),
                None => return false,
            },
        };
        if input.is_empty() {
            return false;
        }
        // A cut target is isolated on its own table (placed into the project frame).
        let table = match target {
            CleanTarget::Pass(id) => self.passes.iter().find(|p| p.id == id).and_then(|p| p.meta.table_cut.map(|t| crate::plane_cut::table_into_project(&t, &p.meta.transform))),
            CleanTarget::Merged => self.merged.as_ref().and_then(|m| m.table_cut),
        };
        let g = self.preview_generation();
        self.object_picking = Some(ObjectPicking::new(input, g, target, table));
        self.segment_picks();
        true
    }

    /// What Isolate Object works on: the shown pass, or when the shown passes are not aligned to
    /// each other (no common frame) the selected one, as in Plane Cut.
    pub fn isolate_targets(&self) -> Vec<CleanTarget> {
        self.plane_targets()
    }

    /// Why Isolate Object cannot start: it works on one scan (or the merged model) at a time.
    pub fn isolate_blocked(&self) -> Option<&'static str> {
        if self.object_picking.is_some() {
            return None;
        }
        match self.isolate_targets().len() {
            0 => Some("Nothing shown: show the pass to isolate"),
            1 => None,
            _ => Some("Show only the pass to isolate (hide the others)"),
        }
    }

    /// Adds a pick (keep or exclude) at `point` and segments again.
    pub fn add_object_pick(&mut self, point: glam::Vec3, keep: bool) {
        let Some(o) = self.object_picking.as_mut() else { return };
        o.picks.push((point, keep));
        self.segment_picks();
    }

    /// Takes back the newest pick.
    pub fn undo_object_pick(&mut self) {
        let Some(o) = self.object_picking.as_mut() else { return };
        if o.picks.pop().is_some() {
            self.segment_picks();
        }
    }

    // ------------------------------------------------------------------ Make Solid kept open

    /// Reads the points Make Solid will get (project frame, with normals) for its card's
    /// keep-open picker: the placed passes, or when none is placed (an opened project with only
    /// a merged model) the working cloud. `false` when there is nothing to click on.
    pub fn start_solid_picking(&mut self) -> bool {
        let mut points = Vec::new();
        for p in self.passes.iter().filter(|p| p.meta.included && p.meta.alignment.is_placed()) {
            for q in &p.layer.cloud.points {
                let (pos, n) = (glam::Vec3::from(q.position), glam::Vec3::from(q.normal));
                if pos.is_finite() && n.is_finite() && n.length() > 1e-3 {
                    points.push((pos, n.normalize()));
                }
            }
        }
        if points.len() < 100 {
            // No placed pass: `solid_input` takes the working cloud as one scan, so a click
            // marks a surface of that.
            for q in &self.working_cloud().points {
                let (pos, n) = (glam::Vec3::from(q.position), glam::Vec3::from(q.normal));
                if pos.is_finite() && n.is_finite() && n.length() > 1e-3 {
                    points.push((pos, n.normalize()));
                }
            }
        }
        if points.len() < 100 {
            self.solid_picking = None;
            return false;
        }
        let stride = (points.len() / 200_000).max(1);
        self.solid_picking = Some(crate::model::SolidPicking { points: Arc::new(points), stride });
        true
    }

    /// Adds a place to keep open, clicked in the view: `centre` is the point under the cursor on
    /// the sheet's plane (so a click into a hole's middle gives its middle, not the rim point the
    /// cursor happened to be nearest to), `surface` the scanned point picked there and `normal`
    /// its normal. The sheet normal is refined from the points round `surface`; the radius is
    /// the card's, or the free radius of the scanned hole round `centre`, kept to 1–12 mm. With
    /// no radius set, a click on solid surface (no gap wider than the point spacing) is refused
    /// rather than cutting a silent 1 mm bore.
    pub fn add_keep_open_site(&mut self, centre: glam::Vec3, surface: glam::Vec3, normal: glam::Vec3) {
        let mut n = normal.normalize_or_zero();
        if n == glam::Vec3::ZERO || !centre.is_finite() {
            return;
        }
        let points = self.solid_picking.as_ref().map(|p| Arc::clone(&p.points));
        if let Some(points) = &points {
            // A mean over the picked point's neighbourhood: one rim point's normal can be tilted.
            let (mut sum, mut w) = (glam::Vec3::ZERO, 0.0);
            for (q, qn) in points.iter() {
                let d = (*q - surface).length();
                if d <= 0.8 {
                    sum += *qn;
                    w += 1.0;
                }
            }
            if w >= 2.0 && sum.length() > 1e-3 {
                n = sum.normalize();
            }
        }
        let radius = if self.settings.solid_keep_radius_mm > 0.0 {
            self.settings.solid_keep_radius_mm.clamp(1.0, 12.0)
        } else {
            let Some(points) = &points else {
                self.say(Tone::Warning, "Click on the scanned surface to mark an opening");
                return;
            };
            let Some(free) = scancraft_mesh::solid::free_radius_mm(points, centre, n, 0.8, 12.0) else {
                self.say(Tone::Warning, "Nothing to mark here: click on the scanned surface");
                return;
            };
            // Over solid surface the "free radius" is just the spacing of the scan's points;
            // cutting that would bore a silent 1 mm hole through the wall. The spacing is read
            // at the scan point nearest the click (a click into a hole is away from every point).
            let anchor = points.iter().min_by(|a, b| a.0.distance(surface).total_cmp(&b.0.distance(surface))).map(|p| p.0);
            let pitch = anchor
                .map(|a| points.iter().map(|(q, _)| q.distance(a)).filter(|d| *d > 0.05).fold(f32::MAX, f32::min))
                .unwrap_or(f32::MAX);
            if !pitch.is_finite() || free < (2.0 * pitch).max(1.0) {
                self.say(Tone::Warning, "No hole found here: set an Opening radius to mark one");
                return;
            }
            free.clamp(1.0, 12.0)
        };
        self.solid_keep.push(crate::model::SolidKeepSite { centre: centre.to_array(), normal: n.to_array(), radius_mm: radius });
        // The places are saved with the project: marking one is an unsaved change.
        let _ = self.generation();
    }

    /// Takes the place at `i` back.
    pub fn remove_keep_open_site(&mut self, i: usize) {
        if i < self.solid_keep.len() {
            self.solid_keep.remove(i);
            let _ = self.generation();
        }
    }

    // ------------------------------------------------------------------ AI segment & AI Pack

    pub fn refresh_ai_status(&mut self) {
        let fresh = crate::ai_pack::inspect_pack(Some(&self.ai_engine));
        self.ai_status = crate::ai_pack::carry_live_models_error(&self.ai_status, fresh);
    }

    pub fn download_ai_pack(&mut self) {
        if !self.begin_engine_replacement() {
            return;
        }
        let engine = Arc::clone(&self.ai_engine);
        self.spawn_engine_job(crate::ai_pack::DOWNLOAD_JOB_LABEL, move || {
            // Off the UI thread: unloading waits for a model load or a running frame.
            engine.unload();
            match crate::ai_pack::download_pack() {
                Ok(status) => {
                    let (ok, message) = download_result_message(&status);
                    JobResult::AiPackUpdated { ok, message, status }
                }
                Err(e) => JobResult::Failed(e),
            }
        });
    }

    /// The loaded segmenters are about to be dropped or replaced: the object the live mask had
    /// locked lives in the old one's SAM memory, so it needs a new click (the next stream would
    /// otherwise propagate on an empty memory or on another tool's).
    fn drop_live_lock_for_engine_change(&mut self) {
        if self.live_ai.is_enabled() {
            self.live_ai.reset();
        }
    }

    /// The start of every action that replaces the AI engines (download, install from a folder,
    /// remove, variant change, benchmark). False when it must not start: another job runs, or a
    /// live preview / capture is using the live segmenter (the message says so).
    fn begin_engine_replacement(&mut self) -> bool {
        if self.busy.is_some() {
            return false;
        }
        if let Some(why) = self.live_model_change_blocked() {
            self.say(Tone::Warning, why);
            return false;
        }
        true
    }

    /// The other half of [`begin_engine_replacement`](Self::begin_engine_replacement): a stream
    /// must not start while a job replaces the AI engines, or the job's end (engine reload, live
    /// lock dropped) would cut the running mask. Says why.
    fn engine_replacement_blocks_stream(&mut self) -> bool {
        if self.engine_replacement_pending {
            self.say(Tone::Warning, "Wait for the AI model job to finish before starting a live preview or scan");
            return true;
        }
        false
    }

    /// [`spawn_job`](Self::spawn_job) for a job that replaces the AI engines. When its result
    /// arrives (success or failure: the job unloads the engines first) the live engines are marked
    /// out of date and the live lock is dropped, see
    /// [`finish_engine_replacement`](Self::finish_engine_replacement).
    fn spawn_engine_job(&mut self, label: &str, job: impl FnOnce() -> JobResult + Send + 'static) {
        self.engine_replacement_pending = true;
        self.spawn_job(label, job);
        if self.busy.is_none() {
            self.engine_replacement_pending = false;
            self.engine_replacement_rewarm = false;
        }
    }

    /// The engine was really replaced: the live slots reload on their next use and the object the
    /// live mask had locked needs a new click.
    fn finish_engine_replacement(&mut self) {
        self.ai_engine.invalidate_live();
        self.drop_live_lock_for_engine_change();
    }

    /// The installer's "Download the AI models (about 380 MB) on first start" task: its checkbox
    /// is the consent, so the download starts at the first start of the app, with the AI dialog
    /// open (its purpose, the licence notices and the progress) and the status line saying so.
    /// True when a download started.
    pub fn start_installer_ai_download(&mut self) -> bool {
        self.start_installer_ai_download_in(&crate::ai_pack::startup_download_dirs())
    }

    /// [`start_installer_ai_download`](Self::start_installer_ai_download) reading the request
    /// from `dirs` (the tests use a folder of their own).
    pub fn start_installer_ai_download_in(&mut self, dirs: &[std::path::PathBuf]) -> bool {
        self.start_installer_ai_download_with(dirs, Self::download_ai_pack)
    }

    /// The request is answered, and its marker removed, only when a download actually starts or
    /// when the models are installed already (an upgrade, or a second user of an all-users
    /// install). A request that finds the app busy, capturing, or with the crash-recovery question
    /// open stays for the next start. `start` is the real
    /// [`download_ai_pack`](Self::download_ai_pack); the tests pass a stub so the plumbing is
    /// checked without touching the network.
    fn start_installer_ai_download_with(&mut self, dirs: &[std::path::PathBuf], start: impl FnOnce(&mut Self)) -> bool {
        if crate::ai_pack::startup_download_request_in(dirs).is_none() {
            return false;
        }
        // The crash-recovery question owns the screen first (it is behind the AI dialog's scrim
        // otherwise); the marker stays, so the next start asks again.
        if self.recovery.is_some() {
            return false;
        }
        // The status was inspected when the app was built (and after every install job).
        if self.ai_status.ready {
            crate::ai_pack::clear_startup_download_request_in(dirs);
            return false;
        }
        if self.busy.is_some() || self.capture != Capture::Idle {
            return false;
        }
        self.ai_pack_modal = true;
        start(self);
        // The dialog says where the download came from; the marker goes away so it runs once.
        self.ai_startup_download = self.busy.as_deref() == Some(crate::ai_pack::DOWNLOAD_JOB_LABEL);
        if self.ai_startup_download {
            crate::ai_pack::clear_startup_download_request_in(dirs);
        }
        self.ai_startup_download
    }

    pub fn install_ai_pack_from(&mut self, folder: std::path::PathBuf) {
        if !self.begin_engine_replacement() {
            return;
        }
        let engine = Arc::clone(&self.ai_engine);
        self.spawn_engine_job("Installing AI models", move || {
            engine.unload();
            match crate::ai_pack::install_from_folder(&folder) {
                Ok(status) => JobResult::AiPackUpdated {
                    ok: status.ready,
                    message: if status.ready {
                        format!("AI models installed & verified ({:.0} MB)", status.total_mb())
                    } else {
                        "Copied matching files; still waiting for the remaining AI model files".to_string()
                    },
                    status,
                },
                Err(e) => JobResult::Failed(e),
            }
        });
    }

    pub fn remove_ai_pack(&mut self) {
        if !self.begin_engine_replacement() {
            return;
        }
        let engine = Arc::clone(&self.ai_engine);
        self.spawn_engine_job("Removing AI models", move || match crate::ai_pack::remove_pack(&engine) {
            Ok(status) => JobResult::AiPackUpdated {
                ok: true,
                message: "Removed the downloaded AI models".to_string(),
                status,
            },
            Err(e) => JobResult::Failed(e),
        });
    }

    pub fn download_live_512_pack(&mut self) {
        if !self.begin_engine_replacement() {
            return;
        }
        let engine = Arc::clone(&self.ai_engine);
        self.spawn_engine_job("Downloading 512 px Live AI models", move || {
            engine.unload();
            match crate::ai_pack::download_live_512_pack() {
                Ok(status) => JobResult::AiPackUpdated {
                    ok: status.live_models_ready && status.live_models_error.is_none(),
                    message: if let Some(why) = &status.live_models_error {
                        format!("Some 512 px live AI models are missing: {why}")
                    } else if status.live_models_ready {
                        format!("Fast 512 px live AI models verified ({:.0} MB total)", status.total_mb())
                    } else {
                        "Downloaded archive did not install a verified 512 px live model".to_string()
                    },
                    status,
                },
                Err(e) => JobResult::Failed(e),
            }
        });
    }

    pub fn download_mem4_live_pack(&mut self) {
        if !self.begin_engine_replacement() {
            return;
        }
        let engine = Arc::clone(&self.ai_engine);
        self.spawn_engine_job("Downloading 512 px mem4 AI models", move || {
            engine.unload();
            match crate::ai_pack::download_mem4_live_pack() {
                Ok(status) => JobResult::AiPackUpdated {
                    ok: status.mem4_models_ready && status.optional_models_error.is_none(),
                    // Optional models: a note, not the live warning (live tracking runs on mem2).
                    message: mem4_result_message(&status),
                    status,
                },
                Err(e) => JobResult::Failed(e),
            }
        });
    }

    /// Why the live model cannot change right now: the live mask follows its object inside the
    /// loaded segmenter, so swapping it under a running Live Preview or capture would cut the mask.
    fn live_model_change_blocked(&self) -> Option<&'static str> {
        self.live_stream_running()
            .then_some("Stop the live preview or scan before changing the AI models")
    }

    pub fn set_live_ai_variant(&mut self, variant: Option<scancraft_segment::ModelVariant>) {
        if !self.begin_engine_replacement() {
            return;
        }
        match self.ai_engine.set_live_variant_override(variant) {
            Ok(()) => {
                let had_lock = self.live_ai.is_enabled();
                self.finish_engine_replacement();
                // The loaded engine is out of date now: load the chosen variant in the background
                // instead of stalling the next stream's first frame.
                self.ai_engine.warm_up_live();
                self.refresh_ai_status();
                let name = variant.map_or("Auto (fastest)".to_string(), |v| v.display_name().to_string());
                let hint = if had_lock { " · click the object again to lock it" } else { "" };
                self.say(Tone::Normal, format!("Live AI model set to {name}{hint}"));
            }
            Err(e) => self.say(Tone::Error, format!("Could not save live AI model choice: {e}")),
        }
    }

    pub fn rebenchmark_live_ai(&mut self) {
        if !self.begin_engine_replacement() {
            return;
        }
        let engine = Arc::clone(&self.ai_engine);
        self.engine_replacement_rewarm = true;
        self.spawn_engine_job("Benchmarking live AI models", move || match engine.rebenchmark_live() {
            Ok(status) => JobResult::AiPackUpdated {
                ok: status.ready,
                message: format!("Live AI benchmark: {}", status.live_variant_summary),
                status,
            },
            Err(e) => JobResult::Failed(e),
        });
    }

    pub fn sync_live_ai_setting(&mut self) {
        let was_enabled = self.live_ai.is_enabled();
        self.live_ai.set_enabled(self.settings.live_ai_segment);
        self.live_ai.set_erode_enabled(self.settings.live_ai_erode);
        if self.settings.live_ai_segment {
            if !was_enabled {
                self.inset_view = InsetView::Color;
            }
            if self.ai_status.ready && self.ai_status.models_dir.is_dir() && self.ai_status.runtime_dir.is_dir() {
                self.ai_engine.warm_up_live();
            }
        } else {
            self.live_ai_status = None;
            self.ai_mask_texture = None;
            self.live_color_frame_index = None;
        }
    }

    /// A click, exclusion or box on the live colour view.
    pub fn trigger_live_ai(&mut self, action: crate::live_ai::LiveAction) {
        // A pass captured without the mask takes no clicks: one kept for later would replace the
        // lock the next pass inherits, on a picture the user may no longer see.
        if matches!(self.capture, Capture::Running | Capture::Paused) && matches!(self.live_ai.hud().phase, crate::live_ai::LivePhase::PassOff(_)) {
            return;
        }
        self.live_ai.act_on_frame(action, self.live_color_frame_index);
    }

    /// Why the live AI mask cannot work in a scan with the chosen settings, if it cannot
    /// (`live_ai::mask_off_reason`): such a pass is captured unmasked.
    pub fn live_mask_off_reason(&self) -> Option<String> {
        crate::live_ai::mask_off_reason(self.connection.as_ref().map(|c| &c.capabilities), &self.scan_config)
    }

    /// Whether a stream (Live Preview or a capture) is running that the live mask reports on.
    pub fn live_stream_running(&self) -> bool {
        self.previewing || matches!(self.capture, Capture::Running | Capture::Paused | Capture::Starting)
    }

    /// What the live mask asks of the user right now ("Click the object…"), if anything.
    pub fn live_ai_message(&self) -> Option<String> {
        if !self.live_stream_running() || !self.live_ai.is_enabled() {
            return None;
        }
        // A pass captured without the mask asks nothing of the user: the pill shows the tracking
        // (the Scan card and the status line say why the mask is off).
        match self.live_ai.hud().phase {
            crate::live_ai::LivePhase::PassOff(_) => None,
            phase => phase.message(),
        }
    }

    /// Forgets the locked object (Reset mask): nothing is recorded until the next click.
    pub fn reset_live_ai_mask(&mut self) {
        self.live_ai.reset();
        self.live_ai_status = None;
        self.ai_mask_texture = None;
        self.live_color_frame_index = None;
    }

    pub fn ai_segment_blocked(&self) -> Option<&'static str> {
        if self.ai_picking.is_some() {
            return None;
        }
        if !self.ai_status.ready {
            return Some("Install the AI models first (AI Segment → Install AI Models…)");
        }
        let targets = self.clean_targets();
        let target = match targets.as_slice() {
            [] => return Some("Nothing shown: show a pass to segment"),
            [CleanTarget::Merged] => return Some("AI Segment needs a scan pass with RGB keyframes (hide Merged model)"),
            [CleanTarget::Pass(id)] => *id,
            _ => return Some("Show only the pass to segment (hide the others)"),
        };
        let Some(pass) = self.passes.iter().find(|p| p.id == target) else {
            return Some("Pass not found");
        };
        if pass.rgb_keyframes.is_empty() {
            return Some("Selected pass has no recorded RGB keyframes (enable colour scanner)");
        }
        None
    }

    pub fn start_ai_picking(&mut self) -> bool {
        if self.ai_picking.is_some() {
            return true;
        }
        if !self.ai_status.ready {
            // The tool opens without picking: its card says what the models are for and offers
            // Install AI Models… (which opens the consent dialog).
            return true;
        }
        if let Some(why) = self.ai_segment_blocked() {
            self.say(Tone::Warning, why);
            return false;
        }
        let Some(&CleanTarget::Pass(id)) = self.clean_targets().first() else { return false };
        let Some(p) = self.passes.iter().find(|p| p.id == id) else { return false };
        let input = match p.source().editable() {
            Ok(c) => Arc::new(c),
            Err(e) => {
                self.say(Tone::Error, e);
                return false;
            }
        };
        let live_masks = p
            .meta
            .capture
            .as_ref()
            .and_then(|c| c.lock().ok().map(|l| l.live_masks.clone()))
            .filter(|v| !v.is_empty())
            .or_else(|| {
                self.project
                    .store
                    .data_dir()
                    .map(|d| d.join(scancraft_io::project::live_mask_path(p.id)))
                    .filter(|f| f.is_file())
                    .and_then(|f| scancraft_io::live_mask::read_live_masks(&f).ok())
            })
            .unwrap_or_default();
        let seeded = crate::ai_segment::seed_prompts_from_live_masks(&p.rgb_keyframes, &live_masks);
        let fast_512 = self.ai_status.live_models_ready;
        match crate::ai_segment::AiPicking::open_with_options(p.id, p.name.clone(), input, p.meta.transform, &p.rgb_keyframes, fast_512) {
            Ok(mut picking) => {
                let has_seed = if let Some((seed_idx, picks)) = seeded {
                    if seed_idx < picking.prompts.len() && !picks.is_empty() {
                        picking.prompts[seed_idx] = picks;
                        picking.selected = seed_idx;
                        let _ = picking.ensure_decoded(seed_idx);
                        true
                    } else {
                        false
                    }
                } else {
                    false
                };
                self.ai_picking = Some(picking);
                if has_seed {
                    self.evaluate_selected_ai_prompt();
                    self.say(Tone::Normal, "Started from the live mask · adjust clicks or run Propagate all");
                } else {
                    self.say(Tone::Normal, "Click the object on the keyframe, then run Propagate all");
                }
                true
            }
            Err(e) => {
                self.say(Tone::Error, e);
                false
            }
        }
    }

    pub fn select_ai_keyframe(&mut self, index: usize) {
        if let Some(ai) = self.ai_picking.as_mut() {
            ai.selected = index.min(ai.keyframe_count().saturating_sub(1));
            let _ = ai.ensure_decoded(ai.selected);
            ai.preview_texture = None;
        }
    }

    pub fn add_ai_pick(&mut self, pick: crate::ai_segment::ImagePick) {
        let Some(ai) = self.ai_picking.as_mut() else { return };
        if ai.propagate_progress.is_some() {
            return;
        }
        let idx = ai.selected;
        ai.prompts[idx].push(pick);
        ai.labels = None;
        ai.preview = None;
        ai.masked_displays[idx] = None;
        ai.texture_rev += 1;
        ai.preview_texture = None;
        if self.busy.is_some() {
            ai.pending_reprompt = Some(idx);
            return;
        }
        self.evaluate_selected_ai_prompt();
    }

    pub fn undo_ai_pick(&mut self) {
        let Some(ai) = self.ai_picking.as_mut() else { return };
        if ai.propagate_progress.is_some() {
            return;
        }
        let idx = ai.selected;
        if ai.prompts[idx].pop().is_some() {
            ai.labels = None;
            ai.preview = None;
            ai.masks[idx] = None;
            ai.masked_displays[idx] = None;
            ai.texture_rev += 1;
            ai.preview_texture = None;
            if ai.prompts[idx].is_empty() {
                ai.pending_reprompt = None;
            } else if self.busy.is_some() {
                ai.pending_reprompt = Some(idx);
            } else {
                self.evaluate_selected_ai_prompt();
            }
        }
    }

    fn evaluate_selected_ai_prompt(&mut self) {
        let Some(idx) = self.ai_picking.as_ref().map(|ai| ai.selected) else { return };
        self.evaluate_keyframe_prompt(idx);
    }

    fn evaluate_keyframe_prompt(&mut self, idx: usize) {
        let live_ready = self.ai_status.live_models_ready;
        let Some(ai) = self.ai_picking.as_mut() else { return };
        let Some(prompt) = ai.build_prompt_for(idx) else { return };
        let pass = ai.pass;
        let fast_512 = ai.fast_512 && live_ready;
        let Some(dk) = ai.ensure_decoded(idx) else { return };
        let kf_id = dk.kf.id;
        let rgb = dk.rgb.clone();
        let picks = ai.prompts[idx].clone();
        ai.pending_reprompt = None;
        let engine = Arc::clone(&self.ai_engine);
        self.spawn_job("Running SAM 2.1 prompt", move || {
            match crate::ai_segment::run_single_keyframe_with(&engine, &rgb, &prompt, &picks, kf_id, fast_512) {
                Ok((mask, overlay)) => JobResult::AiPrompted { pass, keyframe_index: idx, mask, overlay },
                Err(e) => JobResult::Failed(e),
            }
        });
    }

    pub fn propagate_ai_segment(&mut self) {
        if self.busy.is_some() {
            return;
        }
        let Some(ai) = self.ai_picking.as_mut() else { return };
        if !ai.any_prompts() {
            self.say(Tone::Warning, "Click on at least one keyframe to mark the object first");
            return;
        }
        let pass = ai.pass;
        let fast_512 = ai.fast_512 && self.ai_status.live_models_ready;
        let keyframes = ai.ensure_all_decoded();
        let prompts: Vec<Option<scancraft_segment::FramePrompt>> =
            (0..keyframes.len()).map(|i| ai.build_prompt_for(i)).collect();
        let pass_points = ai.input.points.clone();
        let total = keyframes.len();
        let progress = Arc::new((std::sync::atomic::AtomicUsize::new(0), std::sync::atomic::AtomicUsize::new(total)));
        let cancel = Arc::new(AtomicBool::new(false));
        ai.propagate_progress = Some(Arc::clone(&progress));
        ai.propagate_cancel = Some(Arc::clone(&cancel));
        let engine = Arc::clone(&self.ai_engine);
        self.spawn_job("Segmenting keyframes with SAM 2.1", move || {
            match crate::ai_segment::propagate_and_project_3d_with(
                &engine,
                &keyframes,
                &prompts,
                &pass_points,
                fast_512,
                Some(&progress),
                Some(&cancel),
            ) {
                Ok((masks, labels, provider)) => {
                    let kept = labels.iter().filter(|l| **l == scancraft_segment::PointLabel::Object).count();
                    JobResult::AiPropagated {
                        pass,
                        masks,
                        labels,
                        message: format!(
                            "SAM 2.1 ({provider}): segmented {kept} of {} points across {} keyframes",
                            thousands(pass_points.len()),
                            keyframes.len()
                        ),
                    }
                }
                Err(e) => JobResult::Failed(e),
            }
        });
    }

    pub fn cancel_ai_propagate(&mut self) {
        if let Some(cancel) = self.ai_picking.as_ref().and_then(|a| a.propagate_cancel.as_ref()) {
            cancel.store(true, Ordering::Relaxed);
            self.say(Tone::Normal, "Cancelling SAM 2.1 propagation…");
        }
    }

    fn commit_ai_segment(&mut self) {
        let Some((pass, kept, total)) = self
            .ai_picking
            .as_ref()
            .and_then(|ai| ai.filter_pass_cloud().map(|c| (ai.pass, c, ai.input.len())))
        else {
            self.say(Tone::Warning, "Click a keyframe and run Propagate all first");
            return;
        };
        if kept.is_empty() {
            self.say(Tone::Warning, "No object points remained; adjust the clicks and propagate again");
            return;
        }
        self.history.push(self.snapshot("AI segment object"));
        let msg = format!("AI Segment: kept {} of {} points", thousands(kept.len()), thousands(total));
        self.apply_cleaned(vec![(pass, kept)], None);
        self.mark_object_set(&[pass]);
        self.say(Tone::Success, msg);
        self.ai_picking = None;
        self.ai_engine.clear_vision_caches();
        self.tool = None;
    }

    pub fn remove_object_pick(&mut self, index: usize) {
        let Some(o) = self.object_picking.as_mut() else { return };
        if index < o.picks.len() {
            o.picks.remove(index);
            self.segment_picks();
        }
    }

    /// Segments the tool's cloud for its current picks, unless a job is running (the result of
    /// that job starts the next run).
    fn segment_picks(&mut self) {
        let Some(o) = self.object_picking.as_ref() else { return };
        if o.current() || self.busy.is_some() {
            return;
        }
        let (input, seeds, picks, table) = (Arc::clone(&o.input), o.seeds(), o.picks.clone(), o.table);
        self.spawn_job("Finding the object", move || {
            let segmentation = Arc::new(isolation::segment_with_seeds(&input, &seeds, table.as_ref()));
            JobResult::Isolated { segmentation, picks }
        });
    }

    /// The Isolate Object tool's OK: its object replaces the pass's (or merged model's) points
    /// (undoable).
    fn commit_object(&mut self) {
        let Some(object) = self.object_picking.as_ref().filter(|o| o.current()).and_then(|o| o.object()) else {
            self.say(Tone::Warning, "No object found: click a cluster of points to keep");
            return;
        };
        let Some((before, target)) = self.object_picking.as_ref().map(|o| (o.input.len(), o.target)) else { return };
        self.record(self.snapshot("Isolate Object"));
        let message = format!("{}: kept the object, {} of {} points", self.target_name(target), thousands(object.len()), thousands(before));
        match target {
            CleanTarget::Pass(id) => {
                let Some(t) = self.passes.iter().find(|p| p.id == id).map(|p| p.meta.transform) else { return };
                let own = PointCloud::from_points(project::place(object.points, &t.inverse()));
                self.apply_cleaned(vec![(id, own)], None);
                self.mark_object_set(&[id]);
            }
            CleanTarget::Merged => self.apply_cleaned(Vec::new(), Some(object)),
        }
        self.say(Tone::Success, message);
        self.object_picking = None;
        self.tool = None;
    }

    /// Run the open tool (its OK button).
    pub fn run_tool(&mut self, tool: Tool) {
        if self.tool_blocked(tool).is_some() {
            return;
        }
        if tool == Tool::MakeSolid && self.solid_picking.is_none() {
            self.start_solid_picking();
        }
        let s = &self.settings;
        match tool {
            Tool::ConnectIp => {
                self.connect_ip();
                return;
            }
            Tool::PointPairs(id) => {
                self.align_point_pairs(id);
                return;
            }
            Tool::Datums => {
                self.apply_datums();
                return;
            }
            Tool::Scale(id) => {
                self.apply_scale(id);
                return;
            }
            Tool::SaveProject => {
                let path = trim_quotes(&self.settings.project_path);
                self.save_project(std::path::PathBuf::from(path));
                return;
            }
            Tool::IsolateObject => {
                self.commit_object();
                return;
            }
            Tool::AiSegment => {
                self.commit_ai_segment();
                return;
            }
            Tool::PlaneCut => {
                self.run_plane_cut();
                self.plane_cut = None;
            }
            Tool::Outliers | Tool::Strays | Tool::Downsample | Tool::Crop => {
                if let Some(spec) = self.tool_spec(tool) {
                    self.apply_proposal(spec);
                }
            }
            Tool::Reconstruct => {
                let input = self.working_cloud();
                let config = scancraft_mesh::SurfaceConfig { cell_mm: s.mc_cell_mm, detail: s.mesh_smoothness, ..Default::default() };
                let smoother = (s.mesh_auto_smooth > 0).then(|| smoother(s.mesh_auto_smooth, s.smooth_keep_edges));
                let prepare = scancraft_mesh::PrepareConfig { suppress_artefacts: s.mesh_suppress_artefacts, remove_markers: s.mesh_remove_markers, ..Default::default() };
                // The passes' listed markers, found on their surfaces in the job (as Make Solid does).
                let markers_from = s.mesh_remove_markers.then(|| self.solid_input());
                self.spawn_undoable("Reconstructing the surface", "Reconstruct Surface", move || {
                    let markers = match markers_from.map(project_ops::listed_markers).transpose() {
                        Ok(m) => m.unwrap_or_default(),
                        Err(e) => return JobResult::Failed(e),
                    };
                    let (cloud, prep) = if prepare.suppress_artefacts || !markers.is_empty() { scancraft_mesh::prepare_points(&input, &markers, &prepare) } else { (input, Default::default()) };
                    let (mut mesh, stats) = Mesher::reconstruct_with_stats(&cloud, &config);
                    if mesh.triangles.is_empty() {
                        return JobResult::Failed("Reconstruction produced no surface; try a larger cell size or more smoothness".into());
                    }
                    if let Some(sm) = smoother {
                        sm.smooth(&mut mesh);
                    }
                    // The filled marker sites go onto their fill surfaces (the surface round each cut
                    // continued into it), flush with the mesh around them; a kept sticker onto a fit
                    // of the mesh round it.
                    let filled: Vec<_> = prep.marker_sites.iter().zip(&prep.marker_outcomes).filter(|(_, o)| o.fill.starts_with("quadric")).map(|(m, _)| m.clone()).collect();
                    if !prep.marker_sites.is_empty() {
                        scancraft_mesh::solid::fair_marker_sites_on_fills(&mut mesh, &prep.marker_sites, &prep.marker_outcomes, &prepare.markers);
                    }
                    let analysis = Mesher::analyze(&mesh);
                    let holes = scancraft_mesh::HoleFiller::find_holes(&mesh).len();
                    let message = format!(
                        "Reconstructed {} triangles (point spacing {:.2} mm, smoothing radius {:.1} mm){}{}{}",
                        thousands(analysis.triangle_count),
                        stats.point_spacing_mm,
                        stats.support_radius_mm,
                        match prep.dropped_laser_strays + prep.dropped_off_surface + prep.dropped_ghosts {
                            0 => String::new(),
                            n => format!(" · {} stray points dropped", thousands(n)),
                        },
                        match filled.len() {
                            0 => String::new(),
                            n => format!(" · {n} marker{} removed", if n == 1 { "" } else { "s" }),
                        },
                        if holes > 0 { format!(" · {holes} openings: Fill Holes closes them") } else { String::new() }
                    );
                    JobResult::Mesh { message, mesh, analysis, offsets: None }
                });
            }
            Tool::Smooth => {
                let Some(mut mesh) = self.mesh.as_ref().map(|m| (*m.mesh).clone()) else { return };
                let sm = smoother(s.smooth_iterations, s.smooth_keep_edges);
                let it = s.smooth_iterations;
                self.spawn_undoable("Smoothing", "Smooth", move || {
                    sm.smooth(&mut mesh);
                    let analysis = Mesher::analyze(&mesh);
                    JobResult::Mesh { mesh, analysis, message: format!("Smoothed (strength {it})"), offsets: None }
                });
            }
            Tool::FillHoles => {
                let Some(mut mesh) = self.mesh.as_ref().map(|m| (*m.mesh).clone()) else { return };
                let (max_mm, keep_largest) = (s.fill_max_mm, s.fill_keep_largest);
                self.refresh_holes();
                // The holes the user chose (the size limit sets them until a hole is picked by
                // hand). Their order is the one the patch code finds in the same mesh.
                let chosen: Vec<usize> = self.holes.as_ref().map(|h| h.chosen()).unwrap_or_default();
                let filler = scancraft_mesh::HoleFiller::new(max_mm, keep_largest);
                let planned = chosen.len();
                // Distinguishes "nothing chosen" from a mesh that has no holes to choose.
                let no_holes = self.holes.as_ref().is_some_and(|h| h.holes.is_empty());
                // The message says the border stays open when the largest opening is not chosen.
                let border_kept = keep_largest && planned > 0 && !chosen.contains(&0);
                self.spawn_undoable("Filling holes", "Fill Holes", move || {
                    if planned == 0 {
                        return JobResult::NoChange(if mesh.triangles.is_empty() {
                            "No mesh to fill".into()
                        } else if no_holes {
                            "The mesh has no holes".into()
                        } else {
                            "No hole is marked to fill: click a hole in the view, or Fill all".into()
                        });
                    }
                    let report = filler.fill_indices(&mut mesh, &chosen);
                    if report.filled == 0 {
                        return JobResult::NoChange(if planned == 1 { "The hole could not be patched".to_string() } else { format!("None of the {planned} holes could be patched") });
                    }
                    mesh.recompute_normals();
                    let analysis = Mesher::analyze(&mesh);
                    let left = scancraft_mesh::HoleFiller::find_holes(&mesh).len();
                    let message = fill_holes_message(report.filled, planned.saturating_sub(report.filled), report.added_triangles, left, analysis.is_watertight, border_kept);
                    JobResult::Mesh { mesh, analysis, message, offsets: None }
                });
            }
            Tool::MakeSolid => {
                let input = self.solid_input();
                let names = input.passes_info().1;
                let keep_open: Vec<_> = self.solid_keep.iter().map(|s| s.to_mesh_site()).collect();
                let asked = keep_open.len();
                let job = SolidJob::from_settings(s, keep_open);
                let close_tunnels = job.config.surgery.is_some();
                // The summary belongs to the mesh it was made with: a failed run keeps the old
                // mesh, so it keeps the old summary; a successful one sets the new one.
                self.spawn_undoable("Making the solid", "Make Solid", move || match make_solid(input, job) {
                    Ok(solid) => {
                        let analysis = Mesher::analyze(&solid.mesh);
                        let mut message = solid_message(&solid.report, &analysis, &names, close_tunnels);
                        if asked > 0 {
                            // Count the sites that were actually cut: a stale mark (an orientation
                            // after the mark was set) cuts nothing and must not be claimed.
                            message.push_str(&kept_open_message(solid.report.keep_open_cut_sites, asked, solid.report.keep_open_no_axis));
                        }
                        let offsets = solid_offset_lines(&solid.report, &names);
                        JobResult::Mesh { mesh: solid.mesh, analysis, message, offsets: (!offsets.is_empty()).then_some(offsets) }
                    }
                    Err(e) => JobResult::Failed(e),
                });
            }
            Tool::Decimate => {
                let Some(mesh) = self.mesh.as_ref().map(|m| (*m.mesh).clone()) else { return };
                let ratio = s.decimate_ratio;
                self.spawn_undoable("Decimating", "Decimate", move || {
                    let before = mesh.triangles.len();
                    let out = Mesher::decimate(&mesh, ratio);
                    let analysis = Mesher::analyze(&out);
                    JobResult::Mesh { message: format!("Decimated {} → {} triangles", thousands(before), thousands(out.triangles.len())), mesh: out, analysis, offsets: None }
                });
            }
            Tool::Export(format) => {
                if s.export_path.trim().is_empty() {
                    self.say(Tone::Error, "Enter a file name");
                    return;
                }
                let path = self.export_target().display().to_string();
                let cloud = (!format.needs_mesh()).then(|| self.working_cloud());
                let mesh = self.mesh.as_ref().map(|m| (*m.mesh).clone());
                self.spawn_job("Exporting", move || {
                    if let Some(dir) = std::path::Path::new(&path).parent() {
                        if let Err(e) = std::fs::create_dir_all(dir) {
                            return JobResult::Failed(format!("Export failed: {} cannot be created: {e}", dir.display()));
                        }
                    }
                    let result = match (format, &cloud, &mesh) {
                        (ExportFormat::PlyCloud, Some(c), _) => scancraft_io::save_ply_binary(c, &path).map(|_| format!("Exported {} points to {path}", thousands(c.len()))),
                        (ExportFormat::PlyMesh, _, Some(m)) => scancraft_io::save_mesh_ply_binary(m, &path).map(|_| format!("Exported mesh to {path}")),
                        (ExportFormat::ObjMesh, _, Some(m)) => scancraft_io::save_mesh_obj(m, &path).map(|_| format!("Exported mesh to {path}")),
                        (ExportFormat::StlMesh, _, Some(m)) => scancraft_io::save_mesh_stl_binary(m, &path).map(|_| format!("Exported mesh to {path}")),
                        _ => return JobResult::Failed("Nothing to export".into()),
                    };
                    match result {
                        Ok(msg) => JobResult::Exported(msg),
                        Err(e) => JobResult::Failed(format!("Export failed: {e}")),
                    }
                });
                return;
            }
        }
        self.tool = None;
    }

    /// Adds dropped scan files (as imported passes) and project folders (their passes), one
    /// after another.
    pub fn queue_imports(&mut self, paths: Vec<std::path::PathBuf>) {
        self.pending_imports.extend(paths);
        self.next_import();
    }

    /// Opens a native file / folder dialog; its answer is handled by `poll_picker`.
    pub fn pick(&mut self, ctx: &egui::Context, purpose: crate::file_picker::PickPurpose) {
        use crate::file_picker::PickPurpose as P;
        let hint = match purpose {
            P::ImportScans => self.settings.import_path.clone(),
            P::AddProjects | P::AddProjectFolders => self.settings.add_project_path.clone(),
            P::OpenProject | P::OpenProjectFolder | P::SaveFolder | P::SaveBundle => self.settings.project_path.clone(),
            // A never-saved project: propose its name as one bundle file.
            P::SaveProjectAs => {
                let name = format!("{}.{}", self.project.name, scancraft_io::project::BUNDLE_EXTENSION);
                let dir = std::path::Path::new(self.settings.project_path.trim().trim_matches('"'));
                let dir = if dir.is_dir() { dir } else { dir.parent().unwrap_or(dir) };
                dir.join(name).display().to_string()
            }
            P::WorkRoot => self.prefs.work_root().display().to_string(),
            P::AiPackFolder => crate::ai_pack::effective_models_dir().parent().map(|d| d.display().to_string()).unwrap_or_default(),
            // Revo Scan keeps its projects (each with a marker_framework.mkf) under %APPDATA%.
            P::ImportMarkers => std::env::var_os("APPDATA")
                .map(|a| std::path::PathBuf::from(a).join("Revopoint").join("RevoScan6").join("Projects"))
                .filter(|d| d.is_dir())
                .map(|d| d.display().to_string())
                .unwrap_or_else(|| self.settings.import_path.clone()),
            P::ExportFile => {
                self.export_target().display().to_string()
            }
        };
        self.picker.open(ctx, purpose, &hint);
    }

    /// Opens the Save As… dialog a close or quit question asked for, once no other dialog is in
    /// the way. Called every frame: a save that ends in the job queue (`save_next_for_quit`) only
    /// sets the wish, since it has no window to ask from.
    pub fn try_open_save_as(&mut self, ctx: &egui::Context) {
        if self.awaiting_save_as && !self.picker.is_open() {
            self.pick(ctx, crate::file_picker::PickPurpose::SaveProjectAs);
        }
    }

    /// Acts on a dialog that has just closed: imports, opens, or fills in the chosen path.
    pub fn poll_picker(&mut self) {
        use crate::file_picker::PickPurpose as P;
        let Some(picked) = self.picker.poll() else { return };
        let Some(first) = picked.paths.first().cloned() else {
            // A Save As… for a close or quit was cancelled: nothing is saved, and the close or
            // quit it was for does not happen.
            if picked.purpose == P::SaveProjectAs {
                self.awaiting_save_as = false;
                self.pending_close = false;
                if self.save_all_queue.take().is_some() {
                    self.quit_confirmed = false;
                }
                self.say(Tone::Normal, "Not saved");
            }
            return;
        };
        match picked.purpose {
            P::ImportScans => {
                self.settings.import_path = first.display().to_string();
                self.queue_imports(picked.paths);
            }
            P::ImportMarkers => self.import_revo_markers(&first),
            P::AddProjects | P::AddProjectFolders => {
                self.settings.add_project_path = first.display().to_string();
                let (projects, others): (Vec<_>, Vec<_>) = picked.paths.into_iter().partition(|p| crate::storage::OpenTarget::of(p).is_some());
                if let Some(p) = others.first() {
                    self.say(Tone::Warning, format!("{} is not a ScanCraft project (.scancraft) or bundle (.scancraftz)", p.display()));
                }
                self.queue_imports(projects);
            }
            P::OpenProject | P::OpenProjectFolder => {
                if crate::storage::OpenTarget::of(&first).is_some() {
                    self.settings.project_path = first.display().to_string();
                    // The dialog has no parent window, so the app may have started something
                    // meanwhile: then it opens as soon as it is free instead of dropping the choice.
                    self.request_open(crate::storage::OpenRequest::Path(first));
                } else if first.is_dir() {
                    let why = scancraft_io::project::locate(&first).err().map(|e| e.to_string()).unwrap_or_default();
                    self.say(Tone::Warning, why);
                } else {
                    self.say(Tone::Warning, format!("{} is not a ScanCraft project (.scancraft) or bundle (.scancraftz)", first.display()));
                }
            }
            P::SaveFolder => self.settings.project_path = first.display().to_string(),
            P::SaveBundle | P::SaveProjectAs => {
                // An answer to a close or quit question that no longer stands (another tab was
                // shown, or the close was cancelled meanwhile): it is not a Save As from a card.
                if picked.purpose == P::SaveProjectAs && !self.awaiting_save_as {
                    return;
                }
                let ext = scancraft_io::project::BUNDLE_EXTENSION;
                let path = if scancraft_io::project::has_extension(&first, ext) { first } else { std::path::PathBuf::from(format!("{}.{ext}", first.display())) };
                self.settings.project_path = path.display().to_string();
                if picked.purpose == P::SaveProjectAs {
                    // The answer to a close or quit question: save there now; the save itself
                    // carries on with the close / quit it was asked for.
                    self.awaiting_save_as = false;
                    // The dialog has no parent window: something (Clean, Align, a capture) may
                    // have started meanwhile, and the save cannot run beside it.
                    if let Some(why) = self.tool_blocked(Tool::SaveProject) {
                        self.save_refused(format!("{why} · not saved"));
                        return;
                    }
                    self.save_project(path);
                }
            }
            P::WorkRoot => {
                // Open bundles keep their working folders under the old root, which crash
                // recovery goes on checking.
                self.prefs.set_work_root(first);
                self.save_prefs();
            }
            P::AiPackFolder => self.install_ai_pack_from(first),
            P::ExportFile => {
                // The format follows the chosen extension when it names one we write.
                let ext = first.extension().map(|e| e.to_string_lossy().to_ascii_lowercase());
                let current = self.settings.export_format;
                if ext.as_deref() != Some(current.extension()) {
                    if let Some(f) = ExportFormat::ALL.iter().find(|f| Some(f.extension()) == ext.as_deref() && f.needs_mesh() == current.needs_mesh()).or_else(|| ExportFormat::ALL.iter().find(|f| Some(f.extension()) == ext.as_deref())) {
                        self.set_export_format(*f);
                        if self.tool.is_some_and(|t| matches!(t, Tool::Export(_))) {
                            self.tool = Some(Tool::Export(*f));
                        }
                    }
                }
                self.settings.export_path = first.display().to_string();
                self.settings.export_path_chosen = true;
                self.settings.export_format_chosen = true;
            }
        }
    }

    /// Starts the next queued import once nothing else runs.
    fn next_import(&mut self) {
        if self.import_blocked().is_some() {
            return;
        }
        let Some(path) = self.pending_imports.pop_front() else { return };
        // Project folders, project files and bundles add their passes; anything else is a scan.
        if path.is_dir() || crate::storage::OpenTarget::of(&path).is_some() {
            self.add_project(path);
        } else {
            self.import_scan(path);
        }
    }

    pub fn poll_jobs(&mut self) {
        if let Some(ai) = self.ai_picking.as_mut() {
            let _ = ai.drain_decoded();
        }
        self.next_import();
        if self.can_edit() && self.tabs_held().is_none() {
            match self.pending_open.pop_front() {
                Some(crate::storage::OpenRequest::Path(p)) => self.open_project(p),
                Some(crate::storage::OpenRequest::Recover(d)) => self.recover_project(d),
                None => {}
            }
        }
        while let Ok(result) = self.job_rx.try_recv() {
            self.busy = None;
            // One job at a time: a result that arrives while an engine replacement is pending is
            // that job's (even a failed one has unloaded the engines already).
            if std::mem::take(&mut self.engine_replacement_pending) {
                self.finish_engine_replacement();
                // The job loaded the live engine under the epoch it just made stale.
                if std::mem::take(&mut self.engine_replacement_rewarm) {
                    self.ai_engine.warm_up_live();
                }
            }
            // The state before the job goes on the undo stack only if the job changed it: a job
            // that failed or changed nothing leaves the history as it was.
            if let Some(snapshot) = self.pending_undo.take().filter(|_| Self::changes_geometry(&result)) {
                self.record(snapshot);
            }
            match result {
                JobResult::Cleaned { passes, merged, message, decides_object } => {
                    let ids: Vec<u32> = passes.iter().map(|(id, _)| *id).collect();
                    self.apply_cleaned(passes, merged);
                    if decides_object {
                        self.mark_object_set(&ids);
                    }
                    self.say(Tone::Success, message);
                }
                JobResult::PlaneCut { cut, isolated, message, choose } => self.finish_plane_cut(cut, isolated, message, choose),
                JobResult::PlaneCutReady(start) => self.plane_cut_ready(*start),
                JobResult::NoChange(message) => self.say(Tone::Warning, message),
                JobResult::Mesh { mesh, analysis, message, offsets } => {
                    self.solid_offsets = offsets;
                    let g = self.generation();
                    self.mesh = Some(MeshLayer::new(mesh, analysis, g));
                    if let Some(m) = &mut self.merged {
                        m.layer.visible = false;
                    }
                    for p in &mut self.passes {
                        p.layer.visible = false;
                    }
                    self.selection = Some(Node::Mesh);
                    self.say(Tone::Success, message);
                }
                JobResult::Rebuilt { pass, points, keyframes, message } => {
                    let g = self.generation();
                    if let Some(p) = self.passes.iter_mut().find(|p| p.id == pass) {
                        // Object isolation and the tinted copy were made from the old surface; a Plane Cut
                        // still holds (what it removed stays removed), and so does an object the user set.
                        if p.edit.is_none() {
                            let points = project::display_points(points, &p.rgb_keyframes, &p.meta.transform);
                            let visible = p.layer.visible;
                            p.layer = CloudLayer::new(PointCloud::from_points(points), g);
                            p.layer.visible = visible;
                            let pitch = p.meta.scan_config.accuracy.point_pitch_mm();
                            let kf_key = p.tracker.try_lock().ok().filter(|t| !t.keyframes().is_empty()).map(|t| isolation::tracker_identity(&t, p.meta.table_cut.as_ref(), pitch));
                            p.mask = isolation::cache_with_keys(None, p.meta.table_cut, p.meta.object_set, kf_key, None, pitch);
                        }
                        p.keyframes = keyframes;
                    }
                    self.say(Tone::Success, message);
                }
                JobResult::Aligned { pass, method, alignment, check, placements, message } => self.show_preview(pass, method, alignment, check, placements, message),
                JobResult::Oriented(result, source) => self.show_orient(*result, source),
                JobResult::AlignedAll(outcome) => self.show_align_all(*outcome),
                JobResult::Refined(outcome) => self.show_refinement(*outcome),
                JobResult::Isolated { segmentation, picks } => {
                    let g = self.preview_generation();
                    if let Some(o) = self.object_picking.as_mut() {
                        let kept = segmentation.count(scancraft_fusion::SegmentLabel::Object);
                        let total = o.input.len();
                        o.set_result(segmentation, picks, g);
                        if o.current() {
                            let tone = if kept == 0 { Tone::Warning } else { Tone::Normal };
                            self.say(tone, format!("Object: {} of {} points · click to keep a cluster, Shift+click to leave one out", thousands(kept), thousands(total)));
                        }
                    }
                    // Picks made while it ran.
                    self.segment_picks();
                }
                JobResult::AiPrompted { pass, keyframe_index, mask, overlay } => {
                    let score = mask.iou_score;
                    let queued = if let Some(ai) = self.ai_picking.as_mut().filter(|a| a.pass == pass) {
                        ai.set_prompt_result(keyframe_index, mask, overlay);
                        ai.pending_reprompt.take()
                    } else {
                        None
                    };
                    self.refresh_ai_status();
                    if let Some(next_idx) = queued {
                        self.evaluate_keyframe_prompt(next_idx);
                    } else {
                        self.say(Tone::Normal, format!("SAM 2.1 mask updated (IoU {score:.2}) · run Propagate all when ready"));
                    }
                }
                JobResult::AiPropagated { pass, masks, labels, message } => {
                    let g = self.preview_generation();
                    let provider = self.ai_engine.provider_summary().unwrap_or_default();
                    if let Some(ai) = self.ai_picking.as_mut().filter(|a| a.pass == pass) {
                        ai.set_propagation_result(masks, labels, provider, g);
                    }
                    self.refresh_ai_status();
                    self.say(Tone::Success, message);
                }
                JobResult::AiPackUpdated { status, message, ok } => {
                    self.ai_status = status;
                    self.ai_startup_download = false;
                    self.say(if ok { Tone::Success } else { Tone::Warning }, message);
                }
                JobResult::Merged { cloud, passes, message } => {
                    // Meshing starts again from the new model.
                    self.invalidate_derived("New merged model");
                    let g = self.generation();
                    self.merged = Some(MergedLayer::new(cloud, g, passes, message.clone()));
                    for p in &mut self.passes {
                        p.layer.visible = false;
                    }
                    self.selection = Some(Node::Merged);
                    self.say(Tone::Success, message);
                }
                JobResult::Saved { path, name, message, store } => {
                    // Saved somewhere else: the tab moves there; the old place is let go (a
                    // bundle's old working folder removed).
                    if let Some(store) = store {
                        std::mem::replace(&mut self.project.store, store).close();
                    }
                    self.project.path = Some(path);
                    self.project.name = name;
                    self.project.saved_generation = self.next_generation;
                    self.project.proposed = None;
                    // Staged raw recordings moved into the project: the staging folder goes
                    // (it stays while one of them could not be moved).
                    if self.project.store.data_dir().is_some() {
                        if let Some(staging) = self.project.staging.take() {
                            if crate::app::staging_holds_raw(&staging) {
                                self.project.staging = Some(staging);
                            } else {
                                let _ = std::fs::remove_dir_all(&staging);
                            }
                        }
                    }
                    self.tool = None;
                    // Raw recordings that could not be moved into the project: the tab stays open
                    // (closing it would delete them) and the project counts as unsaved.
                    if let Some(staging) = self.project.staging.clone() {
                        self.pending_close = false;
                        if self.save_all_queue.take().is_some() {
                            self.quit_confirmed = false;
                        }
                        self.say(Tone::Error, format!("{message} · the raw recordings are still in {}: save again (to a drive with room) before closing", staging.display()));
                        continue;
                    }
                    self.say(Tone::Success, message);
                    if std::mem::take(&mut self.pending_close) {
                        self.close_active_tab();
                    }
                    if self.save_all_queue.is_some() {
                        self.save_next_for_quit();
                    }
                }
                JobResult::Opened(opened) => self.install_project(*opened),
                JobResult::Imported(scan) => self.install_imported(*scan),
                JobResult::AddedProject { name, passes } => self.install_added(name, passes),
                JobResult::Exported(message) => self.say(Tone::Success, message),
                JobResult::Failed(message) => {
                    // A failed save must not close the tab it was for, nor quit.
                    self.pending_close = false;
                    if self.save_all_queue.take().is_some() {
                        self.quit_confirmed = false;
                    }
                    if let Some(ai) = self.ai_picking.as_mut() {
                        ai.propagate_progress = None;
                        ai.propagate_cancel = None;
                        ai.pending_reprompt = None;
                    }
                    self.ai_startup_download = false;
                    self.say(Tone::Error, message)
                }
            }
        }
        self.follow_plane_cut_targets();
    }

    // ------------------------------------------------------------------ view

    /// Frames everything shown. During a capture on the robust extent (as the automatic framing
    /// does), so a far stray or a misplaced frame cannot shrink the object to a few pixels.
    pub fn fit_view(&mut self) {
        let bbox = if self.capture != Capture::Idle { self.robust_view_bbox().or_else(|| self.data_bbox()) } else { self.data_bbox() };
        match bbox {
            Some(b) => self.camera.fit_bounding_box(&b),
            None => {
                self.camera.target = glam::Vec3::new(0.0, 250.0, 0.0);
                self.camera.set_view_preset(CameraPreset::Isometric);
            }
        }
    }

    pub fn home_view(&mut self) {
        self.camera.set_view_preset(CameraPreset::Isometric);
        self.fit_view();
    }

    /// Keep the frame loop running while something is live.
    pub fn needs_repaint(&self) -> bool {
        self.stream_start.is_some() || self.capture != Capture::Idle || self.previewing || self.preview_starting || self.connecting || self.discovering || self.busy.is_some() || self.view_follow.easing()
    }

    /// Hardware safety: stop the device on exit, bounded so a wedged device cannot hang exit.
    pub fn shutdown(&mut self) {
        if let Some(task) = self.begin_shutdown(Arc::default()) {
            let _ = self.rt.block_on(async { tokio::time::timeout(SHUTDOWN_WAIT + REMOVE_WAIT, task).await });
        }
    }

    /// Starts what quitting has to do and may take seconds: every tab is closed (locks released
    /// at once), then in the background the scanner is stopped and let go (bounded by
    /// [`SHUTDOWN_WAIT`], so a wedged device cannot hang the quit) and the working folders are
    /// removed (the user saved or chose to quit without saving). `step` says what it is doing,
    /// for the window shown meanwhile. `None`: nothing to wait for.
    pub fn begin_shutdown(&mut self, step: Arc<std::sync::Mutex<&'static str>>) -> Option<tokio::task::JoinHandle<()>> {
        let mut staging = Vec::new();
        std::mem::take(&mut self.project.store).close();
        staging.extend(self.project.staging.take());
        for tab in &mut self.tabs {
            std::mem::take(&mut tab.project.store).close();
            staging.extend(tab.project.staging.take());
        }
        // Disconnects started earlier (`disconnect()`) are waited for too, inside the same bound.
        let pending = std::mem::take(&mut self.disconnecting);
        let conn = self.connection.take();
        let scanner = conn.is_some() || pending.iter().any(|h| !h.is_finished());
        if !scanner && staging.is_empty() {
            return None;
        }
        let say = move |s: &'static str| *step.lock().unwrap() = s;
        Some(self.rt.spawn(async move {
            if scanner {
                say("Stopping the scanner and closing the connection");
                let stop = async move {
                    for h in pending {
                        let _ = h.await;
                    }
                    if let Some(conn) = conn {
                        let mut dev = conn.device.lock().await;
                        let _ = dev.stop_scan().await;
                        let _ = dev.stop_preview().await;
                        let _ = dev.disconnect().await;
                    }
                };
                if tokio::time::timeout(SHUTDOWN_WAIT, stop).await.is_err() {
                    log::warn!("Scanner shutdown timed out; the device may still be streaming");
                }
            }
            if !staging.is_empty() {
                say("Removing the working files");
                let _ = tokio::task::spawn_blocking(move || staging.into_iter().for_each(|d| remove_staging(Some(d)))).await;
            }
        }))
    }
}

/// How long quitting waits for the working folders to be removed after the scanner stop.
pub(crate) const REMOVE_WAIT: Duration = Duration::from_secs(30);

/// How long quitting waits for the scanner's stop sequence (emitters off, streams closed): the USB
/// stop alone may wait up to 6 s for its reader threads, plus a few shell round trips.
pub(crate) const SHUTDOWN_WAIT: Duration = Duration::from_secs(8);

/// The raw recordings in the pass folders of `dir` (a staging folder): (path, size).
pub(crate) fn raw_files_in(dir: &std::path::Path) -> Vec<(std::path::PathBuf, u64)> {
    let mut files = Vec::new();
    for pass in std::fs::read_dir(dir).into_iter().flatten().flatten().filter(|e| e.file_name().to_string_lossy().starts_with("pass-")) {
        for f in std::fs::read_dir(pass.path()).into_iter().flatten().flatten() {
            if f.file_name().to_str().is_some_and(scancraft_io::capture::is_raw_stream_name) {
                files.push((f.path(), f.metadata().map(|m| m.len()).unwrap_or(0)));
            }
        }
    }
    files
}

/// Whether a staging folder still holds a raw recording.
pub(crate) fn staging_holds_raw(dir: &std::path::Path) -> bool {
    !raw_files_in(dir).is_empty()
}

/// Staging folders (`<working-folder root>/captures/<pid>-<ms>`) of ScanCraft processes that are
/// no longer running and that still hold raw recordings: scans of a project that was never
/// saved, left by a crash. (path, bytes of recordings)
pub fn orphaned_captures(roots: &[std::path::PathBuf]) -> Vec<(std::path::PathBuf, u64)> {
    let mut found = Vec::new();
    for root in roots {
        for e in std::fs::read_dir(root.join("captures")).into_iter().flatten().flatten() {
            let name = e.file_name().to_string_lossy().to_string();
            let Some(pid) = name.split('-').next().and_then(|p| p.parse::<u32>().ok()) else { continue };
            if pid == std::process::id() || scancraft_io::lock::process_alive(pid) {
                continue;
            }
            let files = raw_files_in(&e.path());
            if !files.is_empty() {
                found.push((e.path(), files.iter().map(|f| f.1).sum()));
            }
        }
    }
    found
}

/// Writes a pass's capture files (record, tracking log, calibration) next to its raw recording
/// (`CaptureLog::record_root`), in the background; with `wait`, once the recorders have written
/// everything out (a capture that just stopped).
pub(crate) fn write_capture_files(capture: crate::capture::SharedCapture, id: u32, wait: bool) {
    if !capture_files_wanted(&capture) {
        return;
    }
    std::thread::spawn(move || write_capture_files_now(&capture, id, wait));
}

/// Whether the pass's capture files have a folder to go to (it recorded raw streams).
fn capture_files_wanted(capture: &crate::capture::SharedCapture) -> bool {
    capture.lock().ok().is_some_and(|l| l.has_raw() && l.record_root.as_ref().is_some_and(|d| d.is_dir()))
}

/// Writes the pass's capture files right here (the scan worker does this when it ends, after the
/// frame it had queued has been logged).
pub(crate) fn write_capture_files_now(capture: &crate::capture::SharedCapture, id: u32, wait: bool) {
    let Some(dir) = capture.lock().ok().and_then(|l| l.record_root.clone().filter(|_| l.has_raw())) else { return };
    if wait {
        let stats = capture.lock().map(|l| l.recording_stats()).unwrap_or_default();
        scancraft_driver::recording::wait_finished(&stats, Duration::from_secs(30));
    }
    let Ok(mut log) = capture.lock() else { return };
    // Not into a folder that is gone (the tab was closed and its staging folder removed).
    if dir.is_dir() {
        if let Err(e) = crate::capture::write(&dir, id, &mut log) {
            log::warn!("capture record of pass {id}: {e}");
        }
    }
}

/// Removes a closed tab's staging folder (raw streams of a project that was never saved).
pub(crate) fn remove_staging(dir: Option<std::path::PathBuf>) {
    if let Some(dir) = dir {
        if let Err(e) = std::fs::remove_dir_all(&dir) {
            log::warn!("could not remove {}: {e}", dir.display());
        }
    }
}

/// How long a capture may look for its place before the status line says what to do.
const LOCATING_HINT_AFTER: std::time::Duration = std::time::Duration::from_secs(5);

impl ScanCraftApp {
    /// Starts the capture record session of pass `id` (see `crate::capture`) and returns what the
    /// scan worker logs into.
    fn begin_capture_record(&mut self, id: u32, scan_config: &ScanConfig, worker: &WorkerConfig, start: &crate::model::CaptureStart, continued: bool) -> Option<(crate::capture::SharedCapture, usize)> {
        let (device, capabilities) = match &self.connection {
            Some(c) => (Some(c.info.clone()), Some(c.capabilities.clone())),
            None => (None, None),
        };
        // A pass the mask cannot work in is captured unmasked: its record must not say masked (the
        // replay would then look for a mask that was never made).
        let live_ai_setting = self.live_ai.enabled.load(Ordering::Relaxed);
        let live_ai = live_ai_setting && worker.live_mask_off.is_none();
        let settings = serde_json::json!({
            "min_mm": worker.min_mm,
            "max_mm": worker.max_mm,
            "point_pitch_mm": worker.point_pitch_mm,
            "point_budget": self.settings.point_budget,
            "live_ai_segment": live_ai_setting,
            "live_mask_off": worker.live_mask_off.as_deref().filter(|_| live_ai_setting),
        });
        let pass = self.passes.iter_mut().find(|p| p.id == id)?;
        let tracker = format!("{:?}", project::tracker_config(scan_config, pass.meta.device.as_ref(), pass.meta.dense_marker_fusion));
        let capture = pass.meta.capture.get_or_insert_with(crate::capture::CaptureLog::shared).clone();
        let mut log = capture.lock().ok()?;
        let segment = log.begin(crate::capture::SessionStart {
            scan_config,
            device: device.as_ref(),
            capabilities: capabilities.as_ref(),
            settings,
            tracker: serde_json::Value::String(tracker),
            info: start.info.as_ref(),
            target: start.target.as_ref(),
            pass_dir: start.pass_dir.as_deref(),
            continued,
            // No start seeds the tracker with the project any more (old records still say true).
            seeded: false,
            live_ai,
            not_recorded: start.not_recorded.clone(),
        });
        log.drops = start.drops.clone();
        // The recording, as the project file names it (relative when inside the project).
        if let Some(raw) = log.record.raw_main.clone() {
            pass.meta.raw_recording = Some(if scancraft_io::fsutil::is_safe_relative(&raw) { format!("{}/{raw}", scancraft_io::project::pass_dir(id)) } else { raw });
        }
        drop(log);
        self.recording_dropped_seen = 0;
        self.recording_check = None;
        Some((capture, segment))
    }

    /// Ends the capture record session of the pass that just stopped, and writes its capture
    /// files next to its raw recording, so the recording folder describes itself even before
    /// the project is saved.
    fn end_capture_record(&mut self, pass: Option<u32>) {
        let Some(pass) = pass.and_then(|id| self.passes.iter().find(|p| p.id == id)) else { return };
        let Some(capture) = pass.meta.capture.clone() else { return };
        let id = pass.id;
        if let Ok(mut l) = capture.lock() {
            l.end();
        }
        // In the background: the recorders may still be flushing. The worker writes once more
        // when it has logged the frame it had queued, so no row is lost.
        write_capture_files(capture, id, true);
    }

    /// The pass takes its points, keyframes and frame count from its tracker and capture record
    /// (what the scan worker has processed so far).
    /// Returns false when the tracker was busy (a job holds it) and the points were not taken.
    fn take_tracker_state(&mut self, id: u32) -> bool {
        let mut locked = false;
        let visible_gen = self.next_generation + 1;
        let Some(pass) = self.passes.iter_mut().find(|p| p.id == id) else { return true };
        if let Ok(tracker) = pass.tracker.try_lock() {
            locked = true;
            let points = tracker.fused_points();
            pass.keyframes = KeyframeInfo::list(&tracker);
            if !pass.is_fixed() && pass.edit.is_none() {
                let pitch = pass.meta.scan_config.accuracy.point_pitch_mm();
                let kf_key = (!tracker.keyframes().is_empty()).then(|| isolation::tracker_identity(&tracker, pass.meta.table_cut.as_ref(), pitch));
                isolation::set_pass_keys(&pass.mask, kf_key, None, pitch);
            }
            drop(tracker);
            let points = project::display_points(points, &pass.rgb_keyframes, &pass.meta.transform);
            let visible = pass.layer.visible;
            pass.layer = CloudLayer::new(PointCloud::from_points(points), visible_gen);
            pass.layer.visible = visible;
            self.next_generation = visible_gen;
        }
        // The frames the worker processed (what capture.json and tracking.csv count), not the
        // updates that carried new points.
        if let Some(n) = pass.meta.capture.as_ref().and_then(|c| c.lock().ok().map(|l| l.record.total_frames().processed)).filter(|n| *n > pass.frames as u64) {
            pass.frames = n as _;
        }
        locked
    }

    /// Refreshes the stopped passes whose scan worker has ended (`only` limits it to one). A pass
    /// whose tracker is busy stays listed and is tried again on the next call.
    fn refresh_pending_final(&mut self, only: Option<u32>) {
        let ids: Vec<u32> = self.pending_final.iter().copied().filter(|id| only.map_or(true, |o| o == *id)).collect();
        for id in ids {
            if self.active_pass == Some(id) {
                // Continued meanwhile: the new capture owns the pass.
                self.pending_final.remove(&id);
            } else if self.scan_workers.running(id) == 0 && self.refresh_finished_pass(id) {
                self.pending_final.remove(&id);
            }
        }
    }

    /// The scan worker of a stopped capture has ended: the pass takes the last frame it processed
    /// (Stop snapshots the tracker before that frame is in), and the status line says so.
    fn refresh_finished_pass(&mut self, id: u32) -> bool {
        let before = self.passes.iter().find(|p| p.id == id).map(|p| p.layer.len());
        let taken = self.take_tracker_state(id);
        let after = self.passes.iter().find(|p| p.id == id).map(|p| p.layer.len());
        self.next_generation += 1;
        if let (Some(b), Some(a)) = (before, after) {
            if a != b && self.status.starts_with("Capture stopped · ") {
                self.say(Tone::Normal, format!("Capture stopped · {}", point_count(a)));
            }
        }
        taken
    }

    /// Brings the app back to idle after a capture ended, whether the user stopped it or the
    /// stream ended by itself (`ScanStopped`, `ScanWorkerEnded`): the pass takes its model and
    /// frame list from its tracker (updates still in flight were dropped with the channel), an
    /// empty pass is dropped unless it recorded its raw streams, and the project counts as
    /// changed. Returns the pass's point count and whether an empty pass was kept for its
    /// recording; the caller says what happened.
    fn finish_capture(&mut self) -> (usize, bool) {
        self.capture = Capture::Idle;
        self.capture_mode = None;
        self.updates = None;
        self.overlay = None;
        self.rates = None;
        // Nothing is matched once the capture is over.
        for m in self.passes.iter_mut().flat_map(|p| p.markers.iter_mut()) {
            m.matched = false;
        }
        self.fps.clear();
        self.tracking = None;
        let finished = self.active_pass.take();
        self.active_segment = None;
        self.end_capture_record(finished);
        // Updates still in flight were dropped with the channel: take the pass's model and frame
        // list from its tracker so the two agree. A worker that still runs logs one more frame
        // (the one it had queued): the pass is refreshed again when it ends.
        if let Some(id) = finished {
            self.take_tracker_state(id);
        }
        let points = finished.and_then(|id| self.passes.iter().find(|p| p.id == id)).map(|p| p.layer.len()).unwrap_or(0);
        // A pass that caught nothing is not kept, unless it recorded its raw streams: that
        // recording is what re-running the tracking offline needs. It stays as an unplaced pass,
        // out of the merge, so the next pass can be the reference.
        let recorded = |p: &ScanPass| p.meta.capture.as_ref().and_then(|c| c.lock().ok().map(|l| l.has_raw() && (l.raw_bytes() > 0 || l.recording_stats().iter().any(|s| s.max_queued_bytes.load(Ordering::Relaxed) > 0)))).unwrap_or(false);
        let mut kept_empty = false;
        if let Some(pass) = finished.and_then(|id| self.passes.iter_mut().find(|p| p.id == id)).filter(|p| p.layer.len() == 0) {
            if recorded(pass) {
                kept_empty = true;
                pass.meta.alignment = AlignState::Unaligned;
                pass.meta.included = false;
            }
        }
        self.passes.retain(|p| p.layer.len() > 0 || Some(p.id) != finished || kept_empty);
        // What the start hid for the new pass stays hidden (the user shows it again when wanted),
        // unless the pass is gone or kept without points for its raw recording: then the view is
        // as it was before the capture (an empty pass alone would leave the view empty).
        if let Some(hidden) = self.hidden_for_capture.take() {
            if kept_empty || !finished.is_some_and(|id| self.passes.iter().any(|p| p.id == id)) {
                if hidden.merged {
                    if let Some(m) = &mut self.merged {
                        m.layer.visible = true;
                    }
                }
                if hidden.mesh {
                    if let Some(m) = &mut self.mesh {
                        m.visible = true;
                    }
                }
                for p in self.passes.iter_mut().filter(|p| hidden.passes.contains(&p.id)) {
                    p.layer.visible = true;
                }
            }
        }
        self.reveal_something(false);
        // A pass set aside as empty (or dropped) takes no late frame: it would be a pass with
        // points that the merge ignores and nothing placed.
        if let Some(id) = finished.filter(|id| !kept_empty && self.scan_workers.running(*id) > 0 && self.passes.iter().any(|p| p.id == *id)) {
            self.pending_final.insert(id);
        }
        // A capture changes the project (also one that caught no point).
        self.next_generation += 1;
        // Frames the result, unless the user moved the view during the capture.
        self.view_after_capture();
        (points, kept_empty)
    }
}

/// Record colour as the Scan Setup shows it.
#[derive(Clone, Debug, PartialEq)]
pub struct ColourState {
    pub on: bool,
    /// Why the toggle cannot be changed (the reason is shown on it), if it cannot.
    pub fixed: Option<String>,
}

/// The segments of a capture record whose fixed settings (scan mode, tracking, object, colour,
/// motion, pitch) disagree with the first segment's: one line per differing segment. `None` when
/// they all agree (or there is only one).
pub fn mixed_segments(segments: &[scancraft_io::capture::CaptureSegment]) -> Option<Vec<String>> {
    let fixed = |v: &serde_json::Value| -> Vec<serde_json::Value> {
        ["light", "tracking", "object", "color_texture", "turntable_mode", "accuracy"].iter().map(|k| v.get(*k).cloned().unwrap_or(serde_json::Value::Null)).collect()
    };
    let first = fixed(&segments.first()?.scan_config);
    let lines: Vec<String> = segments
        .iter()
        .enumerate()
        .skip(1)
        .filter(|(_, s)| fixed(&s.scan_config) != first)
        .map(|(i, s)| {
            let name = |k: &str| s.scan_config.get(k).and_then(|v| v.as_str()).unwrap_or("?").to_string();
            format!("Session {}: {} · {} · {}", i + 1, name("light"), name("tracking"), name("object"))
        })
        .collect();
    (!lines.is_empty()).then_some(lines)
}

trait LowercaseFirst {
    fn to_lowercase_first(&self) -> String;
}

impl LowercaseFirst for str {
    fn to_lowercase_first(&self) -> String {
        let mut chars = self.chars();
        chars.next().map(|c| c.to_lowercase().collect::<String>() + chars.as_str()).unwrap_or_default()
    }
}

impl LowercaseFirst for String {
    fn to_lowercase_first(&self) -> String {
        self.as_str().to_lowercase_first()
    }
}

/// A line the Scan Setup shows after a change moved something.
#[derive(Clone, Debug, PartialEq)]
pub struct SetupNotice {
    pub text: String,
    /// Offer Reset (back to the preset's exposure and gain).
    pub reset: bool,
}

/// What a Stop leaves for the Scan card's strip (R16): the pass just captured, or the marker map
/// a map capture stored (it adds no pass).
#[derive(Clone, Debug, PartialEq)]
pub struct LastCapture {
    pub pass: Option<u32>,
    pub map: Option<MapResult>,
}

/// A stored marker map, as the strip shows it after a map capture (R13).
#[derive(Clone, Debug, PartialEq)]
pub struct MapResult {
    pub name: String,
    pub markers: usize,
    /// Refine RMS before and after, mm (`None` for a map that was not refined).
    pub rms_mm: Option<(f32, f32)>,
    pub usable: bool,
}

/// The settings a continued pass is captured with: its own fixed fields (scan mode, tracking,
/// object, colour, motion, pitch), the current adjustable ones (exposure, gain, laser settings).
pub fn continued_config(pass: &ScanConfig, current: &ScanConfig) -> ScanConfig {
    ScanConfig {
        light: pass.light,
        tracking: pass.tracking,
        object: pass.object,
        color_texture: pass.color_texture,
        turntable_mode: pass.turntable_mode,
        accuracy: pass.accuracy,
        ..current.clone()
    }
}

/// Added to the status line when a new pass's start hid the rest (`hide_for_new_pass`).
const HIDDEN_WHILE_SCANNING: &str = " · earlier passes hidden while scanning; show them with the eye in the browser";
/// Added to the status line when a pass that starts in the project frame hid the passes not
/// placed (`hide_for_new_pass`).
const UNPLACED_HIDDEN_WHILE_SCANNING: &str = " · unaligned passes hidden while scanning; show them with the eye in the browser";

/// What a capture's start hid so its new pass is seen alone.
#[derive(Clone, Debug, Default)]
struct HiddenForCapture {
    merged: bool,
    mesh: bool,
    passes: Vec<u32>,
}

/// The status line after the optional mem4 download: a failure is a note about the optional
/// models, never the live warning (live tracking runs on mem2).
fn mem4_result_message(status: &crate::ai_pack::AiPackStatus) -> String {
    if let Some(why) = &status.optional_models_error {
        format!("Optional mem4 models missing: {why}")
    } else if status.mem4_models_ready {
        format!("Optional 512 px mem4 AI models verified ({:.0} MB total)", status.total_mb())
    } else {
        "Downloaded archive did not install the verified 512 px mem4 models".to_string()
    }
}

/// The status line after a full AI download: ready or not, and which live models are missing.
fn download_result_message(status: &crate::ai_pack::AiPackStatus) -> (bool, String) {
    if !status.ready {
        return (false, "Downloaded files did not complete the AI model checks".to_string());
    }
    match &status.live_models_error {
        Some(why) => (
            true,
            format!(
                "AI models ready, but the fast 512 px live models are missing ({why}). Live masking uses the slower 1024 px model; install the 512 px live models again later from the AI dialog."
            ),
        ),
        None => (true, format!("AI models verified and ready ({:.0} MB)", status.total_mb())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::alignment::{self, EdgeChange, RefineOutcome};
    use crate::project::PassMarker;
    use glam::{Vec2, Vec3};
    use scancraft_align::{Alignment, Quality, Verdict};
    use scancraft_io::capture::ColorPairing;
    use scancraft_core::{Mesh, Point3D, Transform};

    fn app() -> ScanCraftApp {
        let rt = Arc::new(Runtime::new().unwrap());
        ScanCraftApp::new(rt, StartConnection::None, None)
    }

    #[test]
    fn high_detail_laser_passes_mesh_finer_until_the_user_chooses() {
        use scancraft_driver::{AccuracyPreset, LightSource};
        let laser = |light, accuracy| ScanConfig { light, accuracy, ..ScanConfig::default() };
        let fine = laser(LightSource::SingleLine, AccuracyPreset::HighDetail);
        let cross = laser(LightSource::CrossLines, AccuracyPreset::HighDetail);
        assert_eq!(mesh_detail_defaults([&fine, &cross]), (0.35, 2));
        assert_eq!(mesh_detail_defaults([&laser(LightSource::CrossLines, AccuracyPreset::Standard)]), (0.7, 4), "Standard laser passes keep the generic mesh");
        assert_eq!(mesh_detail_defaults([&fine, &laser(LightSource::FullFieldHd, AccuracyPreset::HighDetail)]), (0.7, 4), "a mix keeps the generic mesh");
        assert_eq!(mesh_detail_defaults([&ScanConfig::default()]), (0.7, 4), "imported scans");
        assert_eq!(mesh_detail_defaults(std::iter::empty::<&ScanConfig>()), (0.7, 4));

        let mut app = app();
        app.settings.mc_cell_mm = 1.5;
        app.follow_mesh_detail_defaults();
        assert_eq!((app.settings.mc_cell_mm, app.settings.mesh_auto_smooth), (0.7, 4), "follows the passes while not chosen");
        app.settings.mc_cell_mm = 1.5;
        app.settings.mesh_detail_chosen = true;
        app.follow_mesh_detail_defaults();
        assert_eq!(app.settings.mc_cell_mm, 1.5, "a value the user chose is kept");
    }

    fn found(model: &str, transport: DeviceTransport) -> DiscoveredDevice {
        DiscoveredDevice {
            driver_id: "x".into(),
            model_name: model.into(),
            serial_number: "SECRET-SERIAL".into(),
            available_transports: vec![transport.clone()],
            selected_transport: transport,
        }
    }

    #[test]
    fn connect_text_picks_the_first_matching_device_case_insensitively() {
        let mut app = app();
        app.discovered = vec![
            found("Scanner A", DeviceTransport::WiFi { ip: "10.0.0.2".into(), control_port: 80, data_port: 1, imu_port: 2 }),
            found("Scanner B", DeviceTransport::Usb { vid: 1, pid: 2, serial: None, control_interface: 0, stream_endpoint: 0 }),
            found("ScanCraft Virtual Pro 3D", DeviceTransport::Virtual { name: "sim".into() }),
        ];
        assert_eq!(app.find_discovered("USB"), Some(1));
        assert_eq!(app.find_discovered("scanner"), Some(0));
        assert_eq!(app.find_discovered("virtual"), Some(2));
        assert_eq!(app.find_discovered("nothing"), None);
        app.connect_discovered_matching("nothing");
        assert!(!app.connecting && app.status.contains("No discovered scanner matches"));
        app.connect_discovered_matching("usb");
        assert_eq!(app.selected_discovered, 1);
        assert!(app.connecting);
        assert!(!app.status.contains("SECRET"));
    }

    /// A simulator whose disconnect takes a while and then sets a flag.
    struct SlowDisconnect {
        inner: scancraft_driver::MockDevice,
        done: Arc<std::sync::atomic::AtomicBool>,
    }

    #[async_trait::async_trait]
    impl scancraft_driver::ScannerDevice for SlowDisconnect {
        fn info(&self) -> &scancraft_driver::DeviceInfo {
            self.inner.info()
        }
        fn capabilities(&self) -> &scancraft_driver::ScannerCapabilities {
            self.inner.capabilities()
        }
        async fn start_preview(&mut self) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::PreviewFrame>, scancraft_driver::DriverError> {
            self.inner.start_preview().await
        }
        async fn stop_preview(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.stop_preview().await
        }
        async fn start_scan(&mut self, c: &ScanConfig) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::SensorFrame>, scancraft_driver::DriverError> {
            self.inner.start_scan(c).await
        }
        async fn pause_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.pause_scan().await
        }
        async fn resume_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.resume_scan().await
        }
        async fn stop_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.stop_scan().await
        }
        fn imu_stream(&mut self) -> Option<tokio::sync::broadcast::Receiver<scancraft_core::ImuSample>> {
            self.inner.imu_stream()
        }
        async fn set_parameter(&mut self, p: scancraft_driver::DeviceParam) -> Result<(), scancraft_driver::DriverError> {
            self.inner.set_parameter(p).await
        }
        async fn disconnect(&mut self) -> Result<(), scancraft_driver::DriverError> {
            tokio::time::sleep(Duration::from_millis(600)).await;
            self.done.store(true, std::sync::atomic::Ordering::SeqCst);
            Ok(())
        }
    }

    /// A simulator with chosen capabilities that notes every parameter it is sent.
    struct ParamLog {
        inner: scancraft_driver::MockDevice,
        capabilities: scancraft_driver::ScannerCapabilities,
        sent: Arc<std::sync::Mutex<Vec<scancraft_driver::DeviceParam>>>,
    }

    #[async_trait::async_trait]
    impl scancraft_driver::ScannerDevice for ParamLog {
        fn info(&self) -> &scancraft_driver::DeviceInfo {
            self.inner.info()
        }
        fn capabilities(&self) -> &scancraft_driver::ScannerCapabilities {
            &self.capabilities
        }
        async fn start_preview(&mut self) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::PreviewFrame>, scancraft_driver::DriverError> {
            self.inner.start_preview().await
        }
        async fn stop_preview(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.stop_preview().await
        }
        async fn start_scan(&mut self, c: &ScanConfig) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::SensorFrame>, scancraft_driver::DriverError> {
            self.inner.start_scan(c).await
        }
        async fn pause_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.pause_scan().await
        }
        async fn resume_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.resume_scan().await
        }
        async fn stop_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.stop_scan().await
        }
        fn imu_stream(&mut self) -> Option<tokio::sync::broadcast::Receiver<scancraft_core::ImuSample>> {
            self.inner.imu_stream()
        }
        async fn set_parameter(&mut self, p: scancraft_driver::DeviceParam) -> Result<(), scancraft_driver::DriverError> {
            self.sent.lock().unwrap().push(p);
            Ok(())
        }
        async fn disconnect(&mut self) -> Result<(), scancraft_driver::DriverError> {
            Ok(())
        }
    }

    /// An app connected to a [`ParamLog`] whose Full-field HD takes exposure as `control`, capturing.
    fn capturing_with(control: scancraft_driver::CameraControl) -> (ScanCraftApp, Arc<std::sync::Mutex<Vec<scancraft_driver::DeviceParam>>>) {
        let mut app = app();
        let inner = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "params".into() });
        use scancraft_driver::ScannerDevice as _;
        let info = inner.info().clone();
        let mut capabilities = inner.capabilities().clone();
        capabilities.camera_control = vec![(scancraft_driver::LightSource::FullFieldHd, control)];
        let sent = Arc::new(std::sync::Mutex::new(Vec::new()));
        let device: crate::model::SharedDevice = Arc::new(tokio::sync::Mutex::new(Box::new(ParamLog { inner, capabilities: capabilities.clone(), sent: sent.clone() })));
        app.connection = Some(Connection { device, info, capabilities, driver_id: "test".into() });
        app.scan_config.light = scancraft_driver::LightSource::FullFieldHd;
        app.capture = Capture::Running;
        (app, sent)
    }

    fn settle(app: &ScanCraftApp) {
        app.rt.block_on(async { tokio::time::sleep(Duration::from_millis(200)).await });
    }

    #[test]
    fn camera_changes_during_a_usb_scan_wait_for_the_next_start() {
        use scancraft_driver::DeviceParam;
        let (mut app, sent) = capturing_with(scancraft_driver::CameraControl::NextStart);
        app.change_camera(DeviceParam::DepthExposure(8000));
        app.change_camera(DeviceParam::DepthGain(4));
        settle(&app);
        assert!(sent.lock().unwrap().is_empty(), "sent during a USB scan: {:?}", sent.lock().unwrap());
        // Kept for the next start, which sends them in its setup.
        assert_eq!((app.scan_config.depth_exposure_us, app.scan_config.depth_gain), (8000, 4));
        assert!(app.scan_config.camera_override && !app.camera_from_preset);
    }

    /// A dragged slider changes the exposure every UI frame: only a few writes reach the scanner,
    /// in order, the newest value last; a gain set in the same frame does not wait for them.
    #[test]
    fn a_dragged_slider_sends_few_ordered_writes_ending_with_the_newest_value() {
        use scancraft_driver::DeviceParam;
        let (mut app, sent) = capturing_with(scancraft_driver::CameraControl::Live);
        let start = Instant::now();
        for i in 0..60u32 {
            app.change_camera(DeviceParam::DepthExposure(3000 + i * 35));
            if i == 0 {
                app.change_camera(DeviceParam::DepthGain(2));
            }
            std::thread::sleep(Duration::from_millis(16));
        }
        let dragged = start.elapsed();
        app.rt.block_on(async { tokio::time::sleep(crate::param_sender::MIN_INTERVAL * 2).await });
        let got = sent.lock().unwrap().clone();
        let exposures: Vec<u32> = got.iter().filter_map(|p| if let DeviceParam::DepthExposure(us) = p { Some(*us) } else { None }).collect();
        assert!(exposures.first().is_some_and(|&us| us < 3000 + 10 * 35), "the first change goes (almost) at once: {got:?}");
        assert_eq!(exposures.last(), Some(&(3000 + 59 * 35)), "the newest value last: {got:?}");
        assert!(exposures.windows(2).all(|w| w[0] < w[1]), "in order: {exposures:?}");
        let most = (dragged.as_millis() / crate::param_sender::MIN_INTERVAL.as_millis()) as usize + 2;
        assert!(exposures.len() <= most, "{} writes for a {dragged:?} drag (at most {most}): {exposures:?}", exposures.len());
        assert_eq!(got.iter().filter(|p| matches!(p, DeviceParam::DepthGain(2))).count(), 1, "{got:?}");
        let gain_at = got.iter().position(|p| matches!(p, DeviceParam::DepthGain(_))).unwrap();
        assert!(gain_at <= 1, "the gain does not wait for the exposure's interval: {got:?}");
    }

    /// A value held back by the send interval when the capture stops is dropped: it would reach
    /// the idle scanner after Stop as a write the capture never made (over USB with live exposure,
    /// the idle path's `0x488 1` / `0x911`).
    #[test]
    fn a_camera_value_waiting_at_stop_is_not_sent_afterwards() {
        use scancraft_driver::DeviceParam;
        let (mut app, sent) = capturing_with(scancraft_driver::CameraControl::Live);
        app.change_camera(DeviceParam::DepthExposure(4000));
        settle(&app);
        // Within the interval: this one waits.
        app.change_camera(DeviceParam::DepthExposure(4500));
        app.stop_scan();
        app.rt.block_on(async { tokio::time::sleep(crate::param_sender::MIN_INTERVAL * 2).await });
        let got = sent.lock().unwrap().clone();
        assert_eq!(got.len(), 1, "only the value sent during the capture: {got:?}");
        assert!(matches!(got[0], DeviceParam::DepthExposure(4000)), "{got:?}");
        // Kept for the next start.
        assert_eq!(app.scan_config.depth_exposure_us, 4500);
    }

    #[test]
    fn camera_changes_during_a_wifi_scan_are_sent_at_once() {
        use scancraft_driver::DeviceParam;
        let (mut app, sent) = capturing_with(scancraft_driver::CameraControl::Live);
        app.change_camera(DeviceParam::DepthExposure(8000));
        settle(&app);
        assert_eq!(sent.lock().unwrap().len(), 1);
        assert!(matches!(sent.lock().unwrap()[0], DeviceParam::DepthExposure(8000)));
        // Nothing is sent while idle: the start takes the value.
        app.capture = Capture::Idle;
        app.change_camera(DeviceParam::DepthGain(3));
        settle(&app);
        assert_eq!(sent.lock().unwrap().len(), 1);
        assert_eq!(app.scan_config.depth_gain, 3);
    }

    /// Every text the camera controls draw for `app`, headless.
    fn camera_control_texts(app: &mut ScanCraftApp) -> Vec<String> {
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(400.0, 600.0));
        let mut out = None;
        for _ in 0..2 {
            out = Some(crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
                crate::ui_panels::camera_controls(app, ui);
            }));
        }
        fn texts(shape: &egui::Shape, out: &mut Vec<String>) {
            match shape {
                egui::Shape::Text(t) => out.push(t.galley.text().to_string()),
                egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
                _ => {}
            }
        }
        let mut found = Vec::new();
        for clipped in &out.unwrap().shapes {
            texts(&clipped.shape, &mut found);
        }
        found
    }

    #[test]
    fn the_camera_view_says_when_exposure_applies_over_usb() {
        let (mut app, _) = capturing_with(scancraft_driver::CameraControl::NextStart);
        let shown = camera_control_texts(&mut app);
        assert!(shown.iter().any(|t| t == "Gain"), "the sliders stay: {shown:?}");
        assert!(shown.iter().any(|t| t.contains("apply when the next scan starts")), "{shown:?}");
        // Idle: the sliders set the next start anyway, nothing to say.
        app.capture = Capture::Idle;
        let shown = camera_control_texts(&mut app);
        assert!(!shown.iter().any(|t| t.contains("next scan starts")), "{shown:?}");

        // A mode that keeps its preset over USB shows no sliders, and says why.
        let why = "Over USB, the laser exposure stays at the preset (no automatic exposure).";
        let (mut app, _) = capturing_with(scancraft_driver::CameraControl::Preset { why: why.into() });
        let shown = camera_control_texts(&mut app);
        assert!(!shown.iter().any(|t| t == "Gain"), "sliders that do nothing: {shown:?}");
        assert!(shown.iter().any(|t| t == "Preset") && shown.iter().any(|t| t == why), "{shown:?}");
    }

    #[test]
    fn camera_control_follows_the_chosen_light_source() {
        let (mut app, _) = capturing_with(scancraft_driver::CameraControl::NextStart);
        assert_eq!(app.camera_control(), scancraft_driver::CameraControl::NextStart);
        app.scan_config.light = scancraft_driver::LightSource::CrossLines;
        assert_eq!(app.camera_control(), scancraft_driver::CameraControl::Live, "not listed = live");
        app.connection = None;
        assert_eq!(app.camera_control(), scancraft_driver::CameraControl::Live);
    }

    #[test]
    fn shutdown_waits_for_a_disconnect_that_is_still_running() {
        let mut app = app();
        let done = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let inner = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "slow".into() });
        use scancraft_driver::ScannerDevice as _;
        let (info, capabilities) = (inner.info().clone(), inner.capabilities().clone());
        let device: crate::model::SharedDevice = Arc::new(tokio::sync::Mutex::new(Box::new(SlowDisconnect { inner, done: done.clone() })));
        app.connection = Some(Connection { device, info, capabilities, driver_id: "test".into() });
        app.disconnect();
        assert_eq!(app.disconnecting.len(), 1);
        assert!(!done.load(std::sync::atomic::Ordering::SeqCst));
        app.shutdown();
        assert!(done.load(std::sync::atomic::Ordering::SeqCst), "shutdown returned before the stop sequence ended");
    }

    #[test]
    fn finished_disconnect_handles_are_dropped_when_a_new_one_is_added() {
        let mut app = app();
        let h = app.rt.spawn(async {});
        app.rt.block_on(async { tokio::time::sleep(Duration::from_millis(50)).await });
        app.disconnecting.push(h);
        let device = Arc::new(tokio::sync::Mutex::new(Box::new(scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "m".into() })) as Box<dyn scancraft_driver::ScannerDevice>));
        let (info, capabilities) = {
            let d = app.rt.block_on(device.lock());
            (d.info().clone(), d.capabilities().clone())
        };
        app.connection = Some(Connection { device, info, capabilities, driver_id: "test".into() });
        app.disconnect();
        assert_eq!(app.disconnecting.len(), 1);
    }

    /// Test apps keep their working folders out of the user's real work root: a test that saved
    /// a bundle left a working folder there on every run, which the next real start offered in
    /// the Recover question (Windows check 2026-12-04, finding B).
    #[test]
    fn test_apps_keep_working_folders_out_of_the_real_work_root() {
        let real = scancraft_io::workdir::default_root();
        for app in [app(), ScanCraftApp::new(Arc::new(Runtime::new().unwrap()), StartConnection::None, None)] {
            let root = app.prefs.work_root();
            assert!(!root.starts_with(&real), "a test app works in {}", root.display());
            assert!(root.starts_with(std::env::temp_dir()), "{}", root.display());
        }
    }

    /// Windows asked to close the app while an operation ran: the note shows next to the
    /// operation's label (the status line shows only the label while busy) and stays with its
    /// result message (which replaced a plain status message at once: Windows check 2026-12-04).
    #[test]
    fn a_close_windows_asked_for_during_an_operation_shows_beside_the_label_and_with_the_result() {
        let mut app = app();
        app.busy = Some("Making the solid".into());
        app.say(Tone::Normal, "Making the solid");
        app.tell_close_waits_for_operation();
        let line = crate::ui_shell::status_text(&app);
        assert_eq!(line, "Making the solid… · Windows asked to close ScanCraft · quit when making the solid is done");
        // The job ends: its result message carries the note, as a warning, once.
        app.busy = None;
        app.say(Tone::Success, "Solid of 10 triangles");
        app.settle_session_note();
        let line = crate::ui_shell::status_text(&app);
        assert!(line.starts_with("Solid of 10 triangles · Windows asked to close ScanCraft"), "{line}");
        assert_eq!(app.tone, Tone::Warning);
        app.say(Tone::Normal, "Next");
        app.settle_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Next", "shown once");
    }

    /// A logoff that Windows cancelled (`WM_ENDSESSION` FALSE) wants nothing any more: the note
    /// "quit when … is done" goes at once, and the operation's result is a plain message (it
    /// stayed amber for the rest of the operation and came back with the result: review finding).
    #[test]
    fn a_cancelled_logoff_drops_the_session_end_note() {
        let mut app = app();
        app.busy = Some("Making the solid".into());
        app.tell_close_waits_for_operation();
        assert!(crate::ui_shell::status_text(&app).contains("Windows asked to close ScanCraft"));
        app.drop_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Making the solid…", "the logoff was cancelled");
        app.busy = None;
        app.say(Tone::Success, "Solid of 10 triangles");
        app.settle_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Solid of 10 triangles");
        assert_eq!(app.tone, Tone::Success, "no warning tone either");
    }

    /// The note goes with the last message of the frame in which the operation ended: a save that
    /// closes its tab says "Saved …" and then "Closed …", which hid the note at once (review
    /// finding).
    #[test]
    fn the_session_end_note_goes_with_the_last_message_of_the_frame_the_operation_ended_in() {
        let mut app = app();
        app.busy = Some("Saving".into());
        app.tell_close_waits_for_operation();
        app.settle_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Saving… · Windows asked to close ScanCraft · quit when saving is done");
        // The frame the save ends in.
        app.busy = None;
        app.say(Tone::Success, "Saved Part");
        app.say(Tone::Normal, "Closed Part");
        app.settle_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Closed Part · Windows asked to close ScanCraft · quit when saving is done");
        assert_eq!(app.tone, Tone::Warning);
        // Shown once.
        app.settle_session_note();
        app.say(Tone::Normal, "Next");
        app.settle_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Next");
    }

    /// An operation that ends without a message (Plane Cut's start job after the user switched
    /// tools) drops the note: it was kept and later shown beside another operation's label,
    /// naming the old one (review finding).
    #[test]
    fn an_operation_that_ends_without_a_message_drops_the_session_end_note() {
        let mut app = app();
        app.busy = Some("Finding the table".into());
        app.tell_close_waits_for_operation();
        app.settle_session_note();
        // A message said while the operation still ran (a click in the panels) is not its result.
        app.say(Tone::Normal, "Pass 2 hidden");
        app.busy = None;
        app.settle_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Pass 2 hidden");
        app.busy = Some("Merging".into());
        assert_eq!(crate::ui_shell::status_text(&app), "Merging…", "the note named the operation that ended");
        app.busy = None;
        app.say(Tone::Success, "Merged");
        app.settle_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Merged");
    }

    /// Queued work keeps the session-end note: with several dropped files the note was shown for
    /// one frame with the first file's result and then replaced by the next import's label, so
    /// nothing told the user to quit for the rest of the batch (review finding).
    #[test]
    fn the_session_end_note_stays_with_queued_imports_until_the_last_one_is_done() {
        let dir = temp_dir("session-note-queue");
        let (a, b) = (dir.join("a.ply"), dir.join("b.ply"));
        std::fs::rename(write_scan(&dir), &a).unwrap();
        std::fs::rename(write_scan(&dir), &b).unwrap();
        let mut app = app();
        app.queue_imports(vec![a, b]);
        assert_eq!(app.busy.as_deref(), Some("Importing a.ply"));
        app.tell_close_waits_for_operation();
        assert_eq!(crate::ui_shell::status_text(&app), "Importing a.ply… · Windows asked to close ScanCraft · quit when importing a.ply and the queued work are done");
        // The main loop's frames: jobs, then the note settles.
        let mut lines = Vec::new();
        let t0 = Instant::now();
        while (app.busy.is_some() || !app.pending_imports.is_empty()) && t0.elapsed() < JOB_LIMIT {
            app.poll_jobs();
            app.settle_session_note();
            let line = crate::ui_shell::status_text(&app);
            if lines.last() != Some(&line) {
                lines.push(line);
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(app.passes.len(), 2, "{lines:#?}");
        // Every line of the batch tells the user to wait (the result of a, the label of b, b's
        // result), and the last one names only b.
        assert!(lines.iter().all(|l| l.contains("Windows asked to close ScanCraft")), "{lines:#?}");
        assert!(lines.iter().any(|l| l.starts_with("Importing b.ply… · Windows asked to close ScanCraft · quit when importing b.ply is done")), "{lines:#?}");
        let last = lines.last().unwrap();
        assert!(!last.starts_with("Importing") && last.ends_with("quit when importing b.ply is done"), "{lines:#?}");
        assert_eq!(app.tone, Tone::Warning);
        // Shown once the batch is done.
        app.settle_session_note();
        assert!(app.session_note.is_none());
        app.say(Tone::Normal, "Next");
        app.settle_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Next");
        drop(app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A handler that starts the next job in the frame its own ended in (Save All moving on to
    /// the next project, Plane Cut finding the table again): the note goes on with that job
    /// instead of being dropped while Windows still waits (review finding).
    #[test]
    fn the_session_end_note_follows_a_job_chained_in_the_same_frame() {
        let mut app = app();
        app.busy = Some("Saving the project".into());
        app.tell_close_waits_for_operation();
        app.settle_session_note();
        // The save's handler says its result and starts the next save.
        app.busy = None;
        app.say(Tone::Success, "Saved Part");
        app.busy = Some("Saving the bundle".into());
        app.say(Tone::Normal, "Saving the bundle…");
        app.settle_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Saving the bundle… · Windows asked to close ScanCraft · quit when saving the bundle is done");
        app.busy = None;
        app.say(Tone::Success, "Saved Bundle");
        app.settle_session_note();
        assert_eq!(crate::ui_shell::status_text(&app), "Saved Bundle · Windows asked to close ScanCraft · quit when saving the bundle is done");
        assert!(app.session_note.is_none());
    }

    /// A test app's working-folder root goes when the app does: every test run left a
    /// `scancraft-test-work-<pid>` folder with working folders and captures in the temp folder
    /// (review finding).
    #[test]
    fn a_test_apps_work_root_is_removed_with_the_app() {
        let app = app();
        let root = app.prefs.work_root();
        std::fs::create_dir_all(root.join("captures").join("x")).unwrap();
        std::fs::write(root.join("captures").join("x").join("raw.bin"), b"data").unwrap();
        drop(app);
        assert!(!root.exists(), "{} is left after the test", root.display());
    }

    /// The Recover question with many leftover folders on a small window keeps its title and its
    /// buttons on screen: the list scrolls (it grew one bullet per folder and pushed the buttons
    /// off the window).
    #[test]
    fn the_recover_question_keeps_its_buttons_on_screen_with_many_folders() {
        use scancraft_io::workdir::{Leftover, LeftoverStatus};
        let mut app = app();
        app.recovery = Some(
            (0..40)
                .map(|i| Leftover {
                    dir: std::env::temp_dir().join(format!("scancraft-recover-{i}")),
                    state: None,
                    status: LeftoverStatus::Orphaned { changed: vec!["project.scancraft".into()], bundle_changed: false },
                })
                .collect(),
        );
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(900.0, 520.0));
        let mut out = None;
        for _ in 0..4 {
            out = Some(crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
                crate::ui_shell::recovery_prompt(&mut app, ui.ctx());
            }));
        }
        fn texts(shape: &egui::Shape, out: &mut Vec<(String, egui::Rect)>) {
            match shape {
                egui::Shape::Text(t) => out.push((t.galley.text().to_string(), t.galley.rect.translate(t.pos.to_vec2()))),
                egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
                _ => {}
            }
        }
        let mut found = Vec::new();
        for clipped in &out.unwrap().shapes {
            texts(&clipped.shape, &mut found);
        }
        for label in ["Recover Unsaved Work", "Open", "Later", "Discard"] {
            let (_, rect) = found.iter().find(|(t, _)| t == label).unwrap_or_else(|| panic!("{label} is not drawn: {:?}", found.iter().map(|f| &f.0).collect::<Vec<_>>()));
            assert!(screen.contains_rect(*rect), "{label} at {rect:?} is off the {screen:?} window");
        }
        assert!(app.recovery.is_some(), "nothing was answered");
    }

    /// A Quit question whose projects were all saved meanwhile has nothing left to ask: it read
    /// "Unsaved changes in . Save them before quitting?" (Windows check 2026-12-04, finding D).
    #[test]
    fn a_quit_question_with_nothing_unsaved_left_closes() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.close_prompt = Some(ClosePrompt::Quit);
        assert!(!app.drop_stale_quit_prompt(), "something is unsaved: the question stays");
        assert_eq!(app.close_prompt, Some(ClosePrompt::Quit));
        app.close_active_tab();
        assert!(!app.any_dirty());
        app.close_prompt = Some(ClosePrompt::Quit);
        assert!(app.drop_stale_quit_prompt());
        assert_eq!(app.close_prompt, None);
        assert!(!app.close_window && !app.quit_confirmed, "dismissed, not a quit");
        // The tab's own question is left alone.
        app.close_prompt = Some(ClosePrompt::Tab);
        assert!(!app.drop_stale_quit_prompt());
    }

    /// `--mock-modes pop4` must reach the simulator itself, not only the table the app shows:
    /// otherwise the app offers a POP 4 mode and the scan refuses to start (review finding 7).
    #[test]
    fn mock_modes_are_reported_and_startable_by_the_simulator() {
        let rt = Arc::new(Runtime::new().unwrap());
        let app = ScanCraftApp::new(rt, StartConnection::None, Some(scancraft_driver_revopoint::modes::pop4_modes()));
        let (registry, rt) = (app.registry.clone(), app.rt.clone());
        let mut device = rt.block_on(async move {
            let driver = registry.driver("mock").await.expect("mock driver");
            driver.connect(&scancraft_driver::DeviceTransport::Virtual { name: "mock-modes".into() }).await.unwrap()
        });
        let config = ScanConfig {
            light: scancraft_driver::modes::LightSource::VcselRapid,
            ..ScanConfig::default()
        };
        assert!(
            device.capabilities().modes.can_scan(config.light, config.tracking, config.object),
            "the simulator should report the POP 4 table"
        );
        let mut frames = rt.block_on(async { device.start_scan(&config).await }).expect("the reported table promises this mode");
        assert!(rt.block_on(async { frames.recv().await }).is_some(), "an overridden mode streams frames");
        rt.block_on(async { device.stop_scan().await.unwrap() });
    }

    /// A pass with a few points and an empty tracker.
    fn add_pass(app: &mut ScanCraftApp, id: u32, alignment: AlignState) {
        let g = app.generation();
        let cloud = PointCloud::from_points((0..300).map(|i| Point3D::new([i as f32, 0.0, 0.0])).collect());
        let mut meta = PassMeta::new(ScanConfig::default(), None, crate::project::PassStart::Moved);
        meta.alignment = alignment;
        app.passes.push(ScanPass {
            id,
            name: format!("Pass {id}"),
            layer: CloudLayer::new(cloud, g),
            frames: 1,
            tracker: Arc::new(std::sync::Mutex::new(scancraft_slam::Tracker::new())),
            keyframes: Vec::new(),
            meta,
            tinted: None,
            mask: isolation::new_cache(),
            surface: None,
            edit: None,
            rgb_keyframes: Vec::new(),
            markers: Vec::new(),
        });
    }

    #[test]
    fn camera_inset_sliders_share_one_track_length() {
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion::default());
        app.capture = Capture::Idle;
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let t = scancraft_ui::Tokens::get();
        // The settings column of the Camera View at its default width (image + gauge less margins).
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(306.0, 2000.0))), ..Default::default() };
        let out = crate::test_frame::run_ui(&ctx, input, |ui| {
            ui.set_width(306.0);
            scancraft_ui::kit::scope(ui, |ui| crate::ui_panels::camera_controls(&mut app, ui));
        });
        let mut widths: Vec<f32> = Vec::new();
        fn rects(shape: &egui::Shape, t: &scancraft_ui::Tokens, out: &mut Vec<f32>) {
            match shape {
                egui::Shape::Rect(r) if r.fill == t.dialog_rule && r.rect.height() <= 6.0 => out.push(r.rect.width()),
                egui::Shape::Vec(v) => v.iter().for_each(|s| rects(s, t, out)),
                _ => {}
            }
        }
        for clipped in &out.shapes {
            rects(&clipped.shape, &t, &mut widths);
        }
        assert!(widths.len() >= 4, "the four sliders' tracks: {widths:?}");
        let first = widths[0];
        for w in &widths {
            assert!((w - first).abs() < 0.5, "one track length for the card's sliders: {widths:?}");
        }
    }

    // ------------------------------------------------------------ the Camera View card

    /// One frame of the Camera View as `central` places it in a `view_w` x `content_h` view.
    fn camera_view_frame(app: &mut ScanCraftApp, ctx: &egui::Context, events: Vec<egui::Event>, view_w: f32, content_h: f32) -> (crate::ui_viewport::InsetLayout, egui::FullOutput) {
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(view_w, content_h + 20.0))), events, ..Default::default() };
        let mut layout = None;
        let out = crate::test_frame::run_ui(ctx, input, |_ui| {
            layout = Some(crate::ui_viewport::camera_inset_for_test(app, ctx, view_w, content_h));
        });
        (layout.unwrap(), out)
    }

    /// Slider tracks drawn in a frame (thin rule-coloured bars).
    fn slider_tracks(out: &egui::FullOutput) -> Vec<egui::Rect> {
        let t = scancraft_ui::Tokens::get();
        fn walk(shape: &egui::Shape, t: &scancraft_ui::Tokens, out: &mut Vec<egui::Rect>) {
            match shape {
                egui::Shape::Rect(r) if r.fill == t.dialog_rule && r.rect.height() <= 6.0 => out.push(r.rect),
                egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, t, out)),
                _ => {}
            }
        }
        let mut rects = Vec::new();
        for clipped in &out.shapes {
            walk(&clipped.shape, &t, &mut rects);
        }
        rects
    }

    fn marker_overlay(n: usize) -> scancraft_pipeline::ImageOverlay {
        use scancraft_pipeline::{OverlayKind, OverlayPoint};
        let kinds = [OverlayKind::Tracking, OverlayKind::Triangulated, OverlayKind::Detected];
        let points = (0..n).map(|i| OverlayPoint { x: 20.0 + 5.0 * i as f32, y: 100.0, radius: 3.0, kind: kinds[i % 3] }).collect();
        scancraft_pipeline::ImageOverlay { width: 640, height: 512, points, map: Vec::new(), stale: false, sets: None, two_groups: false }
    }

    fn camera_view_app() -> (ScanCraftApp, egui::Context) {
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion::default());
        app.capture = Capture::Idle;
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        // No fade-in of the card: its colours are compared.
        ctx.all_styles_mut(|s| s.animation_time = 0.0);
        (app, ctx)
    }

    #[test]
    fn camera_view_settings_sit_right_of_the_image_and_the_legend_below_it() {
        let (mut app, ctx) = camera_view_app();
        app.previewing = true;
        app.overlay = Some(marker_overlay(12));
        let mut last = None;
        for _ in 0..3 {
            last = Some(camera_view_frame(&mut app, &ctx, Vec::new(), 1600.0, 860.0));
        }
        let (l, out) = last.unwrap();
        let tracks = slider_tracks(&out);
        assert!(tracks.len() >= 4, "exposure, gain, near and far: {tracks:?}");
        for r in &tracks {
            // Owner, 2026-12-12: the settings are a column to the right of the image (and its
            // distance gauge), inside the card, level with the image.
            assert!(r.left() >= l.image.right() + 20.0, "a slider right of the image and its gauge: {r:?} vs image {:?}", l.image);
            assert!(r.top() >= l.card.top() && r.bottom() <= l.card.bottom(), "inside the card: {r:?} vs {:?}", l.card);
            assert!(r.right() <= l.card.right(), "inside the card: {r:?} vs {:?}", l.card);
        }
        assert!(l.settings.left() >= l.image.right() + 20.0 && l.settings.right() <= l.card.right() + 0.5, "settings {:?} beside image {:?}", l.settings, l.image);
        assert!(l.settings.top() < l.image.bottom() && l.settings.bottom() > l.image.top(), "settings level with the image: {:?} {:?}", l.settings, l.image);
        let legend = l.legend.expect("a legend with markers");
        assert!(legend.row.top() >= l.image.bottom() - 0.5 && legend.row.bottom() <= l.card.bottom() + 0.5, "legend under the image: {:?}", legend.row);
        assert!(legend.row.right() <= l.settings.left() + 0.5, "the legend stays in the image column: {:?} {:?}", legend.row, l.settings);
        app.previewing = false;
    }

    /// Under 1000 pt of view width the card does not have the room for a second column: the
    /// settings are stacked above the image, as before the owner's 2026-12-12 request.
    #[test]
    fn camera_view_stacks_its_settings_above_the_image_in_a_narrow_window() {
        let (mut app, ctx) = camera_view_app();
        app.previewing = true;
        app.overlay = Some(marker_overlay(12));
        let mut last = None;
        for _ in 0..3 {
            last = Some(camera_view_frame(&mut app, &ctx, Vec::new(), 900.0, 560.0));
        }
        let (l, out) = last.unwrap();
        let tracks = slider_tracks(&out);
        assert!(tracks.len() >= 4, "exposure, gain, near and far: {tracks:?}");
        for r in &tracks {
            assert!(r.bottom() <= l.image.top() && r.top() >= l.card.top(), "a slider above the image: {r:?} vs image {:?}", l.image);
            assert!(r.left() >= l.card.left() && r.right() <= l.card.right(), "inside the card: {r:?} vs {:?}", l.card);
        }
        assert!(l.card.width() <= 340.0, "one narrow column: {:?}", l.card);
        app.previewing = false;
    }

    #[test]
    fn camera_view_default_footprint_is_wide_and_short() {
        let (mut app, ctx) = camera_view_app();
        let content_h = 860.0;
        let mut l = None;
        for _ in 0..3 {
            l = Some(camera_view_frame(&mut app, &ctx, Vec::new(), 1600.0, content_h).0);
        }
        let l = l.unwrap();
        assert_eq!(app.inset_width, crate::ui_viewport::INSET_DEFAULT_W);
        assert!((l.image.width() / l.image.height() - 1.25).abs() < 0.01, "5:4 image: {:?}", l.image);
        assert!(l.card.width() <= 0.4 * 1600.0, "no more than 40 % of the window's width: {:?}", l.card);
        assert!(l.card.height() <= 300.0, "short: {:?}", l.card);
        // The stacked card of the same window (the layout before 2026-12-12) was far taller.
        let (mut stacked, ctx) = camera_view_app();
        let mut st = None;
        for _ in 0..3 {
            st = Some(camera_view_frame(&mut stacked, &ctx, Vec::new(), 900.0, content_h).0);
        }
        let st = st.unwrap();
        assert!(l.card.height() + 100.0 < st.card.height(), "side by side {:?} vs stacked {:?}", l.card, st.card);
    }

    #[test]
    fn camera_view_width_is_clamped_to_its_range_and_settings_stay_shown_in_a_small_window() {
        let (mut app, ctx) = camera_view_app();
        app.inset_width = 545.0; // a width the old, larger view allowed
        let l = camera_view_frame(&mut app, &ctx, Vec::new(), 1900.0, 1400.0).0;
        assert_eq!(app.inset_width, crate::ui_viewport::INSET_MAX_W);
        assert!((l.image.width() - crate::ui_viewport::INSET_MAX_W).abs() < 0.5);
        let (big, out) = camera_view_frame(&mut app, &ctx, Vec::new(), 1900.0, 1400.0);
        assert!(slider_tracks(&out).len() >= 4, "exposure, gain, near and far at the largest size");
        assert!(big.settings.left() >= big.image.right());
        app.inset_width = 100.0;
        camera_view_frame(&mut app, &ctx, Vec::new(), 1600.0, 860.0);
        assert_eq!(app.inset_width, crate::ui_viewport::INSET_MIN_W);
        // A short window: the image at its smallest, the settings still all there (no fold).
        let content_h = 520.0;
        for _ in 0..2 {
            camera_view_frame(&mut app, &ctx, Vec::new(), 1600.0, content_h);
        }
        let (l, out) = camera_view_frame(&mut app, &ctx, Vec::new(), 1600.0, content_h);
        assert_eq!(app.inset_width, crate::ui_viewport::INSET_MIN_W);
        let tracks = slider_tracks(&out);
        assert!(tracks.len() >= 4, "exposure, gain, near and far in a short window: {tracks:?}");
        assert!(tracks.iter().all(|r| r.left() >= l.image.right() && r.left() >= l.card.left() && r.right() <= l.card.right()), "right of the image, inside the card");
        assert!(l.card.top() >= 0.0 && l.card.height() <= content_h, "inside the view: {:?}", l.card);
        // Compact: the four rows take no more than the old open section did (about 160 pt).
        assert!(l.settings.height() <= 160.0, "{:?}", l.settings);
    }

    /// The settings are always visible (2026-12-11: no fold, no summary line), and the row the
    /// scanner's + / − change is marked: Exposure by default, Gain after one M.
    #[test]
    fn camera_settings_are_always_shown_and_mark_the_plus_minus_row() {
        let (mut app, ctx) = camera_view_app();
        let t = scancraft_ui::Tokens::get();
        let frame = |app: &mut ScanCraftApp| {
            camera_view_frame(app, &ctx, Vec::new(), 1600.0, 860.0);
            camera_view_frame(app, &ctx, Vec::new(), 1600.0, 860.0)
        };
        let (l, out) = frame(&mut app);
        let tracks = slider_tracks(&out);
        assert!(tracks.len() >= 4, "{tracks:?}");
        let texts = shape_texts(&out);
        assert!(!texts.iter().any(|x| x == "Settings"), "no folding header: {texts:?}");
        let bars = mark_bars(&out, &t);
        assert_eq!(bars.len(), 1, "one marked row: {bars:?}");
        assert!(bars[0].top() <= tracks[0].top() && bars[0].bottom() >= tracks[0].bottom(), "Exposure (the first slider) is marked: {:?} vs {:?}", bars[0], tracks[0]);
        assert!(bars[0].left() >= l.card.left(), "the bar stays inside the card: {:?} vs {:?}", bars[0], l.card);
        app.on_scanner_key(button(M_KEY, true, 1_000));
        let (_, out) = frame(&mut app);
        let tracks = slider_tracks(&out);
        let bars = mark_bars(&out, &t);
        assert_eq!(bars.len(), 1);
        assert!(bars[0].top() <= tracks[1].top() && bars[0].bottom() >= tracks[1].bottom(), "M moved the mark to Gain: {:?} vs {:?}", bars[0], tracks[1]);
    }

    // ------------------------------------------------------------ the main-window layout

    /// One frame of the whole `central` layout in a `w` x `h` window.
    fn central_frame(app: &mut ScanCraftApp, ctx: &egui::Context, w: f32, h: f32) {
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(w, h))), ..Default::default() };
        let _ = crate::test_frame::run_ui(ctx, input, |ui| crate::ui_viewport::central(app, ui));
    }

    fn area_rect(ctx: &egui::Context, name: &str) -> Option<egui::Rect> {
        ctx.memory(|m| m.area_rect(egui::Id::new(name)))
    }

    #[test]
    fn the_camera_view_does_not_depend_on_the_pass_count() {
        // The product owner's finding: the more passes, the smaller the preview. The Camera View's
        // size comes from the window and its settings only; the pass list is what is left above it.
        // The last size is about the 1100x680 window's room under the app bar, ribbon and status bar:
        // there the smallest image and all its settings leave the list its hard minimum (120 pt).
        for (w, h, floor) in [(1440.0, 900.0, crate::ui_viewport::LIST_FLOOR_H), (1280.0, 720.0, crate::ui_viewport::LIST_FLOOR_H), (1100.0, 680.0, crate::ui_viewport::LIST_FLOOR_H), (1100.0, 620.0, 120.0)] {
            let mut cameras = Vec::new();
            for n in [0_u32, 2, 20] {
                let (mut app, ctx) = camera_view_app();
                app.stage = Stage::Scan;
                app.show_inset = true;
                for id in 1..=n {
                    add_pass(&mut app, id, AlignState::Unaligned);
                }
                for _ in 0..4 {
                    central_frame(&mut app, &ctx, w, h);
                }
                let cam = app.inset_rect.expect("the Camera View is shown on the Scan stage");
                let list = area_rect(&ctx, "browser_card").expect("the pass list");
                assert!(list.bottom() <= cam.top() + 0.5, "{n} passes at {w}x{h}: the list {list:?} stays above the camera {cam:?}");
                assert!((list.left() - cam.left()).abs() < 0.5, "one column, one left edge: {list:?} {cam:?}");
                if n == 20 {
                    assert!(list.height() >= floor - 0.5, "{w}x{h}, 20 passes: the list keeps rows: {list:?}");
                }
                cameras.push(cam);
            }
            assert!(cameras.iter().all(|c| (c.min - cameras[0].min).abs().max_elem() < 0.5 && (c.size() - cameras[0].size()).abs().max_elem() < 0.5), "{w}x{h}: the Camera View is the same with 0, 2 and 20 passes: {cameras:?}");
        }
    }

    /// The laser modes add rows (laser power, laser exposure, notes): the side column holds them
    /// inside the card, the card inside the view and the pass list keeps its height, at the
    /// window sizes of the proposal.
    #[test]
    fn the_laser_rows_fit_beside_the_image_at_the_small_window_sizes() {
        for (w, h) in [(1440.0, 900.0), (1280.0, 720.0), (1100.0, 680.0)] {
            let (mut app, ctx) = camera_view_app();
            app.stage = Stage::Scan;
            app.show_inset = true;
            app.scan_config.light = scancraft_driver::LightSource::CrossLines;
            app.scan_config.tracking = scancraft_driver::TrackingMode::Marker;
            let rows = app.laser_settings();
            assert!(!rows.is_empty(), "the simulator offers laser settings in Cross Lines + Marker");
            for id in 1..=8 {
                add_pass(&mut app, id, AlignState::Unaligned);
            }
            for _ in 0..4 {
                central_frame(&mut app, &ctx, w, h);
            }
            let cam = app.inset_rect.expect("the Camera View is shown");
            let list = area_rect(&ctx, "browser_card").expect("the pass list");
            let content = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(w, h));
            assert!(content.contains_rect(cam), "{w}x{h}: the card {cam:?} stays in the window");
            assert!(list.bottom() <= cam.top() + 0.5 && list.height() >= 120.0 - 0.5, "{w}x{h}: the list {list:?} above the camera {cam:?}");
            // Every row of the card is inside it: draw it again and read the settings block.
            let l = camera_view_frame(&mut app, &ctx, Vec::new(), w, h - 130.0).0;
            assert!(l.settings.left() >= l.image.right() && l.settings.right() <= l.card.right() + 0.5 && l.settings.bottom() <= l.card.bottom() + 0.5, "{w}x{h}: settings {:?} in card {:?}", l.settings, l.card);
        }
    }

    /// Owner, 2026-12-12: the geometry is centred in the free part of the viewport, not behind
    /// the left column or a tool card. The target is drawn at the free centre, Fit frames the
    /// geometry inside the free part, a pick at that pixel unprojects to the target, and the
    /// split views (own panes) use the plain camera.
    #[test]
    fn the_scene_is_centred_in_the_free_part_of_the_viewport() {
        let (mut app, ctx) = camera_view_app();
        ctx.all_styles_mut(|s| s.animation_time = 0.0);
        app.stage = Stage::Scan;
        app.show_inset = true;
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let (w, h) = (1440.0, 900.0);
        for _ in 0..4 {
            central_frame(&mut app, &ctx, w, h);
        }
        let browser = area_rect(&ctx, "browser_card").unwrap();
        assert!((browser.width() - crate::ui_panels::BROWSER_WIDTH).abs() < 2.);
        assert!(browser.width() < app.inset_rect.unwrap().width());
        let column = browser.right();
        let free = app.free_view;
        assert!(free.centre.x > 0.15 && free.half.x < 0.85, "the left column leaves a narrower, off-centre part: {free:?}");
        assert!(app.camera.free.centre.x > 0.15, "the camera is drawn with it: {:?}", app.camera.free);
        // The free part runs from the column to the window's right edge.
        let left_px = (free.centre.x - free.half.x) * 0.5 * w + w * 0.5;
        assert!((left_px - column).abs() < 20.0, "free part starts right of the column ({left_px} vs {column})");
        // Fit: the geometry's centre is drawn at the free centre, inside the free part.
        app.fit_view();
        let vp = app.camera.view_projection();
        let ndc = vp.project_point3(app.camera.target);
        assert!((ndc.x - app.camera.free.centre.x).abs() < 1e-3 && ndc.y.abs() < 1e-3, "{ndc:?}");
        // Picking: the pixel the target is drawn at unprojects to the target.
        let back = vp.inverse().project_point3(ndc);
        assert!(back.distance(app.camera.target) < 0.5, "{back:?}");
        // A tool card at the right narrows the free part from that side and moves its centre back.
        let before = app.free_view;
        app.tool = Some(Tool::Outliers);
        for _ in 0..4 {
            central_frame(&mut app, &ctx, w, h);
        }
        assert!(app.free_view.half.x < before.half.x && app.free_view.centre.x < before.centre.x, "{:?} -> {:?}", before, app.free_view);
        // Too little room (under 15 % of the view): the whole viewport again.
        let view = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1000.0, 600.0));
        let tiny = crate::ui_viewport::free_view_of(view, 900.0, egui::Rect::NOTHING, egui::Rect::NOTHING);
        assert_eq!(tiny, scancraft_render::FreeView::default());
        // A Camera View column plus a right-hand card at 1100 pt leave about a fifth: used, and
        // centred between the two.
        let view = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1100.0, 680.0));
        let props = egui::Rect::from_min_size(egui::pos2(812.0, 100.0), egui::vec2(280.0, 300.0));
        let narrow = crate::ui_viewport::free_view_of(view, 557.0, egui::Rect::NOTHING, props);
        assert_ne!(narrow, scancraft_render::FreeView::default(), "a fifth of the view is still a place for the part");
        assert!((narrow.centre.x - ((0.5 * (565.0 + 804.0) - 550.0) / 550.0)).abs() < 1e-4, "{narrow:?}");
        // The cursor path: the pixel the target is drawn at, run through the picking ray, meets
        // the plane through the target again; panning-free orbit keeps the target on that pixel.
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(w, h));
        let vp = app.camera.view_projection();
        let (px, _) = crate::ui_viewport::project(&vp, rect, app.camera.target).expect("the target is on screen");
        let forward = (app.camera.target - app.camera.eye).normalize();
        let hit = crate::ui_viewport::ray_plane(&app.camera, rect, px, app.camera.target, forward).expect("the plane faces the camera");
        assert!(hit.distance(app.camera.target) < 0.5, "{hit:?}");
        let mut orbited = app.camera.clone();
        orbited.orbit(0.7, 0.25);
        let (px2, _) = crate::ui_viewport::project(&orbited.view_projection(), rect, orbited.target).unwrap();
        assert!((px - px2).length() < 0.5, "orbiting turns about the target, which stays at {px:?} (now {px2:?})");
    }

    #[test]
    fn the_camera_view_belongs_to_connect_and_scan_and_to_a_running_capture() {
        let (mut app, _ctx) = camera_view_app();
        app.show_inset = true;
        for (stage, wanted) in [(Stage::Connect, true), (Stage::Scan, true), (Stage::Clean, false), (Stage::Align, false), (Stage::Mesh, false), (Stage::Export, false)] {
            app.stage = stage;
            assert_eq!(crate::ui_viewport::camera_view_wanted(&app), wanted, "{stage:?}");
        }
        app.stage = Stage::Clean;
        app.capture = Capture::Running;
        assert!(crate::ui_viewport::camera_view_wanted(&app), "a running capture keeps its camera on every stage");
        app.capture = Capture::Idle;
        app.stage = Stage::Scan;
        app.show_inset = false;
        assert!(!crate::ui_viewport::camera_view_wanted(&app), "the ribbon's Camera View button hides it");
    }

    #[test]
    fn the_right_card_exists_only_while_it_has_something_to_say() {
        let (mut app, ctx) = camera_view_app();
        let bounds = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 800.0));
        let card = |app: &mut ScanCraftApp| {
            let cell = std::cell::Cell::new(egui::Rect::NOTHING);
            for _ in 0..2 {
                let _ = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(bounds), ..Default::default() }, |_ui| cell.set(crate::ui_panels::properties(app, &ctx, bounds)));
            }
            cell.get()
        };
        for stage in [Stage::Scan, Stage::Clean, Stage::Align, Stage::Mesh, Stage::Export, Stage::Connect] {
            app.stage = stage;
            assert_eq!(card(&mut app), egui::Rect::NOTHING, "{stage:?} with a scanner connected and no tool: no card");
        }
        app.stage = Stage::Connect;
        app.scanner_card_open = true;
        assert_ne!(card(&mut app), egui::Rect::NOTHING, "the scanner card on request");
        app.scanner_card_open = false;
        app.disconnect();
        assert_ne!(card(&mut app), egui::Rect::NOTHING, "Connect without a scanner lists the found scanners");
        app.stage = Stage::Clean;
        assert_eq!(card(&mut app), egui::Rect::NOTHING);
        app.tool = Some(Tool::Outliers);
        assert_ne!(card(&mut app), egui::Rect::NOTHING, "a tool opens its card");
        app.tool = None;
        app.stage = Stage::Scan;
        app.ai_mask_open = true;
        assert_ne!(card(&mut app), egui::Rect::NOTHING, "the AI Mask button opens its card");
    }

    #[test]
    fn the_dock_says_why_start_is_blocked_and_what_comes_next() {
        let (mut app, ctx) = camera_view_app();
        let dock_texts = |app: &mut ScanCraftApp| {
            let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(900.0, 200.0));
            let room = egui::Rect::from_min_size(egui::pos2(10.0, 10.0), egui::vec2(700.0, 80.0));
            let out = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
                let mut child = ui.new_child(egui::UiBuilder::new().max_rect(room));
                crate::ui_dock::dock(app, &mut child, room);
            });
            shape_texts(&out).join(" | ")
        };
        app.stage = Stage::Scan;
        let ready = dock_texts(&mut app);
        assert!(ready.contains("Next: Start (Space) captures a new pass with this setup."), "{ready}");
        assert!(ready.contains("Recording raw:"), "{ready}");
        app.disconnect();
        let blocked = dock_texts(&mut app);
        assert!(blocked.contains("Connect a scanner first"), "the reason is in the dock, not only in a tooltip: {blocked}");
        app.stage = Stage::Align;
        add_pass(&mut app, 1, AlignState::Reference);
        add_pass(&mut app, 2, AlignState::Unaligned);
        let align = dock_texts(&mut app);
        assert!(align.contains("Aligned 1 of 2") && align.contains("Next: Align All"), "{align}");
        app.stage = Stage::Clean;
        let clean = dock_texts(&mut app);
        assert!(clean.contains("Works on") && clean.contains("Cleaned 0 of 2 passes"), "{clean}");
        app.stage = Stage::Mesh;
        assert!(dock_texts(&mut app).contains("No mesh yet"));
        app.stage = Stage::Export;
        assert!(dock_texts(&mut app).contains("Saves to"));
    }

    fn dock_text_in(app: &mut ScanCraftApp, ctx: &egui::Context, width: f32, height: f32) -> String {
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(width + 40.0, height + 40.0));
        let room = egui::Rect::from_min_size(egui::pos2(10.0, 10.0), egui::vec2(width, height));
        let out = crate::test_frame::run_ui(ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
            let mut child = ui.new_child(egui::UiBuilder::new().max_rect(room));
            crate::ui_dock::dock(app, &mut child, room);
        });
        shape_texts(&out).join(" | ")
    }

    #[test]
    fn the_dock_keeps_every_reason_reachable_at_its_least_width() {
        // Review finding: the dock clips at its fixed height. Everything it has to say is laid
        // out (and scrolls) instead of being dropped, in both dock forms.
        let (mut app, ctx) = camera_view_app();
        app.stage = Stage::Scan;
        app.settings.live_ai_segment = true;
        // The "not installed" message, whatever this PC has installed.
        app.ai_status.ready = false;
        app.setup_notice = Some(SetupNotice { text: "Scan mode changed to Cross Lines and tracking to Marker: the laser needs markers.".into(), reset: false });
        app.disconnect();
        for pass_placed in [false, true] {
            if pass_placed {
                add_pass(&mut app, 1, AlignState::Reference);
            }
            let text = dock_text_in(&mut app, &ctx, crate::ui_dock::DOCK_MIN_WIDTH, 81.0);
            for want in ["Connect a scanner first", "live AI mask is on", "Scan mode changed to Cross Lines"] {
                assert!(text.contains(want), "placed={pass_placed}: the dock lacks {want:?}: {text}");
            }
        }
    }

    #[test]
    fn a_live_mask_left_on_is_in_the_dock_and_on_the_ribbon_button() {
        let (mut app, ctx) = camera_view_app();
        app.stage = Stage::Scan;
        app.ai_mask_open = false;
        app.settings.live_ai_segment = true;
        // The "not installed" message, whatever this PC has installed.
        app.ai_status.ready = false;
        let text = dock_text_in(&mut app, &ctx, 700.0, 81.0);
        assert!(text.contains("AI models are not installed") && text.contains("turn it off"), "{text}");
        let pressed = |app: &ScanCraftApp| crate::ui_shell::ribbon_groups(app).iter().flat_map(|g| g.buttons.iter()).find(|b| b.id == "ai_mask").map(|b| b.pressed).unwrap();
        assert!(pressed(&app), "the button shows the mask is on while its card is closed");
        app.settings.live_ai_segment = false;
        assert!(!pressed(&app));
        assert!(!dock_text_in(&mut app, &ctx, 700.0, 81.0).contains("AI mask"));
    }

    #[test]
    fn a_capture_on_another_stage_keeps_its_state_and_controls_in_the_dock() {
        let (mut app, ctx) = camera_view_app();
        app.stage = Stage::Align;
        app.capture = Capture::Running;
        let text = dock_text_in(&mut app, &ctx, 700.0, 81.0);
        assert!(text.contains("Recording") && text.contains("Pause") && text.contains("Stop"), "{text}");
    }

    #[test]
    fn closing_the_scan_card_takes_one_part_per_press() {
        let (mut app, _ctx) = camera_view_app();
        app.stage = Stage::Scan;
        add_pass(&mut app, 1, AlignState::Reference);
        app.last_capture = Some(LastCapture { pass: Some(1), map: None });
        app.ai_mask_open = true;
        assert!(crate::ui_panels::scan_strip_visible(&app));
        crate::ui_panels::close_scan_card(&mut app);
        assert!(app.strip_dismissed && app.ai_mask_open, "the first press closes what the title names, the strip");
        crate::ui_panels::close_scan_card(&mut app);
        assert!(!app.ai_mask_open && app.strip_dismissed);
    }

    #[test]
    fn the_inspector_does_not_come_back_by_itself_after_a_selection_without_one() {
        let (mut app, ctx) = camera_view_app();
        add_pass(&mut app, 1, AlignState::Reference);
        add_pass(&mut app, 2, AlignState::Unaligned);
        let bounds = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 800.0));
        let draw = |app: &mut ScanCraftApp| {
            let _ = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(bounds), ..Default::default() }, |_ui| {
                crate::ui_panels::inspector(app, &ctx, bounds);
            });
        };
        app.selection = Some(Node::Pass(1));
        app.inspector_open = true;
        draw(&mut app);
        assert!(app.inspector_open);
        app.selection = Some(Node::Mesh);
        draw(&mut app);
        assert!(!app.inspector_open, "a selection with no inspector ends the request");
        app.selection = Some(Node::Pass(2));
        draw(&mut app);
        assert!(!app.inspector_open, "the next pass does not open it");
    }

    #[test]
    fn the_camera_view_grows_back_when_the_window_does() {
        let (mut app, _ctx) = camera_view_app();
        app.inset_width = 380.0;
        app.fit_inset_width(260.0);
        assert_eq!(app.inset_width, 260.0);
        app.fit_inset_width(300.0);
        assert_eq!(app.inset_width, 300.0, "the width the user had is not lost");
        app.fit_inset_width(500.0);
        assert_eq!(app.inset_width, 380.0);
        // A width set by the user (the grip) after a cut is the new wish.
        app.fit_inset_width(260.0);
        app.inset_width = 240.0;
        app.fit_inset_width(500.0);
        assert_eq!(app.inset_width, 240.0);
    }

    #[test]
    fn each_stage_marks_one_next_step_and_the_ribbon_has_no_placeholders() {
        let (mut app, _ctx) = camera_view_app();
        for stage in [Stage::Connect, Stage::Scan, Stage::Clean, Stage::Align, Stage::Mesh, Stage::Export] {
            app.stage = stage;
            let groups = crate::ui_shell::ribbon_groups(&app);
            let ids: Vec<&str> = groups.iter().flat_map(|g| g.buttons.iter().map(|b| b.id)).collect();
            assert!(!ids.contains(&"align_markers") && !ids.contains(&"deviation"), "{stage:?}: no always-disabled placeholder: {ids:?}");
            let primary: Vec<&str> = groups.iter().flat_map(|g| g.buttons.iter()).filter(|b| b.primary).map(|b| b.id).collect();
            assert!(primary.len() <= 1, "{stage:?}: at most one next step: {primary:?}");
            if let Some(id) = crate::ui_shell::primary_id(&app) {
                assert!(ids.contains(&id), "{stage:?}: the marked step {id} is a button of the stage");
                assert_eq!(primary, vec![id], "{stage:?}");
            }
        }
        app.stage = Stage::Align;
        add_pass(&mut app, 1, AlignState::Reference);
        assert_eq!(crate::ui_shell::primary_id(&app), Some("merge"), "one pass: nothing to align, Merge is next");
        add_pass(&mut app, 2, AlignState::Unaligned);
        assert_eq!(crate::ui_shell::primary_id(&app), Some("align_all"));
    }

    fn shape_texts(out: &egui::FullOutput) -> Vec<String> {
        fn texts(shape: &egui::Shape, out: &mut Vec<String>) {
            match shape {
                egui::Shape::Text(t) => out.push(t.galley.text().to_string()),
                egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
                _ => {}
            }
        }
        let mut all = Vec::new();
        for c in &out.shapes {
            texts(&c.shape, &mut all);
        }
        all
    }

    /// The accent bars `kit::marked` draws at a marked row.
    fn mark_bars(out: &egui::FullOutput, t: &scancraft_ui::Tokens) -> Vec<egui::Rect> {
        fn walk(shape: &egui::Shape, t: &scancraft_ui::Tokens, out: &mut Vec<egui::Rect>) {
            match shape {
                egui::Shape::Rect(r) if r.fill == t.form_primary && (r.rect.width() - scancraft_ui::kit::MARK_BAR_WIDTH).abs() < 0.01 && r.rect.height() > 20.0 => out.push(r.rect),
                egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, t, out)),
                _ => {}
            }
        }
        let mut bars = Vec::new();
        for c in &out.shapes {
            walk(&c.shape, t, &mut bars);
        }
        bars
    }

    #[test]
    fn the_live_mask_caption_wraps_inside_the_image_and_the_legend_fits_at_the_minimum_width() {
        let (mut app, ctx) = camera_view_app();
        app.connection.as_mut().unwrap().capabilities.has_rgb_camera = true;
        app.inset_width = crate::ui_viewport::INSET_MIN_W;
        app.previewing = true;
        app.settings.live_ai_segment = true;
        app.inset_view = InsetView::Color;
        app.color_texture = Some(ctx.load_texture("test_colour", egui::ColorImage::from_rgba_unmultiplied([1280, 1024], &vec![128u8; 1280 * 1024 * 4]), TextureOptions::LINEAR));
        app.live_ai.publish_pass_off("Live AI mask needs the scanner's own depth in this mode and nothing is captured");
        let (l, _) = camera_view_frame(&mut app, &ctx, Vec::new(), 1600.0, 860.0);
        let image = l.fitted.expect("the colour frame");
        let caption = l.caption.expect("the caption");
        assert!(image.expand(0.5).contains_rect(caption), "caption {caption:?} inside image {image:?}");
        assert!(caption.height() > 20.0, "a long message wraps to more lines: {caption:?}");
        // The marker legend at the minimum width.
        app.inset_view = InsetView::Ir;
        app.overlay = Some(marker_overlay(120));
        let (l, _) = camera_view_frame(&mut app, &ctx, Vec::new(), 1600.0, 860.0);
        let legend = l.legend.expect("a legend");
        assert!(legend.ink_right <= legend.row.right(), "legend fits: {legend:?}");
        app.previewing = false;
    }

    #[test]
    fn a_click_on_the_colour_image_gives_the_point_under_it() {
        let (mut app, ctx) = camera_view_app();
        app.connection.as_mut().unwrap().capabilities.has_rgb_camera = true;
        app.previewing = true;
        app.settings.live_ai_segment = true;
        app.inset_view = InsetView::Color;
        app.color_texture = Some(ctx.load_texture("test_colour", egui::ColorImage::from_rgba_unmultiplied([1280, 1024], &vec![128u8; 1280 * 1024 * 4]), TextureOptions::LINEAR));
        camera_view_frame(&mut app, &ctx, Vec::new(), 1600.0, 860.0);
        for (fx, fy) in [(0.5, 0.5), (0.25, 0.75)] {
            let (l, _) = camera_view_frame(&mut app, &ctx, Vec::new(), 1600.0, 860.0);
            let r = l.fitted.expect("the colour frame");
            let at = egui::pos2(r.left() + fx * r.width(), r.top() + fy * r.height());
            camera_view_frame(&mut app, &ctx, vec![egui::Event::PointerMoved(at), egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() }], 1600.0, 860.0);
            let (l, _) = camera_view_frame(&mut app, &ctx, vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: Default::default() }], 1600.0, 860.0);
            match l.live_action {
                Some(crate::live_ai::LiveAction::Include { nx, ny }) => assert!((nx - fx).abs() < 1e-3 && (ny - fy).abs() < 1e-3, "({nx}, {ny}) for ({fx}, {fy})"),
                other => panic!("a click locks the object: {other:?}"),
            }
        }
        app.previewing = false;
    }

    #[test]
    fn a_stopped_pass_waits_for_a_busy_tracker_and_never_lowers_its_frame_count() {
        let mut app = app();
        add_pass(&mut app, 1, AlignState::Reference);
        app.passes[0].frames = 40;
        app.pending_final.insert(1);
        let tracker = app.passes[0].tracker.clone();
        {
            let _busy = tracker.lock().unwrap();
            app.refresh_pending_final(None);
            assert!(app.pending_final.contains(&1), "a busy tracker is tried again");
        }
        app.refresh_pending_final(None);
        assert!(app.pending_final.is_empty(), "taken once the tracker is free");
        assert_eq!(app.passes[0].frames, 40, "an empty record does not lower the count");
        // A capture that continues the pass owns it: nothing is taken.
        app.pending_final.insert(1);
        app.active_pass = Some(1);
        app.refresh_pending_final(None);
        assert!(app.pending_final.is_empty());
    }

    #[test]
    fn switching_the_project_forgets_stopped_passes_waiting_for_their_worker() {
        let mut app = app();
        app.pending_final.insert(1);
        let mut tab = ProjectTab::empty(String::new());
        app.swap_project(&mut tab);
        assert!(app.pending_final.is_empty());
    }

    /// The app with two passes and a mesh.
    fn with_results() -> ScanCraftApp {
        let mut app = app();
        add_pass(&mut app, 1, AlignState::Reference);
        add_pass(&mut app, 2, AlignState::Unaligned);
        let g = app.generation();
        let mesh = Mesh::default();
        let analysis = Mesher::analyze(&mesh);
        app.mesh = Some(MeshLayer::new(mesh, analysis, g + 1));
        app
    }

    /// Lets go of the project's lock (as closing its tab does), so a second app in this test
    /// process can open it: a project open in this process is otherwise refused as open already.
    fn release(app: &mut ScanCraftApp) {
        std::mem::take(&mut app.project.store).close();
    }

    /// How long a test waits for a background job. The jobs here are small, but the suite runs
    /// many tests at once and a loaded machine can starve one for minutes, so the limit is far
    /// above what a job needs (it is a "did it hang?" guard, not a speed expectation).
    const JOB_LIMIT: Duration = Duration::from_secs(300);

    /// Waits for the running job and takes its result.
    fn finish_job(app: &mut ScanCraftApp) {
        let t0 = Instant::now();
        while app.busy.is_some() && t0.elapsed() < JOB_LIMIT {
            app.poll_jobs();
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(app.busy.is_none(), "the job did not finish in {JOB_LIMIT:?}: {}", app.status);
    }

    /// A flat 40 x 40 mm plane (1 mm grid) with two round 5 mm-radius holes, and so three
    /// boundary loops: the outer border and the two holes.
    fn plane_with_two_holes() -> Mesh {
        let n = 40u32;
        let mut m = Mesh::new();
        for y in 0..=n {
            for x in 0..=n {
                m.add_vertex(Point3D::new([x as f32, y as f32, 0.0]));
            }
        }
        let w = n + 1;
        for y in 0..n {
            for x in 0..n {
                let (cx, cy) = (x as f32 + 0.5, y as f32 + 0.5);
                if (cx - 10.0).hypot(cy - 20.0) < 5.0 || (cx - 30.0).hypot(cy - 20.0) < 5.0 {
                    continue;
                }
                let i = y * w + x;
                m.add_triangle(i, i + 1, i + w + 1);
                m.add_triangle(i, i + w + 1, i + w);
            }
        }
        m
    }

    /// The app with a mesh that has two round holes and its open border.
    fn with_holes() -> ScanCraftApp {
        let mut app = app();
        let mesh = plane_with_two_holes();
        let analysis = Mesher::analyze(&mesh);
        app.mesh = Some(MeshLayer::new(mesh, analysis, app.generation()));
        app.tool = Some(Tool::FillHoles);
        app
    }

    /// Both faces of a spherical cap with a 3 mm wall, normals out of the material.
    fn spherical_cap() -> Vec<Point3D> {
        let mut points = Vec::new();
        for (r, sign) in [(30.0f32, 1.0f32), (27.0, -1.0)] {
            let n = (4.0 * std::f32::consts::PI * r * r / 0.25) as usize;
            for i in 0..n {
                let z = 1.0 - 2.0 * (i as f32 + 0.5) / n as f32;
                if z < 0.5 {
                    break;
                }
                let phi = i as f32 * 2.399_963;
                let d = glam::Vec3::new((1.0 - z * z).sqrt() * phi.cos(), (1.0 - z * z).sqrt() * phi.sin(), z);
                points.push(Point3D { position: (d * r).to_array(), normal: (d * sign).to_array(), ..Point3D::new([0.0; 3]) });
            }
        }
        points
    }

    #[test]
    fn make_solid_replaces_the_mesh_with_a_closed_solid_and_undo_takes_it_back() {
        let points = spherical_cap();
        let mut app = app();
        // An imported pass: Make Solid reads each placed pass's own surface.
        add_fixed_pass(&mut app, 1, points, Transform::default());
        app.settings.whole_scene = true;
        app.settings.solid_cell_mm = 0.5;
        assert!(app.tool_blocked(Tool::MakeSolid).is_none());
        app.run_tool(Tool::MakeSolid);
        // (Longer than `finish_job` waits: the solve shares the thread pool with the other tests.)
        let t0 = Instant::now();
        while app.busy.is_some() && t0.elapsed() < Duration::from_secs(180) {
            app.poll_jobs();
            std::thread::sleep(Duration::from_millis(5));
        }
        let mesh = app.mesh.as_ref().expect("Make Solid gives a mesh");
        assert!(mesh.analysis.is_watertight, "{:?} · {:?}", mesh.analysis, app.current_toast());
        assert!(mesh.analysis.signed_volume_mm3 > 5_000.0, "{:?}", mesh.analysis);
        app.undo();
        assert!(app.mesh.is_none());
    }

    /// A 3 mm plate 24 mm square (0.6 mm grid) with a 5 mm hole at the origin whose bore was
    /// never scanned (a dark screw hole: the bracket-tab case), both faces and the sides.
    fn plate_with_dark_hole() -> Vec<Point3D> {
        let (half, t, r, s) = (12.0f32, 3.0f32, 2.5f32, 0.6f32);
        let mut v = Vec::new();
        let n = (2.0 * half / s) as i32;
        for i in 0..=n {
            for j in 0..=n {
                let (x, y) = (-half + i as f32 * s, -half + j as f32 * s);
                if x.hypot(y) < r {
                    continue;
                }
                v.push(Point3D::new([x, y, 0.0]).with_normal([0.0, 0.0, 1.0]));
                v.push(Point3D::new([x, y, -t]).with_normal([0.0, 0.0, -1.0]));
            }
        }
        let layers = (t / s).ceil() as i32;
        for l in 0..=layers {
            let z = -t * l as f32 / layers as f32;
            for i in 0..=n {
                let a = -half + i as f32 * s;
                for (p, nn) in [(Vec3::new(a, -half, z), -Vec3::Y), (Vec3::new(a, half, z), Vec3::Y), (Vec3::new(-half, a, z), -Vec3::X), (Vec3::new(half, a, z), Vec3::X)] {
                    v.push(Point3D::new(p.to_array()).with_normal(nn.to_array()));
                }
            }
        }
        v
    }

    /// Where the line from `o` along `d` crosses `mesh` (the parameters along `d`).
    fn crossings(mesh: &Mesh, o: Vec3, d: Vec3) -> Vec<f32> {
        let mut out = Vec::new();
        for t in &mesh.triangles {
            let [a, b, c] = t.indices.map(|i| Vec3::from_array(mesh.vertices[i as usize].position));
            let (e1, e2) = (b - a, c - a);
            let p = d.cross(e2);
            let det = e1.dot(p);
            if det.abs() < 1e-9 {
                continue;
            }
            let tv = o - a;
            let u = tv.dot(p) / det;
            let q = tv.cross(e1);
            let v = d.dot(q) / det;
            if u < 0.0 || v < 0.0 || u + v > 1.0 {
                continue;
            }
            out.push(e2.dot(q) / det);
        }
        out
    }

    #[test]
    fn the_keep_open_picker_falls_back_to_the_merged_model() {
        // An opened project with only a merged model: Make Solid gets that cloud as one scan, so
        // a click marks a place on it.
        let mut app = app();
        let g = app.generation();
        app.merged = Some(MergedLayer::new(PointCloud::from_points(table_and_block()), g, vec![], "Merged".into()));
        assert!(app.start_solid_picking());
        assert!(app.solid_picking.as_ref().is_some_and(|p| p.points.len() >= 100));
        // With nothing at all there is nothing to click on.
        app.merged = None;
        assert!(!app.start_solid_picking());
        assert!(app.solid_picking.is_none());
    }

    #[test]
    fn make_solid_keeps_the_places_marked_open() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_dark_hole(), Transform::default());
        app.settings.whole_scene = true;
        app.settings.solid_cell_mm = 0.5;
        let c = Vec3::new(0.0, 0.0, -1.5);
        // Without a mark, the solve closes the hole it never saw the inside of.
        app.run_tool(Tool::MakeSolid);
        finish_job(&mut app);
        let closed = app.mesh.as_ref().expect("a solid");
        assert!(closed.analysis.is_watertight, "{:?} {}", closed.analysis, app.status);
        assert!(crossings(&closed.mesh, c, Vec3::Z).iter().any(|s| s.abs() < 2.0), "the hole is closed without a mark");

        // The user clicks the hole in the Make Solid card's view (radius measured from the
        // scanned gap, about 2.5 mm) and makes the solid again.
        app.undo();
        app.open_tool(Tool::MakeSolid);
        assert!(app.solid_picking.is_some(), "the card's click targets");
        app.settings.solid_keep_radius_mm = 0.0;
        app.add_keep_open_site(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 0.0), Vec3::Z);
        assert!((app.solid_keep[0].radius_mm - 2.5).abs() < 0.8, "estimated radius {} from the scanned hole", app.solid_keep[0].radius_mm);
        app.run_tool(Tool::MakeSolid);
        finish_job(&mut app);
        let solid = app.mesh.as_ref().expect("a solid");
        assert!(solid.analysis.is_watertight, "{:?} {} · kept open: {}", solid.analysis, app.status, app.solid_keep.len());
        assert!(app.status.contains("1 place kept open"), "{}", app.status);
        assert!(crossings(&solid.mesh, c, Vec3::Z).is_empty(), "the kept place is open: {:?}", crossings(&solid.mesh, c, Vec3::Z));
        let across = |d: Vec3| {
            let x = crossings(&solid.mesh, c, d);
            let pos = x.iter().copied().filter(|s| *s > 0.0).fold(f32::MAX, f32::min);
            let neg = x.iter().copied().filter(|s| *s < 0.0).fold(f32::MIN, f32::max);
            (pos < f32::MAX && neg > f32::MIN).then_some(pos - neg)
        };
        for d in [Vec3::X, Vec3::Y] {
            let w = across(d).expect("a bore wall");
            assert!((w - 5.0).abs() < 0.8, "opening {w:.2} mm across (the scan's free radius is 2.5 mm)");
        }
        // Taking the mark back removes it (the card's Remove button).
        app.remove_keep_open_site(0);
        assert!(app.solid_keep.is_empty());
    }

    #[test]
    fn kept_open_places_move_with_the_project_frame_and_come_back_on_undo() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_dark_hole(), Transform::default());
        app.open_tool(Tool::MakeSolid);
        app.settings.solid_keep_radius_mm = 2.0;
        app.add_keep_open_site(Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::X);
        assert_eq!(app.solid_keep.len(), 1);
        let t = rt(glam::Quat::from_rotation_z(std::f32::consts::FRAC_PI_2), Vec3::new(10.0, 0.0, 0.0));
        app.move_project_frame(t, "Move");
        // The mark is in the project frame: it turns and moves with the passes and the mesh.
        let site = app.solid_keep.first().expect("the mark moved with the frame");
        assert!(Vec3::from_array(site.centre).distance(Vec3::new(10.0, 1.0, 0.0)) < 1e-3, "centre {:?}", site.centre);
        assert!(Vec3::from_array(site.normal).distance(Vec3::new(0.0, 1.0, 0.0)) < 1e-3, "normal {:?}", site.normal);
        assert_eq!(site.radius_mm, 2.0);
        // The click targets were a copy of the old points: they were read again, at the new place.
        assert!(app.solid_picking.is_some(), "Make Solid is still open and can be clicked");
        // Undo puts the frame and the mark back together.
        app.undo();
        let site = app.solid_keep.first().expect("undo brings the mark back");
        assert_eq!(site.centre, [1.0, 0.0, 0.0]);
        assert_eq!(site.normal, [1.0, 0.0, 0.0]);
    }

    #[test]
    fn a_stale_kept_open_mark_reports_that_it_could_not_cut() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_dark_hole(), Transform::default());
        app.settings.whole_scene = true;
        app.settings.solid_cell_mm = 0.5;
        // A mark left far from the part (an orientation after the mark was set): nothing cut.
        app.solid_keep.push(crate::model::SolidKeepSite { centre: [50.0, 50.0, 50.0], normal: [0.0, 0.0, 1.0], radius_mm: 2.0 });
        app.run_tool(Tool::MakeSolid);
        finish_job(&mut app);
        assert!(app.mesh.as_ref().is_some_and(|m| m.analysis.is_watertight), "{}", app.status);
        assert!(app.status.contains("no place could be cut open"), "{}", app.status);
        assert!(!app.status.contains("kept open"), "the status must not claim a cut: {}", app.status);
    }

    #[test]
    fn a_kept_open_mark_off_the_solid_is_not_counted_in_the_status() {
        // Two marks, one on the scanned hole and one stale far from the part: the status must
        // say that only one was kept open, not repeat the number of marks.
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_dark_hole(), Transform::default());
        app.settings.whole_scene = true;
        app.settings.solid_cell_mm = 0.5;
        app.open_tool(Tool::MakeSolid);
        let points: Vec<(Vec3, Vec3)> = app.solid_picking.as_ref().expect("click targets").points.as_ref().clone();
        let (rim, rim_n) = points.iter().copied().min_by(|a, b| a.0.length().total_cmp(&b.0.length())).expect("a rim point");
        app.settings.solid_keep_radius_mm = 2.5;
        app.add_keep_open_site(Vec3::ZERO, rim, rim_n);
        assert_eq!(app.solid_keep.len(), 1, "{}", app.status);
        app.solid_keep.push(crate::model::SolidKeepSite { centre: [50.0, 50.0, 50.0], normal: [0.0, 0.0, 1.0], radius_mm: 2.5 });
        app.run_tool(Tool::MakeSolid);
        finish_job(&mut app);
        assert!(app.status.contains("1 of 2 places kept open"), "{}", app.status);
        assert!(app.status.contains("1 mark lies outside the solid"), "{}", app.status);
        assert!(!app.status.contains(" · 2 places kept open"), "the stale mark is claimed: {}", app.status);
    }

    #[test]
    fn the_kept_open_status_counts_the_places_that_were_cut() {
        assert_eq!(kept_open_message(2, 2, 0), " · 2 places kept open");
        assert_eq!(kept_open_message(1, 1, 0), " · 1 place kept open");
        assert_eq!(kept_open_message(0, 1, 0), " · no place could be cut open: 1 mark lies outside the solid");
        assert_eq!(kept_open_message(1, 2, 0), " · 1 of 2 places kept open: 1 mark lies outside the solid");
        assert_eq!(kept_open_message(1, 3, 0), " · 1 of 3 places kept open: 2 marks lie outside the solid");
        assert_eq!(kept_open_message(0, 0, 0), "");
    }

    #[test]
    fn the_kept_open_status_gives_the_reason_when_the_mark_has_no_usable_axis() {
        // A mark without a direction (or radius) is not "outside the solid": it could not be cut.
        assert_eq!(kept_open_message(0, 1, 1), " · no place could be cut open: 1 mark could not be cut");
        assert_eq!(kept_open_message(0, 2, 2), " · no place could be cut open: 2 marks could not be cut");
        assert_eq!(kept_open_message(1, 2, 1), " · 1 of 2 places kept open: 1 mark could not be cut");
        // Both reasons in one line: outside first, then could not be cut.
        assert_eq!(kept_open_message(1, 3, 1), " · 1 of 3 places kept open: 1 mark lies outside the solid, 1 mark could not be cut");
        assert_eq!(kept_open_message(0, 2, 1), " · no place could be cut open: 1 mark lies outside the solid, 1 mark could not be cut");
    }

    #[test]
    fn a_click_on_solid_surface_marks_nothing_without_a_radius() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_dark_hole(), Transform::default());
        app.open_tool(Tool::MakeSolid);
        let points: Vec<(Vec3, Vec3)> = app.solid_picking.as_ref().expect("click targets").points.as_ref().clone();
        let (plate, plate_n) = points.iter().copied().find(|(q, _)| q.z.abs() < 1e-4 && q.x.hypot(q.y) > 8.0).expect("a point on the plate");
        // No radius set: the click would cut a silent 1 mm bore, so no place is marked.
        app.settings.solid_keep_radius_mm = 0.0;
        app.add_keep_open_site(plate, plate, plate_n);
        assert!(app.solid_keep.is_empty(), "{:?} · {}", app.solid_keep, app.status);
        assert!(app.status.contains("No hole found here"), "{}", app.status);
        // A click into the scanned hole does mark it (the gap is wider than the point spacing).
        let (rim, rim_n) = points.iter().copied().min_by(|a, b| a.0.length().total_cmp(&b.0.length())).expect("a rim point");
        app.add_keep_open_site(Vec3::ZERO, rim, rim_n);
        assert_eq!(app.solid_keep.len(), 1, "{}", app.status);
        assert!((app.solid_keep[0].radius_mm - 2.5).abs() < 0.8, "estimated radius {}", app.solid_keep[0].radius_mm);
        // With a radius set, a click on solid surface marks an opening of that radius.
        app.settings.solid_keep_radius_mm = 2.0;
        app.add_keep_open_site(plate, plate, plate_n);
        assert_eq!(app.solid_keep.len(), 2);
        assert_eq!(app.solid_keep[1].radius_mm, 2.0);
    }

    #[test]
    fn marking_a_kept_open_place_is_an_unsaved_change() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_dark_hole(), Transform::default());
        app.open_tool(Tool::MakeSolid);
        app.settings.solid_keep_radius_mm = 2.0;
        app.project.saved_generation = app.next_generation;
        assert!(!app.dirty());
        app.add_keep_open_site(Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::Z);
        assert_eq!(app.solid_keep.len(), 1);
        assert!(app.dirty(), "marking a place must ask to save on close");
        app.project.saved_generation = app.next_generation;
        assert!(!app.dirty());
        app.remove_keep_open_site(0);
        assert!(app.dirty(), "removing one must ask too");
    }

    #[test]
    fn scaling_a_pass_clears_the_kept_open_places_and_undo_brings_them_back() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_dark_hole(), Transform::default());
        app.solid_keep.push(crate::model::SolidKeepSite { centre: [1.0, 0.0, 0.0], normal: [0.0, 0.0, 1.0], radius_mm: 2.0 });
        app.scale_pass(1, 1000.0);
        assert!(app.solid_keep.is_empty(), "a scaled pass moves the marks off the solid");
        assert!(app.status.contains("cleared 1 kept-open place"), "{}", app.status);
        app.undo();
        assert_eq!(app.solid_keep.len(), 1, "undo restores the marks with the points");
    }

    #[test]
    fn the_close_tunnels_setting_reaches_make_solid_and_is_saved_with_the_project() {
        // Off by default: it can close real holes seen from one side only, so the user decides
        // (2026-12-03).
        let mut s = Settings::default();
        assert!(!s.solid_close_tunnels, "Close tunnels is the user's choice, off by default");
        assert!(SolidJob::from_settings(&s, Vec::new()).config.surgery.is_none(), "off: Make Solid runs no surgery");
        s.solid_close_tunnels = true;
        assert!(SolidJob::from_settings(&s, Vec::new()).config.surgery.is_some(), "the checkbox reaches Make Solid");
        // Saved with the project's processing settings, so a reopened project records how its
        // result was made (like the cell size and the marker switch).
        let mut app = app();
        app.settings.solid_close_tunnels = true;
        assert_eq!(app.processing_settings().get("solid_close_tunnels"), Some(&serde_json::json!(true)));
        app.settings.solid_close_tunnels = false;
        assert_eq!(app.processing_settings().get("solid_close_tunnels"), Some(&serde_json::json!(false)));
    }

    /// A closed component with the given genus, as `topo::analyze` reports it.
    fn closed_component(genus: i64) -> scancraft_mesh::solid::ComponentStats {
        scancraft_mesh::solid::ComponentStats { genus, closed: true, ..Default::default() }
    }

    /// A closed component with the given genus and `kept_open` kept-open places cut through it.
    fn closed_component_kept(genus: i64, kept_open: usize) -> scancraft_mesh::solid::ComponentStats {
        scancraft_mesh::solid::ComponentStats { genus, closed: true, kept_open, ..Default::default() }
    }

    /// An open component: `topo::analyze` gives it genus -1.
    fn open_component() -> scancraft_mesh::solid::ComponentStats {
        scancraft_mesh::solid::ComponentStats { genus: -1, closed: false, ..Default::default() }
    }

    #[test]
    fn the_solid_message_says_how_many_tunnels_were_closed() {
        let analysis = Mesher::analyze(&Mesh::default());
        let names: Vec<(u8, String)> = Vec::new();
        let mut report = scancraft_mesh::SolidReport::default();
        // The surgery off (the default) and a run with nothing to close say nothing.
        assert!(!solid_message(&report, &analysis, &names, false).contains("tunnel"));
        assert!(!solid_message(&report, &analysis, &names, true).contains("tunnel"));
        report.surgery.kept = 2;
        let message = solid_message(&report, &analysis, &names, true);
        // A closed tunnel may have been an opening of the part: the line says Undo takes it back.
        assert!(message.ends_with(" · 2 tunnels closed · Undo if one was an opening"), "{message}");
        report.surgery.kept = 1;
        assert!(solid_message(&report, &analysis, &names, true).ends_with(" · 1 tunnel closed · Undo if one was an opening"));
    }

    #[test]
    fn the_solid_message_says_what_close_tunnels_left() {
        let analysis = Mesher::analyze(&Mesh::default());
        let names: Vec<(u8, String)> = Vec::new();
        let mut report = scancraft_mesh::SolidReport::default();
        report.topology.components = vec![closed_component(6)];
        // On, but every cut refused: the user hears that it ran and what is still there.
        let message = solid_message(&report, &analysis, &names, true);
        assert!(message.ends_with(" · no tunnel could be closed · 6 tunnels or openings left"), "{message}");
        // On, some closed and some left (the Revo shell: genus 10 -> 4).
        report.surgery.kept = 6;
        report.topology.components = vec![closed_component(4)];
        let message = solid_message(&report, &analysis, &names, true);
        assert!(message.ends_with(" · 6 tunnels closed, 4 tunnels or openings left · Undo if one was an opening"), "{message}");
        report.topology.components = vec![closed_component(1)];
        assert!(solid_message(&report, &analysis, &names, true).contains(" · 6 tunnels closed, 1 tunnel or opening left · "));
        // On: never a suggestion to turn it on.
        assert!(!solid_message(&report, &analysis, &names, true).contains("turn on"));
    }

    #[test]
    fn the_solid_message_tells_what_is_left_when_close_tunnels_is_off() {
        let analysis = Mesher::analyze(&Mesh::default());
        let names: Vec<(u8, String)> = Vec::new();
        let mut report = scancraft_mesh::SolidReport::default();
        report.topology.components = vec![closed_component(6)];
        // Off: the user hears how many handles are left and the checkbox to turn on, by its label.
        let message = solid_message(&report, &analysis, &names, false);
        assert!(message.ends_with(" · 6 tunnels or openings · turn on \"Close tunnels where the scan has no data\" if some are not in the part"), "{message}");
        assert!(message.contains(CLOSE_TUNNELS_LABEL));
        // One handle, singular; none, silence.
        report.topology.components[0].genus = 1;
        assert!(solid_message(&report, &analysis, &names, false).contains(" · 1 tunnel or opening · "));
        report.topology.components[0].genus = 0;
        assert!(!solid_message(&report, &analysis, &names, false).contains("tunnel"));
    }

    #[test]
    fn the_tunnel_count_ignores_open_components() {
        // An open component counts -1 in `genus_total`: next to a closed genus-6 component it must
        // not make the count 5. Open components have no genus, so they add nothing (the line
        // already says "not watertight" for them).
        let analysis = Mesher::analyze(&Mesh::default());
        let names: Vec<(u8, String)> = Vec::new();
        let mut report = scancraft_mesh::SolidReport::default();
        report.topology.components = vec![closed_component(6), open_component()];
        assert_eq!(report.topology.genus_total(), 5, "the sentinel this guards against");
        assert_eq!(solid_tunnels_left(&report), 6);
        assert!(solid_message(&report, &analysis, &names, false).contains(" · 6 tunnels or openings · "));
        report.topology.components = vec![open_component(), open_component()];
        assert_eq!(solid_tunnels_left(&report), 0);
        assert!(!solid_message(&report, &analysis, &names, false).contains("tunnel"));
        assert!(!solid_message(&report, &analysis, &names, true).contains("tunnel"));
    }

    #[test]
    fn the_tunnel_count_leaves_out_the_places_kept_open() {
        // Each kept-open cut is a handle the user asked for: not counted, and no hint to close it.
        let analysis = Mesher::analyze(&Mesh::default());
        let names: Vec<(u8, String)> = Vec::new();
        let mut report = scancraft_mesh::SolidReport::default();
        report.topology.components = vec![closed_component_kept(2, 2)];
        report.keep_open_cut_sites = 2;
        assert_eq!(solid_tunnels_left(&report), 0);
        assert!(!solid_message(&report, &analysis, &names, false).contains("tunnel"));
        assert!(!solid_message(&report, &analysis, &names, true).contains("tunnel"));
        report.topology.components = vec![closed_component_kept(5, 2)];
        assert!(solid_message(&report, &analysis, &names, false).contains(" · 3 tunnels or openings · "));
        // More cut sites than handles (a cut through an opening the solid already had): never below 0.
        report.topology.components = vec![closed_component_kept(1, 3)];
        report.keep_open_cut_sites = 3;
        assert_eq!(solid_tunnels_left(&report), 0);
    }

    #[test]
    fn a_kept_open_cut_takes_a_handle_off_only_the_component_it_goes_through() {
        // An invented tunnel in the closed part, the one kept-open cut on an open fragment: the
        // tunnel is still counted and the hint still shows.
        let analysis = Mesher::analyze(&Mesh::default());
        let names: Vec<(u8, String)> = Vec::new();
        let mut report = scancraft_mesh::SolidReport::default();
        let mut fragment = open_component();
        fragment.kept_open = 1;
        report.topology.components = vec![closed_component(1), fragment];
        report.keep_open_cut_sites = 1;
        assert_eq!(solid_tunnels_left(&report), 1);
        assert!(solid_message(&report, &analysis, &names, false).contains(" · 1 tunnel or opening · turn on "));
        // Two closed parts: the cut through one never hides the tunnel of the other.
        report.topology.components = vec![closed_component(1), closed_component_kept(1, 1)];
        assert_eq!(solid_tunnels_left(&report), 1);
        // A component with more cuts than handles takes nothing off the others.
        report.topology.components = vec![closed_component(2), closed_component_kept(0, 2)];
        report.keep_open_cut_sites = 2;
        assert_eq!(solid_tunnels_left(&report), 2);
    }

    #[test]
    fn the_tunnel_clause_comes_after_the_offset_problems() {
        let analysis = Mesher::analyze(&Mesh::default());
        let names: Vec<(u8, String)> = vec![(1, "Scan 1".into()), (2, "Scan 2".into())];
        let mut report = scancraft_mesh::SolidReport::default();
        report.scan_skips = vec![(2, "misalignment, not a bias: fitted 2.00 deg".into())];
        report.topology.components = vec![closed_component(3)];
        let message = solid_message(&report, &analysis, &names, false);
        let offsets = message.find("Scan 2: correction refused").unwrap_or_else(|| panic!("no offset line: {message}"));
        let tunnels = message.find("3 tunnels or openings").unwrap_or_else(|| panic!("no tunnel clause: {message}"));
        assert!(offsets < tunnels, "{message}");
    }

    fn mesh_job() -> JobResult {
        let mesh = Mesh::default();
        let analysis = Mesher::analyze(&mesh);
        JobResult::Mesh { mesh, analysis, message: "Meshed".into(), offsets: None }
    }

    #[test]
    fn the_fill_holes_message_counts_failed_patches_and_the_border() {
        assert_eq!(fill_holes_message(79, 3, 1200, 13, false, true), "Filled 79 of 82 holes (+1,200 triangles) · 3 could not be patched · 13 openings left, including the scan border");
        assert_eq!(fill_holes_message(1, 0, 40, 1, false, true), "Filled 1 hole (+40 triangles) · 1 opening left, including the scan border");
        assert_eq!(fill_holes_message(5, 0, 40, 0, true, false), "Filled 5 holes (+40 triangles) · the mesh is watertight");
        assert_eq!(fill_holes_message(2, 1, 9, 4, false, false), "Filled 2 of 3 holes (+9 triangles) · 1 could not be patched · 4 openings left");
    }

    #[test]
    fn fill_holes_closes_only_the_holes_chosen_in_the_view() {
        let mut app = with_holes();
        app.settings.fill_max_mm = 1000.0;
        app.refresh_holes();
        let h = app.holes.as_ref().expect("holes found");
        assert_eq!(h.holes.len(), 3, "the border and two holes: {:?}", h.holes.iter().map(|h| h.perimeter_mm).collect::<Vec<_>>());
        // All chosen at this size limit except the border.
        assert_eq!(h.chosen(), vec![1, 2]);

        // The user clicks hole 2 to keep it open: only hole 1 is applied.
        app.toggle_hole(2);
        assert_eq!(app.holes.as_ref().unwrap().chosen(), vec![1]);
        app.run_tool(Tool::FillHoles);
        finish_job(&mut app);
        let mesh = app.mesh.as_ref().expect("still a mesh");
        let left = scancraft_mesh::HoleFiller::find_holes(&mesh.mesh);
        assert_eq!(left.len(), 2, "the border and the kept hole stay open: {:?}", left.iter().map(|h| h.perimeter_mm).collect::<Vec<_>>());
        assert!(app.status.contains("Filled 1 hole") && app.status.contains("2 openings left"), "{}", app.status);
        // The hole that was filled is closed: no loop near its centre remains.
        assert!(left.iter().all(|h| Vec3::from_array(h.centroid).distance(Vec3::new(10.0, 20.0, 0.0)) > 7.0));
        assert!(left.iter().any(|h| Vec3::from_array(h.centroid).distance(Vec3::new(30.0, 20.0, 0.0)) < 7.0));

        // Undo brings the mesh and the holes back.
        app.undo();
        assert_eq!(scancraft_mesh::HoleFiller::find_holes(&app.mesh.as_ref().unwrap().mesh).len(), 3);
    }

    #[test]
    fn keeping_every_hole_fills_nothing() {
        let mut app = with_holes();
        app.settings.fill_max_mm = 1000.0;
        app.refresh_holes();
        app.keep_all_holes();
        assert_eq!(app.holes.as_ref().unwrap().split(), (0, 3));
        let before = app.mesh.as_ref().unwrap().mesh.triangles.len();
        let steps = app.history.timeline().len();
        app.run_tool(Tool::FillHoles);
        finish_job(&mut app);
        assert_eq!(app.mesh.as_ref().unwrap().mesh.triangles.len(), before, "no triangles added");
        assert!(app.status.contains("No hole is marked to fill"), "{}", app.status);
        assert_eq!(app.history.timeline().len(), steps, "nothing to undo");
    }

    #[test]
    fn the_size_limit_is_the_starting_choice_until_a_hole_is_picked() {
        let mut app = with_holes();
        app.settings.fill_max_mm = 60.0;
        app.settings.fill_keep_largest = true;
        app.refresh_holes();
        assert_eq!(app.holes.as_ref().unwrap().chosen(), vec![1, 2], "both 5 mm holes fit, the border is kept");
        // The slider moves: the starting choice follows it.
        app.settings.fill_max_mm = 10.0;
        app.refresh_holes();
        assert_eq!(app.holes.as_ref().unwrap().chosen(), Vec::<usize>::new(), "nothing fits 10 mm");
        // A hole picked by hand holds when the slider moves again.
        app.toggle_hole(2);
        app.settings.fill_max_mm = 1000.0;
        app.refresh_holes();
        assert_eq!(app.holes.as_ref().unwrap().chosen(), vec![2], "the hand pick stays");
        // Fill all chooses the border too; Keep all clears the choice.
        app.fill_all_holes();
        assert_eq!(app.holes.as_ref().unwrap().chosen(), vec![0, 1, 2]);
        app.keep_all_holes();
        assert_eq!(app.holes.as_ref().unwrap().chosen(), Vec::<usize>::new());
        // The outline is recoloured with the choice (a new layer each time the choice changes).
        app.refresh_holes();
        let first = app.holes.as_ref().unwrap().outline.as_ref().map(|(k, _)| *k);
        app.refresh_holes();
        let again = app.holes.as_ref().unwrap().outline.as_ref().map(|(k, _)| *k);
        assert_eq!(first, again, "the outline is not rebuilt without a change");
        app.toggle_hole(0);
        app.refresh_holes();
        let toggled = app.holes.as_ref().unwrap().outline.as_ref().map(|(k, _)| *k);
        assert_ne!(first, toggled, "a picked hole recolours the outline");
    }

    #[test]
    fn undoing_a_mesh_shows_the_merged_model_again() {
        let mut app = app();
        add_pass(&mut app, 1, AlignState::Reference);
        let g = app.generation();
        app.merged = Some(MergedLayer::new(PointCloud::from_points(vec![Point3D::new([0.0; 3])]), g, vec![1], "Merged".into()));
        app.spawn_undoable("Meshing", "Make Solid", mesh_job);
        finish_job(&mut app);
        assert!(app.mesh.is_some() && !app.merged.as_ref().unwrap().layer.visible, "the mesh hides the merged model");
        app.undo();
        assert!(app.mesh.is_none());
        assert!(app.merged.as_ref().unwrap().layer.visible, "nothing else is shown, so the merged model is");
        app.redo();
        assert!(app.mesh.is_some() && !app.merged.as_ref().unwrap().layer.visible, "redo shows the mesh alone again");
    }

    #[test]
    fn undoing_a_mesh_without_a_merged_model_shows_the_passes() {
        let mut app = app();
        add_pass(&mut app, 1, AlignState::Reference);
        add_pass(&mut app, 2, AlignState::Unaligned);
        app.spawn_undoable("Meshing", "Make Solid", mesh_job);
        finish_job(&mut app);
        assert!(app.passes.iter().all(|p| !p.layer.visible));
        app.undo();
        assert!(app.passes.iter().all(|p| p.layer.visible));
    }

    #[test]
    fn a_cleaning_that_drops_the_only_visible_result_shows_the_passes() {
        let mut app = app();
        add_pass(&mut app, 1, AlignState::Reference);
        let g = app.generation();
        app.merged = Some(MergedLayer::new(PointCloud::from_points(vec![Point3D::new([0.0; 3])]), g, vec![1], "Merged".into()));
        // The merged model is the only layer shown (as after Merge: it hides its passes).
        app.passes[0].layer.visible = false;
        app.apply_cleaned(vec![(1, PointCloud::from_points(vec![Point3D::new([1.0, 0.0, 0.0])]))], None);
        assert!(app.merged.is_none(), "the merged model was made from the old pass");
        assert!(app.passes[0].layer.visible, "the pass is shown instead of an empty view");
    }

    #[test]
    fn deleting_the_only_visible_pass_shows_the_other_one() {
        let mut app = app();
        add_pass(&mut app, 1, AlignState::Reference);
        add_pass(&mut app, 2, AlignState::Unaligned);
        app.passes[0].layer.visible = false;
        app.delete_pass(2);
        assert_eq!(app.passes.len(), 1);
        assert!(app.passes[0].layer.visible, "the view is not left empty");
    }

    #[test]
    fn a_timeline_jump_restores_its_view_and_frames_the_data_without_one() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let stored = glam::Vec3::new(10.0, 20.0, 30.0);
        app.camera.target = stored;
        app.record_step("Move the project");
        app.camera.target = glam::Vec3::new(5000.0, 5000.0, 5000.0);
        app.jump_to_step(0);
        assert_eq!(app.camera.target, stored, "the view the step was left with, not a fit");
        // A step without a stored view still frames what is visible there.
        app.history = crate::model::History::default();
        let mut old = app.snapshot("Old step");
        old.camera = None;
        app.history.push(old);
        app.camera.target = glam::Vec3::new(5000.0, 5000.0, 5000.0);
        app.jump_to_step(0);
        let b = app.data_bbox().expect("the pass is visible");
        assert!(app.camera.target.distance(b.center()) < 1.0, "framed on the visible geometry: {:?} vs {:?}", app.camera.target, b.center());
    }

    #[test]
    fn marker_dots_follow_a_previewed_alignment() {
        let mut app = app();
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        app.passes[0].markers.push(PassMarker::tracked([10.0, 0.0, 0.0], true));
        let before = app.marker_points(&app.passes[0]);
        assert_eq!(before, vec![glam::Vec3::new(10.0, 0.0, 0.0)], "at the pass's own pose");
        // Align Pass previews the pass at a new pose: its markers are drawn there too.
        let t = scancraft_align::rigid(glam::Quat::from_rotation_z(0.5), glam::Vec3::new(30.0, 0.0, 0.0));
        let g = app.generation();
        let quality = Quality { overlap: 0.5, rmse_mm: 0.2, visibility_conflict: 0.0, inliers: 1000, ..Quality::NONE };
        app.align_preview = Some(AlignPreview { pass: 2, method: AlignMethod::Auto, alignment: Alignment { transform: t, quality }, check: None, placements: Vec::new(), shown: 0, layer: CloudLayer::new(PointCloud::new(), g) });
        let after = app.marker_points(&app.passes[0]);
        assert_eq!(after, vec![t.transform_point3(glam::Vec3::new(10.0, 0.0, 0.0))]);
        assert_ne!(before, after, "the dot no longer floats at the old pose");
        // Refine All's preview moves the pass too, and its markers follow the refined pose.
        app.align_preview = None;
        let refined = scancraft_align::rigid(glam::Quat::from_rotation_x(0.2), glam::Vec3::new(0.0, 20.0, 0.0));
        app.poses_preview = Some(PosesPreview {
            proposal: Proposal::Refine(Box::new(RefineOutcome { poses: vec![(2, refined)], edges: Vec::new(), qualities: Vec::new(), seconds: 0.0 })),
            layers: Vec::new(),
        });
        assert_eq!(app.marker_points(&app.passes[0]), vec![refined.transform_point3(glam::Vec3::new(10.0, 0.0, 0.0))]);
    }

    #[test]
    fn export_opens_on_a_mesh_format_once_a_mesh_exists_unless_the_user_chose() {
        let mut app = with_results();
        assert_eq!(app.settings.export_format, ExportFormat::PlyCloud);
        app.refresh_export_defaults();
        assert_eq!(app.settings.export_format, ExportFormat::StlMesh);
        assert!(app.settings.export_path.ends_with(".stl"), "{}", app.settings.export_path);

        // A point format picked on purpose stays.
        let mut app = with_results();
        app.open_tool(Tool::Export(ExportFormat::PlyCloud));
        app.refresh_export_defaults();
        assert_eq!(app.settings.export_format, ExportFormat::PlyCloud);

        // The mesh goes away (Undo): the automatic switch goes back too.
        let mut app = with_results();
        app.refresh_export_defaults();
        assert_eq!(app.settings.export_format, ExportFormat::StlMesh);
        app.mesh = None;
        app.refresh_export_defaults();
        assert_eq!(app.settings.export_format, ExportFormat::PlyCloud);

        // No mesh: nothing changes.
        let mut plain = ScanCraftApp::new(Arc::new(Runtime::new().unwrap()), StartConnection::None, None);
        add_pass(&mut plain, 1, AlignState::Reference);
        plain.refresh_export_defaults();
        assert_eq!(plain.settings.export_format, ExportFormat::PlyCloud);
    }

    #[test]
    fn a_relative_export_file_goes_to_the_project_folder_and_is_named_after_the_project() {
        let dir = std::env::temp_dir().join(format!("scancraft-export-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let mut app = with_results();
        app.project.name = "Shell part: v2".into();
        app.project.path = Some(dir.clone());
        app.refresh_export_defaults();
        app.set_export_format(ExportFormat::StlMesh);
        assert_eq!(app.settings.export_path, "Shell part_ v2.stl");
        assert_eq!(app.export_target(), dir.join("Shell part_ v2.stl"));
        app.settings.export_path = "sub/out.obj".into();
        app.settings.export_path_chosen = true;
        assert_eq!(app.export_target(), dir.join("sub/out.obj"));
        // An absolute path is left alone.
        let abs = dir.join("elsewhere.stl");
        app.settings.export_path = abs.display().to_string();
        assert_eq!(app.export_target(), abs);
        // Exporting writes there and the message names the absolute file.
        app.settings.export_path = "sub/out.stl".into();
        app.run_tool(Tool::Export(ExportFormat::StlMesh));
        finish_job(&mut app);
        let written = dir.join("sub").join("out.stl");
        assert!(written.exists(), "{}", app.status);
        assert!(app.status.contains(&app.export_target().display().to_string()), "{}", app.status);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_unsaved_project_exports_into_documents_scancraft() {
        let mut app = app();
        app.refresh_export_defaults();
        assert!(app.project.path.is_none());
        let target = app.export_target();
        assert!(target.is_absolute());
        assert!(target.ends_with(std::path::Path::new("ScanCraft").join("Untitled project.ply")), "{target:?}");
    }

    #[test]
    fn the_stage_after_opening_fits_the_project() {
        let mut a = app();
        assert_eq!(a.stage_for_project(), None);
        add_pass(&mut a, 1, AlignState::Reference);
        assert_eq!(a.stage_for_project(), Some(Stage::Clean));
        add_pass(&mut a, 2, AlignState::aligned(AlignMethod::PointPairs, None));
        assert_eq!(a.stage_for_project(), Some(Stage::Align));
        let g = a.generation();
        a.merged = Some(MergedLayer::new(PointCloud::from_points(vec![Point3D::new([0.0; 3])]), g, vec![1, 2], "Merged".into()));
        assert_eq!(a.stage_for_project(), Some(Stage::Mesh));
    }

    #[test]
    fn the_window_title_names_the_version() {
        assert_eq!(crate::ui_shell::window_title(), format!("ScanCraft {}", env!("CARGO_PKG_VERSION")));
    }

    #[test]
    fn a_failed_make_solid_keeps_the_old_mesh_and_its_offset_summary() {
        // The summary belongs to the mesh it was made with: a run that fails must not take it
        // away while the old mesh stays.
        let mut app = with_results();
        app.solid_offsets = Some(vec![SolidOffsetLine { label: "Scan 1".into(), text: "moved 0.15 mm along its surface".into(), tip: None, problem: false }]);
        // The passes hold points without normals, so Make Solid fails after it starts.
        app.run_tool(Tool::MakeSolid);
        finish_job(&mut app);
        assert!(app.mesh.is_some(), "the old mesh stays");
        assert_eq!(app.solid_offsets.as_ref().map(Vec::len), Some(1), "the failed run did not take the old summary away");
        assert_eq!(app.tone, Tone::Error);
    }

    #[test]
    fn accepting_an_alignment_after_merge_shows_the_passes_instead_of_an_empty_view() {
        // Accept clears the merged model itself, before asking the results to be invalidated: no
        // mesh is there, so nothing was "dropped", and the view used to stay empty.
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        app.merge_passes();
        finish_job(&mut app);
        assert!(app.merged.is_some(), "{}", app.status);
        assert!(app.passes.iter().all(|p| !p.layer.visible), "Merge hides the passes");
        let g = app.generation();
        let quality = Quality { overlap: 0.5, rmse_mm: 0.2, visibility_conflict: 0.0, inliers: 1000, ..Quality::NONE };
        let transform = scancraft_align::rigid(glam::Quat::from_rotation_z(0.3), glam::Vec3::new(5.0, 0.0, 0.0));
        app.align_preview = Some(AlignPreview { pass: 2, method: AlignMethod::Auto, alignment: Alignment { transform, quality }, check: None, placements: Vec::new(), shown: 0, layer: CloudLayer::new(PointCloud::new(), g) });
        app.accept_preview();
        assert!(app.merged.is_none(), "the merged model was made before the pass moved");
        assert!(app.passes.iter().any(|p| p.layer.visible), "the view is not left empty: {:?}", app.status);
    }

    #[test]
    fn resetting_an_alignment_after_merge_shows_the_passes_instead_of_an_empty_view() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        app.merge_passes();
        finish_job(&mut app);
        assert!(app.merged.is_some() && app.passes.iter().all(|p| !p.layer.visible));
        app.reset_alignment(2);
        assert!(app.merged.is_none());
        assert!(app.passes.iter().any(|p| p.layer.visible), "the view is not left empty: {:?}", app.status);
    }

    #[test]
    fn accepting_an_alignment_drops_stale_results_and_undo_restores_them() {
        let mut app = with_results();
        let g = app.generation();
        let quality = Quality { overlap: 0.5, rmse_mm: 0.2, visibility_conflict: 0.0, inliers: 1000, ..Quality::NONE };
        let transform = scancraft_align::rigid(glam::Quat::from_rotation_z(0.3), glam::Vec3::new(5.0, 0.0, 0.0));
        app.align_preview = Some(AlignPreview { pass: 2, method: AlignMethod::Auto, alignment: Alignment { transform, quality }, check: None, placements: Vec::new(), shown: 0, layer: CloudLayer::new(PointCloud::new(), g) });
        app.accept_preview();
        assert!(app.mesh.is_none(), "the mesh was made before the pass moved");
        assert!(app.working_source() == "Scan passes");
        assert!(app.current_toast().is_some_and(|t| t.contains("Undo restores them")));
        app.undo();
        assert!(app.mesh.is_some());
        assert_eq!(app.passes[1].meta.alignment, AlignState::Unaligned);
    }

    #[test]
    fn moving_a_pass_closes_an_open_isolate_object_tool() {
        let mut app = with_results();
        let input = app.working_cloud();
        let g = app.generation();
        app.object_picking = Some(ObjectPicking::new(input, g, CleanTarget::Merged, None));
        app.tool = Some(Tool::IsolateObject);
        app.invalidate_derived("Pass 2 was aligned");
        assert!(app.object_picking.is_none() && app.tool.is_none(), "the tool worked on the old cloud");
    }

    #[test]
    fn pass_rename_validates_and_round_trips_through_history_and_disk() {
        let mut a = app();
        add_pass(&mut a, 1, AlignState::Reference);
        add_pass(&mut a, 2, AlignState::Unaligned);
        a.rename_pass(2, " ");
        a.rename_pass(2, " pass 1 ");
        assert_eq!(a.passes[1].name, "Pass 2");
        a.rename_pass(2, " Inside ");
        assert_eq!(a.passes[1].name, "Inside");
        a.undo();
        assert_eq!(a.passes[1].name, "Pass 2");
        a.redo();
        assert_eq!(a.passes[1].name, "Inside");
        let dir = temp_dir("rename-pass");
        let folder = dir.join("Renamed");
        a.save_project(folder.clone());
        wait_for_jobs(&mut a, Duration::from_secs(60));
        assert_eq!(scancraft_io::project::load_project(&folder).unwrap().0.passes[1].name, "Inside");
        release(&mut a);
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn align_all_needs_the_reference_pass() {
        let mut app = app();
        for (id, state) in [(1, AlignState::Reference), (2, AlignState::Unaligned), (3, AlignState::Unaligned)] {
            add_pass(&mut app, id, state);
        }
        assert_eq!(app.align_all_blocked(), None);
        let g = app.generation();
        app.passes[0].layer = CloudLayer::new(PointCloud::from_points((0..150).map(|i| Point3D::new([i as f32, 0.0, 0.0])).collect()), g);
        assert!(app.align_all_blocked().is_some_and(|why| why.contains("reference")));
    }

    #[test]
    fn a_new_merge_replaces_the_mesh() {
        let mut app = with_results();
        app.passes[1].meta.alignment = AlignState::aligned(AlignMethod::Auto, None);
        app.spawn_undoable("Merging passes", "merge", || JobResult::Merged {
            cloud: PointCloud::from_points(vec![Point3D::new([0.0, 0.0, 0.0])]),
            passes: vec![1, 2],
            message: "Merged".into(),
        });
        finish_job(&mut app);
        assert!(app.merged.is_some());
        assert!(app.mesh.is_none());
        assert_eq!(app.working_source(), "Merged model");
        // One undo step brings back the state before the merge.
        assert_eq!(app.history.undo_label(), Some("merge"));
        app.undo();
        assert!(app.merged.is_none() && app.mesh.is_some());
    }

    #[test]
    fn a_failed_job_leaves_no_undo_step() {
        let mut app = with_results();
        app.spawn_undoable("Merging passes", "merge", || JobResult::Failed("tracker unavailable".into()));
        finish_job(&mut app);
        assert!(!app.history.can_undo(), "the failed merge left an undo step");
        assert!(app.mesh.is_some(), "a failed job must not touch the results");
        app.spawn_undoable("Removing outliers", "Remove outliers", || JobResult::NoChange("nothing".into()));
        finish_job(&mut app);
        assert!(!app.history.can_undo());
        // A job that does not change geometry and was not undoable keeps older steps.
        app.history.push(app.snapshot("earlier"));
        app.spawn_job("Refining all alignments", || JobResult::NoChange("No passes overlap enough to refine".into()));
        finish_job(&mut app);
        assert_eq!(app.history.undo_label(), Some("earlier"));
    }

    #[test]
    fn a_refinement_is_previewed_and_a_worse_one_rejected() {
        let mut app = with_results();
        app.passes[1].meta.alignment = AlignState::aligned(AlignMethod::Auto, None);
        let q = |rmse: f32| Quality { overlap: 0.5, rmse_mm: rmse, visibility_conflict: 0.0, inliers: 1000, ..Quality::NONE };
        let moved = scancraft_align::rigid(glam::Quat::IDENTITY, glam::Vec3::new(0.0, 1.0, 0.0));
        let outcome = |before: f32, after: f32| RefineOutcome {
            poses: vec![(2, moved)],
            edges: vec![EdgeChange { a: 2, b: 1, before: q(before), after: q(after), thickness_mm: None }],
            qualities: vec![(2, q(after))],
            seconds: 0.1,
        };
        app.show_refinement(outcome(0.4, 0.6));
        assert!(app.poses_preview.is_none(), "a worse refinement is rejected at once");
        assert!(app.passes[1].meta.transform == Transform::default());
        app.show_refinement(outcome(0.6, 0.3));
        assert!(app.poses_preview.as_ref().is_some_and(|p| p.layers.len() == 1));
        app.accept_poses();
        assert!(app.poses_preview.is_none());
        assert_eq!(app.passes[1].meta.transform, moved);
        assert!(matches!(app.passes[1].meta.alignment, AlignState::Aligned { method: AlignMethod::Refined, quality: Some(r), .. } if r.rmse_mm == 0.3));
        assert!(app.mesh.is_none());
        app.undo();
        assert_eq!(app.passes[1].meta.transform, Transform::default());
    }

    /// A temporary folder for one test.
    fn temp_dir(name: &str) -> std::path::PathBuf {
        // The running test's name goes into the folder too: two tests that pick the same `name`
        // run in parallel and each deletes the folder first, so a shared folder made tests fail
        // under load (2026-12-03). Within one test the same `name` still gives the same folder.
        let test = std::thread::current().name().unwrap_or("main").to_string();
        let tag = test.bytes().fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ b as u64).wrapping_mul(0x100_0000_01b3));
        let dir = std::env::temp_dir().join(format!("scancraft-app-{name}-{}-{tag:016x}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// A PLY file of a 0.2 x 0.2 grid with normals (a scan saved in metres).
    fn write_scan(dir: &std::path::Path) -> std::path::PathBuf {
        let points: Vec<Point3D> = (0..900).map(|i| Point3D::new([(i % 30) as f32 * 0.007, (i / 30) as f32 * 0.007, 0.0]).with_normal([0.0, 0.0, 1.0])).collect();
        let mesh = Mesh::from_geometry(points, Vec::new());
        let path = dir.join("part.ply");
        scancraft_io::save_mesh_ply_binary(&mesh, &path).unwrap();
        path
    }

    #[test]
    fn an_imported_scan_is_an_undoable_fixed_pass_that_round_trips() {
        let dir = temp_dir("import");
        let mut app = app();
        app.import_scan(write_scan(&dir));
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 1, "{}", app.status);
        let id = app.passes[0].id;
        assert!(app.passes[0].is_fixed() && app.passes[0].keyframes.is_empty());
        assert_eq!(app.passes[0].meta.origin, crate::project::PassOrigin::File { source: "part.ply".into() });
        // The first pass of the project defines its frame.
        assert_eq!(app.passes[0].meta.alignment, AlignState::Reference);
        assert!(crate::isolation::cached(&app.passes[0].mask).is_some());
        assert_eq!(app.history.undo_label(), Some("Import part.ply"));
        // 0.2 units across: offered as metres.
        assert_eq!(app.toast_action, Some(ToastAction::MetresToMm(id)));
        app.run_toast_action();
        let extent = crate::imports::largest_extent(&app.passes[0].layer.cloud);
        assert!((extent - 203.0).abs() < 0.1, "scaled to {extent}");
        assert!(app.toast_action.is_none());
        // Continuing an imported pass is refused.
        app.continue_scan(id);
        assert_eq!(app.capture, Capture::Idle);
        // Saved and opened again, it is still a fixed pass with its surface.
        let project = dir.join("project");
        app.save_project(project.clone());
        finish_job(&mut app);
        release(&mut app);
        let mut reopened = self::app();
        reopened.open_project(project);
        finish_job(&mut reopened);
        assert_eq!(reopened.passes.len(), 1, "{}", reopened.status);
        assert!(reopened.passes[0].is_fixed());
        assert_eq!(reopened.passes[0].layer.len(), 900);
        assert_eq!(reopened.stage, Stage::Clean, "an opened project with passes only lands on Clean, not Connect");
        assert!((crate::imports::largest_extent(&reopened.passes[0].layer.cloud) - 203.0).abs() < 0.1);
        // Undo takes back the scaling, then the import.
        app.undo();
        assert!(crate::imports::largest_extent(&app.passes[0].layer.cloud) < 1.0);
        app.undo();
        assert!(app.passes.is_empty());
        app.redo();
        assert!(app.passes.len() == 1 && app.passes[0].is_fixed());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_added_project_gets_fresh_ids_and_stays_unaligned() {
        let dir = temp_dir("add").join("Demo");
        crate::dev::write_demo_project(&dir).unwrap();
        let mut app = with_results();
        app.next_pass_id = 3;
        app.add_project(dir.clone());
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 4, "{}", app.status);
        let added: Vec<&ScanPass> = app.passes[2..].iter().collect();
        assert_eq!(added.iter().map(|p| p.id).collect::<Vec<_>>(), vec![3, 4]);
        assert_eq!(added[0].name, "Pass 1 (Demo)", "the name was taken");
        assert_eq!(added[1].name, "Pass 2 (flipped)");
        for p in &added {
            assert_eq!(p.meta.alignment, AlignState::Unaligned);
            assert_eq!(p.meta.transform, Transform::default());
            assert_eq!(p.meta.origin, crate::project::PassOrigin::Project { source: "Demo".into() });
            assert!(!p.is_fixed() && !p.keyframes.is_empty() && p.layer.len() > 1000);
        }
        // The project's own reference is unchanged; the next new pass gets the next id.
        assert_eq!(app.reference_pass(), Some(1));
        assert_eq!(app.next_pass_id, 5);
        assert_eq!(app.history.undo_label(), Some("Add Project Demo"));
        app.undo();
        assert_eq!(app.passes.iter().map(|p| p.id).collect::<Vec<_>>(), vec![1, 2]);
        // Into an empty project, the first added pass becomes the reference.
        let mut empty = self::app();
        empty.add_project(dir.clone());
        finish_job(&mut empty);
        assert_eq!(empty.passes.len(), 2);
        assert_eq!(empty.passes[0].meta.alignment, AlignState::Reference);
        assert_eq!(empty.passes[1].meta.alignment, AlignState::Unaligned);
        let _ = std::fs::remove_dir_all(dir.parent().unwrap());
    }

    /// An imported pass with a fixed surface, placed by `transform`.
    fn add_fixed_pass(app: &mut ScanCraftApp, id: u32, points: Vec<Point3D>, transform: Transform) {
        let g = app.generation();
        let surface = Arc::new(PointCloud::from_points(points));
        let mut meta = PassMeta::imported(format!("scan{id}.ply"));
        meta.transform = transform;
        meta.alignment = if id == 1 { AlignState::Reference } else { AlignState::aligned(AlignMethod::Auto, None) };
        app.passes.push(ScanPass {
            id,
            name: format!("Scan {id}"),
            layer: CloudLayer::new(PointCloud::from_points(project::place(surface.points.clone(), &transform)), g),
            frames: 0,
            tracker: Arc::new(std::sync::Mutex::new(scancraft_slam::Tracker::new())),
            keyframes: Vec::new(),
            meta,
            tinted: None,
            mask: isolation::new_cache(),
            surface: Some(surface),
            edit: None,
            rgb_keyframes: Vec::new(),
            markers: Vec::new(),
        });
    }

    /// A table with a block on it (block: |x|, |y| <= 20, 0 <= z <= 40).
    fn table_and_block() -> Vec<Point3D> {
        let mut points = Vec::new();
        for i in 0..100 {
            for j in 0..100 {
                let (x, y) = (-100.0 + 2.0 * i as f32, -100.0 + 2.0 * j as f32);
                if x.abs() > 20.0 || y.abs() > 20.0 {
                    points.push(Point3D::new([x, y, 0.0]).with_normal([0.0, 0.0, 1.0]));
                }
            }
        }
        for a in 0..=40 {
            for b in 0..=40 {
                let (u, v) = (-20.0 + a as f32, b as f32);
                points.push(Point3D::new([u, -20.0, v]).with_normal([0.0, -1.0, 0.0]));
                points.push(Point3D::new([u, 20.0, v]).with_normal([0.0, 1.0, 0.0]));
                points.push(Point3D::new([-20.0, u, v]).with_normal([-1.0, 0.0, 0.0]));
                points.push(Point3D::new([20.0, u, v]).with_normal([1.0, 0.0, 0.0]));
                points.push(Point3D::new([u, -20.0 + b as f32, 40.0]).with_normal([0.0, 0.0, 1.0]));
            }
        }
        points
    }

    #[test]
    fn plane_cut_on_passes_in_different_frames_works_on_the_selected_pass_with_its_own_table() {
        let mut app = app();
        let total = table_and_block().len();
        let tilt = Transform { rotation: glam::Quat::from_rotation_x(0.35), translation: glam::Vec3::new(0.0, 0.0, 30.0), scale: glam::Vec3::ONE };
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        add_fixed_pass(&mut app, 3, table_and_block(), tilt);
        for p in &mut app.passes {
            p.meta.alignment = AlignState::Unaligned;
        }
        app.settings.plane_isolate = false;
        assert_eq!(app.clean_targets().len(), 3);
        app.selection = Some(Node::Pass(3));
        assert_eq!(app.plane_targets(), vec![CleanTarget::Pass(3)]);
        assert!(app.plane_scope_note("Plane Cut").is_some_and(|n| n.contains("Scan 3")), "{:?}", app.plane_scope_note("Plane Cut"));
        app.open_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let state = app.plane_cut.as_ref().expect("a plane");
        assert_eq!(state.shown, vec![CleanTarget::Pass(3)]);
        assert_ne!(state.source, crate::plane_cut::PlaneSource::Grid, "Scan 3's own table is found");
        // Placed in one frame, the same passes are cut together.
        for p in &mut app.passes {
            p.meta.alignment = AlignState::aligned(AlignMethod::Auto, None);
        }
        assert_eq!(app.plane_targets().len(), 3);
        assert!(app.plane_scope_note("Plane Cut").is_none());
        // Back in different frames: Apply deletes from Scan 3 only.
        for p in &mut app.passes {
            p.meta.alignment = AlignState::Unaligned;
        }
        app.close_tool();
        app.open_tool(Tool::PlaneCut);
        finish_job(&mut app);
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert_eq!(app.passes[0].layer.len(), total, "{}", app.status);
        assert_eq!(app.passes[1].layer.len(), total);
        assert!(app.passes[2].layer.len() < total, "the table of Scan 3 is cut: {}", app.status);
    }

    /// A vertical plate (two faces at x = +-0.5, y and z from `z0`, normals sideways): a flat
    /// table finder has nothing to hold on to, so Plane Cut falls back to the grid.
    fn vertical_plate(z0: f32) -> Vec<Point3D> {
        let mut points = Vec::new();
        for face in [-0.5f32, 0.5] {
            for a in 0..40 {
                for b in 0..=40 {
                    points.push(Point3D::new([face, a as f32 - 20.0, z0 + b as f32]).with_normal([face.signum() * -1.0, 0.0, 0.0]));
                }
            }
        }
        points
    }

    /// Without a table the Plane Cut plane starts at the lowest point of the pass it works on,
    /// not of every pass that is shown (`plane_cut.rs`, the card and the Apply fallback): the
    /// other, 100 mm lower pass must not push it down to its own grid.
    #[test]
    fn plane_cut_without_a_table_starts_at_the_grid_of_the_pass_it_works_on() {
        let mut app = app();
        let total = vertical_plate(0.0).len();
        add_fixed_pass(&mut app, 1, vertical_plate(0.0), Transform::default());
        add_fixed_pass(&mut app, 2, vertical_plate(100.0), Transform::default());
        for p in &mut app.passes {
            p.meta.alignment = AlignState::Unaligned;
        }
        app.settings.plane_isolate = false;
        app.selection = Some(Node::Pass(2));
        assert_eq!(app.plane_targets(), vec![CleanTarget::Pass(2)]);
        open_plane_cut(&mut app);
        let s = app.plane_cut.as_ref().expect("a plane");
        assert_eq!(s.source, crate::plane_cut::PlaneSource::Grid, "a vertical plate has no table");
        let (n, d) = s.plane();
        assert!((n.dot(Vec3::Z) - 1.0).abs() < 1e-3, "{n}");
        assert!((-d - 100.0).abs() < 0.5, "the card starts at z = {:.1}, not at Scan 2's grid 100", -d);
        // Apply with no card state (scripts, tests) falls back to the same grid: only the lowest
        // row of Scan 2 goes; Scan 1, 100 mm lower, is not touched.
        app.plane_cut = None;
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert_eq!(app.passes[0].layer.len(), total, "{}", app.status);
        assert!(app.passes[1].layer.len() < total, "the grid-cut row of Scan 2 is removed: {}", app.status);
        assert!(app.passes[1].layer.len() > total - 4 * 41, "only the bottom row, not all: {}", app.status);
    }

    #[test]
    fn isolate_object_on_unaligned_passes_works_on_one_pass_and_the_note_says_which() {
        let mut app = app();
        for id in 1..=3 {
            add_fixed_pass(&mut app, id, table_and_block(), Transform::default());
        }
        for p in &mut app.passes {
            p.meta.alignment = AlignState::Unaligned;
        }
        app.selection = None;
        let n = app.plane_scope_note("Isolate Object").expect("a note");
        assert!(n.contains("Isolate Object works on") && n.contains("first shown pass") && !n.contains("the selected pass"), "{n}");
        app.selection = Some(Node::Pass(2));
        let n = app.plane_scope_note("Isolate Object").expect("a note");
        assert!(n.contains("Scan 2") && n.contains("the selected pass"), "{n}");
        assert_eq!(app.isolate_targets(), vec![CleanTarget::Pass(2)]);
        assert!(app.isolate_blocked().is_none());
        app.open_tool(Tool::IsolateObject);
        assert!(app.object_picking.is_some(), "picking starts on the selected pass");
    }

    #[test]
    fn clean_tools_work_on_each_shown_pass_and_leave_hidden_ones_alone() {
        let mut app = app();
        let total = table_and_block().len();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        // The second pass stands elsewhere and tilted in the project frame.
        let moved = scancraft_align::rigid(glam::Quat::from_rotation_x(0.4), glam::Vec3::new(300.0, 0.0, 50.0));
        add_fixed_pass(&mut app, 2, table_and_block(), moved);
        app.stage = Stage::Clean;
        // Work on scan 1 only.
        app.passes[1].layer.visible = false;
        assert_eq!(app.clean_targets(), vec![CleanTarget::Pass(1)]);
        app.settings.plane_isolate = false;
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let first = app.passes[0].layer.len();
        assert!(app.passes[0].is_cleaned() && first < total, "the table of scan 1 was removed ({first} of {total})");
        assert!(!app.passes[1].is_cleaned() && app.passes[1].layer.len() == total, "the hidden scan was touched");
        assert!(!app.passes[1].layer.visible && app.passes[0].layer.visible, "cleaning changed what is shown");
        // Now scan 2 only: scan 1 keeps its cleaning, scan 2 loses its own (tilted) table.
        app.passes[0].layer.visible = false;
        app.passes[1].layer.visible = true;
        app.settings.plane_isolate = false;
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert_eq!(app.passes[0].layer.len(), first, "scan 1 was cleaned again while hidden");
        let second = app.passes[1].layer.len();
        assert!(app.passes[1].is_cleaned() && second < total && second > 5000, "scan 2 kept {second} of {total}");
        // The cleaned surface is stored in the pass's own frame and is what merging reads.
        let own = app.passes[1].edit.as_ref().unwrap();
        assert!(own.points.iter().all(|p| p.position[2] > 0.5), "scan 2's table is gone in its own frame");
        assert_eq!(app.passes[1].source().surfels().unwrap().len(), second);
        assert!(own.points.iter().all(|p| p.confidence as u32 == crate::project::FIXED_OBSERVATIONS));
        // Undo brings scan 2 back as imported, scan 1 stays cleaned.
        app.undo();
        assert!(!app.passes[1].is_cleaned() && app.passes[1].layer.len() == total);
        assert!(app.passes[0].is_cleaned());
        // Reset Cleaning on the shown scans only.
        app.passes[0].layer.visible = true;
        app.passes[1].layer.visible = false;
        app.reset_cleaning();
        assert!(!app.passes[0].is_cleaned() && app.passes[0].layer.len() == total);
    }

    /// Two imported scans, a merged model made from both and a mesh.
    fn merged_and_meshed() -> ScanCraftApp {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        let g = app.generation();
        app.merged = Some(MergedLayer::new(PointCloud::from_points(table_and_block()), g, vec![1, 2], "Merged".into()));
        let mesh = Mesh::default();
        let analysis = Mesher::analyze(&mesh);
        app.mesh = Some(MeshLayer::new(mesh, analysis, g + 1));
        app
    }

    #[test]
    fn cleaning_a_pass_drops_the_merged_model_and_mesh_made_from_it() {
        let mut app = merged_and_meshed();
        app.merged.as_mut().unwrap().layer.visible = false;
        app.passes[1].layer.visible = false;
        app.settings.plane_isolate = false;
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert!(app.passes[0].is_cleaned());
        assert!(app.merged.is_none() && app.mesh.is_none(), "results made before the cleaning are still there");
        assert!(app.current_toast().is_some_and(|t| t.contains("merged model") && t.contains("Undo")));
        app.undo();
        assert!(app.merged.is_some() && app.mesh.is_some() && !app.passes[0].is_cleaned(), "Undo brings them back");
        // Reset Cleaning changes the pass again: the results made from the cleaned pass go too.
        app.redo();
        assert!(app.passes[0].is_cleaned() && app.merged.is_none());
        let g = app.generation();
        app.merged = Some(MergedLayer::new(PointCloud::from_points(table_and_block()), g, vec![1, 2], "Merged".into()));
        app.reset_cleaning_of(&[1]);
        assert!(!app.passes[0].is_cleaned() && app.merged.is_none());
        assert!(!app.passes[1].layer.visible, "Reset Cleaning showed a hidden pass");
    }

    #[test]
    fn cleaning_only_the_merged_model_keeps_it_and_drops_the_mesh() {
        let mut app = merged_and_meshed();
        for p in &mut app.passes {
            p.layer.visible = false;
        }
        assert_eq!(app.clean_targets(), vec![CleanTarget::Merged]);
        app.settings.plane_isolate = false;
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let m = app.merged.as_ref().expect("the cleaned merged model stays");
        assert!(m.layer.len() < table_and_block().len());
        assert!(app.mesh.is_none(), "the mesh was made from the merged model before it was cleaned");
    }

    #[test]
    fn a_cleaned_pass_is_not_dropped_from_a_merge_it_is_not_in() {
        let mut app = merged_and_meshed();
        app.merged.as_mut().unwrap().passes = vec![2];
        app.merged.as_mut().unwrap().layer.visible = false;
        app.passes[1].layer.visible = false;
        app.settings.plane_isolate = false;
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert!(app.merged.is_some(), "the merged model does not contain the cleaned pass");
    }

    #[test]
    fn new_project_opens_a_tab_and_keeps_the_open_one() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.project.name = "Bracket".into();
        let points = app.passes[0].layer.len();
        assert!(app.dirty(), "an unsaved scan is a change");
        app.new_tab();
        assert_eq!(app.tabs.len(), 2);
        assert_eq!(app.active_tab, 1);
        assert!(app.passes.is_empty() && !app.dirty() && app.history.undo_label().is_none(), "the new tab is empty");
        assert_ne!(app.project.name, "Bracket");
        let labels = app.tab_labels();
        assert!(labels[0].name == "Bracket" && labels[0].dirty && !labels[0].active);
        // Back to the first tab: its scan, history and unsaved state are all there.
        app.switch_tab(0);
        assert_eq!(app.passes.len(), 1);
        assert_eq!(app.passes[0].layer.len(), points);
        assert!(app.dirty() && app.project.name == "Bracket");
    }

    #[test]
    fn closing_a_tab_with_unsaved_changes_asks_first() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.new_tab();
        // The empty tab closes at once.
        app.request_close_tab(1);
        assert_eq!(app.tabs.len(), 1);
        assert!(app.close_prompt.is_none() && app.passes.len() == 1);
        // The one with a scan asks; Cancel keeps it, Discard closes it.
        app.request_close_tab(0);
        assert_eq!(app.close_prompt, Some(ClosePrompt::Tab));
        app.close_prompt = None;
        assert_eq!(app.passes.len(), 1);
        app.request_close_tab(0);
        app.close_active_tab();
        assert!(app.passes.is_empty() && app.tabs.len() == 1, "the last tab leaves an empty project");
        assert!(!app.any_dirty());
    }

    #[test]
    fn save_and_close_closes_only_after_saving() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.new_tab();
        app.switch_tab(0);
        let dir = temp_dir("tab-save");
        app.project.path = Some(dir.clone());
        app.request_close_tab(0);
        app.save_then_close();
        finish_job(&mut app);
        assert!(scancraft_io::project::locate(&dir).is_ok_and(|l| !l.legacy), "saved");
        assert_eq!(app.tabs.len(), 1, "closed after the save");
        assert!(app.passes.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn tabs_cannot_switch_while_a_job_runs() {
        let mut app = app();
        app.new_tab();
        app.busy = Some("Merging".into());
        app.switch_tab(0);
        assert_eq!(app.active_tab, 1);
        app.busy = None;
        app.switch_tab(0);
        assert_eq!(app.active_tab, 0);
    }

    #[test]
    fn previews_do_not_mark_the_project_changed() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.project.saved_generation = app.next_generation;
        assert!(!app.dirty());
        let _ = app.preview_generation();
        app.refresh_holes();
        assert!(!app.dirty(), "showing something is not a change");
    }

    #[test]
    fn snapshots_share_the_passes_that_did_not_change() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        app.passes[1].layer.visible = false;
        app.settings.plane_isolate = false;
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert!(app.passes[0].is_cleaned());
        // The step holds the old cloud of pass 1 and shares pass 2 with the live project.
        let held = app.history_memory();
        let old_pass1 = table_and_block().len() * (std::mem::size_of::<Point3D>() + std::mem::size_of::<scancraft_render::GpuPoint>());
        assert_eq!(held, old_pass1, "only the replaced cloud is held");
        // Undo brings back the very same layer (no copy, same GPU data).
        let before = Arc::as_ptr(&app.passes[1].layer.gpu);
        app.undo();
        assert!(!app.passes[0].is_cleaned());
        assert_eq!(Arc::as_ptr(&app.passes[1].layer.gpu), before);
    }

    #[test]
    fn jumping_to_a_timeline_step_undoes_or_redoes_several_actions_at_once() {
        let mut app = app();
        let total = table_and_block().len();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.settings.plane_isolate = false;
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let after_plane = app.passes[0].layer.len();
        app.settings.voxel_mm = 3.0;
        app.run_tool(Tool::Downsample);
        finish_job(&mut app);
        let after_down = app.passes[0].layer.len();
        assert!(after_down < after_plane && after_plane < total);
        assert_eq!(app.history.timeline().len(), 2);
        app.jump_to_step(0);
        assert_eq!(app.passes[0].layer.len(), total, "both steps undone in one go");
        assert!(app.history.timeline().iter().all(|s| !s.done));
        app.jump_to_step(2);
        assert_eq!(app.passes[0].layer.len(), after_down, "both redone");
        app.jump_to_step(1);
        assert_eq!(app.passes[0].layer.len(), after_plane);
        assert!(app.status.contains("Undid"), "{}", app.status);
    }

    #[test]
    fn a_project_picked_while_busy_opens_once_the_app_is_free() {
        let mut app = app();
        let dir = temp_dir("pending-open");
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.save_project(dir.clone());
        finish_job(&mut app);
        app.new_tab();
        app.busy = Some("Merging".into());
        app.request_open(crate::storage::OpenRequest::Path(dir.clone()));
        app.poll_jobs();
        assert!(!app.pending_open.is_empty() && app.passes.is_empty(), "nothing opens while busy");
        app.busy = None;
        app.poll_jobs();
        finish_job(&mut app);
        assert!(app.pending_open.is_empty());
        assert_eq!(app.passes.len(), 1, "opened after the operation finished");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn passes_of_another_open_tab_can_be_added_without_changing_it() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.project.name = "Bracket".into();
        app.new_tab();
        app.add_tab_passes(0);
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 1, "the pass was copied in");
        let p = &app.passes[0];
        assert_eq!(p.meta.origin, crate::project::PassOrigin::File { source: "scan1.ply".into() }, "an imported pass keeps its file origin");
        assert_eq!(p.layer.len(), table_and_block().len());
        assert_eq!(app.history.undo_label(), Some("Add Passes of Bracket"));
        // The other tab still has its pass, untouched.
        app.switch_tab(0);
        assert_eq!(app.passes.len(), 1);
        app.switch_tab(1);
        app.undo();
        assert!(app.passes.is_empty());
    }

    #[test]
    fn make_solid_gets_the_passes_as_separate_scans_with_priority_and_markers() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let moved = scancraft_align::rigid(glam::Quat::IDENTITY, glam::Vec3::new(0.0, 0.0, 0.5));
        add_fixed_pass(&mut app, 2, table_and_block(), moved);
        app.passes[1].meta.weight = 3.0;
        // A marker the tracker saw on top of the block of pass 2 (pass frame).
        app.passes[1].markers = vec![project::PassMarker::tracked([0.0, 0.0, 40.0], true)];
        app.settings.whole_scene = true;
        let (points, markers, priority) = project_ops::solid_points(app.solid_input()).unwrap();
        let total = table_and_block().len();
        assert_eq!(points.len(), 2 * total, "both passes, whole scene");
        assert_eq!(points.iter().filter(|p| p.scan == 1).count(), total);
        assert_eq!(points.iter().filter(|p| p.scan == 2).count(), total);
        // Pass 2 sits 0.5 mm higher in the project frame: its points were placed.
        let top2 = points.iter().filter(|p| p.scan == 2).map(|p| p.position.z).fold(f32::MIN, f32::max);
        assert!((top2 - 40.5).abs() < 1e-3, "{top2}");
        assert_eq!(priority, Some(vec![2, 1]), "the heavier pass is trusted first");
        assert_eq!(markers.len(), 1);
        let m = &markers[0];
        assert_eq!(m.scan, Some(2));
        assert!((m.center - glam::Vec3::new(0.0, 0.0, 40.5)).length() < 1e-3);
        assert!(m.normal.dot(glam::Vec3::Z) > 0.9, "normal from the surface around it: {:?}", m.normal);
        // Equal weights: no priority (overlapping passes are averaged).
        app.passes[1].meta.weight = app.passes[0].meta.weight;
        assert_eq!(project_ops::solid_points(app.solid_input()).unwrap().2, None);
        // Unplaced passes are left out, as in Merge.
        app.passes[1].meta.alignment = AlignState::Unaligned;
        assert_eq!(project_ops::solid_points(app.solid_input()).unwrap().0.len(), total);
    }

    #[test]
    fn make_solid_uses_a_listed_marker_normal_and_only_markers_on_the_surface() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let tilted = glam::Vec3::new(0.3, 0.0, 1.0).normalize();
        app.passes[0].markers = vec![
            // On the block's top, with Revo's normal (kept, not replaced by the surface's).
            PassMarker { centre: glam::Vec3::new(5.0, 0.0, 40.0), normal: Some(tilted), radius_mm: Some(3.05), matched: false },
            // On the table, no normal: from the surface around it.
            PassMarker::tracked([60.0, 60.0, 0.0], false),
            // Where the scan has no points (Revo lists markers on parts it cut from the preview).
            PassMarker { centre: glam::Vec3::new(5.0, 0.0, 90.0), normal: Some(glam::Vec3::Z), radius_mm: Some(3.0), matched: false },
        ];
        app.settings.whole_scene = true;
        let (_, markers, _) = project_ops::solid_points(app.solid_input()).unwrap();
        assert_eq!(markers.len(), 2, "the marker off the surface is left out");
        assert!(markers[0].normal.dot(tilted) > 0.9999 && (markers[0].radius_mm - 3.05).abs() < 1e-6);
        assert!(markers[1].normal.dot(glam::Vec3::Z) > 0.99 && markers[1].radius_mm == 0.0);
        // The panel counts and the view draws what Make Solid uses, not the whole list.
        assert_eq!(app.solid_marker_count(), (2, true));
        assert_eq!(app.marker_use(&app.passes[0]).unwrap().on_scan, vec![true, true, false]);
        // On the object only: an upper bound until the pass is isolated, then the solid's number.
        app.settings.whole_scene = false;
        *app.passes[0].mask.lock().unwrap() = None;
        assert_eq!(app.solid_marker_count(), (2, false));
        let (_, markers, _) = project_ops::solid_points(app.solid_input()).unwrap();
        assert_eq!(app.solid_marker_count(), (markers.len(), true));
        // The cache follows the markers.
        app.passes[0].markers.pop();
        app.passes[0].markers.push(PassMarker::tracked([5.0, 0.0, 40.0], false));
        assert_eq!(app.marker_use(&app.passes[0]).unwrap().on_scan, vec![true, true, true]);
    }

    #[test]
    fn make_solid_anchors_the_offsets_on_the_reference_pass() {
        let mut app = app();
        let cap = spherical_cap();
        // Imported passes: the first one becomes the reference.
        add_fixed_pass(&mut app, 1, cap.clone(), Transform::default());
        add_fixed_pass(&mut app, 2, cap.clone(), Transform::default());
        add_fixed_pass(&mut app, 3, cap, Transform::default());
        app.settings.whole_scene = true;
        app.settings.solid_cell_mm = 0.5;
        assert_eq!(
            app.solid_input().passes_info(),
            (Some(1), vec![(1, "Scan 1".into()), (2, "Scan 2".into()), (3, "Scan 3".into())])
        );
        // The reference is taken wherever it sits in the list (scan ids follow the placed order).
        app.set_reference(3);
        assert_eq!(app.solid_input().passes_info().0, Some(3));
        // An unplaced pass takes no scan id: pass 1 left out, the reference pass 3 is scan 2.
        app.passes[0].meta.alignment = AlignState::Unaligned;
        assert_eq!(app.solid_input().passes_info().0, Some(2));
        // The anchor must reach the library, not just `passes_info`.
        let solid = make_solid(app.solid_input(), SolidJob::from_settings(&app.settings, Vec::new())).expect("Make Solid");
        assert_eq!(solid.report.anchor_scan, Some(2), "the reference pass (pass 3, scan 2) anchors the offsets");
        // No reference pass set: the library picks the most trusted scan (the lowest id).
        for p in &mut app.passes {
            p.meta.alignment = AlignState::aligned(AlignMethod::Auto, None);
        }
        assert_eq!(app.solid_input().passes_info().0, None);
        // A single pass can still be the reference (the library equalises nothing for it).
        app.passes.truncate(1);
        app.set_reference(1);
        assert_eq!(app.solid_input().passes_info(), (Some(1), vec![(1, "Scan 1".into())]));
    }

    /// A correction as the offset equalisation reports one: moved along its normals, turned by
    /// `tilt_deg` about X.
    fn scan_correction(scan: u8, mean_shift_mm: f32, tilt_deg: f32) -> scancraft_mesh::solid::ScanCorrection {
        scancraft_mesh::solid::ScanCorrection {
            scan,
            rotation: glam::Mat3::from_rotation_x(tilt_deg.to_radians()),
            translation: glam::Vec3::new(0.0, 0.0, mean_shift_mm),
            bias_mm: 0.0,
            pivot: glam::Vec3::ZERO,
            samples: 1000,
            mean_shift_mm,
            rms_before_mm: 0.3,
            rms_after_mm: 0.1,
            observed: 6,
        }
    }

    fn scan_pair(a: u8, b: u8, rms_before_mm: f32, rms_after_mm: f32) -> scancraft_mesh::solid::PairOffset {
        scancraft_mesh::solid::PairOffset {
            a,
            b,
            samples_before: 1000,
            mean_before_mm: rms_before_mm,
            rms_before_mm,
            samples_after: 1000,
            mean_after_mm: rms_after_mm,
            rms_after_mm,
            worst_cell_before_mm: rms_before_mm,
            worst_cell_after_mm: rms_after_mm,
        }
    }

    fn scan_names() -> Vec<(u8, String)> {
        (1..=4).map(|s| (s, format!("Scan {s}"))).collect()
    }

    #[test]
    fn make_solid_offset_summary_names_passes_and_keeps_the_reasons_in_tooltips() {
        let names = scan_names();
        let mut report = scancraft_mesh::SolidReport::default();
        report.anchor_scan = Some(1);
        report.scan_corrections = vec![scan_correction(2, 0.152, 0.0), scan_correction(3, -2.5, 0.12)];
        report.scan_skips = vec![
            (4, "no full correction was kept (see above): the median offset of 0.2 mm along its normals was applied instead (the offset-only rule)".into()),
            (2, "the correction would take the mean offset to scan 1 over their overlap (centre (1, 2, 3)) from 0.300 to 0.400 mm (limit +0.05 mm): tilt halved".into()),
            // Not a refusal: a correction simply below the tolerance is not worth a line.
            (3, "correction of 0.001 mm RMS is below 0.01 mm".into()),
        ];
        report.scan_pairs = vec![scan_pair(1, 2, 0.30, 0.12), scan_pair(1, 3, 0.05, 0.03)];
        let lines = solid_offset_lines(&report, &names);
        let text: Vec<String> = lines.iter().map(SolidOffsetLine::sentence).collect();
        assert_eq!(
            text,
            vec![
                "Scan 2 moved 0.15 mm along its surface",
                "Scan 3 moved 2.50 mm along its surface and turned 0.12°",
                "Scan 4: correction replaced by an offset-only correction",
                "Scan 2: correction reduced to fit the other passes",
                "Worst pair: Scan 1–Scan 2 0.30 → 0.12 mm RMS",
            ]
        );
        // Reasons live in the tooltips of the refused/replaced lines; corrections have none.
        assert!(lines[0].tip.is_none() && lines[1].tip.is_none());
        assert!(lines[2].tip.as_deref().is_some_and(|t| t.contains("offset-only rule")));
        assert!(lines[3].tip.as_deref().is_some_and(|t| t.contains("tilt halved")));
        assert!(lines[2].problem && lines[3].problem && !lines[0].problem && !lines[4].problem);
        // The status line carries the problems first, at most four lines, and says where the rest
        // is: the worst pair (the last line) does not fit.
        let analysis = Mesher::analyze(&Mesh::default());
        let message = solid_message(&report, &analysis, &names, false);
        assert!(message.starts_with("Solid of"), "{message}");
        assert!(
            message.ends_with(
                "Scan 4: correction replaced by an offset-only correction · Scan 2: correction reduced to fit the other passes · \
                 Scan 2 moved 0.15 mm along its surface · Scan 3 moved 2.50 mm along its surface and turned 0.12° · \
                 … and 1 more in the Make Solid card"
            ),
            "{message}"
        );
    }

    #[test]
    fn make_solid_offset_summary_reads_the_reports_skip_reasons() {
        // The report's free-text reasons, word for word as `crates/scancraft-mesh/src/solid/prep.rs`
        // writes them (the pair check and the caps end in what they did).
        assert_eq!(offset_skip_kind("correction of 0.001 mm RMS is below 0.01 mm"), None);
        assert_eq!(offset_skip_kind("fitted tilt is small; the rest, 0.003 mm RMS, is below 0.01 mm"), None);
        assert_eq!(
            offset_skip_kind(
                "the correction would carry a tilt that moves its overlap by 0.100 mm out to 0.500 mm at the scan's far points \
                 (lever limit 2 x, 0.200 mm beyond): tilt scaled to 50 %; the rest, 0.003 mm RMS, is below 0.01 mm"
            ),
            None
        );
        assert_eq!(offset_skip_kind("no direction of the motion is fixed by the overlap").unwrap().0, OffsetSkip::Refused);
        assert_eq!(offset_skip_kind("misalignment, not a bias: fitted 2.00 deg, translation 1.00 mm").unwrap().0, OffsetSkip::Refused);
        assert_eq!(offset_skip_kind("the correction would take the mean offset from 0.140 to 0.320 mm (limit +0.08 mm): tilt halved").unwrap().0, OffsetSkip::Reduced);
        assert_eq!(offset_skip_kind("the correction would take the mean offset from 0.140 to 0.360 mm (limit +0.08 mm): tilt dropped").unwrap().0, OffsetSkip::Reduced);
        assert_eq!(offset_skip_kind("the correction would take the mean offset from 0.140 to 0.360 mm (limit +0.08 mm): left alone").unwrap().0, OffsetSkip::Refused);
        assert_eq!(
            offset_skip_kind("the correction would take the mean offset from 0.140 to 0.360 mm (limit +0.08 mm): left alone (the check's steps are used up)").unwrap().0,
            OffsetSkip::Refused
        );
        assert_eq!(
            offset_skip_kind("the correction would take the mean offset from 0.140 to 0.360 mm (limit +0.08 mm): no further correction").unwrap().0,
            OffsetSkip::Refused
        );
        // The fit was only re-weighted (and then applied): nothing was reduced.
        assert_eq!(
            offset_skip_kind("the correction would take the mean offset from 0.140 to 0.360 mm (limit +0.08 mm): refitted with that pair weighted up"),
            None
        );
        // A cap refusal is a refusal, not a reduction.
        assert_eq!(offset_skip_kind("the correction would move the scan's far points by 2.00 mm (limit 1.50 mm)").unwrap().0, OffsetSkip::Refused);
        // The lever-arm limit scales the tilt down (the correction is applied reduced).
        assert_eq!(
            offset_skip_kind(
                "the correction would carry a tilt that moves its overlap by 0.100 mm out to 0.500 mm at the scan's far points \
                 (lever limit 2 x, 0.200 mm beyond): tilt scaled to 50 %"
            )
            .unwrap()
            .0,
            OffsetSkip::Reduced
        );
        assert_eq!(offset_skip_kind("no full correction was kept (see above): ... (the offset-only rule)").unwrap().0, OffsetSkip::Replaced);
        // The offset-only fallback itself was refused: the scan stays uncorrected, so the line is
        // the same "correction refused" (its tooltip collects both reasons).
        assert_eq!(
            offset_skip_kind("the offset-only correction of 0.200 mm would take the mean offset to scan 1 over their overlap (centre (1, 2, 3)) from 0.300 to 0.400 mm (limit +0.08 mm): left alone")
                .unwrap()
                .0,
            OffsetSkip::Refused
        );
    }

    #[test]
    fn make_solid_offset_summary_follows_its_tab() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let line = |text: &str| SolidOffsetLine { label: "Scan 1".into(), text: text.into(), tip: None, problem: false };
        app.solid_offsets = Some(vec![line("moved 0.10 mm along its surface")]);
        app.new_tab();
        assert!(app.solid_offsets.is_none(), "a new tab shows no other tab's summary");
        app.solid_offsets = Some(vec![line("moved 0.20 mm along its surface")]);
        app.switch_tab(0);
        let text = app.solid_offsets.as_ref().and_then(|l| l.first()).map(|l| l.text.as_str());
        assert_eq!(text, Some("moved 0.10 mm along its surface"));
        app.switch_tab(1);
        let text = app.solid_offsets.as_ref().and_then(|l| l.first()).map(|l| l.text.as_str());
        assert_eq!(text, Some("moved 0.20 mm along its surface"));
    }

    #[test]
    fn make_solid_offset_summary_is_empty_without_a_correction() {
        let names = scan_names();
        // One pass, or offsets off: the library reports no corrections and no skips.
        let report = scancraft_mesh::SolidReport::default();
        assert!(solid_offset_lines(&report, &names).is_empty());
        let analysis = Mesher::analyze(&Mesh::default());
        assert!(!solid_message(&report, &analysis, &names, false).contains("along its surface"));
        // A refusal alone is still worth a line, even if nothing moved.
        let mut report = scancraft_mesh::SolidReport::default();
        report.scan_skips = vec![(2, "misalignment, not a bias: fitted 2.00 deg".into())];
        let lines = solid_offset_lines(&report, &names);
        assert_eq!(lines.len(), 1);
        assert_eq!(lines[0].sentence(), "Scan 2: correction refused");
        // A tilt halved first and then left alone is a refusal, not a reduction.
        let mut report = scancraft_mesh::SolidReport::default();
        report.scan_skips = vec![
            (2, "the correction would take the mean offset from 0.14 to 0.32 mm (limit +0.08 mm): tilt halved".into()),
            (2, "the correction would take the mean offset from 0.14 to 0.36 mm (limit +0.08 mm): left alone".into()),
        ];
        let lines = solid_offset_lines(&report, &names);
        assert_eq!(lines.len(), 1);
        assert_eq!(lines[0].text, "correction refused");
        let tip = lines[0].tip.as_deref().unwrap_or_default();
        assert!(tip.contains("tilt halved") && tip.contains("left alone"), "{tip}");
    }

    #[test]
    fn make_solid_offset_summary_says_further_correction_refused_after_a_move() {
        // The pair check can refuse a scan's next correction after an earlier round moved it:
        // next to "moved 0.15 mm", "correction refused" would read as a contradiction.
        let names = scan_names();
        let mut report = scancraft_mesh::SolidReport::default();
        report.scan_corrections = vec![scan_correction(2, 0.15, 0.0)];
        report.scan_skips = vec![(2, "the correction would take the mean offset from 0.14 to 0.36 mm (limit +0.08 mm): no further correction".into())];
        let lines = solid_offset_lines(&report, &names);
        let text: Vec<&str> = lines.iter().map(|l| l.text.as_str()).collect();
        assert_eq!(text, vec!["moved 0.15 mm along its surface", "further correction refused"]);
        // A scan that never moved says "correction refused".
        report.scan_corrections.clear();
        let lines = solid_offset_lines(&report, &names);
        assert_eq!(lines[0].text, "correction refused");
    }

    #[test]
    fn make_solid_offset_summary_ignores_a_pair_no_longer_observed() {
        // The library fills (0, 0, 0, 0) for a pair missing from the last stats: it must not be
        // shown as having improved to 0.00 mm RMS.
        let names = scan_names();
        let mut report = scancraft_mesh::SolidReport::default();
        report.scan_corrections = vec![scan_correction(2, 0.15, 0.0)];
        let mut gone = scan_pair(1, 2, 0.30, 0.0);
        gone.samples_after = 0;
        report.scan_pairs = vec![gone, scan_pair(1, 3, 0.05, 0.03)];
        let lines = solid_offset_lines(&report, &names);
        let worst = lines.iter().find(|l| l.label == "Worst pair").expect("a worst pair");
        assert_eq!(worst.text, "Scan 1–Scan 3 0.05 → 0.03 mm RMS");
    }

    #[test]
    fn make_solid_offset_status_stays_short_and_puts_the_problems_first() {
        let names: Vec<(u8, String)> = (1..=7).map(|s| (s, format!("Scan {s}"))).collect();
        let mut report = scancraft_mesh::SolidReport::default();
        report.scan_corrections = (1..=6).map(|s| scan_correction(s, 0.1 * s as f32, 0.0)).collect();
        report.scan_skips = vec![(7, "misalignment, not a bias: fitted 2.00 deg".into())];
        let lines = solid_offset_lines(&report, &names);
        assert_eq!(lines.len(), 7, "six corrections and the refusal");
        let analysis = Mesher::analyze(&Mesh::default());
        let message = solid_message(&report, &analysis, &names, false);
        assert!(
            message.ends_with(
                "Scan 7: correction refused · Scan 1 moved 0.10 mm along its surface · \
                 Scan 2 moved 0.20 mm along its surface · Scan 3 moved 0.30 mm along its surface · \
                 … and 3 more in the Make Solid card"
            ),
            "{message}"
        );
        // A list short enough fits as it is, problems first.
        report.scan_corrections.truncate(1);
        let message = solid_message(&report, &analysis, &names, false);
        assert!(message.ends_with("Scan 7: correction refused · Scan 1 moved 0.10 mm along its surface"), "{message}");
    }

    #[test]
    fn markers_on_surface_matches_a_brute_force_search() {
        // Points on a 1 mm grid of the plane z = 0, markers at assorted heights and positions.
        let points: Vec<(glam::Vec3, glam::Vec3)> = (0..60 * 60).map(|i| (glam::Vec3::new((i % 60) as f32, (i / 60) as f32, 0.0), glam::Vec3::Z)).collect();
        let map: Vec<PassMarker> = [[10.0, 10.0, 0.5], [10.0, 10.0, 2.9], [10.0, 10.0, 3.1], [-2.5, 30.0, 0.0], [-3.5, 30.0, 0.0], [59.0, 59.0, -2.0], [f32::NAN, 0.0, 0.0], [200.0, 0.0, 0.0]]
            .iter()
            .map(|c| PassMarker::tracked(*c, false))
            .collect();
        let got = project_ops::markers_on_surface(&map, points.iter().copied());
        let expected: Vec<bool> = map.iter().map(|m| points.iter().any(|(p, _)| p.distance_squared(m.centre) < 9.0)).collect();
        assert_eq!(got.iter().map(Option::is_some).collect::<Vec<_>>(), expected);
        assert_eq!(expected, vec![true, true, false, true, false, true, false, false]);
        assert!(got[0].unwrap().normalize().dot(glam::Vec3::Z) > 0.999);
    }

    #[test]
    fn markers_on_surface_accepts_a_sticker_sized_cutout_and_rejects_other_holes() {
        // A plate z = 0 with a 5.5 mm round hole at the origin (Revo's Fused export cuts its
        // stickers out): nothing within 3 mm of the listed centre, so the old 3 mm rule dropped it.
        let plate = |hole: f32| -> Vec<(glam::Vec3, glam::Vec3)> {
            let mut v = Vec::new();
            for i in -35..=35 {
                for j in -35..=35 {
                    let (x, y) = (i as f32 * 0.4 + 0.07 * ((j % 3) as f32), j as f32 * 0.4 + 0.05 * ((i % 4) as f32));
                    if x.hypot(y) >= hole {
                        v.push((glam::Vec3::new(x, y, 0.0), glam::Vec3::Z));
                    }
                }
            }
            v
        };
        let marker = |radius: Option<f32>| PassMarker { centre: glam::Vec3::ZERO, normal: Some(glam::Vec3::Z), radius_mm: radius, matched: false };
        let cutout = plate(5.5);
        // The old rule: no point within 3 mm.
        assert!(!cutout.iter().any(|(p, _)| p.length_squared() < 9.0));
        let got = project_ops::markers_on_surface(&[marker(Some(3.0))], cutout.iter().copied());
        assert_eq!(got, vec![Some(glam::Vec3::Z)], "a listed marker over a sticker-sized cut-out is a site");
        // A big hole is no sticker's, a small marker is no sticker, a missing plate is no cut-out.
        assert_eq!(project_ops::markers_on_surface(&[marker(Some(3.0))], plate(9.0).into_iter()), vec![None]);
        assert_eq!(project_ops::markers_on_surface(&[marker(Some(1.0))], cutout.iter().copied()), vec![None]);
        assert_eq!(project_ops::markers_on_surface(&[marker(Some(3.0))], std::iter::empty()), vec![None]);
    }

    /// A 100 x 80 mm plate with 4 mm edges (a symmetric outline, no stickers: nothing tells a
    /// half-turned placement of its second half from the right one) in the plate frame.
    fn bare_plate(keep: impl Fn(f32) -> bool, seed: u64) -> Vec<(Vec3, Vec3)> {
        let mut rng = scancraft_align::cloud::Rng::new(seed);
        let mut out = Vec::new();
        for _ in 0..(100.0 * 80.0 / 0.16) as usize {
            let (x, y) = (-50.0 + rng.unit() * 100.0, -40.0 + rng.unit() * 80.0);
            if keep(x) {
                out.push((Vec3::new(x, y, 0.02 * rng.normal()), Vec3::Z));
            }
        }
        for _ in 0..1500 {
            let (t, z) = (rng.unit(), -4.0 * rng.unit());
            for (p, n) in [
                (Vec3::new(-50.0 + 100.0 * t, -40.0, z), -Vec3::Y),
                (Vec3::new(-50.0 + 100.0 * t, 40.0, z), Vec3::Y),
                (Vec3::new(-50.0, -40.0 + 80.0 * t, z), -Vec3::X),
                (Vec3::new(50.0, -40.0 + 80.0 * t, z), Vec3::X),
            ] {
                if keep(p.x) {
                    out.push((p, n));
                }
            }
        }
        out
    }

    #[test]
    fn a_symmetric_pair_gives_an_align_check_with_the_ambiguity_and_its_placements() {
        let left = scancraft_align::PassCloud { points: bare_plate(|x| x <= 20.0, 3), ..Default::default() };
        let own = scancraft_align::rigid(glam::Quat::from_rotation_z(70f32.to_radians()), Vec3::new(12.0, -30.0, 0.0));
        let m = own.to_mat4();
        let right = scancraft_align::PassCloud { points: bare_plate(|x| x >= -20.0, 4).into_iter().map(|(p, n)| (m.transform_point3(p), own.rotation * n)).collect(), ..Default::default() };
        let r = scancraft_align::align_robust(&right, &left, &scancraft_align::RobustConfig::default()).expect("aligned");
        assert!(r.ambiguous(), "the premise: the library flags this pair ({:?})", r.verdict());
        let options = alignment::placements(&r, &right.points, true);
        assert!(options.len() >= 2 && options.len() <= alignment::MAX_PLACEMENTS, "{} placements", options.len());
        // The best first, with the flag, and never a plain Good.
        assert_eq!(options[0].alignment.transform.translation, r.transform().translation);
        assert_eq!(options[0].score_ratio, 1.0);
        let amb = options[0].check.ambiguity.expect("the check carries the ambiguity");
        assert!(amb.ratio >= 0.7 && amb.ratio <= 1.5, "{}", amb.ratio);
        assert_ne!(alignment::checked_verdict(&options[0].alignment.quality, Some(&options[0].check)), Verdict::Good);
        // Every placement carries it, is a distinct pose, is not Poor and has its own run count.
        let probe = scancraft_align::probe(&right.points, 1000);
        for (i, o) in options.iter().enumerate() {
            assert!(o.check.ambiguity.is_some());
            let direct = r.candidates.iter().filter(|c| scancraft_align::Agreement::between(&o.alignment.transform, &c.alignment.transform, &probe).within(3.0, 5.0)).count();
            assert_eq!(o.check.agreeing, direct, "placement {i}: agreeing counts the feature runs near *it*");
            assert!(o.check.agreeing <= o.check.runs);
            for q in &options[..i] {
                assert!(!scancraft_align::Agreement::between(&o.alignment.transform, &q.alignment.transform, &probe).within(1.5, 2.0), "placement {i} repeats an earlier one");
            }
        }
        assert_eq!(options[0].check.agreeing, r.agreeing, "the best keeps the library's own numbers");
        // The rival is among the placements.
        assert!(options.iter().skip(1).any(|o| scancraft_align::Agreement::between(&o.alignment.transform, &amb.rival.transform, &probe).within(3.0, 5.0)), "the rival is offered");
    }

    #[test]
    fn a_clear_result_has_no_ambiguity_flag_and_keeps_good() {
        let q = Quality { overlap: 0.4, rmse_mm: 0.3, visibility_conflict: 0.01, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        let check = |ambiguity| AlignCheck { reverse: q, agreement: None, consistency: scancraft_align::Consistency::NotChecked, reverse_check: None, consistent: false, runs: 3, agreeing: 3, object_only: true, ambiguity };
        assert_eq!(alignment::checked_verdict(&q, Some(&check(None))), Verdict::Good);
        let rival = crate::model::AlignAmbiguity { ratio: 0.87, rival: Alignment { transform: Transform::default(), quality: q }, agreement: scancraft_align::Agreement { rotation_deg: 180.0, offset_mm: 40.0 } };
        assert_eq!(alignment::checked_verdict(&q, Some(&check(Some(rival)))), Verdict::Fair);
    }

    /// An open alignment proposal for pass 2 (pass 1 is the reference) with three placements.
    fn app_with_placements() -> (ScanCraftApp, Vec<Transform>) {
        let mut app = app();
        let plate: Vec<Point3D> = bare_plate(|_| true, 5).into_iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect();
        add_fixed_pass(&mut app, 1, plate.clone(), Transform::default());
        add_fixed_pass(&mut app, 2, plate, Transform::default());
        app.passes[1].meta.alignment = AlignState::Unaligned;
        let poses = vec![rt(glam::Quat::IDENTITY, Vec3::ZERO), rt(glam::Quat::from_rotation_z(std::f32::consts::PI), Vec3::new(5.0, 0.0, 0.0)), rt(glam::Quat::from_rotation_x(std::f32::consts::PI), Vec3::new(0.0, 0.0, -4.0))];
        let q = |rms: f32| Quality { overlap: 0.5, rmse_mm: rms, visibility_conflict: 0.01, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        let amb = crate::model::AlignAmbiguity { ratio: 0.9, rival: Alignment { transform: poses[1], quality: q(0.3) }, agreement: scancraft_align::Agreement { rotation_deg: 180.0, offset_mm: 40.0 } };
        let options: Vec<AlignOption> = poses
            .iter()
            .enumerate()
            .map(|(i, t)| AlignOption {
                alignment: Alignment { transform: *t, quality: q(0.3 + 0.1 * i as f32) },
                check: AlignCheck { reverse: q(0.3), agreement: None, consistency: scancraft_align::Consistency::NotChecked, reverse_check: None, consistent: false, runs: 6, agreeing: 6 - 2 * i, object_only: true, ambiguity: Some(amb) },
                score_ratio: 1.0 - 0.1 * i as f32,
                symmetry: (i > 0).then_some(scancraft_align::Symmetry::SecondAxis),
            })
            .collect();
        app.show_preview(2, AlignMethod::Auto, options[0].alignment, Some(options[0].check), options, "found".into());
        (app, poses)
    }

    #[test]
    fn stepping_through_the_placements_updates_the_preview_and_accept_takes_the_shown_one() {
        let (mut app, poses) = app_with_placements();
        let first_point = |app: &ScanCraftApp| app.align_preview.as_ref().unwrap().layer.cloud.points[0].position;
        let own = app.passes[1].layer.cloud.points[0].position;
        let at = |t: &Transform| t.to_mat4().transform_point3(Vec3::from(own)).to_array();
        {
            let p = app.align_preview.as_ref().unwrap();
            assert_eq!((p.shown, p.placements.len()), (0, 3));
            assert!(p.check.unwrap().ambiguity.is_some());
        }
        assert_eq!(first_point(&app), at(&poses[0]));
        app.next_placement();
        let p = app.align_preview.as_ref().unwrap();
        assert_eq!(p.shown, 1);
        assert_eq!(p.alignment.transform.translation, poses[1].translation);
        assert_eq!(p.check.unwrap().agreeing, 4, "the check of the shown placement");
        assert_eq!(first_point(&app), at(&poses[1]), "the preview moved");
        assert!(app.status.contains("Placement 2 of 3") && app.status.contains("alternative"), "{}", app.status);
        assert_eq!(app.tone, Tone::Warning);
        app.next_placement();
        assert_eq!(app.align_preview.as_ref().unwrap().shown, 2);
        // Back to the best after the last, then on to the second and accept it.
        app.next_placement();
        assert_eq!(app.align_preview.as_ref().unwrap().shown, 0);
        app.next_placement();
        app.accept_preview();
        assert!(app.align_preview.is_none());
        let pass = &app.passes[1];
        assert_eq!(pass.meta.transform.translation, poses[1].translation);
        assert!(pass.meta.transform.rotation.angle_between(poses[1].rotation) < 1e-4);
        assert!(matches!(pass.meta.alignment, AlignState::Aligned { method: AlignMethod::Auto, quality: Some(q), .. } if (q.rmse_mm - 0.4).abs() < 1e-6), "{:?}", pass.meta.alignment);
        assert_eq!(app.history.undo_label(), Some("Align Scan 2"));
    }

    #[test]
    fn a_single_placement_or_point_pairs_have_nothing_to_step_through() {
        let (mut app, _) = app_with_placements();
        let p = app.align_preview.take().unwrap();
        app.show_preview(2, AlignMethod::PointPairs, p.alignment, None, Vec::new(), "placed".into());
        app.next_placement();
        let p = app.align_preview.as_ref().unwrap();
        assert!((p.shown, p.placements.len()) == (0, 0) && p.check.is_none());
    }

    #[test]
    fn auto_align_of_two_halves_of_a_bare_plate_offers_placements_to_step_through() {
        let mut app = app();
        let own = scancraft_align::rigid(glam::Quat::from_rotation_z(70f32.to_radians()), Vec3::new(12.0, -30.0, 0.0));
        let m = own.to_mat4();
        let points = |v: Vec<(Vec3, Vec3)>| -> Vec<Point3D> { v.into_iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect() };
        add_fixed_pass(&mut app, 1, points(bare_plate(|x| x <= 20.0, 3)), Transform::default());
        add_fixed_pass(&mut app, 2, points(bare_plate(|x| x >= -20.0, 4).into_iter().map(|(p, n)| (m.transform_point3(p), own.rotation * n)).collect()), Transform::default());
        app.passes[1].meta.alignment = AlignState::Unaligned;
        app.settings.whole_scene = true;
        app.align_auto(2);
        let t0 = Instant::now();
        while app.busy.is_some() && t0.elapsed() < Duration::from_secs(120) {
            app.poll_jobs();
            std::thread::sleep(Duration::from_millis(20));
        }
        let preview = app.align_preview.as_ref().unwrap_or_else(|| panic!("no proposal: {}", app.status));
        let check = preview.check.expect("an automatic alignment has a check");
        assert!(check.ambiguity.is_some() && preview.placements.len() > 1, "{} placements, {}", preview.placements.len(), app.status);
        assert!(app.status.contains("another fits almost as well"), "{}", app.status);
        assert_ne!(alignment::checked_verdict(&preview.alignment.quality, Some(&check)), Verdict::Good);
        app.next_placement();
        assert_eq!(app.align_preview.as_ref().unwrap().shown, 1);
        let shown = app.align_preview.as_ref().unwrap().alignment.transform;
        app.accept_preview();
        assert_eq!(app.passes[1].meta.transform.translation, shown.translation);
    }

    /// The two halves of a bare plate (nothing tells the half-turned placement from the right
    /// one) as passes 1 (reference) and 2 (not aligned), in the order Align All needs.
    fn app_with_two_bare_plate_halves() -> ScanCraftApp {
        let mut app = app();
        let own = scancraft_align::rigid(glam::Quat::from_rotation_z(70f32.to_radians()), Vec3::new(12.0, -30.0, 0.0));
        let m = own.to_mat4();
        let points = |v: Vec<(Vec3, Vec3)>| -> Vec<Point3D> { v.into_iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect() };
        add_fixed_pass(&mut app, 1, points(bare_plate(|x| x <= 20.0, 3)), Transform::default());
        add_fixed_pass(&mut app, 2, points(bare_plate(|x| x >= -20.0, 4).into_iter().map(|(p, n)| (m.transform_point3(p), own.rotation * n)).collect()), Transform::default());
        app.passes[1].meta.alignment = AlignState::Unaligned;
        app.settings.whole_scene = true;
        app
    }

    #[test]
    fn align_all_of_two_halves_of_a_bare_plate_flags_the_pass_steps_to_its_rival_and_accept_takes_it() {
        let mut app = app_with_two_bare_plate_halves();
        app.align_all();
        wait_for_jobs(&mut app, Duration::from_secs(120));
        let preview = app.poses_preview.as_ref().unwrap_or_else(|| panic!("no proposal: {}", app.status));
        let crate::app::Proposal::AlignAll(outcome) = &preview.proposal else { panic!("not an Align All proposal") };
        let moved: Vec<_> = outcome.moved().collect();
        assert_eq!(moved.len(), 1, "pass 2 is placed at all: {} / {:?}", app.status, outcome.edges);
        let p = moved[0];
        let a = p.ambiguity.unwrap_or_else(|| panic!("the placed pass is flagged: {p:?} / {:?}", outcome.edges));
        assert!(a.ratio >= 0.7 && a.pair == (1, 2), "{a:?}");
        // The pair carries it too, and neither shows as Good.
        let pair = outcome.edges.iter().find(|e| e.ambiguity.is_some()).expect("the pair is flagged");
        assert_ne!(pair.shown_verdict(), Some(Verdict::Good));
        eprintln!("raw verdict {:?}, shown {:?}, status: {}", p.quality.map(|q| q.verdict()), p.shown_verdict(), app.status);
        assert_ne!(p.shown_verdict(), Some(Verdict::Good), "{:?}", p.quality);
        assert_ne!(app.tone, Tone::Success, "{}", app.status);
        assert!(app.status.contains("another placement fits almost as well"), "{}", app.status);
        // The pair's rival can be stepped to: the pass moves, nothing measured it there, Accept takes it.
        let measured = p.pose.unwrap();
        assert!(p.rival.is_some(), "the flagged pair offers its rival: {p:?}");
        let first_point = |app: &ScanCraftApp| app.poses_preview.as_ref().unwrap().layers.iter().find(|(id, _)| *id == 2).unwrap().1.cloud.points[0].position;
        let shown_before = first_point(&app);
        app.switch_align_all_placement(2);
        let (rival_pose, ratio) = {
            let crate::app::Proposal::AlignAll(o) = &app.poses_preview.as_ref().unwrap().proposal else { unreachable!() };
            let p = o.moved().next().unwrap();
            assert!(p.rival.unwrap().chosen && p.moved_from_measured() && p.shown_verdict().is_none());
            (p.pose.unwrap(), p.rival.unwrap().ratio)
        };
        assert!(rival_pose.rotation.angle_between(measured.rotation) > 0.5 || (rival_pose.translation - measured.translation).length() > 2.0, "the rival is another placement");
        assert_ne!(first_point(&app), shown_before, "the preview moved");
        assert!(app.status.contains("placement 2 of 2") && app.status.contains(&format!("{:.0} %", ratio * 100.0)), "{}", app.status);
        assert_eq!(app.tone, Tone::Warning);
        // Accepting takes the placement shown and keeps the warning.
        app.accept_poses();
        assert!((app.passes[1].meta.transform.translation - rival_pose.translation).length() < 1e-4);
        assert!(matches!(app.passes[1].meta.alignment, AlignState::Aligned { quality: None, .. }), "a pass at a rival placement keeps no quality that was measured elsewhere: {:?}", app.passes[1].meta.alignment);
        assert_ne!(app.tone, Tone::Success, "{}", app.status);
        assert!(app.status.contains("Scan 2 is at an alternative placement · check it before Merge"), "{}", app.status);
        // ...and the pass remembers that its place is a guess: Uncertain, not Good.
        let state = app.passes[1].meta.alignment;
        assert_eq!(state.doubt().map(|d| d.alternative), Some(true), "{state:?}");
        assert_eq!(state.verdict(), Some(Verdict::Fair));
    }

    /// A hand-made Align All proposal: pass 1 the reference, 2 placed from it with a rival
    /// placement, 3 placed from 2, 4 from the reference, and 5 not connected.
    fn outcome_with_a_rival() -> alignment::AlignAllOutcome {
        let t = |x: f32, deg: f32| rt(glam::Quat::from_rotation_z(deg.to_radians()), Vec3::new(x, 0.0, 0.0));
        let placement = |id: u32, pose: Option<Transform>, parent: Option<u32>, rival: Option<Transform>| alignment::Placement {
            id,
            pose,
            quality: None,
            parent,
            reference: id == 1,
            ambiguity: None,
            measured_pose: pose,
            rival: rival.map(|relative| alignment::Rival { relative, ratio: 0.9, chosen: false }),
            weak: None,
        };
        alignment::AlignAllOutcome {
            placements: vec![
                placement(1, Some(Transform::default()), None, None),
                placement(2, Some(t(10.0, 0.0)), Some(1), Some(t(40.0, 180.0))),
                placement(3, Some(scancraft_align::compose(&t(10.0, 0.0), &t(0.0, 30.0))), Some(2), None),
                placement(4, Some(t(-20.0, 90.0)), Some(1), None),
                placement(5, None, None, None),
            ],
            edges: Vec::new(),
            refine: None,
            seconds: 0.0,
        }
    }

    #[test]
    fn switching_a_pass_to_its_rival_moves_the_passes_that_hang_from_it_and_switching_back_restores_them() {
        let mut outcome = outcome_with_a_rival();
        let before: Vec<Option<Transform>> = outcome.placements.iter().map(|p| p.pose).collect();
        assert!(outcome.switch(4).is_none() && outcome.switch(1).is_none() && outcome.switch(5).is_none(), "no rival, nothing to switch");
        assert_eq!(outcome.placements.iter().map(|p| p.pose).collect::<Vec<_>>(), before);
        let moved = outcome.switch(2).expect("pass 2 has a rival");
        assert_eq!(moved.iter().map(|m| m.0).collect::<Vec<_>>(), vec![2, 3], "pass 2 and the pass that hangs from it, not the reference or pass 4");
        let (p2, p3) = (outcome.placements[1].clone(), outcome.placements[2].clone());
        // Pass 2 is at its parent's pose composed with the rival; pass 3 keeps its place relative to pass 2.
        let rival = scancraft_align::compose(&Transform::default(), &rt(glam::Quat::from_rotation_z(std::f32::consts::PI), Vec3::new(40.0, 0.0, 0.0)));
        assert!((p2.pose.unwrap().translation - rival.translation).length() < 1e-4);
        let rel_before = scancraft_align::compose(&before[1].unwrap().inverse(), &before[2].unwrap());
        let rel_after = scancraft_align::compose(&p2.pose.unwrap().inverse(), &p3.pose.unwrap());
        assert!((rel_before.translation - rel_after.translation).length() < 1e-4 && rel_before.rotation.angle_between(rel_after.rotation) < 1e-4);
        assert_eq!(outcome.placements[0].pose, before[0]);
        assert_eq!(outcome.placements[3].pose, before[3]);
        assert!(p2.moved_from_measured() && p3.moved_from_measured() && !outcome.placements[3].moved_from_measured());
        assert!(p2.shown_verdict().is_none(), "nothing measured the pass where it is now");
        // Back to the best: exactly the measured poses.
        let back = outcome.switch(2).expect("again");
        assert_eq!(back.iter().map(|m| m.0).collect::<Vec<_>>(), vec![2, 3]);
        assert_eq!(outcome.placements.iter().map(|p| p.pose).collect::<Vec<_>>(), before);
        assert!(outcome.placements.iter().all(|p| !p.moved_from_measured()));
    }

    /// A fit that is Good on its own.
    fn good_fit() -> Quality {
        Quality { overlap: 0.5, rmse_mm: 0.3, visibility_conflict: 0.01, inliers: 5000, slide_mm: 2.0, ..Quality::NONE }
    }

    /// [`outcome_with_a_rival`] as measured: every placed pass with a Good fit; pass 2 placed
    /// through the ambiguous pair 1-2 (98 %), and pass 3, which hangs from it, too.
    fn ambiguous_outcome() -> alignment::AlignAllOutcome {
        let mut o = outcome_with_a_rival();
        for p in &mut o.placements {
            if p.pose.is_some() && !p.reference {
                p.quality = Some(good_fit());
            }
            if p.id == 2 || p.id == 3 {
                p.ambiguity = Some(alignment::PairAmbiguity { ratio: 0.98, agreement: None, pair: (1, 2) });
            }
            if let Some(r) = p.rival.as_mut() {
                r.ratio = 0.98;
            }
        }
        o
    }

    /// Passes 1 (reference) to 5 (not aligned), as [`outcome_with_a_rival`] needs them.
    fn app_for_outcome() -> ScanCraftApp {
        let mut app = app();
        add_pass(&mut app, 1, AlignState::Reference);
        for id in 2..=5 {
            add_pass(&mut app, id, AlignState::Unaligned);
        }
        app
    }

    fn propose(app: &mut ScanCraftApp, outcome: alignment::AlignAllOutcome) {
        app.poses_preview = Some(crate::app::PosesPreview { proposal: crate::app::Proposal::AlignAll(Box::new(outcome)), layers: Vec::new() });
    }

    fn pass_state(app: &ScanCraftApp, id: u32) -> AlignState {
        app.passes.iter().find(|p| p.id == id).unwrap().meta.alignment
    }

    /// The browser dot's colour of pass `id`.
    fn dot(app: &ScanCraftApp, id: u32) -> egui::Color32 {
        crate::ui_panels::align_colour(pass_state(app, id), &scancraft_ui::Tokens::get())
    }

    #[test]
    fn a_weakly_held_placement_is_neither_good_in_the_refine_preview_nor_a_success_after_accept() {
        // Verification item N2 of docs/reports/2026-12-03-align-rim-slide.md: the Refine All
        // preview showed a weakly held pass as Good (its own flag was ignored) although Accept
        // stores it as Fair, and accepting Align All or Refine All said "Next: Merge" in green.
        let t = scancraft_ui::Tokens::get();
        let weak = Quality { weak: true, ..good_fit() };
        // Align All: pass 2 placed with the re-fit's flag on its quality.
        let mut app = app_for_outcome();
        let mut outcome = ambiguous_outcome();
        for p in &mut outcome.placements {
            p.ambiguity = None;
            p.rival = None;
            if p.id == 2 {
                p.quality = Some(weak);
                p.weak = Some(2.0);
            }
        }
        propose(&mut app, outcome);
        app.accept_poses();
        assert_eq!(pass_state(&app, 2).verdict(), Some(Verdict::Fair));
        assert_eq!(app.tone, Tone::Warning, "{}", app.status);
        assert!(app.status.contains("Pass 2 is held only weakly by the overlap") && app.status.contains("check it before Merge"), "{}", app.status);
        assert!(!app.status.contains("Next: Merge"), "{}", app.status);
        assert_eq!(dot(&app, 2), t.warning);
        // Refine All: the preview shows the verdict the pass gets on Accept, and Accept warns.
        app.align_preview = None;
        let good = good_fit();
        assert_eq!(good.verdict(), Verdict::Good);
        assert_eq!(crate::ui_panels::refined_verdict(&app, 2, &good), Verdict::Fair, "the stored weak flag keeps the preview off Good");
        assert_eq!(crate::ui_panels::refined_verdict(&app, 4, &good), Verdict::Good, "a confident pass is shown Good");
        let refined = alignment::RefineOutcome { poses: vec![(2, pass_state(&app, 2).quality().map_or(Transform::default(), |_| app.passes[1].meta.transform))], edges: Vec::new(), qualities: vec![(2, good)], seconds: 0.0 };
        app.poses_preview = Some(crate::app::PosesPreview { proposal: crate::app::Proposal::Refine(Box::new(refined)), layers: Vec::new() });
        app.accept_poses();
        assert_eq!(pass_state(&app, 2).verdict(), Some(Verdict::Fair));
        assert_eq!(app.tone, Tone::Warning, "{}", app.status);
        assert!(app.status.contains("held only weakly") && !app.status.contains("Next: Merge"), "{}", app.status);
    }

    #[test]
    fn accepting_an_ambiguous_align_all_placement_remembers_it_and_never_shows_good() {
        let mut app = app_for_outcome();
        let t = scancraft_ui::Tokens::get();
        propose(&mut app, ambiguous_outcome());
        app.accept_poses();
        let state = pass_state(&app, 2);
        assert_eq!(state.doubt(), Some(crate::project::PlacementDoubt { ratio: Some(0.98), alternative: false }), "{state:?}");
        assert_eq!(state.verdict(), Some(Verdict::Fair), "a Good fit placed through an ambiguous pair is Uncertain");
        assert!(state.label().contains("ambiguous"), "{}", state.label());
        assert_ne!(dot(&app, 2), t.agent_ok, "not the green of a confident placement");
        assert_eq!(dot(&app, 2), t.warning);
        // Pass 4 was placed through a clear pair: Good, green, nothing in doubt.
        assert_eq!(pass_state(&app, 4).doubt(), None);
        assert_eq!(pass_state(&app, 4).verdict(), Some(Verdict::Good));
        assert_eq!(dot(&app, 4), t.agent_ok);
        // The status names the ambiguous passes and the one still to place.
        assert_eq!(app.tone, Tone::Warning, "{}", app.status);
        assert!(app.status.contains("Pass 5 is still not aligned"), "the unaligned pass is named: {}", app.status);
        assert!(app.status.contains("another placement fits almost as well for Pass 2, Pass 3 · check them before Merge"), "{}", app.status);
        // Kept through undo / redo and a move of the project frame.
        app.undo();
        assert_eq!(pass_state(&app, 2), AlignState::Unaligned);
        app.redo();
        assert!(pass_state(&app, 2).doubt().is_some());
        app.move_project_frame(rt(glam::Quat::from_rotation_z(0.3), Vec3::new(5.0, 0.0, 0.0)), "Move");
        assert_eq!(pass_state(&app, 2).doubt(), Some(crate::project::PlacementDoubt { ratio: Some(0.98), alternative: false }));
    }

    #[test]
    fn one_ambiguous_pass_is_checked_as_it_not_them() {
        let mut app = app_for_outcome();
        let mut o = ambiguous_outcome();
        // Only pass 2 is a guess, and every pass is placed.
        o.placements.retain(|p| p.id != 3 && p.id != 5);
        app.passes.retain(|p| p.id != 3 && p.id != 5);
        propose(&mut app, o);
        app.accept_poses();
        assert_eq!(app.tone, Tone::Warning);
        assert!(app.status.ends_with("another placement fits almost as well for Pass 2 · check it before Merge"), "{}", app.status);
    }

    #[test]
    fn an_accepted_align_all_rival_is_uncertain_not_measured_and_its_followers_are_in_doubt_too() {
        let mut app = app_for_outcome();
        propose(&mut app, ambiguous_outcome());
        app.switch_align_all_placement(2);
        assert!(app.status.contains("placement 2 of 2"), "{}", app.status);
        app.switch_align_all_placement(2);
        assert!(app.status.contains("back to placement 1 of 2, the best") && !app.status.contains("again"), "says it once: {}", app.status);
        app.switch_align_all_placement(2);
        app.accept_poses();
        let state = pass_state(&app, 2);
        assert!(matches!(state, AlignState::Aligned { quality: None, .. }), "nothing measured it there: {state:?}");
        assert_eq!(state.doubt(), Some(crate::project::PlacementDoubt { ratio: Some(0.98), alternative: true }));
        assert_eq!(state.verdict(), Some(Verdict::Fair), "an explicit Uncertain, not no verdict");
        assert!(state.label().contains("alternative placement"), "{}", state.label());
        assert!(!state.label_without_doubt().contains("alternative"), "Selected pass says it once, on the doubt's own line: {}", state.label_without_doubt());
        assert_eq!(dot(&app, 2), scancraft_ui::Tokens::get().warning);
        // Pass 3 moved along with it.
        assert_eq!(pass_state(&app, 3).doubt().map(|d| d.alternative), Some(true));
        assert_eq!(pass_state(&app, 3).verdict(), Some(Verdict::Fair));
        // The status words an alternative as one, not as "fits almost as well".
        assert_eq!(app.tone, Tone::Warning);
        assert!(app.status.contains("Pass 2, Pass 3 are at alternative placements · check them before Merge"), "{}", app.status);
        assert!(!app.status.contains("almost as well"), "{}", app.status);
    }

    #[test]
    fn a_pass_moved_along_with_a_chosen_rival_takes_that_rivals_percentage() {
        let mut app = app_for_outcome();
        let mut o = ambiguous_outcome();
        for p in &mut o.placements {
            // Pass 2's rival scores 75 % of the best; pass 3 hangs from it through a pair at 85 %
            // (its strongest ambiguity on the way to the reference).
            if let Some(r) = p.rival.as_mut() {
                r.ratio = 0.75;
            }
            if p.id == 3 {
                p.ambiguity = Some(alignment::PairAmbiguity { ratio: 0.85, agreement: None, pair: (2, 3) });
            }
        }
        propose(&mut app, o);
        app.switch_align_all_placement(2);
        app.accept_poses();
        assert_eq!(pass_state(&app, 2).doubt(), Some(crate::project::PlacementDoubt { ratio: Some(0.75), alternative: true }));
        assert_eq!(pass_state(&app, 3).doubt(), Some(crate::project::PlacementDoubt { ratio: Some(0.75), alternative: true }), "the alternative that moved it, not the 85 % pair");
    }

    #[test]
    fn the_ambiguous_tip_names_the_next_placement_button_of_the_pair_it_is_about() {
        let mut o = ambiguous_outcome();
        // Pass 3 also has a rival of its own pair 2-3, but its ambiguity is pair 1-2 (stronger).
        o.placements[2].rival = Some(alignment::Rival { relative: Transform::default(), ratio: 0.75, chosen: false });
        let a2 = o.placements[1].ambiguity.unwrap();
        let a3 = o.placements[2].ambiguity.unwrap();
        assert_eq!(crate::ui_panels::ambiguity_step_owner(&o, &a2), Some(2), "pass 2's own pair: the button below it");
        assert_eq!(crate::ui_panels::ambiguity_step_owner(&o, &a3), Some(2), "pair 1-2 is stepped under pass 2, not below pass 3");
        // Pass 3's own pair, when that is the one it reports.
        let own = alignment::PairAmbiguity { ratio: 0.9, agreement: None, pair: (2, 3) };
        assert_eq!(crate::ui_panels::ambiguity_step_owner(&o, &own), Some(3));
        // A pair no button steps.
        let none = alignment::PairAmbiguity { ratio: 0.9, agreement: None, pair: (1, 4) };
        assert_eq!(crate::ui_panels::ambiguity_step_owner(&o, &none), None);
    }

    #[test]
    fn a_clear_align_pass_result_with_guesses_left_elsewhere_says_check_them_not_success() {
        let mut app = app_for_outcome();
        propose(&mut app, ambiguous_outcome());
        app.accept_poses();
        // Pass 5 is the last unaligned one; Point Pairs places it.
        let fit = Alignment { transform: rt(glam::Quat::IDENTITY, Vec3::new(1.0, 0.0, 0.0)), quality: good_fit() };
        app.show_preview(5, AlignMethod::PointPairs, fit, None, Vec::new(), "placed".into());
        app.accept_preview();
        assert_eq!(pass_state(&app, 5).doubt(), None);
        assert_eq!(app.tone, Tone::Warning, "{}", app.status);
        assert_eq!(app.status, "Aligned Pass 5; another placement fits almost as well for Pass 2, Pass 3 · check them before Merge");
    }

    #[test]
    fn align_pass_accept_of_an_ambiguous_best_or_an_alternative_warns_and_remembers_it() {
        let (mut app, _) = app_with_placements();
        let t = scancraft_ui::Tokens::get();
        // The best, with a rival at 90 %.
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert_eq!(state.doubt(), Some(crate::project::PlacementDoubt { ratio: Some(0.9), alternative: false }), "{state:?}");
        assert_eq!(state.verdict(), Some(Verdict::Fair));
        assert_ne!(dot(&app, 2), t.agent_ok);
        assert_eq!(app.tone, Tone::Warning, "{}", app.status);
        assert!(app.status.contains("another placement fits almost as well (90 %) · check it before Merge"), "{}", app.status);
        assert!(!app.status.contains("All passes are aligned"), "{}", app.status);
        // An alternative (placement 3 of 3, 80 % of the best).
        let (mut app, _) = app_with_placements();
        app.show_placement(2);
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert_eq!(state.doubt().map(|d| d.alternative), Some(true), "{state:?}");
        assert!((state.doubt().unwrap().ratio.unwrap() - 0.8).abs() < 1e-5);
        assert_ne!(state.verdict(), Some(Verdict::Good));
        assert_eq!(app.tone, Tone::Warning);
        assert!(app.status.contains("alternative placement (80 % of the best), not a confident result · check it before Merge"), "{}", app.status);
    }

    #[test]
    fn point_pairs_a_clear_align_pass_result_and_make_reference_decide_a_doubtful_placement_and_refine_keeps_it() {
        let ambiguous = |app: &mut ScanCraftApp| {
            let doubt = Some(crate::project::PlacementDoubt { ratio: Some(0.95), alternative: false });
            if let Some(p) = app.passes.iter_mut().find(|p| p.id == 2) {
                p.meta.alignment = AlignState::Aligned { method: AlignMethod::AllPasses, quality: Some(good_fit()), doubt, check: None };
            }
        };
        let fit = Alignment { transform: rt(glam::Quat::IDENTITY, Vec3::new(1.0, 0.0, 0.0)), quality: good_fit() };
        // Point Pairs.
        let (mut app, _) = app_with_placements();
        app.align_preview = None;
        ambiguous(&mut app);
        app.show_preview(2, AlignMethod::PointPairs, fit, None, Vec::new(), "placed".into());
        app.accept_preview();
        assert_eq!(pass_state(&app, 2).doubt(), None);
        assert_eq!(pass_state(&app, 2).verdict(), Some(Verdict::Good));
        assert_eq!(dot(&app, 2), scancraft_ui::Tokens::get().agent_ok);
        assert_eq!(app.tone, Tone::Success, "{}", app.status);
        // Align Pass with a clear best.
        ambiguous(&mut app);
        let clear = AlignCheck { reverse: good_fit(), agreement: None, consistency: scancraft_align::Consistency::NotChecked, reverse_check: None, consistent: false, runs: 6, agreeing: 6, object_only: true, ambiguity: None };
        app.show_preview(2, AlignMethod::Auto, fit, Some(clear), Vec::new(), "found".into());
        app.accept_preview();
        assert_eq!(pass_state(&app, 2).doubt(), None);
        // Refine All keeps it (refining does not decide between symmetric placements).
        ambiguous(&mut app);
        let refined = alignment::RefineOutcome { poses: vec![(2, fit.transform)], edges: Vec::new(), qualities: vec![(2, good_fit())], seconds: 0.0 };
        app.poses_preview = Some(crate::app::PosesPreview { proposal: crate::app::Proposal::Refine(Box::new(refined)), layers: Vec::new() });
        // The preview already shows the verdict the pass gets on Accept: a Good fit of a guess is not Good.
        let shown = crate::ui_panels::refined_verdict(&app, 2, &good_fit());
        assert_eq!(shown, Verdict::Fair, "the Refine All preview never shows a guess as Good");
        assert_eq!(crate::ui_panels::refined_verdict(&app, 1, &good_fit()), Verdict::Good, "a pass with nothing in doubt is judged by its fit");
        app.accept_poses();
        let state = pass_state(&app, 2);
        assert!(matches!(state, AlignState::Aligned { method: AlignMethod::Refined, .. }), "{state:?}");
        assert!(state.doubt().is_some() && state.verdict() == Some(Verdict::Fair), "{state:?}");
        assert_eq!(state.verdict(), Some(shown), "preview and Selected pass agree");
        // ...and the status does not send the user on to Merge in the success colour.
        assert_eq!(app.tone, Tone::Warning, "{}", app.status);
        assert_eq!(app.status, "Refined 1 pass; another placement fits almost as well for Scan 2 · check it before Merge");
        // Make Reference: the reference is no guess.
        app.set_reference(2);
        assert_eq!(pass_state(&app, 2), AlignState::Reference);
        assert_eq!(pass_state(&app, 1).doubt(), None, "the old reference is placed with nothing in doubt");
    }

    #[test]
    fn refine_all_does_not_clear_a_weakly_held_placement() {
        let (mut app, _) = app_with_placements();
        app.align_preview = None;
        let weak = Quality { weak: true, ..good_fit() };
        app.passes.iter_mut().find(|p| p.id == 2).unwrap().meta.alignment = AlignState::Aligned { method: AlignMethod::AllPasses, quality: Some(weak), doubt: None, check: None };
        assert_eq!(pass_state(&app, 2).verdict(), Some(Verdict::Fair), "the aligner's flag keeps it off Good");
        assert_eq!(dot(&app, 2), scancraft_ui::Tokens::get().warning, "the dot is a warning, not the green of a confident placement");
        // Refine All re-measures the pass's pairs; the weakness is the aligner's, not a pair number.
        let refined = alignment::RefineOutcome { poses: vec![(2, rt(glam::Quat::IDENTITY, Vec3::ZERO))], edges: Vec::new(), qualities: vec![(2, good_fit())], seconds: 0.0 };
        app.poses_preview = Some(crate::app::PosesPreview { proposal: crate::app::Proposal::Refine(Box::new(refined)), layers: Vec::new() });
        app.accept_poses();
        let state = pass_state(&app, 2);
        assert!(state.quality().unwrap().weak, "Refine All keeps the weak flag: {state:?}");
        assert_eq!(state.verdict(), Some(Verdict::Fair), "a weakly held pass is never Good again: {state:?}");
    }

    #[test]
    fn kept_open_places_survive_save_and_reopen() {
        let dir = temp_dir("keep-open-save");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.solid_keep.push(crate::model::SolidKeepSite { centre: [1.5, 2.5, 3.5], normal: [0.0, 0.0, 1.0], radius_mm: 2.6 });
        app.solid_keep.push(crate::model::SolidKeepSite { centre: [-4.0, 5.0, 6.0], normal: [1.0, 0.0, 0.0], radius_mm: 1.2 });
        let project = dir.join("project");
        app.save_project(project.clone());
        finish_job(&mut app);
        release(&mut app);
        let mut reopened = self::app();
        reopened.open_project(project.clone());
        finish_job(&mut reopened);
        assert_eq!(reopened.solid_keep.len(), 2, "{}", reopened.status);
        assert_eq!(reopened.solid_keep, app.solid_keep);
        // They belong to their tab.
        reopened.new_tab();
        assert!(reopened.solid_keep.is_empty(), "a new tab starts without them");
        reopened.switch_tab(0);
        assert_eq!(reopened.solid_keep.len(), 2);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn swapping_tabs_rebuilds_the_make_solid_click_targets() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.open_tool(Tool::MakeSolid);
        let first = app.solid_picking.as_ref().expect("click targets").points[0].0;
        // Another project in a new tab, with Make Solid open there too.
        app.new_tab();
        add_fixed_pass(&mut app, 1, plate_with_dark_hole(), Transform::default());
        app.open_tool(Tool::MakeSolid);
        let second = app.solid_picking.as_ref().expect("click targets").points[0].0;
        assert!(first.distance(second) > 1.0, "the targets are this tab's points, not the other tab's");
        // Back to the first tab: its own points again, not the second tab's copy.
        app.switch_tab(0);
        let back = app.solid_picking.as_ref().expect("Make Solid is still open in this tab").points[0].0;
        assert!(back.distance(first) < 1e-3, "the click targets belong to the tab's own project");
    }

    #[test]
    fn a_project_saved_before_kept_open_places_opens_with_none() {
        // The settings section of an older project has no `solid_keep_open`: read as none.
        let dir = temp_dir("keep-open-legacy");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.solid_keep.push(crate::model::SolidKeepSite { centre: [1.5, 2.5, 3.5], normal: [0.0, 0.0, 1.0], radius_mm: 2.6 });
        let project = dir.join("project");
        app.save_project(project.clone());
        finish_job(&mut app);
        release(&mut app);
        // Remove the field from the saved project file, as an older version wrote it.
        let file = scancraft_io::project::locate(&project).expect("saved").file;
        let text = std::fs::read_to_string(&file).expect("project file");
        let mut json: serde_json::Value = serde_json::from_str(&text).expect("json");
        if let Some(p) = json.get_mut("settings").and_then(|s| s.get_mut("processing")).and_then(|p| p.as_object_mut()) {
            p.remove("solid_keep_open");
        } else if let Some(p) = json.get_mut("processing").and_then(|p| p.as_object_mut()) {
            p.remove("solid_keep_open");
        }

        std::fs::write(&file, serde_json::to_string(&json).expect("json")).expect("write");
        let mut reopened = self::app();
        reopened.open_project(project);
        finish_job(&mut reopened);
        assert!(reopened.solid_keep.is_empty(), "older projects read as no kept-open places");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_doubtful_placement_survives_save_and_reopen() {
        let dir = temp_dir("placement-doubt");
        let (mut app, _) = app_with_placements();
        app.show_placement(1);
        app.accept_preview();
        let before = pass_state(&app, 2);
        assert!(before.doubt().is_some());
        let project = dir.join("project");
        app.save_project(project.clone());
        finish_job(&mut app);
        release(&mut app);
        let mut reopened = self::app();
        reopened.open_project(project);
        finish_job(&mut reopened);
        assert_eq!(reopened.passes.len(), 2, "{}", reopened.status);
        let after = pass_state(&reopened, 2);
        assert_eq!(after.doubt(), before.doubt(), "{after:?}");
        assert_eq!(after.verdict(), before.verdict());
        assert_eq!(dot(&reopened, 2), scancraft_ui::Tokens::get().warning);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A direction check that a seeded reverse ICP confirmed: the unseeded runs disagree.
    fn reverse_icp_check() -> AlignCheck {
        AlignCheck {
            reverse: Quality { overlap: 0.5, rmse_mm: 0.3, visibility_conflict: 0.01, inliers: 5000, slide_mm: 2.0, ..Quality::NONE },
            agreement: Some(scancraft_align::Agreement { rotation_deg: 178.0, offset_mm: 41.3 }),
            consistency: scancraft_align::Consistency::ReverseIcp,
            reverse_check: Some(scancraft_align::Agreement { rotation_deg: 0.3, offset_mm: 2.1 }),
            consistent: true,
            runs: 6,
            agreeing: 6,
            object_only: true,
            ambiguity: None,
        }
    }

    /// Two fixed passes, the second placed by an accepted Align Pass whose check was a seeded
    /// reverse ICP.
    fn app_with_an_accepted_check() -> ScanCraftApp {
        let mut app = app();
        app.stage = Stage::Align;
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        let q = Quality { overlap: 0.5, rmse_mm: 0.3, visibility_conflict: 0.01, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        app.show_preview(2, AlignMethod::Auto, Alignment { transform: Transform::default(), quality: q }, Some(reverse_icp_check()), Vec::new(), "found".into());
        app.accept_preview();
        app
    }

    #[test]
    fn the_both_ways_check_stays_with_an_accepted_placement_and_is_shown() {
        let mut app = app_with_an_accepted_check();
        let got = pass_state(&app, 2).check().expect("the check is kept with the accepted pose");
        assert_eq!(crate::ui_panels::both_ways_text(&got), "Yes · confirmed by a fit from the other pass, 0.3°, 2.1 mm");
        // The selected pass's rows say it after Accept (they used to lose it with the preview).
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let out = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(300.0, 2000.0))), ..Default::default() }, |ui| {
            crate::ui_panels::selection_for_test(&mut app, ui);
        });
        let mut texts = Vec::new();
        for clipped in &out.shapes {
            collect_shape_text(&clipped.shape, &mut texts);
        }
        assert!(texts.iter().any(|t| t == "Both ways"), "the row: {texts:?}");
        assert!(texts.iter().any(|t| t.contains("confirmed by a fit from the other pass, 0.3°")), "the value: {texts:?}");
    }

    #[test]
    fn the_both_ways_check_survives_save_and_reopen_and_goes_with_the_pose() {
        let dir = temp_dir("align-check-saved");
        let mut app = app_with_an_accepted_check();
        let before = pass_state(&app, 2).check().expect("kept");
        let project = dir.join("project");
        app.save_project(project.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        release(&mut app);
        let mut reopened = self::app();
        reopened.open_project(project.clone());
        wait_for_jobs(&mut reopened, Duration::from_secs(60));
        let after = pass_state(&reopened, 2).check().expect("the direction check comes back with the pose");
        assert_eq!(after, before, "the same check after reopening");
        assert_eq!(crate::ui_panels::both_ways_text(&after), "Yes · confirmed by a fit from the other pass, 0.3°, 2.1 mm");
        release(&mut reopened);
        // Kept at the pose it was saved with: a pass moved since then (an older version keeps
        // the field) must not show a check made for another place.
        let file = std::fs::read_dir(&project).unwrap().flatten().map(|e| e.path()).find(|p| p.extension().is_some_and(|e| e == "scancraft")).expect("project file");
        let mut json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&file).unwrap()).unwrap();
        json["passes"][1]["transform"]["translation"][0] = serde_json::json!(25.0);
        std::fs::write(&file, serde_json::to_string_pretty(&json).unwrap()).unwrap();
        let mut moved = self::app();
        moved.open_project(project);
        wait_for_jobs(&mut moved, Duration::from_secs(60));
        assert!(pass_state(&moved, 2).check().is_none(), "a check saved for another pose is ignored");
        release(&mut moved);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The painted texts of the selected pass's rows (headless).
    fn selection_texts(app: &mut ScanCraftApp) -> Vec<String> {
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let out = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(300.0, 3000.0))), ..Default::default() }, |ui| {
            crate::ui_panels::selection_for_test(app, ui);
        });
        let mut texts = Vec::new();
        for clipped in &out.shapes {
            collect_shape_text(&clipped.shape, &mut texts);
        }
        texts
    }

    /// The value painted right after the row label `label` in a card.
    fn row_value(texts: &[String], label: &str) -> Option<String> {
        let i = texts.iter().position(|t| t == label)?;
        texts.get(i + 1).cloned()
    }

    #[test]
    fn the_selected_pass_names_where_it_came_from_and_what_the_object_is() {
        let dir = temp_dir("selection-rows");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() });
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..Default::default() }, 10);
        app.selection = Some(Node::Pass(id));
        let texts = selection_texts(&mut app);
        assert_eq!(row_value(&texts, "Source").as_deref(), Some("Captured with Virtual Pro 3D"), "a captured pass says where it came from: {texts:?}");
        // Nothing worked the object out yet: the row says so instead of being absent.
        assert_eq!(row_value(&texts, "Object").as_deref(), Some("Not worked out yet"), "{texts:?}");
        // Once Clean's preview has the automatic choice, the row shows it.
        app.stage = Stage::Clean;
        assert!(app.wait_for_proposal(Duration::from_secs(120)));
        let texts = selection_texts(&mut app);
        let object = row_value(&texts, "Object").expect("the object row");
        assert!(object.contains(" of ") && object.ends_with(" points"), "the computed choice: {object} ({texts:?})");
        // A stale mask saved for another keyframe set or surface must not show on the Object row.
        crate::isolation::set_pass_keys(&app.passes[0].mask, Some(0xDEAD_BEEF_CAFE_BABE), Some(0xDEAD_BEEF_CAFE_BABE), 0.5);
        let stale_texts = selection_texts(&mut app);
        assert_eq!(row_value(&stale_texts, "Object").as_deref(), Some("Not worked out yet"), "stale cached labels are ignored: {stale_texts:?}");
        release(&mut app);

        // An imported pass and one added from another project.
        let mut imported = self::app();
        add_fixed_pass(&mut imported, 1, table_and_block(), Transform::default());
        imported.selection = Some(Node::Pass(1));
        let texts = selection_texts(&mut imported);
        assert_eq!(row_value(&texts, "Source").as_deref(), Some("Imported from scan1.ply"), "{texts:?}");
        imported.passes[0].meta.origin = crate::project::PassOrigin::Project { source: "Other part".into() };
        let texts = selection_texts(&mut imported);
        assert_eq!(row_value(&texts, "Source").as_deref(), Some("Added from project Other part"), "{texts:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_freshly_scanned_pass_never_shows_an_unexplained_status_dot() {
        // The amber dot of a just-scanned pass is "not aligned yet", and the dot itself says so
        // (the row's own tooltip does not reach it). The first pass is the reference, not amber.
        let dir = temp_dir("fresh-dot");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() });
        let first = capture_pass(&mut app, ScanConfig { color_texture: false, ..Default::default() }, 8);
        let t = scancraft_ui::Tokens::get();
        assert_eq!(pass_state(&app, first), AlignState::Reference);
        assert_eq!(dot(&app, first), t.accent, "the first pass defines the frame");
        assert!(!crate::ui_panels::align_dot_tip(pass_state(&app, first)).is_empty());
        let second = capture_pass(&mut app, ScanConfig { color_texture: false, ..Default::default() }, 8);
        let state = pass_state(&app, second);
        assert_eq!(state, AlignState::Unaligned, "a pass scanned after the object moved needs aligning");
        assert_eq!(dot(&app, second), t.warning, "amber");
        assert_eq!(crate::ui_panels::align_dot_tip(state), "Not aligned yet: Align Pass or Align All places it", "the dot names its reason");
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn discarding_a_frame_drops_the_cached_object_labels_made_before_it() {
        // The labels describe the frames that were there when they were computed; the Object
        // row and "not sure" must not keep showing the old surface's choice.
        let dir = temp_dir("selection-stale-mask");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() });
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..Default::default() }, 12);
        app.stage = Stage::Clean;
        assert!(app.wait_for_proposal(Duration::from_secs(120)));
        assert!(crate::isolation::cached(&app.passes[0].mask).is_some(), "the preview computed the labels");
        let frame = app.passes[0].keyframes.first().expect("a stored keyframe").id;
        app.set_frame_discarded(id, frame, true);
        wait_for_jobs(&mut app, Duration::from_secs(120));
        assert!(crate::isolation::cached(&app.passes[0].mask).is_none(), "labels for the old points are gone");
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_pose_led_pass_lists_keyframes_but_undo_restores_its_fused_frames_too() {
        // A laser pass stores every fused frame and only some are keyframes. The browser lists the
        // keyframes; a discard from a keyframe marks all stored frames, and undo must bring the
        // fused (non-keyframe) ones back as well.
        let dir = temp_dir("pose-led-frame-flags");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() });
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..Default::default() }, 20);
        // Turn every stored frame after the first into a fused-only one, as a pose-led pass does.
        let mut data: Vec<scancraft_slam::KeyframeData> = {
            let t = app.passes[0].tracker.lock().unwrap();
            t.keyframes().iter().map(scancraft_slam::Keyframe::to_data).collect()
        };
        assert!(data.len() >= 2, "the moving simulator stores several frames ({})", data.len());
        let stored = data.len();
        for k in data.iter_mut().skip(1) {
            k.keyframe = false;
        }
        let config = crate::project::tracker_config(&app.passes[0].meta.scan_config, app.passes[0].meta.device.as_ref(), app.passes[0].meta.dense_marker_fusion);
        let rebuilt = scancraft_slam::Tracker::from_keyframes(config, data.into_iter().map(scancraft_slam::Keyframe::from_data).collect());
        app.passes[0].tracker = Arc::new(std::sync::Mutex::new(rebuilt));
        app.take_tracker_state(id);
        assert_eq!(app.passes[0].shown_frames().count(), 1, "the browser lists the keyframe only");
        assert_eq!(app.passes[0].keyframes.len(), stored, "every stored frame is in the app's copy");

        let first = app.passes[0].keyframes.first().expect("the keyframe").id;
        app.discard_frames_from(id, first);
        wait_for_jobs(&mut app, JOB_LIMIT);
        assert!(app.passes[0].tracker.lock().unwrap().keyframes().iter().all(|k| k.discarded), "discard from the keyframe marks every stored frame");
        app.undo();
        wait_for_jobs(&mut app, JOB_LIMIT);
        assert!(
            app.passes[0].tracker.lock().unwrap().keyframes().iter().all(|k| !k.discarded),
            "undo restored the fused frames too, not just the keyframes"
        );
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn collect_shape_text(shape: &egui::Shape, out: &mut Vec<String>) {
        match shape {
            egui::Shape::Text(t) => out.push(t.galley.text().to_string()),
            egui::Shape::Vec(v) => v.iter().for_each(|s| collect_shape_text(s, out)),
            _ => {}
        }
    }

    /// Every painted text with whether it was elided (a one-row layout job that did not fit).
    fn collect_galleys(shape: &egui::Shape, out: &mut Vec<(String, bool, egui::Vec2)>) {
        match shape {
            egui::Shape::Text(t) => out.push((t.galley.text().to_string(), t.galley.elided, t.galley.size())),
            egui::Shape::Vec(v) => v.iter().for_each(|s| collect_galleys(s, out)),
            _ => {}
        }
    }

    #[test]
    fn make_solids_marker_option_wraps_its_whole_label_in_the_side_column() {
        // "Remove marker stickers (27 listed on the surface + found)" was seen cut at its end.
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.passes[0].markers = (0..27).map(|i| PassMarker::tracked([(i % 5) as f32 * 8.0, 0.0, 40.0], false)).collect();
        app.open_tool(Tool::MakeSolid);
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let width = crate::ui_panels::PROPERTIES_WIDTH - 2.0 - 24.0; // the card's inner width
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(width + 80.0, 2400.0));
        let out = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
            ui.set_width(width);
            scancraft_ui::kit::scope(ui, |ui| crate::ui_panels::tool_form_for_test(&mut app, ui, Tool::MakeSolid));
        });
        let mut galleys = Vec::new();
        for clipped in &out.shapes {
            collect_galleys(&clipped.shape, &mut galleys);
        }
        let (text, _, size) = galleys.iter().find(|(t, _, _)| t.starts_with("Remove marker stickers")).unwrap_or_else(|| panic!("the marker option is not drawn: {galleys:?}"));
        assert!(text.ends_with("on the surface + found)"), "all of the label is laid out, not cut: {text:?}");
        let one_line = scancraft_ui::Tokens::get().form_checkbox_height;
        assert!(size.y > one_line, "the label wraps onto further lines in the {width} pt column ({size:?}, one row {one_line})");
    }

    #[test]
    fn make_solids_status_line_wraps_instead_of_being_cut() {
        // A solid of three scans that all moved and turned, plus the worst pair: longer than the
        // one line the bar used to have room for (the user's "status line after Make Solid is
        // cut off").
        let mut app = app();
        let marker = scancraft_mesh::solid::Marker {
            id: "m".into(),
            center: glam::Vec3::ZERO,
            normal: glam::Vec3::Z,
            scan: None,
            source: scancraft_mesh::solid::MarkerSource::List,
            radius_mm: 3.0,
            score: 1.0,
        };
        let correction = |scan: u8| scancraft_mesh::solid::ScanCorrection {
            scan,
            rotation: glam::Mat3::from_rotation_z(0.3f32.to_radians()),
            translation: glam::Vec3::ZERO,
            bias_mm: 0.0,
            pivot: glam::Vec3::ZERO,
            samples: 1_000,
            mean_shift_mm: 0.15,
            rms_before_mm: 0.2,
            rms_after_mm: 0.05,
            observed: 7,
        };
        let mut report = scancraft_mesh::SolidReport {
            wall_median_mm: 3.16,
            holes_filled: 241,
            marker_sites: vec![marker; 7],
            scan_corrections: (1..=3).map(correction).collect(),
            scan_pairs: vec![scancraft_mesh::solid::PairOffset { a: 2, b: 3, samples_before: 900, rms_before_mm: 0.17, samples_after: 900, rms_after_mm: 0.10, ..Default::default() }],
            ..Default::default()
        };
        let analysis = scancraft_mesh::MeshAnalysis { triangle_count: 378_114, is_watertight: true, ..Default::default() };
        let names: Vec<(u8, String)> = (1..=3).map(|scan| (scan, format!("Scan {scan}"))).collect();
        // The real shell solid with Close tunnels off (the default) has genus 10: the tunnel
        // clause is in almost every real message, so it must fit too. Built as the Make Solid job
        // does, with two marked places kept open (12 handles in the solid, 10 not asked for).
        report.topology.components = vec![closed_component_kept(12, 2)];
        report.keep_open_cut_sites = 2;
        app.status = solid_message(&report, &analysis, &names, false) + &kept_open_message(report.keep_open_cut_sites, 2, 0);
        assert!(app.status.contains(" · 10 tunnels or openings · "), "{}", app.status);
        println!("Make Solid status ({} chars): {}", app.status.chars().count(), app.status);
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        // The default window, where the user saw it cut; 1600x1000 must fit too.
        for size in [egui::vec2(1440.0, 900.0), egui::vec2(1600.0, 1000.0)] {
            let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, size);
            let out = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| crate::ui_shell::status_bar(&mut app, ui));
            let mut galleys = Vec::new();
            for clipped in &out.shapes {
                collect_galleys(&clipped.shape, &mut galleys);
            }
            let (text, elided, galley) = galleys.iter().find(|(t, _, _)| t.starts_with("Solid ")).unwrap_or_else(|| panic!("no Make Solid message: {galleys:?}")).clone();
            println!("{size:?}: elided={elided} galley={galley:?}");
            assert!(!elided, "the Make Solid status line is cut at {size:?}: {text:?}");
            assert!(galley.y > scancraft_ui::Tokens::get().font_body * 1.5, "the long message wraps onto further rows: {galley:?}");
        }
    }

    #[test]
    fn the_offsets_section_lists_make_solids_offsets_one_line_each() {
        let mut app = app();
        let line = |label: &str, text: &str, tip: Option<&str>| SolidOffsetLine { label: label.into(), text: text.into(), tip: tip.map(Into::into), problem: tip.is_some() };
        app.solid_offsets = Some(vec![
            line("S2", "correction refused", Some("the correction would move far points by 2.1 mm (limit 1 mm)")),
            line("S3", "moved 0.15 mm along its surface", None),
            line("Worst pair", "S2–S3 0.17 → 0.10 mm RMS", None),
        ]);
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let shown = |app: &mut ScanCraftApp| -> Vec<String> {
            let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(340.0, 3000.0))), ..Default::default() };
            let out = crate::test_frame::run_ui(&ctx, input, |ui| {
                ui.set_width(300.0);
                scancraft_ui::kit::scope(ui, |ui| crate::ui_panels::offsets_card_for_test(app, ui));
            });
            let mut texts = Vec::new();
            for clipped in &out.shapes {
                collect_shape_text(&clipped.shape, &mut texts);
            }
            texts
        };
        let text = shown(&mut app).join(" | ");
        for want in ["OFFSETS", "correction refused", "moved 0.15 mm along its surface", "S2–S3 0.17 → 0.10 mm RMS"] {
            assert!(text.contains(want), "the offsets section lacks {want:?}: {text}");
        }
        app.solid_offsets = None;
        assert!(!shown(&mut app).join(" | ").contains("OFFSETS"), "no summary, no section");
    }

    #[test]
    fn the_align_all_card_shows_each_pass_name_whole_on_a_line_of_its_own() {
        // Passes named alike differ only at the end, which a label column cut off: every row
        // read "plate_screws_bos...". The card is drawn headless at its usual width.
        let mut app = app_for_outcome();
        for p in &mut app.passes {
            p.name = format!("plate_screws_bosses_ribs-pass-{}", p.id);
        }
        app.passes[2].name = "plate_screws_bosses_ribs-pass-2 (2)".into();
        propose(&mut app, ambiguous_outcome());
        let width = 300.0;
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        ctx.enable_accesskit();
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(width + 40.0, 3000.0))), ..Default::default() };
        let out = crate::test_frame::run_ui(&ctx, input, |ui| {
            ui.set_width(width);
            scancraft_ui::kit::scope(ui, |ui| crate::ui_panels::poses_preview_body(&mut app, ui));
        });
        let update = out.platform_output.accesskit_update.expect("AccessKit is on");
        let lines: Vec<(String, f64)> = update.nodes.iter().filter_map(|(_, n)| Some((n.value()?.to_string(), n.bounds()?.width()))).collect();
        for p in &app.passes {
            let line = lines.iter().find(|(text, _)| *text == p.name).unwrap_or_else(|| panic!("no line with the whole name {:?}: {lines:?}", p.name));
            assert!(line.1 >= f64::from(width) - 1.0, "{:?} has the card's full width, not a label column: {}", p.name, line.1);
        }
    }

    #[test]
    fn align_all_that_places_nothing_keeps_its_report_with_nothing_to_accept() {
        let mut app = app_for_outcome();
        let mut o = outcome_with_a_rival();
        for p in &mut o.placements {
            if !p.reference {
                (p.pose, p.measured_pose, p.parent, p.rival) = (None, None, None, None);
            }
        }
        o.edges = vec![alignment::EdgeReport { from: 2, to: 1, kind: alignment::EdgeKind::Rejected("poor fit".into()), quality: None, verdict: None, agreement: None, consistency: scancraft_align::Consistency::NotChecked, reverse_check: None, ambiguity: None }];
        app.show_align_all(o);
        assert!(app.poses_preview.is_some(), "the report with the rejected pairs stays up");
        assert_eq!(app.stage, Stage::Align);
        assert_eq!(app.tone, Tone::Error);
        assert!(app.status.contains("Align Pass") && app.status.contains("Point Pairs"), "says what to try: {}", app.status);
        assert!(app.accept_poses_blocked().is_some_and(|why| why.contains("nothing to accept")));
        // Accept does nothing; Reject closes the report.
        app.accept_poses();
        assert!(app.poses_preview.is_some() && app.history.undo_label().is_none());
        assert!(app.passes.iter().filter(|p| p.id != 1).all(|p| p.meta.alignment == AlignState::Unaligned));
        app.reject_poses();
        assert!(app.poses_preview.is_none());
        // Closing an empty report rejects no proposal and keeps what to try.
        assert!(!app.status.contains("Rejected"), "{}", app.status);
        assert!(app.status.contains("Align Pass") && app.status.contains("Point Pairs"), "{}", app.status);
    }

    #[test]
    fn a_metres_scan_with_a_broken_marker_file_still_says_it_has_no_markers() {
        let dir = temp_dir("metres-broken-mkf");
        let scan = write_scan(&dir);
        std::fs::write(dir.join(scancraft_io::revo::MARKER_FRAMEWORK_FILE), b"not a marker file").unwrap();
        let mut app = app();
        app.import_scan(scan);
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 1, "{}", app.status);
        let toast = app.current_toast().unwrap_or_default().to_string();
        assert!(toast.contains("metres") && toast.contains("without markers"), "{toast}");
        assert!(app.toast_action.is_some());
        app.run_toast_action();
        assert!(app.status.contains("by 1000") && app.status.contains("without markers"), "{}", app.status);
        assert_eq!(app.tone, Tone::Warning);
        // Another toast drops the note: it belongs to that choice only.
        app.show_choice_toast("again", ToastAction::MetresToMm(app.passes[0].id));
        app.run_toast_action();
        assert!(!app.status.contains("without markers"), "{}", app.status);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_revo_scan_keeps_its_markers_through_saving_tabs_undo_and_adding() {
        let dir = temp_dir("revo-markers");
        let folder = dir.join("Shell inside");
        std::fs::create_dir_all(&folder).unwrap();
        let scan = folder.join("raw_preview.ply");
        scancraft_io::save_ply_binary(&PointCloud::from_points(table_and_block()), &scan).unwrap();
        let mkf = folder.join(scancraft_io::revo::MARKER_FRAMEWORK_FILE);
        std::fs::write(&mkf, crate::imports::mkf_bytes(&[([5.0, 0.0, 40.0], [0.0, 0.0, 1.0], 3.05), ([60.0, 60.0, 0.0], [0.0, 0.0, 1.0], 3.0)])).unwrap();
        let mut app = app();
        app.import_scan(scan.clone());
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 1, "{}", app.status);
        assert_eq!(app.passes[0].markers.len(), 2);
        assert!(app.status.contains("2 markers from marker_framework.mkf"), "{}", app.status);
        assert_eq!(app.tone, Tone::Success);
        // Saved and opened again.
        let project = dir.join("project");
        app.save_project(project.clone());
        finish_job(&mut app);
        release(&mut app);
        let mut reopened = self::app();
        reopened.open_project(project);
        finish_job(&mut reopened);
        assert_eq!(reopened.passes[0].markers.len(), 2, "{}", reopened.status);
        assert_eq!(reopened.passes[0].markers[0].radius_mm, Some(3.05));
        // Another tab has its own passes; switching back finds the markers.
        app.project.name = "Revo".into();
        app.new_tab();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.next_pass_id = 2;
        app.switch_tab(0);
        assert_eq!(app.passes[0].markers.len(), 2);
        app.switch_tab(1);
        assert!(app.passes[0].markers.is_empty());
        // Added to the other tab, the pass gets a new id and keeps its markers.
        app.add_tab_passes(0);
        finish_job(&mut app);
        assert_eq!(app.passes.iter().map(|p| (p.id, p.markers.len())).collect::<Vec<_>>(), vec![(1, 0), (2, 2)]);
        // Deleted, the markers go with the pass; Undo brings both back.
        app.delete_pass(2);
        assert!(app.passes.iter().all(|p| p.markers.is_empty()));
        app.undo();
        assert_eq!(app.passes.iter().find(|p| p.id == 2).map(|p| p.markers.len()), Some(2));
        // A broken marker file does not stop the import, and says so.
        std::fs::write(&mkf, b"not a marker file").unwrap();
        app.import_scan(scan);
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 3, "{}", app.status);
        assert!(app.passes[2].markers.is_empty());
        assert_eq!(app.tone, Tone::Warning, "{}", app.status);
        assert!(app.status.contains("could not be read"), "{}", app.status);
        assert!(app.current_toast().is_some_and(|t| t.contains("without markers")));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The `S1`, `S2`, `S3` scans of `SCANCRAFT_ALIGN_DATA` (the list of
    /// `crates/scancraft-align/tests/real_data.rs`: `key = path` lines, or a folder with
    /// `S1.ply` ...). Revo's `marker_framework.mkf` beside each scan comes in through the import.
    /// The scans are the published test set `revo-shell-v1` (`testdata/README.md`), fetched with
    /// `tools/testdata/fetch.sh`; its `list.txt` is the list to name.
    fn revo_scans(root: &std::path::Path) -> Vec<std::path::PathBuf> {
        let keys = ["S1", "S2", "S3"];
        if root.is_dir() {
            return keys.iter().map(|k| root.join(format!("{k}.ply"))).collect();
        }
        let text = std::fs::read_to_string(root).expect("read SCANCRAFT_ALIGN_DATA");
        let base = root.parent().unwrap_or(std::path::Path::new("."));
        let lines: HashMap<&str, &str> = text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')).filter_map(|l| l.split_once('=')).map(|(k, v)| (k.trim(), v.trim())).collect();
        keys.iter().map(|k| base.join(lines.get(k).unwrap_or_else(|| panic!("no {k} in SCANCRAFT_ALIGN_DATA")))).collect()
    }

    /// Runs the app's jobs until none is busy.
    fn wait_for_jobs(app: &mut ScanCraftApp, limit: Duration) {
        let t0 = Instant::now();
        while app.busy.is_some() && t0.elapsed() < limit {
            app.poll_jobs();
            std::thread::sleep(Duration::from_millis(20));
        }
        assert!(app.busy.is_none(), "the job did not finish in {limit:?}: {}", app.status);
    }

    #[cfg(windows)]
    fn peak_working_set_mb() -> Option<f64> {
        #[repr(C)]
        struct Pmc {
            cb: u32,
            page_fault_count: u32,
            peak_working_set: usize,
            working_set: usize,
            quota_peak_paged: usize,
            quota_paged: usize,
            quota_peak_nonpaged: usize,
            quota_nonpaged: usize,
            pagefile: usize,
            peak_pagefile: usize,
        }
        extern "system" {
            fn GetCurrentProcess() -> isize;
            fn K32GetProcessMemoryInfo(process: isize, pmc: *mut Pmc, cb: u32) -> i32;
        }
        // SAFETY: a plain-data struct filled by the OS for the current process.
        let mut p: Pmc = unsafe { std::mem::zeroed() };
        p.cb = std::mem::size_of::<Pmc>() as u32;
        let ok = unsafe { K32GetProcessMemoryInfo(GetCurrentProcess(), &mut p, p.cb) };
        (ok != 0).then(|| p.peak_working_set as f64 / 1048576.0)
    }
    #[cfg(not(windows))]
    fn peak_working_set_mb() -> Option<f64> {
        None
    }

    /// Revo's markers of two placed passes, compared under their poses: mutual nearest within
    /// 3 mm facing the same way (as `real_data.rs`), the RMS of the pairs, and the pose of `a`
    /// against the best fit of the pairs (degrees, and RMS over `a`'s points in mm).
    fn marker_check(a: &ScanPass, b: &ScanPass) -> serde_json::Value {
        let world = |p: &ScanPass| -> Vec<(Vec3, Vec3)> {
            let m = p.meta.transform.to_mat4();
            p.markers.iter().filter_map(|k| k.normal.map(|n| (m.transform_point3(k.centre), (p.meta.transform.rotation * n).normalize()))).collect()
        };
        let (wa, wb) = (world(a), world(b));
        let nearest = |q: &(Vec3, Vec3), set: &[(Vec3, Vec3)]| set.iter().enumerate().filter(|(_, s)| s.1.dot(q.1) > 0.866).min_by(|x, y| x.1 .0.distance(q.0).total_cmp(&y.1 .0.distance(q.0))).map(|(i, s)| (i, s.0.distance(q.0)));
        let mut pairs = Vec::new();
        for (i, qa) in wa.iter().enumerate() {
            if let Some((j, d)) = nearest(qa, &wb) {
                if d < 3.0 && nearest(&wb[j], &wa).map(|r| r.0) == Some(i) {
                    pairs.push((i, j, d));
                }
            }
        }
        let rms = (pairs.iter().map(|p| p.2 * p.2).sum::<f32>() / pairs.len().max(1) as f32).sqrt();
        let mut out = serde_json::json!({"from": a.name, "to": b.name, "markers": [wa.len(), wb.len()], "matched": pairs.len(), "rms_mm": rms});
        if pairs.len() >= 4 {
            // project <- a as the markers place it: fit a's own (pass frame) markers onto b's placed ones.
            let own: Vec<Vec3> = a.markers.iter().filter(|k| k.normal.is_some()).map(|k| k.centre).collect();
            if let Some(fit) = scancraft_align::horn::horn(&pairs.iter().map(|p| (own[p.0], wb[p.1].0)).collect::<Vec<_>>()) {
                let pose = a.meta.transform;
                let deg = (pose.rotation * fit.rotation.inverse()).angle_between(glam::Quat::IDENTITY).to_degrees();
                let (pm, fm) = (pose.to_mat4(), fit.to_mat4());
                let pts: Vec<Vec3> = a.source().surfels().map(|s| s.iter().step_by(50).map(|s| s.0).collect()).unwrap_or_default();
                let mm = (pts.iter().map(|p| pm.transform_point3(*p).distance_squared(fm.transform_point3(*p))).sum::<f32>() / pts.len().max(1) as f32).sqrt();
                let fit_rms = (pairs.iter().map(|p| fm.transform_point3(own[p.0]).distance_squared(wb[p.1].0)).sum::<f32>() / pairs.len() as f32).sqrt();
                out["fit_rms_mm"] = serde_json::json!(fit_rms);
                out["pose_vs_fit_deg"] = serde_json::json!(deg);
                out["pose_vs_fit_mm"] = serde_json::json!(mm);
            }
        }
        out
    }

    /// Make Solid of the three Revo Scan scans of the thin shell part, end to end through the app
    /// (Import Scan with Revo's markers, Align All, Accept, Make Solid with the default settings,
    /// Save, Open). Writes `solid.ply`, `solid_report.json` (the solid's own report), `app_report.json`
    /// and the project folder `project/` to `SCANCRAFT_SOLID_OUT`. The scans are the published test
    /// set `revo-shell-v1` (`testdata/README.md`); `tools/testdata/fetch.sh` fetches it and prints
    /// the `SCANCRAFT_ALIGN_DATA` line. Release build, one test:
    ///
    /// ```text
    /// tools/testdata/fetch.sh revo-shell-v1
    /// SCANCRAFT_ALIGN_DATA=<list> SCANCRAFT_SOLID_OUT=<folder> cargo test -p scancraft --release make_solid_of_the_revo_scans -- --ignored --nocapture
    /// ```
    #[test]
    #[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA) and an output folder (SCANCRAFT_SOLID_OUT)"]
    fn make_solid_of_the_revo_scans_end_to_end() {
        let (Some(data), Some(out)) = (std::env::var_os("SCANCRAFT_ALIGN_DATA"), std::env::var_os("SCANCRAFT_SOLID_OUT")) else {
            eprintln!("SCANCRAFT_ALIGN_DATA or SCANCRAFT_SOLID_OUT is not set; skipping");
            return;
        };
        let out = std::path::PathBuf::from(out);
        std::fs::create_dir_all(&out).unwrap();
        let t_all = Instant::now();
        let mut app = app();

        // Import Scan, as the button does: Revo's marker_framework.mkf beside each file comes along.
        let mut imports = Vec::new();
        for path in revo_scans(std::path::Path::new(&data)) {
            let t = Instant::now();
            app.import_scan(path);
            wait_for_jobs(&mut app, Duration::from_secs(300));
            let p = app.passes.last().expect("imported");
            eprintln!("import: {}", app.status);
            assert_ne!(app.tone, Tone::Error, "{}", app.status);
            assert!(!p.markers.is_empty(), "no markers read for {}: {}", p.name, app.status);
            imports.push(serde_json::json!({"pass": p.id, "name": p.name, "points": p.layer.len(), "markers": p.markers.len(), "status": app.status, "seconds": t.elapsed().as_secs_f32()}));
        }
        assert_eq!(app.passes.len(), 3);

        // Align All, then Accept.
        let t = Instant::now();
        assert_eq!(app.align_all_blocked(), None);
        app.align_all();
        wait_for_jobs(&mut app, Duration::from_secs(1200));
        let align_status = app.status.clone();
        eprintln!("align all: {align_status}");
        let Some(PosesPreview { proposal: Proposal::AlignAll(outcome), .. }) = &app.poses_preview else { panic!("Align All proposed nothing: {align_status}") };
        let outcome = (**outcome).clone();
        let placements: Vec<serde_json::Value> = outcome
            .placements
            .iter()
            .map(|p| {
                let q = p.quality;
                serde_json::json!({
                    "pass": p.id, "name": app.pass_name(p.id), "reference": p.reference, "placed": p.pose.is_some(), "parent": p.parent,
                    "rotation_deg": p.pose.map(|t| t.rotation.angle_between(glam::Quat::IDENTITY).to_degrees()),
                    "translation_mm": p.pose.map(|t| t.translation.to_array()),
                    "verdict": q.map(|q| format!("{:?}", q.verdict())),
                    "overlap": q.map(|q| q.overlap), "rmse_mm": q.map(|q| q.rmse_mm), "visibility_conflict": q.map(|q| q.visibility_conflict),
                    "wall_offset_mm": q.and_then(|q| q.shell).map(|s| s.offset_mm), "piercing": q.and_then(|q| q.shell).map(|s| s.piercing),
                })
            })
            .collect();
        let edges: Vec<String> = outcome.edges.iter().map(|e| format!("{} -> {}: {:?}, {:?}, {:?}", app.pass_name(e.from), app.pass_name(e.to), e.kind, e.verdict, e.quality.map(|q| (q.overlap, q.rmse_mm)))).collect();
        app.accept_poses();
        let align_s = t.elapsed().as_secs_f32();
        assert!(app.passes.iter().all(|p| p.meta.alignment.is_placed()), "not every pass was placed: {align_status}");
        let mut markers = Vec::new();
        for i in 0..app.passes.len() {
            for j in i + 1..app.passes.len() {
                markers.push(marker_check(&app.passes[j], &app.passes[i]));
            }
        }
        let peak_after_align = peak_working_set_mb();

        // Places the user marked to keep open in the Make Solid card, e.g.
        // `SCANCRAFT_KEEP_OPEN=39.5,29.7,521.4[,radius];...` (project frame): the sheet normal
        // and (without a radius) the free radius of the scanned gap round each are taken as the
        // card's click does.
        let mut keep = Vec::new();
        if let Ok(spec) = std::env::var("SCANCRAFT_KEEP_OPEN") {
            app.start_solid_picking();
            let cloud = app.solid_picking.as_ref().map(|p| (*p.points).clone()).unwrap_or_default();
            for e in spec.split(';').filter(|s| !s.trim().is_empty()) {
                let v: Vec<f32> = e.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                if v.len() < 3 {
                    continue;
                }
                let c = Vec3::new(v[0], v[1], v[2]);
                match scancraft_mesh::solid::keep_open_site(&cloud, c, v.get(3).copied().unwrap_or(0.0)) {
                    Some(site) => {
                        eprintln!("keep open: centre {:?} normal {:?} radius {:.2} mm", site.centre, site.normal, site.radius_mm);
                        app.solid_keep.push(crate::model::SolidKeepSite { centre: site.centre.to_array(), normal: site.normal.to_array(), radius_mm: site.radius_mm });
                        keep.push(site);
                    }
                    None => eprintln!("keep open: no points within 6 mm of {c:?}"),
                }
            }
        }
        // Make Solid with the default settings: the tool's own job, run here so its report is kept.
        let job = SolidJob::from_settings(&app.settings, keep);
        let input = app.solid_input();
        let (anchor_scan, solid_names) = input.passes_info();
        let t = Instant::now();
        let solid = make_solid(input, job.clone()).expect("Make Solid");
        let solid_s = t.elapsed().as_secs_f32();
        let peak_after_solid = peak_working_set_mb();
        let analysis = Mesher::analyze(&solid.mesh);
        let r = &solid.report;
        let solid_offsets = solid_offset_lines(r, &solid_names);
        let solid_text = solid_message(r, &analysis, &solid_names, job.config.surgery.is_some());
        eprintln!(
            "solid offsets: anchor {:?} (pass {:?}), report anchor {:?}: {}",
            anchor_scan,
            anchor_scan.and_then(|s| solid_names.iter().find(|(id, _)| *id == s).map(|(_, n)| n.clone())),
            r.anchor_scan,
            solid_offsets.iter().map(SolidOffsetLine::sentence).collect::<Vec<_>>().join(" · ")
        );
        assert_eq!(r.anchor_scan, anchor_scan, "Make Solid fitted the scans towards the reference pass");
        assert_eq!(r.anchor_scan, Some(1), "the first imported pass (Scan 1) is the reference");
        // The panel's count (now that the passes are isolated) is what Make Solid used.
        assert_eq!(app.solid_marker_count(), (r.markers_listed, true), "the Make Solid panel's marker count");
        scancraft_io::save_mesh_ply_binary(&solid.mesh, out.join("solid.ply")).unwrap();
        std::fs::write(out.join("solid_report.json"), r.to_json()).unwrap();
        let faired: Vec<&str> = r.marker_outcomes.iter().filter(|o| o.fair.as_ref().is_some_and(|f| f.status == "faired")).map(|o| o.id.as_str()).collect();
        let not_faired: Vec<String> = r.marker_outcomes.iter().filter(|o| !o.fair.as_ref().is_some_and(|f| f.status == "faired")).map(|o| format!("{} ({:.1}, {:.1}, {:.1}): {} / {}", o.id, o.center.x, o.center.y, o.center.z, o.fill, o.fair.as_ref().map_or("no fairing", |f| f.status.as_str()))).collect();
        let t = &r.topology;
        let summary = serde_json::json!({
            "watertight": t.watertight, "manifold": t.manifold, "components": t.components.len(), "genus": t.genus_total(),
            "triangles": t.triangles, "volume_mm3": t.total_volume_mm3, "area_mm2": t.total_area_mm2,
            "wall_median_mm": r.wall_median_mm, "measured_fraction": r.origin_fractions()[0],
            "markers_listed": r.markers_listed, "markers_detected": r.markers_detected.len(), "marker_sites": r.marker_sites.len(),
            "sites_faired": r.sites_faired, "faired": faired, "not_faired": not_faired, "holes_filled": r.holes_filled,
            "anchor_scan": r.anchor_scan, "scan_corrections": r.scan_corrections.iter().map(|c| (c.scan, c.mean_shift_mm)).collect::<Vec<_>>(),
            "solid_message": solid_text.clone(), "solid_offsets": solid_offsets.iter().map(SolidOffsetLine::sentence).collect::<Vec<_>>(),
            "solid_seconds": solid_s, "solid_stage_seconds": r.total_seconds(),
        });
        eprintln!("solid: {summary:#}");

        // Merge, then Reconstruct with the default settings (scan artefacts suppressed, the listed
        // markers removed): `reconstruct.ply`, in the same frame as the solid.
        let t_rec = Instant::now();
        app.merge_passes();
        wait_for_jobs(&mut app, Duration::from_secs(600));
        let merge_status = app.status.clone();
        assert!(app.merged.is_some(), "{merge_status}");
        app.run_tool(Tool::Reconstruct);
        wait_for_jobs(&mut app, Duration::from_secs(600));
        let reconstruct_status = app.status.clone();
        eprintln!("merge: {merge_status}\nreconstruct: {reconstruct_status}");
        let reconstruct_s = t_rec.elapsed().as_secs_f32();
        let reconstruct_tris = {
            let m = app.mesh.as_ref().expect("Reconstruct made no mesh");
            scancraft_io::save_mesh_ply_binary(&m.mesh, out.join("reconstruct.ply")).unwrap();
            m.mesh.triangles.len()
        };
        let peak_after_reconstruct = peak_working_set_mb();
        // What Reconstruct's preparation did at each listed marker (the same call as the tool's).
        let reconstruct_markers: Vec<String> = {
            let markers = project_ops::listed_markers(app.solid_input()).unwrap();
            let cfg = scancraft_mesh::PrepareConfig::default();
            let (prepared, rep) = scancraft_mesh::prepare_points(&app.working_cloud(), &markers, &cfg);
            scancraft_io::save_ply_binary(&prepared, out.join("reconstruct_input.ply")).unwrap();
            rep.marker_sites.iter().zip(&rep.marker_outcomes).map(|(m, o)| format!("{} r {:.1}: {} (cut {}, fill {})", o.id, m.radius_mm, o.fill, o.cut_points, o.fill_points)).collect()
        };

        // Into the app as the tool's result, then saved and opened again.
        let message = solid_text.clone();
        let offsets = (!solid_offsets.is_empty()).then(|| solid_offsets.clone());
        let triangles = solid.mesh.triangles.len();
        let mesh = solid.mesh;
        app.spawn_undoable("Making the solid", "Make Solid", move || JobResult::Mesh { mesh, analysis, message, offsets });
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert!(app.mesh.is_some(), "{}", app.status);
        let project_dir = out.join("project");
        let _ = std::fs::remove_dir_all(&project_dir);
        app.save_project(project_dir.clone());
        wait_for_jobs(&mut app, Duration::from_secs(600));
        release(&mut app);
        let mut reopened = self::app();
        reopened.open_project(project_dir);
        wait_for_jobs(&mut reopened, Duration::from_secs(600));
        let reopen: Vec<serde_json::Value> = app
            .passes
            .iter()
            .map(|p| {
                let q = reopened.passes.iter().find(|q| q.id == p.id);
                // (Opening normalises the normals again: equal to a few ulp, not bit for bit.)
                let same = |a: &PassMarker, b: &PassMarker| {
                    a.centre.distance(b.centre) < 1e-4
                        && match (a.normal, b.normal) {
                            (Some(x), Some(y)) => x.dot(y) > 1.0 - 1e-6,
                            (x, y) => x == y,
                        }
                        && match (a.radius_mm, b.radius_mm) {
                            (Some(x), Some(y)) => (x - y).abs() < 1e-5,
                            (x, y) => x == y,
                        }
                };
                let same = q.is_some_and(|q| q.markers.len() == p.markers.len() && q.markers.iter().zip(&p.markers).all(|(a, b)| same(a, b)));
                serde_json::json!({"pass": p.id, "markers": p.markers.len(), "reopened": q.map(|q| q.markers.len()), "same": same, "pose_same": q.is_some_and(|q| q.meta.transform == p.meta.transform)})
            })
            .collect();
        let reopened_mesh = reopened.mesh.as_ref().map(|m| m.mesh.triangles.len());

        let report = serde_json::json!({
            "imports": imports, "align": {"status": align_status, "seconds": align_s, "refine": format!("{:?}", outcome.refine), "placements": placements, "edges": edges},
            "markers_under_poses": markers, "solid": summary, "settings": format!("{job:?}"),
            "reconstruct": {"merge": merge_status, "status": reconstruct_status, "triangles": reconstruct_tris, "seconds": reconstruct_s, "markers": reconstruct_markers},
            "reopened": {"passes": reopen, "mesh_triangles": reopened_mesh, "saved_triangles": triangles},
            "peak_working_set_mb": {"after_align": peak_after_align, "after_solid": peak_after_solid, "after_reconstruct": peak_after_reconstruct},
            "total_seconds": t_all.elapsed().as_secs_f32(),
        });
        std::fs::write(out.join("app_report.json"), serde_json::to_string_pretty(&report).unwrap()).unwrap();
        eprintln!("{}", serde_json::to_string_pretty(&report).unwrap());

        assert!(t.watertight, "the solid is not watertight");
        assert!(reopen.iter().all(|p| p["same"] == true && p["pose_same"] == true), "the marker maps or poses did not come back: {reopen:?}");
        assert_eq!(reopened_mesh, Some(triangles));
    }

    #[test]
    fn save_all_on_quit_asks_where_to_save_a_never_saved_project_then_closes() {
        use crate::file_picker::{FilePicker, PickPurpose};
        let mut app = app();
        let (d1, d2) = (temp_dir("saveall-1"), temp_dir("saveall-2"));
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.project.path = Some(d1.clone());
        app.new_tab();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        // Never saved: Save All asks where to put it instead of stopping.
        assert_eq!(app.dirty_without_folder().len(), 1);
        app.save_all_then_quit();
        for _ in 0..4 {
            finish_job(&mut app);
            app.poll_jobs();
        }
        assert!(scancraft_io::project::is_project(&d1), "the project with a folder is saved first");
        assert!(app.awaiting_save_as && app.busy.is_none(), "the never-saved project asks where to save");
        assert!(!app.close_window, "nothing quits before it is saved");
        // The Save As… file dialog is answered here (a dialog would open from the frame loop).
        let bundle = d2.join("Untitled project.scancraftz");
        app.picker = FilePicker::answered(PickPurpose::SaveProjectAs, vec![bundle.clone()]);
        app.poll_picker();
        for _ in 0..4 {
            finish_job(&mut app);
            app.poll_jobs();
        }
        assert_eq!(app.project.path.as_deref(), Some(bundle.as_path()), "{}", app.status);
        assert!(!app.any_dirty());
        assert!(app.close_window && app.quit_confirmed, "the window closes once all are saved");
        let _ = std::fs::remove_dir_all(&d1);
        let _ = std::fs::remove_dir_all(&d2);
    }

    #[test]
    fn save_as_for_a_never_saved_project_carries_on_with_the_close() {
        use crate::file_picker::{FilePicker, PickPurpose};
        let dir = temp_dir("saveas-close");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        assert!(app.project.path.is_none() && app.dirty());
        app.close_prompt = Some(ClosePrompt::Tab);
        // The close question's Save As…: nothing is saved yet, and the close waits.
        app.save_then_close();
        assert!(app.awaiting_save_as && app.pending_close && app.busy.is_none());
        let bundle = dir.join("Part.scancraftz");
        app.picker = FilePicker::answered(PickPurpose::SaveProjectAs, vec![bundle.clone()]);
        app.poll_picker();
        finish_job(&mut app);
        app.poll_jobs();
        // The project was saved there and the tab closed into an empty one.
        assert!(scancraft_io::project::is_project(&bundle) || bundle.is_file(), "{}", app.status);
        assert!(app.passes.is_empty(), "the saved tab was closed");
        assert!(app.project.path.is_none(), "a fresh project took its place");
        assert!(!app.awaiting_save_as && !app.pending_close);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_cancelled_save_as_on_close_keeps_the_tab() {
        use crate::file_picker::{FilePicker, PickPurpose};
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.close_prompt = Some(ClosePrompt::Tab);
        app.save_then_close();
        assert!(app.awaiting_save_as && app.pending_close);
        // The dialog is closed without a name: nothing is saved and the tab stays open.
        app.picker = FilePicker::answered(PickPurpose::SaveProjectAs, Vec::new());
        app.poll_picker();
        assert!(app.passes.len() == 1 && app.dirty(), "the tab is still there, unsaved");
        assert!(!app.awaiting_save_as && !app.pending_close);
        assert!(app.status.contains("Not saved"), "{}", app.status);
    }

    #[test]
    fn a_save_as_answer_while_another_job_runs_is_reported() {
        use crate::file_picker::{FilePicker, PickPurpose};
        // The file dialog has no parent window: a job (Clean, Align, …) may start while it is
        // open. The save cannot run beside it; the close does not happen and that is said.
        let dir = temp_dir("saveas-busy");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.close_prompt = Some(ClosePrompt::Tab);
        app.save_then_close();
        assert!(app.awaiting_save_as && app.pending_close);
        app.busy = Some("Cleaning".into());
        let bundle = dir.join("Part.scancraftz");
        app.picker = FilePicker::answered(PickPurpose::SaveProjectAs, vec![bundle.clone()]);
        app.poll_picker();
        assert!(!bundle.exists(), "nothing was written beside the running job");
        assert!(app.passes.len() == 1 && app.dirty(), "the tab stays, unsaved");
        assert!(!app.awaiting_save_as && !app.pending_close);
        assert!(app.status.contains("Another operation is running") && app.status.contains("not saved"), "{}", app.status);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_save_as_answer_to_a_question_that_is_gone_is_ignored() {
        use crate::file_picker::{FilePicker, PickPurpose};
        // The close was cancelled (or another tab shown) while the dialog was open: its answer
        // is not a Save As for the project now shown.
        let dir = temp_dir("saveas-stale");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let before = app.settings.project_path.clone();
        let bundle = dir.join("Part.scancraftz");
        app.picker = FilePicker::answered(PickPurpose::SaveProjectAs, vec![bundle.clone()]);
        app.poll_picker();
        assert!(!bundle.exists(), "nothing is saved");
        assert!(app.project.path.is_none());
        assert_eq!(app.settings.project_path, before, "the stale answer does not even become the proposed place");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn make_reference_and_deleting_the_reference_keep_an_orientation() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let second = scancraft_align::rigid(glam::Quat::from_rotation_z(0.2), glam::Vec3::new(5.0, 0.0, 0.0));
        add_fixed_pass(&mut app, 2, table_and_block(), second);
        // Orient the project (as Auto Orient / Datums do): every placed pass moves.
        let turn = scancraft_align::rigid(glam::Quat::from_rotation_x(0.7), glam::Vec3::new(0.0, 0.0, 12.0));
        app.move_project_frame(turn, "Auto Orient");
        let oriented: Vec<Transform> = app.passes.iter().map(|p| p.meta.transform).collect();
        let points: Vec<[f32; 3]> = app.passes.iter().map(|p| p.layer.cloud.points[7].position).collect();
        // Make the other pass the reference: nothing moves, only the label changes.
        app.set_reference(2);
        assert_eq!(app.passes[1].meta.alignment, AlignState::Reference);
        assert!(matches!(app.passes[0].meta.alignment, AlignState::Aligned { .. }));
        assert_eq!(app.passes.iter().map(|p| p.meta.transform).collect::<Vec<_>>(), oriented, "Make Reference moved the passes");
        assert_eq!(app.passes.iter().map(|p| p.layer.cloud.points[7].position).collect::<Vec<_>>(), points);
        // Deleting the reference hands the role on, again without moving anything.
        app.delete_pass(2);
        assert_eq!(app.passes[0].meta.alignment, AlignState::Reference);
        assert_eq!(app.passes[0].meta.transform, oriented[0]);
    }

    // ------------------------------------------------------------------ Plane Cut

    /// A z = 0 table (2 mm grid, normals up) with an 80 x 60 x 2 mm plate lying on it (0.5 mm
    /// grid), a 30 x 30 x 20 mm marker block `gap` mm beside the plate's +x edge and a can (R 25,
    /// 60 mm high) at the other end. The table is not scanned under the three.
    fn plate_with_clutter(gap: f32) -> Vec<Point3D> {
        let mut points = Vec::new();
        let mut add = |p: Vec3, n: Vec3| points.push(Point3D::new(p.to_array()).with_normal(n.to_array()));
        let block = (40.0 + gap, 40.0 + gap + 30.0, -15.0f32, 15.0f32);
        let can = Vec3::new(-90.0, 30.0, 0.0);
        let under = |x: f32, y: f32| {
            (x.abs() <= 40.0 && y.abs() <= 30.0) || ((block.0..=block.1).contains(&x) && (block.2..=block.3).contains(&y)) || Vec2::new(x - can.x, y - can.y).length() <= 25.0
        };
        for i in 0..=150 {
            for j in 0..=120 {
                let (x, y) = (-150.0 + 2.0 * i as f32, -120.0 + 2.0 * j as f32);
                if !under(x, y) {
                    add(Vec3::new(x, y, 0.0), Vec3::Z);
                }
            }
        }
        // The plate: top, and its edges (1 mm rows).
        for i in 0..=160 {
            for j in 0..=120 {
                add(Vec3::new(-40.0 + 0.5 * i as f32, -30.0 + 0.5 * j as f32, 2.0), Vec3::Z);
            }
        }
        for k in 0..=4 {
            let z = 0.5 * k as f32;
            for i in 0..=160 {
                let x = -40.0 + 0.5 * i as f32;
                add(Vec3::new(x, -30.0, z), -Vec3::Y);
                add(Vec3::new(x, 30.0, z), Vec3::Y);
            }
            for j in 0..=120 {
                let y = -30.0 + 0.5 * j as f32;
                add(Vec3::new(-40.0, y, z), -Vec3::X);
                add(Vec3::new(40.0, y, z), Vec3::X);
            }
        }
        // The marker block (1 mm grid).
        for a in 0..=30 {
            for b in 0..=30 {
                add(Vec3::new(block.0 + a as f32, block.2 + b as f32, 20.0), Vec3::Z);
            }
            for c in 0..=20 {
                let (s, z) = (a as f32, c as f32);
                add(Vec3::new(block.0 + s, block.2, z), -Vec3::Y);
                add(Vec3::new(block.0 + s, block.3, z), Vec3::Y);
                add(Vec3::new(block.0, block.2 + s, z), -Vec3::X);
                add(Vec3::new(block.1, block.2 + s, z), Vec3::X);
            }
        }
        // The can (1 mm steps round and up), and its lid.
        for k in 0..157 {
            let a = k as f32 / 157.0 * std::f32::consts::TAU;
            let n = Vec3::new(a.cos(), a.sin(), 0.0);
            for z in 0..=60 {
                add(can + n * 25.0 + Vec3::Z * z as f32, n);
            }
        }
        for i in -25..=25 {
            for j in -25..=25 {
                if ((i * i + j * j) as f32) < 625.0 {
                    add(can + Vec3::new(i as f32, j as f32, 60.0), Vec3::Z);
                }
            }
        }
        points
    }

    fn on_plate(p: &Point3D) -> bool {
        p.position[0].abs() <= 40.01 && p.position[1].abs() <= 30.01 && p.position[2] <= 2.01
    }

    /// A 1 mm grid on the quad `o + s * a + t * b` (s, t in 0..=1), normals `a x b`.
    fn push_quad(points: &mut Vec<Point3D>, o: Vec3, a: Vec3, b: Vec3, skip: impl Fn(Vec3) -> bool) {
        let n = a.cross(b).normalize();
        let (na, nb) = ((a.length() / 1.0) as usize, (b.length() / 1.0) as usize);
        for i in 0..=na {
            for j in 0..=nb {
                let p = o + a * (i as f32 / na as f32) + b * (j as f32 / nb as f32);
                if !skip(p) {
                    points.push(Point3D::new(p.to_array()).with_normal(n.to_array()));
                }
            }
        }
    }

    /// The review's table-less object: a 90 x 60 flat top at z = 60, a body widening to 110 x 80
    /// at z = 0 (four slanted sides, no bottom), and a 30 x 30 x 40 bump on the top.
    fn tapered_table_less_object() -> Vec<Point3D> {
        let mut points = Vec::new();
        let bump_foot = |p: Vec3| p.x.abs() <= 15.0 && p.y.abs() <= 15.0;
        push_quad(&mut points, Vec3::new(-45.0, -30.0, 60.0), Vec3::X * 90.0, Vec3::Y * 60.0, bump_foot);
        for (o, a, b) in [
            (Vec3::new(55.0, -40.0, 0.0), Vec3::Y * 80.0, Vec3::new(-10.0, 10.0, 60.0)),
            (Vec3::new(-55.0, 40.0, 0.0), -Vec3::Y * 80.0, Vec3::new(10.0, -10.0, 60.0)),
            (Vec3::new(55.0, 40.0, 0.0), -Vec3::X * 110.0, Vec3::new(-10.0, -10.0, 60.0)),
            (Vec3::new(-55.0, -40.0, 0.0), Vec3::X * 110.0, Vec3::new(10.0, 10.0, 60.0)),
        ] {
            push_quad(&mut points, o, a, b, |_| false);
        }
        push_quad(&mut points, Vec3::new(-15.0, -15.0, 100.0), Vec3::X * 30.0, Vec3::Y * 30.0, |_| false);
        for (o, a) in [
            (Vec3::new(15.0, -15.0, 60.0), Vec3::Y * 30.0),
            (Vec3::new(-15.0, 15.0, 60.0), -Vec3::Y * 30.0),
            (Vec3::new(15.0, 15.0, 60.0), -Vec3::X * 30.0),
            (Vec3::new(-15.0, -15.0, 60.0), Vec3::X * 30.0),
        ] {
            push_quad(&mut points, o, a, Vec3::Z * 40.0, |_| false);
        }
        points
    }

    /// A turntable (R 100, top at z = 30) on a desk with only a 15 mm ring of desk in view (front
    /// half), and a R 25, 10 mm high cylinder on it: `find_table`'s beside rule refuses this small
    /// desk ring (`clean-step.md` §3.5).
    fn turntable_with_small_desk_ring() -> Vec<Point3D> {
        let mut points = Vec::new();
        let mut add = |p: Vec3, n: Vec3| points.push(Point3D::new(p.to_array()).with_normal(n.to_array()));
        for i in -115..=115 {
            for j in -115..=115 {
                let (x, y) = (i as f32, j as f32);
                let r = (x * x + y * y).sqrt();
                if (100.0..=115.0).contains(&r) && y < 0.0 {
                    add(Vec3::new(x, y, 0.0), Vec3::Z);
                }
            }
        }
        for k in 0..628 {
            let a = k as f32 / 628.0 * std::f32::consts::TAU;
            let n = Vec3::new(a.cos(), a.sin(), 0.0);
            if n.y >= 0.0 {
                continue;
            }
            for z in 0..=30 {
                add(n * 100.0 + Vec3::Z * z as f32, n);
            }
        }
        for i in -100..=100 {
            for j in -100..=100 {
                let (x, y) = (i as f32, j as f32);
                let r = (x * x + y * y).sqrt();
                if r <= 100.0 && r >= 25.0 {
                    add(Vec3::new(x, y, 30.0), Vec3::Z);
                }
            }
        }
        for k in 0..157 {
            let a = k as f32 / 157.0 * std::f32::consts::TAU;
            let n = Vec3::new(a.cos(), a.sin(), 0.0);
            for z in 30..=40 {
                add(n * 25.0 + Vec3::Z * z as f32, n);
            }
        }
        for i in -25..=25 {
            for j in -25..=25 {
                if ((i * i + j * j) as f32) < 625.0 {
                    add(Vec3::new(i as f32, j as f32, 40.0), Vec3::Z);
                }
            }
        }
        points
    }

    /// A turntable (R 60, top at z = 30) with the desk all round it, out to R 80, its wall all
    /// round, and a R 10, 30 mm high cylinder on it. `find_table` takes the top; more than 60 % of
    /// what the cut at its top deletes is more than 3 mm down (the desk), but the desk is parallel
    /// to the top: another support, not the top's body.
    fn turntable_with_desk_all_round() -> Vec<Point3D> {
        let mut points = Vec::new();
        let mut add = |p: Vec3, n: Vec3| points.push(Point3D::new(p.to_array()).with_normal(n.to_array()));
        for i in -80..=80 {
            for j in -80..=80 {
                let (x, y) = (i as f32, j as f32);
                let r = (x * x + y * y).sqrt();
                if (60.0..=80.0).contains(&r) {
                    add(Vec3::new(x, y, 0.0), Vec3::Z);
                }
            }
        }
        for k in 0..377 {
            let a = k as f32 / 377.0 * std::f32::consts::TAU;
            let n = Vec3::new(a.cos(), a.sin(), 0.0);
            for z in 0..=30 {
                add(n * 60.0 + Vec3::Z * z as f32, n);
            }
        }
        for i in -60..=60 {
            for j in -60..=60 {
                let (x, y) = (i as f32, j as f32);
                let r = (x * x + y * y).sqrt();
                if (10.0..=60.0).contains(&r) {
                    add(Vec3::new(x, y, 30.0), Vec3::Z);
                }
            }
        }
        for k in 0..63 {
            let a = k as f32 / 63.0 * std::f32::consts::TAU;
            let n = Vec3::new(a.cos(), a.sin(), 0.0);
            for z in 30..=60 {
                add(n * 10.0 + Vec3::Z * z as f32, n);
            }
        }
        for i in -10..=10 {
            for j in -10..=10 {
                if i * i + j * j <= 100 {
                    add(Vec3::new(i as f32, j as f32, 60.0), Vec3::Z);
                }
            }
        }
        points
    }

    /// A 300 x 300 mm table (1 mm grid, +-0.2 mm noise) with a 20 mm block on it: the table is
    /// most of the scan, so the 0.5 mm margin deletes more than half of it.
    fn big_table_small_part() -> Vec<Point3D> {
        let mut points = Vec::new();
        let mut state = 12345u64;
        let mut noise = || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((state >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
        };
        for i in 0..=300 {
            for j in 0..=300 {
                let (x, y) = (-150.0 + i as f32, -150.0 + j as f32);
                if x.abs() > 12.0 || y.abs() > 12.0 {
                    points.push(Point3D::new([x, y, 0.2 * noise()]).with_normal([0.0, 0.0, 1.0]));
                }
            }
        }
        for (o, a) in [
            (Vec3::new(10.0, -10.0, 0.0), Vec3::Y * 20.0),
            (Vec3::new(-10.0, 10.0, 0.0), -Vec3::Y * 20.0),
            (Vec3::new(10.0, 10.0, 0.0), -Vec3::X * 20.0),
            (Vec3::new(-10.0, -10.0, 0.0), Vec3::X * 20.0),
        ] {
            push_quad(&mut points, o, a, Vec3::Z * 20.0, |_| false);
        }
        push_quad(&mut points, Vec3::new(-10.0, -10.0, 20.0), Vec3::X * 20.0, Vec3::Y * 20.0, |_| false);
        points
    }

    /// Opens Plane Cut and waits for the table search.
    fn open_plane_cut(app: &mut ScanCraftApp) {
        app.open_tool(Tool::PlaneCut);
        assert_eq!(app.tool, Some(Tool::PlaneCut));
        finish_job(app);
        assert!(app.plane_cut.is_some(), "{}", app.status);
    }

    #[test]
    fn plane_cut_starts_on_the_table() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_clutter(4.0), Transform::default());
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        let s = app.plane_cut.as_ref().unwrap();
        assert_eq!(s.source, crate::plane_cut::PlaneSource::Table, "the table under the plate, not the plate's top");
        assert!(s.normal().dot(Vec3::Z) > 0.9999, "{}", s.normal());
        let (n, d) = s.plane();
        assert!((n.dot(Vec3::new(10.0, 20.0, 0.0)) + d).abs() < 0.01, "on z = 0");
        assert_eq!((s.offset_mm, s.tilt_x_deg, s.tilt_y_deg, s.flipped), (0.0, 0.0, 0.0, false));
        assert!(app.status.starts_with("Table found"), "{}", app.status);
        // The count is the table (and nothing of the plate, 2 mm up).
        let total = app.passes[0].layer.len();
        let table = app.passes[0].layer.cloud.points.iter().filter(|p| p.position[2] < 0.5).count();
        assert_eq!(app.plane_counts(), Some((table, total, false)));
        assert!(app.plane_apply_blocked().is_none());
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let own = app.passes[0].edit.as_ref().expect("cut");
        assert!(own.points.iter().all(|p| p.position[2] >= 0.5 - 1e-4), "only what is above the margin is left");
        assert_eq!(own.len(), total - table);
        assert_eq!(app.history.undo_label(), Some("Plane Cut"));
        assert!(app.passes[0].meta.table_cut.is_some_and(|t| t.margin_mm == 0.5 && t.plane.normal.dot(Vec3::Z) > 0.9999));
        assert!(app.plane_cut.is_none() && app.tool.is_none());
        assert!(app.status.contains("points below the plane removed"), "{}", app.status);
    }

    /// The safety net: the review's table-less object's flat top passes `find_table`, but the cut
    /// would delete most of the scan and most of that is the object's body below the face. Plane
    /// Cut starts at the grid instead; Find Table, the user's own request, still puts it on the
    /// face.
    #[test]
    fn plane_cut_refuses_a_flat_top_with_its_body_below_it() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, tapered_table_less_object(), Transform::default());
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        let s = app.plane_cut.as_ref().unwrap();
        assert_eq!(s.source, crate::plane_cut::PlaneSource::Grid, "the face is no table to start on");
        assert!(s.face_refused);
        assert!(app.status.contains("The cut would delete most of the scan"), "{}", app.status);
        assert!(app.status.contains("the plane starts at the grid"), "{}", app.status);
        let (n, d) = s.plane();
        assert!(n.dot(Vec3::Z) > 0.999, "{n}");
        assert!((-d).abs() < 1.0, "at the grid (z = 0), not on the face at z = 60: {:.1}", -d);
        let (removed, total, _) = app.plane_counts().unwrap();
        assert!(removed * 20 < total, "the grid cut deletes only the lowest rows: {removed} of {total}");
        // Find Table places the plane on the face anyway (the card's Deletes count shows what the
        // cut takes; the status only says where the plane starts).
        app.plane_find_table();
        finish_job(&mut app);
        let s = app.plane_cut.as_ref().unwrap();
        assert_eq!(s.source, crate::plane_cut::PlaneSource::Table);
        assert!(!s.face_refused, "an explicit Find Table is not refused");
        let (n, d) = s.plane();
        assert!(n.dot(Vec3::Z) > 0.999, "{n}");
        assert!((-d - 60.0).abs() < 0.5, "on the face at z = 60: {:.1}", -d);
        assert!(app.status.starts_with("Table found"), "{}", app.status);
        let (removed, total, _) = app.plane_counts().unwrap();
        assert!(removed > total / 2, "there the cut does delete most of the object: {removed} of {total}");
    }

    /// The safety net does not refuse a table that holds most of the scan: the margin deletes
    /// most of the table, but those points are its own surface, not a body clearly below it.
    #[test]
    fn plane_cut_starts_on_a_table_that_holds_most_of_the_scan() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, big_table_small_part(), Transform::default());
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        let s = app.plane_cut.as_ref().unwrap();
        assert_eq!(s.source, crate::plane_cut::PlaneSource::Table);
        assert!(!s.face_refused);
        assert!(app.status.starts_with("Table found"), "{}", app.status);
        let (n, d) = s.plane();
        assert!(n.dot(Vec3::Z) > 0.999, "{n}");
        assert!(d.abs() < 0.5, "on the table at z = 0: {d}");
        let (removed, total, _) = app.plane_counts().unwrap();
        assert!(removed > total / 2, "the margin deletes most of the table itself: {removed} of {total}");
        assert!(app.plane_apply_blocked().is_none());
    }

    /// The small-desk-ring trade-off (`clean-step.md` §3.5): `find_table` refuses a turntable
    /// with only 15 mm of desk in view, so Plane Cut starts at the grid. That start is usable: it
    /// deletes only the desk's own surface and the wall's bottom row (11 % of the scene), none of
    /// the part or the support standing 30 mm above, so both are kept; Pick Surface puts the
    /// plane on the turntable's top.
    #[test]
    fn plane_cut_on_a_turntable_with_a_thin_desk_ring_starts_at_the_grid_and_keeps_the_part() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, turntable_with_small_desk_ring(), Transform::default());
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        let s = app.plane_cut.as_ref().unwrap();
        assert_eq!(s.source, crate::plane_cut::PlaneSource::Grid, "find_table refuses the 15 mm desk ring");
        assert!(!s.face_refused, "that refusal is find_table's, not the safety net");
        assert!(app.status.contains("No table found"), "{}", app.status);
        let (n, d) = s.plane();
        assert!(n.dot(Vec3::Z) > 0.999, "{n}");
        assert!((-d).abs() < 0.5, "at the desk (z = 0): {:.1}", -d);
        let (removed, total, _) = app.plane_counts().unwrap();
        let below_half = app.passes[0].layer.cloud.points.iter().filter(|p| p.position[2] < 0.5).count();
        assert_eq!(removed, below_half, "only the desk's own surface and the wall's bottom row go");
        assert!(removed * 4 < total, "no part of the object (z >= 30) or its support goes: {removed} of {total}");
        assert!(app.passes[0].layer.cloud.points.iter().filter(|p| p.position[2] > 29.5).count() > 1000);
    }

    /// A turntable with the desk all round stays the table: more than 60 % of what the cut at its
    /// top deletes is more than 3 mm below, but that is the desk, parallel to the top, not the
    /// top's body. The plane starts on the top, not at the grid.
    #[test]
    fn plane_cut_starts_on_a_turntable_with_the_desk_all_round() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, turntable_with_desk_all_round(), Transform::default());
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        let s = app.plane_cut.as_ref().unwrap();
        assert_eq!(s.source, crate::plane_cut::PlaneSource::Table, "the desk all round is no body under the top");
        assert!(!s.face_refused);
        assert!(app.status.starts_with("Table found"), "{}", app.status);
        let (n, d) = s.plane();
        assert!(n.dot(Vec3::Z) > 0.999, "{n}");
        assert!((-d - 30.0).abs() < 0.5, "on the turntable top at z = 30: {:.1}", -d);
    }

    #[test]
    fn offset_tilt_and_flip_move_the_cut() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        let points = app.passes[0].layer.cloud.points.clone();
        let reference = |app: &ScanCraftApp| {
            let (n, d) = app.plane_cut.as_ref().unwrap().plane();
            let margin = app.settings.plane_margin_mm;
            points.iter().filter(|p| n.dot(Vec3::from(p.position)) + d < margin).count()
        };
        // Raised by 5 mm: the table and the block's lowest 5.5 mm.
        app.raise_plane(5.0);
        assert_eq!(app.plane_counts().map(|c| c.0), Some(reference(&app)));
        let below = points.iter().filter(|p| p.position[2] < 5.5).count();
        assert_eq!(reference(&app), below);
        // Dragging the +u ring tilts it; the count follows the plane.
        app.plane_cut.as_mut().unwrap().drag_handle(crate::plane_cut::Handle::TiltU, 4.0);
        app.refresh_plane_count();
        assert_eq!(app.plane_counts().map(|c| c.0), Some(reference(&app)));
        assert!(app.plane_cut.as_ref().unwrap().tilt_x_deg.abs() > 0.5, "the ring on the +X edge sets Tilt X");
        // The estimate while dragging is close to the exact count (the sample is every point here).
        app.plane_cut.as_mut().unwrap().drag = Some(crate::plane_cut::Handle::TiltU);
        let (est, _, estimated) = app.plane_counts().unwrap();
        assert!(estimated && est.abs_diff(reference(&app)) <= 1);
        app.plane_cut.as_mut().unwrap().drag = None;
        // Flipped at z = 20: the block's upper half goes, the table stays.
        {
            let s = app.plane_cut.as_mut().unwrap();
            s.tilt_x_deg = 0.0;
            s.tilt_y_deg = 0.0;
            s.offset_mm = 20.0;
            s.flip();
        }
        app.refresh_plane_count();
        let above = points.iter().filter(|p| p.position[2] > 19.5).count();
        assert_eq!(app.plane_counts().map(|c| c.0), Some(above));
        assert_eq!(reference(&app), above);
        // Flipped at the table: everything goes, which Apply refuses.
        app.plane_cut.as_mut().unwrap().offset_mm = 0.0;
        app.refresh_plane_count();
        assert!(app.plane_apply_blocked().is_some_and(|w| w.contains("Everything")));
        app.plane_cut.as_mut().unwrap().flip();
        app.raise_plane(-10.0);
        assert!(app.plane_apply_blocked().is_some_and(|w| w.contains("Nothing")));
        // Back at 20 mm flipped, applied: what is left is the table and the block's lower part.
        {
            let s = app.plane_cut.as_mut().unwrap();
            s.offset_mm = 20.0;
            s.flip();
        }
        app.refresh_plane_count();
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let own = app.passes[0].edit.as_ref().unwrap();
        assert_eq!(own.len(), points.len() - above);
        assert!(own.points.iter().all(|p| p.position[2] <= 19.5 + 1e-4));
        assert!(app.status.contains("points above the plane removed"), "{}", app.status);
        assert!(app.passes[0].meta.table_cut.is_none(), "a flipped plane is no table");
    }

    #[test]
    fn a_cut_that_is_no_table_is_not_kept_as_the_table() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.settings.plane_isolate = false;
        // Flipped at z = 15: the block's top goes, the table stays. Merge, Align and Make Solid
        // (the pass's isolation) still leave the table out.
        open_plane_cut(&mut app);
        {
            let s = app.plane_cut.as_mut().unwrap();
            s.offset_mm = 15.0;
            s.flip();
        }
        app.refresh_plane_count();
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert!(app.passes[0].meta.table_cut.is_none() && app.passes[0].mask.table.is_none(), "the flipped plane is not the pass's table");
        let surfels = app.passes[0].source().pass_cloud().unwrap();
        let table = surfels.points.iter().filter(|(p, _)| p.z < 0.5).count();
        let mask = isolation::mask_for(&app.passes[0].mask, &surfels.points);
        let kept_table = surfels.points.iter().zip(&mask.object).filter(|((p, _), o)| **o && p.z < 0.5).count();
        assert!(table > 5000 && !mask.fallback && kept_table * 20 < table, "{kept_table} table points kept of {table}");
        // A cut on the table first, then a flipped one: the table cut stays.
        app.reset_cleaning();
        open_plane_cut(&mut app);
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let first = app.passes[0].meta.table_cut.expect("the table cut");
        open_plane_cut(&mut app);
        {
            let s = app.plane_cut.as_mut().unwrap();
            s.offset_mm = 30.0;
            s.flip();
        }
        app.refresh_plane_count();
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert_eq!(app.passes[0].meta.table_cut, Some(first), "the flipped cut keeps the table the first cut left");
        // A tilted plane and a grid start are no table either; a picked surface is one.
        app.reset_cleaning();
        open_plane_cut(&mut app);
        let s = app.plane_cut.as_mut().unwrap();
        s.tilt_x_deg = 2.0;
        assert!(s.table_cut(0.5).is_none());
        s.tilt_x_deg = 0.0;
        s.source = crate::plane_cut::PlaneSource::Grid;
        assert!(s.table_cut(0.5).is_none());
        s.source = crate::plane_cut::PlaneSource::Picked;
        assert!(s.table_cut(0.5).is_some());
    }

    #[test]
    fn the_card_follows_the_shown_passes() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        // The same scan 100 mm higher: another table.
        add_fixed_pass(&mut app, 2, table_and_block(), scancraft_align::rigid(glam::Quat::IDENTITY, Vec3::new(0.0, 0.0, 100.0)));
        open_plane_cut(&mut app);
        assert!(app.plane_cut.as_ref().unwrap().different_tables());
        // Hidden as the warning says: the table is looked for again on pass 1 alone.
        app.passes[1].layer.visible = false;
        assert_eq!(app.plane_apply_blocked(), Some("Finding the table…"), "the count was for both passes");
        app.poll_jobs();
        assert!(app.busy.is_some(), "the table search runs again");
        finish_job(&mut app);
        let s = app.plane_cut.as_ref().unwrap();
        assert_eq!(s.shown, vec![CleanTarget::Pass(1)]);
        assert!(!s.different_tables(), "the warning is gone");
        let (n, d) = s.plane();
        assert!(n.dot(Vec3::Z) > 0.9999 && d.abs() < 0.05, "on pass 1's table: {n} {d}");
        let pass1 = app.passes[0].layer.len();
        let table = app.passes[0].layer.cloud.points.iter().filter(|p| p.position[2] < 0.5).count();
        assert_eq!(app.plane_counts(), Some((table, pass1, false)), "the count is pass 1's");
        assert!(app.plane_apply_blocked().is_none());
        // A plane the user moved stays where it is when another pass is shown.
        app.raise_plane(2.0);
        app.passes[1].layer.visible = true;
        app.poll_jobs();
        finish_job(&mut app);
        let s = app.plane_cut.as_ref().unwrap();
        assert_eq!(s.shown.len(), 2);
        assert_eq!(s.offset_mm, 2.0);
        assert!(s.different_tables());
        assert!(app.status.contains("stays where you put it"), "{}", app.status);
        assert_eq!(app.plane_counts().map(|c| c.1), Some(2 * pass1), "both passes counted");
    }

    #[test]
    fn find_table_with_nothing_shown_keeps_the_card() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        open_plane_cut(&mut app);
        app.passes[0].layer.visible = false;
        app.poll_jobs();
        assert!(app.busy.is_none(), "nothing shown: no search");
        app.plane_find_table();
        assert!(app.plane_cut.is_some() && app.busy.is_none(), "the card keeps its plane");
        assert!(app.status.contains("Nothing shown"), "{}", app.status);
        assert!(app.plane_apply_blocked().is_some_and(|w| w.contains("Nothing shown")));
        app.passes[0].layer.visible = true;
        app.poll_jobs();
        assert!(app.busy.is_none() && app.plane_apply_blocked().is_none(), "shown again, the card works as before");
    }

    #[test]
    fn the_demo_project_pass_has_no_table_and_plane_cut_keeps_almost_all_of_it() {
        // The demo project's object is a block with a sphere and smaller parts on it, scanned in
        // a ring from above: no table. Its top face is the largest plane and once passed the
        // table checks, so Plane Cut started on it and deleted 43.1 k of 46.7 k points (nearly
        // the whole object). A table has almost nothing below it on that side; this face has
        // the object's sides under it.
        let dir = temp_dir("demo-plane-table").join("Demo");
        crate::dev::write_demo_project(&dir).unwrap();
        let mut app = app();
        app.open_project(dir.clone());
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 2, "{}", app.status);
        app.passes[1].layer.visible = false;
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        let (removed, total, _) = app.plane_counts().expect("the count");
        let s = app.plane_cut.as_ref().unwrap();
        eprintln!("demo plane cut: source {:?}, rms {:?}, removes {removed} of {total} · {}", s.source, s.fit_rms_mm, app.status);
        assert_ne!(s.source, crate::plane_cut::PlaneSource::Table, "the block's top face is no table");
        assert!(app.status.contains("No table found"), "{}", app.status);
        assert!(removed * 10 < total, "the cut deletes {removed} of {total} points");
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let own = app.passes[0].edit.as_ref().expect("cut");
        assert!(own.len() * 10 > total * 9, "the cut kept {} of {total} points", own.len());
        release(&mut app);
        let _ = std::fs::remove_dir_all(dir.parent().unwrap());
    }

    #[test]
    fn flipped_the_messages_and_keys_follow_the_deleted_side() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        app.plane_cut.as_mut().unwrap().flip();
        app.refresh_plane_count();
        assert_eq!(app.plane_apply_blocked(), Some("Everything is above the plane: move it up"));
        // Up moves the plane up whichever side is deleted.
        app.raise_plane(5.0);
        let s = app.plane_cut.as_ref().unwrap();
        assert!((s.pivot().z - 5.0).abs() < 1e-4, "{}", s.pivot());
        app.raise_plane(40.0);
        assert_eq!(app.plane_apply_blocked(), Some("Nothing is above the plane: move it down"));
        app.raise_plane(-25.0);
        assert!(app.plane_apply_blocked().is_none());
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert!(app.status.contains("points above the plane removed"), "{}", app.status);
    }

    #[test]
    fn choose_object_needs_the_cut_pass_alone_before_it_undoes() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_clutter(4.0), Transform::default());
        add_fixed_pass(&mut app, 2, table_and_block(), scancraft_align::rigid(glam::Quat::IDENTITY, Vec3::new(400.0, 0.0, 0.0)));
        app.passes[1].layer.visible = false;
        open_plane_cut(&mut app);
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let isolated = app.passes[0].layer.len();
        app.passes[1].layer.visible = true;
        app.run_toast_action();
        assert_eq!(app.history.undo_label(), Some("Isolate Object"), "the isolation is not taken back");
        assert_eq!(app.passes[0].layer.len(), isolated);
        assert_ne!(app.tool, Some(Tool::IsolateObject));
        assert!(app.status.contains("Show only the cut pass"), "{}", app.status);
    }

    #[test]
    fn plane_cut_then_isolate_keeps_the_flat_plate() {
        for gap in [4.0, 8.0, 2.0] {
            let mut app = app();
            let points = plate_with_clutter(gap);
            let plate_above = points.iter().filter(|p| on_plate(p) && p.position[2] >= 0.5).count();
            add_fixed_pass(&mut app, 1, points.clone(), Transform::default());
            open_plane_cut(&mut app);
            app.run_tool(Tool::PlaneCut);
            finish_job(&mut app);
            let own = app.passes[0].edit.as_ref().expect("cut and isolated");
            assert!(own.points.iter().all(on_plate), "gap {gap}: only the plate is kept");
            assert!(own.len() as f32 >= 0.98 * plate_above as f32, "gap {gap}: {} of {plate_above} plate points", own.len());
            assert_eq!(app.history.undo_label(), Some("Isolate Object"));
            assert!(app.current_toast().is_some_and(|t| t.contains("Isolate Object kept")), "{:?}", app.current_toast());
            assert_eq!(app.toast_action, Some(ToastAction::ChooseObject(CleanTarget::Pass(1))));
            // The isolation the rest of the app uses (alignment, merge) agrees.
            let surfels = app.passes[0].source().pass_cloud().unwrap();
            let mask = isolation::mask_for(&app.passes[0].mask, &surfels.points);
            assert!(!mask.fallback && mask.kept == own.len(), "gap {gap}: {} of {}", mask.kept, own.len());
            assert!(mask.support.is_some_and(|s| s.normal.dot(Vec3::Z) > 0.9999));
        }
        // What the old Remove Plane and the isolation did with it: the flat plate was never the
        // object.
        let cloud = PointCloud::from_points(plate_with_clutter(4.0));
        let (cut, _) = scancraft_fusion::RansacPlaneFilter::new(2.0, 150, scancraft_fusion::PlaneFilterMode::ClipBelow).filter(&cloud);
        let old = scancraft_fusion::isolate_object(&cut, &scancraft_fusion::SegmentConfig::default(), None, None);
        let plate = old.points.iter().filter(|p| on_plate(p)).count();
        assert!(plate * 10 < old.len().max(1), "the old way kept {plate} plate points of {}", old.len());
    }

    #[test]
    fn undo_takes_back_isolation_then_the_cut() {
        let mut app = app();
        let total = plate_with_clutter(4.0).len();
        add_fixed_pass(&mut app, 1, plate_with_clutter(4.0), Transform::default());
        open_plane_cut(&mut app);
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let isolated = app.passes[0].layer.len();
        let labels: Vec<String> = app.history.timeline().iter().map(|s| s.label.clone()).collect();
        assert_eq!(labels, vec!["Plane Cut".to_string(), "Isolate Object".to_string()]);
        app.undo();
        let cut = app.passes[0].layer.len();
        assert!(cut > isolated && cut < total, "{isolated} < {cut} < {total}");
        assert!(app.passes[0].meta.table_cut.is_some(), "the cut is still there");
        assert!(app.passes[0].mask.table.is_some(), "and isolation still knows it");
        app.undo();
        assert!(!app.passes[0].is_cleaned() && app.passes[0].layer.len() == total);
        assert!(app.passes[0].meta.table_cut.is_none() && app.passes[0].mask.table.is_none());
        app.redo();
        app.redo();
        assert_eq!(app.passes[0].layer.len(), isolated);
    }

    #[test]
    fn reset_cleaning_clears_the_table_cut() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_clutter(4.0), Transform::default());
        open_plane_cut(&mut app);
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert!(app.passes[0].meta.table_cut.is_some());
        app.reset_cleaning();
        assert!(!app.passes[0].is_cleaned());
        assert!(app.passes[0].meta.table_cut.is_none() && app.passes[0].mask.table.is_none());
        app.undo();
        assert!(app.passes[0].meta.table_cut.is_some(), "Undo brings the cut back with the cleaning");
    }

    #[test]
    fn the_cut_is_saved_and_isolation_uses_it() {
        let dir = temp_dir("plane-cut");
        let mut app = app();
        // Placed somewhere else in the project: the cut is kept in the pass's frame.
        let t = scancraft_align::rigid(glam::Quat::from_rotation_z(0.5), Vec3::new(30.0, -20.0, 5.0));
        add_fixed_pass(&mut app, 1, plate_with_clutter(4.0), t);
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let cut = app.passes[0].meta.table_cut.expect("cut");
        assert!(cut.plane.normal.dot(Vec3::Z) > 0.9999 && cut.plane.height_of(Vec3::ZERO).abs() < 0.01, "pass frame: {cut:?}");
        let project = dir.join("project");
        app.save_project(project.clone());
        finish_job(&mut app);
        release(&mut app);
        let mut reopened = self::app();
        reopened.open_project(project);
        finish_job(&mut reopened);
        let p = &reopened.passes[0];
        let loaded = p.meta.table_cut.expect("the cut was saved");
        assert!((loaded.plane.normal - cut.plane.normal).length() < 1e-5 && loaded.plane.height_of(cut.plane.point).abs() < 1e-3 && (loaded.centre - cut.centre).length() < 1e-3);
        assert_eq!(loaded.margin_mm, cut.margin_mm);
        assert!(p.mask.table.is_some(), "isolation of the opened pass knows its table");
        let surfels = p.source().pass_cloud().unwrap();
        let mask = isolation::mask_for(&p.mask, &surfels.points);
        let support = mask.support.expect("the cut is the support");
        assert!(support.normal.dot(Vec3::Z) > 0.9999 && support.distance(Vec3::ZERO).abs() < 0.01);
        let kept: Vec<Point3D> = mask.keep(p.edit.as_ref().unwrap().points.iter().copied());
        assert!(!kept.is_empty() && kept.iter().all(on_plate), "the plate is the object");
        // Isolate Object on the opened pass works on the same table (placed into the project frame).
        reopened.open_tool(Tool::IsolateObject);
        finish_job(&mut reopened);
        let o = reopened.object_picking.as_ref().expect("isolating");
        assert!(o.table.is_some_and(|tb| tb.plane.normal.dot(t.rotation * Vec3::Z) > 0.9999));
        let object = o.object().expect("an object");
        let inv = t.inverse().to_mat4();
        assert!(object.points.iter().all(|q| on_plate(&Point3D::new(inv.transform_point3(Vec3::from(q.position)).to_array()))));
        release(&mut reopened);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn pick_surface_snaps_to_the_block_top() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        open_plane_cut(&mut app);
        app.plane_cut.as_mut().unwrap().picking = true;
        // Off any flat spot first: Pick Surface stays on for the next click.
        app.plane_pick(Vec3::new(500.0, 500.0, 500.0));
        assert!(app.status.contains("No flat spot"), "{}", app.status);
        assert!(app.plane_cut.as_ref().unwrap().picking, "a failed pick leaves Pick Surface on");
        app.plane_pick(Vec3::new(3.0, 2.0, 40.0));
        let s = app.plane_cut.as_ref().unwrap();
        assert_eq!(s.source, crate::plane_cut::PlaneSource::Picked);
        assert!(!s.picking, "one pick, then the toggle is off");
        let (n, d) = s.plane();
        assert!(n.dot(Vec3::Z) > 0.999 && (n.dot(Vec3::new(0.0, 0.0, 40.0)) + d).abs() < 0.05, "{n} {d}");
        assert!(app.status.contains("picked surface"), "{}", app.status);
        // Off any flat spot: nothing changes, and the status says why.
        app.plane_pick(Vec3::new(500.0, 500.0, 500.0));
        assert!(app.status.contains("No flat spot"), "{}", app.status);
        assert_eq!(app.plane_cut.as_ref().unwrap().source, crate::plane_cut::PlaneSource::Picked);
    }

    #[test]
    fn different_tables_warn() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        // The same scan 5 mm higher: on another table.
        add_fixed_pass(&mut app, 2, table_and_block(), scancraft_align::rigid(glam::Quat::IDENTITY, Vec3::new(0.0, 0.0, 5.0)));
        open_plane_cut(&mut app);
        assert!(app.plane_cut.as_ref().unwrap().different_tables());
        assert!(app.plane_apply_blocked().is_none(), "a warning only");
        app.close_tool();
        assert!(app.plane_cut.is_none());
        // Tilted by 1 degree and 0.5 mm up: the same table.
        app.passes[1].layer.visible = false;
        let g = app.generation();
        let t = scancraft_align::rigid(glam::Quat::from_rotation_x(1f32.to_radians()), Vec3::new(0.0, 0.0, 0.5));
        app.passes[1].meta.transform = t;
        app.passes[1].layer = CloudLayer::new(PointCloud::from_points(project::place(table_and_block(), &t)), g);
        open_plane_cut(&mut app);
        assert!(!app.plane_cut.as_ref().unwrap().different_tables());
    }

    #[test]
    fn undo_in_the_plane_cut_toast_closes_it_and_takes_back_the_isolation_only() {
        for via_toast in [true, false] {
            let mut app = app();
            add_fixed_pass(&mut app, 1, plate_with_clutter(4.0), Transform::default());
            open_plane_cut(&mut app);
            app.run_tool(Tool::PlaneCut);
            finish_job(&mut app);
            assert!(app.current_toast().is_some_and(|t| t.contains("Isolate Object kept")));
            assert_eq!(app.toast_action, Some(ToastAction::ChooseObject(CleanTarget::Pass(1))));
            assert_eq!(app.history.undo_label(), Some("Isolate Object"));
            if via_toast {
                app.undo_from_toast();
            } else {
                // Ctrl+Z, the History panel: the toast describes a state that is gone either way.
                app.undo();
            }
            assert_eq!(app.history.undo_label(), Some("Plane Cut"), "only the isolation is taken back");
            assert!(app.current_toast().is_none(), "via_toast {via_toast}: {:?}", app.current_toast());
            assert!(app.toast_action.is_none(), "no stale Choose Object");
            assert!(app.status.starts_with("Undid"), "{}", app.status);
        }
        // Closing the toast drops its choice too.
        let mut app = app();
        app.show_choice_toast("Pass looks like metres", ToastAction::MetresToMm(1));
        app.dismiss_toast();
        assert!(app.current_toast().is_none() && app.toast_action.is_none());
    }

    #[test]
    fn choose_object_reopens_isolate_on_the_cut_pass() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_clutter(4.0), Transform::default());
        open_plane_cut(&mut app);
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let cut_len = {
            let labels: Vec<String> = app.history.timeline().iter().map(|s| s.label.clone()).collect();
            assert_eq!(labels.len(), 2);
            app.passes[0].layer.len()
        };
        app.run_toast_action();
        assert_eq!(app.history.undo_label(), Some("Plane Cut"), "the isolation was taken back");
        assert!(app.passes[0].layer.len() > cut_len, "the whole cut pass is back");
        assert_eq!(app.tool, Some(Tool::IsolateObject));
        finish_job(&mut app);
        let o = app.object_picking.as_ref().expect("Isolate Object is open");
        assert!(o.table.is_some(), "on the cut table");
        assert!(o.object().is_some_and(|c| c.points.iter().all(on_plate)), "it starts on the plate");
        // A click on the can keeps the can instead.
        app.add_object_pick(Vec3::new(-90.0, 30.0, 60.0), true);
        finish_job(&mut app);
        let can = app.object_picking.as_ref().unwrap().object().unwrap();
        assert!(can.points.iter().all(|p| Vec2::new(p.position[0] + 90.0, p.position[1] - 30.0).length() <= 25.5), "the can");
        app.run_tool(Tool::IsolateObject);
        assert_eq!(app.history.undo_label(), Some("Isolate Object"));
        assert!(app.passes[0].meta.table_cut.is_some(), "the cut stays");
    }

    #[test]
    fn plane_cut_works_on_the_merged_model_and_moves_with_the_frame() {
        let mut app = merged_and_meshed();
        for p in &mut app.passes {
            p.layer.visible = false;
        }
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        assert!(app.plane_cut.as_ref().unwrap().per_target.len() == 1);
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        let m = app.merged.as_ref().expect("the cut merged model stays");
        assert!(m.layer.len() < table_and_block().len());
        assert!(m.table_cut.is_some() && app.mesh.is_none());
        // Moving the project frame moves the merged model's cut with it.
        let t = scancraft_align::rigid(glam::Quat::from_rotation_y(0.3), Vec3::new(0.0, 0.0, 10.0));
        app.move_project_frame(t, "Move");
        let moved = app.merged.as_ref().unwrap().table_cut.unwrap();
        assert!(moved.plane.normal.dot(t.rotation * Vec3::Z) > 0.9999);
        assert!(moved.plane.height_of(t.translation).abs() < 0.01);
    }

    #[test]
    fn nothing_shown_means_nothing_to_clean() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.passes[0].layer.visible = false;
        assert!(app.tool_blocked(Tool::PlaneCut).is_some_and(|why| why.contains("show")));
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        assert!(app.tool_blocked(Tool::PlaneCut).is_none());
        app.passes[0].layer.visible = true;
        assert!(app.isolate_blocked().is_some_and(|why| why.contains("only")), "isolate works on one scan at a time");
    }

    #[test]
    fn isolate_object_keeps_the_object_of_the_shown_pass() {
        let mut app = app();
        let total = table_and_block().len();
        let moved = scancraft_align::rigid(glam::Quat::from_rotation_z(0.3), glam::Vec3::new(10.0, -5.0, 0.0));
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        add_fixed_pass(&mut app, 2, table_and_block(), moved);
        app.passes[0].layer.visible = false;
        app.open_tool(Tool::IsolateObject);
        assert_eq!(app.tool, Some(Tool::IsolateObject));
        finish_job(&mut app);
        assert!(app.object_picking.as_ref().is_some_and(|o| o.current() && o.target == CleanTarget::Pass(2)));
        // A pick on the block (where it stands in the project frame) keeps it.
        let pick = moved.to_mat4().transform_point3(glam::Vec3::new(0.0, 0.0, 40.0));
        app.add_object_pick(pick, true);
        finish_job(&mut app);
        app.run_tool(Tool::IsolateObject);
        let kept = app.passes[1].layer.len();
        assert!(app.passes[1].is_cleaned() && kept > 5000 && kept < total, "kept {kept} of {total}");
        let own = app.passes[1].edit.as_ref().unwrap();
        assert!(own.points.iter().all(|p| p.position[0].abs() < 25.0 && p.position[1].abs() < 25.0), "the object, in the pass's own frame");
        assert!(!app.passes[0].is_cleaned() && app.passes[0].layer.len() == total);
        assert!(app.tool.is_none() && app.object_picking.is_none());
        app.undo();
        assert!(!app.passes[1].is_cleaned() && app.passes[1].layer.len() == total);
    }

    #[test]
    fn connecting_and_stopping_a_capture_start_the_live_preview_on_their_own() {
        // The camera views and the live AI mask show the scanner working without a click.
        let mut app = app();
        app.connect_mock();
        let pump = |app: &mut ScanCraftApp, what: &str, done: &dyn Fn(&ScanCraftApp) -> bool| {
            let t0 = Instant::now();
            while !done(app) {
                assert!(t0.elapsed() < Duration::from_secs(60), "waited for {what}: {}", app.status);
                app.poll_device_events();
                app.poll_updates(&egui::Context::default());
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        pump(&mut app, "the preview after connecting", &|a| a.previewing);
        assert!(!app.status.contains("Live preview"), "the connect message stays: {}", app.status);
        app.start_scan();
        pump(&mut app, "the capture", &|a| a.capture == Capture::Running && !a.previewing);
        app.stop_scan();
        pump(&mut app, "the preview after the stop", &|a| a.capture == Capture::Idle && a.previewing);
        assert!(app.status.contains("Capture stopped"), "{}", app.status);
        app.close_window = true;
        app.stop_preview();
        app.start_scan();
        pump(&mut app, "the second capture", &|a| a.capture == Capture::Running);
        app.stop_scan();
        pump(&mut app, "the second stop", &|a| a.capture == Capture::Idle);
        app.poll_device_events();
        assert!(!app.previewing && !app.preview_starting, "no preview on the way to quitting");
    }

    /// What the user sees while a stream starts: the connect, the live preview and a capture each
    /// show the step the scanner is at, driven by the simulator's start stages, and a capture
    /// started over a running preview first says that it stops the preview. Each start ends when
    /// its stream runs.
    #[test]
    fn stream_starts_show_what_the_scanner_is_being_prepared_for() {
        use crate::stream_status::{StreamOp, STEP_STARTING, STEP_STOPPING_PREVIEW, STEP_WAITING};
        let mut app = app();
        app.connect_mock();
        assert_eq!(app.stream_start.as_ref().map(|s| s.line()).as_deref(), Some("Connecting to the simulator…"));
        let ctx = egui::Context::default();
        let pump = |app: &mut ScanCraftApp, what: &str, done: &dyn Fn(&ScanCraftApp) -> bool| {
            let t0 = Instant::now();
            while !done(app) {
                assert!(t0.elapsed() < Duration::from_secs(60), "waited for {what}: {}", app.status);
                app.poll_device_events();
                app.poll_updates(&ctx);
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        pump(&mut app, "the preview after connecting", &|a| a.previewing);
        assert!(app.stream_start.is_none(), "the preview runs: nothing to wait for");
        let steps = |app: &ScanCraftApp, op: &StreamOp| app.ended_streams.iter().rev().find(|s| s.op == *op).map(|s| s.steps.clone()).unwrap_or_default();
        assert_eq!(steps(&app, &StreamOp::Connect), vec!["Connecting to the simulator", "Connecting to the scanner over a simulated link"]);
        assert_eq!(steps(&app, &StreamOp::Preview), vec![STEP_WAITING, STEP_STARTING, "Opening the camera stream", "Waiting for the first frame"]);
        // The connect message stays in the status line (an automatic preview's steps only show over the view).
        assert!(!app.status.contains("Starting the live preview"), "{}", app.status);

        app.start_scan();
        let shown = app.stream_start.as_ref().map(|s| s.line()).unwrap_or_default();
        assert_eq!(shown, "Starting the capture · Stopping the preview…");
        pump(&mut app, "the capture", &|a| a.capture == Capture::Running);
        assert!(app.stream_start.is_none());
        let capture = steps(&app, &StreamOp::Capture);
        let mode = app.scan_config.light.label();
        assert_eq!(capture.first().map(String::as_str), Some(STEP_STOPPING_PREVIEW), "{capture:?}");
        let tail: Vec<&str> = capture.iter().map(String::as_str).skip_while(|s| *s != STEP_STARTING).collect();
        let preparing = format!("Preparing the scanner for {mode}");
        assert_eq!(tail, vec![STEP_STARTING, preparing.as_str(), "Opening the camera stream", "Waiting for the first frame"], "{capture:?}");

        // Continue names the pass.
        app.no_auto_preview = true;
        pump(&mut app, "the pass", &|a| a.passes.first().is_some_and(|p| p.layer.len() > 0));
        app.stop_scan();
        pump(&mut app, "the stop", &|a| a.capture == Capture::Idle);
        let id = app.passes[0].id;
        app.continue_scan(id);
        let name = app.pass_name(id);
        assert_eq!(app.stream_start.as_ref().map(|s| s.line()), Some(format!("Continuing {name} · {STEP_WAITING}…")));
        pump(&mut app, "the continued capture", &|a| a.capture == Capture::Running);
        let cont = steps(&app, &StreamOp::Continue(name));
        assert_eq!(cont.last().map(String::as_str), Some("Waiting for the first frame"), "{cont:?}");
        app.stop_scan();
        pump(&mut app, "the second stop", &|a| a.capture == Capture::Idle);
    }

    /// SCANCRAFT_NO_AUTO_PREVIEW (session plan P3): no live preview of its own after a capture
    /// stopped; connecting still starts one, and Live Preview still works.
    #[test]
    fn no_auto_preview_leaves_the_scanner_idle_after_a_capture() {
        let mut app = app();
        assert!(!app.no_auto_preview || std::env::var_os("SCANCRAFT_NO_AUTO_PREVIEW").is_some(), "off by default");
        app.no_auto_preview = true;
        app.connect_mock();
        let ctx = egui::Context::default();
        let pump = |app: &mut ScanCraftApp, what: &str, done: &dyn Fn(&ScanCraftApp) -> bool| {
            let t0 = Instant::now();
            while !done(app) {
                assert!(t0.elapsed() < Duration::from_secs(60), "waited for {what}: {}", app.status);
                app.poll_device_events();
                app.poll_updates(&ctx);
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        pump(&mut app, "the preview after connecting", &|a| a.previewing);
        app.start_scan();
        pump(&mut app, "the capture", &|a| a.capture == Capture::Running);
        app.stop_scan();
        pump(&mut app, "the stop", &|a| a.capture == Capture::Idle);
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_millis(300) {
            app.poll_device_events();
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(!app.previewing && !app.preview_starting && app.stream_start.is_none(), "no preview after the stop");
        assert!(app.status.contains("Capture stopped"), "{}", app.status);
        app.start_preview();
        pump(&mut app, "Live Preview", &|a| a.previewing);
        app.stop_preview();
    }

    /// A scanner button report: `code`, pressed (`down`) or released, at scanner time `ms`.
    fn button(code: u8, down: bool, ms: u32) -> scancraft_driver::ScannerKey {
        let t = ms.to_le_bytes();
        scancraft_driver::ScannerKey { code, raw: [code, down as u8, 0, 0, t[0], t[1], t[2], t[3]], device_ms: ms as u64 }
    }

    const PLAY: u8 = 0x72;
    const PLUS: u8 = 0x73;
    const MINUS: u8 = 0x8B;
    const M_KEY: u8 = 0x9E;

    fn toast_text(app: &ScanCraftApp) -> String {
        app.toast.as_ref().map(|(m, _)| m.clone()).unwrap_or_default()
    }

    /// Polls the app until `done` (at most 60 s).
    fn pump_until(app: &mut ScanCraftApp, what: &str, done: &dyn Fn(&ScanCraftApp) -> bool) {
        let ctx = egui::Context::default();
        let t0 = Instant::now();
        while !done(app) {
            assert!(t0.elapsed() < Duration::from_secs(60), "waited for {what}: {}", app.status);
            app.poll_device_events();
            app.poll_updates(&ctx);
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// An app connected to the simulator with buttons, its live preview running.
    fn previewing_with_buttons() -> (ScanCraftApp, tokio::sync::broadcast::Sender<scancraft_driver::ScannerKey>) {
        let mut app = app();
        let (device, keys) = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "buttons".into() }).with_keys();
        app.connect_device(Box::new(device), "mock");
        pump_until(&mut app, "the preview", &|a| a.previewing);
        (app, keys)
    }

    /// The scanner's buttons arrive from the driver's key channel; an unknown code only shows a
    /// toast, at most one a second; code 0 and a release show nothing. M acts (see the M tests).
    #[test]
    fn scanner_button_unknown_shows_a_toast_and_does_nothing_else() {
        let (mut app, keys) = previewing_with_buttons();
        let text = "Scanner button: unknown (no action yet)";
        app.key_toast_at = None;
        keys.send(button(0x5A, true, 1000)).unwrap();
        pump_until(&mut app, text, &|a| toast_text(a) == text);
        // M arrives through the same channel and says what + / − change now.
        keys.send(button(M_KEY, true, 1500)).unwrap();
        pump_until(&mut app, "the M toast", &|a| toast_text(a).starts_with("Scanner button M · +/− now change: "));
        assert!(app.previewing && app.capture == Capture::Idle, "M starts nothing");
        // At most one unknown toast a second.
        app.key_toast_at = None;
        app.on_scanner_key(button(0x5A, true, 2000));
        app.show_toast("before");
        app.on_scanner_key(button(0x5B, true, 2100));
        assert_eq!(toast_text(&app), "before");
        // Code 0 (no press) and a release show nothing.
        app.key_toast_at = None;
        app.on_scanner_key(button(0, true, 3000));
        app.on_scanner_key(button(M_KEY, false, 3100));
        assert_eq!(toast_text(&app), "before");
        app.stop_preview();
    }

    /// The POP 4's laser setting (laser exposure 0.2-4 ms; `control`: Live on Wi-Fi, NextStart
    /// over USB; Cross Lines + Color always NextStart) with its automatic laser exposure where it
    /// is Live (the plain laser stream on Wi-Fi), and its laser modes' camera exposure kept at
    /// the preset.
    fn pop4_lasers(app: &mut ScanCraftApp, control: scancraft_driver::CameraControl) {
        use scancraft_driver::{CameraControl, LaserSetting, LightSource, TrackingMode};
        let caps = &mut app.connection.as_mut().unwrap().capabilities;
        let why = "In the laser modes the laser exposure counts; the camera's exposure and gain stay at the preset.";
        caps.laser_settings.clear();
        caps.laser_exposure_auto.clear();
        for light in [LightSource::CrossLines, LightSource::SingleLine] {
            caps.camera_control.push((light, CameraControl::Preset { why: why.into() }));
            for tracking in TrackingMode::ALL {
                let dots = light == LightSource::CrossLines && tracking == TrackingMode::Color;
                let when = if dots { CameraControl::NextStart } else { control.clone() };
                if when == CameraControl::Live {
                    caps.laser_exposure_auto.push((light, tracking));
                }
                caps.laser_settings.push((light, tracking, LaserSetting::Exposure { min_us: 200, max_us: 4000 }, when));
            }
        }
    }

    /// + / − change what captures the points unless M chose otherwise: the exposure in the
    /// structured-light modes, the laser in the laser-line modes; where that cannot change, the
    /// first setting that can; nothing (and a toast saying why) where none can.
    #[test]
    fn plus_minus_default_to_the_setting_of_what_captures_the_points() {
        use crate::scanner_buttons::StepTarget;
        use scancraft_driver::{CameraControl, LaserSetting, LightSource};
        let (mut app, _) = capturing_with(CameraControl::Live);
        app.capture = Capture::Idle;
        assert_eq!(app.step_target(), Some(StepTarget::Exposure), "Full-field HD");
        assert_eq!(app.step_targets(), vec![StepTarget::Exposure, StepTarget::Gain]);
        // POP 4 laser modes: the laser exposure, the only setting there.
        pop4_lasers(&mut app, CameraControl::NextStart);
        for light in [LightSource::CrossLines, LightSource::SingleLine] {
            app.scan_config.light = light;
            assert_eq!(app.step_targets(), vec![StepTarget::LaserExposure], "{light:?}");
            assert_eq!(app.step_target(), Some(StepTarget::LaserExposure), "{light:?}");
        }
        // A scanner with a laser power and a camera exposure that also works in laser modes
        // (the simulator): still the laser by default.
        let (mut app, _) = capturing_with(CameraControl::Live);
        app.capture = Capture::Idle;
        app.scan_config.light = LightSource::CrossLines;
        assert_eq!(app.step_targets(), vec![StepTarget::Exposure, StepTarget::Gain, StepTarget::LaserPower]);
        assert_eq!(app.step_target(), Some(StepTarget::LaserPower));
        // A laser that keeps its preset: the first setting that can change.
        app.connection.as_mut().unwrap().capabilities.laser_settings = vec![(LightSource::CrossLines, app.scan_config.tracking, LaserSetting::Power, CameraControl::Preset { why: "fixed".into() })];
        assert_eq!(app.step_target(), Some(StepTarget::Exposure));
        // Neither: nothing, and + says why.
        app.connection.as_mut().unwrap().capabilities.camera_control.push((LightSource::CrossLines, CameraControl::Preset { why: "Preset here.".into() }));
        assert_eq!(app.step_target(), None);
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(toast_text(&app), "Scanner button + does nothing in this mode: Preset here.");
        app.on_scanner_key(button(M_KEY, true, 1_100));
        assert_eq!(toast_text(&app), "Scanner button M: + / − change nothing in this mode: Preset here.");
    }

    /// M steps through the settings the mode offers in the Camera View and wraps round; + / −
    /// then change the chosen one, and the toast says what they change and its value.
    #[test]
    fn scanner_button_m_cycles_what_plus_minus_change_and_wraps() {
        use crate::scanner_buttons::StepTarget;
        use scancraft_driver::{CameraControl, LightSource};
        let (mut app, sent) = capturing_with(CameraControl::Live);
        app.scan_config.depth_gain = 2;
        app.on_scanner_key(button(M_KEY, true, 1_000));
        assert_eq!(toast_text(&app), "Scanner button M · +/− now change: Gain (2)");
        assert_eq!(app.step_target(), Some(StepTarget::Gain));
        app.on_scanner_key(button(PLUS, true, 1_100));
        assert_eq!(app.scan_config.depth_gain, 3);
        assert_eq!(toast_text(&app), "Scanner button +: Gain 3");
        app.on_scanner_key(button(M_KEY, false, 1_150));
        assert_eq!(app.step_target(), Some(StepTarget::Gain), "the release does nothing");
        app.on_scanner_key(button(M_KEY, true, 1_200));
        assert_eq!(toast_text(&app), format!("Scanner button M · +/− now change: Exposure ({:.2} ms)", app.scan_config.depth_exposure_us as f32 / 1000.0));
        app.on_scanner_key(button(M_KEY, true, 1_300));
        assert_eq!(app.step_target(), Some(StepTarget::Gain), "wrapped round");
        settle(&app);
        assert!(sent.lock().unwrap().iter().any(|p| matches!(p, scancraft_driver::DeviceParam::DepthGain(3))));
        // Three settings (simulator in a laser mode): laser power first, then round.
        app.scan_config.light = LightSource::CrossLines;
        app.step_choice = None;
        app.scan_config.laser_power = 6;
        let mut seen = Vec::new();
        for i in 0..3 {
            app.on_scanner_key(button(M_KEY, true, 2_000 + i));
            seen.push(app.step_target().unwrap());
        }
        assert_eq!(seen, vec![StepTarget::Exposure, StepTarget::Gain, StepTarget::LaserPower]);
        assert_eq!(toast_text(&app), "Scanner button M · +/− now change: Laser power (6)");
        // One setting only (POP 4 laser mode over USB): M says so and stays on it.
        let (mut app, _) = capturing_with(CameraControl::Live);
        pop4_lasers(&mut app, CameraControl::NextStart);
        app.scan_config.light = LightSource::CrossLines;
        app.on_scanner_key(button(M_KEY, true, 1_000));
        assert_eq!(toast_text(&app), "Scanner button M · +/− now change: Laser exposure (0.95 ms) · the only setting in this mode");
        assert_eq!(app.step_target(), Some(StepTarget::LaserExposure));
    }

    /// M's choice holds only in its scan mode and until the next stream start: a change of scan
    /// mode, a new live preview and a capture start all go back to the default.
    #[test]
    fn plus_minus_target_goes_back_to_the_default_on_mode_change_and_stream_start() {
        use crate::scanner_buttons::StepTarget;
        use scancraft_driver::LightSource;
        let (mut app, _keys) = previewing_with_buttons();
        app.setup_seen = true;
        app.on_scanner_key(button(M_KEY, true, 1_000));
        assert_eq!(app.step_target(), Some(StepTarget::Gain));
        // Another scan mode and back: the default again.
        let mut c = app.mode_choice();
        c.light = LightSource::VcselRapid;
        app.set_mode_choice(c);
        c.light = LightSource::FullFieldHd;
        app.set_mode_choice(c);
        assert_eq!(app.step_target(), Some(StepTarget::Exposure), "after a mode change");
        // A new live preview.
        app.on_scanner_key(button(M_KEY, true, 2_000));
        assert_eq!(app.step_target(), Some(StepTarget::Gain));
        app.stop_preview();
        pump_until(&mut app, "the preview to stop", &|a| !a.previewing && !a.preview_starting);
        app.start_preview();
        pump_until(&mut app, "the preview", &|a| a.previewing);
        assert_eq!(app.step_target(), Some(StepTarget::Exposure), "after a preview start");
        // A capture start (Play).
        app.on_scanner_key(button(M_KEY, true, 3_000));
        assert_eq!(app.step_target(), Some(StepTarget::Gain));
        app.on_scanner_key(button(PLAY, true, 10_000));
        pump_until(&mut app, "the capture", &|a| a.capture == Capture::Running);
        assert_eq!(app.step_target(), Some(StepTarget::Exposure), "after a capture start");
        app.on_scanner_key(button(PLAY, true, 20_000));
        pump_until(&mut app, "the stop", &|a| a.capture == Capture::Idle);
    }

    /// + / − on a laser setting follow its slider's rule: over USB the value is kept for the next
    /// start and nothing is sent during the capture; on Wi-Fi it goes out at once; during the
    /// preview it waits for the capture. Gain over USB likewise.
    #[test]
    fn plus_minus_never_send_a_setting_during_a_usb_capture() {
        use scancraft_driver::{CameraControl, DeviceParam, LightSource};
        let (mut app, sent) = capturing_with(CameraControl::NextStart);
        pop4_lasers(&mut app, CameraControl::NextStart);
        app.scan_config.light = LightSource::CrossLines;
        assert_eq!(app.laser_exposure_shown(), 950, "the Cross Lines preset's start value");
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(app.scan_config.laser_exposure_us, Some(1200));
        assert_eq!(toast_text(&app), "Scanner button +: Laser exposure 1.20 ms · applies when the next scan starts");
        app.on_scanner_key(button(MINUS, true, 1_200));
        app.on_scanner_key(button(MINUS, true, 1_400));
        assert_eq!(app.scan_config.laser_exposure_us, Some(750));
        // Full-field over USB: gain chosen with M, kept, not sent.
        app.scan_config.light = LightSource::FullFieldHd;
        app.scan_config.depth_gain = 2;
        app.on_scanner_key(button(M_KEY, true, 1_500));
        app.on_scanner_key(button(PLUS, true, 1_600));
        assert_eq!(app.scan_config.depth_gain, 3);
        assert_eq!(toast_text(&app), "Scanner button +: Gain 3 · applies when the next scan starts");
        settle(&app);
        assert!(sent.lock().unwrap().is_empty(), "sent during a USB capture: {:?}", sent.lock().unwrap());
        // The ends of the laser range.
        app.scan_config.light = LightSource::CrossLines;
        app.scan_config.laser_exposure_us = Some(4000);
        app.on_scanner_key(button(PLUS, true, 2_000));
        assert_eq!(toast_text(&app), "Scanner button +: Laser exposure 4.00 ms, the highest");

        // Wi-Fi: sent at once; during the preview only kept.
        let (mut app, sent) = capturing_with(CameraControl::Live);
        pop4_lasers(&mut app, CameraControl::Live);
        app.scan_config.light = LightSource::CrossLines;
        assert_eq!(app.step_value_text(crate::scanner_buttons::StepTarget::LaserExposure), "automatic", "the scanner adjusts it until the user does");
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(toast_text(&app), "Scanner button +: Laser exposure 1.20 ms");
        settle(&app);
        assert!(matches!(sent.lock().unwrap()[..], [DeviceParam::LaserExposure(1200)]), "{:?}", sent.lock().unwrap());
        app.capture = Capture::Idle;
        app.on_scanner_key(button(MINUS, true, 2_000));
        assert_eq!(toast_text(&app), "Scanner button −: Laser exposure 0.95 ms · applies when the capture starts");
        settle(&app);
        assert_eq!(sent.lock().unwrap().len(), 1, "nothing sent during the preview");
    }

    /// The Camera View shows the laser rows only while lasers capture: the laser exposure (marked
    /// as the + / − setting), or a read-only Preset row where the scanner offers none; the
    /// summaries name the laser too.
    #[test]
    fn laser_rows_show_in_laser_modes_only() {
        use scancraft_driver::{CameraControl, LightSource};
        let (mut app, _) = capturing_with(CameraControl::NextStart);
        app.capture = Capture::Idle;
        pop4_lasers(&mut app, CameraControl::NextStart);
        let shown = camera_control_texts(&mut app);
        assert!(!shown.iter().any(|t| t.starts_with("Laser")), "Full-field HD: no laser rows: {shown:?}");
        assert!(crate::ui_panels::laser_summary(&app).is_none());
        app.scan_config.light = LightSource::CrossLines;
        let shown = camera_control_texts(&mut app);
        assert!(shown.iter().any(|t| t == "Laser"), "{shown:?}");
        assert!(shown.iter().any(|t| t == "Preset"), "the camera's exposure is preset here: {shown:?}");
        assert!(!shown.iter().any(|t| t == "Gain"), "{shown:?}");
        assert_eq!(crate::ui_panels::laser_summary(&app).as_deref(), Some("0.95 ms"));
        assert!(crate::ui_setup::camera_summary(&app).contains("· laser 0.95 ms ·"), "{}", crate::ui_setup::camera_summary(&app));
        // The laser row carries the + / − mark.
        let (out, tracks) = camera_controls_frame(&mut app);
        let bars = mark_bars(&out, &scancraft_ui::Tokens::get());
        assert_eq!(bars.len(), 1);
        assert!(bars[0].top() <= tracks[0].top() && bars[0].bottom() >= tracks[0].bottom(), "the laser row (the first slider) is marked");
        // A scanner without laser settings: a read-only row.
        app.connection.as_mut().unwrap().capabilities.laser_settings.clear();
        let shown = camera_control_texts(&mut app);
        assert!(shown.iter().any(|t| t == "Laser") && shown.iter().filter(|t| *t == "Preset").count() == 2, "{shown:?}");
        assert_eq!(crate::ui_panels::laser_summary(&app).as_deref(), Some("preset"));
        // A laser power (the simulator) next to exposure and gain: its row is "Laser power" and
        // all the card's sliders keep one track length.
        let (mut app, _) = capturing_with(CameraControl::Live);
        app.capture = Capture::Idle;
        app.scan_config.light = LightSource::CrossLines;
        let shown = camera_control_texts(&mut app);
        assert!(shown.iter().any(|t| t == "Laser power"), "{shown:?}");
        assert_eq!(crate::ui_panels::laser_summary(&app).as_deref(), Some("power 5"));
        let (_, tracks) = camera_controls_frame(&mut app);
        assert_eq!(tracks.len(), 5, "exposure, gain, laser power, near, far: {tracks:?}");
        assert!(tracks.iter().all(|r| (r.width() - tracks[0].width()).abs() < 0.5), "{tracks:?}");
    }

    /// The camera controls drawn headless at the Camera View's width, and their slider tracks.
    fn camera_controls_frame(app: &mut ScanCraftApp) -> (egui::FullOutput, Vec<egui::Rect>) {
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let input = || egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(306.0, 800.0))), ..Default::default() };
        let _ = crate::test_frame::run_ui(&ctx, input(), |ui| crate::ui_panels::camera_controls(app, ui));
        let out = crate::test_frame::run_ui(&ctx, input(), |ui| crate::ui_panels::camera_controls(app, ui));
        let tracks = slider_tracks(&out);
        (out, tracks)
    }

    /// A release of Play does nothing (only the press acts).
    #[test]
    fn scanner_button_release_is_ignored() {
        let (mut app, _keys) = previewing_with_buttons();
        app.setup_seen = true;
        let exposure = app.scan_config.depth_exposure_us;
        app.show_toast("before");
        app.on_scanner_key(button(PLAY, false, 1000));
        app.on_scanner_key(button(PLUS, false, 1100));
        assert_eq!(app.capture, Capture::Idle);
        assert_eq!(toast_text(&app), "before");
        assert_eq!(app.scan_config.depth_exposure_us, exposure);
        app.stop_preview();
    }

    /// Play during the live preview starts a capture as Start Capture does; while the capture
    /// starts a Play is ignored; once it runs Play stops it.
    #[test]
    fn scanner_button_play_starts_and_stops_a_capture() {
        let (mut app, keys) = previewing_with_buttons();
        app.setup_seen = true;
        keys.send(button(PLAY, true, 10_000)).unwrap();
        pump_until(&mut app, "the start", &|a| a.capture != Capture::Idle);
        assert_eq!(app.capture, Capture::Starting);
        assert_eq!(toast_text(&app), "Scanner button: Play · starting the capture");
        assert!(app.continue_pass.is_none(), "a new pass, as Start Capture");
        // Pressed again while the stream starts (after the double-press guard): ignored.
        app.on_scanner_key(button(PLAY, false, 10_100));
        app.on_scanner_key(button(PLAY, true, 12_000));
        assert_eq!(app.capture, Capture::Starting);
        assert_eq!(toast_text(&app), "Scanner button: Play ignored: the capture is still starting");
        pump_until(&mut app, "the capture", &|a| a.capture == Capture::Running);
        // Play during the capture: Stop Capture.
        app.on_scanner_key(button(PLAY, true, 20_000));
        assert_eq!(app.capture, Capture::Stopping);
        assert_eq!(toast_text(&app), "Scanner button: Play · stopping the capture");
        // While it stops: ignored.
        app.on_scanner_key(button(PLAY, true, 22_000));
        assert_eq!(toast_text(&app), "Scanner button: Play ignored: the capture is still stopping");
        pump_until(&mut app, "the stop", &|a| a.capture == Capture::Idle);
        // The preview restarts on its own; a Play while it starts is ignored (timing decides
        // whether it is still starting here: `scanner_button_play_without_a_running_preview_says_why`
        // checks that toast directly).
        if app.preview_starting {
            app.on_scanner_key(button(PLAY, true, 24_000));
            assert_eq!(toast_text(&app), "Scanner button: Play ignored: the live preview is still starting");
            assert_eq!(app.capture, Capture::Idle);
        }
        pump_until(&mut app, "the preview again", &|a| a.previewing);
        app.stop_preview();
    }

    /// A second Play within a second of the first (scanner press times) is ignored: a double
    /// press does not start and stop at once. The guard goes by the scanner's clock.
    #[test]
    fn scanner_button_play_double_press_is_one_press() {
        let (mut app, _keys) = previewing_with_buttons();
        app.setup_seen = true;
        app.on_scanner_key(button(PLAY, true, 5_000));
        assert_eq!(app.capture, Capture::Starting);
        app.on_scanner_key(button(PLAY, false, 5_100));
        app.on_scanner_key(button(PLAY, true, 5_670));
        assert_eq!(toast_text(&app), "Scanner button: Play · starting the capture", "the second press of a double press is not even a toast");
        pump_until(&mut app, "the capture", &|a| a.capture == Capture::Running);
        app.on_scanner_key(button(PLAY, true, 5_900));
        assert_eq!(app.capture, Capture::Running, "still inside the second after the first press");
        // The scanner clock wraps: a press after the wrap is a new press.
        app.last_play_key_ms = Some(u32::MAX - 100);
        app.on_scanner_key(button(PLAY, true, 2_000));
        assert_eq!(app.capture, Capture::Stopping);
        pump_until(&mut app, "the stop", &|a| a.capture == Capture::Idle);
        pump_until(&mut app, "the preview again", &|a| a.previewing);
        app.stop_preview();
    }

    /// When Start Capture would not start (or would open Scan Setup first), Play starts nothing
    /// and the toast gives the reason the Scan card shows.
    #[test]
    fn scanner_button_play_refused_says_why() {
        let (mut app, _keys) = previewing_with_buttons();
        // The first capture of a session: Start Capture opens Scan Setup; Play does not.
        app.on_scanner_key(button(PLAY, true, 1_000));
        assert_eq!(app.capture, Capture::Idle);
        assert!(!app.setup_open, "Play opens no dialog");
        assert_eq!(toast_text(&app), "Scanner button: Play starts nothing: choose the setup first (Start Capture opens Scan Setup)");
        // A setup the scanner cannot start: the card's reason.
        app.setup_seen = true;
        app.scan_config.tracking = scancraft_driver::TrackingMode::Color;
        let why = app.start_blocked().expect("the simulator has no Color tracking");
        app.on_scanner_key(button(PLAY, true, 3_000));
        assert_eq!(app.capture, Capture::Idle);
        assert_eq!(toast_text(&app), format!("Scanner button: Play starts nothing: {why}"));
        // Scan Setup open: Space does nothing behind it, nor does Play.
        app.scan_config.tracking = scancraft_driver::TrackingMode::Marker;
        app.open_setup();
        app.on_scanner_key(button(PLAY, true, 5_000));
        assert_eq!(app.capture, Capture::Idle);
        assert_eq!(toast_text(&app), "Scanner button: Play starts nothing: Scan Setup is open; start from there");
        app.stop_preview();
    }

    /// + and − step the exposure as the Camera View's slider does: sent at once where the link
    /// takes it, kept for the next start over USB, and they stop at the ends of the steps.
    #[test]
    fn scanner_buttons_plus_and_minus_step_the_exposure_and_stop_at_the_ends() {
        use scancraft_driver::DeviceParam;
        let (mut app, sent) = capturing_with(scancraft_driver::CameraControl::Live);
        app.scan_config.depth_exposure_us = 3000;
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(app.scan_config.depth_exposure_us, 4000);
        assert_eq!(toast_text(&app), "Scanner button +: Exposure 4.00 ms");
        assert!(app.scan_config.camera_override && !app.camera_from_preset, "as the slider: the user's value");
        app.on_scanner_key(button(MINUS, true, 1_200));
        app.on_scanner_key(button(MINUS, true, 1_400));
        assert_eq!(app.scan_config.depth_exposure_us, 2000);
        assert_eq!(toast_text(&app), "Scanner button −: Exposure 2.00 ms");
        app.rt.block_on(async { tokio::time::sleep(crate::param_sender::MIN_INTERVAL * 2).await });
        // Coalesced as the slider's (`param_sender.rs`): in order, quick presses may merge, the
        // newest value goes last.
        let got: Vec<u32> = sent.lock().unwrap().iter().filter_map(|p| if let DeviceParam::DepthExposure(us) = p { Some(*us) } else { None }).collect();
        assert!(got.last() == Some(&2000) && got.len() <= 3 && got.windows(2).all(|w| w[0] > w[1]), "{got:?}");
        let sent_so_far = sent.lock().unwrap().len();
        // Held: one step (the release does nothing).
        app.on_scanner_key(button(MINUS, false, 4_400));
        assert_eq!(app.scan_config.depth_exposure_us, 2000);
        // The ends.
        app.scan_config.depth_exposure_us = 20_000;
        app.on_scanner_key(button(PLUS, true, 5_000));
        assert_eq!(app.scan_config.depth_exposure_us, 20_000);
        assert_eq!(toast_text(&app), "Scanner button +: Exposure 20.00 ms, the highest");
        app.scan_config.depth_exposure_us = 100;
        app.on_scanner_key(button(MINUS, true, 5_200));
        assert_eq!(app.scan_config.depth_exposure_us, 100);
        assert_eq!(toast_text(&app), "Scanner button −: Exposure 0.10 ms, the lowest");
        settle(&app);
        assert_eq!(sent.lock().unwrap().len(), sent_so_far, "nothing sent at the ends");
        // A toast that offers a choice keeps it; the step still happens.
        app.scan_config.depth_exposure_us = 3000;
        app.show_choice_toast("Choose Object", ToastAction::ChooseObject(CleanTarget::Pass(1)));
        app.on_scanner_key(button(PLUS, true, 6_000));
        assert_eq!(app.scan_config.depth_exposure_us, 4000);
        assert_eq!(toast_text(&app), "Choose Object");
        assert_eq!(app.toast_action, Some(ToastAction::ChooseObject(CleanTarget::Pass(1))));

        // Over USB (exposure at the next start): kept, not sent, and the toast says when.
        let (mut app, sent) = capturing_with(scancraft_driver::CameraControl::NextStart);
        app.scan_config.depth_exposure_us = 3000;
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(app.scan_config.depth_exposure_us, 4000);
        assert_eq!(toast_text(&app), "Scanner button +: Exposure 4.00 ms · applies when the next scan starts");
        settle(&app);
        assert!(sent.lock().unwrap().is_empty());
        // During the preview the value is for the capture's start.
        app.capture = Capture::Idle;
        app.on_scanner_key(button(MINUS, true, 2_000));
        assert_eq!(toast_text(&app), "Scanner button −: Exposure 3.00 ms · applies when the capture starts");
    }

    /// In a mode that keeps its preset exposure, or where the scanner exposes itself, + and − do
    /// nothing and say so.
    #[test]
    fn scanner_buttons_plus_and_minus_do_nothing_in_a_mode_without_exposure_control() {
        let why = "Over USB, VCSEL keeps its preset exposure and gain.";
        let (mut app, sent) = capturing_with(scancraft_driver::CameraControl::Preset { why: why.into() });
        app.scan_config.depth_exposure_us = 3000;
        app.on_scanner_key(button(MINUS, true, 1_000));
        assert_eq!(app.scan_config.depth_exposure_us, 3000);
        assert_eq!(toast_text(&app), format!("Scanner button − does nothing in this mode: {why}"));
        let (mut app, _) = capturing_with(scancraft_driver::CameraControl::Live);
        app.connection.as_mut().unwrap().capabilities.manual_exposure = false;
        app.scan_config.depth_exposure_us = 3000;
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(app.scan_config.depth_exposure_us, 3000);
        assert_eq!(toast_text(&app), "Scanner button + does nothing in this mode: the scanner sets the exposure itself");
        settle(&app);
        assert!(sent.lock().unwrap().is_empty());
    }

    /// Behind a dialog or question (the close question, Save Project, a file dialog, another
    /// operation) Play starts nothing: the mouse cannot reach Start Capture there either, and a
    /// capture started behind Close Project would run into a project the answer then closes.
    #[test]
    fn scanner_button_play_starts_nothing_behind_a_question() {
        let (mut app, _keys) = previewing_with_buttons();
        app.setup_seen = true;
        let mut at = 1_000;
        let mut press = |app: &mut ScanCraftApp| {
            at += 2_000;
            app.on_scanner_key(button(PLAY, true, at));
            assert_eq!(app.capture, Capture::Idle);
            toast_text(app)
        };
        app.close_prompt = Some(ClosePrompt::Tab);
        assert_eq!(press(&mut app), "Scanner button: Play starts nothing: answer the question on the screen first");
        app.close_prompt = None;
        app.tool = Some(Tool::SaveProject);
        assert_eq!(press(&mut app), "Scanner button: Play starts nothing: answer the question on the screen first");
        app.tool = None;
        app.ai_pack_modal = true;
        assert_eq!(press(&mut app), "Scanner button: Play starts nothing: answer the question on the screen first");
        app.ai_pack_modal = false;
        app.marker_maps.confirm_delete = Some("map".into());
        assert_eq!(press(&mut app), "Scanner button: Play starts nothing: answer the question on the screen first");
        app.marker_maps.confirm_delete = None;
        app.orphan_captures.push((std::path::PathBuf::from("x"), 1));
        assert_eq!(press(&mut app), "Scanner button: Play starts nothing: answer the question on the screen first");
        app.orphan_captures.clear();
        // A refusal of the start itself (an AI model job replacing the engines) also gets a toast,
        // not only the status line.
        app.engine_replacement_pending = true;
        let text = press(&mut app);
        assert_eq!(text, format!("Scanner button: Play starts nothing: {}", app.status));
        assert!(text.contains("AI model job"), "{text}");
        app.engine_replacement_pending = false;
        app.stop_preview();
    }

    /// Play while the live preview starts, or with no preview at all, starts nothing and says why
    /// (set directly: whether the auto-preview is still starting after a stop depends on timing).
    #[test]
    fn scanner_button_play_without_a_running_preview_says_why() {
        let (mut app, _) = capturing_with(scancraft_driver::CameraControl::Live);
        app.capture = Capture::Idle;
        app.setup_seen = true;
        app.previewing = false;
        app.preview_starting = true;
        app.on_scanner_key(button(PLAY, true, 1_000));
        assert_eq!(app.capture, Capture::Idle);
        assert_eq!(toast_text(&app), "Scanner button: Play ignored: the live preview is still starting");
        app.preview_starting = false;
        app.on_scanner_key(button(PLAY, true, 3_000));
        assert_eq!(app.capture, Capture::Idle);
        assert_eq!(toast_text(&app), "Scanner button: Play ignored: the live preview is not running");
    }

    /// A Play that was ignored (the preview still starting) does not start the double-press
    /// window: the retry 500 ms later, once the preview runs, starts the capture.
    #[test]
    fn scanner_button_play_retry_after_an_ignored_press_acts() {
        let (mut app, _keys) = previewing_with_buttons();
        app.setup_seen = true;
        app.previewing = false;
        app.preview_starting = true;
        app.on_scanner_key(button(PLAY, true, 1_000));
        assert_eq!(toast_text(&app), "Scanner button: Play ignored: the live preview is still starting");
        app.preview_starting = false;
        app.previewing = true;
        app.on_scanner_key(button(PLAY, true, 1_500));
        assert_eq!(app.capture, Capture::Starting, "the retry is a new press");
        assert_eq!(toast_text(&app), "Scanner button: Play · starting the capture");
        // Inside the window of the press that started it a Play is dropped as a double press, and
        // a dropped press does not move the window.
        pump_until(&mut app, "the capture", &|a| a.capture == Capture::Running);
        app.on_scanner_key(button(PLAY, true, 2_400));
        assert_eq!(app.capture, Capture::Running, "within 1 s of the press that started it");
        app.on_scanner_key(button(PLAY, true, 2_600));
        assert_eq!(app.capture, Capture::Stopping, "1.1 s after the start: the stop");
        pump_until(&mut app, "the stop", &|a| a.capture == Capture::Idle);
        pump_until(&mut app, "the preview again", &|a| a.previewing);
        app.stop_preview();
    }

    /// Over Wi-Fi the preview stays off after a capture in another light source than Full-field
    /// HD, and the toast says the scanner's Play needs it (no stream: no button reaches the app).
    #[test]
    fn no_preview_after_a_wifi_laser_capture_says_play_needs_it() {
        use scancraft_driver::LightSource;
        let (mut app, _keys) = previewing_with_buttons();
        app.no_auto_preview = false;
        app.stop_preview();
        app.connection.as_mut().unwrap().info.active_transport = DeviceTransport::WiFi { ip: "10.0.0.2".into(), control_port: 80, data_port: 1, imu_port: 2 };
        app.toast = None;
        if !crate::stream_status::wifi_auto_preview_from_env() {
            for light in [LightSource::CrossLines, LightSource::SingleLine, LightSource::VcselRapid, LightSource::HybridHd] {
                app.toast = None;
                app.preview_after_stop(light);
                assert!(!app.preview_starting && !app.previewing, "{light:?}: no preview over Wi-Fi");
                assert_eq!(toast_text(&app), WIFI_PREVIEW_OFF_HINT, "{light:?}");
            }
        }
        app.toast = None;
        app.preview_after_stop(LightSource::FullFieldHd);
        assert!(app.preview_starting || app.previewing, "after Full-field HD the preview starts");
        assert_ne!(toast_text(&app), WIFI_PREVIEW_OFF_HINT);
        pump_until(&mut app, "the preview", &|a| a.previewing);
        app.stop_preview();
    }

    /// During a capture + / − go by the light source that runs: Continue This Pass runs on the
    /// pass's light, not the one the card shows.
    #[test]
    fn scanner_buttons_plus_and_minus_follow_the_running_light_source() {
        let why = "Over USB, VCSEL keeps its preset exposure and gain.";
        let (mut app, _) = capturing_with(scancraft_driver::CameraControl::NextStart);
        app.connection.as_mut().unwrap().capabilities.camera_control.push((scancraft_driver::LightSource::VcselRapid, scancraft_driver::CameraControl::Preset { why: why.into() }));
        add_pass(&mut app, 1, AlignState::Reference);
        app.passes[0].meta.scan_config.light = scancraft_driver::LightSource::FullFieldHd;
        // The card shows VCSEL; the capture continues the Full-field pass (its mode kept from
        // the start, as `ScanStarted` keeps it: the continue choice is used up by then).
        app.scan_config.light = scancraft_driver::LightSource::VcselRapid;
        app.capture_mode = Some((scancraft_driver::LightSource::FullFieldHd, app.scan_config.tracking));
        app.scan_config.depth_exposure_us = 3000;
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(app.scan_config.depth_exposure_us, 4000);
        assert_eq!(toast_text(&app), "Scanner button +: Exposure 4.00 ms · applies when the next scan starts");
        // In the preview the card's light counts.
        app.capture = Capture::Idle;
        app.capture_mode = None;
        app.on_scanner_key(button(PLUS, true, 3_000));
        assert_eq!(app.scan_config.depth_exposure_us, 4000);
        assert_eq!(toast_text(&app), format!("Scanner button + does nothing in this mode: {why}"));
    }

    /// The real Continue This Pass flow: once the capture runs (the continue choice used up by
    /// `ScanStarted`), + / −, M and the Camera View still go by the pass's mode, not the card's.
    #[test]
    fn continued_capture_keeps_the_pass_mode_for_the_scanner_buttons_once_it_runs() {
        use crate::scanner_buttons::StepTarget;
        use scancraft_driver::LightSource;
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion::default());
        let config = ScanConfig { turntable_mode: scancraft_driver::TurntableMode::HandheldFreeform, tracking: scancraft_driver::TrackingMode::Feature, color_texture: false, ..ScanConfig::default() };
        let id = capture_pass(&mut app, config, 5);
        assert_eq!(app.passes.iter().find(|p| p.id == id).unwrap().meta.scan_config.light, LightSource::FullFieldHd);
        // The card moves to Cross Lines (the simulator offers a laser power there).
        app.scan_config.light = LightSource::CrossLines;
        app.continue_scan(id);
        pump(&mut app, Duration::from_secs(60), "Continue Pass", &|a| a.capture == Capture::Running);
        assert!(app.continue_pass.is_none(), "used up by the start, as in the real flow");
        assert_eq!(app.settings_light(), LightSource::FullFieldHd);
        assert_eq!(app.step_targets(), vec![StepTarget::Exposure, StepTarget::Gain], "no laser setting in a Full-field capture");
        assert_eq!(app.step_target(), Some(StepTarget::Exposure));
        assert!(crate::ui_panels::laser_summary(&app).is_none());
        app.scan_config.depth_exposure_us = 3000;
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(app.scan_config.depth_exposure_us, 4000);
        assert_eq!(app.scan_config.laser_power, 5, "the card's laser was not stepped");
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        assert!(app.capture_mode.is_none());
        assert_eq!(app.settings_light(), LightSource::CrossLines, "idle: the card's mode again");
    }

    /// Cross Lines + Color (the POP 4's lines + dots stream) on Wi-Fi: the laser exposure is not
    /// sent into the running stream (it applies at the next start) and is never called automatic
    /// (that stream has no automatic laser exposure); Cross Lines + Marker on Wi-Fi is.
    #[test]
    fn cross_lines_with_color_keeps_the_laser_exposure_for_the_next_start_and_is_not_automatic() {
        use crate::scanner_buttons::StepTarget;
        use scancraft_driver::{CameraControl, LightSource, TrackingMode};
        let (mut app, sent) = capturing_with(CameraControl::Live);
        pop4_lasers(&mut app, CameraControl::Live);
        app.scan_config.light = LightSource::CrossLines;
        app.scan_config.tracking = TrackingMode::Color;
        assert!(!app.laser_exposure_automatic());
        assert_eq!(app.step_value_text(StepTarget::LaserExposure), "0.95 ms", "the preset value, not \"automatic\"");
        assert_eq!(crate::ui_panels::laser_summary(&app).as_deref(), Some("0.95 ms"));
        assert!(!camera_control_texts(&mut app).iter().any(|t| t.contains("Adjusted by the scanner")));
        app.on_scanner_key(button(M_KEY, true, 900));
        assert_eq!(toast_text(&app), "Scanner button M · +/− now change: Laser exposure (0.95 ms) · the only setting in this mode");
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(app.scan_config.laser_exposure_us, Some(1200));
        assert_eq!(toast_text(&app), "Scanner button +: Laser exposure 1.20 ms · applies when the next scan starts");
        settle(&app);
        assert!(sent.lock().unwrap().is_empty(), "sent into the lines + dots stream: {:?}", sent.lock().unwrap());
        // Cross Lines + Marker on Wi-Fi: the plain laser stream adjusts it and takes it live.
        app.scan_config.laser_exposure_us = None;
        app.scan_config.tracking = TrackingMode::Marker;
        assert!(app.laser_exposure_automatic());
        assert_eq!(app.step_value_text(StepTarget::LaserExposure), "automatic");
    }

    /// While the automatic laser exposure runs, the Camera View shows and + / − step from the
    /// value the stream holds now (the driver's `laser_exposure_now`), not the preset's 950 µs.
    #[test]
    fn plus_minus_step_the_automatic_laser_exposure_from_the_value_the_scanner_holds() {
        use scancraft_driver::{CameraControl, LightSource, TrackingMode};
        let (mut app, _) = capturing_with(CameraControl::Live);
        pop4_lasers(&mut app, CameraControl::Live);
        app.scan_config.light = LightSource::CrossLines;
        app.scan_config.tracking = TrackingMode::Marker;
        *app.connection.as_ref().unwrap().device.try_lock().unwrap() = Box::new(LaserNow(1300));
        assert_eq!(app.laser_exposure_shown(), 1300);
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(app.scan_config.laser_exposure_us, Some(1500), "up from 1.3 ms, not from the preset's 0.95 ms");
        // In the preview there is no running value: the preset's.
        app.capture = Capture::Idle;
        app.scan_config.laser_exposure_us = None;
        assert_eq!(app.laser_exposure_shown(), 950);
    }

    /// A device whose running laser stream holds the given µs (automatic laser exposure); only
    /// `laser_exposure_now` and the quick calls are used.
    struct LaserNow(u32);

    #[async_trait::async_trait]
    impl scancraft_driver::ScannerDevice for LaserNow {
        fn info(&self) -> &scancraft_driver::DeviceInfo {
            unimplemented!()
        }
        fn capabilities(&self) -> &scancraft_driver::ScannerCapabilities {
            unimplemented!()
        }
        async fn start_preview(&mut self) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::PreviewFrame>, scancraft_driver::DriverError> {
            unimplemented!()
        }
        async fn stop_preview(&mut self) -> Result<(), scancraft_driver::DriverError> {
            Ok(())
        }
        async fn start_scan(&mut self, _: &ScanConfig) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::SensorFrame>, scancraft_driver::DriverError> {
            unimplemented!()
        }
        async fn pause_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            Ok(())
        }
        async fn resume_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            Ok(())
        }
        async fn stop_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            Ok(())
        }
        fn imu_stream(&mut self) -> Option<tokio::sync::broadcast::Receiver<scancraft_core::ImuSample>> {
            None
        }
        async fn set_parameter(&mut self, _: scancraft_driver::DeviceParam) -> Result<(), scancraft_driver::DriverError> {
            Ok(())
        }
        async fn disconnect(&mut self) -> Result<(), scancraft_driver::DriverError> {
            Ok(())
        }
        fn laser_exposure_now(&self) -> Option<u32> {
            Some(self.0)
        }
    }

    /// Reset during a Wi-Fi laser capture that took the user's laser exposure live: the scanner
    /// keeps that value (its automatic laser exposure is off to the end of the capture), so Reset
    /// leaves it, is disabled where it would only reset the laser, and the panel never says
    /// "automatic" again during that capture. Over USB and while idle Reset goes back as before.
    #[test]
    fn reset_during_a_wifi_laser_capture_keeps_the_laser_exposure_the_scanner_holds() {
        use crate::scanner_buttons::StepTarget;
        use scancraft_driver::{CameraControl, LightSource, TrackingMode};
        let (mut app, _) = capturing_with(CameraControl::Live);
        pop4_lasers(&mut app, CameraControl::Live);
        app.scan_config.light = LightSource::CrossLines;
        app.scan_config.tracking = TrackingMode::Marker;
        app.on_scanner_key(button(PLUS, true, 1_000));
        assert_eq!(app.scan_config.laser_exposure_us, Some(1200));
        assert!(app.laser_reset_blocked().is_some());
        let shown = camera_control_texts(&mut app);
        assert!(shown.iter().any(|t| t == "Changed from the preset."), "{shown:?}");
        app.reset_to_preset();
        assert_eq!(app.scan_config.laser_exposure_us, Some(1200), "the scanner still holds it");
        assert!(!app.laser_exposure_automatic());
        assert_eq!(app.step_value_text(StepTarget::LaserExposure), "1.20 ms");
        // Idle: Reset goes back to the preset (and the automatic laser exposure of the next capture).
        app.capture = Capture::Idle;
        assert!(app.laser_reset_blocked().is_none());
        app.reset_to_preset();
        assert_eq!(app.scan_config.laser_exposure_us, None);
        // Over USB nothing went out live: Reset during the capture only changes the next start.
        let (mut app, _) = capturing_with(CameraControl::NextStart);
        pop4_lasers(&mut app, CameraControl::NextStart);
        app.scan_config.light = LightSource::CrossLines;
        app.scan_config.laser_exposure_us = Some(1200);
        assert!(app.laser_reset_blocked().is_none());
        app.reset_to_preset();
        assert_eq!(app.scan_config.laser_exposure_us, None);
    }

    #[test]
    fn mock_capture_with_color_populates_rgb_keyframes_by_default() {
        let mut app = app();
        app.connect_mock();
        let t0 = Instant::now();
        while app.connection.is_none() && t0.elapsed() < Duration::from_secs(60) {
            app.poll_device_events();
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(app.scan_config.color_texture, "RGB-capable scanner should default color_texture to true");
        app.start_scan();
        let t0 = Instant::now();
        while app.passes.first().is_none_or(|p| p.rgb_keyframes.is_empty()) && t0.elapsed() < Duration::from_secs(60) {
            app.poll_device_events();
            app.poll_updates(&egui::Context::default());
            std::thread::sleep(Duration::from_millis(10));
        }
        let rgb_count = app.passes.first().map(|p| p.rgb_keyframes.len()).unwrap_or(0);
        app.stop_scan();
        let t0 = Instant::now();
        while app.capture != Capture::Idle && t0.elapsed() < Duration::from_secs(60) {
            app.poll_device_events();
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(rgb_count > 0, "expected captured RGB keyframes on MockDevice");
    }

    #[test]
    fn continue_pass_merges_the_capture_map_into_the_pass_marker_list() {
        let mut app = app();
        app.connect_mock();
        let wait = |app: &mut ScanCraftApp, done: &dyn Fn(&ScanCraftApp) -> bool, what: &str| {
            let t0 = Instant::now();
            while !done(app) {
                assert!(t0.elapsed() < Duration::from_secs(60), "timed out waiting for {what}");
                app.poll_device_events();
                app.poll_updates(&egui::Context::default());
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        wait(&mut app, &|a| a.connection.is_some(), "the simulator");
        app.start_scan();
        // A pass that fused nothing is dropped when the capture stops.
        wait(&mut app, &|a| a.passes.first().is_some_and(|p| p.layer.len() > 0), "the first capture's points");
        app.stop_scan();
        wait(&mut app, &|a| a.capture == Capture::Idle, "the first capture to stop");
        let id = app.passes[0].id;
        // The pass's map as saved (or from the first capture of this session).
        let saved = [[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [0.0, 20.0, 0.0]];
        app.passes[0].markers = saved.iter().map(|c| PassMarker::tracked(*c, false)).collect();
        app.continue_scan(id);
        wait(&mut app, &|a| a.capture == Capture::Running, "Continue Pass");
        assert_eq!(app.active_pass, Some(id));
        // The new capture's tracker has triangulated two markers: one already in the map (1 mm
        // off, matched this frame) and a new one.
        app.apply_capture_marker_map(&[([20.0, 1.0, 0.0], true), ([40.0, 40.0, 0.0], false)]);
        let markers = &app.passes[0].markers;
        assert_eq!(markers.len(), 4, "{markers:?}");
        assert_eq!(markers[..3].iter().map(|m| m.centre.to_array()).collect::<Vec<_>>(), saved.to_vec(), "the saved markers are kept as they were");
        assert_eq!(markers.iter().map(|m| m.matched).collect::<Vec<_>>(), vec![false, true, false, false]);
        assert_eq!(markers[3].centre, glam::Vec3::new(40.0, 40.0, 0.0));
        // A later frame with a larger tracker map still merges into the map the pass started with.
        app.apply_capture_marker_map(&[([20.0, 1.0, 0.0], false), ([40.0, 40.0, 0.0], true), ([0.0, 40.0, 0.0], true)]);
        assert_eq!(app.passes[0].markers.len(), 5);
        app.stop_scan();
        wait(&mut app, &|a| a.capture == Capture::Idle, "Continue Pass to stop");
        assert_eq!(app.passes[0].markers.len(), 5);
        assert!(app.passes[0].markers.iter().all(|m| !m.matched));
    }

    #[test]
    fn merged_marker_maps_keep_the_base_and_add_only_new_stickers() {
        let base = vec![PassMarker { centre: glam::Vec3::new(1.0, 2.0, 3.0), normal: Some(glam::Vec3::Z), radius_mm: Some(3.05), matched: false }];
        // Within SAME_MARKER_MM: the same sticker (the listed one with its normal is kept).
        let merged = PassMarker::merged(&base, &[([1.0, 2.0, 5.5], true)]);
        assert_eq!(merged, vec![PassMarker { matched: true, ..base[0] }]);
        // Farther: another sticker.
        assert_eq!(PassMarker::merged(&base, &[([1.0, 2.0, 7.0], true)]).len(), 2);
        // A first capture (no base) takes the tracker's map as it is.
        assert_eq!(PassMarker::merged(&[], &[([0.0; 3], true), ([1.0, 0.0, 0.0], false)]).len(), 2);
    }

    #[test]
    #[ignore = "requires SAM 2.1 models + ONNX Runtime DirectML/CPU binaries in SCANCRAFT_SAM2_DIR / SCANCRAFT_ORT_DIR or %LOCALAPPDATA%/ScanCraft/ai"]
    fn ai_segment_live_workflow_on_sam21() {
        let mut app = app();
        app.refresh_ai_status();
        assert!(app.ai_status.ready, "AI Pack must be installed and verified: {:?}", app.ai_status);
        let total = table_and_block().len();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        // Synthetic RGB keyframes aligned to the block standing at z > 0 along optical axis (+Y = 0..200 mm).
        let cam = Arc::new(scancraft_core::ColorCamera {
            width: 128,
            height: 128,
            intrinsics: scancraft_core::PinholeIntrinsics { fx: 160.0, fy: 160.0, cx: 64.0, cy: 64.0 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: glam::Vec3::ZERO,
        });
        let pose = scancraft_align::rigid(glam::Quat::IDENTITY, glam::Vec3::new(0.0, -200.0, 20.0));
        let mut kfs = Vec::new();
        for i in 0..2u64 {
            let mut rgb_data = vec![30u8; 128 * 128 * 3];
            for y in 44..84 {
                for x in 44..84 {
                    let off = (y * 128 + x) * 3;
                    rgb_data[off] = 220;
                    rgb_data[off + 1] = 110;
                    rgb_data[off + 2] = 70;
                }
            }
            let frame = scancraft_core::ColorFrame {
                image: scancraft_core::RgbImage { width: 128, height: 128, channels: 3, data: rgb_data },
                jpeg: None,
                timestamp_ms: i * 100,
                camera: Some(cam.clone()),
            };
            kfs.push(scancraft_color::RgbKeyframe::new(i, &frame, cam.clone(), pose, 50.0, i).unwrap());
        }
        app.passes[0].rgb_keyframes = kfs;
        app.open_tool(Tool::AiSegment);
        assert_eq!(app.tool, Some(Tool::AiSegment));
        app.add_ai_pick(crate::ai_segment::ImagePick { x: 64.0, y: 64.0, positive: true });
        finish_job(&mut app);
        assert!(app.ai_picking.as_ref().unwrap().current_mask().is_some());
        app.propagate_ai_segment();
        finish_job(&mut app);
        let kept_preview = app.ai_picking.as_ref().unwrap().kept_count();
        assert!(kept_preview > 0 && kept_preview < total, "kept_preview={kept_preview}, total={total}");
        app.run_tool(Tool::AiSegment);
        assert!(app.passes[0].is_cleaned());
        assert_eq!(app.passes[0].layer.len(), kept_preview);
        assert!(app.tool.is_none() && app.ai_picking.is_none());
        app.undo();
        assert!(!app.passes[0].is_cleaned() && app.passes[0].layer.len() == total);
    }

    #[test]
    fn ai_segment_queues_clicks_while_busy_and_seeds_from_live_masks() {
        let mut app = app();
        app.ai_status = ai_ready();
        let cam = Arc::new(scancraft_core::ColorCamera {
            width: 64,
            height: 64,
            intrinsics: scancraft_core::PinholeIntrinsics { fx: 80.0, fy: 80.0, cx: 32.0, cy: 32.0 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: glam::Vec3::ZERO,
        });
        let rgb = scancraft_core::RgbImage { width: 64, height: 64, channels: 3, data: vec![120; 64 * 64 * 3] };
        let frame = scancraft_core::ColorFrame { image: rgb, jpeg: None, timestamp_ms: 100, camera: Some(cam.clone()) };
        let mut pts = Vec::new();
        for i in 0..5u64 {
            pts.push(Point3D::new([i as f32, 200.0, 0.0]));
        }
        let mut kfs = Vec::new();
        for i in 0..3u64 {
            let mut f = frame.clone();
            f.timestamp_ms = (i + 1) * 100;
            kfs.push(scancraft_color::RgbKeyframe::new(i + 1, &f, cam.clone(), scancraft_core::Transform::default(), 50.0, i + 1).unwrap());
        }
        add_fixed_pass(&mut app, 1, pts, Transform::default());
        app.passes[0].rgb_keyframes = kfs;
        let log = crate::capture::CaptureLog::shared();
        log.lock().unwrap().live_masks.push(scancraft_io::live_mask::LiveMaskEvent::Prompt {
            segment: 0,
            frame_index: 2,
            timestamp_ms: 210,
            kind: scancraft_io::live_mask::PromptKind::Include,
            coords: [0.5, 0.5, 0.0, 0.0],
        });
        app.passes[0].meta.capture = Some(log);
        app.selection = Some(Node::Pass(1));
        assert!(app.start_ai_picking());
        // Seeded at keyframe 1 (timestamp 200 closest to 210).
        {
            let ai = app.ai_picking.as_ref().unwrap();
            assert_eq!(ai.selected, 1);
            assert_eq!(ai.prompts[1].len(), 1);
        }
        // Opening spawned an evaluation job so `app.busy` is set; clicking while busy queues instead of dropping!
        app.add_ai_pick(crate::ai_segment::ImagePick { x: 10.0, y: 10.0, positive: false });
        let ai = app.ai_picking.as_mut().unwrap();
        assert_eq!(ai.prompts[1].len(), 2, "click while busy must be recorded, not dropped");
        assert_eq!(ai.pending_reprompt, Some(1));
        // Background decoding completes cleanly when drained.
        let t0 = Instant::now();
        while ai.decoded_count() < ai.keyframe_count() && t0.elapsed() < Duration::from_secs(5) {
            let _ = ai.drain_decoded();
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(ai.decoded_count(), ai.keyframe_count());
    }

    #[test]
    fn opened_project_with_rgb_keyframes_rebuilds_for_ai_segment() {
        let dir = temp_dir("ai_scene_open").join("desk-scene");
        let bp = scancraft_core::BackProjection::new(150.0, 420.0);
        let mut pts = Vec::new();
        let mut kfs = Vec::new();
        for i in 0..3u64 {
            let yaw = (i as f32) * 0.4;
            let frame = scancraft_driver::mock::MockDevice::render_synthetic_frame(160, 128, yaw, i * 100);
            let cam = frame.color.camera.clone().unwrap();
            let cloud = frame.depth.to_point_cloud_with(&bp);
            let mat = frame.sensor_pose.to_mat4();
            for mut p in cloud.points {
                p.position = mat.transform_point3(Vec3::from(p.position)).to_array();
                p.normal = (frame.sensor_pose.rotation * Vec3::from(p.normal)).normalize_or_zero().to_array();
                pts.push(p);
            }
            kfs.push(scancraft_color::RgbKeyframe::new(i, &frame.color, cam, frame.sensor_pose, 80.0, i).unwrap());
        }
        let fused = scancraft_fusion::VoxelFilter::new(1.5).filter(&PointCloud::from_points(pts));
        let pass = crate::project::StoredPass {
            id: 1,
            name: "Desk Scene".into(),
            frames: 3,
            visible: true,
            meta: crate::project::PassMeta {
                alignment: AlignState::Reference,
                origin: crate::project::PassOrigin::File { source: "synthetic-desk-scene".into() },
                ..crate::project::PassMeta::new(scancraft_driver::ScanConfig::default(), None, PassStart::Moved)
            },
            keyframes: Vec::new(),
            surface: Some(Arc::new(fused)),
            edit: None,
            rgb_keyframes: kfs,
            mask: None,
            markers: Vec::new(),
        };
        let stored = crate::project::StoredProject {
            name: "desk-scene".into(),
            reference: Some(1),
            next_pass_id: 2,
            passes: vec![pass],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        crate::project::save(&dir, &stored).unwrap();

        let mut app = app();
        app.open_project(dir.clone());
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 1);
        assert!(app.passes[0].is_fixed());
        assert_eq!(app.passes[0].rgb_keyframes.len(), 3);
        let input = Arc::new(app.passes[0].source().editable().unwrap());
        let picking = crate::ai_segment::AiPicking::from_pass(
            app.passes[0].id,
            app.passes[0].name.clone(),
            input,
            app.passes[0].meta.transform,
            &app.passes[0].rgb_keyframes,
        )
        .unwrap();
        assert_eq!(picking.keyframe_count(), 3);
        let _ = std::fs::remove_dir_all(dir.parent().unwrap());
    }

    #[test]
    #[ignore = "requires SAM 2.1 models + ONNX Runtime DirectML/CPU binaries"]
    fn sam21_isolates_vase_in_multi_object_desk_scene() {
        let dir = temp_dir("ai_scene_sam21").join("desk-scene");
        let bp = scancraft_core::BackProjection::new(150.0, 420.0);
        let mut pts = Vec::new();
        let mut kfs = Vec::new();
        let views = 18usize;
        for i in 0..views {
            let yaw = (i as f32) * std::f32::consts::TAU / (views as f32);
            let frame = scancraft_driver::mock::MockDevice::render_synthetic_frame(640, 512, yaw, (i as u64) * 100);
            let cam = frame.color.camera.clone().unwrap();
            let cloud = frame.depth.to_point_cloud_with(&bp);
            let mat = frame.sensor_pose.to_mat4();
            for mut p in cloud.points {
                p.position = mat.transform_point3(Vec3::from(p.position)).to_array();
                p.normal = (frame.sensor_pose.rotation * Vec3::from(p.normal)).normalize_or_zero().to_array();
                pts.push(p);
            }
            kfs.push(scancraft_color::RgbKeyframe::new(i as u64, &frame.color, cam, frame.sensor_pose, 80.0, i as u64).unwrap());
        }
        let fused = scancraft_fusion::VoxelFilter::new(1.0).filter(&PointCloud::from_points(pts));
        let pass = crate::project::StoredPass {
            id: 1,
            name: "Desk Scene".into(),
            frames: views as u64,
            visible: true,
            meta: crate::project::PassMeta {
                alignment: AlignState::Reference,
                origin: crate::project::PassOrigin::File { source: "synthetic-desk-scene".into() },
                ..crate::project::PassMeta::new(scancraft_driver::ScanConfig::default(), None, PassStart::Moved)
            },
            keyframes: Vec::new(),
            surface: Some(Arc::new(fused)),
            edit: None,
            rgb_keyframes: kfs,
            mask: None,
            markers: Vec::new(),
        };
        crate::project::save(
            &dir,
            &crate::project::StoredProject {
                name: "desk-scene".into(),
                reference: Some(1),
                next_pass_id: 2,
                passes: vec![pass],
                merged: None,
                merged_table_cut: None,
                cleaned: None,
                mesh: None,
                settings: serde_json::json!({}),
                notes: String::new(),
            },
        )
        .unwrap();

        let mut app = app();
        app.refresh_ai_status();
        assert!(app.ai_status.ready, "AI Pack must be installed: {:?}", app.ai_status);
        app.open_project(dir.clone());
        finish_job(&mut app);

        let total = app.passes[0].layer.len();
        let (px, _) = app.passes[0].rgb_keyframes[0].project_world(Vec3::new(0.0, -30.0, 55.0)).unwrap();
        app.open_tool(Tool::AiSegment);
        app.add_ai_pick(crate::ai_segment::ImagePick { x: px.x, y: px.y, positive: true });
        finish_job(&mut app);
        app.propagate_ai_segment();
        finish_job(&mut app);
        app.run_tool(Tool::AiSegment);

        let kept = &app.passes[0].layer.cloud.points;
        let canister_hits = kept.iter().filter(|p| (p.position[0] - 66.0).hypot(p.position[1] - 14.0) < 22.0 && p.position[2] > 5.0).count();
        let block_hits = kept.iter().filter(|p| (p.position[0] + 62.0).hypot(p.position[1] + 14.0) < 22.0 && p.position[2] > 5.0).count();
        let turntable_hits = kept.iter().filter(|p| p.position[2].abs() < 2.0 && p.position[0].hypot(p.position[1]) > 48.0).count();
        eprintln!(
            "SAM 2.1 desk scene: kept={} / {} (canister_hits={canister_hits}, block_hits={block_hits}, turntable_hits={turntable_hits})",
            kept.len(),
            total
        );
        assert!(kept.len() > 20_000 && kept.len() < total / 2, "kept {} of {total}", kept.len());
        assert!(canister_hits < 50, "cobalt canister leaked {canister_hits} pts");
        assert!(block_hits < 500, "sage block leaked {block_hits} pts");
        assert!(turntable_hits < 50, "turntable leaked {turntable_hits} pts");
        let _ = std::fs::remove_dir_all(dir.parent().unwrap());
    }

    // ------------------------------------------------------------------ orientation

    /// A rigid `Transform` from a rotation and a translation.
    fn rt(rotation: glam::Quat, translation: Vec3) -> Transform {
        Transform { rotation, translation, ..Transform::default() }
    }

    /// The two transforms agree up to f32 noise.
    fn same_transform(a: Transform, b: Transform, eps: f32) -> bool {
        (a.to_mat4() - b.to_mat4()).to_cols_array().iter().map(|v| v.abs()).fold(0.0, f32::max) < eps
    }

    /// Surface samples (`spacing` apart) of a box with `half` extents centred on the origin,
    /// placed by `t`.
    fn box_points(half: Vec3, spacing: f32, t: Transform) -> Vec<Point3D> {
        let mut out = Vec::new();
        for axis in 0..3 {
            let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
            let nu = ((half[u] * 2.0 / spacing) as usize).max(1) + 1;
            let nv = ((half[v] * 2.0 / spacing) as usize).max(1) + 1;
            for sign in [-1.0f32, 1.0] {
                let mut n = Vec3::ZERO;
                n[axis] = sign;
                for i in 0..nu {
                    for j in 0..nv {
                        let mut p = Vec3::ZERO;
                        p[axis] = sign * half[axis];
                        p[u] = -half[u] + i as f32 * (2.0 * half[u] / (nu - 1) as f32);
                        p[v] = -half[v] + j as f32 * (2.0 * half[v] / (nv - 1) as f32);
                        out.push(Point3D { position: t.transform_point3(p).to_array(), normal: t.transform_vector3(n).to_array(), ..Point3D::new([0.0; 3]) });
                    }
                }
            }
        }
        out
    }

    /// The lateral surface of a cylinder of radius `r` running `z0..z1` on +Z, placed by `t`.
    fn cylinder_points(r: f32, z0: f32, z1: f32, spacing: f32, t: Transform) -> Vec<Point3D> {
        let mut out = Vec::new();
        let na = ((std::f32::consts::TAU * r / spacing) as usize).max(12);
        let nz = (((z1 - z0) / spacing) as usize).max(2);
        for i in 0..na {
            let a = i as f32 * std::f32::consts::TAU / na as f32;
            let n = Vec3::new(a.cos(), a.sin(), 0.0);
            for j in 0..=nz {
                let p = Vec3::new(r * a.cos(), r * a.sin(), z0 + (z1 - z0) * j as f32 / nz as f32);
                out.push(Point3D { position: t.transform_point3(p).to_array(), normal: t.transform_vector3(n).to_array(), ..Point3D::new([0.0; 3]) });
            }
        }
        out
    }

    #[test]
    fn moving_the_project_frame_moves_everything_placed_and_undoes() {
        let mut app = app();
        add_pass(&mut app, 1, AlignState::Reference);
        add_pass(&mut app, 2, AlignState::aligned(AlignMethod::Auto, None));
        add_pass(&mut app, 3, AlignState::Unaligned);
        // Pass 2 has a non-identity transform; its layer is placed by it as alignments leave it.
        let t2 = rt(glam::Quat::from_rotation_y(0.4), Vec3::new(1.0, 2.0, 3.0));
        app.passes[1].meta.transform = t2;
        let placed2 = PointCloud::from_points(crate::project::place(app.passes[1].layer.cloud.points.clone(), &t2));
        let g = app.generation();
        app.passes[1].layer = CloudLayer::new(placed2, g);
        // The unaligned pass keeps its own frame even when its transform is not identity.
        let t3 = rt(glam::Quat::IDENTITY, Vec3::new(9.0, 9.0, 9.0));
        app.passes[2].meta.transform = t3;
        let g = app.generation();
        app.merged = Some(MergedLayer::new(PointCloud::from_points(vec![Point3D::new([1.0, 1.0, 1.0])]), g, vec![1, 2], "test".into()));
        let mut mesh = Mesh::default();
        mesh.vertices = vec![Point3D::new([2.0, 2.0, 2.0]), Point3D::new([4.0, 2.0, 2.0]), Point3D::new([2.0, 4.0, 2.0])];
        let analysis = Mesher::analyze(&mesh);
        app.mesh = Some(MeshLayer::new(mesh, analysis, app.generation()));

        let t = rt(glam::Quat::from_rotation_z(0.6), Vec3::new(5.0, -3.0, 2.0));
        let p0 = app.passes[0].layer.cloud.points[0].position;
        let p2 = app.passes[1].layer.cloud.points[0].position;
        let p3 = app.passes[2].layer.cloud.points[0].position;
        let old: Vec<Transform> = app.passes.iter().map(|p| p.meta.transform).collect();
        // The pass-to-pass transform before the move.
        let rel_before = scancraft_align::compose(&old[1].inverse(), &old[0]);
        app.move_project_frame(t, "orient the project");

        let want0 = scancraft_align::compose(&t, &old[0]);
        let want1 = scancraft_align::compose(&t, &old[1]);
        assert_eq!(app.passes[0].meta.transform, want0);
        assert_eq!(app.passes[1].meta.transform, want1);
        assert!(same_transform(scancraft_align::compose(&want1.inverse(), &want0), rel_before, 1e-4), "the relative transform changed");
        assert_eq!(app.passes[2].meta.transform, t3, "the unaligned pass moved");
        let moved0 = Vec3::from(app.passes[0].layer.cloud.points[0].position);
        let moved2 = Vec3::from(app.passes[1].layer.cloud.points[0].position);
        assert!((moved0 - t.transform_point3(Vec3::from(p0))).length() < 1e-4);
        assert!((moved2 - t.transform_point3(Vec3::from(p2))).length() < 1e-4);
        assert_eq!(app.passes[2].layer.cloud.points[0].position, p3, "the unaligned pass's layer moved");
        let merged = app.merged.as_ref().expect("the merged model is kept");
        assert!((Vec3::from(merged.layer.cloud.points[0].position) - t.transform_point3(Vec3::new(1.0, 1.0, 1.0))).length() < 1e-4);
        let mesh = app.mesh.as_ref().expect("the mesh is kept");
        assert!((Vec3::from(mesh.mesh.vertices[0].position) - t.transform_point3(Vec3::new(2.0, 2.0, 2.0))).length() < 1e-4);

        app.undo();
        assert_eq!(app.passes[0].meta.transform, old[0]);
        assert_eq!(app.passes[1].meta.transform, old[1]);
        assert_eq!(app.passes[0].layer.cloud.points[0].position, p0);
        assert_eq!(app.passes[2].layer.cloud.points[0].position, p3);
        assert_eq!(app.merged.as_ref().unwrap().layer.cloud.points[0].position, [1.0, 1.0, 1.0]);
        assert_eq!(app.mesh.as_ref().unwrap().mesh.vertices[0].position, [2.0, 2.0, 2.0]);
        app.redo();
        assert_eq!(app.passes[0].meta.transform, want0);
        assert_eq!(app.passes[1].meta.transform, want1);
    }

    /// The app with one reference pass showing a tilted box with a cylinder standing on it.
    fn box_and_cylinder_app() -> (ScanCraftApp, Transform) {
        let mut app = app();
        add_pass(&mut app, 1, AlignState::Reference);
        let tilt = rt(glam::Quat::from_rotation_y(0.5) * glam::Quat::from_rotation_x(0.35), Vec3::new(3.0, -2.0, 7.0));
        let mut points = box_points(Vec3::new(30.0, 30.0, 15.0), 1.0, tilt);
        points.extend(cylinder_points(8.0, 15.0, 40.0, 0.9, tilt));
        let g = app.generation();
        app.passes[0].layer = CloudLayer::new(PointCloud::from_points(points), g);
        (app, tilt)
    }

    #[test]
    fn auto_orient_is_blocked_without_points_and_with_an_open_proposal() {
        let mut app = app();
        assert_eq!(app.orient_blocked(), Some("No points to orient: scan or import first"));
        add_pass(&mut app, 1, AlignState::Reference);
        assert_eq!(app.orient_blocked(), None);
        let g = app.generation();
        app.align_preview = Some(AlignPreview {
            pass: 1,
            method: AlignMethod::Auto,
            alignment: Alignment { transform: Transform::default(), quality: Quality::NONE },
            check: None,
            placements: Vec::new(),
            shown: 0,
            layer: CloudLayer::new(PointCloud::new(), g),
        });
        assert_eq!(app.orient_blocked(), Some("Accept or reject the proposed alignment first"));
    }

    #[test]
    fn auto_orient_proposes_reject_keeps_and_accept_squares_the_box() {
        let mut app = app();
        add_pass(&mut app, 1, AlignState::Reference);
        let tilt = rt(glam::Quat::from_rotation_y(0.6) * glam::Quat::from_rotation_x(0.35), Vec3::new(3.0, -2.0, 7.0));
        let g = app.generation();
        app.passes[0].layer = CloudLayer::new(PointCloud::from_points(box_points(Vec3::new(40.0, 25.0, 15.0), 1.2, tilt)), g);

        app.auto_orient();
        finish_job(&mut app);
        let preview = app.orient_preview.as_ref().expect("Auto Orient proposes an orientation");
        assert!(preview.result.turned_deg > 1.0, "the tilted box needs a real turn");
        assert_eq!(app.passes[0].meta.transform, Transform::default(), "the proposal moves nothing");
        let p0 = app.passes[0].layer.cloud.points[0].position;

        app.reject_orient();
        assert!(app.orient_preview.is_none());
        assert_eq!(app.passes[0].layer.cloud.points[0].position, p0, "reject left the model as it was");

        app.auto_orient();
        finish_job(&mut app);
        assert!(app.orient_preview.is_some());
        app.accept_orient();
        assert!(app.orient_preview.is_none());
        let mut min_z = f32::INFINITY;
        let cos_1_5_deg = 1.5f32.to_radians().cos();
        for p in &app.passes[0].layer.cloud.points {
            min_z = min_z.min(p.position[2]);
            let n = Vec3::from(p.normal).normalize();
            assert!(n.abs().max_element() > cos_1_5_deg, "face normal {n} is not on a world axis");
        }
        assert!(min_z.abs() < 0.3, "the base sits on the grid, min z {min_z}");
        assert_eq!(app.history.undo_label(), Some("orient the project"));
        app.undo();
        assert_eq!(app.passes[0].meta.transform, Transform::default());
        assert_eq!(app.passes[0].layer.cloud.points[0].position, p0);
    }

    #[test]
    fn datums_square_the_project_to_a_picked_plane_and_axis() {
        let (mut app, tilt) = box_and_cylinder_app();
        app.open_tool(Tool::Datums);
        assert!(app.datum_picking.is_some(), "the tool built its surface");
        // Click the box's bottom face (the whole model is on its other side) and the
        // cylinder's wall (axis).
        let base = tilt.transform_point3(Vec3::new(0.0, 0.0, -15.0));
        let wall = tilt.transform_point3(Vec3::new(8.0, 0.0, 27.0));
        app.datum_pick(base);
        app.set_datum_kind(DatumKind::Axis);
        app.datum_pick(wall);
        let d = app.datum_picking.as_ref().unwrap();
        assert!(d.plane.is_some() && d.axis.is_some(), "both datums fitted");
        let frame = d.frame.as_ref().expect("two datums give a frame").as_ref().expect("the choices do not conflict");
        // The cylinder's axis goes onto Z.
        let axis_dir = match d.axis.as_ref().unwrap().1.primitive {
            scancraft_align::Primitive::Cylinder { axis, .. } => axis,
            _ => panic!("the axis datum is a cylinder"),
        };
        let moved = frame.transform.transform_vector3(axis_dir).normalize();
        assert!(moved.dot(Vec3::Z).abs() > 0.5f32.to_radians().cos(), "axis {moved} not within 0.5 deg of Z");
        assert!(app.datum_apply_blocked().is_none());

        app.apply_datums();
        // The picked face lies on the floor and the whole model sits above it.
        let mut min_z = f32::INFINITY;
        for p in &app.passes[0].layer.cloud.points {
            min_z = min_z.min(p.position[2]);
            assert!(p.position[2] > -0.5, "a point went below the floor");
        }
        assert!(min_z.abs() < 0.3, "the picked face sits on z = 0, min z {min_z}");
        assert!(app.datum_picking.is_none() && app.tool.is_none(), "Apply closed the tool");
    }

    #[test]
    fn a_conflicting_datum_choice_cannot_be_applied() {
        let (mut app, tilt) = box_and_cylinder_app();
        app.open_tool(Tool::Datums);
        app.datum_pick(tilt.transform_point3(Vec3::new(0.0, 0.0, -15.0)));
        app.set_datum_kind(DatumKind::Axis);
        app.datum_pick(tilt.transform_point3(Vec3::new(8.0, 0.0, 27.0)));
        // The axis is parallel to the plane's normal: it cannot lie in the plane.
        app.set_axis_onto(scancraft_align::WorldAxis::X);
        let d = app.datum_picking.as_ref().unwrap();
        assert!(matches!(d.frame, Some(Err(scancraft_align::DatumError::Conflict))), "{:?}", d.frame.as_ref().map(|r| r.as_ref().map(|_| ())));
        assert!(app.datum_apply_blocked().is_some());
        let before = app.passes[0].meta.transform;
        app.apply_datums();
        assert_eq!(app.passes[0].meta.transform, before, "a conflicting frame still applied");
    }

    /// An imported pass (a stored surface, unaligned) with a few landmark points.
    fn add_imported(app: &mut ScanCraftApp, id: u32, points: Vec<Point3D>) {
        add_pass(app, id, AlignState::Unaligned);
        let g = app.generation();
        let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
        p.meta = crate::project::PassMeta::imported("part.ply".into());
        p.surface = Some(Arc::new(PointCloud::from_points(points.clone())));
        p.layer = CloudLayer::new(PointCloud::from_points(points), g);
    }

    #[test]
    fn scale_from_lengths_doubles_the_imported_surface() {
        let mut app = app();
        let points = vec![Point3D::new([0.0, 0.0, 0.0]), Point3D::new([10.0, 0.0, 0.0]), Point3D::new([0.0, 12.0, 0.0]), Point3D::new([10.0, 12.0, 0.0])];
        add_imported(&mut app, 1, points);
        add_pass(&mut app, 2, AlignState::Unaligned);
        assert_eq!(app.scale_blocked(Some(2)), Some("Only an imported pass can be scaled: a captured pass has its true size"));
        assert_eq!(app.scale_blocked(Some(1)), None);
        assert_eq!(app.scale_target(), Some(1));

        app.open_tool(Tool::Scale(1));
        assert_eq!(app.scale_apply_blocked(), Some("Pick two points first"));
        app.scale_pick(Vec3::new(0.0, 0.0, 0.0));
        app.scale_pick(Vec3::new(10.0, 0.0, 0.0));
        app.set_scale_true(0, 20.0);
        app.scale_pick(Vec3::new(0.0, 0.0, 0.0));
        app.scale_pick(Vec3::new(0.0, 12.0, 0.0));
        app.set_scale_true(1, 24.0);
        let estimate = app.scale_estimate().expect("two lengths give a factor");
        assert!((estimate.factor - 2.0).abs() < 1e-3, "factor {}", estimate.factor);
        assert_eq!(app.scale_apply_blocked(), None);

        app.apply_scale(1);
        let surface = app.passes[0].surface.as_ref().expect("the imported surface is kept");
        let size = surface.bbox.max - surface.bbox.min;
        assert!((size.x - 20.0).abs() < 1e-3 && (size.y - 24.0).abs() < 1e-3, "bbox {size:?}");
        assert!(app.scale_picking.is_none() && app.tool.is_none());
    }

    #[test]
    fn point_pairs_report_nearly_collinear_and_degenerate_picks() {
        let t = rt(glam::Quat::from_rotation_z(0.5), Vec3::new(10.0, 0.0, 0.0));
        let place = |src: &[Vec3]| src.iter().map(|&p| (p, t.transform_point3(p))).collect::<Vec<_>>();
        // Nearly on a line (90 mm long, 3.3 mm off it): fits, but the card warns.
        let warn = place(&[Vec3::new(0.0, 0.0, 0.0), Vec3::new(30.0, 5.0, 0.0), Vec3::new(60.0, 0.0, 0.0), Vec3::new(90.0, 5.0, 0.0)]);
        let fit = scancraft_align::fit_pairs(&warn).expect("nearly collinear points still fit");
        assert!(!fit.spread.degenerate());
        assert!(fit.spread.nearly_collinear());
        // Exactly on a line: no fit at all.
        let line = place(&(0..4).map(|i| Vec3::new(i as f32 * 30.0, 0.0, 0.0)).collect::<Vec<_>>());
        assert_eq!(scancraft_align::fit_pairs(&line).unwrap_err(), scancraft_align::AlignError::Degenerate);
        assert_eq!(scancraft_align::fit_pairs(&warn[..2]).unwrap_err(), scancraft_align::AlignError::TooFewPairs);
    }

    /// A process id that can never belong to a live process on Windows or Unix.
    const NEVER_A_PID: u32 = 0xFFFF_FFFC;

    fn dead_pid() -> u32 {
        NEVER_A_PID
    }

    /// Makes it look as if the app that has `bundle` open in `work` crashed: its working folder
    /// and lock stay behind, owned by a process that is gone.
    fn crash(store: crate::storage::Store, work: &std::path::Path, bundle: &std::path::Path) {
        std::mem::forget(store);
        let state_path = work.join(scancraft_io::workdir::STATE_FILE);
        let mut state: serde_json::Value = serde_json::from_slice(&std::fs::read(&state_path).unwrap()).unwrap();
        state["owner"]["pid"] = serde_json::json!(dead_pid());
        state["owner"]["process_started_ms"] = serde_json::json!(1u64);
        std::fs::write(&state_path, serde_json::to_vec(&state).unwrap()).unwrap();
        std::fs::write(scancraft_io::lock::LockFile::path_for(bundle), serde_json::to_vec(&state["owner"]).unwrap()).unwrap();
    }

    fn bundle_passes(bundle: &std::path::Path) -> usize {
        let mut b = scancraft_io::bundle::Bundle::open(bundle).unwrap();
        assert!(b.verify().unwrap().is_ok());
        b.read_project().unwrap().passes.len()
    }

    #[test]
    fn projects_save_and_open_as_bundles_and_folders_through_the_app() {
        use scancraft_io::lock::{LockFile, FOLDER_LOCK_FILE};
        let dir = temp_dir("forms");
        let root = dir.join("work");
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());

        // Save as Bundle… of a new project: the tab works on the bundle from now on.
        let bundle = dir.join("Bracket.scancraftz");
        app.save_project(bundle.clone());
        finish_job(&mut app);
        assert!(!app.dirty(), "{}", app.status);
        assert_eq!(app.project.path.as_deref(), Some(bundle.as_path()));
        assert_eq!(app.project.name, "Bracket");
        let work = app.project.store.work_dir().expect("a bundle tab");
        assert!(work.starts_with(&root) && work.is_dir());
        assert!(app.tab_labels()[0].work_dir.is_some(), "the tab shows it is a bundle");
        assert!(LockFile::path_for(&bundle).is_file(), "the bundle is locked while open");
        assert_eq!(bundle_passes(&bundle), 1);

        // A change; Save (the tab's path) writes it back into the bundle.
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        assert!(app.dirty());
        let path = app.project.path.clone().unwrap();
        app.save_project(path);
        finish_job(&mut app);
        assert!(!app.dirty() && app.project.store.work_dir() == Some(work.clone()), "{}", app.status);
        assert_eq!(bundle_passes(&bundle), 2);

        // Closing the tab removes the working folder and unlocks the bundle.
        app.request_close_tab(0);
        assert!(app.passes.is_empty());
        assert!(!work.exists() && !LockFile::path_for(&bundle).exists());

        // Opening it again unpacks it into a new working folder.
        app.open_project(bundle.clone());
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 2, "{}", app.status);
        let work = app.project.store.work_dir().expect("opened as a bundle tab");
        assert_ne!(work, root);
        // Open again: switched to the tab that has it.
        app.new_tab();
        app.open_project(bundle.clone());
        assert!(app.active_tab == 0 && app.busy.is_none() && app.tabs.len() == 2, "{}", app.status);
        // A second app (window) cannot open it while it is open here.
        let mut other = self::app();
        other.prefs.work_root = Some(root.clone());
        other.open_project(bundle.clone());
        finish_job(&mut other);
        assert!(other.passes.is_empty() && other.status.contains("already open"), "{}", other.status);

        // Quit's Save All covers bundle tabs.
        add_fixed_pass(&mut app, 3, table_and_block(), Transform::default());
        app.save_all_then_quit();
        for _ in 0..3 {
            finish_job(&mut app);
            app.poll_jobs();
        }
        assert!(app.close_window && !app.any_dirty(), "{}", app.status);
        assert_eq!(bundle_passes(&bundle), 3);
        app.close_window = false;
        app.quit_confirmed = false;

        // Save As Project Folder: the tab moves to the folder; the working folder goes.
        app.switch_tab(0);
        // Never into the working folders, which closing a tab removes.
        app.save_project(work.join("inside"));
        assert!(app.busy.is_none() && app.status.contains("unpacked"), "{}", app.status);
        let folder = dir.join("Bracket folder");
        app.save_project(folder.clone());
        finish_job(&mut app);
        assert_eq!(app.project.path.as_deref(), Some(folder.as_path()), "{}", app.status);
        assert!(app.project.store.work_dir().is_none());
        assert!(!work.exists() && !LockFile::path_for(&bundle).exists(), "the bundle is let go");
        assert!(folder.join(FOLDER_LOCK_FILE).is_file(), "the folder is locked while open");
        assert!(scancraft_io::project::locate(&folder).is_ok_and(|l| l.file.ends_with("Bracket folder.scancraft")));

        // And back: Save as Bundle… of a folder project.
        let copy = dir.join("Copy.scancraftz");
        app.save_project(copy.clone());
        finish_job(&mut app);
        assert!(app.project.store.is_bundle() && !folder.join(FOLDER_LOCK_FILE).exists(), "{}", app.status);
        assert_eq!(bundle_passes(&copy), 3);

        // Quitting closes every tab: no working folder or lock is left.
        app.shutdown();
        assert!(scancraft_io::workdir::leftovers(&root).is_empty());
        assert!(!LockFile::path_for(&copy).exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Writes a lock of `owner` (JSON) for the project folder or bundle `target`.
    fn foreign_lock(target: &std::path::Path, owner: serde_json::Value) {
        std::fs::write(scancraft_io::lock::LockFile::path_for(target), owner.to_string()).unwrap();
    }

    fn other_pc() -> serde_json::Value {
        serde_json::json!({"app": "ScanCraft 0.1.0", "pid": 4242, "host": "OTHER-PC", "since": 0, "token": "t"})
    }

    #[test]
    fn a_project_open_on_another_pc_is_asked_about() {
        use scancraft_io::lock::{holder, LockFile};
        let dir = temp_dir("locked");
        let folder = dir.join("Bracket");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.save_project(folder.clone());
        finish_job(&mut app);
        std::fs::write(folder.join("pass-1").join("raw.bin"), [7u8; 100]).unwrap();
        release(&mut app);
        foreign_lock(&folder, other_pc());

        // Opening asks: who has it, and the three answers.
        let mut other = self::app();
        other.open_project(folder.clone());
        assert!(other.busy.is_none() && other.passes.is_empty());
        let prompt = other.lock_prompt.clone().expect("the lock question");
        assert_eq!(prompt.owner.host, "OTHER-PC");
        let message = other.lock_prompt_message();
        assert!(message.contains("in use by ScanCraft 0.1.0 (process 4242 on OTHER-PC") && message.contains("Take Over") && message.contains("Read-Only"), "{message}");
        assert_eq!(other.tabs_held(), Some("Answer the question first"), "queued opens wait for the answer");
        // Cancel: nothing happens.
        other.lock_prompt = None;
        assert_eq!(holder(&LockFile::path_for(&folder)).unwrap().host, "OTHER-PC");

        // Open Read-Only: a copy with no place on disk; the other computer's lock stays.
        other.open_project(folder.clone());
        other.open_read_only();
        finish_job(&mut other);
        assert_eq!(other.passes.len(), 1, "{}", other.status);
        assert!(other.project.path.is_none() && other.project.name.ends_with("(read-only)") && !other.dirty(), "{}", other.project.name);
        assert!(other.status.contains("Save asks for a new place"), "{}", other.status);
        assert_eq!(other.tab_labels()[0].copy_of.as_deref(), Some(folder.as_path()));
        assert_eq!(holder(&LockFile::path_for(&folder)).unwrap().host, "OTHER-PC");
        // Saving where it is stays refused; elsewhere works, with the files the app does not hold.
        other.save_project(folder.clone());
        assert!(other.busy.is_none() && other.status.contains("OTHER-PC"), "{}", other.status);
        let copy = dir.join("Bracket copy");
        other.save_project(copy.clone());
        finish_job(&mut other);
        assert_eq!(other.project.path.as_deref(), Some(copy.as_path()), "{}", other.status);
        assert!(copy.join("pass-1").join("raw.bin").is_file(), "the raw recording comes along");
        assert_eq!(holder(&LockFile::path_for(&folder)).unwrap().host, "OTHER-PC");

        // Take Over: the lock becomes this app's and the status names whose it was.
        let mut third = self::app();
        third.open_project(folder.clone());
        assert!(third.lock_prompt.is_some());
        third.take_over_and_open();
        finish_job(&mut third);
        assert_eq!(third.passes.len(), 1, "{}", third.status);
        assert!(third.status.contains("taken over from ScanCraft 0.1.0 (process 4242 on OTHER-PC"), "{}", third.status);
        assert!(holder(&LockFile::path_for(&folder)).unwrap().is_this_process());
        assert_eq!(third.project.path.as_deref(), Some(folder.as_path()));
        release(&mut third);

        // Take Over only from the holder shown: a third computer that has it by now is refused.
        foreign_lock(&folder, other_pc());
        let mut fourth = self::app();
        fourth.open_project(folder.clone());
        assert!(fourth.lock_prompt.is_some());
        foreign_lock(&folder, serde_json::json!({"pid": 7, "host": "THIRD-PC", "since": 0, "token": "u"}));
        fourth.take_over_and_open();
        assert!(fourth.busy.is_none() && fourth.passes.is_empty() && fourth.status.contains("THIRD-PC"), "{}", fourth.status);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn locks_on_this_pc_are_never_asked_about() {
        use scancraft_io::lock::{holder, LockFile};
        let dir = temp_dir("locked-here");
        let folder = dir.join("Bracket");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.save_project(folder.clone());
        finish_job(&mut app);
        release(&mut app);
        let host = scancraft_io::fsutil::host_name();
        // A running process on this computer: refused, with no Take Over.
        let mut child = std::process::Command::new(if cfg!(windows) { "cmd" } else { "sleep" }).args(if cfg!(windows) { vec!["/C", "ping -n 30 127.0.0.1 >NUL"] } else { vec!["30"] }).spawn().unwrap();
        foreign_lock(&folder, serde_json::json!({"pid": child.id(), "host": host, "since": 0, "token": "live"}));
        let mut other = self::app();
        other.open_project(folder.clone());
        assert!(other.lock_prompt.is_none() && other.busy.is_none() && other.status.contains("in use by"), "{}", other.status);
        let _ = child.kill();
        let _ = child.wait();
        // That process has ended: its lock is taken without a question, and the status says so.
        other.open_project(folder.clone());
        assert!(other.lock_prompt.is_none());
        finish_job(&mut other);
        assert_eq!(other.passes.len(), 1, "{}", other.status);
        assert!(other.status.contains("taken over from") && other.status.contains(&format!("process {}", child.id())), "{}", other.status);
        assert!(holder(&LockFile::path_for(&folder)).unwrap().is_this_process());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Another Windows user's ScanCraft on this PC cannot be looked at (access denied, start time
    /// unreadable): its lock is neither stale nor takeable. The lock question is shown with Take
    /// Over disabled; Open Read-Only and Cancel work. The process is a stub (`override_probe`), so
    /// the test does not depend on the PC, the user, or being elevated.
    #[test]
    fn a_scancraft_of_another_user_on_this_pc_keeps_its_lock_and_asks_without_take_over() {
        use scancraft_io::lock::{holder, override_probe, LockFile, ProcessProbe};
        let dir = temp_dir("locked-other-user");
        let folder = dir.join("Bracket");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.save_project(folder.clone());
        finish_job(&mut app);
        release(&mut app);
        let _probe = override_probe(|_| ProcessProbe::unreadable(Some("ScanCraft.exe")));
        foreign_lock(&folder, serde_json::json!({"app": "ScanCraft 0.3.0", "pid": 31337, "host": scancraft_io::fsutil::host_name(), "process_started_ms": 5000u64, "since": 0, "token": "other-user"}));
        let mut other = self::app();
        other.open_project(folder.clone());
        assert!(other.busy.is_none() && other.passes.is_empty());
        let prompt = other.lock_prompt.clone().expect("the lock question is shown");
        assert_eq!(prompt.owner.token, "other-user");
        assert!(!other.lock_prompt_take_over_allowed(), "Take Over is disabled");
        let message = other.lock_prompt_message();
        assert!(message.contains("cannot be checked") && message.contains("Take Over is not offered") && message.contains("Open Read-Only") && message.contains("delete"), "{message}");
        // Take Over (a click on a disabled button cannot happen; the call itself refuses too).
        other.take_over_and_open();
        assert!(other.lock_prompt.is_some() && other.busy.is_none() && other.passes.is_empty());
        assert_eq!(holder(&LockFile::path_for(&folder)).unwrap().token, "other-user", "the lock stays");
        // Cancel.
        other.cancel_lock_prompt();
        assert!(other.lock_prompt.is_none());
        // Open Read-Only works and leaves the lock.
        other.open_project(folder.clone());
        other.open_read_only();
        finish_job(&mut other);
        assert_eq!(other.passes.len(), 1, "{}", other.status);
        assert!(other.project.path.is_none() && other.project.name.ends_with("(read-only)"), "{}", other.project.name);
        assert_eq!(holder(&LockFile::path_for(&folder)).unwrap().token, "other-user");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A crash left a lock; after the reboot its process id belongs to a service that cannot be
    /// opened (reading it is refused). The lock is stale: no question, no refusal.
    #[test]
    fn a_lock_whose_process_id_a_service_has_taken_is_taken_over_without_a_question() {
        use scancraft_io::lock::{holder, override_probe, LockFile, ProcessProbe};
        let dir = temp_dir("locked-service-id");
        let folder = dir.join("Bracket");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.save_project(folder.clone());
        finish_job(&mut app);
        release(&mut app);
        let _probe = override_probe(|_| ProcessProbe::unreadable(Some("svchost.exe")));
        foreign_lock(&folder, serde_json::json!({"app": "ScanCraft 0.3.0", "pid": 31337, "host": scancraft_io::fsutil::host_name(), "process_started_ms": 5000u64, "since": 0, "token": "crashed"}));
        let mut other = self::app();
        other.open_project(folder.clone());
        assert!(other.lock_prompt.is_none(), "no question for a stale lock");
        finish_job(&mut other);
        assert_eq!(other.passes.len(), 1, "{}", other.status);
        assert!(other.status.contains("taken over from") && other.status.contains("process 31337"), "{}", other.status);
        assert!(holder(&LockFile::path_for(&folder)).unwrap().is_this_process());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_bundle_open_on_another_pc_opens_read_only_or_taken_over() {
        use scancraft_io::lock::{holder, LockFile};
        let dir = temp_dir("locked-bundle");
        let root = dir.join("work");
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        app.prefs.bundle_contents.raw_recordings = true;
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        let bundle = dir.join("Bracket.scancraftz");
        app.save_project(bundle.clone());
        finish_job(&mut app);
        // The bundle holds a raw recording and fields of a later version.
        let work = app.project.store.work_dir().unwrap();
        std::fs::write(work.join("pass-1").join("raw.bin"), [7u8; 100]).unwrap();
        let file = scancraft_io::project::locate(&work).unwrap().file;
        let mut p = scancraft_io::project::read_project_file(&file).unwrap();
        p.other.insert("future".into(), serde_json::json!({"x": 1}));
        p.passes[0].other.insert("future_pass".into(), serde_json::json!(2));
        std::fs::write(&file, serde_json::to_vec_pretty(&p).unwrap()).unwrap();
        app.save_project(bundle.clone());
        finish_job(&mut app);
        app.shutdown();
        assert!(scancraft_io::bundle::Bundle::open(&bundle).unwrap().read("pass-1/raw.bin").is_ok(), "{}", app.status);
        foreign_lock(&bundle, other_pc());
        let kept = |p: &scancraft_io::project::ProjectFile| p.other.get("future") == Some(&serde_json::json!({"x": 1})) && p.passes.iter().find(|q| q.id == 1).is_some_and(|q| q.other.get("future_pass") == Some(&serde_json::json!(2)));

        let mut other = self::app();
        other.prefs.work_root = Some(root.clone());
        other.prefs.bundle_contents.raw_recordings = true;
        other.open_project(bundle.clone());
        assert!(other.lock_prompt.is_some() && other.busy.is_none());
        other.open_read_only();
        finish_job(&mut other);
        assert_eq!(other.passes.len(), 2, "{}", other.status);
        assert!(other.project.path.is_none() && !other.project.store.is_bundle());
        // Read through an unpacked copy, kept while the tab is open (never recovered).
        let copy = other.project.store.data_dir().expect("the unpacked copy");
        assert!(copy.starts_with(&root) && copy.join("pass-1").join("raw.bin").is_file());
        assert!(scancraft_io::workdir::leftovers(&root).iter().all(|l| matches!(l.status, scancraft_io::workdir::LeftoverStatus::InUse(_))));
        assert!(other.settings.project_path.ends_with("Bracket (2).scancraftz"), "{}", other.settings.project_path);
        assert_eq!(holder(&LockFile::path_for(&bundle)).unwrap().host, "OTHER-PC");
        // Saved to the proposed bundle: the raw recording and the later fields come along, and
        // the copy goes once the tab has moved there.
        let proposed = std::path::PathBuf::from(&other.settings.project_path);
        other.save_project(proposed.clone());
        finish_job(&mut other);
        assert!(other.project.store.is_bundle(), "{}", other.status);
        assert!(!copy.exists(), "the unpacked copy is removed");
        let mut b = scancraft_io::bundle::Bundle::open(&proposed).unwrap();
        assert!(b.read("pass-1/raw.bin").is_ok(), "the raw recording comes along");
        assert!(kept(&b.read_project().unwrap()), "the fields of a later version are kept");
        drop(b);
        other.shutdown();

        // The same into a folder.
        let mut copier = self::app();
        copier.prefs.work_root = Some(root.clone());
        copier.open_project(bundle.clone());
        copier.open_read_only();
        finish_job(&mut copier);
        let copy = copier.project.store.data_dir().unwrap();
        let folder = dir.join("Bracket copy");
        copier.save_project(folder.clone());
        finish_job(&mut copier);
        assert_eq!(copier.project.path.as_deref(), Some(folder.as_path()), "{}", copier.status);
        assert!(folder.join("pass-1").join("raw.bin").is_file() && !copy.exists());
        assert!(kept(&scancraft_io::project::read_project_file(&scancraft_io::project::locate(&folder).unwrap().file).unwrap()));
        release(&mut copier);

        other.new_tab();
        other.open_project(bundle.clone());
        other.take_over_and_open();
        finish_job(&mut other);
        assert!(other.project.store.is_bundle() && other.passes.len() == 2, "{}", other.status);
        assert!(other.status.contains("OTHER-PC"), "{}", other.status);
        other.shutdown();
        assert!(!LockFile::path_for(&bundle).exists() && scancraft_io::workdir::leftovers(&root).is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_proposed_name_taken_meanwhile_is_never_saved_over() {
        let dir = temp_dir("proposed");
        let folder = dir.join("Bracket");
        let mut maker = app();
        add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
        maker.save_project(folder.clone());
        finish_job(&mut maker);
        release(&mut maker);
        foreign_lock(&folder, other_pc());
        let on_disk = |path: &std::path::Path| scancraft_io::project::read_project_file(&scancraft_io::project::locate(path).unwrap().file).unwrap();

        // Two read-only copies of it: both are proposed "Bracket (2)".
        let open_copy = || {
            let mut a = self::app();
            a.open_project(folder.clone());
            a.open_read_only();
            finish_job(&mut a);
            a
        };
        let (mut first, mut second) = (open_copy(), open_copy());
        let proposal = dir.join("Bracket (2)");
        assert_eq!(std::path::PathBuf::from(&first.settings.project_path), proposal);
        assert_eq!(std::path::PathBuf::from(&second.settings.project_path), proposal);
        // The second saves there (with a pass more) and lets go.
        add_fixed_pass(&mut second, 9, table_and_block(), Transform::default());
        second.save_project(proposal.clone());
        finish_job(&mut second);
        assert_eq!(second.project.path.as_deref(), Some(proposal.as_path()), "{}", second.status);
        assert!(second.project.proposed.is_none(), "saved: nothing proposed any more");
        release(&mut second);
        // The first's proposal is taken by now: refused, and the next free name proposed.
        first.pending_close = true;
        first.save_project(proposal.clone());
        assert!(first.busy.is_none() && first.status.contains("created meanwhile"), "{}", first.status);
        assert!(!first.pending_close, "a close waiting for the save stays open");
        assert_eq!(on_disk(&proposal).passes.len(), 2, "the other save is untouched");
        let next = dir.join("Bracket (3)");
        assert_eq!(std::path::PathBuf::from(&first.settings.project_path), next);
        assert!(first.status.contains("Bracket (3)"), "{}", first.status);
        first.save_project(next.clone());
        finish_job(&mut first);
        assert_eq!(first.project.path.as_deref(), Some(next.as_path()), "{}", first.status);
        assert_eq!(on_disk(&next).passes.len(), 1);
        // Saving there again (its own place now) is a plain save.
        first.save_project(next.clone());
        finish_job(&mut first);
        assert!(first.status.starts_with("Saved"), "{}", first.status);
        release(&mut first);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_bundle_taken_over_elsewhere_saves_once_it_is_let_go() {
        use scancraft_io::lock::{holder, LockFile};
        let dir = temp_dir("relock-bundle");
        let root = dir.join("work");
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let bundle = dir.join("Part.scancraftz");
        app.save_project(bundle.clone());
        finish_job(&mut app);
        // Another computer takes it over: saving is refused, naming it, with a way out.
        foreign_lock(&bundle, other_pc());
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        app.save_project(bundle.clone());
        assert!(app.busy.is_none() && app.save_conflict.is_none(), "{}", app.status);
        assert!(app.status.contains("OTHER-PC") && app.status.contains("another name"), "{}", app.status);
        assert!(!app.status.contains("being opened"), "{}", app.status);
        // It saves and lets go: the save here asks about their version, then Save Anyway works.
        std::thread::sleep(Duration::from_millis(30));
        let bytes = std::fs::read(&bundle).unwrap();
        std::fs::write(&bundle, bytes).unwrap();
        std::fs::remove_file(LockFile::path_for(&bundle)).unwrap();
        app.save_project(bundle.clone());
        assert!(app.busy.is_none() && app.save_conflict.is_some(), "{}", app.status);
        app.save_anyway();
        finish_job(&mut app);
        assert_eq!(bundle_passes(&bundle), 2, "{}", app.status);
        assert!(holder(&LockFile::path_for(&bundle)).unwrap().is_this_process(), "the lock is this tab's again");
        app.shutdown();
        assert!(!LockFile::path_for(&bundle).exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_second_start_s_ignored_options_are_shown_with_its_open() {
        use crate::single_instance::Handover;
        let dir = temp_dir("handover-note");
        let folder = dir.join("Part");
        let mut maker = app();
        add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
        maker.save_project(folder.clone());
        finish_job(&mut maker);
        release(&mut maker);

        let mut app = app();
        let options = vec!["--mock".to_string()];
        app.take_handover(Handover::Ignored { options: options.clone(), project: true });
        app.take_handover(Handover::Open(folder.clone()));
        finish_job(&mut app);
        assert!(app.status.starts_with("Opened Part") && app.status.contains("--mock were not used"), "{}", app.status);
        assert_eq!(app.tone, Tone::Warning);
        app.say(Tone::Normal, "Next");
        assert_eq!(app.status, "Next", "shown once");
        // Already open: said with that.
        app.take_handover(Handover::Ignored { options: options.clone(), project: true });
        app.take_handover(Handover::Open(folder.clone()));
        assert!(app.status.contains("already open") && app.status.contains("--mock"), "{}", app.status);
        // Without a project: no word of one.
        app.take_handover(Handover::Ignored { options, project: false });
        assert!(app.status.contains("--mock") && !app.status.contains("project"), "{}", app.status);
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn quitting_over_an_open_question_says_why_save_all_waits() {
        let dir = temp_dir("quit-question");
        let folder = dir.join("Bracket");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.save_project(folder.clone());
        finish_job(&mut app);
        // Someone else saves the project file meanwhile.
        std::thread::sleep(Duration::from_millis(30));
        let file = scancraft_io::project::locate(&folder).unwrap().file;
        let text = std::fs::read(&file).unwrap();
        std::fs::write(&file, text).unwrap();
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        app.save_project(folder.clone());
        assert!(app.save_conflict.is_some());
        // The window's close button opens the quit dialog over the question.
        app.close_prompt = Some(ClosePrompt::Quit);
        assert_eq!(app.save_all_blocked(), Some("Answer the question first"));
        app.save_all_then_quit();
        assert!(app.busy.is_none() && app.save_all_queue.is_none() && app.close_prompt.is_some());
        assert!(app.status.contains("answer the question first"), "{}", app.status);
        app.close_prompt = None;
        app.cancel_save_conflict();
        assert_eq!(app.save_all_blocked(), None);
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn projects_naming_files_outside_their_folder_are_refused() {
        let dir = temp_dir("outside-files");
        let root = dir.join("work");
        let folder = dir.join("Evil");
        let mut maker = app();
        add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
        maker.save_project(folder.clone());
        finish_job(&mut maker);
        release(&mut maker);
        // Its imported pass's surface is moved elsewhere and named by an absolute path.
        let private = dir.join("private");
        std::fs::create_dir_all(&private).unwrap();
        let elsewhere = private.join("surface.ply");
        std::fs::rename(folder.join(scancraft_io::project::surface_path(1)), &elsewhere).unwrap();
        let file = scancraft_io::project::locate(&folder).unwrap().file;
        let mut p = scancraft_io::project::read_project_file(&file).unwrap();
        p.passes[0].scan_config["origin"]["surface"] = serde_json::json!(elsewhere.display().to_string());
        std::fs::write(&file, serde_json::to_vec_pretty(&p).unwrap()).unwrap();
        let evil = dir.join("Evil.scancraftz");
        scancraft_io::bundle::write_bundle(&folder, &evil, &Default::default()).unwrap();

        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        for path in [evil.clone(), folder.clone()] {
            app.add_project(path.clone());
            finish_job(&mut app);
            assert!(app.passes.len() == 1 && app.status.contains("not inside its folder"), "{}: {}", path.display(), app.status);
        }
        assert!(scancraft_io::workdir::leftovers(&root).is_empty());
        // Opened read-only (another computer has it) or as it is: refused the same.
        foreign_lock(&evil, other_pc());
        let mut viewer = self::app();
        viewer.prefs.work_root = Some(root.clone());
        viewer.open_project(evil.clone());
        viewer.open_read_only();
        finish_job(&mut viewer);
        assert!(viewer.passes.is_empty() && viewer.status.contains("not inside its folder"), "{}", viewer.status);
        viewer.open_project(folder.clone());
        finish_job(&mut viewer);
        assert!(viewer.passes.is_empty() && viewer.status.contains("not inside its folder"), "{}", viewer.status);
        assert!(scancraft_io::workdir::leftovers(&root).is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_save_over_a_version_saved_elsewhere_asks_first() {
        let dir = temp_dir("conflict");
        let root = dir.join("work");
        let folder = dir.join("Bracket");
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.save_project(folder.clone());
        finish_job(&mut app);
        // Saving again without anyone else in between: no question.
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        app.save_project(folder.clone());
        finish_job(&mut app);
        assert!(app.save_conflict.is_none() && !app.dirty(), "{}", app.status);

        // Someone else saves the project file meanwhile (by hand, or after taking the lock).
        let elsewhere = |path: &std::path::Path, name: &str| {
            std::thread::sleep(Duration::from_millis(30));
            let file = scancraft_io::project::locate(path).unwrap().file;
            let mut p = scancraft_io::project::read_project_file(&file).unwrap();
            p.name = name.into();
            std::fs::write(&file, serde_json::to_vec_pretty(&p).unwrap()).unwrap();
        };
        let name_on_disk = |path: &std::path::Path| scancraft_io::project::read_project_file(&scancraft_io::project::locate(path).unwrap().file).unwrap().name;
        elsewhere(&folder, "Edited on the laptop");
        add_fixed_pass(&mut app, 3, table_and_block(), Transform::default());
        // Closing asks to save; the save asks about the conflict first; Cancel keeps the tab.
        app.request_close_tab(0);
        app.save_then_close();
        assert!(app.busy.is_none(), "nothing is saved before the answer");
        let conflict = app.save_conflict.clone().expect("the conflict question");
        assert!(conflict.message.contains("changed by someone else"), "{}", conflict.message);
        app.cancel_save_conflict();
        assert!(app.save_conflict.is_none() && app.passes.len() == 3 && app.dirty(), "the tab stays open with its changes");
        assert_eq!(name_on_disk(&folder), "Edited on the laptop");

        // Save Anyway replaces that version; the next save needs no question.
        app.save_project(folder.clone());
        assert!(app.save_conflict.is_some());
        app.save_anyway();
        finish_job(&mut app);
        assert!(!app.dirty() && app.save_conflict.is_none(), "{}", app.status);
        assert_eq!(name_on_disk(&folder), "Bracket");
        add_fixed_pass(&mut app, 4, table_and_block(), Transform::default());
        app.save_project(folder.clone());
        finish_job(&mut app);
        assert!(app.save_conflict.is_none() && !app.dirty(), "{}", app.status);

        // Save As… keeps both: the Save card with a free name beside it.
        elsewhere(&folder, "Edited again");
        add_fixed_pass(&mut app, 5, table_and_block(), Transform::default());
        app.save_project(folder.clone());
        app.save_conflict_as();
        assert_eq!(app.tool, Some(Tool::SaveProject));
        let proposed = std::path::PathBuf::from(&app.settings.project_path);
        assert_eq!(proposed, dir.join("Bracket (2)"));
        app.save_project(proposed.clone());
        finish_job(&mut app);
        assert_eq!(app.project.path.as_deref(), Some(proposed.as_path()), "{}", app.status);
        assert_eq!(name_on_disk(&folder), "Edited again", "their version is kept");
        assert!(!folder.join(scancraft_io::lock::FOLDER_LOCK_FILE).exists(), "the old folder is let go");

        // The same for a bundle replaced behind the app's back.
        let bundle = dir.join("Bracket.scancraftz");
        app.save_project(bundle.clone());
        finish_job(&mut app);
        let theirs = dir.join("theirs.scancraftz");
        std::fs::copy(&bundle, &theirs).unwrap();
        std::thread::sleep(Duration::from_millis(30));
        {
            let mut b = scancraft_io::bundle::Bundle::open(&theirs).unwrap();
            let mut p = b.read_project().unwrap();
            drop(b);
            p.passes.truncate(1);
            let unpacked = dir.join("theirs");
            scancraft_io::bundle::Bundle::open(&theirs).unwrap().extract_to(&unpacked).unwrap();
            scancraft_io::project::save_project(&unpacked, &p, &[]).unwrap();
            scancraft_io::bundle::write_bundle(&unpacked, &theirs, &Default::default()).unwrap();
        }
        std::fs::copy(&theirs, &bundle).unwrap();
        add_fixed_pass(&mut app, 6, table_and_block(), Transform::default());
        let path = app.project.path.clone().unwrap();
        app.save_project(path.clone());
        assert!(app.busy.is_none() && app.save_conflict.as_ref().is_some_and(|c| crate::storage::same_path(&c.target, &bundle)), "{}", app.status);
        assert_eq!(bundle_passes(&bundle), 1, "their bundle is untouched");
        app.save_anyway();
        finish_job(&mut app);
        assert_eq!(bundle_passes(&bundle), 6, "{}", app.status);
        app.save_project(path);
        finish_job(&mut app);
        assert!(app.save_conflict.is_none(), "{}", app.status);
        app.shutdown();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn add_project_takes_a_bundle_and_the_open_dialog_a_folder() {
        use crate::file_picker::{FilePicker, PickPurpose};
        let dir = temp_dir("add-bundle");
        let root = dir.join("work");
        let mut maker = app();
        maker.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
        add_fixed_pass(&mut maker, 2, table_and_block(), Transform::default());
        let bundle = dir.join("Shell.scancraftz");
        maker.save_project(bundle.clone());
        finish_job(&mut maker);
        // (It stays open in this app: adding needs no lock.)

        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.add_project(bundle.clone());
        assert_eq!(app.status, "Adding Shell…");
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 3, "{}", app.status);
        assert!(app.status.contains("from Shell"), "{}", app.status);
        assert_eq!(app.history.undo_label(), Some("Add Project Shell"));
        assert!(app.passes[1..].iter().all(|p| p.meta.alignment == AlignState::Unaligned));
        let left = scancraft_io::workdir::leftovers(&root);
        assert_eq!(left.len(), 1, "only the maker's own working folder: the copy was removed: {left:?}");
        // Undo takes them back out.
        app.undo();
        assert_eq!(app.passes.len(), 1);

        // Through the Add Project dialog (files: projects and bundles) and a dropped bundle path.
        app.picker = FilePicker::answered(PickPurpose::AddProjects, vec![bundle.clone(), dir.join("notes.txt")]);
        std::fs::write(dir.join("notes.txt"), b"x").unwrap();
        app.poll_picker();
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 3, "{}", app.status);
        // A damaged bundle is an error, and leaves nothing behind.
        let junk = dir.join("junk.scancraftz");
        std::fs::write(&junk, b"not a zip").unwrap();
        app.add_project(junk);
        finish_job(&mut app);
        assert!(app.passes.len() == 3 && app.status.contains("Could not add the bundle"), "{}", app.status);
        assert_eq!(scancraft_io::workdir::leftovers(&root).len(), 1);
        maker.shutdown();

        // Open Project Folder…: an older folder (project.json) picked as the folder itself.
        let old = dir.join("Old project");
        let mut older = self::app();
        add_fixed_pass(&mut older, 1, table_and_block(), Transform::default());
        older.save_project(old.clone());
        finish_job(&mut older);
        release(&mut older);
        let file = scancraft_io::project::locate(&old).unwrap().file;
        // Added by its project file: named after the project, not the file.
        let mut adder = self::app();
        adder.add_project(file.clone());
        assert_eq!(adder.status, "Adding Old project…");
        finish_job(&mut adder);
        assert_eq!(adder.history.undo_label(), Some("Add Project Old project"));
        std::fs::rename(&file, old.join("project.json")).unwrap();
        adder.add_project(old.join("project.json"));
        assert_eq!(adder.status, "Adding Old project…", "an older project.json: by its folder");
        finish_job(&mut adder);
        let mut opener = self::app();
        opener.picker = FilePicker::answered(PickPurpose::OpenProjectFolder, vec![old.clone()]);
        opener.poll_picker();
        finish_job(&mut opener);
        assert_eq!(opener.passes.len(), 1, "{}", opener.status);
        assert!(opener.project.path.as_deref().is_some_and(|p| crate::storage::same_path(p, &old)));
        // A folder without a project says so.
        let empty = dir.join("empty");
        std::fs::create_dir_all(&empty).unwrap();
        opener.picker = FilePicker::answered(PickPurpose::OpenProjectFolder, vec![empty]);
        opener.poll_picker();
        assert!(opener.status.contains("holds no ScanCraft project"), "{}", opener.status);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn bundles_left_open_by_a_crash_are_offered_for_recovery() {
        let dir = temp_dir("recovery");
        let root = dir.join("work");
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let bundle = dir.join("Bracket.scancraftz");
        app.save_project(bundle.clone());
        finish_job(&mut app);
        let work = app.project.store.work_dir().unwrap();
        // Unsaved work in the working folder, then the app crashes.
        std::fs::write(work.join("pass-1").join("notes.txt"), b"unsaved").unwrap();
        crash(std::mem::take(&mut app.project.store), &work, &bundle);
        // A second leftover with nothing unsaved in it.
        let quiet = dir.join("Quiet.scancraftz");
        std::fs::copy(&bundle, &quiet).unwrap();
        let w = scancraft_io::workdir::WorkFolder::open(&quiet, &root).unwrap();
        let quiet_work = w.dir().to_path_buf();
        crash(crate::storage::Store::bundle(w), &quiet_work, &quiet);

        // The next start: the folder without changes goes quietly, the other is asked about.
        let mut next = self::app();
        next.prefs.work_root = Some(root.clone());
        next.check_leftovers();
        assert!(!quiet_work.exists());
        assert_eq!(next.recovery.as_ref().map(Vec::len), Some(1));
        let message = next.recovery_message();
        assert!(message.contains("Bracket.scancraftz: 1 changed file"), "{message}");
        // Later keeps it for the next start.
        next.recovery = None;
        next.check_leftovers();
        assert!(next.recovery.is_some() && work.exists());
        // Open: a tab with the unsaved changes; Save puts them into the bundle.
        next.recover_leftovers();
        finish_job(&mut next);
        assert_eq!(next.passes.len(), 1, "{}", next.status);
        assert!(next.dirty() && next.status.contains("Recovered"), "{}", next.status);
        assert_eq!(next.project.path.as_deref(), Some(bundle.as_path()));
        let path = next.project.path.clone().unwrap();
        next.save_project(path);
        finish_job(&mut next);
        assert_eq!(scancraft_io::bundle::Bundle::open(&bundle).unwrap().read("pass-1/notes.txt").unwrap(), b"unsaved");
        next.close_active_tab();
        assert!(!work.exists());

        // Discard removes what is listed.
        let mut app = self::app();
        app.prefs.work_root = Some(root.clone());
        let w = scancraft_io::workdir::WorkFolder::open(&bundle, &root).unwrap();
        let wd = w.dir().to_path_buf();
        std::fs::write(wd.join("pass-1").join("more.txt"), b"x").unwrap();
        crash(crate::storage::Store::bundle(w), &wd, &bundle);
        app.check_leftovers();
        assert!(app.recovery.is_some());
        app.discard_leftovers();
        assert!(app.recovery.is_none() && !wd.exists(), "{}", app.status);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A leftover working folder of `bundle` under `root`, as a crash leaves it; `note` is
    /// written into it (an unsaved change), nothing if `None`.
    fn leftover_of(bundle: &std::path::Path, root: &std::path::Path, note: Option<&str>) -> std::path::PathBuf {
        let w = scancraft_io::workdir::WorkFolder::open(bundle, root).unwrap();
        let wd = w.dir().to_path_buf();
        if let Some(n) = note {
            std::fs::write(wd.join("pass-1").join("notes.txt"), n.as_bytes()).unwrap();
        }
        crash(crate::storage::Store::bundle(w), &wd, bundle);
        wd
    }

    #[test]
    fn a_leftover_with_no_changed_files_is_never_asked_about_even_if_its_bundle_changed() {
        let dir = temp_dir("recovery-unchanged");
        let root = dir.join("work");
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let bundle = dir.join("Bracket.scancraftz");
        app.save_project(bundle.clone());
        finish_job(&mut app);
        app.shutdown();
        let quiet = leftover_of(&bundle, &root, None);
        // The bundle file changed since (another save, a copy over it): the folder still holds
        // no change of its own.
        let mut bytes = std::fs::read(&bundle).unwrap();
        bytes.extend_from_slice(&[0u8; 7]);
        std::fs::write(&bundle, bytes).unwrap();
        let status = scancraft_io::workdir::leftovers(&root).remove(0).status;
        assert!(matches!(&status, scancraft_io::workdir::LeftoverStatus::Orphaned { changed, bundle_changed: true } if changed.is_empty()), "{status:?}");

        let mut next = self::app();
        next.prefs.work_root = Some(root.clone());
        next.check_leftovers();
        assert!(next.recovery.is_none(), "nothing to recover is no question: {:?}", next.recovery_message());
        assert!(!quiet.exists(), "the folder went quietly");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn several_leftovers_of_one_bundle_are_one_entry_in_the_recovery_question() {
        let dir = temp_dir("recovery-grouped");
        let root = dir.join("work");
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let (a, b) = (dir.join("Bracket.scancraftz"), dir.join("Cover.scancraftz"));
        app.save_project(a.clone());
        finish_job(&mut app);
        std::fs::copy(&a, &b).unwrap();
        app.shutdown();
        // Three working folders of Bracket (the app was ended by an installer more than once; the
        // middle one changed last, the last one has no change at all) and one of Cover. The
        // older one holds two changes of its own that the newest does not have, and the bundle
        // was saved again after it was opened.
        let older = leftover_of(&a, &root, Some("first"));
        std::fs::write(older.join("pass-1").join("more.txt"), b"older work").unwrap();
        let resaved = std::time::SystemTime::now() + std::time::Duration::from_secs(5);
        std::fs::File::options().write(true).open(&a).unwrap().set_modified(resaved).unwrap();
        std::thread::sleep(std::time::Duration::from_millis(50));
        let newest = leftover_of(&a, &root, Some("second"));
        let quiet = leftover_of(&a, &root, None);
        let cover = leftover_of(&b, &root, Some("cover"));
        // Make the order unambiguous for the file system's time stamps.
        let later = std::time::SystemTime::now() + std::time::Duration::from_secs(60);
        std::fs::File::options().write(true).open(newest.join("pass-1").join("notes.txt")).unwrap().set_modified(later).unwrap();

        let mut next = self::app();
        next.prefs.work_root = Some(root.clone());
        next.check_leftovers();
        assert!(!quiet.exists(), "no change, no question");
        let list = next.recovery.as_ref().expect("a question");
        assert_eq!(list.len(), 2, "one entry per bundle: {}", next.recovery_message());
        let message = next.recovery_message();
        assert_eq!(message.matches("Bracket.scancraftz").count(), 1, "{message}");
        // The older folder's own changes are named, and Discard says it removes them too.
        assert!(
            message.contains("Bracket.scancraftz: 2 working folders. Open takes the newest: 1 changed file. The other stays for the next start: 2 changed files, the bundle was changed since. Discard removes both, with all their changes."),
            "{message}"
        );
        assert!(message.contains("Discard removes every listed folder"), "{message}");
        assert!(!message.contains("Open them as tabs"), "a grouped entry does not open everything: {message}");
        assert_eq!(next.recovery_more.get(&newest).map(|o| o.iter().map(|o| o.dir.clone()).collect::<Vec<_>>()), Some(vec![older.clone()]));
        assert!(message.contains("Cover.scancraftz: 1 changed file"), "{message}");
        let bracket = list.iter().find(|l| l.dir == newest).expect("the newest folder stands for its bundle");
        assert!(bracket.state.as_ref().is_some_and(|s| s.bundle == a));
        // Open takes the newest folder of the bundle and leaves the older one for later.
        next.recover_leftovers();
        finish_job(&mut next);
        assert!(next.project.path.as_deref() == Some(a.as_path()) || next.tabs.iter().any(|t| t.project.path.as_deref() == Some(a.as_path())), "{}", next.status);
        assert!(older.exists());
        next.shutdown();

        // Discard removes every working folder of the listed bundles.
        let mut again = self::app();
        again.prefs.work_root = Some(root.clone());
        let extra = leftover_of(&a, &root, Some("third"));
        again.check_leftovers();
        assert!(again.recovery.is_some());
        again.discard_leftovers();
        assert!(again.recovery.is_none() && again.recovery_more.is_empty());
        for d in [&older, &extra, &cover] {
            assert!(!d.exists(), "{} is removed: {}", d.display(), again.status);
        }
        assert!(again.status.starts_with("Discarded"), "{}", again.status);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_leftover_whose_bundle_is_missing_moved_unreachable_or_older_is_asked_about_and_can_be_recovered() {
        let dir = temp_dir("recovery-missing");
        let root = dir.join("work");
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let bracket = dir.join("Bracket.scancraftz");
        app.save_project(bracket.clone());
        finish_job(&mut app);
        app.shutdown();
        let parts = dir.join("parts");
        std::fs::create_dir_all(&parts).unwrap();
        let (lid, cover, gear) = (parts.join("Lid.scancraftz"), dir.join("Cover.scancraftz"), dir.join("Gear.scancraftz"));
        std::fs::copy(&bracket, &lid).unwrap();
        std::fs::copy(&bracket, &cover).unwrap();
        std::fs::copy(&bracket, &gear).unwrap();
        // Saved, then the app was ended: none of the folders holds a change of its own.
        let gone = leftover_of(&bracket, &root, None);
        let moved = leftover_of(&lid, &root, None);
        let older = leftover_of(&cover, &root, None);
        // Then the bundle was deleted, its folder renamed on the same drive, and an older copy
        // put back.
        std::fs::remove_file(&bracket).unwrap();
        std::fs::rename(&parts, dir.join("parts-old")).unwrap();
        let earlier = std::time::SystemTime::now() - std::time::Duration::from_secs(3600);
        std::fs::File::options().write(true).open(&cover).unwrap().set_modified(earlier).unwrap();
        // A bundle on a drive that is not connected (Windows: a drive letter nobody uses).
        #[cfg(windows)]
        let offline = {
            let letter = ('D'..='Z').rev().find(|c| !std::path::Path::new(&format!("{c}:\\")).exists()).expect("a free drive letter");
            let d = leftover_of(&gear, &root, None);
            let state_file = d.join(scancraft_io::workdir::STATE_FILE);
            let mut state: serde_json::Value = serde_json::from_slice(&std::fs::read(&state_file).unwrap()).unwrap();
            state["bundle"] = serde_json::Value::String(format!("{letter}:\\Parts\\Gear.scancraftz"));
            std::fs::write(&state_file, serde_json::to_vec(&state).unwrap()).unwrap();
            d
        };
        #[cfg(windows)]
        let expected = 4;
        #[cfg(not(windows))]
        let expected = 3;

        let mut next = self::app();
        next.prefs.work_root = Some(root.clone());
        next.check_leftovers();
        for d in [&gone, &moved, &older] {
            assert!(d.exists(), "{} may be the only copy: never removed quietly", d.display());
        }
        assert_eq!(next.recovery.as_ref().map(Vec::len), Some(expected), "{}", next.recovery_message());
        let message = next.recovery_message();
        assert!(message.contains("Bracket.scancraftz: no changed files; the bundle file is missing: this folder may be the only copy"), "{message}");
        assert!(message.contains("Lid.scancraftz: no changed files; the bundle's folder is gone: this folder may be the only copy; Open it and save it in a new place"), "{message}");
        assert!(message.contains("Cover.scancraftz: no changed files; the bundle there is older than this folder"), "{message}");
        #[cfg(windows)]
        {
            assert!(offline.exists());
            assert!(message.contains("Gear.scancraftz: no changed files; the bundle's drive cannot be reached: this folder may be the only copy"), "{message}");
        }
        // The question reads no file while it is shown: the bundles stand as they did when it
        // was put (the check was done once).
        std::fs::remove_file(&cover).unwrap();
        assert_eq!(next.recovery_message(), message, "drawn every frame from what was looked at once");

        // Open works without the bundle file, and Save writes it again.
        next.recovery = None;
        next.recover_project(gone.clone());
        finish_job(&mut next);
        assert_eq!(next.passes.len(), 1, "{}", next.status);
        assert!(next.dirty() && next.status.contains("bundle file was missing: Save writes it again"), "{}", next.status);
        let path = next.project.path.clone().unwrap();
        assert_eq!(path, bracket);
        next.save_project(path);
        finish_job(&mut next);
        assert_eq!(bundle_passes(&bracket), 1, "{}", next.status);
        next.close_active_tab();
        assert!(!gone.exists());

        // Without the bundle's folder nothing can be locked beside it: the folder opens as a
        // recovered copy that Save puts in a new place, and stays itself.
        let mut other = self::app();
        other.prefs.work_root = Some(root.clone());
        other.recover_project(moved.clone());
        finish_job(&mut other);
        assert_eq!(other.passes.len(), 1, "{}", other.status);
        assert!(other.dirty(), "a recovered copy holds unsaved work");
        assert!(other.project.path.is_none() && other.project.name.ends_with("(recovered)"), "{:?}", other.project.name);
        assert!(other.status.contains("bundle's folder is gone: Save asks for a new place"), "{}", other.status);
        let proposed = std::path::PathBuf::from(&other.settings.project_path);
        assert!(proposed.parent().is_some_and(|p| p.is_dir()) || !proposed.starts_with(&dir), "proposed where it can be saved: {}", proposed.display());
        let saved = dir.join("Lid (recovered).scancraftz");
        other.save_project(saved.clone());
        finish_job(&mut other);
        assert_eq!(bundle_passes(&saved), 1, "{}", other.status);
        assert!(!other.dirty(), "{}", other.status);
        other.close_active_tab();
        assert!(moved.exists(), "the working folder is never removed by a recovered copy; the next start offers it again");
        #[cfg(windows)]
        {
            other.recover_project(offline.clone());
            finish_job(&mut other);
            assert!(other.status.contains("bundle's drive cannot be reached: Save asks for a new place"), "{}", other.status);
            assert!(offline.exists());
            other.close_active_tab();
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_bundle_whose_drive_is_there_is_never_called_unreachable() {
        use super::project_ops::path_root;
        let here = std::env::current_dir().unwrap();
        let root = path_root(&here).expect("an absolute path has a root");
        assert!(root.is_dir() && here.starts_with(&root));
        assert_eq!(path_root(std::path::Path::new("relative/x.scancraftz")), None);
        #[cfg(windows)]
        {
            assert_eq!(path_root(std::path::Path::new(r"D:\Projects\Bracket\Bracket.scancraftz")), Some(std::path::PathBuf::from(r"D:\")));
            assert_eq!(path_root(std::path::Path::new(r"\\server\share\Bracket\Bracket.scancraftz")), Some(std::path::PathBuf::from(r"\\server\share\")));
        }
    }

    #[test]
    fn one_bundle_reached_by_two_spellings_is_one_entry_in_the_recovery_question() {
        let dir = temp_dir("recovery-alias");
        let root = dir.join("work");
        let real = dir.join("real");
        std::fs::create_dir_all(&real).unwrap();
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let bundle = real.join("Bracket.scancraftz");
        app.save_project(bundle.clone());
        finish_job(&mut app);
        app.shutdown();
        // A second way to the same folder (a junction here; a mapped drive and its network path
        // in practice).
        let alias = dir.join("alias");
        #[cfg(windows)]
        {
            let ok = std::process::Command::new("cmd").arg("/C").arg("mklink").arg("/J").arg(&alias).arg(&real).output().unwrap();
            assert!(ok.status.success(), "{}", String::from_utf8_lossy(&ok.stderr));
        }
        #[cfg(unix)]
        std::os::unix::fs::symlink(&real, &alias).unwrap();
        let first = leftover_of(&bundle, &root, Some("first"));
        let second = leftover_of(&alias.join("Bracket.scancraftz"), &root, Some("second"));
        assert!(!crate::storage::same_path(&bundle, &alias.join("Bracket.scancraftz")));

        let mut next = self::app();
        next.prefs.work_root = Some(root.clone());
        next.check_leftovers();
        let message = next.recovery_message();
        assert_eq!(next.recovery.as_ref().map(Vec::len), Some(1), "{message}");
        assert!(message.contains("Bracket.scancraftz: 2 working folders"), "{message}");
        assert!(first.exists() && second.exists());
        let _ = std::fs::remove_dir_all(&alias);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn raw_recordings_are_copied_only_into_bundles_that_take_them_and_save_keeps_them() {
        let dir = temp_dir("raw-contents");
        let root = dir.join("work");
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let folder = dir.join("Bracket");
        app.save_project(folder.clone());
        finish_job(&mut app);
        std::fs::write(folder.join("pass-1").join("raw.bin"), [5u8; 2000]).unwrap();
        let has_raw = |bundle: &std::path::Path| scancraft_io::bundle::Bundle::open(bundle).unwrap().read("pass-1/raw.bin").is_ok();

        // Default settings leave raw recordings out: nothing is copied into the working folder.
        let small = dir.join("Small.scancraftz");
        app.save_project(small.clone());
        finish_job(&mut app);
        let work = app.project.store.work_dir().expect("a bundle tab");
        assert!(!work.join("pass-1").join("raw.bin").exists(), "{}", app.status);
        assert!(!has_raw(&small));

        // With them switched on they go into the bundle.
        // (Back to the folder project.)
        let folder_lock = scancraft_io::lock::LockFile::lock_project(&folder).unwrap();
        std::mem::replace(&mut app.project.store, crate::storage::Store::folder(folder_lock, None)).close();
        app.prefs.bundle_contents.raw_recordings = true;
        let full = dir.join("Full.scancraftz");
        app.save_project(full.clone());
        finish_job(&mut app);
        assert!(app.project.store.is_bundle() && has_raw(&full), "{}", app.status);

        // Switched off again, a plain Save of that bundle still keeps what it holds.
        app.prefs.bundle_contents.raw_recordings = false;
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        app.save_project(full.clone());
        finish_job(&mut app);
        assert_eq!(bundle_passes(&full), 2, "{}", app.status);
        assert!(has_raw(&full), "Save never drops what the bundle holds");
        app.shutdown();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn queued_opens_never_replace_an_open_tab() {
        let dir = temp_dir("queued-opens");
        let root = dir.join("work");
        // Two folder projects to open.
        let mut maker = app();
        let (a, b) = (dir.join("A"), dir.join("B"));
        for p in [&a, &b] {
            add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
            maker.save_project(p.clone());
            finish_job(&mut maker);
            release(&mut maker);
            maker.passes.clear();
        }
        // A bundle tab with unsaved changes.
        let mut app = app();
        app.prefs.work_root = Some(root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let bundle = dir.join("T.scancraftz");
        app.save_project(bundle.clone());
        finish_job(&mut app);
        let work = app.project.store.work_dir().unwrap();
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        assert!(app.dirty());
        // Two projects dropped at once: the first opens, the second waits.
        app.request_open(crate::storage::OpenRequest::Path(a.clone()));
        app.request_open(crate::storage::OpenRequest::Path(b.clone()));
        assert_eq!(app.pending_open.len(), 1);
        finish_job(&mut app);
        assert_eq!(app.tabs.len(), 2, "A opened in a new tab although B waits: {}", app.status);
        assert!(work.exists(), "the bundle tab's working folder is kept");
        app.poll_jobs();
        finish_job(&mut app);
        assert_eq!(app.tabs.len(), 3, "{}", app.status);
        app.switch_tab(0);
        assert_eq!(app.passes.len(), 2, "the bundle tab is unchanged");
        assert!(app.dirty() && app.project.store.work_dir() == Some(work.clone()));
        app.shutdown();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn save_all_saves_every_tab_even_when_an_open_arrives_meanwhile() {
        let dir = temp_dir("save-all-open");
        let (a, b, c) = (dir.join("A"), dir.join("B"), dir.join("C"));
        let mut maker = app();
        add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
        maker.save_project(c.clone());
        finish_job(&mut maker);
        release(&mut maker);
        let mut app = app();
        for (i, p) in [&a, &b].into_iter().enumerate() {
            if i > 0 {
                app.new_tab();
            }
            add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
            app.save_project(p.clone());
            finish_job(&mut app);
            add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        }
        assert_eq!(app.dirty_names().len(), 2);
        app.save_all_then_quit();
        // A double-click on C while the first save runs.
        app.request_open(crate::storage::OpenRequest::Path(c.clone()));
        for _ in 0..4 {
            finish_job(&mut app);
            app.poll_jobs();
        }
        finish_job(&mut app);
        assert!(!app.any_dirty(), "both tabs saved: {}", app.status);
        assert_eq!(scancraft_io::project::load_project(&b).unwrap().0.passes.len(), 2);
        assert_eq!(scancraft_io::project::load_project(&a).unwrap().0.passes.len(), 2);
        assert!(!app.close_window && !app.quit_confirmed, "the quit stops for the project that was opened");
        assert_eq!(app.tabs.len(), 3, "C opened: {}", app.status);
        app.shutdown();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn working_folders_under_an_earlier_root_are_still_recovered() {
        let dir = temp_dir("old-root");
        let (old_root, new_root) = (dir.join("work-old"), dir.join("work-new"));
        let mut app = app();
        app.prefs.work_root = Some(old_root.clone());
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let bundle = dir.join("Bracket.scancraftz");
        app.save_project(bundle.clone());
        finish_job(&mut app);
        let work = app.project.store.work_dir().unwrap();
        // The root is changed while the bundle is open.
        app.prefs.set_work_root(new_root.clone());
        // Nothing is saved into the earlier root either.
        app.save_project(work.join("inside"));
        assert!(app.busy.is_none() && app.status.contains("unpacked"), "{}", app.status);
        std::fs::write(work.join("pass-1").join("notes.txt"), b"unsaved").unwrap();
        crash(std::mem::take(&mut app.project.store), &work, &bundle);
        let mut next = self::app();
        next.prefs = app.prefs.clone();
        next.check_leftovers();
        assert_eq!(next.recovery.as_ref().map(Vec::len), Some(1), "the earlier root is checked");
        assert_eq!(next.prefs.past_work_roots, vec![old_root.clone()], "kept while something is left in it");
        next.discard_leftovers();
        next.check_leftovers();
        assert!(next.prefs.past_work_roots.is_empty(), "forgotten once empty");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_save_form_switches_between_folder_and_bundle_paths() {
        use crate::ui_panels::switch_save_form;
        assert_eq!(switch_save_form(r"C:\Scans\Bracket", true), r"C:\Scans\Bracket.scancraftz");
        assert_eq!(switch_save_form(r"C:\Scans\Bracket\", true), r"C:\Scans\Bracket.scancraftz");
        assert_eq!(switch_save_form(r"C:\Scans\Bracket.SCANCRAFTZ", false), r"C:\Scans\Bracket");
        assert_eq!(switch_save_form(r"C:\Scans\Bracket.scancraftz", true), r"C:\Scans\Bracket.scancraftz");
        assert_eq!(switch_save_form("", true), "");
    }

    // ------------------------------------------------------------ capture records and replay

    /// Runs the app's event loop until `done`, at most `limit`.
    fn pump(app: &mut ScanCraftApp, limit: Duration, what: &str, done: &dyn Fn(&ScanCraftApp) -> bool) {
        let t0 = Instant::now();
        let ctx = egui::Context::default();
        while !done(app) {
            assert!(t0.elapsed() < limit, "timed out waiting for {what}: {}", app.status);
            app.poll_device_events();
            app.poll_updates(&ctx);
            app.poll_jobs();
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// Rows of the pass's tracking log.
    fn logged(app: &ScanCraftApp, id: u32) -> usize {
        app.passes.iter().find(|p| p.id == id).and_then(|p| p.meta.capture.as_ref()).map_or(0, |c| c.lock().unwrap().rows.len())
    }

    /// One capture of `frames` processed frames with the simulator (`config`'s mode), stopped
    /// cleanly. Returns the pass id.
    fn capture_pass(app: &mut ScanCraftApp, config: ScanConfig, frames: usize) -> u32 {
        app.scan_config.turntable_mode = config.turntable_mode;
        app.scan_config.tracking = config.tracking;
        app.scan_config.color_texture = config.color_texture;
        app.start_scan();
        pump(app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running);
        let id = app.active_pass.unwrap();
        pump(app, Duration::from_secs(120), "frames to be tracked", &|a| logged(a, id) >= frames);
        app.stop_scan();
        pump(app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(app, id);
        id
    }

    fn simulator(app: &mut ScanCraftApp, motion: scancraft_driver::mock::MockMotion) {
        let device = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() }).with_motion(motion);
        app.connect_device(Box::new(device), "mock");
        pump(app, Duration::from_secs(60), "the simulator", &|a| a.connection.is_some());
    }

    /// A simulator whose preview stream ends by itself after a few frames (as the Wi-Fi
    /// watchdog ends one with no packet for 30 s) and that counts the stops it is sent.
    struct EndingPreview {
        inner: scancraft_driver::MockDevice,
        stops: Arc<std::sync::atomic::AtomicUsize>,
    }

    #[async_trait::async_trait]
    impl scancraft_driver::ScannerDevice for EndingPreview {
        fn info(&self) -> &scancraft_driver::DeviceInfo {
            self.inner.info()
        }
        fn capabilities(&self) -> &scancraft_driver::ScannerCapabilities {
            self.inner.capabilities()
        }
        async fn start_preview(&mut self) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::PreviewFrame>, scancraft_driver::DriverError> {
            let mut frames = self.inner.start_preview().await?;
            let (tx, rx) = tokio::sync::mpsc::channel(4);
            tokio::spawn(async move {
                for _ in 0..3 {
                    let Some(f) = frames.recv().await else { break };
                    if tx.send(f).await.is_err() {
                        break;
                    }
                }
            });
            Ok(rx)
        }
        async fn stop_preview(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.stops.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            self.inner.stop_preview().await
        }
        async fn start_scan(&mut self, c: &ScanConfig) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::SensorFrame>, scancraft_driver::DriverError> {
            self.inner.start_scan(c).await
        }
        async fn pause_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.pause_scan().await
        }
        async fn resume_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.resume_scan().await
        }
        async fn stop_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.stop_scan().await
        }
        fn imu_stream(&mut self) -> Option<tokio::sync::broadcast::Receiver<scancraft_core::ImuSample>> {
            self.inner.imu_stream()
        }
        async fn set_parameter(&mut self, p: scancraft_driver::DeviceParam) -> Result<(), scancraft_driver::DriverError> {
            self.inner.set_parameter(p).await
        }
        async fn disconnect(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.disconnect().await
        }
    }

    /// A preview whose frames stop without a stop from the app (the Wi-Fi watchdog after 30 s
    /// without a packet) ends with a message and a stop to the scanner, instead of a frozen view
    /// that still says "Live preview". Live Preview starts it again.
    #[test]
    fn a_preview_whose_stream_ends_by_itself_is_stopped_and_said() {
        let mut app = app();
        let stops = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let inner = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() });
        app.connect_device(Box::new(EndingPreview { inner, stops: stops.clone() }), "mock");
        pump(&mut app, Duration::from_secs(60), "the preview after connecting", &|a| a.previewing);
        pump(&mut app, Duration::from_secs(60), "the end of the preview", &|a| !a.previewing);
        assert!(app.status.contains("Live preview ended"), "{}", app.status);
        assert!(app.updates.is_none() && !app.preview_starting && app.capture == Capture::Idle);
        let t0 = Instant::now();
        while stops.load(std::sync::atomic::Ordering::SeqCst) == 0 {
            assert!(t0.elapsed() < Duration::from_secs(30), "the scanner was never told to stop");
            std::thread::sleep(Duration::from_millis(5));
        }
        app.start_preview();
        pump(&mut app, Duration::from_secs(60), "Live Preview again", &|a| a.previewing);
    }

    fn capture_of(app: &ScanCraftApp, id: u32) -> crate::capture::SharedCapture {
        app.passes.iter().find(|p| p.id == id).and_then(|p| p.meta.capture.clone()).expect("a capture record")
    }

    #[test]
    fn a_scanned_pass_keeps_its_raw_stream_capture_record_and_tracking_log_and_replays_to_the_same_poses() {
        let dir = temp_dir("capture-record");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        // The simulator is recorded like a real scanner (its own wire format). (The test drive
        // may be nearly full: a lower free-space limit than the app's.)
        app.record_simulator = true;
        app.min_free_to_record = (200 << 20, 100 << 20);
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 90, ..Default::default() });
        let config = ScanConfig { color_texture: true, ..ScanConfig::default() };
        let id = capture_pass(&mut app, config, 30);
        let capture = capture_of(&app, id);
        let (rows, raw_main, raw_rgb, counts, bytes) = {
            let log = capture.lock().unwrap();
            (log.rows.len(), log.record.raw_main.clone(), log.record.raw_rgb.clone(), log.record.total_frames(), log.raw_bytes())
        };
        assert!(rows >= 30, "{rows} rows");
        assert_eq!((raw_main.as_deref(), raw_rgb.as_deref()), (Some("raw.bin"), Some("raw_rgb.bin")));
        assert_eq!(counts.processed as usize, rows);
        assert!(counts.tracking > 20 && counts.received >= counts.processed, "{counts:?}");
        // The recording is compressed: its file size is what raw_bytes() counts, the records' own
        // size is `bytes_in`.
        let (bytes_in, ratio) = {
            let log = capture.lock().unwrap();
            let main = &log.record.captures[0].recording;
            (main.get("bytes_in").and_then(|b| b.as_u64()).unwrap_or(0), main.get("compression_ratio").and_then(|b| b.as_f64()).unwrap_or(0.0))
        };
        assert!(bytes_in > 10 << 20, "record bytes {bytes_in}");
        assert!(bytes > 1 << 20 && bytes < bytes_in && ratio > 1.0, "file bytes {bytes}, ratio {ratio}");
        assert_eq!(app.passes[0].meta.raw_recording.as_deref(), Some("pass-1/raw.bin"));
        // Unsaved: recorded into the staging folder under the working-folder root.
        let staging = app.project.staging.clone().expect("a staging folder");
        assert!(staging.starts_with(dir.join("work")) && staging.join("pass-1/raw.bin").is_file());
        app.set_notes("Metal bracket, scanning spray (vanishes within hours)".into());
        assert!(app.dirty());

        // Save as a project folder: the recording moves in, the capture files are written.
        let folder = dir.join("Bracket");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert!(!app.dirty(), "{}", app.status);
        // (Frames in flight when Stop was pressed are logged after it; the save waited for the
        // recording to be written out.)
        let rows = logged(&app, 1);
        let bytes = app.raw_bytes(&app.passes[0]);
        for f in ["raw.bin", "raw_rgb.bin", "capture.json", "tracking.csv", "calibration/mock.json", "keyframes.bin"] {
            assert!(folder.join("pass-1").join(f).is_file(), "pass-1/{f} is missing: {}", app.status);
        }
        assert!(!staging.exists() && app.project.staging.is_none(), "the staging folder is gone once its recordings moved");
        let raw_size = std::fs::metadata(folder.join("pass-1/raw.bin")).unwrap().len();
        let file = scancraft_io::project::load_project(&folder).unwrap().0;
        assert_eq!(file.notes, "Metal bracket, scanning spray (vanishes within hours)");
        let device = &file.passes[0].device;
        assert!(device["serial_number"].as_str().unwrap().starts_with(scancraft_io::capture::SERIAL_HASH_PREFIX), "no serial number in the project: {device}");
        assert!(!std::fs::read_to_string(folder.join("pass-1/capture.json")).unwrap().contains("SIM-SCAN-001"));
        assert!(file.settings["saved_by"]["git_commit"].as_str().is_some_and(|c| !c.is_empty()));

        // And as a bundle with its raw recordings.
        app.prefs.bundle_contents.raw_recordings = true;
        let bundle = dir.join("Bracket.scancraftz");
        app.save_project(bundle.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        let mut b = scancraft_io::bundle::Bundle::open(&bundle).unwrap();
        for f in ["raw.bin", "raw_rgb.bin", "capture.json", "tracking.csv", "calibration/mock.json"] {
            assert!(b.read(&format!("pass-1/{f}")).is_ok(), "pass-1/{f} is not in the bundle");
        }
        assert_eq!(b.read("pass-1/raw.bin").unwrap().len() as u64, raw_size);
        release(&mut app);

        // Opened again: notes, capture record and tracking log are back.
        let mut other = self::app();
        other.prefs.work_root = Some(dir.join("work"));
        other.open_project(folder.clone());
        wait_for_jobs(&mut other, Duration::from_secs(60));
        assert_eq!(other.passes.len(), 1, "{}", other.status);
        assert_eq!(other.project.notes, "Metal bracket, scanning spray (vanishes within hours)");
        assert_eq!(logged(&other, 1), rows);
        assert_eq!(other.raw_bytes(&other.passes[0]), bytes, "the recorded size is shown after opening");
        release(&mut other);

        // Replayed from the project folder: the same frames give the same poses.
        let r = crate::replay::replay_pass(&folder, 1, crate::replay::ReplayFrames::Logged).unwrap();
        let c = r.comparison.unwrap();
        println!("replay: {} decoded, {} processed, {} missing; {c:?}", r.decoded, r.rows.len(), r.missing);
        assert_eq!((r.rows.len(), r.missing), (rows, 0));
        assert!(c.frames + 2 >= rows && c.max_translation_mm < 0.05 && c.max_rotation_deg < 0.01 && c.state_differs == 0, "{c:?}");
        // From the bundle, headless, as on the command line.
        assert_eq!(crate::replay::replay_pass_cli(&bundle, 1, false, Some(&dir.join("replay"))), 0);
        assert!(dir.join("replay/replay-pass-1.csv").is_file() && dir.join("replay/replay-pass-1.ply").is_file());
        // Every recorded frame, as offline re-processing does it.
        let all = crate::replay::replay_pass(&folder, 1, crate::replay::ReplayFrames::All).unwrap();
        assert!(all.rows.len() >= rows && all.decoded == all.rows.len());
        // A pass captured with the live AI mask on is flagged: its mask is not recorded, so the
        // replay sees the unmasked depth and cannot reproduce the live poses.
        assert!(r.ai_masked_sessions.is_empty(), "an unmasked capture was flagged");
        let record_file = folder.join("pass-1/capture.json");
        let mut record: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&record_file).unwrap()).unwrap();
        record["captures"][0]["live_ai"] = serde_json::Value::Bool(true);
        std::fs::write(&record_file, serde_json::to_string(&record).unwrap()).unwrap();
        let masked = crate::replay::replay_pass(&folder, 1, crate::replay::ReplayFrames::Logged).unwrap();
        assert_eq!(masked.ai_masked_sessions, vec![0], "a masked session without live_mask.bin must be named in the replay");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_ai_masked_simulator_pass_records_live_masks_and_replays_identically() {
        ai_masked_pass_replays_identically("ai-mask-replay", scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() });
    }

    #[test]
    fn an_ai_masked_pass_whose_colour_came_late_replays_identically() {
        // Every 4th frame has no colour live (it arrives late): such a frame cannot be masked and
        // is held; the others replay with the colour frame they had.
        ai_masked_pass_replays_identically("ai-mask-late-colour", scancraft_driver::mock::MockMotion { period_ms: 40, late_color_every: Some(4), ..Default::default() });
    }

    #[test]
    fn a_masked_pass_that_never_got_colour_replays_its_unmasked_frames() {
        // The scanner did not say this pass has no colour, so the mask starts on, holds the first
        // frames and then the worker's safety net turns it off: the later frames were tracked and
        // fused whole. The replay must process them the same way, not hold or mask them.
        let dir = temp_dir("ai-mask-net-replay");
        let folder = dir.join("NetProj");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        app.record_simulator = true;
        app.min_free_to_record = (200 << 20, 100 << 20);
        // Every frame's colour is dropped on the way (recorded, never delivered).
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 250, late_color_every: Some(1), ..Default::default() });
        app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(crate::live_ai::fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
        app.live_ai.set_lockstep(true);
        app.settings.live_ai_segment = true;
        app.sync_live_ai_setting();
        app.scan_config.color_texture = true;
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "capture running", &|a| a.capture == Capture::Running);
        let id = app.active_pass.unwrap();
        pump(&mut app, Duration::from_secs(120), "unmasked frames after the safety net", &|a| logged(a, id) >= 6);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "capture stopped", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        let live_rows = logged(&app, id);
        {
            let capture = capture_of(&app, id);
            let log = capture.lock().unwrap();
            let session = &log.record.captures[0];
            assert!(session.frames.ai_held > 0, "the first frames were held");
            assert!(session.live_mask_off_from.is_some(), "the record says from where the pass ran unmasked");
            assert!(session.events.iter().any(|e| e.what.starts_with("live AI mask off for this pass")));
        }
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        release(&mut app);
        let r = crate::replay::replay_pass(&folder, id, crate::replay::ReplayFrames::Logged).unwrap();
        let c = r.comparison.expect("comparison available");
        println!("net replay: {} rows of {live_rows}, {} missing; {c:?}", r.rows.len(), r.missing);
        assert_eq!((r.rows.len(), r.missing), (live_rows, 0));
        assert!(c.max_translation_mm < 0.05 && c.max_rotation_deg < 0.01 && c.state_differs == 0, "{c:?}");
        assert!(!r.tracker.fused_points().is_empty(), "the replay fused the unmasked frames");
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn ai_masked_pass_replays_identically(name: &str, motion: scancraft_driver::mock::MockMotion) {
        let dir = temp_dir(name);
        let folder = dir.join("AiMaskedProj");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        app.record_simulator = true;
        app.min_free_to_record = (200 << 20, 100 << 20);
        simulator(&mut app, motion);
        let fake = crate::live_ai::fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(fake));
        app.live_ai.set_lockstep(true);
        app.settings.live_ai_segment = true;
        app.sync_live_ai_setting();
        app.scan_config.color_texture = true;
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "capture running", &|a| a.capture == Capture::Running);
        let id = app.active_pass.unwrap();
        pump(&mut app, Duration::from_secs(60), "pre-click held", &|a| capture_of(a, id).lock().unwrap().record.total_frames().ai_held >= 3);
        app.trigger_live_ai(crate::live_ai::LiveAction::Include { nx: 0.5, ny: 0.5 });
        pump(&mut app, Duration::from_secs(60), "masked frames recorded", &|a| logged(a, id) >= 5);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "capture stopped", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        let live_rows = logged(&app, id);
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        release(&mut app);

        let mask_file = folder.join(scancraft_io::project::live_mask_path(id));
        assert!(mask_file.is_file(), "pass-{id}/live_mask.bin was not saved");
        let events = scancraft_io::live_mask::read_live_masks(&mask_file).unwrap();
        assert!(events.iter().any(|e| matches!(e, scancraft_io::live_mask::LiveMaskEvent::Prompt { .. })));
        assert!(events.iter().any(|e| matches!(e, scancraft_io::live_mask::LiveMaskEvent::Mask { .. })));

        let r = crate::replay::replay_pass(&folder, id, crate::replay::ReplayFrames::Logged).unwrap();
        assert!(r.ai_masked_sessions.is_empty(), "live_mask.bin recorded so replay is masked: {:?}", r.ai_masked_sessions);
        let c = r.comparison.expect("comparison available");
        assert_eq!((r.rows.len(), r.missing), (live_rows, 0));
        assert!(c.max_translation_mm < 0.05 && c.max_rotation_deg < 0.01 && c.state_differs == 0, "{c:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_scan_with_the_live_mask_on_and_no_colour_frames_tracks_and_fuses_instead_of_hanging() {
        // The scanner says this mode scans without colour on its link (as the POP 4 does for
        // Cross Lines + Marker over USB): with the mask on, the pass used to hold every frame on
        // "Click the object in the colour view to start". It is captured whole now, the user is
        // told why before and at the start, and the setting stays on.
        let why = "Full-field HD + Feature over this link sends no colour";
        let mut app = app();
        let device = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
            .with_motion(scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() })
            .with_color_off(scancraft_driver::LightSource::FullFieldHd, scancraft_driver::TrackingMode::Feature, why);
        simulator_device(&mut app, device);
        app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(crate::live_ai::fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
        app.live_ai.set_lockstep(true);
        app.settings.live_ai_segment = true;
        app.sync_live_ai_setting();
        app.scan_config.color_texture = true;
        app.stage = Stage::Scan;
        app.ai_status = ai_ready();
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let text = live_ai_texts(&mut app, &ctx);
        assert!(text.contains(&format!("Live mask off for the next pass · {why}")), "said before Start: {text}");
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "capture running", &|a| a.capture == Capture::Running);
        assert!(app.status.contains(&format!("live mask off for this pass · {why}")), "said at the start: {}", app.status);
        let id = app.active_pass.unwrap();
        pump(&mut app, Duration::from_secs(120), "frames to be tracked", &|a| logged(a, id) >= 8);
        assert_eq!(app.live_ai.hud().phase, crate::live_ai::LivePhase::PassOff(why.into()));
        assert_eq!(app.live_ai_message(), None, "the pill shows the tracking, not a request to click");
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "capture stopped", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        let pass = app.passes.iter().find(|p| p.id == id).unwrap();
        assert!(!pass.layer.cloud.points.is_empty(), "the pass fused points");
        let capture = capture_of(&app, id);
        let log = capture.lock().unwrap();
        let session = &log.record.captures[0];
        assert!(!session.live_ai, "an unmasked pass is not recorded as masked");
        assert_eq!(session.frames.ai_held, 0, "no frame was held");
        drop(log);
        assert!(app.settings.live_ai_segment && app.live_ai.is_enabled(), "the setting stays on for the next pass");
    }

    #[test]
    fn continuing_a_pass_tracked_on_the_object_keeps_it_on_the_object_also_after_reopening() {
        use crate::live_ai::SceneChoice;
        use scancraft_io::live_mask::{GateDecision, LiveMaskEvent, TrackBasis};
        let dir = temp_dir("continue-basis");
        let folder = dir.join("ObjectPass");
        let live_ai_app = |dir: &std::path::Path| {
            let mut app = recording_app(dir);
            app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(crate::live_ai::fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
            app.live_ai.set_lockstep(true);
            app.settings.live_ai_segment = true;
            app.sync_live_ai_setting();
            app.scan_config.color_texture = true;
            app.scan_config.turntable_mode = scancraft_driver::types::TurntableMode::HandheldFreeform;
            app
        };
        // A continued session starts without a lock: click on the object, then collect masked frames.
        let continue_with_click = |app: &mut ScanCraftApp, id: u32, frames: usize| {
            let before = logged(app, id);
            app.continue_scan(id);
            pump(app, Duration::from_secs(60), "the capture to continue", &|a| a.capture == Capture::Running);
            app.trigger_live_ai(crate::live_ai::LiveAction::Include { nx: 0.5, ny: 0.5 });
            pump(app, Duration::from_secs(120), "frames to be tracked", &|a| logged(a, id) >= before + frames);
            app.stop_scan();
            pump(app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
            settle_capture(app, id);
        };
        let mut app = live_ai_app(&dir);
        // The first capture tracks on the object (Object moves).
        app.live_ai.set_scene_choice(SceneChoice::ObjectMoves);
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "capture running", &|a| a.capture == Capture::Running);
        let id = app.active_pass.unwrap();
        pump(&mut app, Duration::from_secs(60), "pre-click held", &|a| capture_of(a, id).lock().unwrap().record.total_frames().ai_held >= 2);
        app.trigger_live_ai(crate::live_ai::LiveAction::Include { nx: 0.5, ny: 0.5 });
        pump(&mut app, Duration::from_secs(60), "masked frames", &|a| logged(a, id) >= 4);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "capture stopped", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        let pass_basis = |app: &ScanCraftApp| app.passes.iter().find(|p| p.id == id).and_then(|p| p.meta.track_basis);
        assert_eq!(pass_basis(&app), Some(TrackBasis::Object), "the worker told the app what the model was made on");
        // The user picks Scanner moves and continues the pass: its model has no background, so every
        // masked frame of the new session stays on the object.
        app.live_ai.set_scene_choice(SceneChoice::ScannerMoves);
        let masked_bases = |app: &ScanCraftApp, session: u32| -> Vec<TrackBasis> {
            capture_of(app, id)
                .lock()
                .unwrap()
                .live_masks
                .iter()
                .filter_map(|e| match e {
                    LiveMaskEvent::Gate { segment, decision: GateDecision::Masked, basis, .. } if *segment == session => Some(*basis),
                    _ => None,
                })
                .collect()
        };
        let first = masked_bases(&app, 0);
        assert!(!first.is_empty() && first.iter().all(|b| *b == TrackBasis::Object), "{first:?}");
        continue_with_click(&mut app, id, 4);
        let second = masked_bases(&app, 1);
        assert!(second.len() >= 3 && second.iter().all(|b| *b == TrackBasis::Object), "the continued session: {second:?}");

        // Saved and reopened: the field comes back, and without it the recorded gates say the same.
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        release(&mut app);
        app.disconnect();
        drop(app);
        let mut again = live_ai_app(&dir);
        again.open_project(folder.clone());
        wait_for_jobs(&mut again, Duration::from_secs(60));
        assert_eq!(pass_basis(&again), Some(TrackBasis::Object), "{}", again.status);
        let pass = again.passes.iter_mut().find(|p| p.id == id).unwrap();
        pass.meta.track_basis = None;
        assert_eq!(pass.meta.model_basis(), Some(TrackBasis::Object), "a pass saved before the field: from its gates");
        again.live_ai.set_scene_choice(SceneChoice::ScannerMoves);
        continue_with_click(&mut again, id, 3);
        let third = masked_bases(&again, 2);
        assert!(third.len() >= 2 && third.iter().all(|b| *b == TrackBasis::Object), "the reopened pass, continued: {third:?}");
        release(&mut again);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_pass_whose_colour_frames_came_late_replays_with_the_colour_frames_it_had_live() {
        // The simulator's colour stream lags on every 3rd frame: live, that frame is delivered
        // without colour, yet its colour frame is in the recording. Replaying must give the frame
        // no colour too (it used to pair the whole colour recording and gave it the late frame).
        let dir = temp_dir("late-colour-replay");
        let folder = dir.join("LateColour");
        let mut app = recording_app_motion(&dir, scancraft_driver::mock::MockMotion { period_ms: 40, late_color_every: Some(3), ..Default::default() });
        let id = capture_pass(&mut app, ScanConfig { color_texture: true, ..ScanConfig::default() }, 24);
        let live: Vec<_> = capture_of(&app, id).lock().unwrap().rows.clone();
        assert!(live.iter().any(|r| r.color == ColorPairing::None), "some frames had no colour live");
        assert!(live.iter().any(|r| matches!(r.color, ColorPairing::Frame(ts) if ts == r.device_ms)), "others had their own");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        release(&mut app);

        // The log is saved with the pairing and read back.
        let saved = scancraft_io::capture::read_tracking_log(&folder.join(scancraft_io::capture::tracking_log_path(id))).unwrap();
        assert_eq!(saved.iter().map(|r| r.color).collect::<Vec<_>>(), live.iter().map(|r| r.color).collect::<Vec<_>>());

        let r = crate::replay::replay_pass(&folder, id, crate::replay::ReplayFrames::Logged).unwrap();
        let c = r.comparison.unwrap();
        assert_eq!((r.rows.len(), r.missing), (live.len(), 0));
        assert_eq!(c.color_differs, 0, "every frame got the colour frame it had live: {c:?}");
        assert_eq!((r.color_logged, r.color_by_rule), (live.len(), 0));
        assert_eq!(r.rows.iter().map(|x| x.color).collect::<Vec<_>>(), live.iter().map(|x| x.color).collect::<Vec<_>>());
        assert!(c.max_translation_mm < 0.0001 && c.max_rotation_deg < 0.001 && c.state_differs == 0, "{c:?}");

        // A pass recorded before the pairing was logged (no colour column) falls back to the
        // whole-recording pairing, says so, and pairs the late frames with colour the live run lacked.
        let log = folder.join(scancraft_io::capture::tracking_log_path(id));
        let text = std::fs::read_to_string(&log).unwrap();

        // Frames the live run never processed have no row and no pairing; they are decoded but not
        // replayed, so they are not "paired by the driver's rule" and raise no warning.
        let rows_at: Vec<usize> = text.lines().enumerate().filter(|(_, l)| !l.starts_with('#') && !l.starts_with("segment,") && !l.is_empty()).map(|(i, _)| i).collect();
        assert!(rows_at.len() > 6);
        let skipped = [rows_at[3], rows_at[4]];
        let thinned: Vec<&str> = text.lines().enumerate().filter(|(i, _)| !skipped.contains(i)).map(|(_, l)| l).collect();
        std::fs::write(&log, thinned.join("\n")).unwrap();
        let thin = crate::replay::replay_pass(&folder, id, crate::replay::ReplayFrames::Logged).unwrap();
        assert_eq!((thin.color_logged, thin.color_by_rule), (live.len() - 2, 0), "frames without a row are not counted as paired by the rule");
        std::fs::write(&log, &text).unwrap();

        let old: Vec<String> = text.lines().map(|l| if l.starts_with('#') || l.starts_with("segment,") { l.replace(",color_ms", "") } else { l.rsplit_once(',').unwrap().0.to_string() }).collect();
        std::fs::write(&log, old.join("\n")).unwrap();
        let old_replay = crate::replay::replay_pass(&folder, id, crate::replay::ReplayFrames::Logged).unwrap();
        assert_eq!((old_replay.color_logged, old_replay.color_by_rule), (0, live.len()));
        let paired_late = old_replay.rows.iter().zip(&live).filter(|(a, b)| b.color == ColorPairing::None && matches!(a.color, ColorPairing::Frame(_))).count();
        assert!(paired_late > 0, "the old pairing gives frames a colour frame they did not have live");
        assert_eq!(old_replay.comparison.unwrap().color_differs, 0, "an unlogged pairing is not compared");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    #[ignore = "requires a local project with recorded RGB and a coloured subject"]
    fn stored_colour_project_rebuilds_with_chromatic_points() {
        let path = std::path::PathBuf::from(std::env::var("SCANCRAFT_COLOUR_PROJECT").unwrap());
        let project = crate::project::load(&path).unwrap();
        let pass = project.passes.into_iter().find(|p| !p.rgb_keyframes.is_empty()).unwrap();
        let loaded = crate::project::rebuild(pass);
        let chromatic = loaded.points.iter().filter(|p| p.color.r.abs_diff(p.color.b) > 40).count();
        println!("{chromatic} of {} points with red-blue difference above 40", loaded.points.len());
        assert!(chromatic > 0);
    }

    #[test]
    fn scanner_colour_survives_stop_save_reopen_and_pass_selection() {
        let dir = temp_dir("colour-reopen");
        let mut live = app();
        live.prefs.work_root = Some(dir.join("work"));
        simulator(&mut live, scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() });
        let id = capture_pass(&mut live, ScanConfig { color_texture: true, ..Default::default() }, 12);
        let check = |app: &ScanCraftApp| {
            let layer = &app.passes.iter().find(|p| p.id == id).unwrap().layer;
            assert!(layer.cloud.points.iter().any(|p| p.color.r.abs_diff(p.color.b) > 40));
            assert_eq!(app.display_shading(), PointShading::Vertex);
        };
        check(&live);
        let folder = dir.join("Colour");
        live.save_project(folder.clone());
        wait_for_jobs(&mut live, Duration::from_secs(60));
        release(&mut live);
        let mut opened = app();
        opened.prefs.work_root = Some(dir.join("work"));
        opened.open_project(folder);
        wait_for_jobs(&mut opened, Duration::from_secs(60));
        opened.selection = Some(Node::Pass(id));
        check(&opened);
        opened.manual_point_shading = true;
        assert_eq!(opened.display_shading(), PointShading::Lit);
        release(&mut opened);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_counts_shown_at_stop_are_what_is_saved_and_what_reopens() {
        let dir = temp_dir("stop-counts");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        app.record_simulator = true;
        app.min_free_to_record = (200 << 20, 100 << 20);
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() });
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 12);
        // The worker has ended and the app has taken its last frame: the pass shows what the
        // tracker holds, counts the frames the worker processed, and the status line says so.
        let rows = logged(&app, id);
        let (fused, frames_record) = {
            let p = app.passes.iter().find(|p| p.id == id).unwrap();
            (p.tracker.lock().unwrap().fused_points().len(), p.meta.capture.as_ref().unwrap().lock().unwrap().record.total_frames().processed)
        };
        let shown = app.passes.iter().find(|p| p.id == id).unwrap();
        assert_eq!(shown.layer.len(), fused, "the pass shows the tracker's final points");
        assert_eq!(shown.frames as usize, rows, "frames shown = tracking.csv rows");
        assert_eq!(frames_record as usize, rows);
        assert!(app.status.contains(&point_count(fused)), "{} (tracker holds {fused})", app.status);
        assert!(app.pending_final.is_empty());
        let (points, frames) = (shown.layer.len(), shown.frames);

        let folder = dir.join("Counts");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        let file = scancraft_io::project::load_project(&folder).unwrap().0;
        assert_eq!(file.passes[0].frames as usize, rows, "the saved frames field = tracking.csv rows");
        release(&mut app);
        let mut other = self::app();
        other.prefs.work_root = Some(dir.join("work"));
        other.open_project(folder.clone());
        wait_for_jobs(&mut other, Duration::from_secs(60));
        assert_eq!((other.passes[0].layer.len(), other.passes[0].frames), (points, frames), "{}", other.status);
        release(&mut other);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn raw_recording_can_be_turned_off_and_the_simulator_is_not_recorded_by_default() {
        let dir = temp_dir("capture-off");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 90, ..Default::default() });
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        {
            let log = capture_of(&app, id);
            let log = log.lock().unwrap();
            assert!(log.record.raw_main.is_none() && log.rows.len() >= 5, "a capture record and log, no recording");
        }
        assert!(app.project.staging.is_none(), "nothing was staged");
        app.record_simulator = true;
        app.prefs.record_raw = false;
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        let log = capture_of(&app, id);
        let log = log.lock().unwrap();
        assert!(log.record.raw_main.is_none());
        assert!(log.record.captures[0].events.iter().any(|e| e.what.contains("turned off")), "{:?}", log.record.captures[0].events);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn turntable_passes_with_feature_and_marker_tracking_record_their_region_replay_and_align_with_a_handheld_pass() {
        let dir = temp_dir("capture-turntable");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        app.record_simulator = true;
        app.min_free_to_record = (200 << 20, 100 << 20);
        // A manual turntable at ~20 degrees a second, ~7 frames a second as the POP 4 delivers.
        simulator(&mut app, scancraft_driver::mock::MockMotion { turntable_step_rad: 2.5f32.to_radians(), period_ms: 140, ..Default::default() });
        assert!(app.modes().unwrap().can_scan(scancraft_driver::LightSource::FullFieldHd, scancraft_driver::TrackingMode::Marker, scancraft_driver::ObjectType::General));
        let turntable = |tracking| ScanConfig { turntable_mode: scancraft_driver::TurntableMode::TurntableContinuous, tracking, color_texture: false, ..ScanConfig::default() };
        let mut ids = Vec::new();
        for tracking in [scancraft_driver::TrackingMode::Feature, scancraft_driver::TrackingMode::Marker] {
            let id = capture_pass(&mut app, turntable(tracking), 50);
            let log = capture_of(&app, id);
            let log = log.lock().unwrap();
            let f = log.record.total_frames();
            let region = &log.record.turntable["region"];
            println!("turntable {tracking:?}: {f:?}; region {region}");
            assert_eq!(log.record.turntable["mode"], "TurntableContinuous");
            assert!(region["radius_mm"].as_f64().is_some_and(|r| r > 60.0 && r < 250.0), "the capture volume is recorded: {region}");
            assert!(f.lost * 10 <= f.processed && f.tracking + f.slow >= 40, "{tracking:?}: {f:?}");
            // The object turned under the fixed scanner: the tracked sensor orbits it.
            let first = log.rows.iter().find(|r| r.has_pose()).unwrap();
            let last = log.rows.iter().rev().find(|r| r.state == "tracking").unwrap();
            let turned = glam::Quat::from_array(first.rotation).angle_between(glam::Quat::from_array(last.rotation)).to_degrees();
            let truth = (last.device_ms - first.device_ms) as f32 / 140.0 * 2.5;
            assert!((turned - truth).abs() < 3.0, "{tracking:?}: turned {turned:.1} deg, the turntable {truth:.1} deg");
            ids.push(id);
        }
        // A handheld pass of the same scene in the same project (the simulator orbits it).
        simulator_reconnect(&mut app, scancraft_driver::mock::MockMotion { period_ms: 90, ..Default::default() });
        let hand = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 60);
        let folder = dir.join("Turntable");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        // Replays of the turntable passes reproduce their live poses.
        for id in &ids {
            let r = crate::replay::replay_pass(&folder, *id, crate::replay::ReplayFrames::Logged).unwrap();
            let c = r.comparison.unwrap();
            println!("replay of turntable pass {id}: {c:?}");
            assert!(c.max_translation_mm < 0.05 && c.max_rotation_deg < 0.01 && c.state_differs == 0, "pass {id}: {c:?}");
        }
        // Align All places the turntable passes and the handheld one together.
        app.set_reference(hand);
        app.align_all();
        wait_for_jobs(&mut app, Duration::from_secs(240));
        assert!(app.poses_preview.is_some(), "{}", app.status);
        println!("align all: {}", app.status);
        app.accept_poses();
        for id in ids.iter().chain([&hand]) {
            let p = app.passes.iter().find(|p| p.id == *id).unwrap();
            assert!(p.meta.alignment.is_placed(), "pass {id}: {:?} ({})", p.meta.alignment, app.status);
        }
        // Against the simulator's ground truth: a pass's frame is its first tracked frame's
        // sensor frame, in the scene (turntable) frame at `scan_truth`.
        let first_frame = |id: u32| capture_of(&app, id).lock().unwrap().rows.iter().find(|r| r.has_pose()).map(|r| r.frame).unwrap();
        let hand_truth = scancraft_driver::MockDevice::scan_truth(&ScanConfig::default(), &scancraft_driver::mock::MockMotion { period_ms: 90, ..Default::default() }, first_frame(hand));
        let tt_motion = scancraft_driver::mock::MockMotion { turntable_step_rad: 2.5f32.to_radians(), period_ms: 140, ..Default::default() };
        for (id, tracking) in ids.iter().zip([scancraft_driver::TrackingMode::Feature, scancraft_driver::TrackingMode::Marker]) {
            let tt_truth = scancraft_driver::MockDevice::scan_truth(&turntable(tracking), &tt_motion, first_frame(*id));
            let want = scancraft_align::compose(&hand_truth.inverse(), &tt_truth);
            // (Make Reference keeps the project frame: compare with the handheld pass's place.)
            let placed = |i: u32| app.passes.iter().find(|p| p.id == i).unwrap().meta.transform;
            let got = scancraft_align::compose(&placed(hand).inverse(), &placed(*id));
            let (dt, da) = ((want.translation - got.translation).length(), want.rotation.angle_between(got.rotation).to_degrees());
            println!("pass {id} placed {dt:.2} mm / {da:.2} deg from the truth");
            assert!(dt < 3.0 && da < 1.0, "pass {id}: {dt:.2} mm / {da:.2} deg off");
        }
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Disconnects and connects a fresh simulator (another motion).
    fn simulator_reconnect(app: &mut ScanCraftApp, motion: scancraft_driver::mock::MockMotion) {
        app.disconnect();
        pump(app, Duration::from_secs(60), "the disconnect", &|a| a.connection.is_none() && !a.connecting);
        simulator(app, motion);
    }

    // ------------------------------------------------------------------ recordings kept safe

    /// A simulator app that records its raw streams like a real scanner.
    fn recording_app(dir: &std::path::Path) -> ScanCraftApp {
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        app.record_simulator = true;
        app.min_free_to_record = (200 << 20, 100 << 20);
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 90, ..Default::default() });
        app
    }

    /// Waits until the recorders of pass `id` have written everything out.
    fn recorded(app: &ScanCraftApp, id: u32) {
        let stats = capture_of(app, id).lock().unwrap().recording_stats();
        assert!(scancraft_driver::recording::wait_finished(&stats, Duration::from_secs(30)), "the recording of pass {id} is still being written");
    }

    /// Waits until the scan worker of pass `id` has ended. A stop ends the capture from the event
    /// loop while the worker is still processing the frame it had queued (at most one: the
    /// interface channel closes with the stop, which ends it after that frame); the worker logs
    /// that frame's row and then writes the pass's capture files itself, so when this returns the
    /// files match the log (the app's own stop write may have come first).
    fn settle_capture(app: &mut ScanCraftApp, id: u32) {
        let t0 = Instant::now();
        while (app.scan_workers.running(id) > 0 || app.pending_final.contains(&id)) && t0.elapsed() < Duration::from_secs(120) {
            app.poll_device_events();
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(app.scan_workers.running(id), 0, "a scan worker did not end");
    }

    /// Continues pass `id` for `frames` more processed frames, stopped cleanly.
    fn continue_pass(app: &mut ScanCraftApp, id: u32, frames: usize) {
        let before = logged(app, id);
        app.continue_scan(id);
        pump(app, Duration::from_secs(60), "the capture to continue", &|a| a.capture == Capture::Running);
        pump(app, Duration::from_secs(120), "frames to be tracked", &|a| logged(a, id) >= before + frames);
        app.stop_scan();
        pump(app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(app, id);
    }

    fn file_len(p: &std::path::Path) -> u64 {
        std::fs::metadata(p).map(|m| m.len()).unwrap_or(0)
    }

    #[test]
    fn a_pass_recorded_but_never_saved_keeps_its_id_and_its_recording_after_a_crash() {
        let dir = temp_dir("crash-pass-id");
        let folder = dir.join("Bracket");
        let mut app = recording_app(&dir);
        capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert!(!app.dirty(), "{}", app.status);
        // Pass 2 is recorded straight into the project folder, then the app stops without saving.
        let second = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        assert_eq!(second, 2);
        recorded(&app, second);
        let raw = folder.join("pass-2/raw.bin");
        let size = file_len(&raw);
        assert!(size > 0);
        release(&mut app);
        app.disconnect();
        drop(app);

        let mut again = recording_app(&dir);
        again.open_project(folder.clone());
        wait_for_jobs(&mut again, Duration::from_secs(60));
        assert_eq!(again.passes.len(), 1, "{}", again.status);
        assert_eq!(again.unsaved_pass_folders(), vec![2]);
        assert!(again.status.contains("pass-2") && again.status.contains("not in the project"), "{}", again.status);
        let next = capture_pass(&mut again, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        assert_eq!(next, 3, "the id of the unsaved pass folder is not used again");
        recorded(&again, next);
        assert_eq!(file_len(&raw), size, "the unsaved recording was written over");
        assert!(folder.join("pass-3/raw.bin").is_file());
        release(&mut again);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn staged_recordings_that_could_not_be_moved_are_kept_until_a_save_moves_them() {
        let dir = temp_dir("staging-kept");
        let folder = dir.join("Bracket");
        let mut app = recording_app(&dir);
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 8);
        recorded(&app, id);
        let staging = app.project.staging.clone().expect("a staging folder");
        let session0 = file_len(&staging.join("pass-1/raw.bin"));
        // The move into the project fails (as a copy onto a full drive does): a folder where the
        // file should go.
        std::fs::create_dir_all(folder.join("pass-1/raw.bin")).unwrap();
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert!(app.status.contains("still in"), "the save says the recordings are not in the project: {}", app.status);
        assert_eq!(app.project.staging.as_deref(), Some(staging.as_path()));
        assert_eq!(file_len(&staging.join("pass-1/raw.bin")), session0);
        // Closing would delete them: it asks first.
        assert!(app.dirty(), "recordings outside the project are unsaved work");
        app.request_close_tab(app.active_tab);
        assert_eq!(app.close_prompt, Some(ClosePrompt::Tab), "the tab closed without asking");
        assert!(app.staged_raw_note().is_some_and(|n| n.contains(&staging.display().to_string())));
        app.close_prompt = None;
        // Continuing the pass now records into the project, into a file of its own (the first
        // session's file is still in staging).
        continue_pass(&mut app, id, 6);
        recorded(&app, id);
        assert!(folder.join("pass-1/raw-1.bin").is_file(), "the continued session has its own file");
        // The next save that can, moves the first session in; nothing is lost or mixed.
        std::fs::remove_dir(folder.join("pass-1/raw.bin")).unwrap();
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert!(app.project.staging.is_none() && !staging.exists() && !app.dirty(), "{}", app.status);
        assert_eq!(file_len(&folder.join("pass-1/raw.bin")), session0);
        let rows = logged(&app, id);
        release(&mut app);
        let r = crate::replay::replay_pass(&folder, id, crate::replay::ReplayFrames::Logged).unwrap();
        let c = r.comparison.unwrap();
        println!("two-file replay: {} rows, {} missing; {c:?}", r.rows.len(), r.missing);
        assert_eq!((r.rows.len(), r.missing), (rows, 0));
        assert!(c.state_differs == 0 && c.max_translation_mm < 0.05, "{c:?}");
        assert!(r.rows.iter().any(|r| r.segment == 1), "the continued session was replayed");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_unsaved_capture_describes_itself_while_recording_and_is_offered_after_a_crash() {
        let dir = temp_dir("orphan-captures");
        let mut app = recording_app(&dir);
        app.scan_config.color_texture = false;
        app.start_scan();
        pump(&mut app, Duration::from_secs(20), "the capture to start", &|a| a.capture == Capture::Running);
        let id = app.active_pass.unwrap();
        pump(&mut app, Duration::from_secs(60), "frames to be tracked", &|a| logged(a, id) >= 5);
        let staging = app.project.staging.clone().unwrap();
        let pass = staging.join("pass-1");
        // While still recording: the record (with calibration and offsets) and the frames so far
        // are on disk, not only at Stop.
        pump(&mut app, Duration::from_secs(10), "the capture record", &|_| pass.join("capture.json").is_file() && pass.join("calibration").is_dir());
        pump(&mut app, Duration::from_secs(10), "recorded bytes", &|_| file_len(&pass.join("raw.bin")) > 0);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(20), "the capture to stop", &|a| a.capture == Capture::Idle);
        recorded(&app, id);
        // A crash leaves the staging folder of a process that is gone.
        let root = dir.join("work");
        let orphan = root.join("captures").join(format!("{}-1", dead_pid()));
        pump(&mut app, Duration::from_secs(10), "the capture files", &|_| crate::capture::read(&staging, 1).is_some_and(|l| l.rows.len() >= 5));
        // The capture writer may still replace its files (written under a temporary name, then
        // renamed) while we copy: copy again until one pass sees no file vanish.
        assert!((0..20).any(|_| copy_tree(&staging, &orphan)), "the staging folder kept changing while copied");
        let mut next = self::app();
        next.prefs.work_root = Some(root.clone());
        next.check_leftovers();
        assert_eq!(next.orphan_captures.len(), 1, "only the dead process's folder: {:?}", next.orphan_captures);
        assert_eq!(next.orphan_captures[0].0, orphan);
        assert!(next.orphan_captures[0].1 > 0);
        assert!(next.orphan_captures_message().contains(&orphan.display().to_string()));
        // It can be replayed as it is (no project file).
        assert_eq!(crate::replay::replay_pass_cli(&orphan, 1, false, None), 0);
        next.delete_orphan_captures();
        assert!(!orphan.exists() && next.orphan_captures.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Copies a folder tree; `false` when a file or folder vanished while it was copied (a writer
    /// replaced it under a temporary name), so the caller can copy again.
    fn copy_tree(from: &std::path::Path, to: &std::path::Path) -> bool {
        std::fs::create_dir_all(to).unwrap();
        let mut complete = true;
        let entries = match std::fs::read_dir(from) {
            Ok(entries) => entries,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return false,
            Err(e) => panic!("reading {}: {e}", from.display()),
        };
        for e in entries.flatten() {
            let t = to.join(e.file_name());
            if e.path().is_dir() {
                complete &= copy_tree(&e.path(), &t);
            } else {
                match std::fs::copy(e.path(), &t) {
                    Ok(_) => {}
                    Err(err) if err.kind() == std::io::ErrorKind::NotFound => complete = false,
                    Err(err) => panic!("copying {}: {err}", e.path().display()),
                }
            }
        }
        complete
    }

    #[test]
    fn a_pass_without_points_is_kept_for_its_recording() {
        let dir = temp_dir("empty-pass");
        let folder = dir.join("Bracket");
        let mut app = recording_app(&dir);
        // The part outside the depth window: frames arrive and are recorded, nothing is fused.
        let window = (app.settings.min_mm, app.settings.max_mm);
        (app.settings.min_mm, app.settings.max_mm) = (5000.0, 6000.0);
        let empty = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        let pass = app.passes.iter().find(|p| p.id == empty).expect("the pass is kept");
        assert_eq!(pass.layer.len(), 0);
        assert!(!pass.meta.alignment.is_placed() && !pass.meta.included, "{:?}", pass.meta.alignment);
        assert!(app.dirty());
        (app.settings.min_mm, app.settings.max_mm) = window;
        let full = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        assert_eq!(app.passes.iter().find(|p| p.id == full).unwrap().meta.alignment, AlignState::Reference, "the first pass with points is the reference");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        let file = scancraft_io::project::load_project(&folder).unwrap().0;
        let record = file.passes.iter().find(|p| p.id == empty).expect("the project names the empty pass");
        assert_eq!(record.raw_recording.as_deref(), Some("pass-1/raw.bin"));
        assert!(folder.join("pass-1/raw.bin").is_file() && folder.join("pass-1/capture.json").is_file());
        release(&mut app);
        let r = crate::replay::replay_pass(&folder, empty, crate::replay::ReplayFrames::Logged).unwrap();
        assert!(r.rows.len() >= 5 && r.rows.iter().all(|r| r.state == "no_geometry"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_continued_pass_replays_each_session_with_its_own_settings_and_skips_unrecorded_ones() {
        let dir = temp_dir("continued-replay");
        let folder = dir.join("Bracket");
        let mut app = recording_app(&dir);
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 12);
        // Session 1 is not recorded (recording turned off), session 2 again, with a depth
        // window that leaves nothing of the scene: live, its frames have no geometry.
        app.prefs.record_raw = false;
        continue_pass(&mut app, id, 6);
        app.prefs.record_raw = true;
        let window = (app.settings.min_mm, app.settings.max_mm);
        (app.settings.min_mm, app.settings.max_mm) = (5000.0, 6000.0);
        continue_pass(&mut app, id, 6);
        (app.settings.min_mm, app.settings.max_mm) = window;
        recorded(&app, id);
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        let log = capture_of(&app, id);
        let (rows, unrecorded, last) = {
            let l = log.lock().unwrap();
            let count = |s: u32| l.rows.iter().filter(|r| r.segment == s).count();
            assert_eq!(l.record.captures.len(), 3);
            assert_eq!(l.record.captures.iter().map(|c| c.recorded).collect::<Vec<_>>(), vec![Some(true), Some(false), Some(true)]);
            assert_eq!(l.record.captures[2].settings["min_mm"].as_f64(), Some(5000.0), "each session keeps its settings");
            assert!(l.rows.iter().filter(|r| r.segment == 2).all(|r| r.state == "no_geometry"));
            (l.rows.len(), count(1), count(2))
        };
        release(&mut app);
        let r = crate::replay::replay_pass(&folder, id, crate::replay::ReplayFrames::Logged).unwrap();
        let c = r.comparison.unwrap();
        println!("continued replay: {} rows, {} missing; {c:?}", r.rows.len(), r.missing);
        assert_eq!(r.missing, unrecorded, "only the frames of the unrecorded session are missing");
        assert_eq!(r.rows.len(), rows - unrecorded);
        assert_eq!(r.rows.iter().filter(|r| r.segment == 2).count(), last);
        assert!(r.rows.iter().all(|r| r.segment != 1));
        assert!(c.state_differs == 0 && c.max_translation_mm < 0.05, "{c:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_continued_pass_of_a_read_only_project_keeps_both_sessions_when_saved_elsewhere() {
        let dir = temp_dir("read-only-continue");
        let folder = dir.join("Bracket");
        let mut app = recording_app(&dir);
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 8);
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        recorded(&app, id);
        let session0 = file_len(&folder.join("pass-1/raw.bin"));
        // The keyframes the live first session ended with (what the save writes).
        let (live_keyframes, live_fused): (Vec<u64>, usize) = {
            let t = app.passes.iter().find(|p| p.id == id).unwrap().tracker.lock().unwrap();
            (t.keyframes().iter().map(|k| k.id).collect(), t.fused_points().len())
        };
        release(&mut app);
        app.disconnect();
        drop(app);
        foreign_lock(&folder, other_pc());

        let mut other = recording_app(&dir);
        other.open_project(folder.clone());
        other.open_read_only();
        wait_for_jobs(&mut other, Duration::from_secs(60));
        assert_eq!(other.passes.len(), 1, "{}", other.status);
        // The reopened pass's tracker, rebuilt from the saved keyframes, is what the continued
        // session starts from; its keyframe set is checked against the live one below.
        let (reloaded_keyframes, reloaded_fused): (Vec<u64>, usize) = {
            let t = other.passes.iter().find(|p| p.id == id).unwrap().tracker.lock().unwrap();
            (t.keyframes().iter().map(|k| k.id).collect(), t.fused_points().len())
        };
        continue_pass(&mut other, id, 6);
        recorded(&other, id);
        let staging = other.project.staging.clone().expect("recorded into a staging folder");
        assert!(staging.join("pass-1/raw-1.bin").is_file(), "the continued session has its own file");
        let copy = dir.join("Bracket copy");
        other.save_project(copy.clone());
        wait_for_jobs(&mut other, Duration::from_secs(60));
        assert!(other.project.staging.is_none(), "{}", other.status);
        assert_eq!(file_len(&copy.join("pass-1/raw.bin")), session0);
        assert!(file_len(&copy.join("pass-1/raw-1.bin")) > 0);
        let rows = logged(&other, id);
        let log_rows: Vec<scancraft_io::capture::TrackRow> = capture_of(&other, id).lock().unwrap().rows.clone();
        release(&mut other);
        let r = crate::replay::replay_pass(&copy, id, crate::replay::ReplayFrames::Logged).unwrap();
        let c = r.comparison.unwrap();
        // The worst frame, for a failure: a replay that matches except on one frame shows it.
        let mut worst: Option<(f32, u32, u64, u64, String, String, [f32; 3], [f32; 3])> = None;
        for row in &r.rows {
            let Some(live) = log_rows.iter().find(|l| l.segment == row.segment && l.device_ms == row.device_ms) else { continue };
            let d = (glam::Vec3::from(live.translation) - glam::Vec3::from(row.translation)).length();
            if worst.as_ref().is_none_or(|(d0, ..)| d > *d0) {
                worst = Some((d, row.segment, row.frame, row.device_ms, live.state.clone(), row.state.clone(), live.translation, row.translation));
            }
        }
        let (seg_rows, replay_rows) = (log_rows.iter().map(|r| r.segment).collect::<Vec<_>>(), r.rows.iter().map(|r| r.segment).collect::<Vec<_>>());
        assert_eq!((r.rows.len(), r.missing), (rows, 0), "{c:?}");
        assert_eq!(c.state_differs, 0, "{c:?}; worst frame {worst:?}");
        // Reopening restores each keyframe's quantised free-space view and registration sample
        // (`pass-<id>/views.bin`) and live fusion quantises normals identically, so the rebuilt
        // tracker matches the replay's model and the first frame after reload keeps the 0.05 mm
        // bound of live continuation.
        assert_eq!(reloaded_keyframes, live_keyframes, "the reload holds exactly the keyframes the live session saved");
        let first_ms = |segment: u32| log_rows.iter().filter(|l| l.segment == segment).map(|l| l.device_ms).min();
        let (mut max_reload_first, mut max_other, mut poor) = (0.0_f32, 0.0_f32, Vec::new());
        for row in &r.rows {
            let Some(live) = log_rows.iter().find(|l| l.segment == row.segment && l.device_ms == row.device_ms) else { continue };
            let d = (glam::Vec3::from(live.translation) - glam::Vec3::from(row.translation)).length();
            if row.segment >= 1 && first_ms(row.segment) == Some(row.device_ms) {
                max_reload_first = max_reload_first.max(d);
            } else {
                max_other = max_other.max(d);
                if d > 0.05 {
                    poor.push((row.segment, row.device_ms, d));
                }
            }
        }
        assert!(
            max_reload_first < 0.05 && max_other < 0.05 && reloaded_fused == live_fused,
            "{c:?}; first frame after a reload {max_reload_first:.4} mm, every other frame (segment 0 included) {max_other:.4} mm (over 0.05: {poor:?}); live segments {seg_rows:?}, replay {replay_rows:?}; keyframes live {live_keyframes:?} reloaded {reloaded_keyframes:?}; fused points live {live_fused} reloaded {reloaded_fused}"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_added_pass_names_no_raw_file_of_this_project() {
        let dir = temp_dir("added-raw");
        let folder = dir.join("Bracket");
        let mut app = recording_app(&dir);
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        recorded(&app, id);
        // The project added to itself: the added pass gets id 2, its recording stays in pass-1.
        app.add_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        let added = app.passes.iter().find(|p| p.id != id).expect("the added pass");
        let added_id = added.id;
        assert_eq!(added.meta.raw_recording, None);
        {
            let log = added.meta.capture.as_ref().expect("its capture record").lock().unwrap();
            assert!(log.record.raw_main.is_none() && log.record.raw_rgb.is_none());
            assert_eq!(log.record.raw_source.as_deref(), Some(format!("Bracket, pass {id}").as_str()));
            assert!(!log.rows.is_empty(), "the tracking log comes along");
        }
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        let file = scancraft_io::project::load_project(&folder).unwrap().0;
        assert_eq!(file.passes.iter().find(|p| p.id == added_id).unwrap().raw_recording, None);
        let err = crate::replay::replay_pass(&folder, added_id, crate::replay::ReplayFrames::Logged).err().expect("nothing to replay here");
        assert!(err.contains("added from Bracket, pass 1"), "{err}");
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    // ------------------------------------------------------------ Clean: object set, previews

    /// `table_and_block` and ten points far off it (what Crop leaves out).
    fn scene_with_far_points() -> Vec<Point3D> {
        let mut points = table_and_block();
        points.extend((0..10).map(|i| Point3D::new([500.0 + i as f32, 0.0, 0.0]).with_normal([0.0, 0.0, 1.0])));
        points
    }

    /// The points Align, Merge and Make Solid take of pass `i` (its object unless whole scene).
    fn isolated_len(app: &ScanCraftApp, i: usize) -> usize {
        let p = &app.passes[i];
        isolation::pass_input(p.source().pass_cloud().unwrap(), &p.mask, false).points.len()
    }

    fn open_and_count(app: &mut ScanCraftApp, tool: Tool) -> Arc<crate::removal::Proposal> {
        app.open_tool(tool);
        assert_eq!(app.tool, Some(tool));
        assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview was not counted");
        let spec = app.tool_spec(tool).unwrap();
        app.current_proposal(&spec).expect("a current preview")
    }

    #[test]
    fn a_pass_whose_object_you_set_keeps_all_its_points_through_merge() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, scene_with_far_points(), Transform::default());
        let all = table_and_block().len();
        // As imported, the automatic isolation keeps the block and drops the table.
        assert!(isolated_len(&app, 0) < all / 2, "{} of {all}", isolated_len(&app, 0));
        // Crop decides the object: everything inside the box is the part, table or not.
        app.open_tool(Tool::Crop);
        app.settings.crop_min = [-150.0, -150.0, -10.0];
        app.settings.crop_max = [150.0, 150.0, 60.0];
        app.run_tool(Tool::Crop);
        finish_job(&mut app);
        assert_eq!(app.passes[0].layer.len(), all, "{}", app.status);
        assert!(app.passes[0].meta.object_set && app.passes[0].mask.object_set);
        assert_eq!(isolated_len(&app, 0), all, "Align, Merge and Make Solid take the pass as it is");
        app.merge_passes();
        finish_job(&mut app);
        let merged = app.merged.as_ref().expect("merged");
        let b = merged.layer.cloud.bbox;
        assert!(b.max.x - b.min.x > 150.0, "the table went into the merge: {b:?}");
        // Undo takes the flag back with the cleaning; Reset Cleaning clears it.
        app.undo();
        app.undo();
        assert!(!app.passes[0].meta.object_set && isolated_len(&app, 0) < all / 2);
        app.redo();
        assert!(app.passes[0].meta.object_set);
        app.reset_cleaning_of(&[1]);
        assert!(!app.passes[0].meta.object_set && !app.passes[0].mask.object_set);
        assert!(isolated_len(&app, 0) < all / 2, "after Reset Cleaning the object is found automatically again");
    }

    #[test]
    fn isolate_object_and_a_cut_with_isolation_set_the_object_but_a_bare_cut_does_not() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_clutter(4.0), Transform::default());
        app.settings.plane_isolate = false;
        open_plane_cut(&mut app);
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert!(app.passes[0].is_cleaned() && !app.passes[0].meta.object_set, "a cut alone leaves the object to the isolation on its table");
        app.undo();
        app.settings.plane_isolate = true;
        open_plane_cut(&mut app);
        app.run_tool(Tool::PlaneCut);
        finish_job(&mut app);
        assert!(app.passes[0].meta.object_set, "{}", app.status);
        assert_eq!(isolated_len(&app, 0), app.passes[0].layer.len());
        // Undoing the isolation step leaves the cut, whose object is isolated again.
        assert_eq!(app.history.undo_label(), Some("Isolate Object"));
        app.undo();
        assert!(app.passes[0].is_cleaned() && !app.passes[0].meta.object_set);
        // Isolate Object's Apply sets it.
        app.open_tool(Tool::IsolateObject);
        finish_job(&mut app);
        app.run_tool(Tool::IsolateObject);
        assert!(app.passes[0].meta.object_set, "{}", app.status);
    }

    #[test]
    fn object_set_is_saved_and_an_uncleaned_pass_never_has_it() {
        let dir = temp_dir("object-set");
        let mut app = app();
        add_fixed_pass(&mut app, 1, scene_with_far_points(), Transform::default());
        add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
        app.passes[1].layer.visible = false;
        app.open_tool(Tool::Crop);
        app.settings.crop_min = [-150.0, -150.0, -10.0];
        app.settings.crop_max = [150.0, 150.0, 60.0];
        app.run_tool(Tool::Crop);
        finish_job(&mut app);
        let project = dir.join("project");
        app.save_project(project.clone());
        finish_job(&mut app);
        release(&mut app);
        let mut reopened = self::app();
        reopened.open_project(project.clone());
        finish_job(&mut reopened);
        assert!(reopened.passes[0].meta.object_set && reopened.passes[0].mask.object_set);
        assert!(!reopened.passes[1].meta.object_set);
        assert_eq!(isolated_len(&reopened, 0), reopened.passes[0].layer.len());
        // A flag left in the file for a pass that is not cleaned (an older version reset it and
        // carried the field over) means nothing.
        release(&mut reopened);
        let file = std::fs::read_dir(&project).unwrap().flatten().map(|e| e.path()).find(|p| p.extension().is_some_and(|e| e == "scancraft")).expect("project file");
        let text = std::fs::read_to_string(&file).unwrap();
        let mut json: serde_json::Value = serde_json::from_str(&text).unwrap();
        assert_eq!(json["passes"][0]["object_set"], serde_json::Value::Bool(true));
        let stale_fingerprint = json["passes"][0]["object_set_surface"].as_str().expect("fingerprint").to_string();
        assert_eq!(stale_fingerprint.len(), 16);
        assert_eq!(json["passes"][1]["object_set"], serde_json::Value::Bool(false), "written also when false");
        json["passes"][1]["object_set"] = serde_json::Value::Bool(true);
        json["passes"][1]["object_set_surface"] = json["passes"][0]["object_set_surface"].clone();
        std::fs::write(&file, serde_json::to_string_pretty(&json).unwrap()).unwrap();
        let mut again = self::app();
        again.open_project(project.clone());
        finish_job(&mut again);
        assert!(!again.passes[1].meta.object_set, "pass 2 is not cleaned");
        assert!(again.passes[0].meta.object_set);
        // An older version that cleaned pass 1 again (the table back, then Downsample) keeps the
        // fields: they were set for another surface and mean nothing.
        again.reset_cleaning_of(&[1]);
        again.settings.voxel_mm = 3.0;
        again.open_tool(Tool::Downsample);
        again.run_tool(Tool::Downsample);
        finish_job(&mut again);
        assert!(again.passes[0].is_cleaned() && !again.passes[0].meta.object_set, "{}", again.status);
        again.save_project(project.clone());
        finish_job(&mut again);
        release(&mut again);
        let mut json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&file).unwrap()).unwrap();
        assert_eq!(json["passes"][0]["object_set"], serde_json::Value::Bool(false));
        json["passes"][0]["object_set"] = serde_json::Value::Bool(true);
        json["passes"][0]["object_set_surface"] = serde_json::Value::String(stale_fingerprint.clone());
        std::fs::write(&file, serde_json::to_string_pretty(&json).unwrap()).unwrap();
        let mut last = self::app();
        last.open_project(project);
        finish_job(&mut last);
        assert!(!last.passes[0].meta.object_set, "a flag for another cleaned surface is ignored");
        release(&mut last);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn reset_cleaning_takes_back_an_object_set_for_a_whole_pass() {
        // An object accepted for a whole pass has no cleaned surface, so Reset Cleaning used to
        // skip it. The flag is saved with the pass now: without this the automatic choice could
        // never come back after reopening.
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.mark_object_set(&[1]);
        assert!(app.passes[0].meta.object_set && app.passes[0].edit.is_none(), "set for the whole pass, nothing cleaned");
        assert!(app.passes[0].mask.object_set);
        assert!(app.can_reset_cleaning(), "Reset Cleaning has something to take back");
        app.reset_cleaning_of(&[1]);
        assert!(!app.passes[0].meta.object_set && !app.passes[0].mask.object_set, "the choice is taken back");
        assert!(app.passes[0].edit.is_none(), "the points were never changed");
        app.undo();
        assert!(app.passes[0].meta.object_set && app.passes[0].mask.object_set, "Undo brings the choice back");
    }

    #[test]
    fn a_whole_pass_object_is_tied_to_the_pass_it_was_judged_on_when_the_project_is_reopened() {
        // Verification item N1 (saved side): the flag of an object accepted for the whole pass is
        // saved with a basis (frames, kept keyframes, imported points). A file whose pass no
        // longer matches (another build continued it and kept the unknown field) drops the flag;
        // a file from the build before the basis (empty) keeps it.
        let dir = temp_dir("object-set-basis");
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.mark_object_set(&[1]);
        let _ = app.generation();
        let project = dir.join("project");
        app.save_project(project.clone());
        finish_job(&mut app);
        release(&mut app);
        let file = std::fs::read_dir(&project).unwrap().flatten().map(|e| e.path()).find(|p| p.extension().is_some_and(|e| e == "scancraft")).expect("project file");
        let original = std::fs::read_to_string(&file).unwrap();
        let mut json: serde_json::Value = serde_json::from_str(&original).unwrap();
        let basis = json["passes"][0]["object_set_surface"].as_str().expect("basis").to_string();
        assert!(basis.starts_with("pass:"), "{basis}");
        let reopen = |text: &str| {
            std::fs::write(&file, text).unwrap();
            let mut again = self::app();
            again.open_project(project.clone());
            finish_job(&mut again);
            assert_eq!(again.passes.len(), 1, "reopen failed: {} · lock question: {}", again.status, again.lock_prompt.is_some());
            let set = again.passes[0].meta.object_set;
            release(&mut again);
            set
        };
        assert!(reopen(&original), "the pass as saved keeps its accepted object");
        json["passes"][0]["object_set_surface"] = serde_json::Value::String("pass:0:0:1".into());
        assert!(!reopen(&serde_json::to_string_pretty(&json).unwrap()), "a pass that has other points than it was judged on does not keep it");
        json["passes"][0]["object_set_surface"] = serde_json::Value::String(String::new());
        assert!(reopen(&serde_json::to_string_pretty(&json).unwrap()), "an empty basis (written before it existed) keeps the choice");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn reset_cleaning_of_a_whole_pass_object_is_a_project_change_and_drops_no_results() {
        // Verification items N2 and N3 of docs/reports/2026-12-03-ui-round-4.md: taking back an
        // object accepted for the whole pass changes the saved file (the close question must ask)
        // and no points, so the merged model and the mesh stay.
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.mark_object_set(&[1]);
        let _ = app.generation();
        let mesh = Mesh::default();
        let analysis = Mesher::analyze(&mesh);
        let g = app.generation();
        app.mesh = Some(MeshLayer::new(mesh, analysis, g));
        app.project.saved_generation = app.next_generation;
        assert!(!app.dirty(), "saved");
        app.reset_cleaning_of(&[1]);
        assert!(!app.passes[0].meta.object_set);
        assert!(app.dirty(), "Reset Cleaning of a whole-pass object must ask to save on close");
        assert!(app.mesh.is_some(), "no point changed, so the mesh stays");
        assert!(!app.toast.as_ref().is_some_and(|t| t.0.contains("deleted")), "{:?}", app.toast.as_ref().map(|t| t.0.as_str()));
    }

    #[test]
    fn continuing_a_pass_takes_back_the_object_accepted_for_the_whole_pass() {
        // Verification item N1: the object choice belongs to the points it was made on. Frames
        // added by Continue Pass were never judged (table, clutter), so they must not go into
        // Merge whole.
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 60, ..Default::default() });
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        app.mark_object_set(&[id]);
        assert!(app.passes[0].meta.object_set && app.passes[0].mask.object_set && app.passes[0].edit.is_none());
        app.project.saved_generation = app.next_generation;
        app.continue_scan(id);
        pump(&mut app, Duration::from_secs(60), "the capture to continue", &|a| a.capture == Capture::Running);
        assert!(!app.passes[0].meta.object_set && !app.passes[0].mask.object_set, "the accepted object is taken back when new frames start");
        assert!(app.dirty(), "the saved flag changed: the close question must ask");
        assert!(app.toast.as_ref().is_some_and(|t| t.0.contains("accepted object is taken back")), "{:?}", app.toast.as_ref().map(|t| t.0.as_str()));
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        assert!(!app.passes[0].meta.object_set, "still not set after the scan");
    }

    #[test]
    fn discarding_or_restoring_a_frame_takes_back_the_object_accepted_for_the_whole_pass() {
        // Verification item N1, second path: a pass rebuilt from other frames has other surfaces
        // than the ones the choice was made on. Undo brings the choice back with the old frames.
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 60, ..Default::default() });
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 12);
        let kept = app.passes[0].keyframes.iter().filter(|k| !k.discarded).count();
        assert!(kept >= 2, "the simulator keeps several keyframes ({kept})");
        let frame = app.passes[0].keyframes.iter().rev().find(|k| !k.discarded).map(|k| k.id).expect("a kept frame");
        // Discarding a frame, then (after accepting the object again) restoring it.
        for restore in [false, true] {
            if restore {
                app.set_frame_discarded(id, frame, true);
                pump(&mut app, Duration::from_secs(60), "the discard", &|a| a.busy.is_none());
            }
            app.mark_object_set(&[id]);
            app.project.saved_generation = app.next_generation;
            app.toast = None;
            app.set_frame_discarded(id, frame, !restore);
            pump(&mut app, Duration::from_secs(60), "the rebuild", &|a| a.busy.is_none());
            assert!(!app.passes[0].meta.object_set && !app.passes[0].mask.object_set, "restore {restore}: the object was judged on other frames: {}", app.status);
            assert!(app.dirty(), "restore {restore}: a saved flag changed");
            assert!(app.toast.as_ref().is_some_and(|t| t.0.contains("accepted object is taken back")), "restore {restore}: {:?}", app.toast);
            app.undo();
            pump(&mut app, Duration::from_secs(60), "the undo", &|a| a.busy.is_none());
            assert!(app.passes[0].meta.object_set, "restore {restore}: Undo brings the choice back with the old frames");
            app.reset_cleaning_of(&[id]);
        }
    }

    #[test]
    fn remove_outliers_previews_what_apply_deletes_summed_over_the_shown_passes() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, scene_with_far_points(), Transform::default());
        let moved = scancraft_align::rigid(glam::Quat::from_rotation_x(0.4), glam::Vec3::new(300.0, 0.0, 50.0));
        add_fixed_pass(&mut app, 2, scene_with_far_points(), moved);
        assert_eq!((app.settings.sor_neighbors, app.settings.sor_std_dev), (12, 3.0), "Merge's settings by default");
        let p = open_and_count(&mut app, Tool::Outliers);
        assert_eq!(p.parts.len(), 2);
        for part in &p.parts {
            assert_eq!(part.removed, 10, "the ten far points of {} and nothing of the table's edge", part.name);
            assert_eq!(part.layer.iter().filter(|g| g.is_marked()).count(), 10);
        }
        assert_eq!(p.summary(), format!("Deletes 20 of {} points", thousands(2 * scene_with_far_points().len())));
        // The view draws the preview instead of the passes.
        let g = app.passes[0].layer.generation;
        assert!(app.proposal_layer(CleanTarget::Pass(1), g).is_some());
        app.run_tool(Tool::Outliers);
        finish_job(&mut app);
        assert!(app.passes.iter().all(|p| p.layer.len() == table_and_block().len()), "{}", app.status);
        assert!(app.passes.iter().all(|p| !p.meta.object_set), "Remove Outliers does not decide the object");
        assert!(app.proposal_layer(CleanTarget::Pass(1), g).is_none(), "the old preview is not drawn over the cleaned pass");
        app.undo();
        assert!(app.passes.iter().all(|p| p.layer.len() == scene_with_far_points().len()));
        // A setting that deletes nothing turns Apply off.
        app.settings.sor_std_dev = 5.0;
        app.passes[0].layer.visible = false;
        app.passes[1].layer.visible = false;
        add_fixed_pass(&mut app, 3, table_and_block(), Transform::default());
        let p = open_and_count(&mut app, Tool::Outliers);
        assert_eq!(p.removed(), 0);
        assert_eq!(app.proposal_apply_blocked(Tool::Outliers), Some("Nothing to delete at these settings"));
    }

    #[test]
    fn the_preview_follows_its_settings_and_crop_handles_move_the_box() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, scene_with_far_points(), Transform::default());
        app.open_tool(Tool::Crop);
        app.settings.crop_min = [-150.0, -150.0, -10.0];
        app.settings.crop_max = [150.0, 150.0, 60.0];
        assert!(app.wait_for_proposal(Duration::from_secs(30)));
        assert_eq!(app.proposal_summary(Tool::Crop).unwrap(), format!("Deletes 10 of {} points", thousands(scene_with_far_points().len())));
        // Moving the top face below the block's top deletes its top too.
        app.move_crop_face(2, true, -30.0);
        assert_eq!(app.settings.crop_max[2], 30.0);
        assert_eq!(app.proposal_summary(Tool::Crop).as_deref(), Some("Counting…"), "a stale count is not shown as current");
        assert!(app.wait_for_proposal(Duration::from_secs(30)));
        let p = app.current_proposal(&app.tool_spec(Tool::Crop).unwrap()).unwrap();
        assert!(p.removed() > 10 + 41 * 41, "{}", p.removed());
        // A face never passes the opposite one.
        app.move_crop_face(0, false, 10_000.0);
        assert_eq!(app.settings.crop_min[0], app.settings.crop_max[0] - 1.0);
        // A box beyond the card's ±2000 mm (site coordinates) moves without a panic.
        app.settings.crop_min[0] = 2500.0;
        app.settings.crop_max[0] = 2600.0;
        app.move_crop_face(0, true, 10.0);
        app.move_crop_face(0, false, -10.0);
        assert_eq!((app.settings.crop_min[0], app.settings.crop_max[0]), (2490.0, 2610.0));
        app.move_crop_face(0, true, -500.0);
        assert_eq!(app.settings.crop_max[0], 2491.0);
        // Downsample warns when coarser than Merge's pitch.
        app.settings.voxel_mm = 0.2;
        assert!(app.downsample_warning().is_none());
        app.settings.voxel_mm = 0.8;
        assert!(app.downsample_warning().is_some_and(|w| w.contains("Merge")));
    }

    #[test]
    fn remove_strays_works_on_laser_passes_and_leaves_the_merged_model_alone() {
        let mut app = app();
        let (cloud, truth) = crate::removal::tests::plate_with_strays();
        add_fixed_pass(&mut app, 1, cloud.points.clone(), Transform::default());
        // An imported scan says nothing of its light source: it is taken (laser scans are
        // imported too); a pass captured in full-field mode is not.
        assert!(app.tool_blocked(Tool::Strays).is_none());
        app.passes[0].surface = None;
        assert_eq!(app.tool_blocked(Tool::Strays), Some("No shown pass was scanned with laser lines: turn off Laser-line passes only"));
        app.passes[0].meta.scan_config.light = scancraft_driver::LightSource::CrossLines;
        assert!(app.tool_blocked(Tool::Strays).is_none());
        app.passes[0].surface = Some(Arc::new(cloud.clone()));
        let p = open_and_count(&mut app, Tool::Strays);
        let strays = truth.iter().filter(|t| **t).count();
        assert!(p.removed() as f32 >= 0.9 * strays as f32 && p.removed() <= strays, "{} of {strays}", p.removed());
        app.run_tool(Tool::Strays);
        finish_job(&mut app);
        assert_eq!(app.passes[0].layer.len(), cloud.len() - p.removed(), "{}", app.status);
        assert!(app.passes[0].layer.cloud.points.iter().filter(|q| q.position[2] < -0.5).count() <= strays - p.removed());
        // A pass captured in full-field mode beside it is listed as left alone.
        app.undo();
        add_fixed_pass(&mut app, 2, cloud.points.clone(), Transform::default());
        app.passes[1].edit = app.passes[1].surface.take();
        let p = open_and_count(&mut app, Tool::Strays);
        assert_eq!(p.parts.len(), 1);
        assert_eq!(p.skipped, vec!["Scan 2 (not scanned with laser lines)".to_string()]);
        app.settings.strays_laser_only = false;
        assert!(app.wait_for_proposal(Duration::from_secs(60)));
        let p = app.current_proposal(&crate::removal::Spec::Strays).unwrap();
        assert_eq!(p.parts.len(), 2);
    }

    #[test]
    fn clean_shows_what_the_automatic_isolation_leaves_out_of_merge() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        add_fixed_pass(&mut app, 2, scene_with_far_points(), Transform::default());
        app.stage = Stage::Clean;
        assert_eq!(app.wanted_spec(), Some(crate::removal::Spec::AutoIsolation));
        assert!(app.wait_for_proposal(Duration::from_secs(60)));
        let p = app.shown_proposal().expect("the automatic isolation's preview");
        assert_eq!(p.parts.len(), 2);
        let left_out = |app: &ScanCraftApp, i: usize| app.passes[i].layer.len() - isolated_len(app, i);
        assert_eq!(p.part(CleanTarget::Pass(1)).unwrap().removed, left_out(&app, 0), "what Merge leaves out, exactly");
        let (pill, unsure) = app.auto_isolation_pill().expect("the pill");
        assert!(!unsure && !pill.contains("not sure"), "a table with clutter is a sure choice: {pill}");
        assert!(left_out(&app, 0) > 1000);
        // A pass whose object is set has nothing left out, so it is not in the preview.
        app.passes[0].layer.visible = false;
        app.open_tool(Tool::Crop);
        app.settings.crop_min = [-150.0, -150.0, -10.0];
        app.settings.crop_max = [150.0, 150.0, 60.0];
        app.run_tool(Tool::Crop);
        finish_job(&mut app);
        assert!(app.tool.is_none() && app.passes[1].meta.object_set);
        app.passes[0].layer.visible = true;
        assert!(app.wait_for_proposal(Duration::from_secs(60)));
        let p = app.shown_proposal().unwrap();
        assert_eq!(p.parts.iter().map(|p| p.target).collect::<Vec<_>>(), vec![CleanTarget::Pass(1)]);
        // Whole scene: nothing is left out, nothing is shown.
        app.settings.whole_scene = true;
        app.refresh_proposal();
        assert!(app.shown_proposal().is_none());
    }
    #[test]
    fn the_automatic_object_choice_can_be_accepted_for_a_pass() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.stage = Stage::Clean;
        assert_eq!(app.wanted_spec(), Some(crate::removal::Spec::AutoIsolation));
        assert!(app.wait_for_proposal(Duration::from_secs(60)));
        let id = app.auto_isolation_pass().expect("the automatic choice is shown for the pass");
        assert_eq!(id, 1);
        let removed = app.shown_proposal().unwrap().part(CleanTarget::Pass(1)).unwrap().removed;
        let before = app.passes[0].layer.len();
        assert!(removed > 0);
        app.accept_auto_isolation(id);
        finish_job(&mut app);
        assert!(app.passes[0].meta.object_set, "the choice is the pass's object from now on");
        assert_eq!(app.passes[0].layer.len(), before - removed, "exactly what the preview left out is gone");
        assert_eq!(app.passes[0].edit.as_ref().map(|e| e.len()), Some(before - removed), "Merge and Make Solid take this surface");
        // One undo step takes back both the points and the object choice.
        app.undo();
        assert!(!app.passes[0].meta.object_set);
        assert_eq!(app.passes[0].layer.len(), before);
    }

    /// An 80 x 80 x 3 mm plate (top at z = 3) with an H of 6 mm high ribs on it, no table; with
    /// `sides` the plate's four side faces show under its edge (a scan from all round).
    fn plate_with_ribs(sides: bool) -> Vec<Point3D> {
        let mut points = Vec::new();
        let mut add = |p: [f32; 3], n: [f32; 3]| points.push(Point3D::new(p).with_normal(n));
        for i in 0..=80 {
            for j in 0..=80 {
                add([i as f32, j as f32, 3.0], [0.0, 0.0, 1.0]);
            }
        }
        if sides {
            for i in 0..=80 {
                for z in 0..=3 {
                    let (a, z) = (i as f32, z as f32);
                    add([a, 0.0, z], [0.0, -1.0, 0.0]);
                    add([a, 80.0, z], [0.0, 1.0, 0.0]);
                    add([0.0, a, z], [-1.0, 0.0, 0.0]);
                    add([80.0, a, z], [1.0, 0.0, 0.0]);
                }
            }
        }
        for ([x0, y0], [dx, dy]) in [([20.0, 25.0], [4.0, 30.0]), ([56.0, 25.0], [4.0, 30.0]), ([24.0, 38.0], [32.0, 4.0])] {
            for a in 0..=(dx * 1.0) as i32 {
                for b in 0..=(dy * 1.0) as i32 {
                    let (x, y) = (x0 + a as f32 * 1.0, y0 + b as f32 * 1.0);
                    add([x, y, 9.0], [0.0, 0.0, 1.0]);
                }
            }
            for h in 0..=6 {
                let z = 3.0 + h as f32 * 1.0;
                for a in 0..=(dx * 1.0) as i32 {
                    add([x0 + a as f32 * 1.0, y0, z], [0.0, -1.0, 0.0]);
                    add([x0 + a as f32 * 1.0, y0 + dy, z], [0.0, 1.0, 0.0]);
                }
                for b in 0..=(dy * 1.0) as i32 {
                    add([x0, y0 + b as f32 * 1.0, z], [-1.0, 0.0, 0.0]);
                    add([x0 + dx, y0 + b as f32 * 1.0, z], [1.0, 0.0, 0.0]);
                }
            }
        }
        points
    }

    #[test]
    fn the_automatic_isolation_does_not_cut_a_clean_pass_of_a_plate() {
        // A pass that holds only the part: a plate with ribs, its sides showing. The largest
        // plane is the plate's top, but a wall shows under its edge: not a table. Before, only the
        // ribs (about a third of the pass) were kept, silently, at Align, Merge and Make Solid.
        let mut app = app();
        let points = plate_with_ribs(true);
        let all = points.len();
        add_fixed_pass(&mut app, 1, points, Transform::default());
        assert_eq!(isolated_len(&app, 0), all, "the whole pass is the object");
        let m = isolation::cached(&app.passes[0].mask).expect("cached");
        assert!(!m.fallback && m.unsure.is_none() && m.support.is_none());
        // The mask is cached for the unchanged pass.
        let again = isolation::mask_for(&app.passes[0].mask, &app.passes[0].source().pass_cloud().unwrap().points);
        assert!(Arc::ptr_eq(&m, &again));
    }

    #[test]
    fn a_part_alone_on_a_bare_table_is_a_sure_choice_in_clean() {
        // The ribs of the plate above standing on a table that reaches 30 mm beyond the plate and
        // 110 mm across: no marker block, no can, nothing but the table (about 94 % of the pass;
        // the part is 6 %, just over the 5 % below which the app takes everything). Before,
        // "only a plane is left out" fired (nothing else was left out) and the Object row offered
        // to keep the whole pass, table included.
        let mut app = app();
        let mut points = plate_with_ribs(false);
        for i in -30..=110 {
            for j in -30..=110 {
                if !(0..=80).contains(&i) || !(0..=80).contains(&j) {
                    points.push(Point3D::new([i as f32, j as f32, 3.0]).with_normal([0.0, 0.0, 1.0]));
                }
            }
        }
        let all = points.len();
        add_fixed_pass(&mut app, 1, points, Transform::default());
        app.stage = Stage::Clean;
        assert!(app.wait_for_proposal(Duration::from_secs(60)));
        let m = isolation::cached(&app.passes[0].mask).expect("cached");
        assert!(m.unsure.is_none(), "{:?}", m.unsure);
        assert!(m.support.is_some() && m.kept < all / 4, "{} of {all}, the ribs only", m.kept);
        assert!(app.unsure_isolations().is_empty());
        let (pill, unsure) = app.auto_isolation_pill().expect("the pill");
        assert!(!unsure && pill.starts_with("Red: Merge will leave these out") && !pill.contains("not sure"), "{pill}");
        assert!(isolation::describe(&m).ends_with("· on a table"), "{}", isolation::describe(&m));
        assert!(isolation::unsure_note(&m).is_none());
    }

    #[test]
    fn clean_shows_an_unsure_isolation_and_keep_whole_pass_sets_the_object() {
        // The same plate scanned from above: no side shows, nothing but the plane is left out, and
        // the plane hardly reaches beyond the ribs. It cannot be told from a table with ribs on
        // it, so the mask says it is not sure; and since the plane would take most of the pass,
        // the default is the whole pass (before: only the ribs, a quarter of it, went into Merge).
        let dir = temp_dir("unsure-isolation");
        let mut app = app();
        let points = plate_with_ribs(false);
        let all = points.len();
        add_fixed_pass(&mut app, 1, points, Transform::default());
        app.stage = Stage::Clean;
        assert_eq!(app.wanted_spec(), Some(crate::removal::Spec::AutoIsolation));
        assert!(app.wait_for_proposal(Duration::from_secs(60)));
        assert_eq!(app.shown_proposal().expect("preview").removed(), 0, "nothing is left out of a doubtful pass");
        assert_eq!(isolated_len(&app, 0), all, "Merge takes the whole pass");
        let unsure = app.unsure_isolations();
        assert_eq!(unsure.len(), 1, "{unsure:?}");
        assert_eq!((unsure[0].0, unsure[0].2), (1, scancraft_fusion::Unsure::OnlyThePlane));
        let m = isolation::cached(&app.passes[0].mask).unwrap();
        assert_eq!(m.unsure, Some(scancraft_fusion::Unsure::OnlyThePlane));
        assert!(m.support.is_none() && !m.fallback && m.kept == all, "whole by default, no table plane for Align");
        // What Clean shows: the pill says which pass, the Object row and its note what is kept.
        let (pill, is_unsure) = app.auto_isolation_pill().expect("the pill");
        assert!(is_unsure && pill == "Merge takes the whole pass · not sure for Scan 1", "{pill}");
        assert_eq!(isolation::describe(&m), "Whole pass (not sure of a table)");
        let note = isolation::unsure_note(&m).expect("a note");
        assert!(note.starts_with("Not sure there is a table") && note.ends_with("Merge takes the whole pass"), "{note}");

        // Keep Whole Pass: one undo step; the pass becomes cleaned with its object set.
        app.keep_whole_pass(1);
        finish_job(&mut app);
        assert!(app.passes[0].meta.object_set && app.passes[0].is_cleaned(), "{}", app.status);
        assert_eq!(app.passes[0].layer.len(), all);
        assert_eq!(isolated_len(&app, 0), all, "Merge takes every point");
        assert!(app.unsure_isolations().is_empty());
        assert!(app.auto_isolation_pill().is_none_or(|(p, unsure)| !unsure && !p.contains("not sure")));
        assert_eq!(app.history.undo_label(), Some("Keep Whole Pass"));

        // It is saved and comes back with the object set.
        let project = dir.join("project");
        app.save_project(project.clone());
        finish_job(&mut app);
        release(&mut app);
        let mut reopened = self::app();
        reopened.open_project(project);
        finish_job(&mut reopened);
        assert!(reopened.passes[0].meta.object_set && reopened.passes[0].mask.object_set);
        assert_eq!(isolated_len(&reopened, 0), all);

        // Undo gives the unsure choice back.
        app.undo();
        assert!(!app.passes[0].meta.object_set && !app.passes[0].is_cleaned());
        assert_eq!(app.unsure_isolations().len(), 1);
        release(&mut reopened);
        drop((app, reopened));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn accepting_an_object_that_keeps_every_point_marks_the_project_changed() {
        // The whole-pass branch records the object without a Clean job; that is a saved project
        // change too (the close and quit questions must ask about it).
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_ribs(false), Transform::default());
        app.stage = Stage::Clean;
        assert!(app.wait_for_proposal(Duration::from_secs(60)));
        assert_eq!(app.shown_proposal().expect("preview").removed(), 0, "the doubtful choice keeps the whole pass");
        app.project.saved_generation = app.next_generation;
        assert!(!app.dirty(), "saved as it stands");
        app.accept_auto_isolation(1);
        assert!(app.passes[0].meta.object_set);
        assert!(app.dirty(), "the accepted object is a change to save or discard");
        assert_eq!(app.history.undo_label(), Some("Accept Object"));
        app.undo();
        assert!(!app.passes[0].meta.object_set);
    }

    // ------------------------------------------------- scanning stops, continues and captures safely

    /// A recording simulator app with `motion` (period_ms 200: slow enough that the frame
    /// channel never fills while a test holds the pass's tracker).
    fn recording_app_motion(dir: &std::path::Path, motion: scancraft_driver::mock::MockMotion) -> ScanCraftApp {
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        app.record_simulator = true;
        app.min_free_to_record = (200 << 20, 100 << 20);
        simulator(&mut app, motion);
        app
    }

    /// world (simulator) <- marker map frame: the map's markers matched to the simulator's true
    /// sticker centres (Kabsch), from `guess`; and the RMS of the matched markers, mm.
    /// pass <- desk scene of a simulator pass, from its first tracked frame.
    fn pass_from_desk(app: &ScanCraftApp, id: u32, config: &ScanConfig, motion: &scancraft_driver::mock::MockMotion) -> Transform {
        let pass = app.passes.iter().find(|p| p.id == id).unwrap();
        let log = pass.meta.capture.as_ref().unwrap().lock().unwrap();
        let row = log.rows.iter().find(|r| r.segment == 0 && (r.state == "tracking" || r.state == "slow")).expect("a tracked frame");
        let pose = Transform::from_rotation_translation(glam::Quat::from_array(row.rotation), Vec3::from(row.translation));
        scancraft_align::compose(&pose, &scancraft_driver::MockDevice::scan_truth(config, motion, row.frame).inverse())
    }

    /// Continue Pass after the scanner was put down and picked up elsewhere on its orbit (the
    /// object has not moved): the continued capture finds its place on the pass's markers before
    /// it fuses anything, then its poses, points and markers land on the first capture's. Live on
    /// 2026-12-10 a continued marker pass instead fused its first frames where the previous
    /// session had ended.
    #[test]
    fn continue_pass_locates_the_moved_scanner_on_the_pass_markers_before_it_fuses() {
        use scancraft_driver::mock::MockMotion;
        let mut app = app();
        let motion = MockMotion::default();
        let orbit = Arc::new(std::sync::atomic::AtomicU64::new(0));
        simulator_device(&mut app, scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() }).with_motion(motion).with_orbit_counter(orbit.clone()));
        let config = ScanConfig { turntable_mode: scancraft_driver::TurntableMode::HandheldFreeform, tracking: scancraft_driver::TrackingMode::Marker, color_texture: false, ..ScanConfig::default() };
        let id = capture_pass(&mut app, config.clone(), 40);
        let w = pass_from_desk(&app, id, &config, &motion);
        let (stored0, markers0, last0) = {
            let pass = app.passes.iter().find(|p| p.id == id).unwrap();
            let rows = pass.meta.capture.as_ref().unwrap().lock().unwrap().rows.clone();
            (pass.tracker.lock().unwrap().keyframes().len(), pass.markers.len(), rows.iter().map(|r| r.frame).max().unwrap())
        };
        assert!(markers0 >= marker_map_ops::LOCATE_MIN_MARKERS, "{markers0} markers in the first capture");
        // Put down, picked up 70 frames (0.84 rad) further round the orbit.
        orbit.fetch_add(70, std::sync::atomic::Ordering::SeqCst);
        app.continue_scan(id);
        pump(&mut app, Duration::from_secs(60), "Continue Pass", &|a| a.capture == Capture::Running);
        let located = |a: &ScanCraftApp| {
            let log = capture_of(a, id);
            let log = log.lock().unwrap();
            log.record.captures.get(1).and_then(|s| s.located_frame).is_some_and(|f| log.rows.iter().filter(|r| r.segment == 1 && r.frame > f).count() >= 20)
        };
        pump(&mut app, Duration::from_secs(180), "the continued capture to locate and track", &located);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);

        let log = capture_of(&app, id).lock().unwrap().clone();
        let session = &log.record.captures[1];
        assert!(session.continued && session.locating, "{session:?}");
        assert_eq!(session.seed_markers.len(), markers0, "located against the pass's own markers");
        let lock = session.located_frame.expect("located");
        let rows: Vec<&scancraft_io::capture::TrackRow> = log.rows.iter().filter(|r| r.segment == 1).collect();
        assert!(rows[0].frame > last0 + 60, "the scanner was elsewhere: frames {} -> {}", last0, rows[0].frame);
        let before: Vec<_> = rows.iter().filter(|r| r.frame < lock).collect();
        println!("continued: {} rows before the lock at frame {lock} ({:?})", before.len(), before.iter().map(|r| r.state.as_str()).collect::<Vec<_>>());
        assert!(before.iter().all(|r| r.state == "locating" && r.new_points == 0 && r.keyframe.is_none()), "nothing fused before the lock");
        // The poses after the lock: on the simulator's truth in the pass's frame.
        let (mut rot, mut trans, mut n) = (0.0f32, 0.0f32, 0usize);
        for r in rows.iter().filter(|r| r.frame >= lock && (r.state == "tracking" || r.state == "slow")) {
            let got = Transform::from_rotation_translation(glam::Quat::from_array(r.rotation), Vec3::from(r.translation));
            let want = scancraft_align::compose(&w, &scancraft_driver::MockDevice::scan_truth(&config, &motion, r.frame));
            rot = rot.max(want.rotation.angle_between(got.rotation).to_degrees());
            trans = trans.max(want.translation.distance(got.translation));
            n += 1;
        }
        // The first capture's own error against the truth (the marker map's accuracy).
        let (first_rot, first) = log.rows.iter().filter(|r| r.segment == 0).fold((0.0f32, 0.0f32), |(a, m), r| {
            let got = Transform::from_rotation_translation(glam::Quat::from_array(r.rotation), Vec3::from(r.translation));
            let want = scancraft_align::compose(&w, &scancraft_driver::MockDevice::scan_truth(&config, &motion, r.frame));
            (a.max(want.rotation.angle_between(got.rotation).to_degrees()), m.max(want.translation.distance(got.translation)))
        });
        println!("continued: {n} tracked frames, pose error max {rot:.3} deg / {trans:.3} mm, first capture {first_rot:.3} deg / {first:.3} mm (the scanner moved {:.0} mm)", {
            let a = Vec3::from(log.rows.iter().rfind(|r| r.segment == 0).unwrap().translation);
            a.distance(Vec3::from(rows.iter().find(|r| r.frame >= lock).unwrap().translation))
        });
        // Within the simulator marker map's own accuracy (the first capture's error) plus a little.
        assert!(n >= 20 && rot < first_rot + 0.5 && trans < first + 1.0, "{n} frames, {rot} deg / {trans} mm (first capture {first_rot} deg / {first} mm)");
        // The new points on the old ones.
        let pass = app.passes.iter().find(|p| p.id == id).unwrap();
        let tracker = pass.tracker.lock().unwrap();
        let world = |k: &[scancraft_slam::Keyframe]| -> Vec<Vec3> { k.iter().filter(|k| !k.discarded).flat_map(|k| k.world_points()).map(|p| Vec3::from(p.position)).collect() };
        let (old, new) = (world(&tracker.keyframes()[..stored0]), world(&tracker.keyframes()[stored0..]));
        drop(tracker);
        let (d, far) = crate::replay::nearest_distances(&new, &old, 3.0);
        let median = d.get(d.len() / 2).copied().unwrap_or(f32::NAN);
        println!("continued surface: {} of {} new points within 3 mm of the first capture's, median {median:.3} mm", d.len(), new.len());
        assert!(d.len() > 1000 && median < 0.5, "{} overlapping points ({far} farther), median {median} mm", d.len());
        // The markers: the pass's own, refined, plus new ones where stickers are; no second set
        // displaced by the scanner's move (within the map's own drift of a few tenths of a degree,
        // and never two for one sticker; the stickers are 25 mm or more apart).
        let truth: Vec<Vec3> = scancraft_driver::mock::MOCK_MARKERS.iter().map(|m| w.transform_point3(Vec3::new(m[0], m[1], 0.0))).collect();
        for (i, m) in pass.markers.iter().enumerate() {
            let off = truth.iter().map(|t| t.distance(m.centre)).fold(f32::INFINITY, f32::min);
            assert!(off < 3.0, "a pass marker {off:.2} mm from every sticker: {:?}", m.centre);
            assert!(pass.markers[..i].iter().all(|o| o.centre.distance(m.centre) > 10.0), "two markers for one sticker at {:?}", m.centre);
        }
        assert!(pass.markers.len() >= markers0 && pass.markers.len() <= truth.len(), "{} markers", pass.markers.len());
    }

    /// Product owner, 2026-12-12: every new pass is a completely fresh scan, whatever came
    /// before. Started with the scanner elsewhere on its orbit after a placed pass, it gets a frame
    /// of its own (no seed, no locating phase, not placed), and is aligned on the Align stage.
    #[test]
    fn a_new_pass_is_a_fresh_scan_in_a_frame_of_its_own() {
        use scancraft_driver::mock::MockMotion;
        let mut app = app();
        let motion = MockMotion::default();
        let orbit = Arc::new(std::sync::atomic::AtomicU64::new(0));
        simulator_device(&mut app, scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() }).with_motion(motion).with_orbit_counter(orbit.clone()));
        let config = ScanConfig { turntable_mode: scancraft_driver::TurntableMode::HandheldFreeform, tracking: scancraft_driver::TrackingMode::Marker, color_texture: false, ..ScanConfig::default() };
        let a = capture_pass(&mut app, config.clone(), 40);
        assert_eq!(app.passes.iter().find(|p| p.id == a).unwrap().meta.alignment, AlignState::Reference);
        orbit.fetch_add(70, std::sync::atomic::Ordering::SeqCst);
        assert_eq!(app.locate_blocked(None), None, "a new pass locates nothing, so nothing can be missing");
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "the new pass's capture", &|a| a.capture == Capture::Running);
        let b = app.active_pass.unwrap();
        assert_ne!(a, b);
        {
            let pass = app.passes.iter().find(|p| p.id == b).unwrap();
            assert_eq!(pass.meta.start, PassStart::Moved);
            assert_eq!(pass.meta.alignment, AlignState::Unaligned, "its own frame, placed on the Align stage");
        }
        let tracked = |app: &ScanCraftApp| app.passes.iter().find(|p| p.id == b).unwrap().frames >= 10 || app.passes.iter().find(|p| p.id == b).unwrap().layer.len() > 0;
        pump(&mut app, Duration::from_secs(120), "the new pass to capture", &tracked);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, b);
        let pass = app.passes.iter().find(|p| p.id == b).unwrap();
        assert_eq!(pass.meta.alignment, AlignState::Unaligned);
        assert_eq!(pass.meta.transform, Transform::default());
        assert!(pass.frames >= 1 && pass.layer.len() > 1000, "the fresh scan tracked and fused on its own: {} frames, {} points", pass.frames, pass.layer.len());
        let log = pass.meta.capture.as_ref().unwrap().lock().unwrap().clone();
        let session = &log.record.captures[0];
        assert!(!session.seeded && !session.locating, "a fresh scan starts neither seeded nor locating: {session:?}");
        assert!(session.seed_markers.is_empty(), "{session:?}");
        assert!(log.rows.iter().all(|r| r.state != "locating"), "no locating rows");
    }

    /// A new pass is never refused for lack of markers to locate by, whatever the passes before
    /// it are (only Continue Pass locates).
    #[test]
    fn a_new_pass_is_never_blocked_by_the_passes_before_it() {
        let dir = temp_dir("fresh-after-unplaced").join("Demo");
        crate::dev::write_demo_project(&dir).unwrap();
        let mut app = app();
        app.open_project(dir.clone());
        finish_job(&mut app);
        assert_eq!(app.passes.len(), 2, "{}", app.status);
        assert!(app.passes[0].meta.alignment.is_placed() && !app.passes[1].meta.alignment.is_placed());
        for tracking in [scancraft_driver::TrackingMode::Feature, scancraft_driver::TrackingMode::Marker] {
            app.scan_config.tracking = tracking;
            assert_eq!(app.locate_blocked(None), None, "{tracking:?}");
        }
        // Continue Pass still needs its markers: Feature locates on the surface, so it is fine.
        app.scan_config.tracking = scancraft_driver::TrackingMode::Feature;
        assert_eq!(app.locate_blocked(Some(app.passes[1].id)), None);
        let _ = std::fs::remove_dir_all(dir.parent().unwrap());
    }

    /// Continue Pass of a Feature (surface) pass after the scanner moved: located on the pass's
    /// model with the strict gates and a confirming frame before anything is fused.
    #[test]
    fn continue_pass_locates_a_feature_pass_on_its_surface_before_it_fuses() {
        use scancraft_driver::mock::MockMotion;
        let mut app = app();
        let motion = MockMotion::default();
        let orbit = Arc::new(std::sync::atomic::AtomicU64::new(0));
        simulator_device(&mut app, scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() }).with_motion(motion).with_orbit_counter(orbit.clone()));
        let config = ScanConfig { turntable_mode: scancraft_driver::TurntableMode::HandheldFreeform, tracking: scancraft_driver::TrackingMode::Feature, color_texture: false, ..ScanConfig::default() };
        let id = capture_pass(&mut app, config.clone(), 40);
        let w = pass_from_desk(&app, id, &config, &motion);
        let stored0 = app.passes.iter().find(|p| p.id == id).unwrap().tracker.lock().unwrap().keyframes().len();
        // Picked up again at frame 8's place on the orbit (0.4 rad and about 100 mm from where the
        // capture ended), aimed at the scanned area: the orbit goes on over it.
        orbit.store(8, std::sync::atomic::Ordering::SeqCst);
        app.continue_scan(id);
        pump(&mut app, Duration::from_secs(60), "Continue Pass", &|a| a.capture == Capture::Running);
        let located = |a: &ScanCraftApp| {
            let log = capture_of(a, id);
            let log = log.lock().unwrap();
            log.record.captures.get(1).and_then(|s| s.located_frame).is_some_and(|f| log.rows.iter().filter(|r| r.segment == 1 && r.frame > f).count() >= 15)
        };
        pump(&mut app, Duration::from_secs(180), "the continued capture to locate and track", &located);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        let log = capture_of(&app, id).lock().unwrap().clone();
        let lock = log.record.captures[1].located_frame.unwrap();
        let rows: Vec<_> = log.rows.iter().filter(|r| r.segment == 1).collect();
        let before: Vec<_> = rows.iter().filter(|r| r.frame < lock).collect();
        assert!(!before.is_empty(), "a surface lock waits for a confirming frame");
        assert!(before.iter().all(|r| r.state == "locating" && r.new_points == 0 && r.keyframe.is_none()));
        let (mut trans, mut n) = (0.0f32, 0usize);
        for r in rows.iter().filter(|r| r.frame >= lock && (r.state == "tracking" || r.state == "slow")) {
            let got = Vec3::from(r.translation);
            let want = scancraft_align::compose(&w, &scancraft_driver::MockDevice::scan_truth(&config, &motion, r.frame)).translation;
            trans = trans.max(want.distance(got));
            n += 1;
        }
        let pass = app.passes.iter().find(|p| p.id == id).unwrap();
        let tracker = pass.tracker.lock().unwrap();
        let world = |k: &[scancraft_slam::Keyframe]| -> Vec<Vec3> { k.iter().filter(|k| !k.discarded).flat_map(|k| k.world_points()).map(|p| Vec3::from(p.position)).collect() };
        let (old, new) = (world(&tracker.keyframes()[..stored0]), world(&tracker.keyframes()[stored0..]));
        drop(tracker);
        let (d, _) = crate::replay::nearest_distances(&new, &old, 3.0);
        let median = d.get(d.len() / 2).copied().unwrap_or(f32::NAN);
        println!("feature continue: {} rows before the lock, {n} tracked frames, pose error max {trans:.3} mm, surface median {median:.3} mm over {} points", before.len(), d.len());
        assert!(n >= 15 && trans < 5.0, "{n} frames, {trans} mm");
        assert!(d.len() > 1000 && median < 0.5, "{} points, median {median} mm", d.len());
    }

    /// Continue Pass on a model the scanner cannot find (as if the object had been taken away):
    /// the capture keeps locating, fuses nothing, says what to do, and Stop leaves the pass as it was.
    #[test]
    fn continue_pass_that_finds_no_place_fuses_nothing_and_says_so() {
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion::default());
        let config = ScanConfig { turntable_mode: scancraft_driver::TurntableMode::HandheldFreeform, tracking: scancraft_driver::TrackingMode::Marker, color_texture: false, ..ScanConfig::default() };
        let id = capture_pass(&mut app, config, 10);
        // The pass's model and markers: something the simulator's scene does not have (a rippled
        // sheet, stickers 400 mm off).
        let mut sheet = PointCloud::new();
        for i in 0..120 {
            for j in 0..120 {
                let (x, z) = (i as f32 - 60.0, j as f32 - 60.0);
                let y = 300.0 + 6.0 * (x * 0.6).sin() * (z * 0.6).cos();
                sheet.push(scancraft_core::Point3D::new([x, y, z]).with_normal([0.0, -1.0, 0.0]));
            }
        }
        let mut other = scancraft_slam::Tracker::new();
        other.register_frame(&sheet);
        other.flush();
        let (stored, fused) = (other.keyframes().len(), other.fused_points().len());
        {
            let pass = app.passes.iter_mut().find(|p| p.id == id).unwrap();
            *pass.tracker.lock().unwrap() = other;
            pass.markers = (0..6).map(|i| PassMarker::tracked([400.0 + 25.0 * i as f32, 300.0, (i % 2) as f32 * 30.0], false)).collect();
        }
        app.continue_scan(id);
        pump(&mut app, Duration::from_secs(60), "Continue Pass", &|a| a.capture == Capture::Running);
        pump(&mut app, Duration::from_secs(120), "the hint to aim at the scanned markers", &|a| a.status.contains("has not found its place yet"));
        assert!(app.status.contains("start a new pass"), "{}", app.status);
        assert_eq!(app.tracking.as_ref().map(|t| t.locating), Some(true));
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        assert!(app.status.starts_with("Capture stopped before the scanner found its place"), "{}", app.status);
        let log = capture_of(&app, id).lock().unwrap().clone();
        let session = &log.record.captures[1];
        assert!(session.locating && session.located_frame.is_none());
        let rows: Vec<_> = log.rows.iter().filter(|r| r.segment == 1).collect();
        assert!(rows.len() >= 10 && rows.iter().all(|r| (r.state == "locating" || r.state == "no_geometry") && r.new_points == 0 && r.keyframe.is_none()), "{:?}", rows.iter().map(|r| r.state.as_str()).collect::<Vec<_>>());
        let pass = app.passes.iter().find(|p| p.id == id).unwrap();
        let tracker = pass.tracker.lock().unwrap();
        assert_eq!((tracker.keyframes().len(), tracker.fused_points().len()), (stored, fused), "the pass is as it was");
        assert_eq!(pass.markers.len(), 6);
    }

    fn marker_map_to_world(map: &scancraft_markers::StoredMarkerMap, guess: &Transform) -> (Transform, f32) {
        let truth: Vec<Vec3> = scancraft_driver::mock::MOCK_MARKERS.iter().map(|m| Vec3::new(m[0], m[1], 0.0)).collect();
        // Without a guess first (the capture's first processed frame need not be frame 1).
        let mut tf = scancraft_markers::register(&map.map.positions(), &truth, &scancraft_markers::MatchConfig::default(), None).map_or(*guess, |m| m.transform);
        let mut rms = f32::INFINITY;
        for _ in 0..5 {
            let (src, tgt): (Vec<Vec3>, Vec<Vec3>) = map
                .map
                .positions()
                .into_iter()
                .filter_map(|p| {
                    let w = tf.transform_point3(p);
                    let near = truth.iter().copied().min_by(|a, b| a.distance(w).total_cmp(&b.distance(w)))?;
                    (near.distance(w) < 8.0).then_some((p, near))
                })
                .unzip();
            let (q, t) = scancraft_slam::kabsch::kabsch_align(&src, &tgt).expect("matched markers");
            tf = Transform::from_rotation_translation(q, t);
            rms = (src.iter().zip(&tgt).map(|(s, g)| tf.transform_point3(*s).distance_squared(*g)).sum::<f32>() / src.len() as f32).sqrt();
        }
        for p in map.map.positions() {
            let w = tf.transform_point3(p);
            let d = truth.iter().map(|t| t.distance(w)).fold(f32::INFINITY, f32::min);
            if d > 0.3 {
                println!("  map marker at {w:?}: {d:.3} mm from the nearest sticker");
            }
        }
        (tf, rms)
    }

    /// Worst rotation (deg) and translation (mm) error of a pass's logged poses, in the project
    /// frame, against the simulator truth mapped by `project_from_world`; and the frames compared.
    fn pass_pose_error(app: &ScanCraftApp, id: u32, config: &ScanConfig, motion: &scancraft_driver::mock::MockMotion, project_from_world: &Transform) -> (f32, f32, usize) {
        let pass = app.passes.iter().find(|p| p.id == id).unwrap();
        let log = pass.meta.capture.as_ref().unwrap().lock().unwrap();
        let (mut rot, mut trans, mut n) = (0.0f32, 0.0f32, 0usize);
        for row in log.rows.iter().filter(|r| r.state == "tracking" || r.state == "slow") {
            let pose = Transform::from_rotation_translation(glam::Quat::from_array(row.rotation), Vec3::from(row.translation));
            let got = scancraft_align::compose(&pass.meta.transform, &pose);
            let want = scancraft_align::compose(project_from_world, &scancraft_driver::MockDevice::scan_truth(config, motion, row.frame));
            rot = rot.max(want.rotation.angle_between(got.rotation).to_degrees());
            trans = trans.max(want.translation.distance(got.translation));
            n += 1;
        }
        (rot, trans, n)
    }

    #[test]
    fn a_captured_marker_map_is_saved_reopened_and_two_global_marker_passes_land_in_its_frame() {
        use scancraft_driver::mock::MockMotion;
        let dir = temp_dir("global-marker");
        let library = dir.join("marker-maps");
        let mut app = app();
        app.marker_maps = marker_map_ops::MarkerMaps::open(library.clone());
        app.prefs.work_root = Some(dir.join("work"));
        // Each capture carries on round the scene where the previous one stopped. (At 0.02 rad a
        // frame the growing map drifted by up to 2.7 mm and took one sticker twice; the default
        // 0.012 rad keeps it within a few tenths.)
        let motion = MockMotion::default();
        simulator_device(&mut app, scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() }).with_motion(motion).with_continuing_orbit());
        let config = ScanConfig { turntable_mode: scancraft_driver::TurntableMode::HandheldFreeform, tracking: scancraft_driver::TrackingMode::GlobalMarker, color_texture: false, ..ScanConfig::default() };
        app.scan_config.turntable_mode = config.turntable_mode;
        app.scan_config.tracking = config.tracking;
        app.scan_config.color_texture = false;

        // Step 1: Capture Marker Map; nothing is fused and no pass is kept, the map is saved.
        app.marker_maps.next_name = "Desk".into();
        app.capture_marker_map();
        pump(&mut app, Duration::from_secs(60), "the marker map capture to start", &|a| a.capture == Capture::Running);
        assert!(app.marker_maps.capturing());
        pump(&mut app, Duration::from_secs(240), "marker frames", &|a| a.marker_maps.captured_frames() >= 90);
        let capture_pass_id = app.active_pass.unwrap();
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, capture_pass_id);
        assert!(app.passes.is_empty(), "a marker map capture keeps no pass: {}", app.status);
        assert!(!app.marker_maps.capturing());
        assert_eq!(app.marker_maps.maps.len(), 1, "{}", app.status);
        let stored = app.marker_maps.maps[0].clone();
        assert_eq!(stored.name, "Desk");
        assert!(stored.len() >= 10, "{} markers: {}", stored.len(), app.status);
        assert_eq!(app.marker_maps.chosen.as_deref(), Some(stored.id.as_str()));
        assert!(library.join(stored.file_name()).is_file());
        assert!(app.status.starts_with("Desk saved"), "{}", app.status);
        // Accuracy of the map against the simulator's stickers (its frame is the sensor's at the
        // capture's first frame).
        let (world_from_map, map_rms) = marker_map_to_world(&stored, &scancraft_driver::MockDevice::scan_truth(&config, &motion, 1));
        println!("marker map: {} markers, {:.3} mm RMS against the true stickers ({})", stored.len(), map_rms, app.status);
        assert!(map_rms < 0.3, "map RMS {map_rms} mm");

        // Reopened from the library (as at the next start of the app), and chosen.
        app.marker_maps = marker_map_ops::MarkerMaps::open(library.clone());
        assert_eq!(app.marker_maps.maps.len(), 1);
        assert_eq!(*app.marker_maps.maps[0], *stored, "the library file gives the same map back");
        assert_eq!(app.marker_maps.chosen, None);
        app.choose_marker_map(Some(stored.id.clone()));

        // Step 2: two passes, the scanner moving on between them. The first is the reference, the
        // second takes its placement: no Align.
        let a = capture_pass(&mut app, config.clone(), 25);
        let b = capture_pass(&mut app, config.clone(), 25);
        let pa = app.passes.iter().find(|p| p.id == a).unwrap();
        let pb = app.passes.iter().find(|p| p.id == b).unwrap();
        assert_eq!(pa.meta.alignment, AlignState::Reference);
        assert_eq!(pb.meta.alignment, AlignState::aligned(project::AlignMethod::MarkerMap, None), "{}", app.status);
        assert_eq!(pb.meta.transform, pa.meta.transform);
        assert!(pa.meta.marker_map.as_ref().is_some_and(|m| m.id == stored.id) && pb.meta.marker_map.as_ref().is_some_and(|m| m.id == stored.id));
        assert!(pa.layer.len() > 5_000 && pb.layer.len() > 5_000, "{} / {} points", pa.layer.len(), pb.layer.len());
        let frames_a = pa.meta.capture.as_ref().unwrap().lock().unwrap().rows.iter().map(|r| r.frame).min().unwrap();
        let frames_b = pb.meta.capture.as_ref().unwrap().lock().unwrap().rows.iter().map(|r| r.frame).min().unwrap();
        assert!(frames_b > frames_a + 20, "the second pass sees another part of the orbit ({frames_a}, {frames_b})");
        let project_from_world = scancraft_align::compose(&pa.meta.transform, &world_from_map.inverse());
        for (name, id) in [("first", a), ("second", b)] {
            let (rot, trans, n) = pass_pose_error(&app, id, &config, &motion, &project_from_world);
            println!("{name} pass: {n} tracked frames, pose error max {rot:.3} deg / {trans:.3} mm against the simulator truth");
            assert!(n >= 20, "{name}: {n} tracked frames");
            assert!(rot < 0.5 && trans < 1.5, "{name}: {rot} deg / {trans} mm");
        }

        // Saved and opened again: the passes keep their map and placement, and the map is listed
        // even where the library lost it.
        let folder = dir.join("Desk project");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert!(folder.join(project::marker_map_path(a)).is_file() && folder.join(project::marker_map_path(b)).is_file(), "{}", app.status);
        release(&mut app);
        std::fs::remove_dir_all(&library).unwrap();
        let mut other = self::app();
        other.marker_maps = marker_map_ops::MarkerMaps::open(library.clone());
        other.prefs.work_root = Some(dir.join("work"));
        other.open_project(folder.clone());
        wait_for_jobs(&mut other, Duration::from_secs(60));
        assert_eq!(other.passes.len(), 2, "{}", other.status);
        let ob = other.passes.iter().find(|p| p.id == b).unwrap();
        assert_eq!(ob.meta.alignment, AlignState::aligned(project::AlignMethod::MarkerMap, None));
        assert_eq!(ob.meta.marker_map.as_deref(), Some(&*stored));
        assert!(other.marker_maps.get(&stored.id).is_some(), "the project's map is listed");
        release(&mut other);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A Revo Scan `marker_framework.mkf` (version 3, 104-byte records) with these centres.
    fn write_mkf(path: &std::path::Path, centres: &[[f64; 3]]) {
        let mut bytes = Vec::new();
        bytes.extend_from_slice(&3u32.to_le_bytes());
        bytes.extend_from_slice(&(centres.len() as u32).to_le_bytes());
        for c in centres {
            let mut rec = [0u8; 104];
            for (k, v) in c.iter().chain([0.0, 0.0, 1.0].iter()).enumerate() {
                rec[k * 8..k * 8 + 8].copy_from_slice(&v.to_le_bytes());
            }
            rec[48..52].copy_from_slice(&(-1i32).to_le_bytes());
            rec[92..96].copy_from_slice(&3.0f32.to_le_bytes());
            bytes.extend_from_slice(&rec);
        }
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(path, bytes).unwrap();
    }

    #[test]
    fn revo_markers_import_as_a_marker_map_named_after_their_project() {
        let dir = temp_dir("revo-markers");
        let mut app = app();
        app.marker_maps = marker_map_ops::MarkerMaps::open(dir.join("library"));
        let centres = [[10.0, 0.0, 0.0], [60.0, 5.0, 1.0], [30.0, 50.0, 0.0], [-20.0, 40.0, 2.0], [-35.0, -10.0, 0.5], [5.0, -45.0, 0.0]];
        let file = dir.join("Bracket").join("marker_framework.mkf");
        write_mkf(&file, &centres);
        app.import_revo_markers(&file);
        assert_eq!(app.marker_maps.maps.len(), 1, "{}", app.status);
        let map = app.marker_maps.maps[0].clone();
        assert_eq!(map.name, "Bracket");
        assert_eq!(map.origin, scancraft_markers::MapOrigin::Imported { file: "marker_framework.mkf".into() }, "only the file name, no path");
        assert_eq!(map.map.positions(), centres.iter().map(|c| Vec3::new(c[0] as f32, c[1] as f32, c[2] as f32)).collect::<Vec<_>>());
        assert!((map.map.markers[0].diameter_mm - 6.0).abs() < 1e-6);
        assert_eq!(app.marker_maps.chosen.as_deref(), Some(map.id.as_str()));
        assert!(app.marker_maps.in_library(&map));
        // A typed name wins; too few markers are refused; a broken file is refused.
        app.marker_maps.next_name = "Wall".into();
        write_mkf(&dir.join("x").join("few.mkf"), &centres[..3]);
        app.import_revo_markers(&dir.join("x").join("few.mkf"));
        assert_eq!(app.marker_maps.maps.len(), 1);
        assert!(app.status.contains("3 markers"), "{}", app.status);
        std::fs::write(dir.join("x").join("broken.mkf"), [1u8, 2, 3]).unwrap();
        app.import_revo_markers(&dir.join("x").join("broken.mkf"));
        assert_eq!(app.marker_maps.maps.len(), 1);
        assert!(app.status.starts_with("Not imported"), "{}", app.status);
        app.import_revo_markers(&file);
        assert_eq!(app.marker_maps.maps.last().unwrap().name, "Wall");
        // Delete Marker Map removes the chosen one from the library folder.
        let wall = app.marker_maps.chosen.clone().unwrap();
        let path = app.marker_maps.dir.join(app.marker_maps.get(&wall).unwrap().file_name());
        app.delete_marker_map(&wall);
        assert!(!path.exists() && app.marker_maps.get(&wall).is_none() && app.marker_maps.chosen.is_none());
        // A map chosen for Global Marker tracking makes a capture track against it; other modes
        // and no choice do not.
        app.choose_marker_map(Some(map.id.clone()));
        let gm = ScanConfig { tracking: scancraft_driver::TrackingMode::GlobalMarker, ..ScanConfig::default() };
        assert!(app.marker_map_for_capture(&gm).is_some());
        assert!(app.marker_map_for_capture(&ScanConfig { tracking: scancraft_driver::TrackingMode::Marker, ..ScanConfig::default() }).is_none());
        app.choose_marker_map(None);
        assert!(app.marker_map_for_capture(&gm).is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn simulator_device(app: &mut ScanCraftApp, device: scancraft_driver::MockDevice) {
        app.connect_device(Box::new(device), "mock");
        pump(app, Duration::from_secs(60), "the simulator", &|a| a.connection.is_some());
    }

    /// Rows in the pass's `tracking.csv` in its recording folder (no project save needed).
    fn capture_csv_rows(app: &ScanCraftApp, id: u32) -> usize {
        let dir = capture_of(app, id).lock().unwrap().record_root.clone().expect("a recording folder");
        scancraft_io::capture::read_tracking_log(&dir.join(scancraft_io::capture::tracking_log_path(id))).map(|r| r.len()).unwrap_or(0)
    }

    #[test]
    fn a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files() {
        // A Stop ends the capture from the event loop, but the worker can still be holding the
        // frame it had received (at most one): it logs that frame's row after the stop wrote the
        // capture files. The worker must write them once more when it has logged it.
        let dir = temp_dir("stop-last-frame");
        let mut app = recording_app_motion(&dir, scancraft_driver::mock::MockMotion { period_ms: 200, ..Default::default() });
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running && a.active_pass.is_some());
        let id = app.active_pass.unwrap();
        pump(&mut app, Duration::from_secs(120), "a few tracked frames", &|a| logged(a, id) >= 3);
        // Frames the worker has taken but not finished: it counts a frame as received (minus the
        // ones it skipped for a newer one) before it reaches the tracker, and as processed when it
        // logs the row.
        let in_hand = |app: &ScanCraftApp| {
            let c = capture_of(app, id);
            let log = c.lock().unwrap();
            let f = &log.record.captures[0].frames;
            f.received - f.skipped_for_newer - f.processed
        };
        // Hold the tracker: the worker takes a frame but cannot finish it, so its row is missing
        // when the stop writes the files. The worker may already hold that frame when the lock is
        // taken (under load it often does: the received count then never moves again, which is
        // what this test used to wait for), so wait for the state itself, and for it to last, as a
        // worker that is not blocked logs its row within milliseconds.
        let tracker = app.passes.iter().find(|p| p.id == id).unwrap().tracker.clone();
        let held = tracker.lock().unwrap();
        let since = std::cell::Cell::new(None::<Instant>);
        pump(&mut app, Duration::from_secs(60), "a frame in the worker's hands", &|a| {
            if in_hand(a) == 0 {
                since.set(None);
                return false;
            }
            let start = *since.get().get_or_insert_with(Instant::now);
            since.set(Some(start));
            start.elapsed() >= Duration::from_millis(300)
        });
        let root = capture_of(&app, id).lock().unwrap().record_root.clone().unwrap();
        let record = root.join(scancraft_io::capture::capture_path(id));
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        // The stop's own write lands while the row is still missing (`end()` is set before the
        // write, so the file holding an end time means this write has come).
        let t0 = Instant::now();
        let ended = |p: &std::path::Path| scancraft_io::capture::read_capture(p).ok().and_then(|r| r.captures.first().and_then(|c| c.ended_utc.clone())).is_some();
        while !ended(&record) && t0.elapsed() < Duration::from_secs(30) {
            std::thread::sleep(Duration::from_millis(10));
        }
        let at_stop = capture_csv_rows(&app, id);
        assert_eq!(at_stop, logged(&app, id), "the stop wrote the row early");
        drop(held);
        // The worker logs its frame, writes the capture files once more and then ends.
        pump(&mut app, Duration::from_secs(60), "the worker's last row", &|a| logged(a, id) > at_stop);
        let t0 = Instant::now();
        while app.scan_workers.running(id) > 0 && t0.elapsed() < Duration::from_secs(60) {
            app.poll_device_events();
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(app.scan_workers.running(id), 0, "the worker did not end");
        let t0 = Instant::now();
        while capture_csv_rows(&app, id) != logged(&app, id) && t0.elapsed() < Duration::from_secs(10) {
            std::thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(capture_csv_rows(&app, id), logged(&app, id), "the capture files lost the frame the worker had queued");
        let _ = std::fs::remove_dir_all(&root);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_save_started_before_the_scan_worker_ended_waits_and_holds_every_row() {
        // Save is only possible once the capture is Idle, which the stop reaches before its
        // worker has logged the frame it had queued. The save must wait for the worker.
        let dir = temp_dir("save-waits-worker");
        let mut app = recording_app(&dir);
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 10);
        // Another worker of the pass, as a stop right after the save would leave.
        app.scan_workers.begin(id);
        let folder = dir.join("Project");
        app.save_project(folder.clone());
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_millis(400) {
            app.poll_jobs();
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(app.busy.is_some(), "the save went ahead while a scan worker was still running: {}", app.status);
        app.scan_workers.end(id);
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert!(!app.busy.is_some(), "{}", app.status);
        assert_eq!(
            scancraft_io::capture::read_tracking_log(&folder.join("pass-1/tracking.csv")).unwrap().len(),
            logged(&app, id),
            "the saved tracking log misses a row"
        );
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_save_right_after_a_stop_holds_every_logged_frame() {
        let dir = temp_dir("save-after-stop");
        let mut app = recording_app(&dir);
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running && a.active_pass.is_some());
        let id = app.active_pass.unwrap();
        pump(&mut app, Duration::from_secs(120), "frames", &|a| logged(a, id) >= 20);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        // No settle: the save itself has to pick up the final files.
        let folder = dir.join("Project");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        let (rows, processed) = {
            let capture = capture_of(&app, id);
            let log = capture.lock().unwrap();
            (log.rows.len(), log.record.total_frames().processed)
        };
        assert_eq!(processed as usize, rows, "the capture record and the tracking log disagree");
        assert_eq!(scancraft_io::capture::read_tracking_log(&folder.join("pass-1/tracking.csv")).unwrap().len(), rows);
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_stop_right_after_start_leaves_the_scanner_idle_and_the_next_capture_works() {
        let mut app = app();
        // Fast frames, so some stops land while the capture is still starting.
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 20, ..Default::default() });
        for i in 0..6 {
            app.start_scan();
            app.stop_scan();
            pump(&mut app, Duration::from_secs(60), "the quick stop", &|a| a.capture == Capture::Idle);
            let t0 = Instant::now();
            while app.scan_workers.any() && t0.elapsed() < Duration::from_secs(60) {
                app.poll_device_events();
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(!app.scan_workers.any(), "a scan worker was left running after quick stop {i}");
        }
        // The stream was really stopped: a normal capture still runs and adds its own pass.
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        assert!(logged(&app, id) >= 5, "{}", app.status);
        assert_eq!(app.capture, Capture::Idle);
    }

    #[test]
    fn a_stop_while_the_capture_is_still_starting_stops_the_stream_the_start_opened() {
        // The race the fix closes: the stop task can take the device lock before the start task,
        // finds the scanner idle, and the start then opens a stream no one is watching.
        let mut app = app();
        let streaming = Arc::new(AtomicBool::new(false));
        let device = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
            .with_motion(scancraft_driver::mock::MockMotion { period_ms: 20, ..Default::default() })
            .with_stream_probe(Arc::clone(&streaming));
        app.connect_device(Box::new(device), "mock");
        pump(&mut app, Duration::from_secs(60), "the simulator", &|a| a.connection.is_some());
        // The start task waits before it takes the device lock: the stop gets there first, as it
        // can on a loaded machine, without leaving the test to chance.
        app.start_delay = Some(Duration::from_millis(300));
        app.start_scan();
        assert_eq!(app.capture, Capture::Starting);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
        // Give the start task (held 300 ms) time to open and close the stream it started.
        std::thread::sleep(Duration::from_millis(1200));
        assert!(!streaming.load(Ordering::SeqCst), "the scanner was left streaming after a stop pressed while the capture was starting");
        assert!(!app.scan_workers.any());
    }

    #[test]
    fn a_continue_pressed_while_the_capture_is_stopping_is_refused_with_a_clear_reason() {
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 60, ..Default::default() });
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running && a.active_pass.is_some());
        let id = app.active_pass.unwrap();
        pump(&mut app, Duration::from_secs(120), "frames", &|a| logged(a, id) >= 5);
        app.stop_scan();
        // At once: the capture is still stopping.
        app.continue_scan(id);
        assert!(app.status.contains("Wait for the capture to stop"), "{}", app.status);
        pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
        assert_eq!(app.passes.len(), 1, "a refused Continue made no pass");
        // Once stopped, Continue works and adds a second session to the same pass.
        let before = logged(&app, id);
        app.continue_scan(id);
        pump(&mut app, Duration::from_secs(60), "the continued capture", &|a| a.capture == Capture::Running && a.active_pass == Some(id));
        pump(&mut app, Duration::from_secs(120), "continued frames", &|a| logged(a, id) >= before + 5);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the continued capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        assert_eq!(app.passes.len(), 1);
        assert_eq!(capture_of(&app, id).lock().unwrap().record.captures.len(), 2, "one record, two sessions");
    }

    /// Starts a capture and waits for it to run; returns the pass it fills.
    fn start_running(app: &mut ScanCraftApp, continue_id: Option<u32>) -> u32 {
        match continue_id {
            Some(id) => app.continue_scan(id),
            None => app.start_scan(),
        }
        pump(app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running && a.active_pass.is_some());
        app.active_pass.unwrap()
    }

    /// Waits for `frames` more tracked frames of pass `id`, then stops cleanly.
    fn stop_after(app: &mut ScanCraftApp, id: u32, frames: usize) {
        let before = logged(app, id);
        pump(app, Duration::from_secs(120), "frames to be tracked", &|a| logged(a, id) >= before + frames);
        app.stop_scan();
        pump(app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(app, id);
    }

    fn shown(app: &ScanCraftApp, id: u32) -> bool {
        app.passes.iter().find(|p| p.id == id).is_some_and(|p| p.layer.visible)
    }

    /// A new pass in its own frame (Moved) is scanned alone: the earlier passes are hidden at its
    /// start, once said in the status line, without a history step, and stay hidden after the
    /// stop. Continuing a pass hides nothing.
    #[test]
    fn a_new_pass_hides_the_earlier_ones_but_continuing_does_not() {
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 60, ..Default::default() });
        let first = start_running(&mut app, None);
        assert!(!app.status.contains("earlier passes hidden"), "nothing to hide: {}", app.status);
        stop_after(&mut app, first, 6);
        assert!(shown(&app, first));

        // A second pass, always a fresh scan in its own frame: only the live pass shows.
        let steps = app.history.timeline().len();
        let second = start_running(&mut app, None);
        assert_ne!(second, first);
        assert!(!shown(&app, first) && shown(&app, second), "only the new pass is shown while scanning");
        assert!(app.status.contains("earlier passes hidden while scanning"), "{}", app.status);
        assert_eq!(app.history.timeline().len(), steps, "hiding is no history step");
        stop_after(&mut app, second, 6);
        assert!(!shown(&app, first) && shown(&app, second), "after the stop the passes stay as they are");

        // Continuing the second pass with the first shown again: nothing new is hidden.
        app.passes.iter_mut().find(|p| p.id == first).unwrap().layer.visible = true;
        assert_eq!(start_running(&mut app, Some(second)), second);
        assert!(shown(&app, first) && shown(&app, second), "Continue hides nothing");
        assert!(!app.status.contains("earlier passes hidden"), "{}", app.status);
        stop_after(&mut app, second, 4);
    }

    /// The start hides the merged model and the mesh too; a capture that keeps no pass (nothing
    /// caught, nothing recorded) shows again what it hid, so the view is never left empty.
    #[test]
    fn a_new_pass_hides_the_merged_model_and_mesh_and_a_dropped_pass_shows_them_again() {
        let mut app = with_results();
        let g = app.generation();
        app.merged = Some(MergedLayer::new(PointCloud::from_points(vec![Point3D::new([0.0; 3])]), g, vec![1, 2], "Merged".into()));
        app.merged.as_mut().unwrap().layer.visible = false;
        app.passes[1].layer.visible = false;
        assert!(app.hide_for_new_pass(false));
        assert!(!app.mesh.as_ref().unwrap().visible && app.passes.iter().all(|p| !p.layer.visible));
        // A new, empty pass that catches nothing is dropped at the stop.
        add_pass(&mut app, 3, AlignState::Unaligned);
        app.passes[2].layer = CloudLayer::new(PointCloud::new(), app.generation());
        app.active_pass = Some(3);
        app.capture = Capture::Running;
        let (points, kept_empty) = app.finish_capture();
        assert_eq!((points, kept_empty), (0, false));
        assert!(!app.passes.iter().any(|p| p.id == 3));
        assert!(app.mesh.as_ref().unwrap().visible && shown(&app, 1), "what was shown before is shown again");
        assert!(!shown(&app, 2) && !app.merged.as_ref().unwrap().layer.visible, "what was hidden before stays hidden");
        // Nothing shown at all to hide: nothing to say.
        for p in &mut app.passes {
            p.layer.visible = false;
        }
        app.mesh.as_mut().unwrap().visible = false;
        assert!(!app.hide_for_new_pass(false));
    }

    /// A pass that starts in the project frame (Global Marker on a shared map)
    /// hides only the passes that are not placed: the placed ones, the merged model and the mesh
    /// line up with it and stay.
    #[test]
    fn a_pass_in_the_project_frame_hides_only_the_unplaced_passes() {
        let mut app = with_results();
        let g = app.generation();
        app.merged = Some(MergedLayer::new(PointCloud::from_points(vec![Point3D::new([0.0; 3])]), g, vec![1], "Merged".into()));
        assert!(app.hide_for_new_pass(true));
        assert!(shown(&app, 1) && !shown(&app, 2), "only the unaligned pass is hidden");
        assert!(app.mesh.as_ref().unwrap().visible && app.merged.as_ref().unwrap().layer.visible);
        // With nothing unplaced shown there is nothing to hide (and nothing to say).
        app.hidden_for_capture = None;
        assert!(!app.hide_for_new_pass(true));
    }

    /// A new pass kept with no points for its raw recording would leave the view empty: what
    /// its start hid is shown again.
    #[test]
    fn an_empty_pass_kept_for_its_raw_recording_shows_again_what_its_start_hid() {
        let mut app = with_results();
        app.passes[1].layer.visible = false;
        assert!(app.hide_for_new_pass(false));
        add_pass(&mut app, 3, AlignState::Unaligned);
        app.passes[2].layer = CloudLayer::new(PointCloud::new(), app.generation());
        let log = crate::capture::CaptureLog::shared();
        {
            let mut l = log.lock().unwrap();
            l.record.raw_main = Some("raw.bin".into());
            l.record.captures.push(scancraft_io::capture::CaptureSegment { recording: serde_json::json!({ "bytes_written": 4096 }), ..Default::default() });
        }
        app.passes[2].meta.capture = Some(log);
        app.active_pass = Some(3);
        app.capture = Capture::Running;
        let (points, kept_empty) = app.finish_capture();
        assert_eq!((points, kept_empty), (0, true));
        assert!(app.passes.iter().any(|p| p.id == 3), "the empty pass is kept for its recording");
        assert!(app.mesh.as_ref().unwrap().visible && shown(&app, 1), "what was shown before is shown again");
        assert!(!shown(&app, 2), "what was hidden before stays hidden");
    }

    /// The view test of `reveal_something` counts only layers with points: an empty pass alone
    /// shown is an empty view.
    #[test]
    fn an_empty_pass_alone_shown_counts_as_an_empty_view() {
        let mut app = with_results();
        app.mesh.as_mut().unwrap().visible = false;
        for p in &mut app.passes {
            p.layer.visible = false;
        }
        add_pass(&mut app, 3, AlignState::Unaligned);
        app.passes[2].layer = CloudLayer::new(PointCloud::new(), app.generation());
        app.reveal_something(false);
        assert!(shown(&app, 1) && shown(&app, 2));
    }

    #[test]
    fn a_save_then_continue_in_the_same_pass_appends_a_session_and_keeps_every_row() {
        let dir = temp_dir("save-continue");
        let mut app = recording_app(&dir);
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 15);
        let folder = dir.join("Project");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        let first = logged(&app, id);
        assert_eq!(scancraft_io::capture::read_tracking_log(&folder.join("pass-1/tracking.csv")).unwrap().len(), first);
        continue_pass(&mut app, id, 8);
        assert_eq!(app.passes.len(), 1, "Continue in the same pass made no second pass");
        {
            let capture = capture_of(&app, id);
            let log = capture.lock().unwrap();
            assert_eq!(log.record.captures.len(), 2);
            assert!(log.record.captures[1].continued);
            assert!(log.rows.len() >= first + 8, "{} rows after the first save's {first}", log.rows.len());
        }
        // Saving again: the second session and its rows are in the saved copy.
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert_eq!(scancraft_io::capture::read_tracking_log(&folder.join("pass-1/tracking.csv")).unwrap().len(), logged(&app, id));
        let file = scancraft_io::project::load_project(&folder).unwrap().0;
        assert_eq!(file.passes.len(), 1);
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn several_passes_with_different_settings_are_kept_apart() {
        let dir = temp_dir("pass-settings");
        let mut app = recording_app(&dir);
        let feature = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 8);
        let colour = capture_pass(&mut app, ScanConfig { color_texture: true, ..ScanConfig::default() }, 8);
        let marker = capture_pass(
            &mut app,
            ScanConfig { turntable_mode: scancraft_driver::TurntableMode::TurntableContinuous, tracking: scancraft_driver::TrackingMode::Marker, color_texture: false, ..ScanConfig::default() },
            20,
        );
        assert_eq!((feature, colour, marker), (1, 2, 3), "one pass per capture");
        assert_eq!(app.passes.len(), 3);
        for (id, tracking, color) in [
            (feature, scancraft_driver::TrackingMode::Feature, false),
            (colour, scancraft_driver::TrackingMode::Feature, true),
            (marker, scancraft_driver::TrackingMode::Marker, false),
        ] {
            let capture = capture_of(&app, id);
            let log = capture.lock().unwrap();
            let cfg = &log.record.captures[0].scan_config;
            assert_eq!(cfg["tracking"], serde_json::json!(tracking), "pass {id}: {cfg}");
            assert_eq!(cfg["color_texture"], serde_json::json!(color), "pass {id}: {cfg}");
            assert!(log.rows.len() >= 5, "pass {id}: {} rows", log.rows.len());
        }
        // Each pass has its own raw recording.
        let root = capture_of(&app, feature).lock().unwrap().record_root.clone().unwrap();
        for id in [feature, colour, marker] {
            assert!(root.join(scancraft_io::project::pass_dir(id)).join("raw.bin").is_file(), "pass {id} has no recording");
        }
        // Saving and opening keeps the three passes and their settings.
        let folder = dir.join("Project");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        release(&mut app);
        let mut again = self::app();
        again.open_project(folder.clone());
        wait_for_jobs(&mut again, Duration::from_secs(60));
        assert_eq!(again.passes.len(), 3, "{}", again.status);
        let second = capture_of(&again, 2);
        let second = second.lock().unwrap();
        assert_eq!(second.record.captures[0].scan_config["color_texture"], serde_json::json!(true));
        drop(second);
        let third = capture_of(&again, 3);
        let third = third.lock().unwrap();
        assert_eq!(third.record.captures[0].scan_config["tracking"], serde_json::json!("Marker"));
        release(&mut again);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_stream_that_ends_by_itself_ends_the_capture_with_an_error_and_keeps_the_pass() {
        let dir = temp_dir("device-error");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        app.record_simulator = true;
        app.min_free_to_record = (200 << 20, 100 << 20);
        let streaming = Arc::new(AtomicBool::new(false));
        let device = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
            .with_motion(scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() })
            .with_frame_limit(15)
            .with_stream_probe(Arc::clone(&streaming));
        simulator_device(&mut app, device);
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running && a.active_pass.is_some());
        let id = app.active_pass.unwrap();
        // The stream ends by itself (no Stop): the app ends the capture instead of waiting.
        pump(&mut app, Duration::from_secs(60), "the stream to end", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        // The scanner is told to stop too: a session that only closed on the host side must not
        // stay open on the device (one client at a time).
        let t0 = Instant::now();
        while streaming.load(Ordering::SeqCst) && t0.elapsed() < Duration::from_secs(10) {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(!streaming.load(Ordering::SeqCst), "the scanner was left streaming after its stream died");
        assert!(app.status.starts_with("Capture ended: the scanner stopped sending frames"), "{}", app.status);
        assert!(app.passes.iter().any(|p| p.id == id), "the pass is kept: {}", app.status);
        assert!(logged(&app, id) > 0);
        assert!(capture_of(&app, id).lock().unwrap().record.captures[0].ended_utc.is_some(), "the session has an end time");
        // A save right after it works and holds every row.
        let folder = dir.join("Project");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert_eq!(scancraft_io::capture::read_tracking_log(&folder.join("pass-1/tracking.csv")).unwrap().len(), logged(&app, id));
        // Another capture can follow on the same connection.
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "a capture after the error", &|a| a.capture == Capture::Running);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the second capture to stop", &|a| a.capture == Capture::Idle);
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_tab_close_or_quit_while_scanning_does_not_touch_the_running_capture() {
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 60, ..Default::default() });
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running);
        // Neither closing the tab nor quitting may kill a streaming worker.
        app.request_close_tab(0);
        assert!(app.close_prompt.is_none(), "closing was allowed while scanning");
        assert_eq!(app.capture, Capture::Running, "closing stopped the capture behind the user's back");
        assert_eq!(app.tabs_held(), Some("Stop the capture first"));
        app.save_all_then_quit();
        assert!(!app.close_window && app.save_all_queue.is_none());
        assert_eq!(app.capture, Capture::Running);
        assert_eq!(app.scan_workers.running(app.active_pass.unwrap()), 1, "the running capture's worker is still there");
        // The normal stop path still ends it.
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
        let t0 = Instant::now();
        while app.scan_workers.any() && t0.elapsed() < Duration::from_secs(60) {
            app.poll_device_events();
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(!app.scan_workers.any());
        assert_eq!(app.tabs_held(), None);
    }

    #[test]
    fn quitting_without_saving_a_running_capture_waits_for_its_normal_stop() {
        // A running capture is unsaved work, so the window's close asks Quit / Save All. Save
        // All is held during a capture, but "Quit Without Saving" is not: it must still end the
        // stream through the normal stop (the main loop's close-when-idle), never by closing the
        // window on a streaming worker.
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 60, ..Default::default() });
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running);
        assert!(app.dirty(), "a running capture is unsaved work");
        assert_eq!(app.save_all_blocked(), Some("Stop the capture first"));
        app.close_prompt = Some(ClosePrompt::Quit);
        app.quit_without_saving();
        assert!(app.close_prompt.is_none());
        assert!(!app.quit_confirmed, "a quit is never confirmed while a capture runs: only once its normal stop has ended it");
        assert!(app.close_window, "the close is left to the main loop, which stops the capture first");
        assert_eq!(app.capture, Capture::Running, "the stream is not dropped behind the stop");
        assert_eq!(app.scan_workers.running(app.active_pass.unwrap()), 1, "the running capture's worker is still there");
        // The normal stop path still ends it.
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
        let t0 = Instant::now();
        while app.scan_workers.any() && t0.elapsed() < Duration::from_secs(60) {
            app.poll_device_events();
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(!app.scan_workers.any());
        // The project had unsaved changes when the user chose to quit without saving: that
        // choice covers what the capture added, so the main loop's close after the stop goes
        // through without a second question (a Continue on a saved project asks: see below).
        assert!(!app.quit_confirmed, "not before the main loop closes");
        app.capture_stopped_for_quit();
        assert!(app.quit_confirmed, "no second question after the stop");
    }

    #[test]
    fn a_continued_capture_on_a_saved_project_is_never_quit_without_the_question() {
        // Continue on a saved project changes nothing the project counts until the capture ends,
        // so the project looks clean while minutes of scan data stream in. Neither an installer
        // nor a quit may take that for "nothing unsaved".
        let dir = temp_dir("continue-quit");
        let folder = dir.join("Bracket");
        let mut app = recording_app(&dir);
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 5);
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert!(!app.any_dirty(), "{}", app.status);
        app.continue_scan(id);
        pump(&mut app, Duration::from_secs(60), "the capture to continue", &|a| a.capture == Capture::Running);
        assert!(!app.any_dirty(), "a continued capture counts as clean until it ends (why the capture itself must count)");
        // The installer's question is answered no, and its response is the close flow.
        let state = crate::session_close::AppState { dirty: app.any_dirty(), capture: app.capture != Capture::Idle, streaming: app.previewing, busy: app.busy.is_some() };
        let hold = crate::session_close::hold(crate::session_close::EndKind::CloseApp, state);
        assert_eq!(hold, Some(crate::session_close::Hold::Capture));
        assert_eq!(crate::session_close::response(crate::session_close::EndKind::CloseApp, hold, true), crate::session_close::Response::CloseFlow, "not a quit, even after WM_ENDSESSION");
        // A quit while it runs is not confirmed; the stop makes the project dirty and the close
        // that follows asks.
        app.quit_without_saving();
        assert!(!app.quit_confirmed && app.close_window);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        assert!(app.any_dirty(), "the continued capture is unsaved work");
        app.capture_stopped_for_quit();
        assert!(!app.quit_confirmed, "so the window's close asks Save / Discard / Cancel");
        assert!(folder.is_dir(), "the project folder is still there");
        release(&mut app);
        drop(app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_pass_that_loses_tracking_and_is_continued_after_a_reconnect_tracks_again() {
        // The scanner is moved far too fast for the tracker: it reports lost frames. Stopping,
        // repositioning (the simulator reconnects with a normal motion) and Continue on the same
        // pass makes a second session that locks onto the pass again.
        let dir = temp_dir("lost-and-found");
        // Frames 8-20: the scanner is knocked sideways, which the IMU does not see, so the
        // tracker refuses those frames; it tracks before and can lock on again after them.
        let mut app = recording_app_motion(&dir, scancraft_driver::mock::MockMotion { period_ms: 60, disturb_frames: Some((8, 20)), ..Default::default() });
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running && a.active_pass.is_some());
        let id = app.active_pass.unwrap();
        pump(&mut app, Duration::from_secs(120), "the knocked frames", &|a| logged(a, id) >= 25);
        {
            // Lost where the scanner is knocked, and found again later in the same pass.
            let c = capture_of(&app, id);
            let log = c.lock().unwrap();
            let lost_at = log.rows.iter().position(|r| r.state == "lost").expect("a lost frame where the scanner is knocked");
            assert!(log.rows[lost_at..].iter().any(|r| r.state == "tracking"), "tracking is found again: {:?}", log.rows.iter().map(|r| r.state.as_str()).collect::<Vec<_>>());
        }
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        let first_session_rows = capture_of(&app, id).lock().unwrap().rows.len();
        simulator_reconnect(&mut app, scancraft_driver::mock::MockMotion { period_ms: 90, ..Default::default() });
        app.continue_scan(id);
        pump(&mut app, Duration::from_secs(60), "the continued capture", &|a| a.capture == Capture::Running && a.active_pass == Some(id));
        pump(&mut app, Duration::from_secs(120), "the continued capture to track again", &|a| {
            let capture = capture_of(a, id);
            let log = capture.lock().unwrap();
            log.rows.iter().skip(first_session_rows).any(|r| r.state == "tracking")
        });
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the continued capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        {
            let capture = capture_of(&app, id);
            let log = capture.lock().unwrap();
            assert_eq!(log.record.captures.len(), 2);
            assert!(log.rows.iter().skip(first_session_rows).any(|r| r.segment == 1 && r.state == "tracking"), "the continued session tracks");
        }
        assert_eq!(app.passes.len(), 1);
        assert!(app.passes[0].layer.len() > 0, "the pass kept its points");
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn merge_names_the_passes_it_takes_whole_because_isolation_is_not_sure() {
        // The doubtful plate of the Clean test above: nothing but a plane stands apart, so the
        // automatic isolation keeps the whole pass and says it is not sure.
        let mut app = app();
        add_fixed_pass(&mut app, 1, plate_with_ribs(false), Transform::default());
        app.merge_passes();
        finish_job(&mut app);
        let status = app.status.clone();
        assert!(app.merged.is_some(), "{status}");
        assert!(status.contains("Scan 1 taken whole (isolation not sure: check it in Clean)"), "{status}");
        assert!(app.merged.as_ref().is_some_and(|m| m.summary.contains("Scan 1 taken whole")), "the merged model's own summary");
        // The wording of the note, singular and plural.
        let names = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        assert_eq!(project_ops::whole_unsure_note(&[]), None);
        assert_eq!(project_ops::whole_unsure_note(&names(&["Scan 1"])).unwrap(), "Scan 1 taken whole (isolation not sure: check it in Clean)");
        assert_eq!(project_ops::whole_unsure_note(&names(&["Scan 1", "Scan 2"])).unwrap(), "Scan 1 and Scan 2 taken whole (isolation not sure: check them in Clean)");
        assert_eq!(project_ops::whole_unsure_note(&names(&["Scan 1", "Scan 2", "Scan 3"])).unwrap(), "Scan 1, Scan 2 and Scan 3 taken whole (isolation not sure: check them in Clean)");
    }

    #[test]
    fn the_save_project_form_is_a_modal_and_escape_cancels_it() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        app.open_tool(Tool::SaveProject);
        app.pending_close = true;
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        // No card on the right any more: the form is a centred modal.
        let bounds = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 800.0));
        assert_eq!(crate::ui_panels::properties(&mut app, &ctx, bounds), egui::Rect::NOTHING, "no card for Save Project");
        assert_eq!(app.tool, Some(Tool::SaveProject), "the modal is up, not closed by drawing");
        // A frame with the modal (egui knows its layer only from the next frame), then Esc:
        // it cancels the modal, and the close it was opened for with it.
        let frame = |events: Vec<egui::Event>| egui::RawInput { screen_rect: Some(bounds), events, ..Default::default() };
        let _ = crate::test_frame::run_ui(&ctx, frame(Vec::new()), |ui| {
            ui.set_width(600.0);
            crate::ui_panels::save_project_modal(&mut app, &ctx);
        });
        assert_eq!(app.tool, Some(Tool::SaveProject), "the first frame shows it");
        let _ = crate::test_frame::run_ui(&ctx, frame(vec![egui::Event::Key { key: egui::Key::Escape, physical_key: None, pressed: true, repeat: false, modifiers: egui::Modifiers::default() }]), |ui| {
            ui.set_width(600.0);
            crate::ui_panels::save_project_modal(&mut app, &ctx);
        });
        assert_eq!(app.tool, None, "Esc cancels the Save modal");
        assert!(!app.pending_close, "and the close waiting for the save");
    }

    #[test]
    fn a_timeline_jump_restores_the_view_stored_with_that_step() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let view = |x: f32| Camera { eye: Vec3::new(x, -300.0, 150.0), target: Vec3::new(10.0, 0.0, 0.0), ..Default::default() };
        app.camera = view(100.0);
        app.record_step("Step A");
        app.camera = view(200.0);
        app.record_step("Step B");
        app.camera = view(300.0);
        // Jumping back and forth goes to the view each state was left with, not a fit.
        app.jump_to_step(0);
        assert_eq!(app.camera.eye, view(100.0).eye);
        assert_eq!(app.camera.target, view(100.0).target);
        app.jump_to_step(1);
        assert_eq!(app.camera.eye, view(200.0).eye);
        app.jump_to_step(2);
        assert_eq!(app.camera.eye, view(300.0).eye);
    }

    // ------------------------------------------------------------ view during a capture

    /// An evenly filled cube of `n` points: a stand-in for the object being scanned.
    fn cube_points(n: usize, centre: Vec3, half: f32) -> Vec<Point3D> {
        let side = (n as f32).cbrt().ceil() as usize;
        let f = |v: usize| -half + 2.0 * half * (v as f32 + 0.5) / side as f32;
        (0..side * side * side).take(n).map(|i| Point3D::new((centre + Vec3::new(f(i / (side * side)), f((i / side) % side), f(i % side))).to_array())).collect()
    }

    fn scan_update(points: Vec<Point3D>) -> ScanUpdate {
        ScanUpdate {
            ir_image: None,
            depth_image: None,
            color_image: None,
            distance_mm: None,
            tracking: None,
            new_points: points,
            keyframes: Vec::new(),
            rgb_keyframes: Vec::new(),
            ai_mask_overlay: None,
            ai_status: None,
            color_frame_index: None,
            overlay: None,
            rates: None,
            track_basis: None,
        }
    }

    /// A running capture of a new, empty pass `id` (the others hidden as at a real start),
    /// fed through the scan update channel like the scan worker does.
    fn start_view_capture(app: &mut ScanCraftApp, id: u32) -> mpsc::Sender<ScanUpdate> {
        for p in &mut app.passes {
            p.layer.visible = false;
        }
        add_fixed_pass(app, id, Vec::new(), Transform::default());
        app.passes.last_mut().unwrap().meta.alignment = AlignState::Unaligned;
        app.active_pass = Some(id);
        app.capture = Capture::Running;
        app.begin_view_follow();
        let (tx, rx) = mpsc::channel(16);
        app.updates = Some(rx);
        tx
    }

    fn feed(app: &mut ScanCraftApp, tx: &mpsc::Sender<ScanUpdate>, points: Vec<Point3D>) {
        tx.try_send(scan_update(points)).unwrap();
        app.poll_updates(&egui::Context::default());
    }

    /// Lets an eased reframe run to its end.
    fn settle_view(app: &mut ScanCraftApp) {
        app.step_view_ease(Instant::now() + view_ops_ease() * 2);
        assert!(!app.view_follow.easing());
    }

    fn view_ops_ease() -> Duration {
        view_ops::EASE
    }

    fn distance(c: &Camera) -> f32 {
        (c.eye - c.target).length()
    }

    #[test]
    fn the_first_points_of_a_capture_are_framed_eased_in() {
        let mut app = app();
        let tx = start_view_capture(&mut app, 1);
        let before = app.camera.clone();
        let centre = Vec3::new(400.0, -150.0, 30.0);
        feed(&mut app, &tx, cube_points(1000, centre, 40.0));
        assert!(app.view_follow.easing(), "the first points start a reframe");
        // Half way the camera is between the old view and the new one: no jump.
        app.step_view_ease(Instant::now() + view_ops_ease() / 2);
        let mid = app.camera.target;
        assert!(mid.distance(before.target) > 5.0 && mid.distance(centre) > 5.0, "eased, not jumped: {mid:?}");
        settle_view(&mut app);
        assert!(app.camera.target.distance(centre) < 1.0, "framed on the points: {:?}", app.camera.target);
        let dir = |c: &Camera| (c.eye - c.target).normalize();
        assert!(dir(&app.camera).dot(dir(&before)) > 0.9999, "the view direction is kept");
        assert!(distance(&app.camera) < distance(&before), "zoomed in on a 80 mm object");
    }

    #[test]
    fn a_far_stray_or_a_misplaced_frame_does_not_reframe_the_view() {
        let mut app = app();
        let tx = start_view_capture(&mut app, 1);
        let centre = Vec3::new(0.0, 0.0, 50.0);
        feed(&mut app, &tx, cube_points(5000, centre, 50.0));
        settle_view(&mut app);
        let framed = app.camera.clone();
        // 50 strays a metre away.
        feed(&mut app, &tx, cube_points(50, centre + Vec3::new(1000.0, 0.0, 0.0), 5.0));
        feed(&mut app, &tx, cube_points(1000, centre, 50.0));
        settle_view(&mut app);
        assert_eq!((app.camera.eye, app.camera.target), (framed.eye, framed.target), "strays move nothing");
        // The scan grows to 100 000 points, then one misplaced frame of 3000 points lands 400 mm off.
        for _ in 0..19 {
            feed(&mut app, &tx, cube_points(5000, centre, 50.0));
        }
        settle_view(&mut app);
        let framed = app.camera.clone();
        feed(&mut app, &tx, cube_points(3000, centre + Vec3::new(0.0, 400.0, 0.0), 30.0));
        // More points on the object, so the extent is measured with the misplaced frame in it
        // (about 2.8 % of the points; the raw box would be 2.5x the object's).
        feed(&mut app, &tx, cube_points(3000, centre, 50.0));
        assert_eq!(app.view_follow.checked_at, 107_050, "the extent was measured after the misplaced frame");
        settle_view(&mut app);
        assert!(app.camera.target.distance(framed.target) < 1.0 && (distance(&app.camera) - distance(&framed)).abs() < 1.0, "a misplaced frame moves nothing: {:?} vs {:?}", app.camera.target, framed.target);
        // A scan that really grows is followed.
        feed(&mut app, &tx, cube_points(100_000, centre + Vec3::new(150.0, 0.0, 0.0), 200.0));
        settle_view(&mut app);
        assert!(distance(&app.camera) > distance(&framed) * 1.5, "the grown scan is framed again");
    }

    #[test]
    fn a_view_the_user_moved_is_never_reframed_during_the_capture_nor_at_its_stop() {
        let mut app = app();
        let tx = start_view_capture(&mut app, 1);
        let centre = Vec3::new(0.0, 0.0, 50.0);
        feed(&mut app, &tx, cube_points(1000, centre, 40.0));
        // The user orbits half way through the first reframe: the ease stops where it is.
        app.step_view_ease(Instant::now() + view_ops_ease() / 2);
        app.camera.orbit(0.4, 0.1);
        app.step_view_ease(Instant::now() + view_ops_ease() / 2);
        assert!(!app.view_follow.easing() && app.view_follow.touched, "camera input ends the ease");
        let mine = app.camera.clone();
        // The scan grows far past the view: still the user's view.
        feed(&mut app, &tx, cube_points(20_000, centre, 300.0));
        settle_view(&mut app);
        assert_eq!((app.camera.eye, app.camera.target, app.camera.up), (mine.eye, mine.target, mine.up));
        // A zoom, a preset or Fit count the same.
        let mut app2 = ScanCraftApp::new(app.rt.clone(), StartConnection::None, None);
        let tx2 = start_view_capture(&mut app2, 1);
        feed(&mut app2, &tx2, cube_points(1000, centre, 40.0));
        settle_view(&mut app2);
        app2.camera.set_view_preset(CameraPreset::Top);
        feed(&mut app2, &tx2, cube_points(20_000, centre, 300.0));
        settle_view(&mut app2);
        assert!(app2.view_follow.touched && app2.camera.eye.z > app2.camera.target.z && distance(&app2.camera) < 400.0, "the preset view stays");
        // Stop leaves the user's view as it is.
        app.finish_capture();
        settle_view(&mut app);
        assert_eq!((app.camera.eye, app.camera.target), (mine.eye, mine.target), "Stop does not reframe a view the user moved");
    }

    #[test]
    fn stop_frames_an_untouched_scan_without_its_strays() {
        let mut app = app();
        let tx = start_view_capture(&mut app, 1);
        let centre = Vec3::new(-200.0, 100.0, 40.0);
        feed(&mut app, &tx, cube_points(20_000, centre, 50.0));
        feed(&mut app, &tx, cube_points(100, centre + Vec3::new(0.0, 0.0, 900.0), 5.0));
        app.finish_capture();
        settle_view(&mut app);
        assert!(app.camera.target.distance(centre) < 5.0, "framed on the object, not its strays: {:?}", app.camera.target);
        assert!(distance(&app.camera) < 400.0, "{}", distance(&app.camera));
    }

    #[test]
    fn each_capture_frames_its_own_first_points() {
        let mut app = app();
        let tx = start_view_capture(&mut app, 1);
        feed(&mut app, &tx, cube_points(20_000, Vec3::new(0.0, 0.0, 50.0), 100.0));
        app.finish_capture();
        settle_view(&mut app);
        // Pass 2 in its own frame, far from pass 1, which is hidden at its start.
        let tx = start_view_capture(&mut app, 2);
        let centre = Vec3::new(-800.0, 300.0, 0.0);
        feed(&mut app, &tx, cube_points(729, centre, 20.0));
        settle_view(&mut app);
        assert!(app.camera.target.distance(centre) < 1.0, "pass 2 is framed at its start: {:?}", app.camera.target);
    }

    #[test]
    fn a_pass_started_on_the_shown_project_keeps_the_view_the_user_set_before_start() {
        let mut app = app();
        // A placed pass of 200 000 points stays shown (shared marker map).
        let centre = Vec3::new(0.0, 0.0, 50.0);
        add_fixed_pass(&mut app, 1, cube_points(200_000, centre, 150.0), Transform::default());
        app.fit_view();
        // The user zooms in on a gap before Start.
        app.camera.target = centre + Vec3::new(100.0, 0.0, 0.0);
        app.camera.eye = app.camera.target + Vec3::new(0.0, -120.0, 60.0);
        let mine = app.camera.clone();
        add_fixed_pass(&mut app, 2, Vec::new(), Transform::default());
        app.active_pass = Some(2);
        app.capture = Capture::Running;
        app.begin_view_follow();
        let (tx, rx) = mpsc::channel(16);
        app.updates = Some(rx);
        for _ in 0..5 {
            feed(&mut app, &tx, cube_points(4000, centre + Vec3::new(100.0, 0.0, 0.0), 10.0));
        }
        settle_view(&mut app);
        assert_eq!((app.camera.eye, app.camera.target), (mine.eye, mine.target), "the start and the first frames keep the view");
        assert!(!app.view_follow.touched, "still the app's to follow if the scan grows well past it");
    }

    #[test]
    fn fit_during_a_capture_frames_the_object_not_its_strays() {
        let mut app = app();
        let tx = start_view_capture(&mut app, 1);
        let centre = Vec3::new(-200.0, 100.0, 40.0);
        feed(&mut app, &tx, cube_points(20_000, centre, 50.0));
        feed(&mut app, &tx, cube_points(100, centre + Vec3::new(0.0, 0.0, 900.0), 5.0));
        settle_view(&mut app);
        app.camera.orbit(0.3, 0.1);
        app.fit_view();
        assert!(app.camera.target.distance(centre) < 5.0, "the F key / double-click frame the object: {:?}", app.camera.target);
        assert!(distance(&app.camera) < 400.0, "{}", distance(&app.camera));
        app.finish_capture();
        settle_view(&mut app);
        // Idle, Fit still frames everything shown.
        app.fit_view();
        assert!(app.camera.target.distance(centre) > 100.0, "after the capture the plain box: {:?}", app.camera.target);
    }

    #[test]
    fn the_camera_inset_button_is_disabled_until_a_scanner_is_connected() {
        let mut app = app();
        app.stage = Stage::Scan;
        let inset = |app: &ScanCraftApp| {
            crate::ui_shell::ribbon_groups(app)
                .into_iter()
                .flat_map(|g| g.buttons)
                .find(|b| b.id == "inset")
                .expect("the Camera View button")
        };
        let b = inset(&app);
        assert!(!b.enabled, "no scanner, nothing to show");
        assert_eq!(b.tip, "Connect a scanner first", "and it says why");
        simulator(&mut app, scancraft_driver::mock::MockMotion::default());
        app.stage = Stage::Scan;
        assert!(inset(&app).enabled, "with a scanner it works");
    }

    #[test]
    fn an_align_all_pass_placed_through_a_composed_pair_says_it_is_composed() {
        let mut app = app_for_outcome();
        let mut o = outcome_with_a_rival();
        let q = Quality { overlap: 0.5, rmse_mm: 0.79, inliers: 1000, ..Quality::NONE };
        o.placements[1].quality = Some(q);
        o.edges = vec![alignment::EdgeReport {
            from: 1,
            to: 2,
            kind: alignment::EdgeKind::Composed { via: vec![1, 2, 3] },
            quality: Some(q),
            verdict: Some(Verdict::Good),
            agreement: None,
            consistency: scancraft_align::Consistency::NotChecked,
            reverse_check: None,
            ambiguity: None,
        }];
        propose(&mut app, o);
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(340.0, 3000.0))), ..Default::default() };
        let out = crate::test_frame::run_ui(&ctx, input, |ui| {
            ui.set_width(300.0);
            scancraft_ui::kit::scope(ui, |ui| crate::ui_panels::poses_preview_body(&mut app, ui));
        });
        let mut texts = Vec::new();
        for clipped in &out.shapes {
            collect_shape_text(&clipped.shape, &mut texts);
        }
        let line = texts.iter().find(|t| t.contains("from Pass 1") && t.contains("RMS")).unwrap_or_else(|| panic!("the pass line: {texts:?}"));
        assert!(line.contains("composed via Pass 1 → Pass 2 → Pass 3"), "a composed fit is not listed as a measured one: {line}");
    }

    #[test]
    fn a_short_tool_card_keeps_its_height_and_a_long_one_scrolls_in_the_window() {
        let mut app = app();
        add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        // The card as drawn on screen; egui knows an Area's size only from the next frame.
        let card = |app: &mut ScanCraftApp, ctx: &egui::Context, height: f32| {
            let bounds = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, height));
            let cell = std::cell::Cell::new(egui::Rect::NOTHING);
            for _ in 0..2 {
                let _ = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(bounds), ..Default::default() }, |_ui| {
                    cell.set(crate::ui_panels::properties(app, ctx, bounds));
                });
            }
            cell.get()
        };
        // A short card with a footer shrinks to its content: the window is not filled with
        // blank space and a footer at its bottom.
        app.open_tool(Tool::Outliers);
        let short = card(&mut app, &ctx, 1000.0);
        assert!(short.height() > 100.0 && short.height() < 600.0, "a short tool card keeps its height: {short:?}");
        // A long card in a low window fills it and scrolls its body; the footer stays in it.
        app.open_tool(Tool::Crop);
        let long = card(&mut app, &ctx, 360.0);
        assert!(long.height() <= 360.5 && long.height() > 300.0, "a long card fills the window: {long:?}");
    }
    // ------------------------------------------------------------ AI models: entry points and the installer request

    /// An AI Pack status of a computer where nothing is installed.
    fn ai_not_installed() -> crate::ai_pack::AiPackStatus {
        crate::ai_pack::inspect_pack_in(std::path::Path::new("/nonexistent/scancraft-ai/models"), std::path::Path::new("/nonexistent/scancraft-ai/runtime"), None)
    }

    #[test]
    fn a_live_model_change_makes_the_live_lock_need_a_new_click_and_is_refused_while_streaming() {
        use crate::live_ai::{fake::FakeBackend, LiveAction, LiveAiRunner};
        let fake = FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        let mut app = app();
        app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(fake.clone()));
        app.live_ai.set_lockstep(true);
        app.live_ai.set_enabled(true);
        let mut runner = LiveAiRunner::new(Arc::clone(&app.live_ai));
        let rgb = scancraft_core::RgbImage { width: 8, height: 8, channels: 3, data: vec![0; 8 * 8 * 3] };

        // The object is locked and followed.
        app.live_ai.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        runner.step(1, 66, Some(&rgb));
        runner.step(2, 132, Some(&rgb));
        assert!(runner.latest().is_some_and(|m| m.tracking), "locked and tracking before the change");
        let propagated = fake.script.lock().unwrap().propagated;
        assert!(propagated >= 1);

        // A running stream refuses the change and keeps the lock.
        app.previewing = true;
        app.set_live_ai_variant(Some(scancraft_segment::ModelVariant::Sam21Tiny512Mem2Fp32));
        assert!(app.status.contains("Stop the live preview or scan"), "{}", app.status);
        app.rebenchmark_live_ai();
        assert!(app.status.contains("Stop the live preview or scan") && app.busy.is_none(), "{}", app.status);
        runner.step(3, 198, Some(&rgb));
        assert!(runner.latest().is_some_and(|m| m.tracking), "the refused change must not touch the lock");

        // Engine replaced (what a variant change / install / download does): the next frame starts
        // from nothing and nothing is followed until the user clicks again.
        // A real engine replacement (a download job here, with the network stubbed out): the lock
        // is dropped when the job's result arrives, not before.
        let resets = fake.script.lock().unwrap().resets;
        app.previewing = false;
        app.spawn_engine_job("Downloading AI models", || JobResult::Failed("test download".into()));
        assert_eq!(fake.script.lock().unwrap().resets, resets, "nothing dropped while the job runs");
        wait_for_jobs(&mut app, Duration::from_secs(20));
        assert_eq!(app.ai_engine.live_epoch_for_tests(), 1, "the live engines are out of date");
        runner.step(4, 264, Some(&rgb));
        assert!(runner.latest().is_none(), "no mask from a lock that lived in the old segmenter");
        assert_eq!(fake.script.lock().unwrap().resets, resets + 1);
        let after = fake.script.lock().unwrap().propagated;
        runner.step(5, 330, Some(&rgb));
        assert!(runner.latest().is_none());
        assert_eq!(fake.script.lock().unwrap().propagated, after, "no propagation without a click");
        app.live_ai.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        runner.step(6, 396, Some(&rgb));
        assert!(runner.latest().is_some_and(|m| m.tracking), "a new click locks again");
    }

    #[test]
    fn every_ai_download_install_remove_and_model_entry_point_refuses_while_a_stream_runs() {
        use scancraft_segment::ModelVariant;
        // Each entry point that replaces the AI engines, called while a live preview runs: all
        // go through `begin_engine_replacement`, which says why and starts nothing.
        type Entry = (&'static str, fn(&mut ScanCraftApp));
        let entries: [Entry; 7] = [
            ("download_ai_pack", |a| a.download_ai_pack()),
            ("install_ai_pack_from", |a| a.install_ai_pack_from(std::path::PathBuf::from("/nonexistent/scancraft-ai-folder"))),
            ("remove_ai_pack", |a| a.remove_ai_pack()),
            ("download_live_512_pack", |a| a.download_live_512_pack()),
            ("download_mem4_live_pack", |a| a.download_mem4_live_pack()),
            ("set_live_ai_variant", |a| a.set_live_ai_variant(Some(ModelVariant::Sam21Tiny512Mem2Fp32))),
            ("rebenchmark_live_ai", |a| a.rebenchmark_live_ai()),
        ];
        for streaming in [Capture::Running, Capture::Paused, Capture::Starting] {
            for (name, entry) in entries {
                for previewing in [true, false] {
                    if previewing && streaming != Capture::Running {
                        continue;
                    }
                    let mut app = app();
                    app.previewing = previewing;
                    app.capture = if previewing { Capture::Idle } else { streaming };
                    let epoch = app.ai_engine.live_epoch_for_tests();
                    entry(&mut app);
                    assert!(app.status.contains("Stop the live preview or scan"), "{name} ({streaming:?}, preview {previewing}): {}", app.status);
                    assert!(app.busy.is_none() && !app.engine_replacement_pending, "{name} started a job during a stream");
                    assert_eq!(app.ai_engine.live_epoch_for_tests(), epoch, "{name} touched the engine during a stream");
                }
            }
        }
        // While another job runs they all do nothing, and say nothing.
        let mut app = app();
        stub_ai_download(&mut app);
        let status = app.status.clone();
        for (name, entry) in entries {
            entry(&mut app);
            assert_eq!(app.status, status, "{name} while busy");
            assert!(!app.engine_replacement_pending, "{name}");
        }
        wait_for_jobs(&mut app, Duration::from_secs(20));
    }

    #[test]
    fn a_finished_engine_replacement_marks_the_live_engines_out_of_date_and_drops_the_lock_even_when_it_failed() {
        use crate::live_ai::{fake::FakeBackend, LiveAction, LiveAiRunner};
        let fake = FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        let mut app = app();
        app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(fake.clone()));
        app.live_ai.set_lockstep(true);
        app.live_ai.set_enabled(true);
        let mut runner = LiveAiRunner::new(Arc::clone(&app.live_ai));
        let rgb = scancraft_core::RgbImage { width: 8, height: 8, channels: 3, data: vec![0; 8 * 8 * 3] };
        app.live_ai.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        runner.step(1, 66, Some(&rgb));
        runner.step(2, 132, Some(&rgb));
        assert!(runner.latest().is_some_and(|m| m.tracking));
        let resets = fake.script.lock().unwrap().resets;

        // Remove AI models (the real entry point: with the folders pointing nowhere it deletes
        // nothing) resets the lock when it is done; a job that is not an engine job does not.
        let epoch = app.ai_engine.live_epoch_for_tests();
        app.spawn_job("Something else", || JobResult::Failed("x".into()));
        wait_for_jobs(&mut app, Duration::from_secs(20));
        runner.step(3, 198, Some(&rgb));
        assert_eq!(fake.script.lock().unwrap().resets, resets, "an unrelated job leaves the lock");
        assert_eq!(app.ai_engine.live_epoch_for_tests(), epoch);

        app.spawn_engine_job("Removing AI models", || JobResult::Failed("could not remove".into()));
        assert!(app.engine_replacement_pending);
        wait_for_jobs(&mut app, Duration::from_secs(20));
        assert!(!app.engine_replacement_pending);
        assert_eq!(app.ai_engine.live_epoch_for_tests(), epoch + 1);
        runner.step(4, 264, Some(&rgb));
        assert!(runner.latest().is_none(), "a failed replacement has unloaded the engines: the lock is gone");
        assert_eq!(fake.script.lock().unwrap().resets, resets + 1);
    }

    #[test]
    fn a_failed_optional_mem4_download_is_a_note_and_not_the_live_warning() {
        let mut status = ai_not_installed();
        status.ready = true;
        status.optional_models_error = Some("512 px mem4 FP16 could not be downloaded from GitHub (exit 6)".into());
        // The live warning (`live_models_error`) is untouched: mem2 runs.
        assert!(status.live_models_error.is_none());
        let (ok, msg) = download_result_message(&status);
        assert!(ok && msg.starts_with("AI models verified and ready"), "{msg}");
        // The mem4 job's own line is the note, naming the cause, never the live warning text.
        let msg = mem4_result_message(&status);
        assert!(msg.starts_with("Optional mem4 models missing: ") && msg.contains("exit 6"), "{msg}");
        assert!(!msg.contains("live models are missing"), "{msg}");
        status.optional_models_error = None;
        status.mem4_models_ready = true;
        assert!(mem4_result_message(&status).starts_with("Optional 512 px mem4 AI models verified"));
        status.mem4_models_ready = false;
        assert!(mem4_result_message(&status).starts_with("Downloaded archive did not install"));
    }

    #[test]
    fn a_stream_cannot_start_while_an_ai_model_job_replaces_the_engines() {
        for start in [|a: &mut ScanCraftApp| a.start_preview(), |a: &mut ScanCraftApp| a.begin_capture()] {
            let mut app = app();
            let device = Arc::new(tokio::sync::Mutex::new(Box::new(scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "m".into() })) as Box<dyn scancraft_driver::ScannerDevice>));
            let (info, capabilities) = {
                let d = app.rt.block_on(device.lock());
                (d.info().clone(), d.capabilities().clone())
            };
            app.connection = Some(Connection { device, info, capabilities, driver_id: "test".into() });
            app.engine_replacement_pending = true;
            start(&mut app);
            assert!(app.status.contains("Wait for the AI model job"), "{}", app.status);
            assert!(!app.preview_starting && app.capture == Capture::Idle);
            // Without a job the same call goes on.
            app.engine_replacement_pending = false;
            app.status.clear();
            start(&mut app);
            assert!(!app.status.contains("Wait for the AI model job"), "{}", app.status);
        }
    }

    #[test]
    fn a_finished_benchmark_job_asks_for_a_new_warm_up_because_its_own_load_is_stale() {
        let mut app = app();
        let before = app.ai_engine.warm_up_requests_for_tests();
        app.spawn_engine_job("Removing AI models", || JobResult::Failed("x".into()));
        wait_for_jobs(&mut app, Duration::from_secs(20));
        assert_eq!(app.ai_engine.warm_up_requests_for_tests(), before, "a job that loaded nothing needs no warm-up");
        app.engine_replacement_rewarm = true;
        app.spawn_engine_job("Benchmarking live AI models", || JobResult::Failed("x".into()));
        wait_for_jobs(&mut app, Duration::from_secs(20));
        assert_eq!(app.ai_engine.warm_up_requests_for_tests(), before + 1);
        assert!(!app.engine_replacement_rewarm);
    }

    #[test]
    fn the_download_status_line_names_missing_live_models() {
        let mut status = ai_not_installed();
        assert_eq!(download_result_message(&status), (false, "Downloaded files did not complete the AI model checks".to_string()));
        status.ready = true;
        let (ok, msg) = download_result_message(&status);
        assert!(ok && msg.starts_with("AI models verified and ready"), "{msg}");
        status.live_models_error = Some("512 px mem2 FP16 could not be downloaded from GitHub (exit 6)".into());
        let (ok, msg) = download_result_message(&status);
        assert!(ok, "AI itself works on the 1024 px model");
        assert!(msg.contains("512 px live models are missing") && msg.contains("exit 6") && msg.contains("1024 px"), "{msg}");
    }

    #[test]
    fn every_app_bar_element_takes_the_click_where_it_is_drawn() {
        // The removed "AI Ready" pill shared its egui id with the scanner pill: a click on the
        // scanner pill opened the AI dialog, and the spot of the AI pill acted like the scanner.
        // Each element must do its own thing where it is drawn.
        let mut app = app();
        app.stage = Stage::Scan;
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let width = 1440.0;
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(width, 900.0));
        let center = |x: f32| egui::pos2(x, scancraft_ui::kit::APP_BAR_HEIGHT / 2.0);
        let click = |app: &mut ScanCraftApp, at: egui::Pos2| {
            let run = |app: &mut ScanCraftApp, events: Vec<egui::Event>| {
                let input = egui::RawInput { screen_rect: Some(screen), events, ..Default::default() };
                let _ = crate::test_frame::run_ui(&ctx, input, |ui| crate::ui_shell::app_bar(app, ui));
            };
            run(app, vec![]);
            run(app, vec![egui::Event::PointerMoved(at), egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() }]);
            run(app, vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: Default::default() }]);
        };
        // New Project, the fourth icon from the left.
        click(&mut app, center(240.0));
        assert_eq!(app.tabs.len(), 2, "New Project added a tab");
        // The scanner pill, its right edge 10 pt from the window's.
        click(&mut app, center(width - 20.0));
        assert_eq!(app.stage, Stage::Connect, "the scanner pill opens Connect");
        assert!(!app.ai_pack_modal, "and not the AI models dialog");
        // Where the removed AI pill was drawn (its right edge 225 pt from the window's): nothing.
        app.stage = Stage::Scan;
        click(&mut app, center(width - 225.0));
        assert_eq!(app.stage, Stage::Scan, "nothing there acts like the scanner pill");
        assert!(!app.ai_pack_modal, "and nothing opens the AI models dialog");
    }

    #[test]
    fn the_clean_ribbon_offers_the_ai_models_and_the_button_opens_the_install_card() {
        // Without the models the AI Segment button was disabled, so the feature was not
        // findable. It is always offered now; clicked without the models it opens its card,
        // which says why and offers Install AI Models….
        let mut app = app();
        app.stage = Stage::Clean;
        app.ai_status = ai_not_installed();
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        ctx.enable_accesskit();
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1280.0, 400.0));
        let card = egui::Rect::from_min_size(egui::pos2(0.0, 40.0), egui::vec2(1240.0, 200.0));
        let run = |app: &mut ScanCraftApp, events: Vec<egui::Event>| {
            let input = egui::RawInput { screen_rect: Some(screen), events, ..Default::default() };
            crate::test_frame::run_ui(&ctx, input, |ui| crate::ui_shell::ribbon(app, ui, card))
        };
        let out = run(&mut app, vec![]);
        let update = out.platform_output.accesskit_update.expect("AccessKit is on");
        let labels: Vec<String> = update.nodes.iter().filter_map(|(_, n)| n.label().map(str::to_string)).collect();
        let bounds = update
            .nodes
            .iter()
            .find(|(_, n)| n.label() == Some("AI Segment"))
            .and_then(|(_, n)| n.bounds())
            .unwrap_or_else(|| panic!("no enabled AI Segment button: {labels:?}"));
        let at = egui::pos2(((bounds.x0 + bounds.x1) / 2.0) as f32, ((bounds.y0 + bounds.y1) / 2.0) as f32);
        run(&mut app, vec![egui::Event::PointerMoved(at), egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() }]);
        run(&mut app, vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: Default::default() }]);
        assert_eq!(app.tool, Some(Tool::AiSegment), "AI Segment opens its card when the models are missing");
        assert!(!app.ai_pack_modal, "the card offers the install; the dialog opens from there");
    }

    #[test]
    fn the_ai_segment_card_says_what_the_models_are_for_and_offers_installing_them() {
        let mut app = app();
        app.ai_status = ai_not_installed();
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        ctx.enable_accesskit();
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(340.0, 2000.0));
        let run = |app: &mut ScanCraftApp, events: Vec<egui::Event>| {
            let input = egui::RawInput { screen_rect: Some(screen), events, ..Default::default() };
            crate::test_frame::run_ui(&ctx, input, |ui| {
                ui.set_width(300.0);
                scancraft_ui::kit::scope(ui, |ui| crate::ui_ai::ai_segment_form(app, ui));
            })
        };
        let out = run(&mut app, vec![]);
        let mut texts = Vec::new();
        for clipped in &out.shapes {
            collect_shape_text(&clipped.shape, &mut texts);
        }
        let text = texts.join(" | ");
        assert!(text.contains("Install AI Models…"), "the card offers the install: {text}");
        assert!(text.contains("pick the object to keep with one click"), "and says what the models are for: {text}");
        assert!(text.contains("about 600 MB"), "and what it costs to download: {text}");
        let update = out.platform_output.accesskit_update.expect("AccessKit is on");
        let bounds = update
            .nodes
            .iter()
            .find(|(_, n)| n.label() == Some("Install AI Models…"))
            .and_then(|(_, n)| n.bounds())
            .unwrap_or_else(|| panic!("no Install AI Models… button: {:?}", update.nodes.iter().filter_map(|(_, n)| n.label()).collect::<Vec<_>>()));
        let at = egui::pos2(((bounds.x0 + bounds.x1) / 2.0) as f32, ((bounds.y0 + bounds.y1) / 2.0) as f32);
        run(&mut app, vec![egui::Event::PointerMoved(at), egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() }]);
        run(&mut app, vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: Default::default() }]);
        assert!(app.ai_pack_modal, "Install AI Models… opens the consent dialog");
    }

    #[test]
    fn the_scan_stages_live_ai_mask_offers_installing_the_models() {
        // The experimental live AI mask on the Scan stage shows the same offer as the Clean tool.
        // Its section is open from the start (a closed one cost the user a second click).
        let mut app = app();
        app.ai_status = ai_not_installed();
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let text = live_ai_texts(&mut app, &ctx);
        assert!(text.contains("Install AI Models…"), "the section offers the install without a click: {text}");
        assert!(text.contains("pick the object to keep with one click"), "and says what the models are for: {text}");
    }

    fn live_ai_texts(app: &mut ScanCraftApp, ctx: &egui::Context) -> String {
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(340.0, 900.0));
        let input = egui::RawInput { screen_rect: Some(screen), ..Default::default() };
        let out = crate::test_frame::run_ui(&ctx, input, |ui| {
            ui.set_width(300.0);
            scancraft_ui::kit::scope(ui, |ui| crate::ui_ai::scan_live_ai_controls(app, ui));
        });
        let mut texts = Vec::new();
        for clipped in &out.shapes {
            collect_shape_text(&clipped.shape, &mut texts);
        }
        texts.join(" | ")
    }

    #[test]
    fn the_live_ai_mask_card_is_open_with_the_models_installed_and_offers_reset_and_the_gestures() {
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion::default());
        app.stage = Stage::Scan;
        app.ai_status = ai_ready();
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        // Installed: the section is open without a click and the toggle is there, off.
        let text = live_ai_texts(&mut app, &ctx);
        assert!(text.contains("Capture only the locked object"), "the toggle is visible: {text}");
        assert!(!text.contains("Reset Mask"), "nothing to reset while it is off: {text}");
        assert_eq!(app.inset_view, InsetView::Ir);
        app.settings.live_ai_segment = true;
        app.sync_live_ai_setting();
        assert_eq!(app.inset_view, InsetView::Color, "enabling live AI switches the inset to Colour");
        // The user can still switch back while Live AI stays on.
        app.inset_view = InsetView::Ir;
        app.sync_live_ai_setting();
        assert_eq!(app.inset_view, InsetView::Ir);
        // On, before a stream runs: what to do first.
        let text = live_ai_texts(&mut app, &ctx);
        assert!(text.contains("Reset Mask"), "{text}");
        assert!(text.contains("Shift or right click = background"), "the gestures are explained: {text}");
        assert!(text.contains("Start Live Preview, then click the object"), "{text}");
        // Previewing with nothing locked: the card, the pill and the camera view say the same.
        app.previewing = true;
        app.live_ai.publish_for_test(crate::live_ai::LivePhase::NeedsClick);
        let text = live_ai_texts(&mut app, &ctx);
        assert!(text.contains("Click the object in the colour view to start"), "{text}");
        assert_eq!(app.live_ai_message().as_deref(), Some("Click the object in the colour view to start"));
        app.live_ai.publish_for_test(crate::live_ai::LivePhase::Lost);
        assert_eq!(app.live_ai_message().as_deref(), Some("Mask lost · click the object again"));
        app.live_ai.publish_for_test(crate::live_ai::LivePhase::Tracking);
        assert_eq!(app.live_ai_message(), None);
        assert!(live_ai_texts(&mut app, &ctx).contains("Locked · capturing the object only"));
        // Off: no message, whatever the last phase was.
        app.settings.live_ai_segment = false;
        app.sync_live_ai_setting();
        assert_eq!(app.live_ai_message(), None);
        // Reset mask goes to the worker as a reset, and the camera view drops the old mask.
        app.settings.live_ai_segment = true;
        app.sync_live_ai_setting();
        app.reset_live_ai_mask();
        assert!(app.ai_mask_texture.is_none() && app.live_ai_status.is_none());
    }

    #[test]
    fn a_simulator_capture_with_the_ai_mask_on_records_nothing_until_the_object_is_clicked() {
        // The whole path: app, simulated scanner with a colour camera, scan worker and its AI
        // helper (scripted), tracker, pass. Before the click the capture runs and every frame is
        // held; the pass stays empty and the capture record counts the held frames.
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() });
        let fake = crate::live_ai::fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(fake));
        app.settings.live_ai_segment = true;
        app.sync_live_ai_setting();
        app.scan_config.color_texture = true;
        app.start_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running);
        let id = app.active_pass.unwrap();
        let held = |a: &ScanCraftApp| capture_of(a, id).lock().unwrap().record.total_frames().ai_held;
        pump(&mut app, Duration::from_secs(120), "frames to be held", &|a| held(a) >= 5);
        assert_eq!(logged(&app, id), 0, "a frame was tracked before the first click");
        assert_eq!(app.passes.iter().find(|p| p.id == id).unwrap().layer.cloud.len(), 0, "points were recorded before the first click");
        assert_eq!(app.live_ai_message().as_deref(), Some("Click the object in the colour view to start"));
        // The click in the colour view: from here on frames are tracked and fused.
        app.trigger_live_ai(crate::live_ai::LiveAction::Include { nx: 0.5, ny: 0.5 });
        pump(&mut app, Duration::from_secs(120), "frames to be tracked", &|a| logged(a, id) >= 4);
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
        settle_capture(&mut app, id);
        let counts = capture_of(&app, id).lock().unwrap().record.total_frames();
        assert!(counts.ai_held >= 5 && counts.processed >= 4, "{counts:?}");
        assert!(app.passes.iter().find(|p| p.id == id).unwrap().layer.cloud.len() > 0, "the locked object is recorded");
    }

    /// The real download start without the network: it takes the job slot exactly as
    /// `download_ai_pack` does, so the plumbing around it is what the test checks.
    fn stub_ai_download(app: &mut ScanCraftApp) {
        app.spawn_job(crate::ai_pack::DOWNLOAD_JOB_LABEL, || JobResult::Failed("test download".into()));
    }

    /// Draws the live AI card and clicks the widget with this accessibility label.
    fn click_live_ai_label(app: &mut ScanCraftApp, label: &str) {
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        ctx.enable_accesskit();
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(340.0, 900.0));
        let run = |app: &mut ScanCraftApp, events: Vec<egui::Event>| {
            let input = egui::RawInput { screen_rect: Some(screen), events, ..Default::default() };
            crate::test_frame::run_ui(&ctx, input, |ui| {
                ui.set_width(300.0);
                scancraft_ui::kit::scope(ui, |ui| crate::ui_ai::scan_live_ai_controls(app, ui));
            })
        };
        let out = run(app, vec![]);
        let update = out.platform_output.accesskit_update.expect("AccessKit is on");
        let bounds = update
            .nodes
            .iter()
            .find(|(_, n)| n.label() == Some(label))
            .and_then(|(_, n)| n.bounds())
            .unwrap_or_else(|| panic!("no {label:?}: {:?}", update.nodes.iter().filter_map(|(_, n)| n.label()).collect::<Vec<_>>()));
        let at = egui::pos2(((bounds.x0 + bounds.x1) / 2.0) as f32, ((bounds.y0 + bounds.y1) / 2.0) as f32);
        let button = |pressed: bool| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        run(app, vec![egui::Event::PointerMoved(at), button(true)]);
        run(app, vec![button(false)]);
        run(app, vec![]);
    }

    #[test]
    fn a_live_ai_mask_left_on_can_always_be_turned_off() {
        // The mask holds every frame while it cannot run, so a card that hides its switch
        // (models removed, no colour scanner) would trap the user with empty passes.
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        // Models removed while the mask is on.
        let mut app = app();
        app.stage = Stage::Scan;
        app.settings.live_ai_segment = true;
        app.sync_live_ai_setting();
        app.ai_status = ai_not_installed();
        let text = live_ai_texts(&mut app, &ctx);
        assert!(text.contains("nothing is captured until the models are installed"), "{text}");
        click_live_ai_label(&mut app, "Turn Off Live AI Mask");
        assert!(!app.settings.live_ai_segment && !app.live_ai.is_enabled(), "the button did not turn the mask off");
        assert!(!live_ai_texts(&mut app, &ctx).contains("Turn Off Live AI Mask"));
        // Models there, no colour scanner connected: the checkbox stays usable while it is on.
        app.ai_status = ai_ready();
        app.settings.live_ai_segment = true;
        app.sync_live_ai_setting();
        assert!(app.connection.is_none());
        let text = live_ai_texts(&mut app, &ctx);
        assert!(text.contains("nothing is captured. Untick the box"), "{text}");
        click_live_ai_label(&mut app, "Capture only the locked object");
        assert!(!app.settings.live_ai_segment && !app.live_ai.is_enabled(), "the checkbox could not be switched off");
        // Off and no colour scanner: the box is disabled again, with its reason.
        let text = live_ai_texts(&mut app, &ctx);
        assert!(!text.contains("Untick the box"), "{text}");
    }

    fn ai_ready() -> crate::ai_pack::AiPackStatus {
        let mut status = ai_not_installed();
        status.ready = true;
        status.models_ready = true;
        status.runtime_ready = true;
        status
    }

    #[test]
    fn the_installers_first_start_request_starts_the_ai_download_and_is_taken_once() {
        let mut app = app();
        app.ai_status = ai_not_installed();
        let root = std::env::temp_dir().join(format!("scancraft-ai-start-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();
        let dirs = vec![root.clone()];
        let marker = root.join(crate::ai_pack::STARTUP_DOWNLOAD_MARKER);
        assert!(!app.start_installer_ai_download_with(&dirs, stub_ai_download), "no request, no download");
        assert!(app.busy.is_none());
        assert!(!app.ai_pack_modal);
        std::fs::write(&marker, b"").unwrap();
        assert!(app.start_installer_ai_download_with(&dirs, stub_ai_download), "the installer's request starts the download");
        assert_eq!(app.busy.as_deref(), Some(crate::ai_pack::DOWNLOAD_JOB_LABEL));
        assert!(app.ai_startup_download, "the dialog says where the download came from");
        assert!(app.ai_pack_modal, "the dialog shows the licence notices and the progress");
        assert!(!marker.exists(), "the request is answered once");
        app.busy = None;
        app.ai_pack_modal = false;
        assert!(!app.start_installer_ai_download_with(&dirs, stub_ai_download), "a second start starts nothing");
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn an_installer_ai_request_that_cannot_start_is_kept_for_the_next_start() {
        let mut app = app();
        app.ai_status = ai_not_installed();
        let root = std::env::temp_dir().join(format!("scancraft-ai-keep-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();
        let dirs = vec![root.clone()];
        let marker = root.join(crate::ai_pack::STARTUP_DOWNLOAD_MARKER);
        std::fs::write(&marker, b"").unwrap();

        app.busy = Some("Working".to_string());
        assert!(!app.start_installer_ai_download_with(&dirs, stub_ai_download), "busy: not now");
        assert!(marker.exists(), "a busy app keeps the request for the next start");

        app.busy = None;
        app.capture = Capture::Running;
        assert!(!app.start_installer_ai_download_with(&dirs, stub_ai_download), "capturing: not now");
        assert!(marker.exists(), "a running capture keeps the request");

        app.capture = Capture::Idle;
        app.recovery = Some(Vec::new());
        assert!(!app.start_installer_ai_download_with(&dirs, stub_ai_download), "the recovery question comes first");
        assert!(marker.exists(), "the crash-recovery question keeps the request");

        app.recovery = None;
        assert!(app.start_installer_ai_download_with(&dirs, stub_ai_download), "once free, it starts");
        assert!(app.ai_startup_download);
        assert!(!marker.exists(), "and answers the request");
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn an_installer_ai_request_with_the_models_installed_is_answered_without_a_download() {
        // An upgrade, or a second user of an all-users install: nothing to download, and no
        // dialog either. The marker goes away so it is not asked again.
        let mut app = app();
        app.ai_status = ai_ready();
        let root = std::env::temp_dir().join(format!("scancraft-ai-ready-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();
        let dirs = vec![root.clone()];
        let marker = root.join(crate::ai_pack::STARTUP_DOWNLOAD_MARKER);
        std::fs::write(&marker, b"").unwrap();
        assert!(!app.start_installer_ai_download_with(&dirs, stub_ai_download));
        assert!(app.busy.is_none(), "no download when the models are installed already");
        assert!(!app.ai_pack_modal, "and no dialog");
        assert!(!marker.exists(), "the request is answered");
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn an_object_set_on_a_whole_pass_survives_save_and_reopen() {
        // Accepting the automatic choice when it keeps every point only records the choice (no
        // cleaned surface). Saving used to write the flag as false because it was tied to a
        // cleaned surface, so an opened project offered the automatic isolation again for a pass
        // whose object had been accepted. (The user's reported plain reopen "not sure" is a
        // different case and did not reproduce; see the test below.)
        let dir = temp_dir("object-set-whole");
        let mut app = app();
        let block: Vec<Point3D> = table_and_block().into_iter().filter(|p| { let [x, y, _] = p.position; x.abs() <= 20.0 && y.abs() <= 20.0 }).collect();
        add_fixed_pass(&mut app, 1, block, Transform::default());
        app.mark_object_set(&[1]);
        assert!(app.passes[0].meta.object_set && app.passes[0].edit.is_none(), "set for the whole pass, nothing cleaned");
        let folder = dir.join("Whole");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        release(&mut app);
        let mut reopened = self::app();
        reopened.open_project(folder);
        wait_for_jobs(&mut reopened, Duration::from_secs(60));
        assert!(reopened.passes[0].meta.object_set, "the object set for the whole pass must still be set after opening: {}", reopened.status);
        reopened.stage = Stage::Clean;
        assert!(reopened.wait_for_proposal(Duration::from_secs(60)));
        assert!(reopened.auto_isolation_pill().is_none(), "no automatic choice is offered for a pass whose object the user set: {:?}", reopened.auto_isolation_pill());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_reopened_scanned_pass_shows_the_same_automatic_object_choice() {
        // Item 1 of the UI cleanup list: a project just scanned and opened again lands on Clean
        // with the pass tinted red "not sure". On the simulator the saved labels are reused (the
        // same points, the same key) and the choice is sure. (Item 1's own fix was for a
        // different case: an object accepted for a whole pass, which has no cleaned surface and
        // was saved as not set - see `an_object_set_on_a_whole_pass_survives_save_and_reopen`.)
        let dir = temp_dir("ui4-reopen-clean");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() });
        capture_pass(&mut app, ScanConfig { color_texture: false, ..Default::default() }, 20);
        app.stage = Stage::Clean;
        assert!(app.wait_for_proposal(Duration::from_secs(120)));
        let before = app.auto_isolation_pill();
        assert!(before.is_some(), "an automatic choice is previewed");
        let was_unsure = crate::isolation::cached(&app.passes[0].mask).is_some_and(|m| m.unsure.is_some());
        let labels = |a: &ScanCraftApp| crate::isolation::cached(&a.passes[0].mask).map(|m| m.object.clone());
        let before_labels = labels(&app);
        let folder = dir.join("Reopened");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(120));
        release(&mut app);
        let mut reopened = self::app();
        reopened.prefs.work_root = Some(dir.join("work"));
        reopened.open_project(folder);
        wait_for_jobs(&mut reopened, Duration::from_secs(120));
        assert_eq!(reopened.stage, Stage::Clean, "a project with passes only lands on Clean");
        assert!(reopened.wait_for_proposal(Duration::from_secs(120)));
        assert_eq!(reopened.auto_isolation_pill(), before, "the choice shown is the one that was saved");
        assert_eq!(crate::isolation::cached(&reopened.passes[0].mask).is_some_and(|m| m.unsure.is_some()), was_unsure);
        assert_eq!(labels(&reopened), before_labels, "the saved object labels come back, point for point");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The same plain reopen on the real scan the user saw "not sure" for (S2 of the published
    /// set `revo-shell-v1`): importing it, saving and opening again must show the same automatic
    /// choice, the same unsure flag and the same labels. Needs the test set:
    ///
    /// ```text
    /// tools/testdata/fetch.sh revo-shell-v1
    /// SCANCRAFT_ALIGN_DATA=<list> cargo test -p scancraft --release a_reopened_real_scan -- --ignored --nocapture
    /// ```
    #[test]
    #[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA)"]
    fn a_reopened_real_scan_shows_the_same_automatic_object_choice() {
        let Some(data) = std::env::var_os("SCANCRAFT_ALIGN_DATA") else {
            eprintln!("SCANCRAFT_ALIGN_DATA is not set; skipping");
            return;
        };
        let scans = revo_scans(std::path::Path::new(&data));
        let s2 = scans[1].clone();
        let dir = temp_dir("ui4-reopen-real");
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        app.import_scan(s2);
        wait_for_jobs(&mut app, Duration::from_secs(300));
        assert_eq!(app.passes.len(), 1, "{}", app.status);
        app.stage = Stage::Clean;
        assert!(app.wait_for_proposal(Duration::from_secs(300)));
        let before = app.auto_isolation_pill();
        let before_unsure = crate::isolation::cached(&app.passes[0].mask).and_then(|m| m.unsure.clone());
        let labels = |a: &ScanCraftApp| crate::isolation::cached(&a.passes[0].mask).map(|m| m.object.clone());
        let before_labels = labels(&app);
        eprintln!("before saving: {before:?}, unsure {before_unsure:?}");
        let folder = dir.join("Reopened");
        app.save_project(folder.clone());
        wait_for_jobs(&mut app, Duration::from_secs(300));
        release(&mut app);
        let mut reopened = self::app();
        reopened.prefs.work_root = Some(dir.join("work"));
        reopened.open_project(folder);
        wait_for_jobs(&mut reopened, Duration::from_secs(300));
        assert_eq!(reopened.stage, Stage::Clean, "a project with passes only lands on Clean");
        assert!(reopened.wait_for_proposal(Duration::from_secs(300)));
        let after = reopened.auto_isolation_pill();
        let after_unsure = crate::isolation::cached(&reopened.passes[0].mask).and_then(|m| m.unsure.clone());
        eprintln!("after opening: {after:?}, unsure {after_unsure:?}");
        assert_eq!(after, before, "the choice shown is the one that was saved");
        assert_eq!(after_unsure, before_unsure, "the unsure flag is the one that was saved");
        assert_eq!(labels(&reopened), before_labels, "the saved object labels come back, point for point");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_connect_message_says_why_the_laser_modes_are_off_over_usb() {
        use scancraft_driver::{DeviceTransport, MockDevice, ScannerDevice};
        let usb = DeviceTransport::Usb { vid: 0x2207, pid: 0x110c, serial: None, control_interface: 0, stream_endpoint: 0 };
        let dev = MockDevice::new(usb.clone());
        let mut info = dev.info().clone();
        info.active_transport = usb;
        let mut caps = dev.capabilities().clone();
        // Laser modes on: the plain message.
        let plain = connect_message(&info, &caps);
        assert!(!plain.contains(LASER_OFF_OVER_USB), "{plain}");
        // Without the HID command route the driver marks them NotImplemented: the reason is said.
        let why = "no HID".to_string();
        for light in [scancraft_driver::LightSource::CrossLines, scancraft_driver::LightSource::SingleLine] {
            if let Some(entry) = caps.modes.light_sources.iter_mut().find(|(l, _)| *l == light) {
                entry.1 = scancraft_driver::Availability::NotImplemented(why.clone());
            } else {
                caps.modes.light_sources.push((light, scancraft_driver::Availability::NotImplemented(why.clone())));
            }
        }
        let msg = connect_message(&info, &caps);
        assert!(msg.contains(LASER_OFF_OVER_USB) && msg.contains("no HID"), "{msg}");
        // Over Wi-Fi the same table is no USB matter.
        info.active_transport = DeviceTransport::WiFi { ip: "10.0.0.2".into(), control_port: 80, data_port: 1, imu_port: 2 };
        assert!(!connect_message(&info, &caps).contains(LASER_OFF_OVER_USB));
    }

    // ------------------------------------------------------------ Scan Setup (steps 0 and 1)

    fn pop4_app() -> ScanCraftApp {
        let mut app = app();
        let device = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
            .with_motion(scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() })
            .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes());
        simulator_device(&mut app, device);
        app.marker_maps = marker_map_ops::MarkerMaps::open(temp_dir("setup-maps"));
        app
    }

    fn fixed_fields(c: &ScanConfig) -> (scancraft_driver::LightSource, scancraft_driver::TrackingMode, scancraft_driver::ObjectType, bool, scancraft_driver::types::TurntableMode, scancraft_driver::AccuracyPreset) {
        (c.light, c.tracking, c.object, c.color_texture, c.turntable_mode, c.accuracy)
    }

    #[test]
    fn a_continued_config_takes_the_pass_fixed_fields_and_the_card_adjustable_ones() {
        use scancraft_driver::{LightSource, ObjectType, TrackingMode};
        let pass = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker, object: ObjectType::Reflective, color_texture: false, ..ScanConfig::default() };
        let card = ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, object: ObjectType::General, color_texture: true, depth_exposure_us: 1234, ..ScanConfig::default() };
        let c = continued_config(&pass, &card);
        assert_eq!(fixed_fields(&c), fixed_fields(&pass));
        assert_eq!(c.depth_exposure_us, 1234, "an adjustable field follows the card");
    }

    #[test]
    fn continuing_a_pass_after_the_card_changed_runs_on_the_passs_own_settings() {
        use scancraft_driver::{LightSource, ObjectType, TrackingMode};
        let mut app = pop4_app();
        app.scan_config.color_texture = false;
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 4);
        let pass_cfg = app.passes.iter().find(|p| p.id == id).unwrap().meta.scan_config.clone();
        // The card moves on to another mode (as a user does while looking at the dialog).
        app.choose_mode(crate::scan_modes::Field::Light, Choice { light: LightSource::VcselRapid, tracking: TrackingMode::Feature, object: ObjectType::General });
        assert_ne!(app.scan_config.light, pass_cfg.light, "the card changed");
        assert!(app.setup_differs_from_pass(id).is_some(), "the strip says so");
        continue_pass(&mut app, id, 3);
        let capture = capture_of(&app, id);
        let log = capture.lock().unwrap();
        let last = log.record.captures.last().unwrap();
        assert!(last.continued);
        let json = |k: &str| last.scan_config.get(k).cloned().unwrap_or(serde_json::Value::Null);
        assert_eq!(json("light"), serde_json::to_value(pass_cfg.light).unwrap());
        assert_eq!(json("tracking"), serde_json::to_value(pass_cfg.tracking).unwrap());
        assert_eq!(json("object"), serde_json::to_value(pass_cfg.object).unwrap());
        assert!(mixed_segments(&log.record.captures).is_none(), "one kind of setting in the record");
    }

    #[test]
    fn a_continue_is_refused_with_a_reason_when_the_scanner_or_the_mode_cannot_take_it() {
        use scancraft_driver::{LightSource, TrackingMode};
        let mut app = pop4_app();
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 3);
        assert_eq!(app.continue_refusal(id), None);
        // Another scanner of the same kind (other serial) is not the scanner of the pass.
        app.passes.iter_mut().find(|p| p.id == id).unwrap().meta.device.as_mut().unwrap().serial_number = "OTHER-SERIAL".into();
        app.connection.as_mut().unwrap().info.serial_number = "THIS-SERIAL".into();
        let why = app.continue_refusal(id).expect("another scanner");
        assert!(why.contains("another scanner"), "{why}");
        app.continue_scan(id);
        assert!(app.status.starts_with("Cannot continue"), "{}", app.status);
        assert_eq!(app.capture, Capture::Idle);
        // A reopened project keeps an anonymous hash instead of the serial: the model decides.
        let hashed = crate::capture::sanitized_device(&app.connection.as_ref().unwrap().info).serial_number;
        app.passes.iter_mut().find(|p| p.id == id).unwrap().meta.device.as_mut().unwrap().serial_number = hashed;
        assert_eq!(app.continue_refusal(id), None);
        // Its own mode must be startable now.
        app.passes.iter_mut().find(|p| p.id == id).unwrap().meta.device.as_mut().unwrap().serial_number = "THIS-SERIAL".into();
        app.passes.iter_mut().find(|p| p.id == id).unwrap().meta.scan_config.light = LightSource::HybridHd;
        app.connection.as_mut().unwrap().capabilities.modes.light_sources.iter_mut().for_each(|(l, a)| {
            if *l == LightSource::HybridHd {
                *a = scancraft_driver::Availability::NotImplemented("Hybrid is off on this link".into());
            }
        });
        let why = app.continue_refusal(id).expect("mode not startable");
        assert!(why.contains("Hybrid is off on this link"), "{why}");
        app.passes.iter_mut().find(|p| p.id == id).unwrap().meta.scan_config.light = LightSource::FullFieldHd;
        app.passes.iter_mut().find(|p| p.id == id).unwrap().meta.scan_config.tracking = TrackingMode::Feature;
        // No scanner at all.
        app.disconnect();
        assert_eq!(app.continue_refusal(id).as_deref(), Some("Connect a scanner first"));
    }

    /// Integration review 2026-12-10: a continue runs on the pass's own settings
    /// (`continued_config`), so whether it can find its place is judged on those, not the card's,
    /// and the Continue / Start buttons grey out with the reason instead of a toast after the click.
    #[test]
    fn locating_is_judged_on_the_settings_the_capture_runs_with() {
        use scancraft_driver::{LightSource, TrackingMode};
        let mut app = pop4_app();
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 3);
        let grid = |n: usize| (0..n).map(|i| project::PassMarker::tracked([20.0 * i as f32, 0.0, 0.0], false)).collect::<Vec<_>>();
        let set_pass = |app: &mut ScanCraftApp, light, tracking, markers: usize| {
            let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
            p.meta.scan_config.light = light;
            p.meta.scan_config.tracking = tracking;
            p.markers = grid(markers);
        };
        // A laser pass placed by markers with too few of them, while the card shows Full-field.
        set_pass(&mut app, LightSource::CrossLines, TrackingMode::Marker, 2);
        app.scan_config.light = LightSource::FullFieldHd;
        app.scan_config.tracking = TrackingMode::Feature;
        let why = app.locate_blocked(Some(id)).expect("the pass's laser Marker mode needs markers");
        assert!(why.contains("has 2 markers"), "{why}");
        let why = app.continue_refusal(id).expect("the button greys out");
        assert!(why.contains("has 2 markers"), "{why}");
        app.continue_scan(id);
        assert!(app.status.starts_with("Cannot continue") && app.status.contains("has 2 markers"), "{}", app.status);
        assert_eq!(app.capture, Capture::Idle);
        assert_eq!(app.continue_pass, None);
        // The reverse: a surface pass without markers, the card on laser + Marker.
        set_pass(&mut app, LightSource::FullFieldHd, TrackingMode::Feature, 0);
        app.scan_config.light = LightSource::CrossLines;
        app.scan_config.tracking = TrackingMode::Marker;
        assert_eq!(app.locate_blocked(Some(id)), None, "Feature tracking locates on the surface");
        assert_eq!(app.continue_refusal(id), None);
        // A new pass with the card's laser Marker mode and no markers on the placed pass is a
        // fresh scan: it locates nothing, so Start does not grey out.
        assert!(app.passes.iter().find(|p| p.id == id).unwrap().meta.alignment.is_placed());
        assert_eq!(app.start_blocked(), None);
        assert_eq!(app.start_blocked_for_new_pass(id), None, "judged on the pass's own settings");
    }

    #[test]
    fn a_pass_captured_with_mixed_settings_is_labelled() {
        let seg = |light: &str, tracking: &str| {
            let mut s = scancraft_io::capture::CaptureSegment::default();
            s.scan_config = serde_json::json!({"light": light, "tracking": tracking, "object": "General", "color_texture": false, "turntable_mode": "HandheldFreeform", "accuracy": "Standard"});
            s
        };
        assert!(mixed_segments(&[seg("FullFieldHd", "Feature"), seg("FullFieldHd", "Feature")]).is_none());
        let lines = mixed_segments(&[seg("FullFieldHd", "Feature"), seg("FullFieldHd", "Feature"), seg("CrossLines", "Marker")]).expect("mixed");
        assert_eq!(lines, vec!["Session 3: CrossLines · Marker · General".to_string()]);
        assert!(mixed_segments(&[]).is_none());
    }

    #[test]
    fn global_marker_says_what_a_start_does_with_markers() {
        use scancraft_driver::TrackingMode;
        let mut app = pop4_app();
        assert_eq!(app.global_marker_plan(), None, "only for Global Marker");
        app.choose_mode(crate::scan_modes::Field::Tracking, Choice { tracking: TrackingMode::GlobalMarker, ..app.mode_choice() });
        assert_eq!(app.global_marker_plan().as_deref(), Some("No map chosen: builds one while capturing"));
        let usable = scancraft_markers::StoredMarkerMap::from_markers("Desk", scancraft_markers::MapOrigin::Imported { file: "x".into() }, (0..8).map(|i| (Vec3::new(i as f32 * 20.0, (i % 3) as f32 * 15.0, 0.0), 4.0)));
        assert!(usable.usable());
        let id = usable.id.clone();
        app.marker_maps.maps.push(Arc::new(usable));
        app.choose_marker_map(Some(id));
        assert_eq!(app.global_marker_plan().as_deref(), Some("Tracks against map Desk"));
        let few = scancraft_markers::StoredMarkerMap::from_markers("Tiny", scancraft_markers::MapOrigin::Imported { file: "y".into() }, (0..2).map(|i| (Vec3::new(i as f32 * 20.0, 0.0, 0.0), 4.0)));
        let id = few.id.clone();
        app.marker_maps.maps.push(Arc::new(few));
        app.choose_marker_map(Some(id));
        assert!(app.global_marker_plan().unwrap().contains("too few markers: builds one while capturing"));
    }

    #[test]
    fn a_marker_map_capture_leaves_the_strip_a_map_and_adds_no_pass() {
        use scancraft_driver::TrackingMode;
        let mut app = pop4_app();
        app.choose_mode(crate::scan_modes::Field::Tracking, Choice { tracking: TrackingMode::GlobalMarker, ..app.mode_choice() });
        app.scan_config.color_texture = false;
        let passes = app.passes.len();
        app.capture_marker_map();
        pump(&mut app, Duration::from_secs(60), "the map capture to start", &|a| a.capture == Capture::Running);
        std::thread::sleep(Duration::from_millis(600));
        app.stop_scan();
        pump(&mut app, Duration::from_secs(60), "the map capture to stop", &|a| a.capture == Capture::Idle);
        assert_eq!(app.passes.len(), passes, "a map capture adds no pass");
        let last = app.last_capture.clone().expect("the strip has something to show");
        assert_eq!(last.pass, None);
        assert!(last.map.is_some(), "{}", app.status);
    }

    #[test]
    fn the_pass_strip_does_not_follow_a_tab_switch_or_a_cleared_session() {
        let mut app = pop4_app();
        let id = capture_pass(&mut app, ScanConfig { color_texture: false, ..ScanConfig::default() }, 3);
        app.last_capture = Some(LastCapture { pass: Some(id), map: None });
        assert!(app.strip_pass().is_some());
        // Another project with a pass of the same id must not show the strip of the first one.
        app.new_tab();
        assert_eq!(app.tabs.len(), 2, "{}", app.status);
        assert!(app.last_capture.is_none() && app.strip_pass().is_none(), "the strip belongs to the project it was captured in");
        app.switch_tab(0);
        assert!(app.last_capture.is_none());
        // Clear Session drops it too.
        app.last_capture = Some(LastCapture { pass: Some(id), map: None });
        app.clear_session();
        assert!(app.last_capture.is_none());
    }

    #[test]
    fn a_pass_summary_names_colour_only_where_it_was_recorded() {
        use scancraft_driver::{LightSource, TrackingMode};
        let mut app = app();
        let device = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
            .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes())
            .with_color_off(LightSource::CrossLines, TrackingMode::Marker, "Cross Lines + Marker over USB sends no colour");
        simulator_device(&mut app, device);
        let lines = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker, color_texture: true, ..ScanConfig::default() };
        assert!(!app.pass_has_colour(&lines), "the link sent no colour for this mode");
        assert!(app.pass_has_colour(&ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, color_texture: true, ..ScanConfig::default() }));
        assert!(!app.pass_has_colour(&ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, color_texture: false, ..ScanConfig::default() }));
        assert!(app.pass_has_colour(&ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Color, color_texture: false, ..ScanConfig::default() }), "Color tracking records colour");
    }

    #[test]
    fn a_notice_offers_reset_only_where_reset_changes_something() {
        use scancraft_driver::LightSource;
        let mut app = pop4_app();
        // A user exposure with a mode that has no preset: nothing to go back to, no notice.
        app.scan_config.camera_override = true;
        app.choose_mode(crate::scan_modes::Field::Light, Choice { light: LightSource::CrossLines, ..app.mode_choice() });
        assert!(app.setup_notice.as_ref().map_or(true, |n| !n.reset), "{:?}", app.setup_notice);
        // The depth window follows the mode's distance; there is no earlier value to reset to.
        app.settings.min_mm = 1.0;
        app.settings.max_mm = 5000.0;
        app.set_mode_choice(Choice { light: LightSource::SingleLine, ..app.mode_choice() });
        if let Some(n) = &app.setup_notice {
            assert!(!n.reset, "{n:?}");
        }
    }

    #[test]
    fn the_first_capture_shows_the_setup_and_later_ones_start_at_once() {
        let mut app = app();
        app.start_scan_from_ui();
        assert!(app.status.contains("Connect a scanner first") && !app.setup_open, "no scanner says why: {}", app.status);
        let mut app = pop4_app();
        app.start_scan_from_ui();
        assert!(app.setup_open && app.capture == Capture::Idle, "R15a: the first capture opens the setup");
        app.close_setup();
        app.start_scan_from_ui();
        assert_ne!(app.capture, Capture::Idle, "the second Start starts");
    }

    #[test]
    fn a_scan_mode_change_keeps_a_user_exposure_and_reset_applies_the_preset() {
        use scancraft_driver::ObjectType;
        let mut app = pop4_app();
        let preset = app.scan_config.depth_exposure_us;
        app.scan_config.depth_exposure_us = 4321;
        app.scan_config.camera_override = true;
        app.choose_mode(crate::scan_modes::Field::Object, Choice { object: ObjectType::Dark, ..app.mode_choice() });
        assert_eq!(app.scan_config.depth_exposure_us, 4321, "the user's exposure survives");
        let n = app.setup_notice.clone().expect("a notice");
        assert!(n.text.contains("Exposure kept") && n.reset, "{n:?}");
        // Without an override the preset of the new mode and object applies.
        app.apply_preset();
        app.choose_mode(crate::scan_modes::Field::Object, Choice { object: ObjectType::General, ..app.mode_choice() });
        assert!(!app.scan_config.camera_override);
        let _ = preset;
    }

    #[test]
    fn record_colour_is_fixed_with_a_reason_where_the_link_sends_no_colour() {
        use scancraft_driver::{LightSource, TrackingMode};
        let why = "Cross Lines + Marker over USB sends no colour";
        let mut app = app();
        assert!(app.record_colour().fixed.is_some(), "no scanner");
        let device = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
            .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes())
            .with_color_off(LightSource::CrossLines, TrackingMode::Marker, why);
        simulator_device(&mut app, device);
        app.scan_config.color_texture = true;
        assert!(app.record_colour().fixed.is_none(), "free in Full-field HD");
        app.set_record_colour(false);
        assert!(!app.scan_config.color_texture);
        app.scan_config.light = LightSource::CrossLines;
        app.scan_config.tracking = TrackingMode::Marker;
        app.scan_config.color_texture = true;
        let c = app.record_colour();
        assert_eq!((c.on, c.fixed.as_deref()), (false, Some(why)));
        app.set_record_colour(true);
        assert!(app.scan_config.color_texture, "a fixed toggle is not changed by the dialog");
        // The live mask line says the mask is off for that pass.
        app.settings.live_ai_segment = true;
        app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(crate::live_ai::fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
        app.sync_live_ai_setting();
        assert!(app.live_mask_line().is_some_and(|l| l.contains("no colour")), "{:?}", app.live_mask_line());
    }

    #[test]
    fn the_shown_vcsel_range_is_the_one_the_pipeline_and_the_driver_use() {
        use scancraft_driver::LightSource;
        let info = scancraft_driver_revopoint::modes::pop4_modes().info;
        let (lo, hi) = info.light(LightSource::VcselRapid).and_then(|t| t.distance_mm).expect("a VCSEL distance");
        assert_eq!((lo as f32, hi as f32), (scancraft_pipeline::VCSEL_RANGE_MM.0, scancraft_pipeline::VCSEL_RANGE_MM.1));
        assert_eq!((lo, hi), scancraft_driver_revopoint::mode_texts::VCSEL_WINDOW_MM);
    }

    #[test]
    fn the_simulator_table_without_texts_builds_the_dialog_like_a_real_scanner() {
        let mut app = app();
        simulator(&mut app, scancraft_driver::mock::MockMotion::default());
        let modes = app.modes().expect("modes");
        assert!(modes.info.is_empty(), "the simulator brings no texts");
        let opts = scan_modes::options(app.modes(), app.mode_choice());
        assert!(!opts.lights.is_empty() && !opts.tracking.is_empty() && !opts.objects.is_empty());
        assert!(opts.lights.iter().chain(std::iter::empty()).all(|o| !o.label.is_empty()));
        assert!(scan_modes::summary(&app.scan_config, app.modes(), false).contains('·'));
    }
}
