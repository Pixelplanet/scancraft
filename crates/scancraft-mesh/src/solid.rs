//! Watertight solid of a thin-walled part from oriented scan points.
//!
//! Input: oriented points of every scan pass merged into one frame, normals pointing out of the
//! material (towards the scanner that saw them), each tagged with its scan id. Both faces of the
//! wall may be present (outside scan + inside scans), or only one of them in places. Output: one
//! closed, manifold triangle mesh of the wall (outer face, inner face and the lip that joins them
//! at an open rim), with every vertex tagged by where its surface comes from ([`VertexOrigin`]).
//!
//! Stages of [`build_solid`]:
//! 1. **Clean:** isolated points and points standing off their local sheet are dropped. Where
//!    scans of different trust cover the same sheet only the most trusted layer is kept
//!    ([`SolidConfig::scan_priority`]). A wall thickness map is measured from the points (depth of
//!    the opposite-facing sheet behind each point); where a sheet is doubled (ghost layer of a
//!    misregistered pass) the layer that disagrees with the thickness map is dropped.
//! 2. **Markers** ([`remove_markers`]): sites come from a list (tracker markers) and/or from the
//!    detectors (raised flat disc, round hole); copies of one sticker are merged. Each site is cut
//!    out of the points and refilled from a quadric fitted to the surrounding annulus.
//! 3. **Completion:** where one face of the wall was not seen, synthetic points one local wall
//!    thickness behind the seen face stand in for it. Enclosed holes of a sheet are then patched
//!    ([`fill_holes`]) and completed in turn.
//! 4. **Solve:** screened Poisson for an indicator χ on a sparse band of 8³ node blocks around
//!    the samples, χ = 0 outside the band, so the surface is closed by construction. Measured
//!    samples keep a narrow normal kernel (sharp edges), synthetic ones a wider one.
//! 5. **Extract and finish:** welded marching cubes at χ = ½; fragments and void shells are
//!    dropped, sliver edges collapsed, marker sites faired on the mesh, completed surface
//!    smoothed, and any remaining self-intersection or fold relaxed locally.

mod cleanup;
mod extract;
pub(crate) mod grid;
mod holes;
pub mod markers;
mod poisson;
pub mod sites;
pub(crate) mod sitefit;
use sitefit as markers_fill;
pub(crate) mod prep;
pub(crate) mod surgery;
pub mod topo;
#[cfg(test)]
mod tests;
#[cfg(test)]
pub(crate) mod tests_openings;
#[cfg(test)]
mod tests_offsets;
#[cfg(test)]
pub(crate) mod tests_noise;

pub use holes::{free_radius_mm, keep_open_site, HoleConfig, KeepOpenSite};
pub use markers::{DetectConfig, FairOutcome, Marker, MarkerConfig, MarkerOutcome, MarkerSource};
#[doc(hidden)]
pub use prep::trace;
pub use prep::{behind_strays, behind_strays_facing, CompletionConfig, PairOffset, ScanCorrection, STRAY_FACING_DEG};
pub use sites::{marker_sites, ListedMarker};
pub use surgery::{SurgeryConfig, SurgeryReport};
pub use topo::{ComponentStats, TopologyStats};

use glam::Vec3;
use rayon::prelude::*;
use scancraft_core::{ColorRgba, Mesh, Point3D, Triangle};
use std::time::Instant;

/// One oriented input point.
#[derive(Clone, Copy, Debug)]
pub struct SolidPoint {
    pub position: Vec3,
    /// Unit normal pointing out of the material.
    pub normal: Vec3,
    /// Scan / pass id (0 when unknown).
    pub scan: u8,
}

/// Origin of a working sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PointKind {
    Measured,
    MarkerFill,
    Completion,
    HoleFill,
}

/// An oriented sample with its origin (output of [`remove_markers`], input and output of
/// [`fill_holes`]).
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub position: Vec3,
    pub normal: Vec3,
    pub scan: u8,
    pub kind: PointKind,
}

/// Where the surface at a mesh vertex comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VertexOrigin {
    /// Within reach of a measured point.
    Measured = 0,
    /// Marker site: infill patch or faired mesh inside the cut.
    MarkerFill = 1,
    /// Patch over an enclosed hole of a sheet.
    HoleFill = 2,
    /// Completed: the unseen face of the wall, the lip at an open rim, or surface the solve
    /// spanned on its own.
    Completed = 3,
}

impl VertexOrigin {
    /// Colour written to the mesh vertices.
    pub fn color(self) -> ColorRgba {
        match self {
            VertexOrigin::Measured => ColorRgba::new(205, 208, 214, 255),
            VertexOrigin::MarkerFill => ColorRgba::new(70, 130, 230, 255),
            VertexOrigin::HoleFill => ColorRgba::new(60, 190, 110, 255),
            VertexOrigin::Completed => ColorRgba::new(240, 150, 60, 255),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct WorkPoint {
    pub p: Vec3,
    pub n: Vec3,
    pub scan: u8,
    pub kind: PointKind,
    /// Surface area represented by the sample (mm²), set before the solve.
    pub area: f32,
}

impl WorkPoint {
    fn from_sample(s: &Sample) -> Self {
        Self { p: s.position, n: s.normal.normalize_or_zero(), scan: s.scan, kind: s.kind, area: 0.0 }
    }
    fn sample(&self) -> Sample {
        Sample { position: self.p, normal: self.n, scan: self.scan, kind: self.kind }
    }
}

fn measured(input: &[SolidPoint]) -> Vec<WorkPoint> {
    input
        .iter()
        .filter_map(|p| {
            let n = p.normal.normalize_or_zero();
            (p.position.is_finite() && n != Vec3::ZERO)
                .then_some(WorkPoint { p: p.position, n, scan: p.scan, kind: PointKind::Measured, area: 0.0 })
        })
        .collect()
}

#[derive(Clone, Debug)]
pub struct SolidConfig {
    /// Grid spacing of the solve (mm). The wall should span at least 6 cells.
    pub cell_mm: f32,
    /// Band around the samples (mm); rounded up to whole 8-node blocks.
    pub band_mm: f32,
    /// Dimensionless screening weight (0 = plain Poisson), scaled per sample kind by the
    /// confidences below.
    pub screen: f32,
    pub measured_confidence: f32,
    /// Confidence of the measured samples of the `sharp_scans` (dense, clean data that may be
    /// pinned harder than noisy passes).
    pub sharp_confidence: f32,
    pub marker_fill_confidence: f32,
    pub hole_fill_confidence: f32,
    pub completion_confidence: f32,
    /// [¼ ½ ¼] passes per axis on the divergence (normal kernel width) of the measured samples
    /// of the `sharp_scans`; a fractional part is a partial pass. Fewer passes keep edges sharp but leave sparse or noisy data with
    /// gaps in the normal field, which open slits in thin plates.
    pub smooth_sharp: f32,
    /// The same for the other measured samples and the marker fill.
    pub smooth_measured: f32,
    /// The same for completion and hole-fill samples (no detail to keep). The counts must not
    /// increase from soft to sharp.
    pub smooth_soft: f32,
    /// Scans dense and clean enough for the narrow kernel (e.g. a fused outside scan); empty =
    /// none. Measured vertices near their points are also refined onto them (`refine_radius_mm`).
    pub sharp_scans: Vec<u8>,
    /// Radius of the projection of measured vertices onto the sharp scans' points (mm); 0 = off.
    pub refine_radius_mm: f32,
    /// Neighbourhood radius for the area weights (mm).
    pub area_radius_mm: f32,
    pub outlier_radius_mm: f32,
    pub outlier_min_neighbours: usize,
    /// Drop points standing off their local sheet by more than max(`off_surface_mm`,
    /// 4 × local RMS); 0 disables.
    pub off_surface_mm: f32,
    /// Scan ids from the most trusted down. Where a better scan covers a sheet, the points of
    /// worse scans on that sheet are dropped (one layer per location); scans not listed share the
    /// lowest rank and are averaged. Empty: all scans are averaged.
    pub scan_priority: Vec<u8>,
    /// Neighbourhood radius and tangent-plane tolerance of the layer test (mm).
    pub layer_radius_mm: f32,
    pub layer_tolerance_mm: f32,
    /// Wall thickness prior; `None` = measured median.
    pub wall_mm: Option<f32>,
    /// Largest thickness searched when measuring the wall.
    pub wall_search_mm: f32,
    pub ghost_filter: bool,
    /// Drop laser-line strays: points about a millimetre behind the surface their own scan sees in
    /// front of them, with an empty gap between (`prep::drop_behind_strays`).
    pub laser_strays: bool,
    /// Correct each scan but the anchor by a small rigid motion plus a depth bias, fitted against
    /// the other scans where they overlap (a depth bias or a tilt of a pass; see
    /// `prep::equalise_scan_offsets`).
    pub equalise_offsets: bool,
    /// Fit a rotation (a tilt) as well as an offset. Off: offsets only.
    pub equalise_tilt: bool,
    /// Fit a depth bias along each scan's own normals as well as the rigid motion. Off: rigid only
    /// (the offset-only fallback for refused scans is a depth bias too, so it is off then).
    pub equalise_bias: bool,
    /// Check every correction against all pairs of scans and limit how far a tilt is carried
    /// beyond its overlap (`prep::OffsetConfig::{pair_tolerance_mm, cell_tolerance_mm,
    /// lever_ratio}`). Off: the corrections as fitted (for comparisons).
    pub offset_checks: bool,
    /// A scan whose full correction is refused still gets the old offset-only shift along its
    /// normals, if the pair check passes it (`prep::OffsetConfig::fallback_offset`).
    pub offset_fallback: bool,
    /// Check that shift against the pairs too (`prep::OffsetConfig::fallback_check`).
    pub offset_fallback_check: bool,
    /// The reference scan the corrections are fitted towards; it never moves. `None` = the first
    /// of `scan_priority` (the most trusted scan) that is present, else the lowest scan id (in
    /// the app the first included, placed pass, until it passes its reference pass).
    pub anchor_scan: Option<u8>,
    /// Where another scan covers a sheet at most this times as rough, the rougher scan's points
    /// there are dropped (the streaked grazing fringe of an inside scan on the outer face; see
    /// `prep::drop_rough_layers`). 0 disables.
    pub rough_layer_ratio: f32,
    /// Feature-preserving smoothing of the extracted surface ([`crate::FeatureSmoother`]
    /// iterations; 0 = off): removes the scanners' fine hatching and the solve's dimple grain from
    /// plain areas, keeps edges, ribs and bores. Runs before the marker fairing.
    pub smooth_surface: usize,
    /// Crease-keeping scale of that smoothing (the app's "keep edges" 0.7).
    pub smooth_surface_sigma: f32,
    /// Put the measured vertices back onto the data after that smoothing: onto the RIMLS surface
    /// ([`crate::implicit`]) of the cleaned measured samples, with this support radius in point
    /// spacings (0 = off). The solve's smoothed normal field pulls concave walls into small
    /// openings (a 1.5 mm hole through a 2 mm plate came out 1.0-1.15 mm wide at mid-thickness,
    /// 3 mm holes 2.72, screw holes 3.2 -> 2.96) and rounds edges and relief; the data does not.
    /// The marker fairing runs afterwards and puts the sites onto their fills.
    pub project_detail: f32,
    /// Largest move of a vertex by that projection (mm); further moves are left alone (another
    /// sheet, a gap the solve spanned).
    pub project_max_mm: f32,
    /// Width of the band beyond a marker site's cut over which the projection fades in (mm; 0 =
    /// the sites are not treated apart, the default). Inside the cut the fairing decides either
    /// way. Without a fade the fairing meets a more accurate ring, and every site scene of the
    /// synthetic set comes out as good or better (12 scenes: 914 against 870 of 1134 probes with
    /// a 2 mm fade, which left the R 15 cylinder's sites 0.06-0.10 mm low). The cost: on exact
    /// data the projected ring and the faired fill meet with up to 1° slope change on a bump or
    /// a ridge (the fill quadric is not the data there).
    pub project_site_fade_mm: f32,
    pub completion: bool,
    pub completion_cfg: CompletionConfig,
    /// Fill enclosed holes of a sheet (then complete the opposite face behind them).
    pub hole_fill: Option<HoleConfig>,
    /// Places the user marked to stay open: the hole filler skips them and the solved indicator
    /// is cut back out through the wall at each (a round bore of the site's radius). Empty: no
    /// change (the default).
    pub keep_open: Vec<KeepOpenSite>,
    pub markers: MarkerConfig,
    /// Run the detectors (in addition to the given marker list).
    pub detect: Option<DetectConfig>,
    /// Detections within this distance of a listed marker are dropped as duplicates.
    pub detect_dedupe_mm: f32,
    pub cg_tol: f64,
    pub cg_max_iter: usize,
    pub coarse_start: bool,
    /// Remove small handles from the extracted mesh by cutting a ball and capping the holes
    /// (`surgery::reduce_genus`); `None` = off.
    pub surgery: Option<surgery::SurgeryConfig>,
    pub iso: f32,
    pub min_component_fraction: f32,
    /// Edges shorter than this fraction of the cell are collapsed after extraction.
    pub sliver_edge_frac: f32,
    /// Rounds of local relaxation of self-intersections and folds (0 = only count them).
    pub repair_rounds: usize,
    /// Taubin iterations on completed and hole-fill vertices (measured surface stays as solved).
    pub smooth_completed: usize,
    /// A vertex counts as measured when a measured sample lies within this distance (mm).
    pub origin_radius_mm: f32,
    /// Return the grid nodes inside the material (diagnostics, e.g. local Euler characteristic).
    pub keep_inside_nodes: bool,
}

impl Default for SolidConfig {
    fn default() -> Self {
        Self {
            cell_mm: 0.4,
            band_mm: 3.0,
            screen: 0.3,
            measured_confidence: 1.0,
            sharp_confidence: 3.0,
            marker_fill_confidence: 1.0,
            hole_fill_confidence: 0.5,
            completion_confidence: 0.3,
            smooth_sharp: 1.0,
            smooth_measured: 2.0,
            smooth_soft: 3.0,
            sharp_scans: Vec::new(),
            refine_radius_mm: 0.8,
            area_radius_mm: 1.0,
            outlier_radius_mm: 1.0,
            outlier_min_neighbours: 2,
            off_surface_mm: 0.15,
            scan_priority: Vec::new(),
            layer_radius_mm: 1.0,
            layer_tolerance_mm: 0.5,
            wall_mm: None,
            wall_search_mm: 6.0,
            ghost_filter: true,
            laser_strays: true,
            equalise_offsets: true,
            equalise_tilt: true,
            equalise_bias: true,
            offset_checks: true,
            offset_fallback: true,
            offset_fallback_check: true,
            anchor_scan: None,
            rough_layer_ratio: 0.4,
            smooth_surface: 4,
            smooth_surface_sigma: 0.5144,
            project_detail: 3.0,
            project_max_mm: 0.5,
            project_site_fade_mm: 0.0,
            completion: true,
            completion_cfg: CompletionConfig::default(),
            hole_fill: Some(HoleConfig::default()),
            keep_open: Vec::new(),
            markers: MarkerConfig::default(),
            detect: Some(DetectConfig::default()),
            detect_dedupe_mm: 9.0,
            cg_tol: 1e-4,
            cg_max_iter: 3000,
            coarse_start: true,
            surgery: None,
            iso: 0.5,
            min_component_fraction: 0.002,
            sliver_edge_frac: 0.1,
            repair_rounds: 4,
            smooth_completed: 4,
            origin_radius_mm: 0.6,
            keep_inside_nodes: false,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct SolidReport {
    /// (stage, seconds)
    pub stages: Vec<(String, f64)>,
    pub input_points: usize,
    pub dropped_outliers: usize,
    pub dropped_off_surface: usize,
    pub dropped_covered_layers: usize,
    pub dropped_ghosts: usize,
    pub dropped_laser_strays: usize,
    /// How rough each scan is ([`prep::sheet_noise`], mm; 0 = too sparse to tell).
    pub scan_noise: Vec<(u8, f32)>,
    /// Mean shift applied per scan along its normals (mm) by the offset equalisation.
    pub scan_shifts: Vec<(u8, f32)>,
    /// The correction (rotation, translation, depth bias) applied per scan by the equalisation.
    pub scan_corrections: Vec<ScanCorrection>,
    /// The scan the equalisation fitted the others towards (it did not move), if there were two.
    pub anchor_scan: Option<u8>,
    /// Scans that overlap another scan but were left alone, and corrections that were limited
    /// (lever-arm limit, pair check), with the reason.
    pub scan_skips: Vec<(u8, String)>,
    /// How well each pair of overlapping scans agrees before and after the equalisation.
    pub scan_pairs: Vec<PairOffset>,
    pub dropped_rough_layers: usize,
    pub wall_median_mm: f32,
    pub wall_measurements: usize,
    pub markers_listed: usize,
    pub markers_detected: Vec<Marker>,
    /// Sites after merging copies of the same sticker.
    pub marker_sites: Vec<Marker>,
    pub marker_outcomes: Vec<MarkerOutcome>,
    pub marker_cut_points: usize,
    pub marker_fill_points: usize,
    pub completion_points: usize,
    /// Separate hole patches (see [`HoleFilling::holes`]).
    pub holes_filled: usize,
    pub hole_fill_points: usize,
    /// Kept-open sites: the hole fill points dropped because they lie in one, the solved nodes
    /// cut back to χ = 0, and how many of the marked sites cut any (0 without kept sites; a site
    /// that lies off the solid, or whose cylinder holds no material, is not cut).
    pub keep_open_skipped_fill: usize,
    pub keep_open_cut_nodes: usize,
    pub keep_open_cut_sites: usize,
    /// Marks that could not be cut: no usable axis (no normal or no radius), and a usable axis
    /// whose cylinder held no material (the mark lies off the solid). Reported so the app can
    /// say why.
    pub keep_open_no_axis: usize,
    pub keep_open_no_material: usize,
    pub completion_points_2: usize,
    pub samples: usize,
    pub band_blocks: usize,
    pub unknowns: usize,
    pub cg_iterations: usize,
    pub cg_coarse_iterations: usize,
    pub cg_rel_residual: f64,
    /// What the handle surgery did ([`SolidConfig::surgery`]).
    pub surgery: surgery::SurgeryReport,
    /// Area-weighted mean of χ at the measured samples (PSR's iso choice), for reference.
    pub mean_chi_measured: f32,
    pub iso: f32,
    pub raw_triangles: usize,
    pub dropped_fragments: usize,
    pub dropped_voids: usize,
    pub sliver_collapses: usize,
    /// Measured vertices projected onto the sharp scans' points.
    pub refined_vertices: usize,
    /// Measured vertices put back onto the data after the smoothing ([`SolidConfig::project_detail`]).
    pub projected_vertices: usize,
    pub sites_faired: usize,
    /// (self-intersecting pairs, folded edges) before and after the local repair.
    pub defects_before: (usize, usize),
    pub defects_after: (usize, usize),
    /// Vertex counts per [`VertexOrigin`] (measured, marker fill, hole fill, completed).
    pub origin_counts: [usize; 4],
    pub topology: TopologyStats,
}

impl SolidReport {
    pub fn total_seconds(&self) -> f64 {
        self.stages.iter().map(|s| s.1).sum()
    }

    /// Share of vertices per [`VertexOrigin`].
    pub fn origin_fractions(&self) -> [f32; 4] {
        let n = self.origin_counts.iter().sum::<usize>().max(1) as f32;
        self.origin_counts.map(|c| c as f32 / n)
    }

    /// Plain JSON (no serde_json dependency in this crate).
    pub fn to_json(&self) -> String {
        fn num(x: f32) -> String {
            if x.is_finite() {
                format!("{x:.4}")
            } else {
                "null".into()
            }
        }
        fn esc(s: &str) -> String {
            s.replace('\\', "\\\\").replace('"', "\\\"")
        }
        let mut s = String::from("{\n");
        let kv = |s: &mut String, k: &str, v: String| s.push_str(&format!("  \"{k}\": {v},\n"));
        kv(&mut s, "stages_s", format!("{{{}}}", self.stages.iter().map(|(k, v)| format!("\"{k}\": {v:.3}")).collect::<Vec<_>>().join(", ")));
        kv(&mut s, "total_s", format!("{:.3}", self.total_seconds()));
        kv(&mut s, "input_points", self.input_points.to_string());
        kv(&mut s, "dropped_outliers", self.dropped_outliers.to_string());
        kv(&mut s, "dropped_off_surface", self.dropped_off_surface.to_string());
        kv(&mut s, "dropped_covered_layers", self.dropped_covered_layers.to_string());
        kv(&mut s, "dropped_ghosts", self.dropped_ghosts.to_string());
        kv(&mut s, "dropped_laser_strays", self.dropped_laser_strays.to_string());
        kv(&mut s, "scan_shifts_mm", format!("{{{}}}", self.scan_shifts.iter().map(|(k, v)| format!("\"{k}\": {v:.3}")).collect::<Vec<_>>().join(", ")));
        kv(
            &mut s,
            "scan_corrections",
            format!(
                "[{}]",
                self.scan_corrections
                    .iter()
                    .map(|c| {
                        let (deg, ax) = c.rotation_deg();
                        let sh = c.shift_at_pivot();
                        format!(
                            "{{\"scan\": {}, \"rotation_deg\": {deg:.4}, \"axis\": [{:.3}, {:.3}, {:.3}], \"shift_at_pivot_mm\": [{:.4}, {:.4}, {:.4}], \"bias_mm\": {:.4}, \"pivot\": [{:.2}, {:.2}, {:.2}], \"samples\": {}, \"rms_before_mm\": {:.4}, \"rms_after_mm\": {:.4}, \"observed\": {}}}",
                            c.scan, ax.x, ax.y, ax.z, sh.x, sh.y, sh.z, c.bias_mm, c.pivot.x, c.pivot.y, c.pivot.z, c.samples, c.rms_before_mm, c.rms_after_mm, c.observed
                        )
                    })
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        );
        kv(&mut s, "anchor_scan", self.anchor_scan.map_or("null".to_string(), |a| a.to_string()));
        kv(&mut s, "scan_skips", format!("[{}]", self.scan_skips.iter().map(|(k, why)| format!("{{\"scan\": {k}, \"why\": \"{}\"}}", esc(why))).collect::<Vec<_>>().join(", ")));
        kv(
            &mut s,
            "scan_pairs",
            format!(
                "[{}]",
                self.scan_pairs
                    .iter()
                    .map(|p| format!(
                        "{{\"a\": {}, \"b\": {}, \"samples_before\": {}, \"mean_before_mm\": {}, \"rms_before_mm\": {}, \"worst_cell_before_mm\": {}, \"samples_after\": {}, \"mean_after_mm\": {}, \"rms_after_mm\": {}, \"worst_cell_after_mm\": {}}}",
                        p.a,
                        p.b,
                        p.samples_before,
                        num(p.mean_before_mm),
                        num(p.rms_before_mm),
                        num(p.worst_cell_before_mm),
                        p.samples_after,
                        num(p.mean_after_mm),
                        num(p.rms_after_mm),
                        num(p.worst_cell_after_mm)
                    ))
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        );
        kv(&mut s, "dropped_rough_layers", self.dropped_rough_layers.to_string());
        kv(&mut s, "wall_median_mm", format!("{:.3}", self.wall_median_mm));
        kv(&mut s, "wall_measurements", self.wall_measurements.to_string());
        kv(&mut s, "markers_listed", self.markers_listed.to_string());
        let marker = |m: &Marker| {
            format!(
                "{{\"id\": \"{}\", \"scan\": {}, \"source\": \"{:?}\", \"x\": {:.2}, \"y\": {:.2}, \"z\": {:.2}, \"nx\": {:.4}, \"ny\": {:.4}, \"nz\": {:.4}, \"radius_mm\": {:.2}, \"score\": {:.2}}}",
                esc(&m.id),
                m.scan.map_or(-1, |s| s as i32),
                m.source,
                m.center.x,
                m.center.y,
                m.center.z,
                m.normal.x,
                m.normal.y,
                m.normal.z,
                m.radius_mm,
                m.score
            )
        };
        kv(&mut s, "markers_detected", format!("[{}]", self.markers_detected.iter().map(marker).collect::<Vec<_>>().join(",\n    ")));
        kv(&mut s, "marker_sites", format!("[{}]", self.marker_sites.iter().map(marker).collect::<Vec<_>>().join(",\n    ")));
        kv(
            &mut s,
            "marker_outcomes",
            format!(
                "[{}]",
                self.marker_outcomes
                    .iter()
                    .map(|o| {
                        let fair = o.fair.as_ref().map_or("null".to_string(), |f| {
                            format!(
                                "{{\"status\": \"{}\", \"ring_rms_mm\": {}, \"mean_before_mm\": {}, \"max_before_mm\": {}, \"vertices\": {}}}",
                                esc(&f.status),
                                num(f.ring_rms_mm),
                                num(f.mean_before_mm),
                                num(f.max_before_mm),
                                f.vertices
                            )
                        });
                        format!(
                            "{{\"id\": \"{}\", \"x\": {:.2}, \"y\": {:.2}, \"z\": {:.2}, \"cut\": {}, \"annulus\": {}, \"annulus_rms_mm\": {}, \"sectors\": {}, \"fill_points\": {}, \"fill\": \"{}\", \"fair\": {}}}",
                            esc(&o.id),
                            o.center.x,
                            o.center.y,
                            o.center.z,
                            o.cut_points,
                            o.annulus_points,
                            num(o.annulus_rms_mm),
                            o.sectors_covered,
                            o.fill_points,
                            esc(&o.fill),
                            fair
                        )
                    })
                    .collect::<Vec<_>>()
                    .join(",\n    ")
            ),
        );
        kv(&mut s, "marker_cut_points", self.marker_cut_points.to_string());
        kv(&mut s, "marker_fill_points", self.marker_fill_points.to_string());
        kv(&mut s, "completion_points", self.completion_points.to_string());
        kv(&mut s, "holes_filled", self.holes_filled.to_string());
        kv(&mut s, "hole_fill_points", self.hole_fill_points.to_string());
        kv(&mut s, "completion_points_2", self.completion_points_2.to_string());
        // Only with kept-open sites, so a run without them writes the same report as before.
        if self.keep_open_cut_nodes > 0 || self.keep_open_skipped_fill > 0 || self.keep_open_no_axis + self.keep_open_no_material > 0 {
            kv(&mut s, "keep_open_skipped_fill", self.keep_open_skipped_fill.to_string());
            kv(&mut s, "keep_open_cut_nodes", self.keep_open_cut_nodes.to_string());
            kv(&mut s, "keep_open_cut_sites", self.keep_open_cut_sites.to_string());
            kv(&mut s, "keep_open_no_axis", self.keep_open_no_axis.to_string());
            kv(&mut s, "keep_open_no_material", self.keep_open_no_material.to_string());
        }
        kv(&mut s, "samples", self.samples.to_string());
        kv(&mut s, "band_blocks", self.band_blocks.to_string());
        kv(&mut s, "unknowns", self.unknowns.to_string());
        kv(&mut s, "cg_iterations", self.cg_iterations.to_string());
        kv(&mut s, "cg_coarse_iterations", self.cg_coarse_iterations.to_string());
        kv(&mut s, "cg_rel_residual", format!("{:.3e}", self.cg_rel_residual));
        kv(&mut s, "surgery_kept", self.surgery.kept.to_string());
        kv(&mut s, "surgery_genus", format!("[{}, {}]", self.surgery.genus_before, self.surgery.genus_after));
        kv(&mut s, "mean_chi_measured", format!("{:.4}", self.mean_chi_measured));
        kv(&mut s, "iso", format!("{:.4}", self.iso));
        kv(&mut s, "raw_triangles", self.raw_triangles.to_string());
        kv(&mut s, "dropped_fragments", self.dropped_fragments.to_string());
        kv(&mut s, "dropped_voids", self.dropped_voids.to_string());
        kv(&mut s, "sliver_collapses", self.sliver_collapses.to_string());
        kv(&mut s, "refined_vertices", self.refined_vertices.to_string());
        kv(&mut s, "projected_vertices", self.projected_vertices.to_string());
        kv(&mut s, "sites_faired", self.sites_faired.to_string());
        kv(&mut s, "self_intersections_before", self.defects_before.0.to_string());
        kv(&mut s, "folded_edges_before", self.defects_before.1.to_string());
        kv(&mut s, "self_intersections_after", self.defects_after.0.to_string());
        kv(&mut s, "folded_edges_after", self.defects_after.1.to_string());
        let f = self.origin_fractions();
        kv(
            &mut s,
            "vertex_origin",
            format!(
                "{{\"measured\": {}, \"marker_fill\": {}, \"hole_fill\": {}, \"completed\": {}, \"fractions\": [{:.4}, {:.4}, {:.4}, {:.4}]}}",
                self.origin_counts[0], self.origin_counts[1], self.origin_counts[2], self.origin_counts[3], f[0], f[1], f[2], f[3]
            ),
        );
        let t = &self.topology;
        kv(
            &mut s,
            "topology",
            format!(
                "{{\"vertices\": {}, \"triangles\": {}, \"watertight\": {}, \"manifold\": {}, \"boundary_edges\": {}, \"boundary_loops\": {}, \"non_manifold_edges\": {}, \"non_manifold_vertices\": {}, \"inconsistent_edges\": {}, \"degenerate_triangles\": {}, \"components\": {}, \"genus_total\": {}, \"volume_mm3\": {:.1}, \"area_mm2\": {:.1}}}",
                t.vertices,
                t.triangles,
                t.watertight,
                t.manifold,
                t.boundary_edges,
                t.boundary_loops,
                t.non_manifold_edges,
                t.non_manifold_vertices,
                t.inconsistent_edges,
                t.degenerate_triangles,
                t.components.len(),
                t.genus_total(),
                t.total_volume_mm3,
                t.total_area_mm2,
            ),
        );
        s.truncate(s.len() - 2);
        s.push_str("\n}\n");
        s
    }
}

/// Result of [`build_solid`].
pub struct Solid {
    /// Closed manifold mesh, vertex colours by [`VertexOrigin`].
    pub mesh: Mesh,
    /// Origin of every mesh vertex.
    pub vertex_origin: Vec<VertexOrigin>,
    pub report: SolidReport,
    /// The samples that went into the solve.
    pub samples: Vec<Sample>,
    /// With `keep_inside_nodes`: grid origin, cell size and the integer coordinates of the nodes
    /// with χ > iso.
    pub inside_nodes: Option<(Vec3, f32, Vec<[i32; 3]>)>,
}

/// Result of [`remove_markers`].
pub struct MarkerRemoval {
    /// The input points without the marker sites, plus the infill patches.
    pub samples: Vec<Sample>,
    /// The sites that were cut (listed plus detected, merged).
    pub sites: Vec<Marker>,
    pub detected: Vec<Marker>,
    pub outcomes: Vec<MarkerOutcome>,
}

/// Marker removal on its own: re-orients the listed sites from the data, optionally adds the
/// detector's finds, merges copies of one sticker, cuts every site out of the points and refills
/// it with a quadric patch fitted to the annulus around it.
pub fn remove_markers(points: &[SolidPoint], markers: &[Marker], cfg: &MarkerConfig, detect: Option<&DetectConfig>) -> MarkerRemoval {
    let mut pts = measured(points);
    let (sites, detected, outcomes) = marker_stage(&mut pts, markers, cfg, detect, 9.0);
    MarkerRemoval { samples: pts.iter().map(WorkPoint::sample).collect(), sites, detected, outcomes }
}

pub(crate) fn marker_stage(
    pts: &mut Vec<WorkPoint>,
    markers: &[Marker],
    cfg: &MarkerConfig,
    detect: Option<&DetectConfig>,
    dedupe_mm: f32,
) -> (Vec<Marker>, Vec<Marker>, Vec<MarkerOutcome>) {
    let cfg = &{
        let (pos, normals): (Vec<Vec3>, Vec<Vec3>) = pts.iter().map(|p| (p.p, p.n)).unzip();
        cfg.for_noise(prep::sheet_noise(&pos, &normals))
    };
    let mut sites: Vec<Marker> = markers.to_vec();
    {
        let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
        let grid = grid::PointGrid::new(&pos, 2.0);
        markers::orient_markers(&mut sites, pts, &pos, &grid, cfg);
    }
    let mut detected = Vec::new();
    if let Some(dp) = detect {
        detected = markers::detect(pts, dp)
            .into_iter()
            .filter(|d| !sites.iter().any(|m| m.scan.map_or(true, |s| Some(s) == d.scan) && m.center.distance(d.center) < dedupe_mm))
            .collect::<Vec<_>>();
        sites.extend(detected.iter().cloned());
    }
    let mut sites = markers::merge_sites(&sites, cfg);
    markers::widen_over_sparse_rings(pts, &mut sites, cfg);
    let outcomes = markers::cut_and_fill(pts, &sites, cfg);
    (sites, detected, outcomes)
}

/// Mesh-level marker fairing on its own (any closed or open mesh): see [`markers::MarkerConfig`]
/// `fair_*`. Returns one outcome per site.
pub fn fair_marker_sites(mesh: &mut Mesh, sites: &[Marker], cfg: &MarkerConfig) -> Vec<FairOutcome> {
    fair_mesh_sites(mesh, sites, None, cfg)
}

/// Mesh-level marker fairing after a marker removal ([`crate::prepare_points`],
/// [`remove_markers`]): `outcomes` are the removal's, one per site in `sites`. The mesh inside
/// each filled cut goes onto the site's fill surface from the scan points, met by the mesh round
/// the cut; at a site that was kept or left to the solve, onto a fit of the mesh annulus. Sites
/// whose mesh annulus is rough (a rim, an edge) are left as meshed ([`MarkerConfig::fair_rms_max_mm`]).
pub fn fair_marker_sites_on_fills(mesh: &mut Mesh, sites: &[Marker], outcomes: &[MarkerOutcome], cfg: &MarkerConfig) -> Vec<FairOutcome> {
    let fills: Vec<Option<markers_fill::SiteSurface>> = sites.iter().enumerate().map(|(k, _)| outcomes.get(k).and_then(|o| o.surface.clone())).collect();
    fair_mesh_sites(mesh, sites, Some(&fills), cfg)
}

fn fair_mesh_sites(mesh: &mut Mesh, sites: &[Marker], fills: Option<&[Option<markers_fill::SiteSurface>]>, cfg: &MarkerConfig) -> Vec<FairOutcome> {
    let mut pos: Vec<Vec3> = mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).collect();
    let tris: Vec<[u32; 3]> = mesh.triangles.iter().map(|t| t.indices).collect();
    let vn = vertex_normals(&pos, &tris);
    let mut inside = vec![false; pos.len()];
    let out = markers::fair_sites(&mut pos, &vn, sites, fills, cfg, &mut inside);
    for (v, p) in mesh.vertices.iter_mut().zip(&pos) {
        v.position = p.to_array();
    }
    mesh.recompute_normals();
    out
}

/// Result of [`fill_holes`].
pub struct HoleFilling {
    /// The new patch points (kind [`PointKind::HoleFill`]).
    pub fill: Vec<Sample>,
    /// Number of separate patches (connected groups of fill points; a hole seen from several
    /// seeds or windows counts once, two holes whose patches touch count as one).
    pub holes: usize,
}

/// Hole filling on its own: patches the enclosed holes of every sheet in `samples` (see
/// [`HoleConfig`]). Holes open to the edge of the data (a rim) stay open.
pub fn fill_holes(samples: &[Sample], cfg: &HoleConfig) -> HoleFilling {
    let pts: Vec<WorkPoint> = samples.iter().map(WorkPoint::from_sample).collect();
    let (fill, holes) = holes::fill_holes(&pts, cfg);
    HoleFilling { fill: fill.iter().map(WorkPoint::sample).collect(), holes }
}

/// Area-weighted vertex normals.
fn vertex_normals(pos: &[Vec3], tris: &[[u32; 3]]) -> Vec<Vec3> {
    let mut n = vec![Vec3::ZERO; pos.len()];
    for t in tris {
        let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
        let f = (b - a).cross(c - a);
        for &i in t {
            n[i as usize] += f;
        }
    }
    n.par_iter_mut().for_each(|v| *v = v.normalize_or_zero());
    n
}

/// Taubin λ|μ smoothing of the vertices in `mask` only (the others are fixed boundary values).
fn taubin_masked(pos: &mut [Vec3], tris: &[[u32; 3]], mask: &[bool], iterations: usize, lambda: f32) {
    if iterations == 0 || !mask.iter().any(|m| *m) {
        return;
    }
    let n = pos.len();
    let mut edges: Vec<(u32, u32)> =
        tris.par_iter().flat_map_iter(|t| [(t[0], t[1]), (t[1], t[0]), (t[1], t[2]), (t[2], t[1]), (t[2], t[0]), (t[0], t[2])]).collect();
    edges.par_sort_unstable();
    edges.dedup();
    let mut start = vec![0u32; n + 1];
    for &(a, _) in &edges {
        start[a as usize + 1] += 1;
    }
    for i in 0..n {
        start[i + 1] += start[i];
    }
    let mu = -lambda / (1.0 - 0.1 * lambda);
    for _ in 0..iterations {
        for f in [lambda, mu] {
            let cur: &[Vec3] = pos;
            let upd: Vec<Vec3> = (0..n)
                .into_par_iter()
                .map(|i| {
                    let (s, e) = (start[i] as usize, start[i + 1] as usize);
                    if !mask[i] || e == s {
                        return cur[i];
                    }
                    let c = edges[s..e].iter().map(|&(_, j)| cur[j as usize]).sum::<Vec3>() / (e - s) as f32;
                    cur[i] + (c - cur[i]) * f
                })
                .collect();
            pos.copy_from_slice(&upd);
        }
    }
}

/// Origin per vertex: the kind of the nearest sample within `radius` (measured beats a
/// synthetic sample only when it is nearer), [`VertexOrigin::Completed`] when none is in reach.
fn vertex_origins(pos: &[Vec3], samples: &[WorkPoint], radius: f32) -> Vec<VertexOrigin> {
    let sp: Vec<Vec3> = samples.iter().map(|s| s.p).collect();
    let grid = grid::PointGrid::new(&sp, radius);
    pos.par_iter()
        .map(|&v| {
            let mut best = (f32::MAX, None);
            grid.for_each_within(&sp, v, radius, |i, d2| {
                if d2 < best.0 {
                    best = (d2, Some(samples[i as usize].kind));
                }
            });
            match best.1 {
                Some(PointKind::Measured) => VertexOrigin::Measured,
                Some(PointKind::MarkerFill) => VertexOrigin::MarkerFill,
                Some(PointKind::HoleFill) => VertexOrigin::HoleFill,
                Some(PointKind::Completion) | None => VertexOrigin::Completed,
            }
        })
        .collect()
}

/// Moves every measured vertex along its normal onto the local surface of the sharp scans'
/// points: the median offset of the points within `radius` whose normal agrees with the vertex
/// normal (within ~35°), when at least 6 such points are in reach and the offset is below
/// `max_mm`. This removes the grid terracing the narrow normal kernel leaves and brings edges back
/// towards the data; where normals vary (edges, corners) too few points agree and the vertex stays.
/// Returns the number of vertices moved.
fn refine_to_data(pos: &mut [Vec3], vn: &[Vec3], origin: &[VertexOrigin], data: &[WorkPoint], radius: f32, max_mm: f32, moved: &mut [bool]) -> usize {
    if data.is_empty() {
        return 0;
    }
    let dp: Vec<Vec3> = data.iter().map(|p| p.p).collect();
    let grid = grid::PointGrid::new(&dp, radius);
    let moves: Vec<Option<Vec3>> = (0..pos.len())
        .into_par_iter()
        .map(|i| {
            if origin[i] != VertexOrigin::Measured || vn[i] == Vec3::ZERO {
                return None;
            }
            let (v, n) = (pos[i], vn[i]);
            let mut off: Vec<f32> = Vec::with_capacity(64);
            let mut nearest = (f32::MAX, 0u32);
            grid.for_each_within(&dp, v, radius, |j, d2| {
                if data[j as usize].n.dot(n) > 0.82 {
                    off.push((dp[j as usize] - v).dot(n));
                }
                if d2 < nearest.0 {
                    nearest = (d2, j);
                }
            });
            if off.len() >= 6 {
                let m = off.len() / 2;
                off.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
                let d = off[m];
                return (d.abs() <= max_mm).then(|| v + n * d);
            }
            // Edge or corner: the vertex normal is a blend of the faces. Move onto the tangent
            // plane of the nearest face (nearest point and its like-facing neighbours), which
            // pulls a rounded edge back towards the data's edge.
            if nearest.0 == f32::MAX {
                return None;
            }
            let np = data[nearest.1 as usize].n;
            let (mut sum, mut cnt) = (0f32, 0usize);
            grid.for_each_within(&dp, dp[nearest.1 as usize], 0.5 * radius, |j, _| {
                if data[j as usize].n.dot(np) > 0.9 {
                    sum += (dp[j as usize] - v).dot(np);
                    cnt += 1;
                }
            });
            if cnt < 3 || np.dot(n) < 0.3 {
                return None;
            }
            let d = sum / cnt as f32;
            (d.abs() <= max_mm).then(|| v + np * d)
        })
        .collect();
    let mut count = 0;
    for ((p, m), flag) in pos.iter_mut().zip(moves).zip(moved.iter_mut()) {
        if let Some(q) = m {
            *p = q;
            *flag = true;
            count += 1;
        }
    }
    count
}

/// [`project_to_data`] leaves a vertex where the data round it scatters more than this (RMS, mm),
/// or, in a rougher scan, more than [`PROJECT_SCATTER_NOISE`] times its noise: with 0.1 mm alone
/// not one vertex of a Full-field solid (0.23 mm noise) was put onto its data.
const PROJECT_MAX_SCATTER_MM: f32 = 0.1;
const PROJECT_SCATTER_NOISE: f32 = 2.0;
/// Support radius of the surface [`project_to_data`] moves onto, at least this many times the
/// noise (Full-field HD: 2 mm; no change below 0.1 mm of noise at the default cell).
const PROJECT_RADIUS_NOISE: f32 = 8.0;
/// Floor of the local noise [`project_to_data`] compares a move with (mm).
const PROJECT_MIN_NOISE_MM: f32 = 0.005;

/// Moves the measured vertices onto the RIMLS surface of the measured samples where the solve is
/// off it by more than the data's noise ([`SolidConfig::project_detail`]). Returns the number
/// moved.
/// `skip`: vertices left as they are (put onto the sharp scans' points already). `scan_noise`: how
/// rough the scans are ([`prep::sheet_noise`]).
#[allow(clippy::too_many_arguments)]
fn project_to_data(pos: &mut [Vec3], tris: &[[u32; 3]], origin: &[VertexOrigin], pts: &[WorkPoint], sites: &[Marker], skip: &[bool], scan_noise: &[(u8, f32)], cfg: &SolidConfig) -> usize {
    // Measured samples only: marker fill is a guess the fairing puts the sites onto anyway.
    let data: Vec<(Vec3, Vec3)> = pts.iter().filter(|p| p.kind == PointKind::Measured).map(|p| (p.p, p.n)).collect();
    // At least the solve's own resolution, and enough points to average a rough scan's noise out: a
    // finer surface would follow the noise. The smoothest scan sets it, so that a rough pass does
    // not cost a fine one its detail.
    let (smoothest, roughest) = scan_noise.iter().fold((f32::MAX, 0f32), |(a, b), n| (a.min(n.1), b.max(n.1)));
    let min_radius = (2.0 * cfg.cell_mm).max(PROJECT_RADIUS_NOISE * smoothest.min(roughest));
    let Some(surface) = crate::implicit::DataSurface::new(&data, cfg.project_detail, min_radius) else { return 0 };
    // Round a marker site the move can fade in from the edge of the cut (`project_site_fade_mm`).
    // A sticker left in the data (a site too rough to cut) is not brought back: its ring is rough
    // and the scatter test leaves it as the solve smoothed it, for the fairing.
    let sites: Vec<(Vec3, f32)> = if cfg.project_site_fade_mm > 0.0 { sites.iter().map(|m| (m.center, markers::cut_radius(m, &cfg.markers))).collect() } else { Vec::new() };
    let vn = vertex_normals(pos, tris);
    let max_scatter = if trace::skipped("solid: scatter limit") { f32::MAX } else { PROJECT_MAX_SCATTER_MM.max(PROJECT_SCATTER_NOISE * roughest) };
    let moved: Vec<Option<Vec3>> = (0..pos.len())
        .into_par_iter()
        .map(|i| {
            if origin[i] != VertexOrigin::Measured || vn[i] == Vec3::ZERO {
                return None;
            }
            let fade = sites.iter().map(|&(c, rc)| ((c.distance(pos[i]) - rc) / cfg.project_site_fade_mm.max(1e-3)).clamp(0.0, 1.0)).fold(1.0f32, f32::min);
            if fade <= 0.0 {
                return None;
            }
            if skip[i] {
                return None;
            }
            let (q, rms) = surface.project(pos[i], vn[i], 2, cfg.project_max_mm, max_scatter)?;
            // Only where the solve is off by more than the data's own noise: a smaller difference
            // is that noise (following it would put the scanner's grain back on plain areas), a
            // larger one the solve's bias (0.1-0.25 mm at a bore). The move fades in from one to
            // two times the local scatter, and in a rougher scan from PROJECT_MAX_SCATTER_MM: the
            // surface through its points is far more exact than any one of them.
            let noise = rms.clamp(PROJECT_MIN_NOISE_MM, PROJECT_MAX_SCATTER_MM);
            let sig = ((q.distance(pos[i]) - noise) / noise).clamp(0.0, 1.0);
            let w = fade * fade * (3.0 - 2.0 * fade) * sig * sig * (3.0 - 2.0 * sig);
            (w > 0.0).then(|| pos[i] + (q - pos[i]) * w)
        })
        .collect();
    let mut count = 0;
    for (p, m) in pos.iter_mut().zip(moved) {
        if let Some(q) = m {
            *p = q;
            count += 1;
        }
    }
    count
}

/// Writes the solid's input points and markers to `dir` as `input.ply` and `markers.csv` (the
/// format of `examples/solid_ply.rs`), so a run of the app can be replayed in about a minute
/// without the app: set `SCANCRAFT_SOLID_DUMP` to a folder, run Make Solid once, then run
/// `cargo run --release -p scancraft-mesh --example solid_ply -- <dir>/input.ply <out>` with
/// `SCANCRAFT_MESH_MARKERS=<dir>/markers.csv`. The dump is a diagnostic only; it does not change
/// the solid.
///
/// The `scan` uchar property carries each point's scan id exactly, so replays of projects with
/// more passes than the four colour slots below keep their scan identity. A marker with no scan
/// (`None`: it applies to all scans) gets an empty `scan` field, which `solid_ply` reads back as
/// `None`, not as scan 0.
fn dump_solid_input(dir: &std::path::Path, input: &[SolidPoint], markers: &[Marker]) -> std::io::Result<()> {
    use std::io::Write;
    std::fs::create_dir_all(dir)?;
    let mut w = std::io::BufWriter::new(std::fs::File::create(dir.join("input.ply"))?);
    write!(w, "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nproperty uchar scan\nend_header\n", input.len())?;
    // Colours for a human looking at the dump; the `scan` property is the authoritative id.
    let col = |s: u8| match s {
        1 => [110u8, 160, 230],
        2 => [90, 200, 110],
        3 => [240, 150, 60],
        4 => [200, 90, 200],
        // Other ids stay distinguishable instead of all black.
        _ => [40u8.wrapping_add(s.wrapping_mul(53)), 90u8.wrapping_add(s.wrapping_mul(97)), 140u8.wrapping_add(s.wrapping_mul(31))],
    };
    for p in input {
        for x in p.position.to_array().iter().chain(&p.normal.to_array()) {
            w.write_all(&x.to_le_bytes())?;
        }
        w.write_all(&col(p.scan))?;
        w.write_all(&[p.scan])?;
    }
    w.flush()?;
    drop(w);
    let mut m = std::io::BufWriter::new(std::fs::File::create(dir.join("markers.csv"))?);
    writeln!(m, "marker_id,scan,x,y,z,nx,ny,nz,diameter_mm")?;
    for k in markers {
        writeln!(
            m,
            "{},{},{},{},{},{},{},{},{}",
            k.id,
            k.scan.map(|s| format!("S{s}")).unwrap_or_default(),
            k.center.x,
            k.center.y,
            k.center.z,
            k.normal.x,
            k.normal.y,
            k.normal.z,
            2.0 * k.radius_mm
        )?;
    }
    m.flush()?;
    Ok(())
}

/// The margin the handle surgery keeps round a place marked to stay open. The kept-open cut
/// zeroes grid nodes inside the nominal cylinder and the surface crosses between them, so the
/// extracted bore can lie about one band cell outside it; at least
/// [`holes::KEEP_OPEN_MARGIN_MM`].
fn keep_open_margin(cell_mm: f32) -> f32 {
    holes::KEEP_OPEN_MARGIN_MM.max(cell_mm)
}

/// Builds the solid. `markers`: known marker sites (may be empty).
pub fn build_solid(input: &[SolidPoint], markers: &[Marker], cfg: &SolidConfig) -> Solid {
    if let Some(dir) = std::env::var_os("SCANCRAFT_SOLID_DUMP") {
        // A diagnostic must never take the app's Make Solid result down: report a bad path or a
        // full disk on stderr and carry on.
        if let Err(e) = dump_solid_input(std::path::Path::new(&dir), input, markers) {
            eprintln!("SCANCRAFT_SOLID_DUMP: could not write the input dump to {:?}: {e}", std::path::Path::new(&dir));
        }
    }
    let mut rep = SolidReport { input_points: input.len(), markers_listed: markers.len(), ..Default::default() };
    let mut clock = Instant::now();
    let mut lap = |rep: &mut SolidReport, name: &str| {
        rep.stages.push((name.to_string(), clock.elapsed().as_secs_f64()));
        clock = Instant::now();
    };

    let mut pts = measured(input);

    // ---- 1. clean ---------------------------------------------------------------------------
    let keep = |step: &str| !trace::skipped(step);
    trace::step("solid: input", || trace::measured(&pts));
    if keep("solid: isolated") {
        rep.dropped_outliers = prep::drop_isolated(&mut pts, cfg.outlier_radius_mm, cfg.outlier_min_neighbours);
    }
    trace::step("solid: isolated", || trace::measured(&pts));
    rep.scan_noise = prep::scan_noise(&pts);
    if cfg.off_surface_mm > 0.0 && keep("solid: off surface") {
        rep.dropped_off_surface = prep::drop_off_surface(&mut pts, 1.0, cfg.off_surface_mm, 4.0);
    }
    trace::step("solid: off surface", || trace::measured(&pts));
    if cfg.laser_strays && keep("solid: behind strays") {
        rep.dropped_laser_strays = prep::drop_behind_strays_noise(&mut pts, 2.0, 0.4, 1.6, &rep.scan_noise);
    }
    trace::step("solid: behind strays", || trace::measured(&pts));
    // Listed markers of a corrected scan move with it (their centres sit on that scan's surface).
    let moved_markers: Vec<Marker>;
    let mut markers = markers;
    if cfg.equalise_offsets && keep("solid: scan offsets") {
        let scans: std::collections::BTreeSet<u8> = pts.iter().map(|p| p.scan).collect();
        let anchor = prep::resolve_anchor(&scans, cfg.anchor_scan, &cfg.scan_priority);
        let mut oc = prep::OffsetConfig { anchor, tilt: cfg.equalise_tilt, bias: cfg.equalise_bias, ..Default::default() };
        if !cfg.offset_checks {
            (oc.pair_tolerance_mm, oc.cell_tolerance_mm, oc.lever_ratio) = (0.0, 0.0, f32::INFINITY);
            // The first build's behaviour: the corrections as fitted, no offset-only fallback.
            oc.fallback_offset = false;
        }
        oc.fallback_offset &= cfg.offset_fallback;
        oc.fallback_check &= cfg.offset_fallback_check;
        let outcome = prep::equalise_scan_offsets_full(&mut pts, &oc);
        rep.anchor_scan = outcome.anchor;
        rep.scan_skips = outcome.skipped;
        rep.scan_pairs = outcome.pairs;
        rep.scan_corrections = outcome.corrections;
        rep.scan_shifts = rep.scan_corrections.iter().map(|c| (c.scan, c.mean_shift_mm)).collect();
        if !rep.scan_corrections.is_empty() {
            moved_markers = prep::correct_markers(markers, &rep.scan_corrections);
            markers = &moved_markers;
        }
    }
    trace::step("solid: scan offsets", || trace::measured(&pts));
    rep.dropped_covered_layers = prep::drop_covered_layers(&mut pts, &cfg.scan_priority, cfg.layer_radius_mm, cfg.layer_tolerance_mm);
    trace::step("solid: covered layers", || trace::measured(&pts));
    if cfg.rough_layer_ratio > 0.0 && keep("solid: rough layers") {
        rep.dropped_rough_layers = prep::drop_rough_layers(&mut pts, 1.5, cfg.rough_layer_ratio, 0.06);
    }
    trace::step("solid: rough layers", || trace::measured(&pts));
    // The roughest scan's: what is within its noise is no evidence of another layer.
    let noise = rep.scan_noise.iter().map(|n| n.1).fold(0.0, f32::max);
    let map = {
        let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
        let grid = grid::PointGrid::new(&pos, 1.0);
        prep::ThicknessMap::build(&pts, &pos, &grid, cfg.wall_search_mm, cfg.wall_mm, noise)
    };
    rep.wall_median_mm = map.global_median;
    rep.wall_measurements = map.measurements;
    if cfg.ghost_filter && keep("solid: ghost layers") {
        rep.dropped_ghosts = prep::drop_ghost_layers(&mut pts, &map, cfg.wall_search_mm);
    }
    trace::step("solid: ghost layers", || trace::measured(&pts));
    lap(&mut rep, "clean");

    // ---- 2. markers -------------------------------------------------------------------------
    let (sites, detected, outcomes) = marker_stage(&mut pts, markers, &cfg.markers, cfg.detect.as_ref().filter(|_| keep("solid: hole detection")), cfg.detect_dedupe_mm);
    rep.markers_detected = detected;
    rep.marker_cut_points = outcomes.iter().map(|o| o.cut_points).sum();
    rep.marker_fill_points = outcomes.iter().map(|o| o.fill_points).sum();
    rep.marker_outcomes = outcomes;
    trace::step("solid: marker cut", || trace::measured(&pts));
    lap(&mut rep, "markers");

    // ---- 3. completion and holes ------------------------------------------------------------
    if cfg.completion {
        let extra = prep::completion_points(&pts, &map, &cfg.completion_cfg);
        rep.completion_points = extra.len();
        pts.extend(extra);
    }
    lap(&mut rep, "completion");
    if let Some(hp) = &cfg.hole_fill {
        let (mut fill, holes) = holes::fill_holes(&pts, hp);
        if !cfg.keep_open.is_empty() {
            // A kept site is not patched: its fill points would only tell the solve to close the
            // wall again where the user wants an opening.
            let reach = cfg.wall_mm.unwrap_or(rep.wall_median_mm).max(0.5) + holes::KEEP_OPEN_REACH_MM;
            let before = fill.len();
            fill.retain(|p| !holes::inside_keep_open(&cfg.keep_open, p.p, reach, 0.5));
            rep.keep_open_skipped_fill = before - fill.len();
        }
        rep.holes_filled = holes;
        rep.hole_fill_points = fill.len();
        pts.extend(fill);
        if cfg.completion && rep.hole_fill_points > 0 {
            let extra = prep::completion_points(&pts, &map, &cfg.completion_cfg);
            rep.completion_points_2 = extra.len();
            pts.extend(extra);
        }
        lap(&mut rep, "hole_fill");
    }

    // ---- 4. solve ---------------------------------------------------------------------------
    prep::area_weights(&mut pts, cfg.area_radius_mm);
    let conf: Vec<f32> = pts
        .iter()
        .map(|p| match p.kind {
            PointKind::Measured if cfg.sharp_scans.contains(&p.scan) => cfg.sharp_confidence,
            PointKind::Measured => cfg.measured_confidence,
            PointKind::MarkerFill => cfg.marker_fill_confidence,
            PointKind::HoleFill => cfg.hole_fill_confidence,
            PointKind::Completion => cfg.completion_confidence,
        })
        .collect();
    let class: Vec<u8> = pts
        .iter()
        .map(|p| match p.kind {
            PointKind::Measured if cfg.sharp_scans.contains(&p.scan) => 0,
            PointKind::Measured | PointKind::MarkerFill => 1,
            PointKind::Completion | PointKind::HoleFill => 2,
        })
        .collect();
    rep.samples = pts.len();
    lap(&mut rep, "area_weights");
    let ring = (cfg.band_mm / (8.0 * cfg.cell_mm)).ceil().max(1.0) as i32;
    let pp = poisson::PoissonParams {
        cell_mm: cfg.cell_mm,
        ring,
        screen: cfg.screen,
        tol: cfg.cg_tol,
        max_iter: cfg.cg_max_iter,
        coarse_start: cfg.coarse_start,
        smooth: [cfg.smooth_sharp, cfg.smooth_measured.max(cfg.smooth_sharp), cfg.smooth_soft.max(cfg.smooth_measured).max(cfg.smooth_sharp)],
    };
    let mut sol = poisson::solve(&pts, &conf, &class, &pp);
    drop(class);
    let keep_cell_mm = sol.grid.h;
    // The centres of the kept-open places that were cut (counted against their component).
    let mut kept_open_cut: Vec<Vec3> = Vec::new();
    if !cfg.keep_open.is_empty() {
        // Keep the user's marked openings through the wall: without bore-wall points the solve
        // closes them, so they are cut back out of the indicator (the extraction makes the bore
        // wall and stays closed).
        let (nodes, outcomes) = holes::cut_keep_open(&mut sol.chi, &sol.grid, &cfg.keep_open, cfg.wall_mm.unwrap_or(rep.wall_median_mm));
        rep.keep_open_cut_nodes = nodes;
        rep.keep_open_cut_sites = outcomes.iter().filter(|o| **o == holes::KeepOpenOutcome::Cut).count();
        kept_open_cut = cfg.keep_open.iter().zip(&outcomes).filter(|(_, o)| **o == holes::KeepOpenOutcome::Cut).map(|(s, _)| s.centre).collect();
        rep.keep_open_no_axis = outcomes.iter().filter(|o| **o == holes::KeepOpenOutcome::NoAxis).count();
        rep.keep_open_no_material = outcomes.iter().filter(|o| **o == holes::KeepOpenOutcome::NoMaterial).count();
    }
    rep.band_blocks = sol.grid.blocks.len();
    rep.unknowns = sol.grid.len();
    rep.cg_iterations = sol.iterations;
    rep.cg_coarse_iterations = sol.coarse_iterations;
    rep.cg_rel_residual = sol.rel_residual;
    {
        let (mut sw, mut sc) = (0f64, 0f64);
        for p in pts.iter().filter(|p| p.kind == PointKind::Measured) {
            sw += p.area as f64;
            sc += p.area as f64 * sol.grid.sample(&sol.chi, p.p) as f64;
        }
        rep.mean_chi_measured = (sc / sw.max(1e-12)) as f32;
    }
    lap(&mut rep, "solve");

    // ---- 5. extract and finish --------------------------------------------------------------
    rep.iso = cfg.iso;
    let (pos, tris) = extract::extract(&sol.grid, &sol.chi, cfg.iso);
    let inside_nodes = cfg.keep_inside_nodes.then(|| {
        let mut v = Vec::new();
        for (bi, b) in sol.grid.blocks.iter().enumerate() {
            for l in 0..poisson::BV {
                if sol.chi[bi * poisson::BV + l] > cfg.iso {
                    let (x, y, z) = ((l % 8) as i32, ((l / 8) % 8) as i32, (l / 64) as i32);
                    v.push([b.x * 8 + x, b.y * 8 + y, b.z * 8 + z]);
                }
            }
        }
        (sol.grid.origin, sol.grid.h, v)
    });
    rep.raw_triangles = tris.len();
    drop(sol);
    let (pos, tris, frag, voids) = topo::filter_components(pos, tris, cfg.min_component_fraction);
    rep.dropped_fragments = frag;
    rep.dropped_voids = voids;
    let (mut pos, mut tris, collapses) = cleanup::collapse_short_edges(pos, tris, cfg.sliver_edge_frac * cfg.cell_mm);
    rep.sliver_collapses = collapses;
    // Close the extract lap before the surgery: `lap` measures from the previous call, so pushing
    // the surgery before it would count the surgery time twice (once in "extract", once in its own
    // stage). The stage name is fixed so tools can key on it.
    lap(&mut rep, "extract");
    if let Some(sc) = &cfg.surgery {
        let measured: Vec<Vec3> = pts.iter().filter(|p| p.kind == PointKind::Measured).map(|p| p.p).collect();
        let keep_half_len = cfg.wall_mm.unwrap_or(rep.wall_median_mm).max(0.5) + holes::KEEP_OPEN_REACH_MM;
        let keep_margin = keep_open_margin(keep_cell_mm);
        rep.surgery = surgery::reduce_genus(&mut pos, &mut tris, &measured, &cfg.keep_open, keep_half_len, keep_margin, sc);
        lap(&mut rep, "surgery");
    }

    let mut origin = vertex_origins(&pos, &pts, cfg.origin_radius_mm);
    let mut refined = vec![false; pos.len()];
    if cfg.refine_radius_mm > 0.0 && !cfg.sharp_scans.is_empty() {
        let data: Vec<WorkPoint> =
            pts.iter().filter(|p| p.kind == PointKind::Measured && cfg.sharp_scans.contains(&p.scan)).copied().collect();
        let vn = vertex_normals(&pos, &tris);
        rep.refined_vertices = refine_to_data(&mut pos, &vn, &origin, &data, cfg.refine_radius_mm, 0.15, &mut refined);
    }
    if cfg.smooth_surface > 0 {
        let sm = crate::FeatureSmoother { iterations: cfg.smooth_surface, sigma_normal: cfg.smooth_surface_sigma, ..Default::default() };
        sm.smooth_positions(&mut pos, &tris);
    }
    if cfg.project_detail > 0.0 && cfg.project_max_mm > 0.0 && keep("solid: projection") {
        rep.projected_vertices = project_to_data(&mut pos, &tris, &origin, &pts, &sites, &refined, &rep.scan_noise, cfg);
    }
    let mut outcomes = std::mem::take(&mut rep.marker_outcomes);
    if cfg.markers.fair_mesh && !sites.is_empty() {
        let vn = vertex_normals(&pos, &tris);
        let mut inside = vec![false; pos.len()];
        let fills: Vec<Option<markers_fill::SiteSurface>> = outcomes.iter().map(|o| o.surface.clone()).collect();
        let fair = markers::fair_sites(&mut pos, &vn, &sites, Some(&fills), &cfg.markers, &mut inside);
        rep.sites_faired = fair.iter().filter(|f| f.status == "faired").count();
        for (o, f) in outcomes.iter_mut().zip(fair) {
            o.fair = Some(f);
        }
        for (o, ins) in origin.iter_mut().zip(&inside) {
            if *ins {
                *o = VertexOrigin::MarkerFill;
            }
        }
    }
    rep.marker_outcomes = outcomes;
    rep.marker_sites = sites;
    let mask: Vec<bool> = origin.iter().map(|o| matches!(o, VertexOrigin::Completed | VertexOrigin::HoleFill)).collect();
    taubin_masked(&mut pos, &tris, &mask, cfg.smooth_completed, 0.5);
    let (before, after) = cleanup::repair(&mut pos, &tris, cfg.repair_rounds);
    rep.defects_before = before;
    rep.defects_after = after;
    lap(&mut rep, "finish");

    let (mut topology, labels) = topo::analyze_labelled(&pos, &tris);
    topo::count_kept_open(&mut topology, &pos, &labels, &kept_open_cut);
    rep.topology = topology;
    for o in &origin {
        rep.origin_counts[*o as usize] += 1;
    }
    let vertices: Vec<Point3D> = pos
        .iter()
        .zip(&origin)
        .map(|(p, o)| Point3D { position: p.to_array(), normal: [0.0, 0.0, 1.0], color: o.color(), confidence: 1.0 })
        .collect();
    let triangles = tris.iter().map(|t| Triangle::new(t[0], t[1], t[2])).collect();
    let mut mesh = Mesh::from_geometry(vertices, triangles);
    mesh.recompute_normals();
    lap(&mut rep, "topology");

    let samples = pts.iter().map(WorkPoint::sample).collect();
    Solid { mesh, vertex_origin: origin, report: rep, samples, inside_nodes }
}
