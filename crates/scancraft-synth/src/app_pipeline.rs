//! The app's Import Scan, Isolate, Merge, Reconstruct and Make Solid on library calls, with the
//! app's default settings, so a synthetic scene can be run the way the app runs it without
//! building the app (which is a binary crate with a GPU interface).
//!
//! Every step names the app code it copies. When the app changes, change this too:
//!
//! | Step | App code |
//! | --- | --- |
//! | import a PLY and its `marker_framework.mkf` | `apps/scancraft/src/imports.rs::read_scan`, `markers_beside`; `project.rs::PassMarker::from_revo` |
//! | object isolation (`whole_scene: false`) | `isolation.rs::segment`, `from_segmentation` (200 points / 5 %) |
//! | Plane Cut at its automatic placement ([`plane_cut`]) | `plane_cut.rs::find_start` (`find_table`, up +Z, 400 k sample), `find_start`'s safety net (`scancraft_fusion::cut_deletes_its_body`), `keep_above` |
//! | isolation after the cut ([`isolate_after_cut`]) | `isolation.rs::segment` with a table (`segment_on_table`), `from_segmentation` |
//! | an imported pass's surfels (count 2) | `project.rs::PassSource::surfels`, `FIXED_OBSERVATIONS` |
//! | listed markers on the surface | `app_project.rs::markers_on_surface`, `placed_markers` (3 mm, radius >= 2 mm) |
//! | Merge | `app_project.rs::merge_passes` (pitch 0.5 mm of `AccuracyPreset::Standard`, outliers 12 / 3.0) |
//! | Reconstruct | `app.rs`, `Tool::Reconstruct` (cell 0.7, detail 3, smoother 4 / keep edges 0.7, marker fairing) |
//! | Make Solid | `app.rs::SolidJob::from_settings`, `make_solid`; `app_project.rs::solid_points` (cell 0.4, markers removed) |
//! | Auto Align (alignment check) | `app_project.rs::align_auto` (`align_robust` against the placed passes) |
//!
//! Imported passes all weigh 2.0 (`default_weight` of the default light source), so Make Solid
//! gets no scan priority and `sharp_top` does not apply. Passes ScanCraft captured itself
//! ([`PassData::capture`]) get what the app chooses for them, by [`app_settings`]:
//!
//! | Setting | App code |
//! | --- | --- |
//! | Reconstruct's cell and smoothing steps | `app.rs::mesh_detail_defaults` ([`mesh_detail_defaults`]) |
//! | Merge's pitch | `app_clean.rs::merge_pitch_mm` ([`merge_pitch_mm`]) |
//! | Merge's weights | `project.rs::default_weight` ([`default_weight`]) |
//! | observations per point | `project.rs::PassSource::surfels` (a captured pass's own counts) |
//! | Make Solid's scan priority, anchor | `app_project.rs::solid_points`, `app.rs::make_solid` |

use std::path::Path;
use std::time::Instant;

use glam::{DVec3, Quat, Vec3};
use scancraft_align::{MergeConfig, MergeInput, MergeResult, Oriented, PassCloud, Plane};
use scancraft_core::{Mesh, Point3D, PointCloud, Transform};
use scancraft_driver::{AccuracyPreset, LightSource};
use scancraft_fusion::{find_table, segment_object_checked, segment_on_table_with_margin, KnownTable, SegmentConfig, SegmentLabel, TableFit, Unsure};
use scancraft_mesh::solid::markers::{Marker, MarkerSource};
use scancraft_mesh::{FeatureSmoother, Mesher, PrepareConfig, PrepareReport, Solid, SolidConfig, SolidPoint, SurfaceConfig};

use crate::scan::scan_pass;
use crate::scene::{CaptureSpec, Scene};
use crate::sdf::Rigid;
use crate::write::Truth;

/// The app's defaults (`apps/scancraft/src/app.rs`, `impl Default for Settings`).
pub mod defaults {
    pub const MC_CELL_MM: f32 = 0.7;
    pub const MESH_SMOOTHNESS: f32 = 3.0;
    pub const MESH_AUTO_SMOOTH: usize = 4;
    pub const SMOOTH_KEEP_EDGES: f32 = 0.7;
    pub const SOLID_CELL_MM: f32 = 0.4;
    /// `AccuracyPreset::Standard.point_pitch_mm()`: imported passes have no scan settings.
    pub const MERGE_PITCH_MM: f32 = 0.5;
    pub const MERGE_SIGMA: f32 = 3.0;
    /// `project.rs::FIXED_OBSERVATIONS`.
    pub const FIXED_OBSERVATIONS: u32 = 2;
    /// `app_project.rs::MARKER_ON_SURFACE_MM`, `MIN_STICKER_RADIUS_MM`.
    pub const MARKER_ON_SURFACE_MM: f32 = 3.0;
    pub const MIN_STICKER_RADIUS_MM: f32 = 2.0;
    /// `isolation.rs::MIN_OBJECT_POINTS`, `MIN_OBJECT_SHARE`.
    pub const MIN_OBJECT_POINTS: usize = 200;
    pub const MIN_OBJECT_SHARE: f32 = 0.05;
}

/// A listed marker of a pass, pass frame (`project.rs::PassMarker`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PassMarker {
    pub centre: Vec3,
    pub normal: Option<Vec3>,
    pub radius_mm: Option<f32>,
}

impl PassMarker {
    pub fn from_revo(m: &scancraft_io::RevoMarker) -> Self {
        let normal = Vec3::from_array(m.normal.map(|v| v as f32)).normalize_or_zero();
        PassMarker { centre: Vec3::from_array(m.centre.map(|v| v as f32)), normal: (normal != Vec3::ZERO).then_some(normal), radius_mm: (m.radius_mm > 0.0).then_some(m.radius_mm) }
    }
}

/// One imported pass: its points in its own frame, its marker list and the true pose.
#[derive(Debug, Clone)]
pub struct PassData {
    pub id: usize,
    pub name: String,
    pub points: Vec<Point3D>,
    /// Per point (0 part, 1 sticker, 2 table, 3 stray), when known.
    pub labels: Option<Vec<u8>>,
    pub markers: Vec<PassMarker>,
    pub pass_to_part: Rigid,
    /// How ScanCraft captured the pass; `None`: an imported scan.
    pub capture: Option<CaptureSpec>,
}

impl PassData {
    /// Observations of a point: a captured pass's own count (the PLY's `quality`), a fixed one
    /// for an imported pass.
    fn observations(&self, q: &Point3D) -> u32 {
        match self.capture {
            Some(_) => q.confidence.round().max(1.0) as u32,
            None => defaults::FIXED_OBSERVATIONS,
        }
    }
}

/// `app.rs::mesh_detail_defaults`: Reconstruct's triangle size (mm) and smoothing steps.
pub fn mesh_detail_defaults(configs: impl IntoIterator<Item = (LightSource, AccuracyPreset)>) -> (f32, usize) {
    let (mut any, mut all) = (false, true);
    for (light, accuracy) in configs {
        any = true;
        all &= matches!(light, LightSource::CrossLines | LightSource::SingleLine) && accuracy == AccuracyPreset::HighDetail;
    }
    if any && all {
        (0.35, 2)
    } else {
        (defaults::MC_CELL_MM, defaults::MESH_AUTO_SMOOTH)
    }
}

/// `project.rs::default_weight`: Merge weight of a light source.
pub fn default_weight(light: LightSource) -> f32 {
    match light {
        LightSource::CrossLines | LightSource::SingleLine => 3.0,
        LightSource::FullFieldHd | LightSource::Turntable => 2.0,
        LightSource::HybridHd | LightSource::ParallelLines => 1.5,
        LightSource::VcselRapid => 1.0,
    }
}

/// `app_clean.rs::merge_pitch_mm`: the finest pitch of the captured passes; the default scan
/// setting's when there are only imports.
pub fn merge_pitch_mm(captured: impl IntoIterator<Item = AccuracyPreset>) -> f32 {
    captured.into_iter().map(|a| a.point_pitch_mm()).reduce(f32::min).unwrap_or(defaults::MERGE_PITCH_MM)
}

/// What the app sets for these passes until the user changes it.
#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct AppSettings {
    /// Reconstruct's triangle size and "Then smooth" steps.
    pub cell_mm: f32,
    pub smooth_steps: usize,
    pub merge_pitch_mm: f32,
    /// Merge weight per pass, in pass order.
    pub merge_weights: Vec<f32>,
    /// Make Solid: scans (from 1, in pass order) from the most trusted down; `None` with equal weights.
    pub scan_priority: Option<Vec<u8>>,
    /// Make Solid: the scan that never moves in the offset correction; `None`: the library's choice.
    pub anchor_scan: Option<u8>,
}

impl AppSettings {
    /// What this module always used for imported passes: the app's settings for them, and no anchor
    /// (the library then takes the lowest scan id, which is the reference pass the app names).
    pub fn imports(passes: usize) -> Self {
        AppSettings {
            cell_mm: defaults::MC_CELL_MM,
            smooth_steps: defaults::MESH_AUTO_SMOOTH,
            merge_pitch_mm: defaults::MERGE_PITCH_MM,
            merge_weights: vec![2.0; passes],
            scan_priority: None,
            anchor_scan: None,
        }
    }
}

/// The settings the app chooses for `passes` (pass 1 is the reference).
pub fn app_settings(passes: &[PassData]) -> AppSettings {
    // An imported pass carries the default scan settings (`ScanConfig::default`).
    let default = scancraft_driver::ScanConfig::default();
    let config = |p: &PassData| p.capture.as_ref().map_or((default.light, default.accuracy), |c| (c.light, c.accuracy));
    let (cell_mm, smooth_steps) = mesh_detail_defaults(passes.iter().map(config));
    let merge_weights: Vec<f32> = passes.iter().map(|p| default_weight(config(p).0)).collect();
    let scan_priority = merge_weights.iter().any(|w| (w - merge_weights[0]).abs() > 1e-6).then(|| {
        let mut order: Vec<(u8, f32)> = merge_weights.iter().enumerate().map(|(i, w)| (scan_id(i), *w)).collect();
        order.sort_by(|a, b| b.1.total_cmp(&a.1));
        order.into_iter().map(|o| o.0).collect()
    });
    AppSettings {
        cell_mm,
        smooth_steps,
        merge_pitch_mm: merge_pitch_mm(passes.iter().filter_map(|p| p.capture.as_ref()).map(|c| c.accuracy)),
        merge_weights,
        scan_priority,
        anchor_scan: (!passes.is_empty()).then_some(1),
    }
}

/// Scan id of the pass at `index` (`solid_input`): from 1, in pass order.
fn scan_id(index: usize) -> u8 {
    (index + 1).min(255) as u8
}

/// Imports every pass of a generated scene as Import Scan does.
pub fn load_passes(scene_dir: &Path, truth: &Truth) -> Result<Vec<PassData>, String> {
    truth
        .passes
        .iter()
        .map(|p| {
            let path = scene_dir.join(&p.cloud);
            let scan = scancraft_io::import_scan(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            let all = scan.to_point_cloud().points;
            let finite: Vec<bool> = all.iter().map(|q| q.position.iter().all(|v| v.is_finite())).collect();
            let points: Vec<Point3D> = all.into_iter().zip(&finite).filter(|(_, f)| **f).map(|(q, _)| q).collect();
            let labels = std::fs::read(scene_dir.join(&p.labels)).ok().filter(|l| l.len() == finite.len()).map(|l| l.into_iter().zip(&finite).filter(|(_, f)| **f).map(|(l, _)| l).collect());
            let markers = match scancraft_io::marker_framework_beside(&path) {
                Some(mkf) => scancraft_io::read_marker_framework(&mkf).map_err(|e| e.to_string())?.iter().map(PassMarker::from_revo).collect(),
                None => Vec::new(),
            };
            Ok(PassData { id: p.id, name: p.name.clone(), points, labels, markers, pass_to_part: p.pass_to_part, capture: p.spec.capture.clone() })
        })
        .collect()
}

/// Scans `scene` in memory: the same points and marker lists [`crate::write::generate`] writes.
pub fn scan_in_memory(scene: &Scene) -> Vec<PassData> {
    scene
        .passes
        .iter()
        .enumerate()
        .map(|(i, spec)| {
            let scan = scan_pass(scene, i);
            let pose = spec.scan_pose;
            let points = scan
                .points
                .iter()
                .map(|p| Point3D {
                    position: pose.apply(p.pos).as_vec3().to_array(),
                    normal: pose.apply_dir(p.normal).normalize_or_zero().as_vec3().to_array(),
                    color: scancraft_core::ColorRgba::new(176, 176, 170, 255),
                    confidence: p.hits as f32,
                })
                .collect();
            let labels = scan
                .points
                .iter()
                .map(|p| crate::write::label(p.kind, scene))
                .collect();
            let markers = scan
                .listed
                .iter()
                .map(|m| {
                    let n = pose.apply_dir(m.normal).normalize().as_vec3();
                    PassMarker { centre: pose.apply(m.centre).as_vec3(), normal: Some(n), radius_mm: (m.radius_mm > 0.0).then_some(m.radius_mm) }
                })
                .collect();
            PassData { id: i + 1, name: spec.name.clone(), points, labels: Some(labels), markers, pass_to_part: spec.scan_pose.inverse(), capture: spec.capture.clone() }
        })
        .collect()
}

/// `Rigid` (f64) as the app's `Transform`.
pub fn to_transform(r: &Rigid) -> Transform {
    let q = r.quat();
    Transform { translation: DVec3::from_array(r.translation).as_vec3(), rotation: Quat::from_xyzw(q.x as f32, q.y as f32, q.z as f32, q.w as f32).normalize(), scale: Vec3::ONE }
}

/// A pass's object isolation (`isolation.rs::ObjectMask`).
#[derive(Debug, Clone)]
pub struct Isolation {
    pub object: Vec<bool>,
    pub support: Option<Plane>,
    pub kept: usize,
    /// Nothing could be told apart: everything is kept.
    pub fallback: bool,
    pub seconds: f64,
}

/// Isolates a pass's object as the app does on import (`isolation::segment`).
pub fn isolate(points: &[Point3D]) -> Isolation {
    isolate_checked(points).0
}

/// [`isolate`], and whether the choice is unsure (`isolation.rs::ObjectMask::unsure`; `None` when
/// everything is kept because no object could be told apart).
pub fn isolate_checked(points: &[Point3D]) -> (Isolation, Option<Unsure>) {
    let t0 = Instant::now();
    let positions: Vec<Vec3> = points.iter().map(|p| Vec3::from(p.position)).collect();
    let normals: Vec<Vec3> = points.iter().map(|p| Vec3::from(p.normal).normalize_or_zero()).collect();
    let checked = segment_object_checked(&positions, Some(&normals), &SegmentConfig::default(), None, None);
    let seg = checked.segmentation;
    let object: Vec<bool> = seg.labels.iter().map(|l| *l == SegmentLabel::Object).collect();
    let kept = object.iter().filter(|o| **o).count();
    let seconds = t0.elapsed().as_secs_f64();
    if kept < defaults::MIN_OBJECT_POINTS || (kept as f32) < defaults::MIN_OBJECT_SHARE * object.len() as f32 {
        return (Isolation { object: vec![true; points.len()], support: None, kept: points.len(), fallback: true, seconds }, None);
    }
    // `isolation.rs::from_segmentation`: a doubtful plane that would take most of the pass keeps it whole.
    if scancraft_fusion::whole_by_default(checked.unsure, kept, object.len()) {
        return (Isolation { object: vec![true; points.len()], support: None, kept: points.len(), fallback: false, seconds }, checked.unsure);
    }
    (Isolation { object, support: seg.support.map(|s| Plane::through(s.point, s.normal)), kept, fallback: false, seconds }, checked.unsure)
}

/// The automatic Plane Cut of a pass shown at the identity (an imported, unplaced pass).
#[derive(Debug, Clone)]
pub struct PlaneCut {
    /// The table found, `None` when there was none (the plane then starts at the grid).
    pub fit: Option<TableFit>,
    /// The cut as it is remembered: plane, margin, footprint centre.
    pub table: KnownTable,
    /// Per point: above the cut (kept).
    pub kept: Vec<bool>,
    /// The safety net (`plane_cut.rs::find_start`): the table found would delete most of the
    /// scan and most of that lies clearly below the plane, so the app starts at the grid instead.
    pub face_not_table: bool,
    pub seconds: f64,
}

/// `plane_cut.rs::SAMPLE_POINTS`: points the table search looks at.
pub const PLANE_CUT_SAMPLE: usize = 400_000;

/// The app's Plane Cut with its automatic placement and `margin_mm` (`plane_cut.rs::find_start`
/// and `keep_above`): the table found with an up hint of +Z on a stride sample, else the grid
/// (z = lowest point, normal +Z); every point below `margin_mm` above it goes.
pub fn plane_cut(points: &[Point3D], margin_mm: f32) -> PlaneCut {
    let t0 = Instant::now();
    let stride = (points.len() / PLANE_CUT_SAMPLE).max(1);
    let sample: Vec<&Point3D> = points.iter().step_by(stride).collect();
    let positions: Vec<Vec3> = sample.iter().map(|p| Vec3::from(p.position)).collect();
    let normals: Vec<Vec3> = sample.iter().map(|p| Vec3::from(p.normal).normalize_or_zero()).collect();
    let found = find_table(&positions, Some(&normals), &SegmentConfig::default(), Some(Vec3::Z));
    // The safety net (`plane_cut.rs::start`): a flat face whose body widens below it is no table.
    let face_not_table = found.is_some_and(|f| scancraft_fusion::cut_deletes_its_body(&positions, Some(&normals), &f.plane, margin_mm));
    let fit = found.filter(|_| !face_not_table);
    let plane = fit.map(|f| f.plane).unwrap_or_else(|| {
        let low = positions.iter().filter(|p| p.is_finite()).map(|p| p.z).fold(f32::INFINITY, f32::min);
        let c = positions.iter().filter(|p| p.is_finite()).sum::<Vec3>() / positions.len().max(1) as f32;
        scancraft_fusion::SupportPlane { point: Vec3::new(c.x, c.y, low), normal: Vec3::Z }
    });
    let table = KnownTable::around(plane, margin_mm, positions.iter().copied());
    let kept = points.iter().map(|p| table.plane.height_of(Vec3::from(p.position)) >= margin_mm).collect();
    PlaneCut { fit, table, kept, face_not_table, seconds: t0.elapsed().as_secs_f64() }
}

/// Isolation of what the cut kept (`isolation.rs::segment` with the pass's table cut), as a mask
/// over all of the pass's points: the cut's object, or (fallback) everything the cut kept.
/// Also the winner's score over the runner-up's.
pub fn isolate_after_cut(points: &[Point3D], cut: &PlaneCut) -> (Isolation, f32) {
    let t0 = Instant::now();
    let index: Vec<usize> = (0..points.len()).filter(|&i| cut.kept[i]).collect();
    let positions: Vec<Vec3> = index.iter().map(|&i| Vec3::from(points[i].position)).collect();
    let normals: Vec<Vec3> = index.iter().map(|&i| Vec3::from(points[i].normal).normalize_or_zero()).collect();
    let (seg, margin) = segment_on_table_with_margin(&positions, Some(&normals), &SegmentConfig::default(), None, &cut.table);
    let kept = seg.labels.iter().filter(|l| **l == SegmentLabel::Object).count();
    let mut object = vec![false; points.len()];
    let fallback = kept < defaults::MIN_OBJECT_POINTS || (kept as f32) < defaults::MIN_OBJECT_SHARE * index.len() as f32;
    for (k, &i) in index.iter().enumerate() {
        object[i] = fallback || seg.labels[k] == SegmentLabel::Object;
    }
    let kept = object.iter().filter(|o| **o).count();
    let support = Some(Plane::through(cut.table.plane.point, cut.table.plane.normal));
    (Isolation { object, support, kept, fallback, seconds: t0.elapsed().as_secs_f64() }, margin)
}

/// A pass placed in the project: its object surfels (pass frame), pose and markers.
#[derive(Debug, Clone)]
pub struct Placed {
    /// Scan id from 1, in pass order (`solid_input`).
    pub scan: u8,
    pub transform: Transform,
    /// (position, unit normal, observations) of the object's points, pass frame.
    pub surfels: Vec<(Vec3, Vec3, u32)>,
    pub markers: Vec<PassMarker>,
    /// Labels of the kept surfels, when known.
    pub labels: Option<Vec<u8>>,
    pub support: Option<Plane>,
}

/// The passes placed with `poses` (project <- pass) and isolated unless `whole_scene`.
pub fn place(passes: &[PassData], isolations: &[Isolation], poses: &[Transform], whole_scene: bool) -> Vec<Placed> {
    passes
        .iter()
        .zip(isolations)
        .zip(poses)
        .enumerate()
        .map(|(i, ((p, iso), t))| {
            let keep = |k: usize| whole_scene || iso.object[k];
            let surfels = p.points.iter().enumerate().filter(|(k, _)| keep(*k)).map(|(_, q)| (Vec3::from(q.position), Vec3::from(q.normal).normalize_or_zero(), p.observations(q))).collect();
            let labels = p.labels.as_ref().map(|l| l.iter().enumerate().filter(|(k, _)| keep(*k)).map(|(_, v)| *v).collect());
            Placed { scan: scan_id(i), transform: *t, surfels, markers: p.markers.clone(), labels, support: if whole_scene { None } else { iso.support } }
        })
        .collect()
}

/// `app_project.rs::markers_on_surface` as it will be once the app calls
/// [`scancraft_mesh::solid::marker_sites`] (until then the app has the 3 mm rule only, see
/// `docs/reports/2026-11-29-marker-sites.md`): a listed
/// marker is a site when a point lies within 3 mm of it or it sits in a round cut-out of about a
/// sticker's size (Revo's Fused export). `OLD_THREE_MM_RULE=1` in the environment gives the app's
/// earlier rule (3 mm only) for before / after runs.
pub fn markers_on_surface(map: &[PassMarker], surfels: impl Iterator<Item = (Vec3, Vec3)>) -> Vec<Option<Vec3>> {
    let listed: Vec<scancraft_mesh::solid::ListedMarker> = map.iter().map(|m| scancraft_mesh::solid::ListedMarker { centre: m.centre, normal: m.normal, radius_mm: m.radius_mm }).collect();
    if std::env::var_os("OLD_THREE_MM_RULE").is_some() {
        return markers_within_3mm(map, surfels);
    }
    scancraft_mesh::solid::marker_sites(&listed, surfels)
}

/// The app's rule before cut-outs were recognised (kept for before / after runs).
fn markers_within_3mm(map: &[PassMarker], surfels: impl Iterator<Item = (Vec3, Vec3)>) -> Vec<Option<Vec3>> {
    use std::collections::HashMap;
    let r = defaults::MARKER_ON_SURFACE_MM;
    let cell = |p: Vec3| (p / r).floor().as_ivec3();
    let mut cells: HashMap<glam::IVec3, Vec<usize>> = HashMap::new();
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for (k, m) in map.iter().enumerate().filter(|(_, m)| m.centre.is_finite()) {
        let c = cell(m.centre);
        for d in (-1..=1).flat_map(|x| (-1..=1).flat_map(move |y| (-1..=1).map(move |z| glam::IVec3::new(x, y, z)))) {
            cells.entry(c + d).or_default().push(k);
        }
        lo = lo.min(m.centre - r);
        hi = hi.max(m.centre + r);
    }
    let mut near = vec![false; map.len()];
    let mut normal_sum = vec![Vec3::ZERO; map.len()];
    if !cells.is_empty() {
        for (p, n) in surfels.filter(|(p, _)| p.cmpge(lo).all() && p.cmple(hi).all()) {
            for &k in cells.get(&cell(p)).into_iter().flatten() {
                if p.distance_squared(map[k].centre) < r * r {
                    near[k] = true;
                    normal_sum[k] += n;
                }
            }
        }
    }
    map.iter()
        .zip(near.into_iter().zip(normal_sum))
        .map(|(m, (near, sum))| {
            let n = m.normal.unwrap_or(sum);
            let sticker = m.radius_mm.is_none_or(|r| !(r > 0.0 && r < defaults::MIN_STICKER_RADIUS_MM));
            (near && sticker && m.centre.is_finite() && n.is_finite() && n.length() > 1e-3).then_some(n)
        })
        .collect()
}

/// `app_project.rs::placed_markers`: a pass's listed markers on its kept surface, project frame.
pub fn placed_markers(p: &Placed) -> Vec<Marker> {
    let m = p.transform.to_mat4();
    let normals = markers_on_surface(&p.markers, p.surfels.iter().map(|s| (s.0, s.1)));
    p.markers
        .iter()
        .zip(normals)
        .enumerate()
        .filter_map(|(k, (marker, n))| {
            Some(Marker {
                id: format!("S{}-M{k}", p.scan),
                center: m.transform_point3(marker.centre),
                normal: (p.transform.rotation * n?).normalize(),
                scan: Some(p.scan),
                source: MarkerSource::List,
                radius_mm: marker.radius_mm.unwrap_or(0.0),
                score: 0.0,
            })
        })
        .collect()
}

/// The listed markers Reconstruct and Make Solid remove (`listed_markers`).
pub fn listed_markers(placed: &[Placed]) -> Vec<Marker> {
    placed.iter().filter(|p| !p.markers.is_empty()).flat_map(placed_markers).collect()
}

/// Merge (`merge_passes`): the placed passes into one cloud, project frame.
pub fn merge(placed: &[Placed]) -> MergeResult {
    merge_with(placed, &AppSettings::imports(placed.len()))
}

/// [`merge`] at the app's pitch and weights for the passes.
pub fn merge_with(placed: &[Placed], settings: &AppSettings) -> MergeResult {
    merge_sigma(placed, settings, defaults::MERGE_SIGMA)
}

/// [`merge_with`] with another limit for Merge's statistical outliers (standard deviations;
/// infinite = none removed), to measure what that step costs.
pub fn merge_sigma(placed: &[Placed], settings: &AppSettings, sigma: f32) -> MergeResult {
    let config = MergeConfig { pitch_mm: settings.merge_pitch_mm, outliers: Some((12, sigma)), ..MergeConfig::default() };
    let inputs: Vec<MergeInput> = placed
        .iter()
        .zip(&settings.merge_weights)
        .map(|(p, weight)| {
            let m = p.transform.to_mat4();
            MergeInput { points: p.surfels.iter().map(|(q, n, c)| (m.transform_point3(*q), (p.transform.rotation * *n).normalize_or_zero(), *c)).collect(), weight: *weight }
        })
        .collect();
    scancraft_align::merge(&inputs, &config)
}

/// Reconstruct's result.
pub struct Reconstructed {
    pub mesh: Mesh,
    pub prepared: PointCloud,
    pub prepare: PrepareReport,
    pub point_spacing_mm: f32,
    pub support_radius_mm: f32,
    pub seconds_prepare: f64,
    pub seconds_mesh: f64,
    pub seconds_smooth_fair: f64,
}

/// `Tool::Reconstruct` on `input` (the merged model) with the listed `markers`.
pub fn reconstruct(input: &PointCloud, markers: &[Marker]) -> Reconstructed {
    reconstruct_with_detail(input, markers, defaults::MESH_SMOOTHNESS)
}

/// [`reconstruct`] with another support radius (`detail`, in point spacings; the app's is
/// [`defaults::MESH_SMOOTHNESS`]).
pub fn reconstruct_with_detail(input: &PointCloud, markers: &[Marker], detail: f32) -> Reconstructed {
    reconstruct_with(input, markers, detail, &AppSettings::imports(0))
}

/// [`reconstruct_with_detail`] at the app's triangle size and smoothing for the passes.
pub fn reconstruct_with(input: &PointCloud, markers: &[Marker], detail: f32, settings: &AppSettings) -> Reconstructed {
    let config = SurfaceConfig { cell_mm: settings.cell_mm, detail, ..Default::default() };
    let keep = defaults::SMOOTH_KEEP_EDGES.clamp(0.0, 1.0);
    let smoother = FeatureSmoother { iterations: settings.smooth_steps, sigma_normal: 1.2 + (0.22 - 1.2) * keep, ..Default::default() };
    let prepare = PrepareConfig { suppress_artefacts: true, remove_markers: true, ..Default::default() };
    let t0 = Instant::now();
    let (cloud, prep) = scancraft_mesh::prepare_points(input, markers, &prepare);
    let seconds_prepare = t0.elapsed().as_secs_f64();
    let t1 = Instant::now();
    let (mut mesh, stats) = Mesher::reconstruct_with_stats(&cloud, &config);
    let seconds_mesh = t1.elapsed().as_secs_f64();
    let t2 = Instant::now();
    if !mesh.triangles.is_empty() {
        smoother.smooth(&mut mesh);
        if !prep.marker_sites.is_empty() {
            scancraft_mesh::solid::fair_marker_sites_on_fills(&mut mesh, &prep.marker_sites, &prep.marker_outcomes, &prepare.markers);
        }
    }
    Reconstructed {
        mesh,
        prepared: cloud,
        prepare: prep,
        point_spacing_mm: stats.point_spacing_mm,
        support_radius_mm: stats.support_radius_mm,
        seconds_prepare,
        seconds_mesh,
        seconds_smooth_fair: t2.elapsed().as_secs_f64(),
    }
}

/// Reconstruct's mesher and smoothing on an already prepared cloud (`Reconstructed::prepared`):
/// the app's mesh without the marker-site fairing (which moves vertices only, so the topology is
/// the app's).
pub fn mesh_prepared(cloud: &PointCloud, detail: f32) -> Mesh {
    let config = SurfaceConfig { cell_mm: defaults::MC_CELL_MM, detail, ..Default::default() };
    let keep = defaults::SMOOTH_KEEP_EDGES.clamp(0.0, 1.0);
    let smoother = FeatureSmoother { iterations: defaults::MESH_AUTO_SMOOTH, sigma_normal: 1.2 + (0.22 - 1.2) * keep, ..Default::default() };
    let (mut mesh, _) = Mesher::reconstruct_with_stats(cloud, &config);
    if !mesh.triangles.is_empty() {
        smoother.smooth(&mut mesh);
    }
    mesh
}

/// `SCANCRAFT_SOLID_SURGERY` follows the app's default (off): the surgery runs only for the
/// documented value `1`, so a typo or a word such as `false` cannot switch it on unnoticed.
/// Commits from e803f6c up to the change back to off ran it by default (tools/eval/README.md).
fn env_surgery_on(value: Option<&str>) -> bool {
    value == Some("1")
}

/// Make Solid with the default settings (`SolidJob::from_settings`, `make_solid`, `solid_points`).
pub fn make_solid(placed: &[Placed]) -> Result<Solid, String> {
    make_solid_with(placed, &AppSettings::imports(placed.len()))
}

/// [`make_solid`] with the app's scan priority and anchor for the passes.
pub fn make_solid_with(placed: &[Placed], settings: &AppSettings) -> Result<Solid, String> {
    // Like the app, no handle surgery by default (`Settings::solid_close_tunnels` is off: it can
    // close real one-sided holes), so every evaluation measures what a user gets.
    // `SCANCRAFT_SOLID_SURGERY=1` turns it on to measure the surgery; `commit.txt` does not record
    // the setting (tools/eval/README.md, "A baseline once per chain").
    let surgery = env_surgery_on(std::env::var("SCANCRAFT_SOLID_SURGERY").ok().as_deref())
        .then(Default::default);
    let config = SolidConfig { cell_mm: defaults::SOLID_CELL_MM, detect: Some(Default::default()), surgery, scan_priority: settings.scan_priority.clone().unwrap_or_default(), anchor_scan: settings.anchor_scan, ..Default::default() };
    let ok = |p: Vec3, n: Vec3| p.is_finite() && n.is_finite() && n.length() > 1e-3;
    let mut points = Vec::new();
    let mut markers = Vec::new();
    for p in placed {
        markers.extend(placed_markers(p));
        let m = p.transform.to_mat4();
        points.extend(
            p.surfels
                .iter()
                .map(|(q, n, _)| (m.transform_point3(*q), (p.transform.rotation * *n).normalize_or_zero()))
                .filter(|(q, n)| ok(*q, *n))
                .map(|(position, normal)| SolidPoint { position, normal, scan: p.scan }),
        );
    }
    if points.len() < 100 {
        return Err("Make Solid needs points with normals".into());
    }
    let solid = scancraft_mesh::build_solid(&points, &markers, &config);
    if solid.mesh.triangles.is_empty() {
        return Err("No solid could be built from these points".into());
    }
    Ok(solid)
}

/// Auto Align of pass `moving` against the reference pass `reference` placed at `reference_pose`
/// (`align_auto` with one placed pass: the project model keeps that pass's table plane).
pub fn auto_align(moving: &Placed, reference: &Placed) -> Result<(Transform, f32), String> {
    let r = auto_align_full(moving, reference)?;
    Ok((r.transform(), r.best.alignment.quality.rmse_mm))
}

/// The (moving, target) clouds [`auto_align_full`] aligns: the moving pass in its own frame, the
/// reference placed at its pose.
pub fn align_clouds(moving: &Placed, reference: &Placed) -> (PassCloud, PassCloud) {
    let cloud = |p: &Placed| PassCloud { points: p.surfels.iter().map(|s| (s.0, s.1)).collect::<Vec<Oriented>>(), views: Vec::new(), support: p.support };
    (cloud(moving), scancraft_align::quality::moved(&cloud(reference), &reference.transform))
}

/// [`auto_align`] with everything `align_robust` reports (candidates, ambiguity).
pub fn auto_align_full(moving: &Placed, reference: &Placed) -> Result<scancraft_align::RobustAlignment, String> {
    let (source, target) = align_clouds(moving, reference);
    scancraft_align::align_robust(&source, &target, &scancraft_align::RobustConfig::default()).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_surgery_switch_follows_the_app_and_is_off_unless_asked_for() {
        // The app runs no surgery by default, so the evaluation does not either; only the
        // documented `1` turns it on for the on/off comparison.
        for off in [None, Some(""), Some("0"), Some("false"), Some("off"), Some("true"), Some(" 1")] {
            assert!(!env_surgery_on(off), "{off:?} switched the surgery on");
        }
        assert!(env_surgery_on(Some("1")));
    }

    fn captured(id: usize, light: LightSource, accuracy: AccuracyPreset) -> PassData {
        let mut p = imported(id);
        p.capture = Some(CaptureSpec { light, accuracy, ..CaptureSpec::laser_high_detail() });
        p
    }

    fn imported(id: usize) -> PassData {
        PassData { id, name: format!("pass {id}"), points: Vec::new(), labels: None, markers: Vec::new(), pass_to_part: Rigid::IDENTITY, capture: None }
    }

    #[test]
    fn captured_passes_get_the_settings_the_app_chooses() {
        use AccuracyPreset::{HighDetail, Standard};
        use LightSource::{CrossLines, FullFieldHd, SingleLine};
        let chosen = |passes: &[PassData]| {
            let s = app_settings(passes);
            (s.cell_mm, s.smooth_steps, s.merge_pitch_mm)
        };
        for light in [CrossLines, SingleLine] {
            assert_eq!(chosen(&[captured(1, light, HighDetail), captured(2, light, HighDetail)]), (0.35, 2, 0.3));
            assert_eq!(chosen(&[captured(1, light, Standard)]), (0.7, 4, 0.5));
        }
        assert_eq!(chosen(&[captured(1, FullFieldHd, Standard)]), (0.7, 4, 0.5));
        assert_eq!(chosen(&[imported(1), imported(2)]), (0.7, 4, 0.5));
        // A mix: the finest pitch, the coarse mesh, the laser pass trusted most wherever it stands.
        let mixed = app_settings(&[captured(1, FullFieldHd, Standard), captured(2, CrossLines, HighDetail)]);
        assert_eq!((mixed.cell_mm, mixed.smooth_steps, mixed.merge_pitch_mm), (0.7, 4, 0.3));
        assert_eq!(mixed.merge_weights, [2.0, 3.0]);
        assert_eq!(mixed.scan_priority, Some(vec![2, 1]));
        assert_eq!(mixed.anchor_scan, Some(1), "pass 1 is the reference");
        // Equal weights: no priority. Imports: what this module always used, and the anchor by name.
        assert_eq!(app_settings(&[captured(1, CrossLines, HighDetail), captured(2, SingleLine, Standard)]).scan_priority, None);
        assert_eq!(app_settings(&[imported(1), imported(2)]), AppSettings { anchor_scan: Some(1), ..AppSettings::imports(2) });
        // An imported pass next to a captured one does not set the pitch.
        assert_eq!(app_settings(&[imported(1), captured(2, CrossLines, HighDetail)]).merge_pitch_mm, 0.3);
    }

    /// The text between the braces of `fn name` in `source`, without white space.
    fn body(source: &str, name: &str) -> String {
        let from = source.find(&format!("fn {name}")).unwrap_or_else(|| panic!("no fn {name}: it moved or was renamed; find it and update app_pipeline.rs"));
        let open = from + source[from..].find('{').expect("a body");
        let mut depth = 0;
        for (i, c) in source[open..].char_indices() {
            match c {
                '{' => depth += 1,
                '}' => depth -= 1,
                _ => {}
            }
            if depth == 0 {
                return source[open + 1..open + i].split_whitespace().collect();
            }
        }
        panic!("fn {name} does not end");
    }

    /// The app is a binary crate, so its rules are copied here. This compares the copies' originals
    /// with the text they were copied from.
    #[test]
    fn the_copied_rules_are_still_the_app_s() {
        let rules = [
            (
                "app.rs",
                "mesh_detail_defaults",
                "let (mut any, mut all) = (false, true);
                 for c in configs {
                     any = true;
                     all &= matches!(c.light, scancraft_driver::LightSource::CrossLines | scancraft_driver::LightSource::SingleLine) && c.accuracy == scancraft_driver::AccuracyPreset::HighDetail;
                 }
                 if any && all { (0.35, 2) } else { (0.7, 4) }",
            ),
            (
                "project.rs",
                "default_weight",
                "match light {
                     LightSource::CrossLines | LightSource::SingleLine => 3.0,
                     LightSource::FullFieldHd | LightSource::Turntable => 2.0,
                     LightSource::HybridHd | LightSource::ParallelLines => 1.5,
                     LightSource::VcselRapid => 1.0,
                 }",
            ),
            (
                "app_clean.rs",
                "merge_pitch_mm",
                "self.passes
                     .iter()
                     .filter(|p| p.meta.included && p.meta.alignment.is_placed() && !p.is_fixed())
                     .map(|p| p.meta.scan_config.accuracy.point_pitch_mm())
                     .reduce(f32::min)
                     .unwrap_or_else(|| scancraft_driver::ScanConfig::default().accuracy.point_pitch_mm())",
            ),
        ];
        let app = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../apps/scancraft/src");
        for (file, name, copied) in rules {
            let source = std::fs::read_to_string(app.join(file)).expect(file);
            let copied: String = copied.split_whitespace().collect();
            assert_eq!(
                body(&source, name),
                copied,
                "apps/scancraft/src/{file}: {name} is not what app_pipeline.rs copied. Change `{name}` in crates/scancraft-synth/src/app_pipeline.rs the same way, then the text in this test, and say in the evaluation report that the settings changed"
            );
        }
        // The numbers of `defaults`, and what Merge and Make Solid are called with.
        let read = |file: &str| std::fs::read_to_string(app.join(file)).expect(file).split_whitespace().collect::<String>();
        let (settings, project) = (read("app.rs"), read("app_project.rs"));
        let block = &settings[settings.find("implDefaultforSettings{").expect("app.rs: no `impl Default for Settings`")..];
        let block = &block[..block.find("}}}").expect("its end")];
        for (field, copied) in [
            ("mc_cell_mm", format!("{:?}", defaults::MC_CELL_MM)),
            ("mesh_smoothness", format!("{:?}", defaults::MESH_SMOOTHNESS)),
            ("mesh_auto_smooth", format!("{:?}", defaults::MESH_AUTO_SMOOTH)),
            ("smooth_keep_edges", format!("{:?}", defaults::SMOOTH_KEEP_EDGES)),
            ("solid_cell_mm", format!("{:?}", defaults::SOLID_CELL_MM)),
            ("merge_sigma", format!("{:?}", defaults::MERGE_SIGMA)),
            ("merge_outliers", "true".into()),
            ("mesh_suppress_artefacts", "true".into()),
            ("mesh_remove_markers", "true".into()),
            ("solid_remove_markers", "true".into()),
            ("solid_sharp_top", "false".into()),
            ("solid_close_tunnels", "false".into()),
        ] {
            assert!(block.contains(&format!("{field}:{copied},")), "apps/scancraft/src/app.rs: the default of {field} is not the {copied} app_pipeline.rs copied. Change it there too, and say in the evaluation report that the settings changed");
        }
        for (file, source, copied) in [
            ("app_project.rs", &project, "outliers: self.settings.merge_outliers.then_some((12, self.settings.merge_sigma))"),
            ("app.rs", &settings, "config.anchor_scan = input.passes_info().0;"),
            (
                "app_project.rs",
                &project,
                "let priority = (weights.iter().any(|w| (w - weights[0]).abs() > 1e-6)).then(|| {
                     let mut order: Vec<(u8, f32)> = passes.iter().map(|p| (p.0, p.4)).collect();
                     order.sort_by(|a, b| b.1.total_cmp(&a.1));
                     order.into_iter().map(|o| o.0).collect()
                 });",
            ),
        ] {
            assert!(source.contains(&copied.split_whitespace().collect::<String>()), "apps/scancraft/src/{file} no longer has what app_pipeline.rs copied: {copied}");
        }
        // What an import gets where the app falls back to the default scan settings.
        let default = scancraft_driver::ScanConfig::default();
        assert_eq!(default.accuracy.point_pitch_mm(), defaults::MERGE_PITCH_MM);
        assert_eq!(default_weight(default.light), 2.0);
    }

    /// The functions the app and the examples call give what the new ones give with an import's
    /// settings.
    #[test]
    fn the_old_functions_are_the_new_ones_with_import_settings() {
        let scene = crate::scenes::build("flat_two_pass_offset", &crate::scenes::Options { spacing_scale: 2.0 }).unwrap();
        let passes = scan_in_memory(&scene);
        let isolations: Vec<Isolation> = passes.iter().map(|p| Isolation { object: vec![true; p.points.len()], support: None, kept: p.points.len(), fallback: false, seconds: 0.0 }).collect();
        let poses: Vec<Transform> = passes.iter().map(|p| to_transform(&p.pass_to_part)).collect();
        let placed = place(&passes, &isolations, &poses, false);
        assert!(placed.iter().all(|p| p.surfels.iter().all(|s| s.2 == defaults::FIXED_OBSERVATIONS)));
        let settings = app_settings(&passes);
        let same = |a: &Mesh, b: &Mesh| {
            assert!(!a.triangles.is_empty());
            a.vertices.len() == b.vertices.len() && a.vertices.iter().zip(&b.vertices).all(|(p, q)| p.position == q.position) && a.triangles.iter().zip(&b.triangles).all(|(s, t)| s.indices == t.indices)
        };
        let (old, new) = (merge(&placed), merge_with(&placed, &settings));
        assert_eq!(old.points.len(), new.points.len());
        let markers = listed_markers(&placed);
        let (old, new) = (PointCloud::from_points(old.points), PointCloud::from_points(new.points));
        assert!(same(&reconstruct(&old, &markers).mesh, &reconstruct_with(&new, &markers, defaults::MESH_SMOOTHNESS, &settings).mesh));
        assert!(same(&make_solid(&placed).unwrap().mesh, &make_solid_with(&placed, &settings).unwrap().mesh));
    }
}
