//! The project (`docs/architecture/scan-sessions.md`): each pass's mode, device snapshot and
//! alignment into the project frame, and saving / opening the project as a folder.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use glam::{Quat, Vec2, Vec3};
use scancraft_align::{PassCloud, Quality, View};
use scancraft_core::{Mesh, Point3D, PointCloud, Transform};
use scancraft_driver::{DeviceInfo, LightSource, ScanConfig};
use scancraft_io::project::{self as files, AlignmentRecord, KeyframeRecord, MarkerRecord, OutputRecord, PassRecord, ProjectFile};
use scancraft_slam::{Keyframe, KeyframeData, NoiseConfig, SurfaceFilter, Tracker, TrackerConfig, POSE_LED_MIN_VIEW_SPREAD_MM};

use crate::model::{AlignCheck, KeyframeInfo, SharedTracker};

/// How a pass got its place in the project frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AlignMethod {
    Auto,
    PointPairs,
    Markers,
    /// Started without moving the object: registered into the project model while capturing.
    SamePosition,
    /// Adjusted by global refinement.
    Refined,
    /// Placed by Align All (every pass against every other).
    AllPasses,
    /// Tracked against the same stored marker map as a placed pass (Global Marker step 2): it is
    /// in that pass's frame from its first frame on, no alignment ran.
    MarkerMap,
}

impl AlignMethod {
    pub fn label(self) -> &'static str {
        match self {
            AlignMethod::Auto => "Automatic",
            AlignMethod::PointPairs => "Point pairs",
            AlignMethod::Markers => "Markers",
            AlignMethod::SamePosition => "Same position",
            AlignMethod::Refined => "Refined",
            AlignMethod::AllPasses => "Align all",
            AlignMethod::MarkerMap => "Marker map",
        }
    }

    fn key(self) -> &'static str {
        match self {
            AlignMethod::Auto => "auto",
            AlignMethod::PointPairs => "point_pairs",
            AlignMethod::Markers => "markers",
            AlignMethod::SamePosition => "same_position",
            AlignMethod::Refined => "refined",
            AlignMethod::AllPasses => "align_all",
            AlignMethod::MarkerMap => "marker_map",
        }
    }

    fn from_key(key: &str) -> Self {
        match key {
            "point_pairs" => AlignMethod::PointPairs,
            "markers" => AlignMethod::Markers,
            "same_position" => AlignMethod::SamePosition,
            "refined" => AlignMethod::Refined,
            "align_all" => AlignMethod::AllPasses,
            "marker_map" => AlignMethod::MarkerMap,
            _ => AlignMethod::Auto,
        }
    }
}

/// Why an accepted placement is a guess rather than a confident result: the search found
/// another placement that fits almost as well, or an alternative to the best placement was
/// accepted (for the pass, or for a pass it was placed through). The pass's verdict is then never
/// Good, and the pass shows in the warning colour until the user decides: Point Pairs, an Align
/// Pass result that is not ambiguous, or Make Reference. Refining keeps it (refining does not
/// decide between symmetric placements).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlacementDoubt {
    /// With the best placement accepted: the strongest rival's score over the best's (0.7 and up
    /// is ambiguous). With an alternative accepted: the alternative's score over the best's.
    /// `None` when it was not measured.
    pub ratio: Option<f32>,
    /// An alternative to the best placement was accepted.
    pub alternative: bool,
    /// The placement was found through a wall (the two passes are the two faces of a thin wall
    /// and share no surface) on weak evidence: few of the thicknesses tried found it, or the wall
    /// pairs cover little of the passes.
    pub weak_wall: bool,
}

impl PlacementDoubt {
    /// A few words for the alignment label.
    #[cfg(test)]
    pub fn label(self) -> &'static str {
        self.label_for(true)
    }

    /// A label for a pass that is (`own_wall`) or is not itself placed through a
    /// wall: one that is not has the doubt of a pass it hangs from.
    pub fn label_for(self, own_wall: bool) -> &'static str {
        if self.alternative {
            "alternative placement"
        } else if self.weak_wall && !own_wall {
            "hangs on a weak wall placement"
        } else if self.weak_wall {
            "weak match through a wall"
        } else {
            "ambiguous"
        }
    }

    /// The headline of the "Ambiguous" line.
    #[cfg(test)]
    pub fn headline(self) -> String {
        self.headline_for(true)
    }

    /// A headline for a pass that is (`own_wall`) or is not itself placed through a wall.
    pub fn headline_for(self, own_wall: bool) -> String {
        let pct = |r: f32| format!(" ({:.0} %)", r * 100.0);
        if self.alternative {
            format!("Alternative placement{} · not a confident result", self.ratio.map(|r| format!(" ({:.0} % of the best)", r * 100.0)).unwrap_or_default())
        } else if self.weak_wall && !own_wall {
            "Hangs on a pass placed through a wall on weak evidence · not a confident result".to_string()
        } else if self.weak_wall {
            "Weak match through a wall · not a confident result".to_string()
        } else {
            format!("Ambiguous · another placement fits almost as well{}", self.ratio.map(pct).unwrap_or_default())
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AlignState {
    /// Defines the project frame.
    Reference,
    /// `doubt`: the accepted placement is a guess ([`PlacementDoubt`]); `None` for a confident one.
    /// `check`: how the direction check ("Both ways") came out, kept with the accepted pose so
    /// the card still says it after Accept and after reopening the project.
    ///
    /// `wall`: the pass was placed as the other face of a thin wall that shares no surface with
    /// the pass it hangs from, with the measured thickness ([`scancraft_align::ThroughWall`]).
    Aligned { method: AlignMethod, quality: Option<Quality>, doubt: Option<PlacementDoubt>, check: Option<AlignCheck>, wall: Option<scancraft_align::ThroughWall> },
    /// In its own frame; needs aligning.
    Unaligned,
}

impl AlignState {
    /// In the project frame (reference or aligned).
    pub fn is_placed(self) -> bool {
        matches!(self, AlignState::Reference | AlignState::Aligned { .. })
    }

    /// Placed with nothing in doubt.
    pub fn aligned(method: AlignMethod, quality: Option<Quality>) -> Self {
        AlignState::Aligned { method, quality, doubt: None, check: None, wall: None }
    }

    /// The doubt over an aligned pass's placement.
    pub fn doubt(self) -> Option<PlacementDoubt> {
        match self {
            AlignState::Aligned { doubt, .. } => doubt,
            _ => None,
        }
    }

    /// The wall the pass was placed through, if it was.
    pub fn wall(self) -> Option<scancraft_align::ThroughWall> {
        match self {
            AlignState::Aligned { wall, .. } => wall,
            _ => None,
        }
    }

    /// The quality measured when the pass was placed, including the aligner's weak-hold flag.
    pub fn quality(self) -> Option<Quality> {
        match self {
            AlignState::Aligned { quality, .. } => quality,
            _ => None,
        }
    }

    /// The direction check ("Both ways") kept with an aligned pass's placement.
    pub fn check(self) -> Option<AlignCheck> {
        match self {
            AlignState::Aligned { check, .. } => check,
            _ => None,
        }
    }

    /// The verdict shown for an aligned pass: its quality's, never Good when its placement is in
    /// doubt (`alignment::placed_verdict`), and Uncertain for a doubtful placement nothing
    /// measured (a rival accepted in Align All). `None` when there is nothing to judge.
    pub fn verdict(self) -> Option<scancraft_align::Verdict> {
        match self {
            AlignState::Aligned { quality: Some(q), doubt, .. } => Some(crate::alignment::placed_verdict(&q, doubt.is_some())),
            AlignState::Aligned { quality: None, doubt: Some(_), .. } => Some(scancraft_align::Verdict::Fair),
            _ => None,
        }
    }

    /// [`label`](Self::label) without the doubt's words, where the doubt has a line of its own.
    pub fn label_without_doubt(self) -> String {
        match self {
            AlignState::Aligned { method, quality, doubt: Some(_), check, wall } => AlignState::Aligned { method, quality, doubt: None, check, wall }.label(),
            other => other.label(),
        }
    }

    pub fn label(self) -> String {
        match self {
            AlignState::Reference => "Reference".into(),
            AlignState::Aligned { method, doubt: Some(d), wall, .. } => format!("Aligned · {} · {}", method.label().to_lowercase(), d.label_for(wall.is_some())),
            AlignState::Aligned { method, .. } => format!("Aligned · {}", method.label().to_lowercase()),
            AlignState::Unaligned => "Not aligned".into(),
        }
    }
}

/// How a new pass starts relative to the earlier ones.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum PassStart {
    /// The object was flipped or repositioned: the pass gets its own frame.
    #[default]
    Moved,
    /// The object was not touched: the pass registers into the project frame as it starts.
    SamePosition,
}

/// Where a pass came from.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub enum PassOrigin {
    /// Captured in this project.
    #[default]
    Captured,
    /// Read from a scan file (PLY, OBJ, STL): a fixed surface without tracker or keyframes.
    /// `source` is the file name.
    File { source: String },
    /// Copied from another ScanCraft project (with its keyframes). `source` is that project's
    /// name.
    Project { source: String },
}

impl PassOrigin {
    /// Brought in from outside this project (a file or another project).
    pub fn is_imported(&self) -> bool {
        !matches!(self, PassOrigin::Captured)
    }

    /// One line for tooltips and the properties card.
    pub fn label(&self) -> String {
        match self {
            PassOrigin::Captured => "Captured".into(),
            PassOrigin::File { source } => format!("Imported from {source}"),
            PassOrigin::Project { source } => format!("Added from project {source}"),
        }
    }
}

/// Everything the project knows about a pass besides its geometry.
#[derive(Clone, Debug)]
pub struct PassMeta {
    /// Scan mode and settings it was captured with (fixed for the pass).
    pub scan_config: ScanConfig,
    /// The scanner it was captured with.
    pub device: Option<DeviceInfo>,
    /// project <- pass.
    pub transform: Transform,
    pub alignment: AlignState,
    /// Merge weight by expected accuracy.
    pub weight: f32,
    /// Used by Merge.
    pub included: bool,
    pub start: PassStart,
    /// The pass's raw stream recording: `pass-<id>/raw.bin` when recorded into the project, an
    /// absolute file when recorded elsewhere (`SCANCRAFT_RECORD_DIR`).
    pub raw_recording: Option<String>,
    pub origin: PassOrigin,
    /// How the pass was captured: capture record, tracking log, calibration files
    /// (`crate::capture`). Shared with the scan worker while capturing.
    pub capture: Option<crate::capture::SharedCapture>,
    /// Its Plane Cut (pass frame): what was below the plane is gone, and object isolation
    /// takes the plane as the table. Reset Cleaning forgets it.
    pub table_cut: Option<scancraft_fusion::KnownTable>,
    /// The user set the pass's object in Clean (Plane Cut with its isolation, Isolate Object, AI
    /// Segment, Crop): Align, Merge and Make Solid take the pass as it is instead of isolating
    /// its object again. Saved as the pass field `object_set`; older projects have none (the
    /// object is isolated automatically, as before). Reset Cleaning clears it.
    pub object_set: bool,
    /// What the pass's tracker model was made on while the live AI mask was on (the whole scene
    /// or the object only): a capture that continues the pass keeps to it, because a model made
    /// on the object has no background to register a whole frame against. `None` for a pass
    /// that never fused a masked frame. Saved as the optional pass field `track_basis`; for
    /// passes saved before it, [`PassMeta::model_basis`] reads it from the recorded gates.
    pub track_basis: Option<scancraft_io::live_mask::TrackBasis>,
    /// Global Marker step 2: the stored marker map the pass was tracked against (its world is
    /// the map's frame). Saved with the pass as `pass-<id>/marker_map.json`, so the project
    /// keeps the map even when the library loses it.
    pub marker_map: Option<Arc<scancraft_markers::StoredMarkerMap>>,
    /// The pass's tracker fuses by the Full-field HD + Marker rules
    /// (`scancraft_slam::DenseMarkerFusion`): set for such passes when they are made, and saved
    /// as the optional pass field `dense_marker_fusion`. A pass from before the rules has none and
    /// is rebuilt (and continued) with the plain fusion it was captured with: rebuilt with the
    /// rules, its keyframes (stored every few mm) would lose the surface fewer than three of them
    /// saw ([`tracker_config`]).
    pub dense_marker_fusion: bool,
    /// The pass's marker detector runs the short laser-line-piece rules
    /// (`scancraft_markers::MarkerTrackerConfig::cross_lines_dark`, Cross Lines + Dark): set for
    /// such passes when they are made, saved as the optional pass field `marker_line_pieces` and
    /// recorded per capture session in `capture.json`. A pass from before the rules has none
    /// and keeps detecting (when continued, rebuilt or replayed) as it did, so its recorded poses
    /// are reproduced. `SCANCRAFT_MARKER_LINE_PIECES=keep` makes a new pass start without them.
    pub marker_line_pieces: bool,
}

impl PassMeta {
    /// What a capture that continues this pass starts its model basis from: the saved field and,
    /// on top of it, the masked frames of the pass's recorded gates (a pass saved before the
    /// field has only those; the last update of a worker may also not have reached the field).
    /// The first masked frame sets the basis and a frame on the object sets it for good
    /// (`worker::track_basis_after`). `Legacy` (version 1 records) gives `None`: such a pass
    /// behaves as it always did.
    pub fn model_basis(&self) -> Option<scancraft_io::live_mask::TrackBasis> {
        use scancraft_io::live_mask::{GateDecision, LiveMaskEvent, TrackBasis};
        let mut basis = self.track_basis;
        if let Some(log) = self.capture.as_ref().and_then(|c| c.lock().ok()) {
            for e in &log.live_masks {
                if let LiveMaskEvent::Gate { decision: GateDecision::Masked, basis: frame, .. } = e {
                    basis = crate::worker::track_basis_after(basis, *frame);
                }
            }
        }
        basis.filter(|b| *b != TrackBasis::Legacy)
    }

    pub fn new(scan_config: ScanConfig, device: Option<DeviceInfo>, start: PassStart) -> Self {
        PassMeta {
            weight: default_weight(scan_config.light),
            device,
            transform: Transform::default(),
            alignment: AlignState::Unaligned,
            included: true,
            start,
            raw_recording: None,
            origin: PassOrigin::Captured,
            capture: None,
            table_cut: None,
            object_set: false,
            track_basis: None,
            marker_map: None,
            dense_marker_fusion: scancraft_pipeline::marker_depth_defaults(&scan_config, None).1.is_some(),
            marker_line_pieces: scancraft_pipeline::marker_line_pieces_default(&scan_config),
            scan_config,
        }
    }

    /// A pass read from the scan file `source` (unaligned, default merge weight).
    pub fn imported(source: String) -> Self {
        PassMeta { raw_recording: None, origin: PassOrigin::File { source }, dense_marker_fusion: false, marker_line_pieces: false, ..PassMeta::new(ScanConfig::default(), None, PassStart::Moved) }
    }
}

/// One marker sticker of a pass's marker map, in the pass frame (mm). It comes from the tracker
/// while capturing (centre only) or from the marker file next to an imported scan (Revo's
/// `marker_framework.mkf`, with normal and radius). Saved with the project
/// (`pass-<id>/markers.json`), shown when the pass is selected and used by Make Solid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PassMarker {
    pub centre: Vec3,
    /// Unit normal out of the surface, when the source gives one.
    pub normal: Option<Vec3>,
    pub radius_mm: Option<f32>,
    /// Matched in the newest frame while capturing (not saved).
    pub matched: bool,
}

/// Two marker centres closer than this (mm) are one sticker (stickers are about 6 mm across, so
/// two different ones are farther apart).
pub const SAME_MARKER_MM: f32 = 3.0;

impl PassMarker {
    /// A marker of the tracker's map.
    pub fn tracked(centre: [f32; 3], matched: bool) -> Self {
        PassMarker { centre: Vec3::from_array(centre), normal: None, radius_mm: None, matched }
    }

    /// A marker of Revo's marker file.
    pub fn from_revo(m: &scancraft_io::RevoMarker) -> Self {
        let normal = Vec3::from_array(m.normal.map(|v| v as f32)).normalize_or_zero();
        PassMarker {
            centre: Vec3::from_array(m.centre.map(|v| v as f32)),
            normal: (normal != Vec3::ZERO).then_some(normal),
            radius_mm: (m.radius_mm > 0.0).then_some(m.radius_mm),
            matched: false,
        }
    }

    /// The marker with the pass's coordinates multiplied by `factor` (see `imports::scaled`).
    pub fn scaled(&self, factor: f32) -> Self {
        PassMarker {
            centre: self.centre * factor,
            normal: self.normal.map(|n| if factor < 0.0 { -n } else { n }),
            radius_mm: self.radius_mm.map(|r| r * factor.abs()),
            matched: self.matched,
        }
    }

    /// A pass's marker map while capturing: the markers it had when the capture started (`base`,
    /// kept as they are) and those of the capture's tracker map (`tracked`, pass frame) that are
    /// not within [`SAME_MARKER_MM`] of one of them. A base marker counts as matched when a
    /// matched tracker marker lies that close. The capture's tracker starts with an empty map, so
    /// on Continue Pass its map alone would drop every marker the pass already had.
    pub fn merged(base: &[PassMarker], tracked: &[([f32; 3], bool)]) -> Vec<PassMarker> {
        let near = |a: Vec3, b: Vec3| a.distance_squared(b) < SAME_MARKER_MM * SAME_MARKER_MM;
        let mut out: Vec<PassMarker> = base
            .iter()
            .map(|m| PassMarker { matched: tracked.iter().any(|(c, matched)| *matched && near(m.centre, Vec3::from_array(*c))), ..*m })
            .collect();
        out.extend(tracked.iter().filter(|(c, _)| !base.iter().any(|m| near(m.centre, Vec3::from_array(*c)))).map(|(c, matched)| PassMarker::tracked(*c, *matched)));
        out
    }

    fn record(&self) -> MarkerRecord {
        MarkerRecord { centre: self.centre.to_array(), normal: self.normal.map(|n| n.to_array()), radius_mm: self.radius_mm }
    }

    fn from_record(r: &MarkerRecord) -> Self {
        let normal = r.normal.map(Vec3::from_array).map(Vec3::normalize_or_zero).filter(|n| *n != Vec3::ZERO);
        PassMarker { centre: Vec3::from_array(r.centre), normal, radius_mm: r.radius_mm.filter(|v| v.is_finite() && *v > 0.0), matched: false }
    }
}

/// Merge weight of a light source: laser lines > Full-field HD > VCSEL.
pub fn default_weight(light: LightSource) -> f32 {
    match light {
        LightSource::CrossLines | LightSource::SingleLine => 3.0,
        LightSource::FullFieldHd | LightSource::Turntable => 2.0,
        LightSource::HybridHd | LightSource::ParallelLines => 1.5,
        LightSource::VcselRapid => 1.0,
    }
}

/// The tracker settings of a pass captured with `scan_config` on `device`.
pub fn tracker_config(scan_config: &ScanConfig, device: Option<&DeviceInfo>, dense_marker_fusion: bool) -> TrackerConfig {
    // Pose-led (laser-line) passes output only surface confirmed from spread-out scanner
    // positions; a rebuilt tracker (an opened or replayed pass) must start with the same rule.
    // Live passes set it at their first pose-led frame (`Tracker::register_pose_led`).
    let pose_led = matches!(scan_config.light, LightSource::CrossLines | LightSource::SingleLine);
    let mut config = TrackerConfig {
        fusion_voxel_mm: scan_config.accuracy.point_pitch_mm(),
        imu_to_sensor: device.and_then(|d| d.imu_to_sensor).map(Quat::from_array),
        noise: NoiseConfig {
            surface: SurfaceFilter {
                min_view_spread_mm: if pose_led { POSE_LED_MIN_VIEW_SPREAD_MM } else { 0.0 },
                ..SurfaceFilter::default()
            },
            ..NoiseConfig::default()
        },
        ..TrackerConfig::default()
    };
    // Full-field HD placed by markers fuses by its own rules; the live pipeline hands them over
    // at its first frame (`Tracker::use_dense_marker_fusion`), a rebuilt tracker starts with them
    // when the pass was fused with them ([`PassMeta::dense_marker_fusion`]). A pass from before
    // the rules keeps its plain fusion, also when it is continued (the pipeline leaves a tracker
    // that has a model without the rules as it is).
    if let Some(rules) = scancraft_pipeline::marker_depth_defaults(scan_config, device.map(|d| &d.active_transport)).1.filter(|_| dense_marker_fusion) {
        rules.apply(&mut config);
    }
    config
}

/// Name, place on disk and save state of the open project.
pub struct ProjectInfo {
    pub name: String,
    /// The project folder, or the bundle file of a bundle tab; `None` until first saved.
    pub path: Option<PathBuf>,
    /// The geometry generation when it was last saved or opened.
    pub saved_generation: u64,
    /// Its lock, and a bundle's working folder (`crate::storage`).
    pub store: crate::storage::Store,
    /// A free name the Save card proposed beside a project (`(beside, proposal)`: Save As… after
    /// the conflict question, a read-only copy). It was free only when proposed: a save there
    /// that finds it taken meanwhile proposes the next free name instead of replacing what is
    /// there now. Cleared when the project is saved.
    pub proposed: Option<(PathBuf, PathBuf)>,
    /// Free-text notes, saved in the project file (Save card).
    pub notes: String,
    /// Where raw streams of a project that has no folder of its own yet (or only a read-only
    /// one) are recorded: `<working-folder root>/captures/<id>/pass-<n>/`. Moved into the project
    /// on its first save; removed when the tab closes.
    pub staging: Option<PathBuf>,
    /// The processing history saved with the project before it was opened (the steps of this
    /// session are added on save; `ScanCraftApp::history_log`).
    pub history_before: Vec<serde_json::Value>,
}

impl Default for ProjectInfo {
    fn default() -> Self {
        ProjectInfo { name: "Untitled project".into(), path: None, saved_generation: 0, store: crate::storage::Store::None, proposed: None, notes: String::new(), staging: None, history_before: Vec::new() }
    }
}

fn is_identity(t: &Transform) -> bool {
    t.translation.length_squared() < 1e-12 && t.rotation.angle_between(Quat::IDENTITY) < 1e-7
}

#[cfg(test)]
thread_local! { pub static COLOUR_CALLS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) }; }

/// Reconstruct display colours from the calibrated views before placement.
pub fn display_points(mut points: Vec<Point3D>, rgb: &[scancraft_color::RgbKeyframe], t: &Transform) -> Vec<Point3D> {
    #[cfg(test)]
    if !rgb.is_empty() { COLOUR_CALLS.with(|n| n.set(n.get() + 1)); }
    // RGB camera poses are pass-local, even after the pass is aligned.
    scancraft_color::colorize_points(&mut points, rgb, &Default::default());
    place(points, t)
}

/// Points of a pass's own frame placed in the project frame.
pub fn place(points: Vec<Point3D>, t: &Transform) -> Vec<Point3D> {
    if is_identity(t) {
        return points;
    }
    let m = t.to_mat4();
    points
        .into_iter()
        .map(|mut p| {
            p.position = m.transform_point3(Vec3::from(p.position)).to_array();
            p.normal = (t.rotation * Vec3::from(p.normal)).to_array();
            p
        })
        .collect()
}

/// A pass as the alignment code sees it, in its own frame: the fused surface and a spread of
/// kept keyframes as views (for the visibility check).
pub fn pass_cloud(tracker: &Tracker) -> PassCloud {
    let points = tracker.fused_surfels().iter().map(|s| (s.position, s.normal.normalize_or_zero())).collect();
    let kept: Vec<&Keyframe> = tracker.keyframes().iter().filter(|k| !k.discarded && k.is_keyframe()).collect();
    let stride = (kept.len() / 32).max(1);
    let views = kept
        .iter()
        .step_by(stride)
        .map(|k| {
            let pts = k.sensor_points();
            let s = (pts.len() / 40_000).max(1);
            View { pose: k.pose, points: pts.iter().step_by(s).map(|(p, _)| *p).collect() }
        })
        .collect();
    // The table plane comes from object isolation (`crate::isolation`).
    PassCloud { points, views, support: None }
}

/// A fixed surface (an imported scan) as the alignment code sees it: its points, and no views,
/// so the visibility checks are skipped for it.
pub fn fixed_cloud(surface: &PointCloud) -> PassCloud {
    let points = surface.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero())).collect();
    PassCloud { points, views: Vec::new(), support: None }
}

/// Observations credited to each point of a fixed surface when merging: an imported scan is
/// already a fused surface, so its points are not treated as single stray measurements.
pub const FIXED_OBSERVATIONS: u32 = 2;

/// A cleaned point's observation count, kept in `Point3D::confidence`.
fn observations(p: &Point3D) -> u32 {
    (p.confidence.round() as i64).clamp(1, u32::MAX as i64) as u32
}

/// Where background jobs read a pass's surface from (in the pass's own frame).
#[derive(Clone)]
pub enum PassSource {
    /// A captured pass: its tracker's fused model and keyframes.
    Tracked(SharedTracker),
    /// An imported scan: a fixed surface.
    Fixed(Arc<PointCloud>),
    /// A cleaned pass: its edited surface (observation counts in `confidence`), and for a
    /// captured pass its tracker, whose keyframes still give the views.
    Edited { surface: Arc<PointCloud>, tracker: Option<SharedTracker> },
}

impl PassSource {
    /// The pass for alignment (see [`pass_cloud`] and [`fixed_cloud`]).
    pub fn pass_cloud(&self) -> Result<PassCloud, String> {
        match self {
            PassSource::Tracked(t) => t.lock().map(|t| pass_cloud(&t)).map_err(|_| "A pass's tracker is unavailable".to_string()),
            PassSource::Fixed(s) => Ok(fixed_cloud(s)),
            PassSource::Edited { surface, tracker } => {
                let mut cloud = fixed_cloud(surface);
                if let Some(t) = tracker {
                    cloud.views = t.lock().map(|t| pass_cloud(&t).views).map_err(|_| "A pass's tracker is unavailable".to_string())?;
                }
                Ok(cloud)
            }
        }
    }

    /// (position, unit normal, observation count) of each surface point, for merging. The order
    /// matches [`pass_cloud`](Self::pass_cloud)'s points.
    pub fn surfels(&self) -> Result<Vec<(Vec3, Vec3, u32)>, String> {
        match self {
            PassSource::Tracked(t) => t
                .lock()
                .map(|t| t.fused_surfels().iter().map(|s| (s.position, s.normal.normalize_or_zero(), s.count)).collect())
                .map_err(|_| "A pass's tracker is unavailable".to_string()),
            PassSource::Fixed(s) => Ok(fixed_cloud(s).points.into_iter().map(|(p, n)| (p, n, FIXED_OBSERVATIONS)).collect()),
            PassSource::Edited { surface, .. } => {
                Ok(surface.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero(), observations(p))).collect())
            }
        }
    }

    /// The surface as points to clean, in the pass's own frame, with each point's observation
    /// count in `confidence` (what a pass's `edit` holds).
    pub fn editable(&self) -> Result<PointCloud, String> {
        match self {
            PassSource::Tracked(t) => {
                let surfels = t.lock().map(|t| t.fused_surfels()).map_err(|_| "A pass's tracker is unavailable".to_string())?;
                Ok(PointCloud::from_points(
                    surfels
                        .iter()
                        .map(|s| {
                            let mut p = Point3D::new(s.position.to_array()).with_normal(s.normal.normalize_or_zero().to_array()).with_color(scancraft_core::ColorRgba::GRAY);
                            p.confidence = s.count as f32;
                            p
                        })
                        .collect(),
                ))
            }
            PassSource::Fixed(s) => {
                let mut cloud = (**s).clone();
                for p in &mut cloud.points {
                    p.confidence = FIXED_OBSERVATIONS as f32;
                }
                Ok(cloud)
            }
            PassSource::Edited { surface, .. } => Ok((**surface).clone()),
        }
    }
}

// ---------------------------------------------------------------------- persistence

/// One pass as saved or loaded.
pub struct StoredPass {
    pub id: u32,
    pub name: String,
    pub frames: u64,
    pub visible: bool,
    pub meta: PassMeta,
    pub keyframes: Vec<KeyframeData>,
    /// An imported pass's fixed surface (its own frame); `None` for a captured pass.
    pub surface: Option<Arc<PointCloud>>,
    /// The cleaned surface (own frame, observation counts in `confidence`), if cleaned.
    pub edit: Option<Arc<PointCloud>>,
    /// Calibrated RGB keyframes recorded during this pass.
    pub rgb_keyframes: Vec<scancraft_color::RgbKeyframe>,
    /// Actual colour-tracking references for Continue after opening from disk. Rebuild moves
    /// this into the slam tracker's typed session payload; old projects have none.
    pub colour_session: Option<scancraft_color::ColourSessionData>,
    /// Which surfels are the object (`crate::isolation`), if it was computed. Saved so an opened
    /// project does not segment every pass again; its fingerprint decides whether it still fits.
    pub mask: Option<Arc<crate::isolation::ObjectMask>>,
    /// Its marker map (empty: none).
    pub markers: Vec<PassMarker>,
}

/// What a project folder holds.
pub struct StoredProject {
    pub name: String,
    pub reference: Option<u32>,
    pub next_pass_id: u32,
    pub passes: Vec<StoredPass>,
    pub merged: Option<(PointCloud, Vec<u32>)>,
    /// The merged model's Plane Cut (project frame).
    pub merged_table_cut: Option<scancraft_fusion::KnownTable>,
    /// Only read, from projects saved before cleaning became per pass: one cleaned cloud of
    /// all passes. Never written.
    pub cleaned: Option<PointCloud>,
    pub mesh: Option<Mesh>,
    pub settings: serde_json::Value,
    /// Free-text notes (project file `notes`).
    pub notes: String,
}

fn to_record(k: &KeyframeData) -> KeyframeRecord {
    KeyframeRecord {
        id: k.id,
        rotation: k.pose.rotation.to_array(),
        translation: k.pose.translation.to_array(),
        rmse_mm: k.rmse_mm,
        visibility_conflict: k.visibility_conflict,
        new_points: k.new_points as u64,
        discarded: k.discarded,
        keyframe: k.keyframe,
        imu: k.imu.map(|q| q.to_array()),
        centroid: k.centroid.to_array(),
        points: k.points.clone(),
    }
}

fn from_record(r: KeyframeRecord) -> KeyframeData {
    KeyframeData {
        id: r.id,
        pose: Transform { rotation: Quat::from_array(r.rotation), translation: Vec3::from(r.translation), scale: Vec3::ONE },
        rmse_mm: r.rmse_mm,
        visibility_conflict: r.visibility_conflict,
        new_points: r.new_points as usize,
        discarded: r.discarded,
        keyframe: r.keyframe,
        imu: r.imu.map(Quat::from_array),
        centroid: Vec3::from(r.centroid),
        points: r.points,
        view: None,
        registration: Vec::new(),
        coarse_voxels: None,
    }
}

fn to_view_record(k: &KeyframeData) -> Option<files::KeyframeViewRecord> {
    if k.view.is_none() && k.registration.is_empty() && k.coarse_voxels.is_none() {
        return None;
    }
    let view = k.view.as_ref().map(|v| {
        let intrinsics = v.intrinsics();
        files::FreeSpaceViewRecord {
            width: v.width() as u32,
            height: v.height() as u32,
            fx: intrinsics.fx,
            fy: intrinsics.fy,
            cx: intrinsics.cx,
            cy: intrinsics.cy,
            scale_mm: v.scale_mm(),
            near_u16: v.near_u16().to_vec(),
        }
    });
    Some(files::KeyframeViewRecord { keyframe_id: k.id, view, registration: k.registration.clone(), coarse_voxels: k.coarse_voxels })
}

fn apply_views(keyframes: &mut [KeyframeData], views: Vec<files::KeyframeViewRecord>) {
    let mut by_id: std::collections::HashMap<u64, files::KeyframeViewRecord> = views.into_iter().map(|v| (v.keyframe_id, v)).collect();
    for kf in keyframes {
        let Some(rec) = by_id.remove(&kf.id) else { continue };
        kf.view = rec.view.and_then(|v| {
            scancraft_slam::FreeSpaceView::from_u16(
                v.width as usize,
                v.height as usize,
                scancraft_core::PinholeIntrinsics { fx: v.fx, fy: v.fy, cx: v.cx, cy: v.cy },
                v.scale_mm,
                v.near_u16,
            )
        });
        kf.registration = rec.registration;
        kf.coarse_voxels = rec.coarse_voxels;
    }
}

fn alignment_record(a: AlignState) -> AlignmentRecord {
    match a {
        AlignState::Reference => AlignmentRecord { status: "reference".into(), method: Some("reference".into()), ..Default::default() },
        AlignState::Aligned { method, quality, .. } => {
            let finite = |v: f32| v.is_finite().then_some(v);
            let mut r = AlignmentRecord { status: "aligned".into(), method: Some(method.key().into()), ..Default::default() };
            if let Some(q) = quality {
                r.overlap = Some(q.overlap);
                r.rmse_mm = finite(q.rmse_mm);
                r.visibility_conflict = Some(q.visibility_conflict);
                r.inliers = Some(q.inliers as u64);
                r.below_support = Some(q.below_support);
                r.slide_mm = finite(q.slide_mm);
                r.weak = q.weak.then_some(true);
                r.shell = q.shell.map(|s| files::ShellRecord { pairs: s.pairs as u64, fraction: s.fraction, offset_mm: s.offset_mm, iqr_mm: s.iqr_mm, piercing: s.piercing });
            }
            r
        }
        AlignState::Unaligned => AlignmentRecord { status: "unaligned".into(), ..Default::default() },
    }
}

fn alignment_state(r: &AlignmentRecord) -> AlignState {
    match r.status.as_str() {
        "reference" => AlignState::Reference,
        "aligned" => {
            // Projects saved before 2026-11-25 store only overlap, RMS and see-through; what is
            // missing reads as not measured (no wall, no table violation, slide 0 = not judged).
            let quality = r.overlap.map(|overlap| Quality {
                overlap,
                rmse_mm: r.rmse_mm.unwrap_or(f32::INFINITY),
                visibility_conflict: r.visibility_conflict.unwrap_or(0.0),
                inliers: r.inliers.map_or(1000, |n| n as usize),
                below_support: r.below_support.unwrap_or(0.0),
                slide_mm: r.slide_mm.unwrap_or(if r.inliers.is_some() { f32::INFINITY } else { 0.0 }),
                shell: r.shell.map(|s| scancraft_align::quality::Shell { pairs: s.pairs as usize, fraction: s.fraction, offset_mm: s.offset_mm, iqr_mm: s.iqr_mm, piercing: s.piercing }),
                // A weakness found by the aligner is kept with the quality: reopening the project
                // must not show a rim-slid pass as Good again.
                weak: r.weak.unwrap_or(false),
            });
            AlignState::aligned(AlignMethod::from_key(r.method.as_deref().unwrap_or("auto")), quality)
        }
        _ => AlignState::Unaligned,
    }
}

/// An imported pass's surface file, relative to the project folder.
pub fn surface_path(id: u32) -> String {
    files::surface_path(id)
}

/// A cleaned pass's surface file, and the file with its points' observation counts (one
/// little-endian u32 per point, in order), relative to the project folder.
pub fn cleaned_path(id: u32) -> String {
    files::cleaned_path(id)
}

/// A pass's saved object labels, relative to the project folder.
pub fn mask_path(id: u32) -> String {
    files::object_labels_path(id)
}

/// A pass's marker map: [`files::markers_path`] (optional, like the object labels).
fn read_markers(dir: &Path, id: u32) -> Vec<PassMarker> {
    let path = dir.join(files::markers_path(id));
    if !path.is_file() {
        return Vec::new();
    }
    match files::read_markers(&path) {
        Ok(records) => records.iter().map(PassMarker::from_record).collect(),
        Err(e) => {
            log::warn!("the marker map of pass {id} is not used: {e}");
            Vec::new()
        }
    }
}

pub fn cleaned_counts_path(id: u32) -> String {
    files::cleaned_counts_path(id)
}

/// Key in a pass's `scan_config` JSON naming its cleaned surface file. Older versions ignore it
/// (and open the pass uncleaned).
const CLEANED_KEY: &str = "cleaned";

/// Key in a pass's `scan_config` JSON naming its saved RGB keyframe manifest.
const RGB_KEYFRAMES_KEY: &str = "rgb_keyframes";

/// Key naming the bounded actual colour-tracking references for a disk Continue.
const COLOUR_SESSION_KEY: &str = "colour_session";

fn rgb_dir_rel(id: u32) -> String {
    files::rgb_dir(id)
}

fn rgb_manifest_rel(id: u32) -> String {
    files::rgb_manifest_path(id)
}

#[derive(serde::Serialize, serde::Deserialize)]
struct RgbKeyframeManifestEntry {
    id: u64,
    timestamp_ms: u64,
    jpeg_file: String,
    width: u32,
    height: u32,
    camera: scancraft_core::ColorCamera,
    sensor_pose: Transform,
    camera_pose: Transform,
    sharpness: f32,
    depth_frame_index: u64,
    /// Joint-pass feature pixels and sensor points for Continue from disk (review finding 7).
    /// Optional so projects saved before this field and ordinary colour passes read unchanged.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    tracking_points: Vec<(Vec2, Vec3)>,
    /// One-frame repeat evidence for a safe disk Continue; optional in older manifests.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    repeat_mm: Option<f32>,
}

fn write_rgb_keyframes(dir: &Path, id: u32, kfs: &[scancraft_color::RgbKeyframe]) -> Result<(), String> {
    let rgb_dir = dir.join(rgb_dir_rel(id));
    if kfs.is_empty() {
        let _ = std::fs::remove_dir_all(&rgb_dir);
        return Ok(());
    }
    std::fs::create_dir_all(&rgb_dir).map_err(|e| e.to_string())?;
    let mut entries = Vec::with_capacity(kfs.len());
    // Recorder ids restart at zero on Continue. The manifest index is pass-wide.
    for (index, kf) in kfs.iter().enumerate() {
        let jpeg_file = format!("view-{index:06}.jpg");
        std::fs::write(rgb_dir.join(&jpeg_file), &*kf.jpeg).map_err(|e| e.to_string())?;
        entries.push(RgbKeyframeManifestEntry {
            id: kf.id,
            timestamp_ms: kf.timestamp_ms,
            jpeg_file,
            width: kf.width,
            height: kf.height,
            camera: (*kf.camera).clone(),
            sensor_pose: kf.sensor_pose,
            camera_pose: kf.camera_pose,
            sharpness: kf.sharpness,
            depth_frame_index: kf.depth_frame_index,
            tracking_points: kf.tracking_points.clone(),
            repeat_mm: kf.repeat_mm,
        });
    }
    let json = serde_json::to_string_pretty(&entries).map_err(|e| e.to_string())?;
    std::fs::write(dir.join(rgb_manifest_rel(id)), json).map_err(|e| e.to_string())?;
    // Only retire recorder-owned names after the replacement manifest exists.
    let active: std::collections::HashSet<_> = entries.iter().map(|e| e.jpeg_file.as_str()).collect();
    for file in std::fs::read_dir(&rgb_dir).map_err(|e| e.to_string())? {
        let file = file.map_err(|e| e.to_string())?;
        let name = file.file_name();
        let Some(name) = name.to_str() else { continue };
        let number = name.strip_prefix("kf-").or_else(|| name.strip_prefix("view-")).and_then(|s| s.strip_suffix(".jpg"));
        if number.is_some_and(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit())) && !active.contains(name) {
            std::fs::remove_file(file.path()).map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}

fn read_rgb_keyframes(dir: &Path, manifest_rel: &str) -> Result<Vec<scancraft_color::RgbKeyframe>, String> {
    let manifest_path = files::resolve(dir, manifest_rel).map_err(|e| e.to_string())?;
    let rgb_dir = manifest_path.parent().ok_or_else(|| "invalid RGB manifest path".to_string())?;
    let json = std::fs::read_to_string(&manifest_path).map_err(|e| format!("{}: {e}", manifest_path.display()))?;
    let entries: Vec<RgbKeyframeManifestEntry> = serde_json::from_str(&json).map_err(|e| format!("{}: {e}", manifest_path.display()))?;
    let mut out = Vec::with_capacity(entries.len());
    // A previous writer reused filenames. Only the last pose can belong
    // to the JPEG left on disk. Keep the geometry usable without ghost views.
    let mut seen = std::collections::HashSet::new();
    for e in entries.into_iter().rev() {
        if !seen.insert(e.jpeg_file.clone()) {
            log::warn!("Duplicate RGB file in a continued pass. Skipping an overwritten view.");
            continue;
        }
        // (Inside the pass's colour folder, as the manifest itself.)
        let jpeg_path = files::resolve(rgb_dir, &e.jpeg_file).map_err(|e| e.to_string())?;
        let jpeg = std::fs::read(&jpeg_path).map_err(|err| format!("{}: {err}", jpeg_path.display()))?;
        out.push(scancraft_color::RgbKeyframe {
            id: e.id,
            timestamp_ms: e.timestamp_ms,
            jpeg: Arc::new(jpeg),
            width: e.width,
            height: e.height,
            camera: Arc::new(e.camera),
            sensor_pose: e.sensor_pose,
            camera_pose: e.camera_pose,
            sharpness: e.sharpness,
            depth_frame_index: e.depth_frame_index,
            tracking_points: e.tracking_points,
            repeat_mm: e.repeat_mm,
        });
    }
    out.reverse();
    Ok(out)
}

fn write_colour_session(
    dir: &Path,
    id: u32,
    session: &scancraft_color::ColourSessionData,
) -> Result<(), String> {
    let path = dir.join(files::colour_session_path(id));
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let json = serde_json::to_vec(&scancraft_color::ColourSessionFile::new(session.clone()))
        .map_err(|e| e.to_string())?;
    scancraft_io::fsutil::atomic_write(&path, &json).map_err(|e| e.to_string())
}

/// A missing, damaged or newer-version sidecar costs only the richer disk handover: the RGB
/// fallback below still opens and continues the pass exactly as older projects do.
fn read_colour_session(
    dir: &Path,
    manifest_rel: &str,
) -> Option<scancraft_color::ColourSessionData> {
    let path = files::resolve(dir, manifest_rel)
        .map_err(|e| format!("invalid colour-session path: {e}"))
        .map_err(|e| log::warn!("{e}"))
        .ok()?;
    let bytes = std::fs::read(&path)
        .map_err(|e| format!("{}: {e}", path.display()))
        .map_err(|e| log::warn!("{e}"))
        .ok()?;
    let file = serde_json::from_slice::<scancraft_color::ColourSessionFile>(&bytes)
        .map_err(|e| format!("{}: {e}", path.display()))
        .map_err(|e| log::warn!("{e}"))
        .ok()?;
    file.into_session().or_else(|| {
        log::warn!(
            "{}: unsupported colour-session version; using the RGB fallback",
            path.display()
        );
        None
    })
}

/// Key in a pass's free-form `scan_config` JSON that says where the pass came from. Projects
/// without it (all older ones) hold captured passes only; older versions of the app ignore it.
const ORIGIN_KEY: &str = "origin";

/// The pass's `scan_config` JSON with its origin added (nothing for a captured pass).
fn scan_config_json(p: &StoredPass) -> serde_json::Value {
    let mut value = serde_json::to_value(&p.meta.scan_config).unwrap_or_default();
    let origin = match &p.meta.origin {
        PassOrigin::Captured => None,
        PassOrigin::File { source } => Some(serde_json::json!({ "kind": "file", "source": source, "surface": surface_path(p.id) })),
        PassOrigin::Project { source } => Some(serde_json::json!({ "kind": "project", "source": source })),
    };
    if let (Some(origin), Some(map)) = (origin, value.as_object_mut()) {
        map.insert(ORIGIN_KEY.into(), origin);
    }
    if let (true, Some(map)) = (p.edit.is_some(), value.as_object_mut()) {
        map.insert(CLEANED_KEY.into(), serde_json::json!(cleaned_path(p.id)));
    }
    if let (false, Some(map)) = (p.rgb_keyframes.is_empty(), value.as_object_mut()) {
        map.insert(RGB_KEYFRAMES_KEY.into(), serde_json::json!(rgb_manifest_rel(p.id)));
    }
    if let (Some(_), Some(map)) = (&p.colour_session, value.as_object_mut()) {
        map.insert(
            COLOUR_SESSION_KEY.into(),
            serde_json::json!(files::colour_session_path(p.id)),
        );
    }
    value
}

/// Writes a cleaned surface and its observation counts.
fn write_cleaned(dir: &Path, id: u32, edit: &PointCloud) -> Result<(), String> {
    write_surface(&dir.join(cleaned_path(id)), edit)?;
    let bytes: Vec<u8> = edit.points.iter().flat_map(|p| observations(p).to_le_bytes()).collect();
    std::fs::write(dir.join(cleaned_counts_path(id)), bytes).map_err(|e| e.to_string())
}

/// Reads a cleaned surface; without a matching counts file every point counts as a fused one.
fn read_cleaned(dir: &Path, id: u32, file: &str) -> Result<PointCloud, String> {
    let mut cloud = read_surface(&files::resolve(dir, file).map_err(|e| e.to_string())?)?;
    let counts = std::fs::read(dir.join(cleaned_counts_path(id))).ok().filter(|b| b.len() == cloud.len() * 4);
    for (i, p) in cloud.points.iter_mut().enumerate() {
        p.confidence = match &counts {
            Some(b) => u32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]]) as f32,
            None => FIXED_OBSERVATIONS as f32,
        };
    }
    Ok(cloud)
}

/// The origin stored in a pass's `scan_config` JSON, and for an imported file its surface file.
fn origin_of(scan_config: &serde_json::Value) -> (PassOrigin, Option<String>) {
    let Some(o) = scan_config.get(ORIGIN_KEY) else { return (PassOrigin::Captured, None) };
    let text = |key: &str| o.get(key).and_then(|v| v.as_str()).unwrap_or_default().to_string();
    match o.get("kind").and_then(|v| v.as_str()) {
        Some("file") => (PassOrigin::File { source: text("source") }, Some(text("surface")).filter(|s| !s.is_empty())),
        Some("project") => (PassOrigin::Project { source: text("source") }, None),
        _ => (PassOrigin::Captured, None),
    }
}

/// Writes a fixed surface with its normals and colours (a mesh file without faces).
fn write_surface(path: &Path, surface: &PointCloud) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let mesh = Mesh::from_geometry(surface.points.clone(), Vec::new());
    scancraft_io::save_mesh_ply_binary(&mesh, path).map_err(|e| e.to_string())
}

fn read_surface(path: &Path) -> Result<PointCloud, String> {
    scancraft_io::load_ply(path).map(|(cloud, _)| cloud).map_err(|e| format!("{}: {e}", path.display()))
}

const MERGED_FILE: &str = "outputs/merged.ply";
const CLEANED_FILE: &str = "outputs/cleaned.ply";
const MESH_FILE: &str = "outputs/mesh.ply";

/// Writes the project into `dir`. Fields of the project file this version does not know are
/// kept from the file it replaces (`scancraft_io::project::save_project`).
pub fn save(dir: &Path, project: &StoredProject) -> Result<(), String> {
    save_carrying(dir, project, None)
}

/// [`save`]; when `dir` holds no project yet (the project moves there), the fields this version
/// does not know come from the project at `previous` (where it was until now).
pub fn save_carrying(dir: &Path, project: &StoredProject, previous: Option<&Path>) -> Result<(), String> {
    let e = |e: scancraft_io::IoError| e.to_string();
    let passes = project
        .passes
        .iter()
        .map(|p| PassRecord {
            id: p.id,
            name: p.name.clone(),
            scan_config: scan_config_json(p),
            // Never the serial number or the network address (projects are shared as test data).
            device: p.meta.device.as_ref().and_then(|d| serde_json::to_value(crate::capture::sanitized_device(d)).ok()).unwrap_or_default(),
            frames: p.frames,
            transform: p.meta.transform,
            alignment: alignment_record(p.meta.alignment),
            weight: p.meta.weight,
            included: p.meta.included,
            visible: p.visible,
            start: match p.meta.start {
                PassStart::Moved => "moved".into(),
                PassStart::SamePosition => "same_position".into(),
            },
            keyframes: files::keyframes_path(p.id),
            raw_recording: p.meta.raw_recording.clone(),
            table_cut: p.meta.table_cut.as_ref().map(table_cut_record),
            other: {
                let mut other = object_set_fields(p.meta.object_set, p.edit.as_deref(), &whole_pass_basis(p.frames, p.keyframes.iter().filter(|k| !k.discarded).count(), p.surface.as_ref().map_or(0, |s| s.points.len())));
                other.insert(PLACEMENT_DOUBT_FIELD.to_string(), placement_doubt_value(p.meta.alignment, &p.meta.transform));
                other.insert(ALIGN_CHECK_FIELD.to_string(), align_check_value(p.meta.alignment, &p.meta.transform));
                other.insert(THROUGH_WALL_FIELD.to_string(), through_wall_value(p.meta.alignment, &p.meta.transform));
                if p.meta.dense_marker_fusion {
                    other.insert(DENSE_MARKER_FUSION_FIELD.to_string(), serde_json::Value::Bool(true));
                } else {
                    other.remove(DENSE_MARKER_FUSION_FIELD);
                }
                if p.meta.marker_line_pieces {
                    other.insert(MARKER_LINE_PIECES_FIELD.to_string(), serde_json::Value::Bool(true));
                } else {
                    other.remove(MARKER_LINE_PIECES_FIELD);
                }
                match p.meta.track_basis.and_then(track_basis_name) {
                    Some(name) => {
                        other.insert(TRACK_BASIS_FIELD.to_string(), serde_json::Value::String(name.into()));
                    }
                    None => {
                        other.remove(TRACK_BASIS_FIELD);
                    }
                }
                other
            },
        })
        .collect();
    for p in &project.passes {
        if let Some(surface) = &p.surface {
            write_surface(&dir.join(surface_path(p.id)), surface)?;
        }
        match &p.edit {
            Some(edit) => write_cleaned(dir, p.id, edit)?,
            None => {
                let _ = std::fs::remove_file(dir.join(cleaned_path(p.id)));
                let _ = std::fs::remove_file(dir.join(cleaned_counts_path(p.id)));
            }
        }
        write_rgb_keyframes(dir, p.id, &p.rgb_keyframes)?;
        match &p.colour_session {
            Some(session) => write_colour_session(dir, p.id, session)?,
            None => {
                let _ = std::fs::remove_file(dir.join(files::colour_session_path(p.id)));
            }
        }
        let views_file = dir.join(files::views_path(p.id));
        let views: Vec<files::KeyframeViewRecord> = p.keyframes.iter().filter_map(to_view_record).collect();
        if views.is_empty() {
            let _ = std::fs::remove_file(&views_file);
        } else {
            if let Some(parent) = views_file.parent() {
                std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
            }
            files::write_keyframe_views(&views_file, &views).map_err(|e| e.to_string())?;
        }
        match &p.mask {
            Some(mask) => {
                let path = dir.join(mask_path(p.id));
                if let Some(parent) = path.parent() {
                    std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
                }
                // Atomic (a crash keeps the old file): the mask holds the surfel positions and is large.
                scancraft_io::fsutil::atomic_write(&path, &mask.to_bytes()).map_err(|e| e.to_string())?;
            }
            None => {
                let _ = std::fs::remove_file(dir.join(mask_path(p.id)));
            }
        }
        if let Some(capture) = &p.meta.capture {
            let mut log = capture.lock().map_err(|_| "a capture record is unavailable".to_string())?;
            crate::capture::write(dir, p.id, &mut log)?;
        }
        let marker_map = dir.join(marker_map_path(p.id));
        match &p.meta.marker_map {
            Some(map) => write_marker_map(&marker_map, map)?,
            None => {
                let _ = std::fs::remove_file(&marker_map);
            }
        }
        let markers = dir.join(files::markers_path(p.id));
        if p.markers.is_empty() {
            let _ = std::fs::remove_file(markers);
        } else {
            let records: Vec<MarkerRecord> = p.markers.iter().map(PassMarker::record).collect();
            files::write_markers(&markers, &records).map_err(|e| e.to_string())?;
        }
    }
    let mut outputs = Vec::new();
    std::fs::create_dir_all(dir.join("outputs")).map_err(|e| e.to_string())?;
    // Outputs that no longer exist are removed so an opened project shows what was saved.
    // The old project-wide cleaned cloud is never written again.
    for (file, present) in [(MERGED_FILE, project.merged.is_some()), (CLEANED_FILE, false), (MESH_FILE, project.mesh.is_some())] {
        if !present {
            let _ = std::fs::remove_file(dir.join(file));
        }
    }
    if let Some((cloud, from)) = &project.merged {
        scancraft_io::save_ply_binary(cloud, dir.join(MERGED_FILE)).map_err(e)?;
        outputs.push(OutputRecord { kind: "merged".into(), file: MERGED_FILE.into(), points: cloud.len(), passes: from.clone() });
    }
    if let Some(mesh) = &project.mesh {
        scancraft_io::save_mesh_ply_binary(mesh, dir.join(MESH_FILE)).map_err(e)?;
        outputs.push(OutputRecord { kind: "mesh".into(), file: MESH_FILE.into(), points: mesh.vertices.len(), passes: Vec::new() });
    }
    let file = ProjectFile {
        format: files::FORMAT_VERSION,
        name: project.name.clone(),
        reference_pass: project.reference,
        next_pass_id: project.next_pass_id,
        passes,
        outputs,
        settings: project.settings.clone(),
        notes: project.notes.clone(),
        merged_table_cut: project.merged_table_cut.as_ref().map(table_cut_record),
        other: Default::default(),
    };
    let keyframes: Vec<(u32, Vec<KeyframeRecord>)> = project.passes.iter().map(|p| (p.id, p.keyframes.iter().map(to_record).collect())).collect();
    files::save_project_carrying(dir, &file, &keyframes, previous).map(|_| ()).map_err(e)
}

/// Reads a project: its folder, its `.scancraft` file, or an older folder with `project.json`.
pub fn load(path: &Path) -> Result<StoredProject, String> {
    let location = files::locate(path).map_err(|e| e.to_string())?;
    let dir = location.root.as_path();
    let (file, mut keyframes) = files::load_project(dir).map_err(|e| e.to_string())?;
    let mut passes = Vec::new();
    for record in &file.passes {
        let kfs = keyframes.iter_mut().find(|(id, _)| *id == record.id).map(|(_, k)| std::mem::take(k)).unwrap_or_default();
        let scan_config: ScanConfig = serde_json::from_value(record.scan_config.clone()).unwrap_or_default();
        let device: Option<DeviceInfo> = serde_json::from_value(record.device.clone()).ok();
        let (origin, surface_file) = origin_of(&record.scan_config);
        let surface = match (&origin, surface_file) {
            (PassOrigin::File { .. }, Some(file)) => Some(Arc::new(files::resolve(dir, &file).map_err(|e| e.to_string()).and_then(|f| read_surface(&f)).map_err(|e| format!("the surface of {} cannot be read ({e})", record.name))?)),
            (PassOrigin::File { .. }, None) => return Err(format!("{} is an imported pass without a surface file", record.name)),
            _ => None,
        };
        let edit = match record.scan_config.get(CLEANED_KEY).and_then(|v| v.as_str()) {
            Some(file) => Some(Arc::new(read_cleaned(dir, record.id, file).map_err(|e| format!("the cleaned surface of {} cannot be read ({e})", record.name))?)),
            None => None,
        };
        let rgb_keyframes = match record.scan_config.get(RGB_KEYFRAMES_KEY).and_then(|v| v.as_str()) {
            Some(file) => read_rgb_keyframes(dir, file).map_err(|e| format!("the colour keyframes of {} cannot be read ({e})", record.name))?,
            None => Vec::new(),
        };
        let colour_session = record
            .scan_config
            .get(COLOUR_SESSION_KEY)
            .and_then(|v| v.as_str())
            .and_then(|file| read_colour_session(dir, file));
        let whole_basis_now = whole_pass_basis(
            record.frames,
            kfs.iter().filter(|k| !k.discarded).count(),
            surface.as_ref().map_or(0, |s| s.points.len()),
        );
        passes.push(StoredPass {
            colour_session,
            id: record.id,
            name: record.name.clone(),
            frames: record.frames,
            visible: record.visible,
            meta: PassMeta {
                scan_config,
                device,
                transform: record.transform,
                alignment: with_doubt(alignment_state(&record.alignment), record),
                weight: record.weight,
                included: record.included,
                start: if record.start == "same_position" { PassStart::SamePosition } else { PassStart::Moved },
                raw_recording: record.raw_recording.clone(),
                origin,
                // Optional (passes captured before capture records existed have none).
                capture: crate::capture::read(dir, record.id).map(|c| std::sync::Arc::new(std::sync::Mutex::new(c))),
                table_cut: record.table_cut.as_ref().and_then(known_table),
                // Only for the cleaned surface it was set on: an older version keeps the fields
                // when it resets or cleans the pass again, and they then mean nothing. An object
                // set for the whole pass (nothing had to be removed, so there is no cleaned
                // surface) stays set while the pass has none: it cannot have been cleaned by a
                // version that does not know the flag.
                track_basis: record.other.get(TRACK_BASIS_FIELD).and_then(|v| v.as_str()).and_then(track_basis_from_name),
                dense_marker_fusion: record.other.get(DENSE_MARKER_FUSION_FIELD).and_then(|v| v.as_bool()).unwrap_or(false),
                marker_line_pieces: record.other.get(MARKER_LINE_PIECES_FIELD).and_then(|v| v.as_bool()).unwrap_or(false),
                object_set: record.other.get(OBJECT_SET_FIELD).and_then(|v| v.as_bool()).unwrap_or(false)
                    && match edit.as_deref() {
                        Some(e) => record.other.get(OBJECT_SET_SURFACE_FIELD).and_then(|v| v.as_str()) == Some(surface_fingerprint(e).as_str()),
                        // Empty: written by a build that did not record the basis; kept.
                        None => record.other.get(OBJECT_SET_SURFACE_FIELD).and_then(|v| v.as_str()).is_none_or(|f| f.is_empty() || f == whole_basis_now),
                    },
                marker_map: read_marker_map(dir, record.id),
            },
            keyframes: {
                let mut kf: Vec<KeyframeData> = kfs.into_iter().map(from_record).collect();
                let views_file = dir.join(files::views_path(record.id));
                if views_file.is_file() {
                    match files::read_keyframe_views(&views_file) {
                        Ok(views) => apply_views(&mut kf, views),
                        Err(e) => log::warn!("the keyframe views of pass {} are ignored: {e}", record.id),
                    }
                }
                kf
            },
            surface,
            edit,
            rgb_keyframes,
            // Optional: a missing or unreadable file only means it is computed again.
            mask: std::fs::read(dir.join(mask_path(record.id))).ok().and_then(|b| crate::isolation::ObjectMask::from_bytes(&b)).map(Arc::new),
            markers: read_markers(dir, record.id),
        });
    }
    let output = |kind: &str| file.outputs.iter().find(|o| o.kind == kind);
    // (An output that cannot be read, also one named outside the folder, is left out.)
    let cloud = |o: &OutputRecord| files::resolve(dir, &o.file).ok().and_then(|f| scancraft_io::load_ply(f).ok()).map(|(c, _)| c);
    let merged = output("merged").and_then(|o| cloud(o).map(|c| (c, o.passes.clone())));
    let cleaned = output("cleaned").and_then(cloud);
    let mesh = output("mesh").and_then(|o| files::resolve(dir, &o.file).ok()).and_then(|f| scancraft_io::load_ply(f).ok()).and_then(|(_, m)| m);
    let merged_table_cut = file.merged_table_cut.as_ref().and_then(known_table);
    Ok(StoredProject { name: file.name, reference: file.reference_pass, next_pass_id: file.next_pass_id, passes, merged, merged_table_cut, cleaned, mesh, settings: file.settings, notes: file.notes })
}

/// Where a pass keeps the stored marker map it was tracked against (Global Marker step 2).
pub fn marker_map_path(id: u32) -> String {
    format!("{}/marker_map.json", scancraft_io::project::pass_dir(id))
}

fn write_marker_map(path: &Path, map: &scancraft_markers::StoredMarkerMap) -> Result<(), String> {
    let parent = path.parent().ok_or_else(|| format!("{} has no folder", path.display()))?;
    std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    let json = serde_json::to_string_pretty(map).map_err(|e| e.to_string())?;
    let tmp = path.with_extension("json.tmp");
    std::fs::write(&tmp, json).map_err(|e| format!("cannot write {}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, path).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

/// A pass's stored marker map; a missing or unreadable file means none (the pass keeps its
/// placement, which is all the project needs; the map only matters for continuing the pass).
fn read_marker_map(dir: &Path, id: u32) -> Option<Arc<scancraft_markers::StoredMarkerMap>> {
    let path = dir.join(marker_map_path(id));
    if !path.is_file() {
        return None;
    }
    match scancraft_markers::StoredMarkerMap::load(&path) {
        Ok(m) => Some(Arc::new(m)),
        Err(e) => {
            log::warn!("the marker map of pass {id} is ignored: {e}");
            None
        }
    }
}

/// A Plane Cut as the project file keeps it.
/// The pass field that says the user set the pass's object ([`PassMeta::object_set`]). Kept in
/// the record's unknown fields (`scancraft-io` does not know it).
pub const OBJECT_SET_FIELD: &str = "object_set";

/// ...and the fingerprint of the cleaned surface it was set for (hex): an older version that
/// resets or cleans the pass again carries both fields over unchanged, and the flag then no
/// longer matches the surface.
pub const OBJECT_SET_SURFACE_FIELD: &str = "object_set_surface";

/// The pass field that keeps a [`PlacementDoubt`] (in the record's unknown fields, which
/// `scancraft-io` does not know): `{"ratio": 0.98 | null, "alternative": false, "pose": [tx, ty,
/// tz, qx, qy, qz, qw]}`, or `null` for a confident placement. Written also as `null`: saving over
/// a project file carries a field the new record lacks over from the old file
/// (`carry_unknown_fields`), which would bring back a doubt the user has since resolved.
pub const PLACEMENT_DOUBT_FIELD: &str = "placement_doubt";

/// The pass field that keeps the wall a pass was placed through ([`AlignState::wall`]):
/// `{"thickness_mm", "spread_mm", "fraction", "reverse_fraction", "supporting", "tried", "pose":
/// [...]}` or `null`. Written also as `null` (see [`PLACEMENT_DOUBT_FIELD`]); read only while the
/// pass is still at the pose it was saved with.
pub const THROUGH_WALL_FIELD: &str = "through_wall";

/// The pass field that says the pass was fused by the Full-field HD + Marker rules
/// ([`PassMeta::dense_marker_fusion`]): `true`. Optional; passes from before the rules have none.
pub const DENSE_MARKER_FUSION_FIELD: &str = "dense_marker_fusion";

/// Project file field of a pass whose marker detector runs the short laser-line-piece rules
/// ([`PassMeta::marker_line_pieces`]): `true`. Optional; passes from before the rules have none and
/// are rebuilt, continued and replayed without them.
pub const MARKER_LINE_PIECES_FIELD: &str = "marker_line_pieces";

/// The pass field that holds what the live mask's tracker model was made on
/// ([`PassMeta::track_basis`]): `"scene"` or `"object"`. Optional; older files have none.
pub const TRACK_BASIS_FIELD: &str = "track_basis";

fn track_basis_name(basis: scancraft_io::live_mask::TrackBasis) -> Option<&'static str> {
    use scancraft_io::live_mask::TrackBasis;
    match basis {
        TrackBasis::Scene => Some("scene"),
        TrackBasis::Object => Some("object"),
        // Only read from version 1 files: nothing to keep.
        TrackBasis::Legacy => None,
    }
}

fn track_basis_from_name(name: &str) -> Option<scancraft_io::live_mask::TrackBasis> {
    use scancraft_io::live_mask::TrackBasis;
    match name {
        "scene" => Some(TrackBasis::Scene),
        "object" => Some(TrackBasis::Object),
        _ => None,
    }
}

/// The pass field that keeps the accepted placement's direction check ("Both ways") with its
/// pose, the way Align All's `GraphEdge` keeps its `reverse_check`: `{"pose": [...], "check":
/// {"reverse": …, "agreement": …, "consistency": "…", "reverse_check": …, "consistent": …,
/// "runs": …, "agreeing": …, "object_only": …}}`, or `null` when there is none (written also as
/// `null`, for the same carry-over reason as [`PLACEMENT_DOUBT_FIELD`]). The rival placement of
/// an ambiguity is not saved: after Accept the pass's own "Ambiguous" line carries that.
pub const ALIGN_CHECK_FIELD: &str = "align_check";

/// Farthest an opened pass may be from the pose its doubt was saved with (mm, and the same
/// number as a quaternion component).
const DOUBT_POSE_TOLERANCE: f32 = 1e-3;

/// `pose` saved with a pass field is the pass's own pose: does `v`'s `pose` still match `record`?
/// An older version keeps the field when it aligns the pass again, so it only counts while the
/// pass is at the pose it was saved with.
fn saved_at_the_pose(v: &serde_json::Value, record: &PassRecord) -> bool {
    let Some(pose) = v.get("pose").and_then(|p| p.as_array()) else { return false };
    let now = {
        let (t, q) = (record.transform.translation, record.transform.rotation);
        [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
    };
    pose.len() == 7 && pose.iter().zip(now).all(|(a, b)| a.as_f64().is_some_and(|a| (a as f32 - b).abs() <= DOUBT_POSE_TOLERANCE * b.abs().max(1.0)))
}

/// "Both ways" as the project file keeps it ([`ALIGN_CHECK_FIELD`]).
fn align_check_value(alignment: AlignState, pose: &Transform) -> serde_json::Value {
    let Some(c) = alignment.check() else { return serde_json::Value::Null };
    let (t, q) = (pose.translation, pose.rotation);
    let agreement = |a: scancraft_align::Agreement| serde_json::json!({ "rotation_deg": a.rotation_deg, "offset_mm": a.offset_mm });
    serde_json::json!({
        "pose": [t.x, t.y, t.z, q.x, q.y, q.z, q.w],
        "check": {
            "reverse": quality_value(c.reverse),
            "agreement": c.agreement.map(agreement),
            "consistency": consistency_key(c.consistency),
            "reverse_check": c.reverse_check.map(agreement),
            "consistent": c.consistent,
            "runs": c.runs,
            "agreeing": c.agreeing,
            "object_only": c.object_only,
        }
    })
}

/// `quality` as the project file's alignment record keeps it (the same fields, so one reader).
fn quality_value(q: scancraft_align::Quality) -> serde_json::Value {
    serde_json::to_value(alignment_record(AlignState::aligned(AlignMethod::Auto, Some(q)))).unwrap_or_default()
}

/// [`quality_value`] back. Anything missing reads as not measured.
fn quality_from_value(v: &serde_json::Value) -> Option<scancraft_align::Quality> {
    let record: AlignmentRecord = serde_json::from_value(v.clone()).ok()?;
    match alignment_state(&record) {
        AlignState::Aligned { quality, .. } => quality,
        _ => None,
    }
}

fn consistency_key(c: scancraft_align::Consistency) -> &'static str {
    use scancraft_align::Consistency;
    match c {
        Consistency::NotChecked => "not_checked",
        Consistency::BothDirections => "both_directions",
        Consistency::ReverseIcp => "reverse_icp",
        Consistency::Unconfirmed => "unconfirmed",
    }
}

fn consistency_from_key(key: &str) -> scancraft_align::Consistency {
    use scancraft_align::Consistency;
    match key {
        "both_directions" => Consistency::BothDirections,
        "reverse_icp" => Consistency::ReverseIcp,
        "unconfirmed" => Consistency::Unconfirmed,
        _ => Consistency::NotChecked,
    }
}

/// The check saved with `record` for the pass at its pose, if any ([`ALIGN_CHECK_FIELD`]).
fn align_check_from(record: &PassRecord) -> Option<AlignCheck> {
    let v = record.other.get(ALIGN_CHECK_FIELD)?;
    if !saved_at_the_pose(v, record) {
        return None;
    }
    let c = v.get("check")?;
    let agreement = |a: &serde_json::Value| Some(scancraft_align::Agreement { rotation_deg: a.get("rotation_deg")?.as_f64()? as f32, offset_mm: a.get("offset_mm")?.as_f64()? as f32 });
    Some(AlignCheck {
        reverse: quality_from_value(c.get("reverse")?)?,
        agreement: c.get("agreement").and_then(agreement),
        consistency: consistency_from_key(c.get("consistency")?.as_str()?),
        reverse_check: c.get("reverse_check").and_then(agreement),
        consistent: c.get("consistent")?.as_bool()?,
        runs: c.get("runs")?.as_u64()? as usize,
        agreeing: c.get("agreeing")?.as_u64()? as usize,
        object_only: c.get("object_only")?.as_bool()?,
        // Not shown after Accept: the pass's own doubt line carries an ambiguity then.
        ambiguity: None,
        // The pass's own `through_wall` field says it (read with the doubt).
        through_wall: None,
    })
}

/// The pass field for the doubt over `alignment` at `pose` ([`PLACEMENT_DOUBT_FIELD`]).
fn placement_doubt_value(alignment: AlignState, pose: &Transform) -> serde_json::Value {
    let Some(d) = alignment.doubt() else { return serde_json::Value::Null };
    let (t, q) = (pose.translation, pose.rotation);
    serde_json::json!({ "ratio": d.ratio, "alternative": d.alternative, "weak_wall": d.weak_wall, "pose": [t.x, t.y, t.z, q.x, q.y, q.z, q.w] })
}

/// The pass field for the wall `alignment` was found through, at `pose` ([`THROUGH_WALL_FIELD`]).
fn through_wall_value(alignment: AlignState, pose: &Transform) -> serde_json::Value {
    let Some(w) = alignment.wall() else { return serde_json::Value::Null };
    let (t, q) = (pose.translation, pose.rotation);
    serde_json::json!({
        "thickness_mm": w.thickness_mm,
        "spread_mm": w.spread_mm,
        "fraction": w.fraction,
        "reverse_fraction": w.reverse_fraction,
        "supporting": w.supporting,
        "tried": w.tried,
        "pose": [t.x, t.y, t.z, q.x, q.y, q.z, q.w],
    })
}

/// [`through_wall_value`] back.
fn through_wall_from(record: &PassRecord) -> Option<scancraft_align::ThroughWall> {
    let v = record.other.get(THROUGH_WALL_FIELD)?;
    if !saved_at_the_pose(v, record) {
        return None;
    }
    let f = |key: &str| v.get(key).and_then(|x| x.as_f64()).map(|x| x as f32);
    let n = |key: &str| v.get(key).and_then(|x| x.as_u64()).map(|x| x as usize);
    Some(scancraft_align::ThroughWall { thickness_mm: f("thickness_mm")?, spread_mm: f("spread_mm")?, fraction: f("fraction")?, reverse_fraction: f("reverse_fraction")?, supporting: n("supporting")?, tried: n("tried")? })
}

/// `state` with the doubt saved in `record`. An older version keeps the field as it is when it
/// aligns the pass again, so the doubt only counts while the pass is aligned at the pose it was
/// saved with; anything else (no field, `null`, a broken one) reads as a confident placement.
fn with_doubt(state: AlignState, record: &PassRecord) -> AlignState {
    let AlignState::Aligned { method, quality, .. } = state else { return state };
    let wall = through_wall_from(record);
    let doubt = record.other.get(PLACEMENT_DOUBT_FIELD).and_then(|v| {
        if !saved_at_the_pose(v, record) {
            return None;
        }
        Some(PlacementDoubt { ratio: v.get("ratio").and_then(|r| r.as_f64()).map(|r| r as f32), alternative: v.get("alternative").and_then(|a| a.as_bool()).unwrap_or(false), weak_wall: v.get("weak_wall").and_then(|a| a.as_bool()).unwrap_or(false) })
    });
    let check = align_check_from(record);
    AlignState::Aligned { method, quality, doubt, check, wall }
}

/// The fingerprint of a cleaned surface's positions, as saved with `object_set`.
fn surface_fingerprint(edit: &PointCloud) -> String {
    format!("{:016x}", crate::isolation::fingerprint(edit.points.iter().map(|p| Vec3::from(p.position))))
}

/// The pass record's own fields for `object_set`. Written also when `false`: saving over a
/// project file carries a field the new record lacks over from the old file
/// (`carry_unknown_fields`), which would bring back a flag Reset Cleaning cleared.
fn object_set_fields(object_set: bool, edit: Option<&PointCloud>, whole_basis: &str) -> serde_json::Map<String, serde_json::Value> {
    let mut m = serde_json::Map::new();
    // An object set for the whole pass has no cleaned surface: its "fingerprint" is the basis of
    // the pass as a whole (frame count, kept keyframes, imported points), so a later load can see
    // that the pass has changed since (`whole_pass_basis`).
    let surface = match (object_set, edit) {
        (false, _) => String::new(),
        (true, Some(e)) => surface_fingerprint(e),
        (true, None) => whole_basis.to_string(),
    };
    m.insert(OBJECT_SET_FIELD.to_string(), serde_json::Value::Bool(object_set));
    m.insert(OBJECT_SET_SURFACE_FIELD.to_string(), serde_json::Value::String(surface));
    m
}

/// What an object accepted for a whole (uncleaned) pass was judged on: the frames captured, the
/// keyframes kept and the points of an imported surface. A pass that was continued or had a frame
/// discarded or restored since (by a version that does not take the choice back) no longer
/// matches, and the choice is dropped when the project is read.
fn whole_pass_basis(frames: u64, kept_keyframes: usize, surface_points: usize) -> String {
    format!("pass:{frames}:{kept_keyframes}:{surface_points}")
}

fn table_cut_record(t: &scancraft_fusion::KnownTable) -> files::TableCutRecord {
    files::TableCutRecord { normal: t.plane.normal.to_array(), d: -t.plane.normal.dot(t.plane.point), margin_mm: t.margin_mm, centre: t.centre.to_array() }
}

/// A saved Plane Cut; `None` for a broken one (no usable normal).
fn known_table(r: &files::TableCutRecord) -> Option<scancraft_fusion::KnownTable> {
    let normal = Vec3::from_array(r.normal).try_normalize()?;
    let centre = Vec3::from_array(r.centre);
    if !(r.d.is_finite() && r.margin_mm.is_finite() && centre.is_finite()) {
        return None;
    }
    // The plane's point: the centre dropped onto the plane.
    let point = centre - normal * (normal.dot(centre) + r.d);
    Some(scancraft_fusion::KnownTable { plane: scancraft_fusion::SupportPlane { point, normal }, margin_mm: r.margin_mm, centre })
}

/// A loaded pass with its tracker rebuilt and its surface placed in the project frame.
pub struct LoadedPass {
    pub stored: StoredPass,
    pub tracker: Tracker,
    pub points: Vec<Point3D>,
    pub keyframes: Vec<KeyframeInfo>,
}

/// Rebuilds a stored pass's tracker (the expensive part of opening a project). An imported pass
/// gets an empty tracker and its fixed surface.
pub fn rebuild(mut stored: StoredPass) -> LoadedPass {
    let config = tracker_config(
        &stored.meta.scan_config,
        stored.meta.device.as_ref(),
        stored.meta.dense_marker_fusion,
    );
    let kfs = std::mem::take(&mut stored.keyframes)
        .into_iter()
        .map(Keyframe::from_data)
        .collect();
    let mut tracker = Tracker::from_keyframes(config, kfs);
    if let Some(session) = stored.colour_session.take() {
        // The Continue worker takes this typed payload exactly like a live session's. Keeping it
        // on the tracker also lets a save without Continue preserve the sidecar unchanged.
        tracker.stash_session_payload(session);
    }
    let own = match (&stored.edit, &stored.surface) {
        (Some(edit), _) => edit.points.clone(),
        (None, Some(surface)) => surface.points.clone(),
        (None, None) => tracker.fused_points(),
    };
    let points = display_points(own, &stored.rgb_keyframes, &stored.meta.transform);
    // The browser's frame list shows keyframes; a pose-led pass also stores every fused frame
    // (its points are needed for the rebuild) and those are not listed.
    let keyframes = KeyframeInfo::list(&tracker);
    LoadedPass { stored, tracker, points, keyframes }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_align::synthetic;
    use scancraft_core::PointCloud;

    #[test]
    fn a_full_field_marker_pass_tracker_starts_with_the_dense_marker_rules_and_others_do_not() {
        use scancraft_driver::TrackingMode;
        for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker] {
            let config = ScanConfig { light: LightSource::FullFieldHd, tracking, ..ScanConfig::default() };
            let t = tracker_config(&config, None, true);
            assert_eq!(t.dense_marker, Some(scancraft_slam::DenseMarkerFusion::default()), "{tracking:?}");
            assert_eq!(t.noise.surface.min_observations, scancraft_slam::DenseMarkerFusion::default().min_observations);
            assert_eq!(t.noise.carve_margin_mm, scancraft_slam::DenseMarkerFusion::default().carve_margin_mm);
        }
        // A pass fused before the rules (no flag) is rebuilt, and so continued, with its plain fusion.
        let ff_marker = ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        let old = tracker_config(&ff_marker, None, false);
        assert_eq!(old.dense_marker, None);
        assert_eq!(old.noise.surface.min_observations, 0);
        assert!(PassMeta::new(ff_marker.clone(), None, PassStart::Moved).dense_marker_fusion, "a new pass is fused with the rules");
        assert!(!PassMeta::new(ScanConfig { tracking: TrackingMode::Feature, ..ff_marker }, None, PassStart::Moved).dense_marker_fusion);
        // Feature tracking (ICP) and laser lines (pose-led) keep their fusion exactly.
        for (light, tracking) in [
            (LightSource::FullFieldHd, TrackingMode::Feature),
            (LightSource::CrossLines, TrackingMode::Marker),
            (LightSource::SingleLine, TrackingMode::Marker),
            (LightSource::VcselRapid, TrackingMode::Feature),
        ] {
            let config = ScanConfig { light, tracking, ..ScanConfig::default() };
            let t = tracker_config(&config, None, true);
            assert_eq!(t.dense_marker, None, "{light:?} + {tracking:?}");
            assert_eq!(t.noise.carve_margin_mm, NoiseConfig::default().carve_margin_mm);
            assert_eq!(t.noise.surface.merge_along_normal_mm, 0.0);
            assert_eq!(t.noise.surface.min_observations, 0);
        }
    }

    /// A tracker fed with synthetic views of the test object.
    #[test]
    fn a_laser_pass_tracker_starts_with_the_pose_spread_output_rule() {
        for light in [LightSource::CrossLines, LightSource::SingleLine] {
            let config = ScanConfig { light, ..ScanConfig::default() };
            assert_eq!(
                tracker_config(&config, None, true).noise.surface.min_view_spread_mm,
                POSE_LED_MIN_VIEW_SPREAD_MM,
                "{light:?} is pose-led"
            );
        }
        for light in [LightSource::FullFieldHd, LightSource::VcselRapid, LightSource::HybridHd] {
            let config = ScanConfig { light, ..ScanConfig::default() };
            assert_eq!(tracker_config(&config, None, true).noise.surface.min_view_spread_mm, 0.0, "{light:?} is dense depth");
        }
    }

    fn tracker_for(views: &[Transform]) -> Tracker {
        let obj = synthetic::object(1.0);
        let mut rng = scancraft_align::cloud::Rng::new(1);
        let mut t = Tracker::new();
        for pose in views {
            let seen = synthetic::observe(&obj, pose, 0.1, &mut rng);
            let cloud = PointCloud::from_points(seen.iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect());
            t.register_frame(&cloud);
        }
        t
    }

    #[test]
    fn project_round_trips_through_a_folder() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-project-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let views = synthetic::ring(Vec3::ZERO, 0.6, 0.0, 0.5, 6, 260.0);
        let mut tracker = tracker_for(&views);
        let first = tracker.keyframes()[1].id;
        tracker.set_discarded(first, true);
        let mut aligned = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
        aligned.transform = scancraft_align::rigid(Quat::from_rotation_x(2.0), Vec3::new(1.0, 2.0, 3.0));
        aligned.alignment = AlignState::aligned(AlignMethod::AllPasses, Some(Quality { overlap: 0.4, rmse_mm: 0.2, visibility_conflict: 0.01, inliers: 1000, ..Quality::NONE }));
        aligned.weight = 3.0;
        aligned.included = false;
        let mut reference = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
        reference.alignment = AlignState::Reference;
        let keyframes: Vec<KeyframeData> = tracker.keyframes().iter().map(Keyframe::to_data).collect();
        let merged = PointCloud::from_points(vec![Point3D::new([1.0, 2.0, 3.0])]);
        let project = StoredProject {
            name: "Test".into(),
            reference: Some(1),
            next_pass_id: 3,
            passes: vec![
                StoredPass {
                    colour_session: None,
                    id: 1,
                    name: "Pass 1".into(),
                    frames: 10,
                    visible: true,
                    meta: reference,
                    keyframes: keyframes.clone(),
                    surface: None,
                    edit: None,
                    rgb_keyframes: Vec::new(),
                    mask: None,
                    markers: Vec::new(),
                },
                StoredPass {
                    colour_session: None,
                    id: 2,
                    name: "Flipped".into(),
                    frames: 20,
                    visible: false,
                    meta: aligned.clone(),
                    keyframes: keyframes.clone(),
                    surface: None,
                    edit: None,
                    rgb_keyframes: Vec::new(),
                    mask: None,
                    markers: Vec::new(),
                },
            ],
            merged: Some((merged, vec![1])),
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({ "min_mm": 150.0 }),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        let loaded = load(&dir).unwrap();
        assert_eq!(loaded.name, "Test");
        assert_eq!(loaded.reference, Some(1));
        assert_eq!(loaded.next_pass_id, 3);
        assert_eq!(loaded.passes.len(), 2);
        let p = &loaded.passes[1];
        assert_eq!((p.name.as_str(), p.frames, p.visible), ("Flipped", 20, false));
        assert_eq!(p.meta.transform, aligned.transform);
        assert_eq!(p.meta.alignment, aligned.alignment);
        assert_eq!((p.meta.weight, p.meta.included), (3.0, false));
        assert_eq!(p.keyframes, keyframes);
        assert_eq!(loaded.merged.as_ref().map(|(c, from)| (c.len(), from.clone())), Some((1, vec![1])));
        // The rebuilt tracker gives the same model, placed by the pass's transform.
        let rebuilt = rebuild(loaded.passes.into_iter().nth(1).unwrap());
        assert_eq!(rebuilt.tracker.fused_points().len(), tracker.fused_points().len());
        assert!(rebuilt.keyframes[1].discarded);
        let expected = place(tracker.fused_points(), &aligned.transform);
        assert!((Vec3::from(rebuilt.points[0].position) - Vec3::from(expected[0].position)).length() < 1e-3);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A small coloured patch with normals, as an imported scan.
    fn surface() -> Arc<PointCloud> {
        let normal = Vec3::new(-0.1, 0.0, 1.0).normalize().to_array();
        let points = (0..500)
            .map(|i| {
                let (u, v) = ((i % 25) as f32, (i / 25) as f32);
                Point3D::new([u, v, 0.1 * u]).with_normal(normal).with_color(scancraft_core::ColorRgba::new(10 + (i % 200) as u8, 20, 30, 255))
            })
            .collect();
        Arc::new(PointCloud::from_points(points))
    }

    #[test]
    fn imported_and_added_passes_round_trip() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-imported-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let views = synthetic::ring(Vec3::ZERO, 0.6, 0.0, 0.5, 4, 260.0);
        let keyframes: Vec<KeyframeData> = tracker_for(&views).keyframes().iter().map(Keyframe::to_data).collect();
        let mut reference = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
        reference.alignment = AlignState::Reference;
        reference.origin = PassOrigin::Project { source: "Bracket".into() };
        let mut imported = PassMeta::imported("shell.ply".into());
        imported.transform = scancraft_align::rigid(Quat::from_rotation_y(0.7), Vec3::new(-4.0, 5.0, 6.0));
        imported.alignment = AlignState::aligned(AlignMethod::AllPasses, None);
        let s = surface();
        let project = StoredProject {
            name: "Imports".into(),
            reference: Some(1),
            next_pass_id: 3,
            passes: vec![
                StoredPass {
                    colour_session: None,
                    id: 1,
                    name: "Pass 1".into(),
                    frames: 4,
                    visible: true,
                    meta: reference,
                    keyframes: keyframes.clone(),
                    surface: None,
                    edit: None,
                    rgb_keyframes: Vec::new(),
                    mask: None,
                    markers: Vec::new(),
                },
                StoredPass {
                    colour_session: None,
                    id: 2,
                    name: "shell.ply".into(),
                    frames: 0,
                    visible: true,
                    meta: imported.clone(),
                    keyframes: Vec::new(),
                    surface: Some(Arc::clone(&s)),
                    edit: None,
                    rgb_keyframes: Vec::new(),
                    mask: None,
                    markers: Vec::new(),
                },
            ],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        assert!(dir.join(surface_path(2)).is_file());
        let loaded = load(&dir).unwrap();
        assert_eq!(loaded.passes[0].meta.origin, PassOrigin::Project { source: "Bracket".into() });
        assert!(loaded.passes[0].surface.is_none());
        let p = &loaded.passes[1];
        assert_eq!(p.meta.origin, PassOrigin::File { source: "shell.ply".into() });
        assert_eq!((p.meta.transform, p.meta.alignment), (imported.transform, imported.alignment));
        assert!(p.keyframes.is_empty());
        let back = p.surface.as_ref().expect("the imported surface is stored");
        assert_eq!(back.len(), s.len());
        for (a, b) in back.points.iter().zip(&s.points) {
            assert_eq!(a.position, b.position);
            assert_eq!(a.color, b.color);
            assert!((Vec3::from(a.normal) - Vec3::from(b.normal)).length() < 1e-5);
        }
        // Rebuilt, it is its surface placed by its transform, with an empty tracker.
        let rebuilt = rebuild(loaded.passes.into_iter().nth(1).unwrap());
        assert!(rebuilt.tracker.keyframes().is_empty() && rebuilt.keyframes.is_empty());
        let expected = place(s.points.clone(), &imported.transform);
        assert!((Vec3::from(rebuilt.points[7].position) - Vec3::from(expected[7].position)).length() < 1e-4);
        // A missing surface file is reported, not opened as an empty pass.
        std::fs::remove_file(dir.join(surface_path(2))).unwrap();
        assert!(load(&dir).err().is_some_and(|e| e.contains("shell.ply")));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_cleaned_pass_round_trips_with_its_observation_counts() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-cleaned-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut meta = PassMeta::imported("shell.ply".into());
        meta.alignment = AlignState::Reference;
        let s = surface();
        let mut edit = PointCloud::from_points(s.points[..300].to_vec());
        for (i, p) in edit.points.iter_mut().enumerate() {
            p.confidence = (1 + i % 7) as f32;
        }
        let edit = Arc::new(edit);
        let mut project = StoredProject {
            name: "Cleaned".into(),
            reference: Some(1),
            next_pass_id: 2,
            passes: vec![StoredPass {
                colour_session: None,
                id: 1,
                name: "shell.ply".into(),
                frames: 0,
                visible: true,
                meta,
                keyframes: Vec::new(),
                surface: Some(Arc::clone(&s)),
                edit: Some(Arc::clone(&edit)),
                rgb_keyframes: Vec::new(),
                mask: None,
                markers: Vec::new(),
            }],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        let loaded = load(&dir).unwrap();
        let back = loaded.passes[0].edit.as_ref().expect("the cleaning is stored");
        assert_eq!(back.len(), 300);
        assert!(back.points.iter().zip(&edit.points).all(|(a, b)| a.position == b.position && a.confidence == b.confidence));
        assert_eq!(loaded.passes[0].surface.as_ref().map(|s| s.len()), Some(500), "the imported surface is kept as well");
        let rebuilt = rebuild(loaded.passes.into_iter().next().unwrap());
        assert_eq!(rebuilt.points.len(), 300, "an opened cleaned pass shows its cleaned surface");
        // Saved again without cleaning, the files go and the pass opens as imported.
        project.passes[0].edit = None;
        save(&dir, &project).unwrap();
        assert!(!dir.join(cleaned_path(1)).exists() && !dir.join(cleaned_counts_path(1)).exists());
        assert!(load(&dir).unwrap().passes[0].edit.is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The wall a pass was found through, and the doubt of a weak match, are saved with the pass
    /// and count only while it is at the pose they were saved with.
    #[test]
    fn a_through_wall_placement_round_trips_and_only_counts_at_the_pose_it_was_saved_with() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-wall-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut reference = PassMeta::imported("a.ply".into());
        reference.alignment = AlignState::Reference;
        let wall = scancraft_align::ThroughWall { thickness_mm: 3.7, spread_mm: 0.12, fraction: 0.97, reverse_fraction: 0.93, supporting: 2, tried: 3 };
        let weak = PlacementDoubt { ratio: None, alternative: false, weak_wall: true };
        let mut through = PassMeta::imported("b.ply".into());
        through.transform = Transform { rotation: Quat::from_rotation_x(3.0), translation: Vec3::new(10.0, 20.0, -5.0), scale: Vec3::ONE };
        through.alignment = AlignState::Aligned { method: AlignMethod::Auto, quality: None, doubt: Some(weak), check: None, wall: Some(wall) };
        let s = surface();
        let pass = |id: u32, meta: PassMeta| StoredPass {
            colour_session: None,
            id,
            name: format!("p{id}"),
            frames: 0,
            visible: true,
            meta,
            keyframes: Vec::new(),
            surface: Some(Arc::clone(&s)),
            edit: None,
            rgb_keyframes: Vec::new(),
            mask: None,
            markers: Vec::new(),
        };
        let project = StoredProject {
            name: "Wall".into(),
            reference: Some(1),
            next_pass_id: 3,
            passes: vec![pass(1, reference), pass(2, through)],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        let loaded = load(&dir).unwrap();
        let state = loaded.passes[1].meta.alignment;
        assert_eq!(state.wall(), Some(wall), "{state:?}");
        assert_eq!(state.doubt(), Some(weak), "{state:?}");
        assert_eq!(state.doubt().map(|d| d.headline()), Some("Weak match through a wall · not a confident result".to_string()));
        // Moved since (an older version re-aligned the pass): neither counts.
        let file = files::locate(&dir).unwrap().file;
        let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
        json["passes"][1]["transform"]["translation"][0] = serde_json::json!(55.0);
        std::fs::write(&file, serde_json::to_vec_pretty(&json).unwrap()).unwrap();
        let moved = load(&dir).unwrap().passes[1].meta.alignment;
        assert_eq!((moved.wall(), moved.doubt()), (None, None), "{moved:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_placement_doubt_round_trips_and_only_counts_at_the_pose_it_was_saved_with() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-doubt-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut reference = PassMeta::imported("a.ply".into());
        reference.alignment = AlignState::Reference;
        let doubt = PlacementDoubt { ratio: Some(0.84), alternative: true, weak_wall: false };
        let mut guess = PassMeta::imported("b.ply".into());
        guess.transform = Transform { rotation: Quat::from_rotation_z(2.0), translation: Vec3::new(12.5, -30.25, 4.0), scale: Vec3::ONE };
        guess.alignment = AlignState::Aligned { method: AlignMethod::AllPasses, quality: None, doubt: Some(doubt), check: None, wall: None };
        let mut sure = PassMeta::imported("c.ply".into());
        sure.alignment = AlignState::aligned(AlignMethod::Auto, None);
        let s = surface();
        let pass = |id: u32, meta: PassMeta| StoredPass {
            colour_session: None,
            id,
            name: format!("p{id}"),
            frames: 0,
            visible: true,
            meta,
            keyframes: Vec::new(),
            surface: Some(Arc::clone(&s)),
            edit: None,
            rgb_keyframes: Vec::new(),
            mask: None,
            markers: Vec::new(),
        };
        let mut project = StoredProject {
            name: "Doubt".into(),
            reference: Some(1),
            next_pass_id: 4,
            passes: vec![pass(1, reference), pass(2, guess), pass(3, sure)],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        let loaded = load(&dir).unwrap();
        assert_eq!(loaded.passes[1].meta.alignment.doubt(), Some(doubt), "{:?}", loaded.passes[1].meta.alignment);
        assert_eq!(loaded.passes[2].meta.alignment.doubt(), None);
        assert_eq!(loaded.passes[0].meta.alignment, AlignState::Reference);
        // Old projects have no field: a confident placement, as before.
        let file = files::locate(&dir).unwrap().file;
        let edit = |f: &dyn Fn(&mut serde_json::Value)| {
            let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
            f(&mut json["passes"][1]);
            std::fs::write(&file, serde_json::to_vec_pretty(&json).unwrap()).unwrap();
        };
        edit(&|p| {
            p.as_object_mut().unwrap().remove(PLACEMENT_DOUBT_FIELD);
        });
        assert_eq!(load(&dir).unwrap().passes[1].meta.alignment.doubt(), None, "no field");
        // An older version that moved the pass (aligned it again) keeps the field as it was:
        // it no longer counts.
        save(&dir, &project).unwrap();
        edit(&|p| p["transform"]["translation"][0] = serde_json::json!(13.5));
        assert_eq!(load(&dir).unwrap().passes[1].meta.alignment.doubt(), None, "the pass was moved since");
        // A resolved doubt is written as null, so saving over the file never brings it back.
        project.passes[1].meta.alignment = AlignState::aligned(AlignMethod::PointPairs, None);
        save(&dir, &project).unwrap();
        let json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
        assert!(json["passes"][1][PLACEMENT_DOUBT_FIELD].is_null(), "{}", json["passes"][1]);
        assert_eq!(load(&dir).unwrap().passes[1].meta.alignment.doubt(), None);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_dense_marker_fusion_flag_is_saved_and_old_files_have_none() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-dense-marker-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let s = surface();
        let pass = |id: u32, flag: bool| {
            let mut meta = PassMeta::imported(format!("{id}.ply"));
            meta.dense_marker_fusion = flag;
            StoredPass {
                colour_session: None,
                id,
                name: format!("p{id}"),
                frames: 0,
                visible: true,
                meta,
                keyframes: Vec::new(),
                surface: Some(Arc::clone(&s)),
                edit: None,
                rgb_keyframes: Vec::new(),
                mask: None,
                markers: Vec::new(),
            }
        };
        let project = StoredProject {
            name: "Dense".into(),
            reference: Some(1),
            next_pass_id: 3,
            passes: vec![pass(1, true), pass(2, false)],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        let flags: Vec<_> = load(&dir).unwrap().passes.iter().map(|p| p.meta.dense_marker_fusion).collect();
        assert_eq!(flags, vec![true, false]);
        let file = files::locate(&dir).unwrap().file;
        let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
        assert!(json["passes"][1].get(DENSE_MARKER_FUSION_FIELD).is_none(), "written only when set");
        for p in json["passes"].as_array_mut().unwrap() {
            p.as_object_mut().unwrap().remove(DENSE_MARKER_FUSION_FIELD);
        }
        std::fs::write(&file, serde_json::to_vec_pretty(&json).unwrap()).unwrap();
        assert!(load(&dir).unwrap().passes.iter().all(|p| !p.meta.dense_marker_fusion), "an older file: plain fusion");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_marker_line_pieces_flag_is_saved_and_old_files_have_none() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-line-pieces-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let s = surface();
        let pass = |id: u32, flag: bool| {
            let mut meta = PassMeta::imported(format!("{id}.ply"));
            meta.marker_line_pieces = flag;
            StoredPass {
                colour_session: None,
                id,
                name: format!("p{id}"),
                frames: 0,
                visible: true,
                meta,
                keyframes: Vec::new(),
                surface: Some(Arc::clone(&s)),
                edit: None,
                rgb_keyframes: Vec::new(),
                mask: None,
                markers: Vec::new(),
            }
        };
        let project = StoredProject {
            name: "LinePieces".into(),
            reference: Some(1),
            next_pass_id: 3,
            passes: vec![pass(1, true), pass(2, false)],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        let flags: Vec<_> = load(&dir).unwrap().passes.iter().map(|p| p.meta.marker_line_pieces).collect();
        assert_eq!(flags, vec![true, false]);
        let file = files::locate(&dir).unwrap().file;
        let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
        assert!(json["passes"][1].get(MARKER_LINE_PIECES_FIELD).is_none(), "written only when set");
        for p in json["passes"].as_array_mut().unwrap() {
            p.as_object_mut().unwrap().remove(MARKER_LINE_PIECES_FIELD);
        }
        std::fs::write(&file, serde_json::to_vec_pretty(&json).unwrap()).unwrap();
        assert!(load(&dir).unwrap().passes.iter().all(|p| !p.meta.marker_line_pieces), "an older file: the old detector");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_new_pass_has_the_line_piece_rules_off_by_default() {
        use scancraft_driver::{LightSource, ObjectType, ScanConfig, TrackingMode};
        // Without SCANCRAFT_MARKER_LINE_PIECES in the environment of the test run: off by default
        // since 2026-12-17 (they lost stickers crossed by a laser line on a recorded top pass).
        if scancraft_markers::line_pieces_env() != scancraft_markers::LinePiecesEnv::Unset {
            return;
        }
        let cfg = |light, object| ScanConfig { light, object, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        for (light, object) in [(LightSource::CrossLines, ObjectType::Dark), (LightSource::CrossLines, ObjectType::General), (LightSource::CrossLines, ObjectType::Outdoor), (LightSource::SingleLine, ObjectType::Dark), (LightSource::ParallelLines, ObjectType::Dark), (LightSource::FullFieldHd, ObjectType::Dark)] {
            assert!(!PassMeta::new(cfg(light, object), None, PassStart::Moved).marker_line_pieces, "{light:?} {object:?}");
        }
        assert!(!PassMeta::imported("x.ply".into()).marker_line_pieces);
    }

    #[test]
    fn the_basis_a_pass_was_tracked_on_is_saved_and_old_files_have_none() {
        use scancraft_io::live_mask::{GateDecision, LiveMaskEvent, TrackBasis};
        let dir = std::env::temp_dir().join(format!("scancraft-app-basis-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let s = surface();
        let pass = |id: u32, basis: Option<TrackBasis>| {
            let mut meta = PassMeta::imported(format!("{id}.ply"));
            meta.track_basis = basis;
            StoredPass {
                colour_session: None,
                id,
                name: format!("p{id}"),
                frames: 0,
                visible: true,
                meta,
                keyframes: Vec::new(),
                surface: Some(Arc::clone(&s)),
                edit: None,
                rgb_keyframes: Vec::new(),
                mask: None,
                markers: Vec::new(),
            }
        };
        let project = StoredProject {
            name: "Basis".into(),
            reference: Some(1),
            next_pass_id: 4,
            passes: vec![pass(1, Some(TrackBasis::Object)), pass(2, Some(TrackBasis::Scene)), pass(3, None)],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        let loaded = load(&dir).unwrap();
        let bases: Vec<_> = loaded.passes.iter().map(|p| p.meta.track_basis).collect();
        assert_eq!(bases, vec![Some(TrackBasis::Object), Some(TrackBasis::Scene), None]);
        // An older file has no field.
        let file = files::locate(&dir).unwrap().file;
        let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
        for p in json["passes"].as_array_mut().unwrap() {
            p.as_object_mut().unwrap().remove(TRACK_BASIS_FIELD);
        }
        std::fs::write(&file, serde_json::to_vec_pretty(&json).unwrap()).unwrap();
        assert!(load(&dir).unwrap().passes.iter().all(|p| p.meta.track_basis.is_none()));
        let _ = std::fs::remove_dir_all(&dir);

        // A pass saved before the field: the model basis is read from its recorded gates. The
        // first masked frame sets it and a frame on the object sets it for good.
        let gate = |frame_index: u64, decision: GateDecision, basis: TrackBasis| LiveMaskEvent::Gate { segment: 0, frame_index, decision, mask_device_index: frame_index, mask_seq: 0, erode_px: 0, basis };
        let with_log = |events: Vec<LiveMaskEvent>| {
            let mut meta = PassMeta::imported("x.ply".into());
            let mut log = crate::capture::CaptureLog::default();
            log.live_masks = events;
            meta.capture = Some(Arc::new(std::sync::Mutex::new(log)));
            meta
        };
        use GateDecision::{Hold, Masked, TrackOnly};
        assert_eq!(PassMeta::imported("x".into()).model_basis(), None, "no mask, no basis");
        assert_eq!(with_log(vec![gate(1, Hold, TrackBasis::Scene)]).model_basis(), None, "a held frame fused nothing");
        assert_eq!(with_log(vec![gate(1, Masked, TrackBasis::Object), gate(2, Masked, TrackBasis::Scene)]).model_basis(), Some(TrackBasis::Object));
        assert_eq!(with_log(vec![gate(1, Masked, TrackBasis::Scene), gate(2, TrackOnly, TrackBasis::Object)]).model_basis(), Some(TrackBasis::Scene), "a track-only frame fuses nothing");
        assert_eq!(with_log(vec![gate(1, Masked, TrackBasis::Scene), gate(9, Masked, TrackBasis::Object), gate(20, Masked, TrackBasis::Scene)]).model_basis(), Some(TrackBasis::Object), "the pass moved onto the object");
        assert_eq!(with_log(vec![gate(1, Masked, TrackBasis::Legacy)]).model_basis(), None, "a version 1 record: as it always was");
        let mut meta = with_log(vec![gate(1, Masked, TrackBasis::Scene), gate(9, Masked, TrackBasis::Object)]);
        meta.track_basis = Some(TrackBasis::Scene);
        assert_eq!(meta.model_basis(), Some(TrackBasis::Object), "the field is behind the log's last frames: the log wins where it knows more");
    }

    #[test]
    fn alignment_quality_and_object_labels_round_trip() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-quality-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut reference = PassMeta::imported("a.ply".into());
        reference.alignment = AlignState::Reference;
        let quality = Quality {
            overlap: 0.42,
            rmse_mm: 0.13,
            visibility_conflict: 0.02,
            inliers: 5321,
            shell: Some(scancraft_align::quality::Shell { pairs: 900, fraction: 0.3, offset_mm: -3.05, iqr_mm: 0.2, piercing: 0.001 }),
            below_support: 0.004,
            slide_mm: 1.7,
            weak: false,
        };
        let mut aligned = PassMeta::imported("b.ply".into());
        aligned.alignment = AlignState::aligned(AlignMethod::AllPasses, Some(quality));
        let s = surface();
        let object: Vec<bool> = (0..s.len()).map(|i| i % 3 != 0).collect();
        let kept = object.iter().filter(|o| **o).count();
        let mask = crate::isolation::ObjectMask { key: 0xDEAD_BEEF_1234, object, support: Some(scancraft_align::Plane::through(Vec3::new(0.0, 0.0, -1.0), Vec3::Z)), kept, fallback: false, unsure: None, kf_key: None, positions: None };
        let pass = |id: u32, meta: PassMeta, mask: Option<Arc<crate::isolation::ObjectMask>>| StoredPass {
            colour_session: None,
            id,
            name: format!("p{id}"),
            frames: 0,
            visible: true,
            meta,
            keyframes: Vec::new(),
            surface: Some(Arc::clone(&s)),
            edit: None,
            rgb_keyframes: Vec::new(),
            mask,
            markers: Vec::new(),
        };
        let project = StoredProject {
            name: "Quality".into(),
            reference: Some(1),
            next_pass_id: 3,
            passes: vec![pass(1, reference, None), pass(2, aligned, Some(Arc::new(mask.clone())))],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        let loaded = load(&dir).unwrap();
        match loaded.passes[1].meta.alignment {
            AlignState::Aligned { quality: Some(q), .. } => assert_eq!(q, quality, "every quality field comes back"),
            other => panic!("{other:?}"),
        }
        assert!(loaded.passes[0].mask.is_none());
        assert_eq!(loaded.passes[1].mask.as_deref(), Some(&mask), "the object labels come back");
        // A damaged labels file is ignored (computed again), not an error.
        std::fs::write(dir.join(mask_path(2)), b"junk").unwrap();
        assert!(load(&dir).unwrap().passes[1].mask.is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn marker_maps_round_trip_and_go_with_their_pass() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-markers-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut meta = PassMeta::imported("raw_preview.ply".into());
        meta.alignment = AlignState::Reference;
        let revo = PassMarker::from_revo(&scancraft_io::RevoMarker { centre: [108.9, 85.9, 260.6], normal: [0.0, 0.6, -0.8], radius_mm: 3.05, id: -1 });
        let tracked = PassMarker::tracked([1.0, 2.0, 3.0], true);
        let s = surface();
        let pass = |id: u32, markers: Vec<PassMarker>| StoredPass {
            colour_session: None,
            id,
            name: format!("p{id}"),
            frames: 0,
            visible: true,
            meta: meta.clone(),
            keyframes: Vec::new(),
            surface: Some(Arc::clone(&s)),
            edit: None,
            rgb_keyframes: Vec::new(),
            mask: None,
            markers,
        };
        let mut project = StoredProject {
            name: "Markers".into(),
            reference: Some(1),
            next_pass_id: 3,
            passes: vec![pass(1, vec![revo, tracked]), pass(2, Vec::new())],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        assert!(dir.join(files::markers_path(1)).is_file() && !dir.join(files::markers_path(2)).exists());
        let loaded = load(&dir).unwrap();
        let back = &loaded.passes[0].markers;
        assert_eq!(back.len(), 2);
        assert_eq!((back[0].centre, back[0].normal, back[0].radius_mm), (revo.centre, revo.normal, Some(3.05)));
        assert_eq!((back[1].centre, back[1].normal, back[1].radius_mm), (tracked.centre, None, None));
        assert!(!back[1].matched, "the match state of a capture is not saved");
        assert!(loaded.passes[1].markers.is_empty());
        // Rebuilt (Open Project, Add Project) the pass keeps them.
        assert_eq!(rebuild(loaded.passes.into_iter().next().unwrap()).stored.markers.len(), 2);
        // A damaged file loses the map, not the project.
        std::fs::write(dir.join(files::markers_path(1)), b"{").unwrap();
        assert!(load(&dir).unwrap().passes[0].markers.is_empty());
        // Saved without markers, the file goes.
        project.passes[0].markers.clear();
        save(&dir, &project).unwrap();
        assert!(!dir.join(files::markers_path(1)).exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn scaled_markers_follow_their_pass() {
        let m = PassMarker { centre: Vec3::new(0.1, 0.2, 0.3), normal: Some(Vec3::Z), radius_mm: Some(0.003), matched: false };
        let mm = m.scaled(1000.0);
        assert!((mm.centre - Vec3::new(100.0, 200.0, 300.0)).length() < 1e-3);
        assert_eq!(mm.normal, Some(Vec3::Z));
        assert!((mm.radius_mm.unwrap() - 3.0).abs() < 1e-5);
        assert_eq!(m.scaled(-1.0).normal, Some(-Vec3::Z), "a mirror flips the normal as it flips the surface's");
    }

    #[test]
    fn an_old_alignment_record_reads_as_partly_measured() {
        let r = AlignmentRecord { status: "aligned".into(), method: Some("auto".into()), overlap: Some(0.5), rmse_mm: Some(0.2), visibility_conflict: Some(0.01), ..Default::default() };
        let AlignState::Aligned { quality: Some(q), .. } = alignment_state(&r) else { panic!() };
        assert_eq!((q.overlap, q.rmse_mm, q.inliers, q.slide_mm), (0.5, 0.2, 1000, 0.0), "missing fields read as not measured");
        assert!(q.shell.is_none());
        // And the new fields are not written for a pass without quality.
        let json = serde_json::to_string(&alignment_record(AlignState::aligned(AlignMethod::Auto, None))).unwrap();
        assert!(!json.contains("shell") && !json.contains("inliers"), "{json}");
    }

    #[test]
    fn a_weakly_held_alignment_stays_flagged_across_a_save_and_reopen() {
        // Align All found the pass's overlap holds it weakly (a rim-only contact): the flag
        // belongs to the placement, and a saved project must not judge it Good again.
        let weak = Quality { overlap: 0.5, rmse_mm: 0.2, visibility_conflict: 0.01, inliers: 5000, weak: true, ..Quality::NONE };
        assert_ne!(weak.verdict(), scancraft_align::Verdict::Good, "the flag keeps the verdict off Good");
        let record = alignment_record(AlignState::aligned(AlignMethod::AllPasses, Some(weak)));
        let json = serde_json::to_string(&record).unwrap();
        assert!(json.contains("\"weak\":true"), "{json}");
        let back: AlignmentRecord = serde_json::from_str(&json).unwrap();
        let AlignState::Aligned { quality: Some(q), .. } = alignment_state(&back) else { panic!() };
        assert!(q.weak, "the saved weakness reads back");
        assert_ne!(q.verdict(), scancraft_align::Verdict::Good);
        // A confident pass writes no field, so older versions read it as before.
        let json = serde_json::to_string(&alignment_record(AlignState::aligned(AlignMethod::AllPasses, Some(weak)))).unwrap();
        let confident = Quality { weak: false, ..weak };
        let json_confident = serde_json::to_string(&alignment_record(AlignState::aligned(AlignMethod::AllPasses, Some(confident)))).unwrap();
        assert!(json.contains("weak") && !json_confident.contains("weak"), "{json_confident}");
        assert!(!alignment_state(&serde_json::from_str::<AlignmentRecord>(&json_confident).unwrap()).quality().unwrap().weak);
    }

    #[test]
    fn a_project_without_origins_loads_as_captured_passes() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-old-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut meta = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
        meta.alignment = AlignState::Reference;
        let project = StoredProject {
            name: "Old".into(),
            reference: Some(1),
            next_pass_id: 2,
            passes: vec![StoredPass {
                colour_session: None,
                id: 1,
                name: "Pass 1".into(),
                frames: 1,
                visible: true,
                meta,
                keyframes: Vec::new(),
                surface: None,
                edit: None,
                rgb_keyframes: Vec::new(),
                mask: None,
                markers: Vec::new(),
            }],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        // What older versions wrote: the scan settings without an origin.
        let json = std::fs::read_to_string(files::locate(&dir).unwrap().file).unwrap();
        assert!(!json.contains(&format!("\"{ORIGIN_KEY}\"")), "a captured pass stores no origin");
        let loaded = load(&dir).unwrap();
        assert_eq!(loaded.passes[0].meta.origin, PassOrigin::Captured);
        assert!(loaded.passes[0].surface.is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn rgb_keyframes_round_trip_through_a_project_folder() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-rgb-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut meta = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
        meta.alignment = AlignState::Reference;
        let cam = Arc::new(scancraft_core::ColorCamera {
            width: 32,
            height: 24,
            intrinsics: scancraft_core::PinholeIntrinsics { fx: 40.0, fy: 40.0, cx: 16.0, cy: 12.0 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: Vec3::new(-12.0, 0.0, 0.0),
        });
        let color_frame = scancraft_core::ColorFrame {
            image: scancraft_core::RgbImage { width: 32, height: 24, channels: 3, data: vec![180u8; 32 * 24 * 3] },
            jpeg: None,
            timestamp_ms: 120,
            camera: Some(cam.clone()),
        };
        let mut kf = scancraft_color::RgbKeyframe::new(
            3,
            &color_frame,
            cam.clone(),
            Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)),
            42.5,
            9,
        )
        .unwrap();
        kf.tracking_points = vec![(Vec2::new(4.0, 5.0), Vec3::new(6.0, 7.0, 500.0))];
        kf.repeat_mm = Some(12.5);
        let session = scancraft_color::ColourSessionData {
            keyframes: vec![scancraft_color::TrackKeyframeData {
                pose: Transform::from_translation(Vec3::new(7.0, 8.0, 9.0)),
                features: vec![scancraft_color::features::Feature {
                    pos: Vec2::new(3.0, 4.0),
                    angle: 0.25,
                    score: 9.0,
                    descriptor: [1, 2, 3, 4],
                }],
                world: vec![Vec3::new(10.0, 11.0, 500.0)],
                image: Some(Arc::new(scancraft_color::Gray {
                    width: 2,
                    height: 2,
                    data: vec![1, 2, 3, 4],
                })),
                repeat_mm: Some(12.5),
            }],
            repeat_seen: Some(12.5),
            repeat_provisional: None,
            camera: Some(cam.as_ref().clone()),
            locating: None,
        };
        let project = StoredProject {
            name: "RgbTest".into(),
            reference: Some(1),
            next_pass_id: 2,
            passes: vec![StoredPass {
                colour_session: Some(session),
                id: 1,
                name: "Pass 1".into(),
                frames: 1,
                visible: true,
                meta,
                keyframes: Vec::new(),
                surface: None,
                edit: None,
                rgb_keyframes: vec![kf],
                mask: None,
                markers: Vec::new(),
            }],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        assert!(dir.join(rgb_manifest_rel(1)).is_file());
        let sidecar = dir.join(files::colour_session_path(1));
        assert!(
            sidecar.is_file(),
            "the actual tracking references are saved beside the RGB manifest"
        );
        let sidecar_json: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&sidecar).unwrap()).unwrap();
        assert_eq!(
            sidecar_json["version"],
            scancraft_color::ColourSessionFile::VERSION
        );
        let rgb = dir.join(rgb_dir_rel(1));
        for file in ["kf-000003.jpg", "view-000002.jpg", "reference.jpg"] {
            std::fs::write(rgb.join(file), b"unused").unwrap();
        }
        save(&dir, &project).unwrap();
        assert!(!rgb.join("kf-000003.jpg").exists());
        assert!(!rgb.join("view-000002.jpg").exists());
        assert!(rgb.join("reference.jpg").exists());
        let mut loaded = load(&dir).unwrap();
        assert_eq!(loaded.passes[0].rgb_keyframes.len(), 1);
        let back = &loaded.passes[0].rgb_keyframes[0];
        assert_eq!((back.id, back.timestamp_ms, back.width, back.height, back.depth_frame_index), (3, 120, 32, 24, 9));
        assert_eq!(&back.jpeg[..2], &[0xff, 0xd8]);
        assert_eq!(
            back.tracking_points,
            vec![(Vec2::new(4.0, 5.0), Vec3::new(6.0, 7.0, 500.0))],
            "joint tracking pairs survive the project round trip"
        );
        assert_eq!(
            back.repeat_mm,
            Some(12.5),
            "the one-frame repeat evidence survives the project round trip"
        );
        let stored_session = loaded.passes[0]
            .colour_session
            .as_ref()
            .expect("the actual tracking session round-trips");
        let reference = &stored_session.keyframes[0];
        assert_eq!(reference.pose.translation, Vec3::new(7.0, 8.0, 9.0));
        assert_eq!(
            reference.features[0].descriptor,
            [1, 2, 3, 4],
            "the actual descriptor survives, not a rebuilt RGB proxy"
        );
        assert_eq!(reference.world, vec![Vec3::new(10.0, 11.0, 500.0)]);
        assert_eq!(reference.image.as_ref().unwrap().data, vec![1, 2, 3, 4]);
        assert_eq!(stored_session.camera.as_ref(), Some(cam.as_ref()));
        let rebuilt = rebuild(loaded.passes.remove(0));
        let handed = rebuilt
            .tracker
            .session_payload_ref::<scancraft_color::ColourSessionData>()
            .expect("rebuild stashes the disk session for the Continue worker");
        assert_eq!(handed.keyframes[0].features[0].descriptor, [1, 2, 3, 4]);
        assert!(
            rebuilt.stored.colour_session.is_none(),
            "the payload moved into the tracker exactly once"
        );

        // A sidecar that is missing, damaged or from a future version costs only the richer
        // handover. The project and its older RGB fallback still open.
        for bad in [b"{broken".to_vec(), br#"{"version":99}"#.to_vec()] {
            std::fs::write(&sidecar, bad).unwrap();
            let fallback = load(&dir).unwrap();
            assert!(fallback.passes[0].colour_session.is_none());
            assert_eq!(fallback.passes[0].rgb_keyframes.len(), 1);
        }
        std::fs::remove_file(&sidecar).unwrap();
        let fallback = load(&dir).unwrap();
        assert!(fallback.passes[0].colour_session.is_none());
        assert_eq!(fallback.passes[0].rgb_keyframes.len(), 1);

        // A manifest written before the optional fields existed still loads, with no pairs or mark.
        let manifest = dir.join(rgb_manifest_rel(1));
        let mut entries: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&manifest).unwrap()).unwrap();
        for entry in entries.as_array_mut().unwrap() {
            entry.as_object_mut().unwrap().remove("tracking_points");
            entry.as_object_mut().unwrap().remove("repeat_mm");
        }
        std::fs::write(&manifest, serde_json::to_string_pretty(&entries).unwrap()).unwrap();
        let loaded = load(&dir).unwrap();
        assert!(loaded.passes[0].rgb_keyframes[0].tracking_points.is_empty(), "an older manifest hands over no invented geometry");
        assert_eq!(loaded.passes[0].rgb_keyframes[0].repeat_mm, None, "an older manifest invents no repeat evidence");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_older_project_without_views_bin_still_loads_and_rebuilds() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-no-views-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let views = synthetic::ring(Vec3::ZERO, 0.6, 0.0, 0.5, 5, 260.0);
        let tracker = tracker_for(&views);
        let keyframes: Vec<KeyframeData> = tracker.keyframes().iter().map(Keyframe::to_data).collect();
        let mut meta = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
        meta.alignment = AlignState::Reference;
        let project = StoredProject {
            name: "LegacyNoViews".into(),
            reference: Some(1),
            next_pass_id: 2,
            passes: vec![StoredPass {
                colour_session: None,
                id: 1,
                name: "Pass 1".into(),
                frames: 5,
                visible: true,
                meta,
                keyframes,
                surface: None,
                edit: None,
                rgb_keyframes: Vec::new(),
                mask: None,
                markers: Vec::new(),
            }],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        let _ = std::fs::remove_file(dir.join(files::views_path(1)));
        let loaded = load(&dir).unwrap();
        assert!(loaded.passes[0].keyframes.iter().all(|k| k.view.is_none() && k.registration.is_empty() && k.coarse_voxels.is_none()));
        let rebuilt = rebuild(loaded.passes.into_iter().next().unwrap());
        assert!(!rebuilt.points.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
