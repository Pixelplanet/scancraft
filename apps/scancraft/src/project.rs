//! The project (`docs/architecture/scan-sessions.md`): each pass's mode, device snapshot and
//! alignment into the project frame, and saving / opening the project as a folder.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use glam::{Quat, Vec3};
use scancraft_align::{FaceDoubt, PassCloud, Quality, View};
use scancraft_core::{Mesh, Point3D, PointCloud, Transform};
use scancraft_driver::{DeviceInfo, LightSource, ScanConfig};
use scancraft_io::project::{self as files, AlignmentRecord, KeyframeRecord, MarkerRecord, OutputRecord, PassRecord, ProjectFile};
use scancraft_slam::{poses_key, Keyframe, KeyframeData, NoiseConfig, PictureFeature, PictureView, PlaceFrame, SurfaceFilter, Tracker, TrackerConfig, POSE_LED_MIN_VIEW_SPREAD_MM};

use crate::model::{AlignCheck, KeyframeInfo, SharedTracker};
use crate::app::results::MeshSource;
use crate::app::unread::{Part, Unread, UnreadPart};
use scancraft_io::fsutil;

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
    /// Placed by hand: Flip, Move / Turn or Two Sides. (A version that does not know the key reads
    /// it as Automatic.)
    ByHand,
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
            AlignMethod::ByHand => "By hand",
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
            AlignMethod::ByHand => "by_hand",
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
            "by_hand" => AlignMethod::ByHand,
            _ => AlignMethod::Auto,
        }
    }
}

/// Why an accepted placement is a guess rather than a confident result: the search found
/// another placement that fits almost as well, or an alternative to the best placement was
/// accepted (for the pass, or for a pass it was placed through). The pass's verdict is then never
/// Good, and the pass shows in the warning colour until the user decides: Point Pairs, or an Align
/// Pass result that is not ambiguous. Make Reference moves the doubt to the old reference, and
/// refining keeps it (refining does not decide between symmetric placements).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlacementDoubt {
    /// With the best placement accepted: the strongest rival's score over the best's (0.7 and up
    /// is ambiguous). With an alternative accepted: the alternative's score over the best's.
    /// `None` when it was not measured.
    pub ratio: Option<f32>,
    /// An alternative to the best placement was accepted.
    pub alternative: bool,
    /// The placement was found through a wall (the two passes are the two faces of a thin wall
    /// and share no surface) on weak evidence: few of the thicknesses tried found it, the wall
    /// pairs cover little of the passes, or the thickness is not known ([`WallDoubt`]). Also for a pass
    /// that hangs on such a one.
    pub weak_wall: bool,
    /// The user put the pass there and no fit confirmed it: the fit was off, left the placement
    /// or found nothing to hold, or the other pass contradicts it.
    pub by_hand: bool,
    /// Another pair of scans says this pass lies elsewhere: a Good, confirmed pair that the
    /// graph rejected as a broken cycle contradicts where the pass was placed (also for a pass
    /// that hangs on such a one). Never a confident result.
    pub contested: bool,
    /// The pair of scans that placed the pass was itself not sure of the pose (its verdict was
    /// Uncertain; the library counts the pass's own pair only, not the edges above it). Never a
    /// confident result.
    pub uncertain_pair: bool,
}

/// Why a placement through a wall is a guess ([`PlacementDoubt::weak_wall`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WallDoubt {
    /// The pass is not through a wall itself: it hangs on one that is.
    Inherited,
    /// Little shows that the two faces belong together.
    Weak,
    /// The faces belong together, but the scans leave the thickness open.
    Open,
    /// The faces belong together, but how sure the thickness is was never worked out (a placement of an
    /// older version), or the scans show too little of both faces to say.
    Unread,
    /// The scans do not fit the thickness the user gave.
    NotAsGiven,
}

impl WallDoubt {
    /// For a pass with a doubt over a wall, from its own (`None`: it is not placed through one).
    pub fn of(wall: Option<&scancraft_align::ThroughWall>) -> Self {
        match wall {
            None => WallDoubt::Inherited,
            Some(w) if w.solid() && w.contradicts_given().is_some() => WallDoubt::NotAsGiven,
            Some(w) if w.solid() && w.range_mm.is_none() => WallDoubt::Unread,
            Some(w) if w.solid() && crate::wall_field::open_range(w).is_some() => WallDoubt::Open,
            Some(_) => WallDoubt::Weak,
        }
    }

    /// After "placed through a wall": "on weak evidence".
    pub fn words(self) -> &'static str {
        match self {
            WallDoubt::Inherited | WallDoubt::Weak => "on weak evidence",
            WallDoubt::Open => "whose thickness the scans leave open",
            WallDoubt::Unread => "whose thickness was not checked",
            WallDoubt::NotAsGiven => "of a thickness the scans do not fit",
        }
    }
}

/// How a rival placement compares, for "another placement …". From a hand placement the fit goes to
/// the nearest place, so a rival can also score higher; how much says nothing then.
pub fn rival_words(ratio: Option<f32>) -> String {
    match ratio {
        Some(r) if r > SAME_SCORE => "fits better".to_string(),
        Some(r) => format!("fits almost as well ({:.0} %)", r * 100.0),
        None => "fits almost as well".to_string(),
    }
}

/// The same when the rival is the place a pass was flipped away from.
pub fn was_words(ratio: f32) -> String {
    if ratio > SAME_SCORE { "it fitted better where it was".to_string() } else { format!("it fitted almost as well where it was ({:.0} %)", ratio * 100.0) }
}

/// Why the overlap does not show that two scans measured the same surface, for the card and the
/// inspector.
pub fn face_doubt_line(d: FaceDoubt) -> String {
    match d {
        FaceDoubt::Differ(mm) => format!("The scans differ by {mm:.1} mm where they overlap · they may show different faces"),
        FaceDoubt::TooLittle => "The scans share too little surface to tell the faces apart".to_string(),
    }
}

/// The same after the pass's name, for a status line: "Scan 2 …".
pub fn face_doubt_words(d: FaceDoubt) -> String {
    match d {
        FaceDoubt::Differ(mm) => format!("differs by {mm:.1} mm where it overlaps, so it may show a different face"),
        FaceDoubt::TooLittle => "shares too little surface with the others to tell the faces apart".to_string(),
    }
}

/// A placement's score over the first one's, for the "Placement" row.
pub fn share_words(ratio: f32) -> String {
    if ratio > SAME_SCORE { "scores higher".to_string() } else { format!("{:.0} %", ratio * 100.0) }
}

/// Shown as 100 % up to here.
const SAME_SCORE: f32 = 1.005;

impl PlacementDoubt {
    /// " (84 % of the best)" for an alternative.
    pub fn of_the_best(self) -> String {
        match self.ratio {
            Some(r) if r > SAME_SCORE => " (it scores higher)".to_string(),
            Some(r) => format!(" ({:.0} % of the best)", r * 100.0),
            None => String::new(),
        }
    }

    /// A few words for the alignment label.
    #[cfg(test)]
    pub fn label(self) -> &'static str {
        self.label_as(WallDoubt::Weak)
    }

    /// A label for a pass that was placed through `wall`; for `None` it has the doubt over a wall
    /// from a pass it hangs from.
    pub fn label_for(self, wall: Option<&scancraft_align::ThroughWall>) -> &'static str {
        self.label_as(WallDoubt::of(wall))
    }

    fn label_as(self, wall: WallDoubt) -> &'static str {
        if self.alternative {
            "alternative placement"
        } else if self.contested {
            "another pair says it lies elsewhere"
        } else if self.uncertain_pair {
            "the pair that placed it was not sure"
        } else if self.weak_wall {
            match wall {
                WallDoubt::Inherited => "hangs on a weak wall placement",
                WallDoubt::Weak => "weak match through a wall",
                WallDoubt::Open => "wall thickness open",
                WallDoubt::Unread => "wall thickness not checked",
                WallDoubt::NotAsGiven => "wall thickness does not fit",
            }
        } else if self.by_hand {
            "check it in the view"
        } else {
            "ambiguous"
        }
    }

    /// The headline of the "Ambiguous" line.
    #[cfg(test)]
    pub fn headline(self) -> String {
        self.headline_as(WallDoubt::Weak)
    }

    /// A headline for a pass that was placed through `wall` (see [`PlacementDoubt::label_for`]).
    pub fn headline_for(self, wall: Option<&scancraft_align::ThroughWall>) -> String {
        self.headline_as(WallDoubt::of(wall))
    }

    fn headline_as(self, wall: WallDoubt) -> String {
        if self.alternative {
            format!("Alternative placement{} · not a confident result", self.of_the_best())
        } else if self.contested {
            "Another pair of scans says this pass lies elsewhere · not a confident result".to_string()
        } else if self.uncertain_pair {
            "The pair of scans that placed this pass was not sure of it · not a confident result".to_string()
        } else if self.weak_wall {
            let what = match wall {
                WallDoubt::Inherited => "Hangs on a pass placed through a wall on weak evidence",
                WallDoubt::Weak => "Weak match through a wall",
                WallDoubt::Open => "The scans leave the wall's thickness open",
                WallDoubt::Unread => "The wall's thickness was not checked",
                WallDoubt::NotAsGiven => "The scans do not fit the thickness you gave",
            };
            format!("{what} · not a confident result")
        } else if self.by_hand {
            "Placed by hand · check it in the view".to_string()
        } else {
            format!("Ambiguous · another placement {}", rival_words(self.ratio))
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

    /// The verdict shown for an aligned pass: the direction check's for every method (a
    /// contradicted placement is Poor, an unconfirmed one at most Fair), then its quality's,
    /// never Good when its placement is in doubt. `None` when there is nothing to judge.
    pub fn verdict(self) -> Option<scancraft_align::Verdict> {
        match self {
            AlignState::Aligned { quality: Some(q), check, doubt, .. } => {
                // The check counts for every method, not only for a hand placement: Accept, Save
                // and Reopen must not turn a contradicted or unconfirmed placement Good.
                let checked = crate::alignment::checked_verdict(&q, check.as_ref());
                Some(if doubt.is_some() && checked == scancraft_align::Verdict::Good { scancraft_align::Verdict::Fair } else { checked })
            }
            // A check kept without a quality (Make Reference moves it to the old reference) still
            // shows what it measured.
            AlignState::Aligned { quality: None, check: Some(c), doubt, .. } => {
                if c.reverse.contradicted() {
                    Some(scancraft_align::Verdict::Poor)
                } else if doubt.is_some() || (c.agreement.is_some() && !c.consistent) {
                    Some(scancraft_align::Verdict::Fair)
                } else {
                    None
                }
            }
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
            AlignState::Aligned { method, doubt: Some(d), wall, .. } => format!("Aligned · {} · {}", method.label().to_lowercase(), d.label_for(wall.as_ref())),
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
    /// Turntable capture: the pass's capture volume in the pass's own frame, kept for Continue
    /// Pass so a continued session uses the pass's own platter instead of another height. Saved as
    /// the optional pass field `turntable_region`; passes saved before it have none and measure
    /// the platter from their stored views.
    pub turntable_region: Option<scancraft_pipeline::TurntableRegion>,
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
    /// The pass's tracker fuses its frames into one layer
    /// (`scancraft_slam::SurfaceFilter::one_layer`): set for new Hybrid HD passes with Feature or
    /// Color tracking (`scancraft_pipeline::one_layer_default`), saved as the optional pass field
    /// `one_layer_fusion`. A pass from before the rule has none and is rebuilt and continued with
    /// the plain fusion it was captured with; Track Again gives it the rule.
    pub one_layer_fusion: bool,
    /// The pass's marker detector runs the short laser-line-piece rules
    /// (`scancraft_markers::MarkerTrackerConfig::cross_lines_dark`, Cross Lines + Dark): set for
    /// such passes when they are made, saved as the optional pass field `marker_line_pieces` and
    /// recorded per capture session in `capture.json`. A pass from before the rules has none
    /// and keeps detecting (when continued, rebuilt or replayed) as it did, so its recorded poses
    /// are reproduced. `SCANCRAFT_MARKER_LINE_PIECES=keep` makes a new pass start without them.
    pub marker_line_pieces: bool,
    /// Track Again made this pass's surface from its recording. Saved as the optional pass field
    /// `tracked_again`.
    pub tracked_again: Option<crate::track_again::TrackedAgain>,
    /// Check Pass moved this pass's frames (and set some aside). Saved as the optional pass field
    /// `checked_pass`; older versions ignore it and projects without it open as before.
    pub pass_checked: Option<crate::check_pass::CheckedPass>,
    /// Parts of the saved pass that could not be read when the project was opened: a save keeps
    /// their files and entries (`crate::app::unread`).
    pub unread: Vec<UnreadPart>,
    /// The pass's `picture_views.bin` could not be read: a save with no views of its own keeps it
    /// and takes it along. (Not an unread part: nothing is asked or refused for it.)
    pub picture_views_unread: bool,
    /// First keyframe id belonging to the present world frame (0 when the pass never started over).
    /// Keyframes with smaller ids were stored in an ended world frame and cannot be restored into
    /// this pass (`notice-core` #5).
    pub world_start_keyframe_id: u64,
    /// Which world each stored frame belongs to (`Tracker::worlds`), for the save.
    pub worlds: Vec<(u64, u64)>,
    /// Entries of the saved `scan_config` this version does not understand (made by a later one):
    /// written back as they are.
    pub kept_config: Vec<(String, serde_json::Value)>,
}

impl PassMeta {
    /// Takes where the present world starts, and which frame belongs to which, from the pass's
    /// tracker.
    pub fn take_worlds(&mut self, tracker: &Tracker) {
        self.world_start_keyframe_id = tracker.world_start_keyframe_id();
        self.worlds = tracker.worlds().to_vec();
    }

    /// The unread part `part` of the pass, if it has one.
    fn unread_part(&self, part: Part) -> Option<&UnreadPart> {
        self.unread.iter().find(|u| u.part == part)
    }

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
            turntable_region: None,
            marker_map: None,
            dense_marker_fusion: scancraft_pipeline::marker_depth_defaults(&scan_config, None).1.is_some(),
            one_layer_fusion: scancraft_pipeline::one_layer_default(&scan_config),
            marker_line_pieces: scancraft_pipeline::marker_line_pieces_default(&scan_config),
            tracked_again: None,
            pass_checked: None,
            unread: Vec::new(),
            picture_views_unread: false,
            world_start_keyframe_id: 0,
            worlds: Vec::new(),
            kept_config: Vec::new(),
            scan_config,
        }
    }

    /// A pass read from the scan file `source` (unaligned, default merge weight).
    pub fn imported(source: String) -> Self {
        PassMeta { raw_recording: None, origin: PassOrigin::File { source }, dense_marker_fusion: false, one_layer_fusion: false, marker_line_pieces: false, ..PassMeta::new(ScanConfig::default(), None, PassStart::Moved) }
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

/// The tracker settings of a pass captured with `scan_config` on `device`; the two flags are the
/// pass's own ([`PassMeta::dense_marker_fusion`], [`PassMeta::one_layer_fusion`]).
pub fn tracker_config(scan_config: &ScanConfig, device: Option<&DeviceInfo>, dense_marker_fusion: bool, one_layer_fusion: bool) -> TrackerConfig {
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
    if one_layer_fusion && scancraft_pipeline::one_layer_default(scan_config) {
        config.noise.surface = config.noise.surface.one_layer();
    }
    config
}

/// The project as a running save took it: what is changed later is not in the file.
#[derive(Debug, Clone, PartialEq)]
pub struct Saving {
    pub notes: String,
    pub generation: u64,
    /// The last frames of a stopped capture were still being worked in.
    pub unfinished: bool,
}

/// Name, place on disk and save state of the open project.
pub struct ProjectInfo {
    pub name: String,
    /// Whether the user has given the project its name (typed in the tab or confirmed in the
    /// Save card). "Untitled project", "… (read-only)" and "… (recovered)" are not given names:
    /// a project without one is asked for a name on Save, and a direct save writes it to the
    /// default place only once it has one.
    pub named: bool,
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
    /// The bundle does not hold the raw recordings in its working folder (the last save left them
    /// out, or the folder was recovered after a crash): closing the tab would delete them, so the
    /// project counts as unsaved until they are in the bundle.
    pub raw_not_in_bundle: bool,
    /// Every pass the project has had: one that is not there any more was deleted (or its scan
    /// undone), unlike a pass folder of a scan that was never saved.
    pub seen_passes: std::collections::BTreeSet<u32>,
    /// What a running save started from.
    pub saving: Option<Saving>,
    /// What of the saved project could not be read when it was opened (a save keeps it).
    pub unread: Unread,
    /// The processing history saved with the project before it was opened (the steps of this
    /// session are added on save; `ScanCraftApp::history_log`).
    pub history_before: Vec<serde_json::Value>,
}

impl Default for ProjectInfo {
    fn default() -> Self {
        ProjectInfo { name: "Untitled project".into(), named: false, path: None, saved_generation: 0, store: crate::storage::Store::None, proposed: None, notes: String::new(), staging: None, raw_not_in_bundle: false, seen_passes: Default::default(), saving: None, unread: Unread::default(), history_before: Vec::new() }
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
    /// Which surfels are the object (`crate::isolation`), if it was computed. Saved so an opened
    /// project does not segment every pass again; its fingerprint decides whether it still fits.
    pub mask: Option<Arc<crate::isolation::ObjectMask>>,
    /// Its marker map (empty: none).
    pub markers: Vec<PassMarker>,
    /// What Continue Pass finds the scanner's place on, besides the keyframes (empty: nothing).
    pub places: Vec<PlaceFrame>,
    /// The picture search's views of the stored frames ([`Tracker::picture_views`]).
    pub picture_views: Vec<Arc<PictureView>>,
}

/// What a pass's tracker holds that is saved.
pub type TrackerFrames = (Vec<KeyframeData>, Vec<PlaceFrame>, Vec<Arc<PictureView>>);

pub fn tracker_frames(t: &Tracker) -> TrackerFrames {
    (t.keyframes().iter().map(Keyframe::to_data).collect(), t.place_frames().to_vec(), t.picture_views().to_vec())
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

pub(crate) fn to_record_ref(k: &KeyframeData) -> files::KeyframeRecordRef<'_> {
    files::KeyframeRecordRef {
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
        points: &k.points,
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
        leave_out_still: false,
    }
}

pub(crate) fn to_view_record_ref(k: &KeyframeData) -> Option<files::KeyframeViewRecordRef<'_>> {
    if k.view.is_none() && k.registration.is_empty() && k.coarse_voxels.is_none() {
        return None;
    }
    let view = k.view.as_ref().map(|v| {
        let intrinsics = v.intrinsics();
        files::FreeSpaceViewRecordRef {
            width: v.width() as u32,
            height: v.height() as u32,
            fx: intrinsics.fx,
            fy: intrinsics.fy,
            cx: intrinsics.cx,
            cy: intrinsics.cy,
            scale_mm: v.scale_mm(),
            near_u16: v.near_u16(),
        }
    });
    Some(files::KeyframeViewRecordRef { keyframe_id: k.id, view, registration: &k.registration, coarse_voxels: k.coarse_voxels })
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

fn to_place_ref(p: &PlaceFrame) -> files::PlaceFrameRef<'_> {
    files::PlaceFrameRef {
        stored: p.stored,
        frame: to_record_ref(&p.frame),
        view: to_view_record_ref(&p.frame).unwrap_or(files::KeyframeViewRecordRef { keyframe_id: p.frame.id, view: None, registration: &[], coarse_voxels: None }),
        picture: p.picture.iter().map(|f| (f.pixel, f.point.to_array(), f.descriptor)).collect(),
    }
}

/// `picture_views.bin`: the small pictures the picture search compares with.
fn write_picture_views(path: &Path, views: &[Arc<PictureView>]) -> Result<(), scancraft_io::IoError> {
    let corners: Vec<Vec<([u16; 2], [i16; 3])>> = views.iter().map(|v| v.corners.iter().map(|c| (c.pixel, c.point)).collect()).collect();
    let records: Vec<files::PictureViewRecordRef> = views
        .iter()
        .zip(&corners)
        .map(|(v, corners)| files::PictureViewRecordRef { frame: v.frame, mark: v.mark, corners, jpeg: scancraft_color::picture_return::encoded(v), extra: &v.extra })
        .collect();
    files::write_picture_views(path, &records)
}

/// The saved views of a pass. They only serve to find a place again; none if the file is not there.
fn read_picture_views(dir: &Path, id: u32) -> Result<Vec<Arc<PictureView>>, String> {
    let path = dir.join(files::picture_views_path(id));
    if !path.is_file() {
        return Ok(Vec::new());
    }
    let records = files::read_picture_views(&path).map_err(|e| e.to_string())?;
    let view = |r: files::PictureViewRecord| {
        Arc::new(PictureView {
            frame: r.frame,
            mark: r.mark,
            corners: r.corners.into_iter().map(|(pixel, point)| scancraft_slam::ViewCorner { pixel, point }).collect(),
            jpeg: r.jpeg.into(),
            extra: r.extra,
            ..Default::default()
        })
    };
    Ok(records.into_iter().map(view).collect())
}

/// The place frames of a saved pass with these keyframes. None if the file is not there or was written
/// for other poses (an older version changed the pass): the pass then has to do without, which is only
/// that it cannot be continued.
fn read_places(dir: &Path, id: u32, keyframes: &[KeyframeData]) -> Result<Vec<PlaceFrame>, String> {
    let path = dir.join(files::places_path(id));
    if !path.is_file() {
        return Ok(Vec::new());
    }
    let (key, records) = files::read_places(&path).map_err(|e| e.to_string())?;
    if key != poses_key(keyframes) {
        log::warn!("{} belongs to other frames than the pass has: not used", path.display());
        return Ok(Vec::new());
    }
    let place = |r: files::PlaceFrameRecord| {
        let mut frame = [from_record(r.frame)];
        apply_views(&mut frame, vec![r.view]);
        let [frame] = frame;
        PlaceFrame { stored: r.stored, frame, picture: r.picture.into_iter().map(|(pixel, point, descriptor)| PictureFeature { pixel, point: point.into(), descriptor }).collect() }
    };
    Ok(records.into_iter().map(place).collect())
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
                r.weak = (q.weak || q.faces.is_some()).then_some(true);
                match q.faces {
                    Some(FaceDoubt::Differ(mm)) => r.faces_differ_mm = Some(mm),
                    Some(FaceDoubt::TooLittle) => r.faces_unseen = Some(true),
                    None => {}
                }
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
            let faces = r.faces_differ_mm.map(FaceDoubt::Differ).or(r.faces_unseen.unwrap_or(false).then_some(FaceDoubt::TooLittle));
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
                // With a doubt over the faces it stands for that doubt (older versions read only it):
                // Align All sets the one, a hand tool the other, and each measures the pass anew.
                weak: r.weak.unwrap_or(false) && faces.is_none(),
                faces,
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
fn read_markers(dir: &Path, id: u32) -> Result<Vec<PassMarker>, String> {
    let path = dir.join(files::markers_path(id));
    if !path.exists() {
        return Ok(Vec::new());
    }
    files::read_markers(&path).map(|records| records.iter().map(PassMarker::from_record).collect()).map_err(|e| e.to_string())
}

pub fn cleaned_counts_path(id: u32) -> String {
    files::cleaned_counts_path(id)
}

/// Key in a pass's `scan_config` JSON naming its cleaned surface file. Older versions ignore it
/// (and open the pass uncleaned).
const CLEANED_KEY: &str = "cleaned";

/// Key in a pass's `scan_config` JSON naming its saved RGB keyframe manifest.
const RGB_KEYFRAMES_KEY: &str = "rgb_keyframes";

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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    object: Option<Arc<scancraft_color::ObjectArea>>,
}

/// The number of a colour picture file written by this app (`view-000012.jpg`, `kf-3.jpg`).
fn picture_number(name: &str) -> Option<usize> {
    let digits = name.strip_prefix("kf-").or_else(|| name.strip_prefix("view-"))?.strip_suffix(".jpg")?;
    digits.bytes().all(|b| b.is_ascii_digit()).then(|| digits.parse().ok())?
}

/// Queues only the recorder-owned pictures directly inside an obsolete colour directory. Unknown
/// files, links and subdirectories (including a nested project) stay; each queued file gets its
/// own journal hash and can be recovered after an interrupted removal.
fn retire_rgb_pictures(dir: &Path) {
    let entries = match std::fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return,
        Err(e) => {
            log::warn!("the obsolete colour directory {} could not be read; it stays: {e}", dir.display());
            return;
        }
    };
    for entry in entries.flatten() {
        let owned = entry.file_name().to_str().and_then(picture_number).is_some();
        if owned && entry.file_type().is_ok_and(|kind| kind.is_file()) {
            fsutil::remove_after(&entry.path());
        }
    }
}

/// Writes a pass's colour pictures and their list. A picture that is there already is not
/// written again, and one with other content is never written over (the list on disk still
/// names it until the save is complete): the new one gets a free number. `unread`: pictures (or
/// the whole list) that could not be read; they stay.
fn write_rgb_keyframes(dir: &Path, id: u32, kfs: &[scancraft_color::RgbKeyframe], unread: Option<&UnreadPart>) -> Result<(), String> {
    let rgb_dir = dir.join(rgb_dir_rel(id));
    let list_unread = unread.is_some_and(|u| u.entries.is_empty());
    let kept = unread.map(|u| u.entries.as_slice()).unwrap_or_default();
    if kfs.is_empty() && kept.is_empty() {
        if !list_unread {
            retire_rgb_pictures(&rgb_dir);
        }
        return Ok(());
    }
    fsutil::ensure_parent(&dir.join(rgb_manifest_rel(id))).map_err(|e| e.to_string())?;
    // (Inside a save the pictures go into the save's own folder; the folder here may not exist yet.)
    let on_disk: Vec<String> = match std::fs::read_dir(&rgb_dir) {
        Ok(entries) => entries.flatten().filter_map(|f| f.file_name().to_str().map(str::to_string)).collect(),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Vec::new(),
        Err(e) => return Err(e.to_string()),
    };
    let mut active: std::collections::HashSet<String> = kept.iter().filter_map(|e| e.get("jpeg_file")?.as_str().map(str::to_string)).collect();
    let mut free = on_disk.iter().chain(&active).filter_map(|n| picture_number(n)).max().map_or(0, |n| n + 1).max(kfs.len());
    let mut entries = Vec::with_capacity(kfs.len() + kept.len());
    // Recorder ids restart at zero on Continue. The manifest index is pass-wide.
    for (index, kf) in kfs.iter().enumerate() {
        let mut jpeg_file = format!("view-{index:06}.jpg");
        let path = rgb_dir.join(&jpeg_file);
        let same = std::fs::metadata(&path).is_ok_and(|m| m.len() == kf.jpeg.len() as u64) && std::fs::read(&path).is_ok_and(|b| b == **kf.jpeg);
        if !same {
            if path.exists() || active.contains(&jpeg_file) {
                jpeg_file = format!("view-{free:06}.jpg");
                free += 1;
            }
            fsutil::atomic_write(&rgb_dir.join(&jpeg_file), &kf.jpeg).map_err(|e| e.to_string())?;
        }
        active.insert(jpeg_file.clone());
        let entry = RgbKeyframeManifestEntry {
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
            object: kf.object.clone(),
        };
        entries.push(serde_json::to_value(entry).map_err(|e| e.to_string())?);
    }
    entries.extend(kept.iter().cloned());
    let json = serde_json::to_string_pretty(&entries).map_err(|e| e.to_string())?;
    fsutil::atomic_write(&dir.join(rgb_manifest_rel(id)), json.as_bytes()).map_err(|e| e.to_string())?;
    // Only retire recorder-owned regular files after the replacement manifest exists. A link or
    // directory with a similar name is not known to be ours and stays.
    for name in on_disk.iter().filter(|n| {
        !list_unread
            && picture_number(n).is_some()
            && !active.contains(*n)
            && std::fs::symlink_metadata(rgb_dir.join(n)).is_ok_and(|m| m.is_file())
    }) {
        fsutil::remove_after(&rgb_dir.join(name));
    }
    Ok(())
}

/// Why colour pictures were not read.
enum ColourError {
    /// The project names a file outside its folder: it is not opened.
    Outside(String),
    Unread(String),
}

/// The pass's colour pictures, and the list entries of those that could not be read.
fn read_rgb_keyframes(dir: &Path, manifest_rel: &str) -> Result<(Vec<scancraft_color::RgbKeyframe>, Vec<serde_json::Value>), ColourError> {
    let outside = |e: scancraft_io::IoError| ColourError::Outside(e.to_string());
    let manifest_path = files::resolve(dir, manifest_rel).map_err(outside)?;
    let rgb_dir = manifest_path.parent().ok_or_else(|| ColourError::Outside("invalid RGB manifest path".to_string()))?;
    let json = std::fs::read_to_string(&manifest_path).map_err(|e| ColourError::Unread(format!("{}: {e}", manifest_path.display())))?;
    let entries: Vec<serde_json::Value> = serde_json::from_str(&json).map_err(|e| ColourError::Unread(format!("{}: {e}", manifest_path.display())))?;
    let mut unread = Vec::new();
    let mut out = Vec::with_capacity(entries.len());
    // A previous writer reused filenames. Only the last pose can belong
    // to the JPEG left on disk. Keep the geometry usable without ghost views.
    let mut seen = std::collections::HashSet::new();
    for value in entries.into_iter().rev() {
        let Ok(e) = serde_json::from_value::<RgbKeyframeManifestEntry>(value.clone()) else {
            unread.push(value);
            continue;
        };
        if !seen.insert(e.jpeg_file.clone()) {
            log::warn!("Duplicate RGB file in a continued pass. Skipping an overwritten view.");
            continue;
        }
        // (Inside the pass's colour folder, as the manifest itself.)
        let jpeg_path = files::resolve(rgb_dir, &e.jpeg_file).map_err(outside)?;
        let jpeg = match std::fs::read(&jpeg_path) {
            Ok(b) if !b.is_empty() => b,
            other => {
                log::warn!("{} not read: {}", jpeg_path.display(), other.err().map_or("it is empty".into(), |e| e.to_string()));
                unread.push(value);
                continue;
            }
        };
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
            object: e.object,
        });
    }
    out.reverse();
    unread.reverse();
    Ok((out, unread))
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
    if let Some(map) = value.as_object_mut() {
        for (key, stored) in &p.meta.kept_config {
            // A value this version cannot read goes back in place of the default used for it; a
            // setting it does not know is added.
            let understood = || {
                let mut with = map.clone();
                with.insert(key.clone(), stored.clone());
                serde_json::from_value::<ScanConfig>(with.into()).is_ok()
            };
            if !map.contains_key(key) || !understood() {
                map.insert(key.clone(), stored.clone());
            }
        }
        // (Entries of files that could not be read first: a new file replaces its entry.)
        for (key, stored) in p.meta.unread.iter().filter_map(|u| u.entry.clone()) {
            map.insert(key, stored);
        }
        if p.edit.is_some() {
            map.insert(CLEANED_KEY.into(), serde_json::json!(cleaned_path(p.id)));
        }
        if !p.rgb_keyframes.is_empty() {
            map.insert(RGB_KEYFRAMES_KEY.into(), serde_json::json!(rgb_manifest_rel(p.id)));
        }
    }
    value
}

/// A pass's saved settings, read one by one when they cannot be read as a whole (made by a later
/// version): what this version does not understand keeps its default and is returned with the
/// settings it does not know, to be saved again as it is ([`PassMeta::kept_config`]).
fn read_scan_config(stored: &serde_json::Value) -> (ScanConfig, Vec<(String, serde_json::Value)>, Vec<String>) {
    let (Some(map), Ok(serde_json::Value::Object(mut known))) = (stored.as_object(), serde_json::to_value(ScanConfig::default())) else {
        return (serde_json::from_value(stored.clone()).unwrap_or_default(), Vec::new(), Vec::new());
    };
    let own = [ORIGIN_KEY, CLEANED_KEY, RGB_KEYFRAMES_KEY];
    let mut kept: Vec<(String, serde_json::Value)> = map.iter().filter(|(k, _)| !known.contains_key(*k) && !own.contains(&k.as_str())).map(|(k, v)| (k.clone(), v.clone())).collect();
    if let Ok(config) = serde_json::from_value(stored.clone()) {
        return (config, kept, Vec::new());
    }
    let mut odd = Vec::new();
    for (k, v) in map {
        let before = known.insert(k.clone(), v.clone());
        if serde_json::from_value::<ScanConfig>(known.clone().into()).is_err() {
            match before {
                Some(b) => known.insert(k.clone(), b),
                None => known.remove(k),
            };
            odd.push(k.clone());
            if !kept.iter().any(|(q, _)| q == k) {
                kept.push((k.clone(), v.clone()));
            }
        }
    }
    (serde_json::from_value(known.into()).unwrap_or_default(), kept, odd)
}

/// Writes a cleaned surface and its observation counts.
pub(crate) fn write_cleaned(dir: &Path, id: u32, edit: &PointCloud) -> Result<(), String> {
    write_surface(&dir.join(cleaned_path(id)), edit)?;
    // The counts stream out one point at a time (4 bytes each), not collected into a copy first.
    let path = dir.join(cleaned_counts_path(id));
    fsutil::atomic_write_with(&path, |w| {
        for p in &edit.points {
            // A filled point (Select Points' Fill Gap) keeps its flag: 0 observations, which
            // reads back as confidence 0.0. Every other point clamps to at least 1.
            let n = if p.confidence == 0.0 { 0 } else { observations(p) };
            w.write_all(&n.to_le_bytes()).map_err(scancraft_io::IoError::from)?;
        }
        Ok(())
    })
    .map_err(|e| e.to_string())
}

/// Reads a cleaned surface; without a matching counts file every point counts as a fused one.
/// (One that is there and cannot be read is an error: the next save would write other counts.)
fn read_cleaned(dir: &Path, id: u32, file: &str) -> Result<PointCloud, String> {
    let mut cloud = read_surface(&dir.join(file))?;
    let path = dir.join(cleaned_counts_path(id));
    let counts = if path.exists() { Some(std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?) } else { None };
    let counts = counts.filter(|b| b.len() == cloud.len() * 4);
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
pub(crate) fn write_surface(path: &Path, surface: &PointCloud) -> Result<(), String> {
    fsutil::ensure_parent(path).map_err(|e| e.to_string())?;
    // The same bytes as a mesh PLY of the points without faces, without copying the points into one.
    scancraft_io::save_surface_ply_binary(&surface.points, path).map_err(|e| e.to_string())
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
    save_keeping(dir, project, previous, &Unread::default()).map(|_| ())
}

/// [`save_carrying`] of a project of which `unread` could not be read when it was opened: those
/// files and their entries stay (and are copied from `previous` into another folder). All files
/// are written first and put in place together, the ones no longer used are removed last: a save
/// that fails leaves the project in `dir` as it was. Returns the relative paths of the kept files
/// that were not at `previous` to copy (the drive away, a file gone): the save message names them.
pub fn save_keeping(dir: &Path, project: &StoredProject, previous: Option<&Path>, unread: &Unread) -> Result<Vec<String>, String> {
    // A hand-built project: the keyframes are the passes' own data, copied one pass at a time.
    save_keeping_with(
        dir,
        project,
        previous,
        unread,
        &mut |id| Ok(project.passes.iter().find(|p| p.id == id).map(|p| (p.keyframes.clone(), p.places.clone(), p.picture_views.clone())).unwrap_or_default()),
        project.merged.as_ref().map(|(cloud, from)| (cloud, from.as_slice())),
        project.mesh.as_ref(),
    )
    .map(|(not_brought, notices)| {
        for n in notices {
            log::info!("save in {}: {n}", dir.display());
        }
        not_brought
    })
}

/// [`save_keeping`], but each pass's keyframes come from `keyframes_of`, called once per pass in
/// pass order while that pass's files are written: a live pass's tracker is locked and copied one
/// pass at a time, so a save never holds a second copy of every pass's keyframes. `merged` and
/// `mesh` are the results to write (the project's own, or ones shared with the app, so the UI
/// thread copied nothing).
pub fn save_keeping_with(
    dir: &Path,
    project: &StoredProject,
    previous: Option<&Path>,
    unread: &Unread,
    keyframes_of: &mut dyn FnMut(u32) -> Result<TrackerFrames, String>,
    merged: Option<(&PointCloud, &[u32])>,
    mesh: Option<&Mesh>,
) -> Result<(Vec<String>, Vec<String>), String> {
    let name = project.name.clone();
    fsutil::save_set(
        dir,
        || {
            let target = files::project_file_for_save(dir, &name).map_err(|e| e.to_string())?;
            target
                .strip_prefix(dir)
                .map(fsutil::rel_string)
                .map_err(|_| format!("the project file {} is outside {}", target.display(), dir.display()))
        },
        || write_project(dir, project, previous, unread, keyframes_of, merged, mesh),
    )
}

fn write_project(
    dir: &Path,
    project: &StoredProject,
    previous: Option<&Path>,
    unread: &Unread,
    keyframes_of: &mut dyn FnMut(u32) -> Result<TrackerFrames, String>,
    merged: Option<(&PointCloud, &[u32])>,
    mesh: Option<&Mesh>,
) -> Result<Vec<String>, String> {
    let e = |e: scancraft_io::IoError| e.to_string();
    let mut passes: Vec<PassRecord> = Vec::with_capacity(project.passes.len() + unread.passes.len());
    for p in &project.passes {
        // One snapshot of the pass's keyframes, for its record and its two files: copied out of a
        // live tracker one pass at a time, so a save never holds all passes' keyframes at once.
        let (kfs, places, picture_views) = keyframes_of(p.id)?;
        let missing = |part: Part| p.meta.unread_part(part).is_some();
        passes.push(PassRecord {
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
                let mut other = if p.edit.is_none() && p.meta.unread_part(Part::Cleaned).is_some() {
                    // They belong to the cleaned surface that was not read: carried over with it.
                    serde_json::Map::new()
                } else {
                    object_set_fields(p.meta.object_set, p.edit.as_deref(), &whole_pass_basis(p.frames, kfs.iter().filter(|k| !k.discarded).count(), p.surface.as_ref().map_or(0, |s| s.points.len())))
                };
                other.insert(PLACEMENT_DOUBT_FIELD.to_string(), placement_doubt_value(p.meta.alignment, &p.meta.transform));
                other.insert(ALIGN_CHECK_FIELD.to_string(), align_check_value(p.meta.alignment, &p.meta.transform));
                other.insert(THROUGH_WALL_FIELD.to_string(), through_wall_value(p.meta.alignment, &p.meta.transform));
                // Written also when off: Track Again (and its Undo) can switch them, and a field the
                // record lacks is carried over from the file it replaces (`carry_unknown_fields`).
                other.insert(DENSE_MARKER_FUSION_FIELD.to_string(), p.meta.dense_marker_fusion.into());
                other.insert(ONE_LAYER_FUSION_FIELD.to_string(), p.meta.one_layer_fusion.into());
                other.insert(LEAVE_OUT_STILL_FIELD.to_string(), id_ranges(kfs.iter().filter(|k| k.leave_out_still).map(|k| k.id)).into());
                other.insert(MARKER_LINE_PIECES_FIELD.to_string(), p.meta.marker_line_pieces.into());
                other.insert(TRACK_BASIS_FIELD.to_string(), p.meta.track_basis.and_then(track_basis_name).into());
                other.insert(TURNTABLE_REGION_FIELD.to_string(), turntable_region_value(p.meta.turntable_region));
                other.insert(TRACKED_AGAIN_FIELD.to_string(), p.meta.tracked_again.as_ref().and_then(|t| serde_json::to_value(t).ok()).unwrap_or_default());
                other.insert(CHECKED_FIELD.to_string(), p.meta.pass_checked.as_ref().and_then(|t| serde_json::to_value(t).ok()).unwrap_or_default());
                other.insert(
                    WORLD_START_KEYFRAME_FIELD.to_string(),
                    if p.meta.world_start_keyframe_id > 0 { p.meta.world_start_keyframe_id.into() } else { serde_json::Value::Null },
                );
                other.insert(
                    WORLDS_FIELD.to_string(),
                    if p.meta.worlds.is_empty() { serde_json::Value::Null } else { serde_json::json!(p.meta.worlds) },
                );
                other
            },
        });
        if let Some(surface) = &p.surface {
            write_surface(&dir.join(surface_path(p.id)), surface)?;
        }
        match &p.edit {
            Some(edit) => write_cleaned(dir, p.id, edit)?,
            None if missing(Part::Cleaned) => {}
            None => {
                fsutil::remove_after(&dir.join(cleaned_path(p.id)));
                fsutil::remove_after(&dir.join(cleaned_counts_path(p.id)));
            }
        }
        write_rgb_keyframes(dir, p.id, &p.rgb_keyframes, p.meta.unread_part(Part::Colour))?;
        // keyframes.bin: every stored frame, streamed one record at a time from the snapshot (the
        // same bytes files::write_keyframes writes).
        let keyframes_file = dir.join(files::keyframes_path(p.id));
        fsutil::ensure_parent(&keyframes_file).map_err(|e| e.to_string())?;
        let mut writer = files::KeyframesWriter::create(&keyframes_file, kfs.len() as u64).map_err(|e| e.to_string())?;
        for k in &kfs {
            writer.write_record(&to_record_ref(k)).map_err(|e| e.to_string())?;
        }
        writer.finish().map_err(|e| e.to_string())?;
        // views.bin, as before but streamed from the same snapshot.
        let views_file = dir.join(files::views_path(p.id));
        let has_view_data = |k: &&KeyframeData| k.view.is_some() || !k.registration.is_empty() || k.coarse_voxels.is_some();
        let view_count = kfs.iter().filter(has_view_data).count();
        if missing(Part::Views) && !kfs.iter().any(|k| k.view.is_some()) {
            // Left as it is: nothing newer to put in its place.
        } else if view_count == 0 {
            fsutil::remove_after(&views_file);
        } else {
            fsutil::ensure_parent(&views_file).map_err(|e| e.to_string())?;
            let mut writer = files::KeyframeViewsWriter::create(&views_file, view_count as u64).map_err(|e| e.to_string())?;
            for k in kfs.iter().filter(has_view_data) {
                writer.write_record(&to_view_record_ref(k).expect("only keyframes with view data are written")).map_err(|e| e.to_string())?;
            }
            writer.finish().map_err(|e| e.to_string())?;
        }
        let places_file = dir.join(files::places_path(p.id));
        if places.is_empty() && missing(Part::Places) {
            // Left as it is, like the views above.
        } else if places.is_empty() {
            fsutil::remove_after(&places_file);
        } else {
            let records: Vec<files::PlaceFrameRef> = places.iter().map(to_place_ref).collect();
            files::write_places(&places_file, poses_key(&kfs), &records).map_err(|e| e.to_string())?;
        }
        let pictures_file = dir.join(files::picture_views_path(p.id));
        if picture_views.is_empty() && p.meta.picture_views_unread {
            // The file was not read: it stays, and is back once it can be read.
        } else if picture_views.is_empty() {
            fsutil::remove_after(&pictures_file);
        } else {
            write_picture_views(&pictures_file, &picture_views).map_err(|e| e.to_string())?;
        }
        match &p.mask {
            Some(mask) => {
                let path = dir.join(mask_path(p.id));
                fsutil::ensure_parent(&path).map_err(|e| e.to_string())?;
                // Atomic (a crash keeps the old file): the mask holds the surfel positions and is large.
                fsutil::atomic_write_with(&path, |w| mask.write_to(w).map_err(scancraft_io::IoError::from)).map_err(|e| e.to_string())?;
            }
            None => {
                fsutil::remove_after(&dir.join(mask_path(p.id)));
            }
        }
        if let Some(capture) = &p.meta.capture {
            let mut log = capture.lock().map_err(|_| "a capture record is unavailable".to_string())?;
            crate::capture::write(dir, p.id, &mut log)?;
        }
        let marker_map = dir.join(marker_map_path(p.id));
        match &p.meta.marker_map {
            Some(map) => write_marker_map(&marker_map, map)?,
            None if missing(Part::MarkerMap) => {}
            None => fsutil::remove_after(&marker_map),
        }
        let markers = dir.join(files::markers_path(p.id));
        if p.markers.is_empty() {
            if !missing(Part::Markers) {
                fsutil::remove_after(&markers);
            }
        } else {
            let records: Vec<MarkerRecord> = p.markers.iter().map(PassMarker::record).collect();
            files::write_markers(&markers, &records).map_err(|e| e.to_string())?;
        }
    }
    let placed: Vec<(u32, Transform)> = project.passes.iter().filter(|p| p.meta.alignment.is_placed()).map(|p| (p.id, p.meta.transform)).collect();
    for r in unread.kept_passes(&placed).into_iter().filter(|r| !project.passes.iter().any(|p| p.id == r.id)) {
        let at = passes.iter().position(|p| p.id > r.id).unwrap_or(passes.len());
        passes.insert(at, r);
    }
    let mut outputs = Vec::new();
    fsutil::ensure_parent(&dir.join(MERGED_FILE)).map_err(|e| e.to_string())?;
    if let Some((cloud, from)) = merged {
        scancraft_io::save_ply_binary(cloud, dir.join(MERGED_FILE)).map_err(e)?;
        outputs.push(OutputRecord { kind: "merged".into(), file: MERGED_FILE.into(), points: cloud.len(), passes: from.to_vec() });
    }
    if let Some(mesh) = mesh {
        scancraft_io::save_mesh_ply_binary(mesh, dir.join(MESH_FILE)).map_err(e)?;
        outputs.push(OutputRecord { kind: "mesh".into(), file: MESH_FILE.into(), points: mesh.vertices.len(), passes: MeshSource::saved(&project.settings).map(|s| s.passes).unwrap_or_default() });
    }
    let kept: Vec<OutputRecord> = unread.kept_outputs(&outputs).cloned().collect();
    let keeps = |kind: &str| kept.iter().any(|o| o.kind == kind);
    let (keeps_mesh, keeps_merged) = (keeps("mesh"), keeps("merged"));
    let mut settings = project.settings.clone();
    if keeps_mesh {
        MeshSource::save(unread.mesh_source.as_ref(), &mut settings);
    }
    if keeps_merged && unread.merged_cleaned {
        crate::app::results::save_merged_cleaned(true, &mut settings);
    }
    outputs.extend(kept);
    // Outputs that no longer exist are removed so an opened project shows what was saved.
    // The old project-wide cleaned cloud is never written again.
    for file in [MERGED_FILE, CLEANED_FILE, MESH_FILE] {
        if !outputs.iter().any(|o| o.file == file) {
            fsutil::remove_after(&dir.join(file));
        }
    }
    if let Some(previous) = previous {
        let from = files::project_root(previous).unwrap_or_else(|_| previous.to_path_buf());
        for p in project.passes.iter().filter(|p| p.meta.picture_views_unread) {
            let rel = files::picture_views_path(p.id);
            if let Err(e) = crate::app::unread::bring_along(&from, dir, &rel) {
                log::warn!("{rel} was not brought along: {e}");
            }
        }
    }
    let mut not_brought: Vec<String> = Vec::new();
    if let Some(previous) = previous.filter(|_| !unread.is_empty()) {
        let from = files::project_root(previous).unwrap_or_else(|_| previous.to_path_buf());
        let of_passes = project.passes.iter().flat_map(|p| p.meta.unread.iter().flat_map(|u| u.files.iter().cloned()));
        for rel in of_passes.chain(unread.passes.iter().map(|r| files::pass_dir(r.id))).chain(outputs.iter().filter(|o| unread.outputs.contains(o)).map(|o| o.file.clone())) {
            if !crate::app::unread::bring_along(&from, dir, &rel)? {
                log::warn!("{rel} was not brought along from {} (not there)", from.display());
                not_brought.push(rel);
            }
        }
    }
    let mut other = serde_json::Map::new();
    let deleted: Vec<u32> = unread.deleted.iter().copied().filter(|id| !passes.iter().any(|p| p.id == *id)).collect();
    // (Unknown fields are carried over from the project file replaced: an old list is emptied.)
    let had = |d: &Path| files::locate(d).and_then(|l| files::read_project_file(&l.file)).is_ok_and(|f| f.other.contains_key(files::DELETED_PASSES_FIELD));
    if !deleted.is_empty() || had(dir) || previous.is_some_and(had) {
        other.insert(files::DELETED_PASSES_FIELD.into(), deleted.into());
    }
    let file = ProjectFile {
        format: files::FORMAT_VERSION,
        name: project.name.clone(),
        reference_pass: project.reference.or(unread.passes.iter().find(|r| r.alignment.status == "reference").map(|r| r.id)),
        next_pass_id: project.next_pass_id,
        passes,
        outputs,
        settings,
        notes: project.notes.clone(),
        merged_table_cut: if keeps_merged { unread.merged_table_cut } else { project.merged_table_cut.as_ref().map(table_cut_record) },
        other,
    };
    // The project file last, as always; every pass file above is already written (streamed).
    files::save_project_file_carrying(dir, &file, previous).map(|_| not_brought).map_err(e)
}

/// Reads a project: its folder, its `.scancraft` file, or an older folder with `project.json`.
/// Parts that cannot be read are left out ([`load_readable`] says which).
#[cfg(test)]
pub fn load(path: &Path) -> Result<StoredProject, String> {
    load_readable(path).map(|(project, _)| project)
}

/// [`load`], with what could not be read: a damaged or missing file costs only the part it holds
/// (`crate::app::unread`). A project that names files outside its folder is refused, and so is one of
/// which nothing at all can be read.
pub fn load_readable(path: &Path) -> Result<(StoredProject, Unread), String> {
    let location = files::locate(path).map_err(|e| e.to_string())?;
    let dir = location.root.as_path();
    let (mut file, mut keyframes) = files::load_readable(dir).map_err(|e| e.to_string())?;
    let mut unread = Unread { deleted: file.deleted_passes(), ..Default::default() };
    let mut why_first = None;
    let mut passes = Vec::new();
    for record in &file.passes {
        let mut leave_out = |why: String| {
            log::warn!("pass {} ({}) not read: {why}", record.id, record.name);
            unread.names.push(record.name.clone());
            unread.passes.push(record.clone());
            why_first.get_or_insert(why);
        };
        let kfs = match keyframes.iter_mut().find(|(id, _)| *id == record.id).map(|(_, k)| std::mem::replace(k, Ok(Vec::new()))) {
            Some(Err(e)) => {
                leave_out(e.to_string());
                continue;
            }
            Some(Ok(k)) => k,
            None => Vec::new(),
        };
        let device: Option<DeviceInfo> = serde_json::from_value(record.device.clone()).ok();
        let (origin, surface_file) = origin_of(&record.scan_config);
        let surface = match (&origin, surface_file) {
            (PassOrigin::File { .. }, Some(file)) => {
                let file = files::resolve(dir, &file).map_err(|e| format!("the surface of {} cannot be read ({e})", record.name))?;
                match read_surface(&file) {
                    Ok(s) => Some(Arc::new(s)),
                    Err(e) => {
                        leave_out(format!("the surface of {} cannot be read ({e})", record.name));
                        continue;
                    }
                }
            }
            (PassOrigin::File { .. }, None) => return Err(format!("{} is an imported pass without a surface file", record.name)),
            _ => None,
        };
        let mut parts: Vec<UnreadPart> = Vec::new();
        let (scan_config, kept_config, odd) = read_scan_config(&record.scan_config);
        unread.names.extend(odd.iter().map(|k| format!("the setting {k} of {}", record.name)));
        let mut edit = None;
        if let Some(stored) = record.scan_config.get(CLEANED_KEY).and_then(|v| v.as_str()) {
            files::resolve(dir, stored).map_err(|e| format!("the cleaned surface of {} cannot be read ({e})", record.name))?;
            match read_cleaned(dir, record.id, stored) {
                Ok(c) => edit = Some(Arc::new(c)),
                Err(e) => {
                    let mut part = unread.part(&record.name, Part::Cleaned, vec![stored.to_string(), cleaned_counts_path(record.id)], &e);
                    part.entry = Some((CLEANED_KEY.into(), stored.into()));
                    parts.push(part);
                }
            }
        }
        let mut rgb_keyframes = Vec::new();
        if let Some(stored) = record.scan_config.get(RGB_KEYFRAMES_KEY).and_then(|v| v.as_str()) {
            let missing = match read_rgb_keyframes(dir, stored) {
                Ok((kfs, left)) => {
                    rgb_keyframes = kfs;
                    (!left.is_empty()).then(|| (format!("{} of the listed pictures", left.len()), left))
                }
                Err(ColourError::Unread(e)) => Some((e, Vec::new())),
                Err(ColourError::Outside(e)) => return Err(format!("the colour keyframes of {} cannot be read ({e})", record.name)),
            };
            if let Some((why, entries)) = missing {
                let mut part = unread.part(&record.name, Part::Colour, vec![rgb_dir_rel(record.id)], &why);
                part.entry = Some((RGB_KEYFRAMES_KEY.into(), stored.into()));
                part.entries = entries;
                parts.push(part);
            }
        }
        let markers = read_markers(dir, record.id).unwrap_or_else(|e| {
            parts.push(unread.part(&record.name, Part::Markers, vec![files::markers_path(record.id)], &e));
            Vec::new()
        });
        let marker_map = read_marker_map(dir, record.id).unwrap_or_else(|e| {
            parts.push(unread.part(&record.name, Part::MarkerMap, vec![marker_map_path(record.id)], &e));
            None
        });
        let (capture, beside) = crate::capture::read_noting(dir, record.id).map_or((None, Vec::new()), |(log, beside)| (Some(log), beside));
        if !beside.is_empty() {
            parts.push(unread.part(&record.name, Part::CaptureFiles, beside, "see above"));
        }
        if capture.is_none() && dir.join(scancraft_io::capture::capture_path(record.id)).exists() {
            let own = vec![scancraft_io::capture::capture_path(record.id), scancraft_io::capture::tracking_log_path(record.id), scancraft_io::capture::calibration_dir(record.id), files::live_mask_path(record.id)];
            parts.push(unread.part(&record.name, Part::Capture, own, "see above"));
        }
        let views_file = dir.join(files::views_path(record.id));
        let views = if views_file.is_file() { files::read_keyframe_views(&views_file).map_err(|e| e.to_string()) } else { Ok(Vec::new()) };
        let views = views.unwrap_or_else(|e| {
            parts.push(unread.part(&record.name, Part::Views, vec![files::views_path(record.id)], &e));
            Vec::new()
        });
        let keyframes = {
            let mut kf: Vec<KeyframeData> = kfs.into_iter().map(from_record).collect();
            apply_views(&mut kf, views);
            let without_still: Vec<[u64; 2]> = record.other.get(LEAVE_OUT_STILL_FIELD).and_then(|v| serde_json::from_value(v.clone()).ok()).unwrap_or_default();
            for k in &mut kf {
                k.leave_out_still = without_still.iter().any(|&[first, last]| (first..=last).contains(&k.id));
            }
            kf
        };
        let places = read_places(dir, record.id, &keyframes).unwrap_or_else(|e| {
            parts.push(unread.part(&record.name, Part::Places, vec![files::places_path(record.id)], &e));
            Vec::new()
        });
        // No question about these, only a log line: they only help to find a place again.
        let (picture_views, picture_views_unread) = match read_picture_views(dir, record.id) {
            Ok(views) => (views, false),
            Err(e) => {
                log::warn!("{}: {e}: not used", files::picture_views_path(record.id));
                (Vec::new(), true)
            }
        };
        let whole_basis_now = whole_pass_basis(record.frames, keyframes.iter().filter(|k| !k.discarded).count(), surface.as_ref().map_or(0, |s| s.points.len()));
        passes.push(StoredPass {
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
                capture: capture.map(|c| std::sync::Arc::new(std::sync::Mutex::new(c))),
                table_cut: record.table_cut.as_ref().and_then(known_table),
                // Only for the cleaned surface it was set on: an older version keeps the fields
                // when it resets or cleans the pass again, and they then mean nothing. An object
                // set for the whole pass (nothing had to be removed, so there is no cleaned
                // surface) stays set while the pass has none: it cannot have been cleaned by a
                // version that does not know the flag.
                track_basis: record.other.get(TRACK_BASIS_FIELD).and_then(|v| v.as_str()).and_then(track_basis_from_name),
                turntable_region: record.other.get(TURNTABLE_REGION_FIELD).and_then(turntable_region_from_value),
                dense_marker_fusion: record.other.get(DENSE_MARKER_FUSION_FIELD).and_then(|v| v.as_bool()).unwrap_or(false),
                one_layer_fusion: record.other.get(ONE_LAYER_FUSION_FIELD).and_then(|v| v.as_bool()).unwrap_or(false),
                marker_line_pieces: record.other.get(MARKER_LINE_PIECES_FIELD).and_then(|v| v.as_bool()).unwrap_or(false),
                tracked_again: record.other.get(TRACKED_AGAIN_FIELD).and_then(|v| serde_json::from_value(v.clone()).ok()),
                pass_checked: record.other.get(CHECKED_FIELD).and_then(|v| serde_json::from_value(v.clone()).ok()),
                world_start_keyframe_id: record.other.get(WORLD_START_KEYFRAME_FIELD).and_then(|v| v.as_u64()).unwrap_or(0),
                worlds: record.other.get(WORLDS_FIELD).and_then(|v| serde_json::from_value(v.clone()).ok()).unwrap_or_default(),
                object_set: record.other.get(OBJECT_SET_FIELD).and_then(|v| v.as_bool()).unwrap_or(false)
                    && match edit.as_deref() {
                        Some(e) => record.other.get(OBJECT_SET_SURFACE_FIELD).and_then(|v| v.as_str()) == Some(surface_fingerprint(e).as_str()),
                        // Empty: written by a build that did not record the basis; kept.
                        None => record.other.get(OBJECT_SET_SURFACE_FIELD).and_then(|v| v.as_str()).is_none_or(|f| f.is_empty() || f == whole_basis_now),
                    },
                marker_map,
                unread: parts,
                picture_views_unread,
                kept_config,
            },
            places,
            picture_views,
            keyframes,
            surface,
            edit,
            rgb_keyframes,
            // Optional: a missing or unreadable file only means it is computed again.
            mask: std::fs::read(dir.join(mask_path(record.id))).ok().and_then(|b| crate::isolation::ObjectMask::from_bytes(&b)).map(Arc::new),
            markers,
        });
    }
    // One reference: a pass that could not be read earlier may come back as a second one.
    let reference = file.reference_pass.filter(|id| passes.iter().any(|p| p.id == *id)).or_else(|| passes.iter().find(|p| p.meta.alignment == AlignState::Reference).map(|p| p.id));
    for p in passes.iter_mut().filter(|p| Some(p.id) != reference && p.meta.alignment == AlignState::Reference) {
        p.meta.alignment = AlignState::aligned(AlignMethod::Auto, None);
    }
    let output = |kind: &str| file.outputs.iter().find(|o| o.kind == kind);
    // (An output that cannot be read is left out, also one named outside the folder; that one is
    // not kept either.)
    let mut read = |o: &OutputRecord| {
        let path = files::resolve(dir, &o.file).ok()?;
        match scancraft_io::load_ply(&path) {
            Ok(got) => Some(got),
            Err(e) => {
                log::warn!("{} not read: {e}", path.display());
                unread.names.push(match o.kind.as_str() {
                    "mesh" => "the mesh".into(),
                    "merged" => "the merged model".into(),
                    kind => format!("the {kind} model"),
                });
                unread.outputs.push(o.clone());
                None
            }
        }
    };
    let merged = output("merged").and_then(|o| read(o).map(|(c, _)| (c, o.passes.clone())));
    let cleaned = output("cleaned").and_then(&mut read).map(|(c, _)| c);
    let mesh = output("mesh").and_then(&mut read).and_then(|(_, m)| m);
    if let (Some(why), true) = (why_first, passes.is_empty() && merged.is_none() && cleaned.is_none() && mesh.is_none()) {
        return Err(why);
    }
    let merged_table_cut = file.merged_table_cut.as_ref().and_then(known_table);
    MeshSource::check(&mut file.settings, output("mesh").map(|o| &o.passes[..]));
    if mesh.is_none() {
        unread.mesh_source = MeshSource::saved(&file.settings);
    }
    if merged.is_none() {
        unread.merged_table_cut = file.merged_table_cut;
        unread.merged_cleaned = crate::app::results::merged_was_cleaned(&file.settings);
    }
    unread.placed = passes.iter().filter(|p| p.meta.alignment.is_placed()).map(|p| (p.id, p.meta.transform)).collect();
    let project = StoredProject { name: file.name, reference: file.reference_pass, next_pass_id: file.next_pass_id, passes, merged, merged_table_cut, cleaned, mesh, settings: file.settings, notes: file.notes };
    Ok((project, unread))
}

/// Where a pass keeps the stored marker map it was tracked against (Global Marker step 2).
pub fn marker_map_path(id: u32) -> String {
    format!("{}/marker_map.json", scancraft_io::project::pass_dir(id))
}

fn write_marker_map(path: &Path, map: &scancraft_markers::StoredMarkerMap) -> Result<(), String> {
    fsutil::ensure_parent(path).map_err(|e| e.to_string())?;
    let json = serde_json::to_string_pretty(map).map_err(|e| e.to_string())?;
    fsutil::atomic_write(path, json.as_bytes()).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

/// A pass's stored marker map, if it has one (it only matters for continuing the pass).
fn read_marker_map(dir: &Path, id: u32) -> Result<Option<Arc<scancraft_markers::StoredMarkerMap>>, String> {
    let path = dir.join(marker_map_path(id));
    if !path.exists() {
        return Ok(None);
    }
    scancraft_markers::StoredMarkerMap::load(&path).map(|m| Some(Arc::new(m))).map_err(|e| e.to_string())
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
/// `{"thickness_mm", "spread_mm", "fraction", "reverse_fraction", "supporting", "tried", "range_mm":
/// [low, high] | null, "given_mm": 3.7 | null, "between_mm": [low, high] | null, "sideways_mm": 0.4 |
/// null, "pose": [...]}` or `null`. `range_mm`, the thicknesses the scans allow, `given_mm`, the one the
/// user measured, `between_mm`, the range the user gave, and `sideways_mm` are missing in older projects.
/// Written also as `null` (see [`PLACEMENT_DOUBT_FIELD`]); read only while the pass is still at the pose it
/// was saved with.
pub const THROUGH_WALL_FIELD: &str = "through_wall";

/// The pass field that says the pass was fused by the Full-field HD + Marker rules
/// ([`PassMeta::dense_marker_fusion`]): `true`. Optional; passes from before the rules have none.
pub const DENSE_MARKER_FUSION_FIELD: &str = "dense_marker_fusion";

/// The pass field that says the pass's frames are fused into one layer
/// ([`PassMeta::one_layer_fusion`]): `true`. Optional; passes from before the rule have none.
pub const ONE_LAYER_FUSION_FIELD: &str = "one_layer_fusion";

/// The pass field that names the frames whose surface goes without what stands still around the part
/// ([`scancraft_slam::Tracker::set_leave_out_still`]): `[[first id, last id], ...]`. Optional; passes from
/// before the rule have none and are rebuilt whole.
pub const LEAVE_OUT_STILL_FIELD: &str = "leave_out_still";

/// Rising numbers as `[first, last]` ranges.
fn id_ranges(ids: impl Iterator<Item = u64>) -> Vec<Vec<u64>> {
    let mut ranges: Vec<Vec<u64>> = Vec::new();
    for id in ids {
        match ranges.last_mut() {
            Some(r) if r[1] + 1 == id => r[1] = id,
            _ => ranges.push(vec![id, id]),
        }
    }
    ranges
}

/// Project file field of a pass whose marker detector runs the short laser-line-piece rules
/// ([`PassMeta::marker_line_pieces`]): `true`. Optional; passes from before the rules have none and
/// are rebuilt, continued and replayed without them.
pub const MARKER_LINE_PIECES_FIELD: &str = "marker_line_pieces";

/// The pass field that holds what the live mask's tracker model was made on
/// ([`PassMeta::track_basis`]): `"scene"` or `"object"`. Optional; older files have none.
pub const TRACK_BASIS_FIELD: &str = "track_basis";

/// The pass field that holds the first keyframe id of the present world frame
/// ([`PassMeta::world_start_keyframe_id`]), or `null`. Optional; older files have none.
pub const WORLD_START_KEYFRAME_FIELD: &str = "world_start_keyframe_id";

/// `(first frame id, world)` pairs ([`PassMeta::worlds`]), or `null`. Optional: without it only
/// the present world's start is known.
pub const WORLDS_FIELD: &str = "frame_worlds";

/// The pass field that holds a turntable pass's capture volume in the pass's own frame
/// ([`PassMeta::turntable_region`]), or `null`. Optional; older files have none.
pub const TURNTABLE_REGION_FIELD: &str = "turntable_region";

fn turntable_region_value(region: Option<scancraft_pipeline::TurntableRegion>) -> serde_json::Value {
    let Some(r) = region else { return serde_json::Value::Null };
    serde_json::json!({
        "normal": r.normal.to_array(),
        "offset_mm": r.offset,
        "center": r.center.to_array(),
        "radius_mm": r.radius_mm,
        "height_mm": r.height_mm,
        "plane_margin_mm": r.plane_margin_mm,
        "base": r.base.map(|b| serde_json::json!({ "depth_mm": b.depth_mm, "radius_mm": b.radius_mm })),
    })
}

fn turntable_region_from_value(v: &serde_json::Value) -> Option<scancraft_pipeline::TurntableRegion> {
    let vec3 = |key: &str| -> Option<Vec3> {
        let a = v.get(key)?.as_array()?;
        if a.len() != 3 {
            return None;
        }
        let out = Vec3::new(a[0].as_f64()? as f32, a[1].as_f64()? as f32, a[2].as_f64()? as f32);
        out.is_finite().then_some(out)
    };
    let num = |obj: &serde_json::Value, key: &str| -> Option<f32> {
        let x = obj.get(key)?.as_f64()? as f32;
        x.is_finite().then_some(x)
    };
    let normal = vec3("normal")?.normalize_or_zero();
    if normal == Vec3::ZERO {
        return None;
    }
    let offset = num(v, "offset_mm")?;
    let center = vec3("center")?;
    let radius_mm = num(v, "radius_mm").filter(|r| *r > 0.0)?;
    let height_mm = num(v, "height_mm").filter(|h| *h > 0.0)?;
    let plane_margin_mm = num(v, "plane_margin_mm").filter(|m| *m >= 0.0)?;
    let base = match v.get("base") {
        Some(b) if !b.is_null() => Some(scancraft_pipeline::RegionBase {
            depth_mm: num(b, "depth_mm").filter(|d| *d > 0.0)?,
            radius_mm: num(b, "radius_mm").filter(|r| *r > 0.0)?,
        }),
        _ => None,
    };
    Some(scancraft_pipeline::TurntableRegion { normal, offset, center, radius_mm, height_mm, plane_margin_mm, base })
}

/// The pass field that says Track Again made the pass's surface from its recording
/// ([`PassMeta::tracked_again`]), or `null`.
pub const TRACKED_AGAIN_FIELD: &str = "tracked_again";

/// The pass field that holds what Check Pass did to the pass's frames
/// ([`PassMeta::pass_checked`]), or `null`.
pub const CHECKED_FIELD: &str = "checked_pass";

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
        on_guess: false,
    })
}

/// The pass field for the doubt over `alignment` at `pose` ([`PLACEMENT_DOUBT_FIELD`]).
fn placement_doubt_value(alignment: AlignState, pose: &Transform) -> serde_json::Value {
    let Some(d) = alignment.doubt() else { return serde_json::Value::Null };
    let (t, q) = (pose.translation, pose.rotation);
    serde_json::json!({ "ratio": d.ratio, "alternative": d.alternative, "weak_wall": d.weak_wall, "by_hand": d.by_hand, "contested": d.contested, "uncertain_pair": d.uncertain_pair, "pose": [t.x, t.y, t.z, q.x, q.y, q.z, q.w] })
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
        "range_mm": w.range_mm.map(|(low, high)| [low, high]),
        "given_mm": w.given_mm,
        "between_mm": w.between_mm.map(|(low, high)| [low, high]),
        "sideways_mm": w.sideways_mm,
        "pose": [t.x, t.y, t.z, q.x, q.y, q.z, q.w],
    })
}

/// [`through_wall_value`] back. A thickness no wall can have here, or a range that is none, counts as
/// missing (the file is a text file, and the next Align Pass would search with it).
fn through_wall_from(record: &PassRecord) -> Option<scancraft_align::ThroughWall> {
    let v = record.other.get(THROUGH_WALL_FIELD)?;
    if !saved_at_the_pose(v, record) {
        return None;
    }
    let f = |key: &str| v.get(key).and_then(|x| x.as_f64()).map(|x| x as f32);
    let n = |key: &str| v.get(key).and_then(|x| x.as_u64()).map(|x| x as usize);
    use scancraft_align::quality::{WALL_MAX_MM, WALL_MIN_MM};
    let possible = WALL_MIN_MM - 0.01..=WALL_MAX_MM + 0.01;
    // Missing in projects saved before the thickness had a range.
    let range = |key: &str| v.get(key).and_then(|r| Some((r.get(0)?.as_f64()? as f32, r.get(1)?.as_f64()? as f32))).filter(|(low, high)| low <= high && possible.contains(low) && possible.contains(high));
    Some(scancraft_align::ThroughWall {
        thickness_mm: f("thickness_mm")?,
        spread_mm: f("spread_mm")?,
        fraction: f("fraction")?,
        reverse_fraction: f("reverse_fraction")?,
        supporting: n("supporting")?,
        tried: n("tried")?,
        range_mm: range("range_mm"),
        given_mm: f("given_mm").filter(|t| (WALL_MIN_MM..=WALL_MAX_MM).contains(t)),
        between_mm: range("between_mm"),
        sideways_mm: f("sideways_mm").filter(|mm| (0.0..100.0).contains(mm)),
    })
}

/// `state` with the doubt saved in `record`. An older version keeps the field as it is when it
/// aligns the pass again, so the doubt only counts while the pass is aligned at the pose it was
/// saved with; anything else (no field, `null`, a broken one) reads as a confident placement. But not one
/// through a wall that is not settled: a version that did not work out how sure the thickness is
/// called it Good, and saved no doubt.
fn with_doubt(state: AlignState, record: &PassRecord) -> AlignState {
    let AlignState::Aligned { method, quality, .. } = state else { return state };
    let wall = through_wall_from(record);
    let doubt = record.other.get(PLACEMENT_DOUBT_FIELD).and_then(|v| {
        if !saved_at_the_pose(v, record) {
            return None;
        }
        Some(PlacementDoubt { ratio: v.get("ratio").and_then(|r| r.as_f64()).map(|r| r as f32), alternative: v.get("alternative").and_then(|a| a.as_bool()).unwrap_or(false), weak_wall: v.get("weak_wall").and_then(|a| a.as_bool()).unwrap_or(false), by_hand: v.get("by_hand").and_then(|a| a.as_bool()).unwrap_or(false), contested: v.get("contested").and_then(|a| a.as_bool()).unwrap_or(false), uncertain_pair: v.get("uncertain_pair").and_then(|a| a.as_bool()).unwrap_or(false) })
    });
    let doubt = doubt.or_else(|| wall.is_some_and(|w| !w.settled()).then_some(PlacementDoubt { ratio: None, alternative: false, weak_wall: true, by_hand: false, contested: false, uncertain_pair: false }));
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
    let config = tracker_config(&stored.meta.scan_config, stored.meta.device.as_ref(), stored.meta.dense_marker_fusion, stored.meta.one_layer_fusion);
    let kfs = std::mem::take(&mut stored.keyframes).into_iter().map(Keyframe::from_data).collect();
    let mut tracker = Tracker::from_keyframes(config, kfs);
    tracker.set_world_start_keyframe_id(stored.meta.world_start_keyframe_id);
    if !stored.meta.worlds.is_empty() {
        tracker.set_worlds(stored.meta.worlds.clone());
    }
    tracker.set_place_frames(std::mem::take(&mut stored.places));
    tracker.set_picture_views(std::mem::take(&mut stored.picture_views));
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
#[path = "../../../crates/scancraft-pipeline/tests/common/picture_sessions.rs"]
mod picture_sessions;

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_align::synthetic;
    use scancraft_core::PointCloud;

    #[test]
    fn an_obsolete_colour_directory_loses_only_its_numbered_pictures() {
        let dir = std::env::temp_dir().join(format!("scancraft-rgb-removal-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let rgb = dir.join("pass-1/rgb");
        std::fs::create_dir_all(rgb.join("nested/pass-1")).unwrap();
        std::fs::write(dir.join("Part.scancraft"), b"old project").unwrap();
        std::fs::write(rgb.join("view-000000.jpg"), b"old picture").unwrap();
        std::fs::write(rgb.join("kf-2.jpg"), b"old keyframe picture").unwrap();
        std::fs::write(rgb.join("thesis.old.tmp"), b"the user's file").unwrap();
        std::fs::write(rgb.join("nested/Nested.scancraft"), b"another project").unwrap();
        std::fs::write(rgb.join("nested/pass-1/raw.bin"), b"another project's scan").unwrap();
        fsutil::save_set(&dir, || Ok("Part.scancraft".to_string()), || {
            retire_rgb_pictures(&rgb);
            fsutil::atomic_write(&dir.join("Part.scancraft"), b"new project").map_err(|e| e.to_string())
        })
        .unwrap();
        assert!(!rgb.join("view-000000.jpg").exists() && !rgb.join("kf-2.jpg").exists(), "the recorder's pictures are removed");
        assert_eq!(std::fs::read(rgb.join("thesis.old.tmp")).unwrap(), b"the user's file");
        assert_eq!(std::fs::read(rgb.join("nested/Nested.scancraft")).unwrap(), b"another project");
        assert_eq!(std::fs::read(rgb.join("nested/pass-1/raw.bin")).unwrap(), b"another project's scan");
        assert!(
            !std::fs::read_dir(&dir).unwrap().flatten().any(|e| e.file_name().to_string_lossy().starts_with(".scancraft-save-")),
            "the save folder is gone after the swap"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_full_field_marker_pass_tracker_starts_with_the_dense_marker_rules_and_others_do_not() {
        use scancraft_driver::TrackingMode;
        for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker] {
            let config = ScanConfig { light: LightSource::FullFieldHd, tracking, ..ScanConfig::default() };
            let t = tracker_config(&config, None, true, false);
            assert_eq!(t.dense_marker, Some(scancraft_slam::DenseMarkerFusion::default()), "{tracking:?}");
            assert_eq!(t.noise.surface.min_observations, scancraft_slam::DenseMarkerFusion::default().min_observations);
            assert_eq!(t.noise.carve_margin_mm, scancraft_slam::DenseMarkerFusion::default().carve_margin_mm);
        }
        // A pass fused before the rules (no flag) is rebuilt, and so continued, with its plain fusion.
        let ff_marker = ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        let old = tracker_config(&ff_marker, None, false, false);
        assert_eq!(old.dense_marker, None);
        assert_eq!(old.noise.surface.min_observations, 0);
        assert!(PassMeta::new(ff_marker.clone(), None, PassStart::Moved).dense_marker_fusion, "a new pass is fused with the rules");
        assert!(!PassMeta::new(ScanConfig { tracking: TrackingMode::Feature, ..ff_marker }, None, PassStart::Moved).dense_marker_fusion);
        // Feature tracking (ICP) and laser lines (pose-led) keep their fusion exactly.
        for (light, tracking) in [
            (LightSource::FullFieldHd, TrackingMode::Feature),
            (LightSource::CrossLines, TrackingMode::Marker),
            (LightSource::CrossLines, TrackingMode::Color),
            (LightSource::CrossLines, TrackingMode::Feature),
            (LightSource::SingleLine, TrackingMode::Marker),
            (LightSource::VcselRapid, TrackingMode::Feature),
        ] {
            let config = ScanConfig { light, tracking, ..ScanConfig::default() };
            let t = tracker_config(&config, None, true, false);
            assert_eq!(t.dense_marker, None, "{light:?} + {tracking:?}");
            assert_eq!(t.noise.carve_margin_mm, NoiseConfig::default().carve_margin_mm);
            assert_eq!(t.noise.surface.merge_along_normal_mm, 0.0);
            assert_eq!(t.noise.surface.min_observations, 0);
        }
    }

    /// A tracker fed with synthetic views of the test object.
    #[test]
    fn a_new_hybrid_pass_fuses_into_one_layer_and_an_old_one_stays_as_it_was() {
        use scancraft_driver::TrackingMode;
        let one_layer = SurfaceFilter::default().one_layer();
        for tracking in [TrackingMode::Feature, TrackingMode::Color] {
            let config = ScanConfig { light: LightSource::HybridHd, tracking, ..ScanConfig::default() };
            let meta = PassMeta::new(config.clone(), None, PassStart::Moved);
            assert!(meta.one_layer_fusion, "{tracking:?}");
            assert_eq!(tracker_config(&config, None, false, true).noise.surface, one_layer);
            assert_eq!(tracker_config(&config, None, false, false).noise.surface, SurfaceFilter::default(), "a pass from before the rule");
            // The live tracker of a new pass starts with the same rules as the one rebuilt from the
            // saved pass.
            let worker = crate::worker::WorkerConfig {
                min_mm: 150.0, max_mm: 450.0, point_pitch_mm: config.accuracy.point_pitch_mm(), imu_to_sensor: None, laser_metro: None,
                live_mask_off: None, transport: None, marker_line_pieces: false, colour_geometry_version: None, one_layer: true,
                hybrid_dots: scancraft_pipeline::hybrid_dots_default(true), hybrid_movement: true, wide_dots: scancraft_pipeline::wide_dots_default(&config), dot_place: false,
                leave_out_still: false, still_background: false, colour_ahead: None,
            };
            let live = crate::worker::new_tracker(&worker);
            assert_eq!(format!("{:?}", live.lock().unwrap().config()), format!("{:?}", tracker_config(&config, None, false, true)));
        }
        // Only the mode that was measured.
        for (light, tracking) in [
            (LightSource::HybridHd, TrackingMode::Marker),
            (LightSource::FullFieldHd, TrackingMode::Feature),
            (LightSource::VcselRapid, TrackingMode::Color),
            (LightSource::CrossLines, TrackingMode::Marker),
        ] {
            let config = ScanConfig { light, tracking, ..ScanConfig::default() };
            assert!(!PassMeta::new(config.clone(), None, PassStart::Moved).one_layer_fusion, "{light:?} + {tracking:?}");
            assert_eq!(format!("{:?}", tracker_config(&config, None, true, true)), format!("{:?}", tracker_config(&config, None, true, false)));
        }
    }

    #[test]
    fn a_laser_pass_tracker_starts_with_the_pose_spread_output_rule() {
        for light in [LightSource::CrossLines, LightSource::SingleLine] {
            let config = ScanConfig { light, ..ScanConfig::default() };
            assert_eq!(
                tracker_config(&config, None, true, false).noise.surface.min_view_spread_mm,
                POSE_LED_MIN_VIEW_SPREAD_MM,
                "{light:?} is pose-led"
            );
        }
        for light in [LightSource::FullFieldHd, LightSource::VcselRapid, LightSource::HybridHd] {
            let config = ScanConfig { light, ..ScanConfig::default() };
            assert_eq!(tracker_config(&config, None, true, false).noise.surface.min_view_spread_mm, 0.0, "{light:?} is dense depth");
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
        crate::app::tests::test_tmp::register(&dir);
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
                StoredPass { id: 1, name: "Pass 1".into(), frames: 10, visible: true, meta: reference, keyframes: keyframes.clone(), surface: None, edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() },
                StoredPass { id: 2, name: "Flipped".into(), frames: 20, visible: false, meta: aligned.clone(), keyframes: keyframes.clone(), surface: None, edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() },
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
        crate::app::tests::test_tmp::register(&dir);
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
                StoredPass { id: 1, name: "Pass 1".into(), frames: 4, visible: true, meta: reference, keyframes: keyframes.clone(), surface: None, edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() },
                StoredPass { id: 2, name: "shell.ply".into(), frames: 0, visible: true, meta: imported.clone(), keyframes: Vec::new(), surface: Some(Arc::clone(&s)), edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() },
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
        // A missing surface file is reported, not opened as an empty pass; the other pass opens.
        std::fs::remove_file(dir.join(surface_path(2))).unwrap();
        let (rest, unread) = load_readable(&dir).unwrap();
        assert_eq!(rest.passes.iter().map(|p| p.id).collect::<Vec<_>>(), [1]);
        assert!(unread.notice().is_some_and(|n| n.contains("shell.ply")) && unread.passes[0].id == 2);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_cleaned_pass_round_trips_with_its_observation_counts() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-cleaned-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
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
            passes: vec![StoredPass { id: 1, name: "shell.ply".into(), frames: 0, visible: true, meta, keyframes: Vec::new(), surface: Some(Arc::clone(&s)), edit: Some(Arc::clone(&edit)), rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() }],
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
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let mut reference = PassMeta::imported("a.ply".into());
        reference.alignment = AlignState::Reference;
        let wall = scancraft_align::ThroughWall { thickness_mm: 3.7, spread_mm: 0.12, fraction: 0.97, reverse_fraction: 0.93, supporting: 2, tried: 3, range_mm: Some((3.3, 4.1)), given_mm: Some(3.6), between_mm: Some((3.0, 4.5)), sideways_mm: Some(0.4) };
        let weak = PlacementDoubt { ratio: None, alternative: false, weak_wall: true, by_hand: false, contested: false, uncertain_pair: false };
        let mut through = PassMeta::imported("b.ply".into());
        through.transform = Transform { rotation: Quat::from_rotation_x(3.0), translation: Vec3::new(10.0, 20.0, -5.0), scale: Vec3::ONE };
        through.alignment = AlignState::Aligned { method: AlignMethod::Auto, quality: None, doubt: Some(weak), check: None, wall: Some(wall) };
        let s = surface();
        let pass = |id: u32, meta: PassMeta| StoredPass { id, name: format!("p{id}"), frames: 0, visible: true, meta, keyframes: Vec::new(), surface: Some(Arc::clone(&s)), edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() };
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
        // A project from before the thickness had a range opens without one.
        let file = files::locate(&dir).unwrap().file;
        let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
        let saved = json["passes"][1][THROUGH_WALL_FIELD].as_object_mut().expect("the wall is saved");
        assert!(saved.remove("range_mm").is_some() && saved.remove("given_mm").is_some() && saved.remove("between_mm").is_some() && saved.remove("sideways_mm").is_some());
        // That version called it Good, without a doubt.
        json["passes"][1][PLACEMENT_DOUBT_FIELD] = serde_json::Value::Null;
        let write = |json: &serde_json::Value| std::fs::write(&file, serde_json::to_vec_pretty(json).unwrap()).unwrap();
        write(&json);
        let old = load(&dir).unwrap().passes[1].meta.alignment;
        assert_eq!(old.wall(), Some(scancraft_align::ThroughWall { range_mm: None, given_mm: None, between_mm: None, sideways_mm: None, ..wall }));
        assert_eq!(old.doubt(), Some(weak), "nobody worked out how sure its thickness is");
        assert!(old.label().ends_with("wall thickness not checked"), "{}", old.label());
        // Numbers no wall has here are none; a wall of this version that is sure keeps no doubt.
        for (key, broken) in [("given_mm", serde_json::json!(1e9)), ("given_mm", serde_json::json!(-5)), ("given_mm", serde_json::json!(0)), ("range_mm", serde_json::json!([4.1, 3.3])), ("range_mm", serde_json::json!([3.3, 1e9])), ("between_mm", serde_json::json!([-1, 4]))] {
            let mut file = json.clone();
            for (key, value) in [("range_mm", serde_json::json!([3.3, 4.1])), ("given_mm", serde_json::json!(3.6)), ("between_mm", serde_json::json!([3.0, 4.5])), ("sideways_mm", serde_json::json!(0.4))] {
                file["passes"][1][THROUGH_WALL_FIELD][key] = value;
            }
            write(&file);
            let sure = load(&dir).unwrap().passes[1].meta.alignment;
            assert_eq!((sure.wall(), sure.doubt()), (Some(wall), None));
            file["passes"][1][THROUGH_WALL_FIELD][key] = broken.clone();
            write(&file);
            let w = load(&dir).unwrap().passes[1].meta.alignment.wall().expect("the wall itself stays");
            let read = match key {
                "given_mm" => w.given_mm.is_none(),
                "range_mm" => w.range_mm.is_none(),
                _ => w.between_mm.is_none(),
            };
            assert!(read, "{key} {broken}: {w:?}");
        }
        // Moved since (an older version re-aligned the pass): neither counts.
        json["passes"][1]["transform"]["translation"][0] = serde_json::json!(55.0);
        std::fs::write(&file, serde_json::to_vec_pretty(&json).unwrap()).unwrap();
        let moved = load(&dir).unwrap().passes[1].meta.alignment;
        assert_eq!((moved.wall(), moved.doubt()), (None, None), "{moved:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_placement_doubt_round_trips_and_only_counts_at_the_pose_it_was_saved_with() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-doubt-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let mut reference = PassMeta::imported("a.ply".into());
        reference.alignment = AlignState::Reference;
        let doubt = PlacementDoubt { ratio: Some(0.84), alternative: true, weak_wall: false, by_hand: false, contested: false, uncertain_pair: false };
        let mut guess = PassMeta::imported("b.ply".into());
        guess.transform = Transform { rotation: Quat::from_rotation_z(2.0), translation: Vec3::new(12.5, -30.25, 4.0), scale: Vec3::ONE };
        guess.alignment = AlignState::Aligned { method: AlignMethod::AllPasses, quality: None, doubt: Some(doubt), check: None, wall: None };
        let mut sure = PassMeta::imported("c.ply".into());
        sure.alignment = AlignState::aligned(AlignMethod::Auto, None);
        let s = surface();
        let pass = |id: u32, meta: PassMeta| StoredPass {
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
            places: Vec::new(), picture_views: Vec::new(),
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
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let s = surface();
        let pass = |id: u32, flag: bool| {
            let mut meta = PassMeta::imported(format!("{id}.ply"));
            meta.dense_marker_fusion = flag;
            meta.one_layer_fusion = flag;
            StoredPass { id, name: format!("p{id}"), frames: 0, visible: true, meta, keyframes: Vec::new(), surface: Some(Arc::clone(&s)), edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() }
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
        let flags: Vec<_> = load(&dir).unwrap().passes.iter().map(|p| p.meta.one_layer_fusion).collect();
        assert_eq!(flags, vec![true, false]);
        let file = files::locate(&dir).unwrap().file;
        let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
        assert_eq!(json["passes"][1][DENSE_MARKER_FUSION_FIELD], false, "written also when off: Track Again can switch it");
        assert_eq!(json["passes"][1][ONE_LAYER_FUSION_FIELD], false, "this one too");
        for p in json["passes"].as_array_mut().unwrap() {
            p.as_object_mut().unwrap().remove(DENSE_MARKER_FUSION_FIELD);
            p.as_object_mut().unwrap().remove(ONE_LAYER_FUSION_FIELD);
        }
        std::fs::write(&file, serde_json::to_vec_pretty(&json).unwrap()).unwrap();
        assert!(load(&dir).unwrap().passes.iter().all(|p| !p.meta.dense_marker_fusion && !p.meta.one_layer_fusion), "an older file: plain fusion");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_marker_line_pieces_flag_is_saved_and_old_files_have_none() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-line-pieces-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let s = surface();
        let pass = |id: u32, flag: bool| {
            let mut meta = PassMeta::imported(format!("{id}.ply"));
            meta.marker_line_pieces = flag;
            StoredPass { id, name: format!("p{id}"), frames: 0, visible: true, meta, keyframes: Vec::new(), surface: Some(Arc::clone(&s)), edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() }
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
        assert_eq!(json["passes"][1][MARKER_LINE_PIECES_FIELD], false, "written also when off: Track Again can switch it");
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
    fn the_turntable_region_is_saved_and_old_files_have_none() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-tt-region-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let s = surface();
        let region = scancraft_pipeline::TurntableRegion {
            normal: Vec3::new(0.0, -0.5, 0.8660254),
            offset: -209.0,
            center: Vec3::new(0.5, 310.0, -62.0),
            radius_mm: 120.0,
            height_mm: 140.0,
            plane_margin_mm: 3.0,
            base: Some(scancraft_pipeline::RegionBase { depth_mm: 8.0, radius_mm: 105.0 }),
        };
        let pass = |id: u32, r: Option<scancraft_pipeline::TurntableRegion>| {
            let mut meta = PassMeta::imported(format!("{id}.ply"));
            meta.turntable_region = r;
            StoredPass { id, name: format!("p{id}"), frames: 0, visible: true, meta, keyframes: Vec::new(), surface: Some(Arc::clone(&s)), edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() }
        };
        let project = StoredProject {
            name: "TurntableRegion".into(),
            reference: Some(1),
            next_pass_id: 3,
            passes: vec![pass(1, Some(region)), pass(2, None)],
            merged: None,
            merged_table_cut: None,
            cleaned: None,
            mesh: None,
            settings: serde_json::json!({}),
            notes: String::new(),
        };
        save(&dir, &project).unwrap();
        let loaded = load(&dir).unwrap();
        let got = loaded.passes[0].meta.turntable_region.expect("saved region");
        assert!((got.normal - region.normal.normalize()).length() < 1e-5);
        assert!((got.offset - region.offset).abs() < 1e-4);
        assert!((got.center - region.center).length() < 1e-4);
        assert_eq!((got.radius_mm, got.height_mm, got.plane_margin_mm, got.base), (region.radius_mm, region.height_mm, region.plane_margin_mm, region.base));
        assert!(loaded.passes[1].meta.turntable_region.is_none());
        let file = files::locate(&dir).unwrap().file;
        let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
        for p in json["passes"].as_array_mut().unwrap() {
            p.as_object_mut().unwrap().remove(TURNTABLE_REGION_FIELD);
        }
        std::fs::write(&file, serde_json::to_vec_pretty(&json).unwrap()).unwrap();
        assert!(load(&dir).unwrap().passes.iter().all(|p| p.meta.turntable_region.is_none()));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_basis_a_pass_was_tracked_on_is_saved_and_old_files_have_none() {
        use scancraft_io::live_mask::{GateDecision, LiveMaskEvent, TrackBasis};
        let dir = std::env::temp_dir().join(format!("scancraft-app-basis-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let s = surface();
        let pass = |id: u32, basis: Option<TrackBasis>| {
            let mut meta = PassMeta::imported(format!("{id}.ply"));
            meta.track_basis = basis;
            StoredPass { id, name: format!("p{id}"), frames: 0, visible: true, meta, keyframes: Vec::new(), surface: Some(Arc::clone(&s)), edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() }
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
        crate::app::tests::test_tmp::register(&dir);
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
            faces: None,
        };
        let mut aligned = PassMeta::imported("b.ply".into());
        aligned.alignment = AlignState::aligned(AlignMethod::AllPasses, Some(quality));
        let s = surface();
        let object: Vec<bool> = (0..s.len()).map(|i| i % 3 != 0).collect();
        let kept = object.iter().filter(|o| **o).count();
        let mask = crate::isolation::ObjectMask { key: 0xDEAD_BEEF_1234, object, support: Some(scancraft_align::Plane::through(Vec3::new(0.0, 0.0, -1.0), Vec3::Z)), kept, fallback: false, unsure: None, kf_key: None, positions: None };
        let pass = |id: u32, meta: PassMeta, mask: Option<Arc<crate::isolation::ObjectMask>>| StoredPass {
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
            places: Vec::new(), picture_views: Vec::new(),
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
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let mut meta = PassMeta::imported("raw_preview.ply".into());
        meta.alignment = AlignState::Reference;
        let revo = PassMarker::from_revo(&scancraft_io::RevoMarker { centre: [108.9, 85.9, 260.6], normal: [0.0, 0.6, -0.8], radius_mm: 3.05, id: -1 });
        let tracked = PassMarker::tracked([1.0, 2.0, 3.0], true);
        let s = surface();
        let pass = |id: u32, markers: Vec<PassMarker>| StoredPass {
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
            places: Vec::new(), picture_views: Vec::new(),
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
        // So is a doubt over the faces, as its own thing. An older version finds `weak` in the file.
        for faces in [FaceDoubt::Differ(0.41), FaceDoubt::TooLittle] {
            let doubted = Quality { weak: false, faces: Some(faces), ..weak };
            let json = serde_json::to_string(&alignment_record(AlignState::aligned(AlignMethod::ByHand, Some(doubted)))).unwrap();
            assert!(json.contains("\"weak\":true"), "{json}");
            let q = alignment_state(&serde_json::from_str::<AlignmentRecord>(&json).unwrap()).quality().unwrap();
            assert_eq!((q.faces, q.weak), (Some(faces), false), "{json}");
            assert_ne!(q.verdict(), scancraft_align::Verdict::Good);
        }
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
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let mut meta = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
        meta.alignment = AlignState::Reference;
        let project = StoredProject {
            name: "Old".into(),
            reference: Some(1),
            next_pass_id: 2,
            passes: vec![StoredPass { id: 1, name: "Pass 1".into(), frames: 1, visible: true, meta, keyframes: Vec::new(), surface: None, edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() }],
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
    #[ignore = "simulator capture, save and three continuations"]
    fn picture_return_after_project_reload() {
        let dir = std::env::temp_dir().join(format!("scancraft-picture-return-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let (config, mut motion) = picture_sessions::scene(false);
        motion.still_things = &[];
        let (tracker, rgb_keyframes) = picture_sessions::session(&motion, 137);
        let (keyframes, places, picture_views) = tracker_frames(&tracker);
        let pass = StoredPass {
            id: 1, name: "Vase".into(), frames: 137, visible: true,
            meta: PassMeta::new(config, None, PassStart::Moved),
            keyframes, surface: None, edit: None, rgb_keyframes, mask: None, markers: Vec::new(), places, picture_views,
        };
        let project = StoredProject {
            name: "Vase".into(), reference: Some(1), next_pass_id: 2, passes: vec![pass],
            merged: None, merged_table_cut: None, cleaned: None, mesh: None, settings: serde_json::json!({}), notes: String::new(),
        };
        save(&dir, &project).unwrap();
        for (start, refuse) in [(121, 0), (61, 0), (201, 38)] {
            let mut pass = rebuild(load(&dir).unwrap().passes.remove(0));
            picture_sessions::resume(&mut pass.tracker, &pass.stored.rgb_keyframes, &motion, start, refuse, true);
        }
        // Discarded from the 70th frame on (beyond 103 degrees), saved and reopened: that side is
        // not found, the kept one is.
        let mut pass = rebuild(load(&dir).unwrap().passes.remove(0));
        let from = pass.tracker.keyframes()[69].id;
        let views = pass.tracker.picture_views().len();
        pass.tracker.discard_from(from);
        let mut project = load(&dir).unwrap();
        project.passes[0].keyframes = tracker_frames(&pass.tracker).0;
        save(&dir, &project).unwrap();
        for (start, refuse, expect) in [(41, 0, true), (110, 32, false)] {
            let mut pass = rebuild(load(&dir).unwrap().passes.remove(0));
            assert_eq!(pass.tracker.picture_views().len(), views, "discarded frames keep their views");
            picture_sessions::resume(&mut pass.tracker, &pass.stored.rgb_keyframes, &motion, start, refuse, expect);
        }
        // Restored, saved and reopened: their side is found again.
        let mut pass = rebuild(load(&dir).unwrap().passes.remove(0));
        let back: Vec<(u64, bool)> = pass.tracker.keyframes().iter().map(|k| (k.id, false)).collect();
        pass.tracker.set_discarded_many(&back);
        let mut project = load(&dir).unwrap();
        project.passes[0].keyframes = tracker_frames(&pass.tracker).0;
        save(&dir, &project).unwrap();
        let mut pass = rebuild(load(&dir).unwrap().passes.remove(0));
        picture_sessions::resume(&mut pass.tracker, &pass.stored.rgb_keyframes, &motion, 110, 0, true);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The picture search's views are saved with the pass and read back as they were, also what a
    /// later version added to them. A file that cannot be read costs only itself. 250 views of the
    /// worst pictures there are (noise, every corner) stay under 8 MB and are read within 0.5 s.
    #[test]
    fn picture_views_are_saved_bounded_and_a_damaged_file_is_ignored() {
        use scancraft_color::picture_return::{encoded, finish, measured_view};
        let dir = std::env::temp_dir().join(format!("scancraft-app-picture-views-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let mut tracker = tracker_for(&synthetic::ring(Vec3::ZERO, 0.6, 0.0, 0.5, 5, 260.0));
        let frames: Vec<u64> = tracker.keyframes().iter().map(|k| k.id).collect();
        let mut seed = 1u32;
        for i in 0..250usize {
            let data: Vec<u8> = (0..320 * 256).flat_map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 17;
                seed ^= seed << 5;
                [(seed >> 24) as u8; 3]
            }).collect();
            let image = scancraft_core::RgbImage { width: 320, height: 256, channels: 3, data };
            let corners = (0..1200).map(|c| (glam::Vec2::new((c % 40) as f32 * 8.0, (c / 40) as f32 * 8.0), Vec3::new(c as f32 * 0.1, 300.0, -1.0)));
            let mut view = measured_view(frames[i % frames.len()], &image, corners).unwrap();
            assert_eq!(view.corners.len(), 1200);
            if i == 0 {
                view.extra = b"of a later version".to_vec();
            }
            tracker.add_picture_view(view).unwrap();
        }
        let (keyframes, places, picture_views) = tracker_frames(&tracker);
        let pass = StoredPass { id: 1, name: "Pass 1".into(), frames: 5, visible: true, meta: PassMeta::new(ScanConfig::default(), None, PassStart::Moved), keyframes, surface: None, edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places, picture_views: picture_views.clone() };
        let project = StoredProject { name: "Views".into(), reference: None, next_pass_id: 2, passes: vec![pass], merged: None, merged_table_cut: None, cleaned: None, mesh: None, settings: serde_json::json!({}), notes: String::new() };
        save(&dir, &project).unwrap();
        let file = dir.join(files::picture_views_path(1));
        let size = std::fs::metadata(&file).unwrap().len();
        assert!(size <= 8_000_000, "{size} bytes");

        let started = std::time::Instant::now();
        let read = read_picture_views(&dir, 1).unwrap();
        read.iter().for_each(|v| finish(v));
        let took = started.elapsed();
        eprintln!("250 views: {size} bytes, read and made ready in {took:?}");
        assert!(cfg!(debug_assertions) || took < std::time::Duration::from_millis(500), "{took:?}");

        let reopened = rebuild(load(&dir).unwrap().passes.remove(0)).tracker;
        let all = reopened.picture_views();
        assert_eq!(all.len(), 250);
        for (a, b) in all.iter().zip(&picture_views) {
            assert_eq!((a.frame, a.mark, &a.corners, &a.extra), (b.frame, b.mark, &b.corners, &b.extra));
            assert_eq!(encoded(a), encoded(b));
        }
        assert_eq!(all[0].extra, b"of a later version");

        let bytes = std::fs::read(&file).unwrap();
        let mut newer = bytes.clone();
        newer[4] = 2;
        for damaged in [&bytes[..bytes.len() / 2], &bytes[..3], &newer[..]] {
            std::fs::write(&file, damaged).unwrap();
            let loaded = load(&dir).unwrap();
            assert!(loaded.passes[0].picture_views.is_empty() && loaded.passes[0].keyframes.len() == 5);
            assert!(loaded.passes[0].meta.unread.is_empty(), "no question, only a log line");
        }
        // Without the file the project opens, and a pass without views leaves none behind.
        std::fs::remove_file(&file).unwrap();
        let mut loaded = load(&dir).unwrap();
        assert!(loaded.passes[0].picture_views.is_empty());
        std::fs::write(&file, &bytes).unwrap();
        loaded.passes[0].picture_views.clear();
        save(&dir, &loaded).unwrap();
        assert!(!file.exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn rgb_keyframes_round_trip_through_a_project_folder() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-rgb-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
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
        let kf = scancraft_color::RgbKeyframe::new(3, &color_frame, cam, Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)), 42.5, 9).unwrap();
        let project = StoredProject {
            name: "RgbTest".into(),
            reference: Some(1),
            next_pass_id: 2,
            passes: vec![StoredPass {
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
                places: Vec::new(), picture_views: Vec::new(),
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
        let rgb = dir.join(rgb_dir_rel(1));
        for file in ["kf-000003.jpg", "view-000002.jpg", "reference.jpg"] {
            std::fs::write(rgb.join(file), b"unused").unwrap();
        }
        save(&dir, &project).unwrap();
        assert!(!rgb.join("kf-000003.jpg").exists());
        assert!(!rgb.join("view-000002.jpg").exists());
        assert!(rgb.join("reference.jpg").exists());
        let loaded = load(&dir).unwrap();
        assert_eq!(loaded.passes[0].rgb_keyframes.len(), 1);
        let back = &loaded.passes[0].rgb_keyframes[0];
        assert_eq!((back.id, back.timestamp_ms, back.width, back.height, back.depth_frame_index), (3, 120, 32, 24, 9));
        assert_eq!(&back.jpeg[..2], &[0xff, 0xd8]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// What Continue Pass finds its place on is saved with the pass, and used again only for the very
    /// poses it was found at.
    #[test]
    fn place_frames_are_saved_and_dropped_when_the_poses_are_not_theirs() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-places-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut tracker = tracker_for(&synthetic::ring(Vec3::ZERO, 0.6, 0.0, 0.5, 5, 260.0));
        let feature = |i: u16| PictureFeature { pixel: [i, 7], point: Vec3::new(i as f32, 300.0, -0.5), descriptor: [i as u64, 1, 2, u64::MAX] };
        let place = |k: &Keyframe| {
            let intrinsics = scancraft_core::PinholeIntrinsics { fx: 500.0, fy: 500.0, cx: 8.0, cy: 6.0 };
            let view = scancraft_slam::FreeSpaceView::from_u16(16, 12, intrinsics, 1.0, vec![300 + k.id as u16; 16 * 12]);
            let frame = KeyframeData { view, registration: vec![([k.id as f32, 0.5, 300.0], [0, 127, 0]); 4], coarse_voxels: Some(4), ..k.without_points() };
            PlaceFrame { stored: k.id, frame, picture: (0..5).map(feature).collect() }
        };
        let frames = tracker.keyframes().iter().map(place).collect();
        tracker.set_place_frames(frames);
        let (keyframes, places, picture_views) = tracker_frames(&tracker);
        assert!(places.len() == 5 && places[0].frame.view.is_some());
        let pass = StoredPass { id: 1, name: "Pass 1".into(), frames: 5, visible: true, meta: PassMeta::new(ScanConfig::default(), None, PassStart::Moved), keyframes, surface: None, edit: None, rgb_keyframes: Vec::new(), mask: None, markers: Vec::new(), places, picture_views };
        let mut project = StoredProject { name: "Desk".into(), reference: None, next_pass_id: 2, passes: vec![pass], merged: None, merged_table_cut: None, cleaned: None, mesh: None, settings: serde_json::json!({}), notes: String::new() };
        let again = || rebuild(load(&dir).unwrap().passes.remove(0)).tracker;
        save(&dir, &project).unwrap();
        let back = again().place_frames().to_vec();
        assert_eq!(back.len(), 5);
        for (a, b) in back.iter().zip(&project.passes[0].places) {
            assert!(a.stored == b.stored && a.frame == b.frame && a.picture == b.picture);
        }
        let file = dir.join(files::places_path(1));
        let written = std::fs::read(&file).unwrap();

        // An older version changed the pass and left the file it does not know.
        project.passes[0].keyframes[2].pose.translation.x += 0.01;
        save(&dir, &project).unwrap();
        assert!(again().has_place_frames(), "saved with these poses");
        std::fs::write(&file, &written).unwrap();
        assert!(!again().has_place_frames(), "the file is of other poses");
        // Damaged, or not there (a project from before it): the pass opens without.
        for broken in [&written[..written.len() / 2], b"SC"] {
            std::fs::write(&file, broken).unwrap();
            let tracker = again();
            assert!(!tracker.has_place_frames() && tracker.keyframes().len() == 5);
        }
        std::fs::remove_file(&file).unwrap();
        assert!(!again().has_place_frames());
        // A pass that lost them loses the file with the next save.
        std::fs::write(&file, &written).unwrap();
        project.passes[0].places.clear();
        save(&dir, &project).unwrap();
        assert!(!file.exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_older_project_without_views_bin_still_loads_and_rebuilds() {
        let dir = std::env::temp_dir().join(format!("scancraft-app-no-views-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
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
                places: Vec::new(), picture_views: Vec::new(),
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
