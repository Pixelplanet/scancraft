//! Retro-reflective marker tracking (Revo "Marker" and "Global Marker" tracking modes).
//!
//! Pipeline per frame (`docs/protocol/markers.md`):
//! 1. [`detect`]: dots in the left and right rectified IR images (local-contrast threshold,
//!    connected components, ellipse moments, sub-pixel intensity centroid);
//! 2. [`stereo`]: left/right matching along epipolar rows and triangulation into the sensor frame
//!    (+X right, +Y forward, +Z up);
//! 3. [`constellation`]: registration of the frame's markers against the pass's marker map
//!    (guess-based association, else triangle-signature RANSAC; Kabsch on all inliers);
//! 4. [`tracker::MarkerTracker`]: turns the registration into a `PoseHint` for the geometric
//!    tracker (`Fixed` when well constrained, `Prior` otherwise) and grows the [`map::MarkerMap`];
//! 5. [`global`]: two-phase Global Marker workflow with joint map refinement and JSON storage;
//!    [`library`]: stored marker maps (captured or imported) for its second step.
//!
//! Marker maps carry an environment / on-object tag per marker; [`map::align_marker_sets`]
//! registers the marker sets of two passes for the alignment stage.

pub mod constellation;
pub mod detect;
pub mod global;
pub mod library;
pub mod map;
pub mod split;
pub mod stereo;
pub mod tracker;

pub use constellation::{register, MatchConfig, RigidMatch};
pub use detect::{
    compare_rules, detect_markers, detect_markers_traced, keep_line_pieces_switch, line_pieces_env, line_pieces_env_value, DetectionTrace, DetectorConfig, LinePiecesEnv, Marker2D, RejectRule, RejectedCandidate, RuleComparison,
    LINE_PIECES_ENV,
};
pub use global::{join_doubles, refine_map, GlobalMarkerSession, RefineReport, JOIN_CANDIDATE_MM, JOIN_CASE1_ABS_MAX_MM, JOIN_CASE1_RMS_FACTOR, JOIN_CASE1_SHARED_MIN, JOIN_CASE2_ABS_MAX_MM, JOIN_CASE2_APART_MM, JOIN_CASE2_MIN_PAIRS, JOIN_CASE2_RMS_FACTOR, JOIN_CASE2_SIDE_MM, JOIN_DIAMETER_RATIO, JOIN_MAX_ROUNDS};
pub use library::{MapOrigin, StoredMarkerMap, MIN_MAP_MARKERS};
pub use map::{align_marker_sets, MapMarker, MarkerMap, MarkerSet, MarkerSetAlignment, MarkerTag, SharedMarkerMap, TagFilter};
pub use split::{CarrierRegion, SceneSplit, SplitReport, Zone};
pub use stereo::{estimate_right_cx_offset, match_stereo, Marker3D, StereoConfig, StereoGeometry};
pub use tracker::{
    DotState, FrameDetection, FrameObservation, FrameReport, MapMode, MarkerDetection, MarkerFrameState, MarkerTracker, MarkerTrackerConfig,
    SharedObservations, NEW_MARKER_SIGHTINGS, SEED_OBSERVATIONS,
};
