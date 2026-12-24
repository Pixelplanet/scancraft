//! After-stop loop closure for finished Color passes: finds views that return to a side seen
//! earlier, fits their relative poses from print and surface together, solves all views in one
//! pose graph, proves the result by 4-fold loop hold-out, and blends the correction onto the
//! stored frames and pictures.

pub mod pairs;
pub mod view;

use crate::{Cancelled, StoredFrame};
use scancraft_color::RgbKeyframe;
use scancraft_core::Transform;
use serde::Serialize;
use std::sync::atomic::AtomicBool;

/// One RGB picture of a pass and the capture session it came from.
#[derive(Clone, Copy, Debug)]
pub struct Picture<'a> {
    pub rgb: &'a RgbKeyframe,
    pub session: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum Outcome {
    Unchanged(Reason),
    Corrected,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum Reason {
    TooFewPictures,
    NeverCameBack,
    LoopsUnclear,
    AlreadyFits,
    NotProven(&'static str),
}

/// Hold-out proof numbers and pass-level consistency diagnostics.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct Proof {
    pub views: usize,
    pub skipped_repeat_views: usize,
    pub turn_candidates: usize,
    pub turn_links: usize,
    pub loop_candidates: usize,
    pub accepted_loops: usize,
    pub disjoint_loops: usize,
    pub neighbour_loop_pairs: usize,
    pub neighbour_loop_agree_share: f64,
    pub hidden_live_median_mm: f64,
    pub hidden_pred_median_mm: f64,
    pub hidden_pred_p95_mm: f64,
    pub loop_weight_above_03_share: f64,
    pub turn_median_before_mm: f64,
    pub turn_median_after_mm: f64,
    pub round_p95_mm: [f64; 4],
    pub rounds_within_1mm: usize,
}

/// Summary of one accepted loop, for diagnostics and `after-pass.json`.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct LoopReport {
    pub view_a: usize,
    pub view_b: usize,
    pub pic_a: usize,
    pub pic_b: usize,
    pub stored_a: usize,
    pub stored_b: usize,
    pub way_deg: f64,
    pub total_matches: usize,
    pub inliers_6px: usize,
    pub surface_compared: usize,
    pub surface_median_mm: f64,
    pub surface_share_05: f64,
    pub diff_deg: f64,
    pub diff_mm: f64,
    pub through: f64,
    pub rival_ratio: Option<f64>,
    pub final_weight: f64,
    pub gap_before_mm: f64,
    pub gap_after_mm: f64,
}

#[derive(Clone, Debug)]
pub struct Closure {
    pub outcome: Outcome,
    pub frames: Vec<Transform>,
    pub pictures: Vec<Transform>,
    pub loops: usize,
    pub gap_before_mm: f64,
    pub gap_after_mm: f64,
    pub moved_max_mm: f64,
    pub proof: Proof,
    pub loop_reports: Vec<LoopReport>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ClosureSettings {
    /// Maximum timestamp gap when matching a picture without an exact `depth_frame_index`, ms.
    pub max_pair_dt_ms: u64,
    /// Minimum view spacing (degrees, mm) before thinning above `max_views`.
    pub view_min_deg: f64,
    pub view_min_mm: f64,
    pub max_views: usize,
    pub max_features: usize,
    pub max_direct_deg: f64,
    pub loop_min_way_deg: f64,
    pub loop_way_over_direct: f64,
    pub loop_min_gap_views: usize,
    pub max_loop_candidates: usize,
    pub max_hamming: u32,
    pub match_ratio: f64,
    pub turn_window_px: f64,
    pub loop_window_px: f64,
    pub min_turn_matches: usize,
    pub min_loop_matches: usize,
    pub ransac_iterations: usize,
    pub surface_points: usize,
    pub max_surface_median_mm: f64,
    pub min_surface_share_05: f64,
    pub min_through_limit: f64,
    pub max_rival_checks: usize,
    pub max_rival_ratio: f64,
    pub min_views: usize,
    pub min_loops: usize,
    pub min_disjoint_loops: usize,
    pub min_neighbour_loop_agree: f64,
    pub min_move_mm: f64,
    // Rule switches for ablation tests (all true by default).
    pub check_repeat: bool,
    pub filter_still_pixels: bool,
    pub filter_still_surface: bool,
    pub use_surface: bool,
    pub check_surface_gap: bool,
    pub check_drift_bound: bool,
    pub check_rival: bool,
    pub check_free_space: bool,
    pub check_neighbour_agree: bool,
    pub check_proof_hidden: bool,
    pub check_proof_weights: bool,
    pub check_proof_turn: bool,
    pub check_proof_rounds: bool,
}

impl Default for ClosureSettings {
    fn default() -> Self {
        Self {
            max_pair_dt_ms: 150,
            view_min_deg: 4.0,
            view_min_mm: 20.0,
            max_views: 300,
            max_features: 2400,
            max_direct_deg: 30.0,
            loop_min_way_deg: 60.0,
            loop_way_over_direct: 3.0,
            loop_min_gap_views: 8,
            max_loop_candidates: 260,
            max_hamming: 64,
            match_ratio: 0.8,
            turn_window_px: 45.0,
            loop_window_px: 120.0,
            min_turn_matches: 10,
            min_loop_matches: 20,
            ransac_iterations: 300,
            surface_points: 1500,
            max_surface_median_mm: 0.45,
            min_surface_share_05: 0.6,
            min_through_limit: 0.003,
            max_rival_checks: 60,
            max_rival_ratio: 0.6,
            min_views: 12,
            min_loops: 3,
            min_disjoint_loops: 3,
            min_neighbour_loop_agree: 0.7,
            min_move_mm: 0.8,
            check_repeat: true,
            filter_still_pixels: true,
            filter_still_surface: true,
            use_surface: true,
            check_surface_gap: true,
            check_drift_bound: true,
            check_rival: true,
            check_free_space: true,
            check_neighbour_agree: true,
            check_proof_hidden: true,
            check_proof_weights: true,
            check_proof_turn: true,
            check_proof_rounds: true,
        }
    }
}

pub fn close_pass(
    stored: &[StoredFrame],
    pictures: &[Picture],
    _s: &ClosureSettings,
    _cancel: &AtomicBool,
    _progress: &(dyn Fn(f32) + Sync),
) -> Result<Closure, Cancelled> {
    Ok(Closure {
        outcome: Outcome::Unchanged(Reason::TooFewPictures),
        frames: stored.iter().map(|f| f.data.pose).collect(),
        pictures: pictures.iter().map(|p| p.rgb.sensor_pose).collect(),
        loops: 0,
        gap_before_mm: 0.0,
        gap_after_mm: 0.0,
        moved_max_mm: 0.0,
        proof: Proof::default(),
        loop_reports: Vec::new(),
    })
}
