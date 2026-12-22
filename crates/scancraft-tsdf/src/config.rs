use crate::memory::total_ram_bytes;
use serde::{Deserialize, Serialize};

const MIB: u64 = 1 << 20;

/// Voxel sizes the planner may fall back to when the volume does not fit the budget.
pub const LADDER_MM: [f32; 3] = [0.4, 0.5, 0.7];

/// Voxel sizes that make sense for a scanned part.
pub const MIN_VOXEL_MM: f32 = 0.1;
pub const MAX_VOXEL_MM: f32 = 5.0;

/// Truncation distance for voxel size `voxel_mm`: wide enough that every cell crossed by the
/// surface has all its corners inside the band, plus 0.5 mm for noise and pose error.
pub fn tau_mm(voxel_mm: f32) -> f32 {
    1.75 * voxel_mm + 0.5
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TsdfConfig {
    pub voxel_mm: f32,
    /// Votes a direction needs before it counts.
    pub min_obs: u16,
    /// Share of the best direction's votes a direction needs before it counts.
    pub min_share: f32,
    /// Limit for the expected peak memory (slots, resolved layers, frames in RAM, mesh).
    pub budget_bytes: u64,
}

impl TsdfConfig {
    /// Full quality after the scan: 0.4 mm voxels, at most a quarter of the RAM and 2 GiB.
    pub fn offline() -> Self {
        let budget_bytes = total_ram_bytes().map_or(1024 * MIB, |ram| (ram / 4).min(2048 * MIB));
        Self { voxel_mm: LADDER_MM[0], min_obs: 2, min_share: 0.25, budget_bytes }
    }

    /// Coarse surface for a live preview: 1 mm voxels in 256 MiB.
    pub fn preview() -> Self {
        Self { voxel_mm: 1.0, min_obs: 2, min_share: 0.25, budget_bytes: 256 * MIB }
    }

    pub fn tau_mm(&self) -> f32 {
        tau_mm(self.voxel_mm)
    }

    pub(crate) fn check_voxel(voxel_mm: f32) -> Result<(), TsdfError> {
        if (MIN_VOXEL_MM..=MAX_VOXEL_MM).contains(&voxel_mm) { Ok(()) } else { Err(TsdfError::BadVoxelSize { voxel_mm }) }
    }

    /// The wanted voxel size, then every coarser step of [`LADDER_MM`].
    pub fn ladder(&self) -> impl Iterator<Item = f32> {
        let first = self.voxel_mm;
        std::iter::once(first).chain(LADDER_MM.into_iter().filter(move |&h| h > first))
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TsdfError {
    /// The depth map has no camera model.
    NoIntrinsics,
    /// Even the coarsest allowed voxel size needs more than the budget (values of that size).
    OverBudget { slots: usize, bytes: u64, budget: u64 },
    /// The vote counters are full.
    TooManyFrames,
    /// The pose scales, or is not a finite rigid transform.
    ScaledPose,
    /// The voxel size is not a number between [`MIN_VOXEL_MM`] and [`MAX_VOXEL_MM`].
    BadVoxelSize { voxel_mm: f32 },
    /// Too much of the surface was seen by too few frames.
    TooFewViews { share: f32 },
}

impl std::fmt::Display for TsdfError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Self::NoIntrinsics => write!(f, "the depth image has no camera calibration"),
            Self::OverBudget { slots, bytes, budget } => write!(
                f,
                "the volume needs {} MB ({slots} blocks), more than the {} MB allowed",
                bytes.div_ceil(MIB),
                budget / MIB
            ),
            Self::TooManyFrames => write!(f, "a volume takes at most {} frames", crate::MAX_FRAMES),
            Self::ScaledPose => write!(f, "the frame's pose is scaled or not a rigid transform"),
            Self::BadVoxelSize { voxel_mm } => write!(f, "a voxel size of {voxel_mm} mm is outside {MIN_VOXEL_MM} to {MAX_VOXEL_MM} mm"),
            Self::TooFewViews { share } => write!(f, "{:.0} % of the surface was seen by too few frames", share * 100.0),
        }
    }
}

impl std::error::Error for TsdfError {}
