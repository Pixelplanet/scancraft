//! Fuses depth frames with known poses into a sparse directional TSDF (truncated signed distance
//! field) and meshes it. This is the CPU reference; the rules are written down in
//! `docs/architecture/tsdf-fusion.md`, and any other backend has to follow them.
//!
//! The volume keeps up to six distance fields per place, one for each world direction the surface
//! can face, so the two faces of a thin wall do not cancel each other. Voxels hold integer sums,
//! which makes fusing independent of the frame order and exactly reversible, as long as the slots
//! are laid out before the first frame:
//!
//! 1. [`prepare_frame`] turns a depth image and the points that were really fused into texels.
//! 2. [`plan_slots`] (or [`SlotCounter`]) finds the slots, picks the voxel size that fits the
//!    memory budget and reports the expected peak.
//! 3. [`CpuVolume::integrate`] adds frames, [`CpuVolume::unfuse`] takes one out again.
//! 4. [`mesh`] resolves the directions into one field, layer by layer, and extracts the surface.
//!
//! Lengths are millimetres. Sensor axes are +X right, +Y depth, +Z up, as in
//! [`scancraft_core::DepthMap`].

mod blocks;
mod config;
mod cpu;
mod frame;
mod memory;
mod resolve;

pub use blocks::{plan_slots, touched_slots, SlotCounter, SlotKey, SlotPlan, BRICK, BRICK_LIMIT, SLOT_VOXELS};
pub use config::{tau_mm, TsdfConfig, TsdfError, LADDER_MM, MAX_VOXEL_MM, MIN_VOXEL_MM};
pub use cpu::{CpuVolume, Voxel, MAX_FRAMES, SD_UNIT};
pub use frame::{decode_normal, encode_normal, prepare_frame, FrameParams, FrameTexels, PrepStats, MIN_COS};
pub use memory::{total_ram_bytes, PeakEstimate};
pub use resolve::{mesh, resolve_layer, ResolvedBrick, TsdfReport, FEW_VOTES, MAX_FEW_VOTES_SHARE};
