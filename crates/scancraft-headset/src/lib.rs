//! Rough scans made with a VR headset and a depth camera (Steam Frame + RealSense).
//!
//! The headset app records depth, colour and its own head pose per frame ([`sfscan`]). Its
//! tracking already says where the camera was, so no registration is needed to get a first
//! surface: [`fuse_recording`] averages the depth images in a voxel volume ([`volume`]) and
//! returns the surface as oriented, coloured points in ScanCraft's units and axes (mm, Z up).
//!
//! The result is a *rough* scan: a few millimetres of noise and as much drift as the headset's
//! tracking has. It is meant to be the map that detail scans are placed on.

pub mod sfscan;
pub mod volume;

use std::path::Path;

use scancraft_core::PointCloud;

pub use sfscan::{Recording, RecordingError};
pub use volume::Volume;

/// Extension of the headset app's recordings, lower case.
pub const RECORDING_EXTENSION: &str = "sfscan";

/// Header comment of the surface meshes (PLY) the headset app writes.
pub const PLY_COMMENT: &str = "comment steamframe-scanner";

/// Settings of [`fuse_recording`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FuseConfig {
    /// Voxel size to start with, and so about the spacing of the points. Doubled when the scene
    /// does not fit into `max_blocks`.
    pub voxel_mm: f32,
    /// Depth range used. Stereo noise grows with the square of the distance (about 4 mm at 1 m
    /// and 25 mm at 2.5 m for a D435), so far measurements only blur the surface.
    pub min_depth_mm: f32,
    pub max_depth_mm: f32,
    /// Depth images that must have seen a place before it counts as surface.
    pub min_observations: u32,
    /// Memory limit: voxel blocks of 8 x 8 x 8, about 12 KB each.
    pub max_blocks: usize,
}

impl Default for FuseConfig {
    fn default() -> Self {
        Self { voxel_mm: 4.0, min_depth_mm: 150.0, max_depth_mm: 2500.0, min_observations: 3, max_blocks: 60_000 }
    }
}

/// The surface of a recording.
#[derive(Debug, Clone)]
pub struct FusedRecording {
    /// mm, Z up, normals towards the camera side; `confidence` is the number of depth images.
    pub surface: PointCloud,
    pub frames: usize,
    /// Frames left out because the headset had no usable pose for them.
    pub skipped: usize,
    pub voxel_mm: f32,
    /// The file ends in the middle of a frame (a flat battery, a full disk).
    pub cut_off: bool,
}

/// Reads the recording at `path` and fuses it into one surface.
pub fn fuse_recording(path: &Path, config: &FuseConfig) -> Result<FusedRecording, RecordingError> {
    let mut voxel_mm = config.voxel_mm.max(0.5);
    loop {
        if let Some(fused) = fuse_at(path, config, voxel_mm)? {
            return Ok(fused);
        }
        voxel_mm *= 2.0;
    }
}

/// One attempt at a voxel size; `None` when the scene needs more than `config.max_blocks`.
fn fuse_at(path: &Path, config: &FuseConfig, voxel_mm: f32) -> Result<Option<FusedRecording>, RecordingError> {
    let mut recording = Recording::open(path)?;
    let mut volume = Volume::new(voxel_mm);
    let (mut frames, mut skipped) = (0, 0);
    while let Some(frame) = recording.next_frame()? {
        frames += 1;
        let Some(camera) = frame.camera else {
            skipped += 1;
            continue;
        };
        volume.integrate(&recording.camera, &camera, &frame.depth, &frame.color, config.min_depth_mm, config.max_depth_mm);
        if volume.blocks() > config.max_blocks.max(1) {
            return Ok(None);
        }
    }
    if frames == 0 {
        return Err(RecordingError::Empty);
    }
    let surface = PointCloud::from_points(volume.surface(config.min_observations));
    Ok(Some(FusedRecording { surface, frames, skipped, voxel_mm, cut_off: recording.cut_off() }))
}

/// Whether `path` is a recording of the headset app, by its extension or its first bytes.
pub fn is_recording(path: &Path) -> bool {
    path.extension().is_some_and(|e| e.eq_ignore_ascii_case(RECORDING_EXTENSION)) || first_bytes(path, 8) == sfscan::MAGIC
}

/// Whether `path` is a surface mesh (PLY) written by the headset app.
pub fn is_headset_ply(path: &Path) -> bool {
    let head = first_bytes(path, 1024);
    let text = String::from_utf8_lossy(&head);
    text.starts_with("ply") && text.lines().take_while(|l| l.trim() != "end_header").any(|l| l.starts_with(PLY_COMMENT))
}

fn first_bytes(path: &Path, n: u64) -> Vec<u8> {
    use std::io::Read;
    let mut head = Vec::new();
    if let Ok(file) = std::fs::File::open(path) {
        let _ = file.take(n).read_to_end(&mut head);
    }
    head
}

#[cfg(test)]
mod tests;
