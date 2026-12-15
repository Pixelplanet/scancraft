//! The scanner's own calibration file, `camparam.yaml`, read off the device at connect time
//! (`link::CAMPARAM_PATH`). It is per device: never ship one, never commit one.
//!
//! The file is OpenCV `FileStorage` YAML (`%YAML:1.0`): scalar keys such as `deviceID: "..."`,
//! `width: "1600"`, `height: "1200"`, and matrices written as
//!
//! ```text
//! pL: !!opencv-matrix
//!    rows: 3
//!    cols: 4
//!    dt: d
//!    data: [ 2.08e+03, 0., 7.95e+02, 0., 0.,
//!        2.08e+03, 1.14e+03, 0., 0., 0., 1.,
//!        0. ]
//! ```
//!
//! (`data` may wrap over several lines). It holds the raw stereo calibration (`cameraMatrixL/R`,
//! `distCoeffL/R`, `steroRotation`, `steroTranslation` - sic) and the rectified projections
//! `pL` / `pR` and `Q`.
//!
//! **Which camera the depth map is in** (measured by Sirgio Datum on a 20 mm dot board,
//! `docs/protocol/metrox.md`): the rectified LEFT camera, i.e. pixel grid = `pL`, depth = z along
//! the rectified optical axis, no lens distortion. `cameraMatrixL` is the raw left camera; using it
//! shears the cloud by ~0.24 z, so it is never used as a fallback.

use scancraft_core::PinholeIntrinsics;

/// Calibration resolution when the file does not say (`width` / `height` keys).
pub const DEFAULT_WIDTH: u32 = 1600;
pub const DEFAULT_HEIGHT: u32 = 1200;

#[derive(Debug, Clone, PartialEq)]
pub struct CamParam {
    /// Resolution the matrices refer to (`width` / `height`, default 1600 x 1200).
    pub width: u32,
    pub height: u32,
    /// `pL`, row-major 3x4.
    pub p_left: [f64; 12],
    /// `cameraMatrixL`, row-major 3x3, when present (kept for reference only).
    pub camera_matrix_left: Option<[f64; 9]>,
    /// The first `deviceID` value (the device serial: never log or commit it).
    pub device_id: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum CamParamError {
    /// A required matrix is missing (the name says which).
    #[error("camparam.yaml has no {0} matrix")]
    Missing(&'static str),
    /// A matrix is malformed: wrong element count for rows x cols, or a value that is not a number.
    #[error("camparam.yaml matrix {name}: {why}")]
    Malformed { name: &'static str, why: String },
}

impl CamParam {
    /// Parses the file. `pL` (3x4, 12 values) is required; `cameraMatrixL` (3x3) is optional;
    /// `width`/`height` may be quoted or not; when a key appears twice the first one counts.
    pub fn parse(text: &str) -> Result<CamParam, CamParamError> {
        todo!()
    }

    /// The depth camera at a frame size: `pL`'s fx, fy, cx, cy scaled by `width / self.width`
    /// and `height / self.height` (800x600 = half of everything).
    pub fn depth_intrinsics(&self, width: u32, height: u32) -> PinholeIntrinsics {
        todo!()
    }
}
