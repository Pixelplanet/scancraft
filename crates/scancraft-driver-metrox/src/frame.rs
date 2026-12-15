//! The MetroX's Y16 stream modes, the 16-byte frame header and decoding a frame into a
//! [`DepthMap`] (+ IR images in the stacked modes). Pure functions; no USB.
//!
//! Protocol facts (`docs/protocol/metrox.md`):
//! - UVC format 2 is Y16; its frame index is the "mode": 1 = 800x600, 2 = 800x1200, 3 = 800x1800,
//!   4 = 1600x1200, 5 = 1600x2400, 6 = 1600x3600.
//! - Mode 1 is a dense depth map (800x600); mode 4 is full-resolution depth with only the measured
//!   projector stripes (~31 % of pixels). Modes 2/3/5/6 put 8-bit IR images under a striped depth
//!   image: `[depth u16 H*W | left u8 H*W, right u8 H*W | (modes 3, 6) left u8 H*W, right u8 H*W]`
//!   where H x W is the depth size (600x800 or 1200x1600).
//! - Depth is little-endian `u16`, `0` = no measurement, 1/100 mm per unit (the device reports
//!   the unit; see `MetroxLink::depth_units_per_mm`).
//! - Every frame starts with a 16-byte header that overwrites the first 8 depth pixels: magic
//!   `"abcd"`, `u32` tag @4, `u8` key code @8, `u8` key level @9 (1 = pressed), `u32` key time in
//!   ms @12, all little endian. Key codes are Linux input codes (Play 114, + 115, M 158, - 139).

use scancraft_core::{DepthMap, IrImages, PinholeIntrinsics, RgbImage};

/// One Y16 stream layout (a UVC frame index of format 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct StreamMode {
    /// UVC `bFrameIndex` (1..=6).
    pub index: u8,
    /// Y16 frame size as negotiated over UVC.
    pub width: u32,
    pub height: u32,
    /// Size of the depth image at the top of the frame.
    pub depth_width: u32,
    pub depth_height: u32,
    /// 8-bit left/right IR image pairs stacked under the depth image (0, 1 or 2).
    pub ir_pairs: u8,
    /// True for mode 1 (interpolated dense depth); the others carry measured stripes only.
    pub dense: bool,
}

/// The six Y16 modes, in index order.
pub const STREAM_MODES: [StreamMode; 6] = [
    StreamMode { index: 1, width: 800, height: 600, depth_width: 800, depth_height: 600, ir_pairs: 0, dense: true },
    StreamMode { index: 2, width: 800, height: 1200, depth_width: 800, depth_height: 600, ir_pairs: 1, dense: false },
    StreamMode { index: 3, width: 800, height: 1800, depth_width: 800, depth_height: 600, ir_pairs: 2, dense: false },
    StreamMode { index: 4, width: 1600, height: 1200, depth_width: 1600, depth_height: 1200, ir_pairs: 0, dense: false },
    StreamMode { index: 5, width: 1600, height: 2400, depth_width: 1600, depth_height: 1200, ir_pairs: 1, dense: false },
    StreamMode { index: 6, width: 1600, height: 3600, depth_width: 1600, depth_height: 1200, ir_pairs: 2, dense: false },
];

impl StreamMode {
    /// The mode with UVC frame index `index` (1..=6).
    pub fn from_index(index: u8) -> Option<StreamMode> {
        todo!("look up STREAM_MODES by index")
    }

    /// The mode whose Y16 frame is `width` x `height`.
    pub fn from_frame_size(width: u32, height: u32) -> Option<StreamMode> {
        todo!("look up STREAM_MODES by frame size")
    }

    /// Bytes of one frame (`width * height * 2`).
    pub fn frame_bytes(&self) -> usize {
        todo!()
    }
}

/// Length of the frame header.
pub const HEADER_LEN: usize = 16;
/// First four bytes of every frame.
pub const HEADER_MAGIC: &[u8; 4] = b"abcd";

/// The MetroX's four buttons, from the header's key code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Button {
    /// Top button (key code 114).
    Play,
    /// Right button (115).
    Plus,
    /// Bottom button (158).
    M,
    /// Left button (139).
    Minus,
    /// Any other non-zero code.
    Other(u8),
}

impl Button {
    pub fn from_code(code: u8) -> Button {
        todo!()
    }
}

/// The 16-byte header at the start of every frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameHeader {
    pub tag: u32,
    pub key_code: u8,
    pub key_pressed: bool,
    pub key_time_ms: u32,
}

impl FrameHeader {
    /// Parses the header; `None` when `bytes` is shorter than 16 or does not start with `"abcd"`.
    pub fn parse(bytes: &[u8]) -> Option<FrameHeader> {
        todo!()
    }

    /// The button of the last key event, `None` when the key code is 0.
    pub fn button(&self) -> Option<Button> {
        todo!()
    }
}

/// A decoded frame.
#[derive(Debug, Clone)]
pub struct DecodedFrame {
    pub header: Option<FrameHeader>,
    /// `mode.depth_width x mode.depth_height`, header pixels zeroed, `scale_mm` and intrinsics as
    /// given to [`decode_frame`].
    pub depth: DepthMap,
    /// The first IR pair of a stacked mode (`channels: 1`, depth size each, `rectified: false`,
    /// no rig); `None` in modes 1 and 4.
    pub ir: Option<IrImages>,
}

#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum FrameError {
    #[error("frame has {got} bytes, mode {mode} needs {expected}")]
    WrongSize { mode: u8, expected: usize, got: usize },
}

/// Decodes one raw frame of `mode`. `bytes.len()` must equal `mode.frame_bytes()`.
///
/// When the frame starts with the header magic, the first 8 depth pixels (the header bytes) are
/// set to 0: otherwise "ab" reads as 251.85 mm, inside the working range.
pub fn decode_frame(
    mode: StreamMode,
    bytes: &[u8],
    scale_mm: f32,
    intrinsics: Option<PinholeIntrinsics>,
) -> Result<DecodedFrame, FrameError> {
    todo!()
}

/// Median of the measured (non-zero) depth pixels in millimetres; `None` when there are none.
pub fn median_depth_mm(depth: &DepthMap) -> Option<f32> {
    todo!()
}

/// A grayscale picture of a depth map for aiming (the preview has no IR image in mode 1):
/// `channels: 1`, same size, 0 where there is no measurement or the depth is outside
/// `near_mm..=far_mm`, otherwise 255 at `near_mm` falling linearly to 32 at `far_mm`.
pub fn depth_to_gray(depth: &DepthMap, near_mm: f32, far_mm: f32) -> RgbImage {
    todo!()
}
