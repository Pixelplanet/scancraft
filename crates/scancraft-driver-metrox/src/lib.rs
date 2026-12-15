//! Revopoint MetroX driver for ScanCraft.
//!
//! The MetroX streams on-device depth over standard UVC (Y16, UVC format 2, frame indices 1-6 =
//! the six "modes" in [`frame::STREAM_MODES`]) on a SuperSpeed isochronous endpoint, and keeps its
//! calibration on board, readable through a read-only UVC extension-unit file channel. This crate:
//!
//! - [`MetroxDriver`] / [`MetroxDevice`]: the `scancraft_driver` traits;
//! - [`link::MetroxLink`]: the transport seam (control + media), implemented by
//!   [`usb::UsbLink`] (Linux, libusb), [`replay::ReplayLink`] (recorded captures) and
//!   [`sim::SimLink`] (a synthetic scanner for tests);
//! - [`frame`], [`uvc`], [`camparam`]: the pure decoding pieces.
//!
//! MetroX protocol work contributed by Sirgio Labs from Sirgio Datum
//! (github.com/King1704G/sirgio-datum). See `README.md` and `docs/protocol/metrox.md`.

pub mod camparam;
pub mod device;
pub mod driver;
pub mod frame;
pub mod link;
pub mod replay;
pub mod sim;
#[cfg(target_os = "linux")]
pub mod usb;
pub mod uvc;

pub use device::MetroxDevice;
pub use driver::MetroxDriver;

/// USB vendor / product id (Rockchip VID; the POP 4 uses the same pair).
pub const VID: u16 = 0x2207;
pub const PID: u16 = 0x110C;
