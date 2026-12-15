//! The seam between the device logic (`device.rs`) and how the bytes reach us.
//!
//! The MetroX is one USB composite device with two UVC functions (depth/IR on interfaces 0/1,
//! colour on 2/3) and a HID interface (4). Everything this driver needs is standard UVC plus one
//! read-only extension-unit file channel, so a link has a small **control** side (file reads,
//! the depth unit, exposure / gain) and a **media** side (start a Y16 stream, take whole frames,
//! stop). It mirrors the POP 4's `ControlTransport` / `MediaTransport` split
//! (`docs/architecture/usb-transport.md`), folded into one trait because on the MetroX both sides
//! talk to the same video-control interface and a control request is only safe *between* frames:
//! the device owns the link on one thread and interleaves the two.
//!
//! Links:
//! - [`crate::usb::UsbLink`] (Linux): libusb, isochronous endpoint `0x82`.
//! - [`crate::replay::ReplayLink`]: plays a recorded capture (Sirgio Datum's `f_*.y16` + `cap.log`
//!   layout) with its recorded timing; for tests and offline work.
//! - [`crate::sim::SimLink`]: a synthetic scanner (plane + box) for the conformance test.
//! - A Windows Media Foundation link (`IMFSourceReader` on the DepthCam function +
//!   `IKsControl::KsProperty` on extension unit 4, as Revo Metro itself does) is not written
//!   yet; it would implement this same trait.
//!
//! All calls are blocking. The device runs the link on its own thread.

use crate::frame::StreamMode;
use std::io;
use std::time::Duration;

/// The calibration file every MetroX keeps on board (OpenCV stereo calibration, per device).
pub const CAMPARAM_PATH: &str = "/data/camparam/camparam.yaml";

/// Depth-sensor controls the driver sets. Both are standard UVC controls on interface 0
/// (camera terminal `EXPOSURE_TIME_ABSOLUTE`, processing unit `GAIN`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Control {
    /// IR exposure in microseconds (the sensor rounds to its line time).
    ExposureUs,
    /// Sensor gain in whole steps.
    Gain,
}

impl Control {
    pub fn label(self) -> &'static str {
        match self {
            Control::ExposureUs => "exposure (us)",
            Control::Gain => "gain",
        }
    }
}

/// What the device reports for a control (`GET_MIN` / `GET_MAX` / `GET_CUR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlRange {
    pub min: u32,
    pub max: u32,
    pub current: u32,
}

impl ControlRange {
    pub fn contains(&self, value: u32) -> bool {
        (self.min..=self.max).contains(&value)
    }

    /// The range to enforce for `control`: the device's own, unless the device reports an
    /// impossible one. MetroX firmware v2.2.02 answers GET_MAX = 0 for the exposure (GET_MIN = 1,
    /// GET_CUR = 5007, GET_RES = 100), which would refuse every value; the measured working range of
    /// that unit is used instead (1..=15000 us: 5007 is the power-on value, 15000 the dark preset
    /// Sirgio Datum sets on the same firmware). `fallback_used` tells the caller to log it.
    pub fn sanitized(self, control: Control) -> (ControlRange, bool) {
        if self.min <= self.max {
            return (self, false);
        }
        let (min, max) = match control {
            Control::ExposureUs => (1, 15_000),
            Control::Gain => (1, 15),
        };
        (ControlRange { min, max, current: self.current }, true)
    }
}

/// One complete Y16 frame as the scanner sent it (frame header included), and when it arrived.
#[derive(Debug, Clone)]
pub struct RawFrame {
    /// `StreamMode::frame_bytes()` bytes, little-endian `u16` rows; the first 16 bytes are the
    /// frame header (`frame::FrameHeader`).
    pub bytes: Vec<u8>,
    /// Host monotonic milliseconds when the frame completed. The MetroX sends no device clock
    /// (its UVC payload headers carry no PTS/SCR and the header's tag is not a counter), so this
    /// is the only time base; it is strictly increasing per link.
    pub host_time_ms: u64,
}

/// Identity of an opened link, for `DeviceInfo`.
#[derive(Debug, Clone, Default)]
pub struct LinkInfo {
    /// e.g. "USB 2207:110C bus 2 port 3", "replay <folder>", "simulator".
    pub description: String,
    /// The USB serial number (never logged or committed).
    pub serial: Option<String>,
    /// Firmware string, when the link can read one.
    pub firmware: Option<String>,
}

/// A way to reach one MetroX. See the module documentation.
pub trait MetroxLink: Send + 'static {
    fn info(&self) -> LinkInfo;

    /// Reads a file through the read-only extension-unit file channel (`CAMPARAM_PATH`). Never
    /// writes. `ErrorKind::NotFound` when the device has no such file.
    fn read_file(&mut self, path: &str) -> io::Result<Vec<u8>>;

    /// Y16 depth units per millimetre (the device answers 100: 1/100 mm).
    fn depth_units_per_mm(&mut self) -> io::Result<u32>;

    /// The range and current value the device reports for `control`.
    fn control_range(&mut self, control: Control) -> io::Result<ControlRange>;

    /// Sets `control` (the caller has checked the range) and returns the read-back value. While
    /// streaming the read-back lags one exposure cycle.
    fn set_control(&mut self, control: Control, value: u32) -> io::Result<u32>;

    /// Starts the Y16 stream in `mode`. The first frame of a real device arrives 7-9 s later.
    fn start_stream(&mut self, mode: StreamMode) -> io::Result<()>;

    /// The next complete frame, or `Ok(None)` when none completed within `timeout`.
    fn next_frame(&mut self, timeout: Duration) -> io::Result<Option<RawFrame>>;

    /// Stops the stream (idempotent). Frames not yet taken are discarded.
    fn stop_stream(&mut self) -> io::Result<()>;
}
