//! One module per scan mode (light source). Each says which stream it needs, how to set the
//! device up for it, and how to turn decoded frames into `SensorFrame`s. `device.rs` does the
//! generic part (format switch, HTTP streaming, decoding thread, recording).
//!
//! Adding a mode: implement [`ModeStream`] in a new module, give it a `Kind` and build it in
//! [`for_config`].

pub mod full_field;
pub mod hybrid;
pub mod laser;
pub mod lines_dots;
pub mod marker;
pub mod vcsel;

pub use full_field::FullField;
pub use hybrid::Hybrid;
pub use laser::LaserLines;
pub use lines_dots::LinesWithDots;
pub use marker::MarkerStream;
pub use vcsel::Vcsel;

use crate::calibration::DeviceCalibration;
use crate::control::Control;
use crate::media::{DecodedFrame, FrameLayout};
use async_trait::async_trait;
use scancraft_core::SensorFrame;
use scancraft_driver::{DriverError, LightSource, ScanConfig, TrackingMode};
use std::sync::Arc;

/// The stream a mode reads.
#[derive(Debug, Clone, PartialEq)]
pub struct StreamSpec {
    /// `set_depth_output_fmt`.
    pub output_fmt: u32,
    /// `set_display_type` (bytes per pixel / plane set).
    pub display_type: u32,
    pub width: u32,
    pub height: u32,
    /// Query of `/cgi-bin/zx_media.cgi`, e.g. `camera_id=21`.
    pub media_query: String,
    pub layout: FrameLayout,
}

#[async_trait]
pub trait ModeStream: Send + Sync {
    fn spec(&self) -> StreamSpec;

    /// The mode's DSP messages (projector, exposure, depth window, LEDs), in Revo Scan's order.
    /// Sent once the stream has delivered its first frame: the format switch before it reloads
    /// the DSP, which forgets everything written earlier.
    async fn configure(&self, ctl: &Control) -> Result<(), DriverError>;

    /// What [`Self::configure`] sets up, for the user's status line ("Setting up the lasers").
    fn setup_label(&self) -> &'static str {
        "the projector"
    }

    /// The laser exposure of a laser-line stream (shared with the device, which sends the user's
    /// value during a stream where the link takes it); `None` for modes without lasers.
    fn laser_exposure(&self) -> Option<laser::LaserExposure> {
        None
    }

    /// Turns a decoded frame into a `SensorFrame` (attaching intrinsics, stereo rig, ...).
    /// `None` drops the frame (e.g. warm-up frames without data). Runs on the decode thread.
    fn to_sensor_frame(&mut self, decoded: DecodedFrame, frame_index: u64) -> Option<SensorFrame>;
}

/// Which [`ModeStream`] a light source and tracking mode run on. [`for_config`] builds it and
/// [`layout_for`] reads its layout from it, so the two cannot disagree.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    FullField,
    /// Full-field HD with Marker / Global Marker tracking.
    Marker,
    /// Cross Lines with Color tracking: the combined lines + dots stream (as in Revo Scan);
    /// colour features need dense depth, which the lines alone do not give.
    LinesWithDots,
    Laser,
    Vcsel,
    Hybrid,
}

fn kind(light: LightSource, tracking: TrackingMode) -> Option<Kind> {
    Some(match (light, tracking) {
        (LightSource::FullFieldHd, TrackingMode::Marker | TrackingMode::GlobalMarker) => Kind::Marker,
        (LightSource::FullFieldHd, _) => Kind::FullField,
        (LightSource::CrossLines, TrackingMode::Color) => Kind::LinesWithDots,
        (LightSource::CrossLines | LightSource::SingleLine, _) => Kind::Laser,
        (LightSource::VcselRapid, _) => Kind::Vcsel,
        (LightSource::HybridHd, _) => Kind::Hybrid,
        _ => return None,
    })
}

/// The stream layout [`for_config`] opens for `light` with `tracking`, without building the mode
/// (no calibration needed); `None` for light sources with no stream. The USB link decides from it
/// which streams it opens (`modes::usb_refusal`).
pub fn layout_for(light: LightSource, tracking: TrackingMode) -> Option<FrameLayout> {
    stream_shape_for(light, tracking).map(|(layout, _, _)| layout)
}

/// [`layout_for`] with the plane size of the mode's [`StreamSpec`] (`width`, `height`).
pub fn stream_shape_for(light: LightSource, tracking: TrackingMode) -> Option<(FrameLayout, u32, u32)> {
    Some(match kind(light, tracking)? {
        Kind::FullField => (FullField::LAYOUT, full_field::WIDTH, full_field::HEIGHT),
        Kind::Marker => (MarkerStream::LAYOUT, marker::WIDTH, marker::HEIGHT),
        Kind::LinesWithDots => (LinesWithDots::LAYOUT, lines_dots::WIDTH, lines_dots::HEIGHT),
        Kind::Laser => (LaserLines::LAYOUT, laser::WIDTH, laser::HEIGHT),
        Kind::Vcsel => (Vcsel::LAYOUT, vcsel::WIDTH, vcsel::HEIGHT),
        Kind::Hybrid => (Hybrid::LAYOUT, hybrid::WIDTH, hybrid::HEIGHT),
    })
}

/// The stream for a scan configuration. Light sources without an implementation report
/// `NotImplemented` in `modes::pop4_modes()` and are refused before getting here.
pub fn for_config(config: &ScanConfig, calibration: &Arc<DeviceCalibration>) -> Result<Box<dyn ModeStream>, DriverError> {
    let object = config.object;
    match kind(config.light, config.tracking) {
        Some(Kind::Marker) => Ok(Box::new(camera(MarkerStream::new(object, calibration.clone())?, config, MarkerStream::with_camera))),
        Some(Kind::FullField) => Ok(Box::new(camera(FullField::new(object, calibration.clone())?, config, FullField::with_camera))),
        Some(Kind::LinesWithDots) => Ok(Box::new(LinesWithDots::new(object, calibration.clone(), config.laser_exposure_us)?)),
        Some(Kind::Laser) => Ok(Box::new(LaserLines::new(config.light, object, calibration, config.laser_exposure_us)?)),
        Some(Kind::Vcsel) => Ok(Box::new(Vcsel::new(object, calibration.clone())?)),
        Some(Kind::Hybrid) => Ok(Box::new(Hybrid::new(object, calibration.clone())?)),
        None => Err(DriverError::InvalidParameter(format!("{} is not implemented for the POP 4 yet", config.light.label()))),
    }
}

/// Applies the user's exposure / gain when they changed it from the preset (`camera_override`).
fn camera<S>(stream: S, config: &ScanConfig, with_camera: fn(S, u32, u8) -> S) -> S {
    if config.camera_override {
        with_camera(stream, config.depth_exposure_us, config.depth_gain)
    } else {
        stream
    }
}

