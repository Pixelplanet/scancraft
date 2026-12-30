//! One module per scan mode (light source). Each says which stream it needs, how to set the
//! device up for it, and how to turn decoded frames into `SensorFrame`s. `device.rs` does the
//! generic part (format switch, HTTP streaming, decoding thread, recording).
//!
//! Adding a mode: implement [`ModeStream`] in a new module, give it a `Kind` and build it in
//! [`for_config`].

pub mod ff_exposure;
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
    /// Cross Lines with Color or Feature tracking: the combined lines + dots stream (as in
    /// Revo Scan for Color); the pose comes from the dots, which need dense depth the lines
    /// alone do not give. Feature tracks on the geometry of the dots alone (no colour camera).
    LinesWithDots,
    Laser,
    Vcsel,
    Hybrid,
}

fn kind(light: LightSource, tracking: TrackingMode) -> Option<Kind> {
    Some(match (light, tracking) {
        (LightSource::FullFieldHd, TrackingMode::Marker | TrackingMode::GlobalMarker) => Kind::Marker,
        (LightSource::FullFieldHd, _) => Kind::FullField,
        (LightSource::CrossLines, TrackingMode::Color | TrackingMode::Feature) => Kind::LinesWithDots,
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
        Some(Kind::Hybrid) => Ok(Box::new(Hybrid::new(object, calibration.clone())?.with_lamp(config.tracking == TrackingMode::Color || config.color_texture))),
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


/// A control link for setup tests: every DSP message is logged (its `<args>`) and succeeds;
/// `usb` makes it report `safe_during_stream() == false`, as the USB link does.
#[cfg(test)]
pub(crate) mod test_link {
    use crate::control::{Control, ControlTransport};
    use async_trait::async_trait;
    use scancraft_driver::DriverError;
    use std::sync::{Arc, Mutex};

    struct LogLink {
        sent: Arc<Mutex<Vec<String>>>,
        usb: bool,
    }

    #[async_trait]
    impl ControlTransport for LogLink {
        async fn cgi_once(&self, query: &str) -> Result<Option<String>, DriverError> {
            self.sent.lock().unwrap().push(format!("cgi {query}"));
            Ok(Some(r#"{"result":0,"return":0}"#.to_string()))
        }
        async fn download(&self, path: &str) -> Result<Vec<u8>, DriverError> {
            Err(DriverError::Protocol(format!("{path}: not in the test")))
        }
        fn safe_during_stream(&self) -> bool {
            !self.usb
        }
        async fn preisp_direct(&self, args: &str) -> Option<Result<(), DriverError>> {
            self.sent.lock().unwrap().push(args.to_string());
            Some(Ok(()))
        }
    }

    /// A [`Control`] whose DSP messages land in the returned list.
    pub fn logged(usb: bool) -> (Control, Arc<Mutex<Vec<String>>>) {
        let sent = Arc::new(Mutex::new(Vec::new()));
        (Control::with_transport(LogLink { sent: sent.clone(), usb }, "test"), sent)
    }

    /// A calibration good enough to build every mode (the shapes of the POP 4's, no distortion).
    pub fn calibration() -> Arc<crate::calibration::DeviceCalibration> {
        use crate::calibration::{RawStereo, StereoCalibration};
        let k = [1485.0, 0.0, 640.0, 0.0, 1485.0, 485.0, 0.0, 0.0, 1.0];
        let red = StereoCalibration {
            width: 1280,
            height: 1024,
            p_left: [1485.0, 0.0, 640.0, 0.0, 0.0, 1485.0, 485.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            p_right: [1485.0, 0.0, 640.0, -1485.0 * 118.6, 0.0, 1485.0, 485.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            raw: Some(RawStereo {
                k_left: k,
                dist_left: [0.0; 5],
                k_right: k,
                dist_right: [0.0; 5],
                rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                translation: [-118.6, 0.0, 0.0],
            }),
        };
        // A blue (laser) set: the same cameras, identity rectification (laser modes need one).
        let cam = scancraft_core::RawCamera { fx: 1485.0, fy: 1485.0, cx: 640.0, cy: 485.0, distortion: [0.0; 5], raw_to_rectified: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0] };
        let blue = crate::calibration::BlueCalibration {
            stereo: red.clone(),
            rectification: scancraft_core::StereoRectification { left: cam.clone(), right: cam, right_cx: red.p_right[2] },
            metro_extra: Vec::new(),
        };
        Arc::new(crate::calibration::DeviceCalibration::new(red).with_blue(blue))
    }
}
