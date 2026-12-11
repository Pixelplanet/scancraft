//! Cross Lines with the dot projector (firmware v5.3.99; what Revo Scan runs for Cross Lines with
//! Color tracking): every frame carries both cameras lit by the blue cross lines *and* by the IR
//! dot pattern (fmt 7 / display type 4, 1280x1024, `camera_id=33&type_id=22`). The lines give the
//! surface, the dots dense depth for tracking. See `docs/protocol/laser.md`.

use super::laser::{laser_preset, LaserPreset, LinePattern};
use super::{ModeStream, StreamSpec};
use crate::calibration::DeviceCalibration;
use crate::control::Control;
use crate::media::{DecodedFrame, FrameLayout};
use async_trait::async_trait;
use scancraft_core::{IrImages, SensorFrame, StereoRig};
use scancraft_driver::{DriverError, ObjectType};
use std::sync::Arc;

pub const WIDTH: u32 = 1280;
pub const HEIGHT: u32 = 1024;

/// Frame time (`0x910`, µs) over Wi-Fi: Revo Scan's value for this mode (sdk.log 2026-11-07).
pub const FRAME_US_WIFI: u32 = 10_000;

/// Frame time (`0x910`, µs) over USB. Both values were measured over USB
/// (`docs/protocol/captures/2026-12-04-usb-modes.md` §6-§7): 33000 gives a 70 ms device frame
/// time at ~75 MB/s and ran healthy in every run (200 frames, colour 202/202; replay after the
/// tracking fixes 233 of 302 tracked); 10000 gives 50 ms at ~105 MB/s and ran healthy too (live
/// 297 of 300 tracked after the fixes), but it is also the setting of the one unexplained
/// Cross + Color wedge (no first frame, extension unit dead until a power cycle, 38 min after a
/// healthy run at the same value). The wedge is not shown to come from the rate (the pattern
/// since then is "a laser start right after another laser run"), so this is the cautious choice
/// until it is understood: the lower data rate costs little live, where the pipeline takes only
/// the newest frame and processes far fewer than the 20 fps of 10000 anyway.
pub const FRAME_US_USB: u32 = 33_000;

/// The frame time to send: [`FRAME_US_USB`] on a link where control queries are not safe during
/// a stream (USB, `Control::safe_during_stream`), else [`FRAME_US_WIFI`]; the test switch
/// `SCANCRAFT_LASER_FRAME_US` overrides both.
fn frame_us(safe_during_stream: bool) -> u32 {
    super::laser::env_u32("SCANCRAFT_LASER_FRAME_US").unwrap_or(if safe_during_stream { FRAME_US_WIFI } else { FRAME_US_USB })
}

pub struct LinesWithDots {
    preset: LaserPreset,
    /// Blue (laser) calibration: raw camera models for the line planes.
    line_rig: Arc<StereoRig>,
    calibration: Arc<DeviceCalibration>,
    /// Red (dots) -> blue (lines) frame, see [`DeviceCalibration::red_to_blue`].
    red_to_blue: Option<scancraft_core::Transform>,
    /// The laser exposure sent as `0xb08` (the preset's or the user's; no automatic one here).
    exposure: super::laser::LaserExposure,
}

impl LinesWithDots {
    /// The stream layout of this mode (what [`super::layout_for`] reports for it).
    pub const LAYOUT: FrameLayout = FrameLayout::DotsAndLines;

    /// `user_exposure_us`: the user's laser exposure (`ScanConfig::laser_exposure_us`).
    pub fn new(object: ObjectType, calibration: Arc<DeviceCalibration>, user_exposure_us: Option<u32>) -> Result<Self, DriverError> {
        let preset = laser_preset(LinePattern::Cross, object)
            .ok_or_else(|| DriverError::InvalidParameter(format!("{} is not available with Cross Lines", object.label())))?;
        let line_rig = calibration
            .blue_rig()
            .ok_or_else(|| DriverError::Protocol("the scanner's blue (laser) calibration could not be loaded".into()))?;
        if calibration.red_rectify_maps(WIDTH / 2, HEIGHT / 2).is_none() {
            return Err(DriverError::Protocol("the scanner's calibration has no raw camera models (needed to rectify the dot images)".into()));
        }
        let red_to_blue = calibration.red_to_blue();
        if red_to_blue.is_none() {
            log::warn!("Cross Lines + Color: no red-to-blue camera transform (raw camera models missing); the lines take the dot pose as is");
        }
        let exposure = super::laser::LaserExposure::for_lines(preset.laser_exposure_us, user_exposure_us);
        Ok(Self { preset, line_rig, calibration, red_to_blue, exposure })
    }
}

#[async_trait]
impl ModeStream for LinesWithDots {
    fn spec(&self) -> StreamSpec {
        StreamSpec {
            output_fmt: 7,
            display_type: 4,
            width: WIDTH,
            height: HEIGHT,
            media_query: "camera_id=33&type_id=22".into(),
            layout: Self::LAYOUT,
        }
    }

    /// Revo Scan 6 on firmware v5.3.99, Cross Lines + Color (sdk.log 2026-11-07 15:20:03..06).
    /// The DSP sets projector type 14 (`ZX_MULTI_CROSS_LINE_ADD_SPECKLE`) itself for this format;
    /// Revo sends it again. `0xb1b` = dot-projector level, `0x48d 255 1` = line level,
    /// `0xb08` = laser exposure, `0xb1c` = minimum trigger interval.
    fn setup_label(&self) -> &'static str {
        "the lasers and the dot projector"
    }

    async fn configure(&self, ctl: &Control) -> Result<(), DriverError> {
        let p = &self.preset;
        ctl.preisp("0x707 200 600").await?;
        ctl.preisp("0x3001 14").await?;
        ctl.preisp("0x488 0").await?;
        ctl.preisp(&format!("0x903 {:#x}", p.gain as u32 * 0x10)).await?;
        ctl.preisp("0xb11 6000").await?;
        ctl.preisp("0xb01 0").await?;
        let us = frame_us(ctl.safe_during_stream());
        log::info!(
            "laser frame time 0x910 {us} µs ({})",
            super::laser::frame_us_source(super::laser::env_u32("SCANCRAFT_LASER_FRAME_US").is_some(), ctl.safe_during_stream())
        );
        ctl.preisp(&format!("0x910 {us}")).await?;
        ctl.preisp("0x911 300").await?;
        ctl.preisp("0xb1b 170").await?;
        ctl.preisp("0x48d 255 1").await?;
        ctl.preisp(&format!("0xb08 {}", self.exposure.us())).await?;
        ctl.preisp("0xb1c 50000").await?;
        ctl.preisp("0xb04 1").await
    }

    /// None: a `DeviceParam::LaserExposure` during this stream is kept for the next start, never
    /// sent into it (a runtime `0xb08` in the lines + dots stream was never seen from Revo [I];
    /// confirmed only for the plain laser stream, laser.md §3 [C]).
    fn laser_exposure(&self) -> Option<super::laser::LaserExposure> {
        None
    }

    fn to_sensor_frame(&mut self, decoded: DecodedFrame, frame_index: u64) -> Option<SensorFrame> {
        let mut dots = decoded.extra_planes.into_iter();
        let (dots_left, dots_right) = (dots.next()?, dots.next()?);
        let maps = self.calibration.red_rectify_maps(WIDTH / 2, HEIGHT / 2)?;
        let mut frame = SensorFrame::new(frame_index, decoded.device_counter as u64);
        frame.ir = Some(IrImages { left: decoded.ir_left, right: Some(decoded.ir_right), rectified: false, rig: Some(self.line_rig.clone()) });
        frame.dots = Some(IrImages {
            left: maps.rectify(&dots_left, true),
            right: Some(maps.rectify(&dots_right, false)),
            rectified: true,
            rig: Some(self.calibration.red_rig(WIDTH / 2, HEIGHT / 2)),
        });
        frame.dots_to_ir = self.red_to_blue;
        frame.imu = decoded.imu;
        Some(frame)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Revo's 10000 over Wi-Fi, the cautious 33000 over USB (see [`FRAME_US_USB`]).
    #[test]
    fn frame_time_per_link() {
        if std::env::var_os("SCANCRAFT_LASER_FRAME_US").is_some() {
            return; // the test switch overrides both
        }
        assert_eq!(frame_us(true), 10_000, "Wi-Fi");
        assert_eq!(frame_us(false), 33_000, "USB");
    }
}
