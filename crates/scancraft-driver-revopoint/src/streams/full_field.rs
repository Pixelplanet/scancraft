//! Full-field HD: the device computes depth from its coded pattern; the stream carries
//! z16 depth + rectified left/right IR (fmt 3 / display type 4, 640x512, `camera_id=21`).

use super::{ModeStream, StreamSpec};
use crate::calibration::DeviceCalibration;
use crate::control::Control;
use crate::media::{DecodedFrame, FrameLayout};
use crate::modes::{full_field_preset, FullFieldPreset};
use async_trait::async_trait;
use scancraft_core::{IrImages, SensorFrame};
use scancraft_driver::{DriverError, ObjectType};
use std::sync::Arc;

pub const WIDTH: u32 = 640;

/// Rejects the planes the device sends while (re)configuring: all-zero frames for ~2 s, and right
/// after a stream starts (most often after a boot) a frame or two whose "depth" plane holds other
/// data — every pixel non-zero, nearly all out of range (seen 2026-11-01). Real depth always has
/// holes (background beyond range, edges), so a plane covering > 95 % of pixels is not depth.
pub fn plausible_depth_plane(depth: &scancraft_core::DepthMap) -> bool {
    let valid = depth.valid_pixel_count();
    valid > 0 && valid * 100 < depth.data.len() * 95
}
pub const HEIGHT: u32 = 512;

pub struct FullField {
    preset: FullFieldPreset,
    calibration: Arc<DeviceCalibration>,
}

/// Selects the Full-field projector type (`projector_init` 6, `ZX_ELECTROSTATIC`), the type the
/// DSP lists for format 3. Revo's Full-field start does not send it, but a VCSEL run's `0x3001 12`
/// (speckle) outlives the format change: over USB on 2026-12-07 every Full-field start after a
/// VCSEL run streamed with no depth (0 of 20 frames, dimmer IR) until a laser setup or this
/// message selected another type; `0x48d 255` alone did not bring it back, `0x3001 6` alone did
/// (`docs/protocol/captures/2026-12-07-usb-hid-commands.md` §6). Sent first by Full-field and
/// marker setups.
pub(crate) const SELECT_PROJECTOR: &str = "0x3001 6";

impl FullField {
    /// The stream layout of this mode (what [`super::layout_for`] reports for it).
    pub const LAYOUT: FrameLayout = FrameLayout::DepthIrPair;

    /// Exposure / gain chosen by the user instead of the preset's.
    pub fn with_camera(mut self, exposure_us: u32, gain: u8) -> Self {
        self.preset.exposure_us = exposure_us.clamp(50, 42_000);
        self.preset.gain = gain.clamp(1, 10);
        self
    }

    pub fn new(object: ObjectType, calibration: Arc<DeviceCalibration>) -> Result<Self, DriverError> {
        let preset = full_field_preset(object)
            .ok_or_else(|| DriverError::InvalidParameter(format!("{} is not available with Full-field HD", object.label())))?;
        Ok(Self { preset, calibration })
    }
}

#[async_trait]
impl ModeStream for FullField {
    fn spec(&self) -> StreamSpec {
        StreamSpec {
            output_fmt: 3,
            display_type: 4,
            width: WIDTH,
            height: HEIGHT,
            media_query: "camera_id=21".into(),
            layout: Self::LAYOUT,
        }
    }

    /// Revo Scan's Full-field HD setup for an object preset, as logged by Revo for this POP 4
    /// (`docs/protocol/modes.md` section 2.1): depth window, exposure, gain, frame time,
    /// threshold, multi-frame fusion; IR fill LED and VCSEL off. The firmware drives the coded
    /// pattern projector itself in this stream format.
    /// Revo's order (below), after [`SELECT_PROJECTOR`].
    async fn configure(&self, ctl: &Control) -> Result<(), DriverError> {
        // Revo Scan 6 on firmware v5.3.99 (sdk.log 2026-11-07 15:22:35..38, same on v5.3.94).
        // The DSP's names: 0x488 projector return-scan control, 0xb11 RGB-LED exposure, 0x911/0x910
        // exposure / frame time, 0x903 gain, 0xb07 IR fill-LED level, 0x707 depth window, 0x705
        // background threshold, 0xb03 white LED, 0xb04 laser-diode (projector) enable.
        let p = &self.preset;
        ctl.preisp(SELECT_PROJECTOR).await?;
        ctl.preisp("0x488 0").await?;
        ctl.preisp("0xb11 11000").await?;
        ctl.preisp(&format!("0x911 {}", p.exposure_us)).await?;
        ctl.preisp(&format!("0x903 {:#x}", p.gain as u32 * 0x10)).await?;
        ctl.preisp("0xb07 0").await?;
        ctl.preisp("0x910 7000").await?;
        ctl.preisp(&format!("0x707 {} {}", p.z_range_mm.0, p.z_range_mm.1)).await?;
        ctl.preisp(&format!("0x705 {}", p.threshold)).await?;
        ctl.preisp(&format!("0xa04 {}", p.multi_frame_fusion as u8)).await?;
        ctl.preisp("0xb03 0").await?;
        ctl.preisp("0xb04 1").await
    }

    fn to_sensor_frame(&mut self, decoded: DecodedFrame, frame_index: u64) -> Option<SensorFrame> {
        let depth = decoded.depth.filter(|d| plausible_depth_plane(d))?;
        let rig = self.calibration.red_rig(WIDTH, HEIGHT);
        let mut frame = SensorFrame::new(frame_index, decoded.device_counter as u64);
        frame.depth = Some(depth.with_intrinsics(rig.intrinsics));
        frame.ir = Some(IrImages { left: decoded.ir_left, right: Some(decoded.ir_right), rectified: true, rig: Some(rig) });
        frame.imu = decoded.imu;
        Some(frame)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_core::DepthMap;

    #[test]
    fn rejects_warm_up_and_non_depth_planes() {
        let n = 64 * 48;
        assert!(!plausible_depth_plane(&DepthMap::new(64, 48, 0.01, vec![0; n])), "all zero");
        assert!(!plausible_depth_plane(&DepthMap::new(64, 48, 0.01, vec![7; n])), "every pixel set");
        let mut real = vec![0u16; n];
        real[..n / 3].fill(25_000);
        assert!(plausible_depth_plane(&DepthMap::new(64, 48, 0.01, real)));
    }
}

#[cfg(test)]
mod setup_tests {
    use super::*;
    use crate::streams::test_link::{calibration, logged};

    async fn sent(object: ObjectType, usb: bool) -> Vec<String> {
        let (ctl, log) = logged(usb);
        FullField::new(object, calibration()).unwrap().configure(&ctl).await.unwrap();
        let v = log.lock().unwrap().clone();
        v
    }

    /// The exact Full-field setup per preset, on both links: projector type first, the preset's
    /// exposure / gain / threshold / multi-frame fusion (`0xa04 1` only for Dark), the projector
    /// gate last. Over USB the same messages go as one HID block each (`UsbControl::preisp_direct`).
    #[tokio::test]
    async fn dark_and_face_presets_send_their_values_in_revos_order() {
        let expect = |exposure: u32, gain: &str, threshold: u32, fusion: u8| -> Vec<String> {
            [
                "0x3001 6".to_string(),
                "0x488 0".into(),
                "0xb11 11000".into(),
                format!("0x911 {exposure}"),
                format!("0x903 {gain}"),
                "0xb07 0".into(),
                "0x910 7000".into(),
                "0x707 250 500".into(),
                format!("0x705 {threshold}"),
                format!("0xa04 {fusion}"),
                "0xb03 0".into(),
                "0xb04 1".into(),
            ]
            .to_vec()
        };
        for usb in [false, true] {
            assert_eq!(sent(ObjectType::Dark, usb).await, expect(5400, "0x40", 5, 1), "Dark, usb {usb}");
            assert_eq!(sent(ObjectType::Face, usb).await, expect(4600, "0x20", 5, 0), "Face, usb {usb}");
            let general = sent(ObjectType::General, usb).await;
            assert!(general.contains(&"0xa04 0".to_string()) && general.contains(&"0x911 3000".to_string()), "{general:?}");
        }
    }

    /// Every Full-field message fits one USB command block (the shell's length and character
    /// guard), so none falls back to a CGI round trip during the setup.
    #[test]
    fn every_full_field_message_fits_one_usb_block() {
        for m in ["0x707 250 500", "0xb11 11000", "0x911 42000", "0x903 0xa0", "0xa04 1", "0x3001 6"] {
            let cmd = format!("echo s {m} > /dev/rk_preisp");
            assert!(cmd.len() < crate::usb::shell::BLOCK, "{cmd}");
        }
    }
}
