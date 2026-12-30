//! Hybrid HD ("speckle_stripe", Revo light source 6): both projectors, stream format S64Y8Y8
//! (fmt 5 / display type 10, 640x512, `camera_id=33&type_id=21`). Depth is computed on the host.
//! Layout and evidence: `docs/protocol/hybrid.md`.
//!
//! Each frame carries, per camera, four phase-shifted fringe images (rectified by the device)
//! and one VCSEL speckle image (raw: distorted and unrectified). The speckle pair is rectified
//! here with the device calibration so that the `SensorFrame` holds a consistent rectified set:
//! `ir` = speckle pair, `fringes` = 4-step fringe pairs, both on the red rig.

use super::{ModeStream, StreamSpec};
use crate::calibration::{DeviceCalibration, RectifyMaps};
use crate::control::Control;
use crate::media::{DecodedFrame, FrameLayout};
use async_trait::async_trait;
use scancraft_core::{FringeImages, IrImages, RgbImage, SensorFrame};
use scancraft_driver::{DriverError, ObjectType};
use std::sync::Arc;

pub const WIDTH: u32 = 640;
pub const HEIGHT: u32 = 512;
pub const OUTPUT_FMT: u32 = 5;
pub const DISPLAY_TYPE: u32 = 10;
pub const MEDIA_QUERY: &str = "camera_id=33&type_id=21";
/// Revo Scan 6 sends this search window at every Hybrid HD start (USB SDK log, 2026-12-15).
pub const WINDOW_MM: (u32, u32) = (200, 600);

/// Device settings Revo applies for Hybrid HD per object preset (`deviceScanParam.json`,
/// model `0E1`, `accuracymode`; see `docs/protocol/modes.md` section 5).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HybridPreset {
    /// IR exposure, µs (`0x911`).
    pub exposure_us: u32,
    /// Revo gain index; sent as `0x903 gain*0x10`.
    pub gain: u8,
    /// Working range, mm (`0x707 zmin zmax`, also the host matcher's search window).
    pub z_range_mm: (u32, u32),
}

pub fn preset(object: ObjectType) -> Option<HybridPreset> {
    let p = |exposure_us, gain| HybridPreset { exposure_us, gain, z_range_mm: WINDOW_MM };
    match object {
        ObjectType::General => Some(p(3000, 1)),
        ObjectType::Dark => Some(p(5400, 4)),
        ObjectType::Face => Some(p(5100, 3)),
        _ => None,
    }
}

/// The measured Hybrid start, with transport-specific illumination and timing.
pub fn wifi_sequence(p: &HybridPreset) -> Vec<String> {
    measured_sequence(p, false, false)
}

fn measured_sequence(p: &HybridPreset, usb: bool, lamp: bool) -> Vec<String> {
    let mut messages = vec![
        format!("0x707 {} {}", p.z_range_mm.0, p.z_range_mm.1),
        "0x48d 80".into(),
        "0x488 0".into(),
        format!("0x911 {}", p.exposure_us),
        format!("0x903 {:#x}", p.gain as u32 * 0x10),
        "0xb1b 65".into(),
        if usb { "0xb11 11000".into() } else { "0xb11 6000".into() },
        "0x910 7000".into(),
        "0xb1c 18000".into(),
    ];
    if lamp {
        messages.extend(crate::color_stream::WHITE_FILL.map(String::from));
    } else {
        messages.push("0xb03 0".into());
    }
    messages.push("0xb04 1".into());
    messages
}

/// Test switch `SCANCRAFT_USB_HYBRID_REVO=1`: over USB, start Hybrid Feature with Revo's USB sequence
/// ([`usb_sequence`]) instead of the Wi-Fi one. Off until a live check over USB (report
/// `docs/reports/2026-12-11-usb-missing-modes.md`, item 4).
pub fn usb_revo_switch() -> bool {
    std::env::var_os("SCANCRAFT_USB_HYBRID_REVO").is_some_and(|v| v == "1")
}

/// Sets up a Hybrid stream without colour, including the USB test switch used by the capture tools.
pub async fn configure_device(ctl: &Control, p: &HybridPreset) -> Result<(), DriverError> {
    configure_start(ctl, p, false).await
}

/// `lamp`: colour pictures are recorded, so the white lamp goes on. Color tracking and Feature with
/// Record colour then share one start; without the lamp their pictures are black in a dark room.
async fn configure_start(ctl: &Control, p: &HybridPreset, lamp: bool) -> Result<(), DriverError> {
    let usb = !ctl.safe_during_stream();
    let messages = if usb && lamp {
        revo_sequence(p, true)
    } else if usb && usb_revo_switch() {
        usb_sequence(p)
    } else {
        measured_sequence(p, usb, lamp)
    };
    for m in messages {
        ctl.preisp(&m).await?;
    }
    Ok(())
}

/// Revo Scan 6 Hybrid Feature start over USB HID (SDK log 2026-12-08 18:35:46..48).
/// The optional Feature sequence follows the log, which omits General gain.
pub fn usb_sequence(p: &HybridPreset) -> Vec<String> {
    revo_sequence(p, false)
}

/// Revo's projector setup and repeated exposure writes (USB SDK logs 2026-12-08 and 2026-12-15).
/// The device session handles RGB illumination and the scan trigger after the projector setup.
fn revo_sequence(p: &HybridPreset, lamp: bool) -> Vec<String> {
    let mut m = vec![format!("0x707 {} {}", p.z_range_mm.0, p.z_range_mm.1), "0x48d 80".into(), "0x488 0".into(), format!("0x911 {}", p.exposure_us)];
    if lamp || p.gain > 1 {
        m.push(format!("0x903 {:#x}", p.gain as u32 * 0x10));
    }
    m.extend(["0xb1b 65", if lamp { "0xb11 6000" } else { "0xb11 11000" }, "0x910 7000"].map(String::from));
    m.push(format!("0x911 {}", p.exposure_us));
    m.extend(["0xb1b 65", "0xb1c 18000", "0xb04 1"].map(String::from));
    if !lamp {
        m.extend(["0xb03 0", "0xb04 1"].map(String::from));
    }
    m
}

/// Mean fringe modulation below which the stripe projector is considered off. The stream
/// starts with ~1 s of frames whose stripe planes are dark (measured 0.2 vs ~17 when lit).
const MIN_FRINGE_MODULATION: f32 = 3.0;

pub struct Hybrid {
    preset: HybridPreset,
    lamp: bool,
    calibration: Arc<DeviceCalibration>,
    maps: Arc<RectifyMaps>,
}

impl Hybrid {
    /// The stream layout of this mode (what [`super::layout_for`] reports for it).
    pub const LAYOUT: FrameLayout = FrameLayout::StripeSpeckle;

    pub fn new(object: ObjectType, calibration: Arc<DeviceCalibration>) -> Result<Self, DriverError> {
        let preset = preset(object)
            .ok_or_else(|| DriverError::InvalidParameter(format!("{} is not available with Hybrid HD", object.label())))?;
        let maps = calibration
            .red_rectify_maps(WIDTH, HEIGHT)
            .ok_or_else(|| DriverError::Protocol("camparam.yaml lacks the raw camera model needed for Hybrid HD".into()))?;
        Ok(Self { preset, lamp: false, calibration, maps })
    }

    pub(crate) fn with_lamp(mut self, lamp: bool) -> Self {
        self.lamp = lamp;
        self
    }

    pub fn preset(&self) -> HybridPreset {
        self.preset
    }
}

#[async_trait]
impl ModeStream for Hybrid {
    fn spec(&self) -> StreamSpec {
        StreamSpec {
            output_fmt: OUTPUT_FMT,
            display_type: DISPLAY_TYPE,
            width: WIDTH,
            height: HEIGHT,
            media_query: MEDIA_QUERY.into(),
            layout: Self::LAYOUT,
        }
    }

    async fn configure(&self, ctl: &Control) -> Result<(), DriverError> {
        configure_start(ctl, &self.preset, self.lamp).await
    }

    fn to_sensor_frame(&mut self, decoded: DecodedFrame, frame_index: u64) -> Option<SensorFrame> {
        let mut stripes = decoded.extra_planes;
        if stripes.len() != 8 || !signal_present(&stripes) {
            return None;
        }
        let right = stripes.split_off(4);
        let rig = self.calibration.red_rig(WIDTH, HEIGHT);
        let mut frame = SensorFrame::new(frame_index, decoded.device_counter as u64);
        frame.ir = Some(IrImages {
            left: self.maps.rectify(&decoded.ir_left, true),
            right: Some(self.maps.rectify(&decoded.ir_right, false)),
            rectified: true,
            rig: Some(rig),
        });
        frame.fringes = Some(FringeImages { left: stripes, right });
        frame.imu = decoded.imu;
        Some(frame)
    }
}

// A small part can have clear fringes in both views even when the background pulls the whole-image
// average below 3, from the first lit frame on. Asking the average of the first frame alone kept a
// scan of one part on a black table from ever starting (live 2026-12-30: 1776 of 1776 frames refused).
// The dark warm-up frames have no lit tile in either view (0 in 18 recordings, lit frames 36 and more).
fn signal_present(stripes: &[RgbImage]) -> bool {
    fringe_modulation(&stripes[..4]) >= MIN_FRINGE_MODULATION || (local_signal(&stripes[..4]) && local_signal(&stripes[4..]))
}

fn local_signal(images: &[RgbImage]) -> bool {
    let [a, b, c, d] = images else { return false };
    let (w, h) = (a.width as usize, a.height as usize);
    if images.iter().any(|im| im.channels != 1 || im.data.len() != w * h) {
        return false;
    }
    let mut lit = 0;
    for y in 0..h / 32 {
        for x in 0..w / 32 {
            let mut sum = 0u32;
            for dy in (4..32).step_by(8) {
                for dx in (4..32).step_by(8) {
                    let i = (32 * y + dy) * w + 32 * x + dx;
                    sum += u32::from(a.data[i].abs_diff(c.data[i])) + u32::from(b.data[i].abs_diff(d.data[i]));
                }
            }
            // Six independently sampled tiles, each averaging twice the global threshold.
            if sum >= 16 * 2 * 6 {
                lit += 1;
                if lit >= 6 { return true; }
            }
        }
    }
    false
}

/// Mean 4-step modulation `(|I0 - I2| + |I1 - I3|) / 2` over a sparse pixel grid.
fn fringe_modulation(images: &[RgbImage]) -> f32 {
    let [a, b, c, d] = images else { return 0.0 };
    let (mut sum, mut n) = (0.0f32, 0u32);
    for i in (0..a.data.len()).step_by(49) {
        let diff = |x: &RgbImage, y: &RgbImage| (x.data[i] as f32 - y.data[i] as f32).abs();
        sum += (diff(a, c) + diff(b, d)) * 0.5;
        n += 1;
    }
    sum / n.max(1) as f32
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::streams::test_link::logged;

    #[test]
    fn small_lit_part_requires_both_views() {
        let mut stripes = vec![RgbImage { width: 640, height: 512, channels: 1, data: vec![0; 640 * 512] }; 8];
        assert!(!signal_present(&stripes));
        stripes[0].data[..32 * 640].fill(20);
        assert!(!signal_present(&stripes));
        stripes[4].data[..32 * 640].fill(20);
        assert!(signal_present(&stripes));
    }

    /// Live 2026-12-30: a game controller on a black table, nothing behind it. The whole-image
    /// average stayed below the limit, so no frame was ever the first one and the scan never began.
    #[test]
    fn a_scan_of_one_part_on_a_black_table_starts() {
        let mut mode = Hybrid::new(ObjectType::General, crate::streams::test_link::calibration()).unwrap();
        let image = |v: u8| RgbImage { width: WIDTH, height: HEIGHT, channels: 1, data: vec![v; (WIDTH * HEIGHT) as usize] };
        let packet = |lit: bool| {
            let mut stripes = vec![image(8); 8];
            if lit {
                // About 40 of 320 tiles, as the controller filled them.
                for i in [0, 4] {
                    stripes[i].data[..64 * WIDTH as usize].fill(26);
                }
            }
            DecodedFrame { ir_left: image(8), ir_right: image(8), extra_planes: stripes, device_counter: 1, depth: None, imu: None, slots_rectified: false, key: None }
        };
        assert!(mode.to_sensor_frame(packet(false), 1).is_none(), "the projector is still warming up");
        assert!(mode.to_sensor_frame(packet(true), 1).is_some(), "the first lit frame starts the scan");
    }

    fn strs(v: &[&str]) -> Vec<String> {
        v.iter().map(|s| s.to_string()).collect()
    }

    /// The owner's turntable passes of 2026-12-20: Feature with Record colour left the white lamp
    /// off and its pictures were nearly black. It must start exactly as Color tracking does.
    #[tokio::test]
    async fn feature_with_colour_lights_the_scene_like_color_and_stays_dark_without() {
        use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
        let calibration = crate::streams::test_link::calibration();
        for usb in [false, true] {
            let mut sent = Vec::new();
            for (tracking, color_texture) in [(TrackingMode::Color, false), (TrackingMode::Feature, true), (TrackingMode::Feature, false)] {
                let (ctl, log) = logged(usb);
                let config = ScanConfig { light: LightSource::HybridHd, tracking, color_texture, ..Default::default() };
                crate::streams::for_config(&config, &calibration).unwrap().configure(&ctl).await.unwrap();
                sent.push(log.lock().unwrap().clone());
            }
            assert_eq!(sent[0], sent[1], "USB {usb}");
            assert!(sent[2].iter().any(|q| q == "0xb03 0") && !sent[2].iter().any(|q| q == "0xb03 1"), "USB {usb}: {:?}", sent[2]);
        }
    }

    #[tokio::test]
    async fn color_projector_setup_is_link_specific_and_resets_general_gain() {
        let general = preset(ObjectType::General).unwrap();
        let dark = preset(ObjectType::Dark).unwrap();
        for (usb, expected) in [
            (false, strs(&["0x707 200 600", "0x48d 80", "0x488 0", "0x911 3000", "0x903 0x10", "0xb1b 65", "0xb11 6000", "0x910 7000", "0xb1c 18000", "0xb03 1", "0xb02 0", "0xb12 255", "0xb04 1"])),
            (true, strs(&["0x707 200 600", "0x48d 80", "0x488 0", "0x911 3000", "0x903 0x10", "0xb1b 65", "0xb11 6000", "0x910 7000", "0x911 3000", "0xb1b 65", "0xb1c 18000", "0xb04 1"])),
        ] {
            let (ctl, log) = logged(usb);
            configure_start(&ctl, &dark, true).await.unwrap();
            assert!(log.lock().unwrap().iter().any(|q| q == "0x903 0x40"));
            log.lock().unwrap().clear();
            configure_start(&ctl, &general, true).await.unwrap();
            assert_eq!(*log.lock().unwrap(), expected, "USB {usb}");
        }
    }

    /// Revo's USB Hybrid start (behind `SCANCRAFT_USB_HYBRID_REVO`) and the measured one, which
    /// both links send by default.
    #[tokio::test]
    async fn revos_usb_hybrid_start_and_the_default_one() {
        let general = preset(ObjectType::General).unwrap();
        assert_eq!(
            usb_sequence(&general),
            strs(&["0x707 200 600", "0x48d 80", "0x488 0", "0x911 3000", "0xb1b 65", "0xb11 11000", "0x910 7000", "0x911 3000", "0xb1b 65", "0xb1c 18000", "0xb04 1", "0xb03 0", "0xb04 1"])
        );
        let measured = strs(&["0x707 200 600", "0x48d 80", "0x488 0", "0x911 3000", "0x903 0x10", "0xb1b 65", "0xb11 6000", "0x910 7000", "0xb1c 18000", "0xb03 0", "0xb04 1"]);
        assert_eq!(wifi_sequence(&general), measured);
        if !usb_revo_switch() {
            for usb in [false, true] {
                let (ctl, log) = logged(usb);
                configure_device(&ctl, &general).await.unwrap();
                let mut expected = measured.clone();
                if usb { expected[6] = "0xb11 11000".into(); }
                assert_eq!(*log.lock().unwrap(), expected, "usb {usb}: the default Feature start");
            }
        }
        // Dark keeps its gain over USB, and every preset's exposure fits the 7 ms frame time.
        let dark = usb_sequence(&preset(ObjectType::Dark).unwrap());
        assert!(dark.contains(&"0x903 0x40".to_string()) && dark.contains(&"0x911 5400".to_string()), "{dark:?}");
        for object in [ObjectType::General, ObjectType::Dark, ObjectType::Face] {
            assert!(preset(object).unwrap().exposure_us < 7000, "{object:?}");
        }
    }
}
