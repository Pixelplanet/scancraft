//! Blue laser lines (Cross Lines, Single Line): the device streams the raw (unrectified)
//! 1280x1024 IR pair as one JPEG per frame on `camera_id=33&type_id=20` (fmt 1 / type 2) at
//! ~80 fps; geometry is computed on the host (`scancraft-laser`). In Cross Lines mode
//! consecutive frames alternate between the two line families.
//!
//! Device setup and register meanings: `docs/protocol/laser.md`.

use super::{ModeStream, StreamSpec};
use crate::calibration::DeviceCalibration;
use crate::control::Control;
use crate::media::{DecodedFrame, FrameLayout};
use async_trait::async_trait;
use scancraft_core::{IrImages, SensorFrame, StereoRig};
use scancraft_driver::{DriverError, LightSource, ObjectType};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub const WIDTH: u32 = 1280;
pub const HEIGHT: u32 = 1024;
/// Limits of the laser exposure (`0xb08`), µs: those of the automatic laser exposure, which
/// the user's value (`ScanConfig::laser_exposure_us`, `DeviceParam::LaserExposure`) keeps to
/// as well. Revo sent 720-1366 (laser.md, usb-modes §8, revo-modes capture); 3000 was run over
/// USB with the test switch without trouble (2026-12-04).
pub const LASER_EXPOSURE_RANGE_US: (u32, u32) = (200, 4000);

/// A laser exposure kept inside [`LASER_EXPOSURE_RANGE_US`].
pub fn clamp_laser_exposure(us: u32) -> u32 {
    us.clamp(LASER_EXPOSURE_RANGE_US.0, LASER_EXPOSURE_RANGE_US.1)
}

/// The laser exposure of a laser stream, shared between the mode and the device: the value
/// `0xb08` holds now, and whether the user set it (then the automatic laser exposure leaves it).
#[derive(Clone, Debug)]
pub struct LaserExposure {
    exposure_us: Arc<Mutex<u32>>,
    manual: Arc<AtomicBool>,
}

impl LaserExposure {
    fn new(start_us: u32, manual: bool) -> Self {
        Self { exposure_us: Arc::new(Mutex::new(start_us)), manual: Arc::new(AtomicBool::new(manual)) }
    }

    /// The start value of a line stream: the user's (kept in range, manual) or the preset's.
    pub(crate) fn for_lines(preset_us: u32, user_us: Option<u32>) -> Self {
        match user_us {
            Some(us) => Self::new(clamp_laser_exposure(us), true),
            None => Self::new(preset_us, false),
        }
    }

    /// The value `0xb08` holds (or gets at the setup), µs.
    pub fn us(&self) -> u32 {
        *self.exposure_us.lock().unwrap()
    }

    /// Whether the user set it (no automatic adjustment).
    pub fn is_manual(&self) -> bool {
        self.manual.load(Ordering::SeqCst)
    }

    /// The user's value: kept in range, the automatic laser exposure stops moving it. Returns
    /// the value to send as `0xb08`.
    pub fn set_manual(&self, us: u32) -> u32 {
        let us = clamp_laser_exposure(us);
        self.manual.store(true, Ordering::SeqCst);
        *self.exposure_us.lock().unwrap() = us;
        us
    }
}

/// Which line pattern.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinePattern {
    /// Two alternating families of ~15 parallel lines each (`0x3001 7`).
    Cross,
    /// One line (`0x3001 9`).
    Single,
}

impl LinePattern {
    /// `rk_preisp 0x3001` argument (`3DCamera.dll` `laserScanLineModeStart` @ `0x1812c2dd0`;
    /// 7 also logged by Revo for cross lines).
    pub fn line_mode(self) -> u32 {
        match self {
            LinePattern::Cross => 7,
            LinePattern::Single => 9,
        }
    }
}

/// Revo's per-object settings for a line pattern (`deviceScanParam.json`, model `0E1`,
/// `marker/crosswire_line` and `marker/single_line`, `accuracymode`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LaserPreset {
    /// Revo gain index; sent as `0x903 gain*0x10` and selects the IR fill LED level.
    pub gain: u8,
    /// `specialLaserLum`, sent as `0x48d` (logged `0x48d 255` for cross lines).
    pub laser_luminance: u32,
    /// Initial laser exposure, µs (`0xb08`); Revo starts at 950 and adjusts it during the scan.
    pub laser_exposure_us: u32,
    /// `brightnessGainMap` table that gives the IR fill LED level (`0xb07`) for `gain`.
    pub fill_table: &'static str,
}

pub fn laser_preset(pattern: LinePattern, object: ObjectType) -> Option<LaserPreset> {
    // Gains and luminances from deviceScanParam.json; the initial 0xb08 value 950 is from Revo's
    // log (general). For the other presets it is scaled with the table's "exposure" field
    // (general 500, dark 1000, reflect 500, outdoor 100) — an inference, see laser.md.
    let (gain, table, exposure_scale) = match (pattern, object) {
        (_, ObjectType::General) => (1, "lineGeneral", 1.0),
        (LinePattern::Cross, ObjectType::Dark) => (3, "lineDark", 2.0),
        (LinePattern::Single, ObjectType::Dark) => (2, "lineDark", 2.0),
        (_, ObjectType::Reflective) => (1, "lineReflect", 1.0),
        (_, ObjectType::Outdoor) => (1, "lineOutdoor", 0.2),
        _ => return None,
    };
    let laser_luminance = match pattern {
        LinePattern::Cross => 255,
        LinePattern::Single => 155,
    };
    Some(LaserPreset { gain, laser_luminance, laser_exposure_us: (950.0 * exposure_scale) as u32, fill_table: table })
}

/// IR fill LED level per gain from the device's `/data/brightnessGainMap.json`, falling back to
/// the values of this POP 4 (identical to what Revo logged: 60/30/20/11/9 for `lineGeneral`).
fn fill_led_level(map_json: Option<&str>, table: &str, gain: u8) -> u32 {
    let from_device = map_json
        .and_then(|j| serde_json::from_str::<serde_json::Value>(j).ok())
        .and_then(|v| {
            v.get(table)?.as_array()?.iter().find(|e| e.get("gain").and_then(|g| g.as_u64()) == Some(gain as u64))?.get("brightness")?.as_u64()
        });
    if let Some(level) = from_device {
        return level as u32;
    }
    let fallback: &[u32] = match table {
        "lineDark" => &[19, 9, 6, 4, 3],
        "lineReflect" => &[38, 14, 9, 7, 5],
        "lineOutdoor" => &[149, 70, 49, 36, 30],
        _ => &[60, 30, 20, 11, 9],
    };
    fallback[(gain.clamp(1, 5) - 1) as usize]
}

/// Lowest IR fill LED level used in the line modes. Revo's table lowers the fill LED as gain and
/// exposure rise (Dark: 6 at gain 3), which keeps the markers far below the much brighter laser
/// lines. Level 20 was enough on Wi-Fi (2026-11-10: 7-9 markers carry the pose). Over USB at an
/// 11 ms frame time, 60 (General) leaves about 3 triangulated markers and live tracking never
/// starts; 120 gave 6.8 markers per frame and 295 of 298 frames tracked (2026-12-05,
/// `docs/protocol/captures/2026-12-04-usb-modes.md` §8). 200 was not measured (the scanner hung
/// first, cause open).
const MIN_FILL_LED: u32 = 120;

/// IR fill LED level in Single Line mode. Over USB the single line stays dark while the fill LED
/// is at 60 or 120 (the markers are lit, the line never shows); at 38, the level Revo Scan sends,
/// line and markers both show (2026-12-05, `docs/protocol/captures/2026-12-04-usb-modes.md` §8).
/// Used for every preset: the Dark table's level (9) would leave the markers unlit, and nothing
/// was measured between 9 and 38. Only measured over USB; Wi-Fi uses the same value.
const SINGLE_FILL_LED: u32 = 38;

/// IR fill LED level for a line mode: the table's level, at least `MIN_FILL_LED`, for cross lines
/// and `SINGLE_FILL_LED` for the single line; the test switch `SCANCRAFT_LASER_FILL_LED`
/// (`overridden`) replaces it, at most 255.
fn line_fill_level(pattern: LinePattern, table_level: u32, overridden: Option<u32>) -> u32 {
    let level = match pattern {
        LinePattern::Cross => table_level.max(MIN_FILL_LED),
        LinePattern::Single => SINGLE_FILL_LED,
    };
    overridden.map_or(level, |v| v.min(255))
}

/// Simple automatic laser exposure: keeps the brightest laser pixels below saturation and above
/// a usable level by nudging `0xb08`, like Revo (which moved it between 923 and 994 µs).
/// It stops once the user sets the laser exposure ([`LaserExposure::set_manual`]).
struct AutoExposure {
    ctl: Control,
    runtime: tokio::runtime::Handle,
    exposure: LaserExposure,
    last_change: Instant,
}

impl AutoExposure {
    fn update(&mut self, left: &[u8]) {
        if self.last_change.elapsed() < Duration::from_millis(400) || self.exposure.is_manual() {
            return;
        }
        // Brightness histogram of a subsample; laser pixels are the bright tail.
        let mut hist = [0u32; 256];
        for &p in left.iter().step_by(7) {
            hist[p as usize] += 1;
        }
        let laser: u32 = hist[64..].iter().sum();
        if laser < 50 {
            return; // no laser in view
        }
        let saturated: u32 = hist[250..].iter().sum();
        let bright: u32 = hist[160..].iter().sum();
        let current = self.exposure.us();
        let next = if laser_ae_probe() {
            // Test switch: alternate between two exposures every step, whatever the image shows.
            if current % 2 == 0 { current + 51 } else { current - 51 }
        } else if saturated * 10 > laser {
            current * 92 / 100
        } else if bright * 50 < laser {
            current * 108 / 100
        } else {
            return;
        };
        let next = next.clamp(LASER_EXPOSURE_RANGE_US.0, LASER_EXPOSURE_RANGE_US.1);
        if next == current {
            return;
        }
        *self.exposure.exposure_us.lock().unwrap() = next;
        self.last_change = Instant::now();
        let ctl = self.ctl.clone();
        log::info!("laser auto-exposure: {current} -> {next} us");
        self.runtime.spawn(async move {
            if let Err(e) = ctl.preisp(&format!("0xb08 {next}")).await {
                log::warn!("laser exposure {next}: {e}");
            }
        });
    }
}

pub struct LaserLines {
    pattern: LinePattern,
    preset: LaserPreset,
    rig: Arc<StereoRig>,
    auto_exposure: Mutex<Option<AutoExposure>>,
    exposure: LaserExposure,
}

impl LaserLines {
    /// The stream layout of this mode (what [`super::layout_for`] reports for it).
    pub const LAYOUT: FrameLayout = FrameLayout::JpegIrPair;

    /// `user_exposure_us`: the user's laser exposure (`ScanConfig::laser_exposure_us`); with one
    /// the stream starts with it and the automatic laser exposure stays off.
    pub fn new(light: LightSource, object: ObjectType, calibration: &DeviceCalibration, user_exposure_us: Option<u32>) -> Result<Self, DriverError> {
        let pattern = match light {
            LightSource::CrossLines => LinePattern::Cross,
            LightSource::SingleLine => LinePattern::Single,
            other => return Err(DriverError::InvalidParameter(format!("{} is not a laser line mode", other.label()))),
        };
        let preset = laser_preset(pattern, object)
            .ok_or_else(|| DriverError::InvalidParameter(format!("{} is not available with {}", object.label(), light.label())))?;
        let rig = calibration
            .blue_rig()
            .ok_or_else(|| DriverError::Protocol("the scanner's blue (laser) calibration could not be loaded".into()))?;
        let exposure = match user_exposure_us {
            Some(us) => LaserExposure::new(clamp_laser_exposure(us), true),
            None => LaserExposure::new(laser_start_exposure_us(preset.laser_exposure_us), false),
        };
        Ok(Self { pattern, preset, rig, auto_exposure: Mutex::new(None), exposure })
    }

    pub fn pattern(&self) -> LinePattern {
        self.pattern
    }

    /// Current laser exposure, µs.
    pub fn laser_exposure_us(&self) -> u32 {
        self.exposure.us()
    }
}

impl LaserLines {
    /// Test switch `SCANCRAFT_LASER_SINGLE_REVO=<ms>`: Revo Scan's single-line setup over USB
    /// (sdk.log 2026-12-05 17:00:05..07) in its order, the laser gate closed at the end, and
    /// opened `<ms>` later, as Revo does when the scan starts (16 s after the setup). Laser
    /// exposure 720 and camera exposure 500 as Revo sends them for General.
    async fn configure_single_like_revo(&self, ctl: &Control, fill: u32, delay_ms: u32) -> Result<(), DriverError> {
        let p = &self.preset;
        let luminance = env_u32("SCANCRAFT_LASER_LUMA").map_or(p.laser_luminance, |v| v.min(255));
        let exposure = env_u32("SCANCRAFT_LASER_EXPOSURE_US").unwrap_or(720);
        // `SCANCRAFT_LASER_SINGLE_VIA_CROSS=<ms>`: like Revo, first `0x48b 10` and its Cross Lines
        // setup with the lasers on, `<ms>` of Cross, then the gate closed before the switch.
        if let Some(cross_ms) = env_u32("SCANCRAFT_LASER_SINGLE_VIA_CROSS") {
            for cmd in [
                "0x48b 10".to_string(),
                "0x707 200 600".to_string(),
                "0x3001 7".to_string(),
                "0xb03 0".to_string(),
                "0x488 0".to_string(),
                format!("0x903 {:#x}", p.gain as u32 * 0x10),
                format!("0xb07 {fill}"),
                "0xb03 0".to_string(),
                "0xb13 0".to_string(),
                "0xb01 1".to_string(),
                "0xb04 1".to_string(),
                "0xb01 1".to_string(),
                format!("0x910 {}", laser_frame_us(ctl.safe_during_stream())),
                "0x911 500".to_string(),
                "0x48d 255".to_string(),
                "0xb08 951".to_string(),
                format!("0xb07 {fill}"),
                "0xb04 1".to_string(),
            ] {
                setup_step(ctl, &cmd).await?;
            }
            log::info!("single line like Revo: cross lines for {cross_ms} ms first");
            tokio::time::sleep(Duration::from_millis(cross_ms as u64)).await;
            setup_step(ctl, "0xb04 0").await?;
        }
        for cmd in [
            "0x707 200 350".to_string(),
            "0x3001 9".to_string(),
            "0xb03 0".to_string(),
            "0xb13 0".to_string(),
            "0xb01 1".to_string(),
            "0xb04 1".to_string(),
            "0xb01 1".to_string(),
            format!("0x910 {}", laser_frame_us(ctl.safe_during_stream())),
            "0x911 500".to_string(),
            format!("0x48d {luminance}"),
            format!("0xb08 {exposure}"),
            format!("0xb07 {fill}"),
            "0x488 0".to_string(),
            format!("0x903 {:#x}", p.gain as u32 * 0x10),
            format!("0xb07 {fill}"),
            "0xb04 0".to_string(),
        ] {
            setup_step(ctl, &cmd).await?;
        }
        log::info!("single line like Revo: laser gate opens in {delay_ms} ms");
        tokio::time::sleep(Duration::from_millis(delay_ms as u64)).await;
        setup_step(ctl, "0xb04 1").await?;
        log::info!("single line like Revo: laser gate open");
        Ok(())
    }
}

#[async_trait]
impl ModeStream for LaserLines {
    fn spec(&self) -> StreamSpec {
        StreamSpec {
            output_fmt: 1,
            display_type: 2,
            width: WIDTH,
            height: HEIGHT,
            media_query: "camera_id=33&type_id=20".into(),
            layout: Self::LAYOUT,
        }
    }

    /// Revo Scan's cross-line setup as logged on 2026-07-05 18:38:13..16 (`sdk.log_back`), with
    /// the per-object values of `laser_preset`. `0xb04 1` switches the laser diodes on
    /// (measured 2026-11-01, see laser.md — the opposite of what older notes say).
    fn setup_label(&self) -> &'static str {
        "the lasers"
    }

    async fn configure(&self, ctl: &Control) -> Result<(), DriverError> {
        let p = &self.preset;
        // Without the gain map the fill LED level falls back to the preset's own table; the
        // reason is logged (it was dropped silently before 2026-12-11).
        let gain_map = match ctl.cgi("download=/data/brightnessGainMap.json").await {
            Ok(map) => Some(map),
            Err(e) => {
                log::warn!("laser gain map (brightnessGainMap.json) not read: {e}; fill LED from the preset table");
                None
            }
        };
        log_laser_frame_us(ctl.safe_during_stream());
        let fill = fill_led_level(gain_map.as_deref(), p.fill_table, p.gain);
        // Raised to `MIN_FILL_LED` for cross lines, `SINGLE_FILL_LED` for the single line (see
        // there); the test switch `SCANCRAFT_LASER_FILL_LED` sets a level instead (Revo's tables
        // give 9-149 depending on preset and gain).
        let fill = line_fill_level(self.pattern, fill, env_u32("SCANCRAFT_LASER_FILL_LED"));
        log::info!("laser IR fill LED level {fill}");
        // Revo Scan 6 on firmware v5.3.99, Cross Lines + Marker (sdk.log 2026-11-10 09:23:47..50;
        // the DSP log of that session names the messages): projector type, white LED off, IR
        // fill LED for the markers, laser diodes on, frame time, camera exposure (500 us for
        // General; `exposure_scale` of the preset for the others, inferred), laser level and
        // laser exposure.
        if self.pattern == LinePattern::Single {
            if let Some(delay_ms) = env_u32("SCANCRAFT_LASER_SINGLE_REVO") {
                return self.configure_single_like_revo(ctl, fill, delay_ms).await;
            }
        }
        setup_step(ctl, "0x707 200 600").await?;
        setup_step(ctl, &format!("0x3001 {}", self.pattern.line_mode())).await?;
        setup_step(ctl, "0xb03 0").await?;
        setup_step(ctl, "0x488 0").await?;
        setup_step(ctl, &format!("0x903 {:#x}", p.gain as u32 * 0x10)).await?;
        setup_step(ctl, &format!("0xb07 {fill}")).await?;
        setup_step(ctl, "0xb13 0").await?;
        setup_step(ctl, "0xb01 1").await?;
        setup_step(ctl, "0xb04 1").await?;
        setup_step(ctl, &format!("0x910 {}", laser_frame_us(ctl.safe_during_stream()))).await?;
        setup_step(ctl, &format!("0x911 {}", p.laser_exposure_us * 500 / 950)).await?;
        // Test switch `SCANCRAFT_LASER_LUMA`: this laser luminance instead of the preset's.
        let luminance = env_u32("SCANCRAFT_LASER_LUMA").map_or(p.laser_luminance, |v| v.min(255));
        setup_step(ctl, &format!("0x48d {luminance}")).await?;
        let exposure = self.exposure.us();
        setup_step(ctl, &format!("0xb08 {exposure}")).await?;
        setup_step(ctl, "0xb04 1").await?;
        // The auto-exposure sends `0xb08` during the stream; over USB that stopped the stream and
        // left the scanner unreachable until a power cycle (2026-12-04), so it stays off there
        // unless the probe switch asks for it.
        // The user's laser exposure turns it off as well.
        let manual = self.exposure.is_manual();
        let auto = !manual && auto_exposure_runs(ctl.safe_during_stream());
        if manual {
            log::info!("laser exposure {exposure} us set by the user: no automatic laser exposure");
        } else if !auto && laser_auto_exposure() {
            log::info!("laser auto-exposure off: control queries are not safe during a stream on this transport");
        }
        *self.auto_exposure.lock().unwrap() = auto.then(|| AutoExposure {
            ctl: ctl.clone(),
            runtime: tokio::runtime::Handle::current(),
            exposure: self.exposure.clone(),
            last_change: Instant::now(),
        });
        Ok(())
    }

    fn laser_exposure(&self) -> Option<LaserExposure> {
        Some(self.exposure.clone())
    }

    fn to_sensor_frame(&mut self, decoded: DecodedFrame, frame_index: u64) -> Option<SensorFrame> {
        if let Some(ae) = self.auto_exposure.get_mut().unwrap().as_mut() {
            ae.update(&decoded.ir_left.data);
        }
        let mut frame = SensorFrame::new(frame_index, decoded.device_counter as u64);
        frame.ir = Some(IrImages { left: decoded.ir_left, right: Some(decoded.ir_right), rectified: false, rig: Some(self.rig.clone()) });
        frame.imu = decoded.imu;
        Some(frame)
    }
}

/// Sends one setup message. Test switch `SCANCRAFT_LASER_STEP_MS=<ms>`: waits `<ms>` after each
/// message and logs it, so each message's effect shows as its own block of frames in a recording
/// (`examples/laser_frame_stats.rs`).
async fn setup_step(ctl: &Control, cmd: &str) -> Result<(), DriverError> {
    ctl.preisp(cmd).await?;
    if let Some(ms) = env_u32("SCANCRAFT_LASER_STEP_MS") {
        log::info!("laser setup step: {cmd}");
        tokio::time::sleep(Duration::from_millis(ms as u64)).await;
    }
    Ok(())
}

/// Laser frame time (`0x910`), µs. Over Wi-Fi Revo's 11000 (~80 fps). Over USB 33000 (~30 fps).
/// Faster USB rates hang the scanner on a later start: on 2026-12-06 two of three app runs of Cross
/// Lines + Marker at 11000 stalled right where the setup ends, and on 2026-12-10 the second laser
/// start of an app session at 7000 (~104 fps; the first ran 35 s cleanly) stalled 10 s into its
/// setup, then the HID control channel stopped answering until a power cycle (log
/// 2026-12-10-19-13). Every USB session at 33000 (up to 7 laser starts, continues included) ran
/// healthy. Single starts at 7000 work (5018 frames in 48 s) and the app keeps 95-98 % of them, so
/// `SCANCRAFT_LASER_FRAME_US=7000` stays a test switch for one capture per scanner power-up until the
/// cause is found (`docs/protocol/captures/2026-12-04-usb-modes.md` §10).
pub(crate) fn laser_frame_us(safe_during_stream: bool) -> u32 {
    env_u32("SCANCRAFT_LASER_FRAME_US").unwrap_or(if safe_during_stream { FRAME_US_WIFI } else { FRAME_US_USB })
}

/// Logs the `0x910` a laser start sends and where the value came from (session plan
/// 2026-12-11, P2: the rate of the 2026-12-09 hang could not be told from its log).
pub(crate) fn log_laser_frame_us(safe_during_stream: bool) {
    let us = laser_frame_us(safe_during_stream);
    log::info!("laser frame time 0x910 {us} µs ({})", frame_us_source(env_u32("SCANCRAFT_LASER_FRAME_US").is_some(), safe_during_stream));
}

/// Where a laser frame time came from, for the log.
pub(crate) fn frame_us_source(overridden: bool, safe_during_stream: bool) -> &'static str {
    match (overridden, safe_during_stream) {
        (true, _) => "set by SCANCRAFT_LASER_FRAME_US",
        (false, true) => "Wi-Fi default",
        (false, false) => "USB default",
    }
}

/// Laser frame time over Wi-Fi (Revo Scan's value).
pub const FRAME_US_WIFI: u32 = 11_000;

/// Laser frame time over USB, see [`laser_frame_us`].
pub const FRAME_US_USB: u32 = 33_000;

/// Whether the plain laser stream runs its automatic laser exposure (while the user has set no
/// value) on a link where control queries are `safe_during_stream` or not: on Wi-Fi, not over
/// USB (the probe switch forces it), never with `SCANCRAFT_LASER_AUTO_EXPOSURE=0`. The device's
/// capabilities report the same (`ScannerCapabilities::laser_exposure_auto`).
pub(crate) fn auto_exposure_runs(safe_during_stream: bool) -> bool {
    laser_auto_exposure() && (safe_during_stream || laser_ae_probe())
}

/// Test switch `SCANCRAFT_LASER_AUTO_EXPOSURE=0` turns the laser auto-exposure (`0xb08` every
/// 0.4 s during the stream) off.
fn laser_auto_exposure() -> bool {
    std::env::var("SCANCRAFT_LASER_AUTO_EXPOSURE").map_or(true, |v| v.trim() != "0")
}

/// Test switch `SCANCRAFT_LASER_EXPOSURE_US`: the laser exposure (`0xb08`) to start from, so the
/// auto-exposure has to step (clamped to its range).
fn laser_start_exposure_us(preset: u32) -> u32 {
    env_u32("SCANCRAFT_LASER_EXPOSURE_US").map_or(preset, clamp_laser_exposure)
}

/// Test switch `SCANCRAFT_LASER_AE_PROBE=1`: the auto-exposure sends `0xb08` on every step
/// (every 0.4 s) whatever the image shows, to test control commands during a laser stream.
fn laser_ae_probe() -> bool {
    std::env::var("SCANCRAFT_LASER_AE_PROBE").is_ok_and(|v| v.trim() == "1")
}

pub(crate) fn env_u32(name: &str) -> Option<u32> {
    std::env::var(name).ok().and_then(|v| v.trim().parse().ok()).filter(|&v| v > 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_follow_revo_tables() {
        let g = laser_preset(LinePattern::Cross, ObjectType::General).unwrap();
        assert_eq!((g.gain, g.laser_luminance, g.laser_exposure_us), (1, 255, 950));
        assert_eq!(laser_preset(LinePattern::Cross, ObjectType::Dark).unwrap().gain, 3);
        assert_eq!(laser_preset(LinePattern::Single, ObjectType::Dark).unwrap().gain, 2);
        assert_eq!(laser_preset(LinePattern::Single, ObjectType::Reflective).unwrap().laser_luminance, 155);
        assert!(laser_preset(LinePattern::Cross, ObjectType::Face).is_none());
        assert_eq!(LinePattern::Cross.line_mode(), 7);
    }

    #[test]
    fn the_users_laser_exposure_is_kept_in_range_and_stops_the_automatic_one() {
        let preset = LaserExposure::for_lines(950, None);
        assert_eq!((preset.us(), preset.is_manual()), (950, false));
        let user = LaserExposure::for_lines(950, Some(50));
        assert_eq!((user.us(), user.is_manual()), (200, true), "kept in range");
        assert_eq!(preset.set_manual(1300), 1300);
        assert!(preset.is_manual());
        assert_eq!(preset.set_manual(10_000), 4000);
        assert_eq!(clamp_laser_exposure(950), 950);
    }

    #[test]
    fn line_fill_level_raises_cross_and_fixes_single() {
        use LinePattern::{Cross, Single};
        // Cross: General gain 1 (60), Dark gain 3 (6) raised to the floor; Outdoor gain 1 (149) kept.
        assert_eq!(line_fill_level(Cross, 60, None), 120);
        assert_eq!(line_fill_level(Cross, 6, None), 120);
        assert_eq!(line_fill_level(Cross, 149, None), 149);
        // Single: Revo's 38 for every preset (General 60, Outdoor 149, Dark 9).
        assert_eq!(line_fill_level(Single, 60, None), 38);
        assert_eq!(line_fill_level(Single, 149, None), 38);
        assert_eq!(line_fill_level(Single, 9, None), 38);
        // The test switch wins in both directions, capped at 255.
        assert_eq!(line_fill_level(Cross, 60, Some(40)), 40);
        assert_eq!(line_fill_level(Single, 60, Some(300)), 255);
    }

    #[test]
    fn fill_led_level_from_device_map() {
        let json = r#"{"lineGeneral":[{"brightness":60,"gain":1},{"brightness":30,"gain":2}],"lineDark":[{"brightness":19,"gain":1}]}"#;
        assert_eq!(fill_led_level(Some(json), "lineGeneral", 2), 30);
        assert_eq!(fill_led_level(Some(json), "lineDark", 1), 19);
        assert_eq!(fill_led_level(None, "lineDark", 3), 6);
        assert_eq!(fill_led_level(Some("not json"), "lineGeneral", 1), 60);
    }
}

#[cfg(test)]
mod frame_time_tests {
    #[test]
    fn laser_modes_run_at_33000_over_usb_and_at_revos_rate_over_wifi() {
        if std::env::var_os("SCANCRAFT_LASER_FRAME_US").is_some() {
            return;
        }
        assert_eq!(super::laser_frame_us(false), 33_000);
        assert_eq!(super::laser_frame_us(true), 11_000);
    }
}

/// Revo Scan's pause of a laser scan over USB HID, on the open stream (sdk.log 2026-12-08
/// 18:39:44 and 18:42:02): the trigger stop, then the laser gate closed. Frames keep coming
/// slowly while paused (484 frames in the 55 s around the pause); the UVC stream is not closed.
pub const USB_PAUSE: [&str; 2] = ["0x483", "0xb04 0"];

/// Revo's resume after [`USB_PAUSE`] (sdk.log 2026-12-08 18:40:30..34): the mode's whole laser
/// setup again (`setup`, as [`LaserLines`]'s `configure` sends it), then `0x701 1`; no
/// `close_stream_all`, no display or format CGI. The rate was back at 104.6 fps 10 s later.
pub fn usb_resume(setup: &[String]) -> Vec<String> {
    setup.iter().cloned().chain(std::iter::once("0x701 1".to_string())).collect()
}

/// How a USB laser Stop followed by Continue (or the next pass in the same mode) would go.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum UsbRestart {
    /// Keep the UVC stream open: [`USB_PAUSE`] at Stop, [`usb_resume`] at the next start.
    KeepOpen,
    /// The full stop and start the driver does today (emitters off, `close_stream_all`, the
    /// stream closed; display + format CGI and a new stream at the next start), and why.
    Full(&'static str),
}

/// Test switch `SCANCRAFT_USB_LASER_KEEP_OPEN=1` for [`usb_restart`]. Not wired into the device
/// yet (design only, report `docs/reports/2026-12-11-usb-missing-modes.md` item 7).
pub fn usb_keep_open_switch() -> bool {
    std::env::var_os("SCANCRAFT_USB_LASER_KEEP_OPEN").is_some_and(|v| v == "1")
}

/// Whether the next start may resume the open laser stream as Revo does ([`UsbRestart::KeepOpen`])
/// instead of closing and reopening it: only on USB (`!safe_during_stream`), with the switch, for
/// the same plain laser stream (Cross Lines / Single Line with Marker or Global Marker tracking;
/// Color **and Feature** run on the lines + dots stream, format 7, which always gets a full
/// restart) with the same stream spec. Revo also switches Cross -> Single on the open stream (`0x3001 9`, 18:4x); that
/// is left out until the plain resume has run live.
pub fn usb_restart(
    safe_during_stream: bool,
    switch: bool,
    open: Option<(LightSource, scancraft_driver::TrackingMode, &StreamSpec)>,
    next: (LightSource, scancraft_driver::TrackingMode, &StreamSpec),
) -> UsbRestart {
    use scancraft_driver::TrackingMode;
    if safe_during_stream {
        return UsbRestart::Full("Wi-Fi: the HTTP stream is reopened as before");
    }
    if !switch {
        return UsbRestart::Full("SCANCRAFT_USB_LASER_KEEP_OPEN is off");
    }
    let Some((light, tracking, spec)) = open else { return UsbRestart::Full("no stream is open") };
    // The plain laser stream is the IR pair of the marker modes; Color and Feature both run on
    // the lines + dots stream (format 7), which is never kept open.
    let plain = |l: LightSource, t: TrackingMode| {
        matches!(l, LightSource::CrossLines | LightSource::SingleLine) && !matches!(t, TrackingMode::Color | TrackingMode::Feature)
    };
    if !plain(light, tracking) || !plain(next.0, next.1) {
        return UsbRestart::Full("not the plain laser stream");
    }
    if light != next.0 {
        return UsbRestart::Full("another line pattern");
    }
    if (spec.output_fmt, spec.display_type, spec.width, spec.height, spec.layout) != (next.2.output_fmt, next.2.display_type, next.2.width, next.2.height, next.2.layout) {
        return UsbRestart::Full("another stream format");
    }
    UsbRestart::KeepOpen
}

#[cfg(test)]
mod usb_restart_tests {
    use super::*;
    use crate::streams::test_link::{calibration, logged};
    use scancraft_driver::TrackingMode;

    fn spec(light: LightSource) -> StreamSpec {
        LaserLines::new(light, ObjectType::General, &calibration(), None).unwrap().spec()
    }

    #[test]
    fn only_the_same_plain_laser_stream_over_usb_with_the_switch_stays_open() {
        let (cross, single) = (spec(LightSource::CrossLines), spec(LightSource::SingleLine));
        let open = Some((LightSource::CrossLines, TrackingMode::Marker, &cross));
        assert_eq!(usb_restart(false, true, open, (LightSource::CrossLines, TrackingMode::Marker, &cross)), UsbRestart::KeepOpen);
        assert_eq!(usb_restart(false, true, open, (LightSource::CrossLines, TrackingMode::GlobalMarker, &cross)), UsbRestart::KeepOpen);
        assert!(matches!(usb_restart(false, false, open, (LightSource::CrossLines, TrackingMode::Marker, &cross)), UsbRestart::Full(_)), "switch off");
        assert!(matches!(usb_restart(true, true, open, (LightSource::CrossLines, TrackingMode::Marker, &cross)), UsbRestart::Full(_)), "Wi-Fi");
        assert!(matches!(usb_restart(false, true, None, (LightSource::CrossLines, TrackingMode::Marker, &cross)), UsbRestart::Full(_)));
        assert!(matches!(usb_restart(false, true, open, (LightSource::SingleLine, TrackingMode::Marker, &single)), UsbRestart::Full(_)), "pattern change");
        assert!(matches!(usb_restart(false, true, open, (LightSource::CrossLines, TrackingMode::Color, &cross)), UsbRestart::Full(_)), "lines + dots");
        // Feature runs on the same lines + dots stream as Color, so it is never kept open either.
        assert!(matches!(usb_restart(false, true, open, (LightSource::CrossLines, TrackingMode::Feature, &cross)), UsbRestart::Full(_)), "lines + dots, Feature");
        let feature_open = Some((LightSource::CrossLines, TrackingMode::Feature, &cross));
        assert!(matches!(usb_restart(false, true, feature_open, (LightSource::CrossLines, TrackingMode::Feature, &cross)), UsbRestart::Full(_)), "Feature to Feature");
        let ff = StreamSpec { width: 640, height: 512, ..cross.clone() };
        assert!(matches!(usb_restart(false, true, open, (LightSource::CrossLines, TrackingMode::Marker, &ff)), UsbRestart::Full(_)), "format change");
    }

    /// The resume is the mode's own setup again plus `0x701 1`, with no stream close and no
    /// display / format CGI; the pause is Revo's two messages.
    #[tokio::test]
    async fn resume_is_the_setup_again_then_0x701_and_pause_is_trigger_stop_and_gate() {
        let (ctl, log) = logged(true);
        LaserLines::new(LightSource::CrossLines, ObjectType::General, &calibration(), None).unwrap().configure(&ctl).await.unwrap();
        let setup: Vec<String> = log.lock().unwrap().iter().filter(|m| !m.starts_with("cgi ")).cloned().collect();
        let resume = usb_resume(&setup);
        assert_eq!(resume.last().map(String::as_str), Some("0x701 1"));
        assert_eq!(&resume[..resume.len() - 1], &setup[..]);
        assert!(resume.iter().all(|m| !m.contains("close_stream_all") && !m.contains("set_display") && !m.contains("set_depth_output_fmt")), "{resume:?}");
        assert_eq!(resume.iter().filter(|m| *m == "0xb04 1").count(), 2, "the gate opens as in the start: {resume:?}");
        assert!(resume.iter().any(|m| m.starts_with("0x910 ")), "the frame time is sent again: {resume:?}");
        assert_eq!(USB_PAUSE, ["0x483", "0xb04 0"]);
    }
}
