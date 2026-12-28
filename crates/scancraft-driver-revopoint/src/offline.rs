//! A recorded POP 4 scan decoded offline, the way the live driver decodes it: the calibration
//! from the files the driver downloaded (a pass's `calibration/` folder), the mode's stream
//! (`streams::for_config`), `FrameDecoder`, and the colour frame of the same instant from the RGB
//! recording. Used by the app's replay of a pass (`apps/scancraft/src/replay.rs`).
//!
//! Recordings are read in chunks, so a multi-GB recording does not have to fit into memory.

use crate::calibration::{parse_blue_files, parse_color_calibration, BLUE_FILES};
use crate::color_stream::{RgbPacketParser, MATCH_TOLERANCE_MS};
use crate::media::{FrameDecoder, PacketParser};
use crate::{DeviceCalibration, StereoCalibration};
use scancraft_core::{ColorFrame, SensorFrame};
use scancraft_driver::recording::container::RecordReader;
use scancraft_driver::{ColorPick, ScanConfig};
use std::collections::VecDeque;
use std::io::Read;
use std::sync::Arc;

/// `stream.format` of a POP 4 capture record.
pub const STREAM_FORMAT: &str = "revopoint-media-v1";

const CHUNK: usize = 4 << 20;
/// Colour frames older than this (ms) before the depth frame in hand are dropped from the window.
const STALE_MS: u64 = 1000;

/// The device calibration from its files: `camparam.yaml` (red set, required), `Prgb.bin`,
/// `Distort.bin`, `LC_RT.bin` (colour, optional) and `camparam_blue/*` (laser modes, optional).
pub fn calibration_from_files(files: &[(String, Vec<u8>)]) -> Result<DeviceCalibration, String> {
    let get = |name: &str| files.iter().find(|(n, _)| n == name).map(|(_, b)| b.as_slice());
    let yaml = get("camparam.yaml").ok_or("the calibration file camparam.yaml is missing")?;
    let yaml = std::str::from_utf8(yaml).map_err(|_| "camparam.yaml is not text".to_string())?;
    let red = StereoCalibration::parse(yaml).ok_or("camparam.yaml is missing pL/pR")?;
    let mut calibration = DeviceCalibration::new(red);
    if let (Some(p), Some(d), Some(l)) = (get("Prgb.bin"), get("Distort.bin"), get("LC_RT.bin")) {
        match parse_color_calibration(p, d, l) {
            Some(color) => calibration = calibration.with_color(color),
            None => log::warn!("the colour calibration files could not be read; colour frames have no camera"),
        }
    }
    let blue: Option<Vec<Vec<u8>>> = BLUE_FILES.iter().map(|p| get(&crate::calibration::blue_file_name(p)).map(<[u8]>::to_vec)).collect();
    if let Some(blue) = blue {
        match parse_blue_files(&blue) {
            Ok(b) => calibration = calibration.with_blue(b),
            Err(e) => log::warn!("blue calibration: {e}"),
        }
    }
    Ok(calibration)
}

/// Colour frames of the RGB recording in order, looked up by depth time stamp.
struct ColourTrack<R: Read> {
    reader: Option<R>,
    parser: RgbPacketParser,
    window: VecDeque<(u64, Vec<u8>)>,
    camera: Option<Arc<scancraft_core::ColorCamera>>,
}

impl<R: Read> ColourTrack<R> {
    /// Reads on until a packet later than `ts` + tolerance is waiting (or the recording ends).
    fn fill(&mut self, ts: u64) {
        while self.window.back().is_none_or(|(t, _)| *t <= ts + MATCH_TOLERANCE_MS) {
            match self.parser.next_packet() {
                Some(p) => {
                    if let Some((_, t)) = crate::color_stream::split_packet(&p) {
                        self.window.push_back((t as u64, p));
                    }
                }
                None => {
                    let Some(r) = self.reader.as_mut() else { return };
                    let mut buf = vec![0u8; CHUNK];
                    match r.read(&mut buf) {
                        Ok(0) | Err(_) => {
                            self.reader = None;
                        }
                        Ok(n) => self.parser.push(&buf[..n]),
                    }
                }
            }
        }
    }

    /// The colour frame for the depth frame stamped `ts`: by default the one within the live
    /// driver's tolerance, as `ColorSync` pairs them; with a logged `pick`, exactly the colour
    /// frame the live run used, or none.
    fn take(&mut self, ts: u64, pick: ColorPick) -> Option<ColorFrame> {
        let want = match pick {
            ColorPick::Frame(c) => c,
            _ => ts,
        };
        self.fill(want);
        // Colour frames long past are not needed again (live, at most eight waited for a depth frame).
        while self.window.front().is_some_and(|(t, _)| t + STALE_MS < ts.min(want)) {
            self.window.pop_front();
        }
        let i = match pick {
            ColorPick::NoColor => return None,
            ColorPick::Frame(c) => self.window.iter().position(|(t, _)| *t == c)?,
            ColorPick::Rule => self.window.iter().position(|(t, _)| t.abs_diff(ts) <= MATCH_TOLERANCE_MS)?,
        };
        let (_, packet) = self.window.remove(i)?;
        crate::color_stream::decode_packet(&packet, self.camera.as_ref()).ok()
    }
}

/// Decodes a recorded scan: `main` is the depth / IR stream (`raw.bin`), `rgb` the colour stream
/// (`raw_rgb.bin`), `config` the pass's scan settings (they choose the stream layout and the
/// mode's decoding). Frames come in recorded order through `each`; `false` stops. Returns the
/// number of frames decoded.
pub fn decode_recording<R: Read, C: Read>(
    config: &ScanConfig,
    calibration: Arc<DeviceCalibration>,
    main: R,
    rgb: Option<C>,
    each: impl FnMut(SensorFrame) -> bool,
) -> Result<usize, String> {
    decode_recording_paired(config, calibration, main, rgb, &|_| ColorPick::Rule, each)
}

/// [`decode_recording`] with the colour pairing of the live run: `pairing` gives, for the device
/// time stamp of a depth frame, the colour frame it had live (`ColorPick::Frame`), none
/// (`NoColor`), or `Rule` where nothing was logged (then the whole colour recording is paired as
/// `ColorSync` does, which can use a colour frame the live run had not yet received).
pub fn decode_recording_paired<R: Read, C: Read>(
    config: &ScanConfig,
    calibration: Arc<DeviceCalibration>,
    main: R,
    rgb: Option<C>,
    pairing: &dyn Fn(u64) -> ColorPick,
    mut each: impl FnMut(SensorFrame) -> bool,
) -> Result<usize, String> {
    // Compressed recordings (`scancraft_driver::recording::container`) are unpacked on the way;
    // plain ones (every recording before the compression) pass through unchanged.
    let mut main = RecordReader::new(main).map_err(|e| format!("reading the recording: {e}"))?;
    let rgb = rgb.map(RecordReader::new).transpose().map_err(|e| format!("reading the colour recording: {e}"))?;
    let mut stream = crate::streams::for_config(config, &calibration).map_err(|e| e.to_string())?;
    let spec = stream.spec();
    let mut decoder = FrameDecoder::new(spec.layout, spec.width, spec.height);
    let mut parser = PacketParser::default();
    let wants_colour = config.color_texture || config.tracking == scancraft_driver::TrackingMode::Color;
    let mut colour = rgb.filter(|_| wants_colour).map(|r| ColourTrack { reader: Some(r), parser: RgbPacketParser::default(), window: VecDeque::new(), camera: calibration.color.clone() });
    let mut index = 0u64;
    let mut buf = vec![0u8; CHUNK];
    let mut ended = false;
    loop {
        let Some(packet) = parser.next_packet() else {
            if ended {
                break;
            }
            match main.read(&mut buf) {
                Ok(0) => ended = true,
                Ok(n) => parser.push(&buf[..n]),
                Err(e) => return Err(format!("reading the recording: {e}")),
            }
            continue;
        };
        let decoded = match decoder.decode(&packet) {
            Ok(d) => d,
            Err(e) => {
                log::warn!("recorded frame not decoded: {e}");
                continue;
            }
        };
        let Some(mut frame) = stream.to_sensor_frame(decoded, index + 1) else { continue };
        index += 1;
        if let Some(c) = colour.as_mut() {
            frame.color = c.take(frame.timestamp_ms, pairing(frame.timestamp_ms));
        }
        if !each(frame) {
            break;
        }
    }
    Ok(index as usize)
}

/// The device time stamps of a recorded main stream, in recorded order, without decoding the
/// pictures: the in-band header of every packet ([`crate::media::peek_header`] reads the JPEG
/// trailer or the first bytes of a QuickLZ block only). A packet without a readable header is
/// left out, so the list can be shorter than the frames a full decode gives (a damaged packet,
/// a warm-up frame the mode refuses); where that matters the replay treats the count as
/// uncertain rather than guessing.
pub fn recorded_frame_times<R: Read>(main: R) -> Result<Vec<u64>, String> {
    let mut main = RecordReader::new(main).map_err(|e| format!("reading the recording: {e}"))?;
    let mut parser = PacketParser::default();
    let mut qlz = crate::quicklz::QuickLzDecompressor::new();
    let mut out = Vec::new();
    let mut buf = vec![0u8; CHUNK];
    let mut ended = false;
    loop {
        let Some(packet) = parser.next_packet() else {
            if ended {
                break;
            }
            match main.read(&mut buf) {
                Ok(0) => ended = true,
                Ok(n) => parser.push(&buf[..n]),
                Err(e) => return Err(format!("reading the recording: {e}")),
            }
            continue;
        };
        if let Some(h) = crate::media::peek_header(&packet, &mut qlz) {
            out.push(h.counter as u64);
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rgb_stream(stamps: &[u32]) -> Vec<u8> {
        let img = image::RgbImage::from_fn(16, 8, |x, y| image::Rgb([(x * 8) as u8, (y * 8) as u8, 100]));
        let mut jpeg = std::io::Cursor::new(Vec::new());
        img.write_to(&mut jpeg, image::ImageFormat::Jpeg).unwrap();
        let mut out = Vec::new();
        for ts in stamps {
            let mut payload = jpeg.get_ref().clone();
            payload.extend_from_slice(&ts.to_le_bytes());
            out.extend_from_slice(&crate::media::PACKET_MAGIC);
            out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
            out.extend_from_slice(&payload);
        }
        out
    }

    #[test]
    fn a_logged_pairing_gives_the_colour_frame_the_live_run_had_or_none() {
        // Colour frames 5 ms after each depth frame. Live, depth frame 2 got none (its colour
        // frame came too late) and depth frame 3 got the colour frame of frame 2 (older).
        let bytes = rgb_stream(&[1005, 1105, 1205, 1305]);
        let track = || ColourTrack { reader: Some(&bytes[..]), parser: RgbPacketParser::default(), window: VecDeque::new(), camera: None };
        let stamp = |f: Option<ColorFrame>| f.map(|c| c.timestamp_ms);

        // Without a log the whole recording is paired by the rule: every frame gets its own.
        let mut t = track();
        let rule: Vec<_> = [1000, 1100, 1200, 1300].map(|d| stamp(t.take(d, ColorPick::Rule))).to_vec();
        assert_eq!(rule, [Some(1005), Some(1105), Some(1205), Some(1305)]);

        // With the log: the live pairing, whatever the rule would give.
        let mut t = track();
        let logged = [
            stamp(t.take(1000, ColorPick::Frame(1005))),
            stamp(t.take(1100, ColorPick::NoColor)),
            stamp(t.take(1200, ColorPick::Frame(1105))),
            stamp(t.take(1300, ColorPick::Rule)),
        ];
        assert_eq!(logged, [Some(1005), None, Some(1105), Some(1305)]);
        // A colour frame the recording does not hold (dropped while recording) is no colour.
        assert_eq!(stamp(track().take(1000, ColorPick::Frame(1007))), None);
    }

    /// One JPEG picture with the in-band header behind it, as the scanner sends a depth packet.
    fn depth_stream(counters: &[u32]) -> Vec<u8> {
        let img = image::GrayImage::from_fn(16, 8, |x, y| image::Luma([(x * 7 + y * 3) as u8]));
        let mut jpeg = Vec::new();
        image::codecs::jpeg::JpegEncoder::new_with_quality(&mut jpeg, 90).encode_image(&img).unwrap();
        let mut out = Vec::new();
        for c in counters {
            let mut payload = jpeg.clone();
            let mut header = vec![0u8; 102];
            header[..4].copy_from_slice(b"abcd");
            header[20..24].copy_from_slice(&c.to_le_bytes());
            payload.extend_from_slice(&header);
            out.extend_from_slice(&crate::media::PACKET_MAGIC);
            out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
            out.extend_from_slice(&payload);
        }
        out
    }

    #[test]
    fn recorded_frame_times_reads_the_headers_without_decoding() {
        let mut all = depth_stream(&[1000, 1056, 1311]);
        // A packet without a readable header (no end marker, no trailer) is left out.
        let payload = [0xff, 0xd8, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        all.extend_from_slice(&crate::media::PACKET_MAGIC);
        all.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        all.extend_from_slice(&payload);
        all.extend(depth_stream(&[1367]));
        assert_eq!(recorded_frame_times(&all[..]).unwrap(), [1000, 1056, 1311, 1367]);
        // A chunked (compressed) recording reads the same.
        let mut ctx = None;
        let enc = scancraft_driver::recording::container::encode(all.clone(), true, &mut ctx);
        let mut packed = scancraft_driver::recording::container::MAGIC.to_vec();
        packed.extend(enc.header());
        packed.extend(enc.payload);
        assert_eq!(recorded_frame_times(&packed[..]).unwrap(), [1000, 1056, 1311, 1367]);
    }

    #[test]
    fn calibration_needs_camparam_and_takes_what_else_is_there() {
        assert!(calibration_from_files(&[]).is_err());
        let yaml = "%YAML:1.0
---
deviceID: \"\"
width: \"1280\"
height: \"1024\"
pL: !!opencv-matrix
   rows: 3
   cols: 4
   dt: d
   data: [ 1.4845567582803628e+03, 0., 3.4120636749267578e+02, 0., 0.,
       1.4845567582803628e+03, 4.8513208770751953e+02, 0., 0., 0., 1.,
       0. ]
pR: !!opencv-matrix
   rows: 3
   cols: 4
   dt: d
   data: [ 1.4845567582803628e+03, 0., 9.5103775787353516e+02,
       -1.7603769057400405e+05, 0., 1.4845567582803628e+03,
       4.8513208770751953e+02, 0., 0., 0., 1., 0. ]
";
        let cal = calibration_from_files(&[("camparam.yaml".into(), yaml.as_bytes().to_vec())]).unwrap();
        assert!(cal.color.is_none() && cal.blue.is_none());
        // A recording decodes with it: an empty one gives no frames.
        let n = decode_recording(&ScanConfig::default(), Arc::new(cal), &[][..], None::<&[u8]>, |_| true).unwrap();
        assert_eq!(n, 0);

        // The serial number never reaches a saved copy.
        let sn = "D00000000B0S00E1B";
        let red = crate::calibration::redact_serial(format!("%YAML:1.0
deviceID: \"{sn}\"
width: \"1280\"").as_bytes(), sn);
        let red = String::from_utf8(red).unwrap();
        assert!(!red.contains(sn) && red.contains("deviceID: \"\"") && red.contains("width"), "{red}");
        let mut metro = sn.as_bytes().to_vec();
        metro.extend_from_slice(&[0, 1, 2, 3]);
        let blanked = crate::calibration::redact_serial(&metro, sn);
        assert_eq!(&blanked[..17], "00000000000000000".as_bytes());
        assert_eq!(&blanked[17..], &[0, 1, 2, 3]);
    }
}
