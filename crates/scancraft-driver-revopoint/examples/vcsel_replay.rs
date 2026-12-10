//! Replays a VCSEL Rapid recording (Wi-Fi or USB) through the driver's own decoding
//! (`offline::decode_recording`: `FrameDecoder`, `media::slot_pairs`, `streams::Vcsel`) and the
//! app's pipeline (`pipeline_for`, host stereo, tracker). Prints per frame which slots were used,
//! the IR brightness and the geometry found, then a summary.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example vcsel_replay -- <rec.bin> <camparam.yaml> [frames]`
//!
//! `OLD=1` decodes the way the driver did before the USB layout was known (the brighter slot per
//! camera, always rectified on the host), for a before / after comparison on the same recording.

use scancraft_core::{IrImages, RgbImage, SensorFrame};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
use scancraft_driver_revopoint::media::{FrameLayout, PacketParser, FRAME_HEADER_LEN};
use scancraft_driver_revopoint::{decompress_quicklz_level1, DeviceCalibration, StereoCalibration};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};
use std::sync::Arc;

const W: usize = 640;
const H: usize = 512;

fn mean(img: &RgbImage) -> f32 {
    if img.data.is_empty() {
        return 0.0;
    }
    img.data.iter().map(|&v| v as f32).sum::<f32>() / img.data.len() as f32
}

/// The decoding before the USB layout was known: per camera the brighter slot (slot 1 / 3 on a
/// tie), rectified with the red calibration.
fn old_frames(capture: &[u8], calibration: &DeviceCalibration) -> Vec<SensorFrame> {
    let rig = calibration.red_rig(W as u32, H as u32);
    let maps = calibration.red_rectify_maps(W as u32, H as u32);
    let mut parser = PacketParser::default();
    parser.push(capture);
    let mut out = Vec::new();
    let mut slots = vec![0u8; W * H * FrameLayout::IrSlotPairs.bytes_per_pixel()];
    while let Some(packet) = parser.next_packet() {
        let Ok(n) = decompress_quicklz_level1(&packet, &mut slots) else { continue };
        if n != slots.len() {
            continue;
        }
        let counter = u32::from_le_bytes(slots[20..24].try_into().unwrap());
        slots[..FRAME_HEADER_LEN].fill(0);
        let px = W * H;
        let level = |i: usize| slots[i * px..(i + 1) * px].iter().step_by(16).map(|&v| v as u32).sum::<u32>();
        let left = if level(1) >= level(0) { 1 } else { 0 };
        let right = if level(3) >= level(2) { 3 } else { 2 };
        let gray = |i: usize| RgbImage { width: W as u32, height: H as u32, channels: 1, data: slots[i * px..(i + 1) * px].to_vec() };
        let (l, r) = match &maps {
            Some(m) => (m.rectify(&gray(left), true), m.rectify(&gray(right), false)),
            None => (gray(left), gray(right)),
        };
        let mut frame = SensorFrame::new(out.len() as u64 + 1, counter as u64);
        frame.ir = Some(IrImages { left: l, right: Some(r), rectified: true, rig: Some(rig.clone()) });
        out.push(frame);
    }
    out
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 3 {
        eprintln!("usage: vcsel_replay <rec.bin> <camparam.yaml> [frames]");
        std::process::exit(2);
    }
    let capture = scancraft_driver::recording::read_file(&args[1]).expect("recording");
    let yaml = std::fs::read_to_string(&args[2]).expect("camparam.yaml");
    let limit: usize = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(usize::MAX);
    let calibration = Arc::new(DeviceCalibration::new(StereoCalibration::parse(&yaml).expect("calibration")));
    let config = ScanConfig { light: LightSource::VcselRapid, tracking: TrackingMode::Feature, ..ScanConfig::default() };
    let old = std::env::var_os("OLD").is_some();

    let frames: Vec<SensorFrame> = if old {
        old_frames(&capture, &calibration)
    } else {
        let mut v = Vec::new();
        scancraft_driver_revopoint::offline::decode_recording(&config, calibration.clone(), capture.as_slice(), None::<&[u8]>, |f| {
            v.push(f);
            true
        })
        .expect("decode");
        v
    };

    // The same limits as `mode_check` and the app (150..600 mm, narrowed to the VCSEL range).
    let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 600.0).expect("pipeline");
    let mut tracker = Tracker::with_config(TrackerConfig::default());
    let (mut n, mut with_geometry, mut points, mut tracked, mut idle, mut lost) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut last_counter = None;
    let mut gaps = Vec::new();
    for frame in frames.into_iter().take(limit) {
        n += 1;
        if let Some(prev) = last_counter {
            gaps.push(frame.timestamp_ms.saturating_sub(prev));
        }
        last_counter = Some(frame.timestamp_ms);
        let ir = frame.ir.as_ref().expect("VCSEL frames carry the IR pair");
        let (ml, mr) = (mean(&ir.left), ir.right.as_ref().map_or(0.0, mean));
        let geometry = pipeline.depth.process(&frame);
        let got = geometry.as_ref().map_or(0, |g| g.cloud.len());
        if got > 0 {
            with_geometry += 1;
            points += got;
        }
        let state = pipeline.process(&frame, &mut tracker).map(|s| s.state);
        match state {
            Some(TrackingState::Lost) => lost += 1,
            Some(TrackingState::Idle) | None => idle += 1,
            Some(_) => tracked += 1,
        }
        println!("frame {n:3} t {:8}: IR mean L {ml:5.1} R {mr:5.1} | points {got:6} | {state:?}", frame.timestamp_ms);
    }
    gaps.sort_unstable();
    let median_gap = gaps.get(gaps.len() / 2).copied().unwrap_or(0);
    println!(
        "{}: {n} frames, geometry in {with_geometry} ({:.0} points/frame with geometry), tracked {tracked}, idle/no status {idle}, lost {lost}; median device frame gap {median_gap} ms",
        if old { "old decoding" } else { "driver decoding" },
        points as f32 / with_geometry.max(1) as f32
    );
}
