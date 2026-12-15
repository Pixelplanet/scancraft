//! ScanCraft's conformance kit against the MetroX driver, through `MetroxDriver::connect` only.
//!
//! - Always: the synthetic scanner (`metrox-sim`), every check, none skipped.
//! - With a recording (`SCANCRAFT_METROX_DATA` = a Sirgio Datum capture folder,
//!   `SCANCRAFT_METROX_CAMPARAM` = that scanner's calibration; both outside git): the same kit on
//!   the real frames, played back with their recorded timing.

use scancraft_driver::conformance::{connect_and_run, CheckOutcome, ConformanceOptions};
use scancraft_driver::{DeviceTransport, ScannerDevice, ScannerDriver};
use scancraft_driver_metrox::driver::SIM_NAME;
use scancraft_driver_metrox::MetroxDriver;
use std::path::Path;
use std::time::Duration;

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn the_simulated_metrox_passes_the_conformance_kit() {
    let transport = DeviceTransport::Virtual { name: SIM_NAME.into() };
    let report = connect_and_run(&MetroxDriver::new(), &transport, &ConformanceOptions::default()).await;
    eprintln!("{report}");
    assert!(report.is_ok(), "{report}");
    for check in &report.checks {
        assert_ne!(check.outcome, CheckOutcome::Skipped, "{} was skipped: {}", check.name, check.detail);
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_recorded_metrox_capture_passes_the_conformance_kit() {
    let (Ok(data), Ok(_)) = (std::env::var("SCANCRAFT_METROX_DATA"), std::env::var("SCANCRAFT_METROX_CAMPARAM")) else {
        eprintln!("SCANCRAFT_METROX_DATA / SCANCRAFT_METROX_CAMPARAM not set: skipped");
        return;
    };
    let transport = MetroxDriver::replay_transport(Path::new(&data));
    let options = ConformanceOptions { frame_timeout: Duration::from_secs(5), ..ConformanceOptions::default() };
    let report = connect_and_run(&MetroxDriver::new(), &transport, &options).await;
    eprintln!("{report}");
    assert!(report.is_ok(), "{report}");
}

/// The recorded frames through the driver: intrinsics from the scanner's own calibration, depth
/// in the working range, the second frame of each pair held back (pairs ~40 ms apart).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_recorded_capture_streams_through_the_driver() {
    let (Ok(data), Ok(_)) = (std::env::var("SCANCRAFT_METROX_DATA"), std::env::var("SCANCRAFT_METROX_CAMPARAM")) else {
        eprintln!("SCANCRAFT_METROX_DATA / SCANCRAFT_METROX_CAMPARAM not set: skipped");
        return;
    };
    let driver = MetroxDriver::new();
    let mut device = driver.connect(&MetroxDriver::replay_transport(Path::new(&data))).await.expect("connect");
    assert_eq!(device.info().depth_resolution, (800, 600));
    let mut frames = device.start_scan(&Default::default()).await.expect("scan starts");
    let mut times = Vec::new();
    let mut points = 0usize;
    while times.len() < 8 {
        let f = tokio::time::timeout(Duration::from_secs(5), frames.recv()).await.expect("frame in time").expect("open");
        let depth = f.depth.expect("depth");
        let k = depth.intrinsics.expect("intrinsics");
        assert!(k.fx > 500.0 && k.fx < 2000.0);
        points += depth.to_point_cloud(180.0, 400.0).points.len();
        times.push(f.timestamp_ms);
    }
    device.stop_scan().await.unwrap();
    device.disconnect().await.unwrap();
    let gaps: Vec<u64> = times.windows(2).map(|w| w[1] - w[0]).collect();
    eprintln!("recorded capture through the driver: {points} points in 8 frames, gaps {gaps:?} ms");
    assert!(gaps.iter().all(|&g| g >= 150), "second frames of pairs are held back: {gaps:?}");
    assert!(points > 1000, "the frames carry depth in the working range");
}
