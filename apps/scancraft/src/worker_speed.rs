//! How fast the scan worker works through a laser + marker stream: the whole loop of
//! `worker::scan_worker` (frame pool, serial step, previews, capture rows, updates) on a recorded
//! Cross Lines + Marker pass, fed at a chosen frame rate.
//!
//! The benchmark is an ignored test:
//!
//! ```text
//! tools/testdata/fetch.sh usb-pop4-v1
//! SCANCRAFT_USB_DATA=~/scancraft-testdata/usb-pop4-v1 \
//!   cargo test --release -p scancraft --bin scancraft worker_speed -- --ignored --nocapture
//! ```
//!
//! Env: `SCANCRAFT_BENCH_FPS` (frame rate fed, default 100), `SCANCRAFT_BENCH_LOOPS` (how often the
//! recording is fed, default 3), `SCANCRAFT_FRAME_WORKERS` / `SCANCRAFT_FRAME_WINDOW` (the frame pool,
//! as in the app). It prints the frames received / skipped for newer ones / processed from the
//! capture record, the per-frame times of the serial loop and a breakdown by stage
//! (`scancraft_core::prof`). Companion of `examples/serial_step_bench.rs`, which times the
//! pipeline's serial step alone.

use crate::capture::{CaptureLog, SessionStart};
use crate::worker::{new_tracker, scan_worker, MarkerPlan, WorkerConfig};
use scancraft_core::SensorFrame;
use std::path::Path;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::mpsc;

/// What one benchmark run counted.
#[derive(Debug, Default, Clone)]
pub struct SpeedReport {
    pub fed: u64,
    /// Frames the 32-slot device channel refused because the worker was not taking them.
    pub lost_at_channel: u64,
    pub received: u64,
    pub skipped_for_newer: u64,
    pub processed: u64,
    pub updates_with_tracking: u64,
    pub wall_s: f64,
    /// Mean time of one worker iteration without the wait for a frame, ms.
    pub iteration_mean_ms: f64,
    pub spans: Vec<(&'static str, u64, f64)>,
}

/// Decodes the recorded pass `dir` (a `pass-<n>` folder): its scan settings, the calibration, the
/// factory laser model and every frame.
pub fn load_recorded_pass(dir: &Path) -> Result<(scancraft_driver::ScanConfig, Option<scancraft_laser::metro::MetroModel>, Vec<SensorFrame>), String> {
    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(dir.join("capture.json")).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).map_err(|e| e.to_string())?;
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(dir.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).map_err(|e| e.to_string())?;
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).map_err(|e| e.to_string())?);
    let metro = cal.blue.as_ref().and_then(|b| scancraft_laser::metro::MetroModel::parse(&b.metro_extra).ok());
    let mut frames = Vec::new();
    let main = std::fs::File::open(dir.join("raw.bin")).map_err(|e| e.to_string())?;
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |f| {
        frames.push(f);
        true
    })?;
    Ok((config, metro, frames))
}

/// Feeds `frames` (`loops` times, with fresh indices and time stamps) to a scan worker at `fps`
/// and reports what it did with them. A UI consumer drains the updates at once.
pub fn run(
    config: &scancraft_driver::ScanConfig,
    metro: Option<scancraft_laser::metro::MetroModel>,
    frames: &[SensorFrame],
    loops: usize,
    fps: f64,
) -> SpeedReport {
    let worker_cfg = WorkerConfig { point_pitch_mm: config.accuracy.point_pitch_mm(), min_mm: 150.0, max_mm: 450.0, imu_to_sensor: None, laser_metro: metro, live_mask_off: None, transport: None, marker_line_pieces: false, colour_geometry_version: None, one_layer: false, hybrid_dots: Default::default(), hybrid_movement: false, wide_dots: false, dot_place: false, leave_out_still: false, still_background: false, colour_ahead: None };
    let tracker = new_tracker(&worker_cfg);
    let capture = CaptureLog::shared();
    capture.lock().unwrap().begin(SessionStart {
        scan_config: config,
        device: None,
        capabilities: None,
        settings: serde_json::json!({}),
        tracker: serde_json::json!({}),
        info: None,
        target: None,
        pass_dir: None,
        continued: false,
        seeded: false,
        live_ai: false,
        not_recorded: Some("benchmark".into()),
    });
    let live = Arc::new(crate::worker::LiveAiState::new(Arc::new(crate::ai_pack::SharedAiEngine::default())));
    let rt = tokio::runtime::Builder::new_multi_thread().worker_threads(4).enable_all().build().unwrap();
    let (frame_tx, frame_rx) = mpsc::channel(32);
    let (ui_tx, mut ui_rx) = mpsc::channel(4);
    let index_span = frames.last().map_or(0, |f| f.frame_index) + 10;
    let time_span = frames.last().map_or(0, |f| f.timestamp_ms) + 100;
    scancraft_core::prof::set_enabled(true);
    let started = Instant::now();
    let (fed, lost_at_channel, with_tracking) = rt.block_on(async {
        let worker = tokio::spawn(scan_worker(
            frame_rx,
            ui_tx,
            worker_cfg,
            config.clone(),
            tracker,
            Arc::new(AtomicBool::new(false)),
            live,
            Some((Arc::clone(&capture), 0usize)),
            MarkerPlan::default(),
        ));
        let drain = tokio::spawn(async move {
            let mut n = 0u64;
            while let Some(u) = ui_rx.recv().await {
                n += u.tracking.is_some() as u64;
            }
            n
        });
        // The device side: one frame every 1/fps, by the clock (a late send does not shift the rest).
        let period = Duration::from_secs_f64(1.0 / fps);
        let t0 = tokio::time::Instant::now();
        let mut fed = 0u64;
        let mut lost_at_channel = 0u64;
        for l in 0..loops as u64 {
            for f in frames {
                let mut f = f.clone();
                f.frame_index += l * index_span;
                f.timestamp_ms += l * time_span;
                tokio::time::sleep_until(t0 + period * fed as u32).await;
                // The driver's newest-frame hand-over never blocks the device: a full channel loses
                // the frame (counted by the driver, not by the worker).
                if frame_tx.try_send(f).is_err() {
                    lost_at_channel += 1;
                }
                fed += 1;
            }
        }
        tokio::time::sleep(Duration::from_millis(500)).await;
        drop(frame_tx);
        let _ = worker.await;
        (fed, lost_at_channel, drain.await.unwrap_or(0))
    });
    let wall_s = started.elapsed().as_secs_f64();
    scancraft_core::prof::set_enabled(false);
    let spans = scancraft_core::prof::take_report();
    let counts = capture.lock().unwrap().record.captures[0].frames.clone();
    let iteration = spans.iter().find(|s| s.0 == "worker.iteration").map_or((0, 0.0), |s| (s.1, s.2));
    SpeedReport {
        fed,
        lost_at_channel,
        received: counts.received,
        skipped_for_newer: counts.skipped_for_newer,
        processed: counts.processed,
        updates_with_tracking: with_tracking,
        wall_s,
        iteration_mean_ms: iteration.1 / iteration.0.max(1) as f64,
        spans,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[ignore = "benchmark; needs the usb-pop4-v1 test set: SCANCRAFT_USB_DATA"]
    fn worker_speed_on_a_recorded_cross_lines_marker_pass() {
        let Some(set) = std::env::var_os("SCANCRAFT_USB_DATA").map(std::path::PathBuf::from) else {
            eprintln!("SCANCRAFT_USB_DATA is not set (tools/testdata/fetch.sh usb-pop4-v1): skipped");
            return;
        };
        let get = |name: &str, default: f64| std::env::var(name).ok().and_then(|v| v.parse::<f64>().ok()).unwrap_or(default);
        let (fps, loops) = (get("SCANCRAFT_BENCH_FPS", 100.0), get("SCANCRAFT_BENCH_LOOPS", 3.0) as usize);
        let (config, metro, frames) = load_recorded_pass(&set.join("cross-marker").join("pass-2")).expect("the recorded pass");
        let r = run(&config, metro, &frames, loops, fps);
        println!(
            "fed {} frames at {fps:.0} fps in {:.1} s: received {}, lost at the channel {}, skipped for newer {}, processed {}, updates with a pose {}",
            r.fed, r.wall_s, r.received, r.lost_at_channel, r.skipped_for_newer, r.processed, r.updates_with_tracking
        );
        println!("worker iteration (without waiting for a frame): mean {:.3} ms", r.iteration_mean_ms);
        println!("{:<34} {:>8} {:>10} {:>10}", "span", "calls", "total ms", "ms/call");
        for (name, calls, ms) in &r.spans {
            println!("{name:<34} {calls:>8} {ms:>10.1} {:>10.3}", ms / (*calls).max(1) as f64);
        }
        assert!(r.received > 0 && r.processed > 0);
    }
}
