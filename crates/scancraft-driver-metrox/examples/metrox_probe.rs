//! One-minute hardware check for a Revopoint MetroX. The scanner owner runs it once and pastes
//! the output into a pull request as evidence that the driver works on real hardware.
//!
//! It goes through the driver's public API only: discovery, connect (vendor, model, firmware,
//! transport; the calibration is read from the scanner over the UVC extension unit), the depth
//! intrinsics and scale, `start_scan` with default settings, per-frame timing, valid pixels and
//! median depth, then `stop_scan` + `disconnect`. The last lines are a summary and
//! `RESULT: PASS` or `RESULT: FAIL (<reason>)`.
//!
//! ```text
//! cargo run --release -p scancraft-driver-metrox --example metrox_probe
//! cargo run --release -p scancraft-driver-metrox --example metrox_probe -- --sim         # no hardware
//! cargo run --release -p scancraft-driver-metrox --example metrox_probe -- --replay <capture folder>
//! options: --frames N (default 30), --mode M (stream mode, default 1 = dense 800x600 depth)
//! ```
//!
//! Safety: one client at a time (close Revo Metro and Sirgio Datum first). Never Ctrl-C it while
//! it streams; it stops the scan itself. If no frame arrives, replug the scanner and run again.
//! It never prints the serial number, only whether one is present.

use scancraft_driver::{DeviceTransport, ScanConfig, ScannerDevice, ScannerDriver};
use scancraft_driver_metrox::device::MetroxOptions;
use scancraft_driver_metrox::driver::SIM_NAME;
use scancraft_driver_metrox::frame::median_depth_mm;
use scancraft_driver_metrox::MetroxDriver;
use std::time::{Duration, Instant};

fn usage() {
    println!("metrox_probe - one-minute hardware check for a Revopoint MetroX");
    println!();
    println!("Usage: metrox_probe [--frames N] [--mode M] [--sim | --replay <folder>] [-h|--help]");
    println!();
    println!("  --frames N        frames to receive (default 30)");
    println!("  --mode M          stream mode 1..=6 (default 1 = dense depth 800x600)");
    println!("  --sim             use the simulated MetroX instead of USB hardware");
    println!("  --replay <folder> replay a recorded capture folder");
    println!("  -h, --help        print this help and exit");
}

struct Args {
    frames: usize,
    mode: u8,
    sim: bool,
    replay: Option<String>,
}

fn parse_args() -> Result<Args, String> {
    let mut args = Args { frames: 30, mode: 1, sim: false, replay: None };
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let mut i = 0;
    while i < argv.len() {
        match argv[i].as_str() {
            "-h" | "--help" => {
                usage();
                std::process::exit(0);
            }
            "--frames" => {
                if i + 1 >= argv.len() {
                    return Err("--frames needs a number".into());
                }
                args.frames = argv[i + 1].parse().map_err(|_| format!("--frames: '{}' is not a number", argv[i + 1]))?;
                i += 1;
            }
            "--mode" => {
                if i + 1 >= argv.len() {
                    return Err("--mode needs a number".into());
                }
                args.mode = argv[i + 1].parse().map_err(|_| format!("--mode: '{}' is not a number", argv[i + 1]))?;
                i += 1;
            }
            "--sim" => args.sim = true,
            "--replay" => {
                if i + 1 >= argv.len() {
                    return Err("--replay needs a folder".into());
                }
                args.replay = Some(argv[i + 1].clone());
                i += 1;
            }
            other => return Err(format!("unknown argument '{other}' (see --help)")),
        }
        i += 1;
    }
    if args.sim && args.replay.is_some() {
        return Err("--sim and --replay cannot be combined".into());
    }
    Ok(args)
}

fn availability_label(a: &scancraft_driver::Availability) -> String {
    match a {
        scancraft_driver::Availability::Available => "Available".to_string(),
        scancraft_driver::Availability::NotImplemented(reason) => format!("NotImplemented({reason})"),
        scancraft_driver::Availability::Unsupported => "Unsupported".to_string(),
    }
}

#[tokio::main(flavor = "multi_thread", worker_threads = 2)]
async fn main() {
    let args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("metrox_probe: {e}");
            usage();
            std::process::exit(1);
        }
    };

    if let Err(e) = run(args).await {
        eprintln!("metrox_probe: {e}");
        std::process::exit(1);
    }
}

async fn run(args: Args) -> Result<(), String> {
    // Step 1: discovery (skipped for --sim / --replay, which never list virtual transports).
    let transport = if args.sim {
        println!("[transport] simulating MetroX ({SIM_NAME})");
        DeviceTransport::Virtual { name: SIM_NAME.to_string() }
    } else if let Some(folder) = &args.replay {
        println!("[transport] replaying capture folder '{folder}'");
        MetroxDriver::replay_transport(std::path::Path::new(folder))
    } else {
        let driver = MetroxDriver::default();
        println!("[discover] searching for MetroX over USB...");
        let found = driver.discover().await.map_err(|e| format!("discover failed: {e}"))?;
        if found.is_empty() {
            println!("[discover] no MetroX found.");
            println!("  hint: check the USB cable in a USB 3 port, install the udev rule from the crate README, and close Revo Metro / Sirgio Datum so only one client holds the scanner.");
            return Err("no MetroX discovered".into());
        }
        println!("[discover] {} MetroX found", found.len());
        let dev = &found[0];
        if dev.serial_number.is_empty() {
            println!("serial: none");
        } else {
            println!("serial: present (not shown)");
        }
        dev.selected_transport.clone()
    };

    // Step 2: connect.
    let driver = MetroxDriver { options: MetroxOptions { mode: args.mode } };
    println!("[connect] opening {}...", transport.description());
    let mut device = driver.connect(&transport).await.map_err(|e| format!("connect failed: {e}"))?;

    // Every path after connect goes through stop + disconnect below.
    let boxed = device.as_mut();
    let result = stream_and_report(boxed, args.frames).await;

    println!("[stop] stopping scan...");
    match boxed.stop_scan().await {
        Ok(()) => println!("  stop_scan: ok"),
        Err(e) => println!("  stop_scan failed: {e}"),
    }
    println!("[disconnect] closing connection...");
    match boxed.disconnect().await {
        Ok(()) => println!("clean stop"),
        Err(e) => println!("  disconnect failed: {e}"),
    }

    result?;
    Ok(())
}

async fn stream_and_report(device: &mut dyn ScannerDevice, frames_wanted: usize) -> Result<(), String> {
    // Device info.
    let info = device.info();
    println!("[info] vendor: {}", info.vendor);
    println!("[info] model: {}", info.model);
    println!("[info] firmware: {}", info.firmware_version);
    println!("[info] transport: {}", info.active_transport.description());
    println!("[info] depth resolution: {}x{}", info.depth_resolution.0, info.depth_resolution.1);
    println!(
        "[info] recommended range: {:.0}..{:.0} mm",
        info.recommended_distance_range_mm.0, info.recommended_distance_range_mm.1
    );

    // Capabilities: light / tracking / object availability.
    let caps = device.capabilities();
    for (mode, avail) in &caps.modes.light_sources {
        println!("[cap] light {:?}: {}", mode, availability_label(avail));
    }
    for (mode, avail) in &caps.modes.tracking_modes {
        println!("[cap] tracking {:?}: {}", mode, availability_label(avail));
    }
    for (obj, avail) in &caps.modes.object_types {
        println!("[cap] object {:?}: {}", obj, availability_label(avail));
    }

    // Step 3: start scan and collect frames.
    println!("[scan] starting scan with default config...");
    let mut rx = device.start_scan(&ScanConfig::default()).await.map_err(|e| format!("start_scan failed: {e}"))?;

    let first_deadline = Duration::from_secs(30);
    let further_deadline = Duration::from_secs(5);
    let start = Instant::now();
    println!("[scan] waiting for the first frame (the scanner needs 7-9 s)...");

    let mut frames_received: usize = 0;
    let mut time_to_first_frame_s: Option<f64> = None;
    let mut last_timestamp_ms: Option<u64> = None;
    let mut valid_percentages: Vec<f32> = Vec::new();
    let mut median_depths: Vec<f32> = Vec::new();
    let mut intrinsics_ok = false;

    while frames_received < frames_wanted {
        let deadline = if frames_received == 0 { first_deadline } else { further_deadline };
        match tokio::time::timeout(deadline, rx.recv()).await {
            Err(_) => {
                println!("[scan] timeout waiting for frame {} (got {}, wanted {})", frames_received + 1, frames_received, frames_wanted);
                break;
            }
            Ok(None) => {
                println!("[scan] stream ended early (got {}, wanted {})", frames_received, frames_wanted);
                break;
            }
            Ok(Some(frame)) => {
                let ts = frame.timestamp_ms;
                let gap_ms = last_timestamp_ms.map(|prev| ts.saturating_sub(prev)).unwrap_or(0);
                last_timestamp_ms = Some(ts);

                let depth = frame.depth.as_ref();
                let valid_pct = match depth {
                    Some(d) => (d.valid_pixel_count() as f32 / d.data.len() as f32) * 100.0,
                    None => 0.0,
                };
                let med_depth = depth.and_then(median_depth_mm);

                if frames_received == 0 {
                    time_to_first_frame_s = Some(start.elapsed().as_secs_f64());
                    println!("[frame] first frame arrived after {:.2} s", start.elapsed().as_secs_f64());
                    if let Some(d) = depth {
                        if let Some(k) = d.intrinsics {
                            println!(
                                "[calib] intrinsics fx={:.2} fy={:.2} cx={:.2} cy={:.2}, scale_mm={:.4}",
                                k.fx, k.fy, k.cx, k.cy, d.scale_mm
                            );
                            intrinsics_ok = true;
                        } else {
                            println!("[calib] WARNING: no intrinsics in depth map");
                        }
                    }
                }

                let med_str = med_depth.map(|m| format!("{:.1}", m)).unwrap_or("-".to_string());
                println!(
                    "[frame {:>3}] ts={} ms, gap={} ms, valid={:.1}%, median depth={}",
                    frames_received + 1, ts, gap_ms, valid_pct, med_str
                );

                valid_percentages.push(valid_pct);
                if let Some(m) = med_depth {
                    median_depths.push(m);
                }
                frames_received += 1;
            }
        }
    }

    // Step 4: summary.
    println!();
    println!("=== SUMMARY ===");
    println!("frames received: {} / {}", frames_received, frames_wanted);
    if let Some(t) = time_to_first_frame_s {
        println!("time to first frame: {:.2} s", t);
    } else {
        println!("time to first frame: (none arrived)");
    }

    let mean_fps = match time_to_first_frame_s {
        Some(t_first) if frames_received > 1 => {
            // Mean rate after the first frame.
            let elapsed_after_first = start.elapsed().as_secs_f64() - t_first;
            if elapsed_after_first > 0.0 {
                (frames_received - 1) as f64 / elapsed_after_first
            } else {
                0.0
            }
        }
        _ => 0.0,
    };
    println!("mean frame rate after first: {:.2} fps", mean_fps);

    if !valid_percentages.is_empty() {
        let mean_valid = valid_percentages.iter().sum::<f32>() / valid_percentages.len() as f32;
        let min_valid = valid_percentages.iter().cloned().fold(f32::INFINITY, f32::min);
        let max_valid = valid_percentages.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
        println!("valid pixels: mean={:.1}%, min={:.1}%, max={:.1}%", mean_valid, min_valid, max_valid);
    }

    let median_of_medians = if !median_depths.is_empty() {
        let mut sorted = median_depths.clone();
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let len = sorted.len();
        Some(if len.is_multiple_of(2) { (sorted[len / 2 - 1] + sorted[len / 2]) / 2.0 } else { sorted[len / 2] })
    } else {
        None
    };
    if let Some(m) = median_of_medians {
        println!("median of per-frame median depths: {:.1} mm", m);
    }

    // Step 5: verdict.
    let range_ok = match median_of_medians {
        Some(m) => {
            let (lo, hi) = device.info().recommended_distance_range_mm;
            m >= lo && m <= hi
        }
        None => false,
    };

    if frames_received == frames_wanted && intrinsics_ok && range_ok {
        println!("RESULT: PASS");
        Ok(())
    } else {
        let mut reasons = Vec::new();
        if frames_received < frames_wanted {
            reasons.push(format!("only {} of {} frames arrived", frames_received, frames_wanted));
        }
        if !intrinsics_ok {
            reasons.push("no intrinsics in depth maps".into());
        }
        if !range_ok {
            let (lo, hi) = device.info().recommended_distance_range_mm;
            match median_of_medians {
                Some(m) => reasons.push(format!("median depth {:.1} mm outside recommended range {:.0}..{:.0} mm", m, lo, hi)),
                None => reasons.push("no valid depth measurements".into()),
            }
        }
        println!("RESULT: FAIL ({})", reasons.join("; "));
        Err(reasons.join("; "))
    }
}
