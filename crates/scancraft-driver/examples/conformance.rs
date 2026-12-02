//! Run the driver conformance kit (`scancraft_driver::conformance`) against one registered
//! driver: the simulator by default, a real scanner when you add its driver here.
//!
//! ```text
//! cargo run --release -p scancraft-driver --example conformance -- [options]
//!
//!   --driver <id>          driver to check (default: mock)
//!   --transport <spec>     virtual (default) | wifi:<ip> | usb:<vid>:<pid>[:<serial>]
//!   --ports <c,d,i>        Wi-Fi control, data and IMU ports (default: the POP 4's 80, 8871,
//!                          9999; pass your device's)
//!   --usb-interface <n>    USB control interface number (default 0; pass your device's)
//!   --usb-endpoint <n>     USB stream endpoint address, decimal or 0x.. (default 0x81)
//!   --frames <n>           frames the scan check requires (default: 5)
//!   --frame-timeout-ms <n> how long one frame may take (default: 5000)
//!   --op-timeout-ms <n>    how long start/stop/pause/disconnect may take (default: 10000)
//!   --skip-modes           do not start every declared light source (use this on real hardware
//!                          until you know what the emitters do)
//!   --skip-recording       do not run the recording check
//!   --skip-check <names>   leave checks out by name (comma-separated; see CHECK_NAMES)
//!   --gentle               first real-hardware run: one start and stop after frames, no mode
//!                          switching, no stop before the first frame, no disconnect while
//!                          streaming (implies --skip-modes)
//!   --record-dir <folder>  keep the recording there instead of a temporary folder
//!   --help
//!
//! Exit code: 0 = every check passed, 1 = at least one failed, 2 = usage / unknown driver.
//! ```
//!
//! Adding your driver: add its crate to `[dev-dependencies]` in
//! `crates/scancraft-driver/Cargo.toml`, import it and register it next to `MockDriver` below.
//! The kit itself is transport-agnostic; see `docs/guides/adding-a-scanner.md`.

use scancraft_driver::conformance::{connect_and_run, ConformanceOptions, CHECK_NAMES};
use scancraft_driver::{DeviceTransport, DriverRegistry, MockDriver};
use std::sync::Arc;
use std::time::Duration;

fn usage() -> ! {
    eprintln!(
        "usage: conformance [--driver mock] [--transport virtual|wifi:<ip>|usb:<vid>:<pid>[:<serial>]]\n\
         \x20                 [--ports control,data,imu] [--usb-interface N] [--usb-endpoint N]\n\
         \x20                 [--frames N] [--frame-timeout-ms N] [--op-timeout-ms N]\n\
         \x20                 [--skip-modes] [--skip-recording] [--skip-check a,b]\n\
         \x20                 [--gentle] [--record-dir <folder>] [--help]"
    );
    std::process::exit(2);
}

#[tokio::main]
async fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut driver_id = "mock".to_string();
    let mut transport_spec = "virtual".to_string();
    // The Revopoint POP 4's defaults; a driver for another scanner passes its own.
    let mut ports = (80u16, 8871u16, 9999u16);
    let mut usb_interface = 0u8;
    let mut usb_endpoint = 0x81u8;
    let mut options = ConformanceOptions::default();
    let mut skip_checks: Vec<String> = Vec::new();
    let mut gentle = false;
    let mut record_dir = None;
    let mut i = 0;
    while i < args.len() {
        let value = |i: usize| -> String {
            args.get(i + 1).cloned().unwrap_or_else(|| usage())
        };
        match args[i].as_str() {
            "--help" | "-h" => usage(),
            "--driver" => {
                driver_id = value(i);
                i += 1;
            }
            "--transport" => {
                transport_spec = value(i);
                i += 1;
            }
            "--ports" => {
                ports = parse_ports(&value(i)).unwrap_or_else(|| usage());
                i += 1;
            }
            "--usb-interface" => {
                usb_interface = value(i).parse().unwrap_or_else(|_| usage());
                i += 1;
            }
            "--usb-endpoint" => {
                usb_endpoint = parse_usb_endpoint(&value(i)).unwrap_or_else(|| usage());
                i += 1;
            }
            "--frames" => {
                options.frames = value(i).parse().unwrap_or_else(|_| usage());
                i += 1;
            }
            "--frame-timeout-ms" => {
                options.frame_timeout = Duration::from_millis(value(i).parse().unwrap_or_else(|_| usage()));
                i += 1;
            }
            "--op-timeout-ms" => {
                options.operation_timeout = Duration::from_millis(value(i).parse().unwrap_or_else(|_| usage()));
                i += 1;
            }
            "--skip-modes" => options.check_declared_modes = false,
            "--skip-recording" => options.check_recording = false,
            "--skip-check" => {
                skip_checks.extend(
                    value(i).split(',').map(str::trim).filter(|name| !name.is_empty()).map(str::to_string),
                );
                i += 1;
            }
            "--gentle" => gentle = true,
            "--record-dir" => {
                record_dir = Some(value(i));
                i += 1;
            }
            other => {
                eprintln!("unknown option {other}");
                usage();
            }
        }
        i += 1;
    }
    options.record_dir = record_dir.map(std::path::PathBuf::from);
    if gentle {
        options.check_declared_modes = false;
        options.skip_checks.extend(ConformanceOptions::gentle().skip_checks);
    }
    for name in &skip_checks {
        if name == "connect" {
            eprintln!("connect cannot be skipped");
            usage();
        }
        if !CHECK_NAMES.contains(&name.as_str()) {
            eprintln!("unknown check '{name}' (one of: {})", CHECK_NAMES.join(", "));
            usage();
        }
    }
    options.skip_checks.extend(skip_checks);

    let transport = match parse_transport(&transport_spec, ports, usb_interface, usb_endpoint) {
        Ok(t) => t,
        Err(why) => {
            eprintln!("{why}");
            usage();
        }
    };

    // Register the drivers this example knows. A real driver needs one line here (and in
    // `driver_by_id`); the app registers the same way in `apps/scancraft/src/app.rs`.
    let registry = DriverRegistry::new();
    registry.register(Arc::new(MockDriver::new())).await;
    let Some(driver) = registry.driver(&driver_id).await else {
        eprintln!("unknown driver '{driver_id}' (this example registers: mock)");
        usage();
    };

    println!(
        "Running the conformance kit on driver '{}' over {} ...",
        driver.id(),
        transport.description()
    );
    let report = connect_and_run(&*driver, &transport, &options).await;
    println!("{report}");
    if report.is_ok() {
        println!("All checks passed.");
        std::process::exit(0);
    }
    eprintln!("{} check(s) failed.", report.failed());
    std::process::exit(1);
}

/// `control,data,imu` (all decimal), e.g. `80,8871,9999`.
fn parse_ports(spec: &str) -> Option<(u16, u16, u16)> {
    let parts: Vec<&str> = spec.split(',').map(str::trim).collect();
    if parts.len() != 3 {
        return None;
    }
    Some((parts[0].parse().ok()?, parts[1].parse().ok()?, parts[2].parse().ok()?))
}

/// Decimal (`129`) or hex (`0x81`).
fn parse_usb_endpoint(spec: &str) -> Option<u8> {
    match spec.strip_prefix("0x").or_else(|| spec.strip_prefix("0X")) {
        Some(hex) => u8::from_str_radix(hex, 16).ok(),
        None => spec.parse().ok(),
    }
}

fn parse_transport(
    spec: &str,
    ports: (u16, u16, u16),
    usb_interface: u8,
    usb_endpoint: u8,
) -> Result<DeviceTransport, String> {
    if spec == "virtual" {
        return Ok(DeviceTransport::Virtual { name: "scancraft-conformance".to_string() });
    }
    if let Some(ip) = spec.strip_prefix("wifi:") {
        if ip.parse::<std::net::Ipv4Addr>().is_err() && ip.parse::<std::net::Ipv6Addr>().is_err() {
            return Err(format!("'{ip}' is not an IP address"));
        }
        let (control_port, data_port, imu_port) = ports;
        return Ok(DeviceTransport::WiFi { ip: ip.to_string(), control_port, data_port, imu_port });
    }
    if let Some(rest) = spec.strip_prefix("usb:") {
        let parts: Vec<&str> = rest.split(':').collect();
        if parts.len() < 2 || parts.len() > 3 {
            return Err(format!("expected usb:<vid>:<pid>[:<serial>], not '{spec}'"));
        }
        let parse_id = |s: &str| u16::from_str_radix(s, 16).or_else(|_| s.parse::<u16>());
        let vid = parse_id(parts[0]).map_err(|_| format!("'{0}' is not a USB vendor id", parts[0]))?;
        let pid = parse_id(parts[1]).map_err(|_| format!("'{0}' is not a USB product id", parts[1]))?;
        return Ok(DeviceTransport::Usb {
            vid,
            pid,
            serial: parts.get(2).map(|s| s.to_string()),
            control_interface: usb_interface,
            stream_endpoint: usb_endpoint,
        });
    }
    Err(format!("unknown transport '{spec}'"))
}
