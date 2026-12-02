//! Run the driver conformance kit (`scancraft_driver::conformance`) against one registered
//! driver: the simulator by default, a real scanner when you add its driver here.
//!
//! ```text
//! cargo run --release -p scancraft-driver --example conformance -- [options]
//!
//!   --driver <id>          driver to check (default: mock)
//!   --transport <spec>     virtual (default) | wifi:<ip> | usb:<vid>:<pid>[:<serial>]
//!   --frames <n>           frames the scan check requires (default: 5)
//!   --frame-timeout-ms <n> how long one frame may take (default: 5000)
//!   --op-timeout-ms <n>    how long start/stop/pause/disconnect may take (default: 10000)
//!   --skip-modes           do not start every declared light source (use this on real hardware
//!                          until you know what the emitters do)
//!   --skip-recording       do not run the recording check
//!   --record-dir <folder>  keep the recording there instead of a temporary folder
//!   --help
//!
//! Exit code: 0 = every check passed, 1 = at least one failed, 2 = usage / unknown driver.
//! ```
//!
//! Adding your driver: add its crate to `[dev-dependencies]` in
//! `crates/scancraft-driver/Cargo.toml`, import it and register it next to `MockDriver` below.
//! The kit itself is transport-agnostic; see `docs/guides/adding-a-scanner.md`.

use scancraft_driver::conformance::{connect_and_run, ConformanceOptions};
use scancraft_driver::{DeviceTransport, DriverRegistry, MockDriver};
use std::sync::Arc;
use std::time::Duration;

fn usage() -> ! {
    eprintln!(
        "usage: conformance [--driver mock] [--transport virtual|wifi:<ip>|usb:<vid>:<pid>[:<serial>]]\n\
         \x20                 [--frames N] [--frame-timeout-ms N] [--op-timeout-ms N]\n\
         \x20                 [--skip-modes] [--skip-recording] [--record-dir <folder>] [--help]"
    );
    std::process::exit(2);
}

#[tokio::main]
async fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut driver_id = "mock".to_string();
    let mut transport_spec = "virtual".to_string();
    let mut options = ConformanceOptions::default();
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

    let transport = match parse_transport(&transport_spec) {
        Ok(t) => t,
        Err(why) => {
            eprintln!("{why}");
            usage();
        }
    };

    // Register the drivers this example knows. A real driver needs one line here (and in
    // `driver_by_id`); the app registers the same way in `apps/scancraft/src/app.rs`.
    let registry = DriverRegistry::new();
    registry.register(Arc::new(MockDriver)).await;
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

fn parse_transport(spec: &str) -> Result<DeviceTransport, String> {
    if spec == "virtual" {
        return Ok(DeviceTransport::Virtual { name: "scancraft-conformance".to_string() });
    }
    if let Some(ip) = spec.strip_prefix("wifi:") {
        if ip.parse::<std::net::Ipv4Addr>().is_err() && ip.parse::<std::net::Ipv6Addr>().is_err() {
            return Err(format!("'{ip}' is not an IP address"));
        }
        return Ok(DeviceTransport::WiFi {
            ip: ip.to_string(),
            // The Revopoint POP 4's ports; a driver for another scanner uses its own.
            control_port: 80,
            data_port: 8871,
            imu_port: 9999,
        });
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
            // The driver finds its interfaces from the device descriptor; these are placeholders
            // a real connect implementation replaces.
            control_interface: 0,
            stream_endpoint: 0x81,
        });
    }
    Err(format!("unknown transport '{spec}'"))
}
