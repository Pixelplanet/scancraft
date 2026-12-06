//! Live check of `scancraft_driver_revopoint::wifi`: reads the scanner's Wi-Fi settings the way
//! the app's Scanner Wi-Fi form does, and with `selftest` writes a file with every risky byte
//! (quotes, `#`, `&`, `|`, `%`, `=`, `\`, newlines, non-ASCII) to `/tmp` through the same
//! `printf` path used for the config files, then compares it. Nothing under `/data` is changed.
//!
//! Over USB (default, Windows only) or over Wi-Fi with `--wifi <ip>` (`Control::new(ip)`, the
//! HTTP path, where reqwest re-encodes some characters of a query: the selftest is the live check
//! that the pieces survive it, `docs/protocol/wifi-modes.md` §3.2).
//!
//! Network names and passwords are not printed (only whether they are set). One client at a time:
//! it takes the scanner lock and refuses while another program holds it.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example wifi_settings [-- [--wifi <ip>] [selftest]]`

use scancraft_driver_revopoint::control::Control;
use scancraft_driver_revopoint::scanner_lock::ScannerLock;
use scancraft_driver_revopoint::wifi;

#[tokio::main]
async fn main() {
    let args: Vec<String> = std::env::args().collect();
    let selftest = args.iter().any(|a| a == "selftest");
    let wifi_ip = args.windows(2).find(|w| w[0] == "--wifi").map(|w| w[1].clone());

    let _lock = match ScannerLock::try_acquire("wifi_settings") {
        Ok(lock) => lock,
        Err(holder) => {
            eprintln!("the scanner is in use by {holder}; try again when it has finished");
            std::process::exit(1);
        }
    };
    let (ctl, link) = match &wifi_ip {
        Some(ip) => (Control::new(ip).expect("HTTP client"), "Wi-Fi"),
        None => (usb_control(), "USB"),
    };
    println!("link: {link}");

    let s = match wifi::read_settings(&ctl).await {
        Ok(s) => s,
        Err(e) => {
            println!("could not read the Wi-Fi settings: {e}");
            std::process::exit(1);
        }
    };
    let set = |b: bool| if b { "set" } else { "none" };
    println!(
        "access point: {} (name {} characters, password {}, address {:?})",
        if s.access_point.enabled { "on" } else { "off" },
        s.access_point.ssid.chars().count(),
        set(s.access_point.has_password),
        s.access_point.address
    );
    println!(
        "join a network: {} (network {}, password {})",
        if s.station.enabled { "on" } else { "off" },
        if s.station.ssid.is_some() { "set" } else { "none" },
        set(s.station.has_password)
    );

    if selftest {
        let mut text = String::from("#OnOff=enable\nwpa_passphrase=a&b|c%d'e\"f\\g h #x =%27\n\u{e9}\u{4e2d}\t~`$(echo no)!*?[]{}<>;\n");
        for b in 1u8..=127 {
            if b != b'\r' {
                text.push(b as char);
            }
        }
        text.push('\n');
        let path = "/tmp/scancraft-wifi-selftest.txt";
        let t0 = std::time::Instant::now();
        match wifi::write_file(&ctl, path, &text).await {
            Ok(()) => println!("selftest over {link}: {} bytes written and read back identical in {:.1} s", text.len(), t0.elapsed().as_secs_f32()),
            Err(e) => println!("selftest over {link} FAILED: {e}"),
        }
        let _ = ctl.cgi(&scancraft_driver_revopoint::protocol::RevopointCgiEndpoints::system_cmd_query(&format!("rm -f {path} {path}.scancraft-bak"))).await;
    }
}

// After `main`, which takes the scanner lock before it calls this (test_examples_lock).
#[cfg(windows)]
fn usb_control() -> Control {
    use scancraft_driver_revopoint::usb::{windows, UsbControl, UsbShell};
    let link = windows::open(None).expect("open the scanner over USB");
    Control::with_transport(UsbControl::new(UsbShell::new(link.xu.clone())), "usb")
}

#[cfg(not(windows))]
fn usb_control() -> Control {
    eprintln!("USB works on Windows only here; use --wifi <ip>");
    std::process::exit(2);
}
