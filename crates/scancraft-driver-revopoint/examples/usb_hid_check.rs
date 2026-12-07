//! First check of the HID command route (`src/usb/hid.rs`): opens the scanner over USB, sends one
//! harmless shell command as a Revo `TRANS_CMD` report on the HID interface, and reads its effect
//! back through the extension unit's file channel. Then one read-only CGI query (`get_sn`) through
//! the driver's USB control with every command block on HID. No stream is started, no DSP message
//! is sent, nothing under `/data` is touched; only `/tmp` (a RAM disk) is written.
//!
//! Run only while no other program uses the scanner (one client at a time, HANDOFF §3).
//!
//! `cargo run --release -p scancraft-driver-revopoint --example usb_hid_check`

#[cfg(not(windows))]
fn main() {
    eprintln!("usb_hid_check runs on Windows only");
}

#[cfg(windows)]
fn main() {
    use scancraft_driver_revopoint::usb::{windows, CommandSink, UsbControl};
    use std::time::{Duration, Instant};
    let _ = env_logger::try_init();
    let _lock = scancraft_driver_revopoint::scanner_lock::ScannerLock::try_acquire("usb_hid_check").unwrap_or_else(|holder| {
        eprintln!("usb_hid_check: {holder}");
        std::process::exit(2);
    });
    let link = windows::open(None).expect("open the scanner over USB");
    let Some(hid) = link.hid.clone() else {
        eprintln!("usb_hid_check: the HID interface could not be opened (see the log above)");
        std::process::exit(1);
    };
    println!("HID interface open, output report {} bytes", hid.report_len);
    let shell = link.shell();
    let path = "/tmp/.hidcheck";
    let token = format!("hid-{}", std::process::id());

    // 1. One command as one report; its effect read back through the file channel.
    let t = Instant::now();
    hid.send(&format!("echo {token} > {path}")).expect("HID write");
    println!("report taken in {} ms", t.elapsed().as_millis());
    let deadline = Instant::now() + Duration::from_secs(3);
    let ran = loop {
        let got = shell.read_file(path).expect("file channel read");
        if String::from_utf8_lossy(&got).trim() == token {
            break Some(t.elapsed());
        }
        if Instant::now() > deadline {
            println!("not run: {path} holds {:?} after 3 s", String::from_utf8_lossy(&got));
            break None;
        }
        std::thread::sleep(Duration::from_millis(50));
    };
    let Some(ran) = ran else { std::process::exit(1) };
    println!("command ran: {path} read back after {} ms", ran.as_millis());
    hid.send(&format!("rm -f {path}")).expect("HID write");
    std::thread::sleep(Duration::from_millis(300));
    let left = shell.read_file(path).expect("file channel read");
    println!("clean-up {}", if left.is_empty() { "ran" } else { "did NOT run" });

    // 2. A read-only CGI query through the driver's USB control, every block on HID.
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().unwrap();
    let ctl = scancraft_driver_revopoint::control::Control::with_transport(UsbControl::new(link.shell()), "usb");
    let t = Instant::now();
    match rt.block_on(ctl.cgi("get_sn")) {
        // The serial stays out of logs and notes: only its length is printed.
        Ok(sn) => println!("get_sn over HID: {} characters in {} ms", sn.trim().len(), t.elapsed().as_millis()),
        Err(e) => {
            println!("get_sn over HID failed: {e}");
            std::process::exit(1);
        }
    }
}
