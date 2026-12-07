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
fn main() -> std::process::ExitCode {
    let _ = env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).try_init();
    if std::env::var("SCANCRAFT_USB_COMMANDS").is_ok_and(|v| v.eq_ignore_ascii_case("xu")) {
        eprintln!("usb_hid_check: SCANCRAFT_USB_COMMANDS=xu turns the HID route off; unset it");
        return std::process::ExitCode::from(2);
    }
    let _lock = match scancraft_driver_revopoint::scanner_lock::ScannerLock::try_acquire("usb_hid_check") {
        Ok(lock) => lock,
        Err(holder) => {
            eprintln!("usb_hid_check: {holder}");
            return std::process::ExitCode::from(2);
        }
    };
    // Returning (not `process::exit`) runs every destructor: the link, then the scanner lock.
    match check() {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("usb_hid_check: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

#[cfg(windows)]
fn check() -> Result<(), String> {
    use scancraft_driver_revopoint::usb::{windows, CommandSink, UsbControl};
    use std::time::{Duration, Instant};
    let link = windows::open(None).map_err(|e| format!("open the scanner over USB: {e}"))?;
    let Some(hid) = link.hid.clone() else {
        // Open it again for the reason (with one scanner plugged in, the only POP 4 HID interface).
        let why = windows::HidCommands::open(None).err().map_or("it opened on the second try".to_string(), |e| e.to_string());
        return Err(format!("the HID interface could not be opened: {why}"));
    };
    println!("HID interface open, output report {} bytes", hid.report_len);
    let shell = link.shell();
    let path = "/tmp/.hidcheck";
    let token = format!("hid-{}", std::process::id());

    // 1. One command as one report; its effect read back through the file channel.
    let t = Instant::now();
    hid.send(&format!("echo {token} > {path}")).map_err(|e| format!("HID write: {e}"))?;
    println!("report taken in {} ms", t.elapsed().as_millis());
    let deadline = Instant::now() + Duration::from_secs(3);
    loop {
        let got = shell.read_file(path).map_err(|e| format!("file channel read: {e}"))?;
        if String::from_utf8_lossy(&got).trim() == token {
            break;
        }
        if Instant::now() > deadline {
            return Err(format!("the command did not run: {path} holds {:?} after 3 s", String::from_utf8_lossy(&got)));
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    println!("command ran: {path} read back after {} ms", t.elapsed().as_millis());
    hid.send(&format!("rm -f {path}")).map_err(|e| format!("HID write: {e}"))?;
    std::thread::sleep(Duration::from_millis(300));
    let left = shell.read_file(path).map_err(|e| format!("file channel read: {e}"))?;
    println!("clean-up {}", if left.is_empty() { "ran" } else { "did NOT run" });

    // 2. A read-only CGI query through the driver's USB control, every block on HID.
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().map_err(|e| e.to_string())?;
    let ctl = scancraft_driver_revopoint::control::Control::with_transport(UsbControl::new(link.shell()), "usb");
    let t = Instant::now();
    let sn = rt.block_on(ctl.cgi("get_sn")).map_err(|e| format!("get_sn over HID: {e}"))?;
    // The serial stays out of logs and notes: only its length is printed.
    println!("get_sn over HID: {} characters in {} ms", sn.trim().len(), t.elapsed().as_millis());
    Ok(())
}
