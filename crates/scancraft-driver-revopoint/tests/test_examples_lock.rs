//! Every example that opens the scanner over USB directly (`usb::windows::open`) takes the scanner
//! lock first (one client at a time, docs/HANDOFF.md §3): a USB shell command during another
//! program's stream can wedge the scanner's extension unit until a power cycle. Examples that
//! connect through the driver (`RevopointDriver.connect` with `DeviceTransport::Usb`, e.g.
//! `mode_check`) are covered by `RevopointDevice::new_usb`, which takes the lock itself (test
//! `new_usb_takes_the_scanner_lock_before_opening_the_scanner` in `device.rs`); those examples must
//! therefore not hold the lock themselves while they connect, checked below.

use std::path::Path;

#[test]
fn usb_examples_take_the_scanner_lock_before_opening_the_scanner() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut checked = 0;
    for entry in std::fs::read_dir(&dir).unwrap() {
        let path = entry.unwrap().path();
        if path.extension().is_none_or(|e| e != "rs") {
            continue;
        }
        let text = std::fs::read_to_string(&path).unwrap();
        let Some(open) = text.find("windows::open(") else { continue };
        let lock = text.find("ScannerLock::try_acquire(");
        assert!(
            lock.is_some_and(|l| l < open),
            "{} opens the scanner over USB without taking the scanner lock first",
            path.file_name().unwrap().to_string_lossy()
        );
        checked += 1;
    }
    assert!(checked >= 4, "only {checked} USB examples found");
}

#[test]
fn examples_that_connect_over_usb_through_the_driver_do_not_hold_the_lock_themselves() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    for entry in std::fs::read_dir(&dir).unwrap() {
        let path = entry.unwrap().path();
        if path.extension().is_none_or(|e| e != "rs") {
            continue;
        }
        let text = std::fs::read_to_string(&path).unwrap();
        if text.contains("windows::open(") || !(text.contains("DeviceTransport::Usb") || text.contains("new_usb(")) {
            continue;
        }
        assert!(
            !text.contains("ScannerLock::"),
            "{} takes the scanner lock and then connects over USB through the driver, whose connect would refuse it",
            path.file_name().unwrap().to_string_lossy()
        );
    }
}
