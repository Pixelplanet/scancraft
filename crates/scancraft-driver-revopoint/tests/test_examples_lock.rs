//! Every example that opens the scanner over USB takes the scanner lock first (one client at a
//! time, docs/HANDOFF.md §3): a USB shell command during another program's stream can wedge the
//! scanner's extension unit until a power cycle.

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
