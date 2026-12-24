//! Stopping when something goes wrong: a scanner that does not answer, answers "busy" or answers
//! late, streams nobody reads any more, other programs on the scanner, Stop during a start
//! (`docs/reports/2026-12-23-audit-device.md`; every test fails on the driver of `46057e8`).

use super::*;
use crate::fake_http::{full_field_packet, FakeScanner, Fault, When, CLOSED};
use std::time::Instant;

const LIGHT_OFF: [&str; 4] = ["0x483", "0xb04 0", "0xb01 0", "0xb03 0"];

fn fake(first_frame: Duration) -> FakeScanner {
    FakeScanner::start(first_frame, Duration::from_millis(80), full_field_packet(), Vec::new())
}

fn runtime() -> tokio::runtime::Runtime {
    tokio::runtime::Builder::new_multi_thread().worker_threads(2).enable_all().build().unwrap()
}

/// A connection to `fake` as one program has it; all of one test share the lock file.
fn device(rt: &tokio::runtime::Runtime, fake: &FakeScanner) -> RevopointDevice {
    let mut dev = rt.block_on(RevopointDevice::new_wifi(&fake.addr, "D00000000B0S00E1B".into())).expect("the fake scanner connects");
    dev.lock_path = crate::scanner_lock::test_lock_path(&fake.addr);
    dev
}

fn scan(rt: &tokio::runtime::Runtime, dev: &mut RevopointDevice) -> scancraft_driver::ScanFrames {
    rt.block_on(dev.start_scan(&ScanConfig { color_texture: false, ..Default::default() })).expect("the scan starts")
}

/// The first time after `from` that the fake got `needle`.
fn first(fake: &FakeScanner, from: u64, needle: &str) -> Option<u64> {
    fake.since(from).iter().find(|e| e.what.contains(needle)).map(|e| e.ms - from)
}

/// Nothing is left of a stream: no connection, no lock, no task.
fn assert_all_ended(dev: &RevopointDevice, fake: &FakeScanner) {
    assert!(fake.wait_closed(Duration::from_secs(2)), "{}", fake.text(0));
    assert!(dev.stream_task.is_none() && dev.color_task.is_none());
    assert!(dev.lock.is_none() && !dev.lock_path.exists(), "the scanner lock is left behind");
}

/// Audit §5.3 no. 4, the start itself: the lock of a crashed ScanCraft refuses nothing.
#[test]
fn a_start_takes_the_lock_of_a_crashed_program_over() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    let mut child = std::process::Command::new(std::env::current_exe().unwrap()).arg("--list").stdout(std::process::Stdio::null()).spawn().unwrap();
    child.wait().unwrap();
    std::fs::write(&dev.lock_path, format!("ScanCraft streaming POP 4 D00000000B0S00E1B (pid {})\n", child.id())).unwrap();
    let preview = rt.block_on(dev.start_preview()).expect("the start is not refused");
    rt.block_on(dev.stop_preview()).unwrap();
    drop(preview);
    assert_all_ended(&dev, &fake);
}
