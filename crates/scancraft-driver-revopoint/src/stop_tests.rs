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

/// A connection to `fake` as one program has it; all of one test share the lock file. The serial
/// is the fake's own (test_serial), so parallel tests do not send each other's owed stops.
fn device(rt: &tokio::runtime::Runtime, fake: &FakeScanner) -> RevopointDevice {
    let mut dev = rt.block_on(RevopointDevice::new_wifi(&fake.addr, test_serial(&fake.addr))).expect("the fake scanner connects");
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
    assert!(dev.stream_task.is_none() && dev.color_task.is_none() && dev.abandoned.is_none());
    assert!(dev.lock.is_none() && !dev.lock_path.exists(), "the scanner lock is left behind");
}

/// Waits until the fake's log has taken no new note for one poll interval: every note of the
/// connect is in, so a `from` taken now starts a clean section (a fixed sleep can be outlasted
/// by a loaded machine).
fn wait_quiet(fake: &FakeScanner) {
    let t = Instant::now();
    loop {
        let seen = fake.since(0).len();
        std::thread::sleep(Duration::from_millis(5));
        if fake.since(0).len() == seen {
            return;
        }
        assert!(t.elapsed() < Duration::from_secs(20), "the fake's log never went quiet");
    }
}

/// Audit §5.3 no. 2: a stop that reached nobody said `Ok`, after 63 s, with the lasers' own
/// message first tried after 12.6 s.
#[test]
fn a_stop_nobody_answers_says_so_and_is_tried_again() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    let _frames = scan(&rt, &mut dev);
    fake.arm(When::From(0), Fault::Hangs);
    let (from, t) = (fake.now(), Instant::now());
    let e = rt.block_on(dev.stop_scan()).expect_err("nothing was answered").to_string();
    assert!(e.contains("may still be on") && e.contains("0xb04 0"), "{e}");
    assert!(t.elapsed() < Duration::from_secs(20), "{:?}", t.elapsed());
    let tried: Vec<_> = LIGHT_OFF.iter().map(|m| first(&fake, from, m).expect("sent")).collect();
    assert!(tried[1] < 2_000 && tried[3] < 4_500, "every message is tried soon: {tried:?}");
    let sent = fake.since(from);
    let close = sent.iter().position(|e| e.what == "close_stream_all").expect("sent");
    assert!(sent[close..].iter().all(|e| !e.what.contains("rk_preisp")), "close_stream_all comes last\n{}", fake.text(from));
    assert!(sent[close].open == 1, "the media stream is held until then");
    assert_all_ended(&dev, &fake);
    // It is still owed: the next stop sends it again, and then it is done.
    fake.disarm();
    let from = fake.now() + 1;
    std::thread::sleep(Duration::from_millis(5));
    rt.block_on(dev.stop_scan()).expect("answered now");
    assert!(LIGHT_OFF.iter().all(|m| fake.got(from, m)));
    let from = fake.now() + 1;
    std::thread::sleep(Duration::from_millis(5));
    rt.block_on(dev.disconnect()).unwrap();
    assert_eq!(fake.text(from), "", "nothing is owed any more");
    assert_all_ended(&dev, &fake);
}

/// Audit §5.3 no. 2 again: the scanner answers, but refuses; and the PC's own network is gone.
#[test]
fn a_refused_or_failed_stop_is_not_reported_as_done() {
    for fault in [Fault::Refused, Fault::Fails, Fault::Busy] {
        let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
        let mut dev = device(&rt, &fake);
        let _frames = scan(&rt, &mut dev);
        fake.arm(When::Matching("rk_preisp".into()), fault);
        let t = Instant::now();
        let e = rt.block_on(dev.stop_preview()).expect_err("no message was accepted").to_string();
        assert!(e.contains("may still be on"), "{fault:?}: {e}");
        assert!(t.elapsed() < Duration::from_secs(12), "{fault:?}: {:?}", t.elapsed());
        assert_all_ended(&dev, &fake);
    }
}

/// One message that fails once, and a scanner that is busy for some seconds, do not make a stop
/// fail; a connection that did not get its stop through is made up for by the next one.
#[test]
fn a_stop_gets_through_a_short_fault() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    for (when, fault) in [(When::Nth(1), Fault::Fails), (When::Nth(1), Fault::Busy), (When::Nth(1), Fault::Hangs), (When::Nth(4), Fault::Busy)] {
        let _frames = scan(&rt, &mut dev);
        fake.arm(when.clone(), fault);
        rt.block_on(dev.stop_scan()).unwrap_or_else(|e| panic!("{when:?} {fault:?}: {e}"));
        assert_all_ended(&dev, &fake);
    }
    let _frames = scan(&rt, &mut dev);
    fake.arm(When::From(0), Fault::Busy);
    std::thread::scope(|s| {
        s.spawn(|| {
            std::thread::sleep(Duration::from_secs(4));
            fake.disarm();
        });
        rt.block_on(dev.stop_scan()).expect("busy for 4 s only");
    });
    let _frames = scan(&rt, &mut dev);
    fake.arm(When::From(0), Fault::Fails);
    rt.block_on(dev.disconnect()).expect_err("not answered");
    drop(dev);
    fake.disarm();
    let from = fake.now() + 1;
    std::thread::sleep(Duration::from_millis(5));
    drop(device(&rt, &fake));
    assert!(LIGHT_OFF.iter().all(|m| fake.got(from, m)) && fake.got(from, "close_stream_all"), "the new connection switches the light off\n{}", fake.text(from));
    let from = fake.now() + 1;
    std::thread::sleep(Duration::from_millis(5));
    drop(device(&rt, &fake));
    assert!(!fake.got(from, "rk_preisp"), "once is enough");
}

/// Audit §5.3 no. 5: an idle connection's Disconnect sent the stop sequence into the stream of
/// another program, over USB as well.
#[test]
fn an_idle_connection_leaves_another_programs_stream_alone() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut a = device(&rt, &fake);
    let _frames = scan(&rt, &mut a);
    let mut b = device(&rt, &fake);
    std::thread::sleep(Duration::from_millis(20));
    let from = fake.now();
    rt.block_on(b.start_scan(&ScanConfig::default())).err().expect("the scanner is in use");
    rt.block_on(b.stop_scan()).unwrap();
    rt.block_on(b.stop_preview()).unwrap();
    rt.block_on(b.disconnect()).unwrap();
    assert_eq!(fake.text(from), "", "nothing may be sent into a's stream");
    // The same over the USB link, where a query during a stream can wedge the scanner.
    let xu = crate::usb::fake::FakeXu::new();
    xu.answer_all(r#"{"result":0,"return":0}"#, fake.noter());
    b.ctl = Control::with_transport(crate::usb::UsbControl::new(crate::usb::UsbShell::with_piece_delay(xu, Duration::ZERO)), "usb");
    b.info.active_transport = DeviceTransport::Usb { vid: 0, pid: 0, serial: None, control_interface: 0, stream_endpoint: 0 };
    rt.block_on(b.disconnect()).unwrap();
    assert_eq!(fake.text(from), "", "nothing over USB either");
    // An unconfirmed stop of its own is not sent into it either; the stop stays owed and the
    // call says so (second review, finding 8: an Ok cleared the app's warning).
    b.stop_owed.store(true, Ordering::SeqCst);
    let e = rt.block_on(b.disconnect()).expect_err("the owed stop could not be sent").to_string();
    assert!(e.contains("unconfirmed") && e.contains("holds the scanner"), "{e}");
    assert_eq!(fake.text(from), "");
    assert!(b.stop_owed.load(Ordering::SeqCst), "the stop stays owed for the next try");
    // a's own stop ends its stream, and only the first of a's calls sends it.
    rt.block_on(a.stop_scan()).unwrap();
    assert!(LIGHT_OFF.iter().all(|m| fake.got(from, m)));
    std::thread::sleep(Duration::from_millis(5));
    let from = fake.now();
    rt.block_on(a.stop_preview()).unwrap();
    rt.block_on(a.disconnect()).unwrap();
    assert!(!fake.got(from, "rk_preisp") && !fake.got(from, "close_stream_all"), "{}", fake.text(from));
    assert_all_ended(&a, &fake);
}

/// Audit §5.3 no. 6: the driver closed the live stream itself, 0.2 s after its frames were not
/// taken any more, and with a Stop at that moment before `close_stream_all`.
#[test]
fn a_stream_nobody_reads_goes_on_until_its_stop() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    for wait in [Duration::from_millis(1200), Duration::ZERO] {
        let mut frames = scan(&rt, &mut dev);
        assert!(rt.block_on(frames.recv()).is_some(), "frames arrive");
        let from = fake.now();
        drop(frames);
        std::thread::sleep(wait);
        rt.block_on(dev.stop_scan()).unwrap();
        assert!(fake.wait_closed(Duration::from_secs(2)));
        let (close, cut) = (first(&fake, from, "close_stream_all").unwrap(), first(&fake, from, CLOSED).unwrap());
        assert!(cut >= close, "the stream was closed before its stop\n{}", fake.text(from));
        assert_all_ended(&dev, &fake);
    }
}

/// ... and when no stop comes, it is ended properly after a while, and the scanner is let go.
#[test]
fn a_stream_nobody_reads_or_stops_is_ended_by_the_driver() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    dev.abandoned_wait = Duration::from_millis(700);
    let frames = scan(&rt, &mut dev);
    let from = fake.now();
    drop(frames);
    assert!(fake.wait_closed(Duration::from_secs(5)), "{}", fake.text(from));
    let (off, close, cut) = (first(&fake, from, "0xb04 0").unwrap(), first(&fake, from, "close_stream_all").unwrap(), first(&fake, from, CLOSED).unwrap());
    assert!(off >= 700 && off < close && close <= cut, "{}", fake.text(from));
    let t = Instant::now();
    while dev.lock_path.exists() {
        assert!(t.elapsed() < Duration::from_secs(2), "the scanner lock is let go");
        std::thread::sleep(Duration::from_millis(10));
    }
    // The stop that comes late finds nothing to do, and the next start is an ordinary one.
    std::thread::sleep(Duration::from_millis(50));
    let from = fake.now();
    rt.block_on(dev.stop_scan()).unwrap();
    assert_eq!(fake.text(from), "");
    assert_all_ended(&dev, &fake);
    let _frames = scan(&rt, &mut dev);
    rt.block_on(dev.stop_scan()).unwrap();
    assert_all_ended(&dev, &fake);
    // A stop at the very moment the driver ends the stream waits for it.
    let frames = scan(&rt, &mut dev);
    let from = fake.now();
    drop(frames);
    while !fake.got(from, "0x483") {
        std::thread::sleep(Duration::from_millis(2));
    }
    rt.block_on(dev.stop_scan()).unwrap();
    assert_eq!(fake.since(from).iter().filter(|e| e.what.contains("0xb04 0")).count(), 1, "one stop sequence\n{}", fake.text(from));
    assert_all_ended(&dev, &fake);
}

/// Second review, finding 11: a `close_stream_all` that did not get through was only in the
/// log; the stop said Ok and the app cleared its warning. Now the stop says so, the close
/// stays owed, and the next stop sends it again.
#[test]
fn a_close_stream_all_that_fails_is_not_reported_as_done() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    let _frames = scan(&rt, &mut dev);
    // Only close_stream_all fails; every light message gets through.
    fake.arm(When::Matching("close_stream_all".into()), Fault::Fails);
    let from = fake.now();
    let e = rt.block_on(dev.stop_scan()).expect_err("the close did not get through").to_string();
    assert!(e.contains("close_stream_all"), "{e}");
    assert!(LIGHT_OFF.iter().all(|m| fake.got(from, m)), "the light messages went out:\n{}", fake.text(from));
    assert!(dev.stop_owed.load(Ordering::SeqCst), "the close stays owed");
    // The next stop (the fault gone) sends the close again and is done.
    fake.disarm();
    rt.block_on(dev.stop_scan()).expect("the owed close goes out now");
    assert!(!dev.stop_owed.load(Ordering::SeqCst));
    assert_all_ended(&dev, &fake);
}

/// Another program holds the scanner: its lock names a live process. The test's own process id
/// stands in for it (a first line `(pid N)` without the JSON owner line counts as a living
/// holder, scanner_lock.rs `held`); plain Windows has no `sleep` to spawn.
fn foreign_holder(dev: &RevopointDevice) {
    std::fs::write(&dev.lock_path, format!("Revo Scan streaming POP 4 (pid {})\n", std::process::id())).unwrap();
}

/// Second review, finding 8: an owed stop that another program's lock keeps from being sent
/// returned `Ok`, so the app cleared its "light may still be on" warning. Now it is an error
/// and the stop stays owed.
#[test]
fn an_owed_stop_another_programs_lock_holds_back_is_an_error() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    foreign_holder(&dev);
    dev.stop_owed.store(true, Ordering::SeqCst);
    wait_quiet(&fake);
    let from = fake.now();
    let e = rt.block_on(dev.stop_scan()).expect_err("the lock holder keeps the stop back").to_string();
    assert!(e.contains("unconfirmed"), "{e}");
    assert_eq!(fake.text(from), "", "nothing is sent into the other program's stream:\n{}", fake.text(from));
    assert!(dev.stop_owed.load(Ordering::SeqCst), "the stop stays owed");
    // The lock holder goes away: the next stop sends the owed sequence.
    std::fs::remove_file(&dev.lock_path).unwrap();
    rt.block_on(dev.stop_scan()).expect("the owed stop goes out now");
    assert!(LIGHT_OFF.iter().all(|m| fake.got(from, m)), "{}", fake.text(from));
    assert!(!dev.stop_owed.load(Ordering::SeqCst));
}

/// Warnings review, scanner-4: the list of unconfirmed stops was keyed by the control link's
/// address, so a reconnect to the same scanner under another address name (or over USB, whose
/// label is 'usb' for every scanner) found nothing owed, sent no stop and let the app clear its
/// "light may still be on" warning. Now the list is keyed by the serial number both links read
/// from the scanner: the reconnect finds the stop owed, and another program's lock keeps it from
/// being sent — it stays owed, and the app keeps its warning.
#[test]
fn a_reconnect_under_another_address_keeps_the_owed_stop() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    let _frames = scan(&rt, &mut dev);
    fake.arm(When::From(0), Fault::Busy);
    rt.block_on(dev.stop_scan()).expect_err("the stop does not get through");
    assert!(dev.stop_owed.load(Ordering::SeqCst), "the stop is owed");
    rt.block_on(dev.disconnect()).expect_err("the disconnect's own stop does not get through either");
    fake.disarm();
    let serial = dev.info.serial_number.clone();
    drop(dev);
    // The same scanner answers under another address name (localhost for 127.0.0.1), and another
    // program holds the scanner lock: the connect must still find the stop owed and try to send
    // it; refused by the lock, it stays owed (the app keeps its warning).
    let other = fake.addr.replacen("127.0.0.1", "localhost", 1);
    assert_ne!(other, fake.addr);
    std::fs::write(crate::scanner_lock::test_lock_path(&serial), format!("Revo Scan streaming POP 4 (pid {})\n", std::process::id())).unwrap();
    let mut dev2 = rt.block_on(RevopointDevice::new_wifi(&other, serial.clone())).expect("the same scanner under another name");
    dev2.lock_path = crate::scanner_lock::test_lock_path(&serial);
    assert!(dev2.stop_owed.load(Ordering::SeqCst), "the reconnect finds the stop owed (keyed by serial, not by address)");
    wait_quiet(&fake);
    let from = fake.now();
    let e = rt.block_on(dev2.stop_preview()).expect_err("the lock holder keeps the stop back").to_string();
    assert!(e.contains("unconfirmed"), "{e}");
    assert!(dev2.stop_owed.load(Ordering::SeqCst), "the stop stays owed");
    assert_eq!(fake.text(from), "", "nothing is sent into the other program's stream:\n{}", fake.text(from));
    // The lock holder goes away: the next stop sends the owed sequence and the warning can end.
    std::fs::remove_file(&dev2.lock_path).unwrap();
    rt.block_on(dev2.stop_preview()).expect("the owed stop goes out now");
    assert!(LIGHT_OFF.iter().all(|m| fake.got(from, m)), "{}", fake.text(from));
    assert!(!dev2.stop_owed.load(Ordering::SeqCst));
}

/// Second review, finding 9: after the driver ended an abandoned stream itself (which lets go
/// of the scanner lock), a USB restart sent the reboot without the lock — the lock restart had
/// taken was cleared by ending the stream. Now the lock is taken after the stop, and the reboot
/// goes out with it held.
#[test]
fn a_usb_restart_after_an_abandoned_stream_takes_the_lock_first() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    dev.abandoned_wait = Duration::from_millis(700);
    // An idle USB connection (shell commands over the extension unit decide the lock).
    dev.info.active_transport = DeviceTransport::Usb { vid: 0, pid: 0, serial: None, control_interface: 0, stream_endpoint: 0 };
    // A stream nobody reads: the driver ends it itself and lets go of the scanner lock.
    let frames = scan(&rt, &mut dev);
    drop(frames);
    assert!(fake.wait_closed(Duration::from_secs(5)), "{}", fake.text(0));
    let t = Instant::now();
    while dev.lock_path.exists() {
        assert!(t.elapsed() < Duration::from_secs(5), "the scanner lock is let go");
        std::thread::sleep(Duration::from_millis(10));
    }
    // Another program holds the scanner now. The restart must refuse rather than send the
    // reboot without the lock (the old code still held the released lock's handle, took none,
    // and sent the reboot).
    foreign_holder(&dev);
    let from = fake.now();
    let e = rt.block_on(dev.restart()).expect_err("another program holds the scanner").to_string();
    assert!(e.contains("restart the scanner over USB"), "{e}");
    assert!(!fake.got(from, "=reboot"), "the reboot went out without the lock:\n{}", fake.text(from));
    std::fs::remove_file(&dev.lock_path).unwrap();
    // With the lock free, the restart takes it and sends the reboot.
    rt.block_on(dev.restart()).expect("the restart goes out with the lock");
    assert!(fake.got(from, "=reboot"), "{}", fake.text(from));
    assert!(!dev.lock_path.exists(), "the lock is let go after the reboot");
}

/// Warnings review, scanner-8: over USB a refused write of the reboot command reached
/// `reboot_now` as `DriverError::Io`, and the arm that counts a broken connection after the
/// send as success reported the restart as done — `restart` marked the owed stop confirmed
/// and returned Ok, so the app said the scanner is restarting and cleared its warning
/// although the scanner runs on. Now the USB transport sends the reboot write-only: a
/// refused write is an error, and the owed stop stays owed.
#[test]
fn a_usb_restart_whose_reboot_write_is_refused_keeps_the_owed_stop() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    // USB control over a fake extension unit. Every answer is "busy" except the sync, so the
    // stop sequence inside the restart cannot complete (close_stream_all stays busy) and the
    // stop is still owed when the reboot is sent.
    let xu = crate::usb::fake::FakeXu::new();
    xu.answer_all("503 Service Unavailable ----please wait", fake.noter());
    xu.set_answer("system_cmd=sync", r#"{"result":0,"return":0}"#);
    dev.ctl = Control::with_transport(crate::usb::UsbControl::new(crate::usb::UsbShell::with_piece_delay(xu.clone(), Duration::ZERO)), "usb");
    dev.info.active_transport = DeviceTransport::Usb { vid: 0, pid: 0, serial: None, control_interface: 0, stream_endpoint: 0 };
    dev.stop_owed.store(true, Ordering::SeqCst);
    // The write of the reboot command is refused; the sync before it goes through.
    xu.arm(When::Matching("reboot".into()), Fault::Fails);
    let e = rt.block_on(dev.restart()).expect_err("the reboot write was refused").to_string();
    assert!(dev.stop_owed.load(Ordering::SeqCst), "the owed stop stays owed: {e}");
    // The stop is still owed and can still be sent: with the fault gone and the scanner
    // answering, the next stop sends the sequence and is done.
    xu.disarm();
    xu.answer_all(r#"{"result":0,"return":0}"#, fake.noter());
    let from = fake.now();
    rt.block_on(dev.stop_preview()).expect("the owed stop goes out now");
    assert!(LIGHT_OFF.iter().all(|m| fake.got(from, m)), "{}", fake.text(from));
    assert!(!dev.stop_owed.load(Ordering::SeqCst));
}

/// Audit §5.3 no. 7: "the scanner is restarting" although no command reached it.
#[test]
fn a_restart_that_reached_nobody_is_an_error() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    for (when, fault) in [
        (When::From(0), Fault::Fails),
        (When::From(0), Fault::Busy),
        (When::Matching("=reboot".into()), Fault::Busy),
        (When::Matching("=sync".into()), Fault::Hangs),
    ] {
        fake.arm(when.clone(), fault);
        let t = Instant::now();
        rt.block_on(dev.restart()).err().unwrap_or_else(|| panic!("{when:?} {fault:?} is no restart"));
        assert!(t.elapsed() < Duration::from_secs(20), "{when:?} {fault:?}: {:?}", t.elapsed());
        assert_all_ended(&dev, &fake);
    }
    // The connection goes away while the scanner restarts: that is a restart.
    for fault in [Fault::Fails, Fault::Hangs] {
        fake.arm(When::Matching("=reboot".into()), fault);
        rt.block_on(dev.restart()).unwrap_or_else(|e| panic!("{fault:?}: {e}"));
    }
    // During a stream: its stop first, and the lock held until the command is out.
    fake.disarm();
    let _frames = scan(&rt, &mut dev);
    let from = fake.now();
    rt.block_on(dev.restart()).unwrap();
    assert!(first(&fake, from, "close_stream_all").unwrap() <= first(&fake, from, "=sync").unwrap());
    assert_all_ended(&dev, &fake);
}

/// Audit §5.3 no. 8: Stop during a start was acted on only after the light had come on.
#[test]
fn a_start_that_is_called_off_does_not_light_the_scanner_up() {
    let (fake, rt) = (fake(Duration::from_millis(1500)), runtime());
    let mut dev = device(&rt, &fake);
    // Starts a scan and calls it off once the fake has got `at` (at once for "").
    let start = |dev: &mut RevopointDevice, at: &str| {
        let cancel = Arc::new(AtomicBool::new(at.is_empty()));
        dev.set_start_cancel(Some(cancel.clone()));
        std::thread::sleep(Duration::from_millis(5));
        let from = fake.now();
        std::thread::scope(|s| {
            s.spawn(|| {
                while !fake.got(from, at) && !cancel.load(Ordering::SeqCst) {
                    std::thread::sleep(Duration::from_millis(2));
                }
                cancel.store(true, Ordering::SeqCst);
            });
            rt.block_on(dev.start_scan(&ScanConfig { color_texture: false, ..Default::default() })).err().expect("called off");
        });
        from
    };
    // Before anything is sent: nothing is.
    let from = start(&mut dev, "");
    assert_eq!(fake.text(from), "");
    // While the first frame is waited for.
    let from = start(&mut dev, "set_trigger_mode");
    assert!(!fake.got(from, "0xb04 1") && LIGHT_OFF.iter().all(|m| fake.got(from, m)), "{}", fake.text(from));
    assert!(fake.wait_closed(Duration::from_secs(2)));
    assert_all_ended(&dev, &fake);
    // While the mode is set up: the message for the light is not sent any more.
    let from = start(&mut dev, "0x911");
    assert!(!fake.got(from, "0xb04 1") && LIGHT_OFF.iter().all(|m| fake.got(from, m)), "{}", fake.text(from));
    assert!(fake.wait_closed(Duration::from_secs(2)));
    assert_all_ended(&dev, &fake);
    // Before the media stream is opened: only the format is set, no stream and no light.
    let from = start(&mut dev, "set_depth_output_fmt");
    assert!(!fake.got(from, crate::fake_http::OPEN) && !fake.got(from, "0xb04"), "{}", fake.text(from));
    assert_all_ended(&dev, &fake);
    // The flag was for those starts only.
    let _frames = scan(&rt, &mut dev);
    rt.block_on(dev.stop_scan()).unwrap();
    assert_all_ended(&dev, &fake);
}

/// Second review, finding 7, first half: a start called off at the very beginning used to
/// return before ending a stream that was still open, leaving the preview lit, although
/// `set_start_cancel` promises the light off. Now the open stream is ended first (its stop
/// sequence), and only then the start returns its error.
#[test]
fn a_start_called_off_at_the_beginning_ends_the_open_preview() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    let _preview = rt.block_on(dev.start_preview()).expect("the preview starts");
    assert!(fake.open() >= 1, "the preview stream is open");
    // The next start is called off before it sends anything of its own.
    let cancel = Arc::new(AtomicBool::new(true));
    dev.set_start_cancel(Some(cancel));
    let from = fake.now();
    let err = rt.block_on(dev.start_scan(&ScanConfig::default())).expect_err("called off").to_string();
    assert!(err.contains("the start was stopped"), "{err}");
    // The preview's light is off: the stop sequence went out, and the stream is closed.
    assert!(LIGHT_OFF.iter().all(|m| fake.got(from, m)), "the open preview was left lit:\n{}", fake.text(from));
    assert!(fake.got(from, "close_stream_all"), "{}", fake.text(from));
    assert!(fake.wait_closed(Duration::from_secs(2)), "{}", fake.text(from));
    assert_all_ended(&dev, &fake);
    // The flag was taken: without a new one the start after it runs through.
    let _frames = scan(&rt, &mut dev);
    rt.block_on(dev.stop_scan()).unwrap();
    assert_all_ended(&dev, &fake);
}

/// Second review, finding 7, second half: a start refused early (here: a mode the scanner does
/// not have) used to leave the cancel flag set, so the next start was called off at once,
/// although `set_start_cancel` says a start takes the flag.
#[test]
fn a_start_refused_early_takes_the_cancel_flag_with_it() {
    let (fake, rt) = (fake(Duration::from_millis(10)), runtime());
    let mut dev = device(&rt, &fake);
    // Stop pressed while the start was still being asked for: the flag is set. ParallelLines has
    // no POP 4 stream, so the capability check refuses the start before anything is sent; the
    // flag set for it must not call off the next start.
    let cancel = Arc::new(AtomicBool::new(true));
    dev.set_start_cancel(Some(cancel));
    wait_quiet(&fake);
    let from = fake.now();
    let refused = rt.block_on(dev.start_scan(&ScanConfig { light: LightSource::ParallelLines, ..Default::default() }));
    assert!(refused.is_err(), "ParallelLines is not a POP 4 mode");
    assert_eq!(fake.text(from), "", "a refused start sends nothing:\n{}", fake.text(from));
    // The next start runs through, without a new flag (the refused start took it).
    let _frames = scan(&rt, &mut dev);
    rt.block_on(dev.stop_scan()).unwrap();
    assert_all_ended(&dev, &fake);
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
