//! The requests of a normal start and stop, for every mode over Wi-Fi and the (fake) USB link,
//! against `tests/fixtures/request_sequences.txt` (recorded with the driver of commit `46057e8`;
//! the Cross Lines + Feature cases were added on 2026-12-27, every older section unchanged but
//! for its times; Hybrid HD + Feature with colour takes Color's start since 2026-12-30, for the white
//! lamp, live check open). Their order, content and spacing were found by hard work on the real device
//! (`docs/protocol/device-internals.md` §3): a change here needs a live check, not a new recording.
//!
//! `SCANCRAFT_SEQUENCES=<file>` writes what this driver sends to `<file>` instead of comparing;
//! `SCANCRAFT_SEQUENCE_TOLERANCE_MS=<n>` compares the times that closely (a quiet machine).

use super::*;
use crate::fake_http::{jpeg_like_packet, Entry, FakeScanner};
use crate::usb::fake::{FakeHid, FakeXu};
use std::collections::HashMap;
use std::time::Instant;

const RECORDED: &str = include_str!("../tests/fixtures/request_sequences.txt");

/// (light, tracking, colour texture): every pair the POP 4 scans in, as the app starts it.
fn cases() -> Vec<(LightSource, TrackingMode, bool)> {
    let modes = crate::modes::pop4_modes();
    let mut out = Vec::new();
    for light in LightSource::ALL {
        for tracking in TrackingMode::ALL {
            if modes.can_scan(light, tracking, ObjectType::General) {
                out.extend([(light, tracking, false), (light, tracking, true)]);
            }
        }
    }
    assert!(out.len() >= 26, "{out:?}");
    out
}

/// The connected device on `fake`, with a colour calibration; over `usb` its control link is the
/// USB shell on a fake extension unit and HID interface (the media stream stays the fake's).
fn device(rt: &tokio::runtime::Runtime, fake: &FakeScanner, usb: bool) -> RevopointDevice {
    let mut dev = rt.block_on(RevopointDevice::new_wifi(&fake.addr, test_serial(&fake.addr))).expect("the fake scanner connects");
    let mut calibration = Arc::into_inner(streams::test_link::calibration()).unwrap();
    calibration.color = Some(Arc::new(scancraft_core::ColorCamera {
        width: 640,
        height: 480,
        intrinsics: PinholeIntrinsics { fx: 600.0, fy: 600.0, cx: 320.0, cy: 240.0 },
        distortion: [0.0; 5],
        rotation: Mat3::IDENTITY,
        translation: Vec3::ZERO,
    }));
    dev.calibration = Arc::new(calibration);
    dev.capabilities.has_rgb_camera = true;
    if usb {
        let xu = FakeXu::new();
        xu.answer_all(r#"{"result":0,"return":0}"#, fake.noter());
        let shell = crate::usb::UsbShell::with_piece_delay(xu.clone(), Duration::ZERO).with_commands(Arc::new(FakeHid(xu)));
        dev.ctl = Control::with_transport(crate::usb::UsbControl::new(shell), "usb");
        dev.capabilities.modes = crate::modes::pop4_modes_usb_for(true);
        dev.capabilities.color_off = color_off(false);
        dev.info.active_transport = DeviceTransport::Usb { vid: 0, pid: 0, serial: None, control_interface: 0, stream_endpoint: 0 };
    }
    dev
}

/// One colour frame as the scanner sends it: a JPEG and its u32 time stamp.
fn color_packet() -> Vec<u8> {
    let mut out = std::io::Cursor::new(Vec::new());
    image::RgbImage::from_pixel(32, 16, image::Rgb([90, 100, 110])).write_to(&mut out, image::ImageFormat::Jpeg).unwrap();
    let mut packet = out.into_inner();
    packet.extend_from_slice(&1000u32.to_le_bytes());
    packet
}

/// What one call sent: (ms since the call or the request before it, request).
type Sent = Vec<(u64, String)>;

fn sent(entries: Vec<Entry>, from: u64) -> Sent {
    let mut last = from;
    let mut lines: Sent = entries
        .into_iter()
        .map(|e| {
            let gap = e.ms - last;
            last = e.ms;
            (gap, format!("[{}] {}", e.open, e.what))
        })
        .collect();
    order_ends(&mut lines);
    lines
}

/// The fake sees the ends of two streams in either order, and sometimes some milliseconds late,
/// behind the first requests of the start that follows at once. Those within 50 ms go right
/// behind the `close_stream_all` that was sent while the streams were open, in the order of their
/// names, and the counts of open streams follow.
fn order_ends(lines: &mut Sent) {
    let split = |line: &str| line[1..].split_once("] ").map(|(n, what)| (n.parse::<usize>().unwrap(), what.to_string())).unwrap();
    let Some(at) = lines.iter().position(|l| split(&l.1).1 == "close_stream_all" && split(&l.1).0 > 0) else { return };
    let open = split(&lines[at].1).0;
    let mut after = 0;
    let near = lines[at + 1..].iter().take_while(|l| (after += l.0, after <= 50).1).count();
    let near = &mut lines[at + 1..at + 1 + near];
    let (mut ends, others): (Vec<String>, Vec<String>) = near.iter().map(|l| split(&l.1).1).partition(|w| w.starts_with(crate::fake_http::CLOSED));
    ends.sort();
    let left = open - ends.len();
    let named = ends.into_iter().enumerate().map(|(i, w)| format!("[{}] {w}", open - 1 - i)).chain(others.into_iter().map(|w| format!("[{left}] {w}")));
    near.iter_mut().zip(named).for_each(|(line, what)| line.1 = what);
}


/// Waits until the fake's log has taken no new note for one poll interval (2 ms), at most 20 s:
/// every note that was in flight has landed. This replaces a fixed sleep, which a loaded machine
/// outlasts (a late note then fell into the next step's section and broke the comparison).
fn wait_quiet(fake: &FakeScanner, title: &str) {
    let t = Instant::now();
    let mut seen = fake.since(0).len();
    loop {
        std::thread::sleep(Duration::from_millis(2));
        let now = fake.since(0).len();
        if now == seen {
            return;
        }
        seen = now;
        assert!(t.elapsed() < Duration::from_secs(20), "{title}: the fake's log never went quiet");
    }
}

/// Preview, stop, scan, stop, preview again, a scan started over it, stop: one case.
fn run_case(light: LightSource, tracking: TrackingMode, color_texture: bool, usb: bool) -> Vec<(String, Sent)> {
    let fake = FakeScanner::start(Duration::from_millis(900), Duration::from_millis(40), jpeg_like_packet(), color_packet());
    let rt = tokio::runtime::Builder::new_multi_thread().worker_threads(2).enable_all().build().unwrap();
    let mut dev = device(&rt, &fake, usb);
    isolate(&mut dev, &fake.addr);
    let config = ScanConfig { light, tracking, color_texture, ..Default::default() };
    let title = format!("{} · {} · {} · colour {}", if usb { "USB" } else { "Wi-Fi" }, light.label(), tracking.label(), if color_texture { "on" } else { "off" });
    let mut out = Vec::new();
    let mut frames: Vec<scancraft_driver::ScanFrames> = Vec::new();
    let mut previews = Vec::new();
    // The connect above can still have notes in flight (the IMU status query of a Wi-Fi connect
    // answers late); the first `from` must be after them.
    wait_quiet(&fake, &title);
    for step in ["preview", "stop preview", "scan", "stop scan", "preview again", "scan over the preview", "stop scan again"] {
        let starting = !step.starts_with("stop");
        // Wait for the events, not for a time (fixed sleeps made this flaky on a loaded machine:
        // a late note fell into the next step's section). `from` is taken only once the log has
        // been quiet for a poll interval, so every note of the step before is already in it.
        wait_quiet(&fake, &title);
        let from = fake.now();
        // The streams open when the step begins: a stop closes them all, and a start over a
        // running preview closes them too; their CLOSED notes must land in this step's section.
        let open_at_from = fake.open();
        rt.block_on(async {
            match step {
                "preview" | "preview again" => previews.push(dev.start_preview().await.expect("the preview starts")),
                "stop preview" => dev.stop_preview().await.expect("the preview stops"),
                "scan" | "scan over the preview" => frames.push(dev.start_scan(&config).await.expect("the scan starts")),
                _ => dev.stop_scan().await.expect("the scan stops"),
            }
        });
        // Wait for the notes, not for the counters: the fake decrements its open count just
        // before it pushes the CLOSED note, so `open() == 0` can still precede the note (under
        // load, by enough to fall into the next step's section). Every stream open when the step
        // began must have its CLOSED note here; after a start, the colour camera's OPEN note too
        // when this start opened one (`color_task`), which comes a moment after the start has
        // returned.
        let settle = Instant::now();
        loop {
            let entries = fake.since(from);
            let closed = entries.iter().filter(|e| e.what.contains(crate::fake_http::CLOSED)).count();
            let color_open = entries.iter().any(|e| e.what.contains(crate::fake_http::OPEN) && e.what.contains("camera_id=50"));
            let done = closed >= open_at_from && (!starting || dev.color_task.is_none() || color_open);
            if done {
                break;
            }
            assert!(settle.elapsed() < Duration::from_secs(20), "{title}, {step}: the streams did not settle\n{}", fake.text(from));
            std::thread::sleep(Duration::from_millis(2));
        }
        out.push((format!("{title} · {step}"), sent(fake.since(from), from)));
    }
    out
}

/// The file's text; a section like an earlier one (the times within 5 ms) refers to it with "=".
fn write(sections: &[(String, Sent)]) -> String {
    let mut out = String::new();
    for (i, (name, sent)) in sections.iter().enumerate() {
        out += &format!("## {name}\n");
        let same = |(_, other): &&(String, Sent)| other.len() == sent.len() && differences(sent, other, 5).is_empty();
        match sections[..i].iter().find(same) {
            Some((first, _)) => out += &format!("= {first}\n"),
            None => sent.iter().for_each(|(gap, what)| out += &format!("{gap:>5} {what}\n")),
        }
    }
    out
}

/// Where `now` differs from `was` (of the same length): another request, or a time more than
/// `tolerance` ms away. The first setup message waits for the fake's first frame, which comes later
/// after its very first media request than after the others: that time says nothing.
fn differences(now: &Sent, was: &Sent, tolerance: u64) -> Vec<String> {
    let mut out = Vec::new();
    for (i, ((gap, request), (before, what))) in now.iter().zip(was).enumerate() {
        let after_first_frame = i > 0 && now[i - 1].1.contains("set_trigger_mode");
        if request != what {
            out.push(format!("{request} instead of {what}"));
        } else if gap.abs_diff(*before) > tolerance && !after_first_frame {
            out.push(format!("{request} came {gap} ms after the one before, not {before} ms"));
        }
    }
    out
}

fn read(text: &str) -> HashMap<String, Sent> {
    let mut out: HashMap<String, Sent> = HashMap::new();
    let mut name = String::new();
    for line in text.lines().filter(|l| !l.starts_with("# ")) {
        if let Some(n) = line.strip_prefix("## ") {
            name = n.to_string();
            out.insert(name.clone(), Vec::new());
        } else if let Some(first) = line.strip_prefix("= ") {
            let same = out[first].clone();
            out.insert(name.clone(), same);
        } else if let Some((gap, what)) = line.trim_start().split_once(' ') {
            out.get_mut(&name).unwrap().push((gap.parse().unwrap(), what.to_string()));
        }
    }
    out.values_mut().for_each(order_ends);
    out
}

#[test]
fn a_normal_start_and_stop_sends_what_it_always_sent() {
    let usb_modes = crate::modes::pop4_modes_usb_for(true);
    let mut runs = Vec::new();
    for usb in [false, true] {
        for (light, tracking, color) in cases() {
            if !usb || usb_modes.can_scan(light, tracking, ObjectType::General) {
                runs.push((light, tracking, color, usb));
            }
        }
    }
    let sections: Vec<(String, Sent)> = run_all(runs).into_iter().flatten().collect();
    let text = write(&sections);
    if let Some(path) = std::env::var_os("SCANCRAFT_SEQUENCES") {
        std::fs::write(path, text).unwrap();
        return;
    }
    let recorded = read(RECORDED);
    assert_eq!(recorded.len(), sections.len(), "the recording has other cases than the test");
    // The driver's own pauses: a loaded machine adds to them, so only the exact check
    // (`SCANCRAFT_SEQUENCE_TOLERANCE_MS`, on a quiet one) is tight.
    let tolerance = std::env::var("SCANCRAFT_SEQUENCE_TOLERANCE_MS").ok().and_then(|v| v.parse::<u64>().ok());
    let mut wrong = Vec::new();
    for (name, now) in &sections {
        let was = &recorded[name];
        if now.len() != was.len() {
            wrong.push(format!("{name}: {} requests instead of {}\n{now:#?}", now.len(), was.len()));
        }
        let mut found = differences(now, was, tolerance.unwrap_or(3000));
        for (i, ((gap, request), (before, _))) in now.iter().zip(was).enumerate() {
            // (The first request's time is only the test's own way to it.)
            let own_pause = i > 0 && !now[i - 1].1.contains("set_trigger_mode");
            if *before >= 30 && *gap < before * 2 / 3 && tolerance.is_none() && own_pause {
                found.push(format!("{request} came already {gap} ms after the one before, not {before} ms"));
            }
        }
        wrong.extend(found.into_iter().map(|d| format!("{name}: {d}")));
    }
    assert!(wrong.is_empty(), "{} differences, the first ones:\n{}", wrong.len(), wrong[..wrong.len().min(12)].join("\n"));
}

/// Every case on a scanner, a runtime and a lock file of its own, side by side.
fn run_all(runs: Vec<(LightSource, TrackingMode, bool, bool)>) -> Vec<Vec<(String, Sent)>> {
    let threads: Vec<_> = runs.into_iter().map(|(light, tracking, color, usb)| std::thread::spawn(move || run_case(light, tracking, color, usb))).collect();
    threads.into_iter().map(|t| t.join().expect("a case failed")).collect()
}

/// A scanner lock of its own for `dev`.
fn isolate(dev: &mut RevopointDevice, addr: &str) {
    dev.lock_path = crate::scanner_lock::test_lock_path(addr);
}

/// Second review, finding 6: a Stop during the colour stage of a start (USB Hybrid + Color)
/// used to be ignored — three more messages went out — and the colour stream could open after
/// `close_stream_all` and be cut without a close. Now the cancel is checked before each message
/// of that stage and before the colour stream opens, and a stream that did open is closed in
/// order (the stop's `close_stream_all` while it is still held).
#[test]
fn a_stop_during_the_colour_stage_sends_nothing_more_and_closes_what_opened() {
    let fake = FakeScanner::start(Duration::from_millis(10), Duration::from_millis(40), jpeg_like_packet(), color_packet());
    let rt = tokio::runtime::Builder::new_multi_thread().worker_threads(2).enable_all().build().unwrap();
    let mut dev = device(&rt, &fake, true);
    isolate(&mut dev, &fake.addr);
    let config = ScanConfig { light: LightSource::HybridHd, tracking: TrackingMode::Color, ..Default::default() };
    let cancel = Arc::new(AtomicBool::new(false));
    dev.set_start_cancel(Some(cancel.clone()));
    // The start runs on its own thread; the test sets the flag once the colour camera's stream
    // has opened (the last thing the colour stage does before its three messages).
    let started = std::thread::spawn(move || rt.block_on(dev.start_scan(&config)));
    let opened = Instant::now();
    loop {
        if fake.since(0).iter().any(|e| e.what.contains(crate::fake_http::OPEN) && e.what.contains("camera_id=50")) {
            break;
        }
        assert!(opened.elapsed() < Duration::from_secs(60), "the colour stream never opened\n{}", fake.text(0));
        std::thread::sleep(Duration::from_millis(2));
    }
    cancel.store(true, Ordering::SeqCst);
    let from = fake.now();
    let err = started.join().expect("the start task ran").expect_err("the start is called off").to_string();
    assert!(err.contains("the start was stopped"), "{err}");
    // Give every in-flight note time to land, then look at what went out after the flag was set.
    std::thread::sleep(Duration::from_millis(300));
    let after = fake.since(from);
    let text = after.iter().map(|e| e.what.clone()).collect::<Vec<_>>().join("\n");
    // No message of the colour stage after the cancel: not the white fill, not the trigger, not
    // the projector gate. (The stop sequence of the given-up start is allowed and wanted.)
    for message in ["0xb03%201", "0xb02%200", "0xb12%20255", "0x481", "0xb04%201"] {
        assert!(!text.contains(message), "{message} went out after the cancel:\n{text}");
    }
    // The colour stream that did open is closed in order: its CLOSED note comes after the stop's
    // close_stream_all, which was sent while it was still held (open count >= 1).
    let close = after.iter().position(|e| e.what.contains("close_stream_all")).expect("the stop closes the streams");
    assert!(after[..=close].iter().any(|e| e.open >= 1), "close_stream_all was not sent with a stream held:\n{text}");
    let closed = after.iter().position(|e| e.what.contains(crate::fake_http::CLOSED) && e.what.contains("camera_id=50")).expect("the colour stream is closed");
    assert!(closed > close, "the colour stream was cut before close_stream_all:\n{text}");
    assert!(fake.wait_closed(Duration::from_secs(5)), "a stream is left open:\n{}", fake.text(0));
}
