//! A sweep over what can go wrong: the scanner refuses the connection, does not answer, answers
//! "busy", late or with an error, at each single request of a start, a stop, a change from the
//! preview to a scan, a pause and a disconnect, once or from there on. In every case the call ends
//! within a bounded time, no stream is cut off without a try to stop it, nothing is left behind, and
//! a light that may still be on is an error, also for the next connection
//! (`docs/reports/2026-12-23-audit-fix-device.md`).

use super::*;
use crate::fake_http::{full_field_packet, FakeScanner, Fault, When};
use crate::usb::fake::{FakeHid, FakeXu};
use std::time::Instant;

/// The longest a start may take: 20 s for the first frame, the requests around it, and the stop of
/// a start that failed.
const START_LIMIT: Duration = Duration::from_secs(60);
/// The longest a stop or a disconnect may take ([`crate::control::StopLimits`]).
const STOP_LIMIT: Duration = Duration::from_secs(20);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Op {
    StartPreview,
    StartScan,
    StopPreview,
    StopScan,
    PreviewToScan,
    PauseResume,
    Disconnect,
}

impl Op {
    const ALL: [Op; 7] = [Op::StartPreview, Op::StartScan, Op::StopPreview, Op::StopScan, Op::PreviewToScan, Op::PauseResume, Op::Disconnect];

    fn limit(self) -> Duration {
        match self {
            Op::StartPreview | Op::StartScan => START_LIMIT,
            Op::PreviewToScan => START_LIMIT + STOP_LIMIT,
            _ => STOP_LIMIT,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Link {
    Wifi,
    /// Control over the USB shell on a fake extension unit; the media stream stays the fake's.
    Usb,
}

struct Rig {
    fake: Arc<FakeScanner>,
    xu: Option<FakeXu>,
    rt: tokio::runtime::Runtime,
}

impl Rig {
    fn new(link: Link) -> Rig {
        let fake = Arc::new(FakeScanner::start(Duration::from_millis(20), Duration::from_secs(1), full_field_packet(), Vec::new()));
        let rt = tokio::runtime::Builder::new_multi_thread().worker_threads(1).enable_all().build().unwrap();
        let xu = (link == Link::Usb).then(|| {
            let xu = FakeXu::new();
            xu.answer_all(r#"{"result":0,"return":0}"#, fake.noter());
            xu
        });
        Rig { fake, xu, rt }
    }

    fn device(&self) -> RevopointDevice {
        let mut dev = self.rt.block_on(RevopointDevice::new_wifi(&self.fake.addr, test_serial(&self.fake.addr))).expect("the fake scanner connects");
        dev.lock_path = crate::scanner_lock::test_lock_path(&self.fake.addr);
        if let Some(xu) = &self.xu {
            let shell = crate::usb::UsbShell::with_piece_delay(xu.clone(), Duration::ZERO).with_commands(Arc::new(FakeHid(xu.clone())));
            dev.ctl = Control::with_transport(crate::usb::UsbControl::new(shell), &self.fake.addr);
            dev.info.active_transport = DeviceTransport::Usb { vid: 0, pid: 0, serial: None, control_interface: 0, stream_endpoint: 0 };
        }
        dev
    }

    fn arm(&self, when: When, fault: Fault) {
        match &self.xu {
            Some(xu) => xu.arm(when, fault),
            None => self.fake.arm(when, fault),
        }
    }

    fn disarm(&self) {
        match &self.xu {
            Some(xu) => xu.disarm(),
            None => self.fake.disarm(),
        }
    }

    /// Control requests (USB: commands) since [`Self::arm`].
    fn count(&self) -> usize {
        match &self.xu {
            Some(xu) => xu.count(),
            None => self.fake.count(),
        }
    }
}

fn perform(rig: &Rig, dev: &mut RevopointDevice, op: Op, frames: &mut Vec<scancraft_driver::ScanFrames>, previews: &mut Vec<tokio::sync::mpsc::Receiver<PreviewFrame>>) -> Result<(), DriverError> {
    let config = ScanConfig { color_texture: false, ..Default::default() };
    rig.rt.block_on(async {
        match op {
            Op::StartPreview => dev.start_preview().await.map(|rx| previews.push(rx)),
            Op::StartScan => dev.start_scan(&config).await.map(|rx| frames.push(rx)),
            Op::StopPreview => dev.stop_preview().await,
            Op::StopScan => dev.stop_scan().await,
            // As the app does: the scan starts whatever came of the stop, and tries it again.
            Op::PreviewToScan => {
                let _ = dev.stop_preview().await;
                dev.start_scan(&config).await.map(|rx| frames.push(rx))
            }
            Op::PauseResume => match dev.pause_scan().await {
                Ok(()) => dev.resume_scan().await,
                e => e,
            },
            Op::Disconnect => dev.disconnect().await,
        }
    })
}

/// What a case came to.
struct Outcome {
    op: Op,
    link: Link,
    fault: String,
    /// The call, and the disconnect after it with the fault still there.
    took: (Duration, Duration),
    ok: bool,
    end_ok: bool,
    lit: bool,
    wrong: Vec<String>,
}

/// `op` with a fault, then a disconnect with the same fault, then a new connection without it.
fn run(link: Link, op: Op, fault: Option<(When, Fault)>) -> (Outcome, usize) {
    let rig = Rig::new(link);
    let mut dev = rig.device();
    let (mut frames, mut previews) = (Vec::new(), Vec::new());
    let before = match op {
        Op::StartPreview | Op::StartScan => None,
        Op::StopPreview | Op::PreviewToScan => Some(Op::StartPreview),
        Op::StopScan | Op::PauseResume | Op::Disconnect => Some(Op::StartScan),
    };
    if let Some(start) = before {
        perform(&rig, &mut dev, start, &mut frames, &mut previews).expect("a start without a fault");
    }
    match &fault {
        Some((when, fault)) => rig.arm(when.clone(), *fault),
        None => rig.arm(When::Nth(usize::MAX), Fault::Fails),
    }
    let mut wrong = Vec::new();
    let t = Instant::now();
    let result = perform(&rig, &mut dev, op, &mut frames, &mut previews);
    let took = t.elapsed();
    let requests = rig.count();
    if took > op.limit() {
        wrong.push(format!("took {:.1} s", took.as_secs_f32()));
    }
    // A stop that says Ok has stopped it.
    if matches!(op, Op::StopPreview | Op::StopScan | Op::Disconnect) && result.is_ok() && rig.fake.may_be_lit() {
        wrong.push("Ok, but the light may be on".into());
    }
    if op == Op::PauseResume && (requests > 0 || result.is_err()) {
        wrong.push(format!("a pause sent {requests} requests: {result:?}"));
    }
    let t = Instant::now();
    let end = rig.rt.block_on(dev.disconnect());
    let end_took = t.elapsed();
    if end_took > STOP_LIMIT {
        wrong.push(format!("the disconnect took {:.1} s", end_took.as_secs_f32()));
    }
    let closed = rig.fake.wait_closed(Duration::from_secs(2));
    if !closed || dev.stream_task.is_some() || dev.color_task.is_some() || dev.abandoned.is_some() {
        wrong.push("a stream or its task is left".into());
    }
    if dev.lock.is_some() || dev.lock_path.exists() {
        wrong.push("the scanner lock is left behind".into());
    }
    let lit = rig.fake.may_be_lit();
    if lit && end.is_ok() {
        wrong.push("disconnected with Ok, but the light may be on".into());
    }
    match rig.fake.cut_off() {
        0 => {}
        n => wrong.push(format!("{n} streams cut off without a try to stop them")),
    }
    // The fault is gone: the next connection switches the light off.
    rig.disarm();
    if lit {
        let again = rig.rt.block_on(rig.device().disconnect());
        if again.is_err() || rig.fake.may_be_lit() {
            wrong.push(format!("the light is still on after the next connection: {again:?}"));
        }
    }
    if !wrong.is_empty() {
        wrong.push(rig.fake.text(0));
    }
    let fault = fault.map_or("none".into(), |(when, fault)| format!("{fault:?} {when:?}"));
    (Outcome { op, link, fault, took: (took, end_took), ok: result.is_ok(), end_ok: end.is_ok(), lit, wrong }, requests)
}

fn sweep(links: &[Link], faults: impl Fn(Link) -> Vec<Fault>, take: impl Fn(Link, Op, &When) -> bool, at_once: usize) -> Vec<Outcome> {
    let mut cases = Vec::new();
    let mut outcomes = Vec::new();
    // Without a fault first: how many requests each call makes.
    let normal: Vec<(Outcome, usize)> = std::thread::scope(|s| {
        let runs: Vec<_> = links.iter().flat_map(|link| Op::ALL.map(|op| s.spawn(move || run(*link, op, None)))).collect();
        runs.into_iter().map(|r| r.join().expect("a case without a fault")).collect()
    });
    for (outcome, requests) in normal {
        let (link, op) = (outcome.link, outcome.op);
        assert!(outcome.ok && outcome.end_ok && !outcome.lit, "{link:?} {op:?} without a fault: {:?}", outcome.wrong);
        outcomes.push(outcome);
        for fault in faults(link) {
            let whens = (0..requests.max(1)).flat_map(|i| [When::Nth(i), When::From(i)]);
            cases.extend(whens.filter(|when| take(link, op, when)).map(|when| (link, op, when, fault)));
        }
    }
    let queue = std::sync::Mutex::new(cases.into_iter());
    let done = std::sync::Mutex::new(outcomes);
    std::thread::scope(|s| {
        for _ in 0..at_once {
            s.spawn(|| loop {
                let Some((link, op, when, fault)) = queue.lock().unwrap().next() else { return };
                let (outcome, _) = run(link, op, Some((when, fault)));
                done.lock().unwrap().push(outcome);
            });
        }
    });
    done.into_inner().unwrap()
}

/// Prints a table and fails with the cases that went wrong.
fn judge(outcomes: &[Outcome]) {
    println!("| Link | Call | Fault | Cases | Call says error | Light not confirmed off, and said so | Longest call | Longest disconnect after it |");
    println!("|---|---|---|---|---|---|---|---|");
    let mut keys: Vec<(String, String, String)> = Vec::new();
    let key = |o: &Outcome| (format!("{:?}", o.link), format!("{:?}", o.op), o.fault.split(' ').next().unwrap_or("").to_string());
    for o in outcomes {
        if !keys.contains(&key(o)) {
            keys.push(key(o));
        }
    }
    keys.sort_by_key(|k| (k.0 == "Usb", Op::ALL.iter().position(|op| format!("{op:?}") == k.1), k.2.clone()));
    for k in keys {
        let of: Vec<&Outcome> = outcomes.iter().filter(|o| key(o) == k).collect();
        let longest = |f: fn(&Outcome) -> Duration| of.iter().map(|o| f(o)).max().unwrap_or_default().as_secs_f32();
        println!(
            "| {} | {} | {} | {} | {} | {} | {:.1} s | {:.1} s |",
            k.0,
            k.1,
            k.2,
            of.len(),
            of.iter().filter(|o| !o.ok).count(),
            of.iter().filter(|o| o.lit && !o.end_ok).count(),
            longest(|o| o.took.0),
            longest(|o| o.took.1)
        );
    }
    let bad: Vec<String> = outcomes.iter().filter(|o| !o.wrong.is_empty()).map(|o| format!("{:?} {:?} {}: {}", o.link, o.op, o.fault, o.wrong.join("; "))).collect();
    assert!(bad.is_empty(), "{} of {} cases went wrong:\n{}", bad.len(), outcomes.len(), bad[..bad.len().min(6)].join("\n"));
}

/// One failure at every request of every call, and a scanner that is gone from the first one on.
/// (Over USB a start is a start: only the scan's, which has the more requests.)
#[test]
fn every_request_may_fail() {
    judge(&sweep(&[Link::Wifi, Link::Usb], |_| vec![Fault::Fails], |link, op, when| match when {
        When::Nth(_) => link == Link::Wifi || !matches!(op, Op::StartPreview | Op::PreviewToScan),
        when => *when == When::From(0),
    }, 64));
}

/// All of it (some minutes): `cargo test --release -p scancraft-driver-revopoint --lib -- --ignored
/// --nocapture sweep_tests::the_whole_sweep`.
#[test]
#[ignore = "takes minutes; prints the report's table"]
fn the_whole_sweep() {
    let late = Fault::Late(Duration::from_millis(2500));
    judge(&sweep(&[Link::Wifi, Link::Usb], |link| if link == Link::Usb { vec![Fault::Fails, Fault::Hangs] } else { vec![Fault::Fails, Fault::Refused, Fault::Busy, Fault::Hangs, late] }, |_, _, _| true, 40));
}
