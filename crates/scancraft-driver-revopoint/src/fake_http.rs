//! A fake POP 4 on localhost for tests: control and media CGI over HTTP, with a log of every
//! request in the order it arrived and faults on single requests (no answer, a hang, "busy", a late
//! answer). It runs on a runtime of its own, so it outlives the runtime of the program under test.
//!
//! Only `std` and `tokio`: the app's tests include this file too (`#[path]`).
#![allow(dead_code)]

use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpListener;

/// Excerpt of a POP 4 camparam.yaml (no device ID).
pub const YAML: &str = r#"%YAML:1.0
---
width: "1280"
height: "1024"
pL: !!opencv-matrix
   rows: 3
   cols: 4
   dt: d
   data: [ 1.4845567582803628e+03, 0., 3.4120636749267578e+02, 0., 0.,
       1.4845567582803628e+03, 4.8513208770751953e+02, 0., 0., 0., 1.,
       0. ]
pR: !!opencv-matrix
   rows: 3
   cols: 4
   dt: d
   data: [ 1.4845567582803628e+03, 0., 9.5103775787353516e+02,
       -1.7603769057400405e+05, 0., 1.4845567582803628e+03,
       4.8513208770751953e+02, 0., 0., 0., 1., 0. ]
"#;

pub const OPEN: &str = "MEDIA OPEN";
pub const CLOSED: &str = "MEDIA CLOSED BY HOST";
/// The start of a [`FakeScanner::note`] about a DSP message that could not be sent.
pub const NOT_SENT: &str = "NOT SENT ";

/// The messages that switch the light off.
const LIGHT_OFF: [&str; 4] = ["0x483", "0xb04 0", "0xb01 0", "0xb03 0"];

/// What the fake does with a control request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Closes the connection without an answer.
    Fails,
    /// Takes the request and never answers.
    Hangs,
    /// `503`: the firmware is busy.
    Busy,
    /// Answers, but only after this long.
    Late(Duration),
    /// Answers `{"result":-1}` (the command was refused).
    Refused,
}

/// Which requests get a [`Fault`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum When {
    /// Only the `n`-th control request (0-based, counted from [`FakeScanner::arm`]).
    Nth(usize),
    /// The `n`-th and every later one.
    From(usize),
    /// Every one whose text contains this.
    Matching(String),
}

/// One line of the log.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Milliseconds since the fake started.
    pub ms: u64,
    /// The query (decoded), or [`OPEN`] / [`CLOSED`] with the media stream's name.
    pub what: String,
    /// Media streams open after it.
    pub open: usize,
    /// Whether the fake answered it with success (media lines: true).
    pub accepted: bool,
}

type Rule = Option<(When, Fault)>;

pub struct FakeScanner {
    pub addr: String,
    t0: Instant,
    log: Arc<Mutex<Vec<Entry>>>,
    open: Arc<AtomicUsize>,
    rule: Arc<Mutex<Rule>>,
    count: Arc<AtomicUsize>,
    first_frame_ms: Arc<AtomicU64>,
    first_media: Arc<Mutex<Option<Instant>>>,
    _rt: tokio::runtime::Runtime,
}

/// A JPEG-like packet: plausible to the packet parser, recorded as received, not decodable.
pub fn jpeg_like_packet() -> Vec<u8> {
    let mut packet = vec![0xff, 0xd8, 0xff];
    packet.resize(64, 0);
    packet
}

/// A Full-field HD frame the driver decodes: a third of the depth plane set, IR 30, as a stored
/// QuickLZ block.
pub fn full_field_packet() -> Vec<u8> {
    let px = 640 * 512;
    let mut raw = vec![30u8; px * 4];
    raw[..px * 2].fill(0);
    for v in raw[..px * 2 / 3].chunks_exact_mut(2) {
        v.copy_from_slice(&25_000u16.to_le_bytes());
    }
    raw[..4].copy_from_slice(b"abcd");
    let mut packet = vec![0x02];
    packet.extend_from_slice(&((9 + raw.len()) as u32).to_le_bytes());
    packet.extend_from_slice(&(raw.len() as u32).to_le_bytes());
    packet.extend_from_slice(&raw);
    packet
}

impl FakeScanner {
    /// A scanner whose first frame comes `first_frame` after the first media request and which then
    /// sends `packet` every `every`, on the colour stream `color` (a JPEG and its time stamp).
    pub fn start(first_frame: Duration, every: Duration, packet: Vec<u8>, color: Vec<u8>) -> FakeScanner {
        let rt = tokio::runtime::Builder::new_multi_thread().worker_threads(2).enable_all().build().unwrap();
        let t0 = Instant::now();
        let listener = rt.block_on(TcpListener::bind("127.0.0.1:0")).unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let wire = |packet: Vec<u8>| {
            let mut wire = 0x1122_3344u32.to_le_bytes().to_vec();
            wire.extend_from_slice(&(packet.len() as u32).to_le_bytes());
            wire.extend_from_slice(&packet);
            Arc::new(wire)
        };
        let wires = (wire(packet), wire(color));
        let log: Arc<Mutex<Vec<Entry>>> = Arc::default();
        let (open, count): (Arc<AtomicUsize>, Arc<AtomicUsize>) = (Arc::default(), Arc::default());
        let rule: Arc<Mutex<Rule>> = Arc::default();
        let first_frame_ms = Arc::new(AtomicU64::new(first_frame.as_millis() as u64));
        let first_media: Arc<Mutex<Option<Instant>>> = Arc::default();
        let (l, o, r, c, ff) = (log.clone(), open.clone(), rule.clone(), count.clone(), first_frame_ms.clone());
        let media = first_media.clone();
        rt.spawn(async move {
            while let Ok((mut sock, _)) = listener.accept().await {
                let (l, o, r, c, wires, first_media, ff) = (l.clone(), o.clone(), r.clone(), c.clone(), wires.clone(), media.clone(), ff.clone());
                tokio::spawn(async move {
                    let mut head = Vec::new();
                    let mut buf = [0u8; 4096];
                    while !head.windows(4).any(|w| w == b"\r\n\r\n") {
                        match sock.read(&mut buf).await {
                            Ok(0) | Err(_) => return,
                            Ok(n) => head.extend_from_slice(&buf[..n]),
                        }
                    }
                    let path = String::from_utf8_lossy(&head).split_whitespace().nth(1).unwrap_or("").to_string();
                    let query = path.split_once('?').map_or("", |x| x.1).replace("%20", " ").replace("%3E", ">");
                    let note = |what: String, open: usize, accepted: bool| l.lock().unwrap().push(Entry { ms: t0.elapsed().as_millis() as u64, what, open, accepted });
                    if path.contains("zx_media.cgi") {
                        // The colour camera is camera 50.
                        let wire = if query.contains("camera_id=50") { wires.1 } else { wires.0 };
                        note(format!("{OPEN} {query}"), o.fetch_add(1, Ordering::SeqCst) + 1, true);
                        let _ = sock.write_all(b"HTTP/1.1 200 OK\r\nConnection: close\r\n\r\n").await;
                        let due = *first_media.lock().unwrap().get_or_insert_with(Instant::now) + Duration::from_millis(ff.load(Ordering::SeqCst));
                        let mut closed = tokio::time::timeout_at(due.into(), sock.read(&mut buf)).await.is_ok();
                        while !closed {
                            closed = sock.write_all(&wire).await.is_err() || tokio::time::timeout(every, sock.read(&mut buf)).await.is_ok();
                        }
                        note(format!("{CLOSED} {query}"), o.fetch_sub(1, Ordering::SeqCst) - 1, true);
                        return;
                    }
                    let n = c.fetch_add(1, Ordering::SeqCst);
                    let fault = r.lock().unwrap().as_ref().and_then(|(when, fault)| {
                        let hit = match when {
                            When::Nth(i) => n == *i,
                            When::From(i) => n >= *i,
                            When::Matching(text) => query.contains(text.as_str()),
                        };
                        hit.then_some(*fault)
                    });
                    note(query.clone(), o.load(Ordering::SeqCst), matches!(fault, None | Some(Fault::Late(_))));
                    let (mut status, mut body) = if path.contains("camparam/camparam.yaml") {
                        ("200 OK", YAML.to_string())
                    } else if path.contains("download=") {
                        ("404 Not Found", String::new())
                    } else {
                        ("200 OK", r#"{"result":0,"return":0}"#.to_string())
                    };
                    match fault {
                        Some(Fault::Fails) => return,
                        Some(Fault::Hangs) => {
                            // Until the other side gives up.
                            while !matches!(sock.read(&mut buf).await, Ok(0) | Err(_)) {}
                            return;
                        }
                        Some(Fault::Busy) => (status, body) = ("503 Service Unavailable", "503 Service Unavailable ----please wait".into()),
                        Some(Fault::Refused) => body = r#"{"result":-1}"#.into(),
                        Some(Fault::Late(by)) => tokio::time::sleep(by).await,
                        None => {}
                    }
                    let reply = format!("HTTP/1.1 {status}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}", body.len());
                    let _ = sock.write_all(reply.as_bytes()).await;
                });
            }
        });
        FakeScanner { addr, t0, log, open, rule, count, first_frame_ms, first_media, _rt: rt }
    }

    /// Counts control requests from here on and gives those `when` names the `fault`.
    pub fn arm(&self, when: When, fault: Fault) {
        self.count.store(0, Ordering::SeqCst);
        *self.rule.lock().unwrap() = Some((when, fault));
    }

    /// Control requests since [`Self::arm`].
    pub fn count(&self) -> usize {
        self.count.load(Ordering::SeqCst)
    }

    /// The next stream's first frame comes `after` its media request.
    pub fn set_first_frame(&self, after: Duration) {
        self.first_frame_ms.store(after.as_millis() as u64, Ordering::SeqCst);
        *self.first_media.lock().unwrap() = None;
    }

    /// Every request is answered again.
    pub fn disarm(&self) {
        *self.rule.lock().unwrap() = None;
    }

    pub fn now(&self) -> u64 {
        self.t0.elapsed().as_millis() as u64
    }

    /// Media streams open now.
    pub fn open(&self) -> usize {
        self.open.load(Ordering::SeqCst)
    }

    /// The log from `from` ms on.
    pub fn since(&self, from: u64) -> Vec<Entry> {
        self.log.lock().unwrap().iter().filter(|e| e.ms >= from).cloned().collect()
    }

    pub fn clear(&self) {
        self.log.lock().unwrap().clear();
    }

    /// Adds a line of another link of the same scanner (the fake USB shell).
    pub fn note(&self, what: &str) {
        note_in(&self.log, self.t0, &self.open, what);
    }

    /// [`Self::note`] as a function that outlives the borrow.
    pub fn noter(&self) -> Arc<dyn Fn(&str) + Send + Sync> {
        let (log, t0, open) = (self.log.clone(), self.t0, self.open.clone());
        Arc::new(move |what| note_in(&log, t0, &open, what))
    }

    /// Whether a query containing `needle` came at `from` or later.
    pub fn got(&self, from: u64, needle: &str) -> bool {
        self.since(from).iter().any(|e| e.what.contains(needle))
    }

    /// Whether the light may still be on: a stream was opened or the light switched on, and since
    /// then not every message that switches it off was accepted.
    pub fn may_be_lit(&self) -> bool {
        let log = self.since(0);
        let sent = |e: &Entry, what: &str| e.what.contains(what) && !e.what.contains(NOT_SENT);
        let Some(on) = log.iter().rposition(|e| sent(e, "0xb04 1") || sent(e, OPEN)) else { return false };
        LIGHT_OFF.iter().any(|m| !log[on..].iter().any(|e| e.accepted && sent(e, m)))
    }

    /// How many streams the host closed without having tried to stop the scanner first (not
    /// counting a stream that a start opens again at once).
    pub fn cut_off(&self) -> usize {
        let log = self.since(0);
        let (mut tried, mut cut) = (false, 0);
        for (i, e) in log.iter().enumerate() {
            if e.what.contains(OPEN) {
                tried = false;
            } else if e.what.contains(CLOSED) {
                let reopened = log[i + 1..].iter().find(|n| n.what.contains(OPEN)).is_some_and(|n| n.ms <= e.ms + 20);
                cut += usize::from(!tried && !reopened);
            } else {
                tried |= e.what.contains("0x483") || e.what.contains("0xb04 0");
            }
        }
        cut
    }

    /// Waits up to `limit` until no media stream is open.
    pub fn wait_closed(&self, limit: Duration) -> bool {
        let t = Instant::now();
        while self.open() > 0 {
            if t.elapsed() > limit {
                return false;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        true
    }

    /// The log from `from` on as text, for a failing test's message.
    pub fn text(&self, from: u64) -> String {
        self.since(from).iter().map(|e| format!("{:>7} ms  open {}  {}{}\n", e.ms - from, e.open, if e.accepted { "" } else { "[not accepted] " }, e.what)).collect()
    }
}

fn note_in(log: &Mutex<Vec<Entry>>, t0: Instant, open: &AtomicUsize, what: &str) {
    log.lock().unwrap().push(Entry { ms: t0.elapsed().as_millis() as u64, what: what.to_string(), open: open.load(Ordering::SeqCst), accepted: true });
}
