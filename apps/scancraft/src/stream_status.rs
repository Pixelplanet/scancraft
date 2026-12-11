//! What the scanner is doing while the user waits for a stream: a connect, the live preview, a
//! capture or a Continue. The driver reports its start stages ([`StartStage`]: switching the
//! mode, opening the camera, waiting for the first frame, setting up the lasers, ...) through a
//! [`scancraft_driver::ProgressSink`]; the app adds its own steps around them (stopping the
//! preview first, waiting until the scanner is free) and shows the current one with a spinner and
//! the seconds since the click (`ui_viewport.rs`). The same steps go to the log with their time
//! since the click, so a slow start shows where it spent its time (session plan 2026-12-11, P2).
//!
//! The scanner's own buttons ([`ScannerKey`]) come through the same channel. They are only
//! logged and shown for now; what a button does is decided after the 2026-12-11 test session.

use std::sync::mpsc;
use std::time::{Duration, Instant};

use scancraft_driver::{ScannerButton, ScannerKey, StartStage};

/// The operation a [`StreamStart`] waits for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StreamOp {
    /// Connecting to the scanner.
    Connect,
    /// Starting the live preview.
    Preview,
    /// Start Capture (a new pass).
    Capture,
    /// Continue This Pass (`name`: the pass's name).
    Continue(String),
}

impl StreamOp {
    /// The first part of the status line.
    pub fn heading(&self) -> String {
        match self {
            StreamOp::Connect => "Connecting".into(),
            StreamOp::Preview => "Starting the live preview".into(),
            StreamOp::Capture => "Starting the capture".into(),
            StreamOp::Continue(name) => format!("Continuing {name}"),
        }
    }
}

/// Sent to the app from the driver's tasks and threads (the progress sink must only post) and
/// from the app's own start tasks.
#[derive(Debug, Clone)]
pub enum StreamNote {
    /// A stage the driver reported.
    Stage(StartStage),
    /// The start task of operation `token` holds the scanner now: the driver's stages that follow
    /// belong to it.
    Locked { token: u64, waited: Duration },
    /// A press of one of the scanner's buttons.
    Key(ScannerKey),
}

/// The app's steps before the driver reports anything.
pub const STEP_STOPPING_PREVIEW: &str = "Stopping the preview";
pub const STEP_WAITING: &str = "Waiting until the scanner is free";
pub const STEP_STARTING: &str = "Starting the scanner";

/// A stream start in progress, as the user sees it.
#[derive(Debug, Clone)]
pub struct StreamStart {
    pub op: StreamOp,
    /// Which start this is (the start task's [`StreamNote::Locked`] names it).
    pub token: u64,
    pub clicked: Instant,
    /// The current step, without a trailing "…".
    pub step: String,
    /// Whether the start task holds the scanner: driver stages before that belong to an earlier
    /// operation still running (a preview start that the capture waits for), not to this one.
    pub locked: bool,
    /// Every step so far (tests, log).
    pub steps: Vec<String>,
}

impl StreamStart {
    pub fn new(op: StreamOp, token: u64, first_step: &str, locked: bool) -> Self {
        let s = Self { op, token, clicked: Instant::now(), step: first_step.to_string(), locked, steps: vec![first_step.to_string()] };
        log::info!("{}: {} (0 ms after the click)", s.op.heading(), s.step);
        s
    }

    /// Moves to `step` (logged with the time since the click); `false` when it is the step shown.
    pub fn set_step(&mut self, step: &str) -> bool {
        let step = step.trim_end_matches('…').trim_end_matches("...").trim();
        if step == self.step {
            return false;
        }
        self.step = step.to_string();
        self.steps.push(self.step.clone());
        log::info!("{}: {} ({} ms after the click)", self.op.heading(), self.step, self.clicked.elapsed().as_millis());
        true
    }

    /// Takes a driver stage, if it belongs here: final stages and stops end nothing here (the
    /// app's own events end the start), and stages before the start task holds the scanner are
    /// someone else's. Returns whether the step changed.
    pub fn on_stage(&mut self, stage: &StartStage) -> bool {
        if !self.locked || stage.is_final() || matches!(stage, StartStage::Stopping) {
            return false;
        }
        self.set_step(&stage.text())
    }

    /// The start task of `token` holds the scanner.
    pub fn on_locked(&mut self, token: u64, waited: Duration) -> bool {
        if token != self.token || self.locked {
            return false;
        }
        self.locked = true;
        log::info!("{}: got the scanner {} ms after the click (waited {} ms for it)", self.op.heading(), self.clicked.elapsed().as_millis(), waited.as_millis());
        self.set_step(STEP_STARTING)
    }

    /// The status line: "Starting the capture · Switching the scanner to Cross Lines (the
    /// scanner reloads, about 6 s) · 4 s" (the seconds from the first whole one).
    pub fn line(&self) -> String {
        let secs = self.clicked.elapsed().as_secs();
        let seconds = if secs == 0 { String::new() } else { format!(" · {secs} s") };
        format!("{}{seconds}", self.step_line())
    }

    /// [`Self::line`] without the seconds (the status line). A connect's steps say themselves
    /// that they connect ("Connecting to the scanner over USB", "Reading the scanner's
    /// calibration"), so they have no heading.
    pub fn step_line(&self) -> String {
        match self.op {
            StreamOp::Connect => format!("{}…", self.step),
            _ => format!("{} · {}…", self.op.heading(), self.step),
        }
    }

    /// Logs the end of the start with its time since the click.
    pub fn finish(&self, outcome: &str) {
        log::info!("{}: {outcome} {} ms after the click", self.op.heading(), self.clicked.elapsed().as_millis());
    }
}

/// A progress sink that posts the driver's stages to the app.
pub fn progress_sink(tx: mpsc::Sender<StreamNote>) -> scancraft_driver::ProgressSink {
    let tx = std::sync::Mutex::new(tx);
    std::sync::Arc::new(move |stage: &StartStage| {
        if let Ok(tx) = tx.lock() {
            let _ = tx.send(StreamNote::Stage(stage.clone()));
        }
    })
}

/// Hands the device the progress sink and forwards its button presses to the app (a task that
/// ends when the device is gone).
pub fn watch_device(device: &mut dyn scancraft_driver::ScannerDevice, tx: &mpsc::Sender<StreamNote>, with_progress: bool) {
    if with_progress {
        device.set_progress(Some(progress_sink(tx.clone())));
    }
    if let Some(keys) = device.key_events() {
        spawn_key_forwarder(keys, tx.clone());
    }
}

fn spawn_key_forwarder(mut keys: tokio::sync::broadcast::Receiver<ScannerKey>, tx: mpsc::Sender<StreamNote>) {
    tokio::spawn(async move {
        loop {
            match keys.recv().await {
                Ok(key) => {
                    if tx.send(StreamNote::Key(key)).is_err() {
                        break;
                    }
                }
                Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => log::warn!("scanner buttons: {n} presses missed"),
                Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
            }
        }
    });
}

/// The button's name as the user knows it. Which of the two adjust keys is "+" and which is "-"
/// is not known yet (frame-header.md §5), so both say "+ or −".
pub fn button_name(key: &ScannerKey) -> String {
    match key.button() {
        Some(ScannerButton::Play) => "Play".into(),
        Some(ScannerButton::M) => "M".into(),
        Some(ScannerButton::Adjust3) | Some(ScannerButton::Adjust4) => format!("+ or − (code 0x{:02X})", key.code),
        None => format!("unknown (code 0x{:02X})", key.code),
    }
}

/// `SCANCRAFT_NO_AUTO_PREVIEW=1` (session plan P3): no automatic live preview after a capture
/// stops. Off unless set to 1 / true / yes / on.
pub fn no_auto_preview_from_env() -> bool {
    flag_on(std::env::var("SCANCRAFT_NO_AUTO_PREVIEW").ok().as_deref())
}

pub fn flag_on(value: Option<&str>) -> bool {
    value.is_some_and(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "1" | "true" | "yes" | "on"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steps_before_the_lock_belong_to_someone_else() {
        let mut s = StreamStart::new(StreamOp::Capture, 7, STEP_STOPPING_PREVIEW, false);
        assert!(!s.on_stage(&StartStage::WaitingForFirstFrame), "a preview start's stage");
        assert!(!s.on_locked(6, Duration::ZERO), "another start's lock");
        assert!(s.on_locked(7, Duration::from_millis(30)));
        assert!(s.on_stage(&StartStage::SwitchingMode { mode: "Cross Lines".into(), reload: true }));
        assert!(!s.on_stage(&StartStage::Ready), "the app's event ends the start");
        assert!(!s.on_stage(&StartStage::Stopping));
        assert_eq!(s.steps, vec![STEP_STOPPING_PREVIEW, STEP_STARTING, "Switching the scanner to Cross Lines (the scanner reloads, about 6 s)"]);
        assert_eq!(s.line(), "Starting the capture · Switching the scanner to Cross Lines (the scanner reloads, about 6 s)…");
    }

    #[test]
    fn button_names() {
        let key = |code| ScannerKey { code, raw: [code, 0, 0, 0, 0, 0, 0, 0], device_ms: 0 };
        assert_eq!(button_name(&key(0x72)), "Play");
        assert_eq!(button_name(&key(0x9E)), "M");
        assert_eq!(button_name(&key(0x73)), "+ or − (code 0x73)");
        assert_eq!(button_name(&key(0x8B)), "+ or − (code 0x8B)");
        assert_eq!(button_name(&key(0x5A)), "unknown (code 0x5A)");
    }

    #[test]
    fn the_no_auto_preview_switch_is_off_unless_set() {
        assert!(!flag_on(None));
        assert!(!flag_on(Some("0")));
        assert!(!flag_on(Some("")));
        assert!(flag_on(Some("1")));
        assert!(flag_on(Some(" ON ")));
    }
}
