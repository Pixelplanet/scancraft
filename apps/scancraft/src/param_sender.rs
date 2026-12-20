//! Runtime parameter changes (exposure, gain, laser settings) on their way to the scanner,
//! coalesced and rate-limited.
//!
//! A slider fires a change on every UI frame while it is dragged (about 60 a second). Sent one
//! task per change, as before, a one-second drag became about 60 writes racing for the device
//! lock, so the last value sent need not be the last value set; over USB each exposure write is
//! three HID shell blocks into a running stream, a burst of a kind the USB rule of
//! `docs/HANDOFF.md` §3 was written against (Revo Scan sent one write every few seconds,
//! HID notes §9.1). Here one task sends at a time, in order; per parameter kind only the newest
//! value waits, and a kind goes out at most once per [`MIN_INTERVAL`]. Different kinds (exposure
//! and gain set together) do not wait for each other. The newest value is always sent last.
//!
//! Values are pushed only during a capture (the scanner takes them live there; otherwise the
//! next start sends them from the scan settings). When the capture ends, [`ParamSender::clear`]
//! drops what still waits, so a value held back by the interval does not reach an idle scanner
//! after Stop as a write the capture never made.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use scancraft_driver::DeviceParam;
use tokio::runtime::Runtime;
use tokio::sync::mpsc;

use crate::model::{DeviceEvent, SharedDevice};

/// Shortest time between two sends of the same parameter kind (at most about three a second).
pub const MIN_INTERVAL: Duration = Duration::from_millis(300);

type Kind = std::mem::Discriminant<DeviceParam>;

#[derive(Default)]
struct State {
    /// The newest unsent value per kind, in the order the kinds were first changed.
    pending: Vec<(SharedDevice, DeviceParam)>,
    /// When each kind was last sent.
    last_sent: Vec<(Kind, Instant)>,
    /// A send task runs (it ends when nothing is pending).
    running: bool,
    /// Counts [`ParamSender::clear`] calls: a value taken for sending before a clear is not sent
    /// once the device lock is had after it.
    generation: u64,
}

/// See the module documentation. Cheap to clone; clones share the queue.
#[derive(Clone, Default)]
pub struct ParamSender {
    state: Arc<Mutex<State>>,
}

impl ParamSender {
    /// Drops every value that waits, also one already taken for sending that has not reached the
    /// scanner yet (the capture ended: the next start sends the scan settings).
    pub fn clear(&self) {
        if let Ok(mut s) = self.state.lock() {
            s.pending.clear();
            s.generation += 1;
        }
    }

    /// Queues `param` for `device`: replaces an unsent value of the same kind, and starts the send
    /// task when none runs. A failed send is reported as [`DeviceEvent::ParameterFailed`].
    pub fn push(&self, rt: &Runtime, device: SharedDevice, param: DeviceParam, events: mpsc::Sender<DeviceEvent>) {
        let kind = std::mem::discriminant(&param);
        {
            let Ok(mut s) = self.state.lock() else { return };
            match s.pending.iter_mut().find(|(_, p)| std::mem::discriminant(p) == kind) {
                Some(slot) => *slot = (device, param),
                None => s.pending.push((device, param)),
            }
            if s.running {
                return;
            }
            s.running = true;
        }
        let state = Arc::clone(&self.state);
        rt.spawn(async move {
            loop {
                let (due, wait, generation) = {
                    let Ok(mut s) = state.lock() else { return };
                    if s.pending.is_empty() {
                        s.running = false;
                        return;
                    }
                    let now = Instant::now();
                    let since = |s: &State, k: Kind| s.last_sent.iter().find(|(x, _)| *x == k).map(|(_, t)| now.duration_since(*t));
                    let mut due = Vec::new();
                    let mut wait: Option<Duration> = None;
                    let mut keep = Vec::new();
                    for (device, param) in std::mem::take(&mut s.pending) {
                        let k = std::mem::discriminant(&param);
                        match since(&s, k) {
                            Some(elapsed) if elapsed < MIN_INTERVAL => {
                                let left = MIN_INTERVAL - elapsed;
                                wait = Some(wait.map_or(left, |w| w.min(left)));
                                keep.push((device, param));
                            }
                            _ => due.push((device, param)),
                        }
                    }
                    s.pending = keep;
                    for (_, param) in &due {
                        let k = std::mem::discriminant(param);
                        s.last_sent.retain(|(x, _)| *x != k);
                        s.last_sent.push((k, now));
                    }
                    (due, wait, s.generation)
                };
                for (device, param) in due {
                    let mut device = device.lock().await;
                    // Cleared while waiting for the device (Stop holds it): not sent.
                    if state.lock().map_or(true, |s| s.generation != generation) {
                        continue;
                    }
                    if let Err(e) = device.set_parameter(param).await {
                        let _ = events.send(DeviceEvent::ParameterFailed(e.to_string())).await;
                    }
                }
                if let Some(w) = wait {
                    tokio::time::sleep(w).await;
                }
            }
        });
    }
}
