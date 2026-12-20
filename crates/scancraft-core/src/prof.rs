//! A tiny opt-in profiler for the per-frame hot path: named spans whose wall time is summed
//! across threads, off by default.
//!
//! Disabled, a span costs one relaxed atomic load. The benchmark examples
//! (`apps/scancraft/examples/serial_step_bench.rs`) switch it on, run, and print
//! [`take_report`]. Spans nest freely (a parent's time includes its children's), so the report is
//! read per name, not summed.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::Instant;

static ENABLED: AtomicBool = AtomicBool::new(false);

fn table() -> &'static Mutex<HashMap<&'static str, (u64, f64)>> {
    static TABLE: OnceLock<Mutex<HashMap<&'static str, (u64, f64)>>> = OnceLock::new();
    TABLE.get_or_init(|| Mutex::new(HashMap::new()))
}

/// Switches span recording on or off (process-wide).
pub fn set_enabled(on: bool) {
    ENABLED.store(on, Ordering::Relaxed);
}

pub fn enabled() -> bool {
    ENABLED.load(Ordering::Relaxed)
}

/// Records the time from its creation to its drop under `name`, if profiling is on.
#[must_use]
pub struct Span {
    name: &'static str,
    start: Option<Instant>,
}

/// Starts a span (`let _s = prof::span("laser.pairing");`).
#[inline]
pub fn span(name: &'static str) -> Span {
    Span { name, start: enabled().then(Instant::now) }
}

impl Drop for Span {
    #[inline]
    fn drop(&mut self) {
        if let Some(start) = self.start {
            let ms = start.elapsed().as_secs_f64() * 1000.0;
            let mut t = table().lock().unwrap_or_else(|e| e.into_inner());
            let e = t.entry(self.name).or_insert((0, 0.0));
            e.0 += 1;
            e.1 += ms;
        }
    }
}

/// Returns `(name, calls, total ms)` since the last call, sorted by name, and clears the table.
pub fn take_report() -> Vec<(&'static str, u64, f64)> {
    let mut t = table().lock().unwrap_or_else(|e| e.into_inner());
    let mut out: Vec<_> = t.drain().map(|(k, (n, ms))| (k, n, ms)).collect();
    out.sort_by(|a, b| a.0.cmp(b.0));
    out
}
