//! Raw stream recording: the bytes a scanner sends, written to a file while scanning so a pass can
//! be decoded and processed again offline (`docs/architecture/scan-sessions.md` section 8).
//!
//! The streaming side never waits for the disk. [`RawRecorder::push`] hands a record to a writer
//! thread through a queue bounded in bytes; when the queue is full (the disk cannot keep up) the
//! record is dropped and counted, and scanning goes on. Blocking the socket reader instead would
//! stall the scanner's media server, which is what hangs it (`docs/HANDOFF.md` section 3).
//!
//! What a driver records is its own wire framing (the POP 4: `PACKET_MAGIC`, `u32` length,
//! packet); the recorder only appends bytes. [`RecordStats`] is shared with the app, which shows
//! the size, warns about dropped records and can ask the writer to stop (low disk space).

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, VecDeque};
use std::fs::{File, OpenOptions};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};

pub mod container;
pub mod synth;

use container::{Codec, Encoded};

/// Default queue limit: about 30 s of a POP 4 depth stream (several MB/s).
pub const DEFAULT_QUEUE_BYTES: usize = 192 << 20;

/// How long [`RawRecorder::open`] waits for an earlier recorder of the same file to finish
/// writing out its queue.
pub const EARLIER_WRITER_WAIT: std::time::Duration = std::time::Duration::from_secs(90);

/// While the queue is idle, written records are handed to the operating system at once (a crash
/// of the app then loses nothing already written) and synced to the disk this often.
pub const SYNC_INTERVAL: std::time::Duration = std::time::Duration::from_secs(10);

/// The recordings of this process, by file: a second recorder of a file waits for the first.
fn active_writers() -> std::sync::MutexGuard<'static, Vec<(PathBuf, Arc<RecordStats>)>> {
    static ACTIVE: Mutex<Vec<(PathBuf, Arc<RecordStats>)>> = Mutex::new(Vec::new());
    ACTIVE.lock().unwrap_or_else(|e| e.into_inner())
}

#[cfg(test)]
thread_local! {
    /// Pauses one test's append after its file is open and before its final registration step.
    static OPEN_BEFORE_REGISTER: std::cell::RefCell<Option<(Arc<std::sync::Barrier>, Arc<std::sync::Barrier>)>> = const { std::cell::RefCell::new(None) };
}

#[cfg(test)]
fn open_before_register_hook() {
    let gate = OPEN_BEFORE_REGISTER.with(|slot| slot.borrow().clone());
    if let Some((entered, resume)) = gate {
        entered.wait();
        resume.wait();
    }
}

/// Counters of one recording, shared between the writer thread and the app.
#[derive(Debug, Default)]
pub struct RecordStats {
    /// Bytes written to the file by this recording (after the queue and the compression; the
    /// chunk headers and the file header of a new file included): where a capture session's data
    /// ends is `start_offset + bytes_written`.
    pub bytes_written: AtomicU64,
    /// Bytes of the records written, before the compression (`bytes_in / bytes_written` is the
    /// compression ratio). Records dropped are in `bytes_dropped`, not here.
    pub bytes_in: AtomicU64,
    pub records_written: AtomicU64,
    /// Of `records_written`, those stored compressed (the others did not shrink).
    pub records_compressed: AtomicU64,
    /// The recording is in the chunked form (see [`container`]) rather than the old plain bytes.
    pub chunked: AtomicBool,
    /// Records the queue could not take (the disk was too slow) or that came after a write
    /// error or a stop request.
    pub records_dropped: AtomicU64,
    pub bytes_dropped: AtomicU64,
    /// Bytes waiting in the queue now, and the most there ever were.
    pub queued_bytes: AtomicU64,
    pub max_queued_bytes: AtomicU64,
    /// Set by the app to end the recording early (e.g. the drive is nearly full). Scanning goes on.
    pub stop: AtomicBool,
    /// The writer thread has written and flushed everything and closed the file.
    pub finished: AtomicBool,
    /// Size of the file when this recording started (> 0 when appending to an earlier one).
    pub start_offset: AtomicU64,
    error: Mutex<Option<String>>,
}

impl RecordStats {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    /// Why the recording stopped early, if it did.
    pub fn error(&self) -> Option<String> {
        self.error.lock().ok().and_then(|e| e.clone())
    }

    fn set_error(&self, e: String) {
        if let Ok(mut slot) = self.error.lock() {
            slot.get_or_insert(e);
        }
    }

    /// A copy of the counters (for the capture record).
    pub fn snapshot(&self) -> RecordSnapshot {
        let (bytes_in, written) = (self.bytes_in.load(Ordering::Relaxed), self.bytes_written.load(Ordering::Relaxed));
        RecordSnapshot {
            compression_ratio: (bytes_in > 0 && written > 0).then(|| bytes_in as f64 / written as f64),
            bytes_written: self.bytes_written.load(Ordering::Relaxed),
            bytes_in: Some(self.bytes_in.load(Ordering::Relaxed)),
            records_compressed: Some(self.records_compressed.load(Ordering::Relaxed)),
            container: Some(if self.chunked.load(Ordering::Relaxed) { "chunked-1" } else { "plain" }.into()),
            records_written: self.records_written.load(Ordering::Relaxed),
            records_dropped: self.records_dropped.load(Ordering::Relaxed),
            bytes_dropped: self.bytes_dropped.load(Ordering::Relaxed),
            max_queued_bytes: self.max_queued_bytes.load(Ordering::Relaxed),
            start_offset: self.start_offset.load(Ordering::Relaxed),
            finished: self.finished.load(Ordering::Relaxed),
            stopped_early: self.stop.load(Ordering::Relaxed),
            error: self.error(),
        }
    }
}

/// [`RecordStats`] as saved.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RecordSnapshot {
    /// Bytes this recording wrote to the file (compressed, headers included).
    pub bytes_written: u64,
    /// Bytes of the written records before compression. Absent in capture records made before
    /// the compression (there it equals `bytes_written`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bytes_in: Option<u64>,
    /// Records stored compressed; the others did not shrink.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub records_compressed: Option<u64>,
    /// `bytes_in / bytes_written`: 1.0 for a plain recording, above 1 when the compression saved
    /// space (file and chunk headers counted against it).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub compression_ratio: Option<f64>,
    /// `"chunked-1"` (see `recording::container`) or `"plain"` (the old form); absent in older
    /// records, which are plain.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub container: Option<String>,
    pub records_written: u64,
    pub records_dropped: u64,
    pub bytes_dropped: u64,
    pub max_queued_bytes: u64,
    pub start_offset: u64,
    pub finished: bool,
    pub stopped_early: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// Where a device records the streams of its next scan (see `ScannerDevice::set_recording`).
#[derive(Debug, Clone)]
pub struct RecordingTarget {
    /// The main stream (depth / IR), e.g. `pass-<id>/raw.bin`.
    pub main: PathBuf,
    /// The colour stream, when the device sends one separately, e.g. `pass-<id>/raw_rgb.bin`.
    pub rgb: PathBuf,
    /// Append to existing files (a continued pass) instead of replacing them.
    pub append: bool,
    pub main_stats: Arc<RecordStats>,
    pub rgb_stats: Arc<RecordStats>,
    /// Queue limit per stream, bytes.
    pub queue_bytes: usize,
}

impl RecordingTarget {
    pub fn new(main: PathBuf, rgb: PathBuf, append: bool) -> Self {
        Self { main, rgb, append, main_stats: RecordStats::new(), rgb_stats: RecordStats::new(), queue_bytes: DEFAULT_QUEUE_BYTES }
    }
}

/// What a device reports about the scan it just started, for the capture record: how its
/// recorded streams are laid out and decoded, what it sent to set the scan up, and the
/// calibration files needed to decode the recording offline.
#[derive(Debug, Clone, Default)]
pub struct RecordingInfo {
    /// Free-form description of the stream(s) (format id, layout, resolution, framing) and the
    /// setup commands sent, as JSON.
    pub stream: serde_json::Value,
    /// Calibration files as received from the device: (relative file name, bytes).
    pub calibration: Vec<(String, Vec<u8>)>,
    /// The files actually being written for this scan (the target's, or the
    /// `SCANCRAFT_RECORD_DIR` ones), main stream first; empty when nothing is recorded.
    pub files: Vec<PathBuf>,
}

/// How a recorder writes and how many threads compress for it.
#[derive(Debug, Clone, Copy)]
pub struct RecorderOptions {
    /// Compress records that shrink (a new recording is then chunked, see [`container`]); `false`
    /// writes the plain wire bytes of the old form.
    pub compress: bool,
    /// Compression threads; 0 = by the number of processors (half of them, 2 to 4).
    pub threads: usize,
}

impl Default for RecorderOptions {
    /// Compression on, threads automatic; `SCANCRAFT_RECORD_COMPRESS=0` turns the compression off
    /// and `SCANCRAFT_RECORD_THREADS=<n>` sets the threads.
    fn default() -> Self {
        let off = std::env::var("SCANCRAFT_RECORD_COMPRESS").is_ok_and(|v| matches!(v.trim(), "0" | "off" | "false" | "no"));
        let threads = std::env::var("SCANCRAFT_RECORD_THREADS").ok().and_then(|v| v.trim().parse().ok()).unwrap_or(0);
        Self { compress: !off, threads }
    }
}

impl RecorderOptions {
    fn worker_count(&self) -> usize {
        if self.threads > 0 {
            return self.threads.min(32);
        }
        let cpus = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(2);
        (cpus / 2).clamp(2, 4)
    }
}

/// A record on its way into the file.
enum Item {
    /// A chunk of the chunked form.
    Chunk(Encoded),
    /// The plain wire bytes of the legacy form.
    Plain(Vec<u8>),
    /// Not encoded because the recording was stopped; counted as dropped.
    Skipped(usize),
}

impl Item {
    /// The record's own size (what the queue counts).
    fn record_len(&self) -> usize {
        match self {
            Item::Chunk(e) => e.record_len,
            Item::Plain(v) => v.len(),
            Item::Skipped(n) => *n,
        }
    }
}

struct State {
    /// Records waiting for a compression thread, by sequence number.
    input: VecDeque<(u64, Vec<u8>)>,
    /// Encoded records waiting for their turn to be written.
    done: BTreeMap<u64, Item>,
    /// The sequence number of the next record pushed / the next one to write.
    next_seq: u64,
    next_write: u64,
    /// Record bytes pushed and not yet taken by the writer.
    bytes: usize,
    closed: bool,
}

struct Shared {
    state: Mutex<State>,
    /// New input, or closed (wakes the compression threads).
    work: Condvar,
    /// A record is encoded, or closed (wakes the writer).
    ready: Condvar,
}

/// A recorder's place in the active-writer registry while its file is being opened. The entry
/// exists before the open, so a save cannot unlink the path in between; an error removes it again.
struct OpeningRecording {
    key: PathBuf,
    stats: Arc<RecordStats>,
    armed: bool,
}

impl Drop for OpeningRecording {
    fn drop(&mut self) {
        if !self.armed {
            return;
        }
        let mut active = active_writers();
        active.retain(|(p, s)| p != &self.key || !Arc::ptr_eq(s, &self.stats));
        self.stats.finished.store(true, Ordering::SeqCst);
    }
}

/// Appends records to a file on a writer thread (see the module docs). Dropping it lets the
/// writer finish the queue, flush and close the file in the background; it never waits.
pub struct RawRecorder {
    shared: Arc<Shared>,
    stats: Arc<RecordStats>,
    limit: usize,
    path: PathBuf,
}

impl RawRecorder {
    /// Opens (or appends to) `path` and starts the writer and compression threads, with the
    /// default [`RecorderOptions`].
    ///
    /// A new recording (`append == false`) never replaces a file that already holds data (a
    /// pass id used again after a crash would otherwise truncate the only copy of a scan): that
    /// is an [`std::io::ErrorKind::AlreadyExists`] error. When an earlier recorder of the same
    /// file is still writing out its queue (a pass continued right after Stop, with a backlog on
    /// a slow disk), this waits for it first, at most [`EARLIER_WRITER_WAIT`], and fails instead
    /// of putting a second writer on the file when it is still writing after that.
    ///
    /// The form of the file follows what is there: a new or empty file is written in the
    /// chunked, compressed form; appending to a chunked file continues it (after cutting a
    /// chunk a crash left half written); appending to an old plain recording writes plain bytes
    /// again, so the file stays one form.
    pub fn open(path: &Path, append: bool, stats: Arc<RecordStats>, queue_bytes: usize) -> std::io::Result<Self> {
        Self::open_with(path, append, stats, queue_bytes, RecorderOptions::default())
    }

    /// [`RawRecorder::open`] with explicit options.
    pub fn open_with(path: &Path, append: bool, stats: Arc<RecordStats>, queue_bytes: usize, options: RecorderOptions) -> std::io::Result<Self> {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?;
        }
        let key = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
        let mut registration = OpeningRecording { key: key.clone(), stats: stats.clone(), armed: true };
        let earlier: Vec<Arc<RecordStats>> = {
            let mut active = active_writers();
            active.retain(|(_, s)| !s.finished.load(Ordering::SeqCst));
            let earlier = active.iter().filter(|(p, s)| *p == key && !s.finished.load(Ordering::SeqCst)).map(|(_, s)| s.clone()).collect();
            // Register before opening: removal takes this same lock and refuses while this entry
            // is unfinished, including every error return below (its Drop removes the entry).
            stats.finished.store(false, Ordering::SeqCst);
            active.push((key.clone(), stats.clone()));
            earlier
        };
        if !earlier.is_empty() && !wait_finished(&earlier, EARLIER_WRITER_WAIT) {
            return Err(std::io::Error::new(std::io::ErrorKind::WouldBlock, format!("{} is still being written by the previous recording", path.display())));
        }
        let mut file = if append {
            OpenOptions::new().create(true).read(true).append(true).open(path)?
        } else {
            match OpenOptions::new().write(true).create_new(true).open(path) {
                Ok(f) => f,
                // An empty file (a recording that never got a record) may be replaced.
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
                    if std::fs::metadata(path).map(|m| m.len()).unwrap_or(1) > 0 {
                        return Err(std::io::Error::new(std::io::ErrorKind::AlreadyExists, format!("{} already holds a recording; it is not replaced", path.display())));
                    }
                    File::create(path)?
                }
                Err(e) => return Err(e),
            }
        };
        let offset = file.metadata().map(|m| m.len()).unwrap_or(0);
        // Where this recording starts in the file (the file header of a new one is part of it).
        let mut start_offset = offset;
        // The form of the file, and with it what the compression threads do.
        let (chunked, compress) = if offset == 0 {
            // The file header is written with the first record (`write_loop`), so a recording
            // that never gets a record stays an empty file.
            (options.compress, options.compress)
        } else {
            // Appending: read the head of the file.
            let mut head = [0u8; 8];
            let n = {
                use std::io::{Read, Seek, SeekFrom};
                file.seek(SeekFrom::Start(0))?;
                let n = file.read(&mut head)?;
                file.seek(SeekFrom::End(0))?;
                n
            };
            if container::is_chunked(&head[..n])? {
                let keep = {
                    use std::io::{Seek, SeekFrom};
                    let keep = container::valid_length(&mut file, offset)?;
                    file.seek(SeekFrom::End(0))?;
                    keep
                };
                if keep < offset {
                    // A crash cut the last chunk: it cannot be read and would hide what follows.
                    log::warn!("{}: cutting {} bytes of a half-written chunk before appending", path.display(), offset - keep);
                    truncate_to(path, keep)?;
                    file = OpenOptions::new().read(true).append(true).open(path)?;
                    start_offset = keep;
                }
                (true, options.compress)
            } else {
                (false, false)
            }
        };
        stats.start_offset.store(start_offset, Ordering::Relaxed);
        let shared = Arc::new(Shared {
            state: Mutex::new(State { input: VecDeque::new(), done: BTreeMap::new(), next_seq: 0, next_write: 0, bytes: 0, closed: false }),
            work: Condvar::new(),
            ready: Condvar::new(),
        });
        let name = path.display().to_string();
        // Compression threads (one pass-through thread for the plain form keeps the writer simple).
        let workers = if chunked && compress { options.worker_count() } else { 1 };
        let mut spawned = 0;
        for i in 0..workers {
            let (s, st) = (shared.clone(), stats.clone());
            match std::thread::Builder::new().name(format!("raw-recorder-enc{i}")).spawn(move || encode_loop(s, st, chunked, compress)) {
                Ok(_) => spawned += 1,
                Err(e) if spawned > 0 => {
                    log::warn!("raw recording {name}: only {spawned} compression threads: {e}");
                    break;
                }
                Err(e) => return Err(e),
            }
        }
        let (writer_shared, writer_stats) = (shared.clone(), stats.clone());
        let writer_name = name.clone();
        let header_pending = chunked && offset == 0;
        let spawn = std::thread::Builder::new().name("raw-recorder".into()).spawn(move || write_loop(file, writer_shared, writer_stats, writer_name, header_pending));
        if let Err(e) = spawn {
            // Let the compression threads end.
            if let Ok(mut st) = shared.state.lock() {
                st.closed = true;
            }
            shared.work.notify_all();
            return Err(e);
        }
        #[cfg(test)]
        open_before_register_hook();
        registration.armed = false;
        stats.chunked.store(chunked, Ordering::Relaxed);
        Ok(Self { shared, stats, limit: queue_bytes.max(1 << 20), path: path.to_path_buf() })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn stats(&self) -> &Arc<RecordStats> {
        &self.stats
    }

    /// Queues one record. Never blocks on the disk or on the compression: a record that does not
    /// fit into the queue, or comes after a write error or a stop request, is dropped and counted.
    pub fn push(&self, record: Vec<u8>) {
        let len = record.len();
        // A chunk stores its length in a `u32` and readers refuse more than `MAX_RECORD`.
        let too_big = len > container::MAX_RECORD && self.stats.chunked.load(Ordering::Relaxed);
        let stopped = too_big || self.stats.stop.load(Ordering::Relaxed) || self.stats.error.lock().map(|e| e.is_some()).unwrap_or(true);
        let Ok(mut q) = self.shared.state.lock() else { return };
        if stopped || q.bytes + len > self.limit {
            drop(q);
            self.stats.records_dropped.fetch_add(1, Ordering::Relaxed);
            self.stats.bytes_dropped.fetch_add(len as u64, Ordering::Relaxed);
            return;
        }
        q.bytes += len;
        let seq = q.next_seq;
        q.next_seq += 1;
        q.input.push_back((seq, record));
        let queued = q.bytes as u64;
        drop(q);
        self.stats.queued_bytes.store(queued, Ordering::Relaxed);
        self.stats.max_queued_bytes.fetch_max(queued, Ordering::Relaxed);
        self.shared.work.notify_one();
    }
}

impl Drop for RawRecorder {
    fn drop(&mut self) {
        if let Ok(mut q) = self.shared.state.lock() {
            q.closed = true;
        }
        self.shared.work.notify_all();
        self.shared.ready.notify_all();
    }
}

/// Cuts `path` to `len` bytes.
fn truncate_to(path: &Path, len: u64) -> std::io::Result<()> {
    OpenOptions::new().write(true).open(path)?.set_len(len)
}

/// A compression thread: takes records in order of arrival, encodes them and hands them to the
/// writer, which puts them back in order.
fn encode_loop(shared: Arc<Shared>, stats: Arc<RecordStats>, chunked: bool, compress: bool) {
    let mut ctx: Option<zstd::bulk::Compressor<'static>> = None;
    loop {
        let (seq, record) = {
            let Ok(mut st) = shared.state.lock() else { return };
            loop {
                if let Some(next) = st.input.pop_front() {
                    break next;
                }
                if st.closed {
                    return;
                }
                st = match shared.work.wait(st) {
                    Ok(st) => st,
                    Err(_) => return,
                };
            }
        };
        let len = record.len();
        let ended = stats.stop.load(Ordering::Relaxed);
        let item = if ended {
            Item::Skipped(len)
        } else if !chunked {
            Item::Plain(record)
        } else {
            // A failing codec must not leave a gap in the sequence: the record is then dropped.
            match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| container::encode(record, compress, &mut ctx))) {
                Ok(e) => Item::Chunk(e),
                Err(_) => {
                    ctx = None;
                    Item::Skipped(len)
                }
            }
        };
        let Ok(mut st) = shared.state.lock() else { return };
        let first = seq == st.next_write;
        st.done.insert(seq, item);
        drop(st);
        if first {
            shared.ready.notify_one();
        }
    }
}

fn write_loop(file: File, shared: Arc<Shared>, stats: Arc<RecordStats>, name: String, mut header_pending: bool) {
    enum Next {
        Item(Item),
        /// Nothing ready: time to flush (and maybe sync) what was written.
        Idle,
        Closed,
    }
    let mut out = Some(BufWriter::with_capacity(4 << 20, file));
    // Written but not yet handed to the operating system / not yet synced to the disk.
    let (mut unflushed, mut unsynced) = (false, false);
    let mut last_sync = std::time::Instant::now();
    loop {
        let next = {
            let Ok(mut q) = shared.state.lock() else { break };
            loop {
                let want = q.next_write;
                if let Some(item) = q.done.remove(&want) {
                    q.next_write += 1;
                    q.bytes -= item.record_len();
                    stats.queued_bytes.store(q.bytes as u64, Ordering::Relaxed);
                    break Next::Item(item);
                }
                if q.closed && q.next_write == q.next_seq {
                    break Next::Closed;
                }
                if unflushed {
                    break Next::Idle;
                }
                if unsynced {
                    let left = SYNC_INTERVAL.saturating_sub(last_sync.elapsed());
                    if left.is_zero() {
                        break Next::Idle;
                    }
                    q = match shared.ready.wait_timeout(q, left) {
                        Ok((q, _)) => q,
                        Err(_) => return,
                    };
                } else {
                    q = match shared.ready.wait(q) {
                        Ok(q) => q,
                        Err(_) => return,
                    };
                }
            }
        };
        let item = match next {
            Next::Closed => break,
            Next::Idle => {
                let sync = unsynced && last_sync.elapsed() >= SYNC_INTERVAL;
                if let Some(w) = out.as_mut() {
                    let done = w.flush().and_then(|_| if sync { w.get_ref().sync_data() } else { Ok(()) });
                    if let Err(e) = done {
                        log::warn!("raw recording {name} stopped: {e}");
                        stats.set_error(e.to_string());
                        out = None;
                    }
                }
                unflushed = false;
                if sync || out.is_none() {
                    unsynced = false;
                    last_sync = std::time::Instant::now();
                }
                continue;
            }
            Next::Item(item) => item,
        };
        let len = item.record_len() as u64;
        let stop = stats.stop.load(Ordering::Relaxed);
        match (out.as_mut(), &item) {
            (Some(w), Item::Chunk(e)) if !stop => match write_header_once(w, &mut header_pending, &stats).and_then(|_| w.write_all(&e.header())).and_then(|_| w.write_all(&e.payload)) {
                Ok(()) => {
                    stats.bytes_written.fetch_add(e.file_len(), Ordering::Relaxed);
                    stats.bytes_in.fetch_add(len, Ordering::Relaxed);
                    stats.records_written.fetch_add(1, Ordering::Relaxed);
                    if e.codec == Codec::Zstd {
                        stats.records_compressed.fetch_add(1, Ordering::Relaxed);
                    }
                    (unflushed, unsynced) = (true, true);
                }
                Err(err) => {
                    write_failed(&stats, &name, &err, len);
                    out = None;
                }
            },
            (Some(w), Item::Plain(bytes)) if !stop => match w.write_all(bytes) {
                Ok(()) => {
                    stats.bytes_written.fetch_add(len, Ordering::Relaxed);
                    stats.bytes_in.fetch_add(len, Ordering::Relaxed);
                    stats.records_written.fetch_add(1, Ordering::Relaxed);
                    (unflushed, unsynced) = (true, true);
                }
                Err(err) => {
                    write_failed(&stats, &name, &err, len);
                    out = None;
                }
            },
            _ => {
                if stop && out.is_some() {
                    log::warn!("raw recording {name} stopped on request");
                    if let Some(mut w) = out.take() {
                        let _ = w.flush();
                    }
                }
                stats.records_dropped.fetch_add(1, Ordering::Relaxed);
                stats.bytes_dropped.fetch_add(len, Ordering::Relaxed);
            }
        }
    }
    if let Some(mut w) = out.take() {
        if let Err(e) = w.flush().and_then(|_| w.get_ref().sync_data()) {
            log::warn!("raw recording {name}: {e}");
            stats.set_error(e.to_string());
        }
    }
    stats.finished.store(true, Ordering::SeqCst);
}

/// Writes the file header of a new chunked file before its first chunk.
fn write_header_once(w: &mut BufWriter<File>, pending: &mut bool, stats: &RecordStats) -> std::io::Result<()> {
    if *pending {
        w.write_all(&container::MAGIC)?;
        *pending = false;
        stats.bytes_written.fetch_add(container::MAGIC.len() as u64, Ordering::Relaxed);
    }
    Ok(())
}

fn write_failed(stats: &RecordStats, name: &str, e: &std::io::Error, len: u64) {
    log::warn!("raw recording {name} stopped: {e}");
    stats.set_error(e.to_string());
    stats.records_dropped.fetch_add(1, Ordering::Relaxed);
    stats.bytes_dropped.fetch_add(len, Ordering::Relaxed);
}

/// `len` bytes of the recording `path` from file offset `start`, as the plain stream of the
/// driver's records: chunked files are decoded, old plain files read as they are. `start` and
/// `start + len` are the bounds a capture session recorded (`start_offset`, `bytes_written`), so
/// for a chunked file they lie on chunk boundaries (a session after the first starts at a chunk,
/// the first one after the file header).
pub fn open_span(path: &Path, start: u64, len: u64) -> std::io::Result<Box<dyn std::io::Read + Send>> {
    use std::io::{BufReader, Read, Seek, SeekFrom};
    let mut f = File::open(path)?;
    let mut head = [0u8; 8];
    let mut n = 0;
    while n < head.len() {
        match f.read(&mut head[n..])? {
            0 => break,
            k => n += k,
        }
    }
    let chunked = container::is_chunked(&head[..n])?;
    f.seek(SeekFrom::Start(start))?;
    let reader = BufReader::with_capacity(4 << 20, f).take(len);
    Ok(if !chunked {
        Box::new(reader)
    } else if start == 0 {
        // The file header is part of the first session's bytes: skip it.
        Box::new(container::RecordReader::new(reader)?)
    } else {
        Box::new(container::RecordReader::chunked(reader))
    })
}

/// The whole recording `path` as plain bytes, in memory (see [`open_span`]; small recordings and
/// the analysis tools).
pub fn read_file(path: impl AsRef<Path>) -> std::io::Result<Vec<u8>> {
    use std::io::Read;
    let mut bytes = Vec::new();
    open_file(path.as_ref())?.read_to_end(&mut bytes)?;
    Ok(bytes)
}

/// The whole recording `path` as the plain stream (see [`open_span`]).
pub fn open_file(path: &Path) -> std::io::Result<Box<dyn std::io::Read + Send>> {
    open_span(path, 0, std::fs::metadata(path)?.len())
}

/// Waits until every recording in `stats` has finished writing, at most `limit`. `true` when all
/// did.
pub fn wait_finished(stats: &[Arc<RecordStats>], limit: std::time::Duration) -> bool {
    let t0 = std::time::Instant::now();
    loop {
        if stats.iter().all(|s| s.finished.load(Ordering::SeqCst)) {
            return true;
        }
        if t0.elapsed() >= limit {
            return false;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
}

/// Whether this process has a writer of `path` that has not finished and closed its file.
/// A save uses this before publishing a copy of a staged recording.
pub fn recording_is_active(path: &Path) -> bool {
    let key = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
    active_writers().iter().any(|(p, s)| *p == key && !s.finished.load(Ordering::SeqCst))
}

/// Removes `path` only when no writer of it in this process is still active. The registry lock
/// stays held through the removal, so a new recorder of the same path cannot register meanwhile.
/// `Ok(false)` means an active writer made the caller keep the file. This is the last step of a
/// save's raw-file move, after the destination has been verified byte for byte.
pub fn remove_recording_if_finished(path: &Path) -> std::io::Result<bool> {
    let key = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
    let mut active = active_writers();
    if active.iter().any(|(p, s)| *p == key && !s.finished.load(Ordering::SeqCst)) {
        return Ok(false);
    }
    match std::fs::remove_file(path) {
        Ok(()) => {}
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => return Err(e),
    }
    active.retain(|(p, _)| *p != key);
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;

    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("scancraft-rec-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    const PLAIN: RecorderOptions = RecorderOptions { compress: false, threads: 1 };

    fn finish(rec: RawRecorder, stats: &Arc<RecordStats>) {
        drop(rec);
        assert!(wait_finished(&[stats.clone()], std::time::Duration::from_secs(60)));
    }

    #[test]
    fn a_raw_source_is_removed_only_when_its_writer_is_finished() {
        let path = temp("remove-active").join("raw.bin");
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, b"the recording").unwrap();
        let key = std::path::absolute(&path).unwrap();
        let stats = RecordStats::new();
        active_writers().push((key.clone(), stats.clone()));
        assert!(recording_is_active(&path));
        assert!(!remove_recording_if_finished(&path).unwrap(), "the active source stays");
        assert_eq!(std::fs::read(&path).unwrap(), b"the recording");
        stats.finished.store(true, Ordering::SeqCst);
        assert!(!recording_is_active(&path));
        assert!(remove_recording_if_finished(&path).unwrap());
        assert!(!path.exists());
        assert!(!active_writers().iter().any(|(p, _)| *p == key));
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    #[test]
    fn an_append_cannot_be_unlinked_between_its_open_and_registration() {
        let path = temp("append-open-race").join("raw.bin");
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, b"old").unwrap();
        let entered = Arc::new(std::sync::Barrier::new(2));
        let resume = Arc::new(std::sync::Barrier::new(2));
        let (tx, rx) = std::sync::mpsc::channel();
        let (thread_entered, thread_resume) = (entered.clone(), resume.clone());
        let thread_path = path.clone();
        let thread = std::thread::spawn(move || {
            OPEN_BEFORE_REGISTER.with(|slot| *slot.borrow_mut() = Some((thread_entered, thread_resume)));
            let stats = RecordStats::new();
            let opened = RawRecorder::open_with(&thread_path, true, stats.clone(), 1 << 20, PLAIN);
            tx.send((opened, stats)).unwrap();
        });
        entered.wait();
        let removed_while_opening = remove_recording_if_finished(&path).unwrap();
        resume.wait();
        let (opened, stats) = rx.recv().unwrap();
        let recorder = opened.unwrap();
        recorder.push(b"tail".to_vec());
        finish(recorder, &stats);
        thread.join().unwrap();
        assert!(!removed_while_opening, "the append was not registered yet, so its only file was unlinked");
        assert_eq!(decoded(&path), b"oldtail", "the appended tail reaches the named file");
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    /// The decoded records of `path`.
    fn decoded(path: &Path) -> Vec<u8> {
        let mut v = Vec::new();
        open_file(path).unwrap().read_to_end(&mut v).unwrap();
        v
    }

    /// The codecs of the chunks of a chunked file, in order.
    fn codecs(path: &Path) -> Vec<(Codec, usize, usize)> {
        let bytes = std::fs::read(path).unwrap();
        assert_eq!(&bytes[..8], &container::MAGIC);
        let (mut at, mut out) = (8, Vec::new());
        while at < bytes.len() {
            let codec = if bytes[at] == 0 { Codec::Stored } else { Codec::Zstd };
            let payload = u32::from_le_bytes(bytes[at + 2..at + 6].try_into().unwrap()) as usize;
            let record = u32::from_le_bytes(bytes[at + 6..at + 10].try_into().unwrap()) as usize;
            out.push((codec, payload, record));
            at += container::CHUNK_HEADER + payload;
        }
        assert_eq!(at, bytes.len());
        out
    }

    fn wait_until(f: impl Fn() -> bool) -> bool {
        let t0 = std::time::Instant::now();
        while !f() {
            if t0.elapsed() > std::time::Duration::from_secs(5) {
                return false;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        true
    }

    /// A recorder that never gets a record leaves an empty file (the header comes with the first
    /// chunk), counts no bytes, and the file can be replaced or appended to later.
    #[test]
    fn an_empty_recording_stays_an_empty_file() {
        let dir = temp("empty");
        let path = dir.join("raw.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path, false, stats.clone(), 1 << 20).unwrap();
        finish(rec, &stats);
        assert_eq!(std::fs::metadata(&path).unwrap().len(), 0);
        assert_eq!(stats.bytes_written.load(Ordering::Relaxed), 0);
        assert_eq!(stats.records_written.load(Ordering::Relaxed), 0);
        // Recorded again without append: the empty file is replaced, header and record follow.
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path, false, stats.clone(), 1 << 20).unwrap();
        rec.push(vec![7u8; 1000]);
        finish(rec, &stats);
        assert_eq!(stats.start_offset.load(Ordering::Relaxed), 0);
        assert_eq!(&std::fs::read(&path).unwrap()[..8], &container::MAGIC);
        assert_eq!(decoded(&path), vec![7u8; 1000]);
        // Appending to an empty file also writes the header once.
        let path2 = dir.join("raw2.bin");
        std::fs::write(&path2, b"").unwrap();
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path2, true, stats.clone(), 1 << 20).unwrap();
        rec.push(vec![1u8; 100]);
        finish(rec, &stats);
        assert_eq!(decoded(&path2), vec![1u8; 100]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A record the chunk format cannot hold is dropped and counted, not written unreadable.
    #[test]
    fn a_record_over_the_chunk_limit_is_dropped() {
        let dir = temp("toobig");
        let path = dir.join("raw.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open_with(&path, false, stats.clone(), (container::MAX_RECORD + (64 << 20)) as usize, RecorderOptions { compress: true, threads: 1 }).unwrap();
        rec.push(vec![0u8; container::MAX_RECORD + 1]);
        rec.push(vec![5u8; 10]);
        finish(rec, &stats);
        assert_eq!(stats.records_dropped.load(Ordering::Relaxed), 1);
        assert_eq!(stats.records_written.load(Ordering::Relaxed), 1);
        assert_eq!(decoded(&path), vec![5u8; 10]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn records_are_written_in_order_and_appended() {
        let dir = temp("order");
        let path = dir.join("pass-1").join("raw.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path, false, stats.clone(), 1 << 20).unwrap();
        for i in 0..100u8 {
            rec.push(vec![i; 100]);
        }
        finish(rec, &stats);
        let bytes = decoded(&path);
        assert_eq!(bytes.len(), 10_000);
        assert!(bytes.chunks(100).enumerate().all(|(i, c)| c.iter().all(|&b| b == i as u8)));
        let s = stats.snapshot();
        assert_eq!((s.records_written, s.records_dropped, s.start_offset, s.bytes_in), (100, 0, 0, Some(10_000)));
        assert_eq!(s.bytes_written, std::fs::metadata(&path).unwrap().len(), "the counter is the size of the file, header included");
        assert_eq!(s.container.as_deref(), Some("chunked-1"));

        let again = RecordStats::new();
        let rec = RawRecorder::open(&path, true, again.clone(), 1 << 20).unwrap();
        rec.push(vec![7; 10]);
        finish(rec, &again);
        let all = decoded(&path);
        assert_eq!(all.len(), 10_010);
        assert_eq!(&all[10_000..], &[7u8; 10]);
        assert_eq!(again.snapshot().start_offset, s.bytes_written, "the continuation starts where the first recording ended");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn many_threads_keep_the_order_and_every_byte() {
        let dir = temp("threads");
        let path = dir.join("raw.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open_with(&path, false, stats.clone(), 64 << 20, RecorderOptions { compress: true, threads: 4 }).unwrap();
        let mut expected = Vec::new();
        for i in 0..400u64 {
            // Sizes from tiny to 300 kB, so the threads finish out of order.
            let record = synth::small_record(1 + (i as usize * 7919) % 300_000, i);
            expected.extend_from_slice(&record);
            rec.push(record);
        }
        finish(rec, &stats);
        let s = stats.snapshot();
        assert_eq!((s.records_written, s.records_dropped), (400, 0));
        assert_eq!(decoded(&path), expected);
        assert_eq!(s.bytes_in, Some(expected.len() as u64));
        assert!(s.compression_ratio.unwrap() > 1.5, "{:?}", s.compression_ratio);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_full_queue_drops_records_instead_of_blocking() {
        let dir = temp("full");
        let path = dir.join("raw.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path, false, stats.clone(), 1 << 20).unwrap();
        // 16 MB at once into a 1 MB queue: what does not fit is dropped, nothing waits.
        // Generate the burst first. Otherwise a fast writer can drain the queue
        // while the producer is still creating the next synthetic record.
        let burst: Vec<_> = (0..64).map(|i| synth::small_record(256 << 10, i)).collect();
        let t0 = std::time::Instant::now();
        for record in burst {
            rec.push(record);
        }
        assert!(t0.elapsed() < std::time::Duration::from_secs(2), "push never waits for the disk");
        finish(rec, &stats);
        let s = stats.snapshot();
        assert_eq!(s.records_written + s.records_dropped, 64);
        assert!(s.records_dropped > 0, "a 1 MB queue cannot take 16 MB at once");
        assert_eq!(s.bytes_dropped, s.records_dropped * (256 << 10), "input bytes of the dropped records");
        assert_eq!(s.bytes_in, Some(s.records_written * (256 << 10)), "input bytes of the written records, counted apart from the file bytes");
        assert_eq!(std::fs::metadata(&path).unwrap().len(), s.bytes_written);
        assert!(s.bytes_written < s.bytes_in.unwrap(), "compressible records took less room in the file");
        assert!(s.max_queued_bytes <= 1 << 20, "the queue limit counts input bytes");
        assert_eq!(decoded(&path).len() as u64, s.bytes_in.unwrap());

        // A stop request ends the writing; later records are counted as dropped.
        let stopped = RecordStats::new();
        let rec = RawRecorder::open(&dir.join("b.bin"), false, stopped.clone(), 1 << 20).unwrap();
        rec.push(vec![1; 10]);
        assert!(wait_until(|| stopped.records_written.load(Ordering::Relaxed) == 1));
        stopped.stop.store(true, Ordering::Relaxed);
        rec.push(vec![1; 10]);
        finish(rec, &stopped);
        let s = stopped.snapshot();
        assert_eq!((s.records_written, s.records_dropped, s.stopped_early), (1, 1, true));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_record_that_does_not_shrink_is_stored_as_it_is() {
        let dir = temp("mixed");
        let path = dir.join("raw.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path, false, stats.clone(), 64 << 20).unwrap();
        let noise = synth::frame(synth::FrameKind::AllNoise, 1);
        let dark = synth::frame(synth::FrameKind::Laser { sigma: 1.5 }, 2);
        let tiny = vec![5u8; 10];
        let order = [&dark, &noise, &tiny, &dark, &noise];
        for r in order {
            rec.push(r.clone());
        }
        finish(rec, &stats);
        let chunks = codecs(&path);
        let kinds: Vec<Codec> = chunks.iter().map(|c| c.0).collect();
        assert_eq!(kinds, [Codec::Zstd, Codec::Stored, Codec::Stored, Codec::Zstd, Codec::Stored], "compressed only where it saves space");
        assert_eq!(chunks[1].1, noise.len(), "a stored record costs only the 10 byte header");
        assert!(chunks[0].1 < dark.len() / 2);
        let expected: Vec<u8> = order.iter().flat_map(|r| r.iter().copied()).collect();
        assert!(decoded(&path) == expected, "bit-identical");
        let s = stats.snapshot();
        assert_eq!((s.records_written, s.records_compressed), (5, Some(2)));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn synthetic_frames_round_trip_bit_identical() {
        use synth::FrameKind::*;
        let dir = temp("frames");
        let path = dir.join("raw.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path, false, stats.clone(), 256 << 20).unwrap();
        let mut expected = Vec::new();
        for (i, kind) in [Laser { sigma: 0.7 }, Laser { sigma: 3.0 }, AllNoise, Bright].into_iter().enumerate() {
            let f = synth::frame(kind, i as u64);
            assert_eq!(f.len(), synth::FRAME_BYTES);
            expected.extend_from_slice(&f);
            rec.push(f);
        }
        finish(rec, &stats);
        assert_eq!(stats.snapshot().records_dropped, 0);
        assert!(decoded(&path) == expected);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_old_plain_recording_still_reads() {
        let dir = temp("old");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("raw.bin");
        // The bytes of a POP 4 recording as written before the compression: no header.
        let mut old = Vec::new();
        for i in 0..20u8 {
            old.extend_from_slice(&[0x44, 0x33, 0x22, 0x11, 100, 0, 0, 0]);
            old.extend(std::iter::repeat_n(i, 100));
        }
        std::fs::write(&path, &old).unwrap();
        assert_eq!(decoded(&path), old);
        // A session span of it (offset and length of the capture record) is read as bytes.
        let mut part = Vec::new();
        open_span(&path, 108 * 5, 108 * 3).unwrap().read_to_end(&mut part).unwrap();
        assert_eq!(part, &old[108 * 5..108 * 8]);
        // Also through the reader on any stream and on a slice, and a short or empty file.
        let mut v = Vec::new();
        container::RecordReader::new(&old[..]).unwrap().read_to_end(&mut v).unwrap();
        assert_eq!(v, old);
        assert!(matches!(container::unpack(&old).unwrap(), std::borrow::Cow::Borrowed(_)));
        for short in [&b""[..], &b"abc"[..], &old[..7]] {
            assert_eq!(container::unpack(short).unwrap().as_ref(), short);
        }
        // A newer container version is refused instead of read as bytes.
        let mut future = container::MAGIC.to_vec();
        future[7] = 9;
        assert!(container::unpack(&future).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn appending_to_an_old_plain_recording_keeps_it_plain() {
        let dir = temp("append-old");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("raw.bin");
        std::fs::write(&path, vec![0x44u8; 5000]).unwrap();
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path, true, stats.clone(), 1 << 20).unwrap();
        rec.push(vec![7; 300]);
        finish(rec, &stats);
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(bytes.len(), 5300, "plain bytes, no header, no chunk");
        assert_eq!(&bytes[5000..], &[7u8; 300]);
        let s = stats.snapshot();
        assert_eq!((s.start_offset, s.bytes_written, s.bytes_in, s.container.as_deref()), (5000, 300, Some(300), Some("plain")));
        assert_eq!(decoded(&path), bytes);
        // The explicit plain option writes the old form for a new file too.
        let new = dir.join("new.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open_with(&new, false, stats.clone(), 1 << 20, PLAIN).unwrap();
        rec.push(vec![1; 50]);
        finish(rec, &stats);
        assert_eq!(std::fs::read(&new).unwrap(), vec![1u8; 50]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_continued_recording_is_read_whole_or_by_session() {
        let dir = temp("append-new");
        let path = dir.join("raw.bin");
        let record = |n: u8| synth::small_record(50_000 + n as usize, n as u64);
        let first = RecordStats::new();
        let rec = RawRecorder::open(&path, false, first.clone(), 8 << 20).unwrap();
        (0..5).for_each(|n| rec.push(record(n)));
        finish(rec, &first);
        let second = RecordStats::new();
        let rec = RawRecorder::open(&path, true, second.clone(), 8 << 20).unwrap();
        (5..9).for_each(|n| rec.push(record(n)));
        finish(rec, &second);
        let (a, b) = (first.snapshot(), second.snapshot());
        assert_eq!((a.start_offset, b.start_offset), (0, a.bytes_written));
        assert_eq!(std::fs::metadata(&path).unwrap().len(), a.bytes_written + b.bytes_written, "no second file header");
        let all: Vec<u8> = (0..9).flat_map(record).collect();
        assert!(decoded(&path) == all);
        // Each session by its own span, as the replay reads them.
        let mut s1 = Vec::new();
        open_span(&path, a.start_offset, a.bytes_written).unwrap().read_to_end(&mut s1).unwrap();
        assert!(s1 == (0..5).flat_map(record).collect::<Vec<u8>>());
        let mut s2 = Vec::new();
        open_span(&path, b.start_offset, b.bytes_written).unwrap().read_to_end(&mut s2).unwrap();
        assert!(s2 == (5..9).flat_map(record).collect::<Vec<u8>>());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_chunk_cut_by_a_crash_is_dropped_on_append_and_ignored_on_read() {
        let dir = temp("torn");
        let path = dir.join("raw.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path, false, stats.clone(), 8 << 20).unwrap();
        for n in 0..4 {
            rec.push(synth::small_record(40_000, n));
        }
        finish(rec, &stats);
        let whole = std::fs::read(&path).unwrap();
        let ends: Vec<usize> = codecs(&path).iter().scan(8, |at, c| {
            *at += container::CHUNK_HEADER + c.1;
            Some(*at)
        }).collect();
        // Cut inside the last chunk's payload, and inside the header of a chunk.
        for cut in [ends[3] - 5, ends[2] + 4] {
            std::fs::write(&path, &whole[..cut]).unwrap();
            let kept = ends.iter().copied().filter(|&e| e <= cut).max().unwrap();
            let expect: Vec<u8> = (0..ends.iter().filter(|&&e| e <= cut).count() as u64).flat_map(|n| synth::small_record(40_000, n)).collect();
            assert!(decoded(&path) == expect, "reads up to the last whole chunk");
            let again = RecordStats::new();
            let rec = RawRecorder::open(&path, true, again.clone(), 8 << 20).unwrap();
            assert_eq!(again.start_offset.load(Ordering::Relaxed), kept as u64, "the half chunk is cut off before appending");
            rec.push(vec![9; 1000]);
            finish(rec, &again);
            let mut expect = expect;
            expect.extend_from_slice(&[9; 1000]);
            assert!(decoded(&path) == expect);
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_damaged_chunk_is_an_error_not_garbage() {
        let mut file = container::MAGIC.to_vec();
        file.extend_from_slice(&[9, 0, 4, 0, 0, 0, 4, 0, 0, 0, 1, 2, 3, 4]); // unknown codec 9
        assert!(container::unpack(&file).is_err());
        let mut file = container::MAGIC.to_vec();
        file.extend_from_slice(&[1, 0, 4, 0, 0, 0, 100, 0, 0, 0, 1, 2, 3, 4]); // zstd garbage
        assert!(container::unpack(&file).is_err());
    }

    #[test]
    fn the_counters_serialise_as_optional_fields() {
        // A capture record of before the compression has none of them and still reads.
        let old: RecordSnapshot = serde_json::from_str(r#"{"bytes_written":100,"records_written":2,"finished":true}"#).unwrap();
        assert_eq!((old.bytes_in, old.container.clone(), old.compression_ratio), (None, None, None));
        let json = serde_json::to_value(&old).unwrap();
        assert!(json.get("bytes_in").is_none() && json.get("compression_ratio").is_none(), "absent stays absent");

        let dir = temp("snapshot");
        let path = dir.join("raw.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path, false, stats.clone(), 8 << 20).unwrap();
        rec.push(vec![0; 100_000]);
        finish(rec, &stats);
        let json = serde_json::to_value(stats.snapshot()).unwrap();
        assert_eq!(json["bytes_in"], 100_000);
        assert_eq!(json["records_compressed"], 1);
        assert_eq!(json["container"], "chunked-1");
        assert!(json["compression_ratio"].as_f64().unwrap() > 100.0);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_new_recording_never_replaces_an_existing_one() {
        // A pass id used again after a crash: its raw.bin holds the only copy of that scan.
        let dir = temp("exists");
        let path = dir.join("pass-3").join("raw.bin");
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, vec![9u8; 5000]).unwrap();
        let err = RawRecorder::open(&path, false, RecordStats::new(), 1 << 20).err().expect("refused");
        assert_eq!(err.kind(), std::io::ErrorKind::AlreadyExists);
        assert_eq!(std::fs::read(&path).unwrap(), vec![9u8; 5000], "the earlier recording is untouched");
        // An empty file may be replaced, and takes the new form.
        let empty = dir.join("empty.bin");
        std::fs::write(&empty, b"").unwrap();
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&empty, false, stats.clone(), 1 << 20).unwrap();
        rec.push(vec![1; 10]);
        finish(rec, &stats);
        assert_eq!(decoded(&empty), vec![1u8; 10]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_continuation_waits_for_the_earlier_writer_of_its_file() {
        // Stop with a backlog in the queue, then Continue at once: the second recorder must not
        // write while the first one still drains, and starts where the first one ended.
        let dir = temp("drain");
        let path = dir.join("raw.bin");
        let first = RecordStats::new();
        let rec = RawRecorder::open(&path, false, first.clone(), DEFAULT_QUEUE_BYTES).unwrap();
        const RECORDS: usize = 96;
        for i in 0..RECORDS {
            rec.push(vec![(i % 200) as u8; 1 << 20]);
        }
        drop(rec);
        let second = RecordStats::new();
        let rec = RawRecorder::open(&path, true, second.clone(), DEFAULT_QUEUE_BYTES).unwrap();
        assert!(first.finished.load(Ordering::SeqCst), "the earlier writer finished before the file was opened again");
        let written = first.bytes_written.load(Ordering::Relaxed);
        assert_eq!(first.records_written.load(Ordering::Relaxed), RECORDS as u64, "nothing of the first session was dropped");
        assert_eq!(first.bytes_in.load(Ordering::Relaxed), (RECORDS as u64) << 20);
        assert_eq!(second.start_offset.load(Ordering::Relaxed), written);
        for _ in 0..4 {
            rec.push(vec![0xEE; 1 << 20]);
        }
        finish(rec, &second);
        let bytes = decoded(&path);
        assert_eq!(bytes.len(), (RECORDS + 4) << 20);
        let split = RECORDS << 20;
        assert!(bytes[split..].iter().all(|&b| b == 0xEE), "the continuation is intact after the first session");
        assert!(bytes[..split].chunks(1 << 20).enumerate().all(|(i, c)| c.iter().all(|&b| b == (i % 200) as u8)));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn written_records_reach_the_file_while_recording() {
        // A crash of the app must not lose what was already written: the buffer is handed to the
        // operating system whenever the queue runs empty, not only at the end.
        let dir = temp("flush");
        let path = dir.join("raw.bin");
        let stats = RecordStats::new();
        let rec = RawRecorder::open(&path, false, stats.clone(), 1 << 20).unwrap();
        for i in 0..10u8 {
            rec.push(vec![i; 1000]);
        }
        assert!(
            wait_until(|| stats.records_written.load(Ordering::Relaxed) == 10 && std::fs::metadata(&path).map(|m| m.len()).unwrap_or(0) == stats.bytes_written.load(Ordering::Relaxed)),
            "the records are in the file before the recording ends"
        );
        assert!(!stats.finished.load(Ordering::SeqCst));
        assert_eq!(decoded(&path).len(), 10_000);
        finish(rec, &stats);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_unwritable_path_is_an_error_at_open() {
        let dir = temp("bad");
        std::fs::create_dir_all(&dir).unwrap();
        // A folder where the file should be.
        let path = dir.join("raw.bin");
        std::fs::create_dir_all(&path).unwrap();
        assert!(RawRecorder::open(&path, false, RecordStats::new(), 1 << 20).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
