//! A bounded, in-order frame pipeline: worker threads do a pipeline's stateless per-frame work
//! ([`FramePreparer`]), and the sequential stage (pairing, pose, tracking, fusion) receives the
//! frames in arrival order with that work done.
//!
//! Why it stays deterministic: preparation only reads the frame and fixed settings, and the
//! sequential stage never sees two frames out of order; how long a job took cannot change what
//! the pipeline computes. The result is byte-for-byte the sequential pipeline's result (test
//! `the_parallel_pipeline_computes_what_the_sequential_one_does`).
//!
//! Latency: the window bounds how many frames are in flight. When it is full the caller drops the
//! *oldest waiting device frame* (the "newest frame" policy the live worker already had), so a
//! frame the sequential stage takes next is at most a window of frames old.

use crate::{FramePreparer, PreparedFrame};
use scancraft_core::SensorFrame;
use std::collections::{BTreeMap, VecDeque};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Condvar, Mutex};

struct Job {
    seq: u64,
    frame: SensorFrame,
    /// `false`: only keep the frame's place in the order.
    prepare: bool,
}

struct Done {
    seq: u64,
    frame: SensorFrame,
    prepared: Option<PreparedFrame>,
}

/// One frame that has been through the workers, in submission order.
pub struct PreparedInput {
    pub seq: u64,
    pub frame: SensorFrame,
    /// `None` if the preparer found nothing to do for this frame (then process it as before).
    pub prepared: Option<PreparedFrame>,
}

/// Shared work queue for the worker threads.
struct Queue {
    jobs: Mutex<VecDeque<Job>>,
    ready: Condvar,
    stop: AtomicBool,
}

impl Queue {
    fn push(&self, job: Job) {
        self.jobs.lock().unwrap_or_else(|e| e.into_inner()).push_back(job);
        self.ready.notify_one();
    }

    fn pop(&self) -> Option<Job> {
        let mut jobs = self.jobs.lock().unwrap_or_else(|e| e.into_inner());
        loop {
            if let Some(job) = jobs.pop_front() {
                return Some(job);
            }
            if self.stop.load(Ordering::Acquire) {
                return None;
            }
            jobs = self.ready.wait(jobs).unwrap_or_else(|e| e.into_inner());
        }
    }

    fn shutdown(&self) {
        self.stop.store(true, Ordering::Release);
        self.ready.notify_all();
    }
}

/// The pool: `workers` threads preparing frames, results handed back in submission order.
pub struct ParallelFrames {
    queue: Arc<Queue>,
    done: mpsc::Receiver<Done>,
    workers: Vec<std::thread::JoinHandle<()>>,
    /// Results that arrived early, by sequence number.
    ordered: BTreeMap<u64, Done>,
    next_submit: u64,
    next_return: u64,
    inflight: usize,
    window: usize,
}

impl ParallelFrames {
    /// `window` is the most frames in flight (submitted and not yet returned); at least 1.
    /// `thread_name` is the prefix of the worker thread names, for profiling.
    pub fn new(preparer: Box<dyn FramePreparer>, workers: usize, window: usize, thread_name: &str) -> Self {
        Self::with_wakeup(preparer, workers, window, thread_name, None)
    }

    /// [`new`](Self::new) with a callback every worker runs after it has handed a result back, so
    /// an async caller can wait for "a frame is ready" next to "a device frame arrived" instead of
    /// blocking in [`next`](Self::next) (`tokio::sync::Notify::notify_one` is what the app passes).
    /// It runs on the worker thread: keep it short and never block in it.
    pub fn with_wakeup(preparer: Box<dyn FramePreparer>, workers: usize, window: usize, thread_name: &str, wakeup: Option<Arc<dyn Fn() + Send + Sync>>) -> Self {
        let queue = Arc::new(Queue { jobs: Mutex::new(VecDeque::new()), ready: Condvar::new(), stop: AtomicBool::new(false) });
        let (done_tx, done) = mpsc::channel::<Done>();
        let preparer: Arc<dyn FramePreparer> = Arc::from(preparer);
        let workers_n = workers.max(1);
        let workers: Vec<_> = (0..workers_n)
            .map(|i| {
                let queue = Arc::clone(&queue);
                let preparer = Arc::clone(&preparer);
                let done_tx = done_tx.clone();
                let wakeup = wakeup.clone();
                std::thread::Builder::new()
                    .name(format!("{thread_name}-{i}"))
                    .spawn(move || {
                        while let Some(job) = queue.pop() {
                            // A panic here must not take the frame with it: its number would never
                            // come back and the caller would wait for it for good. Handed back
                            // unprepared, the sequential stage does the work itself, and if it
                            // panics too, it does so where the end of the pass is reported.
                            let prepared = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                                job.prepare.then(|| preparer.prepare(&job.frame)).flatten()
                            }))
                            .unwrap_or_else(|_| {
                                log::error!("frame pool: preparing frame {} panicked", job.frame.frame_index);
                                None
                            });
                            if done_tx.send(Done { seq: job.seq, frame: job.frame, prepared }).is_err() {
                                break;
                            }
                            if let Some(wake) = &wakeup {
                                wake();
                            }
                        }
                    })
                    .expect("frame pool thread")
            })
            .collect();
        drop(done_tx);
        Self { queue, done, workers, ordered: BTreeMap::new(), next_submit: 0, next_return: 0, inflight: 0, window: window.max(1) }
    }

    pub fn workers(&self) -> usize {
        self.workers.len()
    }

    pub fn window(&self) -> usize {
        self.window
    }

    /// Submitted frames not yet returned.
    pub fn inflight(&self) -> usize {
        self.inflight
    }

    /// Queues a frame if the window has room. Returns the sequence number, or `None` when the
    /// window is full (the caller drops the frame; the newest-frame policy).
    pub fn try_submit(&mut self, frame: SensorFrame) -> Option<u64> {
        self.submit(frame, true)
    }

    /// [`try_submit`](Self::try_submit) for a frame nobody will process (a paused capture): it
    /// comes back in its place in the order, unprepared, at no cost.
    pub fn try_submit_unprepared(&mut self, frame: SensorFrame) -> Option<u64> {
        self.submit(frame, false)
    }

    fn submit(&mut self, frame: SensorFrame, prepare: bool) -> Option<u64> {
        if self.inflight >= self.window {
            return None;
        }
        let seq = self.next_submit;
        self.next_submit += 1;
        self.inflight += 1;
        self.queue.push(Job { seq, frame, prepare });
        Some(seq)
    }

    /// Blocks until the next frame in submission order is ready, or all workers are gone.
    pub fn next(&mut self) -> Option<PreparedInput> {
        loop {
            if let Some(done) = self.take_ordered() {
                return Some(done);
            }
            let done = self.done.recv().ok()?;
            self.ordered.insert(done.seq, done);
        }
    }

    /// Returns the next frame in order if it is ready already, without waiting; otherwise drains
    /// what arrived and returns `None`.
    pub fn try_next(&mut self) -> Option<PreparedInput> {
        if let Some(done) = self.take_ordered() {
            return Some(done);
        }
        while let Ok(done) = self.done.try_recv() {
            self.ordered.insert(done.seq, done);
        }
        self.take_ordered()
    }

    fn take_ordered(&mut self) -> Option<PreparedInput> {
        let done = self.ordered.remove(&self.next_return)?;
        self.next_return += 1;
        self.inflight -= 1;
        Some(PreparedInput { seq: done.seq, frame: done.frame, prepared: done.prepared })
    }
}

impl Drop for ParallelFrames {
    fn drop(&mut self) {
        self.queue.shutdown();
        for worker in self.workers.drain(..) {
            let _ = worker.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::PreparedGeometry;
    use scancraft_core::PointCloud;
    use std::sync::atomic::AtomicU64;
    use std::time::Duration;

    /// A preparer whose job time decreases with the sequence number's parity, so results come
    /// back out of order; it reports which frame it saw.
    struct Jittery {
        calls: Arc<AtomicU64>,
    }

    impl FramePreparer for Jittery {
        fn prepare(&self, frame: &SensorFrame) -> Option<PreparedFrame> {
            self.calls.fetch_add(1, Ordering::Relaxed);
            // Later frames finish faster: the first results are the last submissions.
            std::thread::sleep(Duration::from_millis(((frame.frame_index % 4) * 3) as u64));
            let mut cloud = PointCloud::new();
            cloud.push(scancraft_core::Point3D::new([frame.frame_index as f32, 0.0, 0.0]));
            Some(PreparedFrame { geometry_prepared: true, geometry: Some(PreparedGeometry::Cloud(cloud)), pose: None })
        }
    }

    fn frame(i: u64) -> SensorFrame {
        SensorFrame::new(i, i * 10)
    }

    #[test]
    fn frames_come_back_in_submission_order_whatever_the_worker_timing() {
        let calls = Arc::new(AtomicU64::new(0));
        let mut pool = ParallelFrames::new(Box::new(Jittery { calls: Arc::clone(&calls) }), 3, 8, "test-prep");
        for i in 0..8 {
            assert!(pool.try_submit(frame(i)).is_some());
        }
        let mut seen = Vec::new();
        for _ in 0..8 {
            let input = pool.next().expect("a prepared frame");
            let Some(PreparedFrame { geometry: Some(PreparedGeometry::Cloud(cloud)), .. }) = input.prepared else { panic!("prepared cloud") };
            assert_eq!(cloud.points[0].position[0], input.seq as f32, "the frame belongs to its slot");
            seen.push(input.seq);
        }
        assert_eq!(seen, (0..8).collect::<Vec<_>>());
        assert_eq!(calls.load(Ordering::Relaxed), 8);
        assert_eq!(pool.inflight(), 0);
    }

    #[test]
    fn a_full_window_refuses_new_frames_until_one_is_returned() {
        let calls = Arc::new(AtomicU64::new(0));
        let mut pool = ParallelFrames::new(Box::new(Jittery { calls: Arc::clone(&calls) }), 2, 2, "test-prep");
        assert!(pool.try_submit(frame(0)).is_some());
        assert!(pool.try_submit(frame(1)).is_some());
        assert!(pool.try_submit(frame(2)).is_none(), "window of two");
        let first = pool.next().unwrap();
        assert_eq!(first.seq, 0);
        assert!(pool.try_submit(frame(2)).is_some(), "a returned frame makes room");
        assert_eq!((pool.next().unwrap().seq, pool.next().unwrap().seq), (1, 2));
    }

    /// Panics on every third frame.
    struct Panicking(Jittery);

    impl FramePreparer for Panicking {
        fn prepare(&self, frame: &SensorFrame) -> Option<PreparedFrame> {
            assert!(frame.frame_index % 3 != 1, "a preparer panic (expected in this test)");
            self.0.prepare(frame)
        }
    }

    #[test]
    fn a_panic_while_preparing_returns_the_frame_unprepared_and_the_pool_goes_on() {
        let preparer = Panicking(Jittery { calls: Arc::default() });
        let (tx, rx) = mpsc::channel();
        // On a thread of its own: without its frame `next` waits for good.
        std::thread::spawn(move || {
            let mut pool = ParallelFrames::new(Box::new(preparer), 2, 2, "test-prep");
            let mut back = Vec::new();
            for i in 0..9 {
                pool.try_submit(frame(i)).expect("room");
                if i > 0 {
                    back.extend(pool.next().map(|f| (f.frame.frame_index, f.prepared.is_some())));
                }
            }
            back.extend(pool.next().map(|f| (f.frame.frame_index, f.prepared.is_some())));
            let _ = tx.send(back);
        });
        let back = rx.recv_timeout(Duration::from_secs(60)).expect("the pool lost a frame");
        assert_eq!(back, (0..9).map(|i| (i, i % 3 != 1)).collect::<Vec<_>>());
    }

    #[test]
    fn an_unprepared_frame_keeps_its_place_and_costs_no_preparation() {
        let calls = Arc::new(AtomicU64::new(0));
        let mut pool = ParallelFrames::new(Box::new(Jittery { calls: Arc::clone(&calls) }), 2, 4, "test-prep");
        pool.try_submit(frame(3)).unwrap();
        pool.try_submit_unprepared(frame(4)).unwrap();
        pool.try_submit(frame(5)).unwrap();
        let back: Vec<_> = (0..3).map(|_| pool.next().unwrap()).map(|f| (f.frame.frame_index, f.prepared.is_some())).collect();
        assert_eq!(back, [(3, true), (4, false), (5, true)]);
        assert_eq!(calls.load(Ordering::Relaxed), 2);
    }
}
