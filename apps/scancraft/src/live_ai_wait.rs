//! Tests for one picture waiting for the live AI (`live_ai.rs`): a stand-in model whose times and
//! busyness the test controls through channels, so no test depends on real time. The scenarios are
//! the ones measured in `docs/reports/2026-12-27-one-picture-waits.md`.
//!
//! The drive is deterministic: the test releases each call of the stand-in when its simulated time
//! is up, and reads the waiting slot only while the stand-in still blocks the helper, so the
//! helper cannot take a picture between two steps of the test.

use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Mutex, MutexGuard};

use scancraft_core::RgbImage;
use scancraft_io::capture::LiveAiSummary;
use scancraft_segment::{FrameMask, FramePrompt, FrameTimings, Mask2D, TrackingStatus};

use crate::live_ai::{HelperEvent, LiveAction, LiveAiRunner, LiveAiState, LiveBackend, LiveBackendMeta, LivePhase, LiveSession, ObjectOn};

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

fn rgb() -> RgbImage {
    RgbImage { width: 8, height: 8, channels: 3, data: vec![0; 8 * 8 * 3] }
}

/// A stand-in for the model: call n reports the scripted time `times[n % len]` (ms) and blocks
/// until the test releases it. The test so decides exactly when the AI is busy and when it
/// answers, and the reported times steer the pace decision. No real time is involved.
struct ControlledBackend {
    times: Vec<f32>,
    /// Device frames the calls were for, in order (what the AI worked on).
    log: Mutex<Vec<u64>>,
    /// Device frames the prompts (clicks/boxes) were applied to.
    prompts: Mutex<Vec<u64>>,
    /// Resets the session received.
    resets: Mutex<u32>,
    calls: Mutex<usize>,
    events: Sender<HelperEvent>,
    release: Mutex<Receiver<()>>,
    /// Panic after the release of this call (a panic in the model).
    panic_on: Mutex<Option<usize>>,
    /// Mask size the calls report, when set (else the picture's own): a big mask makes the anchor
    /// work around the call measurable.
    mask_size: Mutex<Option<(u32, u32)>>,
}

impl ControlledBackend {
    fn new(times: &[f32], events: Sender<HelperEvent>, release: Receiver<()>) -> Arc<Self> {
        Arc::new(Self {
            times: times.to_vec(),
            log: Mutex::new(Vec::new()),
            prompts: Mutex::new(Vec::new()),
            resets: Mutex::new(0),
            calls: Mutex::new(0),
            events,
            release: Mutex::new(release),
            panic_on: Mutex::new(None),
            mask_size: Mutex::new(None),
        })
    }

    fn time_of(&self, call: usize) -> f32 {
        self.times[call % self.times.len()]
    }

    fn call(&self, device_index: u64, prompt: bool, w: u32, h: u32) -> Result<FrameMask, String> {
        let (w, h) = lock(&self.mask_size).unwrap_or((w, h));
        let n = {
            let mut c = lock(&self.calls);
            *c += 1;
            *c - 1
        };
        lock(&self.log).push(device_index);
        if prompt {
            lock(&self.prompts).push(device_index);
        }
        let _ = self.events.send(HelperEvent::Busy { device_index, call: n });
        // The AI is busy exactly until the test releases this call.
        let _ = lock(&self.release).recv();
        if lock(&self.panic_on).as_ref() == Some(&n) {
            panic!("the model crashed");
        }
        Ok(FrameMask {
            frame_index: device_index,
            mask: Mask2D { width: w, height: h, data: vec![255; (w * h) as usize] },
            iou_score: 0.95,
            stability_score: 0.9,
            object_score_logit: 1.0,
            status: TrackingStatus::Tracked,
            timings: FrameTimings { total_ms: self.time_of(n), ..Default::default() },
        })
    }
}

impl LiveBackend for ControlledBackend {
    fn with_session(&self, op: &mut dyn FnMut(&mut dyn LiveSession, &LiveBackendMeta)) -> Result<(), String> {
        struct S<'a> {
            b: &'a ControlledBackend,
            device_index: std::cell::Cell<u64>,
        }
        impl LiveSession for S<'_> {
            fn note_device_frame(&mut self, device_index: u64) {
                self.device_index.set(device_index);
            }
            fn reset(&mut self) {
                *lock(&self.b.resets) += 1;
            }
            fn add_prompt(&mut self, _frame_index: u64, rgb: &RgbImage, _prompt: &FramePrompt) -> Result<FrameMask, String> {
                self.b.call(self.device_index.get(), true, rgb.width, rgb.height)
            }
            fn propagate(&mut self, _frame_index: u64, rgb: &RgbImage) -> Result<FrameMask, String> {
                self.b.call(self.device_index.get(), false, rgb.width, rgb.height)
            }
        }
        let meta = LiveBackendMeta {
            variant: "controlled".to_string(),
            provider: "Controlled".to_string(),
            summary: "controlled stand-in".to_string(),
            load_ms: None,
        };
        op(&mut S { b: self, device_index: std::cell::Cell::new(0) }, &meta);
        Ok(())
    }
}

/// A stand-in whose model panics on scripted calls and otherwise answers at once (it never
/// blocks): the panic tests drive the runner in lockstep, so every step waits for its answer.
/// `panic_sessions` panics in `with_session` before the session runs — a panic while loading the
/// model; `panic_calls` panics inside the model call itself. Like the real engine, a panic costs
/// the model its memory: the panic unwinds through the engine slot, which drops the half-changed
/// model, and the next session loads it fresh (`Slot::lock_recovering` in `ai_pack.rs`) — so
/// `propagate` on a model that never saw a prompt fails with the real error's words.
#[derive(Default)]
struct PanicBackend {
    panic_sessions: Mutex<Vec<usize>>,
    panic_calls: Mutex<Vec<usize>>,
    sessions: Mutex<usize>,
    calls: Mutex<usize>,
    /// Device frames the model worked on, in order.
    log: Mutex<Vec<u64>>,
    /// Device frames the prompts (clicks/boxes) were applied to.
    prompts: Mutex<Vec<u64>>,
    /// The model's memory: set by a prompt, lost when a call or a load panics.
    prompted: Mutex<bool>,
}

impl PanicBackend {
    fn call(&self, device_index: u64, prompt: bool, w: u32, h: u32) -> Result<FrameMask, String> {
        let n = {
            let mut c = lock(&self.calls);
            *c += 1;
            *c - 1
        };
        lock(&self.log).push(device_index);
        if prompt {
            lock(&self.prompts).push(device_index);
        }
        if lock(&self.panic_calls).contains(&n) {
            // The crash costs the model its memory (see the struct's doc).
            *lock(&self.prompted) = false;
            panic!("the model crashed");
        }
        if !prompt && !*lock(&self.prompted) {
            // A fresh model's memory bank is empty: propagate fails as the real one does
            // (`SegmentError::NoPrompt`, worded as the `LiveSession` impl words it).
            return Err("Live AI propagate: Cannot propagate before at least one frame has been prompted".to_string());
        }
        if prompt {
            *lock(&self.prompted) = true;
        }
        Ok(FrameMask {
            frame_index: device_index,
            mask: Mask2D { width: w, height: h, data: vec![255; (w * h) as usize] },
            iou_score: 0.95,
            stability_score: 0.9,
            object_score_logit: 1.0,
            status: TrackingStatus::Tracked,
            timings: FrameTimings { total_ms: 33.0, ..Default::default() },
        })
    }
}

impl LiveBackend for PanicBackend {
    fn with_session(&self, op: &mut dyn FnMut(&mut dyn LiveSession, &LiveBackendMeta)) -> Result<(), String> {
        let n = {
            let mut s = lock(&self.sessions);
            *s += 1;
            *s - 1
        };
        if lock(&self.panic_sessions).contains(&n) {
            // A panicking load leaves no model behind: the next session starts with an empty memory.
            *lock(&self.prompted) = false;
            panic!("the model crashed while loading");
        }
        struct S<'a> {
            b: &'a PanicBackend,
            device_index: std::cell::Cell<u64>,
        }
        impl LiveSession for S<'_> {
            fn note_device_frame(&mut self, device_index: u64) {
                self.device_index.set(device_index);
            }
            fn reset(&mut self) {}
            fn add_prompt(&mut self, _frame_index: u64, rgb: &RgbImage, _prompt: &FramePrompt) -> Result<FrameMask, String> {
                self.b.call(self.device_index.get(), true, rgb.width, rgb.height)
            }
            fn propagate(&mut self, _frame_index: u64, rgb: &RgbImage) -> Result<FrameMask, String> {
                self.b.call(self.device_index.get(), false, rgb.width, rgb.height)
            }
        }
        let meta = LiveBackendMeta {
            variant: "panic".to_string(),
            provider: "Panic".to_string(),
            summary: "panic stand-in".to_string(),
            load_ms: None,
        };
        op(&mut S { b: self, device_index: std::cell::Cell::new(0) }, &meta);
        Ok(())
    }
}

/// A runner in lockstep over a `PanicBackend`: every step waits for its answer, so a test sees
/// exactly what the scan was told.
fn panic_runner(backend: &Arc<PanicBackend>) -> (Arc<LiveAiState>, LiveAiRunner) {
    let state = Arc::new(LiveAiState::with_backend(backend.clone()));
    state.set_enabled(true);
    state.set_lockstep(true);
    let runner = LiveAiRunner::new(Arc::clone(&state));
    (state, runner)
}

/// What the scan was told about the AI stopping, if it was told anything.
fn told(runner: &LiveAiRunner, frame: u64) -> Option<String> {
    match runner.object_on(frame) {
        ObjectOn::Hold(LivePhase::Unavailable(why)) => Some(why),
        _ => None,
    }
}

/// What one driven run recorded.
struct RunLog {
    /// Device frames the AI worked on, in order.
    taken: Vec<u64>,
    /// Per picture: the picture waiting in the slot right after its step. Read only while the AI
    /// was busy (the helper cannot take it meanwhile); None then means dropped or handed over.
    slot_after: Vec<Option<u64>>,
    /// Per picture: whether the pace allowed waiting right after its step.
    allowed_after: Vec<bool>,
    /// Per picture: the device frame of the newest mask right after its step.
    latest_after: Vec<Option<u64>>,
    /// Per picture: whether the AI was busy when the picture arrived.
    busy_at: Vec<bool>,
    summary: Option<LiveAiSummary>,
    prompts: Vec<u64>,
    resets: u32,
}

/// A driven run: pictures every `period_ms` of simulated device time, the AI taking the scripted
/// times. Each call is released when its simulated time is up, so which pictures arrive while the
/// AI is busy is exactly the simulated one. All synchronization runs through channels.
struct Sim {
    state: Arc<LiveAiState>,
    runner: LiveAiRunner,
    backend: Arc<ControlledBackend>,
    events: Receiver<HelperEvent>,
    release: Sender<()>,
    exit: Option<Receiver<()>>,
    /// The running call: when it finishes (simulated ms) and its number.
    busy: Option<(u64, usize)>,
    log: RunLog,
}

impl Sim {
    fn new(times: &[f32], force_no_wait: bool) -> Self {
        Self::build(times, force_no_wait, false)
    }

    /// Sets the mask size the stand-in reports (a big mask makes the anchor work around the call
    /// measurable, for the pace test that counts it).
    fn mask_size(self, w: u32, h: u32) -> Self {
        *lock(&self.backend.mask_size) = Some((w, h));
        self
    }

    fn build(times: &[f32], force_no_wait: bool, exit_signal: bool) -> Self {
        let (event_tx, events) = channel::<HelperEvent>();
        let (release_tx, release_rx) = channel::<()>();
        let (exit_tx, exit_rx) = channel::<()>();
        let backend = ControlledBackend::new(times, event_tx.clone(), release_rx);
        let state = Arc::new(LiveAiState::with_backend(backend.clone()));
        state.set_enabled(true);
        state.set_force_no_wait(force_no_wait);
        state.set_idle_signal(event_tx);
        if exit_signal {
            state.set_exit_signal(exit_tx);
        }
        let runner = LiveAiRunner::new(Arc::clone(&state));
        let mut sim = Self {
            state,
            runner,
            backend,
            events,
            release: release_tx,
            exit: exit_signal.then_some(exit_rx),
            busy: None,
            log: RunLog {
                taken: vec![],
                slot_after: vec![],
                allowed_after: vec![],
                latest_after: vec![],
                busy_at: vec![],
                summary: None,
                prompts: vec![],
                resets: 0,
            },
        };
        // The helper starts by waiting for a picture.
        sim.expect_idle();
        // The click that locks the object, on the first picture.
        sim.state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        sim
    }

    fn expect_idle(&mut self) {
        match self.events.recv().expect("the helper reports") {
            HelperEvent::Idle => {}
            other => panic!("expected the helper to wait for a picture, got {other:?}"),
        }
    }

    /// Releases the running call; the helper then takes a waiting picture or waits again.
    fn release_call(&mut self, free_at: u64) {
        let _ = self.release.send(());
        match self.events.recv().expect("the helper answers or waits") {
            HelperEvent::Busy { device_index, call } => {
                let d = self.backend.time_of(call) as u64;
                self.busy = Some((free_at + d, call));
                self.log.taken.push(device_index);
            }
            HelperEvent::Idle => self.busy = None,
        }
    }

    /// Steps one picture at simulated time `t`.
    fn picture(&mut self, index: u64, t: u64) {
        // Finish every call whose simulated time is up by t.
        while let Some((free_at, _)) = self.busy {
            if free_at > t {
                break;
            }
            self.release_call(free_at);
        }
        let was_busy = self.busy.is_some();
        self.runner.step(index, t, Some(&rgb()));
        self.log.busy_at.push(was_busy);
        self.log.allowed_after.push(self.runner.pace_allowed());
        self.log.latest_after.push(self.runner.latest().map(|m| m.device_index));
        // Read the slot only while the AI is busy: then the helper cannot take it meanwhile.
        self.log.slot_after.push(if was_busy { self.runner.waiting_device_index() } else { None });
        if !was_busy {
            // The AI was idle: it takes the picture at once (or the job needs no call, e.g. a
            // reset on an unlocked session: then the helper waits again).
            match self.events.recv().expect("the idle helper takes the picture") {
                HelperEvent::Busy { device_index, call } => {
                    let d = self.backend.time_of(call) as u64;
                    self.busy = Some((t + d, call));
                    self.log.taken.push(device_index);
                }
                HelperEvent::Idle => {}
            }
        }
    }

    /// Runs `pictures` pictures, one every `period_ms`, starting at simulated time 0.
    fn run(mut self, pictures: u64, period_ms: u64) -> RunLog {
        for i in 1..=pictures {
            self.picture(i, (i - 1) * period_ms);
        }
        self.finish()
    }

    /// Lets the AI finish what it has and drains every answer.
    fn finish(mut self) -> RunLog {
        while let Some((free_at, _)) = self.busy {
            self.release_call(free_at);
        }
        // Drain the answers (no picture arrives).
        let n = self.log.busy_at.len() as u64;
        self.runner.step(n + 1, 0, None);
        self.log.summary = self.runner.summary();
        self.log.prompts = lock(&self.backend.prompts).clone();
        self.log.resets = *lock(&self.backend.resets);
        self.log
    }
}

/// The pictures the AI never worked on.
fn dropped(log: &RunLog, pictures: u64) -> Vec<u64> {
    (1..=pictures).filter(|i| !log.taken.contains(i)).collect()
}

/// 1 + 2: at the measured pace (48/33 ms in turns, a picture every 47 ms) one picture waits and
/// none is lost any more, where today about one in five is lost. Compared against a run with
/// waiting switched off (`force_no_wait`), which is today's behaviour.
#[test]
fn one_picture_waits_at_48_33_ms_in_turns() {
    let pictures = 40u64;
    let period = 47u64;
    let after = Sim::new(&[48.0, 33.0], false).run(pictures, period);
    let before = Sim::new(&[48.0, 33.0], true).run(pictures, period);

    // Both runs: the AI worked on the pictures in order, each at most once.
    for log in [&after, &before] {
        assert!(log.taken.windows(2).all(|w| w[0] < w[1]), "out of order: {:?}", log.taken);
    }

    // Before (today): a good share of the pictures is lost.
    let lost_before = dropped(&before, pictures);
    assert!(
        lost_before.len() * 5 >= pictures as usize,
        "only {lost_before:?} lost before, expected about one in five"
    );
    assert_eq!(before.summary.as_ref().unwrap().frames_waited, None);

    // After: once the pace is learned, no picture is lost any more, and some waited.
    let first_allowed = after.allowed_after.iter().position(|a| *a).expect("the pace learns to allow waiting");
    assert!(after.allowed_after[first_allowed..].iter().all(|a| *a), "the pace flapped back");
    let lost_after = dropped(&after, pictures);
    assert!(
        lost_after.iter().all(|i| *i <= first_allowed as u64 + 1),
        "pictures lost after the pace allowed waiting: {lost_after:?} (first allowed at picture {})",
        first_allowed + 1
    );
    assert!(lost_after.len() < lost_before.len(), "after {lost_after:?} before {lost_before:?}");
    let summary = after.summary.as_ref().unwrap();
    let waited = summary.frames_waited.expect("some pictures waited");
    assert!(waited > 0);
    // Every picture is either segmented or counted as skipped, exactly once.
    assert_eq!(summary.frames_segmented + summary.frames_skipped_busy, pictures);
    println!(
        "48/33 ms at one picture every 47 ms, {pictures} pictures: before lost {} ({lost_before:?}), after lost {} ({lost_after:?}, all while the pace learned), waited {waited}",
        lost_before.len(),
        lost_after.len()
    );
}

/// 2: an AI that needs 120 ms per picture (the scanner sends one every 47 ms) behaves exactly as
/// today: nothing waits, the same pictures are lost, and the masks are not older.
#[test]
fn a_slow_ai_behaves_exactly_as_today() {
    let pictures = 30u64;
    let period = 47u64;
    let natural = Sim::new(&[120.0], false).run(pictures, period);
    let forced = Sim::new(&[120.0], true).run(pictures, period);

    assert!(natural.allowed_after.iter().all(|a| !a), "the pace allowed waiting for a slow AI");
    assert!(natural.slot_after.iter().all(|s| s.is_none()), "a picture waited for a slow AI");
    // Exactly today's behaviour: the same pictures taken, lost, and the same newest masks.
    assert_eq!(natural.taken, forced.taken);
    assert_eq!(dropped(&natural, pictures), dropped(&forced, pictures));
    assert_eq!(natural.latest_after, forced.latest_after, "the masks are older than today");
    let summary = natural.summary.as_ref().unwrap();
    assert_eq!(summary.frames_waited, None);
    assert_eq!(summary.frames_skipped_busy, forced.summary.as_ref().unwrap().frames_skipped_busy);
    println!("120 ms at one picture every 47 ms, {pictures} pictures: lost {} ({:?}), identical with and without the change", dropped(&natural, pictures).len(), dropped(&natural, pictures));
}

/// 2: one long gap between pictures (a pause, a hiccup) must not make a slow AI look like it keeps
/// up. The gap estimate is the middle of the window, not the mean, so a single outlier gap cannot
/// inflate it for the next pictures. Without this, a 120 ms AI at one picture every 47 ms is
/// allowed to wait after one gap of about a second — for the next eight pictures — and its masks
/// get older than today's behaviour.
#[test]
fn one_long_gap_does_not_make_a_slow_ai_keep_up() {
    let pictures = 30u64;
    let period = 47u64;
    // Pictures every 47 ms, except picture 20, which arrives about one second late.
    let drive = |sim: &mut Sim| {
        for i in 1..=pictures {
            let t = if i < 20 { (i - 1) * period } else { 19 * period + 1000 + (i - 20) * period };
            sim.picture(i, t);
        }
    };
    let mut natural = Sim::new(&[120.0], false);
    drive(&mut natural);
    let natural = natural.finish();
    let mut forced = Sim::new(&[120.0], true);
    drive(&mut forced);
    let forced = forced.finish();

    assert!(
        natural.allowed_after.iter().all(|a| !a),
        "one long gap made the slow AI keep up: {:?}",
        natural.allowed_after
    );
    assert!(natural.slot_after.iter().all(|s| s.is_none()), "a picture waited after the gap");
    // Exactly today's behaviour: the same pictures taken and lost, the same newest masks.
    assert_eq!(natural.taken, forced.taken);
    assert_eq!(dropped(&natural, pictures), dropped(&forced, pictures));
    assert_eq!(natural.latest_after, forced.latest_after, "the masks are older than today");
    assert_eq!(natural.summary.as_ref().unwrap().frames_waited, None);
}

/// 2 + 3: a speed that changes from fast to slow and back. Waiting starts in the fast phase,
/// stops in the slow one (and no picture waits there), starts again at the end; the decision does
/// not flap. While one picture waits and a second arrives, the newer takes its place (3).
#[test]
fn a_speed_that_changes_fast_slow_fast() {
    // 10 fast calls, 6 slow ones, then fast again (the script repeats).
    let mut times = vec![33.0; 10];
    times.extend([120.0; 6]);
    times.extend([33.0; 30]);
    let pictures = 44u64;
    let log = Sim::new(&times, false).run(pictures, 47);

    assert!(log.taken.windows(2).all(|w| w[0] < w[1]), "out of order: {:?}", log.taken);
    // Waiting was allowed early and at the end, and not in between.
    assert!(log.allowed_after[..12].iter().any(|a| *a), "waiting never started in the fast phase");
    assert!(*log.allowed_after.last().unwrap(), "waiting did not start again at the end");
    assert!(log.allowed_after.iter().any(|a| !a), "waiting never stopped in the slow phase");
    // No flapping: few changes of the decision over the whole run.
    let transitions = log.allowed_after.windows(2).filter(|w| w[0] != w[1]).count();
    assert!(transitions <= 4, "the decision flapped {transitions} times: {:?}", log.allowed_after);
    // While waiting was not allowed and the AI was busy, no picture waited; while it was allowed
    // and the AI was busy, one did.
    for k in 0..pictures as usize {
        if log.busy_at[k] {
            assert_eq!(
                log.slot_after[k].is_some(),
                log.allowed_after[k],
                "picture {}: busy, allowed {}, slot {:?}",
                k + 1,
                log.allowed_after[k],
                log.slot_after[k]
            );
        }
    }
    let summary = log.summary.as_ref().unwrap();
    assert_eq!(summary.frames_segmented + summary.frames_skipped_busy, pictures);
    println!(
        "fast/slow/fast, {pictures} pictures: transitions {transitions}, waited {:?}, lost {:?}",
        summary.frames_waited,
        dropped(&log, pictures)
    );
}

/// 3: when a second picture arrives while one waits, the newer takes its place. The AI keeps
/// working on the newest picture, as it always did; the older one never reaches it and is counted
/// as skipped. (Reasoning: a waiting picture's mask is already one AI time old; keeping the older
/// one would make every following mask older still, which is why the queue was removed. The mask
/// wait line settles a frame from the answers before and after it, so nothing strands.)
#[test]
fn a_newer_picture_takes_the_place_of_a_waiting_one() {
    // Fast calls to learn the pace, then one long call (500 ms) to create a busy window.
    let mut times = vec![33.0; 12];
    times.push(500.0);
    times.extend([33.0; 20]);
    let mut sim = Sim::new(&times, false);
    for i in 1..=13 {
        sim.picture(i, (i - 1) * 47);
    }
    // Call 12 (500 ms) started with picture 13; the AI is busy until simulated 1064 ms.
    assert!(sim.busy.is_some());
    assert!(sim.runner.pace_allowed(), "the pace has not learned to allow waiting");
    // Picture 14 arrives while the AI is busy: it waits.
    sim.picture(14, 611);
    assert_eq!(sim.runner.waiting_device_index(), Some(14));
    // Picture 15 arrives while picture 14 still waits: it takes its place.
    sim.picture(15, 658);
    assert_eq!(sim.runner.waiting_device_index(), Some(15));
    // The AI finishes its call and takes picture 15, not 14.
    sim.release_call(1064);
    assert!(sim.log.taken.contains(&15), "the newer picture was not taken: {:?}", sim.log.taken);
    assert!(!sim.log.taken.contains(&14), "the replaced picture reached the AI: {:?}", sim.log.taken);
    let log = sim.finish();
    assert!(log.taken.windows(2).all(|w| w[0] < w[1]), "out of order: {:?}", log.taken);
    let summary = log.summary.as_ref().unwrap();
    assert_eq!(summary.frames_skipped_busy, 1, "the replaced picture must be counted once");
    assert_eq!(summary.frames_waited, Some(1), "the taken picture had waited");
    assert_eq!(summary.frames_segmented + summary.frames_skipped_busy, 15);
}

/// 4 (click): a click made while the AI is busy is not lost, is applied to the picture it was made
/// on, and never twice.
#[test]
fn a_click_while_the_ai_is_busy_is_not_lost_and_lands_on_its_own_picture() {
    let mut sim = Sim::new(&[200.0], false);
    // Picture 1: the first click locks the object; the AI is busy with it (200 ms).
    sim.picture(1, 0);
    assert!(sim.busy.is_some());
    // Picture 2 arrives while the AI is busy: dropped (the pace has not allowed waiting yet).
    sim.picture(2, 47);
    // The user clicks while viewing picture 2, while the AI is still busy.
    sim.state.act_on_frame(LiveAction::Include { nx: 0.5, ny: 0.5 }, Some(2));
    sim.picture(3, 94);
    // The click could not go through: it waits in the pending queue, not lost.
    assert!(sim.state.holds_lock(), "the click was lost");
    assert_eq!(sim.runner.waiting_device_index(), None, "a click must not wait in the slot");
    // The AI finishes picture 1 and waits.
    sim.release_call(200);
    assert!(sim.busy.is_none());
    // The next picture carries the click: applied to picture 2, the picture it was made on.
    sim.picture(4, 141);
    assert_eq!(sim.log.taken, vec![1, 2]);
    assert_eq!(lock(&sim.backend.prompts).as_slice(), &[1, 2], "the click landed on the wrong picture");
    // Later pictures change nothing: the click is never applied twice.
    sim.release_call(341);
    for i in 5..=8 {
        sim.picture(i, (i - 1) * 47);
    }
    assert_eq!(lock(&sim.backend.prompts).as_slice(), &[1, 2], "the click was applied twice");
    assert!(sim.log.taken.windows(2).all(|w| w[0] < w[1]), "out of order: {:?}", sim.log.taken);
}

/// 4 (reset): a new lock makes a waiting picture of the old one worthless; the reset itself is not
/// lost and reaches the session exactly once.
#[test]
fn a_reset_makes_a_waiting_picture_worthless() {
    let mut sim = Sim::new(&[48.0, 33.0], false);
    // Drive to a picture that waits (the pace has learned by then).
    for i in 1..=14 {
        sim.picture(i, (i - 1) * 47);
    }
    assert!(sim.runner.pace_allowed(), "the pace has not learned to allow waiting");
    assert_eq!(sim.runner.waiting_device_index(), Some(14), "picture 14 should be waiting");
    assert!(sim.busy.is_some());
    let skipped_before = sim.runner.summary().unwrap().frames_skipped_busy;
    // The user resets while the AI is busy and picture 14 waits.
    sim.state.reset();
    sim.runner.step(15, 658, Some(&rgb()));
    assert_eq!(sim.runner.waiting_device_index(), None, "the waiting picture survived the reset");
    assert!(!sim.state.holds_lock(), "the reset was lost");
    let skipped_after = sim.runner.summary().unwrap().frames_skipped_busy;
    assert_eq!(skipped_after, skipped_before + 2, "the waiter and the reset picture must each be counted once");
    // The AI finishes its call; the reset travels with the next picture and reaches the session.
    let resets_before = *lock(&sim.backend.resets);
    sim.release_call(612);
    sim.picture(16, 705);
    assert_eq!(*lock(&sim.backend.resets), resets_before + 1, "the reset did not reach the session exactly once");
    assert_eq!(sim.runner.waiting_device_index(), None);
}

/// 4 (new lock): a click made while a picture waits makes that picture worthless at once (brief
/// point 4). The click cannot go through (the helper is busy), so it travels with the next
/// picture, and the waiting picture of the old lock is dropped instead of running and cutting
/// frames to the old object after the user chose a new one. Dropping it also lets the helper go
/// idle after its current call, so the new lock comes one AI time earlier. The click itself is
/// applied once, to the picture that carries it.
#[test]
fn a_new_lock_makes_the_waiting_picture_worthless() {
    let mut sim = Sim::new(&[48.0, 33.0], false);
    for i in 1..=14 {
        sim.picture(i, (i - 1) * 47);
    }
    assert_eq!(sim.runner.waiting_device_index(), Some(14));
    assert!(sim.busy.is_some());
    // The user clicks a new object while picture 14 waits and the AI is busy.
    sim.state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    let skipped_before = sim.runner.summary().unwrap().frames_skipped_busy;
    sim.runner.step(15, 658, Some(&rgb()));
    // The click could not go through (the helper is busy): it travels with the next picture, and
    // the waiting picture of the old lock is dropped. The picture itself and the waiter are each
    // counted once.
    assert!(sim.state.holds_lock(), "the click was lost");
    assert_eq!(sim.runner.waiting_device_index(), None, "the old lock's waiting picture survived the new lock");
    assert_eq!(sim.runner.summary().unwrap().frames_skipped_busy, skipped_before + 2);
    // The AI finishes its call and finds no waiting picture: the old lock's picture never runs.
    sim.release_call(612);
    assert!(sim.busy.is_none());
    assert!(!sim.log.taken.contains(&14), "the old lock's waiting picture reached the AI: {:?}", sim.log.taken);
    // The next picture carries the click: the old masks are cleared, the click runs once.
    sim.picture(16, 705);
    assert_eq!(lock(&sim.backend.prompts).as_slice(), &[1, 16], "the click landed on the wrong picture");
    assert!(sim.runner.latest().is_none(), "the old lock's mask survived the new lock");
    // Later pictures belong to the new lock only, and the click is never applied twice.
    for i in 17..=20u64 {
        sim.picture(i, 705 + (i - 16) * 47);
    }
    assert_eq!(lock(&sim.backend.prompts).as_slice(), &[1, 16], "the click was applied twice");
    assert!(sim.runner.latest().is_some(), "the new lock produced no mask");
    assert!(sim.log.taken.windows(2).all(|w| w[0] < w[1]), "out of order: {:?}", sim.log.taken);
}

/// 4 (AI Object off): switching it off drops the waiting picture and starts the pace over.
#[test]
fn switching_ai_object_off_drops_the_waiting_picture() {
    let mut sim = Sim::new(&[48.0, 33.0], false);
    for i in 1..=14 {
        sim.picture(i, (i - 1) * 47);
    }
    assert_eq!(sim.runner.waiting_device_index(), Some(14));
    let skipped_before = sim.runner.summary().unwrap().frames_skipped_busy;
    sim.state.set_enabled(false);
    sim.runner.step(15, 658, Some(&rgb()));
    assert_eq!(sim.runner.waiting_device_index(), None, "the waiting picture survived AI Object off");
    assert_eq!(sim.runner.summary().unwrap().frames_skipped_busy, skipped_before + 1);
    assert!(!sim.runner.pace_allowed(), "the pace must start over when AI Object comes back");
}

/// 4 (panic, on load): the model panics while the helper loads it. The scan is told in plain
/// words instead of keeping "Looking for the object…" for ever, and a new click tries again.
/// Old code: the panic ended the helper thread, the reply channel closed unheeded and every
/// later click was refused.
#[test]
fn a_panic_while_loading_is_told_in_plain_words_and_a_new_click_tries_again() {
    let backend = Arc::new(PanicBackend::default());
    lock(&backend.panic_sessions).push(0); // the first session — the load — panics
    let (state, mut runner) = panic_runner(&backend);
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(1, 0, Some(&rgb()));
    let why = told(&runner, 1).expect("the scan is told the AI stopped");
    assert!(why.contains("AI Object stopped"), "not plain words: {why}");
    assert!(runner.latest().is_none(), "a mask came from a panicking load");
    // A new click tries again: the next session runs and locks the object.
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(2, 47, Some(&rgb()));
    assert!(runner.latest().is_some(), "the new click did not try again");
    assert_eq!(lock(&backend.prompts).as_slice(), &[2u64], "the retry click never reached the model");
}

/// 4 (panic, on the first lock): the click's own model call panics. The scan is told in plain
/// words, pictures are held as they are when the AI fails, and a new click tries again.
#[test]
fn a_panic_on_the_first_lock_is_told_and_pictures_are_held() {
    let backend = Arc::new(PanicBackend::default());
    lock(&backend.panic_calls).push(0); // the click's own model call panics
    let (state, mut runner) = panic_runner(&backend);
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(1, 0, Some(&rgb()));
    let why = told(&runner, 1).expect("the scan is told the AI stopped");
    assert!(why.contains("AI Object stopped"), "not plain words: {why}");
    assert!(runner.latest().is_none());
    // The next picture is held as it is held when the AI fails: no mask, the hold says why.
    runner.step(2, 47, Some(&rgb()));
    assert!(told(&runner, 2).is_some(), "the hold lost its reason");
    assert!(runner.latest().is_none(), "a mask came while the AI had stopped");
    // A new click tries again.
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(3, 94, Some(&rgb()));
    assert!(runner.latest().is_some(), "the new click did not try again");
    assert_eq!(lock(&backend.prompts).as_slice(), &[1u64, 3u64], "the clicks landed on the wrong pictures");
}

/// 4 (panic, while following): a follow-up call panics. The scan is told in plain words, the old
/// mask is dropped (nothing is fused to it), and a new click tries again and following resumes.
#[test]
fn a_panic_while_following_is_told_and_the_old_mask_is_dropped() {
    let backend = Arc::new(PanicBackend::default());
    let (state, mut runner) = panic_runner(&backend);
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(1, 0, Some(&rgb()));
    assert!(runner.latest().is_some(), "the click did not lock");
    // The first follow-up call panics.
    lock(&backend.panic_calls).push(1);
    runner.step(2, 47, Some(&rgb()));
    let why = told(&runner, 2).expect("the scan is told the AI stopped");
    assert!(why.contains("AI Object stopped"), "not plain words: {why}");
    assert!(runner.latest().is_none(), "the old mask was kept after the AI stopped");
    // A new click tries again, and the pictures after it are followed.
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(3, 94, Some(&rgb()));
    assert!(runner.latest().is_some(), "the new click did not try again");
    runner.step(4, 141, Some(&rgb()));
    assert!(runner.latest().is_some(), "the AI did not follow again");
    assert!(told(&runner, 4).is_none(), "picture 4 still holds: {:?}", told(&runner, 4));
}

/// 4 (panic, while following — the review's finding 1): the panic unwound through the engine
/// slot, which drops the model and loads it fresh on the next session, with an empty memory. The
/// lock is gone with it: plain pictures must not reach the model (on the fresh model they would
/// fail with an internal error that replaces the told reason), the card must not keep treating
/// the object as chosen, and a new click locks again. Old code (no memo reset in the panic arm):
/// the next picture propagated on the fresh model, failed with "Cannot propagate before at least
/// one frame has been prompted" and replaced the reason; `holds_lock` stayed true.
#[test]
fn a_panic_while_following_forgets_the_lock_and_keeps_the_reason() {
    let backend = Arc::new(PanicBackend::default());
    let (state, mut runner) = panic_runner(&backend);
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(1, 0, Some(&rgb()));
    assert!(runner.latest().is_some(), "the click did not lock");
    // The first follow-up call panics.
    lock(&backend.panic_calls).push(1);
    runner.step(2, 47, Some(&rgb()));
    let why = told(&runner, 2).expect("the scan is told the AI stopped");
    assert!(why.contains("AI Object stopped"), "not plain words: {why}");
    // The model reloaded with an empty memory: the lock is gone with it.
    assert!(!state.holds_lock(), "the card still treats the object as chosen");
    // The prompts that made the forgotten lock are gone with it: a later stream must not
    // inherit them and record a click whose object the AI has forgotten (the second review's
    // minor point). Old code (the panic arm reset the memo only): they stayed.
    assert_eq!(state.lock_prompts_len(), 0, "the forgotten lock's prompts stayed for a later stream to inherit");
    // Plain pictures do not reach the model and do not replace the reason with an internal error.
    let calls = *lock(&backend.calls);
    for i in 3..=4u64 {
        runner.step(i, (i - 1) * 47, Some(&rgb()));
        match told(&runner, i) {
            Some(w) => assert!(w.contains("AI Object stopped"), "the reason was replaced: {w}"),
            None => panic!("picture {i} lost the reason"),
        }
    }
    assert_eq!(*lock(&backend.calls), calls, "a plain picture reached the model after the panic");
    // A new click locks again, and the pictures after it are followed.
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(5, 188, Some(&rgb()));
    assert!(runner.latest().is_some(), "the new click did not try again");
    runner.step(6, 235, Some(&rgb()));
    assert!(runner.latest().is_some(), "the AI did not follow again");
    assert!(told(&runner, 6).is_none(), "picture 6 still holds: {:?}", told(&runner, 6));
}

/// 4 (panic, then "Not the Object" — the review's finding 2): after a panic while following, an
/// exclusion must not start a new lock from the old anchor point. The model reloaded with an
/// empty memory, so the old lock is gone and there is nothing to correct; run on the fresh model
/// with the old anchor as its positive point, the exclusion would segment whatever lies there
/// and fuse it as the object. Old code (no memo reset): the exclusion reached the model as a new
/// lock from two points and locked again.
#[test]
fn an_exclusion_after_a_panic_does_not_start_a_lock_from_the_old_anchor() {
    let backend = Arc::new(PanicBackend::default());
    let (state, mut runner) = panic_runner(&backend);
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(1, 0, Some(&rgb()));
    assert!(runner.latest().is_some(), "the click did not lock");
    lock(&backend.panic_calls).push(1);
    runner.step(2, 47, Some(&rgb()));
    assert!(told(&runner, 2).is_some(), "the scan was not told");
    // The natural retry after a crash on a click: "Not the Object" (right-click / Shift-click).
    let prompts = lock(&backend.prompts).len();
    let calls = *lock(&backend.calls);
    state.act(LiveAction::Exclude { nx: 0.6, ny: 0.5 });
    runner.step(3, 94, Some(&rgb()));
    assert_eq!(lock(&backend.prompts).len(), prompts, "the exclusion reached the model as a new lock");
    assert_eq!(*lock(&backend.calls), calls, "the exclusion reached the model");
    assert!(!state.holds_lock(), "the exclusion locked an object the AI has forgotten");
    match told(&runner, 3) {
        Some(w) => assert!(w.contains("AI Object stopped"), "the reason was replaced: {w}"),
        None => panic!("picture 3 lost the reason"),
    }
    // A fresh click still locks.
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(4, 141, Some(&rgb()));
    assert!(runner.latest().is_some(), "a fresh click did not lock");
}

/// 4 (panic, once): a model that panics once works on the next click, and the pictures after it
/// are followed.
#[test]
fn a_model_that_panics_once_works_on_the_next_click() {
    let backend = Arc::new(PanicBackend::default());
    lock(&backend.panic_sessions).push(0); // the first load panics, once
    let (state, mut runner) = panic_runner(&backend);
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(1, 0, Some(&rgb()));
    assert!(told(&runner, 1).is_some(), "the scan was not told");
    // The next click loads and locks; the pictures after it are followed.
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    runner.step(2, 47, Some(&rgb()));
    assert!(runner.latest().is_some(), "the next click did not work");
    for i in 3..=5u64 {
        runner.step(i, (i - 1) * 47, Some(&rgb()));
        assert!(runner.latest().is_some(), "picture {i} was not followed");
        assert!(told(&runner, i).is_none(), "picture {i} still holds: {:?}", told(&runner, i));
    }
    assert_eq!(
        lock(&backend.prompts).as_slice(),
        &[2u64],
        "the first click reached the model although its load panicked"
    );
}

/// 4 (panic, with a picture waiting): the panic is caught and answered like an error today — the
/// scan is told in plain words and keeps being told, the picture waiting in the slot still runs
/// (it is not lost silently), and a new click locks again. The panic costs the lock: it unwound
/// through the engine slot, which drops the model and loads it fresh with an empty memory, so the
/// waiting picture is answered without a model call. Old code: the panic ended the helper thread,
/// the waiting picture was dropped with it and every later click was refused; without the memo
/// reset, the waiting picture reached the model (Busy event) and its answer replaced the reason.
#[test]
fn a_panic_in_the_model_is_told_and_the_waiting_picture_still_runs() {
    let wait = std::time::Duration::from_secs(30);
    let mut sim = Sim::build(&[48.0, 33.0], false, true);
    for i in 1..=14 {
        sim.picture(i, (i - 1) * 47);
    }
    assert_eq!(sim.runner.waiting_device_index(), Some(14));
    while sim.events.try_recv().is_ok() {}
    // The model panics in the call that is running now.
    let (_, call) = sim.busy.expect("the AI is busy");
    *lock(&sim.backend.panic_on) = Some(call);
    let calls = *lock(&sim.backend.calls);
    let _ = sim.release.send(());
    // The helper survived the panic and took the waiting picture: with the lock gone it answers
    // without a model call and waits again. Old code (thread dead): no event, timeout.
    match sim.events.recv_timeout(wait) {
        Ok(HelperEvent::Idle) => {}
        other => panic!("the helper did not take the waiting picture: {other:?}"),
    }
    assert_eq!(*lock(&sim.backend.calls), calls, "a plain picture reached the model after the panic");
    // The scan is told in plain words and keeps being told: the next picture does not replace the
    // reason with an internal error, and the card no longer treats the object as chosen.
    sim.runner.step(15, 658, Some(&rgb()));
    match sim.runner.object_on(15) {
        ObjectOn::Hold(LivePhase::Unavailable(why)) => assert!(why.contains("AI Object stopped"), "not plain words: {why}"),
        other => panic!("the scan was not told the AI stopped: {other:?}"),
    }
    assert!(!sim.state.holds_lock(), "the card still treats the object as chosen");
    // The helper took the next picture at once (it was idle) and waits again.
    match sim.events.recv_timeout(wait) {
        Ok(HelperEvent::Idle) => {}
        other => panic!("the helper did not go idle again: {other:?}"),
    }
    // A new click tries again and works: the helper is there, and following resumes.
    sim.state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    sim.runner.step(16, 705, Some(&rgb()));
    match sim.events.recv_timeout(wait) {
        Ok(HelperEvent::Busy { device_index, .. }) => assert_eq!(device_index, 16, "the new click landed on the wrong picture"),
        other => panic!("the new click did not run: {other:?}"),
    }
    let _ = sim.release.send(());
    match sim.events.recv_timeout(wait) {
        Ok(HelperEvent::Idle) => {}
        other => panic!("the helper did not go idle after the click: {other:?}"),
    }
    sim.runner.step(17, 752, None);
    assert_eq!(
        sim.runner.latest().map(|m| m.device_index),
        Some(16),
        "the AI did not work again after the panic"
    );
}

/// 4 (panic, Stop / Pause / reset): after a panic the helper is still there, so the worker's
/// controls work at once — a new click reaches the model, a pause drops the waiting picture, a
/// reset reaches the session, and Stop (dropping the runner) lets the helper exit. Old code: the
/// slot was closed with the thread, so a reset was refused and dropped silently; without the memo
/// reset, the waiting picture reached the model instead of being answered without a call.
#[test]
fn stop_pause_and_reset_work_at_once_after_a_panic() {
    let wait = std::time::Duration::from_secs(30);
    let mut sim = Sim::build(&[48.0, 33.0], false, true);
    for i in 1..=14 {
        sim.picture(i, (i - 1) * 47);
    }
    assert_eq!(sim.runner.waiting_device_index(), Some(14));
    while sim.events.try_recv().is_ok() {}
    let (_, call) = sim.busy.expect("the AI is busy");
    *lock(&sim.backend.panic_on) = Some(call);
    let _ = sim.release.send(());
    // The helper survived the panic and took the waiting picture (answered without a model call —
    // the lock is gone), then waits again. Old code (thread dead): no event, timeout.
    match sim.events.recv_timeout(wait) {
        Ok(HelperEvent::Idle) => {}
        other => panic!("the helper did not take the waiting picture: {other:?}"),
    }
    // A new click reaches the model at once: the helper is there and idle.
    sim.state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    sim.runner.step(15, 658, Some(&rgb()));
    match sim.events.recv_timeout(wait) {
        Ok(HelperEvent::Busy { device_index, .. }) => assert_eq!(device_index, 15, "the new click did not reach the model"),
        other => panic!("the new click did not run: {other:?}"),
    }
    // Pause (what the worker does on a pause): while the AI is busy with the click, a picture
    // that arrives now waits, and the pause drops it, counted once.
    sim.runner.step(16, 705, Some(&rgb()));
    assert_eq!(sim.runner.waiting_device_index(), Some(16), "the next picture did not wait while the AI was busy");
    let skipped = sim.runner.summary().unwrap().frames_skipped_busy;
    sim.runner.drop_waiting();
    assert_eq!(sim.runner.waiting_device_index(), None, "the pause did not drop the waiting picture");
    assert_eq!(sim.runner.summary().unwrap().frames_skipped_busy, skipped + 1);
    // A reset goes through at once: the helper is busy, so it travels with the next picture.
    let resets = *lock(&sim.backend.resets);
    sim.state.reset();
    sim.runner.step(17, 752, Some(&rgb()));
    // The AI finishes the click's call and goes idle; the reset rides the next picture into the
    // session.
    let _ = sim.release.send(());
    match sim.events.recv_timeout(wait) {
        Ok(HelperEvent::Idle) => {}
        other => panic!("the helper did not go idle: {other:?}"),
    }
    sim.runner.step(18, 799, Some(&rgb()));
    // The helper runs the reset (no model call, so no Busy event) and goes idle again.
    match sim.events.recv_timeout(wait) {
        Ok(HelperEvent::Idle) => {}
        other => panic!("the helper did not run the reset: {other:?}"),
    }
    assert_eq!(*lock(&sim.backend.resets), resets + 1, "the reset did not reach the session");
    // Stop: dropping the runner closes the slot and the helper exits.
    let exit = sim.exit.take().unwrap();
    drop(sim);
    exit.recv_timeout(wait).expect("the helper did not exit on Stop");
}

/// 4 (Stop): dropping the runner (the stream ends) closes the slot and lets the helper exit. A
/// picture already handed over is still run once by the helper before it exits (its answer dies
/// with the runner): destroying it here could lose a click when a preview restarts and drops its
/// runner right after handing the click over.
#[test]
fn stopping_the_stream_lets_the_helper_run_the_handed_over_picture_and_exit() {
    let mut sim = Sim::build(&[48.0, 33.0], false, true);
    for i in 1..=14 {
        sim.picture(i, (i - 1) * 47);
    }
    assert_eq!(sim.runner.waiting_device_index(), Some(14));
    let slot = sim.runner.slot_handle();
    let backend = Arc::clone(&sim.backend);
    let exit = sim.exit.take().unwrap();
    // Stop: the runner is dropped (dropping the release sender lets every stand-in call return).
    drop(sim);
    exit.recv_timeout(std::time::Duration::from_secs(60)).expect("the helper did not exit");
    assert!(slot.closed_and_empty(), "a waiting picture was left behind after Stop");
    // The handed-over picture was not destroyed with the runner: the helper ran it once.
    assert!(lock(&backend.log).contains(&14), "the handed-over picture never reached the AI");
}

/// A click handed to a runner that is dropped right after still reaches the AI. This is what
/// happens when the large picture opens: the preview restarts, the old runner is dropped right
/// after handing the click to its helper, and the next runner must still get masks from the lock
/// the click made (the session and the memo are shared). Before the fix, dropping the runner
/// destroyed the waiting click and the next runner's pictures all came back without a mask.
#[test]
fn a_click_handed_over_survives_its_runner_being_dropped() {
    let (event_tx, events) = channel::<HelperEvent>();
    let (release_tx, release_rx) = channel::<()>();
    let (exit_tx, exit_rx) = channel::<()>();
    let backend = ControlledBackend::new(&[48.0, 33.0], event_tx.clone(), release_rx);
    let state = Arc::new(LiveAiState::with_backend(backend.clone()));
    state.set_enabled(true);
    state.set_idle_signal(event_tx.clone());
    state.set_exit_signal(exit_tx);
    let next = |events: &Receiver<HelperEvent>| events.recv_timeout(std::time::Duration::from_secs(60)).expect("the helper did not report");
    let mut first = LiveAiRunner::new(Arc::clone(&state));
    // The first runner's helper waits for a picture.
    assert!(matches!(next(&events), HelperEvent::Idle));
    // The click on the first picture: handed over while the helper waits.
    state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    first.step(1, 0, Some(&rgb()));
    // The preview restarts at once: the runner is dropped before its helper may take the click.
    drop(first);
    // The helper still runs the click (one release lets its call return) and then exits.
    let _ = release_tx.send(());
    exit_rx.recv_timeout(std::time::Duration::from_secs(60)).expect("the helper did not exit");
    assert_eq!(lock(&backend.prompts).as_slice(), &[1u64], "the click never reached the AI");
    while events.try_recv().is_ok() {}
    // The next runner's pictures get masks from the lock the click made.
    state.set_idle_signal(event_tx);
    let mut second = LiveAiRunner::new(Arc::clone(&state));
    assert!(matches!(next(&events), HelperEvent::Idle));
    second.step(2, 47, Some(&rgb()));
    match next(&events) {
        HelperEvent::Busy { device_index, .. } => assert_eq!(device_index, 2, "the AI worked on the wrong picture"),
        other => panic!("expected the AI to work on the second runner's picture, got {other:?}"),
    }
    let _ = release_tx.send(());
    // The helper answers and waits again; its answer is in the second runner's channel by now.
    assert!(matches!(next(&events), HelperEvent::Idle));
    second.step(3, 94, Some(&rgb()));
    assert!(second.latest().is_some(), "the second runner got no mask from the lock the click made");
    // Leave nothing blocked behind.
    drop(second);
    let _ = release_tx.send(());
}

/// 4 (pause) and the stream end use the same drop as AI Object off: `drop_waiting` counts the
/// picture that never reaches the AI. The worker calls it on a pause and before the summary.
#[test]
fn dropping_the_waiting_picture_counts_it_once() {
    let mut sim = Sim::new(&[48.0, 33.0], false);
    for i in 1..=14 {
        sim.picture(i, (i - 1) * 47);
    }
    assert_eq!(sim.runner.waiting_device_index(), Some(14));
    let before = sim.runner.summary().unwrap().frames_skipped_busy;
    // What the worker does on a pause and at the end of the stream.
    sim.runner.drop_waiting();
    assert_eq!(sim.runner.waiting_device_index(), None);
    assert_eq!(sim.runner.summary().unwrap().frames_skipped_busy, before + 1);
    // A second call drops nothing (never more than one picture waits).
    sim.runner.drop_waiting();
    assert_eq!(sim.runner.summary().unwrap().frames_skipped_busy, before + 1);
}

/// 4 (pause, click and reset): a request handed over to an idle helper is never destroyed by
/// `drop_waiting`, which the worker calls in the same iteration that handed it over (a pause drops
/// the waiting picture; frames keep arriving while paused). Without this the handover race lost
/// the request: the step had already recorded the prompt and set "locking", but the job never
/// ran — a click stayed "Looking for the object…" for ever, a reset left the old object locked.
///
/// The handover and the drop race (the helper takes the job the moment the system schedules it),
/// so the test repeats the pair many times: with the fix every trial passes; without it, a trial
/// that wins the race loses the request and fails.
#[test]
fn a_handed_over_click_or_reset_survives_drop_waiting() {
    const TRIALS: usize = 60;
    let wait = std::time::Duration::from_secs(30);
    for trial in 0..TRIALS {
        let (event_tx, events) = channel::<HelperEvent>();
        let (release_tx, release_rx) = channel::<()>();
        let (exit_tx, exit_rx) = channel::<()>();
        let backend = ControlledBackend::new(&[48.0], event_tx.clone(), release_rx);
        let state = Arc::new(LiveAiState::with_backend(backend.clone()));
        state.set_enabled(true);
        state.set_idle_signal(event_tx);
        state.set_exit_signal(exit_tx);
        let mut runner = LiveAiRunner::new(Arc::clone(&state));
        // The helper waits for a picture.
        match events.recv_timeout(wait) {
            Ok(HelperEvent::Idle) => {}
            other => panic!("trial {trial}: expected the helper to wait, got {other:?}"),
        }
        if trial % 2 == 0 {
            // A click, handed over while the helper waits, then the pause drop at once.
            state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
            runner.step(1, 0, Some(&rgb()));
            runner.drop_waiting();
            // The click must still reach the AI (the step already recorded the prompt).
            match events.recv_timeout(wait) {
                Ok(HelperEvent::Busy { device_index, .. }) => assert_eq!(device_index, 1, "trial {trial}: wrong picture"),
                other => panic!("trial {trial}: the handed-over click never reached the AI: {other:?}"),
            }
            assert_eq!(lock(&backend.prompts).as_slice(), &[1u64], "trial {trial}: the click was lost");
            let _ = release_tx.send(());
        } else {
            // A reset, handed over the same way: it must still reach the session. The reset job
            // makes no model call, so the helper runs it and waits again.
            state.reset();
            runner.step(1, 0, Some(&rgb()));
            runner.drop_waiting();
            match events.recv_timeout(wait) {
                Ok(HelperEvent::Idle) => {}
                other => panic!("trial {trial}: the handed-over reset never ran: {other:?}"),
            }
            assert_eq!(*lock(&backend.resets), 1, "trial {trial}: the reset was lost");
        }
        // Leave nothing blocked behind: the runner drops, the helper exits.
        drop(runner);
        exit_rx.recv_timeout(wait).expect("the helper did not exit");
    }
}

/// 5: the record counts the pictures that waited, beside `frames_skipped_busy`.
#[test]
fn the_record_counts_the_pictures_that_waited() {
    let log = Sim::new(&[48.0, 33.0], false).run(40, 47);
    let summary = log.summary.expect("a summary");
    let waited = summary.frames_waited.expect("pictures waited");
    assert!(waited > 0);
    let json = serde_json::to_value(&summary).unwrap();
    assert_eq!(json["frames_waited"], serde_json::json!(waited));
    assert!(json.get("frames_skipped_busy").is_some(), "the field must sit beside frames_skipped_busy");
    // A run where nothing waited omits the field (old records load unchanged, see scancraft-io).
    let slow = Sim::new(&[120.0], false).run(30, 47);
    let json = serde_json::to_value(slow.summary.as_ref().unwrap()).unwrap();
    assert!(json.get("frames_waited").is_none(), "the field must be omitted when nothing waited");
}

/// 2 (AI time): the pace counts the helper's whole per-picture work, not only the model's
/// total_ms — the anchor run_job does around the call is part of the time the AI is busy. With
/// total_ms alone, an AI whose real time exceeds the picture distance still looks like it keeps
/// up: every picture would wait and the masks would get older, and the pace would never switch
/// off. Here total_ms is 40 against one picture every 47 ms (inside the 90 % headroom of 42.3
/// alone); a big mask makes the anchor work measurable and pushes the sample over the limit.
#[test]
fn the_pace_counts_the_anchor_time_beside_the_model_total() {
    // Big mask: the anchor work around the call is measurable and counts.
    let big = Sim::new(&[40.0], false).mask_size(4000, 4000).run(16, 47);
    let summary = big.summary.as_ref().unwrap();
    assert!(
        summary.anchor_mean_ms > 1.0,
        "the big mask gave no measurable anchor time ({} ms) — the test cannot discriminate",
        summary.anchor_mean_ms
    );
    assert!(
        big.allowed_after.iter().all(|a| !a),
        "the pace ignored the anchor time and let a too-slow AI wait: {:?}",
        big.allowed_after
    );
    // The same drive with a small mask (anchor about zero) does start waiting: the drive can
    // enter, so the big-mask run above discriminates.
    let small = Sim::new(&[40.0], false).run(16, 47);
    assert!(
        small.allowed_after.iter().any(|a| *a),
        "the small-mask drive never enters waiting — it cannot discriminate: {:?}",
        small.allowed_after
    );
}

/// 2 (limits, exit): between the two limits the decision stays. An AI whose smoothed time sits
/// between 90 % and 100 % of the picture distance keeps waiting (it entered earlier, at 33 ms);
/// it must not switch off at 90 % — only at 100 %, where the average no longer fits. With the
/// exit limit at 90 % this run would switch off.
#[test]
fn the_pace_keeps_waiting_between_the_two_limits() {
    // 8 fast calls (33 ms) to enter, then 45 ms: the mean rises towards 45 and never reaches 47.
    let mut times = vec![33.0; 8];
    times.extend([45.0; 40]);
    let log = Sim::new(&times, false).run(40, 47);
    let first_allowed = log.allowed_after.iter().position(|a| *a).expect("the pace learns to allow waiting");
    assert!(
        log.allowed_after[first_allowed..].iter().all(|a| *a),
        "the pace switched off between the two limits: {:?}",
        log.allowed_after
    );
}

/// 2 (limits, enter): waiting starts only with 10 % headroom. An AI at 43 ms against one picture
/// every 47 ms sits between 90 % (42.3) and 100 % (47) and must never start waiting; with the
/// enter limit at 100 % it would.
#[test]
fn the_pace_does_not_start_waiting_without_headroom() {
    let log = Sim::new(&[43.0], false).run(24, 47);
    assert!(
        log.allowed_after.iter().all(|a| !a),
        "waiting started without the 10 % headroom: {:?}",
        log.allowed_after
    );
    assert_eq!(log.summary.as_ref().unwrap().frames_waited, None);
}

/// 2 (warm-up): the first answers after loading are left out (the model warms up). Three slow
/// calls (120 ms) then fast ones (33 ms) at one picture every 47 ms: with the warm-up left out,
/// waiting starts as soon as four fast answers are in; with the slow answers counted, they sit in
/// the window and delay the start by several pictures.
#[test]
fn the_first_answers_after_loading_are_left_out() {
    let mut times = vec![120.0; 3];
    times.extend([33.0; 40]);
    let log = Sim::new(&times, false).run(24, 47);
    let first_allowed = log.allowed_after.iter().position(|a| *a).expect("the pace learns to allow waiting");
    assert!(
        first_allowed <= 15,
        "waiting started only at picture {} — the slow warm-up answers were counted: {:?}",
        first_allowed + 1,
        log.allowed_after
    );
}
