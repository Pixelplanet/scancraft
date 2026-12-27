//! Hybrid HD with the live AI mask: every frame waits until the AI has answered a picture at or
//! after its own, about a quarter of a second, and is then cut to the object
//! ([`crate::live_ai::LiveAiRunner::object_on`]) and tracked by it alone. The object may be turned
//! by hand, so no pose says where an older mask lies on a newer frame.

use std::collections::VecDeque;
use std::sync::Arc;

use scancraft_core::{ColorCamera, SensorFrame};
use scancraft_pipeline::PreparedFrame;
use scancraft_segment::Mask2D;

use crate::live_ai::{LiveAiRunner, LivePhase, ObjectOn, MAX_MASK_LAG_MS};

/// Most frames that wait (a Hybrid HD frame holds about 10 MB). At 21 frames a second the time
/// limit comes first.
const MAX_WAITING: usize = 20;

/// Frames taken out of the line for one that comes in: more than one, or a line that grew during a
/// stall never gets shorter; not many, or the AI waits for its next picture.
pub const PER_ARRIVAL: usize = 2;

/// Most frames in work at a time while they wait. More than usual (`worker::pool_size`): a frame has a
/// quarter of a second anyway, and with two in work every pause of the worker cost one.
pub const WINDOW: usize = 8;

/// The session setting that says its frames were used this way ([`crate::replay`]).
pub const MASK_WAITS: &str = "live_mask_waits";

/// A frame that waits.
pub struct Waiting {
    pub frame: SensorFrame,
    pub prepared: Option<PreparedFrame>,
    pub host_ms: Option<u64>,
}

/// What a waiting frame is used with: the object on its colour picture, or why not at all.
pub type Object = Result<(Arc<Mask2D>, Arc<ColorCamera>), LivePhase>;

#[derive(Default)]
pub struct MaskWait {
    line: VecDeque<Waiting>,
}

impl MaskWait {
    pub fn push(&mut self, frame: Waiting) {
        self.line.push_back(frame);
    }

    /// Empties the line; returns how many frames were in it.
    pub fn clear(&mut self) -> u64 {
        std::mem::take(&mut self.line).len() as u64
    }

    /// The oldest frame, once it is known what to do with it. What it is used with goes into the
    /// record ([`LiveAiRunner::settle`]).
    pub fn next(&mut self, ai: &mut LiveAiRunner) -> Option<(Waiting, Object)> {
        let newest = self.line.back()?.frame.timestamp_ms;
        let front = &self.line.front()?.frame;
        let camera = front.color.as_ref().and_then(|c| c.camera.clone());
        let late = newest.saturating_sub(front.timestamp_ms) >= MAX_MASK_LAG_MS || self.line.len() > MAX_WAITING;
        let (object, iou, age) = match (camera, ai.object_on(front.frame_index)) {
            (None, _) => (Err(LivePhase::NoColour), 0.0, 0),
            (Some(camera), ObjectOn::Mask(mask, iou, age)) => (Ok((mask, camera)), iou, age),
            (_, ObjectOn::Hold(why)) => (Err(why), 0.0, 0),
            (_, ObjectOn::Wait) if late => (Err(LivePhase::Lagging), 0.0, 0),
            (_, ObjectOn::Wait) => return None,
        };
        ai.settle(front.frame_index, front.timestamp_ms, object.as_ref().map(|(mask, _)| (&**mask, iou, age)).map_err(Clone::clone));
        Some((self.line.pop_front()?, object))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::live_ai::{LiveAction, LiveAiState};
    use crate::live_ai_truth::{SimScene, TruthBackend};
    use scancraft_driver::mock::{MockMotion, MockObject};
    use scancraft_io::live_mask::{GateDecision, LiveMaskEvent};

    /// Every frame of a scan through the line, the AI answering `lag` frames late: what each was
    /// used with, the most frames that waited, and the gates recorded.
    fn through(lag: u64, change: impl Fn(&mut SensorFrame)) -> (Vec<(u64, Object)>, usize, Vec<(u64, GateDecision)>) {
        let (_, out, most, gates) = run_line(lag, 50, 40, change);
        (out, most, gates)
    }

    /// As `through`, but also how many frames each arrival took out of the line.
    fn run_line(lag: u64, period_ms: u64, frames: u64, change: impl Fn(&mut SensorFrame)) -> (Vec<usize>, Vec<(u64, Object)>, usize, Vec<(u64, GateDecision)>) {
        let scene = SimScene::new("line", Default::default(), MockMotion { period_ms, ..Default::default() }, frames);
        let state = Arc::new(LiveAiState::with_backend(TruthBackend::new(scene.clone(), 0)));
        state.set_lockstep(true);
        state.set_sim_lag_frames(lag);
        state.set_enabled(true);
        let (nx, ny) = scene.click_on(MockObject::Vase, 1).unwrap();
        state.act(LiveAction::Include { nx, ny });
        let mut ai = LiveAiRunner::new(state);
        let (mut line, mut out, mut most, mut drains) = (MaskWait::default(), Vec::new(), 0, Vec::new());
        for frame in &scene.frames {
            let mut frame = frame.clone();
            change(&mut frame);
            ai.step(frame.frame_index, frame.timestamp_ms, frame.color.as_ref().map(|c| &c.image));
            line.push(Waiting { frame, prepared: None, host_ms: None });
            most = most.max(line.line.len());
            let before = out.len();
            out.extend(std::iter::from_fn(|| line.next(&mut ai)).take(PER_ARRIVAL).map(|(w, object)| (w.frame.frame_index, object)));
            drains.push(out.len() - before);
        }
        assert_eq!(out.len() as u64 + line.clear(), frames);
        assert!(out.iter().map(|o| o.0).eq(1..=out.len() as u64), "in order, each once");
        let gates = ai.take_recorded_events(0).into_iter().filter_map(|e| match e {
            LiveMaskEvent::Gate { frame_index, decision, .. } => Some((frame_index, decision)),
            _ => None,
        });
        (drains, out, most, gates.collect())
    }

    #[test]
    fn a_frame_waits_until_the_answer_after_it_and_no_longer_than_the_limit() {
        let (out, most, gates) = through(4, |_| ());
        assert!(out.len() >= 32 && out.iter().all(|o| o.1.is_ok()) && most <= 9, "{} out, {most} waited", out.len());
        assert!(gates.iter().map(|g| g.0).eq(1..=out.len() as u64) && gates.iter().all(|g| g.1 == GateDecision::Masked));

        // The AI never answers: 800 ms at 50 ms a frame.
        let (out, most, gates) = through(1_000, |_| ());
        assert!(out.iter().all(|o| matches!(o.1, Err(LivePhase::Lagging))) && gates.iter().all(|g| g.1 == GateDecision::Hold));
        assert_eq!((out.len(), most), (24, 17));

        // Without its camera a picture says nothing about the depth.
        let (out, ..) = through(0, |f| if f.frame_index % 2 == 0 { f.color.as_mut().unwrap().camera = None });
        assert!(out.len() == 40 && out.iter().all(|(n, o)| if n % 2 == 0 { matches!(o, Err(LivePhase::NoColour)) } else { o.is_ok() }));
    }

    #[test]
    fn a_fast_line_is_capped_by_the_frame_count_before_the_time_limit() {
        // 20 ms a frame: the 800 ms limit alone would let 40 frames wait, so only the cap on their
        // number keeps the line short (a Hybrid HD frame holds about 10 MB).
        let (_, out, most, gates) = run_line(1_000, 20, 60, |_| ());
        assert!(out.iter().all(|o| matches!(o.1, Err(LivePhase::Lagging))) && gates.iter().all(|g| g.1 == GateDecision::Hold));
        assert!(most <= MAX_WAITING + 1, "{most} waited, cap is {MAX_WAITING}");
        assert!(out.len() >= 60 - (MAX_WAITING + 1), "only {} of 60 came out", out.len());
    }

    #[test]
    fn an_arrival_takes_more_than_one_frame_out_when_several_wait_at_the_front() {
        // The AI answers every third picture (lag 3) and is busy in between, so the line grows
        // while it works; one answer then settles every frame between the answers before and after
        // it, and several wait at the front at once. An arrival must take more than one out
        // (PER_ARRIVAL), or a line that grew while the AI was busy never gets shorter.
        let (drains, out, _, gates) = run_line(3, 50, 40, |_| ());
        assert!(drains.iter().any(|&d| d > 1), "no arrival took more than one frame out: {drains:?}");
        assert!(out.iter().all(|o| o.1.is_ok()) && gates.iter().all(|g| g.1 == GateDecision::Masked), "{out:?} {gates:?}");
    }
}
