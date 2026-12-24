//! Captures in the undo history. A capture is a step like any other ("Scan Pass 2", "Continue
//! Pass 1"), recorded when its first frame is in, so undoing an older step has to go back over it
//! and says so; it can never take the newer scan away unnoticed.
//!
//! The snapshots share a pass's tracker (they hold no copy of its frames), so what a restored
//! state means for the tracker's frames is worked out here: frames of a capture that lies after
//! that state are discarded (they stay stored, and Redo brings them back), all others keep the
//! state they had.

use crate::app::{ScanCraftApp, Tone};
use crate::model::{CaptureStep, History, JobResult, KeyframeInfo, PassSnapshot, Snapshot};

pub(crate) const STILL_FINISHING: &str = "The last capture is still being finished: try again in a moment";

impl History {
    /// Records the state before a capture. The undone steps are set aside instead of dropped:
    /// they come back when the capture turns out to have caught nothing.
    pub fn push_capture(&mut self, snapshot: Snapshot) {
        let undone = std::mem::take(&mut self.redo);
        self.push(snapshot);
        self.set_aside = undone;
    }

    /// Names the newest step (a new pass gets its name after the state before it was recorded).
    pub fn relabel_last(&mut self, label: String) {
        if let Some(s) = self.undo.last_mut() {
            s.label = label;
        }
    }

    /// The state before pass `pass`'s last capture.
    pub fn before_capture(&self, pass: u32) -> Option<&Snapshot> {
        self.undo.iter().rev().find(|s| s.capture.is_some_and(|c| c.pass == pass))
    }

    /// Takes the step of pass `pass`'s last capture out again: the capture added nothing. `gone`:
    /// nor is its pass there any more.
    pub fn drop_capture(&mut self, pass: u32, gone: bool) {
        let Some(at) = self.undo.iter().rposition(|s| s.capture.is_some_and(|c| c.pass == pass)) else { return };
        self.undo.remove(at);
        if gone {
            for s in &mut self.undo[at..] {
                s.passes.retain(|p| p.id != pass);
            }
        }
        if at == self.undo.len() && self.redo.is_empty() {
            self.redo = std::mem::take(&mut self.set_aside);
        }
    }

    /// Steps recorded while pass `pass` was captured (frames discarded during a pause) knew only
    /// what had come in until then: the frame count, pictures and markers of the finished capture
    /// belong to them too.
    fn finish_capture_states(&mut self, pass: u32, now: &PassSnapshot) {
        let from = self.undo.iter().rposition(|s| s.capture.is_some_and(|c| c.pass == pass)).map_or(self.undo.len(), |i| i + 1);
        for p in self.undo[from..].iter_mut().flat_map(|s| &mut s.passes).filter(|p| p.id == pass && p.unfinished) {
            p.frames = now.frames;
            p.rgb_keyframes = now.rgb_keyframes.clone();
            p.markers = now.markers.clone();
        }
    }

    /// The states recorded during pass `pass`'s last capture, which had added frames by then, lose
    /// the results made from the pass before it.
    /// `unread`: the unread results that still hold.
    fn drop_results_of_a_pause(&mut self, pass: u32, unread: &[scancraft_io::project::OutputRecord]) {
        let from = self.undo.iter().rposition(|s| s.capture.is_some_and(|c| c.pass == pass)).map_or(self.undo.len(), |i| i + 1);
        for s in self.undo[from..].iter_mut().filter(|s| s.passes.iter().any(|p| p.id == pass && p.unfinished)) {
            if s.merged.as_ref().is_some_and(|m| m.passes.is_empty() || m.passes.contains(&pass)) {
                s.merged = None;
            }
            if s.mesh.as_ref().is_some_and(|m| m.source.as_ref().is_none_or(|f| f.passes.contains(&pass))) {
                s.mesh = None;
            }
            s.unread_outputs.retain(|o| unread.contains(o));
        }
    }

    /// A save has left out all unread results but `kept`: their files are gone, no state keeps them.
    pub fn forget_unread_outputs(&mut self, kept: &[scancraft_io::project::OutputRecord]) {
        for s in self.undo.iter_mut().chain(&mut self.redo).chain(&mut self.set_aside) {
            s.unread_outputs.retain(|o| kept.contains(o));
        }
    }

    /// The unread `parts` of pass `pass` have been replaced on disk: no state keeps them.
    pub fn forget_unread(&mut self, pass: u32, parts: &[crate::app::unread::Part]) {
        for p in self.undo.iter_mut().chain(&mut self.redo).chain(&mut self.set_aside).flat_map(|s| &mut s.passes).filter(|p| p.id == pass) {
            p.meta.unread.retain(|u| !parts.contains(&u.part));
        }
    }

    /// The captures between the current state and the one `steps` away.
    fn captures_crossed(&self, steps: isize) -> Vec<CaptureStep> {
        let list = if steps < 0 { &self.undo } else { &self.redo };
        list.iter().rev().take(steps.unsigned_abs()).filter_map(|s| s.capture).collect()
    }

    /// Notes that the newest step (Recover) made pass `pass`.
    pub fn note_recovered(&mut self, pass: u32) {
        if let Some(s) = self.undo.last_mut() {
            s.recovered.push(pass);
        }
    }

    /// The passes of the states between the current one and the one `steps` away, that one
    /// included, and the passes Recover made on the way.
    fn passes_crossed(&self, steps: isize) -> (Vec<u32>, Vec<u32>) {
        let list = if steps < 0 { &self.undo } else { &self.redo };
        let crossed = list.iter().rev().take(steps.unsigned_abs());
        (crossed.clone().flat_map(|s| s.passes.iter().map(|p| p.id)).collect(), crossed.flat_map(|s| s.recovered.iter().copied()).collect())
    }

    /// What frame `frame` of pass `pass` is in the current state when that state does not know it
    /// (its tracker got the frame later): discarded when a capture after this state added it, else
    /// as in the next state that knows it. `None`: as it is.
    fn later_flag(&self, pass: u32, frame: u64) -> Option<bool> {
        for s in self.redo.iter().rev() {
            if s.capture.is_some_and(|c| c.pass == pass && frame >= c.from_frame) {
                return Some(true);
            }
            if let Some(k) = s.passes.iter().find(|p| p.id == pass).and_then(|p| p.keyframes.iter().find(|k| k.id == frame)) {
                return Some(k.discarded);
            }
        }
        None
    }

    /// What the tracker of a restored pass needs to be in the pass's state, or `None` when it is
    /// (the pass then lists all the tracker's frames, also discarded ones added since).
    pub fn resync(&self, p: &mut PassSnapshot) -> Option<Resync> {
        let known: std::collections::HashMap<u64, bool> = p.keyframes.iter().map(|k| (k.id, k.discarded)).collect();
        let mut flags: Vec<(u64, bool)> = known.iter().map(|(id, d)| (*id, *d)).collect();
        // The points of the state are of fewer frames than it has.
        // (An imported pass has no frames to make its points from.)
        let mut rebuild = p.unfinished && p.surface.is_none();
        let mut differs = true;
        if let Ok(t) = p.tracker.try_lock() {
            differs = t.keyframes().iter().any(|k| known.get(&k.id).is_some_and(|d| *d != k.discarded));
            for k in t.keyframes().iter().filter(|k| !known.contains_key(&k.id)) {
                let discarded = self.later_flag(p.id, k.id).unwrap_or(k.discarded);
                rebuild |= !discarded;
                differs |= discarded != k.discarded;
                flags.push((k.id, discarded));
            }
            if !differs && !rebuild {
                p.keyframes = KeyframeInfo::list(&t);
            }
        }
        (differs || rebuild).then(|| Resync { pass: p.id, tracker: p.tracker.clone(), flags, rebuild })
    }
}

/// Brings a restored pass and its tracker together (`ScanCraftApp::spawn_frames_job`).
pub struct Resync {
    pub pass: u32,
    pub tracker: crate::model::SharedTracker,
    pub flags: Vec<(u64, bool)>,
    /// The pass's points come from the tracker; otherwise the restored ones are already right.
    pub rebuild: bool,
}

impl Resync {
    pub fn run(self, message: String) -> JobResult {
        match self.tracker.lock() {
            Ok(mut t) => {
                t.set_discarded_many(&self.flags);
                let points = self.rebuild.then(|| t.fused_points());
                JobResult::Resynced { pass: self.pass, points, keyframes: KeyframeInfo::list(&t), message }
            }
            Err(_) => JobResult::Failed("The pass's tracker is unavailable".into()),
        }
    }
}

impl ScanCraftApp {
    /// Records the capture that starts now as a step; `continued`: the pass it goes on with, else
    /// `pass` is new (named afterwards, `History::relabel_last`).
    pub(crate) fn record_capture(&mut self, pass: u32, continued: bool) {
        // Its Undo button would now take back the capture, not what the message is about.
        self.dismiss_toast();
        let from_frame = if continued {
            self.passes.iter().find(|p| p.id == pass).and_then(|p| p.tracker.lock().ok().and_then(|t| t.keyframes().iter().map(|k| k.id + 1).max())).unwrap_or(0)
        } else {
            0
        };
        let label = if continued { format!("Continue {}", self.pass_name(pass)) } else { "Scan".to_string() };
        let mut before = self.snapshot(&label);
        before.capture = Some(CaptureStep { pass, from_frame, continued });
        self.history.push_capture(before);
        let live = self.snapshot("").blocks();
        self.history.trim(&live);
    }

    /// Whether pass `id`'s surface is still being worked on by its scan worker (during the capture
    /// and for the frames left after Stop).
    pub(crate) fn unfinished(&self, id: u32) -> bool {
        self.active_pass == Some(id) || self.pending_final.contains_key(&id) || self.scan_workers.running(id) > 0
    }

    /// The capture of pass `pass` is over and its last frame is in: steps recorded meanwhile get
    /// what it brought, and one that brought nothing is no step.
    pub(crate) fn settle_capture_step(&mut self, pass: u32) {
        let now = self.snapshot("");
        let Some(p) = now.passes.iter().find(|p| p.id == pass) else {
            self.history.drop_capture(pass, true);
            return;
        };
        self.history.finish_capture_states(pass, p);
        let Some(before) = self.history.before_capture(pass) else { return };
        let Some(step) = before.capture.filter(|c| c.continued) else { return };
        let was = before.passes.iter().find(|b| b.id == pass);
        // (Continuing also takes back an object accepted for the whole pass: that is a change.)
        let changed = p.keyframes.iter().any(|k| k.id >= step.from_frame) || was.is_none_or(|b| b.meta.object_set != p.meta.object_set);
        if !changed {
            self.history.drop_capture(pass, false);
            return;
        }
        // Results made from the pass before do not hold its new frames. (They are in the state
        // before the capture; the states of a pause must not bring them back either.)
        let reason = format!("{} has new frames", self.pass_name(pass));
        self.passes_changed(&[pass], &reason);
        self.history.drop_results_of_a_pause(pass, &self.project.unread.outputs);
    }

    /// Refuses to delete pass `pass` (`None`: all) while its last frames are still being worked in:
    /// the state for Undo would be of a pass that is not finished.
    pub(crate) fn refuse_unfinished(&mut self, pass: Option<u32>) -> bool {
        let refuse = self.passes.iter().any(|p| pass.is_none_or(|id| id == p.id) && self.unfinished(p.id));
        if refuse {
            self.say(Tone::Warning, STILL_FINISHING);
        }
        refuse
    }

    /// Whether `tool` (Reconstruct, Make Solid, the point export) would take a pass whose last
    /// frames are still being worked in.
    pub(crate) fn solid_or_working_unfinished(&self, tool: crate::model::Tool) -> bool {
        let source = if tool == crate::model::Tool::MakeSolid { self.solid_mesh_source() } else { self.working_mesh_source() };
        source.from != crate::app::results::MadeFrom::MergedModel && source.passes.iter().any(|id| self.unfinished(*id))
    }

    /// Why the history cannot move `steps` steps now: one of them is a capture whose last frames
    /// are still being worked in.
    pub(crate) fn jump_waits(&self, steps: isize) -> bool {
        self.history.captures_crossed(steps).iter().any(|c| self.unfinished(c.pass))
    }

    /// Before a jump of `steps`: the passes it goes over were in the project, so one that is gone
    /// afterwards is a deleted pass (`deleted_passes`). Not so a pass Recover made when Recover is
    /// undone: that is a recording that was never saved again, to be offered and kept.
    pub(crate) fn note_seen_passes(&mut self, steps: isize) {
        let (passed, recovered) = self.history.passes_crossed(steps);
        let seen = &mut self.project.seen_passes;
        seen.extend(self.passes.iter().map(|p| p.id).chain(passed));
        if steps < 0 {
            seen.retain(|id| !recovered.contains(id));
        }
    }

    /// What a jump over captures does with them, to add to its message.
    pub(crate) fn captures_note(&self, steps: isize) -> Option<String> {
        let mut crossed = self.history.captures_crossed(steps);
        crossed.sort_by_key(|c| (c.pass, c.continued));
        // A pass that goes as a whole needs no word about its later captures.
        crossed.dedup_by_key(|c| c.pass);
        if crossed.is_empty() {
            return None;
        }
        // (Its name: the live pass, or for a Redo the one in the state it comes back with.)
        let name = |id: u32| self.passes.iter().find(|p| p.id == id).map(|p| p.name.clone()).or_else(|| self.history.redo_pass_name(id)).unwrap_or_else(|| format!("Pass {id}"));
        let list = |continued: bool| crossed.iter().filter(|c| c.continued == continued).map(|c| name(c.pass)).collect::<Vec<_>>();
        let (new, more) = (list(false), list(true));
        let mut parts = Vec::new();
        if steps < 0 {
            if !new.is_empty() {
                parts.push(format!("{} {} out of the project", new.join(", "), if new.len() == 1 { "is" } else { "are" }));
            }
            if !more.is_empty() {
                parts.push(format!("the frames added to {} are discarded", more.join(", ")));
            }
            Some(format!("{} · Redo brings {} back", parts.join(" · "), if new.len() == 1 && more.is_empty() { "it" } else { "them" }))
        } else {
            if !new.is_empty() {
                parts.push(format!("{} {} back", new.join(", "), if new.len() == 1 { "is" } else { "are" }));
            }
            if !more.is_empty() {
                parts.push(format!("the frames added to {} are back", more.join(", ")));
            }
            Some(parts.join(" · "))
        }
    }

    /// A restored pass and its tracker agree again.
    pub(crate) fn on_resynced(&mut self, pass: u32, keyframes: Vec<KeyframeInfo>, message: String) {
        if let Some(p) = self.passes.iter_mut().find(|p| p.id == pass) {
            p.keyframes = keyframes;
        }
        let _ = self.generation();
        self.say(Tone::Normal, message);
    }
}
