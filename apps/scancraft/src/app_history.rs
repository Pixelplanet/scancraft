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

/// Keyframes taken out by the still-background notice, kept separately from the flags in
/// snapshots. The app owns this side table: a notice update records its ids here, and capture
/// settling and restore pass it back to the history. In particular, this is not a list of every
/// discarded frame — a later explicit Restore or Discard remains a user edit.
///
/// The table must follow `History` across project/tab swaps. Clear a pass when its history and
/// tracker are discarded and its ids can be reused; reset the whole table on a project change.
#[derive(Clone, Debug, Default)]
pub(crate) struct NoticeDiscards {
    by_pass: std::collections::HashMap<u32, std::collections::HashSet<u64>>,
}

impl NoticeDiscards {
    /// Records only transitions caused by the notice. The caller must not add ids that were
    /// already discarded by the user (or duplicate/unknown ids): those are not notice provenance.
    pub(crate) fn record(&mut self, pass: u32, frames: &[u64]) {
        if !frames.is_empty() {
            self.by_pass.entry(pass).or_default().extend(frames.iter().copied());
        }
    }

    pub(crate) fn clear(&mut self, pass: u32) {
        self.by_pass.remove(&pass);
    }

    fn contains(&self, pass: u32, frame: u64) -> bool {
        self.by_pass.get(&pass).is_some_and(|frames| frames.contains(&frame))
    }
}

impl History {
    /// Records the state before a capture. The undone steps are set aside instead of dropped:
    /// they come back when the capture turns out to have caught nothing.
    pub fn push_capture(&mut self, snapshot: Snapshot) -> Vec<String> {
        let undone = std::mem::take(&mut self.redo);
        let dropped = self.push(snapshot);
        self.set_aside = undone;
        dropped
    }

    /// Pass `pass`'s capture keeps its step: what it set aside cannot come back any more. Only
    /// if it is the newest capture — a late worker of an earlier pass must leave the list of a
    /// capture that has started since.
    pub fn capture_kept(&mut self, pass: u32) {
        if self.undo.iter().rev().find_map(|s| s.capture).is_some_and(|c| c.pass == pass) {
            self.set_aside.clear();
        }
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
    /// belong to them too. A notice discard is different from a pause edit: only its ids are
    /// folded into these unfinished snapshots, and only with OR, so an unrelated user edit keeps
    /// its old flag. Resync gives a later explicit Restore or Discard priority over this provenance.
    fn finish_capture_states(&mut self, pass: u32, now: &PassSnapshot, notices: &NoticeDiscards) {
        let from = self.undo.iter().rposition(|s| s.capture.is_some_and(|c| c.pass == pass)).map_or(self.undo.len(), |i| i + 1);
        let now_flags: std::collections::HashMap<u64, bool> = now.keyframes.iter().map(|k| (k.id, k.discarded)).collect();
        for p in self.undo[from..].iter_mut().flat_map(|s| &mut s.passes).filter(|p| p.id == pass && p.unfinished) {
            p.frames = now.frames;
            p.rgb_keyframes = now.rgb_keyframes.clone();
            p.markers = now.markers.clone();
            for k in &mut p.keyframes {
                if notices.contains(pass, k.id) {
                    k.discarded |= now_flags.get(&k.id).copied().unwrap_or(false);
                }
            }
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

    /// The newest listed flag on the redo branch (`History::jump` pushes the state being left,
    /// so iteration order is newest first). Notice discards are not history steps, so an old
    /// snapshot must not erase one; using the newest listed flag also lets a later explicit
    /// Restore or Discard win over the notice.
    fn newest_flag(&self, pass: u32, frame: u64) -> Option<bool> {
        self.redo.iter().find_map(|s| {
            s.passes
                .iter()
                .find(|p| p.id == pass)
                .and_then(|p| p.keyframes.iter().find(|k| k.id == frame))
                .map(|k| k.discarded)
        })
    }

    /// The flag ahead of a restored state. Ordinary frames use the next state that knows them;
    /// notice-provenance frames use the newest one, falling back to the capture-aware lookup.
    fn ahead_flag(&self, pass: u32, frame: u64, notice: bool) -> Option<bool> {
        if notice {
            self.newest_flag(pass, frame).or_else(|| self.later_flag(pass, frame))
        } else {
            self.later_flag(pass, frame)
        }
    }

    /// What the tracker of a restored pass needs to be in the pass's state, or `None` when it is
    /// (the pass then lists all the tracker's frames, also discarded ones added since). Only the
    /// automatic notice ids in `notices` use the ahead flag; all other known frames keep the
    /// snapshot's flag, so ordinary frame edits remain undoable.
    pub(crate) fn resync_with_notices(&self, p: &mut PassSnapshot, notices: &NoticeDiscards) -> Option<Resync> {
        let known: std::collections::HashMap<u64, bool> = p.keyframes.iter().map(|k| (k.id, k.discarded)).collect();
        let mut desired = known.clone();
        let ahead: std::collections::HashMap<u64, bool> = known
            .keys()
            .filter(|id| notices.contains(p.id, **id))
            .filter_map(|id| self.ahead_flag(p.id, *id, true).map(|discarded| (*id, discarded)))
            .collect();
        for (id, discarded) in &mut desired {
            if let Some(ahead) = ahead.get(id) {
                *discarded = *ahead;
            }
        }
        // The points of the state are of fewer frames than it has.
        // (An imported pass has no frames to make its points from.)
        let mut rebuild = p.unfinished && p.surface.is_none();
        // A notice-aware flag can differ from the snapshot even when the tracker already has
        // that flag. The restored layer was made with the snapshot flag, so rebuild it too.
        rebuild |= desired.iter().any(|(id, discarded)| known.get(id).is_some_and(|old| *old != *discarded));
        let mut differs = true;
        if let Ok(t) = p.tracker.try_lock() {
            let current: std::collections::HashMap<u64, bool> = t.keyframes().iter().map(|k| (k.id, k.discarded)).collect();
            // If no state ahead lists a notice frame, its live tracker flag is the newest
            // evidence (and prevents a later automatic discard being resurrected).
            for (id, discarded) in &mut desired {
                if notices.contains(p.id, *id) && !ahead.contains_key(id) {
                    if let Some(current) = current.get(id) {
                        *discarded = *current;
                    }
                }
            }
            rebuild |= desired.iter().any(|(id, discarded)| known.get(id).is_some_and(|old| *old != *discarded));
            differs = t.keyframes().iter().any(|k| desired.get(&k.id).is_some_and(|d| *d != k.discarded));
            for k in t.keyframes().iter().filter(|k| !known.contains_key(&k.id)) {
                let discarded = self.ahead_flag(p.id, k.id, notices.contains(p.id, k.id)).unwrap_or(k.discarded);
                rebuild |= !discarded;
                differs |= discarded != k.discarded;
                desired.insert(k.id, discarded);
            }
            if !differs && !rebuild {
                p.keyframes = KeyframeInfo::list(&t);
            }
        }
        let flags = desired.into_iter().collect();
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
        let mut dropped = self.history.push_capture(before);
        let live = self.snapshot("").blocks();
        dropped.extend(self.history.trim(&live));
        self.note_history_dropped(&dropped);
    }

    /// Replace and Use the Result promise that Undo brings the old pass back while the step is in
    /// the history: when a full history drops such a step, the next message says so. (Not said
    /// here: the caller's own message would overwrite it at once.)
    pub(crate) fn note_history_dropped(&mut self, dropped: &[String]) {
        for label in ["Track Again", "Check Pass"] {
            if !dropped.iter().any(|d| d == label) {
                continue;
            }
            let note = format!("Undo no longer reaches {label}: the history is full");
            match &mut self.carried_note {
                Some(said) if said.contains(&note) => {}
                Some(said) => *said = format!("{said} · {note}"),
                None => self.carried_note = Some(note),
            }
        }
    }

    /// Whether pass `id`'s surface is still being worked on by its scan worker (during the capture
    /// and for the frames left after Stop).
    pub(crate) fn unfinished(&self, id: u32) -> bool {
        self.active_pass == Some(id) || self.pending_final.contains_key(&id) || self.scan_workers.running(id) > 0
    }

    /// The capture of pass `pass` is over and its last frame is in: steps recorded meanwhile get
    /// what it brought, and one that brought nothing is no step.
    pub(crate) fn settle_capture_step(&mut self, pass: u32) {
        let notices = self.notice_discards.clone();
        self.settle_capture_step_with_notices(pass, &notices);
        if !self.passes.iter().any(|p| p.id == pass) {
            self.notice_discards.clear(pass);
        }
    }

    /// [`Self::settle_capture_step`] with the notice ids collected while the capture ran. The app
    /// calls this variant once it stores those ids in its side table.
    pub(crate) fn settle_capture_step_with_notices(&mut self, pass: u32, notices: &NoticeDiscards) {
        let now = self.snapshot("");
        let Some(p) = now.passes.iter().find(|p| p.id == pass) else {
            self.history.drop_capture(pass, true);
            return;
        };
        self.history.finish_capture_states(pass, p, notices);
        let Some(before) = self.history.before_capture(pass) else { return };
        let Some(step) = before.capture.filter(|c| c.continued) else {
            self.history.capture_kept(pass);
            return;
        };
        let was = before.passes.iter().find(|b| b.id == pass);
        // (Continuing also takes back an object accepted for the whole pass: that is a change.)
        let changed = p.keyframes.iter().any(|k| k.id >= step.from_frame) || was.is_none_or(|b| b.meta.object_set != p.meta.object_set);
        if !changed {
            self.history.drop_capture(pass, false);
            return;
        }
        self.history.capture_kept(pass);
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::CloudLayer;
    use crate::project::{PassMeta, PassStart};
    use scancraft_core::PointCloud;
    use scancraft_driver::ScanConfig;
    use std::sync::{Arc, Mutex};

    const PASS: u32 = 7;

    fn keyframe(id: u64, discarded: bool) -> KeyframeInfo {
        KeyframeInfo {
            id,
            rmse_mm: 0.0,
            visibility_conflict: 0.0,
            new_points: 0,
            points: 0,
            discarded,
            keyframe: true,
            view: true,
        }
    }

    /// A local history seam: real snapshots and a real (empty) tracker, without starting a
    /// scanner or requiring the app.rs notice-collection wiring.
    fn pass(flags: &[(u64, bool)], unfinished: bool) -> PassSnapshot {
        PassSnapshot {
            id: PASS,
            name: "Pass".into(),
            layer: CloudLayer::new(PointCloud::new(), 0),
            frames: flags.len() as u64,
            tracker: Arc::new(Mutex::new(scancraft_slam::Tracker::new())),
            keyframes: flags.iter().map(|&(id, discarded)| keyframe(id, discarded)).collect(),
            meta: PassMeta::new(ScanConfig::default(), None, PassStart::Moved),
            mask: crate::isolation::new_cache(),
            surface: None,
            edit: None,
            rgb_keyframes: Vec::new(),
            markers: Vec::new(),
            unfinished,
        }
    }

    fn state(flags: &[(u64, bool)], unfinished: bool, capture: Option<CaptureStep>) -> Snapshot {
        Snapshot {
            passes: vec![pass(flags, unfinished)],
            capture,
            ..Default::default()
        }
    }

    fn sorted(mut flags: Vec<(u64, bool)>) -> Vec<(u64, bool)> {
        flags.sort_by_key(|&(id, _)| id);
        flags
    }

    fn listed(p: &PassSnapshot) -> Vec<(u64, bool)> {
        sorted(p.keyframes.iter().map(|k| (k.id, k.discarded)).collect())
    }

    fn capture() -> CaptureStep {
        CaptureStep {
            pass: PASS,
            from_frame: 0,
            continued: false,
        }
    }

    #[test]
    fn pause_edit_then_later_notice_discard_then_ctrl_z() {
        let mut history = History::default();
        history.undo.push(Snapshot {
            capture: Some(capture()),
            ..Default::default()
        });
        // The pause edit's snapshot predates both the user discard of frame 1 and the
        // later automatic notice discard of frame 2.
        history.undo.push(state(&[(1, false), (2, false)], true, None));
        let now = pass(&[(1, true), (2, true)], false);
        let mut notices = NoticeDiscards::default();
        notices.record(PASS, &[2]);

        history.finish_capture_states(PASS, &now, &notices);
        assert_eq!(
            listed(&history.undo[1].passes[0]),
            vec![(1, false), (2, true)],
            "finishing copies only the notice id, not the user edit's new flag"
        );

        // Ctrl+Z: the current state goes onto redo and the pause snapshot is restored.
        let current = state(&[(1, true), (2, true)], false, None);
        let mut restored = history.jump(current, -1).expect("undo the pause edit");
        let resync = history.resync_with_notices(&mut restored.passes[0], &notices).expect("resync the restored pass");
        assert_eq!(
            sorted(resync.flags),
            vec![(1, false), (2, true)],
            "undo restores the user edit but does not resurrect the later notice discard"
        );
    }

    #[test]
    fn later_explicit_restore_or_discard_wins_over_notice_provenance() {
        for (before, after, expected, choice) in [
            (true, false, false, "restore"),
            (false, true, true, "discard"),
        ] {
            let mut history = History::default();
            history.undo.push(Snapshot {
                capture: Some(capture()),
                ..Default::default()
            });
            history.undo.push(state(&[(2, before)], true, None));
            let mut notices = NoticeDiscards::default();
            notices.record(PASS, &[2]);
            let now = pass(&[(2, after)], false);
            history.finish_capture_states(PASS, &now, &notices);

            // `after` is the later explicit user choice, now the newest state on redo.
            let current = state(&[(2, after)], false, None);
            let mut restored = history.jump(current, -1).expect("undo to the older snapshot");
            let resync = history.resync_with_notices(&mut restored.passes[0], &notices).expect("resync");
            assert_eq!(sorted(resync.flags), vec![(2, expected)], "later explicit {choice} must win");
        }
    }
}
