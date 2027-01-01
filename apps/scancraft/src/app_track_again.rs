//! Track Again in the app: the open card, the job, and the decision (Replace, Keep Both,
//! Reject). The run and the comparison are `crate::track_again`; the card is drawn by
//! `ui_track_again.rs`.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use scancraft_core::Transform;
use scancraft_driver::{AccuracyPreset, TrackingMode};
use scancraft_render::GpuPoint;

use super::*;
use crate::capture::CaptureLog;
use crate::object_masks::{Pictures, RecordedBackend};
use crate::object_pick::ObjectChoice;
use crate::track_again::{
    self as again, Counts, Options, Progress, Recordings, RunInput, TrackResult, TrackedAgain,
};

/// Why nothing else can change the project (or start a capture) while a result waits.
pub(crate) const TRACK_AGAIN_FIRST: &str = "Replace, keep or reject the new result first";

pub const DETAILS: [AccuracyPreset; 3] = [
    AccuracyPreset::HighDetail,
    AccuracyPreset::Standard,
    AccuracyPreset::FastPreview,
];

const OF_THIS_PROJECT: &str = " of this project";

/// Which of the two results the view shows.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TrackView {
    #[default]
    New,
    Old,
    Both,
}

/// A finished run waiting for a decision.
pub struct TrackProposal {
    pub result: TrackResult,
    /// The new points where the old pass is (in their own frame without a link).
    pub layer: CloudLayer,
    pub view: TrackView,
    /// The old points and the new ones in two colours, for Both.
    pub both: Option<[(u64, Arc<Vec<GpuPoint>>); 2]>,
}

/// The open Track Again card.
pub struct TrackAgainCard {
    pub pass: u32,
    pub options: Options,
    /// What the pass was recorded with.
    pub recorded: Options,
    pub window: (f32, f32),
    pub recorded_window: (f32, f32),
    pub tracking: Vec<TrackingMode>,
    /// For each of `tracking`: why it cannot follow one object alone.
    object_blocked: Vec<Option<&'static str>>,
    pub no_colour: Option<&'static str>,
    /// Tracked as Feature the pass would also read the turn from its pictures: the card offers the
    /// shape alone ([`Options::shape_alone`]).
    pub pictures_help: bool,
    pub recordings: Recordings,
    pub live: Counts,
    /// Frames the live scan received.
    pub received: u64,
    /// Said before the run: what will not carry over.
    pub notes: Vec<String>,
    /// Track only one object ([`Options::object`]).
    pub object: ObjectChoice,
    dir: PathBuf,
    /// The running job.
    pub run: Option<Arc<Progress>>,
    pub proposal: Option<Box<TrackProposal>>,
}

impl TrackAgainCard {
    pub fn set_tracking(&mut self, mode: TrackingMode) {
        self.options.tracking = mode;
        if let Some(i) = self.tracking.iter().position(|m| *m == mode) {
            self.object.block(self.object_blocked[i]);
        }
    }

    /// Sets one option by name (scripts). `false`: unknown, or the recording does not allow it.
    pub fn set_option(&mut self, what: &str, value: &str) -> bool {
        let same = |label: &str| {
            label
                .replace(' ', "")
                .eq_ignore_ascii_case(&value.replace(' ', ""))
        };
        match (what, value.parse::<f32>()) {
            ("near", Ok(mm)) => self.window.0 = mm,
            ("far", Ok(mm)) => self.window.1 = mm,
            ("tracking", _) => match self.tracking.iter().find(|m| same(m.label())) {
                Some(&m) => self.set_tracking(m),
                None => return false,
            },
            ("pictures", _) if self.pictures_help => self.options.shape_alone = value == "off",
            ("detail", _) => match DETAILS
                .iter()
                .find(|d| same(d.label()) || same(&format!("{:?}", d)))
            {
                Some(d) => self.options.accuracy = *d,
                None => return false,
            },
            _ => return self.object.set(what, value),
        }
        true
    }

    /// The recorded pictures are in the middle of the window, to choose the object on.
    pub fn picks_object(&self) -> bool {
        self.object.on && self.run.is_none() && self.proposal.is_none()
    }
}

/// What a run gives back to the interface.
pub struct TrackAgainDone {
    pub pass: u32,
    pub result: Result<Box<TrackResult>, String>,
}

/// A pass's files as last looked at: the menu asks every frame, the disk is not.
pub struct FilesSeen {
    pass: u32,
    at: Instant,
    dir: Result<PathBuf, String>,
}

const LOOK_AGAIN_AFTER: Duration = Duration::from_secs(2);

/// The folder (of `roots`) that holds every recording the capture record names, or why there is
/// none. `roots`: the project folder, then the working folder of recordings not saved yet.
/// `live_passes`: the ids of the passes that exist now, to check that a `raw_source` pass is
/// still there (SR-2, 2026-12-24 review: the advice must not point to a deleted pass).
pub(super) fn recordings_dir(
    log: &CaptureLog,
    id: u32,
    roots: &[Option<PathBuf>; 2],
    live_passes: &[u32],
) -> Result<PathBuf, String> {
    if let Some(source) = &log.record.raw_source {
        // Beside a pass kept by Keep Both the name says it; the pass number is for other projects.
        let short = source
            .find(OF_THIS_PROJECT)
            .map_or(source.as_str(), |i| &source[..i + OF_THIS_PROJECT.len()]);
        // The source pass's id is the ", pass N" suffix without_raw wrote.
        let source_id = source
            .rsplit_once(", pass ")
            .and_then(|(_, n)| n.trim().parse::<u32>().ok());
        if let Some(sid) = source_id {
            if source.contains(OF_THIS_PROJECT) && !live_passes.contains(&sid) {
                return Err(format!(
                    "Its recording belongs to {short}, which is deleted: the recording stays in the project folder (pass-{sid}); add the pass back from its recording to track it again"
                ));
            }
        }
        return Err(format!(
            "Its recording belongs to {short}: use Track Again there"
        ));
    }
    let names = again::recording_files(&log.record);
    if names.is_empty() {
        return Err("It was captured without a recording".into());
    }
    // Colour files alone hold nothing to track.
    let colour: Vec<&String> = log
        .record
        .captures
        .iter()
        .filter_map(|c| c.raw_rgb_file.as_ref())
        .chain(&log.record.raw_rgb)
        .collect();
    let holds = |root: &Path, colour_too: bool| {
        let dir = root.join(scancraft_io::project::pass_dir(id));
        names
            .iter()
            .filter(|n| {
                (colour_too || !colour.contains(n))
                    && std::fs::metadata(dir.join(n)).is_ok_and(|m| m.len() > 0)
            })
            .count()
    };
    let mut counts = [0, 1].map(|i| roots[i].as_deref().map_or(0, |r| holds(r, true)));
    if roots.iter().flatten().all(|r| holds(r, false) == 0) {
        counts = [0, 0];
    }
    match counts {
        [0, 0] => Err("Its recording is not in this project (a bundle leaves recordings out unless you include them)".into()),
        [_, 0] => Ok(roots[0].clone().unwrap_or_default()),
        [0, _] => Ok(roots[1].clone().unwrap_or_default()),
        _ => Err("Part of its recording is still in the working folder: save the project first".into()),
    }
}

impl ScanCraftApp {
    /// A result of Track Again waits for a decision.
    pub fn track_again_waits(&self) -> bool {
        self.track_again
            .as_ref()
            .is_some_and(|c| c.proposal.is_some())
    }

    /// Why no capture can start: a run is reading the recordings, or its result waits. A Check
    /// Pass run or result holds a capture too (the shared mechanism, `result_first`).
    pub fn track_again_holds_capture(&self) -> Option<&'static str> {
        if self.recovering.is_some() {
            return Some("Recordings are being recovered: wait for it, or cancel it");
        }
        if self.check_pass.as_ref().is_some_and(|c| c.run.is_some()) {
            return Some("Check Pass is running: wait for it, or cancel it");
        }
        if let Some(why) = self.result_first() {
            return Some(why);
        }
        let card = self.track_again.as_ref()?;
        card.run
            .is_some()
            .then_some("Track Again is running: wait for it, or cancel it")
    }

    /// Why Track Again cannot run on pass `id` now. Looks at the disk at most every two seconds.
    pub fn track_again_refusal(&self, id: u32) -> Option<String> {
        if let Some(why) = self.edit_blocked() {
            return Some(why.into());
        }
        if let Some(why) = self.proposal_blocks() {
            return Some(why.into());
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id) else {
            return Some("This pass is gone".into());
        };
        if p.is_fixed() {
            return Some("An imported scan has no recording to compute again".into());
        }
        if let Some(why) = p.track_again_unread() {
            return Some(why);
        }
        let Some(capture) = p.meta.capture.clone() else {
            return Some("It was captured without a recording".into());
        };
        if self.scan_workers.running(id) > 0 || self.pending_final.contains_key(&id) {
            return Some("The recording is still being written".into());
        }
        let roots = [self.project.store.data_dir(), self.project.staging.clone()];
        let Ok(log) = capture.lock() else {
            return Some("The pass's record is unavailable".into());
        };
        if !scancraft_driver::recording::wait_finished(&log.recording_stats(), Duration::ZERO) {
            return Some("The recording is still being written".into());
        }
        let mut seen = self.track_files.borrow_mut();
        if !seen
            .as_ref()
            .is_some_and(|f| f.pass == id && f.at.elapsed() < LOOK_AGAIN_AFTER)
        {
            *seen = Some(FilesSeen {
                pass: id,
                at: Instant::now(),
                dir: recordings_dir(&log, id, &roots, &self.passes.iter().map(|p| p.id).collect::<Vec<_>>()),
            });
        }
        seen.as_ref().and_then(|f| f.dir.as_ref().err().cloned())
    }

    /// Opens the card on pass `id`.
    pub fn open_track_again(&mut self, id: u32) {
        self.track_files.take();
        if let Some(why) = self.track_again_refusal(id) {
            self.say(Tone::Warning, format!("Track Again: {why}"));
            return;
        }
        let Some(dir) = self
            .track_files
            .borrow()
            .as_ref()
            .and_then(|f| f.dir.clone().ok())
        else {
            return;
        };
        if self.tool.is_some() {
            self.close_tool();
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id) else {
            return;
        };
        let Some(card) = card_for(p, dir, Arc::new(RecordedBackend(self.ai_engine.clone()))) else {
            self.say(
                Tone::Warning,
                "Track Again: the pass's record is unavailable",
            );
            return;
        };
        // One card at a time: opening Track Again closes a Check Pass card that waits for
        // nothing (a waiting check result refuses above, through `edit_blocked`).
        self.check_pass = None;
        self.track_again = Some(card);
        self.selection = Some(Node::Pass(id));
        self.say(Tone::Normal, "Choose what to change, then Track Again");
    }

    /// Closes the card; a waiting result is dropped, a running job asked to stop.
    pub fn close_track_again(&mut self) {
        if self.track_again.as_ref().is_some_and(|c| c.run.is_some()) {
            self.cancel_track_again();
        } else if self.track_again_waits() {
            self.reject_tracked();
        } else {
            self.track_again = None;
        }
    }

    /// The range of the open card's pass where Near and Far change nothing (the laser lines).
    pub fn track_again_fixed_range(&self) -> Option<(f32, f32)> {
        let card = self.track_again.as_ref()?;
        let p = self.passes.iter().find(|p| p.id == card.pass)?;
        let log = p.meta.capture.as_ref().and_then(|c| c.lock().ok());
        let pass_config = log.map_or_else(|| p.meta.scan_config.clone(), |l| again::scan_config_of(&l.record, &p.meta));
        let config = card.options.config(&pass_config);
        super::scan_window::fixed_range_of(config.light, config.tracking, config.turntable_mode)
    }

    /// The card goes when its pass is gone.
    pub fn sync_track_again(&mut self) {
        let gone = self
            .track_again
            .as_ref()
            .is_some_and(|c| c.run.is_none() && !self.passes.iter().any(|p| p.id == c.pass));
        if gone {
            self.track_again = None;
        }
    }

    /// The running job of the card or of a recovery.
    pub fn track_again_run(&self) -> Option<Arc<Progress>> {
        self.recovering
            .as_ref()
            .map(|r| r.run.clone())
            .or_else(|| self.track_again.as_ref().and_then(|c| c.run.clone()))
    }

    /// A card whose job runs, without a job.
    #[cfg(test)]
    pub fn fake_track_again_run(&mut self) {
        let run = Some(Arc::new(Progress::default()));
        let options = Options::recorded(&ScanConfig::default());
        self.track_again = Some(TrackAgainCard {
            pass: 1,
            options,
            recorded: options,
            window: (150.0, 450.0),
            recorded_window: (150.0, 450.0),
            tracking: vec![options.tracking],
            object_blocked: vec![None],
            no_colour: None,
            pictures_help: false,
            recordings: Recordings::default(),
            live: Counts::default(),
            received: 0,
            notes: Vec::new(),
            object: ObjectChoice::new(Err(String::new()), None, None, Arc::new(RecordedBackend(self.ai_engine.clone()))),
            dir: PathBuf::new(),
            run,
            proposal: None,
        });
    }

    pub fn run_track_again(&mut self) {
        let Some(card) = self
            .track_again
            .as_ref()
            .filter(|c| c.run.is_none() && c.proposal.is_none())
        else {
            return;
        };
        let id = card.pass;
        self.track_files.take();
        if let Some(why) = self.track_again_refusal(id) {
            self.say(Tone::Warning, format!("Track Again: {why}"));
            return;
        }
        if let Some(why) = self.object_missing() {
            self.say(Tone::Warning, format!("Track Again: {why}"));
            return;
        }
        let Some(card) = &mut self.track_again else {
            return;
        };
        // A save since the card was opened moved the recording.
        if let Some(Ok(dir)) = self.track_files.borrow().as_ref().map(|f| f.dir.clone()) {
            card.dir = dir;
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id) else {
            return;
        };
        let mut options = card.options;
        let changed = card.window != card.recorded_window;
        options.window = changed.then_some(card.window);
        options.object = card.object.pick().filter(|_| card.object.on);
        options.leave_out_still = self.settings.leave_out_still;
        // Only the limit the user moved is overridden, per session; the other keeps each
        // session's recorded value (sessions can be recorded at different limits).
        options.window_moved = (changed && card.window.0 != card.recorded_window.0, changed && card.window.1 != card.recorded_window.1);
        let Some(input) = run_input(p, &card.dir, options) else {
            return;
        };
        let input = RunInput { ai: Some(card.object.ai()), ..input };
        let progress = Arc::new(Progress::default());
        card.run = Some(progress.clone());
        // (The object stays with its own choice.)
        card.options = Options { object: None, ..options };
        let name = p.name.clone();
        self.spawn_job(&format!("Tracking {name} again"), move || {
            JobResult::TrackedAgain(TrackAgainDone {
                pass: id,
                result: run_caught(input, &progress),
            })
        });
    }

    /// Why only the object cannot be tracked yet, when that is what the card asks for.
    pub fn object_missing(&self) -> Option<String> {
        let object = &self.track_again.as_ref()?.object;
        if object.on && !self.ai_status.ready {
            return Some("The AI models are not installed".into());
        }
        object.missing()
    }

    /// The waiting result has no place in the project's frame, and its old pass is none to hold on
    /// to: the object was turned by hand, and the old result followed what stood still.
    fn loses_place(&self) -> bool {
        let result = self.track_again.as_ref().and_then(|c| c.proposal.as_ref()).map(|p| &p.result);
        result.is_some_and(|r| r.options.object.is_some() && r.link.transform().is_none())
    }

    /// Asks the running job to stop. Building the surface at the end cannot be interrupted: its
    /// result is then dropped.
    pub fn cancel_track_again(&mut self) {
        let Some(run) = self.track_again_run() else {
            return;
        };
        run.cancel.store(true, Ordering::Relaxed);
        self.say(Tone::Normal, "Cancelling…");
    }

    pub(super) fn tracked_again(&mut self, done: TrackAgainDone) {
        if self.recovering.is_some() {
            self.recovered_pass(done);
            return;
        }
        let Some(card) = self.track_again.as_mut().filter(|c| c.pass == done.pass) else {
            return;
        };
        let cancelled = card.run.take().is_some_and(|r| r.cancelled());
        let name = self
            .passes
            .iter()
            .find(|p| p.id == done.pass)
            .map(|p| p.name.clone())
            .unwrap_or_default();
        let result = match done.result {
            _ if cancelled => {
                self.say(Tone::Normal, format!("Cancelled: {name} is as it was"));
                return;
            }
            Ok(r) => r,
            Err(e) => {
                self.say(
                    Tone::Error,
                    format!("{name} could not be tracked again: {e}"),
                );
                return;
            }
        };
        let Some(p) = self.passes.iter().find(|p| p.id == done.pass) else {
            return;
        };
        let place = if result.link.transform().is_some() {
            p.meta.transform
        } else {
            Transform::default()
        };
        let g = self.preview_generation();
        let layer = CloudLayer::from_capture(result.points.clone(), &result.pictures, place, g);
        let view = if result.points.is_empty() {
            TrackView::Old
        } else {
            TrackView::New
        };
        let (tone, message) = if result.points.is_empty() {
            (
                Tone::Warning,
                format!("{name} tracked again: no points came out. The pass is as it was"),
            )
        } else {
            (
                Tone::Success,
                format!(
                    "{name} tracked again: {} of {} frames used, {} before · compare, then choose",
                    thousands(result.new.used),
                    thousands(result.decoded),
                    thousands(result.old.used)
                ),
            )
        };
        if let Some(card) = &mut self.track_again {
            card.proposal = Some(Box::new(TrackProposal {
                result: *result,
                layer,
                view,
                both: None,
            }));
        }
        self.say(tone, message);
    }

    /// Which result the view shows.
    pub fn set_track_view(&mut self, view: TrackView) {
        let Some(card) = &self.track_again else {
            return;
        };
        let Some(prop) = &card.proposal else { return };
        // Side by side means nothing when the new one has no place beside the old.
        let view = if view == TrackView::Both && prop.result.link.transform().is_none() {
            TrackView::New
        } else {
            view
        };
        let both = (view == TrackView::Both && prop.both.is_none()).then(|| {
            let old = self
                .passes
                .iter()
                .find(|p| p.id == card.pass)
                .map(|p| Arc::new(crate::model::tinted_points(&p.layer.cloud, OLD_COLOUR)))
                .unwrap_or_default();
            (
                old,
                Arc::new(crate::model::tinted_points(&prop.layer.cloud, NEW_COLOUR)),
            )
        });
        let both = both.map(|(old, new)| {
            [
                (self.preview_generation(), old),
                (self.preview_generation(), new),
            ]
        });
        if let Some(prop) = self.track_again.as_mut().and_then(|c| c.proposal.as_mut()) {
            prop.view = view;
            if both.is_some() {
                prop.both = both;
            }
        }
    }

    /// The layers the view draws instead of the pass the result belongs to.
    pub fn track_again_layers(&self) -> Option<(u32, Vec<(u64, Arc<Vec<GpuPoint>>)>)> {
        let card = self.track_again.as_ref()?;
        let prop = card.proposal.as_ref()?;
        let old = self.passes.iter().find(|p| p.id == card.pass)?;
        // The colour_upload bit in the generation (the pass loop's convention in ui_viewport):
        // the renderer re-uploads only when the generation changes, and a layer whose colour
        // arrives in the background keeps its generation.
        let layer = |l: &CloudLayer| (l.generation | ((l.colour_upload as u64) << 58), Arc::clone(&l.gpu));
        Some((
            card.pass,
            match (prop.view, &prop.both) {
                (TrackView::Both, Some(both)) => both.to_vec(),
                (TrackView::Old, _) => vec![layer(&old.layer)],
                _ => vec![layer(&prop.layer)],
            },
        ))
    }

    /// Why the waiting result cannot replace the pass.
    pub fn replace_blocked(&self) -> Option<String> {
        let r = &self.track_again.as_ref()?.proposal.as_ref()?.result;
        if r.points.is_empty() {
            return Some("The new result has no points".into());
        }
        let id = self.track_again.as_ref()?.pass;
        let is_reference = self.passes.iter().any(|p| p.id == id && matches!(p.meta.alignment, AlignState::Reference));
        if self.loses_place() && is_reference && self.passes.iter().any(|p| p.id != id && p.meta.alignment.is_placed()) {
            return Some("Only Keep Both: other passes are aligned to the old result".into());
        }
        (!r.keep_only.is_empty()).then(|| format!("Only Keep Both: {}", r.keep_only.join("; ")))
    }

    pub fn keep_both_blocked(&self) -> Option<&'static str> {
        let r = &self.track_again.as_ref()?.proposal.as_ref()?.result;
        r.points
            .is_empty()
            .then_some("The new result has no points")
    }

    /// Drops the waiting result: nothing changes.
    pub fn reject_tracked(&mut self) {
        let Some(card) = self.track_again.take() else {
            return;
        };
        self.say(
            Tone::Normal,
            format!("Rejected: {} is as it was", self.pass_name(card.pass)),
        );
    }

    /// The new result takes the pass's place, as one undo step.
    pub fn replace_with_tracked(&mut self) {
        if let Some(why) = self.replace_blocked() {
            self.say(Tone::Warning, why);
            return;
        }
        // The pass may have changed since the run: a part that could not be read (an Undo to such
        // a state brings it back) would be missing in the result, or be put back over it by a
        // save — the new settings carry the unread entries over (`RunResult::meta`).
        if let Some(id) = self.track_again.as_ref().map(|c| c.pass) {
            if let Some(why) = self.passes.iter().find(|p| p.id == id).and_then(|p| p.track_again_unread()) {
                self.track_again = None;
                self.say(Tone::Warning, format!("Track Again: {why}"));
                return;
            }
        }
        let loses_place = self.loses_place();
        let Some((id, prop)) = self.take_proposal() else {
            return;
        };
        // A preview computed from the old points would be applied to the new ones: drop it.
        self.clear_previews();
        self.picking = None;
        self.record(self.snapshot("Track Again"));
        let g = self.generation();
        let first = !self.passes.iter().any(|p| (p.id != id || !loses_place) && p.meta.alignment.is_placed());
        let Some(p) = self.passes.iter_mut().find(|p| p.id == id) else {
            return;
        };
        let r = prop.result;
        let (visible, was_cleaned, had_points) = (
            p.layer.visible,
            p.is_cleaned() || p.meta.object_set,
            p.layer.len() > 0,
        );
        let name = p.name.clone();
        let mut meta = r.meta(&p.meta);
        if loses_place {
            (meta.transform, meta.alignment) = (Transform::default(), AlignState::Unaligned);
        }
        let kept_markers = r.markers.is_empty() && !p.markers.is_empty() && had_points && !loses_place;
        meta.tracked_again = Some(TrackedAgain {
            old_quality: meta.alignment.quality().as_ref().map(again::quality_mark),
            ..note(&r, kept_markers)
        });
        if (!had_points || loses_place) && first {
            meta.alignment = AlignState::Reference;
            meta.included = true;
        }
        p.meta = meta;
        p.layer = CloudLayer::from_capture(r.points, &r.pictures, p.meta.transform, g);
        p.layer.visible = visible;
        p.frames = r.processed as u64;
        p.keyframes = KeyframeInfo::list(&r.tracker);
        p.mask = fresh_mask(&r.tracker, &p.meta);
        p.tracker = Arc::new(Mutex::new(r.tracker));
        p.tinted = None;
        p.edit = None;
        p.rgb_keyframes = r.pictures;
        if !kept_markers {
            p.markers = r.markers;
        }
        self.notice_discards.clear(id);
        self.selection = Some(Node::Pass(id));
        self.passes_changed(&[id], &format!("Track Again replaced {name}"));
        let cleaning = if was_cleaned {
            " · clean it again"
        } else {
            ""
        };
        let markers = if kept_markers { OLD_MARKERS } else { "" };
        let place = if loses_place && !first { " · Not aligned: place it on the Align stage" } else { "" };
        self.say(Tone::Success, format!("Replaced {name} with the new result{cleaning}{markers}{place} · Undo brings the old one back while the step is in the history"));
    }

    /// The new result becomes a pass of its own beside the old one.
    pub fn keep_both_tracked(&mut self) {
        if let Some(why) = self.keep_both_blocked() {
            self.say(Tone::Warning, why);
            return;
        }
        // The pass may have changed since the run: a part that could not be read (an Undo to such
        // a state brings it back) would be missing in the result, or be put back over it by a
        // save — the new settings carry the unread entries over (`RunResult::meta`).
        if let Some(id) = self.track_again.as_ref().map(|c| c.pass) {
            if let Some(why) = self.passes.iter().find(|p| p.id == id).and_then(|p| p.track_again_unread()) {
                self.track_again = None;
                self.say(Tone::Warning, format!("Track Again: {why}"));
                return;
            }
        }
        let Some((id, prop)) = self.take_proposal() else {
            return;
        };
        self.record(self.snapshot("Track Again (keep both)"));
        let g = self.generation();
        let Some(old) = self.passes.iter().find(|p| p.id == id) else {
            return;
        };
        let r = prop.result;
        let linked = r.link.transform().is_some();
        let kept_markers = linked && r.markers.is_empty() && !old.markers.is_empty();
        let mut meta = r.meta(&old.meta);
        meta.tracked_again = Some(note(&r, kept_markers));
        meta.raw_recording = None;
        meta.capture = old
            .meta
            .capture
            .as_ref()
            .and_then(|c| {
                c.lock()
                    .ok()
                    .map(|l| l.without_raw(&format!("{}{OF_THIS_PROJECT}", old.name), id))
            })
            .map(|l| Arc::new(Mutex::new(l)));
        meta.included = false;
        (meta.transform, meta.alignment) = match old.meta.alignment {
            _ if !linked => (Transform::default(), AlignState::Unaligned),
            AlignState::Reference => (
                old.meta.transform,
                AlignState::aligned(project::AlignMethod::SamePosition, None),
            ),
            other => (old.meta.transform, other),
        };
        if let Some(again) = &mut meta.tracked_again {
            again.old_quality = meta.alignment.quality().as_ref().map(again::quality_mark);
        }
        let markers = if kept_markers {
            old.markers.clone()
        } else {
            r.markers
        };
        let name = crate::imports::unique_name(
            &format!("{} (tracked again)", old.name),
            &self
                .passes
                .iter()
                .map(|p| p.name.clone())
                .collect::<Vec<_>>(),
        );
        let new_id = self.free_pass_id();
        let Some(i) = self.passes.iter().position(|p| p.id == id) else {
            return;
        };
        let mask = fresh_mask(&r.tracker, &meta);
        self.passes.insert(
            i + 1,
            ScanPass {
                id: new_id,
                name: name.clone(),
                layer: CloudLayer::from_capture(r.points, &r.pictures, meta.transform, g),
                frames: r.processed as u64,
                keyframes: KeyframeInfo::list(&r.tracker),
                tracker: Arc::new(Mutex::new(r.tracker)),
                meta,
                tinted: None,
                mask,
                surface: None,
                edit: None,
                rgb_keyframes: r.pictures,
                markers,
            },
        );
        self.selection = Some(Node::Pass(new_id));
        let place = if !linked {
            " · Not aligned: place it on the Align stage"
        } else if kept_markers {
            OLD_MARKERS
        } else {
            ""
        };
        self.say(
            Tone::Success,
            format!("Kept both: {name} is left out of Merge until you include it{place}"),
        );
    }

    fn take_proposal(&mut self) -> Option<(u32, TrackProposal)> {
        if self.busy.is_some() || self.capture != Capture::Idle || !self.track_again_waits() {
            return None;
        }
        let card = self.track_again.take()?;
        card.proposal.map(|p| (card.pass, *p))
    }

    /// The next pass id whose folder holds nothing yet.
    pub(crate) fn free_pass_id(&mut self) -> u32 {
        while self.pass_folder_taken(self.next_pass_id)
            || self.passes.iter().any(|p| p.id == self.next_pass_id)
        {
            self.next_pass_id += 1;
        }
        self.next_pass_id += 1;
        self.next_pass_id - 1
    }
}

/// Said when a run without marker tracking leaves the pass its markers.
const OLD_MARKERS: &str = " · its markers are those of the old result";

pub(crate) const OLD_COLOUR: [u8; 3] = [226, 140, 60];
pub(crate) const NEW_COLOUR: [u8; 3] = [70, 150, 225];

pub(crate) fn fresh_mask(tracker: &scancraft_slam::Tracker, meta: &PassMeta) -> crate::isolation::MaskCache {
    let pitch = meta.scan_config.accuracy.point_pitch_mm();
    let key = (!tracker.keyframes().is_empty())
        .then(|| isolation::tracker_identity(tracker, None, pitch));
    isolation::cache_with_keys(None, None, false, key, None, pitch)
}

pub(crate) fn note(r: &TrackResult, kept_markers: bool) -> TrackedAgain {
    let report = r.link.report();
    let build = crate::capture::app_build();
    // The new run's stored frames by (session, device time), for translating the live log this
    // pass keeps: its rows name the live frames, whose ids are not the new run's.
    let ids: std::collections::HashSet<u64> = r.tracker.keyframes().iter().map(|k| k.id).collect();
    let row_frames: Vec<(u32, u64, u64)> = r
        .rows
        .iter()
        .filter_map(|row| row.keyframe.map(|kf| (row.segment, row.device_ms, kf)))
        .filter(|&(_, _, kf)| ids.contains(&kf))
        .collect();
    let covered_until_ms = r.rows.iter().map(|row| row.device_ms).max().unwrap_or(0);
    TrackedAgain {
        date: scancraft_io::fsutil::format_utc(
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_secs()),
        ),
        app: format!(
            "{} ({})",
            build.version,
            build.git_commit.chars().take(7).collect::<String>()
        ),
        tracking: r.options.tracking_label(),
        detail: r.options.accuracy.label().into(),
        window: r.options.window,
        sessions: r.sessions,
        frames_before: r.old.used as u64,
        frames: r.new.used as u64,
        points_before: r.old.points as u64,
        points: r.new.points as u64,
        lost: r.new.lost as u64,
        link_share: report.share(),
        median_mm: report.median_mm,
        p95_mm: report.p95_mm,
        unlinked: r.link.transform().is_none(),
        uncovered: r.coverage.map(|c| c.share()),
        kept_markers,
        old_quality: None,
        object: r.options.object,
        found: r.object_found.map_or(0, |(n, _)| n as u64),
        pictures: r.object_found.map_or(0, |(_, n)| n as u64),
        row_frames,
        covered_until_ms,
        still_background_frames: r.still_background_frames as u64,
        still_background_discarded: r.still_background_discarded as u64,
        still_background_distance_mm: r.still_background_distance_mm,
    }
}

/// What a run on `p` starts from: its log as it is now (a copy), never changed.
pub(super) fn run_input(p: &ScanPass, root: &Path, options: Options) -> Option<RunInput> {
    let log = p.meta.capture.as_ref()?.lock().ok()?.clone();
    // A pass Check Pass moved holds its frames at new poses: the frame link's old side must be
    // where the pass is now, not where the live log recorded them — and only the frames the pass
    // holds, not the ones the check set aside, whose place is known to be wrong. Unchecked passes
    // keep the log's poses exactly as recorded.
    let current_poses = if p.meta.pass_checked.is_some() {
        p.tracker
            .lock()
            .ok()
            .map(|t| {
                t.keyframes()
                    .iter()
                    .filter(|k| !k.discarded)
                    .map(|k| (k.id, k.pose))
                    .collect()
            })
            .unwrap_or_default()
    } else {
        HashMap::new()
    };
    Some(RunInput {
        id: p.id,
        log,
        pass_dir: root.join(scancraft_io::project::pass_dir(p.id)),
        meta: p.meta.clone(),
        options,
        old: p.source(),
        unlinked: p.meta.tracked_again.as_ref().is_some_and(|t| t.unlinked),
        ai: None,
        current_poses,
        #[cfg(test)]
        hide_platter: false,
    })
}

/// [`again::run`], where a panic on a damaged recording is a failed job, not an app that waits
/// for ever.
pub(super) fn run_caught(input: RunInput, progress: &Progress) -> Result<Box<TrackResult>, String> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| again::run(input, progress)))
        .unwrap_or_else(|_| {
            Err("the recording could not be worked through (see the app log)".into())
        })
        .map(Box::new)
}

fn card_for(p: &ScanPass, dir: PathBuf, ai: Arc<dyn crate::live_ai::LiveBackend>) -> Option<TrackAgainCard> {
    let log = p.meta.capture.as_ref()?.lock().ok()?;
    let record = &log.record;
    let recordings =
        again::check_recordings(record, &dir.join(scancraft_io::project::pass_dir(p.id)));
    let configs = again::session_configs(record);
    let (tracking, no_colour) = again::offered_tracking(
        &configs,
        recordings.colour,
        again::has_colour_calibration(&log.calibration),
    );
    let mut recorded = Options::recorded(configs.first().unwrap_or(&p.meta.scan_config));
    // Continued after it was tracked again in another mode: the mode the pass has now.
    if !tracking.contains(&recorded.tracking) {
        recorded.tracking = Some(p.meta.scan_config.tracking)
            .filter(|t| tracking.contains(t))
            .or(tracking.first().copied())
            .unwrap_or(recorded.tracking);
    }
    let placed_by_pictures = configs.iter().any(scancraft_pipeline::is_colour_geometry_pass);
    let pictures_help = recordings.colour
        && configs.iter().any(|c| scancraft_pipeline::feature_with_pictures(&Options { tracking: TrackingMode::Feature, ..Options::recorded(c) }.config(c)));
    let window = again::recorded_window(record);
    let live = Counts::of(record, &log.rows, p.layer.len());
    let mut notes = Vec::new();
    // TA-7: a pass already tracked again has different settings now; the card starts from the
    // recording's, and says so.
    if let Some(ta) = p.meta.tracked_again.as_ref().filter(|t| t.sessions > 0) {
        let recorded_detail = configs
            .first()
            .map(|c| c.accuracy.label())
            .unwrap_or("Standard (0.5 mm)");
        if ta.detail != recorded_detail || ta.tracking != recorded.tracking.label() {
            notes.push(format!(
                "The pass now has {} · {} from the last Track Again; this run starts from the recording's settings ({} · {}).",
                ta.tracking,
                ta.detail,
                recorded.tracking.label(),
                recorded_detail
            ));
        }
    }
    if again::windows_differ(record) {
        let w = again::session_windows(record);
        let first = w[0];
        let rest: Vec<String> = w[1..]
            .iter()
            .map(|&(n, f)| format!("{n:.0} to {f:.0} mm"))
            .collect();
        notes.push(format!(
            "The sessions were recorded at different depth limits (session 1: {:.0} to {:.0} mm{}). Near and Far below are session 1's; a limit you move applies to every session, the other keeps each session's own.",
            first.0,
            first.1,
            if rest.is_empty() {
                String::new()
            } else {
                format!(", the others: {}", rest.join(", "))
            }
        ));
    }
    if p.is_cleaned() || p.meta.object_set {
        notes
            .push("The cleaning is not carried over: the new result starts uncleaned.".to_string());
    }
    let discarded = p.keyframes.iter().filter(|k| k.discarded).count();
    if discarded > 0 {
        // The still-background notice marks the keyframes it took out as discarded too (the live
        // toast says so), and this pass's record names whether it ran: do not tell the user they
        // discarded frames the notice took out.
        let notice_ran = record
            .captures
            .iter()
            .any(|s| crate::replay::session_still_background(Some(s)));
        if notice_ran {
            notes.push(format!(
                "{discarded} frame{} marked discarded come{} back — discarded by you or taken out by the still-background notice, which this pass ran with. The new run runs the notice too and may take them out again.",
                if discarded == 1 { "" } else { "s" },
                if discarded == 1 { "s" } else { "" }
            ));
        } else {
            notes.push(format!(
                "{discarded} frame{} you discarded come{} back.",
                if discarded == 1 { "" } else { "s" },
                if discarded == 1 { "s" } else { "" }
            ));
        }
    }
    if !p.rgb_keyframes.is_empty() && !recordings.colour {
        notes.push(if placed_by_pictures {
            "There is no colour recording: the new result has no colour pictures and follows the turntable by the shape alone.".into()
        } else {
            "There is no colour recording: the new result has no colour pictures.".into()
        });
    }
    if recordings.dropped > 0 {
        notes.push(format!(
            "{} records were never written (the disk was too slow).",
            thousands(recordings.dropped as usize)
        ));
    }
    if live.thrown_away > 0 {
        notes.push(format!(
            "{} frames before Auto found the turntable are counted apart.",
            thousands(live.thrown_away)
        ));
    }
    let calibration = again::has_colour_calibration(&log.calibration);
    let blocked = |m| again::object_blocked(record, recordings.colour, calibration, m);
    let pictures = Pictures::of(&log, &dir.join(scancraft_io::project::pass_dir(p.id)));
    let mut object = ObjectChoice::new(pictures, blocked(recorded.tracking), p.meta.tracked_again.as_ref().and_then(|t| t.object), ai);
    object.set_on(p.meta.tracked_again.as_ref().is_some_and(|t| t.object.is_some()));
    notes.push(
        "Replace drops the merged model and the mesh made from this pass; Undo brings them back."
            .into(),
    );
    Some(TrackAgainCard {
        pass: p.id,
        options: recorded,
        recorded,
        window,
        recorded_window: window,
        object_blocked: tracking.iter().map(|m| blocked(*m)).collect(),
        tracking,
        no_colour,
        pictures_help,
        received: record.total_frames().received,
        recordings,
        live,
        notes,
        object,
        dir,
        run: None,
        proposal: None,
    })
}

// ---------------------------------------------------------------------- recordings a crash left

/// Recordings a crash left being made into passes, one after another.
pub struct Recovery {
    pub run: Arc<Progress>,
    /// The folder being worked on, and where it came from.
    from: Source,
    /// Passes of that folder still to do.
    queue: std::collections::VecDeque<u32>,
    pub current: u32,
    pub total: usize,
    /// Further folders of never-saved projects.
    folders: std::collections::VecDeque<PathBuf>,
    /// Passes of this folder recovered so far.
    recovered: Vec<u32>,
    tally: RecoveryTally,
}

/// What a recovery has come to, over all its folders.
#[derive(Default)]
struct RecoveryTally {
    recovered: usize,
    /// Folders with a recovered pass (each a tab of its own).
    tabs: usize,
    failed: Vec<String>,
    notes: Vec<String>,
}

#[derive(Clone)]
enum Source {
    /// Pass folders in the open project's own folder.
    Project(PathBuf),
    /// A staging folder of a process that is gone, renamed to this process's id while it is read,
    /// so another ScanCraft does not offer (or delete) it.
    Left { old: PathBuf, now: PathBuf },
}

impl Source {
    fn root(&self) -> &Path {
        match self {
            Source::Project(dir) | Source::Left { now: dir, .. } => dir,
        }
    }
}

/// The pass folders of `dir` that hold a recording.
fn recorded_passes(dir: &Path) -> Vec<u32> {
    let mut ids: Vec<u32> = super::raw_files_in(dir)
        .iter()
        .filter(|(_, bytes)| *bytes > 0)
        .filter_map(|(f, _)| {
            f.parent()?
                .file_name()?
                .to_str()?
                .strip_prefix("pass-")?
                .parse()
                .ok()
        })
        .collect();
    ids.sort_unstable();
    ids.dedup();
    ids
}

/// A staging folder name of this process that is not taken.
fn own_folder(captures: &Path) -> PathBuf {
    let ms = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_millis());
    (0..)
        .map(|n| captures.join(format!("{}-{}", std::process::id(), ms + n)))
        .find(|p| !p.exists())
        .unwrap_or_default()
}

impl ScanCraftApp {
    /// Recover of the opened project: its pass folders that the project file does not name.
    pub fn recover_unsaved_passes(&mut self) {
        if let Some(why) = self.edit_blocked().or(self.proposal_blocks()) {
            self.say(Tone::Warning, format!("Recover: {why}"));
            return;
        }
        let ids = self.unsaved_pass_folders();
        let Some(dir) = self.project.store.data_dir().filter(|_| !ids.is_empty()) else {
            return;
        };
        self.start_recovery(
            Source::Project(dir),
            ids,
            Default::default(),
            Default::default(),
        );
    }

    /// Recover of the question at start: every folder a crash left becomes an unsaved project in a
    /// tab of its own.
    pub fn recover_orphan_captures(&mut self) {
        // The question stays until the app is free.
        if let Some(why) = self.tabs_held() {
            self.say(Tone::Warning, format!("Recover: {why}"));
            return;
        }
        let folders: std::collections::VecDeque<PathBuf> =
            std::mem::take(&mut self.orphan_captures)
                .into_iter()
                .map(|(d, _)| d)
                .collect();
        self.next_left_folder(folders, RecoveryTally::default());
    }

    fn next_left_folder(
        &mut self,
        mut folders: std::collections::VecDeque<PathBuf>,
        mut tally: RecoveryTally,
    ) {
        while let Some(old) = folders.pop_front() {
            let ids = recorded_passes(&old);
            let Some(captures) = old.parent().filter(|_| !ids.is_empty()) else {
                continue;
            };
            let now = own_folder(captures);
            if let Err(e) = std::fs::rename(&old, &now) {
                tally.failed.push(format!(
                    "{} is in use and stays where it is ({e})",
                    old.display()
                ));
                continue;
            }
            if !self.add_empty_tab() {
                let _ = std::fs::rename(&now, &old);
                tally.failed.push(format!(
                    "{} waits: {}",
                    old.display(),
                    self.tabs_held().unwrap_or("no new tab")
                ));
                continue;
            }
            self.project.name = "Recovered scan".into();
            self.init_save_fields();
            self.start_recovery(Source::Left { old, now }, ids, folders, tally);
            return;
        }
        if tally.recovered > 0 || !tally.failed.is_empty() {
            self.say_recovered(&tally, false);
        }
    }

    fn start_recovery(
        &mut self,
        from: Source,
        ids: Vec<u32>,
        folders: std::collections::VecDeque<PathBuf>,
        tally: RecoveryTally,
    ) {
        self.track_again = None;
        self.recovering = Some(Recovery {
            run: Default::default(),
            from,
            total: ids.len(),
            queue: ids.into(),
            current: 0,
            folders,
            recovered: Vec::new(),
            tally,
        });
        self.next_recovery();
    }

    fn next_recovery(&mut self) {
        loop {
            let Some(r) = &mut self.recovering else {
                return;
            };
            let Some(id) = r.queue.pop_front() else {
                self.end_recovery(false);
                return;
            };
            r.current = id;
            let root = r.from.root().to_path_buf();
            match left_pass(&root, id) {
                Err(why) => r.tally.failed.push(format!("pass-{id}: {why}")),
                Ok(input) => {
                    if input.meta.scan_config.tracking == TrackingMode::GlobalMarker
                        && input.meta.marker_map.is_none()
                    {
                        r.tally.notes.push(format!("Pass {id} lost its stored marker map: it was tracked on the markers it saw itself"));
                    }
                    let progress = Arc::new(Progress::default());
                    r.run = progress.clone();
                    self.spawn_job(&format!("Recovering pass {id}"), move || {
                        JobResult::TrackedAgain(TrackAgainDone {
                            pass: id,
                            result: run_caught(input, &progress),
                        })
                    });
                    return;
                }
            }
        }
    }

    fn recovered_pass(&mut self, done: TrackAgainDone) {
        let Some(r) = &mut self.recovering else {
            return;
        };
        if r.run.cancelled() {
            self.end_recovery(true);
            return;
        }
        let id = done.pass;
        let result = match done.result {
            Ok(result) if result.points.is_empty() => {
                r.tally
                    .failed
                    .push(format!("pass-{id}: no points came out of its recording"));
                self.next_recovery();
                return;
            }
            Ok(result) => *result,
            Err(e) => {
                r.tally.failed.push(format!("pass-{id}: {e}"));
                self.next_recovery();
                return;
            }
        };
        if !result.keep_only.is_empty() {
            r.tally
                .notes
                .push(format!("Pass {id}: {}", result.keep_only.join("; ")));
        }
        let root = r.from.root().to_path_buf();
        let Ok(input) = left_pass(&root, id) else {
            r.tally
                .failed
                .push(format!("pass-{id}: its record is gone"));
            self.next_recovery();
            return;
        };
        // One undo step for a saved project's passes. Not for a folder a crash left: closing the tab
        // after an Undo would delete a recording that is nowhere else.
        let undoable = matches!(r.from, Source::Project(_));
        let first = r.recovered.is_empty() && undoable;
        r.recovered.push(id);
        if first {
            self.record(self.snapshot("Recover"));
        }
        if undoable {
            self.history.note_recovered(id);
        }
        let g = self.generation();
        let mut meta = result.meta(&input.meta);
        meta.tracked_again = Some(note(&result, false));
        if !self.passes.iter().any(|p| p.meta.alignment.is_placed()) {
            meta.alignment = AlignState::Reference;
        }
        let name = crate::imports::unique_name(
            &format!("Pass {id}"),
            &self
                .passes
                .iter()
                .map(|p| p.name.clone())
                .collect::<Vec<_>>(),
        );
        let mask = fresh_mask(&result.tracker, &meta);
        self.passes.push(ScanPass {
            id,
            name,
            layer: CloudLayer::from_capture(result.points, &result.pictures, meta.transform, g),
            frames: result.processed as u64,
            keyframes: KeyframeInfo::list(&result.tracker),
            tracker: Arc::new(Mutex::new(result.tracker)),
            meta,
            tinted: None,
            mask,
            surface: None,
            edit: None,
            rgb_keyframes: result.pictures,
            markers: result.markers,
        });
        self.next_pass_id = self.next_pass_id.max(id + 1);
        self.selection = Some(Node::Pass(id));
        self.fit_view();
        self.next_recovery();
    }

    /// The folder is done (or the user cancelled): what became a pass belongs to the tab, everything
    /// else goes back where it was. No recording is deleted here.
    fn end_recovery(&mut self, cancelled: bool) {
        let Some(mut r) = self.recovering.take() else {
            return;
        };
        if let Source::Left { old, now } = &r.from {
            if !r.recovered.is_empty() {
                let own = own_folder(now.parent().unwrap_or(now));
                let _ = std::fs::create_dir_all(&own);
                for id in &r.recovered {
                    let name = scancraft_io::project::pass_dir(*id);
                    if let Err(e) = std::fs::rename(now.join(&name), own.join(&name)) {
                        r.tally.failed.push(format!(
                            "the recording of pass {id} could not be moved to the new project ({e})"
                        ));
                    }
                }
                self.project.staging = Some(own);
            }
            // Empty now, or it holds what was not recovered: offered again at the next start.
            if std::fs::remove_dir(now).is_err() {
                if let Err(e) = std::fs::rename(now, old) {
                    log::warn!(
                        "{} could not be renamed back to {}: {e}",
                        now.display(),
                        old.display()
                    );
                }
            }
            if r.recovered.is_empty() {
                self.close_active_tab();
            }
        }
        if self.stage == Stage::Connect && !r.recovered.is_empty() {
            self.stage = Stage::Align;
        }
        r.tally.recovered += r.recovered.len();
        r.tally.tabs += !r.recovered.is_empty() as usize;
        if !cancelled && !r.folders.is_empty() {
            self.next_left_folder(r.folders, r.tally);
            return;
        }
        self.say_recovered(&r.tally, cancelled);
    }

    /// What became of all the folders, not only of the last one.
    fn say_recovered(&mut self, tally: &RecoveryTally, cancelled: bool) {
        let n = tally.recovered;
        let mut message = match (n, cancelled) {
            (0, true) => "Cancelled: the recordings stay where they are".to_string(),
            (_, true) => {
                format!("Cancelled: {n} recovered, the other recordings stay where they are")
            }
            (0, _) => "No recording could be recovered; they stay where they are".to_string(),
            _ => format!(
                "Recovered {n} pass{}{} · not saved yet: Save keeps {}",
                if n == 1 { "" } else { "es" },
                if tally.tabs > 1 {
                    format!(" in {} tabs", tally.tabs)
                } else {
                    String::new()
                },
                if n == 1 { "it" } else { "them" }
            ),
        };
        let more = !tally.failed.is_empty() || !tally.notes.is_empty();
        for line in tally.notes.iter().chain(&tally.failed) {
            message.push_str(" · ");
            message.push_str(line);
        }
        self.say(
            if n == 0 || more {
                Tone::Warning
            } else {
                Tone::Success
            },
            message,
        );
    }
}

/// What a run on a pass folder without a pass starts from.
fn left_pass(root: &Path, id: u32) -> Result<RunInput, String> {
    let log =
        crate::capture::read(root, id).ok_or("it has no readable capture record (capture.json)")?;
    let configs = again::session_configs(&log.record);
    let first = configs
        .first()
        .ok_or("its record names no scan settings")?
        .clone();
    // The motion the capture ended with (Auto resolves while capturing).
    let config = scancraft_driver::ScanConfig {
        turntable_mode: configs
            .last()
            .map_or(first.turntable_mode, |c| c.turntable_mode),
        ..first.clone()
    };
    let device = serde_json::from_value(log.record.device.clone()).ok();
    let pass_dir = root.join(scancraft_io::project::pass_dir(id));
    let mut meta = PassMeta::new(config, device, PassStart::Moved);
    meta.marker_map =
        scancraft_markers::StoredMarkerMap::load(&root.join(project::marker_map_path(id)))
            .ok()
            .map(Arc::new);
    meta.raw_recording = log
        .record
        .raw_main
        .as_ref()
        .filter(|r| scancraft_io::fsutil::is_safe_relative(r))
        .map(|r| format!("{}/{r}", scancraft_io::project::pass_dir(id)));
    meta.capture = Some(Arc::new(Mutex::new(log.clone())));
    // The user's setting when the recording was captured: a recovery keeps it (track-again-3).
    // The settings of a session from before the rule do not name it: the rule is on then.
    let settings = log
        .record
        .captures
        .first()
        .map(|c| &c.settings)
        .filter(|s| !s.is_null())
        .unwrap_or(&log.record.settings);
    let leave_out_still = settings.get("leave_out_still").and_then(serde_json::Value::as_bool).unwrap_or(true);
    let options = Options { leave_out_still, ..Options::recorded(&first) };
    Ok(RunInput {
        id,
        log,
        pass_dir,
        meta,
        options,
        old: PassSource::Fixed(Arc::new(PointCloud::new())),
        unlinked: false,
        ai: None,
        current_poses: HashMap::new(),
        #[cfg(test)]
        hide_platter: false,
    })
}

#[test]
fn the_object_choice_follows_the_chosen_tracking() {
    let mut app = crate::app::tests::app();
    app.fake_track_again_run();
    let card = app.track_again.as_mut().unwrap();
    (card.tracking, card.object_blocked) = (vec![TrackingMode::Marker, TrackingMode::Feature], vec![Some("no"), None]);
    card.set_tracking(TrackingMode::Marker);
    card.object.set_on(true);
    assert!(!card.object.on && card.object.blocked == Some("no"));
    assert!(card.set_option("tracking", "Feature"));
    card.object.set_on(true);
    assert!(card.object.on);
    card.set_tracking(TrackingMode::Marker);
    assert!(!card.object.on);
}
