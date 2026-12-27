//! AI Object in Clean: which pass it works on and why it cannot, the clicks, the run through the
//! pass's colour pictures, and Keep Object. The pictures and the votes are in `ai_segment.rs`, the
//! card in `ui_ai.rs`.
//!
//! One box or click is enough: that picture is looked at, then all pictures are checked and the
//! points marked. A click in the middle starts again with all clicks. Only Keep Object changes the
//! pass.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::ai_segment::{self, AiPicking, AiState, FoundObject, ImagePick, PictureFinder, RunEnd, Step};
use crate::app::{Capture, ScanCraftApp, ToastAction, Tone};
use crate::model::{thousands, JobResult, Node, Stage, Tool};

/// The feature's name on Scan and on Clean, and its icon.
pub const NAME: &str = "AI Object";
pub const ICON: &str = "ai_object";

/// Less than one point in this many kept after clicks alone: probably only a part of the object.
const PART_ONLY_SHARE: usize = 50;

pub(crate) const BUSY: &str = "Another operation is running";

/// What AI Object keeps between frames besides the open tool ([`AiPicking`]).
pub struct AiObjectState {
    /// Looks at the pictures: the loaded models (a stand-in in tests).
    pub finder: Arc<dyn PictureFinder>,
    /// The running job's stop flag, also after its tool was closed.
    job: Option<Arc<AtomicBool>>,
    /// What the user asked for during a run, done once the run has ended.
    after: Option<AfterRun>,
    /// "Only the Object" on Scan.
    pub scan: crate::app::only_object::OnlyObject,
}

/// Asked for while the pictures are being checked: it stops the run and waits for its end.
#[derive(Clone, Copy, Debug, PartialEq)]
enum AfterRun {
    Undo,
    Open(Tool),
}

impl AiObjectState {
    pub fn new(finder: Arc<dyn PictureFinder>) -> Self {
        Self { finder, job: None, after: None, scan: Default::default() }
    }
}

impl ScanCraftApp {
    /// The pass AI Object works on: the shown one, or the selected one of several. `Err` says why
    /// there is none.
    pub fn ai_object_target(&self) -> Result<u32, &'static str> {
        let shown: Vec<u32> = self.passes.iter().filter(|p| p.layer.visible && p.layer.len() > 0).map(|p| p.id).collect();
        let selected = match self.selection {
            Some(Node::Pass(id) | Node::Frame(id, _)) => Some(id),
            _ => None,
        };
        let id = match shown[..] {
            [] if self.merged.as_ref().is_some_and(|m| m.layer.visible) => return Err("AI Object works on a scan pass, not on the merged model: show the pass"),
            [] => return Err("Nothing shown: show the pass to work on"),
            [id] => id,
            _ => selected.filter(|id| shown.contains(id)).ok_or("Several passes are shown: select the one to work on")?,
        };
        if self.passes.iter().any(|p| p.id == id && p.rgb_keyframes.is_empty()) {
            return Err("This pass has no colour pictures (imported, or scanned without colour): use Isolate Object instead");
        }
        Ok(id)
    }

    /// Why AI Object cannot work on what is shown. Missing models are no reason: the tool's card
    /// offers to install them, but only for a pass it can work on.
    pub fn ai_object_blocked(&self) -> Option<&'static str> {
        match &self.ai_picking {
            Some(_) => None,
            None => self.ai_object_target().err(),
        }
    }

    /// Why Keep Object is grey.
    pub fn keep_object_blocked(&self) -> Option<&'static str> {
        if !self.ai_status.ready {
            return Some("Install the AI models first");
        }
        let Some(ai) = &self.ai_picking else { return self.ai_object_blocked().or(Some("Choose the object in the picture first")) };
        match ai.state() {
            AiState::NeedsClick => Some("Choose the object in the picture first"),
            AiState::Looking | AiState::Checking { .. } | AiState::Marking => Some("Wait until all pictures are checked"),
            AiState::Stopping | AiState::Stopped(_) => Some("Press Try Again first: the pictures are not all checked"),
            AiState::Found => match &ai.found {
                Some(f) if f.found_in == 0 => Some("The object was not found in any picture"),
                Some(f) if f.kept == 0 => Some("No scanned point lies on the object"),
                _ => None,
            },
        }
    }

    /// What the user should know before pressing Keep Object.
    pub fn keep_object_warning(&self) -> Option<String> {
        let ai = self.ai_picking.as_ref()?;
        let found = ai.found.as_ref()?;
        // A click on an object with several colours often finds one colour field only.
        if !ai.any_box() && found.kept > 0 && found.kept * PART_ONLY_SHARE < found.labels.len() {
            return Some("Very little is kept: if this is only a part of the object, drag a box round the whole object".to_string());
        }
        (found.mostly_lost() && found.found_in > 0)
            .then(|| format!("The object was found in only {} of {} pictures: check the red points before Keep Object", found.found_in, found.pictures))
    }

    /// Opens the tool on its pass. `false`: it cannot work there (the status line says why).
    pub fn start_ai_picking(&mut self) -> bool {
        if self.ai_picking.is_some() {
            return true;
        }
        let id = match self.ai_object_target() {
            Ok(id) => id,
            Err(why) => {
                self.say(Tone::Warning, why);
                return false;
            }
        };
        if !self.ai_status.ready {
            // The tool opens without picking: its card says what the models are for and offers
            // Install AI Models… (which opens the consent dialog).
            return true;
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id) else { return false };
        let input = match p.source().editable() {
            Ok(c) => Arc::new(c),
            Err(e) => {
                self.say(Tone::Error, e);
                return false;
            }
        };
        let live_masks = p
            .meta
            .capture
            .as_ref()
            .and_then(|c| c.lock().ok().map(|l| l.live_masks.clone()))
            .filter(|v| !v.is_empty())
            .or_else(|| {
                self.project
                    .store
                    .data_dir()
                    .map(|d| d.join(scancraft_io::project::live_mask_path(p.id)))
                    .filter(|f| f.is_file())
                    .and_then(|f| scancraft_io::live_mask::read_live_masks(&f).ok())
            })
            .unwrap_or_default();
        // The object chosen while scanning, else the picture that shows most of the scan.
        let seed = ai_segment::seed_prompts_from_live_masks(&p.rgb_keyframes, &live_masks);
        let first = seed.as_ref().map_or_else(|| ai_segment::best_picture(&input.points, &p.rgb_keyframes), |(i, _)| *i);
        let fast = self.ai_status.live_models_ready;
        let shown = Some(Arc::clone(&p.layer.cloud));
        match AiPicking::open(p.id, p.name.clone(), input, shown, p.meta.transform, &p.rgb_keyframes, fast, first) {
            Ok(mut picking) => {
                let from_scan = seed.is_some();
                if let Some((picture, picks)) = seed {
                    picking.seed(picture, picks);
                }
                self.ai_picking = Some(picking);
                if self.ai_status.models_dir.is_dir() && self.ai_status.runtime_dir.is_dir() {
                    Arc::clone(&self.ai_object.finder).warm_up(fast);
                }
                self.step_ai_object();
                self.say(Tone::Normal, if from_scan { "Started with the object chosen while scanning" } else { "Drag a box round the object in the picture" });
                true
            }
            Err(e) => {
                self.say(Tone::Error, e);
                false
            }
        }
    }

    /// Closes the tool's state and stops its run. Whether there was one.
    pub(crate) fn drop_ai_picking(&mut self) -> bool {
        if self.ai_picking.take().is_none() {
            return false;
        }
        if let Some(stop) = &self.ai_object.job {
            stop.store(true, Ordering::Relaxed);
        }
        self.ai_engine.clear_vision_caches();
        true
    }

    /// Whether the running job looks for the object.
    pub fn ai_job_running(&self) -> bool {
        self.ai_object.job.is_some() && self.busy.is_some()
    }

    /// Undo during a run stops it and closes the tool; the step is undone once the run has ended.
    /// `false`: no run, undo now.
    pub(crate) fn undo_stops_ai_object(&mut self) -> bool {
        self.stop_ai_object_then(AfterRun::Undo)
    }

    /// Another tool opened during a run: the same, and it opens once the run has ended.
    pub(crate) fn tool_stops_ai_object(&mut self, tool: Tool) -> bool {
        tool != Tool::AiSegment && self.stop_ai_object_then(AfterRun::Open(tool))
    }

    fn stop_ai_object_then(&mut self, after: AfterRun) -> bool {
        if !self.ai_job_running() {
            return false;
        }
        if self.drop_ai_picking() && self.tool == Some(Tool::AiSegment) {
            self.tool = None;
        }
        self.ai_object.after = Some(after);
        self.say(Tone::Normal, "Stopping AI Object…");
        true
    }

    /// Whether Undo does something now (it also stops a running AI Object).
    pub fn undo_ready(&self) -> bool {
        self.history.can_undo() && (self.can_edit() || self.ai_job_running())
    }

    pub fn select_ai_picture(&mut self, index: usize) {
        if let Some(ai) = self.ai_picking.as_mut() {
            ai.select(index);
        }
    }

    pub fn add_ai_pick(&mut self, pick: ImagePick) {
        if let Some(Err(why)) = self.ai_picking.as_mut().map(|ai| ai.click(pick)) {
            self.say(Tone::Warning, why);
        }
        self.step_ai_object();
    }

    pub fn undo_ai_pick(&mut self) {
        if let Some(ai) = self.ai_picking.as_mut() {
            ai.undo_click();
        }
        self.step_ai_object();
    }

    pub fn set_ai_fast(&mut self, fast: bool) {
        if let Some(ai) = self.ai_picking.as_mut() {
            ai.set_fast(fast);
        }
        self.step_ai_object();
    }

    /// Cancel in the card: the run stops, the clicks stay.
    pub fn cancel_ai_run(&mut self) {
        if let Some(ai) = self.ai_picking.as_mut() {
            ai.cancel();
        }
    }

    pub fn try_ai_again(&mut self) {
        if let Some(ai) = self.ai_picking.as_mut() {
            ai.try_again();
        }
        self.step_ai_object();
    }

    /// Does what waits as soon as no job runs: what stopped a run (undo, another tool), opening the tool after
    /// its models were installed, the next look at the pictures. Called after every click and
    /// every frame.
    pub(crate) fn step_ai_object(&mut self) {
        if self.busy.is_some() {
            return;
        }
        match self.ai_object.after.take() {
            Some(AfterRun::Undo) => return self.undo(),
            Some(AfterRun::Open(tool)) => {
                match self.tool_blocked(tool) {
                    Some(why) => self.say(Tone::Warning, why),
                    None => self.open_tool(tool),
                }
                return;
            }
            None => {}
        }
        if self.ai_picking.as_ref().is_some_and(|ai| !self.passes.iter().any(|p| p.id == ai.pass)) {
            self.drop_ai_picking();
        }
        if self.tool == Some(Tool::AiSegment) && self.ai_picking.is_none() && self.ai_status.ready && self.tool_blocked(Tool::AiSegment).is_none() {
            // A pass that cannot be read says so once.
            if !self.start_ai_picking() {
                self.tool = None;
            }
            return;
        }
        match self.ai_picking.as_mut().and_then(|ai| ai.next.take()) {
            Some(Step::Look(picture)) => self.look_at_ai_picture(picture),
            Some(Step::All) => self.check_all_ai_pictures(),
            None => {}
        }
    }

    fn spawn_ai_job(&mut self, label: &str, stop: Arc<AtomicBool>, job: impl FnOnce() -> JobResult + Send + 'static) {
        self.ai_object.job = Some(stop);
        self.spawn_job(label, job);
    }

    fn look_at_ai_picture(&mut self, picture: usize) {
        let fast = self.ai_status.live_models_ready;
        let Some(ai) = self.ai_picking.as_mut() else { return };
        let Some(prompt) = ai.build_prompt_for(picture) else { return };
        let fast = fast && ai.fast_512;
        let Some((id, rgb)) = ai.ensure_decoded(picture).map(|d| (d.kf.id, Arc::clone(&d.rgb))) else {
            ai.stop(RunEnd::Failed(format!("picture {} cannot be read", picture + 1)), Step::Look(picture));
            return;
        };
        let run = ai.start_run(false);
        let (run, stop) = (run.id, Arc::clone(&run.cancel));
        let finder = Arc::clone(&self.ai_object.finder);
        self.spawn_ai_job("Looking for the object", stop, move || JobResult::AiPrompted {
            run,
            picture,
            result: ai_segment::look_at_picture(finder.as_ref(), id, &rgb, &prompt, fast),
        });
    }

    fn check_all_ai_pictures(&mut self) {
        let fast = self.ai_status.live_models_ready;
        let Some(ai) = self.ai_picking.as_mut().filter(|ai| ai.any_prompts()) else { return };
        let fast = fast && ai.fast_512;
        let pictures = ai.pictures();
        let prompts: Vec<_> = (0..pictures.len()).map(|i| ai.build_prompt_for(i)).collect();
        let points = Arc::clone(&ai.input);
        let run = ai.start_run(true);
        let (run, stop, progress) = (run.id, Arc::clone(&run.cancel), Arc::clone(&run.progress));
        let finder = Arc::clone(&self.ai_object.finder);
        let cancel = Arc::clone(&stop);
        self.spawn_ai_job("Finding the object in all pictures", stop, move || JobResult::AiPropagated {
            run,
            result: ai_segment::find_object(finder.as_ref(), &pictures, &prompts, &points.points, fast, Some(&progress), Some(&cancel)),
        });
    }

    /// A job ended, whichever it was: the stop flag was for it. Whether it was AI Object's.
    pub(crate) fn ai_job_ended(&mut self) -> bool {
        self.ai_object.job.take().is_some()
    }

    /// The clicked picture was looked at.
    pub(crate) fn ai_looked(&mut self, run: u64, picture: usize, result: Result<scancraft_segment::FrameMask, RunEnd>) {
        self.ai_run_failed_to_start(result.as_ref().err());
        let Some(ai) = self.ai_picking.as_mut().filter(|ai| ai.is_run(run)) else { return self.ai_run_dropped() };
        ai.looked(picture, result);
        let nothing = ai.nothing_there;
        if nothing {
            self.say(Tone::Warning, NOTHING_THERE);
        } else {
            self.say_ai_stopped();
        }
    }

    /// All pictures were checked.
    pub(crate) fn ai_checked_all(&mut self, run: u64, result: Result<FoundObject, RunEnd>) {
        self.ai_run_failed_to_start(result.as_ref().err());
        let generation = self.preview_generation();
        let Some(ai) = self.ai_picking.as_mut().filter(|ai| ai.is_run(run)) else { return self.ai_run_dropped() };
        ai.checked_all(result, generation);
        match &ai.found {
            Some(f) if f.found_in == 0 => self.say(Tone::Warning, "The object was not found in any picture"),
            Some(f) => {
                let message = format!("Object found: keeps {} of {} points · check the red points, then Keep Object", thousands(f.kept), thousands(f.labels.len()));
                self.say(Tone::Success, message);
            }
            None => self.say_ai_stopped(),
        }
    }

    /// The job crashed: its result carries no run.
    pub(crate) fn ai_job_crashed(&mut self, message: &str) {
        if let Some(ai) = self.ai_picking.as_mut() {
            let step = if ai.run.as_ref().is_some_and(|r| r.all) { Step::All } else { Step::Look(ai.selected) };
            ai.stop(RunEnd::Failed(message.to_string()), step);
        }
    }

    /// The tool was closed during the run.
    fn ai_run_dropped(&mut self) {
        self.say(Tone::Normal, "AI Object stopped · nothing was changed");
    }

    fn ai_run_failed_to_start(&mut self, why: Option<&RunEnd>) {
        match why {
            Some(RunEnd::NotStarted(e)) => {
                log::warn!("AI Object: the models did not load: {e}");
                // Files that went missing: the card then offers the install.
                self.refresh_ai_status();
            }
            Some(RunEnd::Failed(e)) => log::warn!("AI Object: {e}"),
            _ => {
                // What the exact models run on is known once they are loaded.
                if let Some(s) = self.ai_engine.provider_summary() {
                    self.ai_status.provider_summary = s;
                }
            }
        }
    }

    fn say_ai_stopped(&mut self) {
        let Some((why, _)) = self.ai_picking.as_ref().and_then(|ai| ai.stopped.as_ref()) else { return };
        let (tone, message) = match why {
            RunEnd::Cancelled => (Tone::Normal, "Stopped · nothing was changed".to_string()),
            why => (Tone::Error, format!("{} · AI Object's Details say why", why.message())),
        };
        self.say(tone, message);
    }

    /// Keep Object: the red points go, the pass's object is set (one undo step). Then the next
    /// pass is offered.
    pub(crate) fn keep_ai_object(&mut self) {
        if let Some(why) = self.keep_object_blocked().or_else(|| self.tool_blocked(Tool::AiSegment)) {
            self.say(Tone::Warning, why);
            return;
        }
        let Some((pass, name, kept, total)) = self.ai_picking.as_ref().and_then(|ai| Some((ai.pass, ai.pass_name.clone(), ai.kept_cloud()?, ai.input.len()))) else { return };
        self.record_step(NAME);
        let done = format!("{name}: kept {} of {} points", thousands(kept.len()), thousands(total));
        self.dismiss_toast();
        self.apply_cleaned(vec![(pass, kept)], None);
        self.mark_object_set(&[pass]);
        self.drop_ai_picking();
        self.tool = None;
        if let Some((id, next)) = self.next_ai_object_pass(pass) {
            // What the cleaning deleted (merged model, mesh) stays in the message.
            let deleted = self.current_toast().map(|m| format!(" · {m}")).unwrap_or_default();
            self.show_choice_toast(format!("{done}{deleted} · {next} has no object chosen yet"), ToastAction::NextAiObject(id));
        }
        self.say(Tone::Success, done);
    }

    /// The next pass after `pass` (round the list) with colour pictures and no object chosen yet.
    pub fn next_ai_object_pass(&self, pass: u32) -> Option<(u32, String)> {
        let at = self.passes.iter().position(|p| p.id == pass)?;
        let n = self.passes.len();
        (1..n)
            .map(|i| &self.passes[(at + i) % n])
            .find(|p| p.layer.len() > 0 && !p.rgb_keyframes.is_empty() && !p.meta.object_set && !self.unfinished(p.id))
            .map(|p| (p.id, p.name.clone()))
    }

    /// Opens AI Object on pass `id`: shown and selected, the others stay as they are.
    pub fn choose_ai_object_in(&mut self, id: u32) {
        let Some(p) = self.passes.iter_mut().find(|p| p.id == id) else { return };
        p.layer.visible = true;
        self.selection = Some(Node::Pass(id));
        self.stage = Stage::Clean;
        if let Some(why) = self.tool_blocked(Tool::AiSegment) {
            self.say(Tone::Warning, why);
            return;
        }
        self.open_tool(Tool::AiSegment);
    }

    /// The tool's card when several passes are shown: the others are safe.
    pub fn ai_object_scope_note(&self) -> Option<&'static str> {
        (self.clean_targets().len() > 1).then_some("Only this pass is shown here and changed. For another one, close the tool and select it.")
    }

    /// Whether Isolate Object's card should point to AI Object: the shape does not say what the
    /// object is, and the pass has colour pictures.
    pub fn ai_object_may_help(&self) -> bool {
        let Some(crate::model::CleanTarget::Pass(id)) = self.object_picking.as_ref().map(|o| o.target) else { return false };
        self.passes.iter().any(|p| p.id == id && !p.rgb_keyframes.is_empty()) && self.unsure_isolations().iter().any(|(p, ..)| *p == id)
    }

    /// Why Install AI Models… is grey in a card.
    pub fn ai_install_blocked(&self) -> Option<&'static str> {
        if self.capture != Capture::Idle {
            return Some("Stop the capture first");
        }
        self.busy.is_some().then_some(BUSY)
    }
}

pub const NOTHING_THERE: &str = "Nothing found there: drag a box closely round the object, or choose another picture";
