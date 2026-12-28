//! AI Object on Scan: "Capture: Everything / Only the Object". Turning the choice on and off, what
//! is known about the object (chosen, found, lost), the large picture to choose it in, what the
//! AI Models dialog was opened for, and what a capture left out. The gate itself (which frames are
//! cut or held) is `live_ai.rs`; the row, the picture and the card are in `ui_ai_choose.rs` and
//! `ui_ai.rs`.
//!
//! Nothing here changes what is captured with the choice on or off: a frame without the found
//! object stays out, and a lost object is never guessed.

use super::*;
use crate::live_ai::{LiveAction, LivePhase};
use crate::worker::ScanWorkers;
use scancraft_io::capture::{CaptureSegment, LiveAiHeldReasons};

/// What AI Object on Scan keeps besides the setting and the shared [`LiveAiState`].
#[derive(Default)]
pub struct OnlyObject {
    picture: Picture,
    /// In the large picture a plain click means "not the object". Only while an object is chosen:
    /// whatever forgets the object takes it back.
    pub click_excludes: bool,
    /// Chosen in the Scan Setup dialog: the live preview starts when the dialog closes.
    preview_after_setup: bool,
    /// What the AI Models dialog was opened for; done once the models are installed.
    wanted: Option<Wanted>,
    /// The question before the AI models are removed is open.
    pub ask_remove: bool,
    /// The running (or last) job of the AI Models dialog.
    model_job: String,
    /// Why that job failed, in its own words, for the dialog's Details.
    pub job_error: Option<String>,
    /// The live preview was stopped for that job and starts again after it.
    resume_preview: bool,
    /// The object was chosen for an earlier capture of this project and kept.
    same_object: bool,
    /// The last capture, for what it left out.
    last: Option<LastRecord>,
    /// The object is forgotten once this pass's scan worker has ended: its last frames are still
    /// cut to the object.
    forget_after: Option<(Arc<ScanWorkers>, u32)>,
}

/// Whether the large picture is shown ([`ScanCraftApp::object_picture_open`]).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Picture {
    /// The user closed it: it does not come back by itself.
    closed: bool,
    /// Kept open after the choice, until Done, × or Start.
    kept: bool,
    /// The user opened it during the running capture. It never opens by itself then.
    in_capture: bool,
}

/// What the user wanted when the AI Models dialog was opened from a card.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Wanted {
    /// Capture only the object.
    Scan,
    /// Use the tool in Clean (it opens by itself, `step_ai_object`).
    Clean,
}

struct LastRecord {
    pass: u32,
    segment: usize,
    record: crate::capture::SharedCapture,
}

/// What the app knows about the object, for every place that says it.
#[derive(Clone, Debug, PartialEq)]
pub enum ObjectState {
    /// Everything is captured.
    Off,
    /// On, but the AI models are not installed: nothing is captured.
    NoModels,
    NoScanner,
    /// On, but the running or the next pass is captured whole; the text says why.
    Whole(String),
    NotChosen,
    GettingReady,
    /// Clicked; the first answer is on its way.
    Finding,
    /// Chosen, no capture runs.
    Chosen,
    /// Chosen, and the running capture takes only the object.
    Capturing,
    Lost,
    /// Nothing is captured for another reason, which the text says.
    Held(String),
}

/// The one change of the setup that makes "Only the Object" possible.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SetupFix {
    RecordColour,
    Handheld,
    FullField,
}

impl SetupFix {
    pub fn label(self) -> &'static str {
        match self {
            Self::RecordColour => "Record Colour",
            Self::Handheld => "Use Handheld",
            Self::FullField => "Use Full-field HD",
        }
    }

    pub fn tip(self) -> &'static str {
        match self {
            Self::RecordColour => "Record colour again: AI Object finds the object in the colour picture",
            Self::Handheld => "Set Motion to Handheld: this scan mode follows an object only without a turntable",
            Self::FullField => "Change the scan mode to Full-field HD, which can capture only the object",
        }
    }
}

const NO_SCANNER: &str = "Connect a scanner first";
const NO_COLOUR_CAMERA: &str = "This scanner has no colour camera, which AI Object needs";

impl ScanCraftApp {
    fn capture_runs(&self) -> bool {
        matches!(self.capture, Capture::Starting | Capture::Running | Capture::Paused)
    }

    fn has_colour_camera(&self) -> bool {
        self.connection.as_ref().is_some_and(|c| c.capabilities.has_rgb_camera)
    }

    /// Whether an object is chosen (or a click that chooses one is on its way).
    pub fn object_chosen(&self) -> bool {
        self.ai_object.scan.forget_after.is_none() && self.live_ai.holds_lock()
    }

    /// Whether the object was chosen for the last captured pass, and that pass is still there.
    pub fn same_object_as_last_pass(&self) -> bool {
        let scan = &self.ai_object.scan;
        scan.same_object && self.object_chosen() && scan.last.as_ref().is_some_and(|l| self.passes.iter().any(|p| p.id == l.pass))
    }

    // --------------------------------------------------------------- Everything / Only the Object

    /// The user's choice in the ribbon, the Scan Setup, the card or the large picture. Only the
    /// Object shows the colour picture and starts the live preview, so that the object can be
    /// clicked at once. Scripts and engine reloads use `sync_live_ai_setting`, which starts nothing.
    pub fn choose_only_object(&mut self, on: bool) {
        let capturing = self.capture_runs();
        let scan = &mut self.ai_object.scan;
        scan.picture = Picture { in_capture: on && capturing, ..Picture::default() };
        scan.click_excludes = false;
        scan.preview_after_setup = false;
        if !on {
            scan.same_object = false;
        }
        if on && self.only_colour_is_missing() {
            self.set_record_colour(true);
            self.note_setup("Record colour was switched on: AI Object finds the object in the colour picture.", false);
        }
        self.settings.live_ai_segment = on;
        self.sync_live_ai_setting();
        if !on {
            return;
        }
        self.show_inset = true;
        self.inset_view = InsetView::Color;
        if self.setup_open {
            self.ai_object.scan.preview_after_setup = !capturing;
        } else {
            self.preview_for_choosing();
        }
    }

    /// The Scan Setup dialog closed; `starting`: with Start Capture, which needs no preview.
    pub(crate) fn setup_closed(&mut self, starting: bool) {
        if std::mem::take(&mut self.ai_object.scan.preview_after_setup) && !starting {
            self.preview_for_choosing();
        }
    }

    /// Starts the live preview to choose the object in, unless something holds it.
    pub(crate) fn preview_for_choosing(&mut self) {
        if self.preview_for_choosing_blocked().is_none() && !self.previewing {
            self.auto_start_preview();
        }
    }

    /// Why the live preview cannot start for the choice now.
    pub fn preview_for_choosing_blocked(&self) -> Option<&'static str> {
        if self.connection.is_none() {
            Some(NO_SCANNER)
        } else if self.capture != Capture::Idle {
            Some("The capture shows its own preview")
        } else if self.preview_starting {
            Some("Starting the preview…")
        } else if self.engine_replacement_pending {
            Some("Wait until the AI models are ready")
        } else if self.stops.own_stop_open(self.connected_serial()) {
            Some("The scanner has not confirmed that it stopped: start Live Preview yourself")
        } else {
            None
        }
    }

    /// Whether Record colour is the only thing Only the Object misses: choosing it switches it on.
    fn only_colour_is_missing(&self) -> bool {
        let colour = self.record_colour();
        self.capture == Capture::Idle && !colour.on && colour.fixed.is_none() && self.connection.is_some() && self.setup_works_with_object(&self.scan_config)
    }

    /// Whether a pass with `config`, recording colour, can be cut to the object.
    fn setup_works_with_object(&self, config: &ScanConfig) -> bool {
        let config = ScanConfig { color_texture: true, ..config.clone() };
        crate::live_ai::mask_off_reason(self.connection.as_ref().map(|c| &c.capabilities), &config).is_none()
    }

    /// Why the choice cannot be changed now, either way.
    pub fn object_choice_fixed(&self) -> Option<&'static str> {
        if self.capture == Capture::Stopping {
            Some("Wait for the capture to stop")
        } else if self.capture_runs() && self.live_mask_follows_object() {
            Some("Stop the pass first: a Hybrid HD pass follows either the object or the whole view")
        } else {
            None
        }
    }

    /// Why "Only the Object" cannot be chosen, if it cannot. Missing AI models are no reason:
    /// choosing it then offers to install them.
    pub fn only_object_blocked(&self) -> Option<String> {
        if let Some(why) = self.object_choice_fixed() {
            return Some(why.into());
        }
        if self.connection.is_none() {
            return Some(NO_SCANNER.into());
        }
        if !self.has_colour_camera() {
            return Some(NO_COLOUR_CAMERA.into());
        }
        if self.only_colour_is_missing() {
            return None;
        }
        self.live_mask_off_reason().map(|why| format!("Not possible with this setup · {why}"))
    }

    /// The one change that makes "Only the Object" possible with the chosen setup.
    pub fn only_object_fix(&self) -> Option<SetupFix> {
        if self.capture != Capture::Idle || !self.has_colour_camera() || self.live_mask_off_reason().is_none() {
            return None;
        }
        let config = &self.scan_config;
        if self.only_colour_is_missing() {
            return Some(SetupFix::RecordColour);
        }
        let handheld = ScanConfig { turntable_mode: scancraft_driver::TurntableMode::HandheldFreeform, ..config.clone() };
        if config.turntable_mode.is_turntable() && self.setup_works_with_object(&handheld) {
            return Some(SetupFix::Handheld);
        }
        let full_field = self.full_field_choice()?;
        let config = ScanConfig { light: full_field.light, tracking: full_field.tracking, object: full_field.object, ..config.clone() };
        (self.setup_works_with_object(&config) && self.mode_blocked_for(&config).is_none()).then_some(SetupFix::FullField)
    }

    /// The setup with Full-field HD, as choosing it in the Scan Setup gives it.
    fn full_field_choice(&self) -> Option<Choice> {
        let wanted = Choice { light: scancraft_driver::LightSource::FullFieldHd, ..self.mode_choice() };
        let to = scan_modes::reconcile_after_change(self.modes()?, wanted, scan_modes::Field::Light).choice;
        (to.light == wanted.light && self.mode_choice().light != wanted.light).then_some(to)
    }

    pub fn apply_setup_fix(&mut self, fix: SetupFix) {
        match fix {
            SetupFix::RecordColour => self.set_record_colour(true),
            SetupFix::Handheld => self.set_motion(scancraft_driver::TurntableMode::HandheldFreeform),
            SetupFix::FullField => {
                let wanted = Choice { light: scancraft_driver::LightSource::FullFieldHd, ..self.mode_choice() };
                self.choose_mode(scan_modes::Field::Light, wanted);
            }
        }
    }

    /// One dim line under the choice: what is captured.
    pub fn capture_choice_hint(&self) -> &'static str {
        if self.settings.live_ai_segment && self.live_mask_off_reason().is_some() {
            return "Every surface in the depth range is captured.";
        }
        let by_hand = self.live_mask_follows_object();
        match (self.settings.live_ai_segment, by_hand) {
            (false, false) => "Every surface in the depth range is captured.",
            (false, true) => "Every surface in the depth range is captured. To turn the object by hand, choose Only the Object.",
            (true, false) => "Only the object you mark is captured.",
            (true, true) => "Only the object you mark is captured. You may turn it by hand while the scanner stands.",
        }
    }

    /// The setup's one-line summary, with the choice when it will apply.
    pub fn setup_summary(&self) -> String {
        let summary = scan_modes::summary(&self.scan_config, self.modes(), self.record_colour().on);
        let only = self.settings.live_ai_segment && self.ai_status.ready && self.connection.is_some() && self.live_mask_off_reason().is_none();
        if only { format!("{summary} · only the object") } else { summary }
    }

    // ------------------------------------------------------------------------- the ribbon button

    /// Why the ribbon's AI Object is grey on Scan.
    pub fn ai_object_button_blocked(&self) -> Option<&'static str> {
        let on = self.settings.live_ai_segment;
        // Showing the card changes nothing, and a choice left on can always be reached.
        if on && !self.ai_mask_open {
            return None;
        }
        if !on && self.connection.is_none() {
            return Some(NO_SCANNER);
        }
        if !on && !self.has_colour_camera() {
            return Some(NO_COLOUR_CAMERA);
        }
        self.object_choice_fixed()
    }

    /// The ribbon's AI Object on Scan: off turns it on and shows its card, on shows the card, and
    /// on with the card shown turns it off.
    pub fn press_ai_object(&mut self) {
        if let Some(why) = self.ai_object_button_blocked() {
            self.say(Tone::Warning, why);
            return;
        }
        match (self.settings.live_ai_segment, self.ai_mask_open) {
            (true, false) => self.ai_mask_open = true,
            (true, true) => {
                self.choose_only_object(false);
                self.ai_mask_open = false;
            }
            (false, open) => match self.only_object_blocked() {
                // The card says why and offers the change that helps.
                Some(why) => {
                    self.ai_mask_open = !open;
                    if !open {
                        self.say(Tone::Warning, why);
                    }
                }
                None => {
                    self.ai_mask_open = true;
                    self.want_only_object();
                }
            },
        }
    }

    /// Only the Object, or its models first.
    pub fn want_only_object(&mut self) {
        if self.ai_status.ready {
            self.choose_only_object(true);
            return;
        }
        // One dialog at a time: the setup's choices are kept.
        self.setup_open = false;
        self.ai_mask_open = true;
        self.open_ai_models(Some(Wanted::Scan));
    }

    // ------------------------------------------------------------------------- the large picture

    /// Whether the large picture to choose the object in is shown: while the live preview runs and
    /// nothing is chosen, and after the choice until Done or Start. During a capture only when the
    /// user opened it.
    pub fn object_picture_open(&self) -> bool {
        let p = self.ai_object.scan.picture;
        let useful = self.stage == Stage::Scan
            && self.settings.live_ai_segment
            && self.ai_status.ready
            && self.has_colour_camera()
            && self.tool.is_none()
            // Their results are judged in the 3D view behind it.
            && self.track_again.is_none()
            && self.check_pass.is_none()
            && !self.setup_open
            && self.live_mask_off_reason().is_none();
        useful
            && match self.capture {
                Capture::Idle => self.previewing && (p.kept || (!p.closed && !self.object_chosen())),
                Capture::Starting | Capture::Running | Capture::Paused => p.in_capture,
                Capture::Stopping => false,
            }
    }

    /// Done, × or Escape.
    pub fn close_object_picture(&mut self) {
        let scan = &mut self.ai_object.scan;
        scan.picture = Picture { closed: true, ..Picture::default() };
        scan.click_excludes = false;
    }

    /// Opens the large picture for the user (Choose the Object, Choose Again).
    pub fn open_object_picture(&mut self) {
        if self.tool.is_some() {
            self.close_tool();
        }
        self.stage = Stage::Scan;
        self.ai_object.scan.picture = Picture { closed: false, kept: true, in_capture: self.capture_runs() };
        self.preview_for_choosing();
    }

    /// Choose Again: forgets the object and opens the large picture. A lost object is still looked
    /// for until the next click names one.
    pub fn choose_object_again(&mut self) {
        if self.object_state() != ObjectState::Lost {
            self.reset_live_ai_mask();
        }
        self.ai_object.scan.same_object = false;
        self.ai_object.scan.click_excludes = false;
        self.open_object_picture();
    }

    /// A click or box went to the AI ([`trigger_live_ai`](Self::trigger_live_ai)).
    pub(crate) fn object_clicked(&mut self, action: crate::live_ai::LiveAction) {
        let open = self.object_picture_open();
        if matches!(action, LiveAction::Include { .. } | LiveAction::Box { .. }) {
            // A new object replaces the one that was to be forgotten.
            self.ai_object.scan.forget_after = None;
            self.ai_object.scan.same_object = false;
        }
        if open && self.capture == Capture::Idle {
            self.ai_object.scan.picture.kept = true;
        }
    }

    /// What Choose Again does, for its tooltip.
    pub fn choose_again_tip(&self) -> &'static str {
        if self.object_state() == ObjectState::Lost {
            "Open the colour picture and choose the object again, or another one. Until then the lost object is captured again if it comes back."
        } else {
            "Open the colour picture and choose another object. Nothing is captured until then."
        }
    }

    /// The button beside the viewport's alert while a capture waits for the object.
    pub fn object_alert_action(&self) -> Option<&'static str> {
        if self.capture != Capture::Running || self.object_picture_open() || self.live_ai_message().is_none() {
            return None;
        }
        match self.live_ai.hud().phase {
            LivePhase::Lost => Some("Choose Again"),
            LivePhase::NeedsClick if !self.object_chosen() => Some("Choose the Object"),
            _ => None,
        }
    }

    // ------------------------------------------------------------------- what is known and said

    /// What the camera picture and the notice say in `phase`. After the click the AI may still be loading for
    /// some seconds, in which the worker's phase is the old one: nobody is asked to click again.
    pub fn object_phase_message(&self, phase: &LivePhase) -> Option<String> {
        match phase {
            LivePhase::NeedsClick if self.object_chosen() && self.ai_engine.is_live_warming_up() => Some("Getting the AI ready…".into()),
            // A warm-up that panicked says why, instead of looking for an object that never comes.
            LivePhase::NeedsClick | LivePhase::Locking if self.object_chosen() => match self.ai_engine.live_warm_up_failure() {
                Some(why) => Some(why),
                None => LivePhase::Locking.message(),
            },
            phase => phase.message(),
        }
    }

    pub fn object_state(&self) -> ObjectState {
        if !self.settings.live_ai_segment {
            return ObjectState::Off;
        }
        let connected = self.connection.is_some();
        let phase = self.live_ai.hud().phase;
        let capturing = matches!(self.capture, Capture::Running | Capture::Paused);
        // Before the missing models: a pass that cannot be cut is captured whole without them too.
        if connected {
            if let (true, LivePhase::PassOff(why)) = (capturing, &phase) {
                return ObjectState::Whole(why.clone());
            }
            if let Some(why) = self.live_mask_off_reason() {
                return ObjectState::Whole(why);
            }
        }
        if !self.ai_status.ready {
            return ObjectState::NoModels;
        }
        if !connected {
            return ObjectState::NoScanner;
        }
        let chosen = self.object_chosen();
        // The last word of a stream that has ended says nothing about now.
        if !self.live_stream_running() || matches!(phase, LivePhase::PassOff(_)) {
            return if chosen { ObjectState::Chosen } else { ObjectState::NotChosen };
        }
        match phase {
            LivePhase::Off => ObjectState::GettingReady,
            LivePhase::NeedsClick if !chosen => ObjectState::NotChosen,
            LivePhase::NeedsClick | LivePhase::Locking if self.ai_engine.is_live_warming_up() => ObjectState::GettingReady,
            // A warm-up that panicked says why, instead of "looking for the object" that never comes.
            LivePhase::NeedsClick | LivePhase::Locking if chosen => match self.ai_engine.live_warm_up_failure() {
                Some(why) => ObjectState::Held(why),
                None => ObjectState::Finding,
            },
            LivePhase::NeedsClick | LivePhase::Locking => ObjectState::Finding,
            LivePhase::Tracking if capturing => ObjectState::Capturing,
            LivePhase::Tracking => ObjectState::Chosen,
            LivePhase::Lost => ObjectState::Lost,
            other => ObjectState::Held(other.message().unwrap_or_default()),
        }
    }

    /// What the dock says about the choice; the bool is true for a warning.
    pub fn object_state_line(&self) -> Option<(String, bool)> {
        let capturing = self.capture_runs();
        Some(match self.object_state() {
            ObjectState::Off => return None,
            ObjectState::NoModels => ("AI Object is on, but the AI models are not installed: nothing is captured. Open AI Object to turn it off or install them.".into(), true),
            ObjectState::NoScanner => ("Only the object will be captured: you choose it once a scanner is connected.".into(), false),
            ObjectState::Whole(why) if capturing => (format!("AI Object is off for this pass: {why}"), true),
            ObjectState::Whole(why) => (format!("AI Object will be off for this pass: {why}"), true),
            ObjectState::NotChosen => ("Only the object · not chosen yet: nothing is captured until you choose it.".into(), capturing),
            ObjectState::GettingReady => ("Only the object · getting the AI ready…".into(), false),
            ObjectState::Finding => ("Only the object · looking for it…".into(), false),
            ObjectState::Chosen if self.same_object_as_last_pass() => ("Only the object · the same as in the last pass".into(), false),
            ObjectState::Chosen => ("Only the object · chosen".into(), false),
            ObjectState::Capturing => ("Only the object · found".into(), false),
            ObjectState::Lost => ("Object lost · nothing is captured until it is found or chosen again".into(), true),
            ObjectState::Held(why) => (why, true),
        })
    }

    /// Whether the AI runs on the processor while scanning (no graphics card it can use), as far
    /// as is known before it was loaded.
    pub fn live_ai_on_processor(&self) -> bool {
        self.ai_status.ready && self.ai_engine.live_on_processor().unwrap_or(self.ai_status.live_on_processor)
    }

    pub fn clean_ai_on_processor(&self) -> bool {
        self.ai_status.ready && self.ai_engine.clean_on_processor().unwrap_or(self.ai_status.clean_on_processor)
    }

    // ------------------------------------------------------------------- the end of the choice

    /// The choice of the object ends (disconnect, another project). The setting stays: the next
    /// pass asks for a click. A capture that still ends keeps its object to the last frame.
    pub(crate) fn forget_chosen_object(&mut self) {
        let last = self.active_pass.or(self.ai_object.scan.last.as_ref().map(|l| l.pass));
        let scan = &mut self.ai_object.scan;
        scan.picture = Picture::default();
        scan.click_excludes = false;
        scan.preview_after_setup = false;
        scan.same_object = false;
        scan.last = None;
        let waits = scan.forget_after.as_ref().is_some_and(|(workers, id)| workers.running(*id) > 0);
        match last.filter(|id| self.scan_workers.running(*id) > 0) {
            Some(id) => scan.forget_after = Some((Arc::clone(&self.scan_workers), id)),
            None if waits => {}
            None => {
                scan.forget_after = None;
                self.reset_live_ai_mask();
            }
        }
    }

    /// Every frame: forgets an object whose last capture has ended meanwhile, and says what the
    /// last capture left out.
    pub(crate) fn step_only_object(&mut self) {
        // The helper forgets the lock on its own when the model panics (`live_ai.rs`): whatever
        // forgets the object takes the click mode back with it, or the large picture would keep
        // turning every click and box into an exclusion that nothing is locked to exclude from
        // (`run_job` drops them unheard, while the switch shows "Object").
        if self.ai_object.scan.click_excludes && !self.live_ai.holds_lock() {
            self.ai_object.scan.click_excludes = false;
        }
        let over = self.ai_object.scan.forget_after.as_ref().is_some_and(|(workers, id)| workers.running(*id) == 0 || self.capture == Capture::Starting);
        if over {
            self.ai_object.scan.forget_after = None;
            self.reset_live_ai_mask();
        }
        if self.ai_object.scan.resume_preview && !self.engine_replacement_pending && !self.stops.running() {
            self.ai_object.scan.resume_preview = false;
            self.preview_for_choosing();
        }
        self.say_left_out();
    }

    // --------------------------------------------------------------------- what was left out

    /// A capture ends (called before its pass is let go).
    pub(crate) fn object_capture_ends(&mut self) {
        let last = self.active_pass.zip(self.active_segment).and_then(|(pass, segment)| {
            let record = self.passes.iter().find(|p| p.id == pass)?.meta.capture.clone()?;
            Some(LastRecord { pass, segment, record })
        });
        // The next pass of the project goes on with the object; the picture asks again only when
        // there is none.
        self.ai_object.scan.same_object = last.is_some() && self.settings.live_ai_segment && self.object_chosen();
        self.ai_object.scan.picture = Picture::default();
        self.ai_object.scan.click_excludes = false;
        self.ai_object.scan.last = last;
    }

    /// The last capture's "Capture stopped" message says what was left out and why, once its scan
    /// worker has counted it.
    fn say_left_out(&mut self) {
        let Some(rest) = self.status.strip_prefix(CAPTURE_STOPPED) else { return };
        if rest.ends_with(FINISHING_SURFACE) || rest.contains(LEFT_OUT) || rest.starts_with(NOTHING_CAPTURED) {
            return;
        }
        let Some(last) = self.ai_object.scan.last.as_ref().filter(|l| self.scan_workers.running(l.pass) == 0) else { return };
        let left = last.record.lock().ok().and_then(|log| log.record.captures.get(last.segment).and_then(|s| LeftOut::of(std::slice::from_ref(s))));
        let Some(left) = left else { return };
        let none = crate::model::point_count(0);
        let empty = rest.strip_prefix("no points").or_else(|| rest.strip_prefix(none.as_str()));
        let message = match empty {
            Some(kept) => format!("{CAPTURE_STOPPED}{NOTHING_CAPTURED}: {}{kept}", left.why_nothing()),
            None => format!("{CAPTURE_STOPPED}{rest} · {}", left.text()),
        };
        let tone = if empty.is_some() { Tone::Warning } else { Tone::Normal };
        self.say(tone, message);
    }

    /// What AI Object left out of pass `id`, over all its captures, for the Pass finished strip.
    pub fn left_out_of_pass(&self, id: u32) -> Option<String> {
        let p = self.passes.iter().find(|p| p.id == id)?;
        let log = p.meta.capture.as_ref()?.lock().ok()?;
        let left = LeftOut::of(&log.record.captures)?;
        Some(if p.layer.len() == 0 { format!("Nothing captured: {}", left.why_nothing()) } else { left.text() })
    }

    // --------------------------------------------------------------------- the AI Models dialog

    /// Opens the AI Models dialog; `wanted` is what to go on with after an install.
    pub fn open_ai_models(&mut self, wanted: Option<Wanted>) {
        self.ai_object.scan.wanted = wanted;
        self.ai_object.scan.ask_remove = false;
        self.ai_pack_modal = true;
    }

    /// The dialog was closed. A download that runs goes on, and so does what it is for.
    pub fn close_ai_models(&mut self) {
        self.ai_pack_modal = false;
        self.ai_object.scan.ask_remove = false;
        if !self.engine_replacement_pending {
            self.ai_object.scan.wanted = None;
        }
    }

    /// Why the dialog cannot start a job now.
    pub fn ai_models_blocked(&self) -> Option<&'static str> {
        if self.busy.is_some() {
            Some(crate::ai_object::BUSY)
        } else if self.capture != Capture::Idle {
            Some("Stop the capture first")
        } else {
            None
        }
    }

    /// Runs a job of the AI Models dialog. The live preview, which starts on its own with every
    /// scanner, uses the loaded models: it is stopped for the job and starts again after it.
    pub fn run_ai_model_job(&mut self, job: impl FnOnce(&mut Self)) {
        let preview = self.ai_models_blocked().is_none() && (self.previewing || self.preview_starting);
        if preview {
            self.stop_preview();
        }
        job(self);
        self.ai_object.scan.resume_preview |= preview;
    }

    pub(crate) fn ai_model_job_starts(&mut self, label: &str) {
        self.ai_object.scan.model_job = label.to_string();
        self.ai_object.scan.job_error = None;
    }

    /// A job of the dialog failed: the status line says which, the dialog's Details say why.
    pub(crate) fn ai_model_job_failed(&mut self, why: String) {
        log::warn!("AI models: {why}");
        let job = std::mem::take(&mut self.ai_object.scan.model_job);
        self.ai_object.scan.job_error = Some(why);
        self.say(Tone::Error, format!("{job} failed · AI Models says why under Details"));
    }

    /// The models were installed: goes on with what the user wanted, if they are still there. The
    /// download the installer asked for wants nothing. `ok` and `message` are the job's result: a
    /// warning in it is still said. Whether it said something of its own.
    pub(crate) fn go_on_with_ai_models(&mut self, for_installer: bool, ok: bool, message: &str) -> bool {
        if !self.ai_status.ready {
            return false;
        }
        let wanted = self.ai_object.scan.wanted.take().filter(|_| !for_installer);
        match wanted {
            Some(Wanted::Scan) if self.stage == Stage::Scan && self.capture == Capture::Idle && self.only_object_blocked().is_none() => {
                self.close_ai_models();
                self.ai_mask_open = true;
                self.choose_only_object(true);
                // The large picture asks for the click itself.
                if !ok || self.ai_status.live_models_error.is_some() {
                    self.say(Tone::Warning, message);
                } else if !self.ai_status.live_models_ready {
                    self.say(Tone::Warning, format!("AI models installed · choose the object in the picture · {FASTER_MODELS_MISSING}"));
                } else {
                    self.say(Tone::Success, "AI models installed · choose the object in the picture");
                }
                true
            }
            // The tool opens by itself (`step_ai_object`): only the dialog is in its way.
            Some(Wanted::Clean) if self.stage == Stage::Clean && self.tool == Some(Tool::AiSegment) => {
                self.close_ai_models();
                false
            }
            _ => false,
        }
    }
}

/// Said wherever only the object is to be captured without the small models.
pub const FASTER_MODELS_MISSING: &str = "The faster models are missing: a scan of only the object would lag";

const CAPTURE_STOPPED: &str = "Capture stopped · ";
const NOTHING_CAPTURED: &str = "nothing captured";
const LEFT_OUT: &str = " left out";

/// "1 frame" / "N frames": the unit stays with the number, also inside a list of reasons.
pub(crate) fn frames_word(n: u64) -> String {
    format!("{} frame{}", thousands(n as usize), if n == 1 { "" } else { "s" })
}

/// The frames AI Object left out of one or more captures, and why.
#[derive(Debug, PartialEq)]
struct LeftOut {
    frames: u64,
    reasons: LiveAiHeldReasons,
}

impl LeftOut {
    /// `None` when nothing was left out.
    fn of(captures: &[CaptureSegment]) -> Option<Self> {
        let mut out = Self { frames: 0, reasons: LiveAiHeldReasons::default() };
        for c in captures {
            out.frames += c.frames.ai_held;
            if let Some(h) = c.live_ai_summary.as_ref().map(|s| &s.held_by_reason) {
                let r = &mut out.reasons;
                r.needs_click += h.needs_click;
                r.locking += h.locking;
                r.lost += h.lost;
                r.lagging += h.lagging;
                r.no_colour += h.no_colour;
                r.no_depth += h.no_depth;
                r.unavailable += h.unavailable;
            }
        }
        (out.frames > 0).then_some(out)
    }

    /// The reasons, the one with the most frames first: how many, "… left out while …", and why
    /// nothing at all was captured.
    fn by_size(&self) -> Vec<(u64, &'static str, &'static str)> {
        let r = &self.reasons;
        let mut all = vec![
            (r.needs_click, "before the object was found", "no object was chosen"),
            (r.lost, "while the object was lost", "the object was lost"),
            (r.locking, "while the AI looked for the object", "the object was not found in time"),
            (r.lagging, "while the AI was behind", "the AI could not keep up"),
            (r.no_colour, "without a colour picture", "no colour picture arrived"),
            (r.no_depth, "without a depth picture", "no depth picture arrived"),
            (r.unavailable, "because the AI could not run", "the AI could not run"),
        ];
        all.retain(|(n, ..)| *n > 0);
        all.sort_by_key(|(n, ..)| std::cmp::Reverse(*n));
        all
    }

    fn text(&self) -> String {
        let frames = format!("{}{LEFT_OUT}", frames_word(self.frames));
        match self.by_size()[..] {
            [] => frames,
            [(_, when, _)] => format!("{frames} {when}"),
            ref several => format!(
                "{frames}: {}",
                several.iter().map(|(n, when, _)| format!("{} {when}", frames_word(*n))).collect::<Vec<_>>().join(", ")
            ),
        }
    }

    fn why_nothing(&self) -> &'static str {
        self.by_size().first().map_or("the object was not found", |(_, _, why)| why)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The seven reasons in the order `by_size` lists equal counts.
    const REASONS: [fn(&mut LiveAiHeldReasons, u64); 7] = [
        |r, n| r.needs_click = n,
        |r, n| r.lost = n,
        |r, n| r.locking = n,
        |r, n| r.lagging = n,
        |r, n| r.no_colour = n,
        |r, n| r.no_depth = n,
        |r, n| r.unavailable = n,
    ];
    const WHEN: [&str; 7] = [
        "before the object was found",
        "while the object was lost",
        "while the AI looked for the object",
        "while the AI was behind",
        "without a colour picture",
        "without a depth picture",
        "because the AI could not run",
    ];
    const WHY: [&str; 7] = [
        "no object was chosen",
        "the object was lost",
        "the object was not found in time",
        "the AI could not keep up",
        "no colour picture arrived",
        "no depth picture arrived",
        "the AI could not run",
    ];

    fn left_out(frames: u64, counts: &[(usize, u64)]) -> LeftOut {
        let mut reasons = LiveAiHeldReasons::default();
        for &(i, n) in counts {
            REASONS[i](&mut reasons, n);
        }
        LeftOut { frames, reasons }
    }

    #[test]
    fn one_reason_reads_well_with_one_and_with_many_frames() {
        assert_eq!(left_out(1, &[(1, 1)]).text(), "1 frame left out while the object was lost");
        assert_eq!(left_out(1234, &[(1, 1234)]).text(), "1,234 frames left out while the object was lost");
        assert_eq!(left_out(5, &[]).text(), "5 frames left out", "no reason is named when none was counted");
    }

    #[test]
    fn every_pair_of_reasons_reads_well_with_one_and_with_many_frames() {
        for a in 0..7 {
            for b in 0..7 {
                if a == b {
                    continue;
                }
                for (na, nb) in [(1u64, 1u64), (1, 2), (2, 1), (1234, 5)] {
                    let text = left_out(na + nb, &[(a, na), (b, nb)]).text();
                    let phrase = |i: usize, n: u64| format!("{} {}", frames_word(n), WHEN[i]);
                    assert!(text.starts_with(&format!("{} left out: ", frames_word(na + nb))), "{a},{b} {na},{nb}: {text}");
                    assert!(text.contains(&phrase(a, na)), "{a},{b} {na},{nb}: {:?} missing in {text}", phrase(a, na));
                    assert!(text.contains(&phrase(b, nb)), "{a},{b} {na},{nb}: {:?} missing in {text}", phrase(b, nb));
                    // The reason with more frames comes first; equal counts keep the list order.
                    let (first, second) = if na > nb { (a, b) } else if nb > na { (b, a) } else if a < b { (a, b) } else { (b, a) };
                    let count_of = |i: usize| if i == a { na } else { nb };
                    let pos = |i: usize| text.find(&phrase(i, count_of(i))).unwrap();
                    assert!(pos(first) < pos(second), "{a},{b} {na},{nb}: order in {text}");
                }
            }
        }
    }

    #[test]
    fn every_reason_is_named_and_why_nothing_names_the_largest() {
        let all: Vec<(usize, u64)> = (0..7).map(|i| (i, (i + 1) as u64)).collect();
        let text = left_out(28, &all).text();
        for i in 0..7 {
            assert!(text.contains(&format!("{} {}", frames_word((i + 1) as u64), WHEN[i])), "reason {i} missing in {text}");
        }
        // why_nothing names the largest reason's why, and the fixed word when there is none.
        for i in 0..7 {
            assert_eq!(left_out(3, &[(i, 3)]).why_nothing(), WHY[i]);
        }
        assert_eq!(left_out(3, &[(0, 1), (1, 2)]).why_nothing(), WHY[1], "the larger count wins");
        assert_eq!(left_out(0, &[]).why_nothing(), "the object was not found");
    }
}
