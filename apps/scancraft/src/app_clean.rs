//! The Clean stage's removal preview in the app: which proposal the open tool wants, computing it
//! in the background when its settings or the shown passes change, and Apply (see
//! `crate::removal`).

use std::sync::Arc;
#[cfg(test)]
use std::time::{Duration, Instant};

use scancraft_driver::LightSource;

use crate::app::{Capture, ScanCraftApp, Tone};
use crate::isolation;
use crate::model::{CleanTarget, JobResult, Node, Stage, Tool};
use crate::removal::{self, Goes, Input, Proposal, Source, Spec};

/// Light sources that draw laser lines (their passes can carry strays behind the surface).
pub fn draws_laser_lines(light: LightSource) -> bool {
    matches!(light, LightSource::SingleLine | LightSource::CrossLines | LightSource::ParallelLines)
}

/// Whether Remove Strays' "Laser-line passes only" takes `p`: captured with laser lines, or an
/// imported scan (its mode is not known; laser scans from other software are imported too).
pub fn may_have_laser_strays(p: &crate::model::ScanPass) -> bool {
    p.is_fixed() || draws_laser_lines(p.meta.scan_config.light)
}

impl ScanCraftApp {
    /// The spec of a Clean tool with the current settings.
    pub fn tool_spec(&self, tool: Tool) -> Option<Spec> {
        let s = &self.settings;
        match tool {
            Tool::Outliers => Some(Spec::Outliers { k: s.sor_neighbors, sigma: s.sor_std_dev }),
            Tool::Strays => Some(Spec::Strays),
            Tool::Crop => Some(Spec::Crop { min: s.crop_min, max: s.crop_max }),
            Tool::Downsample => Some(Spec::Downsample { voxel_mm: s.voxel_mm }),
            Tool::SelectPoints => self.select.as_ref().map(|s| s.spec()),
            _ => None,
        }
    }

    /// What the view should preview now: the open Clean tool's removal, or in Clean with no tool
    /// open what the automatic isolation leaves out of the passes whose object is not set.
    pub fn wanted_spec(&self) -> Option<Spec> {
        if self.capture != Capture::Idle {
            return None;
        }
        match self.tool {
            Some(t) => self.tool_spec(t),
            None if self.stage == Stage::Clean && !self.settings.whole_scene => {
                self.passes.iter().any(|p| p.layer.visible && p.layer.len() > 0 && !p.meta.object_set).then_some(Spec::AutoIsolation)
            }
            None => None,
        }
    }

    /// The targets `spec` works on, read now (cheap clones of the sources).
    pub(crate) fn proposal_inputs(&self, spec: &Spec) -> Vec<Input> {
        let laser_only = self.settings.strays_laser_only;
        self.clean_targets()
            .into_iter()
            .filter_map(|t| match t {
                CleanTarget::Pass(id) => {
                    let p = self.passes.iter().find(|p| p.id == id)?;
                    if matches!(spec, Spec::AutoIsolation) && p.meta.object_set {
                        return None;
                    }
                    let skip = (matches!(spec, Spec::Strays) && laser_only && !may_have_laser_strays(p)).then_some("not scanned with laser lines");
                    Some(Input {
                        target: t,
                        name: p.name.clone(),
                        source: Source::Pass { source: p.source(), transform: p.meta.transform, mask: p.mask.clone() },
                        generation: p.layer.generation,
                        len: p.layer.len(),
                        skip,
                    })
                }
                CleanTarget::Merged => {
                    if matches!(spec, Spec::AutoIsolation) {
                        return None;
                    }
                    let m = self.merged.as_ref()?;
                    Some(Input { target: t, name: "Merged model".into(), source: Source::Merged(Arc::clone(&m.layer.cloud)), generation: m.layer.generation, len: m.layer.len(), skip: None })
                }
            })
            .collect()
    }

    /// Keeps the preview in step with the open tool, its settings and the shown passes: takes a
    /// finished proposal, and starts the next one when the wanted one differs from what is shown
    /// (one at a time; a newer wish waits until the running one is in). Called every frame.
    pub fn refresh_proposal(&mut self) {
        let Some(spec) = self.wanted_spec() else {
            self.proposal = None;
            self.proposal_job = None;
            return;
        };
        if let Some((_, rx)) = &self.proposal_job {
            match rx.try_recv() {
                Ok(result) => {
                    let key = self.proposal_job.take().map(|(k, _)| k).unwrap_or_default();
                    match result {
                        Ok(p) => {
                            self.show_proposal(p);
                            self.proposal_failed = None;
                        }
                        Err((e, marks)) => {
                            if let Some(marks) = marks {
                                self.show_proposal(marks);
                            }
                            self.say(Tone::Error, e.clone());
                            self.proposal_failed = Some((key, e));
                        }
                    }
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => return,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    // The job ended without an answer (a panic): not started again for this key.
                    if let Some((key, _)) = self.proposal_job.take() {
                        self.proposal_failed = Some((key, "The preview could not be computed".to_string()));
                    }
                }
            }
        }
        // Background jobs may hold the sources (a tracker being rebuilt): wait for them.
        if self.busy.is_some() {
            return;
        }
        let inputs = self.proposal_inputs(&spec);
        let key = removal::key(&spec, &inputs);
        if self.proposal.as_ref().is_some_and(|p| p.key == key) || self.proposal_failed.as_ref().is_some_and(|(k, _)| *k == key) {
            return;
        }
        if inputs.is_empty() {
            self.proposal = Some(Arc::new(Proposal { key, spec, parts: Vec::new(), skipped: Vec::new() }));
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        self.proposal_job = Some((key, rx));
        self.rt.spawn_blocking(move || {
            let _ = tx.send(removal::compute(spec.clone(), inputs.clone()).map_err(|e| (e, removal::refused_marks(spec, inputs))));
        });
    }

    fn show_proposal(&mut self, mut p: Proposal) {
        for part in &mut p.parts {
            part.generation = self.preview_generation() | 1 << 59;
        }
        self.proposal = Some(Arc::new(p));
    }

    /// The proposal to draw: the newest one of the wanted kind (it may be a step behind the
    /// settings while the next one is computed; its parts are only drawn for targets whose
    /// surface it was made for).
    pub fn shown_proposal(&self) -> Option<&Proposal> {
        let spec = self.wanted_spec()?;
        self.proposal.as_deref().filter(|p| p.spec.same_kind(&spec))
    }

    /// The preview layer to draw for `target` instead of its own, if the shown proposal has one
    /// made for its current surface: (generation, points).
    pub fn proposal_layer(&self, target: CleanTarget, generation: u64) -> Option<(u64, Arc<Vec<scancraft_render::GpuPoint>>)> {
        let part = self.shown_proposal()?.part(target)?;
        (part.made_for == generation).then(|| (part.generation, Arc::clone(&part.layer)))
    }

    /// The proposal for `spec` on what is shown now, if it is computed.
    pub fn current_proposal(&self, spec: &Spec) -> Option<Arc<Proposal>> {
        let key = removal::key(spec, &self.proposal_inputs(spec));
        self.proposal.clone().filter(|p| p.key == key)
    }

    /// A proposal is being computed, or the wanted one is not computed yet.
    pub fn proposal_pending(&self) -> bool {
        self.proposal_job.is_some() || self.wanted_spec().is_some_and(|s| self.current_proposal(&s).is_none() && self.proposal_failed.is_none())
    }

    /// Runs [`refresh_proposal`](Self::refresh_proposal) until the wanted proposal is in (tests
    /// and scripts).
    #[cfg(test)]
    pub fn wait_for_proposal(&mut self, limit: Duration) -> bool {
        let t0 = Instant::now();
        loop {
            self.refresh_proposal();
            if !self.proposal_pending() {
                return true;
            }
            if t0.elapsed() > limit {
                return false;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// The card's count line for the open tool: "Deletes 12.3 k of 94 k points", "Counting…"
    /// while it is computed.
    pub fn proposal_summary(&self, tool: Tool) -> Option<String> {
        let spec = self.tool_spec(tool)?;
        let key = removal::key(&spec, &self.proposal_inputs(&spec));
        match self.proposal.as_ref().filter(|p| p.key == key) {
            Some(p) => Some(p.summary()),
            None => Some(self.proposal_failed.as_ref().filter(|(k, _)| *k == key).map_or_else(|| "Counting…".to_string(), |(_, e)| e.clone())),
        }
    }

    /// Why the card's Apply is off: the computed preview changes nothing (`None` while it is
    /// counted: Apply then computes it itself).
    pub fn proposal_apply_blocked(&self, tool: Tool) -> Option<&'static str> {
        let spec = self.tool_spec(tool)?;
        // Select Points: no marks means nothing to work on (or, with Delete + Everything else,
        // nothing to keep) — said whether or not the preview is counted yet.
        if let Spec::Select { marks } = &spec {
            let any = marks.entries.iter().any(|(_, bits)| bits.iter().any(|b| *b != 0));
            if !any {
                return Some(if marks.action == crate::removal::SelectAction::Delete && marks.goes == Goes::EverythingElse {
                    "Nothing marked to keep: mark the points that stay"
                } else {
                    "No points marked"
                });
            }
        }
        // A refused preview (a repair that does not hold) blocks Apply; the card shows its sentence.
        let key = removal::key(&spec, &self.proposal_inputs(&spec));
        if self.proposal_failed.as_ref().is_some_and(|(k, _)| *k == key) {
            return Some("The preview was refused: see the message in the card");
        }
        let p = self.current_proposal(&spec)?;
        (!p.parts.iter().any(|part| part.changes())).then_some(match &spec {
            Spec::Downsample { .. } => "Nothing to merge at this voxel size",
            Spec::Crop { .. } => "Nothing is outside the box",
            Spec::Strays => "No strays found",
            Spec::Select { marks } => match marks.action {
                crate::removal::SelectAction::Delete => "No points marked",
                crate::removal::SelectAction::Fill => "No gap inside the marks",
                _ => "Nothing moves at these settings",
            },
            _ => "Nothing to delete at these settings",
        })
    }

    /// Apply for a proposal tool: puts in place exactly what the preview shows (computing it in
    /// the job when it is not in yet), as one undo step.
    pub(crate) fn apply_proposal(&mut self, spec: Spec) {
        let decides_object = spec.decides_object();
        self.apply_proposal_inner(spec, None, decides_object);
    }

    /// [`apply_proposal`] for one target (`only`) and whether the result decides the object.
    fn apply_proposal_inner(&mut self, spec: Spec, only: Option<CleanTarget>, decides_object: bool) {
        if self.clean_targets().is_empty() {
            self.say(Tone::Warning, "Nothing shown to clean: show the passes to work on");
            return;
        }
        let current = self.current_proposal(&spec);
        let mut inputs = if current.is_some() { Vec::new() } else { self.proposal_inputs(&spec) };
        if let Some(t) = only {
            inputs.retain(|i| i.target == t);
        }
        let (label, undo_label, _) = spec.labels();
        self.spawn_undoable(label, undo_label, move || {
            let proposal = match current {
                Some(p) => p,
                None => match removal::compute(spec, inputs) {
                    Ok(p) => Arc::new(p),
                    Err(e) => return JobResult::Failed(e),
                },
            };
            match removal::apply_result_for(&proposal, only) {
                Ok((passes, merged, message)) => JobResult::Cleaned { passes, merged, message, decides_object },
                Err(why) => JobResult::NoChange(why),
            }
        });
    }

    /// The pass whose automatic object choice Clean is showing and that has no object set yet:
    /// the selected pass when it is one of them, else the first. `None` while no automatic
    /// isolation preview is shown (another Clean tool is open, or there is nothing to isolate).
    pub fn auto_isolation_pass(&self) -> Option<u32> {
        let preview = self.shown_proposal().filter(|p| p.spec == Spec::AutoIsolation)?;
        let candidates: Vec<u32> = self.passes.iter().filter(|p| p.layer.visible && p.layer.len() > 0 && !p.meta.object_set).map(|p| p.id).collect();
        let id = match self.selection {
            Some(Node::Pass(id)) if candidates.contains(&id) => id,
            _ => *candidates.first()?,
        };
        preview.part(CleanTarget::Pass(id)).map(|_| id)
    }

    /// Accept: the automatic object choice shown for `id` becomes the pass's object. What the
    /// preview leaves out is deleted, and the pass counts as set (`PassMeta::object_set`), so
    /// Merge, Align and Make Solid take it as it is from now on. One undo step.
    pub fn accept_auto_isolation(&mut self, id: u32) {
        if let Some(why) = self.edit_blocked() {
            self.say(Tone::Warning, why);
            return;
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id && !p.meta.object_set) else { return };
        let name = p.name.clone();
        // When the automatic choice keeps every point there is nothing to delete: only record it.
        let removes = self
            .shown_proposal()
            .filter(|p| p.spec == Spec::AutoIsolation)
            .and_then(|p| p.part(CleanTarget::Pass(id)))
            .is_some_and(|part| part.changes());
        if !removes {
            self.record_step("Accept Object");
            self.mark_object_set(&[id]);
            // Setting the object is a project change (it is saved with the pass): the close and
            // quit questions must be able to ask about it.
            let _ = self.generation();
            self.say(Tone::Success, format!("{name}: object accepted · Merge takes the whole pass as it is"));
            return;
        }
        self.apply_proposal_inner(Spec::AutoIsolation, Some(CleanTarget::Pass(id)), true);
    }

    /// The shown passes whose automatic isolation is not sure (it leaves points out, or keeps the
    /// whole pass because a doubtful plane would have taken most of it): (id, name, why). Read
    /// from the cached masks only (what Clean's preview computed).
    pub fn unsure_isolations(&self) -> Vec<(u32, String, scancraft_fusion::Unsure)> {
        self.passes
            .iter()
            .filter(|p| p.layer.visible && p.layer.len() > 0 && !p.meta.object_set)
            .filter_map(|p| {
                let m = isolation::cached_matching(&p.mask)?;
                (!m.fallback).then_some(()).and(m.unsure).map(|u| (p.id, p.name.clone(), u))
            })
            .collect()
    }

    /// The pill over the Clean view while the automatic isolation's preview shows: what Merge
    /// will leave out (or that it takes the whole pass), and whether any shown pass's choice is
    /// not sure (second value: it is).
    pub fn auto_isolation_pill(&self) -> Option<(String, bool)> {
        let preview = self.shown_proposal().filter(|p| p.spec == Spec::AutoIsolation)?;
        let removed = preview.removed();
        let unsure = self.unsure_isolations();
        if removed == 0 && unsure.is_empty() {
            return None;
        }
        // A pass whose choice is not sure keeps the normal colours (removal.rs): saying "Red"
        // then would point at points that are not red.
        let tinted = preview.parts.iter().any(|part| part.changes() && !part.unsure);
        let text = if removed > 0 && tinted {
            format!("Red: Merge will leave these out · {} points", crate::model::thousands(removed))
        } else if removed > 0 {
            format!("Merge will leave these out · {} points, not tinted: the choice is not sure", crate::model::thousands(removed))
        } else {
            "Merge takes the whole pass".to_string()
        };
        Some(match unsure.as_slice() {
            [] => (text, false),
            [(_, name, _)] => (format!("{text} · not sure for {name}"), true),
            more => (format!("{text} · not sure for {} passes", more.len()), true),
        })
    }

    /// Keep Whole Pass: the user says pass `id` holds only the object. Its own points become its
    /// cleaned surface and the object is set (`PassMeta::object_set`), so Align, Merge and Make
    /// Solid take every point (one undo step; it is saved with the project like any set object).
    pub fn keep_whole_pass(&mut self, id: u32) {
        if let Some(why) = self.edit_blocked() {
            self.say(Tone::Warning, why);
            return;
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id) else { return };
        if p.meta.object_set {
            return;
        }
        let (source, name) = (p.source(), p.name.clone());
        self.spawn_undoable("Keeping the pass", "Keep Whole Pass", move || match source.editable() {
            Ok(own) => {
                let message = format!("{name}: kept whole, {} points. Merge takes it as it is", crate::model::thousands(own.len()));
                JobResult::Cleaned { passes: vec![(id, own)], merged: None, message, decides_object: true }
            }
            Err(e) => JobResult::Failed(e),
        });
    }

    /// Drags a Crop Box face: the `max` (else min) face of `axis` moves by `mm`, the box staying at
    /// least 1 mm deep.
    pub fn move_crop_face(&mut self, axis: usize, max: bool, mm: f32) {
        let s = &mut self.settings;
        // No upper limit here: a box from the shown points may lie beyond the card's ±2000 mm.
        if max {
            s.crop_max[axis] = (s.crop_max[axis] + mm).max(s.crop_min[axis] + 1.0);
        } else {
            s.crop_min[axis] = (s.crop_min[axis] + mm).min(s.crop_max[axis] - 1.0);
        }
    }

    /// Why Remove Strays cannot run: nothing shown, only the merged model shown, or (laser-line
    /// passes only) no shown pass scanned with laser lines.
    pub fn strays_blocked(&self) -> Option<&'static str> {
        if !self.has_geometry() {
            return Some("No points to work on: scan or import first");
        }
        let shown: Vec<&crate::model::ScanPass> = self.passes.iter().filter(|p| p.layer.visible && p.layer.len() > 0).collect();
        if shown.is_empty() {
            return Some(if self.clean_len() > 0 { "Works on passes: show the passes to clean" } else { "Nothing shown: show the passes to clean" });
        }
        if self.settings.strays_laser_only && !shown.iter().any(|p| may_have_laser_strays(p)) {
            return Some("No shown pass was scanned with laser lines: turn off Laser-line passes only");
        }
        None
    }

    /// The point pitch Merge resamples to (the finest of the included, placed captured passes;
    /// the default scan setting when there are only imported scans).
    pub fn merge_pitch_mm(&self) -> f32 {
        self.passes
            .iter()
            .filter(|p| p.meta.included && p.meta.alignment.is_placed() && !p.is_fixed())
            .map(|p| p.meta.scan_config.accuracy.point_pitch_mm())
            .reduce(f32::min)
            .unwrap_or_else(|| scancraft_driver::ScanConfig::default().accuracy.point_pitch_mm())
    }

    /// Downsample's warning: a voxel coarser than Merge's pitch only flattens relief (Merge
    /// resamples anyway).
    pub fn downsample_warning(&self) -> Option<String> {
        let pitch = self.merge_pitch_mm();
        (self.settings.voxel_mm > pitch + 1e-4).then(|| format!("Coarser than Merge's {pitch:.1} mm pitch: flattens relief. Merge resamples anyway; use this only to make a file smaller."))
    }
}
