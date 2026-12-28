//! What the merged model and the mesh were made from, and what follows from it: a change of their
//! passes drops them (with a message and an undo step), and while nothing but the mesh is shown,
//! meshing and point export take again what the mesh was made from.

use serde::{Deserialize, Serialize};

use crate::app::ScanCraftApp;
use crate::model::{CleanTarget, Tool};

/// How the input of a mesh was chosen.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MadeFrom {
    /// The passes that were shown, as they lay.
    ShownPasses,
    /// The passes included in Merge, by their Merge weights (Make Solid).
    IncludedPasses,
    MergedModel,
}

/// What a mesh was made from.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct MeshSource {
    pub from: MadeFrom,
    /// The passes that went in (for the merged model: those it was merged from).
    pub passes: Vec<u32>,
}

/// Where a project file keeps the mesh's [`MeshSource`] (in its free-form `settings`). The passes
/// are also in the mesh's output record: when those differ, an older version has written another
/// mesh since and the entry says nothing about it.
const SOURCE_FIELD: &str = "mesh_source";

impl MeshSource {
    pub fn save(source: Option<&MeshSource>, settings: &mut serde_json::Value) {
        if let (Some(s), Some(map)) = (source, settings.as_object_mut()) {
            map.insert(SOURCE_FIELD.into(), serde_json::json!(s));
        }
    }

    pub fn saved(settings: &serde_json::Value) -> Option<MeshSource> {
        settings.get(SOURCE_FIELD).and_then(|v| MeshSource::deserialize(v).ok())
    }

    /// Takes the source out of `settings` when it is not that of the mesh with these `passes`.
    pub fn check(settings: &mut serde_json::Value, passes: Option<&[u32]>) {
        if Self::saved(settings).is_none_or(|s| passes != Some(&s.passes[..])) {
            if let Some(map) = settings.as_object_mut() {
                map.remove(SOURCE_FIELD);
            }
        }
    }
}

/// Whether the merged model was cleaned, also in the project file's `settings` (only when it was).
const MERGED_CLEANED_FIELD: &str = "merged_cleaned";

pub fn save_merged_cleaned(cleaned: bool, settings: &mut serde_json::Value) {
    if let Some(map) = settings.as_object_mut().filter(|_| cleaned) {
        map.insert(MERGED_CLEANED_FIELD.into(), true.into());
    }
}

pub fn merged_was_cleaned(settings: &serde_json::Value) -> bool {
    settings.get(MERGED_CLEANED_FIELD).and_then(serde_json::Value::as_bool).unwrap_or(false)
}

/// "Pass 1", "Pass 1 and Pass 2", "Pass 1, Pass 2 and Pass 3".
fn listed(names: &[&str]) -> String {
    match names {
        [] => String::new(),
        [one] => one.to_string(),
        [first @ .., last] => format!("{} and {last}", first.join(", ")),
    }
}

/// "Pass 1, Pass 2" up to three names, else "Pass 1, Pass 2 and 3 more".
fn few(names: &[&str]) -> String {
    match names.len() {
        0..=3 => names.join(", "),
        n => format!("{} and {} more", names[..2].join(", "), n - 2),
    }
}

impl ScanCraftApp {
    // ------------------------------------------------------------------ stale results

    /// Drops the merged model and the mesh if they were made from what changed, with a message;
    /// the caller has recorded the step that brings them back. `changed` gets the passes a result
    /// was made from and whether it took them as Merge does (included passes, by weight). A result
    /// that does not say what it was made from counts as changed.
    fn drop_results(&mut self, reason: &str, changed: impl Fn(&[u32], bool) -> bool) -> bool {
        let merged = self.merged.as_ref().is_some_and(|m| m.passes.is_empty() || changed(&m.passes, true));
        let mesh = self.mesh.as_ref().is_some_and(|m| m.source.as_ref().is_none_or(|s| changed(&s.passes, s.from != MadeFrom::ShownPasses)));
        let unread = self.outdate_unread(|passes| passes.is_empty() || changed(passes, true), |s| s.is_none_or(|s| changed(&s.passes, s.from != MadeFrom::ShownPasses)));
        let dropped = (merged || mesh) && self.invalidate(reason, merged, mesh);
        self.say_unread_outdated(reason, &unread, dropped);
        dropped || !unread.is_empty()
    }

    /// The same for the merged model and the mesh a save keeps because they could not be read
    /// (`crate::app::unread`): takes out those that `merged` (given the passes it was made from) or
    /// `mesh` (given its source) calls outdated, and returns their names.
    pub(crate) fn outdate_unread(&mut self, merged: impl Fn(&[u32]) -> bool, mesh: impl Fn(Option<&MeshSource>) -> bool) -> Vec<&'static str> {
        let unread = &mut self.project.unread;
        let mut gone = Vec::new();
        unread.outputs.retain(|o| {
            let (outdated, name) = if o.kind == "mesh" { (mesh(unread.mesh_source.as_ref()), "mesh") } else { (merged(&o.passes), "merged model") };
            if outdated && !gone.contains(&name) {
                gone.push(name);
            }
            !outdated
        });
        gone
    }

    /// Says that `names` ([`outdate_unread`](Self::outdate_unread)) no longer match; `more`: after the
    /// message about the results deleted for the same reason.
    pub(crate) fn say_unread_outdated(&mut self, reason: &str, names: &[&str], more: bool) {
        if names.is_empty() {
            return;
        }
        let (matches, them) = if names.len() == 1 { ("matches", "it") } else { ("match", "them") };
        let text = format!("he {} that could not be read no longer {matches}. Saving leaves {them} out, Undo keeps {them}.", names.join(" and "));
        match self.current_toast().filter(|_| more).map(str::to_owned) {
            Some(first) => self.show_toast(format!("{first}\nT{text}")),
            None => self.show_toast(format!("{reason}: t{text}")),
        }
    }

    /// The passes `ids` have other points now, or are gone.
    pub(crate) fn passes_changed(&mut self, ids: &[u32], reason: &str) -> bool {
        self.close_tools_on_changed_passes(ids);
        self.drop_results(reason, |passes, _| ids.iter().any(|id| passes.contains(id)))
    }

    /// The tools that hold a copy of a changed pass's points close before the results go: their
    /// picks and previews were made on the old points, and applying them would write the old
    /// points back. Not in `drop_results`: Include in Merge and weight changes go through it
    /// and must close nothing.
    fn close_tools_on_changed_passes(&mut self, ids: &[u32]) {
        let placed_changed = ids.iter().any(|id| self.passes.iter().any(|p| p.id == *id && p.meta.alignment.is_placed()));
        // AI Object: the found object and its marks are a copy of the pass's old points.
        if self.ai_picking.as_ref().is_some_and(|a| ids.contains(&a.pass)) {
            self.drop_ai_picking();
            if self.tool == Some(Tool::AiSegment) {
                self.tool = None;
            }
        }
        // Isolate Object: the same for its target pass.
        if self.object_picking.as_ref().is_some_and(|o| matches!(o.target, CleanTarget::Pass(id) if ids.contains(&id))) {
            self.object_picking = None;
            if self.tool == Some(Tool::IsolateObject) {
                self.tool = None;
            }
        }
        // Datums: the picked plane, axis or point belonged to the old points.
        self.datum_picking = None;
        if self.tool == Some(Tool::Datums) {
            self.tool = None;
        }
        // Point Pairs: the pass and the model it is placed against are copies of the old points.
        if self.picking.as_ref().is_some_and(|p| ids.contains(&p.pass) || placed_changed) {
            self.picking = None;
            if matches!(self.tool, Some(Tool::PointPairs(_))) {
                self.tool = None;
            }
        }
        // Make Solid: the card stays open and reads the points again on the next click.
        self.solid_picking = None;
        // Plane Cut holds a copy of a changed pass's points: the table is looked for again.
        self.plane_cut_points_replaced(ids);
        // The hand tools and the alignment preview: the rule `delete_pass` uses.
        if self.hand.as_ref().is_some_and(|h| ids.contains(&h.pass) || h.onto.is_some_and(|o| ids.contains(&o)) || placed_changed) {
            self.end_hand();
        }
        if self.align_preview.as_ref().is_some_and(|a| ids.contains(&a.pass) || placed_changed) {
            self.align_preview = None;
        }
        // A proposal for several passes is no longer complete.
        self.poses_preview = None;
        self.orient_preview = None;
    }

    /// Plane Cut holds a copy of a replaced pass's points (the sample, the surface and the
    /// counts were made on the old ones): the table is looked for again.
    /// `follow_plane_cut_targets` starts the job once `plane_cut_started` no longer matches,
    /// and `points_stale` keeps `start_plane_cut_with` from returning early while the shown
    /// targets are unchanged. Apply waits on "Finding the table…" until the fresh counts
    /// arrive; a plane the user placed is kept by `plane_cut_ready`. Every wholesale
    /// replacement of a shown pass's points calls this — `passes_changed`, and the
    /// auto-turntable switch that restarts a capture without its handheld points. Points only
    /// *grown* by a running capture append to the layer and invalidate nothing, so a capture
    /// does not set the searches running back to back (see `plane_cut_ready`).
    pub(crate) fn plane_cut_points_replaced(&mut self, ids: &[u32]) {
        let hit = self
            .plane_cut_started
            .as_ref()
            .is_some_and(|targets| targets.iter().any(|t| matches!(t, CleanTarget::Pass(id) if ids.contains(id))))
            || self.plane_cut.as_ref().is_some_and(|s| s.shown.iter().any(|t| matches!(t, CleanTarget::Pass(id) if ids.contains(id))));
        if hit {
            self.plane_cut_started = None;
            if let Some(s) = self.plane_cut.as_mut() {
                s.points_stale = true;
            }
        }
    }

    /// The frames of pass `id` are about to change (after the undo snapshot): what was made from
    /// them goes, and so does an object accepted for the whole pass. One message names both.
    pub(crate) fn frames_change(&mut self, id: u32) {
        // A check answer (or run) made on this pass's old frames goes with them.
        self.drop_stale_check_card(id);
        let accepted = self.passes.iter().any(|p| p.id == id && p.meta.object_set && p.edit.is_none());
        self.take_back_whole_pass_object(id);
        let taken_back = accepted.then(|| self.current_toast().map(str::to_owned)).flatten();
        let reason = format!("The frames of {} changed", self.pass_name(id));
        if self.passes_changed(&[id], &reason) {
            if let (Some(first), Some(second)) = (taken_back, self.current_toast().map(str::to_owned)) {
                self.show_toast(format!("{first}\n{second}"));
            }
        }
    }

    /// Takes pass `id` into Merge or leaves it out (undoable).
    pub fn set_included(&mut self, id: u32, included: bool) {
        let Some(at) = self.passes.iter().position(|p| p.id == id && p.meta.included != included) else { return };
        if self.refuse_edit() {
            return;
        }
        let name = self.passes[at].name.clone();
        self.record_step(&if included { format!("Include {name} in Merge") } else { format!("Leave {name} Out of Merge") });
        self.passes[at].meta.included = included;
        let _ = self.generation();
        // (Merge takes only placed passes: including another one changes nothing yet.)
        if self.passes[at].meta.alignment.is_placed() {
            let reason = format!("{name} was {}", if included { "included in Merge" } else { "left out of Merge" });
            self.drop_results(&reason, |passes, as_merge| as_merge && passes.contains(&id) != included);
        }
    }

    /// Sets pass `id`'s Merge weight (undoable; a drag of the slider is one step).
    pub fn set_weight(&mut self, id: u32, weight: f32) {
        let weight = weight.clamp(0.1, 10.0);
        let Some(at) = self.passes.iter().position(|p| p.id == id && p.meta.weight != weight) else { return };
        if self.refuse_edit() {
            return;
        }
        let name = self.passes[at].name.clone();
        let label = format!("Merge Weight of {name}");
        if self.history.can_redo() || self.history.undo_label() != Some(label.as_str()) {
            self.record_step(&label);
        }
        self.passes[at].meta.weight = weight;
        let _ = self.generation();
        self.drop_results(&format!("The Merge weight of {name} changed"), |passes, as_merge| as_merge && passes.contains(&id));
    }

    /// Says why the project cannot be edited now, if so.
    fn refuse_edit(&mut self) -> bool {
        let why = self.edit_blocked();
        if let Some(why) = why {
            self.say(crate::app::Tone::Warning, why);
        }
        why.is_some()
    }

    // ------------------------------------------------------------------ the input of the next result

    /// While no pass and no merged model is shown: the passes the mesh was made from, as far as
    /// they are known and still there. (Making the mesh hid every pass, also those that did not go in.)
    pub(crate) fn passes_of_the_mesh(&self) -> Option<Vec<u32>> {
        if self.passes.iter().any(|p| p.layer.visible) || self.merged.as_ref().is_some_and(|m| m.layer.visible) {
            return None;
        }
        let source = self.mesh.as_ref()?.source.as_ref()?;
        let from_merged = source.from == MadeFrom::MergedModel && self.merged.is_some();
        let there = !from_merged && self.passes.iter().any(|p| source.passes.contains(&p.id) && p.layer.len() > 0);
        there.then(|| source.passes.clone())
    }

    /// What a mesh made from the working cloud now comes from.
    pub(crate) fn working_mesh_source(&self) -> MeshSource {
        match &self.merged {
            Some(m) if self.working_is_merged() => MeshSource { from: MadeFrom::MergedModel, passes: m.passes.clone() },
            _ => MeshSource { from: MadeFrom::ShownPasses, passes: self.input_passes().filter(|p| p.layer.len() > 0).map(|p| p.id).collect() },
        }
    }

    /// What a mesh made by Make Solid now comes from (as `solid_input`).
    pub(crate) fn solid_mesh_source(&self) -> MeshSource {
        let passes: Vec<u32> = self.passes.iter().filter(|p| p.meta.included && p.meta.alignment.is_placed()).map(|p| p.id).collect();
        if passes.is_empty() { self.working_mesh_source() } else { MeshSource { from: MadeFrom::IncludedPasses, passes } }
    }

    /// The working cloud by name: "Merged model", or the passes that go in ("Pass 1, Pass 3").
    pub fn working_label(&self) -> String {
        if self.working_is_merged() {
            return self.working_source().to_owned();
        }
        let names: Vec<&str> = self.input_passes().filter(|p| p.layer.len() > 0).map(|p| p.name.as_str()).collect();
        if names.is_empty() { self.working_source().to_owned() } else { few(&names) }
    }

    /// The passes Make Solid takes, by name (`None`: no pass is placed, it takes the working cloud).
    /// A pass that is hidden while others are shown says so: the view then shows other data.
    pub fn solid_input_label(&self) -> Option<String> {
        let any_shown = self.passes.iter().any(|p| p.layer.visible);
        let names: Vec<String> = self
            .passes
            .iter()
            .filter(|p| p.meta.included && p.meta.alignment.is_placed())
            .map(|p| if any_shown && !p.layer.visible { format!("{} (hidden)", p.name) } else { p.name.clone() })
            .collect();
        (!names.is_empty()).then(|| few(&names.iter().map(String::as_str).collect::<Vec<_>>()))
    }

    /// The passes Make Solid leaves out and why ("Left out: Pass 2 (not aligned)"), and whether
    /// one of them is missing only because it is not aligned.
    pub fn solid_left_out(&self) -> Option<(String, bool)> {
        if !self.passes.iter().any(|p| p.meta.included && p.meta.alignment.is_placed()) {
            return None;
        }
        let out: Vec<(&str, bool)> =
            self.passes.iter().filter(|p| !p.meta.included || !p.meta.alignment.is_placed()).map(|p| (p.name.as_str(), p.meta.included)).collect();
        let list = |unaligned: bool| out.iter().filter(|o| o.1 == unaligned).map(|o| o.0).collect::<Vec<_>>();
        let part = |names: Vec<&str>, why: &str| (!names.is_empty()).then(|| format!("{} ({why})", few(&names)));
        let parts: Vec<String> = [part(list(true), "not aligned"), part(list(false), "left out of Merge")].into_iter().flatten().collect();
        (!parts.is_empty()).then(|| (format!("Left out: {}", parts.join(", ")), out.iter().any(|o| o.1)))
    }

    /// The passes `m` was made from, by name; one that is gone is a "deleted pass".
    pub fn merged_from(&self, m: &crate::model::MergedLayer) -> String {
        let name = |id: &u32| self.passes.iter().find(|p| p.id == *id).map_or("deleted pass", |p| p.name.as_str());
        m.passes.iter().map(name).collect::<Vec<_>>().join(", ")
    }

    /// Make Solid takes the passes, so what Clean deleted from the merged model comes back.
    pub fn solid_ignores_cleaning(&self) -> bool {
        self.merged.as_ref().is_some_and(|m| m.cleaned) && self.solid_input_label().is_some()
    }

    /// Whether the passes' listed markers belong to the working cloud: they are in the project's
    /// frame, which a pass that is not aligned is not in.
    pub fn working_has_pass_markers(&self) -> bool {
        self.working_is_merged() || self.input_passes().filter(|p| p.layer.len() > 0).all(|p| p.meta.alignment.is_placed())
    }

    /// Several passes go into the working cloud and some have no place in the project yet: what
    /// that means, for the cards that use it.
    pub fn working_warning(&self) -> Option<String> {
        if self.working_is_merged() {
            return None;
        }
        let input: Vec<_> = self.input_passes().filter(|p| p.layer.len() > 0).collect();
        let loose: Vec<&str> = input.iter().filter(|p| !p.meta.alignment.is_placed()).map(|p| p.name.as_str()).collect();
        if input.len() < 2 || loose.is_empty() {
            return None;
        }
        let are = if loose.len() == 1 { "is" } else { "are" };
        Some(format!("{} {are} not aligned: the passes are put together as they lie. Align them first, or show only one.", listed(&loose)))
    }
}
