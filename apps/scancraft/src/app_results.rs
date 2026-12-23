//! What the mesh was made from: while nothing but the mesh is shown, meshing and point export take
//! the same again.

use serde::{Deserialize, Serialize};

use crate::app::ScanCraftApp;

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

/// "Pass 1", "Pass 1 and Pass 2", "Pass 1, Pass 2 and Pass 3".
fn listed(names: &[&str]) -> String {
    match names {
        [] => String::new(),
        [one] => one.to_string(),
        [first @ .., last] => format!("{} and {last}", first.join(", ")),
    }
}

impl ScanCraftApp {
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
        match names.len() {
            0 => self.working_source().to_owned(),
            1..=3 => names.join(", "),
            n => format!("{} and {} more", names[..2].join(", "), n - 2),
        }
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
