//! The marker map of a pass (or a Global Marker library entry): marker positions in the pass /
//! world frame with observation counts and an "environment" / "on object" tag, JSON persistence,
//! and marker sets for aligning passes.

use crate::constellation::{register, MatchConfig, RigidMatch};
use glam::Vec3;
use serde::{Deserialize, Serialize};
use std::path::Path;
use std::sync::{Arc, Mutex};

/// Whether a marker moves with the object. Markers on blocks or the table around the object only
/// help tracking inside a pass (and same-position passes); after the object is flipped they no
/// longer match, so pass alignment must use `OnObject` markers only
/// (`docs/architecture/scan-sessions.md` section 3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum MarkerTag {
    #[default]
    Environment,
    OnObject,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MapMarker {
    /// Stable within one map.
    pub id: u32,
    /// World / pass frame, mm (+X right, +Y forward, +Z up of the pass's first frame).
    pub position: [f32; 3],
    /// Frames that contributed to the position.
    pub observations: u32,
    /// Mean estimated dot diameter, mm.
    #[serde(default)]
    pub diameter_mm: f32,
    #[serde(default)]
    pub tag: MarkerTag,
}

impl MapMarker {
    pub fn pos(&self) -> Vec3 {
        Vec3::from(self.position)
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MarkerMap {
    /// File format version.
    #[serde(default = "format_version")]
    pub version: u32,
    pub markers: Vec<MapMarker>,
    #[serde(default)]
    next_id: u32,
    /// Sightings held out of the running mean during a possible split.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    held: std::collections::BTreeMap<u32, u32>,
}

fn format_version() -> u32 {
    1
}

/// A map shared between the tracker (inside the pass pipeline) and the app.
pub type SharedMarkerMap = Arc<Mutex<MarkerMap>>;

impl MarkerMap {
    pub fn new() -> Self {
        Self { version: format_version(), markers: Vec::new(), next_id: 0, held: Default::default() }
    }

    pub fn len(&self) -> usize {
        self.markers.len()
    }

    pub fn is_empty(&self) -> bool {
        self.markers.is_empty()
    }

    pub fn positions(&self) -> Vec<Vec3> {
        self.markers.iter().map(MapMarker::pos).collect()
    }

    pub fn get(&self, id: u32) -> Option<&MapMarker> {
        self.markers.iter().find(|m| m.id == id)
    }

    /// Adds a marker with one observation and returns its id.
    pub fn add(&mut self, position: Vec3, diameter_mm: f32) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        self.markers.push(MapMarker { id, position: position.to_array(), observations: 1, diameter_mm, tag: MarkerTag::default() });
        id
    }

    pub(crate) fn hold_position(&mut self, index: usize) {
        let marker = &mut self.markers[index];
        if marker.observations < u32::MAX {
            marker.observations += 1;
            *self.held.entry(marker.id).or_default() += 1;
        }
    }

    /// Folds a new observation into marker `index` (running mean, capped weight so a long pass
    /// still follows slow corrections).
    pub fn observe(&mut self, index: usize, position: Vec3, diameter_mm: f32) {
        let m = &mut self.markers[index];
        let n = m.observations.saturating_sub(self.held.get(&m.id).copied().unwrap_or(0)).min(50) as f32;
        m.position = ((m.pos() * n + position) / (n + 1.0)).to_array();
        m.diameter_mm = (m.diameter_mm * n + diameter_mm) / (n + 1.0);
        m.observations += 1;
    }

    /// Makes one entry of two that are the same sticker: `keep_id` takes the mean position and
    /// diameter, weighted by the sightings that shaped each (as [`observe`](Self::observe) counts
    /// them), and the sum of the sightings; `drop_id` goes. The entry is on the object if either
    /// was. False, and nothing changes, for an unknown id or the same id twice.
    pub fn join(&mut self, keep_id: u32, drop_id: u32) -> bool {
        let at = |id: u32| self.markers.iter().position(|m| m.id == id);
        let (Some(k), Some(d)) = (at(keep_id), at(drop_id)) else { return false };
        if k == d {
            return false;
        }
        let held_of = |id: u32| self.held.get(&id).copied().unwrap_or(0);
        let (held_keep, held_drop) = (held_of(keep_id), held_of(drop_id));
        let dropped = self.markers[d].clone();
        let kept = &mut self.markers[k];
        let shaped = |m: &MapMarker, held: u32| m.observations.saturating_sub(held).max(1) as f32;
        let (a, b) = (shaped(kept, held_keep), shaped(&dropped, held_drop));
        kept.position = ((kept.pos() * a + dropped.pos() * b) / (a + b)).to_array();
        kept.diameter_mm = (kept.diameter_mm * a + dropped.diameter_mm * b) / (a + b);
        kept.observations = kept.observations.saturating_add(dropped.observations);
        if dropped.tag == MarkerTag::OnObject {
            kept.tag = MarkerTag::OnObject;
        }
        self.held.remove(&drop_id);
        if held_drop > 0 {
            self.held.insert(keep_id, held_keep.saturating_add(held_drop));
        }
        self.markers.remove(d);
        true
    }

    pub fn set_tag(&mut self, id: u32, tag: MarkerTag) -> bool {
        match self.markers.iter_mut().find(|m| m.id == id) {
            Some(m) => {
                m.tag = tag;
                true
            }
            None => false,
        }
    }

    pub fn set_all_tags(&mut self, tag: MarkerTag) {
        self.markers.iter_mut().for_each(|m| m.tag = tag);
    }

    /// Drops markers seen fewer than `min_observations` times (spurious detections).
    pub fn prune(&mut self, min_observations: u32) {
        self.markers.retain(|m| m.observations >= min_observations);
    }

    pub fn save_json(&self, path: &Path) -> std::io::Result<()> {
        let json = serde_json::to_string_pretty(self).map_err(std::io::Error::other)?;
        std::fs::write(path, json)
    }

    pub fn load_json(path: &Path) -> std::io::Result<Self> {
        let mut map: Self = serde_json::from_str(&std::fs::read_to_string(path)?).map_err(std::io::Error::other)?;
        map.continue_ids();
        Ok(map)
    }

    /// Makes ids of markers added later continue after every id in the map (after reading a map
    /// written by another program or by hand).
    pub fn continue_ids(&mut self) {
        self.next_id = self.markers.iter().map(|m| m.id + 1).max().unwrap_or(0).max(self.next_id);
    }

    /// Snapshot for pass alignment: positions in the pass frame plus tags.
    pub fn marker_set(&self) -> MarkerSet {
        MarkerSet { markers: self.markers.clone() }
    }
}

/// Which markers take part in a constellation alignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TagFilter {
    /// Markers rigidly attached to the object only: the right choice after the object moved.
    OnObject,
    /// Everything: valid while nothing moved (same-position passes).
    All,
}

/// The markers of one pass in that pass's frame. Owned by the pass; the alignment stage
/// registers sets of two passes with [`align_marker_sets`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MarkerSet {
    pub markers: Vec<MapMarker>,
}

impl MarkerSet {
    pub fn positions(&self, filter: TagFilter) -> Vec<Vec3> {
        self.filtered(filter).map(MapMarker::pos).collect()
    }

    pub fn filtered(&self, filter: TagFilter) -> impl Iterator<Item = &MapMarker> {
        self.markers.iter().filter(move |m| filter == TagFilter::All || m.tag == MarkerTag::OnObject)
    }
}

/// Rigid transform taking `source`'s pass frame into `target`'s (target <- source), from the
/// markers both observed. Returns the match with marker ids paired up, or `None` if fewer than
/// `min_inliers` markers agree. Uses triangle-signature matching, so no initial guess is needed.
pub fn align_marker_sets(source: &MarkerSet, target: &MarkerSet, filter: TagFilter, cfg: &MatchConfig) -> Option<MarkerSetAlignment> {
    let src: Vec<&MapMarker> = source.filtered(filter).collect();
    let tgt: Vec<&MapMarker> = target.filtered(filter).collect();
    let m = register(&src.iter().map(|m| m.pos()).collect::<Vec<_>>(), &tgt.iter().map(|m| m.pos()).collect::<Vec<_>>(), cfg, None)?;
    let id_pairs = m.pairs.iter().map(|&(s, t)| (src[s].id, tgt[t].id)).collect();
    Some(MarkerSetAlignment { id_pairs, matched: m })
}

#[derive(Debug, Clone, PartialEq)]
pub struct MarkerSetAlignment {
    /// (source marker id, target marker id).
    pub id_pairs: Vec<(u32, u32)>,
    pub matched: RigidMatch,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constellation::tests::{constellation, pose};
    use crate::constellation::rotation_delta;

    #[test]
    fn held_sightings_count_for_pruning_only() {
        let mut map = MarkerMap::new();
        map.add(Vec3::ZERO, 6.);
        for _ in 0..200 { map.hold_position(0); }
        map.prune(100);
        map.observe(0, Vec3::X, 6.);
        assert_eq!(map.markers[0].observations, 202);
        assert_eq!(map.markers[0].pos(), Vec3::X * 0.5);
    }

    #[test]
    fn join_weights_by_the_sightings_that_shaped_each_entry() {
        let mut map = MarkerMap::new();
        let (a, b, c) = (map.add(Vec3::ZERO, 6.0), map.add(Vec3::new(4.0, 0.0, 0.0), 5.0), map.add(Vec3::Y * 50.0, 6.0));
        // a: 3 sightings; b: 1 that shaped it and 8 held out of its mean.
        map.observe(0, Vec3::ZERO, 6.0);
        map.observe(0, Vec3::ZERO, 6.0);
        for _ in 0..8 {
            map.hold_position(1);
        }
        map.set_tag(b, MarkerTag::OnObject);
        let untouched = map.clone();
        assert!(!map.join(a, a) && !map.join(a, 99) && !map.join(99, a));
        assert_eq!(map, untouched, "a refused join changes nothing");

        assert!(map.join(a, b));
        assert_eq!((map.len(), map.get(b), map.get(c)), (2, None, untouched.get(c)));
        let m = map.get(a).unwrap().clone();
        assert!((m.pos() - Vec3::X).length() < 1e-6, "3 : 1, not 3 : 9: {:?}", m.position);
        assert!((m.diameter_mm - 5.75).abs() < 1e-6);
        assert_eq!((m.observations, m.tag), (12, MarkerTag::OnObject));
        assert_eq!(map.held, [(a, 8)].into(), "the held count moves with the sightings");
        // The next sighting weighs in against the four that shaped the position.
        map.observe(0, Vec3::X * 6.0, 5.75);
        assert!((map.get(a).unwrap().pos() - Vec3::X * 2.0).length() < 1e-6);
        assert_eq!(map.add(Vec3::Z, 6.0), 3, "ids go on after the dropped one");
    }

    #[test]
    fn json_round_trip_keeps_ids_and_tags() {
        let mut map = MarkerMap::new();
        for p in constellation(4, 6) {
            map.add(p, 6.0);
        }
        map.set_tag(2, MarkerTag::OnObject);
        let path = std::env::temp_dir().join(format!("scancraft-markers-test-{}.json", std::process::id()));
        map.save_json(&path).unwrap();
        let mut back = MarkerMap::load_json(&path).unwrap();
        std::fs::remove_file(&path).ok();
        assert_eq!(back.markers, map.markers);
        assert_eq!(back.get(2).unwrap().tag, MarkerTag::OnObject);
        assert_eq!(back.add(Vec3::ZERO, 6.0), 6, "new ids continue after loaded ones");
    }

    #[test]
    fn aligns_passes_on_object_markers_only() {
        // Pass A: object markers + environment markers. Object flipped for pass B: object markers
        // moved rigidly, environment markers stayed where they were.
        let object = constellation(10, 8);
        let env = constellation(20, 10);
        let flip = pose(2.5, 0.2, 0.4, Vec3::new(10.0, 40.0, -30.0)); // B frame <- A frame for the object
        let mut a = MarkerSet::default();
        let mut b = MarkerSet::default();
        let mk = |id: u32, p: Vec3, tag| MapMarker { id, position: p.to_array(), observations: 5, diameter_mm: 6.0, tag };
        for (i, p) in object.iter().enumerate() {
            a.markers.push(mk(i as u32, *p, MarkerTag::OnObject));
            b.markers.push(mk(100 + i as u32, flip.transform_point3(*p), MarkerTag::OnObject));
        }
        for (i, p) in env.iter().enumerate() {
            a.markers.push(mk(50 + i as u32, *p, MarkerTag::Environment));
            b.markers.push(mk(150 + i as u32, *p, MarkerTag::Environment));
        }
        let r = align_marker_sets(&a, &b, TagFilter::OnObject, &MatchConfig::default()).expect("aligned");
        assert_eq!(r.id_pairs.len(), 8);
        assert!(r.id_pairs.iter().all(|&(s, t)| t == s + 100));
        assert!(rotation_delta(&r.matched.transform, &flip) < 1e-3);
        assert!((r.matched.transform.translation - flip.translation).length() < 0.05);
    }
}
