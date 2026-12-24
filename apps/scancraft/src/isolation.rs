//! Object isolation: which of a pass's fused surfels belong to the scanned object, as opposed to
//! the table it stood on, marker blocks and detached fragments (`scancraft_fusion::segment`).
//!
//! Alignment, refinement and merging work on the object only unless the user asks for the whole
//! scene. A pass's isolation is computed the first time it is needed and cached with a
//! fingerprint of the surfels it was made for, so a pass that gains or loses frames is isolated
//! again while an unchanged one is not.
//!
//! A pass cut by Plane Cut keeps its cut with the cache ([`MaskSlot::table`]): its table is then
//! known, and the object is chosen among the pieces that stood on it
//! (`scancraft_fusion::segment_on_table`) instead of searching for a table again.
//!
//! The choice can be marked unsure ([`ObjectMask::unsure`]: the plane taken for a table may be a
//! face of the part, or another piece was nearly as good): Clean shows it (the pill over the view,
//! the "Object" row, a Keep Whole Pass button) before Merge uses the mask.
//!
//! A pass whose object the user has set in Clean (Plane Cut with its isolation, Isolate Object,
//! AI Segment, Crop: [`MaskSlot::object_set`]) is not isolated again: every surfel is the object,
//! so Align, Merge and Make Solid take the pass as the user left it.

use std::collections::HashMap;
use std::hash::{Hash, Hasher};
use std::sync::{Arc, LockResult, Mutex, MutexGuard, TryLockResult};

use glam::Vec3;
use scancraft_align::{Oriented, PassCloud, Plane};
use scancraft_core::{Point3D, PointCloud};
use scancraft_fusion::{segment_object_checked, segment_on_table_with_margin, KnownTable, SegmentConfig, SegmentLabel, Seeds, Segmentation, Unsure};
use scancraft_render::GpuPoint;

/// Below this many object points the isolation is taken to have failed and the whole scene is
/// used.
const MIN_OBJECT_POINTS: usize = 200;
/// ...and below this share of the pass.
const MIN_OBJECT_SHARE: f32 = 0.05;

/// The object part of one pass, for one content of its fused model.
#[derive(Debug, Clone, PartialEq)]
pub struct ObjectMask {
    /// [`fingerprint`] of the surfels it was computed for.
    pub key: u64,
    /// Per surfel: part of the object.
    pub object: Vec<bool>,
    /// The table the object stood on, normal towards the object (pass frame).
    pub support: Option<Plane>,
    /// Surfels kept as object.
    pub kept: usize,
    /// No object could be told apart: every surfel is kept.
    pub fallback: bool,
    /// Set when the automatic choice may be wrong: the plane taken for a table may be a face of
    /// the part, or another piece was nearly as good a choice (`scancraft_fusion::Unsure`). Clean
    /// says so before Merge uses the mask. Never set for a pass cut by Plane Cut (its choice has
    /// its own margin, [`UNSURE_MARGIN`]) or for a pass whose object the user set.
    pub unsure: Option<Unsure>,
    /// Identity of the captured pass's keyframes and table cut when computed (`None` for fixed or
    /// edited surfaces, or v3 files). Lets a reopened captured pass reuse or transfer labels across
    /// tiny floating-point rebuild differences instead of segmenting again.
    pub kf_key: Option<u64>,
    /// Positions corresponding to `object` (saved when `kf_key` is set) so differing surfel counts
    /// can transfer labels by nearest neighbour within one fusion voxel.
    pub positions: Option<Vec<[f32; 3]>>,
}

impl ObjectMask {
    /// Keeps everything (nothing to tell apart).
    pub fn everything(key: u64, len: usize) -> Self {
        ObjectMask { key, object: vec![true; len], support: None, kept: len, fallback: true, unsure: None, kf_key: None, positions: None }
    }

    /// The choice itself is in doubt (Clean then shows it in the normal colours and says "not
    /// sure"). A raised plate that is kept is no doubt about what goes: the desk round it does, only
    /// the plate may go as well, and its note says how. Where even the desk could not be confirmed the
    /// pass is whole, and that is a doubt.
    pub fn doubtful(&self) -> bool {
        self.unsure.is_some_and(|u| u != Unsure::RaisedPlate || self.kept == self.object.len())
    }

    /// The items whose surfel is part of the object (`items` in surfel order).
    pub fn keep<T>(&self, items: impl IntoIterator<Item = T>) -> Vec<T> {
        items.into_iter().zip(&self.object).filter(|(_, o)| **o).map(|(t, _)| t).collect()
    }

    /// The pass with only its object surfels, and its table as the support plane.
    pub fn apply(&self, cloud: PassCloud) -> PassCloud {
        let PassCloud { points, views, .. } = cloud;
        PassCloud { points: self.keep(points), views, support: self.support }
    }
}

/// Saved object labels: "SCOB", format version, then the mask (see [`ObjectMask::to_bytes`]).
const MASK_MAGIC: &[u8; 4] = b"SCOB";
/// Version 2 adds the unsure state. Masks of version 1 were made by the isolation that cut passes
/// holding only the part (plates, domes, cylinders): they are not read, so such a pass is
/// isolated again by the current rules. Version 3: what "unsure" and "kept whole" mean changed
/// (a bare table is no longer unsure, an unsure plane that would cut most of a pass keeps the
/// whole pass), so masks of version 2 are computed again.
/// Version 4 adds optional captured-pass `kf_key` and surfel positions (12 bytes each) for
/// nearest-neighbour label transfer across rebuilds. Version 5 stores those positions quantised (3 x u16 inside the bounding box, 6
/// bytes each, the step is at most the box's extent / 65535, i.e. 0.006 mm on a 400 mm part).
/// Versions 6 (without positions) and 7 (with them) have the layouts of 4 and 5. The automatic
/// choice changed (the clear-table route: whole plates, no clutter, a raised plate is named), so
/// masks of versions 3 to 5 hold the old rule's answer and are not read: the pass is isolated
/// again when it is opened. An object the user set has no use for a mask ([`MaskSlot::object_set`]).
const MASK_VERSION_PLAIN: u32 = 6;
const MASK_VERSION: u32 = 7;

impl ObjectMask {
    /// The mask as stored in a project (`pass-<id>/object.bin`): magic, version, fingerprint,
    /// point count, fallback flag, table plane (flag, normal, d), unsure state (0 none, 1 plate
    /// edge, 2 only the plane, 3 close call, 4 lying flat, 5 raised plate,
    /// 6 bare table, 7 joined), then one bit per surfel.
    pub fn to_bytes(&self) -> Vec<u8> {
        let quantised = self.kf_key.and_then(|_| self.positions.as_deref().filter(|p| p.len() == self.object.len()).and_then(quantise_positions));
        let extra = match (self.kf_key, &quantised) {
            (Some(_), Some(q)) => 17 + 24 + q.codes.len() * 6,
            (Some(_), None) => 17,
            (None, _) => 1,
        };
        let version = if quantised.is_some() { MASK_VERSION } else { MASK_VERSION_PLAIN };
        let mut b = Vec::with_capacity(43 + self.object.len().div_ceil(8) + extra);
        b.extend_from_slice(MASK_MAGIC);
        b.extend_from_slice(&version.to_le_bytes());
        b.extend_from_slice(&self.key.to_le_bytes());
        b.extend_from_slice(&(self.object.len() as u64).to_le_bytes());
        b.push(self.fallback as u8);
        match &self.support {
            Some(p) => {
                b.push(1);
                for v in p.normal.to_array().into_iter().chain([p.d]) {
                    b.extend_from_slice(&v.to_le_bytes());
                }
            }
            None => {
                b.push(0);
                b.extend_from_slice(&[0u8; 16]);
            }
        }
        b.push(match self.unsure {
            None => 0,
            Some(Unsure::PlateEdge) => 1,
            Some(Unsure::OnlyThePlane) => 2,
            Some(Unsure::CloseCall) => 3,
            Some(Unsure::LyingFlat) => 4,
            Some(Unsure::RaisedPlate) => 5,
            Some(Unsure::BareTable) => 6,
            Some(Unsure::Joined) => 7,
        });
        let mut byte = 0u8;
        for (i, o) in self.object.iter().enumerate() {
            if *o {
                byte |= 1 << (i % 8);
            }
            if i % 8 == 7 {
                b.push(byte);
                byte = 0;
            }
        }
        if self.object.len() % 8 != 0 {
            b.push(byte);
        }
        match self.kf_key {
            Some(kf_key) => {
                b.push(1);
                b.extend_from_slice(&kf_key.to_le_bytes());
                match &quantised {
                    Some(q) => {
                        b.extend_from_slice(&(q.codes.len() as u64).to_le_bytes());
                        for v in q.origin.into_iter().chain(q.step) {
                            b.extend_from_slice(&v.to_le_bytes());
                        }
                        for code in &q.codes {
                            for c in code {
                                b.extend_from_slice(&c.to_le_bytes());
                            }
                        }
                    }
                    None => b.extend_from_slice(&0u64.to_le_bytes()),
                }
            }
            None => b.push(0),
        }
        b
    }

    /// Reads [`to_bytes`](Self::to_bytes) (version 6 or 7); `None` for anything else (an older or
    /// damaged file is simply computed again).
    pub fn from_bytes(b: &[u8]) -> Option<Self> {
        let u32_at = |s: &[u8], i: usize| s.get(i..i + 4).map(|x| u32::from_le_bytes(x.try_into().unwrap()));
        let u64_at = |s: &[u8], i: usize| s.get(i..i + 8).map(|x| u64::from_le_bytes(x.try_into().unwrap()));
        let f32_at = |s: &[u8], i: usize| s.get(i..i + 4).map(|x| f32::from_le_bytes(x.try_into().unwrap()));
        if b.get(0..4)? != MASK_MAGIC {
            return None;
        }
        let version = u32_at(b, 4)?;
        if !matches!(version, MASK_VERSION_PLAIN | MASK_VERSION) {
            return None;
        }
        let key = u64_at(b, 8)?;
        let len = usize::try_from(u64_at(b, 16)?).ok()?;
        let fallback = *b.get(24)? != 0;
        let support = match *b.get(25)? {
            0 => None,
            _ => Some(Plane { normal: Vec3::new(f32_at(b, 26)?, f32_at(b, 30)?, f32_at(b, 34)?), d: f32_at(b, 38)? }),
        };
        let unsure = match *b.get(42)? {
            0 => None,
            1 => Some(Unsure::PlateEdge),
            2 => Some(Unsure::OnlyThePlane),
            3 => Some(Unsure::CloseCall),
            4 => Some(Unsure::LyingFlat),
            5 => Some(Unsure::RaisedPlate),
            6 => Some(Unsure::BareTable),
            7 => Some(Unsure::Joined),
            _ => return None,
        };
        let bit_bytes = len.div_ceil(8);
        let bits = b.get(43..43 + bit_bytes)?;
        let object: Vec<bool> = (0..len).map(|i| bits[i / 8] & (1 << (i % 8)) != 0).collect();
        let kept = object.iter().filter(|o| **o).count();
        let tail = &b[43 + bit_bytes..];
        let (kf_key, positions) = match *tail.first()? {
            0 => {
                if tail.len() != 1 {
                    return None;
                }
                (None, None)
            }
            1 => {
                let kf_key = u64_at(tail, 1)?;
                let pos_len = usize::try_from(u64_at(tail, 9)?).ok()?;
                let positions = if pos_len == 0 {
                    if tail.len() != 17 {
                        return None;
                    }
                    None
                } else if pos_len == len {
                    let expected_bytes = pos_len.checked_mul(6)?.checked_add(17 + 24)?;
                    if tail.len() != expected_bytes {
                        return None;
                    }
                    let origin = [f32_at(tail, 17)?, f32_at(tail, 21)?, f32_at(tail, 25)?];
                    let step = [f32_at(tail, 29)?, f32_at(tail, 33)?, f32_at(tail, 37)?];
                    if origin.iter().chain(&step).any(|v| !v.is_finite()) {
                        return None;
                    }
                    let u16_at = |i: usize| u16::from_le_bytes([tail[i], tail[i + 1]]);
                    let mut pts = Vec::with_capacity(pos_len);
                    for i in 0..pos_len {
                        let off = 41 + i * 6;
                        let c = [u16_at(off), u16_at(off + 2), u16_at(off + 4)];
                        pts.push([0, 1, 2].map(|a| origin[a] + c[a] as f32 * step[a]));
                    }
                    Some(pts)
                } else {
                    return None;
                };
                (Some(kf_key), positions)
            }
            _ => return None,
        };
        Some(ObjectMask { key, object, support, kept, fallback, unsure, kf_key, positions })
    }
}

/// Positions as `origin + code * step` per axis, codes in 0..=65535.
struct QuantisedPositions {
    origin: [f32; 3],
    step: [f32; 3],
    codes: Vec<[u16; 3]>,
}

/// `positions` quantised inside their bounding box; `None` when one is not finite or there are
/// none.
fn quantise_positions(positions: &[[f32; 3]]) -> Option<QuantisedPositions> {
    if positions.is_empty() || positions.iter().flatten().any(|v| !v.is_finite()) {
        return None;
    }
    let mut min = [f32::MAX; 3];
    let mut max = [f32::MIN; 3];
    for p in positions {
        for a in 0..3 {
            min[a] = min[a].min(p[a]);
            max[a] = max[a].max(p[a]);
        }
    }
    let step = [0, 1, 2].map(|a| (max[a] - min[a]) / 65535.0);
    if step.iter().any(|s| !s.is_finite()) {
        return None;
    }
    let code = |v: f32, a: usize| if step[a] > 0.0 { ((v - min[a]) / step[a]).round().clamp(0.0, 65535.0) as u16 } else { 0 };
    let codes = positions.iter().map(|p| [code(p[0], 0), code(p[1], 1), code(p[2], 2)]).collect();
    Some(QuantisedPositions { origin: min, step, codes })
}

/// One pass's cached isolation and the Plane Cut it was cut by (pass frame), if any.
#[derive(Debug)]
pub struct MaskSlot {
    mask: Mutex<Option<Arc<ObjectMask>>>,
    /// The pass's table cut: isolation takes it as the known table.
    pub table: Option<KnownTable>,
    /// The user set the pass's object in Clean (`PassMeta::object_set`): the whole pass is the
    /// object and nothing is segmented.
    pub object_set: bool,
    /// Current captured-pass identity (`keyframe_identity`) expected by this slot, if any.
    expected_kf_key: Mutex<Option<u64>>,
    /// Current surface position+table key (`surface_key`) expected by this slot, when checked.
    expected_pos_key: Mutex<Option<u64>>,
    /// The pass's point pitch in mm (its accuracy preset): the scale of the nearest-neighbour
    /// label transfer across rebuild differences.
    pitch_mm: Mutex<f32>,
}

impl Default for MaskSlot {
    fn default() -> Self {
        Self {
            mask: Mutex::new(None),
            table: None,
            object_set: false,
            expected_kf_key: Mutex::new(None),
            expected_pos_key: Mutex::new(None),
            pitch_mm: Mutex::new(DEFAULT_PITCH_MM),
        }
    }
}

impl MaskSlot {
    pub fn lock(&self) -> LockResult<MutexGuard<'_, Option<Arc<ObjectMask>>>> {
        self.mask.lock()
    }

    pub fn try_lock(&self) -> TryLockResult<MutexGuard<'_, Option<Arc<ObjectMask>>>> {
        self.mask.try_lock()
    }
}

/// One pass's cached isolation, shared with the background jobs that need it.
pub type MaskCache = Arc<MaskSlot>;

/// A cache holding `mask` (a pass opened with its saved object labels) for a pass cut by
/// `table`, whose object the user set (`object_set`) or not.
pub fn cache_with(mask: Option<Arc<ObjectMask>>, table: Option<KnownTable>, object_set: bool) -> MaskCache {
    cache_with_keys(mask, table, object_set, None, None, DEFAULT_PITCH_MM)
}

/// Like [`cache_with`], registering the pass's current keyframe identity and/or surface key so the
/// UI can verify cached labels before showing them.
pub fn cache_with_keys(
    mask: Option<Arc<ObjectMask>>,
    table: Option<KnownTable>,
    object_set: bool,
    expected_kf_key: Option<u64>,
    expected_pos_key: Option<u64>,
    pitch_mm: f32,
) -> MaskCache {
    Arc::new(MaskSlot {
        mask: Mutex::new(mask),
        table,
        object_set,
        expected_kf_key: Mutex::new(expected_kf_key),
        expected_pos_key: Mutex::new(expected_pos_key),
        pitch_mm: Mutex::new(pitch_mm),
    })
}

/// Updates the current pass identity / surface key expected by `cache` without clearing the cached mask.
pub fn set_pass_keys(cache: &MaskCache, expected_kf_key: Option<u64>, expected_pos_key: Option<u64>, pitch_mm: f32) {
    if let Ok(mut p) = cache.pitch_mm.lock() {
        *p = pitch_mm;
    }
    if let Ok(mut k) = cache.expected_kf_key.lock() {
        *k = expected_kf_key;
    }
    if let Ok(mut p) = cache.expected_pos_key.lock() {
        *p = expected_pos_key;
    }
}

/// An empty cache for a pass cut by `table` (`None`: not cut), whose object the user set or not.
pub fn cache_for(table: Option<KnownTable>, object_set: bool) -> MaskCache {
    cache_with(None, table, object_set)
}

/// An empty cache for a pass cut by `table` (`None`: not cut) whose object is found
/// automatically.
pub fn cache_after_cut(table: Option<KnownTable>) -> MaskCache {
    cache_for(table, false)
}

pub fn new_cache() -> MaskCache {
    cache_after_cut(None)
}

/// Bump when the tracker's rebuild changes what a pass's surfels are (fusion, carving, support
/// filter), so labels saved before are not carried over by index or position.
const TRACKER_FORMAT_VERSION: u32 = 1;

/// The point pitch assumed when a pass does not say (the Standard preset).
pub const DEFAULT_PITCH_MM: f32 = 0.5;

/// What a rebuild of a keyframe depends on besides its points: whether it carries its free-space
/// view and the coarse-cell width it was captured with.
pub type RebuildInputs = (bool, Option<i32>);

/// Radius of the label transfer in pitches: a rebuilt surfel is matched to a saved one within
/// this many point pitches.
const TRANSFER_RADIUS_PITCHES: f32 = 1.5;
/// More than this share of surfels without a saved neighbour: segment again instead.
const MAX_UNMATCHED_SHARE: f32 = 0.05;

/// [`keyframe_identity`] of a tracker's keyframes, with what their rebuild depends on.
pub fn tracker_identity(tracker: &scancraft_slam::Tracker, table: Option<&KnownTable>, pitch_mm: f32) -> u64 {
    keyframe_identity(tracker.keyframes().iter().map(|k| (k.id, k.discarded, k.pose, (k.has_view(), k.coarse_voxels()))), table, pitch_mm)
}

/// Stable key for a captured pass's kept/discarded keyframes (id, discarded, pose, rebuild inputs)
/// + table cut + point pitch. Saved labels are only reused for a pass whose key is the same.
pub fn keyframe_identity(keyframes: impl IntoIterator<Item = (u64, bool, scancraft_core::Transform, RebuildInputs)>, table: Option<&KnownTable>, pitch_mm: f32) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    MASK_VERSION.hash(&mut h);
    TRACKER_FORMAT_VERSION.hash(&mut h);
    pitch_mm.to_bits().hash(&mut h);
    let mut n = 0usize;
    for (id, discarded, pose, rebuild) in keyframes {
        id.hash(&mut h);
        discarded.hash(&mut h);
        rebuild.hash(&mut h);
        pose.rotation.to_array().map(f32::to_bits).hash(&mut h);
        pose.translation.to_array().map(f32::to_bits).hash(&mut h);
        n += 1;
    }
    n.hash(&mut h);
    if let Some(t) = table {
        for v in t.plane.point.to_array().into_iter().chain(t.plane.normal.to_array()).chain(t.centre.to_array()).chain([t.margin_mm]) {
            v.to_bits().hash(&mut h);
        }
    }
    h.finish()
}

/// The fingerprint a mask is kept under: the surfels' and, for a cut pass, the cut's (an uncut
/// pass's key is the surfels' fingerprint alone, as saved by older versions).
pub fn surface_key<'a>(positions: impl Iterator<Item = Vec3> + 'a, table: Option<&KnownTable>) -> u64 {
    mask_key(positions, table)
}

/// The fingerprint a mask is kept under: the surfels' and, for a cut pass, the cut's (an uncut
/// pass's key is the surfels' fingerprint alone, as saved by older versions).
fn mask_key(positions: impl Iterator<Item = Vec3>, table: Option<&KnownTable>) -> u64 {
    let key = fingerprint(positions);
    match table {
        None => key,
        Some(t) => {
            let mut h = std::collections::hash_map::DefaultHasher::new();
            key.hash(&mut h);
            for v in t.plane.point.to_array().into_iter().chain(t.plane.normal.to_array()).chain(t.centre.to_array()).chain([t.margin_mm]) {
                v.to_bits().hash(&mut h);
            }
            h.finish()
        }
    }
}

/// A fingerprint of surfel positions: equal for the same model, different (almost surely) once
/// frames are added, discarded or restored.
pub fn fingerprint(positions: impl Iterator<Item = Vec3>) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    let mut n = 0usize;
    for p in positions {
        p.to_array().map(f32::to_bits).hash(&mut h);
        n += 1;
    }
    n.hash(&mut h);
    h.finish()
}

/// Segments `points` (a pass's surfels, its own frame) into object and the rest; with `table`
/// (the pass's Plane Cut) on the pieces that stood on that table.
pub fn segment(points: &[Oriented], table: Option<&KnownTable>) -> ObjectMask {
    segment_with_margin(points, table).0
}

/// [`segment`], and for a cut pass the winner's score over the runner-up's (infinite when there
/// was nothing else, or no cut): below [`UNSURE_MARGIN`] the choice is not sure.
pub fn segment_with_margin(points: &[Oriented], table: Option<&KnownTable>) -> (ObjectMask, f32) {
    let positions: Vec<Vec3> = points.iter().map(|p| p.0).collect();
    let normals: Vec<Vec3> = points.iter().map(|p| p.1).collect();
    let key = mask_key(positions.iter().copied(), table);
    match table {
        Some(t) => {
            let (seg, margin) = segment_on_table_with_margin(&positions, Some(&normals), &SegmentConfig::default(), None, t);
            (from_segmentation(key, &seg, None), margin)
        }
        None => {
            let checked = segment_object_checked(&positions, Some(&normals), &SegmentConfig::default(), None, None);
            (from_segmentation(key, &checked.segmentation, checked.unsure), f32::INFINITY)
        }
    }
}

/// The best piece's score must beat the next one's by this factor for the choice to be sure.
pub const UNSURE_MARGIN: f32 = 1.5;

/// The "Object" row of a pass in Clean: what the automatic isolation keeps. A doubtful choice
/// never says "on a table" (its note says the plane may not be one); one on a raised plate says that
/// the plate is in it.
pub fn describe(m: &ObjectMask) -> String {
    if m.fallback {
        "Whole pass (no object told apart)".to_string()
    } else if m.unsure.is_some() && m.kept == m.object.len() {
        "Whole pass (not sure of a table)".to_string()
    } else {
        format!(
            "{} of {} points{}",
            crate::model::thousands(m.kept),
            crate::model::thousands(m.object.len()),
            match m.unsure {
                None if m.support.is_some() => " · on a table",
                Some(Unsure::RaisedPlate) => " · with the plate it stands on",
                _ => "",
            }
        )
    }
}

/// What an unsure isolation tells the user (Clean's Object row). `whole`: the pass is kept whole
/// ([`scancraft_fusion::whole_by_default`]), so the note says what Merge takes.
pub fn unsure_text(u: Unsure, whole: bool) -> &'static str {
    match (u, whole) {
        (Unsure::PlateEdge, true) => "Not sure there is a table: a plate's side shows under the plane. Merge takes the whole pass",
        (Unsure::PlateEdge, false) => "Not sure: the plane taken for a table may be a plate (its side shows)",
        (Unsure::OnlyThePlane, true) => "Not sure there is a table: only a plane stands apart, it may be the part's own base. Merge takes the whole pass",
        // Not reached by the default (an unsure plane keeping under half the pass keeps all of it),
        // kept for a mask that was cut by hand.
        (Unsure::OnlyThePlane, false) => "Not sure: only a plane is left out, it may be the part's own base",
        (Unsure::CloseCall, true) => "Not sure which piece is the object, so Merge takes the whole pass. Click the object in Isolate Object",
        (Unsure::CloseCall, false) => "Not sure which piece is the object: another one may be it",
        // The disc and the part are one piece: a flange with a hub has the same shape.
        (Unsure::RaisedPlate, _) => "The object stands on a raised plate, which is kept. If it is a turntable or board and not the part's own base, Shift+click it in Isolate Object to remove it",
        (Unsure::BareTable, _) => "Cut from a flat surface no larger than a part. If that is the part's own plate, take it back with Isolate Object",
        (Unsure::Joined, _) => "A piece beside the object is kept with it, as its surface seems to go on across a strip that was not scanned. If it is another object, Shift+click it in Isolate Object",
        (Unsure::LyingFlat, _) => "Not sure: a flat piece lying on the table was taken (a mat beside the part looks the same)",
    }
}

/// [`unsure_text`] for `m`.
pub fn unsure_note(m: &ObjectMask) -> Option<&'static str> {
    m.unsure.map(|u| unsure_text(u, m.kept == m.object.len()))
}

/// The mask of a segmentation, or [`ObjectMask::everything`] when it found no usable object.
/// `unsure` is how the segmentation judged itself.
fn from_segmentation(key: u64, seg: &Segmentation, unsure: Option<Unsure>) -> ObjectMask {
    let object: Vec<bool> = seg.labels.iter().map(|l| *l == SegmentLabel::Object).collect();
    let kept = object.iter().filter(|o| **o).count();
    if kept < MIN_OBJECT_POINTS || (kept as f32) < MIN_OBJECT_SHARE * object.len() as f32 {
        return ObjectMask::everything(key, object.len());
    }
    // A doubtful plane that would take most of the pass: keep it whole and say so (Clean).
    if scancraft_fusion::whole_by_default(unsure, kept, object.len()) {
        return ObjectMask { key, object: vec![true; object.len()], support: None, kept: object.len(), fallback: false, unsure, kf_key: None, positions: None };
    }
    let support = seg.support.map(|s| Plane::through(s.point, s.normal));
    ObjectMask { key, object, support, kept, fallback: false, unsure, kf_key: None, positions: None }
}

/// Transfers object labels from `saved_positions` onto `points` by nearest neighbour within
/// `radius_mm`, and the share of `points` that had no saved neighbour that close (they get
/// `prior.fallback`; the caller segments again when the share is not small).
fn transfer_by_nearest(points: &[Oriented], prior: &ObjectMask, saved_positions: &[[f32; 3]], pos_key: u64, kf_key: u64, radius_mm: f32) -> (ObjectMask, f32) {
    let cell = radius_mm.max(1e-3);
    let inv = 1.0 / cell;
    let max_d2 = cell * cell;
    let bin = |p: Vec3| [(p.x * inv).floor() as i32, (p.y * inv).floor() as i32, (p.z * inv).floor() as i32];
    let mut grid: HashMap<[i32; 3], Vec<(Vec3, bool)>> = HashMap::with_capacity(saved_positions.len());
    for (pos, &label) in saved_positions.iter().zip(&prior.object) {
        let p = Vec3::from(*pos);
        grid.entry(bin(p)).or_default().push((p, label));
    }
    let mut object = Vec::with_capacity(points.len());
    let mut positions = Vec::with_capacity(points.len());
    let mut unmatched = 0usize;
    for &(p, _) in points {
        let [bx, by, bz] = bin(p);
        let mut best: Option<(f32, bool)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let Some(bucket) = grid.get(&[bx + dx, by + dy, bz + dz]) else { continue };
                    for &(q, label) in bucket {
                        let d2 = p.distance_squared(q);
                        if d2 <= max_d2 && best.is_none_or(|(bd2, _)| d2 < bd2) {
                            best = Some((d2, label));
                        }
                    }
                }
            }
        }
        unmatched += best.is_none() as usize;
        object.push(best.map_or(prior.fallback, |(_, label)| label));
        positions.push(p.to_array());
    }
    let kept = object.iter().filter(|o| **o).count();
    let share = unmatched as f32 / points.len().max(1) as f32;
    let mask = ObjectMask {
        key: pos_key,
        object,
        support: prior.support,
        kept,
        fallback: prior.fallback,
        unsure: prior.unsure,
        kf_key: Some(kf_key),
        positions: Some(positions),
    };
    (mask, share)
}

/// Whether every surfel of `points` lies within `radius_mm` of the saved position of the same
/// index: then the saved labels can be taken index by index.
fn positions_correspond(points: &[Oriented], saved_positions: &[[f32; 3]], radius_mm: f32) -> bool {
    points.len() == saved_positions.len() && points.iter().zip(saved_positions).all(|(&(p, _), q)| p.distance_squared(Vec3::from(*q)) <= radius_mm * radius_mm)
}

/// The mask for `points` from `cache`, segmenting (and caching) when the cached one was made for
/// other surfels. A captured pass whose `kf_key` matches reuses or transfers its saved labels across
/// tiny rebuild differences instead of segmenting again: by index when the surfels are the same
/// ones (checked by position), else by nearest saved surfel within 1.5 point pitches; when more
/// than 5 % of the surfels have none that close the pass is segmented again. A pass whose object
/// the user set keeps every surfel (with its cut table as the support plane) and is never
/// segmented.
pub fn mask_for(cache: &MaskCache, points: &[Oriented]) -> Arc<ObjectMask> {
    let table = cache.table.as_ref();
    let pos_key = mask_key(points.iter().map(|p| p.0), table);
    if cache.object_set {
        let support = table.map(|t| Plane::through(t.plane.point, t.plane.normal));
        return Arc::new(ObjectMask { key: pos_key, object: vec![true; points.len()], support, kept: points.len(), fallback: false, unsure: None, kf_key: None, positions: None });
    }
    let slot_kf_key = cache.expected_kf_key.lock().ok().and_then(|g| *g);
    let existing = cache.lock().ok().and_then(|c| c.clone());
    if let Some(m) = existing.as_ref().filter(|m| m.key == pos_key && m.object.len() == points.len()) {
        return Arc::clone(m);
    }
    let own_positions = || Some(points.iter().map(|(p, _)| p.to_array()).collect::<Vec<_>>());
    if let (Some(kfk), Some(prior)) = (slot_kf_key, existing.as_ref()) {
        if prior.kf_key == Some(kfk) {
            let pitch = cache.pitch_mm.lock().ok().map_or(DEFAULT_PITCH_MM, |p| *p).max(0.05);
            let radius = TRANSFER_RADIUS_PITCHES * pitch;
            let saved = prior.positions.as_ref().filter(|p| p.len() == prior.object.len());
            let transferred = match saved {
                // The same surfels (checked by position): the labels stay by index.
                Some(saved) if positions_correspond(points, saved, radius) => Some(ObjectMask {
                    key: pos_key,
                    object: prior.object.clone(),
                    support: prior.support,
                    kept: prior.kept,
                    fallback: prior.fallback,
                    unsure: prior.unsure,
                    kf_key: Some(kfk),
                    positions: own_positions(),
                }),
                Some(saved) => {
                    let (mask, unmatched) = transfer_by_nearest(points, prior, saved, pos_key, kfk, radius);
                    (unmatched <= MAX_UNMATCHED_SHARE).then_some(mask)
                }
                // Nothing to check against (no positions saved): the same count under the same
                // key is taken as the same surfels, anything else is segmented again.
                None => (prior.object.len() == points.len()).then(|| ObjectMask {
                    key: pos_key,
                    object: prior.object.clone(),
                    support: prior.support,
                    kept: prior.kept,
                    fallback: prior.fallback,
                    unsure: prior.unsure,
                    kf_key: Some(kfk),
                    positions: own_positions(),
                }),
            };
            let mask = Arc::new(transferred.unwrap_or_else(|| {
                let mut seg = segment(points, table);
                seg.kf_key = Some(kfk);
                seg.positions = own_positions();
                seg
            }));
            if let Ok(mut c) = cache.lock() {
                *c = Some(Arc::clone(&mask));
            }
            return mask;
        }
    }
    let mut computed = segment(points, table);
    computed.kf_key = slot_kf_key;
    computed.positions = slot_kf_key.and_then(|_| own_positions());
    let mask = Arc::new(computed);
    if let Ok(mut c) = cache.lock() {
        *c = Some(Arc::clone(&mask));
    }
    mask
}

/// The last isolation computed for a pass, without waiting or computing (for the interface).
pub fn cached(cache: &MaskCache) -> Option<Arc<ObjectMask>> {
    cache.try_lock().ok().and_then(|c| c.clone())
}

/// [`cached`], only when the stored mask matches the slot's registered pass identity / surface
/// key (so a stale mask saved on disk never shows in the Object row).
pub fn cached_matching(cache: &MaskCache) -> Option<Arc<ObjectMask>> {
    let m = cached(cache)?;
    let expected_kf = cache.expected_kf_key.try_lock().ok().and_then(|k| *k);
    let expected_pos = cache.expected_pos_key.try_lock().ok().and_then(|k| *k);
    let ok = match (expected_kf, expected_pos) {
        (Some(kf), Some(pk)) => m.kf_key == Some(kf) || (m.kf_key.is_none() && m.key == pk),
        (Some(kf), None) => m.kf_key == Some(kf),
        (None, Some(pk)) => m.key == pk,
        (None, None) => true,
    };
    ok.then_some(m)
}

/// A pass as alignment sees it: its object only, with its table, unless `whole_scene`.
pub fn pass_input(cloud: PassCloud, cache: &MaskCache, whole_scene: bool) -> PassCloud {
    if whole_scene {
        return cloud;
    }
    let mask = mask_for(cache, &cloud.points);
    mask.apply(cloud)
}

// ---------------------------------------------------------------------- Isolate Object tool

/// The user's picks in the Isolate Object tool, in order: (point, keep).
pub type Picks = Vec<(Vec3, bool)>;

/// The Isolate Object tool: the cloud it works on, the user's picks and the current result.
pub struct ObjectPicking {
    /// The working cloud when the tool was opened.
    pub input: Arc<PointCloud>,
    /// Picks in order: (point, keep). Keep picks select a cluster, the others exclude one.
    pub picks: Picks,
    /// Labels for `input` from the last segmentation, and the picks it was made for.
    pub result: Option<(Arc<Segmentation>, Picks)>,
    /// `input` with what goes marked (plain before the first result), and its generation.
    pub layer: Arc<Vec<GpuPoint>>,
    pub generation: u64,
    /// Points that can be clicked: a spread subset of `input`.
    pub targets: Arc<Vec<Vec3>>,
    /// The pass or merged model `input` is, which the kept object replaces.
    pub target: crate::model::CleanTarget,
    /// Its Plane Cut in the frame of `input` (project frame), if it was cut: the object is then
    /// chosen among the pieces that stood on that table.
    pub table: Option<KnownTable>,
}

impl ObjectPicking {
    pub fn new(input: PointCloud, generation: u64, target: crate::model::CleanTarget, table: Option<KnownTable>) -> Self {
        let stride = (input.len() / 200_000).max(1);
        let targets = input.points.iter().step_by(stride).map(|p| Vec3::from(p.position)).collect();
        let layer = Arc::new(scancraft_render::gpu_points(&input));
        ObjectPicking { input: Arc::new(input), picks: Vec::new(), result: None, layer, generation, targets: Arc::new(targets), target, table }
    }

    pub fn seeds(&self) -> Seeds {
        let mut seeds = Seeds::default();
        for (p, keep) in &self.picks {
            if *keep {
                seeds.positive.push(*p);
            } else {
                seeds.negative.push(*p);
            }
        }
        seeds
    }

    /// The last result is for the current picks (the same picks, not just as many).
    pub fn current(&self) -> bool {
        self.result.as_ref().is_some_and(|(_, made_for)| *made_for == self.picks)
    }

    /// Takes a segmentation made for `picks`.
    pub fn set_result(&mut self, seg: Arc<Segmentation>, picks: Picks, generation: u64) {
        self.layer = Arc::new(labelled_points(&self.input, &seg.labels));
        self.generation = generation;
        self.result = Some((seg, picks));
    }

    /// The object points of the last result.
    pub fn object(&self) -> Option<PointCloud> {
        let (seg, _) = self.result.as_ref()?;
        let points: Vec<Point3D> = seg.select(&self.input.points, SegmentLabel::Object);
        (!points.is_empty()).then(|| PointCloud::from_points(points))
    }
}

/// Segments `cloud` with the user's seeds (the Isolate Object tool's job); with `table` (the
/// cloud's Plane Cut, same frame) on the pieces that stood on it.
pub fn segment_with_seeds(cloud: &PointCloud, seeds: &Seeds, table: Option<&KnownTable>) -> Segmentation {
    let seeds = (!seeds.positive.is_empty() || !seeds.negative.is_empty()).then_some(seeds);
    match table {
        Some(t) => {
            let points: Vec<Vec3> = cloud.points.iter().map(|p| Vec3::from(p.position)).collect();
            scancraft_fusion::segment_on_table(&points, None, &SegmentConfig::default(), seeds, t)
        }
        None => scancraft_fusion::segment_cloud(cloud, &SegmentConfig::default(), seeds, None),
    }
}

/// The Isolate Object preview: `cloud` in its own colours with everything but the object (the
/// table and what is left out) marked as deleted, so the view tints it red as every Clean
/// preview does.
pub fn labelled_points(cloud: &PointCloud, labels: &[SegmentLabel]) -> Vec<GpuPoint> {
    cloud.points.iter().zip(labels).map(|(p, label)| GpuPoint::from_point(p).marked(*label != SegmentLabel::Object)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 200 x 200 mm table at z = 0 (normals up) with a 40 mm box standing on it.
    fn scene() -> Vec<Oriented> {
        let mut points = Vec::new();
        let step = 2.0;
        let n = (200.0 / step) as i32;
        for i in 0..n {
            for j in 0..n {
                let p = Vec3::new(-100.0 + i as f32 * step, -100.0 + j as f32 * step, 0.0);
                if p.x.abs() > 20.0 || p.y.abs() > 20.0 {
                    points.push((p, Vec3::Z));
                }
            }
        }
        let m = (40.0 / 1.0) as i32;
        for a in 0..=m {
            for b in 0..=m {
                let (u, v) = (-20.0 + a as f32, b as f32);
                points.push((Vec3::new(u, -20.0, v), -Vec3::Y));
                points.push((Vec3::new(u, 20.0, v), Vec3::Y));
                points.push((Vec3::new(-20.0, u, v), -Vec3::X));
                points.push((Vec3::new(20.0, u, v), Vec3::X));
                points.push((Vec3::new(u, -20.0 + b as f32, 40.0), Vec3::Z));
            }
        }
        points
    }

    #[test]
    fn isolation_drops_the_table_and_keeps_its_plane() {
        let points = scene();
        let mask = segment(&points, None);
        assert!(!mask.fallback);
        let table = points.iter().zip(&mask.object).filter(|((p, _), o)| **o && (p.x.abs() > 25.0 || p.y.abs() > 25.0)).count();
        assert_eq!(table, 0, "table points kept as object");
        let on_box = points.iter().zip(&mask.object).filter(|((p, _), o)| **o && p.z > 5.0).count();
        assert!(on_box > 5000, "{on_box} box points kept");
        let support = mask.support.expect("table plane");
        assert!(support.normal.dot(Vec3::Z) > 0.99 && support.distance(Vec3::ZERO).abs() < 1.0, "{support:?}");
        let isolated = mask.apply(PassCloud { points: points.clone(), ..Default::default() });
        assert_eq!(isolated.points.len(), mask.kept);
        assert_eq!(isolated.support, mask.support);
    }

    #[test]
    fn cache_is_reused_until_the_surfels_change() {
        let points = scene();
        let cache = new_cache();
        let a = mask_for(&cache, &points);
        let b = mask_for(&cache, &points);
        assert!(Arc::ptr_eq(&a, &b), "the unchanged pass was segmented again");
        let mut changed = points.clone();
        changed.truncate(points.len() - 10);
        let c = mask_for(&cache, &changed);
        assert!(!Arc::ptr_eq(&a, &c));
        assert_eq!(c.object.len(), changed.len());
        assert!(cached(&cache).is_some_and(|m| Arc::ptr_eq(&m, &c)));
    }

    #[test]
    fn whole_scene_keeps_everything_and_nothing_found_falls_back() {
        let points = scene();
        let cache = new_cache();
        let all = pass_input(PassCloud { points: points.clone(), ..Default::default() }, &cache, true);
        assert_eq!(all.points.len(), points.len());
        assert!(all.support.is_none() && cached(&cache).is_none(), "the whole scene needs no isolation");
        // A few scattered points: no object to tell apart, so all are kept.
        let sparse: Vec<Oriented> = (0..50).map(|i| (Vec3::new(i as f32 * 37.0, 0.0, 0.0), Vec3::Z)).collect();
        let mask = segment(&sparse, None);
        assert!(mask.fallback && mask.kept == sparse.len());
    }

    #[test]
    fn picks_become_seeds_and_results_follow_them() {
        let cloud = PointCloud::from_points(scene().into_iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect());
        let mut picking = ObjectPicking::new(cloud, 1, crate::model::CleanTarget::Merged, None);
        picking.picks.push((Vec3::new(0.0, 0.0, 40.0), true));
        picking.picks.push((Vec3::new(90.0, 90.0, 0.0), false));
        let seeds = picking.seeds();
        assert_eq!((seeds.positive.len(), seeds.negative.len()), (1, 1));
        assert!(!picking.current());
        let seg = segment_with_seeds(&picking.input, &seeds, None);
        picking.set_result(Arc::new(seg), picking.picks.clone(), 2);
        assert!(picking.current());
        let object = picking.object().expect("object");
        assert!(object.points.iter().all(|p| p.position[2] > -1.0 && p.position[0].abs() < 25.0));
        assert_eq!(picking.layer.len(), picking.input.len());
        // Everything but the object is marked as deleted (drawn red).
        let (seg, _) = picking.result.as_ref().unwrap();
        let marked = picking.layer.iter().filter(|g| g.is_marked()).count();
        assert_eq!(marked, picking.input.len() - seg.count(SegmentLabel::Object));
    }

    #[test]
    fn a_cut_pass_is_isolated_on_its_table_and_keyed_by_its_cut() {
        // The box of `scene` with the table cut away at 0.5 mm, and a flat 60 x 40 x 2 plate
        // lying on the table beside it: on its own table the plate is a piece like any other.
        let mut points: Vec<Oriented> = scene().into_iter().filter(|(p, _)| p.z >= 0.5).collect();
        for i in 0..=120 {
            for j in 0..=80 {
                points.push((Vec3::new(30.0 + i as f32 * 0.5, -20.0 + j as f32 * 0.5, 2.0), Vec3::Z));
            }
        }
        let table = KnownTable { plane: scancraft_fusion::SupportPlane { point: Vec3::ZERO, normal: Vec3::Z }, margin_mm: 0.5, centre: Vec3::ZERO };
        let cut = cache_after_cut(Some(table));
        let mask = mask_for(&cut, &points);
        assert!(!mask.fallback);
        let on_box = points.iter().zip(&mask.object).filter(|((p, _), o)| **o && p.x.abs() <= 21.0).count();
        assert!(on_box > 5000 && mask.kept == on_box, "the box nearest the centre is kept: {on_box} of {}", mask.kept);
        assert!(mask.support.is_some_and(|s| s.normal.dot(Vec3::Z) > 0.999 && s.distance(Vec3::ZERO).abs() < 1e-4));
        // The same surfels uncut have another key: the cut is part of what a mask is made for.
        let uncut = new_cache();
        let other = mask_for(&uncut, &points);
        assert_ne!(other.key, mask.key);
        assert!(Arc::ptr_eq(&mask_for(&cut, &points), &mask), "cached for the cut");
        // A seed on the plate picks it.
        let cloud = PointCloud::from_points(points.iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect());
        let seeds = Seeds { positive: vec![Vec3::new(60.0, 0.0, 2.0)], negative: Vec::new() };
        let seg = segment_with_seeds(&cloud, &seeds, Some(&table));
        let plate = seg.select(&cloud.points, SegmentLabel::Object);
        assert!(plate.len() > 9000 && plate.iter().all(|p| p.position[0] >= 29.0), "{}", plate.len());
    }

    #[test]
    fn a_mask_is_saved_with_its_unsure_state_and_an_old_one_is_computed_again() {
        let object: Vec<bool> = (0..37).map(|i| i % 4 != 0).collect();
        let kept = object.iter().filter(|o| **o).count();
        for unsure in [None, Some(Unsure::PlateEdge), Some(Unsure::OnlyThePlane), Some(Unsure::CloseCall), Some(Unsure::LyingFlat), Some(Unsure::RaisedPlate), Some(Unsure::BareTable), Some(Unsure::Joined)] {
            let mask = ObjectMask { key: 99, object: object.clone(), support: Some(Plane::through(Vec3::ZERO, Vec3::Z)), kept, fallback: false, unsure, kf_key: None, positions: None };
            assert_eq!(ObjectMask::from_bytes(&mask.to_bytes()), Some(mask));
        }
        let with_kf = ObjectMask {
            key: 77,
            object: object.clone(),
            support: Some(Plane::through(Vec3::ZERO, Vec3::Z)),
            kept,
            fallback: false,
            unsure: Some(Unsure::CloseCall),
            kf_key: Some(0x1234_5678),
            positions: Some((0..37).map(|i| [i as f32 * 0.5, 1.0, 2.0]).collect()),
        };
        let back = ObjectMask::from_bytes(&with_kf.to_bytes()).expect("version 7 reads back");
        assert_eq!(ObjectMask { positions: None, ..back.clone() }, ObjectMask { positions: None, ..with_kf.clone() });
        let (a, b) = (with_kf.positions.as_ref().unwrap(), back.positions.as_ref().unwrap());
        assert!(a.iter().zip(b).all(|(p, q)| (0..3).all(|i| (p[i] - q[i]).abs() < 0.001)), "positions kept to a fraction of a micrometre per metre");
        // Version 1 (before the unsure state; made by the isolation that cut clean plates).
        let mut old = ObjectMask::everything(5, 20).to_bytes();
        old[4..8].copy_from_slice(&1u32.to_le_bytes());
        assert_eq!(ObjectMask::from_bytes(&old), None);
        // Version 2 (the first clean-iso build: a bare table flagged, a doubtful plane cut).
        old[4..8].copy_from_slice(&2u32.to_le_bytes());
        assert_eq!(ObjectMask::from_bytes(&old), None);
    }

    /// The saved positions take 6 bytes a surfel (they took 12). Files of versions 3 to 5 are
    /// refused: they hold the choice of the rule before the clear-table route, and reading them (as
    /// this test asked for before) would show an old project with half a plate missing.
    #[test]
    fn saved_positions_are_quantised_and_older_versions_are_not_read() {
        let n = 10_000usize;
        let positions: Vec<[f32; 3]> = (0..n).map(|i| [(i % 100) as f32 * 3.0 - 150.0, (i / 100) as f32 * 2.0 - 100.0, (i % 7) as f32 * 0.37]).collect();
        let mask = ObjectMask { key: 1, object: (0..n).map(|i| i % 3 == 0).collect(), support: None, kept: n.div_ceil(3), fallback: false, unsure: None, kf_key: Some(9), positions: Some(positions.clone()) };
        let bytes = mask.to_bytes();
        assert_eq!(u32::from_le_bytes(bytes[4..8].try_into().unwrap()), MASK_VERSION);
        assert!(bytes.len() < 43 + n / 8 + 41 + n * 6 + 8, "{} bytes", bytes.len());
        let back = ObjectMask::from_bytes(&bytes).unwrap();
        assert_eq!(back.object, mask.object);
        let worst = positions.iter().zip(back.positions.as_ref().unwrap()).map(|(p, q)| (0..3).map(|i| (p[i] - q[i]).abs()).fold(0.0f32, f32::max)).fold(0.0f32, f32::max);
        assert!(worst < 0.005, "worst error {worst} mm");
        // A mask without positions has its own version (the layout of version 4).
        let plain = ObjectMask { kf_key: Some(9), positions: None, ..mask.clone() };
        assert_eq!(u32::from_le_bytes(plain.to_bytes()[4..8].try_into().unwrap()), MASK_VERSION_PLAIN);
        assert_eq!(ObjectMask::from_bytes(&plain.to_bytes()), Some(plain.clone()));
        // The same files as older builds wrote them.
        for version in [3u32, 4, 5] {
            for file in [&bytes, &plain.to_bytes()] {
                let mut old = file.clone();
                old[4..8].copy_from_slice(&version.to_le_bytes());
                assert_eq!(ObjectMask::from_bytes(&old), None, "version {version}");
            }
        }
        // Damaged: a short file is refused.
        assert!(ObjectMask::from_bytes(&bytes[..bytes.len() - 3]).is_none());
        // Positions that are not finite are not stored at all.
        let nan = ObjectMask { positions: Some(vec![[f32::NAN, 0.0, 0.0]; n]), ..mask };
        assert_eq!(ObjectMask::from_bytes(&nan.to_bytes()).map(|m| m.positions), Some(None));
    }

    /// An old project: the saved automatic mask (version 5) is not read, so the pass is isolated by
    /// the current rule; a pass whose object the user set keeps every surfel and is not touched.
    #[test]
    fn an_old_automatic_mask_is_computed_again_and_one_set_by_the_user_is_not() {
        let points = scene();
        let key = mask_key(points.iter().map(|p| p.0), None);
        // What the old rule had saved: a wrong half of the box.
        let object: Vec<bool> = points.iter().map(|(p, _)| p.z > 20.0).collect();
        let kept = object.iter().filter(|o| **o).count();
        let mut file = ObjectMask { key, object, support: None, kept, fallback: false, unsure: None, kf_key: None, positions: None }.to_bytes();
        let current = ObjectMask::from_bytes(&file).map(Arc::new);
        assert_eq!(mask_for(&cache_with(current, None, false), &points).kept, kept, "a mask of this version is reused");
        file[4..8].copy_from_slice(&5u32.to_le_bytes());
        let old = ObjectMask::from_bytes(&file).map(Arc::new);
        assert!(old.is_none());
        let again = mask_for(&cache_with(old.clone(), None, false), &points);
        assert_eq!(again.object, segment(&points, None).object);
        assert!(again.kept > kept + 1000, "{} kept", again.kept);
        let set = mask_for(&cache_with(old, None, true), &points);
        assert!(set.kept == points.len() && set.unsure.is_none());
    }

    #[test]
    fn a_raised_plate_is_kept_and_named_and_the_note_does_not_claim_a_table() {
        // The box of `scene` on a disc (R 60, 25 mm high) over its table.
        let mut points: Vec<Oriented> = scene().into_iter().map(|(p, n)| if p.z > 0.0 || p.x.abs() < 20.5 && p.y.abs() < 20.5 { (p + Vec3::Z * 25.0, n) } else { (p, n) }).collect();
        points.retain(|(p, _)| p.z > 20.0 || p.x.hypot(p.y) > 62.0);
        for i in -60..=60 {
            for j in -60..=60 {
                let p = Vec3::new(i as f32, j as f32, 25.0);
                if p.x.hypot(p.y) <= 60.0 && (p.x.abs() > 20.5 || p.y.abs() > 20.5) {
                    points.push((p, Vec3::Z));
                }
            }
        }
        let mask = segment(&points, None);
        assert_eq!(mask.unsure, Some(Unsure::RaisedPlate));
        assert_eq!(mask.kept, points.iter().filter(|(p, _)| p.z > 1.0).count(), "box and disc, not the table");
        assert!(unsure_note(&mask).is_some_and(|t| t.contains("raised plate") && t.contains("Shift+click")));
        assert!(!describe(&mask).contains("on a table"));
        assert!(describe(&mask).ends_with("· with the plate it stands on"), "{}", describe(&mask));
        assert!(!mask.doubtful(), "the table goes for sure");
        let whole = ObjectMask { object: vec![true; points.len()], kept: points.len(), ..mask.clone() };
        assert!(whole.doubtful(), "a pass kept whole is a doubt, also with this note");
        assert_eq!(describe(&whole), "Whole pass (not sure of a table)");
        assert_eq!(ObjectMask::from_bytes(&mask.to_bytes()).map(|m| m.unsure), Some(Some(Unsure::RaisedPlate)));
        // One exclude click on the disc leaves the box.
        let cloud = PointCloud::from_points(points.iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect());
        let seg = segment_with_seeds(&cloud, &Seeds { positive: Vec::new(), negative: vec![Vec3::new(50.0, 0.0, 25.0)] }, None);
        let box_points = points.iter().filter(|(p, _)| p.z > 25.5).count();
        let object = seg.select(&cloud.points, SegmentLabel::Object);
        assert!(object.len() >= box_points && object.iter().all(|p| p.position[0].abs() < 21.0 && p.position[1].abs() < 21.0), "{} of {box_points}", object.len());
    }

    #[test]
    fn captured_pass_reuses_and_transfers_labels_on_keyframe_identity_without_resegmenting() {
        let points = scene();
        let kf_key = keyframe_identity([(0, false, scancraft_core::Transform::default(), (true, Some(4)))], None, 0.5);
        let cache = cache_with_keys(None, None, false, Some(kf_key), None, 0.5);
        let first = mask_for(&cache, &points);
        assert_eq!(first.kf_key, Some(kf_key));
        // Reloaded with identical kf_key + a minor surfel removal and shifted position within one fusion voxel.
        let reloaded = ObjectMask::from_bytes(&first.to_bytes()).unwrap();
        let cache2 = cache_with_keys(Some(Arc::new(reloaded)), None, false, Some(kf_key), None, 0.5);
        assert!(cached_matching(&cache2).is_some());
        let mut slightly_different: Vec<Oriented> = points.iter().map(|&(p, n)| (p + Vec3::new(0.1, 0.0, 0.0), n)).collect();
        slightly_different.pop();
        let transferred = mask_for(&cache2, &slightly_different);
        assert_eq!(transferred.object.len(), slightly_different.len());
        assert_eq!(transferred.unsure, first.unsure);
        assert_eq!(transferred.support, first.support);
        assert_eq!(transferred.object[..50], first.object[..50]);

        // Mismatched kf_key is rejected by cached_matching (Object row must not show stale labels).
        set_pass_keys(&cache2, Some(kf_key ^ 1), None, 0.5);
        assert!(cached_matching(&cache2).is_none());
    }

    /// A reopened pass: the saved mask of a captured pass, as a slot for `kf_key` / `pitch`.
    fn reopened(first: &ObjectMask, kf_key: u64, pitch: f32) -> MaskCache {
        let saved = ObjectMask::from_bytes(&first.to_bytes()).unwrap();
        cache_with_keys(Some(Arc::new(saved)), None, false, Some(kf_key), None, pitch)
    }

    fn captured_scene() -> (Vec<Oriented>, ObjectMask, u64) {
        let points = scene();
        let kf_key = keyframe_identity([(0, false, scancraft_core::Transform::default(), (true, Some(4)))], None, 1.0);
        let first = (*mask_for(&cache_with_keys(None, None, false, Some(kf_key), None, 1.0), &points)).clone();
        (points, first, kf_key)
    }

    /// The transfer radius follows the pass's pitch: a 1.0 mm pass whose rebuilt surfels moved
    /// 0.7 mm still finds its labels (the fixed 0.5 mm radius found none and gave every surfel
    /// the fallback label); the same shift with a 0.3 mm pitch is a real change and segments again.
    #[test]
    fn the_label_transfer_radius_follows_the_passs_point_pitch() {
        let (points, first, kf_key) = captured_scene();
        assert!(!first.fallback && first.kept < first.object.len(), "the scene has a table to tell apart");
        let mut shifted: Vec<Oriented> = points.iter().map(|&(p, n)| (p + Vec3::new(0.7, 0.0, 0.0), n)).collect();
        shifted.pop();
        let coarse = mask_for(&reopened(&first, kf_key, 1.0), &shifted);
        assert_eq!(coarse.kf_key, Some(kf_key));
        assert!(first.kept > 1000 && coarse.kept + 2 >= first.kept, "the object's labels carried over by position: {} of {}", coarse.kept, first.kept);
        // A 0.3 mm pitch (0.45 mm radius): the same shift is a change; the pass is segmented again.
        let fine = mask_for(&reopened(&first, kf_key, 0.3), &shifted);
        assert_eq!(fine.object, segment(&shifted, None).object);
    }

    /// Surfels with no saved neighbour (the model moved on) are not given the fallback label: the
    /// pass is segmented again.
    #[test]
    fn a_transfer_with_many_unmatched_surfels_segments_again() {
        let (points, first, kf_key) = captured_scene();
        // Everything moved 3 mm: nothing within 1.5 pitches (1.5 mm) of a saved surfel.
        let mut moved: Vec<Oriented> = points.iter().map(|&(p, n)| (p + Vec3::new(3.0, 0.0, 0.0), n)).collect();
        moved.pop();
        let mask = mask_for(&reopened(&first, kf_key, 1.0), &moved);
        let fresh = segment(&moved, None);
        assert_eq!(mask.object, fresh.object, "segmented again, not filled with the fallback label");
        assert_eq!(mask.kf_key, Some(kf_key));
    }

    /// The same count of surfels is not enough: their positions are checked before the saved
    /// labels are taken index by index.
    #[test]
    fn equal_counts_with_other_positions_do_not_reuse_labels_by_index() {
        let (points, first, kf_key) = captured_scene();
        // Same count, reversed order: by index every label would be wrong.
        let mut reversed = points.clone();
        reversed.reverse();
        let mask = mask_for(&reopened(&first, kf_key, 1.0), &reversed);
        let mut expected = first.object.clone();
        expected.reverse();
        assert_eq!(mask.object, expected, "labels follow the positions");
        // Unmoved: by index (positions saved with the mask match).
        let same = mask_for(&reopened(&first, kf_key, 1.0), &points);
        assert_eq!(same.object, first.object);
    }

    /// What the rebuild depends on is part of the key: a pass reopened without its free-space
    /// views (an older file), another coarse width, pitch or tracker version is another pass.
    #[test]
    fn the_keyframe_key_covers_what_a_rebuild_depends_on() {
        let t = scancraft_core::Transform::default();
        let key = |views: bool, coarse: Option<i32>, pitch: f32| keyframe_identity([(0, false, t, (views, coarse))], None, pitch);
        let base = key(true, Some(4), 0.5);
        assert_eq!(base, key(true, Some(4), 0.5));
        assert_ne!(base, key(false, Some(4), 0.5));
        assert_ne!(base, key(true, Some(5), 0.5));
        assert_ne!(base, key(true, None, 0.5));
        assert_ne!(base, key(true, Some(4), 1.0));
    }

    #[test]
    fn a_pass_of_domes_and_plates_alone_is_not_cut_and_a_table_still_is() {
        // The table scene of `isolation_drops_the_table_and_keeps_its_plane` stays isolated (and
        // is not unsure: it holds a table, not only a plane to leave out).
        let mask = segment(&scene(), None);
        assert!(mask.support.is_some() && !mask.fallback);
    }

    #[test]
    fn isolate_object_without_a_click_takes_a_flat_plate_lying_on_the_table() {
        // The tool's first guess on an uncut pass (no picks): the plate on the table, not the
        // marker block beside it (a plate lying flat is "plane-like", which used to rule it out).
        let mut points: Vec<Oriented> = Vec::new();
        for i in 0..=200 {
            for j in 0..=140 {
                let (x, y) = (-100.0 + i as f32, -70.0 + j as f32);
                let under_plate = x.abs() <= 45.0 && y.abs() <= 30.0;
                let under_block = (60.0..=80.0).contains(&x) && y.abs() <= 10.0;
                if !under_plate && !under_block {
                    points.push((Vec3::new(x, y, 0.0), Vec3::Z));
                }
            }
        }
        let plate_start = points.len();
        for i in 0..=90 {
            for j in 0..=60 {
                points.push((Vec3::new(-45.0 + i as f32, -30.0 + j as f32, 3.0), Vec3::Z));
            }
            for z in 0..=3 {
                points.push((Vec3::new(-45.0 + i as f32, -30.0, z as f32), -Vec3::Y));
                points.push((Vec3::new(-45.0 + i as f32, 30.0, z as f32), Vec3::Y));
            }
        }
        let plate_end = points.len();
        for a in 0..=20 {
            for b in 0..=12 {
                let (u, v) = (60.0 + a as f32, b as f32);
                points.push((Vec3::new(u, -10.0, v), -Vec3::Y));
                points.push((Vec3::new(u, 10.0, v), Vec3::Y));
                points.push((Vec3::new(60.0, -10.0 + a as f32, v), -Vec3::X));
                points.push((Vec3::new(80.0, -10.0 + a as f32, v), Vec3::X));
                points.push((Vec3::new(u, -10.0 + a as f32, 12.0), Vec3::Z));
            }
        }
        let cloud = PointCloud::from_points(points.iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect());
        let seg = segment_with_seeds(&cloud, &Seeds::default(), None);
        let kept_plate = (plate_start..plate_end).filter(|&i| seg.labels[i] == SegmentLabel::Object).count();
        assert!(kept_plate as f32 >= 0.98 * (plate_end - plate_start) as f32, "plate kept {kept_plate} of {}", plate_end - plate_start);
        // (A ring of table a cell wide round the plate's foot comes back with it, as always.)
        let table_kept = seg.labels[..plate_start].iter().filter(|l| **l == SegmentLabel::Object).count();
        assert!(table_kept * 100 <= plate_start, "table kept {table_kept} of {plate_start}");
        assert_eq!(seg.labels[plate_end..].iter().filter(|l| **l == SegmentLabel::Object).count(), 0, "marker block kept");
        // The same through the mask Merge reads.
        let mask = segment(&points, None);
        assert!(!mask.fallback && mask.kept >= kept_plate && mask.support.is_some());
    }

    #[test]
    fn a_result_for_other_picks_of_the_same_count_is_stale() {
        let cloud = PointCloud::from_points(scene().into_iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect());
        let mut picking = ObjectPicking::new(cloud, 1, crate::model::CleanTarget::Merged, None);
        let (a, b, c, d) = (Vec3::new(0.0, 0.0, 40.0), Vec3::new(90.0, 90.0, 0.0), Vec3::new(-90.0, 90.0, 0.0), Vec3::new(90.0, -90.0, 0.0));
        picking.picks = vec![(a, true), (b, false), (c, false)];
        let made_for = picking.picks.clone();
        // While that segmentation runs, A is removed and D added: three picks again.
        picking.picks.remove(0);
        picking.picks.push((d, false));
        let seg = segment_with_seeds(&picking.input, &picking.seeds(), None);
        picking.set_result(Arc::new(seg), made_for, 2);
        assert!(!picking.current(), "a result for [A, B, C] is not current for [B, C, D]");
    }
}
