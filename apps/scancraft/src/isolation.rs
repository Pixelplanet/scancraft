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
}

impl ObjectMask {
    /// Keeps everything (nothing to tell apart).
    pub fn everything(key: u64, len: usize) -> Self {
        ObjectMask { key, object: vec![true; len], support: None, kept: len, fallback: true, unsure: None }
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
const MASK_VERSION: u32 = 3;

impl ObjectMask {
    /// The mask as stored in a project (`pass-<id>/object.bin`): magic, version, fingerprint,
    /// point count, fallback flag, table plane (flag, normal, d), unsure state (0 none, 1 plate
/// edge, 2 only the plane, 3 close call, 4 lying flat), then one bit per surfel.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut b = Vec::with_capacity(48 + self.object.len() / 8);
        b.extend_from_slice(MASK_MAGIC);
        b.extend_from_slice(&MASK_VERSION.to_le_bytes());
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
        b
    }

    /// Reads [`to_bytes`](Self::to_bytes); `None` for anything else (an older or damaged file
    /// is simply computed again).
    pub fn from_bytes(b: &[u8]) -> Option<Self> {
        let u32_at = |i: usize| b.get(i..i + 4).map(|s| u32::from_le_bytes(s.try_into().unwrap()));
        let u64_at = |i: usize| b.get(i..i + 8).map(|s| u64::from_le_bytes(s.try_into().unwrap()));
        let f32_at = |i: usize| b.get(i..i + 4).map(|s| f32::from_le_bytes(s.try_into().unwrap()));
        if b.get(0..4)? != MASK_MAGIC || u32_at(4)? != MASK_VERSION {
            return None;
        }
        let key = u64_at(8)?;
        let len = usize::try_from(u64_at(16)?).ok()?;
        let fallback = *b.get(24)? != 0;
        let support = match *b.get(25)? {
            0 => None,
            _ => Some(Plane { normal: Vec3::new(f32_at(26)?, f32_at(30)?, f32_at(34)?), d: f32_at(38)? }),
        };
        let unsure = match *b.get(42)? {
            0 => None,
            1 => Some(Unsure::PlateEdge),
            2 => Some(Unsure::OnlyThePlane),
            3 => Some(Unsure::CloseCall),
            4 => Some(Unsure::LyingFlat),
            _ => return None,
        };
        let bits = b.get(43..)?;
        if bits.len() != len.div_ceil(8) {
            return None;
        }
        let object: Vec<bool> = (0..len).map(|i| bits[i / 8] & (1 << (i % 8)) != 0).collect();
        let kept = object.iter().filter(|o| **o).count();
        Some(ObjectMask { key, object, support, kept, fallback, unsure })
    }
}

/// One pass's cached isolation and the Plane Cut it was cut by (pass frame), if any.
#[derive(Debug, Default)]
pub struct MaskSlot {
    mask: Mutex<Option<Arc<ObjectMask>>>,
    /// The pass's table cut: isolation takes it as the known table.
    pub table: Option<KnownTable>,
    /// The user set the pass's object in Clean (`PassMeta::object_set`): the whole pass is the
    /// object and nothing is segmented.
    pub object_set: bool,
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
    Arc::new(MaskSlot { mask: Mutex::new(mask), table, object_set })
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
/// never says "on a table" (its note says the plane may not be one).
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
            if m.support.is_some() && m.unsure.is_none() { " · on a table" } else { "" }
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
        (Unsure::CloseCall, _) => "Not sure: another piece was nearly as good a choice",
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
        return ObjectMask { key, object: vec![true; object.len()], support: None, kept: object.len(), fallback: false, unsure };
    }
    let support = seg.support.map(|s| Plane::through(s.point, s.normal));
    ObjectMask { key, object, support, kept, fallback: false, unsure }
}

/// The mask for `points` from `cache`, segmenting (and caching) when the cached one was made for
/// other surfels. A pass whose object the user set keeps every surfel (with its cut table as
/// the support plane) and is never segmented.
pub fn mask_for(cache: &MaskCache, points: &[Oriented]) -> Arc<ObjectMask> {
    let table = cache.table.as_ref();
    let key = mask_key(points.iter().map(|p| p.0), table);
    if cache.object_set {
        let support = table.map(|t| Plane::through(t.plane.point, t.plane.normal));
        return Arc::new(ObjectMask { key, object: vec![true; points.len()], support, kept: points.len(), fallback: false, unsure: None });
    }
    if let Some(m) = cache.lock().ok().and_then(|c| c.clone()).filter(|m| m.key == key && m.object.len() == points.len()) {
        return m;
    }
    let mask = Arc::new(segment(points, table));
    if let Ok(mut c) = cache.lock() {
        *c = Some(Arc::clone(&mask));
    }
    mask
}

/// The last isolation computed for a pass, without waiting or computing (for the interface).
pub fn cached(cache: &MaskCache) -> Option<Arc<ObjectMask>> {
    cache.try_lock().ok().and_then(|c| c.clone())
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
        for unsure in [None, Some(Unsure::PlateEdge), Some(Unsure::OnlyThePlane), Some(Unsure::CloseCall), Some(Unsure::LyingFlat)] {
            let mask = ObjectMask { key: 99, object: object.clone(), support: Some(Plane::through(Vec3::ZERO, Vec3::Z)), kept, fallback: false, unsure };
            assert_eq!(ObjectMask::from_bytes(&mask.to_bytes()), Some(mask));
        }
        // Version 1 (before the unsure state; made by the isolation that cut clean plates).
        let mut old = ObjectMask::everything(5, 20).to_bytes();
        old[4..8].copy_from_slice(&1u32.to_le_bytes());
        assert_eq!(ObjectMask::from_bytes(&old), None);
        // Version 2 (the first clean-iso build: a bare table flagged, a doubtful plane cut).
        old[4..8].copy_from_slice(&2u32.to_le_bytes());
        assert_eq!(ObjectMask::from_bytes(&old), None);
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
