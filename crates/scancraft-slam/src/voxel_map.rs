//! Sparse voxel hash of oriented points: averages every observation that falls in a voxel.

use glam::Vec3;
use crate::voxel_index::CellMap;
use std::collections::hash_map::Entry;

#[derive(Debug, Clone, Copy)]
pub struct Surfel {
    pub position: Vec3,
    pub normal: Vec3,
    pub count: u32,
}

fn key(p: Vec3, voxel_mm: f32) -> [i32; 3] {
    let k = (p / voxel_mm).floor();
    [k.x as i32, k.y as i32, k.z as i32]
}

fn average(p: &mut Vec3, n: &mut Vec3, count: u32, position: Vec3, normal: Vec3) {
    let w = 1.0 / count as f32;
    *p += (position - *p) * w;
    let next = if normal.dot(*n) < 0.0 { -normal } else { normal };
    *n = (*n + (next - *n) * w).normalize_or(*n);
}

/// A single view never needs carving or view counts. Keep its hash
/// buckets between frames and accumulate directly in first-visit order.
#[derive(Default)]
pub(crate) struct FrameSampler {
    cells: CellMap<(usize, u32)>,
}

impl FrameSampler {
    pub fn sample(&mut self, voxel_mm: f32, points: &[(Vec3, Vec3)]) -> Vec<(Vec3, Vec3)> {
        let voxel_mm = voxel_mm.max(1e-3);
        let mut out: Vec<(Vec3, Vec3)> = Vec::with_capacity(self.cells.len().min(points.len()));
        self.cells.clear();
        for &(position, normal) in points {
            match self.cells.entry(key(position, voxel_mm)) {
                Entry::Vacant(slot) => {
                    slot.insert((out.len(), 1));
                    out.push((position, normal));
                }
                Entry::Occupied(mut slot) => {
                    let (i, count) = slot.get_mut();
                    *count += 1;
                    let (p, n) = &mut out[*i];
                    average(p, n, *count, position, normal);
                }
            }
        }
        out
    }
}

/// Points binned on a regular grid; each occupied voxel keeps the mean position and normal.
#[derive(Debug, Clone)]
pub struct VoxelMap {
    voxel_mm: f32,
    cells: CellMap<usize>,
    surfels: Vec<Surfel>,
    /// Per surfel: how often a later view saw through it (see [`carve`](Self::carve)). Shorter
    /// than `surfels` when the newest surfels have never been carved at.
    misses: Vec<u32>,
    /// Per surfel: how many views added to it, and the last view that did (see
    /// [`begin_view`](Self::begin_view)).
    views: Vec<(u32, u32)>,
    /// The current view, 0 before the first [`begin_view`](Self::begin_view): then every
    /// observation counts as a view of its own.
    view: u32,
}

impl VoxelMap {
    pub fn new(voxel_mm: f32) -> Self {
        Self { voxel_mm: voxel_mm.max(1e-3), cells: CellMap::default(), surfels: Vec::new(), misses: Vec::new(), views: Vec::new(), view: 0 }
    }

    pub fn voxel_mm(&self) -> f32 {
        self.voxel_mm
    }

    pub fn len(&self) -> usize {
        self.surfels.len()
    }

    pub fn is_empty(&self) -> bool {
        self.surfels.is_empty()
    }

    pub fn surfels(&self) -> &[Surfel] {
        &self.surfels
    }

    pub fn clear(&mut self) {
        self.cells.clear();
        self.surfels.clear();
        self.misses.clear();
        self.views.clear();
        self.view = 0;
    }

    /// Starts a new view (one frame's observations): until the next call, observations of the
    /// same surfel count as one view in [`views`](Self::views).
    pub fn begin_view(&mut self) {
        self.view = self.view.wrapping_add(1).max(1);
    }

    /// How many views added to surfel `i` (observations before the first
    /// [`begin_view`](Self::begin_view) count one view each).
    pub fn views(&self, i: usize) -> u32 {
        self.views[i].0
    }

    /// Raises surfel `i`'s view count to at least `views` (surface known from elsewhere, such
    /// as a seed from an earlier pass).
    pub fn set_min_views(&mut self, i: usize, views: u32) {
        let v = &mut self.views[i].0;
        *v = (*v).max(views);
    }

    fn count_view(&mut self, i: usize) {
        let (n, last) = &mut self.views[i];
        if self.view == 0 || *last != self.view {
            *n += 1;
            *last = self.view;
        }
    }

    fn push(&mut self, key: [i32; 3], position: Vec3, normal: Vec3) -> usize {
        let i = self.surfels.len();
        self.cells.insert(key, i);
        self.surfels.push(Surfel { position, normal, count: 1 });
        self.views.push((1, self.view));
        i
    }

    fn key(&self, p: Vec3) -> [i32; 3] {
        key(p, self.voxel_mm)
    }

    /// Adds one observation. Returns the surfel index if the voxel was empty before.
    pub fn insert(&mut self, position: Vec3, normal: Vec3) -> Option<usize> {
        let key = self.key(position);
        match self.cells.get(&key) {
            Some(&i) => {
                self.merge(i, position, normal);
                None
            }
            None => Some(self.push(key, position, normal)),
        }
    }

    /// Like [`insert`](Self::insert), but merges into the nearest surfel in the surrounding
    /// voxels when one lies within one voxel size. Plain binning lets sensor noise straddle
    /// voxel boundaries, so a surface observed repeatedly would keep spawning new voxels and
    /// "thicken"; merging keeps roughly one surfel per voxel-size spacing.
    pub fn insert_merging(&mut self, position: Vec3, normal: Vec3) -> Option<usize> {
        let [kx, ky, kz] = self.key(position);
        let mut best: Option<(f32, usize)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(&i) = self.cells.get(&[kx + dx, ky + dy, kz + dz]) {
                        let d = self.surfels[i].position.distance_squared(position);
                        if best.is_none_or(|(bd, _)| d < bd) {
                            best = Some((d, i));
                        }
                    }
                }
            }
        }
        match best {
            Some((d, i)) if d <= self.voxel_mm * self.voxel_mm => {
                self.merge(i, position, normal);
                None
            }
            _ => {
                let key = [kx, ky, kz];
                if let Some(&i) = self.cells.get(&key) {
                    self.merge(i, position, normal);
                    return None;
                }
                Some(self.push(key, position, normal))
            }
        }
    }

    fn merge(&mut self, i: usize, position: Vec3, normal: Vec3) {
        self.count_view(i);
        let s = &mut self.surfels[i];
        s.count += 1;
        average(&mut s.position, &mut s.normal, s.count, position, normal);
    }

    /// Free-space carving: each surfel for which `seen_through` holds (a view measured surface
    /// clearly behind it) collects a miss; surfels with at least as many misses as observations
    /// are removed, so a well-observed surface survives an occasional contradiction while a
    /// one-off noise point does not. Surfel indices change when anything is removed. Returns the
    /// number of surfels removed.
    pub fn carve(&mut self, seen_through: impl FnMut(Vec3) -> bool) -> usize {
        self.carve_below_views(u32::MAX, seen_through)
    }

    /// [`carve`](Self::carve) of only the surfels fewer than `views` views saw
    /// ([`views`](Self::views)).
    pub fn carve_below_views(&mut self, views: u32, mut seen_through: impl FnMut(Vec3) -> bool) -> usize {
        self.misses.resize(self.surfels.len(), 0);
        let mut removed = 0;
        for ((s, m), v) in self.surfels.iter().zip(self.misses.iter_mut()).zip(&self.views) {
            if v.0 < views && seen_through(s.position) {
                *m += 1;
                if *m >= s.count {
                    removed += 1;
                }
            }
        }
        if removed > 0 {
            let keep: Vec<bool> = self.surfels.iter().zip(&self.misses).map(|(s, &m)| m < s.count).collect();
            let mut flags = keep.iter();
            self.surfels.retain(|_| *flags.next().unwrap());
            let mut flags = keep.iter();
            self.misses.retain(|_| *flags.next().unwrap());
            let mut flags = keep.iter();
            self.views.retain(|_| *flags.next().unwrap());
            self.cells.clear();
            for i in 0..self.surfels.len() {
                let key = self.key(self.surfels[i].position);
                self.cells.entry(key).or_insert(i);
            }
        }
        removed
    }

    /// Bins a batch of oriented points into a fresh map (used to subsample frames).
    pub fn from_points(voxel_mm: f32, points: impl IntoIterator<Item = (Vec3, Vec3)>) -> Self {
        let mut map = Self::new(voxel_mm);
        for (p, n) in points {
            map.insert(p, n);
        }
        map
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reused_sampler_is_a_fresh_map_at_every_pitch() {
        let mut sampler = FrameSampler::default();
        let data: Vec<_> = (0..10000).map(|i| {
            let p = Vec3::new((i % 41) as f32 - 20., (i % 19) as f32, (i % 7) as f32) * 0.1;
            (p, (p + Vec3::X).normalize_or_zero() * if i % 2 == 0 { -1. } else { 1. })
        }).collect();
        for (pitch, n) in [(0.5, 8000), (3., 2500), (0., 0), (0.3, 10000)] {
            let fresh = VoxelMap::from_points(pitch, data[..n].iter().copied());
            let actual = sampler.sample(pitch, &data[..n]);
            assert_eq!(actual.len(), fresh.len());
            let bits = |v: Vec3| v.to_array().map(f32::to_bits);
            for ((p, normal), s) in actual.into_iter().zip(fresh.surfels()) {
                assert_eq!((bits(p), bits(normal)), (bits(s.position), bits(s.normal)));
            }
        }
    }

    #[test]
    fn averages_observations_per_voxel() {
        let mut map = VoxelMap::new(2.0);
        assert!(map.insert(Vec3::new(0.5, 0.5, 0.5), Vec3::Z).is_some());
        assert!(map.insert(Vec3::new(1.5, 1.5, 1.5), Vec3::Z).is_none());
        assert!(map.insert(Vec3::new(2.5, 0.5, 0.5), Vec3::Z).is_some());
        assert_eq!(map.len(), 2);
        let s = map.surfels()[0];
        assert_eq!(s.count, 2);
        assert!((s.position - Vec3::splat(1.0)).length() < 1e-6);
        // Flipped normals don't cancel out.
        map.insert(Vec3::new(1.0, 1.0, 1.0), -Vec3::Z);
        assert!(map.surfels()[0].normal.dot(Vec3::Z) > 0.99);
    }

    #[test]
    fn carving_removes_points_seen_through_more_often_than_seen() {
        let mut map = VoxelMap::new(1.0);
        for _ in 0..3 {
            map.insert(Vec3::new(0.5, 0.5, 0.5), Vec3::Z); // observed three times
        }
        map.insert(Vec3::new(5.5, 0.5, 0.5), Vec3::Z); // observed once
        let through = |p: Vec3| p.x < 10.0;
        assert_eq!(map.carve(through), 1, "the single observation goes at the first contradiction");
        assert_eq!(map.len(), 1);
        assert_eq!(map.carve(through), 0);
        assert_eq!(map.carve(through), 1, "the well-observed one only after three");
        assert!(map.is_empty());
        // Carved voxels can be observed again.
        assert!(map.insert(Vec3::new(0.5, 0.5, 0.5), Vec3::Z).is_some());
    }

    #[test]
    fn views_count_frames_not_points_and_only_unconfirmed_surfels_are_carved_below_views() {
        let mut map = VoxelMap::new(1.0);
        // One view with three points in one voxel, then two more views of it.
        map.begin_view();
        for _ in 0..3 {
            map.insert(Vec3::new(0.5, 0.5, 0.5), Vec3::Z);
        }
        map.insert(Vec3::new(5.5, 0.5, 0.5), Vec3::Z);
        assert_eq!((map.views(0), map.surfels()[0].count), (1, 3));
        for _ in 0..2 {
            map.begin_view();
            map.insert(Vec3::new(0.5, 0.5, 0.5), Vec3::Z);
        }
        assert_eq!((map.views(0), map.views(1)), (3, 1));
        // Carving below 3 views leaves the surfel three views saw alone, however often.
        for _ in 0..10 {
            map.carve_below_views(3, |_| true);
        }
        assert_eq!(map.len(), 1);
        assert_eq!(map.views(0), 3, "views follow the surfels through the removal");
        // Untagged observations count one view each; a seed can be marked as confirmed.
        let mut plain = VoxelMap::new(1.0);
        plain.insert(Vec3::ZERO, Vec3::Z);
        plain.insert(Vec3::ZERO, Vec3::Z);
        assert_eq!(plain.views(0), 2);
        plain.set_min_views(0, 1000);
        assert_eq!(plain.views(0), 1000);
    }

    #[test]
    fn merging_absorbs_noise_across_voxel_boundaries() {
        let mut map = VoxelMap::new(0.5);
        // A point near a voxel corner, then noisy re-observations just across the boundaries.
        map.insert_merging(Vec3::new(0.49, 0.49, 0.49), Vec3::Z);
        for d in [0.02f32, -0.03, 0.04, 0.01] {
            map.insert_merging(Vec3::new(0.5 + d, 0.5 - d, 0.5 + d), Vec3::Z);
        }
        assert_eq!(map.len(), 1);
        // A genuinely new point one voxel away still creates a surfel.
        assert!(map.insert_merging(Vec3::new(1.3, 0.5, 0.5), Vec3::Z).is_some());
    }
}
