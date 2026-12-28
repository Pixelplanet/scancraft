//! Which slots the frames need, and whether they fit the memory budget.

use crate::config::{TsdfConfig, TsdfError};
use crate::cpu::Voxel;
use crate::frame::{decode_normal, pose_rotation, FrameParams, FrameTexels};
use crate::memory::PeakEstimate;
use glam::{IVec3, Vec3};
use rayon::prelude::*;
use scancraft_core::Transform;
use std::cmp::Ordering;
use std::collections::HashMap;
use std::mem::size_of;
use std::time::Instant;

/// Voxels per brick side.
pub const BRICK: i32 = 8;
pub const SLOT_VOXELS: usize = (BRICK * BRICK * BRICK) as usize;
/// Bricks lie in `-BRICK_LIMIT..BRICK_LIMIT` on every axis (±209 m at 0.4 mm). Surface beyond that
/// can only come from a broken pose and gets no slots.
pub const BRICK_LIMIT: i32 = 1 << 16;

/// One direction of one brick. Sorted by brick x, y, z, then direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SlotKey {
    pub brick: IVec3,
    /// 0..5 = +X -X +Y -Y +Z -Z (world).
    pub dir: u8,
}

impl Ord for SlotKey {
    fn cmp(&self, o: &Self) -> Ordering {
        (self.brick.to_array(), self.dir).cmp(&(o.brick.to_array(), o.dir))
    }
}

impl PartialOrd for SlotKey {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

/// What one frame does in one brick.
#[derive(Clone, Copy, Default)]
struct Touch {
    /// Directions whose band reaches into the brick.
    dirs: u8,
    /// Area of the surface pixels inside the brick, mm².
    area: f32,
    /// By the direction the surface mainly faces: the grid edges those pixels cross (their area
    /// times |n|₁ / h²), the number of mesh vertices to expect.
    crossings: [f32; 6],
}

fn frame_touches(f: &FrameTexels, p: &FrameParams, pose: &Transform) -> HashMap<IVec3, Touch> {
    let (w, h) = (f.width as usize, f.height as usize);
    let [fx, fy, cx, cy] = p.fx_fy_cx_cy;
    let [voxel, tau, _, scale] = p.h_tau_cap_scale;
    let side = voxel * BRICK as f32;
    let rot = pose_rotation(pose).as_mat3();
    let limit = (BRICK_LIMIT - 1) as f32;
    let rows = 16;
    (0..h.div_ceil(rows))
        .into_par_iter()
        .map(|chunk| {
            let mut out: HashMap<IVec3, Touch> = HashMap::new();
            // Neighbouring pixels mostly touch the same bricks with the same directions.
            let mut last = (IVec3::MAX, IVec3::MAX, 0u8);
            for v in chunk * rows..((chunk + 1) * rows).min(h) {
                for u in ((v & 1)..w).step_by(2) {
                    let [word, normal] = f.texels[v * w + u];
                    let dirs = (word >> 16) as u8;
                    if dirs == 0 {
                        continue;
                    }
                    let d = (word & 0xffff) as f32 * scale;
                    let on = Vec3::new((u as f32 - cx) / fx, 1.0, -(v as f32 - cy) / fy);
                    let n_sensor = decode_normal(normal);
                    let n = rot * n_sensor;
                    let q = rot * (on * d) + pose.translation;

                    let reach = n.abs() * tau + 0.5 * voxel;
                    let lo = ((q - reach) / side).floor();
                    let hi = ((q + reach) / side).floor();
                    if !(lo.min_element() >= -limit && hi.max_element() < limit) {
                        continue;
                    }
                    let (lo, hi) = (lo.as_ivec3(), hi.as_ivec3());
                    if (lo, hi, dirs) != last {
                        for x in lo.x..=hi.x {
                            for y in lo.y..=hi.y {
                                for z in lo.z..=hi.z {
                                    out.entry(IVec3::new(x, y, z)).or_default().dirs |= dirs;
                                }
                            }
                        }
                        last = (lo, hi, dirs);
                    }

                    // The pixel's share of the surface (this one stands for two).
                    let area = 2.0 * d * d / (fx * fy) / (-n_sensor.dot(on)).max(0.05);
                    let a = n.abs();
                    let axis = if a.x >= a.y && a.x >= a.z { 0 } else if a.y >= a.z { 1 } else { 2 };
                    let main = 2 * axis + (n[axis] < 0.0) as usize;
                    let t = out.entry((q / side).floor().as_ivec3()).or_default();
                    t.area += area;
                    t.crossings[main] += area * (a.x + a.y + a.z) / (voxel * voxel);
                }
            }
            out
        })
        .reduce(HashMap::new, |a, b| {
            let (mut a, b) = if a.len() >= b.len() { (a, b) } else { (b, a) };
            for (k, t) in b {
                let e = a.entry(k).or_default();
                e.dirs |= t.dirs;
                e.area += t.area;
                for (x, y) in e.crossings.iter_mut().zip(t.crossings) {
                    *x += y;
                }
            }
            a
        })
}

fn keys_of(brick: IVec3, dirs: u8) -> impl Iterator<Item = SlotKey> {
    (0..6).filter(move |d| dirs >> d & 1 == 1).map(move |dir| SlotKey { brick, dir })
}

/// The slots one frame's surface pixels need, sorted, without duplicates. `pose` is the sensor to
/// world pose the frame was prepared with.
pub fn touched_slots(f: &FrameTexels, p: &FrameParams, pose: &Transform) -> Vec<SlotKey> {
    let mut keys: Vec<SlotKey> = frame_touches(f, p, pose).into_iter().flat_map(|(b, t)| keys_of(b, t.dirs)).collect();
    keys.par_sort_unstable();
    keys
}

/// A fixed slot set for a volume.
#[derive(Debug, Clone, Default)]
pub struct SlotPlan {
    /// Sorted, without duplicates.
    pub keys: Vec<SlotKey>,
    pub voxel_mm: f32,
    pub peak: PeakEstimate,
    /// Surface in bricks that only one frame touched, which get no slots.
    pub lost_area_mm2: f64,
    /// Time spent on finding the slots, s.
    pub seconds: f64,
}

#[derive(Clone, Copy, Default)]
struct BrickCount {
    frames: u32,
    dirs: u8,
    /// Surface area the last frame saw here.
    area: f32,
    /// Per facing direction, sums over the frames of the crossings and of their squares. The
    /// quotient is a mean that favours the frames that saw most of the brick.
    crossings: [[f32; 2]; 6],
}

/// Collects the slots of a pass frame by frame at one voxel size. Use [`plan_slots`] when all
/// prepared frames are at hand.
pub struct SlotCounter {
    voxel_mm: f32,
    bricks: HashMap<IVec3, BrickCount>,
    seconds: f64,
}

impl SlotCounter {
    /// Panics if the voxel size is not between [`MIN_VOXEL_MM`](crate::MIN_VOXEL_MM) and
    /// [`MAX_VOXEL_MM`](crate::MAX_VOXEL_MM).
    pub fn new(voxel_mm: f32) -> Self {
        assert!(TsdfConfig::check_voxel(voxel_mm).is_ok(), "voxel size of {voxel_mm} mm");
        Self { voxel_mm, bricks: HashMap::new(), seconds: 0.0 }
    }

    /// `p` may have been prepared for another voxel size.
    pub fn add(&mut self, f: &FrameTexels, p: &FrameParams, pose: &Transform) {
        let t = Instant::now();
        for (b, t) in frame_touches(f, &p.with_voxel(self.voxel_mm), pose) {
            let e = self.bricks.entry(b).or_default();
            e.frames += 1;
            e.dirs |= t.dirs;
            e.area = t.area;
            for (x, y) in e.crossings.iter_mut().zip(t.crossings) {
                x[0] += y;
                x[1] += y * y;
            }
        }
        self.seconds += t.elapsed().as_secs_f64();
    }

    /// The slots of all bricks that at least two frames touched, and the memory they will need.
    /// `spool_bytes` is what the prepared frames take in RAM.
    pub fn finish(self, spool_bytes: u64) -> SlotPlan {
        let t = Instant::now();
        let mut keys = Vec::new();
        let mut lost_area_mm2 = 0f64;
        // Per brick layer along x: bricks and expected mesh vertices.
        let mut layers: HashMap<i32, (u64, f64)> = HashMap::new();
        for (&b, c) in &self.bricks {
            if c.frames < 2 {
                lost_area_mm2 += c.area as f64;
                continue;
            }
            keys.extend(keys_of(b, c.dirs));
            let l = layers.entry(b.x).or_default();
            l.0 += 1;
            l.1 += c.crossings.iter().filter(|x| x[0] > 0.0).map(|x| (x[1] / x[0]) as f64).sum::<f64>();
        }
        keys.par_sort_unstable();
        keys.shrink_to_fit();
        let pair = |x: &i32| layers[x].0 + layers.get(&(x + 1)).map_or(0, |l| l.0);
        let resolve = layers.keys().map(pair).max().unwrap_or(0) * RESOLVED_BRICK_BYTES as u64;
        let peak = PeakEstimate {
            slots: slot_bytes(keys.len()),
            resolve,
            spool: spool_bytes,
            readback: 0,
            mesh: mesh_bytes(layers.values().map(|l| l.1).sum(), layers.values().map(|l| l.1).fold(0.0, f64::max), resolve),
        };
        SlotPlan { keys, voxel_mm: self.voxel_mm, peak, lost_area_mm2, seconds: self.seconds + t.elapsed().as_secs_f64() }
    }
}

/// Finds the slots for `frames` (prepared at any voxel size, all kept in RAM) at the finest voxel
/// size of [`TsdfConfig::ladder`] that fits the budget.
pub fn plan_slots<'a, I>(frames: I, cfg: &TsdfConfig) -> Result<SlotPlan, TsdfError>
where
    I: IntoIterator<Item = (&'a FrameTexels, &'a FrameParams, &'a Transform)> + Clone,
{
    TsdfConfig::check_voxel(cfg.voxel_mm)?;
    let spool = frames.clone().into_iter().map(|(f, ..)| size_of_val(&f.texels[..]) as u64).sum();
    let mut seconds = 0.0;
    let mut error = None;
    for voxel in cfg.ladder() {
        let mut counter = SlotCounter::new(voxel);
        for (f, p, pose) in frames.clone() {
            counter.add(f, p, pose);
        }
        let mut plan = counter.finish(spool);
        seconds += plan.seconds;
        plan.seconds = seconds;
        match check_budget(&plan, cfg) {
            Ok(()) => return Ok(plan),
            Err(e) => error = Some(e),
        }
    }
    Err(error.expect("the ladder has at least one step"))
}

pub(crate) fn check_budget(plan: &SlotPlan, cfg: &TsdfConfig) -> Result<(), TsdfError> {
    let bytes = plan.peak.total();
    if bytes > cfg.budget_bytes {
        return Err(TsdfError::OverBudget { slots: plan.keys.len(), bytes, budget: cfg.budget_bytes });
    }
    Ok(())
}

pub(crate) fn slot_bytes(slots: usize) -> u64 {
    (slots * (size_of::<[Voxel; SLOT_VOXELS]>() + size_of::<SlotKey>())) as u64
}

/// One brick of the resolved field with its place in the layer list.
pub(crate) const RESOLVED_BRICK_BYTES: usize = SLOT_VOXELS * size_of::<f32>() + size_of::<(IVec3, Box<[f32; SLOT_VOXELS]>)>();

/// Peak of [`scancraft_mesh::BlockMesher`] for `vertices` in all and at most `layer` of them in one
/// brick layer, on top of the resolved layers (which are gone when the last step runs). A sheet has
/// two triangles per vertex.
fn mesh_bytes(vertices: f64, layer: f64, resolve: u64) -> u64 {
    const V: f64 = size_of::<Vec3>() as f64;
    const T: f64 = 2.0 * size_of::<[u32; 3]>() as f64;
    // Growing by a quarter at a time leaves an eighth unused on average.
    let lists = (V + T) * 1.125;
    // Meshing a layer: its keyed vertices per block, the sorted copy or the index with the new
    // triangles, and the block's own triangles.
    let one_layer = 1.4 * (24.0 + 12.0) + 40.0;
    // Fragment filter: parent, count, root per triangle, renumbering, and the compacted lists. The
    // finished mesh (68 bytes per vertex with its triangles and the normals being summed) is
    // smaller than this.
    let filter = 4.0 + 8.0 + 2.0 * 4.0 + 4.0 + V + T;
    (vertices * lists + (vertices * filter - resolve as f64).max(layer * one_layer)) as u64
}
