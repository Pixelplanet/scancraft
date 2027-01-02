//! The Clean stage's removal preview: what a Clean tool would delete, shown red over the normal
//! colours before Apply, with a count ("Deletes 12.3 k of 94 k points").
//!
//! A [`Proposal`] holds, for every shown pass (and the shown merged model) the tool works on, the
//! surface it decided on (own frame), one bit per point (deleted or kept) or, for Downsample, the
//! surface that replaces it, and a preview layer: the points placed into the project frame with
//! the deleted ones marked ([`GpuPoint::marked`]), which the renderer tints red. It is computed
//! in the background whenever the tool's settings or the shown passes change
//! (`ScanCraftApp::refresh_proposal`), and Apply puts exactly what it shows in place through
//! `apply_cleaned` (one undo step), so preview and result cannot differ.
//!
//! The same mechanism shows, in Clean with no tool open, what the automatic object isolation
//! would leave out of Merge, Align and Make Solid for the passes whose object the user has not
//! set ([`Spec::AutoIsolation`]).

use std::hash::{Hash, Hasher};
use std::sync::Arc;

use glam::Vec3;
use rayon::prelude::*;
use scancraft_core::{BoundingBox, PointCloud, Transform};
use scancraft_fusion::VoxelFilter;
use scancraft_render::GpuPoint;

use crate::isolation::{self, MaskCache};
use crate::model::{thousands, CleanTarget};
use crate::project::{self, PassSource};

/// The median of `v` (sorted in place), 0 when empty.
fn median_of(v: &mut [f32]) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let mid = v.len() / 2;
    *v.select_nth_unstable_by(mid, f32::total_cmp).1
}

/// Remove Strays: Make Solid's laser-stray test (`scancraft_mesh::solid::behind_strays`) with
/// Make Solid's numbers: surface searched within 2 mm across, 0.4-1.6 mm in front.
pub const STRAY_RADIUS_MM: f32 = 2.0;
pub const STRAY_MIN_MM: f32 = 0.4;
pub const STRAY_MAX_MM: f32 = 1.6;

/// What a proposal decides.
#[derive(Clone, Debug, PartialEq)]
pub enum Spec {
    /// Statistical outliers: a point goes when its mean distance to its `k` nearest neighbours is
    /// above the mean of that over the surface plus `sigma` standard deviations. (Merge has the same
    /// limit, but keeps the points of sparse faces.)
    Outliers { k: usize, sigma: f32 },
    /// Laser-line strays behind the surface, on each pass's own points (passes only).
    Strays,
    /// Everything outside the box (project frame).
    Crop { min: [f32; 3], max: [f32; 3] },
    /// Points averaged on a voxel grid (project frame): the surface is replaced, not thinned.
    Downsample { voxel_mm: f32 },
    /// The automatic object isolation of passes whose object the user has not set: what Merge,
    /// Align and Make Solid leave out (passes only; nothing is applied).
    AutoIsolation,
    /// Points marked by hand with Select Points: what goes is the marked points or everything
    /// else, per target one bit per point in the target's own order.
    Select { marks: Arc<SelectMarks> },
}

/// What Select Points deletes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Goes {
    /// The marked points.
    Marked,
    /// Everything except the marked points.
    EverythingElse,
}

/// What Select Points does with the marks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SelectAction {
    /// Delete the marked points (or everything else).
    Delete,
    /// Move the marked points onto a plane or cylinder fitted to them.
    Flatten,
    /// Take the noise out of the marked points along their normals.
    Smooth,
    /// Fill the gap inside the marks with new points.
    Fill,
}

impl SelectAction {
    /// The button label.
    pub fn name(self) -> &'static str {
        match self {
            SelectAction::Delete => "Delete",
            SelectAction::Flatten => "Flatten",
            SelectAction::Smooth => "Smooth",
            SelectAction::Fill => "Fill Gap",
        }
    }

    /// All four, for the card's row.
    pub const ALL: [SelectAction; 4] = [SelectAction::Delete, SelectAction::Flatten, SelectAction::Smooth, SelectAction::Fill];
}

/// The preview colour of a filled point (Select Points' Fill Gap): teal.
pub const FILLED_COLOUR: [u8; 4] = [64, 224, 208, 255];

/// The preview colour a moved point shades to (orange), by how far it moves.
pub const MOVED_COLOUR: [u8; 3] = [255, 160, 40];

/// The hand marks a Select Points proposal reads. `version` changes with every stroke; the
/// proposal's key hashes it (and each target's mark count), never the bits themselves, so the
/// per-frame key stays cheap however many points are marked.
#[derive(Clone, Debug, PartialEq)]
pub struct SelectMarks {
    pub version: u64,
    pub goes: Goes,
    /// What the tool does with the marks.
    pub action: SelectAction,
    /// Flatten: the surface to fit.
    pub surface: scancraft_align::repair::FlatSurface,
    /// Smooth: the strength, 1-6.
    pub strength: u32,
    /// Fill: the widest gap to fill, mm.
    pub widest_mm: f32,
    /// One entry per shown target: its marks in the target's own point order.
    pub entries: Vec<(CleanTarget, Arc<Vec<u8>>)>,
}

impl Spec {
    /// Same kind of decision (settings aside): a stale proposal of the same kind may still be
    /// shown while the new one is computed. Select Points' actions are different kinds.
    pub fn same_kind(&self, other: &Spec) -> bool {
        match (self, other) {
            (Spec::Select { marks: a }, Spec::Select { marks: b }) => a.action == b.action,
            _ => std::mem::discriminant(self) == std::mem::discriminant(other),
        }
    }

    /// Works on passes only (the merged model is left as it is).
    pub fn passes_only(&self) -> bool {
        matches!(self, Spec::Strays | Spec::AutoIsolation)
    }

    /// Decides what the object is: Apply marks the passes it changed as "object set by you".
    /// Only Select Points' Delete with Everything else does.
    pub fn decides_object(&self) -> bool {
        match self {
            Spec::Crop { .. } => true,
            Spec::Select { marks } => marks.action == SelectAction::Delete && marks.goes == Goes::EverythingElse,
            _ => false,
        }
    }

    /// The status-line label of the job that applies it, its undo label and the noun of the
    /// points it removes ("outlier points removed").
    pub fn labels(&self) -> (&'static str, &'static str, &'static str) {
        match self {
            Spec::Outliers { .. } => ("Removing outliers", "Remove Outliers", "outlier"),
            Spec::Strays => ("Removing strays", "Remove Strays", "stray"),
            Spec::Crop { .. } => ("Cropping", "Crop", "cropped"),
            Spec::Downsample { .. } => ("Downsampling", "Downsample", "merged"),
            Spec::AutoIsolation => ("Accepting the object", "Accept Object", "left-out"),
            Spec::Select { marks } => match marks.action {
                SelectAction::Delete => match marks.goes {
                    Goes::Marked => ("Deleting marked points", "Select Points", "marked"),
                    Goes::EverythingElse => ("Deleting everything else", "Select Points", "unmarked"),
                },
                SelectAction::Flatten => ("Flattening marked points", "Flatten Points", "marked"),
                SelectAction::Smooth => ("Smoothing marked points", "Smooth Points", "marked"),
                SelectAction::Fill => ("Filling the gap", "Fill Gap", "marked"),
            },
        }
    }

    fn hash_into(&self, h: &mut impl Hasher) {
        std::mem::discriminant(self).hash(h);
        match self {
            Spec::Outliers { k, sigma } => (k, sigma.to_bits()).hash(h),
            Spec::Strays | Spec::AutoIsolation => {}
            Spec::Crop { min, max } => (min.map(f32::to_bits), max.map(f32::to_bits)).hash(h),
            Spec::Downsample { voxel_mm } => voxel_mm.to_bits().hash(h),
            Spec::Select { marks } => {
                (marks.version, marks.goes, marks.action, marks.surface, marks.strength, marks.widest_mm.to_bits()).hash(h);
                for (target, bits) in &marks.entries {
                    (target, bits.len()).hash(h);
                }
            }
        }
    }
}

/// One target as the job reads it (gathered on the interface thread, cheap clones).
#[derive(Clone)]
pub enum Source {
    /// A pass: its surface source, project <- pass and its isolation cache.
    Pass { source: PassSource, transform: Transform, mask: MaskCache },
    /// The merged model (project frame).
    Merged(Arc<PointCloud>),
}

/// One target of a proposal, with what identifies its current content.
#[derive(Clone)]
pub struct Input {
    pub target: CleanTarget,
    pub name: String,
    pub source: Source,
    /// The target's shown layer generation and point count when the input was read.
    pub generation: u64,
    pub len: usize,
    /// The tool leaves this target alone, and why ("not scanned with laser lines").
    pub skip: Option<&'static str>,
}

/// A proposal's key: the spec and every target's content (layer generation and size, placement,
/// and for the automatic isolation which isolation cache it reads).
pub fn key(spec: &Spec, inputs: &[Input]) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    spec.hash_into(&mut h);
    for i in inputs {
        i.target.hash(&mut h);
        (i.generation, i.len, i.skip).hash(&mut h);
        if let Source::Pass { transform, mask, .. } = &i.source {
            for v in transform.translation.to_array().into_iter().chain(transform.rotation.to_array()).chain(transform.scale.to_array()) {
                v.to_bits().hash(&mut h);
            }
            if matches!(spec, Spec::AutoIsolation) {
                (Arc::as_ptr(mask) as usize).hash(&mut h);
            }
        }
    }
    h.finish()
}

/// What a tool does to one target.
#[derive(Clone, Debug)]
pub enum Outcome {
    /// One flag per point of the surface: deleted.
    Remove(Vec<bool>),
    /// The surface replaced by this one (own frame).
    Replace(PointCloud),
    /// The surface repaired by hand: the original points in their order (moved ones at their new
    /// places), then the filled points appended.
    Repair {
        /// The repaired surface (own frame).
        cloud: PointCloud,
        /// (index, mm moved) of every point that moved, for the preview's colouring.
        moved: Vec<(u32, f32)>,
        /// Points added (filled).
        added: usize,
        /// Marked points left alone (over the move limit or without enough neighbours).
        left: usize,
        /// Largest move, mm.
        largest_mm: f32,
    },
}

/// One target's part of a proposal.
pub struct Part {
    pub target: CleanTarget,
    pub name: String,
    /// The surface it was decided on, in its own frame (the pass frame; the project frame for
    /// the merged model).
    pub own: Arc<PointCloud>,
    pub outcome: Outcome,
    /// Points deleted (for Downsample: points before minus after).
    pub removed: usize,
    /// The preview paints into the points' colour bytes (repair tints, filled points teal), so
    /// the view must show vertex colours for it to be seen.
    pub shows_colours: bool,
    /// The preview: the surface placed into the project frame, deleted points marked (for
    /// Downsample, the replacing surface). The automatic isolation leaves its points unmarked
    /// when it is not sure, so a doubtful choice is not painted as an error.
    pub layer: Arc<Vec<GpuPoint>>,
    /// The automatic isolation did not find a sure object for this pass: its preview keeps the
    /// normal colours (the count still says what Accept would delete).
    pub unsure: bool,
    /// The layer generation of the target the part was made for.
    pub made_for: u64,
    /// A layer generation of the preview's own (given on the interface thread).
    pub generation: u64,
}

impl Part {
    pub fn before(&self) -> usize {
        self.own.len()
    }

    pub fn after(&self) -> usize {
        match &self.outcome {
            Outcome::Remove(_) => self.own.len() - self.removed,
            Outcome::Replace(c) => c.len(),
            Outcome::Repair { cloud, .. } => cloud.len(),
        }
    }

    /// Apply would change this target.
    pub fn changes(&self) -> bool {
        match &self.outcome {
            Outcome::Remove(_) => self.removed > 0,
            Outcome::Replace(c) => c.len() != self.own.len(),
            Outcome::Repair { moved, added, .. } => !moved.is_empty() || *added > 0,
        }
    }

    /// The cleaned surface (own frame), `None` when the tool changes nothing here.
    pub fn result(&self) -> Option<PointCloud> {
        match &self.outcome {
            Outcome::Remove(remove) => (self.removed > 0).then(|| PointCloud::from_points(self.own.points.iter().zip(remove).filter(|(_, r)| !**r).map(|(p, _)| *p).collect())),
            Outcome::Replace(c) => (c.len() != self.own.len()).then(|| c.clone()),
            Outcome::Repair { cloud, .. } => self.changes().then(|| cloud.clone()),
        }
    }
}

/// What a Clean tool would do to the shown targets.
pub struct Proposal {
    pub key: u64,
    pub spec: Spec,
    pub parts: Vec<Part>,
    /// Shown targets the tool leaves alone, with why ("Merged model (passes only)").
    pub skipped: Vec<String>,
}

impl Proposal {
    pub fn removed(&self) -> usize {
        self.parts.iter().map(|p| p.removed).sum()
    }

    pub fn before(&self) -> usize {
        self.parts.iter().map(|p| p.before()).sum()
    }

    pub fn after(&self) -> usize {
        self.parts.iter().map(|p| p.after()).sum()
    }

    /// "Deletes 12.3 k of 94 k points" (summed over the shown targets; for Downsample "94 k → 21 k
    /// points"; for the repair actions what moves or comes).
    pub fn summary(&self) -> String {
        match &self.spec {
            Spec::Downsample { .. } => format!("{} → {} points", thousands(self.before()), thousands(self.after())),
            Spec::AutoIsolation => format!("Leaves out {} of {} points", thousands(self.removed()), thousands(self.before())),
            Spec::Select { marks } if marks.action != SelectAction::Delete => {
                let (moved, added, left, largest, median) = self.repair_totals();
                match marks.action {
                    SelectAction::Fill => format!("Fills with {} new points", thousands(added)),
                    _ => format!(
                        "Moves {} points, median {median:.2}, largest {largest:.2} mm{}",
                        thousands(moved),
                        if left > 0 { format!(" · {left} left") } else { String::new() }
                    ),
                }
            }
            _ => format!("Deletes {} of {} points", thousands(self.removed()), thousands(self.before())),
        }
    }

    /// The repair actions' totals over the parts: (points moved, points added, points left,
    /// largest move mm, median move mm).
    fn repair_totals(&self) -> (usize, usize, usize, f32, f32) {
        let (mut moved, mut added, mut left, mut largest) = (0usize, 0usize, 0usize, 0.0f32);
        let mut dists: Vec<f32> = Vec::new();
        for part in &self.parts {
            if let Outcome::Repair { moved: m, added: a, left: l, largest_mm, .. } = &part.outcome {
                moved += m.len();
                added += a;
                left += l;
                largest = largest.max(*largest_mm);
                dists.extend(m.iter().map(|(_, d)| *d));
            }
        }
        (moved, added, left, largest, median_of(&mut dists))
    }

    /// The part for `target`, if the proposal covers it.
    pub fn part(&self, target: CleanTarget) -> Option<&Part> {
        self.parts.iter().find(|p| p.target == target)
    }
}

/// Per point of `points`: mean distance to its `k` nearest neighbours above mean + `sigma` sd
/// over all points. This is the plain limit of Merge's statistical outlier step
/// (`scancraft_align::merge`); Merge also keeps the points of sparse faces, which needs normals.
pub fn outlier_flags(points: &[Vec3], k: usize, sigma: f32) -> Vec<bool> {
    if points.len() <= k + 1 {
        return vec![false; points.len()];
    }
    let index = scancraft_align::cloud::Index::new(points.to_vec());
    let mean: Vec<f32> = points
        .par_iter()
        .map(|&p| {
            let nn = index.nearest_n(p, k + 1);
            let d: f32 = nn.iter().skip(1).map(|(d, _)| d.sqrt()).sum();
            d / (nn.len().max(2) - 1) as f32
        })
        .collect();
    let mu = mean.iter().sum::<f32>() / mean.len() as f32;
    let sd = (mean.iter().map(|m| (m - mu) * (m - mu)).sum::<f32>() / mean.len() as f32).sqrt();
    let limit = mu + sigma * sd;
    mean.into_iter().map(|m| m > limit).collect()
}

/// Per point of `cloud`: a laser stray behind the surface (Make Solid's test on this surface
/// alone, with its facing guard [`scancraft_mesh::solid::STRAY_FACING_DEG`]). Points without a
/// usable normal are kept and take no part in the test.
pub fn stray_flags(cloud: &PointCloud) -> Vec<bool> {
    let usable: Vec<usize> = (0..cloud.len())
        .filter(|&i| {
            let p = &cloud.points[i];
            let n = Vec3::from(p.normal);
            Vec3::from(p.position).is_finite() && n.is_finite() && n.length() > 1e-3
        })
        .collect();
    let oriented: Vec<(Vec3, Vec3)> = usable.iter().map(|&i| (Vec3::from(cloud.points[i].position), Vec3::from(cloud.points[i].normal).normalize())).collect();
    let stray = scancraft_mesh::solid::behind_strays(&oriented, STRAY_RADIUS_MM, STRAY_MIN_MM, STRAY_MAX_MM);
    let mut flags = vec![false; cloud.len()];
    for (k, &i) in usable.iter().enumerate() {
        flags[i] = stray[k];
    }
    flags
}

/// The normals a repair reads, and whether the cloud's own are real: the orient tools' test on
/// the whole cloud (`app_orient::with_real_normals`). When they are placeholders, normals are
/// estimated near the marks only (the marks' box + 30 mm); the rest keep the `[0, 0, 1]`
/// placeholder, and filled points store it too, so the helper keeps recognising the cloud.
fn repair_normals(cloud: &PointCloud, marks: &[u8]) -> (Vec<Vec3>, bool) {
    let missing = cloud.points.iter().filter(|p| p.normal == [0.0, 0.0, 1.0] || p.normal == [0.0; 3]).count();
    if cloud.points.is_empty() || missing * 20 <= cloud.points.len() * 19 {
        return (cloud.points.par_iter().map(|p| Vec3::from(p.normal)).collect(), true);
    }
    let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
    for (i, p) in cloud.points.iter().enumerate() {
        if marks.get(i).copied().unwrap_or(0) == 0 {
            continue;
        }
        let q = Vec3::from(p.position);
        lo = lo.min(q);
        hi = hi.max(q);
    }
    let mut normals = vec![Vec3::Z; cloud.points.len()];
    if !lo.is_finite() {
        return (normals, false);
    }
    lo -= Vec3::splat(30.0);
    hi += Vec3::splat(30.0);
    let ids: Vec<usize> = (0..cloud.points.len())
        .filter(|&i| {
            let q = Vec3::from(cloud.points[i].position);
            q.x >= lo.x && q.x <= hi.x && q.y >= lo.y && q.y <= hi.y && q.z >= lo.z && q.z <= hi.z
        })
        .collect();
    let positions: Vec<[f32; 3]> = ids.iter().map(|&i| cloud.points[i].position).collect();
    let estimated = scancraft_io::normals::estimate_normals(&positions, &scancraft_io::NormalEstimation::default());
    for (k, &i) in ids.iter().enumerate() {
        normals[i] = Vec3::from(estimated[k]);
    }
    (normals, false)
}

/// Decides one target: its part, or why the tool leaves it alone. `marks_only` paints a repair's
/// marks and repairs nothing (the picture under a refusal).
fn decide(spec: &Spec, input: &Input, marks_only: bool) -> Result<Result<Part, &'static str>, String> {
    if let Some(why) = input.skip {
        return Ok(Err(why));
    }
    let (own, transform, mask) = match &input.source {
        Source::Pass { source, transform, mask } => {
            // An edited pass's surface is shared, not cloned (decide only reads it); the other
            // sources are read through `editable`, which builds or rewrites what they hold.
            let own = match source {
                PassSource::Edited { surface, .. } => Arc::clone(surface),
                _ => Arc::new(source.editable()?),
            };
            (own, Some(*transform), Some(mask))
        }
        Source::Merged(cloud) => {
            if spec.passes_only() {
                return Ok(Err("passes only"));
            }
            (Arc::clone(cloud), None, None)
        }
    };
    let placed = || match &transform {
        Some(t) => PointCloud::from_points(project::place(own.points.clone(), t)),
        None => (*own).clone(),
    };
    let positions = || own.points.iter().map(|p| Vec3::from(p.position)).collect::<Vec<Vec3>>();
    let mut unsure = false;
    // The Select marks of this target (one bit per point), for the preview's colouring too.
    let select_bits: Option<&[u8]> = match *spec {
        Spec::Select { ref marks } => marks
            .entries
            .iter()
            .find(|(t, _)| *t == input.target)
            .map(|(_, b)| b.as_slice()),
        _ => None,
    };
    let outcome = match *spec {
        // Distances do not depend on the (rigid) placement.
        Spec::Outliers { k, sigma } => Outcome::Remove(outlier_flags(&positions(), k, sigma)),
        Spec::Strays => Outcome::Remove(stray_flags(&own)),
        Spec::Crop { min, max } => {
            // `RoiCropFilter`'s test: inside the box, bounds included.
            let bbox = BoundingBox::from_arrays(min, max);
            let placed = placed();
            Outcome::Remove(placed.points.iter().map(|p| !bbox.contains(p.position)).collect())
        }
        Spec::Downsample { voxel_mm } => {
            let down = VoxelFilter::new(voxel_mm).filter(&placed());
            Outcome::Replace(match &transform {
                Some(t) => PointCloud::from_points(project::place(down.points, &t.inverse())),
                None => down,
            })
        }
        Spec::AutoIsolation => {
            let Some(mask) = mask else { return Ok(Err("passes only")) };
            // The surfels as Merge reads them (same order and positions: the same cached mask).
            let m = isolation::mask_for(mask, &project::fixed_cloud(&own).points);
            unsure = m.unsure.is_some();
            Outcome::Remove(m.object.iter().map(|o| !o).collect())
        }
        Spec::Select { ref marks } => {
            // The marks are one bit per point in the target's own order (the order `own` is in).
            let Some(bits) = select_bits else {
                return Ok(Err("no marks for this target"));
            };
            if bits.len() != own.len() {
                return Ok(Err("the marks belong to an older surface"));
            }
            // A shown target with too few marks for the action is left as it is, not a refusal
            // of the whole preview: front-only marking naturally hits one pass, and a pass
            // behind it keeps a few stray marks.
            let marked_here = bits.iter().filter(|b| **b != 0).count();
            let too_few = match marks.action {
                SelectAction::Flatten if marked_here < 30 => Some("too few marks to flatten"),
                SelectAction::Smooth if marked_here < 12 => Some("too few marks to smooth"),
                SelectAction::Fill if marked_here < 60 => Some("too few marks to fill"),
                _ => None,
            };
            if let Some(why) = too_few {
                return Ok(Err(why));
            }
            match marks.action {
                SelectAction::Delete => match marks.goes {
                    Goes::Marked => Outcome::Remove(bits.iter().map(|b| *b != 0).collect()),
                    Goes::EverythingElse => Outcome::Remove(bits.iter().map(|b| *b == 0).collect()),
                },
                _ if marks_only => Outcome::Repair { cloud: (*own).clone(), moved: Vec::new(), added: 0, left: 0, largest_mm: 0.0 },
                action => {
                    // The normals the repair reads: the cloud's own when they are real, else
                    // estimated near the marks.
                    let (normals, real_normals) = repair_normals(&own, bits);
                    let repair_input = scancraft_align::repair::RepairInput { cloud: own.as_ref(), marks: bits, normals: &normals, real_normals };
                    let repaired = match action {
                        SelectAction::Flatten => scancraft_align::repair::flatten(&repair_input, marks.surface),
                        SelectAction::Smooth => scancraft_align::repair::smooth(&repair_input, marks.strength),
                        SelectAction::Fill => scancraft_align::repair::fill(&repair_input, marks.widest_mm),
                        SelectAction::Delete => unreachable!(),
                    };
                    match repaired {
                        Ok(r) => Outcome::Repair {
                            cloud: r.cloud,
                            moved: r.moved,
                            added: r.added,
                            left: r.left,
                            largest_mm: r.largest_mm,
                        },
                        // A repair that does not hold refuses the whole proposal with its sentence.
                        Err(why) => return Err(why),
                    }
                }
            }
        }
    };
    let removed = match &outcome {
        Outcome::Remove(r) => r.iter().filter(|r| **r).count(),
        Outcome::Replace(c) => own.len().saturating_sub(c.len()),
        Outcome::Repair { .. } => 0,
    };
    let mut shows_colours = false;
    let layer = match &outcome {
        Outcome::Remove(remove) => {
            let placed = placed();
            let mut layer: Vec<GpuPoint> = if unsure {
                placed.points.iter().map(GpuPoint::from_point).collect()
            } else {
                placed.points.iter().zip(remove).map(|(p, r)| GpuPoint::from_point(p).marked(*r)).collect()
            };
            // Select Points shows filled points in their own colour in every preview, Delete
            // included (a filled point marked for deletion stays red).
            if matches!(spec, Spec::Select { .. }) {
                for (p, g) in placed.points.iter().zip(layer.iter_mut()) {
                    if p.confidence == 0.0 && !g.is_marked() {
                        g.color = FILLED_COLOUR;
                        shows_colours = true;
                    }
                }
            }
            layer
        }
        Outcome::Replace(c) => match &transform {
            Some(t) => scancraft_render::gpu_points(&PointCloud::from_points(project::place(c.points.clone(), t))),
            None => scancraft_render::gpu_points(c),
        },
        Outcome::Repair { cloud, moved, .. } => {
            // Placed into the project frame; filled points teal, every marked point in the move
            // colour (a floor, so the marked area stays visible even when nothing moves far),
            // movers shading up by how far they move, the rest their own colours. Without a
            // placement the repaired cloud is read as it is (no second copy of a large cloud).
            let owned;
            let placed: &PointCloud = match &transform {
                Some(t) => {
                    owned = PointCloud::from_points(project::place(cloud.points.clone(), t));
                    &owned
                }
                None => cloud,
            };
            let mut layer: Vec<GpuPoint> = placed.points.par_iter().map(GpuPoint::from_point).collect();
            let tint = |g: &mut GpuPoint, k: f32| {
                for c in 0..3 {
                    g.color[c] = (g.color[c] as f32 + (MOVED_COLOUR[c] as f32 - g.color[c] as f32) * k).round() as u8;
                }
            };
            for (i, (p, g)) in placed.points.iter().zip(layer.iter_mut()).enumerate() {
                if p.confidence == 0.0 {
                    g.color = FILLED_COLOUR;
                    shows_colours = true;
                    continue;
                }
                if let Some(bits) = select_bits {
                    if i < bits.len() && bits[i] != 0 {
                        tint(g, 0.30);
                        shows_colours = true;
                    }
                }
            }
            // On the floor, a second tint by the distance fraction gives 0.30 + 0.70 x k.
            for &(i, d) in moved {
                tint(&mut layer[i as usize], (d / 0.5).min(1.0));
            }
            layer
        }
    };
    Ok(Ok(Part { target: input.target, name: input.name.clone(), own, outcome, removed, shows_colours, layer: Arc::new(layer), unsure, made_for: input.generation, generation: 0 }))
}

/// Computes the proposal for `inputs` (the background job; also Apply's job when no current
/// proposal is at hand).
pub fn compute(spec: Spec, inputs: Vec<Input>) -> Result<Proposal, String> {
    let key = key(&spec, &inputs);
    let decided: Vec<Result<Result<Part, &'static str>, String>> = inputs.par_iter().map(|i| decide(&spec, i, false)).collect();
    let mut parts = Vec::new();
    let mut skipped = Vec::new();
    for (input, d) in inputs.iter().zip(decided) {
        match d? {
            Ok(p) => parts.push(p),
            Err(why) => skipped.push(format!("{} ({why})", input.name)),
        }
    }
    Ok(Proposal { key, spec, parts, skipped })
}

/// What the view shows when `compute` refused a repair: the marks in their colour on the surface
/// as it is, so that "mark a smaller area" has something to point at. Its key never equals the
/// wanted one, so it is neither counted nor applied. `None` for every other tool.
pub fn refused_marks(spec: Spec, inputs: Vec<Input>) -> Option<Proposal> {
    if !matches!(&spec, Spec::Select { marks } if marks.action != SelectAction::Delete) {
        return None;
    }
    let key = !key(&spec, &inputs);
    let parts = inputs.par_iter().filter_map(|i| decide(&spec, i, true).ok()?.ok()).collect();
    Some(Proposal { key, spec, parts, skipped: Vec::new() })
}

/// Apply's result from a proposal: (cleaned passes in their own frame, cleaned merged model,
/// message), or the "nothing to do" message. `only` applies one target (Accept of an automatic
/// object choice: the others stay as they are); `None` applies every part.
pub fn apply_result_for(p: &Proposal, only: Option<CleanTarget>) -> Result<(Vec<(u32, PointCloud)>, Option<PointCloud>, String), String> {
    let (_, _, noun) = p.spec.labels();
    // The repair actions say what moved or came, not what was removed.
    let repair = match &p.spec {
        Spec::Select { marks } if marks.action != SelectAction::Delete => Some(marks.action),
        _ => None,
    };
    let mut passes = Vec::new();
    let mut merged = None;
    let (mut changed, mut unchanged) = (Vec::new(), Vec::new());
    let (mut before_total, mut after_total) = (0usize, 0usize);
    for part in p.parts.iter().filter(|part| only.is_none_or(|t| part.target == t)) {
        match part.result() {
            Some(cloud) => {
                before_total += part.before();
                after_total += cloud.len();
                changed.push(part.name.clone());
                match part.target {
                    CleanTarget::Pass(id) => passes.push((id, cloud)),
                    CleanTarget::Merged => merged = Some(cloud),
                }
            }
            None => unchanged.push(part.name.clone()),
        }
    }
    if changed.is_empty() {
        let mut why = match repair {
            Some(SelectAction::Fill) => "No gap inside the marks to fill".to_string(),
            Some(_) => "Nothing moves at these settings".to_string(),
            None => {
                if unchanged.is_empty() {
                    format!("Nothing {noun} to remove")
                } else {
                    format!("Nothing {noun} in {}", unchanged.join(", "))
                }
            }
        };
        if !p.skipped.is_empty() {
            why.push_str(&format!(" · {} left as it is", p.skipped.join(", ")));
        }
        return Err(why);
    }
    let mut message = if repair.is_some() {
        let (moved, added, left, largest, median) = p.repair_totals();
        match repair {
            Some(SelectAction::Fill) => format!("{}: filled with {} new points", changed.join(", "), thousands(added)),
            _ => format!(
                "{}: moved {} points, median {median:.2}, largest {largest:.2} mm{}",
                changed.join(", "),
                thousands(moved),
                if left > 0 { format!(" · {left} left") } else { String::new() }
            ),
        }
    } else if after_total <= before_total {
        format!("{}: {} {noun} points removed ({} → {})", changed.join(", "), thousands(before_total - after_total), thousands(before_total), thousands(after_total))
    } else {
        format!("{}: {} → {} points", changed.join(", "), thousands(before_total), thousands(after_total))
    };
    if !unchanged.is_empty() && repair.is_none() {
        message.push_str(&format!(" · nothing {noun} in {}", unchanged.join(", ")));
    }
    if !p.skipped.is_empty() {
        message.push_str(&format!(" · {} left as it is", p.skipped.join(", ")));
    }
    Ok((passes, merged, message))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use scancraft_core::Point3D;

    /// A 60 x 60 mm plate at z = 0 (0.5 mm grid, normals up) and stray lines 0.8 mm under it,
    /// facing down (a cross-line laser's strays behind the surface).
    pub(crate) fn plate_with_strays() -> (PointCloud, Vec<bool>) {
        let mut points = Vec::new();
        let mut stray = Vec::new();
        for i in 0..120 {
            for j in 0..120 {
                points.push(Point3D::new([i as f32 * 0.5, j as f32 * 0.5, 0.0]).with_normal([0.0, 0.0, 1.0]));
                stray.push(false);
            }
        }
        for line in [15.0f32, 30.0, 45.0] {
            for i in 10..110 {
                for w in 0..4 {
                    points.push(Point3D::new([i as f32 * 0.5, line + w as f32 * 0.5, -0.8]).with_normal([0.0, 0.0, -1.0]));
                    stray.push(true);
                }
            }
        }
        (PointCloud::from_points(points), stray)
    }

    #[test]
    fn strays_behind_a_plate_are_found_and_the_plate_kept() {
        let (cloud, truth) = plate_with_strays();
        let flags = stray_flags(&cloud);
        let found = flags.iter().zip(&truth).filter(|(f, t)| **f && **t).count();
        let wrong = flags.iter().zip(&truth).filter(|(f, t)| **f && !**t).count();
        let strays = truth.iter().filter(|t| **t).count();
        assert!(found as f32 >= 0.9 * strays as f32, "{found} of {strays} strays found");
        assert_eq!(wrong, 0, "plate points taken for strays");
    }

    #[test]
    fn the_last_row_of_a_face_at_an_edge_is_no_stray() {
        // A convex edge: a top face (z = 0) whose last row stops 1.1 mm short of the edge at
        // x = 60, and the side face reaching 0.9 mm above the top. The side face is the "sheet in
        // front" of that last row, with nothing between: Make Solid's test without its facing
        // guard takes the row, but the row's own layer (the top face) stands across that sheet.
        let mut k = 0u32;
        let mut e = || {
            k = k.wrapping_mul(1664525).wrapping_add(1013904223);
            ((k >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 2.0
        };
        let mut points = Vec::new();
        for j in 0..=26 {
            let y = j as f32 * 0.3;
            for i in 0..=30 {
                let x = 49.9 + i as f32 * 0.3;
                if x <= 58.95 {
                    let n = if x > 58.3 { [0.5, 0.0, 0.866] } else { [0.0, 0.0, 1.0] };
                    points.push(Point3D::new([x + 0.03 * e(), y, 0.02 * e()]).with_normal(n));
                }
            }
            for d in -3..=15 {
                points.push(Point3D::new([60.0, y, -(d as f32) * 0.3]).with_normal([1.0, 0.0, 0.0]));
            }
        }
        let row = |p: &Point3D| p.position[0] > 58.8 && p.position[0] < 59.0 && p.position[1] > 1.0 && p.position[1] < 7.0;
        let n_row = points.iter().filter(|p| row(p)).count();
        let oriented: Vec<(Vec3, Vec3)> = points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal).normalize())).collect();
        let raw = scancraft_mesh::solid::behind_strays_facing(&oriented, STRAY_RADIUS_MM, STRAY_MIN_MM, STRAY_MAX_MM, None);
        let raw_row = points.iter().zip(&raw).filter(|(p, f)| row(p) && **f).count();
        assert!(n_row >= 15 && raw_row == n_row, "the test alone takes {raw_row} of {n_row} row points");
        let flags = stray_flags(&PointCloud::from_points(points));
        assert_eq!(flags.iter().filter(|f| **f).count(), 0, "the facing guard keeps the edge");
    }

    #[test]
    fn outlier_flags_take_far_points_and_keep_a_plate_with_its_rim() {
        // A 40 x 40 plate on a 0.5 mm grid, and five points far off it.
        let mut points: Vec<Vec3> = (0..80).flat_map(|i| (0..80).map(move |j| Vec3::new(i as f32 * 0.5, j as f32 * 0.5, 0.0))).collect();
        let far = [Vec3::new(100.0, 0.0, 0.0), Vec3::new(0.0, 100.0, 30.0), Vec3::new(-50.0, -50.0, 0.0), Vec3::new(20.0, 20.0, 40.0), Vec3::new(20.0, -60.0, 0.0)];
        points.extend(far);
        let flags = outlier_flags(&points, 12, 3.0);
        assert!(flags[points.len() - far.len()..].iter().all(|f| *f), "far points kept");
        assert_eq!(flags[..points.len() - far.len()].iter().filter(|f| **f).count(), 0, "plate or rim points dropped at 3 sigma");
    }

    #[test]
    fn a_proposal_applies_exactly_what_it_marks() {
        let (cloud, _) = plate_with_strays();
        let t = Transform { translation: Vec3::new(10.0, 0.0, 5.0), ..Transform::default() };
        let input = Input { target: CleanTarget::Pass(1), name: "Pass 1".into(), source: Source::Pass { source: PassSource::Fixed(Arc::new(cloud.clone())), transform: t, mask: isolation::new_cache() }, generation: 7, len: cloud.len(), skip: None };
        // A box keeping x < 30 in the project frame (x < 20 in the pass frame).
        let crop = Spec::Crop { min: [-100.0, -100.0, -100.0], max: [30.0, 100.0, 100.0] };
        let p = compute(crop.clone(), vec![input.clone()]).expect("proposal");
        let part = p.part(CleanTarget::Pass(1)).expect("the pass");
        let marked = part.layer.iter().filter(|g| g.is_marked()).count();
        assert_eq!(marked, part.removed);
        assert!(part.layer.iter().all(|g| g.is_marked() == (g.position[0] > 30.0)), "marked = outside the box, project frame");
        let (passes, merged, message) = apply_result_for(&p, None).expect("something to crop");
        assert!(merged.is_none());
        assert_eq!(passes.len(), 1);
        assert_eq!(passes[0].1.len(), cloud.len() - part.removed);
        assert!(passes[0].1.points.iter().all(|q| q.position[0] <= 20.0), "own frame");
        assert!(message.contains("cropped points removed"), "{message}");
        assert_eq!(p.summary(), format!("Deletes {} of {} points", thousands(part.removed), thousands(cloud.len())));
        // The merged model is no input for Remove Strays.
        let merged = Input { target: CleanTarget::Merged, name: "Merged model".into(), source: Source::Merged(Arc::new(cloud.clone())), generation: 1, len: cloud.len(), skip: None };
        let strays = compute(Spec::Strays, vec![input.clone(), merged.clone()]).expect("proposal");
        assert_eq!(strays.parts.len(), 1);
        assert_eq!(strays.skipped, vec!["Merged model (passes only)".to_string()]);
        // Keys follow the settings and the content.
        assert_ne!(key(&crop, std::slice::from_ref(&input)), key(&Spec::Crop { min: [-100.0; 3], max: [31.0, 100.0, 100.0] }, std::slice::from_ref(&input)));
        let mut moved = input.clone();
        moved.generation = 8;
        assert_ne!(key(&crop, std::slice::from_ref(&input)), key(&crop, &[moved]));
    }

    #[test]
    fn a_doubtful_automatic_isolation_keeps_the_normal_colours() {
        // 100 points of which 40 are the table: a mask that leaves them out but says the choice
        // is not sure must not paint them red as an error (the count still says what Accept does).
        let cloud = PointCloud::from_points((0..100).map(|i| Point3D::new([i as f32, 0.0, 0.0]).with_normal([0.0, 0.0, 1.0])).collect());
        let key = isolation::fingerprint(cloud.points.iter().map(|p| Vec3::from(p.position)));
        let mask = |unsure: Option<scancraft_fusion::Unsure>| {
            let mut object = vec![true; 100];
            object[60..].fill(false);
            Arc::new(crate::isolation::ObjectMask { key, object, support: None, kept: 60, fallback: false, unsure, kf_key: None, positions: None })
        };
        let input = |m| Input {
            target: CleanTarget::Pass(1),
            name: "Pass 1".into(),
            source: Source::Pass { source: PassSource::Fixed(Arc::new(cloud.clone())), transform: Transform::default(), mask: isolation::cache_with(Some(m), None, false) },
            generation: 7,
            len: cloud.len(),
            skip: None,
        };
        let sure = compute(Spec::AutoIsolation, vec![input(mask(None))]).expect("proposal");
        let part = sure.part(CleanTarget::Pass(1)).expect("the pass");
        assert_eq!(part.removed, 40);
        assert!(!part.unsure);
        assert_eq!(part.layer.iter().filter(|g| g.is_marked()).count(), 40, "a sure choice is painted red");
        let doubtful = compute(Spec::AutoIsolation, vec![input(mask(Some(scancraft_fusion::Unsure::CloseCall)))]).expect("proposal");
        let part = doubtful.part(CleanTarget::Pass(1)).expect("the pass");
        assert!(part.unsure, "the mask's doubt is carried");
        assert_eq!(part.removed, 40, "Accept still leaves the same points out");
        assert_eq!(part.layer.iter().filter(|g| g.is_marked()).count(), 0, "a doubtful choice keeps the normal colours");
    }

    #[test]
    fn downsample_replaces_the_surface_and_says_so() {
        let (cloud, _) = plate_with_strays();
        let input = Input { target: CleanTarget::Merged, name: "Merged model".into(), source: Source::Merged(Arc::new(cloud.clone())), generation: 1, len: cloud.len(), skip: None };
        let p = compute(Spec::Downsample { voxel_mm: 2.0 }, vec![input]).expect("proposal");
        let part = &p.parts[0];
        assert!(part.after() < cloud.len() / 4);
        assert_eq!(part.layer.len(), part.after());
        assert!(p.summary().contains('→'), "{}", p.summary());
    }
}
