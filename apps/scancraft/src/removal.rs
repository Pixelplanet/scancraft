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

/// Remove Strays: Make Solid's laser-stray test (`scancraft_mesh::solid::behind_strays`) with
/// Make Solid's numbers: surface searched within 2 mm across, 0.4-1.6 mm in front.
pub const STRAY_RADIUS_MM: f32 = 2.0;
pub const STRAY_MIN_MM: f32 = 0.4;
pub const STRAY_MAX_MM: f32 = 1.6;

/// What a proposal decides.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Spec {
    /// Statistical outliers, as Merge removes them: a point goes when its mean distance to its
    /// `k` nearest neighbours is above the mean of that over the surface plus `sigma` standard
    /// deviations.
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
}

impl Spec {
    /// Same kind of decision (settings aside): a stale proposal of the same kind may still be
    /// shown while the new one is computed.
    pub fn same_kind(&self, other: &Spec) -> bool {
        std::mem::discriminant(self) == std::mem::discriminant(other)
    }

    /// Works on passes only (the merged model is left as it is).
    pub fn passes_only(&self) -> bool {
        matches!(self, Spec::Strays | Spec::AutoIsolation)
    }

    /// Decides what the object is: Apply marks the passes it changed as "object set by you".
    pub fn decides_object(&self) -> bool {
        matches!(self, Spec::Crop { .. })
    }

    /// The status-line label of the job that applies it, its undo label and the noun of the
    /// points it removes ("outlier points removed").
    pub fn labels(&self) -> (&'static str, &'static str, &'static str) {
        match self {
            Spec::Outliers { .. } => ("Removing outliers", "Remove Outliers", "outlier"),
            Spec::Strays => ("Removing strays", "Remove Strays", "stray"),
            Spec::Crop { .. } => ("Cropping", "Crop", "cropped"),
            Spec::Downsample { .. } => ("Downsampling", "Downsample", "merged"),
            Spec::AutoIsolation => ("Finding the objects", "Isolate Object", "left-out"),
        }
    }

    fn hash_into(&self, h: &mut impl Hasher) {
        std::mem::discriminant(self).hash(h);
        match self {
            Spec::Outliers { k, sigma } => (k, sigma.to_bits()).hash(h),
            Spec::Strays | Spec::AutoIsolation => {}
            Spec::Crop { min, max } => (min.map(f32::to_bits), max.map(f32::to_bits)).hash(h),
            Spec::Downsample { voxel_mm } => voxel_mm.to_bits().hash(h),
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
    /// The preview: the surface placed into the project frame, deleted points marked (for
    /// Downsample, the replacing surface).
    pub layer: Arc<Vec<GpuPoint>>,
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
        }
    }

    /// Apply would change this target.
    pub fn changes(&self) -> bool {
        match &self.outcome {
            Outcome::Remove(_) => self.removed > 0,
            Outcome::Replace(c) => c.len() != self.own.len(),
        }
    }

    /// The cleaned surface (own frame), `None` when the tool changes nothing here.
    pub fn result(&self) -> Option<PointCloud> {
        match &self.outcome {
            Outcome::Remove(remove) => (self.removed > 0).then(|| PointCloud::from_points(self.own.points.iter().zip(remove).filter(|(_, r)| !**r).map(|(p, _)| *p).collect())),
            Outcome::Replace(c) => (c.len() != self.own.len()).then(|| c.clone()),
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
    /// points").
    pub fn summary(&self) -> String {
        match self.spec {
            Spec::Downsample { .. } => format!("{} → {} points", thousands(self.before()), thousands(self.after())),
            Spec::AutoIsolation => format!("Leaves out {} of {} points", thousands(self.removed()), thousands(self.before())),
            _ => format!("Deletes {} of {} points", thousands(self.removed()), thousands(self.before())),
        }
    }

    /// The part for `target`, if the proposal covers it.
    pub fn part(&self, target: CleanTarget) -> Option<&Part> {
        self.parts.iter().find(|p| p.target == target)
    }
}

/// Per point of `points`: mean distance to its `k` nearest neighbours above mean + `sigma` sd
/// over all points (Merge's statistical outlier step, `scancraft_align::merge`).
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

/// A point Make Solid's test takes for a stray is kept when its own normal stands more than this
/// across the sheet in front of it. Strays are measured from the same view as the surface in
/// front, so their normals face it or the opposite way (0-20° on the synthetic laser scenes);
/// the surface points the test takes on a part's edges have that sheet beside them, the other
/// face of the edge, at 70-90° (`clean_eval_p4_strays`).
pub const STRAY_FACING_DEG: f32 = 30.0;

/// Per point of `cloud`: a laser stray behind the surface (Make Solid's test on this surface
/// alone, then the facing guard [`STRAY_FACING_DEG`]). Points without a usable normal are kept and
/// take no part in the test.
pub fn stray_flags(cloud: &PointCloud) -> Vec<bool> {
    let usable: Vec<usize> = (0..cloud.len())
        .filter(|&i| {
            let p = &cloud.points[i];
            let n = Vec3::from(p.normal);
            Vec3::from(p.position).is_finite() && n.is_finite() && n.length() > 1e-3
        })
        .collect();
    let oriented: Vec<(Vec3, Vec3)> = usable.iter().map(|&i| (Vec3::from(cloud.points[i].position), Vec3::from(cloud.points[i].normal).normalize())).collect();
    let mut stray = scancraft_mesh::solid::behind_strays(&oriented, STRAY_RADIUS_MM, STRAY_MIN_MM, STRAY_MAX_MM);
    keep_across_points(&oriented, &mut stray);
    let mut flags = vec![false; cloud.len()];
    for (k, &i) in usable.iter().enumerate() {
        flags[i] = stray[k];
    }
    flags
}

/// The facing guard: un-flags every flagged point whose normal stands more than
/// [`STRAY_FACING_DEG`] across the sheet in front of it, measured as the test measures it (the
/// mean normal of the points 0.4-1.6 mm in front along their own normals, within 2 mm across).
fn keep_across_points(points: &[(Vec3, Vec3)], stray: &mut [bool]) {
    let flagged: Vec<usize> = (0..points.len()).filter(|&i| stray[i]).collect();
    if flagged.is_empty() {
        return;
    }
    let index = scancraft_align::cloud::Index::new(points.iter().map(|p| p.0).collect());
    let reach = (STRAY_RADIUS_MM * STRAY_RADIUS_MM + STRAY_MAX_MM * STRAY_MAX_MM).sqrt();
    let cos = STRAY_FACING_DEG.to_radians().cos();
    let across: Vec<usize> = flagged
        .par_iter()
        .copied()
        .filter(|&i| {
            let (p, n) = points[i];
            let mut f = Vec3::ZERO;
            for j in index.within(p, reach) {
                let (q, m) = points[j];
                let d = q - p;
                let h = d.dot(m);
                if j != i && (STRAY_MIN_MM..=STRAY_MAX_MM).contains(&h) && (d - m * h).length_squared() <= STRAY_RADIUS_MM * STRAY_RADIUS_MM {
                    f += m;
                }
            }
            f.normalize_or_zero().dot(n).abs() < cos
        })
        .collect();
    for i in across {
        stray[i] = false;
    }
}

/// Decides one target: its part, or why the tool leaves it alone.
fn decide(spec: &Spec, input: &Input) -> Result<Result<Part, &'static str>, String> {
    if let Some(why) = input.skip {
        return Ok(Err(why));
    }
    let (own, transform, mask) = match &input.source {
        Source::Pass { source, transform, mask } => (Arc::new(source.editable()?), Some(*transform), Some(mask)),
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
            Outcome::Remove(m.object.iter().map(|o| !o).collect())
        }
    };
    let removed = match &outcome {
        Outcome::Remove(r) => r.iter().filter(|r| **r).count(),
        Outcome::Replace(c) => own.len().saturating_sub(c.len()),
    };
    let layer = match &outcome {
        Outcome::Remove(remove) => {
            let placed = placed();
            placed.points.iter().zip(remove).map(|(p, r)| GpuPoint::from_point(p).marked(*r)).collect()
        }
        Outcome::Replace(c) => match &transform {
            Some(t) => scancraft_render::gpu_points(&PointCloud::from_points(project::place(c.points.clone(), t))),
            None => scancraft_render::gpu_points(c),
        },
    };
    Ok(Ok(Part { target: input.target, name: input.name.clone(), own, outcome, removed, layer: Arc::new(layer), made_for: input.generation, generation: 0 }))
}

/// Computes the proposal for `inputs` (the background job; also Apply's job when no current
/// proposal is at hand).
pub fn compute(spec: Spec, inputs: Vec<Input>) -> Result<Proposal, String> {
    let key = key(&spec, &inputs);
    let decided: Vec<Result<Result<Part, &'static str>, String>> = inputs.par_iter().map(|i| decide(&spec, i)).collect();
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

/// Apply's result from a proposal: (cleaned passes in their own frame, cleaned merged model,
/// message), or the "nothing to do" message.
pub fn apply_result(p: &Proposal) -> Result<(Vec<(u32, PointCloud)>, Option<PointCloud>, String), String> {
    let (_, _, noun) = p.spec.labels();
    let mut passes = Vec::new();
    let mut merged = None;
    let (mut changed, mut unchanged) = (Vec::new(), Vec::new());
    let (mut before_total, mut after_total) = (0usize, 0usize);
    for part in &p.parts {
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
        let mut why = if unchanged.is_empty() { format!("Nothing {noun} to remove") } else { format!("Nothing {noun} in {}", unchanged.join(", ")) };
        if !p.skipped.is_empty() {
            why.push_str(&format!(" · {} left as it is", p.skipped.join(", ")));
        }
        return Err(why);
    }
    let mut message = if after_total <= before_total {
        format!("{}: {} {noun} points removed ({} → {})", changed.join(", "), thousands(before_total - after_total), thousands(before_total), thousands(after_total))
    } else {
        format!("{}: {} → {} points", changed.join(", "), thousands(before_total), thousands(after_total))
    };
    if !unchanged.is_empty() {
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
    fn a_point_standing_across_the_sheet_in_front_is_no_stray() {
        // The plate of `plate_with_strays` and, 0.8 mm under it, a short line of points whose
        // normals run along the plate (+X): Make Solid's test alone takes them (they lie behind a
        // denser sheet with an empty gap), but strays face the sheet; these are a part's edge.
        let (cloud, _) = plate_with_strays();
        let mut points: Vec<Point3D> = cloud.points.iter().filter(|p| p.position[2] == 0.0).copied().collect();
        let plate = points.len();
        for i in 0..8 {
            points.push(Point3D::new([20.0 + i as f32 * 0.5, 30.0, -0.8]).with_normal([1.0, 0.0, 0.0]));
        }
        let oriented: Vec<(Vec3, Vec3)> = points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).collect();
        let raw = scancraft_mesh::solid::behind_strays(&oriented, STRAY_RADIUS_MM, STRAY_MIN_MM, STRAY_MAX_MM);
        assert!(raw[plate..].iter().filter(|f| **f).count() >= 6, "the test alone takes the line");
        let flags = stray_flags(&PointCloud::from_points(points));
        assert_eq!(flags.iter().filter(|f| **f).count(), 0, "the facing guard keeps it");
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
        let p = compute(crop, vec![input.clone()]).expect("proposal");
        let part = p.part(CleanTarget::Pass(1)).expect("the pass");
        let marked = part.layer.iter().filter(|g| g.is_marked()).count();
        assert_eq!(marked, part.removed);
        assert!(part.layer.iter().all(|g| g.is_marked() == (g.position[0] > 30.0)), "marked = outside the box, project frame");
        let (passes, merged, message) = apply_result(&p).expect("something to crop");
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
