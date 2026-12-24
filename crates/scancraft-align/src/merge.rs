//! Merging aligned passes into one model (`scan-sessions.md` sections 3 and 6).
//!
//! 1. **Weights**: each pass carries a weight by expected accuracy (laser lines > Full-field HD >
//!    VCSEL). Where passes overlap (same small cell, surface facing the same way), contributions
//!    from passes much less accurate than the best one there are dropped, so a precise pass wins
//!    instead of being blurred by a noisy one.
//! 2. **Fusion**: the remaining points are fused into surfels on a regular pitch (merging into a
//!    neighbouring surfel when one is within a pitch, as the tracker does), averaged with weight
//!    x observation count.
//! 3. **Confidence**: a surfel observed only once is kept when its neighbours agree (enough
//!    surface around it) and dropped when isolated, so legitimate edge-of-coverage surface stays.
//! 4. **Statistical outliers**: points whose mean distance to their nearest neighbours is far
//!    above the average are removed, except where they make up a sparser face of their own.
//!
//! Per-frame noise handling (flying pixels, free-space carving) belongs to the passes themselves
//! and happens before this.

use std::collections::HashMap;

use glam::Vec3;
use rayon::prelude::*;
use scancraft_core::{ColorRgba, Point3D};

use crate::cloud::Index;

/// One pass to merge, already in the project frame: (position, normal, observation count).
pub struct MergeInput {
    pub points: Vec<(Vec3, Vec3, u32)>,
    pub weight: f32,
}

#[derive(Debug, Clone)]
pub struct MergeConfig {
    /// Pitch of the merged surface.
    pub pitch_mm: f32,
    /// In a cell where passes overlap, a pass is used only if its weight is at least this
    /// fraction of the best weight there.
    pub dominance: f32,
    /// Size of those cells, in pitches.
    pub dominance_cell: f32,
    /// A single-observation surfel needs this many neighbours within `support_radius` pitches.
    pub min_support: usize,
    pub support_radius: f32,
    /// Statistical outlier removal: neighbours and threshold in standard deviations; `None`
    /// skips it.
    pub outliers: Option<(usize, f32)>,
}

impl Default for MergeConfig {
    fn default() -> Self {
        MergeConfig { pitch_mm: 0.5, dominance: 0.6, dominance_cell: 4.0, min_support: 6, support_radius: 3.0, outliers: Some((12, 3.0)) }
    }
}

#[derive(Debug, Clone, Default)]
pub struct MergeResult {
    pub points: Vec<Point3D>,
    pub input_points: usize,
    /// Dropped because a more accurate pass covered the same surface.
    pub outweighed: usize,
    /// Single observations without surface around them.
    pub isolated: usize,
    pub outliers: usize,
}

struct Acc {
    p: Vec3,
    n: Vec3,
    w: f32,
    obs: u32,
}

impl Acc {
    fn mean(&self) -> Vec3 {
        self.p / self.w
    }
}

fn normal_bin(n: Vec3) -> i32 {
    let a = n.abs();
    if a.x >= a.y && a.x >= a.z {
        if n.x >= 0.0 { 0 } else { 1 }
    } else if a.y >= a.z {
        if n.y >= 0.0 { 2 } else { 3 }
    } else if n.z >= 0.0 {
        4
    } else {
        5
    }
}

fn cell(p: Vec3, size: f32) -> [i32; 3] {
    let k = (p / size).floor();
    [k.x as i32, k.y as i32, k.z as i32]
}

pub fn merge(inputs: &[MergeInput], config: &MergeConfig) -> MergeResult {
    let pitch = config.pitch_mm.max(0.05);
    let input_points = inputs.iter().map(|i| i.points.len()).sum();

    // 1. The best weight per (cell, facing).
    let dom = pitch * config.dominance_cell;
    let mut best: HashMap<([i32; 3], i32), f32> = HashMap::new();
    for input in inputs {
        for &(p, n, _) in &input.points {
            let e = best.entry((cell(p, dom), normal_bin(n))).or_insert(0.0);
            *e = e.max(input.weight);
        }
    }

    // 2. Fuse, most accurate passes first so they place the surfels.
    let mut order: Vec<usize> = (0..inputs.len()).collect();
    order.sort_by(|&a, &b| inputs[b].weight.total_cmp(&inputs[a].weight));
    let mut cells: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
    let mut accs: Vec<Acc> = Vec::new();
    let mut outweighed = 0;
    for &k in &order {
        let input = &inputs[k];
        for &(p, n, obs) in &input.points {
            let top = best.get(&(cell(p, dom), normal_bin(n))).copied().unwrap_or(0.0);
            if input.weight < config.dominance * top {
                outweighed += 1;
                continue;
            }
            let w = input.weight * obs.clamp(1, 8) as f32;
            let [kx, ky, kz] = cell(p, pitch);
            let mut target: Option<(f32, usize)> = None;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(list) = cells.get(&[kx + dx, ky + dy, kz + dz]) {
                            for &i in list {
                                let a = &accs[i];
                                let d = a.mean().distance_squared(p);
                                if d <= pitch * pitch && a.n.normalize_or_zero().dot(n) > 0.5 && target.is_none_or(|(b, _)| d < b) {
                                    target = Some((d, i));
                                }
                            }
                        }
                    }
                }
            }
            match target {
                Some((_, i)) => {
                    let a = &mut accs[i];
                    a.p += p * w;
                    a.n += n * w;
                    a.w += w;
                    a.obs += obs.max(1);
                }
                None => {
                    cells.entry([kx, ky, kz]).or_default().push(accs.len());
                    accs.push(Acc { p: p * w, n: n * w, w, obs: obs.max(1) });
                }
            }
        }
    }
    let fused: Vec<(Vec3, Vec3, u32)> = accs.iter().map(|a| (a.mean(), a.n.normalize_or_zero(), a.obs)).collect();

    // 3. Single observations need surface support.
    let index = Index::new(fused.iter().map(|f| f.0).collect());
    let radius = config.support_radius * pitch;
    let keep: Vec<bool> = fused.par_iter().map(|&(p, _, obs)| obs > 1 || index.within(p, radius).len() > config.min_support).collect();
    let isolated = keep.iter().filter(|k| !**k).count();
    let mut kept: Vec<(Vec3, Vec3, u32)> = fused.into_iter().zip(keep).filter_map(|(f, k)| k.then_some(f)).collect();

    // 4. Statistical outliers.
    let mut outliers = 0;
    if let Some((k, sigma)) = config.outliers {
        if kept.len() > k + 1 {
            let keep = outlier_filter(&kept, k, sigma);
            let before = kept.len();
            kept = kept.into_iter().zip(keep).filter_map(|(f, ok)| ok.then_some(f)).collect();
            outliers = before - kept.len();
        }
    }

    let points = kept
        .into_iter()
        .map(|(p, n, obs)| {
            let mut pt = Point3D::new(p.to_array()).with_normal(n.to_array()).with_color(ColorRgba::GRAY);
            pt.confidence = obs as f32;
            pt
        })
        .collect();
    MergeResult { points, input_points, outweighed, isolated, outliers }
}

/// The points around a point of a sparse face lie more than this many times as far apart as in the
/// middle of the cloud. Those around the rim of an evenly sampled sheet do not: a rim point has only
/// half its neighbours, but most of them lie inside the sheet.
const SPARSE_RATIO: f32 = 1.3;
/// Neighbours on the same face look the same way (cosine) and lie across the point's normal (median
/// slope); a point needs at least this many of them.
const SAME_FACING_COS: f32 = 0.7;
const MAX_SHEET_SLOPE: f32 = 0.3;
const MIN_SAME_FACING: usize = 3;
/// A point of a sparse face is at most this many times as far from its neighbours as they are from
/// theirs (median).
const SHEET_LIMIT: f32 = 1.5;
/// Points that hang together this way over at least so many points are a face.
const MIN_FACE_POINTS: usize = 100;
/// So are the points looking one way (cosine) when that whole direction is sparse: three quarters of
/// it reach this many times the cloud's spacing. For a wall whose density changes from place to
/// place: its sparse patches alone are too small.
const DIRECTION_COS: f32 = 0.85;
const SPARSE_DIRECTION_RATIO: f32 = 1.25;
/// A direction is judged on up to this many points of the cloud, and only with this share of them.
const DIRECTION_SAMPLES: usize = 20_000;
const MIN_DIRECTION_SHARE: f32 = 0.005;

/// The statistical outlier filter, one flag per point: keep. A point goes when its mean distance to
/// its `k` nearest neighbours is more than `sigma` standard deviations above the cloud's average.
/// On its own that limit takes true faces too: on a wall seen at a steep angle, or a face seen from
/// further away, the points lie further apart than on the rest of the part. So a point above the
/// limit stays when it lies on a sparse face: its neighbours look the same way, lie along the
/// surface and are about as far apart as it is, and either they hang together over
/// [`MIN_FACE_POINTS`] points or the cloud is sparse wherever it looks that way.
///
/// A loose sheet of strays that size stays too: nothing in the points tells it from a face, and a
/// lost face is the worse fault. Taking it out is the Clean stage's work.
fn outlier_filter(points: &[(Vec3, Vec3, u32)], k: usize, sigma: f32) -> Vec<bool> {
    let index = Index::new(points.iter().map(|f| f.0).collect());
    let mean: Vec<f32> = points
        .par_iter()
        .map(|&(p, _, _)| {
            let nn = index.nearest_n(p, k + 1);
            nn.iter().skip(1).map(|&(d2, _)| d2.sqrt()).sum::<f32>() / (nn.len().max(2) - 1) as f32
        })
        .collect();
    let mu = mean.iter().sum::<f32>() / mean.len() as f32;
    let sd = (mean.iter().map(|m| (m - mu) * (m - mu)).sum::<f32>() / mean.len() as f32).sqrt();
    let limit = mu + sigma * sd;
    let spacing = quantile(&mut mean.clone(), 0.5);
    let sparse = SPARSE_RATIO * spacing;
    let normal = |i: usize| points[i].1.normalize_or_zero();

    // Per point on a sparse sheet: how far apart its neighbours are, and those on the same sheet.
    let sheet: Vec<Option<(f32, Vec<usize>)>> = (0..points.len())
        .into_par_iter()
        .map(|i| {
            let (p, n) = (points[i].0, normal(i));
            if mean[i] <= sparse || n == Vec3::ZERO {
                return None;
            }
            let same: Vec<usize> = index.nearest_n(p, k + 1).iter().skip(1).map(|e| e.1).filter(|&j| normal(j).dot(n) > SAME_FACING_COS).collect();
            if same.len() < MIN_SAME_FACING {
                return None;
            }
            let slope = quantile(&mut same.iter().map(|&j| (points[j].0 - p).normalize_or_zero().dot(n).abs()).collect::<Vec<_>>(), 0.5);
            let usual = quantile(&mut same.iter().map(|&j| mean[j]).collect::<Vec<_>>(), 0.5);
            (slope <= MAX_SHEET_SLOPE && usual > sparse).then_some((usual, same))
        })
        .collect();

    // The sheets joined from neighbour to neighbour, and how many points each has.
    let mut parent: Vec<usize> = (0..points.len()).collect();
    for (i, s) in sheet.iter().enumerate() {
        for &j in s.iter().flat_map(|s| &s.1).filter(|&&j| sheet[j].is_some()) {
            let (a, b) = (root(&mut parent, i), root(&mut parent, j));
            parent[a.max(b)] = a.min(b);
        }
    }
    let mut size = vec![0usize; points.len()];
    for i in (0..points.len()).filter(|&i| sheet[i].is_some()) {
        size[root(&mut parent, i)] += 1;
    }

    // What is usual among the points looking along `n`, where they are sparse.
    let samples: Vec<(Vec3, f32)> = (0..points.len()).step_by(points.len().div_ceil(DIRECTION_SAMPLES).max(1)).map(|i| (normal(i), mean[i])).collect();
    let direction_spacing = |n: Vec3| -> Option<f32> {
        let mut same: Vec<f32> = samples.iter().filter(|s| s.0.dot(n) > DIRECTION_COS).map(|s| s.1).collect();
        let enough = (MIN_DIRECTION_SHARE * samples.len() as f32).max(30.0);
        if (same.len() as f32) < enough {
            return None;
        }
        Some(quantile(&mut same, 0.75)).filter(|&s| s > SPARSE_DIRECTION_RATIO * spacing)
    };
    let size: Vec<usize> = (0..points.len()).map(|i| size[root(&mut parent, i)]).collect();
    (0..points.len())
        .into_par_iter()
        .map(|i| {
            if mean[i] <= limit {
                return true;
            }
            let on_sheet = sheet[i].as_ref().is_some_and(|s| mean[i] <= SHEET_LIMIT * s.0);
            on_sheet && (size[i] >= MIN_FACE_POINTS || direction_spacing(normal(i)).is_some_and(|s| mean[i] <= s * limit / spacing))
        })
        .collect()
}

/// The value below which the share `q` of `v` lies (`v` is reordered).
fn quantile(v: &mut [f32], q: f32) -> f32 {
    let at = ((v.len() as f32 * q) as usize).min(v.len() - 1);
    *v.select_nth_unstable_by(at, f32::total_cmp).1
}

/// The first point of `i`'s sheet (union-find; the paths are halved on the way).
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cloud::Rng;
    use crate::synthetic;
    use scancraft_core::Transform;

    fn input(cloud: &crate::PassCloud, weight: f32) -> MergeInput {
        MergeInput { points: cloud.points.iter().map(|&(p, n)| (p, n, 3)).collect(), weight }
    }

    fn mean_error(points: &[Point3D]) -> f32 {
        points.iter().map(|p| synthetic::surface_distance(Vec3::from(p.position))).sum::<f32>() / points.len().max(1) as f32
    }

    #[test]
    fn accurate_pass_wins_and_noise_is_removed() {
        let obj = synthetic::object(0.5);
        let views = synthetic::ring(Vec3::ZERO, 0.6, 0.0, 6.0, 8, 260.0);
        // Same surface: a precise pass (laser-like) and a noisy one (VCSEL-like).
        let precise = synthetic::pass(&obj, &Transform::default(), &views[..5], 0.05, 0.5, 1);
        let noisy = synthetic::pass(&obj, &Transform::default(), &views[2..], 0.6, 0.5, 2);
        let mut noisy_in = input(&noisy, 1.0);
        // Stray points, as flying pixels leave them.
        let mut rng = Rng::new(4);
        for _ in 0..300 {
            let p = Vec3::new(rng.unit() - 0.5, rng.unit() - 0.5, rng.unit() - 0.5) * 220.0;
            if synthetic::surface_distance(p) > 5.0 {
                noisy_in.points.push((p, Vec3::Z, 1));
            }
        }
        let strays = noisy_in.points.len() - noisy.points.len();
        let inputs = [input(&precise, 3.0), noisy_in];
        let t0 = std::time::Instant::now();
        let merged = merge(&inputs, &MergeConfig::default());
        let elapsed = t0.elapsed();
        // An unweighted union for comparison.
        let union = merge(&[input(&precise, 1.0), input(&noisy, 1.0)], &MergeConfig { outliers: None, ..MergeConfig::default() });
        let far = merged.points.iter().filter(|p| synthetic::surface_distance(Vec3::from(p.position)) > 3.0).count();
        eprintln!(
            "merge: {} -> {} points in {elapsed:?}; outweighed {}, isolated {}, outliers {}; mean error {:.3} mm (unweighted {:.3} mm); {far} of {strays} strays left",
            merged.input_points,
            merged.points.len(),
            merged.outweighed,
            merged.isolated,
            merged.outliers,
            mean_error(&merged.points),
            mean_error(&union.points)
        );
        assert!(merged.outweighed > 1000);
        assert!(far <= strays / 20, "{far} strays survived");
        assert!(mean_error(&merged.points) < 0.75 * mean_error(&union.points));
    }

    #[test]
    fn sparse_steep_wall_is_kept_while_strays_are_removed() {
        let build_scene = |with_floating: bool| {
            let mut pts = Vec::new();
            // Dense flat top face (0.3 mm pitch, 30 x 30 mm -> 10,000 points, facing +Z).
            for ix in 0..100 {
                for iy in 0..100 {
                    pts.push((Vec3::new(ix as f32 * 0.3, iy as f32 * 0.3, 0.0), Vec3::Z, 3));
                }
            }
            // Sparser steep side wall (0.85 mm pitch, ~595 points, facing +X).
            // Without far outliers inflating sd, the old global mean+3*sd rule drops 560/595.
            let mut wall_expected = Vec::new();
            for iy in 0..35 {
                for iz in 1..18 {
                    let p = Vec3::new(29.7, iy as f32 * 0.85, -(iz as f32 * 0.85));
                    wall_expected.push(p);
                    pts.push((p, Vec3::X, 3));
                }
            }
            let mut rng = Rng::new(19);
            let mut floating = Vec::new();
            if with_floating {
                for _ in 0..25 {
                    let p = Vec3::new(rng.unit() * 30.0, rng.unit() * 30.0, 4.0 + rng.unit() * 3.0);
                    floating.push(p);
                    pts.push((p, Vec3::Z, 2));
                }
            }
            // Sparse strays behind the dense top face (1.8-3.0 mm below, normal tilted slightly).
            let mut behind = Vec::new();
            for i in 0..40 {
                let p = Vec3::new(3.0 + (i % 10) as f32 * 2.5, 3.0 + (i / 10) as f32 * 6.0, -1.8 - rng.unit() * 1.2);
                behind.push(p);
                pts.push((p, Vec3::new(0.2, 0.0, 0.98).normalize(), 2));
            }
            (pts, wall_expected, floating, behind)
        };
        let cfg = MergeConfig { pitch_mm: 0.25, outliers: Some((12, 3.0)), ..MergeConfig::default() };
        for with_floating in [false, true] {
            let (pts, wall, floating, behind) = build_scene(with_floating);
            let res = merge(&[MergeInput { points: pts, weight: 3.0 }], &cfg);
            let near = |target: Vec3, tol: f32| {
                res.points.iter().any(|p| Vec3::from(p.position).distance(target) < tol)
            };
            let wall_kept = wall.iter().filter(|&&p| near(p, 0.35)).count();
            let floating_kept = floating.iter().filter(|&&p| near(p, 0.5)).count();
            let behind_kept = behind.iter().filter(|&&p| near(p, 0.35)).count();
            eprintln!(
                "with_floating={with_floating}: wall {wall_kept}/{}, floating {floating_kept}/{}, behind {behind_kept}/{}",
                wall.len(),
                floating.len(),
                behind.len()
            );
            assert!(wall_kept * 20 >= wall.len() * 19, "with_floating={with_floating}: kept only {wall_kept}/{} steep wall points", wall.len());
            assert!(floating_kept * 20 <= floating.len(), "{floating_kept}/{} floating strays survived", floating.len());
            assert!(behind_kept * 20 <= behind.len(), "with_floating={with_floating}: {behind_kept}/{} behind-surface strays survived", behind.len());
        }
    }

    #[test]
    fn uniform_sheet_rim_is_not_rescued() {
        // Uniform flat sheet (0.5 mm pitch, facing +Z): edge/corner points only have half-disk
        // neighbours so their mean kNN distance exceeds mu + 3*sd. The rule for sparse faces must
        // not loosen the global threshold for them.
        let mut pts = Vec::new();
        for ix in 0..80 {
            for iy in 0..80 {
                pts.push((Vec3::new(ix as f32 * 0.5, iy as f32 * 0.5, 0.0), Vec3::Z, 3));
            }
        }
        let cfg = MergeConfig { pitch_mm: 0.25, outliers: Some((12, 3.0)), ..MergeConfig::default() };
        let res = merge(&[MergeInput { points: pts.clone(), weight: 3.0 }], &cfg);

        // Compute the exact global mu + 3*sd outlier count on the same cloud.
        let index = Index::new(pts.iter().map(|f| f.0).collect());
        let mean: Vec<f32> = pts
            .iter()
            .map(|&(p, _, _)| {
                let nn = index.nearest_n(p, 13);
                nn.iter().skip(1).map(|&(d2, _)| d2.sqrt()).sum::<f32>() / 12.0
            })
            .collect();
        let mu = mean.iter().sum::<f32>() / mean.len() as f32;
        let sd = (mean.iter().map(|m| (m - mu) * (m - mu)).sum::<f32>() / mean.len() as f32).sqrt();
        let global_outliers = mean.iter().filter(|&&m| m > mu + 3.0 * sd).count();

        eprintln!("uniform_sheet_rim: merge outliers={} global_outliers={global_outliers}", res.outliers);
        assert!(global_outliers > 0, "expected uniform sheet rim points above global limit");
        assert_eq!(res.outliers, global_outliers, "the rule for sparse faces should not rescue uniform sheet rim points");
    }

    /// `w` x `h` points at about `pitch` on the plane through `at` spanned by `u` and `v`.
    fn patch(at: Vec3, (u, v): (Vec3, Vec3), (w, h): (usize, usize), pitch: f32, rng: &mut Rng) -> Vec<(Vec3, Vec3, u32)> {
        let n = u.cross(v);
        (0..w * h)
            .map(|i| {
                let (a, b) = ((i % w) as f32 + 0.3 * rng.unit(), (i / w) as f32 + 0.3 * rng.unit());
                (at + (u * a + v * b) * pitch + n * 0.02 * rng.unit(), n, 3)
            })
            .collect()
    }

    /// How many points of `part` the filter keeps with `rest` around it.
    fn kept_of(part: &[(Vec3, Vec3, u32)], rest: &[(Vec3, Vec3, u32)]) -> usize {
        let all: Vec<_> = part.iter().chain(rest).copied().collect();
        outlier_filter(&all, 12, 3.0)[..part.len()].iter().filter(|k| **k).count()
    }

    /// A face with points 2.8 times as far apart as the rest of the part stays whichever way it
    /// looks, however small its share of the cloud is.
    #[test]
    fn a_sparse_face_stays_whichever_way_it_looks() {
        let mut rng = Rng::new(7);
        let top = patch(Vec3::ZERO, (Vec3::X, Vec3::Y), (160, 160), 0.3, &mut rng);
        let big = patch(Vec3::ZERO, (Vec3::X, Vec3::Y), (400, 400), 0.3, &mut rng);
        let ledge = patch(Vec3::new(50.0, 0.0, -10.0), (Vec3::X, Vec3::Y), (29, 42), 0.85, &mut rng);
        let slanted = patch(Vec3::new(50.0, 0.0, -10.0), (Vec3::new(0.94, 0.0, -0.342).normalize(), Vec3::Y), (29, 42), 0.85, &mut rng);
        let wall = patch(Vec3::new(120.0, 10.0, -14.0), (Vec3::Y, Vec3::Z), (30, 16), 0.85, &mut rng);
        for (name, face, rest) in [("ledge below a dense top", &ledge, &top), ("face 20 deg off the top", &slanted, &top), ("small wall of a big part", &wall, &big)] {
            let kept = kept_of(face, rest);
            eprintln!("{name}: {kept} of {} points kept", face.len());
            assert!(kept * 100 >= face.len() * 98, "{name}: {kept} of {} points kept", face.len());
        }
    }

    /// Small patches of far apart points, all of the same wall, stay because the cloud is sparse
    /// wherever it looks that way (most of what `own_laser_box` keeps of its steep walls).
    #[test]
    fn small_sparse_patches_of_one_wall_stay() {
        let mut rng = Rng::new(13);
        let top = patch(Vec3::ZERO, (Vec3::X, Vec3::Y), (160, 160), 0.3, &mut rng);
        let patches: Vec<_> = (0..5).flat_map(|i| patch(Vec3::new(48.0, 1.0 + 9.0 * i as f32, -8.0), (Vec3::Y, Vec3::Z), (7, 7), 0.9, &mut rng)).collect();
        let kept = kept_of(&patches, &top);
        eprintln!("small patches of one wall: {kept} of {} points kept", patches.len());
        assert!(kept * 100 >= patches.len() * 95, "{kept} of {} points of the patches kept", patches.len());
        // One of them alone is no wall.
        assert_eq!(kept_of(&patches[..49], &top), 0);
    }

    /// The filter does not depend on how the part lies.
    #[test]
    fn turning_the_part_changes_nothing() {
        let mut rng = Rng::new(7);
        let mut cloud = patch(Vec3::ZERO, (Vec3::X, Vec3::Y), (100, 100), 0.3, &mut rng);
        // Two walls, one with a density of its own, and strays.
        cloud.extend(patch(Vec3::new(30.0, 0.0, -14.0), (Vec3::Y, Vec3::Z), (35, 16), 0.85, &mut rng));
        cloud.extend(patch(Vec3::new(0.0, 0.0, -14.0), (Vec3::X, Vec3::Z), (30, 14), 1.0, &mut rng));
        cloud.extend((0..100).map(|_| (Vec3::new(rng.unit() * 30.0, rng.unit() * 30.0, 3.0 + 6.0 * rng.unit()), Vec3::Z, 1)));
        let base = outlier_filter(&cloud, 12, 3.0);
        for (axis, deg) in [(Vec3::Z, 22.5f32), (Vec3::X, 22.5), (Vec3::new(1.0, 1.0, 0.0), 27.0), (Vec3::new(0.3, 0.5, 0.8), 40.0)] {
            let q = glam::Quat::from_axis_angle(axis.normalize(), deg.to_radians());
            let turned: Vec<_> = cloud.iter().map(|&(p, n, c)| (q * p, q * n, c)).collect();
            let differ = outlier_filter(&turned, 12, 3.0).iter().zip(&base).filter(|(a, b)| a != b).count();
            eprintln!("turned {deg} deg about {axis}: {differ} of {} points decided differently", cloud.len());
            assert!(differ <= 3, "{differ} points decided differently after turning the part {deg} deg about {axis}");
        }
    }

    /// What the rule does not take for a face: a few points, points that lie scattered through a
    /// volume, and points much further from their neighbours than those are from theirs. A loose
    /// sheet as big as a face stays: known, see [`outlier_filter`].
    #[test]
    fn scattered_and_few_points_still_go_and_a_loose_sheet_stays() {
        let mut rng = Rng::new(11);
        let top = patch(Vec3::ZERO, (Vec3::X, Vec3::Y), (160, 160), 0.3, &mut rng);
        let few = patch(Vec3::new(60.0, 0.0, 5.0), (Vec3::Y, Vec3::Z), (7, 7), 0.85, &mut rng);
        assert_eq!(kept_of(&few, &top), 0, "49 points are taken for a face");
        // 1,000 points in a slab 6 mm thick over the part, all looking up as the part does.
        let cloud: Vec<_> = (0..1000).map(|_| (Vec3::new(48.0 * rng.unit(), 48.0 * rng.unit(), 4.0 + 6.0 * rng.unit()), Vec3::Z, 1)).collect();
        let kept = kept_of(&cloud, &top);
        eprintln!("scattered points kept: {kept} of {}", cloud.len());
        assert!(kept * 20 < cloud.len(), "{kept} of {} scattered points kept", cloud.len());
        // The same points looking every which way on one plane: no face either.
        let mixed: Vec<_> = patch(Vec3::new(0.0, 0.0, 6.0), (Vec3::X, Vec3::Y), (30, 30), 0.85, &mut rng)
            .into_iter()
            .map(|(p, _, c)| (p, Vec3::new(rng.unit() - 0.5, rng.unit() - 0.5, rng.unit() - 0.5).normalize(), c))
            .collect();
        let kept = kept_of(&mixed, &top);
        assert!(kept * 20 < mixed.len(), "{kept} of {} points with random normals kept", mixed.len());
        // Points further out along a sparse face's rim than its own points are apart.
        let ledge = patch(Vec3::new(50.0, 0.0, -10.0), (Vec3::X, Vec3::Y), (29, 42), 0.85, &mut rng);
        let rest: Vec<_> = top.iter().chain(&ledge).copied().collect();
        let off: Vec<_> = (0..8).map(|i| (Vec3::new(77.5, 2.0 + 4.0 * i as f32, -10.0), Vec3::Z, 1)).collect();
        assert_eq!(kept_of(&off, &rest), 0, "strays beside a sparse face are taken for its points");
        let loose = patch(Vec3::new(0.0, 0.0, 20.0), (Vec3::X, Vec3::Y), (22, 22), 1.0, &mut rng);
        assert!(kept_of(&loose, &top) * 10 > loose.len() * 9, "a loose sheet goes: update the notes that say it stays");
    }
}
