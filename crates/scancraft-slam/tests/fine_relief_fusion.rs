//! Fine relief through the surfel fusion (2026-12-12, "why is the Full-field logo soft").
//!
//! A flat face with a 0.16 mm deep, 2.5 mm wide groove, seen in many frames with Full-field-like
//! noise (0.2 mm per pixel, 0.4 mm pixels, per-frame pose offsets as measured on a handheld
//! Full-field + Marker scan), fed through the real `SurfaceModel`. Reports, per case, the noise
//! of the fused surface in 0.5 mm cells, the groove depth and depth/noise, next to the plain mean
//! of the same input points (what averaging could reach). On the real scan the fused result gave
//! depth/noise 1.7 while the plain mean of the same frames gave 9.7; before the fusion averaged
//! along the normal this model gave 1.3 for the same input.
//!
//! * `fine_relief_keeps_depth_over_noise` (runs with the tests): the Full-field case and the
//!   laser-like case must keep their thresholds.
//! * `fine_relief_through_the_fusion` (`--ignored`): the whole table, several seeds each.
//!
//! `cargo test --release -p scancraft-slam --test fine_relief_fusion -- --ignored --nocapture`

use scancraft_core::Vec3;
use scancraft_slam::{SurfaceFilter, SurfaceModel};

struct Rng(u64);
impl Rng {
    fn u(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 / (1u64 << 53) as f64) as f32
    }
    fn n(&mut self) -> f32 {
        let (a, b) = (self.u().max(1e-9), self.u());
        (-2.0 * a.ln()).sqrt() * (std::f32::consts::TAU * b).cos()
    }
}

#[derive(Clone, Copy)]
struct Case {
    name: &'static str,
    /// Pixel noise along the normal, mm.
    pixel_noise: f32,
    /// Per-frame pose offset along the normal (sigma), mm.
    frame_offset: f32,
    /// Per-frame pose offset across it (sigma), mm.
    lateral: f32,
    /// Noise of the observed normals, degrees per axis.
    normal_noise_deg: f32,
    merge_mm: f32,
    voxel_mm: f32,
    frames: usize,
}

#[derive(Debug, Clone, Copy, Default)]
struct Outcome {
    surfels_per_mm2: f32,
    count_p50: f32,
    robust_sigma: f32,
    /// Std of the per-cell median surfel height on the flat face, mm.
    cell_std: f32,
    groove_depth: f32,
    depth_over_noise: f32,
    /// The same with the mean of the surfels in a cell.
    mean_depth_over_noise: f32,
    plain_cell_std: f32,
    plain_depth_over_noise: f32,
}

const N_CELLS: usize = 40; // 20 mm / 0.5

fn median(v: &mut [f32]) -> f32 {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    if v.is_empty() { f32::NAN } else { v[v.len() / 2] }
}

fn run(case: &Case, seed: u64) -> Outcome {
    let truth = |x: f32| if x.abs() < 1.25 { -0.16 } else { 0.0 };
    let mut rng = Rng(0x9E3779B97F4A7C15 ^ (seed + 1) * 7919);
    let filter = SurfaceFilter { merge_along_normal_mm: case.merge_mm, min_observations: 3, ..SurfaceFilter::default() };
    let mut m = SurfaceModel::new(case.voxel_mm, filter);
    let mut sum = vec![0f64; N_CELLS * N_CELLS];
    let mut cnt = vec![0f64; N_CELLS * N_CELLS];
    let (mut inserted, mut insert_time) = (0usize, std::time::Duration::ZERO);
    for _ in 0..case.frames {
        let (ox, oy, oz) = (rng.n() * case.lateral, rng.n() * case.lateral, rng.n() * case.frame_offset);
        let th = rng.u() * std::f32::consts::TAU;
        let (c, s) = (th.cos(), th.sin());
        let (px, py) = (rng.u() * 0.4, rng.u() * 0.4);
        // pixels on a 0.4 mm grid in a rotated frame, covering +-10 mm
        let mut pts = Vec::new();
        for i in -36..=36 {
            for j in -36..=36 {
                let (a, b) = (i as f32 * 0.4 + px, j as f32 * 0.4 + py);
                let (x, y) = (c * a - s * b, s * a + c * b);
                if x.abs() > 10.0 || y.abs() > 10.0 {
                    continue;
                }
                // placed with the frame's pose error
                let p = Vec3::new(x + ox, y + oy, truth(x) + oz + rng.n() * case.pixel_noise);
                let tilt = case.normal_noise_deg.to_radians();
                let n = Vec3::new(rng.n() * tilt, rng.n() * tilt, 1.0).normalize();
                pts.push((p, n));
            }
        }
        // per-frame thinning at the fusion voxel, as Tracker::store_frame does
        let vm = scancraft_slam::VoxelMap::from_points(case.voxel_mm, pts.iter().copied());
        let t0 = std::time::Instant::now();
        for sfl in vm.surfels() {
            m.insert(sfl.position, sfl.normal, 1.0);
            inserted += 1;
        }
        insert_time += t0.elapsed();
        for (p, _) in &pts {
            let (ix, iy) = (((p.x + 10.0) / 0.5) as isize, ((p.y + 10.0) / 0.5) as isize);
            if ix >= 0 && iy >= 0 && (ix as usize) < N_CELLS && (iy as usize) < N_CELLS {
                sum[iy as usize * N_CELLS + ix as usize] += p.z as f64;
                cnt[iy as usize * N_CELLS + ix as usize] += 1.0;
            }
        }
    }
    if std::env::var("TIMING").is_ok() {
        eprintln!("{}: {:.2} us per inserted observation ({inserted} observations)", case.name, insert_time.as_secs_f64() * 1e6 / inserted as f64);
    }
    m.refresh();
    let out = m.output_surfels();
    let inner: Vec<_> = out.iter().filter(|s| s.position.x.abs() < 8.0 && s.position.y.abs() < 8.0).collect();
    let flat: Vec<f32> = inner.iter().filter(|s| s.position.x.abs() > 2.5).map(|s| s.position.z).collect();
    let fm = median(&mut flat.clone());
    let mut dev: Vec<f32> = flat.iter().map(|z| (z - fm).abs()).collect();
    let robust_sigma = 1.4826 * median(&mut dev);
    let mut counts: Vec<f32> = inner.iter().map(|s| s.count as f32).collect();
    let count_p50 = median(&mut counts);
    // 0.5 mm cells: the surfel heights in each
    let mut cells: Vec<Vec<f32>> = vec![Vec::new(); N_CELLS * N_CELLS];
    for s in &out {
        let (ix, iy) = (((s.position.x + 10.0) / 0.5) as isize, ((s.position.y + 10.0) / 0.5) as isize);
        if ix >= 0 && iy >= 0 && (ix as usize) < N_CELLS && (iy as usize) < N_CELLS {
            cells[iy as usize * N_CELLS + ix as usize].push(s.position.z);
        }
    }
    // (std of the flat cells, groove depth) of one per-cell value
    let cell_stats = |vals: &dyn Fn(usize) -> Option<f32>| {
        let (mut flat, mut groove) = (Vec::new(), Vec::new());
        for iy in 4..36 {
            for ix in 4..36 {
                let x = (ix as f32 + 0.5) * 0.5 - 10.0;
                if let Some(v) = vals(iy * N_CELLS + ix) {
                    if x.abs() > 2.5 {
                        flat.push(v);
                    } else if x.abs() < 0.75 {
                        groove.push(v);
                    }
                }
            }
        }
        let fm = median(&mut flat.clone());
        let sd = (flat.iter().map(|v| (v - fm).powi(2)).sum::<f32>() / flat.len().max(1) as f32).sqrt();
        (sd, fm - median(&mut groove))
    };
    let (sd_s, dep_s) = cell_stats(&|i| {
        let mut v = cells[i].clone();
        if v.is_empty() { None } else { Some(median(&mut v)) }
    });
    let (sd_a, dep_a) = cell_stats(&|i| if cells[i].is_empty() { None } else { Some(cells[i].iter().sum::<f32>() / cells[i].len() as f32) });
    let (sd_m, dep_m) = cell_stats(&|i| if cnt[i] > 0.0 { Some((sum[i] / cnt[i]) as f32) } else { None });
    Outcome {
        surfels_per_mm2: inner.len() as f32 / (16.0 * 16.0),
        count_p50,
        robust_sigma,
        cell_std: sd_s,
        groove_depth: dep_s,
        depth_over_noise: dep_s / sd_s,
        mean_depth_over_noise: dep_a / sd_a,
        plain_cell_std: sd_m,
        plain_depth_over_noise: dep_m / sd_m,
    }
}

/// The mean over `seeds` runs of each figure.
fn average(case: &Case, seeds: u64, tag: u64) -> Outcome {
    let runs: Vec<Outcome> = (0..seeds).map(|seed| run(case, tag * 100 + seed)).collect();
    let k = seeds as f32;
    let mean = |f: &dyn Fn(&Outcome) -> f32| runs.iter().map(f).sum::<f32>() / k;
    Outcome {
        surfels_per_mm2: mean(&|r| r.surfels_per_mm2),
        count_p50: mean(&|r| r.count_p50),
        robust_sigma: mean(&|r| r.robust_sigma),
        cell_std: mean(&|r| r.cell_std),
        groove_depth: mean(&|r| r.groove_depth),
        depth_over_noise: mean(&|r| r.depth_over_noise),
        mean_depth_over_noise: mean(&|r| r.mean_depth_over_noise),
        plain_cell_std: mean(&|r| r.plain_cell_std),
        plain_depth_over_noise: mean(&|r| r.plain_depth_over_noise),
    }
}

const fn case(name: &'static str, pixel_noise: f32, frame_offset: f32, lateral: f32, normal_noise_deg: f32, merge_mm: f32, voxel_mm: f32, frames: usize) -> Case {
    Case { name, pixel_noise, frame_offset, lateral, normal_noise_deg, merge_mm, voxel_mm, frames }
}

/// What a handheld Full-field + Marker scan measured: 0.2 mm pixel noise, 0.2 mm of pose error along
/// the normal and 0.48 mm across it per frame, 12 degrees of normal noise per axis.
const FF_TODAY: Case = case("Full-field today (measured noise)", 0.20, 0.2, 0.48, 12.0, 2.0, 0.3, 150);
const LASER_LIKE: Case = case("laser-like px noise 0.05, offset 0.05", 0.05, 0.05, 0.1, 3.0, 2.0, 0.3, 150);

#[test]
fn fine_relief_keeps_depth_over_noise() {
    let ff = average(&FF_TODAY, 3, 4);
    // Before the fusion averaged along the normal this was 1.3 (the plain mean of the same points
    // gives 11).
    assert!(ff.depth_over_noise >= 5.0 && ff.mean_depth_over_noise >= 5.0, "Full-field: {ff:?}");
    assert!((0.14..=0.175).contains(&ff.groove_depth), "the 0.16 mm groove keeps its depth: {ff:?}");
    let laser = average(&LASER_LIKE, 1, 7);
    assert!(laser.depth_over_noise >= 30.0, "laser-like input stays as good as it was (34): {laser:?}");
    assert!((0.15..=0.17).contains(&laser.groove_depth), "{laser:?}");
}

#[test]
#[ignore = "measurement"]
fn fine_relief_through_the_fusion() {
    let cases = [
        case("device noise only", 0.20, 0.0, 0.0, 0.0, 2.0, 0.3, 150),
        case("device noise + normal noise 12deg", 0.20, 0.0, 0.0, 12.0, 2.0, 0.3, 150),
        case("+ frame offset 0.2 (measured)", 0.20, 0.2, 0.0, 12.0, 2.0, 0.3, 150),
        FF_TODAY,
        case("FF today, merge 0 (plain 3D merge)", 0.20, 0.2, 0.48, 12.0, 0.0, 0.3, 150),
        case("FF today, voxel 0.5", 0.20, 0.2, 0.48, 12.0, 2.0, 0.5, 150),
        case("perfect poses, device noise, normal noise", 0.20, 0.0, 0.0, 12.0, 2.0, 0.3, 150),
        LASER_LIKE,
        case("FF today, 40 frames", 0.20, 0.2, 0.48, 12.0, 2.0, 0.3, 40),
        case("offset only 0.2, no pixel / normal noise", 0.001, 0.2, 0.0, 0.0, 2.0, 0.3, 150),
    ];
    println!("case | surfels/mm2 | count p50 | flat robust sigma | cell std 0.5 (median) | groove depth | depth/noise (median) | depth/noise (cell mean) | plain-mean cell std | plain-mean depth/noise   [mean of 4 seeds]");
    for (ci, c) in cases.iter().enumerate() {
        let r = average(c, 4, ci as u64);
        println!(
            "{} | {:.1} | {:.0} | {:.3} | {:.3} | {:.3} | {:.2} | {:.2} | {:.4} | {:.1}",
            c.name, r.surfels_per_mm2, r.count_p50, r.robust_sigma, r.cell_std, r.groove_depth, r.depth_over_noise, r.mean_depth_over_noise, r.plain_cell_std, r.plain_depth_over_noise
        );
    }
}
