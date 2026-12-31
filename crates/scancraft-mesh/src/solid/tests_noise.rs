//! The cleaning rules on clouds as rough as ScanCraft's own scans: a true sheet stays whole and
//! where it is, clean clouds are treated exactly as before, and what the rules are for (strays,
//! thin walls) still works.

use super::prep::{self, layer_gap, sheet_noise, ThicknessMap};
use super::*;
use glam::Vec2;

/// Normally distributed numbers.
pub(crate) struct Gauss(pub u64);

impl Gauss {
    pub(crate) fn uniform(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 40) as f32 + 0.5) / (1u64 << 24) as f32
    }

    pub(crate) fn next(&mut self) -> f32 {
        (-2.0 * self.uniform().ln()).sqrt() * (std::f32::consts::TAU * self.uniform()).cos()
    }
}

/// `f` (a height over x, y) sampled every `pitch` over w x w mm with noise `sigma` along z;
/// `facing` = +1 or -1.
pub(crate) fn sheet(f: impl Fn(f32, f32) -> f32, w: f32, pitch: f32, sigma: f32, facing: f32, rng: &mut Gauss) -> Vec<(Vec3, Vec3)> {
    let n = (w / pitch) as i32;
    let mut out = Vec::new();
    for i in 0..n {
        for j in 0..n {
            let (x, y) = ((i as f32 + 0.6 * rng.uniform()) * pitch, (j as f32 + 0.6 * rng.uniform()) * pitch);
            // Normals a few degrees off, more so in a rougher scan.
            let tilt = (0.3 * sigma).min(0.1);
            let normal = Vec3::new(tilt * rng.next(), tilt * rng.next(), 1.0).normalize() * facing;
            out.push((Vec3::new(x, y, f(x, y) + sigma * rng.next()), normal));
        }
    }
    out
}

fn work(points: &[(Vec3, Vec3)], scan: u8) -> Vec<WorkPoint> {
    points.iter().map(|&(p, n)| WorkPoint { p, n, scan, kind: PointKind::Measured, area: 0.0 }).collect()
}

fn mean_z(pts: &[WorkPoint]) -> f32 {
    (pts.iter().map(|p| p.p.z as f64).sum::<f64>() / pts.len() as f64) as f32
}

fn noise_of(points: &[(Vec3, Vec3)]) -> f32 {
    let (p, n): (Vec<Vec3>, Vec<Vec3>) = points.iter().copied().unzip();
    sheet_noise(&p, &n)
}

#[test]
fn sheet_noise_is_the_noise_not_the_curvature_a_rough_spot_or_the_other_side() {
    for sigma in [0.025, 0.1, 0.25] {
        let mut rng = Gauss(11);
        let flat = noise_of(&sheet(|_, _| 0.0, 30.0, 0.5, sigma, 1.0, &mut rng));
        assert!((flat / sigma - 1.0).abs() < 0.12, "flat, {sigma}: {flat}");
        // A cylinder of R 15 and a thin plate's two faces.
        let bent = noise_of(&sheet(|x, _| (225.0 - (x - 10.0).powi(2)).sqrt(), 20.0, 0.5, sigma, 1.0, &mut rng));
        assert!(bent < 1.2 * sigma + 0.01, "cylinder, {sigma}: {bent}");
        let mut plate = sheet(|_, _| 0.0, 30.0, 0.5, sigma, 1.0, &mut rng);
        plate.extend(sheet(|_, _| -1.0, 30.0, 0.5, sigma, -1.0, &mut rng));
        let plate = noise_of(&plate);
        assert!((plate / sigma - 1.0).abs() < 0.12, "plate, {sigma}: {plate}");
    }
    // A tenth of a clean cloud being rough does not count.
    let mut rng = Gauss(5);
    let mut spot = sheet(|_, _| 0.0, 30.0, 0.5, 0.025, 1.0, &mut rng);
    for (p, _) in spot.iter_mut().filter(|(p, _)| p.x < 9.0 && p.y < 9.0) {
        p.z += 0.3 * rng.next();
    }
    let s = noise_of(&spot);
    assert!(s < 0.03, "one rough spot makes the cloud rough: {s}");
    // Nor does a sparser layer of strays behind nearly all of it.
    let mut layered = sheet(|_, _| 0.0, 30.0, 0.5, 0.025, 1.0, &mut rng);
    layered.extend(sheet(|_, _| -1.0, 30.0, 0.9, 0.025, 1.0, &mut rng));
    let s = noise_of(&layered);
    assert!(s < 0.05, "the gap to a stray layer counts as noise: {s}");
    // Nor is a rough scan smooth because stickers were filled with a computed lattice.
    let mut filled = sheet(|_, _| 0.0, 30.0, 0.6, 0.25, 1.0, &mut rng);
    filled.retain(|(p, _)| p.x > 12.0);
    let lattice: Vec<_> = sheet(|_, _| 0.0, 30.0, 0.3, 0.0, 1.0, &mut rng).into_iter().filter(|(p, _)| p.x < 12.0).collect();
    assert!(lattice.len() > filled.len());
    filled.extend(lattice);
    let s = noise_of(&filled);
    assert!((s / 0.25 - 1.0).abs() < 0.2, "the fill of stickers hides the noise: {s}");
    // Too sparse to tell: no noise, so every length keeps its fixed value.
    assert_eq!(noise_of(&sheet(|_, _| 0.0, 60.0, 1.5, 0.25, 1.0, &mut rng)), 0.0);
}

/// Round studs `h` high every `pitch` mm, their flanks 0.12 `pitch` wide.
pub(crate) fn studs(h: f32, pitch: f32) -> impl Fn(f32, f32) -> f32 {
    move |x, y| {
        let off = |v: f32| (v / pitch - (v / pitch).round()) * pitch;
        h * (1.0 - (off(x).hypot(off(y)) - 0.25 * pitch) / (0.12 * pitch)).clamp(0.0, 1.0)
    }
}

/// [`sheet`] with normals that follow `f`.
pub(crate) fn relief(f: impl Fn(f32, f32) -> f32, w: f32, pitch: f32, sigma: f32, rng: &mut Gauss) -> Vec<(Vec3, Vec3)> {
    let mut out = sheet(&f, w, pitch, sigma, 1.0, rng);
    for (p, n) in &mut out {
        let slope = Vec3::new(f(p.x - 0.05, p.y) - f(p.x + 0.05, p.y), f(p.x, p.y - 0.05) - f(p.x, p.y + 0.05), 0.0) / 0.1;
        *n = (*n + slope).normalize();
    }
    out
}

/// Relief all over a part and a second pass beside the first one scatter about a plane too: neither
/// is noise.
#[test]
fn relief_all_over_and_a_doubled_sheet_are_not_noise() {
    for sigma in [0.025, 0.09] {
        for (h, pitch) in [(1.0, 3.0), (0.8, 3.0), (0.8, 2.5), (1.2, 4.0)] {
            let s = noise_of(&relief(studs(h, pitch), 36.0, 0.3, sigma, &mut Gauss(7)));
            eprintln!("studs {h} mm every {pitch} mm, {sigma} mm noise: {s}");
            assert!(s > 0.7 * sigma && s < 1.3 * sigma + 0.01, "studs {h} mm every {pitch} mm read {s} mm at {sigma} mm noise");
        }
    }
    for (gap, pitch) in [(0.4, 0.3), (0.5, 0.3), (0.7, 0.3), (0.5, 0.5), (0.7, 0.5)] {
        let mut rng = Gauss(9);
        let mut two = sheet(|_, _| 0.0, 30.0, pitch, 0.025, 1.0, &mut rng);
        two.extend(sheet(|_, _| -gap, 30.0, pitch, 0.025, 1.0, &mut rng));
        let s = noise_of(&two);
        eprintln!("two passes {gap} mm apart, a point every {pitch} mm: {s}");
        assert!(s < 0.06, "two clean passes {gap} mm apart read {s} mm of noise");
    }
}

#[test]
fn a_clean_cloud_keeps_the_fixed_lengths_exactly() {
    let mut rng = Gauss(3);
    let s = noise_of(&sheet(|_, _| 0.0, 40.0, 0.4, 0.025, 1.0, &mut rng));
    assert!(s > 0.02);
    // Strays 0.4 mm behind, walls 0.8 mm, the layer filter's 0.4 and 0.6 spacings at 0.45 mm.
    for fixed in [0.4, 0.8, 0.4 * 0.45, 0.6 * 0.45] {
        assert_eq!(layer_gap(fixed, s), fixed);
    }
    assert!(layer_gap(0.4, 0.25) > 1.0);
}

/// The surface of a Full-field scan is no stray layer behind itself.
#[test]
fn a_rough_sheet_loses_nothing_to_the_stray_test() {
    let mut rng = Gauss(17);
    let points = sheet(|_, _| 0.0, 40.0, 0.5, 0.25, 1.0, &mut rng);
    let before = work(&points, 1);
    let noise = prep::scan_noise(&before);
    let (mut old, mut new) = (before.clone(), before.clone());
    let was = prep::drop_behind_strays(&mut old, 2.0, 0.4, 1.6);
    let now = prep::drop_behind_strays_noise(&mut new, 2.0, 0.4, 1.6, &noise);
    let (shift_was, shift_now) = (mean_z(&old) - mean_z(&before), mean_z(&new) - mean_z(&before));
    eprintln!("noise {noise:?}: fixed 0.4 mm drops {was} of {} (mean {shift_was:+.4} mm), now {now} ({shift_now:+.4} mm)", before.len());
    assert!(was * 50 > before.len() && shift_was > 0.01, "the fixed distance does not show the fault: {was}, {shift_was}");
    assert!(now * 1000 < before.len(), "{now} of {} points of the surface dropped", before.len());
    assert!(shift_now.abs() < 0.01, "{shift_now}");
    // The Clean stage's Remove Strays asks the same question.
    let flagged = prep::behind_strays(&points, 2.0, 0.4, 1.6).into_iter().filter(|f| *f).count();
    assert_eq!(flagged, now, "Remove Strays and the mesher disagree");
}

/// Strays in lines 0.8 mm behind the surface of a laser scan (0.1 mm noise) still go, and a clean
/// scan loses the same points as before.
#[test]
fn stray_lines_still_go() {
    for sigma in [0.025, 0.1] {
        let mut rng = Gauss(23);
        let mut points = sheet(|_, _| 0.0, 40.0, 0.5, sigma, 1.0, &mut rng);
        let lines: Vec<_> = sheet(|_, _| -0.8, 40.0, 0.5, 0.5 * sigma, 1.0, &mut rng).into_iter().filter(|(p, _)| p.x.rem_euclid(9.0) < 2.0 && p.x > 3.0 && p.x < 37.0 && p.y > 3.0 && p.y < 37.0).collect();
        points.extend(&lines);
        let before = work(&points, 1);
        let (mut old, mut new) = (before.clone(), before.clone());
        prep::drop_behind_strays(&mut old, 2.0, 0.4, 1.6);
        prep::drop_behind_strays_noise(&mut new, 2.0, 0.4, 1.6, &prep::scan_noise(&before));
        let left = |v: &[WorkPoint]| v.iter().filter(|p| p.p.z < -0.5).count();
        eprintln!("noise {sigma}: {} strays, left {} (fixed distance {})", lines.len(), left(&new), left(&old));
        assert!(left(&new) * 10 < lines.len(), "{} of {} strays left", left(&new), lines.len());
        if sigma < 0.05 {
            assert!(old.len() == new.len() && old.iter().zip(&new).all(|(a, b)| a.p == b.p), "a clean scan is treated differently");
        }
    }
}

/// Lines of strays 2 mm wide every 9 mm, `depth` behind a 40 x 40 mm face at z = 0.
pub(crate) fn stray_lines(depth: f32, sigma: f32, rng: &mut Gauss) -> Vec<(Vec3, Vec3)> {
    let inside = |v: f32| v > 3.0 && v < 37.0;
    sheet(|_, _| -depth, 40.0, 0.5, sigma, 1.0, rng).into_iter().filter(|(p, _)| p.x.rem_euclid(9.0) < 2.0 && inside(p.x) && inside(p.y)).collect()
}

/// Strays 0.8 and 1.2 mm behind a surface as rough as a Full-field scan go as they did with the
/// fixed distance, which took hundreds of the surface's own points with them.
#[test]
fn strays_behind_a_rough_surface_go_and_the_surface_stays() {
    for (sigma, depth) in [(0.1, 0.5), (0.1, 0.8), (0.23, 0.8), (0.23, 1.2)] {
        let mut rng = Gauss(23);
        let mut points = sheet(|_, _| 0.0, 40.0, 0.5, sigma, 1.0, &mut rng);
        let surface = points.len();
        points.extend(stray_lines(depth, 0.5 * sigma, &mut rng));
        let count = |flags: Vec<bool>| (flags[surface..].iter().filter(|f| **f).count(), flags[..surface].iter().filter(|f| **f).count());
        let old = count(prep::behind_strays_facing(&points, 2.0, 0.4, 1.6, Some(prep::STRAY_FACING_DEG)));
        let new = count(prep::behind_strays(&points, 2.0, 0.4, 1.6));
        eprintln!("noise {sigma}, {depth} mm behind: {} strays, (strays, surface points) flagged by the fixed distance {old:?}, now {new:?}", points.len() - surface);
        assert!(new.0 * 10 >= old.0 * 9 && old.0 > 500, "{sigma} / {depth}: {} strays found, {} before", new.0, old.0);
        assert!(new.1 * 200 < surface && (sigma < 0.2 || new.1 * 8 < old.1), "{sigma} / {depth}: {} of {surface} surface points flagged", new.1);
    }
}

/// Neither face of a rough 2 mm plate in one cloud is a stray layer behind the other.
#[test]
fn the_faces_of_a_rough_thin_plate_are_no_strays_behind_each_other() {
    let mut rng = Gauss(37);
    let mut plate = sheet(|_, _| 0.0, 40.0, 0.5, 0.26, 1.0, &mut rng);
    plate.extend(sheet(|_, _| -2.0, 40.0, 0.5, 0.26, -1.0, &mut rng));
    let flagged = prep::behind_strays(&plate, 2.0, 0.4, 1.6).into_iter().filter(|f| *f).count();
    eprintln!("{flagged} of {} points of the plate flagged", plate.len());
    assert!(flagged * 200 < plate.len(), "{flagged} of {} points of a 2 mm plate flagged", plate.len());
}

/// Such strays do not pull a solid's surface inwards.
#[test]
fn strays_behind_a_rough_face_leave_no_dents_in_the_solid() {
    let mut rng = Gauss(23);
    let mut points = sheet(|_, _| 0.0, 40.0, 0.5, 0.23, 1.0, &mut rng);
    points.extend(stray_lines(0.8, 0.115, &mut rng));
    let bottom = sheet(|_, _| -3.0, 40.0, 0.5, 0.23, -1.0, &mut rng);
    let input: Vec<SolidPoint> = solid_points(&points, 1).chain(solid_points(&bottom, 1)).collect();
    let out = build_solid(&input, &[], &SolidConfig { cell_mm: 0.4, detect: None, ..Default::default() });
    // The top above the lines.
    let top: Vec<f32> = out.mesh.vertices.iter().map(|v| Vec3::from(v.position)).filter(|p| p.x > 4.0 && p.x < 36.0 && p.y > 4.0 && p.y < 36.0 && p.z > -1.4 && (0.3..1.7).contains(&p.x.rem_euclid(9.0))).map(|p| p.z).collect();
    let low = top.iter().filter(|z| **z < -0.3).count() as f32 / top.len() as f32;
    eprintln!("{:.1} % of the top more than 0.3 mm too low, {} strays dropped", 100.0 * low, out.report.dropped_laser_strays);
    assert!(low < 0.02, "{:.1} % of the top lies more than 0.3 mm too low", 100.0 * low);
}

/// Points of the scan with a wrong normal (as at the rim of a view, seen at a grazing angle) are
/// not the other side of a wall.
#[test]
fn a_rough_sheet_has_no_wall_thickness_and_a_plate_keeps_its_own() {
    let measure = |points: &[(Vec3, Vec3)], noise: f32| {
        let pts = work(points, 1);
        let pos: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
        let grid = grid::PointGrid::new(&pos, 1.0);
        let map = ThicknessMap::build(&pts, &pos, &grid, 6.0, None, &[(1, noise)]);
        (map.measurements, map.global_median)
    };
    let mut rng = Gauss(31);
    let mut one = sheet(|_, _| 0.0, 40.0, 0.5, 0.25, 1.0, &mut rng);
    for (k, (_, n)) in one.iter_mut().enumerate() {
        if k % 5 == 0 {
            *n = -*n;
        }
    }
    let noise = noise_of(&one);
    let (was, now) = (measure(&one, 0.0), measure(&one, noise));
    eprintln!("one sheet: measured (count, median) {was:?}, now {now:?}");
    assert!(was.0 > 20 && was.1 < 1.2, "the fixed distance does not show the fault: {was:?}");
    // No wall measured: the default thickness holds.
    assert_eq!(now, (0, 3.0), "a wall in a single sheet");
    for sigma in [0.025, 0.1, 0.25] {
        let mut plate = sheet(|_, _| 0.0, 40.0, 0.5, sigma, 1.0, &mut rng);
        plate.extend(sheet(|_, _| -2.0, 40.0, 0.5, sigma, -1.0, &mut rng));
        let (n, t) = measure(&plate, noise_of(&plate));
        assert!(n > 1000 && (t - 2.0).abs() < 0.12, "a 2 mm plate at {sigma} mm noise measures {t} mm ({n} places)");
        if sigma < 0.05 {
            assert_eq!(measure(&plate, 0.0), (n, t));
        }
    }
}

fn solid_points(points: &[(Vec3, Vec3)], scan: u8) -> impl Iterator<Item = SolidPoint> + '_ {
    points.iter().map(move |&(position, normal)| SolidPoint { position, normal, scan })
}

/// A sticker in a rough scan is cut out and patched like any other; one in a clean scan whose own
/// ring is that rough (a rib, an edge) is still kept.
#[test]
fn a_sticker_in_a_rough_scan_is_patched_and_one_on_a_rough_ring_stays() {
    let middle = Vec3::new(20.0, 20.0, 0.0);
    let run = |sigma: f32, ring: f32| {
        let mut rng = Gauss(7);
        let mut points = sheet(|_, _| 0.0, 40.0, 0.5, sigma, 1.0, &mut rng);
        for (p, _) in &mut points {
            let r = Vec2::new(p.x - 20.0, p.y - 20.0).length();
            if r < 4.8 {
                p.z += 0.4;
            } else if r > 6.5 && r < 12.5 {
                p.z += ring * rng.next();
            }
        }
        let m = Marker { id: "M".into(), center: middle, normal: Vec3::Z, scan: None, source: MarkerSource::List, radius_mm: 0.0, score: 0.0 };
        let input: Vec<SolidPoint> = solid_points(&points, 1).collect();
        let out = remove_markers(&input, &[m], &MarkerConfig::default(), None);
        let fill: Vec<f32> = out.samples.iter().filter(|s| s.kind == PointKind::MarkerFill).map(|s| s.position.z.abs()).collect();
        (out.outcomes[0].clone(), fill.iter().copied().fold(0.0, f32::max))
    };
    let (rough, worst) = run(0.27, 0.0);
    eprintln!("scan noise 0.27 mm: {} (fill {worst:.3} mm off at worst)", rough.fill);
    assert!(rough.annulus_rms_mm > 0.25 && rough.fill.starts_with("quadric") && rough.cut_points > 200, "{rough:?}");
    assert!(worst < 0.12, "the patch is {worst} mm off");
    let (ring, _) = run(0.025, 0.3);
    assert!(ring.fill.starts_with("kept") && ring.cut_points == 0, "{ring:?}");
}

/// Make Solid puts a rough scan's surface onto the data too, not only a clean one's.
#[test]
fn a_rough_solid_is_put_onto_its_data() {
    // A ridge 2 mm high and tight (R 2.3 at its top), which the solve rounds off, on a 3 mm wall.
    let ridge = |x: f32| 2.0 * (-((x - 15.0) / 3.0).powi(2)).exp();
    let mut rng = Gauss(19);
    let normals = |points: &mut Vec<(Vec3, Vec3)>| {
        for (p, n) in points {
            let slope = (ridge(p.x + 0.01) - ridge(p.x - 0.01)) / 0.02;
            *n = Vec3::new(-slope, 0.0, 1.0).normalize();
        }
    };
    let mut top = sheet(|x, _| ridge(x), 30.0, 0.5, 0.23, 1.0, &mut rng);
    normals(&mut top);
    let bottom = sheet(|_, _| -3.0, 30.0, 0.5, 0.23, -1.0, &mut rng);
    let input: Vec<SolidPoint> = solid_points(&top, 1).chain(solid_points(&bottom, 2)).collect();
    let run = |skip: &[&str]| {
        let cfg = SolidConfig { cell_mm: 0.4, detect: None, ..Default::default() };
        let (out, _) = trace::run(skip, || build_solid(&input, &[], &cfg));
        // How far off the ridge's crest is.
        let mut off: Vec<f32> = out.mesh.vertices.iter().map(|v| Vec3::from(v.position)).filter(|p| (p.x - 15.0).abs() < 0.6 && p.y > 4.0 && p.y < 26.0 && p.z > 0.0).map(|p| p.z - ridge(p.x)).collect();
        off.sort_by(f32::total_cmp);
        (off[off.len() / 2], out.report.projected_vertices)
    };
    let (without, with) = (run(&["solid: projection"]), run(&[]));
    eprintln!("crest of the ridge, median height error: {:+.3} mm as solved, {:+.3} mm on the data ({} vertices moved)", without.0, with.0, with.1);
    assert!(with.1 > 100 && with.0.abs() < without.0.abs() - 0.01, "{without:?} -> {with:?}");
}

/// In a cloud of a laser pass and a rougher Full-field pass, layers are told apart by the noise of
/// most of it, but the smoothing radius follows the laser's.
#[test]
fn the_smoother_part_of_a_mixed_cloud_sets_the_smoothing() {
    let mut rng = Gauss(29);
    let mut cloud = sheet(|_, _| 0.0, 40.0, 0.5, 0.25, 1.0, &mut rng);
    cloud.retain(|(p, _)| p.x > 10.0);
    cloud.extend(sheet(|_, _| 0.0, 40.0, 0.35, 0.05, 1.0, &mut rng).into_iter().filter(|(p, _)| p.x < 10.0));
    let (p, n): (Vec<Vec3>, Vec<Vec3>) = cloud.into_iter().unzip();
    let (smooth, most) = prep::sheet_noise_range(&p, &n);
    assert!(smooth < 0.06 && most > 0.15, "{smooth} / {most}");
}

/// One rough pass among clean ones does not hide the wall the clean one measured: each pair of
/// opposite points is judged by the noise of its own two scans (review mesh-2).
#[test]
fn one_rough_scan_does_not_hide_the_wall_of_a_thin_sheet() {
    let mut rng = Gauss(29);
    let gap = |p: Vec3| (15.0..25.0).contains(&p.x) && (15.0..25.0).contains(&p.y);
    let mut clean = sheet(|_, _| 0.0, 40.0, 0.4, 0.025, 1.0, &mut rng);
    clean.extend(sheet(|_, _| -0.9, 40.0, 0.4, 0.025, -1.0, &mut rng).into_iter().filter(|(p, _)| !gap(*p)));
    let rough = sheet(|_, _| 0.0, 40.0, 0.4, 0.25, 1.0, &mut rng);
    let input: Vec<SolidPoint> = solid_points(&clean, 1).chain(solid_points(&rough, 2)).collect();
    let out = build_solid(&input, &[], &SolidConfig { cell_mm: 0.3, detect: None, ..Default::default() });
    let rep = &out.report;
    // The underside of the solid in the middle of the gap: faces down.
    let mut under: Vec<f32> = out.mesh.vertices.iter().filter(|v| (18.0..22.0).contains(&v.position[0]) && (18.0..22.0).contains(&v.position[1]) && v.normal[2] < -0.7).map(|v| v.position[2]).collect();
    under.sort_by(f32::total_cmp);
    let under = under.get(under.len() / 2).copied().unwrap_or(f32::NAN);
    eprintln!("noise {:?}: wall {} mm from {} places; underside of the gap at {under} mm", rep.scan_noise, rep.wall_median_mm, rep.wall_measurements);
    assert!((rep.wall_median_mm - 0.9).abs() < 0.1, "wall {} mm from {} places", rep.wall_median_mm, rep.wall_measurements);
    assert!((under + 0.9).abs() < 0.2, "the solid is not about 0.9 mm thick at the gap: its underside lies at {under} mm");
}
