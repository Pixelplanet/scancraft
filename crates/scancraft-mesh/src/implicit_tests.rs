//! Reconstruct ([`super::reconstruct`]) on convex edges and rims, and a diagnostic for where the
//! boundary of a mesh comes from.

use super::*;
use glam::Vec2;

/// Why the field leaves corner `x` unknown at every kernel width [`Field::eval_corner`] tries:
/// "few" (fewer than 3 points within 2.25 h) or "tangential" (no point near `x` along its
/// tangent plane).
fn unknown_reason(field: &Field, x: Vec3) -> &'static str {
    let h = 2.25 * field.h;
    let g = field.grid;
    let (mut count, mut tangential_min) = (0usize, f32::MAX);
    g.around(x, h, |i| {
        let d = x - g.p[i];
        let d2 = d.length_squared();
        if d2 < h * h {
            count += 1;
            let s = d.dot(g.nt[i]);
            tangential_min = tangential_min.min((d2 - s * s).max(0.0));
        }
    });
    if count < 3 {
        "few"
    } else if tangential_min > field.tangential * field.tangential {
        "tangential"
    } else {
        "weight"
    }
}

/// Diagnostic, not a test: where the boundary of Reconstruct's mesh of a cloud comes from. Every
/// marching-cubes cell with a sign change among its known corners and at least one unknown corner
/// is a cell the mesh's boundary runs through; it goes to a CSV with the reasons its corners are
/// unknown ("unevaluated": outside the band of corners around the points), the nearest point's
/// two normals and the corners' values.
///
/// ```text
/// SCANCRAFT_PREPARED=<eval>/<scene>/prepared.ply SCANCRAFT_DIAG_OUT=cells.csv \
///   cargo test --release -p scancraft-mesh --lib boundary_cells_diagnostic -- --ignored --nocapture
/// ```
#[test]
#[ignore]
fn boundary_cells_diagnostic() {
    let (Ok(input), Ok(out)) = (std::env::var("SCANCRAFT_PREPARED"), std::env::var("SCANCRAFT_DIAG_OUT")) else {
        eprintln!("set SCANCRAFT_PREPARED and SCANCRAFT_DIAG_OUT");
        return;
    };
    let cloud = scancraft_io::import_scan(&input).expect("read the cloud").to_point_cloud();
    let config = SurfaceConfig::default();
    let mut stats = SurfaceStats::default();
    let (grid, spacing, h) = field_points(&cloud, &config, &mut stats).expect("points");
    let field = Field::for_reconstruct(&grid, spacing, h, &config);
    let c = config.cell_mm;
    let corners = band_corners(&grid, c, spacing);
    let known = corner_values(&field, c, spacing, &mut stats);
    let lookup: HashMap<IVec3, Option<f32>> = corners.iter().map(|k| (*k, known.get(k).copied())).collect();
    let mut rows = vec!["x,y,z,unknown,unevaluated,few,tangential,weight,neg,pos,n_x,n_y,n_z,nt_x,nt_y,nt_z,n_nt_deg,values".to_string()];
    let mut totals = [0usize; 4];
    for &cell in &corners {
        let mut vals = Vec::new();
        let (mut neg, mut pos, mut reasons) = (0, 0, [0usize; 4]);
        for o in CORNERS.iter() {
            let k = cell + IVec3::from_array(*o);
            match lookup.get(&k) {
                Some(Some(v)) => {
                    vals.push(format!("{v:.3}"));
                    if *v < 0.0 {
                        neg += 1;
                    } else {
                        pos += 1;
                    }
                }
                Some(None) => {
                    vals.push("nan".into());
                    match unknown_reason(&field, k.as_vec3() * c) {
                        "few" => reasons[1] += 1,
                        "tangential" => reasons[2] += 1,
                        _ => reasons[3] += 1,
                    }
                }
                None => {
                    vals.push("unevaluated".into());
                    reasons[0] += 1;
                }
            }
        }
        let unknown: usize = reasons.iter().sum();
        if unknown == 0 || neg == 0 || pos == 0 {
            continue;
        }
        for (t, r) in totals.iter_mut().zip(reasons) {
            *t += usize::from(r > 0);
        }
        let x = (cell.as_vec3() + Vec3::splat(0.5)) * c;
        let mut best = (f32::MAX, 0usize);
        grid.around(x, 2.0 * c, |i| {
            let d2 = grid.p[i].distance_squared(x);
            if d2 < best.0 {
                best = (d2, i);
            }
        });
        let (n, nt) = if best.0 < f32::MAX { (grid.n[best.1], grid.nt[best.1]) } else { (Vec3::ZERO, Vec3::ZERO) };
        rows.push(format!(
            "{:.3},{:.3},{:.3},{unknown},{},{},{},{},{neg},{pos},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.1},{}",
            x.x,
            x.y,
            x.z,
            reasons[0],
            reasons[1],
            reasons[2],
            reasons[3],
            n.x,
            n.y,
            n.z,
            nt.x,
            nt.y,
            nt.z,
            n.dot(nt).clamp(-1.0, 1.0).acos().to_degrees(),
            vals.join(" ")
        ));
    }
    eprintln!("{} boundary cells; cells with an unevaluated / few / tangential / weight corner: {totals:?}; spacing {spacing:.3} h {h:.3}", rows.len() - 1);
    std::fs::write(out, rows.join("\n") + "\n").expect("write the csv");
}

/// Diagnostic: the free-space test's conditions at the negative corners of the boundary cells
/// `boundary_cells_diagnostic` wrote, near the points listed in SCANCRAFT_DIAG_AT ("x y z;...").
#[test]
#[ignore]
fn free_space_trace() {
    let (Ok(input), Ok(at)) = (std::env::var("SCANCRAFT_PREPARED"), std::env::var("SCANCRAFT_DIAG_AT")) else { return };
    let cloud = scancraft_io::import_scan(&input).expect("read the cloud").to_point_cloud();
    let config = SurfaceConfig::default();
    let mut stats = SurfaceStats::default();
    let (grid, spacing, h) = field_points(&cloud, &config, &mut stats).expect("points");
    let field = Field::for_reconstruct(&grid, spacing, h, &config);
    let c = config.cell_mm;
    for spot in at.split(';') {
        let v: Vec<f32> = spot.split_whitespace().filter_map(|s| s.parse().ok()).collect();
        let x = Vec3::new(v[0], v[1], v[2]);
        let k = (x / c).round().as_ivec3();
        let x = k.as_vec3() * c;
        let plain = field.eval_within(x, true, usize::MAX, h, None);
        let corner = field.eval_corner(x);
        let blended = field.eval_with(x, false, usize::MAX, h, None, if grid.nb.is_empty() { &grid.nt } else { &grid.nb });
        eprintln!("corner {x:?}: field {plain:?} blended {blended:?} corner {corner:?}");
        let Some((f, g)) = plain else { continue };
        let s = g.normalize();
        let q = x - s * (f / g.length());
        let (mut nearest, mut off_sheet) = (f32::MAX, f32::MAX);
        let mut same = 0;
        grid.around(x, h, |i| {
            let d = x - grid.p[i];
            let d2 = d.length_squared();
            if d2 >= h * h {
                return;
            }
            nearest = nearest.min(d2);
            if grid.n[i].dot(s) > 0.5 {
                same += 1;
                let along = d.dot(s);
                off_sheet = off_sheet.min(d2 - along * along);
            }
        });
        let reach = nearest.sqrt() + spacing;
        let margin = 0.25 * spacing;
        eprintln!("  s {s:?} nearest {:.3} off_sheet {:.3} (need > {:.3}) same-facing {same} reach {reach:.3}", nearest.sqrt(), off_sheet.sqrt(), margin);
        grid.around(x, reach, |i| {
            let p = grid.p[i];
            let n = grid.n[i];
            let d = x - p;
            if d.length() > reach || n.dot(s).abs() >= 0.5 {
                return;
            }
            let a = d.dot(n);
            eprintln!("    cross p {p:?} n {n:?} nt {:?} front {a:.3} behind {:.3} cone {}", grid.nt[i], (p - q).dot(s), (d - n * a).length() < FREE_SPACE_CONE * a);
        });
    }
}

/// Diagnostic: every known corner with both fields' values (sharp, blended, the corner value), to
/// SCANCRAFT_DIAG_OUT, for comparing their signs with a true shape outside the crate.
#[test]
#[ignore]
fn corner_fields_dump() {
    let (Ok(input), Ok(out)) = (std::env::var("SCANCRAFT_PREPARED"), std::env::var("SCANCRAFT_DIAG_OUT")) else { return };
    let cloud = scancraft_io::import_scan(&input).expect("read the cloud").to_point_cloud();
    let config = SurfaceConfig::default();
    let mut stats = SurfaceStats::default();
    let (grid, spacing, h) = field_points(&cloud, &config, &mut stats).expect("points");
    let field = Field::for_reconstruct(&grid, spacing, h, &config);
    let c = config.cell_mm;
    let corners = band_corners(&grid, c, spacing);
    let rows: Vec<String> = corners
        .par_iter()
        .filter_map(|k| {
            let x = k.as_vec3() * c;
            let (hh, sharp) = [1.0, 1.5, 2.25].iter().find_map(|s| field.eval_within(x, true, usize::MAX, h * s, None).map(|r| (h * s, r)))?;
            let blended = field.eval_with(x, false, usize::MAX, hh, None, if grid.nb.is_empty() { &grid.nt } else { &grid.nb }).map_or(f32::NAN, |b| b.0);
            let fin = field.eval_corner(x).map_or(f32::NAN, |b| b.0);
            Some(format!("{:.3},{:.3},{:.3},{:.4},{:.4},{:.4}", x.x, x.y, x.z, sharp.0, blended, fin))
        })
        .collect();
    std::fs::write(out, "x,y,z,sharp,blended,final\n".to_string() + &rows.join("\n") + "\n").expect("write");
}


/// Deterministic jitter in [-0.5, 0.5).
fn hash(i: i32, j: i32, k: i32) -> f32 {
    (((i.wrapping_mul(7919) ^ j.wrapping_mul(104_729) ^ k.wrapping_mul(15_485_863)) as f32 * 0.618_034).sin() * 43_758.547).fract().abs() - 0.5
}

/// A scanned point: normals from depth images are some 5-10° off the surface (here up to ~8°,
/// deterministic in the position).
fn oriented(p: Vec3, n: Vec3) -> scancraft_core::Point3D {
    let k = (p * 97.0).as_ivec3();
    let tilt = Vec3::new(hash(k.x, k.y, 21), hash(k.y, k.z, 22), hash(k.z, k.x, 23)) * 0.28;
    let n = (n + tilt - n * tilt.dot(n)).normalize();
    scancraft_core::Point3D { position: p.to_array(), normal: n.to_array(), color: ColorRgba::GRAY, confidence: 2.0 }
}

/// A plate `2 half` wide and `t` thick seen from above and around: the top face on a jittered
/// grid of pitch `s`, the four side faces at pitch `side` (a scan sees them at a grazing angle),
/// the bottom not at all. Lifted off the marching-cubes grid planes by `lift`.
fn plate_sparse_sides(half: f32, t: f32, s: f32, side: f32, lift: Vec3) -> PointCloud {
    let mut v = Vec::new();
    let n = (2.0 * half / s) as i32;
    for i in 0..=n {
        for j in 0..=n {
            let (x, y) = (-half + (i as f32 + 0.6 * hash(i, j, 1)) * s, -half + (j as f32 + 0.6 * hash(i, j, 2)) * s);
            if x.abs() < half && y.abs() < half {
                v.push(oriented(Vec3::new(x, y, 0.01 * hash(i, j, 3)) + lift, Vec3::Z));
            }
        }
    }
    let (along, rows) = ((2.0 * half / side) as i32, (t / side) as i32);
    for k in 0..=rows {
        for i in 0..=along {
            let a = -half + (i as f32 + 0.6 * hash(i, k, 4)) * side;
            let z = -(k as f32 + 0.2 + 0.6 * hash(i, k, 5).abs()) * side;
            if a.abs() >= half || z < -t {
                continue;
            }
            for (p, nn) in [(Vec3::new(a, -half, z), -Vec3::Y), (Vec3::new(a, half, z), Vec3::Y), (Vec3::new(-half, a, z), -Vec3::X), (Vec3::new(half, a, z), Vec3::X)] {
                v.push(oriented(p + lift, nn));
            }
        }
    }
    PointCloud::from_points(v)
}


/// Reconstruct's field over a cloud, for evaluating single corners.
fn with_field<R>(cloud: &PointCloud, config: &SurfaceConfig, f: impl FnOnce(&Field) -> R) -> R {
    let mut stats = SurfaceStats::default();
    let (grid, spacing, h) = field_points(cloud, config, &mut stats).expect("points");
    let field = Field::for_reconstruct(&grid, spacing, h, config);
    f(&field)
}


/// Corners 0.4 mm outside the rim of [`plate_sparse_sides`], at the top face's level and just
/// below it: how many the field puts inside (or on) the plate, and how many it leaves unknown.
fn corners_past_the_rim(cloud: &PointCloud, config: &SurfaceConfig) -> (usize, usize, usize) {
    with_field(cloud, config, |field| {
        let (mut inside, mut unknown, mut n) = (0, 0, 0);
        for k in 0..40 {
            let a = -10.0 + 0.5 * k as f32;
            for (x, y) in [(12.4, a), (-12.4, a), (a, 12.4), (a, -12.4)] {
                for z in [0.0f32, -0.15] {
                    n += 1;
                    match field.eval_corner(Vec3::new(x, y, z)) {
                        Some((v, _)) if v <= 0.0 => inside += 1,
                        None => unknown += 1,
                        _ => {}
                    }
                }
            }
        }
        (inside, unknown, n)
    })
}

#[test]
fn corners_just_past_a_convex_edge_are_outside() {
    // A plate's top face scanned densely, its side faces sparsely (a grazing view), normals some
    // degrees off as from depth images. With the sharp field normals alone (both settings off:
    // main's code of 2026-11-29) the top face is continued past the rim: 82-208 of the 320
    // corners 0.4 mm outside it come out inside, and the mesh gets a lip with an open end there
    // (pinholes along plate rims, box edges and relief flanks in the synthetic scenes). With the
    // blended field as well 50-133 (2026-11-29, a ratio of 0.56-0.63; the rest are where the
    // blended normals barely turn: few side points within the refit radius). The bounds pin that
    // (about 10 % above what is measured) and a ratio of 0.70.
    for (top, side, bound) in [(0.5f32, 0.7f32, 90usize), (0.5, 0.9, 147), (0.65, 0.9, 56), (0.45, 0.65, 111)] {
        let cloud = plate_sparse_sides(12.0, 4.0, top, side, Vec3::ZERO);
        let off = SurfaceConfig { round_convex_edges: false, sparse_faces: false, ..Default::default() };
        let (wrong_off, _, n) = corners_past_the_rim(&cloud, &off);
        let (wrong, unknown, _) = corners_past_the_rim(&cloud, &SurfaceConfig::default());
        eprintln!("top pitch {top}, side pitch {side}: {wrong} of {n} corners past the rim inside ({wrong_off} with the sharp field alone), {unknown} unknown");
        assert!(wrong <= bound, "top {top} side {side}: {wrong} of {n} corners past the rim inside (at most {bound})");
        assert!(10 * wrong <= 7 * wrong_off, "top {top} side {side}: {wrong} of {n} corners past the rim inside ({wrong_off} before)");
    }
}

/// A plane at z = 0: dense (pitch 0.5) for x < 0, and a strip 5 <= x <= 15 sampled sparsely
/// (pitch 1.4 on a grid), normals up.
fn dense_and_sparse_plane() -> PointCloud {
    let mut v = Vec::new();
    for i in 0..60 {
        for j in 0..60 {
            v.push(oriented(Vec3::new(-30.0 + 0.5 * i as f32 + 0.1 * hash(i, j, 31), -15.0 + 0.5 * j as f32 + 0.1 * hash(i, j, 32), 0.0), Vec3::Z));
        }
    }
    for i in 0..=7 {
        for j in 0..=21 {
            v.push(oriented(Vec3::new(5.0 + 1.4 * i as f32 + 0.05 * hash(i, j, 33), -15.0 + 1.4 * j as f32 + 0.05 * hash(i, j, 34), 0.0), Vec3::Z));
        }
    }
    PointCloud::from_points(v)
}

#[test]
fn sparse_faces_are_meshed_between_their_points_and_a_pitch_past_their_border() {
    // The narrow top of a thin wall seen at a grazing angle is sampled at a coarser pitch than
    // the rest (the synthetic cup's rim): a corner 0.5 mm above it in the middle between four of
    // its points is ~1 mm from each along the surface, beyond the common limit (1.5 spacings of
    // the dense part), so it was unknown and the rim got pinholes. Such a sheet is continued
    // 1.5 of its own pitches past its border points (as the dense one 1.5 of its spacings), and
    // not further.
    let cloud = dense_and_sparse_plane();
    let count = |config: &SurfaceConfig| {
        with_field(&cloud, config, |field| {
            let (mut between, mut near, mut far) = (0, 0, 0);
            for j in 2..19 {
                let y = -15.0 + 1.4 * j as f32 + 0.7;
                for i in 1..6 {
                    between += usize::from(field.eval_corner(Vec3::new(5.0 + 1.4 * i as f32 + 0.7, y, 0.5)).is_some());
                }
                near += usize::from(field.eval_corner(Vec3::new(15.0 + 1.2, y, 0.5)).is_some());
                far += usize::from(field.eval_corner(Vec3::new(15.0 + 2.8, y, 0.5)).is_some());
            }
            (between, near, far)
        })
    };
    let off = count(&SurfaceConfig { sparse_faces: false, ..Default::default() });
    let on = count(&SurfaceConfig::default());
    eprintln!("corners known between the sparse points: {} of 85 ({} without sparse_faces); 1.2 mm past the border: {} of 17 ({}); 2.8 mm past it: {} of 17 ({})", on.0, off.0, on.1, off.1, on.2, off.2);
    assert!(on.0 >= 80, "{} of 85 corners over the sparse face known", on.0);
    assert!(off.0 < 20, "the case does not need sparse_faces any more");
    assert_eq!((off.1, off.2), (0, 0));
    assert_eq!(on.2, 0, "the sparse face is continued 2.8 mm past its border");
}

/// A flat sheet at z = 0 (normals up, a few degrees off), jittered grid of pitch `s` over
/// `[-half, half]²`, with the points of the area where `gap(x, y)` holds left out. No wall, no
/// other face: nothing tells the mesher what is in the gap.
fn sheet_with_gap(half: f32, s: f32, gap: impl Fn(f32, f32) -> bool) -> PointCloud {
    let mut v = Vec::new();
    let n = (2.0 * half / s) as i32;
    for i in 0..=n {
        for j in 0..=n {
            let (x, y) = (-half + (i as f32 + 0.6 * hash(i, j, 41)) * s, -half + (j as f32 + 0.6 * hash(i, j, 42)) * s);
            if x.abs() < half && y.abs() < half && !gap(x, y) {
                v.push(oriented(Vec3::new(x, y, 0.01 * hash(i, j, 43)), Vec3::Z));
            }
        }
    }
    PointCloud::from_points(v)
}

/// How many of the probe corners (a lattice over the area where `gap` holds, at z = 0 and ±0.5)
/// the field knows (a corner the field knows is meshed over: the gap is bridged there).
fn known_in_gap(cloud: &PointCloud, config: &SurfaceConfig, gap: impl Fn(f32, f32) -> bool) -> (usize, usize) {
    with_field(cloud, config, |field| {
        let (mut known, mut n) = (0, 0);
        for i in -30..=30 {
            for j in -30..=30 {
                let (x, y) = (0.2 * i as f32, 0.2 * j as f32);
                if !gap(x, y) {
                    continue;
                }
                for z in [0.0f32, 0.5, -0.5] {
                    n += 1;
                    known += usize::from(field.eval_corner(Vec3::new(x, y, z)).is_some());
                }
            }
        }
        (known, n)
    })
}

#[test]
fn sparse_faces_do_not_bridge_gaps_in_a_dense_sheet() {
    // Two scan fragments 1.2-3.4 mm apart, round holes of 1.5-3 mm and slots of 1.5-2.5 mm in a
    // dense sheet (pitch 0.5), with no scanned wall: the border points of a gap have half the
    // neighbours of the rest, which must not make the sheet "sparse" and the gap known. Whatever
    // the common limit bridges (about 2 mm) is the same with `sparse_faces` off; nothing more.
    type Gap = Box<dyn Fn(f32, f32) -> bool>;
    let mut cases: Vec<(String, Gap)> = Vec::new();
    for w in [1.2f32, 1.6, 2.0, 2.6, 3.4] {
        cases.push((format!("strip {w} mm"), Box::new(move |x, _| x.abs() < 0.5 * w)));
    }
    for r in [0.75f32, 1.0, 1.5] {
        cases.push((format!("round hole {} mm", 2.0 * r), Box::new(move |x, y| x.hypot(y) < r)));
    }
    for w in [1.5f32, 2.5] {
        cases.push((format!("slot {w} mm"), Box::new(move |x, y| x.abs() < 0.5 * w && y.abs() < 3.0)));
    }
    let mut worse = Vec::new();
    for (name, gap) in cases {
        let cloud = sheet_with_gap(8.0, 0.5, &gap);
        let (off, n) = known_in_gap(&cloud, &SurfaceConfig { sparse_faces: false, ..Default::default() }, &gap);
        let (on, _) = known_in_gap(&cloud, &SurfaceConfig::default(), &gap);
        eprintln!("{name}: {on} of {n} gap corners known ({off} with sparse_faces off)");
        if on > off {
            worse.push(format!("{name}: {on} against {off} of {n}"));
        }
    }
    assert!(worse.is_empty(), "sparse_faces bridges gaps that stay open without it: {worse:?}");
}

/// The field over six hand-placed points whose limits are set by hand: a corner at the origin,
/// two points `a`, `b` 1.8 mm away along the surface (beyond the common limit of 1.0 mm, within
/// their own 2.0 mm) with normals `na`, `nb`, and four that keep the neighbour count up and stay
/// within the common limit of nothing (limit = common). Whether the field knows the corner.
fn corner_known_between_two_sparse_points(na: Vec3, nb: Vec3) -> bool {
    let sparse = |p: Vec3, n: Vec3| (p, n, 1.0f32, n);
    let dense = |p: Vec3| (p, Vec3::Z, 1.0f32, Vec3::Z);
    let mut points = vec![sparse(Vec3::new(1.8, 0.0, 0.0), na), sparse(Vec3::new(-1.8, 0.0, 0.0), nb)];
    points.extend([dense(Vec3::new(0.0, 2.5, 0.1)), dense(Vec3::new(0.0, -2.5, 0.1)), dense(Vec3::new(0.3, 2.6, -0.1)), dense(Vec3::new(0.3, -2.6, -0.1))]);
    let mut grid = PointGrid::with_tangent_normals(points, 3.0);
    // Limits by position (the grid sorts its points): 2.0 for the two sparse ones, 1.0 for the rest.
    grid.tan = grid.p.iter().map(|p| if p.x.abs() > 1.0 && p.y.abs() < 1.0 { 2.0 } else { 1.0 }).collect();
    let field = Field { grid: &grid, h: 3.0, sigma_r: 1.5, sigma_n: 0.8, iterations: 3, tangential: 1.0, side_vote: 0.7, free_space_test: false, goes_on_reach: 0.0, round_convex: false, fine_h: 0.0, fine_spread: 0.0 };
    field.eval_within(Vec3::ZERO, true, usize::MAX, 3.0, None).is_some()
}

#[test]
fn two_sparse_points_make_a_corner_known_only_on_one_sheet() {
    // Finding 3 of the review: points either side of an edge (or on the far side of a curved
    // surface) have normals that differ a lot, and must not make a corner known together.
    let (z, x) = (Vec3::Z, Vec3::Y);
    assert!(corner_known_between_two_sparse_points(z, z), "two sparse points of one sheet");
    assert!(corner_known_between_two_sparse_points(z, (z + 0.3 * x).normalize()), "17° apart is one sheet");
    assert!(corner_known_between_two_sparse_points(z, z), "again");
    assert!(!corner_known_between_two_sparse_points(z, x), "a top and a side face (90° apart)");
    assert!(!corner_known_between_two_sparse_points(z, (z + x).normalize()), "45° apart");
}

#[test]
fn which_corners_are_known_does_not_depend_on_round_convex_edges() {
    // `round_convex_edges` changes the values of corners (the blended field), not which ones are
    // known: the tangential test keeps the unsmoothed blended normals (`PointGrid::nt`); the
    // smoothed copy the setting adds (`PointGrid::nb`) is used by the blended field only. A
    // corner lattice round the plate with sparse sides (rim, side faces, corners, free space).
    let cloud = plate_sparse_sides(12.0, 4.0, 0.5, 0.9, Vec3::ZERO);
    let known = |round: bool| {
        let config = SurfaceConfig { round_convex_edges: round, sparse_faces: false, ..Default::default() };
        with_field(&cloud, &config, |field| {
            let mut set = Vec::new();
            for i in -22..=22 {
                for j in -22..=22 {
                    for k in -12..=6 {
                        let x = Vec3::new(0.7 * i as f32, 0.7 * j as f32, 0.7 * k as f32);
                        set.push(field.eval_corner(x).is_some());
                    }
                }
            }
            set
        })
    };
    let (off, on) = (known(false), known(true));
    let known_count = off.iter().filter(|k| **k).count();
    eprintln!("{known_count} of {} corners known without round_convex_edges, {} with", off.len(), on.iter().filter(|k| **k).count());
    assert!(known_count > 1000);
    assert!(off == on, "round_convex_edges changes which corners are known");
}

// ------------------------------------------------------------------------------ fine relief

/// A merged plate (pitch 0.6 mm jittered by ±0.12, noise 0.02 mm, normals a few degrees off) with
/// relief narrower than the support radius: two embossed strokes 0.8 mm wide and 0.3 mm high at
/// x = -9 and -5, an engraved groove 0.6 mm wide and 0.4 mm deep at x = 1 (all along y from -8 to
/// 8), and three bumps 2 mm across and 0.2 mm high at x = 7. Seen from above only: the vertical
/// flanks have no points, as in a merged single-pass scan (`relief_fine` of `scancraft-synth`); the
/// normals tilt at the steps as depth-image normals do.
fn fine_relief_cloud() -> PointCloud {
    let height = |x: f32, y: f32| -> f32 {
        let along = y.abs() < 8.0;
        if along && ((x + 9.0).abs() < 0.4 || (x + 5.0).abs() < 0.4) {
            return 0.3;
        }
        if along && (x - 1.0).abs() < 0.3 {
            return -0.4;
        }
        [-4.0f32, 0.0, 4.0].iter().map(|&cy| ((x - 7.0).powi(2) + (y - cy).powi(2)).sqrt()).filter(|r| *r < 1.0).map(|r| 0.1 * (1.0 + (std::f32::consts::PI * r).cos())).fold(0.0, f32::max)
    };
    let (s, half) = (0.6f32, 15.0f32);
    let n = (2.0 * half / s) as i32;
    let mut v = Vec::new();
    for i in 0..=n {
        for j in 0..=n {
            let (x, y) = (-half + (i as f32 + 0.4 * hash(i, j, 41)) * s, -half + (j as f32 + 0.4 * hash(i, j, 42)) * s);
            // Normals as a scanner's depth image gives them: the gradient of the height blurred
            // over 0.5 mm (so tilted by up to ~30-50° at the edges of a step), a few degrees off.
            let blurred = |x: f32, y: f32| (0..9).map(|k| height(x + 0.25 * (k % 3) as f32 - 0.25, y + 0.25 * (k / 3) as f32 - 0.25)).sum::<f32>() / 9.0;
            let e = 0.1;
            let n = Vec3::new(blurred(x - e, y) - blurred(x + e, y), blurred(x, y - e) - blurred(x, y + e), 2.0 * e).normalize();
            v.push(oriented(Vec3::new(x, y, height(x, y) + 0.04 * hash(i, j, 43)), n));
        }
    }
    PointCloud::from_points(v)
}

/// Kept height (top over the plate round it, / true height) of the strokes, the groove and the
/// bumps of [`fine_relief_cloud`] in a mesh: medians over the vertices near each feature's top line
/// (strokes within 0.2 mm of the middle, the groove within 0.15 mm, the bumps within 0.3 mm of
/// their centres) against the vertices 1.6-2.4 mm beside them.
fn fine_relief_kept(mesh: &Mesh) -> (f32, f32, f32) {
    let med = |mut v: Vec<f32>| -> f32 {
        if v.is_empty() {
            return f32::NAN;
        }
        v.sort_by(f32::total_cmp);
        v[v.len() / 2]
    };
    let pts: Vec<Vec3> = mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).collect();
    let line = |xc: f32, within: f32, h: f32| {
        let top = med(pts.iter().filter(|p| (p.x - xc).abs() < within && p.y.abs() < 6.0).map(|p| p.z).collect());
        let base = med(pts.iter().filter(|p| (1.6..2.4).contains(&(p.x - xc).abs()) && p.y.abs() < 6.0 && (p.x - xc).abs() < 2.4).map(|p| p.z).collect());
        (top - base) / h
    };
    let strokes = 0.5 * (line(-9.0, 0.2, 0.3) + line(-5.0, 0.2, 0.3));
    let groove = line(1.0, 0.15, -0.4);
    let bumps = med([-4.0f32, 0.0, 4.0]
        .iter()
        .map(|&cy| {
            let c = Vec2::new(7.0, cy);
            let top = med(pts.iter().filter(|p| Vec2::new(p.x, p.y).distance(c) < 0.3).map(|p| p.z).collect());
            let base = med(pts.iter().filter(|p| (1.6..2.4).contains(&Vec2::new(p.x, p.y).distance(c))).map(|p| p.z).collect());
            (top - base) / 0.2
        })
        .collect());
    (strokes, groove, bumps)
}

#[test]
fn reconstruct_keeps_relief_narrower_than_the_support_radius() {
    // Before (eabc025, app defaults): strokes 52 % of their height raw, 31 % after the app's
    // smoothing, groove 3 % / 1 %. The plain field puts the top of a stroke 0.8 mm wide at the mean
    // of the stroke and the plate within the 1.8 mm kernel, the refit normals lose the step, and
    // 0.7 mm triangles cannot hold a 0.6 mm groove. Now: strokes 111 % / 81 %, groove 44 % / 38 %
    // (the edge refinement alone gives the groove 65 % / 50 % but the strokes only 52 % / 35 %).
    // The bumps (curved, not layered: the relief kernel does not take over) stay at 41 % / 21 %
    // and are not asserted.
    let cloud = fine_relief_cloud();
    let (mut mesh, stats) = crate::implicit::reconstruct(&cloud, &SurfaceConfig::default());
    let raw = fine_relief_kept(&mesh);
    crate::FeatureSmoother { iterations: 4, sigma_normal: 0.5144, ..Default::default() }.smooth(&mut mesh);
    let smoothed = fine_relief_kept(&mesh);
    eprintln!("kept (strokes, groove, bumps): raw {raw:?}, smoothed {smoothed:?}; spacing {:.3} mm, h {:.3} mm, {} outliers", stats.point_spacing_mm, stats.support_radius_mm, stats.removed_outliers);
    assert!(stats.support_radius_mm > 1.6, "the test needs a support radius well above the relief's width: {stats:?}");
    assert!(raw.0 > 0.85 && smoothed.0 > 0.7, "strokes flattened: raw {raw:?}, smoothed {smoothed:?}");
    assert!(raw.1 > 0.3 && smoothed.1 > 0.2, "groove filled: raw {raw:?}, smoothed {smoothed:?}");
    // Nothing exaggerated beyond the eval's limit (125 %).
    assert!(raw.0 < 1.25 && raw.1 < 1.25 && raw.2 < 1.25, "relief exaggerated: {raw:?}");
}

/// A step 6 mm high scanned from above and from the side (pitch 0.5 mm jittered by ±0.1, noise
/// 0.01 mm): the top face z = 0 for x < 0, the wall x = 0 facing +x, the floor z = -6 for x > 0,
/// all for |y| < 8. A convex edge along (0, 0) and a concave one along (0, -6).
fn step_cloud() -> PointCloud {
    let s = 0.5f32;
    let mut v = Vec::new();
    let jitter = |i: i32, j: i32, k: i32| 0.2 * hash(i, j, k) * s;
    for i in 0..48 {
        for j in -16..=16 {
            let (a, y) = ((i as f32 + 0.5) * s + jitter(i, j, 51), j as f32 * s + jitter(i, j, 52));
            let e = 0.02 * hash(i, j, 53);
            if a < 12.0 {
                v.push(oriented(Vec3::new(-a, y, e), Vec3::Z));
                v.push(oriented(Vec3::new(a, y, -6.0 + e), Vec3::Z));
            }
            if a < 6.0 {
                v.push(oriented(Vec3::new(e, y, -a), Vec3::X));
            }
        }
    }
    PointCloud::from_points(v)
}

/// How far the mesh cuts the convex edge of [`step_cloud`] off and fills its concave edge (mm):
/// where each edge's bisector (into the material at the convex edge, out into the free corner at
/// the concave one) crosses the mesh, at y = -5.5, -4.5, ..., 5.5; medians.
/// Parameters t along `d` from `o` where the line crosses a triangle of the mesh (Möller-Trumbore).
fn mesh_crossings(mesh: &Mesh, o: Vec3, d: Vec3) -> Vec<f32> {
    mesh.triangles
        .iter()
        .filter_map(|t| {
            let [a, b, c] = t.indices.map(|i| Vec3::from_array(mesh.vertices[i as usize].position));
            let (e1, e2) = (b - a, c - a);
            let p = d.cross(e2);
            let det = e1.dot(p);
            if det.abs() < 1e-9 {
                return None;
            }
            let s = o - a;
            let u = s.dot(p) / det;
            let q = s.cross(e1);
            let v = d.dot(q) / det;
            (u >= 0.0 && v >= 0.0 && u + v <= 1.0).then(|| e2.dot(q) / det)
        })
        .collect()
}

fn step_edge_offsets(mesh: &Mesh) -> (f32, f32) {
    let crossings = |o: Vec3, d: Vec3| mesh_crossings(mesh, o, d);
    let offset = |corner: Vec2, dir: Vec2| {
        let d = Vec3::new(dir.x, 0.0, dir.y);
        let mut per: Vec<f32> = (-6..6)
            .filter_map(|k| {
                let o = Vec3::new(corner.x, k as f32 + 0.5, corner.y);
                crossings(o, d).into_iter().filter(|t| (-0.5..2.0).contains(t)).min_by(|a, b| a.abs().total_cmp(&b.abs()))
            })
            .collect();
        per.sort_by(f32::total_cmp);
        per.get(per.len() / 2).copied().unwrap_or(f32::NAN)
    };
    (offset(Vec2::ZERO, Vec2::new(-1.0, -1.0).normalize()), offset(Vec2::new(0.0, -6.0), Vec2::new(1.0, 1.0).normalize()))
}

#[test]
fn reconstruct_keeps_edges_sharp_through_the_smoothing() {
    // Before (eabc025, app defaults): the convex edge cut 0.49 mm deep raw and 0.53 mm after the
    // app's smoothing, the concave one filled 0.34 / 0.35 mm (now 0.20 / 0.20 and 0.12 / 0.12).
    // Marching cubes put each edge on one chord of a 0.7 mm cell and the smoother rounds the
    // chord's faces further; the edge refinement puts vertices onto the field along the edge.
    let (mut mesh, _) = crate::implicit::reconstruct(&step_cloud(), &SurfaceConfig::default());
    let raw = step_edge_offsets(&mesh);
    crate::FeatureSmoother { iterations: 4, sigma_normal: 0.5144, ..Default::default() }.smooth(&mut mesh);
    let smoothed = step_edge_offsets(&mesh);
    eprintln!("edge offsets (convex, concave): raw {raw:?}, smoothed {smoothed:?}");
    assert!(smoothed.0 < 0.25 && smoothed.1 < 0.25, "edges rounded: raw {raw:?}, smoothed {smoothed:?}");
}

#[test]
fn relief_kernel_and_edge_refinement_leave_noisy_smooth_surfaces_alone() {
    // A dome of R 60 mm with 0.05 mm noise (pitch 0.6): no layers (the relief kernel stays off)
    // and no edge bends enough to be split. The mesh must stay what it was without both.
    let mut v = Vec::new();
    for i in -40..=40 {
        for j in -40..=40 {
            let (x, y) = ((i as f32 + 0.4 * hash(i, j, 61)) * 0.6, (j as f32 + 0.4 * hash(i, j, 62)) * 0.6);
            let n = Vec3::new(x, y, 60.0).normalize();
            v.push(oriented(n * (60.0 + 0.1 * hash(i, j, 63)) - Vec3::Z * 60.0, n));
        }
    }
    let cloud = PointCloud::from_points(v);
    let (new, _) = crate::implicit::reconstruct(&cloud, &SurfaceConfig::default());
    let (old, _) = crate::implicit::reconstruct(&cloud, &SurfaceConfig { relief_kernel: 0.0, refine_levels: 0, ..Default::default() });
    let added = new.triangles.len() as f32 / old.triangles.len() as f32 - 1.0;
    let shared = old.vertices.len().min(new.vertices.len());
    let moved = (0..shared).map(|i| Vec3::from_array(old.vertices[i].position).distance(Vec3::from_array(new.vertices[i].position))).fold(0.0f32, f32::max);
    eprintln!("{} -> {} triangles ({:.2} % more), vertices moved up to {moved:.4} mm", old.triangles.len(), new.triangles.len(), 100.0 * added);
    assert!(added < 0.01, "a noisy dome was refined: {} -> {} triangles", old.triangles.len(), new.triangles.len());
    assert!(moved < 0.01, "the relief kernel moved a noisy dome's vertices by {moved} mm");
}

/// A 2 mm plate (top and bottom face on a jittered 0.5 mm grid, noise 0.02 mm) with a through bore of
/// R 1.6 mm round the origin whose wall is scanned as 5 rings of points (0.5 mm round, normals
/// towards the axis), the way a bore comes out of a merged scan.
fn bore_plate() -> PointCloud {
    let mut v = Vec::new();
    let s = 0.5f32;
    for i in -30..=30 {
        for j in -30..=30 {
            let (x, y) = ((i as f32 + 0.4 * hash(i, j, 71)) * s, (j as f32 + 0.4 * hash(i, j, 72)) * s);
            if x.hypot(y) > 1.62 && x.abs() < 14.0 && y.abs() < 14.0 {
                v.push(oriented(Vec3::new(x, y, 0.02 * hash(i, j, 73)), Vec3::Z));
                v.push(oriented(Vec3::new(x, y, -2.0 + 0.02 * hash(i, j, 74)), -Vec3::Z));
            }
        }
    }
    for k in 0..5 {
        for a in 0..20 {
            let ang = (a as f32 + 0.3 * hash(a, k, 75)) * std::f32::consts::TAU / 20.0;
            let r = 1.6 + 0.02 * hash(a, k, 76);
            v.push(oriented(Vec3::new(r * ang.cos(), r * ang.sin(), -0.2 - 0.4 * k as f32 + 0.1 * hash(a, k, 77)), -Vec3::new(ang.cos(), ang.sin(), 0.0)));
        }
    }
    PointCloud::from_points(v)
}

/// The bore's diameter at mid-depth along x and y (mm), mean: the distance between the nearest
/// crossings of the mesh either side of the axis.
fn bore_diameter(mesh: &Mesh) -> f32 {
    let along = |d: Vec3| {
        let c = mesh_crossings(mesh, Vec3::new(0.0, 0.0, -1.0), d);
        let pos = c.iter().copied().filter(|t| *t > 0.0).fold(f32::MAX, f32::min);
        let neg = c.iter().copied().filter(|t| *t < 0.0).fold(f32::MIN, f32::max);
        pos - neg
    };
    0.5 * (along(Vec3::X) + along(Vec3::Y))
}

#[test]
fn edge_refinement_does_not_widen_a_bore() {
    // Guard, not a reproduction: on the synthetic grille, pilot recesses and louvres the first
    // refinement widened the openings by 0.1-0.5 mm (vertices the arc limit stopped short of the
    // zero set, see `refined_vertices_lie_on_the_field`); this clean bore does not show it (it
    // passes on 906696d too). It keeps the refinement from changing a bore's width.
    let cloud = bore_plate();
    let smoother = crate::FeatureSmoother { iterations: 4, sigma_normal: 0.5144, ..Default::default() };
    let width = |levels: usize| {
        let (mut mesh, _) = crate::implicit::reconstruct(&cloud, &SurfaceConfig { refine_levels: levels, ..Default::default() });
        let raw = bore_diameter(&mesh);
        smoother.smooth(&mut mesh);
        (raw, bore_diameter(&mesh), mesh.triangles.len())
    };
    let (plain, refined) = (width(0), width(2));
    eprintln!("bore diameter (true 3.2): raw / smoothed, triangles: no refinement {plain:?}, refined {refined:?}");
    assert!((refined.1 - plain.1).abs() < 0.05, "refinement moved the bore from {} to {} mm", plain.1, refined.1);
    assert!((refined.1 - 3.2).abs() < 0.25, "bore {} mm for 3.2", refined.1);
}

/// Largest and 99th percentile distance (mm) of the mesh's vertices from the field's zero set
/// (`|f| / |grad f|` at the vertex), for the field over `cloud`.
fn vertex_distances_from_the_field(cloud: &PointCloud, config: &SurfaceConfig) -> (f32, f32) {
    let (mesh, _) = crate::implicit::reconstruct(cloud, config);
    let mut d: Vec<f32> = with_field(cloud, config, |field| {
        mesh.vertices
            .iter()
            .filter_map(|v| field.eval(Vec3::from_array(v.position), false))
            .map(|(f, g)| (f / g.length().max(1e-6)).abs())
            .collect()
    });
    d.sort_by(f32::total_cmp);
    (d.last().copied().unwrap_or(0.0), d[d.len() * 99 / 100])
}

#[test]
fn refined_vertices_lie_on_the_field() {
    // A vertex the arc limit stopped short of the zero set lies neither on the chord nor on the
    // surface (it widened bores by 0.1-0.5 mm on the synthetic grille). The 99th percentile of the
    // vertices' distance from the field before this check (906696d): step 0.089 mm, bore plate
    // 0.048, fine relief 0.072; now 0.048 (the unrefined mesh's own), 0.012, 0.030. The maxima are
    // marching-cubes vertices at edges and do not change.
    for (name, cloud) in [("step", step_cloud()), ("bore plate", bore_plate()), ("fine relief", fine_relief_cloud())] {
        let plain = vertex_distances_from_the_field(&cloud, &SurfaceConfig { refine_levels: 0, ..Default::default() });
        let refined = vertex_distances_from_the_field(&cloud, &SurfaceConfig::default());
        eprintln!("{name}: vertices off the field (max, p99) mm: without refinement {plain:?}, refined {refined:?}");
        assert!(refined.1 < plain.1.max(0.02) + 0.02, "{name}: 99 % of the refined mesh's vertices lie within {} mm of the field (unrefined mesh: {})", refined.1, plain.1);
    }
}

#[test]
fn stacked_layers_marks_stray_sheets_and_not_relief() {
    // The relief field must stay off where a sheet of points lies 0.5-1.6 mm right behind another
    // one facing the same way (laser strays, ghost layers), and on where relief's levels (0.3-0.4 mm
    // apart, side by side) are.
    let mark = |cloud: &PointCloud| {
        let pts: Vec<(Vec3, Vec3, f32)> = cloud.points.iter().map(|p| (Vec3::from_array(p.position), Vec3::from_array(p.normal).normalize(), 1.0)).collect();
        let grid = PointGrid::new(pts, 2.0);
        let stacked = stacked_layers(&grid, 0.6);
        stacked.iter().filter(|s| **s).count() as f32 / stacked.len() as f32
    };
    // The relief plate: nothing stacked (a few edge points at most).
    let relief = mark(&fine_relief_cloud());
    // The same plate with a second, equally dense sheet 0.8 mm behind it.
    let mut doubled = fine_relief_cloud();
    let behind: Vec<_> = doubled.points.iter().map(|p| scancraft_core::Point3D { position: [p.position[0], p.position[1], p.position[2] - 0.8], ..p.clone() }).collect();
    for p in behind {
        doubled.push(p);
    }
    let both = mark(&doubled);
    eprintln!("stacked share: relief plate {relief:.3}, with a sheet 0.8 mm behind {both:.3}");
    assert!(relief < 0.03, "relief marked as stacked layers: {relief}");
    assert!(both > 0.9, "a sheet 0.8 mm behind another is not marked: {both}");
}

/// The layer filter on both faces of a 2 mm plate as rough as a Full-field scan: they stay whole
/// and in place; a clean cloud keeps the fixed distances and loses a sparse layer behind the
/// surface as before.
#[test]
fn the_layer_filter_keeps_a_rough_plate_and_drops_a_stray_layer() {
    use crate::solid::tests_noise::{sheet, Gauss};
    let filter = |points: &[(Vec3, Vec3)], follow: bool| -> (Vec<bool>, PointGrid) {
        let pts: Vec<(Vec3, Vec3, f32)> = points.iter().map(|&(p, n)| (p, n, 1.0)).collect();
        let spacing = point_spacing(&PointGrid::new(pts.clone(), 2.0));
        let h = 3.0 * spacing;
        let grid = PointGrid::new(pts, h);
        let noise = if follow { crate::solid::prep::sheet_noise(&grid.p, &grid.n) } else { 0.0 };
        (dense_layers(&grid, 1.5 * spacing, 1.25 * h, spacing, noise), grid)
    };
    let mut rng = Gauss(41);
    // The back is seen by fewer rays than the top.
    let mut plate = sheet(|_, _| 0.0, 40.0, 0.5, 0.25, 1.0, &mut rng);
    plate.extend(sheet(|_, _| -2.0, 40.0, 0.57, 0.25, -1.0, &mut rng));
    let left = |follow: bool| {
        let (keep, grid) = filter(&plate, follow);
        let back: Vec<f32> = (0..keep.len()).filter(|&i| keep[i] && grid.n[i].z < 0.0).map(|i| grid.p[i].z + 2.0).collect();
        (back.len(), back.iter().sum::<f32>() / back.len() as f32)
    };
    let all: Vec<f32> = plate.iter().filter(|e| e.1.z < 0.0).map(|e| e.0.z + 2.0).collect();
    let mean = all.iter().sum::<f32>() / all.len() as f32;
    let (was, now) = (left(false), left(true));
    eprintln!("back of the plate: {} points, fixed distances keep {was:?}, now {now:?} (all: mean {mean:+.4})", all.len());
    assert!(was.0 * 10 < all.len() * 8, "the fixed distances do not show the fault: {was:?} of {}", all.len());
    assert!(now.0 * 100 > all.len() * 99, "{} of {} points of the back dropped", all.len() - now.0, all.len());
    assert!((now.1 - mean).abs() < 0.01, "the back moves by {} mm", now.1 - mean);

    // The fill of a removed sticker, five times as dense as the scan, is on the top face.
    let evenly = |rng: &mut Gauss| {
        let mut p = sheet(|_, _| 0.0, 40.0, 0.62, 0.25, 1.0, rng);
        p.retain(|e| Vec2::new(e.0.x - 20.0, e.0.y - 20.0).length() > 4.0);
        p.extend(sheet(|_, _| 0.0, 40.0, 0.3, 0.0, 1.0, rng).into_iter().filter(|e| Vec2::new(e.0.x - 20.0, e.0.y - 20.0).length() <= 4.0));
        p.extend(sheet(|_, _| -2.0, 40.0, 0.62, 0.25, -1.0, rng));
        p
    };
    let filled = evenly(&mut rng);
    let (keep, grid) = filter(&filled, true);
    let under = |i: &usize| grid.n[*i].z < 0.0 && Vec2::new(grid.p[*i].x - 20.0, grid.p[*i].y - 20.0).length() < 3.5;
    let (all, left) = ((0..keep.len()).filter(under).count(), (0..keep.len()).filter(under).filter(|&i| keep[i]).count());
    eprintln!("under the sticker fill: {left} of {all} points of the back left");
    assert!(all > 60 && left * 100 >= all * 95, "{left} of {all} points under a sticker's fill left");

    for sigma in [0.025, 0.1] {
        let mut cloud = sheet(|_, _| 0.0, 40.0, 0.5, sigma, 1.0, &mut rng);
        let strays: Vec<_> = sheet(|_, _| -1.0, 40.0, 0.9, sigma, 1.0, &mut rng).into_iter().filter(|(p, _)| p.x > 5.0 && p.x < 35.0 && p.y > 5.0 && p.y < 35.0).collect();
        cloud.extend(&strays);
        let (keep, grid) = filter(&cloud, true);
        let stay = (0..keep.len()).filter(|&i| keep[i] && grid.p[i].z < -0.6).count();
        assert!(stay * 20 < strays.len(), "noise {sigma}: {stay} of {} strays stay", strays.len());
        if sigma < 0.05 {
            assert_eq!(keep, filter(&cloud, false).0, "a clean cloud is treated differently");
        }
    }
}

fn cloud_of(points: &[(Vec3, Vec3)]) -> PointCloud {
    PointCloud::from_points(points.iter().map(|(p, n)| Point3D { position: p.to_array(), normal: n.to_array(), color: ColorRgba::new(176, 176, 170, 255), confidence: 2.0 }).collect())
}

/// Reconstruct with the noise's support radius and without it: (rms or height by `measure`, radius).
fn with_and_without_the_wide_radius(points: &[(Vec3, Vec3)], cell_mm: f32, measure: impl Fn(&[Vec3]) -> f32) -> [(f32, SurfaceStats); 2] {
    let cloud = cloud_of(points);
    [&[][..], &["field: support radius"]].map(|skip| {
        let ((mesh, stats), _) = trace::run(skip, || reconstruct(&cloud, &SurfaceConfig { cell_mm, ..Default::default() }));
        (measure(&mesh.vertices.iter().map(|v| Vec3::from(v.position)).collect::<Vec<_>>()), stats)
    })
}

/// A rough cloud is averaged over a wider radius, which makes the surface smoother; a clean one
/// is not.
#[test]
fn a_rough_cloud_is_averaged_over_a_wider_radius() {
    use crate::solid::tests_noise::{sheet, Gauss};
    let rms = |v: &[Vec3]| {
        let z: Vec<f32> = v.iter().filter(|p| p.x > 4.0 && p.x < 26.0 && p.y > 4.0 && p.y < 26.0).map(|p| p.z).collect();
        (z.iter().map(|z| z * z).sum::<f32>() / z.len() as f32).sqrt()
    };
    let [with, without] = with_and_without_the_wide_radius(&sheet(|_, _| 0.0, 30.0, 0.5, 0.25, 1.0, &mut Gauss(13)), 0.7, rms);
    eprintln!("rough sheet: {:.4} mm rms at a {:.2} mm radius, {:.4} at {:.2}", with.0, with.1.support_radius_mm, without.0, without.1.support_radius_mm);
    assert!(with.1.support_radius_mm > 1.15 * without.1.support_radius_mm, "{:?}", with.1);
    assert!(with.0 < 0.9 * without.0, "{} mm rms, {} without the wider radius", with.0, without.0);
    let [with, without] = with_and_without_the_wide_radius(&sheet(|_, _| 0.0, 30.0, 0.5, 0.025, 1.0, &mut Gauss(13)), 0.7, rms);
    assert!(with.1.support_radius_mm == without.1.support_radius_mm && with.0 == without.0);
}

/// Studs all over a part, and a groove in two passes laid 0.5 mm beside each other, are meshed as
/// with the radius the point spacing asks for.
#[test]
fn relief_all_over_and_doubled_passes_do_not_widen_the_radius() {
    use crate::solid::tests_noise::{relief, studs, Gauss};
    for sigma in [0.025, 0.09] {
        for (h, pitch) in [(0.8, 2.5), (0.6, 2.0)] {
            let off = |v: f32| (v / pitch - (v / pitch).round()) * pitch;
            let height = |v: &[Vec3]| {
                let mean = |from: f32, to: f32| {
                    let z: Vec<f32> = v.iter().filter(|p| p.x > 4.0 && p.x < 26.0 && p.y > 4.0 && p.y < 26.0 && (from..to).contains(&(off(p.x).hypot(off(p.y)) / pitch))).map(|p| p.z).collect();
                    z.iter().sum::<f32>() / z.len().max(1) as f32
                };
                mean(0.0, 0.15) - mean(0.55, 1.0)
            };
            let cloud = relief(studs(h, pitch), 30.0, 0.42, sigma, &mut Gauss(7));
            let [with, without] = with_and_without_the_wide_radius(&cloud, 0.35, height);
            eprintln!("studs {h} mm every {pitch} mm at {sigma} mm noise: {:.3} mm high at a {:.2} mm radius ({:.3} at {:.2})", with.0, with.1.support_radius_mm, without.0, without.1.support_radius_mm);
            assert!(with.1.support_radius_mm < 1.1 * without.1.support_radius_mm, "the studs widen the radius: {:?}", with.1);
            assert!(with.0 > 0.95 * without.0 && with.0 > 0.75 * h, "studs {h} mm high come out {} mm", with.0);
        }
    }
    let groove = |x: f32| if (x - 15.0).abs() < 0.5 { -0.5 } else { 0.0 };
    let mut rng = Gauss(9);
    let mut two = relief(|x, _| groove(x), 30.0, 0.6, 0.025, &mut rng);
    two.extend(relief(|x, _| groove(x) - 0.5, 30.0, 0.6, 0.025, &mut rng));
    let [with, without] = with_and_without_the_wide_radius(&two, 0.7, |_| 0.0);
    assert!(with.1.support_radius_mm < 1.05 * without.1.support_radius_mm, "two clean passes 0.5 mm apart widen the radius: {:?}", with.1);
}

/// Lines of strays 0.65 mm behind the top of a 3 mm plate as rough as a Full-field scan do not
/// pull the surface inwards: the layer filter's distances reach past them at that noise.
#[test]
fn strays_close_behind_a_rough_surface_are_not_meshed() {
    use crate::solid::tests_noise::{sheet, stray_lines, Gauss};
    let mut rng = Gauss(23);
    let mut points = sheet(|_, _| 0.0, 40.0, 0.5, 0.23, 1.0, &mut rng);
    points.extend(stray_lines(0.65, 0.115, &mut rng));
    points.extend(sheet(|_, _| -3.0, 40.0, 0.5, 0.23, -1.0, &mut rng));
    // As in the app, after the artefact clean-up.
    let (cloud, _) = crate::prepare_points(&cloud_of(&points), &[], &crate::PrepareConfig::default());
    let low = |skip: &[&str]| {
        let ((mesh, _), _) = trace::run(skip, || reconstruct(&cloud, &SurfaceConfig { cell_mm: 0.7, ..Default::default() }));
        // The top above the lines.
        let z: Vec<f32> = mesh.vertices.iter().map(|v| Vec3::from(v.position)).filter(|p| p.x > 4.0 && p.x < 36.0 && p.y > 4.0 && p.y < 36.0 && p.z > -1.5 && (0.3..1.7).contains(&p.x.rem_euclid(9.0))).map(|p| p.z).collect();
        z.iter().filter(|z| **z < -0.3).count() as f32 / z.len() as f32
    };
    let (was, now) = (low(&["field: strays"]), low(&[]));
    eprintln!("above the strays {:.1} % of the surface is more than 0.3 mm too low, {:.1} % without the stray test", 100.0 * now, 100.0 * was);
    assert!(was > 0.1 && now < 0.06, "{now} of the surface too low, {was} without the stray test");
}

/// The "Suppress scan artefacts" switch reaches the stray pass of the field: with it off, nothing
/// 0.4-1.6 mm behind a rough surface is taken as a stray (and counted as one).
#[test]
fn the_stray_pass_follows_the_suppress_artefacts_switch() {
    use crate::solid::tests_noise::{sheet, Gauss};
    let mut rng = Gauss(41);
    // A rough top with a 1 mm wide groove, 0.8 mm deep, whose floor lies where strays do.
    let mut points = sheet(|x, _| if (19.5..20.5).contains(&x) { -0.8 } else { 0.0 }, 40.0, 0.4, 0.12, 1.0, &mut rng);
    points.extend(sheet(|_, _| -3.0, 40.0, 0.4, 0.12, -1.0, &mut rng));
    let cloud = cloud_of(&points);
    let run = |config: &SurfaceConfig| reconstruct(&cloud, config);
    let (_, on) = run(&SurfaceConfig { cell_mm: 0.7, ..Default::default() });
    let (off_mesh, off) = run(&SurfaceConfig { cell_mm: 0.7, drop_strays: false, ..Default::default() });
    // The same as the pass skipped by the trace.
    let ((skipped_mesh, skipped), _) = trace::run(&["field: strays"], || run(&SurfaceConfig { cell_mm: 0.7, ..Default::default() }));
    eprintln!("strays dropped: on {} / off {} / skipped {}; removed in all {} / {} / {}", on.dropped_strays, off.dropped_strays, skipped.dropped_strays, on.removed_outliers, off.removed_outliers, skipped.removed_outliers);
    assert!(on.dropped_strays > 0, "the default drops no strays at noise {}: {:?}", on.layer_noise_mm, on);
    assert!(on.removed_outliers >= on.dropped_strays, "the strays are part of the removed points");
    assert_eq!(off.dropped_strays, 0);
    assert_eq!(off.removed_outliers, skipped.removed_outliers);
    assert_eq!(off_mesh.vertices.len(), skipped_mesh.vertices.len());
    assert!(off_mesh.vertices.iter().zip(&skipped_mesh.vertices).all(|(a, b)| a.position == b.position), "the switch is not the skipped pass");
    // What of the groove floor is meshed, for the report (not asserted: the other passes may take it).
    let (on_mesh, _) = run(&SurfaceConfig { cell_mm: 0.7, ..Default::default() });
    let floor = |m: &crate::Mesh| m.vertices.iter().filter(|v| (19.8..20.2).contains(&v.position[0]) && v.position[1] > 5.0 && v.position[1] < 35.0 && v.position[2] < -0.5 && v.position[2] > -1.2).count();
    eprintln!("groove floor vertices: switch on {}, off {}", floor(&on_mesh), floor(&off_mesh));
}

/// A dense High-Detail scan with very high noise (0.35 mm at 0.39 mm pitch) must not expand its
/// support radius to 14x noise (~4.9 mm), which flattens curvature and shifts the outer surface
/// outward.
#[test]
fn a_dense_very_noisy_cloud_caps_its_support_radius() {
    use crate::solid::tests_noise::{sheet, Gauss};
    let mut rng = Gauss(31);
    let points = sheet(|_, _| 0.0, 30.0, 0.39, 0.35, 1.0, &mut rng);
    let cloud = cloud_of(&points);
    let (_, stats_capped) = reconstruct(&cloud, &SurfaceConfig { cell_mm: 0.7, ..Default::default() });
    let ((_, stats_raw), _) = trace::run(&["field: support radius"], || reconstruct(&cloud, &SurfaceConfig { cell_mm: 0.7, ..Default::default() }));
    eprintln!(
        "dense noisy sheet: spacing {:.3}, base reach {:.3}, capped support {:.3} (ratio {:.2})",
        stats_capped.point_spacing_mm,
        stats_raw.support_radius_mm,
        stats_capped.support_radius_mm,
        stats_capped.support_radius_mm / stats_raw.support_radius_mm
    );
    assert!(stats_capped.support_radius_mm > 1.15 * stats_raw.support_radius_mm);
    assert!(stats_capped.support_radius_mm <= 1.005 * MAX_SUPPORT_REACH * stats_raw.support_radius_mm, "{:?}", stats_capped);
}

/// What the wider radius and its cap are for: the surface of a strongly curved dome scanned that way is
/// smoother than with the radius the spacing asks for, and does not move outwards.
#[test]
fn the_capped_radius_smooths_a_noisy_dome_and_leaves_it_in_place() {
    use crate::solid::tests_noise::{relief, Gauss};
    let (r, mid) = (25.0f32, 15.0f32);
    let height = move |x: f32, y: f32| (r * r - (x - mid).powi(2) - (y - mid).powi(2)).max(0.0).sqrt() - r;
    let cloud = cloud_of(&relief(height, 30.0, 0.39, 0.3, &mut Gauss(31)));
    // Median error (outwards positive) and the 95th percentile of its size.
    let error = |skip: &[&str]| {
        let ((mesh, _), _) = trace::run(skip, || reconstruct(&cloud, &SurfaceConfig { cell_mm: 0.7, ..Default::default() }));
        let mut e: Vec<f32> = mesh.vertices.iter().map(|v| Vec3::from(v.position)).filter(|p| (p.x - mid).hypot(p.y - mid) < 11.0).map(|p| p.distance(Vec3::new(mid, mid, -r)) - r).collect();
        e.sort_by(f32::total_cmp);
        let mut size: Vec<f32> = e.iter().map(|e| e.abs()).collect();
        size.sort_by(f32::total_cmp);
        (e[e.len() / 2], size[size.len() * 95 / 100])
    };
    let (with, without) = (error(&[]), error(&["field: support radius"]));
    eprintln!("dome R {r}: median {:+.4} mm, 95 % within {:.4} mm; without the wider radius {:+.4} / {:.4}", with.0, with.1, without.0, without.1);
    assert!(with.1 < 0.6 * without.1, "95 % within {} mm, {} without the wider radius", with.1, without.1);
    assert!(with.0.abs() < 0.03, "the dome moved by {} mm", with.0);
}

/// Lines of laser strays 0.6-1 mm behind a face as rough as ScanCraft's own laser scans, facing
/// its way: where the distances of the layer filter follow the noise, a stray counted the near
/// fringe of the face as its own sheet and stayed. The face itself stays whole.
#[test]
fn strays_hanging_off_a_rough_laser_sheet_go() {
    use crate::solid::tests_noise::{sheet, stray_lines, Gauss};
    let mut rng = Gauss(47);
    let face = sheet(|_, _| 0.0, 40.0, 0.37, 0.13, 1.0, &mut rng);
    for (depth, share) in [(0.6, 1.0), (0.6, 0.5), (0.75, 1.0), (0.95, 0.5)] {
        let strays: Vec<(Vec3, Vec3)> = stray_lines(depth, 0.065, &mut rng).into_iter().filter(|_| rng.uniform() < share).collect();
        let pts: Vec<(Vec3, Vec3, f32)> = face.iter().chain(&strays).map(|&(p, n)| (p, n, 1.0)).collect();
        let spacing = point_spacing(&PointGrid::new(pts.clone(), 2.0));
        let h = 3.0 * spacing;
        let grid = PointGrid::new(pts, h);
        let noise = crate::solid::prep::sheet_noise(&grid.p, &grid.n);
        assert!(crate::solid::prep::layer_gap(0.6 * spacing, noise) > 0.6 * spacing, "not a rough cloud: noise {noise}, spacing {spacing}");
        let keep = dense_layers(&grid, 1.5 * spacing, 1.25 * h, spacing, noise);
        // The grid sorts its points.
        let key = |p: Vec3| p.to_array().map(f32::to_bits);
        let stray: std::collections::HashSet<[u32; 3]> = strays.iter().map(|e| key(e.0)).collect();
        let (mut left, mut lost) = (0, 0);
        for (p, keep) in grid.p.iter().zip(&keep) {
            match stray.contains(&key(*p)) {
                true => left += usize::from(*keep),
                false => lost += usize::from(!*keep),
            }
        }
        eprintln!("{} strays {depth} mm behind (noise {noise:.3}, spacing {spacing:.3}): {left} left, {lost} of {} points of the face lost", strays.len(), face.len());
        assert!(left * 5 < strays.len(), "{depth} mm behind: {left} of {} strays left", strays.len());
        assert!(lost * 200 < face.len(), "{lost} of {} points of the face lost", face.len());
    }
}

/// A few tilted points close behind a closed face, as a rough High Detail scan leaves them, are no
/// wall of a hole: the free-space test must not open the face down to them, two, three or four together.
#[test]
fn tilted_points_behind_a_closed_face_do_not_open_it() {
    use crate::solid::tests_noise::{sheet, Gauss};
    let config = SurfaceConfig { cell_mm: 0.5, ..Default::default() };
    for strays in [2, 3, 4] {
        // Mesh vertices in pits, summed over a few clouds: as it is, without the look at the sheet in
        // front of the points, and without the free-space test.
        let mut sums = [0usize; 3];
        for seed in 61..65 {
            let mut rng = Gauss(seed);
            let mut points = sheet(|_, _| 0.0, 40.0, 0.39, 0.2, 1.0, &mut rng);
            for k in 0..25 {
                let at = Vec3::new(6.0 + 7.0 * (k % 5) as f32, 6.0 + 7.0 * (k / 5) as f32, 0.0);
                let a = 2.4 * k as f32;
                let n = Vec3::new(a.cos(), a.sin(), 0.15).normalize();
                let side = Vec3::new(-a.sin(), a.cos(), 0.0);
                for j in 0..strays {
                    points.push((at + side * (0.7 * (rng.uniform() - 0.5)) + n * (0.1 * rng.uniform()) - Vec3::Z * (0.5 + 0.15 * (j % 3) as f32), n));
                }
            }
            let cloud = cloud_of(&points);
            let deep = |skip: &[&str], config: &SurfaceConfig| {
                let ((mesh, _), _) = trace::run(skip, || reconstruct(&cloud, config));
                mesh.vertices.iter().map(|v| Vec3::from(v.position)).filter(|p| (3.0..37.0).contains(&p.x) && (3.0..37.0).contains(&p.y) && p.z < -0.45).count()
            };
            let found = [deep(&[], &config), deep(&["field: closed sheets"], &config), deep(&[], &SurfaceConfig { free_space: false, ..config.clone() })];
            sums.iter_mut().zip(found).for_each(|(s, f)| *s += f);
        }
        let [now, before, without] = sums;
        eprintln!("{strays} strays a spot: {now} vertices in pits, {before} without the look ahead, {without} without the free-space test");
        assert!(before > 3 * without.max(1), "{strays}: the cloud does not show the fault: {sums:?}");
        assert!(now < before / 2, "{strays}: {now} vertices in pits, {before} before");
    }
}

/// Bores through a plate, `diameter` wide, that lean by `lean` degrees; the wall has points all round.
/// How many of four spots in each (0.55 of the radius from its axis at the face) the mesh covers: as it
/// is, without the look at the sheet in front of the wall, and without the free-space test.
fn covered_bores(diameter: f32, lean: f32, spacing: f32, seed: u64) -> ([usize; 3], usize) {
    use crate::solid::tests_noise::{sheet, Gauss};
    let mut rng = Gauss(seed);
    let r = 0.5 * diameter;
    let (sin, cos) = lean.to_radians().sin_cos();
    let axis = Vec3::new(sin, 0.0, -cos);
    let pitch = 4.0 + diameter;
    let count = (36.0 / pitch) as usize;
    let holes: Vec<Vec3> = (0..count * count).map(|k| Vec3::new(4.0 + r + pitch * (k % count) as f32, 4.0 + r + pitch * (k / count) as f32, 0.0)).collect();
    // The bore meets the face in an ellipse.
    let in_a_hole = |p: Vec3| holes.iter().any(|h| (p - *h).cross(axis).length() < r - 0.1);
    let mut points: Vec<(Vec3, Vec3)> = sheet(|_, _| 0.0, 40.0, spacing, 0.02, 1.0, &mut rng).into_iter().filter(|(p, _)| !in_a_hole(*p)).collect();
    let round = (std::f32::consts::PI * diameter / spacing).ceil() as usize;
    for h in &holes {
        for i in 0..round.max(8) {
            let a = std::f32::consts::TAU * (i as f32 + 0.5) / round.max(8) as f32;
            let out = Vec3::new(cos * a.cos(), a.sin(), sin * a.cos());
            for j in 0..6 {
                let p = *h + out * r + axis * (0.2 + 0.4 * j as f32 + out.z * r / cos);
                points.push((p, -out));
            }
        }
    }
    let cloud = cloud_of(&points);
    let covered = |skip: &[&str], free_space: bool| {
        let ((mesh, _), _) = trace::run(skip, || reconstruct(&cloud, &SurfaceConfig { cell_mm: 0.35, free_space, ..Default::default() }));
        let spots = holes.iter().flat_map(|h| [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y].map(|d| *h + d * (0.55 * r)));
        spots.filter(|s| mesh_crossings(&mesh, *s, Vec3::Z).iter().any(|t| t.abs() < 0.9)).count()
    };
    ([covered(&[], true), covered(&["field: closed sheets"], true), covered(&[], false)], 4 * holes.len())
}

/// Bores that lean, and small ones: the look at the sheet in front of a wall closes none that is wider
/// than its disk ([`GOES_ON_REACH`]), and covers little more of the ones a little narrower.
#[test]
fn leaning_and_small_bores_stay_open() {
    for (diameter, lean, spacing) in [(3.0, 25.0, 0.65), (2.0, 25.0, 0.65), (1.5, 20.0, 0.65), (1.5, 0.0, 0.65), (1.2, 0.0, 0.65), (1.05, 0.0, 0.65)] {
        let mut sums = [0usize; 3];
        let mut spots = 0;
        for seed in 81..84 {
            let (c, n) = covered_bores(diameter, lean, spacing, seed);
            sums.iter_mut().zip(c).for_each(|(s, f)| *s += f);
            spots += n;
        }
        eprintln!("bores {diameter} mm, lean {lean}, spacing {spacing}: {} of {spots} spots covered, {} without the look ahead, {} without the free-space test", sums[0], sums[1], sums[2]);
        assert!(sums[0] <= sums[1] + spots / 20, "bores {diameter} mm, lean {lean}: {sums:?} of {spots}");
        if diameter >= 2.2 * spacing {
            assert!(sums[0] <= sums[1] + spots / 200, "bores {diameter} mm, lean {lean}: {sums:?} of {spots}");
        }
    }
}

/// Holes of 1.5 mm, a little over two point spacings, stay open: the face beyond the hole is not the
/// sheet carrying on in front of its wall ([`GOES_ON_REACH`]).
#[test]
fn small_holes_between_sparse_points_stay_open() {
    use crate::solid::tests_noise::{sheet, Gauss};
    let mut rng = Gauss(71);
    let holes: Vec<Vec3> = (0..36).map(|k| Vec3::new(6.0 + 5.5 * (k % 6) as f32, 6.0 + 5.5 * (k / 6) as f32, 0.0)).collect();
    let in_a_hole = |p: Vec3| holes.iter().any(|h| (p - *h).truncate().length() < 0.6);
    let mut points: Vec<(Vec3, Vec3)> = sheet(|_, _| 0.0, 40.0, 0.65, 0.02, 1.0, &mut rng).into_iter().filter(|(p, _)| !in_a_hole(*p)).collect();
    for h in &holes {
        for i in 0..8 {
            for j in 0..5 {
                let a = std::f32::consts::TAU * (i as f32 + 0.5) / 8.0;
                let out = Vec3::new(a.cos(), a.sin(), 0.0);
                points.push((*h + out * 0.75 - Vec3::Z * (0.2 + 0.4 * j as f32), -out));
            }
        }
    }
    // Four spots in every hole, 0.4 mm from its axis: how many the mesh covers.
    let covered = |free_space: bool| {
        let (mesh, _) = reconstruct(&cloud_of(&points), &SurfaceConfig { cell_mm: 0.35, free_space, ..Default::default() });
        let spots = holes.iter().flat_map(|h| [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y].map(|d| *h + d * 0.4));
        spots.filter(|s| mesh_crossings(&mesh, *s, Vec3::Z).iter().any(|t| t.abs() < 0.9)).count()
    };
    let (now, without) = (covered(true), covered(false));
    eprintln!("{now} of 144 spots covered, {without} without the free-space test");
    assert!(without > 30, "the holes stay open by themselves: {without}");
    assert!(now <= 3, "{now} of 144 spots covered");
}

/// A sheet of 20 x 10 mm that turns round at x = 20 and runs back 2 mm under itself, as the skin does past
/// the last points of an open rim, with a pit in its middle whose walls no point faces either.
fn curled_sheet() -> (Vec<Vec3>, Vec<[u32; 3]>) {
    use crate::solid::tests_noise::Gauss;
    let mut rng = Gauss(5);
    let (columns, rows) = (48u32, 21u32);
    let mut v = Vec::new();
    for i in 0..columns {
        for j in 0..rows {
            let (u, y) = (0.5 * i as f32, 0.5 * j as f32);
            let bend = ((u - 20.0) / 0.5).clamp(0.0, std::f32::consts::PI);
            let back = (u - 20.0 - 0.5 * std::f32::consts::PI).max(0.0);
            let pit = (8.0..=11.0).contains(&u) && (4.0..=6.0).contains(&y);
            let z = 0.5 * (bend.cos() - 1.0) - if pit { 1.0 } else { 0.0 };
            let rough = if pit { 0.0 } else { 0.06 };
            v.push(Vec3::new(u.min(20.0) + 0.5 * bend.sin() - back + rough * rng.next(), y + rough * rng.next(), z + rough * rng.next()));
        }
    }
    let mut t = Vec::new();
    for i in 0..columns - 1 {
        for j in 0..rows - 1 {
            let (a, b, c, d) = (i * rows + j, (i + 1) * rows + j, (i + 1) * rows + j + 1, i * rows + j + 1);
            t.extend([[a, b, c], [a, c, d]]);
        }
    }
    (v, t)
}

/// The skin that curls under goes, the scanned sheet and the walls of the pit stay, and the cut is one
/// clean line: one rim, which touches itself nowhere.
#[test]
fn skin_that_curls_under_at_an_open_rim_is_cut_off() {
    let (v, t) = curled_sheet();
    let points = (0..=50 * 25).map(|k| (Vec3::new(0.4 * (k % 51) as f32, 0.4 * (k / 51) as f32, 0.0), Vec3::Z, 1.0)).collect();
    let kept = peel_curled_rims(&v, t.clone(), &PointGrid::new(points, 1.5), 0.8);
    let normal = |t: &[u32; 3]| {
        let [a, b, c] = t.map(|i| v[i as usize]);
        (b - a).cross(c - a).normalize()
    };
    let flat = |t: &&[u32; 3]| t.iter().all(|&i| i < 41 * 21);
    assert_eq!(kept.iter().filter(flat).count(), t.iter().filter(flat).count(), "scanned sheet or pit cut");
    let under = |t: &[[u32; 3]]| t.iter().filter(|t| normal(t).z < -0.3).count();
    eprintln!("{} of {} triangles stay, {} of {} facing down", kept.len(), t.len(), under(&kept), under(&t));
    assert!(under(&t) > 150 && under(&kept) <= 2, "{} of {} facing down stay", under(&kept), under(&t));
    one_clean_rim(&t, &kept);
}

/// `kept` has one open rim, which touches itself nowhere, and no triangle of `all` that went has two
/// neighbours that stayed (a nick).
fn one_clean_rim(all: &[[u32; 3]], kept: &[[u32; 3]]) {
    let edges = |t: &[u32; 3]| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
    let directed: HashSet<(u32, u32)> = kept.iter().flat_map(edges).collect();
    let next: Vec<(u32, u32)> = directed.iter().copied().filter(|&(a, b)| !directed.contains(&(b, a))).collect();
    let along: HashMap<u32, u32> = next.iter().copied().collect();
    assert_eq!(along.len(), next.len(), "the rim touches itself");
    let (start, mut at, mut steps) = (next[0].0, next[0].1, 1);
    while at != start {
        at = along[&at];
        steps += 1;
    }
    assert_eq!(steps, next.len(), "more than one rim");
    let stayed: HashSet<[u32; 3]> = kept.iter().copied().collect();
    let nicks = all.iter().filter(|t| !stayed.contains(*t) && edges(t).iter().filter(|&&(a, b)| directed.contains(&(b, a))).count() >= 2).count();
    assert_eq!(nicks, 0, "nicks in the rim");
}

/// A flat sheet of unit squares, two triangles each; the points face the other way on the squares marked `#`.
/// What stays, and how many squares went as a whole.
fn cut_flat_sheet(squares: &[&str]) -> (Vec<[u32; 3]>, Vec<[u32; 3]>) {
    let (w, h) = (squares[0].len() as u32, squares.len() as u32);
    let v: Vec<Vec3> = (0..(w + 1) * (h + 1)).map(|k| Vec3::new((k % (w + 1)) as f32, (k / (w + 1)) as f32, 0.0)).collect();
    let (mut t, mut points) = (Vec::new(), Vec::new());
    for (y, row) in squares.iter().enumerate() {
        for (x, c) in row.bytes().enumerate() {
            let a = y as u32 * (w + 1) + x as u32;
            for tri in [[a, a + 1, a + w + 2], [a, a + w + 2, a + w + 1]] {
                points.push((tri.iter().map(|&i| v[i as usize]).sum::<Vec3>() / 3.0, if c == b'#' { -Vec3::Z } else { Vec3::Z }, 1.0));
                t.push(tri);
            }
        }
    }
    let kept = peel_curled_rims(&v, t.clone(), &PointGrid::new(points, 1.0), 0.2);
    (t, kept)
}

/// Two cuts from opposite sides would meet in one vertex: the rim would touch itself there.
#[test]
fn two_cuts_do_not_meet_in_one_vertex() {
    let (all, kept) = cut_flat_sheet(&[
        "............", //
        "######......",
        "######......",
        "######......",
        "......######",
        "......######",
        "......######",
        "............",
    ]);
    eprintln!("{} of {} triangles stay", kept.len(), all.len());
    one_clean_rim(&all, &kept);
    assert!(kept.len() < all.len() - 40, "{} of {}", kept.len(), all.len());
}

/// The way from the rim to the patch in the middle is closed again, because a second cut touches it: the
/// patch would be a hole, and stays.
#[test]
fn what_no_longer_hangs_on_the_rim_is_put_back() {
    let (all, kept) = cut_flat_sheet(&[
        "..............", //
        "......####....",
        ".....#####....",
        ".....#........",
        "######........",
        "......####....",
        "......####....",
        "......####....",
    ]);
    eprintln!("{} of {} triangles stay", kept.len(), all.len());
    one_clean_rim(&all, &kept);
    let above = |t: &[[u32; 3]]| t.iter().filter(|t| t.iter().all(|&i| i < 5 * 15)).count();
    assert_eq!(above(&kept), above(&all), "a hole in the middle");
    assert!(kept.len() < all.len() - 10, "{} of {}", kept.len(), all.len());
}

/// A flat sheet of `w` x `h` mm in steps of 0.5 mm, facing up, and points 1 mm apart where `scanned` says so.
fn flat_sheet(w: f32, h: f32, scanned: impl Fn(f32, f32) -> bool) -> (Vec<Vec3>, Vec<[u32; 3]>, PointGrid) {
    let (nx, ny) = ((2.0 * w) as u32, (2.0 * h) as u32);
    let v = (0..(nx + 1) * (ny + 1)).map(|k| Vec3::new(0.5 * (k % (nx + 1)) as f32, 0.5 * (k / (nx + 1)) as f32, 0.0)).collect();
    let t = (0..nx * ny).map(|k| k / nx * (nx + 1) + k % nx).flat_map(|a| [[a, a + 1, a + nx + 2], [a, a + nx + 2, a + nx + 1]]).collect();
    let spots = (0..=(w as u32)).flat_map(|x| (0..=(h as u32)).map(move |y| (x as f32, y as f32)));
    let points = spots.filter(|&(x, y)| scanned(x, y)).map(|(x, y)| (Vec3::new(x, y, 0.0), Vec3::Z, 1.0)).collect();
    (v, t, PointGrid::new(points, 2.0))
}

/// A gap between points of one sheet is no curled skin, though no point lies within two spacings of its
/// middle. Past the last points the mesh goes back to two spacings.
#[test]
fn a_gap_between_points_stays_meshed() {
    let (v, t, points) = flat_sheet(40.0, 20.0, |x, _| x <= 12.0 || (17.0..=30.0).contains(&x));
    let kept = peel_curled_rims(&v, t.clone(), &points, 2.0);
    let up_to = |t: &[[u32; 3]], from: f32, to: f32| t.iter().filter(|t| t.iter().all(|&i| (from..=to).contains(&v[i as usize].x))).count();
    assert_eq!(up_to(&kept, 0.0, 31.5), up_to(&t, 0.0, 31.5), "scanned sheet or gap cut");
    assert_eq!(up_to(&kept, 32.5, 40.0), 0);
    one_clean_rim(&t, &kept);
}

/// What hung on curled skin alone stays when it was scanned, also under the share of the largest piece at
/// which loose pieces go before the cut; what a single stray holds goes, however many triangles it has.
#[test]
fn small_scanned_pieces_stay_and_crumbs_go() {
    let (piece, stray) = (|x: f32, y: f32| x == 125.0 && (30.0..=33.0).contains(&y), |x: f32, y: f32| x == 125.0 && y == 80.0);
    let (v, t, points) = flat_sheet(130.0, 115.0, |x, y| x <= 115.0 || piece(x, y) || stray(x, y));
    let (w, kept) = without_curled_rims(v, t, &points, 1.0, 24);
    let at = |y0: f32, y1: f32| kept.iter().filter(|t| t.iter().all(|&i| w[i as usize].x > 120.0 && (y0..y1).contains(&w[i as usize].y))).count();
    let (near_piece, near_stray) = (at(25.0, 40.0), at(75.0, 85.0));
    eprintln!("{} triangles stay, {near_piece} of them in the small piece, {near_stray} at the stray", kept.len());
    assert!(near_piece > 100 && (near_piece as f32) < SurfaceConfig::default().min_component_fraction * kept.len() as f32);
    assert_eq!(near_stray, 0);
}

/// A sheet of 20 x 20 mm scanned from above with much noise: its rim curls under.
fn noisy_sheet() -> PointCloud {
    use crate::solid::tests_noise::Gauss;
    let mut rng = Gauss(7);
    let mut points = Vec::new();
    for k in 0..67 * 67 {
        let spot = 0.3 * Vec3::new((k % 67) as f32 + 0.3 * rng.next(), (k / 67) as f32 + 0.3 * rng.next(), 0.0);
        points.push((spot + 0.25 * rng.next() * Vec3::Z, (Vec3::Z + 0.4 * Vec3::new(rng.next(), rng.next(), rng.next())).normalize()));
    }
    cloud_of(&points)
}

/// How much of the mesh (mm²) faces down, and the points further than 1 mm from every vertex.
fn facing_down_and_uncovered(mesh: &Mesh, cloud: &PointCloud) -> (f32, usize) {
    let p: Vec<Vec3> = mesh.vertices.iter().map(|v| Vec3::from(v.position)).collect();
    let down = mesh.triangles.iter().map(|t| 0.5 * (p[t.indices[1] as usize] - p[t.indices[0] as usize]).cross(p[t.indices[2] as usize] - p[t.indices[0] as usize]));
    let area = down.filter(|n| n.z < -0.2 * n.length()).map(|n| n.length()).sum();
    let grid = PointGrid::new(p.iter().map(|&p| (p, Vec3::Z, 1.0)).collect(), 1.0);
    let covered = |q: Vec3| {
        let mut any = false;
        grid.around(q, 1.0, |i| any = any || (grid.p[i] - q).length() < 1.0);
        any
    };
    (area, cloud.points.iter().filter(|q| !covered(Vec3::from(q.position))).count())
}

/// The step as Reconstruct runs it: less of the mesh faces away from the scan, no scanned spot is lost.
#[test]
fn reconstruct_cuts_off_curled_rims() {
    let cloud = noisy_sheet();
    let run = |peel_rims| reconstruct(&cloud, &SurfaceConfig { cell_mm: 0.5, peel_rims, ..Default::default() });
    let ((before, _), (after, stats)) = (run(false), run(true));
    let ((down_before, lost_before), (down, lost)) = (facing_down_and_uncovered(&before, &cloud), facing_down_and_uncovered(&after, &cloud));
    eprintln!("facing down {down_before:.1} -> {down:.1} mm², spots lost {lost_before} -> {lost}, {} triangles cut", stats.peeled_triangles);
    assert!(stats.peeled_triangles > 0 && down < 0.5 * down_before, "{down_before} -> {down}");
    assert!(lost <= lost_before, "{lost_before} -> {lost}");
}

/// A cloud read from a file without normals has `[0, 0, 1]` everywhere; its steep walls stay.
#[test]
fn placeholder_normals_do_not_cost_the_walls() {
    use crate::solid::tests_noise::Gauss;
    let mut rng = Gauss(3);
    let mut cloud = PointCloud::default();
    for i in 0..=20 {
        for j in 0..126 {
            let (z, a) = (0.5 * i as f32, 0.05 * j as f32);
            let r = 10.0 - 0.14 * z + 0.05 * rng.next();
            cloud.points.push(Point3D { normal: [0.0, 0.0, 1.0], ..oriented(Vec3::new(r * a.cos(), r * a.sin(), z), Vec3::Z) });
        }
    }
    let run = |peel_rims| reconstruct(&cloud, &SurfaceConfig { cell_mm: 0.7, peel_rims, ..Default::default() });
    let ((before, _), (after, stats)) = (run(false), run(true));
    eprintln!("walls stay: {} -> {} triangles", before.triangles.len(), after.triangles.len());
    assert!(before.triangles.len() > 2000, "{}", before.triangles.len());
    assert_eq!((stats.peeled_triangles, after.triangles.len()), (0, before.triangles.len()));
}

/// Without an open edge nothing goes, whichever way the points face.
#[test]
fn a_closed_skin_is_not_cut() {
    let v = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z];
    let t = vec![[0, 2, 4], [2, 1, 4], [1, 3, 4], [3, 0, 4], [2, 0, 5], [1, 2, 5], [3, 1, 5], [0, 3, 5]];
    let grid = PointGrid::new(vec![(Vec3::Z, Vec3::Z, 1.0)], 1.0);
    assert_eq!(peel_curled_rims(&v, t.clone(), &grid, 3.0), t);
    assert_eq!(peel_curled_rims(&v, t[1..].to_vec(), &grid, 3.0), t[1..4].to_vec());
}
