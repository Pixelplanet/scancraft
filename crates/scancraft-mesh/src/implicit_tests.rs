//! Reconstruct ([`super::reconstruct`]) on convex edges and rims, and a diagnostic for where the
//! boundary of a mesh comes from.

use super::*;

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
        let blended = field.eval_with(x, false, usize::MAX, h, None, &grid.nt);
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
            let blended = field.eval_with(x, false, usize::MAX, hh, None, &grid.nt).map_or(f32::NAN, |b| b.0);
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
    let (mut grid, spacing, h) = field_points(cloud, config, &mut stats).expect("points");
    if config.sparse_faces {
        grid.tan = local_tangential(&grid, spacing, Field::for_reconstruct(&grid, spacing, h, config).tangential);
    }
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
    // blended field as well 50-132 (2026-11-29); the rest are where the blended normals barely
    // turn (few side points within the refit radius).
    for (top, side) in [(0.5f32, 0.7f32), (0.5, 0.9), (0.65, 0.9), (0.45, 0.65)] {
        let cloud = plate_sparse_sides(12.0, 4.0, top, side, Vec3::ZERO);
        let off = SurfaceConfig { round_convex_edges: false, sparse_faces: false, ..Default::default() };
        let (wrong_off, _, n) = corners_past_the_rim(&cloud, &off);
        let (wrong, unknown, _) = corners_past_the_rim(&cloud, &SurfaceConfig::default());
        eprintln!("top pitch {top}, side pitch {side}: {wrong} of {n} corners past the rim inside ({wrong_off} with the sharp field alone), {unknown} unknown");
        assert!(3 * wrong <= 2 * wrong_off, "top {top} side {side}: {wrong} of {n} corners past the rim inside ({wrong_off} before)");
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
fn sparse_faces_are_meshed_between_their_points_but_not_past_their_border() {
    // The narrow top of a thin wall seen at a grazing angle is sampled at a coarser pitch than
    // the rest (the synthetic cup's rim): a corner 0.5 mm above it in the middle between four of
    // its points is ~1 mm from each along the surface, beyond the common limit (1.5 spacings of
    // the dense part), so it was unknown and the rim got pinholes. Past the strip's border, where
    // the points lie on one side only, a corner as far out must stay unknown.
    let cloud = dense_and_sparse_plane();
    let count = |config: &SurfaceConfig| {
        with_field(&cloud, config, |field| {
            let mut between = 0;
            let mut beyond = 0;
            for j in 2..19 {
                let y = -15.0 + 1.4 * j as f32 + 0.7;
                for i in 1..6 {
                    between += usize::from(field.eval_corner(Vec3::new(5.0 + 1.4 * i as f32 + 0.7, y, 0.5)).is_some());
                }
                beyond += usize::from(field.eval_corner(Vec3::new(15.0 + 1.2, y, 0.5)).is_some());
            }
            (between, beyond)
        })
    };
    let (between_off, beyond_off) = count(&SurfaceConfig { sparse_faces: false, ..Default::default() });
    let (between, beyond) = count(&SurfaceConfig::default());
    eprintln!("corners known between the sparse points: {between} of 85 ({between_off} without sparse_faces); past the border: {beyond} of 17 ({beyond_off})");
    // (84 of 85 on 2026-11-29; 14 without the setting.)
    assert!(between >= 80, "{between} of 85 corners over the sparse face known");
    assert_eq!(beyond, beyond_off, "the sparse face is continued past its border");
    assert!(between_off < 85, "the case does not need sparse_faces any more");
}

