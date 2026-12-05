//! Make Solid and Reconstruct on through holes and slots: openings the scan saw stay open and
//! keep their width.

use super::*;
use glam::Vec3;
use scancraft_core::Mesh;

/// Deterministic jitter in [-0.5, 0.5).
fn hash(i: i32, j: i32, k: i32) -> f32 {
    (((i.wrapping_mul(7919) ^ j.wrapping_mul(104_729) ^ k.wrapping_mul(15_485_863)) as f32 * 0.618_034).sin() * 43_758.547).fract().abs() - 0.5
}

/// A plate 2 `half` wide, `t` thick (top at z = 0), with round through holes of radius `r` at
/// `holes` (xy), sampled like a scan: top face (scan 1), bottom face (scan 2) on jittered grids of
/// pitch `s`, and the bore walls (normals into the hole, from both scans) at about half that
/// density, as the synthetic scanner sees them through the hole.
pub(crate) fn plate_with_holes(half: f32, t: f32, r: f32, holes: &[(f32, f32)], s: f32) -> Vec<SolidPoint> {
    let mut v = Vec::new();
    let n = (2.0 * half / s) as i32;
    let in_hole = |x: f32, y: f32| holes.iter().any(|&(hx, hy)| (x - hx).hypot(y - hy) < r);
    for i in 0..=n {
        for j in 0..=n {
            for (k, z, nz, scan) in [(1, 0.0f32, 1.0f32, 1u8), (2, -t, -1.0, 2)] {
                let x = -half + (i as f32 + 0.6 * hash(i, j, k)) * s;
                let y = -half + (j as f32 + 0.6 * hash(i, j, k + 7)) * s;
                if x.abs() > half || y.abs() > half || in_hole(x, y) {
                    continue;
                }
                v.push(SolidPoint { position: Vec3::new(x, y, z + 0.01 * hash(i, j, k + 13)), normal: Vec3::new(0.0, 0.0, nz), scan });
            }
        }
    }
    // Side faces of the plate.
    let layers = (t / s).ceil() as i32;
    for l in 0..=layers {
        let z = -t * l as f32 / layers as f32;
        for i in 0..=n {
            let a = -half + i as f32 * s;
            for (p, nn) in [(Vec3::new(a, -half, z), -Vec3::Y), (Vec3::new(a, half, z), Vec3::Y), (Vec3::new(-half, a, z), -Vec3::X), (Vec3::new(half, a, z), Vec3::X)] {
                v.push(SolidPoint { position: p, normal: nn, scan: 1 });
            }
        }
    }
    // Bore walls at half the face density.
    let wall_s = s * std::f32::consts::SQRT_2;
    let around = ((std::f32::consts::TAU * r / wall_s).ceil() as i32).max(6);
    let rows = ((t / wall_s).ceil() as i32).max(2);
    for (h, &(hx, hy)) in holes.iter().enumerate() {
        for a in 0..around {
            for row in 0..rows {
                let th = (a as f32 + 0.5 * hash(a, row, h as i32)) / around as f32 * std::f32::consts::TAU;
                let z = -t * (row as f32 + 0.5 + 0.4 * hash(a, row, h as i32 + 3)) / rows as f32;
                let d = Vec3::new(th.cos(), th.sin(), 0.0);
                v.push(SolidPoint { position: Vec3::new(hx, hy, z) + d * r, normal: -d, scan: if z > -t / 2.0 { 1 } else { 2 } });
            }
        }
    }
    v
}

/// Ray-triangle crossings of the line `o + s d`, as the parameters `s`.
pub(crate) fn crossings(mesh: &Mesh, o: Vec3, d: Vec3) -> Vec<f32> {
    let mut out = Vec::new();
    for t in &mesh.triangles {
        let [a, b, c] = t.indices.map(|i| Vec3::from_array(mesh.vertices[i as usize].position));
        let (e1, e2) = (b - a, c - a);
        let p = d.cross(e2);
        let det = e1.dot(p);
        if det.abs() < 1e-9 {
            continue;
        }
        let tv = o - a;
        let u = tv.dot(p) / det;
        let q = tv.cross(e1);
        let v = d.dot(q) / det;
        if u < 0.0 || v < 0.0 || u + v > 1.0 {
            continue;
        }
        out.push(e2.dot(q) / det);
    }
    out.sort_by(|a, b| a.total_cmp(b));
    out
}

/// Diameter of the opening round `c` along `d` (unit, across the axis): the crossings nearest to
/// `c` on either side.
pub(crate) fn width_across(mesh: &Mesh, c: Vec3, d: Vec3) -> Option<f32> {
    let x = crossings(mesh, c, d);
    let pos = x.iter().copied().filter(|s| *s > 0.0).fold(f32::MAX, f32::min);
    let neg = x.iter().copied().filter(|s| *s < 0.0).fold(f32::MIN, f32::max);
    (pos < f32::MAX && neg > f32::MIN).then_some(pos - neg)
}

/// Whether the axis line through `c` (along z, over `half_len` either side) meets the mesh.
pub(crate) fn axis_open(mesh: &Mesh, c: Vec3, half_len: f32) -> bool {
    crossings(mesh, c, Vec3::Z).iter().all(|s| s.abs() > half_len)
}

pub(crate) fn mid_diameters(mesh: &Mesh, holes: &[(f32, f32)], t: f32) -> Vec<f32> {
    holes
        .iter()
        .flat_map(|&(x, y)| {
            let c = Vec3::new(x, y, -t / 2.0);
            [Vec3::X, Vec3::Y, Vec3::new(1.0, 1.0, 0.0).normalize()].map(|d| width_across(mesh, c, d).unwrap_or(0.0))
        })
        .collect()
}

#[test]
fn round_holes_through_a_plate_keep_their_diameter_at_mid_thickness() {
    // Holes of 1.5, 3 and 4.5 mm through a 2 mm plate, faces and bores scanned (like the
    // synthetic grille and screw plate): Make Solid narrowed them at mid-thickness to 1.00, 2.72
    // and 4.27 mm (the walls bulged into the hole by 0.1-0.25 mm).
    let t = 2.0;
    for r in [0.75f32, 1.5, 2.25] {
        let holes = [(-6.0, -6.0), (6.0, -6.0), (-6.0, 6.0), (6.0, 6.0)];
        let pts = plate_with_holes(12.0, t, r, &holes, 0.45);
        let res = build_solid(&pts, &[], &SolidConfig::default());
        let d = mid_diameters(&res.mesh, &holes, t);
        let open = holes.iter().filter(|&&(x, y)| axis_open(&res.mesh, Vec3::new(x, y, -t / 2.0), 1.5)).count();
        let mean = d.iter().sum::<f32>() / d.len() as f32;
        eprintln!("hole {:.2} mm: mid-thickness diameters {:?}, mean {mean:.3}; {open} of 4 open", 2.0 * r, d.iter().map(|v| (v * 100.0).round() / 100.0).collect::<Vec<_>>());
        assert_eq!(open, holes.len(), "hole {} mm capped", 2.0 * r);
        assert!((mean - 2.0 * r).abs() < 0.12, "hole {} mm is {mean:.3} mm wide at mid-thickness", 2.0 * r);
        // Single stations still come out up to 0.4 mm narrow on the 1.5 mm holes (the old code:
        // down to 1.04); a bound that catches a cap or a collapse.
        let worst = d.iter().map(|v| (v - 2.0 * r).abs()).fold(0.0f32, f32::max);
        assert!(worst < 0.45, "hole {} mm: a station is {worst:.3} mm off", 2.0 * r);
    }
}

/// A plate 2 `half` wide, `t` thick, with straight through slots (round ends) of width `w`, 14 mm
/// long, along y at x = `xs`, sampled like [`plate_with_holes`] (the walls a little denser).
pub(crate) fn plate_with_slots(half: f32, t: f32, w: f32, xs: &[f32], s: f32) -> Vec<SolidPoint> {
    let r = w / 2.0;
    let len = 14.0f32;
    let dist = |x: f32, y: f32, cx: f32| (x - cx).hypot((y.abs() - (len / 2.0 - r)).max(0.0));
    let mut v: Vec<SolidPoint> = plate_with_holes(half, t, 0.0, &[], s);
    v.retain(|p| p.normal.z.abs() < 0.5 || xs.iter().all(|&cx| dist(p.position.x, p.position.y, cx) >= r));
    // The walls about 3/4 as dense as the faces (the merged grille: 1.7 against 2.2 points/mm²).
    let wall_s = s * 1.15;
    let rows = ((t / wall_s).ceil() as i32).max(2);
    for (k, &cx) in xs.iter().enumerate() {
        // Walls: the two long sides and the round ends, normals into the slot.
        let straight = len - w;
        let n_side = (straight / wall_s).ceil() as i32;
        let n_end = ((std::f32::consts::PI * r / wall_s).ceil() as i32).max(3);
        for row in 0..rows {
            let z = |a: i32| -t * (row as f32 + 0.5 + 0.4 * hash(a, row, k as i32 + 5)) / rows as f32;
            for a in 0..=n_side {
                let y = -straight / 2.0 + straight * a as f32 / n_side as f32;
                for side in [-1.0f32, 1.0] {
                    let zz = z(a + if side > 0.0 { 1000 } else { 0 });
                    v.push(SolidPoint { position: Vec3::new(cx + side * r, y, zz), normal: Vec3::new(-side, 0.0, 0.0), scan: if zz > -t / 2.0 { 1 } else { 2 } });
                }
            }
            for a in 0..n_end {
                for end in [-1.0f32, 1.0] {
                    let th = std::f32::consts::PI * (a as f32 + 0.5) / n_end as f32;
                    let d = Vec3::new(th.cos(), end * th.sin(), 0.0);
                    let zz = z(a + if end > 0.0 { 3000 } else { 2000 });
                    let c = Vec3::new(cx, end * straight / 2.0, zz);
                    v.push(SolidPoint { position: c + d * r, normal: -d, scan: if zz > -t / 2.0 { 1 } else { 2 } });
                }
            }
        }
    }
    v
}

#[test]
fn through_slots_keep_their_width_at_mid_thickness() {
    // Slots of 1.5 and 3 mm through a 3 mm plate (like the synthetic vent plate): Make Solid
    // narrowed them at mid-thickness (1.5 -> 1.32 mm on the vent plate).
    let t = 3.0;
    for w in [1.5f32, 3.0] {
        let xs = [-6.0, 6.0];
        let pts = plate_with_slots(14.0, t, w, &xs, 0.45);
        let res = build_solid(&pts, &[], &SolidConfig::default());
        let mut widths = Vec::new();
        let mut open = 0;
        for &x in &xs {
            for y in [-3.0f32, 0.0, 3.0] {
                let c = Vec3::new(x, y, -t / 2.0);
                widths.push(width_across(&res.mesh, c, Vec3::X).unwrap_or(0.0));
                open += usize::from(axis_open(&res.mesh, c, t / 2.0 + 0.3));
            }
        }
        let mean = widths.iter().sum::<f32>() / widths.len() as f32;
        eprintln!("slot {w:.1} mm: mid-thickness widths {:?}, mean {mean:.3}; {open} of {} stations open", widths.iter().map(|v| (v * 100.0).round() / 100.0).collect::<Vec<_>>(), widths.len());
        assert_eq!(open, widths.len(), "slot {w} mm capped");
        assert!((mean - w).abs() < 0.12, "slot {w} mm is {mean:.3} mm wide at mid-thickness");
    }
}

/// Points as a cloud for Reconstruct (observation count 2, as an imported pass).
pub(crate) fn cloud_of(pts: &[SolidPoint]) -> scancraft_core::PointCloud {
    scancraft_core::PointCloud::from_points(
        pts.iter().map(|p| scancraft_core::Point3D { position: p.position.to_array(), normal: p.normal.to_array(), color: scancraft_core::ColorRgba::GRAY, confidence: 2.0 }).collect(),
    )
}

#[test]
fn reconstruct_keeps_holes_with_scanned_bores_open() {
    // Holes of 1.5 and 3 mm through a 2 mm plate at the merged model's pitch (~0.65 mm), the bores
    // scanned. On the synthetic grille Reconstruct closed 93 of 99 holes of 1.5 mm (0.52 mm where
    // open) and 6 of 36 of 3 mm: its layer filter dropped the bore walls as a sparse layer between
    // the faces, and the faces were then extrapolated across. The face around the hole must stay.
    let t = 2.0;
    for r in [0.75f32, 1.5] {
        let holes = [(-6.0, -6.0), (6.0, -6.0), (-6.0, 6.0), (6.0, 6.0)];
        let pts = plate_with_holes(12.0, t, r, &holes, 0.65);
        let (mesh, stats) = crate::implicit::reconstruct(&cloud_of(&pts), &crate::SurfaceConfig::default());
        let open = holes.iter().filter(|&&(x, y)| axis_open(&mesh, Vec3::new(x, y, -t / 2.0), t / 2.0 + 0.3)).count();
        let d = mid_diameters(&mesh, &holes, t);
        let measured: Vec<f32> = d.iter().copied().filter(|v| *v > 0.0).collect();
        let mean = measured.iter().sum::<f32>() / measured.len().max(1) as f32;
        // The top face between the holes is still there.
        let face = [(0.0f32, 0.0f32), (0.0, -6.0), (-6.0, 0.0)].iter().filter(|&&(x, y)| crossings(&mesh, Vec3::new(x, y, 1.0), -Vec3::Z).iter().any(|s| (s - 1.0).abs() < 0.15)).count();
        eprintln!("hole {:.1} mm: {open} of 4 open, mid-thickness diameter {mean:.3} ({} measured), face kept at {face} of 3; {stats:?}", 2.0 * r, measured.len());
        assert_eq!(open, holes.len(), "hole {} mm closed", 2.0 * r);
        assert!(measured.len() >= 10 && (mean - 2.0 * r).abs() < 0.2, "hole {} mm: {mean:.3} mm wide at mid-thickness ({} of 12 measured)", 2.0 * r, measured.len());
        // Single stations of the 1.5 mm holes still spread by up to ±0.5 mm (ovals at 2 grid cells
        // across); a bound that catches a cap or a collapse.
        let worst = measured.iter().map(|v| (v - 2.0 * r).abs()).fold(0.0f32, f32::max);
        eprintln!("  worst station {worst:.3} mm off");
        assert!(worst < 0.6, "hole {} mm: a station is {worst:.3} mm off", 2.0 * r);
        assert_eq!(face, 3, "the face between the holes is gone");
    }
}

#[test]
fn reconstruct_keeps_slots_open_at_their_width() {
    // Slots of 1.5 and 3 mm through a 3 mm plate (the vent plate's 1.5 mm slot came out 1.10 mm
    // wide and closed at 3 of 5 stations). A regression guard: this synthetic case passes with
    // the old mesher too (its walls are dense enough for the layer filter); the hole test above
    // is the one the old mesher fails. Not covered: the same slots through a 2 mm plate with
    // these walls (only 3 rows of wall points) still close at some stations.
    let t = 3.0;
    for w in [1.5f32, 3.0] {
        let xs = [-6.0, 6.0];
        // Off the marching-cubes grid planes (0.7 mm): a face exactly on one gives corner values
        // of about 0 there, which is not what a scan does.
        let lift = Vec3::new(0.0, 0.0, 0.23);
        let mut pts = plate_with_slots(14.0, t, w, &xs, 0.65);
        for p in &mut pts {
            p.position += lift;
        }
        let (mesh, _) = crate::implicit::reconstruct(&cloud_of(&pts), &crate::SurfaceConfig::default());
        let (mut widths, mut open) = (Vec::new(), 0);
        for &x in &xs {
            for y in [-3.0f32, 0.0, 3.0] {
                let c = Vec3::new(x, y, -t / 2.0) + lift;
                if let Some(v) = width_across(&mesh, c, Vec3::X) {
                    widths.push(v);
                }
                open += usize::from(axis_open(&mesh, c, t / 2.0 + 0.3));
            }
        }
        let mean = widths.iter().sum::<f32>() / widths.len().max(1) as f32;
        eprintln!("slot {w:.1} mm: {open} of 6 open, mid-thickness widths {:?}", widths.iter().map(|v| (v * 100.0).round() / 100.0).collect::<Vec<_>>());
        assert_eq!(open, 6, "slot {w} mm closed");
        assert!(widths.len() >= 5 && (mean - w).abs() < 0.2, "slot {w} mm: {mean:.3} mm wide ({} of 6 measured)", widths.len());
    }
}

#[test]
fn reconstruct_free_space_does_not_cut_a_concave_corner() {
    // A floor (z = 0) with a wall rising from it at x = 0 (facing +x) and a step down at x = 8
    // (a convex edge, its side face scanned): the free-space test turns corners in front of a
    // wall that stands behind the sheet to outside. The wall of a concave corner stands in front
    // of the floor and must not count, or the floor beside it would get holes.
    let s = 0.65;
    let mut pts = Vec::new();
    for i in 0..=40 {
        for j in 0..=40 {
            let (x, y) = (0.2 + i as f32 * s * 0.3 + 0.1 * hash(i, j, 1), -10.0 + j as f32 * s * 0.75 + 0.1 * hash(i, j, 2));
            if x < 8.0 {
                pts.push(SolidPoint { position: Vec3::new(x, y, 0.0), normal: Vec3::Z, scan: 1 });
            }
        }
    }
    for k in 0..=12 {
        for j in 0..=40 {
            let y = -10.0 + j as f32 * s * 0.75;
            // The wall up from the floor (concave corner at its foot).
            pts.push(SolidPoint { position: Vec3::new(0.0, y, 0.1 + k as f32 * 0.4), normal: Vec3::X, scan: 1 });
            // The side face down from the step (convex edge at its top).
            pts.push(SolidPoint { position: Vec3::new(8.0, y, -0.1 - k as f32 * 0.4), normal: Vec3::X, scan: 1 });
        }
    }
    let cloud = cloud_of(&pts);
    let run = |free_space: bool| crate::implicit::reconstruct(&cloud, &crate::SurfaceConfig { free_space, ..Default::default() }).0;
    for (name, mesh) in [("off", run(false)), ("on", run(true))] {
        // The floor along the concave corner: present at every station 0.4-1.2 mm from the wall.
        let mut missing = 0;
        for y in [-6.0f32, -3.0, 0.0, 3.0, 6.0] {
            for x in [0.4f32, 0.8, 1.2] {
                if !crossings(&mesh, Vec3::new(x, y, 1.0), -Vec3::Z).iter().any(|t| (t - 1.0).abs() < 0.15) {
                    missing += 1;
                }
            }
        }
        eprintln!("free space {name}: floor missing at {missing} of 15 stations beside the concave corner");
        assert_eq!(missing, 0, "free space {name}: holes in the floor beside the wall");
    }
}

/// A fin of thickness `t`, 6 mm high, standing on a floor scanned on both sides of it (z = 0),
/// faces and top scanned, pitch 0.65 mm, lifted off the marching-cubes grid planes by 0.23 mm.
fn fin_on_floor(t: f32) -> scancraft_core::PointCloud {
    let s = 0.65f32;
    let (lift, ht) = (0.23f32, t / 2.0);
    let mut pts = Vec::new();
    let mut push = |p: Vec3, n: Vec3| pts.push(SolidPoint { position: p + Vec3::Z * lift, normal: n, scan: 1 });
    let n = (16.0 / s) as i32;
    for i in 0..=n {
        for j in 0..=n {
            let (x, y) = (-8.0 + (i as f32 + 0.6 * hash(i, j, 1)) * s, -8.0 + (j as f32 + 0.6 * hash(i, j, 2)) * s);
            if x.abs() > ht {
                push(Vec3::new(x, y, 0.01 * hash(i, j, 3)), Vec3::Z);
            }
        }
    }
    let rows = (6.0 / s) as i32;
    for k in 0..=rows {
        for j in 0..=n {
            let y = -8.0 + (j as f32 + 0.3 * hash(k, j, 4)) * s;
            let z = 0.05 + (k as f32 + 0.3 * hash(k, j, 5)) * (5.9 / rows as f32);
            push(Vec3::new(ht, y, z), Vec3::X);
            push(Vec3::new(-ht, y, z), -Vec3::X);
        }
    }
    let tn = ((t / s).ceil() as i32).max(1);
    for k in 0..=tn {
        for j in 0..=n {
            push(Vec3::new(-ht + t * k as f32 / tn as f32, -8.0 + j as f32 * s, 6.0), Vec3::Z);
        }
    }
    cloud_of(&pts)
}

#[test]
fn reconstruct_free_space_leaves_a_fin_on_a_floor_solid() {
    // Inside a thin fin standing on a floor, the floor beyond the fin's other face faces across
    // the fin's sheet and lies behind it: it must not count as free space in front of a corner
    // inside the fin (the review found a cavity at the foot of 0.6-1.5 mm fins: 22-31 of 35 probes
    // wrong with the test on, 4-11 with it off).
    for t in [0.6f32, 1.0, 1.5] {
        let cloud = fin_on_floor(t);
        let wrong = |free_space: bool| {
            let (mesh, _) = crate::implicit::reconstruct(&cloud, &crate::SurfaceConfig { free_space, ..Default::default() });
            let lift = 0.23;
            let mut bad = 0;
            for y in [-5.0f32, -3.0, -1.0, 0.0, 1.0, 3.0, 5.0] {
                // Nothing inside the fin along its middle plane.
                let inner = crossings(&mesh, Vec3::new(0.0, y, 10.0 + lift), -Vec3::Z).iter().map(|s| 10.0 - s).filter(|z| *z > 0.05 && *z < 5.5).count();
                bad += usize::from(inner > 0);
                // Across the foot: the two faces and nothing else.
                for z in [0.2f32, 0.4, 0.7, 1.0] {
                    let xs: Vec<f32> = crossings(&mesh, Vec3::new(-4.0, y, z + lift), Vec3::X).iter().map(|s| s - 4.0).filter(|x| x.abs() < 2.0).collect();
                    let ok = xs.len() == 2 && (xs[0] + t / 2.0).abs() < 0.2 && (xs[1] - t / 2.0).abs() < 0.2;
                    bad += usize::from(!ok);
                }
            }
            bad
        };
        let (off, on) = (wrong(false), wrong(true));
        eprintln!("fin {t} mm: {off} of 35 probes wrong with the free-space test off, {on} with it on");
        assert!(on <= off, "fin {t} mm: the free-space test makes it worse ({off} -> {on} of 35 wrong)");
    }
}

/// A plate with one hole whose bore wall the scanner never saw (a dark screw hole): the faces
/// with a clean round gap, the bore absent. This is the bracket-tab case of
/// `docs/reports/2026-12-01-solid-holes.md`: the solve closes the gap on its own, so a kept-open
/// site has to cut it back out.
fn plate_with_unseen_bore(half: f32, t: f32, r: f32, at: (f32, f32), s: f32) -> Vec<SolidPoint> {
    let mut pts = plate_with_holes(half, t, r, &[at], s);
    pts.retain(|p| p.normal.z.abs() > 0.5);
    pts
}

#[test]
fn a_kept_site_cuts_a_round_opening_through_the_wall() {
    // A 5 mm hole through a 3 mm wall on a 0.6 mm scan grid: the solve closes it without bore
    // points (measured in `scratch` runs over radii, pitches and thicknesses; a 2 mm wall of this
    // density leaves the same hole open on its own).
    let t = 3.0;
    let r = 2.5;
    let at = (0.0f32, 0.0f32);
    let c = Vec3::new(at.0, at.1, -t / 2.0);
    let pts = plate_with_unseen_bore(12.0, t, r, at, 0.6);

    // Without a kept site the solve closes the hole (the reported behaviour: the scan shows a
    // screw hole, the solid has none).
    let closed = build_solid(&pts, &[], &SolidConfig::default());
    assert_eq!(closed.report.keep_open_cut_nodes, 0);
    assert!(closed.report.topology.watertight, "{:?}", closed.report.topology);
    assert!(crossings(&closed.mesh, c, Vec3::Z).iter().any(|x| x.abs() < t / 2.0 + 0.5), "expected the solve to close the hole without a kept site");

    // The user marks the hole (centre on the top face, normal out of the material).
    let site = KeepOpenSite { centre: Vec3::new(at.0, at.1, 0.0), normal: Vec3::Z, radius_mm: r };
    let cfg = SolidConfig { keep_open: vec![site], ..Default::default() };
    let res = build_solid(&pts, &[], &cfg);
    let topo = &res.report.topology;
    eprintln!(
        "kept site: {} components, watertight {}, genus {}, cut nodes {}, skipped fill {}, widths {:?} {:?}",
        topo.components.len(),
        topo.watertight,
        topo.genus_total(),
        res.report.keep_open_cut_nodes,
        res.report.keep_open_skipped_fill,
        width_across(&res.mesh, c, Vec3::X),
        width_across(&res.mesh, c, Vec3::Y),
    );
    assert!(res.report.keep_open_cut_nodes > 0, "nothing was cut");
    assert_eq!(res.report.keep_open_cut_sites, 1, "one marked site was cut");
    assert_eq!(topo.components.len(), 1, "the cut split the solid");
    assert!(topo.watertight, "the cut left the solid open: {:?}", topo);
    assert!(topo.manifold, "{topo:?}");
    assert_eq!(topo.genus_total(), closed.report.topology.genus_total() + 1, "one through hole is one handle");
    assert_eq!(topo.components[0].kept_open, 1, "the cut is counted against the component it goes through");
    assert!(closed.report.topology.components.iter().all(|c| c.kept_open == 0));
    assert!(axis_open(&res.mesh, c, t / 2.0 + 0.5), "the axis is blocked");
    for d in [Vec3::X, Vec3::Y, Vec3::new(1.0, 1.0, 0.0).normalize()] {
        let w = width_across(&res.mesh, c, d).expect("bore wall across the opening");
        assert!((w - 2.0 * r).abs() < 0.5, "opening {w:.2} mm across (marked radius {r} mm)");
    }
    let (se, folds) = res.report.defects_after;
    assert_eq!((se, folds), (0, 0), "the cut made self-intersections {se} or folds {folds}");
}

#[test]
fn kept_sites_that_are_unusable_change_nothing() {
    // A site with no normal or no radius is ignored rather than cutting randomly.
    let t = 2.0;
    let pts = plate_with_unseen_bore(10.0, t, 2.0, (0.0, 0.0), 0.6);
    let base = build_solid(&pts, &[], &SolidConfig::default());
    let bad = [
        KeepOpenSite { centre: Vec3::ZERO, normal: Vec3::ZERO, radius_mm: 2.0 },
        KeepOpenSite { centre: Vec3::ZERO, normal: Vec3::Z, radius_mm: 0.0 },
        KeepOpenSite { centre: Vec3::new(f32::NAN, 0.0, 0.0), normal: Vec3::Z, radius_mm: 2.0 },
    ];
    let res = build_solid(&pts, &[], &SolidConfig { keep_open: bad.to_vec(), ..Default::default() });
    assert_eq!(res.report.keep_open_cut_nodes, 0);
    assert_eq!(res.report.keep_open_cut_sites, 0);
    assert_eq!(res.mesh.vertices.len(), base.mesh.vertices.len());
    assert_eq!(res.mesh.triangles.len(), base.mesh.triangles.len());
}


#[test]
fn only_the_kept_sites_that_cut_are_counted_as_cut() {
    // A mark that lies off the solid (an orientation after it was set) cuts nothing: the report
    // must not count it, so the app can say "1 of 2 places kept open" rather than claiming both.
    let t = 2.0;
    let pts = plate_with_unseen_bore(12.0, t, 2.5, (0.0, 0.0), 0.6);
    let on = KeepOpenSite { centre: Vec3::new(0.0, 0.0, 0.0), normal: Vec3::Z, radius_mm: 2.5 };
    let off = KeepOpenSite { centre: Vec3::new(80.0, -60.0, 40.0), normal: Vec3::Z, radius_mm: 2.5 };
    let res = build_solid(&pts, &[], &SolidConfig { keep_open: vec![on, off], ..Default::default() });
    assert!(res.report.keep_open_cut_nodes > 0, "the site on the part was cut");
    assert_eq!(res.report.keep_open_cut_sites, 1, "the mark off the solid is not counted");
    assert_eq!(res.report.topology.components.iter().map(|c| c.kept_open).sum::<usize>(), 1, "only the cut site is counted against a component");
}

#[test]
fn free_radius_reads_a_holes_radius_from_its_points() {
    // A ring of sheet points around a 2.5 mm hole, on both faces: clicked in the middle (where
    // the mesh closed it), the free radius is the hole's.
    let (r, t) = (2.5f32, 3.0f32);
    let pts = plate_with_unseen_bore(12.0, t, r, (0.0, 0.0), 0.4);
    // Clicking anywhere near the middle of the hole, the nearest sheet point is the rim.
    for c in [Vec3::ZERO, Vec3::new(0.6, -0.4, 0.0)] {
        let got = free_radius_mm(&pts.iter().map(|p| (p.position, p.normal)).collect::<Vec<_>>(), c, Vec3::Z, 0.8, 12.0).expect("a rim");
        assert!((got - r).abs() < 0.7, "free radius {got:.2} at {c:?} (hole {r})");
    }
    // Over the solid plate it reads a point spacing, and a click far from any sheet gives None.
    let solid = free_radius_mm(&pts.iter().map(|p| (p.position, p.normal)).collect::<Vec<_>>(), Vec3::new(-8.0, -8.0, 0.0), Vec3::Z, 0.8, 12.0).expect("plate");
    assert!(solid < 0.8, "free radius over solid plate {solid:.2}");
    assert_eq!(free_radius_mm(&pts.iter().map(|p| (p.position, p.normal)).collect::<Vec<_>>(), Vec3::new(0.0, 0.0, 40.0), Vec3::Z, 0.8, 12.0), None);
}

#[test]
fn free_radius_skips_the_point_the_click_landed_on() {
    let pts = [(Vec3::ZERO, Vec3::Z), (Vec3::new(1.0, 0.0, 0.0), Vec3::Z)];
    assert_eq!(free_radius_mm(&pts, Vec3::ZERO, Vec3::Z, 0.8, 12.0), Some(1.0), "the click point itself is not a gap");
    assert_eq!(free_radius_mm(&pts[..1], Vec3::ZERO, Vec3::Z, 0.8, 12.0), None, "nothing but the click point: nothing to measure");
}

#[test]
fn keep_open_site_from_a_click_gets_the_sheet_normal_and_the_gap_radius() {
    // The Make Solid card's click: a centre on the (closed) hole's middle, the points round it
    // give the sheet normal and the free radius of the gap.
    let (r, t) = (2.5f32, 3.0f32);
    let pts = plate_with_unseen_bore(12.0, t, r, (0.0, 0.0), 0.4);
    let cloud: Vec<(Vec3, Vec3)> = pts.iter().map(|p| (p.position, p.normal)).collect();
    let site = keep_open_site(&cloud, Vec3::ZERO, 0.0).expect("points near the hole");
    assert!(site.normal.dot(Vec3::Z).abs() > 0.99, "sheet normal {:?}", site.normal);
    assert!((site.radius_mm - r).abs() < 0.7, "radius {:.2} (hole {r})", site.radius_mm);
    // A given radius is taken as it is; nothing near the click gives no site.
    assert_eq!(keep_open_site(&cloud, Vec3::ZERO, 4.0).unwrap().radius_mm, 4.0);
    assert!(keep_open_site(&cloud, Vec3::new(0.0, 0.0, 60.0), 0.0).is_none());
}

#[test]
fn the_handle_surgery_leaves_a_kept_open_bore_alone() {
    // A bore the scanner never saw (the solve invents its wall) marked to stay open, with the
    // handle surgery on. That bore is an unmeasured tunnel to the surgery's detector, so its
    // measured-share guard alone would let the surgery close a place the user marked: the status
    // could claim both "kept open" and "tunnels closed". A cut that reaches a kept site is
    // skipped.
    // A thin plate with a small bore: the default cut balls can both see this handle and close
    // it (on a thicker plate or a wider bore the seed sits too far from the tunnel for the
    // largest default ball, and a bigger plate hides the handle from the wide patch altogether).
    let (t, r) = (2.0f32, 1.5f32);
    let pts = plate_with_unseen_bore(12.0, t, r, (0.0, 0.0), 0.6);
    let c = Vec3::new(0.0, 0.0, -t / 2.0);
    let site = KeepOpenSite { centre: Vec3::new(0.0, 0.0, 0.0), normal: Vec3::Z, radius_mm: r };
    // A guard that would happily cut an unmeasured bore (the kept wall is the solve's own). The
    // seed stride is smaller than the app default so seeds land near the small bore; it only
    // decides whether the tunnel is seen, not whether it is skipped.
    let surgery = SurgeryConfig { max_measured_share: 1.0, target_genus: 0, stride: 10, ..Default::default() };
    let res = build_solid(&pts, &[], &SolidConfig { keep_open: vec![site], surgery: Some(surgery.clone()), ..Default::default() });
    let topo = &res.report.topology;
    eprintln!(
        "kept bore with surgery: genus {}, open {}, kept {}, skipped near a kept site {}, cut nodes {}",
        topo.genus_total(),
        axis_open(&res.mesh, c, t / 2.0 + 0.5),
        res.report.surgery.kept,
        res.report.surgery.skipped_keep_open,
        res.report.keep_open_cut_nodes
    );
    assert!(res.report.keep_open_cut_nodes > 0, "the kept mark was cut");
    assert_eq!(topo.genus_total(), 1, "the kept bore is one opening: {topo:?}");
    assert!(axis_open(&res.mesh, c, t / 2.0 + 0.5), "the surgery closed the kept bore");
    assert_eq!(res.report.surgery.kept, 0, "the surgery cut somewhere near the kept bore: {:?}", res.report.surgery);
    assert!(res.report.surgery.skipped_keep_open > 0, "no candidate reached the kept site: {:?}", res.report.surgery);

    // The same mesh without the kept site: the detector finds the same candidates, puts them to
    // the cut (no candidate is skipped) and one is kept, closing the bore. That is what shows the
    // skip is why the mark is left alone, not the detector failing to see the tunnel.
    let mut pos: Vec<Vec3> = res.mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).collect();
    let mut tris: Vec<[u32; 3]> = res.mesh.triangles.iter().map(|tr| tr.indices).collect();
    let measured: Vec<Vec3> = pts.iter().filter(|p| p.normal.z.abs() > 0.5).map(|p| p.position).collect();
    let before = topo::analyze(&pos, &tris).genus_total();
    let rep = surgery::reduce_genus(&mut pos, &mut tris, &measured, &[], 0.0, 0.0, &surgery);
    let after = topo::analyze(&pos, &tris).genus_total();
    eprintln!(
        "same bore without the mark: {rep:?}, skipped {}, genus {before} -> {after}",
        rep.skipped_keep_open
    );
    assert!(rep.attempts > 0, "the detector found no candidate without the mark: {rep:?}");
    assert!(rep.kept > 0, "the same cut is only kept when no kept site is in the way: {rep:?}");
    assert!(after < before, "the cut did not close the bore: genus {before} -> {after}, {rep:?}");
    assert_eq!(rep.skipped_keep_open, 0, "a candidate was skipped without a kept site: {rep:?}");
}

#[test]
fn a_kept_site_is_reached_within_the_margin_it_is_given() {
    // The surgery skips a cut whose ball reaches a kept site's cylinder (radius 1 here) plus the
    // margin it is given: one coarse cell (1.5 mm) at big cells, the 0.5 mm floor otherwise. The
    // cut is 3.5 mm, so its centre reaches 5.0 mm with the floor and 6.0 mm with a cell.
    let site = KeepOpenSite { centre: Vec3::ZERO, normal: Vec3::Z, radius_mm: 1.0 };
    let c = |d: f32| Vec3::new(d, 0.0, 0.0);
    assert!(site.cut_reaches(c(5.0), 3.5, 2.0, holes::KEEP_OPEN_MARGIN_MM));
    assert!(!site.cut_reaches(c(5.1), 3.5, 2.0, holes::KEEP_OPEN_MARGIN_MM));
    assert!(site.cut_reaches(c(5.1), 3.5, 2.0, 1.5));
    assert!(!site.cut_reaches(c(6.1), 3.5, 2.0, 1.5));
    // Along the axis too: the bore's ends can lie a cell past the nominal half-length.
    let axial = |d: f32| Vec3::new(0.0, 0.0, 2.0 + d);
    assert!(!site.cut_reaches(axial(4.1), 3.5, 2.0, holes::KEEP_OPEN_MARGIN_MM));
    assert!(site.cut_reaches(axial(4.1), 3.5, 2.0, 1.5));
}
