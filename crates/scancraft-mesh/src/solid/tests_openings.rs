//! Make Solid on through holes and slots: openings the scan saw keep their width.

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
pub(super) fn plate_with_holes(half: f32, t: f32, r: f32, holes: &[(f32, f32)], s: f32) -> Vec<SolidPoint> {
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
pub(super) fn crossings(mesh: &Mesh, o: Vec3, d: Vec3) -> Vec<f32> {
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
pub(super) fn width_across(mesh: &Mesh, c: Vec3, d: Vec3) -> Option<f32> {
    let x = crossings(mesh, c, d);
    let pos = x.iter().copied().filter(|s| *s > 0.0).fold(f32::MAX, f32::min);
    let neg = x.iter().copied().filter(|s| *s < 0.0).fold(f32::MIN, f32::max);
    (pos < f32::MAX && neg > f32::MIN).then_some(pos - neg)
}

/// Whether the axis line through `c` (along z, over `half_len` either side) meets the mesh.
pub(super) fn axis_open(mesh: &Mesh, c: Vec3, half_len: f32) -> bool {
    crossings(mesh, c, Vec3::Z).iter().all(|s| s.abs() > half_len)
}

fn mid_diameters(mesh: &Mesh, holes: &[(f32, f32)], t: f32) -> Vec<f32> {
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
    }
}

/// A plate 2 `half` wide, `t` thick, with straight through slots (round ends) of width `w`, 14 mm
/// long, along y at x = `xs`, sampled like [`plate_with_holes`].
fn plate_with_slots(half: f32, t: f32, w: f32, xs: &[f32], s: f32) -> Vec<SolidPoint> {
    let r = w / 2.0;
    let len = 14.0f32;
    let dist = |x: f32, y: f32, cx: f32| (x - cx).hypot((y.abs() - (len / 2.0 - r)).max(0.0));
    let mut v: Vec<SolidPoint> = plate_with_holes(half, t, 0.0, &[], s);
    v.retain(|p| p.normal.z.abs() < 0.5 || xs.iter().all(|&cx| dist(p.position.x, p.position.y, cx) >= r));
    let wall_s = s * std::f32::consts::SQRT_2;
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
