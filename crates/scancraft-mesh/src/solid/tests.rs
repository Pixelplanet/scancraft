use super::markers::{self, Quadric};
use super::*;
use glam::Vec3;
use std::f32::consts::PI;

const R_OUT: f32 = 30.0;
const WALL: f32 = 3.0;
/// Polar angle of the open rim (cap around +Y).
const THETA_MAX: f32 = 70.0 * PI / 180.0;

/// Fibonacci samples of a sphere of radius `r`, restricted to the cap, normals ±radial.
fn cap(r: f32, spacing: f32, outward: bool, scan: u8) -> Vec<SolidPoint> {
    let n = (4.0 * PI * r * r / (spacing * spacing)) as usize;
    let golden = PI * (3.0 - 5f32.sqrt());
    let mut v = Vec::new();
    for i in 0..n {
        let y = 1.0 - 2.0 * (i as f32 + 0.5) / n as f32;
        if y < THETA_MAX.cos() {
            continue;
        }
        let rad = (1.0 - y * y).sqrt();
        let th = golden * i as f32;
        let d = Vec3::new(rad * th.cos(), y, rad * th.sin());
        v.push(SolidPoint { position: d * r, normal: if outward { d } else { -d }, scan });
    }
    v
}

fn dir(theta_deg: f32, phi_deg: f32) -> Vec3 {
    let (t, p) = (theta_deg.to_radians(), phi_deg.to_radians());
    Vec3::new(t.sin() * p.cos(), t.cos(), t.sin() * p.sin())
}

struct Shell {
    points: Vec<SolidPoint>,
    hole_dir: Vec3,
    disc_dir: Vec3,
}

/// Outer cap (scan 1) with a 5 mm radius hole and a raised disc (r 4.5 mm, +0.4 mm),
/// inner cap 3 mm inside (scan 2).
fn shell(spacing: f32) -> Shell {
    let hole_dir = dir(35.0, 20.0);
    let disc_dir = dir(30.0, 200.0);
    let mut points = Vec::new();
    for mut p in cap(R_OUT, spacing, true, 1) {
        let d = p.position / R_OUT;
        if (d.angle_between(hole_dir) * R_OUT) < 5.0 {
            continue;
        }
        if (d.angle_between(disc_dir) * R_OUT) < 4.5 {
            p.position = d * (R_OUT + 0.4);
        }
        points.push(p);
    }
    points.extend(cap(R_OUT - WALL, spacing, false, 2));
    Shell { points, hole_dir, disc_dir }
}

fn test_params() -> SolidConfig {
    SolidConfig { cell_mm: 0.5, ..Default::default() }
}

fn radial_errors(mesh: &scancraft_core::Mesh, pred: impl Fn(Vec3) -> bool, r: f32) -> Vec<f32> {
    let mut e: Vec<f32> = mesh
        .vertices
        .iter()
        .map(|v| Vec3::from_array(v.position))
        .filter(|p| pred(*p))
        .map(|p| (p.length() - r).abs())
        .collect();
    e.sort_by(|a, b| a.total_cmp(b));
    e
}

fn pct(e: &[f32], q: f32) -> f32 {
    e[((e.len() - 1) as f32 * q) as usize]
}

/// Away from the rim, angle from +Y in degrees.
fn polar_deg(p: Vec3) -> f32 {
    (p.y / p.length()).clamp(-1.0, 1.0).acos().to_degrees()
}

#[test]
fn quadric_fit_recovers_a_paraboloid() {
    let mut s = Vec::new();
    for i in -10..=10 {
        for j in -10..=10 {
            let (u, v) = (i as f64 * 0.7, j as f64 * 0.7);
            let z = 0.3 + 0.01 * u - 0.02 * v + 0.004 * u * u + 0.001 * u * v - 0.003 * v * v;
            s.push((u, v, z + if (i + j) % 7 == 0 { 0.5 } else { 0.0 }));
        }
    }
    let (q, rms, _) = Quadric::fit_robust(&s).unwrap();
    assert!(rms < 1e-6, "rms {rms}");
    assert!((q.eval(1.0, 2.0) - (0.3 + 0.01 - 0.04 + 0.004 + 0.002 - 0.012)).abs() < 1e-6);
}

#[test]
fn topology_of_a_closed_tetrahedron_and_an_open_triangle() {
    let pos = vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    let tris = vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]];
    let t = topo::analyze(&pos, &tris);
    assert!(t.watertight && t.manifold);
    assert_eq!(t.components.len(), 1);
    assert_eq!(t.components[0].genus, 0);
    assert!(t.total_volume_mm3 > 0.0);
    let t = topo::analyze(&pos, &[[0, 1, 2]]);
    assert!(!t.watertight);
    assert_eq!(t.boundary_edges, 3);
    assert_eq!(t.boundary_loops, 1);
}

#[test]
fn detector_finds_the_raised_disc_and_the_hole() {
    let sh = shell(0.4);
    let pts: Vec<WorkPoint> = sh
        .points
        .iter()
        .map(|p| WorkPoint { p: p.position, n: p.normal, scan: p.scan, kind: PointKind::Measured, area: 0.0 })
        .collect();
    let found = markers::detect(&pts, &DetectConfig::default());
    let disc = found.iter().find(|m| m.source == MarkerSource::DetectedDisc).expect("disc detected");
    assert!(disc.center.distance(sh.disc_dir * R_OUT) < 1.0, "disc at {:?}", disc.center);
    assert!((disc.radius_mm - 4.5).abs() < 1.0, "disc radius {}", disc.radius_mm);
    let hole = found.iter().find(|m| m.source == MarkerSource::DetectedHole).expect("hole detected");
    assert!(hole.center.distance(sh.hole_dir * R_OUT) < 1.0, "hole at {:?}", hole.center);
    assert!((hole.radius_mm - 5.0).abs() < 1.0, "hole radius {}", hole.radius_mm);
    // Nothing else on a clean cap.
    assert_eq!(found.len(), 2, "{found:?}");
}

#[test]
fn solid_of_a_thick_cap_is_closed_and_accurate() {
    let sh = shell(0.45);
    let res = build_solid(&sh.points, &[], &test_params());
    let rep = &res.report;
    let t = &rep.topology;
    assert!(t.watertight, "{t:?}");
    assert!(t.manifold, "{t:?}");
    assert_eq!(t.components.len(), 1, "{:?}", t.components);
    assert_eq!(t.components[0].genus, 0);
    assert!((rep.wall_median_mm - WALL).abs() < 0.1, "wall {}", rep.wall_median_mm);

    // Outer and inner faces away from the rim and the two sites.
    let away = |p: Vec3| {
        let d = p.normalize();
        polar_deg(p) < 60.0 && d.angle_between(sh.hole_dir) * R_OUT > 9.0 && d.angle_between(sh.disc_dir) * R_OUT > 9.0
    };
    let outer = radial_errors(&res.mesh, |p| p.length() > R_OUT - WALL / 2.0 && away(p), R_OUT);
    let inner = radial_errors(&res.mesh, |p| p.length() < R_OUT - WALL / 2.0 && away(p), R_OUT - WALL);
    assert!(pct(&outer, 0.5) < 0.05 && pct(&outer, 0.99) < 0.12, "outer p50 {} p99 {}", pct(&outer, 0.5), pct(&outer, 0.99));
    assert!(pct(&inner, 0.5) < 0.05 && pct(&inner, 0.99) < 0.12, "inner p50 {} p99 {}", pct(&inner, 0.5), pct(&inner, 0.99));

    // The disc is gone and the hole is spanned, both close to the true sphere.
    let site = |c: Vec3, r: f32| move |p: Vec3| p.length() > R_OUT - WALL / 2.0 && p.normalize().angle_between(c) * R_OUT < r;
    let disc = radial_errors(&res.mesh, site(sh.disc_dir, 5.5), R_OUT);
    let hole = radial_errors(&res.mesh, site(sh.hole_dir, 5.0), R_OUT);
    assert!(!disc.is_empty() && !hole.is_empty());
    eprintln!(
        "cap: outer p50 {:.4} p99 {:.4} | inner p50 {:.4} p99 {:.4} | disc max {:.4} | hole max {:.4} | cg {} (+{} coarse) | {:?}",
        pct(&outer, 0.5),
        pct(&outer, 0.99),
        pct(&inner, 0.5),
        pct(&inner, 0.99),
        disc.last().unwrap(),
        hole.last().unwrap(),
        rep.cg_iterations,
        rep.cg_coarse_iterations,
        rep.stages
    );
    assert!(*disc.last().unwrap() < 0.08, "disc site max {}", disc.last().unwrap());
    assert!(*hole.last().unwrap() < 0.12, "hole site max {}", hole.last().unwrap());
    assert!(rep.markers_detected.len() == 2, "{:?}", rep.markers_detected);
}

#[test]
fn listed_marker_and_one_sided_gap_are_handled() {
    // Outer face missing over a large patch (only completion can close it) and a listed marker.
    let mut sh = shell(0.45);
    let gap_dir = dir(45.0, 110.0);
    sh.points.retain(|p| p.scan != 1 || (p.position / R_OUT).angle_between(gap_dir) * R_OUT > 12.0);
    let m = Marker {
        id: "M1".into(),
        center: sh.disc_dir * R_OUT,
        normal: -sh.disc_dir, // wrong way round on purpose: re-oriented from the data
        scan: Some(1),
        source: MarkerSource::List,
        radius_mm: 0.0,
        score: 0.0,
    };
    let prm = SolidConfig { detect: None, ..test_params() };
    let res = build_solid(&sh.points, &[m], &prm);
    let t = &res.report.topology;
    assert!(t.watertight && t.manifold, "{t:?}");
    assert_eq!(t.components.len(), 1);
    assert!(res.report.completion_points > 1000, "completion {}", res.report.completion_points);
    let o = &res.report.marker_outcomes[0];
    assert!(o.cut_points > 100 && o.fill_points > 100, "{o:?}");

    let gap = radial_errors(
        &res.mesh,
        |p| p.length() > R_OUT - WALL / 2.0 && p.normalize().angle_between(gap_dir) * R_OUT < 10.0,
        R_OUT,
    );
    assert!(!gap.is_empty());
    eprintln!("gap: p50 {:.4} max {:.4} ({} completion points)", pct(&gap, 0.5), gap.last().unwrap(), res.report.completion_points);
    assert!(pct(&gap, 0.5) < 0.08 && *gap.last().unwrap() < 0.25, "gap p50 {} max {}", pct(&gap, 0.5), gap.last().unwrap());
    let disc = radial_errors(
        &res.mesh,
        |p| p.length() > R_OUT - WALL / 2.0 && p.normalize().angle_between(sh.disc_dir) * R_OUT < 5.5,
        R_OUT,
    );
    assert!(*disc.last().unwrap() < 0.08, "disc site max {}", disc.last().unwrap());
}

#[test]
fn hole_through_both_faces_is_filled() {
    // An 8 mm radius gap through both faces: without the hole filler it stays a tunnel.
    let mut sh = shell(0.45);
    let gap_dir = dir(40.0, 300.0);
    sh.points.retain(|p| (p.position.normalize()).angle_between(gap_dir) * R_OUT > 8.0);
    let prm = SolidConfig { detect: None, ..test_params() };
    let open = build_solid(&sh.points, &[], &SolidConfig { hole_fill: None, ..prm.clone() });
    assert_eq!(open.report.topology.genus_total(), 1, "without filling the gap is a tunnel");
    let res = build_solid(&sh.points, &[], &prm);
    let t = &res.report.topology;
    assert!(t.watertight && t.manifold, "{t:?}");
    assert_eq!(t.components.len(), 1);
    assert_eq!(t.genus_total(), 0, "hole filled: {:?}", t.components);
    let site = |r: f32| {
        radial_errors(&res.mesh, |p| p.length() > R_OUT - WALL / 2.0 && p.normalize().angle_between(gap_dir) * R_OUT < 6.0, r)
    };
    let e = site(R_OUT);
    eprintln!("two-sided hole: outer max {:.4} ({} holes, {} fill points)", e.last().unwrap(), res.report.holes_filled, res.report.hole_fill_points);
    assert!(*e.last().unwrap() < 0.15, "outer max {}", e.last().unwrap());
}

#[test]
fn thick_cap_vertex_origins_are_tagged() {
    let sh = shell(0.45);
    let res = build_solid(&sh.points, &[], &test_params());
    let c = res.report.origin_counts;
    assert_eq!(c.iter().sum::<usize>(), res.mesh.vertices.len());
    assert_eq!(res.vertex_origin.len(), res.mesh.vertices.len());
    let f = res.report.origin_fractions();
    // Both faces are measured almost everywhere; the lip at the rim is completed surface and
    // the detected disc is marker fill.
    assert!(f[0] > 0.8, "{f:?}");
    assert!(c[1] > 0 && c[3] > 0, "{c:?}");
    for (v, o) in res.mesh.vertices.iter().zip(&res.vertex_origin) {
        assert_eq!(v.color, o.color());
    }
    assert_eq!(res.report.defects_after, (0, 0), "{:?}", res.report.defects_before);
}

#[test]
fn covered_layers_keep_the_trusted_scan() {
    // Scan 1 covers x < 10 of a plane; scan 3 covers the whole plane 0.25 mm above.
    let mut pts = Vec::new();
    for i in 0..80 {
        for j in 0..40 {
            let (x, y) = (i as f32 * 0.25, j as f32 * 0.25);
            if x < 10.0 {
                pts.push(WorkPoint { p: Vec3::new(x, y, 0.0), n: Vec3::Z, scan: 1, kind: PointKind::Measured, area: 0.0 });
            }
            pts.push(WorkPoint { p: Vec3::new(x + 0.1, y + 0.1, 0.25), n: Vec3::Z, scan: 3, kind: PointKind::Measured, area: 0.0 });
        }
    }
    let dropped = prep::drop_covered_layers(&mut pts, &[1], 1.0, 0.5);
    assert!(dropped > 1000, "dropped {dropped}");
    // Scan 3 survives only where scan 1 is absent (allowing a 1 mm transition).
    assert!(pts.iter().filter(|p| p.scan == 3).all(|p| p.p.x > 9.0));
    assert!(pts.iter().filter(|p| p.scan == 3 && p.p.x > 11.0).count() > 1300);
    assert_eq!(pts.iter().filter(|p| p.scan == 1).count(), 40 * 40);
    // No priority: nothing is dropped.
    let n = pts.len();
    assert_eq!(prep::drop_covered_layers(&mut pts, &[], 1.0, 0.5), 0);
    assert_eq!(pts.len(), n);
}

#[test]
fn remove_markers_restores_the_sphere_and_leaves_the_inner_face() {
    let sh = shell(0.4);
    // The same sticker listed once per scan, 1.5 mm apart: merged into one site.
    let m = |id: &str, off: Vec3| Marker {
        id: id.into(),
        center: sh.disc_dir * R_OUT + off,
        normal: sh.disc_dir,
        scan: Some(1),
        source: MarkerSource::List,
        radius_mm: 0.0,
        score: 0.0,
    };
    let (eu, _) = markers::tangent_frame(sh.disc_dir);
    let out = remove_markers(&sh.points, &[m("M1", Vec3::ZERO), m("M1", eu * 1.5)], &MarkerConfig::default(), None);
    assert_eq!(out.sites.len(), 1, "{:?}", out.sites);
    assert!(out.sites[0].radius_mm > 0.7);
    let o = &out.outcomes[0];
    assert!(o.cut_points > 100 && o.fill_points > 300, "{o:?}");
    let inner_in = sh.points.iter().filter(|p| p.scan == 2).count();
    let inner_out = out.samples.iter().filter(|p| p.scan == 2 && p.kind == PointKind::Measured).count();
    assert_eq!(inner_in, inner_out, "the inner face must not be cut");
    // No raised disc point is left, the patch lies on the sphere.
    assert!(out.samples.iter().filter(|p| p.kind == PointKind::Measured && p.scan == 1).all(|p| (p.position.length() - R_OUT).abs() < 0.2));
    let worst = out.samples.iter().filter(|p| p.kind == PointKind::MarkerFill).map(|p| (p.position.length() - R_OUT).abs()).fold(0f32, f32::max);
    assert!(worst < 0.04, "infill deviates {worst} mm");
}

#[test]
fn unfillable_marker_site_is_kept() {
    // A listed marker over the open rim: the annulus is not covered all round. With partly
    // covered sites patched (the default, see `partly_covered_marker_site_is_patched_up_to_the_rim`)
    // this needs fewer than `partial_min_sectors` covered; here that is switched off.
    let sh = shell(0.45);
    let d = dir(69.0, 45.0);
    let m = Marker { id: "R".into(), center: d * R_OUT, normal: d, scan: None, source: MarkerSource::List, radius_mm: 0.0, score: 0.0 };
    let out = remove_markers(&sh.points, &[m], &MarkerConfig { partial_min_sectors: 8, ..MarkerConfig::default() }, None);
    assert!(out.outcomes[0].fill.starts_with("kept"), "{:?}", out.outcomes[0]);
    assert_eq!(out.samples.len(), sh.points.len());
}

#[test]
fn fill_holes_patches_the_enclosed_hole_but_not_the_rim() {
    let sh = shell(0.45);
    let samples: Vec<Sample> =
        sh.points.iter().map(|p| Sample { position: p.position, normal: p.normal, scan: p.scan, kind: PointKind::Measured }).collect();
    let res = fill_holes(&samples, &HoleConfig::default());
    assert!(res.holes >= 1 && !res.fill.is_empty());
    let hole = sh.hole_dir * R_OUT;
    for p in &res.fill {
        assert!(p.position.distance(hole) < 5.6, "fill point {:?} away from the hole", p.position);
        assert!((p.position.length() - R_OUT).abs() < 0.05, "fill off the sphere by {}", p.position.length() - R_OUT);
        assert_eq!(p.kind, PointKind::HoleFill);
    }
}

#[test]
fn sliver_edges_collapse_and_crossings_are_found() {
    // Octahedron with one vertex moved next to another: one collapse, still closed, genus 0.
    let mut pos = vec![Vec3::X, Vec3::NEG_X, Vec3::Y, Vec3::NEG_Y, Vec3::Z, Vec3::NEG_Z];
    pos[0] = Vec3::new(0.01, 1.0, 0.002);
    let tris = vec![[0, 2, 4], [2, 1, 4], [1, 3, 4], [3, 0, 4], [2, 0, 5], [1, 2, 5], [3, 1, 5], [0, 3, 5]];
    let (p2, t2, n) = cleanup::collapse_short_edges(pos, tris, 0.05);
    assert_eq!(n, 1);
    let t = topo::analyze(&p2, &t2);
    assert!(t.watertight && t.manifold, "{t:?}");
    assert_eq!(t.genus_total(), 0);
    // Two triangles crossing each other.
    let pos = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 2.0, 0.0), Vec3::new(0.5, 0.5, -1.0), Vec3::new(0.5, 0.5, 1.0), Vec3::new(1.5, 1.5, 0.0)];
    assert_eq!(cleanup::self_intersections(&pos, &[[0, 1, 2], [3, 4, 5]]).len(), 1);
    assert!(cleanup::self_intersections(&pos[..3], &[[0, 1, 2]]).is_empty());
}

#[test]
fn mesh_fairing_flattens_a_bump() {
    // A flat grid mesh with a smooth 0.3 mm bump at the centre is faired back onto the plane.
    let n = 61;
    let mut verts = Vec::new();
    for j in 0..n {
        for i in 0..n {
            let (x, y) = ((i as f32 - 30.0) * 0.4, (j as f32 - 30.0) * 0.4);
            let r = (x * x + y * y).sqrt();
            let z = if r < 4.0 { 0.15 * (1.0 + (PI * r / 4.0).cos()) } else { 0.0 };
            verts.push(scancraft_core::Point3D { position: [x, y, z], normal: [0.0, 0.0, 1.0], color: ColorRgba::WHITE, confidence: 1.0 });
        }
    }
    let mut tris = Vec::new();
    for j in 0..n - 1 {
        for i in 0..n - 1 {
            let a = (j * n + i) as u32;
            tris.push(Triangle::new(a, a + 1, a + n as u32 + 1));
            tris.push(Triangle::new(a, a + n as u32 + 1, a + n as u32));
        }
    }
    let mut mesh = Mesh::from_geometry(verts, tris);
    let site = Marker { id: "B".into(), center: Vec3::ZERO, normal: Vec3::Z, scan: None, source: MarkerSource::List, radius_mm: 0.0, score: 0.0 };
    let out = fair_marker_sites(&mut mesh, &[site], &MarkerConfig::default());
    assert_eq!(out[0].status, "faired", "{:?}", out[0]);
    let worst = mesh.vertices.iter().map(|v| v.position[2].abs()).fold(0f32, f32::max);
    assert!(worst < 0.01, "bump left: {worst} mm");
}

/// Outer cap (scan 1) with raised discs (r 4.5 mm, +0.4 mm) at `discs`, inner cap 3 mm inside
/// (scan 2).
fn cap_with_discs(spacing: f32, discs: &[Vec3]) -> Vec<SolidPoint> {
    let mut points = Vec::new();
    for mut p in cap(R_OUT, spacing, true, 1) {
        let d = p.position / R_OUT;
        if discs.iter().any(|c| d.angle_between(*c) * R_OUT < 4.5) {
            p.position = d * (R_OUT + 0.4);
        }
        points.push(p);
    }
    points.extend(cap(R_OUT - WALL, spacing, false, 2));
    points
}

fn listed(id: &str, c: Vec3, n: Vec3) -> Marker {
    Marker { id: id.into(), center: c, normal: n, scan: Some(1), source: MarkerSource::List, radius_mm: 0.0, score: 0.0 }
}

#[test]
fn tilted_marker_normal_is_reoriented_from_the_data() {
    let d = dir(30.0, 200.0);
    let pts = cap_with_discs(0.4, &[d]);
    // Listed normal 30° off the sheet normal (and flipped): direction and sign come from the data.
    let (eu, _) = markers::tangent_frame(d);
    let tilted = -(d * 30f32.to_radians().cos() + eu * 30f32.to_radians().sin());
    let out = remove_markers(&pts, &[listed("T", d * R_OUT, tilted)], &MarkerConfig::default(), None);
    let n = out.sites[0].normal;
    let err = n.angle_between(d).to_degrees();
    assert!(err < 2.0, "normal still {err:.2} deg off the sheet");
    let worst = out.samples.iter().filter(|p| p.kind == PointKind::MarkerFill).map(|p| (p.position.length() - R_OUT).abs()).fold(0f32, f32::max);
    assert!(worst < 0.04, "infill deviates {worst} mm");
    assert!(out.samples.iter().filter(|p| p.kind == PointKind::Measured && p.scan == 1).all(|p| (p.position.length() - R_OUT).abs() < 0.2));
}

#[test]
fn overlapping_marker_sites_give_one_smooth_patch() {
    // Two stickers 10 mm apart on one sheet: the cuts (r 6.5) overlap, and each annulus reaches
    // over the other sticker.
    let (a, b) = (dir(28.0, 90.0), dir(28.0 + (10.0 / R_OUT).to_degrees(), 90.0));
    let pts = cap_with_discs(0.4, &[a, b]);
    let sites = [listed("A", a * R_OUT, a), listed("B", b * R_OUT, b)];
    let cfg = MarkerConfig::default();
    let out = remove_markers(&pts, &sites, &cfg, None);
    assert_eq!(out.sites.len(), 2, "{:?}", out.sites);
    for o in &out.outcomes {
        assert_eq!(o.fill, "quadric", "{o:?}");
        assert!(o.annulus_rms_mm < 0.01, "annulus of {} takes in the other sticker: {o:?}", o.id);
    }
    let fill: Vec<Vec3> = out.samples.iter().filter(|p| p.kind == PointKind::MarkerFill).map(|p| p.position).collect();
    let worst = fill.iter().map(|p| (p.length() - R_OUT).abs()).fold(0f32, f32::max);
    assert!(worst < 0.04, "infill deviates {worst} mm");
    // One layer in the overlap of the two cuts: about one lattice point per spacing squared.
    let rc = 6.5f32;
    let (r, d) = (rc - 0.3, 10.0f32);
    let in_lens = |p: &Vec3| p.normalize().angle_between(a) * R_OUT < r && p.normalize().angle_between(b) * R_OUT < r;
    let n_lens = fill.iter().filter(|p| in_lens(p)).count() as f32;
    let area = 2.0 * r * r * (d / (2.0 * r)).acos() - 0.5 * d * (4.0 * r * r - d * d).sqrt();
    let density = n_lens / (area / (cfg.fill_spacing_mm * cfg.fill_spacing_mm));
    assert!((0.8..1.25).contains(&density), "lens carries {density:.2} layers ({n_lens} points)");
    // No two fill points closer than a third of the spacing (a second layer would be).
    let grid = grid::PointGrid::new(&fill, 0.3);
    let close = (0..fill.len())
        .filter(|&i| {
            let mut c = 0;
            grid.for_each_within(&fill, fill[i], 0.1, |_, _| c += 1);
            c > 1
        })
        .count();
    assert!(close < fill.len() / 50, "{close} of {} fill points have a twin", fill.len());
}

#[test]
fn overlapping_fair_sites_share_the_vertices() {
    // Flat grid with two 0.3 mm bumps 9 mm apart: both sites move the vertices of the overlap,
    // the result must be flat everywhere (no site undoes the other).
    let n = 91;
    let bump = |x: f32, y: f32| {
        let mut z = 0.0;
        for cx in [-4.5f32, 4.5] {
            let r = ((x - cx).powi(2) + y * y).sqrt();
            if r < 4.0 {
                z += 0.15 * (1.0 + (PI * r / 4.0).cos());
            }
        }
        z
    };
    let mut verts = Vec::new();
    for j in 0..n {
        for i in 0..n {
            let (x, y) = ((i as f32 - 45.0) * 0.4, (j as f32 - 45.0) * 0.4);
            verts.push(scancraft_core::Point3D { position: [x, y, bump(x, y)], normal: [0.0, 0.0, 1.0], color: ColorRgba::WHITE, confidence: 1.0 });
        }
    }
    let mut tris = Vec::new();
    for j in 0..n - 1 {
        for i in 0..n - 1 {
            let a = (j * n + i) as u32;
            tris.push(Triangle::new(a, a + 1, a + n as u32 + 1));
            tris.push(Triangle::new(a, a + n as u32 + 1, a + n as u32));
        }
    }
    let mut mesh = Mesh::from_geometry(verts, tris);
    let site = |id: &str, x: f32| Marker { id: id.into(), center: Vec3::new(x, 0.0, 0.0), normal: Vec3::Z, scan: None, source: MarkerSource::List, radius_mm: 0.0, score: 0.0 };
    let out = fair_marker_sites(&mut mesh, &[site("A", -4.5), site("B", 4.5)], &MarkerConfig::default());
    assert!(out.iter().all(|o| o.status == "faired"), "{out:?}");
    let worst = mesh.vertices.iter().map(|v| v.position[2].abs()).fold(0f32, f32::max);
    assert!(worst < 0.01, "bump left: {worst} mm");
}

/// Cap with a 6 mm wide slot along the plane x = 0 out to 60° from the pole: longer than a 24 mm
/// window, so it never looks enclosed there. `outer_only`: only the outer face is cut;
/// `cut_faces`: measured points on the slot walls (a real opening).
fn slotted(outer_only: bool, cut_faces: bool) -> Vec<SolidPoint> {
    let in_slot = |d: Vec3| d.x.abs() * R_OUT < 3.0 && polar_deg(d) < 60.0;
    let mut pts: Vec<SolidPoint> = cap(R_OUT, 0.45, true, 1).into_iter().filter(|p| !in_slot(p.position / R_OUT)).collect();
    pts.extend(cap(R_OUT - WALL, 0.45, false, 2).into_iter().filter(|p| outer_only || !in_slot(p.position / (R_OUT - WALL))));
    if cut_faces {
        let x = 3.0 / R_OUT;
        for side in [-1.0f32, 1.0] {
            for k in 0..=(2.0 * 60f32.to_radians() * R_OUT / 0.4) as i32 {
                let t = -60f32.to_radians() + k as f32 * 0.4 / R_OUT;
                for l in 0..=7 {
                    let r = R_OUT - WALL + l as f32 * WALL / 7.0;
                    let s = (1.0 - x * x).sqrt();
                    let d = Vec3::new(side * x, t.cos() * s, t.sin() * s);
                    pts.push(SolidPoint { position: d * r, normal: Vec3::new(-side, 0.0, 0.0), scan: 1 });
                }
            }
        }
    }
    pts
}

fn slot_fill(pts: &[SolidPoint], bridge_span_mm: f32) -> HoleFilling {
    let samples: Vec<Sample> =
        pts.iter().map(|p| Sample { position: p.position, normal: p.normal, scan: p.scan, kind: PointKind::Measured }).collect();
    fill_holes(&samples, &HoleConfig { windows_mm: vec![24.0], bridge_span_mm, ..Default::default() })
}

/// Fraction of 1° steps along the slot centre line (outer face, ±50° from the pole) with a fill
/// point within 0.6 mm.
fn centre_line_cover(fill: &[Sample]) -> f32 {
    let steps: Vec<Vec3> =
        (-50..=50).map(|k| Vec3::new(0.0, (k as f32).to_radians().cos(), (k as f32).to_radians().sin()) * R_OUT).collect();
    steps.iter().filter(|s| fill.iter().any(|p| p.position.distance(**s) < 0.6)).count() as f32 / steps.len() as f32
}

#[test]
fn long_gap_through_both_faces_is_bridged() {
    let pts = slotted(false, false);
    let none = slot_fill(&pts, 0.0);
    assert!(centre_line_cover(&none.fill) < 0.05, "without bridging the slot is open in a 24 mm window");
    let res = slot_fill(&pts, 40.0);
    let cover = centre_line_cover(&res.fill);
    eprintln!("bridge: cover {cover:.2}, {} patches, {} points", res.holes, res.fill.len());
    assert!(cover > 0.95, "slot centre line covered {cover:.2}");
    // One patch per face; the bridging can leave a stray point or two in the notches of the
    // jagged rim beyond the slot's end, and each of those counts as a patch of its own.
    let strays = res.fill.iter().filter(|p| polar_deg(p.position) > 70.0).count();
    assert!(strays <= 4, "{strays} fill points beyond the rim");
    assert!(res.holes >= 2 && res.holes <= 2 + strays, "{} patches, {strays} strays", res.holes);
    for p in &res.fill {
        assert!(p.position.x.abs() < 3.0, "bridge outside the slot at {:?}", p.position);
        let r = p.position.length();
        assert!((r - R_OUT).abs() < 0.1 || (r - (R_OUT - WALL)).abs() < 0.1, "bridge off both faces: r {r}");
    }
}

#[test]
fn real_opening_and_one_sided_gap_are_not_bridged() {
    // The slot walls are seen: a real opening.
    let res = slot_fill(&slotted(false, true), 40.0);
    assert!(centre_line_cover(&res.fill) < 0.05, "real opening bridged ({} points)", res.fill.len());
    // Only the outer face is missing: the inner face lies behind the gap (left to completion).
    let res = slot_fill(&slotted(true, false), 40.0);
    assert!(centre_line_cover(&res.fill) < 0.05, "one-sided gap bridged ({} points)", res.fill.len());
}

#[test]
fn bridged_slot_gives_a_closed_solid_without_a_tunnel() {
    let pts = slotted(false, false);
    let holes = |span: f32| Some(HoleConfig { windows_mm: vec![24.0], bridge_span_mm: span, ..Default::default() });
    let prm = SolidConfig { detect: None, ..test_params() };
    let open = build_solid(&pts, &[], &SolidConfig { hole_fill: holes(0.0), ..prm.clone() });
    assert_eq!(open.report.topology.genus_total(), 1, "without bridging the slot is a tunnel");
    let res = build_solid(&pts, &[], &SolidConfig { hole_fill: holes(40.0), ..prm });
    let t = &res.report.topology;
    assert!(t.watertight && t.manifold, "{t:?}");
    assert_eq!(t.components.len(), 1);
    assert_eq!(t.genus_total(), 0, "slot bridged: {:?}", t.components);
    let e = radial_errors(&res.mesh, |p| p.length() > R_OUT - WALL / 2.0 && p.x.abs() < 2.0 && polar_deg(p) < 50.0, R_OUT);
    eprintln!(
        "bridged slot: outer p50 {:.4} max {:.4} ({} patches, {} fill points)",
        pct(&e, 0.5),
        e.last().unwrap(),
        res.report.holes_filled,
        res.report.hole_fill_points
    );
    assert!(*e.last().unwrap() < 0.15, "outer max {}", e.last().unwrap());
}

#[test]
fn repair_unfolds_a_folded_vertex() {
    // Flat grid with one vertex pushed across its neighbours (its triangles turn over and cross
    // their neighbours): the local relaxation removes the folds and crossings.
    let n = 21;
    let mut pos: Vec<Vec3> = (0..n * n).map(|k| Vec3::new((k % n) as f32, (k / n) as f32, 0.0)).collect();
    let mut tris = Vec::new();
    for j in 0..n - 1 {
        for i in 0..n - 1 {
            let a = (j * n + i) as u32;
            tris.push([a, a + 1, a + n as u32 + 1]);
            tris.push([a, a + n as u32 + 1, a + n as u32]);
        }
    }
    pos[10 * n + 10] += Vec3::new(1.7, 0.4, 0.3);
    let (before, after) = cleanup::repair(&mut pos, &tris, 4);
    eprintln!("repair: before {before:?} after {after:?}");
    assert!(before.1 > 0, "no fold to repair: {before:?}");
    assert_eq!(after, (0, 0), "before {before:?}");
    assert!(cleanup::folded_edges(&pos, &tris, -0.9).is_empty());
}


#[test]
fn partly_covered_marker_site_is_patched_up_to_the_rim() {
    // A sticker (raised disc, r 5.5 mm, 0.4 mm) 2.6 mm from the open rim: its annulus is covered
    // on the inner side only. It is cut and patched where the scan has surface, never past the rim.
    let d = dir(65.0, 45.0);
    let mut pts = Vec::new();
    for mut p in cap(R_OUT, 0.4, true, 1) {
        let u = p.position / R_OUT;
        if u.angle_between(d) * R_OUT < 5.5 {
            p.position = u * (R_OUT + 0.4);
        }
        pts.push(p);
    }
    let m = Marker { id: "E".into(), center: d * R_OUT, normal: d, scan: None, source: MarkerSource::List, radius_mm: 3.0, score: 0.0 };
    let out = remove_markers(&pts, &[m], &MarkerConfig::default(), None);
    let o = &out.outcomes[0];
    assert!(o.fill.starts_with("quadric, partial"), "{o:?}");
    assert!(o.sectors_covered < 8 && o.fill_points > 100, "{o:?}");
    // Up to one sample spacing (0.4 mm) past the last scanned point: the cut's cells are grown by
    // one lattice cell to close the gaps between its points.
    let rim = THETA_MAX.to_degrees() + (0.45 / R_OUT).to_degrees();
    for p in out.samples.iter().filter(|p| p.kind == PointKind::MarkerFill) {
        assert!(polar_deg(p.position) < rim, "patch point past the rim at {:.2} deg", polar_deg(p.position));
        assert!((p.position.length() - R_OUT).abs() < 0.06, "patch {} mm off the sphere", p.position.length() - R_OUT);
    }
    let raised = out.samples.iter().filter(|p| p.kind == PointKind::Measured && p.position.length() > R_OUT + 0.2).count();
    assert_eq!(raised, 0, "sticker points left");
}

/// A hinge-bracket plate: `w` x `h` mm, 3 mm thick, both faces and the side faces scanned, with a
/// round screw hole (r 3.2 mm) through it at (4, 0), its bore scanned when `bore`.
fn bracket_plate(w: f32, h: f32, bore: bool) -> Vec<SolidPoint> {
    let hole = Vec3::new(4.0, 0.0, 0.0);
    let (rh, s) = (3.2, 0.4);
    let mut v = Vec::new();
    let (nx, ny) = ((w / s) as i32, (h / s) as i32);
    for i in 0..=nx {
        for j in 0..=ny {
            let (x, y) = (-w / 2.0 + i as f32 * s, -h / 2.0 + j as f32 * s);
            if Vec3::new(x - hole.x, y - hole.y, 0.0).length() < rh {
                continue;
            }
            v.push(SolidPoint { position: Vec3::new(x, y, 0.0), normal: Vec3::Z, scan: 1 });
            if Vec3::new(x + 0.2 - hole.x, y + 0.2 - hole.y, 0.0).length() >= rh {
                v.push(SolidPoint { position: Vec3::new(x + 0.2, y + 0.2, -3.0), normal: -Vec3::Z, scan: 2 });
            }
        }
    }
    for k in 0..=7 {
        let z = -k as f32 * 3.0 / 7.0;
        for i in 0..=nx {
            let x = -w / 2.0 + i as f32 * s;
            v.push(SolidPoint { position: Vec3::new(x, -h / 2.0, z), normal: -Vec3::Y, scan: 1 });
            v.push(SolidPoint { position: Vec3::new(x, h / 2.0, z), normal: Vec3::Y, scan: 1 });
        }
        for j in 0..=ny {
            let y = -h / 2.0 + j as f32 * s;
            v.push(SolidPoint { position: Vec3::new(-w / 2.0, y, z), normal: -Vec3::X, scan: 1 });
            v.push(SolidPoint { position: Vec3::new(w / 2.0, y, z), normal: Vec3::X, scan: 1 });
        }
        // The bore: normals point into the hole.
        for a in (0..48).filter(|_| bore) {
            let t = a as f32 / 48.0 * std::f32::consts::TAU;
            let r = Vec3::new(t.cos(), t.sin(), 0.0);
            v.push(SolidPoint { position: hole + r * rh + Vec3::Z * z, normal: -r, scan: 1 });
        }
    }
    v
}

fn work_points(pts: &[SolidPoint]) -> Vec<WorkPoint> {
    pts.iter().map(|p| WorkPoint { p: p.position, n: p.normal, scan: p.scan, kind: PointKind::Measured, area: 0.0 }).collect()
}

#[test]
fn screw_hole_in_a_bracket_plate_is_no_marker_and_stays_open() {
    let hole = Vec3::new(4.0, 0.0, 0.0);
    let holes_found = |pts: &[SolidPoint]| markers::detect(&work_points(pts), &DetectConfig::default()).into_iter().filter(|m| m.source == MarkerSource::DetectedHole).count();
    // A wide plate: round the hole the sheet is plain, like round a cut-out sticker. Without its
    // bore the hole is taken for one (the gap a sticker was cut out of looks the same) ...
    assert!(holes_found(&bracket_plate(40.0, 40.0, false)) > 0, "the hole is not even seen as one");
    // ... with its bore scanned it is a screw hole and no marker.
    let wide = bracket_plate(40.0, 40.0, true);
    assert_eq!(holes_found(&wide), 0, "the screw hole was taken for a cut-out marker");
    // A narrow plate (the hinge bracket): the plate's edge is near all round.
    assert_eq!(holes_found(&bracket_plate(24.0, 14.0, true)), 0);
    // The solid keeps the bore.
    let res = build_solid(&wide, &[], &SolidConfig { cell_mm: 0.3, ..Default::default() });
    let free = res
        .mesh
        .vertices
        .iter()
        .map(|v| Vec3::from_array(v.position))
        .filter(|p| p.z < -0.5 && p.z > -2.5)
        .map(|p| Vec3::new(p.x - hole.x, p.y - hole.y, 0.0).length())
        .fold(f32::MAX, f32::min);
    assert!(free > 2.2, "the bore is closed to a free radius of {free} mm");
}

/// A screw boss (R 3.8 mm, 5 mm high) on a 40 x 40 x 3 mm plate: the plate's face has a round hole
/// where the boss stands, like the one a cut-out sticker leaves. It is no sticker: patched over,
/// the boss came out as a second body with a gap between it and the plate.
#[test]
fn the_foot_of_a_boss_is_no_marker_and_the_boss_stays_on_its_plate() {
    let (rb, high, s) = (3.8, 5.0, 0.4);
    let part = |wall: bool| {
        let mut v = Vec::new();
        for i in 0..=100 {
            for j in 0..=100 {
                let p = Vec3::new(-20.0 + i as f32 * s, -20.0 + j as f32 * s, 0.0);
                let r = p.length();
                v.push(SolidPoint { position: p - Vec3::Z * 3.0, normal: -Vec3::Z, scan: 2 });
                if r >= rb {
                    v.push(SolidPoint { position: p, normal: Vec3::Z, scan: 1 });
                } else if wall {
                    v.push(SolidPoint { position: p + Vec3::Z * high, normal: Vec3::Z, scan: 1 });
                }
            }
        }
        for (k, a) in (0..=12).flat_map(|k| (0..60).map(move |a| (k, a))).filter(|_| wall) {
            let r = Vec3::from((glam::Vec2::from_angle(a as f32 / 60.0 * std::f32::consts::TAU), 0.0));
            v.push(SolidPoint { position: r * rb + Vec3::Z * (k as f32 / 12.0 * high), normal: r, scan: 1 });
        }
        v
    };
    let holes = |pts: &[SolidPoint]| markers::detect(&work_points(pts), &DetectConfig::default()).into_iter().filter(|m| m.source == MarkerSource::DetectedHole && m.center.length() < 3.0).count();
    assert!(holes(&part(false)) > 0, "the hole is not even seen as one");
    assert_eq!(holes(&part(true)), 0, "the foot of the boss was taken for a cut-out marker");
    let res = build_solid(&part(true), &[], &SolidConfig { cell_mm: 0.4, ..Default::default() });
    assert_eq!(res.report.topology.components.len(), 1);
    // Nothing between the boss and the plate.
    let gap = res.mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).filter(|p| p.truncate().length() < 2.5 && p.z > -1.5 && p.z < high - 1.0).count();
    assert_eq!(gap, 0, "a face inside the foot of the boss");
}

#[test]
fn the_surgery_is_one_fixed_stage_after_extract() {
    // The stage is pushed after `extract` is closed, so its time is not also inside the extract
    // stage, and its name does not carry the kept count (tools key on it).
    let pts = bracket_plate(40.0, 40.0, true);
    let cfg = SolidConfig { cell_mm: 0.3, surgery: Some(SurgeryConfig::default()), ..Default::default() };
    let res = build_solid(&pts, &[], &cfg);
    let names: Vec<&str> = res.report.stages.iter().map(|s| s.0.as_str()).collect();
    assert_eq!(names.iter().filter(|n| **n == "surgery").count(), 1, "{names:?}");
    assert!(!names.iter().any(|n| n.starts_with("surgery (")), "{names:?}");
    let ex = names.iter().position(|n| *n == "extract").unwrap_or_else(|| panic!("no extract stage: {names:?}"));
    let su = names.iter().position(|n| *n == "surgery").unwrap_or_else(|| panic!("no surgery stage: {names:?}"));
    assert_eq!(su, ex + 1, "{names:?}");
    let sum: f64 = res.report.stages.iter().map(|s| s.1).sum();
    assert!((res.report.total_seconds() - sum).abs() < 1e-9, "{} vs {sum}", res.report.total_seconds());
}

#[test]
fn through_hole_without_a_scanned_bore_is_not_filled() {
    // The narrow bracket plate with its bore not scanned: nothing on the hole's axis on either
    // side, so the hole filler leaves it open (it is not a gap in one face of a wall).
    let hole = Vec3::new(4.0, 0.0, 0.0);
    let samples: Vec<Sample> = bracket_plate(24.0, 14.0, false).iter().map(|p| Sample { position: p.position, normal: p.normal, scan: p.scan, kind: PointKind::Measured }).collect();
    let in_bore = |cfg: &HoleConfig| fill_holes(&samples, cfg).fill.iter().filter(|p| Vec3::new(p.position.x - hole.x, p.position.y - hole.y, 0.0).length() < 2.5).count();
    assert_eq!(in_bore(&HoleConfig::default()), 0, "fill points in the bore");
    // Switched off, the same hole is patched: the rule is what keeps it.
    assert!(in_bore(&HoleConfig { keep_through_holes: false, ..HoleConfig::default() }) > 0, "the hole is not even seen as one");
}

#[test]
fn scan_offset_is_equalised_and_a_rough_layer_dropped() {
    // Scan 1: a clean plane. Scan 2 over x > 10: 0.12 mm above it (a depth bias), as clean.
    // Scan 3 over x < 10: the plane with ±0.3 mm streaks (a grazing fringe).
    let plane = |x0: f32, x1: f32, z: f32, scan: u8, salt: f32, noise: f32| {
        let mut v = Vec::new();
        let mut k = 0u32;
        for i in 0..((x1 - x0) / 0.3) as i32 {
            for j in 0..100 {
                k = k.wrapping_mul(1664525).wrapping_add(1013904223);
                let e = ((k >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 2.0;
                let (x, y) = (x0 + i as f32 * 0.3 + salt, j as f32 * 0.3 + salt);
                let streak = if noise > 0.0 { noise * (y * 2.1).sin() * (x * 0.7).cos() } else { 0.0 };
                v.push(WorkPoint { p: Vec3::new(x, y, z + 0.01 * e + streak), n: Vec3::Z, scan, kind: PointKind::Measured, area: 0.0 });
            }
        }
        v
    };
    let mut pts = plane(0.0, 30.0, 0.0, 1, 0.0, 0.0);
    pts.extend(plane(10.0, 30.0, 0.12, 2, 0.1, 0.0));
    let shifts = prep::equalise_scan_offsets(&mut pts, &prep::OffsetConfig::default());
    assert_eq!(shifts.len(), 1, "{shifts:?}");
    assert_eq!(shifts[0].scan, 2);
    assert!((shifts[0].mean_shift_mm + 0.12).abs() < 0.02, "{shifts:?}");
    assert!(prep::scan_offsets(&pts).iter().all(|o| o.1.abs() < 0.03), "{:?}", prep::scan_offsets(&pts));

    let mut pts = plane(0.0, 30.0, 0.0, 1, 0.0, 0.0);
    pts.extend(plane(0.0, 10.0, 0.0, 3, 0.1, 0.3));
    pts.extend(plane(30.0, 36.0, 0.0, 3, 0.1, 0.3));
    let (ones, threes_alone) = (pts.iter().filter(|p| p.scan == 1).count(), pts.iter().filter(|p| p.scan == 3 && p.p.x > 31.5).count());
    let dropped = prep::drop_rough_layers(&mut pts, 1.5, 0.4, 0.06);
    assert_eq!(pts.iter().filter(|p| p.scan == 1).count(), ones, "the clean scan is kept");
    assert!(pts.iter().filter(|p| p.scan == 3 && p.p.x < 9.0).count() * 20 < 30 * 100, "{dropped} dropped: the rough layer over the clean scan stays");
    assert_eq!(pts.iter().filter(|p| p.scan == 3 && p.p.x > 31.5).count(), threes_alone, "the rough scan is kept where it is alone");
}

#[test]
fn laser_strays_behind_a_surface_go_but_edges_and_steps_stay() {
    let w = |p: Vec3, n: Vec3| WorkPoint { p, n, scan: 1, kind: PointKind::Measured, area: 0.0 };
    let mut k = 0u32;
    let mut e = || {
        k = k.wrapping_mul(1664525).wrapping_add(1013904223);
        ((k >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 2.0
    };
    let mut keep = Vec::new();
    // A surface seen from in front, and the laser lines 0.8 mm behind it (2 mm wide, 9 mm apart,
    // most of them facing the other way).
    let mut strays = Vec::new();
    for i in 0..80 {
        for j in 0..60 {
            let (x, y) = (i as f32 * 0.5, j as f32 * 0.5);
            keep.push(w(Vec3::new(x + 0.1 * e(), y + 0.1 * e(), 0.03 * e()), Vec3::Z));
            if (x + 0.03 * (y - 15.0).powi(2)).rem_euclid(9.0) < 2.0 && x > 3.0 && x < 37.0 && y > 3.0 && y < 27.0 {
                let n = if i % 6 == 0 { Vec3::Z } else { -Vec3::Z };
                strays.push(w(Vec3::new(x + 0.2 + 0.1 * e(), y + 0.2 + 0.1 * e(), -0.8 + 0.12 * e()), n));
            }
        }
    }
    // A block's convex edge: top face and side face, the side face reaching up to the edge.
    for i in 0..20 {
        for j in 0..20 {
            keep.push(w(Vec3::new(50.0 + i as f32 * 0.5, j as f32 * 0.5, 0.0), Vec3::Z));
        }
        for d in 1..10 {
            keep.push(w(Vec3::new(60.0, i as f32 * 0.5, -(d as f32) * 0.5), Vec3::X));
        }
    }
    // A step: a floor and, beside it, a top 0.8 mm higher with its flank.
    for i in 0..20 {
        for j in 0..20 {
            let x = 70.0 + i as f32 * 0.5;
            keep.push(w(Vec3::new(x, j as f32 * 0.5, if x > 75.0 { 0.8 } else { 0.0 }), Vec3::Z));
        }
        keep.push(w(Vec3::new(75.2, i as f32 * 0.5, 0.4), -Vec3::X));
    }
    let (n_keep, n_strays) = (keep.len(), strays.len());
    let mut pts = keep;
    pts.extend(strays);
    let dropped = prep::drop_behind_strays(&mut pts, 2.0, 0.4, 1.6);
    let strays_left = pts.iter().filter(|p| p.p.z < -0.4 && p.p.x < 45.0).count();
    let kept = pts.len() - strays_left;
    assert!(strays_left * 20 <= n_strays, "{strays_left} of {n_strays} strays left ({dropped} dropped)");
    assert!(kept * 100 >= n_keep * 99, "{} of {n_keep} surface points dropped", n_keep - kept);
}

/// A sheet z = `surface(x, y)` sampled at 0.35 mm round the origin (radius 20 mm), facing +z,
/// with a sticker (a disc 0.4 mm proud, r 5.5 mm) at the origin and no points at all in the ring
/// `gap` (mm) around it.
fn sheet_with_sticker(surface: impl Fn(f32, f32) -> f32, gap: (f32, f32)) -> Vec<SolidPoint> {
    let mut v = Vec::new();
    let s = 0.35;
    for i in -57..=57 {
        for j in -57..=57 {
            let (x, y) = (i as f32 * s, j as f32 * s);
            let r = (x * x + y * y).sqrt();
            if r > 20.0 || (r >= gap.0 && r < gap.1) {
                continue;
            }
            let e = 0.01;
            let n = Vec3::new(-(surface(x + e, y) - surface(x - e, y)) / (2.0 * e), -(surface(x, y + e) - surface(x, y - e)) / (2.0 * e), 1.0).normalize();
            let lift = 0.4 * ((5.5 - r) / 0.5).clamp(0.0, 1.0);
            v.push(SolidPoint { position: Vec3::new(x, y, surface(x, y) + lift), normal: n, scan: 1 });
        }
    }
    v
}

/// Worst height of the samples within `r` of the origin above `surface`.
fn worst_off(samples: &[Sample], surface: impl Fn(f32, f32) -> f32, r: f32) -> f32 {
    samples.iter().filter(|p| p.position.x.hypot(p.position.y) < r).map(|p| (p.position.z - surface(p.position.x, p.position.y)).abs()).fold(0.0, f32::max)
}

#[test]
fn marker_cut_grows_over_an_empty_ring() {
    // Revo leaves an empty ring 6-9 mm round some stickers: the cut grows over it and the patch
    // closes it on the sheet, so no ring of dimples is left for the solve or the mesher to bridge.
    let dome = |x: f32, y: f32| 0.004 * (x * x + y * y);
    let pts = sheet_with_sticker(dome, (6.0, 9.0));
    let m = Marker { id: "G".into(), center: Vec3::ZERO, normal: Vec3::Z, scan: None, source: MarkerSource::List, radius_mm: 3.0, score: 0.0 };
    let out = remove_markers(&pts, std::slice::from_ref(&m), &MarkerConfig::default(), None);
    assert!(out.outcomes[0].fill.starts_with("quadric"), "{:?}", out.outcomes[0]);
    let rc = markers::cut_radius(&out.sites[0], &MarkerConfig::default());
    assert!((9.0..=10.5).contains(&rc), "cut radius {rc}");
    assert!(worst_off(&out.samples, dome, 12.0) < 0.03, "{} mm off the dome", worst_off(&out.samples, dome, 12.0));
    // The ring is filled: every 0.5 mm of the ring has a sample.
    for k in 0..360 {
        let t = k as f32 / 360.0 * std::f32::consts::TAU;
        for r in [6.5f32, 7.5, 8.5] {
            let c = Vec3::new(r * t.cos(), r * t.sin(), 0.0);
            assert!(out.samples.iter().any(|p| (p.position - c).truncate().length() < 0.5), "no sample at r {r}, {k} deg");
        }
    }
    // Switched off, the cut stays at 6.5 mm and the ring stays empty.
    let off = remove_markers(&pts, &[m], &MarkerConfig { widen_max_mm: 0.0, ..MarkerConfig::default() }, None);
    assert!(markers::cut_radius(&off.sites[0], &MarkerConfig::default()) < 7.0);
}

#[test]
fn marker_site_on_a_sheet_of_changing_curvature_is_filled_flush() {
    // A sheet whose curvature changes across the site (z = c x^3 + gentle dome): the quadric fitted
    // to the annulus misses the centre by ~0.1 mm, the cubic fit does not.
    let sheet = |x: f32, y: f32| 0.0005 * x * x * x + 0.003 * (x * x + y * y);
    let pts = sheet_with_sticker(sheet, (0.0, 0.0));
    let m = Marker { id: "C".into(), center: Vec3::ZERO, normal: Vec3::Z, scan: None, source: MarkerSource::List, radius_mm: 3.0, score: 0.0 };
    let out = remove_markers(&pts, &[m], &MarkerConfig::default(), None);
    assert!(out.outcomes[0].fill.starts_with("quadric"), "{:?}", out.outcomes[0]);
    let off = worst_off(&out.samples, sheet, 7.0);
    assert!(off < 0.03, "patch {off} mm off the sheet");
    // What a quadric alone leaves (the reason for the cubic).
    let s: Vec<(f64, f64, f64)> = pts.iter().map(|p| p.position).filter(|p| (6.5..12.5).contains(&p.x.hypot(p.y))).map(|p| (p.x as f64, p.y as f64, p.z as f64)).collect();
    let (q, _, _) = Quadric::fit_robust(&s).unwrap();
    let quad_off = (-60..=60).map(|k| k as f64 * 0.1).map(|x| (q.eval(x, 0.0) - sheet(x as f32, 0.0) as f64).abs()).fold(0.0, f64::max);
    assert!(quad_off > 0.08, "the quadric alone would do: {quad_off}");
}

/// Whether `p`'s direction from the centre lies within `r` mm (on the outer sphere) of `d`, or in
/// the slot `|u| < half_len`, `|v| < half_w` round `d` when `half_len > 0`.
fn in_gap(p: Vec3, d: Vec3, r: f32, half_len: f32, half_w: f32) -> bool {
    let u = p.normalize();
    if half_len > 0.0 {
        let (eu, ev) = markers::tangent_frame(d);
        u.dot(d) > 0.0 && (u.dot(eu) * R_OUT).abs() < half_len && (u.dot(ev) * R_OUT).abs() < half_w
    } else {
        u.angle_between(d) * R_OUT < r
    }
}

fn holes_in(pts: &[SolidPoint]) -> HoleFilling {
    let samples: Vec<Sample> =
        pts.iter().map(|p| Sample { position: p.position, normal: p.normal, scan: p.scan, kind: PointKind::Measured }).collect();
    fill_holes(&samples, &HoleConfig::default())
}

/// Fill points within `r` of `c` (projected onto the outer sphere).
fn fill_near(fill: &[Sample], c: Vec3, r: f32) -> usize {
    fill.iter().filter(|p| (p.position.normalize() * R_OUT).distance(c) < r).count()
}

#[test]
fn gap_in_a_one_sided_face_is_filled_not_kept_as_a_bore() {
    // Sticker-sized and dropout-sized gaps in a face scanned from one side only: nothing measured
    // lies behind them, so their axis is clear like a screw hole's, but nothing shows the plate's
    // other face round them either. They are filled.
    let (a, b, c) = (dir(30.0, 0.0), dir(35.0, 120.0), dir(40.0, 240.0));
    let pts: Vec<SolidPoint> = cap(R_OUT, 0.45, true, 1)
        .into_iter()
        .filter(|p| !in_gap(p.position, a, 2.0, 0.0, 0.0) && !in_gap(p.position, b, 2.75, 0.0, 0.0) && !in_gap(p.position, c, 4.5, 0.0, 0.0))
        .collect();
    let res = holes_in(&pts);
    for (d, r) in [(a, 2.0), (b, 2.75), (c, 4.5)] {
        let n = fill_near(&res.fill, d * R_OUT, r - 0.7);
        assert!(n > 10, "gap of r {r} mm left open ({n} fill points in it)");
    }
}

#[test]
fn round_hole_through_both_faces_stays_open_but_a_slot_is_filled() {
    // Both faces scanned: a round hole through both (a screw hole) stays open; an elongated gap
    // through both (a dropout along a laser line) is not round and is filled.
    let (hole, slot) = (dir(30.0, 0.0), dir(35.0, 180.0));
    let gap = |p: &SolidPoint| in_gap(p.position, hole, 2.5, 0.0, 0.0) || in_gap(p.position, slot, 0.0, 7.0, 2.0);
    let mut pts: Vec<SolidPoint> = cap(R_OUT, 0.45, true, 1).into_iter().filter(|p| !gap(p)).collect();
    pts.extend(cap(R_OUT - WALL, 0.45, false, 2).into_iter().filter(|p| !gap(p)));
    let res = holes_in(&pts);
    assert_eq!(fill_near(&res.fill, hole * R_OUT, 2.0), 0, "the round through hole was filled");
    let n = fill_near(&res.fill, slot * R_OUT, 1.0);
    assert!(n > 10, "the slot was left open ({n} fill points in it)");
    // The same hole in one face only (the other face scanned behind it) is filled.
    let mut pts: Vec<SolidPoint> = cap(R_OUT, 0.45, true, 1).into_iter().filter(|p| !in_gap(p.position, hole, 2.5, 0.0, 0.0)).collect();
    pts.extend(cap(R_OUT - WALL, 0.45, false, 2));
    assert!(fill_near(&holes_in(&pts).fill, hole * R_OUT, 1.5) > 10, "a gap in one face was kept open");
}

#[test]
fn dropout_in_a_thin_one_sided_wall_gives_no_tunnel() {
    // A 1.8 mm wall scanned from outside only, with a 4 mm dropout: the solid is closed there and
    // follows the sphere (a bore kept open here was a tunnel through the wall).
    let gap_dir = dir(35.0, 60.0);
    let pts: Vec<SolidPoint> = cap(R_OUT, 0.45, true, 1).into_iter().filter(|p| !in_gap(p.position, gap_dir, 2.0, 0.0, 0.0)).collect();
    let res = build_solid(&pts, &[], &SolidConfig { detect: None, wall_mm: Some(1.8), ..test_params() });
    let t = &res.report.topology;
    assert!(t.watertight && t.manifold, "{t:?}");
    assert_eq!(t.genus_total(), 0, "tunnel through the wall: {:?}", t.components);
    let e = radial_errors(&res.mesh, |p| p.length() > R_OUT - 0.9 && p.normalize().angle_between(gap_dir) * R_OUT < 3.0, R_OUT);
    assert!(!e.is_empty(), "no outer surface over the dropout");
    eprintln!("thin one-sided dropout: outer max {:.4}", e.last().unwrap());
    assert!(*e.last().unwrap() < 0.15, "outer face over the dropout off by {}", e.last().unwrap());
}

#[test]
fn edge_points_with_blended_normals_stay_but_strays_behind_a_face_go() {
    // Strays behind a face face the sheet in front of them (0-20 degrees; the test's own premise:
    // the same view). The last row of a face at a convex edge (a grazing view leaves the rest of
    // the face near the edge unsampled) has the *other* face of the edge as its "sheet in front",
    // 0.4-1.6 mm away with nothing between: it passes every other test, but its normal, blended
    // across the edge, stands 60-90 degrees across that sheet. It is part of the surface.
    let w = |p: Vec3, n: Vec3| WorkPoint { p, n, scan: 1, kind: PointKind::Measured, area: 0.0 };
    let mut k = 0u32;
    let mut e = || {
        k = k.wrapping_mul(1664525).wrapping_add(1013904223);
        ((k >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 2.0
    };
    // A face seen from in front, laser lines 0.8 mm behind it (2 mm wide, 9 mm apart).
    let mut face = Vec::new();
    let mut strays = Vec::new();
    for i in 0..80 {
        for j in 0..60 {
            let (x, y) = (i as f32 * 0.5, j as f32 * 0.5);
            face.push(w(Vec3::new(x + 0.1 * e(), y + 0.1 * e(), 0.03 * e()), Vec3::Z));
            if (x + 0.03 * (y - 15.0).powi(2)).rem_euclid(9.0) < 2.0 && x > 3.0 && x < 37.0 && y > 3.0 && y < 27.0 {
                let n = if i % 6 == 0 { Vec3::Z } else { -Vec3::Z };
                strays.push(w(Vec3::new(x + 0.2 + 0.1 * e(), y + 0.2 + 0.1 * e(), -0.8 + 0.12 * e()), n));
            }
        }
    }
    // A convex edge: the top face (z = 0) with its last row 1.1 mm short of the edge at x = 60,
    // the side face reaching 0.9 mm above the top (the edge pixels). The normals of the last
    // 0.7 mm of the top are blended 30 degrees towards the side: they stand 60 degrees across
    // the side face, which is the "sheet in front" of the last row (the measured edge points of
    // the synthetic scenes stand at 70-94 degrees).
    let mut edge = Vec::new();
    for j in 0..=26 {
        let y = j as f32 * 0.3;
        for i in 0..=30 {
            let x = 49.9 + i as f32 * 0.3;
            if x > 58.95 {
                continue;
            }
            let n = if x > 58.3 { Vec3::new(0.5, 0.0, 0.866).normalize() } else { Vec3::Z };
            edge.push(w(Vec3::new(x + 0.03 * e(), y, 0.02 * e()), n));
        }
        for d in -3..=15 {
            edge.push(w(Vec3::new(60.0, y, -(d as f32) * 0.3), Vec3::X));
        }
    }
    let edge_row = |p: &WorkPoint| p.p.x > 58.8 && p.p.x < 59.0 && p.p.y > 1.0 && p.p.y < 7.0;
    let (n_row, n_strays) = (edge.iter().filter(|p| edge_row(p)).count(), strays.len());
    assert!(n_row >= 15);
    let mut pts = face;
    pts.extend(edge);
    pts.extend(strays);
    // Premise: without the facing guard (the test as it was) the edge row goes, so the test below
    // is about the guard and nothing else.
    let mut unguarded = pts.clone();
    prep::drop_behind_strays_facing(&mut unguarded, 2.0, |_| 0.0, 0.4, 1.6, 0.0);
    let lost = n_row - unguarded.iter().filter(|p| edge_row(p)).count();
    assert!(lost == n_row, "only {lost} of {n_row} edge points go without the guard: the edge does not mimic the failure");
    let dropped = prep::drop_behind_strays(&mut pts, 2.0, 0.4, 1.6);
    let row_left = pts.iter().filter(|p| edge_row(p)).count();
    let strays_left = pts.iter().filter(|p| p.p.z < -0.4 && p.p.x < 45.0).count();
    assert_eq!(row_left, n_row, "{} of {n_row} edge points dropped ({dropped} dropped in all)", n_row - row_left);
    assert!(strays_left * 20 <= n_strays, "{strays_left} of {n_strays} strays left ({dropped} dropped)");
    // The same through the public wrapper (what Remove Strays calls).
    let oriented: Vec<(Vec3, Vec3)> = pts.iter().map(|p| (p.p, p.n)).collect();
    assert_eq!(prep::behind_strays(&oriented, 2.0, 0.4, 1.6).iter().filter(|s| **s).count(), 0, "the survivors are no strays");
}

/// A face (z = 0, normals +Z, 0.5 mm grid with jitter) and the given stray points behind it.
fn face_with_strays(strays: Vec<WorkPoint>) -> Vec<WorkPoint> {
    let mut k = 7u32;
    let mut e = || {
        k = k.wrapping_mul(1664525).wrapping_add(1013904223);
        ((k >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 2.0
    };
    let mut pts = Vec::new();
    for i in 0..80 {
        for j in 0..60 {
            let p = Vec3::new(i as f32 * 0.5 + 0.1 * e(), j as f32 * 0.5 + 0.1 * e(), 0.03 * e());
            pts.push(WorkPoint { p, n: Vec3::Z, scan: 1, kind: PointKind::Measured, area: 0.0 });
        }
    }
    pts.extend(strays);
    pts
}

#[test]
fn strays_with_stored_normals_across_the_sheet_still_go() {
    // Laser strays 0.8 mm behind a face (2 mm wide lines, 9 mm apart) whose *stored* normals stand
    // 30-80 degrees off the sheet normal, as on the Revo scans (S3's lattice: 47 % beyond 30
    // degrees). A guard on the stored normal at 30 degrees keeps most of them; the guard on the
    // plane of the layer does not look at the stored normal and drops them.
    let mut k = 99u32;
    let mut e = || {
        k = k.wrapping_mul(1664525).wrapping_add(1013904223);
        ((k >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 2.0
    };
    let mut strays = Vec::new();
    for i in 0..80 {
        for j in 0..60 {
            let (x, y) = (i as f32 * 0.5, j as f32 * 0.5);
            if (x + 0.03 * (y - 15.0).powi(2)).rem_euclid(9.0) < 2.0 && x > 3.0 && x < 37.0 && y > 3.0 && y < 27.0 {
                let (tilt, az) = ((55.0 + 25.0 * e()).to_radians(), std::f32::consts::PI * e());
                let n = Vec3::new(tilt.sin() * az.cos(), tilt.sin() * az.sin(), tilt.cos());
                strays.push(WorkPoint { p: Vec3::new(x + 0.2 + 0.1 * e(), y + 0.2 + 0.1 * e(), -0.8 + 0.12 * e()), n, scan: 1, kind: PointKind::Measured, area: 0.0 });
            }
        }
    }
    let n_strays = strays.len();
    // What a stored-normal guard at 30 degrees would keep.
    let kept_by_stored = strays.iter().filter(|s| s.n.dot(Vec3::Z).abs() < 30f32.to_radians().cos()).count();
    assert!(n_strays > 200 && kept_by_stored * 10 >= n_strays * 9, "a stored-normal guard keeps {kept_by_stored} of {n_strays}: the strays do not mimic the failure");
    let mut pts = face_with_strays(strays);
    let n_face = pts.len() - n_strays;
    let dropped = prep::drop_behind_strays(&mut pts, 2.0, 0.4, 1.6);
    assert!(dropped * 20 >= n_strays * 19, "only {dropped} of {n_strays} strays dropped");
    assert!(pts.len() >= n_face, "the face lost {} points", n_face - pts.len().min(n_face));
}

#[test]
fn stray_lines_too_thin_for_a_plane_and_lone_strays_fall_back_to_the_plain_test() {
    // The guard needs a layer that is a sheet (second-axis spread >= LAYER_MIN_SPREAD_MM) with at
    // least 5 points; otherwise it takes no part and the plain test decides, which drops these.
    let mut k = 5u32;
    let mut e = || {
        k = k.wrapping_mul(1664525).wrapping_add(1013904223);
        ((k >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 2.0
    };
    let stray = |p: Vec3| WorkPoint { p, n: Vec3::X, scan: 1, kind: PointKind::Measured, area: 0.0 };
    // A single line of points, 0.1 mm wide, 0.8 mm behind the face.
    let line: Vec<WorkPoint> = (0..60).map(|i| stray(Vec3::new(10.0 + i as f32 * 0.3, 15.0 + 0.05 * e(), -0.8 + 0.03 * e()))).collect();
    // Three lone points, well apart from each other (fewer than 5 in their layer).
    let lone: Vec<WorkPoint> = [(8.0, 8.0), (20.0, 22.0), (30.0, 6.0)].iter().map(|&(x, y)| stray(Vec3::new(x, y, -0.8))).collect();
    for (name, strays) in [("line", line), ("lone points", lone)] {
        let n = strays.len();
        let mut unguarded = face_with_strays(strays.clone());
        let off = prep::drop_behind_strays_facing(&mut unguarded, 2.0, |_| 0.0, 0.4, 1.6, 0.0);
        assert!(off * 10 >= n * 9, "{name}: the plain test drops only {off} of {n}: no premise");
        let mut guarded = face_with_strays(strays);
        let on = prep::drop_behind_strays(&mut guarded, 2.0, 0.4, 1.6);
        assert_eq!(on, off, "{name}: the guard must fall back to the plain test");
    }
}

#[test]
fn thin_wall_seen_from_both_sides_is_no_laser_stray() {
    // A plate 0.8-1.5 mm thick seen from both sides by one scan, one face sampled more sparsely
    // (a grazing view): its faces are 0.4-1.6 mm apart with nothing between, like a stray layer
    // behind a surface, but the sparser face is a surface of its own and stays.
    for (t, dense, sparse) in [(1.2f32, 0.3f32, 0.37f32), (0.8, 0.3, 0.4), (1.5, 0.25, 0.32), (1.2, 0.3, 0.45)] {
        let mut pts = Vec::new();
        let mut face = |s: f32, z: f32, n: Vec3, off: f32| {
            let m = (20.0 / s) as i32;
            for i in 0..=m {
                for j in 0..=m {
                    pts.push(WorkPoint { p: Vec3::new(i as f32 * s + off, j as f32 * s + off, z), n, scan: 1, kind: PointKind::Measured, area: 0.0 });
                }
            }
        };
        face(dense, 0.0, Vec3::Z, 0.0);
        face(sparse, -t, -Vec3::Z, 0.1);
        let n = pts.len();
        let dropped = prep::drop_behind_strays(&mut pts, 2.0, 0.4, 1.6);
        assert!(dropped * 100 <= n, "plate {t} mm ({dense}/{sparse} mm spacing): {dropped} of {n} points dropped as strays");
    }
}

#[test]
fn marker_near_a_rounded_rim_leaves_the_rolled_edge() {
    // A flat top (z = 0, x < 0) rolling over a 2 mm radius edge into a side face (x = 2), and a
    // sticker (r 4.5 mm, 0.4 mm proud) 3 mm in from the edge. The site's cut reaches over the
    // rolled edge; the patch must not stand above it, and the rolled edge stays.
    let true_z = |x: f32| if x <= 0.0 { 0.0 } else { -2.0 + (4.0 - x.min(2.0).powi(2)).max(0.0).sqrt() };
    let s = 0.35;
    let mut pts = Vec::new();
    for j in -57..=57 {
        let y = j as f32 * s;
        for i in 0..=71 {
            let x = -(i as f32) * s;
            let lift = if (x + 3.0).hypot(y) < 4.5 { 0.4 } else { 0.0 };
            pts.push(SolidPoint { position: Vec3::new(x, y, lift), normal: Vec3::Z, scan: 1 });
        }
        for k in 1..=17 {
            let phi = k as f32 / 18.0 * std::f32::consts::FRAC_PI_2;
            let n = Vec3::new(phi.sin(), 0.0, phi.cos());
            pts.push(SolidPoint { position: Vec3::new(0.0, y, -2.0) + n * 2.0, normal: n, scan: 1 });
        }
        for k in 0..=23 {
            pts.push(SolidPoint { position: Vec3::new(2.0, y, -2.0 - k as f32 * s), normal: Vec3::X, scan: 1 });
        }
    }
    let m = Marker { id: "R".into(), center: Vec3::new(-3.0, 0.0, 0.0), normal: Vec3::Z, scan: None, source: MarkerSource::List, radius_mm: 3.0, score: 0.0 };
    let out = remove_markers(&pts, &[m], &MarkerConfig { widen_max_mm: 0.0, ..MarkerConfig::default() }, None);
    let o = &out.outcomes[0];
    assert!(o.fill.starts_with("quadric") && o.sectors_covered < 8 && o.fill_points > 100, "{o:?}");
    for p in out.samples.iter().filter(|p| p.kind == PointKind::MarkerFill) {
        let above = p.position.z - true_z(p.position.x);
        assert!(p.position.x < 2.05 && above < 0.35, "patch point {:.2} mm above the surface at x {:.2}", above, p.position.x);
    }
    let roll = |v: &[Vec3]| v.iter().filter(|p| p.x > 0.0 && p.z < -0.5 && p.z > -2.0 && p.y.abs() < 5.0).count();
    let before = roll(&pts.iter().map(|p| p.position).collect::<Vec<_>>());
    let after = roll(&out.samples.iter().filter(|p| p.kind == PointKind::Measured).map(|p| p.position).collect::<Vec<_>>());
    assert_eq!(after, before, "rolled edge cut");
    let raised = out.samples.iter().filter(|p| p.kind == PointKind::Measured && p.position.z > 0.2).count();
    assert_eq!(raised, 0, "sticker points left");
}

// ---- curvature continuity of the marker-site fills ------------------------------------------
//
// A fill that does not continue the surface round it shows under a grazing light: a flat disc on a
// dome reads as a dent, a slope step at the cut as a ring. The fills must follow the surface's
// curvature (spheres, cylinders) and what a ring quadric cannot follow (a ridge or a bump crossing
// the site), with value and slope continuous at the cut.

type Surface = fn(f32, f32) -> f32;

fn sphere_r(r: f32, x: f32, y: f32) -> f32 {
    -(r - (r * r - x * x - y * y).sqrt())
}
fn cylinder_r(r: f32, x: f32) -> f32 {
    -(r - (r * r - x * x).sqrt())
}
fn sphere60(x: f32, y: f32) -> f32 {
    sphere_r(60.0, x, y)
}
fn sphere100(x: f32, y: f32) -> f32 {
    sphere_r(100.0, x, y)
}
fn sphere150(x: f32, y: f32) -> f32 {
    sphere_r(150.0, x, y)
}
fn cylinder40(x: f32, _y: f32) -> f32 {
    cylinder_r(40.0, x)
}
/// Axis at 30 degrees to y.
fn cylinder80(x: f32, y: f32) -> f32 {
    cylinder_r(80.0, 0.866 * x - 0.5 * y)
}
/// A dome with a ridge (Gaussian, sigma 5 mm, 0.15 mm high) running through the site.
fn ridge(x: f32, y: f32) -> f32 {
    -0.004 * (x * x + y * y) + 0.15 * (-(x - 1.5).powi(2) / 50.0).exp()
}
/// A dome with a bump (0.2 mm, sigma 4 mm) beside the site.
fn bump(x: f32, y: f32) -> f32 {
    -0.002 * (x * x + y * y) + 0.2 * (-((x - 8.0).powi(2) + (y - 3.0).powi(2)) / 32.0).exp()
}

fn surface_normal(f: &dyn Fn(f32, f32) -> f32, x: f32, y: f32) -> Vec3 {
    let e = 0.01;
    Vec3::new(-(f(x + e, y) - f(x - e, y)) / (2.0 * e), -(f(x, y + e) - f(x, y - e)) / (2.0 * e), 1.0).normalize()
}

/// Flatness ratio of `pts` against the surface `f` at the same (x, y): a quadric fitted to each,
/// <H_pts, H_f> / <H_f, H_f> (1: the curvature is continued, 0: flat).
fn flatness_ratio(pts: &[Vec3], f: &dyn Fn(f32, f32) -> f32) -> f64 {
    let a: Vec<(f64, f64, f64)> = pts.iter().map(|p| (p.x as f64, p.y as f64, p.z as f64)).collect();
    let b: Vec<(f64, f64, f64)> = pts.iter().map(|p| (p.x as f64, p.y as f64, f(p.x, p.y) as f64)).collect();
    let keep = vec![true; a.len()];
    let qa = Quadric::fit_once_n::<6>(&a, &keep).unwrap().0;
    let qb = Quadric::fit_once_n::<6>(&b, &keep).unwrap().0;
    let h = |c: &[f64; 11]| [2.0 * c[3], c[4], c[4], 2.0 * c[5]];
    let (ha, hb) = (h(&qa), h(&qb));
    ha.iter().zip(&hb).map(|(x, y)| x * y).sum::<f64>() / hb.iter().map(|y| y * y).sum::<f64>()
}

fn site_at_origin() -> Marker {
    Marker { id: "S".into(), center: Vec3::ZERO, normal: Vec3::Z, scan: None, source: MarkerSource::List, radius_mm: 3.0, score: 0.0 }
}

#[test]
fn marker_fill_continues_the_curvature_of_spheres_cylinders_ridges_and_bumps() {
    // (Surface, worst height error, flatness ratio range.) The bump beside the site is not
    // biharmonic: its thin-plate continuation is close, not exact (the ring quadric alone is 0.08 mm
    // off).
    let cases: [(&str, Surface, f32, (f64, f64)); 7] = [
        ("sphere R60", sphere60, 0.01, (0.95, 1.05)),
        ("sphere R100", sphere100, 0.01, (0.95, 1.05)),
        ("sphere R150", sphere150, 0.01, (0.95, 1.05)),
        ("cylinder R40", cylinder40, 0.01, (0.95, 1.05)),
        ("cylinder R80", cylinder80, 0.01, (0.95, 1.05)),
        ("ridge", ridge, 0.015, (0.9, 1.1)),
        ("bump", bump, 0.025, (0.75, 1.25)),
    ];
    let mut failed = Vec::new();
    for (name, f, tol, fr_ok) in cases {
        let pts = sheet_with_sticker(f, (0.0, 0.0));
        let out = remove_markers(&pts, &[site_at_origin()], &MarkerConfig::default(), None);
        assert!(out.outcomes[0].fill.starts_with("quadric"), "{name}: {:?}", out.outcomes[0]);
        let fill: Vec<Vec3> = out.samples.iter().filter(|p| p.kind == PointKind::MarkerFill).map(|p| p.position).collect();
        assert!(fill.len() > 1000, "{name}: {} fill points", fill.len());
        let worst = fill.iter().map(|p| (p.z - f(p.x, p.y)).abs()).fold(0f32, f32::max);
        let inner: Vec<Vec3> = fill.iter().copied().filter(|p| p.x.hypot(p.y) < 6.0).collect();
        let fr = flatness_ratio(&inner, &f);
        eprintln!("{name}: fill worst {worst:.4} mm, flatness ratio {fr:.3}");
        if worst >= tol || !(fr_ok.0..fr_ok.1).contains(&fr) {
            failed.push(format!("{name}: fill {worst} mm off the surface, flatness ratio {fr}"));
        }
    }
    assert!(failed.is_empty(), "{failed:#?}");
}

/// A triangulated height field of `f` over [-20, 20]² (0.4 mm grid); inside radius `rc` of the
/// origin the heights are those of a flat disc (the plane through the circle r = rc), as a fill
/// that ignores the curvature leaves them, meeting the surface at the cut over a ramp
/// ((r / rc)^8 of the gap; continuous, as the solve leaves it).
fn height_mesh_with_flat_disc(f: &dyn Fn(f32, f32) -> f32, rc: f32) -> Mesh {
    let (n, s) = (101usize, 0.4f32);
    let half = (n / 2) as f32;
    // Plane through the circle: least squares over 360 points of it.
    let ring: Vec<(f64, f64, f64)> = (0..360)
        .map(|k| {
            let t = k as f32 / 360.0 * std::f32::consts::TAU;
            let (x, y) = (rc * t.cos(), rc * t.sin());
            (x as f64, y as f64, f(x, y) as f64)
        })
        .collect();
    let m = ring.len() as f64;
    let (sx, sy, sz) = ring.iter().fold((0.0, 0.0, 0.0), |a, p| (a.0 + p.0 * p.0, a.1 + p.1 * p.1, a.2 + p.2));
    let (bx, by) = ring.iter().fold((0.0, 0.0), |a, p| (a.0 + p.0 * p.2, a.1 + p.1 * p.2));
    let plane = |x: f32, y: f32| (sz / m + bx / sx * x as f64 + by / sy * y as f64) as f32;
    let mut verts = Vec::new();
    for j in 0..n {
        for i in 0..n {
            let (x, y) = ((i as f32 - half) * s, (j as f32 - half) * s);
            let r = x.hypot(y);
            let z = if r < rc {
                let (bx, by) = (x / r.max(1e-6) * rc, y / r.max(1e-6) * rc);
                plane(x, y) + (f(bx, by) - plane(bx, by)) * (r / rc).powi(8)
            } else {
                f(x, y)
            };
            verts.push(scancraft_core::Point3D { position: [x, y, z], normal: [0.0, 0.0, 1.0], color: ColorRgba::WHITE, confidence: 1.0 });
        }
    }
    let mut tris = Vec::new();
    for j in 0..n - 1 {
        for i in 0..n - 1 {
            let a = (j * n + i) as u32;
            tris.push(Triangle::new(a, a + 1, a + n as u32 + 1));
            tris.push(Triangle::new(a, a + n as u32 + 1, a + n as u32));
        }
    }
    let mut mesh = Mesh::from_geometry(verts, tris);
    mesh.recompute_normals();
    mesh
}

/// Over the faces of `mesh` on the front face whose centroid lies within `r0 .. r1` of the z
/// axis: the worst height error of their vertices against `f`, and the 99th percentile of the
/// angle between the face normal and the surface normal at the centroid (mrad).
fn site_errors(mesh: &Mesh, f: &dyn Fn(f32, f32) -> f32, r0: f32, r1: f32) -> (f32, f32) {
    let p = |i: u32| Vec3::from_array(mesh.vertices[i as usize].position);
    let mut worst = 0f32;
    let mut ang = Vec::new();
    for t in &mesh.triangles {
        let [a, b, c] = t.indices.map(p);
        let g = (a + b + c) / 3.0;
        let r = g.x.hypot(g.y);
        if r < r0 || r >= r1 || g.z < f(g.x, g.y) - 1.5 {
            continue;
        }
        for v in [a, b, c] {
            worst = worst.max((v.z - f(v.x, v.y)).abs());
        }
        let nt = surface_normal(f, g.x, g.y);
        let nf = (b - a).cross(c - a).normalize();
        if nf.dot(nt) < 0.0 {
            continue;
        }
        ang.push(nf.angle_between(nt) * 1000.0);
    }
    if ang.is_empty() {
        return (f32::INFINITY, f32::INFINITY);
    }
    ang.sort_by(|a, b| a.total_cmp(b));
    (worst, pct(&ang, 0.99))
}

/// The ring a slope step at the cut (r = 6.5) leaves: the 99th percentile normal error of the faces
/// across the cut (5 .. 8 mm) over that of the faces further out (9 .. 12 mm, the mesh's own).
fn kink_mrad(mesh: &Mesh, f: &dyn Fn(f32, f32) -> f32) -> f32 {
    site_errors(mesh, f, 5.0, 8.0).1 - site_errors(mesh, f, 9.0, 12.0).1
}

#[test]
fn faired_marker_site_continues_the_surface_without_a_kink() {
    // A mesh whose fill is a flat disc (how the depressions on the Revo part look under a grazing
    // light): the fairing puts it back on the surface, with no slope step at the cut.
    // (Surface, worst height error, flatness ratio range, normal error at the cut in mrad.)
    let cases: [(&str, Surface, f32, (f64, f64), f32); 4] = [
        ("sphere R60", sphere60, 0.01, (0.95, 1.05), 3.0),
        ("cylinder R40", cylinder40, 0.01, (0.95, 1.05), 3.0),
        ("ridge", ridge, 0.015, (0.9, 1.1), 3.0),
        ("bump", bump, 0.025, (0.75, 1.25), 6.0),
    ];
    let mut failed = Vec::new();
    for (name, f, tol, fr_ok, kink_max) in cases {
        let mut mesh = height_mesh_with_flat_disc(&f, 6.5);
        let (flat, _) = site_errors(&mesh, &f, 0.0, 6.4);
        let out = fair_marker_sites(&mut mesh, &[site_at_origin()], &MarkerConfig::default());
        assert_eq!(out[0].status, "faired", "{name}: {:?}", out[0]);
        let (worst, _) = site_errors(&mesh, &f, 0.0, 6.4);
        let kink = kink_mrad(&mesh, &f);
        let inner: Vec<Vec3> = mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).filter(|p| p.x.hypot(p.y) < 6.0).collect();
        let fr = flatness_ratio(&inner, &f);
        eprintln!("{name}: flat disc {flat:.3} mm -> faired worst {worst:.4} mm, normal error p99 at the cut {kink:.1} mrad over the mesh's own, flatness ratio {fr:.3}");
        if worst >= tol || kink >= kink_max || !(fr_ok.0..fr_ok.1).contains(&fr) {
            failed.push(format!("{name}: faired patch {worst} mm off the surface, normals {kink} mrad off at the cut, flatness ratio {fr}"));
        }
    }
    assert!(failed.is_empty(), "{failed:#?}");
}

/// A curved plate: the front face `f` (scan 1, with a sticker 0.4 mm proud, r 5.5 mm, at the
/// origin) over r < 20 mm and the back face 3 mm behind (scan 2).
fn plate_with_sticker(f: Surface) -> Vec<SolidPoint> {
    let mut pts = sheet_with_sticker(f, (0.0, 0.0));
    let s = 0.35;
    for i in -57..=57 {
        for j in -57..=57 {
            let (x, y) = (i as f32 * s + 0.17, j as f32 * s + 0.11);
            if x.hypot(y) > 20.0 {
                continue;
            }
            pts.push(SolidPoint { position: Vec3::new(x, y, f(x, y) - WALL), normal: -surface_normal(&f, x, y), scan: 2 });
        }
    }
    pts
}

#[test]
fn make_solid_fills_a_marker_site_with_the_surface_curvature() {
    let mut failed = Vec::new();
    for (name, f, tol, fr_ok) in [("sphere R60", sphere60 as Surface, 0.015f32, (0.9, 1.1)), ("ridge", ridge as Surface, 0.02, (0.9, 1.1)), ("bump", bump as Surface, 0.03, (0.75, 1.25))] {
        let pts = plate_with_sticker(f);
        // The fill and fairing on their own (the projection onto the data sharpens the mesh round
        // the site, which this relative kink measure would count against the site:
        // `tests_openings::projection_onto_the_data_leaves_marker_sites_as_good`).
        let res = build_solid(&pts, &[site_at_origin()], &SolidConfig { cell_mm: 0.4, detect: None, project_detail: 0.0, ..Default::default() });
        let o = &res.report.marker_outcomes[0];
        assert!(o.fill.starts_with("quadric") && o.fair.as_ref().is_some_and(|f| f.status == "faired"), "{name}: {o:?}");
        let (worst, _) = site_errors(&res.mesh, &f, 0.0, 6.4);
        let kink = kink_mrad(&res.mesh, &f);
        let (around, _) = site_errors(&res.mesh, &f, 8.0, 12.0);
        let inner: Vec<Vec3> = res.mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).filter(|p| p.x.hypot(p.y) < 6.0 && p.z > f(p.x, p.y) - 1.5).collect();
        let fr = flatness_ratio(&inner, &f);
        eprintln!("{name}: solid inside the cut worst {worst:.4} mm (around it {around:.4}), normal error p99 at the cut {kink:.1} mrad over the mesh's own, flatness ratio {fr:.3}");
        if worst >= tol.max(around + 0.005) || kink >= 4.0 || !(fr_ok.0..fr_ok.1).contains(&fr) {
            failed.push(format!("{name}: site {worst} mm off the surface (around it {around}), normals {kink} mrad off at the cut, flatness ratio {fr}"));
        }
    }
    assert!(failed.is_empty(), "{failed:#?}");
}

#[test]
fn projection_onto_the_data_leaves_marker_sites_as_good() {
    // Make Solid puts its measured vertices back onto the data after the smoothing where the
    // solve is off it by more than the data's noise (`SolidConfig::project_detail`), up to each
    // marker site's cut. Round a filled site that must not cost accuracy: the fill inside the cut
    // and the mesh further out may not get worse than with the projection off, nor the faces
    // across the cut (where the projected ring meets the faired fill) by more than 1 mrad unless
    // they stay below the 20 mrad the unprojected mesh has round the sphere's site.
    for (name, f) in [("sphere R60", sphere60 as Surface), ("ridge", ridge as Surface), ("bump", bump as Surface)] {
        let pts = plate_with_sticker(f);
        let run = |project_detail: f32| build_solid(&pts, &[site_at_origin()], &SolidConfig { cell_mm: 0.4, detect: None, project_detail, ..Default::default() });
        let (off, on) = (run(0.0), run(SolidConfig::default().project_detail));
        assert!(on.report.projected_vertices > 0 && off.report.projected_vertices == 0, "{name}: projection did not run as set");
        let (inner_off, _) = site_errors(&off.mesh, &f, 0.0, 6.4);
        let (inner_on, _) = site_errors(&on.mesh, &f, 0.0, 6.4);
        let (_, cut_off) = site_errors(&off.mesh, &f, 5.0, 8.0);
        let (_, cut_on) = site_errors(&on.mesh, &f, 5.0, 8.0);
        let (_, far_off) = site_errors(&off.mesh, &f, 9.0, 12.0);
        let (_, far_on) = site_errors(&on.mesh, &f, 9.0, 12.0);
        eprintln!("{name}: fill worst {inner_off:.4} -> {inner_on:.4} mm; normal error p99 across the cut {cut_off:.1} -> {cut_on:.1} mrad, further out {far_off:.1} -> {far_on:.1}");
        assert!(inner_on <= inner_off + 0.002, "{name}: fill {inner_off} -> {inner_on} mm");
        assert!(far_on <= far_off + 0.5, "{name}: faces further out {far_off} -> {far_on} mrad");
        assert!(cut_on <= cut_off + 1.0 || cut_on < 20.0, "{name}: faces across the cut {cut_off} -> {cut_on} mrad");
    }
}

#[test]
fn sticker_hanging_over_the_rim_gives_no_bulge_past_it() {
    // The sheet (a dome, R 100 mm) ends at a straight rim x = 0 with a side face going down; a
    // sticker centred 1 mm in from the rim hangs 3.5 mm over it (the Revo part's S1-M36). The fill
    // must end at the rim, not carry the sheet out under the overhanging sticker.
    let s = 0.35;
    let mut pts = Vec::new();
    for i in -57..=57 {
        for j in -57..=57 {
            let (x, y) = (i as f32 * s, j as f32 * s);
            let r = (x + 1.0).hypot(y);
            let lift = 0.4 * ((5.5 - r) / 0.5).clamp(0.0, 1.0);
            if (x > 0.0 && lift <= 0.0) || x.hypot(y) > 20.0 {
                continue;
            }
            pts.push(SolidPoint { position: Vec3::new(x, y, sphere100(x, y) + lift), normal: surface_normal(&sphere100, x, y), scan: 1 });
        }
        let y = i as f32 * s;
        for k in 1..=10 {
            pts.push(SolidPoint { position: Vec3::new(0.0, y, sphere100(0.0, y) - k as f32 * s), normal: Vec3::X, scan: 1 });
        }
    }
    let m = Marker { center: Vec3::new(-1.0, 0.0, sphere100(-1.0, 0.0)), ..site_at_origin() };
    let out = remove_markers(&pts, &[m], &MarkerConfig { widen_max_mm: 0.0, ..MarkerConfig::default() }, None);
    let o = &out.outcomes[0];
    assert!(o.fill.starts_with("quadric, partial") && o.fill_points > 100, "{o:?}");
    let past = out.samples.iter().filter(|p| p.kind == PointKind::MarkerFill && p.position.x > 0.45).count();
    let worst = out.samples.iter().filter(|p| p.kind == PointKind::MarkerFill).map(|p| (p.position.z - sphere100(p.position.x, p.position.y)).abs()).fold(0f32, f32::max);
    eprintln!("overhang: {past} fill points past the rim, fill worst {worst:.4} mm ({:?})", o.fill);
    assert_eq!(past, 0, "{past} fill points past the rim");
    assert!(worst < 0.02, "fill {worst} mm off the dome");
    let raised = out.samples.iter().filter(|p| p.kind == PointKind::Measured && p.position.z > sphere100(p.position.x, p.position.y) + 0.2).count();
    assert_eq!(raised, 0, "sticker points left");
}

#[test]
fn rim_roll_off_in_the_annulus_does_not_pull_the_fill_down() {
    // A dome (R 80 mm) rolling over a 2 mm radius edge 8 mm from the site (the roll-off starts at
    // x = 6, inside the annulus): the fill follows the dome, not a fit dragged down by the edge.
    let dome = |x: f32, y: f32| -(x * x + y * y) / 160.0;
    let s = 0.35;
    let (x0, re) = (6.0f32, 2.0f32);
    let mut pts = Vec::new();
    for j in -57..=57 {
        let y = j as f32 * s;
        for i in -57..=17 {
            let x = i as f32 * s;
            if x > x0 || x.hypot(y) > 20.0 {
                continue;
            }
            let lift = 0.4 * ((5.5 - x.hypot(y)) / 0.5).clamp(0.0, 1.0);
            pts.push(SolidPoint { position: Vec3::new(x, y, dome(x, y) + lift), normal: surface_normal(&dome, x, y), scan: 1 });
        }
        if y.abs() < 20.0 {
            for k in 1..=17 {
                let phi = k as f32 / 18.0 * std::f32::consts::FRAC_PI_2;
                let n = Vec3::new(phi.sin(), 0.0, phi.cos());
                let c = Vec3::new(x0, y, dome(x0, y) - re);
                pts.push(SolidPoint { position: c + n * re, normal: n, scan: 1 });
            }
            for k in 0..=12 {
                pts.push(SolidPoint { position: Vec3::new(x0 + re, y, dome(x0, y) - re - k as f32 * s), normal: Vec3::X, scan: 1 });
            }
        }
    }
    let out = remove_markers(&pts, &[site_at_origin()], &MarkerConfig { widen_max_mm: 0.0, ..MarkerConfig::default() }, None);
    let o = &out.outcomes[0];
    assert!(o.fill.starts_with("quadric") && o.fill_points > 500, "{o:?}");
    let fill: Vec<Vec3> = out.samples.iter().filter(|p| p.kind == PointKind::MarkerFill).map(|p| p.position).collect();
    let worst = fill.iter().filter(|p| p.x < x0 - 0.5).map(|p| (p.z - dome(p.x, p.y)).abs()).fold(0f32, f32::max);
    eprintln!("roll-off: fill worst {worst:.4} mm ({:?})", o.fill);
    assert!(worst < 0.02, "fill {worst} mm off the dome");
}


/// Gaussian-like noise of unit variance (sum of four hashed uniforms) at grid spot (i, j).
fn grid_noise(i: i32, j: i32, seed: i32) -> f32 {
    let u = |k: i32| ((((i as f64) * 12.9898 + (j as f64) * 78.233 + (k as f64) * 37.719).sin() * 43_758.545_3).fract()).abs() as f32;
    ((0..4).map(|m| u(seed * 4 + m)).sum::<f32>() - 2.0) * 3f32.sqrt()
}

/// A sheet z = `f(x, y)` sampled at 0.35 mm within 20 mm of the origin where `keep(x, y)`, facing +z,
/// with a sticker `lift` proud (r 5.5 mm, a 0.5 mm edge ramp) centred at (`cx`, 0); sticker points
/// are kept even where the sheet is not (a sticker hanging over a rim).
fn sheet_where(f: &dyn Fn(f32, f32) -> f32, keep: &dyn Fn(f32, f32) -> bool, lift: f32, cx: f32) -> Vec<SolidPoint> {
    let s = 0.35;
    let mut v = Vec::new();
    for i in -57..=57 {
        for j in -57..=57 {
            let (x, y) = (i as f32 * s, j as f32 * s);
            let l = lift * ((5.5 - (x - cx).hypot(y)) / 0.5).clamp(0.0, 1.0);
            if x.hypot(y) > 20.0 || (!keep(x, y) && l <= 0.0) {
                continue;
            }
            v.push(SolidPoint { position: Vec3::new(x, y, f(x, y) + l), normal: surface_normal(f, x, y), scan: 1 });
        }
    }
    v
}

fn fill_of(out: &MarkerRemoval) -> Vec<Vec3> {
    out.samples.iter().filter(|p| p.kind == PointKind::MarkerFill).map(|p| p.position).collect()
}

/// Mean height of the fill within 1.5 mm of the site's axis above `f`.
fn fill_centre(fill: &[Vec3], f: &dyn Fn(f32, f32) -> f32) -> f32 {
    let c: Vec<f32> = fill.iter().filter(|p| p.x.hypot(p.y) < 1.5).map(|p| p.z - f(p.x, p.y)).collect();
    c.iter().sum::<f32>() / c.len().max(1) as f32
}

#[test]
fn narrow_feature_beside_the_cut_puts_no_dent_into_the_fill() {
    // A dome with a narrow ridge (a rib foot, a bead) running past the cut 1.5-3 mm outside it,
    // through Make Solid's marker removal: the band's slope, continued over the cut, dug a dent of
    // 0.1-0.2 mm at the centre, where the surface is the plain dome.
    let mut failed = Vec::new();
    for (h, sig, x0, lim) in [(0.3f32, 1.5f32, 8.0f32, 0.05f32), (0.6, 1.5, 8.0, 0.05), (0.3, 1.0, 8.0, 0.05), (1.0, 2.0, 9.5, 0.1)] {
        let f = move |x: f32, y: f32| -(x * x + y * y) / 200.0 + h * (-(x - x0).powi(2) / (2.0 * sig * sig)).exp();
        let out = remove_markers(&sheet_with_sticker(f, (0.0, 0.0)), &[site_at_origin()], &MarkerConfig::default(), None);
        let fill = fill_of(&out);
        let dome = |x: f32, y: f32| -(x * x + y * y) / 200.0;
        let centre = fill_centre(&fill, &dome);
        // ... and the solid: the fairing meets the mesh round the cut, whose slope beside the
        // cut is the ridge's too.
        let mut pts = sheet_with_sticker(f, (0.0, 0.0));
        pts.extend(back_face_of(&f));
        let res = build_solid(&pts, &[site_at_origin()], &SolidConfig { cell_mm: 0.4, detect: None, ..Default::default() });
        let solid: Vec<Vec3> = res.mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).filter(|p| p.z > f(p.x, p.y) - 1.5).collect();
        let solid_centre = fill_centre(&solid, &dome);
        let fair = res.report.marker_outcomes[0].fair.as_ref().map(|f| f.status.clone());
        eprintln!("ridge h {h} sigma {sig} at {x0}: fill centre {centre:+.4} mm, solid {solid_centre:+.4} ({:?}, {fair:?})", out.outcomes[0].fill);
        if centre.abs() > lim || solid_centre.abs() > lim {
            failed.push(format!("ridge h {h} sigma {sig} at {x0}: fill centre {centre:+.3} mm, solid {solid_centre:+.3} mm off the dome"));
        }
    }
    assert!(failed.is_empty(), "{failed:#?}");
}

/// The back face (scan 2) of a plate whose front face is `f`, 3 mm behind it (see
/// [`plate_with_sticker`]).
fn back_face_of(f: &dyn Fn(f32, f32) -> f32) -> Vec<SolidPoint> {
    let s = 0.35;
    let mut pts = Vec::new();
    for i in -57..=57 {
        for j in -57..=57 {
            let (x, y) = (i as f32 * s + 0.17, j as f32 * s + 0.11);
            if x.hypot(y) <= 20.0 {
                pts.push(SolidPoint { position: Vec3::new(x, y, f(x, y) - WALL), normal: -surface_normal(f, x, y), scan: 2 });
            }
        }
    }
    pts
}

#[test]
fn marker_fill_on_small_balls_and_cylinders_follows_them() {
    // On a ball of R 15-30 mm a quadric fitted to the ring round the site misses the centre by about
    // r⁴/8R³ (+0.11 mm at R 15, +0.06 at R 20): a bump of the size of the flat spots on the Revo part.
    let mut failed = Vec::new();
    for (name, r, ball) in [("ball", 15.0f32, true), ("ball", 20.0, true), ("ball", 30.0, true), ("cylinder", 10.0, false), ("cylinder", 15.0, false)] {
        let f = move |x: f32, y: f32| if ball { sphere_r(r, x, y) } else { cylinder_r(r, x) + 0.0 * y };
        let keep = move |x: f32, y: f32| if ball { x * x + y * y < 0.8 * r * r } else { x.abs() < 0.9 * r };
        let pts = sheet_where(&f, &keep, 0.4, 0.0);
        let out = remove_markers(&pts, &[Marker { radius_mm: 3.0, ..site_at_origin() }], &MarkerConfig::default(), None);
        let fill = fill_of(&out);
        let worst = fill.iter().filter(|p| p.x.hypot(p.y) < 6.0).map(|p| (p.z - f(p.x, p.y)).abs()).fold(0f32, f32::max);
        let centre = fill_centre(&fill, &f);
        eprintln!("{name} R {r}: fill centre {centre:+.4}, worst within 6 mm {worst:.4} ({:?})", out.outcomes[0].fill);
        if !out.outcomes[0].fill.starts_with("quadric") || worst > 0.02 {
            failed.push(format!("{name} R {r}: fill {:?}, centre {centre:+.3}, worst {worst:.3} mm", out.outcomes[0].fill));
        }
    }
    assert!(failed.is_empty(), "{failed:#?}");
}

/// A dome (R 100 mm) ending at the straight rim x = 3.5 with a side face going down, a sticker at
/// the origin (a site covered in 6 of 8 sectors) and, optionally, one stray point 0.5 mm below
/// the sheet: the spots of the sheet inside the cut (x < 3) left with no sample within 0.5 mm.
fn empty_spots_round_a_stray(stray: Option<(f32, f32)>) -> (usize, MarkerOutcome) {
    let s = 0.35;
    let mut pts = sheet_where(&sphere100, &|x, _| x <= 3.5, 0.4, 0.0);
    pts.retain(|p| p.position.x <= 3.5);
    for i in -57..=57 {
        let y = i as f32 * s;
        for k in 1..=10 {
            pts.push(SolidPoint { position: Vec3::new(3.5, y, sphere100(3.5, y) - k as f32 * s), normal: Vec3::X, scan: 1 });
        }
    }
    if let Some((x, y)) = stray {
        pts.push(SolidPoint { position: Vec3::new(x, y, sphere100(x, y) - 0.5), normal: Vec3::Z, scan: 1 });
    }
    let out = remove_markers(&pts, &[site_at_origin()], &MarkerConfig { widen_max_mm: 0.0, ..MarkerConfig::default() }, None);
    let mut empty = 0;
    for i in -20..=10 {
        for j in -20..=20 {
            let (x, y) = (i as f32 * 0.35, j as f32 * 0.35);
            if x.hypot(y) > 6.3 || x > 3.0 {
                continue;
            }
            let near = out.samples.iter().any(|p| (p.position.x - x).hypot(p.position.y - y) < 0.5 && (p.position.z - sphere100(x, y)).abs() < 0.3);
            empty += (!near) as usize;
        }
    }
    (empty, out.outcomes[0].clone())
}

#[test]
fn one_stray_below_the_sheet_leaves_no_wedge_unfilled_at_a_rim_site() {
    // One point below the sheet in the cut of a site at a rim (a laser-line stray): the rule that
    // keeps the patch from reaching behind a rim's side face cast its shadow from the stray out to
    // the edge of the cut, a wedge of the sheet with no points and no fill (33 spots).
    let mut failed = Vec::new();
    for stray in [None, Some((-1.5f32, 3.0f32)), Some((-4.0, -2.0)), Some((0.0, 4.5))] {
        let (empty, o) = empty_spots_round_a_stray(stray);
        eprintln!("stray {stray:?}: {empty} empty spots ({:?}, {} fill points)", o.fill, o.fill_points);
        if !o.fill.starts_with("quadric, partial") || empty > 2 {
            failed.push(format!("stray {stray:?}: {empty} empty spots on the sheet in the cut ({:?})", o.fill));
        }
    }
    assert!(failed.is_empty(), "{failed:#?}");
}

#[test]
fn sticker_over_a_rim_without_a_side_face_gives_no_bulge_past_it() {
    // As `sticker_hanging_over_the_rim_gives_no_bulge_past_it`, but the scan has no side face
    // under the overhang (the Revo part's S1-M36), with the sticker's edge ramp, and thin stickers
    // (0.1-0.15 mm) whose points lie within 0.15 mm of the sheet: those points widened the hull of
    // the sheet out to the sticker's edge, and 422 fill points went past the rim.
    let mut failed = Vec::new();
    for lift in [0.4f32, 0.15, 0.1] {
        let pts = sheet_where(&sphere100, &|x, _| x <= 0.0, lift, -1.0);
        let m = Marker { center: Vec3::new(-1.0, 0.0, sphere100(-1.0, 0.0)), ..site_at_origin() };
        let out = remove_markers(&pts, &[m], &MarkerConfig { widen_max_mm: 0.0, ..MarkerConfig::default() }, None);
        let fill = fill_of(&out);
        let past = fill.iter().filter(|p| p.x > 0.45).count();
        let worst = fill.iter().map(|p| (p.z - sphere100(p.x, p.y)).abs()).fold(0f32, f32::max);
        let raised = out.samples.iter().filter(|p| p.kind == PointKind::Measured && p.position.z > sphere100(p.position.x, p.position.y) + 0.5 * lift).count();
        eprintln!("lift {lift}: {} fill points, {past} past the rim, worst {worst:.4} mm, {raised} sticker points left ({:?})", fill.len(), out.outcomes[0].fill);
        if past > 0 || fill.len() < 100 || worst > 0.02 || raised > 0 {
            failed.push(format!("lift {lift}: {past} fill points past the rim ({} in all), worst {worst:.3}, {raised} sticker points left", fill.len()));
        }
    }
    assert!(failed.is_empty(), "{failed:#?}");
}

/// The test shell's outer cap (R 30 mm, scan 1, 0.45 mm) with a sticker (r 4.5 mm, 0.4 mm proud)
/// at `disc` whose ring 6-14 mm round it is disturbed by `ring`, and the inner cap 3 mm in (scan 2).
fn shell_with_disturbed_ring(disc: Vec3, ring: &dyn Fn(&mut SolidPoint, usize)) -> Vec<SolidPoint> {
    let mut pts = Vec::new();
    for (k, mut p) in cap(R_OUT, 0.45, true, 1).into_iter().enumerate() {
        let d = p.position / R_OUT;
        let a = d.angle_between(disc) * R_OUT;
        if a < 4.5 {
            p.position = d * (R_OUT + 0.4);
        }
        if (6.0..14.0).contains(&a) {
            ring(&mut p, k);
        }
        pts.push(p);
    }
    pts.extend(cap(R_OUT - WALL, 0.45, false, 2));
    pts
}

/// Height of the solid's outer face above the sphere within 4 mm of `disc`: mean and largest.
fn solid_height_at(mesh: &Mesh, disc: Vec3) -> (f32, f32) {
    let e: Vec<f32> = mesh
        .vertices
        .iter()
        .map(|v| Vec3::from_array(v.position))
        .filter(|p| p.length() > R_OUT - WALL / 2.0 && p.normalize().angle_between(disc) * R_OUT < 4.0)
        .map(|p| p.length() - R_OUT)
        .collect();
    (e.iter().sum::<f32>() / e.len().max(1) as f32, e.iter().copied().fold(f32::MIN, f32::max))
}

#[test]
fn a_sticker_on_a_rough_ring_ends_flat_in_the_solid() {
    // A ring too rough for the infill (noise, or normals the facing test rejects) keeps the sticker
    // in the cloud; the fairing of the mesh then flattens it, as it did before the fairing went onto
    // the fill surfaces (where a kept site has none, and the sticker stayed 0.33 mm proud). A ring
    // just smooth enough for the infill (0.3-0.4 mm noise) is cut and filled.
    let disc = dir(30.0, 200.0);
    let noise = |amt: f32| {
        move |p: &mut SolidPoint, k: usize| {
            let d = p.position / R_OUT;
            p.position = d * (R_OUT + amt * grid_noise(k as i32, 7, 3));
        }
    };
    let tilt = |p: &mut SolidPoint, k: usize| {
        let d = p.normal;
        let t = d.any_orthonormal_vector();
        let phi = 2.0 * PI * ((k as f32 * 0.618_034).fract());
        let a = 30f32.to_radians();
        p.normal = (d * a.cos() + (t * phi.cos() + d.cross(t) * phi.sin()) * a.sin()).normalize();
    };
    let mut failed = Vec::new();
    for (name, pts) in [
        ("noise 0.3 mm", shell_with_disturbed_ring(disc, &noise(0.3))),
        ("noise 0.4 mm", shell_with_disturbed_ring(disc, &noise(0.4))),
        ("noise 0.5 mm", shell_with_disturbed_ring(disc, &noise(0.5))),
        ("noise 0.6 mm", shell_with_disturbed_ring(disc, &noise(0.6))),
        ("normals 30 deg", shell_with_disturbed_ring(disc, &tilt)),
    ] {
        let m = Marker { id: "K".into(), center: disc * R_OUT, normal: disc, scan: Some(1), source: MarkerSource::List, radius_mm: 0.0, score: 0.0 };
        let res = build_solid(&pts, &[m], &SolidConfig { cell_mm: 0.5, detect: None, ..Default::default() });
        let o = &res.report.marker_outcomes[0];
        let (mean, max) = solid_height_at(&res.mesh, disc);
        eprintln!("{name}: {:?} / {:?}: solid at the sticker mean {mean:+.3}, largest {max:+.3} mm", o.fill, o.fair.as_ref().map(|f| f.status.as_str()));
        if mean > 0.15 {
            failed.push(format!("{name}: {:?} / {:?}: the sticker stands {mean:+.3} mm proud in the solid", o.fill, o.fair.as_ref().map(|f| f.status.as_str())));
        }
    }
    assert!(failed.is_empty(), "{failed:#?}");
}

#[test]
fn a_site_left_to_the_solve_is_faired_in_the_solid() {
    // `quadric_fill: false` (M1): the site is cut and left to the solve, with no fill surface; the
    // fairing then puts the mesh onto a fit of the mesh annulus.
    let pts = plate_with_sticker(sphere60);
    let cfg = SolidConfig { cell_mm: 0.4, detect: None, markers: MarkerConfig { quadric_fill: false, ..MarkerConfig::default() }, ..Default::default() };
    let res = build_solid(&pts, &[site_at_origin()], &cfg);
    let o = &res.report.marker_outcomes[0];
    let (worst, _) = site_errors(&res.mesh, &sphere60, 0.0, 6.4);
    eprintln!("M1 site: {:?} / {:?}, worst inside the cut {worst:.4} mm", o.fill, o.fair);
    assert!(o.fair.as_ref().is_some_and(|f| f.status == "faired"), "{o:?}");
    assert!(worst < 0.035, "site {worst} mm off the sphere");
}

/// The triangulated height field of `f` over [-20, 20]² (0.4 mm grid) with smooth noise of
/// amplitude `rough` (mm) beyond 6.5 mm from the origin.
fn height_mesh_rough_ring(f: &dyn Fn(f32, f32) -> f32, rough: f32) -> Mesh {
    let (n, s) = (101usize, 0.4f32);
    let half = (n / 2) as f32;
    let mut verts = Vec::new();
    for j in 0..n {
        for i in 0..n {
            let (x, y) = ((i as f32 - half) * s, (j as f32 - half) * s);
            let z = f(x, y) + if x.hypot(y) > 6.5 { rough * (1.3 * x).sin() * (1.1 * y).cos() } else { 0.0 };
            verts.push(scancraft_core::Point3D { position: [x, y, z], normal: [0.0, 0.0, 1.0], color: ColorRgba::WHITE, confidence: 1.0 });
        }
    }
    let mut tris = Vec::new();
    for j in 0..n - 1 {
        for i in 0..n - 1 {
            let a = (j * n + i) as u32;
            tris.push(Triangle::new(a, a + 1, a + n as u32 + 1));
            tris.push(Triangle::new(a, a + n as u32 + 1, a + n as u32));
        }
    }
    let mut mesh = Mesh::from_geometry(verts, tris);
    mesh.recompute_normals();
    mesh
}

#[test]
fn fairing_onto_a_fill_surface_checks_the_mesh_ring_and_reports_it() {
    // The fairing onto the fill surfaces skipped the quality check of the mesh round the cut: rim
    // sites with a rough mesh ring (Revo S1-M4 0.115 mm, M36 0.161 mm) were faired and their rolled
    // edges folded, and every site reported a ring RMS of 0.
    let pts = sheet_with_sticker(sphere60, (0.0, 0.0));
    let rem = remove_markers(&pts, &[site_at_origin()], &MarkerConfig::default(), None);
    assert!(rem.outcomes[0].surface.is_some(), "{:?}", rem.outcomes[0]);
    let mut smooth = height_mesh_rough_ring(&sphere60, 0.0);
    let ok = fair_marker_sites_on_fills(&mut smooth, &rem.sites, &rem.outcomes, &MarkerConfig::default());
    eprintln!("smooth ring: {:?}", ok[0]);
    assert_eq!(ok[0].status, "faired", "{:?}", ok[0]);
    assert!(ok[0].ring_rms_mm > 0.0 && ok[0].ring_rms_mm < 0.01, "{:?}", ok[0]);
    let mut rough = height_mesh_rough_ring(&sphere60, 0.25);
    let before: Vec<[f32; 3]> = rough.vertices.iter().map(|v| v.position).collect();
    let refused = fair_marker_sites_on_fills(&mut rough, &rem.sites, &rem.outcomes, &MarkerConfig::default());
    eprintln!("rough ring: {:?}", refused[0]);
    assert_ne!(refused[0].status, "faired", "{:?}", refused[0]);
    assert!(refused[0].ring_rms_mm > 0.1, "{:?}", refused[0]);
    assert!(rough.vertices.iter().zip(&before).all(|(v, b)| v.position == *b), "a refused site moved vertices");
}

#[test]
fn fairing_at_a_rim_site_does_not_carry_the_rolled_edge_into_the_cut() {
    // A dome (R 80 mm) that rolls over a 6 mm radius edge from x = 6.5 (the cut's edge) and ends at
    // x = 9.5, the mesh inside the cut a flat disc. The band round the cut holds the start of the
    // rolled edge, up to 0.4 mm below the sheet (the Revo part's S1-M1): carried into the cut by the
    // fairing it sank the whole patch, a round dent on the dome (0.1 mm at S1-M1).
    let (x0, re) = (6.5f32, 6.0f32);
    let dome = |x: f32, y: f32| -(x * x + y * y) / 160.0;
    let f = move |x: f32, y: f32| dome(x, y) - if x > x0 { re - (re * re - (x - x0).min(re).powi(2)).sqrt() } else { 0.0 };
    // The fill surface from the scan points (the sheet beyond the roll-off start).
    let pts: Vec<SolidPoint> = sheet_with_sticker(f, (0.0, 0.0)).into_iter().filter(|p| p.position.x <= x0 + 3.0).collect();
    let rem = remove_markers(&pts, &[site_at_origin()], &MarkerConfig { widen_max_mm: 0.0, ..MarkerConfig::default() }, None);
    assert!(rem.outcomes[0].surface.is_some(), "{:?}", rem.outcomes[0]);
    let mut mesh = height_mesh_with_flat_disc(&f, 6.5);
    let keep: Vec<bool> = mesh.vertices.iter().map(|v| v.position[0] <= x0 + 3.0).collect();
    let tris: Vec<Triangle> = mesh.triangles.iter().copied().filter(|t| t.indices.iter().all(|&i| keep[i as usize])).collect();
    mesh = Mesh::from_geometry(mesh.vertices.clone(), tris);
    mesh.recompute_normals();
    let fair = fair_marker_sites_on_fills(&mut mesh, &rem.sites, &rem.outcomes, &MarkerConfig::default());
    let centre: Vec<f32> = mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).filter(|p| p.x.hypot(p.y) < 1.5).map(|p| p.z - dome(p.x, p.y)).collect();
    let centre = centre.iter().sum::<f32>() / centre.len() as f32;
    eprintln!("rim site: {:?} / {:?}: faired centre {centre:+.4} mm off the dome", rem.outcomes[0].fill, fair[0]);
    assert_eq!(fair[0].status, "faired", "{:?}", fair[0]);
    assert!(centre.abs() < 0.01, "the faired patch sits {centre:+.3} mm off the dome");
}

/// Largest angle (degrees) between the normals of two faces sharing an edge, over the faces whose
/// centroid lies within `r` of the z axis.
fn worst_dihedral(mesh: &Mesh, r: f32) -> f32 {
    let p = |i: u32| Vec3::from_array(mesh.vertices[i as usize].position);
    let mut by_edge: std::collections::HashMap<(u32, u32), Vec<Vec3>> = std::collections::HashMap::new();
    for t in &mesh.triangles {
        let [a, b, c] = t.indices;
        let g = (p(a) + p(b) + p(c)) / 3.0;
        if g.x.hypot(g.y) >= r {
            continue;
        }
        let n = (p(b) - p(a)).cross(p(c) - p(a)).normalize();
        for (x, y) in [(a, b), (b, c), (c, a)] {
            by_edge.entry((x.min(y), x.max(y))).or_default().push(n);
        }
    }
    by_edge.values().filter(|v| v.len() == 2).map(|v| v[0].angle_between(v[1]).to_degrees()).fold(0f32, f32::max)
}

#[test]
fn fairing_at_a_rim_site_does_not_fold_the_rolled_edge_inside_the_cut() {
    // A dome rolling over a 3 mm radius edge from x = 5, inside the cut (the Revo part's S1-M1 and
    // M4, where the rim runs through the cut), the mesh inside the cut a flat disc. Vertices on the
    // start of the rolled edge that passed the hard limits (within 0.8 mm and 25° of the target)
    // were moved onto the sheet in full while their neighbours further down stayed: the edge
    // folded (dihedrals of 100° and more on the Revo part).
    let (x0, re, end) = (5.0f32, 3.0f32, 7.4f32);
    let dome = |x: f32, y: f32| -(x * x + y * y) / 160.0;
    let f = move |x: f32, y: f32| dome(x, y) - if x > x0 { re - (re * re - (x - x0).min(re).powi(2)).sqrt() } else { 0.0 };
    let pts: Vec<SolidPoint> = sheet_with_sticker(f, (0.0, 0.0)).into_iter().filter(|p| p.position.x <= end).collect();
    let rem = remove_markers(&pts, &[site_at_origin()], &MarkerConfig { widen_max_mm: 0.0, ..MarkerConfig::default() }, None);
    assert!(rem.outcomes[0].surface.is_some(), "{:?}", rem.outcomes[0]);
    let cut_off = |mut mesh: Mesh| {
        let keep: Vec<bool> = mesh.vertices.iter().map(|v| v.position[0] <= end).collect();
        let tris: Vec<Triangle> = mesh.triangles.iter().copied().filter(|t| t.indices.iter().all(|&i| keep[i as usize])).collect();
        mesh = Mesh::from_geometry(mesh.vertices.clone(), tris);
        mesh.recompute_normals();
        mesh
    };
    let truth = worst_dihedral(&cut_off(height_mesh_with_flat_disc(&f, 0.0)), 6.5);
    let mut mesh = cut_off(height_mesh_with_flat_disc(&f, 6.5));
    let before = worst_dihedral(&mesh, 6.5);
    let fair = fair_marker_sites_on_fills(&mut mesh, &rem.sites, &rem.outcomes, &MarkerConfig::default());
    let after = worst_dihedral(&mesh, 6.5);
    eprintln!("rolled edge in the cut: {:?} / {:?}: worst dihedral inside the cut {after:.1} deg (before {before:.1}, the surface's own {truth:.1})", rem.outcomes[0].fill, fair[0]);
    assert!(after < truth + 8.0, "fairing folded the rolled edge: dihedral {after:.1} deg (surface {truth:.1})");
}

/// A full sphere of radius `r` (Fibonacci lattice, `spacing` mm apart) with a sticker's disc, 0.4 mm
/// proud and flat to 4.3 mm, in direction `axis`; returns the points, the sticker as a marker (as
/// listed: its centre on the sphere) and the number of points that make up the disc.
fn ball_with_sticker(r: f32, spacing: f32, axis: Vec3) -> (Vec<SolidPoint>, Marker) {
    let n = (4.0 * PI * r * r / (spacing * spacing)) as usize;
    let golden = PI * (3.0 - 5f32.sqrt());
    let mut v = Vec::new();
    for i in 0..n {
        let y = 1.0 - 2.0 * (i as f32 + 0.5) / n as f32;
        let rad = (1.0 - y * y).sqrt();
        let th = golden * i as f32;
        let d = Vec3::new(rad * th.cos(), y, rad * th.sin());
        let arc = d.angle_between(axis) * r;
        let lift = if arc < 4.3 { 0.4 } else if arc < 5.6 { 0.4 * (5.6 - arc) / 1.3 } else { 0.0 };
        v.push(SolidPoint { position: d * (r + lift), normal: d, scan: 1 });
    }
    let marker = Marker { id: "M".into(), center: axis * r, normal: axis, scan: Some(1), source: MarkerSource::List, radius_mm: 3.0, score: 0.0 };
    (v, marker)
}

#[test]
fn a_sticker_on_a_15_mm_ball_is_filled_on_the_sphere() {
    // The sheet falls away 1.5 mm at the cut's edge (6.5 mm) and 6.6 mm at the end of the annulus
    // (12.5 mm): windows taken round the tangent plane lost the annulus.
    let axis = dir(40.0, 20.0);
    let (pts, m) = ball_with_sticker(15.0, 0.5, axis);
    let res = remove_markers(&pts, &[m], &MarkerConfig::default(), None);
    let o = &res.outcomes[0];
    assert!(o.fill.starts_with("quadric"), "{o:?}");
    let fill: Vec<Vec3> = res.samples.iter().filter(|s| s.kind == PointKind::MarkerFill).map(|s| s.position).collect();
    assert!(fill.len() > 400, "fill points {}", fill.len());
    let worst = fill.iter().map(|p| (p.length() - 15.0).abs()).fold(0f32, f32::max);
    assert!(worst < 0.03, "the fill leaves the sphere by {worst} mm ({o:?})");
    // The disc is gone: nothing measured stands 0.2 mm off the sphere within the cut.
    let left = res.samples.iter().filter(|s| s.kind == PointKind::Measured && (s.position.length() - 15.0) > 0.2).count();
    assert_eq!(left, 0, "{left} sticker points left");
}

#[test]
fn the_coarse_sheet_follows_a_ball_and_is_flat_on_a_plate() {
    let axis = dir(40.0, 20.0);
    let (pts, m) = ball_with_sticker(15.0, 0.5, axis);
    let mk = Marker { normal: axis, ..m };
    let f = markers::SiteFrame::new(&mk, &MarkerConfig::default());
    let cand = pts.iter().map(|p| (p.position, p.normal));
    let sheet = markers::Sheet::fit(&f, cand);
    for r in [6.0f32, 9.0, 12.0] {
        for a in [0.0f32, 1.3, 3.1, 4.7] {
            let (u, v) = (r * a.cos(), r * a.sin());
            let expect = -(15.0 - (225.0 - r * r).sqrt());
            let got = sheet.height(u, v);
            assert!((got - expect).abs() < 0.15, "r {r} angle {a}: sheet {got}, sphere {expect}");
        }
    }
    // A flat plate gives the plane (zero everywhere).
    let plate: Vec<(Vec3, Vec3)> = (-40..=40).flat_map(|i| (-40..=40).map(move |j| (Vec3::new(i as f32 * 0.4, j as f32 * 0.4, 0.0), Vec3::Z))).collect();
    let mk = Marker { id: "P".into(), center: Vec3::ZERO, normal: Vec3::Z, scan: None, source: MarkerSource::List, radius_mm: 3.0, score: 0.0 };
    let f = markers::SiteFrame::new(&mk, &MarkerConfig::default());
    let sheet = markers::Sheet::fit(&f, plate.into_iter());
    assert_eq!(sheet.height(10.0, 3.0), 0.0);
}

#[test]
fn the_conic_fit_is_exact_on_a_wide_ring_of_a_ball() {
    // Heights of a sphere of R 15 (the sheet falls away from the tangent plane) over 5.8 .. rmax.
    for rmax in [9.0f64, 11.0, 13.0] {
        let mut s = Vec::new();
        let mut r = 5.8;
        while r <= rmax {
            for k in 0..60 {
                let a = k as f64 * std::f64::consts::TAU / 60.0 + r;
                s.push((r * a.cos(), r * a.sin(), -(15.0 - (225.0 - r * r).sqrt())));
            }
            r += 0.3;
        }
        let keep = vec![true; s.len()];
        let q = Quadric::fit_conic(&s, &keep).unwrap();
        let worst = s.iter().map(|&(u, v, h)| (q.eval(u, v) - h).abs()).fold(0.0, f64::max);
        assert!(worst < 0.01, "ring to {rmax}: worst {worst}, kappa {}", q.0[10]);
    }
}

/// A plate z = `amp` sin(1.1 x) (a rough ring round any site) on a 0.4 mm grid; the raised disc of a
/// sticker at the origin (flat to 4.3 mm, ramp to 5.6, 0.4 mm proud) with `hole` mm cut out of its
/// middle.
fn textured_plate_with_sticker(amp: f32, hole: f32) -> (Vec<SolidPoint>, Marker) {
    let mut pts = Vec::new();
    for i in -45..=45 {
        for j in -45..=45 {
            let (x, y) = (i as f32 * 0.4 + 0.03 * (j % 3) as f32, j as f32 * 0.4 + 0.02 * (i % 5) as f32);
            let r = x.hypot(y);
            if r < hole {
                continue;
            }
            let lift = if r < 4.3 { 0.4 } else if r < 5.6 { 0.4 * (5.6 - r) / 1.3 } else { 0.0 };
            let z = amp * (1.1 * x).sin() + lift;
            let slope = amp * 1.1 * (1.1 * x).cos();
            pts.push(SolidPoint { position: Vec3::new(x, y, z), normal: Vec3::new(-slope, 0.0, 1.0).normalize(), scan: 1 });
        }
    }
    let marker = Marker { id: "M".into(), center: Vec3::new(0.0, 0.0, 0.4), normal: Vec3::Z, scan: Some(1), source: MarkerSource::List, radius_mm: 3.0, score: 0.0 };
    (pts, marker)
}

#[test]
fn a_sticker_without_its_dot_and_a_rough_ring_is_still_cut() {
    // The dot (r < 4.5) is missing but the sticker's raised ring is there: not a cut-out, so the
    // rough-ring rule for cut-outs (left to the hole filler) does not apply and the site is cut and
    // filled, as before that rule existed.
    let (pts, m) = textured_plate_with_sticker(0.22, 4.5);
    let res = remove_markers(&pts, &[m], &MarkerConfig::default(), None);
    let o = &res.outcomes[0];
    assert!(o.annulus_rms_mm > 0.12, "the test needs a rough ring: {o:?}");
    assert!(o.fill.starts_with("quadric") && o.cut_points > 100, "{o:?}");
    // The same ring with a true cut-out (nothing proud, hole 5.5 mm) is left to the hole filler.
    let (pts, m) = textured_plate_with_sticker(0.22, 5.5);
    let pts: Vec<SolidPoint> = pts.into_iter().filter(|p| p.position.truncate().length() >= 5.5).collect();
    let res = remove_markers(&pts, &[Marker { center: Vec3::ZERO, ..m }], &MarkerConfig::default(), None);
    let o = &res.outcomes[0];
    assert!(o.fill.starts_with("implicit: cut-out"), "{o:?}");
}

#[test]
fn an_empty_halo_on_a_curved_sheet_is_filled_to_its_edge() {
    // Sphere R 60, a sticker (0.4 mm proud disc) with the scan empty from 6.5 to 11.5 mm round it
    // (3 % of the points kept): the reference ring of the halo test lies 1.0-1.7 mm off the tangent
    // plane at 12.5-15.5 mm, outside the old 1.5 mm window, so the cut was never widened over the
    // halo and the mesher was left to bridge it.
    let axis = dir(25.0, 40.0);
    let r = 60.0f32;
    let spacing = 0.5f32;
    let n = (4.0 * PI * r * r / (spacing * spacing)) as usize;
    let golden = PI * (3.0 - 5f32.sqrt());
    let mut pts = Vec::new();
    for i in 0..n {
        let y = 1.0 - 2.0 * (i as f32 + 0.5) / n as f32;
        let rad = (1.0 - y * y).sqrt();
        let th = golden * i as f32;
        let d = Vec3::new(rad * th.cos(), y, rad * th.sin());
        let arc = d.angle_between(axis) * r;
        if arc > 40.0 {
            continue;
        }
        if arc > 6.5 && arc < 11.5 && i % 33 != 0 {
            continue;
        }
        let lift = if arc < 4.3 { 0.4 } else if arc < 5.6 { 0.4 * (5.6 - arc) / 1.3 } else { 0.0 };
        pts.push(SolidPoint { position: d * (r + lift), normal: d, scan: 1 });
    }
    let m = Marker { id: "M".into(), center: axis * r, normal: axis, scan: Some(1), source: MarkerSource::List, radius_mm: 3.0, score: 0.0 };
    let res = remove_markers(&pts, &[m], &MarkerConfig::default(), None);
    let o = &res.outcomes[0];
    assert!(o.fill.starts_with("quadric"), "{o:?}");
    let in_halo = |p: &Vec3| {
        let arc = p.normalize().angle_between(axis) * r;
        arc > 7.0 && arc < 10.5
    };
    let fill: Vec<Vec3> = res.samples.iter().filter(|s| s.kind == PointKind::MarkerFill).map(|s| s.position).collect();
    let halo = fill.iter().filter(|p| in_halo(p)).count();
    assert!(halo > 300, "the fill reaches only {halo} points into the halo ({o:?})");
    let worst = fill.iter().map(|p| (p.length() - r).abs()).fold(0f32, f32::max);
    assert!(worst < 0.03, "the fill leaves the sphere by {worst} mm");
}

/// The replay dump (`SCANCRAFT_SOLID_DUMP`) must carry things exactly: every scan id (also ones
/// beyond the colour table), and "all scans" markers as `None`, not as scan 0 (which would make
/// the replay cut only scan 0 of that sticker).
#[test]
fn solid_input_dump_keeps_scan_ids_and_scanless_markers() {
    let dir = std::env::temp_dir().join(format!("scancraft-solid-dump-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let input = vec![
        SolidPoint { position: Vec3::new(1.0, 2.0, 3.0), normal: Vec3::Z, scan: 5 },
        SolidPoint { position: Vec3::new(4.0, 5.0, 6.0), normal: Vec3::X, scan: 0 },
    ];
    let mk = |id: &str, scan: Option<u8>| Marker {
        id: id.into(),
        center: Vec3::new(7.0, 8.0, 9.0),
        normal: Vec3::Z,
        scan,
        source: MarkerSource::List,
        radius_mm: 1.5,
        score: 0.0,
    };
    let markers = [mk("all", None), mk("five", Some(5))];
    dump_solid_input(&dir, &input, &markers).expect("dump");

    let csv = std::fs::read_to_string(dir.join("markers.csv")).expect("markers.csv");
    let lines: Vec<&str> = csv.lines().collect();
    assert_eq!(lines.len(), 3, "{csv}");
    assert!(lines[1].starts_with("all,,7,"), "a scanless marker must write an empty field: {}", lines[1]);
    assert!(lines[2].starts_with("five,S5,"), "{}", lines[2]);

    let ply = std::fs::read(dir.join("input.ply")).expect("input.ply");
    let end = ply.windows(11).position(|w| w == b"end_header\n").expect("header") + 11;
    assert!(String::from_utf8_lossy(&ply[..end]).contains("property uchar scan"));
    // Position 3×f32, normal 3×f32, r,g,b then the scan byte: 28 bytes per vertex.
    assert_eq!(ply[end + 27], 5);
    assert_eq!(ply[end + 28 + 27], 0);

    // An unwritable target is an error the caller reports, never a panic: a file is in the way
    // of the folder the dump would create.
    let blocker = dir.join("blocker");
    std::fs::write(&blocker, b"x").expect("blocker file");
    assert!(dump_solid_input(&blocker.join("dump"), &input, &markers).is_err());
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn the_surgery_keeps_at_least_one_cell_round_a_kept_site() {
    // The extracted bore can lie about one band cell outside the nominal cylinder the kept-open
    // cut zeroes, so the surgery's keep-out margin grows with the Make Solid cell (up to 1.5 mm
    // on the card) and never falls below the 0.5 mm floor.
    assert_eq!(keep_open_margin(0.4), holes::KEEP_OPEN_MARGIN_MM);
    assert_eq!(keep_open_margin(1.5), 1.5);
}
