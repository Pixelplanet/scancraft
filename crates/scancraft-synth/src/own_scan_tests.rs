//! The outer-surface numbers ([`crate::eval::Outer`]) on meshes made by hand, and small parts
//! scanned with ScanCraft's own noise ([`crate::scene::CaptureSpec`]) run end to end.

use glam::{DVec3, Vec3};
use scancraft_core::{Mesh, PointCloud, Triangle};
use serde_json::json;

use crate::app_pipeline;
use crate::eval::{outer, outer_samples, truth_samples, Coverage, Outer};
use crate::eval_tests::{above, hit_down, print, run_outputs, scene};
use crate::run::{Outputs, RunOptions, SceneResult};
use crate::scene::{CaptureSpec, Feature, PassSpec, Region, Scene, Sticker};
use crate::score::MeshIndex;
use crate::sdf::{HeightFn, Profile2, Shape};
use crate::truth::reference_mesh;
use crate::write::Truth;

fn truth(part: Shape, half: DVec3) -> Truth {
    Truth {
        format: String::new(),
        scene: "by_hand".into(),
        description: String::new(),
        tags: Vec::new(),
        seed: 0,
        units: "mm".into(),
        frames: String::new(),
        part,
        bounds: [(-half).to_array(), half.to_array()],
        reference_mesh: None,
        passes: Vec::new(),
        stickers: Vec::new(),
        features: Vec::new(),
    }
}

fn block(x: f64, y: f64, z: f64) -> Shape {
    Shape::Box { center: [0.0; 3], half: [x, y, z], round: 0.0 }
}

fn centre(m: &Mesh, t: &Triangle) -> DVec3 {
    t.indices.iter().map(|&i| Vec3::from_array(m.vertices[i as usize].position).as_dvec3()).sum::<DVec3>() / 3.0
}

fn area(m: &Mesh, t: &Triangle) -> f64 {
    let [a, b, c] = t.indices.map(|i| Vec3::from_array(m.vertices[i as usize].position).as_dvec3());
    0.5 * (b - a).cross(c - a).length()
}

/// The true mesh (0.35 mm cells) of `t`, and the numbers of a mesh made from it, with the whole
/// true surface scanned at the mesh's vertices. Also `missing_share`.
fn judge(t: &Truth, change: impl Fn(&Mesh) -> Mesh) -> (Mesh, Outer, f64) {
    judge_data(t, 0.0, change)
}

/// [`judge`] with merged points `off` mm outside the true surface.
fn judge_data(t: &Truth, off: f32, change: impl Fn(&Mesh) -> Mesh) -> (Mesh, Outer, f64) {
    let (reference, _) = reference_mesh(&|p| t.part.sdf(p), t.bounds, 0.35);
    // Its triangles face outwards.
    let m = &reference;
    let out = m.triangles.iter().filter(|tri| {
        let [a, b, c] = tri.indices.map(|i| Vec3::from_array(m.vertices[i as usize].position).as_dvec3());
        (b - a).cross(c - a).dot(t.part.normal((a + b + c) / 3.0)) > 0.0
    });
    assert!(out.count() * 100 > 98 * m.triangles.len(), "the reference mesh is wound inwards");
    let scanned: Vec<(Vec3, Vec3)> = reference
        .vertices
        .iter()
        .map(|v| Vec3::from_array(v.position))
        .map(|p| (p, t.part.normal(p.as_dvec3()).as_vec3()))
        .collect();
    let points = vec![scanned.iter().map(|p| p.0).collect::<Vec<_>>()];
    let samples = truth_samples(t, &reference, 0.5, &points);
    let merged: Vec<(Vec3, Vec3)> = scanned.iter().map(|&(p, n)| (p + n * off, n)).collect();
    let cx = outer_samples(t, &samples, &scanned, &merged, 1.0);
    let mesh = change(&reference);
    let index = MeshIndex::new(&mesh, 1.0);
    let o = outer(t, &mesh, &index, &Coverage::new(&points, 0.75), &cx);
    let missing = crate::eval::global(t, &mesh, &index, &samples).missing_share;
    eprintln!("{o:?} missing {missing}");
    (reference, o, missing)
}

fn without(m: &Mesh, drop: impl Fn(&Mesh, &Triangle) -> bool) -> Mesh {
    let mut out = m.clone();
    out.triangles.retain(|t| !drop(m, t));
    out
}

#[test]
fn a_mesh_that_sits_too_far_out_shows_in_the_signed_median() {
    let t = truth(Shape::Sphere { center: [0.0; 3], radius: 12.0 }, DVec3::splat(12.0));
    let (_, exact, _) = judge(&t, Mesh::clone);
    assert!(exact.outer_abs_p95_mm < 0.005 && exact.lost_share == 0.0 && exact.inner_layer_share == 0.0, "{exact:?}");
    assert!(exact.invented_area_mm2 == 0.0 && exact.open_hole_area_mm2 == 0.0 && exact.outer_samples > 1000);
    let (_, o, _) = judge(&t, |m| {
        let mut m = m.clone();
        for v in &mut m.vertices {
            let p = Vec3::from_array(v.position);
            v.position = (p + p.normalize() * 0.07).to_array();
        }
        m
    });
    assert!((o.outer_p50_mm - 0.07).abs() < 0.005 && (o.outer_abs_p50_mm - 0.07).abs() < 0.005, "{o:?}");
    assert!(o.lost_share == 0.0 && o.outer_no_mesh_share == 0.0, "{o:?}");
}

#[test]
fn a_hole_in_a_flat_face_is_lost_surface_and_open_area() {
    let t = truth(block(15.0, 15.0, 3.0), DVec3::new(15.0, 15.0, 3.0));
    let hole = |m: &Mesh, tri: &Triangle| {
        let c = centre(m, tri);
        c.z > 2.9 && c.x.hypot(c.y) < 5.0
    };
    let (m, o, _) = judge(&t, |m| without(m, hole));
    let removed: f64 = m.triangles.iter().filter(|t| hole(&m, t)).map(|t| area(&m, t)).sum();
    assert!((o.open_hole_area_mm2 / removed - 1.0).abs() < 0.02, "{} of {removed}", o.open_hole_area_mm2);
    assert_eq!(o.largest_loops[0].kind, "face");
    let all: f64 = m.triangles.iter().map(|t| area(&m, t)).sum();
    let expected = std::f64::consts::PI * 16.0 / all;
    assert!((o.lost_share / expected - 1.0).abs() < 0.15, "{} against {expected}", o.lost_share);
    assert!(o.outer_no_mesh_share > o.lost_share, "{o:?}");
}

#[test]
fn a_second_sheet_inside_is_an_inner_layer() {
    let t = truth(block(15.0, 15.0, 3.0), DVec3::new(15.0, 15.0, 3.0));
    let sheet = |by: f32| {
        move |m: &Mesh| {
            let mut out = m.clone();
            let n = out.vertices.len() as u32;
            out.vertices.extend(m.vertices.iter().map(|v| {
                let mut v = *v;
                v.position[2] -= by;
                v
            }));
            let top = m.triangles.iter().filter(|t| centre(m, t).z > 2.9 && centre(m, t).truncate().abs().max_element() < 10.0);
            out.triangles.extend(top.map(|t| Triangle { indices: t.indices.map(|i| i + n) }));
            out
        }
    };
    let (m, o, _) = judge(&t, sheet(0.6));
    let expected = 400.0 / m.triangles.iter().map(|t| area(&m, t)).sum::<f64>();
    assert!((o.inner_layer_share / expected - 1.0).abs() < 0.15, "{} against {expected}", o.inner_layer_share);
    assert!(o.outer_abs_p95_mm < 0.005 && o.lost_share == 0.0, "the outer surface is untouched: {o:?}");
    // Thickness of the point layer that ends up as two close sheets is no inner layer.
    assert_eq!(judge(&t, sheet(0.15)).1.inner_layer_share, 0.0);
}

/// A sheet over nothing counts as invented (near the data only where there is data), and the data's
/// own error is that of the merged points, whatever the mesh.
#[test]
fn a_sheet_over_nothing_is_invented_and_the_data_has_an_error_of_its_own() {
    let t = truth(block(15.0, 15.0, 3.0), DVec3::new(15.0, 15.0, 3.0));
    let sheet = |up: f32| {
        move |m: &Mesh| {
            let mut out = m.clone();
            let n = out.vertices.len() as u32;
            out.vertices.extend(m.vertices.iter().map(|v| {
                let mut v = *v;
                v.position[2] += up;
                v
            }));
            let top = m.triangles.iter().filter(|t| centre(m, t).z > 2.9 && centre(m, t).truncate().abs().max_element() < 5.0);
            out.triangles.extend(top.map(|t| Triangle { indices: t.indices.map(|i| i + n) }));
            out
        }
    };
    let (_, o, _) = judge_data(&t, 0.1, sheet(3.0));
    assert!((o.invented_area_mm2 / 100.0 - 1.0).abs() < 0.1 && o.invented_near_data_mm2 == 0.0, "{o:?}");
    assert!((o.data_abs_p50_mm.unwrap() - 0.1).abs() < 0.02 && o.outer_abs_p50_mm < 0.005, "{o:?}");
    // Half a millimetre off is an error of the surface, not surface over nothing.
    let (_, o, _) = judge(&t, sheet(0.5));
    assert_eq!(o.invented_area_mm2, 0.0, "{o:?}");
}

#[test]
fn the_other_face_of_a_thin_plate_does_not_hide_a_lost_one() {
    let t = truth(block(15.0, 15.0, 0.45), DVec3::new(15.0, 15.0, 0.45));
    let (_, o, missing) = judge(&t, |m| without(m, |m, t| centre(m, t).z > 0.4));
    assert!(o.lost_share > 0.35 && o.lost_share < 0.55, "{o:?}");
    assert!(missing < 0.01, "missing_share takes the other face for it: {missing}");
}

#[test]
fn an_open_rim_over_a_rib_is_no_hole() {
    // A cup 20 x 20 mm, 12 mm deep, with a rib 9 mm under its rim; only its outside is meshed.
    let cup = Shape::subtract(block(10.0, 10.0, 7.0), vec![Shape::Box { center: [0.0, 0.0, 2.0], half: [8.0, 8.0, 7.0], round: 0.0 }]);
    let rib = Shape::Box { center: [0.0, 0.0, -4.0], half: [8.5, 1.0, 2.0], round: 0.0 };
    let t = truth(Shape::Union { parts: vec![cup, rib] }, DVec3::new(10.0, 10.0, 7.0));
    let (_, o, _) = judge(&t, |m| {
        without(m, |m, t| {
            let c = centre(m, t);
            c.truncate().abs().max_element() < 9.8 && c.z > -6.6
        })
    });
    assert_eq!(o.largest_loops[0].kind, "far", "{o:?}");
    assert!(o.largest_loops[0].area_mm2 > 300.0, "{o:?}");
    assert_eq!(o.open_hole_area_mm2, 0.0, "{o:?}");
}

// ----------------------------------------------------------------------------- end to end

/// A 30 x 30 x 5 mm plate with a 3.4 mm screw hole and a listed sticker, scanned from above and
/// from below.
fn small_part(name: &str, passes: Vec<PassSpec>) -> Scene {
    small_plate(name, 5.0, passes)
}

/// [`small_part`] of another thickness (its top is at z = 0).
fn small_plate(name: &str, thickness: f64, passes: Vec<PassSpec>) -> Scene {
    let part = Shape::subtract(
        Shape::Box { center: [0.0, 0.0, -0.5 * thickness], half: [15.0, 15.0, 0.5 * thickness], round: 0.0 },
        vec![Shape::Cylinder { a: [8.0, 8.0, -9.0], b: [8.0, 8.0, 9.0], radius: 1.7 }],
    );
    let sticker = Sticker::standard("S1", hit_down(&part, -6.0, -5.0), DVec3::Z);
    let bottom = -thickness;
    let hole = Feature {
        id: "hole".into(),
        kind: "through_hole".into(),
        expect: "open".into(),
        params: json!({"center": [8.0, 8.0], "diameter_mm": 3.4}),
        probes: vec![crate::scene::Probe::clear(DVec3::new(8.0, 8.0, 0.5 * bottom), 1.0, "open at mid-depth")],
    };
    scene(name, part, [[-15.0, -15.0, bottom], [15.0, 15.0, 0.0]], vec![sticker], passes, vec![hole])
}

fn from_above(capture: CaptureSpec) -> PassSpec {
    PassSpec::new("top", above(DVec3::ZERO)).captured(capture)
}

fn from_below(capture: CaptureSpec) -> PassSpec {
    from_below_plate(5.0, capture)
}

fn from_below_plate(thickness: f64, capture: CaptureSpec) -> PassSpec {
    let mut views = above(DVec3::ZERO);
    let turn = |p: &mut [f64; 3]| (p[1], p[2]) = (-p[1], -p[2] - thickness);
    for v in &mut views {
        turn(&mut v.eye);
        turn(&mut v.target);
    }
    PassSpec::new("bottom", views).captured(capture)
}

fn end_to_end(scene: &Scene) -> SceneResult {
    end_to_end_meshes(scene).0
}

/// Also the meshes.
fn end_to_end_meshes(scene: &Scene) -> (SceneResult, Outputs) {
    let (res, out) = run_outputs(scene, &RunOptions { align_check: false, solid: true, whole_scene: false, truth_isolation: true, ..Default::default() });
    print(&res);
    for m in &res.evals {
        eprintln!("{} {}: {:?}", res.scene, m.mesh, m.outer);
    }
    assert!(res.error.is_none(), "{:?}", res.error);
    (res, out)
}

/// The acceptance limits of the own_* scenes.
fn check(res: &SceneResult, abs_p50: f64) {
    for m in &res.evals {
        let o = &m.outer;
        assert!(o.outer_abs_p50_mm <= abs_p50, "{}: outer surface {} mm off", m.mesh, o.outer_abs_p50_mm);
        assert!(o.lost_share <= 0.01, "{}: {} of the scanned surface lost", m.mesh, o.lost_share);
        assert!(o.inner_layer_share <= 0.001, "{}: inner layers {}", m.mesh, o.inner_layer_share);
        let hole = m.features.iter().find(|f| f.id == "hole").unwrap();
        assert!(hole.failed_probes.is_empty(), "{}: the screw hole is closed: {:?}", m.mesh, hole.failed_probes);
    }
    let solid = &res.eval("solid").unwrap().topology;
    assert!(solid.watertight && solid.components == 1, "{solid:?}");
}

#[test]
fn a_small_laser_part_keeps_its_surface() {
    let c = CaptureSpec::laser_high_detail();
    check(&end_to_end(&small_part("small_laser", vec![from_above(c.clone()), from_below(c)])), 0.05);
}

#[test]
fn a_small_full_field_part_keeps_its_surface() {
    let c = CaptureSpec::full_field_standard();
    check(&end_to_end(&small_part("small_ff", vec![from_above(c.clone()), from_below(c)])), 0.10);
}

/// A plate as thin as eight times the noise of the scan: neither face, nor the back of the plate
/// under the sticker, may go as a second layer of the other or of itself.
#[test]
fn a_thin_full_field_plate_keeps_both_faces() {
    let c = CaptureSpec::full_field_standard();
    let res = end_to_end(&small_plate("thin_ff", 2.0, vec![from_above(c.clone()), from_below_plate(2.0, c)]));
    check(&res, 0.10);
    let rec = &res.eval("reconstruct").unwrap().outer;
    assert!(rec.outer_no_mesh_share <= 0.01 && rec.open_hole_area_mm2 < 5.0, "{rec:?}");
}

/// Laser over the half x < 0, Full-field over all of it, both from above; the Full-field pass lies
/// `off` mm inside the true surface.
fn mixed_part(off: f64) -> Scene {
    let mut laser = from_above(CaptureSpec::laser_high_detail());
    laser.clip.push(Region::Aabb { min: [-20.0, -20.0, -20.0], max: [0.0, 20.0, 20.0] });
    let full_field = PassSpec { depth_bias_mm: off, ..from_above(CaptureSpec::full_field_standard()) };
    small_part("small_mixed", vec![laser, full_field])
}

/// The median height of a mesh's top face (z = 0 on the part) on the laser's side (`side` -1) or on the
/// other (1), away from the part's edges, the sticker at (-6, -5) and the hole at (8, 8).
fn top_height(mesh: &Mesh, side: f32) -> f32 {
    let mut z: Vec<f32> = mesh
        .vertices
        .iter()
        .map(|v| Vec3::from_array(v.position))
        .filter(|p| p.z > -1.0 && (2.0..12.0).contains(&(side * p.x)) && p.y.abs() < 12.0)
        .filter(|p| p.truncate().distance(glam::Vec2::new(-6.0, -5.0)) > 7.0 && p.truncate().distance(glam::Vec2::splat(8.0)) > 4.0)
        .map(|p| p.z)
        .collect();
    assert!(z.len() > 200, "{} vertices", z.len());
    z.sort_by(f32::total_cmp);
    z[z.len() / 2]
}

/// No surface is lost where only the Full-field pass saw it, and where both saw it the surface
/// follows the laser pass. The two are told apart by laying the Full-field pass 0.15 mm too deep
/// in a second run: on a plain face a mesh averages the noise of either scan away, so without that its
/// error says nothing about which scan it follows.
#[test]
fn a_laser_pass_and_a_full_field_pass_make_one_surface() {
    let (res, _) = end_to_end_meshes(&mixed_part(0.0));
    for (key, mm) in [("cell_mm", 0.7), ("merge_pitch_mm", 0.3)] {
        assert!((res.settings[key].as_f64().unwrap() - mm).abs() < 1e-6, "{key}: {}", res.settings);
    }
    for m in &res.evals {
        let o = &m.outer;
        assert!(o.lost_share <= 0.01, "{}: {} of the scanned surface lost", m.mesh, o.lost_share);
        assert!(o.inner_layer_share <= 0.001, "{}: inner layers {}", m.mesh, o.inner_layer_share);
        assert!(o.outer_abs_p50_mm <= 0.10, "{}: outer surface {} mm off", m.mesh, o.outer_abs_p50_mm);
    }
    let (_, out) = end_to_end_meshes(&mixed_part(0.15));
    for (name, mesh) in [("Reconstruct", &out.reconstruct), ("Make Solid", out.solid.as_ref().unwrap())] {
        let (both, alone) = (top_height(mesh, -1.0), top_height(mesh, 1.0));
        eprintln!("{name}: {both:+.4} mm where both scans saw the face, {alone:+.4} mm where only the Full-field one did");
        // An even mix of the two would lie 0.075 mm deep.
        assert!(both.abs() < 0.05, "{name}: {both} mm off where the laser saw the face");
    }
}

/// A knurl all over a part, captured at High Detail (its normals are smeared over 1.5 mm): its own
/// shape is no noise, so Reconstruct keeps to the radius the point spacing asks for.
#[test]
fn a_knurl_all_over_a_part_is_not_smoothed_away() {
    let half = 16.0;
    let part = Shape::HeightField {
        footprint: Profile2::RoundRect { center: [0.0, 0.0], half: [half, half], radius: 0.0 },
        bottom: -5.0,
        base: 0.0,
        height: HeightFn::Knurl { center: [0.0, 0.0], pitch: 3.0, depth: 1.0, angle_deg: 0.0 },
    };
    let s = scene("knurled", part, [[-half, -half, -5.0], [half, half, 1.0]], Vec::new(), vec![from_above(CaptureSpec::laser_high_detail())], Vec::new());
    let passes = app_pipeline::scan_in_memory(&s);
    let whole: Vec<_> = passes.iter().map(|p| app_pipeline::Isolation { object: vec![true; p.points.len()], support: None, kept: p.points.len(), fallback: false, seconds: 0.0 }).collect();
    let poses: Vec<_> = passes.iter().map(|p| app_pipeline::to_transform(&p.pass_to_part)).collect();
    let settings = app_pipeline::app_settings(&passes);
    let merged = app_pipeline::merge_with(&app_pipeline::place(&passes, &whole, &poses, false), &settings);
    let r = app_pipeline::reconstruct_with(&PointCloud::from_points(merged.points), &[], app_pipeline::defaults::MESH_SMOOTHNESS, &settings);
    let mut z: Vec<f32> = r.mesh.vertices.iter().map(|v| Vec3::from_array(v.position)).filter(|p| p.x.abs() < 12.0 && p.y.abs() < 12.0 && p.z > -1.0).map(|p| p.z).collect();
    z.sort_by(f32::total_cmp);
    let height = z[z.len() * 98 / 100] - z[z.len() * 2 / 100];
    eprintln!("knurl 1 mm high every 3 mm: {height:.3} mm in the mesh, support radius {:.3} at {:.3} mm spacing", r.support_radius_mm, r.point_spacing_mm);
    assert!(r.support_radius_mm < 1.1 * app_pipeline::defaults::MESH_SMOOTHNESS * r.point_spacing_mm, "the knurl widens the support radius to {} mm", r.support_radius_mm);
    assert!(height > 0.88, "the knurl comes out {height} mm high");
}
