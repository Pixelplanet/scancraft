//! Regression tests of Reconstruct and Make Solid on synthetic scenes, run the way the app runs
//! them ([`crate::app_pipeline`]) and measured with [`crate::eval`].
//!
//! The fast ones build small scenes of their own (a few seconds each in a debug build). The
//! heavy one runs the whole catalogue from a generated data folder:
//!
//! ```text
//! set SCANCRAFT_SYNTH_DATA=E:\Claude\testdata\synthetic
//! cargo test --release -p scancraft-synth -- --ignored synth_catalogue
//! ```
//!
//! The limits are what the pipeline achieves now (2026-11-28) with some room, so a change that
//! makes it worse fails. Where the pipeline is known to fall short, an `#[ignore]`d
//! `known_failure_*` test asserts the ideal: run them with `-- --ignored known_failure` and
//! un-ignore one when it passes.

use std::path::{Path, PathBuf};

use glam::DVec3;
use serde_json::json;

use crate::eval::{FeatureEval, MeshEval};
use crate::run::{run_scene_dir, RunOptions, SceneResult};
use crate::scene::{ring_views, view, Feature, PassSpec, Probe, Region, Scene, Sticker, Strays, View};
use crate::scene::LineFamily;
use crate::sdf::{Profile2, Shape};
use crate::write::{generate, Options};

/// A folder for one scene run that no other run of this test process uses.
///
/// Two tests of this binary build scenes with the same name (`mini_plate`), and the test
/// harness runs them on different threads at the same time: a folder keyed by the scene name
/// and the process id alone was written and removed by both ("Truncated file: PLY … file too
/// short"). The counter in the name keeps every run's folder to itself.
pub(crate) fn tmp_dir(name: &str) -> PathBuf {
    use std::sync::atomic::{AtomicUsize, Ordering};
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let n = NEXT.fetch_add(1, Ordering::Relaxed);
    let d = std::env::temp_dir().join(format!("scancraft-synth-eval-{name}-{}-{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// Two runs of the same scene name get folders of their own (the old folder name was the
/// same, which two tests building `mini_plate` at once wrote and removed under each other).
#[test]
fn every_scene_run_gets_its_own_folder() {
    let a = tmp_dir("mini_plate");
    let b = tmp_dir("mini_plate");
    assert_ne!(a, b, "two runs of one scene share a folder: {a:?}");
    let _ = std::fs::remove_dir_all(&a);
    let _ = std::fs::remove_dir_all(&b);
}

/// Eight views on a ring 48° up plus one from above (as the catalogue's `above`).
pub(crate) fn above(center: DVec3) -> Vec<View> {
    let mut v = ring_views(center, 150.0, 168.0, 8, 22.5);
    v.push(view(center + DVec3::new(8.0, 5.0, 228.0), center));
    v
}

pub(crate) fn hit_down(part: &Shape, x: f64, y: f64) -> DVec3 {
    crate::scenes::hit(part, DVec3::new(x, y, 400.0), -DVec3::Z)
}

pub(crate) fn marker_feature(s: &Sticker) -> Feature {
    let c = crate::sdf::v3(s.center);
    let n = crate::sdf::v3(s.normal);
    Feature {
        id: s.id.clone(),
        kind: if s.cut_radius.is_some() { "marker_hole" } else { "marker_site" }.into(),
        expect: "site flush with the true surface".into(),
        params: json!({"center": s.center, "normal": s.normal, "cut_radius_mm": s.cut_radius, "partial": false}),
        probes: vec![Probe::height(c, n, 0.0, 0.05, "site centre on the true surface")],
    }
}

pub(crate) fn scene(name: &str, part: Shape, bounds: [[f64; 3]; 2], stickers: Vec<Sticker>, passes: Vec<PassSpec>, mut features: Vec<Feature>) -> Scene {
    let mut all: Vec<Feature> = stickers.iter().filter(|s| s.on_table_of_pass.is_none()).map(marker_feature).collect();
    all.append(&mut features);
    Scene { name: name.into(), description: name.into(), seed: 7, part, bounds, stickers, passes, features: all, truth_cell_mm: 0.3, tags: Vec::new() }
}

/// Runs a scene through the generator's files and the app's pipeline.
pub(crate) fn run(scene: &Scene, options: &RunOptions) -> SceneResult {
    run_outputs(scene, options).0
}

/// [`run`], and the meshes.
pub(crate) fn run_outputs(scene: &Scene, options: &RunOptions) -> (SceneResult, crate::run::Outputs) {
    let dir = tmp_dir(&scene.name);
    generate(scene, &dir, &Options::default()).expect("generate");
    let (res, _, out) = run_scene_dir(&dir.join(&scene.name), options).expect("run");
    let _ = std::fs::remove_dir_all(&dir);
    (res, out.expect("the meshes"))
}

pub(crate) fn feat<'a>(m: &'a MeshEval, id: &str) -> &'a FeatureEval {
    m.features.iter().find(|f| f.id == id).unwrap_or_else(|| panic!("no feature {id}"))
}

fn num(f: &FeatureEval, key: &str) -> f64 {
    f.metrics.get(key).and_then(|v| v.as_f64()).unwrap_or_else(|| panic!("{}: no {key} in {:?}", f.id, f.metrics))
}

pub(crate) fn print(res: &SceneResult) {
    for m in &res.evals {
        eprintln!("{} {}: {}", res.scene, m.mesh, crate::eval::summary_line(m));
        for f in &m.features {
            let mt: serde_json::Map<String, serde_json::Value> = f.metrics.iter().filter(|(k, _)| *k != "profile_mm").map(|(k, v)| (k.clone(), v.clone())).collect();
            eprintln!("  {} {} {:?} {}", f.id, f.kind, f.fails, serde_json::Value::Object(mt));
        }
    }
}

/// A 40 x 30 x 3 mm plate: one sticker kept, one cut out, a 3 mm through slot. Top pass only.
fn mini_plate() -> Scene {
    let plate = Shape::Box { center: [0.0, 0.0, -1.5], half: [20.0, 15.0, 1.5], round: 0.0 };
    let slot = Shape::Prism { profile: Profile2::Stadium { a: [-7.0, -7.0], b: [7.0, -7.0], radius: 1.5 }, z0: -10.0, z1: 10.0 };
    let part = Shape::subtract(plate, vec![slot]);
    let mut kept = Sticker::standard("S-kept", hit_down(&part, -9.0, 5.0), DVec3::Z);
    kept.dot_radius = 3.0;
    let mut cut = Sticker::standard("S-cut", hit_down(&part, 9.0, 5.0), DVec3::Z);
    cut.cut_radius = Some(5.5);
    let mut pass = PassSpec::new("top", above(DVec3::ZERO));
    pass.spacing_mm = 0.4;
    let slot_f = Feature {
        id: "slot".into(),
        kind: "through_slot".into(),
        expect: "open, 3 mm wide".into(),
        params: json!({"axis": [1, 0], "center": [0.0, -7.0], "length_mm": 17.0, "width_mm": 3.0, "through": true}),
        probes: vec![Probe::clear(DVec3::new(0.0, -7.0, -1.5), 0.8, "slot open at mid-depth")],
    };
    scene("mini_plate", part, [[-20.0, -15.0, -3.0], [20.0, 15.0, 0.0]], vec![kept, cut], vec![pass], vec![slot_f])
}

#[test]
fn mini_plate_markers_flush_slot_open() {
    let res = run(&mini_plate(), &RunOptions { align_check: false, solid: true, whole_scene: false, truth_isolation: false, ..Default::default() });
    print(&res);
    assert!(res.error.is_none(), "{:?}", res.error);
    // A plate on its own has no table: isolation keeps everything.
    assert!(res.passes[0].dropped_by_label[0] < 50, "isolation dropped part points: {:?}", res.passes[0]);

    let rec = res.eval("reconstruct").unwrap();
    assert!(rec.global.out_to_truth.rms_mm < 0.15, "Reconstruct rms {} (0.11 on 2026-11-28)", rec.global.out_to_truth.rms_mm);
    let f = feat(rec, "S-kept");
    assert!(num(f, "open_share") < 0.02 && num(f, "centre_dev_mm").abs() < 0.05 && num(f, "site_rms_mm") < 0.05, "Reconstruct S-kept: {:?}", f.metrics);
    let slot = feat(rec, "slot");
    assert_eq!(num(slot, "open"), num(slot, "stations"), "Reconstruct closes the 3 mm slot: {:?}", slot.metrics);
    assert!((num(slot, "width_mid_mm") - 3.0).abs() < 0.3, "Reconstruct slot width: {:?}", slot.metrics);

    let solid = res.eval("solid").unwrap();
    assert!(solid.topology.watertight, "Make Solid is not watertight: {:?}", solid.topology);
    assert_eq!(solid.topology.components, 1);
    assert_eq!(solid.topology.genus, 1, "the slot is one through hole: {:?}", solid.topology);
    assert!(solid.global.out_to_truth.rms_mm < 0.1, "Make Solid rms {} (0.077 on 2026-11-28)", solid.global.out_to_truth.rms_mm);
    for id in ["S-kept", "S-cut"] {
        // Make Solid closes the cut-out with its hole filling (no marker fairing: see the known
        // failure below); 0.044 / 0.063 mm rms on 2026-11-28.
        let f = feat(solid, id);
        assert!(num(f, "open_share") < 0.02 && num(f, "centre_dev_mm").abs() < 0.07 && num(f, "site_rms_mm") < 0.09, "Make Solid {id}: {:?}", f.metrics);
    }
    let slot = feat(solid, "slot");
    assert_eq!(num(slot, "open"), num(slot, "stations"), "Make Solid closes the 3 mm slot: {:?}", slot.metrics);
    assert!((num(slot, "width_mid_mm") - 3.0).abs() < 0.3, "Make Solid slot width: {:?}", slot.metrics);
}

/// Revo lists the stickers it cut out of its Fused export, and a cut-out has no point within 3 mm
/// of the listed centre: the app's old rule (`OLD_THREE_MM_RULE=1`) dropped those markers, so
/// Reconstruct never removed or filled the sites (left open) and Make Solid filled them as plain
/// holes, without the marker fairing. `scancraft_mesh::solid::marker_sites` recognises the round
/// 5.5 mm hole (fixed 2026-11-29; the test fails with the old rule). Cut-outs like this come only
/// from Revo's Fused export; in `raw_preview.ply` every listed marker has dot points 0.05-0.9 mm
/// from its centre.
#[test]
fn cut_out_marker_sites_are_filled() {
    let res = run(&mini_plate(), &RunOptions { align_check: false, solid: true, whole_scene: false, truth_isolation: false, ..Default::default() });
    print(&res);
    assert_eq!(res.passes[0].markers_on_surface, 2, "a listed cut-out marker is dropped");
    for m in &res.evals {
        let f = feat(m, "S-cut");
        // Make Solid of this one-sided 3 mm plate sits 0.03 mm low all over (surround -0.027 mm),
        // the cut-out 0.03 mm lower still: the limit for it is 0.08.
        let limit = if m.mesh == "solid" { 0.08 } else { 0.05 };
        assert!(num(f, "open_share") < 0.02 && num(f, "site_rms_mm") < limit, "{} leaves the cut-out open or uneven: {:?}", m.mesh, f.metrics);
    }
}

/// A sphere cap R 50 (height 10): one sticker kept on top, one cut out on the flank.
fn mini_dome() -> Scene {
    let part = Shape::Intersect { parts: vec![Shape::Sphere { center: [0.0, 0.0, -40.0], radius: 50.0 }, Shape::HalfSpace { normal: [0.0, 0.0, -1.0], offset: 0.0 }] };
    let top = hit_down(&part, 0.0, 0.0);
    let kept = Sticker::standard("D-top", top, part.normal(top));
    let flank = hit_down(&part, 16.0, 4.0);
    let mut cut = Sticker::standard("D-cut", flank, part.normal(flank));
    cut.cut_radius = Some(5.5);
    let mut pass = PassSpec::new("outside", above(DVec3::new(0.0, 0.0, 5.0)));
    pass.spacing_mm = 0.4;
    scene("mini_dome", part, [[-31.0, -31.0, 0.0], [31.0, 31.0, 10.0]], vec![kept, cut], vec![pass], Vec::new())
}

#[test]
fn mini_dome_marker_sites_follow_the_curvature() {
    let res = run(&mini_dome(), &RunOptions { align_check: false, solid: true, whole_scene: false, truth_isolation: false, ..Default::default() });
    print(&res);
    assert!(res.error.is_none(), "{:?}", res.error);
    // Reconstruct: the kept sticker; Make Solid: both sites (the cut-out one by hole filling).
    let sites = [("reconstruct", "D-top"), ("solid", "D-top"), ("solid", "D-cut")];
    for (mesh, id) in sites {
        let f = feat(res.eval(mesh).unwrap(), id);
        assert!(num(f, "open_share") < 0.02, "{mesh} {id} open: {:?}", f.metrics);
        assert!(num(f, "centre_dev_mm").abs() < 0.05, "{mesh} {id} centre: {:?}", f.metrics);
        let k = num(f, "curvature_followed");
        assert!((0.8..=1.2).contains(&k), "{mesh} {id} does not follow the dome (k {k:.2}): {:?}", f.metrics);
    }
    let rec = res.eval("reconstruct").unwrap();
    assert!(rec.global.out_to_truth.rms_mm < 0.02, "Reconstruct rms {} (0.009 on 2026-11-28)", rec.global.out_to_truth.rms_mm);
    let solid = res.eval("solid").unwrap();
    assert!(solid.topology.watertight && solid.topology.genus == 0, "{:?}", solid.topology);
}

/// A 30 x 30 x 4 mm plate with cross-line laser strays behind the top in a 12 mm window.
fn mini_strays() -> Scene {
    let part = Shape::Box { center: [0.0, 0.0, -2.0], half: [15.0, 15.0, 2.0], round: 0.0 };
    let mut pass = PassSpec::new("top", above(DVec3::ZERO));
    pass.spacing_mm = 0.4;
    let (n1, n2) = (glam::DVec2::from_angle(20f64.to_radians()), glam::DVec2::from_angle(90f64.to_radians()));
    pass.strays = Some(Strays {
        region: Region::Sphere { center: [0.0; 3], radius: 12.0 },
        families: vec![LineFamily { normal: [n1.x, n1.y, 0.0], spacing_mm: 9.0, phase: 0.13 }, LineFamily { normal: [n2.x, n2.y, 0.0], spacing_mm: 11.0, phase: 0.41 }],
        width_mm: 2.0,
        depth_mm: [0.6, 1.0],
        fraction: 0.6,
        wrong_way: 0.83,
        noise_mm: 0.05,
    });
    let f = Feature {
        id: "strays".into(),
        kind: "laser_strays".into(),
        expect: "strays dropped".into(),
        params: json!({"window_center": [0, 0, 0], "window_radius_mm": 12, "depth_mm": [0.6, 1.0]}),
        probes: vec![Probe::clear(DVec3::new(2.0, 1.0, -0.8), 0.45, "nothing where the strays are")],
    };
    scene("mini_strays", part, [[-15.0, -15.0, -4.0], [15.0, 15.0, 0.0]], Vec::new(), vec![pass], vec![f])
}

/// Share (%) of the strays the merge leaves that Reconstruct's preparation may keep.
const MINI_PREP_KEEP_PCT: usize = 99;

/// Guards what the stray handling achieves now (2026-11-28); the ideal is the known failure
/// below. The preparation is measured against what the merge leaves it (the merge's 0.5 mm
/// resampling thins the strays with everything else).
#[test]
fn mini_strays_do_not_get_worse() {
    let res = run(&mini_strays(), &RunOptions { align_check: false, solid: true, whole_scene: false, truth_isolation: false, ..Default::default() });
    print(&res);
    assert!(res.strays.input > 200, "the scene has strays: {:?}", res.strays);
    assert!(res.strays.after_merge <= res.strays.input, "{:?}", res.strays);
    // The preparation removes almost none of the strays the merge leaves (315 of 324 kept on
    // 2026-11-28 with the scanner model of that day; the merge itself left 324 of 454).
    assert!(res.strays.after_prepare * 100 <= res.strays.after_merge * MINI_PREP_KEEP_PCT, "Reconstruct's preparation keeps more strays: {:?}", res.strays);
    let rec = res.eval("reconstruct").unwrap();
    let f = feat(rec, "strays");
    assert!(num(f, "window_p01_mm") > -0.2, "Reconstruct pits deeper: {:?}", f.metrics);
    assert!(num(f, "inner_sheet_share") < 0.45, "Reconstruct keeps more of the stray layer: {:?}", f.metrics);
    let solid = res.eval("solid").unwrap();
    assert!(solid.topology.watertight, "{:?}", solid.topology);
    // -0.30 mm on 2026-11-28; its "inner sheet" under the whole window is the solid's made-up
    // bottom, which the wall guess puts about 1 mm under the top (from the strays).
    assert!(num(feat(solid, "strays"), "window_p01_mm") > -0.35, "Make Solid pits deeper: {:?}", feat(solid, "strays").metrics);
}

/// Known failure (2026-11-28): Reconstruct's preparation keeps about 55 % of the strays (a
/// layer under a third of the window, floating pieces, pits to -0.14 mm); Make Solid drops them
/// but measures its wall thickness from them, so the closed plate comes out about 1 mm thick
/// (its made-up bottom lies where the strays were).
#[test]
#[ignore = "known failure: laser strays (see the doc comment)"]
fn known_failure_strays_are_dropped() {
    let res = run(&mini_strays(), &RunOptions { align_check: false, solid: true, whole_scene: false, truth_isolation: false, ..Default::default() });
    print(&res);
    assert!(res.strays.after_prepare * 20 <= res.strays.after_merge, "Reconstruct's preparation keeps strays: {:?}", res.strays);
    for m in &res.evals {
        let f = feat(m, "strays");
        assert!(num(f, "inner_sheet_share") <= 0.01, "{}: a layer inside the plate: {:?}", m.mesh, f.metrics);
        assert!(num(f, "window_p01_mm") > -0.05, "{}: pits: {:?}", m.mesh, f.metrics);
    }
}

// ------------------------------------------------------------------------- the catalogue

/// Per scene: the most failing features allowed (Reconstruct, Make Solid) and the fewest probes
/// that must pass (Reconstruct, Make Solid; 97 % of what passed). Measured 2026-11-28 (second
/// run, scanner model checked against Revo's raw_preview.ply: density, normals, correlated noise,
/// sticker rings, tables with clutter, pass tilt) on `agent/synth-scenes`, with the app's
/// defaults but the passes isolated by the generator's labels (`truth_isolation`: the app's
/// isolation fails on several plates on a table and would hide the meshers; it is measured by
/// `synth_eval` without `--truth-isolation`) and placed at their true poses. Tighten them when
/// the meshers get better. Make Solid must always be watertight.
const CATALOGUE_LIMITS: &[(&str, usize, usize, usize, usize)] = &[
    ("ball_r15_marker_holes", 8, 8, 2, 29),
    ("ball_r15_markers", 5, 7, 44, 29),
    ("box_edges", 6, 6, 9, 7),
    ("cup_rim_partial", 3, 1, 60, 58),
    ("cylinder_r15_marker_holes", 7, 3, 5, 45),
    ("cylinder_r15_markers", 3, 4, 57, 51),
    ("cylinder_r65_marker_holes", 8, 1, 4, 65),
    ("cylinder_r65_markers", 1, 1, 66, 65),
    ("dome_density_steps", 4, 11, 90, 55),
    ("dome_r60_marker_holes", 10, 2, 8, 81),
    ("dome_r60_markers", 3, 4, 78, 75),
    ("dome_r60_noise_002", 2, 4, 90, 70),
    ("dome_r60_noise_005", 3, 10, 80, 39),
    ("dome_r60_noise_010", 3, 7, 79, 62),
    ("flat_laser_strays", 2, 4, 81, 57),
    ("flat_marker_holes", 9, 8, 7, 37),
    ("flat_markers", 2, 1, 78, 78),
    ("flat_plain", 1, 1, 8, 6),
    ("flat_two_pass_offset", 8, 1, 21, 82),
    ("flat_two_pass_tilt", 7, 6, 39, 49),
    ("flat_vents", 8, 11, 75, 90),
    ("grazing_cylinder_r30", 2, 4, 40, 30),
    // Added 2026-12-23 (ScanCraft's own scan noise, after the mesher's noise fixes).
    ("own_ff_box", 6, 5, 12, 15),
    ("own_ff_dome", 5, 6, 78, 71),
    ("own_ff_plate", 6, 8, 68, 60),
    ("own_ff_shell", 11, 13, 94, 95),
    // `_fine` and `_strays` added 2026-12-24 (review of the mesher's fixes for own recordings).
    ("own_ff_box_fine", 6, 6, 8, 10),
    ("own_ff_dome_fine", 9, 10, 66, 48),
    ("own_laser_box", 6, 6, 16, 16),
    ("own_laser_dome", 8, 2, 71, 88),
    ("own_laser_dome_strays", 8, 9, 77, 63),
    ("own_laser_plate", 8, 8, 61, 60),
    ("own_laser_shell", 13, 12, 92, 87),
    ("perforated_grille", 3, 2, 137, 181),
    ("plate_screws_bosses_ribs", 8, 7, 61, 64),
    ("relief_fine", 5, 5, 33, 34),
    ("saddle_marker_holes", 8, 3, 4, 60),
    ("saddle_markers", 4, 4, 51, 52),
    ("shell_on_rim", 3, 4, 66, 70),
    // Added 2026-11-30 (chain fix-solid-tilt, with the offset pair check).
    ("shell_three_pass", 9, 10, 84, 88),
    ("shell_two_pass", 12, 18, 71, 23),
    ("thin_fins", 4, 4, 12, 14),
];

#[test]
#[ignore = "needs the generated scenes: set SCANCRAFT_SYNTH_DATA (see the module docs)"]
fn synth_catalogue() {
    let Some(data) = std::env::var_os("SCANCRAFT_SYNTH_DATA") else {
        eprintln!("SCANCRAFT_SYNTH_DATA is not set; skipping");
        return;
    };
    let data = PathBuf::from(data);
    let filter = std::env::var("SCANCRAFT_SYNTH_FILTER").unwrap_or_default();
    let mut problems = Vec::new();
    for &(name, max_rec, max_solid, min_rec_probes, min_solid_probes) in CATALOGUE_LIMITS.iter().filter(|l| l.0.contains(filter.as_str())) {
        let dir: &Path = &data.join(name);
        let (res, _, _) = run_scene_dir(dir, &RunOptions { align_check: false, solid: true, whole_scene: false, truth_isolation: true, ..Default::default() }).unwrap_or_else(|e| panic!("{name}: {e}"));
        let rec = res.eval("reconstruct").expect("Reconstruct ran");
        let solid = res.eval("solid").expect("Make Solid ran");
        let fails = |m: &MeshEval| m.features.iter().filter(|f| !f.fails.is_empty()).map(|f| format!("{} ({})", f.id, f.fails.join("; "))).collect::<Vec<_>>();
        eprintln!("{name}: Reconstruct {} | Make Solid {}", crate::eval::summary_line(rec), crate::eval::summary_line(solid));
        if rec.features_failed() > max_rec {
            problems.push(format!("{name}: Reconstruct fails {} features (limit {max_rec}): {:?}", rec.features_failed(), fails(rec)));
        }
        if solid.features_failed() > max_solid {
            problems.push(format!("{name}: Make Solid fails {} features (limit {max_solid}): {:?}", solid.features_failed(), fails(solid)));
        }
        if rec.probes_passed < min_rec_probes {
            problems.push(format!("{name}: Reconstruct passes {} probes (at least {min_rec_probes})", rec.probes_passed));
        }
        if solid.probes_passed < min_solid_probes {
            problems.push(format!("{name}: Make Solid passes {} probes (at least {min_solid_probes})", solid.probes_passed));
        }
        if !solid.topology.watertight {
            problems.push(format!("{name}: Make Solid is not watertight: {:?}", solid.topology));
        }
    }
    assert!(problems.is_empty(), "{}", problems.join("\n"));
}

/// The `align_refuse` rule: a wrong pose must never be presented as a placement. The check used
/// to pass exactly the case it exists for (an unflagged placement away from the truth) and to
/// fail a correct placement; this pins the right way round.
#[test]
fn align_refusal_fails_only_a_wrong_pose_presented_as_a_placement() {
    use crate::eval::{alignment_problems, AlignExpectation, PassPlacement};

    let pass = |name: &str, placed: bool, deg: Option<f64>, mm: Option<f64>, ambiguous: bool| PassPlacement {
        name: name.into(),
        placed,
        rotation_deg: deg,
        displacement_mm: mm,
        ambiguous,
    };
    let reference = pass("outside", true, Some(0.0), Some(0.0), false);
    let check = |second: PassPlacement| alignment_problems(AlignExpectation::Refuse, &[reference.clone(), second]);
    let wrong = |ambiguous| pass("inside", true, Some(180.0), Some(112.0), ambiguous);

    // The failure the tag exists for: a wrong pose without the doubt flag.
    assert_eq!(check(wrong(false)).len(), 1, "an unflagged wrong pose must fail");
    // The same pose flagged ambiguous is a guess (the app says so), not a placement.
    assert!(check(wrong(true)).is_empty(), "a wrong pose flagged ambiguous is a guess");
    // Not placed is the measured refusal path.
    assert!(check(pass("inside", false, None, None, false)).is_empty(), "not placed is refused");
    // A correct placement is not a wrong pose: a change that recovers it must not fail the check.
    assert!(check(pass("inside", true, Some(0.3), Some(0.4), false)).is_empty(), "a correct placement is not a refusal failure");
    // An unplaced reference is a failure whatever the other pass does.
    let unplaced = PassPlacement { placed: false, ..reference.clone() };
    assert_eq!(alignment_problems(AlignExpectation::Refuse, &[unplaced, wrong(false)]).len(), 2);

    // `align_place`: every pass right and none a guess.
    let placed = pass("inside", true, Some(0.2), Some(0.3), false);
    assert!(alignment_problems(AlignExpectation::Place, &[reference.clone(), placed.clone()]).is_empty());
    assert_eq!(alignment_problems(AlignExpectation::Place, &[reference.clone(), pass("inside", true, Some(2.0), Some(3.0), false)]).len(), 1);
    assert_eq!(alignment_problems(AlignExpectation::Place, &[reference.clone(), pass("inside", true, Some(0.2), Some(0.3), true)]).len(), 1);

    // `align_unconfirmed`: the non-reference passes stay unplaced.
    assert_eq!(alignment_problems(AlignExpectation::Unconfirmed, &[reference.clone(), placed]).len(), 1);
    assert!(alignment_problems(AlignExpectation::Unconfirmed, &[reference, pass("inside", false, None, None, false)]).is_empty());

    assert_eq!(AlignExpectation::from_tags(&["shell".into(), "align_refuse".into()]), Some(AlignExpectation::Refuse));
    assert_eq!(AlignExpectation::from_tags(&["shell".into()]), None);
}

/// `align_all` returns poses in the reference pass's frame; the truth must be put there too. A
/// first pass with a pose of its own (not the identity) used to be compared the wrong way round.
#[test]
fn reference_relative_truth_takes_the_first_passs_pose_out() {
    use crate::eval::reference_relative;
    use crate::sdf::Rigid;

    let a = Rigid::axis_angle([0.0, 0.0, 1.0], 30.0, [5.0, -2.0, 1.0]);
    let b = Rigid::axis_angle([1.0, 0.0, 0.0], -20.0, [-3.0, 4.0, 0.5]);
    let rel = reference_relative(&[a, a.after(&b)]);
    assert_eq!(rel.len(), 2);
    assert_eq!(rel[0], Rigid::IDENTITY, "the reference pass's true pose is the identity");
    // `reference <- pass 1` = `a^-1 ∘ (a ∘ b)` = `b`.
    let p = glam::DVec3::new(1.0, 2.0, 3.0);
    let (want, got) = (b.apply(p), rel[1].apply(p));
    assert!((want - got).length() < 1e-9, "{want:?} != {got:?}");
    assert!(reference_relative(&[]).is_empty());
}

/// `synth_eval --cell` survives the trip to the child process and reaches Reconstruct; without it
/// the app's cell is used.
#[test]
fn the_cell_option_reaches_the_mesher() {
    let args = |list: &[&str]| list.iter().map(|a| a.to_string()).collect::<Vec<_>>();
    assert!(RunOptions::from_args(&args(&["--no-align"])).cell.is_none());
    let fine = RunOptions::from_args(&args(&["--no-align", "--no-solid", "--detail", "2.5", "--cell", "0.4"]));
    let again = RunOptions::from_args(&fine.to_args());
    assert_eq!((again.cell, again.detail), (Some(0.4), Some(2.5)));

    let quick = RunOptions { align_check: false, solid: false, ..Default::default() };
    let triangles = |o: &RunOptions| run(&mini_plate(), o).eval("reconstruct").unwrap().topology.triangles as f64;
    let ratio = triangles(&RunOptions { cell: Some(0.4), ..quick.clone() }) / triangles(&quick);
    // The count goes with the square of the cell: (0.7 / 0.4)^2 = 3.1.
    assert!((2.5..3.8).contains(&ratio), "{ratio}");
}
