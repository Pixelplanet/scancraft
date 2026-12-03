//! End-to-end `align_robust` on the through-wall opening scenes: the two held-out two-face
//! plates (the check must reject the half turn) and the two same-side overlapping passes (the
//! check must not demote the right placement). The unit tests in `scancraft-align` cover the
//! opening metric and the two promotion rules; this covers the library's default placement, which
//! the crate's own synthetic clouds cannot build (they have no through-openings).
//!
//! ```text
//! cargo test --release -p scancraft-synth --test align_two_face -- --ignored --nocapture
//! ```
//!
//! The scenes are generated into a temporary folder from the catalogue, so the test needs no
//! data set; it is `#[ignore]` because a full-size scene takes seconds to scan.

use std::path::Path;

use glam::Vec3;
use scancraft_core::{Point3D, Transform};
use scancraft_synth::app_pipeline as app;
use scancraft_synth::scenes;
use scancraft_synth::write;

/// Rotation (deg) and RMS displacement (mm) of `found` against `truth` over `points`.
fn pose_error(found: &Transform, truth: &Transform, points: &[Point3D]) -> (f64, f64) {
    let step = (points.len() / 5000).max(1);
    let probe: Vec<Vec3> = points.iter().step_by(step).map(|p| Vec3::from(p.position)).collect();
    (
        scancraft_align::rotation_angle(found.rotation, truth.rotation).to_degrees() as f64,
        scancraft_align::rms_displacement_on(found, truth, &probe) as f64,
    )
}

/// Generates `name` into `root`, then the app's default (`align_robust`) placement of its second
/// pass against the first: the pose error and whether the result is flagged ambiguous.
fn place_second_pass(root: &Path, name: &str) -> (f64, f64, bool) {
    let scene = scenes::build(name, &scenes::Options::default()).unwrap_or_else(|| panic!("no scene {name}"));
    let options = write::Options { reference_mesh: false, ..write::Options::default() };
    let generated = write::generate(&scene, root, &options).unwrap_or_else(|e| panic!("generate {name}: {e}"));
    let dir = generated.dir;
    let truth = generated.truth;
    let passes = app::load_passes(&dir, &truth).unwrap_or_else(|e| panic!("load {name}: {e}"));
    assert!(passes.len() >= 2, "{name} has {} passes", passes.len());
    let isolations: Vec<app::Isolation> = passes
        .iter()
        .map(|p| {
            let cut = app::plane_cut(&p.points, 0.5);
            app::isolate_after_cut(&p.points, &cut).0
        })
        .collect();
    let poses: Vec<Transform> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
    let placed = app::place(&passes, &isolations, &poses, false);
    let mut moving = placed[1].clone();
    moving.transform = Transform::default();
    let robust = app::auto_align_full(&moving, &placed[0]).unwrap_or_else(|e| panic!("align {name}: {e}"));
    let (rot, t) = pose_error(&robust.transform(), &poses[1], &passes[1].points);
    println!("{name}: default {rot:.2} deg / {t:.2} mm, ambiguous {}", robust.ambiguous());
    let _ = std::fs::remove_dir_all(&dir);
    (rot, t, robust.ambiguous())
}

#[test]
#[ignore = "generates full-size synthetic scans (seconds each); run with --ignored"]
fn the_two_face_plates_are_placed_right_and_the_same_side_controls_are_not_moved() {
    let root = std::env::temp_dir().join(format!("scancraft-align-two-face-{}", std::process::id()));
    std::fs::create_dir_all(&root).expect("temp dir");
    for name in ["heldout_faces_a", "heldout_faces_b"] {
        let (rot, t, _) = place_second_pass(&root, name);
        assert!(rot < 1.0 && t < 2.0, "{name}: {rot:.2} deg / {t:.2} mm, the fold was not rejected");
    }
    for name in ["flat_vents_same_side", "perforated_grille_same_side"] {
        let (rot, t, _) = place_second_pass(&root, name);
        assert!(rot < 1.0 && t < 2.0, "{name}: {rot:.2} deg / {t:.2} mm, the same-side passes were moved");
    }
    let _ = std::fs::remove_dir_all(&root);
}
