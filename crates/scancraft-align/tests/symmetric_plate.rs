//! Auto Align on a flat plate scanned twice with an overlap: the plate has a symmetric outline
//! (a 100 x 80 mm rectangle with 4 mm edges), so one placement of the second pass is also
//! (nearly) right half way round; only the stickers (0.4 mm discs at asymmetric places) tell
//! them apart. Before the fine-conflict ranking and the symmetric alternatives, `align_robust`
//! returned the half-turned placement (rotation error 180 degrees).
//!
//! Public API only, so the test also builds against older versions of the crate.

use glam::{Quat, Vec3};
use scancraft_align::cloud::Rng;
use scancraft_align::{align_robust, rigid, Oriented, PassCloud, RobustConfig};
use scancraft_core::Transform;

/// Sticker discs of the plate (centre x, y; radius 5 mm; 0.4 mm proud).
const ALL_STICKERS: [(f32, f32); 6] = [(-31.0, 22.0), (-12.0, -18.0), (6.0, 9.0), (18.0, -27.0), (33.0, 14.0), (41.0, -30.0)];

/// The plate's points inside `keep` (plate frame): the top with the stickers, and the four edges.
fn plate(keep: impl Fn(f32) -> bool, seed: u64) -> Vec<Oriented> {
    plate_with(keep, seed, &ALL_STICKERS)
}

fn plate_with(keep: impl Fn(f32) -> bool, seed: u64, stickers: &[(f32, f32)]) -> Vec<Oriented> {
    let mut rng = Rng::new(seed);
    let mut out: Vec<Oriented> = Vec::new();
    for _ in 0..(100.0 * 80.0 / 0.16) as usize {
        let (x, y) = (-50.0 + rng.unit() * 100.0, -40.0 + rng.unit() * 80.0);
        if !keep(x) {
            continue;
        }
        let proud = stickers.iter().any(|&(sx, sy)| (x - sx).hypot(y - sy) < 5.0);
        out.push((Vec3::new(x, y, if proud { 0.4 } else { 0.0 } + 0.02 * rng.normal()), Vec3::Z));
    }
    // The edges, 4 mm tall.
    for _ in 0..1500 {
        let (t, z) = (rng.unit(), -4.0 * rng.unit());
        for (p, n) in [
            (Vec3::new(-50.0 + 100.0 * t, -40.0, z), -Vec3::Y),
            (Vec3::new(-50.0 + 100.0 * t, 40.0, z), Vec3::Y),
            (Vec3::new(-50.0, -40.0 + 80.0 * t, z), -Vec3::X),
            (Vec3::new(50.0, -40.0 + 80.0 * t, z), Vec3::X),
        ] {
            if keep(p.x) {
                out.push((p, n));
            }
        }
    }
    out
}

fn in_frame(points: &[Oriented], pose: &Transform) -> PassCloud {
    let m = pose.to_mat4();
    PassCloud { points: points.iter().map(|&(p, n)| (m.transform_point3(p), pose.rotation * n)).collect(), ..Default::default() }
}

#[test]
fn a_plate_scanned_in_two_halves_is_not_placed_half_way_round() {
    let left = PassCloud { points: plate(|x| x <= 20.0, 1), ..Default::default() };
    // The right pass lives in a frame of its own: turned 70 degrees and moved.
    let own = rigid(Quat::from_rotation_z(70f32.to_radians()), Vec3::new(12.0, -30.0, 0.0));
    let right = in_frame(&plate(|x| x >= -20.0, 2), &own);
    let truth = own.inverse();
    let found = align_robust(&right, &left, &RobustConfig::default()).expect("aligned");
    let t = found.transform();
    let rot = scancraft_align::rotation_angle(t.rotation, truth.rotation).to_degrees();
    let probe: Vec<Vec3> = right.points.iter().step_by(40).map(|p| p.0).collect();
    let disp = scancraft_align::rms_displacement_on(&t, &truth, &probe);
    for c in found.candidates.iter().chain(&found.alternatives) {
        let r = scancraft_align::rotation_angle(c.alignment.transform.rotation, truth.rotation).to_degrees();
        let d = scancraft_align::rms_displacement_on(&c.alignment.transform, &truth, &probe);
        eprintln!("  score {:.3} {:?} err {r:.2} deg {d:.2} mm conflict {:.3} {:?} ov {:.3} rmse {:.3}", c.score(), c.verdict(), c.fine.conflict, c.symmetry, c.alignment.quality.overlap, c.alignment.quality.rmse_mm);
    }
    eprintln!("rotation error {rot:.2} deg, displacement {disp:.2} mm, verdict {:?}", found.verdict());
    assert!(rot < 1.0 && disp < 1.5, "rotation error {rot:.2} deg, displacement {disp:.2} mm");
    // The stickers decide it clearly: the flipped placement is no rival.
    assert!(!found.ambiguous(), "{:?}", found.ambiguity.map(|a| a.ratio));
}

/// The same plate without stickers: nothing tells the half-turned placement from the right one,
/// and the result must say so (it used to say Good).
#[test]
fn a_plate_without_stickers_is_ambiguous() {
    let left = PassCloud { points: plate_with(|x| x <= 20.0, 3, &[]), ..Default::default() };
    let own = rigid(Quat::from_rotation_z(70f32.to_radians()), Vec3::new(12.0, -30.0, 0.0));
    let right = in_frame(&plate_with(|x| x >= -20.0, 4, &[]), &own);
    let found = align_robust(&right, &left, &RobustConfig::default()).expect("aligned");
    eprintln!("ambiguity {:?}, verdict {:?}", found.ambiguity.map(|a| (a.ratio, a.agreement)), found.verdict());
    assert!(found.ambiguous(), "{:?}", found.verdict());
}
