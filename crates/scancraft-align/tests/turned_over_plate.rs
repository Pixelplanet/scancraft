//! Auto Align of a plate scanned on its top face and then turned over and scanned on its bottom
//! face. The two passes share only the 3 mm edge strips: the true placement puts the bottom pass's
//! face 3 mm below the top pass's (a wall), while its mirror image, the bottom face laid onto the
//! top face, overlaps far more and differs only in where the stickers sit. The true placement
//! ranks below the mirror image (the wall is weaker evidence than overlap), so the result has to
//! say that it is a guess. This test records that behaviour; it does not guard the grazing-aware rival test (the unit test `rival_ratio` in `global.rs` and the `synth_align` numbers of the report do). (On this
//! hand-built plate the symmetric alternatives flagged it before the grazing-aware rival test as
//! well; the synthetic scenes of `synth_align` that the new rule changes are in
//! `docs/reports/2026-11-29-align-all.md`.)
//!
//! Public API only, so the test also builds against older versions of the crate.

use glam::{Quat, Vec3};
use scancraft_align::cloud::Rng;
use scancraft_align::{align_robust, rigid, rotation_angle, Oriented, PassCloud, RobustConfig};
use scancraft_core::Transform;

const LENGTH: f32 = 100.0;
const WIDTH: f32 = 80.0;
const THICKNESS: f32 = 3.0;
const NOISE_MM: f32 = 0.03;
const STICKER_MM: f32 = 0.4;
/// Sticker discs (centre x, y in the pass's own face coordinates; radius 5 mm): the top face and
/// the bottom face carry different ones.
const TOP_STICKERS: [(f32, f32); 4] = [(-31.0, 22.0), (-12.0, -18.0), (18.0, -27.0), (33.0, 14.0)];
const BOTTOM_STICKERS: [(f32, f32); 4] = [(-22.0, -24.0), (9.0, 12.0), (28.0, -9.0), (-36.0, 5.0)];

/// Through holes (centre x, y in face coordinates; radius 1.5 mm) on a 6 mm grid that is symmetric
/// about both axes, like the vents of a grille: the plate looks the same from either face.
fn holes(pitch: f32) -> Vec<(f32, f32)> {
    if pitch <= 0.0 {
        return Vec::new();
    }
    (-7..=7).flat_map(|i| (-5..=5).map(move |j| (i as f32 * pitch, j as f32 * pitch))).collect()
}

/// A notch in the right edge, symmetric about the x axis: turning the plate over about that axis
/// keeps it where it is, spinning it half way round does not.
fn in_notch(x: f32, y: f32) -> bool {
    x > LENGTH / 2.0 - 10.0 && y.abs() < 8.0
}

/// One face of the plate with its stickers (face at z = 0, normal +z) and the four edge strips
/// running down to z = -THICKNESS: what a scanner looking at that face measures.
fn face_pass(seed: u64, stickers: &[(f32, f32)], pitch: f32) -> Vec<Oriented> {
    let mut rng = Rng::new(seed);
    let mut out: Vec<Oriented> = Vec::new();
    for _ in 0..(LENGTH * WIDTH / 0.16) as usize {
        let (x, y) = (-LENGTH / 2.0 + rng.unit() * LENGTH, -WIDTH / 2.0 + rng.unit() * WIDTH);
        if in_notch(x, y) {
            continue;
        }
        if holes(pitch).iter().any(|&(hx, hy)| (x - hx).hypot(y - hy) < 1.5) {
            continue;
        }
        let proud = stickers.iter().any(|&(sx, sy)| (x - sx).hypot(y - sy) < 5.0);
        out.push((Vec3::new(x, y, if proud { STICKER_MM } else { 0.0 } + NOISE_MM * rng.normal()), Vec3::Z));
    }
    for _ in 0..1500 {
        let (t, z) = (rng.unit(), -THICKNESS * rng.unit());
        for (p, n) in [
            (Vec3::new(-LENGTH / 2.0 + LENGTH * t, -WIDTH / 2.0, z), -Vec3::Y),
            (Vec3::new(-LENGTH / 2.0 + LENGTH * t, WIDTH / 2.0, z), Vec3::Y),
            (Vec3::new(-LENGTH / 2.0, -WIDTH / 2.0 + WIDTH * t, z), -Vec3::X),
            (Vec3::new(LENGTH / 2.0, -WIDTH / 2.0 + WIDTH * t, z), Vec3::X),
        ] {
            if !in_notch(p.x, p.y) && !(p.x > LENGTH / 2.0 - 1e-3 && p.y.abs() < 8.0) {
                out.push((p + Vec3::new(NOISE_MM * rng.normal(), NOISE_MM * rng.normal(), 0.0), n));
            }
        }
        // The walls of the notch.
        let (u, z) = (rng.unit(), -THICKNESS * rng.unit());
        out.push((Vec3::new(LENGTH / 2.0 - 10.0, -8.0 + 16.0 * u, z), Vec3::X));
        out.push((Vec3::new(LENGTH / 2.0 - 10.0 + 10.0 * u, 8.0, z), -Vec3::Y));
        out.push((Vec3::new(LENGTH / 2.0 - 10.0 + 10.0 * u, -8.0, z), Vec3::Y));
    }
    // The walls of the holes.
    for &(hx, hy) in &holes(pitch) {
        for k in 0..60 {
            let (a, z) = (k as f32 * 0.1047 + 0.02 * rng.unit(), -THICKNESS * rng.unit());
            let n = Vec3::new(-a.cos(), -a.sin(), 0.0);
            out.push((Vec3::new(hx + 1.5 * a.cos(), hy + 1.5 * a.sin(), z) + n * (NOISE_MM * rng.normal()), n));
        }
    }
    out
}

fn in_frame(points: &[Oriented], pose: &Transform) -> PassCloud {
    let m = pose.to_mat4();
    PassCloud { points: points.iter().map(|&(p, n)| (m.transform_point3(p), pose.rotation * n)).collect(), ..Default::default() }
}

/// (rotation error in degrees against the truth, ambiguous, verdict) of aligning the bottom pass
/// to the top pass. The top pass lives in the plate frame; the bottom pass in a frame of its own,
/// the plate turned over about the x axis (its face at z = -THICKNESS in the plate frame) and
/// then spun and moved.
fn align_turned_over(seed: u64, pitch: f32, top_stickers: &[(f32, f32)], bottom_stickers: &[(f32, f32)]) -> (f32, bool, scancraft_align::Verdict) {
    let top = PassCloud { points: face_pass(seed, top_stickers, pitch), ..Default::default() };
    // plate frame <- bottom face frame
    let over = rigid(Quat::from_rotation_x(std::f32::consts::PI), Vec3::new(0.0, 0.0, -THICKNESS));
    // bottom pass frame <- bottom face frame: the scanner's own frame, spun and moved
    let own = rigid(Quat::from_rotation_z(0.9), Vec3::new(17.0, -9.0, 4.0));
    let bottom = in_frame(&face_pass(seed + 1, bottom_stickers, pitch), &own);
    let truth = scancraft_align::compose(&over, &own.inverse());
    let found = align_robust(&bottom, &top, &RobustConfig::default()).expect("aligned");
    let t = found.transform();
    if let Some(a) = &found.ambiguity {
        eprintln!("   ambiguity {:.2}: rival {:?} {:.1} deg off truth, {:.1} deg / {:.1} mm from the best", a.ratio, a.rival.symmetry, rotation_angle(a.rival.alignment.transform.rotation, truth.rotation).to_degrees(), a.agreement.rotation_deg, a.agreement.offset_mm);
    }
    (rotation_angle(t.rotation, truth.rotation).to_degrees(), found.ambiguous(), found.verdict())
}

/// A wrong placement of a plate turned over must at least say so.
#[test]
fn a_plate_turned_over_is_either_placed_right_or_flagged() {
    let (rot, ambiguous, verdict) = align_turned_over(31, 0.0, &TOP_STICKERS, &BOTTOM_STICKERS);
    eprintln!("rotation error {rot:.1} deg, ambiguous {ambiguous}, verdict {verdict:?}");
    assert!(rot < 5.0 || ambiguous, "placed {rot:.1} deg off and reported as clear ({verdict:?})");
}

/// Variants of the plate (hole grids, sticker sets, noise seeds): `cargo test --release -p
/// scancraft-align --test turned_over_plate -- --ignored --nocapture`.
#[test]
#[ignore]
fn scan_variants() {
    for pitch in [0.0, 6.0, 9.0] {
        for seed in [31u64, 41] {
            for (top, bottom) in [(&TOP_STICKERS[..], &BOTTOM_STICKERS[..]), (&TOP_STICKERS[..], &[][..]), (&TOP_STICKERS[..2], &BOTTOM_STICKERS[..2])] {
                let (rot, ambiguous, verdict) = align_turned_over(seed, pitch, top, bottom);
                eprintln!("pitch {pitch} seed {seed} stickers {}/{}: rotation error {rot:.1} deg, ambiguous {ambiguous}, {verdict:?}", top.len(), bottom.len());
            }
        }
    }
}
