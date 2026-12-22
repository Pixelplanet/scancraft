//! The flat patches of the recording, drawn: same rig, model, distance, tilt and brightness.

use crate::measure::{Measure, Noise, Patch, Plane, View};
use crate::render::{finish, sensor_frame, Exposure, Optics};
use crate::rig::SimRig;
use crate::run::Scanner;
use crate::scene::{plate, Look, Scene};
use crate::sheets::Shot;
use crate::trace::depth_source;
use glam::{DQuat, DVec3};
use rayon::prelude::*;
use scancraft_synth::Rigid;

/// Fill and room light on the paper of the recording, grey over black (measured between lines).
pub const PAPER_FILL: f64 = 25.0;

/// A plate in the patch's plane, 15 mm larger than its outline.
pub fn patch_scene(rig: &SimRig, patch: &Patch, plane: Plane, look: Look) -> Scene {
    let corners: Vec<DVec3> = patch
        .outline
        .iter()
        .map(|p| {
            let (u, v) = rig.rectify(0, p.x, p.y);
            let ray = rig.ray(0, u, v);
            ray * (plane.offset / plane.normal.dot(ray))
        })
        .collect();
    let turn = DQuat::from_rotation_arc(DVec3::Z, plane.normal);
    let local: Vec<DVec3> = corners.iter().map(|c| turn.inverse() * *c).collect();
    let lo = local.iter().fold(DVec3::INFINITY, |a, b| a.min(*b));
    let hi = local.iter().fold(DVec3::NEG_INFINITY, |a, b| a.max(*b));
    let half = 0.5 * (hi - lo) + DVec3::splat(15.0);
    Scene::new(&patch.name, plate(half.x, half.y, 2.0), Rigid::new(turn, turn * (0.5 * (lo + hi))), true, move |_, _| look)
}

/// The recording's numbers for drawn pairs of the same patches: every speckle seed gives two
/// frames that differ only in sensor noise.
pub fn simulate(scanner: &Scanner, patches: &[(Patch, Look)], shot: Shot, optics: &Optics, seeds: u64) -> (Measure, Noise) {
    let mut total = (Measure::default(), Noise::default());
    for (i, (patch, look)) in patches.iter().enumerate() {
        let scene = patch_scene(&scanner.rig, patch, patch.plane.expect("a patch with a plane"), *look);
        let clean = scanner.draw(&scene, shot, optics, PAPER_FILL);
        let runs: Vec<(Measure, Noise)> = (0..seeds)
            .into_par_iter()
            .map(|seed| {
                let view = |frame: u64| {
                    let e = Exposure { shot, fill: PAPER_FILL, scene_seed: 100 * seed + i as u64, frame_seed: 1000 * seed + 10 * i as u64 + frame };
                    let f = sensor_frame(&scanner.rig, shot, &finish(&clean, optics, &e), frame);
                    View::new(&mut depth_source(crate::render::pattern_of(shot), &scanner.model), &f).expect("a laser frame")
                };
                let (a, b) = (view(0), view(1));
                let (mut m, mut n) = (Measure::default(), Noise::default());
                m.add(&b, Some(&a), patch);
                n.add(&a, &b, patch);
                (m, n)
            })
            .collect();
        for (m, n) in &runs {
            total.0.merge(m);
            total.1.merge(n);
        }
    }
    total
}
