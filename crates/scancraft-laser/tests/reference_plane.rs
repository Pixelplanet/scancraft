//! A static scene (a scanner standing in front of a desk with a ball on it), built from exact
//! geometry: laser planes of two families, the desk, the ball, and for every line stretch the
//! true pairing plus "ghost" pairings (the stretch paired with a neighbouring right line: its
//! points scaled about the camera, lying on a plane of their own).
//!
//! Checks the reference plane search, the ghost classification, the agreement of a plane set
//! with the reference plane, and the calibration on this scene: the calibration used to count the
//! same stretch of every frame as new evidence and accepted ghost planes.

use glam::Vec3;
use scancraft_laser::planes::{CalibrationParams, FrameCandidates, LaserPlane, LaserPlaneSet};
use scancraft_laser::reference::{agreement, classify, find_reference_plane, judge, plane_fit_residuals, search_reference_planes, Pairing};
use scancraft_laser::{should_save, LaserParams};
use scancraft_laser::stereo::Candidate;

const DESK_N: Vec3 = Vec3::new(0.0724, 0.9134, 0.4006);
const DESK_D: f32 = 123.8;
const BALL_C: Vec3 = Vec3::new(10.0, 10.0, 205.0);
const BALL_R: f32 = 28.0;

fn unit(v: Vec3) -> Vec3 {
    v.normalize()
}

/// Light planes of one family: normals fan about the optical axis' direction like the POP 4's,
/// each passing within reach of the ball.
fn light_planes(family: i8, count: usize) -> Vec<(Vec3, f32)> {
    (0..count)
        .map(|k| {
            let a = 0.08 * k as f32;
            let n = unit(Vec3::new(0.85 - 0.02 * k as f32, family as f32 * (0.35 + a), 0.02 * k as f32 - 0.05));
            // The plane passes the ball's centre at a signed distance within +-0.7 R.
            let d = n.dot(BALL_C) + (k as f32 - 2.0) * 0.18 * BALL_R;
            (n, d)
        })
        .collect()
}

/// Points of the plane (n, d) on the desk: a straight stretch.
fn desk_line(n: Vec3, d: f32) -> Vec<Vec3> {
    let dir = unit(n.cross(DESK_N));
    // A point on both planes with dir . p = 0.
    let m = glam::Mat3::from_cols(n, DESK_N, dir).transpose();
    let p0 = m.inverse() * Vec3::new(d, DESK_D, 0.0);
    (-30..=30).map(|i| p0 + dir * (1.5 * i as f32)).collect()
}

/// Points of the plane on the ball's front: a curved stretch.
fn ball_arc(n: Vec3, d: f32) -> Vec<Vec3> {
    let h = d - n.dot(BALL_C);
    let r = (BALL_R * BALL_R - h * h).sqrt();
    let centre = BALL_C + n * h;
    // The half of the circle that faces the camera.
    let u = unit(Vec3::NEG_Z - n * Vec3::NEG_Z.dot(n));
    let v = n.cross(u);
    (0..60)
        .map(|i| {
            let t = -1.2 + 2.4 * i as f32 / 59.0;
            centre + (u * t.cos() + v * t.sin()) * r
        })
        .collect()
}

/// `hidden`: planes (by index) whose true right line is not visible: only ghost pairings exist.
fn frames(count: usize, with_ghosts: bool, hidden: &[usize]) -> Vec<FrameCandidates> {
    frames_with_rival(count, with_ghosts, hidden, None)
}

/// As [`frames`]; `rival = Some((scale, percent))` adds, for `percent` of the desk stretches, one
/// more pairing with the depth scaled about the camera by `scale`. The rival's plane (the desk
/// plane's offset times `scale`) then carries about `percent` of the desk's support: the case
/// where a ghost plane is nearly as well supported as the real surface.
fn frames_with_rival(count: usize, with_ghosts: bool, hidden: &[usize], rival: Option<(f32, usize)>) -> Vec<FrameCandidates> {
    let mut seed = 7u32;
    let mut noise = move || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        ((seed >> 8) as f32 / 16_777_216.0 - 0.5) * 0.04
    };
    let mut out = Vec::new();
    for f in 0..count {
        let family: i8 = if f % 2 == 0 { 1 } else { -1 };
        let mut candidates = Vec::new();
        for (k, (n, d)) in light_planes(family, 6).into_iter().enumerate() {
            // Chain ids: even = the desk line, odd = the ball arc.
            for (kind, points) in [desk_line(n, d), ball_arc(n, d)].into_iter().enumerate() {
                let chain = 2 * k + kind;
                let mut right = usize::from(hidden.contains(&k)); // right 0 is the true pairing
                let mut push = |pts: Vec<Vec3>, candidates: &mut Vec<Candidate>| {
                    let pts: Vec<Vec3> = pts.into_iter().map(|p| p + Vec3::new(noise(), noise(), noise())).collect();
                    candidates.push(Candidate { left: chain, right, pixels: vec![(0.0, 0.0); pts.len()], points: pts });
                    right += 1;
                };
                if !hidden.contains(&k) {
                    push(points.clone(), &mut candidates);
                }
                if let (Some((scale, percent)), 0) = (rival, kind) {
                    if (chain * 37 + f * 11) % 100 < percent {
                        push(points.iter().map(|p| *p * scale).collect(), &mut candidates);
                    }
                }
                if with_ghosts {
                    // Neighbouring right lines: depth scaled about the camera. The true pairing
                    // exists for every stretch, a ghost only for most of them.
                    for (j, s) in [0.86f32, 0.93, 1.08, 1.17].into_iter().enumerate() {
                        if (chain * 7 + j * 5 + usize::from(family < 0)) % 4 < 2 {
                            push(points.iter().map(|p| *p * s).collect(), &mut candidates);
                        }
                    }
                }
            }
        }
        let families = vec![family; candidates.len()];
        out.push(FrameCandidates { candidates, families });
    }
    out
}

fn truth() -> LaserPlaneSet {
    let mut planes = Vec::new();
    for family in [1i8, -1] {
        for (n, d) in light_planes(family, 6) {
            planes.push(LaserPlane { normal: n.to_array(), offset: d, family, support: 10 });
        }
    }
    LaserPlaneSet { planes }
}

#[test]
fn the_desk_is_found_and_ghost_pairings_are_told_apart() {
    let frames = frames(24, true, &[5]);
    let r = find_reference_plane(&frames, 0.5).expect("a reference plane");
    let cos = r.normal.dot(DESK_N).abs();
    assert!(cos > 0.9995, "normal {:?} (cos {cos})", r.normal);
    assert!((r.offset.abs() - DESK_D).abs() < 0.5, "offset {}", r.offset);
    assert!(r.chains[0] >= 12 && r.chains[1] >= 12, "{:?}", r.chains);
    let classes = classify(&frames, &r, 0.5);
    for (f, cls) in frames.iter().zip(&classes) {
        for (c, class) in f.candidates.iter().zip(cls) {
            // right == 0 is the true pairing of every stretch (except plane 5's); desk stretches are even chain ids
            // (desk line first, then the ball arc).
            let desk_chain = c.left % 2 == 0;
            let expect = match (desk_chain, c.right) {
                (true, 0) if c.left / 2 != 5 => Pairing::OnReference,
                (true, _) if c.left / 2 == 5 => Pairing::Unrelated, // plane 5's true pairing is hidden
                (true, _) => Pairing::Ghost,
                (false, _) => Pairing::Unrelated,
            };
            assert_eq!(*class, expect, "chain {} right {}", c.left, c.right);
        }
    }
}

#[test]
fn no_reference_plane_in_a_scene_without_a_flat_surface_of_both_families() {
    // Only the ball: curved stretches, no plane carries many of them.
    let mut f = frames(24, true, &[]);
    for fr in f.iter_mut() {
        let keep: Vec<usize> = (0..fr.candidates.len()).filter(|&i| fr.candidates[i].left % 2 == 1).collect();
        fr.candidates = keep.iter().map(|&i| fr.candidates[i].clone()).collect();
        fr.families = keep.iter().map(|&i| fr.families[i]).collect();
    }
    assert!(find_reference_plane(&f, 0.5).is_none());
}

#[test]
fn a_plane_set_is_judged_by_the_desk_lines_it_pairs() {
    let frames = frames(24, true, &[5]);
    let r = find_reference_plane(&frames, 0.5).unwrap();
    let good = agreement(&truth(), &frames, &r, 0.5, 0.85);
    assert!(good.agree >= 100 && good.contradict == 0 && !good.is_wrong(), "{good:?}");
    // The same planes scaled about the camera are the ghost planes: every desk line pairs with
    // its ghost.
    let ghosts = LaserPlaneSet { planes: truth().planes.iter().map(|p| LaserPlane { offset: p.offset * 0.93, ..*p }).collect() };
    let bad = agreement(&ghosts, &frames, &r, 0.5, 0.85);
    assert!(bad.is_wrong() && bad.agree < bad.contradict, "{bad:?}");
}

/// Planes of `set` that are within a degree and half a millimetre of a true plane.
fn matches_truth(set: &LaserPlaneSet) -> (usize, usize) {
    let t = truth();
    let right = set
        .planes
        .iter()
        .filter(|p| {
            t.planes.iter().any(|q| {
                let (pn, qn) = (Vec3::from(p.normal), Vec3::from(q.normal));
                p.family == q.family && pn.dot(qn) > 0.9998 && (p.offset - q.offset).abs() < 0.5
            })
        })
        .count();
    (right, set.planes.len() - right)
}

#[test]
fn calibration_on_a_static_scene_gives_only_true_planes() {
    let frames = frames(24, true, &[5]);
    let set = LaserPlaneSet::calibrate(&frames, &CalibrationParams::reference_aware());
    let (right, wrong) = matches_truth(&set);
    assert!(right >= 4, "only {right} true planes: {set:?}");
    assert_eq!(wrong, 0, "ghost planes calibrated: {set:?}");
}

#[test]
fn the_default_calibration_counts_a_static_stretch_in_every_frame_and_accepts_ghost_planes() {
    let frames = frames(24, true, &[5]);
    let set = LaserPlaneSet::calibrate(&frames, &CalibrationParams::default());
    let (_, wrong) = matches_truth(&set);
    assert!(wrong >= 1, "the old calibration is expected to accept ghost planes on this scene: {set:?}");
}

#[test]
fn the_judgement_before_saving_a_calibration_flags_a_ghost_set_and_spares_a_true_one() {
    // What `LaserLineDepth::process` does before it writes an online calibration to the cache.
    let frames = frames(24, true, &[5]);
    let ghosts = LaserPlaneSet { planes: truth().planes.iter().map(|p| LaserPlane { offset: p.offset * 0.93, ..*p }).collect() };
    let (_, bad) = judge(&ghosts, &frames, 0.5, 0.85).expect("a reference plane in view");
    assert!(bad.is_wrong(), "{bad:?}");
    let (_, good) = judge(&truth(), &frames, 0.5, 0.85).expect("a reference plane in view");
    assert!(!good.is_wrong() && good.agree >= 100, "{good:?}");
    // A set that mixes true and ghost planes (what the default calibration makes here) picks the
    // true pairing of most desk chains, so it is not flagged: the judgement catches sets that are
    // mostly ghosts, not every impurity.
    let mixed = LaserPlaneSet::calibrate(&frames, &CalibrationParams::default());
    let (_, m) = judge(&mixed, &frames, 0.5, 0.85).expect("a reference plane in view");
    assert!(m.agree > m.contradict, "{m:?}");
    // No flat surface of both families (moving scanner): no verdict, so the set is saved as before.
    assert!(judge(&ghosts, &frames[..2], 0.5, 0.85).is_none());
}

fn params() -> LaserParams {
    LaserParams { plane_tolerance_mm: 0.5, min_plane_fraction: 0.85, ..LaserParams::default() }
}

/// The ghost plane of the desk at `RIVAL_SCALE`, as a plane set a still-scene calibration might
/// produce: every desk line pairs with its rival.
const RIVAL_SCALE: f32 = 0.9;

fn rival_set() -> LaserPlaneSet {
    LaserPlaneSet { planes: truth().planes.iter().map(|p| LaserPlane { offset: p.offset * RIVAL_SCALE, ..*p }).collect() }
}

#[test]
fn the_cache_gate_refuses_a_ghost_set_and_saves_a_true_one() {
    let frames = frames(24, true, &[5]);
    let ghosts = LaserPlaneSet { planes: truth().planes.iter().map(|p| LaserPlane { offset: p.offset * 0.93, ..*p }).collect() };
    assert!(!should_save(&ghosts, &frames, &params()), "a ghost set made from a still scene must not be cached");
    assert!(should_save(&truth(), &frames, &params()));
}

#[test]
fn the_cache_gate_saves_when_there_are_too_few_frames_or_no_flat_surface() {
    let ghosts = LaserPlaneSet { planes: truth().planes.iter().map(|p| LaserPlane { offset: p.offset * 0.93, ..*p }).collect() };
    let few = frames(24, true, &[5]);
    // Two frames: too few of each family for a search, so no verdict and the set is saved as before.
    assert!(should_save(&ghosts, &few[..2], &params()));
    assert!(should_save(&ghosts, &[], &params()));
    // Only the ball (no flat surface of both families): no verdict.
    let mut ball = frames(24, true, &[]);
    for fr in ball.iter_mut() {
        let keep: Vec<usize> = (0..fr.candidates.len()).filter(|&i| fr.candidates[i].left % 2 == 1).collect();
        fr.candidates = keep.iter().map(|&i| fr.candidates[i].clone()).collect();
        fr.families = keep.iter().map(|&i| fr.families[i]).collect();
    }
    assert!(should_save(&ghosts, &ball, &params()));
}

#[test]
fn a_rival_plane_with_most_of_the_desks_support_gives_no_verdict_and_the_set_is_saved_unflagged() {
    for percent in [100, 90, 80] {
        let frames = frames_with_rival(24, true, &[5], Some((RIVAL_SCALE, percent)));
        let s = search_reference_planes(&frames, 0.5).expect("the support rule is met by both planes");
        let r = s.runner_up.expect("the rival plane is found as the runner-up");
        assert!((r.offset.abs() - DESK_D * RIVAL_SCALE).abs() < 1.0 || (s.best.offset.abs() - DESK_D * RIVAL_SCALE).abs() < 1.0, "{s:?}");
        let ratio = s.best.weaker_support() as f32 / r.weaker_support() as f32;
        assert!(ratio < 1.5, "{percent} %: ratio {ratio} ({s:?})");
        assert!(!s.is_clear(), "{percent} %: {s:?}");
        assert!(find_reference_plane(&frames, 0.5).is_none(), "{percent} %");
        assert!(judge(&rival_set(), &frames, 0.5, 0.85).is_none(), "{percent} %: no verdict, so not flagged");
        assert!(should_save(&rival_set(), &frames, &params()), "{percent} %: no verdict, saved as before");
    }
}

#[test]
fn a_rival_plane_with_half_the_support_loses_clearly() {
    let frames = frames_with_rival(24, true, &[5], Some((RIVAL_SCALE, 40)));
    let s = search_reference_planes(&frames, 0.5).unwrap();
    assert!(s.is_clear(), "{s:?}");
    assert!(s.best.normal.dot(DESK_N).abs() > 0.9995 && (s.best.offset.abs() - DESK_D).abs() < 0.5, "{s:?}");
    // With a clear desk the rival set is judged (and refused).
    assert!(!should_save(&rival_set(), &frames, &params()));
}

#[test]
fn fit_residuals_measure_how_tightly_the_matches_lie_on_their_planes() {
    let frames = frames(12, false, &[]);
    let tight = plane_fit_residuals(&truth(), &frames, 0.5, 0.85);
    assert!(tight.iter().all(|r| r.stretches > 0 && r.rms_mm < 0.05), "{tight:?}");
    // Every plane 0.3 mm off: the matches still pass the tolerance but the residual shows it.
    let off = LaserPlaneSet { planes: truth().planes.iter().map(|p| LaserPlane { offset: p.offset + 0.3, ..*p }).collect() };
    let loose = plane_fit_residuals(&off, &frames, 0.5, 0.85);
    assert!(loose.iter().all(|r| r.stretches > 0 && (r.rms_mm - 0.3).abs() < 0.05), "{loose:?}");
}

/// The same scene seen by a scanner that moves between frames: every frame's points are
/// carried by its own rigid motion, so the desk is a different plane in every frame.
fn moving_scene(count: usize) -> Vec<FrameCandidates> {
    let mut out = frames(count, true, &[5]);
    for (i, f) in out.iter_mut().enumerate() {
        let a = 0.045 * i as f32;
        let rot = glam::Mat3::from_rotation_y(a) * glam::Mat3::from_rotation_x(0.6 * a);
        let shift = Vec3::new(9.0 * (a * 3.0).sin(), 7.0 * (a * 2.0).cos(), 14.0 * a);
        for c in f.candidates.iter_mut() {
            for p in c.points.iter_mut() {
                *p = rot * *p + shift;
            }
        }
    }
    out
}

#[test]
fn a_moving_scanner_gives_no_reference_plane_and_the_gate_saves_the_set() {
    let frames = moving_scene(24);
    // The search gives up after 200 seeds (8 ms instead of 100 ms here, same answer).
    assert!(find_reference_plane(&frames, 0.5).is_none());
    assert!(search_reference_planes(&frames, 0.5).is_none());
    assert!(should_save(&rival_set(), &frames, &params()));
}

/// A true but sparse desk: two desk stretches per frame (about 10 % of the candidates, the
/// acceptance rule's 2 chains per frame just met) among many straight stretches that lie on no
/// common plane. The early exit of the search must not mistake this for "no desk in view".
fn sparse_desk_scene(count: usize) -> Vec<FrameCandidates> {
    let mut seed = 99u32;
    let mut rnd = move || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        (seed >> 8) as f32 / 16_777_216.0
    };
    let mut out = Vec::new();
    for f in 0..count {
        let family: i8 = if f % 2 == 0 { 1 } else { -1 };
        let mut candidates = Vec::new();
        let push = |pts: Vec<Vec3>, candidates: &mut Vec<Candidate>| {
            let chain = candidates.len();
            candidates.push(Candidate { left: chain, right: 0, pixels: vec![(0.0, 0.0); pts.len()], points: pts });
        };
        // The desk: lines of the first two light planes (shifted per frame so that chains differ).
        for (n, d) in light_planes(family, 2) {
            let pts = desk_line(n, d).into_iter().map(|p| p + Vec3::new(rnd() - 0.5, rnd() - 0.5, rnd() - 0.5) * 0.04).collect();
            push(pts, &mut candidates);
        }
        // Straight clutter in random places and directions, none on the desk plane.
        for _ in 0..18 {
            let c = Vec3::new(40.0 * (rnd() - 0.5), 40.0 * (rnd() - 0.5), 150.0 + 120.0 * rnd());
            let dir = unit(Vec3::new(rnd() - 0.5, rnd() - 0.5, rnd() - 0.5));
            let pts = (-30..=30).map(|i| c + dir * (1.5 * i as f32)).collect();
            push(pts, &mut candidates);
        }
        let families = vec![family; candidates.len()];
        out.push(FrameCandidates { candidates, families });
    }
    out
}

#[test]
fn a_sparse_desk_among_clutter_is_still_found_by_the_early_exit_search() {
    let frames = sparse_desk_scene(24);
    let found = search_reference_planes(&frames, 0.5).expect("the desk passes the acceptance rule, the search must not stop early");
    let r = &found.best;
    assert!(r.normal.dot(DESK_N).abs() > 0.9995, "normal {:?}", r.normal);
    assert!((r.offset.abs() - DESK_D).abs() < 0.5, "offset {}", r.offset);
}
