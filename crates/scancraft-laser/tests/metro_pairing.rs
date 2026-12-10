//! Line pairing from the factory model (`metroExtra.bin`) on synthetic lines whose planes are
//! known: no device and no private data.
//!
//! The model here maps a left column to the right column of the same 3D point exactly as the
//! decoded POP 4 model does: for a light plane through the projector at `(baseline/2, 0, 0)` with
//! normal `(1, a, b)` in the rectified left optical frame, the right column is the affine map
//! `u_r = -u_l + c4*v + c5` (see `docs/protocol/laser.md` §4). Fifteen such planes, one per model
//! line, give the synthetic `metroExtra.bin`; chains are built by projecting points of those
//! planes into both images and triangulating them with the same rig the model was built for.

use glam::Vec3;
use scancraft_laser::chains::Chain;
use scancraft_laser::metro::{self, MetroModel};
use scancraft_laser::planes::{LaserPlane, LaserPlaneSet};
use scancraft_laser::stereo::{Candidate, Rectified};
use scancraft_laser::{LaserLineDepth, PairingMode, Pattern};

const F: f64 = 1480.0;
const CX_LEFT: f64 = 340.0;
const CX_RIGHT: f64 = 950.0;
const CY: f64 = 485.0;
const BASELINE: f64 = 118.6;
/// `n_y / n_x` of every synthetic light plane (negative, so the fan's normals point like the
/// direction-1 planes of the decoded model).
const NY: f64 = -0.5;
/// Left-chain slope `du/dv` (positive: the +1 family).
const SLOPE: f64 = 0.6;
const FAMILY: i8 = 1;
const ROWS: usize = 161;

fn rig() -> Rectified {
    Rectified { f: F as f32, cx_left: CX_LEFT as f32, cx_right: CX_RIGHT as f32, cy: CY as f32, baseline_mm: BASELINE as f32 }
}

/// `b` (the `n_z/n_x` ratio) of model line `line` in the synthetic fan.
fn b_line(line: usize) -> f64 {
    0.14 - 0.008 * line as f64
}

/// Coefficients `[0, 0, 0, -1, c4, c5]` of the right-column map of the plane `n = (1, NY, b)`
/// through the projector (both model groups: this map is its own inverse).
fn coeffs(b: f64) -> [f64; 6] {
    let c4 = -2.0 * NY;
    let c5 = CX_LEFT + CX_RIGHT + 2.0 * NY * CY - 2.0 * F * b;
    [0.0, 0.0, 0.0, -1.0, c4, c5]
}

/// The right column of the same 3D point as `(u_left, v)` on the plane `n = (1, NY, b)`.
fn right_column(u_left: f64, v: f64, b: f64) -> f64 {
    let c = coeffs(b);
    let linear = [c[3], c[4], c[5]];
    linear[0] * u_left + linear[1] * v + linear[2]
}

/// A synthetic `metroExtra.bin` (layout as in `metro::tests`), 15 blocks per section, both
/// directions built from the same fan.
fn model_bytes() -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(b"000000000B0S00E1B\0");
    out.extend_from_slice(b"20260619142306");
    out.extend_from_slice(&0x000a0309u32.to_le_bytes());
    for direction in 0..2usize {
        if direction > 0 {
            out.extend_from_slice(&[0x0a, 0x00]);
        }
        out.extend_from_slice(&[0x80, 0x52, 0x01, 0x0f, 0x58, direction as u8, 0x02, 0x04]);
        for line in 0..metro::LINES_PER_DIRECTION {
            let c = coeffs(b_line(line));
            for _group in 0..2 {
                for seg in 0..metro::SEGMENTS {
                    let v0 = seg as f64 * metro::SEGMENT_ROWS;
                    let v1 = v0 + metro::SEGMENT_ROWS;
                    out.extend_from_slice(&v0.to_le_bytes());
                    out.extend_from_slice(&v1.to_le_bytes());
                    for x in c {
                        out.extend_from_slice(&x.to_le_bytes());
                    }
                }
            }
            for i in 0..4 {
                out.extend_from_slice(&(i as f64).to_le_bytes());
                out.extend_from_slice(&(i as f64 * 2.0).to_le_bytes());
            }
        }
    }
    out.extend_from_slice(&[0x0a, 0x00]);
    out.extend_from_slice(&[0x40, 0x01, 0x02, 0x01, 0x14, 0x02, 0x02, 0x04]);
    for _ in 0..40 {
        out.extend_from_slice(&0.0f64.to_le_bytes());
    }
    out
}

fn model() -> MetroModel {
    MetroModel::parse(&model_bytes()).expect("synthetic model parses")
}

fn chain(points: &[(f64, f64)]) -> Chain {
    let points: Vec<(f32, f32)> = points.iter().map(|&(u, v)| (u as f32, v as f32)).collect();
    let (first, last) = (points[0], points[points.len() - 1]);
    let slope = (last.0 - first.0) / (last.1 - first.1).max(1e-3);
    Chain { points, slope, raw: Vec::new() }
}

/// One left chain with a right partner, both on the light plane `b` (the right columns shifted by
/// `shift` px, to make a pairing no model line explains), and their triangulated candidate.
fn pair(b: f64, u0: f64, shift: f64, left_index: usize, right_index: usize) -> (Chain, Chain, Candidate) {
    let geo = rig();
    let (mut left, mut right, mut points, mut pixels) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for i in 0..ROWS {
        let v = 300.0 + 400.0 * i as f64 / (ROWS - 1) as f64;
        let u_left = u0 + SLOPE * v;
        let u_right = right_column(u_left, v, b) + shift;
        let p = geo.triangulate(u_left as f32, v as f32, u_right as f32).expect("a positive disparity");
        left.push((u_left, v));
        right.push((u_right, v));
        points.push(p);
        pixels.push((u_left as f32, v as f32));
    }
    (chain(&left), chain(&right), Candidate { left: left_index, right: right_index, points, pixels })
}

fn depth(mode: PairingMode, planes: LaserPlaneSet) -> LaserLineDepth {
    let mut depth = LaserLineDepth::with_planes(Pattern::Cross, planes);
    depth.params.pairing = mode;
    depth.set_metro(model());
    depth
}

/// A plane of the same fan as the model, as a calibrated light plane (family +1).
fn plane(b: f64) -> LaserPlane {
    let n = Vec3::new(1.0, NY as f32, b as f32).normalize();
    LaserPlane { normal: n.to_array(), offset: n.x * (BASELINE as f32) * 0.5, family: FAMILY, support: 40 }
}

#[test]
fn the_model_chooses_the_true_partner_and_rejects_a_wrong_one() {
    let (l3, r3, c3) = pair(b_line(3), 100.0 + 30.0 * 3.0, 0.0, 0, 0);
    // Left chain 5 with a right chain 10 px off every model line's prediction.
    let (l5, r5, c5) = pair(b_line(5), 100.0 + 30.0 * 5.0, 10.0, 1, 1);
    let left = vec![l3, l5];
    let right = vec![r3, r5];
    let cands = vec![c3, c5];
    let mut depth = depth(PairingMode::Metro, LaserPlaneSet::default());
    let pairing = depth.pair_candidates(&left, &right, &cands, &[FAMILY, FAMILY], &rig());
    assert_eq!(pairing.chosen.len(), 1, "{pairing:?}");
    assert_eq!(pairing.chosen[0].candidate, 0);
    assert_eq!(pairing.chosen[0].model_line, Some(3), "the model line of the true partner");
    assert_eq!(pairing.model_chains, 1);
}

#[test]
fn a_candidate_that_fits_two_model_lines_is_dropped() {
    // Line 8 is a copy of line 7: the true partner of the line-7 chain then fits both.
    let mut bytes = model_bytes();
    let block = metro::BLOCK_DOUBLES * 8;
    // Direction 1's section starts after direction 0's header and 15 blocks, a separator and
    // its own 8-byte header.
    let section = 44 + 15 * block + 2 + 8;
    let block7 = section + 7 * block;
    let block8 = section + 8 * block;
    bytes.copy_within(block7..block7 + block, block8);
    let model = MetroModel::parse(&bytes).unwrap();
    let (l7, r7, c7) = pair(b_line(7), 100.0 + 30.0 * 7.0, 0.0, 0, 0);
    let mut depth = LaserLineDepth::with_planes(Pattern::Cross, LaserPlaneSet::default());
    depth.params.pairing = PairingMode::Metro;
    depth.set_metro(model);
    let pairing = depth.pair_candidates(&[l7], &[r7], &[c7], &[FAMILY], &rig());
    assert!(pairing.chosen.is_empty(), "two lines fit: {pairing:?}");
    assert_eq!(pairing.ambiguous_candidates, 1);
}

#[test]
fn a_left_chain_that_fits_two_partners_is_dropped() {
    // The true right chain of line 3 and a right chain on line 5's prediction: one left chain,
    // two pairings the model explains.
    let b3 = b_line(3);
    let b5 = b_line(5);
    let (l3, r3, c3) = pair(b3, 250.0, 0.0, 0, 0);
    let (_l3b, r5, c5) = pair(b5, 250.0, 0.0, 0, 1);
    // `pair` used line 5's plane for both chains; the left samples are the same (same u0), so the
    // second candidate is a plausible partner for the same left chain.
    let mut depth = depth(PairingMode::Metro, LaserPlaneSet::default());
    let pairing = depth.pair_candidates(&[l3], &[r3, r5], &[c3, c5], &[FAMILY, FAMILY], &rig());
    assert!(pairing.chosen.is_empty(), "{pairing:?}");
    assert_eq!(pairing.ambiguous_chains, 1);
}

#[test]
fn metro_drops_a_line_outside_the_model() {
    // A line at b = 0.20, outside the model's 0.028..0.14 fan.
    let (l, r, c) = pair(0.20, 100.0, 0.0, 0, 0);
    let mut depth = depth(PairingMode::Metro, LaserPlaneSet { planes: vec![plane(0.20)] });
    let pairing = depth.pair_candidates(&[l], &[r], &[c], &[FAMILY], &rig());
    assert!(pairing.chosen.is_empty(), "no model line explains it: {pairing:?}");
    assert_eq!(pairing.unmatched_chains, 1);
}

#[test]
fn metro_plus_planes_keeps_a_line_a_plane_explains() {
    let (l, r, c) = pair(0.20, 100.0, 0.0, 0, 0);
    // A model plane next to the line's own plane: only the latter may explain the line.
    let planes = LaserPlaneSet { planes: vec![plane(b_line(0)), plane(0.20)] };
    let mut depth = depth(PairingMode::MetroPlusPlanes, planes);
    let pairing = depth.pair_candidates(&[l], &[r], &[c], &[FAMILY], &rig());
    assert_eq!(pairing.chosen.len(), 1, "{pairing:?}");
    assert_eq!(pairing.chosen[0].model_line, None);
    assert_eq!(pairing.chosen[0].plane, Some(1), "the line's own plane, not the model plane");
    assert_eq!(pairing.model_chains, 0);
}

/// Points on a calibrated plane (unit normal `n`, `n.p = offset`), spread over the plane.
fn points_on(n: Vec3, offset: f32, count: usize) -> Vec<Vec3> {
    let (e1, e2) = n.any_orthonormal_pair();
    (0..count)
        .map(|i| {
            let a = i as f32 * 0.7;
            let b = (i * i % 7) as f32 * 0.4;
            n * offset + e1 * a + e2 * b
        })
        .collect()
}

fn flat_chain() -> Chain {
    Chain { points: vec![(1.0, 1.0)], slope: SLOPE as f32, raw: Vec::new() }
}

#[test]
fn two_partners_on_the_same_plane_keep_the_better_one() {
    let p0 = plane(b_line(0));
    let p1 = plane(b_line(1));
    let n0 = Vec3::from(p0.normal);
    let n1 = Vec3::from(p1.normal);
    // Left chain 0: two right chains that both fit p0 about equally well (a split right line the
    // joining did not catch). Left chain 1: its pairing on p1. The same-plane pair keeps the
    // better half; the chain is no longer dropped whole (2026-12-10).
    let good = Candidate { left: 0, right: 0, points: points_on(n0, p0.offset + 0.05, 40), pixels: vec![(0.0, 0.0); 40] };
    let noisy = Candidate {
        left: 0,
        right: 1,
        points: points_on(n0, p0.offset + 0.08, 40),
        pixels: vec![(0.0, 0.0); 40],
    };
    let other = Candidate { left: 1, right: 0, points: points_on(n1, p1.offset, 40), pixels: vec![(0.0, 0.0); 40] };
    let left = vec![flat_chain(), flat_chain()];
    let right = vec![flat_chain()];
    let cands = vec![good, noisy, other];
    let mut depth = depth(PairingMode::Planes, LaserPlaneSet { planes: vec![p0, p1] });
    let pairing = depth.pair_candidates(&left, &right, &cands, &[FAMILY, FAMILY, FAMILY], &rig());
    assert_eq!(pairing.ambiguous_chains, 0, "{pairing:?}");
    assert_eq!(pairing.same_plane_alternatives, 1, "{pairing:?}");
    assert_eq!(pairing.chosen.len(), 2, "{pairing:?}");
    assert_eq!(pairing.chosen[0].candidate, 0, "the better fit of the two halves");
    assert_eq!(pairing.chosen[0].plane, Some(0));
    assert_eq!(pairing.chosen[1].candidate, 2);
    assert_eq!(pairing.chosen[1].plane, Some(1));
    assert_eq!(pairing.chosen[1].model_line, None);
}

#[test]
fn two_partners_on_different_planes_still_drop_the_chain() {
    let p0 = plane(b_line(0));
    let p1 = plane(b_line(1));
    let n0 = Vec3::from(p0.normal);
    let n1 = Vec3::from(p1.normal);
    // The same left chain explained about as well by two different light lines: a real
    // ambiguity, still dropped (the plane band stays the filter for a wrong pairing).
    let a = Candidate { left: 0, right: 0, points: points_on(n0, p0.offset, 40), pixels: vec![(0.0, 0.0); 40] };
    let b = Candidate { left: 0, right: 1, points: points_on(n1, p1.offset, 40), pixels: vec![(0.0, 0.0); 40] };
    let mut depth = depth(PairingMode::Planes, LaserPlaneSet { planes: vec![p0, p1] });
    let pairing = depth.pair_candidates(&[flat_chain()], &[flat_chain()], &[a, b], &[FAMILY, FAMILY], &rig());
    assert!(pairing.chosen.is_empty(), "{pairing:?}");
    assert_eq!(pairing.ambiguous_chains, 1);
}


#[test]
fn pairing_mode_parses_the_environment_values() {
    assert_eq!(PairingMode::parse("planes"), Some(PairingMode::Planes));
    assert_eq!(PairingMode::parse(" METRO "), Some(PairingMode::Metro));
    assert_eq!(PairingMode::parse("metro+planes"), Some(PairingMode::MetroPlusPlanes));
    assert_eq!(PairingMode::parse("metro + planes"), Some(PairingMode::MetroPlusPlanes));
    assert_eq!(PairingMode::parse("off"), None);
    assert_eq!(PairingMode::default(), PairingMode::Metro, "the factory model is the default; planes only without it");
}

#[test]
fn a_metro_mode_without_the_model_falls_back_to_planes() {
    let p0 = plane(b_line(0));
    let n0 = Vec3::from(p0.normal);
    let cand = Candidate { left: 0, right: 0, points: points_on(n0, p0.offset, 40), pixels: vec![(0.0, 0.0); 40] };
    let mut depth = LaserLineDepth::with_planes(Pattern::Cross, LaserPlaneSet { planes: vec![p0] });
    depth.params.pairing = PairingMode::Metro; // no `set_metro`: nothing to pair from
    assert_eq!(depth.pairing_mode(), PairingMode::Planes);
    let pairing = depth.pair_candidates(&[flat_chain()], &[flat_chain()], &[cand], &[FAMILY], &rig());
    assert_eq!(pairing.chosen.len(), 1, "{pairing:?}");
    assert_eq!(pairing.chosen[0].plane, Some(0));
}
