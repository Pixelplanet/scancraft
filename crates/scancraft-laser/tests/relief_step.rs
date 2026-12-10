//! A 0.25 mm relief step under a Single Line laser, on a synthetic 1280x1024 rectified pair.
//!
//! The surface is a fronto-parallel plane at 300 mm with a 0.25 mm step at the image middle; the
//! laser light plane meets both levels, so in the right image the line jumps sideways by ~0.49 px
//! (the disparity of 0.25 mm at 300 mm) and a shadow blanks it for a few rows. Without joining
//! the two right stretches, the left chain gets two partners on the same light plane and used to
//! be dropped as ambiguous; with a naive bridge the depth ramps across the gap. These tests pin
//! the joined behaviour and how much of the step survives into the triangulated points.

use glam::Vec3;
use scancraft_core::frame::*;
use scancraft_core::{PinholeIntrinsics, StereoRig};
use scancraft_laser::planes::{LaserPlane, LaserPlaneSet};
use scancraft_laser::{LaserLineDepth, LaserParams, Pattern};
use std::sync::Arc;

const W: usize = 1280;
const H: usize = 1024;
const F: f32 = 1480.0;
const CX: f32 = 640.0;
const CY: f32 = 512.0;
const BASELINE: f32 = 118.6;
const Z0: f32 = 300.0;
const STEP_MM: f32 = 0.25;
/// Row of the step (the surface's y = 0 line).
const V_STEP: f32 = CY;
/// The light plane: normal, through the projector at `(-baseline/2, 0, 0)` shifted so the line
/// crosses the middle of the left image (u ≈ 640-846) and its partner stays in the right image.
fn light_plane() -> LaserPlane {
    let n = Vec3::new(0.55, -0.8, 0.05).normalize();
    // x at the step = 12 mm (u_left = 640 + f*12/300 ≈ 699).
    let d = n.x * 12.0 + n.z * Z0;
    LaserPlane { normal: n.to_array(), offset: d, family: 0, support: 100 }
}

fn rig() -> Arc<StereoRig> {
    Arc::new(StereoRig {
        width: W as u32,
        height: H as u32,
        intrinsics: PinholeIntrinsics { fx: F, fy: F, cx: CX, cy: CY },
        baseline_mm: BASELINE,
        disparity_offset_px: 0.0,
        calibration_set: "blue".into(),
        rectification: None,
    })
}

struct Pair {
    left: Vec<u8>,
    right: Vec<u8>,
    /// The optical-frame depth of every sample and its image row, for the truth read-out.
    truth_step_mm: f32,
}

/// Renders the pair: the light plane intersected with the stepped surface, in both cameras.
/// `occlude_right_rows` blanks that many rows of the right image at the step (a shadow), which
/// splits the right line into two stretches.
fn render(occlude_right_rows: usize) -> Pair {
    let (f, cx, cy, b) = (F as f64, CX as f64, CY as f64, BASELINE as f64);
    let n = Vec3::new(0.55, -0.8, 0.05).normalize();
    let (nx, ny, nz) = (n.x as f64, n.y as f64, n.z as f64);
    let d = nx * 12.0 + nz * Z0 as f64;
    // The true line in both cameras: (v, u_left, u_right), v increasing.
    let mut samples: Vec<(f64, f64, f64)> = Vec::new();
    let count = 1400;
    for k in 0..count {
        let y = -15.0 + 30.0 * k as f64 / (count - 1) as f64;
        let z = Z0 as f64 + if y > 0.0 { STEP_MM as f64 } else { 0.0 };
        let x = (d - ny * y - nz * z) / nx;
        samples.push((f * y / z + cy, f * x / z + cx, f * (x - b) / z + cx));
    }
    let mut left = vec![16f32; W * H];
    let mut right = vec![16f32; W * H];
    let v_first = samples.first().unwrap().0.max(0.0) as usize;
    let v_last = (samples.last().unwrap().0 as usize).min(H - 1);
    for v in v_first..=v_last {
        let vf = v as f64;
        // Nearest sample row: the line is monotone in v (a step in z moves it by < 0.01 rows).
        let idx = samples.partition_point(|s| s.0 < vf).min(samples.len() - 1);
        let idx = if idx > 0 && (samples[idx].0 - vf).abs() > (vf - samples[idx - 1].0).abs() { idx - 1 } else { idx };
        let (_, ul, ur) = samples[idx];
        for (img, u) in [(&mut left, ul), (&mut right, ur)] {
            for x in 0..W {
                let dist = x as f64 + 0.5 - u;
                img[v * W + x] += 200.0 * (-(dist * dist) / (2.0 * 1.2 * 1.2)).exp() as f32;
            }
        }
    }
    // The shadow at the step hides the right line for a few rows.
    if occlude_right_rows > 0 {
        let v0 = V_STEP as usize;
        for v in v0 - occlude_right_rows / 2..=v0 + occlude_right_rows / 2 {
            for x in 0..W {
                right[v * W + x] = 16.0;
            }
        }
    }
    // Deterministic image noise, ±3 grey levels like the real frames.
    let mut seed = 0x9e37_79b9u32;
    for img in [&mut left, &mut right] {
        for px in img.iter_mut() {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let noise = ((seed >> 16) % 7) as i32 - 3;
            *px = (*px + noise as f32).clamp(0.0, 255.0);
        }
    }
    Pair {
        left: left.iter().map(|v| v.round() as u8).collect(),
        right: right.iter().map(|v| v.round() as u8).collect(),
        truth_step_mm: STEP_MM,
    }
}

fn frame(pair: &Pair) -> SensorFrame {
    let mut f = SensorFrame::new(1, 0);
    let img = |data: &[u8]| RgbImage { width: W as u32, height: H as u32, channels: 1, data: data.to_vec() };
    f.ir = Some(IrImages { left: img(&pair.left), right: Some(img(&pair.right)), rectified: true, rig: Some(rig()) });
    f
}

fn params() -> LaserParams {
    LaserParams { min_chain: 20, ..LaserParams::default() }
}

/// Median of a slice (NaN for none).
fn median(v: &mut [f32]) -> f32 {
    if v.is_empty() {
        return f32::NAN;
    }
    v.sort_by(f32::total_cmp);
    v[v.len() / 2]
}

#[test]
fn a_single_line_keeps_the_whole_trace_across_a_relief_step() {
    let pair = render(5);
    let frame = frame(&pair);
    let mut depth = LaserLineDepth::with_planes(Pattern::Single, LaserPlaneSet { planes: vec![light_plane()] });
    depth.params = params();
    let lines = depth.candidates(&frame).expect("IR pair with a rig");

    assert!(lines.stats.right_chains_joined >= 1, "the shadow split the right line and joining did not close it: {:?}", lines.stats);
    assert_eq!(lines.stats.ambiguous_chains, 0, "the left chain was not dropped: {:?}", lines.stats);
    let processed = depth.process_prepared(&frame, lines).expect("a frame");
    let mut low = Vec::new();
    let mut high = Vec::new();
    let mut intermediate = 0usize;
    for p in &processed.cloud.points {
        let depth_mm = p.position[1];
        match p.position[2] {
            z if z < -2.0 => low.push(depth_mm),
            z if z > 2.0 => high.push(depth_mm),
            _ => {}
        }
        if depth_mm > Z0 + 0.05 && depth_mm < Z0 + 0.20 {
            intermediate += 1;
        }
    }
    let (m_low, m_high) = (median(&mut low), median(&mut high));
    println!(
        "relief step: {} points, low side {} (median {m_low:.3}), high side {} (median {m_high:.3}), step {:.3} mm, {intermediate} intermediate; stats {:?}",
        processed.cloud.points.len(),
        low.len(),
        high.len(),
        m_high - m_low,
        processed.stats
    );
    assert!(low.len() > 40 && high.len() > 40, "both sides of the step survive: {} / {}", low.len(), high.len());
    let step = m_high - m_low;
    assert!((step.abs() - pair.truth_step_mm).abs() < 0.08, "depth step {step:.3} mm, truth {:.3}", pair.truth_step_mm);
    assert!(intermediate < 25, "{intermediate} points ramped between the levels (the edge is smeared)");
}

#[test]
fn without_joining_the_right_halves_the_trace_keeps_only_one_side() {
    // The same frame, paired the way it was before joining: the two right stretches are offered
    // as two partners of one light plane. The same-plane rule now keeps the better half instead
    // of dropping the chain, but the far half of the trace is still lost.
    let pair = render(5);
    let frame = frame(&pair);
    let p = params();
    let ir = frame.ir.as_ref().unwrap();
    let geo = scancraft_laser::stereo::Rectified::from_rig(ir.rig.as_ref().unwrap());
    let lp = scancraft_laser::steger::extract(&ir.left.data, W, H, &p.steger, 0);
    let rp = scancraft_laser::steger::extract(&ir.right.as_ref().unwrap().data, W, H, &p.steger, 0);
    let lc = scancraft_laser::chains::link(&lp, W, H, None, p.link_px, p.min_chain);
    let rc = scancraft_laser::chains::link(&rp, W, H, None, p.link_px, p.min_chain);
    assert!(rc.len() >= 2, "the shadow split the right line into {} chains", rc.len());
    let (cands, _) = scancraft_laser::stereo::candidates_with_rejects(&lc, &rc, &geo, p.z_min, p.z_max, p.min_chain / 2, false);
    let families: Vec<i8> = cands.iter().map(|_| 0).collect();
    let mut depth = LaserLineDepth::with_planes(Pattern::Single, LaserPlaneSet { planes: vec![light_plane()] });
    depth.params = p;
    let pairing = depth.pair_candidates(&lc, &rc, &cands, &families, &geo);
    let kept: usize = pairing.chosen.iter().map(|ch| cands[ch.candidate].points.len()).sum();
    println!("unjoined: {} right chains, {} candidates, chosen {}, {kept} points, {:?}", rc.len(), cands.len(), pairing.chosen.len(), pairing);
    assert_eq!(pairing.chosen.len(), 1, "one half kept, not the whole chain dropped: {pairing:?}");
    assert_eq!(pairing.same_plane_alternatives, 1, "{pairing:?}");
}

#[test]
fn a_candidate_is_kept_partly_when_only_part_of_it_lies_on_the_plane() {
    // Two-thirds of a candidate on its light plane, one-third 2 mm off it (the stretch a wrong
    // right match gave): the in-plane part is kept instead of the whole chain dropped. A
    // candidate with almost nothing on the plane is still rejected (the plane band stays the
    // filter for a wrong pairing).
    let n = Vec3::new(0.55, -0.8, 0.05).normalize();
    let plane = LaserPlane { normal: n.to_array(), offset: n.x * 12.0 + n.z * Z0, family: 0, support: 100 };
    let mut on = Vec::new();
    let mut off = Vec::new();
    let d = n.x * 12.0 + n.z * Z0;
    for k in 0..30 {
        let y = -15.0 + 30.0 * k as f32 / 29.0;
        let x = (d - n.y * y - n.z * Z0) / n.x;
        on.push(Vec3::new(x, y, Z0));
    }
    // Points 2 mm off the plane along its normal (a wrong pairing's triangulation).
    for k in 0..15 {
        off.push(Vec3::new(12.0 + k as f32, 0.0, Z0) + n * 2.0);
    }
    let cand = |points: Vec<Vec3>| scancraft_laser::stereo::Candidate {
        left: 0,
        right: 0,
        pixels: vec![(0.0, 0.0); 40],
        points,
    };
    let chain = |v: f32| scancraft_laser::chains::Chain { points: vec![(0.0, 0.0), (10.0, v)], slope: 0.6, raw: Vec::new() };
    let mut depth = LaserLineDepth::with_planes(Pattern::Single, LaserPlaneSet { planes: vec![plane] });
    // 30 of 45 points (67 %) on the plane: kept, counted as partial.
    let mut pts = on.clone();
    pts.extend(off.iter().copied());
    let pairing = depth.pair_candidates(&[chain(20.0)], &[chain(20.0)], &[cand(pts)], &[0], &geo());
    assert_eq!(pairing.chosen.len(), 1, "{pairing:?}");
    assert_eq!(pairing.partial_chains, 1);
    assert!(pairing.chosen[0].partial, "only the in-plane band is kept for this pairing");
    // 6 of 45 points (13 %) on the plane: a wrong pairing, still rejected.
    let mut pts = on[..3].to_vec();
    pts.extend(off.iter().copied());
    let pairing = depth.pair_candidates(&[chain(20.0)], &[chain(20.0)], &[cand(pts)], &[0], &geo());
    assert!(pairing.chosen.is_empty(), "{pairing:?}");
    assert_eq!(pairing.unmatched_chains, 1);
}

#[test]
fn a_partial_pairing_keeps_only_the_plane_band() {
    // 30 points on the light plane and 10 points 0.9 mm off it: inside the old 2x keep band
    // (1.2 mm) but outside the 0.6 mm band the pairing was judged on. A partial pairing keeps
    // only the in-plane part, so 30 points come out, not 40.
    let plane = light_plane();
    let n = Vec3::from(plane.normal).normalize_or_zero();
    let (d, nx, ny, nz) = (plane.offset, n.x, n.y, n.z);
    let mut points = Vec::new();
    for k in 0..30 {
        let y = -15.0 + 30.0 * k as f32 / 29.0;
        let x = (d - ny * y - nz * Z0) / nx;
        points.push(Vec3::new(x, y, Z0));
    }
    for k in 0..10 {
        let y = -15.0 + 30.0 * k as f32 / 9.0;
        let x = (d - ny * y - nz * Z0) / nx;
        points.push(Vec3::new(x, y, Z0) + n * 0.9);
    }
    let cand = scancraft_laser::stereo::Candidate { left: 0, right: 0, pixels: vec![(0.0, 0.0); 40], points };
    let chain = scancraft_laser::chains::Chain { points: vec![(0.0, 0.0), (10.0, 20.0)], slope: 0.6, raw: Vec::new() };
    let lines = scancraft_laser::FrameLines {
        left: vec![chain.clone()],
        right: vec![chain],
        candidates: vec![cand],
        geometry: geo(),
        stats: Default::default(),
    };
    let mut depth = LaserLineDepth::with_planes(Pattern::Single, LaserPlaneSet { planes: vec![plane] });
    let out = depth.process_prepared(&SensorFrame::new(7, 0), lines).expect("a frame");
    assert_eq!(out.stats.partial_chains, 1);
    assert_eq!(out.cloud.points.len(), 30, "only the 0.6 mm band is kept");
}

fn geo() -> scancraft_laser::stereo::Rectified {
    scancraft_laser::stereo::Rectified { f: F, cx_left: CX, cx_right: CX, cy: CY, baseline_mm: BASELINE }
}
