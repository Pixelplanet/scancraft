//! Offset equalisation between scans (`prep::equalise_scan_offsets`): constant offsets, tilts,
//! the anchor, edge-strip overlaps and marker handling.

use super::prep::{self, OffsetConfig, ScanCorrection};
use std::collections::BTreeSet;
use super::*;
use glam::Vec3;

/// The correction under test (one place, so the tests read the same against another signature).
fn equalise(pts: &mut [WorkPoint], anchor: Option<u8>) -> Vec<ScanCorrection> {
    prep::equalise_scan_offsets(pts, &OffsetConfig { anchor, ..Default::default() })
}

fn wp(p: Vec3, n: Vec3, scan: u8) -> WorkPoint {
    WorkPoint { p, n, scan, kind: PointKind::Measured, area: 0.0 }
}

/// A 0.3 mm grid over x in `xs`, y in `ys` on the plane `z = z0 + slope (x - xc)`, normals up (or
/// down for `down`), with a little deterministic scatter in position and height.
fn plane(xs: (f32, f32), ys: (f32, f32), z0: f32, slope: f32, scan: u8, salt: f32, down: bool) -> Vec<WorkPoint> {
    let mut v = Vec::new();
    let mut k = 12345u32.wrapping_add(scan as u32 * 977);
    let mut e = move || {
        k = k.wrapping_mul(1664525).wrapping_add(1013904223);
        ((k >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 2.0
    };
    let (nx, ny) = (((xs.1 - xs.0) / 0.3) as i32, ((ys.1 - ys.0) / 0.3) as i32);
    let n = Vec3::new(-slope, 0.0, 1.0).normalize() * if down { -1.0 } else { 1.0 };
    for i in 0..nx {
        for j in 0..ny {
            let (x, y) = (xs.0 + i as f32 * 0.3 + salt + 0.05 * e(), ys.0 + j as f32 * 0.3 + salt + 0.05 * e());
            v.push(wp(Vec3::new(x, y, z0 + slope * x + 0.01 * e()), n, scan));
        }
    }
    v
}

/// Height of the scan's points over the plane z = 0 where `x` lies in the range (mean, max |.|).
fn height_over_zero(pts: &[WorkPoint], scan: u8, x0: f32, x1: f32) -> (f32, f32) {
    let h: Vec<f32> = pts.iter().filter(|p| p.scan == scan && p.p.x >= x0 && p.p.x <= x1).map(|p| p.p.z).collect();
    assert!(!h.is_empty(), "no points of scan {scan} in x {x0}..{x1}");
    (h.iter().sum::<f32>() / h.len() as f32, h.iter().fold(0.0f32, |a, b| a.max(b.abs())))
}

/// Two top passes of a plate overlapping over x -20..20; pass 2 is turned 0.25 degrees about y and
/// raised 0.1 mm over the overlap: the gap runs from 0.013 mm at x = -20 to 0.187 mm at x = 20
/// (flat_two_pass_tilt).
fn tilted_pair() -> Vec<WorkPoint> {
    let slope = 0.25f32.to_radians().tan();
    let mut pts = plane((-60.0, 20.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((-20.0, 60.0), (0.0, 60.0), 0.1, slope, 2, 0.1, false));
    pts
}

#[test]
fn a_tilted_pass_is_brought_onto_the_reference_also_beyond_the_overlap() {
    let mut pts = tilted_pair();
    let before = height_over_zero(&pts, 2, 55.0, 60.0).0;
    assert!(before > 0.3, "the test scene has no tilt: {before}");
    let corrections = equalise(&mut pts, None);
    assert_eq!(corrections.len(), 1, "{corrections:?}");
    assert_eq!(corrections[0].scan, 2);
    let (deg, axis) = corrections[0].rotation_deg();
    assert!((deg - 0.25).abs() < 0.04 && axis.y.abs() > 0.99, "recovered {deg} deg about {axis}");
    // The overlap at both ends, in the middle, and the part only pass 2 sees.
    for (x0, x1) in [(-20.0, -17.0), (-1.5, 1.5), (17.0, 20.0), (45.0, 60.0)] {
        let (mean, max) = height_over_zero(&pts, 2, x0, x1);
        assert!(mean.abs() < 0.03 && max < 0.05, "pass 2 at x {x0}..{x1} is {mean} mm (max {max}) off pass 1");
    }
    // The reference is untouched.
    assert!(height_over_zero(&pts, 1, -60.0, 20.0).1 < 0.02);
    // With the tilt switched off only the constant offset is removed: the old behaviour.
    let mut pts = tilted_pair();
    prep::equalise_scan_offsets(&mut pts, &OffsetConfig { tilt: false, ..Default::default() });
    assert!(height_over_zero(&pts, 2, 45.0, 60.0).0 > 0.15, "an offset alone does not take a tilt out");
}

#[test]
fn the_anchor_never_moves_even_with_the_fewest_points() {
    // Scan 1 is small (a part frame pass with few points) and 0.1 mm *below* the big scan 2.
    let mut pts = plane((0.0, 30.0), (0.0, 30.0), -0.1, 0.0, 1, 0.0, false);
    pts.extend(plane((0.0, 90.0), (0.0, 60.0), 0.0, 0.0, 2, 0.1, false));
    let ones: Vec<Vec3> = pts.iter().filter(|p| p.scan == 1).map(|p| p.p).collect();
    assert!(ones.len() * 4 < pts.len());
    let corrections = equalise(&mut pts, None);
    assert_eq!(corrections.len(), 1, "{corrections:?}");
    assert_eq!(corrections[0].scan, 2, "the lowest id is the reference");
    assert!(pts.iter().filter(|p| p.scan == 1).map(|p| p.p).eq(ones.iter().copied()), "the anchor moved");
    assert!((height_over_zero(&pts, 2, 5.0, 25.0).0 + 0.1).abs() < 0.02, "pass 2 is not on the anchor");
    // A configured anchor wins over the lowest id.
    let mut pts = plane((0.0, 30.0), (0.0, 30.0), -0.1, 0.0, 1, 0.0, false);
    pts.extend(plane((0.0, 90.0), (0.0, 60.0), 0.0, 0.0, 2, 0.1, false));
    let twos: Vec<Vec3> = pts.iter().filter(|p| p.scan == 2).map(|p| p.p).collect();
    let corrections = equalise(&mut pts, Some(2));
    assert_eq!(corrections.len(), 1);
    assert_eq!(corrections[0].scan, 1);
    assert!(pts.iter().filter(|p| p.scan == 2).map(|p| p.p).eq(twos.iter().copied()), "the configured anchor moved");
    assert!(height_over_zero(&pts, 1, 5.0, 25.0).0.abs() < 0.02);
}

#[test]
fn a_plain_offset_is_still_removed_and_a_single_scan_is_left_alone() {
    let mut pts = plane((0.0, 40.0), (0.0, 40.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((10.0, 40.0), (0.0, 40.0), 0.12, 0.0, 2, 0.1, false));
    let corrections = equalise(&mut pts, None);
    assert_eq!(corrections.len(), 1);
    assert!((corrections[0].mean_shift_mm + 0.12).abs() < 0.02, "{corrections:?}");
    assert!(corrections[0].rotation_deg().0 < 0.02, "a tilt was invented: {:?}", corrections[0].rotation_deg());
    assert!(prep::scan_offsets(&pts).iter().all(|o| o.1.abs() < 0.03), "{:?}", prep::scan_offsets(&pts));
    // One scan: nothing to do, nothing changes.
    let mut one = plane((0.0, 40.0), (0.0, 40.0), 0.3, 0.01, 1, 0.0, false);
    let before: Vec<(Vec3, Vec3)> = one.iter().map(|p| (p.p, p.n)).collect();
    assert!(equalise(&mut one, None).is_empty());
    assert!(one.iter().map(|p| (p.p, p.n)).eq(before));
    // Two scans that agree: nothing is moved either.
    let mut pts = plane((0.0, 40.0), (0.0, 40.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((10.0, 40.0), (0.0, 40.0), 0.0, 0.0, 2, 0.1, false));
    let before: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    assert!(equalise(&mut pts, None).is_empty());
    assert!(pts.iter().map(|p| p.p).eq(before));
}

/// A plate 100 x 80 x 4 mm (top z = 0): the four side walls as points, from `z0` to `z1`, normals
/// outwards, one scan.
fn walls(z0: f32, z1: f32, scan: u8, grow: f32) -> Vec<WorkPoint> {
    let mut v = Vec::new();
    let mut z = z0;
    while z <= z1 {
        for k in 0..333 {
            let t = k as f32 * 0.3;
            for (p, n) in [
                (Vec3::new(0.0, t * 0.8, z), -Vec3::X),
                (Vec3::new(100.0, t * 0.8, z), Vec3::X),
                (Vec3::new(t, 0.0, z), -Vec3::Y),
                (Vec3::new(t, 80.0, z), Vec3::Y),
            ] {
                if p.x <= 100.0 && p.y <= 80.0 {
                    v.push(wp(p + n * grow, n, scan));
                }
            }
        }
        z += 0.3;
    }
    v
}

#[test]
fn a_pair_that_overlaps_only_along_the_edge_strip_gets_an_offset_but_no_tilt() {
    // The top scan sees the walls from z = -3 up, the bottom scan from z = -1 down; the overlap is
    // 2 mm tall. The bottom scan is 0.08 mm too far out on every wall and turned 0.3 degrees about
    // y through the plate's middle: across that strip the turn moves the walls by 0.005 mm, which
    // no fit may build a tilt on (the same turn over a face spanning 100 mm is 0.4 mm).
    let mut pts = walls(-3.0, -0.2, 1, 0.0);
    let mut bottom = walls(-4.0, -1.0, 2, 0.08);
    let r = glam::Mat3::from_rotation_y(0.3f32.to_radians());
    let c = Vec3::new(50.0, 40.0, -2.0);
    for p in &mut bottom {
        p.p = c + r * (p.p - c);
        p.n = r * p.n;
    }
    pts.extend(bottom);
    let corrections = equalise(&mut pts, None);
    assert_eq!(corrections.len(), 1, "{corrections:?}");
    let (deg, _) = corrections[0].rotation_deg();
    assert!(deg < 0.02, "a tilt of {deg} deg was built on a 2 mm strip");
    assert!((corrections[0].mean_shift_mm + 0.08).abs() < 0.03, "the offset is still removed: {:?}", corrections[0].mean_shift_mm);
}

#[test]
fn a_rotation_beyond_the_cap_is_a_misalignment_and_left_alone() {
    let slope = 1.5f32.to_radians().tan();
    let mut pts = plane((-60.0, 20.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((-20.0, 60.0), (0.0, 60.0), 0.0, slope, 2, 0.1, false));
    let before: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    assert!(equalise(&mut pts, None).is_empty());
    assert!(pts.iter().map(|p| p.p).eq(before));
}

#[test]
fn listed_markers_move_with_their_scan_and_the_others_stay() {
    let mut pts = tilted_pair();
    let corrections = equalise(&mut pts, None);
    let mk = |scan: Option<u8>, x: f32| Marker {
        id: format!("m{x}"),
        center: Vec3::new(x, 30.0, 0.1 + 0.25f32.to_radians().tan() * x),
        normal: Vec3::Z,
        scan,
        source: MarkerSource::List,
        radius_mm: 3.0,
        score: 0.0,
    };
    let markers = [mk(Some(2), 40.0), mk(Some(1), -40.0), mk(None, 10.0)];
    let moved = prep::correct_markers(&markers, &corrections);
    // Pass 2's marker lies on its surface and now on the corrected one (z = 0); the others stay.
    assert!(moved[0].center.z.abs() < 0.03, "{}", moved[0].center);
    assert!((moved[0].normal - Vec3::Z).length() < 0.01);
    assert_eq!(moved[1].center, markers[1].center);
    assert_eq!(moved[2].center, markers[2].center);
}

#[test]
fn a_chain_of_scans_follows_the_anchor_through_the_middle_scan() {
    // Scan 1 (anchor) x 0..40, scan 2 x 30..70 (0.1 mm up), scan 3 x 60..100 (0.08 mm down) that
    // meets only scan 2: it ends up on the anchor's plane through scan 2's correction.
    let mut pts = plane((0.0, 40.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((30.0, 70.0), (0.0, 60.0), 0.1, 0.0, 2, 0.1, false));
    pts.extend(plane((60.0, 100.0), (0.0, 60.0), -0.08, 0.0, 3, 0.05, false));
    let corrections = equalise(&mut pts, None);
    assert_eq!(corrections.len(), 2, "{corrections:?}");
    for (scan, x0, x1) in [(2u8, 31.0, 69.0), (3, 62.0, 99.0)] {
        let (mean, max) = height_over_zero(&pts, scan, x0, x1);
        assert!(mean.abs() < 0.03 && max < 0.06, "scan {scan} is {mean} mm (max {max}) off the anchor's plane");
    }
    assert!(height_over_zero(&pts, 1, 0.0, 40.0).1 < 0.02);
}

#[test]
fn the_most_trusted_scan_is_the_anchor_even_with_a_higher_id() {
    // Scan 1 is 0.1 mm off; scan 2 is the trusted one (first of the priority list): it stays.
    let scans: BTreeSet<u8> = [1, 2].into();
    assert_eq!(prep::resolve_anchor(&scans, None, &[]), Some(1));
    assert_eq!(prep::resolve_anchor(&scans, None, &[2, 1]), Some(2));
    assert_eq!(prep::resolve_anchor(&scans, Some(1), &[2, 1]), Some(1), "an explicit anchor wins");
    assert_eq!(prep::resolve_anchor(&scans, Some(7), &[9]), Some(1), "an absent anchor / priority falls back to the lowest id");
    let mut pts = plane((0.0, 60.0), (0.0, 60.0), 0.1, 0.0, 1, 0.0, false);
    pts.extend(plane((20.0, 80.0), (0.0, 60.0), 0.0, 0.0, 2, 0.1, false));
    let twos: Vec<Vec3> = pts.iter().filter(|p| p.scan == 2).map(|p| p.p).collect();
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig { anchor: prep::resolve_anchor(&scans, None, &[2, 1]), ..Default::default() });
    assert_eq!(out.anchor, Some(2));
    assert_eq!(out.corrections.len(), 1);
    assert_eq!(out.corrections[0].scan, 1);
    assert!(pts.iter().filter(|p| p.scan == 2).map(|p| p.p).eq(twos.iter().copied()), "the trusted scan moved");
}

#[test]
fn a_tilt_that_would_swing_a_long_scan_too_far_is_left_alone_and_said_so() {
    // 0.4 deg is observed over the 40 mm overlap, but pass 2 runs on to x = 440: 0.007 x 400 = 2.8 mm.
    let slope = 0.4f32.to_radians().tan();
    let mut pts = plane((-60.0, 20.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((-20.0, 440.0), (0.0, 60.0), 0.0, slope, 2, 0.1, false));
    let before: Vec<Vec3> = pts.iter().map(|p| p.p).collect();
    // (Without the lever-arm limit, which scales such a tilt down first; see the next test.)
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig { lever_ratio: f32::INFINITY, ..Default::default() });
    assert!(out.corrections.is_empty(), "{:?}", out.corrections);
    assert!(pts.iter().map(|p| p.p).eq(before));
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && why.contains("far points")), "{:?}", out.skipped);
}

#[test]
fn scans_left_alone_are_reported_with_the_reason() {
    // Beyond the rotation cap.
    let slope = 1.5f32.to_radians().tan();
    let mut pts = plane((-60.0, 20.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((-20.0, 60.0), (0.0, 60.0), 0.0, slope, 2, 0.1, false));
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig::default());
    assert_eq!(out.anchor, Some(1));
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && why.contains("misalignment")), "{:?}", out.skipped);
    // Too small an overlap.
    let mut pts = plane((0.0, 40.0), (0.0, 40.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((36.0, 80.0), (0.0, 40.0), 0.1, 0.0, 2, 0.1, false));
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig::default());
    assert!(out.corrections.is_empty());
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && why.contains("overlap samples")), "{:?}", out.skipped);
    // Below the tolerance.
    let mut pts = plane((0.0, 40.0), (0.0, 40.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((10.0, 40.0), (0.0, 40.0), 0.0, 0.0, 2, 0.1, false));
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig::default());
    assert!(out.corrections.is_empty());
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && why.contains("below")), "{:?}", out.skipped);
}

#[test]
fn an_offset_seen_on_one_face_is_a_bias_along_the_normals_also_on_the_scans_other_faces() {
    // Scan 2 is 0.1 mm above scan 1 over their common plane and also sees a wall (normal +x) that
    // scan 1 does not. A lift along z and a bias along the normals are the same on the plane; the
    // wall tells them apart: the old equalisation moved it by the full offset along its normal.
    let mut pts = plane((0.0, 40.0), (0.0, 40.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((10.0, 40.0), (0.0, 40.0), 0.1, 0.0, 2, 0.1, false));
    for i in 0..100 {
        for j in 0..130 {
            pts.push(wp(Vec3::new(60.0, j as f32 * 0.3, 0.1 + i as f32 * 0.03), Vec3::X, 2));
        }
    }
    let out = equalise(&mut pts, None);
    assert_eq!(out.len(), 1);
    let wall_x: f32 = pts.iter().filter(|p| p.scan == 2 && p.n.x > 0.9).map(|p| p.p.x).sum::<f32>() / 13000.0;
    assert!((60.0 - wall_x - 0.1).abs() < 0.02, "the wall moved by {} mm along its normal (the offset is 0.1)", wall_x - 60.0);
}

/// A 0.3 mm grid over x in `xs`, y in `ys` on the surface z = `f(x)`, normals up, with a little
/// deterministic scatter (as [`plane`]).
fn surface(xs: (f32, f32), ys: (f32, f32), f: impl Fn(f32) -> f32, scan: u8, salt: f32) -> Vec<WorkPoint> {
    let flat = plane(xs, ys, 0.0, 0.0, scan, salt, false);
    flat.into_iter()
        .map(|mut p| {
            let (z, h) = (f(p.p.x), 0.01);
            p.p.z += z;
            p.n = Vec3::new(-(f(p.p.x + h) - f(p.p.x - h)) / (2.0 * h), 0.0, 1.0).normalize();
            p
        })
        .collect()
}

/// The shell case in planes: scan 1 (anchor) x -80..-20 plus a strip at x 56..62; scan 3 x -60..40
/// agrees with it on -60..-20 and then bends up (0.3 mm at x = 40: an error no rigid motion takes
/// out); scan 2 x -10..60 is right, overlaps scan 3 a lot (-10..40) and the anchor only on the
/// strip (56..60).
fn far_strip_scene() -> Vec<WorkPoint> {
    let bend = |x: f32| if x > -20.0 { 0.3 * ((x + 20.0) / 60.0).powi(2) } else { 0.0 };
    let mut pts = plane((-80.0, -20.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((56.0, 62.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false));
    pts.extend(surface((-60.0, 40.0), (0.0, 60.0), bend, 3, 0.05));
    pts.extend(plane((-10.0, 60.0), (0.0, 60.0), 0.0, 0.0, 2, 0.1, false));
    pts
}

#[test]
fn a_tilt_fitted_against_one_scan_is_not_carried_onto_the_anchor_where_it_meets_it() {
    // Without the pair check scan 2 follows scan 3's bend (it is fitted mostly against it) and
    // rises off the anchor on the strip, which its fit hardly sees.
    let strip = |pts: &[WorkPoint]| height_over_zero(pts, 2, 56.0, 60.0).0;
    let mut pts = far_strip_scene();
    let unchecked = OffsetConfig { pair_tolerance_mm: 0.0, cell_tolerance_mm: 0.0, lever_ratio: f32::INFINITY, ..Default::default() };
    prep::equalise_scan_offsets_full(&mut pts, &unchecked);
    let carried = strip(&pts);
    assert!(carried.abs() > 0.05, "the test scene does not carry a tilt onto the strip: {carried}");
    // With the check: the strip stays on the anchor, the anchor does not move, the reason is listed.
    let mut pts = far_strip_scene();
    let ones: Vec<Vec3> = pts.iter().filter(|p| p.scan == 1).map(|p| p.p).collect();
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig::default());
    assert!(strip(&pts).abs() < 0.035, "scan 2 sits {} mm off the anchor on the strip (unchecked: {carried})", strip(&pts));
    assert!(pts.iter().filter(|p| p.scan == 1).map(|p| p.p).eq(ones.iter().copied()), "the anchor moved");
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && why.contains("offset to scan 1")), "{:?}", out.skipped);
    let pair = out.pairs.iter().find(|p| (p.a, p.b) == (1, 2)).expect("pair 1-2 reported");
    assert!(pair.mean_after_mm.abs() <= pair.mean_before_mm.abs() + 0.035, "{pair:?}");
    // The first remedy is a refit with the pair pinned: scan 2 is still corrected.
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && why.ends_with("refitted with that pair weighted up")), "{:?}", out.skipped);
    assert!(out.corrections.iter().any(|c| c.scan == 2), "{:?}", out.corrections);
    // Without pinning the tilt is halved / dropped / the scan left alone instead; the strip holds as well.
    let mut pts = far_strip_scene();
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig { pin_pairs: false, ..Default::default() });
    assert!(strip(&pts).abs() < 0.035, "without pinning scan 2 sits {} mm off the anchor on the strip", strip(&pts));
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && (why.ends_with("tilt halved") || why.ends_with("tilt dropped") || why.ends_with("left alone"))), "{:?}", out.skipped);
}

#[test]
fn a_tilt_seen_on_a_short_overlap_is_not_carried_far_beyond_it() {
    // Pass 2 (x -20..150) is tilted 0.2 deg; it overlaps pass 1 only over x -20..20, so the tilt
    // would be carried eight times as far as the overlap: 0.52 mm at x = 150 (within the 0.8 mm
    // displacement cap, which the first tilt build relied on).
    let slope = 0.2f32.to_radians().tan();
    let make = || {
        let mut pts = plane((-60.0, 20.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
        pts.extend(plane((-20.0, 150.0), (0.0, 60.0), 0.0, slope, 2, 0.1, false));
        pts
    };
    let far = |a: &[WorkPoint], b: &[WorkPoint]| {
        a.iter().zip(b).filter(|(p, _)| p.scan == 2 && p.p.x > 140.0).map(|(p, q)| (p.p - q.p).length()).fold(0.0f32, f32::max)
    };
    let before = make();
    let mut free = make();
    prep::equalise_scan_offsets_full(&mut free, &OffsetConfig { lever_ratio: f32::INFINITY, ..Default::default() });
    assert!(far(&before, &free) > 0.4, "without the limit the tilt moves x = 150 by {}", far(&before, &free));
    let mut pts = make();
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig::default());
    assert!(far(&before, &pts) < 0.2, "the far end moved by {} mm", far(&before, &pts));
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && why.contains("tilt scaled")), "{:?}", out.skipped);
    // The overlap itself still gets its offset: within 0.03 mm in the middle of it.
    assert!(height_over_zero(&pts, 2, -2.0, 2.0).0.abs() < 0.03, "{}", height_over_zero(&pts, 2, -2.0, 2.0).0);
}

#[test]
fn the_bias_can_be_switched_off() {
    // The wall scene of the bias test: without the bias term the wall (seen by scan 2 only) keeps
    // its place along x, and the plane offset is taken out by a lift.
    let mut pts = plane((0.0, 40.0), (0.0, 40.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((10.0, 40.0), (0.0, 40.0), 0.1, 0.0, 2, 0.1, false));
    for i in 0..100 {
        for j in 0..130 {
            pts.push(wp(Vec3::new(60.0, j as f32 * 0.3, 0.1 + i as f32 * 0.03), Vec3::X, 2));
        }
    }
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig { bias: false, ..Default::default() });
    assert_eq!(out.corrections.len(), 1);
    assert_eq!(out.corrections[0].bias_mm, 0.0);
    let wall_x: f32 = pts.iter().filter(|p| p.scan == 2 && p.n.x > 0.9).map(|p| p.p.x).sum::<f32>() / 13000.0;
    assert!((wall_x - 60.0).abs() < 0.01, "the wall moved to x = {wall_x}");
    assert!(height_over_zero(&pts, 2, 15.0, 35.0).0.abs() < 0.03);
}


/// Heights of scan `scan`'s points over the plane z = `slope` x, for x in `x0..x1` (mean).
fn height_over_slope(pts: &[WorkPoint], scan: u8, slope: f32, x0: f32, x1: f32) -> f32 {
    let h: Vec<f32> = pts.iter().filter(|p| p.scan == scan && p.p.x >= x0 && p.p.x <= x1).map(|p| p.p.z - slope * p.p.x).collect();
    assert!(!h.is_empty(), "no points of scan {scan} in x {x0}..{x1}");
    h.iter().sum::<f32>() / h.len() as f32
}

#[test]
fn samples_towards_a_scan_that_does_not_move_pull_all_the_way() {
    // Scan 3 is 1.5 degrees off the anchor over their overlap, which is a misalignment: it is left
    // alone. Scan 2 sits 0.1 mm above scan 3 and meets only scan 3, so it has to come all the way
    // down to it (not half way, as if scan 3 would move the other half).
    let slope = 1.5f32.to_radians().tan();
    let mut pts = plane((-60.0, 20.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((-20.0, 40.0), (0.0, 60.0), 0.0, slope, 3, 0.05, false));
    pts.extend(plane((30.0, 90.0), (0.0, 60.0), 0.1, slope, 2, 0.1, false));
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig { rounds: 1, ..Default::default() });
    assert!(out.skipped.iter().any(|(s, why)| *s == 3 && why.contains("misalignment")), "{:?}", out.skipped);
    assert!(out.corrections.iter().all(|c| c.scan != 3), "{:?}", out.corrections);
    let off = height_over_slope(&pts, 2, slope, 32.0, 38.0) - height_over_slope(&pts, 3, slope, 32.0, 38.0);
    assert!(off.abs() < 0.02, "scan 2 is still {off} mm off scan 3 (0.1 before, 0.05 half way)");
}

#[test]
fn a_scan_whose_full_correction_is_refused_still_gets_the_offset_only_shift() {
    // Pass 2 is turned 0.8 degrees over the misalignment cap and sits 0.12 mm above pass 1 at the
    // middle of their overlap (the gap runs from -0.16 mm at x = -20 to +0.40 mm at x = 20), so the
    // fitted correction is refused. Pass 2 is above pass 1 over the overlap as a whole (median
    // +0.12 mm), which the old offset-only equalisation took out - and the solid of the real scans
    // needs that shift (genus 10 against 17 without it), so a refused scan falls back to it.
    let slope = 0.8f32.to_radians().tan();
    let scene = || {
        let mut pts = plane((-60.0, 20.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
        pts.extend(plane((-20.0, 60.0), (0.0, 60.0), 0.12, slope, 2, 0.1, false));
        pts
    };
    let mut pts = scene();
    let anchor_before: Vec<Vec3> = pts.iter().filter(|p| p.scan == 1).map(|p| p.p).collect();
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig::default());
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && why.contains("misalignment")), "{:?}", out.skipped);
    let c = out.corrections.iter().find(|c| c.scan == 2).expect("the offset-only fallback was not applied");
    assert_eq!(c.rotation_deg().0, 0.0, "an offset-only correction does not turn the scan: {c:?}");
    assert!(c.mean_shift_mm < -0.08, "pass 2 should come down by its offset (about 0.1 mm): {c:?}");
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && why.contains("offset-only rule")), "the fallback is not reported: {:?}", out.skipped);
    // Its RMS in the report is the scan's overlap's, before and after, not zero.
    assert!(c.rms_before_mm > 0.05 && c.rms_after_mm > 0.0 && c.rms_after_mm < c.rms_before_mm, "{c:?}");
    // The pair is closer than before, and its RMS is not worse.
    let pair = out.pairs.iter().find(|p| (p.a, p.b) == (1, 2)).expect("pair 1-2 reported");
    assert!(pair.mean_after_mm.abs() < 0.5 * pair.mean_before_mm.abs(), "{pair:?}");
    assert!(pair.rms_after_mm <= pair.rms_before_mm + 0.01, "{pair:?}");
    // The anchor never moves, and the refused scan got exactly one correction.
    assert!(anchor_before.iter().zip(pts.iter().filter(|p| p.scan == 1)).all(|(a, b)| *a == b.p), "the anchor moved");
    assert_eq!(out.corrections.iter().filter(|c| c.scan == 2).count(), 1, "{:?}", out.corrections);
    // The old rule without the fallback is round 1's behaviour: the scan is left alone.
    let mut pts = scene();
    let off = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig { fallback_offset: false, ..Default::default() });
    assert!(off.corrections.is_empty(), "{:?}", off.corrections);
    assert!(off.skipped.iter().any(|(s, why)| *s == 2 && why.contains("misalignment")), "{:?}", off.skipped);
    // `bias: false` promises "rigid only", and the fallback shift is a depth bias: no shift either.
    let mut pts = scene();
    let no_bias = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig { bias: false, ..Default::default() });
    assert!(no_bias.corrections.is_empty(), "a bias-only shift was applied with the bias term switched off: {:?}", no_bias.corrections);
    assert!(no_bias.skipped.iter().any(|(s, why)| *s == 2 && why.contains("misalignment")), "{:?}", no_bias.skipped);
    // Through Make Solid, and the config switches reach it.
    let input = solid_points(&scene());
    let run = |cfg: SolidConfig| build_solid(&input, &[], &SolidConfig { cell_mm: 1.0, hole_fill: None, ..cfg }).report;
    let on = run(SolidConfig::default());
    assert!(on.scan_corrections.iter().any(|c| c.scan == 2), "{:?} / {:?}", on.scan_corrections, on.scan_skips);
    assert!(on.scan_skips.iter().any(|(s, why)| *s == 2 && why.contains("offset-only rule")), "{:?}", on.scan_skips);
    assert!(run(SolidConfig { offset_fallback: false, ..Default::default() }).scan_corrections.is_empty());
    assert!(run(SolidConfig { equalise_bias: false, ..Default::default() }).scan_corrections.is_empty(), "the bias switch does not reach the fallback");
    assert!(run(SolidConfig { offset_checks: false, ..Default::default() }).scan_corrections.is_empty(), "offset_checks = false does not turn the fallback off");
}

/// The scene of [`an_offset_only_shift_that_would_worsen_a_pair_is_left_alone`]: pass 1 (the anchor)
/// is flat; pass 2 is a 0.1 mm shelf over 55 % of their overlap and a -0.36 mm shelf over the rest,
/// and the step between them is a rotation about y of about 0.9 degrees, over the cap, so its
/// fitted correction is refused. Its median offset is +0.1 mm but its mean is -0.1 mm.
fn skewed_offset_pair() -> Vec<WorkPoint> {
    let mut pts = plane((-60.0, 30.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
    for mut p in plane((-20.0, 25.0), (0.0, 60.0), 0.0, 0.0, 2, 0.1, false) {
        p.p.z += if p.p.x <= 5.0 { 0.1 } else { -0.36 };
        pts.push(p);
    }
    pts
}

#[test]
fn an_offset_only_shift_that_would_worsen_a_pair_is_left_alone() {
    // Pass 2's full correction is refused (the step reads as a turn of about 0.9 degrees about y).
    // Its median offset is +0.1 mm, but shifting it down by that makes the pair's mean worse
    // (|mean| from about 0.1 to 0.2 mm) and its RMS grow, so the pair check declines the shift and
    // says why. The local-cost clause describes a shift that was applied, so it must not appear
    // on a declined one.
    let mut pts = skewed_offset_pair();
    let before: Vec<Vec3> = pts.iter().filter(|p| p.scan == 2).map(|p| p.p).collect();
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig::default());
    assert!(out.skipped.iter().any(|(s, why)| *s == 2 && why.contains("misalignment")), "{:?}", out.skipped);
    assert!(out.corrections.is_empty(), "a shift that worsens a pair was applied: {:?}", out.corrections);
    let declined = out.skipped.iter().find(|(s, why)| *s == 2 && why.contains("left alone")).expect("the declined shift is not reported").1.clone();
    assert!(declined.contains("would take the RMS offset") || declined.contains("would take the mean offset"), "{declined}");
    assert!(declined.contains("(limit +0.03 mm)"), "the pair's numbers are not in the line: {declined}");
    assert!(!declined.contains("it takes the local offset"), "a shift that was not applied reports its local cost: {declined}");
    assert!(before.iter().zip(pts.iter().filter(|p| p.scan == 2)).all(|(a, b)| *a == b.p), "the declined scan moved");
    // With the gate off (the comparison mode) the old shift is applied.
    let mut pts = skewed_offset_pair();
    let off = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig { fallback_check: false, ..Default::default() });
    let c = off.corrections.iter().find(|c| c.scan == 2).expect("the ungated fallback was not applied");
    assert!((c.bias_mm + 0.1).abs() < 0.03 && c.rotation_deg().0 == 0.0, "{c:?}");
    assert!(off.skipped.iter().any(|(s, why)| *s == 2 && why.contains("offset-only rule")), "{:?}", off.skipped);
    assert!(!off.skipped.iter().any(|(s, why)| *s == 2 && why.contains("left alone")), "{:?}", off.skipped);
}

#[test]
fn a_corrected_scan_does_not_also_get_the_offset_only_shift() {
    // Scan 2 is a plain 0.1 mm offset and gets the full correction. Scan 3 is turned 0.8 degrees
    // about x, over the cap, and is refused, so it gets the offset-only shift instead. The anchor
    // must not move, and a scan with a full correction must not be shifted a second time.
    let tilt = 0.8f32.to_radians().tan();
    let mut pts = plane((-60.0, 20.0), (0.0, 60.0), 0.0, 0.0, 1, 0.0, false);
    pts.extend(plane((-20.0, 20.0), (0.0, 60.0), 0.1, 0.0, 2, 0.1, false));
    let mut s3 = plane((-60.0, -30.0), (0.0, 60.0), 0.1, 0.0, 3, 0.2, false);
    for p in s3.iter_mut() {
        p.p.z += tilt * (p.p.y - 30.0);
    }
    pts.extend(s3);
    let anchor_before: Vec<Vec3> = pts.iter().filter(|p| p.scan == 1).map(|p| p.p).collect();
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig::default());
    assert!(out.skipped.iter().any(|(s, why)| *s == 3 && why.contains("misalignment")), "{:?}", out.skipped);
    assert_eq!(out.corrections.iter().filter(|c| c.scan == 1).count(), 0, "the anchor moved: {:?}", out.corrections);
    assert!(anchor_before.iter().zip(pts.iter().filter(|p| p.scan == 1)).all(|(a, b)| *a == b.p), "the anchor moved");
    assert_eq!(out.corrections.iter().filter(|c| c.scan == 2).count(), 1, "{:?}", out.corrections);
    assert!(!out.skipped.iter().any(|(s, why)| *s == 2 && why.contains("offset-only rule")), "a corrected scan also got the fallback: {:?}", out.skipped);
    let c3 = out.corrections.iter().find(|c| c.scan == 3).expect("scan 3's offset-only fallback is missing");
    assert_eq!(c3.rotation_deg().0, 0.0, "{c3:?}");
    assert!(c3.mean_shift_mm < -0.05, "{c3:?}");
    assert!(out.skipped.iter().any(|(s, why)| *s == 3 && why.contains("offset-only rule")), "{:?}", out.skipped);
}

#[test]
fn four_scans_in_a_chain_all_follow_the_anchor() {
    // The pair check's step budget grows with the number of scans: a chain of four, each 0.1 mm
    // off its neighbour (and the last two also off in the other direction), ends up on the anchor.
    let mut pts = plane((0.0, 40.0), (0.0, 40.0), 0.0, 0.0, 1, 0.0, false);
    for (scan, x0, dz) in [(2u8, 30.0, 0.1), (3, 60.0, -0.08), (4, 90.0, 0.12)] {
        pts.extend(plane((x0, x0 + 40.0), (0.0, 40.0), dz, 0.0, scan, 0.07 * scan as f32, false));
    }
    let out = prep::equalise_scan_offsets_full(&mut pts, &OffsetConfig::default());
    assert_eq!(out.corrections.len(), 3, "{:?} / {:?}", out.corrections, out.skipped);
    for (scan, x0) in [(2u8, 32.0), (3, 62.0), (4, 92.0)] {
        let (mean, _) = height_over_zero(&pts, scan, x0, x0 + 8.0);
        assert!(mean.abs() < 0.03, "scan {scan} is {mean} mm off the anchor's plane; {:?}", out.skipped);
    }
}

fn solid_points(pts: &[WorkPoint]) -> Vec<SolidPoint> {
    pts.iter().map(|p| SolidPoint { position: p.p, normal: p.n, scan: p.scan }).collect()
}

#[test]
fn make_solid_passes_the_anchor_and_the_check_switch_on_to_the_offsets() {
    let input = solid_points(&far_strip_scene());
    let run = |cfg: SolidConfig| build_solid(&input, &[], &SolidConfig { cell_mm: 1.0, hole_fill: None, ..cfg }).report;
    // On: anchor 1 (lowest id), the pair check limits scan 2 at the strip, the pairs are reported.
    let on = run(SolidConfig::default());
    assert_eq!(on.anchor_scan, Some(1));
    assert!(on.scan_skips.iter().any(|(s, why)| *s == 2 && why.contains("offset to scan 1")), "{:?}", on.scan_skips);
    let pair = on.scan_pairs.iter().find(|p| (p.a, p.b) == (1, 2)).expect("pair 1-2 reported");
    assert!(pair.mean_after_mm.abs() <= pair.mean_before_mm.abs() + 0.035, "{pair:?}");
    assert!(on.to_json().contains("\"scan_pairs\""));
    // Off: the first build's offsets (no pair check, no lever limit): no such reason, the strip rises.
    let off = run(SolidConfig { offset_checks: false, ..Default::default() });
    assert!(!off.scan_skips.iter().any(|(_, why)| why.contains("offset to scan")), "{:?}", off.scan_skips);
    let strip = |c: &[prep::ScanCorrection]| c.iter().find(|c| c.scan == 2).map(|c| c.mean_shift_mm);
    assert_ne!(strip(&on.scan_corrections), strip(&off.scan_corrections), "the switch changes nothing");
    // The anchor and the priority list decide which scan stays.
    assert_eq!(run(SolidConfig { anchor_scan: Some(2), ..Default::default() }).anchor_scan, Some(2));
    assert_eq!(run(SolidConfig { scan_priority: vec![3, 1], ..Default::default() }).anchor_scan, Some(3));
    // No equalising at all: nothing reported.
    let none = run(SolidConfig { equalise_offsets: false, ..Default::default() });
    assert!(none.scan_corrections.is_empty() && none.scan_pairs.is_empty() && none.anchor_scan.is_none());
}
