//! Which listed markers are marker sites: the app's list of a pass (Revo's `marker_framework.mkf`)
//! names every sticker Revo tracked, including those on the table and on blocks Revo cropped away,
//! and the meshers must only cut where the part has a sticker (cutting elsewhere erases real
//! surface).
//!
//! A listed marker is a site when
//!
//! 1. **a point lies within [`MARKER_ON_SURFACE_MM`]** of it: the sticker's dot (or the sheet under
//!    it) was scanned, as in every raw preview (the dot points lie 0.05–0.9 mm from the centre); or
//! 2. **it is a cut-out** ([`cutout_normal`]): Revo's *Fused* export cuts each sticker out of the
//!    cloud (a round hole of about 5.5 mm radius, nothing within 3 mm of the listed centre). The
//!    hole is recognised from the cloud around the listed centre alone: every direction has
//!    surface facing like the sheet, the nearest of it lying at about the same radius (4.5–7 mm),
//!    nothing else (a bore wall, a stray) in the hole, and no wall standing round its rim.
//!
//! A marker with a known radius below [`MIN_STICKER_RADIUS_MM`] is no sticker (Revo lists ~1 mm
//! entries on bracket edges and screw bosses) and is never a site.

use super::markers::tangent_frame;
use glam::Vec3;
use std::collections::HashMap;

/// A listed marker lies on a pass's surface when one of its points is closer than this (mm).
pub const MARKER_ON_SURFACE_MM: f32 = 3.0;

/// A listed marker with a known radius below this (mm) is not a sticker.
pub const MIN_STICKER_RADIUS_MM: f32 = 2.0;

/// The nearest points beyond the hole that give the sheet's direction.
const CUTOUT_RIM_POINTS: usize = 120;
/// Radius of the neighbourhood searched for a cut-out (mm).
const CUTOUT_REACH_MM: f32 = 10.0;
/// A cut-out's hole radius (mean over the directions) must lie in this range (mm): Revo's Fused
/// export cuts 5.5, the sticker is 5.6 across.
const CUTOUT_RADIUS_MM: (f32, f32) = (4.5, 7.0);
/// ... and no direction may differ from the shortest by more than this (a round hole, mm).
const CUTOUT_ROUNDNESS_MM: f32 = 2.0;
/// Directions the hole is measured in.
const CUTOUT_SECTORS: usize = 16;
/// Surface facing like the sheet a direction needs within the reach to count as covered (points).
const CUTOUT_MIN_POINTS: u32 = 3;
/// Directions that must be covered (of 16): a sticker near an edge or a rim has surface on one
/// side only.
const CUTOUT_MIN_DIRECTIONS: usize = 10;
/// Nothing may lie this close to the listed centre, whatever its normal (mm).
const CUTOUT_CLEAR_MM: f32 = 3.5;
/// More than this share of the points in the band round the hole's rim facing away from the sheet
/// (a bore's wall, a step) is no cut-out.
const CUTOUT_MAX_WALL_SHARE: f32 = 0.3;

/// A marker as listed (pass frame): centre, the listed normal when there is one, the listed radius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ListedMarker {
    pub centre: Vec3,
    pub normal: Option<Vec3>,
    pub radius_mm: Option<f32>,
}

/// For each listed marker the normal the meshers use for it when it is a marker site, else `None`
/// (see the module docs): the listed normal, else (a point within [`MARKER_ON_SURFACE_MM`]) the sum
/// of the surface normals around it, else (a cut-out) the sum of the normals of its rim.
///
/// `surfels` are the surface points (position, unit normal) of the pass's kept surface in the
/// markers' frame; one pass over them. Meant to replace the app's `markers_on_surface` (the app
/// calls its own 3 mm rule until it is switched over: see docs/reports/2026-11-29-marker-sites.md).
pub fn marker_sites(map: &[ListedMarker], surfels: impl Iterator<Item = (Vec3, Vec3)>) -> Vec<Option<Vec3>> {
    let reach = CUTOUT_REACH_MM;
    let cell = |p: Vec3| (p / reach).floor().as_ivec3();
    let mut cells: HashMap<glam::IVec3, Vec<usize>> = HashMap::new();
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    let candidate = |m: &ListedMarker| m.centre.is_finite() && m.radius_mm.is_none_or(|r| !(r > 0.0 && r < MIN_STICKER_RADIUS_MM));
    for (k, m) in map.iter().enumerate().filter(|(_, m)| candidate(m)) {
        let c = cell(m.centre);
        for d in (-1..=1).flat_map(|x| (-1..=1).flat_map(move |y| (-1..=1).map(move |z| glam::IVec3::new(x, y, z)))) {
            cells.entry(c + d).or_default().push(k);
        }
        lo = lo.min(m.centre - reach);
        hi = hi.max(m.centre + reach);
    }
    let mut near = vec![false; map.len()];
    let mut normal_sum = vec![Vec3::ZERO; map.len()];
    let mut around: Vec<Vec<(Vec3, Vec3)>> = vec![Vec::new(); map.len()];
    if !cells.is_empty() {
        for (p, n) in surfels.filter(|(p, _)| p.cmpge(lo).all() && p.cmple(hi).all()) {
            for &k in cells.get(&cell(p)).into_iter().flatten() {
                let d2 = p.distance_squared(map[k].centre);
                if d2 < reach * reach {
                    if d2 < MARKER_ON_SURFACE_MM * MARKER_ON_SURFACE_MM {
                        near[k] = true;
                        normal_sum[k] += n;
                        // A marker with a point within 3 mm needs no look at its surroundings.
                        around[k] = Vec::new();
                    } else if !near[k] {
                        around[k].push((p, n));
                    }
                }
            }
        }
    }
    map.iter()
        .enumerate()
        .map(|(k, m)| {
            if !candidate(m) {
                return None;
            }
            let usable = |n: Vec3| (n.is_finite() && n.length() > 1e-3).then_some(n);
            if near[k] {
                return usable(m.normal.unwrap_or(normal_sum[k]));
            }
            cutout_normal(m, &around[k]).and_then(usable)
        })
        .collect()
}

/// The sheet normal of a listed marker that sits in a cut-out (see the module docs), from the
/// surface points within [`CUTOUT_REACH_MM`] of it: the listed normal, or the normalised sum of
/// the rim's normals. `None` when the surroundings are not a round hole of about a sticker's size
/// in a sheet.
pub fn cutout_normal(m: &ListedMarker, around: &[(Vec3, Vec3)]) -> Option<Vec3> {
    if around.len() < 6 * CUTOUT_SECTORS {
        return None;
    }
    // The sheet's direction: the listed normal, else the rim's own. The rim is the nearest points
    // beyond the hole (on a thin part the far face lies a little further, with the opposite normal).
    let mut rim: Vec<(f32, Vec3)> = around.iter().map(|(p, n)| (p.distance(m.centre), *n)).filter(|(d, _)| *d > CUTOUT_RADIUS_MM.0).collect();
    let near = rim.len().min(CUTOUT_RIM_POINTS);
    if near == 0 {
        return None;
    }
    rim.select_nth_unstable_by(near - 1, |a, b| a.0.total_cmp(&b.0));
    let rim_sum: Vec3 = rim[..near].iter().map(|(_, n)| *n).sum();
    let listed = m.normal.map(Vec3::normalize_or_zero).filter(|n| *n != Vec3::ZERO);
    let n = match listed {
        // The sign comes from the data (a list's normal may point into the part).
        Some(n) => {
            if n.dot(rim_sum) < 0.0 {
                -n
            } else {
                n
            }
        }
        None => rim_sum.normalize_or_zero(),
    };
    if n == Vec3::ZERO {
        return None;
    }
    let (eu, ev) = tangent_frame(n);
    // Nearest and second nearest facing point per direction; the points that are not the sheet.
    let mut radii = [[f32::INFINITY; 2]; CUTOUT_SECTORS];
    let mut count = [0u32; CUTOUT_SECTORS];
    for (p, pn) in around {
        let d = *p - m.centre;
        let (u, v, h) = (d.dot(eu), d.dot(ev), d.dot(n));
        let r = u.hypot(v);
        if r < CUTOUT_CLEAR_MM && h.abs() < 2.0 && pn.dot(n) > -0.5 {
            // Anything standing in the hole (the far face of a thin part, facing away, is not): not
            // a cut-out.
            return None;
        }
        if pn.dot(n) < 0.5 {
            continue;
        }
        let s = (((v.atan2(u) + std::f32::consts::PI) / (std::f32::consts::TAU / CUTOUT_SECTORS as f32)) as usize).min(CUTOUT_SECTORS - 1);
        count[s] += 1;
        if r < radii[s][0] {
            radii[s][1] = radii[s][0];
            radii[s][0] = r;
        } else if r < radii[s][1] {
            radii[s][1] = r;
        }
    }
    // Directions with no surface: the sticker sat near the end of the scan (an edge, a rim). The
    // hole is judged from the directions that have some.
    let covered: Vec<bool> = count.iter().map(|&c| c >= CUTOUT_MIN_POINTS).collect();
    if covered.iter().filter(|c| **c).count() < CUTOUT_MIN_DIRECTIONS {
        return None;
    }
    // The second nearest ignores a single stray in the hole.
    let edge: Vec<f32> = radii.iter().zip(&covered).filter(|(_, c)| **c).map(|(r, _)| r[1]).filter(|r| r.is_finite()).collect();
    if edge.len() < CUTOUT_MIN_DIRECTIONS {
        return None;
    }
    let mean = edge.iter().sum::<f32>() / edge.len() as f32;
    let (lo, hi) = edge.iter().fold((f32::MAX, f32::MIN), |a, &r| (a.0.min(r), a.1.max(r)));
    if !(CUTOUT_RADIUS_MM.0..=CUTOUT_RADIUS_MM.1).contains(&mean) || hi - lo > CUTOUT_ROUNDNESS_MM {
        return None;
    }
    // No wall round the rim (a bore through a plate, a boss): in the band just outside the hole's
    // edge, points facing across the sheet's normal towards the axis are few (the far face of a wall faces away
    // from it and is not one).
    let (mut wall, mut band) = (0u32, 0u32);
    for (p, pn) in around {
        let d = *p - m.centre;
        let r = d.dot(eu).hypot(d.dot(ev));
        let s = (((d.dot(ev).atan2(d.dot(eu)) + std::f32::consts::PI) / (std::f32::consts::TAU / CUTOUT_SECTORS as f32)) as usize).min(CUTOUT_SECTORS - 1);
        if covered[s] && r >= radii[s][1] - 1.0 && r < radii[s][1] + 1.5 {
            band += 1;
            // A bore's wall faces the axis; the end face of a plate beyond the hole faces away.
            let radial = (d - n * d.dot(n)).normalize_or_zero();
            if pn.dot(n).abs() < 0.5 && pn.dot(radial) < -0.3 {
                wall += 1;
            }
        }
    }
    if band == 0 || wall as f32 > CUTOUT_MAX_WALL_SHARE * band as f32 {
        return None;
    }
    Some(n)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A plate z = 0 (normal +Z) with points on a 0.4 mm grid, none within `hole` of the origin.
    fn plate(hole: f32, extent: f32) -> Vec<(Vec3, Vec3)> {
        let mut v = Vec::new();
        let n = (extent / 0.4) as i32;
        for i in -n..=n {
            for j in -n..=n {
                let (x, y) = (i as f32 * 0.4 + 0.07 * ((j % 3) as f32), j as f32 * 0.4 + 0.05 * ((i % 4) as f32));
                if x.hypot(y) >= hole {
                    v.push((Vec3::new(x, y, 0.0), Vec3::Z));
                }
            }
        }
        v
    }

    fn listed(normal: Option<Vec3>, radius: Option<f32>) -> ListedMarker {
        ListedMarker { centre: Vec3::ZERO, normal, radius_mm: radius }
    }

    #[test]
    fn a_marker_with_a_point_within_3_mm_is_a_site_as_before() {
        let pts = plate(0.0, 12.0);
        let n = marker_sites(&[listed(None, Some(3.0))], pts.iter().copied());
        assert!(n[0].unwrap().dot(Vec3::Z) > 0.99);
        // The listed normal wins.
        let n = marker_sites(&[listed(Some(Vec3::X), Some(3.0))], pts.iter().copied());
        assert_eq!(n[0], Some(Vec3::X));
    }

    #[test]
    fn a_marker_in_a_5_5_mm_cutout_is_a_site_with_the_rim_normal() {
        let pts = plate(5.5, 14.0);
        // Listed with its normal, listed without it, and with the normal pointing into the part.
        for normal in [Some(Vec3::Z), None, Some(-Vec3::Z)] {
            let n = marker_sites(&[listed(normal, Some(3.0))], pts.iter().copied());
            let n = n[0].unwrap_or_else(|| panic!("cut-out not recognised (listed normal {normal:?})"));
            assert!(n.dot(Vec3::Z) > 0.99, "{n:?}");
        }
    }

    #[test]
    fn a_cutout_on_a_curved_sheet_is_a_site() {
        // Sphere R 15, cut-out at the top; surface normals tilt up to 40° at the reach.
        let mut pts = Vec::new();
        for i in -30..=30 {
            for j in -30..=30 {
                let (x, y) = (i as f32 * 0.4, j as f32 * 0.4);
                let r2 = x * x + y * y;
                if r2 > 100.0 || r2.sqrt() < 5.5 {
                    continue;
                }
                let p = Vec3::new(x, y, (225.0 - r2).sqrt());
                pts.push((p, p.normalize()));
            }
        }
        let m = ListedMarker { centre: Vec3::new(0.0, 0.0, 15.0), normal: Some(Vec3::Z), radius_mm: Some(3.0) };
        assert!(marker_sites(&[m], pts.iter().copied())[0].is_some());
    }

    #[test]
    fn holes_that_are_not_stickers_are_no_sites() {
        // A hole too small for a sticker (r 3.4: nothing within 3 mm, but narrower than 4.5) and a
        // large opening (r 9). Holes with surface within 3 mm of the centre follow the 3 mm rule.
        for hole in [3.4, 9.0] {
            let pts = plate(hole, 14.0);
            assert!(marker_sites(&[listed(Some(Vec3::Z), Some(3.0))], pts.iter().copied())[0].is_none(), "hole r {hole}");
        }
        // Empty space round the marker (off the part).
        assert!(marker_sites(&[listed(Some(Vec3::Z), Some(3.0))], std::iter::empty())[0].is_none());
        // A slot: surface only on two sides.
        let slot: Vec<_> = plate(0.0, 14.0).into_iter().filter(|(p, _)| p.y.abs() > 5.5).collect();
        assert!(marker_sites(&[listed(Some(Vec3::Z), Some(3.0))], slot.into_iter())[0].is_none());
    }

    #[test]
    fn the_wall_of_a_bore_makes_no_cutout() {
        // A 5.5 mm radius bore through a 3 mm plate: its wall faces the axis.
        let mut pts = plate(5.5, 14.0);
        for k in 0..72 {
            let a = k as f32 * std::f32::consts::TAU / 72.0;
            for d in 0..8 {
                let z = -0.4 * d as f32;
                pts.push((Vec3::new(5.5 * a.cos(), 5.5 * a.sin(), z), Vec3::new(-a.cos(), -a.sin(), 0.0)));
            }
        }
        assert!(marker_sites(&[listed(Some(Vec3::Z), Some(3.0))], pts.into_iter())[0].is_none());
    }

    #[test]
    fn something_in_the_hole_and_small_markers_are_no_sites() {
        let mut pts = plate(5.5, 14.0);
        // Something standing in the hole, 3.2 mm from the centre (so not within 3 mm).
        pts.push((Vec3::new(3.2, 0.0, 0.2), Vec3::Z));
        assert!(marker_sites(&[listed(Some(Vec3::Z), Some(3.0))], pts.into_iter())[0].is_none());
        // Revo's ~1 mm entries on edges are never stickers, cut-out or not.
        let pts = plate(5.5, 14.0);
        assert!(marker_sites(&[listed(Some(Vec3::Z), Some(1.0))], pts.into_iter())[0].is_none());
    }

    #[test]
    fn a_cutout_near_the_end_of_the_sheet_is_a_site() {
        // The sheet ends 8 mm from the centre on one side (10 or more of 16 directions remain);
        // its end face stands there, facing away from the hole.
        let mut pts: Vec<_> = plate(5.5, 14.0).into_iter().filter(|(p, _)| p.x < 8.0).collect();
        for j in -30..=30 {
            for d in 0..8 {
                pts.push((Vec3::new(8.0, j as f32 * 0.4, -0.4 * d as f32), Vec3::X));
            }
        }
        assert!(marker_sites(&[listed(Some(Vec3::Z), Some(3.0))], pts.into_iter())[0].is_some());
    }

    #[test]
    fn a_cutout_in_a_thin_part_with_its_far_face_scanned_is_a_site() {
        // A 1 mm sheet scanned from both sides: the far face (normal down) lies under the hole,
        // inside the clear zone, and under the rim, with the same area as the rim.
        let mut pts = plate(5.5, 14.0);
        pts.extend(plate(0.0, 14.0).into_iter().map(|(p, _)| (p - Vec3::Z, -Vec3::Z)));
        // With the listed normal (Revo's list has one; without it, or with it pointing into the part,
        // the far face under the hole is the nearer surface and wins the sign).
        let n = marker_sites(&[listed(Some(Vec3::Z), Some(3.0))], pts.iter().copied())[0];
        assert!(n.is_some_and(|n| n.dot(Vec3::Z) > 0.99), "{n:?}");
    }
}
