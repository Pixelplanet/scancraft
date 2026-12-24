//! Step 1, outside the library: does `find_table` without an up hint, plus evidence, pick the
//! right plane on every raw pass and none on passes without a table?

use std::collections::{HashMap, HashSet};

use glam::{Vec2, Vec3};
use scancraft_core::Point3D;
use scancraft_fusion::{cut_deletes_its_body, find_table, segment_on_table_with_margin, KnownTable, SegmentConfig, SegmentLabel, SupportPlane, TableSource};

/// Half width of the band the evidence is measured in: a 1 mm plate on the table stays out of it.
const BAND: f32 = 0.5;
const CELL: f32 = 4.0;

pub struct Evidence {
    pub plane: SupportPlane,
    pub source: TableSource,
    pub rms: f32,
    pub net: bool,
    /// Points on the plane that face it, and the share of them outside the convex hull of the
    /// chosen piece and of everything above.
    pub on: usize,
    pub outside_piece: f32,
    pub outside_all: f32,
    /// Points on the plane over the points just below it (-0.5 to -1.5 mm), facing the same way.
    pub flat: f32,
    /// Share of the plane's outer boundary with points under it (0.6 to 12 mm below).
    pub walled: f32,
    pub boundary: usize,
    /// Share of the pass above the plane, and more than 2 mm below it.
    pub above: f32,
    pub below: f32,
    pub kept: usize,
    pub margin: f32,
    /// Largest lower parallel surface: depth, points, share of them beside the plane's footprint.
    pub lower: Option<(f32, usize, f32)>,
    /// Sectors (of 16, seen from the piece's middle) in which the plane is seen beyond the piece.
    pub sectors: usize,
}

fn facing(n: Vec3, up: Vec3) -> bool {
    n.length_squared() < 0.25 || n.dot(up).abs() >= 0.906
}

pub fn hull(mut p: Vec<Vec2>) -> Vec<Vec2> {
    p.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let mut h: Vec<Vec2> = Vec::new();
    for pass in 0..2 {
        let start = h.len();
        let order: Vec<Vec2> = if pass == 0 { p.clone() } else { p.iter().rev().copied().collect() };
        for q in order {
            while h.len() >= start + 2 && (h[h.len() - 1] - h[h.len() - 2]).perp_dot(q - h[h.len() - 2]) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
    }
    h
}

pub fn inside(hull: &[Vec2], q: Vec2, slack: f32) -> bool {
    hull.len() >= 3 && (0..hull.len()).all(|k| {
        let (a, b) = (hull[k], hull[(k + 1) % hull.len()]);
        (b - a).perp_dot(q - a) / (b - a).length().max(1e-6) >= -slack
    })
}

pub fn evidence(points: &[Point3D]) -> Option<Evidence> {
    let cfg = SegmentConfig::default();
    let pos: Vec<Vec3> = points.iter().map(|p| Vec3::from(p.position)).collect();
    let nor: Vec<Vec3> = points.iter().map(|p| Vec3::from(p.normal).normalize_or_zero()).collect();
    let fit = find_table(&pos, Some(&nor), &cfg, None)?;
    let plane = fit.plane;
    let net = cut_deletes_its_body(&pos, Some(&nor), &plane, 0.5);
    let table = KnownTable::around(plane, 0.5, pos.iter().copied());
    let (seg, margin) = segment_on_table_with_margin(&pos, Some(&nor), &cfg, None, &table);
    let up = plane.normal;
    let (u, v) = (up.any_orthonormal_vector(), up.cross(up.any_orthonormal_vector()));
    let flat2 = |p: Vec3| Vec2::new(u.dot(p - plane.point), v.dot(p - plane.point));
    let key = |p: Vec3| (flat2(p) / CELL).floor().as_ivec2().to_array();
    let h: Vec<f32> = pos.iter().map(|p| plane.height_of(*p)).collect();
    let on: Vec<usize> = (0..pos.len()).filter(|&i| h[i].abs() <= BAND && facing(nor[i], up)).collect();
    let under = (0..pos.len()).filter(|&i| h[i] < -BAND && h[i] > -3.0 * BAND && facing(nor[i], up)).count();
    let piece: Vec<Vec2> = (0..pos.len()).filter(|&i| seg.labels[i] == SegmentLabel::Object).map(|i| flat2(pos[i])).collect();
    let all: Vec<Vec2> = (0..pos.len()).filter(|&i| h[i] > BAND).map(|i| flat2(pos[i])).collect();
    let kept = piece.len();
    let middle = piece.iter().copied().sum::<Vec2>() / kept.max(1) as f32;
    let (hp, ha) = (hull(piece), hull(all));
    let share = |hl: &[Vec2]| on.iter().filter(|&&i| !inside(hl, flat2(pos[i]), 1.0)).count() as f32 / on.len().max(1) as f32;
    let (outside_piece, outside_all) = (share(&hp), share(&ha));
    let mut sector = [0usize; 16];
    for &i in &on {
        let q = flat2(pos[i]);
        if !inside(&hp, q, 2.0) {
            let a = (q - middle).to_angle() / std::f32::consts::TAU + 0.5;
            sector[((a * 16.0) as usize).min(15)] += 1;
        }
    }
    let region: HashSet<[i32; 2]> = on.iter().map(|&i| key(pos[i])).collect();
    let covered: HashSet<[i32; 2]> = (0..pos.len()).filter(|&i| h[i] > BAND).map(|i| key(pos[i])).collect();
    let wall: HashSet<[i32; 2]> = (0..pos.len()).filter(|&i| h[i] < -0.6 && h[i] > -12.0).map(|i| key(pos[i])).collect();
    let around = |c: [i32; 2]| (-1..=1).flat_map(move |x| (-1..=1).map(move |y| [c[0] + x, c[1] + y]));
    let edge: Vec<[i32; 2]> = region.iter().copied().filter(|c| around(*c).any(|n| !region.contains(&n) && !covered.contains(&n))).collect();
    let walled = edge.iter().filter(|c| around(**c).any(|n| wall.contains(&n))).count() as f32 / edge.len().max(1) as f32;
    // The largest lower parallel surface, 3 to 120 mm down, in 0.5 mm slices.
    let mut slices: HashMap<i32, usize> = HashMap::new();
    for i in (0..pos.len()).filter(|&i| h[i] < -3.0 && h[i] > -120.0 && facing(nor[i], up)) {
        *slices.entry((-h[i] / 0.5) as i32).or_default() += 1;
    }
    let window = |k: i32| (k - 1..=k + 1).map(|j| slices.get(&j).copied().unwrap_or(0)).sum::<usize>();
    let grown: HashSet<[i32; 2]> = region.iter().chain(&covered).flat_map(|c| around(*c)).collect();
    let lower = slices.keys().map(|&k| (window(k), k)).max().map(|(n, k)| {
        let depth = (k as f32 + 0.5) * 0.5;
        let near: Vec<usize> = (0..pos.len()).filter(|&i| (h[i] + depth).abs() <= 0.75 && facing(nor[i], up)).collect();
        (depth, n, near.iter().filter(|&&i| !grown.contains(&key(pos[i]))).count() as f32 / near.len().max(1) as f32)
    });
    Some(Evidence {
        plane,
        source: fit.source,
        rms: fit.rms_mm,
        net,
        on: on.len(),
        outside_piece,
        outside_all,
        flat: on.len() as f32 / (on.len() + under).max(1) as f32,
        walled,
        boundary: edge.len(),
        above: h.iter().filter(|h| **h > BAND).count() as f32 / pos.len() as f32,
        below: h.iter().filter(|h| **h < -2.0).count() as f32 / pos.len() as f32,
        kept,
        margin,
        lower,
        sectors: sector.iter().filter(|n| **n >= 10).count(),
    })
}

/// One line per pass: the evidence, and what the plane lies on by the exact classes.
pub fn line(name: &str, points: &[Point3D], class: Option<&[u8]>) -> String {
    let Some(e) = evidence(points) else { return format!("{name:<34} no plane") };
    let on = class.map_or(String::new(), |class| {
        let mut n = [0usize; 7];
        for (p, c) in points.iter().zip(class) {
            if e.plane.height_of(Vec3::from(p.position)).abs() < 0.4 {
                n[*c as usize] += 1;
            }
        }
        let k = (0..7).max_by_key(|k| n[*k]).unwrap();
        format!(" on {} {:.0}%", ["PART", "PART", "desk", "DISC", "clutter", "ondisc", "stray"][k], 100.0 * n[k] as f32 / n.iter().sum::<usize>().max(1) as f32)
    });
    format!(
        "{name:<34}{on:<14} {:?} net {} rms {:.3} on {:>6} out piece {:.2} all {:.2} flat {:.2} walled {:.2} ({}) above {:.2} below {:.2} sectors {:>2} kept {} x{:.1} lower {}",
        e.source,
        e.net as u8,
        e.rms,
        e.on,
        e.outside_piece,
        e.outside_all,
        e.flat,
        e.walled,
        e.boundary,
        e.above,
        e.below,
        e.sectors,
        e.kept,
        e.margin,
        e.lower.map_or("-".into(), |(d, n, b)| format!("{d:.1} mm {n} beside {b:.2}"))
    )
}
