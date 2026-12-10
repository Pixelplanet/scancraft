//! Links line-centre samples into chains (one per visible stretch of a laser line) and maps them
//! into the rectified frame, where a chain is a function `u(v)` (the POP 4 lines run at 35-55°
//! from vertical, never horizontal, so every rectified row crosses a chain at most once).

use crate::steger::LinePoint;
use scancraft_core::RawCamera;

/// A linked line in rectified coordinates, sorted by `v`.
#[derive(Debug, Clone)]
pub struct Chain {
    /// Rectified (u, v) samples, strictly increasing `v`.
    pub points: Vec<(f32, f32)>,
    /// Mean `du/dv` in the rectified frame; its sign tells the two cross-line families apart.
    pub slope: f32,
    /// The same samples in image (unrectified) coordinates, for drawing; same order as `points`.
    pub raw: Vec<(f32, f32)>,
}

impl Chain {
    pub fn v_range(&self) -> (f32, f32) {
        (self.points[0].1, self.points[self.points.len() - 1].1)
    }

    /// `u` at rectified row `v` by linear interpolation; `None` outside the chain or across a gap
    /// wider than `max_gap` rows.
    pub fn u_at(&self, v: f32, max_gap: f32) -> Option<f32> {
        let (v0, v1) = self.v_range();
        if v < v0 || v > v1 {
            return None;
        }
        let i = self.points.partition_point(|p| p.1 < v);
        if i == 0 {
            return Some(self.points[0].0);
        }
        let (a, b) = (self.points[i - 1], self.points[i.min(self.points.len() - 1)]);
        if b.1 - a.1 > max_gap {
            return None;
        }
        if b.1 <= a.1 {
            return Some(a.0);
        }
        Some(a.0 + (b.0 - a.0) * (v - a.1) / (b.1 - a.1))
    }
}

/// Union-find over sample indices.
struct Dsu(Vec<u32>);

impl Dsu {
    fn find(&mut self, mut x: u32) -> u32 {
        while self.0[x as usize] != x {
            let p = self.0[self.0[x as usize] as usize];
            self.0[x as usize] = p;
            x = p;
        }
        x
    }
    fn union(&mut self, a: u32, b: u32) {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra != rb {
            self.0[ra as usize] = rb;
        }
    }
}

/// Links samples whose centres are within `link_px` of each other and whose tangents agree,
/// keeps chains with at least `min_points` samples, and rectifies them with `camera`
/// (`None`: the image is already rectified).
pub fn link(points: &[LinePoint], width: usize, height: usize, camera: Option<&RawCamera>, link_px: f32, min_points: usize) -> Vec<Chain> {
    if points.is_empty() {
        return Vec::new();
    }
    // Samples sit on integer pixels (one per pixel at most), so a pixel grid is a perfect hash.
    let mut grid = vec![u32::MAX; width * height];
    for (i, p) in points.iter().enumerate() {
        let (x, y) = (p.u.round() as usize, p.v.round() as usize);
        if x < width && y < height {
            grid[y * width + x] = i as u32;
        }
    }
    let mut dsu = Dsu((0..points.len() as u32).collect());
    let reach = link_px.ceil() as isize;
    for (i, p) in points.iter().enumerate() {
        let (x, y) = (p.u.round() as isize, p.v.round() as isize);
        for dy in 0..=reach {
            for dx in -reach..=reach {
                if dy == 0 && dx <= 0 {
                    continue;
                }
                let (nx, ny) = (x + dx, y + dy);
                if nx < 0 || ny < 0 || nx >= width as isize || ny >= height as isize {
                    continue;
                }
                let j = grid[ny as usize * width + nx as usize];
                if j == u32::MAX {
                    continue;
                }
                let q = &points[j as usize];
                let (du, dv) = (q.u - p.u, q.v - p.v);
                if du * du + dv * dv > link_px * link_px || (p.tu * q.tu + p.tv * q.tv).abs() < 0.9 {
                    continue;
                }
                dsu.union(i as u32, j);
            }
        }
    }
    let mut groups: std::collections::HashMap<u32, Vec<usize>> = std::collections::HashMap::new();
    for i in 0..points.len() {
        let r = dsu.find(i as u32);
        groups.entry(r).or_default().push(i);
    }
    let mut chains = Vec::new();
    for idx in groups.into_values() {
        if idx.len() < min_points {
            continue;
        }
        let mut pts: Vec<((f32, f32), (f32, f32))> = idx
            .iter()
            .map(|&i| {
                let p = &points[i];
                match camera {
                    Some(c) => {
                        let (u, v) = c.rectify(p.u as f64, p.v as f64);
                        ((u as f32, v as f32), (p.u, p.v))
                    }
                    None => ((p.u, p.v), (p.u, p.v)),
                }
            })
            .collect();
        pts.sort_by(|a, b| a.0 .1.total_cmp(&b.0 .1));
        // One sample per 0.5 rows: Steger may report two neighbouring pixels of a thick line.
        let mut merged: Vec<(f32, f32)> = Vec::with_capacity(pts.len());
        let mut raw: Vec<(f32, f32)> = Vec::with_capacity(pts.len());
        for (p, r) in pts {
            match merged.last_mut() {
                Some(last) if p.1 - last.1 < 0.5 => {
                    last.0 = 0.5 * (last.0 + p.0);
                    last.1 = 0.5 * (last.1 + p.1);
                    let lr = raw.last_mut().unwrap();
                    lr.0 = 0.5 * (lr.0 + r.0);
                    lr.1 = 0.5 * (lr.1 + r.1);
                }
                _ => {
                    merged.push(p);
                    raw.push(r);
                }
            }
        }
        if merged.len() < min_points / 2 + 2 {
            continue;
        }
        let (first, last) = (merged[0], merged[merged.len() - 1]);
        let slope = (last.0 - first.0) / (last.1 - first.1).max(1e-3);
        chains.push(Chain { points: merged, slope, raw });
    }
    chains.sort_by(|a, b| a.points[0].1.total_cmp(&b.points[0].1));
    chains
}

/// Joins chains that are collinear continuations of one line split by a short break (a relief
/// edge, a shadow, a few rows Steger rejects): the second chain starts within `max_gap_rows` rows
/// of the first one's end and its first sample lies within `max_offset_px` of where the first
/// chain's direction predicts it. The slopes must agree to within `max_slope_diff`. Returns the
/// joined chains and how many joins were made.
///
/// Without this, a split right line gives one left chain two partners (the two halves), which the
/// pairing then drops as ambiguous — exactly at relief edges, where the line breaks. The pairing
/// of a joined chain also uses one straight direction instead of `Chain::u_at`'s linear bridge
/// across the gap (which flattens a jog).
pub fn join_collinear(chains: Vec<Chain>, max_gap_rows: f32, max_offset_px: f32, max_slope_diff: f32) -> (Vec<Chain>, usize) {
    let mut chains = chains;
    chains.sort_by(|a, b| a.points[0].1.total_cmp(&b.points[0].1));
    let mut out: Vec<Chain> = Vec::with_capacity(chains.len());
    let mut joined = 0usize;
    for c in chains {
        // Any earlier chain can end at this one's start (a longer parallel line may lie between
        // them in start order); the closest end wins.
        let mut best: Option<(usize, f32)> = None;
        for (idx, prev) in out.iter().enumerate() {
            let n = prev.points.len();
            if n < 2 {
                continue;
            }
            let (u0, v0) = prev.points[n - 1];
            let gap = c.points[0].1 - v0;
            if gap <= 0.0 || gap > max_gap_rows {
                continue;
            }
            // The chain's overall direction, not its last two samples: near the break Steger's
            // end effects make the last pair noisy (a 0.9-row pair gave 2.3 instead of 1.48 and
            // refused an 8 px continuation that lies 1.5 px off the slope).
            let predicted = u0 + prev.slope * gap;
            let slope_ok = (c.slope - prev.slope).abs() <= max_slope_diff;
            if slope_ok && (c.points[0].0 - predicted).abs() <= max_offset_px && best.is_none_or(|(_, g)| gap < g) {
                best = Some((idx, gap));
            }
        }
        if let Some((idx, _)) = best {
            let prev = &mut out[idx];
            prev.points.extend(c.points);
            prev.raw.extend(c.raw);
            let (first, last) = (prev.points[0], prev.points[prev.points.len() - 1]);
            prev.slope = (last.0 - first.0) / (last.1 - first.1).max(1e-3);
            joined += 1;
        } else {
            out.push(c);
        }
    }
    (out, joined)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn joins_a_collinear_split_but_not_a_parallel_neighbour() {
        // One line split into two stretches with a 2-row gap, and a parallel line 20 px away.
        let mut pts = line(20.0, 0.8, 0, 30);
        pts.extend(line(20.0, 0.8, 32, 64));
        pts.extend(line(40.0, 0.8, 0, 64));
        let chains = link(&pts, 128, 80, None, 1.6, 10);
        assert_eq!(chains.len(), 3);
        let (joined, n) = join_collinear(chains, 4.0, 2.0, 0.2);
        assert_eq!(n, 1, "the split stretch is joined");
        assert_eq!(joined.len(), 2, "the parallel line stays separate");
        let long = joined.iter().max_by_key(|c| c.points.len()).unwrap();
        assert!(long.v_range().1 - long.v_range().0 > 60.0);
        // A jog of more than `max_offset_px` is a different line, not a break.
        let a = Chain { points: vec![(20.0, 0.0), (28.0, 10.0)], slope: 0.8, raw: Vec::new() };
        let b = Chain { points: vec![(34.0, 12.0), (40.0, 20.0)], slope: 0.8, raw: Vec::new() };
        let (kept, n) = join_collinear(vec![a, b], 4.0, 2.0, 0.2);
        assert_eq!((kept.len(), n), (2, 0));
    }

    fn line(u0: f32, slope: f32, v0: usize, v1: usize) -> Vec<LinePoint> {
        let n = (1.0 + slope * slope).sqrt();
        (v0..v1)
            .map(|v| LinePoint { u: (u0 + slope * v as f32).round(), v: v as f32, tu: slope / n, tv: 1.0 / n, strength: 10.0, peak: 100.0 })
            .collect()
    }

    #[test]
    fn links_parallel_lines_separately() {
        let mut pts = line(20.0, 0.8, 0, 60);
        pts.extend(line(40.0, 0.8, 0, 60));
        pts.extend(line(120.0, -0.7, 10, 50));
        let chains = link(&pts, 128, 64, None, 1.6, 10);
        assert_eq!(chains.len(), 3);
        let neg = chains.iter().filter(|c| c.slope < 0.0).count();
        assert_eq!(neg, 1);
        let c = chains.iter().find(|c| c.slope > 0.0 && c.points[0].0 < 30.0).unwrap();
        assert!((c.u_at(30.0, 3.0).unwrap() - 44.0).abs() < 1.0);
        assert!(c.u_at(80.0, 3.0).is_none());
    }
}
