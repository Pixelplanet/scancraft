//! Runs the real laser code on one frame and says, for every left line sample, whether it became
//! a point and, if not, which stage lost it.
//!
//! The points come from [`LaserLineDepth::process`]. The stages are read from the code's public
//! parts ([`extract_lines`], [`LaserLineDepth::pair_candidates`], the factory model); the points
//! rebuilt from them must be exactly the points of the real cloud, which [`trace`] checks.

use glam::Vec3;
use scancraft_core::SensorFrame;
use scancraft_laser::chains::Chain;
use scancraft_laser::metro::{MetroModel, LINES_PER_DIRECTION};
use scancraft_laser::stereo::{Candidate, Rectified};
use scancraft_laser::{
    extract_lines, FrameLines, FramePairing, FrameStats, LaserLineDepth, Pattern, METRO_KEEP_FACTOR, METRO_MIN_FRACTION, METRO_MIN_SAMPLES,
    METRO_TOLERANCE_PX,
};

/// The depth source as the app sets it up when the scanner gives its factory model, but without
/// the per-scanner plane cache. Fails when a `SCANCRAFT_LASER_*` switch would change the code.
pub fn depth_source(pattern: Pattern, model: &MetroModel) -> LaserLineDepth {
    if let Some((k, _)) = std::env::vars().find(|(k, _)| k.starts_with("SCANCRAFT_LASER_")) {
        panic!("{k} is set: unset every SCANCRAFT_LASER_* variable, they change the code under test");
    }
    let mut d = LaserLineDepth::without_cache(pattern);
    d.set_metro(model.clone());
    d
}

/// What became of one left chain sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Fate {
    Point,
    /// Its chain has no right chain at a possible depth.
    NoCandidate,
    /// Its chain has candidates but none fits a model line (or the single plane).
    NoPartner,
    /// Every fitting candidate fits two model lines at once.
    TwoLinesFit,
    /// Two partners on the same model line: the whole chain is dropped.
    TwoPartnersSameLine,
    /// Two partners on different model lines: the whole chain is dropped.
    TwoPartnersOtherLines,
    /// Its chain has its partner, but the right chain has a gap at this row.
    GapInPartner,
    /// Its chain has its partner, but this sample is too far from the model (or plane).
    Dropped,
}

pub const FATES: [Fate; 8] = [
    Fate::Point,
    Fate::NoCandidate,
    Fate::NoPartner,
    Fate::TwoLinesFit,
    Fate::TwoPartnersSameLine,
    Fate::TwoPartnersOtherLines,
    Fate::GapInPartner,
    Fate::Dropped,
];

#[derive(Debug, Clone)]
pub struct Sample {
    /// Index of the left chain and of the sample in it.
    pub chain: usize,
    pub index: usize,
    /// Rectified left position.
    pub u: f32,
    pub v: f32,
    /// Raw left position.
    pub raw: (f32, f32),
    pub fate: Fate,
    /// The model line the pairing chose (cross lines).
    pub line: Option<usize>,
    /// Rectified right column of the chosen partner at this row.
    pub u_right: Option<f32>,
    /// Raw right position of the same.
    pub raw_right: Option<(f32, f32)>,
    /// |model - found| right column of the chosen partner, px (cross lines).
    pub residual: Option<f32>,
    /// The point in the rectified left optical frame, mm (only for [`Fate::Point`]).
    pub point: Option<Vec3>,
}

pub struct Trace {
    pub stats: FrameStats,
    pub lines: FrameLines,
    pub pairing: FramePairing,
    pub samples: Vec<Sample>,
    /// The real cloud's positions (scanner frame), sorted.
    pub cloud: Vec<[u32; 3]>,
}

impl Trace {
    /// -1 / +1: the cross-line direction most left samples belong to.
    pub fn family(&self) -> i8 {
        let n = |up: bool| self.lines.left.iter().filter(|c| (c.slope > 0.0) == up).map(|c| c.points.len()).sum::<usize>();
        if n(true) >= n(false) {
            1
        } else {
            -1
        }
    }
}

/// |model - found| right column for every sample of a candidate (`None` across a gap).
fn residuals(model: &MetroModel, direction: usize, line: usize, cand: &Candidate, right: &Chain) -> Vec<Option<f32>> {
    let Some(block) = model.line(direction, line) else { return vec![None; cand.pixels.len()] };
    cand.pixels
        .iter()
        .map(|&(u, v)| {
            let seen = right.u_at(v, 3.0)?;
            let predicted = block.right_from_left_refined(u as f64, v as f64).unwrap_or_else(|| block.right_from_left(u as f64, v as f64)) as f32;
            predicted.is_finite().then_some((predicted - seen).abs())
        })
        .collect()
}

/// The model lines a candidate fits, by the rule of the pairing.
pub fn fitting_lines(model: &MetroModel, direction: usize, cand: &Candidate, right: &Chain) -> Vec<usize> {
    (0..LINES_PER_DIRECTION)
        .filter(|&line| {
            let mut r: Vec<f32> = residuals(model, direction, line, cand, right).into_iter().flatten().collect();
            if r.len() < METRO_MIN_SAMPLES {
                return false;
            }
            let within = r.iter().filter(|&&e| e <= METRO_TOLERANCE_PX).count();
            r.sort_by(f32::total_cmp);
            within as f32 / r.len() as f32 >= METRO_MIN_FRACTION && r[r.len() / 2] <= METRO_TOLERANCE_PX
        })
        .collect()
}

/// Raw position of a chain at rectified row `v`, by the same straight line as `Chain::u_at`.
fn raw_at(c: &Chain, v: f32) -> Option<(f32, f32)> {
    c.u_at(v, 3.0)?;
    let i = c.points.partition_point(|p| p.1 < v);
    if i == 0 {
        return Some(c.raw[0]);
    }
    let j = i.min(c.points.len() - 1);
    let (a, b) = (c.points[i - 1].1, c.points[j].1);
    let t = if b > a { (v - a) / (b - a) } else { 0.0 };
    let (p, q) = (c.raw[i - 1], c.raw[j]);
    Some((p.0 + (q.0 - p.0) * t, p.1 + (q.1 - p.1) * t))
}

fn sorted_bits(points: impl Iterator<Item = [f32; 3]>) -> Vec<[u32; 3]> {
    // `+ 0.0` turns -0 into 0, so equal numbers have equal bits.
    let mut v: Vec<[u32; 3]> = points.map(|p| p.map(|x| (x + 0.0).to_bits())).collect();
    v.sort_unstable();
    v
}

/// Order-independent hash of a cloud's positions (FNV-1a over the sorted bits).
pub fn cloud_hash(cloud: &[[u32; 3]]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for b in cloud.iter().flatten().flat_map(|x| x.to_le_bytes()) {
        h = (h ^ b as u64).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

pub fn trace(depth: &mut LaserLineDepth, frame: &SensorFrame) -> Option<Trace> {
    let laser = depth.process(frame)?;
    let lines = extract_lines(frame, &depth.params, depth.pattern())?;
    let families: Vec<i8> = lines.candidates.iter().map(|c| if lines.left[c.left].slope > 0.0 { 1 } else { -1 }).collect();
    let pairing = depth.pair_candidates(&lines.left, &lines.right, &lines.candidates, &families, &lines.geometry);
    let geometry: Rectified = lines.geometry;
    let cross = depth.pattern() == Pattern::Cross;
    let model = depth.metro().expect("the factory model is set");

    let mut of_chain: Vec<Vec<usize>> = vec![Vec::new(); lines.left.len()];
    for (i, c) in lines.candidates.iter().enumerate() {
        of_chain[c.left].push(i);
    }
    let mut chosen = vec![None; lines.left.len()];
    for c in &pairing.chosen {
        chosen[lines.candidates[c.candidate].left] = Some(*c);
    }
    let mut samples = Vec::new();
    for (ci, chain) in lines.left.iter().enumerate() {
        let direction = usize::from(chain.slope > 0.0);
        let whole = match chosen[ci] {
            Some(_) => None,
            None if of_chain[ci].is_empty() => Some(Fate::NoCandidate),
            None if !cross => Some(Fate::NoPartner),
            None => {
                let fits: Vec<Vec<usize>> =
                    of_chain[ci].iter().map(|&i| fitting_lines(model, direction, &lines.candidates[i], &lines.right[lines.candidates[i].right])).collect();
                let single: Vec<usize> = fits.iter().filter(|f| f.len() == 1).map(|f| f[0]).collect();
                Some(match single.len() {
                    0 if fits.iter().any(|f| f.len() > 1) => Fate::TwoLinesFit,
                    0 => Fate::NoPartner,
                    _ if single.iter().all(|l| *l == single[0]) => Fate::TwoPartnersSameLine,
                    _ => Fate::TwoPartnersOtherLines,
                })
            }
        };
        let partner = chosen[ci].map(|c| {
            let cand = &lines.candidates[c.candidate];
            let right = &lines.right[cand.right];
            let r = c.model_line.map(|l| residuals(model, direction, l, cand, right));
            (c, cand, right, r)
        });
        let mut k = 0usize;
        for (index, (&(u, v), &raw)) in chain.points.iter().zip(&chain.raw).enumerate() {
            let mut s = Sample { chain: ci, index, u, v, raw, fate: whole.unwrap_or(Fate::GapInPartner), line: None, u_right: None, raw_right: None, residual: None, point: None };
            if let Some((c, cand, right, r)) = &partner {
                s.line = c.model_line;
                // The candidate holds the samples with a partner at their row, in chain order.
                if let Some(ur) = right.u_at(v, 3.0).filter(|&ur| geometry.triangulate(u, v, ur).is_some()) {
                    let p = cand.points[k];
                    s.u_right = Some(ur);
                    s.raw_right = raw_at(right, v);
                    let keep = match (r, c.plane) {
                        (Some(r), _) => {
                            s.residual = r[k];
                            r[k].is_some_and(|e| e <= METRO_TOLERANCE_PX * METRO_KEEP_FACTOR)
                        }
                        (None, Some(plane)) => {
                            let band = if c.partial { depth.params.plane_tolerance_mm } else { 2.0 * depth.params.plane_tolerance_mm };
                            depth.planes().expect("a plane pairing").planes[plane].distance(p).abs() < band
                        }
                        (None, None) => false,
                    };
                    s.fate = if keep { Fate::Point } else { Fate::Dropped };
                    s.point = keep.then_some(p);
                    k += 1;
                }
            }
            samples.push(s);
        }
    }
    let cloud = sorted_bits(laser.cloud.points.iter().map(|p| p.position));
    let rebuilt = sorted_bits(samples.iter().filter_map(|s| s.point).map(|p| [p.x, p.z, -p.y]));
    assert_eq!(rebuilt, cloud, "the traced points are not the points of the code under test");
    Some(Trace { stats: laser.stats, lines, pairing, samples, cloud })
}
