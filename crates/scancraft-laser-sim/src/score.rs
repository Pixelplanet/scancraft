//! What the laser code made of every truth sample, and why it failed.

use crate::render::{Clean, REFLECTED};
use crate::rig::{SimRig, HEIGHT, WIDTH};
use crate::scene::Scene;
use crate::sheets::{model_miss, Sheet, Shot};
use crate::trace::{Fate, Sample};
use crate::truth::Lit;
use scancraft_laser::metro::MetroModel;
use scancraft_laser::steger::LinePoint;

/// Limits for "good", mm along the left camera ray; the middle one names the outcome.
pub const LIMITS: [f64; 3] = [0.05, 0.10, 0.20];

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Outcome {
    /// A point of the same line in both images; its error along the left ray, mm.
    Point(f64),
    /// The point was made from two different lines or a reflection.
    WrongPair,
    Lost(Stage),
}

/// Where a truth sample got lost.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Stage {
    /// The code found no line centre here in the left image.
    NoCentre,
    /// It found one, but its stretch was too short to be used.
    ShortChain,
    /// The left chain lost it (see [`Fate`]).
    Chain(Fate),
}

/// Why a truth sample failed: the first that fits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Cause {
    WrongPair,
    /// The factory model given to the code is more than 1.2 px off the true sheet here, or it is
    /// more than 1.5 px off (the pairing's tolerance) on a fifth of the stretch, so that the
    /// whole line is refused.
    ModelEdge,
    /// Two lines touch within 5 px at a depth step.
    LinesTouch,
    /// Within 1.5 mm of an edge or depth step.
    Edge,
    /// The surface strip is shorter than 5 mm along the line.
    ShortStrip,
    /// Tilted more than 65 degrees to a camera or the projector.
    Steep,
    /// No line centre here, or the chain is broken by missing centres, in either image.
    MissingCentre,
    TwoPartnersSameLine,
    Saturated,
    /// Peak under 60 grey.
    Faint,
    Plain,
}

pub const CAUSES: [(Cause, &str); 11] = [
    (Cause::WrongPair, "wrong pair"),
    (Cause::ModelEdge, "model edge (> 1.2 px)"),
    (Cause::LinesTouch, "lines touch at a step"),
    (Cause::Edge, "within 1.5 mm of an edge"),
    (Cause::ShortStrip, "strip shorter than 5 mm"),
    (Cause::Steep, "tilt over 65 degrees"),
    (Cause::MissingCentre, "missing centre, broken chain"),
    (Cause::TwoPartnersSameLine, "two partners, same line"),
    (Cause::Saturated, "saturated"),
    (Cause::Faint, "peak under 60 grey"),
    (Cause::Plain, "plain"),
];

#[derive(Debug, Clone)]
pub struct Scored {
    pub outcome: Outcome,
    /// The circumstances of the sample, whatever its outcome.
    pub cause: Cause,
    /// The model given to the code is far from the truth here.
    pub model_edge: bool,
    /// Position of the matched chain sample in [`crate::trace::Trace::samples`].
    pub sample: Option<usize>,
}

impl Scored {
    pub fn is_good(&self, limit: f64) -> bool {
        matches!(self.outcome, Outcome::Point(e) if e <= limit)
    }
}

pub struct Score {
    /// Truth samples ([`Lit::counts`]) with what became of them.
    pub samples: Vec<(Lit, Scored)>,
    /// Points further than 2 px from every lit point the left camera sees in their row or the next, also at the border of the
    /// image, where a lit point is no truth sample but the code still finds lines.
    pub ghosts: usize,
    pub points: usize,
}

/// Everything a frame is scored with.
pub struct Judge<'a> {
    pub rig: &'a SimRig,
    pub scene: &'a Scene,
    pub sheets: &'a [Sheet],
    pub shot: Shot,
    pub clean: &'a [Clean; 2],
    /// The model the code under test was given.
    pub model: &'a MetroModel,
}

/// The line that lit the pixels round a raw position: the brightest within 1 px.
fn line_at(clean: &Clean, raw: (f32, f32)) -> u8 {
    let (x, y) = (raw.0.round() as i64, raw.1.round() as i64);
    let mut best = (0f32, 0u8);
    for (dy, dx) in (-1..=1).flat_map(|a| (-1..=1).map(move |b| (a, b))) {
        let (x, y) = (x + dx, y + dy);
        if (0..WIDTH as i64).contains(&x) && (0..HEIGHT as i64).contains(&y) {
            let i = y as usize * WIDTH + x as usize;
            if clean.line[i] != 0 && clean.grey[i] > best.0 {
                best = (clean.grey[i], clean.line[i]);
            }
        }
    }
    best.1
}

/// Values by whole rectified row.
struct Rows<T>(Vec<Vec<T>>);

impl<T: Copy> Rows<T> {
    fn new(items: impl Iterator<Item = (f64, T)>) -> Self {
        let mut rows = Vec::new();
        rows.resize_with(HEIGHT + 200, Vec::new);
        for (v, t) in items {
            if let Some(r) = rows.get_mut((v.round() + 100.0).max(0.0) as usize) {
                r.push(t);
            }
        }
        Rows(rows)
    }

    /// Items of the row of `v` and its neighbours.
    fn near(&self, v: f64) -> impl Iterator<Item = T> + '_ {
        let r = (v.round() + 100.0).max(1.0) as usize;
        self.0.get(r - 1..(r + 2).min(self.0.len())).into_iter().flatten().flatten().copied()
    }
}

impl Judge<'_> {
    /// Error of a point along the left ray, mm. Where the ray passes a depth step within half a
    /// pixel, the surface on either side counts.
    pub fn error(&self, u: f64, v: f64, z: f64) -> f64 {
        let depth = |u: f64| self.scene.hit(self.rig.centre(0), self.rig.ray(0, u, v));
        let middle = depth(u);
        let miss = |d: Option<f64>| d.map_or(f64::INFINITY, |d| (z - d).abs());
        let mut e = miss(middle);
        for side in [depth(u - 0.5), depth(u + 0.5)] {
            let step = match (middle, side) {
                (Some(a), Some(b)) => (a - b).abs() > 1.0,
                (None, Some(_)) => true,
                _ => false,
            };
            if step {
                e = e.min(miss(side));
            }
        }
        e
    }

    /// `traced`: the left chain samples of the real code ([`crate::trace::Trace::samples`]);
    /// `centres`: the raw line centres the code finds in the left and right image.
    pub fn score(&self, lit: Vec<Lit>, traced: &[Sample], centres: &[Vec<LinePoint>; 2]) -> Score {
        let samples = Rows::new(traced.iter().enumerate().map(|(i, s)| (s.v as f64, i)));
        let rectified = [0, 1].map(|side| {
            Rows::new(centres[side].iter().map(|c| {
                let (u, v) = self.rig.rectify(side, c.u as f64, c.v as f64);
                (v, (u, v))
            }))
        });
        let has_centre = |l: &Lit, side: usize| rectified[side].near(l.v).any(|(u, v)| (v - l.v).abs() <= 0.75 && (u - l.u[side]).abs() <= 1.5);

        // Ghosts: points away from every lit point.
        let all = Rows::new(lit.iter().filter(|l| l.open[0]).map(|l| (l.v, l.u[0])));
        let points: Vec<_> = traced.iter().filter(|s| s.fate == Fate::Point).collect();
        let ghosts = points.iter().filter(|s| !all.near(s.v as f64).any(|u| (u - s.u as f64).abs() <= 2.0)).count();

        let counted: Vec<Lit> = lit.into_iter().filter(Lit::counts).collect();
        // Rows of an unbroken stretch where the code misses a centre in one of the images.
        let bare: Vec<bool> = counted.iter().map(|l| !has_centre(l, 0) || !has_centre(l, 1)).collect();
        let miss: Vec<f64> = counted
            .iter()
            .map(|l| match self.shot {
                Shot::Cross(section) => model_miss(self.model, self.rig, section, l.line, &self.sheets[l.line], l.point).abs(),
                Shot::Single => 0.0,
            })
            .collect();
        let mut refused = vec![false; counted.len()];
        let mut broken = vec![false; counted.len()];
        let mut start = 0;
        for i in 1..=counted.len() {
            // Samples of one stretch follow each other and share its length.
            if i == counted.len() || counted[i].line != counted[start].line || counted[i].stretch != counted[start].stretch {
                let any = bare[start..i].iter().any(|b| *b);
                broken[start..i].fill(any);
                let off = miss[start..i].iter().filter(|m| !(**m <= 1.5)).count();
                refused[start..i].fill(5 * off >= i - start);
                start = i;
            }
        }

        let scored = counted
            .into_iter()
            .enumerate()
            .map(|(i, l)| {
                let matched = samples
                    .near(l.v)
                    .filter(|&k| {
                        let s = &traced[k];
                        let close = (s.v as f64 - l.v).abs() <= 0.75 && (s.u as f64 - l.u[0]).abs() <= 2.0;
                        close && (line_at(&self.clean[0], s.raw) & !REFLECTED == l.line as u8 + 1 || line_at(&self.clean[0], s.raw) == 0)
                    })
                    .min_by(|&a, &b| {
                        let d = |k: usize| {
                            let s = &traced[k];
                            // A sample that became a point wins over one that did not.
                            (s.fate != Fate::Point, (s.u as f64 - l.u[0]).abs())
                        };
                        d(a).partial_cmp(&d(b)).unwrap()
                    });
                let outcome = match matched.map(|k| &traced[k]) {
                    Some(s) if s.fate == Fate::Point => {
                        let right = line_at(&self.clean[1], s.raw_right.expect("a point has a partner"));
                        if right != 0 && right != l.line as u8 + 1 {
                            Outcome::WrongPair
                        } else {
                            Outcome::Point(self.error(s.u as f64, s.v as f64, s.point.expect("a point").z as f64))
                        }
                    }
                    Some(s) => Outcome::Lost(Stage::Chain(s.fate)),
                    None if has_centre(&l, 0) => Outcome::Lost(Stage::ShortChain),
                    None => Outcome::Lost(Stage::NoCentre),
                };
                let model_edge = !(miss[i] <= 1.2) || (refused[i] && outcome == Outcome::Lost(Stage::Chain(Fate::NoPartner)));
                // A chain-level loss blames the missing centres of its stretch.
                let chain_lost = matches!(outcome, Outcome::Lost(s) if !matches!(s, Stage::Chain(Fate::Dropped)));
                let cause = match outcome {
                    Outcome::WrongPair => Cause::WrongPair,
                    _ if model_edge => Cause::ModelEdge,
                    _ if l.touches => Cause::LinesTouch,
                    _ if l.edge || l.to_end <= 1.5 => Cause::Edge,
                    _ if l.stretch < 5.0 => Cause::ShortStrip,
                    _ if l.tilt > 65.0 => Cause::Steep,
                    _ if bare[i] || (chain_lost && broken[i]) => Cause::MissingCentre,
                    Outcome::Lost(Stage::Chain(Fate::TwoPartnersSameLine)) => Cause::TwoPartnersSameLine,
                    _ if l.peak.iter().any(|&p| p >= 234.0) => Cause::Saturated,
                    _ if l.peak.iter().any(|&p| p < 60.0) => Cause::Faint,
                    _ => Cause::Plain,
                };
                (l, Scored { outcome, cause, model_edge, sample: matched })
            })
            .collect();
        Score { samples: scored, ghosts, points: points.len() }
    }
}
