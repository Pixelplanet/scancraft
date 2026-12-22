//! Numbers that describe laser lines on a flat patch (R1 to R8 of the README), measured the same
//! way on a recording and on simulated pairs.
//!
//! Lines are measured in windows of 31 rows along a chain. A window belongs to one brightness
//! class by its median peak. Distances are raw image pixels unless a name says otherwise.

use crate::plain;
use crate::trace::{trace, Fate, Trace};
use glam::{DVec2, DVec3};
use scancraft_core::{SensorFrame, StereoRig};
use scancraft_laser::chains::{self, Chain};
use scancraft_laser::steger::{self, LinePoint};
use scancraft_laser::stereo::Rectified;
use scancraft_laser::LaserLineDepth;

pub const WINDOW_ROWS: usize = 31;
const WINDOW_MIN: usize = 24;
/// Upper bounds of the peak classes, grey over black (the last one: raw 250 and more).
pub const CLASS_NAMES: [&str; 4] = ["24-60", "60-120", "120-234", "saturated"];

/// Class of a raw peak value.
pub fn class_of(raw_peak: f64) -> Option<usize> {
    let g = raw_peak - plain::BLACK;
    match g {
        _ if g >= 234.0 => Some(3),
        _ if g >= 120.0 => Some(2),
        _ if g >= 60.0 => Some(1),
        _ if g >= 24.0 => Some(0),
        _ => None,
    }
}

/// A plane `normal . p = offset` in the rectified left optical frame, mm.
#[derive(Debug, Clone, Copy)]
pub struct Plane {
    pub normal: DVec3,
    pub offset: f64,
}

impl Plane {
    pub fn distance(&self, p: DVec3) -> f64 {
        self.normal.dot(p) - self.offset
    }

    /// Least squares over the points.
    pub fn fit(points: &[DVec3]) -> Option<Plane> {
        let p: Vec<glam::Vec3> = points.iter().map(|p| p.as_vec3()).collect();
        let (n, d, _, _) = scancraft_laser::planes::fit_plane(&p)?;
        Some(Plane { normal: n.as_dvec3(), offset: d as f64 })
    }

    fn hit(&self, origin: DVec3, dir: DVec3) -> Option<DVec3> {
        let t = (self.offset - self.normal.dot(origin)) / self.normal.dot(dir);
        (t.is_finite() && t > 0.0).then(|| origin + dir * t)
    }
}

/// A flat part of the scene: its outline in the raw left image and its plane.
#[derive(Debug, Clone)]
pub struct Patch {
    pub name: String,
    pub outline: Vec<DVec2>,
    pub plane: Option<Plane>,
}

impl Patch {
    pub fn new(name: &str, outline: &[(f64, f64)]) -> Self {
        Self { name: name.into(), outline: outline.iter().map(|&(x, y)| DVec2::new(x, y)).collect(), plane: None }
    }

    /// The whole image (not a flat patch: for totals only).
    pub fn everything() -> Self {
        Self { name: "whole image".into(), outline: Vec::new(), plane: None }
    }

    pub fn contains_left(&self, u: f64, v: f64) -> bool {
        if self.outline.is_empty() {
            return true;
        }
        let mut inside = false;
        let n = self.outline.len();
        for i in 0..n {
            let (a, b) = (self.outline[i], self.outline[(i + 1) % n]);
            if (a.y > v) != (b.y > v) && u < a.x + (b.x - a.x) * (v - a.y) / (b.y - a.y) {
                inside = !inside;
            }
        }
        inside
    }

    /// Whether a raw right pixel sees the patch (through its plane).
    pub fn contains_right(&self, u: f64, v: f64, rig: &StereoRig) -> bool {
        if self.outline.is_empty() {
            return true;
        }
        let (Some(plane), Some(r)) = (&self.plane, &rig.rectification) else { return false };
        let g = Rectified::from_rig(rig);
        let (ru, rv) = r.right.rectify(u, v);
        let dir = DVec3::new((ru - r.right_cx) / g.f as f64, (rv - g.cy as f64) / g.f as f64, 1.0);
        let Some(p) = plane.hit(DVec3::new(g.baseline_mm as f64, 0.0, 0.0), dir) else { return false };
        let (lu, lv) = (g.f as f64 * p.x / p.z + g.cx_left as f64, g.f as f64 * p.y / p.z + g.cy as f64);
        let (u, v) = r.left.unrectify(lu, lv);
        self.contains_left(u, v)
    }
}

/// One frame with everything the measurements read.
pub struct View {
    pub left: Vec<u8>,
    pub right: Vec<u8>,
    pub width: usize,
    pub height: usize,
    pub rig: std::sync::Arc<StereoRig>,
    pub trace: Trace,
    /// Centres of the code under test, left and right.
    pub code: [Vec<LinePoint>; 2],
    /// Chains of the plain detector, left and right.
    pub plain: [Vec<Chain>; 2],
}

impl View {
    pub fn new(depth: &mut LaserLineDepth, frame: &SensorFrame) -> Option<View> {
        let trace = trace(depth, frame)?;
        let ir = frame.ir.as_ref()?;
        let rig = ir.rig.clone()?;
        let r = rig.rectification.as_ref()?;
        let right = ir.right.as_ref()?;
        let (width, height) = (ir.left.width as usize, ir.left.height as usize);
        let find = |data: &[u8], cam| {
            let p = plain::centres(data, width, height);
            chains::link(&p, width, height, Some(cam), depth.params.link_px, depth.params.min_chain)
        };
        let code = |data: &[u8]| steger::extract(data, width, height, &depth.params.steger, 0);
        let (l, rt) = rayon::join(|| (find(&ir.left.data, &r.left), code(&ir.left.data)), || (find(&right.data, &r.right), code(&right.data)));
        Some(View { left: ir.left.data.clone(), right: right.data.clone(), width, height, rig: rig.clone(), trace, code: [l.1, rt.1], plain: [l.0, rt.0] })
    }

    fn image(&self, side: usize) -> &[u8] {
        if side == 0 {
            &self.left
        } else {
            &self.right
        }
    }

    fn inside(&self, patch: &Patch, side: usize, u: f64, v: f64) -> bool {
        if side == 0 {
            patch.contains_left(u, v)
        } else {
            patch.contains_right(u, v, &self.rig)
        }
    }

    /// Brightest raw value within 2 px along the row.
    pub fn peak(&self, side: usize, u: f32, v: f32) -> f64 {
        let (x, y) = (u.round() as isize, (v.round().max(0.0) as usize).min(self.height - 1));
        let row = &self.image(side)[y * self.width..(y + 1) * self.width];
        (x - 2..=x + 2).filter(|&x| x >= 0 && (x as usize) < self.width).map(|x| row[x as usize]).max().unwrap_or(0) as f64
    }

    fn sample(&self, side: usize, u: f64, v: f64) -> Option<f64> {
        let (x, y) = (u.floor(), v.floor());
        if x < 0.0 || y < 0.0 || x as usize + 1 >= self.width || y as usize + 1 >= self.height {
            return None;
        }
        let (fx, fy, i) = (u - x, v - y, y as usize * self.width + x as usize);
        let im = self.image(side);
        let at = |k: usize| im[k] as f64;
        Some((at(i) * (1.0 - fx) + at(i + 1) * fx) * (1.0 - fy) + (at(i + self.width) * (1.0 - fx) + at(i + self.width + 1) * fx) * fy)
    }
}

/// Quadratic `y(x)` by least squares, `x` relative to `x0`; the residual RMS counts 3 parameters.
pub struct Quadratic {
    x0: f64,
    c: [f64; 3],
    pub rms: f64,
}

impl Quadratic {
    pub fn fit(x: &[f64], y: &[f64]) -> Option<Self> {
        if x.len() < 6 {
            return None;
        }
        let x0 = x.iter().sum::<f64>() / x.len() as f64;
        let mut m = glam::DMat3::ZERO;
        let mut b = DVec3::ZERO;
        for (&x, &y) in x.iter().zip(y) {
            let t = (x - x0) / 10.0;
            let r = DVec3::new(1.0, t, t * t);
            m += glam::DMat3::from_cols(r * r.x, r * r.y, r * r.z);
            b += r * y;
        }
        if m.determinant().abs() < 1e-9 {
            return None;
        }
        let c = m.inverse() * b;
        let mut q = Quadratic { x0, c: c.to_array(), rms: 0.0 };
        let ss: f64 = x.iter().zip(y).map(|(&x, &y)| (y - q.at(x)).powi(2)).sum();
        q.rms = (ss / (x.len() - 3) as f64).sqrt();
        Some(q)
    }

    pub fn at(&self, x: f64) -> f64 {
        let t = (x - self.x0) / 10.0;
        self.c[0] + self.c[1] * t + self.c[2] * t * t
    }

    fn slope(&self, x: f64) -> f64 {
        let t = (x - self.x0) / 10.0;
        (self.c[1] + 2.0 * self.c[2] * t) / 10.0
    }
}

pub fn percentile(v: &mut [f64], p: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * p).round() as usize]
}

/// Steps of the straightened line: 0.5 px across, `ACROSS` steps to each side; rows along.
const ACROSS: usize = 12;
const LAGS: usize = 16;

/// Running sums for one brightness class.
#[derive(Default, Clone)]
pub struct Class {
    /// R1: full widths at half maximum, px, left and right.
    widths: [Vec<f64>; 2],
    pub peaks: Vec<f64>,
    /// R3: window RMS of the code's centres, left and right.
    centre_rms: [Vec<f64>; 2],
    pub centre_samples: [usize; 2],
    /// R4: sums of residual products along (per row lag) and across (per 0.5 px step).
    along: [f64; LAGS],
    along_n: [f64; LAGS],
    across: [f64; ACROSS + 1],
    across_v: [f64; ACROSS + 1],
    row_step: Vec<f64>,
    contrast2: Vec<f64>,
    /// R5: window RMS of depth, mm.
    depth_rms: Vec<f64>,
    pub depth_samples: usize,
    /// R6: |shift| between repeats, px.
    repeats: [Vec<f64>; 2],
    /// R7: left samples, of them points.
    pub left_samples: usize,
    pub points: usize,
    /// R8: rows of the plain detector, of them found by the code; left and right.
    pub rows: [usize; 2],
    pub found: [usize; 2],
    /// Residuals of the accepted pairs against the model, px.
    residuals: Vec<f64>,
}

/// The numbers of one class.
#[derive(Debug, Clone, Copy)]
pub struct Summary {
    /// Samples behind the numbers (the plain detector's rows, both images).
    pub samples: usize,
    pub peak: f64,
    pub r1_width: f64,
    /// The same for the left and the right image.
    pub r1_sides: [f64; 2],
    pub r3_centre: [f64; 2],
    pub r4_contrast: f64,
    pub r4_along: f64,
    pub r4_across: f64,
    pub r5_depth: f64,
    pub r6_repeat: [f64; 2],
    pub r7_points: f64,
    pub r8_yield: [f64; 2],
    pub residual: [f64; 3],
}

/// Where a falling correlation passes one half (`step` units apart).
fn half_length(c: &[f64], step: f64) -> f64 {
    for i in 1..c.len() {
        if c[i] < 0.5 {
            return step * (i as f64 - 1.0 + (c[i - 1] - 0.5) / (c[i - 1] - c[i]));
        }
    }
    f64::NAN
}

impl Class {
    pub fn summary(&self) -> Summary {
        let med = |v: &[f64]| percentile(&mut v.to_vec(), 0.5);
        let share = |a: usize, b: usize| if b == 0 { f64::NAN } else { a as f64 / b as f64 };
        let along: Vec<f64> = (0..LAGS).map(|k| (self.along[k] / self.along_n[k]) / (self.along[0] / self.along_n[0])).collect();
        let across: Vec<f64> = (0..=ACROSS).map(|k| self.across[k] / (self.across_v[0] * self.across_v[k]).sqrt()).collect();
        // A repeat differs by two independent errors; 68 % of the differences lie within one sigma.
        let repeat = |v: &[f64]| percentile(&mut v.to_vec(), 0.683) / std::f64::consts::SQRT_2;
        let mut r = self.residuals.clone();
        Summary {
            samples: self.rows[0] + self.rows[1],
            peak: med(&self.peaks) - plain::BLACK,
            r1_width: med(&self.widths.concat()),
            r1_sides: [med(&self.widths[0]), med(&self.widths[1])],
            r3_centre: [med(&self.centre_rms[0]), med(&self.centre_rms[1])],
            r4_contrast: med(&self.contrast2).sqrt(),
            r4_along: half_length(&along, med(&self.row_step)),
            r4_across: half_length(&across, 0.5),
            r5_depth: med(&self.depth_rms),
            r6_repeat: [repeat(&self.repeats[0]), repeat(&self.repeats[1])],
            r7_points: share(self.points, self.left_samples),
            r8_yield: [share(self.found[0], self.rows[0]), share(self.found[1], self.rows[1])],
            residual: [percentile(&mut r, 0.1), percentile(&mut r, 0.5), percentile(&mut r, 0.9)],
        }
    }
}

/// Everything measured on a set of patches.
#[derive(Default, Clone)]
pub struct Measure {
    pub class: [Class; 4],
}

impl Class {
    fn merge(&mut self, o: &Class) {
        self.peaks.extend(&o.peaks);
        self.row_step.extend(&o.row_step);
        self.contrast2.extend(&o.contrast2);
        self.depth_rms.extend(&o.depth_rms);
        self.residuals.extend(&o.residuals);
        for s in 0..2 {
            self.widths[s].extend(&o.widths[s]);
            self.centre_rms[s].extend(&o.centre_rms[s]);
            self.repeats[s].extend(&o.repeats[s]);
            self.centre_samples[s] += o.centre_samples[s];
            self.rows[s] += o.rows[s];
            self.found[s] += o.found[s];
        }
        for k in 0..LAGS {
            self.along[k] += o.along[k];
            self.along_n[k] += o.along_n[k];
        }
        for k in 0..=ACROSS {
            self.across[k] += o.across[k];
            self.across_v[k] += o.across_v[k];
        }
        self.depth_samples += o.depth_samples;
        self.left_samples += o.left_samples;
        self.points += o.points;
    }
}

/// Runs of samples of one chain inside the patch, cut into windows of [`WINDOW_ROWS`] rows.
fn windows(rows: &[(f64, usize)]) -> Vec<Vec<usize>> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < rows.len() {
        let end = rows[i].0 + WINDOW_ROWS as f64;
        let w: Vec<usize> = rows[i..].iter().take_while(|r| r.0 < end).map(|r| r.1).collect();
        if w.len() >= WINDOW_MIN {
            out.push(w);
        }
        // The next window starts 8 rows further on: patches are only 40 to 100 rows high.
        let next = rows[i].0 + 8.0;
        i += rows[i..].iter().take_while(|r| r.0 < next).count();
    }
    out
}

/// Median raw peak of the 15 rows around each sample of a chain.
fn smooth_peaks(view: &View, side: usize, c: &Chain) -> Vec<f64> {
    let p: Vec<f64> = c.raw.iter().map(|&(u, v)| view.peak(side, u, v)).collect();
    (0..p.len()).map(|i| percentile(&mut p[i.saturating_sub(7)..(i + 8).min(p.len())].to_vec(), 0.5)).collect()
}

impl Measure {
    pub fn merge(&mut self, o: &Measure) {
        for (a, b) in self.class.iter_mut().zip(&o.class) {
            a.merge(b);
        }
    }

    /// All classes together.
    pub fn total(&self) -> Class {
        let mut t = Class::default();
        self.class.iter().for_each(|c| t.merge(c));
        t
    }

    /// Adds one frame; `before` is the previous frame with the same lines.
    pub fn add(&mut self, view: &View, before: Option<&View>, patch: &Patch) {
        for side in 0..2 {
            self.add_plain(view, patch, side);
            self.add_code(view, before, patch, side);
        }
        self.add_points(view, patch);
    }

    fn add_plain(&mut self, view: &View, patch: &Patch, side: usize) {
        let mut rows: std::collections::HashMap<i32, Vec<(f32, f32)>> = std::collections::HashMap::new();
        for p in &view.code[side] {
            rows.entry(p.v.round() as i32).or_default().push((p.u, p.v));
        }
        for c in &view.plain[side] {
            let peaks = smooth_peaks(view, side, c);
            let mut inside: Vec<(f64, usize)> = Vec::new();
            for (i, &(u, v)) in c.raw.iter().enumerate() {
                if !view.inside(patch, side, u as f64, v as f64) {
                    continue;
                }
                inside.push((v as f64, i));
                let Some(k) = class_of(peaks[i]) else { continue };
                self.class[k].rows[side] += 1;
                self.class[k].peaks.push(peaks[i]);
                let r = v.round() as i32;
                let near = |r: i32| rows.get(&r).is_some_and(|l| l.iter().any(|q| (q.1 - v).abs() <= 0.5 && (q.0 - u).abs() <= 1.0));
                self.class[k].found[side] += usize::from(near(r) || near(r - 1) || near(r + 1));
            }
            inside.sort_by(|a, b| a.0.total_cmp(&b.0));
            for w in windows(&inside) {
                let mut p: Vec<f64> = w.iter().map(|&i| peaks[i]).collect();
                let Some(k) = class_of(percentile(&mut p, 0.5)) else { continue };
                let v: Vec<f64> = w.iter().map(|&i| c.raw[i].1 as f64).collect();
                let u: Vec<f64> = w.iter().map(|&i| c.raw[i].0 as f64).collect();
                if let Some(q) = Quadratic::fit(&v, &u) {
                    self.class[k].add_strip(view, side, &q, v[0].ceil() as i32, v[v.len() - 1].floor() as i32);
                }
            }
        }
    }

    fn add_code(&mut self, view: &View, before: Option<&View>, patch: &Patch, side: usize) {
        let chains = |v: &View| -> Vec<Chain> { if side == 0 { v.trace.lines.left.clone() } else { v.trace.lines.right.clone() } };
        let old = before.map(chains);
        for c in &chains(view) {
            let peaks = smooth_peaks(view, side, c);
            let mut inside: Vec<(f64, usize)> = Vec::new();
            for (i, &(u, v)) in c.raw.iter().enumerate() {
                if !view.inside(patch, side, u as f64, v as f64) {
                    continue;
                }
                inside.push((v as f64, i));
                let Some(k) = class_of(peaks[i]) else { continue };
                self.class[k].centre_samples[side] += 1;
                for o in old.iter().flatten() {
                    // The raw rows of a chain rise with its rectified rows.
                    let j = o.raw.partition_point(|p| p.1 < v);
                    if j == 0 || j >= o.raw.len() {
                        continue;
                    }
                    let (a, b) = (o.raw[j - 1], o.raw[j]);
                    if b.1 - a.1 > 2.0 || b.1 <= a.1 {
                        continue;
                    }
                    let d = (a.0 + (b.0 - a.0) * (v - a.1) / (b.1 - a.1) - u) as f64;
                    if d.abs() < 1.0 {
                        self.class[k].repeats[side].push(d.abs());
                        break;
                    }
                }
            }
            inside.sort_by(|a, b| a.0.total_cmp(&b.0));
            for w in windows(&inside) {
                let mut p: Vec<f64> = w.iter().map(|&i| peaks[i]).collect();
                let Some(k) = class_of(percentile(&mut p, 0.5)) else { continue };
                let v: Vec<f64> = w.iter().map(|&i| c.raw[i].1 as f64).collect();
                let u: Vec<f64> = w.iter().map(|&i| c.raw[i].0 as f64).collect();
                if let Some(q) = Quadratic::fit(&v, &u) {
                    self.class[k].centre_rms[side].push(q.rms);
                }
            }
        }
    }

    fn add_points(&mut self, view: &View, patch: &Patch) {
        let peaks: Vec<Vec<f64>> = view.trace.lines.left.iter().map(|c| smooth_peaks(view, 0, c)).collect();
        let mut runs: std::collections::BTreeMap<usize, Vec<(f64, usize)>> = std::collections::BTreeMap::new();
        for (i, s) in view.trace.samples.iter().enumerate() {
            if !patch.contains_left(s.raw.0 as f64, s.raw.1 as f64) {
                continue;
            }
            let Some(k) = class_of(peaks[s.chain][s.index]) else { continue };
            let c = &mut self.class[k];
            c.left_samples += 1;
            c.residuals.extend(s.residual.map(|r| r as f64));
            if s.fate == Fate::Point {
                c.points += 1;
                c.depth_samples += 1;
                runs.entry(s.chain).or_default().push((s.v as f64, i));
            }
        }
        for run in runs.values() {
            for w in windows(run) {
                let of = |i: usize| &view.trace.samples[i];
                let mut p: Vec<f64> = w.iter().map(|&i| peaks[of(i).chain][of(i).index]).collect();
                let Some(k) = class_of(percentile(&mut p, 0.5)) else { continue };
                let v: Vec<f64> = w.iter().map(|&i| of(i).v as f64).collect();
                let z: Vec<f64> = w.iter().map(|&i| of(i).point.unwrap().z as f64).collect();
                if let Some(q) = Quadratic::fit(&v, &z) {
                    self.class[k].depth_rms.push(q.rms);
                }
            }
        }
    }
}

impl Class {
    /// Width and brightness variation of a straightened window of rows `v0..=v1`.
    fn add_strip(&mut self, view: &View, side: usize, q: &Quadratic, v0: i32, v1: i32) {
        let n = 2 * ACROSS + 1;
        let mut strip: Vec<Vec<f64>> = Vec::new();
        let mut rows = Vec::new();
        for v in v0..=v1 {
            let v = v as f64;
            let (u, s) = (q.at(v), q.slope(v));
            let len = (1.0 + s * s).sqrt();
            let line: Option<Vec<f64>> = (0..n)
                .map(|i| {
                    let d = (i as f64 - ACROSS as f64) * 0.5;
                    view.sample(side, u + d / len, v - d * s / len)
                })
                .collect();
            let Some(mut line) = line else { return };
            let ground = 0.25 * (line[0] + line[1] + line[n - 2] + line[n - 1]);
            line.iter_mut().for_each(|x| *x -= ground);
            self.widths[side].extend(width(&line));
            strip.push(line);
            rows.push(v);
            self.row_step.push(len);
        }
        // Residuals after a quadratic along the line, for every distance across.
        let mut res: Vec<Vec<f64>> = Vec::new();
        let mut mean = 0.0;
        for i in 0..n {
            let y: Vec<f64> = strip.iter().map(|l| l[i]).collect();
            let Some(t) = Quadratic::fit(&rows, &y) else { return };
            if i == ACROSS {
                mean = y.iter().sum::<f64>() / y.len() as f64;
            }
            res.push(rows.iter().zip(&y).map(|(&x, &y)| y - t.at(x)).collect());
        }
        if mean < 5.0 {
            return;
        }
        let mid = &res[ACROSS];
        let var = mid.iter().map(|r| r * r).sum::<f64>() / (mid.len() - 3) as f64;
        self.contrast2.push(var / (mean * mean));
        for k in 0..LAGS.min(mid.len()) {
            for i in 0..mid.len() - k {
                self.along[k] += mid[i] * mid[i + k] / (mean * mean);
                self.along_n[k] += 1.0;
            }
        }
        for k in 0..=ACROSS {
            for side in [ACROSS - k, ACROSS + k] {
                self.across[k] += mid.iter().zip(&res[side]).map(|(a, b)| a * b).sum::<f64>() / (mean * mean);
                self.across_v[k] += res[side].iter().map(|b| b * b).sum::<f64>() / (mean * mean);
            }
        }
    }
}

/// Full width at half maximum of a profile sampled every 0.5 px, ground removed.
fn width(line: &[f64]) -> Option<f64> {
    let (peak, top) = (ACROSS - 3..=ACROSS + 3).map(|i| (i, line[i])).max_by(|a, b| a.1.total_cmp(&b.1))?;
    if top < 10.0 {
        return None;
    }
    let half = 0.5 * top;
    let cross = |dir: isize| -> Option<f64> {
        let mut i = peak as isize;
        loop {
            let j = i + dir;
            if j < 0 || j as usize >= line.len() {
                return None;
            }
            let (a, b) = (line[i as usize], line[j as usize]);
            if b < half {
                return Some((i - peak as isize).abs() as f64 + (a - half) / (a - b));
            }
            i = j;
        }
    };
    Some(0.5 * (cross(-1)? + cross(1)?))
}

/// R2: noise against grey level, from pixel pairs of two frames with the same still content.
#[derive(Default, Clone)]
pub struct Noise {
    /// Per 10 grey levels: pairs, sum of the mean, sum of the squared difference / 2.
    bins: [(usize, f64, f64); 26],
}

impl Noise {
    pub fn merge(&mut self, o: &Noise) {
        for (a, b) in self.bins.iter_mut().zip(&o.bins) {
            a.0 += b.0;
            a.1 += b.1;
            a.2 += b.2;
        }
    }

    pub fn add(&mut self, a: &View, b: &View, patch: &Patch) {
        let range = |f: fn(&DVec2) -> f64, end: usize| {
            let lo = patch.outline.iter().map(f).fold(f64::INFINITY, f64::min).max(0.0) as usize;
            let hi = patch.outline.iter().map(f).fold(0.0, f64::max).ceil() as usize + 1;
            lo..hi.min(end)
        };
        for y in range(|p| p.y, a.height) {
            for x in range(|p| p.x, a.width) {
                if !patch.contains_left(x as f64, y as f64) {
                    continue;
                }
                let i = y * a.width + x;
                let (p, q) = (a.left[i] as f64, b.left[i] as f64);
                let m = 0.5 * (p + q);
                let e = &mut self.bins[(m / 10.0) as usize];
                e.0 += 1;
                e.1 += m;
                e.2 += 0.5 * (p - q).powi(2);
            }
        }
    }

    /// Mean grey over black of the fullest bin: the paper between the lines.
    pub fn background(&self) -> f64 {
        self.bins.iter().max_by_key(|b| b.0).map_or(f64::NAN, |b| b.1 / b.0 as f64 - plain::BLACK)
    }

    /// (mean grey, standard deviation, pairs) per filled bin.
    pub fn curve(&self) -> Vec<(f64, f64, usize)> {
        self.bins.iter().filter(|b| b.0 >= 200).map(|b| (b.1 / b.0 as f64, (b.2 / b.0 as f64).sqrt(), b.0)).collect()
    }

    /// Variance = `a + b * (grey - black)` over the bins below clipping.
    pub fn fit(&self) -> (f64, f64) {
        let (mut n, mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for (g, s, _) in self.curve().into_iter().filter(|c| c.0 < 225.0) {
            let (x, y) = (g - plain::BLACK, s * s);
            // Every bin counts by its relative accuracy.
            let w = 1.0 / (y * y).max(1e-6);
            n += w;
            sx += w * x;
            sy += w * y;
            sxx += w * x * x;
            sxy += w * x * y;
        }
        let b = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        ((sy - b * sx) / n, b)
    }
}
