//! The light sheets of the projector: the truth the images are drawn from.
//!
//! The factory model the code pairs lines with is a fit per image band; the sheets here are
//! smooth surfaces fitted to it once ([`Lights::fit`]), then moved to where the recorded light
//! lies ([`CROSS_SHIFT`], [`SINGLE_OFFSET`]). The code under test never sees them.

use crate::rig::SimRig;
use glam::DVec3;
use scancraft_laser::metro::{MetroModel, LINES_PER_DIRECTION};

/// One light sheet in the rectified left optical frame, mm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Sheet {
    /// Light from one point: `(X - Ax) / (Z - Az) = c0 + c1 t + c2 t^2 + c3 t^3` with
    /// `t = (Y - Ay) / (Z - Az)`.
    Cone { apex: DVec3, c: [f64; 4] },
    /// `X = q0 Y^2 + q1 Y Z + q2 Z^2 + q3 Y + q4 Z + q5`, the form of the factory record of the
    /// single line; `apex` is where the light comes from.
    Quadric { apex: DVec3, q: [f64; 6] },
}

impl Sheet {
    pub fn apex(&self) -> DVec3 {
        match self {
            Sheet::Cone { apex, .. } | Sheet::Quadric { apex, .. } => *apex,
        }
    }

    /// The sheet moved by `d` mm, light source included.
    pub fn moved(&self, d: DVec3) -> Sheet {
        match self {
            Sheet::Cone { apex, c } => Sheet::Cone { apex: *apex + d, c: *c },
            Sheet::Quadric { apex, q } => {
                let mut m = *q;
                // X(Y, Z) = d.x + X0(Y - d.y, Z - d.z), written out.
                m[3] -= 2.0 * q[0] * d.y + q[1] * d.z;
                m[4] -= 2.0 * q[2] * d.z + q[1] * d.y;
                m[5] += d.x + q[0] * d.y * d.y + q[1] * d.y * d.z + q[2] * d.z * d.z - q[3] * d.y - q[4] * d.z;
                Sheet::Quadric { apex: *apex + d, q: m }
            }
        }
    }

    /// Distance from the sheet, signed, mm (first order, exact on the sheet).
    pub fn distance(&self, p: DVec3) -> f64 {
        match self {
            Sheet::Cone { apex, c } => {
                let d = p - *apex;
                let t = d.y / d.z;
                let v = c[0] + t * (c[1] + t * (c[2] + t * c[3]));
                let dv = c[1] + t * (2.0 * c[2] + t * 3.0 * c[3]);
                (d.x - d.z * v) / (1.0 + dv * dv + (v - t * dv).powi(2)).sqrt()
            }
            Sheet::Quadric { q, .. } => {
                let gy = 2.0 * q[0] * p.y + q[1] * p.z + q[3];
                let gz = q[1] * p.y + 2.0 * q[2] * p.z + q[4];
                (p.x - quadric(q, p.y, p.z)) / (1.0 + gy * gy + gz * gz).sqrt()
            }
        }
    }

    /// The point of the sheet at depth `z` seen by the cameras under `y / z = row`.
    pub fn at(&self, row: f64, z: f64) -> DVec3 {
        let y = row * z;
        let x = match self {
            Sheet::Cone { apex, c } => {
                let (dz, t) = (z - apex.z, (y - apex.y) / (z - apex.z));
                apex.x + dz * (c[0] + t * (c[1] + t * (c[2] + t * c[3])))
            }
            Sheet::Quadric { q, .. } => quadric(q, y, z),
        };
        DVec3::new(x, y, z)
    }

    /// The light ray `t` of the sheet: its point at depth `z`.
    pub fn along(&self, t: f64, z: f64) -> DVec3 {
        let a = self.apex();
        let y = a.y + t * (z - a.z);
        self.at(y / z, z)
    }
}

fn quadric(q: &[f64; 6], y: f64, z: f64) -> f64 {
    q[0] * y * y + q[1] * y * z + q[2] * z * z + q[3] * y + q[4] * z + q[5]
}

/// All sheets of the projector.
#[derive(Debug, Clone, PartialEq)]
pub struct Lights {
    /// Cross Lines: section 0 (negative image slope) and section 1.
    pub cross: [Vec<Sheet>; 2],
    pub single: Sheet,
}

/// How far the fitted sheets are from the model, px of right column at the same left position.
#[derive(Debug, Clone)]
pub struct FitQuality {
    /// Per section and line: median and largest.
    pub lines: Vec<(usize, usize, f64, f64)>,
}

/// Measured on the single-line recording: the points lie on the factory record's surface moved
/// by `a + b Y + c Z` mm (`examples/fit_lights.rs`: 23 313 points, 0.006 mm RMS).
pub const SINGLE_OFFSET: [f64; 3] = [-0.0251, 0.000463, -0.000408];

/// Measured on the Cross Lines recording: the recorded light of a section lies where the sheets
/// fitted to the factory model lie after this move, mm (`examples/fit_lights.rs`, [`section_shift`]).
/// Fitted to the points off the judged paper; on the paper it brings the median miss from 0.34 to
/// 0.08 px (section 0) and from 0.78 to 0.09 px (section 1). Not caught: lines 2 to 5 of section 0,
/// where single stretches stay up to 1.7 px off. Nearly all points are 190 to 250 mm away; further
/// off the move is an assumption.
pub const CROSS_SHIFT: [DVec3; 2] = [DVec3::new(0.083, -0.122, 0.025), DVec3::new(0.010, -0.023, 0.295)];

impl Lights {
    /// The lights with each cross section moved.
    pub fn moved(mut self, by: [DVec3; 2]) -> Lights {
        for (sheets, d) in self.cross.iter_mut().zip(by) {
            sheets.iter_mut().for_each(|s| *s = s.moved(d));
        }
        self
    }

    /// Sheets through the points of a factory model between 180 and 380 mm.
    pub fn fit(model: &MetroModel, rig: &SimRig) -> (Lights, FitQuality) {
        let starts = [DVec3::new(50.0, 2.2, 1.5), DVec3::new(54.0, 5.0, 1.0)];
        let mut quality = FitQuality { lines: Vec::new() };
        let cross = [0usize, 1].map(|section| {
            let points: Vec<Vec<DVec3>> = (0..LINES_PER_DIRECTION).map(|l| model_points(model, rig, section, l, 380.0)).collect();
            let apex = best_apex(&points, starts[section]);
            let sheets: Vec<Sheet> = points.iter().map(|p| Sheet::Cone { apex, c: cone(p, apex).0 }).collect();
            for (l, s) in sheets.iter().enumerate() {
                let mut miss: Vec<f64> = model_points(model, rig, section, l, 320.0).iter().map(|p| model_miss(model, rig, section, l, s, *p).abs()).collect();
                quality.lines.push((section, l, crate::measure::percentile(&mut miss, 0.5), crate::measure::percentile(&mut miss, 1.0)));
            }
            sheets
        });
        let mut q = model.single.as_ref().expect("a single-line record").left;
        q[5] += SINGLE_OFFSET[0];
        q[3] += SINGLE_OFFSET[1];
        q[4] += SINGLE_OFFSET[2];
        let apex = DVec3::new(quadric(&q, 0.0, 0.0), 0.0, 0.0);
        (Lights { cross, single: Sheet::Quadric { apex, q } }, quality)
    }

    /// The sheets that shine in one frame.
    pub fn of(&self, shot: Shot) -> &[Sheet] {
        match shot {
            Shot::Cross(s) => &self.cross[s],
            Shot::Single => std::slice::from_ref(&self.single),
        }
    }
}

/// Which light a frame shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Shot {
    Cross(usize),
    Single,
}

/// Right column (model minus sheet) at the left position of a point near the sheet, px.
pub fn model_miss(model: &MetroModel, rig: &SimRig, section: usize, line: usize, sheet: &Sheet, p: DVec3) -> f64 {
    let (u, v) = rig.project(0, p);
    let Some(predicted) = model.line(section, line).and_then(|b| b.right_from_left_refined(u, v)) else { return f64::NAN };
    predicted - sheet_column(rig, sheet, p)
}

/// Right column where the sheet would be seen at the left position of a point near it.
pub fn sheet_column(rig: &SimRig, sheet: &Sheet, p: DVec3) -> f64 {
    let (u, v) = rig.project(0, p);
    let ray = rig.ray(0, u, v);
    // The depth where the left ray meets the sheet, by secant steps.
    let (mut a, mut b) = (p.z, p.z + 0.5);
    let (mut fa, mut fb) = (sheet.distance(ray * a), sheet.distance(ray * b));
    for _ in 0..20 {
        if (fb - fa).abs() < 1e-13 {
            break;
        }
        let c = b - fb * (b - a) / (fb - fa);
        (a, fa, b) = (b, fb, c);
        fb = sheet.distance(ray * b);
    }
    rig.right_column(u, b)
}

/// Points of a model line seen by both cameras, `180 <= z <= z_max`.
fn model_points(model: &MetroModel, rig: &SimRig, section: usize, line: usize, z_max: f64) -> Vec<DVec3> {
    let block = model.line(section, line).expect("15 lines per section");
    let mut out = Vec::new();
    for i in 0..64 {
        let v = 8.0 + 16.0 * i as f64;
        for j in 0..160 {
            let ul = -300.0 + 10.0 * j as f64;
            let Some(ur) = block.right_from_left_refined(ul, v) else { continue };
            let z = rig.depth(ul, ur);
            if !(180.0..=z_max).contains(&z) {
                continue;
            }
            let p = rig.ray(0, ul, v) * z;
            let inside = |side: usize| {
                let (u, v) = rig.project_raw(side, p);
                (0.0..1279.0).contains(&u) && (0.0..1023.0).contains(&v)
            };
            if inside(0) && inside(1) {
                out.push(p);
            }
        }
    }
    out
}

/// The cubic of a cone with a given apex, and the squared error of the fit (angle units).
fn cone(points: &[DVec3], apex: DVec3) -> ([f64; 4], f64) {
    let row = |p: &DVec3| {
        let d = *p - apex;
        let t = d.y / d.z;
        ([1.0, t, t * t, t * t * t], d.x / d.z)
    };
    let c = least_squares(points.iter().map(|p| (row(p).0.to_vec(), row(p).1)), 4);
    let e = points.iter().map(|p| {
        let (r, y) = row(p);
        (y - r.iter().zip(&c).map(|(a, b)| a * b).sum::<f64>()).powi(2)
    });
    let e = e.sum();
    ([c[0], c[1], c[2], c[3]], e)
}

/// The common apex of a section's cones, by a shrinking coordinate search.
fn best_apex(lines: &[Vec<DVec3>], start: DVec3) -> DVec3 {
    let cost = |a: DVec3| lines.iter().map(|p| cone(p, a).1).sum::<f64>();
    let (mut best, mut at, mut step) = (cost(start), start, 2.0);
    while step > 0.01 {
        let mut moved = false;
        for d in [DVec3::X, DVec3::Y, DVec3::Z] {
            for s in [step, -step] {
                let c = cost(at + d * s);
                if c < best {
                    (best, at, moved) = (c, at + d * s, true);
                }
            }
        }
        if !moved {
            step *= 0.5;
        }
    }
    at
}

/// `a + b Y + c Z`: how far recorded single-line points lie from the factory record's surface.
/// The farthest tenth is left out (reflections).
pub fn single_offset(model: &MetroModel, points: &[DVec3]) -> ([f64; 3], f64) {
    let q = model.single.as_ref().expect("a single-line record").left;
    let mut pts: Vec<(DVec3, f64)> = points.iter().map(|p| (*p, p.x - quadric(&q, p.y, p.z))).collect();
    let mut c = vec![0.0; 3];
    let mut rms = 0.0;
    for _ in 0..3 {
        c = least_squares(pts.iter().map(|(p, d)| (vec![1.0, p.y / 100.0, p.z / 100.0], *d)), 3);
        let miss = |p: &DVec3, d: f64| (d - c[0] - c[1] * p.y / 100.0 - c[2] * p.z / 100.0).abs();
        pts.sort_by(|a, b| miss(&a.0, a.1).total_cmp(&miss(&b.0, b.1)));
        pts.truncate(pts.len() * 9 / 10);
        rms = (pts.iter().map(|(p, d)| miss(p, *d).powi(2)).sum::<f64>() / pts.len() as f64).sqrt();
    }
    ([c[0], c[1] / 100.0, c[2] / 100.0], rms)
}

/// The smallest move that brings a section's sheets onto recorded points (line, position), mm.
/// Points far off (reflections, wrong partners) count little: weights `1 / (1 + (miss / 0.01 mm)^2)`.
/// Moving a sheet within itself cannot be seen, and all sheets of a section run nearly the same
/// way, so the points leave one direction almost open: there a small penalty (a move of 1 mm costs
/// as much as a miss of 0.01 mm at every point) keeps the move near 0. Without it section 0 would
/// move by 2 mm and take the lines nobody recorded far away.
pub fn section_shift(sheets: &[Sheet], points: &[(usize, DVec3)]) -> DVec3 {
    let mut shift = DVec3::ZERO;
    for _ in 0..30 {
        // Moving the sheet by `d` is moving the point by `-d`.
        let miss = |l: usize, p: DVec3| sheets[l].distance(p - shift);
        let rows = points.iter().map(|&(l, p)| {
            let d = miss(l, p);
            let w = 1.0 / (1.0 + (d / 0.01).powi(2)).sqrt();
            let g = [DVec3::X, DVec3::Y, DVec3::Z].map(|a| (miss(l, p + a * 0.05) - miss(l, p - a * 0.05)) / 0.1);
            (g.iter().map(|g| g * w).collect::<Vec<_>>(), d * w)
        });
        let hold = 0.01 * (points.len() as f64).sqrt();
        let small = [DVec3::X, DVec3::Y, DVec3::Z].map(|a| ((a * hold).to_array().to_vec(), -hold * shift.dot(a)));
        let step = least_squares(rows.chain(small), 3);
        shift += DVec3::from_slice(&step);
    }
    shift
}

/// Linear least squares by the normal equations (Gaussian elimination with pivoting).
pub fn least_squares(rows: impl Iterator<Item = (Vec<f64>, f64)>, n: usize) -> Vec<f64> {
    let mut m = vec![vec![0.0; n + 1]; n];
    for (r, y) in rows {
        for i in 0..n {
            for j in 0..n {
                m[i][j] += r[i] * r[j];
            }
            m[i][n] += r[i] * y;
        }
    }
    for i in 0..n {
        let p = (i..n).max_by(|&a, &b| m[a][i].abs().total_cmp(&m[b][i].abs())).unwrap();
        m.swap(i, p);
        for k in i + 1..n {
            let f = m[k][i] / m[i][i];
            for j in i..=n {
                m[k][j] -= f * m[i][j];
            }
        }
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        x[i] = (m[i][n] - (i + 1..n).map(|j| m[i][j] * x[j]).sum::<f64>()) / m[i][i];
    }
    x
}
