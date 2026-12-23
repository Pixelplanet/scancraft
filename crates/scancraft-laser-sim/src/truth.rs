//! Where the light really falls: every light ray of every sheet is followed from the projector to
//! the shape, and the points are looked at from both cameras.
//!
//! This does not use the drawn images' rays (those start at the cameras), so the line centres
//! found in the images check both.

use crate::render::Clean;
use crate::rig::{SimRig, HEIGHT, WIDTH};
use crate::scene::Scene;
use crate::sheets::Sheet;
use glam::DVec3;
use rayon::prelude::*;

/// One lit point: a light line crossing a rectified image row.
#[derive(Debug, Clone)]
pub struct Lit {
    pub line: usize,
    /// Rectified row (a whole number to about 0.01).
    pub v: f64,
    /// Rectified left and right column.
    pub u: [f64; 2],
    /// Raw left and right position.
    pub raw: [(f64, f64); 2],
    pub point: DVec3,
    /// Whether the left and the right camera see it, inside the part of the image where the detector
    /// can work.
    pub seen: [bool; 2],
    /// The same without that condition: nothing stands in the way, wherever in the image it lies.
    pub open: [bool; 2],
    /// Expected peak in both images, grey over black (before clipping).
    pub peak: [f64; 2],
    /// Largest angle between the surface normal and the way to a camera or the projector, degrees.
    pub tilt: f64,
    /// An edge or step of the shape lies within 1.5 mm.
    pub edge: bool,
    /// Length of the stretch both cameras see without a break, mm, and the way to its nearer end.
    pub stretch: f64,
    pub to_end: f64,
    /// Another line's light lies within 5 px in one of the images.
    pub touches: bool,
}

impl Lit {
    /// A truth sample: both cameras see it at 24 grey or more, 160 to 440 mm away.
    pub fn counts(&self) -> bool {
        self.seen == [true, true] && self.peak.iter().all(|&p| p >= 24.0) && (160.0..=440.0).contains(&self.point.z) && (0.0..=1023.0).contains(&self.v)
    }
}

/// Raw positions whose neighbourhood the detector can read.
fn on_image(raw: (f64, f64)) -> bool {
    raw.0 >= 7.0 && raw.1 >= 7.0 && raw.0 <= WIDTH as f64 - 8.0 && raw.1 <= HEIGHT as f64 - 8.0
}

struct Node {
    t: f64,
    p: DVec3,
    v: f64,
}

/// All lit points of one frame. `clean`: the drawn images before speckle and noise, for the
/// expected brightness.
pub fn lit_points(rig: &SimRig, scene: &Scene, sheets: &[Sheet], clean: Option<&[Clean; 2]>) -> Vec<Lit> {
    let mut lines: Vec<Vec<Lit>> = sheets.par_iter().enumerate().map(|(line, sheet)| line_points(rig, scene, line, sheet, clean)).collect();
    // Lines close to each other in an image. Points above it are in no row.
    let row = |v: f64| (v >= -0.5).then(|| v.round() as usize);
    for side in 0..2 {
        let mut rows: Vec<Vec<(f64, usize)>> = vec![Vec::new(); HEIGHT];
        for l in lines.iter().flatten().filter(|l| l.seen[side]) {
            if let Some(r) = row(l.v).and_then(|v| rows.get_mut(v)) {
                r.push((l.u[side], l.line));
            }
        }
        for l in lines.iter_mut().flatten() {
            if let Some(r) = row(l.v).and_then(|v| rows.get(v)) {
                l.touches |= r.iter().any(|(u, line)| *line != l.line && (u - l.u[side]).abs() < 5.0);
            }
        }
    }
    lines.into_iter().flatten().collect()
}

fn line_points(rig: &SimRig, scene: &Scene, line: usize, sheet: &Sheet, clean: Option<&[Clean; 2]>) -> Vec<Lit> {
    // A quarter of a row between light rays.
    const STEP: f64 = 0.25 / 1480.0;
    let ray = |t: f64| {
        // Straight to a few micrometres also for the single line's slightly bent sheet.
        let (a, b) = (sheet.along(t, 200.0), sheet.along(t, 320.0));
        let dir = (b - a) / 120.0;
        (a - dir * 200.0, dir)
    };
    let hit = |t: f64| -> Option<Node> {
        let (o, d) = ray(t);
        let z = scene.hit(o, d)?;
        let p = o + d * z;
        Some(Node { t, p, v: rig.project(0, p).1 })
    };
    let nodes: Vec<Option<Node>> = (0..5600).into_par_iter().with_min_len(64).map(|i| hit(-0.47 + STEP * i as f64)).collect();
    // Unbroken pieces of the lit curve; `along` is the length so far.
    let mut out: Vec<Lit> = Vec::new();
    let mut run: Vec<(Lit, f64)> = Vec::new();
    let (mut before, mut along): (Option<&Node>, f64) = (None, 0.0);
    let mut close = |run: &mut Vec<(Lit, f64)>| {
        if let (Some(a), Some(b)) = (run.first().map(|r| r.1), run.last().map(|r| r.1)) {
            for (mut l, s) in run.drain(..) {
                l.stretch = b - a;
                l.to_end = (s - a).min(b - s);
                out.push(l);
            }
        }
    };
    for node in &nodes {
        let Some(n) = node else {
            close(&mut run);
            before = None;
            continue;
        };
        if let Some(b) = before {
            let step = (n.p - b.p).length();
            let normal = scene.normal(n.p);
            let (o, d) = ray(n.t);
            let cos = normal.dot((o - n.p).normalize()).abs().max(0.05);
            let _ = d;
            if step > 5.0 * STEP * n.p.z / cos + 0.02 {
                close(&mut run);
            } else {
                along += step;
                let (lo, hi) = (b.v.min(n.v), b.v.max(n.v));
                let mut row = lo.ceil();
                while row < hi && hi - lo > 1e-9 {
                    let t = b.t + (n.t - b.t) * (row - b.v) / (n.v - b.v);
                    if let Some(m) = hit(t).filter(|m| (m.v - row).abs() < 0.1) {
                        let l = look(rig, scene, line, sheet, clean, &m);
                        if l.seen == [true, true] {
                            run.push((l, along));
                        } else {
                            close(&mut run);
                            run.push((l, along));
                            close(&mut run);
                        }
                    }
                    row += 1.0;
                }
            }
        }
        before = Some(n);
    }
    close(&mut run);
    out
}

fn look(rig: &SimRig, scene: &Scene, line: usize, sheet: &Sheet, clean: Option<&[Clean; 2]>, m: &Node) -> Lit {
    let p = m.p;
    let normal = scene.normal(p);
    let eyes = [rig.centre(0), rig.centre(1), sheet.apex()];
    let tilt = eyes.iter().map(|e| normal.dot((*e - p).normalize()).clamp(-1.0, 1.0).acos().to_degrees()).fold(0.0, f64::max);
    let raw = [rig.project_raw(0, p), rig.project_raw(1, p)];
    let open = [0, 1].map(|s| scene.sees(p, normal, eyes[s]));
    let seen = [0, 1].map(|s| on_image(raw[s]) && open[s]);
    let peak = [0, 1].map(|s| clean.map_or(255.0, |c| if on_image(raw[s]) { brightest(&c[s].grey, raw[s]) } else { 0.0 }));
    let (a, b) = normal.any_orthonormal_pair();
    // The surface 1.5 mm further on is where a plane would have it, or there is an edge.
    let edge = (0..8).any(|k| {
        let (s, c) = (std::f64::consts::PI * k as f64 / 4.0).sin_cos();
        scene.distance(p + (a * c + b * s) * 1.5).abs() > 0.15
    });
    Lit { line, v: m.v, u: [rig.project(0, p).0, rig.project(1, p).0], raw, point: p, seen, open, peak, tilt, edge, stretch: 0.0, to_end: 0.0, touches: false }
}

fn brightest(grey: &[f32], at: (f64, f64)) -> f64 {
    let (x, y) = (at.0.round() as usize, at.1.round() as usize);
    let mut best = 0f32;
    for y in y - 1..=y + 1 {
        for x in x - 1..=x + 1 {
            best = best.max(grey[y * WIDTH + x]);
        }
    }
    best as f64
}
