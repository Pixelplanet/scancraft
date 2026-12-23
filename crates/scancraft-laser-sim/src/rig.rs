//! The camera pair the simulator draws for, and a nominal one for tests without the recording.

use crate::sheets::{Lights, Sheet};
use glam::DVec3;
use scancraft_core::{RawCamera, StereoRectification, StereoRig};
use scancraft_driver_revopoint::calibration::BlueCalibration;
use scancraft_driver_revopoint::{DeviceCalibration, StereoCalibration};
use scancraft_laser::metro::{self, MetroModel, MetroSegment};
use std::sync::Arc;

pub const WIDTH: usize = 1280;
pub const HEIGHT: usize = 1024;
/// The rectification is stored on every second raw pixel and interpolated; the lens is smooth
/// enough that this errs by less than 0.001 px.
const STEP: usize = 2;

/// Camera pair in the rectified left optical frame: x right, y down, z forward, mm; the left
/// camera at the origin, the right one at (baseline, 0, 0).
pub struct SimRig {
    pub calibration: Arc<DeviceCalibration>,
    pub rig: Arc<StereoRig>,
    pub f: f64,
    /// Principal columns of the rectified left and right image.
    pub cx: [f64; 2],
    pub cy: f64,
    pub baseline: f64,
    /// Rectified position of raw pixel (`STEP` i, `STEP` j), left and right.
    maps: [Vec<(f32, f32)>; 2],
}

const MAP_W: usize = WIDTH / STEP + 3;
const MAP_H: usize = HEIGHT / STEP + 3;

impl SimRig {
    /// The rig of a device calibration's blue (laser) set.
    pub fn new(calibration: Arc<DeviceCalibration>) -> Self {
        use rayon::prelude::*;
        let rig = calibration.blue_rig().expect("a blue calibration");
        let r = rig.rectification.clone().expect("raw camera models");
        let map = |cam: &RawCamera| -> Vec<(f32, f32)> {
            (0..MAP_W * MAP_H)
                .into_par_iter()
                .map(|i| {
                    // One node of margin before the first pixel.
                    let (x, y) = ((i % MAP_W) as f64 - 1.0, (i / MAP_W) as f64 - 1.0);
                    let (u, v) = cam.rectify(x * STEP as f64, y * STEP as f64);
                    (u as f32, v as f32)
                })
                .collect()
        };
        Self {
            f: rig.intrinsics.fx as f64,
            cx: [rig.intrinsics.cx as f64, r.right_cx],
            cy: rig.intrinsics.cy as f64,
            baseline: rig.baseline_mm as f64,
            maps: [map(&r.left), map(&r.right)],
            calibration,
            rig,
        }
    }

    pub fn camera(&self, side: usize) -> &RawCamera {
        let r = self.rig.rectification.as_ref().expect("raw camera models");
        if side == 0 {
            &r.left
        } else {
            &r.right
        }
    }

    /// Optical centre of a camera.
    pub fn centre(&self, side: usize) -> DVec3 {
        DVec3::new(if side == 0 { 0.0 } else { self.baseline }, 0.0, 0.0)
    }

    /// Rectified position of a raw position (interpolated map).
    pub fn rectify(&self, side: usize, u: f64, v: f64) -> (f64, f64) {
        let (x, y) = (u / STEP as f64 + 1.0, v / STEP as f64 + 1.0);
        let (i, j) = ((x.floor() as usize).min(MAP_W - 2), (y.floor() as usize).min(MAP_H - 2));
        let (a, b) = (x - i as f64, y - j as f64);
        let m = &self.maps[side];
        let at = |i: usize, j: usize| m[j * MAP_W + i];
        let (p, q, r, s) = (at(i, j), at(i + 1, j), at(i, j + 1), at(i + 1, j + 1));
        let mix = |p: f32, q: f32, r: f32, s: f32| (p as f64 * (1.0 - a) + q as f64 * a) * (1.0 - b) + (r as f64 * (1.0 - a) + s as f64 * a) * b;
        (mix(p.0, q.0, r.0, s.0), mix(p.1, q.1, r.1, s.1))
    }

    /// Viewing direction (z = 1) of a rectified position.
    pub fn ray(&self, side: usize, u: f64, v: f64) -> DVec3 {
        DVec3::new((u - self.cx[side]) / self.f, (v - self.cy) / self.f, 1.0)
    }

    /// Rectified position of a point.
    pub fn project(&self, side: usize, p: DVec3) -> (f64, f64) {
        let q = p - self.centre(side);
        (self.f * q.x / q.z + self.cx[side], self.f * q.y / q.z + self.cy)
    }

    /// Raw position of a point.
    pub fn project_raw(&self, side: usize, p: DVec3) -> (f64, f64) {
        let (u, v) = self.project(side, p);
        self.camera(side).unrectify(u, v)
    }

    /// Right column that sees, at the same row, the point at depth `z` on the left ray `u`.
    pub fn right_column(&self, u: f64, z: f64) -> f64 {
        u - self.f * self.baseline / z - (self.cx[0] - self.cx[1])
    }

    /// Depth from a left and a right column.
    pub fn depth(&self, u_left: f64, u_right: f64) -> f64 {
        self.f * self.baseline / (u_left - u_right - (self.cx[0] - self.cx[1]))
    }
}

/// A device calibration like the POP 4's. Rectified focal length, principal points and baseline are
/// those of `docs/protocol/laser.md`; the raw cameras' centres and lens numbers are the rounded
/// ones of the calibration published with the recording `usb-pop4-v1` (not in that document);
/// the yaw is rounded to 10 degrees.
pub fn nominal_calibration() -> Arc<DeviceCalibration> {
    let (f, cy, cx, baseline) = (1482.67, 485.67, [340.44, 950.01], 118.63);
    let camera = |cx_raw: f64, cy_raw: f64, cx: f64, yaw_deg: f64, k: [f64; 5]| {
        let (s, c) = yaw_deg.to_radians().sin_cos();
        // K_rect x rotation about y.
        RawCamera { fx: 1484.0, fy: 1483.5, cx: cx_raw, cy: cy_raw, distortion: k, raw_to_rectified: [f * c - cx * s, 0.0, f * s + cx * c, -cy * s, f, cy * c, -s, 0.0, c] }
    };
    let stereo = StereoCalibration {
        width: WIDTH as u32,
        height: HEIGHT as u32,
        p_left: [f, 0.0, cx[0], 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
        p_right: [f, 0.0, cx[1], -f * baseline, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
        raw: None,
    };
    let rectification = StereoRectification {
        left: camera(649.7, 478.2, cx[0], 10.0, [0.071, -0.21, 0.0006, -0.0002, 0.22]),
        right: camera(641.5, 492.9, cx[1], -10.0, [0.079, -0.25, 0.0006, 0.0002, 0.32]),
        right_cx: cx[1],
    };
    let blue = BlueCalibration { stereo: stereo.clone(), rectification, metro_extra: Vec::new() };
    Arc::new(DeviceCalibration::new(stereo).with_blue(blue))
}

/// Light sheets like the POP 4's: 15 lines per direction, about 0.033 rad apart, slightly curved,
/// and one near-vertical single line.
pub fn nominal_lights() -> Lights {
    let line = |k: usize, sign: f64| {
        let c = 0.033 * (k as f64 - 7.0);
        [c, sign * (0.72 + 0.1 * c), sign * 0.06 + 0.1 * c, 0.05 * sign]
    };
    let section = |apex: DVec3, sign: f64| -> Vec<Sheet> { (0..metro::LINES_PER_DIRECTION).map(|k| Sheet::Cone { apex, c: line(k, sign) }).collect() };
    Lights {
        cross: [section(DVec3::new(50.0, 2.2, 1.5), -1.0), section(DVec3::new(54.0, 5.0, 1.0), 1.0)],
        single: Sheet::Quadric { apex: DVec3::new(59.3, 0.0, 0.0), q: [-2.8e-6, -2.5e-7, 1.95e-7, 0.0211, -9.3e-5, 59.3] },
    }
}

/// Bytes of a `metroExtra.bin` with no meaning but a valid layout; the serial field is blank.
fn blank_model() -> MetroModel {
    let mut b = vec![0u8; 18];
    b.extend_from_slice(b"20260101000000");
    b.extend_from_slice(&0x000a_0309u32.to_le_bytes());
    for section in 0..2u8 {
        if section > 0 {
            b.extend_from_slice(&[0x0a, 0x00]);
        }
        b.extend_from_slice(&[0x80, 0x52, 0x01, 0x0f, 0x58, section, 0x02, 0x04]);
        for _ in 0..metro::LINES_PER_DIRECTION {
            for _ in 0..2 {
                for seg in 0..metro::SEGMENTS {
                    let v0 = seg as f64 * metro::SEGMENT_ROWS;
                    for x in [v0, v0 + metro::SEGMENT_ROWS, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0] {
                        b.extend_from_slice(&x.to_le_bytes());
                    }
                }
            }
            b.extend_from_slice(&[0u8; 64]);
        }
    }
    b.extend_from_slice(&[0x0a, 0x00, 0x40, 0x01, 0x02, 0x01, 0x14, 0x02, 0x02, 0x04]);
    b.extend_from_slice(&[0u8; 320]);
    MetroModel::parse(&b).expect("a valid layout")
}

/// How far the nominal model is off the sheets, px. The recorded one misses the sheets fitted to
/// it by 0.05 to 0.5 px (median per line), more at the ends of the depth range.
fn model_error(line: usize, v: f64, z: f64) -> f64 {
    0.35 * (v / 150.0 + 1.7 * line as f64).sin() + 0.15 * (z - 280.0) / 100.0
}

/// The factory model a calibration of `lights` would store: per line and row band the quadratic
/// `u_left = f(u_right, v)` fitted to points of the sheet, off by [`model_error`]: the code under
/// test must not be given the truth.
pub fn model_of(rig: &SimRig, lights: &Lights) -> MetroModel {
    let mut model = blank_model();
    for (section, sheets) in model.sections.iter_mut().zip(&lights.cross) {
        for (line, (block, sheet)) in section.blocks.iter_mut().zip(sheets).enumerate() {
            for (s, seg) in block.left_from_right.iter_mut().enumerate() {
                let v0 = s as f64 * metro::SEGMENT_ROWS;
                let mut rows = Vec::new();
                for i in 0..=8 {
                    let v = v0 + metro::SEGMENT_ROWS * i as f64 / 8.0;
                    for j in 0..=10 {
                        let z = 180.0 + 20.0 * j as f64;
                        let p = sheet.at((v - rig.cy) / rig.f, z);
                        let ((ul, _), (ur, _)) = (rig.project(0, p), rig.project(1, p));
                        rows.push((ur, v, ul + model_error(line, v, z)));
                    }
                }
                *seg = MetroSegment { v0, v1: v0 + metro::SEGMENT_ROWS, c: fit_band(&rows) };
            }
            block.right_from_left = block.left_from_right;
        }
    }
    if let (Some(single), Sheet::Quadric { q, .. }) = (model.single.as_mut(), &lights.single) {
        single.left = *q;
        single.left_initial = *q;
    }
    model
}

/// Least squares `y = c0 x^2 + c1 x v + c2 v^2 + c3 x + c4 v + c5` over (x, v, y).
fn fit_band(rows: &[(f64, f64, f64)]) -> [f64; 6] {
    // Scaled about the middle for a well-conditioned solve, then expanded.
    let n = rows.len() as f64;
    let (mx, mv) = (rows.iter().map(|r| r.0).sum::<f64>() / n, rows.iter().map(|r| r.1).sum::<f64>() / n);
    let s = 100.0;
    let basis = |x: f64, v: f64| {
        let (x, v) = ((x - mx) / s, (v - mv) / s);
        [x * x, x * v, v * v, x, v, 1.0]
    };
    let d = crate::sheets::least_squares(rows.iter().map(|r| (basis(r.0, r.1).to_vec(), r.2)), 6);
    let s2 = s * s;
    [
        d[0] / s2,
        d[1] / s2,
        d[2] / s2,
        d[3] / s - 2.0 * d[0] * mx / s2 - d[1] * mv / s2,
        d[4] / s - 2.0 * d[2] * mv / s2 - d[1] * mx / s2,
        d[5] - d[3] * mx / s - d[4] * mv / s + d[0] * mx * mx / s2 + d[1] * mx * mv / s2 + d[2] * mv * mv / s2,
    ]
}
