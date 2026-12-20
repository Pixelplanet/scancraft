//! The frame pool's laser-line preparer pairs a Cross Lines frame by the factory model on its own
//! thread (`PreparedGeometry::Paired`) and the depth source takes that as the frame's geometry:
//! the cloud is the one `process` makes, frame after frame. Synthetic lines and a synthetic
//! `metroExtra.bin` (as `scancraft-laser/tests/metro_paired.rs`).
//!
//! `cargo test -p scancraft-pipeline --test laser_metro_prepared`

use scancraft_core::frame::*;
use scancraft_core::{PinholeIntrinsics, RawCamera, StereoRectification, StereoRig};
use scancraft_laser::metro::{self, MetroModel};
use scancraft_laser::{LaserLineDepth, PairingMode, Pattern};
use scancraft_pipeline::{DepthSource, LaserLines, PreparedGeometry};
use std::sync::Arc;

const W: usize = 1280;
const H: usize = 1024;
const F: f64 = 1480.0;
const CX_LEFT: f64 = 340.0;
const CX_RIGHT: f64 = 950.0;
const CY: f64 = 485.0;
const BASELINE: f64 = 118.6;

fn raw_camera(cx: f64) -> RawCamera {
    RawCamera {
        fx: F,
        fy: F,
        cx,
        cy: CY,
        distortion: [0.0; 5],
        raw_to_rectified: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
    }
}

fn rig() -> Arc<StereoRig> {
    Arc::new(StereoRig {
        width: W as u32,
        height: H as u32,
        intrinsics: PinholeIntrinsics { fx: F as f32, fy: F as f32, cx: CX_LEFT as f32, cy: CY as f32 },
        baseline_mm: BASELINE as f32,
        disparity_offset_px: 0.0,
        calibration_set: "blue".into(),
        rectification: Some(StereoRectification { left: raw_camera(CX_LEFT), right: raw_camera(CX_RIGHT), right_cx: CX_RIGHT }),
    })
}

/// `n_z / n_x` of the synthetic fan's light planes, as in `metro_pairing.rs`.
const NY: f64 = -0.5;

fn b_line(line: usize) -> f64 {
    0.14 - 0.008 * line as f64
}

/// `c5` of the right-column map `u_r = -u_l + v + c5` of the plane `n = (1, NY, b)`.
fn c_line(line: usize) -> f64 {
    let b = b_line(line);
    CX_LEFT + CX_RIGHT + 2.0 * NY * CY - 2.0 * F * b
}

/// Bytes of a synthetic `metroExtra.bin` with the cross-line fan of `metro_pairing.rs` and,
/// optionally, a single-line record whose fitted left plane is `left`.
fn model_bytes(single_left: Option<[f64; 6]>) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(b"000000000B0S00E1B\0");
    out.extend_from_slice(b"20260619142306");
    out.extend_from_slice(&0x000a0309u32.to_le_bytes());
    let coeffs = |b: f64| [0.0, 0.0, 0.0, -1.0, -2.0 * NY, c_line(0) - 2.0 * F * (b - b_line(0))];
    for direction in 0..2usize {
        if direction > 0 {
            out.extend_from_slice(&[0x0a, 0x00]);
        }
        out.extend_from_slice(&[0x80, 0x52, 0x01, 0x0f, 0x58, direction as u8, 0x02, 0x04]);
        for line in 0..metro::LINES_PER_DIRECTION {
            let c = coeffs(b_line(line));
            for _group in 0..2 {
                for seg in 0..metro::SEGMENTS {
                    let v0 = seg as f64 * metro::SEGMENT_ROWS;
                    let v1 = v0 + metro::SEGMENT_ROWS;
                    out.extend_from_slice(&v0.to_le_bytes());
                    out.extend_from_slice(&v1.to_le_bytes());
                    for x in c {
                        out.extend_from_slice(&x.to_le_bytes());
                    }
                }
            }
            for i in 0..4 {
                out.extend_from_slice(&(i as f64).to_le_bytes());
                out.extend_from_slice(&(i as f64 * 2.0).to_le_bytes());
            }
        }
    }
    if let Some(left) = single_left {
        out.extend_from_slice(&[0x0a, 0x00]);
        out.extend_from_slice(&[0x40, 0x01, 0x02, 0x01, 0x14, 0x02, 0x02, 0x04]);
        let mut vals = [0.0f64; 40];
        vals[6..12].copy_from_slice(&left); // fitted left plane
        vals[26..32].copy_from_slice(&left); // fitted right plane (not used here)
        for v in vals {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    out
}

/// Draw a 2 px wide line through (`u`, `v`) on both images: `left_col`/`right_col`.
fn draw(image: &mut [u8], u: f64, v: usize) {
    let col = u.round() as i64;
    for du in 0..2 {
        let c = col + du;
        if (0..W as i64).contains(&c) {
            image[v * W + c as usize] = 255;
        }
    }
}

/// A rectified IR pair of a 1280x1024 stream: 15 cross lines (family +1, each at 300 mm) or one
/// vertical single line on the plane `X = 59.25 mm`.
fn frame(i: u64, rig: &Arc<StereoRig>, cross: bool) -> SensorFrame {
    let mut left = vec![0u8; W * H];
    let mut right = vec![0u8; W * H];
    if cross {
        // One line of the fan. (Fifteen are drawn in `metro_pairing.rs` at the pairing level; here
        // one is enough, and several make some wrong partners fit another line, which the pairing
        // drops as ambiguous, as it should.)
        let c = c_line(0);
        for v in 300..700usize {
            // disparity 585 px -> 300 mm; u_r = -u_l + v + c for this fan.
            let u_l = (v as f64 + c - 25.0) / 2.0;
            let u_r = -u_l + v as f64 + c;
            draw(&mut left, u_l, v);
            draw(&mut right, u_r, v);
        }
    } else {
        // The same line as cross line 0, which the model's single-line record below describes:
        // X = 0.5*Y - 0.14*Z + 59.3 mm (a plane through the projector between the cameras).
        let c = c_line(0);
        for v in 300..700usize {
            let u_l = (v as f64 + c - 25.0) / 2.0;
            let u_r = -u_l + v as f64 + c;
            draw(&mut left, u_l, v);
            draw(&mut right, u_r, v);
        }
    }
    let img = |data: Vec<u8>| RgbImage { width: W as u32, height: H as u32, channels: 1, data };
    let mut f = SensorFrame::new(i, i * 33);
    f.ir = Some(IrImages { left: img(left), right: Some(img(right)), rectified: true, rig: Some(rig.clone()) });
    f
}

fn model(single_left: Option<[f64; 6]>) -> MetroModel {
    MetroModel::parse(&model_bytes(single_left)).expect("the synthetic model parses")
}



fn lines() -> LaserLines {
    let mut depth = LaserLineDepth::without_cache(Pattern::Cross);
    depth.params.pairing = PairingMode::Metro;
    depth.set_metro(model(None));
    LaserLines(depth)
}

#[test]
fn a_model_paired_frame_from_the_pool_is_the_geometry_the_depth_source_makes() {
    let rig = rig();
    let mut alone = lines();
    let mut pooled = lines();
    let preparer = pooled.preparer(false).expect("the laser lines have a preparer");
    for i in 1..=3u64 {
        let f = frame(i, &rig, true);
        let want = alone.process(&f).expect("geometry");
        let prepared = preparer.prepare(&f).expect("lines were found");
        assert!(matches!(prepared, PreparedGeometry::Paired(_)), "frame {i}: paired on the worker thread");
        let got = pooled.process_prepared(&f, prepared).expect("geometry");
        assert!(want.cloud.len() > 200, "frame {i}: {} points", want.cloud.len());
        assert_eq!(got.cloud.len(), want.cloud.len(), "frame {i}");
        for (k, (g, w)) in got.cloud.points.iter().zip(&want.cloud.points).enumerate() {
            assert_eq!((g.position, g.normal), (w.position, w.normal), "frame {i}, point {k}");
        }
    }
}

#[test]
fn without_the_model_or_off_its_resolution_the_preparer_leaves_the_pairing_to_the_sequential_stage() {
    let rig = rig();
    // Pairing by planes (the default before the model): lines only.
    let mut planes = LaserLineDepth::without_cache(Pattern::Cross);
    planes.params.pairing = PairingMode::Planes;
    planes.set_metro(model(None));
    let preparer = LaserLines(planes).preparer(false).unwrap();
    assert!(matches!(preparer.prepare(&frame(1, &rig, true)), Some(PreparedGeometry::Lines(_))));
    // Model pairing, but a frame that is not in the model's 1280x1024 frame.
    let preparer = lines().preparer(false).unwrap();
    let mut small = frame(1, &rig, true);
    let ir = small.ir.as_mut().unwrap();
    ir.left = RgbImage { width: 640, height: 512, channels: 1, data: vec![0; 640 * 512] };
    ir.right = Some(RgbImage { width: 640, height: 512, channels: 1, data: vec![0; 640 * 512] });
    assert!(preparer.prepare(&small).is_none_or(|p| matches!(p, PreparedGeometry::Lines(_))), "no model pairing off the model's resolution");
}
