//! Pairing a frame's lines by the factory model on a frame-pool thread (`MetroPairer`) gives the
//! frame the depth source would have made itself: the same points, normals and statistics, and the
//! same state afterwards. Synthetic lines only, as in `metro_no_calibration.rs`.
//!
//! `cargo test -p scancraft-laser --test metro_paired`

use scancraft_core::frame::*;
use scancraft_core::{PinholeIntrinsics, RawCamera, StereoRectification, StereoRig};
use scancraft_laser::metro::{self, MetroModel};
use scancraft_laser::{extract_lines, LaserLineDepth, PairingMode, Pattern};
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


/// A frame like `frame`, with the lines shifted: several lines of the fan (and the same line at
/// other columns) make the pairing choose, drop and keep.
fn busy_frame(i: u64, rig: &Arc<StereoRig>) -> SensorFrame {
    let mut f = frame(i, rig, true);
    let ir = f.ir.as_mut().unwrap();
    // A second, unrelated left line that no model line explains (dropped as unmatched), a few
    // dropouts in the paired line, and a speckle.
    for v in 100..300usize {
        draw(&mut ir.left.data, 700.0 + 0.3 * v as f64, v);
        draw(ir.right.as_mut().unwrap().data.as_mut(), 200.0 + 0.1 * v as f64, v);
    }
    for v in (320..340usize).chain(500..510) {
        for x in 0..W {
            ir.left.data[v * W + x] = 0;
        }
    }
    for k in 0..40usize {
        ir.left.data[(50 + k * 7) * W + 900 + k] = 255;
    }
    f
}

fn metro_depth() -> LaserLineDepth {
    let mut d = LaserLineDepth::without_cache(Pattern::Cross);
    d.params.pairing = PairingMode::Metro;
    d.set_metro(model(None));
    d
}

#[test]
fn a_frame_paired_ahead_of_the_sequential_stage_is_the_frame_the_depth_source_makes() {
    let rig = rig();
    let mut alone = metro_depth();
    let mut ahead = metro_depth();
    let pairer = ahead.metro_pairer().expect("Metro pairing with a model has a pairer");
    for i in 1..=4u64 {
        let f = if i % 2 == 0 { busy_frame(i, &rig) } else { frame(i, &rig, true) };
        let want = alone.process(&f).expect("a laser frame");
        assert!(pairer.applies_to(&f));
        let lines = extract_lines(&f, &ahead.params, Pattern::Cross).expect("lines");
        let paired = pairer.pair(lines);
        let got = ahead.process_paired(&f, paired).expect("a laser frame");
        assert!(want.stats.points > 100, "frame {i}: the test frame must give points ({})", want.stats.points);
        assert_eq!(got.cloud.len(), want.cloud.len(), "frame {i}");
        for (k, (g, w)) in got.cloud.points.iter().zip(&want.cloud.points).enumerate() {
            assert_eq!((g.position, g.normal), (w.position, w.normal), "frame {i}, point {k}");
        }
        assert_eq!(format!("{:?}", got.stats), format!("{:?}", want.stats), "frame {i}: statistics");
        assert_eq!(ahead.origin(), alone.origin());
        assert_eq!(ahead.calibrating(), alone.calibrating());
    }
}

#[test]
fn only_a_depth_source_that_pairs_by_the_model_alone_has_a_pairer() {
    let mut d = metro_depth();
    assert!(d.metro_pairer().is_some());
    d.params.pairing = PairingMode::MetroPlusPlanes;
    assert!(d.metro_pairer().is_none(), "the planes still take part");
    d.params.pairing = PairingMode::Planes;
    assert!(d.metro_pairer().is_none());
    let mut no_model = LaserLineDepth::without_cache(Pattern::Cross);
    no_model.params.pairing = PairingMode::Metro;
    assert!(no_model.metro_pairer().is_none(), "no factory model");
    let mut single = LaserLineDepth::without_cache(Pattern::Single);
    single.params.pairing = PairingMode::Metro;
    single.set_metro(model(None));
    assert!(single.metro_pairer().is_none(), "the single line is not paired by the cross-line model");
}

#[test]
fn a_frame_outside_the_models_resolution_is_left_to_the_sequential_stage() {
    let rig = rig();
    let pairer = metro_depth().metro_pairer().unwrap();
    let mut small = frame(1, &rig, true);
    let ir = small.ir.as_mut().unwrap();
    ir.left = RgbImage { width: 640, height: 512, channels: 1, data: vec![0; 640 * 512] };
    assert!(!pairer.applies_to(&small));
    assert!(!pairer.applies_to(&SensorFrame::new(1, 0)), "no IR pair");
}

#[test]
fn a_paired_frame_for_a_depth_source_that_changed_its_mind_is_processed_again() {
    // The pairer was made while the depth source paired by the model alone; if the pairing mode is
    // changed afterwards the prepared result is not used: the frame is processed from scratch.
    let rig = rig();
    let mut d = metro_depth();
    let pairer = d.metro_pairer().unwrap();
    let f = frame(1, &rig, true);
    let paired = pairer.pair(extract_lines(&f, &d.params, Pattern::Cross).unwrap());
    d.params.pairing = PairingMode::Planes;
    let mut reference = LaserLineDepth::without_cache(Pattern::Cross);
    reference.params.pairing = PairingMode::Planes;
    reference.set_metro(model(None));
    let want = reference.process(&f).expect("a laser frame");
    let got = d.process_paired(&f, paired).expect("a laser frame");
    assert_eq!(got.stats.points, want.stats.points, "plane calibration has not finished: no points, as on the sequential path");
    assert!(d.calibrating());
}
