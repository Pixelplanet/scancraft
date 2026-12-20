//! The factory laser model needs no calibration, ever: in [`PairingMode::Metro`] the cross lines
//! pair from `metroExtra.bin` alone and the single line uses the model's single-line record, so
//! frames give points from the first one, no plane cache is read or written and a stored set that
//! would have been refused is not touched. The calibrated plane stays the fallback.
//!
//! Synthetic lines only: the fan is the same affine relation the decoded POP 4 model holds, and
//! the frames are rendered straight into the rectified 1280x1024 pair.
//!
//! One test: it sets `LOCALAPPDATA`, which is process-wide.

use glam::Vec3;
use scancraft_core::frame::*;
use scancraft_core::{PinholeIntrinsics, RawCamera, StereoRectification, StereoRig};
use scancraft_laser::metro::{self, MetroModel};
use scancraft_laser::planes::{LaserPlane, LaserPlaneSet};
use scancraft_laser::{planes_cache_file, LaserLineDepth, PairingMode, Pattern, PlanesOrigin};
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

/// A stored cross set that `plausible_cross` would refuse: two planes in all.
fn collapsed() -> LaserPlaneSet {
    let n = Vec3::new(1.0, NY as f32, 0.0).normalize();
    LaserPlaneSet {
        planes: [-1i8, 1]
            .into_iter()
            .map(|family| LaserPlane { normal: n.to_array(), offset: n.x * BASELINE as f32 * 0.5, family, support: 20 })
            .collect(),
    }
}

#[test]
fn metro_mode_needs_no_calibration_and_writes_nothing() {
    let root = std::env::temp_dir().join(format!("scancraft-laser-metro-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::env::remove_var(scancraft_laser::PLANES_ENV);
    std::env::remove_var(scancraft_laser::PAIRING_ENV);
    std::env::set_var("LOCALAPPDATA", &root);
    let rig = rig();
    let cache = planes_cache_file(Pattern::Cross, &rig).unwrap();
    let pairings_file = scancraft_laser::pairings::pairings_file(&cache);

    // 1. Metro cross lines with no cache at all: points from the very first frame, no calibration
    //    state and no file created by the scan.
    let mut cross = LaserLineDepth::new(Pattern::Cross);
    cross.params.pairing = PairingMode::Metro;
    cross.set_metro(model(None));
    assert!(!cross.calibrating(), "Metro needs no planes before the first frame");
    let first = cross.process(&frame(1, &rig, true)).expect("a laser frame");
    assert!(first.stats.points > 200, "frame 1 must give points, got {}", first.stats.points);
    assert_eq!(first.stats.metro_chains, 1, "the model paired the line");
    assert_eq!(cross.origin(), &PlanesOrigin::Model);
    assert!(cross.planes().is_none(), "no planes were needed");
    assert_eq!(cross.marker_calibration_progress(), None);
    assert!(!cross.lines_too_faint());
    for i in 2..5 {
        let f = cross.process(&frame(i, &rig, true)).expect("a laser frame");
        assert!(f.stats.points > 200, "frame {i} gives points too");
    }
    cross.finish();
    assert!(!cache.exists(), "Metro wrote the plane cache: {}", cache.display());
    assert!(!pairings_file.exists(), "Metro wrote marker-verified pairings: {}", pairings_file.display());

    // 2. A stored set that the plane path would refuse to use is not checked, not replaced and not
    //    written around either: the frame is still paired from the model.
    std::fs::create_dir_all(cache.parent().unwrap()).unwrap();
    let stored = serde_json::to_string(&collapsed()).unwrap();
    std::fs::write(&cache, &stored).unwrap();
    let mut refused = LaserLineDepth::new(Pattern::Cross);
    refused.params.pairing = PairingMode::Metro;
    refused.set_metro(model(None));
    let f = refused.process(&frame(1, &rig, true)).expect("a laser frame");
    assert!(f.stats.points > 200, "the stored set does not hold the model back");
    assert_eq!(refused.origin(), &PlanesOrigin::Model, "the stored set was not even read");
    assert!(refused.planes().is_none());
    refused.finish();
    assert_eq!(std::fs::read_to_string(&cache).unwrap(), stored, "the stored set was overwritten");
    assert!(!pairings_file.exists(), "Metro wrote pairings beside a stored set");

    // 3. The single line uses the model's record: no calibration, points from the first frame, and
    //    the plane it uses is the model's.
    let mut single = LaserLineDepth::new(Pattern::Single);
    single.params.pairing = PairingMode::Metro;
    single.set_metro(model(Some([0.0, 0.0, 0.0, 0.5, -0.14, 59.3])));
    assert!(!single.calibrating(), "the model's single-line plane needs no calibration");
    let f = single.process(&frame(1, &rig, false)).expect("a laser frame");
    assert!(f.stats.points > 300, "single line: points from frame 1, got {}", f.stats.points);
    assert_eq!(single.origin(), &PlanesOrigin::Model);
    let planes = single.planes().expect("the model's plane is in use");
    assert_eq!(planes.planes.len(), 1);
    // A point on the rendered line, in the rectified left optical frame (mm).
    let u_l = (300.0 + c_line(0) - 25.0) / 2.0;
    let on_line = Vec3::new(((u_l - CX_LEFT) * 300.0 / F) as f32, ((300.0 - CY) * 300.0 / F) as f32, 300.0);
    assert!(planes.planes[0].distance(on_line).abs() < 0.1, "the model's plane misses its line by {:.3} mm: {:?}", planes.planes[0].distance(on_line), planes.planes[0]);

    // 4. Without the single-line record the calibrated plane is the fallback: calibration runs as
    //    before and frame 1 gives no points yet.
    let mut fallback = LaserLineDepth::new(Pattern::Single);
    fallback.params.pairing = PairingMode::Metro;
    fallback.set_metro(model(None));
    assert!(fallback.calibrating(), "no record: the single line still calibrates");
    let f = fallback.process(&frame(1, &rig, false)).expect("a laser frame");
    assert_eq!(f.stats.points, 0, "calibration has not finished");

    let _ = std::fs::remove_dir_all(&root);
}
