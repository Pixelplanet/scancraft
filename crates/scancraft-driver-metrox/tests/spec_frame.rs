//! Spec for `frame`: stream modes, the frame header and decoding (no USB, no recordings).

use scancraft_core::PinholeIntrinsics;
use scancraft_driver_metrox::frame::*;

fn header(tag: u32, key: u8, level: u8, key_time: u32) -> [u8; 16] {
    let mut h = [0u8; 16];
    h[..4].copy_from_slice(b"abcd");
    h[4..8].copy_from_slice(&tag.to_le_bytes());
    h[8] = key;
    h[9] = level;
    h[12..16].copy_from_slice(&key_time.to_le_bytes());
    h
}

/// A frame of `mode` whose depth pixel (x, y) holds `f(x, y)`, header first, IR planes filled
/// with `ir_value(pair, side, x, y)`.
fn make_frame(mode: StreamMode, depth: impl Fn(u32, u32) -> u16, ir_value: impl Fn(u8, u8, u32, u32) -> u8) -> Vec<u8> {
    let (w, h) = (mode.depth_width, mode.depth_height);
    let mut out = Vec::with_capacity(mode.frame_bytes());
    for y in 0..h {
        for x in 0..w {
            out.extend_from_slice(&depth(x, y).to_le_bytes());
        }
    }
    for pair in 0..mode.ir_pairs {
        for side in 0..2u8 {
            for y in 0..h {
                for x in 0..w {
                    out.push(ir_value(pair, side, x, y));
                }
            }
        }
    }
    out[..16].copy_from_slice(&header(77, 0, 0, 0));
    assert_eq!(out.len(), mode.frame_bytes());
    out
}

#[test]
fn the_six_modes_have_the_documented_layouts() {
    let expect = [
        (1, 800, 600, 800, 600, 0, true),
        (2, 800, 1200, 800, 600, 1, false),
        (3, 800, 1800, 800, 600, 2, false),
        (4, 1600, 1200, 1600, 1200, 0, false),
        (5, 1600, 2400, 1600, 1200, 1, false),
        (6, 1600, 3600, 1600, 1200, 2, false),
    ];
    for (i, w, h, dw, dh, pairs, dense) in expect {
        let m = StreamMode::from_index(i).expect("mode exists");
        assert_eq!((m.index, m.width, m.height, m.depth_width, m.depth_height, m.ir_pairs, m.dense), (i, w, h, dw, dh, pairs, dense));
        assert_eq!(m.frame_bytes(), (w * h * 2) as usize);
        assert_eq!(StreamMode::from_frame_size(w, h), Some(m));
        // the depth plus the stacked 8-bit IR planes fill the Y16 frame exactly
        assert_eq!((dw * dh * 2 + pairs as u32 * 2 * dw * dh) as usize, m.frame_bytes());
    }
    assert_eq!(StreamMode::from_index(0), None);
    assert_eq!(StreamMode::from_index(7), None);
    assert_eq!(StreamMode::from_frame_size(640, 512), None);
}

#[test]
fn header_fields_parse_little_endian() {
    let h = header(0xDEAD_BEEF, 114, 1, 1_501_837_583);
    let parsed = FrameHeader::parse(&h).expect("header");
    assert_eq!(parsed, FrameHeader { tag: 0xDEAD_BEEF, key_code: 114, key_pressed: true, key_time_ms: 1_501_837_583 });
    assert_eq!(parsed.button(), Some(Button::Play));
    let released = FrameHeader::parse(&header(1, 139, 0, 5)).unwrap();
    assert!(!released.key_pressed);
    assert_eq!(released.button(), Some(Button::Minus));
    assert_eq!(FrameHeader::parse(&header(1, 0, 0, 0)).unwrap().button(), None);
}

#[test]
fn header_rejects_short_or_unmarked_input() {
    let h = header(1, 2, 1, 3);
    assert_eq!(FrameHeader::parse(&h[..15]), None);
    let mut bad = h;
    bad[0] = b'x';
    assert_eq!(FrameHeader::parse(&bad), None);
    assert_eq!(FrameHeader::parse(&[]), None);
}

#[test]
fn button_codes_are_the_linux_input_codes() {
    assert_eq!(Button::from_code(114), Button::Play);
    assert_eq!(Button::from_code(115), Button::Plus);
    assert_eq!(Button::from_code(158), Button::M);
    assert_eq!(Button::from_code(139), Button::Minus);
    assert_eq!(Button::from_code(72), Button::Other(72));
}

#[test]
fn mode1_decodes_depth_scale_intrinsics_and_zeroes_the_header_pixels() {
    let mode = StreamMode::from_index(1).unwrap();
    let k = PinholeIntrinsics { fx: 1045.0, fy: 1045.0, cx: 397.5, cy: 574.7 };
    let bytes = make_frame(mode, |x, y| (20_000 + x + 3 * y) as u16, |_, _, _, _| 0);
    let f = decode_frame(mode, &bytes, 0.01, Some(k)).expect("decodes");
    assert_eq!((f.depth.width, f.depth.height), (800, 600));
    assert_eq!(f.depth.data.len(), 800 * 600);
    assert_eq!(f.depth.scale_mm, 0.01);
    assert_eq!(f.depth.intrinsics, Some(k));
    assert!(f.ir.is_none());
    assert_eq!(f.header.map(|h| h.tag), Some(77));
    // header bytes overwrite the first 8 depth pixels: they must read as "no measurement"
    assert!(f.depth.data[..8].iter().all(|&d| d == 0), "{:?}", &f.depth.data[..8]);
    assert_eq!(f.depth.data[8], 20_008);
    assert_eq!(f.depth.data[(10 * 800 + 5) as usize], 20_035);
    assert_eq!(*f.depth.data.last().unwrap(), (20_000 + 799 + 3 * 599) as u16);
}

#[test]
fn a_frame_without_the_magic_keeps_its_first_pixels() {
    let mode = StreamMode::from_index(1).unwrap();
    let mut bytes = make_frame(mode, |_, _| 25_000, |_, _, _, _| 0);
    for chunk in bytes[..16].chunks_mut(2) {
        chunk.copy_from_slice(&25_000u16.to_le_bytes());
    }
    let f = decode_frame(mode, &bytes, 0.01, None).unwrap();
    assert!(f.header.is_none());
    assert!(f.depth.data[..8].iter().all(|&d| d == 25_000));
    assert_eq!(f.depth.intrinsics, None);
}

#[test]
fn stacked_mode_puts_the_first_ir_pair_in_ir() {
    let mode = StreamMode::from_index(3).unwrap();
    let bytes = make_frame(mode, |_, _| 21_000, |pair, side, x, y| (pair * 100 + side * 50 + ((x + y) % 7) as u8) as u8);
    let f = decode_frame(mode, &bytes, 0.01, None).unwrap();
    assert_eq!((f.depth.width, f.depth.height), (800, 600));
    assert_eq!(f.depth.data[9], 21_000);
    let ir = f.ir.expect("stacked mode has IR");
    assert!(!ir.rectified);
    assert!(ir.rig.is_none());
    let right = ir.right.expect("right image");
    for img in [&ir.left, &right] {
        assert_eq!((img.width, img.height, img.channels), (800, 600, 1));
        assert_eq!(img.data.len(), 800 * 600);
    }
    // pair 0: left = side 0, right = side 1
    assert_eq!(ir.left.data[0], 0);
    assert_eq!(ir.left.data[(2 * 800 + 3) as usize], 5);
    assert_eq!(right.data[(2 * 800 + 3) as usize], 55);
}

#[test]
fn mode5_has_one_full_resolution_pair() {
    let mode = StreamMode::from_index(5).unwrap();
    let bytes = make_frame(mode, |_, _| 30_000, |_, side, _, _| 10 + side);
    let f = decode_frame(mode, &bytes, 0.01, None).unwrap();
    assert_eq!((f.depth.width, f.depth.height), (1600, 1200));
    let ir = f.ir.unwrap();
    assert_eq!((ir.left.width, ir.left.height), (1600, 1200));
    assert!(ir.left.data.iter().all(|&v| v == 10));
    assert!(ir.right.unwrap().data.iter().all(|&v| v == 11));
}

#[test]
fn wrong_length_is_an_error_not_a_panic() {
    let mode = StreamMode::from_index(1).unwrap();
    let err = decode_frame(mode, &vec![0u8; 1000], 0.01, None).unwrap_err();
    assert_eq!(err, FrameError::WrongSize { mode: 1, expected: 960_000, got: 1000 });
    assert!(decode_frame(mode, &vec![0u8; 960_002], 0.01, None).is_err());
}

#[test]
fn median_depth_ignores_holes() {
    let mut d = scancraft_core::DepthMap::new(4, 1, 0.01, vec![0, 20_000, 30_000, 25_000]);
    assert_eq!(median_depth_mm(&d), Some(250.0));
    d.data = vec![0, 0, 0, 0];
    assert_eq!(median_depth_mm(&d), None);
    d.data = vec![0, 21_000, 0, 0];
    assert_eq!(median_depth_mm(&d), Some(210.0));
}

#[test]
fn gray_preview_maps_near_bright_far_dark_and_holes_black() {
    // 200 mm (near) -> 255, 300 mm (far) -> 32, 250 mm -> about halfway, 0 / out of range -> 0
    let d = scancraft_core::DepthMap::new(5, 1, 0.01, vec![20_000, 30_000, 25_000, 0, 40_000]);
    let img = depth_to_gray(&d, 200.0, 300.0);
    assert_eq!((img.width, img.height, img.channels), (5, 1, 1));
    assert_eq!(img.data[0], 255);
    assert_eq!(img.data[1], 32);
    assert!((142..=145).contains(&img.data[2]), "{}", img.data[2]);
    assert_eq!(img.data[3], 0);
    assert_eq!(img.data[4], 0);
}

/// The axis convention: the decoded map back-projects into ScanCraft's scanner frame
/// (+X right, +Y away, +Z up). A pixel right of and below the principal point lands at +X, -Z.
#[test]
fn decoded_depth_back_projects_into_scancraft_axes() {
    let mode = StreamMode::from_index(1).unwrap();
    let k = PinholeIntrinsics { fx: 1000.0, fy: 1000.0, cx: 400.0, cy: 300.0 };
    let bytes = make_frame(mode, |x, y| if (x, y) == (500, 400) { 25_000 } else { 0 }, |_, _, _, _| 0);
    let f = decode_frame(mode, &bytes, 0.01, Some(k)).unwrap();
    let cloud = f.depth.to_point_cloud(100.0, 400.0);
    assert_eq!(cloud.points.len(), 1);
    let p = cloud.points[0].position;
    assert!((p[0] - 25.0).abs() < 1e-3, "{p:?}");
    assert!((p[1] - 250.0).abs() < 1e-3, "{p:?}");
    assert!((p[2] + 25.0).abs() < 1e-3, "{p:?}");
}
