//! Decoding of the unframed UVC buffers the depth camera sends over USB: the same plane bytes as
//! the Wi-Fi stream (`FrameLayout`), minus the packet framing and QuickLZ (see
//! `docs/protocol/captures/2026-12-01-usb-streams.md` §2).

use crate::media::{parse_header, DecodedFrame, FrameLayout, DEPTH_SCALE_MM, FRAME_HEADER_LEN};
use crate::streams::StreamSpec;
use scancraft_core::{DepthMap, RgbImage};

/// The UVC Y16 format the depth camera must be opened at for a [`StreamSpec`], or `None` when the
/// layout is not known over USB. The Y16 buffer holds the stream's raw planes (the Wi-Fi plane
/// bytes without framing, QuickLZ or JPEG), so its size is the layout's bytes per frame; the
/// device offers one Y16 size per display layout (`get_display_reso`, capture note 2026-12-01 §2):
/// - Full-field `DepthIrPair` 640x512 (z16 + left IR + right IR, 4 B/px): 640x1024;
/// - VCSEL `IrSlotPairs`, four 640x512 slots: 640x1024 (the same bytes per frame);
/// - Hybrid `StripeSpeckle`, ten 640x512 planes (`depth+st+sp` 640x512x10): 640x2560;
/// - Cross Lines `DotsAndLines`, four 1280x1024 planes (`depth+sp+ls` 1280x1024x4): 2560x1024.
///
/// - the laser lines' IR pair, two 1280x1024 y8 images (`JpegIrPair` over Wi-Fi): no Y16 size has
///   that byte count, the 2 B/px YUY2 1280x1024 format has (not a YUV image: the raw pair).
pub fn uvc_y16_size(spec: &StreamSpec) -> Option<(u32, u32)> {
    uvc_format(spec).filter(|f| f.fourcc == FOURCC_Y16).map(|f| (f.width, f.height))
}

/// `Y16 ` (16-bit grey) as a Media Foundation subtype's first GUID field.
pub const FOURCC_Y16: u32 = u32::from_le_bytes(*b"Y16 ");
/// `YUY2` (2 bytes per pixel; here it carries two raw y8 planes).
pub const FOURCC_YUY2: u32 = u32::from_le_bytes(*b"YUY2");

/// A UVC format of the depth camera: subtype and frame size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UvcFormat {
    pub fourcc: u32,
    pub width: u32,
    pub height: u32,
}

/// The UVC format the depth camera must be opened at for `spec` (see [`uvc_y16_size`]); VCSEL
/// per [`vcsel_pair_switch`].
pub fn uvc_format(spec: &StreamSpec) -> Option<UvcFormat> {
    uvc_format_for(spec, vcsel_pair_switch())
}

/// Test switch `SCANCRAFT_USB_VCSEL_PAIR=1`: open VCSEL Rapid over USB as Revo Scan does, the
/// `PAIR` format (SDK format 4) at 640x512, which is UVC YUY2 640x512: two 640x512 y8 planes in
/// 2 bytes per pixel (Revo's memory pool block 655361 bytes; sdk.log 2026-11-17 18:56:53 and
/// 2026-12-08 18:34:57, 19-21.5 fps). Without it the Y16 640x1024 slot layout (~2 fps).
/// VCSEL stays off over USB either way until a live run (`modes::pop4_modes_usb_for`); only
/// `SCANCRAFT_EXPERIMENTAL_MODES` starts it.
pub fn vcsel_pair_switch() -> bool {
    std::env::var_os("SCANCRAFT_USB_VCSEL_PAIR").is_some_and(|v| v == "1")
}

/// [`uvc_format`] with the VCSEL format chosen by `vcsel_pair` (YUY2 640x512 instead of the
/// Y16 640x1024 slots).
pub fn uvc_format_for(spec: &StreamSpec, vcsel_pair: bool) -> Option<UvcFormat> {
    let y16 = |width, height| Some(UvcFormat { fourcc: FOURCC_Y16, width, height });
    match (spec.layout, spec.width, spec.height) {
        (FrameLayout::IrSlotPairs, 640, 512) if vcsel_pair => Some(UvcFormat { fourcc: FOURCC_YUY2, width: 640, height: 512 }),
        (FrameLayout::DepthIrPair, 640, 512) | (FrameLayout::IrSlotPairs, 640, 512) => y16(640, 1024),
        (FrameLayout::StripeSpeckle, 640, 512) => y16(640, 2560),
        (FrameLayout::DotsAndLines, 1280, 1024) => y16(2560, 1024),
        (FrameLayout::JpegIrPair, 1280, 1024) => Some(UvcFormat { fourcc: FOURCC_YUY2, width: 1280, height: 1024 }),
        _ => None,
    }
}

/// One native media type of the depth camera as Media Foundation lists it: subtype, frame size
/// and nominal frame rate (`MF_MT_FRAME_RATE`, fps).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NativeType {
    pub fourcc: u32,
    pub width: u32,
    pub height: u32,
    pub fps: f32,
}

/// Which native type to open for `want`: among the types of that subtype and size the one with
/// the highest nominal rate (the first of equals). The device lists each size at 15, 10 and 5 fps
/// (probe 2026-12-01), 15 first, so this is the type the driver always took; choosing by rate
/// keeps it so if the order ever differs (a 10 fps type opened first was one suspect for Hybrid's
/// 10.6 fps over USB, report `2026-12-11-usb-missing-modes.md` item 4). The nominal rate does not
/// cap the device: laser streams on types listed at 15 fps or less delivered 30-79 fps, set by
/// `0x910`.
pub fn pick_native_type(types: &[NativeType], want: UvcFormat) -> Option<usize> {
    let mut best: Option<usize> = None;
    for (i, t) in types.iter().enumerate() {
        if (t.fourcc, t.width, t.height) != (want.fourcc, want.width, want.height) {
            continue;
        }
        if best.is_none_or(|b| t.fps > types[b].fps) {
            best = Some(i);
        }
    }
    best
}

/// Decodes one unframed UVC buffer of the stream `spec` (opened at [`uvc_y16_size`]).
pub fn decode_uvc(spec: &StreamSpec, buf: &[u8]) -> Result<DecodedFrame, String> {
    match spec.layout {
        FrameLayout::DepthIrPair => depth_frame_from_uvc(640, 1024, buf),
        // The YUY2 640x512 pair (`SCANCRAFT_USB_VCSEL_PAIR`), told from the slot layout by size.
        FrameLayout::IrSlotPairs if (spec.width, spec.height) == (640, 512) && buf.len() == 2 * 640 * 512 => Ok(vcsel_pair_from_uvc(buf)),
        layout => crate::media::decode_planes(layout, spec.width as usize, spec.height as usize, buf),
    }
}

/// Decodes one unframed UVC Y16 buffer into a [`DecodedFrame`]. `width`/`height` are the Y16
/// frame size the camera was opened at.
///
/// - `640x512` = z16 depth only;
/// - `640x1024` = z16 depth then left IR then right IR (the Full-field `DepthIrPair` planes);
/// - `1920x512` = z16 depth then four 640x512 u8 IR images (the `depth+ir+p` layout, no mode uses
///   it yet).
pub fn depth_frame_from_uvc(width: u32, height: u32, buf: &[u8]) -> Result<DecodedFrame, String> {
    // The in-band `abcd` header (frame counter = device time in ms, IMU) heads the depth plane
    // over USB as over Wi-Fi (seen in USB recordings, 2026-12-03). Without the counter every USB
    // frame had time stamp 0 and a pass replay could not match its frames to the live run.
    let header = (buf.len() >= FRAME_HEADER_LEN).then(|| parse_header(buf)).flatten();
    let (device_counter, imu, key) = header.map_or((0, None, None), |h| (h.counter, h.imu, Some(h.key)));
    match (width, height) {
        (640, 512) => {
            let px = 640 * 512;
            if buf.len() != 2 * px {
                return Err(format!("Y16 640x512 buffer is {} bytes, expected {}", buf.len(), 2 * px));
            }
            Ok(DecodedFrame {
                device_counter,
                depth: Some(DepthMap::new(640, 512, DEPTH_SCALE_MM, u16_le(&buf[..2 * px]))),
                ir_left: empty(),
                ir_right: empty(),
                imu,
                extra_planes: Vec::new(),
                slots_rectified: false,
                key,
            })
        }
        (640, 1024) => {
            let px = 640 * 512;
            if buf.len() != 4 * px {
                return Err(format!("Y16 640x1024 buffer is {} bytes, expected {}", buf.len(), 4 * px));
            }
            let mut z = u16_le(&buf[..2 * px]);
            // The Wi-Fi decoder blanks the first 128 bytes of the depth plane, where the in-band
            // `abcd` header sits on that link; do the same so the two links decode identically.
            z[..FRAME_HEADER_LEN / 2].fill(0);
            Ok(DecodedFrame {
                device_counter,
                depth: Some(DepthMap::new(640, 512, DEPTH_SCALE_MM, z)),
                ir_left: gray(&buf[2 * px..3 * px]),
                ir_right: gray(&buf[3 * px..4 * px]),
                imu,
                extra_planes: Vec::new(),
                slots_rectified: false,
                key,
            })
        }
        (1920, 512) => {
            let px = 640 * 512;
            if buf.len() != 6 * px {
                return Err(format!("Y16 1920x512 buffer is {} bytes, expected {}", buf.len(), 6 * px));
            }
            let mut z = u16_le(&buf[..2 * px]);
            z[..FRAME_HEADER_LEN / 2].fill(0);
            Ok(DecodedFrame {
                device_counter,
                depth: Some(DepthMap::new(640, 512, DEPTH_SCALE_MM, z)),
                ir_left: gray(&buf[2 * px..3 * px]),
                ir_right: gray(&buf[3 * px..4 * px]),
                imu,
                extra_planes: vec![gray(&buf[4 * px..5 * px]), gray(&buf[5 * px..6 * px])],
                slots_rectified: false,
                key,
            })
        }
        _ => Err(format!("unknown UVC Y16 size {width}x{height}")),
    }
}

/// What the two planes of a VCSEL `PAIR` buffer hold ([`classify_pair`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PairKind {
    /// Left and right camera; `rectified` when features sit on the same rows.
    Stereo { rectified: bool },
    /// One camera twice (e.g. an ambient and a lit exposure): the Wi-Fi 640x512 trap of
    /// `vcsel.md` §6. No stereo geometry from it.
    SameCamera,
    /// A plane without light.
    Empty,
}

/// Tells a stereo pair from one camera twice: normalised cross-correlation of the two planes on a
/// coarse grid over horizontal shifts of up to 256 px. The same viewpoint matches best at no
/// shift; two cameras match best at their disparity (the POP 4's lit speckle has no repeat at
/// zero shift). For a stereo pair the rows are then compared a few pixels up and down at that
/// shift: rectified when the same rows match best.
pub fn classify_pair(left: &RgbImage, right: &RgbImage) -> PairKind {
    let (w, h) = (left.width as usize, left.height as usize);
    if w == 0 || h == 0 || right.width != left.width || right.height != left.height || left.data.len() < w * h || right.data.len() < w * h {
        return PairKind::Empty;
    }
    let mean = |img: &RgbImage| img.data.iter().step_by(16).map(|&v| v as f32).sum::<f32>() / img.data.len().div_ceil(16) as f32;
    if mean(left) < 1.0 || mean(right) < 1.0 {
        return PairKind::Empty;
    }
    // NCC of left(x, y) with right(x - dx, y + dy) over rows every 8 px, columns every 2 px.
    let ncc = |dx: i32, dy: i32| -> f32 {
        let (mut sl, mut sr, mut sll, mut srr, mut slr, mut n) = (0f64, 0f64, 0f64, 0f64, 0f64, 0f64);
        for y in (16..h.saturating_sub(16)).step_by(8) {
            let yr = y as i32 + dy;
            if yr < 0 || yr >= h as i32 {
                continue;
            }
            for x in (0..w).step_by(2) {
                let xr = x as i32 - dx;
                if xr < 0 || xr >= w as i32 {
                    continue;
                }
                let a = left.data[y * w + x] as f64;
                let b = right.data[yr as usize * w + xr as usize] as f64;
                sl += a;
                sr += b;
                sll += a * a;
                srr += b * b;
                slr += a * b;
                n += 1.0;
            }
        }
        if n < 100.0 {
            return -1.0;
        }
        let cov = slr / n - (sl / n) * (sr / n);
        let var = (sll / n - (sl / n).powi(2)) * (srr / n - (sr / n).powi(2));
        if var <= 0.0 {
            return 0.0;
        }
        (cov / var.sqrt()) as f32
    };
    let (mut best_dx, mut best) = (0i32, f32::MIN);
    for dx in (-256..=256).step_by(2) {
        let c = ncc(dx, 0);
        if c > best {
            best = c;
            best_dx = dx;
        }
    }
    if best_dx.abs() <= 2 {
        return PairKind::SameCamera;
    }
    let off_rows = (-6..=6).filter(|&dy| dy != 0).map(|dy| ncc(best_dx, dy)).fold(f32::MIN, f32::max);
    PairKind::Stereo { rectified: best >= off_rows }
}

/// Decodes one YUY2 640x512 VCSEL `PAIR` buffer: left plane (with the in-band header at its
/// start, blanked) then right plane. A buffer that is not a stereo pair ([`classify_pair`]) comes
/// back with an empty right image, which the VCSEL stream drops (no stereo from it).
pub fn vcsel_pair_from_uvc(buf: &[u8]) -> DecodedFrame {
    let px = 640 * 512;
    let header = (buf.len() >= FRAME_HEADER_LEN).then(|| parse_header(buf)).flatten();
    let mut left = gray(&buf[..px]);
    left.data[..FRAME_HEADER_LEN].fill(0);
    let right = gray(&buf[px..2 * px]);
    let kind = classify_pair(&left, &right);
    let (right, rectified) = match kind {
        PairKind::Stereo { rectified } => (right, rectified),
        other => {
            log::debug!("VCSEL pair over USB: {other:?}, frame dropped");
            (empty(), false)
        }
    };
    DecodedFrame {
        device_counter: header.map_or(0, |h| h.counter),
        depth: None,
        ir_left: left,
        ir_right: right,
        imu: header.and_then(|h| h.imu),
        key: header.map(|h| h.key),
        extra_planes: Vec::new(),
        slots_rectified: rectified,
    }
}

fn u16_le(bytes: &[u8]) -> Vec<u16> {
    bytes.as_chunks::<2>().0.iter().map(|c| u16::from_le_bytes(*c)).collect()
}

fn gray(bytes: &[u8]) -> RgbImage {
    RgbImage { width: 640, height: 512, channels: 1, data: bytes.to_vec() }
}

fn empty() -> RgbImage {
    RgbImage { width: 0, height: 0, channels: 1, data: Vec::new() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::media::decode_planes;

    #[test]
    fn maps_the_full_field_stream_to_the_640x1024_y16_size() {
        let spec = StreamSpec {
            output_fmt: 3,
            display_type: 4,
            width: 640,
            height: 512,
            media_query: "camera_id=21".into(),
            layout: FrameLayout::DepthIrPair,
        };
        assert_eq!(uvc_y16_size(&spec), Some((640, 1024)));

        // Layouts not known over USB map to nothing.
        let ir_pair = StreamSpec { layout: FrameLayout::IrPair, ..spec.clone() };
        assert_eq!(uvc_y16_size(&ir_pair), None);
        let laser = StreamSpec { layout: FrameLayout::JpegIrPair, width: 1280, height: 1024, ..spec.clone() };
        assert_eq!(uvc_y16_size(&laser), None);
        assert_eq!(uvc_format(&laser), Some(UvcFormat { fourcc: FOURCC_YUY2, width: 1280, height: 1024 }), "the raw laser pair is as big as YUY2 1280x1024");
        // The other modes: the Y16 size holds exactly the layout's bytes per frame.
        for (layout, w, h) in [(FrameLayout::IrSlotPairs, 640, 512), (FrameLayout::StripeSpeckle, 640, 512), (FrameLayout::DotsAndLines, 1280, 1024)] {
            let s = StreamSpec { layout, width: w, height: h, ..spec.clone() };
            let (uw, uh) = uvc_y16_size(&s).unwrap();
            assert_eq!((uw * uh * 2) as usize, (w * h) as usize * layout.bytes_per_pixel(), "{layout:?}");
        }
    }

    /// Every mode the capability table offers over USB, or holds back only for its live check
    /// (`modes::USB_AWAITING_LIVE_CHECK`), has a UVC format for its stream (the third gate,
    /// `uvc_format`, kept in step with `modes::pop4_modes_usb`).
    #[test]
    fn every_mode_offered_over_usb_has_a_uvc_format() {
        let (m, wifi) = (crate::modes::pop4_modes_usb(), crate::modes::pop4_modes());
        for &(light, tracking, object) in &m.combinations {
            let awaiting = crate::modes::USB_AWAITING_LIVE_CHECK.contains(&light) && wifi.can_scan(light, tracking, object);
            if !m.can_scan(light, tracking, object) && !awaiting {
                continue;
            }
            let (layout, width, height) = crate::streams::stream_shape_for(light, tracking).expect("offered modes have a stream");
            let spec = StreamSpec { output_fmt: 0, display_type: 0, width, height, media_query: String::new(), layout };
            assert!(uvc_format(&spec).is_some(), "{light:?} + {tracking:?} is offered over USB but its {layout:?} {width}x{height} stream has no UVC format");
        }
    }

    /// A USB buffer carrying the in-band header gives the same device counter (the time stamp a
    /// pass replay matches frames by) as the Wi-Fi decoder on the same bytes.
    #[test]
    fn the_in_band_counter_is_read_as_over_wifi() {
        let px = 640 * 512;
        let mut raw = vec![0u8; 4 * px];
        raw[..4].copy_from_slice(b"abcd");
        raw[20..24].copy_from_slice(&123_456u32.to_le_bytes());
        let usb = depth_frame_from_uvc(640, 1024, &raw).unwrap();
        let wifi = decode_planes(FrameLayout::DepthIrPair, 640, 512, &raw).unwrap();
        assert_eq!(usb.device_counter, 123_456);
        assert_eq!(usb.device_counter, wifi.device_counter);
        assert_eq!(usb.depth.unwrap().data, wifi.depth.unwrap().data);
    }

    /// The 640x1024 UVC buffer must decode exactly as the Wi-Fi `DepthIrPair` decoder does for the
    /// same planes: build one buffer, wrap those planes the Wi-Fi way (blank in-band header at the
    /// front), and compare.
    #[test]
    fn the_640x1024_case_matches_the_wifi_depth_ir_pair_decoder() {
        let px = 640 * 512;
        // z16 with a real pattern (including the first 64 pixels), then IR left = 10, IR right = 20.
        let mut raw = vec![0u8; 4 * px];
        for i in 0..px {
            raw[2 * i..2 * i + 2].copy_from_slice(&(i as u16).to_le_bytes());
            raw[2 * px + i] = 10;
            raw[3 * px + i] = 20;
        }

        let usb = depth_frame_from_uvc(640, 1024, &raw).unwrap();

        // Wrap the Wi-Fi way: the in-band header replaces the first 128 bytes of the depth plane.
        let mut wrapped = raw.clone();
        wrapped[..FRAME_HEADER_LEN].fill(0);
        let wifi = decode_planes(FrameLayout::DepthIrPair, 640, 512, &wrapped).unwrap();

        assert_eq!(usb.device_counter, wifi.device_counter);
        assert!(usb.imu.is_none() && wifi.imu.is_none());
        let ud = usb.depth.unwrap();
        let wd = wifi.depth.unwrap();
        assert_eq!(ud.data, wd.data, "depth planes match, header pixels blanked on both");
        // The header region really is blanked (64 depth pixels = 128 bytes).
        assert!(ud.data[..64].iter().all(|&d| d == 0));
        assert!(ud.data[64..].iter().any(|&d| d != 0), "the rest of the depth is intact");
        assert_eq!(usb.ir_left.data, wifi.ir_left.data);
        assert_eq!(usb.ir_right.data, wifi.ir_right.data);
        assert!(usb.ir_left.data.iter().all(|&b| b == 10));
        assert!(usb.ir_right.data.iter().all(|&b| b == 20));
    }

    #[test]
    fn decodes_z16_only_and_rejects_unknown_sizes() {
        let px = 640 * 512;
        let mut buf = vec![0u8; 2 * px];
        for i in 0..px {
            buf[2 * i..2 * i + 2].copy_from_slice(&500u16.to_le_bytes());
        }
        let f = depth_frame_from_uvc(640, 512, &buf).unwrap();
        assert_eq!(f.depth.unwrap().data[px - 1], 500);
        assert!(f.ir_left.data.is_empty() && f.ir_right.data.is_empty());

        assert!(depth_frame_from_uvc(640, 512, &buf[..buf.len() - 2]).is_err(), "short buffer is an error");
        assert!(depth_frame_from_uvc(640, 2560, &buf).is_err(), "unknown size is an error");
    }

    #[test]
    fn decodes_the_four_ir_image_layout() {
        let px = 640 * 512;
        let mut buf = vec![0u8; 6 * px];
        for i in 0..px {
            buf[2 * i..2 * i + 2].copy_from_slice(&700u16.to_le_bytes());
            buf[2 * px + i] = 1;
            buf[3 * px + i] = 2;
            buf[4 * px + i] = 3;
            buf[5 * px + i] = 4;
        }
        let f = depth_frame_from_uvc(1920, 512, &buf).unwrap();
        assert_eq!(f.depth.unwrap().data[px - 1], 700);
        assert!(f.ir_left.data.iter().all(|&b| b == 1));
        assert!(f.ir_right.data.iter().all(|&b| b == 2));
        assert_eq!(f.extra_planes.len(), 2);
        assert!(f.extra_planes[0].data.iter().all(|&b| b == 3));
        assert!(f.extra_planes[1].data.iter().all(|&b| b == 4));
    }
}

#[cfg(test)]
mod native_type_tests {
    use super::*;

    /// The depth camera's list from the 2026-12-01 probe (each Y16 / YUY2 size at 15, 10, 5 fps).
    fn probe_list(order: [f32; 3]) -> Vec<NativeType> {
        let mut v = Vec::new();
        for (fourcc, w, h) in [(FOURCC_YUY2, 1280, 1024), (FOURCC_YUY2, 640, 512), (FOURCC_Y16, 640, 512), (FOURCC_Y16, 640, 1024), (FOURCC_Y16, 640, 2560), (FOURCC_Y16, 1920, 512), (FOURCC_Y16, 2560, 1024)] {
            for fps in order {
                v.push(NativeType { fourcc, width: w, height: h, fps });
            }
        }
        v
    }

    #[test]
    fn the_fastest_matching_native_type_is_opened_whatever_the_order() {
        let hybrid = UvcFormat { fourcc: FOURCC_Y16, width: 640, height: 2560 };
        for order in [[15.0, 10.0, 5.0], [5.0, 10.0, 15.0], [10.0, 15.0, 5.0]] {
            let list = probe_list(order);
            let i = pick_native_type(&list, hybrid).unwrap();
            assert_eq!((list[i].width, list[i].height, list[i].fps), (640, 2560, 15.0), "{order:?}");
        }
        // The listed order (15 first) gives the type the driver always took: the first match.
        let list = probe_list([15.0, 10.0, 5.0]);
        let first = list.iter().position(|t| (t.fourcc, t.width, t.height) == (FOURCC_Y16, 640, 2560)).unwrap();
        assert_eq!(pick_native_type(&list, hybrid), Some(first));
        // Another subtype of the same size does not count, and a missing format is None.
        let pair = UvcFormat { fourcc: FOURCC_YUY2, width: 640, height: 512 };
        assert_eq!(list[pick_native_type(&list, pair).unwrap()].fourcc, FOURCC_YUY2);
        assert_eq!(pick_native_type(&list, UvcFormat { fourcc: FOURCC_Y16, width: 320, height: 240 }), None);
    }
}

#[cfg(test)]
mod vcsel_pair_tests {
    use super::*;

    /// A speckle-like texture: pseudo-random dots of 6x6 px (the projector's dots are a few
    /// pixels wide on the 640x512 images).
    fn texture(w: usize, h: usize, seed: u32) -> Vec<u8> {
        let cell = |cx: usize, cy: usize| {
            let mut x = (cx as u32).wrapping_mul(73856093) ^ (cy as u32).wrapping_mul(19349663) ^ seed.wrapping_mul(2654435761);
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            if x % 5 == 0 { 220u8 } else { 30 + (x % 20) as u8 }
        };
        (0..w * h).map(|i| cell((i % w) / 6, (i / w) / 6)).collect()
    }

    fn img(data: Vec<u8>) -> RgbImage {
        RgbImage { width: 640, height: 512, channels: 1, data }
    }

    /// `right(x, y) = scene(x + d, y + dy)`: the same scene seen with disparity `d` and a row offset.
    fn shifted(scene: &[u8], d: usize, dy: usize) -> Vec<u8> {
        let (w, h) = (640, 512);
        let mut out = vec![0u8; w * h];
        for y in 0..h {
            for x in 0..w {
                out[y * w + x] = scene[((y + dy) % h) * w + (x + d) % w];
            }
        }
        out
    }

    #[test]
    fn tells_a_stereo_pair_from_one_camera_twice() {
        let scene = texture(640, 512, 7);
        // Left sees the scene, right the scene shifted by a disparity of 90 px, same rows.
        let left = img(shifted(&scene, 90, 0));
        let right = img(scene.clone());
        assert_eq!(classify_pair(&left, &right), PairKind::Stereo { rectified: true });
        // Rows off by 3 px: a stereo pair, not rectified.
        assert_eq!(classify_pair(&img(shifted(&scene, 90, 3)), &right), PairKind::Stereo { rectified: false });
        // One camera twice: an ambient copy (dimmer, same viewpoint) of the lit image.
        let ambient: Vec<u8> = scene.iter().map(|&v| v / 3 + 2).collect();
        assert_eq!(classify_pair(&img(scene.clone()), &img(ambient)), PairKind::SameCamera);
        // A black plane.
        assert_eq!(classify_pair(&img(scene), &img(vec![0; 640 * 512])), PairKind::Empty);
    }

    #[test]
    fn a_pair_buffer_decodes_into_the_two_planes_and_drops_non_stereo() {
        let scene = texture(640, 512, 3);
        let mut buf = shifted(&scene, 120, 0);
        buf.extend_from_slice(&scene);
        let spec = StreamSpec { output_fmt: 1, display_type: 2, width: 640, height: 512, media_query: String::new(), layout: FrameLayout::IrSlotPairs };
        let f = decode_uvc(&spec, &buf).unwrap();
        assert_eq!(f.ir_right.data, scene, "right plane second");
        assert!(f.slots_rectified, "a rectified stereo pair goes on unrectified by the host");
        assert!(f.ir_left.data[..FRAME_HEADER_LEN].iter().all(|&v| v == 0), "header blanked");
        // One camera twice: the right image is dropped (no stereo from it).
        let mut same = scene.clone();
        same.extend(scene.iter().map(|&v| v / 2));
        assert!(decode_uvc(&spec, &same).unwrap().ir_right.data.is_empty());
        // The slot layout still decodes by its size.
        assert!(decode_uvc(&spec, &vec![0u8; 4 * 640 * 512]).is_ok());
    }

    #[test]
    fn the_pair_format_is_yuy2_640x512_only_with_the_switch() {
        let spec = StreamSpec { output_fmt: 1, display_type: 2, width: 640, height: 512, media_query: String::new(), layout: FrameLayout::IrSlotPairs };
        assert_eq!(uvc_format_for(&spec, true), Some(UvcFormat { fourcc: FOURCC_YUY2, width: 640, height: 512 }));
        assert_eq!(uvc_format_for(&spec, false), Some(UvcFormat { fourcc: FOURCC_Y16, width: 640, height: 1024 }));
        // Full-field is not touched by the switch.
        let ff = StreamSpec { layout: FrameLayout::DepthIrPair, ..spec };
        assert_eq!(uvc_format_for(&ff, true), uvc_format_for(&ff, false));
    }
}
