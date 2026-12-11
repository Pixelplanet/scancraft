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

/// The UVC format the depth camera must be opened at for `spec` (see [`uvc_y16_size`]).
pub fn uvc_format(spec: &StreamSpec) -> Option<UvcFormat> {
    let y16 = |width, height| Some(UvcFormat { fourcc: FOURCC_Y16, width, height });
    match (spec.layout, spec.width, spec.height) {
        (FrameLayout::DepthIrPair, 640, 512) | (FrameLayout::IrSlotPairs, 640, 512) => y16(640, 1024),
        (FrameLayout::StripeSpeckle, 640, 512) => y16(640, 2560),
        (FrameLayout::DotsAndLines, 1280, 1024) => y16(2560, 1024),
        (FrameLayout::JpegIrPair, 1280, 1024) => Some(UvcFormat { fourcc: FOURCC_YUY2, width: 1280, height: 1024 }),
        _ => None,
    }
}

/// Decodes one unframed UVC buffer of the stream `spec` (opened at [`uvc_y16_size`]).
pub fn decode_uvc(spec: &StreamSpec, buf: &[u8]) -> Result<DecodedFrame, String> {
    match spec.layout {
        FrameLayout::DepthIrPair => depth_frame_from_uvc(640, 1024, buf),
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
