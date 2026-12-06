//! POP 4 mode matrix and per-object device presets, from Revo Scan 6's `deviceScanParam.json`
//! (model `0E1`) and its logged command sequences. See `docs/protocol/modes.md`.

use crate::media::FrameLayout;
use scancraft_driver::{Availability, LightSource, ModeSupport, ObjectType, TrackingMode};

/// Device settings Revo applies for Full-field HD, per object preset (`accuracymode` rows).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FullFieldPreset {
    /// IR exposure, µs (`0x911`).
    pub exposure_us: u32,
    /// Revo gain index 1..=10; sent as `0x903 gain*0x10` (encoding inferred from logged 1 -> 0x10).
    pub gain: u8,
    /// Depth window the device computes, mm (`0x707 zmin zmax`).
    pub z_range_mm: (u32, u32),
    /// Depth-engine threshold (`0x705`).
    pub threshold: u32,
    /// Multi-frame fusion on the device (`0xa04`), used for dark objects.
    pub multi_frame_fusion: bool,
}

pub fn full_field_preset(object: ObjectType) -> Option<FullFieldPreset> {
    let p = |exposure_us, gain, threshold, multi_frame_fusion| FullFieldPreset {
        exposure_us,
        gain,
        z_range_mm: (250, 500),
        threshold,
        multi_frame_fusion,
    };
    match object {
        ObjectType::General => Some(p(3000, 1, 10, false)),
        ObjectType::Dark => Some(p(5400, 4, 5, true)),
        ObjectType::Face => Some(p(4600, 2, 5, false)),
        _ => None,
    }
}

/// What the POP 4 offers, and what ScanCraft implements of it.
pub fn pop4_modes() -> ModeSupport {
    use LightSource::*;
    use ObjectType::*;
    use TrackingMode::*;
    let later = |why: &str| Availability::NotImplemented(why.to_string());

    // Combinations present for model 0E1 in Revo's parameter table.
    let mut combinations = Vec::new();
    for object in [General, Dark, Face] {
        for light in [FullFieldHd, VcselRapid, HybridHd] {
            for tracking in [Feature, Color] {
                combinations.push((light, tracking, object));
            }
        }
    }
    combinations.push((VcselRapid, Feature, Outdoor));
    combinations.push((VcselRapid, Color, Outdoor));
    for tracking in [Marker, GlobalMarker] {
        combinations.push((FullFieldHd, tracking, General));
        for light in [CrossLines, SingleLine] {
            for object in [General, Dark, Reflective, Outdoor] {
                combinations.push((light, tracking, object));
            }
        }
    }
    // Cross Lines + Color runs on the combined lines + dots stream (format 7), as in Revo Scan.
    for object in [General, Dark, Reflective, Outdoor] {
        combinations.push((CrossLines, Color, object));
    }

    ModeSupport {
        light_sources: vec![
            (FullFieldHd, Availability::Available),
            (VcselRapid, Availability::Available),
            (HybridHd, Availability::Available),
            // With Marker / Global Marker tracking (static scene verified 2026-11-10; markers are
            // detected in the raw laser frames and carry the pose).
            (CrossLines, Availability::Available),
            (SingleLine, Availability::Available),
            (ParallelLines, Availability::Unsupported),
            (Turntable, later("Turntable control (Bluetooth) not implemented yet")),
        ],
        tracking_modes: vec![
            (Feature, Availability::Available),
            // With Full-field HD (General preset) and the laser lines.
            (Marker, Availability::Available),
            (GlobalMarker, Availability::Available),
            (Color, Availability::Available),
        ],
        object_types: vec![
            (General, Availability::Available),
            (Dark, Availability::Available),
            (Face, Availability::Available),
            (Reflective, later("Only with the blue laser lines")),
            (Outdoor, Availability::Available),
            (Head, Availability::Unsupported),
            (Body, Availability::Unsupported),
            (BodyLarge, Availability::Unsupported),
            (Large, Availability::Unsupported),
        ],
        combinations,
    }
}

/// [`pop4_modes`] as far as the USB link carries it. This table is the one place that decides
/// what runs over USB: [`usb_refusal`] derives from it which streams the USB link opens.
///
/// Offered (`docs/protocol/captures/2026-12-04-usb-modes.md`, measured with the General preset
/// on a static scene unless said otherwise):
/// - Full-field HD (Y16 640x1024, ~12.5 fps) with every tracking mode it has over Wi-Fi;
/// - Hybrid HD (Y16 640x2560, ~10.6 fps);
/// - Cross Lines + Marker / Global Marker (YUY2 1280x1024, the raw IR pair: 294 of 300 tracked,
///   16 fps delivered, §8) and Cross Lines + Color (Y16 2560x1024, the lines + dots planes: 297
///   of 300 tracked, §7), with the frame time of [`crate::streams::lines_dots`] for USB;
/// - Single Line + Marker / Global Marker (laser geometry in 270 of 300 frames live; tracking with
///   the pose guard measured on a replay only, §8a).
///
/// Laser auto exposure stays off over USB (a control query during a laser stream wedged the
/// extension unit, §6), so the laser exposure is the preset's. Global Marker is phase 1 only, as
/// over Wi-Fi. Color tracking and colour texture need the colour camera, which streams next to
/// the depth stream (§3).
///
/// Not offered: VCSEL Rapid. Over USB it streams in its own layout (an empty plane pair, then the
/// lit pair rectified by the device); `media::slot_pairs` decodes that layout now (recording of
/// 2026-12-04 replayed: geometry in 60 of 60 frames, was 1), but the device sends a new image only
/// every 1.1 s, each twice (34 different images in 28 s), and the mode has not run live with the
/// new decoding. Too slow to track a moving scene; a faster UVC format is not known.
pub fn pop4_modes_usb() -> ModeSupport {
    let not_yet = || Availability::NotImplemented("Not over USB yet (about one new image per second): connect over Wi-Fi".to_string());
    let mut m = pop4_modes();
    for (light, availability) in &mut m.light_sources {
        if matches!(light, LightSource::VcselRapid) && availability.is_available() {
            *availability = not_yet();
        }
    }
    m
}

/// Why the USB link does not open a stream of `layout`, or `None` when a mode [`pop4_modes_usb`]
/// offers runs on it (the layout per mode comes from [`crate::streams::layout_for`]). The reason
/// is the table's own (`NotImplemented`) where a mode on that layout is listed there.
pub fn usb_refusal(layout: FrameLayout) -> Option<String> {
    let m = pop4_modes_usb();
    let mut reason = None;
    for &(light, tracking, object) in &m.combinations {
        if crate::streams::layout_for(light, tracking) != Some(layout) {
            continue;
        }
        if m.can_scan(light, tracking, object) {
            return None;
        }
        if reason.is_none() {
            reason = [m.light(light), m.tracking(tracking), m.object(object)].into_iter().find_map(|a| match a {
                Availability::NotImplemented(why) => Some(why),
                _ => None,
            });
        }
    }
    Some(reason.unwrap_or_else(|| format!("no POP 4 mode streams {layout:?} over USB")))
}

/// Development switch `SCANCRAFT_EXPERIMENTAL_MODES`: start modes the capability table marks
/// NotImplemented, on every link (the capability check in `start_scan` and [`usb_refusal`] in
/// the USB transport both give way). `mode_check` sets it.
pub fn experimental_modes() -> bool {
    std::env::var_os("SCANCRAFT_EXPERIMENTAL_MODES").is_some()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn implemented_modes_are_scannable() {
        let m = pop4_modes();
        for object in [ObjectType::General, ObjectType::Dark, ObjectType::Face] {
            assert!(m.can_scan(LightSource::FullFieldHd, TrackingMode::Feature, object));
            assert!(m.can_scan(LightSource::FullFieldHd, TrackingMode::Color, object));
            assert!(full_field_preset(object).is_some());
        }
        assert!(m.can_scan(LightSource::CrossLines, TrackingMode::Marker, ObjectType::General));
        assert!(m.can_scan(LightSource::CrossLines, TrackingMode::Color, ObjectType::General));
        // Marker tracking with Full-field HD, General preset only (Revo's table).
        assert!(m.can_scan(LightSource::FullFieldHd, TrackingMode::Marker, ObjectType::General));
        assert!(m.can_scan(LightSource::FullFieldHd, TrackingMode::GlobalMarker, ObjectType::General));
        assert!(!m.can_scan(LightSource::FullFieldHd, TrackingMode::Marker, ObjectType::Dark));
        // Lasers are never combined with plain geometry tracking on the POP 4.
        assert!(!m.is_valid_combination(LightSource::CrossLines, TrackingMode::Feature, ObjectType::General));
        assert!(m.is_valid_combination(LightSource::CrossLines, TrackingMode::Marker, ObjectType::Reflective));
        assert_eq!(m.light(LightSource::ParallelLines), Availability::Unsupported);
        // VCSEL Rapid: General/Dark/Face/Outdoor (Outdoor only with VCSEL), host stereo on the
        // 640x1024 slot pair (vcsel.md).
        for object in [ObjectType::General, ObjectType::Dark, ObjectType::Face, ObjectType::Outdoor] {
            assert!(m.is_valid_combination(LightSource::VcselRapid, TrackingMode::Feature, object));
            assert!(m.can_scan(LightSource::VcselRapid, TrackingMode::Feature, object));
        }
        assert!(!m.can_scan(LightSource::FullFieldHd, TrackingMode::Feature, ObjectType::Outdoor));
    }

    #[test]
    fn over_usb_everything_but_vcsel_is_offered() {
        let (m, wifi) = (pop4_modes_usb(), pop4_modes());
        for object in [ObjectType::General, ObjectType::Dark, ObjectType::Face] {
            for tracking in [TrackingMode::Feature, TrackingMode::Color] {
                for light in [LightSource::FullFieldHd, LightSource::HybridHd] {
                    assert_eq!(m.can_scan(light, tracking, object), wifi.can_scan(light, tracking, object), "{light:?} {tracking:?} {object:?}");
                }
                assert!(!m.can_scan(LightSource::VcselRapid, tracking, object));
            }
        }
        assert!(matches!(m.light(LightSource::VcselRapid), Availability::NotImplemented(_)));
        assert!(m.can_scan(LightSource::FullFieldHd, TrackingMode::Marker, ObjectType::General));
        assert!(m.can_scan(LightSource::FullFieldHd, TrackingMode::GlobalMarker, ObjectType::General));
        // The laser modes (capture note 2026-12-04 §7-§8a), with the object presets they have
        // over Wi-Fi (Reflective is not implemented on any link yet).
        for light in [LightSource::CrossLines, LightSource::SingleLine] {
            for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker, TrackingMode::Color] {
                for object in ObjectType::ALL {
                    assert_eq!(m.can_scan(light, tracking, object), wifi.can_scan(light, tracking, object), "{light:?} {tracking:?} {object:?}");
                }
            }
        }
        for object in [ObjectType::General, ObjectType::Dark, ObjectType::Outdoor] {
            for light in [LightSource::CrossLines, LightSource::SingleLine] {
                for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker] {
                    assert!(m.can_scan(light, tracking, object), "{light:?} {tracking:?} {object:?}");
                }
            }
            assert!(m.can_scan(LightSource::CrossLines, TrackingMode::Color, object));
            assert!(!m.is_valid_combination(LightSource::SingleLine, TrackingMode::Color, object), "Single Line has no Color tracking");
        }
        // Unsupported stays unsupported (hidden), not "not over USB yet".
        assert_eq!(m.light(LightSource::ParallelLines), Availability::Unsupported);
    }

    /// The USB transport opens a stream exactly when the capability table offers a mode on it:
    /// every mode `pop4_modes_usb` offers gets its stream, and a stream no offered mode uses is
    /// refused with the table's reason.
    #[test]
    fn the_usb_stream_check_follows_the_capability_table() {
        let m = pop4_modes_usb();
        for &(light, tracking, object) in &m.combinations {
            let layout = crate::streams::layout_for(light, tracking);
            if m.can_scan(light, tracking, object) {
                let layout = layout.unwrap_or_else(|| panic!("{light:?} is offered but has no stream"));
                assert_eq!(usb_refusal(layout), None, "{light:?} + {tracking:?} + {object:?} is offered over USB, its {layout:?} stream must open");
            }
        }
        for layout in [FrameLayout::DepthIrPair, FrameLayout::StripeSpeckle, FrameLayout::JpegIrPair, FrameLayout::DotsAndLines] {
            assert_eq!(usb_refusal(layout), None, "{layout:?}");
        }
        let why = usb_refusal(FrameLayout::IrSlotPairs).expect("VCSEL is not offered over USB, so its stream is refused");
        assert!(why.contains("Not over USB yet"), "the table's reason: {why}");
        assert!(usb_refusal(FrameLayout::IrPair).is_some(), "no mode streams the plain IR pair");
    }

    #[test]
    fn layouts_per_mode() {
        use crate::streams::layout_for;
        assert_eq!(layout_for(LightSource::CrossLines, TrackingMode::Color), Some(FrameLayout::DotsAndLines));
        assert_eq!(layout_for(LightSource::CrossLines, TrackingMode::Marker), Some(FrameLayout::JpegIrPair));
        assert_eq!(layout_for(LightSource::SingleLine, TrackingMode::GlobalMarker), Some(FrameLayout::JpegIrPair));
        assert_eq!(layout_for(LightSource::FullFieldHd, TrackingMode::GlobalMarker), Some(FrameLayout::DepthIrPair));
        assert_eq!(layout_for(LightSource::VcselRapid, TrackingMode::Color), Some(FrameLayout::IrSlotPairs));
        assert_eq!(layout_for(LightSource::HybridHd, TrackingMode::Feature), Some(FrameLayout::StripeSpeckle));
        assert_eq!(layout_for(LightSource::Turntable, TrackingMode::Feature), None);
    }
}
