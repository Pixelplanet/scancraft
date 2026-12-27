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
    // Cross Lines + Feature runs on the same stream and tracks on the geometry of the dots
    // alone (no colour camera, no stickers); Revo Scan does not offer it, ScanCraft does.
    for object in [General, Dark, Reflective, Outdoor] {
        combinations.push((CrossLines, Color, object));
        combinations.push((CrossLines, Feature, object));
    }

    let mut modes = ModeSupport {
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
            // Shiny / Metallic is offered with the blue laser lines only: that is a rule of the
            // combination table below (requirements F10), not a missing preset.
            (Reflective, Availability::Available),
            (Outdoor, Availability::Available),
            (Head, Availability::Unsupported),
            (Body, Availability::Unsupported),
            (BodyLarge, Availability::Unsupported),
            (Large, Availability::Unsupported),
        ],
        combinations,
        info: Default::default(),
    };
    modes.info = crate::mode_texts::describe(&modes);
    modes
}

/// Light sources the USB link carries (the stream decodes, measured with `mode_check`) that are
/// still held back until two things are done:
/// 1. `set_parameter` refuses control commands during a USB stream (branch `agent/usbm-safety`,
///    brief `docs/tasks/2026-12-06-usb-modes.md` §1). The app's Exposure / Gain (laser power)
///    sliders call it while a capture runs, and control traffic during a laser stream is the
///    documented wedge class (a query during a laser stream killed the extension unit, capture
///    note 2026-12-04 §6);
/// 2. each combination has run live in the app over USB (brief §3: a live run counts, a replay
///    does not), including a Stop then Continue and a second laser pass, because a laser start
///    right after another laser run stalled before its first frame in six XU-dead events (§6, HANDOFF §3).
///
/// Remove a light source from this list once both hold for all of its tracking modes; the
/// stream check of the USB transport ([`usb_refusal`]) follows on its own. Until then
/// `SCANCRAFT_EXPERIMENTAL_MODES` starts them for the live checks (`mode_check` sets it).
///
/// Empty since 2026-12-07: Cross Lines (Marker, Global Marker, Color) and Single Line (Marker,
/// Global Marker) ran live in the app over USB with the shell commands on HID, each with a first
/// pass, Stop, Continue and a second pass, on a rotating turntable, with a healthy Full-field
/// check after every run (`docs/protocol/captures/2026-12-07-usb-hid-commands.md` §7).
pub const USB_AWAITING_LIVE_CHECK: &[LightSource] = &[];

/// [`pop4_modes`] as far as the USB link carries it. This table is the one place that decides
/// what runs over USB: [`usb_refusal`] derives from it which streams the USB link opens.
///
/// Offered (`docs/protocol/captures/2026-12-04-usb-modes.md`, measured with the General preset
/// on a static scene unless said otherwise):
/// - Full-field HD (Y16 640x1024, ~12.5 fps) with every tracking mode it has over Wi-Fi;
/// - Hybrid HD (Y16 640x2560, ~10.6 fps);
/// - Cross Lines + Marker / Global Marker (YUY2 1280x1024, the raw IR pair, ~16 fps) and Cross
///   Lines + Color / Feature (Y16 2560x1024, the lines + dots planes, ~14 fps), with the frame
///   time of [`crate::streams::lines_dots`] for USB;
/// - Single Line + Marker / Global Marker.
///
/// The laser modes are live-checked in the app with the shell commands on HID (2026-12-07,
/// `2026-12-07-usb-hid-commands.md` §7: 97-99 % of frames tracked on a rotating turntable in
/// the marker modes). Over selector 7 their starts wedged the extension unit about one in four.
///
/// Laser auto exposure stays off over USB (a control query during a laser stream wedged the
/// extension unit, §6), so the laser exposure is the preset's. Color tracking and colour texture
/// need the colour camera, which streams next to the depth stream (§3).
///
/// Not offered: VCSEL Rapid. Over USB it streams in its own layout (an empty plane pair, then the
/// lit pair rectified by the device); `media::slot_pairs` decodes that layout now (recording of
/// 2026-12-04 replayed: geometry in 60 of 60 frames, was 1), but the device sends a new image only
/// every 1.1 s, each twice (34 different images in 28 s), and the mode has not run live with the
/// new decoding. Too slow to track a moving scene; a faster UVC format is not known.
pub fn pop4_modes_usb() -> ModeSupport {
    pop4_modes_usb_for(true)
}

/// Why the laser line modes stay off over USB when the shell commands cannot go as HID reports.
pub const NO_HID_REASON: &str =
    "Not over USB here: the scanner's HID command interface could not be opened, and laser starts over the extension unit can hang the scanner (power cycle). Connect over Wi-Fi";

/// [`pop4_modes_usb`] for a link whose shell commands go as HID reports (`commands_on_hid`) or,
/// when the HID interface is missing or `SCANCRAFT_USB_COMMANDS=xu` asks for it, over
/// extension-unit selector 7. The laser modes (Cross Lines, Single Line) were only checked with
/// the HID route (`2026-12-07-usb-hid-commands.md` §7); over selector 7 their starts wedged the
/// extension unit about one run in four, so they are `NotImplemented` there
/// (`SCANCRAFT_EXPERIMENTAL_MODES` still starts them).
pub fn pop4_modes_usb_for(commands_on_hid: bool) -> ModeSupport {
    let vcsel = || Availability::NotImplemented("Not over USB yet (about one new image per second): connect over Wi-Fi".to_string());
    let unchecked = || Availability::NotImplemented("Not over USB yet (not checked live in the app): connect over Wi-Fi".to_string());
    let mut m = pop4_modes();
    for (light, availability) in &mut m.light_sources {
        if !availability.is_available() {
            continue;
        }
        if matches!(light, LightSource::VcselRapid) {
            *availability = vcsel();
        } else if USB_AWAITING_LIVE_CHECK.contains(light) {
            *availability = unchecked();
        } else if !commands_on_hid && matches!(light, LightSource::CrossLines | LightSource::SingleLine) {
            *availability = Availability::NotImplemented(NO_HID_REASON.to_string());
        }
    }
    m
}

/// Why the USB link does not open a stream of `layout`, or `None` when a mode [`pop4_modes_usb`]
/// offers runs on it (the layout per mode comes from [`crate::streams::layout_for`]). The reason
/// is the table's own (`NotImplemented`) where a mode on that layout is listed there.
pub fn usb_refusal(layout: FrameLayout) -> Option<String> {
    usb_refusal_for(layout, true)
}

/// [`usb_refusal`] for the table of [`pop4_modes_usb_for`].
pub fn usb_refusal_for(layout: FrameLayout, commands_on_hid: bool) -> Option<String> {
    let m = pop4_modes_usb_for(commands_on_hid);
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
        assert!(m.can_scan(LightSource::CrossLines, TrackingMode::Feature, ObjectType::General));
        // Marker tracking with Full-field HD, General preset only (Revo's table).
        assert!(m.can_scan(LightSource::FullFieldHd, TrackingMode::Marker, ObjectType::General));
        assert!(m.can_scan(LightSource::FullFieldHd, TrackingMode::GlobalMarker, ObjectType::General));
        assert!(!m.can_scan(LightSource::FullFieldHd, TrackingMode::Marker, ObjectType::Dark));
        // Single Line has no dot pattern: no plain geometry tracking on it.
        assert!(!m.is_valid_combination(LightSource::SingleLine, TrackingMode::Feature, ObjectType::General));
        assert!(m.is_valid_combination(LightSource::CrossLines, TrackingMode::Marker, ObjectType::Reflective));
        assert_eq!(m.light(LightSource::ParallelLines), Availability::Unsupported);
        // Shiny / Metallic is a rule of the combination table: it starts with the laser lines
        // (Marker, Global Marker, Color and Feature for Cross Lines) and not with the other scan modes.
        for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker] {
            assert!(m.can_scan(LightSource::CrossLines, tracking, ObjectType::Reflective));
            assert!(m.can_scan(LightSource::SingleLine, tracking, ObjectType::Reflective));
        }
        assert!(m.can_scan(LightSource::CrossLines, TrackingMode::Color, ObjectType::Reflective));
        assert!(m.can_scan(LightSource::CrossLines, TrackingMode::Feature, ObjectType::Reflective));
        assert!(!m.can_scan(LightSource::SingleLine, TrackingMode::Color, ObjectType::Reflective));
        for light in [LightSource::FullFieldHd, LightSource::VcselRapid, LightSource::HybridHd] {
            for tracking in TrackingMode::ALL {
                assert!(!m.can_scan(light, tracking, ObjectType::Reflective), "{light:?} {tracking:?}");
            }
        }
        // VCSEL Rapid: General/Dark/Face/Outdoor (Outdoor only with VCSEL), host stereo on the
        // 640x1024 slot pair (vcsel.md).
        for object in [ObjectType::General, ObjectType::Dark, ObjectType::Face, ObjectType::Outdoor] {
            assert!(m.is_valid_combination(LightSource::VcselRapid, TrackingMode::Feature, object));
            assert!(m.can_scan(LightSource::VcselRapid, TrackingMode::Feature, object));
        }
        assert!(!m.can_scan(LightSource::FullFieldHd, TrackingMode::Feature, ObjectType::Outdoor));
    }

    #[test]
    fn over_usb_full_field_and_hybrid_are_offered() {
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
        // Unsupported stays unsupported (hidden), not "not over USB yet".
        assert_eq!(m.light(LightSource::ParallelLines), Availability::Unsupported);
    }

    /// The laser modes ran live in the app over USB with the commands on HID (2026-12-07): they
    /// are offered over USB exactly as over Wi-Fi.
    #[test]
    fn over_usb_the_laser_modes_are_offered_as_over_wifi() {
        let (m, wifi) = (pop4_modes_usb(), pop4_modes());
        for light in [LightSource::CrossLines, LightSource::SingleLine] {
            assert!(!USB_AWAITING_LIVE_CHECK.contains(&light), "{light:?}");
            assert_eq!(m.light(light), wifi.light(light), "{light:?}");
            for tracking in TrackingMode::ALL {
                for object in ObjectType::ALL {
                    assert_eq!(m.can_scan(light, tracking, object), wifi.can_scan(light, tracking, object), "{light:?} {tracking:?} {object:?}");
                }
            }
        }
        assert!(m.can_scan(LightSource::CrossLines, TrackingMode::Color, ObjectType::General));
        assert!(m.can_scan(LightSource::SingleLine, TrackingMode::GlobalMarker, ObjectType::General));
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
        // Full-field, Hybrid and the laser streams (live-checked 2026-12-07) open.
        for layout in [FrameLayout::DepthIrPair, FrameLayout::StripeSpeckle, FrameLayout::JpegIrPair, FrameLayout::DotsAndLines] {
            assert_eq!(usb_refusal(layout), None, "{layout:?}");
        }
        let why = usb_refusal(FrameLayout::IrSlotPairs).expect("VCSEL is not offered over USB, so its stream is refused");
        assert!(why.contains("Not over USB yet"), "the table's reason: {why}");
        assert!(usb_refusal(FrameLayout::IrPair).is_some(), "no mode streams the plain IR pair");
    }

    /// Without the HID command route the laser modes are held back over USB, with a reason that
    /// says what to do; everything else is unchanged, and the stream check follows the table.
    #[test]
    fn without_the_hid_route_the_laser_modes_are_not_offered_over_usb() {
        let (hid, xu) = (pop4_modes_usb_for(true), pop4_modes_usb_for(false));
        assert_eq!(format!("{:?}", hid.light_sources), format!("{:?}", pop4_modes_usb().light_sources), "the HID table is the default");
        for light in [LightSource::CrossLines, LightSource::SingleLine] {
            assert!(hid.can_scan(light, TrackingMode::Marker, ObjectType::General), "{light:?} with HID");
            for tracking in TrackingMode::ALL {
                for object in ObjectType::ALL {
                    assert!(!xu.can_scan(light, tracking, object), "{light:?} {tracking:?} {object:?} without HID");
                }
            }
            match xu.light(light) {
                Availability::NotImplemented(why) => assert!(why.contains("Wi-Fi") && why.contains("HID"), "{why}"),
                other => panic!("{light:?}: {other:?}"),
            }
        }
        // Full-field and Hybrid do not depend on the command route.
        for light in [LightSource::FullFieldHd, LightSource::HybridHd] {
            for object in [ObjectType::General, ObjectType::Dark] {
                assert_eq!(xu.can_scan(light, TrackingMode::Feature, object), hid.can_scan(light, TrackingMode::Feature, object), "{light:?}");
            }
        }
        assert!(xu.can_scan(LightSource::FullFieldHd, TrackingMode::Marker, ObjectType::General));
        // The media check follows: the laser streams are refused with that reason, the others open.
        for layout in [FrameLayout::JpegIrPair, FrameLayout::DotsAndLines] {
            assert_eq!(usb_refusal_for(layout, true), None, "{layout:?} with HID");
            assert_eq!(usb_refusal_for(layout, false).as_deref(), Some(NO_HID_REASON), "{layout:?} without HID");
        }
        for layout in [FrameLayout::DepthIrPair, FrameLayout::StripeSpeckle] {
            assert_eq!(usb_refusal_for(layout, false), None, "{layout:?} without HID");
        }
    }

    #[test]
    fn layouts_per_mode() {
        use crate::streams::layout_for;
        assert_eq!(layout_for(LightSource::CrossLines, TrackingMode::Color), Some(FrameLayout::DotsAndLines));
        assert_eq!(layout_for(LightSource::CrossLines, TrackingMode::Feature), Some(FrameLayout::DotsAndLines));
        assert_eq!(layout_for(LightSource::CrossLines, TrackingMode::Marker), Some(FrameLayout::JpegIrPair));
        assert_eq!(layout_for(LightSource::SingleLine, TrackingMode::GlobalMarker), Some(FrameLayout::JpegIrPair));
        assert_eq!(layout_for(LightSource::FullFieldHd, TrackingMode::GlobalMarker), Some(FrameLayout::DepthIrPair));
        assert_eq!(layout_for(LightSource::VcselRapid, TrackingMode::Color), Some(FrameLayout::IrSlotPairs));
        assert_eq!(layout_for(LightSource::HybridHd, TrackingMode::Feature), Some(FrameLayout::StripeSpeckle));
        assert_eq!(layout_for(LightSource::Turntable, TrackingMode::Feature), None);
    }
}
