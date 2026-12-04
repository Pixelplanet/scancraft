//! POP 4 mode matrix and per-object device presets, from Revo Scan 6's `deviceScanParam.json`
//! (model `0E1`) and its logged command sequences. See `docs/protocol/modes.md`.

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
            // With Full-field HD (the only implemented light source they combine with).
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

/// [`pop4_modes`] as far as the USB link carries it: Full-field HD (Y16 640x1024) and Hybrid HD
/// (Y16 640x2560, measured with the General preset), with the tracking modes they have over Wi-Fi
/// except Color: the colour camera sent no frames over USB so far (`SCANCRAFT_USB_COLOR` only
/// tries it for texture). VCSEL (~2 fps) and the laser lines (the scanner restarted) wait
/// (`docs/protocol/captures/2026-12-04-usb-modes.md`).
pub fn pop4_modes_usb() -> ModeSupport {
    let over_wifi = || Availability::NotImplemented("Not over USB yet: connect over Wi-Fi".to_string());
    let mut m = pop4_modes();
    for (light, availability) in &mut m.light_sources {
        // Full-field HD and Hybrid HD stream over USB (2026-12-03/04); VCSEL delivers ~2 fps and
        // another layout, the laser lines reset the scanner after a few seconds (capture note
        // 2026-12-04).
        if !matches!(light, LightSource::FullFieldHd | LightSource::HybridHd) && availability.is_available() {
            *availability = over_wifi();
        }
    }
    for (tracking, availability) in &mut m.tracking_modes {
        if *tracking == TrackingMode::Color {
            *availability = over_wifi();
        }
    }
    m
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
    fn over_usb_only_full_field_without_colour_is_offered() {
        let m = pop4_modes_usb();
        for object in [ObjectType::General, ObjectType::Dark, ObjectType::Face] {
            assert!(m.can_scan(LightSource::FullFieldHd, TrackingMode::Feature, object));
            assert!(!m.can_scan(LightSource::FullFieldHd, TrackingMode::Color, object));
            assert!(!m.can_scan(LightSource::VcselRapid, TrackingMode::Feature, object));
            assert!(m.can_scan(LightSource::HybridHd, TrackingMode::Feature, object) == pop4_modes().can_scan(LightSource::HybridHd, TrackingMode::Feature, object));
            assert!(!m.can_scan(LightSource::HybridHd, TrackingMode::Color, object));
        }
        assert!(m.can_scan(LightSource::FullFieldHd, TrackingMode::Marker, ObjectType::General));
        assert!(!m.can_scan(LightSource::CrossLines, TrackingMode::Marker, ObjectType::General));
        // Unsupported stays unsupported (hidden), not "not over USB yet".
        assert_eq!(m.light(LightSource::ParallelLines), Availability::Unsupported);
    }
}
