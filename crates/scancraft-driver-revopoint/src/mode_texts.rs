//! The POP 4's explanation texts for the Scan Setup dialog, derived from [`ModeSupport`] (which
//! trackers a scan mode runs with, which scan modes an object preset runs with) plus the measured
//! facts of `docs/architecture/scan-modes.md`.
//!
//! The texts are plain: no firmware or protocol words, "pass" and not "scan" for a pass. A text
//! never promises more than the document in its [`ModeText::source`] measured
//! (`docs/design/scan-setup/requirements.md` R28): "Handheld untested" says so on every mode that
//! only ran on a static scene or a turntable.

use scancraft_driver::{BadgeKind, LightSource, ModeBadge, ModeInfo, ModeSupport, ModeText, ObjectType, RecommendedSetup, TrackingMode};

/// The depth window VCSEL Rapid works in: what the pipeline applies
/// (`scancraft_pipeline::VCSEL_RANGE_MM`; the app has a test that the two agree). Revo Scan's
/// table lists up to 800 mm.
pub const VCSEL_WINDOW_MM: (u32, u32) = (200, 600);
/// The window the POP 4 uses for the laser lines (`0x707 200 350` at start,
/// `streams/laser.rs`).
pub const LASER_WINDOW_MM: (u32, u32) = (200, 350);

const MODES_DOC: &str = "docs/architecture/scan-modes.md";
const MODES_PROTOCOL: &str = "docs/protocol/modes.md";

fn join_or(labels: &[&str]) -> String {
    match labels {
        [] => String::new(),
        [one] => one.to_string(),
        [rest @ .., last] => format!("{} or {last}", rest.join(", ")),
    }
}

/// The tracking modes `light` has any combination with, in ScanCraft's order.
fn trackers_of(m: &ModeSupport, light: LightSource) -> Vec<TrackingMode> {
    TrackingMode::ALL.iter().copied().filter(|&t| ObjectType::ALL.iter().any(|&o| m.is_valid_combination(light, t, o))).collect()
}

/// The scan modes `object` has any combination with, in Revo Scan's order.
fn lights_of(m: &ModeSupport, object: ObjectType) -> Vec<LightSource> {
    LightSource::ALL.iter().copied().filter(|&l| TrackingMode::ALL.iter().any(|&t| m.is_valid_combination(l, t, object))).collect()
}

/// "Needs Marker, Global Marker or Color tracking" when the scan mode is not offered with
/// Feature tracking, else empty (every tracker is possible).
fn tracking_need(m: &ModeSupport, light: LightSource) -> String {
    let trackers = trackers_of(m, light);
    if trackers.is_empty() || trackers.contains(&TrackingMode::Feature) {
        return String::new();
    }
    let labels: Vec<&str> = trackers.iter().map(|t| t.label()).collect();
    format!("{} tracking", join_or(&labels))
}

fn badge_untested() -> Option<ModeBadge> {
    Some(ModeBadge::new("Handheld untested", BadgeKind::Caution))
}

/// Texts for everything `m` offers.
pub fn describe(m: &ModeSupport) -> ModeInfo {
    use LightSource::*;
    let light = |l: LightSource, t: ModeText| (l, t);

    let full_field_range = crate::modes::full_field_preset(ObjectType::General).map(|p| p.z_range_mm).unwrap_or((250, 500));
    let laser_need = |l: LightSource| {
        let tracking = tracking_need(m, l);
        let markers = "Marker stickers on or around the object, and a short calibration sweep over them when capturing starts";
        if tracking.is_empty() {
            markers.to_string()
        } else {
            format!("{tracking}. {markers}")
        }
    };
    // Cross Lines runs Feature and Color on the dot pattern without stickers, and Marker /
    // Global Marker with them: the derived rule (a light with Feature demands no tracker) does
    // not fit it, so its text says what each tracker needs.
    let cross_need = "No stickers for Feature or Color tracking (Feature needs a part with clear shape). Marker tracking: marker stickers on or around the object. The laser planes are the scanner's stored ones; without them, scan once with Marker tracking over the markers first".to_string();

    let lights = vec![
        light(
            FullFieldHd,
            ModeText {
                use_for: "Everyday objects: the best all-round choice, finest structured-light detail.".into(),
                needs: "Nothing for Feature or Color tracking; marker stickers for Marker tracking.".into(),
                avoid_when: "Shiny metal and glass: use a laser-line mode.".into(),
                speed: "About 13 fps".into(),
                speed_level: 2,
                detail: "High".into(),
                detail_level: 3,
                distance_mm: Some(full_field_range),
                status: "Works end to end over Wi-Fi and USB. Scanned handheld with Marker tracking (USB, scanner version 5.3.99) and with Feature tracking (Wi-Fi, older scanner version 5.3.94).".into(),
                source: format!("{MODES_DOC} §2, §3"),
                ..Default::default()
            },
        ),
        light(
            VcselRapid,
            ModeText {
                use_for: "Longer range and dark or outdoor scenes. Not the faster mode.".into(),
                needs: "Nothing; Feature or Color tracking.".into(),
                avoid_when: "Fine detail; over USB (one new image per second); a turning object with the Dark preset (35 of 40 frames lost over Wi-Fi).".into(),
                speed: "About 10 fps".into(),
                speed_level: 2,
                detail: "Lower: the computer does the stereo matching".into(),
                detail_level: 2,
                distance_mm: Some(VCSEL_WINDOW_MM),
                distance_note: "Revo Scan lists up to 800 mm".into(),
                status: "Over Wi-Fi only. Static scenes tested; Dark on a turning object is poor; Outdoor not verified.".into(),
                source: format!("{MODES_DOC} §2, §3; {MODES_PROTOCOL} §5"),
                badge: badge_untested(),
                ..Default::default()
            },
        ),
        light(
            HybridHd,
            ModeText {
                use_for: "Full-field detail with more robustness on difficult surfaces.".into(),
                needs: "Nothing; Feature or Color tracking.".into(),
                avoid_when: "Speed matters; very fast sweeps.".into(),
                speed: "About 8-12 fps".into(),
                speed_level: 2,
                detail: "High".into(),
                detail_level: 3,
                distance_mm: Some(crate::streams::hybrid::WINDOW_MM),
                status: "Works over Wi-Fi (about 11-12 fps) and USB (about 10 fps) on static scenes. One handheld test over USB (2026-12-15) was not good; not retested. Face not verified.".into(),
                source: format!("{MODES_DOC} §2, §3"),
                badge: badge_untested(),
                ..Default::default()
            },
        ),
        light(
            CrossLines,
            ModeText {
                use_for: "Shiny metal and dark parts; faster coverage than a single line.".into(),
                needs: cross_need,
                avoid_when: "Deep holes and narrow grooves (the lines hide); Feature tracking on a round or flat part (the frames look alike and tracking slides).".into(),
                // The frame rate depends on the link and is being raised: no number.
                speed: "Fast; the frame rate depends on the link".into(),
                speed_level: 3,
                detail: "Medium".into(),
                detail_level: 2,
                distance_mm: Some(LASER_WINDOW_MM),
                status: "Works on static scenes and a rotating turntable. Feature tracking (no stickers, on the dot pattern) is tested on the simulator only. The line geometry was wrong until 2026-12-08 (fixed, live check open). Dark, Shiny and Outdoor not measured over USB.".into(),
                source: format!("{MODES_DOC} §3, §4; docs/reports/2026-12-27-cross-lines-feature.md"),
                badge: badge_untested(),
                ..Default::default()
            },
        ),
        light(
            SingleLine,
            ModeText {
                use_for: "Fine detail: deep holes, grooves and small features; slower, careful work.".into(),
                needs: laser_need(SingleLine),
                avoid_when: "Big smooth areas (one line covers little per frame); parts without markers.".into(),
                speed: "Slower coverage: one line".into(),
                speed_level: 1,
                distance_mm: Some(LASER_WINDOW_MM),
                status: "Works on static scenes and a rotating turntable. Dark, Shiny and Outdoor not measured over USB.".into(),
                source: format!("{MODES_DOC} §3, §4"),
                badge: badge_untested(),
                ..Default::default()
            },
        ),
        light(
            Turntable,
            ModeText {
                use_for: "A scan driven by the scanner's own Bluetooth turntable (not the manual Turntable under Motion, which only filters the table out).".into(),
                needs: "The Bluetooth turntable.".into(),
                status: "Not built yet; shown greyed.".into(),
                source: format!("{MODES_DOC} §4"),
                ..Default::default()
            },
        ),
    ];

    let tracking = vec![
        (
            TrackingMode::Feature,
            ModeText {
                use_for: "Objects with shape: figurines, tools, car parts, rocks. No preparation.".into(),
                needs: "Visible shape detail; move the scanner slowly.".into(),
                avoid_when: "Flat plates, plain cylinders and revolving bodies (the frames look alike and tracking slides); large smooth surfaces.".into(),
                status: "Full-field HD, VCSEL Rapid and Hybrid HD run on static scenes. Cross Lines with Feature (on the dot pattern, no stickers) is tested on the simulator only. Handheld: Full-field HD only on scanner version 5.3.94 (Wi-Fi); Hybrid HD once over USB (2026-12-15), not good, not retested. VCSEL Rapid handheld untested.".into(),
                source: format!("{MODES_DOC} §3; docs/reports/2026-12-27-cross-lines-feature.md"),
                badge: Some(ModeBadge::new("Start here", BadgeKind::Good)),
                ..Default::default()
            },
        ),
        (
            TrackingMode::Marker,
            ModeText {
                use_for: "Mechanical parts, flat plates, cubes, cylinders. Required for the laser lines.".into(),
                needs: "Round marker stickers on or around the object (on a mat or blocks if you cannot mark the part); a few always in view.".into(),
                avoid_when: "Parts you must not stick on and cannot stand on a marked mat; very small parts.".into(),
                status: "Works with Full-field HD (everyday objects only), Cross Lines and Single Line on static scenes and a rotating turntable. Full-field HD handheld (USB, scanner version 5.3.99); Cross Lines handheld in one six-pass scan; Single Line handheld untested.".into(),
                source: format!("{MODES_DOC} §3"),
                ..Default::default()
            },
        ),
        (
            TrackingMode::GlobalMarker,
            ModeText {
                use_for: "Large objects, or work over several sessions: the markers are scanned into a map first, the object is scanned against it.".into(),
                needs: "Marker stickers all around; two steps (a marker map, then the object), or build the map while capturing.".into(),
                avoid_when: "Small objects (use Marker); a changing marker layout.".into(),
                status: "Two-step map flow built 2026-12-09 and tested on the simulator only. Building the map while capturing is the only path verified on a scanner.".into(),
                source: "docs/reports/2026-12-09-global-marker-workflow.md; docs/STATUS.md".into(),
                badge: Some(ModeBadge::new("Simulator only", BadgeKind::Caution)),
                ..Default::default()
            },
        ),
        (
            TrackingMode::Color,
            ModeText {
                use_for: "Objects with clear patterns or colours (printed, painted, textured), where shape alone is not enough.".into(),
                needs: "The colour camera; a patterned surface and steady light.".into(),
                avoid_when: "Plain or one-colour objects; dark rooms.".into(),
                status: "Works on static scenes. Cross Lines with Color on a rotating turntable tracked the static desk, not the object. Hybrid HD with Color was tried handheld over USB (2026-12-15): tracking broke down, not retested. Other combinations with a moving scanner are untested.".into(),
                source: format!("{MODES_DOC} §3, §4"),
                badge: badge_untested(),
                ..Default::default()
            },
        ),
    ];

    let laser_lights = |o: ObjectType| {
        let labels: Vec<&str> = lights_of(m, o).iter().map(|l| l.label()).collect();
        join_or(&labels)
    };
    let objects = vec![
        (
            ObjectType::General,
            ModeText { title: "Everyday object".into(), use_for: "Matt surfaces (the default).".into(), source: format!("{MODES_PROTOCOL} §5"), ..Default::default() },
        ),
        (
            ObjectType::Dark,
            ModeText {
                title: "Dark / black".into(),
                use_for: "Black or very dark surfaces: longer exposure, more gain.".into(),
                avoid_when: "Slower than Everyday object.".into(),
                status: "Measured over Wi-Fi in Full-field HD; the laser modes' Dark preset is not measured over USB.".into(),
                source: format!("{MODES_DOC} §3"),
                ..Default::default()
            },
        ),
        (
            ObjectType::Reflective,
            ModeText {
                title: "Shiny / metal".into(),
                use_for: "Shiny and metallic surfaces.".into(),
                needs: format!("The blue laser lines ({}).", laser_lights(ObjectType::Reflective)),
                status: "Not measured on the scanner yet: the laser modes' presets are untested over USB.".into(),
                source: format!("{MODES_DOC} §3; {MODES_PROTOCOL} §5"),
                ..Default::default()
            },
        ),
        (
            ObjectType::Face,
            ModeText {
                title: "Face".into(),
                use_for: "A person's face: skin settings.".into(),
                needs: format!("{}.", laser_lights(ObjectType::Face)),
                status: "Not verified on any mode.".into(),
                source: format!("{MODES_DOC} §3"),
                badge: Some(ModeBadge::new("Unverified", BadgeKind::Caution)),
                ..Default::default()
            },
        ),
        (
            ObjectType::Outdoor,
            ModeText {
                title: "Outdoor".into(),
                use_for: "Scanning in daylight.".into(),
                needs: format!("{}.", laser_lights(ObjectType::Outdoor)),
                status: "Not verified on any mode.".into(),
                source: format!("{MODES_DOC} §3"),
                badge: Some(ModeBadge::new("Unverified", BadgeKind::Caution)),
                ..Default::default()
            },
        ),
    ];

    ModeInfo {
        lights,
        tracking,
        objects,
        recommended: Some(RecommendedSetup {
            light: FullFieldHd,
            tracking: TrackingMode::Feature,
            object: ObjectType::General,
            why: "The best all-round choice for shaped objects; no marker stickers needed.".into(),
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::modes::{pop4_modes, pop4_modes_usb};

    /// Words a plain description must not use (requirements R26).
    const BANNED: &[&str] = &["fmt", "DSP", "firmware", "CGI", "register"];

    fn texts(info: &ModeInfo) -> Vec<(&'static str, String, &ModeText)> {
        let mut v = Vec::new();
        for (l, t) in &info.lights {
            v.push(("light", l.label().to_string(), t));
        }
        for (k, t) in &info.tracking {
            v.push(("tracking", k.label().to_string(), t));
        }
        for (o, t) in &info.objects {
            v.push(("object", o.label().to_string(), t));
        }
        v
    }

    #[test]
    fn every_option_the_pop4_offers_has_a_text() {
        let m = pop4_modes();
        let info = &m.info;
        for (l, a) in &m.light_sources {
            if a.is_available() || matches!(a, scancraft_driver::Availability::NotImplemented(_)) {
                assert!(info.light(*l).is_some_and(|t| !t.use_for.is_empty()), "{l:?}");
            }
        }
        for (t, a) in &m.tracking_modes {
            if !matches!(a, scancraft_driver::Availability::Unsupported) {
                assert!(info.tracking(*t).is_some_and(|x| !x.use_for.is_empty() && !x.needs.is_empty()), "{t:?}");
            }
        }
        for (o, a) in &m.object_types {
            if !matches!(a, scancraft_driver::Availability::Unsupported) {
                let t = info.object(*o).unwrap_or_else(|| panic!("{o:?}"));
                assert!(!t.use_for.is_empty() && !t.title.is_empty(), "{o:?}");
            }
        }
        assert!(info.recommended.is_some());
        let r = info.recommended.as_ref().unwrap();
        assert!(m.can_scan(r.light, r.tracking, r.object), "the recommended start must be startable");
    }

    #[test]
    fn the_usb_table_carries_the_same_texts() {
        assert_eq!(pop4_modes_usb().info, pop4_modes().info);
    }

    #[test]
    fn needs_are_derived_from_the_combination_table() {
        let info = pop4_modes().info;
        let cross = info.light(LightSource::CrossLines).unwrap();
        // Cross Lines runs Feature and Color without stickers, so its text says so per tracker.
        assert!(cross.needs.starts_with("No stickers for Feature or Color tracking"), "{}", cross.needs);
        assert!(cross.needs.contains("Marker tracking: marker stickers"), "{}", cross.needs);
        let single = info.light(LightSource::SingleLine).unwrap();
        assert!(single.needs.starts_with("Marker or Global Marker tracking."), "{}", single.needs);
        // Full-field is offered with Feature tracking: no tracker is demanded.
        assert!(!info.light(LightSource::FullFieldHd).unwrap().needs.contains("needs"));
        let shiny = info.object(ObjectType::Reflective).unwrap();
        assert!(shiny.needs.contains("Cross Lines or Single Line"), "{}", shiny.needs);
        let outdoor = info.object(ObjectType::Outdoor).unwrap();
        assert!(outdoor.needs.contains("VCSEL Rapid") && outdoor.needs.contains("Cross Lines"), "{}", outdoor.needs);
    }

    /// R28: a text that states a status or a number has a source in the repository's documents,
    /// the source file exists, and no text uses a protocol word.
    #[test]
    fn every_claim_names_a_source_and_no_text_uses_a_protocol_word() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let info = pop4_modes().info;
        for (kind, name, t) in texts(&info) {
            let claims = !t.status.is_empty() || !t.speed.is_empty() || t.distance_mm.is_some() || !t.detail.is_empty();
            if claims {
                assert!(!t.source.is_empty(), "{kind} {name}: a claim without a source");
                for doc in t.source.split(';') {
                    let file = doc.trim().split(" §").next().unwrap().trim();
                    assert!(root.join(file).is_file(), "{kind} {name}: source {file} does not exist");
                }
            }
            for text in [&t.use_for, &t.needs, &t.avoid_when, &t.speed, &t.detail, &t.status, &t.distance_note] {
                for w in BANNED {
                    assert!(!text.contains(w), "{kind} {name}: banned word {w:?} in {text:?}");
                }
            }
        }
    }

    #[test]
    fn no_laser_text_prints_a_frame_rate_and_untested_modes_say_so() {
        let info = pop4_modes().info;
        for l in [LightSource::CrossLines, LightSource::SingleLine] {
            let t = info.light(l).unwrap();
            assert!(!t.speed.contains("fps") && !t.status.contains("fps"), "{l:?}: {t:?}");
            assert_eq!(t.badge.as_ref().map(|b| b.text.as_str()), Some("Handheld untested"));
        }
        // Full-field HD is the mode that was scanned handheld first.
        assert!(info.light(LightSource::FullFieldHd).unwrap().badge.is_none());
        assert_eq!(info.tracking(TrackingMode::GlobalMarker).unwrap().badge.as_ref().unwrap().text, "Simulator only");
    }

    #[test]
    fn distances_are_the_windows_the_driver_uses() {
        let info = pop4_modes().info;
        assert_eq!(info.light(LightSource::FullFieldHd).unwrap().distance_mm, Some((250, 500)));
        assert_eq!(info.light(LightSource::VcselRapid).unwrap().distance_mm, Some(VCSEL_WINDOW_MM));
        assert_eq!(info.light(LightSource::CrossLines).unwrap().distance_mm, Some(LASER_WINDOW_MM));
    }
}
