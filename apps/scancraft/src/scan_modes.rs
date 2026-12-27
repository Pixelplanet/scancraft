//! Scan mode, tracking mode and object type as the Scan Setup offers them: which options a
//! device shows, which it can use now, why the others cannot be picked, the one change that would
//! fix that, and how a change of one choice moves the other two (`docs/protocol/modes.md`,
//! `docs/design/scan-setup/requirements.md` R1-R3).
//!
//! The texts of the options come from the driver (`ModeSupport::info`); this module keeps only
//! the generic wording for ScanCraft's own four trackers, used when a driver describes none.

use scancraft_driver::{Availability, LightSource, ModeSupport, ObjectType, ScanConfig, TrackingMode, TurntableMode};

/// One option as the settings show it.
#[derive(Clone, Debug, PartialEq)]
pub struct OptionState<T> {
    pub value: T,
    /// The name on its tile: the driver's title for a preset, else the enum's label.
    pub label: String,
    /// `Some(reason)` when it cannot be picked now.
    pub disabled: Option<String>,
    /// The change that makes it pickable ("Switch tracking to Marker"), when there is one. Picking
    /// the option does exactly that (`reconcile_after_change`).
    pub fix: Option<String>,
}

impl<T> OptionState<T> {
    pub fn enabled(&self) -> bool {
        self.disabled.is_none()
    }
}

/// Light sources in Revo Scan's order.
pub const LIGHTS: [LightSource; 7] = [
    LightSource::FullFieldHd,
    LightSource::VcselRapid,
    LightSource::HybridHd,
    LightSource::CrossLines,
    LightSource::SingleLine,
    LightSource::Turntable,
    LightSource::ParallelLines,
];

/// Tracking modes in Revo Scan's order.
pub const TRACKING: [TrackingMode; 4] = [TrackingMode::Feature, TrackingMode::Marker, TrackingMode::GlobalMarker, TrackingMode::Color];

/// Object types in Revo Scan's order.
pub const OBJECTS: [ObjectType; 9] = [
    ObjectType::General,
    ObjectType::Dark,
    ObjectType::Reflective,
    ObjectType::Face,
    ObjectType::Outdoor,
    ObjectType::Head,
    ObjectType::Body,
    ObjectType::BodyLarge,
    ObjectType::Large,
];

fn join_or(labels: &[&str]) -> String {
    match labels {
        [] => String::new(),
        [one] => one.to_string(),
        [rest @ .., last] => format!("{} or {last}", rest.join(", ")),
    }
}

/// The current choice of the three settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Choice {
    pub light: LightSource,
    pub tracking: TrackingMode,
    pub object: ObjectType,
}

/// Which of the three the user changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Field {
    Tracking,
    Light,
    Object,
}

impl Field {
    /// The row's name in the dialog.
    pub fn label(self) -> &'static str {
        match self {
            Field::Tracking => "Tracking",
            Field::Light => "Scan mode",
            Field::Object => "Object",
        }
    }
}

/// The name of a scan mode as a tile shows it.
pub fn light_name(l: LightSource) -> String {
    l.label().to_string()
}

/// The name of an object preset as a tile shows it: the driver's title ("Everyday object"), else
/// the label.
pub fn object_name(modes: Option<&ModeSupport>, o: ObjectType) -> String {
    modes.map(|m| m.info.object_title(o)).unwrap_or_else(|| o.label().to_string())
}

/// What a choice calls the value of `field`.
pub fn value_name(modes: Option<&ModeSupport>, c: Choice, field: Field) -> String {
    match field {
        Field::Tracking => c.tracking.label().to_string(),
        Field::Light => light_name(c.light),
        Field::Object => object_name(modes, c.object),
    }
}

/// The states of every option of the device (`None` when no scanner is connected: every option
/// is shown and none is judged).
pub struct Options {
    pub lights: Vec<OptionState<LightSource>>,
    pub tracking: Vec<OptionState<TrackingMode>>,
    pub objects: Vec<OptionState<ObjectType>>,
}

/// The states of the options for the choice `c`, in the order of the dialog's rows: tracking
/// first (only its availability is judged: picking one moves the other two when they do not
/// fit), then the scan modes that fit the tracking, then the presets that fit both.
#[cfg(test)]
pub fn options(modes: Option<&ModeSupport>, c: Choice) -> Options {
    let Some(m) = modes else {
        return Options {
            lights: LIGHTS.iter().map(|&value| OptionState { value, label: value.label().to_string(), disabled: None, fix: None }).collect(),
            tracking: TRACKING.iter().map(|&value| OptionState { value, label: value.label().to_string(), disabled: None, fix: None }).collect(),
            objects: OBJECTS.iter().map(|&value| OptionState { value, label: value.label().to_string(), disabled: None, fix: None }).collect(),
        };
    };
    let state = |availability: Availability| -> Option<Option<String>> {
        match availability {
            Availability::Unsupported => None,
            Availability::NotImplemented(why) => Some(Some(format!("Not available yet: {why}"))),
            Availability::Available => Some(None),
        }
    };
    // The one change that makes a tile pickable: what picking it would move.
    let fix = |field: Field, c2: Choice| -> Option<String> {
        let r = reconcile_after_change(m, c2, field);
        // Only a change that keeps the picked value: when nothing scans with it (a laser mode held
        // back on this link) there is no fix, only the reason.
        let kept = match field {
            Field::Light => r.choice.light == c2.light,
            Field::Tracking => r.choice.tracking == c2.tracking,
            Field::Object => r.choice.object == c2.object,
        };
        (kept && r.choice != c2 && m.can_scan(r.choice.light, r.choice.tracking, r.choice.object)).then(|| fix_label(Some(m), c, r.choice, field))
    };
    let lights = LIGHTS
        .iter()
        .filter_map(|&value| {
            let availability = state(m.light(value))?;
            let offered = availability.is_none();
            let disabled = availability.or_else(|| {
                let fits = OBJECTS.iter().any(|&o| m.can_scan(value, c.tracking, o));
                (!fits).then(|| {
                    let tracks: Vec<&str> = TRACKING.iter().filter(|&&t| OBJECTS.iter().any(|&o| m.is_valid_combination(value, t, o))).map(|t| t.label()).collect();
                    if tracks.is_empty() {
                        format!("{} is not offered here", value.label())
                    } else {
                        format!("{} needs {} tracking", value.label(), join_or(&tracks))
                    }
                })
            });
            let fix = (offered && disabled.is_some()).then(|| fix(Field::Light, Choice { light: value, ..c })).flatten();
            Some(OptionState { value, label: value.label().to_string(), disabled, fix })
        })
        .collect();
    let tracking = TRACKING
        .iter()
        .filter_map(|&value| {
            let disabled = state(m.tracking(value))?.or_else(|| {
                let fits = LIGHTS.iter().any(|&l| OBJECTS.iter().any(|&o| m.is_valid_combination(l, value, o)));
                (!fits).then(|| format!("{} tracking is not offered by this scanner", value.label()))
            });
            Some(OptionState { value, label: value.label().to_string(), disabled, fix: None })
        })
        .collect();
    let objects = OBJECTS
        .iter()
        .filter_map(|&value| {
            let availability = state(m.object(value))?;
            let offered = availability.is_none();
            let disabled = availability.or_else(|| {
                (!m.is_valid_combination(c.light, c.tracking, value)).then(|| {
                    let offered: Vec<LightSource> = LIGHTS.iter().copied().filter(|&l| TRACKING.iter().any(|&t| m.is_valid_combination(l, t, value))).collect();
                    let name = object_name(Some(m), value);
                    if offered.is_empty() {
                        format!("{name} is not offered by this scanner")
                    } else if offered.contains(&c.light) {
                        // The scan mode has it, the tracking does not.
                        let tracks: Vec<&str> = TRACKING.iter().filter(|&&t| m.is_valid_combination(c.light, t, value)).map(|t| t.label()).collect();
                        format!("Needs {} tracking with {}", join_or(&tracks), c.light.label())
                    } else {
                        let labels: Vec<&str> = offered.iter().map(|l| l.label()).collect();
                        format!("Needs {}", join_or(&labels))
                    }
                })
            });
            let fix = (offered && disabled.is_some()).then(|| fix(Field::Object, Choice { object: value, ..c })).flatten();
            Some(OptionState { value, label: object_name(Some(m), value), disabled, fix })
        })
        .collect();
    Options { lights, tracking, objects }
}

/// Scan-mode-first option states for the redesigned Scan Setup dialog:
/// - **Scan mode** (`lights`): judged by availability only (every available light source is
///   clickable; link-blocked or unbuilt modes carry their reason and `fix: None`).
/// - **Tracking** (`tracking`): fixed set of offered trackers; any tracker that does not fit
///   `c.light` stays visible and dimmed with a short reason and a `fix` that reconciles to a
///   fitting scan mode.
/// - **What you scan** (`objects`): fixed set of offered presets; any preset that does not fit
///   `(c.light, c.tracking)` stays visible and dimmed with its derived reason and `fix`.
pub fn options_scan_first(modes: Option<&ModeSupport>, c: Choice) -> Options {
    let Some(m) = modes else {
        return Options {
            lights: LIGHTS.iter().map(|&value| OptionState { value, label: value.label().to_string(), disabled: None, fix: None }).collect(),
            tracking: TRACKING.iter().map(|&value| OptionState { value, label: value.label().to_string(), disabled: None, fix: None }).collect(),
            objects: OBJECTS.iter().map(|&value| OptionState { value, label: value.label().to_string(), disabled: None, fix: None }).collect(),
        };
    };
    let state = |availability: Availability| -> Option<Option<String>> {
        match availability {
            Availability::Unsupported => None,
            Availability::NotImplemented(why) => Some(Some(format!("Not available yet: {why}"))),
            Availability::Available => Some(None),
        }
    };
    let fix = |field: Field, c2: Choice| -> Option<String> {
        let r = reconcile_after_change(m, c2, field);
        let kept = match field {
            Field::Light => r.choice.light == c2.light,
            Field::Tracking => r.choice.tracking == c2.tracking,
            Field::Object => r.choice.object == c2.object,
        };
        (kept && r.choice != c2 && m.can_scan(r.choice.light, r.choice.tracking, r.choice.object)).then(|| fix_label(Some(m), c, r.choice, field))
    };
    let lights = LIGHTS
        .iter()
        .filter_map(|&value| {
            let availability = state(m.light(value))?;
            let disabled = availability.or_else(|| {
                let any_valid = TRACKING.iter().any(|&t| OBJECTS.iter().any(|&o| m.can_scan(value, t, o)));
                (!any_valid).then(|| format!("{} is not offered here", value.label()))
            });
            Some(OptionState { value, label: value.label().to_string(), disabled, fix: None })
        })
        .collect();
    let tracking = TRACKING
        .iter()
        .filter_map(|&value| {
            let availability = state(m.tracking(value))?;
            let offered = availability.is_none();
            let disabled = availability.or_else(|| {
                let fits = OBJECTS.iter().any(|&o| m.can_scan(c.light, value, o));
                (!fits).then(|| {
                    let any_light = LIGHTS.iter().any(|&l| OBJECTS.iter().any(|&o| m.can_scan(l, value, o)));
                    if !any_light {
                        format!("{} tracking is not offered by this scanner", value.label())
                    } else {
                        format!("Not with {}", c.light.label())
                    }
                })
            });
            let fix = (offered && disabled.is_some()).then(|| fix(Field::Tracking, Choice { tracking: value, ..c })).flatten();
            Some(OptionState { value, label: value.label().to_string(), disabled, fix })
        })
        .collect();
    let objects = OBJECTS
        .iter()
        .filter_map(|&value| {
            let availability = state(m.object(value))?;
            let offered = availability.is_none();
            let disabled = availability.or_else(|| {
                (!m.is_valid_combination(c.light, c.tracking, value)).then(|| {
                    let offered_lights: Vec<LightSource> = LIGHTS.iter().copied().filter(|&l| TRACKING.iter().any(|&t| m.is_valid_combination(l, t, value))).collect();
                    let name = object_name(Some(m), value);
                    if offered_lights.is_empty() {
                        format!("{name} is not offered by this scanner")
                    } else if offered_lights.contains(&c.light) {
                        let tracks: Vec<&str> = TRACKING.iter().filter(|&&t| m.is_valid_combination(c.light, t, value)).map(|t| t.label()).collect();
                        format!("Needs {} tracking with {}", join_or(&tracks), c.light.label())
                    } else {
                        let labels: Vec<&str> = offered_lights.iter().map(|l| l.label()).collect();
                        format!("Needs {}", join_or(&labels))
                    }
                })
            });
            let fix = (offered && disabled.is_some()).then(|| fix(Field::Object, Choice { object: value, ..c })).flatten();
            Some(OptionState { value, label: object_name(Some(m), value), disabled, fix })
        })
        .collect();
    Options { lights, tracking, objects }
}

/// "Switch tracking to Marker" / "Switch scan mode to Cross Lines and tracking to Marker": what
/// moving from `from` to `to` changes besides the field the user picked.
fn fix_label(m: Option<&ModeSupport>, from: Choice, to: Choice, picked: Field) -> String {
    let mut parts = Vec::new();
    for field in [Field::Light, Field::Tracking, Field::Object] {
        if field != picked && value_name(m, from, field) != value_name(m, to, field) {
            let what = match field {
                Field::Light => "scan mode",
                Field::Tracking => "tracking",
                Field::Object => "preset",
            };
            parts.push(format!("{what} to {}", value_name(m, to, field)));
        }
    }
    if parts.is_empty() {
        return "Switch".to_string();
    }
    format!("Switch {}", parts.join(" and "))
}

/// The first combination the device can scan with, preferring the current choice's parts.
pub fn reconcile(m: &ModeSupport, c: Choice) -> Choice {
    if m.can_scan(c.light, c.tracking, c.object) {
        return c;
    }
    let mut best: Option<(usize, Choice)> = None;
    for &light in &LIGHTS {
        for &tracking in &TRACKING {
            for &object in &OBJECTS {
                if !m.can_scan(light, tracking, object) {
                    continue;
                }
                // Keep as much of the current choice as possible.
                let kept = (light == c.light) as usize + (tracking == c.tracking) as usize + (object == c.object) as usize;
                if best.is_none_or(|(k, _)| kept > k) {
                    best = Some((kept, Choice { light, tracking, object }));
                }
            }
        }
    }
    best.map(|(_, c)| c).unwrap_or(c)
}

/// What a change did to the other choices.
#[derive(Clone, Debug, PartialEq)]
pub struct Reconciled {
    pub choice: Choice,
    /// One line when the change moved other fields ("Object changed to Everyday object: ...").
    pub notice: Option<String>,
}

/// `c` has just had `changed` set by the user: the nearest combination the device can scan.
/// Keep the field the user just changed; keep as many of the other two as possible; among ties
/// keep the tracking, then the scan mode, and move the object first; then the list order of
/// Revo Scan's table. Pitch, motion and the extras are not part of the choice and never move.
///
/// One exception (review F2, 2026-12-27): Cross Lines + Feature is picked on the tracking
/// dropdown, not carried over. When a light or object change lands on Cross Lines with Feature
/// tracking, the established laser workflow — Marker, stickers — is chosen instead, and the
/// notice says the tracking moved. Color is kept as before; Feature stays one click away on the
/// tracking dropdown.
pub fn reconcile_after_change(m: &ModeSupport, c: Choice, changed: Field) -> Reconciled {
    let feature_carried_to_cross = changed == Field::Light && c.light == LightSource::CrossLines && c.tracking == TrackingMode::Feature;
    if !feature_carried_to_cross && m.can_scan(c.light, c.tracking, c.object) {
        return Reconciled { choice: c, notice: None };
    }
    let mut best: Option<((usize, bool, bool), Choice)> = None;
    for &light in &LIGHTS {
        for &tracking in &TRACKING {
            for &object in &OBJECTS {
                let candidate = Choice { light, tracking, object };
                let keeps_changed = match changed {
                    Field::Light => light == c.light,
                    Field::Tracking => tracking == c.tracking,
                    Field::Object => object == c.object,
                };
                if !keeps_changed || !m.can_scan(light, tracking, object) {
                    continue;
                }
                // Feature tracking is not carried onto Cross Lines by a change the user made
                // elsewhere (review F2, 2026-12-27); picked on the tracking dropdown it stays.
                if changed != Field::Tracking && c.tracking == TrackingMode::Feature && light == LightSource::CrossLines && tracking == TrackingMode::Feature {
                    continue;
                }
                let (kl, kt, ko) = (light == c.light, tracking == c.tracking, object == c.object);
                let kept = match changed {
                    Field::Light => kt as usize + ko as usize,
                    Field::Tracking => kl as usize + ko as usize,
                    Field::Object => kl as usize + kt as usize,
                };
                let key = (kept, kt, kl);
                if best.is_none_or(|(k, _)| key > k) {
                    best = Some((key, candidate));
                }
            }
        }
    }
    let Some((_, to)) = best else {
        // Nothing scans with the changed value (it is not startable on this scanner): the
        // nearest scannable combination of all, so the choice never stays unscannable.
        let to = reconcile(m, c);
        return Reconciled { choice: to, notice: (to != c).then(|| format!("Setup changed to {}.", summary_of_choice(Some(m), to))) };
    };
    let mut moved = Vec::new();
    let mut old = Vec::new();
    for field in [Field::Light, Field::Tracking, Field::Object] {
        if field != changed && value_name(Some(m), c, field) != value_name(Some(m), to, field) {
            let what = if moved.is_empty() { format!("{} changed", field.label()) } else { field.label().to_lowercase() };
            moved.push(format!("{what} to {}", value_name(Some(m), to, field)));
            old.push(match field {
                Field::Tracking => format!("{} tracking", value_name(Some(m), c, field)),
                _ => value_name(Some(m), c, field),
            });
        }
    }
    let notice = (!moved.is_empty()).then(|| {
        let picked = match changed {
            Field::Tracking => format!("{} tracking", value_name(Some(m), c, changed)),
            _ => value_name(Some(m), c, changed),
        };
        format!("{}: {picked} does not go with {}.", moved.join(" and "), old.join(" and "))
    });
    Reconciled { choice: to, notice }
}

fn summary_of_choice(m: Option<&ModeSupport>, c: Choice) -> String {
    format!("{} · {} tracking · {}", light_name(c.light), c.tracking.label(), object_name(m, c.object))
}

/// The one-line summary of a setup (R6): "Cross Lines · Marker tracking · Dark / black · 0.3 mm ·
/// handheld · colour". Also the text of a pass's tooltip (R19).
pub fn summary(config: &ScanConfig, modes: Option<&ModeSupport>, colour: bool) -> String {
    let motion = match config.turntable_mode {
        TurntableMode::Auto => "auto motion",
        TurntableMode::HandheldFreeform => "handheld",
        TurntableMode::TurntableContinuous => "turntable (continuous)",
        TurntableMode::TurntableStep => "turntable (step)",
    };
    let c = Choice { light: config.light, tracking: config.tracking, object: config.object };
    let mut s = format!("{} · {:.1} mm · {motion}", summary_of_choice(modes, c), config.accuracy.point_pitch_mm());
    if colour {
        s.push_str(" · colour");
    }
    s
}

/// The generic wording for ScanCraft's own trackers, used where the driver gives no text of its
/// own (`modes.md` section 3): what the tracker is, not what a scanner makes of it.
pub fn tracking_generic(t: TrackingMode) -> &'static str {
    match t {
        TrackingMode::Feature => "Joins frames by the shape of the surface.",
        TrackingMode::Marker => "Joins frames by round marker stickers on or around the object.",
        TrackingMode::GlobalMarker => "Tracks against a marker map, so passes share one frame.",
        TrackingMode::Color => "Joins frames by surface colour and pattern.",
    }
}

/// The camera settings a preset starts from: exposure (µs), gain, depth window (mm). Known for
/// the POP 4's Full-field HD presets (Revo's table, mirrored by the driver).
pub fn preset(light: LightSource, object: ObjectType) -> Option<(u32, u8, (f32, f32))> {
    if light != LightSource::FullFieldHd {
        return None;
    }
    scancraft_driver_revopoint::modes::full_field_preset(object).map(|p| (p.exposure_us, p.gain, (p.z_range_mm.0 as f32, p.z_range_mm.1 as f32)))
}

/// The laser exposure (µs) a laser-line preset starts from, where it is known (the POP 4's line
/// presets, mirrored from the driver): what the Camera View shows until the user changes it.
pub fn laser_exposure_preset(light: LightSource, object: ObjectType) -> Option<u32> {
    use scancraft_driver_revopoint::streams::laser::{laser_preset, LinePattern};
    let pattern = match light {
        LightSource::CrossLines => LinePattern::Cross,
        LightSource::SingleLine => LinePattern::Single,
        _ => return None,
    };
    laser_preset(pattern, object).map(|p| p.laser_exposure_us)
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_driver_revopoint::modes::pop4_modes;

    fn find<T: PartialEq + Copy>(list: &[OptionState<T>], v: T) -> Option<&OptionState<T>> {
        list.iter().find(|o| o.value == v)
    }

    #[test]
    fn pop4_hides_unsupported_and_explains_the_rest() {
        let m = pop4_modes();
        let c = Choice { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, object: ObjectType::General };
        let o = options(Some(&m), c);
        assert!(find(&o.lights, LightSource::ParallelLines).is_none(), "unsupported light hidden");
        assert!(find(&o.objects, ObjectType::Head).is_none(), "unsupported object hidden");
        assert!(find(&o.lights, LightSource::FullFieldHd).unwrap().enabled());
        // Hybrid HD works on firmware v5.3.99 (2026-11-10); the turntable is not built yet.
        assert!(find(&o.lights, LightSource::HybridHd).unwrap().enabled());
        let turntable = find(&o.lights, LightSource::Turntable).unwrap();
        assert!(turntable.disabled.as_ref().unwrap().starts_with("Not available yet"), "{:?}", turntable.disabled);
        assert!(find(&o.objects, ObjectType::Dark).unwrap().enabled());
        assert!(find(&o.tracking, TrackingMode::Color).unwrap().enabled());
        assert!(find(&o.tracking, TrackingMode::Marker).unwrap().enabled());
        // Revo's order.
        let labels: Vec<_> = o.lights.iter().map(|l| l.label.as_str()).collect();
        assert_eq!(labels, ["Full-field HD", "VCSEL Rapid", "Hybrid HD", "Cross Lines", "Single Line", "Auto Turntable"]);
        // The presets carry the driver's names.
        let objects: Vec<_> = o.objects.iter().map(|l| l.label.as_str()).collect();
        assert_eq!(objects, ["Everyday object", "Dark / black", "Shiny / metal", "Face", "Outdoor"]);
    }

    #[test]
    fn invalid_combinations_get_a_hint() {
        // Every option implemented, so only the combination table decides.
        let mut m = pop4_modes();
        for (_, a) in m.light_sources.iter_mut().chain([]) {
            if !matches!(a, Availability::Unsupported) {
                *a = Availability::Available;
            }
        }
        for (_, a) in m.tracking_modes.iter_mut() {
            *a = Availability::Available;
        }
        let c = Choice { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, object: ObjectType::General };
        let o = options(Some(&m), c);
        // Cross Lines runs with Feature now (on the dot pattern, no stickers); Single Line still
        // needs the markers.
        assert!(find(&o.lights, LightSource::CrossLines).unwrap().enabled());
        let single = find(&o.lights, LightSource::SingleLine).unwrap();
        assert_eq!(single.disabled.as_deref(), Some("Single Line needs Marker or Global Marker tracking"));
    }

    #[test]
    fn reconcile_falls_back_to_a_scannable_choice() {
        let m = pop4_modes();
        let bad = Choice { light: LightSource::CrossLines, tracking: TrackingMode::Marker, object: ObjectType::Dark };
        let c = reconcile(&m, bad);
        assert!(m.can_scan(c.light, c.tracking, c.object));
        assert_eq!(c.object, ObjectType::Dark, "keeps what it can");
    }

    fn ch(light: LightSource, tracking: TrackingMode, object: ObjectType) -> Choice {
        Choice { light, tracking, object }
    }

    /// Step 0, R2: a tracking change keeps the scan mode and moves the object, and says so.
    #[test]
    fn a_tracking_change_moves_the_object_before_the_scan_mode_and_names_what_moved() {
        let m = pop4_modes();
        let before = ch(LightSource::FullFieldHd, TrackingMode::Feature, ObjectType::Dark);
        let r = reconcile_after_change(&m, Choice { tracking: TrackingMode::Marker, ..before }, Field::Tracking);
        assert_eq!(r.choice, ch(LightSource::FullFieldHd, TrackingMode::Marker, ObjectType::General));
        let notice = r.notice.expect("a notice");
        assert!(notice.contains("Object changed to Everyday object") && notice.contains("Dark / black"), "{notice}");
        // Nothing moved: no notice.
        let same = reconcile_after_change(&m, ch(LightSource::FullFieldHd, TrackingMode::Color, ObjectType::Dark), Field::Tracking);
        assert_eq!(same.choice.object, ObjectType::Dark);
        assert_eq!(same.notice, None);
    }

    #[test]
    fn picking_shiny_moves_the_scan_mode_to_the_laser_lines_and_keeps_the_tracking() {
        let m = pop4_modes();
        // Marker tracking already: only the scan mode has to move.
        let r = reconcile_after_change(&m, ch(LightSource::FullFieldHd, TrackingMode::Marker, ObjectType::Reflective), Field::Object);
        assert_eq!(r.choice, ch(LightSource::CrossLines, TrackingMode::Marker, ObjectType::Reflective));
        assert!(r.notice.unwrap().starts_with("Scan mode changed to Cross Lines"));
        // Feature tracking is not carried onto the laser lines by an object change: the
        // established laser workflow is Marker (review F2, 2026-12-27).
        let r = reconcile_after_change(&m, ch(LightSource::FullFieldHd, TrackingMode::Feature, ObjectType::Reflective), Field::Object);
        assert_eq!(r.choice, ch(LightSource::CrossLines, TrackingMode::Marker, ObjectType::Reflective));
        // Colour tracking is kept when the laser lines run with it.
        let r = reconcile_after_change(&m, ch(LightSource::FullFieldHd, TrackingMode::Color, ObjectType::Reflective), Field::Object);
        assert_eq!(r.choice, ch(LightSource::CrossLines, TrackingMode::Color, ObjectType::Reflective));
        assert!(m.can_scan(r.choice.light, r.choice.tracking, r.choice.object));
    }

    /// Review F2 (2026-12-27): picking Cross Lines does not carry Feature tracking over — the
    /// laser workflow with stickers (Marker) is chosen and said so — while Feature stays
    /// pickable on the tracking dropdown.
    #[test]
    fn cross_lines_is_not_entered_with_carried_feature_tracking() {
        let m = pop4_modes();
        // A light change to Cross Lines with Feature tracking moves the tracking to Marker.
        let r = reconcile_after_change(&m, ch(LightSource::CrossLines, TrackingMode::Feature, ObjectType::General), Field::Light);
        assert_eq!(r.choice, ch(LightSource::CrossLines, TrackingMode::Marker, ObjectType::General));
        assert!(r.notice.as_ref().is_some_and(|n| n.contains("Marker")), "{r:?}");
        // Picked on the tracking dropdown while on Cross Lines, Feature stays.
        let on_cross = ch(LightSource::CrossLines, TrackingMode::Marker, ObjectType::General);
        let r = reconcile_after_change(&m, Choice { tracking: TrackingMode::Feature, ..on_cross }, Field::Tracking);
        assert_eq!(r.choice, ch(LightSource::CrossLines, TrackingMode::Feature, ObjectType::General));
        assert_eq!(r.notice, None);
        // Already on Cross Lines + Feature, an object change that fits keeps the choice.
        let r = reconcile_after_change(&m, ch(LightSource::CrossLines, TrackingMode::Feature, ObjectType::Dark), Field::Object);
        assert_eq!(r.choice, ch(LightSource::CrossLines, TrackingMode::Feature, ObjectType::Dark));
        // Color is kept across the light change, as before.
        let r = reconcile_after_change(&m, ch(LightSource::CrossLines, TrackingMode::Color, ObjectType::General), Field::Light);
        assert_eq!(r.choice, ch(LightSource::CrossLines, TrackingMode::Color, ObjectType::General));
    }

    /// Step 0, F10 / R4: Shiny is selectable where the lasers are, greyed elsewhere with the rule.
    #[test]
    fn shiny_is_offered_with_the_laser_lines_only() {
        let m = pop4_modes();
        let with_laser = options(Some(&m), ch(LightSource::CrossLines, TrackingMode::Marker, ObjectType::General));
        assert!(find(&with_laser.objects, ObjectType::Reflective).unwrap().enabled());
        assert!(m.can_scan(LightSource::CrossLines, TrackingMode::Marker, ObjectType::Reflective));
        let with_full = options(Some(&m), ch(LightSource::FullFieldHd, TrackingMode::Feature, ObjectType::General));
        let shiny = find(&with_full.objects, ObjectType::Reflective).unwrap();
        assert_eq!(shiny.disabled.as_deref(), Some("Needs Cross Lines or Single Line"));
        // Feature tracking is not carried onto the laser lines: the fix names the Marker move
        // (review F2, 2026-12-27).
        assert_eq!(shiny.fix.as_deref(), Some("Switch scan mode to Cross Lines and tracking to Marker"));
    }

    /// R1 / R3: tracking tiles are judged by availability; scan modes by the tracking; presets by
    /// both. Every greyed tile has a reason, and the fix it offers, applied, makes it pickable.
    #[test]
    fn every_greyed_tile_says_why_and_its_fix_makes_it_pickable() {
        for m in [pop4_modes(), scancraft_driver_revopoint::modes::pop4_modes_usb_for(false)] {
            for light in LIGHTS {
                for tracking in TRACKING {
                    for object in OBJECTS {
                        let c = ch(light, tracking, object);
                        if !m.can_scan(light, tracking, object) {
                            continue;
                        }
                        let o = options(Some(&m), c);
                        assert!(o.tracking.iter().all(|t| t.enabled()), "tracking is judged by availability only");
                        for l in &o.lights {
                            match &l.disabled {
                                Some(why) => {
                                    assert!(!why.is_empty(), "{c:?} {:?}", l.value);
                                    if l.fix.is_some() {
                                        let r = reconcile_after_change(&m, Choice { light: l.value, ..c }, Field::Light);
                                        assert_eq!(r.choice.light, l.value);
                                        assert!(m.can_scan(r.choice.light, r.choice.tracking, r.choice.object), "{c:?} fix for {:?}", l.value);
                                        assert!(find(&options(Some(&m), r.choice).lights, l.value).unwrap().enabled());
                                    }
                                }
                                None => assert!(OBJECTS.iter().any(|&o| m.can_scan(l.value, tracking, o)), "{c:?} {:?}", l.value),
                            }
                        }
                        for ob in &o.objects {
                            match &ob.disabled {
                                Some(why) => {
                                    assert!(!why.is_empty());
                                    if ob.fix.is_some() {
                                        let r = reconcile_after_change(&m, Choice { object: ob.value, ..c }, Field::Object);
                                        assert!(find(&options(Some(&m), r.choice).objects, ob.value).unwrap().enabled(), "{c:?} fix for {:?}", ob.value);
                                    }
                                }
                                None => assert!(m.can_scan(light, tracking, ob.value)),
                            }
                        }
                    }
                }
            }
        }
        // The laser lines without the HID route are NotImplemented with the driver's reason, no fix.
        let m = scancraft_driver_revopoint::modes::pop4_modes_usb_for(false);
        let o = options(Some(&m), ch(LightSource::FullFieldHd, TrackingMode::Feature, ObjectType::General));
        let cross = find(&o.lights, LightSource::CrossLines).unwrap();
        assert!(cross.disabled.as_ref().unwrap().contains("HID"), "{:?}", cross.disabled);
        assert_eq!(cross.fix, None);
    }

    #[test]
    fn no_scanner_judges_nothing() {
        let o = options(None, ch(LightSource::FullFieldHd, TrackingMode::Feature, ObjectType::General));
        assert!(o.lights.iter().all(|l| l.enabled()) && o.tracking.iter().all(|l| l.enabled()) && o.objects.iter().all(|l| l.enabled()));
    }

    #[test]
    fn the_summary_reads_as_one_line() {
        let m = pop4_modes();
        let c = ScanConfig {
            light: LightSource::CrossLines,
            tracking: TrackingMode::Marker,
            object: ObjectType::Reflective,
            accuracy: scancraft_driver::AccuracyPreset::HighDetail,
            ..ScanConfig::default()
        };
        assert_eq!(summary(&c, Some(&m), false), "Cross Lines · Marker tracking · Shiny / metal · 0.3 mm · handheld");
        assert_eq!(summary(&c, Some(&m), true), "Cross Lines · Marker tracking · Shiny / metal · 0.3 mm · handheld · colour");
        // Without a scanner's table the enum's own label.
        assert!(summary(&c, None, false).contains("Shiny / Metallic"));
        let t = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
        assert_eq!(summary(&t, Some(&m), false), "Full-field HD · Feature tracking · Everyday object · 0.5 mm · turntable (continuous)");
    }

    #[test]
    fn full_field_presets_mirror_revo() {
        assert_eq!(preset(LightSource::FullFieldHd, ObjectType::General), Some((3000, 1, (250.0, 500.0))));
        assert_eq!(preset(LightSource::FullFieldHd, ObjectType::Dark), Some((5400, 4, (250.0, 500.0))));
        assert_eq!(preset(LightSource::VcselRapid, ObjectType::General), None);
    }

    #[test]
    fn scan_first_makes_all_available_lights_clickable_and_dims_incompatible_tracking_with_fixes() {
        for m in [pop4_modes(), scancraft_driver_revopoint::modes::pop4_modes_usb_for(true), scancraft_driver_revopoint::modes::pop4_modes_usb_for(false)] {
            // From default Feature + Full-field, every available light is immediately enabled.
            let c = ch(LightSource::FullFieldHd, TrackingMode::Feature, ObjectType::General);
            let o = options_scan_first(Some(&m), c);
            for l in &o.lights {
                let avail = m.light(l.value).is_available();
                assert_eq!(l.enabled(), avail, "{:?} should match availability", l.value);
            }
            // In Cross Lines (when available), every tracking runs: Marker/GlobalMarker on the
            // stickers, Color and Feature on the dot pattern.
            if m.light(LightSource::CrossLines).is_available() {
                let c_laser = ch(LightSource::CrossLines, TrackingMode::Marker, ObjectType::General);
                let o_laser = options_scan_first(Some(&m), c_laser);
                for t in TRACKING {
                    assert!(find(&o_laser.tracking, t).unwrap().enabled(), "{t:?} with Cross Lines");
                }
                // Shiny / metal is enabled with Cross Lines; Face is dimmed with a fix.
                assert!(find(&o_laser.objects, ObjectType::Reflective).unwrap().enabled());
                let face = find(&o_laser.objects, ObjectType::Face).unwrap();
                assert!(!face.enabled() && face.fix.is_some());
            }
            // Every dimmed tracking or object option has a non-empty reason and, when it has a fix,
            // applying reconcile_after_change lands on a scannable combination that keeps the picked value.
            for light in LIGHTS {
                for tracking in TRACKING {
                    for object in OBJECTS {
                        let c = ch(light, tracking, object);
                        if !m.can_scan(light, tracking, object) {
                            continue;
                        }
                        let o = options_scan_first(Some(&m), c);
                        for tr in &o.tracking {
                            if let Some(why) = &tr.disabled {
                                assert!(!why.is_empty());
                                if tr.fix.is_some() {
                                    let r = reconcile_after_change(&m, Choice { tracking: tr.value, ..c }, Field::Tracking);
                                    assert_eq!(r.choice.tracking, tr.value);
                                    assert!(m.can_scan(r.choice.light, r.choice.tracking, r.choice.object));
                                }
                            }
                        }
                        for ob in &o.objects {
                            if let Some(why) = &ob.disabled {
                                assert!(!why.is_empty());
                                if ob.fix.is_some() {
                                    let r = reconcile_after_change(&m, Choice { object: ob.value, ..c }, Field::Object);
                                    assert_eq!(r.choice.object, ob.value);
                                    assert!(m.can_scan(r.choice.light, r.choice.tracking, r.choice.object));
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
