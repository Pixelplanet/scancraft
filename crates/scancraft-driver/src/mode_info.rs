//! Optional explanation texts and metadata for the modes a driver offers (the Scan Setup dialog,
//! `docs/design/scan-setup/requirements.md` R8, R8a, R28).
//!
//! [`ModeSupport`](crate::modes::ModeSupport) says *what* exists and which combinations run; this
//! says what each option is *for*. Everything here is optional: a driver that fills nothing gets
//! the option's label and the generic texts the app keeps for ScanCraft's own trackers. The
//! structure is deliberately small and keyed by the existing enums; a string-id catalogue for
//! vendor-defined modes is a later step.
//!
//! Every long text may be empty. A text that states a measured fact names its source document in
//! [`ModeText::source`] (the conformance kit checks that a status, speed or distance has one).

use serde::{Deserialize, Serialize};

use crate::modes::{LightSource, ObjectType, TrackingMode};

/// How a [`ModeBadge`] is drawn.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BadgeKind {
    /// A good starting point ("Start here").
    Good,
    /// A limit of what has been checked ("Handheld untested", "Simulator only").
    Caution,
    /// Plain information.
    Note,
}

/// A short chip on a tile.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ModeBadge {
    pub text: String,
    pub kind: BadgeKind,
}

impl ModeBadge {
    pub fn new(text: &str, kind: BadgeKind) -> Self {
        Self { text: text.to_string(), kind }
    }
}

/// What one option is for.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ModeText {
    /// What the option is called on a tile when that differs from the enum's label ("Everyday
    /// object" for the General preset). Empty: the label.
    pub title: String,
    /// One line on what the option is for (the tile's body).
    pub use_for: String,
    /// What it needs: markers, spray, a colour camera, a calibration sweep. May be empty.
    pub needs: String,
    /// When not to use it. Long field (tooltip and "About this mode").
    pub avoid_when: String,
    /// Speed as words ("About 13 fps") or empty when no number is known.
    pub speed: String,
    /// Speed and detail on a three-step scale, 1..=3; 0 = not rated.
    pub speed_level: u8,
    pub detail_level: u8,
    /// Detail as words ("High"); empty when not rated.
    pub detail: String,
    /// Working distance the host uses, mm.
    pub distance_mm: Option<(u32, u32)>,
    /// A note on the distance ("Revo Scan lists up to 800 mm").
    pub distance_note: String,
    /// The measured state, as the repository's documents have it. Never promises more.
    pub status: String,
    /// The document the status (and every number) comes from, e.g. `docs/architecture/scan-modes.md`.
    pub source: String,
    /// The chip on the tile, if any.
    pub badge: Option<ModeBadge>,
}

/// The setup the driver suggests for a first scan.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RecommendedSetup {
    pub light: LightSource,
    pub tracking: TrackingMode,
    pub object: ObjectType,
    /// One sentence on why.
    pub why: String,
}

/// Texts for the options of one driver. Empty by default.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ModeInfo {
    pub lights: Vec<(LightSource, ModeText)>,
    pub tracking: Vec<(TrackingMode, ModeText)>,
    pub objects: Vec<(ObjectType, ModeText)>,
    pub recommended: Option<RecommendedSetup>,
}

impl ModeInfo {
    pub fn light(&self, l: LightSource) -> Option<&ModeText> {
        self.lights.iter().find(|(x, _)| *x == l).map(|(_, t)| t)
    }

    pub fn tracking(&self, t: TrackingMode) -> Option<&ModeText> {
        self.tracking.iter().find(|(x, _)| *x == t).map(|(_, t)| t)
    }

    pub fn object(&self, o: ObjectType) -> Option<&ModeText> {
        self.objects.iter().find(|(x, _)| *x == o).map(|(_, t)| t)
    }

    /// The name of a preset as a tile shows it.
    pub fn object_title(&self, o: ObjectType) -> String {
        self.object(o).map(|t| t.title.clone()).filter(|t| !t.is_empty()).unwrap_or_else(|| o.label().to_string())
    }

    /// True when the driver described nothing (the defaults of other drivers, the template).
    pub fn is_empty(&self) -> bool {
        self.lights.is_empty() && self.tracking.is_empty() && self.objects.is_empty() && self.recommended.is_none()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_empty_info_describes_nothing_and_looks_up_none() {
        let info = ModeInfo::default();
        assert!(info.is_empty());
        assert!(info.light(LightSource::FullFieldHd).is_none());
        assert!(info.tracking(TrackingMode::Feature).is_none());
        assert!(info.object(ObjectType::General).is_none());
    }

    #[test]
    fn a_saved_capability_without_the_field_still_parses() {
        // `ModeSupport` and its `info` field are `#[serde(default)]`: an older capability record
        // (or a recording's `capabilities`) has no texts.
        let info: ModeInfo = serde_json::from_str("{}").unwrap();
        assert!(info.is_empty());
        let text: ModeText = serde_json::from_str(r#"{"use_for":"x"}"#).unwrap();
        assert_eq!(text.use_for, "x");
        assert_eq!(text.distance_mm, None);
    }
}
