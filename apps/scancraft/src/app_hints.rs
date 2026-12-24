//! What the hints of a running capture are judged by: the pass's own settings, not the Scan
//! card's, and whether it waits for the marker map it is tracked against.

use std::time::{Duration, Instant};

use scancraft_driver::{ScanConfig, TrackingMode};
use scancraft_slam::TrackingState;

use super::{Capture, ScanCraftApp, Tone};

/// How long a capture may wait for its marker map before the hint names another way out.
const MAP_HINT_AFTER: Duration = Duration::from_secs(10);

impl ScanCraftApp {
    /// The settings hints and warnings are about: while a capture runs those of its pass (Continue
    /// Pass runs on them, the card may show others) with the card's exposure and gain, which apply
    /// to the running capture; else the card's.
    pub(crate) fn hint_config(&self) -> ScanConfig {
        let card = &self.scan_config;
        let pass = self.active_pass.filter(|_| matches!(self.capture, Capture::Running | Capture::Paused) && !self.marker_maps.capturing()).and_then(|id| self.passes.iter().find(|p| p.id == id));
        match pass {
            Some(p) => ScanConfig { depth_exposure_us: card.depth_exposure_us, depth_gain: card.depth_gain, ..p.meta.scan_config.clone() },
            None => card.clone(),
        }
    }

    /// Whether the running pass (Global Marker against a stored map) has no pose on its map yet:
    /// it records nothing until then, in every scan mode.
    pub(crate) fn waits_for_marker_map(&self) -> bool {
        let on_map = self.active_pass.and_then(|id| self.passes.iter().find(|p| p.id == id)).is_some_and(|p| p.meta.marker_map.is_some() && p.meta.scan_config.tracking == TrackingMode::GlobalMarker);
        on_map
            && matches!(self.capture, Capture::Running | Capture::Paused)
            && self.tracking.as_ref().is_some_and(|s| s.state == TrackingState::Idle && !s.locating && !s.laser_calibrating && !s.pose_without_points && !s.too_fast_to_fuse)
    }

    /// Notes since when the capture waits for its marker map (called with every update).
    pub(super) fn note_marker_map_wait(&mut self) {
        self.map_wait_since = if self.waits_for_marker_map() { self.map_wait_since.or_else(|| Some(Instant::now())) } else { None };
    }

    /// The viewport's tracking message for the running capture.
    pub(crate) fn tracking_message(&self, config: &ScanConfig) -> Option<(Tone, &'static str)> {
        let message = crate::ui_viewport::tracking_pill_locating(self.tracking.as_ref(), config, self.locate_by_markers);
        if !self.waits_for_marker_map() || message.is_some_and(|(_, text)| text != crate::ui_viewport::WAITING_FOR_MARKERS) {
            return message;
        }
        let long = self.map_wait_since.is_some_and(|since| since.elapsed() >= MAP_HINT_AFTER);
        Some((
            Tone::Warning,
            if long {
                "Waiting for the marker map · aim at four or more of its markers or choose another map in Scan Setup"
            } else {
                "Waiting for the marker map · aim at four or more of its markers"
            },
        ))
    }
}
