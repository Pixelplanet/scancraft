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

    /// What the running pass says about the depth window (open-issues 4.29): the verdict of its
    /// axis and the part's reach, while a turntable pass runs. `None` while nothing is said (or
    /// nothing turns, or the capture is over: it is the running pass's own, never an old one's).
    pub(crate) fn depth_window_hint(&self) -> Option<scancraft_slam::WindowVerdict> {
        self.window_hint.filter(|_| matches!(self.capture, Capture::Running | Capture::Paused))
    }

    /// The viewport's notice for that: while tracking holds it comes only after every other
    /// message about the pass (those ask for something at once); once the part is lost it is the
    /// reason, and moving the scanner helps where aiming back at the scanned area does not.
    pub(crate) fn depth_window_notice(&self) -> Option<crate::ui_viewport::Notice> {
        let hint = self.depth_window_hint()?;
        let lost = matches!(self.tracking.as_ref().map(|s| s.state), Some(TrackingState::Lost));
        if !lost && self.tracking_message(&self.hint_config()).is_some() {
            return None;
        }
        let (near, far) = (self.settings.min_mm, self.settings.max_mm);
        Some(if lost {
            crate::ui_viewport::Notice::Alert(scancraft_ui::kit::AlertLevel::Error, crate::model::depth_window_lost_line(&hint, near, far))
        } else {
            crate::ui_viewport::Notice::Alert(scancraft_ui::kit::AlertLevel::Warning, crate::model::depth_window_line(&hint, near, far))
        })
    }

    /// The status bar's short line for the same: the tracking item says it while tracking holds,
    /// and a lost part names the distance as its reason. In a pause no frame says whether the
    /// scanner has been moved since, so it tells what was, not what to do.
    pub(crate) fn depth_window_status(&self) -> Option<String> {
        use scancraft_slam::WindowVerdict;
        let hint = self.depth_window_hint()?;
        if self.capture == Capture::Paused {
            match hint {
                WindowVerdict::MoveBack { cm } => return Some(format!("Paused · was {cm} cm too near")),
                WindowVerdict::MoveNearer { cm } => return Some(format!("Paused · was {cm} cm too far")),
                WindowVerdict::TooLarge | WindowVerdict::Fits => {}
            }
        }
        let (near, far) = (self.settings.min_mm, self.settings.max_mm);
        Some(if matches!(self.tracking.as_ref().map(|s| s.state), Some(TrackingState::Lost)) {
            crate::model::depth_window_lost_line(&hint, near, far)
        } else {
            crate::model::depth_window_short_line(&hint)
        })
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
