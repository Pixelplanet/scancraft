//! What the hints of a running capture are judged by: the pass's own settings, not the Scan
//! card's.

use scancraft_driver::ScanConfig;

use super::{Capture, ScanCraftApp, Tone};

impl ScanCraftApp {
    /// The settings hints and warnings are about: while a capture runs those of its pass (Continue
    /// Pass runs on them, the card may show others) with the card's exposure and gain, which apply
    /// to the running capture; else the card's.
    pub(crate) fn hint_config(&self) -> ScanConfig {
        let card = &self.scan_config;
        let pass = self.active_pass.filter(|_| self.capture != Capture::Idle && !self.marker_maps.capturing()).and_then(|id| self.passes.iter().find(|p| p.id == id));
        match pass {
            Some(p) => ScanConfig { depth_exposure_us: card.depth_exposure_us, depth_gain: card.depth_gain, ..p.meta.scan_config.clone() },
            None => card.clone(),
        }
    }

    /// The viewport's tracking message for the running capture.
    pub(crate) fn tracking_message(&self, config: &ScanConfig) -> Option<(Tone, &'static str)> {
        crate::ui_viewport::tracking_pill_locating(self.tracking.as_ref(), config, self.locate_by_markers)
    }
}
