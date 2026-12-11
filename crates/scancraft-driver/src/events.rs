//! What a driver reports besides frames: presses of the scanner's own buttons
//! ([`ScannerKey`]) and the stage a connect or a stream start is in ([`StartStage`]), so the app
//! can say what is being done while the user waits.
//!
//! Both are information only: a driver never acts on a key itself, and a stage changes nothing.

use std::sync::Arc;

/// A change of the scanner's button field, as the scanner reports it in its frames (POP 4: the
/// in-band frame header, `docs/protocol/frame-header.md`). Sent only when the field changes
/// during a stream; the value a stream starts with is a press from before (the field holds the
/// last press) and is not sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScannerKey {
    /// The key code (POP 4: header byte 8).
    pub code: u8,
    /// The whole button field as received (POP 4: header bytes 8..15): code, level (1 = down,
    /// 0 = up), two zero bytes, the time of the press or release in ms (u32 little-endian; the
    /// scanner's own clock). Confirmed at the scanner on 2026-12-11 (frame-header.md §5).
    pub raw: [u8; 8],
    /// Device time of the frame that carried the change, ms (the frame header's counter).
    pub device_ms: u64,
}

/// The scanner's buttons, as Revo Scan maps the key codes (rvcore.dll key map); every code
/// confirmed with presses at the scanner on 2026-12-11 (0x73 = +, 0x8B = -).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ScannerButton {
    /// ▶ (Revo action 1; code 0x72).
    Play,
    /// M (Revo action 2; code 0x9E).
    M,
    /// + (Revo action 3; code 0x73, or 0x60 in Revo's map).
    Plus,
    /// - (Revo action 4; code 0x8B, or 0x55 in Revo's map).
    Minus,
}

impl ScannerKey {
    /// The button Revo Scan's key map gives this code, `None` for a code it does not list
    /// (0 = no press since the scanner started).
    pub fn button(&self) -> Option<ScannerButton> {
        button_for_code(self.code)
    }

    /// The button went down (level byte 1); `false` for a release.
    pub fn is_down(&self) -> bool {
        self.raw[1] == 1
    }

    /// When the scanner saw the press or release, ms on its own clock (header bytes 12..15).
    /// The difference between a press and its release is how long the button was held.
    pub fn key_time_ms(&self) -> u32 {
        u32::from_le_bytes([self.raw[4], self.raw[5], self.raw[6], self.raw[7]])
    }
}

/// Revo Scan's key map (raw code -> button), see [`ScannerButton`].
pub fn button_for_code(code: u8) -> Option<ScannerButton> {
    match code {
        0x72 => Some(ScannerButton::Play),
        0x9E => Some(ScannerButton::M),
        0x73 | 0x60 => Some(ScannerButton::Plus),
        0x8B | 0x55 => Some(ScannerButton::Minus),
        _ => None,
    }
}

/// Where a connect or a stream start is. A driver reports the stages it goes through in order;
/// not every driver or start has every stage.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum StartStage {
    /// Opening the connection (`link`: "USB", "Wi-Fi", ...).
    Connecting { link: String },
    /// Reading the scanner's calibration files.
    ReadingCalibration,
    /// Asking the scanner whether its motion sensor (IMU) is on.
    CheckingImu,
    /// Connected; nothing is streaming.
    Connected,
    /// A stream was running: ending it safely first (emitters off, streams closed).
    StoppingPreviousStream,
    /// Selecting the stream of `mode`. `reload`: the stream format changes, the scanner reloads
    /// its camera processor (about 6 s on a POP 4 over USB).
    SwitchingMode { mode: String, reload: bool },
    /// Opening the camera stream and starting the capture.
    OpeningStream,
    /// Waiting for the scanner's first frame (after a reload it can take several seconds).
    WaitingForFirstFrame,
    /// The camera sent nothing for a while: the driver opens its stream again.
    ReopeningStream,
    /// Sending the mode's setup (`what`: "the lasers", "the projector", ...).
    SettingUp { what: String },
    /// Starting the colour camera next to the depth stream.
    StartingColor,
    /// Frames are coming.
    Ready,
    /// Ending a stream (emitters off, streams closed).
    Stopping,
    /// The stream has ended.
    Stopped,
}

impl StartStage {
    /// The stage as a short status line for the user ("Switching the scanner to Cross Lines
    /// (the scanner reloads, about 6 s)…").
    pub fn text(&self) -> String {
        match self {
            StartStage::Connecting { link } => format!("Connecting to the scanner over {link}…"),
            StartStage::ReadingCalibration => "Reading the scanner's calibration…".into(),
            StartStage::CheckingImu => "Checking the scanner's motion sensor…".into(),
            StartStage::Connected => "Connected".into(),
            StartStage::StoppingPreviousStream => "Stopping the previous stream…".into(),
            StartStage::SwitchingMode { mode, reload: true } => format!("Switching the scanner to {mode} (the scanner reloads, about 6 s)…"),
            StartStage::SwitchingMode { mode, reload: false } => format!("Preparing the scanner for {mode}…"),
            StartStage::OpeningStream => "Opening the camera stream…".into(),
            StartStage::WaitingForFirstFrame => "Waiting for the first frame…".into(),
            StartStage::ReopeningStream => "No frame yet: opening the camera stream again…".into(),
            StartStage::SettingUp { what } => format!("Setting up {what}…"),
            StartStage::StartingColor => "Starting the colour camera…".into(),
            StartStage::Ready => "Ready".into(),
            StartStage::Stopping => "Stopping the stream…".into(),
            StartStage::Stopped => "Stream stopped".into(),
        }
    }

    /// Whether the stage ends a wait (nothing more follows until the next call).
    pub fn is_final(&self) -> bool {
        matches!(self, StartStage::Connected | StartStage::Ready | StartStage::Stopped)
    }
}

/// Receives [`StartStage`]s. Called on the driver's task or thread, so it must return quickly
/// (send to a channel, set a status value); it must not call back into the device.
pub type ProgressSink = Arc<dyn Fn(&StartStage) + Send + Sync>;

/// An optional [`ProgressSink`] that also logs every stage (the log then shows where a start
/// spent its time).
#[derive(Clone, Default)]
pub struct Progress(Option<ProgressSink>);

impl Progress {
    pub fn new(sink: Option<ProgressSink>) -> Self {
        Self(sink)
    }

    /// Logs `stage` and hands it to the sink, if there is one.
    pub fn report(&self, stage: StartStage) {
        log::info!("start stage: {}", stage.text());
        if let Some(sink) = &self.0 {
            sink(&stage);
        }
    }

    pub fn sink(&self) -> Option<ProgressSink> {
        self.0.clone()
    }
}

impl std::fmt::Debug for Progress {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(if self.0.is_some() { "Progress(sink)" } else { "Progress(none)" })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn revo_key_map() {
        assert_eq!(button_for_code(0x72), Some(ScannerButton::Play));
        assert_eq!(button_for_code(0x9E), Some(ScannerButton::M));
        assert_eq!(button_for_code(0x73), Some(ScannerButton::Plus));
        assert_eq!(button_for_code(0x60), Some(ScannerButton::Plus));
        assert_eq!(button_for_code(0x8B), Some(ScannerButton::Minus));
        assert_eq!(button_for_code(0x55), Some(ScannerButton::Minus));
        // A real press of + and its release at the scanner (2026-12-11 13:32:45 / 49: held 3.4 s).
        let down = ScannerKey { code: 0x73, raw: [0x73, 1, 0, 0, 0xe7, 0x35, 0xd6, 0xbd], device_ms: 300_682 };
        let up = ScannerKey { code: 0x73, raw: [0x73, 0, 0, 0, 0x42, 0x43, 0xd6, 0xbd], device_ms: 304_122 };
        assert!(down.is_down() && !up.is_down());
        assert_eq!(up.key_time_ms() - down.key_time_ms(), 3_419);
        assert_eq!(button_for_code(0), None);
        let key = ScannerKey { code: 0x9E, raw: [0x9E, 0, 0, 0, 0x61, 0x70, 0xd5, 0xbd], device_ms: 5 };
        assert_eq!(key.button(), Some(ScannerButton::M));
    }

    #[test]
    fn stage_texts_say_what_is_done() {
        let s = StartStage::SwitchingMode { mode: "Cross Lines".into(), reload: true };
        assert_eq!(s.text(), "Switching the scanner to Cross Lines (the scanner reloads, about 6 s)…");
        assert_eq!(StartStage::SettingUp { what: "the lasers".into() }.text(), "Setting up the lasers…");
        assert!(StartStage::Ready.is_final() && !StartStage::WaitingForFirstFrame.is_final());
    }

    #[test]
    fn progress_hands_stages_to_its_sink() {
        let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
        let s = seen.clone();
        let p = Progress::new(Some(Arc::new(move |stage: &StartStage| s.lock().unwrap().push(stage.clone()))));
        p.report(StartStage::OpeningStream);
        p.report(StartStage::Ready);
        Progress::default().report(StartStage::Ready);
        assert_eq!(*seen.lock().unwrap(), vec![StartStage::OpeningStream, StartStage::Ready]);
    }
}
