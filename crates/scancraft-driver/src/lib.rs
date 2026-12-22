pub mod conformance;
mod frames;
pub use frames::{latest_frames, ScanFrames};
pub mod events;
pub mod mock;
pub mod mode_info;
pub mod modes;
pub mod network;
pub mod recording;
pub mod registry;
pub mod traits;
pub mod types;

pub use events::{button_for_code, Progress, ProgressSink, ScannerButton, ScannerKey, StartStage};
pub use mock::{MockDevice, MockDriver, SyntheticFrame};
pub use network::{check_ssid, check_wifi_password, AccessPointSettings, NetworkChange, NetworkSettings, Secret, StationSettings};
pub use mode_info::{BadgeKind, ModeBadge, ModeInfo, ModeText, RecommendedSetup};
pub use modes::{Availability, LightSource, ModeSupport, ObjectType, TrackingMode};
pub use recording::{RawRecorder, RecordSnapshot, RecordStats, RecordingInfo, RecordingTarget};
pub use registry::DriverRegistry;
pub use traits::{ScannerDevice, ScannerDriver};
pub use types::{
    AccuracyPreset, CameraControl, DeviceInfo, DeviceParam, LaserSetting, DeviceTransport, DiscoveredDevice, DriverError,
    FrameDropCounters, FrameDrops, ScanConfig, ScannerCapabilities, TurntableMode,
};

/// Which colour frame a replay gives a depth frame (a recording holds both streams; live, a
/// depth frame only got the colour frame that had *arrived* in time, which the recording alone
/// cannot tell). Decoders of recordings take a pairing function `device time stamp -> ColorPick`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ColorPick {
    /// Nothing logged: pair as the driver's own rule does (`ColorSync` on the POP 4, the same
    /// time stamp on the simulator).
    #[default]
    Rule,
    /// The live run gave the frame no colour frame.
    NoColor,
    /// The live run gave the frame the colour frame with this device time stamp (ms).
    Frame(u64),
}
