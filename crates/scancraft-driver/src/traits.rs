use crate::types::{
    DeviceInfo, DeviceParam, DeviceTransport, DiscoveredDevice, DriverError, ScanConfig,
    ScannerCapabilities,
};
use async_trait::async_trait;
use scancraft_core::{ImuSample, PreviewFrame};
use tokio::sync::{broadcast, mpsc};

/// Top-level factory and discovery interface for a scanner family
#[async_trait]
pub trait ScannerDriver: Send + Sync {
    /// Unique driver identifier (e.g. "revopoint", "creality", "mock")
    fn id(&self) -> &'static str;

    /// Human-readable vendor / brand display name
    fn name(&self) -> &'static str;

    /// Discover available devices over USB, local network broadcast, etc.
    async fn discover(&self) -> Result<Vec<DiscoveredDevice>, DriverError>;

    /// Connect to a specific device via selected transport (Wi-Fi or USB)
    async fn connect(&self, transport: &DeviceTransport) -> Result<Box<dyn ScannerDevice>, DriverError>;

    /// [`Self::connect`] that reports its stages ([`crate::events::StartStage`]) to `progress`
    /// while it runs; the device keeps the sink for its stream starts too. The default connects
    /// without reporting and then hands the sink to the device.
    async fn connect_with_progress(
        &self,
        transport: &DeviceTransport,
        progress: Option<crate::events::ProgressSink>,
    ) -> Result<Box<dyn ScannerDevice>, DriverError> {
        let mut device = self.connect(transport).await?;
        device.set_progress(progress);
        Ok(device)
    }
}

/// Active connection instance to a physical or virtual 3D scanner
#[async_trait]
pub trait ScannerDevice: Send + Sync {
    /// Static device information (serial, model, firmware, resolutions, active transport)
    fn info(&self) -> &DeviceInfo;

    /// Hardware capabilities supported by this scanner
    fn capabilities(&self) -> &ScannerCapabilities;

    /// Start low-latency preview stream (RGB and/or Depth IR) for visual aiming
    async fn start_preview(&mut self) -> Result<mpsc::Receiver<PreviewFrame>, DriverError>;

    /// Stop preview stream
    async fn stop_preview(&mut self) -> Result<(), DriverError>;

    /// Start full scanning capture session with projector / lasers enabled
    async fn start_scan(&mut self, config: &ScanConfig) -> Result<crate::ScanFrames, DriverError>;

    /// Pause active scanning
    async fn pause_scan(&mut self) -> Result<(), DriverError>;

    /// Resume active scanning
    async fn resume_scan(&mut self) -> Result<(), DriverError>;

    /// Stop scanning and power down lasers/projectors
    async fn stop_scan(&mut self) -> Result<(), DriverError>;

    /// Real-time IMU sample stream if supported by hardware (e.g. 138 Hz POP 4 gyro)
    fn imu_stream(&mut self) -> Option<broadcast::Receiver<ImuSample>>;

    /// Update runtime hardware parameters (exposure, laser power, line mode, etc.)
    async fn set_parameter(&mut self, param: DeviceParam) -> Result<(), DriverError>;

    /// Gracefully disconnect and release device handles
    async fn disconnect(&mut self) -> Result<(), DriverError>;

    /// The laser exposure (µs) the running scan holds now, where the stream adjusts it itself
    /// ([`crate::ScannerCapabilities::laser_exposure_auto`]): the app shows it and steps from it.
    /// `None` without such a stream. Must not block or talk to the device.
    fn laser_exposure_now(&self) -> Option<u32> {
        None
    }

    /// Records the raw stream(s) of the next `start_scan` into `target` (taken by that call;
    /// `None` cancels). Returns `false` if this device has no stream to record. Recording must
    /// never slow the stream down: see [`crate::recording`].
    fn set_recording(&mut self, _target: Option<crate::recording::RecordingTarget>) -> bool {
        false
    }

    /// For the capture record, after `start_scan` succeeded: the stream layout, the setup the
    /// device was sent, the calibration files needed to decode a recording offline and the files
    /// being recorded. `None` when the device has nothing to say.
    fn recording_info(&self, _config: &ScanConfig) -> Option<crate::recording::RecordingInfo> {
        None
    }

    /// Frames this driver dropped before the app's scan worker saw them (replaced in a
    /// newest-frame slot), for the capture record. `None` when the driver cannot say (the simulator,
    /// a replay).
    fn frame_drops(&self) -> Option<std::sync::Arc<crate::types::FrameDropCounters>> {
        None
    }

    /// The scanner's own network settings (access point, joining a network), when this device
    /// can read and change them; `Ok(None)` when it cannot. Only while nothing streams.
    async fn network_settings(&mut self) -> Result<Option<crate::network::NetworkSettings>, DriverError> {
        Ok(None)
    }

    /// Writes a change of the network settings to the scanner and reads them back. Takes effect
    /// after [`Self::restart`] when [`crate::network::NetworkSettings::needs_restart`].
    async fn change_network_settings(
        &mut self,
        _change: &crate::network::NetworkChange,
    ) -> Result<crate::network::NetworkSettings, DriverError> {
        Err(DriverError::InvalidParameter("this scanner's network settings cannot be changed".into()))
    }

    /// Restarts the scanner. The connection is gone afterwards: the caller disconnects and finds
    /// the scanner again (on the network its settings name).
    async fn restart(&mut self) -> Result<(), DriverError> {
        Err(DriverError::InvalidParameter("this scanner cannot be restarted from here".into()))
    }

    /// Where the stages of later stream starts and stops go ([`crate::events::StartStage`]), so
    /// the app can say what the scanner is doing while the user waits; `None` stops reporting.
    /// The default reports nothing.
    fn set_progress(&mut self, _progress: Option<crate::events::ProgressSink>) {}

    /// Calls the next preview or scan start off when `cancel` is set while it runs (Stop during a
    /// start): the device ends the start with an error as soon as that is safe for the scanner,
    /// its light off. A start takes the flag; without a new one the start after it runs through.
    /// The default ignores it, and the caller stops the stream once the start has returned.
    fn set_start_cancel(&mut self, _cancel: Option<std::sync::Arc<std::sync::atomic::AtomicBool>>) {}

    /// Whether this connection still owes the scanner a stop: its last one was not confirmed,
    /// and the next stop, start or connect sends it again. The app tries it once more at
    /// connect (before the live preview starts). The default owes nothing.
    fn stop_owed(&self) -> bool {
        false
    }

    /// Presses of the scanner's own buttons during a stream ([`crate::events::ScannerKey`]),
    /// `None` when this device cannot report them. Information only: the driver does nothing on
    /// a press.
    fn key_events(&self) -> Option<broadcast::Receiver<crate::events::ScannerKey>> {
        None
    }
}
