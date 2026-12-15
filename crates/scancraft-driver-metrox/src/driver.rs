//! [`MetroxDriver`]: discovery and connect.
//!
//! - USB (Linux): `discover` lists every 2207:110C device whose depth function offers the
//!   MetroX's Y16 frame sizes (a POP 4 has the same VID/PID and other sizes; it is left to the
//!   Revopoint driver). `connect` opens the one with the transport's serial.
//! - USB elsewhere: not listed; `connect` explains what is missing (README.md, "Windows").
//! - `DeviceTransport::Virtual { name }`, for tests and offline work without a scanner:
//!   `"metrox-sim"` = [`SimLink`]; `"metrox-replay:<folder>"` = [`ReplayLink`] on a recorded
//!   capture, with the calibration from `$SCANCRAFT_METROX_CAMPARAM` or `<folder>/camparam.yaml`.
//!   `discover` never lists these.

use crate::device::{MetroxDevice, MetroxOptions};
use crate::link::MetroxLink;
use crate::replay::ReplayLink;
use crate::sim::SimLink;
use async_trait::async_trait;
use scancraft_driver::{DeviceTransport, DiscoveredDevice, DriverError, ScannerDevice, ScannerDriver};
use std::path::PathBuf;

/// Virtual transport names (see the module documentation).
pub const SIM_NAME: &str = "metrox-sim";
pub const REPLAY_PREFIX: &str = "metrox-replay:";

#[derive(Debug, Clone, Default)]
pub struct MetroxDriver {
    pub options: MetroxOptions,
}

impl MetroxDriver {
    pub fn new() -> Self {
        Self::default()
    }

    /// The transport of a recorded capture folder.
    pub fn replay_transport(folder: &std::path::Path) -> DeviceTransport {
        DeviceTransport::Virtual { name: format!("{REPLAY_PREFIX}{}", folder.display()) }
    }
}

fn link_for_virtual(name: &str) -> Result<Box<dyn MetroxLink>, DriverError> {
    if name == SIM_NAME {
        return Ok(Box::new(SimLink::new()));
    }
    if let Some(folder) = name.strip_prefix(REPLAY_PREFIX) {
        let folder = PathBuf::from(folder);
        let camparam = std::env::var_os("SCANCRAFT_METROX_CAMPARAM")
            .map(PathBuf::from)
            .unwrap_or_else(|| folder.join("camparam.yaml"));
        let link = ReplayLink::open(&folder, &camparam)
            .map_err(|e| DriverError::DeviceNotFound(format!("MetroX recording {}: {e}", folder.display())))?;
        return Ok(Box::new(link));
    }
    Err(DriverError::InvalidParameter(format!(
        "virtual transport '{name}' is not a MetroX one ('{SIM_NAME}' or '{REPLAY_PREFIX}<folder>')"
    )))
}

#[async_trait]
impl ScannerDriver for MetroxDriver {
    fn id(&self) -> &'static str {
        "metrox"
    }

    fn name(&self) -> &'static str {
        "Revopoint MetroX (USB)"
    }

    async fn discover(&self) -> Result<Vec<DiscoveredDevice>, DriverError> {
        #[cfg(target_os = "linux")]
        {
            let found = tokio::task::spawn_blocking(crate::usb::list).await.map_err(|e| DriverError::Other(e.to_string()))?;
            let found = match found {
                Ok(f) => f,
                Err(e) => {
                    log::warn!("MetroX USB search: {e}");
                    return Ok(Vec::new());
                }
            };
            Ok(found
                .into_iter()
                .map(|s| {
                    let transport = DeviceTransport::Usb {
                        vid: crate::VID,
                        pid: crate::PID,
                        serial: s.serial.clone(),
                        control_interface: 0,
                        stream_endpoint: 0x82,
                    };
                    DiscoveredDevice {
                        driver_id: "metrox".to_string(),
                        model_name: "Revopoint MetroX".to_string(),
                        serial_number: s.serial.unwrap_or_default(),
                        available_transports: vec![transport.clone()],
                        selected_transport: transport,
                    }
                })
                .collect())
        }
        #[cfg(not(target_os = "linux"))]
        {
            Ok(Vec::new())
        }
    }

    async fn connect(&self, transport: &DeviceTransport) -> Result<Box<dyn ScannerDevice>, DriverError> {
        let options = self.options.clone();
        let transport = transport.clone();
        let link: Box<dyn MetroxLink> = match &transport {
            DeviceTransport::Virtual { name } => link_for_virtual(name)?,
            #[cfg(target_os = "linux")]
            DeviceTransport::Usb { vid: crate::VID, pid: crate::PID, serial, .. } => {
                let serial = serial.clone();
                let link = tokio::task::spawn_blocking(move || crate::usb::UsbLink::open(serial.as_deref()))
                    .await
                    .map_err(|e| DriverError::Other(e.to_string()))?
                    .map_err(|e| DriverError::ConnectionFailed(format!("MetroX: {e}")))?;
                Box::new(link)
            }
            DeviceTransport::Usb { vid, pid, .. } => {
                return Err(DriverError::ConnectionFailed(if cfg!(target_os = "linux") {
                    format!("USB {vid:04X}:{pid:04X} is not a MetroX (2207:110C)")
                } else {
                    "the MetroX driver reads USB through libusb on Linux only so far; a Media Foundation link for \
                     Windows is not written yet (see the driver's README)"
                        .to_string()
                }))
            }
            DeviceTransport::WiFi { .. } => {
                return Err(DriverError::InvalidParameter("the MetroX connects over USB only".into()));
            }
        };
        let device = tokio::task::spawn_blocking(move || MetroxDevice::open(link, transport, options))
            .await
            .map_err(|e| DriverError::Other(e.to_string()))??;
        Ok(Box::new(device))
    }
}
