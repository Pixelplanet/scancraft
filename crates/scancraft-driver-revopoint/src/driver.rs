use crate::device::RevopointDevice;
use async_trait::async_trait;
use scancraft_driver::{
    DeviceTransport, DiscoveredDevice, DriverError, ScannerDevice, ScannerDriver,
};
use std::time::Duration;

pub struct RevopointDriver;

#[async_trait]
impl ScannerDriver for RevopointDriver {
    fn id(&self) -> &'static str {
        "revopoint"
    }

    fn name(&self) -> &'static str {
        "Revopoint 3D Scanners (POP, Inspire, Range, Miraco)"
    }

    async fn discover(&self) -> Result<Vec<DiscoveredDevice>, DriverError> {
        // USB first (it runs Full-field HD at about twice the Wi-Fi frame rate), then Wi-Fi. A
        // scanner on both is listed once per link, each entry naming its link, so the choice stays
        // the user's and is visible in the list.
        let mut out = usb_devices().await;
        let found = crate::discovery::discover(Duration::from_millis(1500)).await;
        out.extend(found.into_iter().map(|a| {
            let transport = DeviceTransport::WiFi { ip: a.ip.clone(), control_port: 80, data_port: 8871, imu_port: 9999 };
            DiscoveredDevice {
                driver_id: "revopoint".to_string(),
                model_name: model_name(&a.equip_id).to_string(),
                serial_number: a.equip_id,
                available_transports: vec![transport.clone()],
                selected_transport: transport,
            }
        }));
        Ok(out)
    }

    async fn connect(&self, transport: &DeviceTransport) -> Result<Box<dyn ScannerDevice>, DriverError> {
        self.connect_with_progress(transport, None).await
    }

    async fn connect_with_progress(
        &self,
        transport: &DeviceTransport,
        progress: Option<scancraft_driver::ProgressSink>,
    ) -> Result<Box<dyn ScannerDevice>, DriverError> {
        match transport {
            DeviceTransport::WiFi { ip, .. } => {
                let sn = crate::control::Control::new(ip)?.cgi("get_sn").await?;

                let dev = RevopointDevice::new_wifi_with(ip, sn.trim().to_string(), progress).await?;
                Ok(Box::new(dev))
            }
            #[cfg(windows)]
            DeviceTransport::Usb { vid: crate::usb::windows::VID, pid: crate::usb::windows::PID, serial, .. } => {
                Ok(Box::new(RevopointDevice::new_usb_with(serial.clone(), progress).await?))
            }
            DeviceTransport::Usb { vid, pid, .. } => Err(DriverError::Other(if cfg!(windows) {
                format!("USB device {vid:04X}:{pid:04X}: only the POP 4 (2207:110C) works over USB so far; connect over Wi-Fi")
            } else {
                format!("USB device {vid:04X}:{pid:04X}: Revopoint over USB needs Windows (POP 4, 2207:110C); connect over Wi-Fi")
            })),
            DeviceTransport::Virtual { .. } => {
                Err(DriverError::InvalidParameter("Virtual transport not supported by Revopoint driver".to_string()))
            }
        }
    }
}

/// Serial numbers carry the model code ("0E1" = POP 4, see docs/protocol/modes.md).
fn model_name(serial: &str) -> &'static str {
    if serial.contains("0E1") {
        "Revopoint POP 4"
    } else {
        "Revopoint scanner"
    }
}

/// POP 4s on USB (Windows: Media Foundation cameras with VID 2207 / PID 110C). Listing opens no
/// camera; a failure only logs, so Wi-Fi discovery still runs.
#[cfg(windows)]
async fn usb_devices() -> Vec<DiscoveredDevice> {
    use crate::usb::windows as usbwin;
    let found = match tokio::task::spawn_blocking(usbwin::list).await {
        Ok(Ok(found)) => found,
        Ok(Err(e)) => {
            log::warn!("USB scanner search: {e}");
            return Vec::new();
        }
        Err(e) => {
            log::warn!("USB scanner search worker: {e}");
            return Vec::new();
        }
    };
    found
        .into_iter()
        .map(|s| {
            let transport = DeviceTransport::Usb { vid: usbwin::VID, pid: usbwin::PID, serial: s.serial.clone(), control_interface: 0, stream_endpoint: 0 };
            let serial = s.serial.unwrap_or_default();
            DiscoveredDevice {
                driver_id: "revopoint".to_string(),
                // The USB product id is the POP 4's; the serial confirms it when Windows reports one.
                model_name: if serial.is_empty() { "Revopoint POP 4" } else { model_name(&serial) }.to_string(),
                serial_number: serial,
                available_transports: vec![transport.clone()],
                selected_transport: transport,
            }
        })
        .collect()
}

#[cfg(not(windows))]
async fn usb_devices() -> Vec<DiscoveredDevice> {
    Vec::new()
}
