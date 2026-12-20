use crate::traits::{ScannerDevice, ScannerDriver};
use crate::types::{DeviceTransport, DiscoveredDevice, DriverError};
use std::collections::HashMap;
use std::sync::Arc;
use tokio::sync::RwLock;

/// Global registry managing available scanner drivers
#[derive(Clone, Default)]
pub struct DriverRegistry {
    drivers: Arc<RwLock<HashMap<String, Arc<dyn ScannerDriver>>>>,
}

impl DriverRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    /// Register a new scanner driver implementation
    pub async fn register(&self, driver: Arc<dyn ScannerDriver>) {
        let mut map = self.drivers.write().await;
        map.insert(driver.id().to_string(), driver);
    }

    /// List all registered driver IDs
    pub async fn registered_drivers(&self) -> Vec<String> {
        let map = self.drivers.read().await;
        map.keys().cloned().collect()
    }

    /// One registered driver by ID (tools that run a driver directly, e.g. the conformance
    /// example).
    pub async fn driver(&self, driver_id: &str) -> Option<Arc<dyn ScannerDriver>> {
        self.drivers.read().await.get(driver_id).cloned()
    }

    /// Perform a discovery scan across all registered drivers
    pub async fn discover_all(&self) -> Vec<DiscoveredDevice> {
        // A stable order: real scanners first, the simulator last, then by driver id.
        let drivers = {
            let map = self.drivers.read().await;
            let mut v = map.values().cloned().collect::<Vec<_>>();
            v.sort_by(|a, b| (a.id() == "mock", a.id()).cmp(&(b.id() == "mock", b.id())));
            v
        };

        let mut all_devices = Vec::new();
        for driver in drivers {
            match driver.discover().await {
                Ok(devices) => all_devices.extend(devices),
                Err(e) => {
                    log::warn!("Driver '{}' discovery error: {}", driver.id(), e);
                }
            }
        }
        all_devices
    }

    /// Connect to a device using its driver ID and chosen transport
    pub async fn connect(
        &self,
        driver_id: &str,
        transport: &DeviceTransport,
    ) -> Result<Box<dyn ScannerDevice>, DriverError> {
        let driver = {
            let map = self.drivers.read().await;
            map.get(driver_id).cloned()
        };

        match driver {
            Some(d) => d.connect(transport).await,
            None => Err(DriverError::DeviceNotFound(format!(
                "No registered driver with ID '{}'",
                driver_id
            ))),
        }
    }

    /// [`Self::connect`] that reports the connect's stages to `progress`, which the device keeps
    /// for its stream starts ([`ScannerDriver::connect_with_progress`]).
    pub async fn connect_with_progress(
        &self,
        driver_id: &str,
        transport: &DeviceTransport,
        progress: Option<crate::events::ProgressSink>,
    ) -> Result<Box<dyn ScannerDevice>, DriverError> {
        let driver = {
            let map = self.drivers.read().await;
            map.get(driver_id).cloned()
        };
        match driver {
            Some(d) => d.connect_with_progress(transport, progress).await,
            None => Err(DriverError::DeviceNotFound(format!("No registered driver with ID '{}'", driver_id))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mock::MockDriver;
    use crate::types::DeviceTransport;

    /// A driver that reports two fixed devices.
    struct FakeDriver(&'static str);

    #[async_trait::async_trait]
    impl ScannerDriver for FakeDriver {
        fn id(&self) -> &'static str {
            self.0
        }
        fn name(&self) -> &'static str {
            "fake"
        }
        async fn discover(&self) -> Result<Vec<DiscoveredDevice>, DriverError> {
            let t = DeviceTransport::Virtual { name: self.0.into() };
            Ok((0..2)
                .map(|i| DiscoveredDevice {
                    driver_id: self.0.into(),
                    model_name: format!("{}-{i}", self.0),
                    serial_number: String::new(),
                    available_transports: vec![t.clone()],
                    selected_transport: t.clone(),
                })
                .collect())
        }
        async fn connect(&self, _: &DeviceTransport) -> Result<Box<dyn ScannerDevice>, DriverError> {
            Err(DriverError::DeviceNotFound("fake".into()))
        }
    }

    #[tokio::test]
    async fn discovery_order_is_stable_real_scanners_first_the_simulator_last() {
        for _ in 0..20 {
            let registry = DriverRegistry::new();
            registry.register(Arc::new(MockDriver::new())).await;
            registry.register(Arc::new(FakeDriver("zeta"))).await;
            registry.register(Arc::new(FakeDriver("alpha"))).await;
            let found = registry.discover_all().await;
            let order: Vec<String> = found.iter().map(|d| d.model_name.clone()).collect();
            assert_eq!(order, ["alpha-0", "alpha-1", "zeta-0", "zeta-1", "ScanCraft Virtual Pro 3D"]);
        }
    }

    #[tokio::test]
    async fn a_registered_driver_can_be_looked_up_by_id() {
        let registry = DriverRegistry::new();
        registry.register(Arc::new(MockDriver::new())).await;
        assert_eq!(registry.registered_drivers().await, vec!["mock".to_string()]);
        let driver = registry.driver("mock").await.expect("registered");
        assert_eq!(driver.id(), "mock");
        assert!(registry.driver("nope").await.is_none());
    }
}
