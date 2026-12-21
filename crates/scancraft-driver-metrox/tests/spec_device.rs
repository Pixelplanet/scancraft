//! Spec for `device`: the `ScannerDevice` contract on the simulator link, observed through a
//! link double that records every control write. No hardware, no recordings.

use scancraft_driver::{DeviceParam, DeviceTransport, ScanConfig, ScannerDevice};
use scancraft_driver_metrox::camparam::CamParam;
use scancraft_driver_metrox::device::{MetroxDevice, MetroxOptions};
use scancraft_driver_metrox::frame::StreamMode;
use scancraft_driver_metrox::link::{Control, ControlRange, LinkInfo, MetroxLink, RawFrame, CAMPARAM_PATH};
use scancraft_driver_metrox::replay::ReplayLink;
use scancraft_driver_metrox::sim::{SimLink, SIM_CAMPARAM};
use std::io;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// A `MetroxLink` double: delegates to a `SimLink`, records every successful control write,
/// and can answer a different camparam file, report a different serial, or fail the next write
/// of one chosen control (a broken write halfway through a settings pair).
struct TestLink {
    inner: SimLink,
    camparam: Option<Vec<u8>>,
    serial: Option<String>,
    writes: Arc<Mutex<Vec<(Control, u32)>>>,
    fail_next: Arc<Mutex<Option<Control>>>,
}

impl TestLink {
    fn new(inner: SimLink) -> Self {
        Self {
            inner,
            camparam: None,
            serial: None,
            writes: Arc::new(Mutex::new(Vec::new())),
            fail_next: Arc::new(Mutex::new(None)),
        }
    }

    fn with_camparam(mut self, bytes: Vec<u8>) -> Self {
        self.camparam = Some(bytes);
        self
    }

    fn with_serial(mut self, serial: &str) -> Self {
        self.serial = Some(serial.to_string());
        self
    }
}

impl MetroxLink for TestLink {
    fn info(&self) -> LinkInfo {
        let mut info = self.inner.info();
        if self.serial.is_some() {
            info.serial = self.serial.clone();
        }
        info
    }

    fn read_file(&mut self, path: &str) -> io::Result<Vec<u8>> {
        if path == CAMPARAM_PATH {
            if let Some(bytes) = &self.camparam {
                return Ok(bytes.clone());
            }
        }
        self.inner.read_file(path)
    }

    fn depth_units_per_mm(&mut self) -> io::Result<u32> {
        self.inner.depth_units_per_mm()
    }

    fn control_range(&mut self, control: Control) -> io::Result<ControlRange> {
        self.inner.control_range(control)
    }

    fn set_control(&mut self, control: Control, value: u32) -> io::Result<u32> {
        {
            let mut fail = self.fail_next.lock().unwrap();
            if *fail == Some(control) {
                *fail = None;
                return Err(io::Error::other(format!("injected {} failure", control.label())));
            }
        }
        let r = self.inner.set_control(control, value);
        if r.is_ok() {
            self.writes.lock().unwrap().push((control, value));
        }
        r
    }

    fn start_stream(&mut self, mode: StreamMode) -> io::Result<()> {
        self.inner.start_stream(mode)
    }

    fn next_frame(&mut self, timeout: Duration) -> io::Result<Option<RawFrame>> {
        self.inner.next_frame(timeout)
    }

    fn stop_stream(&mut self) -> io::Result<()> {
        self.inner.stop_stream()
    }
}

fn open_device(link: TestLink) -> MetroxDevice {
    MetroxDevice::open(
        Box::new(link),
        DeviceTransport::Virtual { name: "metrox-sim".into() },
        MetroxOptions::default(),
    )
    .expect("the simulated MetroX opens")
}

fn take_writes(writes: &Arc<Mutex<Vec<(Control, u32)>>>) -> Vec<(Control, u32)> {
    std::mem::take(&mut *writes.lock().unwrap())
}

/// Review point 4: `set_parameter` changed the exposure without touching `settings_sent`, so the
/// next `start_scan` with the preset values sent nothing and the scanner kept the manual value.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_manual_exposure_is_not_forgotten_at_the_next_scan_start() {
    let link = TestLink::new(SimLink::new());
    let writes = link.writes.clone();
    let mut dev = open_device(link);

    let rx = dev.start_scan(&ScanConfig::default()).await.expect("first scan starts");
    assert_eq!(
        take_writes(&writes),
        vec![(Control::Gain, 1), (Control::ExposureUs, 5007)],
        "the General preset is sent on the first start"
    );
    dev.stop_scan().await.unwrap();
    drop(rx);

    dev.set_parameter(DeviceParam::DepthExposure(9000)).await.expect("manual exposure");
    assert_eq!(take_writes(&writes), vec![(Control::ExposureUs, 9000)]);

    let _rx2 = dev.start_scan(&ScanConfig::default()).await.expect("second scan starts");
    assert_eq!(
        take_writes(&writes),
        vec![(Control::Gain, 1), (Control::ExposureUs, 5007)],
        "the preset is sent again: the manual value must not survive into the next scan"
    );
    dev.stop_scan().await.unwrap();
    dev.disconnect().await.unwrap();
}

/// Review point 4, other direction: the gain write of an attach succeeds and the exposure write
/// fails - the pair was partially applied, so `settings_sent` must not keep claiming the old pair.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_failed_settings_write_is_not_remembered_as_sent() {
    let link = TestLink::new(SimLink::new());
    let writes = link.writes.clone();
    let fail_next = link.fail_next.clone();
    let mut dev = open_device(link);

    let rx = dev.start_scan(&ScanConfig::default()).await.expect("first scan starts");
    dev.stop_scan().await.unwrap();
    drop(rx);
    take_writes(&writes);

    *fail_next.lock().unwrap() = Some(Control::ExposureUs);
    let override_config = ScanConfig { camera_override: true, depth_exposure_us: 9000, depth_gain: 3, ..Default::default() };
    assert!(dev.start_scan(&override_config).await.is_err(), "the injected exposure failure surfaces");
    assert_eq!(
        take_writes(&writes),
        vec![(Control::Gain, 3)],
        "the gain write went through before the exposure write failed"
    );

    let _rx2 = dev.start_scan(&ScanConfig::default()).await.expect("scan starts after the failure");
    assert_eq!(
        take_writes(&writes),
        vec![(Control::Gain, 1), (Control::ExposureUs, 5007)],
        "the next start sends the settings again instead of trusting the stale pair"
    );
    dev.stop_scan().await.unwrap();
    dev.disconnect().await.unwrap();
}

/// Review follow-up: a failed `set_parameter` write may have partly happened (the device took
/// the value and the read-back failed), so the error path must clear `settings_sent` as well -
/// otherwise the next `start_scan` trusts the stale pair and sends nothing while the scanner
/// holds the manual value.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_failed_set_parameter_clears_the_sent_settings() {
    let link = TestLink::new(SimLink::new());
    let writes = link.writes.clone();
    let fail_next = link.fail_next.clone();
    let mut dev = open_device(link);

    let rx = dev.start_scan(&ScanConfig::default()).await.expect("first scan starts");
    assert_eq!(take_writes(&writes), vec![(Control::Gain, 1), (Control::ExposureUs, 5007)]);
    dev.stop_scan().await.unwrap();
    drop(rx);
    // `settings_sent` now claims the preset pair.

    *fail_next.lock().unwrap() = Some(Control::ExposureUs);
    assert!(dev.set_parameter(DeviceParam::DepthExposure(9000)).await.is_err(), "the injected exposure failure surfaces");

    let _rx2 = dev.start_scan(&ScanConfig::default()).await.expect("scan starts after the failure");
    assert_eq!(
        take_writes(&writes),
        vec![(Control::Gain, 1), (Control::ExposureUs, 5007)],
        "the preset is sent again: the failed manual write must not leave a stale pair"
    );
    dev.stop_scan().await.unwrap();
    drop(_rx2);

    // Same for the gain.
    *fail_next.lock().unwrap() = Some(Control::Gain);
    assert!(dev.set_parameter(DeviceParam::DepthGain(3)).await.is_err(), "the injected gain failure surfaces");

    let _rx3 = dev.start_scan(&ScanConfig::default()).await.expect("scan starts after the gain failure");
    assert_eq!(
        take_writes(&writes),
        vec![(Control::Gain, 1), (Control::ExposureUs, 5007)],
        "the preset is sent again after the failed gain write"
    );
    dev.stop_scan().await.unwrap();
    dev.disconnect().await.unwrap();
}

/// Review point 4, restore side: when the exposure write fails after the gain write, the gain
/// change must still be restored at disconnect (it persists in the scanner until power-off).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_gain_written_before_a_failed_exposure_is_restored_at_disconnect() {
    let link = TestLink::new(SimLink::new());
    let writes = link.writes.clone();
    let fail_next = link.fail_next.clone();
    let mut dev = open_device(link);

    *fail_next.lock().unwrap() = Some(Control::ExposureUs);
    assert!(dev.start_scan(&ScanConfig::default()).await.is_err());
    assert_eq!(take_writes(&writes), vec![(Control::Gain, 1)], "gain written, exposure failed");

    dev.disconnect().await.unwrap();
    assert_eq!(
        take_writes(&writes),
        vec![(Control::Gain, 1), (Control::ExposureUs, 5007)],
        "the connect-time values are restored even though the attach failed halfway"
    );
}

/// Review point 5, at the device level: `recording_info` hands out the calibration with the
/// device serial removed (the app stores these files in every project).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn recording_info_hands_out_no_device_serial() {
    // A made-up camparam holding a deviceID; not any real device's calibration.
    const CAMPARAM: &str = "%YAML:1.0\n---\ndeviceID: \"METROX-0001-TEST\"\nwidth: \"1600\"\nheight: \"1200\"\npL: !!opencv-matrix\n   rows: 3\n   cols: 4\n   dt: d\n   data: [ 2000., 0., 800., 0., 0., 2000., 600., 0., 0., 0., 1., 0. ]\n";
    let link = TestLink::new(SimLink::new()).with_camparam(CAMPARAM.as_bytes().to_vec()).with_serial("METROX-0001-TEST");
    let mut dev = open_device(link);

    let info = dev.recording_info(&ScanConfig::default()).expect("recording info");
    assert_eq!(info.calibration.len(), 1);
    let (name, bytes) = &info.calibration[0];
    assert_eq!(name, "camparam.yaml");
    let text = String::from_utf8(bytes.clone()).unwrap();
    assert!(!text.contains("METROX-0001-TEST"), "no serial in the handed-out calibration");
    assert!(text.contains("deviceID: \"\""), "the deviceID line is emptied: {text}");
    // the calibration still parses to the same intrinsics
    let cal = CamParam::parse(&text).expect("the redacted file still parses");
    assert_eq!(cal.depth_intrinsics(800, 600).fx, 1000.0);
    dev.disconnect().await.unwrap();
}

/// Review point 7: `ReplayLink` restarts its host clock at 0 on every `start_stream` while the
/// device kept the previous stream's `last_time_ms`, so after a restart every frame was dropped
/// until the replayed clock caught up. A stream start now resets that check.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_replay_restart_does_not_drop_frames() {
    let dir = std::env::temp_dir().join(format!("metrox-spec-restart-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("in")).unwrap();
    let times = [100.00f64, 100.04, 100.40, 100.44];
    for (i, _) in times.iter().enumerate() {
        std::fs::write(
            dir.join("in").join(format!("f_800x600_{i:03}.y16")),
            SimLink::render(StreamMode::from_index(1).unwrap(), i as u64),
        )
        .unwrap();
    }
    let mut log = String::new();
    for (i, t) in times.iter().enumerate() {
        log.push_str(&format!("[{t:.2}] frame {i} complete (960000 bytes)\n"));
    }
    std::fs::write(dir.join("cap.log"), log).unwrap();
    std::fs::write(dir.join("camparam.yaml"), SIM_CAMPARAM).unwrap();

    let mut link = ReplayLink::open(&dir, &dir.join("camparam.yaml")).unwrap();
    link.set_speed(0.0); // no pacing: the test measures dropped frames, not timing
    let mut dev = MetroxDevice::open(
        Box::new(link),
        DeviceTransport::Virtual { name: "metrox-replay".into() },
        MetroxOptions::default(),
    )
    .expect("the replay opens");

    let mut rx = dev.start_scan(&ScanConfig::default()).await.expect("scan starts");
    let first = tokio::time::timeout(Duration::from_secs(5), rx.recv()).await.expect("frame in time").expect("open");
    assert_eq!(first.timestamp_ms, 0);
    let second = tokio::time::timeout(Duration::from_secs(5), rx.recv()).await.expect("frame in time").expect("open");
    assert_eq!(second.timestamp_ms, 400, "the second frame of each pair is held back");
    dev.stop_scan().await.unwrap();

    let mut rx2 = dev.start_scan(&ScanConfig::default()).await.expect("scan restarts");
    let again = tokio::time::timeout(Duration::from_secs(5), rx2.recv()).await.expect("frame in time").expect("open");
    assert_eq!(
        again.timestamp_ms, 0,
        "the restarted playback is taken from its first frame, not dropped until the clock catches up"
    );
    dev.stop_scan().await.unwrap();
    dev.disconnect().await.unwrap();
    let _ = std::fs::remove_dir_all(&dir);
}
