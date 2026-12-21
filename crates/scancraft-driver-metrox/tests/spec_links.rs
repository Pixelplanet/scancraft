//! Spec for the test links: `SimLink` (always) and `ReplayLink` (synthetic captures written to a
//! temp folder, plus a real recording when `SCANCRAFT_METROX_DATA` is set).
//!
//! Real data: `SCANCRAFT_METROX_DATA` = a Sirgio Datum capture folder (`in/f_800x600_*.y16` +
//! `cap.log`), `SCANCRAFT_METROX_CAMPARAM` = that scanner's `camparam.yaml`. Both stay outside git.

use scancraft_driver_metrox::camparam::CamParam;
use scancraft_driver_metrox::frame::{decode_frame, median_depth_mm, FrameHeader, StreamMode};
use scancraft_driver_metrox::link::{Control, MetroxLink, CAMPARAM_PATH};
use scancraft_driver_metrox::replay::ReplayLink;
use scancraft_driver_metrox::sim::{self, SimLink};
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

fn mode(i: u8) -> StreamMode {
    StreamMode::from_index(i).unwrap()
}

// ---------------------------------------------------------------- SimLink

#[test]
fn sim_answers_like_a_device() {
    let mut l = SimLink::new();
    let cp = l.read_file(CAMPARAM_PATH).unwrap();
    let c = CamParam::parse(std::str::from_utf8(&cp).unwrap()).unwrap();
    assert_eq!(c.depth_intrinsics(800, 600).fx, 1000.0);
    assert_eq!(l.read_file("/data/camparam/Q.bin").unwrap_err().kind(), ErrorKind::NotFound);
    assert_eq!(l.depth_units_per_mm().unwrap(), 100);
    let e = l.control_range(Control::ExposureUs).unwrap();
    assert_eq!((e.min, e.max, e.current), (1, 15000, 5007));
    let g = l.control_range(Control::Gain).unwrap();
    assert_eq!((g.min, g.max, g.current), (1, 15, 1));
    assert_eq!(l.set_control(Control::Gain, 8).unwrap(), 8);
    assert_eq!(l.control_range(Control::Gain).unwrap().current, 8);
    assert_eq!(l.set_control(Control::Gain, 16).unwrap_err().kind(), ErrorKind::InvalidInput);
    assert_eq!(l.set_control(Control::ExposureUs, 0).unwrap_err().kind(), ErrorKind::InvalidInput);
    assert!(l.info().serial.is_some());
}

#[test]
fn sim_frames_decode_to_the_scene() {
    let bytes = SimLink::render(mode(1), 5);
    assert_eq!(bytes.len(), mode(1).frame_bytes());
    assert_eq!(FrameHeader::parse(&bytes).unwrap().tag, 5);
    let f = decode_frame(mode(1), &bytes, 0.01, None).unwrap();
    let at = |x: u32, y: u32| f.depth.data[(y * 800 + x) as usize] as f32 * 0.01;
    assert!((at(400, 300) - sim::BOX_MM).abs() < 0.5);
    assert!((at(20, 580) - sim::PLANE_MM).abs() < 0.5);
    assert_eq!(f.depth.valid_pixel_count(), 800 * 600 - 8);
    let stacked = decode_frame(mode(2), &SimLink::render(mode(2), 1), 0.01, None).unwrap();
    assert!(stacked.ir.is_some());
}

#[test]
fn sim_streams_pairs_with_increasing_times_and_stops() {
    let mut l = SimLink::new().with_timing(10, 60);
    assert_eq!(l.next_frame(Duration::from_millis(10)).unwrap_err().kind(), ErrorKind::NotConnected);
    l.start_stream(mode(1)).unwrap();
    let mut times = Vec::new();
    while times.len() < 6 {
        if let Some(f) = l.next_frame(Duration::from_millis(200)).unwrap() {
            assert_eq!(f.bytes.len(), 960_000);
            times.push(f.host_time_ms);
        }
    }
    let gaps: Vec<u64> = times.windows(2).map(|w| w[1] - w[0]).collect();
    assert!(gaps.iter().all(|&g| g > 0), "{times:?}");
    // pairs: short, long, short, long, short
    assert!(gaps[0] < 25 && gaps[2] < 25 && gaps[4] < 25, "{gaps:?}");
    assert!(gaps[1] > 35 && gaps[3] > 35, "{gaps:?}");
    l.stop_stream().unwrap();
    l.stop_stream().unwrap();
    assert!(l.next_frame(Duration::from_millis(10)).is_err());
    // restart in another mode: times keep increasing
    l.start_stream(mode(4)).unwrap();
    let f = loop {
        if let Some(f) = l.next_frame(Duration::from_millis(200)).unwrap() {
            break f;
        }
    };
    assert_eq!(f.bytes.len(), mode(4).frame_bytes());
    assert!(f.host_time_ms > *times.last().unwrap());
}

#[test]
fn sim_first_frame_delay_and_timeout() {
    let mut l = SimLink::new().with_first_frame_delay(Duration::from_millis(300));
    l.start_stream(mode(1)).unwrap();
    let t = Instant::now();
    assert!(l.next_frame(Duration::from_millis(50)).unwrap().is_none());
    assert!(t.elapsed() >= Duration::from_millis(45));
    let f = l.next_frame(Duration::from_millis(1000)).unwrap();
    assert!(f.is_some());
    assert!(t.elapsed() >= Duration::from_millis(280));
}

// ---------------------------------------------------------------- ReplayLink (synthetic capture)

fn temp_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("metrox-spec-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(d.join("in")).unwrap();
    d
}

/// Writes `n` mode-1 frames (tags 0..n) with counters `%03d` up to 999 and wider after, and a
/// cap.log with the given times (seconds).
fn write_capture(dir: &Path, times: &[f64]) {
    for (i, _) in times.iter().enumerate() {
        std::fs::write(dir.join("in").join(format!("f_800x600_{i:03}.y16")), SimLink::render(mode(1), i as u64)).unwrap();
    }
    let mut log = String::from("probe: fmt 2 frame 1 interval 2000000\nstreaming 800x600 Y16...\n[2.0s] pkts 16002 err 0\n");
    for (i, t) in times.iter().enumerate() {
        log.push_str(&format!("[{t:.2}] frame {i} complete (960000 bytes) -> /x/in/f_800x600_{i:03}.y16\n"));
    }
    std::fs::write(dir.join("cap.log"), log).unwrap();
    std::fs::write(dir.join("camparam.yaml"), sim::SIM_CAMPARAM).unwrap();
}

fn take(l: &mut ReplayLink, n: usize) -> Vec<(u32, u64)> {
    let mut out = Vec::new();
    let deadline = Instant::now() + Duration::from_secs(10);
    while out.len() < n && Instant::now() < deadline {
        if let Some(f) = l.next_frame(Duration::from_millis(500)).unwrap() {
            out.push((FrameHeader::parse(&f.bytes).unwrap().tag, f.host_time_ms));
        }
    }
    out
}

#[test]
fn replay_plays_in_numeric_order_with_recorded_times_and_loops() {
    let d = temp_dir("order");
    write_capture(&d, &[100.00, 100.04, 100.40, 100.44]);
    let mut l = ReplayLink::open(&d, &d.join("camparam.yaml")).unwrap();
    assert_eq!(l.mode(), mode(1));
    assert_eq!(l.len(), 4);
    assert_eq!(l.times_ms(), &[0, 40, 400, 440]);
    assert_eq!(l.read_file(CAMPARAM_PATH).unwrap(), sim::SIM_CAMPARAM.as_bytes());
    assert_eq!(l.read_file("/etc/passwd").unwrap_err().kind(), ErrorKind::NotFound);
    assert_eq!(l.depth_units_per_mm().unwrap(), 100);
    l.set_speed(0.0);
    l.start_stream(mode(1)).unwrap();
    let got = take(&mut l, 9);
    let tags: Vec<u32> = got.iter().map(|g| g.0).collect();
    assert_eq!(tags, vec![0, 1, 2, 3, 0, 1, 2, 3, 0]);
    let times: Vec<u64> = got.iter().map(|g| g.1).collect();
    assert_eq!(&times[..4], &[0, 40, 400, 440]);
    assert!(times.windows(2).all(|w| w[1] > w[0]), "{times:?}");
    let _ = std::fs::remove_dir_all(&d);
}

#[test]
fn replay_sorts_counters_numerically_past_999() {
    let d = temp_dir("wide");
    std::fs::write(d.join("camparam.yaml"), sim::SIM_CAMPARAM).unwrap();
    // 998, 999, 1000, 1001: a name sort would put 1000 before 998
    for (k, n) in [998u64, 999, 1000, 1001].into_iter().enumerate() {
        std::fs::write(d.join("in").join(format!("f_800x600_{n:03}.y16")), SimLink::render(mode(1), k as u64)).unwrap();
    }
    let mut l = ReplayLink::open(&d, &d.join("camparam.yaml")).unwrap();
    assert_eq!(l.len(), 4);
    // no cap.log: 200 ms apart
    assert_eq!(l.times_ms(), &[0, 200, 400, 600]);
    l.set_speed(0.0);
    l.set_loop(false);
    l.start_stream(mode(1)).unwrap();
    let tags: Vec<u32> = take(&mut l, 4).iter().map(|g| g.0).collect();
    assert_eq!(tags, vec![0, 1, 2, 3]);
    // the end without looping: nothing more, no error
    assert!(l.next_frame(Duration::from_millis(20)).unwrap().is_none());
    let _ = std::fs::remove_dir_all(&d);
}

#[test]
fn replay_paces_frames_by_recorded_time() {
    let d = temp_dir("pace");
    write_capture(&d, &[5.00, 5.10, 5.30]);
    let mut l = ReplayLink::open(&d, &d.join("camparam.yaml")).unwrap();
    l.set_loop(false);
    l.start_stream(mode(1)).unwrap();
    let t = Instant::now();
    assert_eq!(take(&mut l, 3).len(), 3);
    let e = t.elapsed();
    assert!(e >= Duration::from_millis(280) && e < Duration::from_millis(1000), "{e:?}");
    // 3x speed: ~100 ms
    l.set_speed(3.0);
    l.start_stream(mode(1)).unwrap();
    let t = Instant::now();
    assert_eq!(take(&mut l, 3).len(), 3);
    assert!(t.elapsed() < Duration::from_millis(250), "{:?}", t.elapsed());
    // a short timeout before a frame is due returns None
    l.set_speed(1.0);
    l.start_stream(mode(1)).unwrap();
    assert!(l.next_frame(Duration::from_millis(500)).unwrap().is_some());
    assert!(l.next_frame(Duration::from_millis(10)).unwrap().is_none());
    let _ = std::fs::remove_dir_all(&d);
}

#[test]
fn replay_refuses_another_mode_and_bad_captures() {
    let d = temp_dir("bad");
    write_capture(&d, &[1.0, 1.2]);
    let mut l = ReplayLink::open(&d, &d.join("camparam.yaml")).unwrap();
    assert_eq!(l.start_stream(mode(4)).unwrap_err().kind(), ErrorKind::InvalidInput);
    assert_eq!(l.next_frame(Duration::from_millis(10)).unwrap_err().kind(), ErrorKind::NotConnected);
    assert_eq!(l.set_control(Control::ExposureUs, 15001).unwrap_err().kind(), ErrorKind::InvalidInput);
    assert_eq!(l.set_control(Control::ExposureUs, 15000).unwrap(), 15000);
    assert_eq!(l.control_range(Control::ExposureUs).unwrap().current, 15000);
    // empty folder
    let e = temp_dir("empty");
    std::fs::write(e.join("camparam.yaml"), sim::SIM_CAMPARAM).unwrap();
    assert_eq!(ReplayLink::open(&e, &e.join("camparam.yaml")).err().unwrap().kind(), ErrorKind::NotFound);
    // a truncated first frame
    std::fs::write(e.join("in/f_800x600_000.y16"), vec![0u8; 1000]).unwrap();
    assert_eq!(ReplayLink::open(&e, &e.join("camparam.yaml")).err().unwrap().kind(), ErrorKind::InvalidData);
    // mixed sizes
    std::fs::write(e.join("in/f_800x600_000.y16"), SimLink::render(mode(1), 0)).unwrap();
    std::fs::write(e.join("in/f_1600x1200_001.y16"), SimLink::render(mode(4), 1)).unwrap();
    assert_eq!(ReplayLink::open(&e, &e.join("camparam.yaml")).err().unwrap().kind(), ErrorKind::InvalidData);
    let _ = std::fs::remove_dir_all(&d);
    let _ = std::fs::remove_dir_all(&e);
}

#[test]
fn replay_finds_frames_directly_in_the_folder() {
    let d = std::env::temp_dir().join(format!("metrox-spec-flat-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    std::fs::write(d.join("f_800x1200_000.y16"), SimLink::render(mode(2), 0)).unwrap();
    std::fs::write(d.join("camparam.yaml"), sim::SIM_CAMPARAM).unwrap();
    let l = ReplayLink::open(&d, &d.join("camparam.yaml")).unwrap();
    assert_eq!(l.mode(), mode(2));
    assert!(l.info().description.contains("replay"));
    let _ = std::fs::remove_dir_all(&d);
}

/// Review point 7 follow-up: cap.log times were matched to the frame files by position, so a
/// deleted frame file (or an extra log line) shifted every later frame's time. Each file's
/// counter now looks up its own log line.
#[test]
fn cap_log_times_are_matched_by_frame_number_not_position() {
    let d = temp_dir("caplog-numbers");
    std::fs::write(d.join("camparam.yaml"), sim::SIM_CAMPARAM).unwrap();
    // Frames 5 and 7 on disk (6 was deleted); the log still lists all three.
    for (k, n) in [5u64, 7].into_iter().enumerate() {
        std::fs::write(d.join("in").join(format!("f_800x600_{n:03}.y16")), SimLink::render(mode(1), k as u64)).unwrap();
    }
    std::fs::write(
        d.join("cap.log"),
        "[100.00] frame 5 complete (960000 bytes)\n[100.20] frame 6 complete (960000 bytes)\n[100.40] frame 7 complete (960000 bytes)\n",
    )
    .unwrap();
    let l = ReplayLink::open(&d, &d.join("camparam.yaml")).unwrap();
    assert_eq!(l.times_ms(), &[0, 400], "frame 7 keeps its own time (position matching gave it 200)");
    let _ = std::fs::remove_dir_all(&d);

    // A frame with no log line at all: the timing is unknown, so the even 200 ms spacing.
    let d2 = temp_dir("caplog-missing");
    std::fs::write(d2.join("camparam.yaml"), sim::SIM_CAMPARAM).unwrap();
    for (k, n) in [5u64, 7].into_iter().enumerate() {
        std::fs::write(d2.join("in").join(format!("f_800x600_{n:03}.y16")), SimLink::render(mode(1), k as u64)).unwrap();
    }
    std::fs::write(d2.join("cap.log"), "[100.00] frame 5 complete (960000 bytes)\n").unwrap();
    let l2 = ReplayLink::open(&d2, &d2.join("camparam.yaml")).unwrap();
    assert_eq!(l2.times_ms(), &[0, 200], "a frame without a log line falls back to even spacing");
    let _ = std::fs::remove_dir_all(&d2);
}

// ---------------------------------------------------------------- a real recording (optional)

/// `SCANCRAFT_METROX_DATA` + `SCANCRAFT_METROX_CAMPARAM`: the first 20 frames of a real mode-1
/// capture decode to plausible depth with the device's calibration. Prints only aggregates.
#[test]
fn a_real_recording_replays_and_decodes() {
    let (Ok(data), Ok(cp)) = (std::env::var("SCANCRAFT_METROX_DATA"), std::env::var("SCANCRAFT_METROX_CAMPARAM")) else {
        eprintln!("SCANCRAFT_METROX_DATA / SCANCRAFT_METROX_CAMPARAM not set: skipped");
        return;
    };
    let mut l = ReplayLink::open(Path::new(&data), Path::new(&cp)).unwrap();
    let m = l.mode();
    let cal = CamParam::parse(&String::from_utf8(l.read_file(CAMPARAM_PATH).unwrap()).unwrap()).unwrap();
    let k = cal.depth_intrinsics(m.depth_width, m.depth_height);
    l.set_speed(0.0);
    l.set_loop(false);
    l.start_stream(m).unwrap();
    let mut medians = Vec::new();
    let mut headers = 0;
    let mut last = None;
    for _ in 0..20.min(l.len()) {
        let raw = l.next_frame(Duration::from_secs(1)).unwrap().expect("frame");
        assert!(last.is_none_or(|t| raw.host_time_ms > t));
        last = Some(raw.host_time_ms);
        let f = decode_frame(m, &raw.bytes, 0.01, Some(k)).unwrap();
        headers += f.header.is_some() as usize;
        assert!(f.depth.data[..8].iter().all(|&d| d == 0));
        if let Some(med) = median_depth_mm(&f.depth) {
            medians.push(med);
        }
    }
    assert_eq!(headers, 20.min(l.len()), "every real frame carries the abcd header");
    assert!(!medians.is_empty(), "some frames have depth");
    medians.sort_by(f32::total_cmp);
    let med = medians[medians.len() / 2];
    eprintln!("real recording: mode {}, {} frames, median depth {med:.1} mm", m.index, l.len());
    assert!((150.0..450.0).contains(&med), "median depth {med} mm outside the MetroX's range");
}

/// MetroX firmware v2.2.02 reports the exposure range as 1..=0 (GET_MAX = 0); seen on real hardware
/// with `metrox_probe`. A broken range must not refuse every value.
#[test]
fn a_device_range_with_max_below_min_falls_back_to_the_measured_one() {
    use scancraft_driver_metrox::link::{Control, ControlRange};
    let (r, fb) = ControlRange { min: 1, max: 0, current: 5007 }.sanitized(Control::ExposureUs);
    assert!(fb);
    assert_eq!((r.min, r.max, r.current), (1, 15_000, 5007));
    assert!(r.contains(5007) && r.contains(15_000) && !r.contains(15_001));
    let (g, fb) = ControlRange { min: 1, max: 15, current: 1 }.sanitized(Control::Gain);
    assert!(!fb);
    assert_eq!((g.min, g.max), (1, 15));
}
