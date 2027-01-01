//! Track Again: a recorded pass computed again from all its recorded frames, with the rules a new
//! pass would use today. No interface state here: what may be changed ([`offered_tracking`]),
//! whether the recording is usable ([`check_recordings`]), the run ([`run`]), the frame link that puts
//! the new result where the old pass is ([`frame_link`]) and the comparison ([`Coverage`]).
//! The card is `app_track_again.rs` / `ui_track_again.rs`.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use glam::{Quat, Vec3};
use scancraft_core::Transform;
use scancraft_driver::{AccuracyPreset, LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_io::capture::{CaptureRecord, CaptureSegment, TrackRow};
use scancraft_io::live_mask::TrackBasis;
use scancraft_slam::{Keyframe, Tracker};

use crate::capture::CaptureLog;
use crate::live_ai::LiveBackend;
use crate::object_masks::{ObjectMasks, ObjectPick};
use crate::project::{PassMarker, PassMeta};
use crate::replay::{FrameAction, ReplayFrame, ReplayFrames, ReplayTuning};

// ---------------------------------------------------------------------- the frame link

/// Two poses of a frame agree within this.
pub const LINK_MM: f32 = 2.0;
pub const LINK_DEG: f32 = 1.0;
/// Fewest agreeing frames a link rests on.
pub const LINK_MIN_FRAMES: usize = 10;
/// A pass on a stored marker map is in the map's frame already: its link must be nothing.
pub const MAP_MM: f32 = 1.0;
pub const MAP_DEG: f32 = 0.5;

/// How far the poses moved from the live scan, over the frames with a pose in both.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LinkReport {
    pub shared: usize,
    /// Of those, the ones the link holds for.
    pub agreeing: usize,
    pub median_mm: f32,
    pub p95_mm: f32,
    pub median_deg: f32,
    pub p95_deg: f32,
}

impl LinkReport {
    pub fn share(&self) -> f32 {
        self.agreeing as f32 / self.shared.max(1) as f32
    }
}

/// Where the new result lies in the old pass's frame.
#[derive(Clone, Debug, PartialEq)]
pub enum Link {
    /// old pass <- new run.
    Held { t: Transform, report: LinkReport },
    /// Not known. Never a weak link.
    None { why: String, report: LinkReport },
}

impl Link {
    pub fn transform(&self) -> Option<Transform> {
        match self {
            Link::Held { t, .. } => Some(*t),
            Link::None { .. } => None,
        }
    }

    pub fn report(&self) -> LinkReport {
        match self {
            Link::Held { report, .. } | Link::None { report, .. } => *report,
        }
    }
}

/// Up to this device time (included) a session's live poses are in a frame that was thrown away
/// when Auto motion found the turntable.
fn auto_switch_ms(segment: &CaptureSegment) -> Option<u64> {
    segment
        .settings
        .get("auto_turntable_ms")
        .and_then(serde_json::Value::as_u64)
}

/// Whether the row belongs to the part before its session's Auto switch.
pub fn before_auto_switch(record: &CaptureRecord, row: &TrackRow) -> bool {
    record
        .captures
        .get(row.segment as usize)
        .and_then(auto_switch_ms)
        .is_some_and(|ms| row.device_ms <= ms)
}

fn tracked(row: &TrackRow) -> bool {
    matches!(row.state.as_str(), "tracking" | "slow")
}

fn pose_of(row: &TrackRow) -> Transform {
    Transform::from_rotation_translation(
        Quat::from_array(row.rotation).normalize(),
        Vec3::from(row.translation),
    )
}

fn angle_deg(a: Quat, b: Quat) -> f32 {
    scancraft_align::rotation_angle(a, b).to_degrees()
}

/// The motion old <- new that most frames agree on. `centre`: the middle of the old surface (old
/// frame), where distances are measured. `on_map`: the pass was tracked against a stored marker map.
/// `new` holds no frames the new run threw away at an Auto switch of its own. `current`: the poses
/// the pass holds now, by keyframe id — for a pass Check Pass moved, the old side is where the pass
/// is now, not where the live log recorded the frames (empty: the log's poses, as recorded).
pub fn frame_link(
    record: &CaptureRecord,
    old: &[TrackRow],
    new: &[TrackRow],
    centre: Vec3,
    on_map: bool,
    current: &HashMap<u64, Transform>,
) -> Link {
    let by_key: HashMap<(u32, u64), &TrackRow> = old
        .iter()
        .filter(|r| tracked(r) && !before_auto_switch(record, r))
        .map(|r| ((r.segment, r.device_ms), r))
        .collect();
    let motions: Vec<Transform> = new
        .iter()
        .filter(|r| tracked(r))
        .filter_map(|r| {
            by_key.get(&(r.segment, r.device_ms)).and_then(|l| {
                let old_pose = if current.is_empty() {
                    pose_of(l)
                } else {
                    // The pass was checked and holds its frames at new poses: the old side is
                    // where the pass is NOW, but only for rows whose stored frame the pass holds
                    // (and did not set aside) — an unstored row's log pose is where the pass WAS,
                    // and in real passes those rows are the majority, so they would outvote the
                    // moved frames and link the new result to the old place.
                    current.get(&l.keyframe?).copied()?
                };
                Some(scancraft_align::compose(&old_pose, &pose_of(r).inverse()))
            })
        })
        .collect();
    link_of(&motions, centre, on_map)
}

fn link_of(motions: &[Transform], centre: Vec3, on_map: bool) -> Link {
    let shared = motions.len();
    // How far `t` puts the point that `at` puts on the middle of the surface.
    let off = |at: &Transform, t: &Transform| {
        let x = at.inverse().transform_point3(centre);
        (
            t.transform_point3(x).distance(centre),
            angle_deg(at.rotation, t.rotation),
        )
    };
    let agrees = |at: &Transform, t: &Transform| {
        let (mm, deg) = off(at, t);
        mm <= LINK_MM && deg <= LINK_DEG
    };
    let report = |at: &Transform| {
        let diffs: Vec<(f32, f32)> = motions.iter().map(|t| off(at, t)).collect();
        let (mut mm, mut deg): (Vec<f32>, Vec<f32>) = diffs.iter().copied().unzip();
        mm.sort_by(f32::total_cmp);
        deg.sort_by(f32::total_cmp);
        let q = |v: &[f32], f: f32| {
            v.get(((v.len() as f32 * f) as usize).min(v.len().saturating_sub(1)))
                .copied()
                .unwrap_or(0.0)
        };
        LinkReport {
            shared,
            agreeing: diffs
                .iter()
                .filter(|(m, d)| *m <= LINK_MM && *d <= LINK_DEG)
                .count(),
            median_mm: q(&mm, 0.5),
            p95_mm: q(&mm, 0.95),
            median_deg: q(&deg, 0.5),
            p95_deg: q(&deg, 0.95),
        }
    };
    if shared < LINK_MIN_FRAMES {
        return Link::None {
            why: format!(
                "only {shared} frames have a place in both the live scan and the new result"
            ),
            report: LinkReport {
                shared,
                ..Default::default()
            },
        };
    }
    // The frame most others agree with (at most 400 tried, spread over the pass).
    let step = shared.div_ceil(400);
    let best = motions
        .iter()
        .step_by(step)
        .max_by_key(|at| motions.iter().filter(|t| agrees(at, t)).count())
        .copied()
        .unwrap_or_default();
    // Its group's mean, taken again from the frames that agree with the mean.
    let mut t = best;
    for _ in 0..10 {
        let x = t.inverse().transform_point3(centre);
        let (mut q, mut p, mut n) = (glam::Vec4::ZERO, Vec3::ZERO, 0.0f32);
        for m in motions.iter().filter(|m| agrees(&t, m)) {
            let r = m.rotation;
            q += glam::Vec4::from(if r.dot(t.rotation) < 0.0 { -r } else { r });
            p += m.transform_point3(x) - centre;
            n += 1.0;
        }
        if n == 0.0 {
            break;
        }
        let rotation = Quat::from_vec4(q).normalize();
        let next = Transform::from_rotation_translation(rotation, centre + p / n - rotation * x);
        let (mm, deg) = off(&t, &next);
        t = next;
        if mm < 1e-4 && deg < 1e-4 {
            break;
        }
    }
    let r = report(&t);
    if r.agreeing < LINK_MIN_FRAMES || r.agreeing * 2 <= shared {
        return Link::None {
            why: format!(
                "only {} of {shared} frames kept their place against each other",
                r.agreeing
            ),
            report: r,
        };
    }
    if on_map {
        let (mm, deg) = off(&Transform::default(), &t);
        if mm > MAP_MM || deg > MAP_DEG {
            return Link::None {
                why: format!(
                    "the new result lies {mm:.1} mm and {deg:.1}° beside the live scan on the same marker map"
                ),
                report: r,
            };
        }
        return Link::Held {
            t: Transform::default(),
            report: report(&Transform::default()),
        };
    }
    Link::Held { t, report: r }
}

/// The new run's result moved by `t`: its stored frames, pictures and markers.
pub fn moved_keyframes(tracker: &Tracker, t: &Transform) -> Vec<Keyframe> {
    tracker
        .keyframes()
        .iter()
        .map(|k| {
            let mut d = k.to_data();
            d.pose = scancraft_align::compose(t, &d.pose);
            Keyframe::from_data(d)
        })
        .collect()
}

/// What Continue Pass finds its place on, moved with the frames.
pub fn moved_places(tracker: &Tracker, t: &Transform) -> Vec<scancraft_slam::PlaceFrame> {
    let mut places = tracker.place_frames().to_vec();
    for p in &mut places {
        p.frame.pose = scancraft_align::compose(t, &p.frame.pose);
    }
    places
}

pub fn move_pictures(pictures: &mut [scancraft_color::RgbKeyframe], t: &Transform) {
    for p in pictures {
        p.sensor_pose = scancraft_align::compose(t, &p.sensor_pose);
        p.camera_pose = scancraft_align::compose(t, &p.camera_pose);
    }
}

pub fn move_markers(markers: &mut [PassMarker], t: &Transform) {
    for m in markers {
        m.centre = t.transform_point3(m.centre);
        m.normal = m.normal.map(|n| t.rotation * n);
    }
}

// ---------------------------------------------------------------------- what may be changed

/// What the user may change. The recorded settings are the default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Options {
    pub tracking: TrackingMode,
    /// Near and far limit, mm. `None`: each session's recorded one.
    pub window: Option<(f32, f32)>,
    /// Which of near and far the user moved (`window` is `Some` then). With sessions recorded at
    /// different limits, only the moved limit is overridden, per session; the other keeps each
    /// session's recorded value. Both `false` with `window = Some`: both limits are overridden
    /// (the historical meaning, and what `Options` built outside the card means).
    pub window_moved: (bool, bool),
    pub accuracy: AccuracyPreset,
    /// Track only this object, found by the AI in every picture: for one that was turned by hand in
    /// front of the scanner. `None`: whatever is in view.
    pub object: Option<ObjectPick>,
    /// Feature on a pass whose lit pictures would help to follow the turntable
    /// ([`scancraft_pipeline::feature_with_pictures`]): follow the shape alone.
    pub shape_alone: bool,
    /// The user's setting for `scancraft_pipeline::PipelineOptions::leave_out_still`.
    pub leave_out_still: bool,
}

impl Options {
    pub fn recorded(config: &ScanConfig) -> Self {
        Options {
            tracking: config.tracking,
            window: None,
            window_moved: (false, false),
            accuracy: config.accuracy,
            object: None,
            shape_alone: false,
            leave_out_still: true,
        }
    }

    /// The tracking as the pass's record names it.
    pub fn tracking_label(&self) -> String {
        let label = self.tracking.label();
        if self.shape_alone && self.tracking == TrackingMode::Feature { format!("{label} (shape alone)") } else { label.into() }
    }

    /// The pass's scan settings with these options.
    pub fn config(&self, pass: &ScanConfig) -> ScanConfig {
        ScanConfig {
            tracking: self.tracking,
            accuracy: self.accuracy,
            // (Color tracking records its pictures whatever the setting said.)
            color_texture: pass.color_texture || pass.tracking == TrackingMode::Color,
            // (The object is cut out by its mask, not by a turntable's volume.)
            turntable_mode: if self.object.is_some() { TurntableMode::HandheldFreeform } else { pass.turntable_mode },
            ..pass.clone()
        }
    }
}

/// The near and far limit the pass's first session was captured with, mm.
pub fn recorded_window(record: &CaptureRecord) -> (f32, f32) {
    session_window(record.captures.first().map(|c| &c.settings).filter(|s| !s.is_null()).unwrap_or(&record.settings))
}

/// The near and far limit one session's settings name, mm.
fn session_window(settings: &serde_json::Value) -> (f32, f32) {
    let get = |k: &str, d: f64| {
        settings
            .get(k)
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(d) as f32
    };
    (get("min_mm", 150.0), get("max_mm", 450.0))
}

/// The near and far limit of every capture session, mm (the record's own settings without one).
pub fn session_windows(record: &CaptureRecord) -> Vec<(f32, f32)> {
    if record.captures.is_empty() {
        return vec![session_window(&record.settings)];
    }
    record
        .captures
        .iter()
        .map(|c| {
            session_window(
                if c.settings.is_null() { &record.settings } else { &c.settings },
            )
        })
        .collect()
}

/// Whether the capture sessions were recorded with different near or far limits. A changed window
/// then applies per session (only the limit the user moved), not to every session at once.
pub fn windows_differ(record: &CaptureRecord) -> bool {
    let w = session_windows(record);
    w.iter().any(|&x| x != w[0])
}

/// The tracking modes one session's recording allows, the recorded one first.
fn session_tracking(c: &ScanConfig, colour: bool) -> Vec<TrackingMode> {
    let changeable = match (c.light, c.tracking) {
        (
            LightSource::FullFieldHd | LightSource::VcselRapid | LightSource::HybridHd,
            TrackingMode::Feature | TrackingMode::Color,
        ) => true,
        (LightSource::FullFieldHd, TrackingMode::Marker) => true,
        // Cross Lines records the dot pattern either way, so a Color pass can be tracked again
        // on the dot geometry (Feature) and a Feature pass as Color when it holds pictures.
        (LightSource::CrossLines, TrackingMode::Color | TrackingMode::Feature) => true,
        _ => false,
    };
    let mut out = vec![c.tracking];
    if changeable {
        let also = [
            Some(TrackingMode::Feature),
            colour.then_some(TrackingMode::Color),
        ];
        out.extend(also.into_iter().flatten().filter(|t| *t != c.tracking));
    }
    out
}

/// The tracking modes the recording allows in all its sessions, the first session's first (when no
/// mode suits all: only that, and [`run`] tracks each session as it was recorded), and why Color is
/// missing when only that is. `colour`: every session has its colour recording.
pub fn offered_tracking(
    configs: &[ScanConfig],
    colour: bool,
    colour_calibration: bool,
) -> (Vec<TrackingMode>, Option<&'static str>) {
    let Some(first) = configs.first() else {
        return (Vec::new(), None);
    };
    let shared = |colour: bool| -> Vec<TrackingMode> {
        let mut modes = session_tracking(first, colour);
        modes.retain(|t| {
            configs
                .iter()
                .all(|c| session_tracking(c, colour).contains(t))
        });
        modes
    };
    let mut out = shared(colour && colour_calibration);
    let no_colour = (!out.contains(&TrackingMode::Color)
        && shared(true).contains(&TrackingMode::Color))
    .then_some(if colour {
        "Color tracking needs the scanner's colour calibration, which this recording does not have"
    } else {
        "Color tracking needs a colour recording, which this pass does not have"
    });
    if out.is_empty() {
        out.push(first.tracking);
    }
    (out, no_colour)
}

/// Why a recording cannot be tracked by one object alone ([`Options::object`]).
pub fn object_blocked(record: &CaptureRecord, colour: bool, colour_calibration: bool, tracking: TrackingMode) -> Option<&'static str> {
    let configs = session_configs(record);
    let follows = |c: &ScanConfig| {
        let c = ScanConfig { tracking, turntable_mode: TurntableMode::HandheldFreeform, ..c.clone() };
        scancraft_pipeline::can_follow_object(&c)
    };
    if !configs.iter().all(follows) {
        Some("Only for Full-field HD and Hybrid HD with Feature or Color tracking")
    } else if configs.len() > 1 {
        Some("Not for a pass that was continued")
    } else if !colour {
        Some("The AI finds the object in the colour pictures, which this pass did not record")
    } else if !colour_calibration {
        Some("This recording does not have the scanner's colour calibration")
    } else {
        None
    }
}

/// Whether the calibration files hold the colour camera's.
pub fn has_colour_calibration(files: &[(String, Vec<u8>)]) -> bool {
    let has = |name: &str| files.iter().any(|(n, _)| n == name);
    has(scancraft_driver::mock::MOCK_CALIBRATION_FILE)
        || ["Prgb.bin", "Distort.bin", "LC_RT.bin"]
            .into_iter()
            .all(has)
}

/// The scan settings of every session.
pub fn session_configs(record: &CaptureRecord) -> Vec<ScanConfig> {
    let first: Option<ScanConfig> = serde_json::from_value(record.scan_config.clone()).ok();
    if record.captures.is_empty() {
        return first.into_iter().collect();
    }
    record
        .captures
        .iter()
        .filter_map(|c| {
            serde_json::from_value(c.scan_config.clone())
                .ok()
                .or_else(|| first.clone())
        })
        .collect()
}

/// The scan config that says which rules a run of this pass follows: `meta.scan_config`, except
/// that a pass an earlier Track Again replaced with an object-only result names handheld (the
/// object was cut out by its mask, not by a turntable's volume) although it was scanned on a
/// turntable: its turntable mode comes from the recording's last session (track-again-1), so the
/// still-background rules are on for the next run without the object.
pub fn scan_config_of(record: &CaptureRecord, meta: &PassMeta) -> ScanConfig {
    let mut config = meta.scan_config.clone();
    if meta.tracked_again.as_ref().is_some_and(|t| t.object.is_some()) {
        if let Some(last) = session_configs(record).last() {
            config.turntable_mode = last.turntable_mode;
        }
    }
    config
}

// ---------------------------------------------------------------------- the recording

/// What is wrong with a pass's recording. Each of the lists takes Replace away.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Recordings {
    /// Sessions (from 0) with frames but without a recording here.
    pub missing: Vec<usize>,
    /// Sessions whose recording is cut short, and how it shows.
    pub cut: Vec<(usize, String)>,
    /// Something can be computed at all.
    pub any: bool,
    /// Every session with a recording has its colour recording.
    pub colour: bool,
    /// Records the disk was too slow for.
    pub dropped: u64,
}

/// The files a pass's sessions were recorded into, relative to the pass folder as the record names them.
pub fn recording_files(record: &CaptureRecord) -> Vec<String> {
    let mut names = Vec::new();
    for c in &record.captures {
        if c.recorded.unwrap_or(true) {
            names.extend(c.raw_file.clone().or_else(|| record.raw_main.clone()));
        }
        if c.rgb_recorded.unwrap_or(record.raw_rgb.is_some()) {
            names.extend(c.raw_rgb_file.clone().or_else(|| record.raw_rgb.clone()));
        }
    }
    if record.captures.is_empty() {
        names.extend(record.raw_main.clone());
        names.extend(record.raw_rgb.clone());
    }
    names.sort();
    names.dedup();
    names
}

/// Checks each session's part of the recordings in `pass_dir`: `session_spans` is silent about a
/// missing file and about one that ends too early.
pub fn check_recordings(record: &CaptureRecord, pass_dir: &Path) -> Recordings {
    let spans = crate::replay::session_spans(record, pass_dir);
    let mut out = Recordings {
        colour: true,
        ..Default::default()
    };
    for (i, (main, rgb)) in spans.iter().enumerate() {
        let s = record.captures.get(i);
        let used = s.is_none_or(|s| {
            s.frames.received > 0 || s.frames.processed > 0 || s.recorded == Some(true)
        });
        let Some((path, ..)) = main else {
            if used {
                out.missing.push(i);
            }
            continue;
        };
        out.any = true;
        out.colour &= rgb.is_some();
        let Some(s) = s else { continue };
        let wants_rgb = s.rgb_recorded == Some(true);
        let mut check =
            |stats: &serde_json::Value, path: Option<&PathBuf>, offset: u64, what: &str| {
                if stats.is_null() {
                    return;
                }
                let get = |k: &str| {
                    stats
                        .get(k)
                        .and_then(serde_json::Value::as_u64)
                        .unwrap_or(0)
                };
                out.dropped += get("records_dropped");
                let is = |k: &str| stats.get(k).and_then(serde_json::Value::as_bool);
                let len = path
                    .and_then(|p| std::fs::metadata(p).ok())
                    .map_or(0, |m| m.len());
                let why = if let Some(e) = stats.get("error").and_then(|e| e.as_str()) {
                    format!("the {what} stopped with an error: {e}")
                } else if is("stopped_early") == Some(true) {
                    format!("the {what} was stopped before the scan ended")
                } else if len < offset + get("bytes_written") {
                    format!("the {what} file is shorter than what was written")
                } else if is("finished") == Some(false) {
                    format!("the {what} was not closed")
                } else {
                    return;
                };
                if out.cut.last().is_none_or(|(n, _)| *n != i) {
                    out.cut.push((i, why));
                }
            };
        check(&s.recording, Some(path), s.raw_offset, "recording");
        // A colour recording that is not there at all costs the pictures (`colour`), not the surface.
        if wants_rgb && rgb.is_some() {
            check(
                &s.rgb_recording,
                rgb.as_ref().map(|(p, ..)| p),
                s.raw_rgb_offset,
                "colour recording",
            );
        }
    }
    out.colour &= out.any;
    out
}

/// The packets of a scanner's recording and how many of them no frame can be read from. Those before
/// the first readable one do not count: the stream was still settling, and the live scan could not
/// read them either.
fn count_packets(
    config: &ScanConfig,
    calibration: &std::sync::Arc<scancraft_driver_revopoint::DeviceCalibration>,
    mut recording: impl std::io::Read,
    progress: &Progress,
) -> Result<(u64, u64), String> {
    use scancraft_driver_revopoint::{FrameDecoder, PacketParser};
    let spec = scancraft_driver_revopoint::streams::for_config(config, calibration)
        .map_err(|e| e.to_string())?
        .spec();
    let mut decoder = FrameDecoder::new(spec.layout, spec.width, spec.height);
    let mut parser = PacketParser::default();
    let mut buf = vec![0u8; 4 << 20];
    let (mut packets, mut bad, mut good) = (0, 0, false);
    // A damaged chunk ends it: the run has said so already.
    while let Ok(n @ 1..) = recording.read(&mut buf) {
        parser.push(&buf[..n]);
        while let Some(packet) = parser.next_packet() {
            if progress.cancelled() {
                return Err(crate::replay::CANCELLED.into());
            }
            packets += 1;
            match decoder.decode(&packet) {
                Ok(_) => good = true,
                Err(_) => bad += good as u64,
            }
        }
    }
    Ok((packets, bad))
}

/// Sessions with recorded frames that cannot be read: (session, frames, of how many). The decoders
/// pass over them with a line in the log. `decoded`: the frames the run got from each session. Only
/// a session with fewer frames than records is read a second time (the scanner's first frames, for
/// one, may hold no depth yet). Changed pixels in a frame that still reads do not show: a recording
/// has no checksums.
pub fn unreadable_frames(
    log: &CaptureLog,
    pass_dir: &Path,
    decoded: &[usize],
    progress: &Progress,
) -> Result<Vec<(usize, u64, u64)>, String> {
    let spans = crate::replay::session_spans(&log.record, pass_dir);
    let configs = session_configs(&log.record);
    let mut out = Vec::new();
    for (i, (main, _)) in spans.iter().enumerate() {
        let (Some((path, from, to)), Some(s)) = (main, log.record.captures.get(i)) else {
            continue;
        };
        let got = decoded.get(i).copied().unwrap_or(0) as u64;
        // The count of a recording that was cut off is older than its last frames.
        let written = (s.recording.get("finished").and_then(|f| f.as_bool()) == Some(true))
            .then(|| s.recording.get("records_written")?.as_u64())
            .flatten();
        if written.is_some_and(|w| got >= w) {
            continue;
        }
        let format = s.stream.get("format").and_then(|f| f.as_str());
        let (packets, bad) = if format == Some(scancraft_driver::mock::MOCK_STREAM_FORMAT) {
            (got, 0)
        } else {
            let Some(config) = configs.get(i) else {
                continue;
            };
            let calibration = std::sync::Arc::new(
                scancraft_driver_revopoint::offline::calibration_from_files(&log.calibration)?,
            );
            let recording = scancraft_driver::recording::open_span(path, *from, to - from)
                .map_err(|e| format!("{}: {e}", path.display()))?;
            count_packets(config, &calibration, recording, progress)?
        };
        let of = written.unwrap_or(packets).max(packets);
        let lost = bad + of - packets;
        if lost > 0 {
            out.push((i, lost, of));
        }
    }
    Ok(out)
}

/// Sessions of a crash recording that were started with Auto motion: the record was written before
/// the capture ended and does not know whether Auto found a turntable later, so the run decides. (A
/// capture that ended and names no switch had none.)
fn undecided_motion(record: &mut CaptureRecord) {
    for s in &mut record.captures {
        let auto = s.settings.get("auto_motion").and_then(|a| a.as_bool()) == Some(true);
        if auto && s.ended_utc.is_none() && auto_switch_ms(s).is_none() && s.scan_config.is_object()
        {
            s.scan_config["turntable_mode"] = "Auto".into();
        }
    }
}

// ---------------------------------------------------------------------- frames to leave out or hold

pub const IN_PAUSE: &str = "recorded while paused";

/// Which recorded frames the live scan held or was paused for, by session.
#[derive(Debug, Default)]
pub struct LiveGaps {
    /// Sessions' device times (from, to), both ends included: nothing is fused.
    held: Vec<Vec<(u64, u64)>>,
    /// Sessions' device times (after, before), the ends not included: left out.
    paused: Vec<Vec<(u64, u64)>>,
}

impl LiveGaps {
    pub fn of(log: &CaptureLog) -> Self {
        let mut gaps = LiveGaps::default();
        for (i, s) in log.record.captures.iter().enumerate() {
            let rows: Vec<&TrackRow> = log
                .rows
                .iter()
                .filter(|r| r.segment as usize == i)
                .collect();
            let near =
                |r: &TrackRow| r.state == "near_held" || s.near_held_ms.contains(&r.device_ms);
            gaps.held.push(
                rows.windows(2)
                    .filter(|w| near(w[0]) && near(w[1]))
                    .map(|w| (w[0].device_ms, w[1].device_ms))
                    .collect(),
            );
            let mut paused = Vec::new();
            let mut since: Option<u64> = None;
            let last_before = |t: u64| {
                rows.iter()
                    .filter(|r| r.host_ms <= t)
                    .map(|r| r.device_ms + 1)
                    .max()
                    .unwrap_or(0)
            };
            let first_after = |t: u64| {
                rows.iter()
                    .filter(|r| r.host_ms >= t)
                    .map(|r| r.device_ms)
                    .min()
                    .unwrap_or(u64::MAX)
            };
            for e in &s.events {
                match e.what.as_str() {
                    "paused" => since = since.or(Some(last_before(e.t_ms))),
                    "resumed" => paused.extend(since.take().map(|a| (a, first_after(e.t_ms)))),
                    _ => {}
                }
            }
            paused.extend(since.map(|a| (a, u64::MAX)));
            gaps.paused.push(paused);
        }
        gaps
    }

    pub fn action(&self, f: &ReplayFrame) -> FrameAction {
        let any = |list: &[Vec<(u64, u64)>], in_it: &dyn Fn(u64, u64) -> bool| {
            list.get(f.segment)
                .is_some_and(|l| l.iter().any(|&(a, b)| in_it(a, b)))
        };
        if any(&self.paused, &|a, b| f.device_ms >= a && f.device_ms < b) {
            FrameAction::Skip(IN_PAUSE)
        } else if any(&self.held, &|a, b| f.device_ms >= a && f.device_ms <= b) {
            FrameAction::Hold
        } else {
            FrameAction::Process
        }
    }
}

// ---------------------------------------------------------------------- the run

/// How a run is getting on, and the wish to end it.
#[derive(Debug, Default)]
pub struct Progress {
    /// Thousandths of the recording read; only grows.
    done: std::sync::atomic::AtomicU32,
    pub frames: std::sync::atomic::AtomicUsize,
    /// Pictures the AI has looked for the object in, of how many ([`Options::object`]).
    pub pictures: (std::sync::atomic::AtomicUsize, std::sync::atomic::AtomicUsize),
    /// All frames are through; the surface is being built.
    pub building: std::sync::atomic::AtomicBool,
    pub cancel: std::sync::atomic::AtomicBool,
}

use std::sync::atomic::Ordering::Relaxed;

impl Progress {
    pub fn share(&self) -> f32 {
        self.done.load(Relaxed) as f32 / 1000.0
    }

    pub fn cancelled(&self) -> bool {
        self.cancel.load(Relaxed)
    }

    /// Pictures done and all, while the AI is still looking for the object.
    pub fn following(&self) -> Option<(usize, usize)> {
        let (done, all) = (self.pictures.0.load(Relaxed), self.pictures.1.load(Relaxed));
        (all > 0 && self.frames.load(Relaxed) == 0).then_some((done, all))
    }
}

/// What a run starts from.
pub struct RunInput {
    pub id: u32,
    pub log: CaptureLog,
    pub pass_dir: PathBuf,
    pub meta: PassMeta,
    pub options: Options,
    /// The old pass as it is used now (cleaned, if it was).
    pub old: crate::project::PassSource,
    /// Its frame is not that of its live log (replaced or recovered without a link).
    pub unlinked: bool,
    /// The AI that finds [`Options::object`].
    pub ai: Option<std::sync::Arc<dyn LiveBackend>>,
    /// The poses the pass holds now, by keyframe id (a pass Check Pass moved; empty otherwise).
    pub current_poses: HashMap<u64, Transform>,
    /// Tests: take the turntable's support away, so that the pass's colour rules act on the
    /// simulator's scene.
    #[cfg(test)]
    pub hide_platter: bool,
}

/// Frames of a run, live or new.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    /// Tracked: with a place on the surface.
    pub used: usize,
    pub lost: usize,
    /// Before the first frame with a place (laser lines wait for enough markers): not lost.
    pub waited: usize,
    /// Tracked before Auto motion started the capture over.
    pub thrown_away: usize,
    /// Followed only, the scanner being too near.
    pub held: usize,
    pub points: usize,
}

impl Counts {
    pub fn of(record: &CaptureRecord, rows: &[TrackRow], points: usize) -> Self {
        let mut c = Counts {
            points,
            ..Default::default()
        };
        for r in rows {
            if before_auto_switch(record, r) {
                c.thrown_away += 1;
            } else if tracked(r) {
                c.used += 1;
            } else if r.state == "idle" {
                c.waited += 1;
            } else if r.state == "near_held" {
                c.held += 1;
            } else {
                c.lost += 1;
            }
        }
        c
    }
}

/// The frames of the pass as it is now: of the run that made it, when Track Again did, and of the live
/// sessions since.
pub fn old_counts(meta: &PassMeta, log: &CaptureLog, points: usize) -> Counts {
    let Some(again) = meta.tracked_again.as_ref().filter(|t| t.sessions > 0) else {
        return Counts::of(&log.record, &log.rows, points);
    };
    let since: Vec<TrackRow> = log
        .rows
        .iter()
        .filter(|r| r.segment >= again.sessions)
        .cloned()
        .collect();
    let mut c = Counts::of(&log.record, &since, points);
    c.used += again.frames as usize;
    c.lost += again.lost as usize;
    c
}

/// How much of the old surface the new one covers.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coverage {
    pub old_points: usize,
    /// Old points with no new surface within [`COVER_MM`].
    pub uncovered: usize,
}

pub const COVER_MM: f32 = 2.0;
/// Above this share of the old surface missing the card warns.
pub const UNCOVERED_WARN: f32 = 0.01;

impl Coverage {
    pub fn share(&self) -> f32 {
        self.uncovered as f32 / self.old_points.max(1) as f32
    }
}

/// A finished run: a proposal.
pub struct TrackResult {
    pub options: Options,
    /// The scan config the run's rules came from (`scan_config_of`; not the pass's own when an
    /// earlier Track Again replaced it with an object-only result), the base of the new pass's
    /// own config (track-again-1).
    pub scan_config: ScanConfig,
    /// In the old pass's frame when `link` holds, else in a frame of its own.
    pub tracker: Tracker,
    pub points: Vec<scancraft_core::Point3D>,
    pub pictures: Vec<scancraft_color::RgbKeyframe>,
    pub markers: Vec<PassMarker>,
    pub link: Link,
    pub old: Counts,
    pub new: Counts,
    /// Frames decoded, and those that were not processed, by reason.
    pub decoded: usize,
    pub processed: usize,
    pub skipped: std::collections::BTreeMap<&'static str, usize>,
    /// Pictures the object was found in, of how many ([`Options::object`]).
    pub object_found: Option<(usize, usize)>,
    pub coverage: Option<Coverage>,
    #[cfg_attr(not(test), allow(dead_code))]
    pub recordings: Recordings,
    /// The motion the run ended with, and whether it found the turntable itself (Auto).
    pub motion: Option<TurntableMode>,
    pub found_turntable: bool,
    /// Turntable capture: the capture volume in the pass's own frame, once anchored.
    pub turntable_region: Option<scancraft_pipeline::TurntableRegion>,
    /// Capture sessions of the recording.
    pub sessions: u32,
    /// Why the old pass cannot be replaced by this (empty: it can).
    pub keep_only: Vec<String>,
    /// The new run's own log, in its own frame: which stored frame each of its rows became
    /// (kept with the pass as [`TrackedAgain::row_frames`], to translate the live log it keeps).
    pub rows: Vec<TrackRow>,
    /// The still-background notice in the new run: frames held as out of range, the keyframes it
    /// took out of the result, and the distance the last held frame named. Zero without the notice.
    pub still_background_frames: usize,
    pub still_background_discarded: usize,
    pub still_background_distance_mm: Option<f32>,
    /// The run's points before they were moved by the link.
    #[cfg(test)]
    pub own_points: Vec<scancraft_core::Point3D>,
    #[cfg(test)]
    pub decoded_with: Vec<ScanConfig>,
    #[cfg(test)]
    pub tracked_with: Vec<(ScanConfig, bool, scancraft_pipeline::hybrid::DotFill, bool)>,
}

impl TrackResult {
    /// The new pass's settings: they must describe this run, because opening the project makes the
    /// tracker again from them.
    pub fn meta(&self, old: &PassMeta) -> PassMeta {
        let mut config = self.options.config(&self.scan_config);
        config.turntable_mode = self.motion.unwrap_or(config.turntable_mode);
        // The model is on the turntable, as after a switch while capturing, or no longer is.
        let track_basis = if self.found_turntable || self.options.object.is_some() {
            Some(TrackBasis::Object)
        } else if old.tracked_again.as_ref().is_some_and(|t| t.object.is_some()) {
            None
        } else if old.scan_config.turntable_mode.is_turntable()
            && !config.turntable_mode.is_turntable()
        {
            None
        } else {
            old.track_basis
        };
        let fresh = PassMeta::new(config.clone(), old.device.clone(), old.start);
        // Only a run that tracks on the old marker map stays in its frame (the run itself decides
        // this the same way, `on_map`). A run in another tracking mode is not: the new pass must
        // not keep the map, or a placed pass would place later captures on that map at its transform.
        let marker_map = if config.tracking == TrackingMode::GlobalMarker { old.marker_map.clone() } else { None };
        PassMeta {
            scan_config: config,
            track_basis,
            turntable_region: if self.motion.unwrap_or(self.scan_config.turntable_mode).is_turntable() { self.turntable_region } else { None },
            marker_map,
            dense_marker_fusion: fresh.dense_marker_fusion,
            one_layer_fusion: fresh.one_layer_fusion,
            marker_line_pieces: fresh.marker_line_pieces,
            table_cut: None,
            object_set: false,
            // A run from the recording supersedes what Check Pass did to the frames.
            pass_checked: None,
            world_start_keyframe_id: self.tracker.world_start_keyframe_id(),
            worlds: self.tracker.worlds().to_vec(),
            // (The run made its own.)
            picture_views_unread: false,
            // (Those of the old poses.)
            unread: old.unread.iter().filter(|u| u.part != crate::app::unread::Part::Places).cloned().collect(),
            // (Values a later version wrote: not in place of those of this run.)
            kept_config: old
                .kept_config
                .iter()
                .filter(|(k, _)| !["tracking", "accuracy", "turntable_mode"].contains(&k.as_str()))
                .cloned()
                .collect(),
            ..old.clone()
        }
    }
}

fn sessions(list: &[usize]) -> String {
    let names: Vec<String> = list.iter().map(|i| (i + 1).to_string()).collect();
    match names.split_last() {
        Some((last, [])) => format!("session {last}"),
        Some((last, rest)) => format!("sessions {} and {last}", rest.join(", ")),
        None => String::new(),
    }
}

/// Runs the pass again from every recorded frame. `Err(CANCELLED)` when asked to stop.
pub fn run(input: RunInput, progress: &Progress) -> Result<TrackResult, String> {
    let RunInput {
        id,
        mut log,
        pass_dir,
        meta,
        options,
        old,
        unlinked,
        ai,
        current_poses,
        #[cfg(test)]
        hide_platter,
    } = input;
    let configs = session_configs(&log.record);
    // Sessions captured in modes that no single one can stand in for keep their own.
    let one_for_all = configs
        .iter()
        .all(|c| session_tracking(c, true).contains(&options.tracking));
    let as_recorded = !one_for_all || configs.iter().all(|c| c.tracking == options.tracking);
    if as_recorded {
        undecided_motion(&mut log.record);
    }
    let record = &log.record;
    // The rules the run follows come from this, not from `meta.scan_config` alone (track-again-1).
    let meta_config = scan_config_of(record, &meta);
    let recordings = check_recordings(record, &pass_dir);
    let gaps = LiveGaps::of(&log);
    let masks: Option<ObjectMasks> = match &options.object {
        None => None,
        Some(pick) => {
            object_blocked(record, recordings.colour, has_colour_calibration(&log.calibration), options.tracking).map_or(Ok(()), |why| Err(why.to_string()))?;
            let go_on = |done: usize, of: usize| {
                progress.pictures.0.store(done, Relaxed);
                progress.pictures.1.store(of, Relaxed);
                !progress.cancelled()
            };
            let ai = ai.ok_or("the AI models are not installed")?;
            Some(crate::object_masks::follow(&crate::object_masks::Pictures::of(&log, &pass_dir)?, pick, &*ai, &go_on)?)
        }
    };
    let change = |c: &mut ScanConfig| {
        if one_for_all {
            c.color_texture |= c.tracking == TrackingMode::Color;
            c.tracking = options.tracking;
        }
        c.accuracy = options.accuracy;
        if options.object.is_some() {
            c.turntable_mode = TurntableMode::HandheldFreeform;
        }
    };
    // The rules a new pass would run with today, whatever the record names.
    let line_pieces = |o: &mut scancraft_pipeline::PipelineOptions| {
        o.marker_line_pieces =
            scancraft_pipeline::marker_line_pieces_default(&options.config(&meta_config));
        o.hybrid_dots = scancraft_pipeline::hybrid_dots_default(scancraft_pipeline::one_layer_default(&options.config(&meta_config)));
        o.hybrid_movement = true;
        o.turntable.trust_any_support = false;
        o.wide_dots = scancraft_pipeline::wide_dots_default(&options.config(&meta_config));
        o.dot_place = scancraft_pipeline::dot_place_default(&options.config(&meta_config));
        o.leave_out_still = options.leave_out_still && scancraft_pipeline::leave_out_still_default(&options.config(&meta_config));
        // (Who asks for the shape alone does not want the pictures to judge it.)
        let by_shape = options.shape_alone && options.tracking == TrackingMode::Feature && scancraft_pipeline::feature_with_pictures(&options.config(&meta_config));
        o.still_background = !by_shape && scancraft_pipeline::still_background_default(&options.config(&meta_config));
    };
    let shape_alone = options.shape_alone && options.tracking == TrackingMode::Feature;
    let colour_geometry = scancraft_pipeline::ColourGeometryOptions::for_capture_version(if shape_alone {
        0
    } else {
        crate::worker::COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES
    })?;
    let frame = |f: ReplayFrame| {
        if progress.cancelled() {
            return FrameAction::Stop;
        }
        progress.done.fetch_max((f.done * 1000.0) as u32, Relaxed);
        progress.frames.fetch_add(1, Relaxed);
        gaps.action(&f)
    };
    let tuning = ReplayTuning {
        #[cfg(test)]
        force_no_support: hide_platter,
        pipeline: Some(&line_pieces),
        colour_geometry: Some(colour_geometry),
        one_layer: Some(scancraft_pipeline::one_layer_default(&options.config(&meta_config))),
        config: Some(&change),
        window: options.window,
        window_moved: options.window_moved,
        own_seeds: true,
        settled_motion: !as_recorded,
        frame: Some(&frame),
        keep_pictures: true,
        keep_readable: true,
        pair_by_rule: true,
        fill_gates: true,
        object: masks.as_ref(),
        ..Default::default()
    };
    let map = meta.marker_map.as_ref().map(|m| &m.map);
    let started = std::time::Instant::now();
    let r = crate::replay::replay_log(&log, &pass_dir, id, map, ReplayFrames::All, &tuning)?;
    let unreadable = unreadable_frames(&log, &pass_dir, &r.session_decoded, progress)?;
    let frames_s = started.elapsed().as_secs_f32();
    progress.building.store(true, Relaxed);
    let started = std::time::Instant::now();
    let old_points: Vec<Vec3> = old.pass_cloud()?.points.iter().map(|(p, _)| *p).collect();
    let mut centre = (old_points
        .iter()
        .fold(glam::DVec3::ZERO, |a, p| a + p.as_dvec3())
        / old_points.len().max(1) as f64)
        .as_vec3();
    if old_points.is_empty() {
        // Nothing to keep in place (a pass without points, a crash recording): 300 mm in front of
        // the live scanner's middle frame stands in for the surface.
        let posed: Vec<&TrackRow> = log
            .rows
            .iter()
            .filter(|r| tracked(r) && !before_auto_switch(record, r))
            .collect();
        centre = posed
            .get(posed.len() / 2)
            .map_or(Vec3::ZERO, |r| pose_of(r).transform_point3(Vec3::Y * 300.0));
    }
    let on_map = map.is_some() && options.tracking == TrackingMode::GlobalMarker;
    // The run may find the turntable at another frame than the live scan did, or not at all.
    let kept: Vec<TrackRow> = r
        .rows
        .iter()
        .filter(|row| {
            !r.auto_switched
                .iter()
                .any(|&(s, ms)| row.segment == s && row.device_ms <= ms)
        })
        .cloned()
        .collect();
    let link = if unlinked {
        Link::None {
            why: "this pass was itself made from its recording without a link to the live scan"
                .into(),
            report: LinkReport::default(),
        }
    } else {
        // The live log's rows name the live frames; a pass Track Again made holds the new run's
        // (their own id space). Translate them to the ids the pass holds now, so the link's old
        // side looks up the poses the pass holds by the right frame.
        let translated: Vec<TrackRow>;
        let old_rows = match meta.tracked_again.as_ref() {
            Some(ta) => {
                translated = log
                    .rows
                    .iter()
                    .map(|row| {
                        let keyframe = ta.row_keyframe(row);
                        let mut row = row.clone();
                        row.keyframe = keyframe;
                        row
                    })
                    .collect();
                &translated
            }
            None => &log.rows,
        };
        frame_link(record, old_rows, &kept, centre, on_map, &current_poses)
    };
    let (mut pictures, mut markers) = (r.pictures, r.markers);
    let mut tracker = r.tracker;
    // The capture volume the run found, in the run's own frame until the link moves it with the rest.
    let mut turntable_region = r.turntable_region;
    #[cfg(test)]
    let own_points = tracker.fused_points();
    if let Some(t) = link.transform().filter(|t| *t != Transform::default()) {
        let keyframes = moved_keyframes(&tracker, &t);
        let places = moved_places(&tracker, &t);
        // (They hold no place: nothing of them moves.)
        let views = tracker.picture_views().to_vec();
        let (world_start, worlds) = (tracker.world_start_keyframe_id(), tracker.worlds().to_vec());
        // The run's own model is not needed any more: not both at once in memory.
        drop(tracker);
        let config = options.config(&meta_config);
        let fresh = PassMeta::new(config.clone(), None, meta.start);
        tracker = Tracker::from_keyframes(
            crate::project::tracker_config(&config, meta.device.as_ref(), fresh.dense_marker_fusion, fresh.one_layer_fusion),
            keyframes,
        );
        tracker.set_world_start_keyframe_id(world_start);
        tracker.set_worlds(worlds);
        tracker.set_place_frames(places);
        tracker.set_picture_views(views);
        move_pictures(&mut pictures, &t);
        move_markers(&mut markers, &t);
        // The capture volume goes into the pass's frame with the keyframes and pictures: Continue
        // Pass reads it there (`PassMeta::turntable_region`, 2026-12-27 combined review, finding 3).
        turntable_region = turntable_region.map(|region| scancraft_pipeline::turntable::region_in_frame(region, &t));
    }
    // The run asked for each frame's fusion count, which nobody collects from here on.
    tracker.report_fusion_frames(false);
    let _ = tracker.take_new_points();
    if progress.cancelled() {
        return Err(crate::replay::CANCELLED.into());
    }
    let points = tracker.fused_points();
    log::info!(
        "Track Again, pass {id}: {} frames decoded in {frames_s:.1} s, surface built in {:.1} s",
        r.decoded,
        started.elapsed().as_secs_f32()
    );
    // (Of one object the old surface, with all that stood round it, says nothing.)
    let coverage = link
        .transform()
        .filter(|_| !old_points.is_empty() && masks.is_none())
        .map(|_| {
            let new: Vec<Vec3> = points.iter().map(|p| Vec3::from(p.position)).collect();
            Coverage {
                old_points: old_points.len(),
                uncovered: without_neighbour(&old_points, &new, COVER_MM),
            }
        });
    let mut keep_only = Vec::new();
    if !recordings.missing.is_empty() {
        keep_only.push(format!(
            "{} of the scan was not recorded, or its file is gone",
            sessions(&recordings.missing)
        ));
    }
    for (i, why) in &recordings.cut {
        keep_only.push(format!("{}: {why}", sessions(&[*i])));
    }
    for (i, why) in r
        .damaged
        .iter()
        .filter(|(i, _)| !recordings.cut.iter().any(|(c, _)| c == i))
    {
        keep_only.push(format!(
            "{}: the recording is damaged ({why})",
            sessions(&[*i])
        ));
    }
    for (i, lost, of) in unreadable {
        keep_only.push(format!(
            "{}: {lost} of {of} recorded frames cannot be read (the recording is damaged)",
            sessions(&[i])
        ));
    }
    if !r.ai_masked_sessions.is_empty() && masks.is_none() {
        keep_only.push(format!("{} captured only the object (AI Object), but where it was is not recorded: the background is in the new result", sessions(&r.ai_masked_sessions)));
    }
    if !r.unmappable_mask_sessions.is_empty() && masks.is_none() {
        keep_only.push(format!("{} captured only the object (AI Object), but its record does not fit the frames of the recording: the wrong parts would be cut", sessions(&r.unmappable_mask_sessions)));
    }
    // A pass that never had points has nothing to lose its place against. Nor has one of an object
    // that was turned by hand: the old result followed what stood still round it.
    if let Link::None { why, .. } = &link {
        if !old_points.is_empty() && masks.is_none() {
            keep_only.push(format!(
                "its place against the old pass is not known: {why}"
            ));
        }
    }
    Ok(TrackResult {
        options,
        scan_config: meta_config,
        old: old_counts(&meta, &log, old_points.len()),
        sessions: record.captures.len() as u32,
        new: Counts {
            thrown_away: r.rows.len() - kept.len(),
            ..Counts::of(&CaptureRecord::default(), &kept, points.len())
        },
        tracker,
        points,
        pictures,
        markers,
        link,
        decoded: r.decoded,
        processed: r.rows.len(),
        skipped: r.skipped,
        object_found: masks.as_ref().map(|m| (m.found(), m.pictures())),
        coverage,
        recordings,
        motion: r.motion,
        found_turntable: !r.auto_switched.is_empty(),
        turntable_region,
        keep_only,
        rows: r.rows,
        still_background_frames: r.still_background_frames,
        still_background_discarded: r.still_background_discarded,
        still_background_distance_mm: r.still_background_distance_mm,
        #[cfg(test)]
        own_points,
        #[cfg(test)]
        decoded_with: r.decoded_with,
        #[cfg(test)]
        tracked_with: r.tracked_with,
    })
}

/// How many of `points` have none of `to` within `reach` mm.
pub fn without_neighbour(points: &[Vec3], to: &[Vec3], reach: f32) -> usize {
    let cell = reach.max(0.1);
    let key = |p: &Vec3| (*p / cell).floor().as_ivec3();
    let mut grid: HashMap<glam::IVec3, Vec<Vec3>> = HashMap::new();
    for q in to {
        grid.entry(key(q)).or_default().push(*q);
    }
    let threads = std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(8);
    let grid = &grid;
    std::thread::scope(|scope| {
        let jobs: Vec<_> = points
            .chunks(points.len().div_ceil(threads).max(1))
            .map(|part| {
                scope.spawn(move || {
                    part.iter()
                        .filter(|p| {
                            let k = key(p);
                            // Its own cell first: that settles most points.
                            let near = |d: glam::IVec3| {
                                grid.get(&(k + d)).is_some_and(|c| {
                                    c.iter().any(|q| q.distance_squared(**p) <= reach * reach)
                                })
                            };
                            !(near(glam::IVec3::ZERO)
                                || (0..27).filter(|i| *i != 13).any(|i| {
                                    near(glam::IVec3::new(i % 3 - 1, i / 3 % 3 - 1, i / 9 - 1))
                                }))
                        })
                        .count()
                })
            })
            .collect();
        jobs.into_iter().map(|j| j.join().unwrap_or(0)).sum()
    })
}

// ---------------------------------------------------------------------- what stays with the pass

/// Saved with a pass whose surface Track Again made (the pass field `tracked_again`).
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct TrackedAgain {
    /// When, and by which version of the app.
    pub date: String,
    pub app: String,
    pub tracking: String,
    pub detail: String,
    /// Near and far limit, mm, when they were changed.
    pub window: Option<(f32, f32)>,
    /// Capture sessions this run covered; later ones were continued live.
    pub sessions: u32,
    pub frames_before: u64,
    pub frames: u64,
    pub points_before: u64,
    pub points: u64,
    pub lost: u64,
    /// Share of the shared frames that agree on the link, and how far they moved.
    pub link_share: f32,
    pub median_mm: f32,
    pub p95_mm: f32,
    /// The pass is not in the frame of its live scan: running it again finds no place either.
    pub unlinked: bool,
    /// Share of the old surface without new surface within 2 mm.
    pub uncovered: Option<f32>,
    /// The markers are the old pass's: this run tracked without markers.
    pub kept_markers: bool,
    /// The alignment's quality (RMS mm, overlap) was measured on the surface before this one.
    /// No RMS: it was not measured.
    pub old_quality: Option<(Option<f32>, f32)>,
    /// Only this object was tracked, found by the AI in `found` of `pictures` pictures.
    pub object: Option<ObjectPick>,
    pub found: u64,
    pub pictures: u64,
    /// The new run's stored frames by (session, device time): the live log this pass keeps names
    /// the live frames, whose ids are not this pass's any more (both count from 0). Empty in a
    /// project saved before this was kept — then the log's ids are not trusted
    /// ([`TrackedAgain::row_keyframe`]).
    pub row_frames: Vec<(u32, u64, u64)>,
    /// The latest device time the run's rows cover. Kept for older readers; which rows were
    /// continued live is decided by the session, not by this time ([`TrackedAgain::row_keyframe`]).
    pub covered_until_ms: u64,
    /// The still-background notice in this run: frames held as out of range, the keyframes it
    /// took out of the result, and the distance the last held frame named. Zero in a run without
    /// the notice (and in projects saved before this was kept).
    pub still_background_frames: u64,
    pub still_background_discarded: u64,
    pub still_background_distance_mm: Option<f32>,
}

/// The part of an alignment's quality that tells whether it is still the one measured before (an RMS
/// that was not measured is infinite, which a project file cannot hold).
pub fn quality_mark(q: &scancraft_align::Quality) -> (Option<f32>, f32) {
    (q.rmse_mm.is_finite().then_some(q.rmse_mm), q.overlap)
}

impl TrackedAgain {
    /// The keyframe id a live-log row names for the pass as it is now. The pass keeps the live
    /// log, but its frames are the new run's (their own id space, counting from 0 like the live
    /// one's, so the ids collide without meaning the same frame): a row of a session the run
    /// covered maps to the frame the run stored for it (none: the run did not store that frame),
    /// a row of a later session was continued live after the run and already names a current
    /// frame. The SESSION decides, not the device clock: a continued session's clock can start
    /// again at zero, and an old row past the run's last covered time names a live id that is not
    /// this pass's any more. Without the map (a project saved before it was kept) the log's ids
    /// are not this pass's and are not trusted: `None`.
    pub fn row_keyframe(&self, row: &scancraft_io::capture::TrackRow) -> Option<u64> {
        if self.row_frames.is_empty() && self.covered_until_ms == 0 {
            return None;
        }
        if row.segment >= self.sessions {
            return row.keyframe;
        }
        self.row_frames
            .iter()
            .find(|&(s, ms, _)| *s == row.segment && *ms == row.device_ms)
            .map(|&(_, _, kf)| kf)
    }

    /// The pass's alignment quality is still the one measured on the old surface (a new alignment
    /// measures another).
    pub fn quality_is_old(&self, q: Option<scancraft_align::Quality>) -> bool {
        self.old_quality.is_some() && q.as_ref().map(quality_mark) == self.old_quality
    }

    /// What was done, for the inspector's tooltip.
    pub fn words(&self) -> String {
        let mut lines = vec![format!(
            "Computed again from its recording on {} by ScanCraft {}",
            self.date, self.app
        )];
        lines.push(format!(
            "{} tracking · {} · {} points, {} before · {} frames lost",
            self.tracking, self.detail, self.points, self.points_before, self.lost
        ));
        if let Some((near, far)) = self.window {
            lines.push(format!("Depth {near:.0} to {far:.0} mm"));
        }
        lines.push(if self.unlinked {
            "Its place against the live scan is not known".into()
        } else {
            format!(
                "The poses moved {:.2} mm from the live scan (95 % under {:.2} mm)",
                self.median_mm, self.p95_mm
            )
        });
        lines.extend(self.uncovered.filter(|u| *u > 0.0).map(|u| {
            format!(
                "{:.1} % of the old surface has no new surface within 2 mm",
                u * 100.0
            )
        }));
        if self.kept_markers {
            lines.push("The markers are those of the old result".into());
        }
        if self.object.is_some() {
            lines.push(format!("Only the object was tracked: the AI found it in {} of {} pictures", self.found, self.pictures));
        }
        if self.still_background_frames > 0 {
            let distance = self.still_background_distance_mm.map_or(String::new(), |d| format!(", the last at {d:.0} mm"));
            lines.push(format!(
                "The still-background notice held {} frames, out of range or not turning with the part{}, and took {} keyframes out of the result (restorable in the Browser)",
                self.still_background_frames, distance, self.still_background_discarded
            ));
        }
        lines.join("\n")
    }
}
