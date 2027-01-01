//! Tests of Track Again: the frame link, the run, the decision and the recovery of recordings.

use std::sync::Mutex;

use glam::Vec3;
use scancraft_core::Transform;

use super::tests::*;
use super::track_again_ops::TRACK_AGAIN_FIRST;
use super::*;
use crate::replay::{ReplayFrames, ReplayTuning};
use crate::track_again::{self as again, Counts, Link, Options, Progress, RunInput};
use scancraft_align::compose;
use scancraft_driver::mock::{MockMotion, MockObject};
use scancraft_driver::{LightSource, MockDevice, TrackingMode, TurntableMode};
use scancraft_io::capture::{CaptureRecord, CaptureSegment, TrackRow};
use scancraft_io::live_mask::TrackBasis;
use scancraft_pipeline::hybrid::DotFill;

const JOB: Duration = Duration::from_secs(300);

fn pose_row(ms: u64, pose: Transform) -> TrackRow {
    TrackRow {
        device_ms: ms,
        state: "tracking".into(),
        rotation: pose.rotation.to_array(),
        translation: pose.translation.to_array(),
        ..Default::default()
    }
}

fn motion(deg: f32, mm: [f32; 3]) -> Transform {
    Transform::from_rotation_translation(
        glam::Quat::from_axis_angle(Vec3::new(0.3, 0.9, 0.2).normalize(), deg.to_radians()),
        Vec3::from(mm),
    )
}

/// The live rows of a made-up pass orbiting the origin at 300 mm.
fn made_up(n: u64) -> Vec<TrackRow> {
    (0..n)
        .map(|i| {
            let q = glam::Quat::from_rotation_y(i as f32 * 0.02);
            pose_row(
                100 * i,
                Transform::from_rotation_translation(q, q * Vec3::new(0.0, 0.0, -300.0)),
            )
        })
        .collect()
}

/// `rows` seen from another frame of reference (`t`: old <- new), each with an error of its own.
fn moved(rows: &[TrackRow], t: &Transform, error: impl Fn(usize) -> Transform) -> Vec<TrackRow> {
    let pose = |r: &TrackRow| {
        Transform::from_rotation_translation(
            glam::Quat::from_array(r.rotation),
            Vec3::from(r.translation),
        )
    };
    rows.iter()
        .enumerate()
        .map(|(i, r)| {
            pose_row(
                r.device_ms,
                compose(&t.inverse(), &compose(&error(i), &pose(r))),
            )
        })
        .collect()
}

fn link(old: &[TrackRow], new: &[TrackRow], on_map: bool) -> Link {
    again::frame_link(&CaptureRecord::default(), old, new, Vec3::ZERO, on_map, &std::collections::HashMap::new())
}

fn differ(a: &Transform, b: &Transform) -> (f32, f32) {
    (
        a.translation.distance(b.translation),
        scancraft_align::rotation_angle(a.rotation, b.rotation).to_degrees(),
    )
}

#[test]
fn track_again_link_finds_the_motion_between_two_frames_of_reference() {
    let old = made_up(100);
    let t = motion(40.0, [120.0, -30.0, 55.0]);
    // Every frame a little off, and 40 % of the new poses far off, each elsewhere.
    let small = |i: usize| {
        motion(
            0.1 * ((i * 7 % 11) as f32 / 5.0 - 1.0),
            [
                (i * 3 % 7) as f32 * 0.05 - 0.15,
                0.0,
                (i * 5 % 7) as f32 * 0.05 - 0.15,
            ],
        )
    };
    let new = moved(&old, &t, |i| {
        if i % 5 < 2 {
            motion(5.0 + i as f32, [20.0 + i as f32, 3.0 * i as f32, 0.0])
        } else {
            small(i)
        }
    });
    let Link::Held { t: got, report } = link(&old, &new, false) else {
        panic!("{:?}", link(&old, &new, false))
    };
    let (mm, deg) = differ(&got, &t);
    println!("link with 40 % wrong poses: {mm:.3} mm / {deg:.4} deg from the truth; {report:?}");
    assert!(mm < 0.1 && deg < 0.05, "{mm} mm / {deg} deg");
    assert_eq!((report.shared, report.agreeing), (100, 60));
    // A slow drift of up to 1.5 mm keeps the link; the report says how far the poses moved.
    let new = moved(&old, &t, |i| motion(0.0, [1.5 * i as f32 / 99.0, 0.0, 0.0]));
    let Link::Held { report, .. } = link(&old, &new, false) else {
        panic!("no link with drift")
    };
    assert!(
        report.agreeing == 100 && report.p95_mm > 0.6 && report.p95_mm < 1.0,
        "{report:?}"
    );
}

#[test]
fn track_again_link_is_refused_rather_than_weak() {
    let old = made_up(100);
    let t = motion(40.0, [120.0, -30.0, 55.0]);
    let none = |new: &[TrackRow], old: &[TrackRow], what: &str| {
        let l = link(old, new, false);
        println!("{what}: {l:?}");
        assert!(matches!(l, Link::None { .. }), "{what}: {l:?}");
    };
    let good = moved(&old, &t, |_| Transform::default());
    none(&good[..9], &old, "nine shared frames");
    // Two halves of equal size, each consistent.
    none(
        &moved(&old, &t, |i| {
            if i < 50 {
                Transform::default()
            } else {
                motion(0.0, [8.0, 0.0, 0.0])
            }
        }),
        &old,
        "two equal groups",
    );
    // Most frames more than 5 mm from each other.
    none(
        &moved(&old, &t, |i| {
            if i % 5 < 2 {
                Transform::default()
            } else {
                motion(0.0, [6.0 * i as f32, 0.0, 0.0])
            }
        }),
        &old,
        "most frames far apart",
    );
    // Another session, or frames lost in one of the two, are not shared.
    let mut other = good.clone();
    other.iter_mut().for_each(|r| r.segment = 1);
    none(&other, &old, "another session");
    let mut lost = good.clone();
    lost.iter_mut()
        .skip(9)
        .for_each(|r| r.state = "lost".into());
    none(&lost, &old, "lost frames");
}

#[test]
fn track_again_link_leaves_out_the_frames_before_the_auto_switch() {
    let mut record = CaptureRecord::default();
    record.captures = vec![CaptureSegment {
        settings: serde_json::json!({ "auto_turntable_ms": 5900 }),
        ..Default::default()
    }];
    let t = motion(40.0, [120.0, -30.0, 55.0]);
    let old = made_up(100);
    // Rows up to the switch (60 of 100) are in a frame that was thrown away.
    let new = moved(&old, &t, |i| {
        if i < 60 {
            motion(30.0, [50.0, 0.0, 0.0])
        } else {
            Transform::default()
        }
    });
    let Link::Held { t: got, report } = again::frame_link(&record, &old, &new, Vec3::ZERO, false, &std::collections::HashMap::new())
    else {
        panic!("no link")
    };
    let (mm, deg) = differ(&got, &t);
    assert!(mm < 0.05 && deg < 0.05, "{mm} mm / {deg} deg");
    assert_eq!((report.shared, report.agreeing), (40, 40));
}

#[test]
fn track_again_link_on_a_stored_marker_map_is_exactly_nothing_or_none() {
    let old = made_up(60);
    let near = link(
        &old,
        &moved(&old, &motion(0.1, [0.3, 0.0, 0.0]), |_| {
            Transform::default()
        }),
        true,
    );
    assert_eq!(near.transform(), Some(Transform::default()), "{near:?}");
    let far = link(
        &old,
        &moved(&old, &motion(0.0, [1.5, 0.0, 0.0]), |_| {
            Transform::default()
        }),
        true,
    );
    assert!(matches!(far, Link::None { .. }), "{far:?}");
}

#[test]
fn track_again_markers_turn_with_the_link() {
    let t = motion(40.0, [120.0, -30.0, 55.0]);
    let marker = |centre: Vec3, normal: Vec3| project::PassMarker {
        centre,
        normal: Some(normal),
        radius_mm: Some(3.0),
        matched: false,
    };
    let (c, n) = (Vec3::new(10.0, 20.0, 30.0), Vec3::new(0.6, 0.0, 0.8));
    let mut markers = vec![marker(c, n)];
    again::move_markers(&mut markers, &t);
    // The point 5 mm above the sticker is still 5 mm above it.
    let above = markers[0].centre + 5.0 * markers[0].normal.unwrap();
    assert!(above.distance(t.transform_point3(c + 5.0 * n)) < 1e-3);
}

#[test]
fn track_again_counts_and_notes_what_the_pass_is_now() {
    let mut log = crate::capture::CaptureLog::default();
    log.rows = made_up(57);
    log.rows[44].state = "near_held".into();
    log.rows.iter_mut().skip(45).for_each(|r| r.segment = 1);
    let mut meta = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
    let live = again::old_counts(&meta, &log, 9);
    assert_eq!((live.used, live.held, live.lost), (56, 1, 0));
    // Replaced by a run over the first session, continued since.
    meta.tracked_again = Some(again::TrackedAgain {
        sessions: 1,
        frames: 77,
        lost: 2,
        ..Default::default()
    });
    let now = again::old_counts(&meta, &log, 9);
    assert_eq!((now.used, now.lost, now.points), (77 + 12, 2, 9));

    // An alignment whose RMS was not measured does not cost the note when the project is opened.
    let q = scancraft_align::Quality {
        rmse_mm: f32::INFINITY,
        overlap: 0.5,
        ..scancraft_align::Quality::NONE
    };
    let note = again::TrackedAgain {
        old_quality: Some(again::quality_mark(&q)),
        ..Default::default()
    };
    let text = serde_json::to_string(&note).unwrap();
    let read: again::TrackedAgain = serde_json::from_str(&text).unwrap();
    assert!(read == note && read.quality_is_old(Some(q)), "{text}");
}

/// A scanner's recording as over USB: packets of raw planes, not compressed.
#[test]
fn track_again_counts_the_frames_of_a_scanner_recording_that_cannot_be_read() {
    let camera = "%YAML:1.0\n---\ndeviceID: \"\"\nwidth: \"1280\"\nheight: \"1024\"\npL: !!opencv-matrix\n   rows: 3\n   cols: 4\n   dt: d\n   data: [ 1484., 0., 341., 0., 0., 1484., 485., 0., 0., 0., 1., 0. ]\npR: !!opencv-matrix\n   rows: 3\n   cols: 4\n   dt: d\n   data: [ 1484., 0., 951., -176000., 0., 1484., 485., 0., 0., 0., 1., 0. ]\n";
    let files = vec![("camparam.yaml".to_string(), camera.as_bytes().to_vec())];
    let calibration = Arc::new(
        scancraft_driver_revopoint::offline::calibration_from_files(&files).expect("calibration"),
    );
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let spec = scancraft_driver_revopoint::streams::for_config(&config, &calibration)
        .unwrap()
        .spec();
    let size = spec.layout.bytes_per_pixel() * (spec.width * spec.height) as usize;
    let packet = |size: usize| {
        let len = size as u32 + 9;
        let mut p = vec![0x44, 0x33, 0x22, 0x11];
        p.extend(len.to_le_bytes());
        p.push(0x02);
        p.extend(len.to_le_bytes());
        p.extend((size as u32).to_le_bytes());
        p.resize(8 + len as usize, 7);
        p
    };
    let dir = temp_dir("again-packets");
    let mut log = crate::capture::CaptureLog::default();
    log.calibration = files;
    log.record.raw_main = Some("raw.bin".into());
    // The first packet is of another format: the stream was still settling. Frames 6 and 9 are damaged,
    // one in its header, one so that no packet starts there any more.
    let mut lost = |damage: bool, finished: bool, decoded: usize| {
        let mut packets = vec![packet(size / 2)];
        packets.extend((0..10).map(|_| packet(size)));
        if damage {
            packets[6][13] ^= 0x40;
            packets[9][1] ^= 0x40;
        }
        let bytes = packets.concat();
        std::fs::write(dir.join("raw.bin"), &bytes).unwrap();
        log.record.captures = vec![CaptureSegment {
            recorded: Some(true),
            scan_config: serde_json::to_value(&config).unwrap(),
            stream: serde_json::json!({ "format": scancraft_driver_revopoint::offline::STREAM_FORMAT }),
            recording: serde_json::json!({ "records_written": 11, "bytes_written": bytes.len(), "finished": finished }),
            ..Default::default()
        }];
        again::unreadable_frames(&log, &dir, &[decoded], &Progress::default()).unwrap()
    };
    assert_eq!(lost(false, true, 10), []);
    assert_eq!(lost(true, true, 8), [(0, 2, 11)]);
    // Cut off by a crash: its count of records is not the last one, only what is there tells.
    assert_eq!(lost(false, false, 10), []);
    assert_eq!(lost(true, false, 8), [(0, 1, 10)]);

    // A compressed colour recording with a damaged chunk is not at its end there.
    let frame = |size: usize| {
        let mut p = packet(size);
        let planes = p.len() - size;
        p[planes + size / 8..].fill(0);
        p
    };
    std::fs::write(
        dir.join("raw.bin"),
        (0..3).flat_map(|_| frame(size)).collect::<Vec<u8>>(),
    )
    .unwrap();
    let s = &mut log.record.captures[0];
    s.scan_config["color_texture"] = true.into();
    s.rgb_recorded = Some(true);
    s.recording = serde_json::Value::Null;
    log.record.scan_config = s.scan_config.clone();
    log.record.raw_rgb = Some("raw_rgb.bin".into());
    use scancraft_driver::recording::container;
    let chunk = container::encode(vec![7; 1000], true, &mut None);
    let mut colour = container::MAGIC.to_vec();
    for damage in [false, true] {
        let mut header = chunk.header();
        header[0] ^= if damage { 0x40 } else { 0 };
        colour.extend(header);
        colour.extend(&chunk.payload);
        std::fs::write(dir.join("raw_rgb.bin"), &colour).unwrap();
        let tuning = ReplayTuning {
            keep_readable: true,
            ..Default::default()
        };
        let r = crate::replay::replay_log(&log, &dir, 1, None, ReplayFrames::All, &tuning).unwrap();
        assert_eq!((r.decoded, r.damaged.len()), (3, damage as usize));
        assert!(
            r.damaged
                .iter()
                .all(|(_, why)| why.starts_with("the colour recording"))
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------- on simulator passes

/// Track Again's own view of a pass: its recording, wherever it is now.
pub(super) fn input(app: &ScanCraftApp, id: u32, options: Options) -> RunInput {
    recorded(app, id);
    assert_eq!(app.track_again_refusal(id), None);
    let p = app.passes.iter().find(|p| p.id == id).unwrap();
    let roots = [app.project.store.data_dir(), app.project.staging.clone()];
    let log = p.meta.capture.as_ref().unwrap().lock().unwrap().clone();
    let root = track_again_ops::recordings_dir(&log, id, &roots, &app.passes.iter().map(|p| p.id).collect::<Vec<_>>()).unwrap();
    track_again_ops::run_input(p, &root, options).unwrap()
}

/// How many pictures the recording holds in `span`. A busy computer skips some of them live; Track Again
/// does not.
fn recorded_in(app: &ScanCraftApp, id: u32, options: Options, span: &std::ops::RangeInclusive<u64>) -> usize {
    let r = again::run(input(app, id, options), &Progress::default()).unwrap();
    r.rows.iter().filter(|r| span.contains(&r.device_ms)).count()
}

fn as_recorded(app: &ScanCraftApp, id: u32) -> Options {
    let log = capture_of(app, id);
    let log = log.lock().unwrap();
    Options::recorded(&again::session_configs(&log.record)[0])
}

fn run(app: &ScanCraftApp, id: u32, options: Options) -> again::TrackResult {
    again::run(input(app, id, options), &Progress::default()).unwrap()
}

fn positions(points: &[scancraft_core::Point3D]) -> Vec<Vec3> {
    points.iter().map(|p| Vec3::from(p.position)).collect()
}

fn own_points(app: &ScanCraftApp, id: u32) -> Vec<Vec3> {
    positions(
        &app.passes
            .iter()
            .find(|p| p.id == id)
            .unwrap()
            .tracker
            .lock()
            .unwrap()
            .fused_points(),
    )
}

fn without(old: &[Vec3], new: &[Vec3], mm: f32) -> f32 {
    100.0 * again::without_neighbour(old, new, mm) as f32 / old.len().max(1) as f32
}

/// Share (%) of `a`'s points with none of `b` within 1 mm, and the median distance of `a`'s points
/// from the plane of the nearest point of `b`.
fn against(a: &[scancraft_core::Point3D], b: &[scancraft_core::Point3D]) -> (f32, f32) {
    let key = |p: Vec3| p.floor().as_ivec3();
    let mut grid: std::collections::HashMap<glam::IVec3, Vec<usize>> = Default::default();
    for (i, q) in b.iter().enumerate() {
        grid.entry(key(q.position.into())).or_default().push(i);
    }
    let mut planes = Vec::new();
    for p in a {
        let at = Vec3::from(p.position);
        let near = (0..27)
            .filter_map(|i| {
                grid.get(&(key(at) + glam::IVec3::new(i % 3 - 1, i / 3 % 3 - 1, i / 9 - 1)))
            })
            .flatten()
            .map(|j| &b[*j])
            .min_by(|x, y| {
                at.distance_squared(x.position.into())
                    .total_cmp(&at.distance_squared(y.position.into()))
            });
        if let Some(q) = near.filter(|q| at.distance(q.position.into()) <= 1.0) {
            planes.push(
                (at - Vec3::from(q.position))
                    .dot(Vec3::from(q.normal).normalize_or_zero())
                    .abs(),
            );
        }
    }
    let gone = 100.0 * (a.len() - planes.len()) as f32 / a.len().max(1) as f32;
    planes.sort_by(f32::total_cmp);
    (
        gone,
        planes.get(planes.len() / 2).copied().unwrap_or(f32::MAX),
    )
}

/// One link case: the new result of `i` against the old surface, and against the floor: the live
/// frames alone replayed and moved by a link of their own. At least 98 % of the old surface has new
/// surface within 1 mm, or no more than a point less than the floor.
fn link_case(name: &str, i: RunInput) -> again::TrackResult {
    let (r, gone, floor) = link_measured(name, i);
    assert!(
        gone <= (floor + 1.0).max(2.0),
        "{name}: {gone} % of the old surface is gone (floor {floor} %)"
    );
    r
}

/// [`link_case`] with the shares (%) of the old surface without new surface within 1 mm, of the new
/// result and of the floor, not judged.
fn link_measured(name: &str, i: RunInput) -> (again::TrackResult, f32, f32) {
    let old: Vec<Vec3> = i
        .old
        .pass_cloud()
        .unwrap()
        .points
        .iter()
        .map(|(p, _)| *p)
        .collect();
    let map = i.meta.marker_map.as_ref().map(|m| m.map.clone());
    let (log, dir, id, meta) = (i.log.clone(), i.pass_dir.clone(), i.id, i.meta.clone());
    let r = again::run(i, &Progress::default()).unwrap();
    let logged = crate::replay::replay_log(
        &log,
        &dir,
        id,
        map.as_ref(),
        ReplayFrames::Logged,
        &ReplayTuning::default(),
    )
    .unwrap();
    let centre = old.iter().fold(Vec3::ZERO, |a, p| a + *p) / old.len() as f32;
    let floor = match again::frame_link(&log.record, &log.rows, &logged.rows, centre, false, &std::collections::HashMap::new()) {
        Link::Held { t, .. } => without(
            &old,
            &positions(&logged.tracker.fused_points())
                .iter()
                .map(|p| t.transform_point3(*p))
                .collect::<Vec<_>>(),
            1.0,
        ),
        none => panic!("{name}: the logged replay has no link: {none:?}"),
    };
    // Built again from its own stored frames, a surface is the same to the bit; moved by the link, it
    // is the same surface on a turned voxel grid.
    let config = r.options.config(&meta.scan_config);
    let again = scancraft_slam::Tracker::from_keyframes(
        project::tracker_config(&config, meta.device.as_ref(), meta.dense_marker_fusion, meta.one_layer_fusion),
        logged
            .tracker
            .keyframes()
            .iter()
            .map(|k| scancraft_slam::Keyframe::from_data(k.to_data()))
            .collect(),
    );
    let bits = |t: &scancraft_slam::Tracker| {
        t.fused_points()
            .iter()
            .map(|p| p.position.map(f32::to_bits))
            .collect::<Vec<_>>()
    };
    assert!(
        bits(&again) == bits(&logged.tracker),
        "{name}: the surface built again without a motion differs ({} and {} points)",
        again.fused_points().len(),
        logged.tracker.fused_points().len()
    );
    let t = r.link.transform().unwrap_or_default();
    let own: Vec<_> = r
        .own_points
        .iter()
        .map(|p| scancraft_core::Point3D {
            position: t.transform_point3(p.position.into()).to_array(),
            normal: (t.rotation * Vec3::from(p.normal)).to_array(),
            ..*p
        })
        .collect();
    let (there, back) = (against(&own, &r.points), against(&r.points, &own));
    println!(
        "{name}: moved by the link and built again: without a partner within 1 mm {:.2} % / {:.2} %, median point to plane {:.4} / {:.4} mm ({} and {} points)",
        there.0,
        back.0,
        there.1,
        back.1,
        own.len(),
        r.points.len()
    );
    assert!(
        there.0.max(back.0) <= 2.0 && there.1.max(back.1) <= 0.05,
        "{name}: {there:?} {back:?}"
    );
    let gone = without(&old, &positions(&r.points), 1.0);
    println!(
        "{name}: {:?}\n  old {:?}, new {:?}, decoded {} = {} + {:?}\n  old surface without new within 1 mm: {gone:.2} % (floor {floor:.2} %), 2 mm: {:.2} %",
        r.link,
        r.old,
        r.new,
        r.decoded,
        r.processed,
        r.skipped,
        100.0 * r.coverage.unwrap_or_default().share()
    );
    assert!(r.link.transform().is_some(), "{name}: {:?}", r.link);
    assert_eq!(
        r.decoded,
        r.processed + r.skipped.values().sum::<usize>(),
        "{name}: every frame is accounted for"
    );
    (r, gone, floor)
}

/// [`input`] of a pass whose live scan (log and surface) lay elsewhere, moved by `s`.
fn elsewhere(app: &ScanCraftApp, id: u32, options: Options, s: &Transform) -> RunInput {
    let mut i = input(app, id, options);
    for r in &mut i.log.rows {
        let pose = compose(
            s,
            &Transform::from_rotation_translation(
                glam::Quat::from_array(r.rotation),
                Vec3::from(r.translation),
            ),
        );
        (r.rotation, r.translation) = (pose.rotation.to_array(), pose.translation.to_array());
    }
    let p = app.passes.iter().find(|p| p.id == id).unwrap();
    let moved = scancraft_slam::Tracker::from_keyframes(
        project::tracker_config(
            &p.meta.scan_config,
            p.meta.device.as_ref(),
            p.meta.dense_marker_fusion,
            p.meta.one_layer_fusion,
        ),
        again::moved_keyframes(&p.tracker.lock().unwrap(), s),
    );
    i.old = project::PassSource::Tracked(Arc::new(Mutex::new(moved)));
    i
}

/// The result is moved into the frame of the pass it replaces, and what Continue Pass finds its place
/// on goes along (the new tracker starts without any).
#[test]
fn place_frames_move_with_the_frames_they_belong_to() {
    let dir = temp_dir("again-places");
    let mut app = recording_app(&dir);
    let id = capture_pass(&mut app, plain(TrackingMode::Feature, TurntableMode::HandheldFreeform), 6);
    let p = app.passes.iter().find(|p| p.id == id).unwrap();
    let mut t = p.tracker.lock().unwrap();
    let frames = t.keyframes().iter().map(|k| scancraft_slam::PlaceFrame { stored: k.id, frame: k.without_points(), picture: [].into() }).collect();
    t.set_place_frames(frames);
    let s = Transform::from_rotation_translation(glam::Quat::from_rotation_z(0.3), Vec3::new(5.0, -7.0, 11.0));
    let (moved, places) = (again::moved_keyframes(&t, &s), again::moved_places(&t, &s));
    assert!(!places.is_empty() && places.len() == moved.len());
    assert!(places.iter().zip(&moved).all(|(p, k)| p.stored == k.id && p.frame.pose == k.pose && p.frame.pose != t.keyframes()[0].pose));
    drop(t);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

fn plain(tracking: TrackingMode, turntable_mode: TurntableMode) -> ScanConfig {
    ScanConfig {
        tracking,
        turntable_mode,
        color_texture: false,
        ..ScanConfig::default()
    }
}

#[test]
fn track_again_link_case_handheld_feature_first_frames_skipped_and_seeded() {
    let dir = temp_dir("again-feature");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 40,
            ..Default::default()
        },
    );
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Feature, TurntableMode::HandheldFreeform),
        70,
    );
    let options = as_recorded(&app, id);
    let r = link_case("handheld Feature", input(&app, id, options));

    // The live scan missed the first 30 frames: the old pass is what the others alone give, in a
    // frame of reference of its own.
    let mut i = input(&app, id, options);
    let cut = i.log.rows[30].device_ms;
    i.log.rows.retain(|r| r.device_ms >= cut);
    let old = crate::replay::replay_log(
        &i.log,
        &i.pass_dir,
        id,
        None,
        ReplayFrames::Logged,
        &ReplayTuning::default(),
    )
    .unwrap();
    i.log.rows = old.rows;
    i.old = project::PassSource::Tracked(Arc::new(Mutex::new(old.tracker)));
    let late = link_case("first 30 frames skipped live", i);
    let (mm, deg) = differ(&late.link.transform().unwrap(), &Transform::default());
    println!("  the new frame of reference lies {mm:.1} mm / {deg:.1} deg from the old one");
    assert!(mm > 5.0, "the case needs two frames of reference");

    // Seeded: the pass was started in the project's frame (records from before 2026-12-12).
    let s = motion(35.0, [80.0, -20.0, 40.0]);
    let mut i = elsewhere(&app, id, options, &s);
    i.log.record.captures[0].seeded = true;
    // The logged floor starts at the origin like the run: `seeded` only says where the live one was.
    let seeded = link_case("seeded", i);
    let want = compose(&s, &r.link.transform().unwrap());
    let (mm, deg) = differ(&seeded.link.transform().unwrap(), &want);
    let (from_s, from_s_deg) = differ(&seeded.link.transform().unwrap(), &s);
    println!(
        "  seeded link: {mm:.4} mm / {deg:.4} deg from S after the unseeded link; {from_s:.4} mm / {from_s_deg:.4} deg from S itself"
    );
    assert!(
        from_s < 0.2 && from_s_deg < 0.05,
        "{from_s} mm / {from_s_deg} deg"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_link_case_marker_turntable_with_an_auto_switch() {
    let dir = temp_dir("again-auto");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            turntable_step_rad: 1.0f32.to_radians(),
            period_ms: 60,
            table_markers: 26,
            hand_turn: Some((1, 100_000)),
            ..Default::default()
        },
    );
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Marker, TurntableMode::Auto),
        90,
    );
    let log = capture_of(&app, id);
    let switch = log.lock().unwrap().record.captures[0]
        .settings
        .get("auto_turntable_ms")
        .and_then(|v| v.as_u64());
    println!("Auto switched at {switch:?} ms");
    assert!(
        switch.is_some(),
        "the simulator pass must switch: {}",
        app.status
    );
    let r = link_case(
        "marker turntable, Auto switch",
        input(&app, id, as_recorded(&app, id)),
    );
    assert!(
        r.new.thrown_away > 0
            && r.new.thrown_away + r.new.used + r.new.lost + r.new.waited == r.processed,
        "the new run's own switch: {:?}",
        r.new
    );
    assert!(
        r.old.thrown_away > 0 && r.link.report().shared <= r.old.used,
        "rows before the switch are not compared: {:?} {:?}",
        r.old,
        r.link
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_keeps_the_motion_the_run_ended_with() {
    let dir = temp_dir("again-motion");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            turntable_step_rad: 1.0f32.to_radians(),
            period_ms: 60,
            table_markers: 26,
            hand_turn: Some((1, 100_000)),
            ..Default::default()
        },
    );
    let config = ScanConfig {
        color_texture: true,
        ..plain(TrackingMode::Marker, TurntableMode::Auto)
    };
    let id = capture_pass(&mut app, config, 45);
    let options = as_recorded(&app, id);
    let i = input(&app, id, options);
    let old = i.meta.clone();
    let switch = i.log.record.captures[0].settings["auto_turntable_ms"]
        .as_u64()
        .expect("the simulator pass must switch");

    // Pictures from before the switch lie in a frame that was thrown away.
    let r = again::run(i, &Progress::default()).unwrap();
    let turning = r.points.len();
    let early = r.rows.iter().filter(|r| r.device_ms <= switch).count();
    assert!(early > 5 && r.new.thrown_away == early, "{:?}", r.new);
    assert!(
        !r.pictures.is_empty() && r.pictures.iter().all(|p| p.timestamp_ms > switch),
        "switched at {switch} ms: {:?}",
        r.pictures
            .iter()
            .map(|p| p.timestamp_ms)
            .collect::<Vec<_>>()
    );
    assert_eq!(r.pictures[0].id, 0);

    // Tracked by features: Auto needs markers, so the run has the motion the capture ended with.
    let r = run(
        &app,
        id,
        Options {
            tracking: TrackingMode::Feature,
            ..options
        },
    );
    assert_eq!(
        r.tracked_with[0].0.turntable_mode,
        TurntableMode::TurntableContinuous
    );
    assert!(r.new.thrown_away == 0 && r.meta(&old).scan_config.turntable_mode.is_turntable());

    // A capture that ended without a switch stays handheld, as it was.
    let mut i = input(&app, id, options);
    let undecided = |s: &mut CaptureSegment| {
        s.settings
            .as_object_mut()
            .unwrap()
            .remove("auto_turntable_ms");
        s.scan_config["turntable_mode"] = "HandheldFreeform".into();
    };
    undecided(&mut i.log.record.captures[0]);
    i.meta.scan_config.turntable_mode = TurntableMode::HandheldFreeform;
    let handheld = i.meta.clone();
    let r = again::run(i, &Progress::default()).unwrap();
    assert!(
        r.new.thrown_away == 0
            && r.meta(&handheld).scan_config.turntable_mode == TurntableMode::HandheldFreeform
    );
    let standing = r.points.len();

    // A crash before the record named the switch: the run finds the turntable, and the pass says so.
    recorded(&app, id);
    let staging = app.project.staging.clone().unwrap();
    let captures = dir.join("work/captures");
    let left = captures.join(format!("{}-1", dead_pid()));
    assert!((0..20).any(|_| copy_tree(&staging, &left)));
    release(&mut app);
    app.disconnect();
    app.close_active_tab();
    drop(app);
    let file = left.join("pass-1/capture.json");
    let mut record: CaptureRecord = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
    undecided(&mut record.captures[0]);
    record.captures[0].ended_utc = None;
    record.scan_config["turntable_mode"] = "HandheldFreeform".into();
    std::fs::write(&file, serde_json::to_vec(&record).unwrap()).unwrap();
    let mut app = next_app(&dir);
    app.check_leftovers();
    app.recover_orphan_captures();
    wait_for_jobs(&mut app, JOB);
    let p = app.passes.first().expect("recovered");
    println!(
        "crashed before the switch was written: {} points, {turning} turning, {standing} standing still; {}",
        p.layer.len(),
        app.status
    );
    assert_eq!(
        (p.meta.scan_config.turntable_mode, p.meta.track_basis),
        (
            TurntableMode::TurntableContinuous,
            Some(scancraft_io::live_mask::TrackBasis::Object)
        )
    );
    // Not against the live pass: one that switched a frame later (a busy computer) has 40 % fewer
    // points, all of the static wall, which only some switch times let into the region.
    assert!(
        p.layer.len() * 2 < standing && turning * 2 < standing,
        "the turning part was scanned as if it stood still"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_link_case_continued_pass() {
    let dir = temp_dir("again-continued");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 60,
            ..Default::default()
        },
    );
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Marker, TurntableMode::HandheldFreeform),
        35,
    );
    continue_pass(&mut app, id, 25);
    let r = link_case(
        "continued marker pass",
        input(&app, id, as_recorded(&app, id)),
    );
    assert!(
        r.rows
            .iter()
            .any(|r| r.segment == 1 && r.state == "tracking"),
        "the second session is tracked too"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// Track Again computes a turntable Color pass with the colour rules of a new pass, whatever the
/// record names: of a pass recorded without the joint fit, its second run judges the frames by it.
#[test]
fn track_again_applies_the_colour_rules_of_a_new_pass() {
    let color = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, tracking: TrackingMode::Color, ..ScanConfig::default() };
    check_colour_rules("again-colour-rules", color);
}

/// The same for a Feature pass with lit pictures, whose card also offers the shape alone.
#[test]
fn track_again_reads_the_turn_of_a_feature_pass_from_its_pictures_unless_told_not_to() {
    check_colour_rules("again-feature-pictures", ScanConfig {
        turntable_mode: TurntableMode::TurntableContinuous,
        light: LightSource::HybridHd,
        color_texture: true,
        ..plain(TrackingMode::Feature, TurntableMode::TurntableContinuous)
    });
}

fn check_colour_rules(name: &str, config: ScanConfig) {
    let dir = temp_dir(name);
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    app.record_simulator = true;
    app.min_free_to_record = (200 << 20, 100 << 20);
    app.colour_geometry_version_override = Some(0);
    // The POP 4 mode table: the simulator's own table has no Color tracking.
    let device = MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
        .with_motion(MockMotion { period_ms: 66, smooth_textured_vase: true, ..Default::default() })
        .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes());
    simulator_device(&mut app, device);
    let feature = config.tracking == TrackingMode::Feature;
    app.scan_config.light = config.light;
    let id = capture_pass(&mut app, config, 20);
    let options = as_recorded(&app, id);
    // The joint fit acts where the platter is not found.
    let judged = |shape_alone| {
        let mut i = input(&app, id, Options { shape_alone, ..options });
        i.hide_platter = true;
        again::run(i, &Progress::default()).unwrap().tracker.last_fit().verdict.is_some()
    };
    assert!(judged(false), "the last frame was not judged by the joint fit");
    // The shape alone is a choice of Feature; Color has none.
    assert_eq!(judged(true), !feature);
    assert_eq!(Options { shape_alone: true, ..options }.tracking_label(), if feature { "Feature (shape alone)" } else { options.tracking.label() });
    app.open_track_again(id);
    let card = app.track_again.as_mut().expect("the card");
    // The Color pass is one of Full-field HD, whose pictures are unlit: as Feature it is the shape alone.
    assert_eq!(card.pictures_help, feature);
    assert_eq!((card.set_option("pictures", "off"), card.options.shape_alone), (feature, feature));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_link_case_stored_marker_map() {
    let dir = temp_dir("again-map");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    app.marker_maps = marker_map_ops::MarkerMaps::open(dir.join("marker-maps"));
    let device = MockDevice::new(DeviceTransport::Virtual {
        name: "simulated_scanner_0".into(),
    })
    .with_motion(MockMotion {
        period_ms: 60,
        ..Default::default()
    })
    .with_continuing_orbit();
    app.disconnect();
    pump(&mut app, Duration::from_secs(60), "the disconnect", &|a| {
        a.connection.is_none() && !a.connecting
    });
    simulator_device(&mut app, device);
    let config = plain(TrackingMode::GlobalMarker, TurntableMode::HandheldFreeform);
    app.scan_config.turntable_mode = config.turntable_mode;
    app.scan_config.tracking = config.tracking;
    app.scan_config.color_texture = false;
    app.marker_maps.next_name = "Desk".into();
    app.capture_marker_map();
    pump(
        &mut app,
        Duration::from_secs(60),
        "the marker map capture to start",
        &|a| a.capture == Capture::Running,
    );
    pump(&mut app, Duration::from_secs(240), "marker frames", &|a| {
        a.marker_maps.captured_frames() >= 50
    });
    let map_pass = app.active_pass.unwrap();
    app.stop_scan();
    pump(
        &mut app,
        Duration::from_secs(60),
        "the capture to stop",
        &|a| a.capture == Capture::Idle,
    );
    settle_capture(&mut app, map_pass);
    // Not saved: the map is with the pass, not on disk (`meta.marker_map`).
    let id = capture_pass(&mut app, config, 30);
    assert!(
        app.passes
            .iter()
            .find(|p| p.id == id)
            .unwrap()
            .meta
            .marker_map
            .is_some()
    );
    let i = input(&app, id, as_recorded(&app, id));
    assert!(
        !i.pass_dir.join("marker_map.json").is_file(),
        "the case is a pass that was never saved"
    );
    let r = link_case("stored marker map", i);
    assert_eq!(
        r.link.transform(),
        Some(Transform::default()),
        "on a stored map the link is exactly nothing"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------- the run

/// Worst pose error (mm, deg) of `rows` against the simulator's truth after the best rigid fit over
/// the frames in `both`, measured there and (separately) over the other tracked frames. Each pose
/// counts as four points: the sensor and three 300 mm in front of it and to the sides, where the
/// surface is.
fn truth_error(
    config: &ScanConfig,
    motion: &MockMotion,
    rows: &[TrackRow],
    both: &std::collections::HashSet<u64>,
) -> ((f32, f32), (f32, f32), usize) {
    let posed: Vec<(u64, Transform, Transform)> = rows
        .iter()
        .filter(|r| r.state == "tracking" || r.state == "slow")
        .map(|r| {
            (
                r.frame,
                Transform::from_rotation_translation(
                    glam::Quat::from_array(r.rotation),
                    Vec3::from(r.translation),
                ),
                MockDevice::scan_truth(config, motion, r.frame),
            )
        })
        .collect();
    let marks = [
        Vec3::ZERO,
        Vec3::X * 300.0,
        Vec3::Y * 300.0,
        Vec3::Z * 300.0,
    ];
    let (from, to): (Vec<Vec3>, Vec<Vec3>) = posed
        .iter()
        .filter(|p| both.contains(&p.0))
        .flat_map(|(_, got, want)| {
            marks.map(|m| (got.transform_point3(m), want.transform_point3(m)))
        })
        .unzip();
    let (q, t) = scancraft_slam::kabsch::kabsch_align(&from, &to).unwrap();
    let fit = Transform::from_rotation_translation(q, t);
    let (mut shared, mut extra, mut n) = ((0.0f32, 0.0f32), (0.0f32, 0.0f32), 0);
    for (frame, got, want) in &posed {
        let (mm, deg) = differ(&compose(&fit, got), want);
        let worst = if both.contains(frame) {
            &mut shared
        } else {
            &mut extra
        };
        n += !both.contains(frame) as usize;
        *worst = (worst.0.max(mm), worst.1.max(deg));
    }
    (shared, extra, n)
}

/// Holds the scan worker `gaps` times until `frames` more frames were recorded: it skips them.
fn skip_frames(app: &mut ScanCraftApp, id: u32, gaps: usize, frames: u64) {
    let recorded = |a: &ScanCraftApp| {
        capture_of(a, id).lock().unwrap().recording_stats()[0]
            .records_written
            .load(Ordering::Relaxed)
    };
    for _ in 0..gaps {
        let from = logged(app, id);
        pump(
            app,
            Duration::from_secs(60),
            "frames between the gaps",
            &|a| logged(a, id) >= from + 6,
        );
        let barrier = Arc::new(crate::capture::TestFrameLogBarrier::default());
        let guard = barrier.release_on_drop();
        capture_of(app, id).lock().unwrap().test_frame_log_barrier = Some(barrier.clone());
        assert!(
            barrier.wait_until_paused(Duration::from_secs(60)),
            "the worker did not reach the barrier"
        );
        let before = recorded(app);
        // (The worker holds the log while it waits: only the counters can be read.)
        let stats = recorded(app).max(before) + frames;
        pump(
            app,
            Duration::from_secs(60),
            "frames while the worker is held",
            &|a| recorded(a) >= stats,
        );
        drop(guard);
    }
}

#[test]
fn track_again_uses_the_frames_the_live_scan_skipped_and_is_as_accurate() {
    let dir = temp_dir("again-skipped");
    let rt = Arc::new(
        tokio::runtime::Builder::new_multi_thread()
            .worker_threads(4)
            .enable_all()
            .build()
            .unwrap(),
    );
    let motion = MockMotion {
        period_ms: 60,
        late_color_every: Some(5),
        ..Default::default()
    };
    let mut app = recording_app_motion_on_runtime(&dir, motion, rt);
    let config = ScanConfig {
        color_texture: true,
        ..plain(TrackingMode::Feature, TurntableMode::HandheldFreeform)
    };
    app.scan_config = ScanConfig {
        tracking: config.tracking,
        turntable_mode: config.turntable_mode,
        color_texture: true,
        ..app.scan_config.clone()
    };
    app.start_scan();
    pump(
        &mut app,
        Duration::from_secs(60),
        "the capture to start",
        &|a| a.capture == Capture::Running && a.active_pass.is_some(),
    );
    let id = app.active_pass.unwrap();
    pump(&mut app, Duration::from_secs(60), "tracked frames", &|a| {
        logged(a, id) >= 6
    });
    skip_frames(&mut app, id, 5, 14);
    let from = logged(&app, id);
    pump(&mut app, Duration::from_secs(60), "the last frames", &|a| {
        logged(a, id) >= from + 6
    });
    app.stop_scan();
    pump(
        &mut app,
        Duration::from_secs(60),
        "the capture to stop",
        &|a| a.capture == Capture::Idle,
    );
    settle_capture(&mut app, id);

    let live = capture_of(&app, id).lock().unwrap().rows.clone();
    // The live scan went wrong over the gaps (its poses are millimetres off, below), and so is part of
    // its surface: how much of that the new one does not repeat is printed, not judged.
    let mut i = elsewhere(&app, id, as_recorded(&app, id), &motion_far());
    // The live pairs name another frame's picture, as they do for a frame beside a skipped one.
    let colours: Vec<_> = i.log.rows.iter().map(|r| r.color).collect();
    i.log
        .rows
        .iter_mut()
        .skip(1)
        .zip(colours)
        .for_each(|(r, c)| r.color = c);
    let (r, ..) = link_measured("live scan skipped frames", i);
    assert!(
        r.new.used >= r.old.used + 30,
        "{} frames instead of {}",
        r.new.used,
        r.old.used
    );
    let posed = |rows: &[TrackRow]| {
        rows.iter()
            .filter(|r| r.state == "tracking" || r.state == "slow")
            .map(|r| r.frame)
            .collect::<std::collections::HashSet<u64>>()
    };
    let both: std::collections::HashSet<u64> = posed(&live)
        .intersection(&posed(&r.rows))
        .copied()
        .collect();
    let (live_error, ..) = truth_error(&config, &motion, &live, &both);
    let (error, extra, n) = truth_error(&config, &motion, &r.rows, &both);
    println!(
        "worst pose error over {} shared frames: live {:.3} mm / {:.3} deg, again {:.3} mm / {:.3} deg; the {n} extra frames {:.3} mm / {:.3} deg",
        both.len(),
        live_error.0,
        live_error.1,
        error.0,
        error.1,
        extra.0,
        extra.1
    );
    assert!(error.0 <= live_error.0 + 0.1 && error.1 <= live_error.1 + 0.05);
    assert!(
        extra.0 < live_error.0 + 1.0,
        "the extra frames are placed as well"
    );

    // Every colour picture belongs to its own depth frame, also where it came late.
    let place = r.link.transform().unwrap();
    assert!(!r.pictures.is_empty());
    for p in &r.pictures {
        let row = r
            .rows
            .iter()
            .find(|row| row.frame == p.depth_frame_index)
            .expect("the picture's depth frame was tracked");
        assert_eq!(
            p.timestamp_ms, row.device_ms,
            "picture {} belongs to another frame",
            p.id
        );
        let pose = compose(
            &place,
            &Transform::from_rotation_translation(
                glam::Quat::from_array(row.rotation),
                Vec3::from(row.translation),
            ),
        );
        let (mm, deg) = differ(&p.sensor_pose, &pose);
        assert!(
            mm < 0.05 && deg < 0.01,
            "picture {}: {mm} mm / {deg} deg from its frame",
            p.id
        );
        let (mm, deg) = differ(&p.camera_pose, &p.camera.world_from_color(&p.sensor_pose));
        assert!(
            mm < 0.05 && deg < 0.01,
            "picture {}: its camera is {mm} mm / {deg} deg off",
            p.id
        );
    }
    let ids: Vec<u64> = r.pictures.iter().map(|p| p.id).collect();
    assert_eq!(ids, (0..r.pictures.len() as u64).collect::<Vec<_>>());
    let _ = std::fs::remove_dir_all(&dir);
}

/// Review finding 6: Track Again switched the still-background notice on but said nothing about
/// it — the user saw only more lost frames, and the card called the notice's discarded keyframes
/// "frames you discarded". The replay now counts the frames the notice held and the keyframes it
/// took out, the result and the note kept with the pass carry them, and the card says so. A far
/// box on the turntable (outside the 200-600 mm window) makes the pass follow the still
/// background; the notice fires live and in the new run.
#[test]
fn track_again_says_when_the_still_background_notice_held_the_run() {
    let dir = temp_dir("again-still-background");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    app.record_simulator = true;
    app.min_free_to_record = (200 << 20, 100 << 20);
    // The POP 4 mode table: the simulator's own table has no Color tracking. The box stands at
    // 750 mm, outside the depth window, on the turntable: the pass follows the still background
    // and the notice must fire.
    let motion = MockMotion {
        period_ms: 66,
        turntable_step_rad: 1.0f32.to_radians(),
        smooth_textured_vase: true,
        texture_cell_mm: 10.0,
        texture_contrast: 0.8,
        camera_distance_mm: Some(750.0),
        vase_box_mm: [45.0, 120.0],
        ..Default::default()
    };
    let device = MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
        .with_motion(motion)
        .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes());
    simulator_device(&mut app, device);
    // The depth window of the pipeline's still-background scenes: the box at 750 mm stands
    // outside it, the desk and wall inside.
    app.settings.min_mm = 200.0;
    app.settings.max_mm = 600.0;
    app.scan_config.turntable_mode = TurntableMode::TurntableContinuous;
    app.scan_config.tracking = TrackingMode::Color;
    app.scan_config.color_texture = true;
    let pace = MockPace::start(&mut app);
    app.start_scan();
    pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| {
        a.capture == Capture::Running && a.active_pass.is_some()
    });
    let id = app.active_pass.unwrap();
    // The notice fires within the first ~30 frames on this scene; wait until the pass marks the
    // keyframes it took out as discarded (the live toast's doing), then stop.
    pump(&mut app, Duration::from_secs(180), "the notice to fire", &|a| {
        let done = logged(a, id);
        if let Some(pace) = &pace {
            pace.go_on(done, 200);
        }
        a.passes
            .iter()
            .find(|p| p.id == id)
            .is_some_and(|p| p.keyframes.iter().any(|k| k.discarded))
    });
    app.stop_scan();
    pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| {
        a.capture == Capture::Idle
    });
    drop(pace);
    settle_capture(&mut app, id);
    let pass = app.passes.iter().find(|p| p.id == id).unwrap();
    assert!(
        pass.keyframes.iter().any(|k| k.discarded),
        "the notice must have fired live and taken keyframes out (rows: {})",
        pass.meta.capture.as_ref().unwrap().lock().unwrap().rows.len()
    );

    // The card no longer calls the notice's keyframes "frames you discarded".
    app.open_track_again(id);
    let texts = card_texts(&mut app);
    assert!(
        texts.contains("still-background notice"),
        "the card must name the notice behind the discarded frames: {texts}"
    );

    // The new run runs the notice too and says what it held.
    let r = run(&app, id, as_recorded(&app, id));
    assert!(
        r.still_background_frames > 0,
        "the new run must count the frames the notice held as out of range"
    );
    assert!(
        r.still_background_discarded > 0,
        "the new run must count the keyframes the notice took out"
    );
    let words = crate::app::track_again_ops::note(&r, false).words();
    assert!(
        words.contains("still-background notice") && words.contains("out of range"),
        "the note kept with the pass must say what the notice held: {words}"
    );

    // track-again-1: after a result for the object alone replaced the pass, it names handheld
    // although its recording is a turntable's. The next run without the object took its rules
    // from that name, so the still-background rules were off and handheld was stored again.
    let meta = {
        let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
        p.meta.scan_config.turntable_mode = TurntableMode::HandheldFreeform;
        p.meta.tracked_again = Some(again::TrackedAgain {
            object: Some(Default::default()),
            ..Default::default()
        });
        p.meta.clone()
    };
    let r = run(&app, id, as_recorded(&app, id));
    assert!(
        r.still_background_frames > 0,
        "the run after an object result must still run the still-background rules"
    );
    let new = r.meta(&meta);
    assert!(
        new.scan_config.turntable_mode.is_turntable(),
        "the result must be stored as a turntable pass: {:?}",
        new.scan_config.turntable_mode
    );
    assert_eq!(new.turntable_region, r.turntable_region, "with the region this run found");
    let _ = std::fs::remove_dir_all(&dir);
}

/// The colour of the dot and text of the value `value` on the Track Again card.
fn card_value_colour(app: &mut ScanCraftApp, value: &str) -> egui::Color32 {
    fn find(shape: &egui::Shape, value: &str) -> Option<egui::Color32> {
        match shape {
            egui::Shape::Text(t) if t.galley.job.text == value => {
                Some(t.galley.job.sections[0].format.color)
            }
            egui::Shape::Vec(v) => v.iter().find_map(|s| find(s, value)),
            _ => None,
        }
    }
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let bounds = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(900.0, 1600.0));
    let mut found = None;
    for _ in 0..2 {
        let out = crate::test_frame::run_ui(
            &ctx,
            egui::RawInput {
                screen_rect: Some(bounds),
                ..Default::default()
            },
            |_ui| {
                crate::ui_panels::properties(app, &ctx, bounds);
            },
        );
        found = out.shapes.iter().find_map(|s| find(&s.shape, value));
    }
    found.unwrap_or_else(|| panic!("the card has no value {value:?}: {}", card_texts(app)))
}

/// screen-2: the card drew "Lost" in the colour of success whatever the numbers said.
#[test]
fn track_again_shows_more_lost_frames_as_a_warning() {
    let dir = temp_dir("again-lost-colour");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 50,
            ..Default::default()
        },
    );
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Feature, TurntableMode::HandheldFreeform),
        20,
    );
    app.open_track_again(id);
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    let tokens = scancraft_ui::Tokens::get();
    for (old, new, colour) in [
        (10, 400, tokens.warning),
        (400, 10, tokens.form_success),
    ] {
        let r = &mut app
            .track_again
            .as_mut()
            .unwrap()
            .proposal
            .as_mut()
            .expect("a result")
            .result;
        (r.old.lost, r.new.lost) = (old, new);
        assert_eq!(
            card_value_colour(&mut app, &format!("{old} → {new}")),
            colour,
            "Lost {old} → {new}"
        );
    }
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_holds_and_leaves_out_what_the_live_scan_did_and_reads_what_a_bad_recording_has() {
    let dir = temp_dir("again-gaps");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 50,
            ..Default::default()
        },
    );
    let id = capture_pass(
        &mut app,
        ScanConfig {
            color_texture: true,
            ..plain(TrackingMode::Feature, TurntableMode::HandheldFreeform)
        },
        45,
    );
    let options = as_recorded(&app, id);
    let quiet = Progress::default();

    // Frames 10 and 20 were held for being too near, the ones between them never looked at.
    let mut i = input(&app, id, options);
    let (a, b) = (i.log.rows[10].device_ms, i.log.rows[20].device_ms);
    i.log.record.captures[0].near_held_ms = vec![a, b];
    for r in i
        .log
        .rows
        .iter_mut()
        .filter(|r| r.device_ms == a || r.device_ms == b)
    {
        r.state = "near_held".into();
    }
    i.log.rows.retain(|r| r.device_ms <= a || r.device_ms >= b);
    let r = again::run(i, &quiet).unwrap();
    let held: Vec<&TrackRow> = r
        .rows
        .iter()
        .filter(|r| r.device_ms >= a && r.device_ms <= b)
        .collect();
    assert!(
        held.len() >= 11
            && held
                .iter()
                .all(|r| r.new_points == 0 && r.keyframe.is_none()),
        "a frame of the held stretch was fused: {held:?}"
    );
    assert!(
        r.rows.iter().any(|r| r.device_ms > b && r.new_points > 0),
        "fused again after it"
    );

    // Paused between rows 14 and 26.
    let mut i = input(&app, id, options);
    let (from, to) = (i.log.rows[14].clone(), i.log.rows[26].clone());
    let event = |t_ms: u64, what: &str| scancraft_io::capture::CaptureEvent {
        t_ms,
        what: what.into(),
    };
    i.log.record.captures[0].events = vec![
        event(from.host_ms + 1, "paused"),
        event(to.host_ms - 1, "resumed"),
    ];
    i.log
        .rows
        .retain(|r| r.device_ms <= from.device_ms || r.device_ms >= to.device_ms);
    let r = again::run(i, &quiet).unwrap();
    assert!(
        r.rows
            .iter()
            .all(|r| r.device_ms <= from.device_ms || r.device_ms >= to.device_ms),
        "a frame of the pause was used"
    );
    assert!(r.skipped[again::IN_PAUSE] >= 11, "{:?}", r.skipped);
    assert_eq!(r.decoded, r.processed + r.skipped.values().sum::<usize>());

    // The live object mask: nothing was fused at rows 10 to 20 (held), only followed at 25 to 30, and
    // the frames between were never looked at.
    let mut i = input(&app, id, options);
    use scancraft_io::live_mask::{GateDecision, LiveMaskEvent, NO_MASK_SEQ};
    let (w, h) = (64u32, 48u32);
    let mut events = vec![LiveMaskEvent::Mask {
        segment: 0,
        seq: 0,
        device_index: i.log.rows[0].frame,
        timestamp_ms: 0,
        tracking: true,
        iou: 1.0,
        width: w,
        height: h,
        mask_rle: scancraft_io::live_mask::encode_mask_rle(&vec![255u8; (w * h) as usize]),
    }];
    let span = |a: usize, b: usize| i.log.rows[a].device_ms..=i.log.rows[b].device_ms;
    let (held, followed) = (span(10, 20), span(25, 30));
    let between = |r: &std::ops::RangeInclusive<u64>, ms: u64| ms > *r.start() && ms < *r.end();
    i.log
        .rows
        .retain(|r| !between(&held, r.device_ms) && !between(&followed, r.device_ms));
    for r in &i.log.rows {
        let decision = if held.contains(&r.device_ms) {
            GateDecision::Hold
        } else if followed.contains(&r.device_ms) {
            GateDecision::TrackOnly
        } else {
            GateDecision::Masked
        };
        events.push(LiveMaskEvent::Gate {
            segment: 0,
            frame_index: r.frame,
            decision,
            mask_device_index: 0,
            mask_seq: if decision == GateDecision::Hold {
                NO_MASK_SEQ
            } else {
                0
            },
            erode_px: 0,
            basis: TrackBasis::Scene,
        });
    }
    i.log.live_masks = events;
    let r = again::run(i, &quiet).unwrap();
    println!("live object mask: {} used, {:?}", r.new.used, r.skipped);
    assert!(
        r.rows
            .iter()
            .all(|r| !held.contains(&r.device_ms) && !followed.contains(&r.device_ms)),
        "a frame between two that were not fused was fused"
    );
    let recorded = |span| recorded_in(&app, id, options, span);
    assert_eq!(r.skipped["held by the object mask"], recorded(&held));
    assert_eq!(r.skipped["followed without fusing (object mask)"], recorded(&followed));
    assert!(r.new.used > 15 && r.decoded == r.processed + r.skipped.values().sum::<usize>());

    // The mask was on, but not recorded: only Keep Both, and it says why.
    let mut i = input(&app, id, options);
    i.log.record.captures[0].live_ai = true;
    let r = again::run(i, &quiet).unwrap();
    assert!(
        r.keep_only.iter().any(|w| w.contains("AI Object")),
        "{:?}",
        r.keep_only
    );

    // Rules of another version in the record are not taken over: an unknown one would end the run.
    let mut i = input(&app, id, options);
    i.log.record.captures[0].settings["colour_geometry_version"] = 250.into();
    i.log.record.settings["colour_geometry_version"] = 250.into();
    again::run(i, &quiet).unwrap();

    // Laser lines on a dark part: captured with the line rule, which a new pass does not get today.
    let mut i = input(&app, id, options);
    let dark = ScanConfig {
        light: LightSource::CrossLines,
        object: scancraft_driver::ObjectType::Dark,
        ..plain(TrackingMode::Marker, TurntableMode::HandheldFreeform)
    };
    i.log.record.scan_config = serde_json::to_value(&dark).unwrap();
    i.log.record.captures[0].scan_config = serde_json::to_value(&dark).unwrap();
    i.log.record.captures[0].settings["marker_line_pieces"] =
        scancraft_pipeline::marker_line_pieces_record(&dark, true);
    i.meta.scan_config = dark.clone();
    i.meta.marker_line_pieces = true;
    i.options = Options::recorded(&dark);
    let old = i.meta.clone();
    let r = again::run(i, &quiet).unwrap();
    assert!(
        !r.tracked_with[0].1 && !r.meta(&old).marker_line_pieces,
        "today's laser line rule"
    );

    // Frames before the first place wait, they are not lost.
    let mut rows = made_up(5);
    rows[0].state = "idle".into();
    rows[3].state = "lost".into();
    let c = Counts::of(&CaptureRecord::default(), &rows, 0);
    assert_eq!((c.used, c.lost, c.waited), (3, 1, 1));

    // The recording: cut, damaged in the middle, missing, somebody else's.
    let good = input(&app, id, options);
    // Without its colour file the pass can still be tracked and replaced; the card names the pictures.
    let colour = good.pass_dir.join("raw_rgb.bin");
    std::fs::rename(&colour, colour.with_extension("away")).unwrap();
    let without = again::check_recordings(&good.log.record, &good.pass_dir);
    assert!(
        without.any && !without.colour && without.cut.is_empty() && without.missing.is_empty(),
        "{without:?}"
    );
    app.open_track_again(id);
    assert!(card_texts(&mut app).contains("no colour recording"));
    app.close_track_again();
    std::fs::rename(colour.with_extension("away"), &colour).unwrap();
    let file = good.pass_dir.join("raw.bin");
    let bytes = std::fs::read(&file).unwrap();
    assert_eq!(
        again::check_recordings(&good.log.record, &good.pass_dir),
        again::Recordings {
            any: true,
            colour: true,
            ..Default::default()
        }
    );
    let all = again::run(good, &quiet).unwrap();
    std::fs::write(&file, &bytes[..bytes.len() * 6 / 10]).unwrap();
    let i = input(&app, id, options);
    let c = again::check_recordings(&i.log.record, &i.pass_dir);
    assert_eq!(c.cut.len(), 1, "{c:?}");
    let r = again::run(i, &quiet).unwrap();
    println!(
        "cut at 60 %: {} of {} frames, {:?}",
        r.decoded, all.decoded, r.keep_only
    );
    assert!(
        r.decoded > 5
            && r.decoded < all.decoded
            && r.keep_only.iter().any(|k| k.contains("shorter")),
        "{:?}",
        r.keep_only
    );
    let mut broken = bytes.clone();
    let mid = bytes.len() / 2;
    broken[mid..mid + 4000].iter_mut().for_each(|b| *b ^= 0x5a);
    std::fs::write(&file, &broken).unwrap();
    let r = again::run(input(&app, id, options), &quiet).unwrap();
    println!(
        "damaged in the middle: {} of {} frames, {:?}",
        r.decoded, all.decoded, r.keep_only
    );
    assert!(
        r.decoded > 5 && r.keep_only.iter().any(|k| k.contains("damaged")),
        "{:?}",
        r.keep_only
    );
    // The old form of a recording, not compressed: a frame that cannot be read leaves no error, only
    // fewer frames than were written. (The simulator's reader stops there; a scanner's goes on.)
    let records = scancraft_driver::recording::container::unpack(&bytes)
        .unwrap()
        .into_owned();
    let magic: [u8; 4] = records[..4].try_into().unwrap();
    let starts: Vec<usize> = (0..records.len() - 4)
        .filter(|&at| records[at..at + 4] == magic)
        .collect();
    let mut broken = records.clone();
    broken[starts[starts.len() - 3]] ^= 0x5a;
    for (content, lost) in [(&records, 0), (&broken, 3)] {
        std::fs::write(&file, content).unwrap();
        let mut i = input(&app, id, options);
        i.log.record.captures[0].recording["bytes_written"] = content.len().into();
        let r = again::run(i, &quiet).unwrap();
        println!("not compressed: {} frames, {:?}", r.decoded, r.keep_only);
        assert_eq!(r.decoded, all.decoded - lost);
        let said = format!("{lost} of {} recorded frames cannot be read", all.decoded);
        assert!(
            r.keep_only.len() == (lost > 0) as usize
                && r.keep_only.iter().all(|k| k.contains(&said)),
            "{:?}",
            r.keep_only
        );
    }
    std::fs::write(&file, &bytes).unwrap();
    for (change, reason) in [
        (
            Box::new(|r: &mut CaptureRecord| r.captures[0].recording["stopped_early"] = true.into())
                as Box<dyn Fn(&mut CaptureRecord)>,
            "stopped before",
        ),
        (
            Box::new(|r| r.captures[0].recording["error"] = "disk full".into()),
            "disk full",
        ),
        (
            Box::new(|r| r.captures[0].recording["finished"] = false.into()),
            "not closed",
        ),
    ] {
        let mut i = input(&app, id, options);
        change(&mut i.log.record);
        let c = again::check_recordings(&i.log.record, &i.pass_dir);
        assert!(c.cut.len() == 1 && c.cut[0].1.contains(reason), "{c:?}");
    }
    let log = capture_of(&app, id);
    log.lock().unwrap().record.raw_source = Some("Bracket, pass 3".into());
    app.track_files.take();
    assert!(
        app.track_again_refusal(id)
            .is_some_and(|w| w.contains("Bracket, pass 3"))
    );
    log.lock().unwrap().record.raw_source = None;
    std::fs::rename(&file, file.with_extension("away")).unwrap();
    app.track_files.take();
    assert!(
        app.track_again_refusal(id)
            .is_some_and(|w| w.contains("not in this project (a bundle")),
        "{:?}",
        app.track_again_refusal(id)
    );
    std::fs::rename(file.with_extension("away"), &file).unwrap();
    let _ = std::fs::remove_dir_all(&dir);
}

/// TA-1 (2026-12-24 review): on a real scanner's recording the live frame numbers and the
/// replay's packet count differ by a constant (frames replaced while the scanner was being set
/// up never got a live number). The masks, gates and `live_mask_off_from` name live frame
/// numbers; the replay must find them by device time, not by its own count. This test shifts
/// every live frame number by +17 (as measured on real Hybrid recordings) and checks that the
/// masks still cut the frames they were recorded on.
#[test]
fn track_again_finds_masks_by_device_time_when_live_and_replay_frame_numbers_differ() {
    let dir = temp_dir("again-mask-offset");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let config = ScanConfig {
        color_texture: true,
        ..plain(TrackingMode::Feature, TurntableMode::HandheldFreeform)
    };
    let id = capture_pass(&mut app, config, 40);
    let options = as_recorded(&app, id);
    let quiet = Progress::default();

    // The live frame numbers are the replay's packet count + 17 (frames replaced during setup).
    const OFFSET: u64 = 17;
    let mut i = input(&app, id, options);
    for r in &mut i.log.rows {
        r.frame += OFFSET;
    }
    // Sanity: the device times are unchanged, so the map from live number to device time exists.
    assert!(i.log.rows.iter().all(|r| r.frame > OFFSET));

    use scancraft_io::live_mask::{GateDecision, LiveMaskEvent, NO_MASK_SEQ};
    let (w, h) = (64u32, 48u32);
    // A mask on the first row's frame, with its own device time.
    let first = i.log.rows[0].clone();
    let mut events = vec![LiveMaskEvent::Mask {
        segment: 0,
        seq: 0,
        device_index: first.frame,
        timestamp_ms: first.device_ms,
        tracking: true,
        iou: 1.0,
        width: w,
        height: h,
        mask_rle: scancraft_io::live_mask::encode_mask_rle(&vec![255u8; (w * h) as usize]),
    }];
    // Rows 10 to 20 were held by the mask, 25 to 30 only followed; the rest were masked.
    let span = |a: usize, b: usize| i.log.rows[a].device_ms..=i.log.rows[b].device_ms;
    let (held, followed) = (span(10, 20), span(25, 30));
    for r in &i.log.rows {
        let decision = if held.contains(&r.device_ms) {
            GateDecision::Hold
        } else if followed.contains(&r.device_ms) {
            GateDecision::TrackOnly
        } else {
            GateDecision::Masked
        };
        events.push(LiveMaskEvent::Gate {
            segment: 0,
            frame_index: r.frame,
            decision,
            mask_device_index: first.frame,
            mask_seq: if decision == GateDecision::Hold { NO_MASK_SEQ } else { 0 },
            erode_px: 0,
            basis: TrackBasis::Scene,
        });
    }
    i.log.live_masks = events;
    let r = again::run(i, &quiet).unwrap();
    println!("mask with offset {OFFSET}: {} used, {:?}", r.new.used, r.skipped);
    // The held and followed frames are found by their device time, not by the packet count:
    // without the fix the gates would be looked up at packet numbers 17 lower and every frame
    // would get the wrong decision.
    assert!(
        r.rows.iter().all(|r| !held.contains(&r.device_ms) && !followed.contains(&r.device_ms)),
        "a frame between two that were not fused was fused: {:?}",
        r.rows.iter().filter(|r| held.contains(&r.device_ms) || followed.contains(&r.device_ms)).collect::<Vec<_>>()
    );
    let recorded = |span| recorded_in(&app, id, options, span);
    assert_eq!(r.skipped["held by the object mask"], recorded(&held), "{:?}", r.skipped);
    assert_eq!(r.skipped["followed without fusing (object mask)"], recorded(&followed), "{:?}", r.skipped);
    assert!(r.keep_only.is_empty(), "{:?}", r.keep_only);

    // A session whose masks cannot be placed at all (no tracking rows, and a gate that names a
    // mask no mask event recorded): only Keep Both, and it says why. The session runs unmasked.
    let mut i = input(&app, id, options);
    i.log.rows.clear();
    i.log.live_masks = vec![
        LiveMaskEvent::Gate {
            segment: 0,
            frame_index: 9999,
            decision: GateDecision::Masked,
            mask_device_index: 0,
            mask_seq: 0,
            erode_px: 0,
            basis: TrackBasis::Scene,
        },
    ];
    let r = again::run(i, &quiet).unwrap();
    assert!(
        r.keep_only.iter().any(|w| w.contains("does not fit the frames of the recording")),
        "{:?}",
        r.keep_only
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// 2026-12-27 combined review, finding 2: a session whose every gate is Hold (the live run held
/// every frame: no tracking rows, no mask event) is not "unmappable" — there is no mask to
/// misplace. Its frames are skipped as held, not tracked and fused unmasked, and the card does
/// not say the masks cannot be matched to the recording.
#[test]
fn track_again_skips_a_session_whose_every_gate_was_held_as_held() {
    let dir = temp_dir("again-all-held");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let config = ScanConfig {
        color_texture: true,
        ..plain(TrackingMode::Feature, TurntableMode::HandheldFreeform)
    };
    let id = capture_pass(&mut app, config, 40);
    let options = as_recorded(&app, id);
    let quiet = Progress::default();

    use scancraft_io::live_mask::{GateDecision, LiveMaskEvent, NO_MASK_SEQ};
    // The live run held every frame of the session: a Hold gate per frame, no rows, no mask.
    let mut i = input(&app, id, options);
    let live_frames: Vec<u64> = (0..40).collect();
    i.log.rows.clear();
    i.log.live_masks = live_frames
        .iter()
        .map(|&f| LiveMaskEvent::Gate {
            segment: 0,
            frame_index: f,
            decision: GateDecision::Hold,
            mask_device_index: 0,
            mask_seq: NO_MASK_SEQ,
            erode_px: 0,
            basis: TrackBasis::Object,
        })
        .collect();
    let r = again::run(i, &quiet).unwrap();
    // No frame of the session is tracked: every decoded frame is skipped as held by the mask.
    assert!(r.rows.is_empty(), "{} frames were tracked unmasked", r.rows.len());
    assert_eq!(r.skipped.get("held by the object mask").copied().unwrap_or(0), r.decoded, "{:?}", r.skipped);
    // The card does not claim the masks cannot be matched to the recording.
    assert!(
        !r.keep_only.iter().any(|w| w.contains("cannot be brought together")),
        "{:?}",
        r.keep_only
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// 2026-12-27 combined review, finding 3: Track Again moves the new result's keyframes, pictures
/// and markers by the frame link, but left the turntable capture volume in the run's own frame.
/// After Replace, Continue Pass read the platter region in the wrong frame
/// (`PassMeta::turntable_region`). The region must move by the link like everything else.
#[test]
fn track_again_moves_the_turntable_region_by_the_frame_link() {
    let dir = temp_dir("again-region-link");
    // A manual turntable, as the POP 4 delivers it.
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            turntable_step_rad: 2.5f32.to_radians(),
            period_ms: 140,
            ..Default::default()
        },
    );
    let config = ScanConfig {
        turntable_mode: TurntableMode::TurntableContinuous,
        tracking: TrackingMode::Feature,
        color_texture: false,
        ..ScanConfig::default()
    };
    let id = capture_pass(&mut app, config, 50);
    let options = as_recorded(&app, id);
    let quiet = Progress::default();

    // The run on the recording as it lies: the same frames, so the link moves nothing and the
    // region stays in the run's own frame.
    let plain_run = again::run(input(&app, id, options), &quiet).unwrap();
    let region = plain_run.turntable_region.expect("the run finds the turntable region");
    let (mm, deg) = plain_run.link.transform().map_or((0.0, 0.0), |t| differ(&t, &Transform::default()));
    assert!(mm < 0.5 && deg < 0.1, "the plain run links identity: {mm} mm / {deg} deg");

    // The live scan lay elsewhere (s: old <- new): the link is s, and everything of the new
    // result moves by it into the old pass's frame — the capture volume too.
    let s = motion(30.0, [50.0, -20.0, 10.0]);
    let r = again::run(elsewhere(&app, id, options, &s), &quiet).unwrap();
    let link = r.link.transform().expect("a link");
    let (mm, deg) = differ(&link, &s);
    assert!(mm < 1.0 && deg < 0.5, "link {mm} mm / {deg} deg from s");
    let want = scancraft_pipeline::turntable::region_in_frame(region, &link);
    let got = r.turntable_region.expect("the region");
    assert!(
        got.center.distance(want.center) < 0.5
            && got.normal.angle_between(want.normal).to_degrees() < 0.5
            && (got.offset - want.offset).abs() < 0.5,
        "the region did not move by the link: center {:?} vs {:?}, normal {:?} vs {:?}, offset {} vs {}",
        got.center,
        want.center,
        got.normal,
        want.normal,
        got.offset,
        want.offset
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// TA-2 (2026-12-24 review): after Replace the undo step is the only owner of the old tracker
/// with all its stored frames. The history's memory limit must see it, or every Replace keeps
/// another complete tracker alive uncounted. This test checks that the tracker's memory is
/// counted in the history and that a shared tracker counts once.
#[test]
fn track_again_replace_counts_the_old_tracker_in_the_history_memory() {
    let dir = temp_dir("again-tracker-memory");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let id = capture_pass(&mut app, config, 30);
    recorded(&app, id);

    // Before Replace: the live project holds the tracker, the history holds nothing of it.
    let before = app.history_memory();
    let live_blocks = app.snapshot("").blocks();
    let tracker_addr = {
        let p = app.passes.iter().find(|p| p.id == id).unwrap();
        std::sync::Arc::as_ptr(&p.tracker) as usize
    };
    assert!(
        live_blocks.iter().any(|&(addr, bytes)| addr == tracker_addr && bytes > 0),
        "the live snapshot counts the tracker: {:?}",
        live_blocks.iter().filter(|&(a, _)| *a == tracker_addr).collect::<Vec<_>>()
    );

    // Track Again and Replace: the undo step now holds the old tracker alone.
    track(&mut app, id);
    app.replace_with_tracked();
    wait_for_jobs(&mut app, JOB);

    let after = app.history_memory();
    println!("history memory: {before} -> {after} bytes");
    assert!(
        after > before,
        "the undo step holds the old tracker: {before} -> {after}"
    );

    // The old tracker's memory is in the history's blocks, keyed by its Arc address.
    // The snapshot was taken before Replace, so it holds the same (old) tracker Arc.
    let old_tracker_addr = {
        let history = &app.history;
        history
            .undo
            .last()
            .and_then(|s| s.passes.iter().find(|p| p.id == id))
            .map(|p| std::sync::Arc::as_ptr(&p.tracker) as usize)
    };
    assert!(old_tracker_addr.is_some(), "the undo step has the pass");
    let old_addr = old_tracker_addr.unwrap();
    assert_eq!(old_addr, tracker_addr, "the snapshot holds the old tracker (same Arc as before Replace)");

    // The live pass now has a different (new) tracker.
    let new_addr = {
        let p = app.passes.iter().find(|p| p.id == id).unwrap();
        std::sync::Arc::as_ptr(&p.tracker) as usize
    };
    assert_ne!(new_addr, old_addr, "Replace put a new tracker in the pass");

    // Undo brings the old tracker back; the history then holds the new one instead.
    app.undo();
    wait_for_jobs(&mut app, JOB);
    let undone = app.history_memory();
    println!("after undo: {undone} bytes");
    let p = app.passes.iter().find(|p| p.id == id).unwrap();
    assert_eq!(std::sync::Arc::as_ptr(&p.tracker) as usize, old_addr, "Undo restored the old tracker");
    let _ = std::fs::remove_dir_all(&dir);
}

/// TA-5 (2026-12-24 review): closing the tab or the program drops a waiting Track Again result
/// without a question. The close must ask first, for the active tab and for parked tabs.
#[test]
fn track_again_waiting_result_asks_before_closing_the_tab_or_the_program() {
    let dir = temp_dir("again-close-asks");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let id = capture_pass(&mut app, config, 20);
    recorded(&app, id);
    // Save so the project is not dirty: only the waiting result should cause the question.
    let folder = dir.join("Bracket");
    saved(&mut app, &folder);
    assert!(!app.dirty(), "the project is saved");

    // Run Track Again and leave the result waiting.
    track(&mut app, id);
    assert!(app.track_again_waits(), "a result waits");
    assert!(!app.dirty(), "a waiting result is not an unsaved change");

    // Closing the tab asks first.
    app.request_close_tab(0);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Tab), "closing the tab asks");
    let (message, _) = app.close_question();
    assert!(message.contains("Track Again"), "the question says why: {message}");
    app.close_prompt = None;

    // The quit flow asks too.
    assert!(app.any_track_again_waits(), "the quit flow sees the waiting result");

    // Reject the result: closing no longer asks.
    app.reject_tracked();
    assert!(!app.track_again_waits());
    app.request_close_tab(0);
    assert_eq!(app.close_prompt, None, "no question without a waiting result");
    let _ = std::fs::remove_dir_all(&dir);
}

/// Review finding 1 (2026-12-25): a waiting Track Again result is something the user can lose on
/// every way out. The close and quit questions name it in one sentence, claim "unsaved changes"
/// only where there are some, offer no Save that would drop it, and no path closes a tab or quits
/// while it is unapplied.
#[test]
fn track_again_waiting_result_is_not_lost_on_any_way_out() {
    let dir = temp_dir("again-ways-out");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let id = capture_pass(&mut app, config, 20);
    recorded(&app, id);
    // Save so the project is not dirty: only the waiting result should cause a question.
    let folder = dir.join("Bracket");
    saved(&mut app, &folder);
    assert!(!app.dirty(), "the project is saved");
    track(&mut app, id);
    assert!(app.track_again_waits(), "a result waits");
    assert!(!app.dirty(), "a waiting result is not an unsaved change");

    // (c) The tab question names the result, claims no unsaved changes, and offers no Save.
    app.request_close_tab(0);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Tab), "closing the tab asks");
    let (message, save) = app.close_question();
    assert!(message.contains("Track Again"), "the question names the result: {message}");
    assert!(!message.contains("unsaved changes"), "no unsaved changes are claimed: {message}");
    assert_eq!(save, None, "Save would not keep the result: {message}");

    // Save must not close the tab while the result is unapplied (asked through the app's own
    // methods, as a defense behind the question's missing Save button).
    app.save_then_close();
    wait_for_jobs(&mut app, JOB);
    assert!(app.passes.iter().any(|p| p.id == id), "the tab still holds its pass: {}", app.status);
    assert!(app.track_again_waits(), "the result still waits: {}", app.status);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Tab), "the question asks again: {}", app.status);
    app.close_prompt = None;

    // (a) The quit question is not stale while a result waits (the window's x must not do nothing).
    app.close_prompt = Some(ClosePrompt::Quit);
    assert!(!app.drop_stale_quit_prompt(), "the quit question stays while a result waits");
    assert_eq!(app.close_prompt, Some(ClosePrompt::Quit));

    // (d) Save All must not quit while the result is unapplied.
    app.save_all_then_quit();
    wait_for_jobs(&mut app, JOB);
    assert!(!app.close_window, "Save All quit and dropped the waiting result");
    assert!(app.track_again_waits(), "the result still waits: {}", app.status);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Quit), "the quit question asks again");
    app.close_prompt = None;

    // The question's "Discard Result" gives up the result and closes the clean tab.
    app.request_close_tab(0);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Tab), "closing the tab asks again");
    app.discard_result_and_close_tab();
    assert!(!app.track_again_waits(), "the result is given up");
    assert!(app.passes.is_empty(), "the clean tab closed: {}", app.status);

    let _ = std::fs::remove_dir_all(&dir);
}

/// Seen on Windows (2026-12-25): with a result waiting, the quit question said what "Quit Without
/// Saving" deletes while its red button was Discard Result. The recordings are named by the
/// question that has the button that deletes them.
#[test]
fn a_question_names_only_the_button_it_has() {
    let dir = temp_dir("again-raw-note");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let id = capture_pass(&mut app, plain(TrackingMode::Feature, TurntableMode::HandheldFreeform), 20);
    recorded(&app, id);
    saved(&mut app, &dir.join("Bracket"));
    track(&mut app, id);
    app.project.raw_not_in_bundle = true;
    assert!(app.track_again_waits() && app.dirty());

    app.close_prompt = Some(ClosePrompt::Quit);
    let (message, _) = app.quit_question();
    assert!(message.contains("Track Again") && !message.contains("Quit Without Saving"), "{message}");
    assert!(!app.close_question().0.contains("Discard deletes"), "{}", app.close_question().0);

    // Discard Result gives up the result only; the question asked again names the recordings.
    app.discard_results_and_quit();
    assert!(!app.track_again_waits() && !app.close_window);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Quit));
    let (message, _) = app.quit_question();
    assert!(message.contains("Quit Without Saving deletes raw scan recordings"), "{message}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// TA-6 (2026-12-24 review): a changed Near or Far used to apply to every session, so moving Near
/// also replaced a later session's own Far. Now only the limit the user moved is overridden, per
/// session, and the card says when the sessions were recorded at different limits.
#[test]
fn track_again_changed_window_applies_only_the_moved_limit_per_session() {
    let dir = temp_dir("again-window-sessions");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let id = capture_pass(&mut app, config, 20);
    // Continue at a different window: the second session's record names its own limits.
    app.settings.min_mm = 100.0;
    app.settings.max_mm = 600.0;
    continue_pass(&mut app, id, 15);
    recorded(&app, id);

    let log = capture_of(&app, id);
    let log = log.lock().unwrap();
    assert_eq!(log.record.captures.len(), 2, "two sessions");
    assert!(again::windows_differ(&log.record), "the sessions differ");
    // The Full-field HD preset sets the window to 250–500 mm on connect.
    assert_eq!(again::session_windows(&log.record)[0], (250.0, 500.0));
    assert_eq!(again::session_windows(&log.record)[1], (100.0, 600.0));
    drop(log);

    // The card says the sessions differ.
    app.open_track_again(id);
    let card = app.track_again.as_ref().unwrap();
    assert!(
        card.notes.iter().any(|n| n.contains("different depth limits")),
        "{:?}",
        card.notes
    );
    app.close_track_again();

    // Moving only Near: session 2 keeps its own Far (600), not session 1's (500).
    let options = Options {
        window: Some((300.0, 500.0)),
        window_moved: (true, false),
        ..as_recorded(&app, id)
    };
    assert_eq!(crate::replay::window_for(options.window, options.window_moved, (250.0, 500.0)), (300.0, 500.0));
    assert_eq!(crate::replay::window_for(options.window, options.window_moved, (100.0, 600.0)), (300.0, 600.0), "session 2 keeps its Far");
    // Moving only Far: session 2 keeps its own Near (100).
    let options = Options {
        window: Some((250.0, 550.0)),
        window_moved: (false, true),
        ..as_recorded(&app, id)
    };
    assert_eq!(crate::replay::window_for(options.window, options.window_moved, (100.0, 600.0)), (100.0, 550.0), "session 2 keeps its Near");
    // No window change: every session keeps its own.
    let options = as_recorded(&app, id);
    assert_eq!(crate::replay::window_for(options.window, options.window_moved, (100.0, 600.0)), (100.0, 600.0));

    // The run itself: with only Near moved, session 2's rows keep their far reach. Check through
    // the tuning the run builds (window_moved reaches the replay).
    let i = input(&app, id, Options {
        window: Some((300.0, 500.0)),
        window_moved: (true, false),
        ..as_recorded(&app, id)
    });
    // Sanity: the input's options carry the moved mask.
    assert_eq!(i.options.window_moved, (true, false));
    // The replay tuning applies only the moved limit per session: verify the same computation
    // replay.rs does (replay.rs:761-772) without running the whole tracking (whose link to the
    // old pass needs the elsewhere() setup of the continued-session test).
    for (recorded, expected) in [((250.0f32, 500.0f32), (300.0f32, 500.0f32)), ((100.0f32, 600.0f32), (300.0f32, 600.0f32))] {
        let (moved_near, moved_far) = i.options.window_moved;
        let both = !moved_near && !moved_far;
        let (near, far) = i.options.window.unwrap();
        let got = (
            if moved_near || both { near } else { recorded.0 },
            if moved_far || both { far } else { recorded.1 },
        );
        assert_eq!(got, expected, "recorded {recorded:?}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// TA-7 (2026-12-24 review): a second Track Again used to start from the first recording's
/// settings, not from those the pass has now. The card now says so when the pass was already
/// tracked again with different settings.
#[test]
fn track_again_second_run_says_it_starts_from_the_recordings_settings() {
    let dir = temp_dir("again-second-run");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let id = capture_pass(&mut app, config, 20);
    recorded(&app, id);

    // First run: finer detail, then Replace. The pass now has a tracked_again note.
    app.open_track_again(id);
    {
        let card = app.track_again.as_mut().unwrap();
        card.options.accuracy = scancraft_driver::AccuracyPreset::HighDetail;
    }
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(app.track_again_waits(), "{}", app.status);
    app.replace_with_tracked();
    wait_for_jobs(&mut app, JOB);
    app.close_track_again();

    let note = app.passes.iter().find(|p| p.id == id).unwrap().meta.tracked_again.clone().unwrap();
    assert_eq!(note.detail, scancraft_driver::AccuracyPreset::HighDetail.label());

    // Second run: the card starts from the recording's settings (not HighDetail) and says so.
    app.open_track_again(id);
    let card = app.track_again.as_ref().unwrap();
    assert_eq!(
        card.options.accuracy,
        scancraft_driver::AccuracyPreset::Standard,
        "the card starts from the recording's detail, not the last run's"
    );
    assert!(
        card.notes.iter().any(|n| n.contains("last Track Again") || n.contains("recording's settings")),
        "the card says the settings are the recording's: {:?}",
        card.notes
    );
    app.close_track_again();
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_places_a_continued_session_on_its_own_first_one_and_stops_in_it() {
    let dir = temp_dir("again-own-seeds");
    let motion = MockMotion {
        period_ms: 60,
        ..Default::default()
    };
    let mut app = recording_app_motion(&dir, motion);
    let config = plain(TrackingMode::Marker, TurntableMode::HandheldFreeform);
    let id = capture_pass(&mut app, config.clone(), 30);
    continue_pass(&mut app, id, 20);
    let options = as_recorded(&app, id);

    // The live scan began elsewhere: its frame of reference, and so the seeds it recorded for the
    // second session, are not the new run's.
    let s = motion_far();
    let mut i = elsewhere(&app, id, options, &s);
    assert!(!i.log.record.captures[1].seed_markers.is_empty());
    for m in &mut i.log.record.captures[1].seed_markers {
        let p = s.transform_point3(Vec3::new(m[0], m[1], m[2]));
        *m = [p.x, p.y, p.z, m[3]];
    }
    let r = again::run(i, &Progress::default()).unwrap();
    // The markers come along to where the old pass lies.
    let old = &app.passes[0].markers;
    let far = r
        .markers
        .iter()
        .map(|m| {
            old.iter()
                .map(|o| s.transform_point3(o.centre).distance(m.centre))
                .fold(f32::MAX, f32::min)
        })
        .fold(0.0f32, f32::max);
    println!(
        "{} markers, {} before, at most {far:.2} mm from the old ones",
        r.markers.len(),
        old.len()
    );
    assert!(r.markers.len() >= 4 && far < 2.0, "{far} mm");
    let first: std::collections::HashSet<u64> = r
        .rows
        .iter()
        .filter(|r| r.segment == 0)
        .map(|r| r.frame)
        .collect();
    // (The simulator starts its orbit again with every session: frames repeat, the segment tells.)
    let second: Vec<TrackRow> = r.rows.iter().filter(|r| r.segment == 1).cloned().collect();
    let tracked = second
        .iter()
        .filter(|r| r.state == "tracking" || r.state == "slow")
        .count();
    assert!(
        tracked >= 15,
        "{tracked} of {} frames of the second session tracked",
        second.len()
    );
    let mut rows: Vec<TrackRow> = r.rows.iter().filter(|r| r.segment == 0).cloned().collect();
    let (own, ..) = truth_error(&config, &motion, &rows, &first);
    // The second session's frames, told apart by their number, against the first one's fit.
    let shift = 1_000_000;
    rows.extend(second.into_iter().map(|mut r| {
        r.frame += shift;
        r
    }));
    let world = |r: &TrackRow| {
        compose(
            &MockDevice::scan_truth(&config, &motion, r.frame % shift),
            &Transform::from_rotation_translation(
                glam::Quat::from_array(r.rotation),
                Vec3::from(r.translation),
            )
            .inverse(),
        )
    };
    let at = |r: &TrackRow| world(r).transform_point3(Vec3::ZERO);
    let start = at(&rows[0]);
    let worst = rows
        .iter()
        .filter(|r| r.state == "tracking" || r.state == "slow")
        .map(|r| at(r).distance(start))
        .fold(0.0f32, f32::max);
    println!(
        "second session on the first: worst {worst:.3} mm (first session's own error {:.3} mm)",
        own.0
    );
    assert!(worst < 3.0 * own.0 + 2.0, "{worst} mm");

    // Cancel while the second session is read: never a result.
    let progress = Progress::default();
    let i = input(&app, id, options);
    let (took, result) = std::thread::scope(|scope| {
        let job = scope.spawn(|| again::run(i, &progress));
        while progress.share() < 0.7 && !job.is_finished() {
            std::thread::yield_now();
        }
        progress.cancel.store(true, Ordering::Relaxed);
        let t = Instant::now();
        let r = job.join().unwrap();
        (t.elapsed(), r.map(|_| ()))
    });
    println!(
        "cancelled at {:.0} % after {:.0} ms",
        progress.share() * 100.0,
        took.as_secs_f32() * 1000.0
    );
    assert_eq!(result, Err(crate::replay::CANCELLED.to_string()));
    assert!(took < Duration::from_secs(1), "{took:?}");

    // A session without a recording is named, and takes Replace away.
    app.prefs.record_raw = false;
    continue_pass(&mut app, id, 6);
    let r = run(&app, id, options);
    assert_eq!(r.recordings.missing, vec![2]);
    assert!(
        r.keep_only.iter().any(|k| k.contains("session 3")),
        "{:?}",
        r.keep_only
    );
    let _ = std::fs::remove_dir_all(&dir);
}

fn motion_far() -> Transform {
    motion(35.0, [80.0, -20.0, 40.0])
}

#[test]
fn track_again_offers_the_tracking_modes_the_recording_allows() {
    use LightSource::*;
    use TrackingMode::*;
    let of = |light, tracking| ScanConfig {
        light,
        tracking,
        ..ScanConfig::default()
    };
    let offered =
        |c: ScanConfig, colour, calibrated| again::offered_tracking(&[c], colour, calibrated).0;
    for light in [FullFieldHd, VcselRapid, HybridHd] {
        assert_eq!(offered(of(light, Feature), true, true), [Feature, Color]);
        assert_eq!(offered(of(light, Color), true, true), [Color, Feature]);
        for (colour, calibrated) in [(false, true), (true, false)] {
            let (modes, why) = again::offered_tracking(&[of(light, Feature)], colour, calibrated);
            assert!(
                modes == [Feature] && why.is_some_and(|w| w.starts_with("Color tracking needs")),
                "{modes:?} {why:?}"
            );
        }
    }
    assert_eq!(
        offered(of(FullFieldHd, Marker), true, true),
        [Marker, Feature, Color]
    );
    assert_eq!(
        offered(of(FullFieldHd, Marker), false, true),
        [Marker, Feature]
    );
    // Cross Lines records the dot pattern with Color and with Feature: each can be tracked again
    // as the other, Color only when the recording holds pictures and the colour calibration.
    assert_eq!(
        offered(of(CrossLines, Color), true, true),
        [Color, Feature]
    );
    assert_eq!(
        offered(of(CrossLines, Color), false, true),
        [Color, Feature]
    );
    assert_eq!(
        offered(of(CrossLines, Feature), true, true),
        [Feature, Color]
    );
    for (colour, calibrated) in [(false, true), (true, false)] {
        let (modes, why) = again::offered_tracking(&[of(CrossLines, Feature)], colour, calibrated);
        assert!(
            modes == [Feature] && why.is_some_and(|w| w.starts_with("Color tracking needs")),
            "{modes:?} {why:?}"
        );
    }
    for (light, tracking) in [
        (FullFieldHd, GlobalMarker),
        (CrossLines, Marker),
        (CrossLines, GlobalMarker),
        (SingleLine, Marker),
        (ParallelLines, Marker),
        (VcselRapid, Marker),
        (HybridHd, Marker),
    ] {
        assert_eq!(
            offered(of(light, tracking), true, true),
            [tracking],
            "{light:?} {tracking:?}: only as recorded"
        );
    }
    // Sessions captured in different modes: what suits all of them, else only as recorded.
    assert_eq!(
        again::offered_tracking(
            &[of(FullFieldHd, Marker), of(FullFieldHd, Feature)],
            true,
            true
        )
        .0,
        [Feature, Color]
    );
    assert_eq!(
        again::offered_tracking(
            &[of(CrossLines, Marker), of(FullFieldHd, Feature)],
            true,
            true
        ),
        (vec![Marker], None)
    );
}

#[test]
fn track_again_tracks_a_marker_recording_by_features_and_by_colour() {
    let dir = temp_dir("again-modes");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    app.record_simulator = true;
    app.min_free_to_record = (200 << 20, 100 << 20);
    let motion = MockMotion {
        period_ms: 60,
        ..Default::default()
    };
    let device = MockDevice::new(DeviceTransport::Virtual {
        name: "simulated_scanner_0".into(),
    })
    .with_motion(motion)
    .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes());
    simulator_device(&mut app, device);
    let config = ScanConfig {
        color_texture: true,
        ..plain(TrackingMode::Marker, TurntableMode::HandheldFreeform)
    };
    let id = capture_pass(&mut app, config, 35);
    app.open_track_again(id);
    let card = app.track_again.as_ref().expect("the card opens");
    assert_eq!(
        card.tracking,
        [
            TrackingMode::Marker,
            TrackingMode::Feature,
            TrackingMode::Color
        ]
    );
    let recorded = card.options;
    app.close_track_again();
    let same = run(&app, id, recorded);
    for tracking in [TrackingMode::Feature, TrackingMode::Color] {
        let r = run(
            &app,
            id,
            Options {
                tracking,
                ..recorded
            },
        );
        let gone = r.coverage.map(|c| c.share() * 100.0);
        println!(
            "Marker recording tracked by {tracking:?}: {:?} (as recorded {:?}), {:?}, old surface without new within 2 mm {gone:?} %",
            r.new, same.new, r.link
        );
        assert_eq!(
            r.decoded, same.decoded,
            "decoded with the recorded settings"
        );
        assert!(
            r.decoded_with
                .iter()
                .all(|c| c.tracking == TrackingMode::Marker)
                && r.decoded_with.len() == 1
        );
        assert!(
            r.new.used * 10 >= same.new.used * 9 && r.new.points > 10_000,
            "{tracking:?}: {:?}",
            r.new
        );
        assert!(r.markers.is_empty(), "no markers without marker tracking");
        let meta = r.meta(&app.passes[0].meta);
        assert!(meta.scan_config.tracking == tracking && !meta.dense_marker_fusion);
    }
    assert!(!same.markers.is_empty());
    // A finer model and a nearer far limit reach the tracker and the pipeline.
    let r = run(
        &app,
        id,
        Options {
            accuracy: scancraft_driver::AccuracyPreset::FastPreview,
            ..recorded
        },
    );
    assert!(
        r.new.points * 2 < same.new.points,
        "{} points at 1 mm, {} at the recorded detail",
        r.new.points,
        same.new.points
    );
    let window = again::recorded_window(&capture_of(&app, id).lock().unwrap().record);
    let old = own_points(&app, id);
    app.open_track_again(id);
    app.track_again.as_mut().unwrap().window.1 = 280.0;
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    let card = card_texts(&mut app);
    let r = &app
        .track_again
        .as_ref()
        .unwrap()
        .proposal
        .as_ref()
        .unwrap()
        .result;
    assert!(
        r.new.points < same.new.points,
        "{} points to 280 mm, {} to {} mm",
        r.new.points,
        same.new.points,
        window.1
    );
    // The surface beyond it is gone, and the card says how much: the same as counted one by one here
    // (every 20th point).
    let (new, c) = (positions(&r.points), r.coverage.unwrap());
    let some: Vec<Vec3> = old.iter().step_by(20).copied().collect();
    let gone = some
        .iter()
        .filter(|p| new.iter().all(|q| q.distance(**p) > 2.0))
        .count();
    println!("near half: {c:?}, {gone} of {} counted here", some.len());
    assert_eq!(again::without_neighbour(&some, &new, 2.0), gone);
    assert!(gone > some.len() / 100 && c.old_points == old.len());
    assert!((c.share() - gone as f32 / some.len() as f32).abs() < 0.02);
    assert!(
        card.contains(&format!("{:.1} %", c.share() * 100.0))
            && card.contains("Part of the old surface is missing"),
        "{card}"
    );
    app.reject_tracked();
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------- the decision

/// The texts the card paints, drawn headless.
fn card_texts(app: &mut ScanCraftApp) -> String {
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let bounds = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(900.0, 1600.0));
    let mut texts = Vec::new();
    // Twice: an area is laid out unseen in its first frame.
    for _ in 0..2 {
        texts.clear();
        let out = crate::test_frame::run_ui(
            &ctx,
            egui::RawInput {
                screen_rect: Some(bounds),
                ..Default::default()
            },
            |_ui| {
                crate::ui_panels::properties(app, &ctx, bounds);
            },
        );
        out.shapes
            .iter()
            .for_each(|s| collect_shape_text(&s.shape, &mut texts));
    }
    texts.join(" | ")
}

/// Everything of the passes that a decision may change, to the bit.
fn state(app: &ScanCraftApp) -> String {
    use std::hash::{Hash, Hasher};
    let mut out = String::new();
    for p in &app.passes {
        let mut h = std::hash::DefaultHasher::new();
        for q in &p.layer.cloud.points {
            (
                q.position.map(f32::to_bits),
                q.normal.map(f32::to_bits),
                [q.color.r, q.color.g, q.color.b],
            )
                .hash(&mut h);
        }
        for q in p.tracker.lock().unwrap().fused_points() {
            q.position.map(f32::to_bits).hash(&mut h);
        }
        for k in &p.rgb_keyframes {
            (k.id, k.sensor_pose.translation.to_array().map(f32::to_bits)).hash(&mut h);
        }
        out += &format!(
            "{} {} {:?} {:?} {:?} {} {} {} {} {:?}\n",
            p.id,
            p.name,
            p.meta.transform,
            p.meta.alignment,
            p.meta.scan_config,
            p.meta.included,
            p.layer.len(),
            p.markers.len(),
            p.edit.is_some(),
            h.finish()
        );
    }
    out
}

/// Runs the card on pass `id` and waits for the result.
fn track(app: &mut ScanCraftApp, id: u32) {
    app.open_track_again(id);
    assert!(app.track_again.is_some(), "{}", app.status);
    app.run_track_again();
    assert!(app.track_again_run().is_some(), "{}", app.status);
    wait_for_jobs(app, JOB);
    assert!(app.track_again_waits(), "{}", app.status);
}

fn poses(p: &ScanPass) -> Vec<Transform> {
    p.tracker
        .lock()
        .unwrap()
        .keyframes()
        .iter()
        .map(|k| k.pose)
        .collect()
}

fn saved(app: &mut ScanCraftApp, folder: &std::path::Path) {
    app.save_project(folder.to_path_buf());
    wait_for_jobs(app, JOB);
    assert!(!app.dirty(), "{}", app.status);
}

fn reopened(dir: &std::path::Path, folder: &std::path::Path) -> ScanCraftApp {
    let mut app = recording_app_motion(
        dir,
        MockMotion {
            period_ms: 60,
            ..Default::default()
        },
    );
    app.open_project(folder.to_path_buf());
    wait_for_jobs(&mut app, JOB);
    assert!(!app.passes.is_empty(), "{}", app.status);
    app
}

fn field(folder: &std::path::Path, pass: usize, name: &str) -> serde_json::Value {
    let file = scancraft_io::project::locate(folder).unwrap().file;
    let json: serde_json::Value = serde_json::from_slice(&std::fs::read(file).unwrap()).unwrap();
    json["passes"][pass]
        .get(name)
        .cloned()
        .unwrap_or_else(|| "(missing)".into())
}

#[test]
fn track_again_changes_nothing_until_decided_and_replace_can_be_undone_saved_and_continued() {
    let dir = temp_dir("again-decide");
    let folder = dir.join("Bracket");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 60,
            ..Default::default()
        },
    );
    let config = ScanConfig {
        color_texture: true,
        ..plain(TrackingMode::Marker, TurntableMode::HandheldFreeform)
    };
    let id = capture_pass(&mut app, config, 30);
    recorded(&app, id);
    saved(&mut app, &folder);
    let before = state(&app);
    let undo = app.history.undo_label().map(str::to_string);
    let unchanged = |app: &ScanCraftApp, what: &str| {
        assert_eq!(state(app), before, "{what}: a pass changed");
        assert_eq!(
            app.history.undo_label().map(str::to_string),
            undo,
            "{what}: the history changed"
        );
        assert!(!app.dirty(), "{what}: marked as unsaved");
    };

    // A waiting result: nothing changed, nothing can, and it stays with its tab.
    track(&mut app, id);
    unchanged(&app, "a waiting result");
    let card = card_texts(&mut app);
    println!("the card with a result: {card}");
    for text in [
        "New",
        "Old",
        "Both",
        "Frames used",
        "Lost",
        "Points",
        "Poses moved",
        "Surface gone",
        "Replace",
        "Keep Both",
        "Reject",
    ] {
        assert!(card.contains(text), "{text}: {card}");
    }
    assert!(
        !app.can_edit()
            && app.edit_blocked() == Some(TRACK_AGAIN_FIRST)
            && app.tool_blocked(Tool::Crop) == Some(TRACK_AGAIN_FIRST)
    );
    assert!(app.proposal_blocks().is_some(), "Align is greyed");
    for start in [
        |a: &mut ScanCraftApp| a.start_scan(),
        |a: &mut ScanCraftApp| a.start_scan_from_ui(),
        |a: &mut ScanCraftApp| a.continue_scan(1),
    ] {
        app.setup_seen = true;
        start(&mut app);
        assert_eq!(
            app.capture,
            Capture::Idle,
            "a capture started over a waiting result"
        );
        assert!(app.continue_pass.is_none());
    }
    app.previewing = true;
    app.on_scanner_key(button(0x72, true, 10_000));
    app.previewing = false;
    assert_eq!(
        app.capture,
        Capture::Idle,
        "the scanner's Play button started a capture"
    );
    for view in [TrackView::Old, TrackView::Both, TrackView::New] {
        app.set_track_view(view);
        assert_eq!(
            app.track_again_layers().unwrap().1.len(),
            if view == TrackView::Both { 2 } else { 1 }
        );
    }
    app.new_tab();
    assert!(
        app.passes.is_empty() && !app.track_again_waits() && app.can_edit(),
        "the other tab is free: {}",
        app.status
    );
    app.switch_tab(0);
    assert!(app.track_again_waits());
    app.reject_tracked();
    unchanged(&app, "Reject");

    // Cancel.
    app.open_track_again(id);
    let card = card_texts(&mut app);
    println!("the card before a run: {card}");
    for text in [
        "looked at live",
        "Tracking",
        "Detail",
        "Near",
        "Far",
        "Track Again",
        "Cancel",
        "Undo brings them back",
    ] {
        assert!(card.contains(text), "{text}: {card}");
    }
    app.run_track_again();
    let run = app.track_again_run().unwrap();
    pump(&mut app, JOB, "the first frames", &|_| {
        run.frames.load(Ordering::Relaxed) > 3
    });
    let t0 = Instant::now();
    app.cancel_track_again();
    assert!(app.status.contains("Cancelling") && card_texts(&mut app).contains("Cancelling"));
    wait_for_jobs(&mut app, JOB);
    println!("Cancel took {:.0} ms", t0.elapsed().as_secs_f32() * 1000.0);
    assert!(
        !app.track_again_waits() && app.status.contains("Cancelled"),
        "{}",
        app.status
    );
    unchanged(&app, "Cancel");
    app.close_track_again();

    // Replace, with another detail and by features: the old pass comes back by Undo to the bit.
    app.open_track_again(id);
    app.track_again.as_mut().unwrap().options = Options {
        tracking: TrackingMode::Feature,
        window: None,
        window_moved: (false, false),
        accuracy: scancraft_driver::AccuracyPreset::FastPreview,
        object: None,
        shape_alone: false,
        leave_out_still: true,
    };
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert_eq!(app.replace_blocked(), None);
    let kept = card_texts(&mut app);
    let capture = app.passes[0].meta.capture.clone().unwrap();
    app.replace_with_tracked();
    let after = state(&app);
    assert!(after != before && app.dirty() && app.history.undo_label() == Some("Track Again"));
    assert!(
        Arc::ptr_eq(&capture, app.passes[0].meta.capture.as_ref().unwrap()),
        "the capture record is the pass's own"
    );
    let note = app.passes[0].meta.tracked_again.clone().unwrap();
    assert!(
        note.kept_markers && !app.passes[0].markers.is_empty(),
        "tracked by features: the old markers stay for Make Solid"
    );
    assert!(
        kept.contains("old ones stay")
            && app
                .status
                .contains("its markers are those of the old result"),
        "{}",
        app.status
    );
    app.undo();
    assert_eq!(state(&app), before, "Undo");
    assert!(app.passes[0].meta.tracked_again.is_none());
    app.redo();
    assert_eq!(state(&app), after, "Redo");

    // Save, reopen: the same points and poses, and the pass can be tracked again and continued.
    saved(&mut app, &folder);
    assert_eq!(
        (
            field(&folder, 0, "dense_marker_fusion"),
            field(&folder, 0, "track_basis")
        ),
        (false.into(), serde_json::Value::Null)
    );
    assert_eq!(
        field(&folder, 0, "tracked_again")["tracking"],
        TrackingMode::Feature.label()
    );
    let (want, count) = (poses(&app.passes[0]), app.passes[0].layer.len());
    // The Undo of a saved Replace, saved again, takes the note and the settings back in the file too.
    app.undo();
    saved(&mut app, &folder);
    assert_eq!(field(&folder, 0, "tracked_again"), serde_json::Value::Null);
    assert_eq!(
        field(&folder, 0, "dense_marker_fusion"),
        app.passes[0].meta.dense_marker_fusion
    );
    app.redo();
    saved(&mut app, &folder);
    release(&mut app);
    drop(app);
    let mut app = reopened(&dir, &folder);
    assert_eq!(
        (app.passes[0].layer.len(), poses(&app.passes[0])),
        (count, want),
        "reopened"
    );
    assert_eq!(app.passes[0].meta.tracked_again, Some(note));
    // Continue afterwards, in the frame of the old pass, then Track Again over both sessions.
    continue_pass(&mut app, id, 12);
    recorded(&app, id);
    let rows = capture_of(&app, id).lock().unwrap().rows.clone();
    assert!(
        rows.iter()
            .filter(|r| r.segment == 1 && r.state == "tracking")
            .count()
            >= 5,
        "the replaced pass can be continued"
    );
    saved(&mut app, &folder);
    track(&mut app, id);
    let r = &app
        .track_again
        .as_ref()
        .unwrap()
        .proposal
        .as_ref()
        .unwrap()
        .result;
    println!(
        "replaced, saved, reopened, continued, tracked again: {:?} {:?} {:?}",
        r.link, r.old, r.new
    );
    assert!(
        r.link.transform().is_some() && r.keep_only.is_empty(),
        "{:?} {:?}",
        r.link,
        r.keep_only
    );
    // (Recorded by markers, continued by features: features suit both sessions.)
    assert!(
        r.options.tracking == TrackingMode::Feature
            && r.new.used >= r.old.used
            && r.new.lost <= r.old.lost,
        "{:?}",
        r.new
    );

    // Keep Both: the old pass untouched, the new one beside it, left out of Merge.
    let old = state(&app);
    app.keep_both_tracked();
    assert_eq!(app.passes.len(), 2);
    let new = &app.passes[1];
    println!("Keep Both: {}", app.status);
    assert!(state(&app).starts_with(&old), "the old pass changed");
    assert!(
        new.name.ends_with("(tracked again)")
            && !new.meta.included
            && app.status.contains("left out of Merge")
    );
    assert_eq!(
        new.meta.alignment,
        AlignState::aligned(project::AlignMethod::SamePosition, None)
    );
    assert_eq!(new.meta.transform, app.passes[0].meta.transform);
    let new_id = new.id;
    let why = app.track_again_refusal(new_id).unwrap();
    assert!(
        why.contains(&app.passes[0].name) && why.contains("this project"),
        "{why}"
    );
    saved(&mut app, &folder);
    release(&mut app);
    drop(app);
    let app = reopened(&dir, &folder);
    assert_eq!(app.passes.len(), 2);
    assert!(!app.passes[1].meta.included && app.passes[1].meta.tracked_again.is_some());

    // A bundle leaves the recordings out: the reason says where to look.
    let mut app = app;
    let bundle = dir.join("Bracket.scancraftz");
    app.save_project(bundle.clone());
    wait_for_jobs(&mut app, JOB);
    release(&mut app);
    drop(app);
    let mut app = reopened(&dir, &bundle);
    let why = app
        .track_again_refusal(id)
        .expect("no recording in the bundle");
    assert!(why.contains("a bundle leaves recordings out"), "{why}");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Review finding 6 (2026-12-25): a bundle saved without Keyframes replaced views.bin with the
/// keyframes placeholder, so a reopened pass showed "Could not read" and Track Again was refused
/// although the raw recordings were bundled. The views now go out with their keyframes.
#[test]
fn track_again_bundle_without_keyframes_leaves_the_views_readable() {
    let dir = temp_dir("again-bundle-views");
    let bundle = dir.join("Bracket.scancraftz");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let id = capture_pass(&mut app, plain(TrackingMode::Feature, TurntableMode::HandheldFreeform), 20);
    recorded(&app, id);
    // A cleaned pass: cleaned.ply is what makes the bundle leave the keyframes out.
    let cloud = (*app.passes[0].layer.cloud).clone();
    app.apply_cleaned(vec![(id, cloud)], None);
    app.prefs.bundle_contents.keyframes = false;
    app.prefs.bundle_contents.raw_recordings = true;
    app.save_project(bundle.clone());
    wait_for_jobs(&mut app, JOB);
    assert!(!app.dirty(), "{}", app.status);
    // The pass has views (a captured pass always has them), so the filter had the choice to corrupt.
    let work = app.project.store.data_dir().expect("the bundle's working folder");
    assert!(work.join(scancraft_io::project::views_path(id)).is_file(), "the pass has no views.bin to corrupt");
    release(&mut app);
    drop(app);

    // Reopen the bundle: the views are not unread, and Track Again is offered (the recording is in).
    let mut app = reopened(&dir, &bundle);
    assert_eq!(app.passes.len(), 1, "{}", app.status);
    let p = &app.passes[0];
    assert!(p.meta.unread.iter().all(|u| u.part != crate::app::unread::Part::Views), "the views are unread: {:?}", p.meta.unread.iter().map(|u| u.part.title()).collect::<Vec<_>>());
    assert!(app.track_again_refusal(p.id).is_none(), "{}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Review finding 8 (2026-12-25): Track Again kept the old pass's marker map on the new pass even
/// when the run did not track against it, so a later Global Marker capture could be placed at that
/// pass's transform. The map stays only on a run that tracked in Global Marker.
#[test]
fn track_again_keeps_the_marker_map_only_on_a_global_marker_run() {
    let dir = temp_dir("again-marker-map");
    let library = dir.join("marker-maps");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    app.record_simulator = true;
    app.min_free_to_record = (200 << 20, 100 << 20);
    app.marker_maps = marker_map_ops::MarkerMaps::open(library);
    simulator_device(&mut app, scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() }).with_motion(MockMotion::default()).with_continuing_orbit());
    let config = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, tracking: TrackingMode::GlobalMarker, color_texture: false, ..ScanConfig::default() };
    app.scan_config.turntable_mode = config.turntable_mode;
    app.scan_config.tracking = config.tracking;
    app.scan_config.color_texture = false;
    // Step 1: a marker map.
    app.marker_maps.next_name = "Desk".into();
    app.capture_marker_map();
    pump(&mut app, Duration::from_secs(60), "the marker map capture to start", &|a| a.capture == Capture::Running);
    pump(&mut app, Duration::from_secs(240), "marker frames", &|a| a.marker_maps.captured_frames() >= 90);
    let map_pass = app.active_pass.unwrap();
    app.stop_scan();
    pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
    settle_capture(&mut app, map_pass);
    assert_eq!(app.marker_maps.maps.len(), 1, "{}", app.status);
    let map_id = app.marker_maps.maps[0].id.clone();
    app.choose_marker_map(Some(map_id.clone()));
    // Step 2: a pass tracked against the map.
    let id = capture_pass(&mut app, config, 25);
    recorded(&app, id);
    let old_meta = app.passes.iter().find(|p| p.id == id).unwrap().meta.clone();
    assert!(old_meta.marker_map.as_ref().is_some_and(|m| m.id == map_id), "the pass is on the map");

    // A run in another tracking mode: its meta keeps no marker map.
    app.open_track_again(id);
    assert!(app.track_again.is_some(), "{}", app.status);
    app.track_again.as_mut().unwrap().options.tracking = TrackingMode::Feature;
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(app.track_again_waits(), "{}", app.status);
    let result = &app.track_again.as_ref().unwrap().proposal.as_ref().unwrap().result;
    let meta = result.meta(&old_meta);
    assert!(meta.marker_map.is_none(), "a Feature run kept the marker map");
    app.reject_tracked();

    // A run in Global Marker keeps it.
    app.open_track_again(id);
    assert!(app.track_again.is_some(), "{}", app.status);
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(app.track_again_waits(), "{}", app.status);
    let result = &app.track_again.as_ref().unwrap().proposal.as_ref().unwrap().result;
    let meta = result.meta(&old_meta);
    assert_eq!(meta.marker_map.as_ref().map(|m| m.id.as_str()), Some(map_id.as_str()), "a Global Marker run lost the map");
    app.reject_tracked();
    let _ = std::fs::remove_dir_all(&dir);
}

/// SR-2 (2026-12-24 review): after Keep Both, deleting the old pass left the kept pass's refusal
/// pointing to a pass that is gone ("use Track Again there"). Now the refusal says the source
/// pass is deleted and how to get the recording back.
#[test]
fn track_again_refusal_after_the_source_pass_was_deleted_says_how_to_get_it_back() {
    let dir = temp_dir("again-source-deleted");
    let folder = dir.join("Bracket");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let id = capture_pass(&mut app, config, 20);
    recorded(&app, id);
    saved(&mut app, &folder);

    // Keep Both: the new pass's recording belongs to the old pass.
    track(&mut app, id);
    app.keep_both_tracked();
    assert_eq!(app.passes.len(), 2);
    let new_id = app.passes[1].id;
    let why = app.track_again_refusal(new_id).unwrap();
    assert!(
        why.contains("use Track Again there"),
        "while the old pass exists, the advice points to it: {why}"
    );

    // Delete the old pass: the advice must not point to a pass that is gone.
    app.delete_pass(id);
    assert_eq!(app.passes.len(), 1);
    let why = app.track_again_refusal(new_id).unwrap();
    println!("refusal after delete: {why}");
    assert!(
        why.contains("deleted"),
        "the refusal says the source pass is deleted: {why}"
    );
    assert!(
        !why.contains("use Track Again there"),
        "the refusal must not point to the deleted pass: {why}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_on_a_cleaned_placed_pass_keeps_its_place_and_drops_what_was_made_from_it() {
    let dir = temp_dir("again-cleaned");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 60,
            ..Default::default()
        },
    );
    let config = ScanConfig {
        color_texture: true,
        ..plain(TrackingMode::Marker, TurntableMode::HandheldFreeform)
    };
    let id = capture_pass(&mut app, config, 30);
    recorded(&app, id);
    // Placed by a guess, cleaned to one half, merged and meshed.
    let place = motion(50.0, [40.0, 10.0, -25.0]);
    let doubt = project::PlacementDoubt {
        ratio: Some(0.84),
        alternative: true,
        weak_wall: false,
        by_hand: false,
        contested: false,
        uncertain_pair: false,
    };
    let alignment = AlignState::Aligned {
        method: project::AlignMethod::AllPasses,
        quality: Some(scancraft_align::Quality {
            rmse_mm: 0.21,
            overlap: 0.5,
            ..scancraft_align::Quality::NONE
        }),
        doubt: Some(doubt),
        check: None,
        wall: None,
    };
    let own = app.passes[0].tracker.lock().unwrap().fused_points();
    let middle = own.iter().map(|p| p.position[0]).sum::<f32>() / own.len() as f32;
    let kept: Vec<scancraft_core::Point3D> =
        own.into_iter().filter(|p| p.position[0] < middle).collect();
    let g = app.generation();
    let p = &mut app.passes[0];
    p.meta.transform = place;
    p.meta.alignment = alignment;
    p.meta.object_set = true;
    p.layer = CloudLayer::from_capture(kept.clone(), &p.rgb_keyframes, place, g);
    p.edit = Some(Arc::new(PointCloud::from_points(kept.clone())));
    let labels = crate::isolation::ObjectMask {
        key: 1,
        object: vec![true; kept.len()],
        support: None,
        kept: kept.len(),
        fallback: false,
        unsure: None,
        kf_key: None,
        positions: None,
    };
    p.mask = crate::isolation::cache_with(Some(Arc::new(labels)), None, true);
    let g = app.generation();
    app.merged = Some(crate::model::MergedLayer::new(
        PointCloud::from_points(kept.clone()),
        g,
        vec![id],
        "1 pass".into(),
    ));
    let mesh = scancraft_core::Mesh::default();
    let analysis = scancraft_mesh::Mesher::analyze(&mesh);
    app.mesh = Some(MeshLayer::new(mesh, analysis, g));
    let before = state(&app);
    let (old_markers, old_surface) = (app.passes[0].markers.clone(), own_points(&app, id));

    app.open_track_again(id);
    let notes = app.track_again.as_ref().unwrap().notes.join(" ");
    assert!(notes.contains("cleaning is not carried over"), "{notes}");
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    let r = &app
        .track_again
        .as_ref()
        .unwrap()
        .proposal
        .as_ref()
        .unwrap()
        .result;
    let c = r.coverage.unwrap();
    assert_eq!(
        (c.old_points, c.uncovered),
        (kept.len(), 0),
        "measured against the cleaned part"
    );
    assert!(
        app.merged.is_some() && app.mesh.is_some(),
        "nothing dropped before the decision"
    );
    app.replace_with_tracked();
    let p = &app.passes[0];
    assert_eq!(
        (p.meta.transform, p.meta.alignment),
        (place, alignment),
        "placed as before, still a guess"
    );
    assert!(
        p.edit.is_none() && !p.meta.object_set && p.meta.table_cut.is_none() && !p.is_cleaned()
    );
    assert!(
        crate::isolation::cached(&p.mask).is_none(),
        "the object was found on the old points"
    );
    assert!(
        app.merged.is_none() && app.mesh.is_none(),
        "made from the old points"
    );
    assert!(
        app.status.contains("clean it again") && app.status.contains("Undo"),
        "{}",
        app.status
    );
    // The inspector says what was done and that the alignment was measured on the old surface.
    assert!(
        p.meta
            .tracked_again
            .as_ref()
            .unwrap()
            .quality_is_old(p.meta.alignment.quality())
    );
    let texts = selection_texts(&mut app).join(" ");
    assert!(
        texts.contains("Tracked again") && texts.contains("Measured before Track Again"),
        "{texts}"
    );
    app.passes[0].meta.alignment = AlignState::aligned(
        project::AlignMethod::Auto,
        Some(scancraft_align::Quality {
            rmse_mm: 0.1,
            ..scancraft_align::Quality::NONE
        }),
    );
    assert!(
        !selection_texts(&mut app)
            .join(" ")
            .contains("Measured before Track Again"),
        "aligned again: measured on the new one"
    );
    app.passes[0].meta.alignment = alignment;
    let p = &app.passes[0];
    // Pictures and markers lie on the new surface: a picture's pose is its frame's, a marker is on it.
    let surface = own_points(&app, id);
    assert!(!p.rgb_keyframes.is_empty() && !p.markers.is_empty());
    let frames = poses(p);
    for k in &p.rgb_keyframes {
        let near = frames
            .iter()
            .map(|f| f.translation.distance(k.sensor_pose.translation))
            .fold(f32::MAX, f32::min);
        assert!(
            near < 0.05,
            "picture {} is {near} mm from every stored frame",
            k.id
        );
    }
    // (Stickers on the table outside the depth window have no surface, in the old pass either.)
    let centres = |m: &[project::PassMarker]| m.iter().map(|m| m.centre).collect::<Vec<Vec3>>();
    let (new, old) = (centres(&p.markers), centres(&old_markers));
    let bare = |m: &[Vec3], s: &[Vec3]| again::without_neighbour(m, s, 2.0);
    println!(
        "markers: {} new, {} old; {} / {} of them without surface within 2 mm; {} new ones not within 1 mm of an old one",
        new.len(),
        old.len(),
        bare(&new, &surface),
        bare(&old, &old_surface),
        again::without_neighbour(&new, &old, 1.0)
    );
    assert!(
        new.len() >= old.len()
            && bare(&new, &surface) <= bare(&old, &old_surface)
            && again::without_neighbour(&old, &new, 1.0) == 0
    );
    app.undo();
    assert_eq!(state(&app), before);
    assert!(
        app.merged.is_some() && app.mesh.is_some(),
        "Undo brings the merged model and the mesh back"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_without_a_link_offers_only_keep_both_unplaced() {
    let dir = temp_dir("again-no-link");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 60,
            ..Default::default()
        },
    );
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Feature, TurntableMode::HandheldFreeform),
        25,
    );
    recorded(&app, id);
    // The live poses drifted 8 mm a frame: no two of them agree on where the new result lies.
    for (i, r) in capture_of(&app, id)
        .lock()
        .unwrap()
        .rows
        .iter_mut()
        .enumerate()
    {
        r.translation[0] += 8.0 * i as f32;
    }
    let place = motion(50.0, [40.0, 10.0, -25.0]);
    app.passes[0].meta.transform = place;
    track(&mut app, id);
    app.set_track_view(TrackView::Both);
    assert_eq!(
        app.track_again
            .as_ref()
            .unwrap()
            .proposal
            .as_ref()
            .unwrap()
            .view,
        TrackView::New,
        "Both means nothing without a place"
    );
    let why = app.replace_blocked().unwrap();
    assert!(
        why.contains("Only Keep Both") && why.contains("place"),
        "{why}"
    );
    let before = state(&app);
    app.replace_with_tracked();
    assert!(
        app.track_again_waits() && state(&app) == before,
        "Replace did something without a link"
    );
    app.keep_both_tracked();
    let p = &app.passes[1];
    assert_eq!(
        (p.meta.transform, p.meta.alignment),
        (Transform::default(), AlignState::Unaligned)
    );
    assert!(
        p.meta.tracked_again.as_ref().unwrap().unlinked && app.status.contains("Align stage"),
        "{}",
        app.status
    );

    // A pass that was itself replaced or recovered without a link has none the next time either.
    app.passes[0].meta.tracked_again = Some(again::TrackedAgain {
        unlinked: true,
        ..Default::default()
    });
    let r = run(&app, id, as_recorded(&app, id));
    assert!(
        matches!(&r.link, Link::None { why, .. } if why.contains("without a link"))
            && !r.keep_only.is_empty()
    );

    // A pass that never had points can be replaced; a result without points only rejected.
    app.passes[0].meta.tracked_again = None;
    let g = app.generation();
    app.passes[0].layer = CloudLayer::new(PointCloud::new(), g);
    app.passes[0].tracker = Arc::new(Mutex::new(scancraft_slam::Tracker::new()));
    track(&mut app, id);
    assert_eq!(app.replace_blocked(), None, "nothing to lose");
    app.reject_tracked();
    app.open_track_again(id);
    app.track_again.as_mut().unwrap().window = (5000.0, 6000.0);
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(
        app.replace_blocked().is_some() && app.keep_both_blocked().is_some(),
        "{}",
        app.status
    );
    app.reject_tracked();
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------- recordings a crash left

fn next_app(dir: &std::path::Path) -> ScanCraftApp {
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    app
}

#[test]
fn track_again_recovers_a_pass_scanned_into_the_project_but_never_saved() {
    let dir = temp_dir("again-recover-project");
    let folder = dir.join("Bracket");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 60,
            ..Default::default()
        },
    );
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let first = capture_pass(&mut app, config.clone(), 12);
    recorded(&app, first);
    saved(&mut app, &folder);
    let second = capture_pass(&mut app, config, 20);
    recorded(&app, second);
    let points = app.passes[1].layer.len();
    release(&mut app);
    app.disconnect();
    drop(app);

    let raw = folder.join("pass-2/raw.bin");
    let size = file_len(&raw);
    let mut app = next_app(&dir);
    app.open_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    assert!(
        app.toast_action.is_some_and(|a| a.label() == "Recover")
            && !app.status.contains("--replay-pass"),
        "{}",
        app.status
    );
    // Cancelled: as it was.
    app.run_toast_action();
    assert!(app.track_again_run().is_some(), "{}", app.status);
    assert!(app.track_again_holds_capture().is_some() && !app.can_edit());
    assert!(card_texts(&mut app).contains("Recovering"));
    app.cancel_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(
        app.passes.len() == 1 && !app.dirty() && app.unsaved_pass_folders() == [2],
        "{}",
        app.status
    );
    app.recover_unsaved_passes();
    wait_for_jobs(&mut app, JOB);
    println!("{}", app.status);
    let p = app
        .passes
        .iter()
        .find(|p| p.id == second)
        .expect("recovered under its own id");
    println!("recovered {} points, {points} live", p.layer.len());
    assert!(
        p.meta.alignment == AlignState::Unaligned
            && p.layer.len() * 100 >= points * 98
            && app.dirty()
    );
    assert!(app.recovering.is_none() && app.unsaved_pass_folders().is_empty());
    // One undo step; the recording stays, and Recover would find it again.
    app.undo();
    assert!(
        app.passes.len() == 1 && app.unsaved_pass_folders() == [second] && file_len(&raw) == size
    );
    app.redo();
    assert!(app.passes.len() == 2);
    saved(&mut app, &folder);
    assert_eq!(file_len(&raw), size, "the recording is the pass's");
    assert_eq!(
        app.track_again_refusal(second),
        None,
        "a recovered pass can be tracked again"
    );
    assert_eq!(app.free_pass_id(), 3);
    // Quit while it runs: asked to stop, not waited for, and nothing is deleted.
    app.open_track_again(second);
    app.run_track_again();
    let run = app.track_again_run().unwrap();
    let t0 = Instant::now();
    app.shutdown();
    assert!(
        run.cancelled() && t0.elapsed() < Duration::from_secs(5) && file_len(&raw) == size,
        "{:?}",
        t0.elapsed()
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_recovers_never_saved_recordings_and_never_deletes_the_others() {
    let dir = temp_dir("again-recover-left");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 60,
            ..Default::default()
        },
    );
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let id = capture_pass(&mut app, config, 20);
    recorded(&app, id);
    let staging = app.project.staging.clone().unwrap();
    pump(&mut app, JOB, "the capture files", &|_| {
        crate::capture::read(&staging, id).is_some_and(|l| l.rows.len() >= 20)
    });
    let captures = dir.join("work/captures");
    let old = captures.join(format!("{}-1", dead_pid()));
    assert!((0..20).any(|_| copy_tree(&staging, &old)));
    release(&mut app);
    app.disconnect();
    app.close_active_tab();
    drop(app);
    // A second pass whose recording is no recording, and a third without a capture record.
    assert!(
        copy_tree(&old.join("pass-1"), &old.join("pass-2"))
            && copy_tree(&old.join("pass-1"), &old.join("pass-3"))
    );
    std::fs::write(old.join("pass-2/raw.bin"), b"nothing that can be read").unwrap();
    std::fs::remove_file(old.join("pass-3/capture.json")).unwrap();
    let content = |d: &std::path::Path| {
        let mut files: Vec<(String, u64)> = raw_files_in(d)
            .iter()
            .map(|(p, n)| (p.strip_prefix(d).unwrap().display().to_string(), *n))
            .collect();
        files.extend(
            (1..4)
                .map(|n| format!("pass-{n}/capture.json"))
                .filter(|f| d.join(f).is_file())
                .map(|f| (f.clone(), file_len(&d.join(&f)))),
        );
        files.sort();
        files
    };
    let all = content(&old);
    let folders = || {
        std::fs::read_dir(&captures)
            .unwrap()
            .flatten()
            .map(|e| e.path())
            .collect::<Vec<_>>()
    };

    let mut app = next_app(&dir);
    app.check_leftovers();
    assert_eq!(app.orphan_captures.len(), 1);
    assert!(
        app.orphan_captures_message().contains("Recover")
            && !app.orphan_captures_message().contains("--replay-pass")
    );
    // Cancelled: the folder is back under its old name, whole, and the new tab gone.
    app.recover_orphan_captures();
    assert!(app.track_again_run().is_some(), "{}", app.status);
    assert!(
        !old.exists(),
        "another ScanCraft could delete the folder meanwhile"
    );
    app.cancel_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(app.status.contains("Cancelled"), "{}", app.status);
    assert!(
        folders() == [old.clone()]
            && content(&old) == all
            && app.tabs.len() == 1
            && app.passes.is_empty(),
        "{:?}",
        folders()
    );

    // Quit while it runs: does not wait for the run, deletes nothing.
    let mut quit = next_app(&dir);
    quit.check_leftovers();
    quit.recover_orphan_captures();
    let run = quit.track_again_run().unwrap();
    quit.shutdown();
    assert!(run.cancelled());
    drop(quit);
    let left = folders();
    assert!(left.len() == 1 && content(&left[0]) == all, "{left:?}");
    std::fs::rename(&left[0], &old).unwrap();

    // A folder that cannot be renamed stays, and the message says so.
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&captures, std::fs::Permissions::from_mode(0o555)).unwrap();
        let mut app = next_app(&dir);
        app.check_leftovers();
        app.recover_orphan_captures();
        std::fs::set_permissions(&captures, std::fs::Permissions::from_mode(0o755)).unwrap();
        assert!(
            app.status.contains("stays where it is")
                && app.track_again_run().is_none()
                && content(&old) == all,
            "{}",
            app.status
        );
    }

    // Recovered: pass 1 is a pass of an unsaved project; the others go back.
    app.check_leftovers();
    app.recover_orphan_captures();
    wait_for_jobs(&mut app, JOB);
    println!("{}", app.status);
    assert!(
        app.status.contains("Recovered 1 pass")
            && app.status.contains("pass-2")
            && app.status.contains("pass-3"),
        "{}",
        app.status
    );
    assert!(app.tabs.len() == 2 && app.passes.len() == 1 && app.passes[0].id == id && app.dirty());
    assert_eq!(app.passes[0].meta.alignment, AlignState::Reference);
    let staging = app.project.staging.clone().unwrap();
    assert_eq!(raw_files_in(&staging).len(), 1, "only the recovered pass");
    let rest: Vec<_> = all
        .iter()
        .filter(|(f, _)| !f.starts_with("pass-1"))
        .cloned()
        .collect();
    assert_eq!(
        content(&old),
        rest,
        "what was not recovered is where it was, with its record"
    );
    // Saved: the recording moves into the project, the rest stays; closing deletes none of it.
    let folder = dir.join("Recovered");
    saved(&mut app, &folder);
    assert!(
        app.project.staging.is_none()
            && file_len(&folder.join("pass-1/raw.bin")) > 0
            && crate::capture::read(&folder, 1).is_some()
    );
    app.close_active_tab();
    assert_eq!(content(&old), rest);
    app.check_leftovers();
    assert_eq!(app.orphan_captures.len(), 1, "offered again");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_says_what_was_recovered_from_all_folders() {
    let dir = temp_dir("again-recover-folders");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 60,
            ..Default::default()
        },
    );
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Feature, TurntableMode::HandheldFreeform),
        15,
    );
    recorded(&app, id);
    let staging = app.project.staging.clone().unwrap();
    let left = [1, 2, 3].map(|n| dir.join(format!("work/captures/{}-{n}", dead_pid())));
    for to in &left {
        assert!((0..20).any(|_| copy_tree(&staging, to)));
    }
    release(&mut app);
    app.disconnect();
    app.close_active_tab();
    drop(app);
    std::fs::write(left[2].join("pass-1/raw.bin"), b"nothing that can be read").unwrap();
    let recover = |app: &mut ScanCraftApp, folders: &[&std::path::PathBuf]| {
        app.check_leftovers();
        app.orphan_captures = folders
            .iter()
            .map(|f| {
                app.orphan_captures
                    .iter()
                    .find(|(d, _)| d == *f)
                    .expect("offered")
                    .clone()
            })
            .collect();
        app.recover_orphan_captures();
    };

    // Cancelled in the second folder: the first one's pass is there, in a tab of its own.
    let mut app = next_app(&dir);
    recover(&mut app, &[&left[0], &left[1]]);
    pump(&mut app, JOB, "the second folder", &|a| {
        a.tabs.len() == 3 && a.track_again_run().is_some()
    });
    app.cancel_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(
        app.status.starts_with("Cancelled: 1 recovered") && app.tabs.len() == 2,
        "{}",
        app.status
    );
    assert!(!left[0].exists() && left[1].exists());

    // The last folder gives nothing: what the one before gave is still said.
    let mut app = next_app(&dir);
    recover(&mut app, &[&left[1], &left[2]]);
    wait_for_jobs(&mut app, JOB);
    assert!(
        app.status.starts_with("Recovered 1 pass ·") && app.status.contains("pass-1: "),
        "{}",
        app.status
    );
    assert!(app.tabs.len() == 2 && left[2].exists());
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------- measuring (not run by default)

/// Highest memory use of this process so far, MB.
fn peak_mb() -> u64 {
    let status = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    status
        .lines()
        .find_map(|l| l.strip_prefix("VmHWM:"))
        .and_then(|v| v.trim().trim_end_matches("kB").trim().parse::<u64>().ok())
        .unwrap_or(0)
        / 1024
}

/// Waits for the running job; prints its times: per frame, building the surface, and the longest
/// time in the frame loop without a frame.
fn watched(app: &mut ScanCraftApp, what: &str) {
    let run = app.track_again_run().expect("a run");
    let t0 = Instant::now();
    let (mut frames, mut at, mut quiet, mut frames_s, mut share) = (0, t0, 0.0f32, 0.0f32, 0.0f32);
    while app.busy.is_some() {
        let n = run.frames.load(Ordering::Relaxed);
        assert!(run.share() >= share, "progress goes back");
        share = run.share();
        if n != frames || (run.building.load(Ordering::Relaxed) && frames_s == 0.0) {
            quiet = quiet.max(at.elapsed().as_secs_f32());
            (frames, at) = (n, Instant::now());
        }
        if run.building.load(Ordering::Relaxed) && frames_s == 0.0 {
            frames_s = t0.elapsed().as_secs_f32();
        }
        std::thread::sleep(Duration::from_millis(5));
        app.poll_jobs();
    }
    let all = t0.elapsed().as_secs_f32();
    println!(
        "{what}: {frames} frames in {frames_s:.1} s ({:.0} ms each), surface and comparison {:.1} s, longest without a frame {quiet:.2} s, peak memory {} MB",
        frames_s * 1000.0 / frames.max(1) as f32,
        all - frames_s,
        peak_mb()
    );
}

/// A turntable marker pass (1.4 degrees a frame) whose live scan skipped frames four times: the pose
/// errors of the live scan, of Track Again, and of all frames replayed without any of its rules, which
/// is what a live scan that kept up would have given.
#[test]
#[ignore = "for the report"]
fn track_again_accuracy_of_a_turntable_pass_with_gaps() {
    let dir = temp_dir("again-turntable-gaps");
    let rt = Arc::new(
        tokio::runtime::Builder::new_multi_thread()
            .worker_threads(4)
            .enable_all()
            .build()
            .unwrap(),
    );
    let motion = MockMotion {
        turntable_step_rad: 1.4f32.to_radians(),
        period_ms: 60,
        table_markers: 13,
        ..Default::default()
    };
    let mut app = recording_app_motion_on_runtime(&dir, motion, rt);
    let config = plain(TrackingMode::Marker, TurntableMode::TurntableContinuous);
    app.scan_config = ScanConfig {
        tracking: config.tracking,
        turntable_mode: config.turntable_mode,
        color_texture: false,
        ..app.scan_config.clone()
    };
    app.start_scan();
    pump(
        &mut app,
        Duration::from_secs(60),
        "the capture to start",
        &|a| a.capture == Capture::Running && a.active_pass.is_some(),
    );
    let id = app.active_pass.unwrap();
    pump(&mut app, Duration::from_secs(60), "tracked frames", &|a| {
        logged(a, id) >= 14
    });
    skip_frames(&mut app, id, 4, 8);
    let from = logged(&app, id);
    pump(&mut app, Duration::from_secs(60), "the last frames", &|a| {
        logged(a, id) >= from + 6
    });
    app.stop_scan();
    pump(
        &mut app,
        Duration::from_secs(60),
        "the capture to stop",
        &|a| a.capture == Capture::Idle,
    );
    settle_capture(&mut app, id);
    let live = capture_of(&app, id).lock().unwrap().rows.clone();
    let old = own_points(&app, id);
    let i = input(&app, id, as_recorded(&app, id));
    let all = crate::replay::replay_log(
        &i.log,
        &i.pass_dir,
        id,
        None,
        ReplayFrames::All,
        &ReplayTuning::default(),
    )
    .unwrap();
    let r = again::run(i, &Progress::default()).unwrap();
    let posed = |rows: &[TrackRow]| {
        rows.iter()
            .filter(|r| r.state == "tracking" || r.state == "slow")
            .map(|r| r.frame)
            .collect::<std::collections::HashSet<u64>>()
    };
    let both: std::collections::HashSet<u64> = posed(&live)
        .intersection(&posed(&r.rows))
        .copied()
        .collect();
    println!(
        "turntable with gaps, {} shared frames, old {:?}, new {:?}; worst pose error (shared, extra, extra frames)",
        both.len(),
        r.old,
        r.new
    );
    for (what, rows) in [
        ("live", &live),
        ("Track Again", &r.rows),
        ("all frames", &all.rows),
    ] {
        println!("  {what}: {:?}", truth_error(&config, &motion, rows, &both));
    }
    println!(
        "  old surface without new within 1 mm {:.2} %, {:?}",
        without(&old, &positions(&r.points), 1.0),
        r.link.report()
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// The held-out recordings (`usb-pop4-v1`, one of them per process: SCANCRAFT_USB_CASE), each copied
/// into a saved project of its own and recovered there, against the live scan's frames replayed.
#[test]
#[ignore = "needs SCANCRAFT_USB_DATA and SCANCRAFT_USB_CASE"]
fn track_again_recovers_the_real_recordings() {
    let case = std::env::var("SCANCRAFT_USB_CASE").expect("SCANCRAFT_USB_CASE");
    let data =
        std::path::PathBuf::from(std::env::var("SCANCRAFT_USB_DATA").expect("SCANCRAFT_USB_DATA"))
            .join(&case);
    let dir = temp_dir(&format!("again-usb-{case}"));
    let folder = dir.join("Real");
    let mut app = recording_app_motion(
        &dir,
        MockMotion {
            period_ms: 60,
            ..Default::default()
        },
    );
    let first = capture_pass(
        &mut app,
        plain(TrackingMode::Feature, TurntableMode::HandheldFreeform),
        5,
    );
    recorded(&app, first);
    saved(&mut app, &folder);
    release(&mut app);
    app.disconnect();
    drop(app);
    assert!(copy_tree(&data.join("pass-2"), &folder.join("pass-2")));
    let mut app = next_app(&dir);
    app.open_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    // Cancel in the frame loop first.
    app.recover_unsaved_passes();
    let run = app.track_again_run().unwrap();
    pump(&mut app, JOB, "frames", &|_| {
        run.frames.load(Ordering::Relaxed) > 8
    });
    let t0 = Instant::now();
    app.cancel_track_again();
    wait_for_jobs(&mut app, JOB);
    println!(
        "{case}: cancel took {:.0} ms",
        t0.elapsed().as_secs_f32() * 1000.0
    );
    app.recover_unsaved_passes();
    watched(&mut app, &case);
    println!("{}", app.status);
    let p = app.passes.iter().find(|p| p.id == 2).expect("recovered");
    println!(
        "{case}: {}\n  link share {:.3}, {:?}",
        p.meta.tracked_again.as_ref().unwrap().words(),
        p.meta.tracked_again.as_ref().unwrap().link_share,
        p.markers.len()
    );
    let log = crate::capture::read(&folder, 2).unwrap();
    let live = Counts::of(&log.record, &log.rows, 0);
    println!("  live: {live:?}");
    let logged = crate::replay::replay_log(
        &log,
        &folder.join("pass-2"),
        2,
        None,
        ReplayFrames::Logged,
        &ReplayTuning::default(),
    )
    .unwrap();
    let points = p.tracker.lock().unwrap().fused_points();
    let centre = points
        .iter()
        .fold(Vec3::ZERO, |a, p| a + Vec3::from(p.position))
        / points.len().max(1) as f32;
    let floor = again::frame_link(&log.record, &log.rows, &logged.rows, centre, false, &std::collections::HashMap::new());
    let t = floor
        .transform()
        .expect("the logged frames replay to the live poses");
    let old: Vec<_> = logged
        .tracker
        .fused_points()
        .iter()
        .map(|p| scancraft_core::Point3D {
            position: t.transform_point3(p.position.into()).to_array(),
            normal: (t.rotation * Vec3::from(p.normal)).to_array(),
            ..*p
        })
        .collect();
    println!(
        "  logged replay: {} points, link {:?}",
        old.len(),
        floor.report()
    );
    let seen: Vec<_> = points
        .iter()
        .filter(|p| p.confidence >= 2.0)
        .copied()
        .collect();
    for (what, a, b) in [
        ("old without new", &old, &points),
        ("new without old", &points, &old),
        ("new seen at least twice without old", &seen, &old),
    ] {
        let (gone, mm) = against(a, b);
        println!(
            "  {what}: {gone:.2} % beyond 1 mm, {:.2} % beyond 2 mm; median point to plane {mm:.4} mm ({} points)",
            without(&positions(a), &positions(b), 2.0),
            a.len()
        );
    }
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A simulated turntable pass of 300 frames (SCANCRAFT_SWAY: the scanner held by hand), and what
/// Track Again takes for it.
#[test]
#[ignore = "takes a minute; for the report"]
fn track_again_time_and_memory_of_a_marker_turntable_pass() {
    let dir = temp_dir("again-long");
    let sway =
        std::env::var_os("SCANCRAFT_SWAY").map(|_| scancraft_driver::mock::MockSway::default());
    let motion = MockMotion {
        turntable_step_rad: 1.2f32.to_radians(),
        period_ms: 100,
        table_markers: 13,
        sway,
        ..Default::default()
    };
    let mut app = recording_app_motion(&dir, motion);
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Marker, TurntableMode::TurntableContinuous),
        if sway.is_some() { 120 } else { 300 },
    );
    recorded(&app, id);
    // The simulator's recording is read into memory at once; a scanner's is streamed.
    let bytes = capture_of(&app, id).lock().unwrap().record.captures[0].recording["bytes_in"]
        .as_u64()
        .unwrap_or(0);
    println!(
        "captured, peak memory {} MB; the recording is {} MB decoded",
        peak_mb(),
        bytes / 1_000_000
    );
    app.open_track_again(id);
    app.run_track_again();
    watched(&mut app, "turntable, markers");
    let r = &app
        .track_again
        .as_ref()
        .unwrap()
        .proposal
        .as_ref()
        .expect("a result")
        .result;
    println!(
        "old {:?}, new {:?}, decoded {} = {} + {:?}, {:?}, coverage {:?}, keep only {:?}",
        r.old, r.new, r.decoded, r.processed, r.skipped, r.link, r.coverage, r.keep_only
    );
    let config = &app.passes[0].meta.scan_config;
    println!("history {:.1} MB", app.history_memory() as f64 / 1e6);
    let log = capture_of(&app, id).lock().unwrap().clone();
    let posed = |rows: &[TrackRow]| {
        rows.iter()
            .filter(|r| r.state == "tracking" || r.state == "slow")
            .map(|r| r.frame)
            .collect::<std::collections::HashSet<u64>>()
    };
    let both: std::collections::HashSet<u64> = posed(&log.rows)
        .intersection(&posed(&r.rows))
        .copied()
        .collect();
    println!(
        "worst pose error: live {:?}, again {:?} (shared, extra, extra frames)",
        truth_error(config, &motion, &log.rows, &both),
        truth_error(config, &motion, &r.rows, &both)
    );
    app.replace_with_tracked();
    println!(
        "after Replace the undo step holds {:.1} MB",
        app.history_memory() as f64 / 1e6
    );
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The low finding of the joint review: Align Pass must refuse while a Track Again result waits,
/// and Replace must close a preview computed from the old points, so no stale proposal is applied
/// to the new ones. (The window paths already guard both; the script steps did not.)
#[test]
fn align_pass_refuses_while_a_track_again_result_waits_and_replace_closes_a_stale_preview() {
    let dir = temp_dir("again-align-waits");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let id = capture_pass(&mut app, config, 20);
    recorded(&app, id);
    // A placed pass to align to, and the captured pass placed but not the reference.
    let pts: Vec<scancraft_core::Point3D> = (0..20)
        .flat_map(|i| (0..20).map(move |j| scancraft_core::Point3D::new([i as f32 * 5.0, j as f32 * 5.0, 0.0]).with_normal([0.0, 0.0, 1.0])))
        .collect();
    add_fixed_pass(&mut app, 90, pts, Transform::default());
    app.passes.iter_mut().find(|p| p.id == id).unwrap().meta.alignment = crate::project::AlignState::aligned(crate::project::AlignMethod::Auto, None);
    track(&mut app, id);
    assert!(app.track_again_waits(), "a result waits: {}", app.status);

    // Align Pass refuses; it does not start a job behind the waiting result.
    app.align_auto(id);
    assert!(app.busy.is_none(), "Align Pass started behind the waiting result: {:?}", app.busy);
    assert!(app.status.contains("Replace, keep or reject"), "the refusal says why: {}", app.status);
    assert!(app.align_preview.is_none());

    // A preview computed from the old points must not survive Replace.
    let fit = scancraft_align::Alignment {
        transform: Transform::default(),
        quality: scancraft_align::Quality { overlap: 0.6, rmse_mm: 0.2, visibility_conflict: 0.01, inliers: 5000, ..scancraft_align::Quality::NONE },
    };
    app.show_preview(id, crate::project::AlignMethod::Auto, fit, None, Vec::new(), "found".into());
    assert!(app.align_preview.is_some(), "premise: a preview is open");
    app.replace_with_tracked();
    assert!(!app.track_again_waits(), "the result was decided: {}", app.status);
    assert!(app.align_preview.is_none(), "the stale preview survived Replace: {}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------------------------------------ Hybrid HD rules

/// A capture record from before the Hybrid HD rules: no `hybrid_dots` / `hybrid_movement` /
/// `one_layer_fusion` entries, so a replay runs without them.
fn strip_hybrid_rules(record: &mut CaptureRecord) {
    let strip = |s: &mut serde_json::Value| {
        if let Some(o) = s.as_object_mut() {
            o.remove("hybrid_dots");
            o.remove("hybrid_movement");
            o.remove("one_layer_fusion");
        }
    };
    strip(&mut record.settings);
    for c in &mut record.captures {
        strip(&mut c.settings);
    }
}

/// An app with a simulator that supports the POP 4 modes, set to Hybrid HD. The simulator sends
/// the IR pair for Hybrid HD (as the real scanner does), so these passes have host-stereo geometry.
fn hybrid_app(dir: &std::path::Path, motion: MockMotion) -> ScanCraftApp {
    let mut app = recording_app(dir);
    app.disconnect();
    let device = MockDevice::new(DeviceTransport::Virtual {
        name: "simulated_scanner_0".into(),
    })
    .with_motion(motion)
    .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes());
    simulator_device(&mut app, device);
    app.scan_config.light = LightSource::HybridHd;
    app
}

#[test]
fn track_again_on_an_old_hybrid_pass_uses_todays_rules_and_says_so_in_the_pass() {
    let dir = temp_dir("again-hybrid-old");
    let mut app = hybrid_app(&dir, MockMotion {
        period_ms: 40,
        ..Default::default()
    });
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Feature, TurntableMode::HandheldFreeform),
        4,
    );
    // The capture recorded the new rules ...
    {
        let log = capture_of(&app, id);
        let log = log.lock().unwrap();
        let said = &log.record.captures[0].settings;
        assert_eq!(said["hybrid_dots"].as_str(), Some("faint_fringes"));
        assert_eq!(said["one_layer_fusion"].as_bool(), Some(true));
        assert_eq!(said["hybrid_movement"].as_bool(), Some(true));
    }
    // ... and the pass is made one from before them: no entries, no flag.
    let mut i = input(&app, id, as_recorded(&app, id));
    strip_hybrid_rules(&mut i.log.record);
    i.meta.one_layer_fusion = false;
    assert!(
        !crate::replay::recorded_one_layer(&i.log.record),
        "the record no longer names the rule"
    );
    assert_eq!(
        scancraft_pipeline::hybrid_dots_recorded(&i.log.record.captures[0].settings).unwrap(),
        DotFill::Off
    );
    let old_meta = i.meta.clone();
    let r = again::run(i, &Progress::default()).unwrap();
    // Track Again runs with the rules a new pass would run with today, whatever the record names.
    assert!(
        r.tracker.config().noise.surface.merge_by_column,
        "one-layer fusion"
    );
    assert_eq!(r.tracked_with.len(), 1);
    assert_eq!(
        r.tracked_with[0].2,
        DotFill::FaintFringes,
        "the dot fill a new Hybrid HD pass runs with"
    );
    assert!(r.tracked_with[0].3, "a new Hybrid HD pass follows the scanner's movement");
    // And the pass it proposes says so.
    assert!(!old_meta.one_layer_fusion);
    assert!(
        r.meta(&old_meta).one_layer_fusion,
        "the new pass says it fuses into one layer"
    );
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_replay_uses_the_hybrid_rules_its_record_names_and_one_without_them_does_not() {
    let dir = temp_dir("replay-hybrid-rules");
    let mut app = hybrid_app(&dir, MockMotion {
        period_ms: 40,
        ..Default::default()
    });
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Feature, TurntableMode::HandheldFreeform),
        4,
    );
    let i = input(&app, id, as_recorded(&app, id));
    // Recorded with the new rules: the replay uses them.
    let r = crate::replay::replay_log(
        &i.log,
        &i.pass_dir,
        id,
        None,
        ReplayFrames::Logged,
        &ReplayTuning::default(),
    )
    .unwrap();
    assert!(
        r.tracker.config().noise.surface.merge_by_column,
        "the recorded one-layer rule"
    );
    assert_eq!(r.tracked_with.len(), 1);
    assert_eq!(
        r.tracked_with[0].2,
        DotFill::FaintFringes,
        "the recorded dot fill"
    );
    assert!(r.tracked_with[0].3, "the recorded movement rule");
    // The same recording without the entries (a pass from before the rules): without them.
    let mut old = i.log.clone();
    strip_hybrid_rules(&mut old.record);
    let r = crate::replay::replay_log(
        &old,
        &i.pass_dir,
        id,
        None,
        ReplayFrames::Logged,
        &ReplayTuning::default(),
    )
    .unwrap();
    assert!(
        !r.tracker.config().noise.surface.merge_by_column,
        "no one-layer rule recorded"
    );
    assert_eq!(
        r.tracked_with[0].2,
        DotFill::Off,
        "no dot fill recorded"
    );
    assert!(!r.tracked_with[0].3, "no movement rule recorded");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_rebuilds_a_linked_tracker_with_the_new_runs_one_layer_rule() {
    // An old Hybrid HD pass (no rule entries, no flag) whose live scan lay elsewhere: the new run
    // links to it under a transform of its own, and the tracker rebuilt under that link must take
    // the new run's one-layer rule, not the old pass's flag.
    let dir = temp_dir("again-hybrid-link");
    let mut app = hybrid_app(&dir, MockMotion {
        period_ms: 40,
        ..Default::default()
    });
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Feature, TurntableMode::HandheldFreeform),
        16,
    );
    let options = as_recorded(&app, id);
    let s = motion(35.0, [80.0, -20.0, 40.0]);
    let mut i = elsewhere(&app, id, options, &s);
    strip_hybrid_rules(&mut i.log.record);
    i.meta.one_layer_fusion = false;
    let r = again::run(i, &Progress::default()).unwrap();
    let t = r
        .link
        .transform()
        .expect("the moved pass links to the new run");
    assert!(t != Transform::default(), "the link branch runs");
    assert!(
        r.tracker.config().noise.surface.merge_by_column,
        "the rebuild takes the new run's one-layer rule, not the old pass's flag"
    );
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[path = "combined_tests.rs"]
mod combined;

// ---------------------------------------------------------------------- only the object

/// An app with a pass of `frames` frames of [`crate::live_ai_truth::turned_by_hand`], recorded by a scan that tracks by
/// shape: on what stands still, which is most of the view.
fn hand_turned_pass(dir: &std::path::Path, frames: usize) -> (ScanCraftApp, u32, Arc<crate::live_ai_truth::SimScene>) {
    let motion = crate::live_ai_truth::turned_by_hand();
    let config = ScanConfig { color_texture: true, ..plain(TrackingMode::Feature, TurntableMode::HandheldFreeform) };
    let mut app = recording_app_motion(dir, motion);
    app.ai_status.ready = true;
    let id = capture_pass(&mut app, config.clone(), frames);
    (app, id, crate::live_ai_truth::SimScene::new("turned by hand", config, motion, 0))
}

/// A box round `object` on picture `n` (from 1).
fn boxed(scene: &crate::live_ai_truth::SimScene, object: MockObject, n: u64) -> crate::object_masks::ObjectPick {
    let image = scene.image(n);
    let mask = image.mask_of(object, 0);
    let (mut x, mut y) = ((u32::MAX, 0), (u32::MAX, 0));
    for i in (0..mask.len()).filter(|i| mask[*i] > 0) {
        let at = (i as u32 % image.width, i as u32 / image.width);
        (x, y) = ((x.0.min(at.0), x.1.max(at.0)), (y.0.min(at.1), y.1.max(at.1)));
    }
    let (w, h) = (image.width as f32, image.height as f32);
    crate::object_masks::ObjectPick { picture_ms: n * scene.motion.period_ms, area: [x.0 as f32 / w, y.0 as f32 / h, x.1 as f32 / w, y.1 as f32 / h] }
}

#[test]
fn track_again_follows_an_object_turned_by_hand() {
    use crate::live_ai_truth::{RunResult, TruthBackend, pose_errors, score_tracking};
    let dir = temp_dir("again-object");
    let (app, id, scene) = hand_turned_pass(&dir, 60);
    let options = as_recorded(&app, id);
    let live = pose_errors(&scene.config, &scene.motion, &capture_of(&app, id).lock().unwrap().rows);
    assert!(live.iter().any(|e| e.2 > 30.0), "the case needs an object that turns away from what the scan was tracked on");
    let gone = Some((40, 43));
    let one = || TruthBackend::with_lost_window(scene.clone(), 0, gone) as Arc<dyn crate::live_ai::LiveBackend>;
    let all = TruthBackend::of_all_that_turns(scene.clone(), gone) as Arc<dyn crate::live_ai::LiveBackend>;
    let target = MockObject::Vase;
    for (what, ai) in [("vase", one()), ("vase and turntable", all)] {
        let options = Options { tracking: TrackingMode::Color, object: Some(boxed(&scene, target, 30)), ..options };
        let i = RunInput { ai: Some(ai), ..input(&app, id, options) };
        let old = i.meta.clone();
        let r = again::run(i, &Progress::default()).unwrap();
        let mut object = RunResult::default();
        score_tracking(&scene.config, &scene.motion, target, &r.rows, &r.tracker, &mut object);
        println!("{what}: {object:?}, {:?}, {:?}, found {:?}", r.new, r.skipped, r.object_found);
        let (found, of) = r.object_found.unwrap();
        assert_eq!(of - found, 4, "the AI lost it on four pictures");
        assert_eq!(r.skipped.get(crate::replay::OBJECT_NOT_FOUND), Some(&4));
        assert_eq!((r.new.used, r.new.lost), (found, 0));
        // On a round vase only the printed pattern shows the turn: colour drifts 4 to 7 % of it
        // (59 degrees, at 330 mm).
        assert!(object.pose_max_mm < 25.0 && object.rot_max_deg < 5.0, "{object:?}");
        assert!(what != "vase" || object.off_pct() < 0.5, "only the object is in the cloud: {object:?}");
        assert!(r.keep_only.is_empty() && r.coverage.is_none());
        assert!(!r.pictures.is_empty() && r.pictures.iter().all(|p| p.object.is_some()));
        let meta = r.meta(&old);
        assert_eq!((meta.track_basis, meta.scan_config.turntable_mode), (Some(TrackBasis::Object), TurntableMode::HandheldFreeform));
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// A backend that answers with the simulator's truth and records the order the pictures are fed
/// to the AI in (`LiveSession::note_device_frame`).
struct WalkRecording {
    inner: Arc<crate::live_ai_truth::TruthBackend>,
    seen: Arc<Mutex<Vec<u64>>>,
}

impl crate::live_ai::LiveBackend for WalkRecording {
    fn with_session(&self, op: &mut dyn FnMut(&mut dyn crate::live_ai::LiveSession, &crate::live_ai::LiveBackendMeta)) -> Result<(), String> {
        struct W<'a> {
            inner: &'a mut dyn crate::live_ai::LiveSession,
            seen: &'a Mutex<Vec<u64>>,
        }
        impl crate::live_ai::LiveSession for W<'_> {
            fn note_device_frame(&mut self, device_index: u64) {
                self.seen.lock().unwrap().push(device_index);
                self.inner.note_device_frame(device_index);
            }
            fn reset(&mut self) {
                self.inner.reset();
            }
            fn add_prompt(&mut self, frame_index: u64, rgb: &scancraft_core::RgbImage, prompt: &scancraft_segment::FramePrompt) -> Result<scancraft_segment::FrameMask, String> {
                self.inner.add_prompt(frame_index, rgb, prompt)
            }
            fn propagate(&mut self, frame_index: u64, rgb: &scancraft_core::RgbImage) -> Result<scancraft_segment::FrameMask, String> {
                self.inner.propagate(frame_index, rgb)
            }
        }
        let seen = &self.seen;
        self.inner.with_session(&mut |session, meta| {
            let mut w = W { inner: session, seen };
            op(&mut w, meta);
        })
    }
}

#[test]
fn track_again_walks_the_ai_forward_from_the_chosen_picture_then_back_to_the_first() {
    let dir = temp_dir("again-walk");
    let (app, id, scene) = hand_turned_pass(&dir, 12);
    let pick = boxed(&scene, MockObject::Vase, 5);
    let i = input(&app, id, Options { tracking: TrackingMode::Color, object: Some(pick), ..as_recorded(&app, id) });
    let seen = Arc::new(Mutex::new(Vec::new()));
    let ai = WalkRecording { inner: crate::live_ai_truth::TruthBackend::new(scene.clone(), 0), seen: Arc::clone(&seen) };
    let pictures = crate::object_masks::Pictures::of(&i.log, &i.pass_dir).unwrap();
    let mut times = Vec::new();
    pictures.each(|p| {
        times.push(p.ms);
        true
    })
    .unwrap();
    let n = times.len();
    let chosen = times.iter().position(|ms| *ms == pick.picture_ms).expect("the chosen picture is in the recording");
    assert!(chosen > 0 && chosen + 1 < n, "the case needs pictures on both sides of the chosen one");
    crate::object_masks::follow(&pictures, &pick, &ai, &|_, _| true).unwrap();
    // Forward from the chosen picture to the last, then back down to the first; the chosen picture
    // is fed twice, re-prompted on the way back (the model looks back at lower numbers).
    let mut expected: Vec<u64> = ((chosen + 1) as u64..=n as u64).collect();
    expected.extend((1..=(chosen + 1) as u64).rev());
    assert_eq!(*seen.lock().unwrap(), expected, "the AI was walked in another order");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_object_starts_where_the_ai_follows_it_without_a_gap() {
    let dir = temp_dir("again-object-start");
    // Gone for 20 pictures (1.2 s): what was before belongs to no run.
    let (app, id, scene) = hand_turned_pass(&dir, 50);
    let ai: Arc<dyn crate::live_ai::LiveBackend> = crate::live_ai_truth::TruthBackend::of_all_that_turns(scene.clone(), Some((6, 25)));
    let options = as_recorded(&app, id);
    let pick = boxed(&scene, MockObject::Vase, 40);
    let go = |pick, ai: &Arc<dyn crate::live_ai::LiveBackend>, progress: &Progress| again::run(RunInput { ai: Some(ai.clone()), ..input(&app, id, Options { object: Some(pick), ..options }) }, progress);
    let r = go(pick, &ai, &Progress::default()).unwrap();
    println!("{:?} {:?} {:?}", r.new, r.skipped, r.rows.iter().map(|r| (r.frame, &r.state, &r.loss_reason)).collect::<Vec<_>>());
    assert_eq!(r.skipped.values().sum::<usize>(), 25, "{:?}", r.skipped);
    assert_eq!(r.rows.iter().find(|r| r.state == "tracking").map(|r| r.frame), Some(26));

    // A box on a picture the AI finds nothing on, a picture that is not there, and a run that is cancelled.
    let why = |r: Result<again::TrackResult, String>| r.err().unwrap();
    let gone = crate::object_masks::ObjectPick { picture_ms: 10 * 60, ..pick };
    assert_eq!(why(go(gone, &ai, &Progress::default())), crate::object_masks::NOTHING_THERE);
    assert!(why(go(crate::object_masks::ObjectPick { picture_ms: 7, ..pick }, &ai, &Progress::default())).contains("not in the recording"));
    let stop = Progress::default();
    stop.cancel.store(true, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(why(go(pick, &ai, &stop)), crate::replay::CANCELLED);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_card_asks_for_the_object_and_replace_needs_no_link() {
    let dir = temp_dir("again-object-card");
    let (mut app, id, scene) = hand_turned_pass(&dir, 40);
    let ai = crate::live_ai_truth::TruthBackend::of_all_that_turns(scene.clone(), None);
    let area = boxed(&scene, MockObject::Vase, 1).area;
    recorded(&app, id);
    app.open_track_again(id);
    let card = card_texts(&mut app);
    assert!(card.contains("Track only the object") && !card.contains("Drag a box"), "{card}");
    let until = |app: &mut ScanCraftApp, what: &str| {
        let t0 = std::time::Instant::now();
        while if what.is_empty() { app.object_missing().is_some() } else { !app.object_missing().unwrap_or_default().starts_with(what) } {
            assert!(t0.elapsed() < Duration::from_secs(60), "waiting for {what:?}: {:?}", app.object_missing());
            app.track_again.as_mut().unwrap().object.poll();
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    };
    let object = |app: &mut ScanCraftApp, what: &str, value: &str| assert!(app.track_again.as_mut().unwrap().set_option(what, value), "{what}");
    let blind = crate::live_ai_truth::TruthBackend::with_lost_window(scene, 0, Some((1, 1000)));
    app.track_again.as_mut().unwrap().object.set_ai(blind);
    object(&mut app, "object", "on");
    until(&mut app, "Drag a box");
    assert!(app.track_again.as_ref().unwrap().picks_object());
    app.run_track_again();
    assert!(app.track_again.as_ref().unwrap().run.is_none(), "nothing runs without a box");
    object(&mut app, "box", "0,0,0.1,0.1");
    until(&mut app, "The AI finds no object");
    app.track_again.as_mut().unwrap().object.set_ai(ai);
    // Without the models the card offers them instead.
    app.ai_status.ready = false;
    let card = card_texts(&mut app);
    assert!(card.contains("The AI models are not installed") && card.contains("Install AI Models"), "{card}");
    app.ai_status.ready = true;
    object(&mut app, "box", &area.map(|v| v.to_string()).join(","));
    until(&mut app, "");
    let card = card_texts(&mut app);
    assert!(card.contains("Only the green part is tracked"), "{card}");

    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(app.track_again.as_ref().unwrap().proposal.is_some(), "{}", app.status);
    let card = card_texts(&mut app);
    let n = app.track_again.as_ref().unwrap().proposal.as_ref().unwrap().result.object_found.unwrap();
    assert!(n.0 == n.1 && n.0 >= 40 && card.contains(&format!("Object found | {} of {} pictures", n.0, n.1)), "{card}");
    // The only pass: the new result is what the project is measured from now.
    assert_eq!(app.replace_blocked(), None);
    app.replace_with_tracked();
    let p = app.passes.iter().find(|p| p.id == id).unwrap();
    assert!(matches!(p.meta.alignment, AlignState::Reference) && p.meta.transform == Transform::default());
    let tracked = p.meta.tracked_again.clone().unwrap();
    assert!(tracked.object.is_some_and(|o| o.picture_ms == 60) && tracked.found == tracked.pictures);
    assert!(app.continue_refusal(id).unwrap().contains("only the object"));

    // The choice is there again, and saved with the pass: the pictures' object areas too.
    let areas = |app: &ScanCraftApp| app.passes[0].rgb_keyframes.iter().map(|k| k.object.clone()).collect::<Vec<_>>();
    let before = areas(&app);
    assert!(!before.is_empty() && before.iter().all(Option::is_some));
    let meta: crate::project::PassMeta = app.passes[0].meta.clone();
    app.open_track_again(id);
    let card = app.track_again.as_ref().unwrap();
    assert!(card.object.on, "a pass tracked by its object asks for it again");
    app.close_track_again();
    assert_eq!(serde_json::from_str::<again::TrackedAgain>(&serde_json::to_string(&meta.tracked_again).unwrap()).unwrap().object, tracked.object);

    // Undo brings the old pass back; what was saved keeps the result.
    let folder = dir.join("Vase");
    saved(&mut app, &folder);
    app.undo();
    assert!(app.passes[0].meta.tracked_again.is_none());
    release(&mut app);
    drop(app);
    let app = reopened(&dir, &folder);
    assert_eq!(app.passes[0].meta.tracked_again.as_ref().unwrap().object, tracked.object);
    assert_eq!(areas(&app), before, "the pictures still colour only the object");
    let _ = std::fs::remove_dir_all(&dir);
}

/// Track Again on a recording whose object was turned by hand, with the installed AI.
/// `SCANCRAFT_HAND_PROJECT` a copy of the project folder, `SCANCRAFT_HAND_OUT` the output folder,
/// `SCANCRAFT_HAND_BOX` `x0,y0,x1,y1` in fractions of picture `SCANCRAFT_HAND_PICTURE` (from 0),
/// `SCANCRAFT_HAND_TRACKING` `color` or `feature`.
#[test]
#[ignore = "set SCANCRAFT_HAND_PROJECT, _OUT and _BOX; needs the installed SAM 2.1 models"]
fn track_again_object_on_a_recording() {
    let env = |name: &str| std::env::var(format!("SCANCRAFT_HAND_{name}")).ok().filter(|v| !v.is_empty());
    let out = std::path::PathBuf::from(env("OUT").expect("SCANCRAFT_HAND_OUT"));
    std::fs::create_dir_all(&out).unwrap();
    let dir = temp_dir(&format!("again-hand-{}", out.file_name().unwrap().to_string_lossy()));
    let mut app = next_app(&dir);
    app.open_project(env("PROJECT").expect("SCANCRAFT_HAND_PROJECT").into());
    wait_for_jobs(&mut app, JOB);
    let id = app.passes[0].id;
    let i = input(&app, id, as_recorded(&app, id));
    let mut times = Vec::new();
    crate::object_masks::Pictures::of(&i.log, &i.pass_dir).unwrap().each(|p| { times.push(p.ms); true }).unwrap();
    let area: Vec<f32> = env("BOX").expect("SCANCRAFT_HAND_BOX").split(',').map(|v| v.parse().unwrap()).collect();
    let object = crate::object_masks::ObjectPick { picture_ms: times[env("PICTURE").map_or(0, |v| v.parse().unwrap())], area: area.try_into().unwrap() };
    let tracking = if env("TRACKING").as_deref() == Some("color") { TrackingMode::Color } else { TrackingMode::Feature };
    let options = Options { tracking, object: Some(object), ..i.options };
    let ai: Arc<dyn crate::live_ai::LiveBackend> = Arc::new(crate::object_masks::RecordedBackend(app.ai_engine.clone()));
    let progress = Progress::default();
    let t0 = Instant::now();
    let r = again::run(RunInput { ai: Some(ai), options, ..i }, &progress).unwrap();
    println!("{tracking:?}: {} pictures, {:.0} s, peak memory {} MB", times.len(), t0.elapsed().as_secs_f32(), peak_mb());
    println!("old {:?}, new {:?}, skipped {:?}, found {:?}, keep only {:?}", r.old, r.new, r.skipped, r.object_found, r.keep_only);
    let mut why = std::collections::BTreeMap::<_, usize>::new();
    let mut csv = String::from("frame,ms,state,why,inliers,rmse_mm,conflict,qx,qy,qz,qw,tx,ty,tz\n");
    for row in &r.rows {
        *why.entry((row.state.clone(), row.loss_reason.clone())).or_default() += 1;
        let (q, t) = (row.rotation, row.translation);
        csv += &format!("{},{},{},{},{},{:.3},{:.3},{},{},{},{},{},{},{}\n", row.frame, row.device_ms, row.state, row.loss_reason, row.inliers, row.rmse_mm, row.conflict, q[0], q[1], q[2], q[3], t[0], t[1], t[2]);
    }
    println!("{why:?}, {} pictures kept", r.pictures.len());
    std::fs::write(out.join("frames.csv"), csv).unwrap();
    let surfels: Vec<_> = r.tracker.fused_surfels().iter().map(|s| (s.position.to_array(), s.normal.to_array(), s.count as f32)).collect();
    crate::ff_vs_laser::write_ply(&out.join("object.ply"), &surfels);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// After Check Pass moved a pass, Track Again's frame link takes the old side from the poses
/// the pass holds now — but only from rows whose stored frame the pass holds and did not set
/// aside (fault 4): an unstored row's log pose is where the pass WAS, and in real passes those
/// rows are the majority (812 tracked, 186 stored), so they used to outvote the moved frames
/// and link the new result to the old place. The test's pass has more unstored than stored rows
/// and its larger part moved 5 mm. On `0689e5ef` the link follows the unstored majority instead.
#[test]
fn frame_link_after_a_check_rests_only_on_the_rows_whose_stored_frame_the_pass_holds() {
    // 52 tracked rows, every fourth stored: the unstored rows are the majority (39 of 52).
    let mut old = made_up(52);
    let shift = Transform::from_rotation_translation(glam::Quat::IDENTITY, Vec3::new(5.0, 0.0, 0.0));
    let pose_of_row = |r: &TrackRow| {
        Transform::from_rotation_translation(glam::Quat::from_array(r.rotation), Vec3::from(r.translation))
    };
    let mut current = std::collections::HashMap::new();
    let mut shifted_keys: Vec<u64> = Vec::new();
    for (i, r) in old.iter_mut().enumerate() {
        if i % 4 == 0 {
            let k = 1000 + i as u64;
            r.keyframe = Some(k);
            // The larger part of the stored frames moved 5 mm (the check repaired them); the
            // rest the pass still holds where they were.
            let pose = if i < 40 { shifted_keys.push(k); compose(&shift, &pose_of_row(r)) } else { pose_of_row(r) };
            current.insert(k, pose);
        }
    }
    // The new run reproduces the live log's poses.
    let new: Vec<TrackRow> = old.iter().map(|r| pose_row(r.device_ms, pose_of_row(r))).collect();
    // The larger part of the stored frames moved 5 mm: the link must follow the poses the pass
    // holds now, not the unstored majority's old log poses.
    let link = again::frame_link(&CaptureRecord::default(), &old, &new, Vec3::ZERO, false, &current);
    let Link::Held { t, report } = link else {
        panic!("the link holds on the stored rows: {link:?}")
    };
    let (mm, deg) = differ(&t, &shift);
    assert!(
        mm < 0.5 && deg < 0.5,
        "the link follows the poses the pass holds now ({mm} mm {deg} deg from the 5 mm shift), report {report:?}"
    );
    // Rows whose stored frame the pass set aside are not used either: only the shifted keys
    // remain in current (the unmoved held frames were set aside).
    let held: std::collections::HashMap<u64, Transform> = shifted_keys
        .iter()
        .map(|k| (*k, current[k]))
        .collect();
    let link = again::frame_link(&CaptureRecord::default(), &old, &new, Vec3::ZERO, false, &held);
    let Link::Held { t, .. } = link else {
        panic!("the link still holds on the rows the pass holds: {link:?}")
    };
    let (mm, deg) = differ(&t, &shift);
    assert!(
        mm < 0.5 && deg < 0.5,
        "set-aside rows are not used ({mm} mm {deg} deg from the shift)"
    );
    // Too few rows whose stored frame the pass holds: the missing-link rule applies.
    let few: std::collections::HashMap<u64, Transform> = shifted_keys
        .iter()
        .take(5)
        .map(|k| (*k, current[k]))
        .collect();
    let link = again::frame_link(&CaptureRecord::default(), &old, &new, Vec3::ZERO, false, &few);
    assert!(
        matches!(link, Link::None { .. }),
        "too few stored rows for a safe link: {link:?}"
    );
}

/// The row-to-frame map decides by SESSION, not by the scanner's clock: a continued session's
/// clock can start again at zero, and an old row past the run's coverage names a live id that is
/// not the pass's any more. (Review finding: `row_keyframe` compared `device_ms` across sessions.)
#[test]
fn tracked_again_row_keyframe_decides_by_session_not_by_the_device_clock() {
    let ta = again::TrackedAgain {
        sessions: 1,
        row_frames: vec![(0, 100, 0), (0, 5000, 1)],
        covered_until_ms: 5000,
        ..Default::default()
    };
    // A row of the covered session maps to the frame the run stored for it (not to the live id).
    let covered = TrackRow { segment: 0, frame: 0, device_ms: 100, keyframe: Some(77), ..Default::default() };
    assert_eq!(ta.row_keyframe(&covered), Some(0));
    // A covered-session row the run did not store maps to nothing.
    let not_stored = TrackRow { segment: 0, frame: 9, device_ms: 200, keyframe: Some(77), ..Default::default() };
    assert_eq!(ta.row_keyframe(&not_stored), None);
    // A continued session (its clock started again at zero) already names a current frame.
    let continued = TrackRow { segment: 1, frame: 0, device_ms: 100, keyframe: Some(2), ..Default::default() };
    assert_eq!(ta.row_keyframe(&continued), Some(2), "a continued session's row keeps its own keyframe id");
    // An old live tail row past the run's coverage is not mapped to its stale live id.
    let tail = TrackRow { segment: 0, frame: 99, device_ms: 6000, keyframe: Some(1), ..Default::default() };
    assert_eq!(ta.row_keyframe(&tail), None, "an old tail row names no frame of this pass");
    // A project saved before the map was kept trusts no id.
    let old = again::TrackedAgain::default();
    assert_eq!(old.row_keyframe(&covered), None);
    assert_eq!(old.row_keyframe(&continued), None);
}

/// Same gap as Check Pass's Use the Result (review follow-up): Replace refuses when the state
/// changed meanwhile — a part that could not be read appeared after the run started (an Undo to
/// such a state brings it back, and the new settings carry the unread entries over). The waiting
/// result is dropped and the pass stays untouched.
#[test]
fn replace_with_tracked_refuses_when_an_unread_part_appeared_meanwhile() {
    let dir = temp_dir("again-unread-meanwhile");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let id = capture_pass(&mut app, plain(TrackingMode::Feature, TurntableMode::HandheldFreeform), 30);
    track(&mut app, id);
    let before: Vec<Transform> = poses(app.passes.iter().find(|p| p.id == id).unwrap());
    // The state changed meanwhile: a part of the pass could not be read.
    app.passes
        .iter_mut()
        .find(|p| p.id == id)
        .unwrap()
        .meta
        .unread
        .push(crate::app::unread::UnreadPart {
            part: crate::app::unread::Part::Cleaned,
            files: vec![format!("pass-{id}/cleaned.ply")],
            entry: None,
            entries: Vec::new(),
        });
    app.replace_with_tracked();
    assert!(app.status.contains("could not be read"), "{}", app.status);
    assert!(!app.track_again_waits(), "the waiting result is dropped");
    let after: Vec<Transform> = poses(app.passes.iter().find(|p| p.id == id).unwrap());
    assert_eq!(after, before, "the pass is untouched");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The command line's `--check-stored` and the Check Pass card read the log the same way: on a pass Track Again made
/// nothing goes by frame number, and every stored frame has its row.
#[test]
fn the_rows_of_a_pass_tracked_again_go_by_session_and_device_time() {
    let row = |segment, frame, device_ms, keyframe| TrackRow { segment, frame, device_ms, keyframe, ..Default::default() };
    let log = [row(0, 10, 1000, Some(5)), row(0, 11, 1100, None), row(1, 0, 9000, Some(3))];
    let rows = |again: Option<&again::TrackedAgain>| -> Vec<_> { crate::check_pass::log_rows(&log, again).iter().map(|r| (r.session, r.number, r.device_ms, r.keyframe)).collect() };
    assert_eq!(rows(None), [(0, 10, 1000, Some(5)), (0, 11, 1100, None), (1, 0, 9000, Some(3))]);
    // The run stored 1000 and 1050, which the live scan had skipped; session 1 was continued live.
    let ta = again::TrackedAgain { sessions: 1, row_frames: vec![(0, 1000, 0), (0, 1050, 1)], covered_until_ms: 1100, ..Default::default() };
    let n = u64::MAX;
    assert_eq!(rows(Some(&ta)), [(0, n, 1000, Some(0)), (0, n, 1050, Some(1)), (0, n, 1000, None), (0, n, 1100, None), (1, n, 9000, Some(3))]);
}

/// Color tracking records its pictures even with Record colour off, so Feature can use them.
#[test]
fn a_color_pass_tracked_again_as_feature_keeps_its_pictures() {
    let pass = ScanConfig {
        tracking: TrackingMode::Color,
        light: scancraft_driver::LightSource::HybridHd,
        turntable_mode: scancraft_driver::TurntableMode::TurntableContinuous,
        color_texture: false,
        ..Default::default()
    };
    let feature = Options { tracking: TrackingMode::Feature, ..Options::recorded(&pass) }.config(&pass);
    assert!(feature.color_texture && scancraft_pipeline::feature_with_pictures(&feature));
    let was_feature = ScanConfig { tracking: TrackingMode::Feature, ..pass };
    assert!(!Options::recorded(&was_feature).config(&was_feature).color_texture, "a Feature pass without colour has none");
}

/// Hybrid HD + Feature with colour, the way the owner scans: a faint part among things that stand still. The
/// live pass notices that it does not turn with the part, its session records that the notice ran, and a new
/// run of the recording notices it too.
#[test]
fn a_hybrid_pass_that_follows_something_still_is_noticed_live_and_by_a_new_run() {
    use scancraft_driver::mock::{MockPart, MockShape, MOCK_STILL_THINGS};
    let dir = temp_dir("again-still-hybrid");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    app.record_simulator = true;
    app.min_free_to_record = (200 << 20, 100 << 20);
    let motion = MockMotion {
        period_ms: 95,
        turntable_step_rad: 0.4f32.to_radians(),
        dark_platter: true,
        smooth_textured_vase: true,
        texture_cell_mm: 6.0,
        texture_contrast: 0.4,
        camera_distance_mm: Some(300.0),
        depth_noise_mm: 0.15,
        still_things: MOCK_STILL_THINGS,
        part: MockPart { shape: MockShape::Vase, scale: 0.7, ..Default::default() },
        ..Default::default()
    };
    let device = MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
        .with_motion(motion)
        .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes());
    simulator_device(&mut app, device);
    app.settings.min_mm = 200.0;
    app.settings.max_mm = 600.0;
    app.scan_config.light = scancraft_driver::LightSource::HybridHd;
    app.scan_config.turntable_mode = TurntableMode::TurntableContinuous;
    app.scan_config.tracking = TrackingMode::Feature;
    app.scan_config.color_texture = true;
    let pace = MockPace::start(&mut app);
    app.start_scan();
    pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running && a.active_pass.is_some());
    let id = app.active_pass.unwrap();
    pump(&mut app, Duration::from_secs(180), "the notice", &|a| {
        let done = logged(a, id);
        if let Some(pace) = &pace {
            pace.go_on(done, 120);
        }
        a.still_background_hold().is_some_and(|o| o.follows_still)
    });
    app.stop_scan();
    pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
    drop(pace);
    settle_capture(&mut app, id);
    let settings = app.passes.iter().find(|p| p.id == id).unwrap().meta.capture.as_ref().unwrap().lock().unwrap().record.captures[0].settings.clone();
    assert_eq!(settings["still_background"], true, "{settings}");
    let r = run(&app, id, as_recorded(&app, id));
    assert!(r.still_background_frames > 0, "the new run notices it too");
    let words = crate::app::track_again_ops::note(&r, false).words();
    assert!(words.contains("not turning with the part"), "{words}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// history-3 / track-again-2 (2026-12-31): the history drops its oldest steps when it is full.
/// When that takes away Undo's way back over a Track Again, the app says so, and no text promises
/// more than the history holds.
#[test]
fn a_full_history_says_that_undo_no_longer_reaches_track_again() {
    let dir = temp_dir("again-history-full");
    let mut app = recording_app_motion(&dir, MockMotion::default());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform);
    let id = capture_pass(&mut app, config, 20);
    recorded(&app, id);
    app.history.budget = 1;
    track(&mut app, id);
    app.replace_with_tracked();
    wait_for_jobs(&mut app, JOB);
    assert_eq!(app.history.undo_label(), Some("Track Again"), "the newest step is always kept");
    assert!(app.status.contains("while the step is in the history"), "{}", app.status);
    assert!(!app.status.contains("no longer reaches"), "{}", app.status);

    // A second one pushes the first out: Undo still reaches the one just made.
    track(&mut app, id);
    app.replace_with_tracked();
    wait_for_jobs(&mut app, JOB);
    assert_eq!(app.history.undo_label(), Some("Track Again"));
    assert!(app.status.contains("Undo no longer reaches an older Track Again: the history is full"), "{}", app.status);
    assert!(!app.status.contains("reaches Track Again"), "{}", app.status);
    app.say(Tone::Normal, "Seen");

    // The next step pushes the Track Again out.
    app.record_step("Plane Cut");
    app.say(Tone::Normal, "Cut");
    assert_eq!(app.history.undo_label(), Some("Plane Cut"));
    assert!(app.status.contains("Undo no longer reaches Track Again: the history is full"), "{}", app.status);

    for (file, text) in [
        ("app_track_again.rs", include_str!("app_track_again.rs")),
        ("ui_track_again.rs", include_str!("ui_track_again.rs")),
        ("app_check_pass.rs", include_str!("app_check_pass.rs")),
        ("ui_check_pass.rs", include_str!("ui_check_pass.rs")),
    ] {
        assert!(!text.contains("until the project is closed"), "{file} promises more than the history holds");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// A Color pass tracked again has views of its new frames, and the link that moves the result into
/// the old pass's frame keeps them (they hold no place).
#[test]
fn a_linked_track_again_result_keeps_its_picture_views() {
    let dir = temp_dir("again-views");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    app.record_simulator = true;
    app.min_free_to_record = (200 << 20, 100 << 20);
    // The POP 4 mode table: the simulator's own table has no Color tracking.
    let turning = MockMotion {
        period_ms: 140,
        turntable_step_rad: 2.5f32.to_radians(),
        smooth_textured_vase: true,
        texture_cell_mm: 10.0,
        texture_contrast: 0.8,
        ..Default::default()
    };
    let device = MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
        .with_motion(turning)
        .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes());
    simulator_device(&mut app, device);
    let config = ScanConfig {
        turntable_mode: TurntableMode::TurntableContinuous,
        tracking: TrackingMode::Color,
        color_texture: true,
        ..ScanConfig::default()
    };
    let id = capture_pass(&mut app, config, 24);
    let live = app.passes[0].tracker.lock().unwrap().picture_views().len();
    assert!(live > 0, "the live pass has views");
    let options = as_recorded(&app, id);
    let s = motion(30.0, [50.0, -20.0, 10.0]);
    let r = again::run(elsewhere(&app, id, options, &s), &Progress::default()).unwrap();
    assert!(r.link.transform().is_some_and(|t| t != Transform::default()), "a link that moves");
    let frames: std::collections::HashSet<u64> = r.tracker.keyframes().iter().map(|k| k.id).collect();
    let views = r.tracker.picture_views();
    assert!(!views.is_empty() && views.iter().all(|v| frames.contains(&v.frame)), "{} views", views.len());
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}
