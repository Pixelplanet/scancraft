//! Tests of the Check Pass fixes (run 3 of job j-20261226-084456-bd32): a continued pass's
//! colour pictures with their own session's frames, pictures of frames that were tracked but
//! not stored, pictures of set-aside frames, Track Again's frame link after a check, and the
//! honest move numbers. Each test fails on `0689e5ef` (verified by checking the fix files back
//! to that commit and running it there) and passes with the fix.

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use glam::{Quat, Vec3};
use scancraft_core::Transform;
use scancraft_driver::mock::MockMotion;
use scancraft_driver::{MockDevice, ScanConfig, TrackingMode, TurntableMode};
use scancraft_slam::KeyframeData;

use super::check_pass_ops::CheckProposal;
use super::tests::*;
use super::*;
use scancraft_align::compose;

const JOB: std::time::Duration = std::time::Duration::from_secs(300);

fn plain(tracking: TrackingMode, turntable_mode: TurntableMode, color_texture: bool) -> ScanConfig {
    ScanConfig {
        tracking,
        turntable_mode,
        color_texture,
        ..ScanConfig::default()
    }
}

fn motion() -> MockMotion {
    MockMotion {
        period_ms: 40,
        ..Default::default()
    }
}

fn pass<'a>(app: &'a ScanCraftApp, id: u32) -> &'a ScanPass {
    app.passes.iter().find(|p| p.id == id).expect("the pass")
}

fn keyframe_data(app: &ScanCraftApp, id: u32) -> Vec<KeyframeData> {
    pass(app, id)
        .tracker
        .lock()
        .unwrap()
        .keyframes()
        .iter()
        .map(scancraft_slam::Keyframe::to_data)
        .collect()
}

/// Opens the card, runs the check and waits for the answer.
fn run_check(app: &mut ScanCraftApp, id: u32) {
    app.open_check_pass(id);
    assert!(app.check_pass.is_some(), "{}", app.status);
    assert_eq!(app.check_pass_refusal(id), None, "{}", app.status);
    app.run_check_pass();
    assert!(app.check_pass_run().is_some(), "{}", app.status);
    wait_for_jobs(app, JOB);
    assert!(
        app.check_pass.as_ref().is_some_and(|c| c.proposal.is_some()),
        "no answer: {}",
        app.status
    );
}

fn proposal(app: &ScanCraftApp) -> &CheckProposal {
    app.check_pass
        .as_ref()
        .and_then(|c| c.proposal.as_ref())
        .expect("a proposal")
}

/// The log rows of the pass (a copy).
fn log_rows(app: &ScanCraftApp, id: u32) -> Vec<scancraft_io::capture::TrackRow> {
    pass(app, id)
        .meta
        .capture
        .as_ref()
        .map(|c| c.lock().unwrap().rows.clone())
        .unwrap_or_default()
}

/// The device-time range of one session's rows.
fn session_range(rows: &[scancraft_io::capture::TrackRow], seg: u32) -> (u64, u64) {
    let ms: Vec<u64> = rows.iter().filter(|r| r.segment == seg).map(|r| r.device_ms).collect();
    assert!(!ms.is_empty(), "session {seg} has rows");
    (*ms.iter().min().unwrap(), *ms.iter().max().unwrap())
}

/// Which session a device time belongs to (the nearer range; the clock carries on across
/// sessions, so the ranges do not overlap).
fn session_of(ranges: &[(u64, u64)], ms: u64) -> u32 {
    ranges
        .iter()
        .enumerate()
        .min_by_key(|(_, &(lo, hi))| {
            if ms < lo {
                lo - ms
            } else if ms > hi {
                ms - hi
            } else {
                0
            }
        })
        .map(|(i, _)| i as u32)
        .unwrap_or(0)
}

/// Rebuilds the pass's tracker from its stored frames with `change` applied to each and puts it
/// back (the same rebuild a reopen does).
fn rework_frames(app: &mut ScanCraftApp, id: u32, change: &dyn Fn(&mut KeyframeData)) {
    let config = {
        let p = pass(app, id);
        crate::project::tracker_config(&p.meta.scan_config, p.meta.device.as_ref(), p.meta.dense_marker_fusion, p.meta.one_layer_fusion)
    };
    let mut data = keyframe_data(app, id);
    for d in &mut data {
        change(d);
    }
    let tracker = scancraft_slam::Tracker::from_keyframes(
        config,
        data.into_iter().map(scancraft_slam::Keyframe::from_data).collect(),
    );
    let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
    p.tracker = Arc::new(std::sync::Mutex::new(tracker));
    p.keyframes = crate::model::KeyframeInfo::list(&p.tracker.lock().unwrap());
}

/// Turns the stored frames `ids` of session `seg` by `deg` about the upright axis through the
/// middle of the pass's points — in the tracker, in that session's colour pictures and in that
/// session's log rows: a live scan that tracked those frames wrong.
fn turn_session_frames(app: &mut ScanCraftApp, id: u32, seg: u32, ids: &HashSet<u64>, deg: f32) {
    turn_session_frames_about(app, id, seg, ids, Vec3::Z, deg);
}

/// The same turn about any axis through the middle of the pass's points. A turn about the upright
/// axis leaves a flat table lying in its own plane, so the check can still fit the turned frames
/// on the table; a tip about a horizontal axis lifts the table points off it and contradicts.
fn turn_session_frames_about(app: &mut ScanCraftApp, id: u32, seg: u32, ids: &HashSet<u64>, axis: Vec3, deg: f32) {
    let centre = {
        let t = pass(app, id).tracker.lock().unwrap();
        let pts = t.fused_points();
        let n = (pts.len() as f32).max(1.0);
        pts.iter().fold(Vec3::ZERO, |a, p| a + Vec3::from_slice(&p.position)) / n
    };
    let r = Quat::from_axis_angle(axis.normalize(), deg.to_radians());
    let turn = Transform::from_rotation_translation(r, centre - r * centre);
    rework_frames(app, id, &|d| {
        if ids.contains(&d.id) {
            d.pose = compose(&turn, &d.pose);
        }
    });
    // The session's rows, and the device-time range that identifies its pictures.
    let (rows, range) = {
        let rows = log_rows(app, id);
        (rows.clone(), session_range(&rows, seg))
    };
    let in_session = |ms: u64| ms >= range.0 && ms <= range.1;
    // The pictures of this session whose depth frame is one of the turned ones.
    {
        let p = pass(app, id);
        let mut pics = p.rgb_keyframes.clone();
        for pic in pics.iter_mut() {
            if !in_session(pic.timestamp_ms) {
                continue;
            }
            let kf = rows
                .iter()
                .find(|r| r.segment == seg && r.frame == pic.depth_frame_index)
                .and_then(|r| r.keyframe);
            if kf.is_some_and(|k| ids.contains(&k)) {
                pic.sensor_pose = compose(&turn, &pic.sensor_pose);
                pic.camera_pose = pic.camera.world_from_color(&pic.sensor_pose);
            }
        }
        app.passes.iter_mut().find(|p| p.id == id).unwrap().rgb_keyframes = pics;
    }
    // The log rows of this session hold the wrong poses too, as a live scan's would.
    let capture = pass(app, id).meta.capture.clone();
    if let Some(c) = capture {
        let mut log = c.lock().unwrap();
        for row in log.rows.iter_mut() {
            if row.segment == seg && row.keyframe.is_some_and(|k| ids.contains(&k)) {
                let pose = compose(
                    &turn,
                    &Transform::from_rotation_translation(
                        Quat::from_array(row.rotation),
                        Vec3::from(row.translation),
                    ),
                );
                row.rotation = pose.rotation.to_array();
                row.translation = pose.translation.to_array();
            }
        }
    }
}

/// An app with the simulator connected, its scan streams numbered from a counter the test holds
/// (`orbit`) and able to restart the numbering (`offset`): a real driver numbers frames from the
/// start of each stream while the device clock carries on.
fn continued_app(dir: &std::path::Path, motion: MockMotion) -> (ScanCraftApp, Arc<std::sync::atomic::AtomicU64>, Arc<std::sync::atomic::AtomicU64>) {
    use std::sync::atomic::AtomicU64;
    let orbit = Arc::new(AtomicU64::new(0));
    let offset = Arc::new(AtomicU64::new(0));
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    app.record_simulator = true;
    app.min_free_to_record = (200 << 20, 100 << 20);
    simulator_device(
        &mut app,
        MockDevice::new(scancraft_driver::DeviceTransport::Virtual {
            name: "simulated_scanner_0".into(),
        })
        .with_motion(motion)
        .with_orbit_counter(orbit.clone())
        .with_frame_number_offset(offset.clone()),
    );
    (app, orbit, offset)
}

/// Continues the pass for `frames` more log rows **and** until the new session has a colour
/// picture of its own. Colour pictures come on their own schedule, and under load a fixed frame
/// count can stop before the session has taken one (round 2, finding 9: the test failed 2 of 33
/// runs with "colour pictures in both sessions: 13 / 0"); the test waits for what it needs
/// instead of assuming a speed.
fn continue_pass_with_pictures(app: &mut ScanCraftApp, id: u32, frames: usize) {
    let before = logged(app, id);
    // The latest device time of the sessions so far: a picture after it belongs to the new one.
    let s0_max = log_rows(app, id).iter().map(|r| r.device_ms).max().unwrap_or(0);
    let pace = MockPace::start(app);
    app.continue_scan(id);
    pump(app, std::time::Duration::from_secs(60), "the capture to continue", &|a| {
        a.capture == Capture::Running
    });
    pump(
        app,
        std::time::Duration::from_secs(180),
        "frames and a colour picture of the new session",
        &|a| {
            let pictured = pass(a, id).rgb_keyframes.iter().any(|p| p.timestamp_ms > s0_max);
            let done = logged(a, id).saturating_sub(before);
            let left = frames.saturating_sub(done).max(usize::from(!pictured));
            if let Some(pace) = &pace {
                pace.go_on(done, left);
            }
            left == 0
        },
    );
    app.stop_scan();
    pump(app, std::time::Duration::from_secs(60), "the capture to stop", &|a| {
        a.capture == Capture::Idle
    });
    drop(pace);
    settle_capture(app, id);
}

/// A continued pass (two sessions whose frame numbers overlap, colour pictures in both), saved
/// and reopened, with the second session's last third tracked wrong: every picture must move
/// with **its own session's** frame, never with the other session's frame of the same number.
#[test]
fn continued_pass_pictures_move_with_their_own_sessions_frames() {
    use std::sync::atomic::Ordering as AtomicOrdering;
    let dir = temp_dir("check-fix-continued");
    let folder = dir.join("Continued");
    let motion = motion();
    let (mut app, orbit, offset) = continued_app(&dir, motion);
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, true);
    let id = capture_pass(&mut app, config.clone(), 70);
    // The second session: the numbering starts again, the clock and the scene carry on.
    offset.store(orbit.load(AtomicOrdering::SeqCst), AtomicOrdering::SeqCst);
    continue_pass_with_pictures(&mut app, id, 40);

    let rows = log_rows(&app, id);
    let ranges = [session_range(&rows, 0), session_range(&rows, 1)];
    assert!(ranges[0].1 < ranges[1].0, "the device clock carries on across the sessions: {ranges:?}");
    let nums = |seg: u32| -> HashSet<u64> {
        rows.iter().filter(|r| r.segment == seg).map(|r| r.frame).collect()
    };
    let overlap: HashSet<u64> = nums(0).intersection(&nums(1)).copied().collect();
    assert!(!overlap.is_empty(), "the two sessions' frame numbers overlap");
    let pics = pass(&app, id).rgb_keyframes.clone();
    let pics_of = |seg: u32| -> Vec<scancraft_color::RgbKeyframe> {
        pics.iter()
            .filter(|p| session_of(&ranges, p.timestamp_ms) == seg)
            .cloned()
            .collect()
    };
    let (pics_s1, pics_s2) = (pics_of(0), pics_of(1));
    assert!(!pics_s1.is_empty() && !pics_s2.is_empty(), "colour pictures in both sessions: {} / {}", pics_s1.len(), pics_s2.len());
    // The second session's stored frames, in log order, and which of them carries which number.
    let s2_kfs: Vec<u64> = rows.iter().filter(|r| r.segment == 1).filter_map(|r| r.keyframe).collect();
    assert!(s2_kfs.len() >= 6, "the second session stored frames: {}", s2_kfs.len());
    let s2_kf_of: HashMap<u64, u64> = rows
        .iter()
        .filter(|r| r.segment == 1)
        .filter_map(|r| r.keyframe.map(|k| (r.frame, k)))
        .collect();
    // The fault: the second session's last third tracked wrong. Guaranteed to share a number
    // with a first-session picture, so the old number-only mapping measurably mixes them up.
    let mut turned: HashSet<u64> = s2_kfs[s2_kfs.len() * 2 / 3..].iter().copied().collect();
    let shares = |t: &HashSet<u64>| {
        pics_s1
            .iter()
            .any(|p| s2_kf_of.get(&p.depth_frame_index).is_some_and(|k| t.contains(k)))
    };
    if !shares(&turned) {
        if let Some(p) = pics_s1
            .iter()
            .filter(|p| s2_kf_of.contains_key(&p.depth_frame_index))
            .min_by_key(|p| p.depth_frame_index)
        {
            turned.insert(s2_kf_of[&p.depth_frame_index]);
        }
    }
    assert!(shares(&turned), "a first-session picture shares its number with a turned second-session frame");
    // The first-session pictures whose number a turned second-session frame also carries: the
    // old number-only mapping moves these by the wrong session's frame.
    let guaranteed: Vec<u64> = pics_s1
        .iter()
        .filter(|p| s2_kf_of.get(&p.depth_frame_index).is_some_and(|k| turned.contains(k)))
        .map(|p| p.timestamp_ms)
        .collect();

    let pre_data = keyframe_data(&app, id);
    let pre_pics = pass(&app, id).rgb_keyframes.clone();
    turn_session_frames(&mut app, id, 1, &turned, 6.0);
    let turned_data = keyframe_data(&app, id);

    // Save and reopen: the check runs on the reopened pass, every value round-tripped.
    app.save_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    assert!(!app.dirty(), "{}", app.status);
    release(&mut app);
    drop(app);
    let mut app = recording_app_motion(&dir, motion);
    app.open_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    assert_eq!(app.passes.len(), 1, "{}", app.status);
    assert_eq!(keyframe_data(&app, id), turned_data, "the corruption survives the save");
    let corrupted_pics = pass(&app, id).rgb_keyframes.clone();
    assert_eq!(corrupted_pics.len(), pre_pics.len(), "the pictures survive the save");

    // The check finds the fault and the result takes the pass. A pass that once started over:
    // the new frames are in the same worlds as the old ones.
    pass(&app, id).tracker.lock().unwrap().set_world_start_keyframe_id(1);
    run_check(&mut app, id);
    assert!(proposal(&app).outcome.changed(), "{}", app.status);
    app.use_check_result();
    {
        let t = pass(&app, id).tracker.lock().unwrap();
        assert_eq!((t.world_start_keyframe_id(), t.worlds()), (1, &[(1u64, 1u64)][..]), "the check keeps the pass's worlds");
    }

    // The turned frames are back where they were before the corruption.
    let new_data = keyframe_data(&app, id);
    let pre_at: HashMap<u64, KeyframeData> = pre_data.iter().map(|d| (d.id, d.clone())).collect();
    let new_at: HashMap<u64, KeyframeData> = new_data.iter().map(|d| (d.id, d.clone())).collect();
    let old_at: HashMap<u64, KeyframeData> = turned_data.iter().map(|d| (d.id, d.clone())).collect();
    let mut worst = (0.0f32, 0.0f32);
    for k in &turned {
        let (before, after) = (&pre_at[k], &new_at[k]);
        let mm = before.pose.translation.distance(after.pose.translation);
        let deg = scancraft_align::rotation_angle(before.pose.rotation, after.pose.rotation).to_degrees();
        worst = (worst.0.max(mm), worst.1.max(deg));
        assert!(mm < 1.0 && deg < 1.0, "turned frame repaired to its pre-corruption place: {mm} mm {deg} deg");
    }
    println!("turned frames back within {:.2} mm / {:.2} deg of their pre-corruption places", worst.0, worst.1);

    // Every picture moved by exactly its **own session's** frame's pose change (or not at all).
    let new_pics = pass(&app, id).rgb_keyframes.clone();
    assert_eq!(new_pics.len(), corrupted_pics.len(), "no picture lost");
    let rows_now = log_rows(&app, id);
    // The sharp case, checked first so a wrong mapping fails by the repair's full margin: a
    // first-session picture that stands at its own stored frame's place and whose number a
    // *turned* second-session frame also carries. The old number-only mapping moved it by the
    // wrong session's repair (about 6 deg); the fix moves it with its own frame.
    let mut sharp = 0;
    for (before, after) in corrupted_pics.iter().zip(&new_pics) {
        if !guaranteed.contains(&before.timestamp_ms) {
            continue;
        }
        let kf = rows_now
            .iter()
            .find(|r| r.segment == 0 && r.frame == before.depth_frame_index)
            .and_then(|r| r.keyframe);
        let Some(kf) = kf else { continue };
        let (Some(old), Some(new)) = (old_at.get(&kf), new_at.get(&kf)) else {
            continue;
        };
        // Only pictures that stand at their own frame's place: the fix must find that frame (the
        // turned second-session frame of the same number stands about 6 deg away, so there is no
        // ambiguity).
        let at_own = before.sensor_pose.translation.distance(old.pose.translation) <= 0.05
            && scancraft_align::rotation_angle(before.sensor_pose.rotation, old.pose.rotation).to_degrees() <= 0.05;
        if !at_own {
            continue;
        }
        sharp += 1;
        let expected = if old.pose == new.pose {
            before.sensor_pose
        } else {
            compose(&compose(&new.pose, &old.pose.inverse()), &before.sensor_pose)
        };
        let mm = expected.translation.distance(after.sensor_pose.translation);
        let deg = scancraft_align::rotation_angle(expected.rotation, after.sensor_pose.rotation).to_degrees();
        assert!(
            mm < 0.01 && deg < 0.01,
            "picture of frame {} stands at its own first-session frame's place but did not move with it: {mm} mm {deg} deg off",
            before.depth_frame_index
        );
    }
    assert!(
        sharp > 0,
        "at least one first-session picture stands at its own frame's place and shares its number with a turned second-session frame"
    );
    println!("{sharp} first-session pictures sharing a number with a turned second-session frame moved with their own frame");
    let mut verified_overlap = 0;
    let mut moved_pics = 0;
    for (before, after) in corrupted_pics.iter().zip(&new_pics) {
        assert_eq!(before.timestamp_ms, after.timestamp_ms, "pictures keep their order");
        let seg = session_of(&ranges, before.timestamp_ms);
        let kf = rows_now
            .iter()
            .find(|r| r.segment == seg && r.frame == before.depth_frame_index)
            .and_then(|r| r.keyframe);
        let Some(kf) = kf else { continue };
        let (Some(old), Some(new)) = (old_at.get(&kf), new_at.get(&kf)) else {
            continue;
        };
        let expected = if old.pose == new.pose {
            before.sensor_pose
        } else {
            moved_pics += 1;
            compose(&compose(&new.pose, &old.pose.inverse()), &before.sensor_pose)
        };
        let mm = expected.translation.distance(after.sensor_pose.translation);
        let deg = scancraft_align::rotation_angle(expected.rotation, after.sensor_pose.rotation).to_degrees();
        assert!(
            mm < 0.01 && deg < 0.01,
            "picture of frame {} (session {seg}) moved with its own frame: {mm} mm {deg} deg off",
            before.depth_frame_index
        );
        if seg == 0 && s2_kf_of.contains_key(&before.depth_frame_index) {
            verified_overlap += 1;
        }
    }
    assert!(moved_pics > 0, "some pictures belonged to moved frames");
    assert!(
        verified_overlap > 0,
        "first-session pictures whose number the second session also used were verified against their own frames"
    );
    println!("{moved_pics} pictures moved with their own frames; {verified_overlap} first-session pictures with an overlapping number verified");

    // Save and reopen once more: frames and pictures bit for bit.
    let new_state_pics = pass(&app, id).rgb_keyframes.clone();
    app.save_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    release(&mut app);
    drop(app);
    let mut app = recording_app_motion(&dir, motion);
    app.open_project(folder);
    wait_for_jobs(&mut app, JOB);
    assert_eq!(keyframe_data(&app, id), new_data, "reopen reproduces the frames bit for bit");
    let reopened_pics = pass(&app, id).rgb_keyframes.clone();
    assert_eq!(reopened_pics.len(), new_state_pics.len());
    for (a, b) in new_state_pics.iter().zip(&reopened_pics) {
        assert_eq!(a.timestamp_ms, b.timestamp_ms);
        assert_eq!(
            a.sensor_pose.translation.to_array().map(f32::to_bits),
            b.sensor_pose.translation.to_array().map(f32::to_bits),
            "picture poses survive the save"
        );
    }
}

/// Pictures of frames that were tracked but not stored, and the other picture rules, checked
/// directly against `move_pictures_with_frames` with hand-built frames, rows and pictures
/// (round 2, finding 1 rework): a picture's own frame is found **by place** even when no log row
/// names it — on `b5023ac0` the old matching needed a row naming the frame and left such
/// pictures at their old places or moved them with a wrong neighbour. A picture of a frame that
/// was tracked but not stored moves with the stored frames around it in time, in its own
/// session; one with no stored frame near is left out when its session moved and kept when it
/// did not; a set-aside frame's picture leaves; between two frames standing at one place the
/// log's device time decides.
#[test]
fn unstored_pictures_move_with_their_temporal_neighbours() {
    use crate::check_pass::{move_pictures_with_frames, LogRow, PictureMoves};

    let camera = Arc::new(scancraft_core::ColorCamera {
        width: 640,
        height: 512,
        intrinsics: scancraft_core::PinholeIntrinsics {
            fx: 500.0,
            fy: 500.0,
            cx: 320.0,
            cy: 256.0,
        },
        distortion: [0.0; 5],
        rotation: glam::Mat3::IDENTITY,
        translation: Vec3::ZERO,
    });
    // A stored frame: pure translation poses, no points (the surface move is then the centroid's,
    // the translation difference), not discarded.
    let frame = |id: u64, at: Vec3| KeyframeData {
        id,
        pose: Transform::from_translation(at),
        rmse_mm: 0.0,
        visibility_conflict: 0.0,
        new_points: 0,
        discarded: false,
        keyframe: true,
        imu: None,
        centroid: Vec3::ZERO,
        points: Vec::new(),
        view: None,
        registration: Vec::new(),
        coarse_voxels: None,
        leave_out_still: false,
    };
    // What the picture matching needs of a frame as it was before the check (round 2, finding 4:
    // the frames are moved into the new ones, so the old side is this lightweight place).
    let old_place = |f: &KeyframeData| crate::check_pass::OldPlace {
        id: f.id,
        pose: f.pose,
        discarded: f.discarded,
    };
    let moved = |f: &KeyframeData, by: Vec3| {
        let mut f = f.clone();
        f.pose = Transform::from_translation(f.pose.translation + by);
        f
    };
    let row = |session: u32, number: u64, ms: u64, keyframe: Option<u64>| LogRow {
        session,
        number,
        device_ms: ms,
        keyframe,
    };
    let picture = |at: Vec3, ms: u64, number: u64| scancraft_color::RgbKeyframe {
        id: number,
        timestamp_ms: ms,
        jpeg: Arc::new(Vec::new()),
        width: 640,
        height: 512,
        camera: camera.clone(),
        sensor_pose: Transform::from_translation(at),
        camera_pose: Transform::from_translation(at),
        sharpness: 0.0,
        depth_frame_index: number,
        object: None,
    };
    let at = |p: &scancraft_color::RgbKeyframe| p.sensor_pose.translation;

    // 1. The picture's own frame found by place although no row names it (finding 1): frame A's
    // row is blanked, the picture stands exactly at A's place, and A moves 10 mm while its
    // neighbour B does not move. The picture must move by A's change, not stay (old code: no row
    // names A, so it fell to the neighbour path and kept its place).
    {
        let a = frame(1, Vec3::ZERO);
        let b = frame(2, Vec3::new(50.0, 0.0, 0.0));
        let old = vec![a.clone(), b.clone()];
        let new = vec![moved(&a, Vec3::new(10.0, 0.0, 0.0)), b.clone()];
        let rows = vec![row(0, 10, 1000, None), row(0, 11, 1100, Some(2))];
        let mut pics = vec![picture(Vec3::ZERO, 1000, 10)];
        let moves: PictureMoves = move_pictures_with_frames(&mut pics, &rows, &old.iter().map(old_place).collect::<Vec<_>>(), &new);
        assert_eq!(pics.len(), 1, "the picture stays in the pass");
        assert!(
            (at(&pics[0]) - Vec3::new(10.0, 0.0, 0.0)).length() < 0.01,
            "the picture moved by its own frame's change although no row names it: {:?}",
            at(&pics[0])
        );
        assert_eq!(moves.with_frame, 1, "counted as found by place: {moves:?}");
    }

    // 2. A picture of a frame that was tracked but not stored (it stands at no stored frame's
    // place, its number matches no row) moves by the nearest stored frame's change in time.
    {
        let b = frame(2, Vec3::new(50.0, 0.0, 0.0));
        let c = frame(3, Vec3::new(100.0, 0.0, 0.0));
        let old = vec![b.clone(), c.clone()];
        let new = vec![moved(&b, Vec3::new(10.0, 0.0, 0.0)), c.clone()];
        let rows = vec![row(0, 11, 1100, Some(2)), row(0, 12, 1200, Some(3))];
        // Stands 25 mm from both frames' places: no pose agreement. Nearest in time: B (20 ms).
        let mut pics = vec![picture(Vec3::new(75.0, 0.0, 0.0), 1120, 99)];
        let moves = move_pictures_with_frames(&mut pics, &rows, &old.iter().map(old_place).collect::<Vec<_>>(), &new);
        assert_eq!(pics.len(), 1);
        assert!(
            (at(&pics[0]) - Vec3::new(85.0, 0.0, 0.0)).length() < 0.01,
            "moved by the nearest stored frame's change: {:?}",
            at(&pics[0])
        );
        assert_eq!(moves.with_neighbours, 1, "{moves:?}");
    }

    // 3. No stored frame near in time, and the session moved: the picture is left out (it would
    // paint the moved surface from the old place). Filler frames keep the near window small.
    {
        let mut old: Vec<KeyframeData> = (0..10)
            .map(|i| frame(10 + i, Vec3::new(1000.0 + i as f32 * 10.0, 0.0, 0.0)))
            .collect();
        let mut new = old.clone();
        new[5] = moved(&old[5], Vec3::new(10.0, 0.0, 0.0)); // one frame of the session moved
        let rows: Vec<LogRow> = (0..10)
            .map(|i| row(0, 20 + i as u64, 1000 + i as u64 * 100, Some(10 + i as u64)))
            .collect();
        // At 3000 ms: the nearest stored frame is 1000 ms away, far beyond the near window.
        let mut pics = vec![picture(Vec3::new(75.0, 0.0, 0.0), 3000, 99)];
        let moves = move_pictures_with_frames(&mut pics, &rows, &old.iter().map(old_place).collect::<Vec<_>>(), &new);
        assert_eq!(pics.len(), 0, "left out: {moves:?}");
        assert_eq!(moves.left_out, 1, "{moves:?}");
        old.clear();
    }

    // 4. The same with nothing moved in the session: the picture keeps its place.
    {
        let old: Vec<KeyframeData> = (0..10)
            .map(|i| frame(10 + i, Vec3::new(1000.0 + i as f32 * 10.0, 0.0, 0.0)))
            .collect();
        let new = old.clone();
        let rows: Vec<LogRow> = (0..10)
            .map(|i| row(0, 20 + i as u64, 1000 + i as u64 * 100, Some(10 + i as u64)))
            .collect();
        let mut pics = vec![picture(Vec3::new(75.0, 0.0, 0.0), 3000, 99)];
        let moves = move_pictures_with_frames(&mut pics, &rows, &old.iter().map(old_place).collect::<Vec<_>>(), &new);
        assert_eq!(pics.len(), 1, "kept: {moves:?}");
        assert!(
            (at(&pics[0]) - Vec3::new(75.0, 0.0, 0.0)).length() < 0.01,
            "kept its place: {:?}",
            at(&pics[0])
        );
        assert_eq!(moves.kept, 1, "{moves:?}");
    }

    // 5. A set-aside frame's picture leaves with it, although no row names the frame (finding 1:
    // the old matching only applied the rule to pictures matched through a row).
    {
        let s = frame(4, Vec3::new(200.0, 0.0, 0.0));
        let b = frame(2, Vec3::new(50.0, 0.0, 0.0));
        let old = vec![s.clone(), b.clone()];
        let mut s_new = s.clone();
        s_new.discarded = true; // set aside by the check: discarded now, not before
        let new = vec![s_new, b.clone()];
        let rows = vec![row(0, 13, 1300, None), row(0, 11, 1100, Some(2))];
        let mut pics = vec![picture(Vec3::new(200.0, 0.0, 0.0), 1300, 13)];
        let moves = move_pictures_with_frames(&mut pics, &rows, &old.iter().map(old_place).collect::<Vec<_>>(), &new);
        assert_eq!(pics.len(), 0, "the set-aside frame's picture leaves: {moves:?}");
        assert_eq!(moves.set_aside, 1, "{moves:?}");
    }

    // 6. Two stored frames stand at one place: the log's device time decides (the picture was
    // taken at a time, not at a number). The picture carries the *other* frame's number, which
    // the old number-first matching followed; the time says this picture belongs to F.
    {
        let e = frame(6, Vec3::new(300.0, 0.0, 0.0));
        let f = frame(7, Vec3::new(300.0, 0.0, 0.0));
        let old = vec![e.clone(), f.clone()];
        let new = vec![
            moved(&e, Vec3::new(10.0, 0.0, 0.0)),
            moved(&f, Vec3::new(0.0, 50.0, 0.0)),
        ];
        let rows = vec![row(0, 20, 2000, Some(6)), row(1, 21, 3000, Some(7))];
        // Stands at both frames' place, taken at 2900 ms (near F's 3000), carrying E's number.
        let mut pics = vec![picture(Vec3::new(300.0, 0.0, 0.0), 2900, 20)];
        let moves = move_pictures_with_frames(&mut pics, &rows, &old.iter().map(old_place).collect::<Vec<_>>(), &new);
        assert_eq!(pics.len(), 1);
        assert!(
            (at(&pics[0]) - Vec3::new(300.0, 50.0, 0.0)).length() < 0.01,
            "the device time decided between the two frames at one place: {:?}",
            at(&pics[0])
        );
        assert_eq!(moves.with_frame, 1, "{moves:?}");
    }
}

/// Pictures of frames the check set aside as wrong leave the pass with them (fault 3): a
/// set-aside frame keeps its pose, so without this rule its picture would stay and paint the
/// good surface with colours from a wrong place — and everything that reads the pass's pictures
/// (the layer, the merged model, texture, splats, Continue Pass in Color mode, AI Segment) would
/// use it. On `0689e5ef` the pictures stay. Bringing a single set-aside frame back in the frame
/// list does not bring its picture back (that would need a parked store for dropped pictures);
/// Undo brings everything back.
#[test]
fn pictures_of_set_aside_frames_leave_the_pass() {
    let dir = temp_dir("check-fix-setaside");
    let motion = motion();
    let mut app = recording_app_motion(&dir, motion);
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, true);
    // Try a few faults until the check sets a group aside. A turn about the upright axis leaves
    // the table lying in its own plane, so the turned frames still fit their neighbours on it
    // (measured: every upright turn reads "fits as stored"); a tip about a horizontal axis lifts
    // the table points off the plane, where the rest of the pass saw empty space, and the library
    // sets the group aside — its candidate places are only "as stored" or "carried with a main
    // frame's motion", never a fresh search. Every try prints the check's own answer.
    let mut tried: Vec<String> = Vec::new();
    let mut chosen: Option<(u32, Vec<scancraft_color::RgbKeyframe>, Vec<KeyframeData>)> = None;
    // (axis, deg, from num/den, to num/den)
    let shapes: [(Vec3, f32, usize, usize, usize, usize); 6] = [
        (Vec3::X, 35.0, 2, 3, 1, 1),
        (Vec3::X, 20.0, 2, 3, 1, 1),
        (Vec3::X, 20.0, 1, 3, 2, 3),
        (Vec3::X, 45.0, 3, 4, 1, 1),
        (Vec3::Y, 25.0, 2, 3, 1, 1),
        (Vec3::X, 30.0, 1, 2, 1, 1),
    ];
    for (axis, deg, fn_, fd, tn, td) in shapes {
        let id = capture_pass(&mut app, config.clone(), 70);
        let rows = log_rows(&app, id);
        let mut stored: Vec<(u64, u64)> = rows
            .iter()
            .filter(|r| r.segment == 0)
            .filter_map(|r| r.keyframe.map(|k| (r.device_ms, k)))
            .collect();
        stored.sort_by_key(|&(ms, _)| ms);
        let n = stored.len();
        if n < 24 {
            tried.push(format!("{deg} deg: only {n} stored frames"));
            continue;
        }
        let from = n * fn_ / fd;
        let to = (n * tn / td).max(from + 1).min(n);
        let turned: HashSet<u64> = stored[from..to].iter().map(|&(_, k)| k).collect();
        turn_session_frames_about(&mut app, id, 0, &turned, axis, deg);
        // The pictures as the check sees them: the tip above moved them with their frames (a live
        // scan's pictures would stand where its log says), and it is not an undo step, so Undo
        // after Use the Result brings back exactly this state.
        let pre_pics = pass(&app, id).rgb_keyframes.clone();
        let old_data = keyframe_data(&app, id);
        run_check(&mut app, id);
        let sa = proposal(&app).outcome.set_aside;
        let changed = proposal(&app).outcome.changed();
        let summary = proposal(&app).outcome.report.summary();
        tried.push(format!(
            "tip {axis:?} {deg} deg frames {from}..{to} of {n}: {sa} aside, changed {changed} — {summary}"
        ));
        if sa > 0 && changed {
            chosen = Some((id, pre_pics, old_data));
            break;
        }
        app.reject_check();
    }
    for t in &tried {
        println!("tried: {t}");
    }
    let Some((id, pre_pics, old_data)) = chosen else {
        panic!("no fault shape set frames aside: {tried:?}");
    };
    let rows = log_rows(&app, id);
    let set_aside_count = proposal(&app).outcome.set_aside;
    println!("the check set {set_aside_count} frames aside: {}", proposal(&app).outcome.report.summary());
    app.use_check_result();
    let new_data = keyframe_data(&app, id);
    let old_at: HashMap<u64, KeyframeData> = old_data.iter().map(|d| (d.id, d.clone())).collect();
    // The frames the check set aside: discarded now, not before.
    let aside: HashSet<u64> = new_data
        .iter()
        .filter(|d| d.discarded && old_at.get(&d.id).is_some_and(|o| !o.discarded))
        .map(|d| d.id)
        .collect();
    assert_eq!(aside.len(), set_aside_count, "the set-aside frames are marked discarded");
    // Their pictures (the rows name the stored frame each picture's depth frame became).
    let aside_pics: Vec<u64> = pre_pics
        .iter()
        .filter(|p| {
            rows.iter()
                .find(|r| r.segment == 0 && r.frame == p.depth_frame_index)
                .and_then(|r| r.keyframe)
                .is_some_and(|k| aside.contains(&k))
        })
        .map(|p| p.timestamp_ms)
        .collect();
    println!("set aside: {set_aside_count} frames, {} of their pictures", aside_pics.len());
    assert!(!aside_pics.is_empty(), "the set-aside frames have colour pictures");
    let post_pics = pass(&app, id).rgb_keyframes.clone();
    let post_at: HashSet<u64> = post_pics.iter().map(|p| p.timestamp_ms).collect();
    for ts in &aside_pics {
        assert!(
            !post_at.contains(ts),
            "the picture of a set-aside frame is out of the pass (it would paint the good surface from a wrong place)"
        );
    }
    let collateral = post_pics.len() as i64 - (pre_pics.len() as i64 - aside_pics.len() as i64);
    println!(
        "pictures: {} before, {} after, {} of set-aside frames, collateral {collateral}; toast: {}",
        pre_pics.len(),
        post_pics.len(),
        aside_pics.len(),
        app.status
    );
    assert!(
        app.status.contains("colour pictures of frames set aside as wrong were left out"),
        "the toast says the pictures of set-aside frames left: {}",
        app.status
    );
    // Undo brings everything back bit for bit.
    app.undo();
    let undone = pass(&app, id).rgb_keyframes.clone();
    assert_eq!(undone.len(), pre_pics.len(), "undo brings the pictures back");
    for (a, b) in pre_pics.iter().zip(&undone) {
        assert_eq!(a.timestamp_ms, b.timestamp_ms);
        assert_eq!(
            a.sensor_pose.translation.to_array().map(f32::to_bits),
            b.sensor_pose.translation.to_array().map(f32::to_bits),
            "undo restores the picture poses bit for bit"
        );
    }
}

/// The numbers on the card say what happened (fault 5): a frame counts as moved from 0.05 mm of
/// its own surface move on, the millimetres are the largest move over the frame's own points,
/// and the largest turn is shown from 0.5° — in the toast, the saved record, the inspector's
/// tooltip and the log line. A third of the pass turned 6° used to read as a small largest move
/// because the way was measured at each frame's centroid near the turn axis; on the frame's own
/// surface it is the tens of millimetres the scanner actually stands off. On `0689e5ef` the
/// numbers are the centroid ones, the toast names no turn, and the record has no max_deg.
#[test]
fn honest_move_numbers_measure_the_frames_own_surface() {
    let dir = temp_dir("check-fix-numbers");
    let motion = motion();
    let mut app = recording_app_motion(&dir, motion);
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, true);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    assert!(n >= 20, "{n} stored frames");
    // The fault: the last third turned 6° about the upright axis through the middle of the
    // points — the placement the repair test proves the check can repair.
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &turned, 6.0);
    let old_data = keyframe_data(&app, id);
    run_check(&mut app, id);
    assert!(
        proposal(&app).outcome.changed(),
        "the check found the fault: {}",
        proposal(&app).outcome.report.summary()
    );
    let moved = proposal(&app).outcome.moved;
    // The new poses, and the spec restated locally (local copies, so this test also compiles on
    // the old code it is run against): a frame's own surface move (the largest over its points,
    // the bounding-box corners for very large frames, the centroid for none) and the centroid
    // measure the old code used.
    let new_data = proposal(&app).outcome.report.apply(&old_data);
    let surface_move = |old: &KeyframeData, new: &KeyframeData| -> f32 {
        if old.pose == new.pose {
            return 0.0;
        }
        if old.points.is_empty() {
            let c = old.centroid;
            return old.pose.transform_point3(c).distance(new.pose.transform_point3(c));
        }
        if old.points.len() <= 8192 {
            return old
                .points
                .iter()
                .map(|(p, _)| {
                    let p = Vec3::from_slice(p);
                    old.pose.transform_point3(p).distance(new.pose.transform_point3(p))
                })
                .fold(0.0f32, f32::max);
        }
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for (p, _) in &old.points {
            let p = Vec3::from_slice(p);
            lo = lo.min(p);
            hi = hi.max(p);
        }
        let mut worst = 0.0f32;
        for x in [lo.x, hi.x] {
            for y in [lo.y, hi.y] {
                for z in [lo.z, hi.z] {
                    let p = Vec3::new(x, y, z);
                    worst = worst.max(old.pose.transform_point3(p).distance(new.pose.transform_point3(p)));
                }
            }
        }
        worst
    };
    let mut mm: Vec<f32> = Vec::new();
    let mut deg: Vec<f32> = Vec::new();
    let mut centroid_max: f32 = 0.0;
    for (o, nw) in old_data.iter().zip(&new_data) {
        if o.discarded || nw.discarded || o.pose == nw.pose {
            continue;
        }
        let c = o.pose.transform_point3(o.centroid).distance(nw.pose.transform_point3(o.centroid));
        centroid_max = centroid_max.max(c);
        let m = surface_move(o, nw);
        if m < 0.05 {
            continue;
        }
        mm.push(m);
        deg.push(scancraft_align::rotation_angle(o.pose.rotation, nw.pose.rotation).to_degrees());
    }
    mm.sort_by(f32::total_cmp);
    deg.sort_by(f32::total_cmp);
    let median = |v: &Vec<f32>| v.get(v.len() / 2).copied().unwrap_or(0.0);
    let largest = |v: &Vec<f32>| v.iter().copied().fold(0.0f32, f32::max);
    let (count, med, max, max_deg) = (mm.len(), median(&mm), largest(&mm), largest(&deg));
    println!(
        "local: {count} moved (median {med:.2} mm, largest {max:.2} mm, largest turn {max_deg:.2} deg); centroid largest {centroid_max:.2} mm; card: {moved:?}"
    );
    // The scenario must discriminate: on the frames' own surfaces the turn is a large move.
    assert!(
        max > 10.0,
        "the turned frames' own surfaces moved tens of millimetres: {max:.2} mm (centroid measure {centroid_max:.2} mm)"
    );
    // The card's numbers are the surface ones, gated at 0.05 mm.
    assert_eq!(
        moved.0, count,
        "the moved count is the frames whose own surface moved 0.05 mm or more"
    );
    assert!(
        (moved.1 - med).abs() < 0.01,
        "the median move is the surface measure: {} vs {med:.2}",
        moved.1
    );
    assert!(
        (moved.2 - max).abs() < 0.01,
        "the largest move is the surface measure: {} vs {max:.2} (centroid measure {centroid_max:.2})",
        moved.2
    );
    assert!(
        (moved.4 - max_deg).abs() < 0.01,
        "the largest turn: {} vs {max_deg:.2}",
        moved.4
    );
    // The toast names the largest turn (shown from 0.5° on).
    assert!(max_deg >= 0.5, "the scenario turns at least 0.5 deg: {max_deg}");
    assert!(
        app.status.contains("largest turn"),
        "the toast names the largest turn: {}",
        app.status
    );
    // The saved record carries the same numbers, with the largest turn.
    app.use_check_result();
    let checked = pass(&app, id)
        .meta
        .pass_checked
        .as_ref()
        .expect("the pass remembers the check");
    assert_eq!(checked.moved, count as u64);
    assert!((checked.median_mm - med).abs() < 0.01);
    assert!((checked.max_mm - max).abs() < 0.01);
    let v = serde_json::to_value(checked).expect("the record serialises");
    let saved_deg = v
        .get("max_deg")
        .and_then(|v| v.as_f64())
        .expect("the record carries the largest turn as max_deg (a new field, absent on 0689e5ef)");
    assert!(
        (saved_deg - max_deg as f64).abs() < 0.01,
        "the saved largest turn: {saved_deg} vs {max_deg}"
    );
    // The inspector's tooltip says what the numbers mean, in plain words.
    let words = checked.words();
    assert!(
        words.contains("In plain words"),
        "the tooltip says what the numbers mean in plain words: {words}"
    );
    assert!(words.contains("largest turn"), "the tooltip names the largest turn: {words}");
}

// ---------------------------------------------------------------------- round 2, finding 1
//
// Colour pictures are matched to their stored frame **by place** (round 2, finding 1): a pass
// Track Again made keeps the live log, whose frame ids name the live frames, not the pass's, and
// a pass without a tracking log has no rows at all — but a picture still stands exactly where
// its own frame stood. The helpers below are local copies (so these tests also compile on the
// old code they are run against).

/// Whether a picture's sensor pose and a stored frame's pose are the same place, to rounding
/// (a local copy of `check_pass::same_place`).
fn same_place(a: &Transform, b: &Transform) -> bool {
    a.translation.distance(b.translation) <= 0.05
        && scancraft_align::rotation_angle(a.rotation, b.rotation).to_degrees() <= 0.05
}

fn pass_mut<'a>(app: &'a mut ScanCraftApp, id: u32) -> &'a mut ScanPass {
    app.passes.iter_mut().find(|p| p.id == id).expect("the pass")
}

/// Turns the stored frames `ids` by `deg` about the upright axis through the middle of the
/// pass's points, and every colour picture that stands at one of those frames' places (to
/// rounding) with them: a live scan that tracked those frames wrong placed its pictures by the
/// same wrong tracking. Pictures are found by pose, not through the log — on a pass Track Again
/// made the log names the live frames, not these.
fn turn_frames_and_pictures_by_pose(app: &mut ScanCraftApp, id: u32, ids: &HashSet<u64>, deg: f32) {
    let old_data = keyframe_data(app, id);
    let centre = {
        let t = pass(app, id).tracker.lock().unwrap();
        let pts = t.fused_points();
        let n = (pts.len() as f32).max(1.0);
        pts.iter().fold(Vec3::ZERO, |a, p| a + Vec3::from_slice(&p.position)) / n
    };
    let r = Quat::from_axis_angle(Vec3::Z, deg.to_radians());
    let turn = Transform::from_rotation_translation(r, centre - r * centre);
    rework_frames(app, id, &|d| {
        if ids.contains(&d.id) {
            d.pose = compose(&turn, &d.pose);
        }
    });
    let turned_poses: Vec<Transform> = old_data
        .iter()
        .filter(|d| ids.contains(&d.id))
        .map(|d| d.pose)
        .collect();
    let mut pics = pass(app, id).rgb_keyframes.clone();
    for pic in pics.iter_mut() {
        if turned_poses.iter().any(|pose| same_place(&pic.sensor_pose, pose)) {
            pic.sensor_pose = compose(&turn, &pic.sensor_pose);
            pic.camera_pose = pic.camera.world_from_color(&pic.sensor_pose);
        }
    }
    pass_mut(app, id).rgb_keyframes = pics;
}

/// Blanks every second log row's stored-frame link, as a live run that skipped every second
/// frame leaves it: the frames stay stored, but no row names them.
fn thin_log_links(app: &mut ScanCraftApp, id: u32) -> usize {
    let Some(c) = pass(app, id).meta.capture.clone() else {
        return 0;
    };
    let mut log = c.lock().unwrap();
    let mut linked = 0;
    let mut thinned = 0;
    for row in log.rows.iter_mut() {
        if row.keyframe.is_some() {
            linked += 1;
            if linked % 2 == 0 {
                row.keyframe = None;
                thinned += 1;
            }
        }
    }
    thinned
}

/// Asserts that every colour picture that stood at exactly one stored frame's place (to
/// rounding) moved by exactly that frame's pose change (or not at all when the frame did not
/// move), and stays in the pass. Returns how many pictures were verified. Pictures standing at
/// no stored frame's place (their frame was tracked but not stored) or at several (ambiguous)
/// are not judged here.
fn assert_pictures_move_with_their_own_frames(
    app: &ScanCraftApp,
    id: u32,
    pre_pics: &[scancraft_color::RgbKeyframe],
    old_data: &[KeyframeData],
    new_data: &[KeyframeData],
) -> usize {
    let new_at: HashMap<u64, &KeyframeData> = new_data.iter().map(|d| (d.id, d)).collect();
    let post: HashMap<u64, &scancraft_color::RgbKeyframe> = pass(app, id)
        .rgb_keyframes
        .iter()
        .map(|p| (p.timestamp_ms, p))
        .collect();
    let mut verified = 0;
    for pic in pre_pics {
        let agreeing: Vec<&KeyframeData> = old_data
            .iter()
            .filter(|f| same_place(&pic.sensor_pose, &f.pose))
            .collect();
        let [frame] = agreeing.as_slice() else {
            continue;
        };
        let Some(new) = new_at.get(&frame.id) else {
            continue;
        };
        let after = post
            .get(&pic.timestamp_ms)
            .expect("a picture of a stored frame stays in the pass");
        let expected = if frame.pose == new.pose {
            pic.sensor_pose
        } else {
            compose(&compose(&new.pose, &frame.pose.inverse()), &pic.sensor_pose)
        };
        let mm = expected.translation.distance(after.sensor_pose.translation);
        let deg = scancraft_align::rotation_angle(expected.rotation, after.sensor_pose.rotation).to_degrees();
        assert!(
            mm < 0.01 && deg < 0.01,
            "picture of frame {} stood at its own frame's place but did not move with it: {mm} mm {deg} deg off",
            pic.depth_frame_index
        );
        verified += 1;
    }
    verified
}

/// Pictures of a pass **without a tracking log** move with their own frames by pose (round 2,
/// finding 1): no row names anything, so the old number-and-log matching found no frame for any
/// picture and left them all at their old places while the check moved the frames out from under
/// them. On `b5023ac0` every picture stays; with the fix each moves by its own frame's change.
#[test]
fn pictures_without_a_log_move_with_their_frames_by_pose() {
    let dir = temp_dir("check-fix-nolog");
    let motion = motion();
    let mut app = recording_app_motion(&dir, motion);
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, true);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    assert!(n >= 20, "{n} stored frames");
    // The fault: the last third tracked wrong — frames, their pictures and the log rows (while
    // the log still exists), as a live scan's wrong tracking would.
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &turned, 6.0);
    let pre_pics = pass(&app, id).rgb_keyframes.clone();
    let old_data = keyframe_data(&app, id);
    assert!(!pre_pics.is_empty(), "the pass has colour pictures");
    // The pass without its tracking log (an imported or recovered pass): no rows at all.
    pass_mut(&mut app, id).meta.capture = None;
    run_check(&mut app, id);
    assert!(
        proposal(&app).outcome.changed(),
        "the check found the fault: {}",
        proposal(&app).outcome.report.summary()
    );
    app.use_check_result();
    let new_data = keyframe_data(&app, id);
    let verified = assert_pictures_move_with_their_own_frames(&app, id, &pre_pics, &old_data, &new_data);
    println!("{verified} of {} pictures verified against their own frames", pre_pics.len());
    assert!(
        verified >= 5,
        "pictures standing at their own frames' places were verified: {verified}"
    );
}

/// Pictures on a pass **Track Again made** move with their own frames (round 2, finding 1):
/// Track Again gives the pass the new run's frames and pictures but keeps the live log, so the
/// old matching looked up wrong frames (or none) and left pictures at their old places — seen
/// with a live run that skipped every second frame (the log thinned here, as the reviewer
/// simulated). On `b5023ac0` the pictures of the thinned rows stay or move with a wrong
/// neighbour; with the fix each picture is found by the place it was taken from.
#[test]
fn pictures_on_a_track_again_pass_move_with_their_frames() {
    let dir = temp_dir("check-fix-tapics");
    let motion = motion();
    let mut app = recording_app_motion(&dir, motion);
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, true);
    let id = capture_pass(&mut app, config, 70);
    // Track Again replaces the pass: the new run's frames (their own id space) and pictures,
    // the live log kept.
    app.open_track_again(id);
    assert!(app.track_again.is_some(), "{}", app.status);
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(app.track_again_waits(), "{}", app.status);
    app.replace_with_tracked();
    assert!(
        pass(&app, id).meta.tracked_again.is_some(),
        "the pass was tracked again: {}",
        app.status
    );
    let data = keyframe_data(&app, id);
    let pics = pass(&app, id).rgb_keyframes.clone();
    assert!(!pics.is_empty(), "the new pass has colour pictures");
    let standing = pics
        .iter()
        .filter(|p| data.iter().any(|f| same_place(&p.sensor_pose, &f.pose)))
        .count();
    println!("{standing} of {} pictures stand exactly on a stored frame", pics.len());
    assert!(
        standing * 2 >= pics.len(),
        "most pictures stand on their stored frame: {standing} of {}",
        pics.len()
    );
    // A live run that skipped every second frame: every second row names no stored frame.
    let thinned = thin_log_links(&mut app, id);
    assert!(thinned > 0, "rows thinned: {thinned}");
    // The fault on the new pass: the last third tracked wrong — frames, and the pictures
    // standing at their places (found by pose: the log names the live frames now).
    let n = data.len();
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_frames_and_pictures_by_pose(&mut app, id, &turned, 6.0);
    let pre_pics = pass(&app, id).rgb_keyframes.clone();
    let old_data = keyframe_data(&app, id);
    run_check(&mut app, id);
    assert!(
        proposal(&app).outcome.changed(),
        "the check found the fault: {}",
        proposal(&app).outcome.report.summary()
    );
    app.use_check_result();
    let new_data = keyframe_data(&app, id);
    let verified = assert_pictures_move_with_their_own_frames(&app, id, &pre_pics, &old_data, &new_data);
    println!("{verified} of {} pictures verified against their own frames", pre_pics.len());
    assert!(
        verified >= 5,
        "pictures standing at their own frames' places were verified: {verified}"
    );
}

// ---------------------------------------------------------------------- round 2, finding 2

/// Offsets every log row's stored-frame id, reproducing a live run whose frame ids diverge from
/// a fresh run's: real live tracking loses and relocalises frames, so its ids drift from a later
/// run's; the simulator's live and replay runs store the same frames in the same order, so their
/// ids would align and the divergence would not show.
fn offset_log_keyframe_ids(app: &mut ScanCraftApp, id: u32, by: u64) {
    let Some(c) = pass(app, id).meta.capture.clone() else {
        return;
    };
    let mut log = c.lock().unwrap();
    for row in log.rows.iter_mut() {
        if let Some(kf) = row.keyframe {
            row.keyframe = Some(kf + by);
        }
    }
}

/// Track Again → Check Pass → Track Again keeps the frame link (round 2, finding 2). Track
/// Again gives the pass the new run's frame ids but keeps the live log; once Check Pass has run
/// (Use the Result), the next Track Again looks up the poses the pass holds now **by the log's
/// frame ids** — on `b5023ac0` those are the live ids, not the pass's, so the lookups miss (or
/// hit a wrong frame) and the link is lost ("only 3 of 35 frames have a place in both"). Now the
/// run's own rows, kept with the pass (`TrackedAgain::row_frames`), translate the log's rows to
/// the ids the pass holds, at both boundaries that read them (the check's input and the link).
#[test]
fn track_again_after_a_check_on_a_tracked_again_pass_keeps_the_link() {
    let dir = temp_dir("check-fix-ta2");
    let motion = motion();
    let mut app = recording_app_motion(&dir, motion);
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    // Track Again replaces the pass: the new run's frames (their own id space), the live log kept.
    app.open_track_again(id);
    assert!(app.track_again.is_some(), "{}", app.status);
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(app.track_again_waits(), "{}", app.status);
    app.replace_with_tracked();
    assert!(
        pass(&app, id).meta.tracked_again.is_some(),
        "the pass was tracked again: {}",
        app.status
    );
    // The live log's ids are not the pass's any more (see offset_log_keyframe_ids).
    offset_log_keyframe_ids(&mut app, id, 5000);
    // A fault, then Check Pass and Use the Result: the pass holds its frames at new poses and
    // remembers the check.
    let data = keyframe_data(&app, id);
    let n = data.len();
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_frames_and_pictures_by_pose(&mut app, id, &turned, 6.0);
    run_check(&mut app, id);
    assert!(
        proposal(&app).outcome.changed(),
        "the check found the fault: {}",
        app.status
    );
    app.use_check_result();
    assert!(
        pass(&app, id).meta.pass_checked.is_some(),
        "the pass remembers the check"
    );
    // Track Again again: the link must find the pass's present places.
    app.open_track_again(id);
    assert!(app.track_again.is_some(), "{}", app.status);
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(app.track_again_waits(), "{}", app.status);
    let prop = app
        .track_again
        .as_ref()
        .and_then(|c| c.proposal.as_ref())
        .expect("a proposal");
    let link = prop
        .result
        .link
        .transform()
        .expect("the new run has a place beside the pass");
    let report = prop.result.link.report();
    let mm = link.translation.length();
    let deg = scancraft_align::rotation_angle(link.rotation, Quat::IDENTITY).to_degrees();
    println!(
        "the second Track Again link: {mm:.2} mm / {deg:.2} deg, share {:.2} of {} shared frames",
        report.share(),
        report.shared
    );
    assert!(
        mm < 3.0 && deg < 3.0,
        "the new run lands where the checked pass is: {mm} mm {deg} deg"
    );
    assert!(
        report.share() > 0.5,
        "the shared frames agree on the link: {:.2}",
        report.share()
    );
}

// ---------------------------------------------------------------------- round 2, findings 3-7, 9

/// The texts the Check Pass card paints in a headless frame.
fn card_texts(app: &mut ScanCraftApp) -> Vec<String> {
    fn texts(shape: &egui::Shape, out: &mut Vec<String>) {
        match shape {
            egui::Shape::Text(t) => out.push(t.galley.text().to_string()),
            egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
            _ => {}
        }
    }
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let mut out = Vec::new();
    for _ in 0..2 {
        let full = crate::test_frame::run_ui(
            &ctx,
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1600.0, 1000.0))),
                ..Default::default()
            },
            |ui| {
                crate::ui_check_pass::card(app, ui.ctx(), ui.max_rect());
            },
        );
        out.clear();
        for c in &full.shapes {
            texts(&c.shape, &mut out);
        }
    }
    out
}

/// The card's sentences use the app's own numbers (round 2, finding 3). The library's summary
/// counts every pose change, however small, and the app's rows count a frame as moved from
/// 0.05 mm on: on b5023ac0 the card showed both ("69 frames moved to a better place" above
/// "Frames moved 24"). Now one sentence, built from the app's numbers, and it says "moved"
/// rather than claiming a better place. "Could not be checked" also counted the frames the
/// evidence left where they were stored on proof.
#[test]
fn round2_card_sentences_use_the_apps_own_numbers() {
    let dir = temp_dir("check-fix-card-numbers");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &turned, 6.0);
    run_check(&mut app, id);
    assert!(proposal(&app).outcome.changed(), "{}", app.status);
    let (gated, library, not_checked, stayed, honest_not_checked, summary) = {
        let o = &proposal(&app).outcome;
        let stayed: usize = o
            .report
            .groups
            .iter()
            .map(|g| match &g.verdict {
                scancraft_refine::Verdict::NotChecked(reason) if reason.contains("where it was stored") => g.frames.len(),
                _ => 0,
            })
            .sum();
        let honest: usize = o
            .report
            .groups
            .iter()
            .map(|g| match &g.verdict {
                scancraft_refine::Verdict::NotChecked(reason) if !reason.contains("where it was stored") => g.frames.len(),
                _ => 0,
            })
            .sum();
        (o.moved.0, o.report.moved_frames, o.not_checked, stayed, honest, o.report.summary())
    };
    println!("library moved_frames {library}, app gated moved {gated}, not_checked {not_checked} (honest {honest_not_checked}), stayed {stayed}");
    println!("library summary: {summary}");
    assert!(gated > 0, "the scenario moved frames");
    let texts = card_texts(&mut app);
    for t in &texts {
        println!("painted: {t:?}");
    }
    // One sentence says what moved, and it uses the app's gated count, not the library's. It
    // says "moved", not "moved to a better place": a stretch the check could not judge stays
    // as it was, so the card must not claim every move is an improvement (review 2026-12-30).
    let sentences: Vec<&String> = texts.iter().filter(|t| t.contains("frames moved")).collect();
    assert_eq!(sentences.len(), 1, "one sentence says what moved: {texts:?}");
    assert!(
        sentences[0].contains(&format!("Changed. {gated} frames moved")),
        "the sentence uses the app's gated count ({gated}), not the library's ({library}): {:?}",
        sentences[0]
    );
    assert!(
        !texts.iter().any(|t| t.contains("better place")),
        "the card does not claim the moves are improvements: {texts:?}"
    );
    // "Could not be checked" counts only the frames the evidence says nothing about, not the
    // ones it left where they were stored on proof.
    assert_eq!(
        not_checked, honest_not_checked,
        "not_checked excludes the {stayed} frames left where they were stored"
    );
}

#[test]
fn the_cards_row_labels_fit_the_cards_label_column() {
    // A row label paints on one line and is clipped where the label column ends, so it must be
    // short enough for the Check Pass card (280 pt wide, its rows in a scroll area with a 12 pt
    // margin each side, the label column at most 45 % of what is left). The words these replaced
    // did not fit and were cut off mid-word.
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let row_width = crate::ui_panels::PROPERTIES_WIDTH - 2.0 - 24.0;
    let column = 0.45 * row_width;
    let width = |label: &str| {
        let mut w = 0.0;
        crate::test_frame::run_ui(
            &ctx,
            egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(row_width, 100.0))), ..Default::default() },
            |ui| w = ui.painter().layout_no_wrap(label.to_string(), egui::FontId::proportional(scancraft_ui::Tokens::get().font_label), egui::Color32::WHITE).size().x,
        );
        w
    };
    for label in ["Not checked", "Kept their place"] {
        let w = width(label);
        println!("{label:?} needs {w:.1} pt of the {column:.1} pt column");
        assert!(w <= column, "{label:?} is cut off in the card ({w:.1} of {column:.1} pt)");
    }
    // The words they replaced did not fit, which is what the shorter ones answer.
    for cut in ["Could not be checked", "Left where they were stored"] {
        let w = width(cut);
        println!("{cut:?} needed {w:.1} pt of the {column:.1} pt column");
        assert!(w > column, "{cut:?} would fit whole ({w:.1} of {column:.1} pt)");
    }
    // And the card really says them: a pass whose second half was turned round out of sight of
    // the rest, with a few frames moved besides, shows the row.
    let dir = temp_dir("check-card-labels");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    let few: HashSet<u64> = data[..3].iter().map(|d| d.id).collect();
    let half: HashSet<u64> = data[n / 2..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &few, 6.0);
    turn_session_frames(&mut app, id, 0, &half, 180.0);
    run_check(&mut app, id);
    let o = &proposal(&app).outcome;
    println!("moved {}, not checked {}, kept their place {}", o.moved.0, o.not_checked, o.stayed);
    assert!(o.changed() && o.not_checked > 0, "the card shows the Not checked row: {}", app.status);
    let texts = card_texts(&mut app);
    assert!(texts.iter().any(|t| t == "Not checked"), "{texts:?}");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A pass placed by markers is refused by its tracking mode (round 2, finding 5). The library's
/// refusal looks at the frames only, so a turntable Marker pass whose frames are all keyframes
/// was not refused; the check compares shapes, but marker tracking places the frames by the
/// markers.
#[test]
fn round2_marker_pass_refused_by_tracking_mode() {
    let dir = temp_dir("check-fix-marker-refusal");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    assert_eq!(app.check_pass_refusal(id), None, "a feature pass can be checked: {}", app.status);
    for (mode, name) in [(TrackingMode::Marker, "Marker"), (TrackingMode::GlobalMarker, "Global Marker")] {
        pass_mut(&mut app, id).meta.scan_config.tracking = mode;
        assert!(
            app.check_pass_refusal(id).is_some(),
            "a {name} pass is refused by its tracking mode"
        );
        println!("{name} refusal: {:?}", app.check_pass_refusal(id));
    }
    pass_mut(&mut app, id).meta.scan_config.tracking = TrackingMode::Color;
    assert_eq!(app.check_pass_refusal(id), None, "a colour pass can still be checked: {}", app.status);
}

/// An answer is dropped when the pass's frames change (round 2, finding 6). On b5023ac0 a
/// "found good" answer stayed on the card after Continue Pass had added frames.
#[test]
fn round2_answer_dropped_when_frames_change() {
    let dir = temp_dir("check-fix-stale-answer");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    run_check(&mut app, id);
    assert!(!proposal(&app).outcome.changed(), "a good pass changes nothing: {}", app.status);
    let before = pass(&app, id).keyframes.len();
    // Continue Pass adds frames; it does not call frames_change.
    continue_pass(&mut app, id, 30);
    let after = pass(&app, id).keyframes.len();
    println!("stored frames before {before}, after the continue {after}");
    assert!(after > before, "the continue added frames");
    app.sync_check_pass();
    assert!(
        app.check_pass.as_ref().is_none_or(|c| c.proposal.is_none()),
        "the old answer is dropped when the frames change: {}",
        app.status
    );
}

/// The progress bar holds back the share the app still needs (round 2, finding 7). The library
/// ends its own bar at "Done" (100 %) before the app has applied the result and built the new
/// surface; on b5023ac0 the card showed "100 % · Done" while the tracker was still rebuilt.
#[test]
fn round2_progress_holds_back_building_share() {
    use std::sync::atomic::Ordering as AtomicOrdering;
    let dir = temp_dir("check-fix-progress");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &turned, 6.0);
    app.open_check_pass(id);
    app.run_check_pass();
    let run = app.check_pass_run().expect("a run");
    let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let samples = Arc::new(std::sync::Mutex::new(Vec::new()));
    let sampler = {
        let run = run.clone();
        let stop = stop.clone();
        let samples = samples.clone();
        std::thread::spawn(move || {
            while !stop.load(AtomicOrdering::Relaxed) {
                samples.lock().unwrap().push((run.share(), run.stage()));
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
        })
    };
    wait_for_jobs(&mut app, JOB);
    stop.store(true, AtomicOrdering::Relaxed);
    sampler.join().unwrap();
    let samples = samples.lock().unwrap();
    println!("{} samples, last {:?}", samples.len(), samples.last());
    assert!(proposal(&app).outcome.changed(), "the check found the fault: {}", app.status);
    assert!(
        samples.iter().any(|(s, _)| *s > 0.5),
        "the sampler saw the run progress ({} samples)",
        samples.len()
    );
    assert!(
        !samples.iter().any(|(_, st)| *st == "Done"),
        "no sample shows the library's Done while the app still works: {:?}",
        samples.iter().filter(|(_, st)| *st == "Done").take(3).collect::<Vec<_>>()
    );
    assert!(
        samples.iter().any(|(_, st)| *st == "Building the new surface"),
        "the run names the stage the app still has to do"
    );
    assert!((run.share() - 1.0).abs() < 1e-6, "the bar completes when the answer is ready: {}", run.share());
}

/// Cancel in the run's late phase drops the result and leaves the pass bit for bit (round 2,
/// finding 7: Cancel should work while the surface is built, if that is simple).
#[test]
fn round2_cancel_in_late_phase_drops_result() {
    use std::sync::atomic::Ordering as AtomicOrdering;
    let dir = temp_dir("check-fix-cancel-late");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &turned, 6.0);
    let before = keyframe_data(&app, id);
    app.open_check_pass(id);
    app.run_check_pass();
    let run = app.check_pass_run().expect("a run");
    let canceller = {
        let run = run.clone();
        std::thread::spawn(move || {
            let t0 = std::time::Instant::now();
            while t0.elapsed() < std::time::Duration::from_secs(120) {
                if run.stage() == "Building the new surface" || run.share() >= 0.99 {
                    run.cancel.store(true, AtomicOrdering::Relaxed);
                    return true;
                }
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            false
        })
    };
    wait_for_jobs(&mut app, JOB);
    assert!(canceller.join().unwrap(), "the run reached its late phase");
    assert!(
        app.check_pass.as_ref().is_none_or(|c| c.proposal.is_none()),
        "no answer after a cancel: {}",
        app.status
    );
    println!("status after the cancel: {}", app.status);
    assert_eq!(keyframe_data(&app, id), before, "the pass is bit for bit as it was");
}

/// The answer keeps no copy of the frames (round 2, finding 4). On `b5023ac0` the run copied the
/// stored frames for the input, applied the report **also when nothing changed**, cloned them
/// again for the new tracker, and the answer kept the input copy as long as the card lived (the
/// reviewer's 2 000 frames of 54k points ran out of memory at 7.7 GB). Now the frames are moved
/// into the new ones, nothing is applied when nothing changed, and the answer keeps only a count.
/// Measured with the test-only counting allocator (`crate::mem_count`) in a fresh child process
/// running only this test, so no other test's allocations pollute the counters.
#[test]
fn round2_answer_keeps_no_copy_of_frames() {
    if std::env::var_os("SCANCRAFT_MEM_CHILD").is_some() {
        memory_measurement_child();
        return;
    }
    // A fresh process with only this test: the counters are the process's own.
    let exe = std::env::current_exe().expect("the test binary");
    let out = std::process::Command::new(exe)
        .args([
            "round2_answer_keeps_no_copy_of_frames",
            "--nocapture",
            "--test-threads=1",
            "--skip",
            "discovery",
        ])
        .env("SCANCRAFT_MEM_CHILD", "1")
        .output()
        .expect("the child measurement run");
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    println!("child output:\n{stdout}");
    assert!(out.status.success(), "the child measurement ran:\n{stdout}\n{stderr}");
    let line = stdout
        .lines()
        .find(|l| l.starts_with("MEMRES "))
        .expect("the child prints MEMRES");
    let v: Vec<f64> = line[7..]
        .split_whitespace()
        .map(|s| s.parse().expect("a number"))
        .collect();
    let (peak_mib, retained_mib, copy_mib, changed) = (v[0], v[1], v[2], v[3] != 0.0);
    println!(
        "peak growth {peak_mib:.0} MiB ({:.2} copies), retained by the answer {retained_mib:.0} MiB ({:.2} copies), one copy {copy_mib:.0} MiB, changed {changed}",
        peak_mib / copy_mib,
        retained_mib / copy_mib
    );
    assert!(!changed, "the pass is found good, so the unchanged path is measured");
    assert!(
        peak_mib < 1.6 * copy_mib,
        "the peak grows by less than two copies of the frames: {peak_mib:.0} MiB of {copy_mib:.0} MiB"
    );
    assert!(
        retained_mib < 0.5 * copy_mib,
        "the answer holds no copy of the frames: {retained_mib:.0} MiB of {copy_mib:.0} MiB"
    );
}

/// The measurement itself, run in the child process (see the test above): ~270 stored frames,
/// the check run on a copy of them, the counters read around it.
fn memory_measurement_child() {
    use std::sync::atomic::Ordering as AtomicOrdering;
    let dir = temp_dir("check-fix-memory");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    // ~270 frames: continue the pass until it has that many stored frames. The child holds every
    // frame's points, a tracker built from them and the run's peak, several times one copy; at
    // 700 frames that was over 3 GiB, which does not fit next to a full suite on an 8 GiB
    // machine (under load the child thrashed and its capture pumps timed out). The assertions
    // below are relative to one copy, and one copy stays well above the 100 MiB floor.
    while pass(&app, id).keyframes.len() < 200 {
        continue_pass(&mut app, id, 100);
    }
    let data = keyframe_data(&app, id);
    let n = data.len();
    let mib = 1024.0 * 1024.0;
    let copy_mib = data.iter().map(|d| d.points.len() * 16).sum::<usize>() as f64 / mib;
    println!("{n} frames: one copy of the frames {copy_mib:.0} MiB");
    assert!(copy_mib > 100.0, "one copy is large enough to measure: {copy_mib:.0} MiB");
    let cfg = {
        let p = pass(&app, id);
        crate::project::tracker_config(&p.meta.scan_config, p.meta.device.as_ref(), p.meta.dense_marker_fusion, p.meta.one_layer_fusion)
    };
    let tracker = scancraft_slam::Tracker::from_keyframes(
        cfg.clone(),
        data.into_iter().map(scancraft_slam::Keyframe::from_data).collect(),
    );
    let input = crate::check_pass::RunInput {
        motion: None,
        id,
        tracker: Arc::new(std::sync::Mutex::new(tracker)),
        rows: Vec::new(),
        config: cfg,
        pictures: Vec::new(),
    };
    // The counters measure the run itself: the peak starts at what is allocated now.
    let allocated0 = crate::mem_count::ALLOCATED.load(AtomicOrdering::Relaxed);
    crate::mem_count::PEAK.store(allocated0, AtomicOrdering::Relaxed);
    let outcome = crate::check_pass::run(input, &crate::check_pass::Progress::default()).expect("a run");
    let peak1 = crate::mem_count::PEAK.load(AtomicOrdering::Relaxed);
    let allocated1 = crate::mem_count::ALLOCATED.load(AtomicOrdering::Relaxed);
    let changed = outcome.changed();
    drop(outcome);
    let allocated2 = crate::mem_count::ALLOCATED.load(AtomicOrdering::Relaxed);
    println!(
        "allocated before the run {:.0} MiB, with the answer {:.0} MiB, after dropping it {:.0} MiB",
        allocated0 as f64 / mib,
        allocated1 as f64 / mib,
        allocated2 as f64 / mib
    );
    println!(
        "MEMRES {:.1} {:.1} {:.1} {}",
        (peak1 - allocated0) as f64 / mib,
        allocated1.saturating_sub(allocated2) as f64 / mib,
        copy_mib,
        changed as u8
    );
}
// --------------------------------------------------------------------------- finding 8
// Rules the reviewer listed that no test noticed (round 2, finding 8). Each test fails when its
// rule is broken; the breaks were tried in a scratch copy and are listed in the report.

/// Finding 8, rules 1-3: Use the Result drops the merged model and the mesh made from the old
/// frames, resets the cleaning, the table cut and the whole-pass object, and clears the previews
/// waiting for a decision; one Undo brings everything back.
#[test]
fn round2_use_drops_results_and_resets_the_pass() {
    let dir = temp_dir("check-fix-use-drops");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &turned, 6.0);

    // What was made from the old frames: a merged model and a mesh that name the pass.
    let g = app.generation();
    let cloud = scancraft_core::PointCloud::from_points(
        data.iter()
            .flat_map(|d| d.points.iter().map(|&(pos, _)| scancraft_core::Point3D::new(pos)))
            .collect(),
    );
    app.merged = Some(crate::model::MergedLayer::new(cloud, g, vec![id], "Merged".into()));
    let mut mesh = scancraft_core::Mesh::new();
    for y in 0..4u32 {
        for x in 0..4u32 {
            mesh.add_vertex(scancraft_core::Point3D::new([x as f32, y as f32, 0.0]));
        }
    }
    for y in 0..3u32 {
        for x in 0..3u32 {
            let i = y * 4 + x;
            mesh.add_triangle(i, i + 1, i + 5);
            mesh.add_triangle(i, i + 5, i + 4);
        }
    }
    let analysis = scancraft_mesh::Mesher::analyze(&mesh);
    let mut mesh_layer = crate::model::MeshLayer::new(mesh, analysis, g);
    mesh_layer.source = Some(crate::app::results::MeshSource {
        from: crate::app::results::MadeFrom::IncludedPasses,
        passes: vec![id],
    });
    app.mesh = Some(mesh_layer);

    // Made on the old surface: the cleaning, the table cut, a whole-pass object.
    {
        let p = pass_mut(&mut app, id);
        p.edit = Some(Arc::new(scancraft_core::PointCloud::new()));
        p.meta.table_cut = Some(scancraft_fusion::KnownTable {
            plane: scancraft_fusion::SupportPlane { point: Vec3::ZERO, normal: Vec3::Z },
            margin_mm: 0.5,
            centre: Vec3::ZERO,
        });
        p.meta.object_set = true;
    }
    run_check(&mut app, id);
    assert!(proposal(&app).outcome.changed(), "{}", app.status);
    // A preview waiting for a decision (set after the check started: an open proposal blocks
    // starting one, and Use the Result must clear it all the same).
    app.align_preview = Some(AlignPreview {
        pass: id,
        method: crate::project::AlignMethod::Auto,
        alignment: scancraft_align::Alignment {
            transform: Transform::default(),
            quality: scancraft_align::Quality::NONE,
        },
        check: None,
        placements: Vec::new(),
        shown: 0,
        layer: crate::model::CloudLayer::new(scancraft_core::PointCloud::new(), app.generation()),
        hand: None,
    });
    app.use_check_result();
    assert!(app.merged.is_none(), "the merged model made from the old frames is dropped: {}", app.status);
    assert!(app.mesh.is_none(), "the mesh made from the old frames is dropped: {}", app.status);
    assert!(app.align_preview.is_none(), "a preview waiting for a decision is cleared");
    {
        let p = pass(&app, id);
        assert!(p.edit.is_none(), "the cleaning made on the old surface is reset");
        assert!(p.meta.table_cut.is_none(), "the table cut made on the old surface is reset");
        assert!(!p.meta.object_set, "the whole-pass object is taken back");
    }
    // One Undo brings the old pass and what was made from it back.
    app.undo();
    assert!(
        app.merged.is_some() && app.mesh.is_some(),
        "Undo restores the results made from the old frames: {}",
        app.status
    );
    let p = pass(&app, id);
    assert!(
        p.edit.is_some() && p.meta.table_cut.is_some() && p.meta.object_set,
        "Undo restores the cleaning, the table cut and the object"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// Finding 8, rules 4-7: the card travels with its tab, a parked tab's waiting result still
/// counts, and no way out (tab close, quit, Save then close, Save All then quit) drops it.
#[test]
fn round2_waiting_result_survives_every_way_out() {
    let dir = temp_dir("check-fix-ways-out");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &turned, 6.0);
    // Save so the project is not dirty: only the waiting result should cause a question.
    let folder = dir.join("Bracket");
    app.save_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    assert!(!app.dirty(), "the project is saved: {}", app.status);
    run_check(&mut app, id);
    assert!(app.check_pass_waits() && app.result_waits(), "{}", app.status);
    assert!(!app.dirty(), "a waiting result is not an unsaved change");

    // Rule 4: the card travels with its tab, and the parked tab's result still counts.
    app.new_tab();
    assert_eq!(app.active_tab, 1, "the new tab is active");
    assert!(app.check_pass.is_none(), "the other tab has no check card");
    assert!(!app.check_pass_waits(), "the active tab waits for nothing");
    assert!(app.any_result_waits(), "but the parked tab's result still counts");
    app.switch_tab(0);
    assert!(
        app.check_pass.as_ref().is_some_and(|c| c.proposal.is_some()),
        "the card came back with its tab: {}",
        app.status
    );

    // Rule 6, tab close: the question names the result and offers no Save that would drop it.
    app.request_close_tab(0);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Tab), "closing the tab asks");
    let (message, save) = app.close_question();
    assert!(message.contains("Check Pass"), "the question names the result: {message}");
    assert_eq!(save, None, "Save would not keep the result: {message}");

    // Rule 7, Save then close: saving must not close the tab while the result is unapplied.
    app.save_then_close();
    wait_for_jobs(&mut app, JOB);
    assert!(app.passes.iter().any(|p| p.id == id), "the tab still holds its pass: {}", app.status);
    assert!(app.check_pass_waits(), "the result still waits: {}", app.status);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Tab), "the question asks again: {}", app.status);
    app.close_prompt = None;

    // The quit question is not stale while a result waits (the window's x must not do nothing).
    app.close_prompt = Some(ClosePrompt::Quit);
    assert!(!app.drop_stale_quit_prompt(), "the quit question stays while a result waits");
    assert_eq!(app.close_prompt, Some(ClosePrompt::Quit));
    app.close_prompt = None;

    // Rule 7, Save All then quit: must not quit while the result is unapplied.
    app.save_all_then_quit();
    wait_for_jobs(&mut app, JOB);
    assert!(!app.close_window, "Save All quit and dropped the waiting result");
    assert!(app.check_pass_waits(), "the result still waits: {}", app.status);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Quit), "the quit question asks again");
    app.close_prompt = None;

    // Rule 6, quit: Discard Result gives up the result and quits (nothing else is unsaved).
    app.close_prompt = Some(ClosePrompt::Quit);
    app.discard_results_and_quit();
    assert!(!app.check_pass_waits(), "the result is given up");
    assert!(app.close_window || app.quit_confirmed, "the quit goes ahead: {}", app.status);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Finding 8, rule 9: shutting down cancels a running check, so no answer lands in a tab that is
/// going away.
#[test]
fn round2_shutdown_cancels_the_run() {
    let dir = temp_dir("check-fix-shutdown");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &turned, 6.0);

    app.open_check_pass(id);
    app.run_check_pass();
    let run = app.check_pass_run().expect("a run");
    assert!(!run.cancel.load(std::sync::atomic::Ordering::Relaxed), "the run starts uncancelled");
    let step = Arc::new(std::sync::Mutex::new("Closing"));
    let _task = app.begin_shutdown(step);
    assert!(
        run.cancel.load(std::sync::atomic::Ordering::Relaxed),
        "the shutdown asks the run to stop"
    );
    wait_for_jobs(&mut app, JOB);
    assert!(
        app.check_pass.as_ref().is_none_or(|c| c.proposal.is_none()),
        "no answer lands in a tab that is going away: {}",
        app.status
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// Finding 8, rule 10: the card goes with its pass — a pass cannot be deleted out from under its
/// waiting result, and a card whose pass is gone is dropped.
#[test]
fn round2_card_goes_with_its_pass() {
    let dir = temp_dir("check-fix-card-pass");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &turned, 6.0);
    run_check(&mut app, id);
    assert!(app.check_pass_waits(), "{}", app.status);

    // Deleting the pass is refused while its result waits (can_edit is false then).
    app.delete_pass(id);
    assert!(app.passes.iter().any(|p| p.id == id), "the pass is not deleted under its waiting result");
    assert!(app.check_pass.is_some(), "the card stays with its pass");

    // The pass gone another way (a load, a script): the card goes with it.
    app.passes.retain(|p| p.id != id);
    app.sync_check_pass();
    assert!(app.check_pass.is_none(), "the card is dropped when its pass is gone: {}", app.status);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Finding 8, rule 13: Track Again on a checked pass links against the poses the pass holds now,
/// and the frames the check set aside are left out of that map.
#[test]
fn round2_track_again_input_leaves_out_set_aside_frames() {
    let dir = temp_dir("check-fix-current-poses");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, true);
    // Try a few faults until the check sets a group aside (an upright turn leaves the table in
    // its own plane and sets nothing aside; a tip about a horizontal axis does), as in
    // pictures_of_set_aside_frames_leave_the_pass.
    let shapes: [(Vec3, f32, usize, usize, usize, usize); 6] = [
        (Vec3::X, 35.0, 2, 3, 1, 1),
        (Vec3::X, 20.0, 2, 3, 1, 1),
        (Vec3::X, 20.0, 1, 3, 2, 3),
        (Vec3::X, 45.0, 3, 4, 1, 1),
        (Vec3::Y, 25.0, 2, 3, 1, 1),
        (Vec3::X, 30.0, 1, 2, 1, 1),
    ];
    let mut tried: Vec<String> = Vec::new();
    let mut chosen: Option<u32> = None;
    for (axis, deg, fn_, fd, tn, td) in shapes {
        let id = capture_pass(&mut app, config.clone(), 70);
        let rows = log_rows(&app, id);
        let mut stored: Vec<(u64, u64)> = rows
            .iter()
            .filter(|r| r.segment == 0)
            .filter_map(|r| r.keyframe.map(|k| (r.device_ms, k)))
            .collect();
        stored.sort_by_key(|&(ms, _)| ms);
        let n = stored.len();
        if n < 24 {
            tried.push(format!("{deg} deg: only {n} stored frames"));
            continue;
        }
        let from = n * fn_ / fd;
        let to = (n * tn / td).max(from + 1).min(n);
        let turned: HashSet<u64> = stored[from..to].iter().map(|&(_, k)| k).collect();
        turn_session_frames_about(&mut app, id, 0, &turned, axis, deg);
        run_check(&mut app, id);
        let sa = proposal(&app).outcome.set_aside;
        let changed = proposal(&app).outcome.changed();
        tried.push(format!("tip {axis:?} {deg} deg frames {from}..{to} of {n}: {sa} aside, changed {changed}"));
        if sa > 0 && changed {
            chosen = Some(id);
            break;
        }
        app.reject_check();
    }
    for t in &tried {
        println!("tried: {t}");
    }
    let Some(id) = chosen else {
        panic!("no fault shape set frames aside: {tried:?}");
    };
    app.use_check_result();
    let data = keyframe_data(&app, id);
    let aside: HashSet<u64> = data.iter().filter(|d| d.discarded).map(|d| d.id).collect();
    assert!(!aside.is_empty(), "the check set frames aside and Use marked them discarded");
    let held = data.iter().filter(|d| !d.discarded).count();

    // The input a Track Again on this pass starts from.
    let p = pass(&app, id);
    let options = crate::track_again::Options::recorded(&p.meta.scan_config);
    let input = crate::app::track_again_ops::run_input(p, &dir, options).expect("a run input");
    assert!(!input.current_poses.is_empty(), "a checked pass links against the poses it holds now");
    assert_eq!(
        input.current_poses.len(),
        held,
        "exactly the frames the pass holds and did not set aside are in the map"
    );
    for k in &aside {
        assert!(!input.current_poses.contains_key(k), "a set-aside frame is left out of the link");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// Finding 8: the picture time tie-break. When several stored frames stand where a picture was
/// taken from (to rounding), the log's device time decides which one is the picture's own frame,
/// and an exact tie is no agreement at all — never a pick by chance.
#[test]
fn round2_picture_tie_break_uses_the_log_time() {
    let dir = temp_dir("check-fix-tiebreak");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, true);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    assert!(data.len() >= 3, "{} stored frames", data.len());
    let (ia, ib) = (0usize, 1usize);
    let (aid, bid) = (data[ia].id, data[ib].id);
    let place = data[ia].pose;
    // Two stored frames standing at one place: B's pose is A's. A moved 10 mm in x, B did not.
    let old: Vec<crate::check_pass::OldPlace> = data
        .iter()
        .map(|d| crate::check_pass::OldPlace { id: d.id, pose: d.pose, discarded: d.discarded })
        .collect();
    let mut old = old;
    old[ib].pose = place;
    let mut new = data.clone();
    new[ib].pose = place;
    new[ia].pose.translation += Vec3::new(10.0, 0.0, 0.0);
    // The log rows that name the two frames, with their device times (B earlier than A).
    let rows = vec![
        crate::check_pass::LogRow { session: 0, number: 0, device_ms: 5_000, keyframe: Some(bid) },
        crate::check_pass::LogRow { session: 0, number: 1, device_ms: 10_000, keyframe: Some(aid) },
    ];
    let pic = pass(&app, id).rgb_keyframes.first().expect("a colour picture").clone();

    // (a) The picture's time is nearer A's row: A is its own frame and it moves with A.
    let mut pics = vec![{
        let mut p = pic.clone();
        p.sensor_pose = place;
        p.timestamp_ms = 9_000;
        p
    }];
    let moves = crate::check_pass::move_pictures_with_frames(&mut pics, &rows, &old, &new);
    assert_eq!(moves.with_frame, 1, "the nearer row's frame is the picture's own: {moves:?}");
    let dx = pics[0].sensor_pose.translation - place.translation;
    assert!(
        (dx - Vec3::new(10.0, 0.0, 0.0)).length() < 0.01,
        "the picture moved with A's 10 mm, not B's place: {dx:?}"
    );

    // (b) An exact tie in time is no agreement: the picture is not moved with A by chance. The
    // nearest stored frame in time is the tie gone to the earlier one (B), which did not move.
    let mut pics = vec![{
        let mut p = pic.clone();
        p.sensor_pose = place;
        p.timestamp_ms = 7_500;
        p
    }];
    let moves = crate::check_pass::move_pictures_with_frames(&mut pics, &rows, &old, &new);
    assert_eq!(moves.with_frame, 0, "an exact tie picks no own frame: {moves:?}");
    assert_eq!(moves.kept, 1, "the picture keeps its place with the unmoved neighbour: {moves:?}");
    assert_eq!(
        pics[0].sensor_pose.translation, place.translation,
        "the picture was not moved by chance: {moves:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// Finding 8: "Discard Result" on closing a tab gives up a waiting Check Pass result. With
/// unsaved changes the tab stays open and asks about them, so the result must be given up by
/// the discard itself, not by the tab going away (with a clean project the tab closes either
/// way and the difference is invisible; the Track Again twin is in track_again_tests.rs).
#[test]
fn round2_discard_result_closes_the_tab() {
    let dir = temp_dir("check-fix-discard-tab");
    let mut app = recording_app_motion(&dir, motion());
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false);
    let id = capture_pass(&mut app, config, 70);
    let data = keyframe_data(&app, id);
    let n = data.len();
    let turned: HashSet<u64> = data[n * 2 / 3..].iter().map(|d| d.id).collect();
    turn_session_frames(&mut app, id, 0, &turned, 6.0);
    run_check(&mut app, id);
    assert!(app.check_pass_waits(), "{}", app.status);
    // The captured project is unsaved: Discard Result must give up the result but not the
    // changes — the tab stays open and asks about them.
    assert!(app.dirty(), "the captured project is unsaved");
    app.request_close_tab(0);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Tab), "closing the tab asks");
    app.discard_result_and_close_tab();
    assert!(!app.check_pass_waits(), "the result is given up");
    assert!(!app.any_result_waits(), "nothing waits any more");
    assert_eq!(
        app.close_prompt,
        Some(ClosePrompt::Tab),
        "the unsaved changes still ask: {}",
        app.status
    );
    assert!(
        app.passes.iter().any(|p| p.id == id),
        "the tab stays open with its changes: {}",
        app.status
    );
    let _ = std::fs::remove_dir_all(&dir);
}
