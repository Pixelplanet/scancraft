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
        crate::project::tracker_config(&p.meta.scan_config, p.meta.device.as_ref(), p.meta.dense_marker_fusion)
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
    continue_pass(&mut app, id, 40);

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

    // The check finds the fault and the result takes the pass.
    run_check(&mut app, id);
    assert!(proposal(&app).outcome.changed(), "{}", app.status);
    app.use_check_result();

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

/// Makes the log rows `(session, frame number)` in `rows` name no stored frame
/// (`keyframe = None`), as a real pass's rows do for frames that were tracked but not stored;
/// the pictures of those frames are left referencing them. The frames stay in the tracker, so
/// the check judges exactly the pass the continued-pass test proves repairable — for the
/// pictures they are unstored, because no row names them, which is all the picture-matching
/// code sees. (In a real pass such a frame would not be in the tracker either; the picture path
/// is the same.)
fn blank_log_links(app: &mut ScanCraftApp, id: u32, rows: &HashSet<(u32, u64)>) {
    let capture = pass(app, id).meta.capture.clone();
    if let Some(c) = capture {
        let mut log = c.lock().unwrap();
        for row in log.rows.iter_mut() {
            if rows.contains(&(row.segment, row.frame)) {
                row.keyframe = None;
            }
        }
    }
}

/// Pictures of frames that were tracked but not stored move with the stored frames around them
/// in time, in their own session (fault 2): by the pose change of the nearest stored frame in
/// time when one is close; a picture with no stored frame near in time keeps its place when
/// nothing in its session moved and is left out when the session moved (it would paint the
/// moved surface from the old place). On `0689e5ef` these pictures stay where they were (or
/// move with the other session's frame that shares their number).
///
/// The unstored frames are simulated by blanking their log rows' stored-frame link (see
/// `blank_log_links`): the check still judges the whole pass, which is the placement the
/// continued-pass test proves repairable.
#[test]
fn pictures_of_unstored_frames_move_with_their_temporal_neighbours() {
    use std::sync::atomic::Ordering as AtomicOrdering;
    let dir = temp_dir("check-fix-unstored");
    let motion = motion();
    let (mut app, orbit, offset) = continued_app(&dir, motion);
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, true);
    let id = capture_pass(&mut app, config.clone(), 70);
    offset.store(orbit.load(AtomicOrdering::SeqCst), AtomicOrdering::SeqCst);
    continue_pass(&mut app, id, 40);

    let rows = log_rows(&app, id);
    let ranges = [session_range(&rows, 0), session_range(&rows, 1)];
    assert!(ranges[0].1 < ranges[1].0, "the device clock carries on across the sessions: {ranges:?}");
    // The stored frames of each session in device time: (ms, keyframe id, frame number).
    let stored_of = |seg: u32| -> Vec<(u64, u64, u64)> {
        let mut v: Vec<(u64, u64, u64)> = rows
            .iter()
            .filter(|r| r.segment == seg)
            .filter_map(|r| r.keyframe.map(|k| (r.device_ms, k, r.frame)))
            .collect();
        v.sort_by_key(|&(ms, _, _)| ms);
        v
    };
    let (s0, s1) = (stored_of(0), stored_of(1));
    let pics = pass(&app, id).rgb_keyframes.clone();
    let pics_of = |seg: u32| -> Vec<u64> {
        let mut v: Vec<u64> = pics
            .iter()
            .filter(|p| session_of(&ranges, p.timestamp_ms) == seg)
            .map(|p| p.timestamp_ms)
            .collect();
        v.sort_unstable();
        v
    };
    println!(
        "stored frames: session 0 {}, session 1 {}; pictures {} / {}",
        s0.len(),
        s1.len(),
        pics_of(0).len(),
        pics_of(1).len()
    );
    assert!(s0.len() >= 40 && s1.len() >= 15, "stored frames per session: {} / {}", s0.len(), s1.len());

    // The fault: the tail of the second session tracked wrong (turned 6 deg about the upright
    // axis through the middle of the points), anchored on the last second-session picture whose
    // own frame is stored, so the turned window holds that picture near its middle. A tail this
    // size is the placement the continued-pass test proves the check can repair.
    let own_stored = |ms: u64| -> bool {
        let p = pics.iter().find(|p| p.timestamp_ms == ms).unwrap();
        rows.iter()
            .find(|r| r.segment == 1 && r.frame == p.depth_frame_index)
            .is_some_and(|r| r.keyframe.is_some())
    };
    let pics1: Vec<u64> = pics_of(1).into_iter().filter(|&ms| own_stored(ms)).collect();
    let p_near = *pics1.last().expect("a second-session picture whose own frame is stored");
    let turned_start = p_near.saturating_sub(200).max(ranges[1].0);
    let turned: HashSet<u64> = s1
        .iter()
        .filter(|(ms, _, _)| *ms >= turned_start)
        .map(|&(_, k, _)| k)
        .collect();
    println!(
        "turned window: {turned_start}..{} ms, {} stored frames, near picture at {p_near}",
        ranges[1].1,
        turned.len()
    );
    assert!(turned.len() >= 5, "the turned tail holds stored frames: {}", turned.len());
    let orig_pics = pics.clone();
    turn_session_frames(&mut app, id, 1, &turned, 6.0);
    let pre_pics = pass(&app, id).rgb_keyframes.clone();

    // far: a picture of the second session's clean part, with no stored frame near in time after
    // the blanking below; clean: a picture of the first session, which did not move.
    let far_cands: Vec<u64> = pics_of(1).into_iter().filter(|&ms| ms + 450 < turned_start).collect();
    println!("far candidates: {far_cands:?} (turned starts at {turned_start})");
    let p_far = *far_cands
        .get(far_cands.len() / 2)
        .expect("a second-session picture far before the turned window");
    let clean_cands = pics_of(0);
    let p_clean = *clean_cands.get(clean_cands.len() / 2).expect("a first-session picture");

    // Blank the log links: the near picture's own row only (its neighbours stay stored and
    // linked), and every row within +/-350 ms of the far pictures (no stored frame near in
    // time).
    let mut blanked: HashSet<(u32, u64)> = HashSet::new();
    let pic_at = |ms: u64| pics.iter().find(|p| p.timestamp_ms == ms).unwrap();
    blanked.insert((1, pic_at(p_near).depth_frame_index));
    for (seg, ms) in [(1u32, p_far), (0u32, p_clean)] {
        for r in rows
            .iter()
            .filter(|r| r.segment == seg && r.device_ms >= ms.saturating_sub(350) && r.device_ms <= ms + 350)
        {
            blanked.insert((r.segment, r.frame));
        }
    }
    println!(
        "blanked rows: {} (near own row, far window around {p_far}, clean window around {p_clean})",
        blanked.len()
    );
    blank_log_links(&mut app, id, &blanked);
    let old_data = keyframe_data(&app, id);

    // The check finds the fault and the result takes the pass.
    run_check(&mut app, id);
    assert!(
        proposal(&app).outcome.changed(),
        "the check found the fault: {} (decision {:?})",
        proposal(&app).outcome.report.summary(),
        proposal(&app).outcome.report.decision
    );
    app.use_check_result();
    let new_data = keyframe_data(&app, id);

    // The rule, restated locally from the spec (local copies, so this test also compiles on the
    // old code it is run against): the linked stored frames of a session in device time, the
    // near window, a frame's own surface move.
    let rows_now = log_rows(&app, id);
    let kept_of = |seg: u32| -> Vec<(u64, u64)> {
        let mut v: Vec<(u64, u64)> = rows_now
            .iter()
            .filter(|r| r.segment == seg)
            .filter_map(|r| r.keyframe.map(|k| (r.device_ms, k)))
            .collect();
        v.sort_by_key(|&(ms, _)| ms);
        v
    };
    let window = |frames: &[(u64, u64)]| -> u64 {
        let mut gaps: Vec<u64> = frames.windows(2).map(|w| w[1].0 - w[0].0).collect();
        gaps.sort_unstable();
        let median = gaps.get(gaps.len() / 2).copied().unwrap_or(0);
        (3 * median).clamp(250, 10_000)
    };
    // A frame's own surface move, mirroring the implementation exactly (a local copy, so this
    // test also compiles on the old code it is run against): the largest move over the frame's
    // points, over the corners of their bounding box when there are too many to walk, at the
    // centroid when the frame has none.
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
    let old_at: HashMap<u64, KeyframeData> = old_data.iter().map(|d| (d.id, d.clone())).collect();
    let new_at: HashMap<u64, KeyframeData> = new_data.iter().map(|d| (d.id, d.clone())).collect();
    let moved_of = |k: u64| -> bool {
        match (old_at.get(&k), new_at.get(&k)) {
            (Some(o), Some(n)) => surface_move(o, n) >= 0.05,
            _ => false,
        }
    };
    let post_pics = pass(&app, id).rgb_keyframes.clone();
    let post_at: HashMap<u64, scancraft_color::RgbKeyframe> =
        post_pics.iter().map(|p| (p.timestamp_ms, p.clone())).collect();
    let orig_at: HashMap<u64, scancraft_color::RgbKeyframe> =
        orig_pics.iter().map(|p| (p.timestamp_ms, p.clone())).collect();

    let mut near_moved = 0;
    let mut near_kept = 0;
    let mut far_left_out = 0;
    let mut far_kept = 0;
    let mut sharp = 0;
    for pic in &pre_pics {
        let seg = session_of(&ranges, pic.timestamp_ms);
        if !blanked.contains(&(seg, pic.depth_frame_index)) {
            continue;
        }
        let frames = kept_of(seg);
        let w = window(&frames);
        let ms = pic.timestamp_ms;
        // The nearest linked stored frame in time (an exact tie goes to the earlier one).
        let nearest = frames.iter().min_by_key(|(fms, _)| (fms.abs_diff(ms), *fms)).copied();
        let post = post_at.get(&ms);
        match nearest {
            Some((fms, k)) if fms.abs_diff(ms) <= w => {
                // A stored frame is near in time: the picture stays and moves by that frame's
                // pose change when the frame moved at all (from 0.05 mm of surface move on),
                // otherwise it keeps its place.
                let o = &old_at[&k];
                let n = &new_at[&k];
                let moved = moved_of(k);
                let expected = if moved {
                    compose(&compose(&n.pose, &o.pose.inverse()), &pic.sensor_pose)
                } else {
                    pic.sensor_pose
                };
                let post = post.expect("a picture with a stored frame near in time stays in the pass");
                let mm = expected.translation.distance(post.sensor_pose.translation);
                let deg = scancraft_align::rotation_angle(expected.rotation, post.sensor_pose.rotation).to_degrees();
                assert!(
                    mm < 0.01 && deg < 0.01,
                    "picture of unstored frame {} moves by its nearest stored frame's change: {mm} mm {deg} deg off",
                    pic.depth_frame_index
                );
                if moved {
                    near_moved += 1;
                    if seg == 1 && ms >= turned_start {
                        // Sharp case: inside the turned window, whose nearest stored frame was
                        // turned too — back where it stood before the fault.
                        let orig = &orig_at[&ms];
                        let mm = orig.sensor_pose.translation.distance(post.sensor_pose.translation);
                        let deg =
                            scancraft_align::rotation_angle(orig.sensor_pose.rotation, post.sensor_pose.rotation).to_degrees();
                        assert!(
                            mm < 1.5 && deg < 1.5,
                            "picture of unstored turned frame {} back at its pre-fault place: {mm} mm {deg} deg off",
                            pic.depth_frame_index
                        );
                        sharp += 1;
                    }
                } else {
                    near_kept += 1;
                }
            }
            _ => {
                // No stored frame near in time: left out when the session moved, kept otherwise.
                let moved = frames.iter().any(|&(_, k)| moved_of(k));
                if moved {
                    assert!(
                        post.is_none(),
                        "picture of unstored frame {} with no stored frame near in time is left out (its session moved)",
                        pic.depth_frame_index
                    );
                    far_left_out += 1;
                } else {
                    let post =
                        post.expect("a picture with no stored frame near and an unmoved session keeps its place");
                    let mm = pic.sensor_pose.translation.distance(post.sensor_pose.translation);
                    let deg =
                        scancraft_align::rotation_angle(pic.sensor_pose.rotation, post.sensor_pose.rotation).to_degrees();
                    assert!(
                        mm < 0.01 && deg < 0.01,
                        "picture of unstored frame {} in an unmoved session keeps its place: {mm} mm {deg} deg",
                        pic.depth_frame_index
                    );
                    far_kept += 1;
                }
            }
        }
    }
    println!(
        "pictures of unstored frames: {near_moved} near moved, {near_kept} near kept, {far_left_out} far left out, {far_kept} far kept, {sharp} sharp; toast: {}",
        app.status
    );
    assert!(
        sharp >= 1,
        "a picture of an unstored turned frame moved with its nearest stored frame, back to its pre-fault place"
    );
    assert!(
        far_left_out >= 1,
        "a picture with no stored frame near in time in the moved session was left out"
    );
    // The first session's far pictures keep their place only when nothing in it moved.
    if kept_of(0).iter().any(|&(_, k)| moved_of(k)) {
        assert_eq!(far_kept, 0, "a far picture in a moved session is left out, none kept");
    } else {
        assert!(far_kept >= 1, "a far picture in an unmoved session keeps its place");
    }
    assert!(
        app.status.contains("left out"),
        "the toast says what happened to the pictures without a stored frame near: {}",
        app.status
    );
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
