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
    let centre = {
        let t = pass(app, id).tracker.lock().unwrap();
        let pts = t.fused_points();
        let n = (pts.len() as f32).max(1.0);
        pts.iter().fold(Vec3::ZERO, |a, p| a + Vec3::from_slice(&p.position)) / n
    };
    let r = Quat::from_rotation_z(deg.to_radians());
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
