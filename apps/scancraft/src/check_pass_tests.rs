//! Tests of the Check Pass button (`app_check_pass.rs`, `check_pass.rs`, `ui_check_pass.rs`):
//! the run on a pass with a known fault, the decision, Undo/Redo, save and reopen, Continue Pass
//! and Track Again afterwards, the honest words for a good or unjudgeable pass, Reject and
//! Cancel, the colour pictures, and every refusal with its text.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use glam::{Quat, Vec3};
use scancraft_core::Transform;
use scancraft_driver::mock::MockMotion;
use scancraft_driver::{MockDevice, ScanConfig, TrackingMode, TurntableMode};
use scancraft_slam::{Keyframe, KeyframeData, Tracker};

use super::check_pass_ops::{CHECK_PASS_FIRST, CheckProposal};
use super::tests::*;
use super::*;
use crate::check_pass::{self as check, Progress, RunInput};
use crate::model::Tool;
use scancraft_align::compose;

const JOB: Duration = Duration::from_secs(300);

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

/// An app with the simulator connected and one handheld Feature pass of 70 frames captured.
fn pass_app(dir: &std::path::Path, color_texture: bool) -> (ScanCraftApp, MockMotion, u32) {
    let motion = motion();
    let mut app = recording_app_motion(dir, motion);
    let config = plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, color_texture);
    let id = capture_pass(&mut app, config, 70);
    (app, motion, id)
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
        .map(Keyframe::to_data)
        .collect()
}

fn layer_points(app: &ScanCraftApp, id: u32) -> Vec<scancraft_core::Point3D> {
    pass(app, id).layer.cloud.points.clone()
}

/// Everything of the passes a decision may change, to the bit (after Track Again's `state`,
/// with the stored frames' poses and flags hashed in).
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
        for k in p.tracker.lock().unwrap().keyframes() {
            let d = k.to_data();
            (
                d.id,
                d.pose.translation.to_array().map(f32::to_bits),
                d.pose.rotation.to_array().map(f32::to_bits),
                d.discarded,
                d.keyframe,
                d.view.is_some(),
                d.points.len(),
            )
                .hash(&mut h);
        }
        for q in p.tracker.lock().unwrap().fused_points() {
            q.position.map(f32::to_bits).hash(&mut h);
        }
        for k in &p.rgb_keyframes {
            (
                k.id,
                k.sensor_pose.translation.to_array().map(f32::to_bits),
                k.sensor_pose.rotation.to_array().map(f32::to_bits),
            )
                .hash(&mut h);
        }
        out += &format!(
            "{} {} {:?} {:?} {} {} {} {:?}\n",
            p.id,
            p.name,
            p.meta.transform,
            p.meta.alignment,
            p.meta.included,
            p.layer.len(),
            p.markers.len(),
            h.finish()
        );
    }
    out
}

/// Rebuilds the pass's tracker from its stored frames with `change` applied to each (the same
/// rebuild a reopen does) and puts it back.
fn rework_frames(app: &mut ScanCraftApp, id: u32, change: &dyn Fn(&mut KeyframeData)) {
    let config = {
        let p = pass(app, id);
        crate::project::tracker_config(&p.meta.scan_config, p.meta.device.as_ref(), p.meta.dense_marker_fusion, p.meta.one_layer_fusion)
    };
    let mut data = keyframe_data(app, id);
    for d in &mut data {
        change(d);
    }
    let tracker = Tracker::from_keyframes(config, data.into_iter().map(Keyframe::from_data).collect());
    let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
    p.tracker = Arc::new(Mutex::new(tracker));
    p.keyframes = KeyframeInfo::list(&p.tracker.lock().unwrap());
}

/// Turns the stored frames at list positions `range` by `deg` about the upright axis through
/// the middle of the pass's points, in the tracker, in their colour pictures and (when `log_too`)
/// in the tracking log: a live scan that tracked those frames wrong. Returns the turned
/// keyframes' ids.
fn turn_frames(app: &mut ScanCraftApp, id: u32, range: std::ops::Range<usize>, deg: f32, log_too: bool) -> Vec<u64> {
    let data = keyframe_data(app, id);
    let ids: HashSet<u64> = range.map(|i| data[i].id).collect();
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
    // The pictures of the turned frames were placed by the same wrong tracking: turn them too.
    {
        let p = pass(app, id);
        let capture = p.meta.capture.clone();
        let mut pics = p.rgb_keyframes.clone();
        if let Some(c) = capture {
            if let Ok(log) = c.lock() {
                for pic in pics.iter_mut() {
                    let kf = log
                        .rows
                        .iter()
                        .find(|row| row.frame == pic.depth_frame_index)
                        .and_then(|row| row.keyframe);
                    if kf.is_some_and(|k| ids.contains(&k)) {
                        pic.sensor_pose = compose(&turn, &pic.sensor_pose);
                        pic.camera_pose = pic.camera.world_from_color(&pic.sensor_pose);
                    }
                }
            }
        }
        let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
        p.rgb_keyframes = pics;
    }
    if log_too {
        let capture = pass(app, id).meta.capture.clone();
        if let Some(c) = capture {
            let mut log = c.lock().unwrap();
            for row in log.rows.iter_mut() {
                if row.keyframe.is_some_and(|k| ids.contains(&k)) {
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
    ids.into_iter().collect()
}

/// Each kept keyframe's pose error against the simulator's truth, after the best rigid fit over
/// the keyframes in `fit_over`: (id, worst mm at four marks, deg) per frame.
fn pose_errors(app: &ScanCraftApp, id: u32, motion: &MockMotion, fit_over: &HashSet<u64>) -> Vec<(u64, f32, f32)> {
    let p = pass(app, id);
    let config = p.meta.scan_config.clone();
    let mut frame_of: HashMap<u64, u64> = HashMap::new();
    if let Some(c) = &p.meta.capture {
        for row in &c.lock().unwrap().rows {
            if let Some(k) = row.keyframe {
                frame_of.insert(k, row.frame);
            }
        }
    }
    let marks = [Vec3::ZERO, Vec3::X * 300.0, Vec3::Y * 300.0, Vec3::Z * 300.0];
    let t = p.tracker.lock().unwrap();
    let mut pairs: Vec<(Vec3, Vec3)> = Vec::new();
    let mut rows: Vec<(u64, Transform, Transform)> = Vec::new();
    for k in t.keyframes() {
        if k.discarded {
            continue;
        }
        let Some(&f) = frame_of.get(&k.id) else { continue };
        let want = MockDevice::scan_truth(&config, motion, f);
        rows.push((k.id, k.pose, want));
        if fit_over.contains(&k.id) {
            for m in marks {
                pairs.push((k.pose.transform_point3(m), want.transform_point3(m)));
            }
        }
    }
    let fit = scancraft_align::fit_pairs(&pairs).expect("enough pairs to fit").transform;
    rows.into_iter()
        .map(|(id, got, want)| {
            let got = compose(&fit, &got);
            let mm = marks
                .iter()
                .map(|m| got.transform_point3(*m).distance(want.transform_point3(*m)))
                .fold(0.0f32, f32::max);
            let deg = scancraft_align::rotation_angle(got.rotation, want.rotation).to_degrees();
            (id, mm, deg)
        })
        .collect()
}

fn worst(errors: &[(u64, f32, f32)], ids: &HashSet<u64>) -> (f32, f32) {
    errors
        .iter()
        .filter(|(id, _, _)| ids.contains(id))
        .fold((0.0f32, 0.0f32), |(mm, deg), (_, m, d)| (mm.max(*m), deg.max(*d)))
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

/// The card's texts, rendered like Track Again's tests render theirs.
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

#[test]
fn check_repairs_a_turned_group_and_undo_and_redo_are_bit_for_bit() {
    let dir = temp_dir("check-repair");
    let (mut app, motion, id) = pass_app(&dir, false);
    let data = keyframe_data(&app, id);
    let n = data.len();
    assert!(n >= 20, "{n} stored frames");
    let all: HashSet<u64> = data.iter().map(|d| d.id).collect();

    // The live pass is good.
    let before = pose_errors(&app, id, &motion, &all);
    let (mm0, deg0) = worst(&before, &all);
    println!("live pass: worst {mm0:.2} mm / {deg0:.2} deg against the truth");
    assert!(mm0 < 10.0 && deg0 < 3.0, "the live pass tracks well: {mm0} mm {deg0} deg");

    // The last third turned by 6 degrees: a fault the check can see.
    let turned: HashSet<u64> = turn_frames(&mut app, id, n * 2 / 3..n, 6.0, false).into_iter().collect();
    let good: HashSet<u64> = all.difference(&turned).copied().collect();
    let corrupted = pose_errors(&app, id, &motion, &good);
    let places = |app: &ScanCraftApp| pass(app, id).tracker.lock().unwrap().place_frames().len();
    {
        let mut t = pass(&app, id).tracker.lock().unwrap();
        let frame = t.keyframes()[0].without_points();
        t.set_place_frames(vec![scancraft_slam::PlaceFrame { stored: frame.id, frame, picture: [].into() }]);
    }
    let (mm1, deg1) = worst(&corrupted, &turned);
    println!("turned group: worst {mm1:.2} mm / {deg1:.2} deg against the truth");
    assert!(deg1 > 3.0, "the fault is visible against the truth: {deg1} deg");

    // The check in the app finds and repairs it.
    run_check(&mut app, id);
    let (changed, moved, set_aside, not_checked, summary) = {
        let prop = proposal(&app);
        (
            prop.outcome.changed(),
            prop.outcome.moved,
            prop.outcome.set_aside,
            prop.outcome.not_checked,
            prop.outcome.report.summary(),
        )
    };
    assert!(changed, "the check found the fault: {summary}");
    assert!(moved.0 > 0, "frames moved: {moved:?}");
    println!(
        "the check: {} moved (median {:.2} mm, largest {:.2} mm), {set_aside} set aside, {not_checked} not checked",
        moved.0, moved.1, moved.2
    );

    // Use the Result: one undo step, the old tracker untouched.
    let old_data = keyframe_data(&app, id);
    let old_points = layer_points(&app, id);
    let old_state = state(&app);
    let old_discarded = old_data.iter().filter(|d| d.discarded).count();
    app.use_check_result();
    assert!(app.check_pass.is_none(), "the card is decided");
    assert_eq!(app.history.undo_label(), Some("Check Pass"), "one undo step: {}", app.status);
    {
        let p = pass(&app, id);
        let checked = p.meta.pass_checked.as_ref().expect("the pass remembers the check");
        assert_eq!(checked.moved, moved.0 as u64);
        assert_eq!(checked.set_aside, set_aside as u64);
        assert!(checked.median_mm > 0.0);
    }
    assert_eq!(places(&app), 0, "what Continue Pass finds its place on was found at the old poses");
    let new_data = keyframe_data(&app, id);
    assert_eq!(
        new_data.iter().filter(|d| d.discarded).count(),
        old_discarded + set_aside,
        "the set-aside frames are marked discarded, so single ones can be brought back"
    );

    // The poses are against the truth again.
    let kept: HashSet<u64> = new_data.iter().filter(|d| !d.discarded).map(|d| d.id).collect();
    let after = pose_errors(&app, id, &motion, &good);
    let (mm2, deg2) = worst(&after, &kept);
    println!("after the check: worst {mm2:.2} mm / {deg2:.2} deg against the truth");
    assert!(
        deg2 < deg1 / 2.0 && mm2 < mm1 / 2.0 && deg2 < 3.0,
        "repaired: {mm2} mm {deg2} deg against {mm1} mm {deg1} deg before"
    );

    // Undo gives the old pass back bit for bit; Redo the new one.
    let new_state = state(&app);
    let new_points = layer_points(&app, id);
    app.undo();
    assert_eq!(keyframe_data(&app, id), old_data, "undo restores the old frames bit for bit");
    assert_eq!(places(&app), 1);
    assert_eq!(layer_points(&app, id), old_points, "undo restores the old surface bit for bit");
    assert_eq!(state(&app), old_state, "undo restores everything bit for bit");
    assert!(pass(&app, id).meta.pass_checked.is_none(), "undo takes the record back");
    app.redo();
    assert_eq!(keyframe_data(&app, id), new_data, "redo restores the checked frames bit for bit");
    assert_eq!(layer_points(&app, id), new_points);
    assert_eq!(state(&app), new_state, "redo restores everything bit for bit");
    assert!(pass(&app, id).meta.pass_checked.is_some());
}

/// A Hybrid HD pass is fused into one layer; the surface the check builds follows the same rules,
/// and the frames keep what was filled in on dark paint (stored with half a normal).
#[test]
fn a_checked_pass_keeps_its_one_layer_fusion() {
    let dir = temp_dir("check-one-layer");
    let (mut app, _, id) = pass_app(&dir, false);
    {
        let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
        p.meta.scan_config.light = scancraft_driver::LightSource::HybridHd;
        p.meta.one_layer_fusion = true;
    }
    let half = |d: &KeyframeData| d.points.iter().filter(|(_, n)| n.iter().map(|v| (*v as i32).pow(2)).sum::<i32>() < 80 * 80).count();
    rework_frames(&mut app, id, &|d| {
        for (_, n) in d.points.iter_mut().step_by(10) {
            *n = n.map(|v| v / 2);
        }
    });
    let filled: Vec<usize> = keyframe_data(&app, id).iter().map(half).collect();
    assert!(filled.iter().all(|n| *n > 0), "{filled:?}");
    turn_frames(&mut app, id, filled.len() * 2 / 3..filled.len(), 6.0, false);
    run_check(&mut app, id);
    assert!(proposal(&app).outcome.changed(), "{}", proposal(&app).outcome.report.summary());
    app.use_check_result();
    assert_eq!(keyframe_data(&app, id).iter().map(half).collect::<Vec<_>>(), filled);
    assert!(pass(&app, id).tracker.lock().unwrap().config().noise.surface.merge_by_column);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn checked_pass_survives_save_reopen_bundle_continue_and_track_again() {
    let dir = temp_dir("check-reopen");
    let folder = dir.join("Checked");
    let (mut app, motion, id) = pass_app(&dir, false);
    let n = keyframe_data(&app, id).len();
    // A live scan that tracked the last third wrong: the tracker and the log both hold it.
    turn_frames(&mut app, id, n * 2 / 3..n, 6.0, true);
    run_check(&mut app, id);
    assert!(proposal(&app).outcome.changed(), "{}", app.status);
    app.use_check_result();
    let new_data = keyframe_data(&app, id);
    let new_points = layer_points(&app, id);
    let new_state = state(&app);

    // Save, close, reopen: the same frames and surface, bit for bit, and the record with them.
    app.save_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    assert!(!app.dirty(), "{}", app.status);
    release(&mut app);
    drop(app);
    let mut app = recording_app_motion(&dir, motion);
    app.open_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    assert_eq!(app.passes.len(), 1, "{}", app.status);
    assert_eq!(keyframe_data(&app, id), new_data, "reopen reproduces the frames bit for bit");
    assert_eq!(layer_points(&app, id), new_points, "reopen reproduces the surface bit for bit");
    assert_eq!(state(&app), new_state);
    {
        let checked = pass(&app, id).meta.pass_checked.as_ref().expect("the record survives the save");
        assert!(checked.moved > 0);
    }
    let v = {
        let file = scancraft_io::project::locate(&folder).unwrap().file;
        let json: serde_json::Value = serde_json::from_slice(&std::fs::read(file).unwrap()).unwrap();
        json["passes"][0].get("checked_pass").cloned().unwrap_or_else(|| "(missing)".into())
    };
    assert!(v.is_object(), "the optional field is saved: {v}");

    // The headless check uses the saved frames, including this repair. The
    // recorded tracking rows still hold the intentionally wrong last third.
    let out = dir.join("measurement");
    assert_eq!(
        crate::replay::replay_pass_cli(&folder, id, false, Some(&out), None, None, None,
            false, Some(crate::replay::CheckSource::Stored)),
        0
    );
    let bytes = std::fs::read(out.join(format!("check-pass-{id}.json"))).unwrap();
    let result: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
    let frames = result["frames"].as_array().unwrap();
    assert_eq!(frames.len(), new_data.len());
    for (row, frame) in frames.iter().zip(&new_data) {
        assert_eq!(row["id"], frame.id);
        assert_eq!(serde_json::from_value::<Transform>(row["before"].clone()).unwrap(), frame.pose);
    }

    // As a bundle.
    let bundle = dir.join("Checked.scancraftz");
    app.save_project(bundle.clone());
    wait_for_jobs(&mut app, JOB);
    release(&mut app);
    drop(app);
    let mut app = recording_app_motion(&dir, motion);
    app.open_project(bundle);
    wait_for_jobs(&mut app, JOB);
    assert_eq!(keyframe_data(&app, id), new_data, "the bundle reopens bit for bit");
    assert_eq!(state(&app), new_state);
    assert!(pass(&app, id).meta.pass_checked.is_some());

    // Continue Pass afterwards tracks on without a lost frame.
    let before_rows = logged(&app, id);
    continue_pass(&mut app, id, 20);
    {
        let p = pass(&app, id);
        let log = p.meta.capture.as_ref().unwrap().lock().unwrap();
        let new_rows = &log.rows[before_rows..];
        let lost = new_rows.iter().filter(|r| r.state == "lost").count();
        let tracked = new_rows.iter().filter(|r| r.state == "tracking" || r.state == "slow").count();
        println!("continued: {} new rows, {tracked} tracked, {lost} lost", new_rows.len());
        assert!(new_rows.len() >= 20, "{} new rows", new_rows.len());
        assert_eq!(lost, 0, "no lost frame after Continue Pass on a checked pass");
        assert!(tracked >= 15, "the continued frames track on: {tracked} of {}", new_rows.len());
    }

    // Track Again afterwards lands where the checked pass is: the log still holds the wrong
    // poses of the turned third, the pass holds the repaired ones.
    app.open_track_again(id);
    assert!(app.track_again.is_some(), "{}", app.status);
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(app.track_again_waits(), "{}", app.status);
    let link = app
        .track_again
        .as_ref()
        .and_then(|c| c.proposal.as_ref())
        .and_then(|p| p.result.link.transform())
        .expect("the new run has a place beside the pass");
    let mm = link.translation.length();
    let deg = scancraft_align::rotation_angle(link.rotation, Quat::IDENTITY).to_degrees();
    println!("the Track Again link: {mm:.2} mm / {deg:.2} deg from where the pass is");
    assert!(mm < 3.0 && deg < 3.0, "the new run lands where the checked pass is: {mm} mm {deg} deg");
}

#[test]
fn frame_link_uses_the_poses_the_pass_holds_now() {
    // The old side of the link is where the pass is now, not where the log recorded the frames.
    let turn = Transform::from_rotation_translation(
        Quat::from_rotation_z(6.0f32.to_radians()),
        Vec3::new(5.0, -3.0, 2.0),
    );
    let row = |ms: u64, kf: u64, pose: Transform| scancraft_io::capture::TrackRow {
        segment: 0,
        frame: ms,
        device_ms: ms,
        state: "tracking".into(),
        keyframe: Some(kf),
        rotation: pose.rotation.to_array(),
        translation: pose.translation.to_array(),
        ..Default::default()
    };
    let good: Vec<Transform> = (0..10)
        .map(|i| Transform::from_rotation_translation(Quat::IDENTITY, Vec3::new(i as f32 * 10.0, 0.0, 0.0)))
        .collect();
    let old: Vec<_> = good
        .iter()
        .enumerate()
        .map(|(i, &p)| row(i as u64 * 66, i as u64 + 1, compose(&turn, &p)))
        .collect();
    let new: Vec<_> = good
        .iter()
        .enumerate()
        .map(|(i, &p)| row(i as u64 * 66, 1000 + i as u64, p))
        .collect();
    let current: HashMap<u64, Transform> = good.iter().enumerate().map(|(i, &p)| (i as u64 + 1, p)).collect();
    let record = scancraft_io::capture::CaptureRecord::default();
    // With the pass's current poses the link is identity...
    let link = crate::track_again::frame_link(&record, &old, &new, Vec3::ZERO, false, &current);
    let t = link.transform().expect("a link with the current poses");
    let mm = t.translation.length();
    let deg = scancraft_align::rotation_angle(t.rotation, Quat::IDENTITY).to_degrees();
    assert!(mm < 0.5 && deg < 0.5, "the link is where the pass is now: {mm} mm {deg} deg");
    // ...without them it is the turn (the log's wrong poses).
    let link = crate::track_again::frame_link(&record, &old, &new, Vec3::ZERO, false, &HashMap::new());
    let t = link.transform().expect("a link with the log's poses");
    let deg = scancraft_align::rotation_angle(t.rotation, turn.rotation).to_degrees();
    assert!(deg < 0.5, "without the current poses the link is the log's turn: {deg} deg");
}

#[test]
fn a_good_pass_is_left_bit_for_bit_and_the_card_says_so() {
    let dir = temp_dir("check-good");
    let (mut app, motion, id) = pass_app(&dir, false);
    let before = state(&app);
    let before_data = keyframe_data(&app, id);
    let all: HashSet<u64> = before_data.iter().map(|d| d.id).collect();
    let errors = pose_errors(&app, id, &motion, &all);
    println!("the live pass against the truth: worst {:?} of {} frames", worst(&errors, &all), errors.len());
    run_check(&mut app, id);
    {
        let prop = proposal(&app);
        assert!(!prop.outcome.changed(), "a good pass changes nothing: {}", prop.outcome.report.summary());
        assert!(prop.outcome.report.found_good(), "and says it was found good: {}", prop.outcome.report.summary());
    }
    // The card says so, with only Close.
    let card = card_texts(&mut app);
    println!("the card with a good pass: {card}");
    assert!(card.contains("found good"), "{card}");
    assert!(!card.contains("Use the Result"), "no decision for an unchanged answer: {card}");
    assert!(card.contains("Close"), "{card}");
    // It blocks nothing: an answer to read is not a decision waiting.
    assert!(!app.check_pass_waits());
    assert!(app.can_edit(), "{}", app.status);
    assert_eq!(app.edit_blocked(), None);
    // The pass is bit for bit as it was.
    assert_eq!(state(&app), before);
    assert_eq!(keyframe_data(&app, id), before_data);
    assert!(pass(&app, id).meta.pass_checked.is_none());
    app.close_check_pass();
    assert!(app.check_pass.is_none());
    assert_eq!(state(&app), before);
}

/// A computer that is busy skips pictures, and a scan that is lost for a moment has a gap: the
/// frames on both sides of it stand right, and the check must not set any of them aside. The
/// counter-cases turn or shift the smaller side and count, without a fixed frame of reference: a case counts as repaired when the kept frames stand right relative to each other
/// (best rigid fit of the kept poses onto the truth), as cut when one of the two sides is set
/// aside whole (whichever side), and right frames lost are frames set aside beyond the smaller
/// side.
#[test]
fn a_good_pass_with_gaps_is_left_as_it_is() {
    let dir = temp_dir("check-gaps");
    let motion = motion();
    let mut app = recording_app_motion(&dir, motion);
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Feature, TurntableMode::HandheldFreeform, false),
        105,
    );
    let number: HashMap<u64, u64> = pass(&app, id)
        .meta
        .capture
        .as_ref()
        .unwrap()
        .lock()
        .unwrap()
        .rows
        .iter()
        .filter_map(|r| r.keyframe.map(|k| (k, r.frame)))
        .collect();
    // A busy computer can make the live tracker skip or misplace pictures. This test is about the
    // check, so start every variant from the simulator's exact poses instead of that live luck.
    let config = pass(&app, id).meta.scan_config.clone();
    rework_frames(&mut app, id, &|d| match number.get(&d.id) {
        Some(&frame) if frame < 105 => {
            d.pose = MockDevice::scan_truth(&config, &motion, frame);
        }
        _ => d.discarded = true,
    });
    let whole = keyframe_data(&app, id);
    let centre = {
        let t = pass(&app, id).tracker.lock().unwrap();
        let pts = t.fused_points();
        let n = (pts.len() as f32).max(1.0);
        pts.iter()
            .fold(Vec3::ZERO, |a, p| a + Vec3::from_slice(&p.position))
            / n
    };
    let patterns: Vec<Vec<std::ops::RangeInclusive<u64>>> = vec![
        vec![20..=29u64, 36..=51, 54..=57, 59..=63],
        vec![20..=29],
        vec![36..=51],
        vec![20..=51],
        vec![40..=70],
        vec![30..=45, 60..=75],
    ];
    let apply_gaps = |app: &mut ScanCraftApp, gaps: &Vec<std::ops::RangeInclusive<u64>>| {
        rework_frames(app, id, &|d| {
            *d = whole.iter().find(|w| w.id == d.id).unwrap().clone()
        });
        rework_frames(app, id, &|d| {
            d.discarded = d.discarded
                || number
                    .get(&d.id)
                    .is_some_and(|n| gaps.iter().any(|g| g.contains(n)))
        });
    };
    let mut wrong = Vec::new();
    for gaps in patterns.iter() {
        apply_gaps(&mut app, gaps);
        let kept: HashSet<u64> = keyframe_data(&app, id)
            .iter()
            .filter(|d| !d.discarded)
            .map(|d| d.id)
            .collect();
        let errors = pose_errors(&app, id, &motion, &kept);
        let worst_error = worst(&errors, &kept);
        assert!(
            worst_error.0 <= 0.2 && worst_error.1 <= 0.03,
            "the gap input is not right: {worst_error:?}"
        );
        run_check(&mut app, id);
        let o = &proposal(&app).outcome;
        println!(
            "gaps {gaps:?}: {} frames, worst {:?}: {}",
            kept.len(),
            worst_error,
            o.report.summary()
        );
        for g in &o.report.groups {
            println!(
                "   {} frames from {:?}: {:?}",
                g.frames.len(),
                g.frames.first(),
                g.verdict
            );
        }
        if o.changed() {
            wrong.push(format!("{gaps:?}: {}", o.report.summary()));
        }
        app.close_check_pass();
    }
    assert!(wrong.is_empty(), "{wrong:#?}");

    // The counter-cases: the same gaps with one side tracked wrong. The wrong side is the smaller
    // one, so frames set aside beyond the smaller side are good frames eaten from the bigger,
    // right side.
    let marks = [Vec3::ZERO, Vec3::X * 300.0, Vec3::Y * 300.0, Vec3::Z * 300.0];
    let mut found_cases: HashMap<String, (usize, usize)> = HashMap::new();
    let mut right_lost_total = 0usize;
    let mut good_lost_total = 0usize;
    let mut missed_cases: Vec<String> = Vec::new();
    for gaps in patterns.iter() {
        let last_end = gaps.iter().map(|g| *g.end()).max().unwrap();
        for (variant, deg, mm) in [
            ("turn 3", 3.0f32, 0.0f32),
            ("turn 6", 6.0, 0.0),
            ("turn 12", 12.0, 0.0),
            ("shift 5", 0.0, 5.0),
            ("shift 15", 0.0, 15.0),
        ] {
            apply_gaps(&mut app, gaps);
            let before_fault = keyframe_data(&app, id);
            let after: HashSet<u64> = before_fault
                .iter()
                .filter(|d| !d.discarded && number.get(&d.id).is_some_and(|n| *n > last_end))
                .map(|d| d.id)
                .collect();
            let before: HashSet<u64> = before_fault
                .iter()
                .filter(|d| !d.discarded && !after.contains(&d.id))
                .map(|d| d.id)
                .collect();
            let (wrong_side, right_side) = if after.len() <= before.len() {
                (after, before)
            } else {
                (before, after)
            };
            let fault = if deg > 0.0 {
                let r = Quat::from_rotation_z(deg.to_radians());
                Transform::from_rotation_translation(r, centre - r * centre)
            } else {
                Transform::from_rotation_translation(Quat::IDENTITY, Vec3::X * mm)
            };
            rework_frames(&mut app, id, &|d| {
                if wrong_side.contains(&d.id) {
                    d.pose = compose(&fault, &d.pose);
                }
            });
            let data = keyframe_data(&app, id);
            let truth: Vec<Transform> = data
                .iter()
                .map(|d| MockDevice::scan_truth(&config, &motion, number[&d.id]))
                .collect();
            run_check(&mut app, id);
            let o = &proposal(&app).outcome;
            let r = &o.report;
            // Kept frames after the check, and the best rigid fit of their new poses onto the
            // truth: no side is the fixed reference.
            let kept_after: Vec<usize> = (0..data.len())
                .filter(|&i| !data[i].discarded && !r.set_aside[i])
                .collect();
            let mut pairs: Vec<(Vec3, Vec3)> = Vec::new();
            for &i in &kept_after {
                for m in marks {
                    pairs.push((
                        r.poses[i].transform_point3(m),
                        truth[i].transform_point3(m),
                    ));
                }
            }
            let fit = scancraft_align::fit_pairs(&pairs)
                .expect("enough pairs to fit")
                .transform;
            let residual = |i: usize| -> (f32, f32) {
                let got = compose(&fit, &r.poses[i]);
                let mm = marks
                    .iter()
                    .map(|m| got.transform_point3(*m).distance(truth[i].transform_point3(*m)))
                    .fold(0.0f32, f32::max);
                let deg = scancraft_align::rotation_angle(got.rotation, truth[i].rotation)
                    .to_degrees();
                (mm, deg)
            };
            let right = |i: usize| {
                let (mm, deg) = residual(i);
                mm <= 5.0 && deg <= 1.0
            };
            let set_aside = r.set_aside.iter().filter(|a| **a).count();
            let aside_of = |side: &HashSet<u64>| {
                data.iter()
                    .enumerate()
                    .filter(|(i, d)| side.contains(&d.id) && r.set_aside[*i])
                    .count()
            };
            let cut = aside_of(&wrong_side) == wrong_side.len()
                || aside_of(&right_side) == right_side.len();
            let smaller = wrong_side.len().min(right_side.len());
            // Frames set aside beyond the smaller side, and the good frames among them (the wrong
            // side is the smaller one here, so both count the same loss).
            let right_lost = set_aside.saturating_sub(smaller);
            let good_lost = aside_of(&right_side);
            right_lost_total += right_lost;
            good_lost_total += good_lost;
            let repaired = !cut && kept_after.iter().all(|&i| right(i));
            let wrong_left = kept_after
                .iter()
                .filter(|&&i| wrong_side.contains(&data[i].id) && !right(i))
                .count();
            let found = cut || repaired;
            let c = found_cases.entry(variant.to_string()).or_insert((0, 0));
            c.0 += usize::from(found);
            c.1 += 1;
            if !found {
                missed_cases.push(format!("{gaps:?} {variant}"));
            }
            println!(
                "COUNTER gaps {gaps:?} {variant}: {} ({}), set aside {set_aside} of {} (wrong {}/right {}, smaller {smaller}), right lost {right_lost} (good {good_lost}), wrong left {wrong_left}: {}",
                if found { "found" } else { "MISSED" },
                if cut { "cut" } else if repaired { "repaired" } else { "unresolved" },
                data.len(),
                aside_of(&wrong_side),
                aside_of(&right_side),
                r.summary()
            );
            app.close_check_pass();
        }
    }
    println!(
        "counter-cases found / cases, right frames lost {right_lost_total} (good {good_lost_total}):"
    );
    for (variant, (found, cases)) in &found_cases {
        println!("  {variant:<8} {found} / {cases}");
    }
    println!("missed: {missed_cases:?}");
    // No good frame may be set aside, on either count. The found counts pin today's rule as a
    // floor, not a ceiling: at a view difference where the pass's own right pairs fit as poorly as
    // the wrong side does (the turn-12 cases across a long gap), fit alone says nothing and the
    // side is left not checked rather than cut on a pass-wide bar — the bar that set good sides
    // aside. See the report's gap section.
    assert_eq!(good_lost_total, 0, "good frames set aside: {missed_cases:?}");
    assert_eq!(right_lost_total, 0, "right frames lost: {missed_cases:?}");
    for (variant, floor) in [
        ("turn 3", 4),
        ("turn 6", 4),
        ("turn 12", 1),
        ("shift 5", 6),
        ("shift 15", 5),
    ] {
        let (found, cases) = found_cases[variant];
        assert_eq!(cases, 6, "{variant}");
        assert!(found >= floor, "{variant}: found {found} of {cases}, floor {floor}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_pass_that_cannot_be_judged_says_so() {
    let dir = temp_dir("check-unjudged");
    let (mut app, _motion, id) = pass_app(&dir, false);
    // Few frames that share too little shape: every fifth frame kept, each turned its own way,
    // so no part of the scan fits together enough to judge. (The button still opens: fourteen
    // kept frames pass the cheap refusal; the check itself refuses with its reason.)
    let data = keyframe_data(&app, id);
    let pos: HashMap<u64, usize> = data.iter().enumerate().map(|(i, d)| (d.id, i)).collect();
    rework_frames(&mut app, id, &|d| {
        let i = pos.get(&d.id).copied().unwrap_or(0);
        d.discarded = i % 5 != 0;
        if i % 5 == 0 {
            let deg = ((i * 53) % 360) as f32;
            d.pose = compose(
                &Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO),
                &d.pose,
            );
        }
    });
    let before = state(&app);
    run_check(&mut app, id);
    {
        let prop = proposal(&app);
        assert!(!prop.outcome.changed(), "nothing is changed: {}", prop.outcome.report.summary());
        assert!(!prop.outcome.report.found_good(), "never called good");
        assert!(!prop.outcome.report.judged(), "it could not be judged: {}", prop.outcome.report.summary());
        assert!(!prop.outcome.report.partly_judged(), "not partly judged either: it was refused");
    }
    let card = card_texts(&mut app);
    println!("the card with an unjudgeable pass: {card}");
    assert!(card.contains("could not be judged"), "{card}");
    assert!(!card.contains("found good"), "{card}");
    assert!(!card.contains("Use the Result"), "no decision for an unchanged answer: {card}");
    assert_eq!(state(&app), before, "the pass is bit for bit as it was");
}

#[test]
fn a_partly_judged_pass_says_so_and_not_good() {
    let dir = temp_dir("check-partly");
    let (mut app, _motion, id) = pass_app(&dir, false);
    let n = keyframe_data(&app, id).len();
    // Half the pass turned round the upright axis: the turned frames fit their own neighbours
    // but could not be checked against the rest, so the pass was only partly judged.
    turn_frames(&mut app, id, n / 2..n, 180.0, false);
    let before = state(&app);
    run_check(&mut app, id);
    {
        let prop = proposal(&app);
        let r = &prop.outcome.report;
        assert!(!prop.outcome.changed(), "nothing is changed: {}", r.summary());
        assert!(r.judged(), "part of the pass was judged: {}", r.summary());
        assert!(!r.found_good(), "never called good: {}", r.summary());
        assert!(r.partly_judged(), "and says it was only partly judged: {}", r.summary());
        assert!(prop.outcome.not_checked > 0, "frames left unchecked: {}", r.summary());
    }
    let card = card_texts(&mut app);
    println!("the card with a partly judged pass: {card}");
    assert!(card.contains("only partly checked"), "{card}");
    assert!(!card.contains("found good"), "{card}");
    assert!(!card.contains("could not be judged"), "it was judged in part: {card}");
    assert_eq!(state(&app), before, "the pass is bit for bit as it was");
}

#[test]
fn reject_and_cancel_leave_the_pass_bit_for_bit() {
    let dir = temp_dir("check-reject");
    let (mut app, _motion, id) = pass_app(&dir, false);
    let n = keyframe_data(&app, id).len();
    turn_frames(&mut app, id, n * 2 / 3..n, 6.0, false);
    let before = state(&app);
    let before_data = keyframe_data(&app, id);

    // Reject: the waiting result is dropped, nothing changes.
    run_check(&mut app, id);
    assert!(proposal(&app).outcome.changed());
    assert!(app.check_pass_waits());
    app.reject_check();
    assert!(app.check_pass.is_none());
    assert!(!app.check_pass_waits());
    assert_eq!(state(&app), before, "reject leaves the pass bit for bit");
    assert_eq!(keyframe_data(&app, id), before_data);
    assert!(pass(&app, id).meta.pass_checked.is_none());
    assert!(app.status.contains("as it was"), "{}", app.status);

    // Cancel: asked to stop while it runs; whether the stop lands or the run finishes first,
    // the pass is untouched (a finished result only waits).
    app.open_check_pass(id);
    app.run_check_pass();
    app.cancel_check_pass();
    wait_for_jobs(&mut app, JOB);
    assert_eq!(state(&app), before, "cancel leaves the pass bit for bit");
    assert_eq!(keyframe_data(&app, id), before_data);
    if app.check_pass.as_ref().is_some_and(|c| c.proposal.is_some()) {
        app.reject_check();
    }
    assert_eq!(state(&app), before);

    // The library's cancel path, deterministically: a pre-cancelled run gives no result.
    let (tracker, config) = {
        let p = pass(&app, id);
        (
            p.tracker.clone(),
            crate::project::tracker_config(&p.meta.scan_config, p.meta.device.as_ref(), p.meta.dense_marker_fusion, p.meta.one_layer_fusion),
        )
    };
    let input = RunInput {
        motion: None,
        id,
        tracker,
        rows: Vec::new(),
        config,
        pictures: Vec::new(),
    };
    let progress = Progress::default();
    progress.cancel.store(true, std::sync::atomic::Ordering::Relaxed);
    assert!(check::run(input, &progress).is_err(), "a cancelled run gives no result");
    assert_eq!(state(&app), before);
}

#[test]
fn a_waiting_result_blocks_what_track_agains_blocks() {
    let dir = temp_dir("check-waits");
    let (mut app, _motion, id) = pass_app(&dir, false);
    let n = keyframe_data(&app, id).len();
    turn_frames(&mut app, id, n * 2 / 3..n, 6.0, false);
    run_check(&mut app, id);
    assert!(proposal(&app).outcome.changed());
    assert!(app.check_pass_waits() && app.result_waits());
    // The same blocks as Track Again's waiting result, with the check's own words.
    assert!(!app.can_edit());
    assert_eq!(app.edit_blocked(), Some(CHECK_PASS_FIRST));
    assert_eq!(app.tool_blocked(Tool::Crop), Some(CHECK_PASS_FIRST));
    assert_eq!(app.proposal_blocks(), Some(CHECK_PASS_FIRST));
    assert_eq!(app.continue_refusal(id).as_deref(), Some(CHECK_PASS_FIRST));
    assert!(!app.can_edit_frames());
    // No capture starts over it.
    app.setup_seen = true;
    app.start_scan();
    assert_eq!(app.capture, Capture::Idle, "a capture started over a waiting result");
    // The close question names it.
    let (question, _) = app.close_question();
    assert!(question.contains("Check Pass"), "{question}");
    // And Track Again refuses over it too.
    assert_eq!(app.track_again_refusal(id).as_deref(), Some(CHECK_PASS_FIRST));
    // Deciding it unblocks everything.
    app.reject_check();
    assert!(app.can_edit(), "{}", app.status);
    assert_eq!(app.edit_blocked(), None);
}

#[test]
fn opening_a_tool_drops_an_idle_check_card_but_never_a_run_or_a_waiting_result() {
    let dir = temp_dir("check-tool-card");
    let (mut app, _motion, id) = pass_app(&dir, false);

    // The open card alone hides the tool opened next: properties() draws it before the tool's
    // own card. An idle card (nothing run, nothing answered) closes instead.
    app.open_check_pass(id);
    assert!(app.check_pass.is_some(), "{}", app.status);
    app.open_tool(Tool::Outliers);
    assert_eq!(app.tool, Some(Tool::Outliers));
    assert!(
        app.check_pass.is_none(),
        "an idle check card must not hide the tool opened next: {}",
        app.status
    );

    // A finished answer that waits for a decision is never dropped.
    let n = keyframe_data(&app, id).len();
    turn_frames(&mut app, id, n * 2 / 3..n, 6.0, false);
    run_check(&mut app, id);
    assert!(app.check_pass_waits());
    app.open_tool(Tool::Outliers);
    assert!(
        app.check_pass.is_some() && app.check_pass_waits(),
        "a waiting result stays when a tool opens: {}",
        app.status
    );
    app.reject_check();
    assert!(app.check_pass.is_none());

    // A running check is never dropped either.
    app.open_check_pass(id);
    app.run_check_pass();
    assert!(app.check_pass.as_ref().is_some_and(|c| c.run.is_some()), "{}", app.status);
    app.open_tool(Tool::Outliers);
    assert!(
        app.check_pass.as_ref().is_some_and(|c| c.run.is_some()),
        "a running check stays when a tool opens"
    );
    app.cancel_check_pass();
    wait_for_jobs(&mut app, JOB);
    if app.check_pass.is_some() {
        app.reject_check();
    }

    // Save is a file tool, drawn over the card: the card and its answer survive it.
    app.open_check_pass(id);
    assert!(app.check_pass.is_some(), "{}", app.status);
    app.open_tool(Tool::SaveProject);
    assert!(app.check_pass.is_some(), "Save keeps the check card: {}", app.status);
    app.close_tool();
}

#[test]
fn undo_closes_the_check_card_with_its_answer() {
    let dir = temp_dir("check-undo-card");
    let (mut app, _motion, id) = pass_app(&dir, false);
    // A good pass: the answer is read, it waits for nothing, so Undo can move.
    run_check(&mut app, id);
    assert!(app.check_pass.is_some() && !app.check_pass_waits(), "{}", app.status);
    assert!(app.can_edit(), "{}", app.status);
    // An undoable step that does not touch the frames.
    app.rename_pass(id, "Renamed");
    app.undo();
    assert!(app.status.contains("Undid"), "the undo happened: {}", app.status);
    assert!(app.check_pass.is_none(), "undo closes the check card and its answer: {}", app.status);
}

#[test]
fn a_waiting_check_result_blocks_align_and_scale() {
    let dir = temp_dir("check-blocks-align-scale");
    let (mut app, _motion, id) = pass_app(&dir, false);
    // An imported pass to scale (only an imported pass can be scaled).
    let points: Vec<scancraft_core::Point3D> = (0..300).map(|i| scancraft_core::Point3D::new([i as f32, (i % 7) as f32, 0.0])).collect();
    add_fixed_pass(&mut app, 90, points, Transform::default());
    let n = keyframe_data(&app, id).len();
    turn_frames(&mut app, id, n * 2 / 3..n, 6.0, false);
    run_check(&mut app, id);
    assert!(app.check_pass_waits());
    // While the result waits, both name the decision.
    assert_eq!(app.align_blocked(Some(90)).as_deref(), Some(CHECK_PASS_FIRST), "{}", app.status);
    assert_eq!(app.scale_blocked(Some(90)).as_deref(), Some(CHECK_PASS_FIRST), "{}", app.status);
    // After the decision both are free again.
    app.reject_check();
    assert_ne!(app.align_blocked(Some(90)).as_deref(), Some(CHECK_PASS_FIRST), "align is free after the decision: {}", app.status);
    assert_ne!(app.scale_blocked(Some(90)).as_deref(), Some(CHECK_PASS_FIRST), "scale is free after the decision: {}", app.status);
}

#[test]
fn colour_pictures_move_with_their_frames() {
    let dir = temp_dir("check-colour");
    let (mut app, _motion, id) = pass_app(&dir, true);
    let (orig_pics, orig_data) = {
        let p = pass(&app, id);
        assert!(!p.rgb_keyframes.is_empty(), "the pass has colour pictures");
        (p.rgb_keyframes.clone(), keyframe_data(&app, id))
    };
    let n = orig_data.len();
    // A live scan that tracked the last third wrong: the frames and their pictures both stand
    // at the wrong place, as the tracker placed them.
    turn_frames(&mut app, id, n * 2 / 3..n, 6.0, false);
    let turned_data = keyframe_data(&app, id);
    let turned_pics = pass(&app, id).rgb_keyframes.clone();
    run_check(&mut app, id);
    assert!(proposal(&app).outcome.changed(), "{}", app.status);
    let text = card_texts(&mut app);
    assert!(text.contains("pictures"), "colour must run after shape repairs the group: {text}");
    app.use_check_result();
    let new_data = keyframe_data(&app, id);
    let turned_at: HashMap<u64, KeyframeData> = turned_data.into_iter().map(|d| (d.id, d)).collect();
    let new_at: HashMap<u64, KeyframeData> = new_data.into_iter().map(|d| (d.id, d)).collect();
    let orig_pic_at: HashMap<u64, scancraft_color::RgbKeyframe> =
        orig_pics.into_iter().map(|p| (p.id, p)).collect();
    let mut checked = 0;
    let mut moved_pics = 0;
    let mut back_mm = 0.0f32;
    let mut back_deg = 0.0f32;
    {
        let p = pass(&app, id);
        assert_eq!(p.rgb_keyframes.len(), turned_pics.len(), "no picture lost");
        for (before, after) in turned_pics.iter().zip(&p.rgb_keyframes) {
            assert_eq!(before.id, after.id);
            // Which stored frame this picture's depth frame became, from the log.
            let kf = p.meta.capture.as_ref().and_then(|c| {
                c.lock().ok().and_then(|log| {
                    log.rows
                        .iter()
                        .find(|r| r.frame == before.depth_frame_index)
                        .and_then(|r| r.keyframe)
                })
            });
            let Some(kf) = kf else { continue };
            let (Some(old), Some(new)) = (turned_at.get(&kf), new_at.get(&kf)) else {
                continue;
            };
            if old.pose == new.pose {
                assert_eq!(before.sensor_pose, after.sensor_pose, "an unmoved frame's picture stays");
                continue;
            }
            moved_pics += 1;
            // The picture moved by exactly its frame's pose change (turned -> repaired).
            let delta = compose(&new.pose, &old.pose.inverse());
            let want_sensor = compose(&delta, &before.sensor_pose);
            let mm = want_sensor.translation.distance(after.sensor_pose.translation);
            let deg = scancraft_align::rotation_angle(want_sensor.rotation, after.sensor_pose.rotation).to_degrees();
            assert!(mm < 0.01 && deg < 0.01, "the picture moved with its frame: {mm} mm {deg} deg");
            // The camera pose follows the sensor pose (the camera's fixed place on the scanner).
            let want_camera = after.camera.world_from_color(&after.sensor_pose);
            assert_eq!(
                want_camera.translation.to_array().map(f32::to_bits),
                after.camera_pose.translation.to_array().map(f32::to_bits),
                "the camera pose follows the sensor pose"
            );
            // A point of the frame's own surface projects to the same pixel before and after.
            if let Some(&(pt, _)) = old.points.first() {
                let pt = Vec3::from(pt);
                let world_before = old.pose.transform_point3(pt);
                let world_after = new.pose.transform_point3(pt);
                let px = |pose: &Transform, world: Vec3| {
                    after.camera.project_color(pose.inverse().transform_point3(world))
                };
                if let (Some(a), Some(b)) = (px(&before.camera_pose, world_before), px(&after.camera_pose, world_after)) {
                    assert!((a - b).length() < 0.1, "the point stays on its pixel: {a:?} vs {b:?}");
                    checked += 1;
                }
            }
            // Printed, not asserted (the repair's own accuracy sets this): the picture is back
            // near where the good pass had it.
            if let Some(op) = orig_pic_at.get(&before.id) {
                back_mm = back_mm.max(op.sensor_pose.translation.distance(after.sensor_pose.translation));
                back_deg = back_deg.max(
                    scancraft_align::rotation_angle(op.sensor_pose.rotation, after.sensor_pose.rotation)
                        .to_degrees(),
                );
            }
        }
    }
    assert!(moved_pics > 0, "some pictures belonged to moved frames");
    assert!(checked > 0, "at least one moved picture was checked pixel for pixel");
    println!(
        "{moved_pics} pictures moved with their frames; {checked} keep their points on the same pixels; back within {back_mm:.2} mm / {back_deg:.2} deg of the good pass's pictures"
    );
}

#[test]
fn every_refusal_has_its_text() {
    let dir = temp_dir("check-refusals");
    let (mut app, _motion, id) = pass_app(&dir, false);

    // The project is busy.
    app.busy = Some("another job".into());
    assert_eq!(app.check_pass_refusal(id).as_deref(), Some("Another operation is running"));
    app.busy = None;
    // A scan runs.
    app.capture = Capture::Running;
    assert_eq!(app.check_pass_refusal(id).as_deref(), Some("Stop the capture first"));
    app.capture = Capture::Idle;
    // An imported scan.
    {
        let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
        p.surface = Some(Arc::new(scancraft_core::PointCloud::new()));
    }
    assert_eq!(
        app.check_pass_refusal(id).as_deref(),
        Some("An imported scan has no stored frames to check")
    );
    {
        let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
        p.surface = None;
    }
    // No stored frames.
    let saved_keyframes = {
        let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
        std::mem::take(&mut p.keyframes)
    };
    assert_eq!(
        app.check_pass_refusal(id).as_deref(),
        Some("This pass has no stored frames to check")
    );
    {
        let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
        p.keyframes = saved_keyframes;
    }
    // Still being finished.
    app.pending_final.insert(id, HiddenForCapture::default());
    assert_eq!(
        app.check_pass_refusal(id).as_deref(),
        Some("The pass is still being finished: wait a moment")
    );
    app.pending_final.remove(&id);
    assert_eq!(app.check_pass_refusal(id), None, "the pass can be checked again");

    // The library's own refusals, asked through the app (the rules stay in the library):
    // frames placed by markers or laser lines.
    rework_frames(&mut app, id, &|d| d.keyframe = false);
    assert_eq!(
        app.check_pass_refusal(id).as_deref(),
        Some("This pass holds frames that were placed by markers or laser lines, and only passes placed by shape or colour can be checked.")
    );
    // Too few stored frames: all but five discarded.
    let keep: HashSet<u64> = keyframe_data(&app, id).iter().take(5).map(|d| d.id).collect();
    rework_frames(&mut app, id, &|d| {
        d.keyframe = true;
        d.discarded = !keep.contains(&d.id);
    });
    assert_eq!(
        app.check_pass_refusal(id).as_deref(),
        Some("The pass has too few stored frames to check them against each other.")
    );
    // Stored without the views the check needs.
    rework_frames(&mut app, id, &|d| {
        d.discarded = false;
        d.view = None;
    });
    assert_eq!(
        app.check_pass_refusal(id).as_deref(),
        Some("The pass was saved without the empty space its frames saw through, so contradictions cannot be found.")
    );
}

/// Review finding: Check Pass ignored `p.meta.unread`. A pass whose cleaned surface or colour
/// pictures could not be read on open must be refused like Track Again refuses it: the check
/// makes the pass's frames anew, and a save would put the old file back over the new result.
#[test]
fn check_pass_refuses_a_pass_with_a_part_that_could_not_be_read() {
    let dir = temp_dir("check-unread");
    let folder = dir.join("Bracket");
    let (mut app, motion, id) = pass_app(&dir, true);
    assert!(!pass(&app, id).rgb_keyframes.is_empty(), "need colour keyframes");
    // A cleaned surface and colour pictures saved, then made unread on disk.
    let stale_cleaned = scancraft_core::PointCloud::from_points(
        (0..5)
            .map(|i| scancraft_core::Point3D::new([10.0 + i as f32, 0.0, 0.0]).with_normal([0.0, 0.0, 1.0]))
            .collect(),
    );
    let n = keyframe_data(&app, id).len();
    turn_frames(&mut app, id, (n * 2 / 3)..n, 18.0, true);
    app.passes.iter_mut().find(|p| p.id == id).unwrap().edit = Some(Arc::new(stale_cleaned));
    app.save_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    assert!(!app.dirty(), "{}", app.status);
    release(&mut app);
    drop(app);

    let cleaned_file = folder.join(format!("pass-{id}/cleaned.ply"));
    std::fs::write(&cleaned_file, b"corrupt-temporary").unwrap();
    let rgb_dir = folder.join(format!("pass-{id}/rgb"));
    let manifest_path = rgb_dir.join("keyframes.json");
    let manifest: serde_json::Value = serde_json::from_slice(&std::fs::read(&manifest_path).unwrap()).unwrap();
    let last_entry = manifest.as_array().unwrap().last().unwrap().clone();
    std::fs::remove_file(rgb_dir.join(last_entry["jpeg_file"].as_str().unwrap())).unwrap();

    let mut app = recording_app_motion(&dir, motion);
    app.open_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    let p = pass(&app, id);
    assert!(p.edit.is_none(), "the unread cleaned surface is not loaded");
    assert!(p.meta.unread.iter().any(|u| u.part == crate::app::unread::Part::Cleaned));
    assert!(p.meta.unread.iter().any(|u| u.part == crate::app::unread::Part::Colour));
    assert!(p.track_again_unread().is_some(), "Track Again refuses");

    // Check Pass refuses too, with the reason and what to do.
    let why = app.check_pass_refusal(id).expect("Check Pass must refuse a part that could not be read");
    assert!(why.contains("could not be read") && why.contains("open the project again"), "{why}");
    app.open_check_pass(id);
    assert!(app.check_pass.is_none(), "the card does not open: {}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Review finding, second half: Use the Result must refuse when the state changed meanwhile —
/// here a part that could not be read appeared after the run started (an Undo to such a state
/// would bring it back). The waiting result is dropped and the pass stays untouched.
#[test]
fn use_check_result_refuses_when_an_unread_part_appeared_meanwhile() {
    let dir = temp_dir("check-unread-meanwhile");
    let (mut app, _motion, id) = pass_app(&dir, false);
    let n = keyframe_data(&app, id).len();
    turn_frames(&mut app, id, (n * 2 / 3)..n, 18.0, true);
    run_check(&mut app, id);
    assert!(app.check_pass_waits(), "{}", app.status);
    let before = state(&app);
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
    app.use_check_result();
    assert!(app.status.contains("could not be read"), "{}", app.status);
    assert_eq!(state(&app), before, "the pass is untouched");
    assert!(!app.check_pass_waits(), "the waiting result is dropped");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// Live colour projection finishes in the background. Compare the finished
// layer with the synchronously coloured layer loaded from the project.
fn wait_for_colour(app: &mut ScanCraftApp, id: u32) {
    let start = std::time::Instant::now();
    let layer = &mut app.passes.iter_mut().find(|p| p.id == id).unwrap().layer;
    while layer.pending_colour.is_some() {
        assert!(start.elapsed() < JOB);
        layer.poll_colour();
        std::thread::sleep(Duration::from_millis(10));
    }
}

fn colour_simulator(dir: &std::path::Path, motion: MockMotion) -> ScanCraftApp {
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    app.record_simulator = true;
    app.min_free_to_record = (200 << 20, 100 << 20);
    let device = MockDevice::new(scancraft_driver::DeviceTransport::Virtual {
        name: "simulated_scanner_0".into(),
    })
    .with_motion(motion)
    .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes());
    simulator_device(&mut app, device);
    app
}

/// `capture_pass` with a longer limit, for a pass of several hundred frames.
fn capture_long(app: &mut ScanCraftApp, config: ScanConfig, frames: usize) -> u32 {
    app.scan_config.turntable_mode = config.turntable_mode;
    app.scan_config.tracking = config.tracking;
    app.scan_config.color_texture = config.color_texture;
    let pace = MockPace::start(app);
    app.start_scan();
    pump(app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(app, Duration::from_secs(600), "frames to be tracked", &|a| {
        let done = logged(a, id);
        let left = frames.saturating_sub(done);
        if let Some(pace) = &pace {
            pace.go_on(done, left);
        }
        left == 0
    });
    app.stop_scan();
    pump(app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
    drop(pace);
    settle_capture(app, id);
    id
}

/// A turntable pass whose last quarter was tracked 6 degrees wrong. The rest of the pass was
/// right all along, so its pictures cannot come closer; that must not refuse the repair.
///
/// The pass is long because each stretch needs three distant pairs (returns, so more than one
/// turn) and three near pairs that the drift fit did not use (so pictures close together).
#[test]
fn check_repairs_the_turned_last_quarter_of_a_turntable_pass() {
    repairs_the_turned_last_quarter("check-turntable-quarter", 640);
}

/// Too short for any return: no picture pair is distant. The shape proof then stands unless the
/// pictures or the shape's own warnings speak against it.
#[test]
fn check_repairs_the_turned_last_quarter_of_a_short_turntable_pass() {
    repairs_the_turned_last_quarter("check-turntable-short", 250);
}

fn repairs_the_turned_last_quarter(name: &str, frames: usize) {
    let dir = temp_dir(name);
    let motion = MockMotion {
        turntable_step_rad: 1.2f32.to_radians(),
        period_ms: 40,
        ..Default::default()
    };
    let mut app = recording_app_motion(&dir, motion);
    let config = plain(TrackingMode::Feature, TurntableMode::TurntableContinuous, true);
    let id = capture_long(&mut app, config, frames);
    wait_for_colour(&mut app, id);
    let all: HashSet<u64> = keyframe_data(&app, id).iter().map(|d| d.id).collect();
    let count = all.len();
    let turned: HashSet<u64> = turn_frames(&mut app, id, count * 3 / 4..count, 6.0, false)
        .into_iter()
        .collect();
    let good: HashSet<u64> = all.difference(&turned).copied().collect();
    let before = pose_errors(&app, id, &motion, &good);
    let (good_before, turned_before) = (worst(&before, &good), worst(&before, &turned));
    assert!(turned_before.0 > 5.0, "the fault is not in: {turned_before:?}");
    run_check(&mut app, id);
    let summary = proposal(&app).outcome.report.summary();
    let pictures = pass(&app, id).rgb_keyframes.len();
    assert!(
        proposal(&app).outcome.changed(),
        "{count} frames, {pictures} pictures: {summary}"
    );
    app.use_check_result();
    let after = pose_errors(&app, id, &motion, &good);
    let (good_after, turned_after) = (worst(&after, &good), worst(&after, &turned));
    println!(
        "{count} frames, {pictures} pictures, {} turned: turned {turned_before:?} -> {turned_after:?}, \
         good {good_before:?} -> {good_after:?}; {summary}",
        turned.len()
    );
    assert!(turned_after.0 < 1.0, "turned frames {turned_after:?}; {summary}");
    assert!(
        good_after.0 <= good_before.0,
        "good frames {good_before:?} -> {good_after:?}; {summary}"
    );
    release(&mut app);
}

#[test]
fn colour_return_can_correct_a_pass_that_shape_cannot_judge() {
    use scancraft_driver::mock::{MockPart, MockShape};
    let dir = temp_dir("colour-return");
    let motion = MockMotion {
        orbit_step_rad: 3.0f32.to_radians(),
        period_ms: 60,
        hand_turn: Some((u64::MAX, u64::MAX)),
        smooth_textured_vase: true,
        vase_offset_mm: [0., 0.],
        spin_cue_only_on_object: true,
        texture_cell_mm: 12.,
        texture_contrast: 0.12,
        depth_noise_mm: 0.3,
        camera_distance_mm: Some(260.),
        part: MockPart {
            shape: MockShape::Cylinder,
            desk_print: 0.5,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut app = colour_simulator(&dir, motion);
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Color, TurntableMode::HandheldFreeform, true),
        155,
    );
    assert!(app.check_pass.is_none());
    // Older passes may have no stored free-space views. Shape then refuses.
    assert!(pass(&app, id).meta.pass_checked.is_none());
    rework_frames(&mut app, id, &|f| f.view = None);
    wait_for_colour(&mut app, id);
    let before = state(&app);
    run_check(&mut app, id);
    assert_eq!(before, state(&app));
    let text = card_texts(&mut app);
    assert!(text.contains("Shape alone gave no correction"), "{text}");
    assert!(proposal(&app).outcome.changed(), "{text}");
    assert!(text.contains("came back"), "{text}");
    app.reject_check();
    assert_eq!(before, state(&app));
    run_check(&mut app, id);
    let expected = proposal(&app).outcome.pictures.clone();
    assert!(expected
        .iter()
        .zip(&pass(&app, id).rgb_keyframes)
        .any(|(a, b)| a.sensor_pose != b.sensor_pose));
    let old_points = layer_points(&app, id);
    app.use_check_result();
    wait_for_colour(&mut app, id);
    assert!(pass(&app, id)
        .layer
        .cloud
        .points
        .iter()
        .zip(&old_points)
        .any(|(a, b)| a.position != b.position));
    for (a, b) in expected.iter().zip(&pass(&app, id).rgb_keyframes) {
        assert_eq!(a.sensor_pose, b.sensor_pose);
        assert_eq!(b.camera_pose, b.camera.world_from_color(&b.sensor_pose));
    }
    assert_eq!(app.history.undo_label(), Some("Check Pass"));
    assert_ne!(before, state(&app));
    let accepted = state(&app);
    let poses = |app: &ScanCraftApp| {
        keyframe_data(app, id)
            .into_iter()
            .map(|k| k.pose)
            .collect::<Vec<_>>()
    };
    let accepted_poses = poses(&app);
    app.undo();
    assert_eq!(before, state(&app));
    app.redo();
    assert_eq!(accepted, state(&app));

    for name in ["Checked", "Checked.scancraftz"] {
        let path = dir.join(name);
        app.save_project(path.clone());
        wait_for_jobs(&mut app, JOB);
        assert!(!app.dirty(), "{}", app.status);
        release(&mut app);
        drop(app);
        app = colour_simulator(&dir, motion);
        app.open_project(path);
        wait_for_jobs(&mut app, JOB);
        assert_eq!(accepted_poses, poses(&app));
        let p = pass(&app, id);
        assert!(p
            .meta
            .pass_checked
            .as_ref()
            .unwrap()
            .words()
            .contains("came back"));
        assert_eq!(expected.len(), p.rgb_keyframes.len());
        for (a, b) in expected.iter().zip(&p.rgb_keyframes) {
            assert_eq!(a.sensor_pose, b.sensor_pose);
            assert_eq!(a.camera_pose, b.camera_pose);
        }
        assert_eq!(accepted, state(&app));
    }
    let rows = logged(&app, id);
    continue_pass(&mut app, id, 20);
    assert!(logged(&app, id) >= rows + 20);
    assert!(pass(&app, id).rgb_keyframes.len() >= expected.len());
    app.open_track_again(id);
    assert!(app.track_again.is_some(), "{}", app.status);
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    assert!(app.track_again_waits(), "{}", app.status);
    app.reject_tracked();
    release(&mut app);
}

#[test]
fn colour_return_explains_a_short_pass_without_changing_it() {
    let dir = temp_dir("colour-return-short");
    let (mut app, _, id) = pass_app(&dir, true);
    wait_for_colour(&mut app, id);
    let before = state(&app);
    run_check(&mut app, id);
    let text = card_texts(&mut app);
    assert!(
        text.contains("did not return to the same side")
            || text.contains("Too few usable colour pictures"),
        "{text}"
    );
    assert_eq!(before, state(&app));
    release(&mut app);
}

// ------------------------------------------------------------------ review 2026-12-30, the
// colour step on a pass Track Again made (findings 1 and 2) and the card's words (finding 3)

/// The motion of `colour_return_can_correct_a_pass_that_shape_cannot_judge`: an orbit that
/// comes back to the same side, on a smooth vase the shape check cannot judge.
fn colour_return_motion() -> MockMotion {
    use scancraft_driver::mock::{MockPart, MockShape};
    MockMotion {
        orbit_step_rad: 3.0f32.to_radians(),
        period_ms: 60,
        hand_turn: Some((u64::MAX, u64::MAX)),
        smooth_textured_vase: true,
        vase_offset_mm: [0., 0.],
        spin_cue_only_on_object: true,
        texture_cell_mm: 12.,
        texture_contrast: 0.12,
        depth_noise_mm: 0.3,
        camera_distance_mm: Some(260.),
        part: MockPart {
            shape: MockShape::Cylinder,
            desk_print: 0.5,
            ..Default::default()
        },
        ..Default::default()
    }
}

/// A colour pass Track Again replaced, with the shape check made to refuse (no stored
/// free-space views). Returns the app and the pass.
fn tracked_again_colour_pass(dir: &std::path::Path, motion: MockMotion) -> (ScanCraftApp, u32) {
    let mut app = colour_simulator(dir, motion);
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Color, TurntableMode::HandheldFreeform, true),
        155,
    );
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
    rework_frames(&mut app, id, &|f| f.view = None);
    wait_for_colour(&mut app, id);
    (app, id)
}

/// The middle of the pass's fused points, for turns about it.
fn points_centre(app: &ScanCraftApp, id: u32) -> Vec3 {
    let t = pass(app, id).tracker.lock().unwrap();
    let pts = t.fused_points();
    let m = (pts.len() as f32).max(1.0);
    pts.iter().fold(Vec3::ZERO, |a, p| a + Vec3::from_slice(&p.position)) / m
}

/// Turns every stored frame by a ramp: frame i by total_deg * i / (n - 1) about the upright
/// axis through the middle of the pass's points, and each colour picture by its nearest stored
/// frame's angle (device time) — a real tracking drift moves pictures and frames together.
fn ramp_drift(app: &mut ScanCraftApp, id: u32, total_deg: f32) {
    let data = keyframe_data(app, id);
    let n = data.len();
    let centre = points_centre(app, id);
    let angle_of: HashMap<u64, f32> = data
        .iter()
        .enumerate()
        .map(|(i, d)| (d.id, total_deg * i as f32 / (n - 1) as f32))
        .collect();
    rework_frames(app, id, &|d| {
        if let Some(&a) = angle_of.get(&d.id) {
            let r = Quat::from_rotation_z(a.to_radians());
            let turn = Transform::from_rotation_translation(r, centre - r * centre);
            d.pose = compose(&turn, &d.pose);
        }
    });
    let ta = pass(app, id).meta.tracked_again.clone().unwrap();
    let mut times: Vec<(u64, f32)> = ta
        .row_frames
        .iter()
        .filter_map(|&(_, ms, kf)| angle_of.get(&kf).map(|&a| (ms, a)))
        .collect();
    times.sort_by_key(|&(ms, _)| ms);
    let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
    for pic in p.rgb_keyframes.iter_mut() {
        let mut best: Option<(u64, f32)> = None;
        for &(ms, a) in &times {
            let d = ms.abs_diff(pic.timestamp_ms);
            if best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, a));
            }
        }
        if let Some((_, a)) = best {
            let r = Quat::from_rotation_z(a.to_radians());
            let turn = Transform::from_rotation_translation(r, centre - r * centre);
            pic.sensor_pose = compose(&turn, &pic.sensor_pose);
            pic.camera_pose = pic.camera.world_from_color(&pic.sensor_pose);
        }
    }
}

/// The poses of the stored frames, by id.
fn poses_by_id(app: &ScanCraftApp, id: u32) -> HashMap<u64, Transform> {
    keyframe_data(app, id).into_iter().map(|d| (d.id, d.pose)).collect()
}

/// How far each stored frame turned between two pose maps, sorted.
fn turn_residuals(before: &HashMap<u64, Transform>, after: &HashMap<u64, Transform>) -> Vec<f32> {
    let mut v: Vec<f32> = before
        .iter()
        .map(|(fid, p)| scancraft_align::rotation_angle(p.rotation, after[fid].rotation).to_degrees())
        .collect();
    v.sort_by(f32::total_cmp);
    v
}

/// Review finding 1: a pass Track Again made keeps the live log, but its frames and pictures
/// are the new run's, numbered by that run — on a real scanner the two frame counts differ by
/// tens of frames, and matching a picture to a row by frame number paired it with a frame tens
/// of frames away. The check now matches by device time, which live and replay share. Here a
/// smooth drift is injected (frames and pictures together, as real tracking drift moves both)
/// and the pictures' frame numbers are raised by 17, mimicking a replay that numbered its
/// frames differently from the live log. Honest limit: this test passes on the old code too —
/// the simulator's smooth cylinder is rotationally symmetric, so a picture paired with the
/// wrong frame still sees a consistent surface, and the old code's time fallback rescues the
/// rest. It pins the time-pairing path against regressions; the wrong-number harm itself needs
/// a real, asymmetric recording (see the report).
#[test]
fn colour_step_on_a_tracked_again_pass_matches_pictures_by_time() {
    let dir = temp_dir("check-ta-colour-time");
    let (mut app, id) = tracked_again_colour_pass(&dir, colour_return_motion());
    let pre_drift = poses_by_id(&app, id);
    ramp_drift(&mut app, id, 6.0);
    wait_for_colour(&mut app, id);
    {
        // The replay numbered its frames 17 higher than the live log the pass keeps, as on a
        // real scanner where the live and the replayed counts differ by tens of frames.
        let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
        for pic in p.rgb_keyframes.iter_mut() {
            pic.depth_frame_index += 17;
        }
    }
    run_check(&mut app, id);
    let r = proposal(&app).outcome.returns.expect("the colour step ran");
    assert!(
        matches!(r.outcome, scancraft_refine::Outcome::Corrected),
        "the colour step confirmed and repaired the drift: {r:?}"
    );
    assert!(r.after < r.before, "the return gap closed: {} -> {}", r.before, r.after);
    app.use_check_result();
    let after = poses_by_id(&app, id);
    let residuals = turn_residuals(&pre_drift, &after);
    let median = residuals[residuals.len() / 2];
    println!(
        "residuals against the pre-drift poses: median {median} deg, max {:.3} deg",
        residuals[residuals.len() - 1]
    );
    assert!(
        median <= 1.0,
        "the correction undid the injected drift (median residual {median} deg)"
    );
    release(&mut app);
}

/// Review finding 2: a stored frame the live scan skipped has no row in the log the pass
/// keeps, and the old fallback named it (session 0, its own id, time 0), so the colour
/// correction gave it about the first view's correction — nothing — while its neighbours moved.
/// The new run's map names every stored frame by (session, device time), so the correction
/// reaches them all. Here the log rows of ten frames inside the drifted last third are deleted;
/// on the old code those frames stayed drifted while their neighbours were corrected.
#[test]
fn colour_step_on_a_tracked_again_pass_reaches_frames_the_log_does_not_name() {
    let dir = temp_dir("check-ta-colour-rows");
    let (mut app, id) = tracked_again_colour_pass(&dir, colour_return_motion());
    let pre_drift = poses_by_id(&app, id);
    ramp_drift(&mut app, id, 6.0);
    wait_for_colour(&mut app, id);
    let data = keyframe_data(&app, id);
    let n = data.len();
    let dropped: HashSet<u64> = data[n * 2 / 3 + 2..n * 2 / 3 + 12].iter().map(|d| d.id).collect();
    let ta = pass(&app, id).meta.tracked_again.clone().unwrap();
    let dropped_keys: HashSet<(u32, u64)> = ta
        .row_frames
        .iter()
        .filter(|(_, _, kf)| dropped.contains(kf))
        .map(|&(s, ms, _)| (s, ms))
        .collect();
    assert_eq!(
        dropped_keys.len(),
        dropped.len(),
        "the run's map names the dropped frames"
    );
    {
        let c = pass(&app, id).meta.capture.clone().unwrap();
        let mut log = c.lock().unwrap();
        let before = log.rows.len();
        log.rows.retain(|r| !dropped_keys.contains(&(r.segment, r.device_ms)));
        assert!(log.rows.len() < before, "rows were deleted");
    }
    run_check(&mut app, id);
    let r = proposal(&app).outcome.returns.expect("the colour step ran");
    assert!(
        matches!(r.outcome, scancraft_refine::Outcome::Corrected),
        "the colour step confirmed and repaired the drift: {r:?}"
    );
    app.use_check_result();
    let after = poses_by_id(&app, id);
    let residuals = turn_residuals(&pre_drift, &after);
    let median = residuals[residuals.len() / 2];
    println!(
        "residuals against the pre-drift poses: median {median} deg, max {:.3} deg",
        residuals[residuals.len() - 1]
    );
    assert!(
        median <= 1.0,
        "the correction undid the injected drift overall (median residual {median} deg)"
    );
    for fid in &dropped {
        let deg =
            scancraft_align::rotation_angle(pre_drift[fid].rotation, after[fid].rotation).to_degrees();
        assert!(
            deg <= 2.0,
            "the frame {fid} the log does not name was corrected too (residual {deg} deg)"
        );
    }
    release(&mut app);
}

/// Review finding 3: when the colour step corrected, the card said only "Shape alone gave no
/// correction" and never named the reason shape could not judge — the pass was saved without
/// the free-space views, and the colour step does not judge that either. The card now paints
/// the reason next to the line.
#[test]
fn card_shows_the_shape_refusal_reason_when_colour_corrected() {
    let dir = temp_dir("check-card-reason");
    let mut app = colour_simulator(&dir, colour_return_motion());
    let id = capture_pass(
        &mut app,
        plain(TrackingMode::Color, TurntableMode::HandheldFreeform, true),
        155,
    );
    rework_frames(&mut app, id, &|f| f.view = None);
    wait_for_colour(&mut app, id);
    run_check(&mut app, id);
    let o = &proposal(&app).outcome;
    assert!(
        matches!(o.report.decision, scancraft_refine::Decision::Unchanged(_)),
        "shape refused: {:?}",
        o.report.decision
    );
    assert!(
        o.return_gap().is_some(),
        "the colour step corrected: {:?}",
        o.returns
    );
    let text = card_texts(&mut app);
    assert!(text.contains("Shape alone gave no correction"), "{text}");
    assert!(
        text.contains("saved without the empty space"),
        "the card names why shape could not judge: {text}"
    );
    release(&mut app);
}


/// The picture search's views are of the pass's frames: a checked pass holds the same frames and
/// keeps them, at the frames' new places, through Undo too.
#[test]
fn a_checked_pass_keeps_the_picture_search_views() {
    let dir = temp_dir("check-views");
    let (mut app, _motion, id) = pass_app(&dir, false);
    let n = keyframe_data(&app, id).len();
    turn_frames(&mut app, id, n * 2 / 3..n, 6.0, true);
    let frames: Vec<u64> = {
        let mut t = pass(&app, id).tracker.lock().unwrap();
        let ids: Vec<u64> = t.keyframes().iter().map(|k| k.id).collect();
        let frames = vec![ids[0], ids[n - 1]];
        for &frame in &frames {
            t.add_picture_view(scancraft_slam::PictureView { frame, ..Default::default() }).unwrap();
        }
        frames
    };
    let views = |app: &ScanCraftApp| -> Vec<u64> { pass(app, id).tracker.lock().unwrap().picture_views().iter().map(|v| v.frame).collect() };
    run_check(&mut app, id);
    assert!(proposal(&app).outcome.changed(), "{}", app.status);
    app.use_check_result();
    assert_eq!(views(&app), frames);
    app.undo();
    wait_for_jobs(&mut app, JOB);
    assert_eq!(views(&app), frames);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}
