//! A truth mask source and a headless simulator runner for the live AI mask (tests and
//! benchmarks only; nothing here is offered in the interface).
//!
//! SAM 2.1 needs a GPU and 100+ ms per frame, so measurements of what the mask does to tracking
//! cannot run many times on the pool. [`TruthBackend`] stands in for it behind the same
//! [`LiveBackend`] the real model uses: it answers a click with the exact silhouette of the
//! simulated object under the click (`MockDevice::scan_object_image`), follows it with the exact
//! silhouette of the following frames, and can grow the edge by `dilate_px` pixels (the loose edge
//! of a real mask). The answer can come `lag` frames late and the AI is busy until then
//! (`LiveAiState::set_sim_lag_frames`), so the pose warp, erosion and track-only paths run as they
//! do with a model that needs that long. [`run`] feeds a simulated scan through the real
//! `scan_worker` and measures pose error against the simulator's truth, fused points off the
//! object (each frame's points judged by that frame's own truth pose, so drift is not counted as
//! leak) and how often each basis was used.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use glam::{Mat4, Quat, Vec3};
use scancraft_driver::mock::{MockDevice, MockMotion, MockObject, ObjectImage};
use scancraft_driver::ScanConfig;
use scancraft_io::live_mask::{GateDecision, LiveMaskEvent, TrackBasis};
use scancraft_segment::{FrameMask, FramePrompt, FrameTimings, LostReason, Mask2D, TrackingStatus};
use tokio::sync::mpsc;

use crate::capture::{CaptureLog, SessionStart};
use crate::live_ai::{LiveAction, LiveAiState, LiveBackend, LiveBackendMeta, LiveSession, SceneChoice};
use crate::worker::{new_tracker, WorkerConfig};
use scancraft_core::{RgbImage, SensorFrame};

/// A simulated scan: its frames, and the exact silhouettes of what they show (made on demand).
pub struct SimScene {
    pub name: String,
    pub config: ScanConfig,
    pub motion: MockMotion,
    pub frames: Vec<SensorFrame>,
    images: Mutex<HashMap<u64, Arc<ObjectImage>>>,
}

impl SimScene {
    /// `frames` simulator frames (from 1) of `config` under `motion`, with the colour camera on.
    pub fn new(name: &str, mut config: ScanConfig, motion: MockMotion, frames: u64) -> Arc<Self> {
        config.color_texture = true;
        let frames = (1..=frames).map(|i| MockDevice::scan_frame(&config, &motion, i)).collect();
        Arc::new(Self { name: name.to_string(), config, motion, frames, images: Mutex::new(HashMap::new()) })
    }

    pub fn image(&self, frame_index: u64) -> Arc<ObjectImage> {
        let mut images = self.images.lock().unwrap();
        images.entry(frame_index).or_insert_with(|| Arc::new(MockDevice::scan_object_image(&self.config, &self.motion, frame_index))).clone()
    }

    /// A click on `object` in frame `frame_index`: the object pixel nearest the middle of its
    /// silhouette, as fractions of the image (what `LiveAction::Include` takes).
    pub fn click_on(&self, object: MockObject, frame_index: u64) -> Option<(f32, f32)> {
        let img = self.image(frame_index);
        let (w, h) = (img.width as usize, img.height as usize);
        let m = img.mask_of(object, 0);
        let (mut sx, mut sy, mut n) = (0.0f64, 0.0f64, 0u64);
        for y in 0..h {
            for x in 0..w {
                if m[y * w + x] > 0 {
                    sx += x as f64;
                    sy += y as f64;
                    n += 1;
                }
            }
        }
        if n == 0 {
            return None;
        }
        let (cx, cy) = (sx / n as f64, sy / n as f64);
        let (mut best, mut at) = (f64::INFINITY, (0usize, 0usize));
        for y in 0..h {
            for x in 0..w {
                if m[y * w + x] > 0 {
                    let d = (x as f64 - cx).powi(2) + (y as f64 - cy).powi(2);
                    if d < best {
                        best = d;
                        at = (x, y);
                    }
                }
            }
        }
        Some((at.0 as f32 / (w - 1) as f32, at.1 as f32 / (h - 1) as f32))
    }
}

/// The scanner stands still and the hand turns the objects: a round vase with a printed pattern
/// (only its colours show that it turns).
pub fn turned_by_hand() -> MockMotion {
    MockMotion {
        turntable_step_rad: 1.0f32.to_radians(),
        period_ms: 60,
        hand_turn: Some((1, 100_000)),
        orbit_step_rad: 0.0,
        smooth_textured_vase: true,
        texture_cell_mm: 6.0,
        texture_contrast: 0.6,
        // The front of the vase is 45 mm nearer, and depth starts at 250 mm.
        camera_distance_mm: Some(330.0),
        ..Default::default()
    }
}

struct TruthState {
    object: Option<MockObject>,
    frame: u64,
}

/// Frames (inclusive, device indices) in which the truth backend reports the object lost.
type LostWindow = Option<(u64, u64)>;

/// Stands in for SAM 2.1: the exact silhouette of the clicked simulated object, `dilate_px` wider.
pub struct TruthBackend {
    scene: Arc<SimScene>,
    dilate_px: u32,
    /// Frames (inclusive, device indices) in which the object is reported lost.
    lost: Vec<(u64, u64)>,
    /// Whatever is clicked, the turntable and all on it are taken for the object.
    all_that_turns: bool,
    state: Mutex<TruthState>,
}

impl TruthBackend {
    pub fn new(scene: Arc<SimScene>, dilate_px: u32) -> Arc<Self> {
        Self::with_lost_windows(scene, dilate_px, Vec::new())
    }

    /// A backend that reports the object lost (IoU below the limit) for the frames of `lost`.
    pub fn with_lost_window(scene: Arc<SimScene>, dilate_px: u32, lost: LostWindow) -> Arc<Self> {
        Self::with_lost_windows(scene, dilate_px, lost.into_iter().collect())
    }

    /// The same with several windows (a loss in the middle and at the end of a pass).
    pub fn with_lost_windows(scene: Arc<SimScene>, dilate_px: u32, lost: Vec<(u64, u64)>) -> Arc<Self> {
        Arc::new(Self { scene, dilate_px, lost, all_that_turns: false, state: Mutex::new(TruthState { object: None, frame: 1 }) })
    }

    pub fn of_all_that_turns(scene: Arc<SimScene>, lost: LostWindow) -> Arc<Self> {
        Arc::new(Self { scene, dilate_px: 0, lost: lost.into_iter().collect(), all_that_turns: true, state: Mutex::new(TruthState { object: None, frame: 1 }) })
    }
}

fn frame_mask(mask: Mask2D, lost: bool, idx: u64) -> FrameMask {
    FrameMask {
        frame_index: idx,
        mask,
        iou_score: if lost { 0.2 } else { 0.95 },
        stability_score: 0.9,
        object_score_logit: 1.0,
        status: if lost { TrackingStatus::Lost { reason: LostReason::NoObjectScore } } else { TrackingStatus::Tracked },
        timings: FrameTimings::default(),
    }
}

impl LiveBackend for TruthBackend {
    fn with_session(&self, op: &mut dyn FnMut(&mut dyn LiveSession, &LiveBackendMeta)) -> Result<(), String> {
        struct S<'a>(&'a TruthBackend);
        impl S<'_> {
            fn mask(&self, idx: u64) -> FrameMask {
                let st = self.0.state.lock().unwrap();
                let img = self.0.scene.image(st.frame);
                let lost = self.0.lost.iter().any(|&(a, b)| (a..=b).contains(&st.frame));
                match st.object {
                    Some(_) if self.0.all_that_turns => {
                        let all = [MockObject::Turntable, MockObject::Vase, MockObject::Canister, MockObject::Block].map(|o| img.mask_of(o, 0));
                        let data = (0..all[0].len()).map(|i| if all.iter().any(|m| m[i] > 0) { 255 } else { 0 }).collect();
                        frame_mask(Mask2D { width: img.width, height: img.height, data }, lost, idx)
                    }
                    Some(o) if lost => frame_mask(Mask2D { width: img.width, height: img.height, data: img.mask_of(o, self.0.dilate_px) }, true, idx),
                    Some(o) => frame_mask(Mask2D { width: img.width, height: img.height, data: img.mask_of(o, self.0.dilate_px) }, false, idx),
                    None => frame_mask(Mask2D { width: img.width, height: img.height, data: vec![0; (img.width * img.height) as usize] }, true, idx),
                }
            }
        }
        impl LiveSession for S<'_> {
            fn note_device_frame(&mut self, device_index: u64) {
                self.0.state.lock().unwrap().frame = device_index;
            }
            fn reset(&mut self) {
                self.0.state.lock().unwrap().object = None;
            }
            fn add_prompt(&mut self, idx: u64, rgb: &RgbImage, prompt: &FramePrompt) -> Result<FrameMask, String> {
                {
                    let mut st = self.0.state.lock().unwrap();
                    let img = self.0.scene.image(st.frame);
                    let _ = rgb;
                    // The object under the first positive point (or the middle of a box).
                    let at = prompt
                        .points
                        .iter()
                        .find(|p| p.positive)
                        .map(|p| (p.x, p.y))
                        .or_else(|| prompt.boxes.first().map(|b| ((b.x0 + b.x1) / 2.0, (b.y0 + b.y1) / 2.0)));
                    if let Some((x, y)) = at {
                        st.object = img.at(x.round().max(0.0) as u32, y.round().max(0.0) as u32);
                    }
                }
                Ok(self.mask(idx))
            }
            fn propagate(&mut self, idx: u64, _rgb: &RgbImage) -> Result<FrameMask, String> {
                Ok(self.mask(idx))
            }
        }
        let meta = LiveBackendMeta { variant: "truth".into(), provider: "Truth".into(), summary: "truth".into(), load_ms: None };
        op(&mut S(self), &meta);
        Ok(())
    }
}

// ----------------------------------------------------------------------------- measuring

/// What one simulated scan measured.
#[derive(Clone, Debug, Default)]
pub struct RunResult {
    pub frames: usize,
    /// Frames held back from fusion (no mask yet, lost, waiting) and frames that only steered.
    pub held: usize,
    pub tracking_only: usize,
    /// Frames the tracker aligned (state Tracking or Slow) and frames it lost.
    pub aligned: usize,
    pub lost: usize,
    /// Pose of the sensor against the simulator's truth, in the frame of the first aligned frame:
    /// translation mm and rotation deg, mean and worst over the aligned frames.
    pub pose_mean_mm: f32,
    pub pose_max_mm: f32,
    pub rot_max_deg: f32,
    /// Points the keyframes fused, and how many of them lie off the target object (judged with
    /// each frame's own truth pose, 3 mm tolerance); and the part of those on other objects.
    pub fused: usize,
    pub off_object: usize,
    pub on_other_objects: usize,
    /// Frames each basis tracked on (frames that fused or steered with a mask).
    pub scene_frames: usize,
    pub object_frames: usize,
    /// Fused points the tracker's model holds at the end.
    pub model_points: usize,
}

impl RunResult {
    pub fn off_pct(&self) -> f32 {
        if self.fused == 0 {
            0.0
        } else {
            self.off_object as f32 * 100.0 / self.fused as f32
        }
    }

    pub fn held_pct(&self) -> f32 {
        if self.frames == 0 {
            0.0
        } else {
            self.held as f32 * 100.0 / self.frames as f32
        }
    }
}

pub struct RunSpec {
    pub scene: Arc<SimScene>,
    pub object: MockObject,
    pub choice: SceneChoice,
    /// Frames the (simulated) AI needs for an answer, and the mask edge error, px.
    pub lag: u64,
    pub dilate_px: u32,
    /// The frame the click is made on (from 1).
    pub click_frame: u64,
    /// Frames in which the AI reports the object lost.
    pub lost_frames: LostWindow,
    /// Further such windows (a loss in the middle and at the end of a pass).
    pub lost_windows: Vec<(u64, u64)>,
    /// The user changes the "Scene" choice before this frame.
    pub switch_at: Option<(u64, SceneChoice)>,
    /// ... and again before this frame.
    pub switch_then: Option<(u64, SceneChoice)>,
    /// Tests of what the mask does: the live AI is off (the tracker sees every frame whole, as
    /// without the feature), or the age erosion of old masks is off.
    pub ai_off: bool,
    pub no_erosion: bool,
    /// The capture stops before this frame and a new one continues the pass (same tracker, a new
    /// worker, the capture record's next session).
    pub continue_at: Option<Continue>,
    /// Each frame waits for the AI, as with Hybrid HD (`mask_wait.rs`).
    pub waits: bool,
    /// The user turns the mask on or off before this frame.
    pub mask_at: Option<(u64, bool)>,
    /// The frames `a..b` are fed while the capture is paused (the user paused the scan).
    pub pause: Option<(u64, u64)>,
    /// Tests: whether the colour feature search runs ahead on the frame pool (`None`: as the
    /// live app runs it; `Some(false)`: every frame measured in place, to compare both ways).
    pub colour_ahead: Option<bool>,
}

/// Continue Pass in a simulated scan.
#[derive(Clone, Copy, Debug)]
pub struct Continue {
    /// The first frame of the continuing capture.
    pub frame: u64,
    /// The "Scene" choice the user has by then.
    pub choice: SceneChoice,
    /// Where the continuing worker takes its model basis from.
    pub basis: ContinueBasis,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ContinueBasis {
    /// Nothing: the behaviour before the basis was kept with the pass.
    Nothing,
    /// What the first capture's updates reported (`PassMeta::track_basis` after the capture).
    Reported,
    /// What the capture record's gates say (`PassMeta::model_basis` of a pass saved before the field).
    FromRecord,
}

impl RunSpec {
    pub fn new(scene: &Arc<SimScene>, object: MockObject, choice: SceneChoice, lag: u64, dilate_px: u32) -> Self {
        Self { scene: Arc::clone(scene), object, choice, lag, dilate_px, click_frame: 1, lost_frames: None, lost_windows: Vec::new(), switch_at: None, switch_then: None, ai_off: false, no_erosion: false, continue_at: None, waits: false, mask_at: None, pause: None, colour_ahead: None }
    }
}

/// Judges a finished pass against the simulator's truth: the pose of every aligned frame (in the
/// frame of the first aligned one: the tracker's world is arbitrary) and where each keyframe's
/// points lie. A point is judged with the truth pose of **its own frame**, so a pose that drifted
/// or a turntable that turned moves nothing between "on the object" and "off it": what lies off
/// the object is leaked by the mask, what is misplaced is drift (`pose_*`). Fills `aligned`,
/// `lost`, `pose_*`, `rot_max_deg`, `fused`, `off_object` and `on_other_objects` of `out`.
pub fn score_tracking(config: &ScanConfig, motion: &MockMotion, object: MockObject, rows: &[scancraft_io::capture::TrackRow], tracker: &scancraft_slam::Tracker, out: &mut RunResult) {
    let truth = |f: u64| MockDevice::scan_truth(config, motion, f).to_mat4();
    // The tracker's world is the first aligned frame's sensor frame: `g` takes it to the truth frame.
    let mut g: Option<Mat4> = None;
    let (mut sum, mut n) = (0.0f64, 0usize);
    let mut kf_frame: HashMap<u64, u64> = HashMap::new();
    for r in rows {
        match r.state.as_str() {
            "tracking" | "slow" => {
                out.aligned += 1;
                let p = pose_mat(r.rotation, r.translation);
                let g = *g.get_or_insert_with(|| truth(r.frame) * p.inverse());
                let (est, tru) = (g * p, truth(r.frame));
                let dt = (est.w_axis.truncate() - tru.w_axis.truncate()).length();
                let dr = Quat::from_mat4(&est).normalize().angle_between(Quat::from_mat4(&tru).normalize()).to_degrees();
                sum += dt as f64;
                n += 1;
                out.pose_max_mm = out.pose_max_mm.max(dt);
                out.rot_max_deg = out.rot_max_deg.max(dr);
            }
            "lost" => out.lost += 1,
            _ => {}
        }
        if let Some(id) = r.keyframe {
            kf_frame.insert(id, r.frame);
        }
    }
    out.pose_mean_mm = if n > 0 { (sum / n as f64) as f32 } else { 0.0 };
    for kf in tracker.keyframes() {
        let Some(&f) = kf_frame.get(&kf.id) else { continue };
        let t = truth(f);
        for (s, _) in kf.sensor_points() {
            let p = t.transform_point3(s);
            out.fused += 1;
            if !on_target(object, p, 3.0) {
                out.off_object += 1;
                if crate::live_ai_bench::is_vase(p, 3.0) || crate::live_ai_bench::is_canister(p, 3.0) || crate::live_ai_bench::is_block(p, 3.0) {
                    out.on_other_objects += 1;
                }
            }
        }
    }
}

/// The pose error of every aligned row: `(frame, translation mm, rotation deg)`, in the frame of
/// the first aligned frame (as [`score_tracking`] judges it).
pub fn pose_errors(config: &ScanConfig, motion: &MockMotion, rows: &[scancraft_io::capture::TrackRow]) -> Vec<(u64, f32, f32)> {
    let truth = |f: u64| MockDevice::scan_truth(config, motion, f).to_mat4();
    let mut g: Option<Mat4> = None;
    let mut out = Vec::new();
    for r in rows.iter().filter(|r| matches!(r.state.as_str(), "tracking" | "slow")) {
        let p = pose_mat(r.rotation, r.translation);
        let g = *g.get_or_insert_with(|| truth(r.frame) * p.inverse());
        let (est, tru) = (g * p, truth(r.frame));
        let dt = (est.w_axis.truncate() - tru.w_axis.truncate()).length();
        let dr = Quat::from_mat4(&est).normalize().angle_between(Quat::from_mat4(&tru).normalize()).to_degrees();
        out.push((r.frame, dt, dr));
    }
    out
}

fn on_target(object: MockObject, p: Vec3, tol: f32) -> bool {
    use crate::live_ai_bench::{is_block, is_canister, is_vase};
    match object {
        MockObject::Vase => is_vase(p, tol),
        MockObject::Canister => is_canister(p, tol),
        MockObject::Block => is_block(p, tol),
        _ => false,
    }
}

fn pose_mat(rotation: [f32; 4], translation: [f32; 3]) -> Mat4 {
    Mat4::from_rotation_translation(Quat::from_array(rotation).normalize(), Vec3::from(translation))
}

/// A finished simulated scan: what was measured, the capture record (with the recorded live
/// masks) and the tracker.
pub struct Finished {
    pub result: RunResult,
    pub capture: crate::capture::SharedCapture,
    pub tracker: crate::model::SharedTracker,
    /// What the worker told the app the pass's model was made on (`ScanUpdate::track_basis`).
    pub reported_basis: Option<TrackBasis>,
}

/// Feeds the scene through the real scan worker with the truth mask and measures the result.
pub fn run(spec: &RunSpec) -> RunResult {
    run_full(spec).result
}

pub fn run_full(spec: &RunSpec) -> Finished {
    let scene = &spec.scene;
    let mut lost: Vec<(u64, u64)> = spec.lost_frames.into_iter().collect();
    lost.extend(spec.lost_windows.iter().copied());
    let backend = TruthBackend::with_lost_windows(Arc::clone(scene), spec.dilate_px, lost);
    let state = Arc::new(LiveAiState::with_backend(backend));
    state.set_lockstep(true);
    state.set_sim_lag_frames(spec.lag);
    state.set_scene_choice(spec.choice);
    state.set_erode_enabled(!spec.no_erosion);
    if spec.waits {
        state.set_always_wait();
    }
    state.set_enabled(!spec.ai_off);
    let (nx, ny) = scene.click_on(spec.object, spec.click_frame).expect("the object is in view on the click frame");

    let worker_cfg = WorkerConfig { point_pitch_mm: scene.config.accuracy.point_pitch_mm(), min_mm: 150.0, max_mm: 600.0, imu_to_sensor: None, laser_metro: None, live_mask_off: None, transport: None, marker_line_pieces: false, colour_geometry_version: None, one_layer: false, hybrid_dots: Default::default(), hybrid_movement: false, wide_dots: false, dot_place: false, leave_out_still: false, still_background: false, colour_ahead: spec.colour_ahead };
    let tracker = new_tracker(&worker_cfg);
    let capture = CaptureLog::shared();
    capture.lock().unwrap().begin(SessionStart {
        scan_config: &scene.config,
        device: None,
        capabilities: None,
        settings: serde_json::json!({ "live_ai_segment": true, "min_mm": worker_cfg.min_mm, "max_mm": worker_cfg.max_mm }),
        tracker: serde_json::json!({}),
        info: None,
        target: None,
        pass_dir: None,
        continued: false,
        seeded: false,
        live_ai: !spec.ai_off,
        not_recorded: Some("simulation".into()),
    });
    let rt = tokio::runtime::Runtime::new().unwrap();
    let paused = Arc::new(AtomicBool::new(false));
    // One capture: the frames `from..to`, answered one by one. Returns the basis its updates reported.
    let capture_frames = |model_basis: Option<TrackBasis>, segment: usize, from: u64, to: u64| -> Option<TrackBasis> {
        let (frame_tx, frame_rx) = mpsc::channel(4);
        let (ui_tx, mut ui_rx) = mpsc::channel(64);
        let handle = rt.spawn(crate::worker::scan_worker_in(
            frame_rx,
            ui_tx,
            worker_cfg.clone(),
            scene.config.clone(),
            Arc::clone(&tracker),
            Arc::clone(&paused),
            Arc::clone(&state),
            Some((Arc::clone(&capture), segment)),
            model_basis,
            crate::worker::MarkerPlan::default(),
        ));
        let mut reported = None;
        rt.block_on(async {
            for frame in scene.frames.iter().filter(|f| (from..to).contains(&f.frame_index)) {
                if frame.frame_index == spec.click_frame && !spec.ai_off {
                    state.act(LiveAction::Include { nx, ny });
                }
                if let Some((_, on)) = spec.mask_at.filter(|m| m.0 == frame.frame_index) {
                    state.set_enabled(on);
                }
                for (at, choice) in spec.switch_at.into_iter().chain(spec.switch_then) {
                    if frame.frame_index == at {
                        state.set_scene_choice(choice);
                    }
                }
                if let Some((a, b)) = spec.pause {
                    if frame.frame_index == a {
                        paused.store(true, Ordering::Relaxed);
                    } else if frame.frame_index == b {
                        paused.store(false, Ordering::Relaxed);
                    }
                }
                frame_tx.send(frame.clone()).await.unwrap();
                let update = tokio::time::timeout(std::time::Duration::from_secs(120), ui_rx.recv()).await.expect("the worker answers").expect("the worker lives");
                reported = update.track_basis.or(reported);
            }
            drop(frame_tx);
            let _ = handle.await;
        });
        reported
    };
    let end = scene.frames.last().map_or(0, |f| f.frame_index) + 1;
    let reported_basis;
    match spec.continue_at {
        None => {
            reported_basis = capture_frames(None, 0, 1, end);
        }
        Some(c) => {
            reported_basis = capture_frames(None, 0, 1, c.frame);
            // The pass as the app holds it after the stop: what the worker reported, and the record.
            let mut meta = crate::project::PassMeta::imported("simulated".into());
            if c.basis == ContinueBasis::Reported {
                meta.track_basis = reported_basis;
            }
            if c.basis == ContinueBasis::FromRecord {
                meta.capture = Some(Arc::clone(&capture));
            }
            let model_basis = if c.basis == ContinueBasis::Nothing { None } else { meta.model_basis() };
            let segment = capture.lock().unwrap().begin(SessionStart {
                scan_config: &scene.config,
                device: None,
                capabilities: None,
                settings: serde_json::json!({ "live_ai_segment": true, "min_mm": worker_cfg.min_mm, "max_mm": worker_cfg.max_mm }),
                tracker: serde_json::json!({}),
                info: None,
                target: None,
                pass_dir: None,
                continued: true,
                seeded: false,
                live_ai: true,
                not_recorded: Some("simulation".into()),
            });
            state.set_scene_choice(c.choice);
            capture_frames(model_basis, segment, c.frame, end);
        }
    }

    let mut out = RunResult { frames: scene.frames.len(), ..Default::default() };
    let log = capture.lock().unwrap();
    out.held = log.record.captures.iter().map(|c| c.frames.ai_held as usize).sum();
    let gates: Vec<(u64, GateDecision, TrackBasis)> = log
        .live_masks
        .iter()
        .filter_map(|e| match e {
            LiveMaskEvent::Gate { frame_index, decision, basis, .. } => Some((*frame_index, *decision, *basis)),
            _ => None,
        })
        .collect();
    out.tracking_only = gates.iter().filter(|g| g.1 == GateDecision::TrackOnly).count();
    for (_, decision, basis) in &gates {
        if *decision != GateDecision::Hold {
            match basis {
                TrackBasis::Scene => out.scene_frames += 1,
                TrackBasis::Object | TrackBasis::Legacy => out.object_frames += 1,
            }
        }
    }
    score_tracking(&scene.config, &scene.motion, spec.object, &log.rows, &tracker.lock().unwrap(), &mut out);
    drop(log);
    let tracked = Arc::clone(&tracker);
    let tracker = tracker.lock().unwrap();
    out.model_points = tracker.fused_points().len();
    drop(tracker);
    Finished { result: out, capture, tracker: tracked, reported_basis }
}

/// Writes the finished scan as pass `id` of the project folder `dir`, with its raw recording, so
/// that `replay::replay_pass` can replay it (what the app writes for a recorded simulator pass).
pub fn save_pass(scene: &SimScene, finished: &Finished, dir: &std::path::Path, id: u32) {
    let pass = dir.join(scancraft_io::project::pass_dir(id));
    std::fs::create_dir_all(&pass).unwrap();
    let main: Vec<u8> = scene.frames.iter().flat_map(scancraft_driver::mock::encode_main_record).collect();
    let rgb: Vec<u8> = scene.frames.iter().filter_map(|f| f.color.as_ref()).flat_map(scancraft_driver::mock::encode_rgb_record).collect();
    std::fs::write(pass.join("raw.bin"), &main).unwrap();
    std::fs::write(pass.join("raw_rgb.bin"), &rgb).unwrap();
    let mut log = finished.capture.lock().unwrap();
    log.record.raw_main = Some("raw.bin".into());
    log.record.raw_rgb = Some("raw_rgb.bin".into());
    let seg = &mut log.record.captures[0];
    seg.recorded = Some(true);
    seg.rgb_recorded = Some(true);
    seg.stream = serde_json::json!({ "format": scancraft_driver::mock::MOCK_STREAM_FORMAT });
    let calibration = serde_json::to_vec_pretty(&MockDevice::calibration()).unwrap();
    log.record.calibration.push(scancraft_driver::mock::MOCK_CALIBRATION_FILE.to_string());
    log.calibration.push((scancraft_driver::mock::MOCK_CALIBRATION_FILE.to_string(), calibration));
    crate::capture::write(dir, id, &mut log).unwrap();
}

/// A markdown table row for `r`.
pub fn row(label: &str, r: &RunResult) -> String {
    format!(
        "| {label} | {}/{} | {} | {:.2} / {:.2} | {:.2} | {} ({:.2}%, other objects {}) | {}/{} |",
        r.aligned,
        r.frames,
        format_args!("{} ({:.0}%)", r.held, r.held_pct()),
        r.pose_mean_mm,
        r.pose_max_mm,
        r.rot_max_deg,
        r.off_object,
        r.off_pct(),
        r.on_other_objects,
        r.scene_frames,
        r.object_frames,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_driver::types::TurntableMode;

    /// The scenes of `docs/reports/2026-12-06-ai-live-mask.md` §3.2.
    pub(super) fn scenes() -> Vec<(Arc<SimScene>, Vec<MockObject>)> {
        let hand = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let turn = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
        let all = vec![MockObject::Vase, MockObject::Canister, MockObject::Block];
        let still = MockMotion { orbit_step_rad: 0.0, period_ms: 66, ..Default::default() };
        let orbit15 = MockMotion { orbit_step_rad: 0.012, period_ms: 66, ..Default::default() };
        let pop4 = MockMotion { orbit_step_rad: 0.025, period_ms: 154, ..Default::default() };
        let turn15 = MockMotion { turntable_step_rad: 1.2f32.to_radians(), period_ms: 66, ..Default::default() };
        vec![
            (SimScene::new("handheld still", hand.clone(), still, 45), vec![MockObject::Vase]),
            (SimScene::new("handheld orbit 15 fps", hand.clone(), orbit15, 60), all.clone()),
            (SimScene::new("handheld orbit 6.5 fps (POP 4)", hand, pop4, 40), vec![MockObject::Canister, MockObject::Block]),
            (SimScene::new("turntable 15 fps", turn, turn15, 45), all),
        ]
    }

    /// What the 2 px erosion of a mask that answers its own frame costs: the fused points on the
    /// object (keyframe points, and the tracker's merged cloud) with and without it, on a mask that
    /// is exactly right (lag 0, no edge error). Review of 2026-12-08, finding 2.
    /// `cargo test --release -p scancraft live_ai_truth -- --ignored --nocapture erosion_cost`.
    #[test]
    #[ignore = "a measurement, about two minutes in release"]
    fn erosion_cost() {
        println!("\n| scene | object | choice | on-object keyframe points off / on | merged cloud off / on | aligned off / on |");
        println!("|---|---|---|---|---|---|");
        for (scene, objects) in scenes() {
            for object in objects {
                let choice = if scene.config.turntable_mode == TurntableMode::HandheldFreeform { SceneChoice::ScannerMoves } else { SceneChoice::ObjectMoves };
                let mut got = Vec::new();
                for erosion in [false, true] {
                    let mut spec = RunSpec::new(&scene, object, choice, 0, 0);
                    spec.no_erosion = !erosion;
                    let f = run_full(&spec);
                    let merged = {
                        let t = f.tracker.lock().unwrap();
                        t.flush();
                        t.fused_points().len()
                    };
                    got.push((f.result.fused - f.result.off_object, merged, f.result.aligned));
                }
                let pct = |a: usize, b: usize| if a == 0 { 0.0 } else { (b as f32 - a as f32) * 100.0 / a as f32 };
                println!(
                    "| {} | {object:?} | {} | {} / {} ({:+.1}%) | {} / {} ({:+.1}%) | {} / {} |",
                    scene.name,
                    choice.label(),
                    got[0].0,
                    got[1].0,
                    pct(got[0].0, got[1].0),
                    got[0].1,
                    got[1].1,
                    pct(got[0].1, got[1].1),
                    got[0].2,
                    got[1].2
                );
            }
        }
    }

    /// Where the leak of an old mask is stopped (review of 2026-12-07, finding 5): the age erosion
    /// or the occlusion check of the warp, and what the tracker does without the AI at all.
    /// `cargo test --release -p scancraft live_ai_truth -- --ignored --nocapture leak_by_cause`.
    #[test]
    #[ignore = "a measurement, about ten minutes in release"]
    fn leak_by_cause() {
        let all = scenes();
        println!("\n### Leak by cause (Automatic: Scanner moves on every handheld scene)\n");
        println!("| scene | object | lag | edge px | edge erosion | off-object fused points | aligned |");
        println!("|---|---|---|---|---|---|---|");
        for (scene, objects) in [(&all[0].0, vec![MockObject::Vase]), (&all[1].0, all[1].1.clone()), (&all[2].0, all[2].1.clone())] {
            for object in objects {
                for (lag, dilate) in [(0u64, 0u32), (0, 3), (2, 0), (2, 3)] {
                    if std::env::var("LEAK_LAGS").is_ok_and(|v| !v.split(',').any(|l| l.trim() == lag.to_string())) {
                        continue;
                    }
                    for erosion in [true, false] {
                        let mut spec = RunSpec::new(scene, object, SceneChoice::Automatic, lag, dilate);
                        spec.no_erosion = !erosion;
                        let r = run(&spec);
                        println!("| {} | {object:?} | {lag} | {dilate} | {} | {} ({:.2}%) | {}/{} |", scene.name, if erosion { "on" } else { "off" }, r.off_object, r.off_pct(), r.aligned, r.frames);
                    }
                }
            }
        }
        if std::env::var("LEAK_LAGS").is_ok() {
            return;
        }
        println!("\n### The tracker without the AI (every frame whole, nothing masked)\n");
        println!("| scene | aligned | pose err mean / max mm | rot max deg |");
        println!("|---|---|---|---|");
        for (scene, objects) in scenes().into_iter().take(3) {
            let mut spec = RunSpec::new(&scene, objects[0], SceneChoice::Automatic, 0, 0);
            spec.ai_off = true;
            let r = run(&spec);
            println!("| {} | {}/{} | {:.2} / {:.2} | {:.2} |", scene.name, r.aligned, r.frames, r.pose_mean_mm, r.pose_max_mm, r.rot_max_deg);
        }
    }

    #[test]
    fn the_truth_backend_answers_with_the_exact_silhouette_and_the_lag_delays_it() {
        let scene = SimScene::new(
            "orbit",
            ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() },
            MockMotion { orbit_step_rad: 0.02, ..Default::default() },
            8,
        );
        let backend = TruthBackend::new(Arc::clone(&scene), 0);
        let state = Arc::new(LiveAiState::with_backend(backend));
        state.set_lockstep(true);
        state.set_sim_lag_frames(2);
        state.set_enabled(true);
        let (nx, ny) = scene.click_on(MockObject::Vase, 1).unwrap();
        state.act(LiveAction::Include { nx, ny });
        let mut runner = crate::live_ai::LiveAiRunner::new(Arc::clone(&state));
        let mut seen = Vec::new();
        for f in &scene.frames {
            runner.step(f.frame_index, f.timestamp_ms, f.color.as_ref().map(|c| &c.image));
            seen.push(runner.latest().map(|m| m.device_index));
        }
        // The click on frame 1 is answered when frame 3 arrives (2 frames late); the AI is busy
        // until then and takes the frame it is free for (3), which comes back at 5, and so on.
        assert_eq!(seen, vec![None, None, Some(1), Some(1), Some(3), Some(3), Some(5), Some(5)]);
        // The mask is the silhouette of the vase in the frame it was made for.
        let m = runner.latest().unwrap();
        let truth = scene.image(m.device_index).mask_of(MockObject::Vase, 0);
        assert_eq!(m.mask.data, truth);
        assert_eq!(m.seq, 2, "the third mask taken");
    }

    /// The matrix of `docs/reports/2026-12-07-ai-mask-tracking.md`: every scene, object, tracking
    /// basis, answer lag and edge error. `cargo test --release -p scancraft live_ai_truth -- --ignored --nocapture tracking_matrix`;
    /// `MATRIX_SCENES=n,m` picks scenes by number, `MATRIX_LAGS=0,2,5`, `MATRIX_DILATE=0,3`.
    #[test]
    #[ignore = "a measurement, about ten minutes in release"]
    fn tracking_matrix() {
        let list = |name: &str, default: &[u64]| -> Vec<u64> {
            std::env::var(name).ok().map(|v| v.split(',').filter_map(|x| x.trim().parse().ok()).collect()).unwrap_or_else(|| default.to_vec())
        };
        let (lags, dilates) = (list("MATRIX_LAGS", &[0, 2, 5]), list("MATRIX_DILATE", &[0, 3]));
        let pick = list("MATRIX_SCENES", &[0, 1, 2, 3]);
        for (i, (scene, objects)) in scenes().into_iter().enumerate() {
            if !pick.contains(&(i as u64)) {
                continue;
            }
            for object in objects {
                println!("\n### {} · {:?}\n", scene.name, object);
                println!("| run | aligned | held | pose err mean / max mm | rot max deg | off-object fused points | frames scene/object |");
                println!("|---|---|---|---|---|---|---|");
                for choice in [SceneChoice::ObjectMoves, SceneChoice::ScannerMoves, SceneChoice::Automatic] {
                    for &lag in &lags {
                        for &dilate in &dilates {
                            let r = run(&RunSpec::new(&scene, object, choice, lag, dilate as u32));
                            println!("{}", row(&format!("{} · lag {lag} · dilate {dilate} px", choice.label()), &r));
                        }
                    }
                }
            }
        }
    }

    fn temp(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("scancraft-truth-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    /// Runs `spec`, saves it as a pass and replays it: every live pose comes back.
    fn replays_exactly(name: &str, spec: &RunSpec) -> Finished {
        let finished = run_full(spec);
        let dir = temp(name);
        save_pass(&spec.scene, &finished, &dir, 1);
        let r = crate::replay::replay_pass(&dir, 1, crate::replay::ReplayFrames::Logged).unwrap();
        assert!(r.ai_masked_sessions.is_empty(), "{name}: the masks were not recorded");
        let c = r.comparison.expect("a comparison");
        let rows = finished.capture.lock().unwrap().rows.len();
        assert_eq!((r.rows.len(), r.missing), (rows, 0), "{name}");
        assert!(rows > 15, "{name}: only {rows} frames were processed");
        assert!(c.max_translation_mm < 0.05 && c.max_rotation_deg < 0.01 && c.state_differs == 0, "{name}: {c:?}");
        // The fused points are the same too.
        r.tracker.flush();
        let live = finished.tracker.lock().unwrap();
        live.flush();
        assert_eq!(r.tracker.fused_points().len(), live.fused_points().len(), "{name}");
        drop(live);
        let _ = std::fs::remove_dir_all(&dir);
        finished
    }

    #[test]
    fn an_object_turned_by_hand_is_followed_live_and_the_pass_replays_exactly() {
        let config = ScanConfig { tracking: scancraft_driver::TrackingMode::Color, turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let scene = SimScene::new("turned by hand", config, turned_by_hand(), 60);
        let mut spec = RunSpec::new(&scene, MockObject::Vase, SceneChoice::ObjectMoves, 5, 0);
        spec.waits = true;
        // The AI answers frames 1, 6, 11 ... 51; the answer for 56 would come after the last frame, so
        // 52 to 60 end with the pass. Lost at 26, it leaves 22 to 30 without two good answers.
        for (name, lost, held) in [("waits", None, 9), ("waits-lost", Some((22, 30)), 18)] {
            spec.lost_frames = lost;
            let f = replays_exactly(name, &spec);
            let (r, log) = (&f.result, f.capture.lock().unwrap());
            println!("{name}: {r:?}, {:?}", log.record.captures[0].frames);
            assert_eq!((r.held, log.rows.len(), r.tracking_only), (held, 60 - held, 0), "{name}: {r:?}");
            // (The vase is round: when it turned on unseen, only colour can say where it is, and it need not.)
            assert!(r.lost == 0 || lost.is_some() && r.aligned >= 21, "{name}: {r:?}");
            // (The colour of a round vase drifts, `track_again_follows_an_object_turned_by_hand`.)
            assert!(r.rot_max_deg < 5.0 && r.off_pct() < 0.5, "{name}: {r:?}");
            assert_eq!(f.reported_basis, Some(TrackBasis::Object));
            assert_eq!(log.record.captures[0].live_ai_summary.as_ref().unwrap().mask_age_max_frames, 4);
        }
    }

    /// The colour feature search runs ahead on the frame pool while the frames wait for the AI
    /// (`mask_wait.rs`): the pass must come out bit-for-bit the one with every frame measured in
    /// place (`WorkerConfig::colour_ahead`). Compared are the recorded rows' deterministic fields
    /// (not their wall-clock timings) and the fused points as a set.
    #[test]
    fn colour_features_found_ahead_give_the_same_pass_as_found_in_place() {
        let config = ScanConfig { tracking: scancraft_driver::TrackingMode::Color, turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let scene = SimScene::new("turned by hand", config, turned_by_hand(), 60);
        let mut spec = RunSpec::new(&scene, MockObject::Vase, SceneChoice::ObjectMoves, 5, 0);
        spec.waits = true;
        for (name, lost) in [("waits", None), ("waits-lost", Some((22, 30)))] {
            spec.lost_frames = lost;
            spec.colour_ahead = None; // ahead on the pool, as the live app runs it
            let ahead = run_full(&spec);
            spec.colour_ahead = Some(false); // every frame measured in place
            let in_place = run_full(&spec);
            let rows = |f: &Finished| {
                let log = f.capture.lock().unwrap();
                log.rows
                    .iter()
                    .map(|r| {
                        (
                            r.segment,
                            r.frame,
                            r.device_ms,
                            r.state.clone(),
                            r.relocalized,
                            r.inliers,
                            r.rmse_mm.to_bits(),
                            r.conflict.to_bits(),
                            r.keyframe,
                            r.rotation.map(f32::to_bits),
                            r.translation.map(f32::to_bits),
                            r.imu.map(|q| q.map(f32::to_bits)),
                        )
                    })
                    .collect::<Vec<_>>()
            };
            assert!(rows(&ahead).len() > 15, "{name}: only {} frames were processed", rows(&ahead).len());
            assert_eq!(rows(&ahead), rows(&in_place), "{name}: the recorded rows differ");
            let points = |f: &Finished| {
                let t = f.tracker.lock().unwrap();
                t.flush();
                let mut ps: Vec<[f32; 3]> = t.fused_points().iter().map(|p| p.position).collect();
                // Fusion order is not part of the result; the set is.
                ps.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])).then(a[2].total_cmp(&b[2])));
                ps
            };
            assert_eq!(points(&ahead), points(&in_place), "{name}: the fused points differ");
        }
    }

    /// The per-picture prof table of a simulated Color pass whose frames wait for the AI, with
    /// every frame measured in place and with the colour feature search ahead on the pool.
    /// Run: `cargo test --release -p scancraft colour_ahead_profile_table -- --ignored --nocapture --test-threads=1`
    #[test]
    #[ignore]
    fn colour_ahead_profile_table() {
        let config = ScanConfig { tracking: scancraft_driver::TrackingMode::Color, turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let scene = SimScene::new("turned by hand", config, turned_by_hand(), 60);
        let mut spec = RunSpec::new(&scene, MockObject::Vase, SceneChoice::ObjectMoves, 5, 0);
        spec.waits = true;
        for (name, ahead) in [("in place", Some(false)), ("ahead on the pool", None)] {
            spec.colour_ahead = ahead;
            scancraft_core::prof::set_enabled(true);
            scancraft_core::prof::take_report();
            let f = run_full(&spec);
            let report = scancraft_core::prof::take_report();
            scancraft_core::prof::set_enabled(false);
            let pictures = f.capture.lock().unwrap().rows.len() as f64;
            println!("== {name}: {pictures} pictures processed");
            for (span, calls, ms) in report {
                let per = ms / pictures;
                println!("{span:<26} {calls:>6} calls {ms:>9.1} ms total {per:>7.3} ms/picture");
            }
        }
    }

    /// A Hybrid HD pass stays what it began as: the object alone, or the whole view.
    #[test]
    fn the_mask_switched_during_a_pass_whose_frames_wait_changes_nothing_fused() {
        let mut spec = RunSpec::new(&orbit_scene(), MockObject::Vase, SceneChoice::ObjectMoves, 1, 0);
        spec.waits = true;
        spec.mask_at = Some((25, false));
        let f = replays_exactly("waits-off", &spec);
        let rows = f.capture.lock().unwrap().rows.len();
        assert!((22..=24).contains(&rows), "no frame after the switch: {rows}");
        assert_eq!(f.result.held as usize, 40 - rows);
        (spec.ai_off, spec.mask_at) = (true, Some((25, true)));
        let f = replays_exactly("waits-on", &spec);
        assert_eq!((f.capture.lock().unwrap().rows.len(), f.result.held, f.reported_basis), (40, 0, None), "{:?}", f.result);
    }

    #[test]
    fn a_pause_empties_the_waiting_line_and_counts_what_it_dropped_as_paused() {
        let config = ScanConfig { tracking: scancraft_driver::TrackingMode::Color, turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let scene = SimScene::new("turned by hand", config, turned_by_hand(), 60);
        let mut spec = RunSpec::new(&scene, MockObject::Vase, SceneChoice::ObjectMoves, 5, 0);
        spec.waits = true;
        // Ten frames fed while paused. What still waited for the AI when the pause began is of
        // another place by now: it is dropped with them and counted as paused, not tracked late.
        spec.pause = Some((11, 21));
        let f = run_full(&spec);
        let log = f.capture.lock().unwrap();
        let frames = &log.record.captures[0].frames;
        println!("pause: {frames:?}, rows {:?}", log.rows.iter().map(|r| r.frame).collect::<Vec<_>>());
        assert!(frames.paused > 10, "only the ten fed frames were counted, the line was not emptied: {frames:?}");
        assert!(log.rows.iter().all(|row| row.frame < 11 || row.frame >= 21), "a paused frame was tracked");
    }

    #[test]
    fn a_replay_of_every_frame_holds_those_without_their_own_recorded_mask() {
        // ReplayFrames::All feeds every recorded frame, also the ones the live run held. A waits
        // pass gives each frame its own recorded mask or none: a frame without one must be held
        // again, not processed whole or with another frame's mask (replay.rs).
        let config = ScanConfig { tracking: scancraft_driver::TrackingMode::Color, turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let scene = SimScene::new("turned by hand", config, turned_by_hand(), 60);
        let mut spec = RunSpec::new(&scene, MockObject::Vase, SceneChoice::ObjectMoves, 5, 0);
        spec.waits = true;
        spec.lost_frames = Some((22, 30));
        let f = run_full(&spec);
        let dir = temp("waits-all-held");
        save_pass(&spec.scene, &f, &dir, 1);
        let r = crate::replay::replay_pass(&dir, 1, crate::replay::ReplayFrames::All).unwrap();
        // Processed frames, live and replayed: the same set, or the replay tracked frames the
        // live run held (lost 22 to 30, and 52 to 60 left waiting when the pass ended).
        let live: std::collections::BTreeSet<u64> = f.capture.lock().unwrap().rows.iter().map(|row| row.device_ms).collect();
        let replayed: std::collections::BTreeSet<u64> = r.rows.iter().map(|row| row.device_ms).collect();
        assert_eq!(replayed, live, "the replay processed frames the live run held, or missed frames it processed");
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn orbit_scene() -> Arc<SimScene> {
        let config = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        SimScene::new("orbit", config, MockMotion { orbit_step_rad: 0.012, period_ms: 66, ..Default::default() }, 40)
    }

    #[test]
    fn a_pass_tracked_on_the_scene_replays_exactly_with_a_fresh_and_with_a_late_mask() {
        let scene = orbit_scene();
        let fresh = replays_exactly("scene-fresh", &RunSpec::new(&scene, MockObject::Vase, SceneChoice::ScannerMoves, 0, 0));
        assert!(fresh.result.scene_frames > 15 && fresh.result.object_frames == 0, "{:?}", fresh.result);
        // A mask 3 frames old with a loose edge: the pose warp, the erosion and the occlusion
        // check all run in the live pass and again in the replay.
        let late = replays_exactly("scene-late", &RunSpec::new(&scene, MockObject::Canister, SceneChoice::ScannerMoves, 3, 2));
        assert!(late.result.scene_frames > 10, "{:?}", late.result);
        let events = late.capture.lock().unwrap().live_masks.clone();
        assert!(events.iter().any(|e| matches!(e, LiveMaskEvent::Gate { erode_px, .. } if *erode_px > 0)), "the late masks were trimmed");
    }

    #[test]
    fn a_pass_tracked_on_the_object_replays_exactly_also_through_a_lost_mask() {
        let scene = orbit_scene();
        let mut spec = RunSpec::new(&scene, MockObject::Block, SceneChoice::ObjectMoves, 2, 1);
        // The object is lost for a while: those frames only steer the tracker (track-only).
        spec.lost_frames = Some((14, 22));
        let f = replays_exactly("object-lost", &spec);
        assert!(f.result.tracking_only >= 4, "{:?}", f.result);
        assert!(f.result.object_frames > 10 && f.result.scene_frames == 0, "{:?}", f.result);
        // Same through the whole scene: a track-only frame follows the whole depth.
        spec.choice = SceneChoice::ScannerMoves;
        let f = replays_exactly("scene-lost", &spec);
        assert!(f.result.tracking_only >= 4, "{:?}", f.result);
    }

    #[test]
    fn replaying_all_frames_gives_a_frame_without_a_gate_the_basis_and_erosion_of_the_pass() {
        // A pass tracked on the scene with a late, loose mask. Frames the live run skipped as newer
        // have no gate: drop the gates of frames 20-24 to make the replay decide for them.
        let scene = orbit_scene();
        let spec = RunSpec::new(&scene, MockObject::Canister, SceneChoice::ScannerMoves, 3, 2);
        let finished = run_full(&spec);
        assert!(finished.result.scene_frames > 30 && finished.result.object_frames == 0, "{:?}", finished.result);
        let before = finished.capture.lock().unwrap().live_masks.len();
        finished.capture.lock().unwrap().live_masks.retain(|e| !matches!(e, LiveMaskEvent::Gate { frame_index, .. } if (20..=24).contains(frame_index)));
        assert_eq!(finished.capture.lock().unwrap().live_masks.len(), before - 5);
        let dir = temp("replay-all");
        save_pass(&scene, &finished, &dir, 1);
        let r = crate::replay::replay_pass(&dir, 1, crate::replay::ReplayFrames::All).unwrap();
        let c = r.comparison.expect("a comparison");
        // The frames without a gate follow the scene basis with the age erosion (the tracker saw the
        // whole frame live); on the object basis with no erosion the cut would have been its depth.
        assert!(c.max_translation_mm < 0.05 && c.max_rotation_deg < 0.01 && c.state_differs == 0, "{c:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_pass_that_switches_its_basis_replays_exactly_and_records_what_each_frame_used() {
        let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
        let scene = SimScene::new("turn", config, MockMotion { turntable_step_rad: 1.2f32.to_radians(), period_ms: 66, ..Default::default() }, 45);
        // Automatic on a turntable pass starts on the object and stays there.
        let f = replays_exactly("auto-turntable", &RunSpec::new(&scene, MockObject::Vase, SceneChoice::Automatic, 1, 0));
        assert!(f.result.object_frames > 20, "{:?}", f.result);
        // The turntable filter gets the whole frame (it finds the table there); the mask only
        // narrows what is fused. Before, the cut alone went in and nothing aligned.
        assert!(f.result.aligned > 35 && f.result.pose_max_mm < 1.0 && f.result.rot_max_deg < 0.5, "{:?}", f.result);
        // A turntable pass cannot track on the whole frame (the turntable filter finds its volume
        // itself): "Scanner moves" stays on the object there.
        let f = replays_exactly("turntable-scene-choice", &RunSpec::new(&scene, MockObject::Vase, SceneChoice::ScannerMoves, 1, 0));
        assert!(f.result.object_frames > 20 && f.result.scene_frames == 0, "{:?}", f.result);
        // The user changes the choice in the middle of a handheld pass: the recorded decision of
        // each frame is what the replay follows. From the whole scene to the object works (the
        // object is part of a model made from whole frames) and tracking holds through the switch.
        let bases_of = |f: &Finished| -> Vec<TrackBasis> {
            f.capture
                .lock()
                .unwrap()
                .live_masks
                .iter()
                .filter_map(|e| match e {
                    LiveMaskEvent::Gate { decision, basis, .. } if *decision != GateDecision::Hold => Some(*basis),
                    _ => None,
                })
                .collect()
        };
        let mut spec = RunSpec::new(&orbit_scene(), MockObject::Vase, SceneChoice::ScannerMoves, 1, 0);
        spec.switch_at = Some((24, SceneChoice::ObjectMoves));
        let f = replays_exactly("switch-to-object", &spec);
        let bases = bases_of(&f);
        let at = bases.iter().position(|b| *b == TrackBasis::Object).expect("the switch is recorded");
        assert!(at > 5 && bases[..at].iter().all(|b| *b == TrackBasis::Scene) && bases[at..].iter().all(|b| *b == TrackBasis::Object), "{bases:?}");
        assert!(f.result.aligned >= 36 && f.result.lost == 0 && f.result.pose_max_mm < 3.0, "tracking holds through the switch: {:?}", f.result);
        // From the object to the whole scene does not: the model has no background, a whole frame
        // finds about the object's share of it (below the inlier ratio) and the pass would be lost
        // (22 of 40 frames aligned in the first version). The pass stays on the object, also with
        // Automatic, and the replay follows.
        for (name, start, then) in [("stay-object", SceneChoice::ObjectMoves, SceneChoice::ScannerMoves), ("stay-object-auto", SceneChoice::ObjectMoves, SceneChoice::Automatic)] {
            let mut spec = RunSpec::new(&orbit_scene(), MockObject::Vase, start, 1, 0);
            spec.switch_at = Some((24, then));
            let f = replays_exactly(name, &spec);
            assert!(f.result.scene_frames == 0 && f.result.object_frames > 30, "{name}: {:?}", f.result);
            assert!(f.result.aligned >= 36 && f.result.lost == 0, "{name}: {:?}", f.result);
        }
    }

    /// A handheld pass that begins on the scene: the scanner orbits for 9 frames, then the user
    /// turns the object by hand in front of the still table and wall (frames 10-40, 1.2 deg a
    /// frame), then the scanner moves again (frames 41-85).
    fn hand_turn_scene() -> (Arc<SimScene>, MockMotion) {
        let config = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let motion = MockMotion { orbit_step_rad: 0.012, turntable_step_rad: 1.2f32.to_radians(), period_ms: 66, hand_turn: Some((10, 40)), ..Default::default() };
        (SimScene::new("hand turn", config, motion, 85), motion)
    }

    #[test]
    fn a_pass_that_moved_onto_a_hand_turned_object_stays_on_it_when_the_scanner_moves_again() {
        let (scene, motion) = hand_turn_scene();
        // The pass begins on the scene (Scanner moves); the user turns the object by hand and
        // chooses Object moves for it (the card says so); when the scanner moves again they leave
        // the choice on Automatic. The pose was moved onto the object by the turn (36 deg): the
        // table and wall in the model are off by that much, so a whole-frame registration cannot hold.
        let mut spec = RunSpec::new(&scene, MockObject::Block, SceneChoice::ScannerMoves, 0, 0);
        spec.switch_at = Some((10, SceneChoice::ObjectMoves));
        spec.switch_then = Some((41, SceneChoice::Automatic));
        let f = replays_exactly("hand-turn", &spec);
        let bases: Vec<(u64, TrackBasis)> = f
            .capture
            .lock()
            .unwrap()
            .live_masks
            .iter()
            .filter_map(|e| match e {
                LiveMaskEvent::Gate { frame_index, decision, basis, .. } if *decision != GateDecision::Hold => Some((*frame_index, *basis)),
                _ => None,
            })
            .collect();
        let at = bases.iter().position(|b| b.1 == TrackBasis::Object).expect("the pass moves onto the object");
        assert_eq!(bases[at].0, 10);
        assert!(bases[..at].iter().all(|b| b.1 == TrackBasis::Scene));
        // From there it stays on the object: the scanner's later moves cannot take it back.
        assert!(bases[at..].iter().all(|b| b.1 == TrackBasis::Object), "{bases:?}");
        assert_eq!(f.reported_basis, Some(TrackBasis::Object));
        // And the object keeps its place after the turn (judged against the truth; the pose is that
        // of the sensor in the object's own frame). Measured 17.4 mm and 1.05 deg at worst; on the
        // scene basis the tracker is lost within a few frames of the switch.
        let rows = f.capture.lock().unwrap().rows.clone();
        let errs: Vec<_> = pose_errors(&scene.config, &motion, &rows).into_iter().filter(|e| e.0 >= 41).collect();
        assert_eq!(errs.len(), 45, "every frame after the turn is aligned: {:?}", f.result);
        let worst = errs.iter().fold((0.0f32, 0.0f32), |a, e| (a.0.max(e.1), a.1.max(e.2)));
        assert!(worst.0 < 25.0 && worst.1 < 2.0, "after the turn the pose is off by {worst:?} (mm, deg)");
        assert_eq!(f.result.lost, 0, "{:?}", f.result);
    }

    /// Known failure (review of 2026-12-08, finding 1): Automatic, with no choice by the user, on a
    /// pass whose object is turned by hand after 9 frames of scanner motion. The detector switches
    /// to the object late, and the tracker is lost on the Block (26 of 85 frames aligned, none after
    /// frame 45). The pin of `track_basis_after` does not help: no frame was fused on the object
    /// before the switch. This is the test a fix of the switch (a pose hint, or a model rebased on
    /// the object, both in the tracker) has to turn green.
    #[test]
    #[ignore = "known failure: the detector's switch to a hand-turned object loses tracking (report 2026-12-08-ai-track-fixes.md section 4)"]
    fn automatic_follows_a_hand_turned_object() {
        let (scene, motion) = hand_turn_scene();
        let spec = RunSpec::new(&scene, MockObject::Block, SceneChoice::Automatic, 0, 0);
        let f = run_full(&spec);
        let rows = f.capture.lock().unwrap().rows.clone();
        let errs = pose_errors(&scene.config, &motion, &rows);
        let after = errs.iter().filter(|e| e.0 >= 41).count();
        assert!(f.result.aligned >= 80 && after >= 40 && f.result.lost <= 2, "Automatic lost the hand-turned Block: {:?}", f.result);
        let worst = errs.iter().filter(|e| e.0 >= 41).fold(0.0f32, |m, e| m.max(e.1));
        assert!(worst < 25.0, "after the turn the pose is off by {worst} mm");
    }

    /// What a pass that began on the scene does when the object is turned by hand: the user
    /// chooses Object moves at the first turned frame (frame 10: tracking holds, 85 of 85 frames),
    /// or Automatic finds the turn by itself (it does not: the detector switches only after 14-21
    /// deg of turn, and the object-only registration then fails against a model that holds the
    /// object at its old pose; Block 26 of 85, none after frame 45). See the report
    /// (2026-12-08-ai-track-fixes.md §4) and `automatic_follows_a_hand_turned_object`.
    /// `cargo test --release -p scancraft live_ai_truth -- --ignored --nocapture hand_turned_object`.
    #[test]
    #[ignore = "a measurement"]
    fn hand_turned_object() {
        let (scene, motion) = hand_turn_scene();
        type Case = (&'static str, SceneChoice, Option<(u64, SceneChoice)>, Option<(u64, SceneChoice)>);
        let cases: [Case; 3] = [
            ("Automatic", SceneChoice::Automatic, None, None),
            ("Scanner moves, Object moves from frame 10", SceneChoice::ScannerMoves, Some((10, SceneChoice::ObjectMoves)), None),
            ("Scanner moves, Object moves from frame 10, Automatic from frame 41", SceneChoice::ScannerMoves, Some((10, SceneChoice::ObjectMoves)), Some((41, SceneChoice::Automatic))),
        ];
        for (label, choice, switch, then) in cases {
            for object in [MockObject::Block, MockObject::Vase] {
                let mut spec = RunSpec::new(&scene, object, choice, 0, 0);
                spec.switch_at = switch;
                spec.switch_then = then;
                let f = run_full(&spec);
                let rows = f.capture.lock().unwrap().rows.clone();
                let errs = pose_errors(&scene.config, &motion, &rows);
                println!("{label} · {object:?}: {}", row("", &f.result));
                let by = |from: u64, to: u64| {
                    let e: Vec<_> = errs.iter().filter(|e| (from..=to).contains(&e.0)).collect();
                    (e.len(), e.iter().fold(0.0f32, |m, e| m.max(e.1)), e.iter().fold(0.0f32, |m, e| m.max(e.2)))
                };
                for (from, to) in [(1, 9), (10, 40), (41, 85)] {
                    let (n, mm, deg) = by(from, to);
                    println!("   frames {from}-{to}: {n} aligned, worst {mm:.1} mm / {deg:.2} deg");
                }
            }
        }
    }

    /// A preview runner that clicks `object` in frame 1 and sees frame 2, then a capture runner
    /// (a new one on the same state, as the app starts it) that steps and gates frames
    /// `from..=to`; the events the capture recorded.
    fn preview_click_then_capture(scene: &Arc<SimScene>, click: (f32, f32), lost: LostWindow, from: u64, to: u64) -> Vec<LiveMaskEvent> {
        let backend = TruthBackend::with_lost_window(Arc::clone(scene), 0, lost);
        let state = Arc::new(LiveAiState::with_backend(backend));
        state.set_lockstep(true);
        state.set_enabled(true);
        let (nx, ny) = click;
        let mut preview = crate::live_ai::LiveAiRunner::new(Arc::clone(&state));
        state.act(LiveAction::Include { nx, ny });
        for f in &scene.frames[..2] {
            preview.step(f.frame_index, f.timestamp_ms, f.color.as_ref().map(|c| &c.image));
        }
        drop(preview);
        let mut capture = crate::live_ai::LiveAiRunner::new(Arc::clone(&state));
        for f in &scene.frames[(from - 1) as usize..to as usize] {
            capture.step(f.frame_index, f.timestamp_ms, f.color.as_ref().map(|c| &c.image));
            capture.gate(f.depth.as_ref(), f.color.as_ref(), f.frame_index, f.timestamp_ms, true, None, None);
        }
        capture.take_recorded_events(0)
    }

    /// A click on the right-hand edge of the can in frame 1 (6 px inside it).
    fn click_near_the_edge_of_the_can(scene: &SimScene) -> (f32, f32) {
        let img = scene.image(1);
        let (w, h) = (img.width as usize, img.height as usize);
        let m = img.mask_of(MockObject::Canister, 0);
        let (cx, cy) = scene.click_on(MockObject::Canister, 1).map(|(x, y)| ((x * (w - 1) as f32) as usize, (y * (h - 1) as f32) as usize)).unwrap();
        let right = (cx..w).take_while(|&x| m[cy * w + x] > 0).last().unwrap();
        ((right - 6) as f32 / (w - 1) as f32, cy as f32 / (h - 1) as f32)
    }

    #[test]
    fn the_lock_from_live_preview_is_placed_on_the_object_in_the_captures_own_first_frame() {
        let config = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let scene = SimScene::new("moved", config, MockMotion { orbit_step_rad: 0.02, period_ms: 66, ..Default::default() }, 60);
        let (nx, ny) = click_near_the_edge_of_the_can(&scene);
        let (w, h) = (scene.image(1).width as f32 - 1.0, scene.image(1).height as f32 - 1.0);
        let on = |frame: u64, x: f32, y: f32| scene.image(frame).at((x * w).round() as u32, (y * h).round() as u32);
        assert_eq!(on(1, nx, ny), Some(MockObject::Canister));
        // The scanner moved between the click (frame 1) and the capture's first frame: the click's
        // coordinates no longer lie on the can, which is still in view.
        let start = (5..=56).find(|&f| on(f, nx, ny) != Some(MockObject::Canister) && scene.image(f).mask_of(MockObject::Canister, 0).iter().any(|&v| v > 0)).expect("the click misses the can in some frame");
        let events = preview_click_then_capture(&scene, (nx, ny), None, start, start + 4);
        let prompt = events.iter().find_map(|e| match e {
            LiveMaskEvent::Prompt { kind: scancraft_io::live_mask::PromptKind::Include, coords, frame_index, timestamp_ms, .. } => Some((*coords, *frame_index, *timestamp_ms)),
            _ => None,
        });
        let (coords, frame_index, timestamp_ms) = prompt.expect("the capture's record holds the inherited lock");
        assert_eq!(frame_index, start, "stamped with the frame it was placed in");
        assert_eq!(timestamp_ms, scene.frames[(start - 1) as usize].timestamp_ms);
        assert_eq!(on(frame_index, coords[0], coords[1]), Some(MockObject::Canister), "{coords:?} lies on the can in frame {frame_index}");
    }

    #[test]
    fn a_lock_without_a_mask_in_the_capture_is_recorded_as_it_was_clicked() {
        let config = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let scene = SimScene::new("lost", config, MockMotion { orbit_step_rad: 0.015, period_ms: 66, ..Default::default() }, 60);
        let (nx, ny) = scene.click_on(MockObject::Canister, 1).unwrap();
        // The AI reports the object lost for the whole capture: no mask to place the lock with.
        let events = preview_click_then_capture(&scene, (nx, ny), Some((30, 60)), 30, 60);
        let prompts: Vec<_> = events.iter().filter_map(|e| match e {
            LiveMaskEvent::Prompt { kind: scancraft_io::live_mask::PromptKind::Include, coords, frame_index, timestamp_ms, .. } => Some((*coords, *frame_index, *timestamp_ms)),
            _ => None,
        }).collect();
        assert_eq!(prompts.len(), 1, "{events:?}");
        assert_eq!((prompts[0].0[0], prompts[0].0[1]), (nx, ny));
        assert_eq!((prompts[0].1, prompts[0].2), (1, scene.frames[0].timestamp_ms), "the click's own frame and time");
    }

    #[test]
    fn the_deepest_point_of_a_mask_is_inside_it_also_when_the_centre_is_not() {
        // A "C": its centroid lies in the opening.
        let (w, h) = (40usize, 40usize);
        let mut data = vec![0u8; w * h];
        for y in 5..35 {
            for x in 5..35 {
                let inner = (13..35).contains(&x) && (13..27).contains(&y);
                if !inner {
                    data[y * w + x] = 255;
                }
            }
        }
        let mask = Mask2D { width: w as u32, height: h as u32, data };
        let (nx, ny) = crate::live_ai::deepest_point(&mask).unwrap();
        let (x, y) = ((nx * (w - 1) as f32).round() as usize, (ny * (h - 1) as f32).round() as usize);
        assert!(mask.data[y * w + x] > 0, "({x}, {y}) is outside");
        // Well inside: no background pixel within 4 px (the bars are 8 px thick), where the pixel
        // nearest the centroid (the old anchor) lies in the opening or on an edge.
        let near_background = (0..h).any(|j| (0..w).any(|i| mask.data[j * w + i] == 0 && (i as f32 - x as f32).hypot(j as f32 - y as f32) < 4.0));
        assert!(!near_background, "({x}, {y}) is close to the edge");
        assert!(crate::live_ai::deepest_point(&Mask2D { width: 4, height: 4, data: vec![0; 16] }).is_none());
    }

    #[test]
    fn a_continued_pass_keeps_the_basis_its_model_was_made_on() {
        let scene = orbit_scene();
        // The first capture tracks on the object (Object moves); the user then picks Scanner
        // moves and continues the pass. The model holds no background: a whole-frame registration
        // would find only the object's share of it.
        let run = |basis: ContinueBasis| {
            let mut spec = RunSpec::new(&scene, MockObject::Vase, SceneChoice::ObjectMoves, 1, 0);
            spec.continue_at = Some(Continue { frame: 22, choice: SceneChoice::ScannerMoves, basis });
            run_full(&spec)
        };
        for basis in [ContinueBasis::Reported, ContinueBasis::FromRecord] {
            let f = run(basis);
            assert_eq!(f.reported_basis, Some(TrackBasis::Object), "{basis:?}");
            let r = &f.result;
            assert!(r.scene_frames == 0 && r.object_frames > 30, "{basis:?}: every masked frame stays on the object: {r:?}");
            assert!(r.aligned >= 36 && r.lost == 0 && r.pose_max_mm < 3.0, "{basis:?}: {r:?}");
        }
        // Without it (what Continue Pass did before) the continued capture registers whole frames
        // against the object-only model.
        let r = run(ContinueBasis::Nothing).result;
        assert!(r.scene_frames > 10 && (r.aligned < 36 || r.lost > 0), "{r:?}");
    }

    /// The reviewer's scenarios of 2026-12-28 end to end (findings 1 and 2, report
    /// `docs/reports/2026-12-28-live-fixes.md`): a pass captured on uneven frame times (the POP
    /// 4's pairs, +56 ms and +255 ms apart) with the object lost in the middle and at the end,
    /// then replayed exactly and tracked again. The replay must move the masks as the live run
    /// did and fuse the same frames: no held frame gets into the cloud. On the old code the
    /// gates were placed by interpolating milliseconds and the pose history was keyed by device
    /// time, so both checks fail there.
    #[test]
    fn uneven_frames_with_a_lost_object_replay_and_track_again_like_live() {
        let config = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let motion = MockMotion { orbit_step_rad: 0.012, period_ms: 66, uneven_period_ms: Some((56, 255)), ..Default::default() };
        let scene = SimScene::new("uneven lost", config, motion, 60);
        let mut spec = RunSpec::new(&scene, MockObject::Vase, SceneChoice::ScannerMoves, 3, 0);
        spec.click_frame = 3;
        spec.lost_windows = vec![(20, 26), (52, 60)];
        let finished = run_full(&spec);
        let dir = temp("uneven-lost");
        save_pass(&scene, &finished, &dir, 1);
        // The gates of the live run and the frames they held or only steered.
        let log = finished.capture.lock().unwrap();
        let gates: Vec<(u64, GateDecision)> = log
            .live_masks
            .iter()
            .filter_map(|e| match e {
                LiveMaskEvent::Gate { frame_index, decision, .. } => Some((*frame_index, *decision)),
                _ => None,
            })
            .collect();
        let live_ms: std::collections::HashSet<u64> = log.rows.iter().map(|r| r.device_ms).collect();
        let live_rows = log.rows.len();
        drop(log);
        let first_masked = gates.iter().find(|(_, d)| *d == GateDecision::Masked).map(|(l, _)| *l).expect("masked frames");
        assert!(gates.iter().any(|(l, d)| *l > first_masked && *l < 52 && *d != GateDecision::Masked), "a loss in the middle: {gates:?}");
        assert!(matches!(gates.last(), Some((_, d)) if *d != GateDecision::Masked), "a loss at the end: {gates:?}");
        // The simulator stamps every frame with its live number, so a gate names an exact time.
        let ts_of: std::collections::HashMap<u64, u64> = scene.frames.iter().map(|f| (f.frame_index, f.timestamp_ms)).collect();
        let held_ts: std::collections::HashSet<u64> = gates.iter().filter(|(_, d)| *d == GateDecision::Hold).filter_map(|(l, _)| ts_of.get(l).copied()).collect();
        let not_fused_ts: std::collections::HashSet<u64> = gates.iter().filter(|(_, d)| *d != GateDecision::Masked).filter_map(|(l, _)| ts_of.get(l).copied()).collect();
        assert!(not_fused_ts.len() >= 10, "pre-click, mid and trailing frames not fused live: {}", not_fused_ts.len());
        // Exact replay: the same frames, moved as live moved them.
        let r = crate::replay::replay_pass(&dir, 1, crate::replay::ReplayFrames::Logged).unwrap();
        assert!(r.ai_masked_sessions.is_empty(), "the masks were recorded");
        let c = r.comparison.expect("a comparison");
        println!("exact replay against live: {c:?}");
        assert_eq!((r.rows.len(), r.missing), (live_rows, 0));
        assert!(c.max_translation_mm < 0.05 && c.max_rotation_deg < 0.01 && c.state_differs == 0, "the replay must move as live did: {c:?}");
        r.tracker.flush();
        let live = finished.tracker.lock().unwrap();
        live.flush();
        assert_eq!(r.tracker.fused_points().len(), live.fused_points().len(), "the same points fused");
        drop(live);
        // Tracked again (what Track Again runs: every frame, the gates filled in): every frame
        // the live run fused is fused again, and no held or track-only frame gets into the cloud.
        let again = crate::replay::replay_pass_tuned(&dir, 1, crate::replay::ReplayFrames::All, &crate::replay::ReplayTuning { fill_gates: true, ..Default::default() }).unwrap();
        let again_ms: std::collections::HashSet<u64> = again.rows.iter().map(|r| r.device_ms).collect();
        println!("live fused {} frames, tracked again {}; held live {}", live_ms.len(), again_ms.len(), held_ts.len());
        assert!(live_ms.iter().all(|ms| again_ms.contains(ms)), "every frame the live run fused is fused again: {:?}", again.skipped);
        assert!(again.rows.iter().all(|r| !not_fused_ts.contains(&r.device_ms)), "no held frame gets into the cloud: {:?}", again.skipped);
        assert!(again.skipped.get("held by the object mask").copied().unwrap_or(0) >= held_ts.len(), "the held frames are held again: {:?}", again.skipped);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Builds a pass in which the live worker processed only every `step`-th frame (the computer
    /// skipped the others while the AI was on): the recording holds every frame, but only the
    /// processed ones have a tracking row, a gate and a mask event. Each mask is the exact
    /// silhouette of `object` in the frame it answers (no AI lag). `drop_record`: a skipped
    /// frame whose record the disk lost (the recording holds one frame fewer than the live
    /// numbers count, so the stretch around it cannot be counted onto live numbers). What Track
    /// Again then does with the frames in between is what the test measures.
    fn pass_with_skipped_frames(name: &str, scene: &Arc<SimScene>, object: MockObject, step: u64, basis: TrackBasis, drop_record: Option<u64>) -> std::path::PathBuf {
        use scancraft_driver::mock::{encode_main_record, encode_rgb_record, MOCK_CALIBRATION_FILE, MOCK_STREAM_FORMAT};
        use scancraft_io::capture::{CaptureSegment, TrackRow};
        use scancraft_io::live_mask::encode_mask_rle;
        let dir = temp(name);
        let pass = dir.join(scancraft_io::project::pass_dir(1));
        std::fs::create_dir_all(&pass).unwrap();
        let kept = |f: &&SensorFrame| Some(f.frame_index) != drop_record;
        let main: Vec<u8> = scene.frames.iter().filter(kept).flat_map(encode_main_record).collect();
        let rgb: Vec<u8> = scene.frames.iter().filter(kept).filter_map(|f| f.color.as_ref()).flat_map(encode_rgb_record).collect();
        std::fs::write(pass.join("raw.bin"), &main).unwrap();
        std::fs::write(pass.join("raw_rgb.bin"), &rgb).unwrap();
        let mut log = CaptureLog::default();
        log.calibration = vec![(MOCK_CALIBRATION_FILE.into(), serde_json::to_vec_pretty(&MockDevice::calibration()).unwrap())];
        log.record.calibration = vec![MOCK_CALIBRATION_FILE.into()];
        log.record.raw_main = Some("raw.bin".into());
        log.record.raw_rgb = Some("raw_rgb.bin".into());
        log.record.scan_config = serde_json::to_value(&scene.config).unwrap();
        log.record.settings = serde_json::json!({ "live_ai_segment": true, "min_mm": 150.0, "max_mm": 600.0 });
        log.record.captures.push(CaptureSegment {
            recorded: Some(true),
            rgb_recorded: Some(true),
            live_ai: true,
            scan_config: log.record.scan_config.clone(),
            settings: log.record.settings.clone(),
            stream: serde_json::json!({ "format": MOCK_STREAM_FORMAT }),
            ..Default::default()
        });
        for f in &scene.frames {
            if (f.frame_index - 1) % step != 0 {
                continue; // the live worker never looked at this frame: no row, no gate, no mask
            }
            let img = scene.image(f.frame_index);
            log.rows.push(TrackRow {
                segment: 0,
                frame: f.frame_index,
                device_ms: f.timestamp_ms,
                host_ms: f.timestamp_ms,
                state: "tracking".into(),
                ..Default::default()
            });
            log.live_masks.push(LiveMaskEvent::Mask {
                segment: 0,
                seq: f.frame_index,
                device_index: f.frame_index,
                timestamp_ms: f.timestamp_ms,
                tracking: true,
                iou: 0.95,
                width: img.width,
                height: img.height,
                mask_rle: encode_mask_rle(&img.mask_of(object, 0)),
            });
            log.live_masks.push(LiveMaskEvent::Gate {
                segment: 0,
                frame_index: f.frame_index,
                decision: GateDecision::Masked,
                mask_device_index: f.frame_index,
                mask_seq: f.frame_index,
                erode_px: crate::live_ai::age_erode_radius(0, false, img.width) as u8,
                basis,
            });
        }
        crate::capture::write(&dir, 1, &mut log).unwrap();
        dir
    }

    /// Review of 2026-12-28 (second run), HIGH finding: Track Again filled in the frames the
    /// live worker skipped with a neighbour's mask laid UNMOVED on the new picture — a skipped
    /// frame has no live frame number (no row, no gate, and no gate needed counting), so the
    /// pose warp was None and the age 0 — and fused whatever the old mask happened to cover.
    /// The mask must be MOVED onto the skipped frame (and its age counted): by its counted live
    /// number where the recording counts onto the live numbers, and by device time from a
    /// fallback pose history where it does not (a dropped record, the trailing frames).
    ///
    /// Without the fix every scenario scores off_object 3341 (2009 of them on the neighbouring
    /// objects) of ~1.62 M fused points; with it a few hundred boundary points remain.
    #[test]
    fn track_again_moves_a_neighbours_mask_onto_the_frames_the_live_worker_skipped() {
        for (name, motion, drop_record) in [
            ("even", MockMotion { orbit_step_rad: 0.02, period_ms: 66, ..Default::default() }, None),
            ("uneven", MockMotion { orbit_step_rad: 0.02, period_ms: 66, uneven_period_ms: Some((56, 255)), ..Default::default() }, None),
            // A skipped frame's record lost: the stretch around it cannot be counted onto live
            // numbers, so its frames fall back to the device-time warp (all gates are Masked,
            // so they are filled in, not held).
            ("dropped record", MockMotion { orbit_step_rad: 0.02, period_ms: 66, ..Default::default() }, Some(30)),
        ] {
            let config = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
            let scene = SimScene::new("skipped frames", config, motion, 60);
            let dir = pass_with_skipped_frames(&format!("skipped-{name}"), &scene, MockObject::Vase, 4, TrackBasis::Scene, drop_record);
            let r = crate::replay::replay_pass_tuned(&dir, 1, crate::replay::ReplayFrames::All, &crate::replay::ReplayTuning { fill_gates: true, ..Default::default() }).unwrap();
            // The skipped frames were filled in (fused), not held: 45 of the 60 frames have no row.
            let fused_ms: std::collections::HashSet<u64> = r.rows.iter().map(|row| row.device_ms).collect();
            let skipped: Vec<&SensorFrame> = scene.frames.iter().filter(|f| (f.frame_index - 1) % 4 != 0 && Some(f.frame_index) != drop_record).collect();
            let fused_skipped = skipped.iter().filter(|f| fused_ms.contains(&f.timestamp_ms)).count();
            println!("{name}: {fused_skipped} of {} skipped frames fused, {:?}", skipped.len(), r.skipped);
            assert_eq!(fused_skipped, skipped.len(), "{name}: every skipped frame is filled in: {:?}", r.skipped);
            let mut out = RunResult { frames: scene.frames.len(), ..Default::default() };
            score_tracking(&scene.config, &scene.motion, MockObject::Vase, &r.rows, &r.tracker, &mut out);
            println!("{name}: tracked again {out:?}");
            assert!(out.aligned > 40, "{name}: the pass tracked: {out:?}");
            // The mask moved onto each skipped frame: only boundary points lie off the object.
            // Unmoved (the fault), a third of the skipped frames' points land off it.
            assert!(out.off_object < 1000 && out.on_other_objects < 400, "{name}: the old mask lay unmoved on the skipped frames: {out:?}");
            let _ = std::fs::remove_dir_all(&dir);
        }
    }
}
