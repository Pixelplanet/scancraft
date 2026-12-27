//! The colour feature search must not change what a pass computes. The same simulated Color pass
//! runs through `PassPipeline::process` (sequential: every frame's features found in place) and
//! through `ParallelFrames` + `process_prepared` / `process_object` (the pool finds the picture-only
//! part — greyscale, corners, descriptors — ahead, as while frames wait for the live AI mask,
//! `apps/scancraft/src/mask_wait.rs`). Both ways must give identical tracking and fusion results,
//! with the object mask (`process_object`) and without it.

use scancraft_core::frame::*;
use scancraft_core::prof;
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{pipeline_with, ParallelFrames, PipelineOptions};
use scancraft_slam::Tracker;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

/// The prof table is process-wide: runs that read it serialize on this lock (tests in this binary
/// run on several threads).
static RUN_LOCK: Mutex<()> = Mutex::new(());

const FRAMES: u64 = 40;

fn config() -> ScanConfig {
    ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, tracking: TrackingMode::Color, ..ScanConfig::default() }
}

/// The hand-turned desk scene: a smooth textured vase turned by hand in front of a static
/// scanner, with the static table and wall behind it (the app's `turned_by_hand`). A coarse texture
/// gives few corners.
fn motion(texture_cell_mm: f32) -> MockMotion {
    MockMotion {
        turntable_step_rad: 1.0f32.to_radians(),
        period_ms: 60,
        hand_turn: Some((1, 100_000)),
        orbit_step_rad: 0.0,
        smooth_textured_vase: true,
        texture_cell_mm,
        texture_contrast: 0.6,
        camera_distance_mm: Some(330.0),
        ..Default::default()
    }
}

fn frames(texture_cell_mm: f32) -> Vec<SensorFrame> {
    let config = config();
    let motion = motion(texture_cell_mm);
    (1..=FRAMES).map(|i| MockDevice::scan_frame(&config, &motion, i)).collect()
}

/// A stand-in for the AI's mask: the ellipse around the image centre the turned vase fills, in
/// normalized coordinates, so it fits the depth image and the colour picture alike. `size` 1 is the
/// whole vase.
fn inside(nx: f32, ny: f32, size: f32) -> bool {
    (nx / 0.31).powi(2) + (ny / 0.39).powi(2) <= size * size
}

/// The depth cut `process_object` asks for: the depth image with everything off the object
/// zeroed. `None` never happens here (the ellipse always leaves pixels).
fn cut(depth: &DepthMap, size: f32) -> Option<DepthMap> {
    let mut cut = depth.clone();
    for y in 0..depth.height {
        for x in 0..depth.width {
            let nx = (x as f32 + 0.5) / depth.width as f32 - 0.5;
            let ny = (y as f32 + 0.5) / depth.height as f32 - 0.5;
            if !inside(nx, ny, size) {
                cut.data[(y * depth.width + x) as usize] = 0;
            }
        }
    }
    Some(cut)
}

/// The mask's coarse area, for the tracker's beside-object check, at the colour picture's size.
fn area(frame: &SensorFrame, size: f32) -> Arc<scancraft_color::ObjectArea> {
    let camera = frame.color.as_ref().and_then(|c| c.camera.as_deref()).expect("a colour camera");
    let (w, h) = (camera.width as usize, camera.height as usize);
    let mask: Vec<u8> = (0..w * h)
        .map(|i| {
            let nx = (i % w) as f32 / w as f32 - 0.5;
            let ny = (i / w) as f32 / h as f32 - 0.5;
            if inside(nx + 0.5 / w as f32, ny + 0.5 / h as f32, size) { 255 } else { 0 }
        })
        .collect();
    Arc::new(scancraft_color::ObjectArea::of(&mask, w as u32, h as u32))
}

#[derive(Debug, PartialEq)]
struct Row {
    state: String,
    pose: [u32; 7],
    inliers: usize,
    keyframe: Option<u64>,
}

/// One pass over the frames, sequentially (`pool` false: every frame measured in place) or
/// through the frame pool (`pool` true: the picture-only work found ahead). `mask` cuts every
/// frame to an object of that size, as the live AI mask does. Returns the tracking rows, the fused points as
/// a sorted set and the prof report.
fn run(pool: bool, mask: Option<f32>, frames: &[SensorFrame]) -> (Vec<Row>, Vec<[f32; 3]>, Vec<(&'static str, u64, f64)>) {
    let options = PipelineOptions { colour_ahead: true, ..Default::default() };
    let mut pipeline = pipeline_with(&config(), 150.0, 600.0, &options).expect("colour pipeline");
    let mut tracker = Tracker::new();
    let (masked, size) = (mask.is_some(), mask.unwrap_or(1.0));
    let area = area(&frames[0], size);
    let cut = |d: &DepthMap| cut(d, size);
    let mut rows = Vec::new();
    let mut record = |status: Option<scancraft_slam::TrackingStatus>, tracker: &Tracker| {
        if let Some(s) = status {
            let p = s.current_pose;
            rows.push(Row {
                state: format!("{:?}", s.state),
                pose: [p.translation.x, p.translation.y, p.translation.z, p.rotation.x, p.rotation.y, p.rotation.z, p.rotation.w].map(f32::to_bits),
                inliers: s.inliers,
                keyframe: s.keyframe,
            });
        }
        let _ = tracker;
    };
    prof::set_enabled(true);
    prof::take_report();
    if pool {
        let prep = pipeline.preparer(false).expect("a preparer");
        let mut pool = ParallelFrames::new(prep, 2, 8, "test-colour");
        let mut queue: VecDeque<SensorFrame> = frames.iter().cloned().collect();
        while !queue.is_empty() || pool.inflight() > 0 {
            while !queue.is_empty() && pool.inflight() < pool.window() {
                pool.try_submit(queue.pop_front().unwrap()).unwrap();
            }
            let input = pool.next().expect("a prepared frame");
            let status = if masked {
                pipeline.process_object(&input.frame, input.prepared, &cut, Some(Arc::clone(&area)), true, &mut tracker)
            } else {
                match input.prepared {
                    Some(prepared) => pipeline.process_prepared(&input.frame, prepared, &mut tracker),
                    None => pipeline.process(&input.frame, &mut tracker),
                }
            };
            record(status, &tracker);
        }
    } else {
        for f in frames {
            let status = if masked {
                pipeline.process_object(f, None, &cut, Some(Arc::clone(&area)), true, &mut tracker)
            } else {
                pipeline.process(f, &mut tracker)
            };
            record(status, &tracker);
        }
    }
    let report = prof::take_report();
    prof::set_enabled(false);
    tracker.flush();
    tracker.take_new_points();
    let mut fused: Vec<[f32; 3]> = tracker.fused_points().iter().map(|p| p.position).collect();
    fused.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])).then(a[2].total_cmp(&b[2])));
    (rows, fused, report)
}

fn span_calls(report: &[(&'static str, u64, f64)], name: &str) -> u64 {
    report.iter().find(|(n, _, _)| *n == name).map_or(0, |(_, n, _)| *n)
}

/// With and without the object mask, the pool must compute what the sequential pipeline computes.
#[test]
fn the_pool_computes_what_the_sequential_pipeline_does() {
    let _lock = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let frames = frames(6.0);
    for masked in [false, true] {
        let (seq_rows, seq_fused, seq_report) = run(false, masked.then_some(1.0), &frames);
        assert!(seq_rows.iter().any(|r| r.inliers > 0), "masked={masked}: the scene tracked nothing: {seq_rows:?}");
        assert!(!seq_fused.is_empty(), "masked={masked}: the scene fused no points");
        // Sequential: every frame's features are found in place.
        assert_eq!(span_calls(&seq_report, "color.detect_in_place"), span_calls(&seq_report, "color.detect"), "masked={masked}");
        let (pool_rows, pool_fused, pool_report) = run(true, masked.then_some(1.0), &frames);
        assert_eq!(seq_rows, pool_rows, "masked={masked}: the tracking rows differ");
        assert_eq!(seq_fused, pool_fused, "masked={masked}: the fused points differ");
        if masked {
            // Masked, a frame needs the widened detector settings, which is what the pool
            // prepares: some frames' features were found ahead, not in place.
            let ahead = span_calls(&pool_report, "color.detect") - span_calls(&pool_report, "color.detect_in_place");
            assert!(ahead > 0, "masked: no frame used the features found ahead: {pool_report:?}");
        }
    }
}

/// On a small object most pictures are short of inliers and are searched with the lowered
/// threshold. The pool must search with that one then: a recorded hand-turned pass had 85 % of its
/// pictures searched twice, once ahead with settings no picture needed (2026-12-27).
#[test]
fn a_small_object_is_searched_ahead_with_the_settings_it_needs() {
    let _lock = RUN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let frames = frames(20.0);
    let (seq_rows, seq_fused, _) = run(false, Some(0.6), &frames);
    let placed = seq_rows.iter().filter(|r| r.inliers > 0).count();
    assert!(placed * 2 > frames.len(), "only {placed} pictures were placed");
    let (rows, fused, report) = run(true, Some(0.6), &frames);
    assert_eq!(seq_rows, rows, "the tracking rows differ");
    assert_eq!(seq_fused, fused, "the fused points differ");
    let twice = span_calls(&report, "color.detect_in_place");
    println!("{twice} of {} pictures searched on their turn", frames.len());
    // The pool runs up to 8 pictures ahead, so the first ones and those after a change still are.
    assert!(twice * 2 < frames.len() as u64, "{twice} of {} pictures were searched on their turn", frames.len());
}
