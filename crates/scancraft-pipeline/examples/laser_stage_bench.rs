//! Per-stage profile of the laser-line frame pipeline and, with `--parallel`, of the threaded
//! frame pipeline compared with the sequential one (same synthetic frames, same tracker).
//!
//! `cargo run --release -p scancraft-pipeline --example laser_stage_bench [frames] [--parallel]`
//!
//! The frames are synthetic but POP 4 shaped: 1280 x 1024 rectified IR pairs of a plane at
//! 300 mm with 12 + 12 cross lines (Gaussian profile, 1.2 px sigma) and eight retro-reflective
//! marker discs. This is the scene the live laptop spends its frame time on; the real numbers
//! come from `proc_ms` in a pass's `tracking.csv`.

use glam::Vec3;
use scancraft_core::frame::*;
use scancraft_core::{RawCamera, StereoRectification};
use scancraft_laser::planes::{LaserPlane, LaserPlaneSet};
use scancraft_laser::{chains, steger, stereo, LaserLineDepth, LaserParams, PairingMode, Pattern};
use scancraft_pipeline::{pipeline_with, LaserPlanesChoice, PipelineOptions};
use std::sync::Arc;
use std::time::Instant;

const W: usize = 1280;
const H: usize = 1024;
const FX: f64 = 1000.0;
const CX: f64 = 640.0;
const CY: f64 = 512.0;
const BASELINE: f64 = 53.0;
const Z_MM: f64 = 300.0;

/// Raw cameras whose rectification is the identity: the synthetic images are already in the
/// rectified geometry, but the frames are marked raw like the laser stream's are (the marker
/// detector then takes its laser-mode path with line suppression and dim-marker limits).
fn raw_camera() -> RawCamera {
    RawCamera { fx: FX, fy: FX, cx: CX, cy: CY, distortion: [0.0; 5], raw_to_rectified: [FX, 0.0, CX, 0.0, FX, CY, 0.0, 0.0, 1.0] }
}

fn rig() -> Arc<StereoRig> {
    Arc::new(StereoRig {
        width: W as u32,
        height: H as u32,
        intrinsics: PinholeIntrinsics { fx: FX as f32, fy: FX as f32, cx: CX as f32, cy: CY as f32 },
        baseline_mm: BASELINE as f32,
        disparity_offset_px: 0.0,
        calibration_set: "bench".into(),
        rectification: Some(StereoRectification { left: raw_camera(), right: raw_camera(), right_cx: CX }),
    })
}

/// Marker centres in the left image: picked clear of the lines (the detector's dark-ring test
/// would reject a disc cut by a line in these rectified, line-suppression-free frames).
const MARKERS: [(f64, f64); 8] = [(380.0, 300.0), (560.0, 740.0), (900.0, 220.0), (1080.0, 640.0), (260.0, 520.0), (760.0, 460.0), (1180.0, 880.0), (480.0, 120.0)];

fn add_line(img: &mut [u8], v: usize, uc: f64) {
    let sigma = 1.2f64;
    let u0 = (uc - 4.0).floor().max(0.0) as usize;
    let u1 = ((uc + 4.0).ceil() as usize).min(W - 1);
    for u in u0..=u1 {
        let d = u as f64 - uc;
        let add = (210.0 * (-(d * d) / (2.0 * sigma * sigma)).exp()) as u8;
        let p = &mut img[v * W + u];
        *p = p.saturating_add(add);
    }
}

fn add_disc(img: &mut [u8], cu: f64, cv: f64, r: f64) {
    let r2 = r * r;
    let (u0, u1) = ((cu - r - 1.0).max(0.0) as usize, ((cu + r + 1.0) as usize).min(W - 1));
    let (v0, v1) = ((cv - r - 1.0).max(0.0) as usize, ((cv + r + 1.0) as usize).min(H - 1));
    for v in v0..=v1 {
        for u in u0..=u1 {
            let d2 = (u as f64 - cu).powi(2) + (v as f64 - cv).powi(2);
            if d2 <= r2 {
                img[v * W + u] = 240;
            }
        }
    }
}

/// One synthetic stereo pair: both cameras see the same cross-line pattern on a plane at `z`,
/// the right image shifted by the plane's disparity; `shift_px` slides the pattern (frames of a
/// moving scanner look different to the marker tracker's repeat check).
fn scene(z: f64, shift_px: f64) -> (Vec<u8>, Vec<u8>) {
    let d = FX * BASELINE / z;
    let mut left = vec![16u8; W * H];
    let mut right = vec![16u8; W * H];
    for (img, du) in [(&mut left, shift_px), (&mut right, shift_px - d)] {
        for (family, slope) in [0.85f64, -0.85f64].into_iter().enumerate() {
            for k in 0..12 {
                let u0 = CX + (k as f64 - 5.5) * 70.0 + du + if family == 1 { 35.0 } else { 0.0 };
                for v in 0..H {
                    let uc = u0 + slope * (v as f64 - CY);
                    if uc > 2.0 && uc < (W - 2) as f64 {
                        add_line(img, v, uc);
                    }
                }
            }
        }
        for &(u, v) in &MARKERS {
            add_disc(img, u + du, v, 5.0);
        }
    }
    (left, right)
}

fn frame(index: u64, z: f64, shift_px: f64, rig: &Arc<StereoRig>) -> SensorFrame {
    let (left, right) = scene(z, shift_px);
    let img = |data: Vec<u8>| RgbImage { width: W as u32, height: H as u32, channels: 1, data };
    let mut f = SensorFrame::new(index, index * 35);
    f.ir = Some(IrImages { left: img(left), right: Some(img(right)), rectified: false, rig: Some(rig.clone()) });
    f
}

/// The light planes the scene's lines lie on: each line and the projector centre (between the
/// cameras) span one plane.
fn scene_planes(z: f64) -> LaserPlaneSet {
    let projector = Vec3::new((BASELINE / 2.0) as f32, 0.0, 0.0);
    let mut planes = Vec::new();
    for (family, slope) in [(1i8, 0.85f64), (-1i8, -0.85f64)] {
        for k in 0..12 {
            let u0 = CX + (k as f64 - 5.5) * 70.0 + if family > 0 { 35.0 } else { 0.0 };
            let p = |v: f64| Vec3::new(((u0 + slope * (v - CY) - CX) * z / FX) as f32, ((v - CY) * z / FX) as f32, z as f32);
            let (a, b) = (p(CY - 150.0) - projector, p(CY + 150.0) - projector);
            let n = a.cross(b).normalize();
            planes.push(LaserPlane { normal: n.to_array(), offset: n.dot(projector), family, support: 12 });
        }
    }
    LaserPlaneSet { planes }
}

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    v.get(v.len() / 2).copied().unwrap_or(0.0)
}

fn report(name: &str, mut v: Vec<f64>) {
    v.sort_by(f64::total_cmp);
    if v.is_empty() {
        println!("{name:<28} (no samples)");
        return;
    }
    let p = |q: f64| v[((v.len() - 1) as f64 * q) as usize];
    println!("{name:<28} median {:7.2} ms   p10 {:7.2}   p90 {:7.2}   ({} frames)", p(0.5), p(0.1), p(0.9), v.len());
}

fn main() {
    let mut args = std::env::args().skip(1);
    let frames: usize = args.next().and_then(|a| a.parse().ok()).unwrap_or(40);
    let parallel = std::env::args().any(|a| a == "--parallel");
    println!(
        "{} threads available; {} frames, {} mode",
        std::thread::available_parallelism().map(|n| n.get()).unwrap_or(0),
        frames,
        if parallel { "parallel" } else { "sequential profile" }
    );
    let rig = rig();
    // Stage timing on a still scene; full-pipeline timing on frames that differ (the marker
    // tracker skips a repeated IR pair).
    let still: Vec<SensorFrame> = (0..frames as u64).map(|i| frame(i, Z_MM, 0.0, &rig)).collect();
    let moving: Vec<SensorFrame> = (0..frames as u64).map(|i| frame(i, Z_MM, i as f64 * 2.5, &rig)).collect();

    if !parallel {
        let params = LaserParams::default();
        let mut t = [Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new()];
        for f in &still {
            let ir = f.ir.as_ref().unwrap();
            let s = Instant::now();
            let lp = steger::extract(&ir.left.data, W, H, &params.steger, 0);
            t[0].push(s.elapsed().as_secs_f64() * 1e3);
            let s = Instant::now();
            let rp = steger::extract(&ir.right.as_ref().unwrap().data, W, H, &params.steger, 0);
            t[1].push(s.elapsed().as_secs_f64() * 1e3);
            let s = Instant::now();
            let lc = chains::link(&lp, W, H, None, params.link_px, params.min_chain);
            t[2].push(s.elapsed().as_secs_f64() * 1e3);
            let s = Instant::now();
            let rc = chains::link(&rp, W, H, None, params.link_px, params.min_chain);
            t[3].push(s.elapsed().as_secs_f64() * 1e3);
            let geo = stereo::Rectified::from_rig(&rig);
            let s = Instant::now();
            let (cands, _) = stereo::candidates_with_rejects(&lc, &rc, &geo, params.z_min, params.z_max, params.min_chain / 2, true);
            t[4].push(s.elapsed().as_secs_f64() * 1e3);
            t[5].push(cands.len() as f64);
        }
        report("steger extract left", t[0].clone());
        report("steger extract right", t[1].clone());
        report("chains link left", t[2].clone());
        report("chains link right", t[3].clone());
        report("stereo candidates", t[4].clone());
        println!("{:<28} median {:.0} candidates per frame", "stereo candidates (count)", median(t[5].clone()));

        let mut lines_time = Vec::new();
        let mut cands_time = Vec::new();
        let mut depth = LaserLineDepth::with_planes(Pattern::Cross, scene_planes(Z_MM));
        depth.params.pairing = PairingMode::Planes;
        // One frame to load the (given) planes and pairings; the rest are measured.
        let lines0 = depth.candidates(&still[0]).unwrap();
        let _ = depth.process_prepared(&still[0], lines0);
        for f in &still {
            let s = Instant::now();
            let lines = depth.candidates(f).unwrap();
            cands_time.push(s.elapsed().as_secs_f64() * 1e3);
            let s = Instant::now();
            let out = depth.process_prepared(f, lines).unwrap();
            lines_time.push(s.elapsed().as_secs_f64() * 1e3);
            assert!(!out.cloud.is_empty(), "the synthetic scene must give points");
        }
        report("LaserLineDepth::candidates", cands_time);
        report("process_prepared (pair+cloud)", lines_time);

        // Marker detection (as the tracker runs it: left and right on two threads) and the pose.
        use scancraft_markers::{MarkerDetection, MarkerTracker, MarkerTrackerConfig};
        let detect = MarkerDetection::new(MarkerTrackerConfig::default(), Some(0.0));
        let mut detect_seq = Vec::new();
        let mut detect_split = Vec::new();
        for f in &still {
            let s = Instant::now();
            let _ = detect.detect_with(f, false);
            detect_seq.push(s.elapsed().as_secs_f64() * 1e3);
            let s = Instant::now();
            let _ = detect.detect_with(f, true);
            detect_split.push(s.elapsed().as_secs_f64() * 1e3);
        }
        report("marker detect both, in line", detect_seq);
        report("marker detect both, split", detect_split);

        let mut estimate_time = Vec::new();
        let mut tracker = MarkerTracker::new(MarkerTrackerConfig { right_cx_offset: Some(0.0), ..Default::default() });
        for f in &moving {
            let s = Instant::now();
            let hint = tracker.estimate(f, &scancraft_core::Transform::default());
            estimate_time.push(s.elapsed().as_secs_f64() * 1e3);
            if f.frame_index < 3 {
                println!("  marker frame {}: {} dots, hint {:?}", f.frame_index, tracker.frame_state().dots.len(), hint.map(|h| h.kind));
            }
        }
        report("marker estimate (detect+pose)", estimate_time);
    }

    // The whole per-frame pipeline as the app runs it (depth source + marker pose + tracker).
    let config = scancraft_driver::ScanConfig { light: scancraft_driver::LightSource::CrossLines, tracking: scancraft_driver::TrackingMode::Marker, ..Default::default() };
    let options = PipelineOptions {
        laser: LaserPlanesChoice::Given(scene_planes(Z_MM)),
        laser_pairing: Some(PairingMode::Planes),
        ..Default::default()
    };
    // The whole per-frame pipeline as the app runs it (depth source + marker pose + tracker).
    let mut pipeline = pipeline_with(&config, 150.0, 450.0, &options).expect("laser pipeline");
    let summary = |status: &scancraft_slam::TrackingStatus| {
        (format!("{:?}", status.state), status.current_pose.translation.to_array(), status.current_pose.rotation.to_array(), status.inliers, status.total_points_fused)
    };
    let mut tracker = scancraft_slam::Tracker::new();
    let mut times = Vec::new();
    let mut seq_summaries = Vec::new();
    let start = Instant::now();
    for f in &moving {
        let s = Instant::now();
        if let Some(status) = pipeline.process(f, &mut tracker) {
            times.push(s.elapsed().as_secs_f64() * 1e3);
            seq_summaries.push(summary(&status));
        }
    }
    let seq_wall = start.elapsed().as_secs_f64();
    report("pipeline.process (sequential)", times.clone());
    println!("wall {:.1} ms for {} frames = {:.1} frames/s ; {} fused points", seq_wall * 1e3, frames, frames as f64 / seq_wall, tracker.fused_points().len());

    if parallel {
        let cores = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4);
        let workers: usize = std::env::var("BENCH_WORKERS").ok().and_then(|v| v.parse().ok()).unwrap_or_else(|| cores.saturating_sub(2).clamp(1, 12));
        let split = workers * 2 <= cores.saturating_sub(1);
        let window: usize = std::env::var("BENCH_WINDOW").ok().and_then(|v| v.parse().ok()).unwrap_or(workers + 2);
        let mut pipeline = pipeline_with(&config, 150.0, 450.0, &options).expect("laser pipeline");
        let preparer = pipeline.preparer(split).expect("a preparer");
        let mut pool = scancraft_pipeline::ParallelFrames::new(preparer, workers, window, "bench-frame");
        println!("frame pool: {workers} workers, window {window}, split images {split}");
        // Fresh frames (a frame is moved into the pool, and the marker tracker's repeat check
        // needs the same content, not the same values twice).
        let mut queue: std::collections::VecDeque<SensorFrame> = (0..frames as u64).map(|i| frame(i, Z_MM, i as f64 * 2.5, &rig)).collect();
        let mut tracker = scancraft_slam::Tracker::new();
        let mut par_summaries = Vec::new();
        let mut times = Vec::new();
        let start = Instant::now();
        loop {
            while !queue.is_empty() && pool.inflight() < pool.window() {
                pool.try_submit(queue.pop_front().unwrap()).unwrap();
            }
            let Some(input) = pool.next() else { break };
            let s = Instant::now();
            let status = match input.prepared {
                Some(prepared) => pipeline.process_prepared(&input.frame, prepared, &mut tracker),
                None => pipeline.process(&input.frame, &mut tracker),
            };
            if let Some(status) = status {
                times.push(s.elapsed().as_secs_f64() * 1e3);
                par_summaries.push(summary(&status));
            }
            if queue.is_empty() && pool.inflight() == 0 {
                break;
            }
        }
        let par_wall = start.elapsed().as_secs_f64();
        report("pipeline.process (parallel pool)", times.clone());
        println!(
            "wall {:.1} ms for {} frames = {:.1} frames/s ; {} fused points ; speedup {:.2}x",
            par_wall * 1e3,
            frames,
            frames as f64 / par_wall,
            tracker.fused_points().len(),
            seq_wall / par_wall
        );
        if par_summaries == seq_summaries {
            println!("IDENTICAL: every frame's tracking state, pose, inliers and fused count matches the sequential run");
        } else {
            println!("DIFFERENT: {} vs {} summaries", par_summaries.len(), seq_summaries.len());
            for (i, (a, b)) in seq_summaries.iter().zip(&par_summaries).enumerate().take(5) {
                if a != b {
                    println!("  frame {i}: sequential {a:?} parallel {b:?}");
                }
            }
        }
    }
}
