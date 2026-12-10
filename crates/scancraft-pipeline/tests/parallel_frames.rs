//! The frame pool must not change what a pass computes: the same synthetic laser-line sequence
//! through `PassPipeline::process` (sequential) and through `ParallelFrames` +
//! `PassPipeline::process_prepared` must give identical tracking and fusion results.

use glam::Vec3;
use scancraft_core::frame::*;
use scancraft_core::{RawCamera, StereoRectification};
use scancraft_laser::planes::{LaserPlane, LaserPlaneSet};
use scancraft_pipeline::{pipeline_with, LaserPlanesChoice, ParallelFrames, PipelineOptions};
use std::sync::Arc;

const W: usize = 640;
const H: usize = 512;
const FX: f64 = 600.0;
const CX: f64 = 320.0;
const CY: f64 = 256.0;
const BASELINE: f64 = 53.0;
const Z_MM: f64 = 300.0;

/// Identity rectification: the synthetic images are already in the rectified geometry, but the
/// frames are raw like the laser stream's (the detector then uses its laser-mode limits).
fn camera() -> RawCamera {
    RawCamera { fx: FX, fy: FX, cx: CX, cy: CY, distortion: [0.0; 5], raw_to_rectified: [FX, 0.0, CX, 0.0, FX, CY, 0.0, 0.0, 1.0] }
}

fn rig() -> Arc<StereoRig> {
    Arc::new(StereoRig {
        width: W as u32,
        height: H as u32,
        intrinsics: PinholeIntrinsics { fx: FX as f32, fy: FX as f32, cx: CX as f32, cy: CY as f32 },
        baseline_mm: BASELINE as f32,
        disparity_offset_px: 0.0,
        calibration_set: "test".into(),
        rectification: Some(StereoRectification { left: camera(), right: camera(), right_cx: CX }),
    })
}

const MARKERS: [(f64, f64); 6] = [(160.0, 120.0), (300.0, 90.0), (470.0, 150.0), (150.0, 380.0), (330.0, 420.0), (490.0, 350.0)];

fn add_line(img: &mut [u8], v: usize, uc: f64) {
    for u in ((uc - 3.0).floor().max(0.0) as usize)..=((uc + 3.0).ceil() as usize).min(W - 1) {
        let d = u as f64 - uc;
        let add = (210.0 * (-(d * d) / (2.0 * 1.2 * 1.2)).exp()) as u8;
        let p = &mut img[v * W + u];
        *p = p.saturating_add(add);
    }
}

fn scene(shift: f64) -> (Vec<u8>, Vec<u8>) {
    let d = FX * BASELINE / Z_MM;
    let mut left = vec![16u8; W * H];
    let mut right = vec![16u8; W * H];
    for (img, du) in [(&mut left, shift), (&mut right, shift - d)] {
        for (family, slope) in [0.85f64, -0.85f64].into_iter().enumerate() {
            for k in 0..6 {
                let u0 = CX + (k as f64 - 2.5) * 56.0 + du + if family == 1 { 28.0 } else { 0.0 };
                for v in 0..H {
                    let uc = u0 + slope * (v as f64 - CY);
                    if uc > 2.0 && uc < (W - 2) as f64 {
                        add_line(img, v, uc);
                    }
                }
            }
        }
        for &(cu, cv) in &MARKERS {
            let r = 5.0;
            for v in ((cv - r) as usize)..=((cv + r) as usize) {
                for u in ((cu + du - r) as usize)..=((cu + du + r) as usize) {
                    if (u as f64 - cu - du).powi(2) + (v as f64 - cv).powi(2) <= r * r {
                        img[v * W + u] = 240;
                    }
                }
            }
        }
    }
    (left, right)
}

fn frame(index: u64, rig: &Arc<StereoRig>) -> SensorFrame {
    let (left, right) = scene(index as f64 * 2.5);
    let img = |data: Vec<u8>| RgbImage { width: W as u32, height: H as u32, channels: 1, data };
    let mut f = SensorFrame::new(index, index * 35);
    f.ir = Some(IrImages { left: img(left), right: Some(img(right)), rectified: false, rig: Some(rig.clone()) });
    f
}

fn planes() -> LaserPlaneSet {
    let projector = Vec3::new((BASELINE / 2.0) as f32, 0.0, 0.0);
    let mut out = Vec::new();
    for (family, slope) in [(1i8, 0.85f64), (-1i8, -0.85f64)] {
        for k in 0..6 {
            let u0 = CX + (k as f64 - 2.5) * 56.0 + if family > 0 { 28.0 } else { 0.0 };
            let p = |v: f64| Vec3::new(((u0 + slope * (v - CY) - CX) * Z_MM / FX) as f32, ((v - CY) * Z_MM / FX) as f32, Z_MM as f32);
            let (a, b) = (p(CY - 100.0) - projector, p(CY + 100.0) - projector);
            let n = a.cross(b).normalize();
            out.push(LaserPlane { normal: n.to_array(), offset: n.dot(projector), family, support: 6 });
        }
    }
    LaserPlaneSet { planes: out }
}

fn pipeline() -> scancraft_pipeline::PassPipeline {
    let config = scancraft_driver::ScanConfig {
        light: scancraft_driver::LightSource::CrossLines,
        tracking: scancraft_driver::TrackingMode::Marker,
        ..Default::default()
    };
    let options = PipelineOptions {
        laser: LaserPlanesChoice::Given(planes()),
        laser_pairing: Some(scancraft_laser::PairingMode::Planes),
        ..Default::default()
    };
    pipeline_with(&config, 150.0, 450.0, &options).expect("laser pipeline")
}

#[derive(Debug, PartialEq)]
struct Row {
    state: String,
    pose: [f32; 7],
    inliers: usize,
    keyframe: Option<u64>,
    total_points: usize,
    new_points: usize,
}

impl Row {
    /// Everything except the asynchronously delivered fusion counters: `total_points_fused` and
    /// `take_new_points` document that points merged in the background arrive with a later call,
    /// so which frame row carries them depends on thread timing (2026-12-10: keeping the laser
    /// samples made the merge job big enough to land one frame later in the parallel run). The
    /// final fused set and the total delivered are compared instead.
    fn same_geometry(&self, other: &Self) -> bool {
        self.state == other.state && self.pose == other.pose && self.inliers == other.inliers && self.keyframe == other.keyframe
    }
}

const FRAMES: u64 = 24;

#[test]
fn the_parallel_pipeline_computes_what_the_sequential_one_does() {
    let rig = rig();
    let frames: Vec<SensorFrame> = (0..FRAMES).map(|i| frame(i, &rig)).collect();

    let run = |parallel: bool| {
        let mut pipeline = pipeline();
        let mut tracker = scancraft_slam::Tracker::new();
        let mut rows = Vec::new();
        let mut delivered = 0usize;
        if parallel {
            let prep = pipeline.preparer(false).expect("a preparer");
            let mut pool = ParallelFrames::new(prep, 3, 5, "test-frame");
            let mut queue: std::collections::VecDeque<SensorFrame> = frames.iter().cloned().collect();
            while !queue.is_empty() || pool.inflight() > 0 {
                while !queue.is_empty() && pool.inflight() < pool.window() {
                    pool.try_submit(queue.pop_front().unwrap()).unwrap();
                }
                let input = pool.next().expect("a prepared frame");
                let status = match input.prepared {
                    Some(prepared) => pipeline.process_prepared(&input.frame, prepared, &mut tracker),
                    None => pipeline.process(&input.frame, &mut tracker),
                };
                if let Some(status) = status {
                    let new = tracker.take_new_points().len();
                    delivered += new;
                    rows.push(Row {
                        state: format!("{:?}", status.state),
                        pose: [status.current_pose.translation.x, status.current_pose.translation.y, status.current_pose.translation.z, status.current_pose.rotation.x, status.current_pose.rotation.y, status.current_pose.rotation.z, status.current_pose.rotation.w],
                        inliers: status.inliers,
                        keyframe: status.keyframe,
                        total_points: status.total_points_fused,
                        new_points: new,
                    });
                }
            }
        } else {
            for f in &frames {
                if let Some(status) = pipeline.process(f, &mut tracker) {
                    let new = tracker.take_new_points().len();
                    delivered += new;
                    rows.push(Row {
                        state: format!("{:?}", status.state),
                        pose: [status.current_pose.translation.x, status.current_pose.translation.y, status.current_pose.translation.z, status.current_pose.rotation.x, status.current_pose.rotation.y, status.current_pose.rotation.z, status.current_pose.rotation.w],
                        inliers: status.inliers,
                        keyframe: status.keyframe,
                        total_points: status.total_points_fused,
                        new_points: new,
                    });
                }
            }
        }
        // The same ending as the app's pass: the pose smoother fuses the frames it still holds
        // (one-sided fits), then the fusion threads are drained.
        pipeline.finish(&mut tracker);
        tracker.flush();
        // Everything still queued is delivered now, so the total does not depend on timing.
        delivered += tracker.take_new_points().len();
        // Fusion runs on its own threads, so the points' order is not part of the result; the
        // set is.
        let mut fused: Vec<[f32; 3]> = tracker.fused_points().iter().map(|p| p.position).collect();
        fused.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])).then(a[2].total_cmp(&b[2])));
        (rows, fused, delivered)
    };

    let (seq_rows, seq_fused, seq_delivered) = run(false);
    // The synthetic scene must exercise the pipeline, not produce a lost-frame row for every
    // frame: some markers are seen and the lines give points that pass the pose-led view-spread
    // filter (the scanner moves, so later frames add surface).
    assert!(seq_rows.iter().any(|r| r.inliers > 0), "the synthetic frames gave no pose: {seq_rows:?}");
    assert!(!seq_fused.is_empty(), "the synthetic frames fused no points");
    let (par_rows, par_fused, par_delivered) = run(true);
    assert_eq!(seq_rows.len(), par_rows.len(), "the runs returned a different number of frames");
    for (i, (a, b)) in seq_rows.iter().zip(&par_rows).enumerate() {
        assert!(a.same_geometry(b), "frame {i} differs between sequential and parallel: {a:?} vs {b:?}");
    }
    assert_eq!(seq_delivered, par_delivered, "the runs delivered a different number of fused points");
    assert_eq!(seq_fused, par_fused, "the fused points differ");
}
