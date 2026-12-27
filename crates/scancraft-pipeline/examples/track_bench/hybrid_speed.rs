//! track_bench --hybrid-speed [frames] [pool]
//! Render once outside the timer. In pool mode measure delivery intervals
//! instead of attributing overlapping spans to the wrong pictures.
use rayon::prelude::*;
use scancraft_core::{prof, FringeImages, SensorFrame, Transform};
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_pipeline::{
    hybrid_dots_default, pipeline_with, ColourGeometryOptions, ParallelFrames, PipelineOptions,
};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};
use std::collections::BTreeMap;
use std::hash::{DefaultHasher, Hash, Hasher};
use std::time::Instant;

fn config(tracking: TrackingMode) -> ScanConfig {
    ScanConfig {
        tracking,
        light: LightSource::HybridHd,
        turntable_mode: TurntableMode::HandheldFreeform,
        color_texture: true,
        ..Default::default()
    }
}

// Project from the right camera. The mock supplies RGB and the left
// surface. Only the stereo matcher gets to tell the tracker its depth.
fn render(i: u64) -> SensorFrame {
    let motion = MockMotion {
        orbit_step_rad: 0.48_f32.to_radians(),
        period_ms: 47,
        ..Default::default()
    };
    let mut frame = MockDevice::scan_frame(&config(TrackingMode::Color), &motion, i);
    // Interrupt delivery while the operator holds the scanner still.
    let missing: u64 = [(100, 7), (200, 21), (300, 42), (400, 7), (500, 21)]
        .into_iter()
        .filter(|&(at, _)| i > at)
        .map(|(_, n)| n)
        .sum();
    frame.frame_index += missing;
    frame.timestamp_ms += missing * motion.period_ms;
    frame.color.as_mut().unwrap().timestamp_ms = frame.timestamp_ms;
    frame.imu = None;
    let depth = frame.depth.take().unwrap();
    let ir = frame.ir.as_mut().unwrap();
    let rig = ir.rig.as_ref().unwrap();
    let right = ir.right.as_mut().unwrap();
    let w = depth.width as usize;
    let mut seed = 7u32;
    for v in &mut right.data {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        *v = (seed >> 24) as u8;
    }
    let mut fringes = FringeImages {
        left: vec![ir.left.clone(); 4],
        right: vec![right.clone(); 4],
    };
    let pattern = |x: f32| {
        let (s, c) = (x * (std::f32::consts::TAU / 14.)).sin_cos();
        [c, -s, -c, s].map(|v| (128. + 100. * v).round() as u8)
    };
    let line: Vec<_> = (0..w).map(|x| pattern(x as f32)).collect();
    for (j, z) in depth.data.iter().enumerate() {
        let x = j % w;
        let xr = x as f32 - rig.disparity_from_depth(*z as f32 * depth.scale_mm);
        let valid = xr >= 0. && xr < (w - 1) as f32;
        ir.left.data[j] = if valid {
            right.data[j - x + xr.round() as usize]
        } else {
            0
        };
        // A strip without readable phase exercises the dot fill.
        let left = if valid && x >= 150 {
            pattern(xr)
        } else {
            [128; 4]
        };
        for k in 0..4 {
            fringes.left[k].data[j] = left[k];
            fringes.right[k].data[j] = line[x][k];
        }
    }
    frame.fringes = Some(fringes);
    frame
}

fn pose_hash(p: Transform, hash: &mut DefaultHasher) {
    p.translation.to_array().map(f32::to_bits).hash(hash);
    p.rotation.to_array().map(f32::to_bits).hash(hash);
    p.scale.to_array().map(f32::to_bits).hash(hash);
}

pub fn run() {
    let count = std::env::args().nth(2).map_or(600, |v| v.parse().unwrap());
    let pooled = std::env::args().nth(3).as_deref() == Some("pool");
    let frames: Vec<_> = rayon::ThreadPoolBuilder::new()
        .num_threads(4)
        .build()
        .unwrap()
        .install(|| (1..=count).into_par_iter().map(render).collect());
    for mode in [TrackingMode::Color, TrackingMode::Feature] {
        let cfg = config(mode);
        let mut rules = TrackerConfig {
            fusion_voxel_mm: cfg.accuracy.point_pitch_mm(),
            imu_to_sensor: None,
            ..Default::default()
        };
        rules.noise.surface = rules.noise.surface.one_layer();
        let mut tracker = Tracker::with_config(rules);
        let options = PipelineOptions {
            colour_geometry: ColourGeometryOptions::recommended(),
            hybrid_dots: hybrid_dots_default(true),
            ..Default::default()
        };
        let mut pipeline = pipeline_with(&cfg, 200., 450., &options).unwrap();
        let mut pool =
            pooled.then(|| ParallelFrames::new(pipeline.preparer(false).unwrap(), 2, 2, "bench"));
        let mut input = frames.iter();
        let mut poses = DefaultHasher::new();
        let mut times = BTreeMap::<&str, Vec<f64>>::new();
        prof::set_enabled(!pooled);
        let pass = Instant::now();
        for (i, frame) in frames.iter().enumerate() {
            let start = Instant::now();
            let status = if let Some(pool) = &mut pool {
                while pool.inflight() < pool.window() {
                    let Some(next) = input.next() else { break };
                    pool.try_submit(next.clone()).unwrap();
                }
                let done = pool.next().unwrap();
                assert_eq!(frame.frame_index, done.frame.frame_index);
                pipeline.process_prepared(&done.frame, done.prepared.unwrap(), &mut tracker)
            } else {
                pipeline.process(frame, &mut tracker)
            };
            let ms = start.elapsed().as_secs_f64() * 1e3;
            let good = status
                .as_ref()
                .is_some_and(|s| matches!(s.state, TrackingState::Tracking | TrackingState::Slow));
            times
                .entry(if good { "tracked" } else { "lost" })
                .or_default()
                .push(ms);
            times.entry("all").or_default().push(ms);
            for (name, _, t) in prof::take_report() {
                times.entry(name).or_default().push(t);
            }
            status.is_some().hash(&mut poses);
            if let Some(s) = status {
                (s.state as u8, s.keyframe).hash(&mut poses);
                pose_hash(s.current_pose, &mut poses);
            }
            if (i + 1) % 100 == 0 {
                eprintln!(
                    "{mode:?} {} model={} lost={}",
                    i + 1,
                    tracker.model_points().len(),
                    times.get("lost").map_or(0, Vec::len)
                );
            }
        }
        pipeline.finish();
        tracker.flush();
        prof::set_enabled(false);
        prof::take_report();
        println!(
            "{mode:?} pooled={pooled} mean {:.2} ms",
            pass.elapsed().as_secs_f64() * 1e3 / count as f64
        );
        for k in tracker.keyframes() {
            k.id.hash(&mut poses);
            pose_hash(k.pose, &mut poses);
        }
        let mut cloud = DefaultHasher::new();
        let points = tracker.fused_points();
        for p in &points {
            p.position.map(f32::to_bits).hash(&mut cloud);
            p.normal.map(f32::to_bits).hash(&mut cloud);
            p.color.to_array().hash(&mut cloud);
            p.confidence.to_bits().hash(&mut cloud);
        }
        println!(
            "{mode:?} keys={} poses={:016x} points={} cloud={:016x}",
            tracker.keyframes().len(),
            poses.finish(),
            points.len(),
            cloud.finish()
        );
        for (name, mut samples) in times {
            samples.sort_by(f64::total_cmp);
            let n = samples.len();
            println!(
                "{name:28} {n:4} {:8.2} {:8.2}",
                samples[(n - 1) / 2],
                samples[(95 * n).div_ceil(100) - 1]
            );
        }
    }
}
