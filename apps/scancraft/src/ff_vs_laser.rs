//! Measurement harness for marker-tracked Full-field HD against a laser scan of the same scene
//! (`scancraft_pipeline::depth_timing`, `scancraft_slam::DenseMarkerFusion`). It replays two
//! recorded passes through the app's own replay ([`crate::replay::replay_pass_tuned`]) and writes
//! what a metrics script compares (fused clouds, each stored frame's points placed with the pose
//! it was fused at, the replay rows). The recordings and every output stay outside the
//! repository: all paths come from the environment.
//!
//! ```text
//! FFM_FF=<project with the Full-field pass>  FFM_LASER=<project with the laser pass>
//! FFM_OUT=<output folder>  FFM_STEP=<name of this run>  [FFM_PASS=1]
//! FFM_TIMING=auto|off|<offset ms>   FFM_REPEAT=<offset ms>   FFM_FUSION=auto|off
//! FFM_MERGE=<mm> FFM_MINOBS=<n> FFM_CARVE=<mm> FFM_CARVE_PER=<per mm> FFM_CONFLICT=<share>
//! FFM_MAXSPEED=<mm/s> FFM_REFINE=<mm>,<deg>|off FFM_CONFIRMED_VIEWS=<n>
//! FFM_WITH_LASER=1 (replay the laser pass too)
//! FFM_ONE_LAYER=0|1 FFM_DOTS=off|weak (Hybrid HD: the fusion into one layer, the
//! pixels with weak fringes; FFM_KEYFRAMES=1 also writes keyframes.bin and tracking.csv for
//! `scancraft-slam`'s fuse_bench; without them: as recorded)
//! cargo test -p scancraft --release ff_vs_laser -- --ignored --nocapture
//! ```

use crate::replay::{replay_pass_tuned, ReplayFrames, ReplayTuning};
use scancraft_pipeline::{DepthTiming, MarkerDepthChoice, PipelineOptions};
use scancraft_slam::DenseMarkerFusion;
use std::io::Write;
use std::path::{Path, PathBuf};

fn env(name: &str) -> Option<String> {
    std::env::var(name).ok().filter(|v| !v.is_empty())
}

fn env_f32(name: &str) -> Option<f32> {
    env(name).and_then(|v| v.parse().ok())
}

/// Binary PLY: x y z nx ny nz + a float tag.
pub(crate) fn write_ply(path: &Path, pts: &[([f32; 3], [f32; 3], f32)]) {
    let mut f = std::io::BufWriter::new(std::fs::File::create(path).unwrap());
    write!(
        f,
        "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty float tag\nend_header\n",
        pts.len()
    )
    .unwrap();
    for (p, n, t) in pts {
        for v in p.iter().chain(n.iter()).chain(std::iter::once(t)) {
            f.write_all(&v.to_le_bytes()).unwrap();
        }
    }
}

/// The marker-depth settings this run asks for (`None`: what the app would use).
fn marker_depth_choice() -> Option<MarkerDepthChoice> {
    let timing_env = env("FFM_TIMING");
    let fusion_env = env("FFM_FUSION");
    let knobs = ["FFM_REPEAT", "FFM_MERGE", "FFM_MINOBS", "FFM_CARVE", "FFM_CARVE_PER", "FFM_CONFLICT", "FFM_MAXSPEED", "FFM_REFINE", "FFM_CONFIRMED_VIEWS"];
    if timing_env.is_none() && fusion_env.is_none() && knobs.iter().all(|k| env(k).is_none()) {
        return None;
    }
    let timing = match timing_env.as_deref() {
        Some("off") => None,
        Some("auto") | None => Some(DepthTiming::pop4_usb()),
        Some(ms) => Some(DepthTiming { offset_ms: ms.parse().expect("FFM_TIMING"), ..DepthTiming::pop4_usb() }),
    }
    .map(|mut t| {
        if let Some(r) = env_f32("FFM_REPEAT") {
            t.repeat_offset_ms = Some(r);
        }
        if let Some(v) = env_f32("FFM_MAXSPEED") {
            t.max_fusion_mm_s = v;
        }
        t
    });
    let fusion = match fusion_env.as_deref() {
        Some("off") => None,
        _ => {
            let d = DenseMarkerFusion::default();
            Some(DenseMarkerFusion {
                merge_along_normal_mm: env_f32("FFM_MERGE").unwrap_or(d.merge_along_normal_mm),
                min_observations: env("FFM_MINOBS").and_then(|v| v.parse().ok()).unwrap_or(d.min_observations),
                carve_margin_mm: env_f32("FFM_CARVE").unwrap_or(d.carve_margin_mm),
                carve_margin_per_mm: env_f32("FFM_CARVE_PER").unwrap_or(d.carve_margin_per_mm),
                max_conflict: env_f32("FFM_CONFLICT").unwrap_or(d.max_conflict),
                refine: match env("FFM_REFINE").as_deref() {
                    Some("off") => None,
                    Some(v) => {
                        let (a, b) = v.split_once(',').expect("FFM_REFINE=<mm>,<deg>|off");
                        Some((a.parse().unwrap(), b.parse().unwrap()))
                    }
                    None => d.refine,
                },
                confirmed_views: env("FFM_CONFIRMED_VIEWS").and_then(|v| v.parse().ok()).unwrap_or(d.confirmed_views),
            })
        }
    };
    Some(MarkerDepthChoice::Custom { timing, fusion })
}

/// Replays pass `id` of `project`, writes `<out>/<name>_fused.ply`, `<name>_frames.ply` (every
/// stored frame's fused points in the world, tagged with the frame id) and
/// `<name>_replay_rows.csv`, and prints a summary line.
fn replay_into(project: &Path, id: u32, out: &Path, name: &str, choice: Option<&MarkerDepthChoice>) {
    let t0 = std::time::Instant::now();
    let tune_pipeline = |o: &mut PipelineOptions| {
        if let Some(c) = choice {
            o.marker_depth = c.clone();
        }
        use scancraft_pipeline::hybrid::DotFill;
        match env("FFM_DOTS").as_deref() {
            Some("off") => o.hybrid_dots = DotFill::Off,
            Some("weak") => o.hybrid_dots = DotFill::WeakFringes,
            Some("faint") => o.hybrid_dots = DotFill::FaintFringes,
            _ => {}
        }
    };
    // A rebuilt tracker starts with the app's rules for the mode; the pipeline then hands over the
    // chosen ones. With the rules off the tracker must start without them.
    let fusion_off = matches!(choice, Some(MarkerDepthChoice::Off) | Some(MarkerDepthChoice::Custom { fusion: None, .. }));
    let tune_tracker = |c: &mut scancraft_slam::TrackerConfig| {
        if fusion_off && c.dense_marker.is_some() {
            let plain = scancraft_slam::TrackerConfig { fusion_voxel_mm: c.fusion_voxel_mm, imu_to_sensor: c.imu_to_sensor, ..Default::default() };
            c.noise = plain.noise;
            c.dense_marker = None;
        }
    };
    let tuning = ReplayTuning { tracker: Some(&tune_tracker), pipeline: Some(&tune_pipeline), one_layer: env("FFM_ONE_LAYER").map(|v| v == "1"), ..Default::default() };
    let r = replay_pass_tuned(project, id, ReplayFrames::Logged, &tuning).unwrap();
    r.tracker.flush();
    let pts = r.tracker.fused_points();
    let mut states = std::collections::BTreeMap::<String, usize>::new();
    for row in &r.rows {
        *states.entry(row.state.clone()).or_default() += 1;
    }
    let kept = r.tracker.keyframes().iter().filter(|k| !k.discarded).count();
    println!(
        "{name}: decoded {} rows {} states {:?} stored frames {} fused {} in {:.1} s; comparison {:?}",
        r.decoded,
        r.rows.len(),
        states,
        kept,
        pts.len(),
        t0.elapsed().as_secs_f32(),
        r.comparison
    );
    // The tag is how many observations made the point.
    let v: Vec<_> = r.tracker.fused_surfels().iter().map(|s| (s.position.to_array(), s.normal.to_array(), s.count as f32)).collect();
    write_ply(&out.join(format!("{name}_fused.ply")), &v);
    let mut frames = Vec::new();
    for k in r.tracker.keyframes().iter().filter(|k| !k.discarded) {
        for p in k.world_points() {
            frames.push((p.position, p.normal, k.id as f32));
        }
    }
    write_ply(&out.join(format!("{name}_frames.ply")), &frames);
    let mut csv = std::io::BufWriter::new(std::fs::File::create(out.join(format!("{name}_replay_rows.csv"))).unwrap());
    writeln!(csv, "segment,frame,device_ms,state,inliers,rmse_mm,conflict,keyframe,new_points,qx,qy,qz,qw,tx,ty,tz").unwrap();
    for row in &r.rows {
        let (q, t) = (row.rotation, row.translation);
        writeln!(
            csv,
            "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
            row.segment,
            row.frame,
            row.device_ms,
            row.state,
            row.inliers,
            row.rmse_mm,
            row.conflict,
            row.keyframe.map_or(String::new(), |k| k.to_string()),
            row.new_points,
            q[0],
            q[1],
            q[2],
            q[3],
            t[0],
            t[1],
            t[2]
        )
        .unwrap();
    }
    drop(csv);
    if env("FFM_KEYFRAMES").as_deref() == Some("1") {
        let stored = r.tracker.keyframes();
        let mut file = scancraft_io::project::KeyframesWriter::create(&out.join("keyframes.bin"), stored.len() as u64).unwrap();
        for k in stored {
            file.write_record(&crate::project::to_record_ref(&k.to_data())).unwrap();
        }
        file.finish().unwrap();
        std::fs::copy(out.join(format!("{name}_replay_rows.csv")), out.join("tracking.csv")).unwrap();
    }
}

#[test]
#[ignore = "needs two private recordings (FFM_FF, FFM_LASER, FFM_OUT)"]
fn ff_vs_laser() {
    let (Some(ff), Some(out)) = (env("FFM_FF"), env("FFM_OUT")) else {
        eprintln!("set FFM_FF, FFM_OUT (and FFM_LASER with FFM_WITH_LASER=1)");
        return;
    };
    let id: u32 = env("FFM_PASS").and_then(|v| v.parse().ok()).unwrap_or(1);
    let out = PathBuf::from(out).join(env("FFM_STEP").unwrap_or_else(|| "run".into()));
    std::fs::create_dir_all(&out).unwrap();
    let choice = marker_depth_choice();
    println!("marker depth: {choice:?}");
    replay_into(Path::new(&ff), id, &out, "fullfield", choice.as_ref());
    if env("FFM_WITH_LASER").as_deref() == Some("1") {
        let laser = env("FFM_LASER").expect("FFM_LASER");
        replay_into(Path::new(&laser), id, &out, "laser", None);
    }
}
