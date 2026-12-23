//! Refines a recorded marker pass after the scan: solves all sticker sightings and all frame
//! poses together (`scancraft_markers::global::pass_refine`), rebuilds the cloud, and writes it
//! before and after. Run with `--help` for how to use it. Nothing in the pass is changed.
//!
//! The recording is replayed with the settings the app's own replay uses (`replay_pass_tuned` in
//! `src/replay.rs`, `tracker_config` in `src/project.rs`; the app has no library to call them
//! from). `--check` compares the poses with that replay.

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;

use scancraft_core::{Point3D, PointCloud, Transform};
use scancraft_driver::{DeviceInfo, DeviceTransport, LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_io::capture::{read_calibration, read_capture, read_tracking_log, CaptureRecord, TrackRow};
use scancraft_markers::global::pass_refine::{refine_pass, PassRefineConfig, PassRefineOutcome, PoseCorrections};
use scancraft_markers::MarkerMap;
use scancraft_pipeline::{marker_depth_defaults, marker_line_pieces_recorded, pipeline_with, LaserPlanesChoice, PipelineOptions};
use scancraft_slam::{NoiseConfig, SurfaceFilter, Tracker, TrackerConfig, POSE_LED_MIN_VIEW_SPREAD_MM};

const HELP: &str = "\
Refines a recorded marker pass: works out better positions of the marker stickers and of the
scanner from the whole recording at once, and builds the point cloud again. The pass itself is
not changed; the results go to a separate folder.

  marker_pass_refine <pass folder> --out <folder> [options]

  <pass folder>      the pass-<n> folder of a project, with its raw recording (raw.bin)
  --out <folder>     where the results go; not inside the pass, the project or the program's
                     source folder. Files of an earlier run there are replaced.

  --baseline <mm>    a scanner with two cameras measures distance less well than direction, so
                     the sticker positions are trusted less along the viewing direction, by how
                     far its cameras are apart (without this option: 118, the POP 4)
  --equal-weights    trust the sticker positions equally in every direction
  --check <file>     also compare the poses with the app's own replay of the pass, the file
                     replay-pass-<n>.csv written by: scancraft --replay-pass <project> <n> --out ...
  --help             this text

Works on passes tracked with Marker, or with Global Marker without a stored marker map, that were
scanned in one go. Written files:

  before.ply, after.ply                    the cloud before and after
  stickers_before.csv, stickers_after.csv  id, position in mm, number of sightings
  poses.csv                                per stored frame: the scanner's pose before and after

If the refinement is refused, the reason is printed and before and after are the same.";

fn main() {
    let _ = env_logger::try_init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{HELP}");
        return;
    }
    if let Err(e) = Options::parse(&args).and_then(|o| run(&o)) {
        eprintln!("{e}");
        std::process::exit(1);
    }
}

struct Options {
    pass: PathBuf,
    out: PathBuf,
    /// `None`: equal weights.
    baseline_mm: Option<f64>,
    check: Option<PathBuf>,
}

impl Options {
    fn parse(args: &[String]) -> Result<Self, String> {
        let (mut pass, mut out, mut baseline, mut check, mut equal) = (None, None, None, None, false);
        let mut rest = args.iter();
        while let Some(a) = rest.next() {
            let mut value = || rest.next().ok_or_else(|| format!("{a} needs a value (see --help)"));
            match a.as_str() {
                "--out" => out = Some(PathBuf::from(value()?)),
                "--check" => check = Some(PathBuf::from(value()?)),
                "--baseline" => {
                    let v = value()?;
                    baseline = Some(v.parse::<f64>().ok().filter(|b| b.is_finite() && *b > 0.0).ok_or_else(|| format!("--baseline needs a distance in mm, not \"{v}\""))?);
                }
                "--equal-weights" => equal = true,
                _ if a.starts_with("--") => return Err(format!("unknown option {a} (see --help)")),
                _ if pass.is_none() => pass = Some(PathBuf::from(a)),
                _ => return Err(format!("only one pass folder at a time, \"{a}\" is one too many (see --help)")),
            }
        }
        if equal && baseline.is_some() {
            return Err("choose either --equal-weights or --baseline".into());
        }
        let pass = pass.ok_or("which pass? Give its folder (see --help)")?;
        let out = out.ok_or("where should the results go? Give --out <folder> (see --help)")?;
        let baseline_mm = if equal { None } else { baseline.or(PassRefineConfig::default().baseline_mm) };
        Ok(Self { pass, out, baseline_mm, check })
    }
}

/// `path` without `..` and links, as far as it exists yet.
fn real(path: &Path) -> PathBuf {
    let full = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
    let mut missing = Vec::new();
    let mut at = full.as_path();
    loop {
        if let Ok(p) = at.canonicalize() {
            return missing.iter().rev().fold(p, |p, name| p.join(name));
        }
        match (at.parent(), at.file_name()) {
            (Some(up), Some(name)) => {
                missing.push(name.to_owned());
                at = up;
            }
            _ => return full,
        }
    }
}

/// The results must not land in git or in the user's project.
fn check_out(out: &Path, pass: &Path) -> Result<(), String> {
    if out.components().any(|c| c == std::path::Component::ParentDir) && !out.exists() {
        return Err("--out: a folder that does not exist yet must be given without \"..\"".into());
    }
    let (out, pass) = (real(out), real(pass));
    let repo = real(Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").as_path());
    if out.starts_with(&repo) || out.ancestors().any(|d| d.join(".git").exists()) {
        return Err("--out must not be inside a source folder (a git repository)".into());
    }
    if out.starts_with(&pass) || pass.parent().is_some_and(|project| out.starts_with(project)) {
        return Err("--out must not be inside the pass or its project".into());
    }
    Ok(())
}

/// Why this pass cannot be refined here, in words; `None`: it can.
fn unsupported(pass: &Path, record: &CaptureRecord, config: &ScanConfig) -> Option<String> {
    let session = record.captures.first();
    let why = if !matches!(config.tracking, TrackingMode::Marker | TrackingMode::GlobalMarker) {
        "it was not tracked with Marker or Global Marker; without stickers there is nothing to solve"
    } else if pass.join("marker_map.json").exists() {
        "it was tracked against a stored marker map; other passes share that map's position, so this one must stay in it"
    } else if record.captures.len() > 1 {
        "it was scanned in several sessions (Continue Pass)"
    } else if session.is_some_and(|s| s.continued) {
        "it continues another pass"
    } else if session.is_some_and(|s| s.seeded || !s.seed_markers.is_empty()) {
        "it was started from the position of other passes (Same Position)"
    } else if session.is_some_and(|s| s.live_ai) || pass.join("live_mask.bin").exists() {
        "it was scanned with a live AI mask"
    } else if record.raw_main.is_none() || session.is_some_and(|s| s.recorded == Some(false)) {
        return Some(match &record.raw_source {
            Some(_) => "This pass has no raw recording here: it was added from another project. Use the pass in that project.".into(),
            None => "This pass has no raw recording (raw.bin), so its frames cannot be computed again.".into(),
        });
    } else {
        return None;
    };
    Some(format!("This pass cannot be refined: {why}."))
}

/// The replayed pass: tracker, map and sightings as they were when the scan ended.
struct Replayed {
    tracker: Tracker,
    map: MarkerMap,
    observations: Vec<scancraft_markers::FrameObservation>,
    /// Frame index of every stored frame.
    stored: Vec<u64>,
    /// Device time of every frame given to the tracker, ms.
    times: HashMap<u64, u64>,
    /// How much later than the frame's time stamp its depth was measured, ms.
    depth_offset_ms: f64,
    /// Pose per frame in order: (device time, pose).
    poses: Vec<(u64, Transform)>,
}

fn replay(pass: &Path, record: &CaptureRecord, logged: &[TrackRow]) -> Result<Replayed, String> {
    let session = record.captures.first();
    let read = |v: &serde_json::Value| serde_json::from_value::<ScanConfig>(v.clone());
    let first_config = read(&record.scan_config).map_err(|e| format!("The scan settings of this pass cannot be read: {e}"))?;
    let mut config = session.and_then(|s| read(&s.scan_config).ok()).unwrap_or_else(|| first_config.clone());
    let device: Option<DeviceInfo> = serde_json::from_value(record.device.clone()).ok();
    let transport: Option<DeviceTransport> = device.as_ref().map(|d| d.active_transport.clone());
    let files = read_calibration(&pass.join("calibration"), &record.calibration);
    let calibration = scancraft_driver_revopoint::offline::calibration_from_files(&files).map_err(|e| format!("The calibration files of this pass cannot be read: {e}"))?;

    // The tracker, as `project::tracker_config`.
    let pose_led = matches!(first_config.light, LightSource::CrossLines | LightSource::SingleLine);
    let mut settings = TrackerConfig {
        fusion_voxel_mm: first_config.accuracy.point_pitch_mm(),
        imu_to_sensor: device.as_ref().and_then(|d| d.imu_to_sensor).map(glam::Quat::from_array),
        noise: NoiseConfig {
            surface: SurfaceFilter { min_view_spread_mm: if pose_led { POSE_LED_MIN_VIEW_SPREAD_MM } else { 0.0 }, ..SurfaceFilter::default() },
            ..NoiseConfig::default()
        },
        ..TrackerConfig::default()
    };
    if let Some(rules) = marker_depth_defaults(&first_config, transport.as_ref()).1 {
        rules.apply(&mut settings);
    }
    let mut tracker = Tracker::with_config(settings);
    tracker.report_fusion_frames(true);

    // The pipeline, as `replay::replay_pass_tuned`.
    let window = session.map(|s| &s.settings).filter(|v| !v.is_null()).unwrap_or(&record.settings);
    let mm = |key: &str, default: f64| window.get(key).and_then(|v| v.as_f64()).unwrap_or(default) as f32;
    let file = |name: &str| files.iter().find(|(n, _)| n == name).map(|(_, bytes)| bytes.as_slice());
    let planes = session.and_then(|s| s.laser_planes.get("file")).and_then(|f| f.as_str()).and_then(&file).and_then(|b| serde_json::from_slice(b).ok());
    let options = PipelineOptions {
        laser: planes.map_or(LaserPlanesChoice::Online, LaserPlanesChoice::Given),
        laser_metro: file("camparam_blue/metroExtra.bin").and_then(|b| scancraft_laser::metro::MetroModel::parse(b).ok()),
        transport: transport.clone(),
        marker_line_pieces: session.is_some_and(|s| marker_line_pieces_recorded(&s.settings)),
        ..PipelineOptions::default()
    };
    let turned_at = session.and_then(|s| s.settings.get("auto_turntable_ms")).and_then(|v| v.as_u64());
    if turned_at.is_some() {
        config.turntable_mode = TurntableMode::Auto;
    }
    let mut pipeline = pipeline_with(&config, mm("min_mm", 150.0), mm("max_mm", 450.0), &options)?;
    if let Some(ms) = turned_at {
        pipeline.replay_turntable_at(ms);
    }
    // Plain Marker tracking does not keep its sightings by itself. Keeping them changes no pose.
    pipeline.pose.as_mut().and_then(|p| p.marker_tracker_mut()).ok_or("This pass has no marker tracking.")?.config.record_observations = true;
    pipeline.start_locating(&tracker);

    let too_near: HashSet<u64> = session.into_iter().flat_map(|s| s.near_held_ms.iter().copied()).collect();
    let used: HashSet<u64> = logged.iter().map(|r| r.device_ms).collect();
    let (mut stored, mut times, mut poses) = (Vec::new(), HashMap::new(), Vec::new());
    let mut collect = |tracker: &Tracker| {
        stored.extend(tracker.take_frame_fusion().into_iter().map(|(i, _)| i));
        // Going over to turntable motion takes frames back.
        stored.truncate(tracker.keyframes().len());
        stored.len()
    };
    let raw = session.and_then(|s| s.raw_file.as_ref()).or(record.raw_main.as_ref()).map(|name| pass.join(name)).filter(|p| p.is_file());
    let raw = raw.ok_or("The raw recording of this pass (raw.bin) is missing.")?;
    let start = session.map_or(0, |s| s.raw_offset);
    let size = std::fs::metadata(&raw).map_err(|e| format!("The raw recording cannot be read: {e}"))?.len().saturating_sub(start);
    let finished = session.filter(|s| s.recording.get("finished").and_then(|f| f.as_bool()) == Some(true));
    let written = finished.and_then(|s| s.recording.get("bytes_written")).and_then(|b| b.as_u64()).unwrap_or(size);
    let reader = scancraft_driver::recording::open_span(&raw, start, written.min(size)).map_err(|e| format!("The raw recording cannot be read: {e}"))?;
    scancraft_driver_revopoint::offline::decode_recording(&config, Arc::new(calibration), reader, None::<std::fs::File>, |frame| {
        // Frames the scan left out (skipped for a newer one) are left out here too.
        if !used.contains(&frame.timestamp_ms) {
            return true;
        }
        let status = if too_near.contains(&frame.timestamp_ms) {
            Some(pipeline.track_only(&frame, &mut tracker).unwrap_or_else(|| tracker.skip_frame_as_lost()))
        } else {
            pipeline.process(&frame, &mut tracker)
        };
        times.insert(frame.frame_index, frame.timestamp_ms);
        poses.push((frame.timestamp_ms, status.map_or(tracker.current_pose, |s| s.current_pose)));
        tracker.flush();
        collect(&tracker);
        true
    })?;
    pipeline.flush_deferred(&mut tracker);
    tracker.flush();
    if collect(&tracker) != tracker.keyframes().len() {
        return Err("The stored frames of this pass cannot be matched to their times, so it is left alone.".into());
    }
    let (map, observations) = pipeline.marker_handles().ok_or("This pass has no marker tracking.")?;
    pipeline.finish();
    let (map, observations) = (map.lock().unwrap_or_else(|e| e.into_inner()).clone(), observations.lock().unwrap_or_else(|e| e.into_inner()).clone());
    let depth_offset_ms = marker_depth_defaults(&config, transport.as_ref()).0.map_or(0.0, |t| t.offset_ms as f64);
    Ok(Replayed { tracker, map, observations, stored, times, depth_offset_ms, poses })
}

/// Largest and median difference to poses of the same device times: (frames, mm, mm, degrees).
fn apart(ours: &[(u64, Transform)], rows: &[TrackRow]) -> (usize, f64, f64, f64) {
    let theirs: HashMap<u64, &TrackRow> = rows.iter().map(|r| (r.device_ms, r)).collect();
    let (mut mm, mut deg) = (Vec::new(), 0f64);
    for (t, pose) in ours {
        let Some(r) = theirs.get(t) else { continue };
        mm.push(pose.translation.as_dvec3().distance(glam::Vec3::from_array(r.translation).as_dvec3()));
        let (a, b) = (pose.rotation.as_dquat().normalize(), glam::Quat::from_array(r.rotation).as_dquat().normalize());
        // From the vector part: exact for tiny angles.
        deg = deg.max((2.0 * (a.inverse() * b).xyz().length().min(1.0).asin()).to_degrees());
    }
    mm.sort_by(f64::total_cmp);
    (mm.len(), mm.last().copied().unwrap_or(0.0), mm.get(mm.len() / 2).copied().unwrap_or(0.0), deg)
}

/// Share of `points` with a point of `by` within 1 mm.
fn covered(points: &[Point3D], by: &[Point3D]) -> f64 {
    let cell = |p: &Point3D| p.position.map(|v| v.floor() as i32);
    let mut grid: HashMap<[i32; 3], Vec<glam::Vec3>> = HashMap::new();
    for p in by {
        grid.entry(cell(p)).or_default().push(p.position.into());
    }
    let near = |p: &&Point3D| {
        let ([x, y, z], at) = (cell(p), glam::Vec3::from(p.position));
        (0..27).any(|i| grid.get(&[x + i % 3 - 1, y + i / 3 % 3 - 1, z + i / 9 - 1]).is_some_and(|c| c.iter().any(|q| q.distance(at) <= 1.0)))
    };
    points.iter().filter(near).count() as f64 / points.len().max(1) as f64
}

fn stickers_csv(map: &MarkerMap) -> String {
    map.markers.iter().fold("id,x_mm,y_mm,z_mm,sightings\n".to_string(), |s, m| {
        let [x, y, z] = m.position;
        s + &format!("{},{x:.4},{y:.4},{z:.4},{}\n", m.id, m.observations)
    })
}

fn run(o: &Options) -> Result<(), String> {
    check_out(&o.out, &o.pass)?;
    if !o.pass.join("capture.json").is_file() {
        return Err("This is not the folder of a recorded pass (no capture.json in it). Give the pass-<n> folder of a project.".into());
    }
    let record = read_capture(&o.pass.join("capture.json")).map_err(|_| "The capture record of this pass (capture.json) cannot be read.")?;
    let config: ScanConfig = serde_json::from_value(record.scan_config.clone()).map_err(|e| format!("The scan settings of this pass cannot be read: {e}"))?;
    if let Some(why) = unsupported(&o.pass, &record, &config) {
        return Err(why);
    }
    let logged = read_tracking_log(&o.pass.join(record.tracking_log.as_deref().unwrap_or("tracking.csv")))
        .map_err(|_| "The tracking log of this pass (tracking.csv) cannot be read; it says which frames the scan used.")?;

    let t = Instant::now();
    let pass = replay(&o.pass, &record, &logged)?;
    println!("Replayed {} of {} logged frames in {:.1} s; {} stored in the cloud.", pass.poses.len(), logged.len(), t.elapsed().as_secs_f32(), pass.stored.len());
    let (n, worst, median, deg) = apart(&pass.poses, &logged);
    println!("Against the live scan (for information; newer program versions place frames a little differently): {n} frames, median {median:.3} mm, largest {worst:.3} mm / {deg:.3} deg.");
    if let Some(check) = &o.check {
        let rows = read_tracking_log(check).map_err(|_| "The file given with --check cannot be read.")?;
        let (n, worst, _, deg) = apart(&pass.poses, &rows);
        println!("Against the app's replay: {n} of {} frames, largest {worst:.4} mm / {deg:.4} deg.", rows.len());
        if n != rows.len() || n != pass.poses.len() || worst > 0.001 || deg > 0.001 {
            return Err("The replay here is not the app's replay (limit 0.001 mm / 0.001 deg), so its result would say nothing about the app.".into());
        }
    }

    let cfg = PassRefineConfig { baseline_mm: o.baseline_mm, ..PassRefineConfig::default() };
    let t = Instant::now();
    let outcome = refine_pass(&pass.map, &pass.observations, &cfg);
    let solve = t.elapsed();
    let r = outcome.report();
    println!("\nStickers: {} in the map, {} seen often enough to be solved for.", r.stickers, r.stickers_used);
    println!("Sightings: {} in {} of {} recorded frames; {} did not fit and were left out.", r.sightings, r.frames_used, r.frames, r.outliers);
    if r.holdout.sightings > 0 {
        for (h, all, what) in [(&r.holdout, &r.with_left_out[0], "5 frames left out at a time"), (&r.holdout_long, &r.with_left_out[1], "a quarter of the scan left out at a time")] {
            println!("Check on frames the solution did not use ({what}): a sticker sits {:.4} -> {:.4} mm (median), {:.4} -> {:.4} mm (95 %) off.", h.median_before, h.median_after, h.p95_before, h.p95_after);
            println!("    With the new weights on the old stickers: {:.4} mm (median), {:.4} mm (95 %).", h.median_reweighted, h.p95_reweighted);
            if all != h {
                println!("    With the stickers judged too that the solution left out: {:.4} -> {:.4} mm (median), {:.4} -> {:.4} mm (95 %).", all.median_before, all.median_after, all.p95_before, all.p95_after);
            }
        }
    }
    println!("Solved in {:.3} s ({} rounds, weights: {}).", solve.as_secs_f64(), r.iterations, o.baseline_mm.map_or("equal".into(), |b| format!("{b} mm camera distance")));

    let before = pass.tracker.fused_points();
    let old: Vec<Transform> = pass.tracker.keyframes().iter().map(|k| k.pose).collect();
    let mut result = None;
    match &outcome {
        PassRefineOutcome::Unchanged { reason, .. } => println!("\nLeft as it was. {reason}"),
        PassRefineOutcome::Refined(refined) => {
            let at: Vec<f64> = pass.stored.iter().map(|i| pass.times.get(i).map_or(f64::NAN, |t| *t as f64 + pass.depth_offset_ms)).collect();
            let corrections = PoseCorrections::new(refined, |i| pass.times.get(&i).map(|t| *t as f64));
            let (frames, applied) = corrections.apply(pass.tracker.keyframes(), &pass.stored, &at).ok_or("A stored frame has no time, so the pass is left alone.")?;
            let turn = old.iter().zip(&frames).map(|(a, b)| a.rotation.as_dquat().angle_between(b.pose.rotation.as_dquat()).to_degrees()).fold(0.0, f64::max);
            let new: Vec<Transform> = frames.iter().map(|k| k.pose).collect();
            let t = Instant::now();
            let cloud = Tracker::from_keyframes(pass.tracker.config.clone(), frames).fused_points();
            println!("\nRefined. Cloud built again in {:.1} s.", t.elapsed().as_secs_f32());
            println!("{:.2} % of the old points have a new one within 1 mm; {:.2} % of the new ones an old one.", 100.0 * covered(&before, &cloud), 100.0 * covered(&cloud, &before));
            println!("Stickers listed twice and joined: {}. Largest sticker shift {:.3} mm (RMS {:.3} mm).", r.joined, r.max_sticker_shift_mm, r.rms_sticker_shift_mm);
            println!("Surface moved {:.3} mm (median frame), {:.3} mm (largest); largest turn {turn:.3} deg.", applied.median_shift_mm, applied.max_shift_mm);
            println!(
                "Of {} stored frames: {} got the correction worked out for their time, {} were at a jump (that of the nearer frame used), {} before the first or after the last solved frame, {} had too few sticker sightings on record and moved like the frames around them (an error of their own stays; {} of them are over 1 s from any solved frame); {} were in gaps over 0.4 s.",
                applied.frames, applied.between, applied.jumps, applied.ends, applied.borrowed, applied.far, applied.long_gaps
            );
            if corrections.disagreeing > 0 {
                println!("{} frames with only three stickers disagreed with their neighbours and got the neighbours' correction.", corrections.disagreeing);
            }
            result = Some((cloud, new, &refined.map));
        }
    }
    let (after, new, map) = result.unwrap_or_else(|| (before.clone(), old.clone(), &pass.map));
    println!("Points: {} -> {}. Stickers: {} -> {}.", before.len(), after.len(), pass.map.len(), map.len());

    std::fs::create_dir_all(&o.out).map_err(|e| format!("The output folder cannot be made: {e}"))?;
    let text = |name: &str, s: String| std::fs::write(o.out.join(name), s).map_err(|e| format!("{name} cannot be written: {e}"));
    let cloud = |name: &str, points| scancraft_io::save_ply_binary(&PointCloud::from_points(points), o.out.join(name)).map_err(|e| format!("{name} cannot be written: {e}"));
    cloud("before.ply", before)?;
    cloud("after.ply", after)?;
    text("stickers_before.csv", stickers_csv(&pass.map))?;
    text("stickers_after.csv", stickers_csv(map))?;
    let mut csv = String::from("frame,device_ms");
    for when in ["before", "after"] {
        for v in ["qx", "qy", "qz", "qw", "x_mm", "y_mm", "z_mm"] {
            csv += &format!(",{v}_{when}");
        }
    }
    csv.push('\n');
    for ((i, a), b) in pass.stored.iter().zip(&old).zip(&new) {
        csv += &format!("{i},{}", pass.times.get(i).copied().unwrap_or_default());
        for p in [a, b] {
            for v in p.rotation.to_array() {
                csv += &format!(",{v:.7}");
            }
            for v in p.translation.to_array() {
                csv += &format!(",{v:.4}");
            }
        }
        csv.push('\n');
    }
    text("poses.csv", csv)?;
    println!("Results are in the output folder.");
    Ok(())
}
