//! The AI mask on a recorded Hybrid HD pass whose object was turned by hand in front of a scanner
//! that stood still (`#[ignore]`, real GPU, private recording). `recorded_hand_turned_live` is the
//! app's own live path at scanner speed (`mask_wait.rs`); the others are the trials before it.
//!
//! The model follows the clicked object through the recorded colour pictures, the depth is cut to
//! its mask, and the tracker sees only the cut depth: does the object track itself then?
//!
//! `SCANCRAFT_HAND_PASS` pass folder, `SCANCRAFT_HAND_OUT` output folder (outside the repository),
//! `SCANCRAFT_HAND_PROMPTS` `"<colour frame>:<x>,<y>[:neg];..."` or `"<colour frame>:<x0>,<y0>,<x1>,<y1>"` (a box) in fractions of the picture (the
//! first frame named is the lock), and optionally `SCANCRAFT_HAND_VARIANT` (folder name of the
//! model), `SCANCRAFT_HAND_STEP` (the AI answers every n-th frame, the others are left out, as if
//! each frame waited for its own mask), `SCANCRAFT_HAND_ERODE` (px of the colour picture),
//! `SCANCRAFT_HAND_DOTS` (`off`: only pixels the fringes place), `SCANCRAFT_HAND_TRACKING`
//! (`color`), `SCANCRAFT_HAND_DUMP` (pictures and depth of every n-th answer).

use std::collections::BTreeMap;
use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

use scancraft_core::SensorFrame;
use scancraft_driver::{LightSource, TrackingMode};
use scancraft_driver_revopoint::offline;
use scancraft_hybrid::{hybrid_depth_filled, DotFill, HybridParams};
use scancraft_segment::{FramePrompt, ModelVariant};

use crate::live_ai::mask_depth_map;
use crate::live_ai_bench::{init_ort, load_live_like, model_files_for};

fn env(name: &str) -> Option<String> {
    std::env::var(format!("SCANCRAFT_HAND_{name}")).ok().filter(|v| !v.is_empty())
}

fn number(name: &str, default: usize) -> usize {
    env(name).and_then(|v| v.parse().ok()).unwrap_or(default)
}

#[test]
#[ignore = "set SCANCRAFT_HAND_PASS, _OUT and _PROMPTS; needs the installed SAM 2.1 models"]
fn recorded_hand_turned_object() {
    let pass = PathBuf::from(env("PASS").expect("SCANCRAFT_HAND_PASS"));
    let out = PathBuf::from(env("OUT").expect("SCANCRAFT_HAND_OUT"));
    std::fs::create_dir_all(&out).unwrap();
    // Numbers per prompt: two for a click (and whether it is on the object), four for a box.
    let mut prompts: BTreeMap<usize, Vec<(Vec<f32>, bool)>> = BTreeMap::new();
    for one in env("PROMPTS").expect("SCANCRAFT_HAND_PROMPTS").split(';') {
        let part: Vec<&str> = one.split(':').collect();
        let at = part[1].split(',').map(|v| v.parse().unwrap()).collect();
        prompts.entry(part[0].parse().unwrap()).or_default().push((at, part.get(2) != Some(&"neg")));
    }
    let variant = env("VARIANT").map_or(ModelVariant::Sam21Tiny512Mem2Fp16, |v| ModelVariant::from_dir_name(&v).expect("SCANCRAFT_HAND_VARIANT"));
    let (step, dump, erode) = (number("STEP", 1), number("DUMP", 0), number("ERODE", 0));
    let track_dots = env("DOTS").as_deref() != Some("off");

    let meta: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(meta["scan_config"].clone()).unwrap();
    let files = scancraft_io::capture::read_calibration(&pass.join("calibration"), &["camparam.yaml", "Prgb.bin", "Distort.bin", "LC_RT.bin"].map(String::from));
    let cal = Arc::new(offline::calibration_from_files(&files).unwrap());
    let open = |name| std::io::BufReader::new(std::fs::File::open(pass.join(name)).unwrap());
    let params = HybridParams { min_mm: 200.0, max_mm: 600.0, dot_fill: DotFill::WeakFringes, ..HybridParams::default() };

    // The cut depth goes in like a scanner's own depth image, into the one-layer fusion of the mode.
    let mut fed = config.clone();
    fed.light = LightSource::FullFieldHd;
    fed.tracking = if env("TRACKING").as_deref() == Some("color") { TrackingMode::Color } else { TrackingMode::Feature };
    let mut pipeline = scancraft_pipeline::pipeline_for(&fed, params.min_mm, params.max_mm).unwrap();
    let mut tracker = scancraft_slam::Tracker::with_config(crate::project::tracker_config(&config, None, true, true));

    let (ort, _) = init_ort();
    let mut model = load_live_like(&ort, &model_files_for(variant));
    println!("model {} on {}", variant.dir_name(), model.provider());

    let mut csv = std::io::BufWriter::new(std::fs::File::create(out.join("frames.csv")).unwrap());
    writeln!(csv, "n,frame,ms,ai_ms,vision_ms,memory_ms,decode_ms,store_ms,prepost_ms,iou,logit,ai_state,mask_px,depth_px,cut_px,state,inliers,rmse_mm,conflict,qx,qy,qz,qw,tx,ty,tz").unwrap();
    let first = *prompts.keys().next().unwrap();
    let (mut n, mut ai_ms, mut states) = (0usize, Vec::new(), BTreeMap::<String, usize>::new());
    offline::decode_recording(&config, cal, open("raw.bin"), Some(open("raw_rgb.bin")), |frame| {
        let Some(colour) = frame.color.as_ref() else { return true };
        let k = n;
        n += 1;
        if k < first || ((k - first) % step != 0 && !prompts.contains_key(&k)) {
            return true;
        }
        let image = &colour.image;
        let t0 = Instant::now();
        let answer = match prompts.get(&k) {
            Some(points) => {
                let (w, h) = (image.width as f32, image.height as f32);
                let prompt = points.iter().fold(FramePrompt::default(), |p, (at, inside)| match at[..] {
                    [x0, y0, x1, y1] => p.with_box(x0 * w, y0 * h, x1 * w, y1 * h),
                    _ => p.with_point(at[0] * w, at[1] * h, *inside),
                });
                model.add_prompt(k as u64, image, &prompt).unwrap()
            }
            None => model.propagate(k as u64, image).unwrap(),
        };
        let took = t0.elapsed().as_secs_f32() * 1000.0;
        if k > first {
            ai_ms.push(took);
        }
        let mask = if erode > 0 { answer.mask.eroded(erode) } else { answer.mask.clone() };
        let camera = colour.camera.as_ref().expect("colour calibration");
        let ir = frame.ir.as_ref().unwrap();
        let (placed, filled) = hybrid_depth_filled(&ir.left, ir.right.as_ref().unwrap(), frame.fringes.as_ref(), ir.rig.as_ref().unwrap(), &params);
        let whole = filled.unwrap_or_else(|| placed.clone());
        let cut = mask_depth_map(if track_dots { &whole } else { &placed }, camera, &mask).unwrap();
        let count = |d: &scancraft_core::DepthMap| d.data.iter().filter(|&&v| v > 0).count();
        let (depth_px, cut_px) = (count(&whole), count(&cut));

        let mut single = SensorFrame::new(frame.frame_index, frame.timestamp_ms);
        single.depth = Some(cut);
        single.color = frame.color.clone();
        // A frame without the object is not shown to the tracker: held, as the live mask does.
        let status = if answer.status.is_lost() { None } else { pipeline.process(&single, &mut tracker) };
        let state = status.as_ref().map_or("held".to_string(), |s| format!("{:?}", s.state).to_lowercase());
        *states.entry(state.clone()).or_default() += 1;
        let t = answer.timings;
        write!(
            csv,
            "{k},{},{},{took:.1},{:.1},{:.1},{:.1},{:.1},{:.1},{:.3},{:.2},{},{},{depth_px},{cut_px},{state}",
            frame.frame_index,
            frame.timestamp_ms,
            t.vision_encoder_ms,
            t.memory_attention_ms,
            t.mask_decoder_ms,
            t.memory_encoder_ms,
            t.preprocess_ms + t.postprocess_ms,
            answer.iou_score,
            answer.object_score_logit,
            if answer.status.is_lost() { "lost" } else { "ok" },
            answer.mask.foreground_count(),
        )
        .unwrap();
        match &status {
            Some(s) => {
                let (q, p) = (s.current_pose.rotation, s.current_pose.translation);
                writeln!(csv, ",{},{:.3},{:.3},{},{},{},{},{},{},{}", s.inliers, s.rmse_mm, s.visibility_conflict, q.x, q.y, q.z, q.w, p.x, p.y, p.z).unwrap();
            }
            None => writeln!(csv, ",0,0,0,,,,,,,").unwrap(),
        }
        if dump > 0 && ((k - first) / step) % dump == 0 {
            // The picture, the AI's mask, and the depth in 0.1 mm with the mask's verdict per depth pixel.
            let picture = image::RgbImage::from_raw(image.width, image.height, image.data.clone()).expect("an RGB picture");
            image::imageops::thumbnail(&picture, image.width / 2, image.height / 2).save(out.join(format!("{k:05}.jpg"))).unwrap();
            let grey = image::GrayImage::from_raw(answer.mask.width, answer.mask.height, answer.mask.data.clone()).unwrap();
            image::imageops::thumbnail(&grey, image.width / 2, image.height / 2).save(out.join(format!("{k:05}_mask.png"))).unwrap();
            let kept = mask_depth_map(&whole, camera, &answer.mask).unwrap();
            let mut file = std::io::BufWriter::new(std::fs::File::create(out.join(format!("{k:05}.bin"))).unwrap());
            for v in [whole.width, whole.height] {
                file.write_all(&v.to_le_bytes()).unwrap();
            }
            for d in &whole.data {
                file.write_all(&((*d as f32 * whole.scale_mm * 10.0).round() as u16).to_le_bytes()).unwrap();
            }
            file.write_all(&kept.data.iter().map(|&d| (d > 0) as u8).collect::<Vec<_>>()).unwrap();
        }
        true
    })
    .unwrap();
    tracker.flush();
    let surfels: Vec<_> = tracker.fused_surfels().iter().map(|s| (s.position.to_array(), s.normal.to_array(), s.count as f32)).collect();
    crate::ff_vs_laser::write_ply(&out.join("object.ply"), &surfels);
    ai_ms.sort_by(f32::total_cmp);
    println!(
        "{n} colour frames, {} answered; AI median {:.1} ms, p95 {:.1} ms; states {states:?}; {} points",
        ai_ms.len() + 1,
        ai_ms[ai_ms.len() / 2],
        ai_ms[(ai_ms.len() - 1) * 95 / 100],
        surfels.len()
    );
}

/// The same recording through the real scan worker and its live mask, at the recording's own pace
/// (`SCANCRAFT_HAND_SLOW` times slower), the AI answering when it is ready: what the user would
/// get if the live mask could cut Hybrid HD. The depth is computed before the clock starts, so the
/// matcher's 30-40 ms per frame are not in it. `SCANCRAFT_HAND_BOX` `"x0,y0,x1,y1"`.
#[test]
#[ignore = "set SCANCRAFT_HAND_PASS, _OUT and _BOX; needs the installed SAM 2.1 models"]
fn recorded_hand_turned_live() {
    use crate::live_ai::{LiveAction, LiveAiState, SceneChoice};
    use crate::worker::{new_tracker, scan_worker, MarkerPlan, WorkerConfig};
    use std::time::Duration;
    let pass = PathBuf::from(env("PASS").expect("SCANCRAFT_HAND_PASS"));
    let out = PathBuf::from(env("OUT").expect("SCANCRAFT_HAND_OUT"));
    std::fs::create_dir_all(&out).unwrap();
    let b: Vec<f32> = env("BOX").expect("SCANCRAFT_HAND_BOX").split(',').map(|v| v.parse().unwrap()).collect();
    let variant = env("VARIANT").map_or(ModelVariant::Sam21Tiny512Mem2Fp16, |v| ModelVariant::from_dir_name(&v).expect("SCANCRAFT_HAND_VARIANT"));
    let slow: f64 = env("SLOW").and_then(|v| v.parse().ok()).unwrap_or(1.0);

    let meta: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(meta["scan_config"].clone()).unwrap();
    let files = scancraft_io::capture::read_calibration(&pass.join("calibration"), &["camparam.yaml", "Prgb.bin", "Distort.bin", "LC_RT.bin"].map(String::from));
    let cal = Arc::new(offline::calibration_from_files(&files).unwrap());
    let mut fed = config.clone();
    fed.tracking = if env("TRACKING").as_deref() == Some("color") { TrackingMode::Color } else { TrackingMode::Feature };

    let (ort, _) = init_ort();
    let model = load_live_like(&ort, &model_files_for(variant));
    let live = Arc::new(LiveAiState::with_backend(Arc::new(crate::live_ai_bench::RealSingleBackend::new(variant, model, 0.0))));
    live.set_enabled(true);
    live.set_scene_choice(if env("SCENE").as_deref() == Some("auto") { SceneChoice::Automatic } else { SceneChoice::ObjectMoves });
    live.act(LiveAction::Box { nx0: b[0], ny0: b[1], nx1: b[2], ny1: b[3] });
    let worker = WorkerConfig {
        point_pitch_mm: config.accuracy.point_pitch_mm(),
        min_mm: 200.0,
        max_mm: 600.0,
        imu_to_sensor: None,
        laser_metro: None,
        live_mask_off: None,
        transport: None,
        marker_line_pieces: false,
        colour_geometry_version: None,
        one_layer: true,
        hybrid_dots: DotFill::WeakFringes,
        hybrid_movement: true,
        wide_dots: false,
        dot_place: false,
        leave_out_still: false,
        still_background: false,
        colour_ahead: None,
    };
    let tracker = new_tracker(&worker);
    let capture = crate::capture::CaptureLog::shared();
    capture.lock().unwrap().record.captures.push(Default::default());
    let rt = tokio::runtime::Runtime::new().unwrap();
    let (send, input) = scancraft_driver::latest_frames(Arc::new(Default::default()));
    let (ui, mut updates) = tokio::sync::mpsc::channel(2);
    let task = rt.spawn(scan_worker(input, ui, worker, fed, tracker.clone(), Arc::new(std::sync::atomic::AtomicBool::new(false)), live, Some((capture.clone(), 0)), MarkerPlan::default()));
    rt.spawn(async move { while updates.recv().await.is_some() {} });
    let open = |name| std::io::BufReader::new(std::fs::File::open(pass.join(name)).unwrap());
    let (mut frames, mut late, mut first) = (0usize, 0usize, None);
    offline::decode_recording(&config, cal, open("raw.bin"), Some(open("raw_rgb.bin")), |f| {
        let (first_ms, start) = *first.get_or_insert_with(|| (f.timestamp_ms, Instant::now()));
        let due = Duration::from_secs_f64(f.timestamp_ms.saturating_sub(first_ms) as f64 * slow / 1000.0);
        late += (start.elapsed() > due + Duration::from_millis(30)) as usize;
        std::thread::sleep(due.saturating_sub(start.elapsed()));
        frames += 1;
        send(f)
    })
    .unwrap();
    println!("{late} of {frames} frames sent more than 30 ms late");
    drop(send);
    rt.block_on(task).unwrap();
    let tracker = tracker.lock().unwrap();
    tracker.flush();
    let surfels: Vec<_> = tracker.fused_surfels().iter().map(|s| (s.position.to_array(), s.normal.to_array(), s.count as f32)).collect();
    crate::ff_vs_laser::write_ply(&out.join("object.ply"), &surfels);
    let log = capture.lock().unwrap();
    let mut states = BTreeMap::<String, usize>::new();
    let mut csv = std::io::BufWriter::new(std::fs::File::create(out.join("frames.csv")).unwrap());
    writeln!(csv, "frame,ms,state,inliers,rmse_mm,proc_ms,qx,qy,qz,qw,tx,ty,tz,kept").unwrap();
    for r in &log.rows {
        *states.entry(r.state.clone()).or_default() += 1;
        let (q, t) = (r.rotation, r.translation);
        writeln!(csv, "{},{},{},{},{},{},{},{},{},{},{},{},{},{}", r.frame, r.device_ms, r.state, r.inliers, r.rmse_mm, r.proc_ms, q[0], q[1], q[2], q[3], t[0], t[1], t[2], r.keyframe.is_some() as u8).unwrap();
    }
    println!("counts {:?}", log.record.captures[0].frames);
    println!("live: {frames} frames sent, states {states:?}, {} points; AI {:?}", surfels.len(), log.record.captures[0].live_ai_summary);
}

/// What the scan sees of one frame in [`recorded_hand_turned_recipes`].
struct Fed(Option<scancraft_pipeline::FrameGeometry>, scancraft_core::PointCloud);

impl scancraft_pipeline::DepthSource for Fed {
    fn name(&self) -> &'static str {
        "recorded cut"
    }
    fn process(&mut self, _: &SensorFrame) -> Option<scancraft_pipeline::FrameGeometry> {
        self.0.take()
    }
    fn take_fill(&mut self, _: &SensorFrame) -> Option<scancraft_pipeline::FrameFill> {
        let fill = std::mem::take(&mut self.1);
        Some(Box::new(|| fill))
    }
}

/// Compares recipes for tracking only the object, on masks and depth made once: which mask a picture
/// gets (`own`; the AI answers every third picture and the one between takes the `near`est answer,
/// or `both` neighbours' common part; the `last` answer), whether the dots take part in tracking,
/// and whether the visibility check sees the `whole` depth image (looking past the object
/// contradicts a wrong place) or the `cut` one. `SCANCRAFT_HAND_RECIPES` `"own-dots-whole;..."`.
#[test]
#[ignore = "set SCANCRAFT_HAND_PASS, _OUT, _PROMPTS (one box) and _RECIPES; needs the installed SAM 2.1 models"]
fn recorded_hand_turned_recipes() {
    use scancraft_core::{BackProjection, DepthMap};
    use scancraft_segment::Mask2D;
    let pass = PathBuf::from(env("PASS").expect("SCANCRAFT_HAND_PASS"));
    let out = PathBuf::from(env("OUT").expect("SCANCRAFT_HAND_OUT"));
    std::fs::create_dir_all(&out).unwrap();
    let b: Vec<f32> = env("BOX").expect("SCANCRAFT_HAND_BOX").split(',').map(|v| v.parse().unwrap()).collect();
    let meta: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(meta["scan_config"].clone()).unwrap();
    let files = scancraft_io::capture::read_calibration(&pass.join("calibration"), &["camparam.yaml", "Prgb.bin", "Distort.bin", "LC_RT.bin"].map(String::from));
    let cal = Arc::new(offline::calibration_from_files(&files).unwrap());
    let open = |name| std::io::BufReader::new(std::fs::File::open(pass.join(name)).unwrap());
    let params = HybridParams { min_mm: 200.0, max_mm: 600.0, dot_fill: DotFill::WeakFringes, ..HybridParams::default() };

    // Masks: from an earlier run's file, else from the AI.
    let kept = out.join("masks.bin");
    let known = std::fs::read(&kept).ok();
    let mut model = known.is_none().then(|| load_live_like(&init_ort().0, &model_files_for(ModelVariant::Sam21Tiny512Mem2Fp16)));
    let mut store = Vec::new();
    let mut clip: Vec<(SensorFrame, DepthMap, DepthMap, Mask2D)> = Vec::new();
    let every = number("EVERY", 1);
    let mut n = 0;
    offline::decode_recording(&config, cal, open("raw.bin"), Some(open("raw_rgb.bin")), |mut frame| {
        let Some(colour) = frame.color.as_ref() else { return true };
        n += 1;
        if (n - 1) % every != 0 {
            return true;
        }
        let (w, h) = (colour.image.width, colour.image.height);
        let (k, size) = (clip.len(), (w * h) as usize);
        let mask = match (&known, model.as_mut()) {
            (Some(bytes), _) => bytes[k * size..(k + 1) * size].to_vec(),
            (None, Some(m)) => {
                let answer = if k == 0 {
                    m.add_prompt(0, &colour.image, &FramePrompt::default().with_box(b[0] * w as f32, b[1] * h as f32, b[2] * w as f32, b[3] * h as f32))
                } else {
                    m.propagate(k as u64, &colour.image)
                }
                .unwrap();
                assert_eq!((answer.mask.width, answer.mask.height), (w, h));
                if answer.status.is_lost() { vec![0; size] } else { answer.mask.data }
            }
            _ => unreachable!(),
        };
        store.extend_from_slice(&mask);
        let ir = frame.ir.take().unwrap();
        let (placed, filled) = hybrid_depth_filled(&ir.left, ir.right.as_ref().unwrap(), frame.fringes.take().as_ref(), ir.rig.as_ref().unwrap(), &params);
        let filled = filled.unwrap_or_else(|| placed.clone());
        clip.push((frame, placed, filled, Mask2D { width: w, height: h, data: mask }));
        true
    })
    .unwrap();
    if known.is_none() {
        std::fs::write(&kept, &store).unwrap();
    }
    drop((store, known, model));
    println!("{} pictures", clip.len());

    let recipes = env("RECIPES").expect("SCANCRAFT_HAND_RECIPES");
    let run = |recipe: &str| {
        let part: Vec<&str> = recipe.split('-').collect();
        let (dots, whole) = (part[1] == "dots", part[2] == "whole");
        let mut fed = config.clone();
        fed.tracking = if part.get(3) == Some(&"color") { TrackingMode::Color } else { TrackingMode::Feature };
        let mut pipeline = scancraft_pipeline::pipeline_for(&fed, params.min_mm, params.max_mm).unwrap();
        let mut tracker = scancraft_slam::Tracker::with_config(crate::project::tracker_config(&config, None, true, true));
        let project = BackProjection::new(params.min_mm, params.max_mm);
        let mut rows = String::from("n,ms,state,inliers,rmse_mm,conflict,relocated,qx,qy,qz,qw,tx,ty,tz\n");
        let mut states = BTreeMap::<String, usize>::new();
        for (k, (frame, placed, filled, _)) in clip.iter().enumerate() {
            let answers = match part[0] {
                "own" => vec![k],
                "near" => vec![(k + 1) / 3 * 3],
                "both" => vec![k / 3 * 3, k.div_ceil(3) * 3],
                "last" => vec![(k.saturating_sub(3)) / 3 * 3],
                other => panic!("mask rule {other}"),
            };
            let camera = frame.color.as_ref().unwrap().camera.as_ref().unwrap();
            let cut = |d: &DepthMap| answers.iter().fold(d.clone(), |d, &a| mask_depth_map(&d, camera, &clip[a.min(clip.len() - 1)].3).unwrap());
            let (mine, all) = (cut(placed), cut(filled));
            let cloud = if dots { all.to_point_cloud(params.min_mm, params.max_mm) } else { mine.to_point_cloud(params.min_mm, params.max_mm) };
            let fill = if dots { Default::default() } else { all.to_point_cloud_of(&project, |i| mine.data[i] == 0) };
            let depth = Some(match (whole, dots) {
                (true, _) => filled.clone(),
                (false, true) => all,
                (false, false) => mine,
            });
            pipeline.depth = Box::new(Fed((!cloud.is_empty()).then_some(scancraft_pipeline::FrameGeometry { cloud, depth, depth_cropped: false }), fill));
            let mut single = SensorFrame::new(frame.frame_index, frame.timestamp_ms);
            single.color = frame.color.clone();
            let Some(s) = pipeline.process(&single, &mut tracker) else {
                *states.entry("none".into()).or_default() += 1;
                continue;
            };
            let state = format!("{:?}", s.state).to_lowercase();
            let (q, p) = (s.current_pose.rotation, s.current_pose.translation);
            rows += &format!("{k},{},{state},{},{:.3},{:.3},{},{},{},{},{},{},{},{}\n", frame.timestamp_ms, s.inliers, s.rmse_mm, s.visibility_conflict, s.relocalized, q.x, q.y, q.z, q.w, p.x, p.y, p.z);
            *states.entry(state).or_default() += 1;
        }
        tracker.flush();
        let surfels: Vec<_> = tracker.fused_surfels().iter().map(|s| (s.position.to_array(), s.normal.to_array(), s.count as f32)).collect();
        let dir = out.join(recipe);
        std::fs::create_dir_all(&dir).unwrap();
        crate::ff_vs_laser::write_ply(&dir.join("object.ply"), &surfels);
        std::fs::write(dir.join("frames.csv"), rows).unwrap();
        println!("recipe {recipe}: {states:?}, {} points", surfels.len());
    };
    let list = std::sync::Mutex::new(recipes.split(';').collect::<Vec<_>>());
    std::thread::scope(|scope| {
        for _ in 0..number("JOBS", 4) {
            scope.spawn(|| loop {
                let Some(next) = list.lock().unwrap().pop() else { break };
                run(next);
            });
        }
    });
}
