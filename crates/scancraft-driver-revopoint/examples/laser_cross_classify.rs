//! Classifies every frame of a Cross Lines (or Single Line) recording by the first stage of the
//! laser-line geometry that drops it, and counts per stage and per calibrated plane:
//!
//! 1. `no line pixels`     no Steger line samples in the left or right image
//! 2. `no chains`          samples, but none linked into a chain of `min_chain` samples
//! 3. `no pairing`         chains in both images but no left/right pairing survives the pairing
//!                         checks (family, row overlap, depth window); the rejects are counted
//! 4. `no plane match`     pairings, but none fits a calibrated plane of the chain's family
//! 5. `geometry`           points
//!
//! `cargo run --release -p scancraft-driver-revopoint --example laser_cross_classify -- <rec.bin> <calibration dir> [first] [last]`
//!
//! Env: `PLANES=<json>` planes to use (default `<calibration dir>/laser_planes-0.json`; `online`
//! calibrates from the first frames like a first scan; `none` is the same as `online`),
//! `PATTERN=single` for a Single Line recording, `LIVE_ONLY=<tracking.csv>` classify only the frames the
//! app processed (the rows of the log), `PNG_DIR=<dir>` + `PNG_FRAMES=1,5,9` draw those frames
//! (left image, chains: green matched, red paired but no plane, orange ambiguous, cyan unpaired),
//! `CALIBRATE_TO=<file>` calibrate the planes once from all laser frames, write them and stop, `CAL_OLD=1` calibrate online as before 2026-12-07 (every frame's stretch counts, no reference plane), `REFERENCE=1` find a reference plane and judge the planes in use against it, `CSV=<file>` per-frame table, `DUMP_CLOUD=<file>` every output point (optical frame), `DUMP_PLANES=<file>` write the planes in use at the end, `TOL=<mm>` / `FRAC=<0..1>` override the plane tolerance /
//! min plane fraction, `ZMIN` / `ZMAX` the depth window, `HIST=1` print the histogram of the best
//! plane fraction of every paired chain.

use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
use scancraft_laser::planes::LaserPlaneSet;
use scancraft_laser::{LaserLineDepth, Pattern};
use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;

fn calibration_files(dir: &Path) -> Vec<(String, Vec<u8>)> {
    fn walk(root: &Path, dir: &Path, out: &mut Vec<(String, Vec<u8>)>) {
        for entry in std::fs::read_dir(dir).expect("calibration dir").flatten() {
            let path = entry.path();
            if path.is_dir() {
                walk(root, &path, out);
            } else {
                let name = path.strip_prefix(root).unwrap().to_string_lossy().replace('\\', "/");
                out.push((name, std::fs::read(&path).expect("calibration file")));
            }
        }
    }
    let mut out = Vec::new();
    walk(dir, dir, &mut out);
    out
}

fn env_f32(name: &str) -> Option<f32> {
    std::env::var(name).ok().and_then(|v| v.parse().ok())
}

fn stage(s: &scancraft_laser::FrameStats) -> &'static str {
    if s.left_samples == 0 || s.right_samples == 0 {
        "no line pixels"
    } else if s.left_chains == 0 || s.right_chains == 0 {
        "no chains"
    } else if s.candidates == 0 {
        "no pairing"
    } else if s.matched_chains == 0 {
        if s.ambiguous_chains > 0 && s.no_plane_chains == 0 {
            "only ambiguous"
        } else {
            "no plane match"
        }
    } else if s.points == 0 {
        "matched, no points"
    } else {
        "geometry"
    }
}

fn draw(frame: &scancraft_core::SensorFrame, laser: &LaserLineDepth, planes: &LaserPlaneSet, tol: f32, frac_min: f32, path: &Path) {
    let Some(fl) = laser.candidates(frame) else { return };
    let ir = frame.ir.as_ref().unwrap();
    let (w, h) = (ir.left.width, ir.left.height);
    // Left image above, right image below; chains painted over each.
    let mut img = image::RgbImage::new(w, h * 2);
    for y in 0..h {
        for x in 0..w {
            let l = ir.left.data[(y * w + x) as usize];
            let r = ir.right.as_ref().unwrap().data[(y * w + x) as usize];
            img.put_pixel(x, y, image::Rgb([l / 2, l / 2, l / 2]));
            img.put_pixel(x, y + h, image::Rgb([r / 2, r / 2, r / 2]));
        }
    }
    // Per left chain outcome.
    let mut colour = vec![[0u8, 255, 255]; fl.left.len()]; // cyan: unpaired
    let mut best: Vec<Option<(f32, usize)>> = vec![None; fl.left.len()];
    for (ci, c) in fl.candidates.iter().enumerate() {
        let fam = if fl.left[c.left].slope > 0.0 { 1 } else { -1 };
        let fit = planes.best_fit(fam, &c.points, tol);
        colour[c.left] = if fit.is_some_and(|f| f.1 >= frac_min) { [0, 255, 0] } else if colour[c.left] == [0, 255, 0] { [0, 255, 0] } else { [255, 0, 0] };
        if let Some((_, f, _)) = fit {
            if best[c.left].is_none_or(|b| f > b.0) {
                best[c.left] = Some((f, ci));
            }
        }
    }
    let mut paired_right = vec![false; fl.right.len()];
    for c in &fl.candidates {
        paired_right[c.right] = true;
    }
    let mut put = |chain: &scancraft_laser::chains::Chain, rgb: [u8; 3], dy: u32| {
        for &(u, v) in &chain.raw {
            let (x, y) = (u.round() as i64, v.round() as i64);
            for (ox, oy) in [(0i64, 0i64), (1, 0), (0, 1), (1, 1)] {
                let (px, py) = (x + ox, y + oy);
                if px >= 0 && py >= 0 && (px as u32) < w && (py as u32) < h {
                    img.put_pixel(px as u32, py as u32 + dy, image::Rgb(rgb));
                }
            }
        }
    };
    for (i, c) in fl.left.iter().enumerate() {
        put(c, colour[i], 0);
    }
    for (j, c) in fl.right.iter().enumerate() {
        put(c, if paired_right[j] { [0, 200, 0] } else { [0, 255, 255] }, h);
    }
    img.save(path).expect("png");
}

fn main() {
    env_logger::init();
    let args: Vec<String> = std::env::args().collect();
    let main = std::fs::File::open(&args[1]).expect("recording");
    let cal_dir = Path::new(&args[2]);
    let calibration = scancraft_driver_revopoint::offline::calibration_from_files(&calibration_files(cal_dir)).expect("calibration");
    let first: usize = args.get(3).map_or(1, |s| s.parse().expect("first"));
    let last: usize = args.get(4).map_or(usize::MAX, |s| s.parse().expect("last"));
    let single = std::env::var("PATTERN").is_ok_and(|v| v == "single");
    let (pattern, light) = if single { (Pattern::Single, LightSource::SingleLine) } else { (Pattern::Cross, LightSource::CrossLines) };
    let config = ScanConfig { light, tracking: TrackingMode::Marker, ..ScanConfig::default() };

    let planes_arg = std::env::var("PLANES").unwrap_or_else(|_| cal_dir.join("laser_planes-0.json").to_string_lossy().into_owned());
    let planes: Option<LaserPlaneSet> = match planes_arg.as_str() {
        "online" | "none" => None,
        p => Some(serde_json::from_str(&std::fs::read_to_string(p).expect("planes file")).expect("planes json")),
    };
    let mut laser = match &planes {
        Some(p) => LaserLineDepth::with_planes(pattern, p.clone()),
        None => LaserLineDepth::without_cache(pattern),
    };
    if std::env::var_os("CAL_OLD").is_some() {
        // The calibration as it was before 2026-12-07: every frame's stretch counts, no reference plane.
        laser.calibration.same_place_mm = 0.0;
        laser.calibration.use_reference = false;
    }
    if let Some(v) = env_f32("TOL") {
        laser.params.plane_tolerance_mm = v;
    }
    if let Some(v) = env_f32("FRAC") {
        laser.params.min_plane_fraction = v;
    }
    if let Some(v) = env_f32("ZMIN") {
        laser.params.z_min = v;
    }
    if let Some(v) = env_f32("ZMAX") {
        laser.params.z_max = v;
    }
    if let Ok(out) = std::env::var("CALIBRATE_TO") {
        // Calibrate the planes once from every laser frame of the recording (like a calibration
        // scan), write them to `out` and stop. Use them with PLANES=<out>.
        let mut frames: Vec<scancraft_laser::planes::FrameCandidates> = Vec::new();
        let cal_laser = LaserLineDepth::without_cache(pattern);
        let cal_main = std::fs::File::open(&args[1]).expect("recording");
        let cal_calibration = scancraft_driver_revopoint::offline::calibration_from_files(&calibration_files(cal_dir)).expect("calibration");
        scancraft_driver_revopoint::offline::decode_recording(&config, Arc::new(cal_calibration), cal_main, None::<std::fs::File>, |frame| {
            if let Some(fl) = cal_laser.candidates(&frame) {
                if fl.candidates.len() >= 5 {
                    let families = fl.candidates.iter().map(|c| if fl.left[c.left].slope > 0.0 { 1 } else { -1 }).collect();
                    frames.push(scancraft_laser::planes::FrameCandidates { candidates: fl.candidates, families });
                }
            }
            true
        })
        .expect("replay");
        let mut cp = laser.calibration;
        if std::env::var_os("CAL_OLD").is_some() {
            cp.same_place_mm = 0.0;
            cp.use_reference = false;
        }
        let t = std::time::Instant::now();
        let set = LaserPlaneSet::calibrate(&frames, &cp);
        println!("calibrated {} planes from {} laser frames in {:.1} s", set.planes.len(), frames.len(), t.elapsed().as_secs_f32());
        for p in &set.planes {
            println!("  family {:+} support {:3} normal {:.4?} offset {:.2}", p.family, p.support, p.normal, p.offset);
        }
        std::fs::write(out, serde_json::to_string_pretty(&set).unwrap()).expect("write planes");
        return;
    }
    let live: Option<std::collections::BTreeSet<usize>> = std::env::var("LIVE_ONLY").ok().map(|p| {
        // tracking.csv: `segment,frame,...`; the frame number is the 1-based index of the
        // decoded frame as the replay counts it.
        std::fs::read_to_string(p).expect("tracking.csv").lines().filter(|l| !l.starts_with('#') && !l.starts_with("segment")).filter_map(|l| l.split(',').nth(1)?.parse().ok()).collect()
    });
    let png_frames: Vec<usize> = std::env::var("PNG_FRAMES").map(|v| v.split(',').filter_map(|x| x.trim().parse().ok()).collect()).unwrap_or_default();
    let png_dir = std::env::var("PNG_DIR").ok();
    let mut csv = std::env::var("CSV").ok().map(|_| String::from("frame,device_ms,stage,family_pos,family_neg,left_samples,right_samples,left_chains,right_chains,candidates,paired_chains,no_plane_chains,ambiguous,matched,matched_pos,matched_neg,points,plane_hits\n"));
    let hist = std::env::var_os("HIST").is_some();
    // REFERENCE=1: look for a reference plane (a surface both families lie on) in the laser
    // frames and report how the planes in use agree with it.
    let want_reference = std::env::var_os("REFERENCE").is_some();
    let mut ref_frames: Vec<scancraft_laser::planes::FrameCandidates> = Vec::new();
    // DUMP_CLOUD=<file.csv>: every output point as `frame,x,y,z` in the optical frame (mm).
    let mut cloud_csv = std::env::var("DUMP_CLOUD").ok().map(|_| String::from("frame,x,y,z\n"));

    let mut per_stage: BTreeMap<&'static str, usize> = BTreeMap::new();
    let mut plane_hit_frames: BTreeMap<usize, usize> = BTreeMap::new();
    let mut plane_hit_chains: BTreeMap<usize, usize> = BTreeMap::new();
    let mut rejects = scancraft_laser::stereo::CandidateRejects::default();
    let (mut total, mut geometry_frames, mut points_total) = (0usize, 0usize, 0usize);
    let (mut chains_paired, mut chains_matched, mut chains_no_plane, mut chains_ambiguous, mut chains_left) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut frac_hist = [0usize; 11];
    let mut family_stage: BTreeMap<(&'static str, &'static str), usize> = BTreeMap::new();
    let mut prev_family = "";
    // Crossing check: the previous frame's cloud and dominant family.
    let mut prev_cloud: Option<(i8, scancraft_core::PointCloud)> = None;
    let mut crossing_diffs: Vec<f32> = Vec::new();
    let mut runs: Vec<(String, usize)> = Vec::new();
    scancraft_driver_revopoint::offline::decode_recording(&config, Arc::new(calibration), main, None::<std::fs::File>, |frame| {
        let n = frame.frame_index as usize;
        if n < first {
            return true;
        }
        if n > last {
            return false;
        }
        let Some(ir) = frame.ir.as_ref() else { return true };
        let _ = ir;
        let in_live = live.as_ref().is_none_or(|l| l.contains(&n));
        if let (Some(dir), true) = (&png_dir, png_frames.contains(&n)) {
            if let Some(p) = laser.planes().cloned().or(planes.clone()) {
                std::fs::create_dir_all(dir).ok();
                draw(&frame, &laser, &p, laser.params.plane_tolerance_mm, laser.params.min_plane_fraction, &Path::new(dir).join(format!("frame-{n:04}.png")));
            }
        }
        if hist {
            if let (Some(fl), Some(set)) = (laser.candidates(&frame), laser.planes()) {
                let mut best: BTreeMap<usize, f32> = BTreeMap::new();
                for c in &fl.candidates {
                    let fam = if fl.left[c.left].slope > 0.0 { 1 } else { -1 };
                    if let Some((_, f, _)) = set.best_fit(fam, &c.points, laser.params.plane_tolerance_mm) {
                        let e = best.entry(c.left).or_insert(0.0);
                        *e = e.max(f);
                    }
                }
                for f in best.values() {
                    frac_hist[(f * 10.0).round() as usize] += 1;
                }
            }
        }
        if want_reference {
            if let Some(fl) = laser.candidates(&frame) {
                if fl.candidates.len() >= 5 {
                    let families = fl.candidates.iter().map(|c| if fl.left[c.left].slope > 0.0 { 1 } else { -1 }).collect();
                    ref_frames.push(scancraft_laser::planes::FrameCandidates { candidates: fl.candidates, families });
                }
            }
        }
        let Some(result) = laser.process(&frame) else { return true };
        if !in_live {
            return true;
        }
        if let Some(c) = cloud_csv.as_mut() {
            for p in &result.cloud.points {
                let q = p.position; // scanner frame (x, y forward, z up) -> optical (x, -z, y)
                c.push_str(&format!("{n},{:.2},{:.2},{:.2}\n", q[0], -q[2], q[1]));
            }
        }
        let s = &result.stats;
        let st = stage(s);
        total += 1;
        *per_stage.entry(st).or_default() += 1;
        points_total += s.points;
        if s.points > 0 {
            geometry_frames += 1;
        }
        for (k, &h) in s.plane_hits.iter().enumerate() {
            if h > 0 {
                *plane_hit_frames.entry(k).or_default() += 1;
                *plane_hit_chains.entry(k).or_default() += h as usize;
            }
        }
        let r = &s.rejects;
        rejects.other_family += r.other_family;
        rejects.no_overlap += r.no_overlap;
        rejects.no_mid_sample += r.no_mid_sample;
        rejects.mid_depth_out += r.mid_depth_out;
        rejects.too_few_points += r.too_few_points;
        rejects.median_depth_out += r.median_depth_out;
        let dom: i8 = match s.left_chains_by_family {
            [p, n] if p > 2 * n => 1,
            [p, n] if n > 2 * p => -1,
            _ => 0,
        };
        if dom != 0 && !result.cloud.is_empty() {
            if let Some((pf, pc)) = &prev_cloud {
                if *pf == -dom {
                    crossing_diffs.extend(scancraft_laser::check::crossing_depth_differences(pc, &result.cloud, 0.0007));
                }
            }
            prev_cloud = Some((dom, result.cloud.clone()));
        } else {
            prev_cloud = None;
        }
        chains_left += s.left_chains;
        chains_paired += s.left_chains_paired;
        chains_matched += s.matched_chains;
        chains_no_plane += s.no_plane_chains;
        chains_ambiguous += s.ambiguous_chains;
        // Which family dominates the frame, and what happens to it.
        let fam = match s.left_chains_by_family {
            [p, n] if p > 2 * n => "+",
            [p, n] if n > 2 * p => "-",
            _ => "mixed/none",
        };
        *family_stage.entry((fam, st)).or_default() += 1;
        if fam != prev_family {
            runs.push((fam.to_string(), 0));
            prev_family = fam;
        }
        runs.last_mut().unwrap().1 += 1;
        if let Some(c) = csv.as_mut() {
            c.push_str(&format!(
                "{n},{},{st},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{:?}\n",
                frame.timestamp_ms,
                s.left_chains_by_family[0],
                s.left_chains_by_family[1],
                s.left_samples,
                s.right_samples,
                s.left_chains,
                s.right_chains,
                s.candidates,
                s.left_chains_paired,
                s.no_plane_chains,
                s.ambiguous_chains,
                s.matched_chains,
                s.matched_by_family[0],
                s.matched_by_family[1],
                s.points,
                s.plane_hits
            ));
        }
        true
    })
    .expect("replay");
    if let (Ok(p), Some(c)) = (std::env::var("CSV"), csv) {
        std::fs::write(p, c).expect("csv");
    }
    if let (Ok(path), Some(c)) = (std::env::var("DUMP_CLOUD"), cloud_csv) {
        std::fs::write(path, c).expect("cloud dump");
    }
    if let (Ok(path), Some(p)) = (std::env::var("DUMP_PLANES"), laser.planes()) {
        std::fs::write(path, serde_json::to_string_pretty(p).unwrap()).expect("planes dump");
    }
    if want_reference {
        let tol = laser.params.plane_tolerance_mm;
        let t = std::time::Instant::now();
        let r = scancraft_laser::reference::find_reference_plane(&ref_frames, tol);
        println!("\nreference plane over {} laser frames ({:.2} s): {r:?}", ref_frames.len(), t.elapsed().as_secs_f32());
        if let (Some(r), Some(p)) = (r, laser.planes()) {
            let a = scancraft_laser::reference::agreement(p, &ref_frames, &r, tol, laser.params.min_plane_fraction);
            println!("planes in use on the chains the reference plane explains: {} right, {} wrong ({a:?}; judged wrong: {})", a.agree, a.contradict, a.is_wrong());
        }
    }
    let planes_used = laser.planes().map_or(0, |p| p.planes.len());
    println!("frames classified: {total}; planes in use: {planes_used}");
    println!("\nfirst stage that drops the frame:");
    for (st, n) in &per_stage {
        println!("  {st:20} {n:4} ({:.0} %)", *n as f32 * 100.0 / total.max(1) as f32);
    }
    println!("frames with geometry {geometry_frames}/{total}, {:.0} points per geometry frame", points_total as f32 / geometry_frames.max(1) as f32);
    println!("\nleft chains (all frames): {chains_left}; paired {chains_paired}; matched to a plane {chains_matched}; paired but no plane {chains_no_plane}; ambiguous {chains_ambiguous}");
    println!("chain-pair rejects: {rejects:?}");
    let cr = scancraft_laser::check::CrossingReport::from_differences(crossing_diffs);
    println!(
        "crossing check (adjacent frames of opposite family, 1 px): {} crossings, {} within 0.5 mm ({:.0} %), {} within 2 mm, median |dz| {:.2} mm",
        cr.crossings,
        cr.within_0_5_mm,
        cr.agreement() * 100.0,
        cr.within_2_mm,
        cr.median_mm
    );
    println!("\nplane hits (frames with >= 1 matched chain / matched chains):");
    if let Some(p) = laser.planes() {
        for (k, pl) in p.planes.iter().enumerate() {
            println!("  plane {k:2} family {:+} support {:3}: {:4} / {:4}", pl.family, pl.support, plane_hit_frames.get(&k).unwrap_or(&0), plane_hit_chains.get(&k).unwrap_or(&0));
        }
    }
    println!("\ndominant line family of the frame x first dropping stage:");
    for ((fam, st), n) in &family_stage {
        println!("  family {fam:10} {st:20} {n}");
    }
    let runs_s: Vec<String> = runs.iter().map(|(f, n)| format!("{f}x{n}")).collect();
    println!("family runs: {}", runs_s.join(" "));
    if hist {
        println!("\nbest plane fraction per paired left chain (0.0 .. 1.0 in tenths): {frac_hist:?}");
    }
}
