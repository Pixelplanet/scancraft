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
//! `CALIBRATE_TO=<file>` calibrate the planes once from all laser frames, write them and stop, `CAL_REF=1` calibrate with `CalibrationParams::reference_aware()` (distinct places, reference plane; the default is the app's calibration), `VALIDATE=1` run the live stored-plane check, `REFERENCE=1` find a reference plane and judge the planes in use against it, `CSV=<file>` per-frame table, `DUMP_CLOUD=<file>` every output point (optical frame), `DUMP_PLANES=<file>` write the planes in use at the end, `TOL=<mm>` / `FRAC=<0..1>` override the plane tolerance /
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

/// `calibrating`: the laser had no planes when the frame came (`PLANES=online`); such a frame
/// only feeds the calibration and never matches a plane, whatever its lines look like.
fn stage(s: &scancraft_laser::FrameStats, calibrating: bool) -> &'static str {
    if calibrating && s.left_samples > 0 && s.right_samples > 0 && s.left_chains > 0 && s.right_chains > 0 && s.candidates > 0 {
        "calibrating (no planes yet)"
    } else if s.left_samples == 0 || s.right_samples == 0 {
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

/// Does the reference plane stand out from the ghosts? Answers "could the reference plane be a
/// surface of ghost pairings that both families share?" from the recording itself:
///
/// 1. Depth between the on-plane pairing of a chain and its other pairings (the ghosts): how far
///    apart they are along the viewing direction.
/// 2. The same search again with every pairing within `BAND_MM` (20 mm) of the reference plane removed. If the ghosts of
///    both families also lay on a common plane (the failure case), it would be found here.
/// Depth of the pairings of line chains that pass through a marker dot, against the dot's own
/// stereo depth (marker positions are in the scanner frame, depth = y). The dot is triangulated from the left and right dot centres, with no line
/// pairing in it, so it says which pairing of the chain is true. A pairing agrees when its point
/// nearest to the dot is within `DOT_AGREE_MM` of the dot's depth.
#[derive(Default)]
struct DotCheck {
    /// (frame) chains with a candidate within `DOT_PX` of a dot.
    chains_near: usize,
    /// Of those, chains where exactly one pairing agrees with the dot.
    one_agrees: usize,
    /// Of those: the planes choose that pairing / another pairing / no pairing of the chain.
    planes_right: usize,
    planes_wrong: usize,
    planes_none: usize,
    /// Every chain near a dot: the pairing the planes choose has the dot's depth / does not / none fits.
    chosen_agree: usize,
    chosen_disagree: usize,
    chosen_none: usize,
    /// Depth of every pairing near a dot minus the dot's depth, mm.
    dz_all: Vec<f32>,
}

const DOT_PX: f32 = 6.0;
const DOT_AGREE_MM: f32 = 4.0;

impl DotCheck {
    fn add(&mut self, fl: &scancraft_laser::FrameLines, markers: &[scancraft_markers::stereo::Marker3D], planes: Option<&LaserPlaneSet>, tol: f32, frac_min: f32) {
        // Per left chain: (candidate index, depth difference to the dot) of the pairings near a dot.
        let mut near: BTreeMap<usize, Vec<(usize, f32)>> = BTreeMap::new();
        for m in markers.iter().filter(|m| m.epipolar_error.abs() < 1.0) {
            for (ci, c) in fl.candidates.iter().enumerate() {
                let nearest = c.pixels.iter().enumerate().map(|(k, &(u, v))| (k, (u - m.left.x).hypot(v - m.left.y))).min_by(|a, b| a.1.total_cmp(&b.1));
                if let Some((k, d)) = nearest {
                    if d < DOT_PX {
                        near.entry(c.left).or_default().push((ci, c.points[k].z - m.position.y));
                    }
                }
            }
        }
        for (_, list) in near {
            self.chains_near += 1;
            self.dz_all.extend(list.iter().map(|x| x.1));
            // The pairing the planes choose for the chain (any chain near a dot), against the dot.
            if let Some(set) = planes {
                let mut chosen: Option<(f32, f32)> = None;
                for &(ci, dz) in &list {
                    let c = &fl.candidates[ci];
                    let fam = if fl.left[c.left].slope > 0.0 { 1 } else { -1 };
                    if let Some((_, f, _)) = set.best_fit(fam, &c.points, tol) {
                        if f >= frac_min && chosen.is_none_or(|b| f > b.0) {
                            chosen = Some((f, dz));
                        }
                    }
                }
                match chosen {
                    Some((_, dz)) if dz.abs() < DOT_AGREE_MM => self.chosen_agree += 1,
                    Some(_) => self.chosen_disagree += 1,
                    None => self.chosen_none += 1,
                }
            }
            let agreeing: Vec<usize> = list.iter().filter(|x| x.1.abs() < DOT_AGREE_MM).map(|x| x.0).collect();
            if agreeing.len() != 1 {
                continue;
            }
            self.one_agrees += 1;
            // What the planes choose among the pairings of this chain.
            let chain = fl.candidates[agreeing[0]].left;
            let mut best: Option<(f32, usize)> = None;
            if let Some(set) = planes {
                for (ci, c) in fl.candidates.iter().enumerate().filter(|(_, c)| c.left == chain) {
                    let fam = if fl.left[c.left].slope > 0.0 { 1 } else { -1 };
                    if let Some((_, f, _)) = set.best_fit(fam, &c.points, tol) {
                        if f >= frac_min && best.is_none_or(|b| f > b.0) {
                            best = Some((f, ci));
                        }
                    }
                }
            }
            match best {
                Some((_, ci)) if ci == agreeing[0] => self.planes_right += 1,
                Some(_) => self.planes_wrong += 1,
                None => self.planes_none += 1,
            }
        }
    }

    fn print(&self) {
        println!("\ndot check (marker dots from stereo against the pairings of chains within {DOT_PX} px):");
        println!("  chains near a dot: {}; exactly one pairing within {DOT_AGREE_MM} mm of the dot's depth: {}", self.chains_near, self.one_agrees);
        println!("  of those, the planes in use choose that pairing: {}, another pairing: {}, none fits: {}", self.planes_right, self.planes_wrong, self.planes_none);
        println!("  every chain near a dot: the planes' pairing has the dot's depth (within {DOT_AGREE_MM} mm): {}, a different depth: {}, no plane fits: {}", self.chosen_agree, self.chosen_disagree, self.chosen_none);
        let mut v = self.dz_all.clone();
        v.sort_by(|a, b| a.total_cmp(b));
        if !v.is_empty() {
            println!("  depth of every pairing near a dot minus the dot's: 10th {:+.1}, median {:+.1}, 90th {:+.1} mm ({} pairings)", v[v.len() / 10], v[v.len() / 2], v[v.len() * 9 / 10], v.len());
        }
    }
}

/// Pairings with most of their points this close to the reference plane count as the desk.
const BAND_MM: f32 = 20.0;

fn ghost_check(frames: &[scancraft_laser::planes::FrameCandidates], reference: &scancraft_laser::reference::ReferencePlane, tol: f32) {
    use scancraft_laser::reference::{classify, Pairing};
    let classes = classify(frames, reference, tol);
    let mut dz = Vec::new();
    let mut rest = Vec::new();
    for (f, cls) in frames.iter().zip(&classes) {
        let mut kept = scancraft_laser::planes::FrameCandidates { candidates: Vec::new(), families: Vec::new() };
        for (i, c) in f.candidates.iter().enumerate() {
            let med = |c: &scancraft_laser::stereo::Candidate| {
                let mut z: Vec<f32> = c.points.iter().map(|p| p.z).collect();
                z.sort_by(|a, b| a.total_cmp(b));
                z[z.len() / 2]
            };
            if cls[i] == Pairing::Ghost && !c.points.is_empty() {
                // The on-plane pairing of the same chain.
                if let Some(j) = (0..f.candidates.len()).find(|&j| cls[j] == Pairing::OnReference && f.candidates[j].left == c.left && !f.candidates[j].points.is_empty()) {
                    dz.push((med(c) - med(&f.candidates[j])).abs());
                }
            }
            // Anything near the desk is removed (a wide band), so the desk itself cannot be found again.
            let near = c.points.iter().filter(|p| reference.distance(**p).abs() < BAND_MM).count() * 2 > c.points.len();
            if cls[i] != Pairing::OnReference && !near {
                kept.candidates.push(c.clone());
                kept.families.push(f.families[i]);
            }
        }
        rest.push(kept);
    }
    dz.sort_by(|a, b| a.total_cmp(b));
    if let Some(&m) = dz.get(dz.len() / 2) {
        println!(
            "ghost spacing: {} ghost pairings of desk chains; median depth difference to the on-desk pairing {m:.0} mm (10th percentile {:.0} mm)",
            dz.len(),
            dz[dz.len() / 10]
        );
    }
    // The search without the margin: the question is whether such a plane exists at all.
    let again = scancraft_laser::reference::search_reference_planes(&rest, tol).map(|s| s.best);
    println!("second search without the pairings on the reference plane (do the ghosts of both families share a plane?): {again:?}");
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
    if std::env::var_os("CAL_REF").is_some() {
        laser.calibration = scancraft_laser::planes::CalibrationParams::reference_aware();
    }
    // VALIDATE=1: the live stored-plane check / cache gate (off by default in the library).
    laser.validate_stored_planes = std::env::var_os("VALIDATE").is_some();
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
        let mut baseline_mm = 0.0f32;
        let cal_laser = LaserLineDepth::without_cache(pattern);
        let cal_main = std::fs::File::open(&args[1]).expect("recording");
        let cal_calibration = scancraft_driver_revopoint::offline::calibration_from_files(&calibration_files(cal_dir)).expect("calibration");
        scancraft_driver_revopoint::offline::decode_recording(&config, Arc::new(cal_calibration), cal_main, None::<std::fs::File>, |frame| {
            if let Some(fl) = cal_laser.candidates(&frame) {
                baseline_mm = fl.geometry.baseline_mm;
                if fl.candidates.len() >= 5 {
                    let families = fl.candidates.iter().map(|c| if fl.left[c.left].slope > 0.0 { 1 } else { -1 }).collect();
                    frames.push(scancraft_laser::planes::FrameCandidates { candidates: fl.candidates, families });
                }
            }
            true
        })
        .expect("replay");
        // As the app's online calibration: with the baseline (degenerate planes), pruned to fans.
        let cp = scancraft_laser::planes::CalibrationParams { baseline_mm, ..laser.calibration };
        let t = std::time::Instant::now();
        let set = match pattern {
            Pattern::Cross => LaserPlaneSet::calibrate(&frames, &cp).prune_to_fans(scancraft_laser::planes::FAN_MAX_OFFSET_MM, scancraft_laser::planes::FAN_MAX_TILT_DEG),
            Pattern::Single => LaserPlaneSet::calibrate_single(&frames, &cp),
        };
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
    // DOTS=1: depth check of the pairings against the triangulated marker dots (stereo, no laser).
    let mut dots = std::env::var_os("DOTS").map(|_| (scancraft_markers::tracker::MarkerTracker::new(scancraft_markers::tracker::MarkerTrackerConfig::default()), DotCheck::default()));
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
        if let Some((tracker, check)) = dots.as_mut() {
            // The planes the pipeline would use for this frame (stored, or what it calibrated so far).
            let used = laser.planes().cloned().or(planes.clone());
            if let (Some(fl), Some(markers)) = (laser.candidates(&frame), tracker.detect(&frame)) {
                check.add(&fl, &markers, used.as_ref(), laser.params.plane_tolerance_mm, laser.params.min_plane_fraction);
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
        let calibrating = laser.planes().is_none();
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
        let st = stage(s, calibrating);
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
    if let Some((_, check)) = &dots {
        check.print();
    }
    if want_reference {
        let tol = laser.params.plane_tolerance_mm;
        let t = std::time::Instant::now();
        let search = scancraft_laser::reference::search_reference_planes(&ref_frames, tol);
        let r = search.filter(|s| s.is_clear()).map(|s| s.best);
        println!("\nreference plane over {} laser frames ({:.2} s): {r:?}", ref_frames.len(), t.elapsed().as_secs_f32());
        if let Some(s) = search {
            println!("  best {:?}\n  runner-up {:?}\n  clear (best >= {}x runner-up in the weaker family): {}", s.best, s.runner_up, scancraft_laser::reference::CLEAR_MARGIN, s.is_clear());
        }
        if let (Some(s), Some(p)) = (search, laser.planes()) {
            // The headline "planes in use put N of M desk stretches on the desk" depends on which
            // plane is the desk: the same judgement against the best plane and against the runner-up.
            for (name, r) in [("best", Some(s.best)), ("runner-up", s.runner_up)] {
                if let Some(r) = r {
                    let a = scancraft_laser::reference::agreement(p, &ref_frames, &r, tol, laser.params.min_plane_fraction);
                    println!("  planes in use against the {name} plane (chains {:?}): {} right, {} wrong", r.chains, a.agree, a.contradict);
                }
            }
        }
        if let Some(p) = laser.planes() {
            println!("fit residuals of the planes in use (stretches matched to each plane over the laser frames):");
            let (mut pts, mut sq) = (0usize, 0f64);
            for r in scancraft_laser::reference::plane_fit_residuals(p, &ref_frames, tol, laser.params.min_plane_fraction) {
                println!("  plane {:2} family {:+}: {:4} stretches, {:6} points, rms {:.3} mm (points within 2x tol: {:.3} mm)", r.plane, r.family, r.stretches, r.points, r.rms_mm, r.kept_rms_mm);
                pts += r.points;
                sq += (r.rms_mm as f64).powi(2) * r.points as f64;
            }
            println!("  all planes: {pts} points, rms {:.3} mm", (sq / pts.max(1) as f64).sqrt());
        }
        if let Some(r) = r {
            ghost_check(&ref_frames, &r, tol);
        }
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
