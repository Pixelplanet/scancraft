//! Measurement for the short laser-line-piece rules of the marker detector (Cross Lines + Dark,
//! `docs/reports/2026-12-16-marker-line-pieces.md`): replays the raw laser pairs of a recorded pass
//! and prints, per frame and camera, what the detector finds under the OLD rules (none) and the
//! NEW rules in the chosen **mode** (`--mode off|reject|suspect`, default `reject` =
//! `MarkerTrackerConfig::cross_lines_dark`; `suspect` keeps what the rules distrust, flagged):
//!
//! - the laser line level the image gives (75th percentile of the line ridges) and the number of
//!   line pixels;
//! - the accepted markers under the new rules: peak, size (px and mm at 300 mm), roundness
//!   (minor/major), whether the ring round them is dark, and the suspect flag (suspect mode);
//! - the candidates each new rule rejected, with the rule (`line-level`, `line-arms`,
//!   `line-crossing`, `on-line`, and the old `old-crossing` filter) and their numbers, the ones
//!   the round-with-dark-ring rule kept that a rule would have dropped (`rescued`), and in suspect
//!   mode the candidates a rule distrusts and that were kept flagged (`suspect`);
//! - the old detections the new rules lost (matched within 2 px): a possible lost real marker.
//!
//! At the end: totals, the distribution of the line level over the frames (to choose the margins
//! from what the recording measures) and of the peaks of kept / rejected / lost candidates.
//!
//! `cargo run --release -p scancraft --example marker_line_pieces_replay -- <pass dir> [options]`
//!
//! Options (each overrides the Dark preset's value, so the margins can be tuned on a recording):
//!   `--frames N` first N frames; `--every K` every Kth frame; `--quiet` totals only;
//!   `--csv FILE` one row per candidate; `--mode off|reject|suspect` (default reject);
//!   `--on-line-margin G` (45), `--line-margin G` (50), `--ceiling G` (150), `--round-ratio R` (1.3;
//!   0 = no round rule), `--roundness R` (0.7), `--ring L` (0.4).
//!
//! Works on compressed and plain recordings (`raw.bin`); a pass of any scan mode can be measured
//! (the Dark rules are applied to it whatever it was captured with: this is a measurement).

use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;

use scancraft_markers::{compare_rules, LinePiecesMode, Marker2D, MarkerTrackerConfig};

fn arg_f32(args: &[String], name: &str) -> Option<f32> {
    args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).and_then(|v| v.parse().ok())
}

fn arg_str<'a>(args: &'a [String], name: &str) -> Option<&'a str> {
    args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).map(|s| s.as_str())
}

fn pct(v: &[f32], p: f32) -> f32 {
    if v.is_empty() {
        return f32::NAN;
    }
    let mut s = v.to_vec();
    s.sort_by(|a, b| a.total_cmp(b));
    s[((s.len() - 1) as f32 * p).round() as usize]
}

fn summary(label: &str, v: &[f32]) {
    println!("  {label}: n={} min {:.0} p10 {:.0} p50 {:.0} p90 {:.0} max {:.0}", v.len(), pct(v, 0.0), pct(v, 0.1), pct(v, 0.5), pct(v, 0.9), pct(v, 1.0));
}

#[derive(Default)]
struct Totals {
    frames: usize,
    old: usize,
    new: usize,
    lost: usize,
    rescued: usize,
    suspect: usize,
    rejected_by_rule: std::collections::BTreeMap<&'static str, usize>,
    suspect_by_rule: std::collections::BTreeMap<&'static str, usize>,
    line_levels: Vec<f32>,
    kept_peaks: Vec<f32>,
    rejected_peaks: Vec<f32>,
    lost_peaks: Vec<f32>,
    rescued_peaks: Vec<f32>,
    suspect_peaks: Vec<f32>,
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 2 || args[1].starts_with("--") {
        eprintln!("usage: marker_line_pieces_replay <pass dir> [--frames N] [--every K] [--quiet] [--csv FILE] [--mode off|reject|suspect] [--on-line-margin G] [--line-margin G] [--ceiling G] [--round-ratio R] [--roundness R] [--ring L]");
        std::process::exit(2);
    }
    let pass = PathBuf::from(&args[1]);
    let max_frames = arg_f32(&args, "--frames").map_or(usize::MAX, |v| v as usize);
    let every = arg_f32(&args, "--every").map_or(1, |v| (v as usize).max(1));
    let quiet = args.iter().any(|a| a == "--quiet");
    let mode = match arg_str(&args, "--mode") {
        Some(v) => LinePiecesMode::parse(v).unwrap_or_else(|| {
            eprintln!("unknown --mode {v:?}; expected off, reject or suspect");
            std::process::exit(2);
        }),
        None => LinePiecesMode::Reject,
    };
    let mut csv = args.iter().position(|a| a == "--csv").and_then(|i| args.get(i + 1)).map(|f| std::io::BufWriter::new(std::fs::File::create(f).expect("csv file")));
    if let Some(c) = csv.as_mut() {
        writeln!(c, "frame,side,verdict,rule,x,y,peak,contrast,major_px,minor_px,roundness,size_mm_at_300,ring_dark,line_level,suspect").unwrap();
    }

    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).expect("capture.json in the pass folder")).unwrap();
    let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).unwrap();
    let files: Vec<(String, Vec<u8>)> = names.iter().filter_map(|n| std::fs::read(pass.join("calibration").join(n)).ok().map(|b| (n.clone(), b))).collect();
    let config: scancraft_driver::ScanConfig = serde_json::from_value(rec["scan_config"].clone()).unwrap();
    let cal = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&files).unwrap());
    let recorded = rec["captures"][0]["settings"].get("marker_line_pieces").cloned();
    println!(
        "pass {}: {:?} / {:?} / {:?}; captured with the line-piece rules: {}",
        pass.display(),
        config.light,
        config.object,
        config.tracking,
        recorded.as_ref().map_or("no record (before the rules)".to_string(), |r| r.to_string())
    );

    let mut new_cfg = match mode {
        LinePiecesMode::Off => MarkerTrackerConfig::cross_lines_dark().without_line_pieces(),
        LinePiecesMode::Reject => MarkerTrackerConfig::cross_lines_dark(),
        LinePiecesMode::Suspect => MarkerTrackerConfig::cross_lines_dark_suspect(),
    };
    if let Some(v) = arg_f32(&args, "--on-line-margin") {
        new_cfg.raw_on_line_peak_margin = v;
    }
    if let Some(v) = arg_f32(&args, "--line-margin") {
        new_cfg.raw_line_peak_margin = v;
    }
    if let Some(v) = arg_f32(&args, "--ceiling") {
        new_cfg.raw_line_peak_ceiling = v;
    }
    if let Some(v) = arg_f32(&args, "--round-ratio") {
        new_cfg.raw_round_keep_ratio = v;
    }
    if let Some(v) = arg_f32(&args, "--roundness") {
        new_cfg.raw_round_keep_min_roundness = v;
    }
    if let Some(v) = arg_f32(&args, "--ring") {
        new_cfg.raw_round_keep_ring_level = v;
    }
    // The old rules: the same preset with the line-piece rules off (the detector as it was).
    let old_cfg = new_cfg.clone().without_line_pieces();
    println!("new rules: mode {} ({})", mode.name(), new_cfg.line_pieces_json());
    println!("old rules: none (the detector before the rules)");

    let main = std::fs::File::open(pass.join("raw.bin")).expect("raw.bin in the pass folder");
    let mut totals = Totals::default();
    let mut index = 0usize;
    scancraft_driver_revopoint::offline::decode_recording(&config, cal, std::io::BufReader::new(main), None::<std::fs::File>, |frame| {
        index += 1;
        if (index - 1) % every != 0 {
            return true;
        }
        if totals.frames >= max_frames {
            return false;
        }
        let Some(ir) = frame.ir.as_ref() else { return true };
        let Some(right) = ir.right.as_ref() else { return true };
        totals.frames += 1;
        let fx_px = ir.rig.as_ref().map_or(1000.0, |r| r.intrinsics.fx * ir.left.width as f32 / r.width.max(1) as f32);
        let mm = |m: &Marker2D| 2.0 * m.major.max(m.minor) * 300.0 / fx_px;
        for (side, img) in [("L", &ir.left), ("R", right)] {
            let raw = ir.rectified.then_some(false).unwrap_or(true);
            let cmp = compare_rules(img, &old_cfg.detector_for(img.width, raw), &new_cfg.detector_for(img.width, raw));
            let (old, new, trace) = (cmp.old, cmp.new, cmp.trace);
            totals.old += old.len();
            totals.new += new.len();
            if let Some(l) = trace.line_level {
                totals.line_levels.push(l);
            }
            let lost: Vec<&Marker2D> = cmp.lost.iter().collect();
            totals.lost += lost.len();
            for m in &new {
                totals.kept_peaks.push(m.peak);
            }
            for r in &trace.rejected {
                *totals.rejected_by_rule.entry(r.rule.name()).or_default() += 1;
                totals.rejected_peaks.push(r.marker.peak);
            }
            for r in &trace.rescued {
                totals.rescued += 1;
                totals.rescued_peaks.push(r.marker.peak);
            }
            for r in &trace.suspect {
                totals.suspect += 1;
                *totals.suspect_by_rule.entry(r.rule.name()).or_default() += 1;
                totals.suspect_peaks.push(r.marker.peak);
            }
            for m in &lost {
                totals.lost_peaks.push(m.peak);
            }
            if !quiet {
                println!(
                    "frame {} {side}: line level {} ({} line px) | old {} | new {} | rejected {} | rescued {} | suspect {} | old detections lost {}",
                    frame.frame_index,
                    trace.line_level.map_or("-".to_string(), |l| format!("{l:.0}")),
                    trace.line_pixels,
                    old.len(),
                    new.len(),
                    trace.rejected.len(),
                    trace.rescued.len(),
                    trace.suspect.len(),
                    lost.len()
                );
                for (i, m) in new.iter().enumerate() {
                    println!(
                        "    accepted  peak {:>3.0} contrast {:>3.0} size {:>4.1}x{:>4.1} px ({:.1} mm) roundness {:.2} ring {} at ({:.1}, {:.1}){}",
                        m.peak,
                        m.contrast,
                        2.0 * m.major,
                        2.0 * m.minor,
                        mm(m),
                        m.minor / m.major,
                        if trace.ring_dark.get(i).copied().unwrap_or(false) { "dark" } else { "NOT dark" },
                        m.x,
                        m.y,
                        if m.suspect { "  SUSPECT" } else { "" }
                    );
                }
                for r in &trace.rejected {
                    let m = &r.marker;
                    println!(
                        "    rejected  [{}{}] peak {:>3.0} contrast {:>3.0} size {:>4.1}x{:>4.1} px ({:.1} mm) roundness {:.2} at ({:.1}, {:.1})",
                        r.rule.name(),
                        if r.filled_pass { ", filled pass" } else { "" },
                        m.peak,
                        m.contrast,
                        2.0 * m.major,
                        2.0 * m.minor,
                        mm(m),
                        m.minor / m.major,
                        m.x,
                        m.y
                    );
                }
                for r in &trace.rescued {
                    let m = &r.marker;
                    println!("    rescued   [{} would reject] peak {:>3.0} size {:.1} mm roundness {:.2} at ({:.1}, {:.1})", r.rule.name(), m.peak, mm(m), m.minor / m.major, m.x, m.y);
                }
                for r in &trace.suspect {
                    let m = &r.marker;
                    println!(
                        "    suspect   [{} would reject, kept flagged] peak {:>3.0} size {:.1} mm roundness {:.2} at ({:.1}, {:.1})",
                        r.rule.name(),
                        m.peak,
                        mm(m),
                        m.minor / m.major,
                        m.x,
                        m.y
                    );
                }
                for m in &lost {
                    println!("    LOST      old detection peak {:>3.0} contrast {:>3.0} size {:.1} mm roundness {:.2} at ({:.1}, {:.1})", m.peak, m.contrast, mm(m), m.minor / m.major, m.x, m.y);
                }
            }
            if let Some(c) = csv.as_mut() {
                let row = |c: &mut std::io::BufWriter<std::fs::File>, verdict: &str, rule: &str, m: &Marker2D, ring: Option<bool>| {
                    writeln!(
                        c,
                        "{},{side},{verdict},{rule},{:.2},{:.2},{:.0},{:.1},{:.2},{:.2},{:.3},{:.2},{},{},{}",
                        frame.frame_index,
                        m.x,
                        m.y,
                        m.peak,
                        m.contrast,
                        m.major,
                        m.minor,
                        m.minor / m.major,
                        mm(m),
                        ring.map_or(String::new(), |r| r.to_string()),
                        trace.line_level.map_or(String::new(), |l| format!("{l:.0}")),
                        m.suspect
                    )
                    .unwrap();
                };
                for (i, m) in new.iter().enumerate() {
                    row(c, "accepted", "", m, trace.ring_dark.get(i).copied());
                }
                for r in &trace.rejected {
                    row(c, "rejected", r.rule.name(), &r.marker, None);
                }
                for r in &trace.rescued {
                    row(c, "rescued", r.rule.name(), &r.marker, None);
                }
                for r in &trace.suspect {
                    row(c, "suspect", r.rule.name(), &r.marker, None);
                }
                for m in &lost {
                    row(c, "lost", "", m, None);
                }
            }
        }
        true
    })
    .unwrap();

    println!("\n== {} frames ==", totals.frames);
    println!(
        "detections per camera image: old rules {} | new rules (mode {}) {} | rejected by a rule: {:?} | kept by the round rule {} | kept flagged suspect: {} {:?} | old detections lost {}",
        totals.old,
        mode.name(),
        totals.new,
        totals.rejected_by_rule,
        totals.rescued,
        totals.suspect,
        totals.suspect_by_rule,
        totals.lost
    );
    summary("laser line level per image", &totals.line_levels);
    summary("peak of accepted markers (new rules)", &totals.kept_peaks);
    summary("peak of rejected candidates", &totals.rejected_peaks);
    summary("peak of candidates kept by the round rule", &totals.rescued_peaks);
    summary("peak of candidates kept flagged suspect", &totals.suspect_peaks);
    summary("peak of old detections the new rules lost", &totals.lost_peaks);
    println!("  a lost detection is a false piece or a real marker: check the LOST lines of a frame where you know the markers (--csv for all).");
    if mode == LinePiecesMode::Suspect {
        println!("  suspect mode keeps every old detection (none lost) and flags what the rules distrust; map growth is checked with marker_map_replay --mode suspect.");
    }
}
