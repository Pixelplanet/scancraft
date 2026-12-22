//! Suspect mode on the pinned rules-off scenes, and the pin itself.
//!
//! The scene and setting code below is a byte-for-byte copy of `line_pieces_off_pinned.rs` (kept
//! in sync by hand; the pinned file itself must not change), so the suspect-mode test at the
//! bottom always runs on exactly the scenes that pin the rules-off detector. The copied pin test
//! runs here too, next to the original.
//!
//! Suspect mode (open-issues 3.6): with the Dark rules on but `suspect_line_pieces` set, the
//! detector keeps what the rules distrust, flagged `Marker2D::suspect`. The test asserts the
//! detections are bit for bit those of the rules off, apart from the flag, and that reject mode
//! drops exactly the flagged ones, in the same order.
//!
//! The original header of the copied file:
//!
//! The detector with the line-piece rules off is the detector as it was before them.
//!
//! General / Reflective / Outdoor / Single Line / Parallel Lines run with the rules off
//! (`MarkerTrackerConfig::default()` / `single_line()`); only Cross Lines + Dark turns them on.
//! This test pins the detections of synthetic laser scenes (crossing line families, rim pieces,
//! glue lumps, arcs, stickers crossed and not, a 58-peak sticker next to 64-peak lines, a dim
//! blurred Single Line sticker) under the two detector settings those presets give a raw pair.
//! The fixture `tests/fixtures/line_pieces_off_detections.txt` was written by the detector of
//! commit 99cef95 (before the rules existed) with `WRITE_LINE_PIECES_FIXTURE=1` on that commit;
//! the test compares today's output with it, number for number.
//!
//! Regenerating it from today's code defeats the point: only do it after the old behaviour has
//! changed on purpose, and say so in the commit.

use scancraft_core::RgbImage;
use scancraft_markers::{detect_markers, DetectorConfig};
use std::fmt::Write;

fn blank(w: u32, h: u32, v: u8) -> RgbImage {
    RgbImage { width: w, height: h, channels: 1, data: vec![v; (w * h) as usize] }
}

fn ellipse(img: &mut RgbImage, cx: f32, cy: f32, a: f32, b: f32, angle: f32, level: f32) {
    let (w, h) = (img.width as i32, img.height as i32);
    let r = a.max(b).ceil() as i32 + 2;
    let (s, c) = angle.sin_cos();
    for y in (cy as i32 - r)..=(cy as i32 + r) {
        for x in (cx as i32 - r)..=(cx as i32 + r) {
            if x < 0 || y < 0 || x >= w || y >= h {
                continue;
            }
            let mut cover = 0.0;
            for sy in 0..4 {
                for sx in 0..4 {
                    let px = x as f32 + (sx as f32 + 0.5) / 4.0 - 0.5 - cx;
                    let py = y as f32 + (sy as f32 + 0.5) / 4.0 - 0.5 - cy;
                    let (u, v) = (c * px + s * py, -s * px + c * py);
                    if (u / a).powi(2) + (v / b).powi(2) <= 1.0 {
                        cover += 1.0 / 16.0;
                    }
                }
            }
            let i = (y * w + x) as usize;
            let base = img.data[i] as f32;
            img.data[i] = (base + cover * (level - base)).round().clamp(0.0, 255.0) as u8;
        }
    }
}

fn ellipse_max(img: &mut RgbImage, cx: f32, cy: f32, a: f32, b: f32, angle: f32, level: f32) {
    let mut tmp = blank(img.width, img.height, 16);
    ellipse(&mut tmp, cx, cy, a, b, angle, level);
    for (d, &s) in img.data.iter_mut().zip(&tmp.data) {
        *d = (*d).max(s);
    }
}

fn segment(img: &mut RgbImage, x0: f32, y0: f32, x1: f32, y1: f32, sigma: f32, peak: f32) {
    let (w, h) = (img.width as i32, img.height as i32);
    let (dx, dy) = (x1 - x0, y1 - y0);
    let len2 = dx * dx + dy * dy;
    let pad = (sigma * 3.5).ceil() as i32 + 1;
    let (min_x, max_x) = ((x0.min(x1).floor() as i32 - pad).max(0), (x0.max(x1).ceil() as i32 + pad).min(w - 1));
    let (min_y, max_y) = ((y0.min(y1).floor() as i32 - pad).max(0), (y0.max(y1).ceil() as i32 + pad).min(h - 1));
    let inv2s2 = 1.0 / (2.0 * sigma * sigma);
    for y in min_y..=max_y {
        for x in min_x..=max_x {
            let t = (((x as f32 - x0) * dx + (y as f32 - y0) * dy) / len2).clamp(0.0, 1.0);
            let (px, py) = (x0 + t * dx, y0 + t * dy);
            let d2 = (x as f32 - px).powi(2) + (y as f32 - py).powi(2);
            let i = (y * w + x) as usize;
            let val = 16.0 + (peak - 16.0) * (-d2 * inv2s2).exp();
            img.data[i] = (img.data[i] as f32).max(val).round().clamp(0.0, 255.0) as u8;
        }
    }
}

fn line(img: &mut RgbImage, x: f32, y: f32, angle: f32, sigma: f32, peak: f32) {
    let diag = (img.width as f32).hypot(img.height as f32);
    let (s, c) = angle.sin_cos();
    segment(img, x - diag * c, y - diag * s, x + diag * c, y + diag * s, sigma, peak);
}

fn arc(img: &mut RgbImage, cx: f32, cy: f32, radius: f32, a0: f32, a1: f32, sigma: f32, peak: f32) {
    let steps = ((radius * (a1 - a0).abs()) as usize).max(16);
    for k in 0..steps {
        let t0 = a0 + (a1 - a0) * (k as f32 / steps as f32);
        let t1 = a0 + (a1 - a0) * ((k + 1) as f32 / steps as f32);
        segment(img, cx + radius * t0.cos(), cy + radius * t0.sin(), cx + radius * t1.cos(), cy + radius * t1.sin(), sigma, peak);
    }
}

fn families(img: &mut RgbImage, peak_a: f32, peak_b: f32) {
    let h = img.height as f32;
    for k in 0..10 {
        let x = 80.0 + k as f32 * 125.0;
        line(img, x, h * 0.5, 1.15, 1.4, peak_a);
        line(img, x + 45.0, h * 0.5, std::f32::consts::PI - 1.15, 1.4, peak_b);
    }
}

/// A sticker with a dark surround, optionally crossed by a line (`(offset, peak)`).
fn sticker(img: &mut RgbImage, x: f32, y: f32, a: f32, b: f32, ang: f32, peak: f32, cross: Option<(f32, f32)>) {
    ellipse(img, x, y, a + 10.0, b + 10.0, ang, 16.0);
    ellipse(img, x, y, a, b, ang, peak);
    if let Some((off, lp)) = cross {
        line(img, x + off, y, 1.15, 1.4, lp);
    }
}

fn scenes() -> Vec<(&'static str, RgbImage)> {
    let mut out = Vec::new();

    let mut s = blank(1280, 1024, 16);
    families(&mut s, 85.0, 92.0);
    for &(x, y, a, b, peak) in &[(220.0f32, 300.0f32, 5.5f32, 4.8f32, 60.0f32), (460.0, 315.0, 7.0, 5.5, 82.0), (710.0, 330.0, 8.5, 6.0, 98.0), (960.0, 345.0, 9.0, 7.0, 110.0)] {
        line(&mut s, x, y, 1.15, 1.4, peak.min(95.0));
        ellipse_max(&mut s, x, y, a, b, 0.1, peak);
    }
    segment(&mut s, 350.0, 520.0, 390.0, 680.0, 1.4, 88.0);
    ellipse_max(&mut s, 390.0, 680.0, 7.5, 5.5, 0.3, 96.0);
    out.push(("rim_pieces", s));

    let mut s = blank(1280, 1024, 16);
    families(&mut s, 88.0, 94.0);
    segment(&mut s, 540.0, 200.0, 540.0, 465.0, 1.4, 92.0);
    segment(&mut s, 540.0, 535.0, 540.0, 820.0, 1.4, 92.0);
    ellipse_max(&mut s, 554.0, 500.0, 14.0, 6.5, 1.5, 96.0);
    ellipse_max(&mut s, 820.0, 440.0, 12.0, 6.0, 1.2, 108.0);
    out.push(("glue_lumps", s));

    let mut s = blank(1280, 1024, 16);
    families(&mut s, 84.0, 90.0);
    arc(&mut s, 420.0, 480.0, 45.0, -1.2, 1.2, 1.6, 86.0);
    ellipse_max(&mut s, 465.0, 480.0, 8.0, 5.5, 1.57, 98.0);
    arc(&mut s, 850.0, 600.0, 28.0, -0.45, 0.45, 3.2, 92.0);
    out.push(("curved_arcs", s));

    let mut s = blank(1280, 1024, 16);
    families(&mut s, 82.0, 94.0);
    line(&mut s, 300.0, 240.0, 1.15, 1.4, 86.0);
    ellipse_max(&mut s, 300.0, 240.0, 6.0, 5.0, 0.0, 68.0);
    ellipse_max(&mut s, 450.0, 720.0, 13.0, 6.5, 1.3, 102.0);
    for &(x, y, a, b, ang, peak, cross) in &[
        (180.4f32, 180.6f32, 15.0f32, 15.0f32, 0.0f32, 255.0f32, None),
        (380.3, 160.7, 7.5, 7.5, 0.0, 165.0, None),
        (540.6, 420.2, 15.0, 14.0, 0.2, 185.0, Some((0.0, 98.0))),
        (720.2, 460.8, 7.5, 7.5, 0.0, 162.0, Some((0.0, 105.0))),
        (920.5, 480.4, 15.0, 13.5, -0.3, 240.0, Some((4.0, 100.0))),
        (24.3, 520.6, 14.0, 14.0, 0.0, 195.0, None),
        (640.7, 1004.2, 7.5, 7.5, 0.0, 175.0, None),
        (1080.4, 240.3, 15.0, 7.5, 0.4, 180.0, None),
        (1140.6, 820.2, 7.5, 3.75, 0.9, 170.0, None),
        (220.4, 840.7, 20.0, 5.0, 0.25, 185.0, None),
    ] {
        sticker(&mut s, x, y, a, b, ang, peak, cross);
    }
    out.push(("mixed_stickers", s));

    let mut s = blank(1280, 1024, 16);
    families(&mut s, 250.0, 245.0);
    line(&mut s, 300.0, 400.0, 1.15, 1.4, 250.0);
    ellipse_max(&mut s, 300.0, 400.0, 8.0, 6.0, 0.2, 95.0);
    sticker(&mut s, 640.3, 300.4, 12.0, 12.0, 0.0, 162.0, None);
    sticker(&mut s, 900.5, 600.2, 15.0, 14.0, 0.1, 250.0, Some((1.5, 250.0)));
    out.push(("saturated_lines", s));

    // A General-preset-like image: lines at 64 and stickers dimmer than the Dark ones, one of
    // them (58) close to the line level.
    let mut s = blank(1280, 1024, 16);
    families(&mut s, 64.0, 64.0);
    sticker(&mut s, 300.3, 250.4, 7.5, 7.5, 0.0, 58.0, None);
    sticker(&mut s, 640.2, 500.6, 7.5, 7.5, 0.0, 58.0, Some((0.0, 64.0)));
    sticker(&mut s, 900.6, 700.1, 10.0, 9.0, 0.3, 120.0, None);
    sticker(&mut s, 1100.4, 300.2, 5.0, 5.0, 0.0, 140.0, Some((0.0, 64.0)));
    line(&mut s, 520.0, 800.0, 1.15, 1.4, 64.0);
    ellipse_max(&mut s, 520.0, 800.0, 7.0, 5.5, 0.1, 78.0);
    out.push(("general_like", s));

    // Single Line: one family, dim blurred stickers.
    let mut s = blank(1280, 1024, 16);
    for k in 0..12 {
        line(&mut s, 60.0 + k as f32 * 100.0, 512.0, 1.15, 1.4, 60.0);
    }
    sticker(&mut s, 400.2, 300.7, 8.0, 8.0, 0.0, 46.0, None);
    sticker(&mut s, 700.5, 600.3, 8.0, 8.0, 0.0, 44.0, Some((0.0, 60.0)));
    sticker(&mut s, 950.1, 250.9, 6.0, 5.0, 0.2, 52.0, None);
    out.push(("single_line_like", s));
    out
}

/// The two detector settings a raw laser pair gets with the rules off.
fn configs() -> Vec<(&'static str, DetectorConfig)> {
    let raw = DetectorConfig {
        min_peak: 25,
        min_contrast: 15.0,
        background_radius: 40,
        min_area: 24,
        max_area: 12000,
        max_elongation: 5.0,
        max_bright_ring: 0.1,
        suppress_lines_px: 3,
        ..DetectorConfig::default()
    };
    vec![("cross_general", raw.clone()), ("single_line", DetectorConfig { smooth_px: 2, min_contrast: 10.0, ..raw })]
}

fn dump() -> String {
    let mut out = String::new();
    for (cname, cfg) in configs() {
        for (sname, img) in scenes() {
            let mut found = detect_markers(&img, &cfg);
            found.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
            writeln!(out, "{cname} {sname} {}", found.len()).unwrap();
            for m in found {
                writeln!(out, "  {:.3} {:.3} area {:.0} axes {:.3} {:.3} peak {:.0} contrast {:.2}", m.x, m.y, m.area, m.major, m.minor, m.peak, m.contrast).unwrap();
            }
        }
    }
    out
}

#[test]
fn rules_off_detections_equal_those_of_the_detector_before_the_rules() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/line_pieces_off_detections.txt");
    let now = dump();
    if std::env::var("WRITE_LINE_PIECES_FIXTURE").is_ok() {
        std::fs::write(&path, &now).unwrap();
        return;
    }
    let pinned = std::fs::read_to_string(&path).expect("fixture written by the detector of commit 99cef95");
    assert_eq!(now.replace("\r\n", "\n"), pinned.replace("\r\n", "\n"), "the detector with the rules off no longer matches the pre-change detector");
}

/// The Dark preset's line-piece rules on top of a pinned rules-off setting, in suspect mode.
fn suspect_cfg(off: &DetectorConfig) -> DetectorConfig {
    DetectorConfig {
        reject_line_pieces: true,
        suspect_line_pieces: true,
        on_line_peak_margin: 45.0,
        line_peak_margin: 50.0,
        line_peak_ceiling: 150.0,
        round_keep_ratio: 1.3,
        ..off.clone()
    }
}

#[test]
fn suspect_mode_is_bit_identical_to_the_rules_off_on_every_pinned_scene() {
    let mut flagged_total = 0;
    for (cname, off_cfg) in configs() {
        for (sname, img) in scenes() {
            let off = detect_markers(&img, &off_cfg);
            let suspect = detect_markers(&img, &suspect_cfg(&off_cfg));
            let reject = detect_markers(&img, &DetectorConfig { suspect_line_pieces: false, ..suspect_cfg(&off_cfg) });
            assert_eq!(suspect.len(), off.len(), "{cname}/{sname}: rules off {} detections vs suspect {}", off.len(), suspect.len());
            let mut flagged = 0;
            for (o, s) in off.iter().zip(&suspect) {
                for (field, a, b) in [
                    ("x", o.x.to_bits(), s.x.to_bits()),
                    ("y", o.y.to_bits(), s.y.to_bits()),
                    ("area", o.area.to_bits(), s.area.to_bits()),
                    ("major", o.major.to_bits(), s.major.to_bits()),
                    ("minor", o.minor.to_bits(), s.minor.to_bits()),
                    ("peak", o.peak.to_bits(), s.peak.to_bits()),
                    ("contrast", o.contrast.to_bits(), s.contrast.to_bits()),
                ] {
                    assert_eq!(a, b, "{cname}/{sname}: {field} differs: {o:?} vs {s:?}");
                }
                flagged += usize::from(s.suspect);
            }
            // Reject mode drops exactly what the rules distrust, in the same order.
            let expected: Vec<scancraft_markers::detect::Marker2D> =
                off.iter().zip(&suspect).filter(|(_, s)| !s.suspect).map(|(o, _)| *o).collect();
            assert_eq!(reject, expected, "{cname}/{sname}: reject mode does not drop exactly the flagged ones");
            flagged_total += flagged;
            eprintln!("{cname}/{sname}: {} detections, {flagged} suspect, reject keeps {}", off.len(), reject.len());
        }
    }
    assert!(flagged_total > 0, "the pinned scenes distrust candidates under the Dark rules");
}
