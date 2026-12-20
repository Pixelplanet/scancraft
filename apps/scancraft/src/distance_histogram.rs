use egui::{pos2, Align2, Rect, Response, Sense, Ui};
use scancraft_ui::Tokens;

const BINS: usize = 32;
pub(crate) const LABELS: [&str; 5] = ["Too near", "Excellent", "Good", "Far", "Too far"];

/// Width of the slim histogram beside the Camera View image.
pub(crate) const WIDTH: f32 = 56.0;

#[derive(Debug)]
pub(crate) struct DistanceHistogram {
    edges: [f32; 6],
    bins: [usize; BINS],
    near: usize,
    far: usize,
    valid: usize,
}

/// Loss of stereo matches is not evidence that the object moved back.
/// Retain the last decision only while there are too few samples to vote.
#[derive(Default)]
pub(crate) struct NearHold(pub(crate) bool);

impl NearHold {
    pub(crate) fn eligible(config: &scancraft_driver::ScanConfig) -> bool {
        use scancraft_driver::{LightSource, TrackingMode};
        config.light == LightSource::HybridHd
            && matches!(config.tracking, TrackingMode::Color | TrackingMode::Feature)
            && config.turntable_mode.is_turntable()
    }

    pub(crate) fn update(&mut self, samples: &[f32], min: f32, max: f32) -> bool {
        // The user can set a tighter depth window. A foreground straddling
        // that window may still have usable geometry. Only block clearly
        // inside Hybrid's physical near limit, allowing for coarse stereo noise.
        let near = min.min(200.0) - 10.0;
        if let Some(h) = DistanceHistogram::new(samples, (near, max)) {
            if h.valid >= 20 {
                // Enter at 75 % near, release below 60 %: a share that wavers around one
                // threshold as the part turns (or with stereo noise) does not switch fusion on
                // and off frame by frame. 50 % still releases at once.
                self.0 = if self.0 { h.near * 5 >= h.valid * 3 } else { h.foreground_too_near() };
            }
        }
        self.0
    }
}

fn band_edges(min: f32, max: f32) -> [f32; 6] {
    if (min, max) == (200.0, 600.0) {
        return [200.0, 250.0, 350.0, 400.0, 500.0, 600.0];
    }
    [0.0, 0.16, 0.40, 0.60, 0.84, 1.0].map(|fraction| min + (max - min) * fraction)
}

impl DistanceHistogram {
    pub(crate) fn new(samples: &[f32], (min, max): (f32, f32)) -> Option<Self> {
        if !min.is_finite() || !max.is_finite() || max <= min {
            return None;
        }
        let mut hist = Self {
            edges: band_edges(min, max),
            bins: [0; BINS],
            near: 0,
            far: 0,
            valid: 0,
        };
        for &mm in samples.iter().filter(|&&mm| mm.is_finite() && mm > 0.0) {
            hist.valid += 1;
            if mm < min {
                hist.near += 1;
            } else if mm > max {
                hist.far += 1;
            } else {
                let bin = ((mm - min) / (max - min) * BINS as f32) as usize;
                hist.bins[bin.min(BINS - 1)] += 1;
            }
        }
        Some(hist)
    }

    /// Many independent samples must agree before withholding geometry.
    /// A sparse return or a part straddling the near limit is inconclusive.
    pub(crate) fn foreground_too_near(&self) -> bool {
        self.valid >= 20 && self.near * 4 >= self.valid * 3
    }

    pub(crate) fn has_samples(&self) -> bool {
        self.valid > 0
    }

    fn share(&self, count: usize) -> f32 {
        count as f32 / self.valid.max(1) as f32
    }
}

/// The slim vertical histogram's width beside a Camera View image (window sizes where the settings
/// sit right of it), and the widths for the Capture Focus column and the narrow window.
pub(crate) const FOCUS_WIDTH: f32 = 60.0;
pub(crate) const NARROW_WIDTH: f32 = 52.0;

/// Width of the mm tick column at the left of the bars.
const TICK_W: f32 = 22.0;
/// Height of the two readouts (shares too near / too far) above and below the bars.
const HEAD_H: f32 = 16.0;
/// The band the scanner works best in; it gets the subtle highlight.
const BEST_BAND: usize = 1;

impl DistanceHistogram {
    /// The hover text: every band with its range in mm, and the shares outside the window.
    pub(crate) fn tooltip(&self) -> String {
        if self.valid == 0 {
            return "No valid distance samples".to_string();
        }
        let percent = |count: usize| {
            let p = self.share(count) * 100.0;
            if count > 0 && p < 1.0 { "<1%".to_string() } else { format!("{p:.0}%") }
        };
        let mut lines = vec![
            "Distance to the surface (mm), nearest at the top".to_string(),
            format!("↑ Nearer than {:.0} mm: {} of the samples", self.edges[0], percent(self.near)),
        ];
        for (band, edges) in self.edges.windows(2).enumerate() {
            lines.push(format!("{} {:.0}–{:.0} mm", LABELS[band], edges[0], edges[1]));
        }
        lines.push(format!("↓ Farther than {:.0} mm: {} of the samples", self.edges[5], percent(self.far)));
        lines.join("\n")
    }

    /// The two readouts: the share nearer than the window (top) and farther (bottom), as drawn.
    pub(crate) fn readouts(&self) -> Option<[String; 2]> {
        if !self.has_samples() {
            return None;
        }
        let text = |arrow: &str, count: usize| {
            let p = self.share(count) * 100.0;
            if count > 0 && p < 1.0 { format!("{arrow} <1%") } else { format!("{arrow} {p:.0}%") }
        };
        Some([text("↑", self.near), text("↓", self.far)])
    }
}

/// Draws the slim histogram in `rect` (52-60 pt wide, as high as the camera it belongs to): mm
/// ticks at the left, five tinted distance bands with the 32 bins across them, the share too near
/// above and too far below. The band names are in the tooltip.
pub(crate) fn show(ui: &mut Ui, rect: Rect, hist: &DistanceHistogram) -> Response {
    let t = Tokens::get();
    let painter = ui.painter_at(rect);
    let response = ui.interact(rect, ui.id().with("distance_histogram"), Sense::hover());
    let font = egui::FontId::proportional(10.0);
    let compact = rect.width() < NARROW_WIDTH;
    let chart = if compact { rect } else { Rect::from_min_max(pos2(rect.left() + TICK_W, rect.top() + HEAD_H), pos2(rect.right() - 2.0, rect.bottom() - HEAD_H)) };
    let min = hist.edges[0];
    let span = hist.edges[5] - min;
    let y = |mm| chart.top() + (mm - min) / span * chart.height();
    let colors = [t.warning, t.form_success, t.form_success, t.text_dim, t.warning];
    let peak = hist.bins.iter().copied().max().unwrap_or(0).max(1) as f32;
    if !compact {
        match hist.readouts() {
            Some([near, far]) => {
                for (text, count, at, align) in [(near, hist.near, rect.top() + HEAD_H * 0.5, Align2::CENTER_CENTER), (far, hist.far, rect.bottom() - HEAD_H * 0.5, Align2::CENTER_CENTER)] {
                    painter.text(pos2(chart.center().x, at), align, text, font.clone(), if count > 0 { t.warning } else { t.text_dim });
                }
            }
            None => {
                painter.text(pos2(chart.center().x, rect.top() + HEAD_H * 0.5), Align2::CENTER_CENTER, "mm", font.clone(), t.text_dim);
            }
        }
    }
    for (band, edges) in hist.edges.windows(2).enumerate() {
        let band_rect = Rect::from_min_max(pos2(chart.left(), y(edges[0])), pos2(chart.right(), y(edges[1])));
        let strength = if band == BEST_BAND { 0.26 } else { 0.12 };
        painter.rect_filled(band_rect, 0.0, colors[band].gamma_multiply(strength));
        if band == BEST_BAND {
            painter.rect_filled(Rect::from_min_size(band_rect.min, egui::vec2(2.0, band_rect.height())), 0.0, colors[band]);
        }
    }
    let bin_h = chart.height() / BINS as f32;
    for (bin, &count) in hist.bins.iter().enumerate().filter(|(_, count)| **count != 0) {
        let top = chart.top() + bin as f32 * bin_h;
        let width = chart.width() * count as f32 / peak;
        painter.rect_filled(Rect::from_min_size(pos2(chart.left(), top), egui::vec2(width, bin_h)), 0.0, t.text_dim.gamma_multiply(0.55));
    }
    if compact { return response.on_hover_text(hist.tooltip()); }
    for &edge in &hist.edges {
        painter.text(pos2(chart.left() - 3.0, y(edge)), Align2::RIGHT_CENTER, format!("{edge:.0}"), font.clone(), t.text_dim);
    }
    response.on_hover_text(hist.tooltip())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_near_share_wavering_around_the_entry_threshold_does_not_flicker() {
        // Near shares of 74-78 % (a box turning close to the scanner): one hold, kept.
        let frame = |near: usize| [vec![160.; near], vec![350.; 100 - near]].concat();
        let mut hold = NearHold::default();
        let states: Vec<bool> = [74, 77, 73, 78, 72, 76, 65].into_iter().map(|n| hold.update(&frame(n), 200., 600.)).collect();
        assert_eq!(states, [false, true, true, true, true, true, true]);
        // Below 60 % it releases, and 74 % does not take it back.
        assert!(!hold.update(&frame(59), 200., 600.));
        assert!(!hold.update(&frame(74), 200., 600.));
    }

    #[test]
    fn half_near_releases_hold() {
        let mut hold = NearHold(true);
        assert!(!hold.update(&[[160.; 50], [350.; 50]].concat(), 200., 600.));
    }

    #[test]
    fn sparse_range_updates_cannot_restart_background_fusion() {
        let mut hold = NearHold::default();
        assert!(!hold.update(&[240.; 160], 250., 500.));
        assert!(!hold.update(&[198.; 160], 200., 600.));
        for (samples, expected) in [(vec![160.; 100],true), (vec![], true), (vec![350.; 5],true), (vec![280.; 50],false)] {
            assert_eq!(hold.update(&samples, 200., 600.), expected);
        }
    }

    #[test]
    fn distance_bands_follow_the_scanning_window() {
        assert_eq!(
            band_edges(250.0, 500.0),
            [250.0, 290.0, 350.0, 400.0, 460.0, 500.0]
        );
        assert_eq!(
            band_edges(200.0, 600.0),
            [200.0, 250.0, 350.0, 400.0, 500.0, 600.0]
        );
        assert_eq!(
            band_edges(100.0, 200.0),
            [100.0, 116.0, 140.0, 160.0, 184.0, 200.0]
        );
    }

    #[test]
    fn distance_bins_keep_outside_samples_in_the_denominator() {
        let histogram = |samples: &[f32]| DistanceHistogram::new(samples, (250.0, 500.0)).unwrap();
        let near = histogram(&[210.0, 220.0]);
        assert_eq!(near.share(near.near), 1.0);
        assert_eq!(near.bins.iter().sum::<usize>(), 0);
        let inside = histogram(&[250.0, 375.0, 500.0]);
        assert_eq!((inside.near, inside.far), (0, 0));
        assert_eq!(
            (inside.bins[0], inside.bins[16], inside.bins[BINS - 1]),
            (1, 1, 1)
        );
        let split = histogram(&[220.0, 300.0, 480.0, 550.0, 0.0, f32::NAN]);
        assert_eq!(split.valid, 4);
        assert_eq!(
            (split.share(split.near), split.share(split.far)),
            (0.25, 0.25)
        );
        assert_eq!(split.bins.iter().sum::<usize>(), 2);
    }
}
