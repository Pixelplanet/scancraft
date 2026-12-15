use egui::{pos2, Align2, Rect, Response, Sense, Ui};
use scancraft_ui::Tokens;

const BINS: usize = 32;
const LABELS: [&str; 5] = ["Too near", "Excellent", "Good", "Far", "Too far"];

pub(crate) const WIDTH: f32 = 120.0;

#[derive(Debug)]
pub(crate) struct DistanceHistogram {
    edges: [f32; 6],
    bins: [usize; BINS],
    near: usize,
    far: usize,
    valid: usize,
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

    pub(crate) fn has_samples(&self) -> bool {
        self.valid > 0
    }

    fn share(&self, count: usize) -> f32 {
        count as f32 / self.valid.max(1) as f32
    }
}

pub(crate) fn show(ui: &mut Ui, rect: Rect, hist: &DistanceHistogram) -> Response {
    let t = Tokens::get();
    let painter = ui.painter_at(rect);
    let response = ui.interact(rect, ui.id().with("distance_histogram"), Sense::hover());
    let font = egui::FontId::proportional(10.0);
    let text_left = rect.left() + 3.0;
    let label_right = rect.right() - 3.0;
    let chart = Rect::from_min_max(
        pos2(rect.left() + 28.0, rect.top() + 21.0),
        pos2(rect.right() - 3.0, rect.bottom() - 21.0),
    );
    let min = hist.edges[0];
    let span = hist.edges[5] - min;
    let y = |mm| chart.top() + (mm - min) / span * chart.height();
    let colors = [
        t.warning,
        t.form_success,
        t.form_success,
        t.text_dim,
        t.warning,
    ];
    let peak = hist.bins.iter().copied().max().unwrap_or(0).max(1) as f32;
    painter.text(
        pos2(text_left, rect.top() + 7.0),
        Align2::LEFT_CENTER,
        "mm",
        font.clone(),
        t.text_dim,
    );
    if hist.has_samples() {
        for (count, label, y) in [
            (hist.near, LABELS[0], rect.top() + 7.0),
            (hist.far, LABELS[4], rect.bottom() - 7.0),
        ] {
            let percent = hist.share(count) * 100.0;
            let value = if count > 0 && percent < 1.0 {
                format!("{label} <1%")
            } else {
                format!("{label} {percent:.0}%")
            };
            painter.text(
                pos2(label_right, y),
                Align2::RIGHT_CENTER,
                value,
                font.clone(),
                if count > 0 { t.warning } else { t.text_dim },
            );
        }
    } else {
        painter.text(
            pos2(label_right, rect.top() + 7.0),
            Align2::RIGHT_CENTER,
            "No depth samples",
            font.clone(),
            t.text_dim,
        );
    }
    for (band, edges) in hist.edges.windows(2).enumerate() {
        let band_rect = Rect::from_min_max(
            pos2(chart.left(), y(edges[0])),
            pos2(chart.right(), y(edges[1])),
        );
        painter.rect_filled(band_rect, 0.0, colors[band].gamma_multiply(0.13));
    }
    let bin_h = chart.height() / BINS as f32;
    for (bin, &count) in hist
        .bins
        .iter()
        .enumerate()
        .filter(|(_, count)| **count != 0)
    {
        let top = chart.top() + bin as f32 * bin_h;
        let width = chart.width() * count as f32 / peak;
        painter.rect_filled(
            Rect::from_min_size(pos2(chart.left(), top), egui::vec2(width, bin_h)),
            0.0,
            t.text_dim.gamma_multiply(0.55),
        );
    }
    for (band, edges) in hist.edges.windows(2).enumerate() {
        let yy = (y(edges[0]) + y(edges[1])) * 0.5;
        painter.text(
            pos2(label_right - 2.0, yy),
            Align2::RIGHT_CENTER,
            LABELS[band],
            font.clone(),
            t.text,
        );
    }
    for &edge in &hist.edges {
        painter.text(
            pos2(chart.left() - 3.0, y(edge)),
            Align2::RIGHT_CENTER,
            format!("{edge:.0}"),
            font.clone(),
            t.text_dim,
        );
    }
    if hist.valid == 0 {
        response.on_hover_text("No valid distance samples")
    } else {
        response.on_hover_text(
            "Distance distribution. Percentages outside the scale are shares of valid samples.",
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
