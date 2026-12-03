//! ScanCraft's desktop UI kit, in the look of SolidCraft (MIT OR Apache-2.0): its dark palette,
//! IBM Plex type, icon masters, cards, ribbon, browser tree, dense forms and viewport chrome.
//! See `apps/scancraft/ATTRIBUTION.md` for what was ported from where.

pub mod fonts;
pub mod icons;
pub mod kit;
pub mod theme;

#[cfg(test)]
mod test_frame {
    /// Runs one headless egui frame for a UI test. There is no painter, so the frame's texture
    /// changes (the font atlas on the first frame) are cleared here: epaint's debug build asserts
    /// when a `TexturesDelta` with unapplied deltas is dropped.
    pub(crate) fn run_ui(ctx: &egui::Context, input: egui::RawInput, ui: impl FnMut(&mut egui::Ui)) -> egui::FullOutput {
        let mut out = ctx.run_ui(input, ui);
        out.textures_delta.clear();
        out
    }
}

pub use theme::Tokens;
