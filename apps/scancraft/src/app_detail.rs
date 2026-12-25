//! Detail Areas: small places the user marks on a rough scan (from a headset) that need a detail
//! scan with a real scanner, and placing that scan at its mark
//! (`scancraft_align::place_detail`). The proposal goes through the same preview and Accept as
//! every other alignment.

use glam::Vec3;
use scancraft_align::{Agreement, Consistency, DetailPlacement};

use super::project_ops::Placed;
use super::*;

/// Radius range of the brush (mm).
pub const DETAIL_RADIUS_MM: std::ops::RangeInclusive<f32> = 5.0..=150.0;

impl ScanCraftApp {
    pub(super) fn detail_areas_json(&self) -> serde_json::Value {
        self.detail_areas.iter().map(DetailArea::to_json).collect()
    }

    /// Why no area can be marked now.
    pub fn detail_areas_blocked(&self) -> Option<&'static str> {
        if self.align_preview.is_some() || self.poses_preview.is_some() {
            return Some("Accept or reject the proposed alignment first");
        }
        let any = self.passes.iter().any(|p| p.meta.rough && p.meta.alignment.is_placed());
        (!any).then_some("Import a headset scan first: the areas are marked on it")
    }

    /// Puts the brush down on the scanned point `centre`: inside an area that is not done yet it
    /// goes on with that one, anywhere else it starts a new one.
    pub fn start_detail_stroke(&mut self, centre: Vec3, normal: Vec3) {
        let at = self.detail_areas.iter().position(|a| !a.done && a.covers(centre));
        self.detail_stroke = Some(at.unwrap_or(self.detail_areas.len()));
        self.paint_detail(centre, normal);
    }

    /// Moves the brush of the running stroke to the scanned point `centre`. Dabs are half a
    /// radius apart: closer ones change nothing visible.
    pub fn paint_detail(&mut self, centre: Vec3, normal: Vec3) {
        let Some(i) = self.detail_stroke else { return };
        let normal = normal.normalize_or_zero();
        if !centre.is_finite() || normal == Vec3::ZERO {
            return;
        }
        let radius_mm = self.settings.detail_radius_mm.clamp(*DETAIL_RADIUS_MM.start(), *DETAIL_RADIUS_MM.end());
        if i >= self.detail_areas.len() {
            self.detail_areas.push(DetailArea::default());
        }
        let spots = &mut self.detail_areas[i].spots;
        if spots.iter().any(|s| s.radius_mm >= radius_mm && s.centre.distance(centre) < radius_mm / 2.0) {
            return;
        }
        spots.push(DetailSpot { centre, normal, radius_mm });
        // The areas are saved with the project: marking one is an unsaved change.
        let _ = self.generation();
    }

    /// Marks one round area (a stroke of a single dab).
    pub fn add_detail_area(&mut self, centre: Vec3, normal: Vec3) {
        self.start_detail_stroke(centre, normal);
        self.detail_stroke = None;
    }

    pub fn remove_detail_area(&mut self, i: usize) {
        if i < self.detail_areas.len() {
            self.detail_areas.remove(i);
            self.detail_stroke = None;
            let _ = self.generation();
        }
    }

    pub fn set_detail_area_done(&mut self, i: usize, done: bool) {
        if let Some(a) = self.detail_areas.get_mut(i) {
            a.done = done;
            let _ = self.generation();
        }
    }

    /// The pass Align Here places: the selected or next unaligned one.
    pub fn detail_target(&self) -> Option<u32> {
        self.align_target().filter(|id| self.passes.iter().any(|p| p.id == *id && !p.meta.rough))
    }

    /// Why Align Here cannot run now.
    pub fn detail_place_blocked(&self) -> Option<&'static str> {
        match self.detail_target() {
            None => Some("Capture or import the detail scan of this area first"),
            Some(id) => self.align_blocked(Some(id)),
        }
    }

    /// Finds where pass `id` lies on the rough scan at area `i`, shown as a proposal. The whole
    /// pass is used: what lies round the object in a detail scan helps to place it.
    pub fn place_in_area(&mut self, id: u32, i: usize) {
        if self.detail_place_blocked().is_some() {
            return;
        }
        let Some(area) = self.detail_areas.get(i).cloned() else { return };
        let Some(source) = self.passes.iter().find(|p| p.id == id).map(|p| p.source()) else { return };
        let rough: Vec<Placed> = self.passes.iter().filter(|p| p.meta.rough && p.id != id && p.meta.alignment.is_placed()).map(|p| (p.meta.transform, p.source(), p.mask.clone())).collect();
        let name = self.pass_name(id);
        self.clear_previews();
        self.detail_placing = Some((id, i));
        self.spawn_job(&format!("Aligning {name}"), move || {
            let clouds = source.pass_cloud().and_then(|s| Ok((s, project_ops::project_model(&rough, true)?)));
            let (patch, rough) = match clouds {
                Ok(c) => c,
                Err(e) => return JobResult::Failed(e),
            };
            let (centre, radius_mm) = area.bounds();
            let spot = scancraft_align::DetailArea { centre, radius_mm };
            match scancraft_align::place_detail(&patch, &rough, &spot) {
                Ok(found) => {
                    let placements = placements(&found, &patch.points);
                    let message = match placements.len() {
                        1 => format!("Found a placement for {name} at area {} · check it, then Accept", i + 1),
                        n => format!("{name} fits area {} in at least {n} ways: the area has too little shape · step through the placements, or scan a wider piece", i + 1),
                    };
                    // One clear placement needs no doubt; its quality says how well it fits.
                    let check = (placements.len() > 1).then(|| placements[0].check);
                    JobResult::Aligned { pass: id, method: AlignMethod::Auto, alignment: found.best, check, placements, message }
                }
                Err(e) => JobResult::Failed(format!("Could not place {name} at area {}: {e}. Check that it shows this area, or try Point Pairs.", i + 1)),
            }
        });
    }

    /// Ticks the area off whose detail scan was just accepted; returns the note for the status
    /// line.
    pub(super) fn finish_detail_placing(&mut self, pass: u32) -> String {
        match self.detail_placing.take() {
            Some((id, i)) if id == pass && i < self.detail_areas.len() => {
                self.detail_areas[i].done = true;
                format!(" at area {} ({} left)", i + 1, self.detail_areas.iter().filter(|a| !a.done).count())
            }
            _ => String::new(),
        }
    }
}

/// The placements to step through, best first. No feature runs were made (`runs: 0`).
fn placements(found: &DetailPlacement, patch: &[scancraft_align::Oriented]) -> Vec<AlignOption> {
    let probe = scancraft_align::probe(patch, 1000);
    let score = |a: &scancraft_align::Alignment| a.quality.overlap / found.best.quality.overlap.max(1e-6);
    let ambiguity = found.rivals.first().map(|r| AlignAmbiguity { ratio: score(r).min(1.0), rival: *r, agreement: Agreement::between(&found.best.transform, &r.transform, &probe) });
    std::iter::once(&found.best)
        .chain(&found.rivals)
        .map(|a| AlignOption {
            alignment: *a,
            check: AlignCheck { reverse: a.quality, agreement: None, consistency: Consistency::NotChecked, reverse_check: None, consistent: true, runs: 0, agreeing: 0, object_only: true, ambiguity, through_wall: None },
            score_ratio: score(a).min(1.0),
            symmetry: None,
        })
        .collect()
}
