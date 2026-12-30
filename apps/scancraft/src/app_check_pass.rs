//! Check Pass in the app: the open card, the job, and the decision (Use the Result, Reject).
//! The run and the refusal are `crate::check_pass`; the card is drawn by `ui_check_pass.rs`.
//!
//! The check never runs by itself and never changes a pass without the user's yes: the job works
//! on a copy of the stored frames, and Use the Result builds a **new** tracker, so Undo keeps
//! the old one bit for bit.

use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};

use scancraft_render::GpuPoint;

use super::*;
use crate::check_pass::{self as check, CheckOutcome, CheckedPass, Progress, RunInput};

/// Why nothing else can change the project while a Check Pass result waits.
pub(crate) const CHECK_PASS_FIRST: &str = "Use or reject the check result first";

/// Which result the view shows.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CheckView {
    #[default]
    New,
    Before,
    Both,
}

/// A finished check: an answer to read, or a result waiting for a decision.
pub struct CheckProposal {
    pub outcome: CheckOutcome,
    /// The new points where the pass is, coloured by the moved pictures (only when the check
    /// changed something; an unchanged answer shows the pass as it is).
    pub layer: Option<CloudLayer>,
    pub view: CheckView,
    /// The old points and the new ones in two colours, for Both.
    pub both: Option<[(u64, Arc<Vec<GpuPoint>>); 2]>,
}

/// The open Check Pass card.
pub struct CheckPassCard {
    pub pass: u32,
    /// The running job.
    pub run: Option<Arc<Progress>>,
    pub proposal: Option<Box<CheckProposal>>,
    /// How many stored frames the pass had when the run started (0: no run yet, or not known).
    /// An answer or a run made on a different number of frames is stale (finding 6).
    pub started_with: usize,
}

/// What a run gives back to the interface.
pub struct CheckPassDone {
    pub pass: u32,
    pub result: Result<Box<CheckOutcome>, String>,
}

impl ScanCraftApp {
    /// A changed Check Pass result waits for a decision. An unchanged answer is only read; it
    /// blocks nothing.
    pub fn check_pass_waits(&self) -> bool {
        self.check_pass.as_ref().is_some_and(|c| {
            c.proposal.as_ref().is_some_and(|p| p.outcome.changed())
        })
    }

    /// Any result waiting for a decision, Track Again's or Check Pass's: one shared mechanism,
    /// so everything Track Again blocks blocks for a waiting check too.
    pub fn result_waits(&self) -> bool {
        self.track_again_waits() || self.check_pass_waits()
    }

    /// The message that a decision must come first, naming what waits (`None`: nothing waits).
    pub fn result_first(&self) -> Option<&'static str> {
        if self.track_again_waits() {
            Some(super::track_again_ops::TRACK_AGAIN_FIRST)
        } else if self.check_pass_waits() {
            Some(CHECK_PASS_FIRST)
        } else {
            None
        }
    }

    /// What waits, named for the close and quit questions, with the words its card decides by.
    pub fn waiting_result_decision(&self) -> Option<(&'static str, &'static str)> {
        if self.track_again_waits() {
            Some(("Track Again", "Replace, Keep Both or Reject"))
        } else if self.check_pass_waits() {
            Some(("Check Pass", "Use the Result or Reject"))
        } else {
            None
        }
    }

    /// Why Check Pass cannot run on pass `id` now. Cheap — counts and flags only, no disk and no
    /// tracker lock — because the menu asks it on every frame. The rules about the frames
    /// themselves are the library's ([`check::refusal`]), not repeated here.
    pub fn check_pass_refusal(&self, id: u32) -> Option<String> {
        if let Some(why) = self.edit_blocked() {
            return Some(why.into());
        }
        if let Some(why) = self.proposal_blocks() {
            return Some(why.into());
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id) else {
            return Some("This pass is gone".into());
        };
        if p.is_fixed() {
            return Some("An imported scan has no stored frames to check".into());
        }
        // The check makes the pass's frames anew: a part that could not be read would be missing
        // in the run, or be put back over the new result by a save (as with Track Again).
        if let Some(why) = p.check_pass_unread() {
            return Some(why);
        }
        // The check compares the frames' shapes against each other; a pass placed by markers is
        // placed by the markers, not by their shape, so the check cannot judge it (its frames
        // can all be keyframes and still say nothing about the markers' places).
        if matches!(
            p.meta.scan_config.tracking,
            scancraft_driver::TrackingMode::Marker | scancraft_driver::TrackingMode::GlobalMarker
        ) {
            return Some("This pass is placed by markers, not by shape: the check cannot judge it".into());
        }
        // A laser pass stores line points placed by the dots or the markers, not depth frames
        // placed by their own shape; the check compares shapes, so it cannot judge these passes
        // either (the stored frames refuse below too; this answers by the pass's mode alone).
        if matches!(
            p.meta.scan_config.light,
            scancraft_driver::LightSource::CrossLines | scancraft_driver::LightSource::SingleLine
        ) {
            return Some("This pass is laser lines placed by the dots or the markers, not by shape: the check cannot judge it".into());
        }
        if p.keyframes.is_empty() {
            return Some("This pass has no stored frames to check".into());
        }
        if self.scan_workers.running(id) > 0 || self.pending_final.contains_key(&id) {
            return Some("The pass is still being finished: wait a moment".into());
        }
        if let Some(why) = check::refusal(&p.keyframes) {
            // Shape can lack free-space evidence even when colour gives
            // enough views to check a return. Keep mode and frame exclusions.
            let min = scancraft_refine::closure::ClosureSettings::default().min_views;
            let kept = p.keyframes.iter().filter(|k| !k.discarded);
            if p.rgb_keyframes.len() < min || kept.clone().any(|k| !k.keyframe) || kept.count() < min {
                return Some(why.into());
            }
        }
        None
    }

    /// Opens the card on pass `id`. Opening it closes a Track Again card that waits for nothing
    /// (a waiting result refuses above); Track Again's opening closes this card the same way.
    pub fn open_check_pass(&mut self, id: u32) {
        if let Some(why) = self.check_pass_refusal(id) {
            self.say(Tone::Warning, format!("Check Pass: {why}"));
            return;
        }
        if self.tool.is_some() {
            self.close_tool();
        }
        self.track_again = None;
        self.check_pass = Some(CheckPassCard {
            pass: id,
            run: None,
            proposal: None,
            started_with: 0,
        });
        self.selection = Some(Node::Pass(id));
        self.say(
            Tone::Normal,
            "Check the pass's frames against each other; nothing changes until you say so",
        );
    }

    /// Closes the card; a waiting result is dropped, a running job asked to stop.
    pub fn close_check_pass(&mut self) {
        if self.check_pass.as_ref().is_some_and(|c| c.run.is_some()) {
            self.cancel_check_pass();
        } else if self.check_pass_waits() {
            self.reject_check();
        } else {
            self.check_pass = None;
        }
    }

    /// The card goes when its pass is gone, and when its frames have changed since the run: an
    /// answer made on the old frames describes frames the pass does not hold any more. Continue
    /// Pass appends without calling frames_change, so the counts are compared here, every frame.
    pub fn sync_check_pass(&mut self) {
        let Some(c) = self.check_pass.as_ref() else {
            return;
        };
        let id = c.pass;
        if c.run.is_none() && !self.passes.iter().any(|p| p.id == id) {
            self.check_pass = None;
            return;
        }
        let frames_now = self.passes.iter().find(|p| p.id == id).map(|p| p.keyframes.len());
        let stale = match (c.run.is_some(), c.proposal.as_ref(), frames_now) {
            (_, _, None) => false,
            (true, _, Some(n)) => c.started_with > 0 && c.started_with != n,
            (false, Some(pr), Some(n)) => pr.outcome.frame_count != n,
            (false, None, _) => false,
        };
        if stale {
            self.drop_stale_check_card(id);
        }
    }

    /// Drops the card on pass `id` because its frames changed under it: a run is asked to stop
    /// and an answer is dropped, with a word why. Returns whether there was anything to drop.
    pub(crate) fn drop_stale_check_card(&mut self, id: u32) -> bool {
        let Some(c) = self.check_pass.as_ref() else {
            return false;
        };
        if c.pass != id {
            return false;
        }
        let run = c.run.clone();
        let had = c.run.is_some() || c.proposal.is_some();
        if let Some(run) = run {
            run.cancel.store(true, Ordering::Relaxed);
        }
        self.check_pass = None;
        if had {
            let name = self.pass_name(id);
            self.say(
                Tone::Warning,
                format!("The frames of {name} changed: the check's answer is dropped"),
            );
        }
        had
    }

    /// The running job of the card.
    pub fn check_pass_run(&self) -> Option<Arc<Progress>> {
        self.check_pass.as_ref().and_then(|c| c.run.clone())
    }

    /// A card whose job runs, without a job.
    #[cfg(test)]
    pub fn fake_check_pass_run(&mut self) {
        self.check_pass = Some(CheckPassCard {
            pass: 1,
            run: Some(Arc::new(Progress::default())),
            proposal: None,
            started_with: 0,
        });
    }

    /// Starts the check on a copy of the pass's stored frames, as a background job.
    pub fn run_check_pass(&mut self) {
        let Some(card) = self
            .check_pass
            .as_ref()
            .filter(|c| c.run.is_none() && c.proposal.is_none())
        else {
            return;
        };
        let id = card.pass;
        if let Some(why) = self.check_pass_refusal(id) {
            self.say(Tone::Warning, format!("Check Pass: {why}"));
            return;
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id) else {
            return;
        };
        // The time and session of each frame, and which stored frame a colour picture's depth
        // frame became, from the pass's tracking log (a copy; the log is never changed).
        //
        // A pass Track Again made keeps the live log, but its frames and pictures are the new
        // run's, numbered by that run: on a real scanner the live and the replayed frame counts
        // differ by tens of frames, so matching a picture to a row by frame number pairs it with
        // a frame tens of frames away, and a stored frame the live scan skipped has no row at
        // all. The new run's own map (row_frames) names every stored frame by (session, device
        // time) — the device clock is shared by live and replay — so for those passes nothing
        // matches by number (the sentinel no picture has) and everything matches by device
        // time. The log's rows still give the time ranges between stored frames and the frames
        // of later, continued-live sessions, whose ids they name directly.
        let rows = p
            .meta
            .capture
            .as_ref()
            .and_then(|c| c.lock().ok())
            .map(|log| {
                let ta = p.meta.tracked_again.as_ref();
                match ta.filter(|ta| !ta.row_frames.is_empty()) {
                    Some(ta) => {
                        let mut rows: Vec<check::LogRow> = ta
                            .row_frames
                            .iter()
                            .map(|&(session, device_ms, kf)| check::LogRow {
                                session,
                                number: u64::MAX,
                                device_ms,
                                keyframe: Some(kf),
                            })
                            .collect();
                        rows.extend(log.rows.iter().map(|r| check::LogRow {
                            session: r.segment,
                            number: u64::MAX,
                            device_ms: r.device_ms,
                            // A covered session's stored frames are named by row_frames above
                            // (once each); its other rows only fill the time between them. A
                            // later session was continued live and its rows name their frames.
                            keyframe: if r.segment < ta.sessions {
                                None
                            } else {
                                ta.row_keyframe(r)
                            },
                        }));
                        rows
                    }
                    None => log
                        .rows
                        .iter()
                        .map(|r| check::LogRow {
                            session: r.segment,
                            number: r.frame,
                            device_ms: r.device_ms,
                            // A pass Track Again made keeps the live log, whose frame ids name
                            // the live frames: translate them to the ids the pass holds now.
                            keyframe: match ta {
                                Some(ta) => ta.row_keyframe(r),
                                None => r.keyframe,
                            },
                        })
                        .collect::<Vec<_>>(),
                }
            })
            .unwrap_or_default();
        let input = RunInput {
            motion: Some(p.meta.scan_config.turntable_mode),
            id,
            tracker: p.tracker.clone(),
            rows,
            config: crate::project::tracker_config(
                &p.meta.scan_config,
                p.meta.device.as_ref(),
                p.meta.dense_marker_fusion,
                p.meta.one_layer_fusion,
            ),
            pictures: p.rgb_keyframes.clone(),
        };
        let progress = Arc::new(Progress::default());
        let started_with = p.keyframes.len();
        if let Some(card) = &mut self.check_pass {
            card.run = Some(progress.clone());
            card.started_with = started_with;
        }
        let name = p.name.clone();
        self.spawn_job(&format!("Checking {name}"), move || {
            JobResult::CheckedPass(CheckPassDone {
                pass: id,
                result: run_caught(input, &progress),
            })
        });
    }

    /// Asks the running job to stop. The build of the new surface cannot be interrupted mid-way, but
    /// a cancel asked before or after it drops the result: the pass stays as it was.
    pub fn cancel_check_pass(&mut self) {
        let Some(run) = self.check_pass_run() else {
            return;
        };
        run.cancel.store(true, Ordering::Relaxed);
        self.say(Tone::Normal, "Cancelling…");
    }

    pub(super) fn checked_pass(&mut self, done: CheckPassDone) {
        let Some(card) = self.check_pass.as_mut().filter(|c| c.pass == done.pass) else {
            return;
        };
        let cancelled = card.run.take().is_some_and(|r| r.cancelled());
        let name = self
            .passes
            .iter()
            .find(|p| p.id == done.pass)
            .map(|p| p.name.clone())
            .unwrap_or_default();
        let outcome = match done.result {
            _ if cancelled => {
                self.say(Tone::Normal, format!("Cancelled: {name} is as it was"));
                return;
            }
            Ok(o) => o,
            Err(e) => {
                self.say(Tone::Error, format!("{name} could not be checked: {e}"));
                return;
            }
        };
        let Some(p) = self.passes.iter().find(|p| p.id == done.pass) else {
            return;
        };
        // The pass changed while it was checked (Continue Pass appended frames): the answer
        // describes frames the pass does not hold any more, so it is dropped, not shown.
        if outcome.frame_count != p.keyframes.len() {
            self.say(
                Tone::Warning,
                format!("{name} changed while it was checked: the answer is dropped"),
            );
            return;
        }
        let place = p.meta.transform;
        if !outcome.changed() {
            // An answer to read, not a decision: the card shows it with only Close. Never say
            // "good" for a pass that was refused or only partly judged.
            let report = &outcome.report;
            let heading = if report.found_good() && outcome.returns.is_some() {
                "the shapes fit together, nothing changed"
            } else if report.found_good() {
                "the pass was found good, nothing changed"
            } else if !report.judged() {
                "the pass could not be judged, nothing changed"
            } else if report.partly_judged() {
                "the pass was only partly checked, nothing changed"
            } else {
                "nothing changed"
            };
            if let Some(card) = &mut self.check_pass {
                card.proposal = Some(Box::new(CheckProposal {
                    outcome: *outcome,
                    layer: None,
                    view: CheckView::Before,
                    both: None,
                }));
            }
            self.say(Tone::Normal, format!("{name} checked: {heading}"));
            return;
        }
        let g = self.preview_generation();
        let layer =
            CloudLayer::from_capture(outcome.points.clone(), &outcome.pictures, place, g);
        let moved = outcome.moved;
        let turn = (moved.4 >= 0.5)
            .then(|| format!(", largest turn {:.1}°", moved.4))
            .unwrap_or_default();
        if let Some(card) = &mut self.check_pass {
            card.proposal = Some(Box::new(CheckProposal {
                outcome: *outcome,
                layer: Some(layer),
                view: CheckView::New,
                both: None,
            }));
        }
        self.say(
            Tone::Success,
            format!(
                "{name} checked: {} frames moved (median {:.2} mm, largest {:.2} mm{turn}) · compare, then choose",
                moved.0, moved.1, moved.2
            ),
        );
    }

    /// Which result the view shows.
    pub fn set_check_view(&mut self, view: CheckView) {
        let Some(card) = &self.check_pass else {
            return;
        };
        let Some(prop) = &card.proposal else {
            return;
        };
        if !prop.outcome.changed() {
            return;
        }
        let both = (view == CheckView::Both && prop.both.is_none()).then(|| {
            let old = self
                .passes
                .iter()
                .find(|p| p.id == card.pass)
                .map(|p| {
                    Arc::new(crate::model::tinted_points(
                        &p.layer.cloud,
                        super::track_again_ops::OLD_COLOUR,
                    ))
                })
                .unwrap_or_default();
            let new = prop
                .layer
                .as_ref()
                .map(|l| {
                    Arc::new(crate::model::tinted_points(
                        &l.cloud,
                        super::track_again_ops::NEW_COLOUR,
                    ))
                })
                .unwrap_or_default();
            (old, new)
        });
        let both = both.map(|(old, new)| {
            [
                (self.preview_generation(), old),
                (self.preview_generation(), new),
            ]
        });
        if let Some(prop) = self.check_pass.as_mut().and_then(|c| c.proposal.as_mut()) {
            prop.view = view;
            if both.is_some() {
                prop.both = both;
            }
        }
    }

    /// The layers the view draws instead of the pass the result belongs to.
    pub fn check_pass_layers(&self) -> Option<(u32, Vec<(u64, Arc<Vec<GpuPoint>>)>)> {
        let card = self.check_pass.as_ref()?;
        let prop = card.proposal.as_ref()?;
        if !prop.outcome.changed() {
            return None;
        }
        let old = self.passes.iter().find(|p| p.id == card.pass)?;
        // The colour_upload bit in the generation (the pass loop's convention in ui_viewport):
        // the renderer re-uploads only when the generation changes, and a layer whose colour
        // arrives in the background keeps its generation.
        let layer = |l: &CloudLayer| (l.generation | ((l.colour_upload as u64) << 58), Arc::clone(&l.gpu));
        Some((
            card.pass,
            match (prop.view, &prop.both) {
                (CheckView::Both, Some(both)) => both.to_vec(),
                (CheckView::Before, _) => vec![layer(&old.layer)],
                _ => prop
                    .layer
                    .as_ref()
                    .map(|l| vec![layer(l)])
                    .unwrap_or_default(),
            },
        ))
    }

    /// Why the waiting result cannot take the pass.
    pub fn use_check_blocked(&self) -> Option<&'static str> {
        let prop = self.check_pass.as_ref()?.proposal.as_ref()?;
        match &prop.layer {
            None => Some("The checked result has no points left"),
            Some(l) if l.len() == 0 => Some("The checked result has no points left"),
            _ => None,
        }
    }

    /// The check's result takes the pass's frames, as one undo step named "Check Pass". The old
    /// tracker is never touched: Undo brings the old pass back bit for bit.
    pub fn use_check_result(&mut self) {
        if let Some(why) = self.use_check_blocked() {
            self.say(Tone::Warning, why);
            return;
        }
        // The pass may have changed since the run: a part that could not be read (an Undo to such
        // a state brings it back) would be missing in the result, or be put back over it by a
        // save. (Frames changed since the run are already dropped every frame by
        // `sync_check_pass`.)
        if let Some(id) = self.check_pass.as_ref().map(|c| c.pass) {
            if let Some(why) = self.passes.iter().find(|p| p.id == id).and_then(|p| p.check_pass_unread()) {
                self.check_pass = None;
                self.say(Tone::Warning, format!("Check Pass: {why}"));
                return;
            }
        }
        let Some((id, prop)) = self.take_check_proposal() else {
            return;
        };
        let outcome = prop.outcome;
        let return_gap_mm = outcome.return_gap();
        let Some(tracker) = outcome.tracker else {
            return;
        };
        // A preview computed from the old points would be applied to the new ones: drop it.
        self.clear_previews();
        self.picking = None;
        self.record(self.snapshot("Check Pass"));
        // The frames change: what was made from them goes, and a whole-pass object is taken back.
        self.frames_change(id);
        let g = self.generation();
        let Some(p) = self.passes.iter_mut().find(|p| p.id == id) else {
            return;
        };
        let (visible, was_cleaned) = (p.layer.visible, p.is_cleaned() || p.meta.object_set);
        let name = p.name.clone();
        let build = crate::capture::app_build();
        p.meta.pass_checked = Some(CheckedPass {
            date: scancraft_io::fsutil::format_utc(
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |d| d.as_secs()),
            ),
            app: format!(
                "{} ({})",
                build.version,
                build.git_commit.chars().take(7).collect::<String>()
            ),
            moved: outcome.moved.0 as u64,
            set_aside: outcome.set_aside as u64,
            not_checked: outcome.not_checked as u64,
            stayed: outcome.stayed as u64,
            median_mm: outcome.moved.1,
            max_mm: outcome.moved.2,
            max_deg: outcome.moved.4,
            return_gap_mm,
        });
        // The pass keeps its coordinates: transform and alignment are not touched. The cleaning,
        // the object choice and the table cut were made on the old surface and go, as Track
        // Again's Replace does.
        p.meta.table_cut = None;
        p.meta.object_set = false;
        let keyframes = KeyframeInfo::list(&tracker);
        let mask = super::track_again_ops::fresh_mask(&tracker, &p.meta);
        p.tracker = Arc::new(Mutex::new(tracker));
        p.layer = CloudLayer::from_capture(outcome.points, &outcome.pictures, p.meta.transform, g);
        p.layer.visible = visible;
        p.keyframes = keyframes;
        p.mask = mask;
        p.tinted = None;
        p.edit = None;
        p.rgb_keyframes = outcome.pictures;
        // Markers stay: they belong to the pass's place, which does not move.
        self.selection = Some(Node::Pass(id));
        let cleaning = if was_cleaned { " · clean it again" } else { "" };
        let pm = outcome.picture_moves;
        let mut pictures = String::new();
        if pm.with_neighbours > 0 {
            pictures += &format!(
                " · {} colour pictures of frames that were not stored moved with the frames around them",
                pm.with_neighbours
            );
        }
        if pm.kept > 0 {
            pictures += &format!(
                " · {} colour pictures with no stored frame near keep their place",
                pm.kept
            );
        }
        if pm.left_out > 0 {
            pictures += &format!(
                " · {} colour pictures with no stored frame near were left out (their session moved)",
                pm.left_out
            );
        }
        if pm.set_aside > 0 {
            pictures += &format!(
                " · {} colour pictures of frames set aside as wrong were left out",
                pm.set_aside
            );
        }
        let turn = (outcome.moved.4 >= 0.5)
            .then(|| format!(", largest turn {:.1}°", outcome.moved.4))
            .unwrap_or_default();
        self.say(
            Tone::Success,
            format!(
                "Checked {name}: {} frames moved (median {:.2} mm, largest {:.2} mm{turn}), {} set aside{cleaning}{pictures} · Undo brings the old pass back until the project is closed",
                outcome.moved.0, outcome.moved.1, outcome.moved.2, outcome.set_aside
            ),
        );
    }

    /// Drops the waiting result: nothing changes.
    pub fn reject_check(&mut self) {
        let Some(card) = self.check_pass.take() else {
            return;
        };
        self.say(
            Tone::Normal,
            format!("Rejected: {} is as it was", self.pass_name(card.pass)),
        );
    }

    /// Development aid for screenshots (`--auto` step `checkfault:<deg>`, not reachable from the
    /// interface): turns the last third of the pass's stored frames by `deg` about the upright
    /// axis through the middle of its points, in the tracker, their colour pictures and the
    /// tracking log — a live scan that tracked those frames wrong, so the check has something to
    /// find.
    pub fn dev_turn_last_third(&mut self, id: u32, deg: f32) {
        use glam::Quat;
        use scancraft_core::Transform;
        use scancraft_slam::{Keyframe, Tracker};

        let Some(p) = self.passes.iter().find(|p| p.id == id) else {
            return;
        };
        let config = crate::project::tracker_config(
            &p.meta.scan_config,
            p.meta.device.as_ref(),
            p.meta.dense_marker_fusion,
            p.meta.one_layer_fusion,
        );
        let (mut data, centre, capture) = {
            let t = p.tracker.lock().unwrap();
            let data: Vec<scancraft_slam::KeyframeData> = t.keyframes().iter().map(Keyframe::to_data).collect();
            let pts = t.fused_points();
            let n = (pts.len() as f32).max(1.0);
            let centre = pts
                .iter()
                .fold(glam::Vec3::ZERO, |a, q| a + glam::Vec3::from_slice(&q.position))
                / n;
            (data, centre, p.meta.capture.clone())
        };
        if data.len() < 6 {
            return;
        }
        let from = data.len() * 2 / 3;
        let ids: std::collections::HashSet<u64> = data[from..].iter().map(|d| d.id).collect();
        let r = Quat::from_rotation_z(deg.to_radians());
        let turn = Transform::from_rotation_translation(r, centre - r * centre);
        for d in data.iter_mut() {
            if ids.contains(&d.id) {
                d.pose = scancraft_align::compose(&turn, &d.pose);
            }
        }
        let tracker = Tracker::from_keyframes(config, data.into_iter().map(Keyframe::from_data).collect());
        let points = tracker.fused_points();
        // The log and the colour pictures hold the wrong poses too, as a live scan's would.
        let mut frame_to_keyframe: std::collections::HashMap<u64, u64> = std::collections::HashMap::new();
        if let Some(c) = capture {
            if let Ok(mut log) = c.lock() {
                for row in log.rows.iter_mut() {
                    if let Some(kf) = row.keyframe {
                        frame_to_keyframe.insert(row.frame, kf);
                    }
                    if row.keyframe.is_some_and(|k| ids.contains(&k)) {
                        let pose = scancraft_align::compose(
                            &turn,
                            &Transform::from_rotation_translation(
                                Quat::from_array(row.rotation),
                                glam::Vec3::from(row.translation),
                            ),
                        );
                        row.rotation = pose.rotation.to_array();
                        row.translation = pose.translation.to_array();
                    }
                }
            }
        }
        let g = self.generation();
        let name = self
            .passes
            .iter()
            .find(|p| p.id == id)
            .map(|p| p.name.clone())
            .unwrap_or_default();
        let Some(p) = self.passes.iter_mut().find(|p| p.id == id) else {
            return;
        };
        for pic in p.rgb_keyframes.iter_mut() {
            if frame_to_keyframe
                .get(&pic.depth_frame_index)
                .is_some_and(|k| ids.contains(k))
            {
                pic.sensor_pose = scancraft_align::compose(&turn, &pic.sensor_pose);
                pic.camera_pose = pic.camera.world_from_color(&pic.sensor_pose);
            }
        }
        let keyframes = KeyframeInfo::list(&tracker);
        p.tracker = Arc::new(Mutex::new(tracker));
        p.layer = CloudLayer::from_capture(points, &p.rgb_keyframes, p.meta.transform, g);
        p.keyframes = keyframes;
        self.say(
            Tone::Warning,
            format!("Development aid: the last third of {name} turned by {deg}°"),
        );
    }

    fn take_check_proposal(&mut self) -> Option<(u32, CheckProposal)> {
        if self.busy.is_some() || self.capture != Capture::Idle || !self.check_pass_waits() {
            return None;
        }
        let card = self.check_pass.take()?;
        card.proposal.map(|p| (card.pass, *p))
    }
}

/// Runs the check inside the job, catching a panic so the card always gets its answer: a panic
/// is a failed job with a message, not a hanging app.
fn run_caught(input: RunInput, progress: &Progress) -> Result<Box<CheckOutcome>, String> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| check::run(input, progress)))
        .unwrap_or_else(|_| Err("the pass could not be checked (see the app log)".into()))
        .map(Box::new)
}
