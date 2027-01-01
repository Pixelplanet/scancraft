//! Development aids for checking the app without clicking through it:
//!
//! - `--demo-project <dir>` writes a project with two synthetic passes of a test object (the
//!   second flipped upside down and moved, unaligned) and exits;
//! - `--open <dir>` opens a project at start;
//! - `--auto <steps>` runs comma-separated steps once the app is idle: `stage:<name>`,
//!   `select:<pass>`, `selectnode:<merged|mesh|device>`, `start`, `stop`, `same`, `moved`,
//!   `align`, `alignall`, `altnext` (the next placement of the open Align Pass proposal, after the
//!   last the best again), `alt:<n>` (placement n: 0 = the best, 1.. the alternatives; no-op when
//!   the proposal offers none; wraps round), `allswitch:<pass id>` (the other placement of a pass in
//!   the open Align All proposal, its rival or the best again; no-op without a rival), `accept` (the open proposal, with the placement shown: one pass,
//!   Align All, Refine All or Auto Orient), `reject` (the open proposal, whichever kind), `pairs`, `refine`, `isolate`, `keep`, `merge`, `save:<dir>`,
//!   `import:<scan file>`, `autoorient`, `rejectorient`, `datumkind:<plane|axis|point>`,
//!   `datumonto:<plane|axis>:<xy|yz|zx|x|y|z>`, `datumflip:<plane|axis>` (toggles),
//!   `datumtol:<mm>` (the datum fit tolerance),
//!   `scaletrue:<pair index>:<mm>`,
//!   `addproject:<dir>`, `metres` (the toast's metres-to-mm conversion),
//!   `wholescene:<on|off>`, `fit`, `wait:<frames>`, `tool:<name>` (connectip, planecut (or
//!   plane), outliers, strays, crop, downsample, isolate, reconstruct, smooth, decimate, fillholes,
//!   makesolid, save, export, pairs, flip, moveturn, twosides, datums, scale), `closetool`, `toolapply` (the open tool's
//!   primary action),
//!   Placing by hand: `flipaxis:<long|middle|short>`, `handfit:<on|off>` (Fit from here),
//!   `moveby:<x>,<y>,<z>` (mm) and `turnby:<x>,<y>,<z>` (degrees; both set the Move / Turn fields),
//!   `wallonto:<pass id>`, `wallmm:<mm>`, `wallrange:<from>,<to>` (Two Sides);
//!   Plane Cut: `planefind` (Find Table), `planeoffset:<mm>`, `planetilt:<x deg>,<y deg>`,
//!   `planeflip`, `planemargin:<mm>`, `planeisolate:<on|off>`, `planepick:<x>,<y>,<z>` (a
//!   project-frame point, snaps the plane to the surface there), `chooseobject` (the toast's
//!   Choose Object), `removeplane` (Plane Cut at the table found, in one step);
//!   Clean previews (steps wait until the preview is counted): `sor:<k>,<sigma>` (Remove
//!   Outliers), `strayslaser:<on|off>` (Remove Strays: laser-line passes only), `voxel:<mm>`,
//!   `cropbox:<min x>,<min y>,<min z>,<max x>,<max y>,<max z>`, `cropface:<x|y|z>,<min|max>,<mm>`
//!   (moves one face as its handle does), `resetcleaning` (the shown passes), `strays` (Remove
//!   Strays on the shown passes, in one step), `keepwhole:<pass id>` (Keep Whole Pass of an
//!   automatic isolation that is not sure);
//!   Select Points (`tool:select` first; the marking steps wait until the view cache is ready):
//!   `selmode:<brush|lasso|rectangle|piece>`, `selbrush:<px>`, `selfront:<on|off>`, `seldepth:<mm>`,
//!   `selgoes:<marked|else>`, `selaction:<delete|flatten|smooth|fill>`, `selsurface:<auto|plane|cylinder>`,
//!   `selstrength:<1-6>`, `selwidest:<mm>`,
//!   `seldrag:<x>,<y>,<dx>,<dy>[:shift]` (a brush drag; with the
//!   rectangle mode, the rectangle), `sellaso:<x>,<y>,<r>[:shift]` (a circular lasso),
//!   `selclick:<x>,<y>[:shift]` (a dab, or the piece under the cursor), `selgrow`, `selshrink`,
//!   `selinvert`, `selclear`, `selundo` (the last stroke), `selapply` (also `toolapply`);
//!   `shotdistance:<path>` waits for live distance samples and saves a screenshot of the Scan stage;
//!   `cameraview:<ir|depth|color>` switches the Camera View tab;
//!   `candidates[:<on|off>]` shows / hides the grey marker candidate circles in the Camera View
//!   (Display options > Show marker candidates; off by default; sets the saved preference like the
//!   checkbox, so end a scripted run with `candidates:off` if it uses your own settings);
//!   `tracking:<lost|slow|ok|clear>` overrides the live tracking state for screenshots;
//!   `turntable:<nosupport|clear>` overrides the turntable support banner for screenshots.
//!   real scanners: `discover`, `connect[:<text>]` (the first discovered device whose model name or
//!   transport description contains the text, case-insensitive, e.g. `connect:usb`,
//!   `connect:simulat`; without text the selected one, real scanners are listed before the
//!   simulator; the log names model and transport), `preview`, `stoppreview`, `disconnect`
//!   (steps wait while discovery, a connect or a preview start is running), `wifi` (opens the
//!   Connect stage's Scanner Wi-Fi section and reads the settings; later steps wait for it);
//!   `size:<w>,<h>` (window inner size in points),
//!   `rename:<project name>` (names the project as the tab's edit does), `edittab` (starts the
//!   tab's name edit), `askquit` (the unsaved-changes quit question),
//!   Save card: `savename:<name>`, `savein:<folder>`, `saveform:<folder|bundle>` (its three fields),
//!   `drag:<x>,<y>,<dx>,<dy>` (a left-button drag in points, injected as egui input so it works
//!   without window focus), `rclick:<x>,<y>` (a right-button click, for context menus),
//!   `hover:<x>,<y>` (just the pointer, for tooltips), `shot:<png path>`, `quit`;
//!   Global Marker (`app_marker_maps.rs`): `markermap:dir:<folder>` (use that folder as the
//!   marker map library, for screenshots that must not touch the user's), `markermap:name:<text>`
//!   (the next map's name), `markermap:capture` (Capture Marker Map; `stop` ends it, refines and
//!   saves), `markermap:use:<n|none>` (the map to track against: n-th in the list, from 1),
//!   `markermap:import:<mkf file>` (Import Revo Markers), `markermap:delete` (asks to delete the
//!   chosen map), `markermap:reload` (reads the library folder again);
//!   Layout cards: `inspector[:off]` (the selected pass's inspector), `cardscroll:<px>` (scrolls
//!   the properties card's body on the next frame, for screenshots of a card taller than the
//!   window), `aimask[:off]` (the Scan
//!   stage's AI Object card), `onlyobject[:off]` (Capture Only the Object / Everything),
//!   `objectpicture[:off]` (the large picture to click it in), `aipicture:<n>` / `aiclick:<x>,<y>` /
//!   `ainot:<x>,<y>` / `aibox:<x0>,<y0>,<x1>,<y1>` (Clean's AI Object: the picture shown, a click or box as fractions of its size;
//!   `apply` is Keep Object), `scannerdetails[:off]` (the Connect stage's scanner card);
//!   Scan Setup (`ui_setup.rs`): `scansetup` (opens the dialog), `closesetup`, `setupscroll:<px>`,
//!   `setuptile:<tracking|light|object>:<name>` (as a click on the tile: the choice is reconciled
//!   and the notice shown; a greyed tile is refused), `setupfix:<row>:<name>` (the same through the
//!   fix a greyed tile offers), `setupdetail:<0.3|0.5|1.0>`, `setupmotion:<handheld|turntable|step>`,
//!   `setupcolour:<on|off>`, `setupreset` (the notice's Reset), `setupstart` (the dialog's Start
//!   Capture), `space` (the Space key: the first capture opens the setup), `strip:<continue|same|other>`
//!   (the Scan card's pass strip buttons). `mode:<light>,<tracking>,<object>` still sets the three
//!   choices as they are.
//!   Track Again (`app_track_again.rs`): `recordsim[:off]` (the simulator records its raw streams like
//!   a real scanner; before `start`), `trackagain[:<pass id>]` (opens the card; without an id on the
//!   last pass), `trackset:<tracking|detail>:<name>` / `trackset:<near|far>:<mm>` (one option of the
//!   card; a tracking mode the recording does not allow is refused), `trackrun` (its Track Again
//!   button; `trackcancel`, `wait` and `shot` run meanwhile, other steps wait for the result),
//!   `trackcancel`, `trackview:<new|old|both>`, `trackreplace`, `trackkeep` (Keep Both),
//!   `trackreject`, `leftovers` (asks at once about what a crash left, which a scripted run does not
//!   do at start), `recover` (the Recover of the question at start about recordings a crash left, or
//!   of the message about an opened project's unsaved passes; `trackcancel` ends it).
//!   Check Pass (`app_check_pass.rs`): `checkpass[:<pass id>]` (opens the card; without an id on the
//!   last pass), `checkrun` (its Check Pass button; `checkcancel`, `wait` and `shot` run meanwhile,
//!   other steps wait for the result), `checkcancel`, `checkview:<new|before|both>`, `usecheck`
//!   (Use the Result), `checkreject` (also `rejectcheck`), `checkfault:<deg>` (development aid
//!   for screenshots: turns the last third of the last pass's stored frames by <deg>, in the
//!   tracker and the log, so the check has a wrong group to find).
//!   Settings window (`ui_settings.rs`): `settings[:<section>]` (sections: projects, scanning,
//!   export, ai), `settingsclose`, `setting:<key>:<value>` and `settingreset:<key>` (keys:
//!   project_folder, project_form, bundle_contents, unpack_folder, record_raw, scanner_ip,
//!   marker_candidates, marker_map_dir, export_folder, export_format; a folder value goes
//!   through the same validation and create offer as the window's field).

use std::collections::VecDeque;
use std::path::Path;

use eframe::egui;
use glam::Vec3;
use scancraft_align::synthetic;
use scancraft_color::RgbKeyframe;
use scancraft_core::{ColorCamera, ColorFrame, PinholeIntrinsics, RgbImage, Transform};
use scancraft_driver::ScanConfig;
use scancraft_slam::{KeyframeData, VoxelMap};

use crate::app::{Capture, ClosePrompt, ScanCraftApp, TrackView};
use crate::model::{Node, Stage, Tool};
use crate::scan_modes::Choice;
use crate::project::{self, AlignState, PassMeta, PassStart, StoredPass, StoredProject};

fn demo_rgb_keyframes(object_pose: &Transform, views: &[Transform]) -> Vec<RgbKeyframe> {
    let w = 160u32;
    let h = 120u32;
    let cam = std::sync::Arc::new(ColorCamera {
        width: w,
        height: h,
        intrinsics: PinholeIntrinsics { fx: 160.0, fy: 160.0, cx: w as f32 * 0.5, cy: h as f32 * 0.5 },
        distortion: [0.0; 5],
        rotation: glam::Mat3::IDENTITY,
        translation: Vec3::new(-12.0, 0.0, 0.0),
    });
    let mut out = Vec::new();
    for (i, pose) in views.iter().take(4).enumerate() {
        let mut data = vec![0u8; (w * h * 3) as usize];
        for y in 0..h {
            for x in 0..w {
                let off = ((y * w + x) * 3) as usize;
                let dx = x as f32 - w as f32 * 0.5;
                let dy = y as f32 - h as f32 * 0.5;
                if dx * dx / 900.0 + dy * dy / 1400.0 <= 1.0 {
                    data[off] = 210;
                    data[off + 1] = 115;
                    data[off + 2] = 75;
                } else {
                    data[off] = 30;
                    data[off + 1] = 38;
                    data[off + 2] = 52;
                }
            }
        }
        let _ = object_pose;
        let frame = ColorFrame {
            image: RgbImage { width: w, height: h, channels: 3, data },
            jpeg: None,
            timestamp_ms: i as u64 * 100,
            camera: Some(cam.clone()),
        };
        if let Some(kf) = RgbKeyframe::new(i as u64, &frame, cam.clone(), *pose, 40.0, i as u64) {
            out.push(kf);
        }
    }
    out
}

/// Keyframes of a pass seen from `views` (pass frame), with the object placed by `object_pose`.
fn keyframes(object_pose: &Transform, views: &[Transform], seed: u64) -> Vec<KeyframeData> {
    let obj: Vec<(Vec3, Vec3)> = synthetic::object(0.5).into_iter().map(|(p, n)| (object_pose.transform_point3(p), object_pose.rotation * n)).collect();
    let mut rng = scancraft_align::cloud::Rng::new(seed);
    views
        .iter()
        .enumerate()
        .map(|(i, pose)| {
            let seen = synthetic::observe(&obj, pose, 0.12, &mut rng);
            let thinned = VoxelMap::from_points(0.5, seen);
            let q = |v: f32| (v.clamp(-1.0, 1.0) * 127.0).round() as i8;
            let points: Vec<([f32; 3], [i8; 3])> = thinned.surfels().iter().map(|s| { let n = s.normal.normalize_or_zero(); (s.position.to_array(), [q(n.x), q(n.y), q(n.z)]) }).collect();
            let centroid = thinned.surfels().iter().map(|s| s.position).sum::<Vec3>() / thinned.len().max(1) as f32;
            KeyframeData { id: i as u64, pose: *pose, rmse_mm: 0.15, visibility_conflict: 0.01, new_points: points.len(), discarded: false, keyframe: true, imu: None, centroid, points, view: None, registration: Vec::new(), coarse_voxels: None, leave_out_still: false }
        })
        .collect()
}

pub fn write_demo_project(dir: &Path) -> Result<(), String> {
    let upright = Transform::default();
    let a_views = synthetic::ring(Vec3::ZERO, 0.6, 0.0, 6.0, 14, 260.0);
    // Flipped upside down and moved on the table; scanned from above again.
    let flipped = scancraft_align::rigid(glam::Quat::from_rotation_x(std::f32::consts::PI) * glam::Quat::from_rotation_z(0.9), Vec3::new(30.0, -20.0, 0.0));
    let b_views = synthetic::ring(flipped.transform_point3(Vec3::ZERO), 0.6, 0.2, 6.2, 14, 260.0);
    let mut reference = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
    reference.alignment = AlignState::Reference;
    let second = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
    let project = StoredProject {
        name: dir.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_else(|| "Demo".into()),
        reference: Some(1),
        next_pass_id: 3,
        passes: vec![
            StoredPass { id: 1, name: "Pass 1".into(), frames: 14, visible: true, meta: reference, keyframes: keyframes(&upright, &a_views, 1), surface: None, edit: None, rgb_keyframes: demo_rgb_keyframes(&upright, &a_views), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() },
            StoredPass { id: 2, name: "Pass 2 (flipped)".into(), frames: 14, visible: true, meta: second, keyframes: keyframes(&flipped, &b_views, 2), surface: None, edit: None, rgb_keyframes: demo_rgb_keyframes(&flipped, &b_views), mask: None, markers: Vec::new(), places: Vec::new(), picture_views: Vec::new() },
        ],
        merged: None,
        merged_table_cut: None,
        cleaned: None,
        mesh: None,
        settings: serde_json::json!({}),
        notes: String::new(),
    };
    project::save(dir, &project)
}

/// Runs `--auto` steps.
pub struct Script {
    steps: VecDeque<String>,
    cooldown: u32,
    waiting_for_shot: Option<String>,
    /// Pointer events still to inject, one per frame (`drag`).
    pub pending_input: VecDeque<egui::Event>,
    /// Script-only overrides applied after `poll_updates` for deterministic UI screenshots.
    tracking_override: Option<scancraft_slam::TrackingState>,
    turntable_override: Option<scancraft_pipeline::TurntableState>,
}

impl Script {
    pub fn new(steps: &str) -> Self {
        // Steps with comma arguments (`drag:x,y,dx,dy`, `size:w,h`, `rclick:x,y`, `hover:x,y`):
        // re-join their arguments after splitting the steps.
        let mut list: Vec<String> = Vec::new();
        for part in steps.split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()) {
            match list.last_mut() {
                Some(last) if (last.starts_with("drag:") || last.starts_with("livebox:") || last.starts_with("aibox:") || last.starts_with("seldrag:")) && last.matches(',').count() < 3 => {
                    last.push(',');
                    last.push_str(&part);
                }
                Some(last) if last.starts_with("sellaso:") && last.matches(',').count() < 2 => {
                    last.push(',');
                    last.push_str(&part);
                }
                Some(last) if last.starts_with("selclick:") && last.matches(',').count() < 1 => {
                    last.push(',');
                    last.push_str(&part);
                }
                Some(last)
                    if (last.starts_with("size:")
                        || last.starts_with("rclick:")
                        || last.starts_with("hover:")
                        || last.starts_with("planetilt:")
                        || last.starts_with("wallrange:")
                        || last.starts_with("liveclick:")
                        || last.starts_with("liveexclude:")
                        || last.starts_with("aiclick:")
                        || last.starts_with("ainot:"))
                        && !last.contains(',') =>
                {
                    last.push(',');
                    last.push_str(&part);
                }
                Some(last) if last.starts_with("sor:") && !last.contains(',') => {
                    last.push(',');
                    last.push_str(&part);
                }
                Some(last) if last.starts_with("cropbox:") && last.matches(',').count() < 5 => {
                    last.push(',');
                    last.push_str(&part);
                }
                Some(last) if (last.starts_with("planepick:") || last.starts_with("cropface:") || last.starts_with("moveby:") || last.starts_with("turnby:")) && last.matches(',').count() < 2 => {
                    last.push(',');
                    last.push_str(&part);
                }
                _ => list.push(part),
            }
        }
        Script { steps: list.into(), cooldown: 60, waiting_for_shot: None, pending_input: VecDeque::new(), tracking_override: None, turntable_override: None }
    }

    /// Runs the next step on the next tick (tests).
    #[cfg(test)]
    pub(crate) fn skip_cooldown(&mut self) {
        self.cooldown = 0;
    }

    pub fn active(&self) -> bool {
        !self.steps.is_empty() || self.waiting_for_shot.is_some() || !self.pending_input.is_empty()
    }

    /// Queue a left-button drag from (x, y) by (dx, dy), points.
    fn queue_drag(&mut self, x: f32, y: f32, dx: f32, dy: f32) {
        let at = |t: f32| egui::pos2(x + dx * t, y + dy * t);
        let button = |pressed: bool, pos: egui::Pos2| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: egui::Modifiers::NONE };
        self.pending_input.push_back(egui::Event::PointerMoved(at(0.0)));
        self.pending_input.push_back(button(true, at(0.0)));
        for i in 1..=12 {
            self.pending_input.push_back(egui::Event::PointerMoved(at(i as f32 / 12.0)));
        }
        self.pending_input.push_back(button(false, at(1.0)));
    }

    /// Queue a right-button click at (x, y), points.
    fn queue_rclick(&mut self, x: f32, y: f32) {
        let pos = egui::pos2(x, y);
        let button = |pressed: bool| egui::Event::PointerButton { pos, button: egui::PointerButton::Secondary, pressed, modifiers: egui::Modifiers::NONE };
        self.pending_input.push_back(egui::Event::PointerMoved(pos));
        self.pending_input.push_back(button(true));
        self.pending_input.push_back(button(false));
    }

    fn apply_overrides(&self, app: &mut ScanCraftApp) {
        if let Some(state) = self.tracking_override {
            match app.tracking.as_mut() {
                Some(status) => status.state = state,
                None => {
                    app.tracking = Some(scancraft_slam::TrackingStatus {
                        state,
                        current_pose: Default::default(),
                        inliers: 0,
                        rmse_mm: 0.0,
                        total_points_fused: 0,
                        visibility_conflict: 0.0,
                        keyframe: None,
                        relocalized: false,
                        pose_without_points: false,
                        laser_calibrating: false,
                        laser_faint: false,
                        laser_progress: None,
                        room_light: false,
                        too_fast_to_fuse: false,
                        only_flat: false,
                        locating: false,
                        sides_alike: false,
                        pictures_unusable: false,
                        out_of_range: None,
                    });
                }
            }
        }
        if let Some(state) = self.turntable_override {
            app.turntable_state = Some(state);
        }
    }

    pub fn tick(&mut self, app: &mut ScanCraftApp, ctx: &egui::Context) {
        self.apply_overrides(app);
        if let Some(path) = &self.waiting_for_shot {
            let shot = ctx.input(|i| {
                i.raw.events.iter().find_map(|e| match e {
                    egui::Event::Screenshot { image, .. } => Some(image.clone()),
                    _ => None,
                })
            });
            if let Some(image) = shot {
                let [w, h] = image.size;
                let bytes: Vec<u8> = image.pixels.iter().flat_map(|c| c.to_array()).collect();
                match image::save_buffer(path, &bytes, w as u32, h as u32, image::ColorType::Rgba8) {
                    Ok(()) => log::info!("screenshot saved to {path}"),
                    Err(e) => log::error!("screenshot {path}: {e}"),
                }
                eprintln!("screenshot: {path}");
                self.waiting_for_shot = None;
                self.cooldown = 10;
            }
            ctx.request_repaint();
            return;
        }
        ctx.request_repaint();
        if self.cooldown > 0 {
            self.cooldown -= 1;
            return;
        }
        // Steps wait for jobs; during a capture only `wait`, `shot` and `stop` run.
        let capturing = !matches!(app.capture, Capture::Idle);
        let next = self.steps.front().map(|s| s.split(':').next().unwrap_or("").to_string()).unwrap_or_default();
        // A Clean preview being counted holds the steps too, so a screenshot shows its tint.
        app.refresh_proposal();
        if step_gate_holds(app, !self.pending_input.is_empty(), capturing, &next) {
            return;
        }
        let Some(step) = self.steps.pop_front() else { return };
        eprintln!("auto: {step} ({})", app.status);
        self.cooldown = 30;
        let (cmd, arg) = step.split_once(':').unwrap_or((step.as_str(), ""));
        match cmd {
            "stage" => {
                if let Some(s) = Stage::ALL.iter().find(|s| s.label().eq_ignore_ascii_case(arg)) {
                    app.stage = *s;
                    app.tool = None;
                }
            }
            "select" => {
                if let Ok(id) = arg.parse() {
                    app.selection = Some(Node::Pass(id));
                }
            }
            "selectnode" => {
                app.selection = match arg {
                    "merged" => Some(Node::Merged),
                    "mesh" => Some(Node::Mesh),
                    "device" => Some(Node::Device),
                    _ => None,
                };
            }
            "tool" => {
                let tool = match arg {
                    "connectip" => Some(Tool::ConnectIp),
                    "plane" | "planecut" => Some(Tool::PlaneCut),
                    "outliers" => Some(Tool::Outliers),
                    "strays" => Some(Tool::Strays),
                    "crop" => Some(Tool::Crop),
                    "select" => Some(Tool::SelectPoints),
                    "downsample" => Some(Tool::Downsample),
                    "isolate" => Some(Tool::IsolateObject),
                    "reconstruct" => Some(Tool::Reconstruct),
                    "smooth" => Some(Tool::Smooth),
                    "decimate" => Some(Tool::Decimate),
                    "fillholes" => Some(Tool::FillHoles),
                    "makesolid" => Some(Tool::MakeSolid),
                    "save" => Some(Tool::SaveProject),
                    "export" => Some(Tool::Export(app.settings.export_format)),
                    "pairs" => app.align_target().map(Tool::PointPairs),
                    "flip" => app.hand_target().map(Tool::Flip),
                    "moveturn" => app.hand_target().map(Tool::MoveTurn),
                    "twosides" => app.hand_target().map(Tool::TwoSides),
                    "datums" => Some(Tool::Datums),
                    "scale" => app.scale_target().map(Tool::Scale),
                    _ => None,
                };
                match tool {
                    // The ribbon opens a tool from its own stage; file tools (Save Project) open
                    // from the app bar and leave the stage alone.
                    Some(t) => {
                        if !t.is_file() {
                            app.stage = t.stage();
                        }
                        app.open_tool(t);
                    }
                    None => eprintln!("auto: unknown tool {arg}"),
                }
            }
            "closetool" => app.close_tool(),
            // Fill Holes: toggle the nth hole as listed (1 = the largest), or choose all / none.
            "hole" => {
                if let Ok(n) = arg.parse::<usize>() {
                    app.refresh_holes();
                    app.toggle_hole(n.saturating_sub(1));
                }
            }
            "holeall" => app.fill_all_holes(),
            "holekeep" => app.keep_all_holes(),
            // Make Solid: mark a place to keep open, "x,y,z[,radius]" in the project frame (as a
            // click there with the card's Keep open tool).
            "keepopen" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                if v.len() >= 3 {
                    let c = glam::Vec3::new(v[0], v[1], v[2]);
                    if app.solid_picking.is_none() {
                        app.start_solid_picking();
                    }
                    let site = app.solid_picking.as_ref().and_then(|p| scancraft_mesh::solid::keep_open_site(&p.points, c, v.get(3).copied().unwrap_or(0.0)));
                    match site {
                        Some(site) => app.solid_keep.push(crate::model::SolidKeepSite { centre: site.centre.to_array(), normal: site.normal.to_array(), radius_mm: site.radius_mm }),
                        None => eprintln!("auto: no points near {c:?}"),
                    }
                }
            }
            "toolapply" => {
                if let Some(t) = app.tool {
                    app.run_tool(t);
                }
            }
            "size" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                if let [w, h] = v[..] {
                    ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(egui::vec2(w, h)));
                }
            }
            "rename" => {
                if let Err(why) = app.rename_project(arg) {
                    eprintln!("rename refused: {why}");
                }
            }
            "edittab" => {
                if !app.begin_tab_rename() {
                    eprintln!("tab edit refused: {:?}", app.tab_rename_blocked());
                }
            }
            // The Save card's three fields (the card must be open for them to be seen).
            "savename" => app.settings.save_name = arg.to_string(),
            "savein" => app.settings.save_folder = arg.to_string(),
            "saveform" => app.settings.save_bundle = arg.eq_ignore_ascii_case("bundle"),
            "askquit" => app.close_prompt = Some(ClosePrompt::Quit),
            "align" => {
                if let Some(id) = app.align_target() {
                    app.align_auto(id);
                }
            }
            "alignall" => app.align_all(),
            "altnext" => app.next_placement(),
            // Types a wall thickness (mm; nothing: found by Align) on the card or the inspector.
            "wallthickness" => {
                if let Err(why) = app.type_wall_thickness(arg) {
                    log::warn!("wallthickness: {why}");
                }
            }
            "allswitch" => {
                if let Ok(id) = arg.parse() {
                    app.switch_align_all_placement(id);
                }
            }
            "alt" => {
                if let Ok(n) = arg.parse::<usize>() {
                    app.show_placement(n);
                }
            }
            "accept" => {
                if app.poses_preview.is_some() {
                    app.accept_poses();
                } else if app.orient_preview.is_some() {
                    app.accept_orient();
                } else {
                    app.accept_preview();
                }
            }
            "reject" => {
                if app.poses_preview.is_some() {
                    app.reject_poses();
                } else if app.orient_preview.is_some() {
                    app.reject_orient();
                } else {
                    app.discard_preview();
                }
            }
            "flipaxis" | "handfit" | "moveby" | "turnby" | "wallonto" | "wallmm" | "wallrange" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                match app.hand.as_mut() {
                    None => eprintln!("auto: {cmd} needs Flip, Move / Turn or Two Sides open"),
                    Some(h) => match (cmd, &v[..]) {
                        ("flipaxis", _) => {
                            if let Some(i) = ["long", "middle", "short"].iter().position(|n| *n == arg) {
                                h.flip_axis = i;
                            }
                        }
                        ("handfit", _) => h.fit = arg != "off",
                        ("moveby", [x, y, z]) => h.move_mm = [*x, *y, *z],
                        ("turnby", [x, y, z]) => h.turn_deg = [*x, *y, *z],
                        ("wallonto", _) => h.onto = arg.parse().ok(),
                        ("wallmm", [t]) => (h.wall_mm, h.wall_range) = (*t, false),
                        ("wallrange", [a, b]) => (h.wall_from_mm, h.wall_to_mm, h.wall_range) = (*a, *b, true),
                        _ => eprintln!("auto: {cmd}: cannot read {arg}"),
                    },
                }
            }
            "autoorient" => app.auto_orient(),
            "rejectorient" => app.reject_orient(),
            "datumtol" => {
                if let Ok(mm) = arg.parse::<f32>() {
                    app.set_datum_tolerance(mm);
                }
            }
            "datumkind" => {
                let kind = match arg {
                    "plane" => Some(crate::app::DatumKind::Plane),
                    "axis" => Some(crate::app::DatumKind::Axis),
                    "point" => Some(crate::app::DatumKind::Point),
                    _ => None,
                };
                if let Some(kind) = kind {
                    app.set_datum_kind(kind);
                }
            }
            "datumonto" => {
                if let Some((which, onto)) = arg.split_once(':') {
                    match which {
                        "plane" => {
                            let w = match onto {
                                "xy" => Some(scancraft_align::WorldPlane::XY),
                                "yz" => Some(scancraft_align::WorldPlane::YZ),
                                "zx" => Some(scancraft_align::WorldPlane::ZX),
                                _ => None,
                            };
                            if let Some(w) = w {
                                app.set_plane_onto(w);
                            }
                        }
                        "axis" => {
                            let w = match onto {
                                "x" => Some(scancraft_align::WorldAxis::X),
                                "y" => Some(scancraft_align::WorldAxis::Y),
                                "z" => Some(scancraft_align::WorldAxis::Z),
                                _ => None,
                            };
                            if let Some(w) = w {
                                app.set_axis_onto(w);
                            }
                        }
                        _ => {}
                    }
                }
            }
            "datumflip" => {
                let flip = app.datum_picking.as_ref().and_then(|d| match arg {
                    "plane" => d.plane.as_ref().map(|(.., f)| !f),
                    "axis" => d.axis.as_ref().map(|(.., f)| !f),
                    _ => None,
                });
                match (arg, flip) {
                    ("plane", Some(f)) => app.set_plane_flip(f),
                    ("axis", Some(f)) => app.set_axis_flip(f),
                    _ => {}
                }
            }
            "scaletrue" => {
                if let Some((i, mm)) = arg.split_once(':') {
                    if let (Ok(i), Ok(mm)) = (i.parse::<usize>(), mm.parse::<f32>()) {
                        app.set_scale_true(i, mm);
                    }
                }
            }
            "isolate" => {
                app.stage = Stage::Clean;
                app.open_tool(Tool::IsolateObject);
            }
            "onlypass" => {
                if let Ok(id) = arg.parse::<u32>() {
                    for p in &mut app.passes {
                        p.layer.visible = p.id == id;
                    }
                    if let Some(m) = &mut app.merged {
                        m.layer.visible = false;
                    }
                }
            }
            "aisegment" => {
                app.stage = Stage::Clean;
                app.open_tool(Tool::AiSegment);
            }
            // Clean's AI Object: the picture shown (from 0), and a click in it as fractions of its size.
            "aipicture" => app.select_ai_picture(arg.trim().parse().unwrap_or(0)),
            "aiclick" | "ainot" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                if let (&[nx, ny], Some((w, h))) = (&v[..], app.ai_picking.as_ref().map(|ai| ai.current_dimensions())) {
                    app.add_ai_pick(crate::ai_segment::ImagePick { x: nx * w as f32, y: ny * h as f32, positive: cmd == "aiclick", corner: None });
                }
            }
            "aibox" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                if let (&[x0, y0, x1, y1], Some((w, h))) = (&v[..], app.ai_picking.as_ref().map(|ai| ai.current_dimensions())) {
                    let (w, h) = (w as f32, h as f32);
                    app.add_ai_pick(crate::ai_segment::ImagePick { x: x0 * w, y: y0 * h, positive: true, corner: Some([x1 * w, y1 * h]) });
                }
            }
            // Scan's AI Object: Capture Only the Object / Everything, and the large picture.
            "onlyobject" => app.choose_only_object(!matches!(arg, "off" | "0" | "false")),
            "objectpicture" => {
                if arg == "off" {
                    app.close_object_picture();
                } else {
                    app.open_object_picture();
                }
            }
            "liveai" => {
                app.settings.live_ai_segment = !matches!(arg, "off" | "0" | "false");
                app.sync_live_ai_setting();
            }
            "liveclick" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                if let [nx, ny] = v[..] {
                    app.trigger_live_ai(crate::live_ai::LiveAction::Include { nx, ny });
                }
            }
            "liveexclude" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                if let [nx, ny] = v[..] {
                    app.trigger_live_ai(crate::live_ai::LiveAction::Exclude { nx, ny });
                }
            }
            "livebox" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                if let [nx0, ny0, nx1, ny1] = v[..] {
                    app.trigger_live_ai(crate::live_ai::LiveAction::Box { nx0, ny0, nx1, ny1 });
                }
            }
            "livereset" => app.reset_live_ai_mask(),
            "aipack" => {
                app.refresh_ai_status();
                app.ai_pack_modal = true;
            }
            "closeaipack" => app.ai_pack_modal = false,
            // The Settings window (`ui_settings.rs`): `settings[:<section>]` opens it (sections:
            // projects, scanning, export, ai), `settingsclose` closes it, `setting:<key>:<value>`
            // sets one setting as the window does (keys: project_folder, project_form,
            // bundle_contents, unpack_folder, record_raw, scanner_ip, marker_candidates,
            // marker_map_dir, export_folder, export_format; values: a folder path, on/off,
            // folder/bundle, a format name like stl_mesh, or for bundle_contents
            // `<item>:on|off` with the item's enum name), `settingreset:<key>` resets one.
            "settings" => {
                let section = crate::app_settings::SettingsSection::from_name(arg).unwrap_or(crate::app_settings::SettingsSection::Projects);
                app.open_settings(section);
            }
            "settingsclose" => app.close_settings(),
            "setting" => {
                let (key, value) = arg.split_once(':').unwrap_or((arg, ""));
                match crate::app_settings::SettingKey::from_name(key) {
                    Some(k) => set_setting_step(app, k, value),
                    None => eprintln!("auto: unknown setting {key}"),
                }
            }
            "settingreset" => match crate::app_settings::SettingKey::from_name(arg) {
                Some(k) => k.reset(app),
                None => eprintln!("auto: unknown setting {arg}"),
            },
            "keep" => app.run_tool(Tool::IsolateObject),
            "pairs" => {
                if let Some(id) = app.align_target() {
                    app.stage = Stage::Align;
                    app.open_tool(Tool::PointPairs(id));
                }
            }
            "start" => {
                app.stage = Stage::Scan;
                app.start_scan();
            }
            "stop" => app.stop_scan(),
            "markermap" => {
                let (what, value) = arg.split_once(':').unwrap_or((arg, ""));
                match what {
                    "dir" => app.marker_maps = crate::app::marker_map_ops::MarkerMaps::open(std::path::PathBuf::from(value)),
                    "name" => app.marker_maps.next_name = value.to_string(),
                    "capture" => {
                        app.stage = Stage::Scan;
                        app.capture_marker_map();
                    }
                    "use" => {
                        let id = value.parse::<usize>().ok().and_then(|n| n.checked_sub(1)).and_then(|i| app.marker_maps.maps.get(i)).map(|m| m.id.clone());
                        app.choose_marker_map(id);
                    }
                    "import" => app.import_revo_markers(std::path::Path::new(value)),
                    "delete" => app.marker_maps.confirm_delete = app.marker_maps.chosen.clone(),
                    "reload" => app.marker_maps.reload(),
                    other => eprintln!("auto: unknown markermap step {other}"),
                }
                eprintln!("auto: marker maps {:?}, chosen {:?}", app.marker_maps.maps.iter().map(|m| (m.name.as_str(), m.len())).collect::<Vec<_>>(), app.marker_maps.chosen);
            }
            // Continue Pass on the newest pass (a Stop then Continue for hardware checks).
            "continue" => {
                if let Some(id) = app.passes.iter().map(|p| p.id).max() {
                    app.stage = Stage::Scan;
                    app.continue_scan(id);
                }
            }
            // `mode:<light>/<tracking>/<object>` by their enum names, any case (e.g.
            // `mode:crosslines/marker/general`): sets the scan mode for hardware checks without
            // the menus; the start itself still goes through the driver's capability check.
            "mode" => {
                fn pick<T: Copy + std::fmt::Debug>(list: &[T], name: Option<&str>) -> Option<T> {
                    let name = name?.trim();
                    list.iter().copied().find(|v| format!("{v:?}").eq_ignore_ascii_case(name))
                }
                let mut it = arg.split('/');
                let c = app.mode_choice();
                let choice = crate::scan_modes::Choice {
                    light: pick(&crate::scan_modes::LIGHTS, it.next()).unwrap_or(c.light),
                    tracking: pick(&crate::scan_modes::TRACKING, it.next()).unwrap_or(c.tracking),
                    object: pick(&crate::scan_modes::OBJECTS, it.next()).unwrap_or(c.object),
                };
                app.set_mode_choice(choice);
                eprintln!("auto: mode {:?} {:?} {:?}", choice.light, choice.tracking, choice.object);
            }
            // The Scan Setup dialog (`ui_setup.rs`): `scansetup` opens it, `closesetup` closes it,
            // `setuptile:<tracking|light|object>:<name>` picks a tile as a click does (a greyed
            // tile does nothing), `setupfix:<tracking|light|object>:<name>` takes the fix a greyed
            // tile offers, `setupdetail:<0.3|0.5|1.0>`, `setupmotion:<handheld|turntable|step>`,
            // `setupcolour:<on|off>`, `setupreset` (the notice's Reset), `setupstart` (the
            // dialog's Start Capture), `space` (what Space does), and the pass strip:
            // `strip:<continue|same|other>`.
            "scansetup" => {
                app.stage = Stage::Scan;
                app.open_setup();
            }
            "closesetup" => app.close_setup(),
            "setupscroll" => app.setup_scroll = arg.parse().ok(),
            "cardscroll" => app.card_scroll = arg.parse().ok(),
            "setuptile" | "setupfix" => {
                let (field, name) = arg.split_once(':').unwrap_or((arg, ""));
                if let Err(e) = setup_tile(app, cmd == "setupfix", field, name) {
                    eprintln!("auto: {cmd}: {e}");
                }
            }
            "setupdetail" => {
                use scancraft_driver::AccuracyPreset::*;
                match arg {
                    "0.3" => app.scan_config.accuracy = HighDetail,
                    "0.5" => app.scan_config.accuracy = Standard,
                    "1.0" | "1" => app.scan_config.accuracy = FastPreview,
                    other => eprintln!("auto: setupdetail {other}?"),
                }
            }
            "setupmotion" => {
                use scancraft_driver::TurntableMode::*;
                match arg {
                    "auto" => app.set_motion(Auto),
                    "handheld" => app.set_motion(HandheldFreeform),
                    "turntable" | "continuous" => app.set_motion(TurntableContinuous),
                    "step" => app.set_motion(TurntableStep),
                    other => eprintln!("auto: setupmotion {other}?"),
                }
            }
            "setupcolour" | "setupcolor" => app.set_record_colour(arg == "on"),
            "setupmore" => app.setup_more_open = arg == "open" || arg == "on",
            "setupdetails" => app.setup_details_open = arg == "open" || arg == "on",
            "setupreset" => {
                app.reset_to_preset();
                app.setup_notice = None;
            }
            "setupstart" => {
                app.close_setup();
                app.stage = Stage::Scan;
                app.start_scan();
            }
            "space" => {
                app.stage = Stage::Scan;
                app.start_scan_from_ui();
            }
            "strip" => match arg {
                "continue" => app.continue_last(),
                "same" => app.new_pass_same_settings(),
                "other" => app.new_pass_other_settings(),
                other => eprintln!("auto: strip {other}?"),
            },
            // Real scanners (hardware checks): search, connect to the first one found (a USB
            // scanner is listed before Wi-Fi), preview on / off, disconnect.
            "discover" => app.discover(),
            // `connect:<text>` picks the first device whose model or transport contains the text.
            "connect" => app.connect_discovered_matching(arg),
            "preview" => app.start_preview(),
            "stoppreview" => app.stop_preview(),
            "disconnect" => app.disconnect(),
            "wifi" => {
                app.scanner_wifi.open_request = true;
                app.read_scanner_wifi();
            }
            "save" => app.save_project(std::path::PathBuf::from(arg)),
            "import" => app.import_scan(std::path::PathBuf::from(arg)),
            "addproject" => app.add_project(std::path::PathBuf::from(arg)),
            "metres" => app.run_toast_action(),
            "wholescene" => app.settings.whole_scene = arg == "on",
            "refine" => app.refine_all(),
            "merge" => app.merge_passes(),
            "fit" => app.fit_view(),
            "wait" => self.cooldown = arg.parse().unwrap_or(30),
            "drag" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                if let [x, y, dx, dy] = v[..] {
                    self.queue_drag(x, y, dx, dy);
                }
            }
            "rclick" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                if let [x, y] = v[..] {
                    self.queue_rclick(x, y);
                }
            }
            "hover" => {
                let v: Vec<f32> = arg.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                if let [x, y] = v[..] {
                    self.pending_input.push_back(egui::Event::PointerMoved(egui::pos2(x, y)));
                }
            }
            "shot" | "shotdistance" => {
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::default()));
                self.waiting_for_shot = Some(arg.to_string());
            }
            // Display options > Show marker candidates (the grey circles); the preference itself, so a later
            // save in the same run keeps it:
            // `candidates` or `candidates:on` shows them, `candidates:off` hides them again.
            "candidates" => app.prefs.show_marker_candidates = !matches!(arg, "off" | "0" | "false"),
            "cameraview" => {
                app.inset_view_manual = true;
                match arg.to_ascii_lowercase().as_str() {
                    "ir" => app.inset_view = crate::app::InsetView::Ir,
                    "depth" => app.inset_view = crate::app::InsetView::Depth,
                    "color" | "colour" => app.inset_view = crate::app::InsetView::Color,
                    other => eprintln!("auto: cameraview {other}?"),
                }
            }
            // Capture Focus: `peek` opens the Browser overlay over the 3D view, `peek:off` closes it.
            "peek" => app.browser_peek = arg != "off",
            // Capture Focus: the second feed, `second:ir|depth|colour|off`.
            "second" => match arg.to_ascii_lowercase().as_str() {
                "off" => app.inset_secondary_off = true,
                "ir" | "depth" | "color" | "colour" => {
                    app.inset_secondary_off = false;
                    app.inset_secondary = Some(match arg.to_ascii_lowercase().as_str() {
                        "ir" => crate::app::InsetView::Ir,
                        "depth" => crate::app::InsetView::Depth,
                        _ => crate::app::InsetView::Color,
                    });
                }
                other => eprintln!("auto: second {other}?"),
            },
            "tracking" => {
                match arg.to_ascii_lowercase().as_str() {
                    "lost" => self.tracking_override = Some(scancraft_slam::TrackingState::Lost),
                    "slow" => self.tracking_override = Some(scancraft_slam::TrackingState::Slow),
                    "ok" | "tracking" => self.tracking_override = Some(scancraft_slam::TrackingState::Tracking),
                    "clear" | "off" | "none" => self.tracking_override = None,
                    other => eprintln!("auto: tracking {other}?"),
                }
                self.apply_overrides(app);
            }
            "turntable" => {
                match arg.to_ascii_lowercase().as_str() {
                    "nosupport" | "notable" => self.turntable_override = Some(scancraft_pipeline::TurntableState::NoSupport),
                    "clear" | "off" | "none" => self.turntable_override = None,
                    other => eprintln!("auto: turntable {other}?"),
                }
                self.apply_overrides(app);
            }
            "newtab" => app.new_tab(),
            "open" => app.open_project(std::path::PathBuf::from(arg)),
            // The open tool's primary button (Apply / Fill / Make Solid …).
            "apply" => {
                if let Some(tool) = app.tool {
                    app.run_tool(tool);
                }
            }
            "history" => app.show_history = !app.show_history,
            // The inspector card for the selected pass / Merged model / frame (`inspector:off`
            // closes it); the Scan stage's AI Object card; the Connect stage's scanner details.
            "inspector" => app.inspector_open = arg != "off",
            "aimask" => app.ai_mask_open = arg != "off",
            "scannerdetails" => app.scanner_card_open = arg != "off",
            "undo" => app.undo(),
            "recordsim" => app.record_simulator = arg != "off",
            "trackagain" => {
                if let Some(id) = arg.parse().ok().or_else(|| app.passes.last().map(|p| p.id)) {
                    app.open_track_again(id);
                }
            }
            "trackset" => {
                let (what, value) = arg.split_once(':').unwrap_or((arg, ""));
                if !app.track_again.as_mut().is_some_and(|c| c.set_option(what, value)) {
                    eprintln!("auto: Track Again does not take {arg} here");
                }
            }
            "trackrun" => app.run_track_again(),
            "trackcancel" => app.cancel_track_again(),
            "trackview" => app.set_track_view(match arg {
                "old" => TrackView::Old,
                "both" => TrackView::Both,
                _ => TrackView::New,
            }),
            "trackreplace" => app.replace_with_tracked(),
            "trackkeep" => app.keep_both_tracked(),
            "trackreject" => app.reject_tracked(),
            "checkpass" => {
                if let Some(id) = arg.parse().ok().or_else(|| app.passes.last().map(|p| p.id)) {
                    app.open_check_pass(id);
                }
            }
            "checkrun" => app.run_check_pass(),
            "checkcancel" => app.cancel_check_pass(),
            "checkview" => app.set_check_view(match arg {
                "before" => crate::app::CheckView::Before,
                "both" => crate::app::CheckView::Both,
                _ => crate::app::CheckView::New,
            }),
            "usecheck" => app.use_check_result(),
            "checkreject" | "rejectcheck" => app.reject_check(),
            "checkfault" => {
                let deg: f32 = arg.parse().unwrap_or(6.0);
                if let Some(id) = app.passes.last().map(|p| p.id) {
                    app.dev_turn_last_third(id, deg);
                }
            }
            "leftovers" => app.check_leftovers(),
            "recover" => {
                if app.orphan_captures.is_empty() {
                    app.recover_unsaved_passes();
                } else {
                    app.recover_orphan_captures();
                }
            }
            "removeplane" => {
                app.stage = Stage::Clean;
                app.run_tool(Tool::PlaneCut);
            }
            "planefind" => app.plane_find_table(),
            "planeoffset" => {
                if let (Ok(mm), Some(s)) = (arg.parse::<f32>(), app.plane_cut.as_mut()) {
                    s.offset_mm = mm.clamp(-crate::plane_cut::OFFSET_LIMIT_MM, crate::plane_cut::OFFSET_LIMIT_MM);
                    app.refresh_plane_count();
                }
            }
            "planetilt" => {
                let v: Vec<f32> = arg.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                if let (2, Some(s)) = (v.len(), app.plane_cut.as_mut()) {
                    let lim = crate::plane_cut::TILT_LIMIT_DEG;
                    s.tilt_x_deg = v[0].clamp(-lim, lim);
                    s.tilt_y_deg = v[1].clamp(-lim, lim);
                    app.refresh_plane_count();
                }
            }
            "planeflip" => {
                if let Some(s) = app.plane_cut.as_mut() {
                    s.flip();
                    app.refresh_plane_count();
                }
            }
            "planemargin" => {
                if let Ok(mm) = arg.parse::<f32>() {
                    app.settings.plane_margin_mm = mm.clamp(0.0, 3.0);
                    app.refresh_plane_count();
                }
            }
            "planeisolate" => app.settings.plane_isolate = arg != "off",
            "planepick" => {
                let v: Vec<f32> = arg.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                if v.len() == 3 {
                    app.plane_pick(Vec3::new(v[0], v[1], v[2]));
                }
            }
            "chooseobject" => {
                if matches!(app.toast_action, Some(crate::app::ToastAction::ChooseObject(_))) {
                    app.run_toast_action();
                }
            }
            "outliers" => {
                app.stage = Stage::Clean;
                app.run_tool(Tool::Outliers);
            }
            "strays" => {
                app.stage = Stage::Clean;
                app.run_tool(Tool::Strays);
            }
            "sor" => {
                let v: Vec<f32> = arg.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                if let [k, sigma] = v[..] {
                    app.settings.sor_neighbors = (k as usize).clamp(4, 48);
                    app.settings.sor_std_dev = sigma.clamp(0.5, 5.0);
                }
            }
            "strayslaser" => app.settings.strays_laser_only = arg != "off",
            "voxel" => {
                if let Ok(mm) = arg.parse::<f32>() {
                    app.settings.voxel_mm = mm.clamp(0.2, 5.0);
                }
            }
            "cropbox" => {
                let v: Vec<f32> = arg.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                if let [a, b, c, d, e, f] = v[..] {
                    app.settings.crop_min = [a.min(d), b.min(e), c.min(f)];
                    app.settings.crop_max = [a.max(d), b.max(e), c.max(f)];
                }
            }
            "cropface" => {
                let parts: Vec<&str> = arg.split(',').map(str::trim).collect();
                if let [axis, side, mm] = parts[..] {
                    let axis = match axis {
                        "x" => Some(0),
                        "y" => Some(1),
                        "z" => Some(2),
                        _ => None,
                    };
                    if let (Some(axis), Ok(mm)) = (axis, mm.parse::<f32>()) {
                        app.move_crop_face(axis, side == "max", mm);
                    }
                }
            }
            "resetcleaning" => app.reset_cleaning(),
            "keepwhole" => {
                if let Ok(id) = arg.parse() {
                    app.keep_whole_pass(id);
                }
            }
            // Select Points: marking and applying (the steps wait until the view cache is ready).
            "selmode" => {
                if let Some(s) = app.select.as_mut() {
                    s.mode = match arg {
                        "lasso" => crate::app_select::MarkMode::Lasso,
                        "rectangle" => crate::app_select::MarkMode::Rectangle,
                        "piece" => crate::app_select::MarkMode::Piece,
                        _ => crate::app_select::MarkMode::Brush,
                    };
                }
            }
            "selbrush" => {
                if let Ok(px) = arg.parse::<f32>() {
                    app.set_select_brush_px(px);
                }
            }
            "selfront" => {
                if let Some(s) = app.select.as_mut() {
                    s.front_only = arg != "off";
                }
            }
            "seldepth" => {
                if let (Ok(mm), Some(s)) = (arg.parse::<f32>(), app.select.as_mut()) {
                    s.depth_mm = mm.clamp(*crate::select::LAYER_RANGE_MM.start(), *crate::select::LAYER_RANGE_MM.end());
                }
            }
            "selgoes" => {
                if let Some(s) = app.select.as_mut() {
                    s.goes = if arg == "else" { crate::removal::Goes::EverythingElse } else { crate::removal::Goes::Marked };
                }
            }
            "selaction" => {
                if let Some(s) = app.select.as_mut() {
                    s.action = match arg {
                        "flatten" => crate::removal::SelectAction::Flatten,
                        "smooth" => crate::removal::SelectAction::Smooth,
                        "fill" => crate::removal::SelectAction::Fill,
                        _ => crate::removal::SelectAction::Delete,
                    };
                }
            }
            "selsurface" => {
                if let Some(s) = app.select.as_mut() {
                    s.surface = match arg {
                        "plane" => scancraft_align::repair::FlatSurface::Plane,
                        "cylinder" => scancraft_align::repair::FlatSurface::Cylinder,
                        _ => scancraft_align::repair::FlatSurface::Auto,
                    };
                }
            }
            "selstrength" => {
                if let (Ok(n), Some(s)) = (arg.parse::<u32>(), app.select.as_mut()) {
                    s.strength = n.clamp(1, 6);
                }
            }
            "selwidest" => {
                if let (Ok(mm), Some(s)) = (arg.parse::<f32>(), app.select.as_mut()) {
                    s.widest_mm = mm.clamp(1.0, 30.0);
                }
            }
            "seldrag" => {
                let (arg, erase) = arg.strip_suffix(":shift").map_or((arg, false), |a| (a, true));
                let v: Vec<f32> = arg.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                if let [x, y, dx, dy] = v[..] {
                    app.select_begin_drag([x, y], erase);
                    for i in 1..=12 {
                        let t = i as f32 / 12.0;
                        app.select_drag_to([x + dx * t, y + dy * t]);
                    }
                    app.select_end_drag();
                }
            }
            "sellaso" => {
                let (arg, erase) = arg.strip_suffix(":shift").map_or((arg, false), |a| (a, true));
                let v: Vec<f32> = arg.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                if let [x, y, r] = v[..] {
                    app.select_begin_drag([x + r, y], erase);
                    for i in 1..=16 {
                        let a = i as f32 / 16.0 * std::f32::consts::TAU;
                        app.select_drag_to([x + r * a.cos(), y + r * a.sin()]);
                    }
                    app.select_end_drag();
                }
            }
            "selclick" => {
                let (arg, erase) = arg.strip_suffix(":shift").map_or((arg, false), |a| (a, true));
                let v: Vec<f32> = arg.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                if let [x, y] = v[..] {
                    app.select_click([x, y], erase);
                }
            }
            "selgrow" => app.select_grow(),
            "selshrink" => app.select_shrink(),
            "selinvert" => app.select_invert(),
            "selclear" => app.select_clear(),
            "selundo" => {
                app.select_undo_stroke();
            }
            "selapply" => app.apply_select(),
            "tab" => {
                if let Ok(i) = arg.parse() {
                    app.switch_tab(i);
                }
            }
            "closetab" => {
                if let Ok(i) = arg.parse() {
                    app.request_close_tab(i);
                }
            }
            "quit" => {
                // A script never waits for the unsaved-changes question.
                app.quit_confirmed = true;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close)
            }
            other => eprintln!("auto: unknown step {other}"),
        }
    }
}

/// `set_setting_step`: sets one Settings window value from a script step, as the window's
/// control does (a folder path goes through the same validation and create offer).
fn set_setting_step(app: &mut ScanCraftApp, key: crate::app_settings::SettingKey, value: &str) {
    use crate::app_settings::{export_format_from_name, FolderSetting, SettingKey};
    // Show the section the setting is in, so a screenshot step sees it.
    if app.settings_window.open {
        app.settings_window.section = key.section();
    }
    let on = !matches!(value.trim(), "off" | "0" | "false" | "no");
    match key {
        SettingKey::ProjectFolder => app.apply_folder_path(FolderSetting::ProjectFolder, value),
        SettingKey::UnpackFolder => app.apply_folder_path(FolderSetting::UnpackFolder, value),
        SettingKey::MarkerMapFolder => app.apply_folder_path(FolderSetting::MarkerMapFolder, value),
        SettingKey::ExportFolder => app.apply_folder_path(FolderSetting::ExportFolder, value),
        SettingKey::ProjectForm => {
            app.prefs.default_project_bundle = match value.trim() {
                "bundle" => Some(true),
                "folder" => Some(false),
                _ => None,
            };
            app.save_prefs();
        }
        SettingKey::RecordRaw => app.set_record_raw(on),
        SettingKey::ScannerIp => app.set_scanner_ip(value),
        SettingKey::MarkerCandidates => app.set_show_marker_candidates(on),
        SettingKey::ExportFormat => app.set_export_format_default(export_format_from_name(value)),
        SettingKey::BundleContents => {
            let (item, on) = value.split_once(':').unwrap_or((value, "on"));
            let name = item.trim();
            let item = scancraft_io::bundle::Item::ALL.into_iter().find(|i| format!("{i:?}").eq_ignore_ascii_case(name));
            match item {
                Some(item) => app.set_bundle_item(item, !matches!(on.trim(), "off" | "0" | "false")),
                None => eprintln!("auto: unknown bundle item {name}"),
            }
        }
    }
}

/// `setuptile` / `setupfix`: pick the option of the Scan Setup named `name` (an enum name, any
/// case) in row `field`, as a click on its tile does. A greyed tile is refused unless `fix`
/// (the "→ Switch ..." link of the tile), which needs the tile to offer one.
fn setup_tile(app: &mut ScanCraftApp, fix: bool, field: &str, name: &str) -> Result<(), String> {
    use crate::scan_modes::{self, Field};
    fn find<T: Copy + std::fmt::Debug>(list: &[crate::scan_modes::OptionState<T>], name: &str) -> Option<crate::scan_modes::OptionState<T>> {
        list.iter().find(|o| format!("{:?}", o.value).eq_ignore_ascii_case(name.trim())).cloned()
    }
    let c = app.mode_choice();
    let opts = scan_modes::options_scan_first(app.modes(), c);
    let (f, next, ok) = match field {
        "tracking" => {
            let o = find(&opts.tracking, name).ok_or("no such tracking mode here")?;
            (Field::Tracking, Choice { tracking: o.value, ..c }, o.enabled() || (fix && o.fix.is_some()))
        }
        "light" | "scan" => {
            let o = find(&opts.lights, name).ok_or("no such scan mode here")?;
            (Field::Light, Choice { light: o.value, ..c }, o.enabled() || (fix && o.fix.is_some()))
        }
        "object" => {
            let o = find(&opts.objects, name).ok_or("no such object preset here")?;
            (Field::Object, Choice { object: o.value, ..c }, o.enabled() || (fix && o.fix.is_some()))
        }
        other => return Err(format!("unknown row {other}")),
    };
    if !ok {
        return Err(format!("{name} is greyed out{}", if fix { " and offers no fix" } else { "" }));
    }
    app.choose_mode(f, next);
    Ok(())
}

/// Whether the next script step must wait: input pending, a job, a proposal, a capture (only
/// `wait` / `shot` / `stop` / `drag` / live mask actions and opening / closing the Scan Setup run then), or discovery / connect /
/// preview start. `continue` and `strip` also wait while a stopped pass is still being finished.
/// While Track Again, a recovery or a Check Pass runs, its cancel, `wait` and `shot` go on.
fn step_gate_holds(app: &mut ScanCraftApp, input_pending: bool, capturing: bool, next: &str) -> bool {
    input_pending
        || (app.busy.is_some()
            && !((app.track_again_run().is_some() && matches!(next, "trackcancel" | "wait" | "shot"))
                || (app.check_pass_run().is_some() && matches!(next, "checkcancel" | "wait" | "shot"))))
        || app.proposal_pending()
        || app.device_op_pending()
        || (!app.pending_final.is_empty() && matches!(next, "continue" | "strip"))
        // Select Points: a stroke job holds every step (a screenshot shows its result); the
        // marking steps wait until the view cache is ready for the current camera.
        || (app.tool == Some(crate::model::Tool::SelectPoints) && app.select.as_ref().is_some_and(|s| s.stroke_job.is_some()))
        || (app.tool == Some(crate::model::Tool::SelectPoints)
            && matches!(next, "seldrag" | "sellaso" | "selclick" | "selgrow" | "selshrink" | "selundo")
            && !app.select_ready())
        || (next == "shotdistance" && (!(app.previewing || capturing) || !app.distance_histogram.as_ref().is_some_and(|h| h.has_samples())))
        || (capturing && !matches!(next, "wait" | "shot" | "shotdistance" | "stop" | "drag" | "liveai" | "onlyobject" | "objectpicture" | "liveclick" | "liveexclude" | "livebox" | "livereset" | "scansetup" | "closesetup" | "setupscroll" | "hover" | "cameraview" | "candidates" | "tracking" | "turntable" | "peek" | "second" | "settings" | "settingsclose" | "setting" | "settingreset"))
}

#[cfg(test)]
mod tests {
    use super::Script;

    #[test]
    fn steps_with_comma_arguments_stay_whole() {
        let s = Script::new("size:1600,1000,cropface:z,max,3,sor:12,3,cropbox:-1,-2,-3,4,5,6,planepick:1,2,3,drag:1,2,3,4,moveby:1,-2,3.5,turnby:0,10,-5,wallrange:2,4,wallmm:3,wait:5");
        let steps: Vec<&str> = s.steps.iter().map(String::as_str).collect();
        assert_eq!(steps, ["size:1600,1000", "cropface:z,max,3", "sor:12,3", "cropbox:-1,-2,-3,4,5,6", "planepick:1,2,3", "drag:1,2,3,4", "moveby:1,-2,3.5", "turnby:0,10,-5", "wallrange:2,4", "wallmm:3", "wait:5"]);
    }

    #[test]
    fn the_step_gate_holds_while_discovery_connect_or_preview_start_run() {
        let mut app = crate::app::ScanCraftApp::new(std::sync::Arc::new(tokio::runtime::Runtime::new().unwrap()), crate::app::StartConnection::None, None);
        assert!(!super::step_gate_holds(&mut app, false, false, "connect"));
        for flag in 0..3 {
            app.discovering = flag == 0;
            app.connecting = flag == 1;
            app.preview_starting = flag == 2;
            assert!(super::step_gate_holds(&mut app, false, false, "connect"), "flag {flag}");
        }
        app.preview_starting = false;
        assert!(!super::step_gate_holds(&mut app, false, false, "connect"));
    }

    #[test]
    fn track_again_steps_wait_for_the_run_but_cancel_and_screenshots_do_not() {
        let mut app = crate::app::ScanCraftApp::new(std::sync::Arc::new(tokio::runtime::Runtime::new().unwrap()), crate::app::StartConnection::None, None);
        app.busy = Some("Tracking Pass 1 again".into());
        assert!(super::step_gate_holds(&mut app, false, false, "shot"), "another job holds every step");
        app.fake_track_again_run();
        for step in ["trackcancel", "wait", "shot"] {
            assert!(!super::step_gate_holds(&mut app, false, false, step), "{step} runs meanwhile");
        }
        for step in ["trackreplace", "trackkeep", "trackreject", "trackview", "start", "undo"] {
            assert!(super::step_gate_holds(&mut app, false, false, step), "{step} waits for the result");
        }
    }

    #[test]
    fn check_pass_steps_wait_for_the_run_but_cancel_and_screenshots_do_not() {
        let mut app = crate::app::ScanCraftApp::new(std::sync::Arc::new(tokio::runtime::Runtime::new().unwrap()), crate::app::StartConnection::None, None);
        app.busy = Some("Checking Pass 1".into());
        assert!(super::step_gate_holds(&mut app, false, false, "shot"), "another job holds every step");
        app.fake_check_pass_run();
        for step in ["checkcancel", "wait", "shot"] {
            assert!(!super::step_gate_holds(&mut app, false, false, step), "{step} runs meanwhile");
        }
        for step in ["usecheck", "checkreject", "rejectcheck", "checkview", "checkrun", "start", "undo"] {
            assert!(super::step_gate_holds(&mut app, false, false, step), "{step} waits for the result");
        }
    }

    #[test]
    fn live_ai_steps_are_allowed_during_capture_and_update_state() {
        let mut app = crate::app::ScanCraftApp::new(std::sync::Arc::new(tokio::runtime::Runtime::new().unwrap()), crate::app::StartConnection::None, None);
        for step in ["liveai", "liveclick", "liveexclude", "livebox", "livereset"] {
            assert!(!super::step_gate_holds(&mut app, false, true, step), "{step} should not be blocked during capture");
        }
        assert!(super::step_gate_holds(&mut app, false, true, "merge"));

        let ctx = eframe::egui::Context::default();
        let mut script = Script::new("liveai,liveclick:0.4,0.5,liveexclude:0.8,0.5,livebox:0.1,0.2,0.7,0.8,livereset,liveai:off");
        assert_eq!(script.steps.len(), 6, "{:?}", script.steps);
        while script.active() {
            script.cooldown = 0;
            script.tick(&mut app, &ctx);
        }
        assert!(!app.settings.live_ai_segment);
        assert!(!app.live_ai.is_enabled());
    }

    #[test]
    fn scan_state_screenshot_steps_work_during_capture() {
        let mut app = crate::app::ScanCraftApp::new(std::sync::Arc::new(tokio::runtime::Runtime::new().unwrap()), crate::app::StartConnection::None, None);
        for step in ["cameraview", "candidates", "tracking", "turntable", "peek", "second"] {
            assert!(!super::step_gate_holds(&mut app, false, true, step), "{step} should run during capture");
        }
        let ctx = eframe::egui::Context::default();
        let mut script = Script::new("cameraview:color,candidates,tracking:lost,turntable:nosupport,peek,second:off");
        while script.active() {
            script.cooldown = 0;
            script.tick(&mut app, &ctx);
        }
        assert_eq!(app.inset_view, crate::app::InsetView::Color);
        assert_eq!(app.tracking.as_ref().map(|s| s.state), Some(scancraft_slam::TrackingState::Lost));
        assert_eq!(app.turntable_state, Some(scancraft_pipeline::TurntableState::NoSupport));
        assert!(app.browser_peek && app.inset_secondary_off && app.inset_view_manual);
        assert!(app.prefs.show_marker_candidates, "candidates (no argument) shows the grey circles");
        let mut script = Script::new("candidates:off");
        while script.active() {
            script.cooldown = 0;
            script.tick(&mut app, &ctx);
        }
        assert!(!app.prefs.show_marker_candidates);
    }

    #[test]
    fn settings_steps_open_the_window_set_values_and_reset() {
        let mut app = crate::app::ScanCraftApp::new(std::sync::Arc::new(tokio::runtime::Runtime::new().unwrap()), crate::app::StartConnection::None, None);
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("scancraft-dev-settings-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        app.prefs_path = Some(dir.join("settings.json"));
        app.prefs_baseline = app.prefs.clone();
        let ctx = eframe::egui::Context::default();
        let mut script = Script::new("settings:scanning,setting:scanner_ip:192.168.1.20,setting:record_raw:off,settingreset:record_raw,settingsclose");
        while script.active() {
            script.cooldown = 0;
            script.tick(&mut app, &ctx);
        }
        assert!(!app.settings_window.open, "settingsclose closed the window");
        assert_eq!(app.prefs.scanner_ip, "192.168.1.20");
        assert!(app.prefs.record_raw, "the reset brought the default back");
        let on_disk = crate::storage::Prefs::load(app.prefs_path.as_ref().unwrap());
        assert_eq!(on_disk.scanner_ip, "192.168.1.20", "stored at once");
        assert!(on_disk.record_raw);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
