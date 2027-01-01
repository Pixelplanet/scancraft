//! The full-bleed 3D view and everything floating over it: the ribbon cards, the navigation bar,
//! the axis triad, the camera view and the status pill (SolidCraft's floating layout).

use std::sync::Arc;
use std::time::Duration;

use eframe::egui::{self, Margin, Rect, Sense, pos2, vec2};
use scancraft_render::{CameraPreset, CutView, FreeView, GridSpec, MeshLayer as GpuMeshLayer, MeshShading, PointLayer, PointShading, SceneFrame};
use scancraft_ui::kit::{self, Cards, NavButton, NavKind, Surface, TriadPick};
use scancraft_ui::{Tokens, fonts};

use crate::app::{Capture, NavTool, ScanCraftApp, Tone};
use crate::ui_panels;

const TRIAD_RADIUS: f32 = 44.0;
/// Default width of the camera view's image, points (5:4 like the IR and colour images). The
/// view is one column: header, settings, image, legend.
pub const INSET_DEFAULT_W: f32 = 288.0;
pub(crate) const INSET_MIN_W: f32 = 220.0;
pub(crate) const INSET_MAX_W: f32 = 400.0;
const GAUGE_W: f32 = 26.0;
/// Height of the camera view's header row.
const INSET_HEADER_H: f32 = 26.0;
/// Settings block height assumed before it was first drawn.
const INSET_CONTROLS_H_GUESS: f32 = 140.0;
/// Inner margin left and right of the settings block.
const INSET_SETTINGS_MARGIN: f32 = 4.0;
/// Height of the marker legend under the camera image.
const MARKER_LEGEND_H: f32 = 22.0;
/// Width of the settings column to the right of the camera image (side-by-side layout), including
/// its inner margin. Narrow enough that every row of the laser modes still has a slider.
pub(crate) const SIDE_SETTINGS_W: f32 = 234.0;
/// Gap between the image column and the settings column.
const SIDE_GAP: f32 = 6.0;
/// Windows at least this wide put the camera settings to the right of the image (wide and short,
/// so the pass list above gets the height); narrower ones stack them above the image as before.
pub(crate) const SIDE_BY_SIDE_MIN_VIEW_W: f32 = 1000.0;
/// The image of the side-by-side card is cut so the card takes at most this share of the view's
/// width; the smallest image ([`INSET_MIN_W`]) is kept even where that overshoots it a little
/// (about 53 % at the 1000 pt threshold).
const SIDE_MAX_SHARE: f32 = 0.5;
/// The pass list keeps at least this height (its header and four rows) under the Camera View; the
/// camera takes the rest, so the list's size never decides the camera's.
pub(crate) const LIST_FLOOR_H: f32 = 150.0;

/// Tallest the Browser's Peek overlay gets while capturing.
const PEEK_MAX_H: f32 = 420.0;

/// The primary feed's default for the setup, once per change of setup: Colour when the scanner has
/// a colour camera and the setup tracks or records with colour, else IR. What the user chose
/// with the switch (or a script) is kept for the session.
pub(crate) fn sync_inset_view(app: &mut ScanCraftApp) {
    let has_rgb = app.connection.as_ref().is_some_and(|c| c.capabilities.has_rgb_camera);
    let wanted = has_rgb && app.pass_has_colour(&app.scan_config.clone());
    if app.inset_auto_colour == Some(wanted) {
        return;
    }
    app.inset_auto_colour = Some(wanted);
    if !app.inset_view_manual {
        app.inset_view = if wanted { crate::app::InsetView::Color } else { crate::app::InsetView::Ir };
    }
}

/// The Browser's hard minimum height in a narrow window (its header and a few rows): where the
/// stacked Camera View would leave it less, the settings move beside the image instead.
const BROWSER_HARD_FLOOR_H: f32 = 120.0;
/// Narrowest window (view width) that has the room for the side-by-side card as a fallback.
const SIDE_FALLBACK_MIN_VIEW_W: f32 = 800.0;

/// Preserve the camera's 220 x 176 pt floor before spending space on numeric labels.
fn scan_strip(image_w: f32, full: f32) -> f32 {
    if image_w < 280.0 { 14.0 } else { full }
}

#[test]
fn narrow_camera_folds_the_scale() {
    assert_eq!(scan_strip(INSET_MIN_W, 52.0), 14.0);
    assert_eq!(focus_strip_w(900.0), 14.0);
    assert_eq!(focus_strip_w(1200.0), 60.0);
}

pub(crate) fn distance_strip_w(app: &ScanCraftApp, side: bool) -> f32 {
    if app.stage != crate::model::Stage::Scan {
        GAUGE_W
    } else {
        scan_strip(app.inset_width, if side { crate::distance_histogram::WIDTH } else { crate::distance_histogram::NARROW_WIDTH })
    }
}

/// Whether the Camera View belongs on the current stage: Connect and Scan, and any stage while a
/// capture runs. On Clean, Align, Mesh and Export the pass list takes the whole column.
pub(crate) fn camera_view_wanted(app: &ScanCraftApp) -> bool {
    app.show_inset && app.connection.is_some() && (matches!(app.stage, crate::model::Stage::Connect | crate::model::Stage::Scan) || app.capture != Capture::Idle)
}

fn rgba(c: egui::Color32, a: u8) -> [u8; 4] {
    [c.r(), c.g(), c.b(), a]
}

/// What the 3D view draws this frame, and the flags the rest of `central` needs.
/// Extracted from `central` so a test can ask what the view shows without a window.
pub(crate) struct ViewScene {
    pub frame: SceneFrame,
    pub ai_picking: bool,
    pub isolating: bool,
    pub datuming: bool,
    pub scaling: bool,
    pub plane_tool: bool,
}

/// Builds the frame the 3D view draws (layers, mesh, grid, cut plane) and the flags
/// `central` needs afterwards. `view` is the viewport rect, `ppp` the pixels per point.
pub(crate) fn scene_frame(app: &mut ScanCraftApp, ctx: &egui::Context, view: egui::Rect, ppp: f32) -> ViewScene {
    let t = Tokens::get();
    // The scene is centred in the part of the viewport the cards leave free (measured at the
    // end of the last frame); the split views draw the camera in panes of their own.
    let split_view = (app.picking.is_some() && matches!(app.tool, Some(crate::model::Tool::PointPairs(_)))) || (app.tool == Some(crate::model::Tool::AiSegment) && app.ai_picking.is_some());
    app.camera.free = if split_view { FreeView::default() } else { eased_free_view(app, ctx) };
    // Select Points: keep its view cache in step with the camera and the shown targets.
    app.update_select([view.left(), view.top(), view.width(), view.height()]);

    // The 3D scene.
    let mut frame = SceneFrame::new(&app.camera, [view.width() * ppp, view.height() * ppp]);
    frame.point_size_px = app.point_size * ppp;
    frame.point_shading = app.display_shading();
    // Align stage: each pass in its colour (light baked in, so drawn in colour mode).
    let colour_passes = app.stage == crate::model::Stage::Align && app.colour_passes;
    if colour_passes {
        frame.point_shading = PointShading::Vertex;
    }
    frame.mesh_shading = app.mesh_shading;
    frame.body = [t.body.r() as f32 / 255.0, t.body.g() as f32 / 255.0, t.body.b() as f32 / 255.0];
    frame.edge = [t.body_edge.r() as f32 / 255.0, t.body_edge.g() as f32 / 255.0, t.body_edge.b() as f32 / 255.0, 1.0];
    let bbox = app.data_bbox();
    // Passes drawn where a proposal would put them instead of where they are.
    let mut previewed: Vec<u32> = app.align_preview.as_ref().map(|a| a.pass).into_iter().collect();
    if let Some(pp) = &app.poses_preview {
        previewed.extend(pp.layers.iter().map(|(id, _)| *id));
    }
    // Track Again's result stands in for its pass until it is decided.
    let tracked_again = app.track_again_layers();
    previewed.extend(tracked_again.iter().map(|(id, _)| *id));
    if tracked_again.as_ref().is_some_and(|(_, layers)| layers.len() > 1) {
        // Old and new in two colours.
        frame.point_shading = PointShading::Vertex;
    }
    // Check Pass's result stands in for its pass the same way.
    let checked = app.check_pass_layers();
    previewed.extend(checked.iter().map(|(id, _)| *id));
    if checked.as_ref().is_some_and(|(_, layers)| layers.len() > 1) {
        frame.point_shading = PointShading::Vertex;
    }
    // Isolate Object and AI Object show only the pass they work on, with what goes in red.
    let isolating = app.tool == Some(crate::model::Tool::IsolateObject) && app.object_picking.is_some();
    let ai_picking = app.tool == Some(crate::model::Tool::AiSegment) && app.ai_picking.is_some();
    // The orientation tools show only what they work on: the proposed orientation, the
    // datum preview, or the pass being scaled (plus the grid and their pick markers).
    let datuming = app.tool == Some(crate::model::Tool::Datums) && app.datum_picking.is_some();
    let scaling = matches!(app.tool, Some(crate::model::Tool::Scale(_))) && app.scale_picking.is_some();
    let exclusive = app.orient_preview.is_some() || datuming || scaling;
    // An orientation tool shows its own layer in another frame: the grid and the height
    // ramp follow it, not the project's (old-frame) data.
    let shown_bbox = if let Some(o) = &app.orient_preview {
        Some(o.layer.cloud.bbox)
    } else if datuming {
        app.datum_picking.as_ref().map(|d| d.layer.cloud.bbox)
    } else if scaling {
        app.scale_picking.as_ref().map(|s| s.layer.cloud.bbox)
    } else {
        bbox
    };
    if let Some(b) = &shown_bbox {
        frame.height_range = [b.min.z, b.max.z.max(b.min.z + 1.0)];
    }
    if let Some(o) = &app.orient_preview {
        // Lit like the model normally is, so the proposal can be judged.
        frame.point_shading = app.point_shading;
        frame.points.push(PointLayer { generation: o.layer.generation, points: Arc::clone(&o.layer.gpu), overlay: false });
    } else if datuming {
        // The datum tints bake light into the colours, so they keep their own colours.
        frame.point_shading = PointShading::Vertex;
        if let Some(d) = &app.datum_picking {
            frame.points.push(PointLayer { generation: d.layer.generation, points: Arc::clone(&d.layer.gpu), overlay: false });
        }
    } else if scaling {
        frame.point_shading = app.point_shading;
        if let Some(s) = &app.scale_picking {
            frame.points.push(PointLayer { generation: s.layer.generation, points: Arc::clone(&s.layer.gpu), overlay: false });
        }
    } else if isolating {
        // What goes is tinted red over the normal colours, as in every Clean preview.
        if let Some(o) = &app.object_picking {
            frame.points.push(PointLayer { generation: o.generation | 1 << 60, points: Arc::clone(&o.layer), overlay: false });
        }
    } else if let Some(ai) = app.ai_picking.as_ref().filter(|_| ai_picking) {
        let layer = match &ai.found {
            Some(f) => Some((f.generation | 1 << 60, Arc::clone(&f.layer))),
            None => app.passes.iter().find(|p| p.id == ai.pass).map(|p| (p.layer.generation | ((p.layer.colour_upload as u64) << 58), Arc::clone(&p.layer.gpu))),
        };
        frame.points.extend(layer.map(|(generation, points)| PointLayer { generation, points, overlay: false }));
    } else if colour_passes {
        let colours: Vec<[u8; 3]> = app.passes.iter().map(|p| app.pass_colour(p.id)).collect();
        for (p, colour) in app.passes.iter_mut().zip(colours) {
            if !p.layer.visible || p.layer.len() == 0 || previewed.contains(&p.id) {
                continue;
            }
            let fresh = p.tinted.as_ref().is_some_and(|(g, n, _)| *g == p.layer.generation && *n == p.layer.len());
            if !fresh {
                p.tinted = Some((p.layer.generation, p.layer.len(), Arc::new(crate::model::tinted_points(&p.layer.cloud, colour))));
            }
            if let Some((g, _, gpu)) = &p.tinted {
                // A generation of its own, so the renderer re-uploads when switching.
                frame.points.push(PointLayer { generation: *g | 1 << 62, points: Arc::clone(gpu), overlay: false });
            }
        }
    } else {
        // A Clean tool's removal preview (or the automatic isolation's) replaces the passes it
        // was made for.
        app.refresh_proposal();
        // Plane Cut on passes that share no frame works on one: the others stay out of the view.
        let plane_scope = (app.tool == Some(crate::model::Tool::PlaneCut)).then(|| app.plane_targets());
        for p in app.passes.iter().filter(|p| p.layer.visible && p.layer.len() > 0 && !previewed.contains(&p.id) && plane_scope.as_ref().is_none_or(|s| s.contains(&crate::model::CleanTarget::Pass(p.id)))) {
            let (generation, points) = app
                .proposal_layer(crate::model::CleanTarget::Pass(p.id), p.layer.generation)
                .or_else(|| app.select_teal_layer(crate::model::CleanTarget::Pass(p.id), p.layer.generation, p.layer.len()))
                .unwrap_or_else(|| (p.layer.generation | ((p.layer.colour_upload as u64) << 58), Arc::clone(&p.layer.gpu)));
            frame.points.push(PointLayer { generation, points, overlay: false });
        }
    }
    let proposing = !isolating && !ai_picking && !colour_passes && !exclusive && app.shown_proposal().is_some_and(|p| p.removed() > 0 || !p.parts.is_empty());
    if proposing || isolating || ai_picking {
        let c = t.error;
        frame.removal_colour = Some([c.r() as f32 / 255.0, c.g() as f32 / 255.0, c.b() as f32 / 255.0]);
        // Only Remove Strays marks points that lie behind the visible surface; every other
        // preview (Isolate Object's table under a thin part, Crop, Downsample, Outliers) is
        // a plain tint with normal depth, or a thin part would be painted over by its table.
        let strays = proposing && app.shown_proposal().is_some_and(|p| matches!(p.spec, crate::removal::Spec::Strays));
        frame.removal_see_through_mm = if strays { scancraft_render::REMOVAL_SEE_THROUGH_MM } else { 0.0 };
    }
    if !isolating && !ai_picking && !exclusive {
        for (generation, points) in tracked_again.into_iter().flat_map(|(_, layers)| layers) {
            frame.points.push(PointLayer { generation, points, overlay: false });
        }
        for (generation, points) in checked.into_iter().flat_map(|(_, layers)| layers) {
            frame.points.push(PointLayer { generation, points, overlay: false });
        }
        if let Some(a) = &app.align_preview {
            frame.points.push(PointLayer { generation: a.layer.generation, points: Arc::clone(&a.layer.gpu), overlay: false });
        }
        for (_, layer) in app.poses_preview.iter().flat_map(|pp| pp.layers.iter()) {
            frame.points.push(PointLayer { generation: layer.generation, points: Arc::clone(&layer.gpu), overlay: false });
        }
        if let Some(m) = app.merged.as_ref().filter(|m| m.layer.visible && m.layer.len() > 0) {
            let (generation, points) = if colour_passes {
                (m.layer.generation | 1 << 62, Arc::clone(&m.tinted))
            } else {
                app.proposal_layer(crate::model::CleanTarget::Merged, m.layer.generation)
                    .or_else(|| app.select_teal_layer(crate::model::CleanTarget::Merged, m.layer.generation, m.layer.len()))
                    .unwrap_or_else(|| (m.layer.generation, Arc::clone(&m.layer.gpu)))
            };
            frame.points.push(PointLayer { generation, points, overlay: false });
        }
    }
    // Fill Holes: the hole outlines, over everything.
    if app.tool == Some(crate::model::Tool::FillHoles) {
        app.refresh_holes();
        if let Some((_, layer)) = app.holes.as_ref().and_then(|h| h.outline.as_ref()) {
            frame.points.push(PointLayer { generation: layer.generation, points: Arc::clone(&layer.gpu), overlay: true });
        }
    }
    // The selected keyframe, over everything.
    app.update_highlight([t.sel_edge.r(), t.sel_edge.g(), t.sel_edge.b()], [t.warning.r(), t.warning.g(), t.warning.b()]);
    if let Some(h) = app.highlight.as_ref().filter(|h| h.layer.len() > 0) {
        frame.points.push(PointLayer { generation: h.layer.generation, points: Arc::clone(&h.layer.gpu), overlay: true });
    }
    // The marker map of the pass being captured, or of the selected pass.
    if let Some((generation, points)) = marker_map_layer(app, &t) {
        frame.points.push(PointLayer { generation, points, overlay: true });
    }
    // Plane Cut: the plane over the points, and what it deletes tinted (it goes stale on
    // Apply, so the mesh is not shown meanwhile).
    let plane_tool = app.tool == Some(crate::model::Tool::PlaneCut);
    if let Some(s) = app.plane_cut.as_ref().filter(|_| plane_tool) {
        let (n, d) = s.plane();
        let c = |c: egui::Color32| [c.r() as f32 / 255.0, c.g() as f32 / 255.0, c.b() as f32 / 255.0];
        frame.cut = Some(CutView {
            normal: n.to_array(),
            d,
            margin: app.settings.plane_margin_mm,
            near_band: crate::plane_cut::NEAR_BAND_MM,
            delete_colour: c(t.error),
            near_colour: c(t.warning),
            quad: s.quad().map(|p| p.to_array()),
            fill: rgba(t.accent, 46),
            outline: rgba(t.accent, 210),
        });
    }
    if let Some(m) = app.mesh.as_ref().filter(|m| m.visible && !isolating && !ai_picking && !exclusive && !plane_tool) {
        frame.mesh = Some(GpuMeshLayer { generation: m.generation, mesh: Arc::clone(&m.gpu), faces: true, edges: app.show_edges });
    }
    if app.show_grid {
        frame.grid = Some(GridSpec::around(shown_bbox.as_ref(), rgba(t.grid, 255), rgba(t.grid_major, 255), rgba(t.axis_x.gamma_multiply(0.7), 255), rgba(t.axis_y.gamma_multiply(0.7), 255)));
    }
    ViewScene { frame, ai_picking, isolating, datuming, scaling, plane_tool }
}

pub fn central(app: &mut ScanCraftApp, root: &mut egui::Ui) {
    let t = Tokens::get();
    egui::CentralPanel::default().frame(egui::Frame::NONE.fill(t.viewport_top)).show(root, |ui| {
        let ctx = &ui.ctx().clone();
        let view = ui.max_rect();
        let response = ui.interact(view, ui.id().with("viewport"), Sense::click_and_drag());
        let ppp = ctx.pixels_per_point();
        app.camera.aspect_ratio = (view.width() / view.height().max(1.0)).max(0.1);
        let ViewScene { frame, ai_picking, isolating, datuming, scaling, plane_tool } = scene_frame(app, ctx, view, ppp);
        let cards = Cards::new(view);
        let picking = app.picking.is_some() && matches!(app.tool, Some(crate::model::Tool::PointPairs(_)));
        if picking {
            // The split view replaces the 3D scene between the cards.
            let bottom = view.bottom() - kit::nav::bar_height() - 2.0 * kit::SHELL_GAP;
            let area = Rect::from_min_max(pos2(view.left() + ui_panels::BROWSER_WIDTH + 2.0 * kit::SHELL_GAP, cards.bottom + kit::SHELL_GAP), pos2(view.right() - ui_panels::PROPERTIES_WIDTH - 2.0 * kit::SHELL_GAP, bottom));
            pair_panes(app, ui, area);
        } else if app.track_again.as_ref().is_some_and(|c| c.picks_object()) {
            let bottom = view.bottom() - kit::nav::bar_height() - 2.0 * kit::SHELL_GAP;
            let area = Rect::from_min_max(pos2(view.left() + ui_panels::BROWSER_WIDTH + 2.0 * kit::SHELL_GAP, cards.bottom + kit::SHELL_GAP), pos2(view.right() - ui_panels::PROPERTIES_WIDTH - 2.0 * kit::SHELL_GAP, bottom));
            if let Some(card) = &mut app.track_again {
                card.object.pane(ui, area);
            }
        } else if ai_picking {
            let bottom = view.bottom() - kit::nav::bar_height() - 2.0 * kit::SHELL_GAP;
            let area = Rect::from_min_max(pos2(view.left() + ui_panels::BROWSER_WIDTH + 2.0 * kit::SHELL_GAP, cards.bottom + kit::SHELL_GAP), pos2(view.right() - ui_panels::PROPERTIES_WIDTH - 2.0 * kit::SHELL_GAP, bottom));
            let mut scene = Some(frame);
            crate::ui_ai::ai_segment_panes(app, ctx, ui, area, &mut |app, _, ui, right_rect| {
                if let Some(mut frame) = scene.take() {
                    app.camera.aspect_ratio = (right_rect.width() / right_rect.height().max(1.0)).max(0.1);
                    frame.view_proj = app.camera.view_projection();
                    frame.eye = app.camera.eye;
                    frame.viewport_px = [right_rect.width() * ppp, right_rect.height() * ppp];
                    let r_resp = ui.interact(right_rect, ui.id().with("ai_3d_viewport"), Sense::click_and_drag());
                    ui.painter().add(frame.into_shape(right_rect));
                    camera_input(app, ui, &r_resp, right_rect);
                }
            });
        } else {
            ui.painter().add(frame.into_shape(view));
            // A drag that starts on a Plane Cut or Crop Box handle moves it, not the camera.
            let crop_tool = app.tool == Some(crate::model::Tool::Crop);
            let select_tool = app.tool == Some(crate::model::Tool::SelectPoints);
            let handled = (plane_tool && plane_cut_handles(app, ui, &response, view)) || (crop_tool && crop_box_handles(app, ui, &response, view)) || (select_tool && select_handles(app, ui, &response, view));
            if !handled {
                camera_input(app, ui, &response, view);
            }
            if select_tool {
                select_overlay(app, ui, view);
            }
            if isolating {
                object_picks(app, ui, &response, view);
            }
            if datuming {
                datum_picks(app, ui, &response, view);
            }
            if scaling {
                scale_picks(app, ui, &response, view);
            }
            if app.tool == Some(crate::model::Tool::FillHoles) {
                fill_hole_picks(app, ui, &response, view);
            }
            if app.tool == Some(crate::model::Tool::MakeSolid) {
                solid_keep_picks(app, ui, &response, view);
            }
        }

        // Ribbon cards.
        crate::ui_shell::workspace_card(app, ui, cards.workspace);
        crate::ui_shell::ribbon(app, ui, cards.ribbon);

        // Triad at the top right, under the ribbon.
        let triad_center = pos2(view.right() - kit::SHELL_GAP - TRIAD_RADIUS - 4.0, cards.bottom + TRIAD_RADIUS + 4.0);
        match kit::triad(ui, triad_center, TRIAD_RADIUS, app.camera.view_matrix()) {
            Some(TriadPick::PosX) => app.camera.set_view_preset(CameraPreset::Right),
            Some(TriadPick::NegX) => app.camera.set_view_preset(CameraPreset::Left),
            Some(TriadPick::PosY) => app.camera.set_view_preset(CameraPreset::Back),
            Some(TriadPick::NegY) => app.camera.set_view_preset(CameraPreset::Front),
            Some(TriadPick::PosZ) => app.camera.set_view_preset(CameraPreset::Top),
            Some(TriadPick::NegZ) => app.camera.set_view_preset(CameraPreset::Bottom),
            Some(TriadPick::Home) => app.home_view(),
            None => {}
        }

        // Navigation bar.
        let nav = [
            NavButton { id: "orbit", icon: "orbit", label: "Orbit (left drag)", kind: NavKind::Tool, selected: app.nav_tool == NavTool::Orbit, enabled: true },
            NavButton { id: "pan", icon: "pan", label: "Pan (left drag; right or middle drag always pans)", kind: NavKind::Tool, selected: app.nav_tool == NavTool::Pan, enabled: true },
            NavButton { id: "zoom", icon: "zoom", label: "Zoom (left drag; the wheel always zooms)", kind: NavKind::Tool, selected: app.nav_tool == NavTool::Zoom, enabled: true },
            NavButton::separator(),
            NavButton { id: "fit", icon: "fit", label: "Fit to geometry (F)", kind: NavKind::Action, selected: false, enabled: true },
            NavButton { id: "home", icon: "home", label: "Home view", kind: NavKind::Action, selected: false, enabled: true },
            NavButton { id: "top", icon: "lookat", label: "Look from above", kind: NavKind::Action, selected: false, enabled: true },
            NavButton::separator(),
            NavButton { id: "grid", icon: "grid", label: "Ground grid", kind: NavKind::Toggle, selected: app.show_grid, enabled: true },
            NavButton { id: "display", icon: "display", label: "Display options", kind: NavKind::Toggle, selected: app.display_menu, enabled: true },
        ];
        // Centred in the free space right of the left column (last frame's place), so the two
        // never overlap. A tool card at the top right does not move it.
        let mut nav_area = view;
        let column_right = app.inset_rect.map_or(view.left() + kit::SHELL_GAP + ui_panels::BROWSER_WIDTH, |r| r.right().max(view.left() + kit::SHELL_GAP + ui_panels::BROWSER_WIDTH));
        nav_area.min.x = (column_right + kit::SHELL_GAP).min(view.right() - 100.0);
        nav_area.max.x = (view.right() - kit::SHELL_GAP).max(nav_area.min.x + 100.0);
        let (bar, clicked) = kit::nav_bar(ui, nav_area, &nav);
        app.nav_rect = bar;
        match clicked {
            Some("orbit") => app.nav_tool = NavTool::Orbit,
            Some("pan") => app.nav_tool = NavTool::Pan,
            Some("zoom") => app.nav_tool = NavTool::Zoom,
            Some("fit") => app.fit_view(),
            Some("home") => app.home_view(),
            Some("top") => app.camera.set_view_preset(CameraPreset::Top),
            Some("grid") => app.show_grid = !app.show_grid,
            Some("display") => app.display_menu = !app.display_menu,
            _ => {}
        }
        if app.display_menu {
            display_menu(app, ctx, bar);
        }

        // What the viewport says about the capture: an alert (banner at the top centre and a thin
        // border) for what the user must act on, or the quiet pill above the bar for the rest.
        let notice = viewport_notice(app, &t);
        let (alert, pill) = match notice {
            Some(Notice::Alert(level, text)) => (Some((level, text)), None),
            Some(Notice::Pill(dot, text)) => (None, Some((dot, text))),
            None => (None, None),
        };
        // Beside an alert, the quiet pill of the same state still shows: a running operation's
        // progress and what the automatic isolation leaves out must not be hidden by the light
        // warning (warnings review, second reader).
        let pill = pill.or_else(|| alert.as_ref().and_then(|_| viewport_pill_beside_alert(app, &t)));
        // A stream start (connect, live preview, capture, Continue) says what the scanner is
        // being prepared for, with a spinner and the seconds since the click: a mode switch can
        // take several seconds and must not look like a hang.
        match (&app.busy, &app.stream_start) {
            (None, Some(start)) => {
                // Centred over the bar, right of the left column: it wraps rather than run under it.
                let left = (view.left() + ui_panels::BROWSER_WIDTH + 2.0 * kit::SHELL_GAP).max(nav_area.min.x);
                let right = view.right() - 2.0 * kit::SHELL_GAP;
                let max_width = 2.0 * (bar.center().x - left).min(right - bar.center().x);
                kit::viewport_progress(ui.painter(), pos2(bar.center().x, bar.top() - 8.0), t.agent_busy, &start.line(), ctx.input(|i| i.time), max_width);
                ctx.request_repaint_after(std::time::Duration::from_millis(50));
                app.viewport_pill = None;
            }
            _ => {
                app.viewport_pill = pill.clone();
                if let Some((dot, text)) = pill {
                    kit::viewport_status(ui.painter(), pos2(bar.center().x, bar.top() - 8.0), Some(dot), &text);
                }
            }
        }
        // The alert banner at the top centre of the free part of the 3D view, with a thin border
        // round that part; a toast moves under the banner.
        let free = free_rect(view, app.free_view, cards.bottom);
        app.viewport_alert = None;
        let mut toast_top = cards.bottom + kit::SHELL_GAP;
        if let Some((level, text)) = alert {
            kit::viewport_border(ui.painter(), free, level);
            let at = alert_banner_at(free, view, cards.bottom);
            let rect = kit::viewport_alert(ui.painter(), at.0, at.1, level, &text);
            toast_top = rect.bottom() + 6.0;
            // The light warning can be ended by following its own advice: the user says the
            // scanner is off (warnings review, second reader). AI Object's alert opens the
            // picture to choose the object in.
            let mut action = None;
            let light = text == crate::session_close::LIGHT_MAY_BE_ON;
            let choose = app.object_alert_action().filter(|_| app.live_ai_message().as_deref() == Some(&text));
            if let Some(label) = if light { Some("Scanner Is Off") } else { choose } {
                let width = kit::button_width(ui, label);
                let height = t.form_button_height;
                let button_rect = Rect::from_center_size(
                    pos2(rect.center().x, rect.bottom() + 6.0 + height / 2.0),
                    vec2(width, height),
                );
                let mut child = ui.new_child(egui::UiBuilder::new().max_rect(button_rect));
                if kit::button(&mut child, label, kit::Button::Normal, true).clicked() {
                    if light {
                        app.stops.scanners_are_off();
                    } else {
                        app.choose_object_again();
                    }
                }
                toast_top = button_rect.bottom() + 6.0;
                action = Some((label.to_string(), button_rect));
            }
            app.viewport_alert = Some(ViewportAlert { level, text, rect, border: free, action });
        }
        toast(app, ctx, pos2(view.center().x, toast_top));

        // Empty view hint (the large picture to choose the object in says what to do itself).
        if !app.has_geometry() && app.capture == Capture::Idle && !app.object_picture_open() {
            let c = view.center() + vec2(0.0, 30.0);
            let (title, hint) = match &app.connection {
                None => ("No scan data", "Connect a scanner on the Connect tab, or use the simulated scanner"),
                Some(_) => ("No scan data", "Press Start on the Scan tab to capture a pass"),
            };
            ui.painter().text(c - vec2(0.0, 10.0), egui::Align2::CENTER_CENTER, title, fonts::semibold(t.font_heading), t.text_dim);
            ui.painter().text(c + vec2(0.0, 12.0), egui::Align2::CENTER_CENTER, hint, egui::FontId::proportional(t.font_body), t.text_dim);
        }

        // Floating cards (their own layers, so they own the pointer over them).
        // The camera view shows whenever a scanner is connected: its controls (exposure, depth
        // range) are needed before the first preview too.
        let inset_shown = camera_view_wanted(app);
        sync_inset_view(app);
        let content_top = cards.bottom;
        let content_bottom = view.bottom() - kit::SHELL_GAP;
        let max_w = inset_size_limits(app, view.width(), content_bottom - content_top);
        app.fit_inset_width(max_w);
        if app.capture != Capture::Idle {
            app.strip_dismissed = false;
        }
        // Capture Focus (a capture on the Scan stage): the Browser is a chip, the Camera View one
        // tall column with the large primary feed, the optional second feed and the histogram.
        let focus_geom = if inset_shown { focus_geometry(app, view.width(), content_bottom - content_top) } else { None };
        if focus_geom.is_none() {
            app.browser_peek = false;
        }
        // The Camera View first (anchored to the bottom of the column, its size from the window
        // and its settings only), then the pass list in what is left above it: the same frame, so
        // the list never follows a stale camera, and the camera never follows the list.
        let camera_rect = if inset_shown {
            let at = if focus_geom.is_some() { pos2(view.left() + kit::SHELL_GAP, content_top + BROWSER_CHIP_H + kit::SHELL_GAP) } else { pos2(view.left() + kit::SHELL_GAP, content_bottom) };
            let layout = camera_inset(app, ctx, at, max_w, inset_layout_side(app, view.width(), content_bottom - content_top), focus_geom);
            app.inset_layout = Some(layout);
            Some(layout.card)
        } else {
            app.inset_layout = None;
            app.feeds_shown.set(crate::app::FeedSet::NONE);
            None
        };
        app.inset_rect = camera_rect;
        let column_w = ui_panels::BROWSER_WIDTH;
        let browser_bottom = camera_rect.map_or(content_bottom, |r| r.top() - kit::SHELL_GAP).max(content_top + 120.0);
        let mut browser_bounds = Rect::from_min_max(pos2(view.left() + kit::SHELL_GAP, content_top), pos2(view.left() + kit::SHELL_GAP + column_w, browser_bottom));
        if focus_geom.is_some() {
            // The pass list is one line while capturing; "Peek" opens it over the 3D view, to the
            // right of the cameras, without resizing them.
            browser_bounds = ui_panels::browser_chip(app, ctx, browser_bounds.min);
            if app.browser_peek {
                let left = peek_bounds_right(camera_rect, browser_bounds, 0.0) + kit::SHELL_GAP;
                let bottom = (content_top + PEEK_MAX_H).min(bar.top() - kit::SHELL_GAP - 30.0).max(content_top + 120.0);
                ui_panels::browser(app, ctx, Rect::from_min_max(pos2(left, content_top), pos2(left + column_w, bottom)));
            }
        } else {
            ui_panels::browser(app, ctx, browser_bounds);
        }
        // Only the inspector can extend over a wide preview.
        let column_right = camera_rect.map_or(browser_bounds.right(), |r| r.right().max(browser_bounds.right()));
        // While capturing the inspector sits right of the cameras; with Peek open it moves right
        // of the pass list, which lies on the same ground.
        let inspector_left = if focus_geom.is_some() {
            let peek_right = if app.browser_peek { Some(peek_bounds_right(camera_rect, browser_bounds, column_w)) } else { None };
            peek_right.unwrap_or(column_right) + kit::SHELL_GAP
        } else {
            view.left() + 2.0 * kit::SHELL_GAP + column_w
        };
        // In Capture Focus the inspector sits right of the cameras, so nothing above it takes its
        // height: it goes down to the navigation bar's pill.
        let inspector_bottom = if focus_geom.is_none() && camera_rect.is_some_and(|r| r.width() > column_w) { browser_bottom } else { bar.top() - kit::SHELL_GAP - 30.0 };
        let inspector_bounds = Rect::from_min_max(pos2(inspector_left, content_top), pos2(inspector_left + ui_panels::INSPECTOR_WIDTH, inspector_bottom));
        let inspector_rect = ui_panels::inspector(app, ctx, inspector_bounds);
        let props_top = triad_center.y + TRIAD_RADIUS + kit::SHELL_GAP + 4.0;
        let props_bounds = Rect::from_min_max(pos2(view.right() - kit::SHELL_GAP - ui_panels::PROPERTIES_WIDTH, props_top), pos2(view.right() - kit::SHELL_GAP, bar.top() - kit::SHELL_GAP - 30.0));
        let props_rect = ui_panels::properties(app, ctx, props_bounds);
        app.free_view = free_view_of(view, column_right, inspector_rect, props_rect);
        // Last: it draws in what the cards, the alert and the pill leave.
        let right = if props_rect.is_positive() { props_rect.left() } else { triad_center.x - TRIAD_RADIUS };
        let room = crate::ui_ai_choose::picture_room(view, column_right, right - kit::SHELL_GAP, toast_top, bar.top() - kit::SHELL_GAP - 30.0);
        crate::ui_ai_choose::object_picture(app, ctx, room);
    });
}

/// The right edge of what the cameras and the chip take: the Peek list starts a gap beyond it and
/// is `list_w` wide (0 for the start itself).
fn peek_bounds_right(camera_rect: Option<Rect>, chip: Rect, list_w: f32) -> f32 {
    let column_right = camera_rect.map_or(chip.right(), |r| r.right()).max(chip.right());
    if list_w > 0.0 { column_right + kit::SHELL_GAP + list_w } else { column_right }
}

/// What the viewport shows about the capture this frame.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Notice {
    /// Needs the user now: the banner and the border (red = nothing is added, amber = slow down,
    /// aim, wait for the lasers).
    Alert(kit::AlertLevel, String),
    /// Passive: the pill above the navigation bar (colour of its dot, text).
    Pill(egui::Color32, String),
}

/// The alert drawn in the last frame (the banner's rectangle and the border's), for tests.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct ViewportAlert {
    pub level: kit::AlertLevel,
    pub text: String,
    pub rect: Rect,
    pub border: Rect,
    /// The alert's action button ("Scanner Is Off" on the light warning, "Choose Again" on a
    /// lost object), when it has one.
    pub action: Option<(String, Rect)>,
}

/// The quiet pill an alert shadows: what the state would show above the navigation bar if the
/// alert banner were not there (a running operation's progress, what the automatic isolation
/// leaves out). Drawn beside the alert so the warning hides neither (warnings review, second
/// reader).
pub(crate) fn viewport_pill_beside_alert(app: &ScanCraftApp, t: &Tokens) -> Option<(egui::Color32, String)> {
    if let Some(b) = &app.busy {
        return Some((t.agent_busy, format!("{b}…")));
    }
    if app.capture == Capture::Idle && app.tool.is_none() {
        return app.auto_isolation_pill().map(|(text, unsure)| (if unsure { t.warning } else { t.error }, text));
    }
    None
}

/// The viewport's notice for the current state. With the live AI mask on, what it needs from the
/// user (click the object, click it again) comes before tracking: while it waits nothing is
/// recorded. While recording, tracking problems (and the turntable fallback) are alerts, in
/// that order; a healthy recording says nothing here (the dock and the status bar show it).
pub(crate) fn viewport_notice(app: &ScanCraftApp, t: &Tokens) -> Option<Notice> {
    use kit::AlertLevel;
    let ai_pill = app.live_ai_message();
    match (&app.busy, app.capture) {
        // The one thing the user must act on: stays until a stop or a new stream got through,
        // on every stage (the preview goes on when the user moves to Clean, Align or Mesh).
        (_, Capture::Idle) if !app.previewing && app.stops.unconfirmed() => Some(Notice::Alert(AlertLevel::Error, crate::session_close::LIGHT_MAY_BE_ON.into())),
        (Some(b), _) => Some(Notice::Pill(t.agent_busy, format!("{b}…"))),
        (None, Capture::Running) if app.weak_signal() => Some(Notice::Alert(AlertLevel::Warning, "Weak projector signal".into())),
        (None, Capture::Idle) if app.previewing && app.scan_config.light == scancraft_driver::LightSource::HybridHd
            && app.distance_mm.is_none() && app.distance_histogram.as_ref().is_some_and(|h| h.has_samples()) =>
            Some(Notice::Alert(AlertLevel::Warning, "No centre depth · Range may show the background".into())),
        // Places found but not confirmed say this again and again: after two seconds of loss the
        // user has to know that nothing is recorded.
        (None, Capture::Running) if app.relocated_at.is_some_and(|at| at.elapsed() < Duration::from_millis(1500))
            && app.lost_since.is_none_or(|at| at.elapsed() < Duration::from_secs(2)) => Some(Notice::Pill(t.agent_busy, "Re-locating…".to_string())),
        (None, Capture::Running) if ai_pill.is_some() => ai_pill.map(|m| Notice::Alert(AlertLevel::Warning, m)),
        // A real near hold is the cause of what tracking shows meanwhile (its frames without
        // geometry count as lost): the fix is to move back, not to aim at the scanned area.
        (None, Capture::Running) if app.hybrid_too_near() => Some(Notice::Alert(AlertLevel::Warning, "Move back · Object too close to scan".into())),
        // The still-background notice: the part is outside the depth range and the pass followed
        // the still background. Say what to do, with the distance when it is known.
        (None, Capture::Running | Capture::Paused) if app.still_background_hold().is_some() => {
            let hold = app.still_background_hold().unwrap();
            let text = match hold.distance_mm {
                _ if hold.colour_lost => "Colour lost its place · stop, then Continue Pass".to_string(),
                _ if hold.weak_print => "Too little visible print · Add light. If still lost, stop and use Continue Pass".to_string(),
                _ if hold.follows_still => "The scan does not turn with the part · take away what stands still beside or behind the turntable, and check the distance".to_string(),
                Some(d) if d < app.settings.min_mm => format!("Only the background is in range · move the scanner back (the part is {} mm away)", d.round() as i32),
                Some(d) => format!("Only the background is in range · move the scanner nearer (the part is {} mm away)", d.round() as i32),
                None => "Only the background is in range · move the scanner nearer or farther".to_string(),
            };
            Some(Notice::Alert(AlertLevel::Warning, text))
        }
        (None, Capture::Running) if app.no_depth() => Some(Notice::Alert(AlertLevel::Warning, "No depth · Bring the object into range".into())),
        // The turntable's axis and the part's reach say part of the object is out of the depth
        // window (open-issues 4.29): while tracking holds this is the one thing to say early, and
        // once the part is lost it is the reason for that, not where to aim.
        (None, Capture::Running) if app.depth_window_notice().is_some() => app.depth_window_notice(),
        // Judged on the settings of the pass that runs, which the Scan card may not show.
        (None, Capture::Running) => match marker_groups_pill(app.overlay.as_ref(), app.tracking.as_ref(), &app.hint_config(), true)
            .map(|m| (Tone::Warning, m))
            .or_else(|| app.tracking_message(&app.hint_config()))
            .or_else(|| marker_groups_pill(app.overlay.as_ref(), app.tracking.as_ref(), &app.hint_config(), false).map(|m| (Tone::Warning, m)))
        {
            Some((Tone::Error, text)) => Some(Notice::Alert(AlertLevel::Error, with_calibration_progress(text, app.tracking.as_ref()))),
            Some((_, text)) => Some(Notice::Alert(AlertLevel::Warning, with_calibration_progress(text, app.tracking.as_ref()))),
            None if app.stage == crate::model::Stage::Scan && app.turntable_state == Some(scancraft_pipeline::TurntableState::NoSupport) => {
                Some(match app.still_out {
                    scancraft_slam::StillOut::LeftOut => Notice::Pill(t.agent_ok, crate::model::TURNTABLE_STILL_LEFT_OUT.to_owned()),
                    scancraft_slam::StillOut::LeftOutAtTheEnd => Notice::Pill(t.agent_ok, crate::model::TURNTABLE_STILL_LEFT_OUT_LATER.to_owned()),
                    scancraft_slam::StillOut::Stays => Notice::Alert(AlertLevel::Warning, crate::model::TURNTABLE_NO_SUPPORT.to_owned()),
                })
            }
            None => None,
        },
        (None, Capture::Paused) => Some(Notice::Pill(t.warning, "Paused".to_string())),
        (None, Capture::Starting) => Some(Notice::Pill(t.agent_busy, "Starting capture…".to_string())),
        (None, Capture::Stopping) => Some(Notice::Pill(t.agent_busy, "Stopping…".to_string())),
        // The large picture says it itself.
        (None, Capture::Idle) if app.previewing && ai_pill.is_some() && !app.object_picture_open() => ai_pill.map(|m| Notice::Pill(t.warning, format!("Live preview · {m}"))),
        (None, Capture::Idle) if app.previewing => Some(Notice::Pill(t.agent_ok, "Live preview".to_string())),
        // Clean with no tool open: what the automatic isolation leaves out is red.
        // A choice that may be wrong says so (Merge would use it as it is).
        (None, Capture::Idle) if app.tool.is_none() => app.auto_isolation_pill().map(|(text, unsure)| Notice::Pill(if unsure { t.warning } else { t.error }, text)),
        _ => None,
    }
}

/// The part of the 3D view the cards leave free, as a rectangle (the inverse of
/// [`free_view_of`]), from just under the ribbon to the bottom of the view; inside the view's edge
/// by the border's width.
pub(crate) fn free_rect(view: Rect, free: FreeView, top: f32) -> Rect {
    let half_w = view.width() * 0.5;
    let mid = view.center().x + free.centre.x * half_w;
    let half = free.half.x * half_w;
    let inset = kit::VIEWPORT_BORDER_W * 0.5;
    let left = (mid - half).max(view.left() + inset);
    let right = (mid + half).min(view.right() - inset);
    Rect::from_min_max(pos2(left, top), pos2(right.max(left + 1.0), view.bottom() - inset))
}

/// Where the alert banner goes: its top centre and the widest it may be. Centred on the free part,
/// under the ribbon, and never wider than lets it clear the axis triad at the right.
pub(crate) fn alert_banner_at(free: Rect, view: Rect, ribbon_bottom: f32) -> (egui::Pos2, f32) {
    let centre = free.center().x;
    let triad_left = view.right() - kit::SHELL_GAP - 2.0 * TRIAD_RADIUS - 8.0;
    let room = 2.0 * (centre - free.left() - kit::SHELL_GAP).min(triad_left - kit::SHELL_GAP - centre).max(160.0);
    (pos2(centre, ribbon_bottom + kit::SHELL_GAP), room)
}

/// The part of `view` the cards leave free, as a [`FreeView`]: from the right edge of the left
/// column (and the inspector, when it is open) to the left edge of the tool card (when there is
/// one). The whole view when the free part would be narrower than [`MIN_FREE_SHARE`] of it (a
/// sliver is no place to centre anything).
pub(crate) fn free_view_of(view: Rect, column_right: f32, inspector: Rect, props: Rect) -> FreeView {
    let open = |r: Rect| r.is_positive();
    let mut left = column_right + kit::SHELL_GAP;
    if open(inspector) {
        left = left.max(inspector.right() + kit::SHELL_GAP);
    }
    let mut right = view.right();
    if open(props) {
        right = right.min(props.left() - kit::SHELL_GAP);
    }
    let width = right - left;
    if width < MIN_FREE_SHARE * view.width() {
        return FreeView::default();
    }
    let half_w = view.width() * 0.5;
    FreeView { centre: glam::Vec2::new((0.5 * (left + right) - view.center().x) / half_w, 0.0), half: glam::Vec2::new(width / view.width(), 1.0) }
}

/// The free part must be at least this share of the viewport's width, else the whole viewport.
/// Low on purpose: the Camera View column plus a right-hand card leave about a quarter of a
/// 1100 pt window, and the part belongs in that quarter, not behind the cards.
const MIN_FREE_SHARE: f32 = 0.15;

/// The free view the scene is drawn with: centre and width both eased, so a card opening or
/// closing slides the scene instead of jumping it (the width only sizes Fit and the offset).
fn eased_free_view(app: &ScanCraftApp, ctx: &egui::Context) -> FreeView {
    let target = app.free_view;
    let time = ctx.global_style().animation_time * 2.0;
    let ease = |id: &str, to: f32| ctx.animate_value_with_time(egui::Id::new(("free_view", id)), to, time);
    FreeView { centre: glam::Vec2::new(ease("x", target.centre.x), ease("y", target.centre.y)), half: glam::Vec2::new(ease("hx", target.half.x), ease("hy", target.half.y)) }
}

fn camera_input(app: &mut ScanCraftApp, ui: &egui::Ui, response: &egui::Response, view: Rect) {
    let (scroll, primary, secondary, middle) = ui.input(|i| (i.smooth_scroll_delta.y, i.pointer.primary_down(), i.pointer.secondary_down(), i.pointer.middle_down()));
    let distance = (app.camera.eye - app.camera.target).length();
    let pan_scale = 2.0 * distance * (app.camera.fov_y_rad * 0.5).tan() / view.height().max(1.0);
    if response.dragged() {
        let d = response.drag_delta();
        let mode = if secondary || middle {
            NavTool::Pan
        } else if primary {
            app.nav_tool
        } else {
            NavTool::Orbit
        };
        match mode {
            NavTool::Orbit => app.camera.orbit(-d.x * 0.008, d.y * 0.008),
            NavTool::Pan => app.camera.pan(-d.x * pan_scale, d.y * pan_scale),
            NavTool::Zoom => app.camera.zoom((d.y * 0.01).exp()),
        }
    }
    if response.hovered() && scroll != 0.0 {
        app.camera.zoom((-scroll * 0.0015).exp());
    }
    if response.double_clicked() {
        app.fit_view();
    }
    if response.dragged() {
        let cursor = match if secondary || middle { NavTool::Pan } else { app.nav_tool } {
            NavTool::Orbit => egui::CursorIcon::Grabbing,
            NavTool::Pan => egui::CursorIcon::AllScroll,
            NavTool::Zoom => egui::CursorIcon::ResizeVertical,
        };
        ui.ctx().set_cursor_icon(cursor);
    }
}

/// Select Points in the main view: left drag marks (Shift takes away), Ctrl+left drag turns the
/// view (the one way while the tool is open), a click dabs or marks the piece under the cursor.
/// Everything else (right / middle drag pans, the wheel zooms, double-click fits) keeps its
/// meaning through `camera_input`.
fn select_handles(app: &mut ScanCraftApp, ui: &egui::Ui, response: &egui::Response, _view: Rect) -> bool {
    let (ctrl, shift, primary_down) = ui.input(|i| (i.modifiers.ctrl, i.modifiers.shift, i.pointer.primary_down()));
    // A release always ends a stroke in progress, whatever the modifiers (else a release with
    // Ctrl held would leave the stroke hanging).
    if response.drag_stopped() && app.select_dragging() {
        app.select_end_drag();
        return true;
    }
    // Ctrl + left drag orbits, whatever the navigation bar's tool is set to. A stroke already
    // running ends: the camera moves under it.
    if ctrl && primary_down && response.dragged() {
        if app.select_dragging() {
            app.select_end_drag();
        }
        let d = response.drag_delta();
        app.camera.orbit(-d.x * 0.008, d.y * 0.008);
        return true;
    }
    if ctrl {
        return false;
    }
    if response.drag_started() && primary_down {
        if let Some(p) = response.interact_pointer_pos() {
            app.select_begin_drag([p.x, p.y], shift);
        }
        return true;
    }
    if app.select_dragging() {
        if primary_down {
            if let Some(p) = response.interact_pointer_pos() {
                app.select_drag_to([p.x, p.y]);
            }
        }
        return true;
    }
    // A primary drag the tool refused (the view is still updating) is swallowed, not given to
    // the camera: left drag marks while the tool is open, it never turns the view.
    if primary_down && response.dragged() {
        return true;
    }
    // A double-click keeps its meaning through `camera_input` (fit the view): egui reports the
    // second click of a double-click as clicked() too, so it must not dab again or swallow the
    // double-click (review finding 7). The first click dabbed once, as any click does.
    if response.double_clicked() {
        return false;
    }
    if response.clicked() {
        if let Some(p) = response.interact_pointer_pos() {
            app.select_click([p.x, p.y], shift);
        }
        return true;
    }
    false
}

/// Select Points' screen overlay: the brush circle at the pointer, the lasso path or the
/// rectangle of the drag in progress.
fn select_overlay(app: &mut ScanCraftApp, ui: &egui::Ui, view: Rect) {
    let t = Tokens::get();
    let Some(s) = app.select.as_ref() else { return };
    let colour = egui::Color32::from_rgba_premultiplied(t.accent.r(), t.accent.g(), t.accent.b(), 220);
    if let Some((mode, points)) = app.select_drag_shape() {
        let painter = ui.painter();
        match mode {
            crate::app_select::MarkMode::Lasso => {
                let line: Vec<egui::Pos2> = points.iter().map(|p| egui::pos2(p[0], p[1])).collect();
                if line.len() >= 2 {
                    painter.add(egui::Shape::line(line, egui::Stroke::new(1.5, colour)));
                }
            }
            crate::app_select::MarkMode::Rectangle => {
                if points.len() == 2 {
                    let rect = egui::Rect::from_two_pos(egui::pos2(points[0][0], points[0][1]), egui::pos2(points[1][0], points[1][1]));
                    painter.rect_stroke(rect, 0.0, egui::Stroke::new(1.5, colour), egui::StrokeKind::Inside);
                }
            }
            _ => {}
        }
        return;
    }
    // The brush circle (or the piece pick radius) at the pointer.
    let radius = if s.mode == crate::app_select::MarkMode::Brush { s.brush_px } else { 6.0 };
    if let Some(pos) = ui.input(|i| i.pointer.hover_pos()) {
        if view.contains(pos) {
            ui.painter().circle_stroke(pos, radius, egui::Stroke::new(1.5, colour));
        }
    }
}

/// Widest a toast's message gets before it wraps (points).
const TOAST_MESSAGE_WIDTH: f32 = 520.0;

/// The toast under the ribbon: its message on top (wrapped at [`TOAST_MESSAGE_WIDTH`]), and below
/// it, right-aligned, the choice it offers, Undo and a close button. The buttons never share a row
/// with the message, so a long message cannot push them over one another; the toast is as wide as
/// the message or the buttons need, whichever is more.
fn toast(app: &mut ScanCraftApp, ctx: &egui::Context, top_centre: egui::Pos2) {
    let Some(message) = app.current_toast().map(str::to_string) else { return };
    let t = Tokens::get();
    let mut undo = false;
    let mut close = false;
    let mut act = false;
    let action = app.toast_action;
    egui::Area::new(egui::Id::new("toast")).pivot(egui::Align2::CENTER_TOP).fixed_pos(top_centre).order(egui::Order::Foreground).show(ctx, |ui| {
        kit::frame(Surface::Toast).inner_margin(Margin::symmetric(12, 8)).show(ui, |ui| {
            let galley = ui.painter().layout(message.clone(), egui::FontId::proportional(t.font_body), t.text, TOAST_MESSAGE_WIDTH);
            let gap = ui.spacing().item_spacing.x;
            let buttons = action.map_or(0.0, |a| kit::button_width(ui, a.label()) + gap) + kit::button_width(ui, "Undo") + gap + t.form_close_size;
            let width = galley.size().x.ceil().max(buttons.ceil()).min(TOAST_MESSAGE_WIDTH.max(buttons.ceil()));
            ui.set_width(width);
            ui.add(egui::Label::new(egui::RichText::new(&message).size(t.font_body).color(t.text)).wrap());
            ui.add_space(6.0);
            ui.allocate_ui_with_layout(egui::vec2(width, t.form_button_height), egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if kit::close_button(ui, "Dismiss").clicked() {
                    close = true;
                }
                if kit::button(ui, "Undo", kit::Button::Normal, app.undo_ready()).clicked() {
                    undo = true;
                }
                if let Some(a) = action {
                    if kit::button(ui, a.label(), kit::Button::Normal, app.can_edit()).clicked() {
                        act = true;
                    }
                }
            });
        });
    });
    if act {
        app.run_toast_action();
    }
    if undo {
        app.undo_from_toast();
    }
    if close {
        app.dismiss_toast();
    }
    ctx.request_repaint_after(std::time::Duration::from_millis(250));
}

/// The point under `pos` nearest to the eye, of candidates given as (screen position, view
/// depth, point): what a click picks, in the main view and in the point-pair panes.
fn pick_point(candidates: impl Iterator<Item = (egui::Pos2, f32, glam::Vec3)>, pos: egui::Pos2) -> Option<glam::Vec3> {
    candidates.filter(|(s, ..)| s.distance(pos) <= 6.0).min_by(|a, b| a.1.total_cmp(&b.1)).map(|(.., p)| p)
}

/// Isolate Object in the main view: a click keeps the cluster under the cursor, Shift+click
/// leaves it out; the picks are drawn as numbered rings.
fn object_picks(app: &mut ScanCraftApp, ui: &egui::Ui, response: &egui::Response, view: Rect) {
    let t = Tokens::get();
    let vp = app.camera.view_projection();
    if response.clicked() && app.busy.is_none() {
        if let (Some(pos), Some(o)) = (response.interact_pointer_pos(), app.object_picking.as_ref()) {
            let targets = Arc::clone(&o.targets);
            let shift = ui.input(|i| i.modifiers.shift);
            let hit = pick_point(targets.iter().filter_map(|&p| project(&vp, view, p).map(|(s, d)| (s, d, p))), pos);
            if let Some(p) = hit {
                app.add_object_pick(p, !shift);
            }
        }
    }
    let Some(o) = app.object_picking.as_ref() else { return };
    for (i, (p, keep)) in o.picks.iter().enumerate() {
        if let Some((s, _)) = project(&vp, view, *p) {
            let colour = if *keep { t.agent_ok } else { t.error };
            ui.painter().circle(s, 7.0, colour, egui::Stroke::new(1.5, egui::Color32::WHITE));
            ui.painter().text(s, egui::Align2::CENTER_CENTER, (i + 1).to_string(), egui::FontId::proportional(t.font_small), egui::Color32::WHITE);
        }
    }
    if response.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
    }
}

/// Orient by Datums in the main view: a click fits the datum kind selected in the card. The
/// picks are drawn in the frame the preview transform puts them (old frame when it is off).
fn datum_picks(app: &mut ScanCraftApp, ui: &egui::Ui, response: &egui::Response, view: Rect) {
    let t = Tokens::get();
    let vp = app.camera.view_projection();
    let preview_t = app.datum_picking.as_ref().and_then(|d| d.applied_transform());
    if response.clicked() && app.busy.is_none() {
        if let (Some(pos), Some(d)) = (response.interact_pointer_pos(), app.datum_picking.as_ref()) {
            let targets = Arc::clone(&d.targets);
            let place = move |p: glam::Vec3| preview_t.map(|t| t.transform_point3(p)).unwrap_or(p);
            let hit = pick_point(targets.iter().filter_map(|&p| project(&vp, view, place(p)).map(|(s, dep)| (s, dep, p))), pos);
            if let Some(p) = hit {
                app.datum_pick(p);
            }
        }
    }
    let Some(d) = app.datum_picking.as_ref() else { return };
    let place = |p: glam::Vec3| preview_t.map(|t| t.transform_point3(p)).unwrap_or(p);
    if let Some(origin) = d.origin {
        if let Some((s, _)) = project(&vp, view, place(origin)) {
            ui.painter().circle(s, 7.0, t.accent, egui::Stroke::new(1.5, egui::Color32::WHITE));
        }
    }
    if let Some((_, fit, _, _)) = &d.axis {
        if let scancraft_align::Primitive::Cylinder { point, axis, length, .. } = fit.primitive {
            let a = project(&vp, view, place(point - axis * length * 0.5));
            let b = project(&vp, view, place(point + axis * length * 0.5));
            if let (Some((a, _)), Some((b, _))) = (a, b) {
                ui.painter().line_segment([a, b], egui::Stroke::new(2.0, t.warning));
            }
        }
    }
    if response.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
    }
}

/// The hole whose outline passes within `radius` points of `pos`, front-most first (the same
/// pick a click and a hover use). Only the first `limit` holes are looked at.
fn hole_near(app: &ScanCraftApp, view: Rect, pos: egui::Pos2, radius: f32, limit: usize) -> Option<usize> {
    let vp = app.camera.view_projection();
    let (h, mesh) = (app.holes.as_ref()?, app.mesh.as_ref()?);
    let mut best: Option<(f32, usize)> = None;
    for (i, hole) in h.holes.iter().enumerate().take(limit) {
        for &v in &hole.vertices {
            let Some(p) = mesh.mesh.vertices.get(v as usize).map(|q| glam::Vec3::from(q.position)) else { continue };
            if let Some((s, d)) = project(&vp, view, p) {
                if s.distance(pos) <= radius && best.is_none_or(|(d0, _)| d < d0) {
                    best = Some((d, i));
                }
            }
        }
    }
    best.map(|(_, i)| i)
}

/// How many of the largest holes carry a size label in the view.
const MAX_HOLE_LABELS: usize = 24;

/// A hole-size label the Fill Holes view draws: its hole, the text's centre and its rectangle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct HoleLabel {
    pub hole: usize,
    pub center: egui::Pos2,
    pub rect: egui::Rect,
}

/// Lays out the Fill Holes size labels without overlap. `anchors` holds, in the order they are
/// preferred (the largest hole first), each hole's centroid in the view and its label's size.
/// A label sits on its hole when there is room; a crowded label moves above, below, right or
/// left of it; a label with no free place is left out. `forced` (the hole under the pointer)
/// always shows and is laid out first, so the others make room for it. The view edge is kept.
pub(crate) fn place_hole_labels(anchors: &[(usize, egui::Pos2, egui::Vec2)], forced: Option<usize>, view: Rect, gap: f32) -> Vec<HoleLabel> {
    let mut placed: Vec<HoleLabel> = Vec::new();
    // The forced label first (on its hole, moved inside the view when the hole is at its edge).
    if let Some((hole, at, size)) = anchors.iter().find(|(i, _, _)| Some(*i) == forced) {
        let half = *size * 0.5;
        let center = egui::pos2(at.x.clamp(view.left() + half.x, (view.right() - half.x).max(view.left() + half.x)), at.y.clamp(view.top() + half.y, (view.bottom() - half.y).max(view.top() + half.y)));
        let rect = Rect::from_center_size(center, *size);
        placed.push(HoleLabel { hole: *hole, center, rect });
    }
    for (hole, at, size) in anchors {
        if Some(*hole) == forced {
            continue;
        }
        // Centre distances that clear a neighbouring label of the same size by `gap`.
        let (h, v) = (size.x + gap, size.y + gap);
        let candidates = [
            *at,
            *at + vec2(0.0, -v),
            *at + vec2(0.0, v),
            *at + vec2(h, 0.0),
            *at + vec2(-h, 0.0),
            *at + vec2(h, -v),
            *at + vec2(h, v),
            *at + vec2(-h, -v),
            *at + vec2(-h, v),
        ];
        let found = candidates.into_iter().find(|c| {
            let rect = Rect::from_center_size(*c, *size);
            // At least `gap` clear on one side of every label placed before.
            view.contains_rect(rect) && placed.iter().all(|p| {
                let a = p.rect;
                a.right() + gap <= rect.left() || rect.right() + gap <= a.left() || a.bottom() + gap <= rect.top() || rect.bottom() + gap <= a.top()
            })
        });
        if let Some(center) = found {
            placed.push(HoleLabel { hole: *hole, center, rect: Rect::from_center_size(center, *size) });
        }
    }
    placed
}

/// Fill Holes in the main view: a click on a hole's outline fills it or keeps it open (the
/// hole picker). The nearest outline vertex within the click radius, front-most first. The
/// largest holes carry their size, so a label in the card can be found in the view; labels that
/// would overlap are moved aside or left out, and the hole under the pointer always shows its.
fn fill_hole_picks(app: &mut ScanCraftApp, ui: &egui::Ui, response: &egui::Response, view: Rect) {
    if response.clicked() && app.busy.is_none() {
        if let Some(pos) = response.interact_pointer_pos() {
            if let Some(i) = hole_near(app, view, pos, 6.0, usize::MAX) {
                app.toggle_hole(i);
            }
        }
    }
    let Some(h) = app.holes.as_ref() else { return };
    let t = Tokens::get();
    let painter = ui.painter();
    let font = egui::FontId::proportional(11.0);
    // Only the holes that carry a label are hovered for (a smaller hole has none to show).
    let hovered = response.hover_pos().and_then(|pos| hole_near(app, view, pos, 8.0, MAX_HOLE_LABELS));
    let vp = app.camera.view_projection();
    let anchors: Vec<(usize, egui::Pos2, egui::Vec2)> = h
        .holes
        .iter()
        .enumerate()
        .take(MAX_HOLE_LABELS)
        .filter_map(|(i, hole)| {
            let (s, _) = project(&vp, view, glam::Vec3::from_array(hole.centroid))?;
            if !view.contains(s) {
                return None;
            }
            let text = format!("{:.0} mm rim", hole.perimeter_mm);
            let size = painter.layout_no_wrap(text, font.clone(), egui::Color32::WHITE).size();
            Some((i, s, size))
        })
        .collect();
    for label in place_hole_labels(&anchors, hovered, view, 3.0) {
        let hole = &h.holes[label.hole];
        painter.text(label.center, egui::Align2::CENTER_CENTER, format!("{:.0} mm rim", hole.perimeter_mm), font.clone(), if h.fills(label.hole) { t.warning } else { t.text_dim });
    }
}

/// Make Solid's keep-open places in the main view: a ring of the opening's radius round each,
/// and a click on the points marks a new place (the radius comes from the scanned hole).
fn solid_keep_picks(app: &mut ScanCraftApp, ui: &egui::Ui, response: &egui::Response, view: Rect) {
    let t = Tokens::get();
    let vp = app.camera.view_projection();
    if response.clicked() && app.busy.is_none() {
        // The targets are dropped when the points change (alignment, cleaning, a tab switch):
        // read them again so a click never marks a place on stale geometry.
        if app.solid_picking.is_none() {
            app.start_solid_picking();
        }
        if let (Some(pos), Some(p)) = (response.interact_pointer_pos(), app.solid_picking.as_ref()) {
            let mut best: Option<(f32, glam::Vec3, glam::Vec3)> = None;
            for (q, n) in p.points.iter().step_by(p.stride) {
                if let Some((s, d)) = project(&vp, view, *q) {
                    if s.distance(pos) <= 6.0 && best.is_none_or(|(d0, ..)| d < d0) {
                        best = Some((d, *q, *n));
                    }
                }
            }
            if let Some((_, q, n)) = best {
                // The cursor's point on the sheet's plane: a click into a hole's middle marks the
                // middle, not the rim point it was nearest to.
                let centre = ray_plane(&app.camera, view, pos, q, n).unwrap_or(q);
                app.add_keep_open_site(centre, q, n);
            }
        }
    }
    let painter = ui.painter();
    for site in &app.solid_keep {
        let c = glam::Vec3::from_array(site.centre);
        let n = glam::Vec3::from_array(site.normal).normalize_or_zero();
        if n == glam::Vec3::ZERO {
            continue;
        }
        let u = if n.x.abs() < 0.9 { n.cross(glam::Vec3::X) } else { n.cross(glam::Vec3::Y) }.normalize();
        let v = n.cross(u);
        let ring: Option<Vec<egui::Pos2>> = (0..48)
            .map(|k| {
                let a = k as f32 / 48.0 * std::f32::consts::TAU;
                project(&vp, view, c + (u * a.cos() + v * a.sin()) * site.radius_mm).map(|(s, _)| s)
            })
            .collect();
        if let Some(ring) = ring {
            for k in 0..ring.len() {
                painter.line_segment([ring[k], ring[(k + 1) % ring.len()]], egui::Stroke::new(2.0, t.accent));
            }
        }
        if let Some((s, _)) = project(&vp, view, c) {
            painter.circle_filled(s, 2.5, t.accent);
            painter.text(s + egui::vec2(8.0, -8.0), egui::Align2::LEFT_BOTTOM, format!("{:.1} mm", site.radius_mm), egui::FontId::proportional(11.0), t.accent);
        }
    }
}

/// Scale from Lengths in the main view: clicks pick the ends of each length; completed pairs
/// are drawn as numbered rings joined by a line with the measured length.
fn scale_picks(app: &mut ScanCraftApp, ui: &egui::Ui, response: &egui::Response, view: Rect) {
    let t = Tokens::get();
    let vp = app.camera.view_projection();
    if response.clicked() && app.busy.is_none() {
        if let (Some(pos), Some(s)) = (response.interact_pointer_pos(), app.scale_picking.as_ref()) {
            let targets = Arc::clone(&s.targets);
            let hit = pick_point(targets.iter().filter_map(|&p| project(&vp, view, p).map(|(s, d)| (s, d, p))), pos);
            if let Some(p) = hit {
                app.scale_pick(p);
            }
        }
    }
    let Some(s) = app.scale_picking.as_ref() else { return };
    // Markers first, then the segments and their labels: a label is placed beside the segment's
    // midpoint, never underneath a marker.
    let mut markers: Vec<Rect> = Vec::new();
    for (i, pair) in s.pairs.iter().enumerate() {
        for p in [pair.a].into_iter().chain(pair.b) {
            if let Some((pt, _)) = project(&vp, view, p) {
                ui.painter().circle(pt, 7.0, t.accent, egui::Stroke::new(1.5, egui::Color32::WHITE));
                ui.painter().text(pt, egui::Align2::CENTER_CENTER, (i + 1).to_string(), egui::FontId::proportional(t.font_small), egui::Color32::WHITE);
                markers.push(Rect::from_center_size(pt, egui::vec2(16.0, 16.0)));
            }
        }
    }
    for pair in &s.pairs {
        let Some(b) = pair.b else { continue };
        if let (Some((a, _)), Some((bb, _))) = (project(&vp, view, pair.a), project(&vp, view, b)) {
            ui.painter().line_segment([a, bb], egui::Stroke::new(1.5, t.accent));
            let seg = bb - a;
            if seg.length() < 1e-3 {
                continue;
            }
            let perp = egui::vec2(-seg.y, seg.x).normalized();
            let mid = a + seg * 0.5;
            let text = format!("{:.1} mm", (b - pair.a).length());
            let font = egui::FontId::proportional(t.font_small);
            let size = ui.painter().layout_no_wrap(text.clone(), font.clone(), egui::Color32::WHITE).size();
            // Marker radius plus ~10 pt to the side of the segment; flip sides when a marker is
            // in the way.
            let mut rect = Rect::from_center_size(mid + perp * 17.0, size);
            if markers.iter().any(|m| m.intersects(rect)) {
                rect = Rect::from_center_size(mid - perp * 17.0, size);
            }
            ui.painter().text(rect.center(), egui::Align2::CENTER_CENTER, text, font, egui::Color32::WHITE);
        }
    }
    if response.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
    }
}

/// Plane Cut's handles over the view: an arrow along the normal at the plane's corner nearest
/// the camera, off the part (moves the plane), two rings at the plane's edges marked with their
/// axis (tilt it) and a small disc at the pivot they turn about. A drag that starts within 10 px
/// of the arrow or a ring moves it (returns true: the camera stays); with Pick Surface on, a
/// click puts the plane on the surface under the cursor.
fn plane_cut_handles(app: &mut ScanCraftApp, ui: &egui::Ui, response: &egui::Response, view: Rect) -> bool {
    use crate::plane_cut::Handle;
    let t = Tokens::get();
    let vp = app.camera.view_projection();
    let Some(state) = app.plane_cut.as_ref() else { return false };
    let h = state.handles_seen_from(Some(app.camera.eye));
    let (edge_u, edge_v) = (crate::plane_cut::Basis::axis_name(state.base.u), crate::plane_cut::Basis::axis_name(state.base.v));
    let screen = |p: glam::Vec3| project(&vp, view, p).map(|(s, _)| s);
    let painter = ui.painter();
    let (pivot, base, tip, ring_u, ring_v) = (screen(h.pivot), screen(h.arrow_base), screen(h.tip), screen(h.ring_u), screen(h.ring_v));
    let stroke = egui::Stroke::new(2.0, t.accent);
    if let (Some(a), Some(b)) = (base, tip) {
        painter.circle_filled(a, 3.0, t.accent);
        painter.line_segment([a, b], stroke);
        let dir = (b - a).normalized();
        if dir.is_finite() {
            let side = egui::vec2(-dir.y, dir.x) * 5.0;
            painter.add(egui::Shape::convex_polygon(vec![b + dir * 4.0, b - dir * 7.0 + side, b - dir * 7.0 - side], t.accent, egui::Stroke::NONE));
        }
    }
    if let Some(a) = pivot {
        painter.circle(a, 3.0, t.accent, egui::Stroke::new(1.0, egui::Color32::WHITE));
    }
    for (r, name) in [(ring_u, &edge_u), (ring_v, &edge_v)] {
        if let Some(r) = r {
            painter.circle_stroke(r, 7.0, egui::Stroke::new(2.5, t.accent));
            painter.text(r + egui::vec2(10.0, -10.0), egui::Align2::LEFT_BOTTOM, name, egui::FontId::proportional(12.0), t.accent);
        }
    }
    let near_segment = |p: egui::Pos2, a: egui::Pos2, b: egui::Pos2| {
        let ab = b - a;
        let k = ((p - a).dot(ab) / ab.length_sq().max(1e-6)).clamp(0.0, 1.0);
        p.distance(a + ab * k)
    };
    let hit = |p: egui::Pos2| -> Option<Handle> {
        let mut best: Option<(f32, Handle)> = None;
        let mut consider = |d: f32, handle: Handle| {
            if d <= 10.0 && best.is_none_or(|(d0, _)| d < d0) {
                best = Some((d, handle));
            }
        };
        if let (Some(a), Some(b)) = (base, tip) {
            consider(near_segment(p, a, b), Handle::Offset);
        }
        if let Some(r) = ring_u {
            consider((p.distance(r) - 7.0).abs().min(p.distance(r)), Handle::TiltU);
        }
        if let Some(r) = ring_v {
            consider((p.distance(r) - 7.0).abs().min(p.distance(r)), Handle::TiltV);
        }
        best.map(|(_, h)| h)
    };
    let picking = state.picking;
    let mut drag = state.drag;
    if response.drag_started_by(egui::PointerButton::Primary) && app.busy.is_none() {
        drag = ui.input(|i| i.pointer.press_origin()).and_then(hit);
    }
    if let Some(handle) = drag {
        if response.dragged() {
            let d = response.drag_delta();
            let distance = (app.camera.eye - app.camera.target).length();
            let mm_per_px = 2.0 * distance * (app.camera.fov_y_rad * 0.5).tan() / view.height().max(1.0);
            let from = match handle {
                Handle::Offset => h.arrow_base,
                Handle::TiltU => h.ring_u,
                Handle::TiltV => h.ring_v,
            };
            let along = match (screen(from), screen(from + h.normal * h.arrow_mm)) {
                (Some(a), Some(b)) => crate::plane_cut::along_screen(glam::Vec2::new(d.x, d.y), glam::Vec2::new(b.x - a.x, b.y - a.y), h.arrow_mm),
                _ => None,
            }
            // Looking along the normal: up moves the plane up.
            .unwrap_or(-d.y * mm_per_px);
            if let Some(s) = app.plane_cut.as_mut() {
                s.drag = Some(handle);
                s.drag_handle(handle, along);
            }
        }
        let released = response.drag_stopped() || !ui.input(|i| i.pointer.primary_down());
        if released {
            if let Some(s) = app.plane_cut.as_mut() {
                s.drag = None;
            }
            app.refresh_plane_count();
        }
        ui.ctx().set_cursor_icon(if handle == Handle::Offset { egui::CursorIcon::ResizeVertical } else { egui::CursorIcon::Grabbing });
        return true;
    }
    if picking && response.clicked() && app.busy.is_none() {
        if let (Some(pos), Some(s)) = (response.interact_pointer_pos(), app.plane_cut.as_ref()) {
            let targets = Arc::clone(&s.targets);
            if let Some(p) = pick_point(targets.iter().filter_map(|&p| project(&vp, view, p).map(|(s, d)| (s, d, p))), pos) {
                app.plane_pick(p);
            }
        }
    }
    if response.hovered() {
        let over = response.hover_pos().and_then(hit);
        let icon = match over {
            Some(Handle::Offset) => Some(egui::CursorIcon::ResizeVertical),
            Some(_) => Some(egui::CursorIcon::Grab),
            None if picking => Some(egui::CursorIcon::Crosshair),
            None => None,
        };
        if let Some(icon) = icon {
            ui.ctx().set_cursor_icon(icon);
        }
    }
    false
}

/// The Crop Box in the view: its edges, and a handle on each face that drags that face along its
/// axis (what lies outside is tinted red by the removal preview). Returns whether a drag is on a
/// handle (the camera then stays).
fn crop_box_handles(app: &mut ScanCraftApp, ui: &egui::Ui, response: &egui::Response, view: Rect) -> bool {
    let t = Tokens::get();
    let vp = app.camera.view_projection();
    let (lo, hi) = (glam::Vec3::from(app.settings.crop_min), glam::Vec3::from(app.settings.crop_max));
    let screen = |p: glam::Vec3| project(&vp, view, p).map(|(s, _)| s);
    let corner = |i: usize| glam::Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
    let painter = ui.painter();
    let stroke = egui::Stroke::new(1.5, t.accent);
    for i in 0..8usize {
        for bit in [1usize, 2, 4] {
            if i & bit == 0 {
                if let (Some(a), Some(b)) = (screen(corner(i)), screen(corner(i | bit))) {
                    painter.line_segment([a, b], stroke);
                }
            }
        }
    }
    // Face handles: (axis, max side), at the face centres.
    let centre = (lo + hi) * 0.5;
    let faces: Vec<(usize, bool, glam::Vec3)> = (0..3)
        .flat_map(|axis| {
            [false, true].into_iter().map(move |max| {
                let mut c = centre;
                c[axis] = if max { hi[axis] } else { lo[axis] };
                (axis, max, c)
            })
        })
        .collect();
    let names = ["X", "Y", "Z"];
    for (axis, max, c) in &faces {
        if let Some(p) = screen(*c) {
            painter.circle(p, 5.0, t.accent, egui::Stroke::new(1.0, egui::Color32::WHITE));
            painter.text(p + egui::vec2(8.0, -8.0), egui::Align2::LEFT_BOTTOM, format!("{}{}", if *max { "+" } else { "-" }, names[*axis]), egui::FontId::proportional(11.0), t.accent);
        }
    }
    let hit = |p: egui::Pos2| -> Option<usize> {
        faces.iter().enumerate().filter_map(|(i, (_, _, c))| screen(*c).map(|s| (i, s.distance(p)))).filter(|(_, d)| *d <= 10.0).min_by(|a, b| a.1.total_cmp(&b.1)).map(|(i, _)| i)
    };
    let id = ui.id().with("crop_box_drag");
    let mut drag: Option<usize> = ui.ctx().data(|d| d.get_temp(id)).flatten();
    if response.drag_started_by(egui::PointerButton::Primary) && app.busy.is_none() {
        drag = ui.input(|i| i.pointer.press_origin()).and_then(hit);
    }
    if let Some(face) = drag {
        let (axis, max, c) = faces[face];
        if response.dragged() {
            let d = response.drag_delta();
            let length = (hi[axis] - lo[axis]).abs().max(10.0) * 0.25;
            let mut dir = glam::Vec3::ZERO;
            dir[axis] = 1.0;
            let distance = (app.camera.eye - app.camera.target).length();
            let mm_per_px = 2.0 * distance * (app.camera.fov_y_rad * 0.5).tan() / view.height().max(1.0);
            let along = match (screen(c), screen(c + dir * length)) {
                (Some(a), Some(b)) => crate::plane_cut::along_screen(glam::Vec2::new(d.x, d.y), glam::Vec2::new(b.x - a.x, b.y - a.y), length),
                _ => None,
            }
            .unwrap_or(-d.y * mm_per_px);
            app.move_crop_face(axis, max, along);
        }
        let released = response.drag_stopped() || !ui.input(|i| i.pointer.primary_down());
        ui.ctx().data_mut(|d| d.insert_temp(id, if released { None } else { Some(face) }));
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
        return true;
    }
    if response.hovered() && response.hover_pos().and_then(hit).is_some() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
    }
    false
}

/// Where the cursor ray through `pos` meets the plane through `q` with normal `n` (the camera's
/// `view_projection` inverse); `None` when the cursor is outside the view or the plane is seen
/// edge-on.
pub(crate) fn ray_plane(camera: &scancraft_render::Camera, rect: Rect, pos: egui::Pos2, q: glam::Vec3, n: glam::Vec3) -> Option<glam::Vec3> {
    let ndc = glam::Vec3::new((pos.x - rect.left()) / rect.width().max(1.0) * 2.0 - 1.0, 1.0 - (pos.y - rect.top()) / rect.height().max(1.0) * 2.0, 0.0);
    let inv = camera.view_projection().inverse();
    let (a, b) = (inv * glam::Vec4::new(ndc.x, ndc.y, -1.0, 1.0), inv * glam::Vec4::new(ndc.x, ndc.y, 1.0, 1.0));
    if a.w.abs() < 1e-6 || b.w.abs() < 1e-6 {
        return None;
    }
    let (a, b) = (a.truncate() / a.w, b.truncate() / b.w);
    let d = (b - a).normalize_or_zero();
    let denom = d.dot(n);
    if denom.abs() < 1e-4 {
        return None;
    }
    Some(a + d * ((q - a).dot(n) / denom))
}

/// Projects `p` into `rect` with `vp`; returns the screen position and view depth.
pub(crate) fn project(vp: &glam::Mat4, rect: Rect, p: glam::Vec3) -> Option<(egui::Pos2, f32)> {
    let c = *vp * p.extend(1.0);
    if c.w <= 1e-3 {
        return None;
    }
    let n = c.truncate() / c.w;
    if n.x.abs() > 1.2 || n.y.abs() > 1.2 {
        return None;
    }
    Some((pos2(rect.left() + (n.x + 1.0) * 0.5 * rect.width(), rect.top() + (1.0 - n.y) * 0.5 * rect.height()), c.w))
}

/// The point-pair split view: the project model on the left, the moving pass on the right.
/// Drag to orbit (right / middle drag pans), wheel to zoom, click to pick.
fn pair_panes(app: &mut ScanCraftApp, ui: &mut egui::Ui, area: Rect) {
    let t = Tokens::get();
    let moving_name = app.picking.as_ref().and_then(|p| app.passes.iter().find(|q| q.id == p.pass)).map(|p| p.name.clone()).unwrap_or_default();
    let Some(picking) = app.picking.as_mut() else { return };
    let gap = kit::SHELL_GAP;
    let half = (area.width() - gap) / 2.0;
    let panes = [Rect::from_min_size(area.min, vec2(half, area.height())), Rect::from_min_size(pos2(area.left() + half + gap, area.top()), vec2(half, area.height()))];
    let mut clicked: [Option<glam::Vec3>; 2] = [None, None];
    for (side, rect) in panes.into_iter().enumerate() {
        let (points, camera, title) = if side == 0 {
            (Arc::clone(&picking.model), &mut picking.model_camera, "Project model")
        } else {
            (Arc::clone(&picking.moving), &mut picking.moving_camera, moving_name.as_str())
        };
        ui.painter().rect_filled(rect, t.radius_lg, t.viewport_bottom);
        ui.painter().rect_stroke(rect, t.radius_lg, egui::Stroke::new(1.0, t.border), egui::StrokeKind::Inside);
        camera.aspect_ratio = (rect.width() / rect.height().max(1.0)).max(0.1);
        let response = ui.interact(rect, ui.id().with(("pair_pane", side)), Sense::click_and_drag());
        if response.dragged() {
            let d = response.drag_delta();
            let (secondary, middle) = ui.input(|i| (i.pointer.secondary_down(), i.pointer.middle_down()));
            let distance = (camera.eye - camera.target).length();
            let scale = 2.0 * distance * (camera.fov_y_rad * 0.5).tan() / rect.height().max(1.0);
            if secondary || middle {
                camera.pan(-d.x * scale, d.y * scale);
            } else {
                camera.orbit(-d.x * 0.008, d.y * 0.008);
            }
        }
        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        if response.hovered() && scroll != 0.0 {
            camera.zoom((-scroll * 0.0015).exp());
        }
        let vp = camera.view_projection();
        let view_dir = (camera.target - camera.eye).normalize_or_zero();
        // Far points first, so near ones cover them.
        let mut shown: Vec<(egui::Pos2, f32, egui::Color32, glam::Vec3)> = points
            .iter()
            .filter_map(|&(p, n, c)| {
                let (s, depth) = project(&vp, rect, p)?;
                if !rect.shrink(2.0).contains(s) {
                    return None;
                }
                let k = 0.3 + 0.7 * n.dot(view_dir).abs();
                Some((s, depth, egui::Color32::from_rgb((c[0] as f32 * k) as u8, (c[1] as f32 * k) as u8, (c[2] as f32 * k) as u8), p))
            })
            .collect();
        shown.sort_by(|a, b| b.1.total_cmp(&a.1));
        let mut mesh = egui::Mesh::default();
        let r = 1.4;
        for (s, _, c, _) in &shown {
            mesh.add_colored_rect(Rect::from_center_size(*s, vec2(2.0 * r, 2.0 * r)), *c);
        }
        ui.painter().add(egui::Shape::mesh(mesh));
        ui.painter().text(rect.left_top() + vec2(10.0, 8.0), egui::Align2::LEFT_TOP, title, fonts::semibold(t.font_label), t.text);
        // Picked points, numbered.
        for (i, pair) in picking.pairs.iter().enumerate() {
            let Some(p) = (if side == 0 { pair.0 } else { pair.1 }) else { continue };
            if let Some((s, _)) = project(&vp, rect, p) {
                ui.painter().circle(s, 7.0, t.accent, egui::Stroke::new(1.5, egui::Color32::WHITE));
                ui.painter().text(s, egui::Align2::CENTER_CENTER, (i + 1).to_string(), egui::FontId::proportional(t.font_small), egui::Color32::WHITE);
            }
        }
        if response.clicked() {
            if let Some(pos) = response.interact_pointer_pos() {
                // The nearest-to-the-eye point under the cursor.
                clicked[side] = pick_point(shown.iter().map(|(s, d, _, p)| (*s, *d, *p)), pos);
            }
        }
    }
    for (side, hit) in clicked.into_iter().enumerate() {
        let Some(p) = hit else { continue };
        // Fill the open pair's missing side, or start a new pair.
        let open = picking.pairs.last_mut().filter(|(a, b)| if side == 0 { a.is_none() || b.is_none() && a.is_some() } else { b.is_none() || a.is_none() && b.is_some() });
        match open {
            Some(pair) => {
                if side == 0 {
                    pair.0 = Some(p);
                } else {
                    pair.1 = Some(p);
                }
            }
            None => picking.pairs.push(if side == 0 { (Some(p), None) } else { (None, Some(p)) }),
        }
    }
    let hint = "Drag to turn · right-drag to pan · wheel to zoom · click a point to pick it";
    // Clear of the status pill, which reaches into the bottom of the panes.
    ui.painter().text(pos2(area.center().x, area.bottom() - t.control_height - 10.0), egui::Align2::CENTER_BOTTOM, hint, egui::FontId::proportional(t.font_small), t.text_dim);
}

fn display_menu(app: &mut ScanCraftApp, ctx: &egui::Context, bar: Rect) {
    let t = Tokens::get();
    let width = 244.0;
    let pos = pos2(bar.right() - width, bar.top() - 6.0);
    egui::Area::new(egui::Id::new("display_menu")).pivot(egui::Align2::LEFT_BOTTOM).fixed_pos(pos).order(egui::Order::Foreground).show(ctx, |ui| {
        kit::frame(Surface::Toast).inner_margin(Margin::same(10)).show(ui, |ui| {
            ui.set_width(width - 20.0);
            kit::scope(ui, |ui| {
                kit::section_heading(ui, "Points");
                let shadings = [PointShading::Lit, PointShading::Height, PointShading::Normals, PointShading::Vertex];
                let mut i = shadings.iter().position(|s| *s == app.display_shading()).unwrap_or(0);
                kit::row(ui, "Colour", |ui| {
                    if kit::dropdown(ui, "point_shading", &mut i, &["Shaded", "Height", "Normals", "Scanner colour"], &[]) {
                        app.point_shading = shadings[i];
                        app.manual_point_shading = true;
                    }
                });
                kit::slider_row(ui, "Size", &mut app.point_size, 1.0..=6.0, 1, "px");
                ui.add_space(t.space_4);
                kit::section_heading(ui, "Mesh");
                let mesh = [MeshShading::Lit, MeshShading::Height];
                let mut j = mesh.iter().position(|s| *s == app.mesh_shading).unwrap_or(0);
                kit::row(ui, "Colour", |ui| {
                    if kit::segmented(ui, &mut j, &["Shaded", "Height"], &[], &[]) {
                        app.mesh_shading = mesh[j];
                    }
                });
                kit::checkbox(ui, "Show edges", &mut app.show_edges);
                kit::checkbox(ui, "Ground grid", &mut app.show_grid);
                ui.add_space(t.space_4);
                kit::section_heading(ui, "Camera View");
                let mut candidates = app.prefs.show_marker_candidates;
                if kit::checkbox(ui, "Show marker candidates", &mut candidates).on_hover_text("Grey: dots the detector saw but tracking does not use").changed() {
                    app.set_show_marker_candidates(candidates);
                }
            });
        });
    });
}

/// The largest image width the camera view may take in a view `view_w` wide with `content_h`
/// under the ribbon. The pass list keeps [`LIST_FLOOR_H`] of the column; the camera gets the
/// rest, so the image is the elastic part and its settings are never folded: where not even the
/// smallest image fits with them the card grows past the budget. Nothing here depends on how
/// many passes there are.
pub(crate) fn inset_size_limits(app: &ScanCraftApp, view_w: f32, content_h: f32) -> f32 {
    let controls_h = if app.inset_controls_h > 0.0 { app.inset_controls_h } else { INSET_CONTROLS_H_GUESS };
    let budget_h = (content_h - LIST_FLOOR_H - kit::SHELL_GAP).max(0.0);
    let side = inset_layout_side(app, view_w, content_h);
    // Base fitting on the space available, independent of last frame's drag width.
    let strip_w = if app.stage == crate::model::Stage::Scan {
        let room = view_w * SIDE_MAX_SHARE - 4.0 - SIDE_GAP - SIDE_SETTINGS_W - 2.0 * kit::CARD_INSET;
        if side && room < 280.0 + crate::distance_histogram::WIDTH { 14.0 } else { crate::distance_histogram::WIDTH }
    } else { GAUGE_W };
    if side {
        // Image and distance strip at the left, the settings at the right: the card is as high as
        // the taller column. The image column is header + image + legend; the settings column is
        // elastic (its height is what it is), so only the image is cut to the budget.
        let room_w = view_w * SIDE_MAX_SHARE - strip_w - 4.0 - SIDE_GAP - SIDE_SETTINGS_W - 2.0 * kit::CARD_INSET;
        let fixed_h = INSET_HEADER_H + 2.0 + 4.0 + MARKER_LEGEND_H + 2.0 * kit::CARD_INSET;
        let fit = ((budget_h - fixed_h) / 0.8).min(room_w).min(INSET_MAX_W);
        // The extra space won by folding labels must not let idle grow
        // past the capture column or hide the labels on alternating frames.
        let fit = if app.stage == crate::model::Stage::Scan && strip_w < crate::distance_histogram::NARROW_WIDTH {
            fit.min(focus_image_w(view_w))
        } else { fit };
        return fit.max(INSET_MIN_W);
    }
    let room_w = view_w - 4.0 * kit::SHELL_GAP - strip_w - 4.0 - 4.0 * kit::CARD_INSET;
    // Header, the gaps round the image, the legend and the card's margins.
    let fixed_h = INSET_HEADER_H + 2.0 + 4.0 + MARKER_LEGEND_H + 2.0 * kit::CARD_INSET;
    let fit_w = |extra: f32| ((budget_h - fixed_h - extra) / 0.8).min(room_w).min(INSET_MAX_W);
    fit_w(controls_h).max(INSET_MIN_W)
}

/// Whether the camera settings sit to the right of the image in a view `view_w` wide.
pub(crate) fn inset_side_by_side(view_w: f32) -> bool {
    view_w >= SIDE_BY_SIDE_MIN_VIEW_W
}

/// The layout of the card in a view `view_w` wide with `content_h` under the ribbon: side by side
/// from [`SIDE_BY_SIDE_MIN_VIEW_W`] up; narrower, the settings stack above the image, unless the
/// smallest stacked image and its settings would leave the pass list less than its hard minimum
/// (a short, narrow window): then the card is wide and short instead of tall.
pub(crate) fn inset_layout_side(app: &ScanCraftApp, view_w: f32, content_h: f32) -> bool {
    if inset_side_by_side(view_w) {
        return true;
    }
    if view_w < SIDE_FALLBACK_MIN_VIEW_W {
        return false;
    }
    let controls_h = if app.inset_controls_h > 0.0 { app.inset_controls_h } else { INSET_CONTROLS_H_GUESS };
    let stacked_h = INSET_HEADER_H + 2.0 + 4.0 + MARKER_LEGEND_H + 2.0 * kit::CARD_INSET + controls_h + 0.8 * INSET_MIN_W;
    content_h - stacked_h < BROWSER_HARD_FLOOR_H + kit::SHELL_GAP
}

/// Where the parts of the camera view were drawn (the card for the layout; the rest for tests).
#[cfg_attr(not(test), allow(dead_code))]
#[derive(Debug, Clone, Copy)]
pub(crate) struct InsetLayout {
    pub card: Rect,
    /// The settings block (section header and controls, or the summary line).
    pub settings: Rect,
    /// The image area and the texture's fitted rectangle inside it (when an image is shown).
    pub image: Rect,
    pub fitted: Option<Rect>,
    /// The distance strip (the slim histogram on the Scan stage, else the gauge), right of the image.
    pub histogram: Rect,
    pub legend: Option<LegendLayout>,
    /// The live AI mask's caption over the colour image, where it was drawn.
    pub caption: Option<Rect>,
    /// What a click or drag on the colour image asked of the live AI mask this frame.
    pub live_action: Option<crate::live_ai::LiveAction>,
    /// Capture Focus: the second feed's slot (IR / Depth beside the primary Colour) and the
    /// texture's fitted rectangle in it; `NOTHING` / `None` when there is none.
    pub secondary: Rect,
    pub secondary_fitted: Option<Rect>,
    /// Capture Focus: the one line that says the depth window is locked.
    pub depth_line: Option<Rect>,
    /// Whether this is the Capture Focus card.
    pub focus: bool,
}

/// The marker legend's row and the right end of what it drew.
#[cfg_attr(not(test), allow(dead_code))]
#[derive(Debug, Clone, Copy)]
pub(crate) struct LegendLayout {
    pub row: Rect,
    pub ink_right: f32,
}

/// Height of the Browser chip that replaces the pass list while capturing.
pub(crate) const BROWSER_CHIP_H: f32 = 30.0;
/// Height of the second feed's header row (its name and the `IR | Depth | Off` switch).
const SECONDARY_HEADER_H: f32 = 24.0;
/// The second feed is at most this share of its width tall (16:9): a compact second look.
const SECONDARY_MAX_RATIO: f32 = 9.0 / 16.0;
/// Smallest the primary image is cut to when the second feed takes the room.
const PRIMARY_MIN_RATIO: f32 = 0.5;

/// What the Capture Focus card is made of for this window and state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct FocusGeom {
    /// Width of the images (and of the settings under them).
    pub image_w: f32,
    /// Width of the slim histogram beside them.
    pub strip_w: f32,
    /// The primary feed's slot height.
    pub primary_h: f32,
    /// The second feed and its slot height.
    pub secondary: Option<(crate::app::InsetView, f32)>,
    /// The "Second view needs more height" row under the primary: only when a second view is
    /// wanted, did not fit, and the row fits without pushing the card past its room.
    pub height_note: bool,
}

/// Capture Focus applies on the Scan stage while a capture runs (Starting to Stopping, paused
/// too) and the Camera View is shown.
pub(crate) fn focus_wanted(app: &ScanCraftApp) -> bool {
    app.stage == crate::model::Stage::Scan && app.capture != Capture::Idle && camera_view_wanted(app)
}

/// The Capture Focus column: 336 pt (its images 320 pt) from a 1200 pt view, 280 pt from 1000,
/// else 248.
pub(crate) fn focus_image_w(view_w: f32) -> f32 {
    if view_w >= 1200.0 {
        320.0
    } else if view_w >= SIDE_BY_SIDE_MIN_VIEW_W {
        264.0
    } else {
        232.0
    }
}

/// The slim histogram's width in the Capture Focus card.
pub(crate) fn focus_strip_w(view_w: f32) -> f32 {
    scan_strip(focus_image_w(view_w), if view_w >= 1200.0 {
        crate::distance_histogram::FOCUS_WIDTH
    } else if view_w >= SIDE_BY_SIDE_MIN_VIEW_W {
        crate::distance_histogram::WIDTH
    } else {
        crate::distance_histogram::NARROW_WIDTH
    })
}

/// The texture of a camera view, as the card shows it (the live AI mask over colour).
pub(crate) fn feed_texture(app: &ScanCraftApp, view: crate::app::InsetView) -> Option<&egui::TextureHandle> {
    match view {
        crate::app::InsetView::Ir => app.ir_texture.as_ref(),
        crate::app::InsetView::Depth => app.depth_texture.as_ref(),
        crate::app::InsetView::Color => app.ai_mask_texture.as_ref().filter(|_| app.settings.live_ai_segment).or(app.color_texture.as_ref()),
    }
}

/// The feed the card shows large: the chosen view where the scanner has it (Depth only while
/// capturing, Colour only with an RGB camera), else IR.
pub(crate) fn primary_view(app: &ScanCraftApp) -> crate::app::InsetView {
    let has_depth = app.capture != Capture::Idle;
    let has_rgb = app.connection.as_ref().is_some_and(|c| c.capabilities.has_rgb_camera);
    match app.inset_view {
        crate::app::InsetView::Depth if has_depth => crate::app::InsetView::Depth,
        crate::app::InsetView::Color if has_rgb => crate::app::InsetView::Color,
        _ => crate::app::InsetView::Ir,
    }
}

/// The views the second feed can show: the other two (IR, Depth, Colour order) where the scanner
/// has them.
pub(crate) fn secondary_candidates(app: &ScanCraftApp) -> Vec<crate::app::InsetView> {
    use crate::app::InsetView::{Color, Depth, Ir};
    let has_depth = app.capture != Capture::Idle;
    let has_rgb = app.connection.as_ref().is_some_and(|c| c.capabilities.has_rgb_camera);
    let primary = primary_view(app);
    [Ir, Depth, Color].into_iter().filter(|v| *v != primary && (*v != Depth || has_depth) && (*v != Color || has_rgb)).collect()
}

/// The view the second feed shows: the user's pick when it has a picture, else the first
/// candidate with a picture; `None` when it is off or there is nothing to show.
pub(crate) fn secondary_view(app: &ScanCraftApp) -> Option<crate::app::InsetView> {
    if app.inset_secondary_off {
        return None;
    }
    let candidates = secondary_candidates(app);
    app.inset_secondary.filter(|v| candidates.contains(v) && app.feed_size(*v).is_some()).or_else(|| candidates.iter().copied().find(|v| app.feed_size(*v).is_some()))
}

/// The aspect (width / height) of a feed's picture; 5:4 until one arrives.
fn feed_aspect(app: &ScanCraftApp, view: crate::app::InsetView) -> f32 {
    app.feed_size(view).map_or(1.25, |[w, h]| (w as f32 / (h as f32).max(1.0)).clamp(0.8, 2.4))
}

/// Works out the Capture Focus card for a view `view_w` x `view_h` with `content_h` under the
/// ribbon, or `None` when it does not apply. The primary slot is as high as its picture needs
/// (5:4 for the IR, 16:9 for the POP 4's colour), at most what is left under the Browser chip
/// and the settings; the second feed is a 16:9 strip at most.
pub(crate) fn focus_geometry(app: &ScanCraftApp, view_w: f32, content_h: f32) -> Option<FocusGeom> {
    if !focus_wanted(app) {
        return None;
    }
    let image_w = focus_image_w(view_w);
    let strip_w = focus_strip_w(view_w);
    let controls_h = if app.inset_controls_h > 0.0 { app.inset_controls_h } else { INSET_CONTROLS_H_GUESS };
    let avail = content_h - BROWSER_CHIP_H - kit::SHELL_GAP;
    let legend_h = if app.overlay.is_some() { MARKER_LEGEND_H } else { 4.0 };
    let fixed = 2.0 * kit::CARD_INSET + INSET_HEADER_H + 4.0 + legend_h + controls_h + 2.0;
    let primary = primary_view(app);
    let natural_p = image_w / feed_aspect(app, primary);
    let min_primary = (PRIMARY_MIN_RATIO * image_w).max(INSET_MIN_W * 0.8);
    let natural_p = natural_p.clamp(min_primary, 0.8 * image_w);
    let second = secondary_view(app);
    if let Some(v) = second {
        let natural_s = (image_w / feed_aspect(app, v)).clamp(0.4 * image_w, SECONDARY_MAX_RATIO * image_w);
        // The legend belongs under the IR picture: under a second IR feed it takes the place of
        // the 2 pt gap after it and the primary keeps a 4 pt gap of its own.
        let budget = avail - fixed - SECONDARY_HEADER_H - 4.0 - if legend_under_second(app, primary, Some(v)) { 2.0 } else { 0.0 };
        // Keep the full primary when possible. Compress the strip first.
        let min_strip = 64.0;
        let h_s = natural_s.min((budget - natural_p).max(min_strip)).min(budget - min_primary);
        if h_s >= min_strip {
            let h_p = natural_p.min(budget - h_s);
            return Some(FocusGeom { image_w, strip_w, primary_h: h_p.max(min_primary), secondary: Some((v, h_s)), height_note: false });
        }
    }
    // The note's 20 pt row comes out of the picture's room, never on top of a picture already at
    // its minimum (the card would grow past the view).
    let height_note = second.is_some() && avail - fixed - 20.0 >= min_primary;
    let budget = avail - fixed - if height_note { 20.0 } else { 0.0 };
    Some(FocusGeom { image_w, strip_w, primary_h: natural_p.min(budget).max(min_primary), secondary: None, height_note })
}

/// Whether the marker legend goes under the second feed: it sits under the IR picture, which is
/// the second one when the primary is Colour or Depth.
fn legend_under_second(app: &ScanCraftApp, primary: crate::app::InsetView, second: Option<crate::app::InsetView>) -> bool {
    app.overlay.is_some() && primary != crate::app::InsetView::Ir && second == Some(crate::app::InsetView::Ir)
}

/// What one feed slot drew: its picture's fitted rectangle, the live mask's caption and what a
/// click on it asked of the live AI mask.
#[derive(Default)]
struct FeedDrawn {
    fitted: Option<Rect>,
    caption: Option<Rect>,
    live_action: Option<crate::live_ai::LiveAction>,
}

/// Draws one camera feed in `slot`: the picture letterboxed to its own aspect (5:4 and 16:9 both
/// fill the slot's width or height exactly), the marker rings over an IR picture, the live AI
/// mask's gestures over colour, or the reason there is no picture.
fn draw_feed(app: &mut ScanCraftApp, ui: &mut egui::Ui, slot: Rect, view: crate::app::InsetView, live: bool, id: &'static str) -> FeedDrawn {
    let t = Tokens::get();
    let resp = ui.interact(slot, ui.id().with(id), Sense::click_and_drag());
    ui.painter().rect_filled(slot, t.radius_sm, t.control_fill);
    let mut out = FeedDrawn::default();
    let tex = feed_texture(app, view).filter(|_| live).map(|tex| (tex.id(), tex.size_vec2()));
    match tex {
        Some((tex_id, size)) => {
            let scale = (slot.width() / size.x).min(slot.height() / size.y);
            let r = Rect::from_center_size(slot.center(), size * scale);
            out.fitted = Some(r);
            ui.painter().image(tex_id, r, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), egui::Color32::WHITE);
            if view == crate::app::InsetView::Ir {
                if let Some(o) = &app.overlay {
                    paint_marker_dots(ui.painter(), r, o, app.prefs.show_marker_candidates);
                }
            } else if view == crate::app::InsetView::Color && app.settings.live_ai_segment {
                out.live_action = live_mask_gestures(app, ui, &resp, r, false);
                out.caption = live_mask_caption(app, ui, r);
            }
        }
        None => {
            let text = match &app.stream_start {
                Some(start) if start.op != crate::stream_status::StreamOp::Connect => start.line(),
                _ if live => "Waiting for frames…".to_string(),
                _ => "Start Live Preview or a capture to see the camera".to_string(),
            };
            let galley = ui.painter().layout(text, egui::FontId::proportional(t.font_body), t.text_dim, slot.width() - 16.0);
            let at = slot.center() - galley.size() * 0.5;
            ui.painter().galley(at, galley, t.text_dim);
        }
    }
    out
}

/// The distance strip: the slim histogram on the Scan stage, else the plain gauge.
fn draw_distance_strip(app: &ScanCraftApp, ui: &mut egui::Ui, strip: Rect, live: bool) {
    if app.stage == crate::model::Stage::Scan {
        let range = app.shown_window();
        let empty = crate::distance_histogram::DistanceHistogram::new(&[], range);
        if let Some(histogram) = app.distance_histogram.as_ref().filter(|_| live).or(empty.as_ref()) {
            crate::distance_histogram::show(ui, strip, histogram);
        }
    } else {
        let (range, rec) = match &app.connection {
            Some(c) => (app.shown_window(), c.info.recommended_distance_range_mm),
            None => (app.shown_window(), app.shown_window()),
        };
        let distance = app.distance_mm.filter(|_| live);
        kit::distance_gauge(ui, strip, distance, range, rec).on_hover_text("Distance to the surface; the green band is the scanner's recommended range, the track the depth range");
    }
}

/// The IR / Depth / Colour switch in `seg`; a click is the user's choice and is kept.
fn view_switch(app: &mut ScanCraftApp, ui: &mut egui::Ui, seg: Rect, has_depth: bool, has_rgb: bool) {
    let mut child = ui.new_child(egui::UiBuilder::new().id_salt("camera_view_switch").max_rect(seg));
    child.spacing_mut().interact_size.y = seg.height();
    let mut index = match app.inset_view {
        crate::app::InsetView::Ir => 0,
        crate::app::InsetView::Depth if has_depth => 1,
        crate::app::InsetView::Color if has_rgb => 2,
        _ => 0,
    };
    let reasons = [None, Some("Depth is shown while capturing"), Some("No RGB camera on this scanner")];
    kit::form::scope(&mut child, |ui| {
        if kit::segmented(ui, &mut index, &["IR", "Depth", "Colour"], &[true, has_depth, has_rgb], &reasons) {
            app.inset_view = match index {
                1 => crate::app::InsetView::Depth,
                2 => crate::app::InsetView::Color,
                _ => crate::app::InsetView::Ir,
            };
            // The user's choice: the setup's own default no longer replaces it this session.
            app.inset_view_manual = true;
        }
    });
}

fn view_label(v: crate::app::InsetView) -> &'static str {
    match v {
        crate::app::InsetView::Ir => "IR",
        crate::app::InsetView::Depth => "Depth",
        crate::app::InsetView::Color => "Colour",
    }
}

/// The second feed's header: its name at the left and the `<views> | Off` switch at the right.
fn secondary_header(app: &mut ScanCraftApp, ui: &mut egui::Ui, row: Rect, shown: crate::app::InsetView) {
    let t = Tokens::get();
    ui.painter().text(pos2(row.left() + t.space_6, row.center().y), egui::Align2::LEFT_CENTER, "Second view", fonts::medium(t.font_label), t.text_dim);
    let candidates = secondary_candidates(app);
    let labels: Vec<&str> = candidates.iter().map(|v| view_label(*v)).chain(std::iter::once("Off")).collect();
    let enabled = vec![true; labels.len()];
    let reasons = vec![None; labels.len()];
    let seg_w = 54.0 * labels.len() as f32;
    let seg = Rect::from_min_max(pos2(row.right() - seg_w, row.top() + 1.0), pos2(row.right(), row.bottom() - 1.0));
    // Its own id: a child `Ui` without a salt gets `parent.with("child")`, the same as the
    // Camera row's, and the segments of both rows then shared hover and tooltips.
    let mut child = ui.new_child(egui::UiBuilder::new().id_salt("second_view_switch").max_rect(seg));
    child.spacing_mut().interact_size.y = seg.height();
    let mut index = candidates.iter().position(|v| *v == shown).unwrap_or(0);
    kit::form::scope(&mut child, |ui| {
        if kit::segmented(ui, &mut index, &labels, &enabled, &reasons) {
            match candidates.get(index) {
                Some(v) => {
                    app.inset_secondary = Some(*v);
                    app.inset_secondary_off = false;
                }
                None => app.inset_secondary_off = true,
            }
        }
    });
}

/// The camera view, anchored at its bottom-left corner `pos`: a header with the IR / Depth /
/// Colour switch, the image with marker rings and the distance strip (marker legend under it) and
/// the settings (exposure, gain, laser, depth range; always shown, the row the scanner's + / −
/// change marked). With `side` the settings are a column to the right of the image (wide and
/// short, which leaves the pass list above the card its height); otherwise they sit above the
/// image (one narrow column, for windows under [`SIDE_BY_SIDE_MIN_VIEW_W`]). The grip at the top
/// right resizes it. With `focus` (a capture on the Scan stage) the card is one tall column:
/// the large primary feed, optionally a second feed, the live settings with the depth window as
/// one locked line, and the slim histogram along its right edge.
fn camera_inset(app: &mut ScanCraftApp, ctx: &egui::Context, pos: egui::Pos2, max_w: f32, side: bool, focus: Option<FocusGeom>) -> InsetLayout {
    // The Capture Focus card hangs under the Browser chip; the idle card sits on the bottom edge.
    let pivot = if focus.is_some() { egui::Align2::LEFT_TOP } else { egui::Align2::LEFT_BOTTOM };
    let t = Tokens::get();
    let w = focus.map_or(app.inset_width, |f| f.image_w);
    let h = focus.map_or(w * 0.8, |f| f.primary_h);
    let strip_w = focus.map_or_else(|| distance_strip_w(app, side), |f| f.strip_w);
    let image_col_w = w + 4.0 + strip_w;
    let card_w = if focus.is_some() { image_col_w } else if side { image_col_w + SIDE_GAP + SIDE_SETTINGS_W } else { image_col_w };
    let live = app.capture != Capture::Idle || app.previewing;
    let mut settings = Rect::NOTHING;
    let mut image = Rect::NOTHING;
    let mut fitted = None;
    let mut histogram_rect = Rect::NOTHING;
    let mut legend = None;
    let mut caption = None;
    let mut live_action = None;
    let mut secondary_slot = Rect::NOTHING;
    let mut secondary_fitted = None;
    let mut depth_line = None;
    let has_depth = app.capture != Capture::Idle;
    let has_rgb = app.connection.as_ref().is_some_and(|c| c.capabilities.has_rgb_camera);
    let primary = primary_view(app);
    let mut shown_views = vec![primary];
    let shown = egui::Area::new(egui::Id::new("camera_inset")).pivot(pivot).fixed_pos(pos).order(egui::Order::Middle).show(ctx, |ui| {
        kit::frame(Surface::Panel).inner_margin(Margin::same(kit::CARD_INSET as i8)).show(ui, |ui| {
            ui.set_width(card_w);
            ui.spacing_mut().item_spacing = vec2(0.0, 0.0);
            // The settings: above the image, beside it, or (Capture Focus) under the feeds. No fold
            // (user's decision of 2026-12-11): they are always visible, with the row the scanner's
            // + / − change marked.
            let settings_block = |app: &mut ScanCraftApp, ui: &mut egui::Ui, settings: &mut Rect, depth_line: &mut Option<Rect>| {
                let top = ui.cursor().top();
                let m = INSET_SETTINGS_MARGIN as i8;
                egui::Frame::NONE.inner_margin(Margin { left: m, right: m, top: 2, bottom: 2 }).show(ui, |ui| {
                    *depth_line = crate::ui_panels::camera_controls_with(app, ui, focus.is_some());
                });
                *settings = Rect::from_min_max(pos2(ui.min_rect().left(), top), pos2(ui.min_rect().right(), ui.cursor().top()));
                app.inset_controls_h = settings.height();
            };
            if let Some(f) = focus {
                // Capture Focus: [header, primary, legend, second feed, settings] and the strip.
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing = vec2(0.0, 0.0);
                    let column = ui.vertical(|ui| {
                        ui.spacing_mut().item_spacing = vec2(0.0, 0.0);
                        ui.set_width(f.image_w);
                        let (head, _) = ui.allocate_exact_size(vec2(f.image_w, INSET_HEADER_H), Sense::hover());
                        ui.painter().text(pos2(head.left() + t.space_6, head.center().y), egui::Align2::LEFT_CENTER, "Camera", fonts::semibold(t.font_label), t.text);
                        view_switch(app, ui, Rect::from_min_max(pos2(head.right() - 164.0, head.top() + 2.0), pos2(head.right(), head.bottom() - 2.0)), has_depth, has_rgb);
                        ui.add_space(4.0);
                        let (slot, _) = ui.allocate_exact_size(vec2(f.image_w, f.primary_h), Sense::hover());
                        image = slot;
                        let drawn = draw_feed(app, ui, slot, primary, live, "camera_image");
                        (fitted, caption, live_action) = (drawn.fitted, drawn.caption, drawn.live_action);
                        if f.height_note {
                            let (banner, _) = ui.allocate_exact_size(vec2(slot.width(), 20.0), Sense::hover());
                            ui.painter().rect_filled(banner, t.radius_sm, t.control_fill);
                            ui.painter().text(banner.center(), egui::Align2::CENTER_CENTER, "Second view needs more height", fonts::medium(t.font_label), t.text);
                        }
                        let under_second = legend_under_second(app, primary, f.secondary.map(|(v, _)| v));
                        let legend_row = |app: &ScanCraftApp, ui: &mut egui::Ui, legend: &mut Option<LegendLayout>| {
                            let show_candidates = app.prefs.show_marker_candidates;
                            if let Some(o) = app.overlay.as_ref().filter(|_| live) {
                                ui.allocate_ui_with_layout(vec2(f.image_w, MARKER_LEGEND_H), egui::Layout::top_down(egui::Align::Min), |ui| {
                                    ui.set_width(f.image_w);
                                    *legend = Some(marker_legend(ui, o, show_candidates));
                                });
                            }
                        };
                        if under_second || app.overlay.is_none() || !live {
                            ui.add_space(4.0);
                        } else {
                            legend_row(app, ui, &mut legend);
                        }
                        if let Some((view, sh)) = f.secondary {
                            let (row, _) = ui.allocate_exact_size(vec2(f.image_w, SECONDARY_HEADER_H), Sense::hover());
                            secondary_header(app, ui, row, view);
                            ui.add_space(4.0);
                            let (slot, _) = ui.allocate_exact_size(vec2(f.image_w, sh), Sense::hover());
                            secondary_slot = slot;
                            secondary_fitted = draw_feed(app, ui, slot, view, live, "camera_second_image").fitted;
                            shown_views.push(view);
                            if under_second && app.overlay.is_some() && live {
                                legend_row(app, ui, &mut legend);
                            } else {
                                ui.add_space(2.0);
                            }
                        }
                        settings_block(app, ui, &mut settings, &mut depth_line);
                    });
                    ui.add_space(4.0);
                    let (strip, _) = ui.allocate_exact_size(vec2(f.strip_w, column.response.rect.height()), Sense::hover());
                    histogram_rect = strip;
                    draw_distance_strip(app, ui, strip, live);
                });
                return;
            }
            // Header: title and the IR / Depth / Colour switch (the grip sits in the top-right corner).
            let (head, _) = ui.allocate_exact_size(vec2(ui.available_width(), INSET_HEADER_H), Sense::hover());
            ui.painter().text(pos2(head.left() + t.space_6, head.center().y), egui::Align2::LEFT_CENTER, "Camera", fonts::semibold(t.font_label), t.text);
            // Side by side the switch sits over the image column it switches, not over the settings.
            let seg_right = if side { head.left() + image_col_w } else { head.right() - 20.0 };
            view_switch(app, ui, Rect::from_min_max(pos2(seg_right - 164.0, head.top() + 2.0), pos2(seg_right, head.bottom() - 2.0)), has_depth, has_rgb);
            let image_block = |app: &mut ScanCraftApp, ui: &mut egui::Ui, image: &mut Rect, fitted: &mut Option<Rect>, histogram_rect: &mut Rect, caption: &mut Option<Rect>, live_action: &mut Option<crate::live_ai::LiveAction>| {
                let (row, _) = ui.allocate_exact_size(vec2(image_col_w, h), Sense::hover());
                // The 5:4 image slot at the left, the distance strip beside it (never inside it).
                let strip = Rect::from_min_max(pos2(row.right() - strip_w, row.top()), row.right_bottom());
                *histogram_rect = strip;
                *image = Rect::from_min_size(row.min, vec2(w, h));
                let drawn = draw_feed(app, ui, *image, primary, live, "camera_image");
                (*fitted, *caption, *live_action) = (drawn.fitted, drawn.caption, drawn.live_action);
                draw_distance_strip(app, ui, strip, live);
            };
            let legend_block = |app: &ScanCraftApp, ui: &mut egui::Ui, legend: &mut Option<LegendLayout>| {
                let show_candidates = app.prefs.show_marker_candidates;
                if let Some(o) = app.overlay.as_ref().filter(|_| live) {
                    ui.allocate_ui_with_layout(vec2(image_col_w, MARKER_LEGEND_H), egui::Layout::top_down(egui::Align::Min), |ui| {
                        ui.set_width(image_col_w);
                        *legend = Some(marker_legend(ui, o, show_candidates));
                    });
                } else {
                    ui.add_space(4.0);
                }
            };
            if side {
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing = vec2(0.0, 0.0);
                    ui.vertical(|ui| {
                        ui.spacing_mut().item_spacing = vec2(0.0, 0.0);
                        ui.set_width(image_col_w);
                        ui.add_space(4.0);
                        image_block(app, ui, &mut image, &mut fitted, &mut histogram_rect, &mut caption, &mut live_action);
                        legend_block(app, ui, &mut legend);
                    });
                    ui.add_space(SIDE_GAP);
                    ui.vertical(|ui| {
                        ui.spacing_mut().item_spacing = vec2(0.0, 0.0);
                        ui.set_width(SIDE_SETTINGS_W);
                        settings_block(app, ui, &mut settings, &mut depth_line);
                    });
                });
            } else {
                settings_block(app, ui, &mut settings, &mut depth_line);
                ui.add_space(4.0);
                image_block(app, ui, &mut image, &mut fitted, &mut histogram_rect, &mut caption, &mut live_action);
                legend_block(app, ui, &mut legend);
            }
        });
    });
    app.feeds_shown.set(crate::app::FeedSet::of(&shown_views));
    let rect = shown.response.rect;
    // Resize grip in the top-right corner: drag up / right to enlarge (not in Capture Focus,
    // whose size follows the window, nor under the large picture to choose the object in, which
    // covers this corner in a narrow window).
    if focus.is_none() && !app.object_picture_open() {
        let grip = Rect::from_min_size(pos2(rect.right() - 18.0, rect.top() + 2.0), vec2(16.0, 16.0));
        egui::Area::new(egui::Id::new("camera_inset_grip_area")).fixed_pos(grip.min).order(egui::Order::Foreground).show(ctx, |ui| {
            let (r, response) = ui.allocate_exact_size(grip.size(), Sense::drag());
            let hot = response.hovered() || response.dragged();
            let ink = if hot { t.text } else { t.text_dim };
            for i in 0..3 {
                let o = 4.0 + i as f32 * 4.0;
                ui.painter().line_segment([pos2(r.left() + 2.0, r.top() + o), pos2(r.left() + o, r.top() + 2.0)].map(|p| pos2(r.right() - (p.x - r.left()), p.y)), egui::Stroke::new(1.2, ink));
            }
            if response.dragged() {
                let d = response.drag_delta();
                app.inset_width = (app.inset_width + (d.x - d.y / 0.8) * 0.5).clamp(INSET_MIN_W, max_w.max(INSET_MIN_W));
            }
            if hot {
                ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeNeSw);
            }
            response.on_hover_text("Drag to resize the Camera View");
        });
    }
    InsetLayout { card: rect, settings, image, fitted, histogram: histogram_rect, legend, caption, live_action, secondary: secondary_slot, secondary_fitted, depth_line, focus: focus.is_some() }
}

/// The camera view drawn headless for layout tests, as [`central`] places it in a view
/// `view_w` x `content_h` (under the ribbon): width clamped, settings folded when short.
#[cfg(test)]
pub(crate) fn camera_inset_for_test(app: &mut ScanCraftApp, ctx: &egui::Context, view_w: f32, content_h: f32) -> InsetLayout {
    let max_w = inset_size_limits(app, view_w, content_h);
    app.fit_inset_width(max_w);
    let side = inset_layout_side(app, view_w, content_h);
    let focus = focus_geometry(app, view_w, content_h);
    let at = if focus.is_some() { pos2(kit::SHELL_GAP, BROWSER_CHIP_H + kit::SHELL_GAP) } else { pos2(kit::SHELL_GAP, content_h) };
    camera_inset(app, ctx, at, max_w, side, focus)
}

/// Marker colours: tracking (used for the pose), triangulated (3D, not used), detected only.
fn marker_colours(t: &Tokens) -> (egui::Color32, egui::Color32, egui::Color32) {
    (t.agent_ok, t.warning, t.text_dim)
}

/// Table markers under a turntable (`OverlayKind::Fixed`).
fn fixed_marker_colour(t: &Tokens) -> egui::Color32 {
    t.accent
}

/// The dots of the last frame over the IR image shown in `r`: green rings for markers that
/// carried the pose, amber for triangulated markers that did not, and, only with
/// `show_candidates` (the diagnostics switch "Show marker candidates"), grey outlines for dots
/// seen in this image only.
fn paint_marker_dots(painter: &egui::Painter, r: Rect, o: &scancraft_pipeline::ImageOverlay, show_candidates: bool) {
    use scancraft_pipeline::OverlayKind;
    if o.width == 0 || o.height == 0 {
        return;
    }
    let t = Tokens::get();
    let (green, amber, grey) = marker_colours(&t);
    let sx = r.width() / o.width as f32;
    let sy = r.height() / o.height as f32;
    let painter = painter.with_clip_rect(r);
    // Detected first, tracking last, so the important ones are on top.
    let mut points: Vec<_> = o.points.iter().filter(|p| show_candidates || p.kind != OverlayKind::Detected).collect();
    points.sort_by_key(|p| match p.kind {
        OverlayKind::Detected => 0,
        OverlayKind::Fixed => 1,
        OverlayKind::Triangulated => 2,
        OverlayKind::Tracking => 3,
    });
    for p in points {
        let c = pos2(r.left() + p.x * sx, r.top() + p.y * sy);
        let radius = (p.radius * sx).max(2.5) + 2.0;
        // A dark halo under every ring: the dots themselves are the brightest thing in the image.
        painter.circle_stroke(c, radius, egui::Stroke::new(if p.kind == OverlayKind::Tracking { 4.0 } else { 3.0 }, egui::Color32::from_black_alpha(170)));
        match p.kind {
            OverlayKind::Tracking => {
                painter.circle_stroke(c, radius, egui::Stroke::new(2.0, green));
                painter.circle_filled(c, 1.5, green);
            }
            OverlayKind::Triangulated => {
                painter.circle_stroke(c, radius, egui::Stroke::new(1.5, amber));
            }
            OverlayKind::Detected => {
                painter.circle_stroke(c, radius, egui::Stroke::new(1.0, grey));
            }
            // A table marker under a turntable: recognised, not used for the object (a square,
            // so it reads apart from the rings without relying on colour).
            OverlayKind::Fixed => {
                let half = radius * 0.85;
                painter.rect_stroke(Rect::from_center_size(c, vec2(2.0 * half, 2.0 * half)), 0.0, egui::Stroke::new(1.5, fixed_marker_colour(&t)), egui::StrokeKind::Middle);
            }
        }
    }
}

/// "Markers  ● 6 tracking  ● 3 in 3D, unused  ○ 11 seen" under the camera image; in a narrow
/// camera view "● 6 tracking  ● 3 unused  ○ 11 seen" (the tooltip says the rest).
fn marker_legend(ui: &mut egui::Ui, o: &scancraft_pipeline::ImageOverlay, show_candidates: bool) -> LegendLayout {
    use scancraft_pipeline::OverlayKind;
    let t = Tokens::get();
    let (green, amber, grey) = marker_colours(&t);
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), MARKER_LEGEND_H), Sense::hover());
    let painter = ui.painter();
    let font = egui::FontId::proportional(t.font_small);
    let cy = rect.center().y + 1.0;
    let tracking = o.count(OverlayKind::Tracking);
    let triangulated = o.count(OverlayKind::Triangulated);
    let seen = o.points.len();
    // Turntable passes: the table's markers, recognised and left out of the object's pose.
    let table = o.sets.map(|s| s.table);
    let text_w = |s: String, f: egui::FontId| painter.layout_no_wrap(s, f, t.text).size().x;
    let items_w = |unused: &str| -> f32 {
        let mut items = vec![format!("{tracking} tracking"), format!("{triangulated} {unused}"), format!("{seen} seen")];
        if let Some(n) = table {
            items.insert(1, format!("{n} table"));
        }
        items.into_iter().map(|s| 12.0 + text_w(s, font.clone()) + t.space_10).sum()
    };
    let full_w = t.space_6 + text_w("Markers".into(), fonts::semibold(t.font_small)) + t.space_10 + items_w("in 3D, unused");
    let compact = full_w > rect.width();
    let mut x = rect.left() + t.space_6;
    if !compact {
        let title = painter.text(pos2(x, cy), egui::Align2::LEFT_CENTER, "Markers", fonts::semibold(t.font_small), t.text);
        x = title.right() + t.space_10;
    }
    let unused = if compact { "unused" } else { "in 3D, unused" };
    let mut ink_right = x;
    // (count, label, colour, symbol: 0 bold ring, 1 ring, 2 square)
    let mut items = vec![(tracking, "tracking", green, 0), (triangulated, unused, amber, 1), (seen, "seen", grey, 1)];
    if let Some(n) = table {
        items.insert(1, (n, "table", fixed_marker_colour(&t), 2));
    }
    for (n, label, colour, symbol) in items {
        match symbol {
            0 => {
                painter.circle_stroke(pos2(x + 4.0, cy), 4.0, egui::Stroke::new(2.0, colour));
            }
            1 => {
                painter.circle_stroke(pos2(x + 4.0, cy), 4.0, egui::Stroke::new(1.5, colour));
            }
            _ => {
                painter.rect_stroke(Rect::from_center_size(pos2(x + 4.0, cy), vec2(7.0, 7.0)), 0.0, egui::Stroke::new(1.5, colour), egui::StrokeKind::Middle);
            }
        }
        let r = painter.text(pos2(x + 12.0, cy), egui::Align2::LEFT_CENTER, format!("{n} {label}"), font.clone(), t.text_dim);
        ink_right = r.right();
        x = r.right() + t.space_10;
    }
    let map_size = o.map.len();
    let matched = o.map.iter().filter(|m| m.1).count();
    let grey_note = if show_candidates { "" } else { "; not drawn, Display options > Show marker candidates" };
    let mut tip = format!(
        "{tracking} of {seen} dots in the left IR image carry this frame's pose (green).\n{triangulated} more were triangulated but not used (amber); the rest were seen by one camera only (grey{grey_note}).\nMarker map: {map_size} markers, {matched} matched this frame."
    );
    if let Some(sets) = o.sets {
        tip.push_str(&format!(
            "\n{} markers on the table under the turntable (blue squares) are recognised and kept out of the object's pose and map ({} table markers known).",
            sets.table, sets.table_known
        ));
    }
    if o.stale {
        tip.push_str("\nThe scanner repeated the previous IR image: no new marker observation this frame.");
    }
    response.on_hover_text(tip);
    LegendLayout { row: rect, ink_right }
}

/// GPU points for the marker map of the pass being captured (matched markers green) or of the
/// selected pass (grey), placed in the project frame. The alpha channel sets the disc size in the
/// overlay shader (alpha / 32 × point size).
fn marker_map_layer(app: &ScanCraftApp, t: &Tokens) -> Option<(u64, Arc<Vec<scancraft_render::GpuPoint>>)> {
    use crate::model::Node;
    let pass_id = match (app.active_pass, app.selection) {
        (Some(id), _) if app.capture != Capture::Idle => id,
        (_, Some(Node::Pass(id))) | (_, Some(Node::Frame(id, _))) => id,
        _ => return None,
    };
    let pass = app.passes.iter().find(|p| p.id == pass_id)?;
    // While capturing, the pass's map is its markers merged with the tracker's. Markers listed
    // where the pass has no points (Revo lists stickers on parts it cut from its preview) are
    // not drawn: Make Solid does not use them either.
    let on_scan = app.marker_use(pass);
    // A previewed pass is drawn at its candidate pose: its markers go with it.
    let world = app.marker_points(pass);
    let map: Vec<(glam::Vec3, bool)> = pass
        .markers
        .iter()
        .zip(world)
        .enumerate()
        .filter(|(k, _)| on_scan.as_ref().is_none_or(|u| u.on_scan.get(*k).copied().unwrap_or(true)))
        .map(|(_, (m, w))| (w, m.matched))
        .collect();
    if map.is_empty() || !pass.layer.visible {
        return None;
    }
    let (green, _, _) = marker_colours(t);
    let grey = t.timeline_marker;
    let points: Vec<scancraft_render::GpuPoint> = map
        .iter()
        .map(|(w, matched)| {
            let c = if *matched { green } else { grey };
            scancraft_render::GpuPoint { position: w.to_array(), normal: [0, 0, 127, 0], color: [c.r(), c.g(), c.b(), 128] }
        })
        .collect();
    // A generation from the content, so the renderer re-uploads only when the map changes.
    let mut h = std::collections::hash_map::DefaultHasher::new();
    use std::hash::{Hash, Hasher};
    for g in &points {
        g.position.map(f32::to_bits).hash(&mut h);
        g.color.hash(&mut h);
    }
    Some((h.finish() | 1 << 61, Arc::new(points)))
}

/// True if the scan mode's pose comes only from its pose estimator (laser lines are too sparse to
/// align on their own): until the first pose the pass waits, and a frame without a pose is lost.
pub(crate) fn pose_led(config: &scancraft_driver::ScanConfig) -> bool {
    matches!(config.light, scancraft_driver::LightSource::CrossLines | scancraft_driver::LightSource::SingleLine)
}

/// Status while the laser planes cannot calibrate because the lines are too faint
/// (`TrackingStatus::laser_faint`).
pub(crate) const FAINT_LINES: &str = "Laser lines too faint to calibrate · use the Dark preset or a lighter surface";

/// Full-field HD with thin depth under a bright IR image (`TrackingStatus::room_light`): the
/// scanner's own pattern drowns in room light; exposure does not help (it had no measurable
/// effect on Full-field depth), less light does.
pub(crate) const ROOM_LIGHT: &str = "Too much room light · little depth · dim the lights or shade the part";

/// Exposure x gain at which the room-light test was measured (General preset, 3000 us / gain 1;
/// `scancraft_pipeline::room_light`).
const ROOM_LIGHT_CAMERA: f32 = 3000.0;

/// Whether the room-light hint (`TrackingStatus::room_light`) may be shown with these camera
/// settings. The test is an absolute IR brightness measured at 3000 us / gain 1: a raised
/// exposure or gain (the slider, the scanner's + / −, the Dark or Face preset) brightens the IR
/// image by itself, so a dark room would read as room light while the thin depth comes from the
/// exposure. Above the measured level (with a little room) the hint stays off; below it the
/// test is only stricter.
pub(crate) fn room_light_hint(status: &scancraft_slam::TrackingStatus, config: &scancraft_driver::ScanConfig) -> bool {
    status.room_light && (config.depth_exposure_us as f32 * config.depth_gain.max(1) as f32) <= ROOM_LIGHT_CAMERA * 1.25
}

/// Marker-placed depth faster than the fusion limit (`TrackingStatus::too_fast_to_fuse`): the
/// pose is followed, the frames add no points.
pub(crate) const TOO_FAST_TO_FUSE: &str = "Slow down · too fast to add points";

/// Laser modes tracked by markers before the first pose (against a stored map: `app_hints.rs`).
pub(crate) const WAITING_FOR_MARKERS: &str = "Waiting for markers · aim at four or more";

const CALIBRATING: &str = "Calibrating the laser lines";

/// Dot-tracked Cross Lines (Color / Feature) without stored planes never calibrate on their own:
/// the pass adds no line points until a Marker pass has calibrated them (review F1, 2026-12-27).
pub(crate) const NO_STORED_PLANES: &str = "No stored laser planes · scan once with Marker tracking first";

const TOO_FAINT: &str = "Laser lines too faint to calibrate";

/// A calibrating message with the calibration's progress after its first words ("Calibrating the
/// laser lines 35 % · sweep slowly over the markers", "Laser lines too faint to calibrate (35 %)
/// · …"), so the user sees how much sweeping is left and whether it still moves; other messages,
/// and calibrations without a progress value, unchanged. Never 100 % while calibrating.
pub(crate) fn with_calibration_progress(text: &str, status: Option<&scancraft_slam::TrackingStatus>) -> String {
    let Some(p) = status.and_then(|s| s.laser_progress) else { return text.to_string() };
    let percent = (100.0 * p).clamp(0.0, 99.0).floor();
    if let Some(rest) = text.strip_prefix(CALIBRATING) {
        format!("{CALIBRATING} {percent:.0} %{rest}")
    } else if let Some(rest) = text.strip_prefix(TOO_FAINT) {
        format!("{TOO_FAINT} ({percent:.0} %){rest}")
    } else {
        text.to_string()
    }
}

/// What a pose-led mode waits for before its first pose (`None` for other modes, which start
/// on the first frame with geometry). `pose_without_points`: the pose source placed the frame but
/// the laser lines gave too few points to start the model (planes still calibrating, the line on
/// a dark patch or out of range), so the wait is for line points, not for markers or dots.
pub(crate) fn waiting_for(config: &scancraft_driver::ScanConfig, pose_without_points: bool, laser_calibrating: bool) -> Option<&'static str> {
    use scancraft_driver::TrackingMode;
    if !pose_led(config) {
        return None;
    }
    if laser_calibrating {
        // Dot-tracked Cross Lines never calibrate on their own: without stored planes they wait
        // for a Marker pass (review F1, 2026-12-27).
        if config.light == scancraft_driver::LightSource::CrossLines && matches!(config.tracking, TrackingMode::Color | TrackingMode::Feature) {
            return Some(NO_STORED_PLANES);
        }
        return Some("Calibrating the laser lines");
    }
    if pose_without_points {
        return Some("Waiting for laser line points");
    }
    Some(match config.tracking {
        TrackingMode::Marker | TrackingMode::GlobalMarker => "Waiting for markers",
        // Cross Lines + Color / Feature are placed by the dot pattern.
        TrackingMode::Color => "Waiting for the dot pattern",
        TrackingMode::Feature if config.light == scancraft_driver::LightSource::CrossLines => "Waiting for the dot pattern",
        TrackingMode::Feature => "Waiting for a pose",
    })
}

/// Turntable marker passes: the markers in view are only the table's (fewer than four on the
/// turntable, three or more on the table) while no pose comes.
pub(crate) const ONLY_TABLE_MARKERS: &str = "Only table markers in view · aim at the turntable's markers";
/// Turntable marker passes waiting for the turntable to be found in the depth.
pub(crate) const FINDING_TURNTABLE: &str = "Finding the turntable · keep it and the object in view";
/// Turntable marker passes: the table's markers moved in the image (a held or knocked scanner).
pub(crate) const SCANNER_MOVED: &str = "Scanner moved · the turntable area follows the table markers";
/// Handheld marker passes whose markers move as two rigid groups.
pub(crate) const TWO_MARKER_GROUPS: &str = "Markers move in two groups · for a turntable set Motion to Turntable";

/// What the marker groups of a marker pass ask of the user (`overlay` from the marker tracker).
/// `urgent`: messages that come before the tracking pill (no pose without them); otherwise hints
/// shown only when tracking has nothing to say.
pub(crate) fn marker_groups_pill(
    overlay: Option<&scancraft_pipeline::ImageOverlay>,
    status: Option<&scancraft_slam::TrackingStatus>,
    config: &scancraft_driver::ScanConfig,
    urgent: bool,
) -> Option<&'static str> {
    use scancraft_driver::{TrackingMode, TurntableMode};
    use scancraft_slam::TrackingState;
    if !matches!(config.tracking, TrackingMode::Marker | TrackingMode::GlobalMarker) {
        return None;
    }
    let o = overlay?;
    if config.turntable_mode == TurntableMode::HandheldFreeform || (config.turntable_mode == TurntableMode::Auto && o.sets.is_none()) {
        return (!urgent && o.two_groups).then_some(TWO_MARKER_GROUPS);
    }
    let sets = o.sets?;
    let no_pose = status.is_none_or(|s| matches!(s.state, TrackingState::Lost | TrackingState::Idle));
    if urgent {
        if sets.waiting_for_region {
            return Some(FINDING_TURNTABLE);
        }
        return (no_pose && sets.turntable < 4 && sets.table >= 3).then_some(ONLY_TABLE_MARKERS);
    }
    if config.turntable_mode == TurntableMode::Auto && !sets.scanner_moved {
        return Some("Auto · Turntable detected");
    }
    sets.scanner_moved.then_some(SCANNER_MOVED)
}

/// The pill while a continued pass looks for its place (marker modes / others).
pub(crate) const LOCATING_MARKERS: &str = "Locating · aim at the markers already scanned";
pub(crate) const LOCATING_SURFACE: &str = "Locating · aim at the scanned area";
pub(crate) const LOCATING_ALIKE: &str = "The part looks alike from several sides · start a new pass";
pub(crate) const LOCATING_NO_PICTURES: &str = "Locating by shape · not found? Start a new pass and align it";
pub(crate) const LOCATING_NO_PICTURES_ALIKE: &str = "Looks alike from several sides · start a new pass and align it";
/// Lost, and only flat surface in view, which looks the same everywhere.
pub(crate) const LOST_ON_FLAT: &str = "Tracking lost · aim at the object, not only the table";

/// The recording pill's tracking message, `None` for the plain "Recording · Pass N" line.
/// Laser modes report `Idle` until the first pose (STATUS B2: they used to say nothing, and the
/// status bar kept "Tracking" while no pose came); a frame that has a pose but no line points to
/// start the model asks for the lines instead.
#[cfg(test)]
pub(crate) fn tracking_pill(status: Option<&scancraft_slam::TrackingStatus>, config: &scancraft_driver::ScanConfig) -> Option<(Tone, &'static str)> {
    use scancraft_driver::TrackingMode;
    tracking_pill_locating(status, config, matches!(config.tracking, TrackingMode::Marker | TrackingMode::GlobalMarker))
}

/// [`tracking_pill`] with how the capture locates: `locate_by_markers` only when it has markers
/// to locate against (a Marker pass with fewer than 4 markers locates by its surface).
pub(crate) fn tracking_pill_locating(status: Option<&scancraft_slam::TrackingStatus>, config: &scancraft_driver::ScanConfig, locate_by_markers: bool) -> Option<(Tone, &'static str)> {
    use scancraft_driver::TrackingMode;
    use scancraft_slam::TrackingState;
    let markers = matches!(config.tracking, TrackingMode::Marker | TrackingMode::GlobalMarker);
    let status = status?;
    match status.state {
        // Continue Pass: nothing is fused until the scanner has found its place.
        TrackingState::Lost | TrackingState::Idle if status.locating && locate_by_markers => Some((Tone::Warning, LOCATING_MARKERS)),
        TrackingState::Lost | TrackingState::Idle if status.locating && status.sides_alike && status.pictures_unusable => Some((Tone::Warning, LOCATING_NO_PICTURES_ALIKE)),
        TrackingState::Lost | TrackingState::Idle if status.locating && status.sides_alike => Some((Tone::Warning, LOCATING_ALIKE)),
        TrackingState::Lost | TrackingState::Idle if status.locating && status.pictures_unusable => Some((Tone::Warning, LOCATING_NO_PICTURES)),
        TrackingState::Lost | TrackingState::Idle if status.locating => Some((Tone::Warning, LOCATING_SURFACE)),
        // Too faint to calibrate: waiting and sweeping does not help, a brighter preset does.
        TrackingState::Idle | TrackingState::Tracking | TrackingState::Slow if pose_led(config) && status.laser_calibrating && status.laser_faint => {
            Some((Tone::Error, FAINT_LINES))
        }
        // The light planes are calibrated from lines crossing markers (once per scanner).
        TrackingState::Idle | TrackingState::Tracking | TrackingState::Slow if pose_led(config) && status.laser_calibrating && markers && config.light == scancraft_driver::LightSource::CrossLines => {
            Some((Tone::Warning, "Calibrating the laser lines · sweep slowly over the markers"))
        }
        // Dot-tracked Cross Lines (Color / Feature) have no markers and never calibrate on their
        // own: without stored planes the pass adds no lines until a Marker pass calibrated them.
        TrackingState::Idle | TrackingState::Tracking | TrackingState::Slow if pose_led(config) && status.laser_calibrating && config.light == scancraft_driver::LightSource::CrossLines && matches!(config.tracking, TrackingMode::Color | TrackingMode::Feature) => {
            Some((Tone::Warning, NO_STORED_PLANES))
        }
        TrackingState::Idle | TrackingState::Tracking | TrackingState::Slow if pose_led(config) && status.laser_calibrating => Some((Tone::Warning, "Calibrating the laser lines")),
        TrackingState::Lost if pose_led(config) && markers => Some((Tone::Error, "Tracking lost · aim back at the markers")),
        TrackingState::Lost if status.only_flat => Some((Tone::Error, LOST_ON_FLAT)),
        TrackingState::Lost => Some((Tone::Error, "Tracking lost · aim back at the scanned area")),
        // Speed first: slowing down is what the user can do at once, and above the fusion limit
        // nothing is added at all. The room-light hint shows once the speed is fine.
        TrackingState::Idle | TrackingState::Slow if status.too_fast_to_fuse => Some((Tone::Warning, TOO_FAST_TO_FUSE)),
        TrackingState::Slow => Some((Tone::Warning, "Slow down · moving too fast")),
        TrackingState::Idle | TrackingState::Tracking if room_light_hint(status, config) => Some((Tone::Warning, ROOM_LIGHT)),
        TrackingState::Idle if pose_led(config) && status.pose_without_points => {
            Some((Tone::Warning, "No laser line points yet · aim the lines at the object"))
        }
        TrackingState::Idle if pose_led(config) && markers => Some((Tone::Warning, WAITING_FOR_MARKERS)),
        // Cross Lines + Color / Feature wait for the dot pattern to place the frame.
        TrackingState::Idle if pose_led(config) && matches!(config.tracking, TrackingMode::Color | TrackingMode::Feature) && config.light == scancraft_driver::LightSource::CrossLines => {
            Some((Tone::Warning, "Waiting for the dot pattern · aim at the object"))
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The colours of the rings `paint_marker_dots` drew for `overlay` (thin coloured strokes;
    /// the dark halo under each ring is left out), one entry per circle outline.
    fn dot_rings(overlay: &scancraft_pipeline::ImageOverlay, show_candidates: bool) -> Vec<egui::Color32> {
        fn walk(shape: &egui::Shape, out: &mut Vec<egui::Color32>) {
            match shape {
                egui::Shape::Circle(c) if c.stroke.color.a() == 255 && c.fill == egui::Color32::TRANSPARENT => out.push(c.stroke.color),
                egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, out)),
                _ => {}
            }
        }
        let ctx = egui::Context::default();
        let input = egui::RawInput { screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(800.0, 700.0))), ..Default::default() };
        let out = crate::test_frame::run_ui(&ctx, input, |ui| {
            paint_marker_dots(ui.painter(), Rect::from_min_size(pos2(10.0, 10.0), vec2(640.0, 512.0)), overlay, show_candidates);
        });
        let mut rings = Vec::new();
        for clipped in &out.shapes {
            walk(&clipped.shape, &mut rings);
        }
        rings
    }

    fn mixed_overlay() -> scancraft_pipeline::ImageOverlay {
        use scancraft_pipeline::{OverlayKind, OverlayPoint};
        let at = |x: f32, kind| OverlayPoint { x, y: 100.0, radius: 3.0, kind };
        let points = vec![at(20.0, OverlayKind::Detected), at(60.0, OverlayKind::Tracking), at(100.0, OverlayKind::Detected), at(140.0, OverlayKind::Triangulated), at(180.0, OverlayKind::Fixed), at(220.0, OverlayKind::Detected)];
        scancraft_pipeline::ImageOverlay { width: 640, height: 512, points, map: Vec::new(), stale: false, sets: None, two_groups: false }
    }

    #[test]
    fn grey_marker_candidates_are_drawn_only_when_the_switch_is_on() {
        let t = Tokens::get();
        let (green, amber, grey) = marker_colours(&t);
        let o = mixed_overlay();
        let count = |rings: &[egui::Color32], c| rings.iter().filter(|r| **r == c).count();
        // Off (the default): the three detected-only dots leave no ring.
        let off = dot_rings(&o, false);
        assert_eq!(count(&off, grey), 0, "grey circles drawn with the switch off");
        // On: one grey outline per detected-only dot.
        let on = dot_rings(&o, true);
        assert_eq!(count(&on, grey), 3, "grey circles missing with the switch on");
        // The other kinds are the same either way: a green ring (plus its filled centre dot, not
        // a ring), an amber ring.
        for rings in [&off, &on] {
            assert_eq!(count(rings, green), 1, "tracking marker");
            assert_eq!(count(rings, amber), 1, "triangulated marker");
        }
        assert_eq!(on.len() - off.len(), 3, "only the grey rings differ");
        // The overlay itself still counts every dot (legend, status lines, capture files).
        assert_eq!(o.count(scancraft_pipeline::OverlayKind::Detected), 3);
        assert_eq!(o.points.len(), 6);
    }

    #[test]
    fn marker_candidates_are_off_by_default() {
        assert!(!crate::storage::Prefs::default().show_marker_candidates);
    }

    #[test]
    fn marker_passes_say_what_the_marker_groups_need() {
        use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
        use scancraft_pipeline::{ImageOverlay, MarkerSets};
        use scancraft_slam::{TrackingState, TrackingStatus};
        let status = |state| TrackingStatus {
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
        };
        let overlay = |sets: Option<MarkerSets>, two_groups| ImageOverlay { width: 640, height: 512, points: Vec::new(), map: Vec::new(), stale: false, sets, two_groups };
        let turntable = ScanConfig { tracking: TrackingMode::Marker, turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
        let handheld = ScanConfig { tracking: TrackingMode::Marker, turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let (lost, tracking) = (status(TrackingState::Lost), status(TrackingState::Tracking));

        let waiting = overlay(Some(MarkerSets { waiting_for_region: true, ..MarkerSets::default() }), false);
        assert_eq!(marker_groups_pill(Some(&waiting), Some(&lost), &turntable, true), Some(FINDING_TURNTABLE));
        // Only the table's markers in view and no pose: aim at the turntable.
        let table_only = overlay(Some(MarkerSets { turntable: 2, table: 9, table_known: 12, ..MarkerSets::default() }), false);
        assert_eq!(marker_groups_pill(Some(&table_only), Some(&lost), &turntable, true), Some(ONLY_TABLE_MARKERS));
        assert_eq!(marker_groups_pill(Some(&table_only), Some(&tracking), &turntable, true), None);
        // A moved scanner is a hint, after what tracking says.
        let moved = overlay(Some(MarkerSets { turntable: 9, table: 9, table_known: 12, scanner_moved: true, ..MarkerSets::default() }), false);
        assert_eq!(marker_groups_pill(Some(&moved), Some(&tracking), &turntable, true), None);
        assert_eq!(marker_groups_pill(Some(&moved), Some(&tracking), &turntable, false), Some(SCANNER_MOVED));
        // Handheld: only the two-groups hint, never the turntable ones.
        let two = overlay(None, true);
        let auto = ScanConfig { turntable_mode: TurntableMode::Auto, ..handheld.clone() };
        assert_eq!(marker_groups_pill(Some(&two), Some(&tracking), &auto, false), Some(TWO_MARKER_GROUPS));
        assert_eq!(marker_groups_pill(Some(&two), Some(&tracking), &handheld, false), Some(TWO_MARKER_GROUPS));
        assert_eq!(marker_groups_pill(Some(&two), Some(&tracking), &handheld, true), None);
        assert_eq!(marker_groups_pill(Some(&table_only), Some(&lost), &handheld, true), None);
        // Not a marker pass: nothing.
        let feature = ScanConfig { tracking: TrackingMode::Feature, ..turntable.clone() };
        assert_eq!(marker_groups_pill(Some(&table_only), Some(&lost), &feature, true), None);
    }

    #[test]
    fn a_locating_pass_says_where_to_aim() {
        use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
        use scancraft_slam::{TrackingState, TrackingStatus};
        let status = |state| TrackingStatus {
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
            locating: true,
            sides_alike: false,
            pictures_unusable: false,
            out_of_range: None,
        };
        let cross_marker = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        let full = ScanConfig::default();
        for state in [TrackingState::Lost, TrackingState::Idle] {
            assert_eq!(tracking_pill(Some(&status(state)), &cross_marker), Some((Tone::Warning, LOCATING_MARKERS)));
            assert_eq!(tracking_pill(Some(&status(state)), &full), Some((Tone::Warning, LOCATING_SURFACE)));
            let no_pictures = TrackingStatus { pictures_unusable: true, ..status(state) };
            assert_eq!(tracking_pill(Some(&no_pictures), &full), Some((Tone::Warning, LOCATING_NO_PICTURES)));
            let neither = TrackingStatus { sides_alike: true, ..no_pictures.clone() };
            assert_eq!(tracking_pill(Some(&neither), &full), Some((Tone::Warning, LOCATING_NO_PICTURES_ALIKE)));
            let alike = TrackingStatus { sides_alike: true, ..status(state) };
            assert_eq!(tracking_pill(Some(&alike), &full), Some((Tone::Warning, LOCATING_ALIKE)));
            assert_eq!(tracking_pill(Some(&alike), &cross_marker), Some((Tone::Warning, LOCATING_MARKERS)), "the markers still tell");
            // A Marker pass without markers to locate against locates by its surface.
            assert_eq!(tracking_pill_locating(Some(&status(state)), &cross_marker, false), Some((Tone::Warning, LOCATING_SURFACE)));
        }
        let located = TrackingStatus { locating: false, ..status(TrackingState::Tracking) };
        assert_eq!(tracking_pill(Some(&located), &full), None);
    }

    #[test]
    fn laser_modes_say_when_they_wait_for_a_pose() {
        use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
        use scancraft_slam::{TrackingState, TrackingStatus};
        let mode = |light, tracking| ScanConfig { light, tracking, ..ScanConfig::default() };
        let st = |state| TrackingStatus {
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
        };
        let pill = |state, config: &ScanConfig| tracking_pill(Some(&st(state)), config);
        let cross_marker = mode(LightSource::CrossLines, TrackingMode::Marker);
        assert_eq!(pill(TrackingState::Idle, &cross_marker), Some((Tone::Warning, "Waiting for markers · aim at four or more")));
        assert_eq!(pill(TrackingState::Lost, &cross_marker).map(|p| p.0), Some(Tone::Error));
        assert_eq!(pill(TrackingState::Tracking, &cross_marker), None);
        assert_eq!(tracking_pill(None, &cross_marker), None);
        let single_global = mode(LightSource::SingleLine, TrackingMode::GlobalMarker);
        assert_eq!(waiting_for(&single_global, false, false), Some("Waiting for markers"));
        let cross_color = mode(LightSource::CrossLines, TrackingMode::Color);
        assert_eq!(pill(TrackingState::Idle, &cross_color).map(|p| p.0), Some(Tone::Warning));
        assert_eq!(waiting_for(&cross_color, false, false), Some("Waiting for the dot pattern"));
        let cross_feature = mode(LightSource::CrossLines, TrackingMode::Feature);
        assert_eq!(pill(TrackingState::Idle, &cross_feature).map(|p| p.0), Some(Tone::Warning));
        assert_eq!(waiting_for(&cross_feature, false, false), Some("Waiting for the dot pattern"));
        // Modes that start on the first frame with geometry keep the plain line.
        let full_marker = mode(LightSource::FullFieldHd, TrackingMode::Marker);
        assert_eq!(pill(TrackingState::Idle, &full_marker), None);
        assert_eq!(waiting_for(&full_marker, false, false), None);
        assert_eq!(pill(TrackingState::Lost, &full_marker), Some((Tone::Error, "Tracking lost · aim back at the scanned area")));
        let flat = TrackingStatus { only_flat: true, ..st(TrackingState::Lost) };
        assert_eq!(tracking_pill(Some(&flat), &ScanConfig::default()), Some((Tone::Error, LOST_ON_FLAT)));
    }

    #[test]
    fn a_placed_laser_frame_without_line_points_asks_for_the_lines_not_the_markers() {
        // Markers or dots tracked, but the lines gave too few points to start the model (planes
        // still calibrating, a dark patch, out of range): the message is about the lines.
        use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
        use scancraft_slam::{TrackingState, TrackingStatus};
        let status = TrackingStatus {
            state: TrackingState::Idle,
            current_pose: Default::default(),
            inliers: 0,
            rmse_mm: 0.0,
            total_points_fused: 0,
            visibility_conflict: 0.0,
            keyframe: None,
            relocalized: false,
            pose_without_points: true,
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
        };
        for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker, TrackingMode::Color, TrackingMode::Feature] {
            let config = ScanConfig { light: LightSource::CrossLines, tracking, ..ScanConfig::default() };
            assert_eq!(tracking_pill(Some(&status), &config), Some((Tone::Warning, "No laser line points yet · aim the lines at the object")), "{tracking:?}");
            assert_eq!(waiting_for(&config, true, false), Some("Waiting for laser line points"), "{tracking:?}");
        }
        let full = ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        assert_eq!(tracking_pill(Some(&status), &full), None);
    }

    #[test]
    fn calibrating_laser_lines_says_so_and_asks_for_markers_in_a_marker_pass() {
        use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
        use scancraft_slam::{TrackingState, TrackingStatus};
        let status = |state| TrackingStatus {
            state,
            current_pose: Default::default(),
            inliers: 0,
            rmse_mm: 0.0,
            total_points_fused: 0,
            visibility_conflict: 0.0,
            keyframe: None,
            relocalized: false,
            pose_without_points: true,
            laser_calibrating: true,
            laser_faint: false,
            laser_progress: None,
            room_light: false,
            too_fast_to_fuse: false,
            only_flat: false,
            locating: false,
            sides_alike: false,
            pictures_unusable: false,
            out_of_range: None,
        };
        let marker = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        let color = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Color, ..ScanConfig::default() };
        let feature = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Feature, ..ScanConfig::default() };
        // Placed before any points, and after the model started (planes dropped by the check).
        for state in [TrackingState::Idle, TrackingState::Tracking] {
            assert_eq!(tracking_pill(Some(&status(state)), &marker), Some((Tone::Warning, "Calibrating the laser lines · sweep slowly over the markers")));
            // Dot-tracked passes never calibrate on their own: without stored planes they say
            // what to do first.
            for dots in [&color, &feature] {
                assert_eq!(
                    tracking_pill(Some(&status(state)), dots),
                    Some((Tone::Warning, NO_STORED_PLANES)),
                    "{:?}",
                    dots.tracking
                );
            }
        }
        assert_eq!(tracking_pill(Some(&status(TrackingState::Lost)), &marker), Some((Tone::Error, "Tracking lost · aim back at the markers")));
        assert_eq!(waiting_for(&marker, true, true), Some("Calibrating the laser lines"));
        assert_eq!(waiting_for(&feature, true, true), Some(NO_STORED_PLANES));
        // Lines too faint to calibrate: says so instead of asking to keep sweeping.
        for state in [TrackingState::Idle, TrackingState::Tracking] {
            let faint = TrackingStatus { laser_faint: true, ..status(state) };
            assert_eq!(tracking_pill(Some(&faint), &marker), Some((Tone::Error, FAINT_LINES)));
        }
        // Progress of a calibration from markers goes after the first words; never 100 % while
        // still calibrating.
        let at = |p| TrackingStatus { laser_progress: Some(p), ..status(TrackingState::Idle) };
        assert_eq!(with_calibration_progress("Calibrating the laser lines · sweep slowly over the markers", Some(&at(0.354))), "Calibrating the laser lines 35 % · sweep slowly over the markers");
        assert_eq!(with_calibration_progress("Calibrating the laser lines", Some(&at(1.0))), "Calibrating the laser lines 99 %");
        assert_eq!(with_calibration_progress("Calibrating the laser lines", Some(&status(TrackingState::Idle))), "Calibrating the laser lines");
        assert_eq!(with_calibration_progress("Tracking lost · aim back at the markers", Some(&at(0.5))), "Tracking lost · aim back at the markers");
        assert_eq!(with_calibration_progress(FAINT_LINES, Some(&at(0.45))), "Laser lines too faint to calibrate (45 %) · use the Dark preset or a lighter surface");
        // Single Line calibrates its one plane without markers: no request to sweep over them.
        let single = ScanConfig { light: LightSource::SingleLine, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        assert_eq!(tracking_pill(Some(&status(TrackingState::Idle)), &single), Some((Tone::Warning, "Calibrating the laser lines")));
    }

    #[test]
    fn full_field_under_room_light_asks_to_dim_the_lights() {
        use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
        use scancraft_slam::{TrackingState, TrackingStatus};
        let status = |state, room_light, too_fast_to_fuse| TrackingStatus {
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
            room_light,
            too_fast_to_fuse,
            only_flat: false,
            locating: false,
            sides_alike: false,
            pictures_unusable: false,
            out_of_range: None,
        };
        for tracking in [TrackingMode::Marker, TrackingMode::Feature] {
            // The General preset's camera, where the room-light test was measured.
            let full = ScanConfig { light: LightSource::FullFieldHd, tracking, depth_exposure_us: 3000, depth_gain: 1, ..ScanConfig::default() };
            assert_eq!(tracking_pill(Some(&status(TrackingState::Tracking, true, false)), &full), Some((Tone::Warning, ROOM_LIGHT)), "{tracking:?}");
            // A raised exposure or gain brightens the IR image by itself: no room-light hint.
            for (us, gain) in [(5100, 1), (3000, 2), (5400, 4), (42000, 1)] {
                let raised = ScanConfig { depth_exposure_us: us, depth_gain: gain, ..full.clone() };
                assert_eq!(tracking_pill(Some(&status(TrackingState::Tracking, true, false)), &raised), None, "{us} us / gain {gain}");
                assert!(!room_light_hint(&status(TrackingState::Tracking, true, false), &raised));
            }
            let lower = ScanConfig { depth_exposure_us: 2000, depth_gain: 1, ..full.clone() };
            assert_eq!(tracking_pill(Some(&status(TrackingState::Tracking, true, false)), &lower), Some((Tone::Warning, ROOM_LIGHT)));
            assert_eq!(tracking_pill(Some(&status(TrackingState::Idle, true, false)), &full), Some((Tone::Warning, ROOM_LIGHT)), "{tracking:?}");
            assert_eq!(tracking_pill(Some(&status(TrackingState::Tracking, false, false)), &full), None);
            // The speed wins over the room light: slowing down helps at once, and above the
            // fusion limit the frames add nothing.
            for room_light in [false, true] {
                assert_eq!(tracking_pill(Some(&status(TrackingState::Slow, room_light, false)), &full), Some((Tone::Warning, "Slow down · moving too fast")), "{tracking:?}");
                assert_eq!(tracking_pill(Some(&status(TrackingState::Slow, room_light, true)), &full), Some((Tone::Warning, TOO_FAST_TO_FUSE)), "{tracking:?}");
            }
            // Before anything is fused (Idle) too.
            assert_eq!(tracking_pill(Some(&status(TrackingState::Idle, true, true)), &full), Some((Tone::Warning, TOO_FAST_TO_FUSE)), "{tracking:?}");
            // Lost still says where to aim.
            assert_eq!(tracking_pill(Some(&status(TrackingState::Lost, true, true)), &full), Some((Tone::Error, "Tracking lost · aim back at the scanned area")));
        }
    }

    fn view() -> Rect {
        Rect::from_min_max(pos2(0.0, 0.0), pos2(800.0, 600.0))
    }

    fn anchor(hole: usize, x: f32, y: f32) -> (usize, egui::Pos2, egui::Vec2) {
        (hole, pos2(x, y), vec2(40.0, 11.0))
    }

    #[test]
    fn hole_labels_apart_stay_on_their_holes() {
        let anchors = [anchor(0, 100.0, 100.0), anchor(1, 500.0, 400.0)];
        let placed = place_hole_labels(&anchors, None, view(), 3.0);
        assert_eq!(placed.len(), 2, "both labels fit: {placed:?}");
        assert_eq!(placed[0].center, pos2(100.0, 100.0));
        assert_eq!(placed[1].center, pos2(500.0, 400.0));
    }

    #[test]
    fn hole_labels_that_would_collide_move_aside() {
        // Two holes 4 pt apart: the second label cannot stay on its hole but the view has room
        // beside it.
        let anchors = [anchor(0, 400.0, 300.0), anchor(1, 404.0, 300.0)];
        let placed = place_hole_labels(&anchors, None, view(), 3.0);
        assert_eq!(placed.len(), 2, "the crowded label moves aside instead of vanishing: {placed:?}");
        assert_eq!(placed[0].center, pos2(400.0, 300.0), "the first label keeps its hole");
        for (i, a) in placed.iter().enumerate() {
            for b in &placed[i + 1..] {
                assert!(!a.rect.expand(1.0).intersects(b.rect), "labels overlap: {a:?} / {b:?}");
            }
        }
    }

    #[test]
    fn a_label_with_no_free_place_is_left_out() {
        // Nine labels fit round one point; the tenth has nowhere to go.
        let anchors: Vec<_> = (0..12).map(|i| anchor(i, 400.0, 300.0)).collect();
        let placed = place_hole_labels(&anchors, None, view(), 3.0);
        assert!(placed.len() >= 9 && placed.len() < 12, "crowded labels are skipped, not stacked: {}", placed.len());
        for (i, a) in placed.iter().enumerate() {
            for b in &placed[i + 1..] {
                assert!(!a.rect.expand(1.0).intersects(b.rect), "labels overlap: {a:?} / {b:?}");
            }
        }
    }

    #[test]
    fn the_hole_under_the_pointer_always_shows_its_label() {
        let anchors: Vec<_> = (0..12).map(|i| anchor(i, 400.0, 300.0)).collect();
        let without = place_hole_labels(&anchors, None, view(), 3.0);
        assert!(!without.iter().any(|l| l.hole == 11), "this one is normally left out");
        let placed = place_hole_labels(&anchors, Some(11), view(), 3.0);
        assert!(placed.iter().any(|l| l.hole == 11), "the hovered hole shows: {placed:?}");
        assert_eq!(placed[0].hole, 11, "it is laid out first");
        for (i, a) in placed.iter().enumerate() {
            for b in &placed[i + 1..] {
                assert!(!a.rect.expand(1.0).intersects(b.rect), "the others make room: {a:?} / {b:?}");
            }
        }
    }

    #[test]
    fn hole_labels_stay_inside_the_view() {
        // A hole at the corner: the label is pulled inside the view instead of being cut off.
        let anchors = [anchor(0, 2.0, 3.0)];
        let placed = place_hole_labels(&anchors, None, view(), 3.0);
        assert_eq!(placed.len(), 1);
        assert!(view().contains_rect(placed[0].rect), "the label is inside the view: {:?}", placed[0].rect);
        let forced = place_hole_labels(&anchors, Some(0), view(), 3.0);
        assert!(view().contains_rect(forced[0].rect), "the hovered label too: {:?}", forced[0].rect);
    }
}

/// Clicks on the live colour view while the AI mask is on: left click locks the object, Shift or
/// right click marks background, a drag draws a box round the object. With `exclude` a plain
/// click marks background too.
pub(crate) fn live_mask_gestures(app: &mut ScanCraftApp, ui: &egui::Ui, resp: &egui::Response, image: Rect, exclude: bool) -> Option<crate::live_ai::LiveAction> {
    let action = object_gesture(ui, resp, image, exclude);
    if let Some(a) = action {
        app.trigger_live_ai(a);
    }
    resp.clone().on_hover_text(OBJECT_GESTURES);
    action
}

/// How the object is chosen in a colour picture, on Scan and on Clean. The box comes first: a click
/// alone often finds only one part of an object with several colours.
pub(crate) const OBJECT_GESTURES: &str = "Drag a box round the object · Click: the part under the pointer · Shift or right click: not the object";

/// A click or a drawn box on the picture at `image`; draws the box while it is dragged.
pub(crate) fn object_gesture(ui: &egui::Ui, resp: &egui::Response, image: Rect, exclude: bool) -> Option<crate::live_ai::LiveAction> {
    use crate::live_ai::action_from_gesture;
    let shift = exclude || ui.input(|i| i.modifiers.shift);
    let id = resp.id.with("live-mask-drag");
    if resp.drag_started_by(egui::PointerButton::Primary) {
        // Where the button went down: a quick drag is noticed only further on.
        if let Some(p) = ui.input(|i| i.pointer.press_origin()).or_else(|| resp.interact_pointer_pos()) {
            ui.data_mut(|d| d.insert_temp(id, p));
        }
    }
    let drag_from = ui.data(|d| d.get_temp::<egui::Pos2>(id));
    if let (true, Some(from), Some(now)) = (resp.dragged_by(egui::PointerButton::Primary), drag_from, resp.interact_pointer_pos()) {
        ui.painter().rect_stroke(Rect::from_two_pos(from, now).intersect(image), 0.0, egui::Stroke::new(1.5, Tokens::get().agent_ok), egui::StrokeKind::Inside);
    }
    if resp.drag_stopped_by(egui::PointerButton::Primary) {
        match (drag_from, resp.interact_pointer_pos().or_else(|| ui.input(|i| i.pointer.latest_pos()))) {
            (Some(s), Some(e)) => action_from_gesture(image, s, e, shift, false),
            _ => None,
        }
    } else if resp.clicked() || resp.secondary_clicked() {
        resp.interact_pointer_pos().and_then(|p| action_from_gesture(image, p, p, shift, resp.secondary_clicked()))
    } else {
        None
    }
}

/// What AI Object needs from the user, over the colour image: wrapped to the image's width
/// and kept inside it. Returns where it was drawn.
fn live_mask_caption(app: &ScanCraftApp, ui: &egui::Ui, image: Rect) -> Option<Rect> {
    let t = Tokens::get();
    let phase = app.live_ai.hud().phase;
    let text = match app.object_phase_message(&phase) {
        Some(m) => m,
        None if !app.live_ai.is_enabled() => return None,
        // Switched on in a running stream: nothing is known about the object yet.
        None if phase == crate::live_ai::LivePhase::Off => "Starting AI Object…".to_string(),
        None if app.capture == Capture::Idle => "Object chosen".to_string(),
        None => "Capturing only the object".to_string(),
    };
    let colour = if phase.is_recording() { t.agent_ok } else { t.warning };
    let font = egui::FontId::proportional(t.font_body);
    let row_height = ui.fonts_mut(|fonts| fonts.row_height(&font));
    let rows = ((image.height() - 12.0) / row_height) as usize;
    if rows == 0 {
        return None;
    }
    let mut job = egui::text::LayoutJob::simple(text.clone(), font, colour, (image.width() - 12.0).max(10.0));
    job.wrap.max_rows = rows;
    job.wrap.overflow_character = Some('…');
    let galley = ui.painter().layout_job(job);
    if galley.elided {
        ui.interact(image, ui.id().with("live_mask_caption"), Sense::hover()).on_hover_text(text);
    }
    let at = pos2(image.left() + 6.0, image.bottom() - 6.0 - galley.size().y);
    let drawn = Rect::from_min_size(at, galley.size());
    // A dark backing keeps the words readable on a bright frame.
    let painter = ui.painter().with_clip_rect(image);
    painter.rect_filled(drawn.expand(3.0), t.radius_sm, egui::Color32::from_black_alpha(140));
    painter.galley(at, galley, colour);
    Some(drawn)
}
