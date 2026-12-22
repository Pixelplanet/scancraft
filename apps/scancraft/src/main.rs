//! ScanCraft: a desktop workbench for 3D scanners, in SolidCraft's look.
//!
//! `scancraft <project>` opens a project file, bundle or project folder (what a double-click in
//! Explorer does); `scancraft --mock` connects the built-in simulated scanner at start;
//! `scancraft --connect <ip>` connects a network scanner at start. See `cli.rs`. A start while
//! ScanCraft runs hands its project to the running app and ends (`single_instance.rs`).
//!
//! The Windows release build is a GUI program (no console window opens with it). What it prints
//! still reaches a terminal it was started from: the command-line modes attach to that terminal's
//! console (`console`), and output redirected to a file or pipe is written there as before.

// Release builds on Windows: no console window next to the app.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod ai_pack;
mod ai_segment;
mod alignment;
#[cfg(test)]
mod build_info;
#[cfg(test)]
mod clean_eval;
mod capture;
mod app;
mod app_clean;
mod cli;
mod dev;
mod distance_histogram;
mod file_picker;
mod imports;
mod isolation;
mod live_ai;
#[cfg(test)]
mod live_ai_bench;
#[cfg(test)]
mod live_ai_truth;
mod logfile;
mod model;
mod param_sender;
mod plane_cut;
mod removal;
mod project;
mod replay;
#[cfg(test)]
mod ff_vs_laser;
mod scan_modes;
mod scene_basis;
mod scanner_buttons;
mod scanner_wifi;
mod session_close;
mod single_instance;
mod storage;
mod stream_status;
mod ui_ai;
mod ui_dock;
mod ui_history;
mod ui_marker_maps;
mod ui_orient;
mod ui_panels;
mod ui_setup;
mod ui_shell;
mod ui_viewport;
mod worker;
#[cfg(test)]
mod worker_speed;

use std::sync::Arc;

use eframe::egui;
use tokio::runtime::Runtime;

use crate::app::{Capture, ScanCraftApp};
use crate::model::Stage;

/// The app's window and taskbar icon (the exe's own icon is embedded by `build.rs`). Replace
/// `packaging/icons/scancraft.png` to change it.
const ICON_PNG: &[u8] = include_bytes!("../../../packaging/icons/scancraft.png");

/// The terminal a start came from. A GUI program on Windows gets no console, so what it prints
/// would be lost: the modes that print attach to the console of the terminal that started them
/// (when there is one; output redirected to a file or pipe needs none and is left alone). A window
/// start lets go of it again, since closing an attached terminal would end the app with it.
mod console {
    /// Attaches to the parent's console when standard output and error go nowhere. True when it
    /// attached.
    #[cfg(windows)]
    pub fn attach() -> bool {
        use windows_sys::Win32::System::Console::{AttachConsole, GetStdHandle, ATTACH_PARENT_PROCESS, STD_ERROR_HANDLE, STD_OUTPUT_HANDLE};
        // SAFETY: plain Win32 calls without pointers.
        unsafe {
            let unset = |h: windows_sys::Win32::Foundation::HANDLE| h.is_null() || h == windows_sys::Win32::Foundation::INVALID_HANDLE_VALUE;
            if !unset(GetStdHandle(STD_OUTPUT_HANDLE)) && !unset(GetStdHandle(STD_ERROR_HANDLE)) {
                return false;
            }
            AttachConsole(ATTACH_PARENT_PROCESS) != 0
        }
    }

    /// Lets go of a console `attach` attached to.
    #[cfg(windows)]
    pub fn detach() {
        // SAFETY: plain Win32 call.
        unsafe {
            windows_sys::Win32::System::Console::FreeConsole();
        }
    }

    #[cfg(not(windows))]
    pub fn attach() -> bool {
        false
    }

    #[cfg(not(windows))]
    pub fn detach() {}
}

/// The wgpu backends the window may use. Windows: no OpenGL. wgpu's GL (WGL) backend keeps a hidden
/// top-level window ("wgpu Device Class ...") on a thread that never handles messages, so Windows
/// takes the app for hung and the Restart Manager (Setup's "close applications", Windows Update)
/// refuses to close it at once with ERROR_FAIL_SHUTDOWN (351). Measured 2026-12-03 on an AMD PC:
/// with GL loaded 351 at once; with DX12 alone and with DX12 + Vulkan (this default) the manager
/// closed the app. DX12 and Vulkan cover the GPUs the app supports; GL is added only when they
/// offer no graphics card, neither a real one nor Microsoft's software adapter, or only the
/// software one while GL reaches a real card ([`backends_after_probe`]). `WGPU_BACKEND` still
/// decides when set.
fn window_backends(from_env: Option<wgpu::Backends>) -> wgpu::Backends {
    from_env.unwrap_or(if cfg!(windows) { wgpu::Backends::PRIMARY } else { wgpu::Backends::PRIMARY | wgpu::Backends::GL })
}

/// The backends after looking for adapters: `primary` are the device types DX12 and Vulkan offer.
/// GL is added when they offer none at all, or only a software adapter (Microsoft's WARP, which
/// DX12 nearly always offers) while GL reaches a real graphics card (`gl_has_card`, asked only
/// then: an older card below Direct3D 12 without a Vulkan driver). An app that draws on its card
/// is worth more than one an installer can close; eframe cannot try again after a failed start,
/// since winit makes one event loop per process.
fn backends_after_probe(backends: wgpu::Backends, primary: &[wgpu::DeviceType], gl_has_card: impl FnOnce() -> bool) -> wgpu::Backends {
    if backends.contains(wgpu::Backends::GL) {
        return backends;
    }
    let card = primary.iter().any(|t| *t != wgpu::DeviceType::Cpu);
    if primary.is_empty() || (!card && gl_has_card()) {
        backends | wgpu::Backends::GL
    } else {
        backends
    }
}

/// The device types the adapters of `backends` have (logged).
fn probe_adapters(rt: &Runtime, backends: wgpu::Backends) -> Vec<wgpu::DeviceType> {
    let mut desc = wgpu::InstanceDescriptor::new_without_display_handle_from_env();
    desc.backends = backends;
    let adapters = rt.block_on(wgpu::Instance::new(desc).enumerate_adapters(backends));
    adapters
        .iter()
        .map(|a| {
            let info = a.get_info();
            log::info!("graphics: adapter {} ({:?}) on {:?}", info.name, info.device_type, info.backend);
            info.device_type
        })
        .collect()
}

/// The backends the window starts with. On Windows without `WGPU_BACKEND`, the adapters DX12 and
/// Vulkan offer are looked at first (and logged); with none, or only a software one while GL
/// reaches a graphics card, GL is added and a warning logged. (The GL probe's instance, with its
/// hidden window, is dropped again before the window starts.)
fn startup_backends(rt: &Runtime) -> wgpu::Backends {
    let from_env = wgpu::Backends::from_env();
    let backends = window_backends(from_env);
    if !cfg!(windows) || from_env.is_some() {
        return backends;
    }
    let primary = probe_adapters(rt, backends);
    let chosen = backends_after_probe(backends, &primary, || probe_adapters(rt, wgpu::Backends::GL).iter().any(|t| *t != wgpu::DeviceType::Cpu));
    if chosen != backends {
        log::warn!("graphics: DX12 and Vulkan offer no graphics card, so OpenGL is used as well; installers and Windows Update then cannot close ScanCraft (its hidden window does not answer them): quit it before installing");
    } else if !primary.is_empty() && primary.iter().all(|t| *t == wgpu::DeviceType::Cpu) {
        log::warn!("graphics: DX12 and Vulkan offer only a software adapter, and OpenGL no graphics card either; the views will be slow");
    }
    chosen
}

/// The window's options: size, icon, depth buffer, and a wgpu setup that creates its instance with
/// exactly `backends` (set here, not left to eframe's default, which includes GL).
fn native_options(backends: wgpu::Backends) -> eframe::NativeOptions {
    let mut viewport = egui::ViewportBuilder::default().with_title(ui_shell::window_title()).with_inner_size([1440.0, 900.0]).with_min_inner_size([1100.0, 680.0]);
    if let Some(icon) = window_icon() {
        viewport = viewport.with_icon(Arc::new(icon));
    }
    let mut setup = egui_wgpu::WgpuSetupCreateNew::without_display_handle();
    setup.instance_descriptor.backends = backends;
    let mut options = eframe::NativeOptions { viewport, depth_buffer: 32, ..Default::default() };
    options.wgpu_options.wgpu_setup = egui_wgpu::WgpuSetup::CreateNew(setup);
    options
}

/// Stops `device` the way the app's quit does (`ScanCraftApp::shutdown`: stop the scan and the
/// preview, disconnect; at most `app::SHUTDOWN_WAIT`, which covers the USB reader's stop), from the window procedure when Windows ends the session.
/// Holds only a runtime handle, never the runtime: dropping the runtime at the end of `main` must
/// still wait for running jobs (a save).
fn scanner_stop(device: crate::model::SharedDevice, rt: tokio::runtime::Handle) -> session_close::ScannerStop {
    Arc::new(move || {
        if tokio::runtime::Handle::try_current().is_ok() {
            log::warn!("session end: cannot stop the scanner from inside the async runtime");
            return false;
        }
        let device = device.clone();
        rt.block_on(async move {
            let stop = async move {
                let mut dev = device.lock().await;
                let _ = dev.stop_scan().await;
                let _ = dev.stop_preview().await;
                let _ = dev.disconnect().await;
            };
            tokio::time::timeout(crate::app::SHUTDOWN_WAIT, stop).await.is_ok()
        })
    })
}

/// Tells the user that the window could not start (the release build has no console).
#[cfg(windows)]
fn show_start_error(message: &str) {
    use windows_sys::Win32::UI::WindowsAndMessaging::{MessageBoxW, MB_ICONERROR, MB_OK};
    let text: Vec<u16> = message.encode_utf16().chain(std::iter::once(0)).collect();
    let title: Vec<u16> = "ScanCraft".encode_utf16().chain(std::iter::once(0)).collect();
    // SAFETY: both strings are NUL-terminated and live for the call; no owner window.
    unsafe {
        MessageBoxW(std::ptr::null_mut(), text.as_ptr(), title.as_ptr(), MB_OK | MB_ICONERROR);
    }
}

/// The window icon from the embedded PNG (none if it cannot be decoded).
fn window_icon() -> Option<egui::IconData> {
    let img = image::load_from_memory_with_format(ICON_PNG, image::ImageFormat::Png).ok()?.into_rgba8();
    let (width, height) = img.dimensions();
    Some(egui::IconData { rgba: img.into_raw(), width, height })
}

struct ScanCraft {
    app: ScanCraftApp,
    script: Option<dev::Script>,
    /// Projects handed over by later starts (`single_instance`).
    handovers: Option<std::sync::mpsc::Receiver<single_instance::Handover>>,
    /// Set when the app ends: later starts are no longer handed over to it.
    closing: Option<Arc<std::sync::atomic::AtomicBool>>,
    /// Windows' question before an installer closes the app (`session_close`).
    session_close: Arc<session_close::SessionClose>,
    /// A close was asked for while a capture ran: close once the normal stop has ended it.
    close_when_idle: bool,
    /// The connection the session-end scanner stop is set for (its device's address, 0: none).
    scanner_stop_for: usize,
    /// The quit's slow part (scanner stop, working folders) while the "Closing" window shows.
    quitting: Option<Quitting>,
    /// That part is done: the next close request closes the window.
    shut_down: bool,
}

/// What quitting is doing in the background ([`app::ScanCraftApp::begin_shutdown`]).
struct Quitting {
    task: tokio::task::JoinHandle<()>,
    step: Arc<std::sync::Mutex<&'static str>>,
    started: std::time::Instant,
}

/// What a request to close the window (the title bar's ×, Alt+F4, or the WM_CLOSE the Restart
/// Manager sends for an installer) does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CloseAction {
    /// Unsaved changes: cancel the close and ask Save / Discard / Cancel.
    AskToSave,
    /// A capture is running: end it through the normal stop path first, then close.
    StopCapture,
    /// Nothing is unsaved and no capture runs: close.
    Close,
}

/// What a close does. The window's own close asks first when something is unsaved (the capture
/// goes on if the user cancels). A close Windows asks for (`stop_first`: an installer or a logoff,
/// which may end the process soon) stops a running capture first; the question follows once it
/// has stopped.
fn close_action(dirty: bool, capture: Capture, stop_first: bool) -> CloseAction {
    let capturing = capture != Capture::Idle;
    if dirty && !(stop_first && capturing) {
        CloseAction::AskToSave
    } else if capturing {
        CloseAction::StopCapture
    } else {
        CloseAction::Close
    }
}

impl ScanCraft {
    /// The app's state as Windows' session messages need it.
    fn session_state(&self) -> session_close::AppState {
        session_close::AppState {
            dirty: self.app.any_dirty(),
            capture: self.app.capture != Capture::Idle,
            streaming: self.app.previewing || self.app.preview_starting,
            busy: self.app.busy.is_some(),
        }
    }

    /// The normal close flow, for the window's close request (`from_window`: it is cancelled
    /// unless the window may close now) or for one Windows asked for. A capture ends through the
    /// normal stop, then the close comes back here (`close_when_idle`) and checks again; unsaved
    /// changes get the Save / Discard / Cancel question. A quit the user confirmed goes ahead
    /// (it is never confirmed while a capture runs: `quit_without_saving`).
    /// Returns whether the close goes ahead now.
    fn close_flow(&mut self, ctx: &egui::Context, from_window: bool) -> bool {
        if self.app.quit_confirmed {
            return true;
        }
        let action = close_action(self.app.any_dirty(), self.app.capture, !from_window);
        if from_window && action != CloseAction::Close {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
        }
        match action {
            CloseAction::AskToSave => self.app.close_prompt = Some(app::ClosePrompt::Quit),
            CloseAction::StopCapture => {
                self.app.stop_scan();
                self.close_when_idle = true;
            }
            CloseAction::Close if !from_window => ctx.send_viewport_cmd(egui::ViewportCommand::Close),
            CloseAction::Close => return true,
        }
        false
    }

    /// A close that goes ahead first stops the scanner and removes the working folders in the
    /// background, with a window saying so (it took seconds with no sign of life); the window
    /// closes when that is done, or after the bounded wait.
    fn begin_quit(&mut self, ctx: &egui::Context) {
        if self.quitting.is_some() {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            return;
        }
        let step = Arc::new(std::sync::Mutex::new("Closing"));
        match self.app.begin_shutdown(step.clone()) {
            Some(task) => {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                self.app.quit_confirmed = true;
                self.quitting = Some(Quitting { task, step, started: std::time::Instant::now() });
            }
            None => self.shut_down = true,
        }
    }

    /// The "Closing ScanCraft" window while the quit's background part runs; closes the window
    /// once it has ended.
    fn quitting_window(&mut self, ctx: &egui::Context) {
        let Some(q) = &self.quitting else { return };
        let done = q.task.is_finished() || q.started.elapsed() > app::SHUTDOWN_WAIT + app::REMOVE_WAIT;
        let step = *q.step.lock().unwrap();
        let t = scancraft_ui::theme::Tokens::get();
        egui::Modal::new(egui::Id::new("quitting_modal")).frame(egui::Frame::NONE.fill(t.dialog_bg).corner_radius(t.radius_xl).inner_margin(egui::Margin::same(t.space_12 as i8))).show(ctx, |ui| {
            ui.set_width(340.0);
            ui.horizontal(|ui| {
                ui.add(egui::Spinner::new().size(t.font_body * 1.6));
                ui.vertical(|ui| {
                    ui.label(egui::RichText::new("Closing ScanCraft").size(t.font_body * 1.15).strong().color(t.form_ink));
                    ui.label(egui::RichText::new(format!("{step}…")).size(t.font_body).color(t.form_ink));
                });
            });
        });
        ctx.request_repaint_after(std::time::Duration::from_millis(50));
        if done {
            self.quitting = None;
            self.shut_down = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }

    /// Windows asked to end the app: a refused query (`ended` false) or the Restart Manager's
    /// `WM_ENDSESSION` (`ended` true). The live state decides ([`session_close::response`]).
    fn respond_to_session_end(&mut self, ctx: &egui::Context, kind: session_close::EndKind, ended: bool) {
        let state = self.session_state();
        let response = session_close::response(kind, session_close::hold(kind, state), ended);
        log::info!("session end ({kind:?}, {}): {state}, capture {:?} -> {response:?}", if ended { "WM_ENDSESSION" } else { "refused query" }, self.app.capture);
        if response != session_close::Response::Quit {
            come_forward(ctx);
        }
        match response {
            session_close::Response::Quit => self.app.quit_without_saving(),
            session_close::Response::CloseFlow => {
                let _ = self.close_flow(ctx, false);
            }
            session_close::Response::TellOperationRuns => self.app.tell_close_waits_for_operation(),
            session_close::Response::TellCaptureRuns => self.app.say(app::Tone::Warning, "Windows asked to close ScanCraft · stop the capture and save first"),
        }
    }

    /// Keeps the session-end scanner stop on the current connection (`session_close`): set when
    /// the app connects, changed when it connects to another scanner, removed when it
    /// disconnects.
    fn track_scanner_stop(&mut self) {
        let device = self.app.connection.as_ref().map(|c| c.device.clone());
        let key = device.as_ref().map_or(0, |d| Arc::as_ptr(d) as *const () as usize);
        if key != self.scanner_stop_for {
            self.scanner_stop_for = key;
            let handle = self.app.rt.handle().clone();
            self.session_close.set_scanner_stop(device.map(|d| scanner_stop(d, handle)));
        }
    }

    fn shortcuts(&mut self, ctx: &egui::Context) {
        let app = &mut self.app;
        if app.pass_rename.is_some() || ctx.egui_wants_keyboard_input() {
            return;
        }
        if !app.setup_open && ctx.input(|i| i.key_pressed(egui::Key::F2)) {
            if let Some(crate::model::Node::Pass(id)) = app.selection {
                app.begin_pass_rename(id);
            }
            return;
        }
        let (undo, redo, space, fit, esc) = ctx.input(|i| {
            let cmd = i.modifiers.command;
            (
                cmd && !i.modifiers.shift && i.key_pressed(egui::Key::Z),
                cmd && ((i.modifiers.shift && i.key_pressed(egui::Key::Z)) || i.key_pressed(egui::Key::Y)),
                i.key_pressed(egui::Key::Space),
                !cmd && i.key_pressed(egui::Key::F),
                i.key_pressed(egui::Key::Escape),
            )
        });
        if undo {
            app.undo();
        }
        if redo {
            app.redo();
        }
        // The Scan Setup dialog is a modal: Space never starts a capture behind it.
        if space && app.setup_open {
            return;
        }
        if space && app.connection.is_none() {
            app.say(app::Tone::Warning, "Connect a scanner first");
        }
        if space && app.connection.is_some() {
            match app.capture {
                Capture::Idle => {
                    app.stage = Stage::Scan;
                    app.start_scan_from_ui();
                }
                Capture::Running | Capture::Paused | Capture::Starting => app.stop_scan(),
                Capture::Stopping => {}
            }
        }
        if fit {
            app.fit_view();
        }
        if esc {
            if app.display_menu {
                app.display_menu = false;
            } else if app.tool.is_none() && app.inspector_open {
                app.inspector_open = false;
            } else if app.tool.is_none() && app.stage == Stage::Scan && (app.ai_mask_open || ui_panels::scan_strip_visible(app)) {
                ui_panels::close_scan_card(app);
            } else if app.tool.is_none() && app.stage == Stage::Connect && app.scanner_card_open {
                app.scanner_card_open = false;
            } else {
                app.close_tool();
            }
        }
        // Move / Turn: the arrow keys follow the view, Page Up / Page Down take the axis towards the
        // viewer (Shift: ten times the step).
        if matches!(app.tool, Some(crate::model::Tool::MoveTurn(_))) {
            use egui::Key;
            let step = app::place_ops::arrow_step(ctx.input(|i| i.modifiers.shift));
            for (key, which, sign) in [(Key::ArrowRight, 0, 1.0), (Key::ArrowLeft, 0, -1.0), (Key::ArrowUp, 1, 1.0), (Key::ArrowDown, 1, -1.0), (Key::PageUp, 2, 1.0), (Key::PageDown, 2, -1.0)] {
                if ctx.input(|i| i.key_pressed(key)) {
                    app.hand_key(which, sign * step);
                }
            }
        }
        // Plane Cut: the Up and Down arrow keys move the plane up and down (Shift: 1 mm steps).
        if app.tool == Some(crate::model::Tool::PlaneCut) && app.plane_cut.is_some() {
            let (up, down, shift) = ctx.input(|i| (i.key_pressed(egui::Key::ArrowUp), i.key_pressed(egui::Key::ArrowDown), i.modifiers.shift));
            let step = if shift { 1.0 } else { 0.1 };
            if up {
                app.raise_plane(step);
            }
            if down {
                app.raise_plane(-step);
            }
        }
    }
}

impl eframe::App for ScanCraft {
    fn raw_input_hook(&mut self, _ctx: &egui::Context, raw_input: &mut egui::RawInput) {
        // `--auto drag:…` injects one pointer event per frame.
        if let Some(event) = self.script.as_mut().and_then(|s| s.pending_input.pop_front()) {
            raw_input.events.push(event);
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        // What Windows' session messages are answered from; an operation that held a logoff and
        // left only a stream to stop hands over to the close flow (`session_close`).
        if let Some((before, after)) = self.session_close.publish(self.session_state()) {
            if self.session_close.take_hand_over(before, after) {
                log::info!("session end: what held it ({}) is done; closing for Windows through the close flow", before.reason());
                self.close_flow(&ctx, false);
            }
        }
        self.track_scanner_stop();
        self.shortcuts(&ctx);
        // Project files and bundles dropped on the window open in tabs; scan files and project
        // folders are added as passes.
        let dropped: Vec<std::path::PathBuf> = ctx.input(|i| i.raw.dropped_files.iter().map(|f| f.path().to_path_buf()).filter(|p| !p.as_os_str().is_empty()).collect());
        let (open, add): (Vec<_>, Vec<_>) = dropped.into_iter().partition(|p| p.is_file() && storage::OpenTarget::of(p).is_some());
        for p in open {
            self.app.request_open(storage::OpenRequest::Path(p));
        }
        if !add.is_empty() {
            self.app.queue_imports(add);
        }
        // A later start handed over a project (or asked for the window).
        while let Some(h) = self.handovers.as_ref().and_then(|rx| rx.try_recv().ok()) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Minimized(false));
            ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
            self.app.take_handover(h);
        }
        self.app.poll_picker();
        self.app.try_open_save_as(&ctx);
        self.app.poll_jobs();
        self.app.poll_device_events();
        self.app.poll_updates(&ctx);
        self.app.step_view_ease(std::time::Instant::now());
        if self.app.refresh_hand() {
            ctx.request_repaint_after(std::time::Duration::from_millis(60));
        }
        if let Some(script) = self.script.as_mut().filter(|s| s.active()) {
            script.tick(&mut self.app, &ctx);
        }
        // Windows asked to end the app (`session_close`): an installer or a logoff that was
        // answered "no", or the Restart Manager's WM_ENDSESSION after a "yes". The live state
        // decides again.
        // A logoff that Windows cancelled wants nothing any more: its "quit when … is done" goes.
        if self.session_close.take_session_cancelled() {
            self.app.drop_session_note();
        }
        if let Some(kind) = self.session_close.take_refused() {
            self.respond_to_session_end(&ctx, kind, false);
        }
        if self.session_close.take_end_requested() {
            self.respond_to_session_end(&ctx, session_close::EndKind::CloseApp, true);
        }
        if self.session_close.take_close_asked() {
            let _ = self.close_flow(&ctx, false);
        }
        // Quitting with unsaved projects asks first; closing during a capture ends it through the
        // normal stop path, never by dropping the stream.
        if ctx.input(|i| i.viewport().close_requested()) && !self.shut_down && self.close_flow(&ctx, true) {
            self.begin_quit(&ctx);
        }
        self.quitting_window(&ctx);
        crate::ui_ai::ai_pack_modal(&mut self.app, &ctx);
        ui_shell::recovery_prompt(&mut self.app, &ctx);
        ui_shell::orphan_captures_prompt(&mut self.app, &ctx);
        ui_shell::lock_prompt(&mut self.app, &ctx);
        ui_shell::conflict_prompt(&mut self.app, &ctx);
        ui_marker_maps::delete_prompt(&mut self.app, &ctx);
        ui_shell::close_prompt(&mut self.app, &ctx);
        ui_panels::save_project_modal(&mut self.app, &ctx);
        ui_panels::rename_pass_modal(&mut self.app, &ctx);
        ui_setup::scan_setup_modal(&mut self.app, &ctx);
        // Save All on quit has saved everything: close, once a capture (if any) has ended through
        // its normal stop.
        if std::mem::take(&mut self.app.close_window) {
            self.close_when_idle = true;
        }
        if self.close_when_idle {
            if self.app.capture == Capture::Idle {
                self.close_when_idle = false;
                self.app.capture_stopped_for_quit();
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            } else if self.app.capture != Capture::Stopping {
                self.app.stop_scan();
            }
        }
        // The session-end note goes with the last message of the frame its operation ended in.
        self.app.settle_session_note();
        ui_shell::app_bar(&mut self.app, ui);
        ui_shell::status_bar(&mut self.app, ui);
        ui_viewport::central(&mut self.app, ui);
        // A scripted run (`--auto`) counts frames: it draws at the animation rate.
        let scripted = self.script.as_ref().is_some_and(|s| s.active());
        if let Some(after) = self.app.repaint_after().map(|a| if scripted { a.min(app::ANIMATION_FRAME) } else { a }).or(scripted.then_some(app::ANIMATION_FRAME)) {
            ctx.request_repaint_after(after);
        }
    }

    fn on_exit(&mut self) {
        // From here on no request is read: later starts wait for this app to end instead.
        if let Some(closing) = &self.closing {
            closing.store(true, std::sync::atomic::Ordering::SeqCst);
        }
        if let Some(rx) = &self.handovers {
            for h in rx.try_iter() {
                log::warn!("a project handed over while ScanCraft was closing was not opened: {h:?}");
            }
        }
        // The quit stops the scanner itself; the session-end stop lets go of the device.
        self.session_close.set_scanner_stop(None);
        // A quit whose background part is still running (the window was closed another way)
        // gets the rest of its bounded wait.
        if let Some(q) = self.quitting.take() {
            let left = (app::SHUTDOWN_WAIT + app::REMOVE_WAIT).saturating_sub(q.started.elapsed());
            let _ = self.app.rt.block_on(async { tokio::time::timeout(left, q.task).await });
        }
        self.app.shutdown();
    }
}

fn main() -> eframe::Result<()> {
    logfile::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let cli = cli::parse(&args);
    // Modes that print and end, scripted runs and RUST_LOG: their output belongs in the terminal.
    let keep_console = cli.replay_pass.is_some() || cli.demo_project.is_some() || cli.auto.is_some() || std::env::var_os("RUST_LOG").is_some();
    let attached = (keep_console || !cli.unknown.is_empty() || cli.single_instance()) && console::attach();
    for a in &cli.unknown {
        eprintln!("scancraft: ignoring the argument {a}");
    }
    // Headless: replay a pass of a project from its raw recording, then end.
    if let Some((project, id)) = &cli.replay_pass {
        std::process::exit(replay::replay_pass_cli(
            project,
            *id,
            cli.all_frames,
            cli.out.as_deref(),
            cli.colour_geometry.as_deref(),
            cli.colour_diag.as_deref(),
        ));
    }
    if let Some(dir) = &cli.demo_project {
        match dev::write_demo_project(std::path::Path::new(dir)) {
            Ok(()) => println!("wrote a demo project to {dir}"),
            Err(e) => eprintln!("demo project: {e}"),
        }
        return Ok(());
    }
    // One app per user: a later start hands its project to the running one and ends.
    let mut handovers = None;
    let mut wake = None;
    let mut closing = None;
    let _instance_guard = if cli.single_instance() {
        match single_instance::start(&single_instance::default_dir(), cli.project.as_deref(), &cli.new_app_options) {
            single_instance::Start::HandedOver => {
                // The running app names them too (this start has no window).
                if !cli.new_app_options.is_empty() {
                    eprintln!("scancraft: ScanCraft is already running; the project (if any) opens there, and {} were not used", cli.new_app_options.join(" "));
                }
                return Ok(());
            }
            // The running app refused the project and shows why; never a second app.
            single_instance::Start::Refused(why) => {
                eprintln!("scancraft: ScanCraft is already running and could not open the project: {why}");
                return Ok(());
            }
            single_instance::Start::Primary(primary) => {
                let (guard, rx, w) = primary.split();
                handovers = Some(rx);
                wake = Some(w);
                closing = Some(guard.closing_flag());
                Some(guard)
            }
            single_instance::Start::Alone(why) => {
                log::warn!("starting without the single-instance check: {why}");
                None
            }
        }
    } else {
        None
    };
    // The window opens: a terminal that started it may close without ending the app.
    if attached && !keep_console {
        console::detach();
    }
    let script = cli.auto.as_deref().map(dev::Script::new);
    let rt = Arc::new(Runtime::new().expect("failed to start the async runtime"));
    let backends = startup_backends(&rt);
    log::info!("graphics: window backends {backends:?}");
    let options = native_options(backends);
    let result = eframe::run_native(
        "ScanCraft",
        options,
        Box::new(move |cc| {
            scancraft_ui::theme::apply(&cc.egui_ctx);
            let mut software = None;
            if let Some(rs) = cc.wgpu_render_state.as_ref() {
                let info = rs.adapter.get_info();
                log::info!("graphics: drawing with {} ({:?}) on {:?}, driver {} {}", info.name, info.device_type, info.backend, info.driver, info.driver_info);
                if info.device_type == wgpu::DeviceType::Cpu {
                    software = Some(info.name.clone());
                }
                scancraft_render::install(rs, Some(eframe::wgpu::TextureFormat::Depth32Float), 1);
            }
            if let Some(Ok(mut w)) = wake.as_ref().map(|w| w.lock()) {
                *w = Some(cc.egui_ctx.clone());
            }
            // Development: `--mock-modes pop4` makes the simulator report — and start — the
            // POP 4's mode table. It must be in place before `StartConnection::Mock` connects.
            let mock_modes = (cli.mock_modes.as_deref() == Some("pop4"))
                .then(scancraft_driver_revopoint::modes::pop4_modes);
            let mut app = ScanCraftApp::new(rt, cli.start.clone(), mock_modes);
            app.repaint = Some(cc.egui_ctx.clone());
            app.search_on_start(&cli.start);
            let prefs_path = storage::Prefs::default_path();
            app.prefs = storage::Prefs::load(&prefs_path);
            app.prefs_path = Some(prefs_path);
            // Bundles a crash left open: one question (not in scripted runs).
            if script.is_none() {
                app.check_leftovers();
                // The installer's "Download the AI models on first start" task (the checkbox is
                // the consent): its download starts now, with the dialog showing the notices.
                app.start_installer_ai_download();
            }
            if let Some(path) = cli.project.clone() {
                app.request_open(storage::OpenRequest::Path(path));
            }
            if let Some(name) = software {
                log::warn!("graphics: {name} draws on the processor; the views will be slow");
                app.say(app::Tone::Warning, format!("No graphics card found: {name} draws on the processor, so the views are slow"));
            }
            // Answer Windows' requests to end the app (installers, logoff, shutdown:
            // session_close); a clean, idle app closes through the normal quit path, anything
            // else goes through the normal close flow first.
            let session = session_close::SessionClose::new();
            session_close::install(&cc, session.clone());
            Ok(Box::new(ScanCraft { app, script, handovers, closing, session_close: session, close_when_idle: false, scanner_stop_for: 0, quitting: None, shut_down: false }))
        }),
    );
    // A window that cannot start (no graphics adapter, a driver error) must not end silently:
    // the release build has no console.
    if let Err(e) = &result {
        log::error!("the window could not start: {e}");
        #[cfg(windows)]
        {
            if !keep_console {
                show_start_error(&format!("ScanCraft could not open its window: {e}"));
            }
        }
    }
    result
}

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_close_request_asks_first_only_for_unsaved_work() {
        // The window's own close.
        assert_eq!(close_action(true, Capture::Idle, false), CloseAction::AskToSave, "unsaved work asks, never closes");
        assert_eq!(close_action(true, Capture::Running, false), CloseAction::AskToSave, "the question wins over stopping");
        assert_eq!(close_action(false, Capture::Running, false), CloseAction::StopCapture, "a running capture is stopped first");
        assert_eq!(close_action(false, Capture::Starting, false), CloseAction::StopCapture);
        assert_eq!(close_action(false, Capture::Paused, false), CloseAction::StopCapture);
        assert_eq!(close_action(false, Capture::Idle, false), CloseAction::Close);
    }

    #[test]
    fn a_close_windows_asks_for_stops_a_capture_before_the_question() {
        // An installer or a logoff may end the process soon: the stream is ended through the
        // normal stop first; the close comes back once it has stopped and asks then.
        assert_eq!(close_action(true, Capture::Running, true), CloseAction::StopCapture);
        assert_eq!(close_action(false, Capture::Running, true), CloseAction::StopCapture);
        assert_eq!(close_action(true, Capture::Stopping, true), CloseAction::StopCapture, "waits for a stop under way");
        assert_eq!(close_action(true, Capture::Idle, true), CloseAction::AskToSave);
        assert_eq!(close_action(false, Capture::Idle, true), CloseAction::Close);
    }

    #[test]
    fn the_window_never_starts_the_opengl_backend_on_windows_unless_asked() {
        let default = window_backends(None);
        assert!(default.contains(wgpu::Backends::DX12) && default.contains(wgpu::Backends::VULKAN));
        assert_eq!(default.contains(wgpu::Backends::GL), !cfg!(windows), "GL's hidden window blocks the Restart Manager on Windows");
        assert_eq!(window_backends(Some(wgpu::Backends::GL)), wgpu::Backends::GL, "WGPU_BACKEND still decides");
    }

    #[test]
    fn the_window_options_create_wgpu_with_exactly_the_chosen_backends() {
        // The line that keeps GL away from the window: eframe's own default includes GL.
        let options = native_options(window_backends(None));
        let egui_wgpu::WgpuSetup::CreateNew(setup) = &options.wgpu_options.wgpu_setup else { panic!("the window must create its own wgpu instance") };
        assert_eq!(setup.instance_descriptor.backends, window_backends(None));
        assert_eq!(setup.instance_descriptor.backends.contains(wgpu::Backends::GL), !cfg!(windows));
        assert_eq!(options.depth_buffer, 32);
        let options = native_options(wgpu::Backends::DX12);
        let egui_wgpu::WgpuSetup::CreateNew(setup) = &options.wgpu_options.wgpu_setup else { panic!() };
        assert_eq!(setup.instance_descriptor.backends, wgpu::Backends::DX12);
    }

    #[test]
    fn opengl_is_added_only_when_dx12_and_vulkan_offer_no_graphics_card_and_gl_does() {
        use wgpu::DeviceType::{Cpu, DiscreteGpu, IntegratedGpu};
        let primary = wgpu::Backends::PRIMARY;
        let gl = wgpu::Backends::GL;
        let never = || -> bool { panic!("GL is not probed when DX12 or Vulkan has a card") };
        // No adapter at all: GL is the only chance to draw.
        assert_eq!(backends_after_probe(primary, &[], || false), primary | gl);
        // A real card: GL stays away (its hidden window blocks the Restart Manager).
        assert_eq!(backends_after_probe(primary, &[IntegratedGpu, Cpu], never), primary);
        assert_eq!(backends_after_probe(primary, &[DiscreteGpu], never), primary);
        // Only WARP (DX12's software adapter): GL only if it reaches a card (an older card below
        // Direct3D 12 without a Vulkan driver), else the software adapter draws.
        assert_eq!(backends_after_probe(primary, &[Cpu], || true), primary | gl);
        assert_eq!(backends_after_probe(primary, &[Cpu], || false), primary);
        // Asked for GL already (WGPU_BACKEND): unchanged.
        assert_eq!(backends_after_probe(gl, &[], never), gl);
    }
}

/// Brings the window in front of the program that asked it to close (Setup's "close
/// applications" page, 2026-12-09: the Save question stayed hidden behind Setup, which then
/// reported that ScanCraft would not close): restored if minimised, lifted above other windows
/// (a topmost/normal toggle, which works from a background process), focused where Windows lets
/// it, and the taskbar button flashes until the user looks.
fn come_forward(ctx: &egui::Context) {
    ctx.send_viewport_cmd(egui::ViewportCommand::Minimized(false));
    ctx.send_viewport_cmd(egui::ViewportCommand::WindowLevel(egui::WindowLevel::AlwaysOnTop));
    ctx.send_viewport_cmd(egui::ViewportCommand::WindowLevel(egui::WindowLevel::Normal));
    ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
    ctx.send_viewport_cmd(egui::ViewportCommand::RequestUserAttention(egui::UserAttentionType::Critical));
}
