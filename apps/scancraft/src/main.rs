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

mod ai_object;
mod ai_pack;
mod ai_segment;
mod alignment;
mod app_select;
#[cfg(test)]
mod build_info;
#[cfg(test)]
mod clean_eval;
mod capture;
mod app;
mod app_clean;
mod app_settings;
mod cli;
mod dev;
mod distance_histogram;
mod file_picker;
mod check_pass;
mod imports;
mod isolation;
mod live_ai;
mod mask_wait;
#[cfg(test)]
mod live_ai_bench;
#[cfg(test)]
mod live_ai_recorded;
#[cfg(test)]
mod live_ai_truth;
#[cfg(test)]
mod live_ai_wait;
mod logfile;
mod model;
mod object_masks;
mod object_pick;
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
mod select;
#[cfg(test)]
mod select_tests;
mod session_close;
mod single_instance;
mod storage;
mod stream_status;
mod track_again;
mod ui_ai;
mod ui_ai_choose;
mod ui_check_pass;
mod ui_dock;
mod ui_history;
mod ui_marker_maps;
mod ui_orient;
mod ui_panels;
mod ui_settings;
mod ui_setup;
mod ui_shell;
mod ui_track_again;
mod ui_viewport;
mod wall_field;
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
    // As large a buffer as the graphics card takes, for meshes (points are split over several):
    // the default stops at 256 MB.
    let base = Arc::clone(&setup.device_descriptor);
    setup.device_descriptor = Arc::new(move |adapter| {
        let mut wanted = base(adapter);
        wanted.required_limits.max_buffer_size = wanted.required_limits.max_buffer_size.max(adapter.limits().max_buffer_size);
        wanted
    });
    let mut options = eframe::NativeOptions { viewport, depth_buffer: 32, ..Default::default() };
    options.wgpu_options.wgpu_setup = egui_wgpu::WgpuSetup::CreateNew(setup);
    options
}

/// Stops the scanner the way the app's quit does ([`session_close::QuitStop`]: a start is called
/// off, `scanner` stopped and disconnected, running stops waited for), from the window procedure when
/// Windows ends the session. Holds only a runtime handle, never the runtime: dropping the runtime
/// at the end of `main` must still wait for running jobs (a save).
fn scanner_stop(stops: session_close::StopsHandle, scanner: Option<session_close::Scanner>, rt: tokio::runtime::Handle) -> session_close::ScannerStop {
    Arc::new(move || {
        if tokio::runtime::Handle::try_current().is_ok() {
            log::warn!("session end: cannot stop the scanner from inside the async runtime");
            return false;
        }
        rt.block_on(stops.quit(scanner.clone()).stop_all(async {}))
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
    /// The app has asked its window to close; the request comes back with a later frame.
    close_sent: bool,
    keep_awake: session_close::KeepAwake,
    /// The connection the session-end scanner stop is set for (its device's address, 0: none).
    scanner_stop_for: usize,
    /// The quit's slow part (scanner stop, working folders) while the "Closing" window shows.
    quitting: Option<Quitting>,
    /// That part is done: the next close request closes the window.
    shut_down: bool,
    /// A close of a minimised window that `logic` cancelled: eframe clears the window's events
    /// after a logic-only pass and the next input's viewport information replaces the old, so
    /// the request would be lost. Remembered here, and the next drawn pass asks the window to
    /// close again, so the normal close flow runs with a real close event (window-close review,
    /// scanner-3).
    close_asked_hidden: bool,
    /// The title last sent to the window; the bar follows the active project's given name.
    title_sent: String,
}

/// What quitting is doing in the background ([`app::ScanCraftApp::begin_shutdown`]).
struct Quitting {
    task: tokio::task::JoinHandle<()>,
    step: Arc<std::sync::Mutex<&'static str>>,
    started: std::time::Instant,
    /// When the window began to say that the scanner did not confirm its stop.
    warned: Option<std::time::Instant>,
}

/// How long the closing window shows that warning when nobody answers it (an installer or a
/// logoff may be waiting).
const WARNING_WAIT: std::time::Duration = std::time::Duration::from_secs(60);

/// The quit's last question while the stop of a scanner (`names`) is not confirmed. Connecting
/// alone sends no stop in a new process: what helps is a preview started and stopped, or switching
/// the scanner off (second review, finding 10).
fn quit_warning(names: &[String]) -> String {
    format!(
        "{} did not confirm the stop: {}.\nSwitch the scanner off, or start ScanCraft again, start and stop a preview.",
        names.join(", "),
        session_close::MAY_STILL_BE_ON
    )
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
            // A waiting result is unsaved work too: a session end holds for it.
            dirty: self.app.any_dirty() || self.app.any_result_waits(),
            capture: self.app.capture != Capture::Idle,
            streaming: self.app.previewing || self.app.preview_starting || self.app.stops.running(),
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
        let action = close_action(self.app.any_dirty() || self.app.any_result_waits(), self.app.capture, !from_window);
        if from_window && action != CloseAction::Close {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
        }
        match action {
            CloseAction::AskToSave => self.app.close_prompt = Some(app::ClosePrompt::Quit),
            CloseAction::StopCapture => {
                self.app.stop_scan();
                self.close_when_idle = true;
            }
            CloseAction::Close if !from_window => self.send_close(ctx),
            CloseAction::Close => return true,
        }
        false
    }

    /// Asks the window to close; the request comes back through the close flow.
    fn send_close(&mut self, ctx: &egui::Context) {
        self.close_sent = true;
        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
    }

    /// Whether the app is on its way to closing, from the first request (also while its question
    /// is open) until it has closed or the user cancelled. No live preview starts on its own then.
    fn closing(&self, ctx: &egui::Context) -> bool {
        self.close_when_idle
            || self.close_sent
            || self.quitting.is_some()
            || self.shut_down
            || self.app.close_window
            || self.app.quit_confirmed
            || self.app.save_all_queue.is_some()
            || self.app.close_prompt == Some(app::ClosePrompt::Quit)
            || ctx.input(|i| i.viewport().close_requested())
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
                self.quitting = Some(Quitting { task, step, started: std::time::Instant::now(), warned: None });
            }
            // Nothing to wait for. The close must really happen: this pass may hold no live close
            // event (a remembered one, a close Windows asked for) or a `CancelClose` from `logic`,
            // and without a `Close` command eframe keeps the window open while the app considers
            // itself shut down — the next close would then drop unsaved passes without asking
            // (window-close review, scanner-1). A second `Close` in a pass that already closes
            // does no harm.
            None if self.app.stops.unconfirmed() => {
                // A stop is still open (a disconnect that did not get through): the last reminder
                // before the window goes, the same question the quit's own window asks
                // (scanner-6). Nothing runs in the background, so the task is already finished.
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                self.app.quit_confirmed = true;
                let task = self.app.rt.spawn(async {});
                self.quitting = Some(Quitting { task, step, started: std::time::Instant::now(), warned: None });
            }
            None => {
                self.shut_down = true;
                self.send_close(ctx);
            }
        }
    }

    /// The "Closing ScanCraft" window while the quit's background part runs; closes the window
    /// once it has ended.
    fn quitting_window(&mut self, ctx: &egui::Context) {
        let Some(q) = &mut self.quitting else { return };
        let mut done = q.task.is_finished() || q.started.elapsed() > session_close::SCANNER_STOP_WAIT + app::REMOVE_WAIT;
        let step = *q.step.lock().unwrap();
        // The app is about to be gone, so this is the last chance to say it: until OK, or a while.
        // Only while a scanner's stop is really open, and it names the scanner (never its serial).
        let unconfirmed = self.app.stops.unconfirmed_names();
        if done && !unconfirmed.is_empty() {
            let since = *q.warned.get_or_insert_with(std::time::Instant::now);
            let actions = scancraft_ui::kit::Actions { primary: Some(("Close ScanCraft", true)), ..Default::default() };
            let message = quit_warning(&unconfirmed);
            let choice = scancraft_ui::kit::confirm_modal(ctx, egui::Id::new("light_on_modal"), ui_shell::warning_icon(), "Check the Scanner", &message, &actions);
            done = choice.is_some() || since.elapsed() > WARNING_WAIT;
            if !done {
                ctx.request_repaint_after(std::time::Duration::from_millis(500));
                return;
            }
        }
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
    /// the app connects, changed when it connects to another scanner, removed when it has
    /// disconnected and no stop runs any more.
    fn track_scanner_stop(&mut self) {
        let conn = &self.app.connection;
        let key = match conn {
            Some(c) => Arc::as_ptr(&c.device) as *const () as usize,
            None if self.app.stops.running() => 1,
            None => 0,
        };
        if key != self.scanner_stop_for {
            self.scanner_stop_for = key;
            let handle = self.app.rt.handle().clone();
            self.session_close.set_scanner_stop((key != 0).then(|| scanner_stop(self.app.stops.handle(), conn.as_ref().map(Into::into), handle)));
        }
    }

    fn shortcuts(&mut self, ctx: &egui::Context) {
        let app = &mut self.app;
        // Ctrl+comma opens and closes the Settings window, also while one of its fields has the
        // keyboard (the guard below would otherwise swallow it). It opens no Settings over the AI
        // Models dialog or a question: those lie on top, and Esc must reach them first.
        if ctx.input(|i| i.modifiers.command && i.key_pressed(egui::Key::Comma)) {
            if app.settings_window.open {
                app.close_settings();
            } else if !app.ai_pack_modal && !app.asks_first() {
                app.open_settings(crate::app_settings::SettingsSection::Projects);
            }
            return;
        }
        // The Save card and the questions take Esc themselves; nothing else happens behind them
        // (Space started or stopped a capture there, one Esc closed the card and its question).
        // The Settings window, Scan Setup and the AI Models dialog are modals too: no app
        // shortcut fires behind them (Esc is the modal's own).
        if app.name_field_has_keys() || ctx.egui_wants_keyboard_input() || app.asks_first() || app.settings_window.open || app.setup_open || app.ai_pack_modal {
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
            app.undo_or_stroke();
        }
        if redo {
            app.redo();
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
            } else if app.object_picture_open() {
                app.close_object_picture();
            } else if app.tool.is_none() && app.stage == Stage::Scan && (app.ai_mask_open || ui_panels::scan_strip_visible(app)) {
                ui_panels::close_scan_card(app);
            } else if app.tool.is_none() && app.stage == Stage::Connect && app.scanner_card_open {
                app.scanner_card_open = false;
            } else {
                app.close_tool();
            }
        }
        app::place_ops::arrow_keys(app, ctx);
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

    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if scancraft_render::take_graphics_error().is_some() {
            self.app.say(app::Tone::Error, "The graphics card could not draw this scene, so it is hidden · nothing is lost: save the project (details are in the log)");
        }
        if let Some(message) = scancraft_render::take_draw_notice() {
            self.app.say(app::Tone::Warning, message);
        }
        // The title bar follows the active project's given name (save-dialog step 2: everything
        // that shows the project's name follows it). Sent only when it changed.
        let title = self.app.desired_window_title();
        if title != self.title_sent {
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(title.clone()));
            self.title_sent = title;
        }
        // Also called for a minimised window, which `ui` is not: the PC may sleep again once the
        // stream is over, not only when the window comes back.
        let hidden = ctx.input(|i| i.viewport().visible()) == Some(false);
        if self.keep_awake.on() && hidden {
            // Take what the start and stop tasks reported meanwhile: a preview start that failed
            // ends `preview_starting` here, so the hold ends with the start and needs no drawn
            // frame (second review, finding 3). A running start keeps the PC awake.
            self.app.poll_device_events();
            self.keep_awake.set(!self.app.stream_over());
            ctx.request_repaint_after(app::STREAM_WATCHDOG);
        }
        // The closing state `ui` feeds the stops with gates the live preview that starts on its
        // own at a connect; `poll_device_events` below can start it, so the state must be current
        // here as well, not only in `ui` (a connect handled by `logic` of a hidden window must
        // not start a preview while the app is closing).
        if self.app.stops.set_closing(self.closing(ctx)) {
            self.app.auto_start_preview();
        }
        // A close of a minimised window (from the task bar) reaches only this call, never `ui`:
        // cancel it here as well, restore the window and bring it to the front, and take the
        // device events the start and stop tasks sent meanwhile, so the close flow decides from
        // the live state (an unconfirmed stop, unsaved passes). The request is remembered: eframe
        // clears the window's events after a logic-only pass and the next input's viewport
        // information replaces the old, so the next drawn pass would never see it (window-close
        // review, scanner-3). A visible window's close is `ui`'s, in the same pass: cancelling it
        // here would leave the app shut down with its window open (scanner-1).
        if hidden && ctx.input(|i| i.viewport().close_requested()) && !self.shut_down {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.close_sent = false;
            self.close_asked_hidden = true;
            come_forward(ctx);
            self.app.poll_device_events();
            ctx.request_repaint();
        }
        // A minimised window runs no `ui`, so what only `ui` handles would wait for the window to
        // be restored: a session request (an installer's end request, a refused query, a close
        // Windows asked for) and a quit whose background part has ended (window-close review,
        // second reader). Bring the window forward so the next drawn pass handles the request; a
        // quit whose part is done is finished here directly.
        if hidden && (self.session_close.request_pending() || self.quitting.is_some()) && !self.shut_down {
            if self.quitting.as_ref().is_some_and(|q| q.task.is_finished() || q.started.elapsed() > session_close::SCANNER_STOP_WAIT + app::REMOVE_WAIT) {
                // The background part is over; nothing is left that only a drawn pass could do.
                // The unconfirmed-stop warning is `quitting_window`'s, and it needs the user, so
                // the window comes forward for it instead of closing unseen.
                if self.app.stops.unconfirmed() {
                    come_forward(ctx);
                    ctx.request_repaint();
                } else {
                    self.quitting = None;
                    self.shut_down = true;
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
            } else {
                come_forward(ctx);
                ctx.request_repaint();
            }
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
        if self.app.stops.set_closing(self.closing(&ctx)) {
            self.app.auto_start_preview();
        }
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
        // A close of a minimised window that `logic` cancelled and remembered (scanner-3): ask
        // the window to close again, so the normal flow runs with a real close event in a visible
        // window — calling the close flow directly here would set `shut_down` without closing
        // anything (the scanner-1 trap).
        if std::mem::take(&mut self.close_asked_hidden) && !self.shut_down {
            self.send_close(&ctx);
        }
        if ctx.input(|i| i.viewport().close_requested()) {
            self.close_sent = false;
            if !self.shut_down && self.close_flow(&ctx, true) {
                self.begin_quit(&ctx);
            }
        }
        self.quitting_window(&ctx);
        // The floating windows are shown in the order they can lie over each other: a window
        // opened from inside another lies on top (Scan Setup, then Settings, then the AI Models
        // dialog opened from Settings, then the Save card and Rename), and the questions always
        // open on top of everything. egui's Esc goes to the topmost modal by area order, which
        // follows this show order; a modal that has just opened is the Esc target from its third
        // show on (measured: egui registers a new area on the first show and marks it top on the
        // second), so this order is what makes Esc close the window on top first.
        ui_setup::scan_setup_modal(&mut self.app, &ctx);
        crate::ui_settings::settings_window(&mut self.app, &ctx);
        crate::ui_ai::ai_pack_modal(&mut self.app, &ctx);
        ui_panels::save_project_modal(&mut self.app, &ctx);
        ui_panels::rename_pass_modal(&mut self.app, &ctx);
        ui_shell::recovery_prompt(&mut self.app, &ctx);
        ui_shell::orphan_captures_prompt(&mut self.app, &ctx);
        ui_shell::lock_prompt(&mut self.app, &ctx);
        ui_shell::conflict_prompt(&mut self.app, &ctx);
        ui_marker_maps::delete_prompt(&mut self.app, &ctx);
        ui_shell::close_prompt(&mut self.app, &ctx);
        // Save All on quit has saved everything: close, once a capture (if any) has ended through
        // its normal stop.
        if std::mem::take(&mut self.app.close_window) {
            self.close_when_idle = true;
        }
        if self.close_when_idle {
            if self.app.capture == Capture::Idle {
                self.close_when_idle = false;
                self.app.capture_stopped_for_quit();
                self.send_close(&ctx);
            } else if self.app.capture != Capture::Stopping {
                self.app.stop_scan();
            }
        }
        // The session-end note goes with the last message of the frame its operation ended in.
        self.app.settle_session_note();
        ui_shell::app_bar(&mut self.app, ui);
        ui_shell::status_bar(&mut self.app, ui);
        ui_viewport::central(&mut self.app, ui);
        self.keep_awake.set(self.app.scanner_in_use() || self.quitting.is_some());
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
            let left = (session_close::SCANNER_STOP_WAIT + app::REMOVE_WAIT).saturating_sub(q.started.elapsed());
            let _ = self.app.rt.block_on(async { tokio::time::timeout(left, q.task).await });
        }
        self.app.shutdown();
        self.keep_awake.set(false);
    }
}

/// Test-only counting allocator: the Check Pass memory test (check_pass_fix_tests, round 2
/// finding 4) measures what a check run allocates and what its answer keeps. It counts, it does
/// not limit: every allocation goes to the system allocator unchanged. Test builds only.
#[cfg(test)]
pub(crate) mod mem_count {
    use std::alloc::{GlobalAlloc, Layout, System};
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// Bytes currently allocated through the global allocator.
    pub static ALLOCATED: AtomicUsize = AtomicUsize::new(0);
    /// High-water mark of ALLOCATED, in bytes.
    pub static PEAK: AtomicUsize = AtomicUsize::new(0);

    pub struct Counting;

    unsafe impl GlobalAlloc for Counting {
        unsafe fn alloc(&self, l: Layout) -> *mut u8 {
            let p = System.alloc(l);
            if !p.is_null() {
                let n = ALLOCATED.fetch_add(l.size(), Ordering::Relaxed) + l.size();
                PEAK.fetch_max(n, Ordering::Relaxed);
            }
            p
        }

        unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
            ALLOCATED.fetch_sub(l.size(), Ordering::Relaxed);
            System.dealloc(p, l)
        }
    }
}

#[cfg(test)]
#[global_allocator]
static MEM_COUNT_ALLOCATOR: mem_count::Counting = mem_count::Counting;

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
    if cli.check_pass.is_some() && cli.replay_pass.is_none() {
        eprintln!("Check Pass needs --replay-pass <project> <pass id> --out <folder>");
        std::process::exit(2);
    }
    // Headless replay or saved-frame check.
    if let Some((project, id)) = &cli.replay_pass {
        std::process::exit(replay::replay_pass_cli(
            project,
            *id,
            cli.all_frames,
            cli.out.as_deref(),
            cli.colour_geometry.as_deref(),
            cli.colour_diag.as_deref(),
            cli.cg_tracker.as_deref(),
            cli.after_pass,
            cli.check_pass,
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
            let (prefs, report) = storage::Prefs::load_full(&prefs_path);
            app.prefs = prefs;
            app.prefs_path = Some(prefs_path);
            app.apply_prefs_loaded(report);
            // `--connect <ip>`: a valid address is kept as the one used first, and the connection
            // starts now that the stored settings are loaded; an invalid one is not stored.
            if let app::StartConnection::Ip(ip) = &cli.start {
                app.connect_ip_arg(ip);
            }
            if let Some(note) = app.prefs_note.clone() {
                app.say(app::Tone::Warning, note);
            }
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
            Ok(Box::new(ScanCraft { app, script, handovers, closing, session_close: session, close_when_idle: false, close_sent: false, keep_awake: session_close::KeepAwake::system(), scanner_stop_for: 0, quitting: None, shut_down: false, close_asked_hidden: false, title_sent: ui_shell::window_title() }))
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
#[path = "../../../crates/scancraft-driver-revopoint/src/fake_http.rs"]
mod fake_http;

/// The real main loop on the POP 4 driver and a fake scanner: starting, stopping and closing
/// (`docs/reports/2026-12-23-audit-device.md`).
#[cfg(test)]
mod scanner_tests {
    use super::*;
    use crate::fake_http::{full_field_packet, FakeScanner, Fault, When, CLOSED, OPEN};
    use scancraft_driver_revopoint::RevopointDevice;
    use std::sync::Mutex;
    use std::time::{Duration, Instant};

    const LIGHT_ON: &str = "0xb04 1";
    const LIGHT_OFF: &str = "0xb04 0";

    /// The app's window without a window system, driven the way eframe 0.36.2 drives it
/// (`wgpu_integration.rs`): one pass calls `logic` and then `ui` in the same egui pass when the
/// window is visible, and only `logic` (`Context::run_logic`, no egui pass) when it is minimised;
/// the window's events are cleared after every pass; `ViewportCommand::Close` comes back as a
/// close event of a later pass; a close the app did not cancel with `CancelClose` ends the
/// program. The old tests set the close request by hand and could not see the faults this
/// harness exists to show (window-close review, scanner-1/3/6).
struct Window {
    main: ScanCraft,
    ctx: egui::Context,
    fake: Arc<FakeScanner>,
    dir: std::path::PathBuf,
    lock: std::path::PathBuf,
    /// What the app asked Windows about sleeping.
    awake: Arc<Mutex<Vec<bool>>>,
    /// The input eframe could not give to egui yet (`update_logic_only` saves it; the next pass
    /// appends the new input to it, and `RawInput::append` replaces the viewport information
    /// wholesale — a close event seen by `logic` is lost that way, which is scanner-3).
    pending: egui::RawInput,
    /// The window's own event list (`viewport.info.events`): a user close and a `Close` command
    /// push into it; every pass clears it after the input was taken.
    events: Vec<egui::ViewportEvent>,
    /// The window state eframe reads each pass (`viewport.info`): minimised means `ui` is not
    /// called. `None`: not known yet (eframe treats the window as visible then).
    minimised: Option<bool>,
    /// Set when the window manager restored the window the app asked to be restored
    /// (`Minimized(false)`, e.g. `come_forward`): eframe only sends the command, the window
    /// manager does it, and the next pass is a drawn one again.
    restored: bool,
    closed: bool,
    /// Between two frames.
    pace: Duration,
}

impl Window {
    /// Connected to a scanner whose first frame comes after `first_frame`; the live preview is
    /// about to start on its own.
    fn new(name: &str, first_frame: Duration) -> Window {
        Self::with(name, first_frame, Duration::from_millis(80))
    }

    fn with(name: &str, first_frame: Duration, every: Duration) -> Window {
        Self::build(name, first_frame, every, true)
    }

    /// Without a scanner connected (`connected` false): an idle app, as the window-close review
    /// found it.
    fn idle(name: &str) -> Window {
        Self::build(name, Duration::from_millis(50), Duration::from_millis(80), false)
    }

    fn build(name: &str, first_frame: Duration, every: Duration, connected: bool) -> Window {
        let fake = FakeScanner::start(first_frame, every, full_field_packet(), Vec::new());
        let dir = std::env::temp_dir().join(format!("scancraft-closing-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let rt = Arc::new(Runtime::new().unwrap());
        let mut app = ScanCraftApp::new(rt, app::StartConnection::None, None);
        app.prefs.work_root = Some(dir.join("work"));
        app.min_free_to_record = (200 << 20, 100 << 20);
        app.no_auto_preview = false;
        let awake: Arc<Mutex<Vec<bool>>> = Arc::default();
        let log = awake.clone();
        let main = ScanCraft {
            app,
            script: None,
            handovers: None,
            closing: None,
            session_close: session_close::SessionClose::new(),
            close_when_idle: false,
            close_sent: false,
            keep_awake: session_close::KeepAwake::with(move |on| log.lock().unwrap().push(on)),
            scanner_stop_for: 0,
            quitting: None,
            shut_down: false,
            close_asked_hidden: false,
            title_sent: ui_shell::window_title(),
        };
        let lock = dir.join("scanner.lock");
        let ctx = egui::Context::default();
        scancraft_ui::theme::apply(&ctx);
        let mut w = Window {
            main,
            ctx,
            fake: Arc::new(fake),
            dir,
            lock,
            awake,
            pending: egui::RawInput::default(),
            events: Vec::new(),
            minimised: Some(false),
            restored: false,
            closed: false,
            pace: Duration::from_millis(5),
        };
        if connected {
            let dev = w.device();
            w.main.app.connect_device(Box::new(dev), "revopoint");
            w.until("the connection", 30, |w| w.main.app.connection.is_some());
        }
        w
    }

        /// One more connection to the fake scanner.
        fn device(&self) -> RevopointDevice {
            let mut dev = self.main.app.rt.block_on(RevopointDevice::new_wifi(&self.fake.addr, "D00000000B0S00E1B".into())).expect("the fake scanner connects");
            dev.set_lock_path(self.lock.clone());
            dev
        }

    /// The input of one pass, as eframe prepares it: the input a logic-only pass saved, with the new
    /// input appended (`RawInput::append`: the new viewport information wins wholesale, the events
    /// are appended), the window's events of this pass in it, and the screen rectangle a drawn pass
    /// has.
    fn pass_input(&mut self) -> egui::RawInput {
        let mut input = std::mem::take(&mut self.pending);
        let mut new = egui::RawInput::default();
        {
            let vp = new.viewports.entry(egui::ViewportId::ROOT).or_default();
            vp.minimized = self.minimised;
            vp.events = std::mem::take(&mut self.events);
        }
        input.append(new);
        if self.minimised != Some(true) {
            input.screen_rect = Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 800.0)));
        }
        input
    }

    /// What a pass's commands do to the window, as eframe's `process_commands` does: `Close` pushes
    /// a close event (it comes back with a later pass), `Minimized` sets the window state.
    fn apply_commands(&mut self, commands: Vec<egui::ViewportCommand>) {
        for c in commands {
            match c {
                egui::ViewportCommand::Close => self.events.push(egui::ViewportEvent::Close),
                egui::ViewportCommand::Minimized(m) => self.minimised = Some(m),
                _ => {}
            }
        }
    }

    /// One pass of the event loop, as eframe 0.36.2 runs it. A visible window: `logic` and then `ui`
    /// in the same egui pass, and the close is cancelled only when the pass's commands say so.
    /// A minimised window: only `logic` (`update_logic_only`), no egui pass; the input is saved for
    /// the next pass and the window's events are cleared, so a close event `logic` saw is gone from
    /// the next pass's input. Returns the commands the pass sent.
    fn pass(&mut self) -> Vec<egui::ViewportCommand> {
        let input = self.pass_input();
        let close_requested = input.viewport().close_requested();
        let hidden = self.minimised == Some(true);
        let mut frame = eframe::Frame::_new_kittest();
        let main = &mut self.main;
        let (commands, cancelled) = if hidden {
            let out = self.ctx.run_logic(&input, |ctx| eframe::App::logic(main, ctx, &mut frame));
            self.pending = input;
            let commands: Vec<_> = out.viewport_commands.into_values().flatten().collect();
            let cancelled = close_requested && commands.contains(&egui::ViewportCommand::CancelClose);
            (commands, cancelled)
        } else {
            // eframe's `update`: `logic` and then `ui` inside the same egui pass; the commands of
            // both come back in the pass's output.
            let out = test_frame::run_ui(&self.ctx, input, |ui| {
                let ctx = ui.ctx().clone();
                eframe::App::logic(main, &ctx, &mut frame);
                eframe::App::ui(main, ui, &mut frame);
            });
            let commands: Vec<_> = out.viewport_output.into_values().flat_map(|v| v.commands).collect();
            let cancelled = close_requested && commands.contains(&egui::ViewportCommand::CancelClose);
            (commands, cancelled)
        };
        // The window's events were processed by this pass: eframe clears them either way.
        self.events.clear();
        if close_requested && !cancelled {
            self.closed = true;
            eframe::App::on_exit(main);
        }
        self.apply_commands(commands.clone());
        if self.minimised == Some(true) && commands.contains(&egui::ViewportCommand::Minimized(false)) {
            // The window manager restores the window; the next pass draws again.
            self.restored = true;
            self.minimised = Some(false);
        }
        commands
    }

    /// One drawn frame (the window visible): what the old tests called `frame`.
    fn frame(&mut self) -> Vec<egui::ViewportCommand> {
        self.minimised = Some(false);
        self.restored = false;
        self.pass()
    }

    /// The user asks the window to close (the title bar's ×, Alt+F4, the task bar): eframe pushes
    /// the close event and asks for a repaint.
    fn user_close(&mut self) {
        self.events.push(egui::ViewportEvent::Close);
    }

    /// The window is minimised or restored (the task bar, the user).
    fn set_minimised(&mut self, minimised: bool) {
        self.minimised = Some(minimised);
        self.restored = false;
    }

        fn until(&mut self, what: &str, secs: u64, done: impl Fn(&Window) -> bool) {
            let t = Instant::now();
            while !done(self) {
                assert!(t.elapsed() < Duration::from_secs(secs), "timed out waiting for {what}; status: {}\n{}", self.main.app.status, self.fake.text(0));
                self.frame();
                std::thread::sleep(self.pace);
            }
        }

        fn frames(&mut self, time: Duration) {
            let t = Instant::now();
            while t.elapsed() < time {
                self.pass();
                std::thread::sleep(self.pace);
            }
        }

        /// A capture that has got frames.
        fn capture(&mut self) {
            self.until("the live preview", 30, |w| w.main.app.previewing);
            self.main.app.start_scan();
            self.until("a capture with points", 30, |w| w.main.app.capture == Capture::Running && w.main.app.passes.iter().any(|p| p.layer.len() > 0));
        }

        /// The program has ended: nothing of it is left on the scanner, every stream was ended by
        /// a stop, Windows may sleep again.
        fn assert_all_ended(&self) {
            let log = self.fake.text(0);
            assert!(self.fake.wait_closed(Duration::from_secs(2)), "a stream is still open\n{log}");
            assert!(!self.lock.exists(), "the scanner lock is left behind");
            assert!(!self.main.app.stops.running(), "a stop still runs");
            assert_eq!(self.awake.lock().unwrap().last(), Some(&false), "Windows is still kept awake");
        }
    }

    impl Drop for Window {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.dir);
        }
    }

    /// Time of the last entry with `text`.
    fn last(fake: &FakeScanner, text: &str) -> Option<u64> {
        fake.since(0).iter().rfind(|e| e.what.contains(text)).map(|e| e.ms)
    }

    /// Audit finding 1: the capture's stop on the way to closing started a live preview, which the
    /// quit then cut off.
    #[test]
    fn closing_during_a_capture_starts_no_live_preview() {
        let mut w = Window::new("capture", Duration::from_millis(50));
        w.capture();
        w.user_close();
        // The capture is unsaved: first the question. The capture goes on behind it.
        w.until("the question", 10, |w| w.main.app.close_prompt.is_some());
        let from = w.fake.now();
        w.main.app.quit_without_saving();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
        assert!(!w.fake.got(from, "set_display_reso") && !w.fake.got(from, OPEN), "a stream was started while closing\n{}", w.fake.text(from));
        assert!(w.fake.got(from, LIGHT_OFF) && w.fake.got(from, "close_stream_all"), "{}", w.fake.text(from));
        assert_eq!(w.awake.lock().unwrap().first(), Some(&true), "kept awake while the scanner streamed");
    }

    /// The same when Windows (an installer) closes the app: the capture stops first, then the
    /// question; the preview waits for the answer and starts when the user stays.
    #[test]
    fn a_live_preview_held_back_by_a_close_starts_when_the_close_is_called_off() {
        let mut w = Window::new("called-off", Duration::from_millis(50));
        w.capture();
        let from = w.fake.now();
        let ctx = w.ctx.clone();
        w.main.close_flow(&ctx, false);
        w.until("the question", 30, |w| w.main.app.close_prompt.is_some());
        assert_eq!(w.main.app.capture, Capture::Idle);
        w.frames(Duration::from_millis(300));
        assert!(!w.fake.got(from, OPEN) && !w.main.app.preview_starting, "{}", w.fake.text(from));
        w.main.app.close_prompt = None;
        w.until("the live preview", 30, |w| w.main.app.previewing);
        // Quit for good, with the preview running.
        w.main.app.quit_without_saving();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
    }

    /// Audit §5.1 no. 1 (a): a quit while the live preview is still starting gave up after 8 s and
    /// cut the stream off, before the scanner had sent its first frame.
    #[test]
    fn a_quit_waits_for_a_starting_live_preview_and_ends_it() {
        let mut w = Window::new("starting", Duration::from_secs(12));
        w.until("the stream", 10, |w| w.fake.open() > 0);
        w.user_close();
        w.until("the end", 40, |w| w.closed);
        w.assert_all_ended();
        let log = w.fake.text(0);
        assert!(!w.fake.got(0, LIGHT_ON), "the light came on after the quit\n{log}");
        let (off, closed) = (last(&w.fake, LIGHT_OFF), last(&w.fake, CLOSED));
        assert!(off.is_some() && off < closed, "the stream was cut off without a stop\n{log}");
        assert!(!w.main.app.stops.unconfirmed());
    }

    /// Finding 2: "Capture stopped" for a stop that reached nobody. Finding 1 again: no preview on
    /// top of it. And the quit says it a last time.
    #[test]
    fn a_stop_nobody_took_is_said_until_one_gets_through() {
        let mut w = Window::new("unconfirmed", Duration::from_millis(50));
        w.capture();
        w.fake.arm(When::From(0), Fault::Fails);
        let from = w.fake.now();
        w.main.app.stop_scan();
        w.until("the end of the stop", 40, |w| w.main.app.capture == Capture::Idle && !w.main.app.stops.running());
        w.frames(Duration::from_millis(200));
        let app = &w.main.app;
        assert!(app.status.contains("its light or its stream may still be on") && app.status.contains("Disconnect") && !app.status.contains("Capture stopped"), "{}", app.status);
        assert!(!app.previewing && !app.preview_starting && !w.fake.got(from, OPEN), "no stream on top of a stop that failed");
        let notice = ui_viewport::viewport_notice(app, &scancraft_ui::theme::Tokens::get());
        assert!(matches!(&notice, Some(ui_viewport::Notice::Alert(scancraft_ui::kit::AlertLevel::Error, text)) if text == session_close::LIGHT_MAY_BE_ON), "the picture says it too");
        assert!(app.passes.iter().any(|p| p.layer.len() > 0), "the capture is kept");
        // The scanner is back: Disconnect sends the stop again.
        w.fake.disarm();
        let from = w.fake.now();
        w.main.app.disconnect();
        assert_eq!(w.main.app.status, "Disconnecting…", "not disconnected before it is");
        w.until("the disconnect", 30, |w| w.main.app.status == "Disconnected");
        assert!(w.fake.got(from, LIGHT_OFF), "{}", w.fake.text(from));
        assert!(!w.main.app.stops.unconfirmed());
        w.main.app.quit_without_saving();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
    }

    /// Second review, finding 1: a preview's unconfirmed stop said nothing (no event carried it);
    /// the status line and the picture must say it, on every stage.
    #[test]
    fn a_preview_stop_nobody_took_is_said_on_every_stage() {
        let mut w = Window::new("preview-unconfirmed", Duration::from_millis(50));
        w.until("the live preview", 30, |w| w.main.app.previewing);
        w.fake.arm(When::From(0), Fault::Fails);
        let from = w.fake.now();
        w.main.app.stop_preview();
        w.until("the end of the stop", 40, |w| !w.main.app.previewing && !w.main.app.stops.running());
        w.frames(Duration::from_millis(200));
        let app = &w.main.app;
        assert!(app.stops.unconfirmed(), "the stop reached nobody");
        assert!(app.status.contains("its light or its stream may still be on"), "the status line says it: {}", app.status);
        assert!(!w.fake.got(from, OPEN), "no stream on top of a stop that failed");
        for stage in Stage::ALL {
            w.main.app.stage = stage;
            w.frame();
            let notice = ui_viewport::viewport_notice(&w.main.app, &scancraft_ui::theme::Tokens::get());
            assert!(
                matches!(&notice, Some(ui_viewport::Notice::Alert(scancraft_ui::kit::AlertLevel::Error, text)) if text == session_close::LIGHT_MAY_BE_ON),
                "{stage:?}: the picture says it too"
            );
        }
        // The scanner is back: Disconnect sends the stop again.
        w.fake.disarm();
        let from = w.fake.now();
        w.main.app.disconnect();
        w.until("the disconnect", 30, |w| w.main.app.status == "Disconnected");
        assert!(w.fake.got(from, LIGHT_OFF), "{}", w.fake.text(from));
        assert!(!w.main.app.stops.unconfirmed());
        w.main.app.quit_without_saving();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
    }

    #[test]
    fn a_quit_whose_stop_nobody_took_says_so_before_the_window_goes() {
        let mut w = Window::new("quit-unconfirmed", Duration::from_millis(50));
        w.until("the live preview", 30, |w| w.main.app.previewing);
        w.fake.arm(When::From(0), Fault::Fails);
        w.user_close();
        w.until("the warning", 60, |w| w.main.quitting.as_ref().is_some_and(|q| q.warned.is_some()));
        w.frames(Duration::from_millis(300));
        assert!(!w.closed, "the warning waits for the user");
        // Nobody answers it: a window may not hold up an installer or a logoff for good.
        w.main.quitting.as_mut().unwrap().warned = Instant::now().checked_sub(WARNING_WAIT);
        w.until("the end", 10, |w| w.closed);
        w.assert_all_ended();
        assert!(w.fake.got(0, LIGHT_OFF));
    }

    /// Finding 3: Windows' idle sleep cut a stream off. A minimised window takes no events, so it
    /// must not keep the PC awake for a stream that is long over.
    #[test]
    fn windows_stays_awake_only_while_the_scanner_streams() {
        let mut w = Window::new("awake", Duration::from_millis(50));
        w.main.app.no_auto_preview = true;
        w.capture();
        assert_eq!(*w.awake.lock().unwrap(), [true], "asked once, for the preview and the capture");
        let hidden = |w: &mut Window| {
            let mut input = egui::RawInput::default();
            input.viewports.entry(egui::ViewportId::ROOT).or_default().minimized = Some(true);
            let main = &mut w.main;
            let _ = w.ctx.run_logic(&input, |ctx| eframe::App::logic(main, ctx, &mut eframe::Frame::_new_kittest()));
        };
        hidden(&mut w);
        assert_eq!(*w.awake.lock().unwrap(), [true], "minimised, and the capture goes on");
        w.main.app.stop_scan();
        let t = Instant::now();
        while w.awake.lock().unwrap().len() < 2 && t.elapsed() < Duration::from_secs(20) {
            hidden(&mut w);
            std::thread::sleep(Duration::from_millis(20));
        }
        assert_eq!(*w.awake.lock().unwrap(), [true, false], "still minimised, the capture is over");
        w.until("the stopped capture", 20, |w| w.main.app.capture == Capture::Idle);
        // A preview, and the program ends without its window's help (a panic, an error).
        w.main.app.start_preview();
        w.until("the live preview", 20, |w| w.main.app.previewing);
        w.frame();
        assert_eq!(w.awake.lock().unwrap().last(), Some(&true));
        w.main.keep_awake = session_close::KeepAwake::system();
        assert_eq!(w.awake.lock().unwrap().last(), Some(&false), "let go when dropped");
        w.main.app.quit_without_saving();
        w.until("the end", 30, |w| w.closed);
    }

    /// One pass of a minimised window, as eframe makes it (`update_logic_only`): no egui pass, only
    /// `logic`; the input is saved for the next pass and the window's events are cleared. With
    /// `close`, the user asks the window to close first. Returns the commands the pass sent.
    fn hidden_logic(w: &mut Window, close: bool) -> Vec<egui::ViewportCommand> {
        w.set_minimised(true);
        if close {
            w.user_close();
        }
        w.pass()
    }

    /// Second review, finding 3: a preview start that fails while the window is minimised kept
    /// Windows awake until the window was restored (the event that ends the start was taken only
    /// in `ui`). The hold must end with the start, without a drawn frame.
    #[test]
    fn a_failed_preview_start_while_minimised_lets_the_pc_sleep_again() {
        let mut w = Window::new("awake-failed-start", Duration::from_millis(50));
        w.main.app.no_auto_preview = true;
        w.until("the live preview", 30, |w| w.main.app.previewing);
        w.frame();
        assert_eq!(w.awake.lock().unwrap().last(), Some(&true), "awake while the preview runs");
        // Stop the preview, then start one that fails: the scanner answers nothing.
        w.main.app.stop_preview();
        w.until("the preview stopped", 30, |w| !w.main.app.previewing && !w.main.app.stops.running());
        w.fake.arm(When::From(0), Fault::Fails);
        w.main.app.start_preview();
        w.until("the start is under way", 10, |w| w.main.app.preview_starting);
        w.frame();
        assert_eq!(w.awake.lock().unwrap().last(), Some(&true), "awake while the start runs");
        // Minimised, no drawn frame: the start fails, and the hold ends with it.
        let t = Instant::now();
        while w.awake.lock().unwrap().last() != Some(&false) && t.elapsed() < Duration::from_secs(60) {
            hidden_logic(&mut w, false);
            std::thread::sleep(Duration::from_millis(20));
        }
        assert_eq!(w.awake.lock().unwrap().last(), Some(&false), "the failed start let the PC sleep again, still minimised");
        assert!(!w.main.app.preview_starting && !w.main.app.previewing, "the start ended");
        w.fake.disarm();
        w.main.app.quit_without_saving();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
    }

    /// Second review, finding 4: closing a minimised window (from the task bar) ran only `logic`,
    /// which never cancelled the close: the warning about an unconfirmed stop and the question
    /// about unsaved passes were skipped. `logic` must cancel the close, restore the window and
    /// bring it to the front, so the next drawn pass shows the usual question.
    #[test]
    fn a_close_of_a_minimised_window_is_cancelled_and_the_window_comes_forward() {
        let mut w = Window::new("minimised-close", Duration::from_millis(50));
        w.main.app.no_auto_preview = true;
        w.until("the live preview", 30, |w| w.main.app.previewing);
        // Unsaved passes: the close must ask, not just close.
        w.main.app.start_scan();
        w.until("a capture with points", 30, |w| w.main.app.capture == Capture::Running && w.main.app.passes.iter().any(|p| p.layer.len() > 0));
        w.main.app.stop_scan();
        w.until("the capture stopped", 30, |w| w.main.app.capture == Capture::Idle && !w.main.app.stops.running());
        assert!(w.main.app.any_dirty(), "the capture left unsaved changes");
        // The close comes while the window is minimised: only `logic` runs. The request is NOT
        // repeated by hand: eframe clears the window's events after a logic-only pass and the
        // next input's viewport information replaces the old, so without the app remembering it
        // the request is lost (window-close review, scanner-3).
        let commands = hidden_logic(&mut w, true);
        assert!(commands.contains(&egui::ViewportCommand::CancelClose), "the close is cancelled in logic too: {commands:?}");
        assert!(commands.contains(&egui::ViewportCommand::Minimized(false)), "the window is restored: {commands:?}");
        assert!(commands.contains(&egui::ViewportCommand::Focus), "the window comes to the front: {commands:?}");
        assert!(!w.closed, "the window did not close");
        // The next drawn pass runs the close flow with the remembered request: the question.
        w.until("the question", 10, |w| w.main.app.close_prompt.is_some());
        assert!(!w.closed, "unsaved passes are never closed without the question");
        // Answer it: the quit goes ahead through the normal path.
        w.main.app.quit_without_saving();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
    }

    /// Second review, finding 4 again: with an unconfirmed stop, a close of the minimised window
    /// must not skip the warning before the window goes.
    #[test]
    fn a_close_of_a_minimised_window_with_an_unconfirmed_stop_still_warns() {
        let mut w = Window::new("minimised-close-warn", Duration::from_millis(50));
        w.main.app.no_auto_preview = true;
        w.until("the live preview", 30, |w| w.main.app.previewing);
        w.fake.arm(When::From(0), Fault::Fails);
        w.main.app.stop_preview();
        w.until("the stop ended", 40, |w| !w.main.app.previewing && !w.main.app.stops.running());
        assert!(w.main.app.stops.unconfirmed(), "the stop reached nobody");
        // The close comes while the window is minimised: only `logic` runs; the request is not
        // repeated by hand (scanner-3).
        let commands = hidden_logic(&mut w, true);
        assert!(commands.contains(&egui::ViewportCommand::CancelClose), "the close is cancelled in logic too: {commands:?}");
        assert!(commands.contains(&egui::ViewportCommand::Minimized(false)), "the window is restored: {commands:?}");
        assert!(!w.closed, "the window did not close");
        // The next drawn pass runs the close flow with the remembered request, and the quit says
        // it a last time. The scanner still answers nothing, so the quit's own stop try fails
        // too and the warning stays.
        w.until("the warning", 60, |w| w.main.quitting.as_ref().is_some_and(|q| q.warned.is_some()) || w.closed);
        assert!(!w.closed, "the warning waits for the user");
        // Nobody answers it: a window may not hold up an installer or a logoff for good.
        if let Some(q) = w.main.quitting.as_mut() {
            q.warned = Instant::now().checked_sub(WARNING_WAIT);
        }
        w.fake.disarm();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
        assert!(w.fake.got(0, LIGHT_OFF));
    }

    // ------------------------------------------------------------------ window-close review
    // The findings of the independent review of the window close (its scanner-1, -3, -6 and the
    // second reader's minimised-app finding), each with the test that shows the fault. The
    // window is driven by the eframe-like harness above: `logic` and then `ui` in the same pass,
    // the minimised state passed on, the window's events cleared after each pass, `CancelClose`
    // honoured — the old tests set the close request by hand and could not see these faults.

    /// Connects the simulated scanner (no HTTP fake needed) and waits for the connection.
    fn connect_mock(w: &mut Window) {
        let dev = scancraft_driver::MockDevice::new(scancraft_driver::DeviceTransport::Virtual { name: "simulated_scanner_0".into() });
        w.main.app.connect_device(Box::new(dev), "mock");
        w.until("the connection", 30, |w| w.main.app.connection.is_some());
    }

    /// scanner-1: one click on the idle app (no scanner connected, nothing unsaved) must close
    /// it at once. Without the fix `logic` cancelled the close of the visible window too and
    /// `begin_quit` set `shut_down` without asking the window to close: the window stayed open
    /// with the app shut down, and only a second click closed it.
    #[test]
    fn one_click_closes_the_idle_app() {
        let mut w = Window::idle("idle-close");
        w.frame();
        assert!(!w.main.app.any_dirty() && w.main.app.connection.is_none());
        w.user_close();
        w.until("the end", 10, |w| w.closed);
        assert!(w.main.shut_down, "the app is shut down");
    }

    /// scanner-1, second form, the review's scenario: the first click on the idle app (no
    /// scanner connected) is swallowed and leaves the app shut down with its window open; the
    /// user keeps working — connects, scans a pass — and closes again: without the fix that
    /// close dropped the unsaved pass without the Save / Discard / Cancel question, because
    /// `shut_down` was still set from the first click.
    #[test]
    fn a_close_after_a_swallowed_first_click_still_asks() {
        let mut w = Window::idle("swallowed-first-click");
        w.frame();
        // The first click on the idle app: without the fix nothing happens (the window stays
        // open) and the app is left shut down. With the fix the app has closed, so there is
        // nothing to keep working in — the test then ends here, proven by one_click_closes_the_idle_app.
        w.user_close();
        w.frames(Duration::from_millis(300));
        if w.closed {
            // Fixed: the first click closed the idle app at once.
            return;
        }
        assert!(w.main.shut_down, "without the fix the swallowed click leaves the app shut down");
        // The user keeps working: connect, scan a pass, stop it. (The capture starts without the
        // live preview; without the fix the swallowed click also keeps `closing()` true, so the
        // preview never starts on its own — the second reader's related symptom.)
        connect_mock(&mut w);
        w.main.app.start_scan();
        w.until("a capture with points", 30, |w| w.main.app.capture == Capture::Running && w.main.app.passes.iter().any(|p| p.layer.len() > 0));
        w.main.app.stop_scan();
        w.until("the capture stopped", 30, |w| w.main.app.capture == Capture::Idle && !w.main.app.stops.running());
        assert!(w.main.app.any_dirty(), "the capture left unsaved changes");
        // The next close: without the fix it drops the unsaved pass without asking.
        w.user_close();
        w.frames(Duration::from_millis(500));
        assert!(!w.closed, "the close after the swallowed first click dropped the unsaved pass without the question");
        assert!(w.main.app.close_prompt.is_some(), "the question appears");
        w.main.app.quit_without_saving();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
    }

    /// scanner-1, third form: 'Quit Without Saving' with nothing connected and no working folder
    /// left the window open (quit_confirmed and shut_down both set, no Close command sent).
    #[test]
    fn quit_without_saving_closes_the_idle_app() {
        let mut w = Window::idle("idle-quit-without-saving");
        w.frame();
        w.main.app.quit_without_saving();
        w.until("the end", 10, |w| w.closed);
    }

    /// scanner-1, fourth form: an installer asks the idle app to end (WM_QUERYENDSESSION answered
    /// yes, then WM_ENDSESSION with ENDSESSION_CLOSEAPP). Without the fix the end request stayed
    /// open: `begin_quit` set `shut_down` and sent no `Close`.
    #[test]
    fn an_installer_end_request_closes_the_idle_app() {
        let mut w = Window::idle("idle-installer");
        w.frame();
        // What the window procedure does: the query is answered from the published state, the
        // end session sets the request and wakes the window.
        assert!(w.main.session_close.on_query_end_session(0x10, session_close::ENDSESSION_CLOSEAPP), "nothing holds the idle app");
        assert!(w.main.session_close.on_end_session(0x10, 1, session_close::ENDSESSION_CLOSEAPP));
        w.until("the end", 10, |w| w.closed);
    }

    /// scanner-3: closing a minimised window (from the task bar) only restored it — no question,
    /// no quit; the user had to close again. The close event is lost between the logic-only pass
    /// and the next drawn pass, so the app must remember it. Tested without setting the close
    /// request a second time, with and without an unsaved pass.
    #[test]
    fn a_close_of_a_minimised_window_is_not_lost() {
        for unsaved in [false, true] {
            let mut w = Window::new(if unsaved { "minimised-close-unsaved" } else { "minimised-close-clean" }, Duration::from_millis(50));
            w.main.app.no_auto_preview = true;
            w.until("the live preview", 30, |w| w.main.app.previewing);
            if unsaved {
                w.main.app.start_scan();
                w.until("a capture with points", 30, |w| w.main.app.capture == Capture::Running && w.main.app.passes.iter().any(|p| p.layer.len() > 0));
                w.main.app.stop_scan();
                w.until("the capture stopped", 30, |w| w.main.app.capture == Capture::Idle && !w.main.app.stops.running());
                assert!(w.main.app.any_dirty());
            }
            w.set_minimised(true);
            w.frames(Duration::from_millis(100));
            // One close from the task bar, then 6 s of observation: no second close request.
            // `logic` cancels the close and asks for the window to be restored and brought
            // forward; the harness's window manager restores it (see `Window::restored`), so the
            // next pass is a drawn one, as on a real desktop.
            w.user_close();
            let t = Instant::now();
            while t.elapsed() < Duration::from_secs(6) && !w.closed && w.main.app.close_prompt.is_none() {
                w.pass();
                std::thread::sleep(w.pace);
            }
            if unsaved {
                assert!(!w.closed, "unsaved passes are never closed without the question");
                assert!(w.main.app.close_prompt.is_some(), "the question appears without a second close (unsaved)");
                w.main.app.quit_without_saving();
                w.until("the end", 30, |w| w.closed);
            } else {
                assert!(w.closed, "the close of the minimised window ended the app without a second click");
            }
            w.assert_all_ended();
        }
    }

    /// The second reader's finding, scenario A: a minimised app does not carry out an installer's
    /// end request — it is handled only in `ui`, which eframe does not call for a minimised
    /// window. The window procedure answered yes and set the request, but the app was still
    /// running 6 s later. Also: a refused request (unsaved work) must bring the window forward.
    #[test]
    fn a_minimised_app_ends_for_an_installer() {
        // Idle and minimised: the installer's request ends the app without the window restored.
        let mut w = Window::idle("minimised-installer");
        w.frame();
        w.set_minimised(true);
        w.frames(Duration::from_millis(100));
        assert!(w.main.session_close.on_query_end_session(0x10, session_close::ENDSESSION_CLOSEAPP));
        assert!(w.main.session_close.on_end_session(0x10, 1, session_close::ENDSESSION_CLOSEAPP));
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(6) && !w.closed {
            w.pass();
            std::thread::sleep(w.pace);
        }
        assert!(w.closed, "the minimised app ended for the installer within 6 s");
        // Refused (unsaved work): the window comes forward so the question is seen.
        let mut w = Window::new("minimised-installer-refused", Duration::from_millis(50));
        w.main.app.no_auto_preview = true;
        w.until("the live preview", 30, |w| w.main.app.previewing);
        w.main.app.start_scan();
        w.until("a capture with points", 30, |w| w.main.app.capture == Capture::Running && w.main.app.passes.iter().any(|p| p.layer.len() > 0));
        w.main.app.stop_scan();
        w.until("the capture stopped", 30, |w| w.main.app.capture == Capture::Idle && !w.main.app.stops.running());
        w.frame();
        w.set_minimised(true);
        w.frames(Duration::from_millis(100));
        assert!(!w.main.session_close.on_query_end_session(0x10, session_close::ENDSESSION_CLOSEAPP), "unsaved work refuses the query");
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(6) && w.minimised == Some(true) {
            w.pass();
            std::thread::sleep(w.pace);
        }
        assert_eq!(w.minimised, Some(false), "the refused request brought the window forward");
        w.until("the question", 10, |w| w.main.app.close_prompt.is_some());
        assert!(!w.closed);
        w.main.app.quit_without_saving();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
    }

    /// The second reader's finding, scenario B: the user closes the app and minimises the window
    /// while "Closing ScanCraft" shows. The background part ends, but the program stayed alive
    /// until the window was restored, because only `ui` finished the quit.
    #[test]
    fn a_minimised_app_finishes_a_quit_under_way() {
        let mut w = Window::new("minimised-quit-under-way", Duration::from_millis(50));
        w.main.app.no_auto_preview = true;
        w.until("the live preview", 30, |w| w.main.app.previewing);
        w.user_close();
        w.until("the quit is under way", 10, |w| w.main.quitting.is_some());
        // The user minimises the window while the quit runs; the scanner stop ends in the
        // background. The program must end without the window being restored.
        w.set_minimised(true);
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(30) && !w.closed {
            w.pass();
            std::thread::sleep(w.pace);
        }
        assert!(w.closed, "the minimised app ended once the quit's background part was done");
        w.assert_all_ended();
    }

    /// Space behind the Save card or a question started or stopped a capture.
    #[test]
    fn no_shortcut_acts_behind_the_save_card_or_a_question() {
        let mut w = Window::idle("behind-the-card");
        let ctx = egui::Context::default();
        let space = |w: &mut Window| {
            w.main.app.status.clear();
            let key = egui::Event::Key { key: egui::Key::Space, physical_key: None, pressed: true, repeat: false, modifiers: Default::default() };
            let _ = test_frame::run_ui(&ctx, egui::RawInput { events: vec![key], ..Default::default() }, |ui| w.main.shortcuts(&ui.ctx().clone()));
            w.main.app.status.clone()
        };
        assert_eq!(space(&mut w), "Connect a scanner first", "without a card the key acts");
        w.main.app.tool = Some(model::Tool::SaveProject);
        assert_eq!(space(&mut w), "", "behind the Save card it does not");
        w.main.app.tool = None;
        w.main.app.close_prompt = Some(app::ClosePrompt::Quit);
        assert_eq!(space(&mut w), "", "nor behind a question");
        w.main.app.close_prompt = None;
        assert_eq!(space(&mut w), "Connect a scanner first");
    }

    /// Ctrl+comma opens and closes the Settings window, and no app shortcut acts behind it.
    #[test]
    fn ctrl_comma_toggles_the_settings_window_and_blocks_other_shortcuts() {
        let mut w = Window::idle("settings-shortcuts");
        let ctx = egui::Context::default();
        // egui takes the modifiers from ModifiersChanged events, not from the key events.
        let modifiers = |command: bool| egui::Event::ModifiersChanged(egui::Modifiers { command, ..Default::default() });
        let key = |key: egui::Key| egui::Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers: Default::default() };
        let run = |w: &mut Window, events: Vec<egui::Event>| {
            let _ = test_frame::run_ui(&ctx, egui::RawInput { events, ..Default::default() }, |ui| {
                w.main.shortcuts(&ui.ctx().clone())
            });
        };
        run(&mut w, vec![modifiers(true), key(egui::Key::Comma)]);
        assert!(w.main.app.settings_window.open, "Ctrl+comma opened the Settings window");
        w.main.app.status.clear();
        run(&mut w, vec![modifiers(false), key(egui::Key::Space)]);
        assert_eq!(w.main.app.status, "", "Space does not act behind the Settings window");
        run(&mut w, vec![modifiers(true), key(egui::Key::Comma)]);
        assert!(!w.main.app.settings_window.open, "Ctrl+comma closed it again");
        run(&mut w, vec![modifiers(false), key(egui::Key::Space)]);
        assert_eq!(w.main.app.status, "Connect a scanner first", "Space acts again after the close");
    }

    /// Review finding 1 (2026-12-25): a waiting Track Again result holds the window's close and a
    /// Windows session end the way unsaved work does, instead of being dropped silently.
    #[test]
    fn a_waiting_track_again_result_holds_the_window_and_the_session() {
        let mut w = Window::idle("again-ways-out");
        w.main.app.no_auto_preview = true;
        w.main.app.record_simulator = true;
        w.main.app.connect_device(
            Box::new(
                scancraft_driver::MockDevice::new(scancraft_driver::DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
                    .with_motion(scancraft_driver::mock::MockMotion::default()),
            ),
            "mock",
        );
        w.until("the simulator", 30, |w| w.main.app.connection.is_some());
        w.main.app.scan_config.tracking = scancraft_driver::TrackingMode::Feature;
        w.main.app.scan_config.turntable_mode = scancraft_driver::TurntableMode::HandheldFreeform;
        w.main.app.scan_config.color_texture = false;
        w.main.app.start_scan();
        w.until("frames captured", 60, |w| w.main.app.passes.iter().any(|p| p.frames >= 20));
        w.main.app.stop_scan();
        w.until("the capture stopped", 60, |w| w.main.app.capture == Capture::Idle && !w.main.app.stops.running());
        w.frames(Duration::from_millis(500));
        let id = w.main.app.passes.first().map(|p| p.id).expect("a pass");
        // Save so the project is not dirty: only the waiting result should hold the close.
        w.main.app.save_project(w.dir.join("Bracket"));
        w.until("the project saved", 60, |w| w.main.app.busy.is_none() && !w.main.app.dirty());
        w.main.app.open_track_again(id);
        assert!(w.main.app.track_again.is_some(), "{}", w.main.app.status);
        w.main.app.run_track_again();
        w.until("the Track Again result", 120, |w| w.main.app.track_again_waits());
        assert!(!w.main.app.dirty(), "a waiting result is not an unsaved change");

        // (a) The window's close asks and stays: the question must not be dropped as stale.
        w.user_close();
        w.frames(Duration::from_millis(400));
        assert!(!w.closed, "the window closed and dropped the waiting result");
        assert_eq!(w.main.app.close_prompt, Some(app::ClosePrompt::Quit), "the quit question is open: {}", w.main.app.status);

        // (b) A Windows session end holds the way unsaved work does.
        assert!(w.main.session_state().dirty, "a waiting result counts as unsaved for Windows");
        assert!(!w.main.session_close.on_query_end_session(0x10, session_close::ENDSESSION_CLOSEAPP), "the installer's query is refused");

        // The question's "Discard Result" gives up the result and quits (nothing else is unsaved).
        w.main.app.discard_results_and_quit();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
    }

    /// Review finding 8, rule 8 (2026-12-26): a waiting Check Pass result holds the window's
    /// close and a Windows session end the way unsaved work does, instead of being dropped
    /// silently. The Track Again test above does the same for its result.
    #[test]
    fn a_waiting_check_pass_result_holds_the_window_and_the_session() {
        let mut w = Window::idle("check-ways-out");
        w.main.app.no_auto_preview = true;
        w.main.app.record_simulator = true;
        w.main.app.connect_device(
            Box::new(
                scancraft_driver::MockDevice::new(scancraft_driver::DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
                    .with_motion(scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() }),
            ),
            "mock",
        );
        w.until("the simulator", 30, |w| w.main.app.connection.is_some());
        w.main.app.scan_config.tracking = scancraft_driver::TrackingMode::Feature;
        w.main.app.scan_config.turntable_mode = scancraft_driver::TurntableMode::HandheldFreeform;
        w.main.app.scan_config.color_texture = false;
        w.main.app.start_scan();
        w.until("frames captured", 60, |w| w.main.app.passes.iter().any(|p| p.frames >= 70));
        w.main.app.stop_scan();
        w.until("the capture stopped", 60, |w| w.main.app.capture == Capture::Idle && !w.main.app.stops.running());
        w.frames(Duration::from_millis(500));
        let id = w.main.app.passes.first().map(|p| p.id).expect("a pass");
        // A fault for the check to find: the last third of the stored frames turned.
        w.main.app.dev_turn_last_third(id, 6.0);
        // Save so the project is not dirty: only the waiting result should hold the close.
        w.main.app.save_project(w.dir.join("Bracket"));
        w.until("the project saved", 60, |w| w.main.app.busy.is_none() && !w.main.app.dirty());
        w.main.app.open_check_pass(id);
        assert!(w.main.app.check_pass.is_some(), "{}", w.main.app.status);
        assert_eq!(w.main.app.check_pass_refusal(id), None, "{}", w.main.app.status);
        w.main.app.run_check_pass();
        w.until("the Check Pass result", 180, |w| w.main.app.check_pass_waits());
        assert!(!w.main.app.dirty(), "a waiting result is not an unsaved change");

        // (a) The window's close asks and stays: the question must not be dropped as stale.
        w.user_close();
        w.frames(Duration::from_millis(400));
        assert!(!w.closed, "the window closed and dropped the waiting result");
        assert_eq!(w.main.app.close_prompt, Some(app::ClosePrompt::Quit), "the quit question is open: {}", w.main.app.status);

        // (b) A Windows session end holds the way unsaved work does.
        assert!(w.main.session_state().dirty, "a waiting result counts as unsaved for Windows");
        assert!(!w.main.session_close.on_query_end_session(0x10, session_close::ENDSESSION_CLOSEAPP), "the installer's query is refused");

        // The question's "Discard Result" gives up the result and quits (nothing else is unsaved).
        w.main.app.discard_results_and_quit();
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
    }

    /// scanner-6: a quit after a failed disconnect (the stop unconfirmed, the alert showing)
    /// closed without the 'Check the Scanner' question, because `begin_shutdown` had nothing to
    /// do and returned None. The question must appear and hold the window until it is answered or
    /// its 60 s limit is over.
    #[test]
    fn a_quit_after_a_failed_disconnect_asks_about_the_scanner() {
        let mut w = Window::new("quit-after-failed-disconnect", Duration::from_millis(50));
        w.main.app.no_auto_preview = true;
        w.until("the live preview", 30, |w| w.main.app.previewing);
        // The disconnect's stop reaches nobody: the scanner answers nothing from now on.
        w.fake.arm(When::From(0), Fault::Fails);
        w.main.app.disconnect();
        w.until("the disconnect ended", 60, |w| w.main.app.connection.is_none() && !w.main.app.stops.running());
        assert!(w.main.app.stops.unconfirmed(), "the stop reached nobody");
        w.frames(Duration::from_millis(200));
        assert!(w.main.app.status.contains("its light or its stream may still be on"), "the alert shows: {}", w.main.app.status);
        // The user closes the window: the question, not a silent close.
        w.user_close();
        w.until("the warning", 30, |w| w.main.quitting.as_ref().is_some_and(|q| q.warned.is_some()) || w.closed);
        assert!(!w.closed, "the question holds the window open");
        assert!(w.main.quitting.is_some(), "the quit waits with its question");
        // Nobody answers it: a window may not hold up an installer or a logoff for good.
        if let Some(q) = w.main.quitting.as_mut() {
            q.warned = Instant::now().checked_sub(WARNING_WAIT);
        }
        w.until("the end", 10, |w| w.closed);
        w.assert_all_ended();
    }

    /// What the user does in a sweep case.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Act {
        Preview,
        StopPreview,
        /// Start with the live preview on.
        Capture,
        StopCapture,
        Pause,
        Disconnect,
        QuitDuringPreviewStart,
        QuitDuringCapture,
    }

    /// Longest a start and a stop may take in the app; a quit has [`session_close::SCANNER_STOP_WAIT`].
    const START_LIMIT: Duration = Duration::from_secs(80);
    const STOP_LIMIT: Duration = Duration::from_secs(40);

    /// `act` while the scanner has `fault`, then a quit while it still has it. Returns the control
    /// requests `act` made, how long it took and how long the quit took, whether the app warned
    /// about the light, and what went wrong.
    fn sweep_case(act: Act, fault: Option<(When, Fault)>) -> (usize, Duration, Duration, bool, Vec<String>) {
        let name = format!("sweep-{act:?}-{fault:?}").chars().filter(|c| c.is_ascii_alphanumeric() || *c == '-').collect::<String>();
        let mut w = Window::with(&name, Duration::from_millis(100), Duration::from_millis(500));
        w.pace = Duration::from_millis(40);
        let starts = matches!(act, Act::Preview | Act::QuitDuringPreviewStart);
        if starts {
            // The connection's own preview out of the way.
            w.until("the live preview", 60, |w| w.main.app.previewing);
            w.main.app.stop_preview();
            w.until("the preview's stop", 60, |w| !w.main.app.stops.running());
        } else if matches!(act, Act::Capture | Act::StopPreview) {
            w.until("the live preview", 60, |w| w.main.app.previewing);
        } else {
            w.capture();
        }
        let (when, fault) = fault.unwrap_or((When::Nth(usize::MAX), Fault::Fails));
        let at = match when {
            When::Nth(i) | When::From(i) if i < usize::MAX => i,
            _ => 0,
        };
        w.fake.arm(when, fault);
        let mut wrong = Vec::new();
        let t = Instant::now();
        let quits = matches!(act, Act::QuitDuringPreviewStart | Act::QuitDuringCapture);
        match act {
            Act::Preview => w.main.app.start_preview(),
            Act::StopPreview => w.main.app.stop_preview(),
            Act::Capture => w.main.app.start_scan(),
            Act::StopCapture => w.main.app.stop_scan(),
            Act::Pause => {
                w.main.app.toggle_pause();
                w.frames(Duration::from_millis(200));
                w.main.app.toggle_pause();
                w.frames(Duration::from_millis(200));
            }
            Act::Disconnect => w.main.app.disconnect(),
            Act::QuitDuringPreviewStart => {
                // The quit comes when the request with the fault does, or with the preview on.
                w.main.app.start_preview();
                while w.fake.count() <= at && w.main.app.preview_starting {
                    w.frame();
                    std::thread::sleep(Duration::from_millis(5));
                }
            }
            Act::QuitDuringCapture => {}
        }
        let mut settle = |w: &mut Window, limit: Duration, done: &dyn Fn(&ScanCraftApp) -> bool| {
            let t = Instant::now();
            while !done(&w.main.app) && t.elapsed() < limit + Duration::from_secs(10) {
                w.frame();
                std::thread::sleep(w.pace);
            }
            if t.elapsed() > limit {
                wrong.push(format!("took {:.1} s", t.elapsed().as_secs_f32()));
            }
        };
        let busy = |app: &ScanCraftApp| app.stops.running() || matches!(app.capture, Capture::Starting | Capture::Stopping);
        if matches!(act, Act::Preview | Act::Capture) {
            settle(&mut w, START_LIMIT, &|app| !busy(app) && !app.preview_starting);
        } else if !quits {
            settle(&mut w, STOP_LIMIT, &|app| !busy(app));
        }
        let took = t.elapsed();
        // The live preview that follows a capture's stop.
        if !quits {
            settle(&mut w, START_LIMIT, &|app| !busy(app) && !app.preview_starting);
        }
        w.frames(Duration::from_millis(200));
        // Nothing streams for the app and the light may be on: the picture says so, and the status
        // line claims nothing else.
        let app = &w.main.app;
        let idle = app.capture == Capture::Idle && !app.previewing && !app.preview_starting && !app.stops.running();
        let mut warned = app.stops.unconfirmed();
        if idle && w.fake.may_be_lit() {
            if !matches!(ui_viewport::viewport_notice(app, &scancraft_ui::theme::Tokens::get()), Some(ui_viewport::Notice::Alert(_, text)) if text == session_close::LIGHT_MAY_BE_ON) {
                wrong.push("the light may be on and the picture does not say so".into());
            }
            if app.status == "Disconnected" || app.status.starts_with("Capture stopped") {
                wrong.push(format!("the light may be on and the status says {:?}", app.status));
            }
        }
        if act == Act::Pause && w.fake.count() > 0 {
            wrong.push("a pause sent something".into());
        }
        let requests = w.fake.count();
        let t = Instant::now();
        w.main.app.quit_without_saving();
        let limit = session_close::SCANNER_STOP_WAIT + STOP_LIMIT;
        while !w.closed && t.elapsed() < limit {
            if let Some(q) = w.main.quitting.as_mut().filter(|q| q.warned.is_some()) {
                q.warned = Instant::now().checked_sub(WARNING_WAIT);
                warned = true;
            }
            w.frame();
            std::thread::sleep(w.pace);
        }
        let quit = t.elapsed();
        if !w.closed {
            wrong.push("the window did not close in time".into());
        }
        if !w.fake.wait_closed(Duration::from_secs(2)) || w.main.app.stops.running() || w.lock.exists() {
            wrong.push("a stream, a stop or the scanner lock is left".into());
        }
        if w.awake.lock().unwrap().last() != Some(&false) {
            wrong.push("Windows is still kept awake".into());
        }
        if w.fake.may_be_lit() && !warned {
            wrong.push("the light may be on after the quit and nothing said so".into());
        }
        if w.fake.cut_off() > 0 {
            wrong.push("a stream was cut off without a try to stop it".into());
        }
        if !wrong.is_empty() {
            wrong.push(format!("status {:?}\n{}", w.main.app.status, w.fake.text(0)));
        }
        (requests, took, quit, warned, wrong)
    }

    const ACTS: [Act; 6] = [Act::Preview, Act::StopPreview, Act::Capture, Act::StopCapture, Act::Pause, Act::Disconnect];
    const QUITS: [Act; 2] = [Act::QuitDuringPreviewStart, Act::QuitDuringCapture];
    const FAULTS: [Fault; 5] = [Fault::Fails, Fault::Refused, Fault::Busy, Fault::Hangs, Fault::Late(Duration::from_millis(2500))];

    /// `gone`: only a scanner that fails from the first request on, else every request in turn.
    fn sweep(acts: &[Act], faults: &[Fault], gone: bool, at_once: usize) {
        let mut cases = Vec::new();
        // How many requests each action makes when nothing goes wrong.
        let normal: Vec<usize> = std::thread::scope(|s| {
            let run = |act: Act| {
                s.spawn(move || {
                    let (requests, _, _, warned, wrong) = sweep_case(act, None);
                    assert!(wrong.is_empty() && !warned, "{act:?} without a fault: {}", wrong.join("; "));
                    requests
                })
            };
            if gone {
                return vec![1; acts.len()];
            }
            let runs: Vec<_> = acts.iter().map(|act| run(*act)).collect();
            runs.into_iter().map(|r| r.join().expect("a case without a fault")).collect()
        });
        for (act, requests) in acts.iter().copied().zip(normal) {
            // (What a quit sends is not counted: the requests of the start or stop it meets.)
            let requests = match act {
                _ if gone => 1,
                Act::QuitDuringPreviewStart => 28,
                Act::QuitDuringCapture => 5,
                _ => requests.max(1),
            };
            for fault in faults {
                let whens = (0..requests).flat_map(|i| [When::Nth(i), When::From(i)]);
                cases.extend(whens.filter(|when| !gone || matches!(when, When::From(_))).map(|when| (act, when, *fault)));
            }
        }
        let total = cases.len();
        let queue = Mutex::new(cases.into_iter());
        type Row = (usize, usize, Duration, Duration);
        let rows: Mutex<std::collections::BTreeMap<(usize, String), Row>> = Mutex::default();
        let bad: Mutex<Vec<String>> = Mutex::default();
        std::thread::scope(|s| {
            for _ in 0..at_once {
                s.spawn(|| loop {
                    let Some((act, when, fault)) = queue.lock().unwrap().next() else { return };
                    let (_, took, quit, warned, wrong) = sweep_case(act, Some((when.clone(), fault)));
                    let key = (acts.iter().position(|a| *a == act).unwrap(), format!("{fault:?}"));
                    let mut rows = rows.lock().unwrap();
                    let row = rows.entry(key).or_default();
                    *row = (row.0 + 1, row.1 + usize::from(warned), row.2.max(took), row.3.max(quit));
                    if !wrong.is_empty() {
                        bad.lock().unwrap().push(format!("{act:?} {fault:?} {when:?}: {}", wrong.join("; ")));
                    }
                });
            }
        });
        println!("| Action | Fault | Cases | App warned about the light | Longest action | Longest quit after it |\n|---|---|---|---|---|---|");
        for ((act, fault), (n, warned, took, quit)) in rows.into_inner().unwrap() {
            println!("| {:?} | {fault} | {n} | {warned} | {:.1} s | {:.1} s |", acts[act], took.as_secs_f32(), quit.as_secs_f32());
        }
        let bad = bad.into_inner().unwrap();
        assert!(bad.is_empty(), "{} of {total} cases went wrong:\n{}", bad.len(), bad[..bad.len().min(6)].join("\n"));
    }

    /// The sweep's cases where the scanner is gone for good: from the first request of the action,
    /// and from the first message of a stop on.
    #[test]
    fn whatever_the_user_does_a_scanner_that_is_gone_is_reported() {
        sweep(&[ACTS.as_slice(), &QUITS].concat(), &[Fault::Fails], true, 8);
    }

    /// All of it (ten minutes, one after the other): `cargo test --release -p scancraft --bin
    /// scancraft -- --ignored --nocapture --test-threads=1 scanner_tests::the_whole_sweep`.
    #[test]
    #[ignore = "takes minutes; prints the report's table"]
    fn the_whole_sweep_of_quits() {
        sweep(&QUITS, &FAULTS, false, 40);
    }

    #[test]
    #[ignore = "takes minutes; prints the report's table"]
    fn the_whole_sweep() {
        sweep(&ACTS, &FAULTS, false, 40);
    }

    /// Finding 9: with the preview's stop still under way, a logoff found nothing to stop and
    /// Windows ended the program in the middle of it; the same after Disconnect.
    #[test]
    fn a_session_end_waits_for_stops_that_still_run() {
        for disconnect in [false, true] {
            let mut w = Window::new(if disconnect { "logoff-disconnect" } else { "logoff-stop" }, Duration::from_millis(50));
            w.until("the live preview", 30, |w| w.main.app.previewing);
            w.fake.arm(When::Matching("0x483".into()), Fault::Late(Duration::from_millis(700)));
            if disconnect {
                w.main.app.disconnect();
            } else {
                w.main.app.stop_preview();
            }
            w.frame();
            assert!(w.main.session_state().streaming, "a stop runs: Windows' question finds a stream to stop");
            assert!(w.fake.open() > 0, "the stop is still at its first message");
            // What the window procedure does in WM_ENDSESSION.
            assert_eq!(w.main.session_close.stop_scanner(), Some(true));
            assert!(w.fake.open() == 0 && w.fake.got(0, "close_stream_all"), "{}", w.fake.text(0));
            w.fake.disarm();
            w.user_close();
            w.until("the end", 30, |w| w.closed);
            w.assert_all_ended();
        }
    }

    /// Finding 8: Stop during a start lit the scanner up and then switched it off again, twice.
    #[test]
    fn stop_during_a_start_ends_it_without_the_light_and_without_an_error() {
        let mut w = Window::new("stop-start", Duration::from_secs(2));
        w.main.app.no_auto_preview = true;
        w.main.app.stop_preview();
        w.until("the preview's stop", 20, |w| !w.main.app.stops.running());
        w.fake.set_first_frame(Duration::from_secs(5));
        let from = w.fake.now();
        w.main.app.start_scan();
        w.until("the capture's stream", 10, |w| w.fake.got(from, OPEN));
        w.main.app.stop_scan();
        w.until("the stop", 20, |w| w.main.app.capture == Capture::Idle);
        w.frames(Duration::from_millis(200));
        let log = w.fake.text(from);
        assert!(!w.fake.got(from, LIGHT_ON) && w.fake.got(from, LIGHT_OFF), "{log}");
        assert_eq!(w.fake.since(from).iter().filter(|e| e.what.contains("0x483")).count(), 1, "one stop\n{log}");
        assert!(!w.main.app.status.to_lowercase().contains("fail"), "{}", w.main.app.status);
        assert!(!w.lock.exists());
        w.user_close();
        w.main.app.quit_confirmed = true;
        w.until("the end", 30, |w| w.closed);
        w.assert_all_ended();
    }

    // ----- Esc with two floating windows over each other (small faults, point 3) -----------------

    /// Presses a key for one pass, as eframe delivers it.
    fn key(w: &mut Window, key: egui::Key, modifiers: egui::Modifiers) {
        // egui reads the modifiers from ModifiersChanged events, not from the key event, so a
        // shortcut test must deliver them the way a keyboard does.
        if modifiers != egui::Modifiers::NONE {
            w.pending.events.push(egui::Event::ModifiersChanged(modifiers));
        }
        w.pending.events.push(egui::Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers });
        w.frame();
    }

    /// The AI Models dialog opened from the Settings window lies over it: Esc must close the
    /// dialog first, not the Settings window behind it, and the next Esc closes Settings.
    /// egui needs two passes before a newly opened modal is the Esc target (its area enters the
    /// order list on the first show, the top-modal mark follows on the second), so the test gives
    /// it two frames first — a person cannot press Esc within two frames of the click that opened
    /// the dialog.
    #[test]
    fn esc_closes_the_ai_dialog_over_settings_first() {
        let mut w = Window::idle("esc-ai-over-settings");
        w.main.app.open_settings(crate::app_settings::SettingsSection::AiModels);
        w.frame();
        w.main.app.open_ai_models(None);
        w.frame();
        w.frame();
        assert!(w.main.app.settings_window.open && w.main.app.ai_pack_modal, "both windows are open");
        key(&mut w, egui::Key::Escape, egui::Modifiers::NONE);
        assert!(!w.main.app.ai_pack_modal, "Esc closes the dialog on top: {}", w.main.app.status);
        assert!(w.main.app.settings_window.open, "Settings behind it stays open");
        // One frame between the two Esc presses: egui remembers the top modal of the last frame,
        // so the frame the dialog closed in still names it.
        w.frame();
        key(&mut w, egui::Key::Escape, egui::Modifiers::NONE);
        assert!(!w.main.app.settings_window.open, "the next Esc closes Settings");
    }

    /// The dialog alone over the app: Esc closes it, and nothing behind it reacts (no tool is
    /// closed, no card dismissed).
    #[test]
    fn esc_closes_the_ai_dialog_and_nothing_behind_it() {
        let mut w = Window::idle("esc-ai-alone");
        w.main.app.open_tool(crate::model::Tool::Outliers);
        w.frame();
        w.main.app.open_ai_models(None);
        w.frame();
        key(&mut w, egui::Key::Escape, egui::Modifiers::NONE);
        assert!(!w.main.app.ai_pack_modal, "Esc closes the dialog");
        assert_eq!(w.main.app.tool, Some(crate::model::Tool::Outliers), "the tool behind it is untouched");
    }

    /// The remove question lies over the dialog: Esc answers the question (Cancel), the dialog
    /// and the tool behind it stay.
    #[test]
    fn esc_answers_the_remove_question_over_the_ai_dialog() {
        let mut w = Window::idle("esc-ai-remove");
        w.main.app.open_tool(crate::model::Tool::Outliers);
        w.main.app.open_ai_models(None);
        w.frame();
        w.main.app.ai_object.scan.ask_remove = true;
        w.frame();
        key(&mut w, egui::Key::Escape, egui::Modifiers::NONE);
        assert!(!w.main.app.ai_object.scan.ask_remove, "Esc answers the question");
        assert!(w.main.app.ai_pack_modal, "the dialog stays open");
        assert_eq!(w.main.app.tool, Some(crate::model::Tool::Outliers), "the tool behind it is untouched");
    }

    /// Ctrl+comma does not open Settings over the AI dialog (the dialog is on top and Esc must
    /// reach it first), and Esc still closes the dialog.
    #[test]
    fn settings_do_not_open_over_the_ai_dialog_and_esc_still_closes_it() {
        // Before: Ctrl+comma opened Settings over the AI dialog and Esc closed Settings
        // behind it. Now the shortcut is refused while the dialog is up.
        let mut w = Window::idle("esc-settings-over-ai");
        w.main.app.open_ai_models(None);
        w.frame();
        key(&mut w, egui::Key::Comma, egui::Modifiers::COMMAND);
        assert!(
            !w.main.app.settings_window.open,
            "Ctrl+comma does not open Settings over the AI dialog"
        );
        assert!(w.main.app.ai_pack_modal, "the dialog stays open");
        key(&mut w, egui::Key::Escape, egui::Modifiers::NONE);
        assert!(!w.main.app.ai_pack_modal, "Esc still closes the dialog");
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
