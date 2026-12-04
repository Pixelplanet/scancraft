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
mod file_picker;
mod imports;
mod isolation;
mod live_ai;
mod logfile;
mod model;
mod plane_cut;
mod removal;
mod project;
mod replay;
mod scan_modes;
mod session_close;
mod single_instance;
mod storage;
mod ui_ai;
mod ui_history;
mod ui_orient;
mod ui_panels;
mod ui_shell;
mod ui_viewport;
mod worker;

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
/// refuses to close it at once with ERROR_FAIL_SHUTDOWN (351, measured 2026-12-03; DX12 only:
/// closed). DX12 and Vulkan cover the GPUs the app supports. `WGPU_BACKEND` still decides when set.
fn window_backends(from_env: Option<wgpu::Backends>) -> wgpu::Backends {
    from_env.unwrap_or(if cfg!(windows) { wgpu::Backends::PRIMARY } else { wgpu::Backends::PRIMARY | wgpu::Backends::GL })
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

fn close_action(dirty: bool, capture: Capture) -> CloseAction {
    if dirty {
        CloseAction::AskToSave
    } else if capture != Capture::Idle {
        CloseAction::StopCapture
    } else {
        CloseAction::Close
    }
}

impl ScanCraft {
    fn shortcuts(&mut self, ctx: &egui::Context) {
        let app = &mut self.app;
        if ctx.egui_wants_keyboard_input() {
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
        if space && app.connection.is_some() {
            match app.capture {
                Capture::Idle => {
                    app.stage = Stage::Scan;
                    app.start_scan();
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
            } else {
                app.close_tool();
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
        self.session_close.set_dirty(self.app.any_dirty());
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
        if let Some(script) = self.script.as_mut().filter(|s| s.active()) {
            script.tick(&mut self.app, &ctx);
        }
        // An installer asked to close the app and was answered "no" because of unsaved work
        // (`session_close`): the normal quit question follows.
        if self.session_close.take_refused() && self.app.close_prompt.is_none() && !self.app.quit_confirmed {
            self.app.close_prompt = Some(app::ClosePrompt::Quit);
        }
        // The Restart Manager told the app to end (`WM_ENDSESSION`, after a query that said yes):
        // the normal quit, which first stops a running capture. If something changed since, the
        // normal question instead.
        if self.session_close.take_end_requested() {
            match session_close::end_action(self.app.any_dirty()) {
                session_close::EndAction::Quit => {
                    log::info!("closing for the Restart Manager: quitting through the normal quit path (capture: {:?})", self.app.capture);
                    self.app.quit_without_saving();
                }
                session_close::EndAction::AskToSave => {
                    log::info!("closing for the Restart Manager: unsaved changes appeared since the query, asking");
                    if self.app.close_prompt.is_none() && !self.app.quit_confirmed {
                        self.app.close_prompt = Some(app::ClosePrompt::Quit);
                    }
                }
            }
        }
        // Quitting with unsaved projects asks first; closing during a capture ends it through the
        // normal stop path, never by dropping the stream.
        if ctx.input(|i| i.viewport().close_requested()) && !self.app.quit_confirmed {
            match close_action(self.app.any_dirty(), self.app.capture) {
                CloseAction::AskToSave => {
                    ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                    self.app.close_prompt = Some(app::ClosePrompt::Quit);
                }
                CloseAction::StopCapture => {
                    ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                    self.app.stop_scan();
                    self.close_when_idle = true;
                }
                CloseAction::Close => {}
            }
        }
        crate::ui_ai::ai_pack_modal(&mut self.app, &ctx);
        ui_shell::recovery_prompt(&mut self.app, &ctx);
        ui_shell::orphan_captures_prompt(&mut self.app, &ctx);
        ui_shell::lock_prompt(&mut self.app, &ctx);
        ui_shell::conflict_prompt(&mut self.app, &ctx);
        ui_shell::close_prompt(&mut self.app, &ctx);
        ui_panels::save_project_modal(&mut self.app, &ctx);
        // Save All on quit has saved everything: close, once a capture (if any) has ended through
        // its normal stop.
        if std::mem::take(&mut self.app.close_window) {
            self.close_when_idle = true;
        }
        if self.close_when_idle {
            if self.app.capture == Capture::Idle {
                self.close_when_idle = false;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            } else if self.app.capture != Capture::Stopping {
                self.app.stop_scan();
            }
        }
        ui_shell::app_bar(&mut self.app, ui);
        ui_shell::status_bar(&mut self.app, ui);
        ui_viewport::central(&mut self.app, ui);
        if self.app.needs_repaint() {
            ctx.request_repaint_after(std::time::Duration::from_millis(16));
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
        std::process::exit(replay::replay_pass_cli(project, *id, cli.all_frames, cli.out.as_deref()));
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
    let mut viewport = egui::ViewportBuilder::default().with_title(ui_shell::window_title()).with_inner_size([1440.0, 900.0]).with_min_inner_size([1100.0, 680.0]);
    if let Some(icon) = window_icon() {
        viewport = viewport.with_icon(Arc::new(icon));
    }
    let mut options = eframe::NativeOptions {
        viewport,
        depth_buffer: 32,
        ..Default::default()
    };
    if let egui_wgpu::WgpuSetup::CreateNew(setup) = &mut options.wgpu_options.wgpu_setup {
        setup.instance_descriptor.backends = window_backends(wgpu::Backends::from_env());
    }
    eframe::run_native(
        "ScanCraft",
        options,
        Box::new(move |cc| {
            scancraft_ui::theme::apply(&cc.egui_ctx);
            if let Some(rs) = cc.wgpu_render_state.as_ref() {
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
            // Answer Windows' close-for-an-installer request (session_close); a clean project
            // closes through the normal quit path, unsaved work asks first.
            let session = session_close::SessionClose::new();
            session_close::install(&cc, session.clone());
            Ok(Box::new(ScanCraft { app, script, handovers, closing, session_close: session, close_when_idle: false }))
        }),
    )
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
        assert_eq!(close_action(true, Capture::Idle), CloseAction::AskToSave, "unsaved work asks, never closes");
        assert_eq!(close_action(true, Capture::Running), CloseAction::AskToSave, "the question wins over stopping");
        assert_eq!(close_action(false, Capture::Running), CloseAction::StopCapture, "a running capture is stopped first");
        assert_eq!(close_action(false, Capture::Starting), CloseAction::StopCapture);
        assert_eq!(close_action(false, Capture::Paused), CloseAction::StopCapture);
        assert_eq!(close_action(false, Capture::Idle), CloseAction::Close);
    }

    #[test]
    fn the_window_never_starts_the_opengl_backend_on_windows_unless_asked() {
        let default = window_backends(None);
        assert!(default.contains(wgpu::Backends::DX12) && default.contains(wgpu::Backends::VULKAN));
        assert_eq!(default.contains(wgpu::Backends::GL), !cfg!(windows), "GL's hidden window blocks the Restart Manager on Windows");
        assert_eq!(window_backends(Some(wgpu::Backends::GL)), wgpu::Backends::GL, "WGPU_BACKEND still decides");
    }
}
