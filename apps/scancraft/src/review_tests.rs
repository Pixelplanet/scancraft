// Tests of the review findings of 2026-12-25 on the save dialog (the "Review fixes" section of
// docs/reports/2026-12-25-save-dialog.md): saving and quitting. Included into the test module of
// `app.rs`, whose helpers they use. Every test here failed on the reviewed code.

// ---------------------------------------------------------------- finding 1: the bundle's folder

/// (a) A new project, saved from the card as a bundle into a folder that does not exist yet.
#[test]
fn a_new_project_saved_as_a_bundle_into_a_missing_folder() {
    let dir = temp_dir("review-f1a");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let folder = dir.join("new").join("deeper");
    let bundle = folder.join("Bracket.scancraftz");
    app.settings.save_folder = folder.display().to_string();
    app.settings.save_name = "Bracket".to_string();
    app.settings.save_bundle = true;
    app.run_tool(Tool::SaveProject);
    finish_job(&mut app);
    assert!(bundle.is_file(), "the bundle is written into the created folder: {}", app.status);
    assert_eq!(app.project.path.as_deref(), Some(bundle.as_path()), "{}", app.status);
    let _ = std::fs::remove_dir_all(&dir);
}

/// (b) A bundle tab, Save As… into another folder that does not exist yet.
#[test]
fn a_bundle_tab_saved_as_into_a_missing_folder() {
    let dir = temp_dir("review-f1b");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    // First a bundle into a folder that exists, so the tab is a bundle tab.
    let first = dir.join("first");
    std::fs::create_dir_all(&first).unwrap();
    let bundle = first.join("Bracket.scancraftz");
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(bundle.is_file(), "{}", app.status);
    // Save As… into a folder that does not exist yet.
    let folder2 = dir.join("other").join("deep");
    let bundle2 = folder2.join("Bracket.scancraftz");
    app.settings.save_folder = folder2.display().to_string();
    app.settings.save_name = "Bracket".to_string();
    app.settings.save_bundle = true;
    app.run_tool(Tool::SaveProject);
    finish_job(&mut app);
    assert!(bundle2.is_file(), "Save As… writes into the created folder: {}", app.status);
    assert_eq!(app.project.path.as_deref(), Some(bundle2.as_path()), "{}", app.status);
    assert!(bundle.is_file(), "the old bundle stays where it was");
    let _ = std::fs::remove_dir_all(&dir);
}

/// A folder that cannot be created says so in plain words, not with an "os error".
#[test]
fn a_bundle_folder_that_cannot_be_created_says_so_plainly() {
    let dir = temp_dir("review-f1c");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    // A file where the folder would have to be created.
    let blocker = dir.join("blocker");
    std::fs::write(&blocker, b"not a folder").unwrap();
    app.settings.save_folder = blocker.join("sub").display().to_string();
    app.settings.save_name = "Bracket".to_string();
    app.settings.save_bundle = true;
    app.run_tool(Tool::SaveProject);
    finish_job(&mut app);
    assert!(!blocker.join("sub").exists());
    assert!(app.status.contains("could not be created"), "a plain reason naming the folder: {}", app.status);
    assert!(!app.status.contains("os error"), "no cryptic os error: {}", app.status);
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------- finding 5: `saving` only while a job runs

/// A save that never runs (conflict cancelled, refused) or whose job fails leaves no `saving`
/// behind, so the tab's name edit is not blocked forever.
#[test]
fn a_save_that_never_runs_leaves_nothing_saving_behind() {
    let make_app: fn() -> ScanCraftApp = app;
    let dir = temp_dir("review-f5");
    // Another project already sits at the target folder.
    let taken = dir.join("Taken");
    let mut maker = make_app();
    add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
    maker.save_project(taken.clone());
    finish_job(&mut maker);
    release(&mut maker);

    let mut app = make_app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    // (a) The conflict question, cancelled: no save runs, so nothing may say one does.
    app.save_project(taken.clone());
    assert!(app.save_conflict.is_some(), "the question about the other project: {}", app.status);
    app.cancel_save_conflict();
    assert!(!app.save_running(), "after the cancel no save runs: {}", app.status);
    assert!(app.tab_rename_blocked().is_none(), "the tab can be renamed: {:?}", app.tab_rename_blocked());
    // (b) A refused save (into the working-folder root).
    let root = dir.join("work");
    app.prefs.work_root = Some(root.clone());
    app.save_project(root.join("Proj"));
    assert!(app.status.contains("unpacked"), "refused: {}", app.status);
    assert!(!app.save_running(), "after the refusal no save runs: {}", app.status);
    // (c) A save whose job fails.
    let blocker = dir.join("blocker");
    std::fs::write(&blocker, b"not a folder").unwrap();
    app.settings.save_folder = blocker.join("sub").display().to_string();
    app.settings.save_name = "Bracket".to_string();
    app.settings.save_bundle = true;
    app.run_tool(Tool::SaveProject);
    finish_job(&mut app);
    assert!(app.status.contains("Could not save"), "{}", app.status);
    assert!(!app.save_running(), "after the failed job no save runs: {}", app.status);
    assert!(app.tab_rename_blocked().is_none(), "the tab can be renamed: {:?}", app.tab_rename_blocked());
    assert!(app.begin_tab_rename(), "the tab edit starts");
    let _ = std::fs::remove_dir_all(&dir);
}

/// A panicking job ends as a failure like any other, not as a wedged app (a wedged save would
/// hold `saving` forever).
#[test]
fn a_panicking_job_ends_as_a_failure_instead_of_wedging_the_app() {
    let mut app = app();
    app.spawn_job("Boom", || -> JobResult { panic!("the job panicked") });
    let t0 = std::time::Instant::now();
    while app.busy.is_some() && t0.elapsed() < Duration::from_secs(10) {
        app.poll_jobs();
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(app.busy.is_none(), "a panicking job wedged the app");
    assert!(app.status.contains("panicked"), "the failure says what happened: {}", app.status);
}

// ---------------------------------------------------------------- finding 8: the card's mark on the prefs

/// A card save that is cancelled at the conflict question (or its card closed) leaves no mark:
/// a later direct Save must not overwrite the folder and form the card keeps for new projects.
#[test]
fn a_cancelled_card_save_leaves_no_mark_on_the_next_direct_save() {
    let make_app: fn() -> ScanCraftApp = app;
    let dir = temp_dir("review-f8");
    let preferred = dir.join("Preferred");
    let old = dir.join("OldArchive").join("OldPart");
    let taken = preferred.join("Taken");
    // Two projects on disk: the one to work on, and one sitting at the card's target. Each is
    // made by its own app (pass ids are unique within one project; reusing the app would add a
    // second pass with id 1, which no save can write).
    let mut maker = make_app();
    add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
    maker.save_project(old.clone());
    finish_job(&mut maker);
    release(&mut maker);
    let mut maker = make_app();
    add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
    maker.save_project(taken.clone());
    finish_job(&mut maker);
    assert!(maker.status.starts_with("Saved"), "the second project is on disk: {}", maker.status);
    release(&mut maker);

    let mut app = make_app();
    app.prefs.last_save_folder = Some(preferred.clone());
    app.prefs.last_save_bundle = Some(true);
    app.open_project(old.clone());
    finish_job(&mut app);
    assert_eq!(app.project.path.as_deref(), Some(old.as_path()), "{}", app.status);
    add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
    // Save As… (the card) onto the occupied target, then Cancel in the conflict question.
    app.open_tool(Tool::SaveProject);
    app.settings.save_folder = preferred.display().to_string();
    app.settings.save_name = "Taken".to_string();
    app.settings.save_bundle = false;
    app.run_tool(Tool::SaveProject);
    assert!(app.save_conflict.is_some(), "the question about the other project: {}", app.status);
    app.cancel_save_conflict();
    app.close_tool();
    // A later direct Save on the open project.
    let path = app.project.path.clone().unwrap();
    app.save_project(path);
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "{}", app.status);
    assert_eq!(app.prefs.last_save_folder.as_deref(), Some(preferred.as_path()), "the direct save must not take over the card's mark: {}", app.status);
    assert_eq!(app.prefs.last_save_bundle, Some(true), "the form is kept too: {}", app.status);
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------- finding 2: a waiting Save All

/// The finding's case: Save All waits on the Save card, a project is opened meanwhile, and a
/// later save of that project must not finish the abandoned quit and lose the unsaved tab.
#[test]
fn a_save_all_waiting_on_the_card_ends_when_a_project_is_opened() {
    let make_app: fn() -> ScanCraftApp = app;
    let dir = temp_dir("review-f2a");
    let d1 = dir.join("one");
    let d2 = dir.join("two");
    let d3 = dir.join("three");
    let mut app = make_app();
    app.prefs.last_save_folder = Some(d2.clone());
    // Tab 0: dirty, never saved, no name. Tab 1: dirty, saved at d1/B.
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.save_project(d1.join("B"));
    finish_job(&mut app);
    add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
    app.switch_tab(0);
    // Quit → Save All: the card opens for tab 0, tab 1 waits in the queue.
    app.save_all_then_quit();
    assert_eq!(app.tool, Some(Tool::SaveProject), "{}", app.status);
    assert!(app.save_all_queue.is_some(), "tab 1 waits in the queue");
    // While the card waits, another project C is opened (a drop or a double-click).
    let mut maker = make_app();
    add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
    maker.save_project(d3.join("C"));
    finish_job(&mut maker);
    release(&mut maker);
    app.request_open(crate::storage::OpenRequest::Path(d3.join("C")));
    finish_job(&mut app);
    app.poll_jobs();
    assert_eq!(app.tabs.len(), 3, "C opened in its own tab: {}", app.status);
    // The user edits C and saves it.
    add_fixed_pass(&mut app, 9, table_and_block(), Transform::default());
    let path = app.project.path.clone().unwrap();
    app.save_project(path);
    finish_job(&mut app);
    app.poll_jobs();
    // The window must not close by itself; the waiting Save All ended when C was opened.
    assert!(!app.close_window && !app.quit_confirmed, "no quit from a stale Save All: {}", app.status);
    assert!(app.save_all_queue.is_none(), "the waiting Save All ended");
    assert!(app.tab_labels()[0].dirty && app.tab_labels()[0].path.is_none(), "tab 0 keeps its unsaved work");
    assert!(app.tab_labels()[1].dirty, "tab 1 stays as it was");
    let _ = std::fs::remove_dir_all(&dir);
}

/// A waiting Save All also ends (silently) when the user switches or adds a tab.
#[test]
fn a_waiting_save_all_ends_when_the_user_switches_or_adds_a_tab() {
    let make_app: fn() -> ScanCraftApp = app;
    let dir = temp_dir("review-f2b");
    // Switching tabs.
    let mut app = make_app();
    app.prefs.last_save_folder = Some(dir.join("default"));
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.switch_tab(0);
    app.save_all_then_quit();
    assert_eq!(app.tool, Some(Tool::SaveProject), "{}", app.status);
    assert!(app.save_all_queue.is_some());
    app.switch_tab(1);
    assert!(app.save_all_queue.is_none(), "the switch ends the waiting Save All");
    assert!(!app.close_window && !app.quit_confirmed, "no quit: {}", app.status);
    // Adding a tab.
    let mut app = make_app();
    app.prefs.last_save_folder = Some(dir.join("default"));
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.switch_tab(0);
    app.save_all_then_quit();
    assert_eq!(app.tool, Some(Tool::SaveProject), "{}", app.status);
    assert!(app.save_all_queue.is_some());
    app.new_tab();
    assert!(app.save_all_queue.is_none(), "the new tab ends the waiting Save All");
    assert!(!app.close_window && !app.quit_confirmed, "no quit: {}", app.status);
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------- finding 9: nothing to save

/// Quit's Save All skips a project that has nothing left to save (all scans undone, only the
/// staged recordings make it dirty), saves the rest, and asks again about that one.
#[test]
fn save_all_on_quit_skips_a_project_with_nothing_left_to_save() {
    let dir = temp_dir("review-f9");
    let mut app = recording_app(&dir);
    app.prefs.last_save_folder = Some(dir.join("default"));
    // Tab 0: a captured pass with its raw recording, then the pass undone.
    let id = capture_pass(&mut app, ScanConfig::default(), 3);
    recorded(&app, id);
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert!(app.passes.is_empty() && app.dirty() && app.emptied(), "tab 0 is emptied but dirty: {}", app.status);
    assert_eq!(app.close_question().1, None, "the close question offers no Save for it");
    // Tab 1: RealWork, an unsaved scan with a name.
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.rename_project("RealWork").unwrap();
    app.switch_tab(0);
    // The quit question names what Save All cannot save and offers Save All for the rest.
    let (message, save_all) = app.quit_question();
    assert_eq!(save_all, Some("Save All"), "{message}");
    assert!(message.contains("no scans left"), "names the emptied project: {message}");
    // Save All saves RealWork, then asks again about the emptied project instead of quitting.
    app.save_all_then_quit();
    for _ in 0..6 {
        finish_job(&mut app);
        app.poll_jobs();
    }
    assert!(scancraft_io::project::is_project(&dir.join("default").join("RealWork")), "RealWork is saved: {}", app.status);
    assert!(!app.close_window && !app.quit_confirmed, "no quit while the emptied project is unsaved: {}", app.status);
    assert!(app.save_all_queue.is_none());
    assert_eq!(app.close_prompt, Some(ClosePrompt::Quit), "asks again about what is left: {}", app.status);
    let (message, save_all) = app.quit_question();
    assert_eq!(save_all, None, "nothing left that Save All could save: {message}");
    assert!(message.contains("no scans left"), "{message}");
    assert!(app.tab_labels()[0].dirty, "the emptied project keeps its recordings");
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------- the whole way

/// Two named projects and one unnamed: Quit, Save All, the name typed, Save — the window closes
/// with all three on disk.
#[test]
fn quit_save_all_with_two_named_and_one_unnamed_project() {
    let dir = temp_dir("review-whole");
    let default = dir.join("default");
    let mut app = app();
    app.prefs.last_save_folder = Some(default.clone());
    // Tab 0: saved once at dir/A, changed since. Tab 1: named, never saved. Tab 2: unnamed.
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.save_project(dir.join("A"));
    finish_job(&mut app);
    add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.rename_project("Beta").unwrap();
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.switch_tab(0);
    app.save_all_then_quit();
    for _ in 0..8 {
        finish_job(&mut app);
        app.poll_jobs();
        if app.tool == Some(Tool::SaveProject) {
            break;
        }
    }
    assert_eq!(app.tool, Some(Tool::SaveProject), "the card asks for the unnamed project: {}", app.status);
    assert!(scancraft_io::project::is_project(&dir.join("A")), "A saved at its place: {}", app.status);
    assert!(scancraft_io::project::is_project(&default.join("Beta")), "Beta saved to the default place: {}", app.status);
    assert!(!app.close_window, "nothing quits before the unnamed project is saved");
    // The name typed in the card, then Save: the window closes, all three on disk.
    app.settings.save_folder = default.display().to_string();
    app.settings.save_name = "Gamma".to_string();
    app.settings.save_bundle = false;
    app.run_tool(Tool::SaveProject);
    for _ in 0..8 {
        finish_job(&mut app);
        app.poll_jobs();
    }
    assert!(scancraft_io::project::is_project(&default.join("Gamma")), "Gamma saved: {}", app.status);
    assert!(app.close_window && app.quit_confirmed, "the window closes once all three are saved: {}", app.status);
    assert!(!app.any_dirty());
    let _ = std::fs::remove_dir_all(&dir);
}

/// The same with Cancel in the card: nothing is lost, and nothing closes later by itself.
#[test]
fn quit_save_all_cancelled_in_the_card_loses_nothing_and_quits_nothing_later() {
    let dir = temp_dir("review-whole-cancel");
    let default = dir.join("default");
    let mut app = app();
    app.prefs.last_save_folder = Some(default.clone());
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.save_project(dir.join("A"));
    finish_job(&mut app);
    add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.rename_project("Beta").unwrap();
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.switch_tab(0);
    app.save_all_then_quit();
    for _ in 0..8 {
        finish_job(&mut app);
        app.poll_jobs();
        if app.tool == Some(Tool::SaveProject) {
            break;
        }
    }
    assert_eq!(app.tool, Some(Tool::SaveProject), "{}", app.status);
    // Cancel in the card.
    app.close_tool();
    assert!(!app.close_window && !app.quit_confirmed && app.save_all_queue.is_none(), "the quit is stopped: {}", app.status);
    assert!(app.tab_labels().iter().any(|t| t.dirty && t.path.is_none()), "the unnamed project is still unsaved");
    // A later save of another tab must not finish the abandoned quit.
    app.switch_tab(0);
    add_fixed_pass(&mut app, 3, table_and_block(), Transform::default());
    let path = app.project.path.clone().unwrap();
    app.save_project(path);
    for _ in 0..4 {
        finish_job(&mut app);
        app.poll_jobs();
    }
    assert!(!app.close_window && !app.quit_confirmed, "nothing closes later by itself: {}", app.status);
    assert_eq!(app.tabs.len(), 3, "no tab was lost");
    assert!(app.tab_labels()[2].dirty, "the unnamed project keeps its scan");
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------- the second check (2026-12-25)

/// A name typed in the tab and then a click on Save, without Enter: the button is drawn before
/// the tabs, so the save ran under the old name and the typed one was lost.
#[test]
fn a_click_on_save_takes_the_name_being_typed_in_the_tab() {
    let dir = temp_dir("review2-click");
    let mut app = app();
    app.prefs.last_save_folder = Some(dir.clone());
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.rename_project("Old").unwrap();
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let bar = crate::ui_shell::app_bar;
    // Undo, Redo, History, New, Open, Save (see `app_bar`).
    let save = egui::pos2(304.0, 20.0);
    let button = |pressed| egui::Event::PointerButton { pos: save, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    assert!(app.begin_tab_rename());
    key_frame(&ctx, &mut app, vec![], bar);
    key_frame(&ctx, &mut app, vec![], bar);
    key_frame(&ctx, &mut app, vec![typed("Bracket")], bar);
    key_frame(&ctx, &mut app, vec![egui::Event::PointerMoved(save)], bar);
    key_frame(&ctx, &mut app, vec![button(true)], bar);
    key_frame(&ctx, &mut app, vec![button(false)], bar);
    assert!(app.busy.is_some(), "the click was on Save: {}", app.status);
    key_frame(&ctx, &mut app, vec![], bar);
    finish_job(&mut app);
    assert_eq!(app.project.path.as_deref(), Some(dir.join("Bracket").as_path()), "{}", app.status);
    assert_eq!(app.project.name, "Bracket");
    assert!(!dir.join("Old").exists());
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// A question that opens over the tab's name edit without a click elsewhere (the window's close
/// button, a conflict a job found) must not take the typed name: egui surrenders the field's
/// focus while the question's modal layer blocks the tab strip, and the lost focus read as a
/// click elsewhere. The edit waits with its text, Esc closes only the question, once it is closed
/// the user goes on typing, and a tab that goes away through the question ends the edit without
/// the name.
#[test]
fn a_question_over_the_tab_edit_waits_and_the_typing_goes_on() {
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    // The window's pass draws the questions first and the app bar with the tabs after them.
    let draw = |app: &mut ScanCraftApp, ui: &mut egui::Ui| {
        crate::ui_shell::close_prompt(app, ui.ctx());
        crate::ui_shell::app_bar(app, ui);
    };
    assert!(app.begin_tab_rename());
    key_frame(&ctx, &mut app, vec![], draw);
    key_frame(&ctx, &mut app, vec![], draw);
    key_frame(&ctx, &mut app, vec![typed("Bracket")], draw);
    // The close question opens with no click anywhere.
    app.request_close_tab(0);
    assert!(app.close_prompt.is_some());
    key_frame(&ctx, &mut app, vec![], draw);
    key_frame(&ctx, &mut app, vec![], draw);
    key_frame(&ctx, &mut app, vec![], draw);
    assert_eq!(app.tab_rename.as_ref().map(|e| e.name.as_str()), Some("Bracket"), "the edit keeps its text: {}", app.status);
    assert_eq!((app.project.name.as_str(), app.project.named), ("Untitled project", false), "the question did not take the name: {}", app.status);
    // Esc closes the question only; the edit is still there afterwards.
    key_frame(&ctx, &mut app, vec![press(egui::Key::Escape)], draw);
    assert!(app.close_prompt.is_none(), "Esc closed the question");
    assert_eq!(app.tab_rename.as_ref().map(|e| e.name.as_str()), Some("Bracket"), "Esc did not end the edit");
    assert_eq!(app.project.name, "Untitled project", "Esc took no name either");
    // Once the question is closed the field takes the keyboard back and the typing goes on.
    key_frame(&ctx, &mut app, vec![], draw);
    key_frame(&ctx, &mut app, vec![], draw);
    key_frame(&ctx, &mut app, vec![typed(" v2")], draw);
    assert_eq!(app.tab_rename.as_ref().map(|e| e.name.as_str()), Some("Bracket v2"), "typing goes on where it stopped: {}", app.status);
    key_frame(&ctx, &mut app, vec![press(egui::Key::Enter)], draw);
    assert_eq!((app.project.name.as_str(), app.project.named), ("Bracket v2", true), "Enter takes the name: {}", app.status);
    assert!(app.tab_rename.is_none());
    // A tab that goes away through the question ends the edit without taking the name.
    assert!(app.begin_tab_rename());
    key_frame(&ctx, &mut app, vec![], draw);
    key_frame(&ctx, &mut app, vec![], draw);
    key_frame(&ctx, &mut app, vec![typed("Gone")], draw);
    app.request_close_tab(0);
    key_frame(&ctx, &mut app, vec![], draw);
    key_frame(&ctx, &mut app, vec![], draw);
    assert_eq!(app.project.name, "Bracket v2", "the open question did not take the name either: {}", app.status);
    app.close_active_tab(); // the question's Discard Changes
    assert!(app.tab_rename.is_none(), "the edit ends with the tab");
    assert_ne!(app.project.name, "Gone", "the discarded name went nowhere");
    release(&mut app);
}

/// The same through the methods: a name that is not allowed saves nothing and keeps its reason;
/// Save As… opens the card, which asks for the name itself.
#[test]
fn save_with_a_refused_name_in_the_tab_saves_nothing() {
    let dir = temp_dir("review2-refused");
    let mut app = app();
    app.prefs.last_save_folder = Some(dir.clone());
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.rename_project("Old").unwrap();
    assert!(app.begin_tab_rename());
    app.tab_rename.as_mut().unwrap().name = "CON".into();
    app.save_button();
    assert!(app.busy.is_none(), "nothing is saved: {}", app.status);
    assert!(app.tab_rename.as_ref().is_some_and(|e| e.reason.is_some()), "the field says why");
    app.open_tool(Tool::SaveProject);
    assert!(app.tab_rename.is_none() && app.tool == Some(Tool::SaveProject));
    assert_eq!(app.settings.save_name, "Old");
    app.close_tool();
    assert!(app.begin_tab_rename());
    app.tab_rename.as_mut().unwrap().name = "Bracket".into();
    app.open_tool(Tool::SaveProject);
    assert_eq!(app.settings.save_name, "Bracket", "the card shows the typed name");
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// Three saved projects with changes, Save All on quit, and the second one was changed by someone
/// else: Save Anyway carries on with the third and quits; Cancel saves no more and does not quit.
#[test]
fn save_all_carries_on_after_the_conflict_question() {
    for anyway in [true, false] {
        let dir = temp_dir(if anyway { "review2-anyway" } else { "review2-cancel" });
        let paths = [dir.join("A"), dir.join("B"), dir.join("C")];
        let mut app = app();
        for (i, p) in paths.iter().enumerate() {
            if i > 0 {
                app.new_tab();
            }
            add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
            app.save_project(p.clone());
            finish_job(&mut app);
            add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
            assert!(app.dirty(), "{}", app.status);
        }
        // Someone else saves B: its file is not the one opened here any more.
        let file = std::fs::read_dir(&paths[1]).unwrap().filter_map(|e| e.ok()).map(|e| e.path()).find(|p| p.extension().is_some_and(|x| x == "scancraft")).expect("B's project file");
        let text = std::fs::read_to_string(&file).unwrap();
        std::thread::sleep(std::time::Duration::from_millis(20));
        std::fs::write(&file, format!("{text}\n\n")).unwrap();
        app.close_prompt = Some(ClosePrompt::Quit);
        app.save_all_then_quit();
        for _ in 0..3 {
            if app.save_conflict.is_none() {
                finish_job(&mut app);
                app.poll_jobs();
            }
        }
        assert!(app.save_conflict.is_some(), "the question about B: {}", app.status);
        assert!(!app.close_window && app.tab_labels()[2].dirty, "C waits for the answer");
        if anyway {
            app.save_anyway();
            for _ in 0..3 {
                if app.busy.is_some() {
                    finish_job(&mut app);
                    app.poll_jobs();
                }
            }
            assert_eq!(scancraft_io::project::load_project(&paths[2]).unwrap().0.passes.len(), 2, "C is saved too: {}", app.status);
            assert!(!app.any_dirty() && app.close_window, "then the window closes: {}", app.status);
        } else {
            app.cancel_save_conflict();
            assert!(app.save_all_queue.is_none() && !app.close_window && !app.quit_confirmed);
            assert!(app.tab_labels()[1].dirty && app.tab_labels()[2].dirty, "nothing more is saved");
            // A later save of one tab does not bring the quit back.
            app.save_project(dir.join("B2"));
            finish_job(&mut app);
            app.poll_jobs();
            assert!(!app.close_window && app.tab_labels()[2].dirty, "{}", app.status);
        }
        app.shutdown();
        let _ = std::fs::remove_dir_all(&dir);
    }
}

// ---------------------------------------------------------------- review 2026-12-28, finding 4: a bundle without results

/// Review finding: a bundle saved with the results left out carried the project file verbatim, so
/// opening it warned about the left-out files as unreadable and every later save carried phantom
/// entries for them. Now opening it warns about nothing that was left out on purpose, and saving
/// it again carries no entries for them.
#[test]
fn a_bundle_saved_without_results_opens_without_warnings_and_saves_without_phantom_entries() {
    let dir = temp_dir("review-bundle-no-results");
    let bundle = dir.join("Part.scancraftz");
    let copy_dir = dir.join("PartFolder");
    let mut app = recording_app_motion(&dir, scancraft_driver::mock::MockMotion::default());
    let pts: Vec<scancraft_core::Point3D> = (0..100)
        .map(|i| scancraft_core::Point3D::new([(i % 10) as f32, (i / 10) as f32, 0.0]).with_normal([0.0, 0.0, 1.0]))
        .collect();
    add_fixed_pass(&mut app, 1, pts.clone(), Transform::default());
    let g = app.generation();
    app.merged = Some(crate::model::MergedLayer::new(
        scancraft_core::PointCloud::from_points(pts.clone()),
        g,
        vec![1],
        "1 pass".into(),
    ));
    let mesh = scancraft_core::Mesh::from_geometry(pts, vec![scancraft_core::Triangle { indices: [0, 1, 10] }]);
    let analysis = scancraft_mesh::Mesher::analyze(&mesh);
    app.mesh = Some(crate::model::MeshLayer::new(mesh, analysis, g));

    app.prefs.bundle_contents = scancraft_io::bundle::BundleContents { results: false, ..Default::default() };
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(bundle.is_file(), "{}", app.status);
    app.shutdown();
    drop(app);

    // Opening the bundle warns about nothing that was left out on purpose.
    let mut app = recording_app_motion(&dir, scancraft_driver::mock::MockMotion::default());
    app.open_project(bundle.clone());
    finish_job(&mut app);
    assert!(
        app.project.unread.outputs.is_empty(),
        "no phantom unread outputs: {:?}",
        app.project.unread.outputs
    );
    assert!(!app.status.contains("Could not read"), "{}", app.status);

    // Saving it again (as a folder) carries no entries for them and copies nothing missing.
    app.save_project(copy_dir.clone());
    finish_job(&mut app);
    assert!(!app.status.contains("not copied from"), "{}", app.status);
    let saved_file = scancraft_io::project::read_project_file(&scancraft_io::project::locate(&copy_dir).unwrap().file).unwrap();
    assert!(saved_file.outputs.is_empty(), "no entries carried: {:?}", saved_file.outputs);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}
