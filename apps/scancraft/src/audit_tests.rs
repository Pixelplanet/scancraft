// Tests of the faults found by the audits of 2026-12-23 (docs/reports/2026-12-23-audit-*.md):
// what a save, an undo or a later step must not lose or mix up. Included into the test module of
// `app.rs`, whose helpers they use. Every test here failed on the audited code.

/// The project of `path` as saved.
fn on_disk(path: &std::path::Path) -> scancraft_io::project::ProjectFile {
    scancraft_io::project::read_project_file(&scancraft_io::project::locate(path).unwrap().file).unwrap()
}

/// A saved project folder with one imported pass, closed again; `raw`: with a raw recording.
fn saved_folder(dir: &std::path::Path, name: &str, notes: &str, raw: Option<&[u8]>) -> std::path::PathBuf {
    let folder = dir.join(name);
    let mut maker = app();
    add_fixed_pass(&mut maker, 1, table_and_block(), Transform::default());
    maker.project.notes = notes.into();
    maker.save_project(folder.clone());
    finish_job(&mut maker);
    assert_eq!(maker.project.path.as_deref(), Some(folder.as_path()), "{}", maker.status);
    release(&mut maker);
    if let Some(bytes) = raw {
        std::fs::create_dir_all(folder.join("pass-1")).unwrap();
        std::fs::write(folder.join("pass-1/raw.bin"), bytes).unwrap();
    }
    folder
}

// ---------------------------------------------------------------- D1: saving over another project

#[test]
fn a_new_project_never_replaces_another_project_folder_without_asking() {
    let dir = temp_dir("over-folder");
    let folder = saved_folder(&dir, "Part", "Monday's part", Some(b"monday"));
    // Tuesday: a new project, scanned with a raw recording, saved into the same folder.
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.project.notes = "Tuesday's part".into();
    let staging = dir.join("staging");
    std::fs::create_dir_all(staging.join("pass-1")).unwrap();
    std::fs::write(staging.join("pass-1/raw.bin"), b"tuesday's stream").unwrap();
    app.project.staging = Some(staging.clone());
    app.save_project(folder.clone());
    finish_job(&mut app);
    assert_eq!(on_disk(&folder).notes, "Monday's part", "the other project was replaced: {}", app.status);
    let asked = app.save_conflict.clone().expect("the question about the other project");
    assert!(asked.message.contains("another project"), "{}", asked.message);
    assert!(app.project.path.is_none() && app.dirty(), "nothing is saved before the answer");

    // Cancel keeps everything; Save As… proposes a free name.
    app.cancel_save_conflict();
    assert!(app.dirty() && staging.join("pass-1/raw.bin").exists());
    app.save_project(folder.clone());
    app.save_conflict_as();
    assert_eq!(std::path::PathBuf::from(&app.settings.project_path), dir.join("Part (2)"));

    // Save Anyway saves this one there, with its recording, and keeps the other beside it.
    app.save_project(folder.clone());
    app.save_anyway();
    finish_job(&mut app);
    assert_eq!(app.project.path.as_deref(), Some(folder.as_path()), "{}", app.status);
    assert!(!app.dirty() && app.project.staging.is_none(), "{}", app.status);
    assert_eq!(on_disk(&folder).notes, "Tuesday's part");
    assert_eq!(std::fs::read(folder.join("pass-1/raw.bin")).unwrap(), b"tuesday's stream");
    let aside = dir.join("Part (2)");
    assert_eq!(on_disk(&aside).notes, "Monday's part", "the other project is kept");
    assert_eq!(std::fs::read(aside.join("pass-1/raw.bin")).unwrap(), b"monday");
    assert!(app.status.contains("Part (2)"), "it says where: {}", app.status);
    // Its own place now: the next save asks nothing.
    app.save_project(folder.clone());
    finish_job(&mut app);
    assert!(app.save_conflict.is_none() && app.status.starts_with("Saved"), "{}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_new_project_never_replaces_another_bundle_without_asking() {
    let dir = temp_dir("over-bundle");
    let folder = saved_folder(&dir, "Part", "Monday's part", None);
    let bundle = dir.join("Part.scancraftz");
    scancraft_io::bundle::write_bundle(&folder, &bundle, &Default::default()).unwrap();
    let notes = || scancraft_io::bundle::Bundle::open(&bundle).unwrap().read_project().unwrap().notes;
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.project.notes = "Tuesday's part".into();
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert_eq!(notes(), "Monday's part", "the other bundle was replaced: {}", app.status);
    assert!(app.save_conflict.is_some() && app.dirty());
    app.save_anyway();
    finish_job(&mut app);
    assert_eq!(notes(), "Tuesday's part", "{}", app.status);

    // Also a bundle tab saved over another bundle.
    let other = dir.join("Other.scancraftz");
    scancraft_io::bundle::write_bundle(&folder, &other, &Default::default()).unwrap();
    app.save_project(other.clone());
    finish_job(&mut app);
    let now = scancraft_io::bundle::Bundle::open(&other).unwrap().read_project().unwrap().notes;
    assert_eq!(now, "Monday's part", "{}", app.status);
    assert!(app.save_conflict.is_some());
    app.cancel_save_conflict();
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------------- D2: Save As… in the close and quit question

/// An unsaved project with one pass and a raw recording in its staging folder.
fn unsaved_with_recording(dir: &std::path::Path) -> ScanCraftApp {
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let staging = dir.join("work/captures/1-1");
    std::fs::create_dir_all(staging.join("pass-1")).unwrap();
    std::fs::write(staging.join("pass-1/raw.bin"), b"the only recording").unwrap();
    app.project.staging = Some(staging);
    app
}

/// Whether the bundle holds pass 1's raw recording.
fn bundle_has_raw(bundle: &std::path::Path) -> bool {
    scancraft_io::bundle::Bundle::open(bundle).unwrap().entries().iter().any(|e| e.name == "pass-1/raw.bin")
}

/// Answers the Save As… file dialog of a close or quit question.
fn answer_save_as(app: &mut ScanCraftApp, path: &std::path::Path) {
    assert!(app.awaiting_save_as, "{}", app.status);
    app.picker = crate::file_picker::FilePicker::answered(crate::file_picker::PickPurpose::SaveProjectAs, vec![path.to_path_buf()]);
    app.poll_picker();
}

#[test]
fn save_as_in_the_close_question_keeps_the_raw_recordings() {
    let dir = temp_dir("close-save-as");
    let bundle = dir.join("Part.scancraftz");
    let mut app = unsaved_with_recording(&dir);
    app.request_close_tab(0);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Tab));
    app.save_then_close();
    answer_save_as(&mut app, &bundle);
    finish_job(&mut app);
    assert!(app.passes.is_empty(), "the tab closed: {}", app.status);
    assert!(bundle_has_raw(&bundle), "the raw recording is gone after a successful save");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn save_all_in_the_quit_question_keeps_the_raw_recordings() {
    let dir = temp_dir("quit-save-as");
    let bundle = dir.join("Part.scancraftz");
    let mut app = unsaved_with_recording(&dir);
    app.close_prompt = Some(ClosePrompt::Quit);
    app.save_all_then_quit();
    answer_save_as(&mut app, &bundle);
    finish_job(&mut app);
    assert!(app.close_window, "{}", app.status);
    app.shutdown();
    assert!(bundle_has_raw(&bundle), "the raw recording is gone after a successful save");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_bundle_tab_asks_before_closing_deletes_recordings_the_bundle_left_out() {
    let dir = temp_dir("bundle-left-out");
    let bundle = dir.join("Part.scancraftz");
    let mut app = unsaved_with_recording(&dir);
    // The Save card with its default contents: the recording stays in the working folder only.
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(app.status.contains("left out"), "{}", app.status);
    assert!(!bundle_has_raw(&bundle));
    app.request_close_tab(0);
    assert_eq!(app.close_prompt, Some(ClosePrompt::Tab), "the tab closed and deleted the only recording");
    // Save in the question puts it into the bundle and closes.
    app.save_then_close();
    finish_job(&mut app);
    assert!(app.passes.is_empty() && bundle_has_raw(&bundle), "{}", app.status);
    let _ = std::fs::remove_dir_all(&dir);
}
