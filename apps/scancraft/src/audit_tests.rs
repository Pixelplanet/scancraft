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

// -------------------------------- D3 and D6: a save that is cut off, files that cannot be read

/// Keyframes of a captured pass (two views of a 30 x 30 mm plane at `z`).
fn stored_keyframes(z: f32) -> Vec<scancraft_slam::KeyframeData> {
    (0..2u64)
        .map(|id| scancraft_slam::KeyframeData {
            id,
            pose: Transform::default(),
            rmse_mm: 0.2,
            visibility_conflict: 0.0,
            new_points: 900,
            discarded: false,
            keyframe: true,
            imu: None,
            centroid: Vec3::new(15.0, 15.0, z),
            points: (0..900).map(|i| ([(i % 30) as f32, (i / 30) as f32, z], [0, 0, 127])).collect(),
            view: None,
            registration: vec![([1.0, 2.0, z], [0, 0, 127])],
            coarse_voxels: Some(8),
        })
        .collect()
}

/// Picture `k` of version `v`: its content and its place both say which version.
fn picture(v: u32, k: u64) -> scancraft_color::RgbKeyframe {
    let camera = Arc::new(scancraft_core::ColorCamera {
        width: 8,
        height: 8,
        intrinsics: scancraft_core::PinholeIntrinsics { fx: 8.0, fy: 8.0, cx: 4.0, cy: 4.0 },
        distortion: [0.0; 5],
        rotation: glam::Mat3::IDENTITY,
        translation: Vec3::ZERO,
    });
    let image = scancraft_core::RgbImage { width: 8, height: 8, channels: 3, data: vec![(40 * v as u64 + 9 * k) as u8; 8 * 8 * 3] };
    let frame = scancraft_core::ColorFrame { image, jpeg: None, timestamp_ms: k, camera: Some(camera.clone()) };
    scancraft_color::RgbKeyframe::new(k, &frame, camera, Transform::from_translation(Vec3::new(v as f32, 0.0, 0.0)), 40.0, k).unwrap()
}

/// A project with every kind of file a save writes; `v` changes the content of each of them.
/// Version 2 has more pictures, version 3 none of the optional parts.
fn rich_project(v: u32) -> project::StoredProject {
    let cloud = |z: f32, n: usize| PointCloud::from_points((0..n).map(|i| Point3D::new([(i % 40) as f32, (i / 40) as f32, z]).with_normal([0.0, 0.6, 0.8])).collect());
    let full = v < 3;
    let marker = |x: f32| project::PassMarker { centre: Vec3::new(x, v as f32, 0.0), normal: None, radius_mm: Some(3.0), matched: false };
    let mut captured = PassMeta::new(ScanConfig::default(), None, project::PassStart::Moved);
    captured.alignment = AlignState::Reference;
    captured.raw_recording = Some("pass-1/raw.bin".into());
    if full {
        let map = scancraft_markers::MarkerMap::default();
        captured.marker_map = Some(Arc::new(scancraft_markers::StoredMarkerMap::new(format!("Map {v}"), scancraft_markers::MapOrigin::Captured { frames: 9, rms_before_mm: 0.1, rms_after_mm: 0.1, pruned: 0 }, map)));
    }
    let mut log = crate::capture::CaptureLog::default();
    log.record.settings = serde_json::json!({ "version": v });
    log.calibration = vec![("camparam.yaml".into(), format!("calibration {v}").into_bytes())];
    captured.capture = Some(Arc::new(std::sync::Mutex::new(log)));
    let mut imported = PassMeta::imported("part.ply".into());
    imported.transform = Transform::from_translation(Vec3::new(v as f32, 0.0, 0.0));
    imported.alignment = AlignState::aligned(AlignMethod::Auto, None);
    let mesh = Mesh::from_geometry(cloud(v as f32, 30).points, vec![scancraft_core::Triangle { indices: [0, 1, v] }]);
    project::StoredProject {
        name: "Part".into(),
        reference: Some(1),
        next_pass_id: 3,
        passes: vec![
            project::StoredPass {
                id: 1,
                name: format!("Captured {v}"),
                frames: 10 + v as u64,
                visible: true,
                meta: captured,
                keyframes: stored_keyframes(v as f32),
                surface: None,
                edit: None,
                rgb_keyframes: if full { (0..v as u64 + 1).map(|k| picture(v, k)).collect() } else { Vec::new() },
                mask: full.then(|| Arc::new(isolation::ObjectMask::everything(v as u64, 100))),
                markers: if full { vec![marker(1.0), marker(2.0)] } else { Vec::new() },
            },
            project::StoredPass {
                id: 2,
                name: format!("Cleaned {v}"),
                frames: 0,
                visible: true,
                meta: imported,
                keyframes: Vec::new(),
                surface: Some(Arc::new(cloud(v as f32, 500))),
                edit: full.then(|| Arc::new(cloud(v as f32, 200 + v as usize))),
                rgb_keyframes: Vec::new(),
                mask: None,
                markers: Vec::new(),
            },
        ],
        merged: full.then(|| (cloud(v as f32, 300), vec![1, 2])),
        merged_table_cut: None,
        cleaned: None,
        mesh: full.then_some(mesh),
        settings: serde_json::json!({}),
        notes: format!("version {v}"),
    }
}

/// Every file below `dir` with its content.
fn tree(dir: &std::path::Path) -> std::collections::BTreeMap<String, Vec<u8>> {
    fn walk(root: &std::path::Path, dir: &std::path::Path, out: &mut std::collections::BTreeMap<String, Vec<u8>>) {
        for e in std::fs::read_dir(dir).unwrap().flatten() {
            if e.path().is_dir() {
                walk(root, &e.path(), out);
            } else {
                let name = e.path().strip_prefix(root).unwrap().to_string_lossy().replace('\\', "/");
                out.insert(name, std::fs::read(e.path()).unwrap());
            }
        }
    }
    let mut out = Default::default();
    walk(dir, dir, &mut out);
    out
}

/// Puts `dir` back to exactly `files`.
fn put_tree(dir: &std::path::Path, files: &std::collections::BTreeMap<String, Vec<u8>>) {
    let _ = std::fs::remove_dir_all(dir);
    for (name, bytes) in files {
        let path = dir.join(name);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(path, bytes).unwrap();
    }
}

#[test]
fn a_save_that_fails_at_any_byte_leaves_the_project_as_it_was() {
    use scancraft_io::fsutil::fail_writes_after;
    let dir = temp_dir("cut-save");
    let folder = dir.join("Part");
    project::save(&folder, &rich_project(1)).unwrap();
    std::fs::write(folder.join("pass-1/raw.bin"), b"the recording").unwrap();
    let old = tree(&folder);
    for (version, parts) in [(2, true), (3, false)] {
        // Once with room: which files the save writes, and how big each is.
        fail_writes_after(Some(u64::MAX));
        project::save(&folder, &rich_project(version)).unwrap();
        let files = fail_writes_after(None);
        let new = tree(&folder);
        assert!(files.len() > if parts { 12 } else { 5 }, "{files:?}");
        assert_eq!(new.contains_key("pass-2/cleaned.ply"), parts);
        let mut start = 0;
        for (path, size) in &files {
            // In each file: before its first byte, in the middle, one byte short.
            for at in [start, start + size / 2, (start + size).saturating_sub(1)] {
                put_tree(&folder, &old);
                fail_writes_after(Some(at));
                let saved = project::save(&folder, &rich_project(version));
                fail_writes_after(None);
                assert!(saved.is_err(), "{} at {at}", path.display());
                assert!(tree(&folder) == old, "a save cut in {} changed the project", path.display());
            }
            start += size;
        }
        let (back, unread) = project::load_readable(&folder).unwrap();
        assert!(unread.is_empty() && back.passes.len() == 2 && back.notes == "version 1", "{unread:?}");

        // The app or the computer stops while the finished files are put in place, one after the
        // other in this order (the project file last): the project opens at every point, whole.
        put_tree(&folder, &old);
        for (path, _) in &files {
            let rel = path.strip_prefix(&folder).unwrap().to_string_lossy().replace('\\', "/");
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, &new[&rel]).unwrap();
            let (now, unread) = project::load_readable(&folder).unwrap();
            assert!(unread.is_empty(), "after {rel}: {unread:?}");
            assert_eq!((now.passes.len(), now.passes[0].keyframes.len(), now.passes[1].surface.as_ref().unwrap().len()), (2, 2, 500), "after {rel}");
            // Never an old picture under a new place or the other way round.
            for kf in &now.passes[0].rgb_keyframes {
                let of = kf.sensor_pose.translation.x as u32;
                assert_eq!(kf.jpeg, picture(of, kf.id).jpeg, "after {rel}: picture {}", kf.id);
            }
        }
        assert_eq!(std::fs::read(folder.join("pass-1/raw.bin")).unwrap(), b"the recording");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// What an opened project holds, in words: equal before and after means nothing went missing.
fn contents(app: &ScanCraftApp) -> String {
    let passes: Vec<String> = app
        .passes
        .iter()
        .map(|p| {
            let edit = p.edit.as_ref().map(|e| e.points.len());
            let map = p.meta.marker_map.as_ref().map(|m| m.name.clone());
            let version = p.meta.capture.as_ref().map(|c| c.lock().unwrap().record.settings["version"].clone());
            format!("{} {}: {} points, cleaned {edit:?}, {} pictures, {} markers, {map:?}, {version:?}", p.id, p.name, p.layer.cloud.points.len(), p.rgb_keyframes.len(), p.markers.len())
        })
        .collect();
    let (merged, mesh) = (app.merged.as_ref().map(|m| m.layer.cloud.points.len()), app.mesh.as_ref().map(|m| m.mesh.triangles.len()));
    format!("{}\nmerged {merged:?}, mesh {mesh:?}, {}", passes.join("\n"), app.project.notes)
}

fn opened(folder: &std::path::Path) -> ScanCraftApp {
    let mut app = app();
    app.open_project(folder.to_path_buf());
    finish_job(&mut app);
    app
}

/// A file cut by a full disk, or one that cannot be read at the moment, costs the project only
/// what is in it: the message names it, a save keeps the file and its entry, and it is back once
/// it can be read again.
#[test]
fn a_file_that_cannot_be_read_costs_only_its_part_and_a_save_keeps_it() {
    let dir = temp_dir("unread");
    let folder = dir.join("Part");
    project::save(&folder, &rich_project(1)).unwrap();
    std::fs::write(folder.join("pass-1/raw.bin"), b"the recording").unwrap();
    let good = tree(&folder);
    let mut whole = opened(&folder);
    let all = contents(&whole);
    assert!(all.contains("cleaned Some(201)") && all.contains("2 pictures, 2 markers, Some(\"Map 1\")"), "{} / {all}", whole.status);
    release(&mut whole);
    let picture = good.keys().find(|k| k.ends_with(".jpg")).unwrap().clone();
    let cases = [
        ("pass-2/cleaned.ply", "the cleaned surface of Cleaned 1", 2),
        ("outputs/merged.ply", "the merged model", 2),
        ("outputs/mesh.ply", "the mesh", 2),
        ("pass-1/markers.json", "the markers of Captured 1", 2),
        ("pass-1/marker_map.json", "the marker map of Captured 1", 2),
        ("pass-1/views.bin", "the depth views of Captured 1", 2),
        ("pass-1/capture.json", "the capture record of Captured 1", 2),
        ("pass-1/rgb/keyframes.json", "colour pictures of Captured 1", 2),
        (picture.as_str(), "colour pictures of Captured 1", 2),
        ("pass-1/keyframes.bin", "Captured 1", 1),
        ("pass-2/surface.ply", "Cleaned 1", 1),
    ];
    for (rel, named, passes) in cases {
        // (A picture is not decoded when it is read: half of one is kept as it is, unnoticed.)
        let left = if rel.ends_with(".jpg") { 0 } else { good[rel].len() / 2 };
        for damaged in [Some(good[rel][..left].to_vec()), None] {
            put_tree(&folder, &good);
            match &damaged {
                Some(half) => std::fs::write(folder.join(rel), half).unwrap(),
                None => std::fs::remove_file(folder.join(rel)).unwrap(),
            }
            let mut app = opened(&folder);
            assert_eq!(app.passes.len(), passes, "{rel}: {}", app.status);
            // The project file does not name these: without the file the pass has none.
            let silent = ["markers.json", "marker_map.json", "capture.json", "views.bin"].iter().any(|n| rel.ends_with(n)) && damaged.is_none();
            assert_eq!(app.status.contains("Could not read") && app.status.contains(named), !silent, "{rel}: {}", app.status);
            if rel == "pass-2/cleaned.ply" {
                // It would not fit the scaled points when it comes back.
                app.scale_pass(2, 10.0);
                assert!(!app.dirty() && app.status.contains("could not be read"), "{}", app.status);
            }
            app.project.notes = "changed".into();
            app.save_project(folder.clone());
            finish_job(&mut app);
            assert!(app.status.starts_with("Saved") && !app.dirty(), "{rel}: {}", app.status);
            assert_eq!(std::fs::read(folder.join(rel)).ok(), damaged, "{rel} was not kept as it is");
            // Saved somewhere else, it goes along.
            let copy = dir.join("Copy");
            app.save_project(copy.clone());
            finish_job(&mut app);
            assert_eq!(std::fs::read(copy.join(rel)).ok(), damaged, "{rel} was left behind: {}", app.status);
            release(&mut app);
            for folder in [&folder, &copy] {
                std::fs::write(folder.join(rel), &good[rel]).unwrap();
                let mut back = opened(folder);
                assert!(!back.status.contains("Could not read"), "{rel}: {}", back.status);
                assert_eq!(contents(&back), all.replace("version 1", "changed"), "{rel}");
                release(&mut back);
            }
            std::fs::remove_dir_all(&copy).unwrap();
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// A setting this version does not know (written by a later one) costs only itself, and a save
/// keeps it.
#[test]
fn a_setting_of_a_later_version_does_not_reset_the_others() {
    let dir = temp_dir("later-setting");
    let folder = dir.join("Part");
    let mut project = rich_project(1);
    project.passes[0].meta.scan_config.light = scancraft_driver::LightSource::CrossLines;
    project.passes[0].meta.scan_config.tracking = scancraft_driver::TrackingMode::Marker;
    project::save(&folder, &project).unwrap();
    let file = scancraft_io::project::locate(&folder).unwrap().file;
    let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
    json["passes"][0]["scan_config"]["turntable_mode"] = "AModeOfTheNextVersion".into();
    std::fs::write(&file, serde_json::to_vec(&json).unwrap()).unwrap();
    let mut app = opened(&folder);
    let config = &app.passes[0].meta.scan_config;
    assert_eq!((config.light, config.tracking), (scancraft_driver::LightSource::CrossLines, scancraft_driver::TrackingMode::Marker), "{}", app.status);
    assert!(app.status.contains("the setting turntable_mode of Captured 1"), "{}", app.status);
    app.project.notes = "changed".into();
    app.save_project(folder.clone());
    finish_job(&mut app);
    let json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
    assert_eq!(json["passes"][0]["scan_config"]["turntable_mode"], "AModeOfTheNextVersion");
    assert_eq!(json["passes"][0]["scan_config"]["light"], "CrossLines");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}
