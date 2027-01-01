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
    assert_eq!(app.save_target_field(), dir.join("Part (2)"));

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

/// Answers the Save card a close or quit question opened for a project without a name.
fn answer_save_as(app: &mut ScanCraftApp, path: &std::path::Path) {
    assert_eq!(app.tool, Some(Tool::SaveProject), "the Save card opened: {}", app.status);
    app.set_save_fields_from(path);
    app.run_tool(Tool::SaveProject);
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
    // A Save without the card shows only this line: it says what closing would delete, in amber.
    assert!(app.status.contains("left out: Raw stream recordings · closing the project deletes them"), "{}", app.status);
    assert_eq!(app.tone, Tone::Warning);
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
            leave_out_still: false,
        })
        .collect()
}

/// Picture `k` of version `v`: its content and its place both say which version.
pub(crate) fn picture(v: u32, k: u64) -> scancraft_color::RgbKeyframe {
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
        // A fresh StoredMarkerMap::new id and timestamp would make every call to this fixture a
        // different byte version. The failure loops compare repeated saves of the same version.
        captured.marker_map = Some(Arc::new(scancraft_markers::StoredMarkerMap {
            version: scancraft_markers::library::STORED_MAP_VERSION,
            id: format!("mm-1700000000000-{v}"),
            name: format!("Map {v}"),
            created_unix_s: 1_700_000_000 + u64::from(v),
            origin: scancraft_markers::MapOrigin::Captured { frames: 9, rms_before_mm: 0.1, rms_after_mm: 0.1, pruned: 0 },
            map,
        }));
    }
    let mut log = crate::capture::CaptureLog::default();
    log.record.settings = serde_json::json!({ "version": v });
    log.calibration = vec![("camparam.yaml".into(), format!("calibration {v}").into_bytes())];
    log.record.calibration = vec!["camparam.yaml".into()];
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
                places: if full { stored_keyframes(v as f32).into_iter().map(|frame| scancraft_slam::PlaceFrame { stored: frame.id, frame, picture: [].into() }).collect() } else { Vec::new() },
                picture_views: Vec::new(),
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
                places: Vec::new(), picture_views: Vec::new(),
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

/// After an injected failure, an open settles the save folders first: a recorded swap whose
/// project file is still the recorded old or new one is finished, anything else is set aside.
/// The regular files must then be exactly one whole reference version (save folders and set-aside
/// ones are not project files). This is stronger than comparing directory listings: a mixed
/// project or a changed byte fails.
fn assert_whole_after_failed_save(
    folder: &std::path::Path,
    old: &std::collections::BTreeMap<String, Vec<u8>>,
    new: &std::collections::BTreeMap<String, Vec<u8>>,
    new_notes: &str,
    ctx: &str,
) {
    type Tree = std::collections::BTreeMap<String, Vec<u8>>;
    let regular = |files: &Tree| {
        files
            .iter()
            .filter(|(rel, _)| {
                let first = rel.split('/').next().unwrap_or(rel.as_str());
                !first.starts_with(".scancraft-save-") && !first.starts_with("unfinished-save-") && rel.as_str() != ".scancraft.lock"
            })
            .map(|(rel, bytes)| (rel.clone(), bytes.clone()))
            .collect::<Tree>()
    };
    // What an open does first (the caller has cleared any injected block).
    let settled = scancraft_io::fsutil::settle_save_folders(folder);
    assert!(settled.refused.is_none(), "{ctx}: the open refuses: {:?}", settled.refused);
    let now = tree(folder);
    let (now_regular, old_regular, new_regular) = (regular(&now), regular(old), regular(new));
    let old_match = now_regular == old_regular;
    let new_match = now_regular == new_regular;
    assert!(old_match ^ new_match, "{ctx}: not exactly one whole version (old={old_match}, new={new_match}); settled: {settled:?}");
    let (back, unread) = project::load_readable(folder).unwrap_or_else(|e| panic!("{ctx}: the settled project does not open: {e}"));
    assert!(unread.is_empty(), "{ctx}: {unread:?}");
    assert_eq!(back.passes.len(), 2, "{ctx}: every pass is there");
    assert_eq!(back.notes, if old_match { "version 1" } else { new_notes }, "{ctx}: the readable project is the matched whole version");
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
        // The reference and every failure start from the same old tree: fields of a later version
        // that this save preserves can otherwise make version 3's bytes depend on version 2.
        put_tree(&folder, &old);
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
                assert_whole_after_failed_save(&folder, &old, &new, &format!("version {version}"), &format!("{} at {at}", path.display()));
            }
            start += size;
        }
        // The whole-version check above validated the last failure and its retained copies; start
        // the direct placement walk from the old reference again.
        put_tree(&folder, &old);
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
            let places = p.tracker.lock().unwrap().place_frames().len();
            format!("{} {}: {} points, cleaned {edit:?}, {} pictures, {} markers, {map:?}, {version:?}, {places} places", p.id, p.name, p.layer.cloud.points.len(), p.rgb_keyframes.len(), p.markers.len())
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
        ("pass-1/places.bin", "the stored places of Captured 1", 2),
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
            let silent = ["markers.json", "marker_map.json", "capture.json", "views.bin", "places.bin"].iter().any(|n| rel.ends_with(n)) && damaged.is_none();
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

/// A picture views file that cannot be read is no reason to ask or to refuse anything (it only
/// helps to find a place), but a save neither removes it nor leaves it behind.
#[test]
fn picture_views_that_cannot_be_read_are_not_removed_by_a_save() {
    let dir = temp_dir("unread-picture-views");
    let folder = dir.join("Part");
    let mut stored = rich_project(1);
    // (A view is only taken back with the frame it was made from: the tracker stamps it.)
    let frames = stored_keyframes(1.0).into_iter().map(scancraft_slam::Keyframe::from_data).collect();
    let mut tracker = scancraft_slam::Tracker::from_keyframes(Default::default(), frames);
    let view = scancraft_slam::PictureView { frame: 1, jpeg: vec![1; 40].into(), ..Default::default() };
    let mark = tracker.add_picture_view(view).unwrap().mark;
    stored.passes[0].picture_views = tracker.picture_views().to_vec();
    project::save(&folder, &stored).unwrap();
    std::fs::write(folder.join("pass-1/raw.bin"), b"the recording").unwrap();
    let file = folder.join("pass-1/picture_views.bin");
    let good = std::fs::read(&file).unwrap();
    let damaged = good[..good.len() / 2].to_vec();
    std::fs::write(&file, &damaged).unwrap();
    let mut app = opened(&folder);
    assert!(!app.status.contains("Could not read") && app.passes[0].continue_unread().is_none(), "{}", app.status);
    for (notes, to) in [("changed", folder.clone()), ("changed again", dir.join("Copy"))] {
        app.project.notes = notes.into();
        app.save_project(to.clone());
        finish_job(&mut app);
        assert!(app.status.starts_with("Saved") && !app.dirty(), "{}", app.status);
        assert_eq!(std::fs::read(to.join("pass-1/picture_views.bin")).ok().as_ref(), Some(&damaged), "{}", to.display());
    }
    release(&mut app);
    // Readable again, it is back.
    std::fs::write(&file, &good).unwrap();
    let mut back = opened(&folder);
    assert_eq!(back.passes[0].tracker.lock().unwrap().picture_views().iter().map(|v| v.mark).collect::<Vec<_>>(), [mark]);
    release(&mut back);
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

// ------------------------------------------------------- D4 and U1: captures in the undo history

/// Everything of one pass that a history jump must bring back exactly.
#[derive(Debug, PartialEq)]
struct PassState {
    id: u32,
    name: String,
    frames: u64,
    shown_points: Vec<Point3D>,
    cleaned: Option<Vec<Point3D>>,
    /// Every stored frame with its points, pose and discarded flag, and the model they make.
    keyframes: Vec<scancraft_slam::KeyframeData>,
    listed: Vec<(u64, bool)>,
    model: Vec<Point3D>,
    pictures: Vec<(u64, Vec<u8>)>,
    markers: String,
}

/// (Placement included.)
fn state(app: &ScanCraftApp) -> (Vec<PassState>, String) {
    let passes = app
        .passes
        .iter()
        .map(|p| {
            let t = p.tracker.lock().unwrap();
            PassState {
                id: p.id,
                name: p.name.clone(),
                frames: p.frames as u64,
                shown_points: p.layer.cloud.points.clone(),
                cleaned: p.edit.as_ref().map(|e| e.points.clone()),
                keyframes: t.keyframes().iter().map(|k| k.to_data()).collect(),
                listed: p.keyframes.iter().map(|k| (k.id, k.discarded)).collect(),
                model: t.fused_points(),
                pictures: p.rgb_keyframes.iter().map(|k| (k.id, k.jpeg.to_vec())).collect(),
                markers: format!("{:?}", p.markers),
            }
        })
        .collect();
    let placed: Vec<String> = app.passes.iter().map(|p| format!("{:?} {:?}", p.meta.alignment, p.meta.transform)).collect();
    (passes, format!("{placed:?} merged {:?}", app.merged.as_ref().map(|m| m.layer.cloud.points.len())))
}

fn assert_same(now: &(Vec<PassState>, String), then: &(Vec<PassState>, String), what: &str) {
    assert_eq!(now.1, then.1, "{what}");
    assert_eq!(now.0.len(), then.0.len(), "{what}: the passes");
    for (a, b) in now.0.iter().zip(&then.0) {
        let brief = |s: &PassState| format!("{}: {} frames, {} points, {:?} cleaned, {:?}, {} in the model, {} pictures", s.name, s.frames, s.shown_points.len(), s.cleaned.as_ref().map(|c| c.len()), s.listed, s.model.len(), s.pictures.len());
        assert_eq!(brief(a), brief(b), "{what}");
        assert!(a == b, "{what}: {} is not the same bit for bit", a.name);
    }
}

fn plain() -> ScanConfig {
    ScanConfig { color_texture: false, ..ScanConfig::default() }
}

fn jump(app: &mut ScanCraftApp, done: usize) {
    app.jump_to_step(done);
    wait_for_jobs(app, Duration::from_secs(60));
}

/// Scan, rename (an ordinary step), scan again: Undo takes back the second scan, says so, and
/// Redo brings it back. An older step can only be undone together with it, and that is said.
#[test]
fn undo_after_a_scan_takes_back_that_scan_and_says_so() {
    let dir = temp_dir("undo-scan");
    let mut app = recording_app(&dir);
    let first = capture_pass(&mut app, plain(), 4);
    app.rename_pass(first, "Front");
    let before = state(&app);
    let second = capture_pass(&mut app, plain(), 4);
    let after = state(&app);
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert!(app.passes.iter().any(|p| p.name == "Front"), "the undo took back the rename and the newer scan with it: {} ({:?})", app.status, app.passes.iter().map(|p| &p.name).collect::<Vec<_>>());
    assert!(app.status.contains("Undid Scan Pass 2") && app.status.contains("Pass 2 is out of the project") && app.status.contains("Redo"), "{}", app.status);
    assert_same(&state(&app), &before, "after the undo");
    app.redo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert!(app.status.contains("Redid Scan Pass 2") && app.status.contains("Pass 2 is back"), "{}", app.status);
    assert_same(&state(&app), &after, "after the redo");
    // Back over both: the message names the scan too.
    let done = app.history.done_count();
    jump(&mut app, done - 2);
    assert!(!app.passes.iter().any(|p| p.id == second) && app.passes[0].name == "Pass 1");
    assert!(app.status.contains("Undid 2 steps") && app.status.contains("Pass 2 is out of the project"), "{}", app.status);
    // The recording of an undone scan stays, and no later pass gets its number.
    let staging = app.project.staging.clone().unwrap();
    assert!(file_len(&staging.join("pass-2/raw.bin")) > 0);
    let third = capture_pass(&mut app, plain(), 3);
    assert_eq!(third, 3);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Undoing Continue Pass: the pass has its old points and frames again, also in a saved project.
#[test]
fn undo_of_continue_pass_leaves_none_of_its_frames_in_the_saved_project() {
    let dir = temp_dir("undo-continue");
    let mut app = recording_app(&dir);
    let id = capture_pass(&mut app, plain(), 4);
    app.rename_pass(id, "Front");
    let before = state(&app);
    continue_pass(&mut app, id, 6);
    let after = state(&app);
    let (old, new) = (before.0[0].keyframes.len(), after.0[0].keyframes.len());
    assert!(new > old, "the continued capture added frames ({old} -> {new})");
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    let folder = dir.join("Part");
    app.save_project(folder.clone());
    wait_for_jobs(&mut app, Duration::from_secs(60));
    let saved = project::load(&folder).unwrap();
    assert_eq!(saved.passes[0].keyframes.iter().filter(|k| !k.discarded).count(), old, "the undone frames are in the saved project");
    assert_eq!(saved.passes[0].name, "Front");
    // (They are stored as discarded frames: Restore brings single ones back even without Redo.)
    assert_eq!(app.passes[0].layer.len(), before.0[0].shown_points.len());
    app.undo();
    app.redo();
    app.redo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert!(app.status.contains("Redid Continue Front") && app.status.contains("the frames added to Front are back"), "{}", app.status);
    assert_same(&state(&app), &after, "after the redo");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Scan, clean, scan again, continue, discard a frame, undo everything, redo everything: every
/// pass and frame is back, bit for bit, at every step and also in one jump each way.
#[test]
fn undo_and_redo_of_everything_bring_every_pass_and_frame_back() {
    let dir = temp_dir("round-trip");
    let mut app = recording_app(&dir);
    let first = capture_pass(&mut app, ScanConfig::default(), 5);
    let mut states = vec![(Vec::new(), "[] merged None".to_string()), state(&app)];
    app.passes[0].layer.visible = true;
    app.tool = Some(Tool::Downsample);
    app.run_tool(Tool::Downsample);
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert!(app.passes[0].is_cleaned(), "{}", app.status);
    states.push(state(&app));
    let second = capture_pass(&mut app, ScanConfig::default(), 5);
    states.push(state(&app));
    continue_pass(&mut app, second, 6);
    states.push(state(&app));
    let frame = app.passes.iter().find(|p| p.id == second).unwrap().keyframes[1].id;
    app.set_frame_discarded(second, frame, true);
    wait_for_jobs(&mut app, Duration::from_secs(60));
    states.push(state(&app));
    let labels: Vec<String> = app.history.timeline().iter().map(|s| s.label.clone()).collect();
    assert_eq!(labels.len(), 5, "{labels:?}");
    assert_eq!((labels[0].as_str(), labels[2].as_str(), labels[3].as_str()), ("Scan Pass 1", "Scan Pass 2", "Continue Pass 2"));

    // Measure 5: what the capture steps hold beyond the live project.
    let bytes = app.history_memory();
    let points: usize = states.iter().flat_map(|s| s.0.iter().map(|p| p.shown_points.len())).max().unwrap();
    println!("history of 5 steps holds {bytes} bytes; the biggest pass has {points} points ({} bytes)", points * std::mem::size_of::<Point3D>());

    for k in (0..5).rev() {
        app.undo();
        wait_for_jobs(&mut app, Duration::from_secs(60));
        let mut want = std::mem::take(&mut states[k]);
        let now = state(&app);
        // The tracker keeps frames of undone captures, discarded: they are not in the old state.
        let extra = |s: &(Vec<PassState>, String), w: &(Vec<PassState>, String)| {
            for (a, b) in s.0.iter().zip(&w.0) {
                assert!(a.keyframes.len() >= b.keyframes.len());
                assert!(a.keyframes[b.keyframes.len()..].iter().all(|k| k.discarded), "undo {k}: a frame of an undone capture is still used");
            }
        };
        extra(&now, &want);
        let mut now = now;
        for (a, b) in now.0.iter_mut().zip(&mut want.0) {
            a.keyframes.truncate(b.keyframes.len());
            a.listed.truncate(b.listed.len());
        }
        assert_same(&now, &want, &format!("after undoing {}", labels[k]));
        states[k] = want;
    }
    assert!(app.passes.is_empty());
    for k in 1..6 {
        app.redo();
        wait_for_jobs(&mut app, Duration::from_secs(60));
        let (mut now, mut want) = (state(&app), std::mem::take(&mut states[k]));
        for (a, b) in now.0.iter_mut().zip(&mut want.0) {
            assert!(a.keyframes[b.keyframes.len()..].iter().all(|k| k.discarded));
            a.keyframes.truncate(b.keyframes.len());
            a.listed.truncate(b.listed.len());
        }
        assert_same(&now, &want, &format!("after redoing {}", labels[k - 1]));
        states[k] = want;
    }
    assert_same(&state(&app), &states[5], "after redoing everything");
    // One jump over all of it, both ways.
    jump(&mut app, 0);
    assert!(app.passes.is_empty() && app.status.contains("Pass 1, Pass 2 are out of the project"), "{}", app.status);
    jump(&mut app, 5);
    assert_same(&state(&app), &states[5], "after one jump there and back");
    jump(&mut app, 3);
    jump(&mut app, 5);
    assert_same(&state(&app), &states[5], "after a jump over the continued capture");
    let _ = first;
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A frame discarded while the capture was paused, undone after it went on: the frames,
/// pictures and points that came later stay.
#[test]
fn undoing_a_step_of_a_pause_keeps_what_was_scanned_after_it() {
    let dir = temp_dir("undo-pause");
    let mut app = recording_app(&dir);
    app.scan_config = ScanConfig::default();
    app.start_scan();
    pump(&mut app, Duration::from_secs(60), "the capture", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(&mut app, Duration::from_secs(60), "frames", &|a| logged(a, id) >= 5);
    app.toggle_pause();
    pump(&mut app, Duration::from_secs(60), "the pause", &|a| a.capture == Capture::Paused);
    let frame = app.passes[0].tracker.lock().unwrap().keyframes()[1].id;
    app.set_frame_discarded(id, frame, true);
    wait_for_jobs(&mut app, Duration::from_secs(60));
    let paused = app.passes[0].tracker.lock().unwrap().keyframes().len();
    app.toggle_pause();
    pump(&mut app, Duration::from_secs(60), "later frames", &|a| a.passes[0].tracker.lock().unwrap().keyframes().len() >= paused + 3);
    app.stop_scan();
    pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
    settle_capture(&mut app, id);
    let full = state(&app);
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    let now = state(&app);
    let (a, b) = (&now.0[0], &full.0[0]);
    assert!(a.keyframes.iter().all(|k| !k.discarded), "{:?}", a.listed);
    assert_eq!((a.keyframes.len(), a.frames, a.pictures.len(), &a.markers), (b.keyframes.len(), b.frames, b.pictures.len(), &b.markers), "{}", app.status);
    assert!(a.shown_points == a.model && a.shown_points.len() >= b.shown_points.len(), "the points shown are those of all frames");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A capture that caught nothing is no step, and what could be redone before it still can. While
/// the last frames of a capture are worked in, its undo waits.
#[test]
fn an_empty_capture_is_no_step_and_undo_waits_for_the_last_frames() {
    let dir = temp_dir("empty-step");
    let mut app = recording_app(&dir);
    app.record_simulator = false;
    let id = capture_pass(&mut app, plain(), 3);
    app.rename_pass(id, "Front");
    app.undo();
    assert_eq!((app.history.redo_label(), app.history.done_count()), (Some("Rename Pass"), 1));
    // Continue, stopped before it found its place: no frame was added.
    app.record_capture(id, true);
    assert!(!app.history.can_redo() && app.history.undo_label() == Some("Continue Pass 1"));
    app.settle_capture_step(id);
    assert_eq!((app.history.redo_label(), app.history.done_count()), (Some("Rename Pass"), 1), "the redo step is back");

    app.scan_workers.begin(id);
    app.undo();
    assert!(app.passes.len() == 1 && app.status.contains("still being finished"), "{}", app.status);
    app.scan_workers.end(id);
    app.undo();
    assert!(app.passes.is_empty(), "{}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// ----------------------------------------------------------- D5: a failed first bundle save

#[test]
fn a_failed_first_bundle_save_keeps_the_raw_recordings() {
    let dir = temp_dir("failed-bundle");
    let bundle = dir.join("Part.scancraftz");
    let mut app = unsaved_with_recording(&dir);
    app.prefs.bundle_contents.set(scancraft_io::bundle::Item::RawRecordings, true);
    let staged = app.project.staging.clone().unwrap().join("pass-1/raw.bin");
    // The save waits for the pass's scan worker; once it has made its working folder, the bundle
    // file can no longer be put in place (as when the drive goes away or is full).
    app.passes[0].meta.capture = Some(Arc::new(std::sync::Mutex::new(crate::capture::CaptureLog::default())));
    app.scan_workers.begin(1);
    app.save_project(bundle.clone());
    let made = |d: &std::path::Path| std::fs::read_dir(d.join("work")).into_iter().flatten().flatten().any(|e| e.file_name() != "captures");
    let t0 = Instant::now();
    while !made(&dir) && t0.elapsed() < Duration::from_secs(20) {
        std::thread::sleep(Duration::from_millis(2));
    }
    std::fs::create_dir_all(bundle.join("in the way")).unwrap();
    app.scan_workers.end(1);
    finish_job(&mut app);
    assert!(app.status.contains("Could not save the bundle"), "{}", app.status);
    assert!(app.dirty() && app.project.path.is_none());
    assert_eq!(std::fs::read(&staged).ok().as_deref(), Some(b"the only recording".as_slice()), "the only copy of the raw recording is gone: {}", app.status);
    // The next save, to a place that works, takes it along.
    std::fs::remove_dir_all(&bundle).unwrap();
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(bundle_has_raw(&bundle), "{}", app.status);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

// ----------------------------------------------------------- D7: a capture during a save

#[test]
fn no_capture_starts_while_a_save_runs() {
    let dir = temp_dir("start-in-save");
    let folder = dir.join("Part");
    let mut app = recording_app(&dir);
    let id = capture_pass(&mut app, plain(), 3);
    recorded(&app, id);
    // The save waits (for the pass's scan worker) while Space, the button or New Pass is used.
    app.scan_workers.begin(id);
    app.save_project(folder.clone());
    assert!(app.busy.is_some(), "{}", app.status);
    app.start_scan();
    assert_eq!(app.capture, Capture::Idle, "a capture started while the save moves the recordings");
    assert!(app.status.contains("Another operation is running"), "{}", app.status);
    app.continue_scan(id);
    assert_eq!(app.capture, Capture::Idle);
    assert_eq!(app.start_blocked().as_deref(), Some("Another operation is running"));
    assert_eq!(app.start_blocked_for_new_pass(id).as_deref(), Some("Another operation is running"));
    app.scan_workers.end(id);
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "{}", app.status);
    // Afterwards it starts, and records into the project.
    let next = capture_pass(&mut app, plain(), 3);
    recorded(&app, next);
    assert!(file_len(&folder.join("pass-2/raw.bin")) > 0);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------------------------------------- D8: deleted passes

/// A deleted pass keeps its files in the project folder (Undo works after a save too), but a
/// bundle does not hand them on, and nothing calls it "never saved".
#[test]
fn a_deleted_pass_goes_into_no_bundle_and_is_not_called_never_saved() {
    let dir = temp_dir("deleted-pass");
    let folder = dir.join("Part");
    let mut project = rich_project(1);
    project.passes[0].meta.alignment = AlignState::Unaligned;
    project.passes[1].meta.alignment = AlignState::Reference;
    project.reference = Some(2);
    project::save(&folder, &project).unwrap();
    std::fs::write(folder.join("pass-1/raw.bin"), b"the deleted scan").unwrap();
    let mut app = opened(&folder);
    app.prefs.work_root = Some(dir.join("work"));
    app.prefs.bundle_contents = scancraft_io::bundle::BundleContents::everything();
    // Undo after a save: still possible, and the pass is not listed as deleted then.
    app.delete_pass(1);
    app.save_project(folder.clone());
    finish_job(&mut app);
    assert!(folder.join("pass-1/raw.bin").exists() && folder.join("pass-1/keyframes.bin").exists());
    assert_eq!(on_disk(&folder).deleted_passes(), vec![1]);
    app.undo();
    app.save_project(folder.clone());
    finish_job(&mut app);
    assert_eq!((on_disk(&folder).passes.len(), on_disk(&folder).deleted_passes()), (2, vec![]));
    app.delete_pass(1);
    app.save_project(folder.clone());
    finish_job(&mut app);
    release(&mut app);

    let mut app = opened(&folder);
    app.prefs.work_root = Some(dir.join("work"));
    app.prefs.bundle_contents = scancraft_io::bundle::BundleContents::everything();
    assert!(!app.status.contains("never saved"), "{}", app.status);
    // Into a bundle, and a second save of the same bundle tab with another pass deleted.
    let bundle = dir.join("Part.scancraftz");
    app.save_project(bundle.clone());
    finish_job(&mut app);
    let entries = || -> Vec<String> { scancraft_io::bundle::Bundle::open(&bundle).unwrap().entries().iter().map(|e| e.name.clone()).collect() };
    assert!(!entries().iter().any(|n| n.starts_with("pass-1/")), "the deleted scan is in the bundle: {:?}", entries());
    add_fixed_pass(&mut app, 7, table_and_block(), Transform::default());
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(entries().iter().any(|n| n.starts_with("pass-7/")));
    app.delete_pass(7);
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(!entries().iter().any(|n| n.starts_with("pass-7/")), "the deleted scan is in the bundle: {:?}", entries());
    assert!(entries().iter().any(|n| n.starts_with("pass-2/")) && app.status.contains("without the files of deleted scans") && app.status.contains("Pass 7"), "{}", app.status);
    assert!(!app.dirty(), "nothing is left to ask about");
    app.shutdown();
    // A pass folder of a scan that really was never saved is still named.
    std::fs::create_dir_all(folder.join("pass-9")).unwrap();
    std::fs::write(folder.join("pass-9/raw.bin"), b"crashed").unwrap();
    let mut app = opened(&folder);
    // (Alone in the list; the folder's own name may hold any number.)
    assert!(app.status.contains("· pass-9 in ") && app.status.contains("never saved"), "{}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// ----------------------------- D9: a project that holds only a pass kept for its recording

#[test]
fn a_pass_kept_for_its_recording_can_be_saved_and_is_not_replaced_by_an_open() {
    let dir = temp_dir("only-recording");
    let other = saved_folder(&dir, "Other", "another part", None);
    let mut app = unsaved_with_recording(&dir);
    app.passes[0].layer = CloudLayer::new(PointCloud::new(), 1);
    app.passes[0].surface = None;
    app.passes[0].meta = PassMeta::new(ScanConfig::default(), None, project::PassStart::Moved);
    app.passes[0].meta.included = false;
    app.passes[0].meta.raw_recording = Some("pass-1/raw.bin".into());
    assert!(!app.has_geometry() && app.dirty());
    // Opening a project does not take its place.
    app.open_project(other.clone());
    finish_job(&mut app);
    assert_eq!(app.tabs.len(), 2, "the opened project replaced the pass kept for its recording: {}", app.status);
    app.switch_tab(0);
    assert_eq!(app.passes.len(), 1);
    // And it can be saved, with its recording.
    assert_eq!(app.tool_blocked(Tool::SaveProject), None);
    let folder = dir.join("Part");
    app.save_project(folder.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved") && !app.dirty(), "{}", app.status);
    assert_eq!(std::fs::read(folder.join("pass-1/raw.bin")).unwrap(), b"the only recording");
    release(&mut app);
    let mut back = opened(&folder);
    assert_eq!((back.passes.len(), back.passes[0].layer.len()), (1, 0), "{}", back.status);
    release(&mut back);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// D11: a tab whose scan was cleared can still undo that: an opened project gets a tab of its own.
#[test]
fn an_opened_project_does_not_inherit_the_undo_steps_of_the_tab() {
    let dir = temp_dir("open-over-history");
    let other = saved_folder(&dir, "Other", "another part", None);
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.clear_session();
    app.open_project(other.clone());
    finish_job(&mut app);
    assert_eq!(app.project.name, "Other", "{}", app.status);
    app.undo();
    assert!(!app.history.can_undo() && app.passes.len() == 1 && app.status.starts_with("Opened"), "Undo brought the earlier scan into the opened project: {}", app.status);
    app.switch_tab(0);
    app.undo();
    assert_eq!(app.passes.len(), 1, "the cleared scan is back in its own tab: {}", app.status);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------------------------------- D10, D12, D13: the smaller ones

/// D10: stop, then look at another tab: the stopped pass still gets its last frames.
#[test]
fn a_pass_stopped_just_before_a_tab_switch_gets_its_last_frames() {
    let mut app = app();
    add_pass(&mut app, 1, AlignState::Reference);
    let more = stored_keyframes(1.0).into_iter().map(|k| scancraft_slam::KeyframeData { id: k.id + 2, ..k });
    let kfs = stored_keyframes(1.0).into_iter().chain(more).map(scancraft_slam::Keyframe::from_data).collect();
    let first = stored_keyframes(1.0).into_iter().map(scancraft_slam::Keyframe::from_data).collect();
    *app.passes[0].tracker.lock().unwrap() = scancraft_slam::Tracker::from_keyframes(project::tracker_config(&ScanConfig::default(), None, false, false), first);
    app.scan_workers.begin(1);
    app.active_pass = Some(1);
    app.capture = Capture::Running;
    app.finish_capture();
    assert!(app.pending_final.contains_key(&1));
    let workers = app.scan_workers.clone();
    app.new_tab();
    // The worker adds its last frames and ends while the other tab is shown.
    *app.tabs[0].passes_for_test()[0].tracker.lock().unwrap() = scancraft_slam::Tracker::from_keyframes(project::tracker_config(&ScanConfig::default(), None, false, false), kfs);
    workers.end(1);
    app.refresh_pending_final(Some(1));
    app.switch_tab(0);
    let model = app.passes[0].tracker.lock().unwrap().fused_points().len();
    assert_eq!((app.passes[0].layer.len(), app.passes[0].keyframes.len()), (model, 4), "the pass still shows the state at the stop");
    assert!(app.pending_final.is_empty());
}

/// D12: stopped in the first frames, with nothing shown yet: whether the pass is empty is known
/// when the worker has ended.
#[test]
fn a_pass_stopped_in_its_first_frames_is_empty_only_when_its_worker_says_so() {
    let start = |app: &mut ScanCraftApp| {
        add_pass(app, 2, AlignState::Unaligned);
        app.passes[1].layer = CloudLayer::new(PointCloud::new(), 1);
        app.passes[1].meta.capture = Some(Arc::new(std::sync::Mutex::new(crate::capture::CaptureLog::default())));
        app.scan_workers.begin(2);
        app.active_pass = Some(2);
        app.capture = Capture::Running;
        app.hide_for_new_pass(false);
        app.finish_capture()
    };
    // The worker still had frames to add.
    let mut app = app();
    add_pass(&mut app, 1, AlignState::Reference);
    assert_eq!(start(&mut app), (0, false));
    assert_eq!(app.passes.len(), 2, "the pass was dropped although its worker still adds frames");
    let kfs = stored_keyframes(1.0).into_iter().map(scancraft_slam::Keyframe::from_data).collect();
    *app.passes[1].tracker.lock().unwrap() = scancraft_slam::Tracker::from_keyframes(project::tracker_config(&ScanConfig::default(), None, false, false), kfs);
    app.scan_workers.end(2);
    app.refresh_pending_final(Some(2));
    assert!(app.passes[1].layer.len() > 0 && app.passes[1].keyframes.len() == 2 && app.passes[1].meta.included);
    // It had none: no pass, and the view is as before.
    let mut app = super::app();
    add_pass(&mut app, 1, AlignState::Reference);
    start(&mut app);
    assert!(!app.passes[0].layer.visible);
    app.scan_workers.end(2);
    app.refresh_pending_final(Some(2));
    assert!(app.passes.len() == 1 && app.passes[0].layer.visible && app.pending_final.is_empty());
    assert_eq!(app.passes[0].meta.alignment, AlignState::Reference);
}

/// D13: notes typed while the save runs are not in the file, so the project is not saved.
#[test]
fn notes_typed_during_a_save_are_asked_about() {
    let dir = temp_dir("notes-in-save");
    let folder = dir.join("Part");
    let mut app = unsaved_with_recording(&dir);
    app.passes[0].meta.capture = Some(Arc::new(std::sync::Mutex::new(crate::capture::CaptureLog::default())));
    app.scan_workers.begin(1);
    app.save_project(folder.clone());
    app.project.notes = "typed while it saved".into();
    let _ = app.generation();
    app.scan_workers.end(1);
    finish_job(&mut app);
    assert_eq!(on_disk(&folder).notes, "");
    assert!(app.dirty(), "the notes typed during the save are lost without a question: {}", app.status);
    assert!(app.status.starts_with("Saved") && app.status.contains("notes"), "{}", app.status);
    app.save_project(folder.clone());
    finish_job(&mut app);
    assert!(!app.dirty() && on_disk(&folder).notes == "typed while it saved", "{}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------------------- U2: results made from passes that changed

/// Three placed passes; all but those in `left_out` merged, and a mesh made from the merged model.
fn merged_and_meshed(left_out: &[u32]) -> ScanCraftApp {
    let mut app = app();
    for id in 1..=3 {
        add_fixed_pass(&mut app, id, table_and_block(), Transform::default());
    }
    for id in left_out {
        app.passes.iter_mut().find(|p| p.id == *id).unwrap().meta.included = false;
    }
    merge_and_mesh(&mut app);
    app
}

fn merge_and_mesh(app: &mut ScanCraftApp) {
    app.merge_passes();
    wait_for_jobs(app, Duration::from_secs(60));
    assert!(app.merged.is_some(), "{}", app.status);
    let mesh = plane_with_two_holes();
    let (analysis, g) = (Mesher::analyze(&mesh), app.generation());
    app.mesh = Some(MeshLayer::new(mesh, analysis, g));
}

fn results(app: &ScanCraftApp) -> (bool, bool) {
    (app.merged.is_some(), app.mesh.is_some())
}

/// Delete Pass, Include in Merge and Merge weight: the merged model and the mesh made from the old
/// state go, the message names both and why, and one Undo brings everything back.
#[test]
fn results_do_not_outlive_a_change_of_the_passes_they_were_made_from() {
    type Change = fn(&mut ScanCraftApp);
    let changes: [(&str, &[u32], Change); 4] = [
        ("Scan 2 was deleted", &[], |a| a.delete_pass(2)),
        ("Scan 2 was left out of Merge", &[], |a| a.set_included(2, false)),
        ("Scan 3 was included in Merge", &[3], |a| a.set_included(3, true)),
        ("The Merge weight of Scan 2 changed", &[], |a| a.set_weight(2, 3.0)),
    ];
    for (reason, left_out, change) in changes {
        let mut app = merged_and_meshed(left_out);
        let before = state(&app);
        let choice = |a: &ScanCraftApp| a.passes.iter().map(|p| (p.id, p.meta.included, p.meta.weight)).collect::<Vec<_>>();
        let choices = choice(&app);
        let steps = app.history.done_count();
        change(&mut app);
        assert_eq!(results(&app), (false, false), "{reason}: the old result is still used by Reconstruct and Export");
        let toast = app.current_toast().unwrap_or_default().to_owned();
        assert!(toast.contains(reason) && toast.contains("merged model and mesh") && toast.contains("Undo"), "{toast}");
        assert!(app.passes.iter().any(|p| p.layer.visible), "the view is not left empty");
        assert_eq!(app.history.done_count(), steps + 1);
        app.undo();
        assert_eq!(results(&app), (true, true), "{reason}");
        assert_eq!(choice(&app), choices);
        assert_same(&state(&app), &before, reason);
    }
}

/// Discard Frame, Continue Pass and a frame discarded in a pause of it.
#[test]
fn results_do_not_outlive_a_change_of_their_passes_frames() {
    let dir = temp_dir("stale-frames");
    let mut app = recording_app(&dir);
    let id = capture_pass(&mut app, plain(), 5);
    merge_and_mesh(&mut app);
    let frame = app.passes[0].keyframes[1].id;
    app.set_frame_discarded(id, frame, true);
    assert_eq!(results(&app), (false, false), "Discard Frame: the old result is still used by Reconstruct and Export");
    assert!(app.current_toast().is_some_and(|t| t.contains("The frames of Pass 1 changed: deleted the merged model and mesh")), "{:?}", app.current_toast());
    wait_for_jobs(&mut app, Duration::from_secs(60));
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert_eq!(results(&app), (true, true));
    app.discard_frames_from(id, frame);
    assert_eq!(results(&app), (false, false), "Discard This and All Later Frames");
    wait_for_jobs(&mut app, Duration::from_secs(60));
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));

    continue_pass(&mut app, id, 6);
    assert_eq!(results(&app), (false, false), "Continue Pass: the merged model lacks the new frames");
    assert!(app.current_toast().is_some_and(|t| t.contains("Pass 1 has new frames: deleted the merged model and mesh")), "{:?}", app.current_toast());
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert_eq!(results(&app), (true, true), "undoing Continue Pass brings them back");

    // Continued, a frame discarded in a pause, and on. Paced like `continue_pass` (review
    // finding): unpaced, the simulator free-runs and a busy computer lets the worker drop frames,
    // so what is stored here would depend on the load.
    let had = app.passes[0].tracker.lock().unwrap().keyframes().len();
    let more = move |n: usize| move |a: &ScanCraftApp| a.passes[0].tracker.lock().unwrap().keyframes().len() >= had + n;
    let rows0 = logged(&app, id);
    let pace = MockPace::start(&app);
    app.continue_scan(id);
    pump(&mut app, Duration::from_secs(60), "the capture to continue", &|a| a.capture == Capture::Running);
    // (No frame is let through into the pause or before the capture runs again: a frame dropped as
    // paused writes no row, and the pace would wait for it for good.)
    pump(&mut app, Duration::from_secs(120), "frames", &|a| {
        let done = logged(a, id).saturating_sub(rows0);
        let reached = more(2)(a);
        if let Some(p) = &pace {
            p.go_on(done, usize::from(!reached));
        }
        reached
    });
    app.toggle_pause();
    pump(&mut app, Duration::from_secs(60), "the pause", &|a| a.capture == Capture::Paused);
    app.set_frame_discarded(id, frame, true);
    wait_for_jobs(&mut app, Duration::from_secs(60));
    app.toggle_pause();
    pump(&mut app, Duration::from_secs(120), "later frames", &|a| {
        if let Some(p) = pace.as_ref().filter(|_| a.capture == Capture::Running) {
            p.go_on(logged(a, id).saturating_sub(rows0), 1);
        }
        more(4)(a)
    });
    app.stop_scan();
    pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
    drop(pace);
    settle_capture(&mut app, id);
    assert_eq!(results(&app), (false, false));
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert_eq!((results(&app), app.history.undo_label()), ((false, false), Some("Continue Pass 1")), "the state of the pause has the new frames, the result does not");
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert_eq!(results(&app), (true, true));
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Aligning, resetting an alignment and scaling name the merged model among what they delete.
#[test]
fn a_moved_or_scaled_pass_says_that_the_merged_model_went_too() {
    let quality = Quality { overlap: 0.5, rmse_mm: 0.2, visibility_conflict: 0.0, inliers: 1000, ..Quality::NONE };
    type Change = fn(&mut ScanCraftApp, Quality);
    let changes: [(&str, Change); 3] = [
        ("Scan 2 was moved", |a, _| a.reset_alignment(2)),
        ("Scan 2 was aligned", |a, quality| {
            let g = a.generation();
            a.align_preview = Some(AlignPreview { pass: 2, method: AlignMethod::Auto, alignment: Alignment { transform: Transform::default(), quality }, check: None, placements: Vec::new(), shown: 0, hand: None, layer: CloudLayer::new(PointCloud::new(), g) });
            a.accept_preview();
        }),
        ("Scan 2 was scaled", |a, _| a.scale_pass(2, 2.0)),
    ];
    for (reason, change) in changes {
        let mut app = merged_and_meshed(&[]);
        change(&mut app, quality.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert_eq!(results(&app), (false, false));
        let toast = app.current_toast().unwrap_or_default();
        assert!(toast.contains(reason) && toast.contains("the merged model and mesh"), "the merged model went without a word: {toast}");
        app.undo();
        assert_eq!(results(&app), (true, true));
    }
}

// --------------------------------------------------- U3: what the next result is made from

/// Three passes of different sizes, the third not aligned, all shown.
fn three_sizes() -> ScanCraftApp {
    let mut app = app();
    let slab = |n: usize, z: f32| (0..n * 40).map(|i| Point3D::new([(i % 40) as f32, (i / 40) as f32, z]).with_normal([0.0, 0.0, 1.0])).collect::<Vec<_>>();
    for (id, n) in [(1, 30), (2, 35), (3, 45)] {
        add_fixed_pass(&mut app, id, slab(n, id as f32 * 40.0), Transform::default());
    }
    app.passes[2].meta.alignment = AlignState::Unaligned;
    app
}

fn show_only(app: &mut ScanCraftApp, ids: &[u32]) {
    for p in &mut app.passes {
        p.layer.visible = ids.contains(&p.id);
    }
}

fn run(app: &mut ScanCraftApp, tool: Tool) {
    app.run_tool(tool);
    wait_for_jobs(app, Duration::from_secs(120));
    assert!(app.mesh.is_some(), "{}", app.status);
}

/// Reconstruct on one shown pass, then again, after Smooth, and after closing and opening the
/// project: always that pass, also in the point export; never the ones hidden before.
#[test]
fn a_second_reconstruct_and_a_point_export_take_the_passes_of_the_first() {
    let dir = temp_dir("same-input");
    let mut app = three_sizes();
    show_only(&mut app, &[3]);
    app.settings.mc_cell_mm = 1.5;
    app.settings.mesh_detail_chosen = true;
    assert_eq!(app.working_len(), 1800);
    run(&mut app, Tool::Reconstruct);
    assert!(app.passes.iter().all(|p| !p.layer.visible));
    let first = app.mesh.as_ref().unwrap().mesh.bbox;
    assert_eq!(app.working_len(), 1800, "the next Reconstruct takes the hidden passes too");
    run(&mut app, Tool::Smooth);
    run(&mut app, Tool::Decimate);
    assert_eq!(app.working_len(), 1800, "after Smooth and Decimate");
    run(&mut app, Tool::Reconstruct);
    let again = app.mesh.as_ref().unwrap().mesh.bbox;
    assert_eq!((first.min, first.max), (again.min, again.max));
    // Undo and Redo keep it with the mesh.
    app.undo();
    app.redo();
    assert_eq!(app.working_len(), 1800);
    let file = dir.join("cloud.ply");
    app.settings.export_path = file.display().to_string();
    app.settings.export_path_chosen = true;
    app.run_tool(Tool::Export(ExportFormat::PlyCloud));
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert_eq!(scancraft_io::load_ply(&file).unwrap().0.points.len(), 1800, "{}", app.status);
    // A hidden merged model does not take its place either.
    let g = app.generation();
    app.merged = Some(MergedLayer::new(PointCloud::from_points(table_and_block()), g, vec![1, 2], "Merged".into()));
    app.merged.as_mut().unwrap().layer.visible = false;
    assert_eq!(app.working_len(), 1800, "the hidden merged model is taken");
    app.merged = None;

    let folder = dir.join("Part");
    app.save_project(folder.clone());
    wait_for_jobs(&mut app, Duration::from_secs(60));
    release(&mut app);
    let mut app = opened(&folder);
    assert!(app.mesh.is_some() && app.passes.iter().all(|p| !p.layer.visible));
    assert_eq!(app.working_len(), 1800, "after opening the project");
    // What the user shows decides again.
    show_only(&mut app, &[1, 2]);
    assert_eq!(app.working_len(), 1200 + 1400);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The cards name the passes, and say when some of several are not aligned.
#[test]
fn the_input_is_named_and_unaligned_passes_among_it_are_warned_about() {
    let mut app = three_sizes();
    assert_eq!(app.working_label(), "Scan 1, Scan 2, Scan 3");
    let warning = app.working_warning().expect("Scan 3 lies in its own frame");
    assert!(warning.starts_with("Scan 3 is not aligned: the passes are put together as they lie."), "{warning}");
    show_only(&mut app, &[1, 2]);
    assert_eq!((app.working_label().as_str(), app.working_warning()), ("Scan 1, Scan 2", None));
    show_only(&mut app, &[3]);
    assert_eq!((app.working_label().as_str(), app.working_warning()), ("Scan 3", None), "one pass alone needs no place");
    // A mesh of an older project says nothing about its passes: all of them, by name.
    let mesh = plane_with_two_holes();
    let (analysis, g) = (Mesher::analyze(&mesh), app.generation());
    app.mesh = Some(MeshLayer::new(mesh, analysis, g));
    show_only(&mut app, &[]);
    assert_eq!(app.working_label(), "Scan 1, Scan 2, Scan 3");
    assert!(app.working_warning().is_some());
    add_fixed_pass(&mut app, 4, table_and_block(), Transform::default());
    show_only(&mut app, &[]);
    assert_eq!(app.working_label(), "Scan 1, Scan 2 and 2 more");
    app.merge_passes();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert_eq!((app.working_label().as_str(), app.working_warning()), ("Merged model", None));
}

/// A result stays when what changed did not go into it, and a mesh of the shown passes does not
/// depend on what Merge takes.
#[test]
fn a_result_stays_when_the_changed_pass_did_not_go_into_it() {
    let mut app = three_sizes();
    app.settings.mc_cell_mm = 1.5;
    app.settings.mesh_detail_chosen = true;
    show_only(&mut app, &[1]);
    run(&mut app, Tool::Reconstruct);
    app.set_weight(1, 3.0);
    app.set_included(1, false);
    app.set_included(1, true);
    app.delete_pass(3);
    assert!(app.mesh.is_some(), "{:?}", app.current_toast());
    // One step for each, one for a whole drag of the slider.
    let (steps, weight) = (app.history.done_count(), app.passes[1].meta.weight);
    for w in [2.1, 2.2, 2.3] {
        app.set_weight(2, w);
    }
    assert_eq!((app.history.done_count(), app.history.undo_label()), (steps + 1, Some("Merge Weight of Scan 2")));
    app.undo();
    assert_eq!(app.passes[1].meta.weight, weight);
    app.delete_pass(1);
    assert!(app.mesh.is_none());
}

/// An older version that saves another mesh over ours writes no passes with it: our note about the
/// mesh is not taken for the new one.
#[test]
fn a_mesh_written_by_an_older_version_has_no_known_passes() {
    use crate::app::results::{MadeFrom, MeshSource};
    let source = MeshSource { from: MadeFrom::ShownPasses, passes: vec![3] };
    let mut settings = serde_json::json!({ "min_mm": 150.0 });
    MeshSource::save(Some(&source), &mut settings);
    let ours = settings.clone();
    MeshSource::check(&mut settings, Some(&[3]));
    assert_eq!(MeshSource::saved(&settings), Some(source));
    MeshSource::check(&mut settings, Some(&[]));
    assert_eq!(settings, serde_json::json!({ "min_mm": 150.0 }));
    let mut settings = ours;
    MeshSource::check(&mut settings, None);
    assert_eq!(MeshSource::saved(&settings), None);
}

// ------------------------------------------------------ found by a review of the fixes above

/// `rich_project` saved into `dir`/Part, with `rel` cut in half.
fn damaged_project(dir: &std::path::Path, rel: &str) -> (std::path::PathBuf, Vec<u8>) {
    let folder = dir.join("Part");
    project::save(&folder, &rich_project(1)).unwrap();
    let good = std::fs::read(folder.join(rel)).unwrap();
    std::fs::write(folder.join(rel), &good[..good.len() / 2]).unwrap();
    (folder, good)
}

fn save_to(app: &mut ScanCraftApp, folder: &std::path::Path) {
    app.save_project(folder.to_path_buf());
    wait_for_jobs(app, Duration::from_secs(60));
    assert!(app.status.starts_with("Saved") && !app.dirty(), "{}", app.status);
}

fn clean_anew(app: &mut ScanCraftApp, pass: u32, points: usize) {
    app.record_step("Clean");
    let cloud = PointCloud::from_points((0..points).map(|i| Point3D::new([i as f32, 0.0, 1.0]).with_normal([0.0, 0.0, 1.0])).collect());
    app.apply_cleaned(vec![(pass, cloud)], None);
}

/// Work redone after a file could not be read is what a save to a new place holds, not the old
/// damaged file; and once it is saved, taking it back does not bring that file's entry back.
#[test]
fn work_redone_after_an_unreadable_file_replaces_it_for_good() {
    let dir = temp_dir("redone");
    for (rel, name) in [("outputs/mesh.ply", "Copy"), ("outputs/mesh.ply", "Part"), ("pass-2/cleaned.ply", "Copy"), ("pass-2/cleaned.ply", "Part")] {
        let (folder, _) = damaged_project(&dir, rel);
        let mut app = opened(&folder);
        clean_anew(&mut app, 2, 77);
        let mesh = plane_with_two_holes();
        let (vertices, analysis, g) = (mesh.vertices.len(), Mesher::analyze(&mesh), app.generation());
        app.mesh = Some(MeshLayer::new(mesh, analysis, g));
        let folder = dir.join(name);
        save_to(&mut app, &folder);
        let (back, unread) = project::load_readable(&folder).unwrap();
        assert!(unread.is_empty(), "{name}: the new {rel} was replaced by the damaged one: {:?}", unread.names);
        assert_eq!((back.passes[1].edit.as_ref().unwrap().len(), back.mesh.unwrap().vertices.len()), (77, vertices), "{name}: {rel}");
        // Taken back: gone, also after an Undo to before the cleaning.
        app.reset_cleaning_of(&[2]);
        assert!(app.mesh.is_none());
        save_to(&mut app, &folder);
        let (back, unread) = project::load_readable(&folder).unwrap();
        assert!(unread.is_empty() && back.passes[1].edit.is_none() && back.mesh.is_none(), "{name}: what was taken back is there again ({rel})");
        while app.history.can_undo() {
            app.undo();
            wait_for_jobs(&mut app, Duration::from_secs(60));
        }
        app.mesh = None;
        app.next_generation += 1;
        save_to(&mut app, &folder);
        // (With the cleaning readable at the start, the undone state has that one.)
        let edit = project::load(&folder).unwrap().passes[1].edit.as_ref().map(|e| e.len());
        assert_eq!(edit, (rel == "outputs/mesh.ply").then_some(201), "{name}: {rel}");
        release(&mut app);
        std::fs::remove_dir_all(&dir).unwrap();
        std::fs::create_dir_all(&dir).unwrap();
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// Continue would write a new record, picture list, marker list over the ones that could not be
/// read: it is refused. Single unreadable pictures do not stand in the way.
#[test]
fn a_pass_with_an_unreadable_record_is_not_continued_over_it() {
    let dir = temp_dir("continue-unread");
    let refused = |rel: &str| {
        let (folder, _) = damaged_project(&dir, rel);
        let mut app = opened(&folder);
        assert!(app.status.contains("Could not read"), "{}", app.status);
        let why = app.continue_refusal(1).unwrap_or_default();
        // Track Again makes the places anew: it needs none of the old ones.
        assert_eq!(app.passes[0].track_again_unread().is_none(), rel.ends_with("places.bin"), "{rel}");
        release(&mut app);
        std::fs::remove_dir_all(&folder).unwrap();
        why
    };
    for rel in ["pass-1/capture.json", "pass-1/rgb/keyframes.json", "pass-1/markers.json", "pass-1/marker_map.json", "pass-1/views.bin", "pass-1/places.bin"] {
        let why = refused(rel);
        assert!(why.contains("ould not be read"), "Continue would replace {rel}: {why:?}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// While the reference pass cannot be read, no unaligned pass takes its place; and a pass that is
/// the reference of a new frame does not make the old one look aligned when it comes back.
#[test]
fn an_unreadable_reference_does_not_come_back_as_aligned_to_a_stranger() {
    let dir = temp_dir("unread-reference");
    let status = |folder: &std::path::Path| {
        let mut app = opened(folder);
        let s = app.passes.iter().map(|p| (p.id, p.meta.alignment.is_placed(), p.meta.alignment == AlignState::Reference)).collect::<Vec<_>>();
        release(&mut app);
        s
    };
    for (aligned, new_reference) in [(false, false), (false, true), (true, false), (true, true)] {
        let folder = dir.join("Part");
        let mut stored = rich_project(1);
        if !aligned {
            stored.passes[1].meta.alignment = AlignState::Unaligned;
        }
        project::save(&folder, &stored).unwrap();
        let file = folder.join("pass-1/keyframes.bin");
        let good = std::fs::read(&file).unwrap();
        std::fs::write(&file, &good[..good.len() / 2]).unwrap();
        let mut app = opened(&folder);
        assert_eq!(app.passes.len(), 1, "{}", app.status);
        assert_eq!(app.passes[0].meta.alignment == AlignState::Reference, aligned, "an unaligned pass took the unread reference's place");
        if new_reference {
            if aligned {
                app.passes[0].meta.alignment = AlignState::Unaligned;
            }
            add_fixed_pass(&mut app, 5, table_and_block(), Transform::default());
            app.passes[1].meta.alignment = AlignState::Reference;
        }
        app.project.notes = "changed".into();
        save_to(&mut app, &folder);
        release(&mut app);
        std::fs::write(&file, &good).unwrap();
        let want = match (aligned, new_reference) {
            (_, true) => vec![(1, false, false), (2, false, false), (5, true, true)],
            (false, false) => vec![(1, true, true), (2, false, false)],
            (true, false) => vec![(1, true, false), (2, true, true)],
        };
        assert_eq!(status(&folder), want, "aligned {aligned}, a new reference {new_reference}");
        std::fs::remove_dir_all(&folder).unwrap();
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// What is stored beside an unreadable mesh or merged model stays with it.
#[test]
fn an_unreadable_result_keeps_what_it_was_made_from() {
    let dir = temp_dir("unread-source");
    let folder = dir.join("Part");
    let mut stored = rich_project(1);
    let source = crate::app::results::MeshSource { from: crate::app::results::MadeFrom::ShownPasses, passes: vec![2] };
    crate::app::results::MeshSource::save(Some(&source), &mut stored.settings);
    stored.merged_table_cut = Some(scancraft_fusion::KnownTable { plane: scancraft_fusion::SupportPlane { point: Vec3::new(1.0, 2.0, 3.0), normal: Vec3::Z }, centre: Vec3::new(4.0, 5.0, 6.0), margin_mm: 1.0 });
    project::save(&folder, &stored).unwrap();
    let results = ["outputs/mesh.ply", "outputs/merged.ply"].map(|rel| (folder.join(rel), std::fs::read(folder.join(rel)).unwrap()));
    for (path, bytes) in &results {
        std::fs::write(path, &bytes[..bytes.len() / 2]).unwrap();
    }
    let mut app = opened(&folder);
    assert!(app.mesh.is_none() && app.merged.is_none());
    app.project.notes = "changed".into();
    save_to(&mut app, &folder);
    release(&mut app);
    for (path, bytes) in &results {
        std::fs::write(path, bytes).unwrap();
    }
    let mut app = opened(&folder);
    assert_eq!(app.mesh.as_ref().unwrap().source, Some(source), "the mesh no longer knows its passes");
    assert!(app.merged.as_ref().unwrap().table_cut.is_some(), "the merged model no longer knows its table");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The "cleaned" mark of a merged model that could not be read survives a save (SAVE-6): it
/// lives in the settings, which a save rebuilds, so it is kept in `Unread` beside the Plane Cut
/// and written back when the merged model is kept. Without a Plane Cut, only the settings mark
/// says it was cleaned.
#[test]
fn an_unreadable_cleaned_merged_model_keeps_its_mark() {
    let dir = temp_dir("unread-cleaned-mark");
    let folder = dir.join("Part");
    let mut stored = rich_project(1);
    // Cleaned, but no Plane Cut: only the settings mark says so.
    crate::app::results::save_merged_cleaned(true, &mut stored.settings);
    assert!(stored.merged_table_cut.is_none());
    project::save(&folder, &stored).unwrap();
    let merged = folder.join("outputs/merged.ply");
    let good = std::fs::read(&merged).unwrap();
    std::fs::write(&merged, &good[..good.len() / 2]).unwrap();
    let mut app = opened(&folder);
    assert!(app.merged.is_none(), "the merged model could not be read");
    app.project.notes = "changed".into();
    save_to(&mut app, &folder);
    release(&mut app);
    std::fs::write(&merged, &good).unwrap();
    let mut app = opened(&folder);
    assert!(app.merged.as_ref().is_some_and(|m| m.cleaned), "the cleaned mark was lost at the save");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A pass whose cleaned surface could not be read is not added to another tab as if it were whole.
#[test]
fn passes_of_a_tab_that_could_not_be_read_whole_are_not_added_to_another() {
    let dir = temp_dir("unread-tab");
    let (folder, _) = damaged_project(&dir, "pass-2/cleaned.ply");
    let mut app = opened(&folder);
    app.new_tab();
    let from = (0..2).find(|i| *i != app.active_tab).unwrap();
    app.add_tab_passes(from);
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert!(app.passes.is_empty() && app.status.contains("the cleaned surface of Cleaned 1"), "added without its cleaning: {}", app.status);
    release(&mut app);
    app.switch_tab(from);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A pass whose last frames are still being worked in cannot be deleted yet: Undo could not have
/// brought it back.
#[test]
fn a_pass_is_deleted_only_when_its_last_frames_are_in() {
    let dir = temp_dir("delete-early");
    let mut app = recording_app(&dir);
    app.record_simulator = false;
    let id = capture_pass(&mut app, plain(), 4);
    let before = state(&app);
    app.scan_workers.begin(id);
    app.pending_final.insert(id, Default::default());
    app.delete_pass(id);
    app.clear_session();
    app.scan_workers.end(id);
    app.refresh_pending_final(None);
    if app.passes.is_empty() {
        app.undo();
        wait_for_jobs(&mut app, Duration::from_secs(60));
    }
    assert_eq!(app.passes.len(), 1, "Undo does not bring the deleted pass back: {}", app.status);
    app.delete_pass(id);
    assert!(app.passes.is_empty(), "{}", app.status);
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert_same(&state(&app), &before, "after the undo");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Saved to a new place with a pass that could not be read: its files go along, the raw recording
/// by the way that copies recordings.
#[test]
fn a_raw_recording_of_an_unread_pass_is_copied_as_recordings_are() {
    let dir = temp_dir("unread-raw");
    let (folder, _) = damaged_project(&dir, "pass-1/keyframes.bin");
    std::fs::write(folder.join("pass-1/raw.bin"), b"the recording").unwrap();
    std::fs::write(folder.join("pass-1/raw-2.bin"), b"more").unwrap();
    let only = dir.join("Only");
    crate::app::unread::bring_along(&folder, &only, "pass-1").unwrap();
    assert!(only.join("pass-1/keyframes.bin").exists() && !only.join("pass-1/raw.bin").exists() && !only.join("pass-1/raw-2.bin").exists(), "a recording of any size is read into memory");
    let mut app = opened(&folder);
    let copy = dir.join("Copy");
    save_to(&mut app, &copy);
    assert_eq!((std::fs::read(copy.join("pass-1/raw.bin")).unwrap(), std::fs::read(copy.join("pass-1/raw-2.bin")).unwrap()), (b"the recording".to_vec(), b"more".to_vec()));
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// More frames for the tracker of `pass`, as its worker adds them after Stop.
fn add_late_frames(app: &ScanCraftApp, pass: usize) {
    let mut t = app.passes[pass].tracker.lock().unwrap();
    let mut kfs: Vec<_> = t.keyframes().to_vec();
    let from = kfs.iter().map(|k| k.id + 1).max().unwrap_or(0);
    kfs.extend(stored_keyframes(1.0).into_iter().map(|k| scancraft_slam::Keyframe::from_data(scancraft_slam::KeyframeData { id: k.id + from, ..k })));
    *t = scancraft_slam::Tracker::from_keyframes(project::tracker_config(&ScanConfig::default(), None, false, false), kfs);
}

/// Saved while the last frames of a Continue were still being worked in: the file ends up with
/// them, and without the results they made outdated.
#[test]
fn what_comes_in_while_a_save_runs_is_saved_or_still_unsaved() {
    let dir = temp_dir("late-frames-saved");
    let mut app = recording_app(&dir);
    app.record_simulator = false;
    let id = capture_pass(&mut app, plain(), 4);
    merge_and_mesh(&mut app);
    let folder = dir.join("Part");
    save_to(&mut app, &folder);
    app.record_capture(id, true);
    app.scan_workers.begin(id);
    app.pending_final.insert(id, Default::default());
    app.next_generation += 1;
    app.save_project(folder.clone());
    assert!(app.busy.is_some(), "{}", app.status);
    add_late_frames(&app, 0);
    app.scan_workers.end(id);
    app.refresh_pending_final(None);
    assert!(app.merged.is_none() && app.mesh.is_none(), "outdated by the new frames");
    wait_for_jobs(&mut app, Duration::from_secs(60));
    let saved = project::load(&folder).unwrap();
    assert!((saved.merged.is_none() && saved.mesh.is_none()) || app.dirty(), "the file holds the outdated results and the project counts as saved: {}", app.status);
    assert!(!app.dirty() && app.status.starts_with("Saved"), "{}", app.status);
    let frames = app.passes[0].tracker.lock().unwrap().keyframes().len();
    assert_eq!((saved.passes[0].keyframes.len(), app.passes[0].keyframes.len()), (frames, frames));
    // Another change meanwhile is not saved, and that is said.
    app.project.notes = "a".into();
    app.save_project(folder.clone());
    app.next_generation += 1;
    app.pending_close = true;
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert!(app.dirty() && app.passes.len() == 1 && app.status.contains("not saved yet"), "{}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Merge, meshing, cleaning and the point export wait for the last frames of what goes in.
#[test]
fn no_result_is_made_of_a_pass_that_is_not_finished() {
    let mut app = three_sizes();
    app.scan_workers.begin(2);
    app.pending_final.insert(2, Default::default());
    let point = Tool::Export(ExportFormat::PlyCloud);
    for tool in [Tool::Reconstruct, Tool::MakeSolid, point, Tool::Downsample, Tool::PlaneCut] {
        assert!(app.tool_blocked(tool).is_some_and(|w| w.contains("still being finished")), "{tool:?} takes a pass that lacks its last frames");
    }
    assert!(app.merge_blocked().is_some_and(|w| w.contains("still being finished")));
    // Not for the others.
    show_only(&mut app, &[1]);
    for tool in [Tool::Reconstruct, point, Tool::Downsample] {
        assert_eq!(app.tool_blocked(tool), None, "{tool:?}");
    }
    app.scan_workers.end(2);
    app.pending_final.clear();
    show_only(&mut app, &[1, 2, 3]);
    assert_eq!((app.tool_blocked(Tool::MakeSolid), app.merge_blocked()), (None, None));
}

/// Pass ids repeat between tabs: a capture finishing in one says nothing about a pass of another.
#[test]
fn a_capture_finishing_in_one_tab_does_not_touch_another() {
    let mut app = app();
    add_pass(&mut app, 1, AlignState::Reference);
    let workers = app.scan_workers.clone();
    workers.begin(1);
    app.pending_final.insert(1, Default::default());
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let points = app.passes[0].layer.len();
    app.rename_pass(1, "Front");
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert_eq!((app.passes[0].name.as_str(), app.passes[0].layer.len()), ("Scan 1", points), "the undo emptied the imported pass");
    app.delete_pass(1);
    assert!(app.passes.is_empty(), "{}", app.status);
    app.switch_tab(0);
    assert!(app.unfinished(1));
    workers.end(1);
}

/// A project opened read-only and saved back to its place with Save Anyway: the old version is set
/// aside, and the recordings and unread files still come along from it.
#[test]
fn a_read_only_project_saved_over_its_source_keeps_its_recordings() {
    let dir = temp_dir("read-only-back");
    let (folder, _) = damaged_project(&dir, "pass-1/capture.json");
    std::fs::write(folder.join("pass-1/raw.bin"), b"the recording").unwrap();
    foreign_lock(&folder, other_pc());
    let mut app = app();
    app.open_project(folder.clone());
    finish_job(&mut app);
    app.open_read_only();
    finish_job(&mut app);
    assert!(app.passes.len() == 2 && app.project.store.read_only_source().is_some(), "{}", app.status);
    // The other computer lets go.
    std::fs::remove_file(folder.join(".scancraft.lock")).unwrap();
    app.save_project(folder.clone());
    assert!(app.save_conflict.is_some(), "{}", app.status);
    app.save_anyway();
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved") && dir.join("Part (2)/pass-1/raw.bin").exists(), "{}", app.status);
    assert!(folder.join("pass-1/raw.bin").exists() && folder.join("pass-1/capture.json").exists(), "the saved project lacks files it names: {}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// An older project has one cleaned cloud beside its merged model. Unread, it stays until the user
/// merges anew.
#[test]
fn an_unreadable_cleaned_model_of_an_older_project_stays() {
    let dir = temp_dir("old-cleaned");
    let folder = dir.join("Part");
    let mut stored = rich_project(1);
    stored.passes[1].edit = None;
    project::save(&folder, &stored).unwrap();
    let file = scancraft_io::project::locate(&folder).unwrap().file;
    let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
    let mut entry = json["outputs"][0].clone();
    (entry["kind"], entry["file"]) = ("cleaned".into(), "outputs/cleaned.ply".into());
    json["outputs"].as_array_mut().unwrap().push(entry);
    std::fs::write(&file, serde_json::to_vec(&json).unwrap()).unwrap();
    std::fs::write(folder.join("outputs/cleaned.ply"), b"ply cut").unwrap();
    let mut app = opened(&folder);
    assert!(app.merged.is_some() && app.status.contains("the cleaned model"), "{}", app.status);
    app.rename_pass(1, "Front");
    save_to(&mut app, &folder);
    assert!(folder.join("outputs/cleaned.ply").exists() && on_disk(&folder).outputs.iter().any(|o| o.kind == "cleaned"), "the cleaned model was deleted");
    app.merged = Some(MergedLayer::new(PointCloud::from_points(table_and_block()), app.next_generation + 1, vec![1, 2], "Merged".into()));
    app.next_generation += 2;
    save_to(&mut app, &folder);
    assert!(!on_disk(&folder).outputs.iter().any(|o| o.kind == "cleaned"));
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The files beside a capture record and a cleaned surface count as parts of them: one that cannot
/// be read is named and kept. (A folder in their place cannot be read as a file.)
#[test]
fn unreadable_side_files_are_named_and_kept() {
    let dir = temp_dir("side-files");
    for (rel, named) in [("pass-1/live_mask.bin", "the calibration or the AI Object record of Captured 1"), ("pass-1/calibration/camparam.yaml", "the calibration or the AI Object record of Captured 1"), ("pass-2/cleaned_observations.bin", "the cleaned surface of Cleaned 1")] {
        let folder = dir.join("Part");
        project::save(&folder, &rich_project(1)).unwrap();
        let path = folder.join(rel);
        if rel.ends_with("live_mask.bin") {
            std::fs::write(&path, b"half a mask").unwrap();
        } else {
            std::fs::remove_file(&path).unwrap();
            std::fs::create_dir_all(path.join("x")).unwrap();
        }
        let mut app = opened(&folder);
        assert!(app.passes[0].meta.capture.is_some() && crate::capture::read(&folder, 1).is_some(), "{rel}: the whole capture record is left out (also for a replay)");
        assert!(app.status.contains(named), "{rel}: {}", app.status);
        app.project.notes = "changed".into();
        save_to(&mut app, &folder);
        assert!(path.exists() && (path.is_dir() || std::fs::read(&path).unwrap() == b"half a mask"), "{rel}");
        release(&mut app);
        std::fs::remove_dir_all(&folder).unwrap();
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// The worker of a stopped capture outlasts the save, or ends just before the save does: the
/// project does not count as saved without the last frames, and the tab stays open.
#[test]
fn a_save_that_ends_before_the_last_frames_are_in_does_not_count() {
    let dir = temp_dir("save-before-last-frames");
    let mut app = recording_app(&dir);
    app.record_simulator = false;
    let id = capture_pass(&mut app, plain(), 4);
    let folder = dir.join("Part");
    save_to(&mut app, &folder);
    app.pending_final.insert(id, Default::default());
    app.project.notes = "second save".into();
    app.save_project(folder.clone());
    app.pending_close = true;
    // Still at work when the save has ended (its wait has a limit: here the worker counts as
    // running only once the save is past it and the project file is in place).
    let file = folder.join("Part.scancraft");
    let t0 = std::time::Instant::now();
    while !std::fs::read_to_string(&file).is_ok_and(|f| f.contains("second save")) && t0.elapsed() < Duration::from_secs(20) {
        std::thread::yield_now();
    }
    app.scan_workers.begin(id);
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert!(app.dirty() && app.passes.len() == 1 && app.status.contains("save again"), "saved without the last frames: {}", app.status);
    // Ended, but not noticed yet when the save's result comes.
    app.scan_workers.end(id);
    app.save_project(folder.clone());
    add_late_frames(&app, 0);
    wait_for_jobs(&mut app, Duration::from_secs(60));
    let frames = app.passes[0].tracker.lock().unwrap().keyframes().len();
    assert_eq!((project::load(&folder).unwrap().passes[0].keyframes.len(), app.dirty()), (frames, false), "{}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A worker that outlasts the save's wait writes its last row while the save runs: the save does
/// not put its older files over it.
#[test]
fn a_save_does_not_put_older_capture_files_over_the_workers() {
    let dir = temp_dir("older-capture-files");
    let mut app = app();
    let mut stored = rich_project(1);
    stored.passes[1].meta.capture = Some(Arc::new(std::sync::Mutex::new(crate::capture::CaptureLog::default())));
    let folder = dir.join("Part");
    project::save(&folder, &stored).unwrap();
    app.open_project(folder.clone());
    finish_job(&mut app);
    let log = |i: usize| app.passes[i].meta.capture.clone().unwrap();
    app.scan_workers.begin(1);
    let input = app.save_input();
    let second = log(1);
    let held = second.lock().unwrap();
    std::thread::scope(|s| {
        let save = s.spawn(|| input.write("Part".into(), &folder, None, &[]));
        // The save has prepared the files of pass 1 and waits for those of pass 2: pass 1's
        // capture record lies staged in the save's own folder (`.scancraft-save-<id>/`).
        let staged_capture = || {
            std::fs::read_dir(&folder).ok()?.flatten().map(|e| e.path()).find(|p| {
                p.file_name().and_then(|n| n.to_str()).is_some_and(scancraft_io::fsutil::is_save_folder_name)
                    && p.join("pass-1/capture.json").is_file()
            })
        };
        let t0 = std::time::Instant::now();
        while staged_capture().is_none() && t0.elapsed() < Duration::from_secs(20) {
            std::thread::yield_now();
        }
        assert!(staged_capture().is_some(), "the save prepares its files");
        let (first, mut newer) = (log(0), serde_json::json!({ "version": "of the worker" }));
        let mut first = first.lock().unwrap();
        std::mem::swap(&mut first.record.settings, &mut newer);
        crate::capture::write(&folder, 1, &mut first).unwrap();
        drop((first, held));
        save.join().unwrap().unwrap();
    });
    let read = scancraft_io::capture::read_capture(&folder.join("pass-1/capture.json")).unwrap();
    assert_eq!(read.settings["version"], "of the worker", "an older capture record is back");
    app.scan_workers.end(1);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// Part 2: the user audit's ranks 4 to 14.
include!("audit_texts_tests.rs");

// ------------------------------------------- the independent review of 2026-12-24

/// On Windows a file that another program holds open cannot be replaced. Whichever file of the
/// save that is, the save says so, and the open (which settles the save folders first) finishes
/// the swap: the project is one whole version, and once the file is free the same save works.
#[test]
fn a_save_that_cannot_replace_one_file_leaves_the_project_as_it_was() {
    use scancraft_io::fsutil::{block_replacing, fail_writes_after};
    let dir = temp_dir("blocked-save");
    let folder = dir.join("Part");
    project::save(&folder, &rich_project(1)).unwrap();
    std::fs::write(folder.join("pass-1/raw.bin"), b"the recording").unwrap();
    let old = tree(&folder);
    for version in [2, 3] {
        // As in the byte-failure test, the reference and every blocked replacement start at old.
        put_tree(&folder, &old);
        fail_writes_after(Some(u64::MAX));
        project::save(&folder, &rich_project(version)).unwrap();
        let files = fail_writes_after(None);
        let new = tree(&folder);
        assert!(files.len() > 5, "{files:?}");
        for (path, _) in &files {
            put_tree(&folder, &old);
            block_replacing(Some(path));
            let saved = project::save(&folder, &rich_project(version));
            block_replacing(None);
            assert!(saved.is_err(), "{}", path.display());
            assert_whole_after_failed_save(&folder, &old, &new, &format!("version {version}"), &format!("{}", path.display()));
        }
        // The checks above validated every failure. Once the file is free the same save works
        // from a clean old reference and leaves nothing beside the project.
        put_tree(&folder, &old);
        project::save(&folder, &rich_project(version)).unwrap();
        assert!(tree(&folder).keys().eq(new.keys()), "{:?}", tree(&folder).keys());
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// The results of `folder` as opened with every file readable again.
fn results_on_disk(folder: &std::path::Path) -> (bool, bool) {
    let mut app = opened(folder);
    assert!(!app.status.contains("Could not read"), "{}", app.status);
    let now = results(&app);
    release(&mut app);
    now
}

/// A merged model or mesh that could not be read follows the rule of the readable ones: when its
/// passes change it is outdated, the message says so, and a save leaves it out. Before the save
/// Undo keeps it.
#[test]
fn an_unreadable_result_does_not_come_back_after_its_passes_changed() {
    type Change = fn(&mut ScanCraftApp);
    let changes: [(&str, Change); 6] = [
        // (What was read moves along.)
        ("turned with the project", |a| a.move_project_frame(Transform::from_translation(Vec3::X), "Move")),
        ("deleted", |a| a.delete_pass(2)),
        ("cleaned", |a| clean_anew(a, 2, 77)),
        ("scaled", |a| a.scale_pass(2, 2.0)),
        ("moved", |a| a.reset_alignment(2)),
        ("left out of Merge", |a| a.set_included(2, false)),
    ];
    let dir = temp_dir("unread-outdated");
    let mut back = Vec::new();
    for (what, change) in changes {
        for (rel, named) in [("outputs/merged.ply", "merged model"), ("outputs/mesh.ply", "mesh")] {
            let (folder, good) = damaged_project(&dir, rel);
            let mut app = opened(&folder);
            change(&mut app);
            wait_for_jobs(&mut app, Duration::from_secs(60));
            let toast = app.current_toast().unwrap_or_default().to_owned();
            // Taken back before the save: kept as if nothing had happened.
            app.undo();
            wait_for_jobs(&mut app, Duration::from_secs(60));
            save_to(&mut app, &folder);
            assert!(folder.join(rel).exists() && on_disk(&folder).outputs.len() == 2, "{what}, taken back: {rel} is gone");
            app.redo();
            wait_for_jobs(&mut app, Duration::from_secs(60));
            save_to(&mut app, &folder);
            // And after the save an Undo names no file that is not there any more.
            app.undo();
            wait_for_jobs(&mut app, Duration::from_secs(60));
            let undone = dir.join("Undone");
            save_to(&mut app, &undone);
            release(&mut app);
            let (_, unread) = project::load_readable(&undone).unwrap();
            std::fs::remove_dir_all(&undone).unwrap();
            std::fs::write(folder.join(rel), &good).unwrap();
            let (merged, mesh) = results_on_disk(&folder);
            if if rel.contains("merged") { merged } else { mesh } {
                back.push(format!("{named} (Cleaned 1 {what}): {toast:?}"));
                continue;
            }
            assert!(toast.contains(&format!("he {named} that could not be read")), "{what}: {toast:?}");
            assert!(unread.is_empty(), "{what}: the undone state names {rel}, which is gone");
        }
    }
    assert!(back.is_empty(), "outdated and back as current:\n{}", back.join("\n"));
    // Clear All takes them out as well.
    let (folder, good) = damaged_project(&dir, "outputs/mesh.ply");
    let mut app = opened(&folder);
    app.clear_session();
    add_fixed_pass(&mut app, 5, table_and_block(), Transform::default());
    app.next_generation += 1;
    save_to(&mut app, &folder);
    release(&mut app);
    std::fs::write(folder.join("outputs/mesh.ply"), &good).unwrap();
    assert_eq!(results_on_disk(&folder), (false, false));
    let _ = std::fs::remove_dir_all(&dir);
}

/// Changes that do not touch what an unreadable mesh was made from leave it alone.
#[test]
fn an_unreadable_mesh_stays_when_other_passes_change() {
    let dir = temp_dir("unread-stays");
    let folder = dir.join("Part");
    let mut stored = rich_project(1);
    let source = crate::app::results::MeshSource { from: crate::app::results::MadeFrom::ShownPasses, passes: vec![1] };
    crate::app::results::MeshSource::save(Some(&source), &mut stored.settings);
    project::save(&folder, &stored).unwrap();
    let mesh = folder.join("outputs/mesh.ply");
    let good = std::fs::read(&mesh).unwrap();
    std::fs::write(&mesh, b"ply cut").unwrap();
    let mut app = opened(&folder);
    app.delete_pass(2);
    save_to(&mut app, &folder);
    release(&mut app);
    std::fs::write(&mesh, &good).unwrap();
    assert_eq!(results_on_disk(&folder), (false, true), "the merged model had pass 2, the mesh had not");
    let _ = std::fs::remove_dir_all(&dir);
}

/// A pass that could not be read is in the project: its folder is not one "never saved".
#[test]
fn an_unread_pass_is_not_called_never_saved() {
    let dir = temp_dir("unread-not-new");
    let (folder, _) = damaged_project(&dir, "pass-1/keyframes.bin");
    std::fs::write(folder.join("pass-1/raw.bin"), b"the recording").unwrap();
    // This one was in fact never saved.
    std::fs::create_dir_all(folder.join("pass-7")).unwrap();
    std::fs::write(folder.join("pass-7/raw.bin"), b"lost in a crash").unwrap();
    let mut app = opened(&folder);
    assert!(app.status.contains("Could not read Captured 1"), "{}", app.status);
    assert!(!app.status.contains("pass-1") && app.status.contains("pass-7 in "), "{}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A save to a new folder that cannot bring the raw recordings along: since SAVE-1 the save
/// succeeds and says the recordings were not copied and where they stay (the old folder of a
/// folder tab is still there). Nothing half-saved is left that the next try takes for another
/// project.
#[cfg(unix)]
#[test]
fn a_save_that_cannot_copy_the_recordings_can_be_tried_again() {
    use std::os::unix::fs::PermissionsExt;
    let dir = temp_dir("raw-copy-fails");
    let folder = dir.join("Part");
    project::save(&folder, &rich_project(1)).unwrap();
    std::fs::write(folder.join("pass-1/raw.bin"), b"the recording").unwrap();
    std::fs::write(folder.join("pass-1/raw-2.bin"), b"more").unwrap();
    let mode = |m: u32| std::fs::set_permissions(folder.join("pass-1/raw.bin"), std::fs::Permissions::from_mode(m)).unwrap();
    let mut app = opened(&folder);
    let copy = dir.join("Copy");
    mode(0o000);
    app.save_project(copy.clone());
    finish_job(&mut app);
    mode(0o644);
    // The save succeeds; the message says the recordings were not copied and where they stay.
    assert!(app.status.starts_with("Saved") && app.status.contains("raw recordings were not copied"), "{}", app.status);
    assert!(app.status.contains("Part"), "the old place is not named: {}", app.status);
    assert_eq!(app.project.path.as_deref(), Some(copy.as_path()));
    // The recordings stayed in the old folder (the copy removed its partial copies).
    assert_eq!(std::fs::read(folder.join("pass-1/raw.bin")).unwrap(), b"the recording");
    assert_eq!(std::fs::read(folder.join("pass-1/raw-2.bin")).unwrap(), b"more");
    // The tab has moved to `copy`. Saving there again (now that the file can be read) asks
    // about nothing.
    app.save_project(copy.clone());
    finish_job(&mut app);
    assert!(app.save_conflict.is_none() && app.status.starts_with("Saved"), "{}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The only scan undone, then the tab closed: there is nothing to save, so the question does not
/// offer it, and says what closing deletes and how to get the scan back.
#[test]
fn closing_after_the_only_scan_was_undone_does_not_offer_to_save() {
    let dir = temp_dir("close-undone");
    let mut app = recording_app(&dir);
    let id = capture_pass(&mut app, plain(), 3);
    recorded(&app, id);
    app.undo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    assert!(app.passes.is_empty() && app.dirty(), "{}", app.status);
    app.request_close_tab(app.active_tab);
    let text = painted(&mut app, |app, ui| crate::ui_shell::close_prompt(app, ui.ctx())).join(" | ");
    assert!(!text.contains("Save As…"), "it offers what cannot be done: {text}");
    assert!(text.contains("nothing to save") && text.contains("Redo") && text.contains("raw scan recordings") && text.contains("Discard"), "{text}");
    // Save All of the quit question says the same.
    app.close_prompt = None;
    app.save_project(dir.join("Part"));
    assert!(app.status.starts_with("Not saved: ") && app.status.contains("Redo"), "{}", app.status);
    app.redo();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    app.request_close_tab(app.active_tab);
    let text = painted(&mut app, |app, ui| crate::ui_shell::close_prompt(app, ui.ctx())).join(" | ");
    assert!(text.contains("Save As…"), "{text}");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Save Anyway renames the project that is there. A folder that also holds this tab's own project
/// would take it along: refused before anything is asked or renamed.
#[test]
fn a_save_never_renames_the_folder_that_holds_the_open_project() {
    let dir = temp_dir("outer");
    let outer = saved_folder(&dir, "Outer", "the outer project", None);
    let inner = saved_folder(&outer, "Inner", "the inner project", Some(b"the recording"));
    let before = tree(&outer);
    let mut app = opened(&inner);
    app.save_project(outer.clone());
    if app.save_conflict.is_some() {
        app.save_anyway();
    }
    finish_job(&mut app);
    assert!(inner.join("pass-1/raw.bin").exists(), "the open project was renamed away: {}", app.status);
    assert!(app.status.starts_with("Not saved") && app.status.contains("Inner"), "{}", app.status);
    // Also from another tab.
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.save_project(outer.clone());
    assert!(app.save_conflict.is_none() && app.status.starts_with("Not saved") && app.status.contains("Inner"), "{}", app.status);
    release(&mut app);
    app.switch_tab(0);
    release(&mut app);
    assert!(tree(&outer) == before);
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------------- SAVE-3: a pass folder on disk keeps its id

/// A pass folder with a recording the project does not name (scanned, never saved) keeps its id
/// and its files: Import Scan and Add Project skip it, as a new scan does.
#[test]
fn an_import_or_an_added_pass_never_takes_the_id_of_a_pass_folder_on_disk() {
    let dir = temp_dir("save3-id");
    let folder = saved_folder(&dir, "Part", "saved", None);
    // pass-2: a scan recorded into the project folder, never saved (the app stopped first).
    let lost = folder.join("pass-2");
    std::fs::create_dir_all(&lost).unwrap();
    std::fs::write(lost.join("raw.bin"), b"the lost scan's stream").unwrap();
    std::fs::write(lost.join("capture.json"), b"{\"the lost scan's settings\"}").unwrap();
    std::fs::write(lost.join("tracking.csv"), b"the lost scan's log").unwrap();

    // Import Scan: the imported pass gets id 3, not 2.
    let mut app = opened(&folder);
    assert_eq!(app.next_pass_id, 2, "pass 2 was never saved");
    assert_eq!(app.unsaved_pass_folders(), vec![2]);
    app.import_scan(write_scan(&dir));
    finish_job(&mut app);
    assert_eq!(app.passes.iter().map(|p| p.id).collect::<Vec<_>>(), vec![1, 3], "{}", app.status);
    assert_eq!(app.next_pass_id, 4);

    // Add Project: the added passes get ids 4 and 5, not 2.
    let other = dir.join("Other");
    crate::dev::write_demo_project(&other).unwrap();
    app.add_project(other.clone());
    finish_job(&mut app);
    assert_eq!(app.passes.iter().map(|p| p.id).collect::<Vec<_>>(), vec![1, 3, 4, 5], "{}", app.status);
    release(&mut app);

    // Saved, the lost scan's folder is byte for byte what it was, and still not in the project.
    app = opened(&folder);
    save_to(&mut app, &folder);
    assert_eq!(std::fs::read(lost.join("raw.bin")).unwrap(), b"the lost scan's stream");
    assert_eq!(std::fs::read(lost.join("capture.json")).unwrap(), b"{\"the lost scan's settings\"}");
    assert_eq!(std::fs::read(lost.join("tracking.csv")).unwrap(), b"the lost scan's log");
    assert_eq!(app.unsaved_pass_folders(), vec![2], "the notice comes again: {}", app.status);
    assert!(!on_disk(&folder).passes.iter().any(|p| p.id == 2), "the lost scan was written into the project");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------------- SAVE-1: a save is not stopped by recordings that cannot be copied

/// Save As from a folder tab whose old folder is gone (the drive went away): the project is
/// written to the new place and the message says the recordings were not copied and where they

/// The same for Save as Bundle from a folder tab whose old folder is gone and whose bundle

/// Save As from a folder tab whose old folder is gone (the drive went away), the tab still
/// holding its store: the project is written to the new place and the message says the
/// recordings were not copied and where they were.
#[test]
fn a_save_as_writes_the_project_when_the_old_folder_is_gone() {
    let dir = temp_dir("save1-gone2");
    let folder = saved_folder(&dir, "Part", "saved", Some(b"the recording"));
    let mut app = opened(&folder);
    // The drive goes away: the old folder is gone, but the tab still holds its store.
    std::fs::remove_dir_all(&folder).unwrap();
    assert!(app.project.store.data_dir().is_some(), "the store still names the old folder");
    let target = dir.join("Copy");
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "the save failed: {}", app.status);
    assert!(app.status.contains("raw recordings were not copied"), "nothing said about the recordings: {}", app.status);
    assert_eq!(on_disk(&target).notes, "saved", "the project was not written");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------- SAVE (2nd reader): a never-saved scan keeps its whole folder

/// Saving a tab whose data folder holds a pass folder the project does not name (scanned, never
/// saved) to another place copies that folder whole: raw streams, capture record, calibration.
/// Before, only the raw recordings were copied and the capture record stayed behind, so the
/// scan could not be replayed from the new place.
#[test]
fn a_save_copies_the_whole_folder_of_a_scan_that_was_never_saved() {
    let dir = temp_dir("save-unsaved-folder");
    let folder = saved_folder(&dir, "Part", "saved", None);
    // pass-2: a scan recorded into the project folder, never saved.
    let lost = folder.join("pass-2");
    std::fs::create_dir_all(lost.join("calibration")).unwrap();
    std::fs::write(lost.join("raw.bin"), b"the lost scan's stream").unwrap();
    std::fs::write(lost.join("capture.json"), b"{\"the lost scan's settings\"}").unwrap();
    std::fs::write(lost.join("tracking.csv"), b"the lost scan's log").unwrap();
    std::fs::write(lost.join("calibration/camparam.yaml"), b"the calibration").unwrap();

    let mut app = opened(&folder);
    assert_eq!(app.unsaved_pass_folders(), vec![2]);
    let target = dir.join("Copy");
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "{}", app.status);
    // The whole folder is in the new place.
    let copied = target.join("pass-2");
    assert_eq!(std::fs::read(copied.join("raw.bin")).unwrap(), b"the lost scan's stream");
    assert_eq!(std::fs::read(copied.join("capture.json")).unwrap(), b"{\"the lost scan's settings\"}");
    assert_eq!(std::fs::read(copied.join("tracking.csv")).unwrap(), b"the lost scan's log");
    assert_eq!(std::fs::read(copied.join("calibration/camparam.yaml")).unwrap(), b"the calibration");
    // And the old folder still has it (a folder tab's old folder stays).
    assert_eq!(std::fs::read(lost.join("capture.json")).unwrap(), b"{\"the lost scan's settings\"}");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------- SAVE-4: a failed save to a proposed name can be tried again

/// A save to a proposed name that failed leaves the folder the lock attempt created empty
/// behind. Trying the same save again must not refuse it as "created meanwhile by another
/// save": the folder holds nothing (`occupied` is `None`), so it is this save's own leftover.
/// Before, any existing folder at the proposed name was refused.
#[test]
fn a_failed_save_to_a_proposed_name_can_be_tried_again_there() {
    let dir = temp_dir("save4-retry");
    let folder = saved_folder(&dir, "Part", "saved", None);
    foreign_lock(&folder, other_pc());
    let mut app = self::app();
    app.open_project(folder.clone());
    app.open_read_only();
    finish_job(&mut app);
    let proposal = app.save_target_field();
    assert!(app.project.proposed.is_some(), "a free name is proposed: {}", app.status);
    // The state a failed save leaves: the proposed folder exists but is empty (the lock
    // attempt created it, the job never wrote anything).
    std::fs::create_dir_all(&proposal).unwrap();
    assert!(proposal.exists() && crate::storage::occupied(&proposal).is_none());
    // The same save to the same name goes through (it is not taken for another save's).
    app.save_project(proposal.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "the retry was refused: {}", app.status);
    assert_eq!(app.project.path.as_deref(), Some(proposal.as_path()));
    assert_eq!(on_disk(&proposal).notes, "saved");
    release(&mut app);
    let _ = std::fs::remove_file(scancraft_io::lock::LockFile::path_for(&folder));
    let _ = std::fs::remove_dir_all(&dir);
}

/// The other side: a proposed name that another save really took (a project is there) is
/// still refused, and the next free name proposed.
#[test]
fn a_proposed_name_really_taken_is_still_refused() {
    let dir = temp_dir("save4-taken");
    let folder = saved_folder(&dir, "Part", "saved", None);
    foreign_lock(&folder, other_pc());
    let mut app = self::app();
    app.open_project(folder.clone());
    app.open_read_only();
    finish_job(&mut app);
    let proposal = app.save_target_field();
    assert!(app.project.proposed.is_some());
    // Another save really made a project there.
    let mut other = self::app();
    add_fixed_pass(&mut other, 1, table_and_block(), Transform::default());
    other.project.notes = "the other save".into();
    other.save_project(proposal.clone());
    finish_job(&mut other);
    assert_eq!(other.project.path.as_deref(), Some(proposal.as_path()), "{}", other.status);
    release(&mut other);
    // This tab's save to the same name is refused; the next free name is proposed.
    app.save_project(proposal.clone());
    assert!(app.busy.is_none() && app.status.contains("created meanwhile"), "{}", app.status);
    assert!(app.project.path.is_none(), "nothing was saved over the other project");
    assert_eq!(on_disk(&proposal).notes, "the other save", "the other project is untouched");
    release(&mut app);
    let _ = std::fs::remove_file(scancraft_io::lock::LockFile::path_for(&folder));
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------- SAVE-5: source_moved reaches the parked tabs too

/// A read-only tab parked in the background whose source folder is renamed by a Save Anyway in
/// another tab must follow the rename: its next save reads from the new place, not from the
/// folder that now holds another project. Before, only the active tab's store was updated.
#[test]
fn a_parked_read_only_tab_follows_its_source_when_another_tab_renames_it() {
    let dir = temp_dir("save5-parked");
    let folder = saved_folder(&dir, "Part", "original", Some(b"original recording"));
    foreign_lock(&folder, other_pc());

    // Tab A: a read-only copy of Part (another PC holds it).
    let mut app = self::app();
    app.open_project(folder.clone());
    app.open_read_only();
    finish_job(&mut app);
    assert!(app.project.store.read_only_source().is_some(), "read-only: {}", app.status);

    // Tab B: a new project, saved over Part with Save Anyway (Part is renamed aside).
    // (The other PC has let go of its lock by now.)
    let _ = std::fs::remove_file(scancraft_io::lock::LockFile::path_for(&folder));
    app.new_tab();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.project.notes = "the new project".into();
    app.save_project(folder.clone());
    assert!(app.save_conflict.is_some(), "the question about the other project: {}", app.status);
    app.save_anyway();
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "{}", app.status);
    // Find where the original went: it is the folder with the original notes.
    let mut renamed = None;
    for entry in std::fs::read_dir(&dir).unwrap().flatten() {
        let p = entry.path();
        if p.is_dir() && p != folder {
            if let Ok(f) = scancraft_io::project::locate(&p).and_then(|l| scancraft_io::project::read_project_file(&l.file)) {
                if f.notes == "original" {
                    renamed = Some(p);
                }
            }
        }
    }
    let renamed = renamed.expect("the original project was renamed aside");

    // Back to tab A (parked): its store must now point at the renamed folder.
    app.switch_tab(0);
    let source = app.project.store.read_only_source().expect("still read-only");
    assert!(crate::storage::same_path(source, &renamed),
        "the parked tab still reads from the old place: {} vs {}", source.display(), renamed.display());
    release(&mut app);
    let _ = std::fs::remove_file(scancraft_io::lock::LockFile::path_for(&folder));
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------- SAVE-7: Clear All says what it leaves

/// Clear All with a pass that could not be read: the pass is not deleted (nothing unread is),
/// and the message says it stays. Before, "Cleared all scan data" was said although the pass
/// remained in the project file and came back at the next open.
#[test]
fn clear_all_says_when_a_pass_that_could_not_be_read_stays() {
    let dir = temp_dir("save7-clear");
    let (folder, good) = damaged_project(&dir, "pass-2/surface.ply");
    let mut app = opened(&folder);
    assert!(!app.project.unread.passes.is_empty(), "pass 2 could not be read: {}", app.status);
    let name = app.project.unread.passes[0].name.clone();
    app.clear_session();
    assert!(app.passes.iter().all(|p| p.id != 2), "the readable passes are cleared");
    assert!(app.status.contains("except") && app.status.contains(&name),
        "nothing said about the unread pass: {}", app.status);
    // The unread pass is still in the project file after a save.
    add_fixed_pass(&mut app, 5, table_and_block(), Transform::default());
    app.next_generation += 1;
    save_to(&mut app, &folder);
    release(&mut app);
    std::fs::write(folder.join("pass-2/surface.ply"), &good).unwrap();
    let mut app = opened(&folder);
    assert!(app.passes.iter().any(|p| p.id == 2), "the unread pass came back: {}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Clear All with everything readable says the plain message.
#[test]
fn clear_all_with_nothing_unread_says_the_plain_message() {
    let dir = temp_dir("save7-plain");
    let folder = saved_folder(&dir, "Part", "saved", None);
    let mut app = opened(&folder);
    app.clear_session();
    assert_eq!(app.status, "Cleared all scan data");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------- SAVE-8: a late capture record is a note, not a failed save

/// A save whose late capture record cannot be written (the worker outlasted the wait, then the
/// write fails) still returns the project as written, with a note: the project is complete on
/// disk and the next save writes the record again. Before, the error failed the whole save.
/// The late write runs outside the save's set, so its temporary file is `tracking.csv.tmp`
/// beside the project files (within the set the file would lie in the save's own folder): a
/// directory at that path fails only the late write, as a full disk would.
#[test]
fn a_late_capture_record_that_cannot_be_written_is_a_note_not_a_failed_save() {
    let dir = temp_dir("save8-late-capture");
    let target = dir.join("Part");
    std::fs::create_dir_all(&target).unwrap();
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.passes[0].meta.capture = Some(Arc::new(std::sync::Mutex::new(crate::capture::CaptureLog::default())));
    // The worker outlasted the save's wait: the pass's capture files are written once more
    // after the project is in place.
    app.scan_workers.begin(1);
    // A directory at the late write's temporary path: File::create fails there (EISDIR), while
    // the save's own staged write (in its own folder) is unaffected.
    std::fs::create_dir_all(target.join("pass-1/tracking.csv.tmp")).unwrap();
    let input = app.save_input();
    let result = input.write("Part".to_string(), &target, None, &[]);
    app.scan_workers.end(1);
    let note = result.expect("the complete project must not be reported as failed");
    let note = note.expect("a note about the capture record that was not written");
    assert!(note.contains("capture record") && note.contains("save again"), "unexpected note: {note}");
    // The project itself is complete on disk.
    let saved = project::load(&target).unwrap();
    assert!(saved.passes.iter().any(|p| p.id == 1), "the pass is not in the saved project");
    // The pass's earlier capture record is still there (written by the save itself).
    assert!(target.join("pass-1/capture.json").is_file(), "the save's own capture record is missing");
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}


// ------------------------- second-reader low: a save names the kept files not brought along

/// A save to another folder whose old folder cannot be reached (or where a kept file is missing)
/// says which kept files were not copied and where they were, instead of silently leaving them
/// behind. Before, `bring_along` skipped a missing source without a word and the bundle's project
/// file named files it did not hold.
#[test]
fn a_save_names_the_kept_files_that_were_not_brought_along() {
    let dir = temp_dir("save-not-brought");
    let old = dir.join("Old");
    let target = dir.join("New");
    std::fs::create_dir_all(&target).unwrap();
    // A project with an unread mesh: the mesh file is kept and copied from the old folder.
    let (folder, _good) = damaged_project(&dir, "outputs/mesh.ply");
    std::fs::rename(&folder, &old).unwrap();
    let mut app = opened(&old);
    assert!(!app.project.unread.outputs.is_empty(), "the mesh could not be read: {}", app.status);
    // The old folder goes away before the save.
    std::fs::remove_dir_all(&old).unwrap();
    let input = app.save_input();
    let note = input.write("New".to_string(), &target, Some(&old), &[]).expect("the save itself works");
    let note = note.expect("a note about what was not brought along");
    assert!(note.contains("not copied from") && note.contains("outputs/mesh.ply"),
        "the note does not name the missing file and the old place: {note}");
    // The project file is complete; the mesh entry is kept (it comes back when the file can be read).
    let saved = project::load(&target).unwrap();
    assert!(saved.mesh.is_none(), "the unread mesh is not in the new project as read");
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// A save whose old folder still holds every kept file copies them and has no such note.
#[test]
fn a_save_that_brings_every_kept_file_along_has_no_note() {
    let dir = temp_dir("save-all-brought");
    let (folder, _good) = damaged_project(&dir, "outputs/mesh.ply");
    let on_disk = std::fs::read(folder.join("outputs/mesh.ply")).unwrap();
    let target = dir.join("New");
    std::fs::create_dir_all(&target).unwrap();
    let mut app = opened(&folder);
    assert!(!app.project.unread.outputs.is_empty(), "the mesh could not be read: {}", app.status);
    let input = app.save_input();
    let note = input.write("New".to_string(), &target, Some(&folder), &[]).expect("the save works");
    assert!(note.is_none(), "unexpected note although everything was copied: {note:?}");
    assert!(target.join("outputs/mesh.ply").is_file(), "the kept mesh was not copied");
    assert_eq!(std::fs::read(target.join("outputs/mesh.ply")).unwrap(), on_disk);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}
